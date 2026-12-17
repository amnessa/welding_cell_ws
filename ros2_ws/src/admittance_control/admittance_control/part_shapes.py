"""The true shape of a registered part, for multi-view refinement and view planning
(`notes/curved_seams_plan.md` step 5).

Multi-view refinement treated every neighbour as its bounding box: exact for a plate,
wrong for a curved part. S3's saddle end wraps round R2 and sits deep inside R2's box,
so S3 read as ~5 mm inside it (five times the overlap rule's 1 mm). The plate under E2's mitred end lies inside
E2's box. SP3's box covers most of the plate along the S, and it hid the very seam
region the views are planned to see.

A `Shape` is built from the part's registry entry (`models/weldgen_objects.json`, the
weld_generator primitive and `T_cad_prim`). It answers two questions, both in the part's
CAD frame:

  * `sdf(points)`: the signed distance to the real surface (metres, negative inside)
    and the outward normal of the nearest piece of surface;
    * a slab: its box;
    * a pipe: its wall, from the base cut (flat, mitre, saddle) to the top cap; the bore
      is hollow (a plate under it touches nothing);
    * a band: its walls (offsets about the spine) between its caps, so a rounded-rect
      tube's interior is free;
  * `boxes(T)`: the near-exact collision boxes of `collision.boxes_from_parts`
    (6 rotated boxes per pipe, a chain per band), for occlusion and planning.

The distances are exact on the faces and approximate near edges (the larger term wins),
which is what an overlap penalty and a fit-up gap need. The units are metres in and out;
the primitives work in mm inside.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional

import numpy as np

REGISTRY_NAME = "weldgen_objects.json"


class Shape:
    """A registered part's surface in its CAD frame (see the module docstring)."""

    def __init__(self, name: str, entry: dict[str, Any], weldgen_path: Optional[str] = None):
        from .seam_from_registration import posed_parts
        self.name = name
        self.entry = entry
        self.weldgen_path = weldgen_path
        stem = Path(name).stem
        self._reg = {"parts": {stem: entry}}
        # the primitive in the CAD frame (mm): T_world_part = T_cad_prim
        self.prim = posed_parts([(name, np.eye(4))], self._reg, pose_units="mm",
                                weldgen_path=weldgen_path)[0]
        self.kind = type(self.prim).__name__
        self._T = np.asarray(self.prim.T_world_part, float)        # CAD <- primitive, mm
        if self.kind == "SweptSlab":
            sp = self.prim.spine
            n = max(512, int(np.ceil(sp.length_mm / 0.5)))
            self._ts = np.linspace(0.0, sp.t_period, n, endpoint=not sp.closed)
            self._P = sp.point(self._ts)[:, :2]
            tan = sp.tangent(self._ts)[:, :2]
            self._tan = tan / np.linalg.norm(tan, axis=1, keepdims=True)
            self._nrm = np.column_stack([-self._tan[:, 1], self._tan[:, 0]])
            from scipy.spatial import cKDTree
            self._tree = cKDTree(self._P)

    # -------------------------------------------------------------- symmetry -----------
    @property
    def symmetry_axis(self) -> Optional[np.ndarray]:
        """The CAD-frame axis the part is fully symmetric about (an uncut tube), or None."""
        from .weldgen_registry import symmetry_axis
        return symmetry_axis(self.entry)

    # -------------------------------------------------------------- distances ----------
    def sdf(self, p_cad_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(signed distance (m), outward normal (CAD frame)) of points in the CAD frame."""
        p = np.atleast_2d(np.asarray(p_cad_m, float)) * 1000.0
        loc = (p - self._T[:3, 3]) @ self._T[:3, :3]
        if self.kind == "Tube":
            sd, n = self._sdf_tube(loc)
        elif self.kind == "SweptSlab":
            sd, n = self._sdf_band(loc)
        else:
            sd, n = self._sdf_box(loc, np.asarray(self.prim.dims_mm, float) / 2.0)
        return sd / 1000.0, n @ self._T[:3, :3].T

    @staticmethod
    def _combine(terms: list[np.ndarray], normals: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
        """Box-like combination of per-axis distance terms: inside the largest (all <= 0),
        outside the length of the positive parts; the normal of the largest term (outside:
        the positive terms' normals weighted by their size)."""
        D = np.stack(terms, axis=1)                                   # (n, k)
        N = np.stack(normals, axis=1)                                 # (n, k, 3)
        pos = np.maximum(D, 0.0)
        out = np.linalg.norm(pos, axis=1)
        inside = out <= 0.0
        sd = np.where(inside, D.max(axis=1), out)
        k = np.argmax(D, axis=1)
        n_in = N[np.arange(len(D)), k]
        n_out = np.einsum("nk,nkj->nj", pos, N)
        nn = np.linalg.norm(n_out, axis=1, keepdims=True)
        n_out = np.where(nn > 1e-12, n_out / np.clip(nn, 1e-12, None), n_in)
        return sd, np.where(inside[:, None], n_in, n_out)

    def _sdf_box(self, loc: np.ndarray, half: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        terms, normals = [], []
        for k in range(3):
            sgn = np.where(loc[:, k] >= 0.0, 1.0, -1.0)
            terms.append(np.abs(loc[:, k]) - half[k])
            n = np.zeros((len(loc), 3))
            n[:, k] = sgn
            normals.append(n)
        return self._combine(terms, normals)

    def _sdf_tube(self, loc: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        t = self.prim
        x, y, z = loc[:, 0], loc[:, 1], loc[:, 2]
        rho = np.hypot(x, y)
        phi = np.arctan2(y, x)
        radial = np.column_stack([x, y, np.zeros(len(x))]) / np.clip(rho, 1e-9, None)[:, None]
        # the cut's height where the point IS (a saddle's varies across the pipe by up to
        # 4.5 mm over S3's bore: evaluated at the bore radius, R2's surface under S3's bore
        # read as 3.6 mm inside S3); clipped at the outer radius, past which the radial
        # term decides and a saddle cut need not exist
        base = t.base_height(phi, np.clip(rho, 0.0, t.r_outer_mm))
        cut = t.base_cut
        if cut is None:
            n_base = np.tile([0.0, 0.0, -1.0], (len(loc), 1))
        elif cut["kind"] == "plane":
            nl = np.asarray(cut["n_local"], float)
            nl = nl / np.linalg.norm(nl)
            n_base = np.tile(nl if nl[2] < 0 else -nl, (len(loc), 1))
        else:                                       # the saddle: towards the cut cylinder's axis
            p0 = np.asarray(cut["point_local"], float)
            m = np.asarray(cut["axis_local"], float)
            m = m / np.linalg.norm(m)
            v = np.column_stack([x, y, base]) - p0
            u = v - (v @ m)[:, None] * m
            n_base = -u / np.clip(np.linalg.norm(u, axis=1, keepdims=True), 1e-9, None)
        # the distance to the cut along its normal ~ the axial gap x the normal's axial part
        d_base = (base - z) * np.clip(np.abs(n_base[:, 2]), 0.2, 1.0)
        # the bore is HOLLOW: a plate under a pipe's bore touches nothing (with the bore
        # solid, E2 tilted 2.6 deg on its plate made the plate read 4.3 mm "inside" E2 and
        # refine_pose refused it, 2026-10-15). The planner's boxes stay solid.
        terms = [rho - t.r_outer_mm, t.r_inner_mm - rho, z - float(t.length_mm), d_base]
        normals = [radial, -radial, np.tile([0.0, 0.0, 1.0], (len(loc), 1)), n_base]
        return self._combine(terms, normals)

    def _sdf_band(self, loc: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        b = self.prim
        xy = loc[:, :2]
        _, k = self._tree.query(xy)
        P, nrm, tan = self._P[k], self._nrm[k], self._tan[k]
        s = np.einsum("ij,ij->i", xy - P, nrm)                         # offset across the band
        lo, hi = float(b.offset_lo_mm), float(b.offset_hi_mm)
        d_hi, d_lo = s - hi, lo - s
        d_off = np.maximum(d_hi, d_lo)
        n_off = np.where((d_hi >= d_lo)[:, None], nrm, -nrm)
        z = loc[:, 2]
        d_z = np.maximum(float(b.z0_mm) - z, z - float(b.z1_mm))
        n_z = np.where((z - float(b.z1_mm) >= float(b.z0_mm) - z)[:, None],
                       [0.0, 0.0, 1.0], [0.0, 0.0, -1.0])
        terms = [d_off, d_z]
        normals = [np.column_stack([n_off, np.zeros(len(xy))]), n_z]
        if not b.spine.closed:                                         # the end caps
            u = np.einsum("ij,ij->i", xy - P, tan)
            end = (k == 0) | (k == len(self._P) - 1)
            sgn = np.where(k == 0, -1.0, 1.0)
            d_u = np.where(end, sgn * u, -np.inf)
            terms.append(d_u)
            normals.append(np.column_stack([sgn[:, None] * tan, np.zeros(len(xy))]))
        return self._combine(terms, normals)

    # -------------------------------------------------------------- planning boxes -----
    def boxes(self, T_world_cad_m: np.ndarray, label: str = "A") -> list[dict[str, Any]]:
        """The near-exact collision boxes at a pose (metres, world): `boxes_from_parts`."""
        from .collision import boxes_from_parts
        from .seam_from_registration import posed_parts
        prim = posed_parts([(self.name, np.asarray(T_world_cad_m, float))], self._reg,
                           pose_units="m", weldgen_path=self.weldgen_path)[0]
        prim.id = label
        return boxes_from_parts([prim])


class MeshShape:
    """A part WITHOUT a registry entry, as its own watertight mesh (2026-12-16).

    The Phase 9 parts are scanned: a hand-cut pipe or profile fits no ideal primitive to the
    registry's 0.05 mm, so such a part used to be judged by the bounding box of its model in
    the model's own axes - which for a scan are not the part's axes (RF60, a 60 mm profile: a
    box of 119 x 119 x 134 mm). The mesh itself is the shape instead: the same two answers as
    `Shape`, from Open3D's ray-casting scene.

      * `sdf(points)`: signed distance to the mesh (metres, negative inside the material)
        and the outward normal there. The scans are shells with a wall, so a bore is hollow,
        as in `Shape`;
      * `boxes(T)`: ONE tight box (the principal axes of the vertices) for the planner's
        collision test, marked `loose` so it does not hide the part's own surface.

    What it is not: the part. The scans are of the OUTER surface, thickened to a wall in the
    scanning software (the user, 2026-12-16), so the inner surface and `gauge_mm` are that
    software's, not measurements; and a 0.8 mm sheet bends, so its scanned bow is the bow it
    had on the scanner."""

    kind = "Mesh"
    prim = None
    entry = None
    symmetry_axis = None

    def __init__(self, name: str, verts_mm: np.ndarray, faces):
        import open3d as o3d
        self.name = name
        self._o3d = o3d
        v = np.asarray(verts_mm, np.float64)
        tri = []
        for f in faces:
            tri += [(f[0], f[i], f[i + 1]) for i in range(1, len(f) - 1)]
        self._v, self._tri = v, np.asarray(tri, np.int64)
        e = np.sort(np.vstack([self._tri[:, [0, 1]], self._tri[:, [1, 2]], self._tri[:, [2, 0]]]), axis=1)
        _, counts = np.unique(e, axis=0, return_counts=True)
        self.watertight = bool(len(counts) and np.all(counts == 2))
        self._scene = o3d.t.geometry.RaycastingScene()
        self._scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(self._tri.astype(np.uint32)))
        a, b, c = v[self._tri[:, 0]], v[self._tri[:, 1]], v[self._tri[:, 2]]
        n = np.cross(b - a, c - a)
        self._area = 0.5 * np.linalg.norm(n, axis=1)
        self._fn = n / np.clip(np.linalg.norm(n, axis=1, keepdims=True), 1e-12, None)
        # the principal axes of the surface: the tight box's axes
        cen = (self._area[:, None] * (a + b + c) / 3.0).sum(0) / max(self._area.sum(), 1e-12)
        _, _, vt = np.linalg.svd(v - cen, full_matrices=False)
        R = vt.T
        if np.linalg.det(R) < 0:
            R[:, 2] = -R[:, 2]
        loc = (v - cen) @ R
        lo, hi = loc.min(0), loc.max(0)
        self._box_R, self._box_c, self._box_half = R, cen + R @ ((lo + hi) / 2.0), (hi - lo) / 2.0
        self._cen = cen
        self._gauge = None
        self._twins = None
        self._tube = False                 # not fitted yet (None: not a pipe)

    def sdf(self, p_cad_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(signed distance (m), outward normal (CAD frame)) of points in the CAD frame."""
        o3d = self._o3d
        p = np.atleast_2d(np.asarray(p_cad_m, float)) * 1000.0
        q = o3d.core.Tensor(p.astype(np.float32))
        sd = self._scene.compute_signed_distance(q).numpy().astype(float)
        cp = self._scene.compute_closest_points(q)
        near = cp["points"].numpy().astype(float)
        n = p - near
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        # outward: away from the surface outside, back towards it inside; on the surface the face's own
        n = np.where(ln > 1e-4, np.sign(sd)[:, None] * n / np.clip(ln, 1e-9, None), self._fn[cp["primitive_ids"].numpy()])
        return sd / 1000.0, n

    def first_hit(self, origins_cad_m: np.ndarray, dirs_cad: np.ndarray) -> np.ndarray:
        """Distance (m) along each ray (CAD frame, unit directions) to the mesh; inf = none."""
        o3d = self._o3d
        rays = np.hstack([np.atleast_2d(origins_cad_m) * 1000.0, np.atleast_2d(dirs_cad)]).astype(np.float32)
        return self._scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy().astype(float) / 1000.0

    @property
    def gauge_mm(self) -> float:
        """The wall of the mesh: the median distance from the surface, inwards, to the
        opposite surface. For a thickened scan this is the thickening that was typed in."""
        if self._gauge is None:
            o3d = self._o3d
            rng = np.random.default_rng(0)
            k = rng.choice(len(self._tri), min(600, len(self._tri)), p=self._area / self._area.sum())
            c = self._v[self._tri[k]].mean(axis=1)
            rays = np.hstack([c - 1e-3 * self._fn[k], -self._fn[k]]).astype(np.float32)
            t = self._scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            t = t[np.isfinite(t)]
            self._gauge = float(np.median(t)) if len(t) else float(2.0 * self._box_half.min())
        return self._gauge

    def near_symmetries(self, step_deg: float = 15.0, near_mm: float = 1.0, near_fraction: float = 0.9,
                        differ_mm: float = 2.0) -> list[dict[str, Any]]:
        """The turns that put the part ALMOST onto itself, but not exactly: the poses a
        one-view registration cannot tell apart and that are still different parts in the
        scene. A pipe with one square and one cut end: turned end for end its wall is the
        same wall and only the ends differ (S42, 2026-12-16: registered upside down in two
        of four captures, and the multi-view fit was as good either way, fitness 0.52 against
        0.50, because the ends are a few per cent of the surface).

        Returns classes, each `{"label", "F" (4x4, model frame, metres), "spins": [(deg,
        S 4x4), ...]}`: the candidate model turns are `F @ S`. The first class is the part as
        it is (F = identity; its spins are turns about its own axis that change it). Empty
        when no turn does both: lies within `near_mm` on `near_fraction` of the surface AND
        moves some of it by more than `differ_mm` (an exact symmetry needs no deciding).

        The axes tried are those of the surface NORMALS (a pipe's axis is the direction no
        normal points along), not of the vertices: a cut end pulls the vertices' axes 1-2 deg
        off, which is 2-4 mm at the ends after a half turn. Each turn is then settled onto
        the mesh itself (a few damped point-to-plane steps) before it is judged."""
        if self._twins is not None:
            return self._twins
        o3d = self._o3d
        rng = np.random.default_rng(0)
        n = 3000
        k = rng.choice(len(self._tri), n, p=self._area / self._area.sum())
        r = rng.random((n, 2))
        s = np.sqrt(r[:, :1])
        a, b, c = (self._v[self._tri[k, i]] for i in range(3))
        P = (1 - s) * a + s * (1 - r[:, 1:]) * b + s * r[:, 1:] * c
        cen = self._cen
        rho = float(np.percentile(np.linalg.norm(P - cen, axis=1), 90))

        def rot(axis: np.ndarray, deg: float) -> np.ndarray:
            x, y, z = axis
            K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            t = np.radians(deg)
            return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K

        def about_centre(Rg: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            return Rg, cen - Rg @ cen

        def settle(Rg: np.ndarray, tg: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            """(R, t, distances): the turn after settling onto the mesh. Damped, so what the
            surface does not hold (a pipe's spin, its slide along the axis) stays as given."""
            for it in range(8):
                Q = P @ Rg.T + tg
                cp = self._scene.compute_closest_points(o3d.core.Tensor(Q.astype(np.float32)))
                near, fn = cp["points"].numpy().astype(float), self._fn[cp["primitive_ids"].numpy()]
                dist = np.linalg.norm(Q - near, axis=1)
                m = dist < (3.0 if it < 4 else 1.5)
                if m.sum() < 0.5 * n:
                    break
                res = np.einsum("ij,ij->i", Q[m] - near[m], fn[m])
                J = np.hstack([np.cross(Q[m] - cen, fn[m]) / rho, fn[m]])
                A = J.T @ J
                x = -np.linalg.solve(A + 1e-2 * np.trace(A) / 6.0 * np.eye(6), J.T @ res)
                w = x[:3] / rho
                ang = float(np.linalg.norm(w))
                dR = rot(w / ang, np.degrees(ang)) if ang > 1e-12 else np.eye(3)
                Rg, tg = dR @ Rg, dR @ (tg - cen) + cen + x[3:]
            q = o3d.core.Tensor((P @ Rg.T + tg).astype(np.float32))
            return Rg, tg, np.abs(self._scene.compute_signed_distance(q).numpy())

        def judge(Rg: np.ndarray):
            R1, t1, d = settle(*about_centre(Rg))
            return bool(np.mean(d < near_mm) >= near_fraction), bool(np.percentile(d, 99.5) > differ_mm), R1, t1

        C = (self._area[:, None, None] * self._fn[:, :, None] * self._fn[:, None, :]).sum(0)
        axes = [v for v in np.linalg.eigh(C)[1].T]
        angles = np.arange(step_deg, 360.0 - 1e-6, step_deg)
        valid = [[float(t) for t in angles if judge(rot(ax, t))[0]] for ax in axes]
        k_spin = int(np.argmax([len(v) for v in valid]))
        long_dir = self._box_R[:, int(np.argmax(self._box_half))]
        if len(valid[k_spin]) >= 2:           # more turns than the half turn alone: an axis to spin about
            spins = [0.0] + valid[k_spin]
            along = abs(float(axes[k_spin] @ long_dir)) > 0.9
            flips = [("as registered", np.eye(3)),
                     ("turned end for end" if along else "turned over", rot(axes[(k_spin + 1) % 3], 180.0))]
        else:
            spins, k_spin = [0.0], 0
            flips = [("as registered", np.eye(3))] + [
                ("turned half a turn about its long axis" if abs(float(ax @ long_dir)) > 0.9
                 else "turned half a turn about a short axis", rot(ax, 180.0)) for ax in axes]

        def as_T(Rg: np.ndarray, tg: np.ndarray) -> np.ndarray:
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = Rg, tg / 1000.0
            return T

        classes, decide = [], False
        for label, F in flips:
            members = []
            for t in spins:
                G = F @ rot(axes[k_spin], t)
                same = label == "as registered" and t == 0.0
                if same:
                    members.append((0.0, np.eye(4)))
                    continue
                near, differs, R1, t1 = judge(G)
                if near and differs:
                    members.append((float(t), as_T(R1, t1)))      # the whole turn F @ S, settled
                    decide = True
            if members:
                classes.append({"label": label, "turns": members})
        self._twins = classes if decide else []
        return self._twins

    # -------------------------------------------------------------- as a round pipe -----
    def tube(self) -> Optional[dict[str, Any]]:
        """The part as a round pipe, when it is one (2026-12-17): the generator's tube fitted
        to the scan (`scan_primitives.fit_tube`; cached by the mesh, ~2 s the first time), with
        the RIM of its base (cut) end. None for anything else (a sheet, a box profile, a ring
        cut open). Keys: `T` (tube frame in the CAD frame, mm: +z along the axis from the base
        end), `r_outer_mm`, `length_mm`, `base_cut` (None, or the plane / cylinder of a cut
        end), `base_kind` and `rim` ((n, 3) points of the base end's outer edge, tube frame, mm)."""
        if self._tube is False:
            self._tube = _fit_tube_cached(self._v, self._tri)
        return self._tube

    def filled_sdf(self, p_cad_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """`sdf` with a pipe's bore FILLED, for judging a NEIGHBOUR against this part: a
        branch that sinks through the run pipe's 2 mm wall into its bore is 5 mm inside the
        pipe, not 1 mm inside its wall (2026-12-17: S42 and S60 sank 3 to 5 mm into R101 and
        the overlap rule, seeing half the wall at most, let them). The filled pipe is the solid
        between the outer wall, the top end and the base end's cut surface, so a saddle's
        fishmouth stays open: the run pipe sits in it. Anything that is not a pipe: `sdf`."""
        t = self.tube()
        if t is None:
            return self.sdf(p_cad_m)
        T = t["T"]
        p = np.atleast_2d(np.asarray(p_cad_m, float)) * 1000.0
        q = (p - T[:3, 3]) @ T[:3, :3]
        r = np.hypot(q[:, 0], q[:, 1])
        phi = np.arctan2(q[:, 1], q[:, 0])
        z0 = _base_height(t, phi)
        d = np.stack([r - t["r_outer_mm"], z0 - q[:, 2], q[:, 2] - t["length_mm"]], axis=1)
        k = np.argmax(d, axis=1)
        sd = d[np.arange(len(q)), k]
        radial = np.stack([q[:, 0], q[:, 1], np.zeros(len(q))], axis=1) / np.clip(r, 1e-9, None)[:, None]
        n_loc = np.where((k == 0)[:, None], radial, np.where((k == 1)[:, None], [0.0, 0.0, -1.0], [0.0, 0.0, 1.0]))
        outside = sd > 0
        if outside.any():                      # out of the solid: the mesh's own distance is the true one
            sd_m, n_m = self.sdf(p_cad_m)
            sd_o = sd_m * 1000.0
            sd = np.where(outside, np.maximum(sd, np.abs(sd_o)), sd)
        return sd / 1000.0, n_loc @ T[:3, :3].T

    def boxes(self, T_world_cad_m: np.ndarray, label: str = "A") -> list[dict[str, Any]]:
        T = np.asarray(T_world_cad_m, float)
        return [{"name": f"part_{label}", "type": "box", "centre": T[:3, :3] @ (self._box_c / 1000.0) + T[:3, 3],
                 "R": T[:3, :3] @ self._box_R, "half": self._box_half / 1000.0, "group": "scene", "loose": True}]


_TUBE_CACHE: dict[str, Any] = {}


def _fit_tube_cached(v: np.ndarray, tri: np.ndarray) -> Optional[dict[str, Any]]:
    """`MeshShape.tube`, fitted once per mesh (the node builds its shapes anew for every run)."""
    import hashlib
    key = hashlib.sha1(np.ascontiguousarray(v, np.float32).tobytes() + np.ascontiguousarray(tri, np.int64).tobytes()).hexdigest()
    if key in _TUBE_CACHE:
        return _TUBE_CACHE[key]
    out = None
    try:
        import trimesh
        from . import scan_primitives as sp
        from .seam_from_registration import import_weldgen
        import_weldgen()                   # the fit uses the generator's tube (weld_generator on the path)
        mesh = trimesh.Trimesh(v, tri, process=False)
        e = sp.fit_tube(mesh)
        if e.get("primitive") == "tube":
            T = np.asarray(e["T_cad_prim"], float)
            p = e["params"]
            q = (v - T[:3, 3]) @ T[:3, :3]
            r = np.hypot(q[:, 0], q[:, 1])
            on = np.abs(r - p["r_outer_mm"]) < 0.6
            ang = np.sort(np.arctan2(q[on, 1], q[on, 0]))
            full = len(ang) > 50 and np.diff(np.r_[ang, ang[0] + 2 * np.pi]).max() < np.radians(30.0)
            if full and e["fit"]["outer_wall_mm"]["p95"] < 1.0:     # a whole pipe, not a ring cut open
                out = {"T": T, "r_outer_mm": float(p["r_outer_mm"]), "length_mm": float(p["length_mm"]),
                       "base_cut": p.get("base_cut"), "base_kind": e["base_end"], "rim": _rim(q[on], p["r_outer_mm"])}
    except Exception:  # noqa: BLE001 - no trimesh or weldgen: not a pipe as far as anyone here knows
        out = None
    _TUBE_CACHE[key] = out
    return out


def _rim(q_outer: np.ndarray, r_o: float, n_bins: int = 120) -> np.ndarray:
    """The base end's outer edge, tube frame: per sector round the axis, the outer-wall vertex
    nearest the base end (lowest z)."""
    phi = np.arctan2(q_outer[:, 1], q_outer[:, 0])
    k = np.floor((phi + np.pi) / (2 * np.pi) * n_bins).astype(int) % n_bins
    low = q_outer[:, 2] < np.percentile(q_outer[:, 2], 50)
    out = []
    for b in range(n_bins):
        m = low & (k == b)
        if m.any():
            out.append(q_outer[np.flatnonzero(m)[np.argmin(q_outer[m, 2])]])
    return np.asarray(out)


def _base_height(t: dict[str, Any], phi: np.ndarray) -> np.ndarray:
    """z of the base end's cut at angle phi on the outer wall (tube frame, mm); 0 when square."""
    cut = t["base_cut"]
    if cut is None:
        return np.zeros(len(phi))
    from weldgen.geom import Tube
    try:
        return Tube("A", "workpiece", 0, t["r_outer_mm"], min(1.0, 0.5 * t["r_outer_mm"]), t["length_mm"], np.eye(4),
                    base_cut=cut).base_height(phi, t["r_outer_mm"])
    except ValueError:
        return np.zeros(len(phi))


#: A registry entry describes its CAD when every CAD vertex lies this close to the
#: primitive (they verify at 0.00-0.07 mm). A CAD replaced after the registry was built
#: does not: 2026-10-15 the new 220 x 220 x 5.5 mm plate kept the old 256 x 249 x 8 mm
#: entry, turned 90 deg, and mode A found no seam at all, silently.
STALE_TOL_MM = 0.5


def mesh_deviation_mm(shape: "Shape", mesh_path) -> float:
    """How far the CAD file's vertices lie from the registered primitive (mm)."""
    from .icp import load_ply_mesh
    v, _ = load_ply_mesh(Path(mesh_path))
    scale = 1e-3 if np.abs(v).max() > 5 else 1.0
    sd, _ = shape.sdf(np.asarray(v, float) * scale)
    return float(np.abs(sd).max() * 1000.0)


def stale_entries(models_dir, names, weldgen_path: Optional[str] = None,
                  tol_mm: float = STALE_TOL_MM) -> dict[str, float]:
    """{model name: deviation mm} for the parts whose registry entry no longer describes
    their CAD file (the CAD changed after `build_weldgen_registry.py`)."""
    out = {}
    for n, shape in load_shapes(models_dir, names, weldgen_path, check=False, mesh_fallback=False).items():
        if shape is None:
            continue
        dev = mesh_deviation_mm(shape, Path(models_dir) / n)
        if dev > tol_mm:
            out[n] = dev
    return out


def _mesh_shape(models_dir, name: str) -> Optional[MeshShape]:
    """The part's own mesh as its shape, when it is watertight and Open3D is there."""
    path = Path(models_dir) / name
    if not path.is_file():
        return None
    try:
        from .icp import load_ply_mesh
        v, f = load_ply_mesh(path)
        v = np.asarray(v, float)
        shape = MeshShape(name, v if np.abs(v).max() > 5 else v * 1000.0, f)
    except Exception:  # noqa: BLE001 - no Open3D, an unreadable file: the box stays
        return None
    return shape if shape.watertight else None


def load_shapes(models_dir, names, weldgen_path: Optional[str] = None, check: bool = True,
                notes: Optional[dict[str, str]] = None, mesh_fallback: bool = True) -> dict[str, Optional[Shape]]:
    """{model name: Shape, MeshShape or None}. A part with a usable entry in
    `<models_dir>/weldgen_objects.json` gets its registered `Shape`. With `check`, an entry
    that no longer describes its CAD file (a vertex more than `STALE_TOL_MM` off) is not
    used; `notes` collects why. A part left without one gets its own mesh as its shape
    (`MeshShape`, with `mesh_fallback`) when the mesh is watertight and Open3D is there;
    else None, and it keeps its bounding box."""
    out: dict[str, Optional[Shape]] = {n: None for n in names}
    path = Path(models_dir) / REGISTRY_NAME
    try:
        reg = json.loads(path.read_text()) if path.is_file() else {}
    except (OSError, ValueError):
        reg = {}
    parts = reg.get("parts", reg)
    out = _registered(models_dir, names, parts, weldgen_path, check, notes, out)
    if mesh_fallback:                    # a part with no usable entry: its own mesh, when watertight
        for n in names:
            if out[n] is None:
                out[n] = _mesh_shape(models_dir, n)
    return out


def _registered(models_dir, names, parts, weldgen_path, check, notes, out):
    for n in names:
        entry = parts.get(Path(n).stem)
        if not entry or not entry.get("primitive"):
            continue
        try:
            shape = Shape(n, entry, weldgen_path)
        except Exception:  # noqa: BLE001 - a broken entry or no weldgen: the box stays
            continue
        if check and (Path(models_dir) / n).is_file():
            dev = mesh_deviation_mm(shape, Path(models_dir) / n)
            if dev > STALE_TOL_MM:
                if notes is not None:
                    notes[n] = (f"registry entry stale (the CAD is {dev:.0f} mm off it): judged by its "
                                "own mesh or bounding box - run scripts/build_weldgen_registry.py --verify")
                continue
        out[n] = shape
    return out
