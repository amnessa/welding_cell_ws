"""The generator's primitives FITTED to scanned parts (2026-12-16, step 4 of the mesh route).

The cell works on the scan meshes themselves (`part_shapes.MeshShape`, `mesh_seams`). What
the meshes cannot give is what the generator's tiers are made of: a part as a primitive
with a handful of dimensions. Those are needed for two things only:

  * the synthetic TWIN of a real configuration (the same parts as primitives, at the same
    poses), and
  * the FLAGS: is a real part inside the range the generator draws from, or an extension.

`weldgen_registry` derives primitives from CAD meshes and refuses anything that is more
than 0.05 mm off: right for CAD, wrong for a scan of a hand-cut part (it accepts 2 of the
25 scans, at any tolerance up to 3 mm, because it wants exact face directions). This module
fits instead, and REPORTS the misfit rather than refusing on it.

Its entries have the registry's format (`primitive`, `params`, `T_cad_prim`), plus a `fit`
block. They are NOT written into `weldgen_objects.json`: with an entry there the cell
would compute its seams from the ideal shape (mode A) instead of from the scan.

What is fitted from what:

  * only the OUTER surface is measured. The scans are of the outside, given a wall in the
    scanning software, so `wall_mm` is that software's number and is marked as such;
  * a pipe's end is read from its RIM: the edge of the outer wall, height against angle
    round the pipe. Flat, a plane (a mitre) or a cylinder (a saddle, by the generator's own
    `Tube.base_height`) - the simplest that fits;
  * an end whose rim is an exact plane (to 0.02 mm) was not scanned: the part stood on
    it and the scan was cut there. Its tilt is the cut plane's, and the length is to it.

Covered so far: round pipes (`fit_tube`) and arc bands cut from a pipe (`fit_arc_band`).
Box profiles and plates follow.
"""
from __future__ import annotations

from typing import Any, Optional, Sequence

import numpy as np

from . import weldgen_registry as wr

RIM_BIN_DEG = 4.0                 # the rim is read in sectors this wide round the pipe
FLAT_MAX_TILT_DEG = 0.6           # an end this square, and this even, is "flat"
FLAT_MAX_RMS_MM = 0.3
CROP_PLANE_RMS_MM = 0.02          # a rim this planar is a cut of the scan, not of the part
TOP_MAX_TILT_DEG = 4.0            # the primitive's top cap is flat: the squarer end, if it is this square


def _harmonics(phi: np.ndarray, h: np.ndarray, order: int) -> np.ndarray:
    A = np.column_stack([np.ones_like(phi)] + [f(k * phi) for k in range(1, order + 1) for f in (np.cos, np.sin)])
    return np.linalg.lstsq(A, h, rcond=None)[0]


def _rims(v, F, outer, q, m, e1, e2, r_o):
    """The two rims of the outer wall as (phi, h) per sector: for each end, the outermost
    height (along the axis m, from q) of the outer wall's boundary vertices in each sector.
    The boundary of the outer-wall patch, not its extreme vertices: the mesh keeps the
    edge's own vertices, and a vertex 2 mm inside the wall is not the rim."""
    # (loops of 3 or 4 vertices are single faces missing from the wall patch, not a rim)
    edge = np.unique(np.concatenate([l for l in wr._boundary_loops(F[outer]) if len(l) >= 8]))
    p = v[edge] - q
    h, phi = p @ m, np.arctan2(p @ e2, p @ e1)
    allv = (v[np.unique(F[outer])] - q) @ m
    mid = 0.5 * (allv.min() + allv.max())
    n_bins = int(round(360.0 / RIM_BIN_DEG))
    k = np.floor((phi + np.pi) / (2 * np.pi) * n_bins).astype(int) % n_bins
    out = []
    for sign in (+1.0, -1.0):
        side = sign * (h - mid) > 0
        ph, hh = [], []
        for b in range(n_bins):
            sel = side & (k == b)
            if sel.any():
                j = np.flatnonzero(sel)[np.argmax(sign * h[sel])]
                ph.append(phi[j])
                hh.append(h[j])
        ph, hh = np.asarray(ph), np.asarray(hh)
        # a hole in the wall patch leaves boundary vertices far inside: drop a sector that
        # stands more than 3 mm inside what five harmonics make of the others
        for _ in range(2):
            if len(ph) < 12:
                break
            c = _harmonics(ph, hh, 5 if len(ph) > 30 else 2)
            A = np.column_stack([np.ones_like(ph)] + [f(j * ph) for j in range(1, (len(c) - 1) // 2 + 1) for f in (np.cos, np.sin)])
            keep = sign * (hh - A @ c) > -3.0
            ph, hh = ph[keep], hh[keep]
        out.append((sign, ph, hh))
    return out


def _tube_model(r_o: float, cut: Optional[dict]):
    from weldgen.geom import Tube
    return Tube("A", "workpiece", 0, float(r_o), min(2.0, 0.5 * float(r_o)), 1000.0, np.eye(4), base_cut=cut)


def _fit_end(phi: np.ndarray, h: np.ndarray, r_o: float) -> dict[str, Any]:
    """One end from its rim, in the frame where +z runs from this end INTO the pipe (so the
    rim's heights are the base heights of a tube standing on this end). Returns the kind,
    its parameters in that frame, and the misfit of each kind tried."""
    from scipy.optimize import least_squares
    rms = lambda r: float(np.sqrt(np.mean(np.asarray(r) ** 2)))
    c1 = _harmonics(phi, h, 1)
    plane_res = h - (c1[0] + c1[1] * np.cos(phi) + c1[2] * np.sin(phi))
    tilt = float(np.degrees(np.arctan(np.hypot(c1[1], c1[2]) / r_o)))
    out = {"n_rim": int(len(phi)), "rim_spread_mm": float(np.ptp(h)), "tilt_deg": tilt,
           "rms_flat_mm": rms(h - h.mean()), "rms_plane_mm": rms(plane_res), "h_mean": float(h.mean()),
           "h_min": float(h.min())}
    nrm = np.array([-c1[1] / r_o, -c1[2] / r_o, 1.0])
    scale = float(np.linalg.norm(nrm))
    out["plane"] = {"kind": "plane", "n_local": (nrm / scale).tolist(), "d": float(c1[0] / scale)}
    # a saddle: the cut of a cylinder (the run pipe) of radius R whose axis passes under
    # this end. Start from the rim's second harmonic: along the run axis the rim is highest
    c2 = _harmonics(phi, h, 2)
    amp2 = float(np.hypot(c2[3], c2[4]))
    out["cos2_amp_mm"] = amp2
    if amp2 > 0.3 and len(phi) >= 20:
        s = 2.0 * amp2
        R0 = float(np.clip((r_o ** 2 + s ** 2) / (2.0 * s), 1.05 * r_o, 400.0))
        psi0 = 0.5 * float(np.arctan2(c2[4], c2[3]))

        def cut_of(p):
            psi, beta, e, zc, R = p
            return {"kind": "cylinder",
                    "axis_local": [float(np.cos(psi) * np.cos(beta)), float(np.sin(psi) * np.cos(beta)), float(np.sin(beta))],
                    "point_local": [float(-e * np.sin(psi)), float(e * np.cos(psi)), float(zc)], "radius_mm": float(R)}

        def resid(p):
            try:
                return _tube_model(r_o, cut_of(p)).base_height(phi, r_o) - h
            except ValueError:                             # the pipe misses the run cylinder
                return np.full(len(phi), 50.0)

        best = None
        for beta0 in (0.0, np.radians(tilt), -np.radians(tilt)):
            p0 = [psi0, beta0, 0.0, float(h.max() - R0), R0]
            lo = [psi0 - np.pi / 2, -np.radians(50), -0.6 * R0, -np.inf, 1.02 * r_o]
            hi = [psi0 + np.pi / 2, np.radians(50), 0.6 * R0, np.inf, 500.0]
            try:
                s_ = least_squares(resid, p0, bounds=(lo, hi), loss="soft_l1", f_scale=0.5)
            except ValueError:
                continue
            if best is None or rms(s_.fun) < rms(best.fun):
                best = s_
        if best is not None and rms(best.fun) < 40.0:
            out["rms_cylinder_mm"] = rms(resid(best.x))
            out["cylinder"] = cut_of(best.x)
            out["saddle"] = {"run_radius_mm": float(best.x[4]), "branch_tilt_deg": float(np.degrees(best.x[1])),
                             "offset_mm": float(best.x[2])}
    if tilt < FLAT_MAX_TILT_DEG and out["rms_flat_mm"] < FLAT_MAX_RMS_MM:
        out["kind"] = "flat"
    elif "rms_cylinder_mm" in out and out["rms_cylinder_mm"] < 0.7 * out["rms_plane_mm"] \
            and out["rms_plane_mm"] - out["rms_cylinder_mm"] > 0.15:
        out["kind"] = "cylinder"
    else:
        out["kind"] = "plane"
    out["rms_mm"] = out[{"flat": "rms_flat_mm", "plane": "rms_plane_mm", "cylinder": "rms_cylinder_mm"}[out["kind"]]]
    # a rim that is an exact plane was made by the scanning software, not by a saw
    out["scan_cut"] = bool(out["rms_plane_mm"] < CROP_PLANE_RMS_MM)
    return out


def fit_tube(mesh) -> dict[str, Any]:
    """A `tube` entry (registry format) fitted to the scan of a round pipe, with a `fit`
    block; or `{"primitive": None, "reason": ...}`.

    The frame is the generator's (SCHEMA 2.2): +z along the axis from the base end to the
    top cap, the base's lowest point at z = 0. The TOP is the squarer end and is modelled
    flat (what it is off square by is in `fit.top`); the BASE is the other end, flat, a
    plane or a cylinder, whichever its rim says."""
    v = np.asarray(mesh.vertices, float)
    F = np.asarray(mesh.faces)
    n = np.asarray(mesh.face_normals, float)
    a = wr._sweep_axis(mesh)
    lat = np.abs(n @ a) < 0.25
    if lat.sum() < 100:
        return {"primitive": None, "reason": "no wall along one axis"}
    B = wr._frame(a, wr._cad_hint(a), np.zeros(3))[:3, :3]
    c2 = wr._circle_fit((v[np.unique(F[lat])] @ B)[:, :2])
    q = B @ np.array([c2[0], c2[1], 0.0])
    cen = v[F].mean(axis=1)
    rad = (cen - q) - np.outer((cen - q) @ a, a)
    rad /= np.clip(np.linalg.norm(rad, axis=1, keepdims=True), 1e-9, None)
    facing = np.einsum("ij,ij->i", n, rad)
    outer, inner = lat & (facing > 0.7), lat & (facing < -0.7)
    if outer.sum() < 100:
        return {"primitive": None, "reason": "no outer wall"}
    vo = v[np.unique(F[outer])]
    cyl = wr._fit_cylinder(vo, n[outer])
    for _ in range(2):                                         # once more without the burrs
        rho = np.linalg.norm(np.cross(vo - cyl["point"], cyl["axis"]), axis=1)
        dev = np.abs(rho - cyl["radius_mm"])
        keep = dev < max(3.0 * np.percentile(dev, 75), 0.3)
        cyl = wr._fit_cylinder(vo[keep], n[outer])
    m, q, r_o = wr._unit(cyl["axis"]), cyl["point"], float(cyl["radius_mm"])
    if m @ a < 0:
        m = -m
    e1 = wr._unit(B[:, 0] - (B[:, 0] @ m) * m)
    e2 = np.cross(m, e1)
    po = vo - q
    rho = np.hypot(po @ e1, po @ e2)
    dev = np.abs(rho - r_o)
    oval = _harmonics(np.arctan2(po @ e2, po @ e1), rho, 2)
    r_i = None
    if inner.sum() > 50:
        pi_ = v[np.unique(F[inner])] - q
        r_i = float(np.median(np.hypot(pi_ @ e1, pi_ @ e2)))
    wall = float(r_o - r_i) if r_i is not None and 0.2 < r_o - r_i < r_o else None
    if wall is None:
        return {"primitive": None, "reason": "no inner wall to take a wall thickness from"}

    ends = []
    for sign, phi, h in _rims(v, F, outer, q, m, e1, e2, r_o):
        if len(phi) < 12:
            return {"primitive": None, "reason": "an end without a rim"}
        # this end's own frame: +z into the pipe; for the -m end that is +m itself. For the +m
        # end the frame is turned half a turn about e1 (z -> -m, y -> -e2): phi -> -phi, h -> -h
        ends.append({"sign": sign, **_fit_end(phi if sign < 0 else -phi, h if sign < 0 else -h, r_o)})
    square = [e for e in ends if e["tilt_deg"] < TOP_MAX_TILT_DEG and e["kind"] != "cylinder"]
    if not square:
        return {"primitive": None, "reason": "no square end for the top cap (both ends are cut)"}
    top = min(square, key=lambda e: e["tilt_deg"])
    base = ends[1] if top is ends[0] else ends[0]

    # the base's frame: z from the base into the pipe; x = e1, y = +-e2 as that end was read
    z = -base["sign"] * m
    x, y = e1, (e2 if base["sign"] < 0 else -e2)
    cut = None if base["kind"] == "flat" else dict(base[base["kind"]])
    model = _tube_model(r_o, cut)
    grid = np.linspace(-np.pi, np.pi, 721)
    z_min = float(model.base_height(grid, r_o).min()) if cut is not None else base["h_mean"]
    origin = q + z_min * z
    if cut is not None and cut["kind"] == "plane":
        cut["d"] = float(cut["d"] - cut["n_local"][2] * z_min)
    elif cut is not None:
        cut["point_local"] = [cut["point_local"][0], cut["point_local"][1], float(cut["point_local"][2] - z_min)]
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, origin
    length = float(-top["h_mean"] - z_min)                     # the top's mean rim, in the base's frame
    if length <= 0:
        return {"primitive": None, "reason": "the ends are the wrong way round"}
    params: dict[str, Any] = {"r_outer_mm": r_o, "wall_mm": wall, "length_mm": length}
    if cut is not None:
        params["base_cut"] = cut
    end_fit = lambda e: {k: (round(val, 3) if isinstance(val, float) else val) for k, val in e.items()
                         if k in ("kind", "n_rim", "rim_spread_mm", "tilt_deg", "rms_mm", "rms_flat_mm", "rms_plane_mm",
                                  "rms_cylinder_mm", "cos2_amp_mm", "saddle", "scan_cut")}
    return {"primitive": "tube", "params": params, "T_cad_prim": T.tolist(), "approx": "fitted to a scan",
            "base_end": base["kind"],
            "fit": {"outer_wall_mm": {"p50": float(np.percentile(dev, 50)), "p95": float(np.percentile(dev, 95)),
                                      "max": float(dev.max()), "n": int(len(dev))},
                    "ovality_mm": float(np.hypot(oval[3], oval[4])),
                    "wall_is": "the scanning software's thickening, not a measurement",
                    "base": end_fit(base), "top": end_fit(top)}}


def _outer_wall(mesh):
    """(v, F, n, outer faces, inner faces, axis m, axis point q, r_o, e1, e2, outer vertices):
    the cylinder through the outer wall of a pipe or of a piece of one."""
    v = np.asarray(mesh.vertices, float)
    F = np.asarray(mesh.faces)
    n = np.asarray(mesh.face_normals, float)
    a = wr._sweep_axis(mesh)
    lat = np.abs(n @ a) < 0.25
    if lat.sum() < 100:
        return None
    B = wr._frame(a, wr._cad_hint(a), np.zeros(3))[:3, :3]
    c2 = wr._circle_fit((v[np.unique(F[lat])] @ B)[:, :2])
    q = B @ np.array([c2[0], c2[1], 0.0])
    cen = v[F].mean(axis=1)
    rad = (cen - q) - np.outer((cen - q) @ a, a)
    rad /= np.clip(np.linalg.norm(rad, axis=1, keepdims=True), 1e-9, None)
    facing = np.einsum("ij,ij->i", n, rad)
    outer, inner = lat & (facing > 0.7), lat & (facing < -0.7)
    if outer.sum() < 100:
        return None
    vo = v[np.unique(F[outer])]
    cyl = wr._fit_cylinder(vo, n[outer])
    for _ in range(2):
        rho = np.linalg.norm(np.cross(vo - cyl["point"], cyl["axis"]), axis=1)
        dev = np.abs(rho - cyl["radius_mm"])
        cyl = wr._fit_cylinder(vo[dev < max(3.0 * np.percentile(dev, 75), 0.3)], n[outer])
    m, q = wr._unit(cyl["axis"]), cyl["point"]
    if m @ a < 0:
        m = -m
    e1 = wr._unit(B[:, 0] - (B[:, 0] @ m) * m)
    return v, F, n, outer, inner, m, q, float(cyl["radius_mm"]), e1, np.cross(m, e1), vo


def fit_arc_band(mesh) -> dict[str, Any]:
    """A `swept_slab` entry (registry format) for a piece of pipe wall: a band of the wall's
    thickness along a circular arc, as high as the ring it was cut from. The generator's
    swept stiffener (D29 #6) with an arc for its spine: the spine is the middle of the wall,
    the band `-wall/2 .. +wall/2` about it, `z0 = 0` at one edge and `z1` at the other.

    Frame: +z along the pipe's axis, x from the axis to the middle of the arc, the origin on
    the axis at the lower edge."""
    got = _outer_wall(mesh)
    if got is None:
        return {"primitive": None, "reason": "no wall round one axis"}
    v, F, n, outer, inner, m, q, r_o, e1, e2, vo = got
    po = vo - q
    mid = wr._unit(e1 * np.mean(po @ e1) + e2 * np.mean(po @ e2))      # towards the arc's middle
    x, y = mid, np.cross(m, mid)
    phi, h, rho = np.arctan2(po @ y, po @ x), po @ m, np.hypot(po @ x, po @ y)
    dev = np.abs(rho - r_o)
    if inner.sum() < 50:
        return {"primitive": None, "reason": "no inner wall to take a thickness from"}
    pi_ = v[np.unique(F[inner])] - q
    wall = float(r_o - np.median(np.hypot(pi_ @ x, pi_ @ y)))
    if not 0.2 < wall < r_o:
        return {"primitive": None, "reason": f"wall {wall:.2f} mm"}
    # the four edges, from the boundary of the outer-wall patch
    edge = np.unique(np.concatenate([l for l in wr._boundary_loops(F[outer]) if len(l) >= 8]))
    pe = v[edge] - q
    ephi, eh = np.arctan2(pe @ y, pe @ x), pe @ m
    lo_phi, hi_phi, lo_h, hi_h = np.percentile(phi, 0.5), np.percentile(phi, 99.5), np.percentile(h, 0.5), np.percentile(h, 99.5)
    rms = lambda r: float(np.sqrt(np.mean(np.asarray(r) ** 2)))

    def outermost(along, across, sign, step, keep):
        """Per step along an edge, the vertex farthest out across it: (along, across) pairs."""
        k = np.floor(along / step).astype(int)
        xs, ys = [], []
        for b_ in np.unique(k[keep]):
            sel = keep & (k == b_)
            j = np.flatnonzero(sel)[np.argmax(sign * across[sel])]
            xs.append(along[j])
            ys.append(across[j])
        return np.asarray(xs), np.asarray(ys)

    # an edge's vertices are near that edge (a hole in the wall patch has boundary vertices
    # too); the long edges are read away from the ends, the ends over the whole height (a
    # coarse mesh has no vertex on an end but its two corners)
    near_a = np.radians(8.0)
    inside_phi = (ephi > lo_phi + np.radians(6)) & (ephi < hi_phi - np.radians(6))
    edges = {}
    for name, (xs, ys) in (("z0", outermost(ephi, eh, -1.0, np.radians(4.0), inside_phi & (eh < lo_h + 5.0))),
                           ("z1", outermost(ephi, eh, +1.0, np.radians(4.0), inside_phi & (eh > hi_h - 5.0))),
                           ("t0", outermost(eh, ephi, -1.0, 5.0, ephi < lo_phi + near_a)),
                           ("t1", outermost(eh, ephi, +1.0, 5.0, ephi > hi_phi - near_a))):
        if len(xs) < 2:
            return {"primitive": None, "reason": f"the band's {name} edge was not found"}
        c = np.polyfit(xs, ys, 1)
        scale = 1.0 if name[0] == "z" else r_o                      # an end's angle as millimetres of arc
        edges[name] = {"value": float(np.median(ys)), "rms_mm": rms(ys - np.median(ys)) * scale,
                       "rms_line_mm": rms(ys - np.polyval(c, xs)) * scale,
                       "lean_mm": float(abs(c[0]) * np.ptp(xs)) * scale, "n": int(len(xs))}
    z0, z1, t0, t1 = (edges[k]["value"] for k in ("z0", "z1", "t0", "t1"))
    r_mid = r_o - wall / 2.0
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, m, q + z0 * m
    params = {"spine": {"kind": "arc", "center_mm": [0.0, 0.0, 0.0], "u_dir": [1.0, 0.0, 0.0], "v_dir": [0.0, 1.0, 0.0],
                        "radius_mm": float(r_mid), "t0": float(t0), "t1": float(t1)},
              "offset_lo_mm": float(-wall / 2.0), "offset_hi_mm": float(wall / 2.0), "z0_mm": 0.0, "z1_mm": float(z1 - z0)}
    return {"primitive": "swept_slab", "params": params, "T_cad_prim": T.tolist(), "approx": "fitted to a scan",
            "shape": "arc_band",
            "fit": {"outer_wall_mm": {"p50": float(np.percentile(dev, 50)), "p95": float(np.percentile(dev, 95)),
                                      "max": float(dev.max()), "n": int(len(dev))},
                    "r_outer_mm": r_o, "arc_deg": float(np.degrees(t1 - t0)),
                    "wall_is": "the scanning software's thickening, not a measurement",
                    "edges": {k: {kk: (round(vv, 3) if isinstance(vv, float) else vv) for kk, vv in e.items() if kk != "value"}
                              for k, e in edges.items()}}}


def deviation(entry: dict[str, Any], mesh) -> dict[str, float]:
    """How far the scan and the fitted primitive are apart (mm): every scan vertex to the
    primitive, and every vertex of the primitive's own mesh to the scan."""
    from weldgen.render.gate import distance_to_mesh
    pm = wr._primitive(entry).mesh()
    a = distance_to_mesh(np.asarray(mesh.vertices, float), pm)
    b = distance_to_mesh(np.asarray(pm.vertices, float), mesh)
    pc = lambda d: {"p50": float(np.percentile(d, 50)), "p95": float(np.percentile(d, 95)), "max": float(d.max())}
    return {"scan_to_primitive_mm": pc(a), "primitive_to_scan_mm": pc(b)}


#: What the generator draws (mm, deg), per stratum: (role, quantity, low, high, where it is
#: drawn). A real part outside a row is an EXTENSION of the benchmark, flagged, not an error.
DRAW_RANGES: dict[str, list[tuple[str, str, float, float, str]]] = {
    "T_circle": [("member", "r_outer_mm", 30.0, 80.0, "d29._config_2"),
                 ("member", "wall_mm", 3.0, 8.0, "constructors._wall_for"),
                 ("member", "length_mm", 80.0, 220.0, "constructors.build_config_2"),
                 ("base", "thickness_mm", 4.0, 12.0, "constructors._plate_for")],
    "T_ellipse": [("member", "r_outer_mm", 30.0, 70.0, "d29._config_3"),
                  ("member", "wall_mm", 3.0, 8.0, "constructors._wall_for"),
                  ("member", "mitre_tilt_deg", 10.0, 30.0, "d29._config_3; 40 until 2026-12-17"),
                  ("base", "thickness_mm", 4.0, 12.0, "constructors._plate_for")],
    # the arc's radius is drawn from max(30, span / pi) up: `flags` takes that row from the span
    "T_swept_path": [("member", "band_mm", 4.0, 10.0, "constructors.build_config_6"),
                     ("member", "height_mm", 50.0, 160.0, "constructors.build_config_6"),
                     ("member", "span_mm", 120.0, 300.0, "d29._config_6"),
                     ("base", "thickness_mm", 4.0, 12.0, "constructors._plate_for")],
    # the branch radius is drawn between 0.3 and 0.7 of the run's (and at least 15 mm): `flags`
    # takes that row from the run pipe of the pair
    "T_saddle": [("base", "r_outer_mm", 40.0, 80.0, "d29._config_4 (the run pipe)"),
                 ("member", "wall_mm", 3.0, 8.0, "constructors._wall_for"),
                 ("member", "branch_tilt_deg", 0.0, 30.0, "d29._config_4")],
}


def measured(entry: dict[str, Any]) -> dict[str, float]:
    """The quantities of `DRAW_RANGES` as this entry has them."""
    if entry.get("primitive") == "slab":
        return {"thickness_mm": float(min(entry["dims_mm"]))}
    if entry.get("primitive") == "swept_slab" and (entry.get("params") or {}).get("spine", {}).get("kind") == "arc":
        p, sp_ = entry["params"], entry["params"]["spine"]
        return {"band_mm": float(p["offset_hi_mm"] - p["offset_lo_mm"]), "height_mm": float(p["z1_mm"] - p["z0_mm"]),
                "arc_radius_mm": float(sp_["radius_mm"]), "span_mm": float(sp_["radius_mm"] * (sp_["t1"] - sp_["t0"]))}
    if entry.get("primitive") != "tube":
        return {}
    p, fit = entry["params"], entry.get("fit", {})
    out = {"r_outer_mm": float(p["r_outer_mm"]), "wall_mm": float(p["wall_mm"]), "length_mm": float(p["length_mm"])}
    base = fit.get("base", {})
    if base.get("kind") == "plane":
        out["mitre_tilt_deg"] = float(base["tilt_deg"])
    if base.get("kind") == "cylinder":
        out["run_radius_mm"] = float(base["saddle"]["run_radius_mm"])
        out["branch_tilt_deg"] = abs(float(base["saddle"]["branch_tilt_deg"]))
    return out


#: The generator's name (weldgen/limits.py DRAW_LIMITS) of the plate strata.
PLATE_STRATA = {"T_line": "T/line", "corner_line": "corner/line", "lap_line": "lap/line", "edge_line": "edge/line",
                "butt_line_square": "butt/line_square", "butt_arc": "butt/arc"}


def plate_flags(stratum: str, entries: Sequence[Optional[dict[str, Any]]], joint: dict[str, Any]) -> list[str]:
    """What of a pair of exact plates lies outside what the generator draws for `stratum`, by the
    generator's own table (`weldgen.limits`), the plates touching (gap 0)."""
    from .seam_from_registration import import_weldgen
    import_weldgen()
    from weldgen import limits
    key = PLATE_STRATA.get(stratum)
    if key is None or any(e is None for e in entries):
        return []
    size = []
    for e in entries:
        if e["primitive"] == "swept_slab":
            m = measured(e)
            size.append({"thickness_mm": m["height_mm"], "band_width_mm": m["band_mm"], "span_mm": m["span_mm"]})
        elif e["primitive"] == "slab":
            size.append({"thickness_mm": float(min(e["dims_mm"])), "length_mm": float(max(e["dims_mm"][:2])), "width_mm": float(min(e["dims_mm"][:2]))})
        else:                                       # its seam edge is edge 0, lying on v = 0
            o = np.asarray(e["outline_uv"], float)
            size.append({"thickness_mm": float(e["thickness_mm"]), "length_mm": float(np.linalg.norm(o[1] - o[0])), "width_mm": float(np.ptp(o[:, 1]))})
    have: dict[str, Any] = {k: [s[k] for s in size] for k in size[0]}
    have["root_gap_mm"] = 0.0
    if joint["type"] in ("T", "corner"):
        have["included_angle_deg"] = float(joint["angle_deg"])
    if joint["type"] == "lap":
        have["stack_offset_frac"] = float(joint["overlap_mm"]) / min(s["width_mm"] for s in size)
    if joint.get("arc"):
        r = [measured(e)["arc_radius_mm"] for e in entries]
        have["radius_mm"] = 0.5 * sum(r)            # the common edge, midway between the two mid-lines
    known = {q for q, *_ in limits.DRAW_LIMITS[key]}
    out = limits.violations(key, {k: v for k, v in have.items() if k in known}, tol=1e-3)
    if joint.get("on_top"):
        out = [*out, "corner: the standing plate rests ON the flat one, flush with its edge; the generator's stands beside "
                     "it, edge to edge (layouts._layout_corner). The inside fillet is the same weld, one thickness further in"]
    return out


def flags(stratum: str, member: Optional[dict[str, Any]], base: Optional[dict[str, Any]] = None) -> list[str]:
    """What of this pair lies outside what the generator draws for `stratum` (a part
    without a primitive is skipped: nothing is known of it)."""
    have = {"member": measured(member) if member else {}, "base": measured(base) if base else {}}
    rows = list(DRAW_RANGES.get(stratum, []))
    if stratum == "T_saddle" and "r_outer_mm" in have["base"]:
        R = have["base"]["r_outer_mm"]
        rows.append(("member", "r_outer_mm", max(15.0, 0.3 * R), 0.7 * R, f"d29._config_4 (0.3 to 0.7 of the run's {R:.1f})"))
    if stratum == "T_swept_path" and "span_mm" in have["member"]:
        rows.append(("member", "arc_radius_mm", max(30.0, have["member"]["span_mm"] / np.pi), 400.0,
                     "d29._config_6 (at least span / pi)"))
    out = []
    for role, name, lo, hi, src in rows:
        val = have[role].get(name)
        if val is not None and not (lo <= val <= hi):
            note = " (a scan's wall is the scanning software's)" if name in ("wall_mm", "band_mm") else ""
            out.append(f"{role}: {name} {val:.1f} is outside the generator's {round(lo, 1):g} to {round(hi, 1):g} ({src}){note}")
    return out
