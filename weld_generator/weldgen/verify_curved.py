"""D4 verification arms and weld frames for the curved families — Phase 6b step 3.

Two jobs, kept deliberately separate:

**Rediscovery (the Phase 2 gate, curved).** `rediscover_seam` reads only the PLACED
PARTS — tube poses, radii, the plate's face plane — and intersects their surfaces with
the step-1 factories. Per the D29 curve-first amendment this is the only place
surface∩surface machinery runs: generation drew the curve and derived the parts, and
this arm independently computes what those parts meet along. `curve_distance` measures
the drawn-vs-rediscovered gap; the gate is machine precision for the intersection
families (#2–#4) and containment residual for the constructed ones (#5–#7), whose
curve is an input by D3 — the same asymmetry the plate pipeline always had, stated in
the patch.

**Weld frames (the seam emission core).** `curved_seam_set` returns every seam a
configuration carries — the weld line(s) AND the interior negatives (a tube's bore
meets the plate plane too; nothing can reach it, and keeping it is the D22 discipline
of free hard negatives) — each with per-point exact surface normals `nA`/`nB`, the
approach bisector, and the dihedral, all varying along the curve, which is what the
per-sample dihedral array in the 6b schema is for. `cone_clear_fractions` runs the D4
torch-cone test per sample point and is what turns a candidate into
`weldable`/`bisector_blocked`, exactly as the plate enumeration does — the verdict is
derived, never declared.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from .accessibility import DEFAULT_ACCESS, _cone_directions
from .curves import (
    OffsetCurve, SectionTraceCurve, ellipse_from_plane_cylinder,
    mitred_rounded_rect_curve, rounded_rect_curve, saddle_from_cylinders,
)
from .geom import SweptSlab, Tube
from .visibility import ray_hits_part

#: Ray origins lift this far off the seam along the cone axis before casting, mirroring
#: visibility.SURFACE_EPS_MM's role for surfaces.
_EPS_MM = 1e-3

#: Two forms of one closed seam must have one length, to the accuracy of the arclength
#: tables (8192 samples; measured 2e-4 mm on a 300-500 mm seam).
_LENGTH_TOL_MM = 1e-2


def curve_distance(c1, c2, n: int = 720) -> float:
    """Symmetric Hausdorff-style distance between two curves (dense, exact points)."""
    p1 = c1.point(np.linspace(0.0, c1.t_period, n, endpoint=not c1.closed))
    p2 = c2.point(np.linspace(0.0, c2.t_period, n, endpoint=not c2.closed))
    d12 = np.sqrt(((p1[:, None, :] - p2[None, :, :]) ** 2).sum(-1))
    return float(max(d12.min(axis=1).max(), d12.min(axis=0).max()))


def rediscover_seam(built: dict[str, Any]):
    """Recompute the seam from the placed parts alone (families #2-#4).

    Reads part poses and radii - never the drawn curve - and returns the intersection
    curve of the placed surfaces. The generation gate asserts it matches the record.
    """
    cfg = built["config"]
    parts = built["parts"]
    if cfg in (2, 3):
        tube = next(p for p in parts if isinstance(p, Tube))
        plate = next(p for p in parts if p.id == "A")
        pl = plate.face_plane("+w")
        T = tube.T_world_part
        return ellipse_from_plane_cylinder(-pl.d * pl.n, pl.n,
                                           T[:3, 3], T[:3, 2], tube.r_outer_mm)
    if cfg == 4:
        main = next(p for p in parts if p.id == "A")
        branch = next(p for p in parts if p.id == "B")
        Tm, Tb = main.T_world_part, branch.T_world_part
        # the branch's local +z points AWAY from the main; the factory wants the axis
        # pointing toward it
        return saddle_from_cylinders(Tb[:3, 3], -Tb[:3, 2], branch.r_outer_mm,
                                     Tm[:3, 3], Tm[:3, 2], main.r_outer_mm)
    if cfg in (8, 9):
        return _box_trace(built, inner=False)
    raise ValueError(f"family {cfg} is constructed, not intersected - "
                     f"verify by containment instead")


def _box_trace(built: dict[str, Any], inner: bool) -> SectionTraceCurve:
    """The line a cut box profile's wall meets its base along (#8-#9), from the
    PLACED parts alone: the band's pose and section, and the plate's face plane or
    the run pipe's cylinder. `inner` takes the bore wall instead of the outer one."""
    parts = built["parts"]
    band = next(p for p in parts if isinstance(p, SweptSlab))
    base = next(p for p in parts if p.id == "A")
    T = band.T_world_part
    section = band.spine
    if inner:
        section = _inner_section(band)
    if isinstance(base, Tube):
        Tm = base.T_world_part
        target = {"kind": "cylinder", "point_mm": Tm[:3, 3], "axis": Tm[:3, 2],
                  "radius_mm": base.r_outer_mm, "root_sign": -1.0}
    else:
        pl = base.face_plane("+w")
        target = {"kind": "plane", "point_mm": -pl.d * pl.n, "normal": pl.n}
    # the band's local +z points away from the base; the trace runs toward it
    return SectionTraceCurve(section, T[:3, 3], T[:3, 0], T[:3, 1], -T[:3, 2], target)


def _inner_section(band: SweptSlab):
    """A box band's bore outline: its rounded rectangle, one wall in on every side."""
    pts = band.spine.point(np.linspace(0.0, band.spine.t_period, 2048,
                                       endpoint=False))
    w, h = float(np.ptp(pts[:, 0])), float(np.ptp(pts[:, 1]))
    rc = float(next(s.radius_mm for s in band.spine.segments
                    if hasattr(s, "radius_mm")))
    wall = band.offset_hi_mm
    return rounded_rect_curve([0.0, 0.0, 0.0], [1.0, 0, 0], [0, 1.0, 0],
                              w - 2.0 * wall, h - 2.0 * wall, rc - wall)


def box_cut_residual(built: dict[str, Any], n: int = 720) -> float:
    """The gate for the mitred box profile (#8), whose seam is DRAWN as lines and
    elliptical arcs and rediscovered as a trace - two forms of one curve with two
    parametrizations, so they are compared on the surfaces, not point for point:

      * every drawn point lies on the placed band's outer wall and on the plate;
      * the two curves have one length (a closed curve lying on the meeting line of
        the two surfaces, and as long as it, is that line).

    Returns the worst distance of a drawn point from the surfaces (measured 8e-14 mm
    over 300 draws). The lengths come from arclength tables and agree to 2e-4 mm; a
    difference above `_LENGTH_TOL_MM` is returned in its place, which fails the gate.
    """
    curve = built["curve"]
    trace = rediscover_seam(built)
    pts = curve.point(np.linspace(0.0, curve.t_period, n, endpoint=False))
    d_len = abs(curve.length_mm - trace.length_mm)
    return float(max(trace.residual_mm(pts).max(),
                     d_len if d_len > _LENGTH_TOL_MM else 0.0))


def containment_residual(built: dict[str, Any], n: int = 361) -> float:
    """Constructed families (#5-#7): worst inconsistency between the recorded curve
    and the parts derived from it - the consistency half of the gate. Their curve is
    an input by D3, so the check is that construction kept its promises: the curve
    lies in the base plane, and the parts' bands sit where the curve dictates."""
    cfg = built["config"]
    curve = built["curve"]
    pts = curve.point(np.linspace(0.0, curve.t_period, n, endpoint=not curve.closed))
    worst = float(np.abs(pts[:, 2]).max())                    # curve in the z=0 plane
    if cfg == 5:
        band = next(p for p in built["parts"] if isinstance(p, SweptSlab))
        # the curve must BE the outer wall: zero offset, and zero distance to the
        # band's spine surface at offset 0
        worst = max(worst, abs(band.offset_lo_mm))
        ts = np.linspace(0.0, band.spine.t_period, 4 * n, endpoint=False)
        ref = band.spine.point(ts)
        d = np.sqrt(((pts[:, None, :2] - ref[None, :, :2]) ** 2).sum(-1)).min(1)
        worst = max(worst, float(d.max()))
    elif cfg == 6:
        band = next(p for p in built["parts"] if isinstance(p, SweptSlab))
        worst = max(worst, abs(band.offset_hi_mm + band.offset_lo_mm))  # centred
    elif cfg == 7:
        g = built["gap_mm"]
        A = next(p for p in built["parts"] if p.id == "A")
        B = next(p for p in built["parts"] if p.id == "B")
        worst = max(worst, abs(A.offset_lo_mm - g / 2.0),
                    abs(B.offset_hi_mm + g / 2.0))            # gap centred on the curve
    return worst


# ------------------------------------------------------------------- weld frames


def _radial_normal(tube: Tube, pts: np.ndarray, outward: bool = True) -> np.ndarray:
    T = tube.T_world_part
    loc = (pts - T[:3, 3]) @ T[:3, :3]
    n2 = loc.copy()
    n2[:, 2] = 0.0
    n2 /= np.linalg.norm(n2, axis=1, keepdims=True)
    if not outward:
        n2 = -n2
    return n2 @ T[:3, :3].T


def _ruled_wall_normal(band: SweptSlab, pts: np.ndarray, tangent: np.ndarray,
                       outward: bool = True) -> np.ndarray:
    """Normal of a box band's wall at points of a curve lying in it (#8-#9).

    The wall is ruled along the band's axis and the curve's tangent lies in it, so
    their cross product is the wall's normal whatever the curve's parametrization. It
    is signed away from the axis, the outline being convex about it.
    """
    T = band.T_world_part
    n = np.cross(tangent, T[:3, 2])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    n *= np.sign(np.einsum("ij,ij->i", n, pts - T[:3, 3]))[:, None]
    return n if outward else -n


def _band_normal(band: SweptSlab, ts: np.ndarray, side: float) -> np.ndarray:
    """Outward normal of a SweptSlab offset face at spine parameters `ts`; `side`
    is +1 for the offset_hi face, -1 for offset_lo."""
    tan = band.spine.tangent(ts)
    n2 = np.column_stack([-tan[:, 1], tan[:, 0], np.zeros(len(tan))]) * side
    T = band.T_world_part
    return n2 @ T[:3, :3].T


def curved_seam_set(built: dict[str, Any], n: int = 96,
                    density_per_mm: float | None = None) -> list[dict[str, Any]]:
    """Every seam a realized configuration carries, with per-point exact frames.

    Each entry: `{curve, role, ts, points, tangent, nA, nB, approach, dihedral_deg}`
    where `role` is `"weld"` (candidate weld line), `"bore"` (the inner-wall
    interface - a REAL inner fillet on large pipe, a confined negative on small; the
    verdict is per scene, see `seam_verdict`), or `"toe"` (the curved butt's gap
    edges, the same negatives the plate butt keeps). Bore entries carry
    `cavity_width_mm`, the gate `seam_verdict` applies.
    Frames are analytic: `nA`/`nB` are the two surfaces' exact normals at each sample,
    `approach` their bisector, `dihedral_deg` their angle - all arrays, because on a
    curved seam every one of them varies along the curve.
    """
    cfg = built["config"]
    parts = built["parts"]
    z_up = np.array([0.0, 0.0, 1.0])
    out: list[dict[str, Any]] = []

    def entry(curve, role, nA_fn, nB_fn):
        if density_per_mm is not None:
            # arclength-uniform at the requested density - the emission grid, matching
            # `sample(density)`'s point count and the `_s` array convention
            ts = curve.t_at_arclength(curve.arclengths(
                max(3, int(round(curve.length_mm * density_per_mm)))
                if curve.closed else
                max(2, int(round(curve.length_mm * density_per_mm)) + 1)))
        else:
            ts = np.linspace(0.0, curve.t_period, n, endpoint=not curve.closed)
        pts = curve.point(ts)
        nA = nA_fn(ts, pts)
        nB = nB_fn(ts, pts)
        bis = nA + nB
        norm = np.linalg.norm(bis, axis=1, keepdims=True)
        approach = np.where(norm > 1e-9, bis / np.clip(norm, 1e-12, None),
                            nA)                                # degenerate: butt-like
        dih = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", nA, nB),
                                           -1.0, 1.0)))
        out.append({"curve": curve, "role": role, "ts": ts, "points": pts,
                    "tangent": curve.tangent(ts), "nA": nA, "nB": nB,
                    "approach": approach, "dihedral_deg": 180.0 - dih})

    plate_n = lambda ts, pts: np.tile(z_up, (len(pts), 1))     # noqa: E731

    if cfg in (2, 3):
        tube = next(p for p in parts if isinstance(p, Tube))
        curve = built["curve"]
        entry(curve, "weld", plate_n,
              lambda ts, pts: _radial_normal(tube, pts, outward=True))
        # the bore also meets the plate plane: unreachable, kept as the negative
        pl = next(p for p in parts if p.id == "A").face_plane("+w")
        T = tube.T_world_part
        bore = ellipse_from_plane_cylinder(-pl.d * pl.n, pl.n, T[:3, 3], T[:3, 2],
                                           tube.r_inner_mm)
        entry(bore, "bore", plate_n,
              lambda ts, pts: _radial_normal(tube, pts, outward=False))
        out[-1]["cavity_width_mm"] = 2.0 * tube.r_inner_mm
    elif cfg == 4:
        main = next(p for p in parts if p.id == "A")
        branch = next(p for p in parts if p.id == "B")
        entry(built["curve"], "weld",
              lambda ts, pts: _radial_normal(main, pts, outward=True),
              lambda ts, pts: _radial_normal(branch, pts, outward=True))
        Tb = branch.T_world_part
        bore = saddle_from_cylinders(Tb[:3, 3], -Tb[:3, 2], branch.r_inner_mm,
                                     main.T_world_part[:3, 3],
                                     main.T_world_part[:3, 2], main.r_outer_mm)
        entry(bore, "bore",
              lambda ts, pts: _radial_normal(main, pts, outward=True),
              lambda ts, pts: _radial_normal(branch, pts, outward=False))
        out[-1]["cavity_width_mm"] = 2.0 * branch.r_inner_mm
    elif cfg == 5:
        band = next(p for p in parts if isinstance(p, SweptSlab))
        entry(built["curve"], "weld", plate_n,
              lambda ts, pts: _band_normal(band, ts, side=-1.0))   # outer wall
        inner = OffsetCurve(band.spine, band.offset_hi_mm)
        entry(inner, "bore", plate_n,
              lambda ts, pts: _band_normal(band, ts, side=+1.0))
        r = built["realization"]
        out[-1]["cavity_width_mm"] = (min(r["tube_w_mm"], r["tube_h_mm"])
                                      - 2.0 * band.offset_hi_mm)
    elif cfg in (8, 9):
        # the box profile with a cut end: the base is the plate (#8) or the run pipe
        # (#9), the wall is ruled along the profile's axis
        band = next(p for p in parts if isinstance(p, SweptSlab))
        base = next(p for p in parts if p.id == "A")
        base_n = plate_n if cfg == 8 else \
            (lambda ts, pts: _radial_normal(base, pts, outward=True))
        weld = built["curve"]
        entry(weld, "weld", base_n,
              lambda ts, pts: _ruled_wall_normal(band, pts, weld.tangent(ts)))
        r = built["realization"]
        wall = band.offset_hi_mm
        if cfg == 8:               # the bore's outline, stretched as the seam is
            c = band.T_world_part[:3, 3]
            bore = mitred_rounded_rect_curve(
                c, [1.0, 0, 0], [0, 1.0, 0], r["tube_w_mm"] - 2.0 * wall,
                r["tube_h_mm"] - 2.0 * wall, r["corner_r_mm"] - wall,
                r["tilt_deg"], lean="x")
        else:
            bore = _box_trace(built, inner=True)
        entry(bore, "bore", base_n,
              lambda ts, pts: _ruled_wall_normal(band, pts, bore.tangent(ts),
                                                 outward=False))
        out[-1]["cavity_width_mm"] = min(r["tube_w_mm"], r["tube_h_mm"]) - 2.0 * wall
    elif cfg == 6:
        band = next(p for p in parts if isinstance(p, SweptSlab))
        for off, side in ((band.offset_hi_mm, +1.0), (band.offset_lo_mm, -1.0)):
            entry(OffsetCurve(band.spine, off), "weld", plate_n,
                  lambda ts, pts, s=side: _band_normal(band, ts, side=s))
    elif cfg == 7:
        A = next(p for p in parts if p.id == "A")
        B = next(p for p in parts if p.id == "B")
        entry(built["curve"], "weld", plate_n, plate_n)        # coplanar centreline
        entry(OffsetCurve(A.spine, A.offset_lo_mm), "toe", plate_n,
              lambda ts, pts: _band_normal(A, ts, side=-1.0))
        entry(OffsetCurve(B.spine, B.offset_hi_mm), "toe", plate_n,
              lambda ts, pts: _band_normal(B, ts, side=+1.0))
    else:
        raise ValueError(f"no curved seam set for family {cfg}")
    return out


def seam_verdict(seam: dict[str, Any], parts,
                 access: dict | None = None) -> tuple[bool, str | None, float]:
    """`(weldable, reject_reason, clear_fraction)` — derived, never declared.

    Toes are the centreline's own negatives (`toe_of_centreline`, the plate butt
    discipline). Bore seams pass the LOCAL cone but must also admit the torch body
    into the cavity (`bore_min_diameter_mm`, the D13-style semantic gate — measured:
    an open 50 mm bore clears a 15 mm standoff cone, and what actually forbids the
    weld is that no torch fits). Everything else is the cone verdict, with the clear
    fraction recorded because a curved seam can be partially reachable.
    """
    acc = {**DEFAULT_ACCESS, **(access or {})}
    if seam["role"] == "toe":
        return False, "toe_of_centreline", float("nan")
    frac = cone_clear_fractions(seam, parts, access)
    if seam["role"] == "bore":
        min_d = float(acc["torch_clearance"].get("bore_min_diameter_mm", 80.0))
        if seam.get("cavity_width_mm", 0.0) < min_d:
            return False, "confined_bore", frac
    if frac < 0.95:
        return False, "bisector_blocked", frac
    return True, None, frac


def cone_clear_fractions(seam: dict[str, Any], parts,
                         access: dict | None = None) -> float:
    """Fraction of a seam's sample points whose torch cone clears every part - the D4
    verdict, per point because on a curved seam the approach rotates with it."""
    acc = {**DEFAULT_ACCESS, **(access or {})}
    half = float(acc["torch_clearance"]["half_angle_deg"])
    standoff = float(acc["torch_clearance"]["standoff_mm"])
    pts = seam["points"]
    axes = seam["approach"]
    ok = np.zeros(len(pts), dtype=bool)
    for i in range(len(pts)):
        dirs = _cone_directions(axes[i], half)
        o = np.tile(pts[i] + axes[i] * _EPS_MM, (len(dirs), 1))
        tmax = np.full(len(dirs), standoff)
        hit = np.zeros(len(dirs), dtype=bool)
        for p in parts:
            hit |= ray_hits_part(o, dirs, tmax, p)
        ok[i] = not hit.any()
    return float(ok.mean())
