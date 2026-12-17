"""D29 seam sampler — Phase 6b step 1 (curve-first, per the 2026-08-28 amendment).

D29's rule: curved seams are DRAWN from curve families that admit a two-part
realization — the D3 inversion carried into Phase 6. This module draws a family and
its curve parameters FIRST, then derives the artifact that realises it (the
`realization` dict the step-2 constructors turn into solids): a circle's radius IS the
pipe radius, an ellipse's semi-minor and aspect ARE the pipe radius and tilt, a
rounded rectangle IS the tube's outer wall, an arc or planar spline IS the sweep path.
Surface∩surface therefore never appears in the generation path; the intersection
machinery lives in the D4 verification arms, which independently rediscover what
construction placed.

The one family whose parametrization LOOKS like an intersection is the saddle: its
family parameters (R, r, θ, offset) are exactly the two pipes', and its closed-form
parametrization is the D33 quadratic — evaluating a family member, not solving between
independently sampled parts.

Conventions: the base plane is z = 0 in the joint frame (the plate layouts'
convention); realized stubs stand in +z. The `seam_curve` substream drives every draw,
extending the Phase 6a discipline — corpora with curved seams off reproduce
bit-identically.

The curvature floor (PARAMETERS.md: seam curvature radius 30 mm – ∞) binds the
FREE-FORM families (#6–#7), where curvature is not pinned by a drawn radius: arcs by
construction, splines by a deterministic redraw against measured curvature. The
radius-parametrized families (#2–#5) carry the curvature their drawn radii imply — a
10 mm corner radius or an ellipse vertex at 1/(b·cos θ) is a property of the draw,
recorded in its parameters.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from .curves import (
    Arc3D, BSplineCurve, Ellipse3D, SectionTraceCurve, Segment3D,
    mitred_rounded_rect_curve, rounded_rect_curve, saddle_from_cylinders,
)

#: Minimum seam curvature radius for the DRAWN families (#6-#7), mm.
MIN_RADIUS_MM = 30.0

#: The D29 table: family id -> (curve family, joint type its realization produces).
#: #4 realises T in v1 (set-on stub, patch_phase6b scope call); #6 realises T (the
#: lap variant is a constructor option, not a different curve).
D29_TABLE = {
    1: ("line", "T"),
    2: ("circle", "T"),
    3: ("ellipse", "T"),
    4: ("saddle", "T"),
    5: ("rounded_rect", "T"),
    6: ("swept_path", "T"),
    7: ("arc_butt", "butt"),
    # the box profile with a CUT end (2026-12-17): #5 with a tilt, as #3 is #2 with one,
    # and #4 with a box profile for a branch
    8: ("rounded_rect_cut", "T"),
    9: ("box_saddle", "T"),
}


def max_curvature(curve, n: int = 512) -> float:
    """Measured maximum curvature (1/mm) via circumscribed circles of point triples."""
    pts = curve.point(np.linspace(0.0, curve.t_period, n))
    a, b, c = pts[:-2], pts[1:-1], pts[2:]
    ab = np.linalg.norm(b - a, axis=1)
    bc = np.linalg.norm(c - b, axis=1)
    ca = np.linalg.norm(a - c, axis=1)
    area2 = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        k = 2.0 * area2 / (ab * bc * ca)
    return float(np.nanmax(k))


def _config_2(rng) -> tuple[Any, dict]:
    """Circle family: draw the CURVE (centre, radius); the pipe is derived from it."""
    r = float(rng.uniform(MIN_RADIUS_MM, 80.0))
    cx, cy = rng.uniform(-40.0, 40.0, 2)
    curve = Ellipse3D(np.array([cx, cy, 0.0]),
                      np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), r, r)
    realization = {"pipe_radius_mm": r, "pipe_axis": [0.0, 0.0, 1.0],
                   "pipe_point_mm": [float(cx), float(cy), 0.0]}
    return curve, realization


#: The tilted pipe's draw: 10 deg up to `pipe_tilt_max_deg` (None = the stored corpora's 40).
PIPE_TILT_DEG = (10.0, 40.0)


def _config_3(rng, tilt_max_deg: float | None = None) -> tuple[Any, dict]:
    """Ellipse family: draw the CURVE (centre, semi-minor b, aspect via tilt,
    in-plane orientation); the tilted pipe is derived — radius = b, tilt =
    arccos(b/a), axis in the plane of the base normal and the major direction.
    `tilt_max_deg` (config `pipe_tilt_max_deg`, A12) lowers the top of the tilt draw;
    the draw sequence is the same, so None reproduces the stored scenes."""
    lo, hi = PIPE_TILT_DEG
    if tilt_max_deg is not None:
        if not lo < float(tilt_max_deg) <= hi:
            raise ValueError(f"pipe_tilt_max_deg {tilt_max_deg!r} is not in ({lo}, {hi}]")
        hi = float(tilt_max_deg)
    b = float(rng.uniform(MIN_RADIUS_MM, 70.0))
    tilt = float(rng.uniform(np.radians(lo), np.radians(hi)))
    psi = float(rng.uniform(0.0, 2.0 * np.pi))
    cx, cy = rng.uniform(-30.0, 30.0, 2)
    u = np.array([np.cos(psi), np.sin(psi), 0.0])         # major direction
    v = np.array([-np.sin(psi), np.cos(psi), 0.0])        # minor direction
    a = b / np.cos(tilt)
    curve = Ellipse3D(np.array([cx, cy, 0.0]), u, v, a, b)
    axis = np.cos(tilt) * np.array([0.0, 0.0, 1.0]) + np.sin(tilt) * u
    realization = {"pipe_radius_mm": b, "pipe_axis": [float(x) for x in axis],
                   "pipe_point_mm": [float(cx), float(cy), 0.0],
                   "tilt_deg": float(np.degrees(tilt))}
    return curve, realization


def _config_4(rng) -> tuple[Any, dict]:
    """Saddle family: (R, r, θ, offset) ARE the family's parameters — and the two
    pipes' — so the draw and the realization coincide; the curve is the family's
    closed-form parametrization (D33), evaluated, not solved."""
    R = float(rng.uniform(40.0, 80.0))
    r = float(rng.uniform(max(MIN_RADIUS_MM * 0.5, 0.3 * R), 0.7 * R))
    # branch tilted off the main pipe's surface normal, offset across the main axis
    # bounded so the stub lands fully on the pipe (the saddle guard re-checks it)
    tilt = float(rng.uniform(0.0, np.radians(30.0)))
    off = float(rng.uniform(-0.4, 0.4)) * (R - r)
    axis = np.array([np.sin(tilt), 0.0, -np.cos(tilt)])       # pointing at the main
    origin = np.array([0.0, off, R + r + 60.0])
    curve = saddle_from_cylinders(origin, axis, r, [0, 0, 0.0], [1.0, 0, 0], R)
    realization = {"main_radius_mm": R, "main_axis": [1.0, 0.0, 0.0],
           "main_point_mm": [0.0, 0.0, 0.0],
                   "branch_radius_mm": r,
                   "branch_axis": [float(v) for v in axis],
                   "branch_origin_mm": [float(v) for v in origin],
                   "tilt_deg": float(np.degrees(tilt)), "offset_mm": off}
    return curve, realization


#: Wall thickness of a drawn hollow section, mm. [ours]; the low end is above the 2.5 mm
#: that EN 1993-1-8:2005 7.1.1(5) asks of a hollow section in a welded joint.
SECTION_WALL_MM = (3.0, 8.0)


def en10219_corner_band(wall_mm: float) -> tuple[float, float]:
    """EN 10219-2:2019 Table 3: the external corner profile of a cold-formed square or
    rectangular hollow section, as (low, high) multiples of the wall thickness T."""
    if wall_mm <= 6.0:
        return 1.6, 2.4
    if wall_mm <= 10.0:
        return 2.0, 3.0
    return 2.4, 3.6


def draw_box_section(rng, limits: str | None) -> dict[str, float]:
    """A box profile's cross-section: sides, outer corner radius and, under `limits`,
    its wall. Shared by every family whose member is a box profile.

    `limits=None` is the draw the corpora up to 2026-12 were made with: the radius is
    drawn on its own (8 mm to a quarter of the short side) and the wall later, in the
    constructor, so radius / wall ran from 1.3 to 8.6. `limits="EN"` draws the WALL
    first and the radius inside EN 10219-2 Table 3's band for that wall.
    """
    w = float(rng.uniform(60.0, 160.0))
    h = float(rng.uniform(60.0, 160.0))
    if limits is None:
        return {"tube_w_mm": w, "tube_h_mm": h,
                "corner_r_mm": float(rng.uniform(8.0, 0.25 * min(w, h)))}
    if limits != "EN":
        raise ValueError(f"hollow_section_limits: {limits!r} is not None or 'EN'")
    wall = float(rng.uniform(*SECTION_WALL_MM))
    k = float(rng.uniform(*en10219_corner_band(wall)))
    return {"tube_w_mm": w, "tube_h_mm": h, "corner_r_mm": k * wall, "wall_mm": wall}


#: Sides of a box profile with a cut end (#8-#9), mm. [ours]; the low end takes in the
#: 50 mm side of the real set's 50 x 100 profile, which #5's 60-160 leaves out.
CUT_SECTION_SIDE_MM = (40.0, 160.0)

#: A box profile's wall is at most this fraction of its short side. [ours]: it keeps the
#: wall of a 40 mm profile at 5 mm, where the 3-8 mm of `SECTION_WALL_MM` would draw a
#: section no mill rolls, and it binds below a 64 mm side only.
SECTION_WALL_MAX_FRAC = 1.0 / 8.0


def _wall_and_corner(rng, short_side_mm: float) -> tuple[float, float]:
    """A wall and the outer corner radius EN 10219-2 Table 3 allows for it."""
    wall = float(rng.uniform(SECTION_WALL_MM[0],
                             min(SECTION_WALL_MM[1],
                                 SECTION_WALL_MAX_FRAC * short_side_mm)))
    return wall, float(rng.uniform(*en10219_corner_band(wall))) * wall


#: Tilt of a mitred box profile on a plate (#8), degrees. [ours] at the low end, as #3's.
#: The high end is where the acute side's fusion faces reach 60 degrees, the least a
#: fillet weld is designed for (EN 1993-1-8:2005 4.3.2.1) and the least the torch cone
#: clears: a tilt above it is rejected by the access rule, as #3's draws above 30.6 are.
MITRE_TILT_DEG = (10.0, 30.0)


def _config_8(rng) -> tuple[Any, dict]:
    """Mitred rounded rectangle: a box profile standing TILTED on a plate.

    The curve is drawn first, as #3's ellipse is: the profile's own section, its tilt
    and the centre fix the outline stretched by `1 / cos(tilt)` along the lean - four
    lines and four quarter ellipses. The profile leans toward its `w` side (`+x`); `w`
    and `h` are drawn alike, so leaning toward `h` would be the same distribution.
    """
    w = float(rng.uniform(*CUT_SECTION_SIDE_MM))
    h = float(rng.uniform(*CUT_SECTION_SIDE_MM))
    wall, rc = _wall_and_corner(rng, min(w, h))
    tilt = float(rng.uniform(*MITRE_TILT_DEG))
    cx, cy = rng.uniform(-30.0, 30.0, 2)
    curve = mitred_rounded_rect_curve([cx, cy, 0.0], [1.0, 0, 0], [0, 1.0, 0],
                                      w, h, rc, tilt, lean="x")
    t = np.radians(tilt)
    realization = {"tube_w_mm": w, "tube_h_mm": h, "corner_r_mm": rc, "wall_mm": wall,
                   "center_mm": [float(cx), float(cy), 0.0], "tilt_deg": tilt,
                   "tube_axis": [float(np.sin(t)), 0.0, float(np.cos(t))]}
    return curve, realization


#: Box saddle (#9): the profile's width ACROSS the run over the run's diameter.
#: Low end: EN 1993-1-8:2005 Table 7.4 (beta >= 0.4). High end [ours], #4's 0.7.
BOX_SADDLE_BETA = (0.4, 0.7)


def box_saddle_frame(tilt_rad: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """`(e1, e2, axis)` of a box branch on a run pipe along x: `axis` points at the
    run and is tilted ALONG it, `e1` is the profile's `w` direction (along the run,
    tilted with it), `e2` its `h` direction (across the run)."""
    axis = np.array([np.sin(tilt_rad), 0.0, -np.cos(tilt_rad)])
    e1 = np.array([np.cos(tilt_rad), 0.0, np.sin(tilt_rad)])
    return e1, np.array([0.0, 1.0, 0.0]), axis


def _config_9(rng) -> tuple[Any, dict]:
    """Box saddle: a box profile coped onto a run pipe, square or tilted along it.

    As #4: the family's parameters ARE the two members', and the curve is its closed
    form - each point of the profile's outline traced along the profile's axis onto
    the run cylinder, one D33 quadratic per point (`SectionTraceCurve`).
    """
    R = float(rng.uniform(40.0, 80.0))
    h = 2.0 * R * float(rng.uniform(*BOX_SADDLE_BETA))        # across the run
    # along the run: the cut-section range, kept within 3:1 of the other side [ours]
    w = float(rng.uniform(max(CUT_SECTION_SIDE_MM[0], h / 3.0),
                          min(CUT_SECTION_SIDE_MM[1], 3.0 * h)))
    wall, rc = _wall_and_corner(rng, min(w, h))
    tilt = float(rng.uniform(0.0, np.radians(30.0)))
    off = float(rng.uniform(-0.4, 0.4)) * (R - h / 2.0)
    e1, e2, axis = box_saddle_frame(tilt)
    origin = np.array([0.0, off, R + 0.5 * w + 60.0])
    section = rounded_rect_curve([0.0, 0.0, 0.0], [1.0, 0, 0], [0, 1.0, 0], w, h, rc)
    curve = SectionTraceCurve(section, origin, e1, e2, axis,
                              {"kind": "cylinder", "point_mm": [0.0, 0.0, 0.0],
                               "axis": [1.0, 0.0, 0.0], "radius_mm": R,
                               "root_sign": -1.0})
    realization = {"main_radius_mm": R, "main_axis": [1.0, 0.0, 0.0],
                   "main_point_mm": [0.0, 0.0, 0.0],
                   "tube_w_mm": w, "tube_h_mm": h, "corner_r_mm": rc, "wall_mm": wall,
                   "branch_axis": [float(v) for v in axis],
                   "branch_origin_mm": [float(v) for v in origin],
                   "tilt_deg": float(np.degrees(tilt)), "offset_mm": off}
    return curve, realization


def _config_5(rng, limits: str | None = None) -> tuple[Any, dict]:
    sec = draw_box_section(rng, limits)
    w, h, rc = sec["tube_w_mm"], sec["tube_h_mm"], sec["corner_r_mm"]
    cx, cy = rng.uniform(-30.0, 30.0, 2)
    curve = rounded_rect_curve([cx, cy, 0.0], [1.0, 0, 0], [0, 1.0, 0], w, h, rc)
    realization = {**sec, "center_mm": [float(cx), float(cy), 0.0]}
    return curve, realization


def _config_6(rng) -> tuple[Any, dict]:
    # A swept plate standing on the base: its foot is the seam, drawn FIRST (D3).
    # Half the draws are arcs, half gentle splines under the curvature floor.
    span = float(rng.uniform(120.0, 300.0))
    if rng.random() < 0.5:
        radius = float(rng.uniform(max(MIN_RADIUS_MM, span / np.pi), 400.0))
        half = span / (2.0 * radius)
        curve = Arc3D(np.array([0.0, radius, 0.0]), np.array([0.0, -1.0, 0.0]),
                      np.array([1.0, 0.0, 0.0]), radius,
                      -half, half)
        return curve, {"form": "arc", "radius_mm": radius, "span_mm": span}
    for _ in range(16):                       # deterministic redraws, same stream
        n_ctrl = int(rng.integers(4, 6))
        xs = np.linspace(-span / 2.0, span / 2.0, n_ctrl)
        ys = rng.uniform(-span / 6.0, span / 6.0, n_ctrl)
        ctrl = np.column_stack([xs, ys, np.zeros(n_ctrl)])
        curve = BSplineCurve(ctrl)
        if max_curvature(curve) <= 1.0 / MIN_RADIUS_MM:
            return curve, {"form": "bspline",
                           "control_mm": [[float(v) for v in row] for row in ctrl]}
    # pragma: no cover - flat fallback after 16 tries is measure-~zero
    ctrl = np.column_stack([xs, np.zeros(n_ctrl), np.zeros(n_ctrl)])
    return BSplineCurve(ctrl), {"form": "bspline",
                                "control_mm": [[float(v) for v in row]
                                               for row in ctrl]}


def _config_7(rng) -> tuple[Any, dict]:
    radius = float(rng.uniform(100.0, 400.0))
    span = float(rng.uniform(100.0, min(300.0, 0.9 * np.pi * radius)))
    half = span / (2.0 * radius)
    curve = Arc3D(np.array([0.0, radius, 0.0]), np.array([0.0, -1.0, 0.0]),
                  np.array([1.0, 0.0, 0.0]), radius, -half, half)
    return curve, {"form": "arc", "radius_mm": radius, "span_mm": span}


def _config_1(rng) -> tuple[Any, dict]:
    L = float(rng.uniform(80.0, 400.0))
    curve = Segment3D([-L / 2.0, 0.0, 0.0], [L / 2.0, 0.0, 0.0])
    return curve, {"length_mm": L}


_SAMPLERS = {1: _config_1, 2: _config_2, 3: _config_3, 4: _config_4,
             5: _config_5, 6: _config_6, 7: _config_7, 8: _config_8, 9: _config_9}


#: Families whose member is a hollow section drawn under `hollow_section_limits`.
_LIMITED_FAMILIES = (5,)


def sample_d29_seam(rng: np.random.Generator,
                    config: int | None = None,
                    weights: dict[int, float] | None = None,
                    limits: str | None = None,
                    tilt_max_deg: float | None = None) -> dict[str, Any]:
    """One D29 draw: pick a curve FAMILY (or take the given id), draw its curve
    parameters, derive the realization. Returns
    `{config, name, joint_type, curve, realization}` — `curve` is the weldgen.curves
    object (with `.to_parametric()` for the seam block) and `realization` is the
    artifact derived from it, which the step-2 constructors turn into solids."""
    if config is None:
        ids = sorted(_SAMPLERS)
        w = np.array([float((weights or {}).get(i, 1.0)) for i in ids])
        config = int(rng.choice(ids, p=w / w.sum()))
    name, joint_type = D29_TABLE[config]
    if config in _LIMITED_FAMILIES:
        curve, realization = _SAMPLERS[config](rng, limits)
    elif config == 3:
        curve, realization = _config_3(rng, tilt_max_deg)
    else:
        curve, realization = _SAMPLERS[config](rng)
    return {"config": int(config), "name": name, "joint_type": joint_type,
            "curve": curve, "realization": realization}
