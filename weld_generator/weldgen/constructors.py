"""D29 part constructors — Phase 6b step 2.

Each constructor realises a `d29.sample_d29_seam` draw as posed solids whose surfaces
CONTAIN the drawn curve — the CURVE came first (D29 curve-first amendment, 2026-08-28)
and the parts are derived from it, so containment is exact by construction and the
tests verify it to machine precision; the D4 verification arms later rediscover the
same curve by intersection, which is where surface∩surface machinery lives. Set-on
throughout (patch_phase6b scope call):
the stub's end is a miter CUT by the surface it lands on — the plate plane for
configs 2–3, the main pipe's own cylinder for config 4 — evaluated from the same
closed forms as the seam, so the miter ring IS the seam (offset by the root gap
along the stub axis).

The line family (#1) stays with `layouts.build`, the plate machinery it always had.

Conventions: joint frame as everywhere - the base part's top surface contains z = 0
for the plate configs; the main pipe's axis is the x-axis for pipe-to-pipe. The
fixture is off for every configuration here (patch_phase6b), and D31/D32 do not
apply (plate-scoped).
"""

from __future__ import annotations

from typing import Any

import numpy as np

from .curves import SaddleCurve, rounded_rect_curve
from .geom import Slab, SweptSlab, Tube, translate


def _frame_T(axis_z: np.ndarray, origin: np.ndarray) -> np.ndarray:
    """A part pose whose local +z is `axis_z`, with a deterministic in-plane pair."""
    z = np.asarray(axis_z, dtype=float)
    z = z / np.linalg.norm(z)
    tmp = np.array([0.0, 0.0, 1.0])
    if abs(float(z @ tmp)) > 0.9:
        tmp = np.array([1.0, 0.0, 0.0])
    x = np.cross(tmp, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = x, y, z
    T[:3, 3] = np.asarray(origin, dtype=float)
    return T


def _plate_for(curve_xy_extent: tuple[float, float, float, float],
               rng: np.random.Generator, margin_mm: float = 25.0) -> Slab:
    """The base plate: top face on z = 0, footprint covering the seam plus margin."""
    x0, x1, y0, y1 = curve_xy_extent
    L = float(max(x1 - x0, 1.0) + 2.0 * margin_mm + rng.uniform(0.0, 120.0))
    W = float(max(y1 - y0, 1.0) + 2.0 * margin_mm + rng.uniform(0.0, 120.0))
    t = float(rng.uniform(4.0, 12.0))
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    return Slab("A", "workpiece", 0, (L, W, t),
                translate(cx, cy, -t / 2.0))


def _wall_for(r: float, rng: np.random.Generator) -> float:
    return float(rng.uniform(3.0, min(8.0, 0.4 * r)))


def build_config_2(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Pipe perpendicular on plate: flat base cap at gap above the plate (#2)."""
    g = draw["realization"]
    r = g["pipe_radius_mm"]
    cx, cy, _ = g["pipe_point_mm"]
    gap = float(rng.uniform(0.1, 1.2))
    plate = _plate_for((cx - r, cx + r, cy - r, cy + r), rng)
    tube = Tube("B", "workpiece", 1, r, _wall_for(r, rng),
                float(rng.uniform(80.0, 220.0)),
                translate(cx, cy, 0.0), base_cut=None, gap_mm=gap)
    return {"parts": [plate, tube], "curve": draw["curve"], "gap_mm": gap,
            "config": 2, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "wall_mm": tube.wall_mm,
                         "pipe_length_mm": tube.length_mm}}


def build_config_3(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Pipe at an angle on plate: base MITERED by the plate plane (#3).

    The tube's local origin sits at the seam's centre (axis ∩ plate plane), so the
    plate plane z_world = 0 becomes the local plane `n_local · p = 0` with
    `n_local = Rᵀ ẑ` — the miter ring lies exactly in the plate plane, offset by the
    root gap along the AXIS (the gap for a mitered stub is measured along its own
    axis; document once, here).
    """
    g = draw["realization"]
    r = g["pipe_radius_mm"]
    axis = np.asarray(g["pipe_axis"], dtype=float)
    origin = np.asarray(g["pipe_point_mm"], dtype=float)     # on the plate plane
    T = _frame_T(axis, origin)
    n_local = T[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    gap = float(rng.uniform(0.1, 1.2))
    # the miter's highest lip is r*tan(tilt); the stub must extend well past it
    e = draw["curve"]
    ext = e.point(np.linspace(0, 2 * np.pi, 181))
    lip = r * np.tan(np.radians(g["tilt_deg"]))
    tube = Tube("B", "workpiece", 1, r, _wall_for(r, rng),
                float(lip + rng.uniform(80.0, 220.0)), T,
                base_cut={"kind": "plane",
                          "n_local": [float(v) for v in n_local], "d": 0.0},
                gap_mm=gap)
    plate = _plate_for((ext[:, 0].min(), ext[:, 0].max(),
                        ext[:, 1].min(), ext[:, 1].max()), rng)
    return {"parts": [plate, tube], "curve": draw["curve"], "gap_mm": gap,
            "config": 3, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "wall_mm": tube.wall_mm,
                         "pipe_length_mm": tube.length_mm}}


def build_config_4(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Pipe-to-pipe: the branch's base is saddle-CUT by the main cylinder (#4).

    The branch tube's local +z points AWAY from the main pipe; its origin is placed
    on the branch axis just past the deepest saddle point, so every base height is a
    small positive number and the cut ring — the exact D33 quadratic per (φ, ρ) —
    reproduces the step-1 seam on the outer wall.
    """
    g = draw["realization"]
    R = g["main_radius_mm"]
    r = g["branch_radius_mm"]
    a_toward = np.asarray(g["branch_axis"], dtype=float)
    a_toward /= np.linalg.norm(a_toward)
    b_origin = np.asarray(g["branch_origin_mm"], dtype=float)
    gap = float(rng.uniform(0.1, 1.2))

    # main pipe along x, spanning the saddle with margin on both sides
    curve: SaddleCurve = draw["curve"]
    span = curve.point(np.linspace(0, 2 * np.pi, 361, endpoint=False))
    Lm = float((span[:, 0].max() - span[:, 0].min())
               + 2.0 * (40.0 + rng.uniform(0.0, 120.0)))
    x0 = float(0.5 * (span[:, 0].min() + span[:, 0].max()) - Lm / 2.0)
    main = Tube("A", "workpiece", 0, R, _wall_for(R, rng), Lm,
                _frame_T([1.0, 0.0, 0.0], [x0, 0.0, 0.0]))

    # branch: origin just past the deepest entering intersection along the axis
    _, s_vals = curve.s_of(np.linspace(0, 2 * np.pi, 720, endpoint=False))
    o_loc = b_origin + float(s_vals.max() + 1.0) * a_toward
    T = _frame_T(-a_toward, o_loc)
    Rl = T[:3, :3]
    main_pt_local = Rl.T @ (np.array([0.0, 0.0, 0.0]) - o_loc)
    main_ax_local = Rl.T @ np.array([1.0, 0.0, 0.0])
    branch = Tube("B", "workpiece", 1, r, _wall_for(r, rng),
                  float(s_vals.max() - s_vals.min() + 1.0
                        + rng.uniform(80.0, 200.0)), T,
                  base_cut={"kind": "cylinder",
                            "point_local": [float(v) for v in main_pt_local],
                            "axis_local": [float(v) for v in main_ax_local],
                            "radius_mm": float(R)},
                  gap_mm=gap)
    return {"parts": [main, branch], "curve": curve, "gap_mm": gap,
            "config": 4, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "main_wall_mm": main.wall_mm,
                         "branch_wall_mm": branch.wall_mm,
                         "main_length_mm": Lm,
                         "branch_length_mm": branch.length_mm}}


def build_config_5(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Rectangular tube on plate (#5): the step-1 rounded rectangle IS the tube's
    outer surface. The spine is CCW, so `n̂ = ẑ × T̂` points inward and the wall is
    the band [0, +wall]: `-w` (offset 0) is the outer wall, `+w` the bore."""
    g = draw["realization"]
    rc = g["corner_r_mm"]
    # under `hollow_section_limits` the wall came with the section (d29.draw_box_section)
    wall = float(g["wall_mm"]) if "wall_mm" in g \
        else float(min(rng.uniform(3.0, 8.0), 0.8 * rc))
    gap = float(rng.uniform(0.1, 1.2))
    H = float(rng.uniform(80.0, 220.0))
    tube = SweptSlab("B", "workpiece", 1, draw["curve"], 0.0, wall, gap, gap + H,
                     np.eye(4))
    ext = draw["curve"].point(np.linspace(0, draw["curve"].t_period, 361,
                                          endpoint=False))
    plate = _plate_for((ext[:, 0].min(), ext[:, 0].max(),
                        ext[:, 1].min(), ext[:, 1].max()), rng)
    return {"parts": [plate, tube], "curve": draw["curve"], "gap_mm": gap,
            "config": 5, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "wall_mm": wall, "height_mm": H}}


def build_config_8(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Box profile at an angle on a plate: its end MITRED by the plate plane (#8).

    #5's band in #3's pose. The band's local z is the profile's axis and its local x
    the direction it leans in, so the spine is the profile's own section, centred; the
    local origin is the seam's centre on the plate, and the plate plane is the local
    plane `n_local . p = 0`. The outer wall's cut edge is then the drawn curve, moved
    by the root gap along the AXIS (as a mitred pipe's is).
    """
    g = draw["realization"]
    w, h, rc, wall = (float(g[k]) for k in
                      ("tube_w_mm", "tube_h_mm", "corner_r_mm", "wall_mm"))
    t = np.radians(float(g["tilt_deg"]))
    T = np.eye(4)
    T[:3, 0] = [np.cos(t), 0.0, -np.sin(t)]                   # the lean direction
    T[:3, 1] = [0.0, 1.0, 0.0]
    T[:3, 2] = np.asarray(g["tube_axis"], dtype=float)
    T[:3, 3] = np.asarray(g["center_mm"], dtype=float)
    n_local = T[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    gap = float(rng.uniform(0.1, 1.2))
    lip = 0.5 * w * np.tan(t)             # the cut's highest point above the centre
    H = float(rng.uniform(80.0, 220.0))   # the SHORT side: free length above the lip
    spine = rounded_rect_curve([0.0, 0.0, 0.0], [1.0, 0, 0], [0, 1.0, 0], w, h, rc)
    tube = SweptSlab("B", "workpiece", 1, spine, 0.0, wall, gap, gap + lip + H, T,
                     base_cut={"kind": "plane",
                               "n_local": [float(v) for v in n_local], "d": 0.0})
    ext = draw["curve"].point(np.linspace(0, draw["curve"].t_period, 361,
                                          endpoint=False))
    plate = _plate_for((ext[:, 0].min(), ext[:, 0].max(),
                        ext[:, 1].min(), ext[:, 1].max()), rng)
    return {"parts": [plate, tube], "curve": draw["curve"], "gap_mm": gap,
            "config": 8, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "height_mm": H}}


def build_config_9(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Box profile on a pipe: its end FISHMOUTHED by the run cylinder (#9).

    #4 with #5's band for a branch. The band's local +z points AWAY from the run and
    its origin sits on the profile's axis just past the deepest point of the cut, so
    every cut height is a small positive number and the outer wall's cut edge - the
    D33 quadratic per outline point - is the drawn curve.
    """
    g = draw["realization"]
    R = float(g["main_radius_mm"])
    w, h, rc, wall = (float(g[k]) for k in
                      ("tube_w_mm", "tube_h_mm", "corner_r_mm", "wall_mm"))
    a_toward = np.asarray(g["branch_axis"], dtype=float)
    b_origin = np.asarray(g["branch_origin_mm"], dtype=float)
    gap = float(rng.uniform(0.1, 1.2))

    curve = draw["curve"]
    span = curve.point(np.linspace(0, curve.t_period, 361, endpoint=False))
    Lm = float((span[:, 0].max() - span[:, 0].min())
               + 2.0 * (40.0 + rng.uniform(0.0, 120.0)))
    x0 = float(0.5 * (span[:, 0].min() + span[:, 0].max()) - Lm / 2.0)
    main = Tube("A", "workpiece", 0, R, _wall_for(R, rng), Lm,
                _frame_T([1.0, 0.0, 0.0], [x0, 0.0, 0.0]))

    _, s_vals = curve.s_of(np.linspace(0, curve.t_period, 720, endpoint=False))
    o_loc = b_origin + float(s_vals.max() + 1.0) * a_toward
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = curve.e1, curve.e2, -a_toward
    T[:3, 3] = o_loc
    Rl = T[:3, :3]
    main_pt_local = Rl.T @ (np.array([0.0, 0.0, 0.0]) - o_loc)
    main_ax_local = Rl.T @ np.array([1.0, 0.0, 0.0])
    length = float(s_vals.max() - s_vals.min() + 1.0 + rng.uniform(80.0, 200.0))
    branch = SweptSlab("B", "workpiece", 1, curve.section, 0.0, wall, gap,
                       gap + length, T,
                       base_cut={"kind": "cylinder",
                                 "point_local": [float(v) for v in main_pt_local],
                                 "axis_local": [float(v) for v in main_ax_local],
                                 "radius_mm": float(R)})
    return {"parts": [main, branch], "curve": curve, "gap_mm": gap,
            "config": 9, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "main_wall_mm": main.wall_mm, "main_length_mm": Lm,
                            "branch_length_mm": length}}


def build_config_6(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Swept stiffener on plate (#6): the drawn curve is the stiffener's centreline
    foot; the plate takes the D29 role of the base, the stiffener is the ±t/2 band
    standing at the root gap. The seam curve was an INPUT (D3/D33) — nothing here
    was fitted."""
    g = draw["realization"]
    t = float(rng.uniform(4.0, 10.0))
    gap = float(rng.uniform(0.1, 1.2))
    H = float(rng.uniform(50.0, 160.0))
    st = SweptSlab("B", "workpiece", 1, draw["curve"], -t / 2.0, t / 2.0,
                   gap, gap + H, np.eye(4))
    ext = draw["curve"].point(np.linspace(0, draw["curve"].t_period, 361))
    plate = _plate_for((ext[:, 0].min(), ext[:, 0].max(),
                        ext[:, 1].min(), ext[:, 1].max()), rng,
                       margin_mm=25.0 + t)
    return {"parts": [plate, st], "curve": draw["curve"], "gap_mm": gap,
            "config": 6, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "thickness_mm": t, "height_mm": H}}


def build_config_7(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Curved butt (#7): two flat plates whose prepared edges follow the drawn arc,
    the gap centred on it — the curve is the gap CENTRELINE, exactly the role the
    straight butt's centreline plays. Tops flush at z = 0 (the exposed face carrying
    the centreline is the sampled plane; the underside steps with dissimilar
    thickness, same convention as the straight butt's flush side)."""
    g = draw["realization"]
    R = g["radius_mm"]
    gap = float(rng.uniform(0.3, 2.0))
    t_a = float(rng.uniform(3.0, 10.0))
    t_b = t_a if rng.random() < 0.7 else float(rng.uniform(3.0, 10.0))
    W_a = float(min(rng.uniform(50.0, 150.0), 0.6 * R))
    W_b = float(min(rng.uniform(50.0, 150.0), 0.6 * R))
    A = SweptSlab("A", "workpiece", 0, draw["curve"],
                  gap / 2.0, gap / 2.0 + W_a, -t_a, 0.0, np.eye(4))
    B = SweptSlab("B", "workpiece", 1, draw["curve"],
                  -gap / 2.0 - W_b, -gap / 2.0, -t_b, 0.0, np.eye(4))
    return {"parts": [A, B], "curve": draw["curve"], "gap_mm": gap,
            "config": 7, "name": draw["name"], "joint_type": draw["joint_type"],
            "realization": {**g, "t_A_mm": t_a, "t_B_mm": t_b,
                         "W_A_mm": W_a, "W_B_mm": W_b}}


def en1993_chs_joint_violations(realization: dict[str, Any]) -> list[str]:
    """What of a pipe-to-pipe joint (#4) lies outside EN 1993-1-8:2005 section 7:
    Table 7.1 (0.2 <= d1/d0 <= 1.0, 10 <= d0/t0 <= 50, d1/t1 <= 50), 7.1.1(5) (walls of
    2.5 mm or more), 7.1.1(6) (chord wall of 25 mm or less) and 7.1.2(3) (30 degrees or
    more between chord and brace). Empty when the joint is inside all of them.

    The member classes of Table 7.1 (compression: class 1 or 2) are a strength matter of
    the steel grade and are not geometry: not checked."""
    g = realization
    d0, t0 = 2.0 * g["main_radius_mm"], g["main_wall_mm"]
    d1, t1 = 2.0 * g["branch_radius_mm"], g["branch_wall_mm"]
    theta = 90.0 - abs(g["tilt_deg"])
    out = []
    if not 0.2 <= d1 / d0 <= 1.0:
        out.append(f"d1/d0 = {d1 / d0:.3f} outside 0.2 to 1.0 (Table 7.1)")
    if not 10.0 <= d0 / t0 <= 50.0:
        out.append(f"d0/t0 = {d0 / t0:.2f} outside 10 to 50 (Table 7.1)")
    if d1 / t1 > 50.0:
        out.append(f"d1/t1 = {d1 / t1:.2f} above 50 (Table 7.1)")
    if min(t0, t1) < 2.5:
        out.append(f"wall {min(t0, t1):.2f} mm below 2.5 mm (7.1.1(5))")
    if t0 > 25.0:
        out.append(f"chord wall {t0:.2f} mm above 25 mm (7.1.1(6))")
    if theta < 30.0:
        out.append(f"brace angle {theta:.1f} deg below 30 deg (7.1.2(3))")
    return out


def en1993_box_on_chs_violations(realization: dict[str, Any]) -> list[str]:
    """What of a box profile on a pipe (#9) lies outside EN 1993-1-8:2005 section 7:
    Table 7.4 for an RHS brace on a CHS chord (beta = b1/d0 >= 0.4, eta = h1/d0 <= 4,
    with b1 the brace's width across the chord and h1 its depth along it), the chord
    limit of Table 7.1 that Table 7.4 keeps (10 <= d0/t0 <= 50), 7.1.1(5), 7.1.1(6)
    and 7.1.2(3). Empty when the joint is inside all of them."""
    g = realization
    d0, t0 = 2.0 * g["main_radius_mm"], g["main_wall_mm"]
    b1, h1, t1 = g["tube_h_mm"], g["tube_w_mm"], g["wall_mm"]
    theta = 90.0 - abs(g["tilt_deg"])
    out = []
    if b1 / d0 < 0.4:
        out.append(f"b1/d0 = {b1 / d0:.3f} below 0.4 (Table 7.4)")
    if h1 / d0 > 4.0:
        out.append(f"h1/d0 = {h1 / d0:.2f} above 4 (Table 7.4)")
    if not 10.0 <= d0 / t0 <= 50.0:
        out.append(f"d0/t0 = {d0 / t0:.2f} outside 10 to 50 (Table 7.1)")
    if min(t0, t1) < 2.5:
        out.append(f"wall {min(t0, t1):.2f} mm below 2.5 mm (7.1.1(5))")
    if t0 > 25.0:
        out.append(f"chord wall {t0:.2f} mm above 25 mm (7.1.1(6))")
    if theta < 30.0:
        out.append(f"brace angle {theta:.1f} deg below 30 deg (7.1.2(3))")
    return out


_BUILDERS = {2: build_config_2, 3: build_config_3, 4: build_config_4,
             5: build_config_5, 6: build_config_6, 7: build_config_7,
             8: build_config_8, 9: build_config_9}


def build_d29(draw: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Realise a D29 draw as posed solids (configs 2–7; #1 stays with
    `layouts.build`, the plate machinery it always had)."""
    cfg = draw["config"]
    if cfg not in _BUILDERS:
        raise NotImplementedError(f"D29 config {cfg} constructor not yet built")
    return _BUILDERS[cfg](draw, rng)
