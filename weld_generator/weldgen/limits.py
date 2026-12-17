"""Every draw range of the benchmark strata, with where it comes from - as data.

`docs/LIMITS.md` section 3 is this table in prose. Here it is something a test can hold the
generator to (`tests/test_limits.py` samples every stratum and checks each draw against
its row) and something another program can read (the cell's `scan_primitives.DRAW_RANGES`
is a hand copy of four of these strata).

A row is `(quantity, low, high, source)`:

    quantity   a name `measure_curved` / `measure_plate` returns for one draw
    low, high  the closed interval every draw lies in
    source     "ours", or the standard's row the interval is taken FROM. A range of ours
               that merely lies inside a standard's says so after a semicolon:
               "ours; inside EN 1993-1-8 Table 7.1 (0.2 to 1.0)".

A standard is named as a source only where its page is in `notes/` and was read
(2026-12-17): ISO 9692-1:2013, ISO 5817:2023, EN 10219-2:2019, EN 1993-1-8:2005.

The keys are the strata of `scripts/make_bench6b.STRATA`, as "<class>/<source>".
"""

from __future__ import annotations

from typing import Any

import numpy as np

Row = tuple[str, float, float, str]

_OURS = "ours"
_GAP_T = "ours; inside ISO 9692-1 Table 3 (b <= 2 mm)"
_PLATE_T = ("base_thickness_mm", 4.0, 12.0, _OURS)
_WALL = ("wall_mm", 3.0, 8.0, "ours; above EN 1993-1-8 7.1.1(5) (2.5 mm)")

#: Fit-up of a plate stratum. The misalignments are drawn inside the target quality
#: level's ISO 5817 limit, or at 1 to 2 times the level-D limit for `below_D`; the table
#: holds the outer envelope (thickest plate, level D doubled).
_PLATE_FIT: list[Row] = [
    ("linear_misalignment_mm", 0.0, 10.0,
     "ISO 5817 no. 5071, up to 2 x level D (the below_D draw is ours)"),
    ("angular_misalignment_deg", 0.0, 8.0,
     "ours (level mapping of ISO 5817 Annex B), up to 2 x level D"),
]
_PLATE_SIZE: list[Row] = [
    ("length_mm", 80.0, 400.0, _OURS),
    ("width_mm", 50.0, 250.0, _OURS),
]
_PLATE_GAP: Row = ("root_gap_mm", 0.0, 6.0,
                   "ISO 9692-1 Table 3 cap (2 mm) inside the level's ISO 5817 no. 617 "
                   "limit; below_D up to 1.5 x level D (ours)")

DRAW_LIMITS: dict[str, list[Row]] = {
    # ---------------------------------------------------------------- plates
    "T/line": _PLATE_SIZE + _PLATE_FIT + [
        ("thickness_mm", 1.0, 12.0, _OURS),
        ("included_angle_deg", 70.0, 100.0, "ISO 9692-1 Table 3, 3.1.1"),
        _PLATE_GAP,
    ],
    "corner/line": _PLATE_SIZE + _PLATE_FIT + [
        ("thickness_mm", 1.0, 12.0, _OURS),
        ("included_angle_deg", 60.0, 120.0, "ISO 9692-1 Table 3, 3.1.3"),
        _PLATE_GAP,
    ],
    "lap/line": _PLATE_SIZE + [
        ("thickness_mm", 1.0, 12.0, _OURS),
        ("stack_offset_frac", 0.15, 0.60, _OURS),
        ("linear_misalignment_mm", 0.0, 10.0, _PLATE_FIT[0][3]),
        ("angular_misalignment_deg", 0.0, 0.4, "ours (stacked plates are clamped)"),
        _PLATE_GAP,
    ],
    "edge/line": _PLATE_SIZE + [
        ("thickness_mm", 1.0, 12.0, "ours (no standard caps an edge joint's thickness)"),
        ("linear_misalignment_mm", 0.0, 10.0, _PLATE_FIT[0][3]),
        ("angular_misalignment_deg", 0.0, 0.4, "ours (stacked plates are clamped)"),
        ("root_gap_mm", 0.0, 6.0, "ours: ISO 5817 no. 617 by the lap analogy"),
    ],
    "butt/line_square": _PLATE_SIZE + _PLATE_FIT + [
        ("thickness_mm", 1.0, 12.0, _OURS),
        ("root_gap_mm", 0.0, 6.0,
         "ours: drawn like a fillet's (ISO 9692-1 1.2.1 / 2.1 name a row only where "
         "the gap fits, see iso_9692_ref)"),
    ],
    "butt/line_grooved": _PLATE_SIZE + _PLATE_FIT + [
        ("thickness_mm", 4.0, 20.0, "ours; a groove needs t > 4 (valid_preps)"),
        ("root_gap_mm", 1.0, 4.0, "ISO 9692-1 Table 1: the row's b (1.3, 1.5, 1.9.1); "
                                  "single-U 1 to 3 is ours"),
        ("root_face_mm", 0.5, 5.0, "ISO 9692-1 Table 1: the row's c; single-U 4 to 5 "
                                   "is ours"),
        ("groove_angle_deg", 16.0, 62.0, "ISO 9692-1 Table 1: 40 to 60 (1.3), about 60 "
                                         "(1.5, drawn 58 to 62), bevel 35 to 60 (1.9.1); "
                                         "single-U 2 x (8 to 12) is ours"),
    ],
    # ---------------------------------------------------------------- curved
    "T/circle": [
        ("pipe_radius_mm", 30.0, 80.0, "ours; inside EN 10219-2 scope (D <= 2500 mm)"),
        _WALL, ("pipe_length_mm", 80.0, 220.0, _OURS),
        ("root_gap_mm", 0.1, 1.2, _GAP_T), _PLATE_T,
    ],
    "T/ellipse": [
        ("pipe_radius_mm", 30.0, 70.0, "ours; inside EN 10219-2 scope (D <= 2500 mm)"),
        ("tilt_deg", 10.0, 30.0, "ours; the top is where the acute side's fusion faces "
                                 "reach 60 deg, the least EN 1993-1-8 4.3.2.1 gives a fillet "
                                 "weld (A12, 2026-12-17; was drawn to 40)"),
        _WALL, ("root_gap_mm", 0.1, 1.2, _GAP_T), _PLATE_T,
    ],
    "T/saddle": [
        ("main_radius_mm", 40.0, 80.0, _OURS),
        ("diameter_ratio", 0.3, 0.7, "ours; inside EN 1993-1-8 Table 7.1 (0.2 to 1.0)"),
        ("main_d_over_t", 10.0, 50.0, "EN 1993-1-8 Table 7.1 (a gate: draws reach 53.3)"),
        ("branch_d_over_t", 5.0, 50.0, "EN 1993-1-8 Table 7.1 (<= 50); draws reach 37.3"),
        ("brace_angle_deg", 60.0, 90.0, "ours; inside EN 1993-1-8 7.1.2(3) (>= 30)"),
        ("main_wall_mm", 3.0, 8.0, _WALL[3]),
        ("branch_wall_mm", 3.0, 8.0, _WALL[3]),
        ("root_gap_mm", 0.1, 1.2, _GAP_T),
    ],
    "T/rounded_rect": [
        ("side_mm", 60.0, 160.0, "ours; inside EN 10219-2 scope (<= 500 mm)"),
        _WALL,
        ("corner_r_over_wall", 1.6, 3.0, "EN 10219-2 Table 3: 1.6 to 2.4 T (T <= 6), "
                                         "2.0 to 3.0 T (6 < T <= 10)"),
        ("height_mm", 80.0, 220.0, _OURS),
        ("root_gap_mm", 0.1, 1.2, _GAP_T), _PLATE_T,
    ],
    # the box profile with a cut end (2026-12-17); both draw their section from
    # EN 10219-2 Table 3 whatever `hollow_section_limits` says
    "T/rounded_rect_cut": [
        ("side_mm", 40.0, 160.0, "ours; inside EN 10219-2 scope (<= 500 mm)"),
        _WALL,
        ("short_side_over_wall", 8.0, 53.4, "ours (the wall is at most 1/8 of the "
                                            "short side)"),
        ("corner_r_over_wall", 1.6, 3.0, "EN 10219-2 Table 3: 1.6 to 2.4 T (T <= 6), "
                                         "2.0 to 3.0 T (6 < T <= 10)"),
        ("tilt_deg", 10.0, 30.0, "ours; the high end is where the fusion faces reach "
                                 "60 deg, the least EN 1993-1-8 4.3.2.1 gives a fillet "
                                 "weld and the least the access rule clears"),
        ("height_mm", 80.0, 220.0, "ours (the short side, above the mitre)"),
        ("root_gap_mm", 0.1, 1.2, _GAP_T), _PLATE_T,
    ],
    "T/box_saddle": [
        ("main_radius_mm", 40.0, 80.0, _OURS),
        ("width_ratio", 0.4, 0.7, "EN 1993-1-8 Table 7.4 (b1/d0 >= 0.4); the high end "
                                  "is ours, the saddle's 0.7"),
        ("depth_ratio", 0.25, 2.0, "ours; inside EN 1993-1-8 Table 7.4 (h1/d0 <= 4)"),
        ("side_mm", 32.0, 160.0, "ours; inside EN 10219-2 scope (<= 500 mm)"),
        ("side_ratio", 1.0 / 3.0, 3.0, "ours"),
        ("main_d_over_t", 10.0, 50.0, "EN 1993-1-8 Table 7.1 (a gate: draws reach 53.3)"),
        ("brace_angle_deg", 60.0, 90.0, "ours; inside EN 1993-1-8 7.1.2(3) (>= 30)"),
        ("main_wall_mm", 3.0, 8.0, _WALL[3]),
        _WALL,
        ("short_side_over_wall", 8.0, 53.4, "ours (the wall is at most 1/8 of the "
                                            "short side)"),
        ("corner_r_over_wall", 1.6, 3.0, "EN 10219-2 Table 3: 1.6 to 2.4 T (T <= 6), "
                                         "2.0 to 3.0 T (6 < T <= 10)"),
        ("root_gap_mm", 0.1, 1.2, _GAP_T),
    ],
    "T/swept_path": [
        ("span_mm", 120.0, 300.0, _OURS),
        ("band_mm", 4.0, 10.0, _OURS),
        ("height_mm", 50.0, 160.0, _OURS),
        ("root_gap_mm", 0.1, 1.2, _GAP_T), _PLATE_T,
    ],
    "butt/arc": [
        ("radius_mm", 100.0, 400.0, _OURS),
        ("span_mm", 100.0, 300.0, _OURS),
        ("thickness_mm", 3.0, 10.0, _OURS),
        ("band_width_mm", 50.0, 150.0, _OURS),
        ("root_gap_mm", 0.3, 2.0, _OURS),
    ],
}


def measure_curved(built: dict[str, Any]) -> dict[str, float | list[float]]:
    """The table's quantities of one `constructors.build_d29` result."""
    g = built["realization"]
    out: dict[str, Any] = {"root_gap_mm": built["gap_mm"]}
    base = built["parts"][0]
    cfg = built["config"]
    if cfg in (2, 3, 5, 6, 8):
        out["base_thickness_mm"] = base.thickness_mm
    if cfg in (2, 3):
        out.update(pipe_radius_mm=g["pipe_radius_mm"], wall_mm=g["wall_mm"])
        if cfg == 2:
            out["pipe_length_mm"] = g["pipe_length_mm"]
        else:
            out["tilt_deg"] = g["tilt_deg"]
    elif cfg == 4:
        d0, d1 = 2.0 * g["main_radius_mm"], 2.0 * g["branch_radius_mm"]
        out.update(main_radius_mm=g["main_radius_mm"], diameter_ratio=d1 / d0,
                   main_d_over_t=d0 / g["main_wall_mm"],
                   branch_d_over_t=d1 / g["branch_wall_mm"],
                   brace_angle_deg=90.0 - abs(g["tilt_deg"]),
                   main_wall_mm=g["main_wall_mm"], branch_wall_mm=g["branch_wall_mm"])
    elif cfg == 5:
        out.update(side_mm=[g["tube_w_mm"], g["tube_h_mm"]], wall_mm=g["wall_mm"],
                   corner_r_over_wall=g["corner_r_mm"] / g["wall_mm"],
                   height_mm=g["height_mm"])
    elif cfg in (8, 9):
        w, h = g["tube_w_mm"], g["tube_h_mm"]
        out.update(side_mm=[w, h], wall_mm=g["wall_mm"],
                   short_side_over_wall=min(w, h) / g["wall_mm"],
                   corner_r_over_wall=g["corner_r_mm"] / g["wall_mm"])
        if cfg == 8:
            out.update(tilt_deg=g["tilt_deg"], height_mm=g["height_mm"])
        else:                    # `h` lies across the run (b1), `w` along it (h1)
            d0 = 2.0 * g["main_radius_mm"]
            out.update(main_radius_mm=g["main_radius_mm"], width_ratio=h / d0,
                       depth_ratio=w / d0, side_ratio=w / h,
                       main_d_over_t=d0 / g["main_wall_mm"],
                       brace_angle_deg=90.0 - abs(g["tilt_deg"]),
                       main_wall_mm=g["main_wall_mm"])
    elif cfg == 6:
        span = g.get("span_mm")
        if span is None:                       # a spline: the span of its control points
            ctrl = np.asarray(g["control_mm"])
            span = float(ctrl[:, 0].max() - ctrl[:, 0].min())
        out.update(span_mm=span, band_mm=g["thickness_mm"], height_mm=g["height_mm"])
    elif cfg == 7:
        out.update(radius_mm=g["radius_mm"], span_mm=g["span_mm"],
                   thickness_mm=[g["t_A_mm"], g["t_B_mm"]],
                   band_width_mm=[g["W_A_mm"], g["W_B_mm"]])
    return out


def measure_plate(spec: Any, joint_type: str) -> dict[str, float | list[float]]:
    """The table's quantities of one `config.sample_joint` draw (a `JointSpec`)."""
    out: dict[str, Any] = {
        "length_mm": [spec.L_A, spec.L_B], "width_mm": [spec.W_A, spec.H_B],
        "thickness_mm": [spec.t_A, spec.t_B], "root_gap_mm": spec.root_gap_mm,
        "linear_misalignment_mm": spec.linear_misalignment_mm,
        "angular_misalignment_deg": spec.angular_misalignment_deg,
    }
    if joint_type in ("T", "corner"):
        out["included_angle_deg"] = spec.included_angle_deg
    if joint_type == "lap":
        out["stack_offset_frac"] = spec.stack_offset_mm / spec.H_B
    if spec.groove:
        out["root_face_mm"] = spec.groove["root_face_mm"]
        out["groove_angle_deg"] = spec.groove["groove_included_angle_deg"]
    return out


def violations(stratum: str, measured: dict[str, Any], tol: float = 1e-9) -> list[str]:
    """Rows of `stratum` that `measured` breaks, as text. A quantity the table does not
    hold is reported too: the table is meant to be complete for what is measured."""
    rows = {q: (lo, hi, src) for q, lo, hi, src in DRAW_LIMITS[stratum]}
    out = []
    for q, val in measured.items():
        if q not in rows:
            out.append(f"{q}: not in the table of {stratum}")
            continue
        lo, hi, src = rows[q]
        for v in (val if isinstance(val, list) else [val]):
            if not (lo - tol <= v <= hi + tol):
                out.append(f"{q} = {v:.4g} outside {lo:g} to {hi:g} ({src})")
    return out
