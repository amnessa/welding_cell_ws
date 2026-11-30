"""Hand measurements at the pen's dots: the half of the registration error a contact cannot see.

A tack descent in `stroke_mode:=dot` stops on the first surface it meets. The contact
(`tip_contact_m`) is then a point ON that real surface, which measures the registered
surface's error along its normal there - but only for the part that was touched. A pen that
lands on the plate says nothing about how far the wall really is (2026-11-27).

The ruler closes that. At every dot a person notes which part the dot is on, and measures
from the dot to the SEAM ROOT (the line where the two parts meet), along the surface the dot
is on and square to the seam. That gives two real points per dot:

    the dot itself          lies on the real surface of the part it is on;
    the root beside it      (the dot moved by the reading along that surface) lies on the
                            real surface of BOTH parts.

The registration is judged against them at the tack: its own root point there, and the two
surfaces that meet in it (their outward normals, taken 5 mm back along the pen's axis, in
the open corner). The error of a part is how far the real point lies from its registered
surface: + means the real surface is farther out along its outward normal. The surfaces are
taken as flat over the few millimetres between the dot and the root (a 20 mm tube: 0.2 mm
at 3 mm along the seam).

The angle gauge closes the lean, which no dot at the root can see (the root is the pivot):
zeroed on one part and laid on the other, square to the seam, it reads the OPEN angle of the
joint on the pen's side; the registration predicts 180 deg minus the angle between the two
outward normals.

`fit_part` then finds the small rigid motion of one part that explains its errors, and says
how many of its six directions the dots determine (a turn about the vertical needs two dots
on one straight wall, or dots off the part's centre lines).

The sheet a person fills never shows a prediction: the measurement stays blind.
Pure numpy; evaluation only, nothing is fed back.
"""
from __future__ import annotations

from typing import Any, Sequence

import numpy as np

HOW = [
    "One entry per dot of the marking run. Measure with the parts untouched since the run.",
    "dot_is_on: the part the dot sits on - one of the two names under 'parts' - or \"root\" when the dot "
    "is in the corner and touches both.",
    "to_root_mm: from the CENTRE of the dot to the seam root (the line where the two parts meet), along "
    "the surface the dot is on, square to the seam, in mm. 0 for a dot in the root.",
    "  dot on the plate: lay the caliper on the plate, square to the wall, from the wall's foot to the dot centre.",
    "  dot on the wall: from the plate up along the wall to the dot centre.",
    "open_angle_deg: zero the angle gauge on one part beside the dot, lay it on the other part square to "
    "the seam: the angle of the joint on the side the pen stood (90 for a square corner).",
    "Leave null what you did not measure. Do not look at the registration's numbers before measuring.",
]
BACK_M = 0.005          # the normals are read this far back along the pen's axis from the registered root
MIN_CORNER = 0.3        # |n_a x n_b| under this: the two surfaces are one plane (a butt joint), no corner


def part_distance(part, T: np.ndarray, c_m: np.ndarray) -> tuple[float, np.ndarray]:
    """(signed distance (m) of the base-frame point `c_m` from the part at pose T, the part's
    outward normal there in the base frame)."""
    Ti = np.linalg.inv(T)
    sd, n = part.shape.sdf(((Ti[:3, :3] @ c_m) + Ti[:3, 3]).reshape(1, 3))
    return float(np.asarray(sd).ravel()[0]), T[:3, :3] @ np.asarray(n, float).reshape(-1, 3)[0]


def corner(parts: Sequence, poses: Sequence[np.ndarray], mark: dict) -> dict:
    """The registered joint at one tack: its root point (the descent's target), the two parts
    that meet there and their outward normals in the open corner."""
    p = np.asarray(mark["point_m"], float)
    axis = np.asarray(mark["axis_m"], float)
    q = p - BACK_M * axis / np.linalg.norm(axis)
    near = sorted(np.argsort([abs(part_distance(pt, T, p)[0]) for pt, T in zip(parts, poses)])[:2].tolist())
    normals = [part_distance(parts[i], poses[i], q)[1] for i in near]
    return {"point_m": p, "parts": near, "normals": normals}


def open_angle_deg(n_a: np.ndarray, n_b: np.ndarray) -> float:
    """The joint's angle on the open side, from the two outward normals: 90 for a square corner,
    more when the second part leans away from the pen."""
    return float(180.0 - np.degrees(np.arccos(np.clip(n_a @ n_b, -1.0, 1.0))))


def make_sheet(marks_doc: dict[str, Any], parts: Sequence, poses: Sequence[np.ndarray], marks_name: str = "") -> dict:
    """The empty sheet for one marks record: its dots, the two parts of each, nothing predicted."""
    tacks = []
    for k, m in enumerate(marks_doc.get("marks", [])):
        if not (m.get("contact") and m.get("tip_contact_m")) or m.get("seen_late"):
            continue                         # no dot, or a contact seen late: its recorded point is past the surface
        names = [parts[i].name for i in corner(parts, poses, m)["parts"]]
        tacks.append({"mark": k, "tack_id": m.get("tack_id"), "seam_id": m.get("seam_id"), "parts": names,
                      "dot_is_on": None, "to_root_mm": None, "open_angle_deg": None, "note": ""})
    return {"_how": HOW, "marks": marks_name, "tacks": tacks}


def _row(k, t, part, i, T, point, normal, plane_point, what) -> dict:
    Ti = np.linalg.inv(T)
    return {"kind": "distance", "mark": k, "tack_id": t.get("tack_id"), "part": part, "part_index": i, "what": what,
            "point_m": point, "normal": normal, "error_mm": float(normal @ (point - plane_point) * 1000.0),
            # the registered surface there, in the part's own frame: any other pose of the part moves it
            "plane_point_local": Ti[:3, :3] @ plane_point + Ti[:3, 3], "normal_local": Ti[:3, :3] @ normal}


def evaluate(sheet: dict, marks_doc: dict[str, Any], parts: Sequence, poses: Sequence[np.ndarray]) -> list[dict]:
    """The filled entries as rows. A "distance" row is one real point on one part: the point
    (m, base frame), the registered part's outward normal, and how far out of its registered
    surface the point lies (mm). An "angle" row is the open angle's error (deg, registered
    minus measured)."""
    marks = marks_doc.get("marks", [])
    names = [p.name for p in parts]
    rows = []
    for t in sheet.get("tacks", []):
        k = t["mark"]
        m = marks[k]
        co = corner(parts, poses, m)
        (ia, ib), (na, nb), p = co["parts"], co["normals"], co["point_m"]
        if t.get("open_angle_deg") is not None:
            pred = open_angle_deg(na, nb)
            rows.append({"kind": "angle", "mark": k, "tack_id": t.get("tack_id"), "part": f"{names[ia]} / {names[ib]}",
                         "registered_deg": pred, "measured_deg": float(t["open_angle_deg"]),
                         "error_deg": pred - float(t["open_angle_deg"]),
                         # the two surfaces in their parts' own frames: other poses turn them
                         "part_indices": [ia, ib],
                         "normals_local": [poses[ia][:3, :3].T @ na, poses[ib][:3, :3].T @ nb]})
        on = t.get("dot_is_on")
        if on is None:
            continue
        c = np.asarray(m["tip_contact_m"], float)
        if on == "root":
            for i, n in ((ia, na), (ib, nb)):
                rows.append(_row(k, t, names[i], i, poses[i], c, n, p, "the dot, in the root"))
            continue
        if on not in (names[ia], names[ib]):
            raise KeyError(f"tack {t.get('tack_id')}: dot_is_on = {on!r}, expected one of "
                           f"{[names[ia], names[ib], 'root']}")
        if t.get("to_root_mm") is None:
            raise ValueError(f"tack {t.get('tack_id')}: dot_is_on is given but to_root_mm is not")
        (ix, nx), (iy, ny) = ((ia, na), (ib, nb)) if on == names[ia] else ((ib, nb), (ia, na))
        rows.append(_row(k, t, names[ix], ix, poses[ix], c, nx, p, "the dot"))
        u = -(ny - (ny @ nx) * nx)                       # along the dot's surface, towards the other part
        if np.linalg.norm(u) < MIN_CORNER:
            continue                                     # one plane (a butt joint): the reading has no second surface
        root = c + float(t["to_root_mm"]) / 1000.0 * u / np.linalg.norm(u)
        rows.append(_row(k, t, names[iy], iy, poses[iy], root, ny, p, f"the root, {float(t['to_root_mm']):.2f} mm from the dot"))
    return rows


def fit_part(rows: Sequence[dict], part: str, up: np.ndarray = np.array([0.0, 0.0, 1.0]),
             lever_m: float = 0.05, min_singular: float = 0.3, reading_noise_mm: float = 0.5) -> dict | None:
    """The small rigid motion of `part` (real minus registered) that explains its distance
    errors: e_k = n_k . (t + w x (c_k - c0)), about the centre c0 of its points. Directions
    the points do not determine (singular value under `min_singular`, a rotation counted
    through a `lever_m` arm) are left at zero and counted: `rank` of 6. The `_sd` values say
    how well the determined ones are known if one reading is good to `reading_noise_mm`
    (a ruler on a dot, plus the pen tip's own error): dots close together give a turn with a
    large sd, and that is the honest answer."""
    R = [r for r in rows if r["kind"] == "distance" and r["part"] == part]
    if len(R) < 2:
        return None
    C = np.array([r["point_m"] for r in R])
    N = np.array([r["normal"] for r in R])
    e = np.array([r["error_mm"] for r in R])
    c0 = C.mean(0)
    A = np.hstack([N, np.cross(C - c0, N) * (1.0 / lever_m)])       # t (mm), w * lever (mm)
    U, s, Vt = np.linalg.svd(A, full_matrices=False)
    keep = s >= min_singular
    x = Vt[keep].T @ ((U[:, keep].T @ e) / s[keep])
    w_rad = x[3:] / (lever_m * 1000.0)
    after = e - A @ x
    cov = (Vt[keep].T / s[keep] ** 2) @ Vt[keep] * reading_noise_mm ** 2
    cov_w = cov[3:, 3:] / (lever_m * 1000.0) ** 2                     # rad^2
    turn_var = float(up @ cov_w @ up)
    # is the turn about the vertical itself determined? its direction must lie in the kept space
    turn_seen = float(np.linalg.norm(Vt[keep] @ np.r_[np.zeros(3), up])) > 0.9
    return {"part": part, "n": len(R), "rank": int(keep.sum()), "centre_m": c0.tolist(),
            "shift_mm": x[:3].tolist(), "shift_norm_mm": float(np.linalg.norm(x[:3])),
            "turn_about_vertical_deg": float(np.degrees(w_rad @ up)), "turn_determined": bool(turn_seen),
            "lean_deg": float(np.degrees(np.linalg.norm(w_rad - (w_rad @ up) * up))),
            "shift_sd_mm": np.sqrt(np.diag(cov)[:3]).tolist(), "turn_sd_deg": float(np.degrees(np.sqrt(turn_var))),
            "lean_sd_deg": float(np.degrees(np.sqrt(max(np.trace(cov_w) - turn_var, 0.0)))),
            "reading_noise_mm": reading_noise_mm,
            "rms_before_mm": float(np.sqrt(np.mean(e ** 2))), "rms_after_mm": float(np.sqrt(np.mean(after ** 2)))}


def score_mm(rows: Sequence[dict], poses: Sequence[np.ndarray]) -> np.ndarray:
    """The distance errors of `rows` again, for ANOTHER set of poses: the real points stay,
    each part's registered surface moves with its pose (the view study scores every
    refinement with the same dots and the same ruler readings)."""
    out = []
    for r in rows:
        if r["kind"] == "distance":
            T = np.asarray(poses[r["part_index"]], float)
            n = T[:3, :3] @ r["normal_local"]
            out.append(float(n @ (r["point_m"] - (T[:3, :3] @ r["plane_point_local"] + T[:3, 3])) * 1000.0))
    return np.asarray(out, float)


def score_deg(rows: Sequence[dict], poses: Sequence[np.ndarray]) -> np.ndarray:
    """The angle errors of `rows` again (deg, registered minus measured), for ANOTHER set of
    poses: the gauge's readings stay, the two registered surfaces turn with their parts."""
    out = []
    for r in rows:
        if r["kind"] == "angle":
            (ia, ib), (la, lb) = r["part_indices"], r["normals_local"]
            na = np.asarray(poses[ia], float)[:3, :3] @ la
            nb = np.asarray(poses[ib], float)[:3, :3] @ lb
            out.append(open_angle_deg(na, nb) - r["measured_deg"])
    return np.asarray(out, float)
