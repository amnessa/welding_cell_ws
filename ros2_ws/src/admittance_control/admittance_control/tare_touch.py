"""A known camera-to-table distance from one pen touch: the ground truth for a depth check
or a RealSense Tare (the robot side is `helper/calibration/tare_touch.py`).

    the pen touches the table at 1.5 N           -> S, a point of the real table surface
    the camera is put on the table's normal      -> its depth origin at S + D n, looking
    through S, D (0.5 m) away                       along -n: the image centre sees S

The distance from the depth origin to the table along the optical axis is then D whatever
the table's tilt, because the axis passes through the touched point itself; the normal only
decides how square the camera stands to the table (a Tare wants it square).

Frames. Everything here is in the UR CONTROLLER's base frame (what RTDE reports and
`moveL` takes). The package's `base_link` is that frame turned 180 deg about z: a table
plane measured by `table_touchoff.py` is stored in base_link and is turned here
(`plane_in_ur_base`). The camera frame is the DEPTH frame (the left infrared imager, where
the D435's depth is measured from), reached from the hand-eye file (flange -> colour) through
the camera's own infrared-to-colour values.

The touch itself (`touch_table`) repeats `table_touchoff.py`'s: a fast descent to find the
table, an immediate release, then slow descents (1 mm/s) whose contact is the recorded
point. The pen is not spring-loaded: everything past the moment the force crosses the
threshold is pressed into the force, so the approach is slow and a release is never held up.

Pure numpy / scipy; the robot is any object with the few methods `touch_table` names, so the
sequence is tested against a simulated table.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Optional

import numpy as np
from scipy.spatial.transform import Rotation

RZ180 = np.diag([-1.0, -1.0, 1.0])


# ----------------------------------------------------------------------------- poses ---
def pose_to_T(pose) -> np.ndarray:
    """A UR pose [x, y, z, rx, ry, rz] (m, rotation vector) as a 4x4."""
    pose = np.asarray(pose, float)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(pose[3:6]).as_matrix()
    T[:3, 3] = pose[:3]
    return T


def T_to_pose(T) -> np.ndarray:
    """A 4x4 as a UR pose [x, y, z, rx, ry, rz] (safe at 180 deg, where a pen that points
    down always is)."""
    T = np.asarray(T, float)
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_rotvec()]


def base_link_to_ur(T_base_link) -> np.ndarray:
    """A 4x4 pose in the package's base_link, in the UR controller's base frame."""
    M = np.eye(4)
    M[:3, :3] = RZ180
    return M @ np.asarray(T_base_link, float)


def tcp_in_flange(T_ur_flange, T_ur_tcp) -> np.ndarray:
    """The TCP that is active on the robot, seen from the flange."""
    return np.linalg.inv(np.asarray(T_ur_flange, float)) @ np.asarray(T_ur_tcp, float)


def depth_in_flange(T_flange_color, ir_to_color: dict) -> np.ndarray:
    """flange -> depth frame, from the hand-eye file (flange -> colour) and the camera's
    'Infrared 1 -> Color' extrinsic (a point of the infrared frame, in the colour frame:
    rotation_row_major, translation_m)."""
    T = np.eye(4)
    T[:3, :3] = np.asarray(ir_to_color["rotation_row_major"], float)
    T[:3, 3] = np.asarray(ir_to_color["translation_m"], float)
    return np.asarray(T_flange_color, float) @ T


# ----------------------------------------------------------------------------- table ---
def plane_in_ur_base(doc: dict) -> tuple[np.ndarray, np.ndarray]:
    """(a point of the plane, its unit normal pointing up) in the UR base frame, from a
    `table_plane.json`."""
    n = np.asarray(doc["plane"]["normal"], float)
    p0 = np.asarray(doc["plane"]["centroid_m"], float)
    frame = doc.get("frame", "base_link")
    if frame == "base_link":
        n, p0 = RZ180 @ n, RZ180 @ p0
    elif frame != "base":
        raise ValueError(f"table plane in an unknown frame: {frame!r}")
    n = n / np.linalg.norm(n)
    if n[2] < 0:
        n = -n
    return p0, n


def height_above_plane_mm(point, p0, n) -> float:
    return float((np.asarray(point, float) - p0) @ n * 1000.0)


# ---------------------------------------------------------------------------- camera ---
def aim_camera(S, n, distance_m: float, T_ur_depth_now, max_turn_deg: float = 30.0) -> np.ndarray:
    """The depth frame's target pose: origin at S + distance n, optical axis along -n (so
    it meets the table at S), turned from where the camera is now by the smallest rotation
    that does it (the image keeps its present yaw)."""
    S, n = np.asarray(S, float), np.asarray(n, float)
    n = n / np.linalg.norm(n)
    R_now = np.asarray(T_ur_depth_now, float)[:3, :3]
    z_now, z_new = R_now[:, 2], -n
    axis = np.cross(z_now, z_new)
    s, c = float(np.linalg.norm(axis)), float(z_now @ z_new)
    angle = float(np.degrees(np.arctan2(s, c)))
    if angle > max_turn_deg:
        raise ValueError(f"the camera looks {angle:.1f} deg away from the table's normal (over {max_turn_deg} deg): "
                         f"start with the pen pointing down at the table")
    R_align = np.eye(3) if s < 1e-12 else Rotation.from_rotvec(axis / s * np.arctan2(s, c)).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R_align @ R_now
    T[:3, 3] = S + float(distance_m) * n
    return T


def tcp_target(T_ur_depth_target, T_flange_depth, T_flange_tcp) -> np.ndarray:
    """The TCP pose (4x4, UR base) that puts the depth frame at its target."""
    return np.asarray(T_ur_depth_target, float) @ np.linalg.inv(T_flange_depth) @ np.asarray(T_flange_tcp, float)


def depth_frame(T_ur_tcp, T_flange_depth, T_flange_tcp) -> np.ndarray:
    """Where the depth frame is (4x4, UR base) for a TCP pose."""
    return np.asarray(T_ur_tcp, float) @ np.linalg.inv(T_flange_tcp) @ np.asarray(T_flange_depth, float)


def camera_report(T_ur_depth, S, n) -> dict[str, float]:
    """What the camera at `T_ur_depth` should read on the table through S with normal n:
    `along_axis_mm` is the depth at the image centre (the number a Tare asks for), `tilt_deg`
    how far the camera is from square to the table, `axis_off_mm` how far from S its
    optical axis meets the table."""
    T = np.asarray(T_ur_depth, float)
    S, n = np.asarray(S, float), np.asarray(n, float)
    n = n / np.linalg.norm(n)
    c, z = T[:3, 3], T[:3, 2]
    cos = float(-(z @ n))
    if cos <= 0.1:
        raise ValueError("the camera is not looking at the table")
    perp = float((c - S) @ n)
    along = perp / cos
    hit = c + along * z
    return {"along_axis_mm": along * 1000.0, "perpendicular_mm": perp * 1000.0,
            "tilt_deg": float(np.degrees(np.arccos(min(1.0, cos)))),
            "axis_off_mm": float(np.linalg.norm(hit - S) * 1000.0)}


def surface_point(touched_tcp_m, T_ur_tcp, tip_short_mm: float = 0.0) -> np.ndarray:
    """The real table point under a touch: the TCP at contact, moved back along the pen by
    how much the real tip is SHORTER than the TCP (a short pen touches when the TCP is
    already that far below the surface)."""
    return np.asarray(touched_tcp_m, float) - float(tip_short_mm) / 1000.0 * np.asarray(T_ur_tcp, float)[:3, 2]


def pen_tilt_deg(T_ur_tcp) -> float:
    """The angle between the pen (the TCP's z axis) and straight down."""
    return float(np.degrees(np.arccos(np.clip(-np.asarray(T_ur_tcp, float)[2, 2], -1.0, 1.0))))


# ----------------------------------------------------------------------------- touch ---
@dataclass
class TouchConfig:
    touch_force_n: float = 1.5        # |F - bias| over this, `confirm` samples in a row: contact
    abort_force_n: float = 8.0        # a contact found harder than this: stop the run
    confirm: int = 2
    v_fast_m_s: float = 0.004
    v_slow_m_s: float = 0.001
    v_move_m_s: float = 0.010         # releases and the way back up
    backoff_m: float = 0.003
    max_travel_m: float = 0.10        # the fast descent gives up after this
    slow_extra_m: float = 0.002       # a slow descent may go this far past the fast contact
    repeats: int = 3                  # slow touches (their spread is the repeatability)
    bias_window_s: float = 0.3
    settle_s: float = 0.3
    max_spread_mm: float = 0.15       # slow touches farther apart than this: not one surface


class TouchError(RuntimeError):
    pass


def measure_bias(rb, cfg: TouchConfig) -> tuple[np.ndarray, float]:
    """(the force at rest, its noise as the largest |F - mean|) over `bias_window_s`."""
    F = np.array(rb.forces(cfg.bias_window_s), float).reshape(-1, 3)
    if len(F) < 5:
        raise TouchError("no force readings: is the robot's data arriving?")
    bias = F.mean(axis=0)
    return bias, float(np.linalg.norm(F - bias, axis=1).max())


def descend(rb, v_m_s: float, travel_m: float, bias: np.ndarray, cfg: TouchConfig) -> dict[str, Any]:
    """Straight down at `v_m_s` until the force crosses the threshold (`confirm` samples in a
    row; the pose of the FIRST of them is the contact) or `travel_m` is used up. The motion
    is stopped before this returns, whatever happens."""
    z0 = float(rb.tcp()[2])
    hits, first = 0, None
    try:
        while True:
            rb.jog_down(v_m_s)                              # one control period
            pose = np.asarray(rb.tcp(), float)
            f = float(np.linalg.norm(np.asarray(rb.force(), float) - bias))
            if f > cfg.touch_force_n:
                hits += 1
                if first is None:
                    first = (pose, f)
                if hits >= cfg.confirm:
                    return {"contact": True, "pose": first[0], "force_n": first[1], "travel_m": z0 - float(first[0][2])}
            else:
                hits, first = 0, None
            if z0 - float(pose[2]) > travel_m:
                return {"contact": False, "pose": pose, "force_n": f, "travel_m": z0 - float(pose[2])}
    finally:
        rb.halt()


def touch_table(rb, cfg: Optional[TouchConfig] = None, log: Callable[[str], None] = print) -> dict[str, Any]:
    """Touch the table straight below the pen and come back up to where the pen was.

    `rb` needs: tcp() -> pose6, force() -> 3 (N), forces(seconds) -> the readings of that
    long at rest, jog_down(v) (command the speed for one control period and wait it),
    halt(), move(pose6, v) (a straight move, blocking), wait(seconds).

    Returns the contact point (the mean of the slow touches, m), each touch, their spread
    and the forces. Raises TouchError - after bringing the pen back up - when the table is
    not found, is hit too hard, or the slow touches do not agree."""
    cfg = cfg or TouchConfig()
    start = np.asarray(rb.tcp(), float)

    def up_to(z: float, what: str) -> None:
        target = np.asarray(rb.tcp(), float)
        target[2] = z
        rb.move(target, cfg.v_move_m_s)
        log(f"  {what}: up to z = {z * 1000:.2f} mm")

    def fail(msg: str) -> None:
        rb.halt()
        rb.move(start, cfg.v_move_m_s)
        raise TouchError(msg + " (the pen is back where it started)")

    bias, noise = measure_bias(rb, cfg)
    log(f"  force at rest: noise {noise:.2f} N (contact at {cfg.touch_force_n} N)")
    if noise > 0.6 * cfg.touch_force_n:
        fail(f"the force is too noisy at rest ({noise:.2f} N) to see a {cfg.touch_force_n} N contact")

    fast = descend(rb, cfg.v_fast_m_s, cfg.max_travel_m, bias, cfg)
    if not fast["contact"]:
        fail(f"no contact within {cfg.max_travel_m * 1000:.0f} mm below the start")
    log(f"  fast touch: contact at {fast['force_n']:.2f} N after {fast['travel_m'] * 1000:.1f} mm")
    z_fast = float(fast["pose"][2])
    up_to(z_fast + cfg.backoff_m, "release")                # at once: the pen is rigid
    if fast["force_n"] > cfg.abort_force_n:
        fail(f"the fast touch found {fast['force_n']:.1f} N (over {cfg.abort_force_n} N)")

    touches = []
    for k in range(max(1, cfg.repeats)):
        rb.wait(cfg.settle_s)
        bias, noise = measure_bias(rb, cfg)
        slow = descend(rb, cfg.v_slow_m_s, cfg.backoff_m + cfg.slow_extra_m, bias, cfg)
        if slow["contact"]:
            touches.append(slow)
            log(f"  slow touch {k + 1}: z = {slow['pose'][2] * 1000:.3f} mm at {slow['force_n']:.2f} N")
        up_to(z_fast + cfg.backoff_m, "release")
        if not slow["contact"]:
            fail(f"slow touch {k + 1} found nothing within {(cfg.backoff_m + cfg.slow_extra_m) * 1000:.0f} mm "
                 f"of the fast contact")
        if slow["force_n"] > cfg.abort_force_n:
            fail(f"slow touch {k + 1} found {slow['force_n']:.1f} N (over {cfg.abort_force_n} N)")
    rb.move(start, cfg.v_move_m_s)

    P = np.array([t["pose"][:3] for t in touches])
    spread = float(np.ptp(P[:, 2]) * 1000.0)
    if spread > cfg.max_spread_mm:
        raise TouchError(f"the slow touches are {spread:.2f} mm apart in height (over {cfg.max_spread_mm} mm): "
                         f"not one firm surface (the pen is back where it started)")
    return {"point_m": P.mean(axis=0), "points_m": P, "spread_mm": spread,
            "forces_n": [float(t["force_n"]) for t in touches], "fast_force_n": float(fast["force_n"]),
            "start_pose": start}
