"""admittance_control/tare_touch.py: the camera put a known distance from a pen-touched point.

The geometry is checked with the cell's own hand-eye and camera values and a table tilted like
the real one; the touch sequence against a simulated rigid table.
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from admittance_control import tare_touch as tt  # noqa: E402

# flange -> colour camera (the hand-eye of 2026-11-26, rounded) and the D435's infrared-to-colour values
X = np.array([[-0.9999, 0.0107, -0.0022, 0.0332],
              [-0.0107, -0.9999, 0.0038, 0.0885],
              [-0.0021, 0.0038, 1.0000, 0.0557],
              [0, 0, 0, 1.0]])
IR_TO_COLOR = {"rotation_row_major": [[0.99996465, 0.00839612, -0.00047065],
                                      [-0.00839387, 0.99995428, 0.00457762],
                                      [0.00050906, -0.00457351, 0.99998939]],
               "translation_m": [0.01482632, -0.00022690, -0.00017982]}
for _M in (X, None):                                                  # rounded numbers: make them exact rotations again
    if _M is None:
        _R = np.asarray(IR_TO_COLOR["rotation_row_major"])
        _U, _, _Vt = np.linalg.svd(_R)
        IR_TO_COLOR["rotation_row_major"] = (_U @ _Vt).tolist()
    else:
        _U, _, _Vt = np.linalg.svd(_M[:3, :3])
        _M[:3, :3] = _U @ _Vt
T_FLANGE_TCP = np.eye(4); T_FLANGE_TCP[:3, 3] = [0.0007, -0.0004, 0.1859]
T_FLANGE_DEPTH = tt.depth_in_flange(X, IR_TO_COLOR)


def _pen_down(xyz, yaw_deg=20.0):
    """A TCP pose with the pen pointing straight down (4x4, UR base)."""
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
    T[:3, 3] = xyz
    return T


def test_ur_poses_survive_the_round_trip_with_the_pen_pointing_down():
    T = _pen_down([0.52, -0.18, -0.05])                     # a rotation of 180 deg: the hard case
    assert np.allclose(tt.pose_to_T(tt.T_to_pose(T)), T, atol=1e-12)
    assert np.linalg.norm(tt.T_to_pose(T)[3:]) == pytest.approx(np.pi)
    assert tt.pen_tilt_deg(T) == pytest.approx(0.0, abs=1e-6)
    tilted = T.copy(); tilted[:3, :3] = T[:3, :3] @ tt.pose_to_T([0, 0, 0, np.radians(7.0), 0, 0])[:3, :3]
    assert tt.pen_tilt_deg(tilted) == pytest.approx(7.0)


def test_a_table_plane_stored_in_base_link_is_turned_into_the_robot_base():
    doc = {"frame": "base_link", "plane": {"normal": [0.0258, -0.0239, 0.9994], "centroid_m": [-0.5233, 0.1762, -0.1008]}}
    p0, n = tt.plane_in_ur_base(doc)
    assert p0 == pytest.approx([0.5233, -0.1762, -0.1008])            # x and y flip, z stays
    assert n[:2] == pytest.approx(np.array([-0.0258, 0.0239]) / np.linalg.norm(doc["plane"]["normal"]))
    assert np.linalg.norm(n) == pytest.approx(1.0) and n[2] > 0
    down = {"frame": "base", "plane": {"normal": [0.0, 0.0, -2.0], "centroid_m": [0.1, 0.2, 0.3]}}
    p0, n = tt.plane_in_ur_base(down)
    assert n == pytest.approx([0, 0, 1.0]) and p0 == pytest.approx([0.1, 0.2, 0.3])   # already the robot's frame; up
    assert tt.height_above_plane_mm([0.1, 0.2, 0.3015], p0, n) == pytest.approx(1.5)
    with pytest.raises(ValueError):
        tt.plane_in_ur_base({"frame": "world", "plane": doc["plane"]})


def test_the_depth_frame_is_the_colour_frame_moved_by_the_cameras_own_values():
    d = np.linalg.inv(X) @ T_FLANGE_DEPTH                              # the depth frame seen from the colour frame
    assert d[:3, 3] == pytest.approx(IR_TO_COLOR["translation_m"])
    assert abs(d[2, 3]) < 0.0003                                       # the two origins: 0.18 mm apart along the view


def test_the_camera_ends_exactly_the_asked_distance_from_the_touched_point():
    """The table tilted 2 deg like the real one, the pen 5 cm above it: at the target TCP pose
    the depth origin is 0.500 m from the touched point, square to the table, its axis through
    the point - and the image keeps its yaw."""
    n = np.array([-0.0258, 0.0239, 0.9994]); n /= np.linalg.norm(n)
    S = np.array([0.5232, -0.1762, -0.1008])
    T_tcp_now = _pen_down(S + [0, 0, 0.05])
    depth_now = tt.depth_frame(T_tcp_now, T_FLANGE_DEPTH, T_FLANGE_TCP)
    goal = tt.aim_camera(S, n, 0.500, depth_now)
    T_tcp_goal = tt.tcp_target(goal, T_FLANGE_DEPTH, T_FLANGE_TCP)
    rep = tt.camera_report(tt.depth_frame(T_tcp_goal, T_FLANGE_DEPTH, T_FLANGE_TCP), S, n)
    assert rep["along_axis_mm"] == pytest.approx(500.0, abs=1e-6)
    assert rep["perpendicular_mm"] == pytest.approx(500.0, abs=1e-6)
    assert rep["tilt_deg"] == pytest.approx(0.0, abs=1e-5) and rep["axis_off_mm"] == pytest.approx(0.0, abs=1e-6)
    turn = np.degrees(np.arccos((np.trace(goal[:3, :3].T @ depth_now[:3, :3]) - 1) / 2))
    assert turn < 2.5                                                  # the table's 2 deg and the camera's 0.25: no spin added
    # the flange rises by the distance minus what the camera already had, and steps sideways to
    # bring the camera (88 mm beside the pen) over the point
    flange_now, flange_goal = T_tcp_now @ np.linalg.inv(T_FLANGE_TCP), T_tcp_goal @ np.linalg.inv(T_FLANGE_TCP)
    assert 0.30 < flange_goal[2, 3] - flange_now[2, 3] < 0.34
    assert 0.07 < np.linalg.norm(flange_goal[:2, 3] - flange_now[:2, 3]) < 0.12


def test_the_distance_through_the_touched_point_does_not_depend_on_the_tables_tilt():
    """With the robot's vertical taken as the normal (--vertical) over a table that is really
    tilted 2 deg: the depth at the image centre is still 0.500 m, only the camera is not square."""
    n_true = np.array([-0.0258, 0.0239, 0.9994]); n_true /= np.linalg.norm(n_true)
    S = np.array([0.5232, -0.1762, -0.1008])
    depth_now = tt.depth_frame(_pen_down(S + [0, 0, 0.05]), T_FLANGE_DEPTH, T_FLANGE_TCP)
    goal = tt.aim_camera(S, [0, 0, 1.0], 0.500, depth_now)
    rep = tt.camera_report(goal, S, n_true)
    assert rep["along_axis_mm"] == pytest.approx(500.0, abs=1e-6) and rep["axis_off_mm"] == pytest.approx(0.0, abs=1e-6)
    assert rep["tilt_deg"] == pytest.approx(np.degrees(np.arccos(n_true[2])), abs=1e-6)
    assert rep["perpendicular_mm"] < 499.8
    with pytest.raises(ValueError):                                    # a camera looking sideways is refused
        side = depth_now.copy(); side[:3, :3] = tt.pose_to_T([0, 0, 0, np.radians(50.0), 0, 0])[:3, :3] @ depth_now[:3, :3]
        tt.aim_camera(S, [0, 0, 1.0], 0.500, side)


def test_a_short_pen_puts_the_surface_above_the_reported_tip():
    T = _pen_down([0.5, -0.2, -0.1015])
    assert tt.surface_point(T[:3, 3], T, 0.0) == pytest.approx(T[:3, 3])
    assert tt.surface_point(T[:3, 3], T, 0.65) == pytest.approx([0.5, -0.2, -0.10085])


# ------------------------------------------------------------------ the touch sequence ---
class _Robot:
    """A pen above a rigid table: the force rises by `k` N per metre pressed in."""
    DT = 0.002

    def __init__(self, z_table=-0.1008, above=0.05, k=20000.0, noise=0.05, offset=(0.4, -0.3, 6.0), seed=0):
        self.z_table, self.k, self.noise, self.offset = z_table, k, noise, np.asarray(offset, float)
        self.pose = np.array([0.52, -0.18, z_table + above, 0.0, np.pi, 0.0])
        self.rng = np.random.default_rng(seed)
        self.moving, self.halts, self.lowest, self.peak = False, 0, np.inf, 0.0

    def tcp(self):
        return self.pose.copy()

    def force(self):
        press = max(0.0, self.z_table - self.pose[2])
        self.peak = max(self.peak, self.k * press)
        return self.offset + [0.0, 0.0, self.k * press] + self.rng.normal(0.0, self.noise, 3)

    def forces(self, seconds):
        return [self.force() for _ in range(int(seconds / 0.004))]

    def jog_down(self, v):
        self.moving = True
        self.pose[2] -= v * self.DT
        self.lowest = min(self.lowest, self.pose[2])

    def halt(self):
        self.moving, self.halts = False, self.halts + 1

    def move(self, pose, v):
        assert not self.moving, "a move was commanded while the descent was still running"
        self.pose = np.asarray(pose, float).copy()

    def wait(self, seconds):
        pass


def test_the_touch_finds_the_table_and_brings_the_pen_back():
    rb = _Robot()
    start = rb.tcp()
    out = tt.touch_table(rb, log=lambda s: None)
    # 1.5 N on a 20 N/mm table is 0.075 mm of pressing: the slow touch reports the table that deep, no deeper
    assert -0.12 < (out["point_m"][2] - rb.z_table) * 1000 < -0.05
    assert out["spread_mm"] < 0.02 and len(out["forces_n"]) == 3 and out["points_m"].shape == (3, 3)
    assert out["point_m"][:2] == pytest.approx(start[:2])              # straight down
    assert np.allclose(rb.tcp(), start) and not rb.moving              # back up, stopped
    assert rb.halts == 4                                               # every descent ended with a stop
    assert rb.peak < 3.0                                               # the rigid pen was never pressed hard
    assert max(out["forces_n"]) < 2.0 and out["start_pose"] == pytest.approx(start)


def test_a_steady_force_offset_is_not_a_contact_and_no_table_is_reported_as_such():
    rb = _Robot(above=0.30)                                            # the table is out of the descent's range
    start = rb.tcp()
    with pytest.raises(tt.TouchError, match="no contact within 100 mm"):
        tt.touch_table(rb, log=lambda s: None)
    assert start[2] - rb.lowest == pytest.approx(0.100, abs=0.0005)    # it stopped at the travel limit
    assert np.allclose(rb.tcp(), start) and not rb.moving and rb.halts >= 1


def test_a_noisy_force_sensor_stops_the_run_before_any_motion():
    rb = _Robot(noise=0.8)
    start = rb.tcp()
    with pytest.raises(tt.TouchError, match="too noisy"):
        tt.touch_table(rb, log=lambda s: None)
    assert rb.lowest == np.inf and np.allclose(rb.tcp(), start)


def test_a_soft_surface_is_not_taken_for_the_table():
    """Something that gives way between touches (a sheet of foam, a part left on the table):
    the slow touches do not repeat, and no distance is built on them."""
    rb = _Robot(k=2000.0)                                              # 2 N/mm ...
    sink = iter([0.0, 0.0004, 0.0008, 0.0012, 0.0016])                 # ... and it sinks 0.4 mm at every release
    move = rb.move

    def move_and_sink(pose, v):
        move(pose, v)
        rb.z_table -= next(sink)
    rb.move = move_and_sink
    with pytest.raises(tt.TouchError, match="apart in height"):
        tt.touch_table(rb, log=lambda s: None)
    assert not rb.moving


def test_one_spike_of_force_is_not_a_contact():
    rb = _Robot(noise=0.0)
    calls = {"n": 0}
    force = rb.force

    def spiky():
        calls["n"] += 1
        f = force()
        return f + [0, 0, 5.0] if calls["n"] == 400 else f             # one sample of 5 N in mid-air
    rb.force = spiky
    out = tt.touch_table(rb, log=lambda s: None)
    assert -0.12 < (out["point_m"][2] - rb.z_table) * 1000 < -0.05     # the table, not the spike
