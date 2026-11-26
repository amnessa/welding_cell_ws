"""helper/calibration/handeye_ir.py: the hand-eye solved in the left infrared image.

The maths is tested on a simulated cell with a known answer: a camera bolted to the flange
at a known pose looks at a ChArUco board at a known place from 25 robot poses; the corners
are projected with pixel noise; the solver has to return the camera's pose. Then the step to
the colour frame, and the two ways a capture goes wrong that the numbers must show: a board
entered at the wrong size, and too little rotation between the views.
"""
from __future__ import annotations

import pathlib
import sys

import cv2
import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "helper" / "calibration"))
pytest.importorskip("scipy")
import handeye_ir as he  # noqa: E402

K = np.array([[632.8, 0, 640.1], [0, 632.8, 362.0], [0, 0, 1.0]])          # the left infrared camera


def _rot(axis, deg):
    return cv2.Rodrigues(np.asarray(axis, float) / np.linalg.norm(axis) * np.radians(deg))[0]


def _cell(n=25, seed=0, noise_px=0.1, max_tilt=35.0, square=0.0349):
    """(T_base_tool0 per view, object points, image points, the true camera-in-tool0, the true board)."""
    rng = np.random.default_rng(seed)
    X = he.T_of(_rot([0.02, 0.01, 1.0], 181.0), [0.020, 0.089, 0.054])        # like the real mount
    B = he.T_of(_rot([0, 0, 1], 25.0), [-0.30, 0.45, -0.09])                   # the board on the table
    nx, ny = 6, 5
    obj = np.array([[(i + 1) * square, (j + 1) * square, 0] for j in range(ny - 1) for i in range(nx - 1)], np.float32)
    centre = B[:3, :3] @ np.array([nx * square / 2, ny * square / 2, 0]) + B[:3, 3]
    T_bt, objs, imgs = [], [], []
    while len(T_bt) < n:
        tilt = np.radians(rng.uniform(0.3 * max_tilt, max_tilt)); az = rng.uniform(0, 2 * np.pi)
        d = np.array([np.sin(tilt) * np.cos(az), np.sin(tilt) * np.sin(az), np.cos(tilt)])   # from the board up to the camera
        z = -(B[:3, :3] @ d)                                                    # optical axis, towards the board
        x = np.cross(z, B[:3, 2]); x /= np.linalg.norm(x); y = np.cross(z, x)
        R = np.column_stack([x, y, z]) @ _rot([0, 0, 1], rng.uniform(-180, 180))
        T_bc = he.T_of(R, centre - z * rng.uniform(0.30, 0.60))
        C = np.linalg.inv(T_bc) @ B                                             # camera <- board
        p, _ = cv2.projectPoints(obj, cv2.Rodrigues(C[:3, :3])[0], C[:3, 3], K, None)
        p = p.reshape(-1, 2)
        if (p[:, 0] < 5).any() or (p[:, 0] > 1275).any() or (p[:, 1] < 5).any() or (p[:, 1] > 715).any():
            continue
        T_bt.append(T_bc @ np.linalg.inv(X)); objs.append(obj)
        imgs.append((p + rng.normal(0, noise_px, p.shape)).astype(np.float32))
    return T_bt, objs, imgs, X, B


def _off(X, X_true):
    return (np.linalg.norm(X[:3, 3] - X_true[:3, 3]) * 1000, he.angle_deg(X[:3, :3].T @ X_true[:3, :3]))


def test_the_camera_pose_is_recovered_from_noisy_views():
    T_bt, objs, imgs, X_true, B_true = _cell()
    r = he.solve(T_bt, objs, imgs, K)
    mm, deg = _off(r["X"], X_true)
    assert mm < 0.3 and deg < 0.06                                              # 0.1 px of noise
    assert r["rms_px"] == pytest.approx(0.1 * np.sqrt(2), rel=0.25)             # the noise, and nothing more
    assert np.linalg.norm(r["board_in_base"][:3, 3] - B_true[:3, 3]) * 1000 < 0.3
    # the refinement must not be worse than the closed form it starts from
    assert mm <= _off(r["X_park_martin"], X_true)[0] + 0.05
    se_mm, se_deg = he.jackknife(T_bt, objs, imgs, K, r["X"])
    assert np.all(se_mm < 0.5) and se_deg < 0.05 and mm < 4 * np.linalg.norm(se_mm) + 0.1


def test_a_board_entered_one_percent_small_moves_the_camera_along_its_axis():
    """The reason every board is measured: the size goes straight into the result."""
    T_bt, objs, imgs, X_true, _ = _cell(noise_px=0.0)
    r = he.solve(T_bt, [o * 0.99 for o in objs], imgs, K)
    d_cam = X_true[:3, :3].T @ (r["X"][:3, 3] - X_true[:3, 3]) * 1000
    assert abs(d_cam[2]) > 2.0 and abs(d_cam[2]) > 3 * np.hypot(d_cam[0], d_cam[1])
    assert r["rms_px"] > 0.02                                                   # and the fit shows it, faintly


def test_views_without_enough_tilt_are_reported_as_such():
    """Turning the camera about its own axis is not enough, and the spread must say so: the
    narrow set spins through 360 deg and still reads under 15."""
    wide = _cell(seed=1); narrow = _cell(seed=1, max_tilt=6.0)
    assert he.view_spread_deg(wide[0]) > 40.0 and he.view_spread_deg(narrow[0]) < 15.0
    # and it costs orientation: the same noise, the camera's direction several times worse
    # (0.23 deg against 0.007 here, which is 1.8 mm at 0.45 m); its position survives
    deg_wide = _off(he.solve(*wide[:3], K)["X"], wide[3])[1]
    deg_narrow = _off(he.solve(*narrow[:3], K)["X"], narrow[3])[1]
    assert deg_narrow > 5 * deg_wide and deg_narrow > 0.1


def test_the_colour_frame_follows_through_the_cameras_own_values():
    X_ir = he.T_of(_rot([0, 0, 1], 180.0), [0.020, 0.089, 0.054])
    R = _rot([0.3, 1.0, 0.2], 0.55); t = np.array([0.014826, -0.000227, -0.000180])   # p_colour = R p_ir + t
    X_c = he.to_color(X_ir, R, t)
    p_ir = np.array([0.03, -0.02, 0.45])
    p_c = R @ p_ir + t
    assert np.allclose(X_c[:3, :3] @ p_c + X_c[:3, 3], X_ir[:3, :3] @ p_ir + X_ir[:3, 3], atol=1e-12)
    # the colour camera sits 14.8 mm from the infrared one
    assert np.linalg.norm(X_c[:3, 3] - X_ir[:3, 3]) == pytest.approx(np.linalg.norm(t), abs=1e-9)


def test_stillness_is_judged_on_the_corners_two_frames_share():
    """At rest the detector returns 20 corners in one frame and 17 in the next
    (2026-11-26): a counter that restarted on a changed count never reached a capture."""
    ids = np.arange(20); pts = np.random.default_rng(0).uniform(100, 600, (20, 2)).astype(np.float32)
    a = (ids, None, pts)
    b = (ids[3:], None, pts[3:] + 0.1)                       # three corners missing, 0.1 px of jitter
    assert he.shift_px(a, b, 10) == pytest.approx(0.1, abs=1e-5)
    c = (ids, None, pts + np.array([1.5, 0.0], np.float32))  # the camera moved
    assert he.shift_px(a, c, 10) == pytest.approx(1.5, abs=1e-5)
    assert he.shift_px(a, (ids[:5], None, pts[:5]), 10) == float("inf")   # too few shared
