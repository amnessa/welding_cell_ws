"""Table plane from touches - the geometry of table_touchoff.py. Plain pytest."""

from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from admittance_control.table_probe import fit_plane, repeatability, touch_pattern  # noqa: E402


def test_default_pattern_is_a_hexagon_with_10cm_edges_plus_its_centre():
    pts = touch_pattern([0.4, -0.2])
    assert pts.shape == (7, 2)
    ring = pts[:6]
    edges = [np.linalg.norm(ring[i] - ring[(i + 1) % 6]) for i in range(6)]
    assert np.allclose(edges, 0.10)
    assert np.allclose(np.linalg.norm(ring - [0.4, -0.2], axis=1), 0.10)   # circumradius = edge
    assert np.allclose(pts[6], [0.4, -0.2])
    tri = touch_pattern([0.0, 0.0], edge_m=0.15, sides=3, with_centre=False)
    assert tri.shape == (3, 2) and np.allclose(np.linalg.norm(tri[0] - tri[1]), 0.15)
    with pytest.raises(ValueError):
        touch_pattern([0, 0], sides=2)


def test_plane_fit_recovers_height_tilt_and_noise():
    rng = np.random.default_rng(0)
    xy = touch_pattern([0.45, 0.1])
    tilt = np.deg2rad(0.5)
    z = -0.1123 + np.tan(tilt) * (xy[:, 0] - 0.45) + rng.normal(scale=2e-4, size=len(xy))
    fit = fit_plane(np.column_stack([xy, z]))
    assert fit["z_at_centroid_m"] == pytest.approx(-0.1123, abs=5e-4)
    assert fit["tilt_deg"] == pytest.approx(0.5, abs=0.3)
    assert fit["rmse_meaningful"] and 0.0 < fit["rmse_mm"] < 0.5
    exact = fit_plane(np.column_stack([xy[:3], z[:3]]))
    assert not exact["rmse_meaningful"] and exact["rmse_mm"] < 1e-9     # 3 points: no residual
    with pytest.raises(ValueError):
        fit_plane(np.zeros((2, 3)))


def test_repeatability_pools_per_spot_scatter():
    g1 = np.array([[0, 0, 0.0], [0, 0, 0.0002], [0, 0, -0.0002]])
    g2 = np.array([[1, 0, 0.0], [1, 0, 0.0]])
    rep = repeatability([g1, g2])
    assert rep["per_spot_z_std_mm"][0] == pytest.approx(0.1633, abs=1e-3)
    assert rep["pooled_z_std_mm"] == pytest.approx(np.sqrt((0.1633 ** 2 + 0) / 2), abs=1e-3)
    assert repeatability([g2[:1]])["pooled_z_std_mm"] is None


def test_tcp_error_is_recovered_from_contact_heights_on_a_known_plane():
    from admittance_control.table_probe import check_orientations, solve_tcp_error, slerp_R, rot_exp
    rng = np.random.default_rng(4)
    n = np.array([0.0175, -0.021, 1.0]); n /= np.linalg.norm(n)
    p0 = np.array([-0.516, 0.096, -0.0977])
    e_true = np.array([0.0021, -0.0013, 0.0008])            # a 2.5 mm lateral TCP error + 0.8 along
    P, Rs = [], []
    for tilt, az, axis, xh in check_orientations((0.0, 30.0)):
        z = axis / np.linalg.norm(axis)
        x = xh - (xh @ z) * z; x /= np.linalg.norm(x)
        R = np.column_stack([x, np.cross(z, x), z])
        true_tip = p0 + np.array([0.004, -0.003, 0.0])
        true_tip[2] = p0[2] - (n[0] * (true_tip[0] - p0[0]) + n[1] * (true_tip[1] - p0[1])) / n[2]
        reported = true_tip - R @ e_true + rng.normal(scale=1e-4, size=3) * np.array([1, 1, 1])
        P.append(reported); Rs.append(R)
    out = solve_tcp_error(np.array(P), np.array(Rs), n, p0)
    assert out["well_conditioned"]
    assert np.allclose(out["e_tcp_mm"][:2], [2.1, -1.3], atol=0.5)     # the lateral part: the question
    assert abs(out["lateral_mm"] - np.hypot(2.1, 1.3)) < 0.5
    # vertical touches alone cannot see the lateral error
    vert = solve_tcp_error(np.array(P[:4]), np.array(Rs[:4]), n, p0)
    assert not vert["well_conditioned"]
    R0 = rot_exp(np.array([0, 0, 0.3])); R1 = rot_exp(np.array([0.2, 0, 1.2]))
    assert np.allclose(slerp_R(R0, R1, 0.0), R0) and np.allclose(slerp_R(R0, R1, 1.0), R1)


def test_surface_vs_plane_measures_a_large_error_and_ignores_the_floor():
    from admittance_control.table_probe import surface_vs_plane, rot_exp
    rng = np.random.default_rng(5)
    n = np.array([0.0175, -0.021, 1.0]); n /= np.linalg.norm(n)
    p0 = np.array([-0.516, 0.096, -0.0977])
    # the camera's view of the table 0.4 m away from the touched patch, seen through an
    # extrinsic that is 20 mm too high and rotated 0.6 deg about x: offset and tilt
    xy = np.column_stack([rng.uniform(-0.10, 0.10, 6000) - 0.1, rng.uniform(-0.1, 0.1, 6000) + 0.45])
    z = p0[2] - (n[0] * (xy[:, 0] - p0[0]) + n[1] * (xy[:, 1] - p0[1])) / n[2]
    table = np.column_stack([xy, z])
    R = rot_exp(np.array([np.deg2rad(0.6), 0, 0]))
    c = table.mean(axis=0)
    seen = (table - c) @ R.T + c + np.array([0, 0, 0.020]) + rng.normal(scale=0.0008, size=table.shape)
    floor = np.column_stack([rng.uniform(-0.6, -0.2, 3000), rng.uniform(0.3, 0.6, 3000), np.full(3000, -0.75)])
    out = surface_vs_plane(np.vstack([seen, floor]), n, p0)
    assert "error" not in out, out
    assert out["height_offset_mm"] == pytest.approx(20.0, abs=0.5)
    assert out["tilt_deg"] == pytest.approx(0.6, abs=0.1)
    assert out["extrapolation_m"] > 0.3
    assert "error" in surface_vs_plane(floor, n, p0)                        # no table in view


def test_separate_tilt_splits_world_and_camera_parts():
    from admittance_control.table_probe import separate_tilt
    a = np.array([0.2, 0.1])                                   # table tilts 0.22 deg (world)
    b = np.array([0.6, -0.3])                                  # camera rotation error 0.67 deg
    yaws = np.array([0.0, 90.0, 180.0, 270.0, 45.0])
    tv = []
    for p in np.deg2rad(yaws):
        R = np.array([[np.cos(p), -np.sin(p)], [np.sin(p), np.cos(p)]])
        tv.append(a + R @ b)
    tv = np.array(tv)
    out = separate_tilt(np.linalg.norm(tv, axis=1), np.degrees(np.arctan2(tv[:, 1], tv[:, 0])), yaws)
    assert out["separable"]
    assert out["world_tilt_deg"] == pytest.approx(np.hypot(*a), abs=1e-6)
    assert out["camera_tilt_deg"] == pytest.approx(np.hypot(*b), abs=1e-6)
    same = separate_tilt([0.7, 0.7, 0.7], [110, 110, 110], [0, 5, 10])   # today's views: one yaw
    assert not same["separable"]


def test_refine_camera_rotation_recovers_a_known_tilt_error():
    from admittance_control.table_probe import refine_camera_rotation, rot_exp, tilt_to_normal
    n0 = np.array([0.0175, -0.021, 1.0]); n0 /= np.linalg.norm(n0)
    w_true = np.deg2rad([0.25, -0.30, 0.0])                   # the extrinsic's tilt error
    Rc = rot_exp(w_true)
    a = tilt_to_normal(n0, 0.35, 70.0)                        # the table there tilts too
    Rs, Ns = [], []
    for yaw in (-135.0, -51.0, 39.0, 127.0):                  # today's four wrist yaws
        y = np.deg2rad(yaw)
        # camera looking down (optical z = -base z), x along the yaw
        R = np.column_stack([[np.cos(y), np.sin(y), 0.0], [np.sin(y), -np.cos(y), 0.0], [0.0, 0.0, -1.0]])
        R = rot_exp(np.deg2rad([0.4, -0.2, 0.0])) @ R          # a slightly oblique view
        Rs.append(R); Ns.append(R @ Rc.T @ R.T @ a)           # what the used extrinsic shows
    out = refine_camera_rotation(np.array(Rs), np.array(Ns), n0)
    assert np.allclose(out["w_camera_deg"][:2], np.degrees(w_true[:2]), atol=0.02)
    assert out["world_tilt_deg"] == pytest.approx(0.35, abs=0.02)
    assert out["residual_deg"] < 0.01 and out["conditioning"] > 0.3
    # tilt_to_normal inverts the reported (tilt, azimuth)
    n = tilt_to_normal(n0, 0.7, 110.0)
    assert np.degrees(np.arccos(n @ n0)) == pytest.approx(0.7, abs=1e-9)


def test_a_touch_that_stopped_in_the_air_is_found_and_left_out():
    """2026-11-27: at 45 deg of tilt one touch reported contact 8 mm above the table (the
    pen hung in the air). The solve turned it into a 6 mm TCP error; the fit showed it."""
    from admittance_control.table_probe import check_orientations, solve_tcp_error, solve_tcp_error_robust
    rng = np.random.default_rng(2)
    n = np.array([0.0258, -0.0239, 1.0]); n /= np.linalg.norm(n)
    p0 = np.array([-0.5233, 0.1762, -0.1008])
    e_true = np.array([0.0010, 0.0002, -0.0007])
    P, Rs = [], []
    for tilt, az, axis, xh in check_orientations((0.0, 45.0)):
        z = axis / np.linalg.norm(axis)
        x = xh - (xh @ z) * z; x /= np.linalg.norm(x)
        R = np.column_stack([x, np.cross(z, x), z])
        P.append(p0 - R @ e_true + rng.normal(scale=3e-5, size=3)); Rs.append(R)
    P, Rs = np.array(P), np.array(Rs)
    clean = solve_tcp_error_robust(P, Rs, n, p0)
    assert clean["excluded"] is None and np.allclose(clean["e_tcp_mm"], [1.0, 0.2, -0.7], atol=0.15)
    bad = P.copy(); bad[6] -= 0.0115 * Rs[6][:, 2]            # stopped 11.5 mm short along the pen
    assert solve_tcp_error(bad, Rs, n, p0)["lateral_mm"] > 4.0          # what the plain solve reports
    out = solve_tcp_error_robust(bad, Rs, n, p0)
    assert out["excluded"] == 6 and out["excluded_height_mm"] > 7.0 and out["n_touches"] == 7
    assert np.allclose(out["e_tcp_mm"], [1.0, 0.2, -0.7], atol=0.2) and out["fit_with_all_mm"] > 1.0
    # a TCP that is simply wrong by several mm is NOT a false contact: every touch fits
    big = np.array([p0 - R @ np.array([0.004, -0.003, 0.002]) for R in Rs])
    assert solve_tcp_error_robust(big, Rs, n, p0)["excluded"] is None


def test_the_corrected_tcp_is_the_one_in_use_plus_the_error():
    """The sign, end to end: touches made with a TCP that is WRONG by a known amount give an
    error that, added to the TCP in use, returns the real tip (2026-11-30: the advice printed
    until then said 'minus', which would have doubled the error)."""
    from admittance_control.table_probe import check_orientations, corrected_tcp, solve_tcp_error
    n = np.array([0.0258, -0.0239, 1.0]); n /= np.linalg.norm(n)
    p0 = np.array([-0.5233, 0.1762, -0.1008])
    real_tip = np.array([0.0004, 0.0010, 0.1839])                 # flange -> real pen tip
    in_use = real_tip - np.array([0.0012, -0.0007, 0.0005])       # the TCP set on the robot
    P, Rs = [], []
    for tilt, az, axis, xh in check_orientations((0.0, 30.0, 45.0)):
        z = axis / np.linalg.norm(axis)
        x = xh - (xh @ z) * z; x /= np.linalg.norm(x)
        R = np.column_stack([x, np.cross(z, x), z])               # the tool's orientation (TCP = flange axes)
        flange = p0 - R @ real_tip                                # the REAL tip rests on the plane at p0
        P.append(flange + R @ in_use); Rs.append(R)               # what the robot reports as its TCP
    sol = solve_tcp_error(np.array(P), np.array(Rs), n, p0)
    assert sol["e_tcp_mm"] == pytest.approx([1.2, -0.7, 0.5], abs=1e-6)
    assert corrected_tcp(in_use, sol["e_tcp_mm"], lateral_only=False) == pytest.approx(real_tip, abs=1e-9)
    lateral = corrected_tcp(in_use, sol["e_tcp_mm"])
    assert lateral[:2] == pytest.approx(real_tip[:2], abs=1e-9) and lateral[2] == pytest.approx(in_use[2])
    # a TCP frame turned against the flange turns the error with it
    Rz = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    assert corrected_tcp(np.zeros(3), [1.0, 0.0, 0.0], Rz) == pytest.approx([0.0, 0.001, 0.0])
