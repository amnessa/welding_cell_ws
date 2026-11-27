"""scripts/multiview_view_study.py: the pieces that decide what the view study reports.

The refinement itself is tested elsewhere; here the score (a pen contact against the parts'
surfaces), the subsets a capture is cut into, and the reading of the mark records.
"""
from __future__ import annotations

import json
import pathlib
import sys
from types import SimpleNamespace

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
import multiview_view_study as vs  # noqa: E402


class _Box:
    """A box 0..dims (m) with the signed distance the part shapes give: + outside."""

    def __init__(self, dims):
        self.h = np.asarray(dims, float) / 2.0

    def sdf(self, p):
        q = np.abs(np.atleast_2d(p) - self.h) - self.h
        return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0), None


def _parts():
    plate = SimpleNamespace(shape=_Box([0.2, 0.2, 0.005]), pts=np.random.default_rng(0).uniform(0, 0.2, (50, 3)))
    post = SimpleNamespace(shape=_Box([0.02, 0.02, 0.1]), pts=np.random.default_rng(1).uniform(0, 0.02, (50, 3)))
    T_post = np.eye(4); T_post[:3, 3] = [0.09, 0.09, 0.005]          # standing on the plate
    return [plate, post], [np.eye(4), T_post]


def test_a_contact_on_the_real_surface_scores_zero_and_the_sign_says_which_side():
    parts, poses = _parts()
    C = np.array([[0.05, 0.05, 0.005],        # on the plate top
                  [0.09, 0.10, 0.030],        # on the post's wall
                  [0.09, 0.10, 0.005]])       # in the root: on both
    assert np.allclose(vs.contact_residuals_mm(parts, poses, C), 0.0, atol=1e-9)
    # the plate registered 2 mm too LOW: the pen stopped 2 mm outside it (+)
    low = [poses[0].copy(), poses[1]]; low[0][2, 3] -= 0.002
    assert vs.contact_residuals_mm(parts, low, C[:1])[0] == pytest.approx(+2.0)
    # 2 mm too HIGH: the contact is inside the registered plate (-)
    high = [poses[0].copy(), poses[1]]; high[0][2, 3] += 0.002
    assert vs.contact_residuals_mm(parts, high, C[:1])[0] == pytest.approx(-2.0)
    # the post 3 mm off sideways: the wall contact shows it, the plate contact cannot
    side = [poses[0], poses[1].copy()]; side[1][0, 3] += 0.003
    e = vs.contact_residuals_mm(parts, side, C[:2])
    assert e[0] == pytest.approx(0.0, abs=1e-9) and e[1] == pytest.approx(+3.0)
    assert vs.contact_residuals_mm(parts, poses, np.zeros((0, 3))).shape == (0,)


def test_the_shift_between_two_pose_sets_is_the_worst_part():
    parts, poses = _parts()
    moved = [poses[0], poses[1].copy()]; moved[1][1, 3] += 0.0015
    assert vs.pose_shift_mm(parts, moved, poses) == pytest.approx(1.5)
    assert vs.pose_shift_mm(parts, poses, poses) == 0.0


def test_planned_subsets_follow_the_pick_order_and_random_ones_use_the_random_views():
    meta = [{"kind": "random"}, {"kind": "planned", "rank": 2}, {"kind": "planned", "rank": 0},
            {"kind": "random"}, {"kind": "planned", "rank": 1}, {"kind": "random"}]
    subs, note = vs.subsets(meta, draws=5, rng=np.random.default_rng(0))
    assert note == ""
    assert [s for p, _, s in subs if p == "planned"] == [(2,), (2, 4), (2, 4, 1)]   # the visiting order is not the pick order
    rnd = [(k, s) for p, k, s in subs if p == "random"]
    assert all(set(s) <= {0, 3, 5} and len(s) == k for k, s in rnd)
    assert sorted(s for k, s in rnd if k == 1) == [(0,), (3,), (5,)]               # only three exist: no repeats
    assert [s for k, s in rnd if k == 3] == [(0, 3, 5)]
    assert all(k <= 2 for _, k, _ in vs.subsets(meta, 5, np.random.default_rng(0), max_k=2)[0])
    # past the planner's own stop: all three planned views and 1, 2, 3 of the random ones
    plus = [(k, s) for p, k, s in subs if p == "planned+"]
    assert sorted({k for k, _ in plus}) == [4, 5, 6]
    assert all(s[:3] == (2, 4, 1) and set(s[3:]) <= {0, 3, 5} and len(s) == k for k, s in plus)
    assert [s for k, s in plus if k == 6] == [(2, 4, 1, 0, 3, 5)]


def test_a_capture_without_kinds_is_still_cut_up_and_says_so():
    meta = [{"azimuth_deg": a} for a in (0, 90, 180, 270)]                          # before 2026-11-27
    subs, note = vs.subsets(meta, draws=3, rng=np.random.default_rng(1))
    assert "order they were visited" in note and "no random views" in note
    assert [s for p, _, s in subs if p == "planned"] == [(0,), (0, 1), (0, 1, 2), (0, 1, 2, 3)]
    assert len([1 for p, k, _ in subs if p == "random" and k == 2]) == 3
    assert not [1 for p, _, _ in subs if p == "planned+"]                           # nothing to add


def test_contacts_are_read_from_the_records_and_can_be_recomputed_with_another_tip(tmp_path):
    from admittance_control.kinematics import ur5e_fk
    q = [-0.78, -1.62, -1.03, -2.20, 2.07, -1.64]
    tip = np.array([0.0007, -0.0004, 0.1859])
    rec = (ur5e_fk(np.array(q)) @ np.r_[0.00107, -0.00135, 0.18091, 1.0])[:3]      # written with the old typed tip
    f = tmp_path / "tack_marks_x.json"
    f.write_text(json.dumps({"marks": [
        {"contact": True, "tip_contact_m": rec.tolist(), "q_contact": q},
        {"contact": False, "tip_contact_m": None, "q_contact": None},              # a descent that found nothing
    ]}))
    assert np.allclose(vs.contact_points([f]), [rec])
    again = vs.contact_points([f], retip=tip)
    assert again.shape == (1, 3)
    assert np.linalg.norm(again[0] - rec) * 1000 == pytest.approx(np.linalg.norm(tip - [0.00107, -0.00135, 0.18091]) * 1000, abs=1e-6)
    assert vs.contact_points([]).shape == (0, 3)


def test_the_scorer_keeps_contacts_sheet_distances_and_angles_apart():
    """A filled hand sheet's rows and the loose contacts are scored together for any poses
    (2026-11-27: the study crashed on its first filled sheet - the table's own list had
    taken the name of the sheet's rows)."""
    parts, poses = _parts()
    C = np.array([[0.05, 0.05, 0.005]])                                 # a loose contact on the plate top
    Tp = np.linalg.inv(poses[1])
    wall = np.array([0.09, 0.10, 0.030])                                # a real point on the post's -x wall
    hand = [{"kind": "distance", "part_index": 1, "point_m": wall, "normal_local": np.array([-1.0, 0, 0]),
             "plane_point_local": Tp[:3, :3] @ wall + Tp[:3, 3]},
            {"kind": "angle", "part_indices": [0, 1], "measured_deg": 90.0,
             "normals_local": [np.array([0, 0, 1.0]), np.array([-1.0, 0, 0])]}]
    distance, angle, n = vs.truth_scorer(parts, C, hand)
    assert n == 2
    assert distance(poses) == pytest.approx([0.0, 0.0], abs=1e-9) and angle(poses) == pytest.approx([0.0])
    hand.clear()                                                        # the caller's list is not the scorer's
    moved = [poses[0], poses[1].copy()]; moved[1][0, 3] += 0.002        # the post registered 2 mm in +x
    assert distance(moved) == pytest.approx([0.0, +2.0], abs=1e-9)      # the real -x wall is 2 mm farther out (-x) than registered
    lean = np.radians(1.5)
    tilted = [poses[0], poses[1].copy()]
    tilted[1][:3, :3] = np.array([[np.cos(lean), 0, np.sin(lean)], [0, 1, 0], [-np.sin(lean), 0, np.cos(lean)]])
    assert abs(angle(tilted)[0]) == pytest.approx(1.5, abs=1e-6)
    d0, a0, n0 = vs.truth_scorer(parts, np.zeros((0, 3)), [])
    assert n0 == 0 and d0(poses).shape == (0,) and a0(poses).shape == (0,)
