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


def _row(policy, K, shift, acc=1, n=1, truth=None):
    return {"selfcal": "on", "policy": policy, "K": K, "n": n, "accepted": acc, "settle_measure": "seam across",
            "settle_mm": shift, "settle_worst_mm": shift, "to_all_mean_mm": shift, "to_all_worst_mm": shift,
            "truth_median_mean_mm": truth, "truth_median_best_mm": truth, "truth_median_worst_mm": truth}


def test_the_result_settles_where_it_stops_moving():
    curve = [_row("planned", 1, 5.7), _row("planned", 2, 2.1), _row("planned", 3, 0.4), _row("planned", 4, 0.7),
             _row("planned", 5, 0.3), _row("planned+", 6, 0.2), _row("planned+", 7, 0.1),
             _row("random", 2, 0.1)]                                # random rows do not decide it
    assert vs.suggest_k(curve, 0.5) == 5                            # 3 is under 0.5 but 4 is not: it has not settled
    assert vs.suggest_k(curve, 1.0) == 3
    assert vs.suggest_k(curve, 0.05) is None
    refused = [_row("planned", 1, 0.1, acc=0), _row("planned", 2, 0.1)]
    assert vs.suggest_k(refused, 0.5) == 2                          # a count whose subset was refused is not it
    text = vs.suggestion_text(curve + [_row("random", 5, 0.9, acc=7, n=10)], 5, 0.5, 13)
    assert "from 5 views" in text and "planned:" in text and "random:" in text and "7/10" in text
    assert "not below the capture's own 13 views" in vs.suggestion_text(curve, None, 0.05, 13)
    # the count that uses every view of the capture is the reference itself, never the answer
    small = [_row("planned", 1, 5.3), _row("planned", 2, 6.0), _row("planned", 3, 0.9), _row("planned", 4, 0.0)]
    assert vs.suggest_k(small, 0.5) == 4 and vs.suggest_k(small, 0.5, n_views=4) is None
    assert vs.suggest_k(small, 1.0, n_views=4) == 3


def test_the_elbow_of_the_truth_curve_is_the_first_count_near_the_best():
    """The bench curve of 2026-12-02: 1.20, 1.37, 0.33, 0.42, 0.35 ... creeping up to 0.66 with
    thirteen views. The elbow is 3: more views were no better, and that is not held against it."""
    truth = [1.20, 1.37, 0.33, 0.42, 0.35, 0.35, 0.42, 0.48, 0.47, 0.43, 0.53, 0.56, 0.66]
    curve = [_row("planned" if k < 5 else "planned+", k + 1, 3.0, truth=t) for k, t in enumerate(truth)]
    assert vs.best_truth_k(curve) == 3
    assert vs.best_truth_k(curve, tol_mm=0.0) == 3 and vs.best_truth_k(curve, tol_mm=1.5) == 1
    assert vs.best_truth_k([_row("planned", 1, 1.0)]) is None       # no truth points: no elbow
    text = vs.suggestion_text(curve + [_row("random", 3, 3.0, truth=0.68)], None, 0.5, 13, 3)
    assert "ELBOW AT THE TRUTH POINTS: 3 views (0.33 mm; with all 13 views 0.66 mm)" in text
    assert "at 3 views - random:  truth median |e| 0.68 mm" in text


def test_the_seam_measure_ignores_a_slide_along_the_seam_and_a_plate_sliding_in_its_plane():
    parts, poses = _parts()
    # a tack at the foot of the post's -x wall: the plate's top (normal z) and the wall (normal -x)
    p0 = np.array([0.09, 0.10, 0.005])
    Tp = np.linalg.inv(poses[1])
    corners = [{"part_index": 0, "point_local": p0, "normal_local": np.array([0, 0, 1.0])},
               {"part_index": 1, "point_local": Tp[:3, :3] @ p0 + Tp[:3, 3], "normal_local": np.array([-1.0, 0, 0])}]
    assert vs.seam_shift_mm(corners, poses, poses) == pytest.approx([0.0, 0.0])
    slid = [poses[0].copy(), poses[1].copy()]
    slid[0][0, 3] += 0.004; slid[0][1, 3] -= 0.003                  # the plate slides 5 mm in its own plane
    slid[1][1, 3] += 0.002                                          # the post slides 2 mm ALONG the seam (y)
    assert vs.seam_shift_mm(corners, slid, poses) == pytest.approx([0.0, 0.0], abs=1e-9)
    off = [poses[0].copy(), poses[1].copy()]
    off[0][2, 3] += 0.0007; off[1][0, 3] -= 0.0012                  # plate 0.7 mm up, wall 1.2 mm outwards
    assert vs.seam_shift_mm(corners, off, poses) == pytest.approx([0.7, 1.2])
    assert vs.pose_shift_mm(parts, slid, poses) == pytest.approx(5.0)   # the old measure counted the slide
    assert vs.seam_shift_mm([], slid, poses).shape == (0,)


def test_a_prior_assembly_replaces_the_captures_own_poses():
    T = np.eye(4).tolist(); T2 = np.eye(4); T2[0, 3] = 0.008
    cap = {"objects": [{"model": "a.ply", "pose_static": T2.tolist()}, {"model": "b.ply", "pose_static": T}]}
    prior = {"objects": [{"model": "b.ply", "pose_static": T}, {"model": "a.ply", "pose_static": T, "T_static_camera": T}]}
    note = vs.use_prior(cap, prior)
    assert cap["objects"][0]["pose_static"] == T and cap["objects"][0]["T_static_camera"] == T
    assert "a.ply 8.0 mm / 0.00 deg" in note
    with pytest.raises(SystemExit):
        vs.use_prior(cap, {"objects": [{"model": "a.ply", "pose_static": T}]})


def test_the_offset_views_are_their_own_policy():
    meta = [{"kind": "planned", "rank": 0}, {"kind": "planned", "rank": 1}, {"kind": "random"}, {"kind": "random"},
            {"kind": "offset"}, {"kind": "offset"}, {"kind": "offset"}]
    subs, _ = vs.subsets(meta, draws=4, rng=np.random.default_rng(0))
    off = [(k, s) for p, k, s in subs if p == "offset"]
    assert sorted({k for k, _ in off}) == [1, 2, 3] and all(set(s) <= {4, 5, 6} for _, s in off)
    assert all(set(s) <= {2, 3} for p, _, s in subs if p == "random")           # the two random sets stay apart
    assert all(not (set(s) & {4, 5, 6}) for p, _, s in subs if p == "planned+")  # and are not mixed into planned+


def test_how_far_apart_the_views_stand():
    meta = [{"azimuth_deg": 0.0, "elevation_deg": 45.0}, {"azimuth_deg": 10.0, "elevation_deg": 45.0},
            {"azimuth_deg": 180.0, "elevation_deg": 45.0}, {"azimuth_deg": 90.0, "elevation_deg": 45.0}]
    d = vs.view_directions(meta)
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    mean_close, min_close = vs.spread_deg(d, (0, 1))
    mean_far, min_far = vs.spread_deg(d, (0, 2))
    assert mean_close == pytest.approx(7.07, abs=0.05) and mean_far == pytest.approx(90.0)   # opposite sides at 45 deg up
    m3, mn3 = vs.spread_deg(d, (0, 1, 2))
    assert mn3 == pytest.approx(min_close) and min_close < m3 < mean_far
    assert vs.spread_deg(d, (0,)) == (0.0, 0.0)
    assert len(vs.spread_subsets(13, 3, 300, np.random.default_rng(0))) == 286          # all of them
    some = vs.spread_subsets(16, 3, 300, np.random.default_rng(0))
    assert len(some) == 300 and len(set(some)) == 300 and all(len(s) == 3 for s in some)  # a sample of the 560


def test_which_views_compares_the_close_combinations_with_the_far_ones():
    # nine combinations: the error falls as the views stand farther apart
    rows = [{"views": [0, 1, k + 2], "mean_angle_deg": 20.0 + 10 * k, "min_angle_deg": 10.0, "truth_mm": 2.0 - 0.2 * k,
             "seam_mm": 1.0, "accepted": True} for k in range(9)]
    out, text = vs.which_views_summary(rows, planned_first=(0, 1, 9))
    assert out["n"] == 9 and out["k"] == 3 and out["measure"] == "error at the truth points"
    assert out["closest_third"]["mean_mm"] == pytest.approx(1.8) and out["farthest_third"]["mean_mm"] == pytest.approx(0.6)
    assert out["spearman_angle_vs_error"] == pytest.approx(-1.0)
    assert out["closest"]["views"] == [0, 1, 2] and out["farthest"]["views"] == [0, 1, 10]
    assert out["planned"]["truth_mm"] == pytest.approx(0.6) and out["planned"]["better_than_percent"] == pytest.approx(77.8, abs=0.1)
    assert "CLOSEST together" in text and "FARTHEST apart" in text and "better than 78 %" in text
    assert out["median_mm"] == pytest.approx(1.2) and out["q25_mm"] == pytest.approx(0.8) and out["q75_mm"] == pytest.approx(1.6)
    assert out["best_mm"] == pytest.approx(0.4) and out["worst_mm"] == pytest.approx(2.0) and out["accepted_percent"] == 100.0
    # without truth points the seam measure is used; a planned set that is not among the rows is simply not ranked
    for r in rows:
        r["truth_mm"] = None
    out, text = vs.which_views_summary(rows, planned_first=(5, 6, 7))
    assert out["measure"].startswith("seam across") and "planned" not in out


class _BoxN(_Box):
    """The same box, with the outward normal the real part shapes give."""

    def sdf(self, p):
        p = np.atleast_2d(np.asarray(p, float))
        sd = super().sdf(p)[0]
        g = np.zeros_like(p)
        for k in range(3):
            e = np.zeros(3); e[k] = 1e-5
            g[:, k] = (super().sdf(p + e)[0] - super().sdf(p - e)[0]) / 2e-5
        return sd, g / np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-12)


def _record(tmp_path, poses, contacts):
    """A mark record of dots in the root on the post's -x, +x and +y sides, the pen 45 degrees
    down toward the wall; `contacts`: where the pen stopped."""
    targets = [([0.09, 0.10, 0.005], [+1, 0, -1]), ([0.11, 0.10, 0.005], [-1, 0, -1]), ([0.10, 0.11, 0.005], [0, -1, -1])]
    marks = [{"contact": True, "tip_contact_m": list(c), "seam_id": 0, "tack_no": k + 1, "point_m": p,
              "axis_m": (np.asarray(a, float) / np.sqrt(2)).tolist()} for k, ((p, a), c) in enumerate(zip(targets, contacts))]
    rec = tmp_path / "tack_marks_p.json"
    rec.write_text(json.dumps({"assembly": {"objects": [{"pose_static": T.ravel().tolist()} for T in poses]}, "marks": marks}))
    return rec


def test_two_touches_on_opposite_walls_give_the_shift_across_and_the_pen_length_drops_out(tmp_path):
    parts, poses = _parts()                    # the post stands at x, y 0.09..0.11 on the plate
    for p, dims in zip(parts, ([0.2, 0.2, 0.005], [0.02, 0.02, 0.1])):
        p.shape = _BoxN(dims)
    # the contacts are IN THE ROOT, on the plate and on the wall at once: beside the post's
    # bottom edge, where the nearest surface of the post is not a clean wall
    C = np.array([[0.09, 0.10, 0.005], [0.11, 0.10, 0.005], [0.10, 0.11, 0.005]])
    rec = _record(tmp_path, poses, C)
    walls = vs.contact_walls([rec], parts)
    assert [sorted(w["part_index"] for w in ws) for ws in walls] == [[0, 1]] * 3      # the plate and the post at each
    pairs = vs.opposite_pairs(walls)
    assert [(p["part_index"], p["a"], p["b"]) for p in pairs] == [(1, 0, 1)]          # -x against +x; +y has no partner;
    assert pairs[0]["dot"] == pytest.approx(-1.0)                                     # the plate never pairs
    assert vs.pair_shift_mm(poses, C, pairs, walls) == pytest.approx([0.0], abs=1e-9)
    # the post registered 3 mm toward +x: the real one stands toward contact a (the -x side)
    side = [poses[0], poses[1].copy()]; side[1][0, 3] += 0.003
    assert vs.pair_shift_mm(side, C, pairs, walls) == pytest.approx([+3.0])
    # a slide of the post ALONG the pair's walls (y) is not across this pair
    along = [poses[0], poses[1].copy()]; along[1][1, 3] += 0.003
    assert vs.pair_shift_mm(along, C, pairs, walls) == pytest.approx([0.0], abs=1e-9)
    # a pen 0.6 mm longer than its TCP: every contact is recorded 0.6 mm back along the pen.
    # The contact score reads it as an error; the pair does not
    back = 0.0006 * np.array([[-1, 0, 1], [1, 0, 1]]) / np.sqrt(2)
    short = C.copy(); short[:2] += back
    assert np.all(vs.contact_residuals_mm(parts, poses, short[:2]) > 0.4)
    assert vs.pair_shift_mm(poses, short, pairs, walls) == pytest.approx([0.0], abs=1e-9)
    assert vs.pair_shift_mm(side, short, pairs, walls) == pytest.approx([+3.0])
    assert vs.opposite_pairs(walls[2:]) == [] and vs.opposite_pairs([]) == []
    assert vs.pair_shift_mm(poses, C, [], walls).shape == (0,)
    # a record without an assembly gives no faces, and so no pairs
    doc = json.loads(rec.read_text()); doc.pop("assembly"); rec.write_text(json.dumps(doc))
    assert vs.contact_walls([rec], parts) == [[], [], []] and vs.opposite_pairs(vs.contact_walls([rec], parts)) == []


def test_the_elbow_can_be_read_on_the_opposite_pairs(tmp_path):
    curve = [{"policy": "planned", "K": k, "n": 1, "accepted": 1, "truth_median_mean_mm": t, "pair_mean_mm": p}
             for k, t, p in ((1, 0.3, 2.0), (2, 0.9, 0.4), (3, 0.9, 0.3), (4, 0.9, 0.35))]
    assert vs.best_truth_k(curve) == 1                           # the contact score's elbow
    assert vs.best_truth_k(curve, key="pair_mean_mm") == 2       # the pairs': within 0.15 mm of the best (0.3)
    rec = tmp_path / "tack_marks_x.json"
    rec.write_text(json.dumps({"assembly": {"objects": [{"pose_static": np.eye(4).ravel().tolist()}] * 2},
                               "marks": [{"contact": True, "tip_contact_m": [0, 0, 0], "seam_id": 1, "tack_no": 3},
                                         {"contact": True, "tip_contact_m": [0, 0, 0], "seam_id": 0, "tack_no": 1, "seen_late": True},
                                         {"contact": False}]}))
    assert vs.contact_labels([rec]) == ["s1#3"] and len(vs.contact_points([rec])) == 1
    assert len(vs.aim_poses([rec], 2)) == 2 and vs.aim_poses([rec], 3) is None
