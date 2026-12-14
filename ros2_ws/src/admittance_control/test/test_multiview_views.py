"""The multi-view VIEW PLANNER (admittance_control/multiview.py; step 2 of
notes/multiview_refine_plan.md). Plain pytest, no ROS.

Geometry: the bench T as registered on 2026-10-01 (the 250 x 256 x 8 base on its
fixture, the 250 x 99 x 8 ear standing on it diagonally), the real tool model and the
real marking config. Claims: the camera frame looks where it should; the visibility test
honours depth range, incidence and occlusion; the seam region is the strip either side
of the joint, not the touching faces; and the plan for the T has 4 feasible views at
0.40 m (never under the D435i's 0.28 m), sees BOTH faces of the ear, keeps every joint
inside its limits and away from the wrist and elbow singularities, and connects the
views and the way home with collision-free transits that end exactly at home.
"""

from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
# the bench CADs the recorded poses and captures were made with (not the live models/)
BENCH = PKG / "test" / "data" / "bench_models"
sys.path.insert(0, str(PKG))

from admittance_control import multiview as mv  # noqa: E402
from admittance_control.collision import CollisionModel  # noqa: E402
from admittance_control.kinematics import JOINT_LIMITS  # noqa: E402
from admittance_control.tack_reach import load_marking_config  # noqa: E402
from admittance_control.tool_model import load_tool_model  # noqa: E402

BASE = np.array([[-0.99432, 0.00976, 0.10594, -0.42685], [0.10569, -0.02313, 0.99413, -0.06161],
                 [0.01216, 0.99968, 0.02196, -0.05357], [0.0, 0.0, 0.0, 1.0]])
EAR = np.array([[0.66784, -0.74381, -0.02711, -0.60938], [-0.74351, -0.66837, 0.02196, 0.16042],
                [-0.03445, 0.00549, -0.99939, 0.056], [0.0, 0.0, 0.0, 1.0]])
OBJECTS = [("test_objv2_base.ply", BASE), ("test_objv2_ear.ply", EAR)]


@pytest.fixture(scope="module")
def scene():
    surfaces, boxes = mv.surfaces_from_models(OBJECTS, BENCH)
    cfg = load_marking_config(None)
    tool = load_tool_model(None, None)
    if tool.T_tool0_cam is None:
        pytest.skip("no camera extrinsic (notebooks/T_tcp_to_cam.npy) on this machine")
    model = CollisionModel(tool=tool, scene_boxes=boxes, table_z=cfg.table_z_m, clearance=cfg.clearance_m)
    return surfaces, boxes, cfg, tool, model


@pytest.fixture(scope="module")
def plan(scene):
    surfaces, boxes, cfg, tool, model = scene
    return mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q)


def test_look_at_frame():
    cam, tgt = np.array([0.3, 0.1, 0.4]), np.array([0.0, 0.0, 0.0])
    for roll in (0.0, 0.7, np.pi):
        T = mv.look_at(cam, tgt, roll)
        R = T[:3, :3]
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12) and np.linalg.det(R) == pytest.approx(1.0)
        assert np.allclose(R[:, 2], (tgt - cam) / np.linalg.norm(tgt - cam))       # optical axis
    T0 = mv.look_at(cam, tgt, 0.0)
    assert T0[:3, 1] @ np.array([0, 0, -1.0]) > 0                                    # image down ~ world down
    assert np.allclose(mv.look_at(cam, tgt, np.pi / 2)[:3, 0], T0[:3, 1])            # roll turns x onto y


def test_visibility_depth_incidence_occlusion():
    cfg = mv.ViewConfig()
    T = mv.look_at(np.array([0.0, 0.0, 0.40]), np.zeros(3))
    up = np.array([[0.0, 0.0, 1.0]])
    assert mv.visible(T, np.zeros((1, 3)), up, [], cfg)[0]
    assert not mv.visible(T, np.zeros((1, 3)), -up, [], cfg)[0]                      # facing away
    side = np.array([[np.cos(np.radians(70)), 0.0, np.sin(np.radians(70))]])
    assert not mv.visible(T, np.zeros((1, 3)), np.array([[1.0, 0.0, 0.0]]), [], cfg)[0]   # 90 deg incidence
    assert mv.visible(T, np.zeros((1, 3)), side, [], cfg)[0]                         # 20 deg incidence
    near = mv.look_at(np.array([0.0, 0.0, 0.20]), np.zeros(3))
    assert not mv.visible(near, np.zeros((1, 3)), up, [], cfg)[0]                     # under 0.28 m
    blocker = {"name": "b", "type": "box", "centre": np.array([0.0, 0.0, 0.2]), "R": np.eye(3),
               "half": np.array([0.02, 0.02, 0.01]), "group": "scene"}
    assert not mv.visible(T, np.zeros((1, 3)), up, [blocker], cfg)[0]                # occluded
    own = {"name": "own", "type": "box", "centre": np.array([0.0, 0.0, -0.004]), "R": np.eye(3),
           "half": np.array([0.05, 0.05, 0.004]), "group": "scene"}
    assert mv.visible(T, np.zeros((1, 3)), up, [own], cfg)[0]                         # its own face is not in the way


def test_seam_region_is_the_strip_beside_the_joint(scene):
    surfaces, boxes, *_ = scene
    cfg = mv.ViewConfig()
    pts, nrm, w, own = mv.seam_targets(surfaces, boxes, cfg)
    seam = w >= 1.0
    assert seam.sum() > 500 and (~seam).sum() > 1000
    assert set(own.tolist()) == {0, 1}
    d_other = np.where(own == 0, mv._points_box_distance(pts, boxes[1]), mv._points_box_distance(pts, boxes[0]))
    assert np.all(d_other[seam] < cfg.seam_band_m) and np.all(d_other > cfg.contact_gap_m)
    ear_n = EAR[:3, 1]                                         # the ear's thickness axis
    faces = seam & (np.abs(nrm @ ear_n) > 0.9)
    assert (nrm[faces] @ ear_n > 0).any() and (nrm[faces] @ ear_n < 0).any()     # both ear faces


def test_nearest_in_limits():
    ref = np.zeros(6)
    q = np.array([0.1, -0.2, 0.3, -0.4, 0.5, -7.97])
    out = mv.nearest_in_limits(q, np.array([0, 0, 0, 0, 0, -6.0]))
    assert out[5] == pytest.approx(-7.97 + 2 * np.pi)                            # back inside +-2 pi
    assert np.allclose(mv.nearest_in_limits(q[:5].tolist() + [1.0], ref), q[:5].tolist() + [1.0])


def test_plan_for_the_bench_t(plan, scene):
    surfaces, boxes, cfg, tool, model = scene
    vcfg = mv.ViewConfig()
    assert plan.ok, plan.summary()
    # n_views is the most it takes (5 since 2026-12-07); on this T a fifth view adds nothing
    # the first four have not seen three times, and the planner stops - as on the bench (SP3, RR1)
    assert len(plan.views) == 4 <= vcfg.n_views
    pts, nrm, w, _ = mv.seam_targets(surfaces, boxes, vcfg)
    seam = w >= 1.0
    ear_n = EAR[:3, 1]
    seen_any = np.any([v.seen for v in plan.views], axis=0)
    for sign in (1.0, -1.0):                                   # BOTH faces of the ear are seen
        face = seam & (sign * nrm @ ear_n > 0.9)
        assert seen_any[face].mean() > 0.5
    assert plan.coverage["seam_1"] > 0.9 and plan.coverage["seam_2"] > 0.3
    sing = np.sin(cfg.wrist_singularity_margin_rad)
    for k, v in enumerate(plan.views):
        assert np.linalg.norm(v.T_cam[:3, 3] - plan.target_m) == pytest.approx(vcfg.distance_m)
        depth = (pts[v.seen] - v.T_cam[:3, 3]) @ v.T_cam[:3, 2]
        assert depth.min() > vcfg.min_depth_m                 # never under the D435i minimum
        assert all(lo <= qk <= hi for qk, (lo, hi) in zip(v.q, JOINT_LIMITS))
        assert abs(np.sin(v.q[4])) >= sing and abs(np.sin(v.q[2])) >= sing
        assert v.clearance_m >= cfg.transit_clearance_m
        assert np.allclose(plan.paths[k][-1], v.q)            # the transit ends at the view
        if k:
            assert np.allclose(plan.paths[k][0], plan.views[k - 1].q)   # ... and starts at the last one
    dirs = np.array([v.direction for v in plan.views])
    cos = dirs @ dirs.T - 2 * np.eye(len(dirs))
    assert cos.max() < np.cos(np.radians(vcfg.min_separation_deg))   # directions kept apart
    assert np.allclose(plan.paths[0][0], cfg.home_q)
    assert plan.home_path is not None and np.allclose(plan.home_path[-1], cfg.home_q)   # exactly home


def test_too_few_views_fails_cleanly(scene):
    surfaces, boxes, cfg, tool, model = scene
    vcfg = mv.ViewConfig(min_depth_m=0.9)                     # every target closer than the minimum
    p = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, vcfg, plan_paths=False)
    assert not p.ok and "usable view" in p.reason and not p.views


def test_random_views_are_added_after_the_planned_ones(plan, scene):
    """The view study (2026-11-27): `n_random_views` more views at random directions. The
    planned picks must stay exactly what they are without it, and the same seed must give
    the same random views (a capture has to be repeatable)."""
    surfaces, boxes, cfg, tool, model = scene
    vcfg = mv.ViewConfig(n_random_views=3, random_seed=5)
    p = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, vcfg, plan_paths=False)
    planned = sorted((v for v in p.views if v.kind == "planned"), key=lambda v: v.rank)
    rand = [v for v in p.views if v.kind == "random"]
    assert [v.rank for v in planned] == list(range(len(planned)))
    base = {(v.azimuth_deg, v.elevation_deg, v.roll_deg) for v in plan.views}
    assert {(v.azimuth_deg, v.elevation_deg, v.roll_deg) for v in planned} == base
    assert all(v.kind == "planned" and v.rank >= 0 for v in plan.views)       # the normal run: none
    assert len(rand) == 3
    for v in rand:
        assert 30.0 <= v.elevation_deg <= 75.0 and v.q is not None and v.seen.any() and v.rank == -1
        others = [u for u in p.views if u is not v]
        assert max(float(v.direction @ u.direction) for u in others) <= np.cos(np.radians(10.0)) + 1e-9
    again = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, vcfg, plan_paths=False)
    key = lambda vs: sorted((round(v.azimuth_deg, 6), round(v.elevation_deg, 6)) for v in vs if v.kind == "random")
    assert key(again.views) == key(p.views)
    assert "RANDOM" in p.summary() and "pick 1" in p.summary()


def test_offset_views_aim_beside_the_centre(plan, scene):
    """The view study's third set (2026-12-03): random directions whose camera looks at a point
    up to `offset_radius_m` beside the parts' centre, from the same distance. The planned and
    the random views must stay exactly what they are without it."""
    surfaces, boxes, cfg, tool, model = scene
    both = mv.ViewConfig(n_random_views=3, random_seed=5)
    vcfg = mv.ViewConfig(n_random_views=3, random_seed=5, n_offset_views=3, offset_radius_m=0.05)
    ref = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, both, plan_paths=False)
    p = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, vcfg, plan_paths=False)
    key = lambda vs, kind: sorted((round(v.azimuth_deg, 6), round(v.elevation_deg, 6), v.roll_deg) for v in vs if v.kind == kind)
    assert key(p.views, "planned") == key(ref.views, "planned") and key(p.views, "random") == key(ref.views, "random")
    off = [v for v in p.views if v.kind == "offset"]
    assert len(off) == 3 and all(v.aim_offset_m is None for v in p.views if v.kind != "offset")
    for v in off:
        d = float(np.linalg.norm(v.aim_offset_m))
        assert 0.3 * 0.05 - 1e-9 <= d <= 0.05 + 1e-9                          # beside the centre, never on it
        cam, z = v.T_cam[:3, 3], v.T_cam[:3, 2]
        aim = p.target_m + v.aim_offset_m
        assert np.linalg.norm(cam - aim) == pytest.approx(0.40)               # the same distance, to its own aim point
        assert np.allclose(np.cross(aim - cam, z), 0.0, atol=1e-9)            # the optical axis goes through the aim point
        miss = np.linalg.norm(np.cross(p.target_m - cam, z))                  # ... and past the centre
        assert 0.0 < miss <= 0.05 + 1e-9
        assert 30.0 <= v.elevation_deg <= 75.0 and v.q is not None and v.seen.any() and v.rank == -1
        others = [u for u in p.views if u is not v]
        assert max(float(v.direction @ u.direction) for u in others) <= np.cos(np.radians(10.0)) + 1e-9
    assert "OFFSET (aims" in p.summary() and "RANDOM" in p.summary()


def test_a_part_alone_is_planned_for_its_whole_surface(scene):
    """No second part, so no seam region: every candidate used to be refused ("sees no seam
    region"). The whole surface is the target then (a flat plate is seen three times over
    after four views, where the planner stops)."""
    _, _, cfg, tool, _ = scene
    surfaces, boxes = mv.surfaces_from_models(OBJECTS[:1], BENCH)
    model = CollisionModel(tool=tool, scene_boxes=boxes, table_z=cfg.table_z_m, clearance=cfg.clearance_m)
    plan = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q)
    assert plan.ok and plan.whole_surface and 4 <= len(plan.views) <= mv.ViewConfig().n_views
    assert "WHOLE part surfaces" in plan.summary()
    assert plan.coverage["seam_1"] > 0.8                       # of the surface a camera above the table can see


def test_a_loose_box_does_not_hide_its_own_part():
    """A part with no registry entry has only the bounding box of its model, which for a
    scanned model is far larger than the part: its surface lies INSIDE the box. Such a box
    must not hide the part's own points (it still hides another part's)."""
    cfg = mv.ViewConfig()
    T = mv.look_at(np.array([0.0, 0.0, 0.40]), np.zeros(3))
    pts, up = np.zeros((2, 3)), np.array([[0.0, 0.0, 1.0]] * 2)
    box = {"name": "b", "type": "box", "centre": np.zeros(3), "R": np.eye(3), "half": np.full(3, 0.06),
           "group": "scene", "part": 0}
    own = np.array([0, 1])                                     # the first point is the box's own part, the second is not
    assert not mv.visible(T, pts, up, [box], cfg).any()        # a tight box of a registered part hides what is inside it
    assert not mv.visible(T, pts, up, [box], cfg, own).any()
    seen = mv.visible(T, pts, up, [{**box, "loose": True}], cfg, own)
    assert seen[0] and not seen[1]


def test_random_views_stand_at_their_own_distances(scene):
    """The random views of the real test set: each at a distance drawn from
    random_distance_range_m, the planned ones still at distance_m."""
    surfaces, boxes, cfg, tool, model = scene
    vcfg = mv.ViewConfig(n_random_views=5)
    lo, hi = vcfg.random_distance_range_m
    assert (lo, hi) == (0.35, 0.55)
    plan = mv.plan_views(surfaces, boxes, tool, model, cfg, cfg.home_q, vcfg)
    assert plan.ok
    dist = {k: [float(np.linalg.norm(v.T_cam[:3, 3] - plan.target_m)) for v in plan.views if v.kind == k]
            for k in ("planned", "random")}
    assert dist["planned"] and np.allclose(dist["planned"], vcfg.distance_m)
    assert len(dist["random"]) >= 3 and all(lo <= d <= hi for d in dist["random"])
    assert max(dist["random"]) - min(dist["random"]) > 0.03          # not one distance
    assert "RANDOM at" in plan.summary()

