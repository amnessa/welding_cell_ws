"""Flat plates placed by their outline in the views' height map (admittance_control/plate_outline.py),
through the whole replay (multiview_capture.refine_capture). No ROS.

Claims: a plate partly hidden under another ends within 2.5 mm / 2 deg of where it is, from a start
several millimetres off (point matching alone left it up to 19 mm off, and accepted it); the plate on
top is recognised whichever way the one-view heights came out; a set-up on a block works; a plate
registered on its other face is turned; a wrong plate is reported instead of placed; a plate that leans is not called level; the base
under a scanned pipe is laid too, on the table and on a block, and so is a plate with another standing on its rim.
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import plate_scenes as ps  # noqa: E402

pytest.importorskip("open3d")
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control import plate_outline as po  # noqa: E402

CONFIGS = ps.configs()


def run(tmp_path, cid, seed, start=None, **kw):
    objects = ps.world(CONFIGS[cid])
    rng = np.random.default_rng(100 + seed)
    start = start or [ps.jittered(T, rng, 2.5, 1.2) for _, T in objects]
    return ps.refine(ps.capture(tmp_path, objects, start, seed, **kw)), objects


@pytest.mark.parametrize("cid,top", [("lap_line__P2__ov40", "P2.ply"), ("edge_line__T1+T2__flush", "T1.ply")])
def test_a_plate_hidden_under_another_stays_where_it_is(tmp_path, cid, top):
    rp, objects = run(tmp_path, cid, 1)
    assert rp.diag.plates["on_top"] == top
    for r, (_, T) in zip(rp.results, objects):
        assert r.accepted, r.reason
        side, spin = ps.in_plane_error(ps.mm(r.T), T)
        assert side < 2.5 and spin < 2.0
        assert "level" in r.settled and "NOT level" not in r.settled
    assert "PLACED BY" not in mc.format_replay(rp)


def test_which_plate_is_on_top_does_not_come_from_the_saved_heights(tmp_path):
    objects = ps.world(CONFIGS["edge_line__T2+T3__flush"])
    start = [ps.tr(1.0, -2.0, 5.0) @ objects[0][1], ps.tr(-1.0, 1.5, -4.0) @ objects[1][1]]        # saved the wrong way round
    rp, _ = run(tmp_path, "edge_line__T2+T3__flush", 2, start)
    assert rp.diag.plates["on_top"] == "T3.ply"


def test_a_setup_raised_on_a_block(tmp_path):
    rp, objects = run(tmp_path, "butt_line_square__P1+P2__gap0", 3, block_mm=50.0)
    assert rp.diag.plates["raised"]
    for r, (_, T) in zip(rp.results, objects):
        assert r.accepted, r.reason
        assert ps.in_plane_error(ps.mm(r.T), T)[0] < 2.5
        assert abs(ps.mm(r.T)[2, 3] - T[2, 3]) < 3.0


def turned_over(name):
    """Half a turn about the axis across the seam edge through the plate's middle: the outlines overlay
    as well as they can, which is how a registration ends up on the wrong face."""
    from admittance_control.plate_joints import exact_entries
    o = np.asarray(exact_entries(ps.MODELS, [name])["parts"][name[:-4]]["outline_uv"], float)
    m = float(o[:, 0].mean()) + ps.L[name[:2]] / 2
    return ps.tr(m, 0, 4) @ np.diag([-1.0, 1.0, -1.0, 1.0]) @ ps.tr(-m, 0, 0)


@pytest.mark.parametrize("cid,k", [("butt_line_square__P1+P2__gap0", 0), ("edge_line__T1+T2__flush", 1), ("edge_line__T1+T2__flush", 0)])
def test_a_plate_registered_on_its_other_face_is_turned(tmp_path, cid, k):
    objects = ps.world(CONFIGS[cid])
    rng = np.random.default_rng(9)
    start = [ps.jittered(T, rng, 2.0, 1.0) for _, T in objects]
    start[k] = start[k] @ turned_over(objects[k][0])
    rp, _ = run(tmp_path, cid, 4, start)
    for i, (r, (_, T)) in enumerate(zip(rp.results, objects)):
        assert r.accepted, r.reason
        assert bool(r.turned) == (i == k)
        mm, deg = ps.in_plane_error(ps.mm(r.T), T, objects[i][0])
        assert mm < 2.5 and deg < 1.5
    assert "TURNED" in mc.format_replay(rp)


def test_only_t2_is_its_own_half_turn():
    assert [n for n in ("P1", "P2", "P3", "T1", "T2", "T3") if ps.half_turn(n + ".ply") is not None] == ["T2"]


def test_a_wrong_plate_is_reported(tmp_path):
    objects = ps.world(CONFIGS["butt_line_square__P2+P3__gap0"])          # the camera sees P2 and P3 ...
    cap = mc.load_capture(ps.capture(tmp_path, objects, [T for _, T in objects], 7))
    cap.assembly["objects"][1]["model"] = "T1.ply"                          # ... and T1 was registered for P3
    rp = mc.refine_capture(cap, ps.MODELS)
    assert "T1.ply" in rp.diag.plates["why"] and "WARNING: PLATES NOT PLACED" in mc.format_replay(rp)


def test_a_leaning_plate_is_not_called_level(tmp_path):
    name, T = ps.world(CONFIGS["butt_line_square__P1+P2__gap0"])[0]
    T = T @ ps.rx(1.7)                                                       # P1 alone, its far side 2 mm up
    rp = ps.refine(ps.capture(tmp_path, [(name, T)], [ps.tr(2, -2, 0) @ T], 5))
    r = rp.results[0]
    assert "NOT level" in r.settled
    assert np.degrees(np.arccos(np.clip(ps.mm(r.T)[:3, 2] @ T[:3, 2], -1, 1))) < 0.8


def test_a_strip_beside_the_plates_does_not_pull_them(tmp_path):
    c = (ps.W @ [235, 60, 0, 1.0])[:3]                                           # a 4 mm spacer 20 mm from the base's side
    rp, objects = run(tmp_path, "lap_line__P3__ov40", 6, extra=[((c[0] - 8, c[1] - 25, ps.TABLE_Z), (c[0] + 8, c[1] + 25, ps.TABLE_Z + 4))])
    for r, (_, T) in zip(rp.results, objects):
        assert r.accepted and ps.in_plane_error(ps.mm(r.T), T)[0] < 2.5


def test_clamps_touching_the_plate_do_not_refuse_it(tmp_path):
    # the bench's fixture: strips as high as the plate that rise at one end, pushed against it from three sides
    objects = ps.world(CONFIGS["corner_line__P1+P2__a90_gap0"])[:1]
    extra = []
    for x, y in ((40, 78), (120, 78), (-40, 30)):
        c = (ps.W @ [x, y, 0, 1.0])[:3]
        extra += [((c[0] - 9, c[1] - 9, ps.TABLE_Z), (c[0] + 60, c[1] + 9, ps.TABLE_Z + 5)),
                  ((c[0] + 40, c[1] - 9, ps.TABLE_Z), (c[0] + 60, c[1] + 9, ps.TABLE_Z + 20))]
    rng = np.random.default_rng(5)
    rp = ps.refine(ps.capture(tmp_path, objects, [ps.jittered(objects[0][1], rng, 2.0, 1.0)], 9, extra=extra))
    r = rp.results[0]
    assert r.accepted and "placed by its outline" in r.settled, rp.diag.plates
    assert ps.in_plane_error(ps.mm(r.T), objects[0][1])[0] < 2.5


def standing_mesh(name, x, y):
    """A scanned part upright on the base at (x, y): its longest box axis up, its lowest point on the top face."""
    from admittance_control.assembly_mesh import load_ply_mesh
    V = np.asarray(load_ply_mesh(ps.MODELS / name)[0], float)
    c = V.mean(0)
    axes = np.linalg.svd(V - c, full_matrices=False)[2]
    R = np.eye(4)
    R[:3, :3] = np.array([axes[1], np.cross(axes[0], axes[1]), axes[0]])
    P = (V - c) @ R[:3, :3].T
    return ps.W @ ps.tr(x - (P[:, 0].min() + P[:, 0].max()) / 2, y - (P[:, 1].min() + P[:, 1].max()) / 2, 4 - P[:, 2].min()) @ R @ ps.tr(*-c)


@pytest.mark.parametrize("pipe,block_mm", [("S42_20k.ply", 0.0), ("E101_20k.ply", 50.0), ("RM50_20k.ply", 50.0)])
def test_the_base_under_a_scanned_part_is_laid(tmp_path, pipe, block_mm):
    objects = [("BASE.ply", ps.W), (pipe, standing_mesh(pipe, 120, 75))]
    rng = np.random.default_rng(12)
    start = [ps.W @ ps.tr(110, 80, 0) @ ps.rz(3.0) @ ps.tr(-110 + 9, -80 - 7, 1.5), ps.jittered(objects[1][1], rng, 1.5, 0.6)]
    rp = ps.refine(ps.capture(tmp_path, objects, start, 8, block_mm=block_mm))
    r = rp.results[0]
    assert r.accepted and "placed by its outline" in r.settled, rp.diag.plates
    D = np.linalg.inv(ps.W) @ ps.mm(r.T)
    e = (D @ [110, 80, 2, 1.0])[:3] - [110, 80, 2]
    assert np.hypot(*e[:2]) < 2.5 and abs(np.degrees(np.arctan2(D[1, 0], D[0, 0]))) < 1.0
    assert "NOT PLACED" not in mc.format_replay(rp)


def test_a_plate_with_another_standing_on_its_rim_is_laid(tmp_path):
    rp, objects = run(tmp_path, "corner_line__P1+P2__a90_gap0", 11)
    assert all(r.accepted for r in rp.results) and "placed by its outline" in rp.results[0].settled, rp.diag.plates
    assert ps.in_plane_error(ps.mm(rp.results[0].T), objects[0][1])[0] < 2.5
    from admittance_control import plate_joints as pj
    names = [n for n, _ in objects]
    j = pj.seams_of([(r.name, r.T) for r in rp.results], pj.exact_entries(ps.MODELS, names))["joint"]
    assert j["type"] == "corner" and j["on_top"]


def test_without_an_exact_plate_there_is_nothing_to_lay():
    assert po.locator_for([], ["R101_20k.ply", "S42_20k.ply"], ps.MODELS, (0.0, 0.0, 0.0)) is None
    assert po.locator_for([], ["P1.ply", "P2.ply"], ps.MODELS, None) is None         # and without a table plane
