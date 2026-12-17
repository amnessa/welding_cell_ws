"""Pipes standing on a CUT end (2026-12-17): the seams of a steep mitre are found all round,
a saddle's spin is settled by its contact with the run pipe, and the run pipe is judged
filled for what stands on it. The bench case: S76 on R101 (gap along its foot -10 to +13 mm,
the seam in pieces, 3 tacks) and E60 tilted 30 deg on B2 (2 tacks)."""
from __future__ import annotations

import json
import pathlib
import sys

import numpy as np
import pytest

pytest.importorskip("open3d")
pytest.importorskip("trimesh")
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "test")]
from admittance_control import mesh_seams as ms  # noqa: E402
from admittance_control import multiview_refine as mr  # noqa: E402
from admittance_control import part_shapes as ps  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402

try:
    sfr.import_weldgen()
except Exception:  # noqa: BLE001 - the generator is not on this machine
    pytest.skip("weld_generator is not importable", allow_module_level=True)
from weldgen.constructors import _frame_T  # noqa: E402
from weldgen.geom import Slab, Tube  # noqa: E402


def _placed(pid, name, mesh):
    return ms.PlacedMesh(pid, name, np.asarray(mesh.vertices, float), np.asarray(mesh.faces))


def test_a_steep_mitre_gives_one_closed_seam_all_round():
    """A Ø102 pipe tilted 36 deg standing on its mitre: where it leans over the plate, the
    corner of its outside lies nearer to the bore's band than to its own. The outside seam
    lost that side and came out open, 458 mm with a 54 mm jump, for a 361 mm ellipse."""
    tilt = np.radians(36.0)
    T = _frame_T(np.array([np.sin(tilt), 0.0, np.cos(tilt)]), np.zeros(3))
    n_local = T[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    tube = Tube("B", "workpiece", 1, 51.0, 2.0, 150.0, T, base_cut={"kind": "plane", "n_local": n_local.tolist(), "d": 0.0})
    plate = Slab("A", "workpiece", 0, (400.0, 400.0, 4.0), np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -2.0], [0, 0, 0, 1]], float))
    seams = ms.compute_seams([_placed("A", "plate", plate.mesh()), _placed("B", "tube", tube.mesh())])
    weld = [s for s in seams if s["role"] == "weld"]
    bore = [s for s in seams if s["role"] == "bore"]
    assert len(weld) == 1 and len(bore) == 1 and weld[0]["closed"] and bore[0]["closed"]
    a, b = 51.0 / np.cos(tilt), 51.0                                   # the plate cuts the outside in an ellipse
    ellipse = np.pi * (3 * (a + b) - np.sqrt((3 * a + b) * (a + 3 * b)))
    assert weld[0]["length_mm"] == pytest.approx(ellipse, abs=1.5)
    P = np.asarray(weld[0]["polyline_mm"], float)
    assert np.abs(P[:, 2]).max() < 0.2                                  # on the plate
    u = P[:, 0] * np.cos(tilt)                                          # the ellipse in its plane
    assert np.abs(np.hypot(u, P[:, 1]) - 51.0).max() < 0.25
    assert np.linalg.norm(np.diff(P, axis=0), axis=1).max() < 1.5     # no jump
    # 54 deg on its acute side: the generator's torch cone does not fit there
    assert not weld[0]["weldable"] and weld[0]["reject_reason"] == "bisector_blocked"


def _saddle_scene(spin_deg: float):
    """R101-like run pipe along x, a Ø42 branch standing on it from above (fishmouthed), the
    branch's saved pose turned `spin_deg` about its own axis."""
    run_T = _frame_T(np.array([1.0, 0.0, 0.0]), np.array([-125.0, 0.0, 0.0]))
    run = Tube("A", "workpiece", 0, 51.0, 2.0, 250.0, run_T)
    stub = Tube("B", "workpiece", 1, 21.2, 2.0, 120.0, np.eye(4),
                base_cut={"kind": "cylinder", "point_local": [0.0, 0.0, 0.0], "axis_local": [1.0, 0.0, 0.0], "radius_mm": 51.0})
    parts = []
    for name, m, T in (("run.ply", run.mesh(), np.eye(4)), ("stub.ply", stub.mesh(), mr._T(
            np.array([[np.cos(np.radians(spin_deg)), -np.sin(np.radians(spin_deg)), 0],
                      [np.sin(np.radians(spin_deg)), np.cos(np.radians(spin_deg)), 0], [0, 0, 1.0]]), np.zeros(3)))):
        import trimesh
        v, f = trimesh.remesh.subdivide_to_size(np.asarray(m.vertices, float), np.asarray(m.faces), max_edge=4.0)
        m = trimesh.Trimesh(v, f, process=False)                          # as dense as a scan: the fit wants its wall
        shape = ps.MeshShape(name, v, f)
        rng = np.random.default_rng(0)
        idx = rng.choice(len(f), 3000)
        p = v[f[idx]].mean(axis=1) / 1000.0
        n = np.asarray(m.face_normals)[idx]
        parts.append(mr.Part(name, p, n, v / 1000.0, T, None, shape))
    return parts


def _rim_gap_range(parts, T_stub):
    t = parts[1].shape.tube()
    Tt = np.asarray(T_stub, float).copy()
    Tt[:3, 3] *= 1000.0
    Tt = Tt @ t["T"]
    w = (t["rim"] @ Tt[:3, :3].T + Tt[:3, 3]) / 1000.0
    g = mr.signed_distance_box(w, mr.box_of(parts[0], np.eye(4), filled=True))[0] * 1000.0
    return float(np.percentile(g, 98) - np.percentile(g, 2)), float(np.median(g))


def test_a_spun_saddle_is_settled_on_its_run_pipe():
    parts = _saddle_scene(60.0)
    t = parts[1].shape.tube()
    assert t is not None and t["base_kind"] == "cylinder"
    before, _ = _rim_gap_range(parts, parts[1].T_saved)
    assert before > 5.0                                                  # 60 deg off: the fishmouth rides on its points
    got = mr.settle_cut(parts, [p.T_saved for p in parts], mr.RefineConfig())
    assert set(got) == {1} and got[1]["base"] == "run.ply"
    assert abs(((got[1]["spin_deg"] + 60.0 + 90.0) % 180.0) - 90.0) < 1.0     # back by 60 (or 240: the fishmouth is 2-fold)
    after, median = _rim_gap_range(parts, parts[1].T_saved @ got[1]["M"])
    assert after < 0.5 and abs(median) < 0.5
    # a branch that already sits right is left alone
    assert mr.settle_cut(_saddle_scene(0.0), [np.eye(4)] * 2, mr.RefineConfig()) == {}


def test_the_run_pipe_is_filled_for_what_stands_on_it():
    """A point 5 mm inside the run pipe's outer surface, in its bore: through the 2 mm wall.
    Judged against the pipe's own surface it is outside (in the bore); against the pipe filled
    it is 5 mm in - which is how deep S42 and S60 had sunk into R101 unseen."""
    parts = _saddle_scene(0.0)
    run = parts[0]
    p = np.array([[0.0, 0.0, 0.046]])                                    # 5 mm below the top of the 51 mm pipe
    hollow = mr.signed_distance_box(p, mr.box_of(run, np.eye(4)))[0][0] * 1000.0
    filled = mr.signed_distance_box(p, mr.box_of(run, np.eye(4), filled=True))[0][0] * 1000.0
    assert hollow > 2.0 and filled == pytest.approx(-5.0, abs=0.2)
    # and only for the part standing on it
    stub = parts[1]
    assert mr._neighbours([run, stub], [np.eye(4)] * 2, 1)[0]["filled"] is False
    marked = [run, mr.dataclasses.replace(stub, stands_on="run.ply")]
    assert mr._neighbours(marked, [np.eye(4)] * 2, 1)[0]["filled"] is True
    assert mr._neighbours(marked, [np.eye(4)] * 2, 0)[0]["filled"] is False


CAPTURE = PKG / "scripts" / "foundationpose_results" / "multiview" / "20261217-150733"


@pytest.mark.skipif(not (CAPTURE / "capture.json").is_file(), reason="the S76-on-R101 capture of 2026-12-17 is not here")
def test_the_s76_saddle_capture_gives_one_closed_seam():
    """The bench capture of T_saddle__S76__rest, replayed: the branch's spin is settled (it was
    51 deg off) and the seam is one closed loop with a fit-up of a few tenths."""
    from admittance_control import multiview_capture as mc
    cap = mc.load_capture(CAPTURE)
    rp = mc.refine_capture(cap, PKG / "models", mr.RefineConfig(online_selfcal=False, online_selfcal_min_mm=float("inf")),
                           kinds=("planned",))
    stub = [r for r in rp.results if r.name == "S76_20k.ply"][0]
    assert stub.accepted and "rests" in stub.settled
    seams = ms.compute_seams(ms.placed_meshes([(r.name, r.T) for r in rp.results], PKG / "models"))
    weld = [s for s in seams if s["role"] == "weld"]
    assert len(weld) == 1 and weld[0]["closed"] and weld[0]["weldable"]
    assert weld[0]["length_mm"] == pytest.approx(251.4, abs=2.0)          # its twin's closed seam
    lo, hi = next(iter(weld[0]["fitup_mm"].values()))
    assert -2.5 < lo and hi < 2.5
