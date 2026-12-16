"""The twin check (multiview_refine.resolve_twins, 2026-12-16): a part saved as its
near-symmetric twin - a pipe with one cut end, end for end - is turned before refining, and
a part saved the right way round is left alone."""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

pytest.importorskip("open3d")
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "test")]
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control import multiview_refine as mr  # noqa: E402
from admittance_control import part_shapes as ps  # noqa: E402
from admittance_control.icp import load_ply_mesh, sample_mesh_surface  # noqa: E402
import test_mesh_shape as tm  # noqa: E402

MODELS = PKG / "models"
PIPE = "S42_20k.ply"                      # scanned: one square end, one cut (fishmouth) end


def test_an_exact_symmetry_needs_no_deciding():
    """A pipe with two square ends turned end for end is the same pipe: nothing to compare."""
    assert ps.MeshShape("tube.ply", *tm.tube_mesh(21.0, 19.0, 110.0)).near_symmetries() == []
    assert ps.MeshShape("box.ply", *tm.box_mesh(100.0, 60.0, 10.0)).near_symmetries() == []


def pipe_shape():
    if not (MODELS / PIPE).is_file():
        pytest.skip("the scanned pipe model is not here")
    v, f = load_ply_mesh(MODELS / PIPE)
    return ps.MeshShape(PIPE, np.asarray(v, float), f), np.asarray(v, float), f


def test_a_pipe_with_one_cut_end_has_twins():
    shape, _, _ = pipe_shape()
    classes = shape.near_symmetries()
    assert [c["label"] for c in classes] == ["as registered", "turned end for end"]
    assert classes[0]["turns"][0][0] == 0.0 and np.allclose(classes[0]["turns"][0][1], np.eye(4))
    flip = classes[1]["turns"][0][1]
    assert np.allclose(flip[:3, :3] @ flip[:3, :3].T, np.eye(3), atol=1e-9)
    assert np.trace(flip[:3, :3]) == pytest.approx(-1.0, abs=0.05)          # half a turn


def scene(seed=0, n_views=5):
    """The pipe alone, model frame = world, seen from `n_views` cameras 0.40 m away at 45 deg
    above its square end's plane: what each camera sees of the mesh, with 0.3 mm of noise."""
    shape, v, f = pipe_shape()
    rng = np.random.default_rng(seed)
    p, n = sample_mesh_surface(v, f, 40000, rng, return_normals=True)
    p = p / 1000.0
    cen = p.mean(0)
    axis = np.linalg.eigh(n.T @ n)[1][:, 0]                                # no normal points along the pipe
    s = (p - cen) @ axis
    top, bot = s > np.percentile(s, 98), s < np.percentile(s, 2)
    if np.ptp(s[top]) < np.ptp(s[bot]):                                    # the cut end spreads along the axis: it is "up"
        axis = -axis
    e1 = np.cross(axis, [1.0, 0.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    views = []
    for k in range(n_views):
        az = 2 * np.pi * k / n_views + 0.3
        c = cen + 0.40 * (np.cos(np.pi / 4) * (np.cos(az) * e1 + np.sin(az) * e2) + np.sin(np.pi / 4) * axis)
        ray = c - p
        L = np.linalg.norm(ray, axis=1)
        u = ray / L[:, None]
        see = np.einsum("ij,ij->i", n, u) > 0.3
        see[np.flatnonzero(see)[shape.first_hit(p[see] + 5e-4 * u[see], u[see]) < L[see]]] = False
        keep = np.flatnonzero(see)[::6]
        z = (cen - c) / np.linalg.norm(cen - c)
        x = np.cross(z, axis)
        x /= np.linalg.norm(x)
        views.append(mr.View(p[keep] + u[keep] * rng.normal(0.0, 0.0003, (len(keep), 1)), n[keep],
                             np.column_stack([x, np.cross(z, x), z]), c))
    return shape, v, f, p, axis, views


def part_at(T_saved, v, f, shape):
    rng = np.random.default_rng(1)
    p, n = sample_mesh_surface(v, f, 4000, rng, return_normals=True)
    return mr.Part(PIPE, p / 1000.0, n, v / 1000.0, T_saved, None, shape)


def nudge(mm, deg):
    T = np.eye(4)
    a = np.radians(deg)
    T[:3, :3] = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    T[:3, 3] = np.array([mm, -mm, mm]) / 1000.0 / np.sqrt(3)
    return T


@pytest.mark.parametrize("turn", [0, 6])                 # end for end, and end for end + 90 deg about the axis
def test_a_pipe_saved_end_for_end_is_turned_back(turn):
    shape, v, f, truth, axis, views = scene()
    G = shape.near_symmetries()[1]["turns"][turn][1]
    saved = nudge(2.0, 0.5) @ G
    (r,), _ = mr.refine_assembly([part_at(saved, v, f, shape)], views, mr.RefineConfig(online_selfcal=False), per_view=False)
    assert "end for end" in r.turned and np.allclose(r.T_registered, saved)
    assert r.accepted, r.reason
    # the cut end is up again: the true surface lies on the model at the refined pose
    d = np.abs(shape.sdf((truth - r.T[:3, 3]) @ r.T[:3, :3])[0]) * 1000
    assert np.percentile(d, 99) < 2.0, np.percentile(d, [50, 95, 99, 100])
    # ... and without the check it stays upside down: the fit alone cannot tell
    (r0,), _ = mr.refine_assembly([part_at(saved, v, f, shape)], views,
                                  mr.RefineConfig(online_selfcal=False, twin_check=False), per_view=False)
    d0 = np.abs(shape.sdf((truth - r0.T[:3, 3]) @ r0.T[:3, :3])[0]) * 1000
    assert r0.turned == "" and np.percentile(d0, 99) > 4.0


def test_a_pipe_saved_the_right_way_is_left_alone():
    shape, v, f, truth, axis, views = scene(seed=3)
    saved = nudge(3.0, 1.0)
    (r,), _ = mr.refine_assembly([part_at(saved, v, f, shape)], views, mr.RefineConfig(online_selfcal=False), per_view=False)
    assert r.turned == "" and r.T_registered is None and r.accepted
    assert r.twin_scores and min(s["turned_mm"] / s["saved_mm"] for s in r.twin_scores if s["points"] >= 20) > 1.0
    d = np.abs(shape.sdf((truth - r.T[:3, 3]) @ r.T[:3, :3])[0]) * 1000
    assert np.percentile(d, 99) < 1.5


def test_a_held_part_is_not_checked():
    shape, v, f, truth, axis, views = scene()
    saved = shape.near_symmetries()[1]["turns"][0][1]
    (r,), _ = mr.refine_assembly([part_at(saved, v, f, shape)], views,
                                 mr.RefineConfig(online_selfcal=False, hold=(PIPE,)), per_view=False)
    assert r.held and r.turned == "" and np.allclose(r.T, saved)
