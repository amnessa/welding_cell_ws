"""The twin gate's distances leave out faces that cannot be the nearest (2026-12-22). The nearest
distance and the nearest part must be those of the version that tried every face, kept here."""
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh
from scipy.spatial import cKDTree

from weldgen.geom import from_object
from weldgen.render.gate import distance_to_mesh, distances_to_meshes, point_triangle_distance, residual_mm

ROOT = Path(__file__).resolve().parents[1]


def _ref_distance(xyz: np.ndarray, mesh, k: int = 32, exact_above_mm: float = 0.05,
                     brute_chunk: int = 1000) -> np.ndarray:
    """Distance to a mesh WITHOUT rtree (D9).

    Pass 1: exact distance to the `k` faces whose centroids are nearest each point. That can
    only OVER-estimate (a long thin triangle's centroid is far from its ends), so pass 2
    recomputes, brute force over every face, any point whose pass-1 distance exceeds
    `exact_above_mm`. In a passing render that is a handful of points; in a failing one it
    is the honest number.
    """
    xyz = np.asarray(xyz, float)
    tri = np.asarray(mesh.triangles, dtype=float)                 # (F, 3, 3)
    F = len(tri); k = min(k, F)
    _, idx = cKDTree(tri.mean(1)).query(xyz, k=k, workers=-1)
    idx = idx.reshape(len(xyz), k)
    P = np.repeat(xyz, k, axis=0); T = tri[idx.ravel()]
    d = point_triangle_distance(P, T[:, 0], T[:, 1], T[:, 2]).reshape(len(xyz), k).min(axis=1)
    redo = np.flatnonzero(d > exact_above_mm)
    for c0 in range(0, len(redo), brute_chunk):
        sel = redo[c0:c0 + brute_chunk]
        P = np.repeat(xyz[sel], F, axis=0); T = np.tile(tri, (len(sel), 1, 1))
        d[sel] = point_triangle_distance(P, T[:, 0], T[:, 1], T[:, 2]).reshape(len(sel), F).min(axis=1)
    return d


def _ref_residual(xyz: np.ndarray, meshes, max_points: int = 60000, seed: int = 0,
                chunk: int = 20000) -> np.ndarray:
    """Distance from each point to the nearest surface among `meshes` (subsampled, chunked)."""
    xyz = np.asarray(xyz, dtype=float)
    if len(xyz) > max_points:
        xyz = xyz[np.random.default_rng(seed).choice(len(xyz), max_points, replace=False)]
    best = np.full(len(xyz), np.inf)
    for m in meshes:
        for c0 in range(0, len(xyz), chunk):
            best[c0:c0 + chunk] = np.minimum(best[c0:c0 + chunk], _ref_distance(xyz[c0:c0 + chunk], m))
    return best


def _same(xyz, meshes):
    a = distances_to_meshes(xyz, meshes); b = np.stack([_ref_distance(xyz, m) for m in meshes], 1)
    assert np.array_equal(a.min(1), b.min(1)), np.abs(a.min(1) - b.min(1)).max()
    assert np.array_equal(a.argmin(1), b.argmin(1)) and (a >= b - 1e-12).all()


def test_two_parts_near_far_and_between():
    tube = trimesh.creation.annulus(27.0, 30.0, 220.0, sections=48); plate = trimesh.creation.box((300.0, 200.0, 8.0))
    plate.apply_translation((0, 0, -114.5)); ball = trimesh.creation.icosphere(3, 40.0); ball.apply_translation((90, 0, 0))
    r = np.random.default_rng(0)
    on = np.vstack([trimesh.sample.sample_surface(m, 250, seed=1)[0] for m in (tube, plate, ball)])
    _same(np.vstack([on, on + r.normal(0, 0.2, on.shape), r.uniform(-200, 200, (300, 3))]), [tube, plate, ball])
    p = r.uniform(-150, 150, (300, 3))
    assert np.array_equal(distance_to_mesh(p, tube), _ref_distance(p, tube))
    assert np.array_equal(residual_mm(p, [tube, plate]), _ref_residual(p, [tube, plate]))
    assert residual_mm(np.zeros((0, 3)), [tube]).shape == (0,)


@pytest.mark.skipif(not (ROOT / "out" / "bench_phase4").exists(), reason="tier-1 benchmark not on disk")
@pytest.mark.parametrize("cid", ["bcd0f7cb", "4139e16d", "d5d2f807", "c52aa9d4", "91265b5a"])
def test_stored_curved_scenes(cid):
    d = sorted((ROOT / "out" / "bench_phase4" / "T").glob(f"{cid}-*"))[0]; scene = json.loads((d / "scene.json").read_text())
    c = np.load(d / "cloud.npz"); xyz = c["xyz"][np.random.default_rng(0).choice(len(c["xyz"]), 250, replace=False)].astype(float)
    _same(np.vstack([xyz, xyz + 0.3 * np.random.default_rng(1).normal(size=xyz.shape)]), [from_object(o).mesh() for o in scene["objects"]])
