"""`visibility.ray_hits_mesh` rules pairs out by matrix products before the exact formula
(2026-12-22). The answers must be those of the version that tried every pair, kept here."""
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from weldgen.geom import from_object
from weldgen.visibility import _part_mesh, ray_hits_mesh

ROOT = Path(__file__).resolve().parents[1]


def _reference(origins, directions, t_max, mesh, max_pairs: int = 3_000_000,
                  t_min_mm: float = 0.25, entering_only: bool = True) -> np.ndarray:
    """REFERENCE: the version of 2026-09-11/2026-12-22, every pair by the formula. Exact ray-vs-triangle-mesh test (Moller-Trumbore), pure numpy, no rtree (D9).

    True where the ray ENTERS the solid strictly inside (t_min, t_max). Rays are first clipped
    against the mesh's bounding box so only candidates pay for the triangle loop, and the
    loop is chunked so `rays x faces` never exceeds `max_pairs` at once.

    This replaced the K = 9 "sample the interval against `contains`" refinement on
    2026-09-11: nine samples across a >100 mm interval step straight through a 6 mm tube
    wall, and the Phase 8 twin gate caught it (up to 72 % of a closed stiffener's "visible"
    points were behind its own near wall). Against the D34 mesh the answer is exact to the
    chord tolerance the schema already promises - and it is the test a renderer performs.

    `t_min_mm` (default 0.25 mm, the D34 chord budget): a hit closer to the origin than the
    mesh's own tolerance is not an occluder. Seam points sit on the TRUE surface in concave
    corners where the tessellated wall intrudes by up to 0.05 mm; a torch-cone ray lifted
    0.1 mm off such a point met the chord at 0.12 mm and the bore verdicts flipped
    (`test_bore_verdict_is_the_cavity_gate_not_the_cone`, 2026-09-11). No real wall is
    thinner than 2 mm, so nothing physical hides below a quarter millimetre.

    `entering_only=False` counts ANY crossing: for open, double-sided surfaces (the tier-2
    clutter models, `render/clutter.py`), which have no inside, so no entry side, and which
    the renderer draws from both sides.
    """
    o = np.asarray(origins, dtype=float); d = np.asarray(directions, dtype=float)
    t_max = np.asarray(t_max, dtype=float)
    out = np.zeros(len(o), dtype=bool)
    if len(o) == 0:
        return out
    lo3, hi3 = np.asarray(mesh.bounds[0], float) - 1e-6, np.asarray(mesh.bounds[1], float) + 1e-6
    lo = np.full(len(o), float(t_min_mm)); hi = t_max - 1e-9
    for k in range(3):
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo3[k] - o[:, k]) / d[:, k]; t2 = (hi3[k] - o[:, k]) / d[:, k]
        par = np.abs(d[:, k]) < 1e-12
        inside = (o[:, k] >= lo3[k]) & (o[:, k] <= hi3[k])
        lo = np.maximum(lo, np.where(par, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)))
        hi = np.minimum(hi, np.where(par, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)))
    cand = np.flatnonzero(hi > lo)
    if len(cand) == 0:
        return out
    tri = np.asarray(mesh.triangles, dtype=float)
    v0, e1, e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    outward = float(mesh.volume) > 0.0 if entering_only else True   # D21 meshes are winding-consistent
    F = len(tri); chunk = max(1, max_pairs // F)
    for c0 in range(0, len(cand), chunk):
        idx = cand[c0:c0 + chunk]
        oo, dd, tt = o[idx], d[idx], t_max[idx]
        pv = np.cross(dd[:, None, :], e2[None, :, :])                 # (n, F, 3)
        det = np.einsum("nfk,fk->nf", pv, e1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        sv = oo[:, None, :] - v0[None, :, :]
        u = np.einsum("nfk,nfk->nf", sv, pv) * inv
        qv = np.cross(sv, e1[None, :, :])
        v = np.einsum("nfk,nk->nf", qv, dd) * inv
        t = np.einsum("nfk,fk->nf", qv, e2) * inv
        # ENTRY crossings only: a ray meets a front-facing triangle (ray . outward normal < 0)
        # when it enters material. A ray that starts on the true surface can sit up to the
        # chord error INSIDE the tessellated wall and would otherwise 'hit' its own wall on
        # the way out (found 2026-09-12: inner tube walls seen at grazing angles were marked
        # hidden by their own exit crossing). Exits are never occluders.
        # Moller-Trumbore: det = e1 . (d x e2) = -d . (e1 x e2), so det > 0 <=> d . n_face < 0,
        # the ray runs AGAINST the outward normal, i.e. it is entering (checked against the
        # containment-marching reference in test_constructors: a ray ending inside the solid
        # has an entry and no exit, and the inverted sign missed it).
        entering = (det > 0.0 if outward else det < 0.0) if entering_only else True
        hit = ok & entering & (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0) & (t > float(t_min_mm)) & (t < tt[:, None] - 1e-9)
        out[idx] = hit.any(axis=1)
    return out


def _rays(mesh, n, seed):
    """Rays from on, near and around the mesh towards a few camera positions, and grazing ones."""
    r = np.random.default_rng(seed); size = float(np.ptp(mesh.bounds, axis=0).max()); mid = mesh.bounds.mean(0)
    pts, fi = trimesh.sample.sample_surface(mesh, n, seed=seed)
    o = np.vstack([pts + mesh.face_normals[fi] * 0.1, pts - mesh.face_normals[fi] * 0.05, mid + r.uniform(-1, 1, (n, 3)) * size,
                   np.asarray(mesh.vertices)[r.integers(len(mesh.vertices), size=n)]])      # vertices: rays through shared edges
    cams = mid + r.normal(size=(6, 3)) * size * 2.0
    v = cams[r.integers(6, size=len(o))] - o; dist = np.linalg.norm(v, axis=1)
    return o, v / dist[:, None], dist


@pytest.mark.parametrize("name", ["torus", "tube", "box", "inverted", "far"])
@pytest.mark.parametrize("entering", [True, False])
def test_the_answers_are_those_of_the_version_that_tried_every_pair(name, entering):
    m = {"torus": lambda: trimesh.creation.torus(80.0, 20.0, major_sections=40, minor_sections=16),
         "tube": lambda: trimesh.creation.annulus(27.0, 30.0, 220.0, sections=48),
         "box": lambda: trimesh.creation.box((200.0, 120.0, 2.0)),
         "inverted": lambda: trimesh.creation.annulus(27.0, 30.0, 220.0, sections=48),
         "far": lambda: trimesh.creation.annulus(27.0, 30.0, 220.0, sections=48)}[name]()
    if name == "inverted":
        m.invert()
    if name == "far":
        m.apply_translation((900.0, -1400.0, 600.0))
    o, d, t = _rays(m, 400, 3)
    a, b = ray_hits_mesh(o, d, t, m, entering_only=entering), _reference(o, d, t, m, entering_only=entering)
    assert np.array_equal(a, b) and 0 < b.sum() < len(b)


@pytest.mark.skipif(not (ROOT / "out" / "bench_phase4").exists(), reason="tier-1 benchmark not on disk")
@pytest.mark.parametrize("cid", ["bcd0f7cb", "f92b4709", "4139e16d", "d5d2f807", "27eb0726", "c52aa9d4", "91265b5a"])
def test_the_answers_agree_on_stored_curved_scenes(cid):
    d = sorted((ROOT / "out" / "bench_phase4" / "T").glob(f"{cid}-*"))[0]
    scene = json.loads((d / "scene.json").read_text()); z = np.load(d / "seams.npz"); c = np.load(d / "cloud.npz")
    cam = np.asarray(scene["camera"]["T_world_cam"], float)[:3, 3]
    pts = np.concatenate([z[k] for k in z.files if k.startswith("seam_") and k.count("_") == 1])[:300]
    xyz = c["xyz"]; pick = np.random.default_rng(0).choice(len(xyz), 500, replace=False)
    o = np.vstack([pts + 0.05, xyz[pick] + 0.1 * c["normals"][pick]]).astype(float)
    v = cam - o; dist = np.linalg.norm(v, axis=1)
    for ob in scene["objects"]:
        m = _part_mesh(from_object(ob))
        assert np.array_equal(ray_hits_mesh(o, v / dist[:, None], dist, m), _reference(o, v / dist[:, None], dist, m))
