"""Ray-cast visibility (D6) and HPR exteriority — Phase 3.

`trimesh.ray` is not used: its intersector needs `rtree`, and D9 requires the tier-1 core
to install on a clean machine. That is the same constraint that produced the analytic
`Slab.contains`, and the same answer applies — every part is a box, so ray-box intersection
is exact in closed form and vectorises over the whole cloud at once. Phase 6's swept and
revolved primitives are where a real ray engine (open3d's `RaycastingScene`) becomes
necessary, and by then it is a dependency that earns itself.

**What `visible_from_cam` means.** Geometry only: the point is in front of the camera,
inside the image, beyond the sensor's blind zone, facing the camera, and not occluded by
another part. Grazing-incidence dropout is *not* in the mask — a steeply-viewed surface is
visible, the stereo matcher just fails on it. That is a sensor effect and it lives in
`noise.apply`, which returns its own validity mask. Keeping the two apart is what lets
`occluded_fraction` stay a statement about geometry, comparable across sensor profiles.
"""

from __future__ import annotations

import numpy as np

from .camera import in_frustum, project
from .geom import PreparedPrism, PreparedSlab, Prism, Slab, SweptSlab, Tube

#: Ray origins are lifted this far off the surface along the normal before casting, so a
#: point never occludes itself with its own face. Small next to any plate thickness, large
#: next to float32 storage error on a 400 mm plate.
SURFACE_EPS_MM = 1e-3


def ray_hits_slab(origins: np.ndarray, directions: np.ndarray, t_max: np.ndarray,
                  slab: Slab) -> np.ndarray:
    """Does each ray meet `slab` strictly before `t_max`? Exact, vectorised.

    The classic slab method, in the box's own frame: clip the ray against the three pairs
    of parallel planes and keep the interval that survives all three.
    """
    R = slab.T_world_part[:3, :3]
    c = slab.T_world_part[:3, 3]
    half = np.asarray(slab.dims_mm, dtype=float) / 2.0

    o = (np.asarray(origins, dtype=float) - c) @ R          # world -> box local
    d = np.asarray(directions, dtype=float) @ R

    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-half - o) / d
        t2 = (half - o) / d
    # A ray parallel to a slab pair either misses it entirely (origin outside) or is
    # unconstrained by it. inf/-inf express both without branching.
    parallel = np.abs(d) < 1e-12
    outside = parallel & (np.abs(o) > half)
    t1 = np.where(parallel, -np.inf, t1)
    t2 = np.where(parallel, np.inf, t2)

    t_near = np.max(np.minimum(t1, t2), axis=1)
    t_far = np.min(np.maximum(t1, t2), axis=1)
    return (t_near <= t_far) & (t_far > 0.0) & (t_near < np.asarray(t_max)) \
        & ~outside.any(axis=1)


def ray_hits_convex(origins: np.ndarray, directions: np.ndarray, t_max: np.ndarray,
                    part) -> np.ndarray:
    """`ray_hits_slab` for any convex part exposing `halfspaces()` (the Prism).

    Same interval clip, over the part's face half-planes in world frame instead of the
    box's three local axis pairs. Slabs keep their dedicated local-frame path bit-for-bit.
    """
    ns, ds = part.halfspaces()
    o = np.asarray(origins, dtype=float)
    d = np.asarray(directions, dtype=float)

    fo = o @ ns.T + ds[None, :]                    # signed distance to each face plane
    fd = d @ ns.T                                  # rate of change along the ray
    with np.errstate(divide="ignore", invalid="ignore"):
        t_hit = -fo / fd
    parallel = np.abs(fd) < 1e-12
    outside = parallel & (fo > 0.0)
    # entering half-space (fd < 0) bounds t from below; exiting bounds from above
    t_near = np.where(parallel | (fd > 0), -np.inf, t_hit).max(axis=1)
    t_far = np.where(parallel | (fd < 0), np.inf, t_hit).min(axis=1)
    return (t_near <= t_far) & (t_far > 0.0) & (t_near < np.asarray(t_max)) \
        & ~outside.any(axis=1)


def _part_mesh(part):
    """The part's own D34 mesh at its CURRENT pose, rebuilt whenever the pose changes.

    Keyed on `T_world_part` because the pipelines pose parts after construction and cast
    rays both before and after: a cache keyed on the object alone served a stale pose and
    silently marked points visible through a wall that had since moved (found 2026-09-11,
    the first rebuild with the exact cast).
    """
    key = np.asarray(part.T_world_part, dtype=float).tobytes()
    cached = getattr(part, "_ray_mesh", None)
    if cached is None or cached[0] != key:
        cached = (key, part.mesh())
        try:
            object.__setattr__(part, "_ray_mesh", cached)
        except Exception:                                   # frozen dataclass: no cache
            pass
    return cached[1]


def _ray_blocks(cand, oc, d, e1, e2, nrm, e2xv0, e1xv0, slack, entering_only, outward, chunk, size: int = 64):
    """Yields (rays, faces or None = all) for `ray_hits_mesh`. Rays in a row are often neighbours (the
    points of a seam, all towards one camera): a block of `size` of them is tested by its mean ray,
    with the spread of the block as the allowance, and only the faces it can meet are kept. Where
    that keeps most faces (rays in random order) the plain chunks are used. It only leaves out
    faces no ray of the block can meet, so the answers do not depend on it."""
    plain = [(cand[c0:c0 + chunk], None) for c0 in range(0, len(cand), chunk)]
    if len(cand) < size or len(e1) < 200:
        yield from plain
        return
    n1, n2, nn = np.linalg.norm(e1, axis=1), np.linalg.norm(e2, axis=1), np.linalg.norm(nrm, axis=1)
    k2, k1 = np.linalg.norm(e2xv0, axis=1), np.linalg.norm(e1xv0, axis=1)
    blocks = [cand[c0:c0 + size] for c0 in range(0, len(cand), size)]

    def faces(idx):
        dd = d[idx]; m = np.cross(oc[idx], dd); d0, m0 = dd.mean(0), m.mean(0)
        rd = float(np.linalg.norm(dd - d0, axis=1).max()) + 1e-12; rm = float(np.linalg.norm(m - m0, axis=1).max()) + 1e-9
        D = -(nrm @ d0); U = e2 @ m0 - e2xv0 @ d0; V = e1xv0 @ d0 - e1 @ m0
        ru, rv, rD = rm * n2 + rd * k2 + slack, rm * n1 + rd * k1 + slack, rd * nn + slack
        def can(s):
            return (s * U >= -ru) & (s * V >= -rv) & (s * (U + V - D) <= ru + rv + rD)
        return np.flatnonzero(can(1.0 if outward else -1.0) if entering_only else can(1.0) | can(-1.0))

    probe = blocks[::max(1, len(blocks) // 8)][:8]
    if np.mean([len(faces(b)) for b in probe]) > 0.4 * len(e1):
        yield from plain
        return
    for b in blocks:
        sel = faces(b)
        if len(sel):
            yield b, sel


def ray_hits_mesh(origins, directions, t_max, mesh, max_pairs: int = 400_000,
                  t_min_mm: float = 0.25, entering_only: bool = True) -> np.ndarray:
    """Exact ray-vs-triangle-mesh test (Moller-Trumbore), pure numpy, no rtree (D9).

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
    # Pre-test (2026-12-22, the answers unchanged): u, v and det of every (ray, triangle) pair, times
    # det, are matrix products of the ray's (d, o x d) with fixed vectors of the triangle
    # (Pluecker form), so a BLAS call in single precision rules out the pairs that miss, and only
    # the few left pay for the formula below. `slack` bounds the products' rounding error (16 ulp
    # of the largest terms that can be summed), so a pair that hits is never ruled out.
    mid = 0.5 * (lo3 + hi3); v0c = v0 - mid; oc = o - mid
    nrm = np.cross(e1, e2); e2xv0 = np.cross(e2, v0c); e1xv0 = np.cross(e1, v0c)
    big = lambda a: float(np.abs(a).max())                            # noqa: E731
    slack = np.float32(16.0 * np.finfo(np.float32).eps
                       * (3.0 * big(np.linalg.norm(oc[cand], axis=1)) * max(big(e1), big(e2))
                          + big(e2xv0) + big(e1xv0) + big(nrm)) + 1e-9)
    f32 = lambda a: np.asarray(a, np.float32)                         # noqa: E731
    tables = f32(nrm.T), f32(e1.T), f32(e2.T), f32(e2xv0.T), f32(e1xv0.T)
    for idx, sel in _ray_blocks(cand, oc, d, e1, e2, nrm, e2xv0, e1xv0, float(slack), entering_only, outward, chunk):
        oo, dd, tt = o[idx], d[idx], t_max[idx]
        m = f32(np.cross(oc[idx], dd)); df = f32(dd)
        nT, e1T, e2T, e2v, e1v = (tables if sel is None else [a[:, sel] for a in tables])
        D = -(df @ nT)                                                # det
        U = m @ e2T; U -= df @ e2v                                    # u * det
        V = df @ e1v; V -= m @ e1T                                    # v * det
        if entering_only:
            if not outward:
                D, U, V = -D, -U, -V
        else:
            sg = np.where(D < 0.0, np.float32(-1.0), np.float32(1.0))
            D *= sg; U *= sg; V *= sg
        near = (U >= -slack) & (V >= -slack)
        U += V; U -= D
        near &= U <= slack                                            # with the two above: D > -3 slack
        r, f = np.nonzero(near)
        if len(r) == 0:
            continue
        if sel is not None:
            f = sel[f]
        dr, e1f, e2f = dd[r], e1[f], e2[f]
        pv = np.cross(dr, e2f)
        det = np.einsum("nk,nk->n", pv, e1f)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        sv = oo[r] - v0[f]
        u = np.einsum("nk,nk->n", sv, pv) * inv
        qv = np.cross(sv, e1f)
        v = np.einsum("nk,nk->n", qv, dr) * inv
        t = np.einsum("nk,nk->n", qv, e2f) * inv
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
        hit = ok & entering & (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0) & (t > float(t_min_mm)) & (t < tt[r] - 1e-9)
        out[idx[r[hit]]] = True
    return out


def ray_hits_tube(origins, directions, t_max, tube: Tube) -> np.ndarray:
    """Ray-vs-tube: analytic outer-cylinder interval as a candidate filter, then the exact
    ray-triangle cast against the tube's D34 mesh (`ray_hits_mesh`).

    Until 2026-09-11 the candidate interval was refined by sampling K = 9 points against
    `contains`; that misses a wall thinner than 1/9 of the interval, which for a ray
    through the bore is every wall. The Phase 8 twin gate found it.
    """
    T = tube.T_world_part
    o = (np.asarray(origins, dtype=float) - T[:3, 3]) @ T[:3, :3]
    d = np.asarray(directions, dtype=float) @ T[:3, :3]
    t_max = np.asarray(t_max, dtype=float)

    a = d[:, 0] ** 2 + d[:, 1] ** 2
    b = 2.0 * (o[:, 0] * d[:, 0] + o[:, 1] * d[:, 1])
    c0 = o[:, 0] ** 2 + o[:, 1] ** 2 - tube.r_outer_mm ** 2
    lo = np.full(len(o), np.inf)
    hi = np.full(len(o), -np.inf)
    par = a < 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        disc = b * b - 4.0 * a * c0
        root = np.sqrt(np.clip(disc, 0.0, None))
        lo = np.where(~par & (disc > 0.0), (-b - root) / (2.0 * a), lo)
        hi = np.where(~par & (disc > 0.0), (-b + root) / (2.0 * a), hi)
    inside_par = par & (c0 < 0.0)
    lo = np.where(inside_par, -np.inf, lo)
    hi = np.where(inside_par, np.inf, hi)
    # axial slab: base can only cut upward from the lowest base height
    zmin = tube._base_span(tube.r_inner_mm)[0]
    zmin = min(zmin, tube._base_span(tube.r_outer_mm)[0])
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (zmin - o[:, 2]) / d[:, 2]
        t2 = (tube.length_mm - o[:, 2]) / d[:, 2]
    zpar = np.abs(d[:, 2]) < 1e-12
    zlo = np.where(zpar, np.where((o[:, 2] >= zmin) & (o[:, 2] <= tube.length_mm),
                                  -np.inf, np.inf), np.minimum(t1, t2))
    zhi = np.where(zpar, np.where((o[:, 2] >= zmin) & (o[:, 2] <= tube.length_mm),
                                  np.inf, -np.inf), np.maximum(t1, t2))
    lo = np.maximum(np.maximum(lo, zlo), 1e-9)
    hi = np.minimum(np.minimum(hi, zhi), t_max - 1e-9)
    cand = np.flatnonzero(hi > lo)
    out = np.zeros(len(o), dtype=bool)
    if len(cand) == 0:
        return out
    # exact against the tube's own D34 mesh (2026-09-11; see `ray_hits_mesh`)
    out[cand] = ray_hits_mesh(np.asarray(origins, dtype=float)[cand],
                              np.asarray(directions, dtype=float)[cand], t_max[cand], _part_mesh(tube))
    return out


def ray_hits_swept(origins, directions, t_max, part: SweptSlab) -> np.ndarray:
    """Ray-vs-SweptSlab: exact ray-triangle cast against the band's D34 mesh.

    A swept band has no closed-form ray intersection for spline spines. Until 2026-09-11
    the AABB interval was sampled at K = 9 points against `contains`; a closed 6 mm
    stiffener wall in a >100 mm interval fell between samples, and up to 72 % of a
    rounded-rect scene's "visible" points were behind its own near wall. `ray_hits_mesh`
    is exact to the mesh's chord tolerance and, on the profile that motivated it, faster.
    """
    return ray_hits_mesh(origins, directions, t_max, _part_mesh(part))


def _ray_aabb_refine(origins, directions, t_max, part, lo3, hi3,
                     K: int = 9) -> np.ndarray:
    """Shared AABB-interval clip + exact-containment refinement (boolean-only)."""
    T = part.T_world_part
    o = (np.asarray(origins, dtype=float) - T[:3, 3]) @ T[:3, :3]
    d = np.asarray(directions, dtype=float) @ T[:3, :3]
    lo = np.full(len(o), 1e-9)
    hi = np.asarray(t_max, dtype=float) - 1e-9
    for k in range(3):
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo3[k] - o[:, k]) / d[:, k]
            t2 = (hi3[k] - o[:, k]) / d[:, k]
        par = np.abs(d[:, k]) < 1e-12
        inside = (o[:, k] >= lo3[k]) & (o[:, k] <= hi3[k])
        a = np.where(par, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
        b = np.where(par, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
        lo = np.maximum(lo, a)
        hi = np.minimum(hi, b)
    cand = hi > lo
    out = np.zeros(len(o), dtype=bool)
    if not cand.any():
        return out
    fr = (np.arange(K) + 0.5) / K
    ts = lo[cand, None] + fr[None, :] * (hi[cand] - lo[cand])[:, None]
    pts = (np.asarray(origins, dtype=float)[cand, None, :]
           + ts[:, :, None] * np.asarray(directions, dtype=float)[cand, None, :])
    out[cand] = part.contains(pts.reshape(-1, 3)).reshape(-1, K).any(axis=1)
    return out


def ray_hits_part(origins, directions, t_max, part) -> np.ndarray:
    """Dispatch: exact local-frame clip for slabs, half-space clip for prisms,
    analytic-interval-plus-exact-containment for tubes, AABB-plus-containment for
    swept bands and prepared (grooved) plates. An occluder that carries its own world-frame
    `occluder_mesh` (tier-2 clutter, `render/clutter.py`) is cast against it, any crossing."""
    occluder = getattr(part, "occluder_mesh", None)
    if occluder is not None:
        return ray_hits_mesh(origins, directions, t_max, occluder, entering_only=False)
    if isinstance(part, Slab):
        return ray_hits_slab(origins, directions, t_max, part)
    if isinstance(part, Tube):
        return ray_hits_tube(origins, directions, t_max, part)
    if isinstance(part, SweptSlab):
        return ray_hits_swept(origins, directions, t_max, part)
    if isinstance(part, PreparedPrism):
        lo3, hi3 = part.local_bounds()
        return _ray_aabb_refine(origins, directions, t_max, part, lo3, hi3)
    if isinstance(part, PreparedSlab):
        lo3 = np.array([-part.length_mm / 2.0, -part.width_mm, -part.t_mm])
        hi3 = np.array([part.length_mm / 2.0, 0.0, 0.0])
        return _ray_aabb_refine(origins, directions, t_max, part, lo3, hi3)
    return ray_hits_convex(origins, directions, t_max, part)


def occluded(points: np.ndarray, cam_pos: np.ndarray, slabs, normals=None) -> np.ndarray:
    """True where the straight line from a point to the camera passes through a part."""
    p = np.asarray(points, dtype=float)
    if normals is not None:
        p = p + np.asarray(normals, dtype=float) * SURFACE_EPS_MM
    v = np.asarray(cam_pos, dtype=float)[None, :] - p
    dist = np.linalg.norm(v, axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        d = v / dist[:, None]

    hit = np.zeros(len(p), dtype=bool)
    for s in slabs:
        hit |= ray_hits_part(p, d, dist, s)
    return hit


def visible_mask(points: np.ndarray, normals: np.ndarray, slabs,
                 T_world_cam: np.ndarray, K, width: int, height: int,
                 min_z_mm: float, face_test: bool = True) -> np.ndarray:
    """The full D6 test: framed, in range, front-facing and unoccluded.

    `face_test` is what separates a surface point from a seam point. A surface point
    genuinely cannot be seen from behind its own face. A seam point lies on the crease
    between two faces, on the boundary of both solids, and is visible from a far wider
    span than the 90 deg either side of its bisector - so for seams the ray-cast is the
    whole test and `normals` serves only to lift the origin off the surface.
    """
    p = np.asarray(points, dtype=float)
    cam_pos = np.asarray(T_world_cam, dtype=float)[:3, 3]

    uv, z_cam = project(p, T_world_cam, np.asarray(K, dtype=float))
    ok = in_frustum(uv, z_cam, width, height, min_z_mm)

    if face_test and normals is not None:
        # Facing away from the camera: no ray-cast needed and none would be correct, since
        # the surface's own solid is on the wrong side of it.
        to_cam = cam_pos[None, :] - p
        ok &= np.einsum("ij,ij->i", to_cam, np.asarray(normals, dtype=float)) > 0.0

    if ok.any():
        idx = np.flatnonzero(ok)
        n_sub = None if normals is None else np.asarray(normals, dtype=float)[idx]
        ok[idx] &= ~occluded(p[idx], cam_pos, slabs, n_sub)
    return ok


def seam_masks(seam_pts: np.ndarray, approach: np.ndarray, slabs,
               T_world_cam: np.ndarray, K, width: int, height: int,
               min_z_mm: float) -> dict[str, np.ndarray]:
    """Per-sample visibility along a seam, **decomposed**.

    Two different physics, kept apart because a consumer may want to filter on one and not
    the other:

      * `in_frame`   - inside the image and beyond the sensor's blind zone. A 400 mm seam
                       at 350 mm standoff does not fit the frame, and its near end can sit
                       inside the blind zone while its far end does not. Both cut the seam
                       *partway*, which is the only graded source of lost visibility that
                       two convex slabs and a straight seam can produce.
      * `unoccluded` - not hidden by another part. All-or-nothing for a straight seam under
                       a convex occluder, since the occluder spans the run the two parts
                       share to begin with.

    `visible` is their conjunction and is what gets stored: it is what the sensor returns.
    """
    p = np.asarray(seam_pts, dtype=float)
    n = np.asarray(approach, dtype=float)
    cam_pos = np.asarray(T_world_cam, dtype=float)[:3, 3]

    uv, z_cam = project(p, T_world_cam, np.asarray(K, dtype=float))
    in_frame = in_frustum(uv, z_cam, width, height, min_z_mm)
    # Cast along the whole seam, not only where it is framed: `occluded_fraction` has to
    # mean "hidden by another part" independently of how the camera happens to be framed,
    # or the two numbers are not separable after the fact.
    unoccluded = ~occluded(p, cam_pos, slabs, n)
    return {"in_frame": in_frame, "unoccluded": unoccluded,
            "visible": in_frame & unoccluded}


def seam_visibility(seam_pts: np.ndarray, approach: np.ndarray, slabs,
                    T_world_cam: np.ndarray, K, width: int, height: int,
                    min_z_mm: float) -> np.ndarray:
    """Per-sample visibility along one seam.

    The seam lies in the crease between two parts, so it has no single outward normal, and
    `approach_dir` must not be pressed into service as one. It is used only to lift the
    origin off the two faces that form the seam; whether the seam is *seen* is decided by
    the ray-cast alone. Testing the camera against the bisector as if it were a normal
    rejects a fillet the moment the camera crosses 90 deg from the torch direction, which
    on a T-joint is most of the hemisphere it is plainly visible from - every seam in the
    first scenes came back `occluded_fraction: 1.0`.
    """
    return visible_mask(seam_pts, np.asarray(approach, dtype=float), slabs,
                        T_world_cam, K, width, height, min_z_mm, face_test=False)


def hpr_exterior(points: np.ndarray, n_views: int = 30, radius_factor: float = 100.0
                 ) -> np.ndarray:
    """Hidden Point Removal exteriority (Katz, Tal & Basri 2007) — the CAD-free test.

    A point is **exterior** if some viewpoint on a surrounding sphere can see it. HPR gets
    that without building a surface: invert the cloud through a sphere centred on the
    viewpoint, so a point at distance `d` maps to radius `2R - d` and near points land
    outside far ones, then take the convex hull. What survives on the hull is visible.

    This is not how the ground truth decides exteriority - Phases 1-2 know the placement
    transforms and answer it analytically. It exists because the Phase 4 baselines do not:
    at runtime there is no CAD registration, so a point-cloud-only method needs this to
    reject the buried mid-lap interface that radius-PCA otherwise fires on.
    """
    from scipy.spatial import ConvexHull

    p = np.asarray(points, dtype=float)
    if len(p) < 4:
        return np.ones(len(p), dtype=bool)

    centre = p.mean(axis=0)
    scale = float(np.max(np.linalg.norm(p - centre, axis=1)))
    exterior = np.zeros(len(p), dtype=bool)

    for eye in _fibonacci_sphere(n_views) * (scale * 3.0) + centre:
        v = p - eye
        d = np.linalg.norm(v, axis=1)
        d = np.where(d < 1e-12, 1e-12, d)
        R = d.max() * radius_factor
        flipped = v * ((2.0 * (R - d) / d) + 1.0)[:, None]
        try:
            hull = ConvexHull(np.vstack([flipped, np.zeros((1, 3))]))
        except Exception:                              # degenerate view, skip it
            continue
        exterior[hull.vertices[hull.vertices < len(p)]] = True
    return exterior


def exterior_scan(points: np.ndarray, normals: np.ndarray, slabs,
                  grazing_deg: float = 70.0, n_dirs: int = 16, seed: int = 0
                  ) -> np.ndarray:
    """Per-point exteriority of a **perfect multi-view scan** — the Task 1 input condition.

    Task 1 says *"varsayalım ki sen bunu mükemmel taradın"* — and a perfect scan of a
    physical assembly returns the exterior, never the buried face-to-face interface inside
    a lap joint, because no sensor can reach it. The full-geometry cloud contains those
    faces only because it was built from CAD, so the honest method input is this flag
    (plan §Phase 4: "HPR: part of the condition, not part of any method").

    **Analytic, not HPR — and that is a measured decision, not a preference.** HPR cannot
    draw this line with one parameter on plate assemblies: at `radius_factor = 100` its
    conservative hull deletes 55% of the concave fillet-root corridor; at 1 000 the
    corridor survives but 38% of the lap interface is sighted through its ~1 mm slit; at
    10 000 the occlusion test keeps everything; and gating the 1 000 setting by incidence
    still leaked 93%, because the hull's per-view "visibility" is itself dishonest at that
    radius. The quantity the definition actually names is REACHABILITY UNDER A SENSOR'S
    GRAZING LIMIT, and at generation time that is exact: a point is exterior iff some ray
    within `grazing_deg` of its outward normal escapes every slab (`ray_hits_slab`).
    `hpr_exterior` stays above for the runtime, no-CAD context it was written for.

    The cone does the physically right thing in a groove: a wall point at depth `d` in a
    gap of width `g` escapes only if `atan(g/d)` clears the grazing limit, so shallow wall
    points are scannable and deep ones are not — with no parameter beyond the sensor's own
    grazing angle (the noise model's `grazing_dropout_deg` is the same quantity).

    Directions are a deterministic cone fan (`seed` fixes the azimuth phase); `n_dirs`
    rays at the cone's half-angle plus the normal itself. Exact per ray; the only
    approximation is the fan's angular resolution.
    """
    p = np.asarray(points, dtype=float)
    n = np.asarray(normals, dtype=float)
    if len(p) == 0:
        return np.zeros(0, dtype=bool)

    # a fan of unit directions: the outward normal, plus n_dirs rays tilted to the cone
    # half-angle around it. Escape anywhere in the cone implies scannability there.
    rng = np.random.default_rng(seed)
    phase = rng.uniform(0.0, 2.0 * np.pi)
    tilts = np.deg2rad([grazing_deg * 0.55, grazing_deg * 0.95])
    az = np.linspace(0.0, 2.0 * np.pi, max(4, n_dirs // 2), endpoint=False) + phase

    # per-point orthonormal frame around the normal
    up = np.where(np.abs(n[:, 2:3]) < 0.9, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]])
    u = np.cross(n, up)
    u /= np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-12)
    v = np.cross(n, u)

    origins = p + n * SURFACE_EPS_MM
    far = np.full(len(p), 1e9)
    exterior = ~_blocked(origins, n, far, slabs)
    for tilt in tilts:
        ct, st = np.cos(tilt), np.sin(tilt)
        for a in az:
            d = ct * n + st * (np.cos(a) * u + np.sin(a) * v)
            todo = ~exterior
            if not todo.any():
                return exterior
            exterior[todo] |= ~_blocked(origins[todo], d[todo], far[todo], slabs)
    return exterior


def _blocked(origins, dirs, t_max, slabs) -> np.ndarray:
    hit = np.zeros(len(origins), dtype=bool)
    for s in slabs:
        hit |= ray_hits_part(origins, dirs, t_max, s)
    return hit


def exterior_scan_subsampled(points, normals, slabs, voxel_mm: float = 2.0, **kw
                             ) -> np.ndarray:
    """`exterior_scan` on a voxel subsample, propagated by nearest neighbour.

    The exact form is cheap enough that this mostly buys the writer a constant factor; it
    picks one REAL point per voxel (so its normal is real too) and every full point
    inherits from its nearest subsample neighbour, which lies on the same face at 2 mm
    against plate thicknesses of 1,5 mm and up.
    """
    from scipy.spatial import cKDTree

    p = np.asarray(points, dtype=float)
    if len(p) < 4:
        return np.ones(len(p), dtype=bool)
    keys = np.floor(p / float(voxel_mm)).astype(np.int64)
    keys -= keys.min(axis=0)
    dims = keys.max(axis=0) + 1
    flat = (keys[:, 0] * int(dims[1]) + keys[:, 1]) * int(dims[2]) + keys[:, 2]
    _, first = np.unique(flat, return_index=True)
    ext = exterior_scan(p[first], np.asarray(normals)[first], slabs, **kw)
    _, idx = cKDTree(p[first]).query(p, k=1, workers=-1)
    return ext[idx]


def _fibonacci_sphere(n: int) -> np.ndarray:
    """`n` roughly equidistant directions — deterministic, no RNG draw.

    Deliberately not sampled: exteriority is a property of the geometry, so it must not
    move with a seed or consume a substream draw.
    """
    i = np.arange(n, dtype=float) + 0.5
    phi = np.arccos(1.0 - 2.0 * i / n)
    theta = np.pi * (1.0 + 5.0 ** 0.5) * i
    return np.column_stack([np.cos(theta) * np.sin(phi),
                            np.sin(theta) * np.sin(phi),
                            np.cos(phi)])
