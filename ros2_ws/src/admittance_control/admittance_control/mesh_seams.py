"""Seams from the PLACED MESHES of parts that have no registry entry (2026-12-16).

Mode A (`seam_from_registration`, `curved_seams`) computes a seam in closed form from the
parts' registered primitives. A scanned, hand-cut part has no primitive, and until now such
an assembly got no seam at all (`RegistryError`, then the point estimate of mode B). This
module computes the same seam from the meshes themselves:

    the seam of a member B standing on a base A is where B's WALL, continued straight,
    meets A's surface.

That is the generator's nominal seam (D19): it does not move when the member's end stops
short of the base (a gap) or runs into it (the registration's error), because it is taken
from the wall a few millimetres ABOVE the end, not from the end.

How, for every ordered pair (A, B):

  1. sample B's surface; keep the WALL band: points 1.5 to 7 mm from A's surface whose
     normal is not along A's (so not B's end face). With a gap the band starts at the gap;
  2. drop each band point onto the seam by alternating two projections until they agree:
     onto the tangent plane of the nearest band point (B's wall, continued) and onto A's
     surface (the nearest point of A);
  3. group the points into curves, order each along its length, resample it at
     `density_per_mm` and drop the resampled points onto the two surfaces again;
  4. keep a curve only if B really stands on that side of A (its wall reaches more than
     the pose tolerance above A there: a pipe poking 3 mm through a sheet makes no seam on
     the underside) and A's surface continues on both sides of B's wall (which is what
     makes A the base and B the member, and drops the same curve found the other way round);
  5. the fit-up at every point is how far B's end is from A's face there, signed (below the
     face is negative), measured along A's normal so a thin base does not hide it;
  6. weldable or not by THE GENERATOR'S OWN RULE (`weldgen.verify_curved.seam_verdict`): the
     torch cone must clear every part, cast here against the meshes; a seam on a wall that
     faces its own part (a bore, the inside of a box profile) is a `bore` seam and needs the
     cavity to be at least `bore_min_diameter_mm` wide.

The records are in `compute_seams`' format (per-point normals and approach axes, fit-up
along the seam), so the tack rule, the reach report and the marking read them unchanged.

Covered: a member standing on a surface (pipe, box profile, arc or plate on a plate; a
branch on a pipe). NOT covered: joints whose seam is not a wall meeting a face - butt, edge,
lap and corner joints of plates. Those need their own construction.

What the result is: exact for the MESH. For a scan that is the scanned outer surface; a wall
thickness added in the scanning software makes the bore seam the software's, not a
measurement (the bore seam is a rejected seam in every case here, so only its position is
affected).
"""
from __future__ import annotations

from typing import Any, Optional, Sequence

import numpy as np

BAND_LO_MM, BAND_HI_MM = 1.5, 7.0     # the wall band above the member's end
WALL_MAX_COS = 0.94                   # a wall's normal is at least 20 deg off the base's
SAMPLE_STEP_MM = 1.0                  # surface sample spacing
SMOOTH_MM = 3.0                       # normals are averaged over this radius on one face
ITERATIONS = 14                       # alternating projections (an acute joint converges slowly)
#: a seam point lies this close to B's continued wall. Not tighter: on a scan the band points'
#: tangent planes disagree by the surface's roughness (0.1 to 0.5 mm), and at 0.15 three of four
#: S42 captures lost parts of the loop. What this has to catch is a wall whose continuation
#: misses A altogether (past its edge), which is millimetres
ON_BOTH_MM = 0.75
CLUSTER_MM = 2.5                      # seam points closer than this belong to one curve
MIN_POINTS = 12
JOIN_MM = 6.0                         # pieces of one seam this close, facing the same way, are one seam
SHEET_LINK_MM = 3.0                   # band points of ONE wall surface: this close, not facing opposite ways
LOCAL_FLOOR_MM = 8.0                  # the wall's end is looked for this far round each wall point (> BAND_HI_MM)
#: a loop may miss this much of its length (as one gap) and still be a loop: a scan's wall can be
#: too rough there to give seam points. Larger gaps are a C-shaped seam (open)
LOOP_GAP_MM, LOOP_GAP_FRACTION = 7.5, 0.05
CONTINUE_MM = 3.0                     # the base's surface continues this far on both sides of the wall
RAY_START_MM = 0.5                    # the torch cone starts this far off the seam (a mesh is not exact)
CORNER_COS = -0.2                     # a profile's corner turns at most this much between two pieces (100 deg)
#: the walk UP the wall may leave its surface by this much: it goes straight, and a leaning pipe's
#: wall curves away from it (E60 at 30 deg: read as ending 11.6 mm up, 12 needed, 2026-12-29)
WALL_BOW_MM = 1.0
NEAR_MISS = 2.0                       # as curved_seams.NEAR_MISS


def _o3d():
    import open3d as o3d
    return o3d


class PlacedMesh:
    """One part's mesh at its pose (static frame, mm), with the queries the seams need."""

    def __init__(self, pid: str, name: str, verts_mm: np.ndarray, faces, gauge_mm: Optional[float] = None):
        o3d = _o3d()
        self.id, self.name = pid, name
        self.v = np.asarray(verts_mm, float)
        tri = []
        for f in faces:
            tri += [(f[0], f[i], f[i + 1]) for i in range(1, len(f) - 1)]
        self.tri = np.asarray(tri, np.int64)
        a, b, c = self.v[self.tri[:, 0]], self.v[self.tri[:, 1]], self.v[self.tri[:, 2]]
        n = np.cross(b - a, c - a)
        self.area = 0.5 * np.linalg.norm(n, axis=1)
        self.fn = n / np.clip(np.linalg.norm(n, axis=1, keepdims=True), 1e-12, None)
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.core.Tensor(self.v.astype(np.float32)), o3d.core.Tensor(self.tri.astype(np.uint32)))
        self._gauge = gauge_mm
        self._samples = None

    # ---- samples of the surface, with normals smoothed over their own face
    def samples(self) -> tuple[np.ndarray, np.ndarray]:
        if self._samples is None:
            from scipy.spatial import cKDTree
            rng = np.random.default_rng(0)
            n = int(np.clip(self.area.sum() / SAMPLE_STEP_MM ** 2, 4000, 60000))
            k = rng.choice(len(self.tri), n, p=self.area / self.area.sum())
            r1, r2 = np.sqrt(rng.random(n)), rng.random(n)
            a, b, c = self.v[self.tri[k, 0]], self.v[self.tri[k, 1]], self.v[self.tri[k, 2]]
            p = (1 - r1)[:, None] * a + (r1 * (1 - r2))[:, None] * b + (r1 * r2)[:, None] * c
            nr = self.fn[k]
            tree = cKDTree(p)
            out = np.empty_like(nr)
            for i, js in enumerate(tree.query_ball_point(p, SMOOTH_MM)):
                nj = nr[js]
                s = nj[(nj @ nr[i]) >= 0.88].sum(axis=0)
                ln = np.linalg.norm(s)
                out[i] = s / ln if ln > 1e-9 else nr[i]
            self._samples = (p, out, tree)
        return self._samples[0], self._samples[1]

    def tree(self):
        self.samples()
        return self._samples[2]

    def closest(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(nearest surface point, the face normal there, signed distance: negative inside)."""
        o3d = _o3d()
        t = o3d.core.Tensor(np.asarray(q, np.float32))
        cp = self.scene.compute_closest_points(t)
        sd = self.scene.compute_signed_distance(t).numpy().astype(float)
        return cp["points"].numpy().astype(float), self.fn[cp["primitive_ids"].numpy()], sd

    def normal_at(self, x: np.ndarray) -> np.ndarray:
        """The surface normal at points ON the surface: the smoothed normal of the nearest sample
        on the same face."""
        p, nr = self.samples()
        _, fn, _ = self.closest(x)
        _, idx = self.tree().query(x, k=8)
        cand = nr[idx]                                            # (n, 8, 3)
        ok = np.einsum("nkj,nj->nk", cand, fn) >= 0.88
        s = (cand * ok[:, :, None]).sum(axis=1)
        ln = np.linalg.norm(s, axis=1, keepdims=True)
        return np.where(ln > 1e-9, s / np.clip(ln, 1e-9, None), fn)

    @property
    def gauge_mm(self) -> float:
        """The wall of the mesh (the median distance through the material)."""
        if self._gauge is None:
            o3d = _o3d()
            rng = np.random.default_rng(0)
            k = rng.choice(len(self.tri), min(600, len(self.tri)), p=self.area / self.area.sum())
            c = self.v[self.tri[k]].mean(axis=1)
            rays = np.hstack([c - 1e-3 * self.fn[k], -self.fn[k]]).astype(np.float32)
            t = self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            t = t[np.isfinite(t)]
            self._gauge = float(np.median(t)) if len(t) else float(np.ptp(self.v, axis=0).min())
        return self._gauge


def placed_meshes(objects: Sequence[tuple[str, np.ndarray]], models_dir, pose_units: str = "m") -> list[PlacedMesh]:
    """The saved objects (model file name, 4x4 pose) as placed meshes, ids A, B, ... as mode A's."""
    from pathlib import Path

    from .icp import load_ply_mesh
    out = []
    for i, (name, pose) in enumerate(objects):
        v, f = load_ply_mesh(Path(models_dir) / name)
        v = np.asarray(v, float)
        if np.abs(v).max() <= 5:                                  # a model in metres
            v = v * 1000.0
        T = np.asarray(pose, float).copy()
        if pose_units == "m":
            T[:3, 3] *= 1000.0
        out.append(PlacedMesh(chr(ord("A") + i), name, v @ T[:3, :3].T + T[:3, 3], f))
    return out


def default_access(pose_tol_mm: float = 10.0, min_seam_length_mm: float = 10.0,
                   bore_min_diameter_mm: float = 200.0) -> dict[str, Any]:
    tol = float(np.clip(pose_tol_mm, 0.5, 30.0))
    return {"pose_tol_mm": tol, "contact_tol_mm": tol, "min_seam_length_mm": float(min_seam_length_mm),
            "bore_min_diameter_mm": float(bore_min_diameter_mm)}


# ---------------------------------------------------------------- the seam points --------
def _drop(x: np.ndarray, A: PlacedMesh, bp: np.ndarray, bn: np.ndarray, btree, iters: int = ITERATIONS):
    """Points dropped onto the seam: alternately onto B's wall continued (the tangent plane of
    the nearest band point) and onto A's surface. Returns (x, index of the band point, how far
    x is off B's continued wall). Give it the band points of ONE wall surface (`_sheets`).

    (Tried 2026-12-17 and dropped: a blend of the nearest band points' planes, a moving-least-
    squares surface. It smoothed the scans' walls but moved the 3D prints' seams off the closed
    form by up to 0.9 mm: the single nearest plane is the better model of a wall continued.)"""
    for _ in range(iters):
        _, k = btree.query(x)
        x = x - np.einsum("ij,ij->i", x - bp[k], bn[k])[:, None] * bn[k]
        x = A.closest(x)[0]
    _, k = btree.query(x)
    return x, k, np.abs(np.einsum("ij,ij->i", x - bp[k], bn[k]))


def _sheets(p: np.ndarray, n: np.ndarray) -> np.ndarray:
    """A label per band point: the wall SURFACE it lies on. Neighbours within SHEET_LINK_MM that
    face the same way; the two faces of a wall (a pipe's outside and its bore, a sheet's two
    sides) face opposite ways and fall apart.

    Why it matters: where the wall leans over the base (a mitred or tilted pipe, its acute
    side), the corner of the OUTSIDE lies nearer to the bore's lowest band points than to its
    own. Dropped with every band point allowed, those seam points followed the bore's surface
    to the bore's corner 2.5 mm away: the outside seam lost its acute side and came out open
    (E101 tilted 36 deg on B2, 2026-12-17)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import cKDTree
    pairs = cKDTree(p).query_pairs(SHEET_LINK_MM, output_type="ndarray")
    if len(pairs):
        pairs = pairs[np.einsum("ij,ij->i", n[pairs[:, 0]], n[pairs[:, 1]]) > 0.0]     # a tight corner turns fast; the other face is opposite
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(p), len(p)))
    return connected_components(g, directed=False)[1]


def _drop_per_sheet(x0: np.ndarray, A: PlacedMesh, bp: np.ndarray, bn: np.ndarray, lab: np.ndarray,
                    iters: int = ITERATIONS):
    """`_drop` for every start point with the band points of its own wall surface only
    (start point i belongs to band point i; `lab` from `_sheets`)."""
    from scipy.spatial import cKDTree
    x, k, off = x0.copy(), np.arange(len(bp)), np.full(len(bp), np.inf)
    for c in np.unique(lab):
        m = np.flatnonzero(lab == c)
        if len(m) < 3:
            continue
        xc, kc, oc = _drop(x0[m], A, bp[m], bn[m], cKDTree(bp[m]), iters)
        x[m], k[m], off[m] = xc, m[kc], oc
    return x, k, off


def _clusters(x: np.ndarray, nb: np.ndarray, na: np.ndarray) -> list[np.ndarray]:
    """Seam points grouped into curves: neighbours within CLUSTER_MM that face the same way."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import cKDTree
    if len(x) == 0:
        return []
    pairs = cKDTree(x).query_pairs(CLUSTER_MM, output_type="ndarray")
    if len(pairs):
        same = (np.einsum("ij,ij->i", nb[pairs[:, 0]], nb[pairs[:, 1]]) > 0.5) \
            & (np.einsum("ij,ij->i", na[pairs[:, 0]], na[pairs[:, 1]]) > 0.5)
        pairs = pairs[same]
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(x), len(x)))
    _, lab = connected_components(g, directed=False)
    # one seam with a thin spot is still one seam: pieces of at least MIN_POINTS whose points
    # come within JOIN_MM of each other AND face the same way closely are joined (a scanned arc
    # band's inner seam, 2026-12-16: 76 + 28 mm with 3 mm between them where the scan's wall
    # is rough). The two sides of a wall face opposite ways and stay apart.
    big = np.bincount(lab) >= MIN_POINTS
    far = cKDTree(x).query_pairs(JOIN_MM, output_type="ndarray")
    if len(far):
        a, b = far[:, 0], far[:, 1]
        join = (lab[a] != lab[b]) & big[lab[a]] & big[lab[b]] \
            & (np.einsum("ij,ij->i", nb[a], nb[b]) > 0.8) & (np.einsum("ij,ij->i", na[a], na[b]) > 0.8)
        if join.any():
            pairs = np.vstack([pairs, far[join]])
            g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(x), len(x)))
            _, lab = connected_components(g, directed=False)
    return [np.flatnonzero(lab == c) for c in np.unique(lab) if (lab == c).sum() >= MIN_POINTS]


def _join_corners(comps: list[np.ndarray], x: np.ndarray, nb: np.ndarray, na: np.ndarray, sheet: np.ndarray,
                  gauge_mm: float) -> list[np.ndarray]:
    """Pieces of ONE loop round a hollow profile, broken at corners too sharp for `_clusters`,
    joined. RF60's scan turns 50 to 73 deg from one seam point to the next at its corners, about
    the 60 deg `_clusters` allows: its outside seam came out in 2 or 3 pieces in three of its four
    captures (2026-12-29), where RF50, RM50 and RR80 came out closed.

    Joined only when the pieces lie on one wall surface (`_sheets`), all facing away from the loop's
    middle or all towards it, meet within JOIN_MM turning
    at most a square corner, together go ALL the way round (`_loop_order`), and the loop is much wider
    than the wall is thick: the side and the end face of a solid stiffener stay two seams, as in
    the closed-form method."""
    from scipy.spatial import cKDTree
    if len(comps) < 2:
        return comps
    trees = [cKDTree(x[c]) for c in comps]
    own = [int(np.bincount(sheet[c]).argmax()) for c in comps]
    group = list(range(len(comps)))
    for a in range(len(comps)):
        for b in range(a + 1, len(comps)):
            if own[a] != own[b]:
                continue
            near = [(i, j) for i, js in enumerate(trees[a].query_ball_tree(trees[b], JOIN_MM)) for j in js]
            if not near:
                continue
            i, j = np.asarray(near).T
            i, j = comps[a][i], comps[b][j]
            if np.any((np.einsum("ij,ij->i", nb[i], nb[j]) > CORNER_COS) & (np.einsum("ij,ij->i", na[i], na[j]) > 0.5)):
                ga, gb = group[a], group[b]
                group = [ga if g == gb else g for g in group]
    out = []
    for g in dict.fromkeys(group):
        every = [c for c, h in zip(comps, group) if h == g]
        mid = x[np.concatenate(every)].mean(axis=0)
        # the outside and the bore can hang together over a burr at the cut end: apart again by the
        # way they face, away from the loop's middle or towards it (RR80, 2026-12-29: 418 mm, both in one)
        outward = [float(np.median(np.einsum("ij,ij->i", nb[c], x[c] - mid))) > 0.0 for c in every]
        for way in (True, False):
            mine = [c for c, o in zip(every, outward) if o == way]
            if not mine:
                continue
            both = np.concatenate(mine)
            if len(mine) > 1 and _loop_order(x[both]) is not None:
                p = x[both] - x[both].mean(axis=0)
                U = np.linalg.svd(p, full_matrices=False)[2]
                if float(min(np.ptp(p @ U[0]), np.ptp(p @ U[1]))) > 3.0 * gauge_mm:
                    out.append(both)
                    continue
            out += mine
    return out


def _loop_order(pts: np.ndarray) -> Optional[tuple[np.ndarray, float]]:
    """(arclength of every point, length) for points that go ROUND: in their best-fit plane,
    about their centroid, with no gap longer than LOOP_GAP_MM or LOOP_GAP_FRACTION of the
    loop, and one point of the curve per direction (star-shaped: every closed seam round a
    pipe, a box profile or a patch). None otherwise (an open seam, or a loop that folds).

    The order is the angle, not a graph through the points: a graph found a complete loop
    round E76 (1297 points, no 10-degree sector empty) to be open, and the seam went round
    one and a half times with a 23 mm jump (2026-12-17)."""
    c = pts.mean(axis=0)
    U = np.linalg.svd(pts - c, full_matrices=False)[2]
    u, v = (pts - c) @ U[0], (pts - c) @ U[1]
    ang, rad = np.arctan2(v, u), np.hypot(u, v)
    R = float(np.median(rad))
    if R < 2.0:
        return None
    srt = np.sort(ang)
    gaps = np.diff(np.r_[srt, srt[0] + 2.0 * np.pi])
    if gaps.max() * R > max(LOOP_GAP_MM, LOOP_GAP_FRACTION * 2.0 * np.pi * R):
        return None
    nb = int(np.clip(2.0 * np.pi * R / 0.5, 72, 2000))           # a node every half millimetre of arc
    k = np.floor((ang + np.pi) / (2.0 * np.pi) * nb).astype(int) % nb
    nodes, node_ang, spread = [], [], []
    for b in np.unique(k):
        m = k == b
        nodes.append(pts[m].mean(axis=0))
        node_ang.append(float(np.angle(np.exp(1j * ang[m]).mean())))
        spread.append(float(np.ptp(rad[m])))
    if len(nodes) < 12 or np.percentile(spread, 90) > 3.0:       # it folds: more than one curve per direction
        return None
    nodes, node_ang = np.asarray(nodes), np.asarray(node_ang)
    o = np.argsort(node_ang)
    nodes, node_ang = nodes[o], node_ang[o]
    sm = (np.roll(nodes, 1, axis=0) + nodes + np.roll(nodes, -1, axis=0)) / 3.0   # across the ribbon's width
    s, total = _project_s(pts, sm, True)
    return s % total, total


def _project_s(pts: np.ndarray, cp: np.ndarray, closed: bool) -> tuple[np.ndarray, float]:
    """(arclength of every point, length): each point's foot on the nearest segment of the
    ordered backbone `cp` (closed: its last node joins its first)."""
    from scipy.spatial import cKDTree
    seg = np.linalg.norm(np.diff(np.vstack([cp, cp[:1]]) if closed else cp, axis=0), axis=1)
    s_node = np.concatenate([[0.0], np.cumsum(seg)])
    a = cp
    b = np.vstack([cp[1:], cp[:1]]) if closed else cp[1:]
    a = a[:len(b)]
    _, k = cKDTree((a + b) / 2.0).query(pts, k=min(4, len(a)))
    k = np.atleast_2d(k) if k.ndim == 1 else k
    best_s, best_d = np.zeros(len(pts)), np.full(len(pts), np.inf)
    for col in range(k.shape[1]):
        j = k[:, col]
        ab = b[j] - a[j]
        t = np.clip(np.einsum("ij,ij->i", pts - a[j], ab) / np.clip(np.einsum("ij,ij->i", ab, ab), 1e-12, None), 0, 1)
        d = np.linalg.norm(pts - (a[j] + t[:, None] * ab), axis=1)
        better = d < best_d
        best_d[better] = d[better]
        best_s[better] = (s_node[j] + t * seg[j])[better]
    return best_s, float(s_node[-1])


def _order(pts: np.ndarray) -> tuple[np.ndarray, bool]:
    """(arclength of every point along its curve, closed?) for points scattered along ONE curve.
    A loop is ordered by its angle (`_loop_order`). Otherwise the curve's backbone is the
    longest shortest path through the points' neighbour graph; a loop the angle cannot order
    (one that folds) is two such paths between the same two ends."""
    loop = _loop_order(pts)
    if loop is not None:
        return loop[0], True, loop[1]
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    from scipy.spatial import cKDTree
    # thin to one point per 0.7 mm cell so the graph is a chain, not a ribbon
    cell = np.round(pts / 0.7).astype(np.int64)
    _, first, inv = np.unique(cell, axis=0, return_index=True, return_inverse=True)
    inv = np.asarray(inv).reshape(-1)
    node = np.zeros((len(first), 3))
    np.add.at(node, inv, pts)
    node /= np.bincount(inv)[:, None]
    n = len(node)
    tree = cKDTree(node)
    pairs = tree.query_pairs(CLUSTER_MM, output_type="ndarray")
    if n < 3 or len(pairs) < 2:                                   # a clump, not a curve
        return np.zeros(len(pts)), False, 0.0
    # the points came as ONE cluster (linked at CLUSTER_MM point to point), but the thinned
    # nodes are cell means and can stand a little farther apart: where that splits the graph,
    # join the pieces by their nearest nodes (an arc band's inner seam, 2026-12-16: split in
    # two at a 2.66 mm step, ordered as its first 76 of 129 mm and the rest folded onto it)
    from scipy.sparse.csgraph import connected_components
    for _ in range(8):
        nc, lab = connected_components(coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)),
                                       directed=False)
        if nc < 2:
            break
        main = int(np.argmax(np.bincount(lab)))
        d, j = cKDTree(node[lab == main]).query(node[lab != main])
        if d.min() > 3.0 * CLUSTER_MM:
            break
        k = int(np.argmin(d))
        pairs = np.vstack([pairs, [np.flatnonzero(lab != main)[k], np.flatnonzero(lab == main)[j[k]]]])
    w = np.linalg.norm(node[pairs[:, 0]] - node[pairs[:, 1]], axis=1)

    def graph(keep):
        m = keep[pairs[:, 0]] & keep[pairs[:, 1]]
        return coo_matrix((np.r_[w[m], w[m]], (np.r_[pairs[m, 0], pairs[m, 1]], np.r_[pairs[m, 1], pairs[m, 0]])), shape=(n, n)).tocsr()

    def path(g, a, b):
        d, pred = dijkstra(g, indices=a, return_predecessors=True)
        if not np.isfinite(d[b]):
            return None, np.inf
        out = [b]
        while out[-1] != a:
            out.append(pred[out[-1]])
        return out[::-1], float(d[b])

    everything = np.ones(n, bool)
    g = graph(everything)
    d0 = dijkstra(g, indices=0)
    s = int(np.nanargmax(np.where(np.isfinite(d0), d0, -1)))
    ds = dijkstra(g, indices=s)
    e = int(np.nanargmax(np.where(np.isfinite(ds), ds, -1)))
    p1, len1 = path(g, s, e)
    if p1 is None or len(p1) < 3:
        return np.zeros(len(pts)), False, 0.0
    # a second way from e back to s that avoids the first: then it is a loop
    block = np.ones(n, bool)
    inner = np.array(p1[2:-2], int) if len(p1) > 4 else np.zeros(0, int)
    if len(inner):
        near = np.unique(np.concatenate([np.asarray(js, int) for js in tree.query_ball_point(node[inner], 1.2)]))
        block[near] = False
        block[[s, e] + p1[:2] + p1[-2:]] = True
    p2, len2 = path(graph(block), e, s) if len(inner) else (None, np.inf)
    closed = p2 is not None and len2 > 0.5 * len1
    if not closed:
        # a loop with ONE thin spot wider than the graph's reach is a path all the way round
        # whose two ends face each other across it (S42's bore, capture 20261214-165445: open,
        # 127 mm, its ends 3 mm apart and run on past each other): close it over the spot
        end_gap = float(np.linalg.norm(node[s] - node[e]))
        if end_gap < 2.0 * CLUSTER_MM and len1 > 10.0 * end_gap:
            closed, p2 = True, [e, s]
    chain = np.array(p1 + (p2[1:-1] if closed else []), int)
    cp = node[chain]
    seg = np.linalg.norm(np.diff(np.vstack([cp, cp[:1]]) if closed else cp, axis=0), axis=1)
    s_node = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s_node[-1])
    # every point's arclength: its foot on the nearest backbone segment
    a = cp
    b = np.vstack([cp[1:], cp[:1]]) if closed else cp[1:]
    a = a[:len(b)]
    mid_tree = cKDTree((a + b) / 2.0)
    _, k = mid_tree.query(pts, k=min(4, len(a)))
    k = np.atleast_2d(k) if k.ndim == 1 else k
    best_s, best_d = np.zeros(len(pts)), np.full(len(pts), np.inf)
    for col in range(k.shape[1]):
        j = k[:, col]
        ab = b[j] - a[j]
        t = np.clip(np.einsum("ij,ij->i", pts - a[j], ab) / np.clip(np.einsum("ij,ij->i", ab, ab), 1e-12, None), 0, 1)
        d = np.linalg.norm(pts - (a[j] + t[:, None] * ab), axis=1)
        better = d < best_d
        best_d[better] = d[better]
        best_s[better] = (s_node[j] + t * seg[j])[better]
    if closed:
        return best_s % total, closed, total
    # an open curve: the thinned backbone stops short of the outermost points; let those run on
    for j, sign in ((0, -1.0), (len(a) - 1, 1.0)):
        ab = b[j] - a[j]
        t = np.einsum("ij,j->i", pts - a[j], ab) / max(float(ab @ ab), 1e-12)
        d = np.linalg.norm(pts - (a[j] + np.clip(t, -8, 9)[:, None] * ab), axis=1)
        past = ((t < 0) if sign < 0 else (t > 1)) & (d < 1.0)
        best_s[past] = (s_node[j] + t * seg[j])[past]
    lo_s = float(best_s.min())
    return best_s - lo_s, closed, float(best_s.max() - lo_s)


def _resample(pts: np.ndarray, s: np.ndarray, closed: bool, total: float, density_per_mm: float) -> np.ndarray:
    """Points every 1 / density mm along the curve: a local straight-line fit of the points
    against their arclength (3 mm window; periodic on a loop). No shrinkage on a circle beyond
    window^2 / (24 R), which the drop onto the surfaces then removes."""
    n = max(int(round(total * density_per_mm)), 8)
    grid = np.linspace(0.0, total, n, endpoint=not closed)
    order = np.argsort(s)
    s, pts = s[order], pts[order]
    if closed:
        s = np.r_[s - total, s, s + total]
        pts = np.vstack([pts, pts, pts])
    out = np.empty((n, 3))
    half = 1.5
    lo = np.searchsorted(s, grid - half)
    hi = np.searchsorted(s, grid + half)
    for i in range(n):
        if hi[i] - lo[i] < 3:                                     # a thin spot: across it, from either side
            j1 = int(np.searchsorted(s, grid[i]))
            j0 = j1 - 1
            if 0 <= j0 and j1 < len(s) and s[j1] > s[j0]:
                t = (grid[i] - s[j0]) / (s[j1] - s[j0])
                out[i] = pts[j0] + t * (pts[j1] - pts[j0])
            else:
                j = np.argsort(np.abs(s - grid[i]))[:3]
                out[i] = pts[j].mean(axis=0)
            continue
        ss, pp = s[lo[i]:hi[i]] - grid[i], pts[lo[i]:hi[i]]
        A = np.column_stack([np.ones_like(ss), ss])
        out[i] = np.linalg.lstsq(A, pp, rcond=None)[0][0]
    return out


# ---------------------------------------------------------------- a pair -----------------
def _verdict(role: str, pts: np.ndarray, approach: np.ndarray, cavity: Optional[float], scene_all,
             access: dict[str, Any], acc) -> tuple[bool, Optional[str], float]:
    """The generator's rule (`weldgen.verify_curved.seam_verdict`), its rays cast against the meshes."""
    o3d = _o3d()
    from weldgen.accessibility import _cone_directions
    tc = {**acc.DEFAULT_ACCESS["torch_clearance"], "bore_min_diameter_mm": float(access["bore_min_diameter_mm"])}
    half, standoff = float(tc["half_angle_deg"]), float(tc["standoff_mm"])
    ok = np.zeros(len(pts), bool)
    for i in range(len(pts)):
        dirs = _cone_directions(approach[i], half)
        o = np.tile(pts[i] + approach[i] * RAY_START_MM, (len(dirs), 1))
        t = scene_all.cast_rays(o3d.core.Tensor(np.hstack([o, dirs]).astype(np.float32)))["t_hit"].numpy()
        ok[i] = not np.any(t <= standoff - RAY_START_MM)
    frac = float(ok.mean())
    if role == "bore" and (cavity or 0.0) < float(tc["bore_min_diameter_mm"]):
        return False, "confined_bore", frac
    if frac < 0.95:
        return False, "bisector_blocked", frac
    return True, None, frac


def pair_seams(A: PlacedMesh, B: PlacedMesh, scene_all, access: dict[str, Any], acc,
               density_per_mm: float = 1.0) -> list[dict[str, Any]]:
    """The seams of member B on base A (see the module text)."""
    from scipy.spatial import cKDTree
    o3d = _o3d()
    tol = float(access["pose_tol_mm"])
    bp_all, bn_all = B.samples()
    cA, nA_face, sdA = A.closest(bp_all)
    reach = NEAR_MISS * tol + BAND_HI_MM
    wall = (np.abs(np.einsum("ij,ij->i", bn_all, nA_face)) < WALL_MAX_COS) & (sdA > 0.2) & (sdA < reach)
    if wall.sum() < MIN_POINTS:
        return []
    # the band starts where the wall ENDS, found round each wall point: a gap lifts it there,
    # and only there (a fixed height above A lost the seam wherever the gap was larger than the
    # band, and the seam came out in pieces)
    widx = np.flatnonzero(wall)
    wtree = cKDTree(bp_all[widx])
    floor = np.full(len(bp_all), np.inf)
    floor[widx] = [float(sdA[widx[js]].min()) for js in wtree.query_ball_point(bp_all[widx], LOCAL_FLOOR_MM)]
    lo_pt = BAND_LO_MM + np.where(floor > 1.0, floor, 0.0)
    band = wall & (sdA >= lo_pt) & (sdA <= lo_pt + BAND_HI_MM - BAND_LO_MM)
    if band.sum() < MIN_POINTS:
        return []
    bp, bn = bp_all[band], bn_all[band]
    lo = float(np.max(lo_pt[band]))
    sheet = _sheets(bp, bn)
    x, k, off = _drop_per_sheet(cA[band], A, bp, bn, sheet)
    good = (off < ON_BOTH_MM) & (np.linalg.norm(x - bp[k], axis=1) < lo + BAND_HI_MM + tol)
    x, k = x[good], k[good]
    if len(x) < MIN_POINTS:
        return []
    na = A.normal_at(x)
    all_tree = B.tree()
    a_pts, _ = A.samples()
    a_tree = A.tree()
    out = []
    for comp in _join_corners(_clusters(x, bn[k], na), x, bn[k], na, sheet[k], B.gauge_mm):
        s, closed, total = _order(x[comp])
        if total < float(access["min_seam_length_mm"]):
            continue
        pts = _resample(x[comp], s, closed, total, density_per_mm)
        # dropped again, onto THIS curve's own wall only: with every band point allowed, a
        # point of the bore seam can fall to the outer wall 3 mm away where the bore is sparse
        own = np.unique(k[comp])
        own_tree = cKDTree(bp[own])
        pts, kk, _ = _drop(pts, A, bp[own], bn[own], own_tree, iters=6)
        kk = own[kk]
        nA, nB = A.normal_at(pts), bn[kk]
        # 4a. B stands on this side: its wall runs on for more than the pose tolerance above A here;
        # 5. the fit-up: where B's wall ENDS, measured along the wall from the seam point (negative:
        # it runs on below A's face). Along the wall, not along A's normal: on a saddle or under a
        # mitre the wall leans, and a thin base must not hide what passes through it. Found by
        # walking a line just inside the wall's material, up and down from the band
        up = nA - np.einsum("ij,ij->i", nA, nB)[:, None] * nB
        up /= np.clip(np.linalg.norm(up, axis=1, keepdims=True), 1e-9, None)
        reach_t = NEAR_MISS * tol + 4.0
        grid = np.arange(-reach_t, reach_t + 1e-9, 0.25)
        depth = min(0.4, 0.4 * B.gauge_mm)
        q = (pts - depth * nB)[:, None, :] + grid[None, :, None] * up[:, None, :]
        sd = B.closest(q.reshape(-1, 3))[2].reshape(len(pts), len(grid))
        inside = sd < 0.0
        # start in the band, at the height of each point's own band point: material for certain
        # (never below the band's foot: near a mitre's tip the nearest band point can lie below
        # the seam point along the wall, and a walk started there found a 24 mm "gap" and threw
        # the whole bore seam of E60 tilted 30 deg away, 2026-12-17)
        along = np.maximum(np.einsum("ij,ij->i", bp[kk] - pts, up), BAND_LO_MM)
        starts = np.clip(np.searchsorted(grid, along), 1, len(grid) - 2)
        support, gap = np.zeros(len(pts)), np.full(len(pts), np.inf)
        for i in range(len(pts)):
            start = int(starts[i])
            if not inside[i, start]:
                continue
            j = start
            while j > 0 and inside[i, j - 1]:
                j -= 1
            gap[i] = grid[j]
            if j > 0:                                                # the surface between two steps
                a_, b_ = sd[i, j - 1], sd[i, j]
                gap[i] = grid[j] - 0.25 * (-b_) / max(a_ - b_, 1e-9)
            j = start
            while j < len(grid) - 1 and sd[i, j + 1] < WALL_BOW_MM:
                j += 1
            support[i] = grid[j]
        if not closed and len(pts) > 8:                         # an open seam ends on the member's corner,
            gap[:2], gap[-2:] = gap[2], gap[-3]                  # where the wall has no inside to walk
            support[:2], support[-2:] = support[2], support[-3]
        if np.median(support) < tol + 2.0:
            continue
        # 4b. A's surface continues on both sides of B's wall
        both = np.zeros(len(pts), bool)
        for i, js in enumerate(a_tree.query_ball_point(pts, CONTINUE_MM + 3.0)):
            d = a_pts[js] - pts[i]
            on_face = np.abs(d @ nA[i]) < 1.5
            side = d[on_face] @ nB[i]
            both[i] = len(side) > 0 and side.max() >= CONTINUE_MM and side.min() <= -CONTINUE_MM
        if both.mean() < 0.8:
            continue
        gap = np.where(np.isfinite(gap), gap, 0.0)
        worst = float(np.abs(gap).max())
        if worst > NEAR_MISS * tol:
            continue
        reject = None if worst <= tol else (f"fitup_beyond_pose_tol ({gap.min():.1f}..{gap.max():.1f} mm, pose_tol {tol:g} mm)")
        # a wall that faces its own part is the wall of a cavity (a bore, the inside of a box)
        # (cast from the wall itself, a few mm up: at the seam point a ray would pass under B's end)
        # and looking up the bore as well as straight across: under a mitred or saddle end the
        # straight ray leaves through the open end on one side of the loop
        width = np.full(len(pts), np.inf)
        for lift in (0.0, 0.5, 1.0, 2.0):
            dirs = nB + lift * up
            dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
            rays = np.hstack([bp[kk] + nB * 0.5, dirs]).astype(np.float32)
            t = B.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            width = np.minimum(width, np.where(np.isfinite(t), t * np.einsum("ij,ij->i", dirs, nB) + 0.5, np.inf))
        faces_itself = np.isfinite(width)
        role = "bore" if faces_itself.mean() > 0.8 else "weld"
        cavity = float(np.median(width[faces_itself])) if role == "bore" else None
        approach = nA + nB
        approach /= np.clip(np.linalg.norm(approach, axis=1, keepdims=True), 1e-9, None)
        if reject is None:
            ok, why, frac = _verdict(role, pts, approach, cavity, scene_all, access, acc)
        else:
            ok, why, frac = False, reject, float("nan")
        dih = 180.0 - np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", nA, nB), -1.0, 1.0)))
        seg = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]) if closed else pts, axis=0), axis=1)
        s_pts = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        out.append({
            "id": -1, "face_pair": [f"{A.id}:surface", f"{B.id}:wall{'-' if role == 'bore' else '+'}"],
            "seam_class": "fillet", "role": role, "closed": bool(closed), "weldable": bool(ok), "reject_reason": why,
            "clear_fraction": None if np.isnan(frac) else frac,
            "dihedral_deg": float(np.median(dih)), "dihedral_deg_range": [float(dih.min()), float(dih.max())],
            "separation_mm": float(np.median(gap)), "length_mm": float(seg.sum()),
            "fitup_mm": {B.id: [float(gap.min()), float(gap.max())]},
            "fitup_along_mm": {B.id: [[float(a), float(g)] for a, g in zip(s_pts, gap)]},
            "member_end": None, "cavity_width_mm": cavity, "pose_tol_mm": tol,
            "p0_mm": [float(v) for v in pts[0]], "p1_mm": [float(v) for v in (pts[0] if closed else pts[-1])],
            "n_a": [float(v) for v in nA[0]], "n_b": [float(v) for v in nB[0]], "approach": [float(v) for v in approach[0]],
            "polyline_mm": pts.astype(float).tolist(), "n_a_per_point": nA.astype(float).tolist(),
            "n_b_per_point": nB.astype(float).tolist(), "approach_per_point": approach.astype(float).tolist(),
            "source": "mesh"})
    return out


# ---------------------------------------------------------------- the assembly -----------
def compute_seams(parts: Sequence[PlacedMesh], access: Optional[dict[str, Any]] = None,
                  density_per_mm: float = 1.0, weldgen_path: Optional[str] = None) -> list[dict[str, Any]]:
    """Every seam between the placed meshes, judged; in `seam_from_registration.compute_seams`'
    format, weldable ones first and longest first."""
    from .seam_from_registration import import_weldgen
    acc, _, _ = import_weldgen(weldgen_path)
    o3d = _o3d()
    access = access or default_access()
    scene_all = o3d.t.geometry.RaycastingScene()
    for p in parts:
        scene_all.add_triangles(o3d.core.Tensor(p.v.astype(np.float32)), o3d.core.Tensor(p.tri.astype(np.uint32)))
    seams = []
    for A in parts:
        for B in parts:
            if A is not B:
                seams += pair_seams(A, B, scene_all, access, acc, density_per_mm)
    for s in seams:                                              # open seams run towards + along their main axis
        if not s["closed"]:
            d = np.asarray(s["p1_mm"]) - np.asarray(s["p0_mm"])
            if d[int(np.argmax(np.abs(d)))] < 0:
                s["p0_mm"], s["p1_mm"] = s["p1_mm"], s["p0_mm"]
                for key in ("polyline_mm", "n_a_per_point", "n_b_per_point", "approach_per_point"):
                    s[key] = s[key][::-1]
                L = float(s["length_mm"])
                s["fitup_along_mm"] = {m: [[L - a, g] for a, g in v[::-1]] for m, v in s["fitup_along_mm"].items()}
    seams.sort(key=lambda s: (not s["weldable"], -s["length_mm"]))
    for k, s in enumerate(seams):
        s["id"] = k
    return seams


def scene_objects(parts: Sequence[PlacedMesh]) -> list[dict[str, Any]]:
    """The parts as the tack rule needs them: a workpiece and its material thickness."""
    return [{"id": p.id, "role": "workpiece", "primitive": "mesh", "thickness_mm": float(p.gauge_mm)} for p in parts]
