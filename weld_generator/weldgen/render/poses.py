"""Resting poses of a rigid object on a flat bench: the quasi-static drop model, numpy + scipy.

A pose is a facet of the object's convex hull that the centre of mass projects into, so the
object can rest on it. Its probability is the share of random drop orientations that end
there: every hull triangle catches the solid angle it subtends from the centre of mass, and
a triangle the centre of mass does not project into passes its share to the neighbour it
topples onto (across the edge whose wedge from the triangle's centroid holds the projected
centre of mass), until a stable triangle is reached (Goldberg et al., "Part pose statistics:
estimators and experiments", IEEE T-RA 15(5), 1999; the same model as
`trimesh.poses.compute_stable_poses`, which needs networkx). Written out here so the fetch
step needs only scipy, and its output does not depend on a trimesh version.

The centre of mass is that of the solid convex hull at uniform density: the models are
visual surfaces, often open, so their own volume is not defined.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import ConvexHull

#: Two stable triangles whose normals differ by less than this are one pose (one facet).
SAME_FACET_DEG = 0.5


def hull_center_mass(points: np.ndarray) -> tuple[np.ndarray, ConvexHull]:
    """Centre of mass of the solid convex hull of `points` (uniform density)."""
    points = np.asarray(points, dtype=float)
    hull = ConvexHull(points)
    tris = points[hull.simplices]
    c0 = points[hull.vertices].mean(axis=0)                         # inside: the hull is convex
    vol = np.abs(np.einsum("ij,ij->i", tris[:, 0] - c0,
                           np.cross(tris[:, 1] - c0, tris[:, 2] - c0))) / 6.0
    centroids = (tris.sum(axis=1) + c0) / 4.0
    return (vol[:, None] * centroids).sum(axis=0) / vol.sum(), hull


def solid_angles(tris: np.ndarray, origin: np.ndarray) -> np.ndarray:
    """Solid angle of each triangle seen from `origin` (Van Oosterom & Strackee 1983)."""
    a, b, c = (tris[:, k] - origin for k in range(3))
    la, lb, lc = (np.linalg.norm(x, axis=1) for x in (a, b, c))
    num = np.abs(np.einsum("ij,ij->i", a, np.cross(b, c)))
    den = (la * lb * lc + np.einsum("ij,ij->i", a, b) * lc
           + np.einsum("ij,ij->i", a, c) * lb + np.einsum("ij,ij->i", b, c) * la)
    return 2.0 * np.arctan2(num, den)


def _rotation_to_minus_z(n: np.ndarray) -> np.ndarray:
    """The smallest rotation taking unit vector `n` to -z (a 180 degree turn about x if n = +z)."""
    target = np.array([0.0, 0.0, -1.0])
    v = np.cross(n, target)
    c = float(np.dot(n, target))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + vx + vx @ vx / (1.0 + c)


def stable_poses(points: np.ndarray, *, min_probability: float = 0.0,
                 max_poses: int | None = None) -> list[dict]:
    """The resting poses of the convex hull of `points`, most likely first.

    Each pose is `{"T": 4x4, "probability", "normal", "height_mm", "footprint_mm"}`: `T`
    turns the object onto its resting facet, on z = 0, with the footprint's bounding box
    centred on the origin. Probabilities are renormalised over the poses kept.
    """
    points = np.asarray(points, dtype=float)
    com, hull = hull_center_mass(points)
    simp = hull.simplices.copy()
    nbr = hull.neighbors.copy()
    normals = hull.equations[:, :3]
    tris = points[simp]
    # orient every triangle counter-clockwise about its outward normal; a neighbour is stored
    # opposite its vertex, so swapping two vertices swaps their neighbours too
    flip = np.einsum("ij,ij->i", np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), normals) < 0
    simp[flip] = simp[flip][:, [0, 2, 1]]
    nbr[flip] = nbr[flip][:, [0, 2, 1]]
    tris = points[simp]

    prob = solid_angles(tris, com) / (4.0 * np.pi)
    h = -(normals @ com + hull.equations[:, 3])                     # COM height above each plane
    proj = com[None, :] + h[:, None] * normals                       # COM projected on each plane

    # barycentric coordinates of the projection: stable when all are >= 0
    v0, v1 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    w = proj - tris[:, 0]
    d00, d01, d11 = (np.einsum("ij,ij->i", x, y) for x, y in ((v0, v0), (v0, v1), (v1, v1)))
    d20, d21 = np.einsum("ij,ij->i", w, v0), np.einsum("ij,ij->i", w, v1)
    den = d00 * d11 - d01 * d01
    bv = (d11 * d20 - d01 * d21) / den
    bw = (d00 * d21 - d01 * d20) / den
    stable = (bv >= -1e-9) & (bw >= -1e-9) & (1.0 - bv - bw >= -1e-9)

    # each unstable triangle topples over the edge whose centroid wedge holds the projection
    succ = np.arange(len(simp))
    g = tris.mean(axis=1)
    for i in np.flatnonzero(~stable):
        for k in range(3):
            a, b = tris[i, k], tris[i, (k + 1) % 3]
            n = normals[i]
            if (np.dot(np.cross(a - g[i], proj[i] - g[i]), n) >= 0.0
                    and np.dot(np.cross(proj[i] - g[i], b - g[i]), n) >= 0.0):
                succ[i] = nbr[i, (k + 2) % 3]                         # across edge (a, b)
                break

    sink = np.full(len(simp), -1)
    for i in range(len(simp)):
        path, j = [], i
        while sink[j] < 0 and succ[j] != j and j not in path:
            path.append(j)
            j = succ[j]
        end = sink[j] if sink[j] >= 0 else j                           # a cycle ends where it closes
        for p in path + [j]:
            sink[p] = end
    mass = np.bincount(sink, weights=prob, minlength=len(simp))

    poses: list[dict] = []
    cos_same = np.cos(np.radians(SAME_FACET_DEG))
    for i in np.argsort(-mass, kind="stable"):
        if mass[i] <= 0.0:
            break
        for p in poses:
            if float(np.dot(p["normal"], normals[i])) > cos_same:
                p["probability"] += float(mass[i])
                break
        else:
            poses.append({"normal": normals[i].copy(), "probability": float(mass[i])})
    poses.sort(key=lambda p: -p["probability"])
    poses = [p for p in poses if p["probability"] >= min_probability][:max_poses]
    total = sum(p["probability"] for p in poses)
    hull_pts = points[hull.vertices]
    for p in poses:
        R = _rotation_to_minus_z(p["normal"])
        q = hull_pts @ R.T
        lo, hi = q.min(axis=0), q.max(axis=0)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [-0.5 * (lo[0] + hi[0]), -0.5 * (lo[1] + hi[1]), -lo[2]]
        p.update(T=T, probability=p["probability"] / total, normal=p["normal"].tolist(),
                 height_mm=float(hi[2] - lo[2]), footprint_mm=[float(hi[0] - lo[0]), float(hi[1] - lo[1])])
    return poses
