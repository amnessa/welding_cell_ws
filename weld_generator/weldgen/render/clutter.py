"""Clutter on the bench - `clutter-0.1` and `clutter-0.2`, the tier-2 clutter option.

Objects that lie on a welding bench, placed around the assembly in a tier-2 render: CC0
workshop models (`scripts/fetch_clutter_assets.py`: hand tools, torches, cans and tins,
gloves, a box) and procedural metal - plate, pipe and box-section offcuts in the dataset's
own materials, and arrow welding magnets. Tier 1 is untouched: clutter exists only in the
render, as environment.

The rules, set by the `clutter:` block of a render config (`configs/render/lab_v1_clutter.yaml`):

* **Twin of the plain render.** The appearance and camera draws come from the BASE config's
  render_id (the config without its clutter block, `config.base_config`), so a cluttered
  render has the cameras, lights, materials and substrate of the plain render of the same
  scene; only the clutter differs. The clutter draws come from the cluttered config's own
  render_id.
* **Resting on the bench.** Each object lies in one of its resting poses (models: the
  quasi-static drop model, `render/poses.py`; offcuts and magnets: on a face) on the
  substrate plane, turned by a uniform yaw.
* **Around the assembly, not on it.** Its footprint lies at least `clearance_mm` and at most
  `clearance_mm + ring_mm` from the assembly's footprint, and `gap_mm` from every other
  object's, so nothing interpenetrates.
* **View 0 stays the twin.** No object may hide, from the tier-1 camera, a tier-1-visible
  point or a primary-seam point, so the twin gate measures the same thing with and without
  clutter.
* **Drawn views keep their seam.** In each drawn view, clutter may hide at most
  `max_seam_occluded_fraction` of the primary-seam points the parts alone leave visible.
* No camera sits inside, or within `camera_margin_mm` of, an object.

The placement tests use each object's convex hull, which contains the object, so a test the
hull passes holds for the object; the masks then use the object's exact triangles.

Labels: clutter is `mask_object` 254 (environment), so the twin gate and every reader of
`mask_object` treat it as not-a-workpiece; per-instance ids (1..n) go into `mask_clutter.png`.

`clutter-0.2` (2026-12-22) keeps every rule above and changes how a spot is looked for. On the
reconstructed tables `clutter-0.1` placed 68 % of the objects it drew: it threw positions into a
box around the assembly, most of them off the ring or off the free table, and dropped the object
after `max_attempts`. Now

* a position is drawn from the spots that can work: a 10 mm grid of the ring, on free table with
  room for the object's inscribed circle;
* an object that still finds no place is replaced by a newly drawn one, up to `replacements`
  times, so the drawn count is kept wherever the table has room (what was given up is recorded);
* the whole footprint is checked against the table's own objects, every `PROBE_MM`; 0.1 checked
  its corners, edge middles and centre, and a large plate could lie across a pen;
* with `max_same`, at most that many of the same object lie in a scene: of one model, and of each
  procedural kind (plate, pipe, box, magnet - their sizes differ, but they are the same thing to
  look at) - and at least `count[0]` do: on a small table more objects are tried until they fit.
  Without the key a model is not repeated and the procedural kinds are not counted.

The `rule` of the config chooses; a `clutter-0.1` config draws exactly what it drew.

Draw order (append-only): presence, count; then per object: kind, the kind's own draws, its
appearance draws, and per placement attempt: yaw, x, y (0.2: yaw, spot, x and y within its cell).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from ..visibility import SURFACE_EPS_MM, visible_mask
from .look import draw_condition, draw_finish
from .materials import ALLOYS, recipe

RULE = "clutter-0.1"
RULES = ("clutter-0.1", "clutter-0.2")
SPOT_MM = 10.0        # clutter-0.2: the grid positions are drawn from
PROBE_MM = 6.0        # clutter-0.2: a footprint is checked against the table's own objects this densely
KINDS = ("model", "offcut_plate", "offcut_pipe", "offcut_box", "magnet")

#: arrow welding magnets come painted red, blue or yellow (linear RGB)
MAGNET_PAINTS = {"red": (0.55, 0.03, 0.02), "blue": (0.03, 0.10, 0.50), "yellow": (0.80, 0.55, 0.02)}
#: an arrow magnet's outline, mm, counter-clockwise: faces at 45, 90 and 135 degrees
MAGNET_OUTLINE = np.array([[0.0, 0.0], [110.0, 0.0], [110.0, 20.0], [55.0, 75.0], [0.0, 20.0]])
#: a hit closer than this to a ray's origin is the surface itself, as in `visibility.ray_hits_mesh`
RAY_T_MIN_MM = 0.25


# --------------------------------------------------------------------------- geometry

def prism_mesh(outline, thickness: float) -> tuple[np.ndarray, np.ndarray]:
    """A solid right prism over a convex counter-clockwise outline, z in [0, thickness]."""
    P = np.asarray(outline, float); n = len(P)
    V = np.vstack([np.c_[P, np.zeros(n)], np.c_[P, np.full(n, float(thickness))]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + j], [i, n + j, n + i]]
    for i in range(1, n - 1):
        F += [[0, i + 1, i], [n, n + i, n + i + 1]]
    return V, np.array(F, np.int64)


def ring_mesh(outer, inner, length: float) -> tuple[np.ndarray, np.ndarray]:
    """A hollow section: matching counter-clockwise outer and inner outlines, z in [0, length]."""
    O = np.asarray(outer, float); I = np.asarray(inner, float); n = len(O)
    L = float(length)
    V = np.vstack([np.c_[O, np.zeros(n)], np.c_[O, np.full(n, L)], np.c_[I, np.zeros(n)], np.c_[I, np.full(n, L)]])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    F = []
    for a in range(n):
        b = (a + 1) % n
        F += [[o0 + a, o0 + b, o1 + b], [o0 + a, o1 + b, o1 + a]]        # outer wall, outward
        F += [[i0 + a, i1 + b, i0 + b], [i0 + a, i1 + a, i1 + b]]        # inner wall, toward the axis
        F += [[o0 + a, i0 + a, i0 + b], [o0 + a, i0 + b, o0 + b]]        # end at z = 0, facing -z
        F += [[o1 + a, o1 + b, i1 + b], [o1 + a, i1 + b, i1 + a]]        # end at z = L, facing +z
    return V, np.array(F, np.int64)


def circle_outline(r: float, n: int = 48) -> np.ndarray:
    a = 2.0 * np.pi * np.arange(n) / n
    return np.c_[r * np.cos(a), r * np.sin(a)]


def rounded_rect_outline(w: float, h: float, r: float, n_arc: int = 8) -> np.ndarray:
    """Counter-clockwise outline of a centred w x h rectangle with corner radius r (may be 0)."""
    cx, cy = w / 2.0 - r, h / 2.0 - r
    pts = []
    for sx, sy, a0 in ((1, 1, 0.0), (-1, 1, 90.0), (-1, -1, 180.0), (1, -1, 270.0)):
        for t in np.radians(a0 + np.linspace(0.0, 90.0, n_arc)):
            pts.append((sx * cx + r * np.cos(t), sy * cy + r * np.sin(t)))
    return np.array(pts)


def _rot_x(deg: float) -> np.ndarray:
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_z(deg: float) -> np.ndarray:
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def resting_transform(V: np.ndarray, R: np.ndarray) -> np.ndarray:
    """4x4 that turns model points by R and sets them on z = 0, footprint centred on the origin."""
    q = V @ R.T
    lo, hi = q.min(0), q.max(0)
    T = np.eye(4); T[:3, :3] = R
    T[:3, 3] = [-0.5 * (lo[0] + hi[0]), -0.5 * (lo[1] + hi[1]), -lo[2]]
    return T


def hull2d(xy: np.ndarray) -> np.ndarray:
    """Convex hull of 2-D points, counter-clockwise (scipy's order in 2-D)."""
    xy = np.asarray(xy, float)
    return xy[ConvexHull(xy).vertices]


def _point_segment_distance(P: np.ndarray, A: np.ndarray, B: np.ndarray) -> np.ndarray:
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-18)
    t = np.clip(((P[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None], 0.0, 1.0)
    return np.linalg.norm(P[:, None, :] - (A[None] + t[..., None] * AB[None]), axis=2)


def convex_overlap(P: np.ndarray, Q: np.ndarray) -> bool:
    """Separating-axis test for two convex counter-clockwise polygons."""
    for poly in (P, Q):
        e = np.roll(poly, -1, axis=0) - poly
        nrm = np.c_[e[:, 1], -e[:, 0]]
        a, b = P @ nrm.T, Q @ nrm.T
        if np.any(a.max(0) < b.min(0)) or np.any(b.max(0) < a.min(0)):
            return False
    return True


def polygon_distance(P: np.ndarray, Q: np.ndarray) -> float:
    """Distance between two convex polygons; 0 when they overlap."""
    if convex_overlap(P, Q):
        return 0.0
    return float(min(_point_segment_distance(P, Q, np.roll(Q, -1, 0)).min(),
                     _point_segment_distance(Q, P, np.roll(P, -1, 0)).min()))


def ray_hits_hull(origins, directions, t_max, equations, t_min: float = RAY_T_MIN_MM,
                  chunk: int = 4096) -> np.ndarray:
    """Ray segments `(t_min, t_max)` that meet a convex polytope `n.x + c <= 0` (outward n)."""
    o = np.asarray(origins, float); d = np.asarray(directions, float); tm = np.asarray(t_max, float)
    n, c = np.asarray(equations, float)[:, :3], np.asarray(equations, float)[:, 3]
    out = np.zeros(len(o), bool)
    for c0 in range(0, len(o), chunk):
        oo, dd = o[c0:c0 + chunk], d[c0:c0 + chunk]
        side = oo @ n.T + c                               # > 0: outside that plane
        den = dd @ n.T
        with np.errstate(divide="ignore", invalid="ignore"):
            t = -side / den
        t_in = np.where(den < 0.0, t, -np.inf).max(1)
        t_out = np.where(den > 0.0, t, np.inf).min(1)
        parallel_out = ((den == 0.0) & (side > 0.0)).any(1)
        lo = np.maximum(t_in, t_min); hi = np.minimum(t_out, tm[c0:c0 + chunk])
        out[c0:c0 + chunk] = (lo < hi) & ~parallel_out
    return out


# --------------------------------------------------------------------------- objects

@dataclass
class ClutterObject:
    """One drawn object in its resting pose (model frame -> rest frame by `T_rest`)."""
    kind: str
    record: dict
    groups: list                       # [{"vertices", "faces", "normals", "uv", "shader"}] in the MODEL frame
    T_rest: np.ndarray
    hull_rest: np.ndarray = field(default=None)   # convex hull points in the rest frame

    def __post_init__(self):
        if self.hull_rest is None:
            V = np.concatenate([g["vertices"] for g in self.groups]) @ self.T_rest[:3, :3].T + self.T_rest[:3, 3]
            self.hull_rest = V[ConvexHull(V).vertices]


@dataclass
class ClutterItem:
    """A placed object, in the world frame. Duck-types as an occluder for `visibility`."""
    instance: int
    kind: str
    record: dict
    groups: list                       # world-frame groups, with their shader
    T_world_model: np.ndarray
    hull_equations: np.ndarray
    footprint: np.ndarray
    occluder_mesh: object = None

    def __post_init__(self):
        import trimesh
        V, F, off = [], [], 0
        for g in self.groups:
            V.append(g["vertices"]); F.append(g["faces"] + off); off += len(g["vertices"])
        self.occluder_mesh = trimesh.Trimesh(vertices=np.concatenate(V), faces=np.concatenate(F), process=False)


_GEOMETRY_CACHE: dict = {}


def _model_groups(clutter_assets: dict, asset: dict) -> list:
    key = (clutter_assets["_dir"], asset["asset_id"], asset["arrays_sha256"])
    if key not in _GEOMETRY_CACHE:
        d = Path(clutter_assets["_dir"]) / asset["dir"]
        z = np.load(d / asset["geometry"])
        groups = []
        for i, g in enumerate(asset["groups"]):
            groups.append({"vertices": z[f"vertices{i}"], "faces": z[f"faces{i}"].astype(np.int64),
                           "normals": z[f"normals{i}"] if f"normals{i}" in z else None,
                           "uv": z[f"uv{i}"] if f"uv{i}" in z else None,
                           "shader": {"type": "gltf", "material": g["material"], "tex_dir": str(d)}})
        _GEOMETRY_CACHE[key] = groups
    return _GEOMETRY_CACHE[key]


def _u(rng, lo_hi) -> float:
    return float(rng.uniform(float(lo_hi[0]), float(lo_hi[1])))


def _metal_shader(rng, mats: dict, render_assets: dict | None) -> tuple[dict, dict]:
    """Draw an offcut's stock like a workpiece's (materials-1.1), independently of the scene's."""
    alloy = str(rng.choice(mats["alloys"]))
    condition = draw_condition(rng, mats["look"]) if mats.get("look") else str(rng.choice(mats["surface_conditions"]))
    rec = {"alloy": alloy, "surface_condition": condition}
    if render_assets is None:
        return {"type": "plain", "base": tuple(ALLOYS[alloy][1]), "metallic": 1.0, "roughness": 0.45}, rec
    by_cond = [t for t in render_assets["textures"] if t["asset_id"] in render_assets["conditions"].get(condition, [])]
    pool = by_cond or render_assets["textures"]
    tex = pool[int(rng.integers(len(pool)))]
    jitter = _u(rng, mats.get("roughness_jitter", (1.0, 1.0)))
    if mats.get("look"):              # the look option: the scene's metal library also serves the offcuts
        spec, drawn = draw_finish(rng, mats["look"], render_assets, alloy, condition, jitter)
        uv_rot = _u(rng, mats.get("uv_rotation_deg", (0.0, 0.0))); uv_off = [float(rng.uniform()), float(rng.uniform())]
        rec.update(texture=drawn.pop("asset_id"), **drawn, uv_rotation_deg=uv_rot, uv_offset=uv_off)
        return {"type": "recipe", "spec": spec, "uv_rotation_deg": uv_rot, "uv_offset": tuple(uv_off)}, rec
    uv_rot = _u(rng, mats.get("uv_rotation_deg", (0.0, 0.0)))
    uv_off = [float(rng.uniform()), float(rng.uniform())]
    spec = {**recipe(alloy, condition, tex, jitter), "assets_dir": render_assets["_dir"]}
    rec.update(texture=tex["asset_id"], roughness_jitter=jitter, uv_rotation_deg=uv_rot, uv_offset=uv_off)
    return {"type": "recipe", "spec": spec, "uv_rotation_deg": uv_rot, "uv_offset": tuple(uv_off)}, rec


def draw_object(rng, kind: str, ccfg: dict, clutter_assets: dict | None, render_assets: dict | None,
                mats: dict, used_models: set | None = None) -> ClutterObject:
    """The kind's own draws, then its appearance draws; geometry in the model frame. A model
    already in the scene (`used_models`) is not drawn again while others remain."""
    if kind == "model":
        assets = [a for a in clutter_assets["assets"] if a["asset_id"] not in (used_models or ())] or clutter_assets["assets"]
        a = assets[int(rng.integers(len(assets)))]
        p = np.array([q["probability"] for q in a["poses"]], float)
        k = int(rng.choice(len(p), p=p / p.sum()))
        rec = {"asset_id": a["asset_id"], "category": a["category"], "license": a["license"],
               "pose": k, "pose_probability": float(a["poses"][k]["probability"]), "dims_mm": a["dims_mm"]}
        return ClutterObject(kind, rec, _model_groups(clutter_assets, a), np.asarray(a["poses"][k]["T"], float))
    if kind == "offcut_plate":
        c = ccfg["offcut_plate"]
        L, W, t = _u(rng, c["length_mm"]), _u(rng, c["width_mm"]), _u(rng, c["t_mm"])
        L, W = max(L, W), min(L, W)
        V, F = prism_mesh([[-L / 2, -W / 2], [L / 2, -W / 2], [L / 2, W / 2], [-L / 2, W / 2]], t)
        rec = {"length_mm": L, "width_mm": W, "t_mm": t}
        R = np.eye(3)
    elif kind == "offcut_pipe":
        c = ccfg["offcut_pipe"]
        d_o = _u(rng, c["d_outer_mm"]); wall = min(_u(rng, c["wall_mm"]), 0.2 * d_o); L = _u(rng, c["length_mm"])
        V, F = ring_mesh(circle_outline(d_o / 2.0), circle_outline(d_o / 2.0 - wall), L)
        rec = {"d_outer_mm": d_o, "wall_mm": wall, "length_mm": L}
        R = _rot_x(90.0)                                                    # lying on its side
    elif kind == "offcut_box":
        c = ccfg["offcut_box"]
        b = _u(rng, c["side_mm"]); h = b * _u(rng, c["aspect"]); L = _u(rng, c["length_mm"])
        wall = min(_u(rng, c["wall_mm"]), min(b, h) / 8.0)
        # EN 10219-2 Table 3 outside corner radius of a cold-formed hollow section
        rc = wall * (_u(rng, (1.6, 2.4)) if wall <= 6.0 else _u(rng, (2.0, 3.0)))
        face = int(rng.integers(2))                                         # lying on the wide or the narrow face
        V, F = ring_mesh(rounded_rect_outline(b, h, rc), rounded_rect_outline(b - 2 * wall, h - 2 * wall, max(rc - wall, 0.0)), L)
        rec = {"b_mm": b, "h_mm": h, "wall_mm": wall, "corner_r_mm": rc, "length_mm": L, "face": face}
        R = _rot_x(90.0) @ _rot_z(90.0 * face)
    elif kind == "magnet":
        c = ccfg["magnet"]
        s = _u(rng, c["scale"]); t = _u(rng, c["thickness_mm"])
        paint = sorted(MAGNET_PAINTS)[int(rng.integers(len(MAGNET_PAINTS)))]
        V, F = prism_mesh(MAGNET_OUTLINE * s, t)
        rec = {"scale": s, "t_mm": t, "paint": paint}
        shader = {"type": "plain", "base": MAGNET_PAINTS[paint], "metallic": 0.0, "roughness": 0.35}
        return ClutterObject(kind, rec, [{"vertices": V, "faces": F, "normals": None, "uv": None, "shader": shader}],
                             resting_transform(V, np.eye(3)))
    else:
        raise ValueError(f"unknown clutter kind {kind!r}")
    shader, mrec = _metal_shader(rng, mats, render_assets)
    rec["material"] = mrec
    return ClutterObject(kind, rec, [{"vertices": V, "faces": F, "normals": None, "uv": None, "shader": shader}],
                         resting_transform(V, R))


def _posed(obj: ClutterObject, T_world_model: np.ndarray) -> list:
    R, t = T_world_model[:3, :3], T_world_model[:3, 3]
    out = []
    for g in obj.groups:
        out.append({"vertices": np.asarray(g["vertices"], float) @ R.T + t, "faces": g["faces"],
                    "normals": None if g["normals"] is None else np.asarray(g["normals"], float) @ R.T,
                    "uv": g["uv"], "shader": g["shader"]})
    return out


# --------------------------------------------------------------------------- placement

def footprint_probe(fp: np.ndarray, step: float = PROBE_MM) -> np.ndarray:
    """Points over a convex counter-clockwise footprint, edges included, at most `step` apart."""
    lo, hi = fp.min(0), fp.max(0)
    gx, gy = np.meshgrid(*[np.linspace(lo[k], hi[k], int(np.ceil((hi[k] - lo[k]) / step)) + 1) for k in (0, 1)])
    g = np.column_stack([gx.ravel(), gy.ravel()]); nxt = np.roll(fp, -1, axis=0); e = nxt - fp
    inside = ((g[:, None, 0] - fp[None, :, 0]) * e[None, :, 1] - (g[:, None, 1] - fp[None, :, 1]) * e[None, :, 0] <= 1e-9).all(1)
    rim = [a + np.linspace(0.0, 1.0, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)[:-1, None] * (b - a) for a, b in zip(fp, nxt)]
    return np.vstack([g[inside], *rim])


def _spots(assembly: np.ndarray, near: float, far: float) -> tuple[np.ndarray, np.ndarray]:
    """A `SPOT_MM` grid around the assembly's footprint and each point's distance from it."""
    lo, hi = assembly.min(0) - far, assembly.max(0) + far
    gx, gy = np.meshgrid(np.arange(lo[0], hi[0] + SPOT_MM, SPOT_MM), np.arange(lo[1], hi[1] + SPOT_MM, SPOT_MM))
    g = np.column_stack([gx.ravel(), gy.ravel()]); nxt = np.roll(assembly, -1, axis=0); e = nxt - assembly
    inside = ((g[:, None, 0] - assembly[None, :, 0]) * e[None, :, 1]
              - (g[:, None, 1] - assembly[None, :, 1]) * e[None, :, 0] <= 0.0).all(1)
    dist = np.where(inside, 0.0, _point_segment_distance(g, assembly, nxt).min(1))
    keep = dist >= near
    return g[keep], dist[keep]


def _rays(points, lift, cam):
    o = np.asarray(points, float) + np.asarray(lift, float) * SURFACE_EPS_MM
    v = np.asarray(cam, float)[None, :] - o
    dist = np.linalg.norm(v, axis=1)
    return o, v / dist[:, None], dist


def place_clutter(rng, ccfg: dict, scene: dict, parts, meshes, views: list, cloud: dict, seams: dict,
                  clutter_assets: dict | None, render_assets: dict | None, mats: dict,
                  free_at=None) -> tuple[list, dict]:
    """Draw and place a scene's clutter. Returns `(items, record)`; the record is JSON-able.

    `views` are `draws.draw_views` output, `seams` are `draws.primary_seams` output.
    `free_at(xy, margin_mm) -> bool array` (a placed `render.surface.SurfaceItem`'s) limits the
    footprints to the free table of a reconstructed surface: an object may not stand in one of
    the surface's own. Without it nothing changes.
    """
    rule = str(ccfg.get("rule", RULE))
    if rule not in RULES:
        raise ValueError(f"unknown clutter rule {rule!r}: one of {RULES}")
    unknown = [k for k in ccfg["kinds"] if k not in KINDS]
    if unknown:                       # was ignored: a misspelled kind silently left its objects out
        raise ValueError(f"unknown clutter kind(s) {unknown}: one of {KINDS}")
    v2 = rule == "clutter-0.2"
    rec = {"rule": rule, "present": False, "n_drawn": 0, "placed": [], "skipped": []}
    present = float(rng.uniform()) < float(ccfg.get("probability", 1.0))
    rec["present"] = bool(present)
    if not present:
        return [], rec
    n = int(rng.integers(int(ccfg["count"][0]), int(ccfg["count"][1]) + 1)); rec["n_drawn"] = n
    kinds = [k for k in ccfg["kinds"] if k in KINDS]
    w = np.array([float(ccfg["kinds"][k]) for k in kinds])
    if "model" in kinds and w[kinds.index("model")] > 0 and not (clutter_assets or {}).get("assets"):
        raise ValueError("clutter kind 'model' has weight but no clutter assets manifest is loaded")
    w = w / w.sum()
    clearance, ring, gap = float(ccfg["clearance_mm"]), float(ccfg["ring_mm"]), float(ccfg["gap_mm"])
    margin, max_hidden = float(ccfg["camera_margin_mm"]), float(ccfg["max_seam_occluded_fraction"])

    z0 = float(min(m.vertices[:, 2].min() for m in meshes))
    assembly = hull2d(np.concatenate([np.asarray(m.vertices)[:, :2] for m in meshes]))
    drawable = [v for v in views if v.get("view_kind") != "undrawable"]
    cams = np.array([np.asarray(v["T_world_cam"], float)[:3, 3] for v in drawable])

    # view 0: tier-1-visible points and every base-visible primary-seam point are protected
    cam0 = scene["camera"]; T0 = np.asarray(cam0["T_world_cam"], float)
    vis_t1 = np.flatnonzero(np.asarray(cloud["visible_from_cam"], bool))
    n_keep = int(ccfg.get("view0_points", 4000))
    if len(vis_t1) > n_keep:
        vis_t1 = np.sort(np.random.default_rng(0).choice(vis_t1, n_keep, replace=False))
    prot_pts = [np.asarray(cloud["xyz"], float)[vis_t1]]
    prot_lift = [np.asarray(cloud["normals"], float)[vis_t1]]
    seam_pts = np.concatenate([p for p, _ in seams.values()]) if seams else np.zeros((0, 3))
    seam_ap = np.concatenate([a for _, a in seams.values()]) if seams else np.zeros((0, 3))
    per_view = []                                    # drawn views: rays of their base-visible seam points
    for v in drawable:
        K, T = np.asarray(v["K"], float), np.asarray(v["T_world_cam"], float)
        vis = (visible_mask(seam_pts, seam_ap, parts, T, K, int(v["width"]), int(v["height"]), 0.0, face_test=False)
               if len(seam_pts) else np.zeros(0, bool))
        if v["view"] == 0:
            prot_pts.append(seam_pts[vis]); prot_lift.append(seam_ap[vis])
        else:
            per_view.append({"view": v["view"], "rays": _rays(seam_pts[vis], seam_ap[vis], T[:3, 3]),
                             "hidden": np.zeros(int(vis.sum()), bool)})
    prot = _rays(np.concatenate(prot_pts), np.concatenate(prot_lift), T0[:3, 3])
    rec["protected_view0_points"] = int(len(prot[0]))

    items: list[ClutterItem] = []
    used: set = set()
    spots, spot_dist = _spots(assembly, clearance, clearance + ring + 250.0) if v2 else (None, None)
    tries_left, slot = (int(ccfg.get("replacements", 4)) if v2 else 0), 0
    replacements = tries_left
    max_same = int(ccfg.get("max_same", 0)) if v2 else 0
    same: dict = {}                   # max_same: how many of each object lie there already ...
    gave_up: set = set()              # ... and the models that found no place in this scene
    extra = 60 if max_same else 0     # objects tried beyond the drawn slots while fewer than count[0] lie there
    while slot < n or (len(items) < int(ccfg["count"][0]) and extra > 0):
        extra -= slot >= n
        if max_same:
            used = {a for a, c in same.items() if c >= max_same} | gave_up
            models_left = any(a["asset_id"] not in used for a in (clutter_assets or {}).get("assets", []))
            wk = np.array([wi if (models_left if k == "model" else same.get(k, 0) < max_same) else 0.0 for k, wi in zip(kinds, w)])
            if wk.sum() <= 0.0:       # nothing left that may be added
                break
            kind = kinds[int(rng.choice(len(kinds), p=wk / wk.sum()))]
            obj = draw_object(rng, kind, ccfg, clutter_assets, render_assets, mats, used)
        else:
            kind = kinds[int(rng.choice(len(kinds), p=w))]
            obj = draw_object(rng, kind, ccfg, clutter_assets, render_assets, mats, used)
            if kind == "model":
                used.add(obj.record["asset_id"])
        radius = float(np.linalg.norm(obj.hull_rest[:, :2], axis=1).max())
        reach = clearance + ring + radius
        lo, hi = assembly.min(0) - reach, assembly.max(0) + reach
        why = "no free spot"
        if v2:                        # where its centre can be at all: in reach of the ring, room for its inscribed circle
            rest = hull2d(obj.hull_rest[:, :2])
            r_in = float(_point_segment_distance(np.zeros((1, 2)), rest, np.roll(rest, -1, axis=0)).min())
            can = (spot_dist >= clearance + r_in) & (spot_dist <= clearance + ring + radius)
            if free_at is not None:
                idx = np.flatnonzero(can); can[idx] = free_at(spots[idx], r_in + gap - 0.71 * SPOT_MM)
            can = np.flatnonzero(can)
        for attempt in range(1, (int(ccfg["max_attempts"]) if not v2 or len(can) else 0) + 1):
            if v2:
                yaw = _u(rng, (0.0, 360.0)); at = spots[can[int(rng.integers(len(can)))]]
                x, y = at + rng.uniform(-0.5, 0.5, 2) * SPOT_MM
            else:
                yaw = _u(rng, (0.0, 360.0)); x = _u(rng, (lo[0], hi[0])); y = _u(rng, (lo[1], hi[1]))
            Tp = np.eye(4); Tp[:3, :3] = _rot_z(yaw); Tp[:3, 3] = [x, y, z0]
            hull_w = obj.hull_rest @ Tp[:3, :3].T + Tp[:3, 3]
            fp = hull2d(hull_w[:, :2])
            dist = polygon_distance(fp, assembly)
            if not clearance <= dist <= clearance + ring:
                why = "ring"; continue
            if any(polygon_distance(fp, it.footprint) < gap for it in items):
                why = "overlaps clutter"; continue
            if free_at is not None:
                probe = footprint_probe(fp) if v2 else np.concatenate(
                    [fp, 0.5 * (fp + np.roll(fp, 1, axis=0)), fp.mean(0)[None], 0.5 * (fp + fp.mean(0))])
                if not free_at(probe, gap).all():
                    why = "on the surface's own objects"; continue
            eq = ConvexHull(hull_w).equations
            if len(cams) and (cams @ eq[:, :3].T + eq[:, 3]).max(1).min() < margin:
                why = "camera"; continue
            if ray_hits_hull(*prot, eq).any():
                why = "hides view 0"; continue
            new_hidden, ok = [], True
            for pv in per_view:
                hid = pv["hidden"] | ray_hits_hull(*pv["rays"], eq) if len(pv["hidden"]) else pv["hidden"]
                if len(hid) and hid.mean() > max_hidden:
                    ok = False; break
                new_hidden.append(hid)
            if not ok:
                why = "hides a drawn view's seam"; continue
            for pv, hid in zip(per_view, new_hidden):
                pv["hidden"] = hid
            T_wm = Tp @ obj.T_rest
            item = ClutterItem(len(items) + 1, kind, {}, _posed(obj, T_wm), T_wm, eq, fp)
            item.record = {"instance": item.instance, "kind": kind, **obj.record, "yaw_deg": yaw, "xy_mm": [x, y],
                           "z_mm": z0, "T_world_model": T_wm.tolist(), "footprint_distance_mm": dist,
                           "attempts": attempt, "n_triangles": int(len(item.occluder_mesh.faces))}
            items.append(item)
            slot += 1; tries_left = replacements
            what = obj.record["asset_id"] if kind == "model" else kind
            same[what] = same.get(what, 0) + 1
            break
        else:
            rec["skipped"].append({"kind": kind, **obj.record, "reason": why})
            if kind == "model":
                gave_up.add(obj.record["asset_id"])
            if tries_left > 0:        # clutter-0.2: another object for the same slot
                tries_left -= 1
            else:
                slot += 1; tries_left = replacements
    rec["placed"] = [it.record for it in items]
    rec["seam_hidden_fraction_hull"] = {str(pv["view"]): float(pv["hidden"].mean()) if len(pv["hidden"]) else 0.0
                                        for pv in per_view}
    return items, rec
