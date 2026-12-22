"""Tier-2 clutter option (`clutter-0.1`) - pure, no renderer.

Claims: the glTF reader converts units, axes, texture coordinates and node transforms, and
refuses what it cannot read; the resting poses are the quasi-static drop model (exact on a
box); the convex-hull ray test agrees with the exact triangle cast; the polygon distance is
right; procedural offcuts are closed solids of the right volume; a clutter config extends
its base without moving the base's render_id, and the base render_id is what the base draws
use; placement obeys every rule (ring, gaps, resting on the bench, nothing hidden in view 0,
seam budget in drawn views) and is reproducible; clutter hides seam points in the masks; and
`mask_clutter.png` is hashed when present without changing the hash of a render without it.
"""

from __future__ import annotations

import json
import pathlib
import sys

import numpy as np
import pytest
import trimesh

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.camera import look_at  # noqa: E402
from weldgen.geom import Slab  # noqa: E402
from weldgen.render.clutter import (ClutterItem, circle_outline, convex_overlap, hull2d, place_clutter,  # noqa: E402
                                    footprint_probe, polygon_distance, prism_mesh, ray_hits_hull, ring_mesh, rounded_rect_outline)
from weldgen.render.config import base_config, hashable_config, load_render_config, render_id  # noqa: E402
from weldgen.render.draws import draw_views, render_rng  # noqa: E402
from weldgen.render.gltf import node_matrix, read_gltf  # noqa: E402
from weldgen.render.masks import seam_and_tack_masks  # noqa: E402
from weldgen.render.poses import stable_poses  # noqa: E402
from weldgen.render.writer import (existing_render_id, read_view, render_hash, verify_render, write_render,  # noqa: E402
                                   write_view)
from weldgen.visibility import occluded, ray_hits_mesh  # noqa: E402

W, H, F = 320, 180, 240.0
K = [[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]]

CLUTTER = {"rule": "clutter-0.1", "probability": 1.0, "count": [6, 6],
           "kinds": {"model": 0.0, "offcut_plate": 0.4, "offcut_pipe": 0.3, "offcut_box": 0.2, "magnet": 0.1},
           "clearance_mm": 25.0, "ring_mm": 250.0, "gap_mm": 5.0, "camera_margin_mm": 50.0, "max_attempts": 60,
           "max_seam_occluded_fraction": 0.5, "view0_points": 4000,
           "offcut_plate": {"length_mm": [40.0, 250.0], "width_mm": [25.0, 150.0], "t_mm": [2.0, 12.0]},
           "offcut_pipe": {"d_outer_mm": [21.3, 114.3], "wall_mm": [2.0, 6.3], "length_mm": [30.0, 220.0]},
           "offcut_box": {"side_mm": [30.0, 120.0], "aspect": [1.0, 2.0], "wall_mm": [2.0, 6.3], "length_mm": [40.0, 220.0]},
           "magnet": {"scale": [0.7, 1.3], "thickness_mm": [15.0, 25.0]}}
MATS = {"alloys": ["mild_steel", "aluminium"], "surface_conditions": ["ground", "rusted"]}


# ------------------------------------------------------------------ glTF reader

def _write_gltf(d: pathlib.Path, node: dict, material_ext: dict | None = None) -> pathlib.Path:
    pos = (np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], np.float32) * 0.1)
    nrm = np.tile(np.array([0, 0, 1], np.float32), (4, 1))
    uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
    idx = np.array([0, 1, 2, 0, 2, 3], np.uint16)
    blobs = [pos.tobytes(), nrm.tobytes(), uv.tobytes(), idx.tobytes()]
    offs = np.cumsum([0] + [len(b) for b in blobs])
    (d / "b.bin").write_bytes(b"".join(blobs))
    mat = {"name": "m", "pbrMetallicRoughness": {"baseColorFactor": [1, 0, 0, 1], "metallicFactor": 0.0, "roughnessFactor": 0.5},
           "doubleSided": True}
    if material_ext:
        mat["extensions"] = material_ext
    g = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{**node, "mesh": 0}],
         "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2}, "indices": 3, "material": 0}]}],
         "materials": [mat],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3"},
                       {"bufferView": 1, "componentType": 5126, "count": 4, "type": "VEC3"},
                       {"bufferView": 2, "componentType": 5126, "count": 4, "type": "VEC2"},
                       {"bufferView": 3, "componentType": 5123, "count": 6, "type": "SCALAR"}],
         "bufferViews": [{"buffer": 0, "byteOffset": int(offs[i]), "byteLength": len(blobs[i])} for i in range(4)],
         "buffers": [{"uri": "b.bin", "byteLength": int(offs[-1])}]}
    p = d / "m.gltf"; p.write_text(json.dumps(g))
    return p


def test_gltf_reader_converts_units_axes_uv_and_node_transforms(tmp_path):
    (g,) = read_gltf(_write_gltf(tmp_path, {"translation": [0.0, 0.5, 0.0]}))
    # glTF (x, y, z) metres, +Y up  ->  weldgen 1000 * (x, -z, y), +Z up
    assert np.allclose(g["vertices"][2], [100.0, 0.0, 600.0])
    assert np.allclose(g["normals"], [0.0, -1.0, 0.0])
    assert np.allclose(g["uv"][2], [1.0, 0.0]) and np.allclose(g["uv"][0], [0.0, 1.0])     # st = (u, 1 - v)
    assert g["faces"].tolist() == [[0, 1, 2], [0, 2, 3]]
    assert g["material"]["double_sided"] and g["material"]["roughness_factor"] == 0.5


def test_gltf_node_rotation_and_a_mirroring_scale_keep_outward_winding(tmp_path):
    q = [0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)]                           # 90 deg about glTF z
    assert np.allclose(node_matrix({"rotation": q})[:3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    (g,) = read_gltf(_write_gltf(tmp_path, {"scale": [-1.0, 1.0, 1.0]}))
    n_face = np.cross(*(g["vertices"][g["faces"][0][1:]] - g["vertices"][g["faces"][0][0]]))
    assert np.dot(n_face, g["normals"][0]) > 0, "a mirroring node must flip the winding with the normals"


def test_gltf_reader_ignores_only_the_specular_extensions(tmp_path):
    (g,) = read_gltf(_write_gltf(tmp_path, {}, {"KHR_materials_ior": {"ior": 1.5}}))
    assert g["material"]["ignored_extensions"] == ["KHR_materials_ior"]
    with pytest.raises(ValueError, match="KHR_materials_transmission"):
        read_gltf(_write_gltf(tmp_path, {}, {"KHR_materials_transmission": {}}))


# ------------------------------------------------------------------ resting poses

def _rect_solid_angle_share(a, b, d):
    return 4 * np.arcsin(a * b / np.sqrt((a * a + d * d) * (b * b + d * d))) / (4 * np.pi)


def test_resting_poses_of_a_box_are_its_faces_by_solid_angle():
    box = np.array([[x, y, z] for x in (0, 100) for y in (0, 60) for z in (0, 20)], float)
    P = stable_poses(box)
    assert len(P) == 6 and abs(sum(p["probability"] for p in P) - 1.0) < 1e-12
    share = {20.0: _rect_solid_angle_share(50, 30, 10), 60.0: _rect_solid_angle_share(50, 10, 30),
             100.0: _rect_solid_angle_share(30, 10, 50)}
    for p in P:
        assert abs(p["probability"] - share[round(p["height_mm"], 6)]) < 1e-9
        T = np.asarray(p["T"]); q = box @ T[:3, :3].T + T[:3, 3]
        assert abs(q[:, 2].min()) < 1e-9 and np.allclose((q[:, :2].min(0) + q[:, :2].max(0)) / 2, 0.0, atol=1e-9)
        assert np.allclose(T[:3, :3] @ np.asarray(p["normal"]), [0, 0, -1])


def test_an_unstable_facet_hands_its_share_to_where_it_topples():
    # a lopsided prism: the steep end face cannot hold the centre of mass
    tri = np.array([[0, 0], [100, 0], [0, 30.0]])
    pts = np.vstack([np.c_[tri, np.zeros(3)], np.c_[tri, np.full(3, 10.0)]])[:, [0, 2, 1]]   # standing in x-z
    P = stable_poses(pts)
    assert abs(sum(p["probability"] for p in P) - 1.0) < 1e-12
    com = pts.mean(0)
    for p in P:            # every pose that survives holds the centre of mass over its facet
        T = np.asarray(p["T"]); q = pts @ T[:3, :3].T + T[:3, 3]; c = T[:3, :3] @ com + T[:3, 3]
        base = q[np.abs(q[:, 2]) < 1e-6][:, :2]
        assert len(base) >= 3 and polygon_distance(hull2d(base), c[None, :2].repeat(3, 0)) == 0.0


# ------------------------------------------------------------------ ray tests and polygons

def test_hull_ray_test_agrees_with_the_exact_triangle_cast():
    m = trimesh.creation.box(extents=(80.0, 50.0, 30.0)); m.apply_translation([10.0, -5.0, 15.0])
    from scipy.spatial import ConvexHull
    eq = ConvexHull(m.vertices).equations
    rng = np.random.default_rng(3)
    o = rng.uniform(-150, 150, (4000, 3)); e = rng.uniform(-150, 150, (4000, 3))
    v = e - o; t = np.linalg.norm(v, axis=1); d = v / t[:, None]
    a = ray_hits_hull(o, d, t, eq, t_min=0.0)
    b = ray_hits_mesh(o, d, t, m, t_min_mm=0.0, entering_only=False)
    starts_inside = (o @ eq[:, :3].T + eq[:, 3]).max(1) < 0
    assert np.array_equal(a[~starts_inside], b[~starts_inside])
    assert a.sum() > 200, "the test must exercise hits, not only misses"


def test_any_crossing_sees_an_open_surface_from_both_sides():
    quad = trimesh.Trimesh(vertices=[[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]], faces=[[0, 1, 2], [0, 2, 3]], process=False)
    o = np.array([[50.0, 50.0, -50.0], [50.0, 50.0, 50.0]]); d = np.array([[0, 0, 1.0], [0, 0, -1.0]]); t = np.array([100.0, 100.0])
    assert ray_hits_mesh(o, d, t, quad, entering_only=False).tolist() == [True, True]


def test_polygon_distance_matches_brute_force():
    rng = np.random.default_rng(7)
    for _ in range(40):
        P = hull2d(rng.normal(0, 30, (12, 2)))
        Q = hull2d(rng.normal(0, 30, (12, 2)) + rng.uniform(-120, 120, 2))
        def dense(poly):
            e = np.roll(poly, -1, 0) - poly
            return np.concatenate([poly + s * e for s in np.linspace(0, 1, 400)])
        brute = np.min(np.linalg.norm(dense(P)[:, None] - dense(Q)[None], axis=2))
        d = polygon_distance(P, Q)
        if convex_overlap(P, Q):
            assert d == 0.0
        else:
            assert abs(d - brute) < 0.05 and d > 0


def test_offcuts_are_closed_solids_of_the_right_volume():
    V, Fc = ring_mesh(circle_outline(30.0, 96), circle_outline(25.0, 96), 120.0)
    m = trimesh.Trimesh(V, Fc, process=False)
    assert m.is_watertight and m.is_winding_consistent and m.volume > 0
    assert abs(m.volume - np.pi * (30 ** 2 - 25 ** 2) * 120) / m.volume < 2e-3
    O, I = rounded_rect_outline(80, 50, 8), rounded_rect_outline(72, 42, 4)
    m = trimesh.Trimesh(*ring_mesh(O, I, 100.0), process=False)
    area = lambda r, w, h: w * h - (4 - np.pi) * r * r                                         # noqa: E731
    assert m.is_watertight and abs(m.volume - (area(8, 80, 50) - area(4, 72, 42)) * 100) / m.volume < 5e-3
    m = trimesh.Trimesh(*prism_mesh([[0, 0], [110, 0], [110, 20], [55, 75], [0, 20]], 20.0), process=False)
    assert m.is_watertight and m.volume > 0 and abs(m.volume - (110 * 20 + 0.5 * 110 * 55) * 20) < 1e-6


# ------------------------------------------------------------------ config

def test_clutter_config_extends_lab_v1_and_strips_back_to_it():
    plain = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")
    cl = load_render_config(ROOT / "configs" / "render" / "lab_v1_clutter.yaml")
    bg = {"set_hash": "abc", "_panoramas": []}
    assert "extends" not in cl and cl["clutter"]["rule"] == "clutter-0.1"
    assert render_id(base_config(cl), bg) == render_id(plain, bg), "the base of a clutter config IS lab_v1"
    assert render_id(cl, bg) != render_id(plain, bg)
    ca = {"set_hash": "s1", "version": "v"}
    assert render_id(cl, bg, None, ca) != render_id(cl, bg, None, {**ca, "set_hash": "s2"})
    moved = json.loads(json.dumps(cl)); moved["clutter"]["assets_manifest"] = "/elsewhere/manifest.json"
    assert render_id(moved, bg, None, ca) == render_id(cl, bg, None, ca), "paths must not enter the id"
    assert "assets_manifest" not in hashable_config(cl, bg, None, ca)["clutter"]


# ------------------------------------------------------------------ placement

def _scene():
    """A 300 x 200 x 10 plate on the bench with a weldable seam along its top edge, a
    tier-1 cloud on its top face, and a downward camera."""
    slab = Slab("A", "workpiece", 0, (300.0, 200.0, 10.0), np.eye(4))
    T = look_at(np.array([0.0, -420.0, 520.0]), np.array([0.0, 0.0, 5.0]))
    n = 801
    pts = np.column_stack([np.linspace(-140, 140, n), np.full(n, 100.0), np.full(n, 5.0)])
    seams = {"seam_0": pts, "seam_0_s": np.linspace(0, 280, n), "seam_0_approach": np.tile([0.0, 1.0, 1.0] / np.sqrt(2), (n, 1))}
    g = np.random.default_rng(1)
    xyz = np.column_stack([g.uniform(-150, 150, 6000), g.uniform(-100, 100, 6000), np.full(6000, 5.0)])
    cloud = {"xyz": xyz, "normals": np.tile([0.0, 0.0, 1.0], (6000, 1)), "visible_from_cam": np.ones(6000, bool),
             "object_id": np.zeros(6000, int)}
    scene = {"scene_id": "deadbeef-0000000002", "camera": {"K": K, "T_world_cam": T.tolist(), "width": W, "height": H},
             "objects": [{"id": "A", "role": "workpiece", "object_id": 0, "dims_mm": [300.0, 200.0, 10.0],
                          "T_world_part": np.eye(4).tolist()}],
             "seams": [{"id": 0, "weldable": True, "matches_joint_type": True, "length_mm": 280.0, "closed": False}],
             "tacks": {"seam_id": [], "arclength_mm": [], "tack_length_mm": []}, "noise_model": {"min_z_mm": 50.0}}
    prim = {0: (pts, seams["seam_0_approach"])}
    return scene, seams, prim, [slab], cloud


PINNED_01 = [
    ('offcut_plate', 351.899, [-475.461, -5.572], 3),
    ('offcut_plate', 50.6, [-354.198, 150.695], 1),
    ('offcut_plate', 177.176, [347.999, -184.798], 1),
    ('offcut_box', 180.171, [253.081, 122.717], 1),
    ('offcut_plate', 227.329, [-389.485, -313.362], 6),
    ('offcut_plate', 116.484, [428.413, 37.307], 1),
]
CLUTTER2 = {**CLUTTER, "rule": "clutter-0.2", "replacements": 4}


def _place(seed="r1", clutter=CLUTTER, free_at=None):
    cfg = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")
    scene, seams, prim, parts, cloud = _scene()
    meshes = [p.mesh() for p in parts]
    views = draw_views(render_rng(scene["scene_id"], "base"), cfg, scene, prim, parts, n_views=4)
    items, rec = place_clutter(render_rng(scene["scene_id"], seed), clutter, scene, parts, meshes, views, cloud, prim,
                               None, None, MATS, free_at=free_at)
    return items, rec, scene, seams, prim, parts, meshes, views, cloud


@pytest.mark.parametrize("clutter", [CLUTTER, CLUTTER2], ids=["0.1", "0.2"])
def test_placement_obeys_every_rule_and_is_reproducible(clutter):
    items, rec, scene, seams, prim, parts, meshes, views, cloud = _place(clutter=clutter)
    items2, rec2, *_ = _place(clutter=clutter)
    assert json.dumps(rec, sort_keys=True) == json.dumps(rec2, sort_keys=True)
    assert json.dumps(rec, sort_keys=True) != json.dumps(_place("r2", clutter)[1], sort_keys=True)
    assert rec["rule"] == clutter["rule"] and rec["present"] and rec["n_drawn"] == 6
    if clutter is CLUTTER:
        assert len(items) >= 4 and len(items) + len(rec["skipped"]) == 6
    else:
        assert len(items) == 6, "an open bench has room for every drawn object"
    assembly = hull2d(np.concatenate([m.vertices[:, :2] for m in meshes]))
    z_table = min(m.vertices[:, 2].min() for m in meshes)                 # the plate is centred: -5 mm
    for it in items:
        V = it.occluder_mesh.vertices
        assert abs(V[:, 2].min() - z_table) < 1e-6, "rests on the bench"
        d = polygon_distance(hull2d(V[:, :2]), assembly)
        assert 25.0 - 1e-6 <= d <= 275.0 + 1e-6
        for jt in items:
            if jt.instance < it.instance:
                assert polygon_distance(hull2d(V[:, :2]), hull2d(jt.occluder_mesh.vertices[:, :2])) >= 5.0 - 1e-6
    T0 = np.asarray(scene["camera"]["T_world_cam"], float)
    hid = occluded(cloud["xyz"], T0[:3, 3], items, cloud["normals"])
    assert not hid.any(), "no tier-1-visible point may be hidden in view 0"
    for v in views[1:]:
        if v["view_kind"] != "drawn":
            continue
        _, _, st = seam_and_tack_masks(scene, seams, parts, K, v["T_world_cam"], W, H, 2.0, 3.0, occluders=items)
        if st["seam_points_visible_without_clutter"]:
            assert st["seam_points_hidden_by_clutter"] / st["seam_points_visible_without_clutter"] <= 0.5 + 1e-9
    json.dumps(rec)


def test_the_first_rule_still_draws_what_it_drew():
    """`clutter-0.1` renders exist: its draws are pinned (recorded before clutter-0.2 was added)."""
    _, rec, *_ = _place()
    got = [(p["kind"], round(p["yaw_deg"], 3), [round(v, 3) for v in p["xy_mm"]], p["attempts"]) for p in rec["placed"]]
    assert got == PINNED_01


def test_an_object_never_stands_on_what_lies_on_the_table():
    """The table of a reconstructed surface: free only in a strip, with a 12 mm pen lying across it.
    clutter-0.2 checks the whole footprint, and fills the drawn count from what is free."""
    def free_at(xy, margin=0.0):
        xy = np.asarray(xy, float)
        strip = (np.abs(xy[:, 0]) < 400.0 - margin) & (np.abs(xy[:, 1]) < 420.0 - margin)
        return strip & (np.abs(xy[:, 0] - 230.0) > 6.0 + margin)
    n1 = n2 = 0
    for seed in ("a", "b", "c", "d"):
        n1 += len(_place(seed, CLUTTER, free_at)[0])
        items = _place(seed, CLUTTER2, free_at)[0]; n2 += len(items)
        for it in items:
            assert free_at(footprint_probe(it.footprint, 2.0), 3.0).all(), "stands on the pen or off the table"
    assert n2 > n1 and n2 >= 20


def _models(n=3):
    """A small CC0 stand-in set: `n` boxes with one resting pose each."""
    return {"assets": [{"asset_id": f"m{k}", "category": "tool", "license": "CC0", "dims_mm": [60, 30, 20],
                        "poses": [{"probability": 1.0, "T": np.eye(4).tolist()}]} for k in range(n)]}


def test_at_most_two_of_the_same_and_never_a_touch(monkeypatch):
    """4 to 12 objects, at most two of one model and of each procedural kind, none nearer to the
    assembly than the clearance - measured on the meshes that are rendered, not on the record."""
    import collections

    from weldgen.render import clutter as C
    V, F = prism_mesh([[-30, -15], [30, -15], [30, 15], [-30, 15]], 20.0)
    monkeypatch.setattr(C, "_model_groups", lambda ca, a: [{"vertices": V, "faces": F, "normals": None, "uv": None, "shader": {}}])
    cfg = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml"); scene, _, prim, parts, cloud = _scene()
    meshes = [p.mesh() for p in parts]; views = draw_views(render_rng(scene["scene_id"], "base"), cfg, scene, prim, parts, n_views=3)
    assembly = hull2d(np.concatenate([m.vertices[:, :2] for m in meshes])); counts = []
    cc = {**CLUTTER2, "count": [4, 12], "max_same": 2, "kinds": {"model": 0.6, "offcut_plate": 0.14, "offcut_pipe": 0.1, "offcut_box": 0.08, "magnet": 0.08}}
    for k in range(12):
        items, rec = place_clutter(render_rng("s", f"k{k}"), cc, scene, parts, meshes, views, cloud, prim, _models(), None, MATS)
        c = collections.Counter(p.get("asset_id", p["kind"]) for p in rec["placed"]); counts.append(len(items))
        assert max(c.values()) <= 2 and 4 <= len(items) <= 12
        assert min(polygon_distance(hull2d(it.occluder_mesh.vertices[:, :2]), assembly) for it in items) >= 25.0 - 1e-6
    assert max(counts) > 8 and len(set(counts)) > 3
    # a table with little room still gets its four
    small = lambda xy, margin=0.0: (np.abs(np.asarray(xy)[:, 0]) < 330.0 - margin) & (np.abs(np.asarray(xy)[:, 1]) < 230.0 - margin)   # noqa: E731
    for k in range(4):
        items, _ = place_clutter(render_rng("s", f"t{k}"), cc, scene, parts, meshes, views, cloud, prim, _models(), None, MATS, free_at=small)
        assert len(items) >= 4


def test_a_misspelled_kind_or_rule_is_an_error():
    with pytest.raises(ValueError, match="offcut_pip"):
        _place(clutter={**CLUTTER2, "kinds": {"offcut_pip": 1.0, "magnet": 1.0}})
    with pytest.raises(ValueError, match="clutter-9"):
        _place(clutter={**CLUTTER2, "rule": "clutter-9"})


def test_clutter_hides_seam_points_in_the_masks():
    scene, seams, prim, parts, cloud = _scene()
    T = np.asarray(scene["camera"]["T_world_cam"], float)
    V, Fc = prism_mesh([[-40, 80], [40, 80], [40, 160], [-40, 160]], 150.0)       # a block over the seam's middle
    from scipy.spatial import ConvexHull
    item = ClutterItem(1, "offcut_plate", {}, [{"vertices": V, "faces": Fc, "normals": None, "uv": None, "shader": {}}],
                       np.eye(4), ConvexHull(V).equations, hull2d(V[:, :2]))
    ms0, _, st0 = seam_and_tack_masks(scene, seams, parts, K, T, W, H, 2.0, 3.0)
    ms1, _, st1 = seam_and_tack_masks(scene, seams, parts, K, T, W, H, 2.0, 3.0, occluders=[item])
    assert st1["seam_points_hidden_by_clutter"] > 0 and (ms1 > 0).sum() < (ms0 > 0).sum()
    assert "seam_points_hidden_by_clutter" not in st0, "without clutter the stats are as before"


@pytest.mark.skipif(not (ROOT / "out" / "clutter_assets" / "manifest.json").exists(), reason="clutter models not fetched")
def test_fetched_models_rest_on_their_poses():
    m = json.loads((ROOT / "out" / "clutter_assets" / "manifest.json").read_text())
    assert m["assets"] and not m["skipped"] and all(a["license"] == "CC0 1.0" for a in m["assets"])
    for a in m["assets"]:
        z = np.load(ROOT / "out" / "clutter_assets" / a["dir"] / a["geometry"])
        V = np.concatenate([z[k] for k in z.files if k.startswith("vertices")])
        assert abs(sum(p["probability"] for p in a["poses"]) - 1.0) < 1e-6
        for p in a["poses"]:
            T = np.asarray(p["T"]); q = V @ T[:3, :3].T + T[:3, 3]
            assert abs(q[:, 2].min()) < 1e-3 and abs(q[:, 2].max() - p["height_mm"]) < 1e-2


# ------------------------------------------------------------------ writer

def test_mask_clutter_is_hashed_when_present_and_changes_nothing_when_absent(tmp_path):
    rgb = np.zeros((H, W, 3), np.uint8); depth = np.full((H, W), 400.0); valid = np.ones((H, W), bool)
    z = np.zeros((H, W), np.uint8); mo = np.full((H, W), 254, np.uint8)
    mc = np.zeros((H, W), np.uint8); mc[10:20, 10:30] = 3
    e0 = write_view(tmp_path / "a" / "views" / "0", rgb, depth, valid, z, z, mo, {"view": 0})
    e1 = write_view(tmp_path / "b" / "views" / "0", rgb, depth, valid, z, z, mo, {"view": 0}, mask_clutter=mc)
    assert "mask_clutter" not in e0["hashed"] and "mask_clutter.png" not in e0["files"]
    assert e1["files"][-1] == "mask_clutter.png" and set(e1["hashed"]) - set(e0["hashed"]) == {"mask_clutter"}
    old = __import__("hashlib").sha256(json.dumps({}, sort_keys=True, separators=(",", ":")).encode())
    for name in ("depth", "depth_valid", "mask_seam", "mask_tack", "mask_object"):
        old.update(f"0:{name}:".encode()); old.update(e0["hashed"][name].encode())
    from weldgen.hashing import canonical_json
    assert canonical_json({}) == json.dumps({}, sort_keys=True, separators=(",", ":"))
    assert render_hash([e0], {}) == old.hexdigest(), "a render without clutter hashes as before"
    assert render_hash([e1], {}) != render_hash([e0], {})
    for sub, e in (("a", e0), ("b", e1)):
        write_render(tmp_path / sub, {"render_id": "00000000", "scene_id": "x"}, [e], {})
        assert verify_render(tmp_path / sub)[0]
    assert np.array_equal(read_view(tmp_path / "b" / "views" / "0")["mask_clutter"], mc)
    mc[0, 0] = 1
    from PIL import Image
    Image.fromarray(mc).save(tmp_path / "b" / "views" / "0" / "mask_clutter.png")
    assert not verify_render(tmp_path / "b")[0], "a changed clutter mask fails verification"


def test_a_scene_folder_says_which_render_it_holds(tmp_path):
    assert existing_render_id(tmp_path) is None
    write_render(tmp_path, {"render_id": "b1cec5a0", "scene_id": "x"}, [], {})
    assert existing_render_id(tmp_path) == "b1cec5a0", "render_tier2 skips it under another render_id unless --overwrite"
