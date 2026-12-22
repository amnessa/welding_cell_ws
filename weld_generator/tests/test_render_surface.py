"""Tier-2 surface option (`surface-0.2`) - pure, no renderer, synthetic surfaces.

Claims: the height-field ray march hits what a ray passes under and nothing else; a footprint
is only offered spots where all of it, grown by the clearance, lies on free table - and the
spots depend on the yaw; a surface config extends lab_v1 without moving lab_v1's render_id,
which still seeds cameras and materials; placement obeys every rule (footprint on free table,
no camera in the surface, nothing hidden in view 0, the seam budget in drawn views) and is
reproducible; the surface's objects hide seam points in the masks; and clutter added on a
surface stays off the surface's own objects.
"""

from __future__ import annotations

import json
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.render.clutter import _rays, _rot_z, hull2d, place_clutter  # noqa: E402
from weldgen.render.config import base_config, load_render_config, render_id  # noqa: E402
from weldgen.render.draws import draw_views, render_rng  # noqa: E402
from weldgen.render.masks import seam_and_tack_masks  # noqa: E402
from weldgen.render.surface import Surface, SurfaceItem, _coarse, heightfield_hits, place_surface  # noqa: E402
from weldgen.render import surface as surface_mod  # noqa: E402

from test_render_clutter import CLUTTER, MATS, K, W, H, _scene  # noqa: E402

SCFG = {"rule": "surface-0.2", "clearance_mm": 15.0, "flat_mm": 5.0, "camera_margin_mm": 50.0, "max_attempts": 80,
        "max_seam_occluded_fraction": 0.5, "view0_points": 4000, "roughness": [0.6, 0.9]}


def _surface(blocks, size=(1600.0, 1200.0), cell=2.0, name="synthetic") -> Surface:
    """A flat table of `size` mm with rectangular blocks (x0, x1, y0, y1, height) standing on it."""
    Wg, Hg = int(size[0] / cell), int(size[1] / cell)
    h = np.zeros((Hg, Wg))
    x = -size[0] / 2 + cell * (np.arange(Wg) + 0.5); y = -size[1] / 2 + cell * (np.arange(Hg) + 0.5)
    for x0, x1, y0, y1, hh in blocks:
        h[np.ix_((y >= y0) & (y < y1), (x >= x0) & (x < x1))] = hh
    valid = np.ones_like(h, bool)
    return Surface(name, np.zeros((3, 3)), np.zeros((1, 3), int), np.zeros((3, 2)), h, valid & (h <= 5.0), valid,
                   (-size[0] / 2, size[0] / 2, -size[1] / 2, size[1] / 2), cell, "none.png")


def _manifest(surfaces):
    surface_mod._CACHE.clear()
    for s in surfaces:
        surface_mod._CACHE[("mem", s.name)] = s
    return {"_dir": "mem", "set_hash": "test", "surfaces": [{"name": s.name, "sha256": {"surface.npz": "0"}} for s in surfaces]}


# ------------------------------------------------------------------ the ray march

def test_the_ray_march_hits_what_a_ray_passes_under_and_nothing_else():
    s = _surface([(100.0, 200.0, -50.0, 50.0, 80.0)])                    # an 80 mm block east of the origin
    hc, step = _coarse(s, 5.0); x0, _, y0, _ = s.bounds; T = np.eye(4)
    o = np.array([[0.0, 0.0, 10.0]] * 5 + [[150.0, 0.0, 90.0]])
    d = np.array([[1.0, 0.0, 0.0],            # straight into the block's side
                  [1.0, 0.0, 1.0],            # climbs 100 mm by x = 100: over it
                  [1.0, 0.0, 0.3],            # at x = 100 it is at z = 40: into it
                  [-1.0, 0.0, 0.0],           # away from it
                  [0.0, 1.0, 0.0],            # past it
                  [0.0, 0.0, 1.0]])           # starts above the block
    d = d / np.linalg.norm(d, axis=1)[:, None]
    hit = heightfield_hits(hc, step, x0, y0, T, o, d, np.full(6, 600.0))
    assert hit.tolist() == [True, False, True, False, False, False]
    assert not heightfield_hits(hc, step, x0, y0, T, o[:1], d[:1], np.array([60.0])).any(), "a ray that ends before the block"
    # the surface moved and turned: the same rays in its frame give the same answer
    T2 = np.eye(4); T2[:3, :3] = _rot_z(40.0); T2[:3, 3] = [300.0, -120.0, 25.0]
    hit2 = heightfield_hits(hc, step, x0, y0, T2, o @ T2[:3, :3].T + T2[:3, 3], d @ T2[:3, :3].T, np.full(6, 600.0))
    assert hit2.tolist() == hit.tolist()


# ------------------------------------------------------------------ where a footprint fits

def test_bare_table_hides_nothing_even_from_a_point_just_under_its_top():
    """The bottom seam line of a bent butt lies 1-2 mm under the lowest plate edge (surface-0.2: until
    2026-12-22 the bare table "hid" it everywhere and about 1 % of train_v1 found no place)."""
    s = _surface([(100.0, 200.0, -50.0, 50.0, 80.0)]); hc, step = _coarse(s, 5.0); x0, _, y0, _ = s.bounds
    o = np.array([[0.0, 0.0, -1.5], [0.0, 0.0, -1.5]]); d = np.array([[0.1, 0.0, 1.0], [1.0, 0.0, 0.2]])
    d /= np.linalg.norm(d, axis=1)[:, None]
    assert heightfield_hits(hc, step, x0, y0, np.eye(4), o, d, np.full(2, 700.0)).tolist() == [False, True]


def test_a_camera_may_come_nearer_to_bare_table_than_to_an_object():
    scene, seams, prim, parts, cloud = _scene(); meshes = [p.mesh() for p in parts]
    z0 = min(m.vertices[:, 2].min() for m in meshes)
    T = np.eye(4); T[:3, 3] = [0.0, -260.0, z0 + 25.0]                     # 25 mm over the table, beside the part
    views = [{"view": 0, "view_kind": "tier1", "K": K, "T_world_cam": scene["camera"]["T_world_cam"], "width": W, "height": H},
             {"view": 1, "view_kind": "drawn", "K": K, "T_world_cam": T.tolist(), "width": W, "height": H}]
    def over_table(seed, **kw):
        it = place_surface(render_rng("s", seed), {**SCFG, **kw}, scene, parts, meshes, views, cloud, prim, _manifest([_surface([])]))[0]
        c = np.linalg.inv(it.T_world_surface) @ np.asarray(T)[:, 3]
        return bool(it.surface.height_at(c[None, :2])[1][0])
    seeds = [f"s{k}" for k in range(8)]
    assert not any(over_table(k) for k in seeds), "one margin for everything: only past the table's edge"
    assert all(over_table(k, camera_table_margin_mm=10.0) for k in seeds[:3]) or \
        sum(over_table(k, camera_table_margin_mm=10.0) for k in seeds) >= 4


def _covers_only_free(s: Surface, fp: np.ndarray, spot: np.ndarray, clearance: float) -> bool:
    """Every cell centre inside the footprint grown by the clearance is free (direct test)."""
    x0, _, y0, _ = s.bounds; Hg, Wg = s.free.shape
    x = x0 + s.cell * (np.arange(Wg) + 0.5); y = y0 + s.cell * (np.arange(Hg) + 0.5)
    gx, gy = np.meshgrid(x, y); P = np.column_stack([gx.ravel(), gy.ravel()]) - spot
    e = np.roll(fp, -1, axis=0) - fp; n = np.column_stack([e[:, 1], -e[:, 0]]); n /= np.linalg.norm(n, axis=1)[:, None]
    n[((fp.mean(0)[None] - fp) * n).sum(1) > 0] *= -1.0
    inside = ((P[:, None, :] - fp[None]) * n[None]).sum(-1).max(1) <= clearance
    return bool(s.free.ravel()[inside].all())


def test_a_footprint_is_offered_only_spots_where_all_of_it_is_on_free_table():
    s = _surface([(-100.0, 100.0, -600.0, 150.0, 60.0),                 # a wall with a gap at the top ...
                  (-800.0, -100.0, 380.0, 600.0, 40.0)])                # ... and a block in a corner
    fp = np.array([[-150.0, -40.0], [150.0, -40.0], [150.0, 40.0], [-150.0, 40.0]])   # 300 x 80
    spots = s.spots_for(fp, 15.0)
    assert len(spots) > 100
    g = np.random.default_rng(0)
    for spot in spots[g.choice(len(spots), 40, replace=False)]:
        assert _covers_only_free(s, fp, spot, 15.0)
    # the gap above the wall (y in 150..600, x in -100..100) takes the footprint only along x
    in_gap = lambda sp: sp[(np.abs(sp[:, 0]) < 60.0) & (sp[:, 1] > 150.0)]                                  # noqa: E731
    assert len(in_gap(spots)) > 0
    turned = fp @ _rot_z(90.0)[:2, :2]                                    # 80 x 300, standing up
    sp90 = s.spots_for(turned, 15.0)
    assert all(_covers_only_free(s, turned, spot, 15.0) for spot in sp90[:30])
    assert len(in_gap(sp90)) < len(in_gap(spots)), "the yaw changes where it fits"
    assert len(_surface([(-800.0, 800.0, -600.0, 600.0, 30.0)]).spots_for(fp, 15.0)) == 0, "a full table takes nothing"


# ------------------------------------------------------------------ config and ids

def test_a_surface_config_keeps_the_base_render_id_for_cameras_and_materials():
    bg = {"set_hash": "x", "_panoramas": []}
    plain = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")
    su = load_render_config(ROOT / "configs" / "render" / "lab_v2_surface.yaml")
    sc = load_render_config(ROOT / "configs" / "render" / "lab_v2_surface_clutter.yaml")
    a, b = {"set_hash": "A"}, {"set_hash": "B"}
    assert render_id(base_config(su), bg) == render_id(plain, bg) == render_id(base_config(sc), bg), "the base IS lab_v1"
    assert render_id(su, bg, None, None, a) != render_id(plain, bg)
    assert render_id(su, bg, None, None, a) != render_id(su, bg, None, None, b), "another surface set is another id"
    assert render_id(base_config(sc, ("clutter",)), bg, None, None, a) == render_id(su, bg, None, None, a), \
        "a cluttered surface render places its surface as the plain surface render does"
    moved = json.loads(json.dumps({k: v for k, v in su.items() if not k.startswith("_")}))
    moved["surface"]["surfaces_manifest"] = "/elsewhere/manifest.json"
    assert render_id(moved, bg, None, None, a) == render_id(su, bg, None, None, a), "the manifest's path is not in the id"


# ------------------------------------------------------------------ placement

def _place(surfaces, seed="s1"):
    cfg = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")
    scene, seams, prim, parts, cloud = _scene()
    meshes = [p.mesh() for p in parts]
    views = draw_views(render_rng(scene["scene_id"], "base"), cfg, scene, prim, parts, n_views=4)
    item, rec = place_surface(render_rng(scene["scene_id"], seed), SCFG, scene, parts, meshes, views, cloud, prim,
                              _manifest(surfaces))
    return item, rec, scene, seams, prim, parts, meshes, views, cloud


def _cluttered():
    g = np.random.default_rng(3); blocks = []
    for _ in range(14):
        cx, cy = g.uniform(-700, 700), g.uniform(-500, 500); a, b = g.uniform(30, 90, 2)
        blocks.append((cx - a, cx + a, cy - b, cy + b, float(g.uniform(20, 160))))
    return _surface(blocks)


def test_placement_obeys_every_rule_and_is_reproducible():
    s = _cluttered()
    item, rec, scene, seams, prim, parts, meshes, views, cloud = _place([s])
    assert rec["placed"] and item is not None
    assert json.dumps(rec, sort_keys=True) == json.dumps(_place([s])[1], sort_keys=True)
    assert json.dumps(rec, sort_keys=True) != json.dumps(_place([s], "s2")[1], sort_keys=True)
    T = item.T_world_surface; Ti = np.linalg.inv(T)
    assert abs(T[2, 3] - min(m.vertices[:, 2].min() for m in meshes)) < 1e-9, "the table top is where the assembly rests"
    assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3)) and abs(T[2, 2] - 1.0) < 1e-12, "a turn about z only"
    # the assembly's footprint, in the surface frame, covers free cells only
    fp = hull2d(np.concatenate([m.vertices[:, :2] for m in meshes]))
    fp_s = fp @ Ti[:2, :2].T + Ti[:2, 3]
    assert _covers_only_free(s, fp_s - fp_s.mean(0), fp_s.mean(0), 15.0 - s.cell)
    assert item.free_at(fp, 0.0).all() and not item.free_at(np.array([[1e5, 1e5]])).any()
    # cameras clear of the surface
    for v in views:
        if v["view_kind"] == "undrawable":
            continue
        c = np.asarray(v["T_world_cam"], float)[:3, 3] @ Ti[:3, :3].T + Ti[:3, 3]
        hh, inside = s.height_at(c[None, :2])
        assert not inside[0] or c[2] >= hh[0] + 50.0
    # view 0: nothing tier 1 sees is hidden; drawn views: the seam budget
    T0 = np.asarray(scene["camera"]["T_world_cam"], float)
    assert not item.hides(*_rays(cloud["xyz"], cloud["normals"], T0[:3, 3])).any()
    for v in views[1:]:
        if v["view_kind"] != "drawn":
            continue
        _, _, st0 = seam_and_tack_masks(scene, seams, parts, K, v["T_world_cam"], W, H, 2.0, 3.0)
        _, _, st1 = seam_and_tack_masks(scene, seams, parts, K, v["T_world_cam"], W, H, 2.0, 3.0, surface=item)
        assert "seam_points_hidden_by_surface" not in st0, "without a surface the stats are as before"
        assert st1["seam_points_hidden_by_surface"] <= 0.5 * 801 + 1e-9
    json.dumps(rec)


def test_a_surface_with_no_room_is_passed_over_and_none_at_all_is_reported():
    full = _surface([(-800.0, 800.0, -600.0, 600.0, 30.0)], name="full")
    item, rec, *_ = _place([full])
    assert item is None and not rec["placed"]
    assert rec["tried"][0]["reasons"] == {"no free spot at this yaw": SCFG["max_attempts"]}
    item, rec, *_ = _place([full, _cluttered()])
    assert item is not None and item.name == "synthetic", "the next surface of the set is tried"


def test_the_surface_hides_seam_points_in_the_masks():
    scene, seams, prim, parts, cloud = _scene()
    T = np.asarray(scene["camera"]["T_world_cam"], float)                 # camera at y = -420, z = 520, looking at the seam (y = 100)
    s = _surface([(-40.0, 40.0, -160.0, -80.0, 400.0)])                   # a tall block between the camera and the seam's middle
    hc, step = _coarse(s, 5.0)
    Tws = np.eye(4); Tws[2, 3] = -5.0                                     # the table top under the plate
    item = SurfaceItem("synthetic", {}, Tws, s.vertices, s.faces, s.st, s.texture, hc, step, s)
    ms0, _, _ = seam_and_tack_masks(scene, seams, parts, K, T, W, H, 2.0, 3.0)
    ms1, _, st1 = seam_and_tack_masks(scene, seams, parts, K, T, W, H, 2.0, 3.0, surface=item)
    assert st1["seam_points_hidden_by_surface"] > 0 and (ms1 > 0).sum() < (ms0 > 0).sum()


def test_clutter_on_a_surface_stays_off_the_surfaces_own_objects():
    s = _cluttered()
    item, rec, scene, seams, prim, parts, meshes, views, cloud = _place([s])
    args = (CLUTTER, scene, parts, meshes, views, cloud, prim, None, None, MATS)
    on, rec_on = place_clutter(render_rng(scene["scene_id"], "c1"), *args, free_at=item.free_at)
    assert len(on) >= 2
    for it in on:
        assert item.free_at(it.footprint, CLUTTER["gap_mm"]).all(), "every corner of the footprint is on free table"
    off, _ = place_clutter(render_rng(scene["scene_id"], "c1"), *args)
    assert any(not item.free_at(it.footprint, 0.0).all() for it in off), "without the rule the same draws land on its objects"
