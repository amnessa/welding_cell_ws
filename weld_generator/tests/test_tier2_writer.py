"""Phase 8 M3 - draws, masks, writer, render hash: pure, no renderer.

Claims: the render id is a function of the resolved config and the background set only;
draws are a function of (scene_id, render_id); the seam mask lands on the projected seam
at the physical width and disappears behind an occluder; the writer round-trips every
array within the depth quantum; `render.sha256` is reproducible from the files on disk;
and writing a render never touches the tier-1 files.
"""

from __future__ import annotations

import hashlib
import json
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.camera import look_at, project  # noqa: E402
from weldgen.geom import Slab  # noqa: E402
from weldgen.render.config import hashable_config, load_render_config, render_id  # noqa: E402
from weldgen.render.conventions import LABEL_ENV, object_label  # noqa: E402
from weldgen.render.draws import draw_appearance, draw_views, render_rng  # noqa: E402
from weldgen.render.masks import seam_and_tack_masks  # noqa: E402
from weldgen.render.writer import read_view, render_hash, verify_render, write_render, write_view  # noqa: E402

W, H, F = 320, 180, 240.0
K = [[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]]


def _fake_backgrounds():
    return {"set_hash": "abc123", "_dir": "/nowhere", "_panoramas": ["/nowhere/p1.jpeg", "/nowhere/p2.jpeg"],
            "photos": [{"file": "bg1.jpeg", "sha256": "0" * 16, "span_m": 0.5, "width_px": 2000, "height_px": 1500},
                       {"file": "bg2.jpeg", "sha256": "1" * 16, "span_m": 1.5, "width_px": 1500, "height_px": 2000}]}


def _cfg():
    return load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")


def _scene_with_seam():
    """Slab A on the ground, a straight weldable seam along its +u edge, camera looking down."""
    slab = Slab("A", "workpiece", 0, (200.0, 120.0, 8.0), np.eye(4))
    T = look_at(np.array([0.0, -250.0, 300.0]), np.array([0.0, 0.0, 4.0]))
    n = 1001
    pts = np.column_stack([np.linspace(-100, 100, n), np.full(n, 60.0), np.full(n, 4.0)])
    seams = {"seam_0": pts.astype(np.float32), "seam_0_s": np.linspace(0, 200, n).astype(np.float32),
             "seam_0_approach": np.tile([0.0, 1.0, 1.0] / np.sqrt(2), (n, 1)).astype(np.float32)}
    scene = {"scene_id": "deadbeef-0000000001", "camera": {"K": K, "T_world_cam": T.tolist(), "width": W, "height": H,
             "elevation_deg": 50.0, "standoff_mm": 390.0},
             "objects": [{"id": "A", "role": "workpiece", "object_id": 0, "dims_mm": [200.0, 120.0, 8.0],
                          "T_world_part": np.eye(4).tolist()}],
             "seams": [{"id": 0, "weldable": True, "matches_joint_type": True, "length_mm": 200.0, "closed": False}],
             "tacks": {"seam_id": [0, 0], "arclength_mm": [30.0, 170.0], "tack_length_mm": [20.0, 20.0]},
             "noise_model": {"min_z_mm": 50.0}}
    return scene, seams, [slab], T


def test_render_id_depends_on_config_and_background_set_only():
    cfg = _cfg(); bg = _fake_backgrounds()
    a = render_id(cfg, bg)
    cfg2 = dict(cfg); cfg2["environment"] = {**cfg["environment"], "backgrounds_manifest": "/elsewhere/manifest.json"}
    assert render_id(cfg2, bg) == a, "paths must not enter the id"
    bg2 = {**bg, "set_hash": "different"}
    assert render_id(cfg, bg2) != a
    cfg3 = json.loads(json.dumps(cfg)); cfg3["masks"]["seam_width_mm"] = 3.0
    assert render_id(cfg3, bg) != a
    assert "backgrounds_manifest" not in hashable_config(cfg, bg)["environment"]


def test_draws_are_a_function_of_scene_id_and_render_id():
    cfg = _cfg(); bg = _fake_backgrounds(); scene, seams, parts, _ = _scene_with_seam()
    d1 = draw_appearance(render_rng("s1", "r1"), cfg, scene, bg)
    d2 = draw_appearance(render_rng("s1", "r1"), cfg, scene, bg)
    d3 = draw_appearance(render_rng("s2", "r1"), cfg, scene, bg)
    assert d1 == d2
    assert d1 != d3
    assert d1["alloy"] in cfg["materials"]["alloys"] and set(d1["surface_condition"]) == {"A"}
    assert 0.5 * 0.7 <= d1["substrate"]["span_m"] <= 1.5 * 1.3


def test_drawn_views_obey_the_rules_and_are_reproducible():
    cfg = _cfg(); scene, seams, parts, T = _scene_with_seam()
    prim = {0: (seams["seam_0"].astype(float), seams["seam_0_approach"].astype(float))}
    v1 = draw_views(render_rng("s", "r"), cfg, scene, prim, parts, n_views=4)
    v2 = draw_views(render_rng("s", "r"), cfg, scene, prim, parts, n_views=4)
    assert json.dumps(v1) == json.dumps(v2)
    assert v1[0]["view_kind"] == "tier1" and v1[0]["T_world_cam"] == T.tolist()
    dv = cfg["drawn_views"]
    for v in v1[1:]:
        assert v["view_kind"] == "drawn"
        assert dv["elevation_deg"][0] <= v["elevation_deg"] <= dv["elevation_deg"][1]
        assert dv["standoff_mm"][0] <= v["standoff_mm"] <= dv["standoff_mm"][1]
        assert v["best_primary_visible"] >= dv["min_visible_fraction"] and v["best_primary_seam_px"] >= dv["min_seam_px"]
        assert v["attempts"] >= 1


def test_seam_mask_lands_on_the_seam_and_tacks_on_their_intervals():
    scene, seams, parts, T = _scene_with_seam()
    ms, mt, st = seam_and_tack_masks(scene, seams, parts, K, T, W, H, 2.0, 3.0)
    assert st["seams_drawn"] == 1 and st["tacks_drawn"] == 2
    uv, z = project(seams["seam_0"].astype(float), T, np.asarray(K))
    j = np.round(uv[:, 0] - 0.5).astype(int); i = np.round(uv[:, 1] - 0.5).astype(int)
    assert (ms[i, j] == 1).mean() > 0.99, "every projected seam point is inside the seam mask"
    ys, xs = np.nonzero(ms)
    # width: the mask is thin - a few px at this depth (2 mm at ~400 mm with f=240 -> ~1.2 px radius)
    assert 0 < (ms > 0).sum() < 8 * len(np.unique(j))
    # tacks: two disjoint runs of ~20 mm, labelled 1 and 2, inside the seam mask
    assert set(np.unique(mt)) == {0, 1, 2}
    assert np.all(ms[mt > 0] > 0)


def test_occluded_seam_is_not_drawn():
    scene, seams, parts, T = _scene_with_seam()
    blocker = Slab("B", "workpiece", 1, (400.0, 400.0, 4.0), np.eye(4)); blocker.T_world_part[2, 3] = 60.0
    ms, mt, st = seam_and_tack_masks(scene, seams, parts + [blocker], K, T, W, H, 2.0, 3.0)
    assert st["seams_drawn"] == 0 and (ms > 0).sum() == 0 and (mt > 0).sum() == 0


def test_writer_round_trip_and_render_hash(tmp_path):
    scene, seams, parts, T = _scene_with_seam()
    sd = tmp_path / scene["scene_id"]; sd.mkdir()
    (sd / "scene.json").write_text(json.dumps(scene)); (sd / "scene.sha256").write_text("tier1hash\n")
    before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sd.iterdir()}
    g = np.random.default_rng(0)
    depth = g.uniform(300, 900, (H, W)); valid = g.random((H, W)) > 0.1
    rgb = g.integers(0, 255, (H, W, 3), dtype=np.uint8)
    ms, mt, _ = seam_and_tack_masks(scene, seams, parts, K, T, W, H)
    mo = np.where(valid, object_label(0), LABEL_ENV).astype(np.uint8)
    entries = [write_view(sd / "views" / "0", rgb, depth, valid, ms, mt, mo, {"view": 0, "view_kind": "tier1", "K": K,
                          "T_world_cam": T.tolist(), "width": W, "height": H})]
    hcfg = hashable_config(_cfg(), _fake_backgrounds())
    meta = {"render_id": "01234567", "scene_id": scene["scene_id"], "backend": {"name": "test", "version": "0"},
            "draws": {"alloy": "brass", "surface_condition": {"A": "ground"}, "substrate": {}, "dome": {}, "key_light": {}},
            "twin_gate": {"pass": True, "residual_p99_mm": 0.0, "coverage": {}, "objects": {}}}
    digest = write_render(sd, meta, entries, hcfg)
    back = read_view(sd / "views" / "0")
    assert np.array_equal(back["valid"], valid) and np.all(np.abs(back["depth_mm"][valid] - depth[valid]) <= 0.025 + 1e-9)
    assert np.array_equal(back["mask_seam"], ms) and np.array_equal(back["mask_tack"], mt) and np.array_equal(back["mask_object"], mo)
    assert np.array_equal(back["rgb"], rgb) and back["meta"]["depth"]["scale_mm"] == 0.05
    ok, got = verify_render(sd)
    assert ok and got == digest == (sd / "render.sha256").read_text().strip()
    after = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sd.iterdir() if p.is_file() and p.name in before}
    assert after == before, "tier-1 files must be byte-identical after a render"
    import jsonschema
    jsonschema.validate(json.loads((sd / "render.json").read_text()), json.loads((ROOT / "docs" / "render.schema.json").read_text()))
    # RGB is informational: changing it must not change render.sha256
    entries[0]["rgb_sha256"] = "x"
    assert render_hash(entries, hcfg) == digest


# ------------------------------------------------------------------ M5: materials + assets


def _fake_assets():
    tex = []
    for cond, ids in {"ground": ["Metal009", "Metal011"], "mill_scale": ["Metal046A"], "rusted": ["Rust007"],
                      "primed": ["Metal027"]}.items():
        for a in ids:
            tex.append({"asset_id": a, "condition": cond, "dir": f"textures/{a}", "tile_mm": 1000.0,
                        "files": {"color": f"textures/{a}/{a}_1K-JPG_Color.jpg", "roughness": f"textures/{a}/{a}_1K-JPG_Roughness.jpg",
                                  "normalgl": f"textures/{a}/{a}_1K-JPG_NormalGL.jpg"}})
    conds = {c: [t["asset_id"] for t in tex if t["condition"] == c] for c in ("ground", "mill_scale", "rusted", "primed")}
    conds["oily"] = conds["ground"]
    return {"version": "test", "set_hash": "feedface", "_dir": "/nowhere/assets", "textures": tex, "conditions": conds,
            "hdris": [{"name": "machine_shop_01", "file": "hdris/machine_shop_01_2k.hdr"}]}


def test_render_id_includes_the_asset_set_hash():
    cfg = _cfg(); bg = _fake_backgrounds(); a = _fake_assets()
    assert render_id(cfg, bg, a) != render_id(cfg, bg, None)
    assert render_id(cfg, bg, {**a, "set_hash": "other"}) != render_id(cfg, bg, a)
    assert "render_assets_manifest" not in hashable_config(cfg, bg, a)["environment"]


def test_f0_table_is_the_published_one_and_covers_every_alloy():
    from weldgen.render.materials import ALLOYS, F0_TABLE, SURFACE, recipe
    assert set(ALLOYS) == set(_cfg()["materials"]["alloys"])
    assert set(SURFACE) == set(_cfg()["materials"]["surface_conditions"])
    assert F0_TABLE["iron"] == (0.562, 0.565, 0.578) and F0_TABLE["aluminium"] == (0.913, 0.922, 0.924)
    assert ALLOYS["stainless_steel"][0] == "chromium" and "INTERPOLATED" in ALLOYS["bronze"][2]
    r = recipe("brass", "rusted", _fake_assets()["textures"][3], 1.1)
    assert r["rule"] == "materials-1.1" and r["f0"] == list(F0_TABLE["brass"]) and r["metallic"] == 0.2
    assert r["texture"] == "Rust007" and "normalgl" in r["files"]


def test_appearance_draws_pick_surface_sets_of_the_drawn_condition():
    cfg = _cfg(); bg = _fake_backgrounds(); a = _fake_assets(); scene, _, _, _ = _scene_with_seam()
    d = draw_appearance(render_rng("s", "r"), cfg, scene, bg, a)
    cond = d["surface_condition"]["A"]; t = d["textures"]["A"]
    assert t["asset_id"] in a["conditions"][cond]
    assert 0.85 <= t["roughness_jitter"] <= 1.15 and 0 <= t["uv_rotation_deg"] <= 360
    assert d["dome"]["kind"] in ("hdri", "panorama") and 0.6 <= d["dome"]["exposure"] <= 1.5 and "rotation_deg" in d["dome"]
    # the first five draws do not move when assets are added (append-only): alloy/surface/substrate agree
    d0 = draw_appearance(render_rng("s", "r"), cfg, scene, bg, None)
    assert d0["alloy"] == d["alloy"] and d0["surface_condition"] == d["surface_condition"] and d0["substrate"] == d["substrate"]


def test_materials_1_1_both_parts_share_alloy_condition_and_surface_set():
    """user, 2026-09-13: parts welded together come from the same stock - matching texture,
    same condition, same alloy; only the texture placement may differ between the parts."""
    cfg = _cfg(); bg = _fake_backgrounds(); a = _fake_assets(); scene, _, _, _ = _scene_with_seam()
    scene = json.loads(json.dumps(scene))
    scene["objects"].append({"id": "B", "role": "workpiece", "object_id": 1, "dims_mm": [200.0, 120.0, 8.0],
                             "T_world_part": np.eye(4).tolist()})
    scene["objects"].append({"id": "fixture", "role": "fixture", "object_id": 255, "dims_mm": [50.0, 50.0, 50.0],
                             "T_world_part": np.eye(4).tolist()})
    seen_diff_uv = False
    for k in range(20):
        d = draw_appearance(render_rng(f"s{k}", "r"), cfg, scene, bg, a)
        assert set(d["surface_condition"]) == {"A", "B"} and set(d["textures"]) == {"A", "B"}, "workpieces only"
        assert d["surface_condition"]["A"] == d["surface_condition"]["B"]
        ta, tb = d["textures"]["A"], d["textures"]["B"]
        assert ta["asset_id"] == tb["asset_id"] and ta["roughness_jitter"] == tb["roughness_jitter"]
        assert ta["asset_id"] in a["conditions"][d["surface_condition"]["A"]]
        seen_diff_uv |= ta["uv_rotation_deg"] != tb["uv_rotation_deg"]
    assert seen_diff_uv, "texture placement is still per part"
    assert cfg["materials"]["rule"] == "materials-1.1"


def test_planar_st_projects_by_dominant_axis_in_the_part_frame():
    from weldgen.render.usd_stage import planar_st
    from weldgen.geom import Slab
    T = np.eye(4); T[:3, 3] = [500.0, 0.0, 0.0]
    m = Slab("A", "workpiece", 0, (200.0, 100.0, 10.0), T).mesh()
    st = planar_st(m, T, 1000.0)
    assert st.shape == (len(m.faces) * 3, 2)
    assert np.abs(st).max() <= 0.1 + 1e-9, "local frame: the 500 mm world offset must not appear"
    # the two big faces (normal +-w) project u,v -> ranges 0.2 x 0.1 tiles
    span = np.ptp(st.reshape(-1, 3, 2), axis=(0, 1))
    assert np.allclose(sorted(span), [0.1, 0.2], atol=1e-9)


def test_hdr_reader_round_trips_and_the_dome_rule_normalises_mean_luminance(tmp_path):
    from weldgen.render.hdr import dome_intensity_for, hdr_stats, read_hdr, write_hdr_flat
    g = np.random.default_rng(3); img = (g.random((64, 128, 3)) ** 3 * 50).astype(np.float32)
    write_hdr_flat(tmp_path / "t.hdr", img); back = read_hdr(tmp_path / "t.hdr")
    assert back.shape == img.shape and np.abs(back - img).max() / img.max() < 0.01
    st = hdr_stats(tmp_path / "t.hdr")
    assert 0 < st["log_mean_luminance"] < st["mean_luminance"] < st["p999_luminance"]
    lit = {"dome_base": 300.0, "dome_target_mean_luminance": 0.75, "dome_base_ldr": 900.0}
    by = {"a": {"mean_luminance": 0.5}, "b": {"mean_luminance": 1.0}}
    ia = dome_intensity_for({"kind": "hdri", "name": "a", "exposure": 1.0}, lit, by)
    ib = dome_intensity_for({"kind": "hdri", "name": "b", "exposure": 1.0}, lit, by)
    assert np.isclose(ia, 450.0) and np.isclose(ib, 225.0) and np.isclose(ia * 0.5, ib)
    assert dome_intensity_for({"kind": "panorama", "exposure": 1.2}, lit, by) == 1080.0


def test_render_hash_tolerates_an_undrawable_view():
    e = {"view": 0, "hashed": {"depth": "a", "depth_valid": "b", "mask_seam": "c", "mask_tack": "d", "mask_object": "e"}}
    u = {"view": 3, "view_kind": "undrawable", "attempts": 40}
    assert render_hash([e, u], {}) != render_hash([e], {}) and render_hash([e, u], {}) == render_hash([e, u], {})


def test_verify_render_agrees_with_write_render_when_a_view_is_undrawable(tmp_path):
    """2026-09-13: 11 of 3600 train_v1 scenes failed verify-render - exactly the 11 with an undrawable
    view. write_render hashed the undrawable entry by name; verify_render skipped it."""
    from weldgen.render.writer import verify_render, write_render, write_view
    H_, W_ = 8, 10
    depth = np.full((H_, W_), 500.0); valid = np.ones((H_, W_), bool)
    m = np.zeros((H_, W_), np.uint8)
    e0 = write_view(tmp_path / "views" / "0", rgb=np.zeros((H_, W_, 3), np.uint8), depth_mm=depth, valid=valid,
                    mask_seam=m, mask_tack=m, mask_object=m, meta={"view": 0, "view_kind": "tier1"})
    u = {"view": 1, "view_kind": "undrawable", "attempts": 40}
    write_render(tmp_path, {"render_id": "r", "scene_id": "s"}, [e0, u], {"k": 1})
    ok, _ = verify_render(tmp_path)
    assert ok


def test_id_buffer_lookup_spans_declared_ids_not_only_visible_ones():
    from weldgen.render.replicator import labels_from_ids
    ids = np.array([[0, 1, 1], [3, 3, 0]], dtype=np.uint32)          # id 6 declared but absent from the frame
    out = labels_from_ids(ids, {"1": "/World/part_A", "3": "/World/substrate", "6": "/World/part_B"},
                          {"/World/part_A": 1, "/World/part_B": 2, "/World/substrate": LABEL_ENV})
    assert out.tolist() == [[0, 1, 1], [LABEL_ENV, LABEL_ENV, 0]]


def test_a_frame_with_an_empty_id_buffer_is_taken_again():
    """2026-12-23: 2 of 42 000 frames had colour and depth but no label at all, and were stored so."""
    import pytest
    from weldgen.render.replicator import MAX_RETAKES, LabelsMissing, whole_frame
    valid = np.ones((8, 10), bool); valid[0] = False                 # a row of sky: no depth, no label, and no fault
    good = np.where(valid, LABEL_ENV, 0).astype(np.uint8); good[3, 3:6] = 1
    frames = [np.zeros_like(good), np.zeros_like(good), good]
    out = whole_frame(lambda f=iter(frames): {"mask_object": next(f), "valid": valid})
    assert out["retakes"] == 2 and (out["mask_object"] == good).all()
    assert whole_frame(lambda: {"mask_object": good, "valid": valid})["retakes"] == 0
    assert whole_frame(lambda: {"mask_object": good * 0, "valid": valid & False})["retakes"] == 0, "nothing in view: nothing to label"
    shots = []
    with pytest.raises(LabelsMissing):
        whole_frame(lambda: shots.append(1) or {"mask_object": good * 0, "valid": valid})
    assert len(shots) == MAX_RETAKES + 1


# ---------------------------------------------------------------- view-retry-1 (draw 9)

def test_a_view_the_main_stream_cannot_draw_is_drawn_from_its_own_stream():
    """Draw 9: views the main stream draws are the same with or without the retry, a failed
    view is drawn from a stream that depends on (scene, render, view) only, and the retry is
    never consulted for a view the main stream draws."""
    from weldgen.render.draws import RETRY_RULE, retry_rng
    cfg = _cfg(); scene, seams, parts, T = _scene_with_seam()
    prim = {0: (seams["seam_0"].astype(float), seams["seam_0_approach"].astype(float))}
    cfg["drawn_views"] = {**cfg["drawn_views"], "max_attempts": 1, "min_visible_fraction": 0.97}
    plain = draw_views(render_rng("s", "r"), cfg, scene, prim, parts, n_views=10)
    asked = []

    def retry(k):
        asked.append(k)
        return retry_rng("s", "r", k)

    new = draw_views(render_rng("s", "r"), cfg, scene, prim, parts, n_views=10, retry=retry)
    failed = [v["view"] for v in plain if v["view_kind"] == "undrawable"]
    assert failed and len(failed) < 9, "the setting must make the main stream fail on some views only"
    assert asked == failed
    for a, b in zip(plain, new):
        if a["view_kind"] != "undrawable":
            assert json.dumps(a) == json.dumps(b)
        else:
            assert b["view_kind"] == "drawn" and b["draw_stream"] == "retry" and b["retry_rule"] == RETRY_RULE
            assert b["best_primary_visible"] >= 0.97 and b["attempts"] == 1 and b["retry_attempts"] >= 1
    # the retried view is a function of its own stream: the same with fewer views drawn before it
    k = failed[-1]
    again = draw_views(render_rng("other", "r"), cfg, scene, prim, parts, n_views=k + 1,
                       retry=lambda j: retry_rng("s", "r", j))
    if again[k]["view_kind"] == "drawn" and again[k].get("draw_stream") == "retry":
        assert again[k]["T_world_cam"] == new[k]["T_world_cam"]


STORED = ROOT / "out" / "train_v1" / "butt" / "80c0b152-0003000436"


@pytest.mark.skipif(not (STORED / "render.json").exists(), reason="train_v1 not on disk")
def test_the_stored_undrawable_views_are_drawn_and_the_others_kept():
    """The rule on a stored render made before it: the main-stream draws reproduce the stored
    views; with the retry the two undrawable views (1, 9) are drawn and nothing else moves."""
    from weldgen.geom import from_object
    from weldgen.render.config import load_backgrounds, load_render_assets
    from weldgen.render.draws import primary_seams, retry_rng
    cfg = _cfg(); scene = json.loads((STORED / "scene.json").read_text())
    rj = json.loads((STORED / "render.json").read_text())
    if "views" not in rj or any(v.get("draw_stream") == "retry" for v in rj["views"]):
        pytest.skip("the stored render was already made with the rule")
    bgs, assets = load_backgrounds(cfg, ROOT), load_render_assets(cfg, ROOT)
    parts = [from_object(o) for o in scene["objects"]]
    seams = primary_seams(scene, dict(np.load(STORED / "seams.npz")))
    out = {}
    for name, retry in (("plain", None), ("retry", lambda k: retry_rng(scene["scene_id"], rj["render_id"], k))):
        rng = render_rng(scene["scene_id"], rj["render_id"])
        draw_appearance(rng, cfg, scene, bgs, assets)
        out[name] = draw_views(rng, cfg, scene, seams, parts, retry=retry)
    stored = {v["view"]: v for v in rj["views"]}
    assert [v["view"] for v in rj["views"] if v["view_kind"] == "undrawable"] == [1, 9]
    for p, r in zip(out["plain"], out["retry"]):
        s = stored[p["view"]]
        assert p["view_kind"] == s["view_kind"]
        if s["view_kind"] == "undrawable":
            assert r["view_kind"] == "drawn" and r["draw_stream"] == "retry"
        else:
            assert p["T_world_cam"] == s["T_world_cam"] == r["T_world_cam"]


def test_stamping_on_a_crop_draws_the_same_pixels():
    from scipy import ndimage

    from weldgen.render.masks import stamp

    def whole(mask, uv, z, fx, width_mm, value):                       # as until 2026-12-22: over the full image
        Hh, Ww = mask.shape; r_px = np.clip(np.round(0.5 * width_mm * fx / np.maximum(z, 1e-6)).astype(int), 1, 25)
        j = np.round(uv[:, 0] - 0.5).astype(int); i = np.round(uv[:, 1] - 0.5).astype(int)
        ok = (i >= 0) & (i < Hh) & (j >= 0) & (j < Ww)
        for r in np.unique(r_px[ok]):
            sel = ok & (r_px == r); base = np.zeros((Hh, Ww), bool); base[i[sel], j[sel]] = True
            yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
            mask[ndimage.binary_dilation(base, (xx ** 2 + yy ** 2) <= r ** 2) & (mask == 0)] = value
    g = np.random.default_rng(3)
    for _ in range(40):
        a = np.zeros((90, 160), np.uint8); b = a.copy()
        for value in (1, 2):
            t = np.linspace(0, 1, 200)[:, None]; p, q = g.uniform([-20, -20], [180, 110], (2, 2))
            uv = p + t * (q - p); z = g.uniform(20, 400) + 300 * t[:, 0]
            stamp(a, uv, z, 240.0, 6.0, value); whole(b, uv, z, 240.0, 6.0, value)
        assert np.array_equal(a, b)
