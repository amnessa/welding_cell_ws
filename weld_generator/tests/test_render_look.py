"""The look option (render/look.py): exposure on the linear image, the metal library, the key light."""
from __future__ import annotations

import collections
import json
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]

from weldgen.render.config import SURFACE_SEED_DROP, base_config, hashable_config, load_render_config, render_id  # noqa: E402
from weldgen.render.draws import render_rng  # noqa: E402
from weldgen.render.look import (LUMA, RULE, auto_expose, draw_finish, draw_targets, key_light_rotation,  # noqa: E402
                                 load_metal_sets, restock, tone_curve)
from weldgen.render.materials import ALLOYS  # noqa: E402

CFG = load_render_config(ROOT / "configs/render/lab_v3.yaml"); LOOK = CFG["look"]
BG = {"set_hash": "b", "_panoramas": []}


def _sets(n: int = 4) -> dict:
    conds = {c: [f"{c}{i}" for i in range(n)] for c in ("ground", "mill_scale", "rusted", "primed")}
    tex = [{"asset_id": a, "dir": a, "condition": c, "files": {"color": "c.jpg", "roughness": "r.jpg", "normalgl": "n.jpg"},
            "color_mean_linear": [0.02, 0.02, 0.03], "roughness_mean": 0.1, "tile_mm": 1000.0} for c, ids in conds.items() for a in ids]
    return {"_dir": "/nowhere", "set_hash": "m1", "textures": tex, "conditions": {**conds, "oily": conds["ground"]}}


@pytest.mark.parametrize("scale", [3e-4, 0.02, 1.0, 40.0])
def test_exposure_hits_its_target_however_dark_or_bright_the_scene(scale):
    h = np.random.default_rng(1).lognormal(-1.0, 1.0, (180, 320, 3)).astype(np.float32)
    rgb, rec = auto_expose(h * scale, 117.5)
    assert abs(rec["mean_level"] - 117.5) < 1.0 and rgb.dtype == np.uint8 and rgb.shape == h.shape
    ref, r1 = auto_expose(h, 117.5)
    assert abs((r1["ev"] - rec["ev"]) - np.log2(scale)) < 1e-2 and np.abs(rgb.astype(int) - ref).max() <= 1, "only the gain differs"


def test_exposure_survives_black_and_overflowing_pixels():
    h = np.zeros((40, 40, 3), np.float32); rgb, rec = auto_expose(h, 117.5)
    assert rgb.max() == 0 and np.isfinite(rec["ev"])
    h[:] = 0.1; h[0, 0] = np.inf; h[1, 1] = np.nan
    rgb, rec = auto_expose(h, 117.5)
    assert abs(rec["mean_level"] - 117.5) < 1.5 and rgb[0, 0].min() >= 250 and rgb[1, 1].max() == 0


def test_tone_curve_is_monotone_and_ends_at_black_and_white():
    y = tone_curve(np.linspace(0, 100, 20001))
    assert y[0] == 0 and (np.diff(y) >= -1e-9).all() and y[-1] == pytest.approx(1.0)
    assert LUMA.sum() == pytest.approx(1.0)


def test_targets_are_the_cameras_scatter():
    t = np.array(draw_targets(np.random.default_rng(0), LOOK, 20000))
    assert abs(t.mean() - 117.5) < 0.2 and 3.0 < t.std() < 3.9 and t.min() >= 117.5 - 7.8 - 1e-9 and t.max() <= 117.5 + 7.8 + 1e-9


def test_the_key_light_always_shines_down_from_its_elevation():
    def direction(rx, ry, rz):                       # USD RotateXYZ on the light's own -z
        a, b, c = np.radians([rx, ry, rz])
        X = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
        Y = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
        Z = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
        return Z @ Y @ X @ np.array([0.0, 0.0, -1.0])
    seen = []
    for az in range(0, 360, 15):
        for el in (30.0, 50.0, 70.0):
            d = direction(*key_light_rotation(el, az)); assert np.degrees(np.arcsin(-d[2])) == pytest.approx(el)
        seen.append(np.degrees(np.arctan2(d[1], d[0])))
    assert len({round(s) % 360 for s in seen}) == 24, "the azimuth goes round"
    assert direction(-50.0, 180.0, 0.0)[2] > 0, "what the base rule does: this light comes from below"


def test_finish_draws_from_the_condition_and_uses_the_whole_library():
    sets = _sets(8); n = collections.Counter(); looks = set()
    for k in range(1600):
        cond = ("ground", "mill_scale", "rusted", "primed", "oily")[k % 5]
        spec, rec = draw_finish(render_rng(f"s{k}", "r"), LOOK, sets, "mild_steel", cond, 1.0)
        assert rec["asset_id"] in sets["conditions"][cond] and spec["texture"] == rec["asset_id"]
        assert LOOK["tile_mm"][0] <= spec["tile_mm"] <= LOOK["tile_mm"][1] and ("primer" in rec) == (cond == "primed")
        if cond in ("ground", "oily"):
            assert spec["roughness_scale"] * 0.1 + spec["roughness_bias"] == pytest.approx(rec["roughness"]), "the drawn mean roughness"
            assert LOOK["roughness"][cond][0] <= rec["roughness"] <= LOOK["roughness"][cond][1]
            assert spec["tint"] == pytest.approx([c * rec["lightness"] for c in ALLOYS["mild_steel"][1]]), "the alloy's colour on average"
        elif cond != "primed":
            assert "tint" not in spec and "roughness" not in rec, "oxide and rust keep the colour of the set"
        n[rec["asset_id"]] += 1; looks.add((rec["asset_id"], round(rec["tile_mm"], 3), round(rec["lightness"], 5), rec.get("primer")))
    assert len(n) == 32 and len(looks) == 1600, "every set is used and no two scenes look the same"
    assert max(n.values()) <= 2.2 * 1600 / 5 * 2 / 8
    for alloy in ALLOYS:
        for k in range(40):
            spec, _ = draw_finish(render_rng(f"a{k}", "r"), LOOK, sets, alloy, "ground", 1.0)
            assert max(spec["f0"]) * spec["lightness"] <= 0.97 + 1e-9, "no metal reflects more than it receives"


def test_restock_keeps_one_stock_per_scene_and_the_base_draws():
    draws = {"alloy": "brass", "surface_condition": {"A": "primed", "B": "primed"}, "dome": {"name": "x"},
             "textures": {o: {"asset_id": "Metal027", "uv_rotation_deg": r, "uv_offset": [0.1, r / 400], "roughness_jitter": 1.1}
                          for o, r in (("A", 10.0), ("B", 200.0))}}
    before = json.loads(json.dumps(draws)); fin = restock(render_rng("s", "b|look"), LOOK, _sets(), draws)
    a, b = draws["textures"]["A"], draws["textures"]["B"]
    assert {k: v for k, v in a.items() if not k.startswith("uv")} == {k: v for k, v in b.items() if not k.startswith("uv")}, "parts match"
    assert a["uv_rotation_deg"] == 10.0 and b["uv_offset"] == [0.1, 0.5] and a["roughness_jitter"] == 1.1 and a["primer"] in LOOK["primers"]
    assert draws["alloy"] == before["alloy"] and draws["surface_condition"] == before["surface_condition"] and draws["dome"] == before["dome"]
    assert fin["A"]["tint"] == fin["B"]["tint"] and fin["B"]["uv_rotation_deg"] == 200.0 and fin["A"]["rule"] == "materials-1.2"
    json.dumps(draws)


def test_the_option_keeps_the_ids_that_seed_cameras_and_tables():
    old = load_render_config(ROOT / "configs/render/lab_v2_surface_clutter.yaml"); sf = {"set_hash": "s"}; m = _sets()
    assert render_id(base_config(CFG), BG) == render_id(base_config(old), BG), "same cameras, alloys, conditions, domes"
    assert render_id(base_config(CFG, SURFACE_SEED_DROP), BG, None, None, sf) == render_id(base_config(old, ("clutter",)), BG, None, None, sf), "same tables"
    rid = render_id(CFG, BG, None, None, sf, m)
    assert rid != render_id(old, BG, None, None, sf) and rid != render_id(CFG, BG, None, None, sf, {**m, "set_hash": "m2"})
    assert "metal_sets_manifest" not in hashable_config(CFG, BG, None, None, sf, m)["look"]


def test_an_unknown_rule_is_refused_and_no_block_loads_nothing():
    assert load_metal_sets({}, ROOT) is None
    with pytest.raises(ValueError, match="look rule"):
        load_metal_sets({"look": {**LOOK, "rule": RULE + "x"}}, ROOT)


def test_the_audit_reads_the_exposure_back():
    from tier2_audit import exposure_wrong
    rgb = np.full((20, 20, 3), 118, np.uint8)
    assert exposure_wrong(rgb, {"exposure": {"target_level": 117.6}}, LOOK) is None
    assert "not at" in exposure_wrong(rgb, {"exposure": {"target_level": 112.0}}, LOOK)
    assert "outside" in exposure_wrong(rgb, {"exposure": {"target_level": 60.0}}, LOOK)


@pytest.mark.skipif(not (ROOT / "out/metal_sets/manifest.json").exists(), reason="library not fetched")
def test_the_library_on_disk_is_complete_and_leaves_out_what_the_user_dropped():
    m = load_metal_sets(CFG, ROOT); ids = {t["asset_id"] for t in m["textures"]}
    assert len(ids) == len(m["textures"]) >= 60 and all(len(v) >= 8 for v in m["conditions"].values())
    assert not ids & {"Metal041C", "Metal054C", "Metal055C", "Metal056C", "Metal064", "Metal051C", "Metal040", "Metal005", "Metal044B"} and not any(i.startswith(("Rust", "Painted")) for i in ids)
    for t in m["textures"]:
        for f in t["files"].values():
            assert (pathlib.Path(m["_dir"]) / f).stat().st_size > 0
