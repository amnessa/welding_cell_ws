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
from weldgen.render.look import (LUMA, LUMA_LINEAR, RULE, STEEL, auto_expose, draw_condition, draw_finish, draw_targets,  # noqa: E402
                                 key_light_rotation, load_metal_sets, restock, tone_curve)
from weldgen.render.materials import ALLOYS  # noqa: E402

CFG = load_render_config(ROOT / "configs/render/lab_v3.yaml"); LOOK = CFG["look"]
BG = {"set_hash": "b", "_panoramas": []}


def _sets(n: int = 4) -> dict:
    conds = {c: [f"{c}{i}" for i in range(n)] for c in ("ground", "mill_scale", "rusted")}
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


def test_targets_fill_the_chosen_range():
    t = np.array(draw_targets(np.random.default_rng(0), LOOK, 20000)); lo, hi = LOOK["exposure"]["level"]
    assert (lo, hi) == (70.0, 100.0) and t.min() >= lo and t.max() <= hi and abs(t.mean() - 85.0) < 0.3
    assert (np.histogram(t, 6, (lo, hi))[0] > 3000).all(), "even over the range"


def test_a_part_is_not_left_in_the_dark_and_the_image_stays_in_the_range():
    h = np.random.default_rng(1).lognormal(-1.0, 0.6, (180, 320, 3)).astype(np.float32); part = np.zeros((180, 320), bool); part[60:120, 100:200] = True
    lit = auto_expose(h, 80.0, part, 30.0, 100.0)[1]
    assert lit["target_level"] == lit["drawn_level"] == 80.0 and lit["part_level"] > 30, "a part that shows leaves the drawn level alone"
    dim = h.copy(); dim[part] *= 0.22; plain = auto_expose(dim, 72.0, part)[1]; up = auto_expose(dim, 72.0, part, 30.0, 100.0)[1]
    assert plain["part_level"] < 30 <= up["part_level"] + 0.6 and 72.0 < up["target_level"] <= 100.1 and up["drawn_level"] == 72.0
    black = h.copy(); black[part] *= 0.005; top = auto_expose(black, 72.0, part, 30.0, 100.0)[1]
    assert top["target_level"] == pytest.approx(100.0, abs=0.1), "never brighter than the range"
    assert auto_expose(h, 80.0, np.zeros_like(part), 30.0, 100.0)[1]["part_level"] is None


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
    sets = _sets(8); n = collections.Counter(); looks = set(); conds = sorted(LOOK["surface_conditions"])
    assert conds == ["ground", "mill_scale", "oily", "rusted"], "no painted part"
    lum = {a: float(LUMA_LINEAR @ np.array(v[1])) for a, v in ALLOYS.items()}
    for k in range(1600):
        cond = conds[k % 4]; alloy = sorted(ALLOYS)[k % len(ALLOYS)]
        spec, rec = draw_finish(render_rng(f"s{k}", "r"), LOOK, sets, alloy, cond, 1.0)
        assert rec["asset_id"] in sets["conditions"][cond] and spec["texture"] == rec["asset_id"]
        assert LOOK["tile_mm"][0] <= spec["tile_mm"] <= LOOK["tile_mm"][1]
        assert spec["roughness_scale"] * 0.1 + spec["roughness_bias"] == pytest.approx(rec["roughness"]), "the drawn mean roughness"
        assert LOOK["roughness"][cond][0] <= rec["roughness"] <= LOOK["roughness"][cond][1]
        assert 0.2 <= rec["lightness"] <= 0.6 and float(LUMA_LINEAR @ np.array(spec["tint"])) == pytest.approx(rec["lightness"] * STEEL), "as light as drawn, whatever the alloy"
        if cond in ("ground", "oily"):
            assert np.array(spec["tint"]) / (rec["lightness"] * STEEL) == pytest.approx(np.array(ALLOYS[alloy][1]) / lum[alloy]), "the alloy's hue"
        n[rec["asset_id"]] += 1; looks.add((rec["asset_id"], round(rec["tile_mm"], 3), round(rec["lightness"], 5)))
    assert len(n) == 24 and len(looks) == 1600, "every stock is used and no two scenes look the same"
    assert max(n.values()) <= 2.2 * 1600 / 4 * 2 / 8
    lo = min(v[0] for v in LOOK["roughness"].values()); hi = max(v[1] for v in LOOK["roughness"].values()); assert (lo, hi) == (0.35, 0.80), "the range the user picked"


def test_conditions_come_in_their_shares_with_little_rust():
    c = collections.Counter(draw_condition(render_rng(f"s{k}", "c"), LOOK) for k in range(8000)); w = LOOK["surface_conditions"]
    assert sum(w.values()) == pytest.approx(1.0) and w["rusted"] <= 0.10 and all(abs(c[k] / 8000 - w[k]) < 0.02 for k in w)


def test_restock_keeps_one_stock_per_scene_and_the_base_draws():
    draws = {"alloy": "brass", "surface_condition": {"A": "primed", "B": "primed"}, "dome": {"name": "x"},
             "textures": {o: {"asset_id": "Metal027", "uv_rotation_deg": r, "uv_offset": [0.1, r / 400], "roughness_jitter": 1.1}
                          for o, r in (("A", 10.0), ("B", 200.0))}}
    before = json.loads(json.dumps(draws)); fin = restock(render_rng("s", "b|look"), LOOK, _sets(), draws)
    a, b = draws["textures"]["A"], draws["textures"]["B"]; c = draws["surface_condition"]
    assert {k: v for k, v in a.items() if not k.startswith("uv")} == {k: v for k, v in b.items() if not k.startswith("uv")}, "parts match"
    assert a["uv_rotation_deg"] == 10.0 and b["uv_offset"] == [0.1, 0.5] and a["roughness_jitter"] == 1.1
    assert draws["alloy"] == before["alloy"] and draws["dome"] == before["dome"] and c["A"] == c["B"] and c["A"] in LOOK["surface_conditions"]
    assert fin["A"]["tint"] == fin["B"]["tint"] and fin["B"]["uv_rotation_deg"] == 200.0 and fin["A"]["rule"] == "materials-1.3"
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
    rgb = np.full((20, 20, 3), 88, np.uint8); at = lambda t: {"exposure": {"target_level": t}}
    assert exposure_wrong(rgb, at(87.6), LOOK) is None and "not at" in exposure_wrong(rgb, at(80.0), LOOK)
    assert "outside" in exposure_wrong(rgb, at(60.0), LOOK) and "outside" in exposure_wrong(rgb, at(117.5), LOOK)
    dots = np.full((20, 20, 3), 80, np.uint8); dots[::4, ::4] = 88                  # a pattern in step with the metered pixels
    assert exposure_wrong(dots, at(87.6), LOOK) is None


@pytest.mark.skipif(not (ROOT / "out/metal_sets/manifest.json").exists(), reason="library not fetched")
def test_the_library_on_disk_is_complete_and_leaves_out_what_the_user_dropped():
    m = load_metal_sets(CFG, ROOT); sets = {t["set"] for t in m["textures"]}; ids = [t["asset_id"] for t in m["textures"]]
    assert len(ids) == len(set(ids)) >= 300 and len(sets) >= 40 and set(m["conditions"]) == set(LOOK["surface_conditions"])
    out = {f"Metal{i:03d}" for i in (13, 18, 22, 23, 25, 26, 27, 28, 29, 30, 31, 32, 33, 36, 37, 39)} | {f"Metal{x}" for x in ("041B 041C 053C 054B 054C 055C 056A 056B 056C 059C 060C 062C 064".split())}
    assert not sets & out and not any(i.startswith(("Rust", "Painted")) for i in sets)
    for t in m["textures"]:
        for f in t["files"].values():
            assert (pathlib.Path(m["_dir"]) / f).stat().st_size > 0
