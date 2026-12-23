"""The `depth_range:` option (render/draws.py, range-0.1): no drawn camera stands so near that the sensor cannot see the parts."""
import json
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts")); sys.path.insert(0, str(ROOT / "tests"))

from test_tier2_writer import _cfg, _fake_backgrounds, _scene_with_seam  # noqa: E402
from tier2_audit import range_wrong  # noqa: E402
from weldgen.config import SENSOR_PROFILES  # noqa: E402
from weldgen.render.config import SURFACE_SEED_DROP, base_config, load_render_config, render_id  # noqa: E402
from weldgen.render.draws import RANGE_RULE, draw_views, near_limit, render_rng, retry_rng  # noqa: E402

V3 = load_render_config(ROOT / "configs/render/lab_v3.yaml"); RANGE = load_render_config(ROOT / "configs/render/lab_v3_range.yaml")


def _views(near=None, n=8, **dv):
    cfg = _cfg(); cfg["drawn_views"] = {**cfg["drawn_views"], **dv}
    scene, seams, parts, T = _scene_with_seam()
    prim = {0: (seams["seam_0"].astype(float), seams["seam_0_approach"].astype(float))}
    return parts, T, draw_views(render_rng("s", "r"), cfg, scene, prim, parts, n_views=n, retry=lambda k: retry_rng("s", "r", k), near_mm=near)


def _nearest(parts, v):
    T = np.asarray(v["T_world_cam"], float)
    return min(float(((np.asarray(p.mesh().vertices, float) - T[:3, 3]) @ T[:3, 2]).min()) for p in parts)


def test_the_margin_is_on_top_of_the_profiles_blind_zone():
    lim = {p: near_limit(RANGE, {"noise_model": {"profile": p, **m}}) for p, m in SENSOR_PROFILES.items()}
    assert lim == {"d435": 300.0, "stereo_good": 220.0, "stereo_poor": 420.0}
    assert near_limit(V3, {"noise_model": SENSOR_PROFILES["d435"]}) is None
    with pytest.raises(ValueError, match="depth_range rule"):
        near_limit({"depth_range": {"rule": RANGE_RULE + "x", "margin_mm": 20.0}}, {"noise_model": SENSOR_PROFILES["d435"]})


def test_no_part_point_is_nearer_and_the_camera_only_moves_back():
    parts, T, old = _views(); _, _, new = _views(near=420.0)
    assert new[0] == old[0] and new[0]["T_world_cam"] == T.tolist(), "view 0 is the tier-1 camera"
    assert min(_nearest(parts, v) for v in old[1:]) < 420.0, "the test must need the rule"
    for v in new[1:]:
        assert v["view_kind"] == "drawn" and _nearest(parts, v) >= 420.0 - 1e-6
        assert v["nearest_part_mm"] == pytest.approx(_nearest(parts, v))
        assert v["standoff_mm"] > v["standoff_before_range_mm"] if "standoff_before_range_mm" in v else v["nearest_part_mm"] >= 420.0
    a, b = old[1], new[1]                       # the first drawn view: same draws, further back on the same line
    assert [a[k] for k in ("elevation_deg", "azimuth_deg", "roll_deg", "framing_frac", "aim_mm")] == [
        b[k] for k in ("elevation_deg", "azimuth_deg", "roll_deg", "framing_frac", "aim_mm")]
    np.testing.assert_allclose(np.asarray(a["T_world_cam"])[:3, :3], np.asarray(b["T_world_cam"])[:3, :3])


def test_a_limit_that_binds_nowhere_changes_no_camera():
    _, _, old = _views(); _, _, new = _views(near=1.0)
    assert [v["T_world_cam"] for v in old] == [v["T_world_cam"] for v in new]


def test_a_short_seam_far_away_is_retried_with_fewer_pixels_not_lost():
    px = _views(near=420.0, n=6)[2]; need = max(v["best_primary_seam_px"] for v in px[1:]) + 1
    new = _views(near=420.0, n=6, min_seam_px=need, max_attempts=2)[2]
    late = [v for v in new[1:] if v.get("draw_stream") == "retry" and "min_seam_px" in v]
    assert all(v["view_kind"] == "drawn" for v in new[1:]) and late
    for v in late:
        assert v["min_seam_px"] == int(np.ceil(need * v["standoff_before_range_mm"] / v["standoff_mm"])) <= v["best_primary_seam_px"]


def test_the_option_moves_no_seed_and_has_its_own_render_id():
    bg = _fake_backgrounds(); sf = {"set_hash": "s"}
    assert render_id(base_config(RANGE), bg) == render_id(base_config(V3), bg), "same cameras, alloys, domes"
    assert render_id(base_config(RANGE, SURFACE_SEED_DROP), bg, None, None, sf) == render_id(base_config(V3, SURFACE_SEED_DROP), bg, None, None, sf), "same tables"
    assert render_id(RANGE, bg) != render_id(V3, bg)
    assert {k: v for k, v in RANGE.items() if not k.startswith("_") and k != "depth_range"} == {k: v for k, v in V3.items() if not k.startswith("_")}


def test_the_audit_names_a_view_inside_the_blind_zone():
    def r(near, kind="drawn", block=True):
        return {"config": {"depth_range": {"margin_mm": 20.0}} if block else {}, "views": [
            {"view": 0, "view_kind": "tier1", "sensor": {"profile": "stereo_poor"}}, {"view": 1, "view_kind": kind, **({"nearest_part_mm": near} if near else {})}]}
    assert range_wrong(r(420.0)) is None and range_wrong(r(100.0, block=False)) is None
    assert range_wrong(r(419.0)) == range_wrong(r(None)) == "a view nearer than the sensor's range"
    json.dumps(r(1.0))
