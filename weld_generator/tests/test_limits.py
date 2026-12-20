"""The draw ranges of every benchmark stratum, held to `weldgen/limits.py` (LIMITS.md 3).

Decided 2026-12-17, after the audit found limits written as a standard's that were ours:
one table of the ranges with a source each, and a test that samples every stratum
against it. The draws are the cheap ones (the joint sampler; the curve and its solids),
not whole scenes, so several hundred per stratum cost a second or two.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from make_bench6b import CURVED_KEYS, STRATA, _curved, _plate  # noqa: E402
from weldgen.config import (  # noqa: E402
    DEFAULT_CONFIG, GAP_JUDGED_JOINTS, OPTIONAL_KEYS, classify_quality, groove_row_for,
    load_config, root_gap_limit, sample_joint,
)
from weldgen.constructors import (  # noqa: E402
    build_d29, en1993_box_on_chs_violations, en1993_chs_joint_violations,
)
from weldgen.d29 import draw_box_section, en10219_corner_band, sample_d29_seam  # noqa: E402
from weldgen.hashing import config_id  # noqa: E402
from weldgen.limits import DRAW_LIMITS, measure_curved, measure_plate, violations  # noqa: E402
from weldgen.rng import Streams  # noqa: E402

N = 400
ALL = [(jt, name) for jt, sources in STRATA.items() for name, *_ in sources]


def _draws(jt: str, name: str, n: int = N):
    """`n` kept draws of one stratum, measured."""
    _, loader, _, _, keep = next(s for s in STRATA[jt] if s[0] == name)
    out, seed = [], 7_000_000
    while len(out) < n:
        seed += 1
        st = Streams(seed)
        if loader[0] == "plate":
            cfg, _ = _plate(loader[1])
            spec, _, joint_type = sample_joint(cfg, st)
            if keep is not None and spec.prep == "square":      # the grooved stratum
                continue
            out.append(measure_plate(spec, joint_type))
        else:
            cfg, _ = _curved(loader[1])
            draw = sample_d29_seam(st["seam_curve"], config=loader[1],
                                   limits=cfg.get("hollow_section_limits"),
                                   tilt_max_deg=cfg.get("pipe_tilt_max_deg"))
            built = build_d29(draw, st["joint_config"])
            if loader[1] == 4 and en1993_chs_joint_violations(built["realization"]):
                continue                                         # scene_curved's gate
            if loader[1] == 9 and en1993_box_on_chs_violations(built["realization"]):
                continue
            out.append(measure_curved(built))
    return out


def test_the_table_has_every_stratum_and_a_source_on_every_row():
    assert set(DRAW_LIMITS) == {f"{jt}/{name}" for jt, name in ALL}
    for stratum, rows in DRAW_LIMITS.items():
        names = [q for q, *_ in rows]
        assert len(names) == len(set(names)), stratum
        for q, lo, hi, src in rows:
            assert lo < hi and src.strip(), (stratum, q)
            assert src.startswith("ours") or any(
                s in src for s in ("ISO 9692-1", "ISO 5817", "EN 10219-2", "EN 1993-1-8")), src


@pytest.mark.parametrize("jt,name", ALL)
def test_every_draw_of_a_stratum_is_inside_its_table(jt, name):
    stratum = f"{jt}/{name}"
    draws = _draws(jt, name)
    for m in draws:
        assert violations(stratum, m) == []
    # ... and the table is not wider than the draws: a stale row that no draw comes near
    # is as wrong as one a draw breaks. Envelope rows (fit-up, the saddle's ratios, the
    # mixed groove rows) are exempt by name; the uniform ones must be filled.
    envelope = {"linear_misalignment_mm", "angular_misalignment_deg", "root_gap_mm",
                "branch_d_over_t", "main_d_over_t", "root_face_mm", "groove_angle_deg",
                "main_wall_mm", "branch_wall_mm", "wall_mm", "span_mm", "band_width_mm",
                "corner_r_over_wall", "short_side_over_wall", "depth_ratio",
                "side_ratio"}
    for q, lo, hi, _ in DRAW_LIMITS[stratum]:
        vals = np.concatenate([np.atleast_1d(m[q]) for m in draws if q in m])
        assert vals.size, (stratum, q, "is in the table and never measured")
        if q in envelope:
            continue
        slack = 0.1 * (hi - lo)
        assert vals.min() <= lo + slack and vals.max() >= hi - slack, \
            (stratum, q, float(vals.min()), float(vals.max()), lo, hi)


# ---------------------------------------------------------------- EN 10219-2, EN 1993-1-8

def test_box_profile_corner_radius_is_drawn_from_en_10219_2_table_3():
    assert en10219_corner_band(6.0) == (1.6, 2.4)
    assert en10219_corner_band(6.01) == (2.0, 3.0)
    assert en10219_corner_band(10.0) == (2.0, 3.0)
    assert en10219_corner_band(10.01) == (2.4, 3.6)
    rng = np.random.default_rng(3)
    seen = set()
    for _ in range(500):
        s = draw_box_section(rng, "EN")
        lo, hi = en10219_corner_band(s["wall_mm"])
        assert lo <= s["corner_r_mm"] / s["wall_mm"] <= hi
        assert s["wall_mm"] >= 2.5                              # EN 1993-1-8 7.1.1(5)
        assert s["corner_r_mm"] > s["wall_mm"]                  # the bore keeps a radius
        assert s["corner_r_mm"] < 0.5 * min(s["tube_w_mm"], s["tube_h_mm"])
        seen.add(lo)
    assert seen == {1.6, 2.0}                                   # walls of 3 to 8 mm
    with pytest.raises(ValueError):
        draw_box_section(rng, "DIN")


def test_without_the_key_the_box_profile_is_the_draw_the_stored_corpora_were_made_with():
    """`hollow_section_limits` absent = the old stream, value for value."""
    a, b = np.random.default_rng(11), np.random.default_rng(11)
    s = draw_box_section(a, None)
    w, h = b.uniform(60.0, 160.0), b.uniform(60.0, 160.0)
    rc = b.uniform(8.0, 0.25 * min(w, h))
    assert (s["tube_w_mm"], s["tube_h_mm"], s["corner_r_mm"]) == (w, h, rc)
    assert "wall_mm" not in s
    assert a.uniform() == b.uniform()                           # and the stream is in step


def test_a_pipe_to_pipe_joint_outside_en_1993_1_8_is_not_emitted():
    from weldgen.scene_curved import OutsideStandardRange, generate_curved_scene
    ok = {"main_radius_mm": 60.0, "main_wall_mm": 5.0, "branch_radius_mm": 30.0,
          "branch_wall_mm": 4.0, "tilt_deg": 20.0}
    assert en1993_chs_joint_violations(ok) == []
    for change, word in (({"main_wall_mm": 2.3}, "d0/t0"), ({"main_wall_mm": 13.0}, "d0/t0"),
                         ({"branch_radius_mm": 10.0}, "d1/d0"),
                         ({"branch_wall_mm": 1.0}, "d1/t1"), ({"tilt_deg": 65.0}, "brace angle"),
                         ({"main_wall_mm": 26.0, "main_radius_mm": 200.0,
                           "branch_radius_mm": 100.0}, "chord wall")):
        assert any(word in v for v in en1993_chs_joint_violations({**ok, **change})), change
    # the draws: only the chord's slenderness can leave the range, and rarely
    cfg, _ = _curved(4)
    bad_seed, n_bad, n = None, 0, 3000
    for seed in range(7_100_000, 7_100_000 + n):
        st = Streams(seed)
        built = build_d29(sample_d29_seam(st["seam_curve"], config=4), st["joint_config"])
        v = en1993_chs_joint_violations(built["realization"])
        if v:
            assert len(v) == 1 and v[0].startswith("d0/t0"), v
            n_bad += 1
            bad_seed = bad_seed or seed
    assert 0 < n_bad < 0.01 * n
    with pytest.raises(OutsideStandardRange):
        generate_curved_scene(cfg, bad_seed)


# ---------------------------------------------------------------- the quality level

def test_a_butt_joint_is_not_judged_by_the_fillet_gap_row():
    t, a = 6.0, 4.2
    over = 3.0 * root_gap_limit(t, a, "D")
    assert "butt" not in GAP_JUDGED_JOINTS
    assert classify_quality(t, 0.0, 0.0, over, a, "butt") == "B"
    for jt in GAP_JUDGED_JOINTS:
        assert classify_quality(t, 0.0, 0.0, over, a, jt) == "below_D"
    assert classify_quality(t, 0.0, 0.0, over, a) == "below_D"          # default: a fillet
    assert classify_quality(t, 99.0, 0.0, 0.0, a, "butt") == "below_D"  # misalignment still does


# ---------------------------------------------------------------- the grooved sampler

def test_with_the_key_a_groove_is_drawn_for_the_thickness_the_joint_has():
    cfg = load_config(str(ROOT / "configs" / "grooved_butt.yaml"))
    assert cfg["groove_at_joint_thickness"] is True
    old = {k: v for k, v in cfg.items() if k != "groove_at_joint_thickness"}
    n_new = n_old_off = 0
    for seed in range(7_200_000, 7_200_000 + 1500):
        spec, _, _ = sample_joint(cfg, Streams(seed))
        if spec.groove and spec.groove["kind"] != "single_U":
            n_new += 1
            assert spec.t_A == spec.t_B
            assert groove_row_for(spec.groove, spec.t_A) == spec.groove["iso_ref"]
        spec, _, _ = sample_joint(old, Streams(seed))
        if spec.groove and spec.groove["kind"] != "single_U":
            n_old_off += groove_row_for(spec.groove, spec.t_A) != spec.groove["iso_ref"]
    assert n_new > 300
    assert n_old_off > 0          # the old draw is what LIMITS.md A11 describes


# ---------------------------------------------------------------- identity of the corpora

#: Strata whose stored scenes must keep their ids (`config_id` is the first 8 characters
#: of a scene id).
UNCHANGED = {("T", "circle"), ("T", "saddle"), ("T", "swept_path"),
             ("butt", "line_square"), ("butt", "arc"), ("corner", "line"), ("lap", "line")}
#: Strata re-identified on 2026-12-17: their presets set a geometry key.
REBUILT = {("T", "line"), ("edge", "line"), ("butt", "line_grooved"), ("T", "rounded_rect"),
           ("T", "ellipse")}
#: Strata added on 2026-12-17 (the box profile with a cut end).
NEW = {("T", "rounded_rect_cut"), ("T", "box_saddle")}


def test_optional_keys_are_not_defaults():
    """A new default would change `config_id` for every corpus on disk."""
    for k in OPTIONAL_KEYS:
        assert k not in DEFAULT_CONFIG
    assert CURVED_KEYS == {3: {"pipe_tilt_max_deg": 30.0}, 5: {"hollow_section_limits": "EN"}}
    assert UNCHANGED | REBUILT | NEW == set(ALL)
    assert not UNCHANGED & REBUILT and not NEW & (UNCHANGED | REBUILT)


@pytest.mark.skipif(not (ROOT / "out" / "bench_phase4").exists(),
                    reason="tier-1 benchmark not on disk")
def test_every_stored_stratum_carries_its_presets_config_id():
    """Since the regeneration of 2026-12-17/19 the benchmark on disk is the presets' own:
    the unchanged strata kept their ids, the rebuilt and the new ones carry the new ones.
    A changed default or preset key shows here as a stratum that no longer matches."""
    import json
    bench = ROOT / "out" / "bench_phase4"
    stored: dict[tuple[str, str], set[str]] = {}
    for jt in STRATA:
        for ln in (bench / jt / "index.jsonl").read_text().splitlines():
            r = json.loads(ln)
            if r.get("emitted"):
                stored.setdefault((jt, r["source"]), set()).add(r["scene_id"][:8])
    assert set(stored) == set(ALL)
    for jt, name in ALL:
        _, loader, *_ = next(s for s in STRATA[jt] if s[0] == name)
        cfg, _ = _plate(loader[1]) if loader[0] == "plate" else _curved(loader[1])
        assert stored[(jt, name)] == {config_id(cfg)}, (jt, name, stored[(jt, name)], config_id(cfg))
    # the rebuilt strata left their old ids behind (LIMITS.md section 4)
    retired = {"9a8eb697", "86e9af7f", "c7bd0d37", "ed86df2a", "1ce3c6d2"}
    assert not retired & {i for ids in stored.values() for i in ids}


def test_the_tilted_pipe_is_drawn_to_its_new_top_and_the_old_draw_is_kept_without_the_key():
    from weldgen.d29 import _config_3
    for s in range(200):
        new = _config_3(np.random.default_rng(s), 30.0)[1]["tilt_deg"]
        old = _config_3(np.random.default_rng(s))[1]["tilt_deg"]
        assert 10.0 <= new <= 30.0 and 10.0 <= old <= 40.0
        # one uniform on the same stream: the new tilt is the old one's quantile, rescaled
        assert abs((new - 10.0) / 20.0 - (old - 10.0) / 30.0) < 1e-9
