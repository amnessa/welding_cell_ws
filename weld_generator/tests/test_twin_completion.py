"""A fixture twin for a scene whose first draw left none (2026-12-22): `view_retries`,
`turn_over_on_fixture`, `pose_retries` (`config.OPTIONAL_KEYS`, `make_fixture_twins.py --complete`).

Claims: without the keys the seed is rejected as before; with them it gives a scene with the
geometry of its fixture-off twin (`twin_key`), resting on the table, its weld visible; and a seed
the first draw served is not changed by them.
"""
import json
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))

from make_bench6b import STRATA, _plate  # noqa: E402
from make_fixture_twins import COMPLETION  # noqa: E402
from weldgen.geom import from_object  # noqa: E402
from weldgen.scene import NoSeamsFound, NoVisibleSeams, generate_scene  # noqa: E402


def _cfg(jt, source, **keys):
    cfg, _ = _plate(next(s[1] for s in STRATA[jt] if s[0] == source)[1])
    cfg.update(keys)
    return cfg


@pytest.mark.parametrize("jt,source,seed,why,how", [
    ("corner", "line", 2000001, NoVisibleSeams, "camera_redraws"),
    ("butt", "line_square", 2000012, NoSeamsFound, "turned_over"),
    ("butt", "line_square", 2000324, NoSeamsFound, "pose_redraws"),
])
def test_a_rejected_seed_gets_the_twin_of_its_own_geometry(jt, source, seed, why, how):
    with pytest.raises(why):
        generate_scene(_cfg(jt, source, fixture_present=True), seed)
    s, arrays = generate_scene(_cfg(jt, source, fixture_present=True, **COMPLETION), seed)
    off, _ = generate_scene(_cfg(jt, source), seed)
    assert s["twin_key"] == off["twin_key"] and s["fit"] == off["fit"] and s["config_id"] != off["config_id"]
    assert [o["dims_mm"] for o in s["objects"] if o["role"] == "workpiece"] == [o["dims_mm"] for o in off["objects"]]
    assert s["provenance"].get(how)
    table = next(o for o in s["objects"] if o["role"] == "fixture"); T = np.asarray(table["T_world_part"])
    up = T[:3, 2] * np.sign(T[2, 2]); top = T[:3, 3] + up * table["dims_mm"][2] / 2
    low = min(((from_object(o).mesh().vertices - top) @ up).min() for o in s["objects"] if o["role"] == "workpiece")
    assert abs(low) < 1e-6, "the assembly rests on the table"
    assert (np.asarray(s["camera"]["T_world_cam"])[:3, 3] - top) @ up > 0, "the camera is over the table"
    assert max(q["visible_fraction"] for q in s["seams"] if q["weldable"] and q["matches_joint_type"]) >= 0.1


def test_a_seed_the_first_draw_served_is_the_same_scene_with_the_keys():
    row = next(r for r in map(json.loads, open(ROOT / "out" / "bench_phase4_fx" / "corner" / "index.jsonl"))
               if r.get("emitted") and "completed" not in r) if (ROOT / "out" / "bench_phase4_fx").exists() else {"seed": 2000007}
    a, xa = generate_scene(_cfg("corner", "line", fixture_present=True), row["seed"])
    b, xb = generate_scene(_cfg("corner", "line", fixture_present=True, **COMPLETION), row["seed"])
    for k in ("camera", "seams", "objects", "T_world_joint", "fit", "twin_key"):
        assert a[k] == b[k], k
    assert all(np.array_equal(xa[k], xb[k]) for k in xa) and set(xa) == set(xb)
