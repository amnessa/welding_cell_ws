#!/usr/bin/env python3
"""Is a corpus's tier-2 render complete and whole? One answer per EMITTED scene of its index.

    python scripts/tier2_audit.py out/train_v1 --config configs/render/lab_v3.yaml [--quick] [--todo FILE]

A scene is done when its `render.json` carries the config's render id, `views` holds every view of
the config with every file named there present, `render.sha256` is the digest of what is stored
(`writer.verify_render`: each view's hashed layers are read back and compared) and the twin gate
passed; its clutter keeps the config's rules (how many, how many of the same, how far from the parts);
and every view shows a part in its object mask.
Everything else is listed by what is wrong with it. `--quick` leaves out reading the images
back (seconds instead of minutes). `--todo FILE` writes the scene folders still to render, one per
line, strata interleaved, so that a part of the set is always a balanced one.
`--config-for PROFILE=FILE` (repeatable): the scenes of that sensor profile must carry the render id of
FILE instead; `--only PROFILE` audits the scenes of one profile. train_v1 since 2026-12-23:
`--config configs/render/lab_v3.yaml --config-for stereo_poor=configs/render/lab_v3_range.yaml
--config-for d435=configs/render/lab_v3_range.yaml`.
Exit code 0 only when every scene is done.
"""
from __future__ import annotations

import argparse
import collections
import itertools
import json
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from tier2_preflight import context, emitted, profile_of  # noqa: E402
from weldgen.config import SENSOR_PROFILES as PROFILES  # noqa: E402
from weldgen.render.conventions import LABEL_ENV, LABEL_NONE  # noqa: E402
from weldgen.render.look import METER_STEP  # noqa: E402
from weldgen.render.writer import _sha, verify_render  # noqa: E402


def exposure_wrong(rgb: np.ndarray, view: dict, look: dict) -> str | None:
    """A view whose stored image is not at the level its exposure aimed for, or aimed for one the rule cannot draw.
    Read on the pixels the exposure was metered on: a fine regular pattern (the holes of the welding table) can put
    the mean of the whole image a level or two beside theirs (T/d5d2f807-0003002278 view 6: 113.7 for 115.8)."""
    e = look["exposure"]; t = view["exposure"]["target_level"]
    m = float((rgb[::METER_STEP, ::METER_STEP, :3] @ np.array([0.299, 0.587, 0.114])).mean())
    if not e["level"][0] - 0.01 <= t <= e["level"][1] + 0.05:
        return "exposure target outside the rule"
    return "image not at its exposure target" if abs(m - t) > 1.5 else None


def clutter_wrong(r: dict) -> str | None:
    """What the placed clutter breaks of its own config's rules: how many, how many of the same, how near a part."""
    c = r["config"].get("clutter"); placed = r["draws"].get("clutter", {}).get("placed", [])
    if not c or not r["draws"]["clutter"].get("present"):
        return None
    if c.get("max_same"):
        if not int(c["count"][0]) <= len(placed) <= int(c["count"][1]):
            return f"clutter: {len(placed)} objects"
        if max(collections.Counter(p.get("asset_id", p["kind"]) for p in placed).values()) > int(c["max_same"]):
            return "clutter: too many of the same"
    if any(p["footprint_distance_mm"] < float(c["clearance_mm"]) - 1e-6 for p in placed):
        return "clutter: nearer to a part than the clearance"
    return None


def range_wrong(r: dict) -> str | None:
    """A drawn view whose nearest workpiece point is inside the blind zone plus the margin of its own config."""
    block = r["config"].get("depth_range")
    if not block:
        return None
    near = block["margin_mm"] + PROFILES[r["views"][0]["sensor"]["profile"]]["min_z_mm"]
    bad = [v["view"] for v in r["views"] if v["view_kind"] == "drawn" and not v.get("nearest_part_mm", 0.0) >= near - 1e-6]
    return "a view nearer than the sensor's range" if bad else None


def partless(r: dict) -> str | None:
    """A view whose parts had no pixel when it was exposed: its object mask came back empty (`render/replicator.py`)."""
    bad = [v["view"] for v in r["views"] if "exposure" in v and v["exposure"].get("part_level") is None]
    return "no part in the object mask" if bad else None


def check(rid: str, n_views: int, quick: bool, sd: str, by_profile: dict | None = None, only: str | None = None) -> tuple[str, str]:
    """(scene folder, "done", "" when the scene is not asked for, or what is wrong). `by_profile`: other render ids by sensor profile."""
    d = pathlib.Path(sd)
    try:
        prof = profile_of(d) if only or by_profile else None
        if only and prof != only:
            return sd, ""
        rid = (by_profile or {}).get(prof, rid)
        if not (d / "render.json").exists() or not (d / "render.sha256").exists():
            return sd, "not rendered"
        r = json.loads((d / "render.json").read_text())
        if r.get("render_id") != rid:
            return sd, "another render id"
        if len((d / "render.sha256").read_text().strip()) != 64:
            return sd, "render.sha256 damaged"
        views = [v for v in r["views"] if v.get("view_kind") != "undrawable"]
        if len(views) != n_views:
            return sd, f"{len(views)} of {n_views} views"
        for v in views:
            vd = d / "views" / str(v["view"])
            for f in ("rgb.png", "depth.png", "depth_valid.png", "mask_seam.png", "mask_tack.png", "mask_object.png", "mask_clutter.png",
                      "view.json"):
                if not (vd / f).exists() or (vd / f).stat().st_size == 0:
                    return sd, f"file missing or empty: {f}"
        if not (r.get("twin_gate") or {}).get("pass"):
            return sd, "twin gate failed"
        if clutter_wrong(r) or range_wrong(r) or partless(r):
            return sd, clutter_wrong(r) or range_wrong(r) or partless(r)
        if not quick:
            ok, why = verify_render(d)
            if not ok:
                return sd, f"hash: {why}"[:80]
            for v in views:
                m = np.asarray(Image.open(d / "views" / str(v["view"]) / "mask_object.png"))
                if not ((m != LABEL_NONE) & (m != LABEL_ENV)).any():
                    return sd, "no part in the object mask"
            for v in views:                                  # the colour is not in the digest: compared with its own hash
                rgb = np.asarray(Image.open(d / "views" / str(v["view"]) / "rgb.png"))
                if _sha(rgb) != v["rgb_sha256"]:
                    return sd, "rgb damaged"
                if "look" in r["config"] and exposure_wrong(rgb, v, r["config"]["look"]):
                    return sd, exposure_wrong(rgb, v, r["config"]["look"])
    except Exception as e:                                   # noqa: BLE001 - a file cut short by a power failure
        return sd, f"unreadable: {type(e).__name__}"
    return sd, "done"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("corpus"); ap.add_argument("--config", required=True)
    ap.add_argument("--config-for", action="append", default=[], metavar="PROFILE=FILE", help="another config for the scenes of one sensor profile")
    ap.add_argument("--only", default=None, metavar="PROFILE", help="audit only the scenes of this sensor profile")
    ap.add_argument("--quick", action="store_true"); ap.add_argument("--todo", default=None)
    ap.add_argument("--workers", type=int, default=8)
    args = ap.parse_args()
    c = context(args.config); rids = {}
    for pf in args.config_for:
        prof, f = pf.split("=", 1); rids[prof] = context(f)["rid"]
        if prof not in PROFILES:
            ap.error(f"unknown sensor profile {prof!r}")
    dirs = [str(d.resolve()) for d in emitted(pathlib.Path(args.corpus))]
    with ProcessPoolExecutor(args.workers) as ex:
        res = dict(ex.map(partial(check, c["rid"], int(c["cfg"]["views"]), args.quick, by_profile=rids, only=args.only), dirs, chunksize=16))
    res = {d: w for d, w in res.items() if w}; dirs = [d for d in dirs if d in res]
    n = collections.Counter(res.values()); done = n.pop("done", 0)
    ids = c["rid"] + "".join(f", {p} {i}" for p, i in rids.items())
    print(f"render id {ids}: {done} of {len(dirs)} scenes done" + ("" if args.quick else ", images read back and hashes compared"))
    for why, k in n.most_common():
        print(f"  {why}: {k}  e.g. {next('/'.join(s.split('/')[-2:]) for s, w in res.items() if w == why)}")
    if args.todo:
        by = collections.defaultdict(list)
        for d in dirs:
            if res[d] != "done":
                by[d.rsplit("-", 1)[0]].append(d)
        mixed = [d for group in itertools.zip_longest(*by.values()) for d in group if d is not None]
        pathlib.Path(args.todo).write_text("".join(d + "\n" for d in mixed))
    return 0 if done == len(dirs) else 1


if __name__ == "__main__":
    sys.exit(main())
