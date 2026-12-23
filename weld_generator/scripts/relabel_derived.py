#!/usr/bin/env python3
"""Recompute the DERIVED joint labels of a stored corpus from its stored geometry.

Four labels of `scene.json` are functions of the geometry already on disk, so a change
to their rule needs no regeneration (the D8 pattern, as `apply_rule_blocks.py`):

    joint.iso_9692_ref          the ISO 9692-1 row(s) the joint, thickness, angle and gap
                                satisfy (`scene._iso_9692_ref`; grooved butts: `groove.iso_ref`)
    fit.throat_thickness_mm     0.7 x the thinnest MATERIAL thickness (the gauge)
    joint.quality_level         `config.classify_quality` on the stored fit-up
    seams[].iso_2553            the ISO 2553 welding symbol of each weld seam
                                (`weldgen/symbols.py`, schema 2.4.1; a scene that gains
                                the field takes that `schema_version`)

It also carries a RENAME, which is no rule at all: the sensor profile `d435i` is `d435`
since 2026-12-23 (`noise_model.profile`; the lab camera is a D435, the numbers are the same). A scene of that
profile takes `schema_version` 2.6.0, which names it.

Written for the audit of 2026-12-17 (docs/LIMITS.md): the row labels paired rows of
different joints and named rows whose gap the scene did not have; the single-U groove
named a row it is not; arc-butt scenes read the band width as the plate thickness; and
a butt joint's level was set by ISO 5817 no. 617, the gap row of FILLET welds (a butt's
level now comes from its misalignments alone: `config.GAP_JUDGED_JOINTS`).

DRY RUN BY DEFAULT: prints what would change, per stratum, and writes nothing.
`--write` rewrites `scene.json`, `scene.sha256` and the index row's `content_hash`.
Identity is kept (`scene_id`, `twin_key`); the arrays are untouched, so a rendered
scene's `views/` stay valid. Idempotent.

Usage:
    python scripts/relabel_derived.py out/bench_phase4 out/bench_phase4_fx
    python scripts/relabel_derived.py out/train_v1 --write
"""

from __future__ import annotations

import argparse
import collections
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from weldgen.config import classify_quality, groove_row_for  # noqa: E402
from weldgen.hashing import PROFILE_ID_NAMES, content_hash  # noqa: E402
from weldgen.scene import _iso_9692_ref  # noqa: E402
from weldgen.symbols import weld_symbol  # noqa: E402
from weldgen.tacks import _member_gauge_mm  # noqa: E402

#: The schema version that introduced `seams[].iso_2553`.
SYMBOL_SCHEMA_VERSION = "2.4.1"
#: The schema version that names the profile `d435`.
PROFILE_SCHEMA_VERSION = "2.6.0"
_ABSENT = object()

RULE = "derived-labels-2026-12-17+profile-d435-2026-12-23"

#: Sensor profile names as stored before -> as they are now.
RENAMED_PROFILES = {old: new for new, old in PROFILE_ID_NAMES.items()}


def relabel(scene: dict) -> dict[str, tuple]:
    """Apply the current rules to one scene IN PLACE. Returns `{label: (old, new)}` for
    every label that changed."""
    j, fit = scene["joint"], scene["fit"]
    work = [o for o in scene["objects"] if o.get("role", "workpiece") == "workpiece"]
    gauges = [_member_gauge_mm(o) for o in work]
    t_min = float(min(gauges))
    changed: dict[str, tuple] = {}

    def put(block: dict, key: str, new, label: str):
        old = block.get(key)
        same = (abs(old - new) < 1e-9) if isinstance(old, float) and isinstance(new, float) \
            else old == new
        if not same:
            changed[label] = (old, new)
            block[key] = new

    curved = j.get("seam_family") not in (None, "line")
    if curved:
        ref = None                                  # ISO 9692-1 has no branch or band rows
    elif j.get("groove"):
        g = j["groove"]
        if g["kind"] == "single_U":                 # [ours]: it names no row
            put(g, "iso_ref", None, "groove.iso_ref")
        ref = groove_row_for(g, t_min)
    else:
        by_id = {o["id"]: o for o in work}
        ref = _iso_9692_ref(j["type"], float(j["included_angle_deg"]),
                            float(by_id["A"]["thickness_mm"]), float(by_id["B"]["thickness_mm"]),
                            j.get("prep", "square"), float(fit["root_gap_mm"]))
    put(j, "iso_9692_ref", ref, "iso_9692_ref")

    throat = 0.7 * t_min
    put(fit, "throat_thickness_mm", throat, "throat_thickness_mm")
    put(j, "quality_level",
        classify_quality(t_min, float(fit["linear_misalignment_mm"]),
                         float(fit["angular_misalignment_deg"]), float(fit["root_gap_mm"]),
                         throat, j["type"]), "quality_level")

    nm = scene.get("noise_model") or {}
    if nm.get("profile") in RENAMED_PROFILES:
        put(nm, "profile", RENAMED_PROFILES[nm["profile"]], "noise_model.profile")
    if nm.get("profile") in PROFILE_ID_NAMES \
            and _version(scene["schema_version"]) < _version(PROFILE_SCHEMA_VERSION):
        put(scene, "schema_version", PROFILE_SCHEMA_VERSION, "schema_version")

    # the welding symbols read the throat and the gap, so they come last
    new = [weld_symbol(j, fit, s) for s in scene["seams"]]
    if any(s.get("iso_2553", _ABSENT) != n for s, n in zip(scene["seams"], new)):
        had = sum(1 for s in scene["seams"] if s.get("iso_2553"))
        changed["iso_2553"] = (f"{had} symbols", f"{sum(1 for n in new if n)} symbols")
        for s, n in zip(scene["seams"], new):
            s["iso_2553"] = n
        if _version(scene["schema_version"]) < _version(SYMBOL_SCHEMA_VERSION):
            scene["schema_version"] = SYMBOL_SCHEMA_VERSION
    return changed


def _version(v: str) -> tuple[int, ...]:
    return tuple(int(x) for x in v.split("."))


def _stratum(scene: dict) -> str:
    j = scene["joint"]
    fam = j.get("seam_family") or "line"
    if j["type"] == "butt" and fam == "line":
        fam = "line_grooved" if j.get("prep", "square") != "square" else "line_square"
    return f'{j["type"]}/{fam}'


def _one(d: str, write: bool) -> tuple[str, dict[str, tuple], str | None]:
    """One scene: its stratum, what changes, and (with `write`) its new content hash.
    The arrays are read only for a scene that changes; the hash needs them, nothing else does."""
    from baselines.dataset import load_scene
    sd = Path(d)
    scene = json.loads((sd / "scene.json").read_text())
    key = _stratum(scene)
    changed = relabel(scene)
    if not changed or not write:
        return key, changed, None
    digest = content_hash(scene, load_scene(sd)[1])
    for name, text in (("scene.json", json.dumps(scene, indent=2, sort_keys=True, allow_nan=False)),
                       ("scene.sha256", digest + "\n")):
        tmp = sd / (name + ".tmp")
        tmp.write_text(text)
        os.replace(tmp, sd / name)
    return key, changed, digest


def run(root: Path, write: bool, workers: int = 6) -> dict:
    moves: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
    seen: collections.Counter = collections.Counter()
    touched: collections.Counter = collections.Counter()
    for class_dir in sorted(p for p in root.iterdir() if (p / "index.jsonl").exists()):
        rows = [json.loads(ln) for ln in (class_dir / "index.jsonl").read_text().splitlines()
                if ln.strip()]
        emitted = [r for r in rows if r.get("emitted")]
        dirty = False
        with ProcessPoolExecutor(max_workers=workers) as ex:
            done = ex.map(_one, [str(class_dir / r["scene_id"]) for r in emitted],
                          [write] * len(emitted), chunksize=4)
            for row, (key, changed, digest) in zip(emitted, done):
                seen[key] += 1
                if not changed:
                    continue
                touched[key] += 1
                for label, (old, new) in changed.items():
                    if label == "throat_thickness_mm":
                        moves[key]["throat_thickness_mm changed"] += 1
                    elif label == "iso_2553":
                        moves[key]["iso_2553 written"] += 1
                    else:
                        moves[key][f"{label}: {old} -> {new}"] += 1
                if write:
                    row["content_hash"] = digest
                    dirty = True
        if dirty:
            with open(class_dir / "index.jsonl", "w") as f:
                for r in rows:
                    f.write(json.dumps(r) + "\n")
    for key in sorted(seen):
        print(f"\n{root.name}  {key}: {touched[key]} of {seen[key]} scenes change")
        for what, n in sorted(moves[key].items(), key=lambda kv: (-kv[1], kv[0])):
            print(f"    {n:5d}  {what}")
    if write:
        mf = root / "manifest.json"
        manifest = json.loads(mf.read_text()) if mf.exists() else {}
        manifest.setdefault("relabels", []).append(
            {"rule": RULE, "at": time.strftime("%Y-%m-%dT%H:%M:%S"),
             "scenes_changed": int(sum(touched.values()))})
        mf.write_text(json.dumps(manifest, indent=2))
    return {"seen": int(sum(seen.values())), "changed": int(sum(touched.values()))}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("roots", nargs="+")
    ap.add_argument("--write", action="store_true",
                    help="rewrite the scenes (default: report only)")
    ap.add_argument("--workers", type=int, default=6)
    args = ap.parse_args()
    for r in args.roots:
        s = run(Path(r), args.write, args.workers)
        verb = "rewritten" if args.write else "would change (dry run, nothing written)"
        print(f"\n{r}: {s['changed']} of {s['seen']} scenes {verb}")


if __name__ == "__main__":
    main()
