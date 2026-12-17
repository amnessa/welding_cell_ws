#!/usr/bin/env python3
"""Regenerate ONE source stratum of a `make_bench6b.py` corpus in place.

Written for the 2026-09-07 grooved-butt fix: `configs/grooved_butt.yaml` gained the D28
outline keys (geometry keys -> new config_id -> new scene ids), so the `butt/line_grooved`
stratum of `out/bench_phase4` must be regenerated while every other stratum stays
byte-identical. The old stratum's scene ids are saved next to the manifest
(`retired_<jt>_<source>_<date>_scene_ids.json`; undated before 2026-12-17) so the
Phase 4 batch rows computed on them can be labelled as the pre-fix stratum (the user
ruled the methods are NOT re-run on it: the groove, which is what defeats them, did not
change - only the plate outline).

Same seed policy as the builder (`make_bench6b.source_seeds`): the source walks its own
residues modulo the class stride from the corpus's base seed (read from its manifest:
`train_v1` was built from 3 000 000), rejected seeds recorded never backfilled, source
predicate applied. Refuses to run if the class index does not contain the source, unless
`--add` says the source is new to the corpus (the two box-profile strata of 2026-12-17);
then nothing is retired.

`--workers N` (2026-12-17) evaluates seeds in N processes and COMMITS them in seed order with
the sequential stop rule (target emitted, or the attempt cap), so the stratum, its index
rows and its manifest counts are those of the sequential run; seeds evaluated past the stop
are discarded unwritten. `--archive DIR` moves the retired scene folders (renders included)
to `DIR/<joint_type>/` with their index rows, instead of deleting them.

The presets leave `emit_*` off, as the corpora were built, so a new scene has no `mps` /
`tacks` block. `--rule-blocks` applies them scene by scene as it is written - the per-scene
step of `scripts/apply_rule_blocks.py`, on the scene read back from disk, so the result is
that script's - and writes the index rows' `content_hash`; a rebuilt stratum is then
complete (and render-ready: the tier-2 tack mask reads `tacks`) the moment it is built.
Without it, run `apply_rule_blocks.py` on the corpus afterwards.

Usage:
    python scripts/rebuild_stratum.py out/bench_phase4 butt line_grooved
    python scripts/rebuild_stratum.py out/bench_phase4 T box_saddle --add
    python scripts/rebuild_stratum.py out/train_v1 T ellipse --workers 12 --archive out/train_v1_pre_limits
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from baselines.dataset import load_scene  # noqa: E402
from make_bench6b import (  # noqa: E402
    ATTEMPT_CAP, BASE_SEED, STRATA, _curved, _plate, source_seeds,
)
from weldgen.hashing import content_hash  # noqa: E402
from weldgen.mps import RULE_VERSION as MPS_VERSION, mps_rule  # noqa: E402
from weldgen.scene import SceneRejected  # noqa: E402
from weldgen.tacks import RULE_VERSION as TACK_VERSION, tack_rule  # noqa: E402
from weldgen.writer import write_scene  # noqa: E402


def _apply_rule_blocks(d: Path) -> str:
    """`apply_rule_blocks.py`'s per-scene step on a scene as written; returns the new digest."""
    scene, arrays = load_scene(d)
    scene["mps"] = mps_rule(scene)
    scene["tacks"] = tack_rule(scene, arrays)
    (d / "scene.json").write_text(json.dumps(scene, indent=2, sort_keys=True, allow_nan=False))
    digest = content_hash(scene, arrays)
    (d / "scene.sha256").write_text(digest + "\n")
    return digest


_GEN: dict = {}


def _evaluate(jt: str, name: str, seed: int):
    """One seed of one source, in a worker: (seed, (scene, arrays) or None, reason)."""
    if (jt, name) not in _GEN:
        _, loader, _, _, keep = next(s for s in STRATA[jt] if s[0] == name)
        cfg, gen = (_plate(loader[1]) if loader[0] == "plate" else _curved(loader[1]))
        _GEN[(jt, name)] = (cfg, gen, keep)
    cfg, gen, keep = _GEN[(jt, name)]
    try:
        scene, arrays = gen(cfg, seed)
    except SceneRejected as e:
        return seed, None, type(e).__name__
    if keep is not None and not keep(scene):
        return seed, None, "filtered_by_source_predicate"
    return seed, (scene, arrays), None


def _results(jt: str, name: str, seeds, workers: int):
    """(seed, built, reason) in SEED ORDER; with workers > 1, evaluated ahead in a pool.
    The caller stops iterating at its stop rule; what was evaluated past it is dropped."""
    if workers <= 1:
        for seed in seeds:
            yield _evaluate(jt, name, seed)
        return
    ahead = 3 * workers
    with ProcessPoolExecutor(max_workers=workers) as ex:
        pending = []
        try:
            for seed in seeds:
                pending.append(ex.submit(_evaluate, jt, name, seed))
                if len(pending) >= ahead:
                    yield pending.pop(0).result()
            while pending:
                yield pending.pop(0).result()
        finally:
            for f in pending:
                f.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("corpus")
    ap.add_argument("joint_type")
    ap.add_argument("source")
    ap.add_argument("--add", action="store_true",
                    help="the source is new to this corpus: build it, retire nothing")
    ap.add_argument("--workers", type=int, default=1,
                    help="evaluate seeds in N processes; committed in seed order (same result)")
    ap.add_argument("--archive", default=None,
                    help="move retired scene folders here (DIR/<joint_type>/) instead of deleting them")
    ap.add_argument("--rule-blocks", action="store_true",
                    help="apply the mps / tacks rule blocks to each new scene (apply_rule_blocks.py's step)")
    args = ap.parse_args()
    root = Path(args.corpus)
    class_dir = root / args.joint_type
    manifest = json.loads((root / "manifest.json").read_text())
    per_family = manifest.get("per_family")
    sources = STRATA[args.joint_type]
    # the corpus's own base: train_v1 was built from 3 000 000, not BASE_SEED
    base_seed = int(manifest.get("base_seed") or BASE_SEED)
    entry = next((s for s in sources if s[0] == args.source), None)
    if entry is None:
        sys.exit(f"no source {args.source!r} in class {args.joint_type!r}")
    name, loader, residues, target, keep = entry
    if per_family is not None:
        target = per_family

    rows = [json.loads(ln) for ln in (class_dir / "index.jsonl").read_text().splitlines()]
    old = [r for r in rows if r["source"] == name]
    if not old and not args.add:
        sys.exit(f"index has no rows for source {name!r} - refusing (--add builds a "
                 f"source that is new to the corpus)")
    if old and args.add:
        sys.exit(f"--add: the index already has rows for source {name!r} - refusing")
    old_ids = [r["scene_id"] for r in old if r.get("emitted")]
    # dated: `run_phase4_batch.py --retire` names its row archive after this file's stem, and
    # the 2026-09-07 grooved rebuild's undated file (and archive) must not be overwritten
    ids_file = root / f"retired_{args.joint_type}_{name}_{time.strftime('%Y-%m-%d')}_scene_ids.json"
    if old and ids_file.exists() and json.loads(ids_file.read_text())["scene_ids"] != old_ids:
        sys.exit(f"{ids_file} exists for other scenes - refusing to overwrite it")
    if old:
        ids_file.write_text(
            json.dumps({"retired_at": time.strftime("%Y-%m-%d"), "source": name,
                        "joint_type": args.joint_type, "scene_ids": old_ids}, indent=2))
    if args.archive and old:
        arch = Path(args.archive) / args.joint_type
        arch.mkdir(parents=True, exist_ok=True)
        af = arch / f"index_{name}_retired.jsonl"
        have = set(af.read_text().splitlines()) if af.exists() else set()   # a rerun after an interruption
        with open(af, "a") as f:
            for r in old:
                if json.dumps(r) not in have:
                    f.write(json.dumps(r) + "\n")
    for sid in old_ids:
        d = class_dir / sid
        if not d.exists():
            continue
        if args.archive:
            dest = Path(args.archive) / args.joint_type / sid
            if dest.exists():
                sys.exit(f"{dest} exists - refusing to overwrite an archived scene")
            shutil.move(str(d), str(dest))
        else:
            shutil.rmtree(d)
    where = f" (moved to {args.archive})" if args.archive else ""
    print(f"retired {len(old_ids)} scenes of {args.joint_type}/{name}{where}", flush=True)

    new_rows, emitted, attempts, t0 = [], 0, 0, time.time()
    cap = ATTEMPT_CAP * target
    results = _results(args.joint_type, name, source_seeds(args.joint_type, name, base_seed),
                       args.workers)
    while not (emitted >= target or attempts >= cap):      # the builder's stop rule
        seed, built, reason = next(results)
        attempts += 1
        row = {"seed": seed, "source": name, "emitted": False}
        if built is None:
            row["reason"] = reason
        else:
            scene, arrays = built
            d = write_scene(class_dir, scene, arrays)
            row.update(emitted=True, scene_id=scene["scene_id"])
            if args.rule_blocks:
                row["content_hash"] = _apply_rule_blocks(d)
            emitted += 1
        new_rows.append(row)
        if attempts % 25 == 0:
            print(f"  [{args.joint_type}/{name}] {emitted}/{target} after {attempts} seeds "
                  f"({time.time() - t0:.0f}s)", flush=True)
    results.close()                     # drops the seeds evaluated past the stop
    # seed order, as `make_bench6b.merge_indexes` writes it: the batch reads scenes in index
    # order (`scene_dirs`), so a rebuilt corpus lists its scenes as a fresh build would
    kept_rows = sorted([r for r in rows if r["source"] != name] + new_rows, key=lambda r: r["seed"])
    with open(class_dir / "index.jsonl", "w") as f:
        for r in kept_rows:
            f.write(json.dumps(r) + "\n")
    manifest["classes"][args.joint_type]["sources"][name] = {
        "config": list(loader), "residues": residues, "target": target,
        "emitted": emitted, "attempts": attempts,
        "seconds": round(time.time() - t0, 1), "workers": args.workers,
        "rebuilt": time.strftime("%Y-%m-%d"),
        **({"rule_blocks": {"mps": MPS_VERSION, "tacks": TACK_VERSION, "applied": "at rebuild"}}
           if args.rule_blocks else {})}
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2))
    status = "OK" if emitted >= target else "SHORT"
    print(f"[{args.joint_type}/{name}] {emitted}/{target} in {attempts} attempts "
          f"({time.time() - t0:.0f}s) {status}", flush=True)
    return 0 if emitted >= target else 1


if __name__ == "__main__":
    sys.exit(main())
