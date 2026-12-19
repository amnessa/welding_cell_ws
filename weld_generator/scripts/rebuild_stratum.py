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

`--reuse` (2026-12-18) resumes a run that was stopped: the index and manifest are written
only at the end, so a stopped run leaves scene folders no index lists. A seed whose folder
is complete (`writer.complete_scene_digest`: its scene.sha256 matches its files) is taken as
it is instead of being evaluated again (and gets its rule blocks if it was stopped before
them); every other seed is evaluated as usual, and a folder cut short mid-write is simply
written over. Seeds are deterministic, so the stratum and its rows are those of an
uninterrupted run; only the manifest's `seconds` counts this run alone (`reused` says how
many scenes it took over).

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
import os
import shutil
import sys
import time
from concurrent.futures import Future, ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from baselines.dataset import load_scene  # noqa: E402
from make_bench6b import (  # noqa: E402
    ATTEMPT_CAP, BASE_SEED, STRATA, _curved, _plate, source_seeds,
)
from weldgen.hashing import config_id, content_hash  # noqa: E402
from weldgen.mps import RULE_VERSION as MPS_VERSION, mps_rule  # noqa: E402
from weldgen.scene import SceneRejected  # noqa: E402
from weldgen.tacks import RULE_VERSION as TACK_VERSION, tack_rule  # noqa: E402
from weldgen.writer import complete_scene_digest, write_scene  # noqa: E402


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


def _write_atomic(path: Path, text: str) -> None:
    """Write `path` whole or not at all: a stop mid-write must not leave a cut-short index
    or manifest for a resumed run to trust (2026-12-18)."""
    tmp = path.with_name(path.name + ".part")
    tmp.write_text(text)
    os.replace(tmp, path)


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


@dataclass(frozen=True)
class _Reused:
    """A complete scene folder a stopped run of this command left (`--reuse`)."""
    path: Path
    digest: str


def _results(jt: str, name: str, seeds, workers: int, ready=None):
    """(seed, built, reason) in SEED ORDER; with workers > 1, evaluated ahead in a pool.
    `ready(seed)`, if given, returns a result to take without evaluating the seed (`--reuse`)
    or None. The caller stops iterating at its stop rule; what was evaluated past it is dropped.

    The look-ahead is 6 x workers seeds (3 x until 2026-12-18): one slow seed holds up the
    commit while the others run on, and at 3 x a 1.5 h box-saddle seed (a 2.24 M-point cloud)
    left 8 of 9 workers idle for an hour. Only the seeds running at the stop are wasted -
    queued ones are cancelled - so the cost of a longer queue is the memory of the results
    it holds."""
    def done(seed):
        return ready(seed) if ready is not None else None
    if workers <= 1:
        for seed in seeds:
            yield done(seed) or _evaluate(jt, name, seed)
        return
    ahead = 6 * workers
    with ProcessPoolExecutor(max_workers=workers) as ex:
        pending = []
        try:
            for seed in seeds:
                pending.append(done(seed) or ex.submit(_evaluate, jt, name, seed))
                if len(pending) >= ahead:
                    p = pending.pop(0)
                    yield p.result() if isinstance(p, Future) else p
            while pending:
                p = pending.pop(0)
                yield p.result() if isinstance(p, Future) else p
        finally:
            for f in pending:
                if isinstance(f, Future):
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
    ap.add_argument("--reuse", action="store_true",
                    help="resume a stopped run: take the complete scene folders it left instead "
                         "of evaluating their seeds again (same result)")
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

    ready, cid = None, None
    if args.reuse:
        cid = config_id((_plate(loader[1]) if loader[0] == "plate" else _curved(loader[1]))[0])

        def ready(seed):
            d = class_dir / f"{cid}-{seed:010d}"
            digest = complete_scene_digest(d) if d.is_dir() else None
            return (seed, _Reused(d, digest), None) if digest else None

    new_rows, emitted, attempts, reused, t0 = [], 0, 0, 0, time.time()
    cap = ATTEMPT_CAP * target
    results = _results(args.joint_type, name, source_seeds(args.joint_type, name, base_seed),
                       args.workers, ready)
    while not (emitted >= target or attempts >= cap):      # the builder's stop rule
        seed, built, reason = next(results)
        attempts += 1
        row = {"seed": seed, "source": name, "emitted": False}
        if built is None:
            row["reason"] = reason
        elif isinstance(built, _Reused):
            d = built.path
            row.update(emitted=True, scene_id=d.name)
            if args.rule_blocks:
                scene = json.loads((d / "scene.json").read_text())
                has = scene.get("mps") is not None and scene.get("tacks") is not None
                row["content_hash"] = built.digest if has else _apply_rule_blocks(d)
            emitted += 1
            reused += 1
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
    if args.reuse:
        listed = {r["scene_id"] for r in new_rows if r.get("emitted")}
        stray = sorted(p.name for p in class_dir.glob(f"{cid}-*") if p.name not in listed)
        if stray:
            print(f"WARNING: {len(stray)} folders of config {cid} are not in the index: "
                  f"{stray[:5]}{' ...' if len(stray) > 5 else ''}", flush=True)
    # seed order, as `make_bench6b.merge_indexes` writes it: the batch reads scenes in index
    # order (`scene_dirs`), so a rebuilt corpus lists its scenes as a fresh build would
    kept_rows = sorted([r for r in rows if r["source"] != name] + new_rows, key=lambda r: r["seed"])
    _write_atomic(class_dir / "index.jsonl", "".join(json.dumps(r) + "\n" for r in kept_rows))
    manifest["classes"][args.joint_type]["sources"][name] = {
        "config": list(loader), "residues": residues, "target": target,
        "emitted": emitted, "attempts": attempts,
        "seconds": round(time.time() - t0, 1), "workers": args.workers,
        "rebuilt": time.strftime("%Y-%m-%d"),
        **({"reused": reused} if args.reuse else {}),
        **({"rule_blocks": {"mps": MPS_VERSION, "tacks": TACK_VERSION, "applied": "at rebuild"}}
           if args.rule_blocks else {})}
    _write_atomic(root / "manifest.json", json.dumps(manifest, indent=2))
    status = "OK" if emitted >= target else "SHORT"
    print(f"[{args.joint_type}/{name}] {emitted}/{target} in {attempts} attempts "
          f"({time.time() - t0:.0f}s{f', {reused} reused' if args.reuse else ''}) {status}",
          flush=True)
    return 0 if emitted >= target else 1


if __name__ == "__main__":
    sys.exit(main())
