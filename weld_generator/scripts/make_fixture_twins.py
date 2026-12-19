#!/usr/bin/env python3
"""Build the D12 fixture-twin corpus of a `make_bench6b.py` corpus: `<base>_fx`.

For every stratum of the base corpus, replay exactly the seeds the base EMITTED under the
same config with `fixture_present: true`. `twin_key` is computed over the geometry keys
only, so each twin has bit-identical workpiece geometry and seam truth and differs in
placement, camera and the fixture; `run_phase4_batch.py`'s fixture chunks pair the arms on
it. Seeds the fixture arm rejects (a fixture contact can close a seam, or occlude the last
visible one) are recorded as rejected, never backfilled - the pair count is a result.

All twelve strata since 2026-10-19 (user request). Until then only the six PLATE strata had
twins and the curved families kept the fixture off (patch_phase6b); `scene_curved` now
places the table under the lowest part - flat under a base plate or strip, along a line
under the saddle's main pipe (`contact_mode: "line"`, SCHEMA 2.4.0) - and keeps the pose
z-preserving (no tilt), which the offset curves of families 5 and 6 require.

Usage:
    python scripts/make_fixture_twins.py out/bench_phase4                 # all strata -> out/bench_phase4_fx
    python scripts/make_fixture_twins.py out/bench_phase4 --only curved --append
        # add the curved twins to an existing plate-only `_fx` corpus; plate twins untouched
    python scripts/make_fixture_twins.py out/bench_phase4 --append --replace \
        --sources T/line,edge/line --archive out/bench_phase4_fx_pre_limits
        # after rebuild_stratum.py: retire those sources' twins (rows out of the index,
        # folders to the archive) and replay them from the rebuilt base (2026-12-17)

`--reuse` (2026-12-18) resumes a run that was stopped. Index rows and manifest are written
only at the end, so a stopped run leaves twin folders no index lists - and, with
`--replace`, sources whose old rows it already retired. A seed whose twin folder is complete
(`writer.complete_scene_digest`) is taken as it is instead of being replayed; every other
seed is replayed, a folder cut short mid-write simply written over. A `--replace` source
with no rows left whose retired rows are already in the archive is recorded as replaced, as
the stopped run would have recorded it. The rows are those of an uninterrupted run; the
manifest's `seconds` counts this run alone and `reused` says how many twins it took over.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from make_bench6b import STRATA, _curved, _plate  # noqa: E402
from weldgen.hashing import config_id  # noqa: E402
from weldgen.scene import SceneRejected  # noqa: E402
from weldgen.writer import complete_scene_digest, write_scene  # noqa: E402


def _write_atomic(path: Path, text: str) -> None:
    """Write `path` whole or not at all: a stop mid-write must not leave a cut-short index or
    manifest - a source with some rows reads as done to `--append` (2026-12-18)."""
    tmp = path.with_name(path.name + ".part")
    tmp.write_text(text)
    os.replace(tmp, path)


def _replay(jt: str, name: str, loader: list, seeds: list[int], class_dir: str,
            reuse: bool = False):
    """One source: replay its emitted seeds with the fixture on. Returns the index rows
    (and, last, how many twins `reuse` took from complete folders instead of replaying)."""
    cfg, gen = _plate(loader[1]) if loader[0] == "plate" else _curved(loader[1])
    cfg["fixture_present"] = True
    keep = next(k for n, ld, *_r, k in STRATA[jt] if n == name)
    cid = config_id(cfg)                     # the scene id is f"{cid}-{seed:010d}"
    rows, t0, reused = [], time.time(), 0
    for seed in seeds:
        row = {"seed": seed, "source": name, "emitted": False}
        d = Path(class_dir) / f"{cid}-{seed:010d}"
        if reuse and d.is_dir() and complete_scene_digest(d):
            scene = json.loads((d / "scene.json").read_text())
            row.update(emitted=True, scene_id=scene["scene_id"], twin_key=scene["twin_key"])
            rows.append(row)
            reused += 1
            continue
        try:
            scene, arrays = gen(cfg, seed)
        except SceneRejected as e:
            row["reason"] = type(e).__name__
        else:
            if keep is not None and not keep(scene):
                row["reason"] = "filtered_by_source_predicate"
            else:
                write_scene(Path(class_dir), scene, arrays)
                row.update(emitted=True, scene_id=scene["scene_id"], twin_key=scene["twin_key"])
        rows.append(row)
    return jt, name, rows, round(time.time() - t0, 1), reused


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("base")
    ap.add_argument("--out", default=None)
    ap.add_argument("--only", choices=("all", "plate", "curved"), default="all",
                    help="which strata to replay (default all twelve)")
    ap.add_argument("--append", action="store_true",
                    help="add to an existing _fx corpus; sources already in its index are skipped")
    ap.add_argument("--workers", type=int, default=6, help="processes; seeds are replayed in parallel")
    ap.add_argument("--sources", default=None,
                    help="comma list of joint_type/source to replay (default: every source --only selects)")
    ap.add_argument("--replace", action="store_true",
                    help="with --append and --sources: retire those sources' twins first, then replay them")
    ap.add_argument("--archive", default=None,
                    help="with --replace: move the retired twins here (DIR/<joint_type>/) instead of deleting them")
    ap.add_argument("--reuse", action="store_true",
                    help="resume a stopped run: take the complete twin folders it left instead of "
                         "replaying their seeds (same rows)")
    args = ap.parse_args()
    base = Path(args.base)
    out = Path(args.out) if args.out else base.parent / (base.name + "_fx")
    if out.exists() and any(out.iterdir()) and not args.append:
        sys.exit(f"{out} exists and is not empty - refusing to mix corpora (use --append)")
    wanted = None if args.sources is None else {tuple(s.split("/")) for s in args.sources.split(",")}
    if args.replace and not (args.append and wanted):
        sys.exit("--replace needs --append and --sources")
    man_path = out / "manifest.json"
    manifest = (json.loads(man_path.read_text()) if args.append and man_path.exists()
                else {"twin_of": str(base), "fixture_present": True, "classes": {}})

    replaced = []
    for jt, name in sorted(wanted or []) if args.replace else []:
        idx = out / jt / "index.jsonl"
        rows = [json.loads(ln) for ln in idx.read_text().splitlines()] if idx.exists() else []
        old = [r for r in rows if r["source"] == name]
        if not old:
            # a stopped --replace run already retired them: rows gone, rows and twins archived
            arch_rows = Path(args.archive or "") / jt / f"index_{name}_retired.jsonl"
            if args.reuse and args.archive and arch_rows.exists():
                manifest.get("classes", {}).get(jt, {}).get("sources", {}).pop(name, None)
                replaced.append(f"{jt}/{name}")
                print(f"[{jt}/{name}] retired by the stopped run (rows in {arch_rows})", flush=True)
            continue
        if args.archive:
            arch = Path(args.archive) / jt
            arch.mkdir(parents=True, exist_ok=True)
            with open(arch / f"index_{name}_retired.jsonl", "a") as f:
                for r in old:
                    f.write(json.dumps(r) + "\n")
        for r in old:
            d = out / jt / r["scene_id"] if r.get("emitted") else None
            if d is None or not d.exists():
                continue
            if args.archive:
                dest = Path(args.archive) / jt / r["scene_id"]
                if dest.exists():
                    sys.exit(f"{dest} exists - refusing to overwrite an archived twin")
                shutil.move(str(d), str(dest))
            else:
                shutil.rmtree(d)
        _write_atomic(idx, "".join(json.dumps(r) + "\n" for r in rows if r["source"] != name))
        manifest.get("classes", {}).get(jt, {}).get("sources", {}).pop(name, None)
        replaced.append(f"{jt}/{name}")
        print(f"[{jt}/{name}] retired {sum(1 for r in old if r.get('emitted'))} twins"
              f"{' (moved to ' + args.archive + ')' if args.archive else ''}", flush=True)

    jobs = []
    for jt, sources in STRATA.items():
        if wanted is not None and jt not in {j for j, _ in wanted}:
            continue
        base_rows = [json.loads(ln) for ln in (base / jt / "index.jsonl").read_text().splitlines()]
        idx = out / jt / "index.jsonl"
        have = ({json.loads(ln)["source"] for ln in idx.read_text().splitlines()}
                if args.append and idx.exists() else set())
        (out / jt).mkdir(parents=True, exist_ok=True)
        for name, loader, *_ in sources:
            kind = loader[0]
            if args.only != "all" and kind != args.only:
                continue
            if wanted is not None and (jt, name) not in wanted:
                continue
            if name in have:
                print(f"[{jt}/{name}] already in {idx} - skipped")
                continue
            seeds = [r["seed"] for r in base_rows if r["source"] == name and r.get("emitted")]
            jobs.append((jt, name, list(loader), seeds, str(out / jt)))
    print(f"{len(jobs)} sources, {sum(len(j[3]) for j in jobs)} seeds, {args.workers} workers", flush=True)

    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        # one job per SEED (2026-12-17; was one per source): every seed is replayed and writes
        # only its own folder, so the seeds of a source run in parallel and their rows are
        # reassembled in seed order - the index is the one the per-source run wrote
        futs = [[ex.submit(_replay, jt, name, loader, [s], cdir, args.reuse) for s in seeds]
                for jt, name, loader, seeds, cdir in jobs]
        results = []
        for (jt, name, *_), fs in zip(jobs, futs):        # submission order: deterministic index
            parts = [f.result() for f in fs]
            rows = [r for p in parts for r in p[2]]
            sec = round(sum(p[3] for p in parts), 1)      # summed per-seed seconds
            reused = sum(p[4] for p in parts)
            results.append((jt, name, rows, sec, reused))
            print(f"[{jt}/{name}] {sum(r['emitted'] for r in rows)}/{len(rows)} twins ({sec:.0f}s"
                  f"{f', {reused} reused' if args.reuse else ''})", flush=True)

    loaders = {(jt, n): ld for jt, srcs in STRATA.items() for n, ld, *_ in srcs}
    appended: dict[str, list[str]] = {}
    for jt, name, rows, sec, reused in results:
        appended.setdefault(jt, []).extend(json.dumps(row) + "\n" for row in rows)
        cls = manifest["classes"].setdefault(jt, {"sources": {}})
        cls["sources"][name] = {"config": list(loaders[(jt, name)]), "base_seeds": len(rows),
                                "emitted": sum(r["emitted"] for r in rows), "seconds": sec,
                                **({"reused": reused} if args.reuse else {})}
    manifest.setdefault("history", []).append(
        {"utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "only": args.only,
         "append": bool(args.append), "sources": [f"{jt}/{n}" for jt, n, *_ in results],
         **({"reuse": True} if args.reuse else {}),
         **({"replaced": replaced, "archive": args.archive} if replaced else {})})
    for jt, lines in appended.items():         # each class index rewritten whole, then the manifest
        idx = out / jt / "index.jsonl"
        _write_atomic(idx, (idx.read_text() if idx.exists() else "") + "".join(lines))
    _write_atomic(man_path, json.dumps(manifest, indent=2))
    print("done:", out)


if __name__ == "__main__":
    main()
