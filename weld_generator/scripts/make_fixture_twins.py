#!/usr/bin/env python3
"""Build the D12 fixture-twin corpus of a `make_bench6b.py` corpus: `<base>_fx`.

For every stratum of the base corpus, replay exactly the seeds the base EMITTED under the
same config with `fixture_present: true`. `twin_key` is computed over the geometry keys
only, so each twin has bit-identical workpiece geometry and seam truth and differs in
placement, camera and the fixture; `run_phase4_batch.py`'s fixture chunks pair the arms on
it. Seeds the fixture arm rejects (a fixture contact can close a seam, or occlude the last
visible one) are recorded as rejected, not backfilled with other seeds - the pair count is a
result. Since 2026-12-22 `--complete` gives each of those its twin after all (user request: one
fixtured scene per fixtureless scene): the same seed and the same geometry, with the camera,
the side up, or the pose on the table drawn again (`config.OPTIONAL_KEYS`: `view_retries`,
`turn_over_on_fixture`, `pose_retries`). Those twins carry a config id of their own and their
index rows say what the first draw failed on (`completed`), so the yield stays readable.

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

    python scripts/make_fixture_twins.py out/bench_phase4 --complete
        # twins for the rejected seeds of an existing `_fx` corpus; every other row untouched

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


#: what `--complete` allows on top of the source's config
COMPLETION = {"view_retries": 200, "turn_over_on_fixture": True, "pose_retries": 50}


def _complete(jt: str, row: dict, loader: list, class_dir: str) -> dict:
    """The index row of a rejected seed's twin, drawn with `COMPLETION`; the row as it was if even
    that finds none."""
    if loader[0] != "plate":
        return row                            # the curved builder has no such keys (and rejects none of its seeds)
    cfg, gen = _plate(loader[1])
    cfg.update(fixture_present=True, **COMPLETION)
    keep = next(k for n, ld, *_r, k in STRATA[jt] if n == row["source"])
    try:
        scene, arrays = gen(cfg, row["seed"])
    except SceneRejected:
        return row
    if keep is not None and not keep(scene):
        return row
    write_scene(Path(class_dir), scene, arrays)
    how = {k: scene["provenance"][k] for k in ("camera_redraws", "turned_over", "pose_redraws") if k in scene["provenance"]}
    return {"seed": row["seed"], "source": row["source"], "emitted": True, "scene_id": scene["scene_id"],
            "twin_key": scene["twin_key"], "completed": {"first_draw": row["reason"], **how}}


def complete(base: Path, out: Path, workers: int) -> int:
    """`--complete`: a twin for every rejected row of `out`. Returns how many are still without one."""
    loaders = {(jt, n): list(ld) for jt, srcs in STRATA.items() for n, ld, *_ in srcs}
    index = {jt: [json.loads(ln) for ln in (out / jt / "index.jsonl").read_text().splitlines()] for jt in STRATA}
    jobs = [(jt, i, r) for jt, rows in index.items() for i, r in enumerate(rows) if not r.get("emitted")]
    print(f"{len(jobs)} seeds without a twin, {workers} workers", flush=True)
    with ProcessPoolExecutor(max_workers=workers) as ex:
        futs = [ex.submit(_complete, jt, r, loaders[(jt, r["source"])], str(out / jt)) for jt, _, r in jobs]
        for (jt, i, _), f in zip(jobs, futs):
            index[jt][i] = f.result()
    man_path = out / "manifest.json"; manifest = json.loads(man_path.read_text())
    for jt, rows in index.items():
        base_key = {(r["source"], r["seed"]): json.loads((base / jt / r["scene_id"] / "scene.json").read_text())["twin_key"]
                    for r in map(json.loads, (base / jt / "index.jsonl").read_text().splitlines())
                    if r.get("emitted") and any("completed" in q and q["seed"] == r["seed"] for q in rows)}
        for r in rows:
            if "completed" in r and base_key.get((r["source"], r["seed"])) != r["twin_key"]:
                sys.exit(f"{jt} {r['scene_id']}: twin_key is not that of its fixture-off scene")
        _write_atomic(out / jt / "index.jsonl", "".join(json.dumps(r) + "\n" for r in rows))
        for name, src in manifest["classes"].get(jt, {}).get("sources", {}).items():
            mine = [r for r in rows if r["source"] == name]
            src["emitted"] = sum(bool(r.get("emitted")) for r in mine)
            if any("completed" in r for r in mine):
                src["completed"] = sum("completed" in r for r in mine)
    left = sum(not r.get("emitted") for rows in index.values() for r in rows)
    manifest.setdefault("history", []).append({"utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "complete": True,
                                               "keys": COMPLETION, "completed": len(jobs) - left, "left": left})
    _write_atomic(man_path, json.dumps(manifest, indent=2))
    print(f"completed {len(jobs) - left} of {len(jobs)}; {left} still without a twin")
    return left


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
    ap.add_argument("--complete", action="store_true",
                    help="give the rejected seeds of an existing _fx corpus their twins (camera, side or pose drawn again)")
    args = ap.parse_args()
    base = Path(args.base)
    out = Path(args.out) if args.out else base.parent / (base.name + "_fx")
    if args.complete:
        sys.exit(1 if complete(base, out, args.workers) else 0)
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
