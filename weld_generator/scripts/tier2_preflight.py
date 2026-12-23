#!/usr/bin/env python3
"""What a tier-2 render of a corpus will draw, without rendering it: does any scene get lost?

    python scripts/tier2_preflight.py out/train_v1 --config configs/render/lab_v2_surface_clutter.yaml \
        --out <file>.jsonl [--workers 12] [--no-clutter] [--scenes butt/80c0b152-0003000176 ...]

`render_tier2.py` skips a scene that finds no place on any reconstructed table, and writes a view
no camera could be drawn for as `undrawable`. Both are decided by the draws alone, before Isaac
is asked for anything, so they can be known beforehand: this replays the same generators
(`render_rng` of the same ids) on every EMITTED scene of the corpus, in parallel on the CPU, and
writes one JSON line per scene - views drawn, the table, the clutter placed and what was not.
Rows already in `--out` made with the same render id are kept, so a stopped run resumes.
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import pathlib
import random
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(v, "1")

import numpy as np  # noqa: E402

from weldgen.geom import from_object  # noqa: E402
from weldgen.render.clutter import place_clutter  # noqa: E402
from weldgen.render.config import (SURFACE_SEED_DROP, base_config, load_backgrounds, load_clutter_assets, load_render_assets,  # noqa: E402
                                   load_render_config, render_id)
from weldgen.render.draws import draw_appearance, draw_views, near_limit, primary_seams, render_rng, retry_rng  # noqa: E402
from weldgen.render.look import load_metal_sets  # noqa: E402
from weldgen.render.surface import load_surfaces, place_surface  # noqa: E402

_G: dict = {}


def context(config: str) -> dict:
    """The config, its sets and its three render ids, as `render_tier2.main` computes them."""
    cfg = load_render_config(config)
    bgs = load_backgrounds(cfg, ROOT); assets = load_render_assets(cfg, ROOT)
    ca = load_clutter_assets(cfg, ROOT); surfaces = load_surfaces(cfg, ROOT)
    look = cfg.get("look"); sets = load_metal_sets(cfg, ROOT)
    rid = render_id(cfg, bgs, assets, ca, surfaces, sets); bcfg = base_config(cfg)
    layered = bool(cfg.get("clutter") or cfg.get("surface") or look or cfg.get("depth_range"))
    return {"cfg": cfg, "bgs": bgs, "assets": assets, "clutter_assets": ca, "surfaces": surfaces, "metal_assets": sets if look else assets,
            "metal_cfg": {**cfg["materials"], "look": look} if look else cfg["materials"], "rid": rid, "bcfg": bcfg,
            "base_rid": render_id(bcfg, bgs, assets) if layered else rid,
            "surf_rid": render_id(base_config(cfg, SURFACE_SEED_DROP), bgs, assets, None, surfaces) if cfg.get("surface") else None}


def _init(config: str, clutter: bool):
    _G.update(context(config), clutter=clutter)


def preflight(sd: str) -> dict:
    g = _G; sd = pathlib.Path(sd); t0 = time.time(); cfg = g["cfg"]
    scene = json.loads((sd / "scene.json").read_text())
    cloud = dict(np.load(sd / "cloud.npz")); npz = dict(np.load(sd / "seams.npz")); sid = scene["scene_id"]
    parts = [from_object(o) for o in scene["objects"]]; meshes = [p.mesh() for p in parts]
    rng = render_rng(sid, g["base_rid"]); draw_appearance(rng, g["bcfg"], scene, g["bgs"], g["assets"])
    seams = primary_seams(scene, npz)
    views = draw_views(rng, g["bcfg"], scene, seams, parts, None, retry=lambda k: retry_rng(sid, g["base_rid"], k),
                       near_mm=near_limit(cfg, scene))
    row = {"scene": f"{sd.parent.name}/{sd.name}", "render_id": g["rid"], "views": sum(v["view_kind"] != "undrawable" for v in views),
           "views_wanted": len(views)}
    surf = None
    if cfg.get("surface"):
        surf, rec = place_surface(render_rng(sid, g["surf_rid"] + "|surface"), cfg["surface"], scene, parts, meshes, views, cloud, seams,
                                  g["surfaces"])
        row["surface"] = surf.name if surf is not None else None
        if surf is None:
            row["tried"] = rec["tried"]
    if cfg.get("clutter") and g["clutter"] and (surf is not None or not cfg.get("surface")):
        _, c = place_clutter(render_rng(sid, g["rid"]), cfg["clutter"], scene, parts, meshes, views, cloud, seams, g["clutter_assets"],
                             g["metal_assets"], g["metal_cfg"], free_at=surf.free_at if surf is not None else None)
        row["clutter"] = {"drawn": c["n_drawn"], "placed": len(c["placed"]), "kinds": [p["kind"] for p in c["placed"]],
                          "nearest_part_mm": min((p["footprint_distance_mm"] for p in c["placed"]), default=None),
                          "most_of_one": max(collections.Counter(p.get("asset_id", p["kind"]) for p in c["placed"]).values(), default=0),
                          "skipped": [[s["kind"], s["reason"]] for s in c["skipped"]]}
    row["seconds"] = round(time.time() - t0, 1)
    return row


def emitted(corpus: pathlib.Path) -> list[pathlib.Path]:
    out = []
    for idx in sorted(corpus.glob("*/index.jsonl")):
        out += [idx.parent / r["scene_id"] for r in map(json.loads, idx.read_text().splitlines()) if r.get("emitted")]
    return out


def profile_of(sd) -> str:
    """The sensor profile of a scene folder."""
    return json.loads((pathlib.Path(sd) / "scene.json").read_text())["noise_model"]["profile"]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("corpus"); ap.add_argument("--config", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--no-clutter", action="store_true", help="views and surface only")
    ap.add_argument("--sample", type=int, default=0, help="only this many scenes, drawn at random (always the same ones)")
    ap.add_argument("--scenes", nargs="*", default=None, help="<joint type>/<scene id> (default: every emitted scene)")
    ap.add_argument("--profile", default=None, help="only the scenes of this sensor profile")
    args = ap.parse_args()
    corpus = pathlib.Path(args.corpus); out = pathlib.Path(args.out); rid = context(args.config)["rid"]
    dirs = [corpus / s for s in args.scenes] if args.scenes else emitted(corpus)
    if args.profile:
        dirs = [d for d in dirs if profile_of(d) == args.profile]
    if args.sample:
        dirs = random.Random(1).sample(dirs, min(args.sample, len(dirs)))
    rows = {}
    if out.exists():
        rows = {r["scene"]: r for r in map(json.loads, out.read_text().splitlines()) if r["render_id"] == rid and "error" not in r}
        out.write_text("".join(json.dumps(r) + "\n" for r in rows.values()))
    todo = [d for d in dirs if f"{d.parent.name}/{d.name}" not in rows]
    random.Random(0).shuffle(todo)                       # every stratum early: what fails shows in the first minutes
    print(f"render_id {rid}: {len(dirs)} scenes, {len(todo)} to check", flush=True); t0 = time.time()
    with ProcessPoolExecutor(args.workers, initializer=_init, initargs=(args.config, not args.no_clutter)) as ex, open(out, "a") as f:
        futs = {ex.submit(preflight, str(d)): f"{d.parent.name}/{d.name}" for d in todo}
        for n, fu in enumerate(as_completed(futs), 1):
            try:
                r = fu.result()
            except Exception as e:                       # noqa: BLE001 - a scene that breaks the draws must be named, not stop the run
                r = {"scene": futs[fu], "render_id": rid, "error": f"{type(e).__name__}: {e}"}
            rows[r["scene"]] = r; f.write(json.dumps(r) + "\n"); f.flush()
            if n % 200 == 0:
                print(f"  {n}/{len(todo)}  {time.time() - t0:.0f}s", flush=True)
    R = [rows[f"{d.parent.name}/{d.name}"] for d in dirs]
    bad = {"error": [r["scene"] for r in R if "error" in r],
           "no place on a table": [r["scene"] for r in R if "surface" in r and r["surface"] is None],
           "views missing": [r["scene"] for r in R if r.get("views", 0) != r.get("views_wanted", 0)]}
    for k, v in bad.items():
        print(f"{k}: {len(v)} {v[:12]}{' ...' if len(v) > 12 else ''}")
    print("tables:", dict(collections.Counter(r.get("surface") for r in R)))
    c = [r["clutter"] for r in R if "clutter" in r]
    if c:
        print("clutter placed / drawn:", sum(x["placed"] for x in c), "/", sum(x["drawn"] for x in c),
              "| scenes by number placed:", dict(sorted(collections.Counter(x["placed"] for x in c).items())))
        print("why not placed:", dict(collections.Counter(s[1] for x in c for s in x["skipped"])))
    return 1 if any(bad.values()) else 0


if __name__ == "__main__":
    sys.exit(main())
