#!/usr/bin/env python3
"""Record Phase 9 configurations AGAIN, offline, from their own captures (2026-12-17).

    phase9_rebuild.py T_saddle__S76__rest T_saddle__S42__rest   # these
    phase9_rebuild.py --all                                     # every recorded one
    phase9_rebuild.py --all --out /tmp/check                    # into another folder, to compare first
    phase9_rebuild.py --all --dry-run                           # print what would come out, write nothing

A recorded folder is derived data: the capture it came from (scripts/foundationpose_results/
multiview/<stamp>/: the views, the one-view poses, the camera poses) is kept. When the
refinement or the seams improve, the folder is made again from that capture with the
CURRENT code, the way the cell would have made it:

  1. the refinement replayed on the capture's planned views, as `refine_pose` runs it (the
     configuration's held parts held, the camera offset estimated and recorded, not taken out);
  2. the seams and tacks at the refined poses, as the node picks them: two exact plates by their
     joint (`plate_joints`), everything else from the meshes (`mesh_seams`); then the tack rule;
  3. `phase9_record.add`, as after a capture, with the note it had plus where it came from.

Nothing is captured and the robot is not used. The capture folder is not changed: the new
refine_result.json goes to a temporary folder beside links to the capture's files.

Run with the project's virtual environment (trimesh, Open3D):
    env -u AMENT_PREFIX_PATH -u PYTHONPATH /workspaces/welding_cell_ws/.venv/bin/python scripts/phase9_rebuild.py --all
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "scripts")]

import phase9_record as rec  # noqa: E402
from admittance_control import mesh_seams as ms  # noqa: E402
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control import multiview_refine as mr  # noqa: E402
from admittance_control import plate_joints as pj  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402


def recorded(out: Path) -> dict[str, dict]:
    """{configuration id: its real.json} for every recorded folder under `out`."""
    found = {}
    for f in sorted(Path(out).glob("*/*/*/real.json")):
        d = json.loads(f.read_text())
        found[d["id"]] = d
    return found


def rebuild(c: dict, old: dict, results_root: Path, out: Path, models: Path, dry_run: bool) -> dict:
    """One configuration made again from its capture. Returns a summary."""
    stamp = old["capture"]["stamp"]
    cap_dir = results_root / "multiview" / stamp
    if not (cap_dir / "capture.json").is_file():
        raise SystemExit(f"{c['id']}: its capture {cap_dir} is not there")
    cap = mc.load_capture(cap_dir)
    hold = tuple(p["model"] for p in c["parts"] if p.get("hold"))
    used = old["capture"].get("views_used_for_refinement")
    kinds = ("planned",) if used is not None and len(used) < len(cap.views) else None
    # stand_on_plate: as run_phase9_capture.sh sets it, the parts of these configurations touch
    cfg = mr.RefineConfig(hold=hold, online_selfcal=False, online_selfcal_min_mm=float("inf"), stand_on_plate=True)
    t0 = time.time()
    rp = mc.refine_capture(cap, models, cfg, kinds=kinds)
    report = mc.format_replay(rp)
    objects = [(r.name, r.T) for r in rp.results]          # a refused part: r.T is its pose as registered
    exact = pj.exact_entries(models, [n for n, _ in objects])
    more, registered = {}, objects
    if exact is not None and len(objects) == 2:
        method = "plates"
        q = pj.seams_of(objects, exact)
        seams, access, objects = q["seams"], q["access"], q["objects"]
        tacks = sfr.compute_tacks(q["parts"], seams, scene_id=c["id"])
        more = {"joint": q["joint"],
                "objects_registered": [{"model": n, "pose_static": np.asarray(T, float).tolist()} for n, T in registered]}
    else:
        method = "mesh"
        parts = ms.placed_meshes(objects, models, pose_units="m")
        access = ms.default_access(pose_tol_mm=10.0)
        seams = ms.compute_seams(parts, access)
        tacks = sfr.compute_tacks(None, seams, scene_id=c["id"], objects=ms.scene_objects(parts))
    summary = {"id": c["id"], "capture": stamp, "seconds": round(time.time() - t0, 1),
               "parts": [{"model": r.name, "accepted": r.accepted, "held": r.held, "turned": r.turned,
                          "settled": r.settled} for r in rp.results],
               "seams": [(s["role"], s["weldable"], s["reject_reason"], s["closed"], round(s["length_mm"], 1),
                          [round(v, 1) for v in next(iter(s["fitup_mm"].values()))] if s["fitup_mm"] else None) for s in seams],
               "tacks": len(tacks["tacks"]), "tacks_before": len(old["tacks"]["list"])}
    if dry_run:
        return summary
    with tempfile.TemporaryDirectory(prefix="phase9_rebuild_") as tmp:
        tmp = Path(tmp)
        capture, results = tmp / stamp, tmp / "results"
        capture.mkdir()
        results.mkdir()
        for f in cap_dir.iterdir():                      # the capture as it is, but its refinement result
            if f.name != "refine_result.json":
                (capture / f.name).symlink_to(f.resolve())
        views_used = [int(r.meta.get("k", i)) for i, r in enumerate(rp.raw_views or cap.views)]
        mc.save_result(capture, rp.results, rp.diag, report, views_used)
        (results / "welding_seams.json").write_text(json.dumps({
            "method": method, "registry": None, "access": access, "frame": cap.assembly.get("static_frame", "base_link"),
            "units": "mm", "objects": [{"model": n, "pose_static": np.asarray(T, float).tolist()} for n, T in objects],
            **more, "seams": seams}, indent=1))
        (results / "welding_tacks.json").write_text(json.dumps({"method": method, "units": "mm", **tacks}, indent=1))
        xyz, _, _ = sfr.seams_points_m(seams, weldable_only=True)
        np.save(results / "welding_points.npy", xyz)
        try:
            commit = subprocess.run(["git", "-C", str(PKG), "rev-parse", "--short", "HEAD"], capture_output=True,
                                    text=True, timeout=10).stdout.strip()
        except Exception:  # noqa: BLE001
            commit = ""
        note = " | ".join(x for x in (old.get("note") or "", (
            f"rebuilt offline {time.strftime('%Y-%m-%d %H:%M')} from capture {stamp} by scripts/phase9_rebuild.py "
            f"(code at {commit or '?'} plus uncommitted changes, if any)")) if x)
        rec.add(c, capture, out, results, models, old.get("fitup_measured") or {}, note, force=True, dump_params=False)
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ids", nargs="*")
    ap.add_argument("--all", action="store_true", help="every configuration recorded in the source folder")
    ap.add_argument("--source", default=str(rec.DEFAULT_OUT), help="where the recorded folders are (default: the real set)")
    ap.add_argument("--out", default="", help="where to write (default: the same folder, replacing the records)")
    ap.add_argument("--results", default=str(rec.RESULTS), help="the cell's results folder (holds multiview/<stamp>)")
    ap.add_argument("--models-dir", default=str(PKG / "models"))
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    sfr.import_weldgen()
    source = Path(args.source)
    out = Path(args.out) if args.out else source
    have = recorded(source)
    ids = sorted(have) if args.all else args.ids
    if not ids:
        ap.error("name configurations, or --all")
    configs = {c["id"]: c for c in rec.load_configs()}
    for cid in ids:
        if cid not in have:
            print(f"{cid}: not recorded in {source}")
            continue
        if cid not in configs:
            print(f"{cid}: no longer in the configuration list; left as it is")
            continue
        s = rebuild(configs[cid], have[cid], Path(args.results), out, Path(args.models_dir), args.dry_run)
        print(f"{cid} ({s['seconds']} s): {s['tacks']} tacks (before {s['tacks_before']})")
        for p in s["parts"]:
            flags = [k.upper() for k in ("turned", "settled") if p[k]]
            print(f"   {p['model']}: {'held' if p['held'] else 'refined' if p['accepted'] else 'NOT refined'}"
                  + (f" [{', '.join(flags)}]" if flags else ""))
        for role, ok, why, closed, length, fit in s["seams"]:
            print(f"   {role}: {'weldable' if ok else why}, {'closed' if closed else 'open'}, {length} mm, fit-up {fit} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
