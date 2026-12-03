#!/usr/bin/env python3
"""Keep a bench test: one folder per test under `experiments/`, with everything a table or a
figure will need later, and one line per test in `experiments/index.csv`.

    python scripts/experiment_record.py start <name> [--note "..."]   # -> prints the new folder
    python scripts/experiment_record.py snap <folder> <stage> [--message "..."] [--capture <dir>]
    python scripts/experiment_record.py marks <folder>                # the newest marks record (+ hand sheet)
    python scripts/experiment_record.py index <folder>                # the line in experiments/index.csv

`start` writes what the test started from:
    manifest.json                 name, time, note, git commit, the node parameters that were readable
    assembly_at_start.json        the saved assembly as it was
    assembly_single_view.json     the same parts at their ONE-VIEW poses: `pose_static`, or
                                  `pose_before_refine` where a multi-view correction had already
                                  been applied. This is the prior the view study replays from.
    calibration/                  the pen's TCP, the table plane, the TCP check, the hand-eye's
                                  record and the sha1 of its matrix - the state of the cell

`snap <stage>` copies the live result files (assembly, seams, tacks, reach, marking plan,
marks) into `<folder>/<stage>/`, with the time and a message (a service's answer). Stages
used by `run_view_study.sh`: single_view, refined, marked. A capture is kept by reference
(its path, a copy of its capture.json and assembly.json): the views themselves, 15 MB for
four, stay in `foundationpose_results/multiview/`.

Nothing here talks to the robot; the node parameters are read with `ros2 param dump` when
ROS is there, and left out when it is not.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
RESULTS = PKG / "scripts" / "foundationpose_results"
NOTEBOOKS = PKG / "notebooks"
EXPERIMENTS = PKG / "experiments"
LIVE = ("assembly.json", "welding_seams.json", "welding_tacks.json", "tack_reach.json",
        "tack_marking_plan.json", "tack_marks.json")
CALIBRATION = ("active_tcp.json", "table_plane.json", "tcp_check.json", "T_tcp_to_cam.json", "tare_touch.json")
INDEX_FIELDS = ("folder", "name", "started", "parts", "capture", "views", "random_views", "marks", "contacts",
                "hand_sheet", "truth_elbow_views", "pair_elbow_views", "settles_at_views", "note")


def single_view_assembly(assembly: dict) -> tuple[dict, list[str]]:
    """The assembly with every part at its one-view pose, and what was changed: a part a
    multi-view correction was applied to goes back to `pose_before_refine`."""
    out, notes = json.loads(json.dumps(assembly)), []
    for o in out.get("objects", []):
        ref = o.get("refine") or {}
        if ref.get("accepted") and o.get("pose_before_refine") is not None:
            o["pose_static"] = o["pose_before_refine"]
            notes.append(f"{o['model']}: back to the pose before the refinement of {Path(str(ref.get('capture', '?'))).name}")
        for key in ("refine", "pose_before_refine"):
            o.pop(key, None)
    return out, notes


def _sha1(path: Path) -> str:
    return hashlib.sha1(path.read_bytes()).hexdigest()


def _run(cmd: list[str], timeout: float = 15.0) -> str | None:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.stdout if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def _git() -> dict:
    root = PKG.parents[2]
    head = _run(["git", "-C", str(root), "rev-parse", "HEAD"])
    dirty = _run(["git", "-C", str(root), "status", "--porcelain"])
    return {"commit": None if head is None else head.strip(),
            "uncommitted_files": None if dirty is None else len([ln for ln in dirty.splitlines() if ln.strip()])}


def cmd_start(args) -> int:
    live = RESULTS / "assembly.json"
    if not live.is_file():
        print(f"no saved assembly ({live}): register and save the parts first", file=sys.stderr)
        return 1
    assembly = json.loads(live.read_text())
    stamp = time.strftime("%Y%m%d-%H%M%S")
    safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in args.name)
    folder = EXPERIMENTS / f"{stamp}_{safe}"
    (folder / "calibration").mkdir(parents=True)
    (folder / "assembly_at_start.json").write_text(json.dumps(assembly, indent=1))
    prior, notes = single_view_assembly(assembly)
    (folder / "assembly_single_view.json").write_text(json.dumps(prior, indent=1))
    for name in CALIBRATION:
        if (NOTEBOOKS / name).is_file():
            shutil.copy2(NOTEBOOKS / name, folder / "calibration" / name)
    params = {}
    for node in ("/icp_pose_refiner", "/tack_marking"):
        dump = _run(["ros2", "param", "dump", node])
        if dump:
            (folder / f"params{node.replace('/', '_')}.yaml").write_text(dump)
            params[node] = f"params{node.replace('/', '_')}.yaml"
    extrinsic = NOTEBOOKS / "T_tcp_to_cam.npy"
    manifest = {"name": args.name, "started": time.strftime("%Y-%m-%d %H:%M:%S"), "note": args.note,
                "parts": [o["model"] for o in assembly.get("objects", [])],
                "single_view_prior": notes or ["the saved poses as they are (no refinement had been applied)"],
                "git": _git(), "node_parameters": params,
                "extrinsic_sha1": _sha1(extrinsic) if extrinsic.is_file() else None, "stages": [], "captures": []}
    (folder / "manifest.json").write_text(json.dumps(manifest, indent=1))
    print(folder)
    return 0


def _manifest(folder: Path) -> dict:
    return json.loads((folder / "manifest.json").read_text())


def cmd_snap(args) -> int:
    folder = Path(args.folder)
    man = _manifest(folder)
    stage = folder / args.stage
    stage.mkdir(exist_ok=True)
    copied = []
    for name in LIVE:
        if (RESULTS / name).is_file():
            shutil.copy2(RESULTS / name, stage / name)
            copied.append(name)
    entry = {"stage": args.stage, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "files": copied}
    if args.message:
        (stage / "message.txt").write_text(args.message)
        entry["message"] = args.message[:2000]
    if args.capture:
        cap = Path(args.capture).resolve()
        ref = stage / "capture"
        ref.mkdir(exist_ok=True)
        for name in ("capture.json", "assembly.json"):
            if (cap / name).is_file():
                shutil.copy2(cap / name, ref / name)
        meta = json.loads((cap / "capture.json").read_text()) if (cap / "capture.json").is_file() else {}
        views = meta.get("views", [])
        man["captures"].append({"stage": args.stage, "path": str(cap), "views": len(views),
                                "random_views": sum(v.get("kind") == "random" for v in views),
                                "offset_views": sum(v.get("kind") == "offset" for v in views)})
        entry["capture"] = str(cap)
    man["stages"].append(entry)
    (folder / "manifest.json").write_text(json.dumps(man, indent=1))
    print(f"{args.stage}: {len(copied)} files" + (f", capture {Path(args.capture).name}" if args.capture else ""))
    return 0


def cmd_marks(args) -> int:
    folder = Path(args.folder)
    records = sorted((RESULTS / "marks_history").glob("tack_marks_*[0-9].json"))
    if not records:
        print("no marks record in marks_history/", file=sys.stderr)
        return 1
    rec = records[-1]
    shutil.copy2(rec, folder / rec.name)
    hand = rec.with_name(rec.stem + "_hand.json")
    if hand.is_file():
        shutil.copy2(hand, folder / hand.name)
    doc = json.loads(rec.read_text())
    marks = doc.get("marks", [])
    man = _manifest(folder)
    man["marks"] = {"record": str(rec), "tacks": len(marks), "contacts": sum(bool(m.get("contact")) for m in marks),
                    "seen_late": sum(bool(m.get("seen_late")) for m in marks),
                    "stroke_modes": sorted({str(m.get("stroke_mode")) for m in marks}),
                    "hand_sheet": str(hand) if hand.is_file() else None, "pen_tip": doc.get("tool")}
    (folder / "manifest.json").write_text(json.dumps(man, indent=1))
    print(rec)
    return 0


def cmd_index(args) -> int:
    folder = Path(args.folder)
    man = _manifest(folder)
    cap = (man.get("captures") or [{}])[-1]
    study = folder / "view_study.json"
    elbow = settles = pair_elbow = ""
    if study.is_file():                              # with the camera self-correction on, the pipeline's setting
        sug = (json.loads(study.read_text()).get("suggested_views") or {}).get("on") or {}
        if isinstance(sug, dict):
            elbow, settles, pair_elbow = sug.get("truth_elbow"), sug.get("settles_at"), sug.get("pair_elbow")
    marks = man.get("marks") or {}
    row = {"folder": folder.name, "name": man["name"], "started": man["started"], "parts": " + ".join(man["parts"]),
           "capture": Path(cap["path"]).name if cap.get("path") else "", "views": cap.get("views", ""),
           "random_views": cap.get("random_views", ""), "marks": Path(marks["record"]).name if marks.get("record") else "",
           "contacts": marks.get("contacts", ""), "hand_sheet": "yes" if marks.get("hand_sheet") else "",
           "truth_elbow_views": "" if elbow is None else elbow, "pair_elbow_views": "" if pair_elbow is None else pair_elbow, "settles_at_views": "" if settles is None else settles,
           "note": man.get("note") or ""}
    index = EXPERIMENTS / "index.csv"
    rows = []
    if index.is_file():
        with index.open(newline="") as fh:
            rows = [{k: r.get(k, "") for k in INDEX_FIELDS} for r in csv.DictReader(fh) if r.get("folder") != folder.name]
    rows.append({k: str(row[k]) for k in INDEX_FIELDS})
    with index.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=INDEX_FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"{index}: {len(rows)} test(s)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("start"); a.add_argument("name"); a.add_argument("--note", default="")
    a = sub.add_parser("snap"); a.add_argument("folder"); a.add_argument("stage")
    a.add_argument("--message", default=""); a.add_argument("--capture", default="")
    a = sub.add_parser("marks"); a.add_argument("folder")
    a = sub.add_parser("index"); a.add_argument("folder")
    args = ap.parse_args()
    return {"start": cmd_start, "snap": cmd_snap, "marks": cmd_marks, "index": cmd_index}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
