#!/usr/bin/env python3
"""The hand-measurement sheet of a marking run, and what it says about the registration.

    # after a marking run in stroke_mode:=dot, with the parts still where they were:
    python scripts/hand_sheet.py make   <save_dir>/marks_history/tack_marks_<stamp>.json
    #   -> tack_marks_<stamp>_hand.json: one entry per dot. Fill in the numbers (notes/hand_measurement_guide.md)
    python scripts/hand_sheet.py report <save_dir>/marks_history/tack_marks_<stamp>.json

`report` turns each entry into real points (the dot on the part it is on, the root beside it
on both parts), measures how far each lies from the registered surfaces (the pose the run
was planned on, stored in the record), compares each angle with the registered joint angle;
then, per part, the shift, the turn about the vertical and the lean that
explain its errors, with how many of the six directions the dots determine
(`admittance_control/hand_check.py`). Evaluation only: nothing is fed back.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))

from admittance_control import hand_check as hc  # noqa: E402
from admittance_control import multiview_capture as mc  # noqa: E402


def sheet_path(marks: Path) -> Path:
    return marks.with_name(marks.stem + "_hand.json")


def filled(sheet: dict) -> int:
    return sum((t.get(k) is not None) for t in sheet.get("tacks", []) for k in ("dot_is_on", "to_root_mm", "open_angle_deg"))


def load(marks: Path, models: str):
    doc = json.loads(marks.read_text())
    assembly = doc.get("assembly")
    if not assembly:
        raise SystemExit(f"{marks.name} holds no assembly (use a record from marks_history/)")
    parts = mc.parts_from_assembly(assembly, models)
    missing = [p.name for p in parts if p.shape is None]
    if missing:
        raise SystemExit(f"no true shape for {missing} (models/weldgen_objects.json): the distances need one")
    return doc, parts, [np.asarray(p.T_saved, float) for p in parts]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("what", choices=("make", "report"))
    ap.add_argument("marks", type=Path, help="a tack_marks_<stamp>.json of marks_history/")
    ap.add_argument("--models", default=str(PKG / "models"))
    ap.add_argument("--json", default=None, help="report: also write the rows and fits here")
    args = ap.parse_args()
    doc, parts, poses = load(args.marks, args.models)
    path = sheet_path(args.marks)

    if args.what == "make":
        if path.is_file() and filled(json.loads(path.read_text())):
            print(f"{path.name} already holds measurements: not overwritten")
            return 1
        sheet = hc.make_sheet(doc, parts, poses, args.marks.name)
        path.write_text(json.dumps(sheet, indent=1))
        tool = doc.get("tool")
        print(f"{path}: {len(sheet['tacks'])} dots to measure")
        print("  pen tip of this run: " + (f"{np.round(np.asarray(tool['tip_tool0_m']) * 1000, 2).tolist()} mm"
                                           if tool else "NOT RECORDED (a run from before 2026-11-27)"))
        return 0

    if not path.is_file():
        print(f"no sheet: run `hand_sheet.py make {args.marks}` first")
        return 1
    sheet = json.loads(path.read_text())
    rows = hc.evaluate(sheet, doc, parts, poses)
    if not rows:
        print(f"{path.name} holds no measurement yet")
        return 1
    print(f"{args.marks.name}: {sum(r['kind'] == 'distance' for r in rows)} distances, "
          f"{sum(r['kind'] == 'angle' for r in rows)} angles")
    print("  a distance error + : the real surface is farther out (along its outward normal) than registered")
    print(f"  {'tack':>4}  {'part':<24} {'error':>9}   real point")
    for r in rows:
        if r["kind"] == "distance":
            print(f"  {str(r['tack_id']):>4}  {r['part']:<24} {r['error_mm']:>+7.2f}mm   {r['what']}")
    for r in rows:
        if r["kind"] == "angle":
            print(f"  {str(r['tack_id']):>4}  {r['part']:<24} {r['error_deg']:>+6.2f}deg   open angle: registered "
                  f"{r['registered_deg']:.2f}, measured {r['measured_deg']:.2f}")
    fits = []
    for p in parts:
        f = hc.fit_part(rows, p.name)
        if f is None:
            continue
        fits.append(f)
        turn = (f"{f['turn_about_vertical_deg']:+.2f} +- {f['turn_sd_deg']:.2f} deg" if f["turn_determined"]
                else "not determined (needs two dots on one straight wall, or dots off the centre lines)")
        print(f"  {p.name}: real minus registered, from {f['n']} distances ({f['rank']} of 6 directions determined)")
        print(f"     shift {np.round(f['shift_mm'], 2).tolist()} +- {np.round(f['shift_sd_mm'], 2).tolist()} mm")
        print(f"     turn about the vertical {turn}")
        print(f"     tilt seen by the dots {f['lean_deg']:.2f} +- {f['lean_sd_deg']:.2f} deg (a standing part's lean is "
              f"the angle gauge's job)")
        print(f"     errors {f['rms_before_mm']:.2f} -> {f['rms_after_mm']:.2f} mm rms; the +- assume "
              f"{f['reading_noise_mm']} mm per reading; a direction not determined is left at 0")
    if args.json:
        clean = [{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in r.items()} for r in rows]
        Path(args.json).write_text(json.dumps({"marks": args.marks.name, "rows": clean, "fits": fits}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
