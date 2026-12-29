#!/usr/bin/env python3
"""Fit the generator's primitives to the scanned parts (step 4 of the mesh route).

    python3 scripts/fit_scan_primitives.py            # fit, print the table, write the file
    python3 scripts/fit_scan_primitives.py --dry-run  # fit and print only
    python3 scripts/fit_scan_primitives.py S42 E60    # these parts only (still merged into the file)

Writes `models/phase9_primitives.json`: one entry per part in the part registry's format
(`primitive`, `params`, `T_cad_prim`) with a `fit` block (how far the scan is from it) and
the mesh's sha1. It is NOT the cell's registry (`weldgen_objects.json`): the cell keeps
computing on the scans. The file is for the synthetic twins and the range flags, and the
Phase 9 recorder reads it.

Run with the project's virtual environment (it has trimesh):
    env -u AMENT_PREFIX_PATH -u PYTHONPATH /workspaces/welding_cell_ws/.venv/bin/python scripts/fit_scan_primitives.py
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sys
import time
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from admittance_control import scan_primitives as sp  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402
from admittance_control import weldgen_registry as wr  # noqa: E402

#: which fitter a model gets, by its name. A family that is not fitted yet is listed so the
#: file says so instead of leaving the part out.
FAMILIES = [
    (r"^(S|E)\d+_20k$|^R101_20k$", "tube", "a round pipe"),
    (r"^base_plate_", "cad", "a CAD plate (the registry's own derivation)"),
    (r"^ARC\d+_", "arc", "an arc band cut from a pipe"),
    (r"^(RF|RM|RR)\d+", None, "a box profile with cut ends: not fitted yet (the generator has no such primitive)"),
    (r"^BASE$|^(P|T)\d$|^R(150|200)$", "plate", "a plate cut from its CAD file (weld_generator/real_parts/sheet_4mm)"),
    (r"^(P|T)\d_20k$|^R(150|200)_20k$", None, "a sheet part: 0.8 mm, replaced by the 4 mm plates"),
]


def family(stem: str):
    for pat, kind, what in FAMILIES:
        if re.search(pat, stem):
            return kind, what
    return None, "no family for this name"


def fit_one(path: Path) -> dict:
    kind, what = family(path.stem)
    mesh = wr._load_mesh(path)
    sha = hashlib.sha1(path.read_bytes()).hexdigest()
    if kind is None:
        return {"primitive": None, "reason": what, "mesh_sha1": sha}
    entry = {"tube": sp.fit_tube, "arc": sp.fit_arc_band, "cad": wr.derive_entry, "plate": wr.derive_plate}[kind](mesh)
    entry["family"], entry["mesh_sha1"] = what, sha
    if kind == "plate" and entry.get("primitive") is not None:
        entry["exact"] = True                  # the drawing itself: plate_joints.py may compute on it
    if entry.get("primitive") is not None:
        dev = sp.deviation(entry, mesh)
        entry.setdefault("fit", {}).update(dev)
    return entry


def line(stem: str, e: dict) -> str:
    if e.get("primitive") is None:
        return f"{stem:16s} -            {e['reason']}"
    f = e.get("fit", {})
    a, b = f["scan_to_primitive_mm"], f["primitive_to_scan_mm"]
    head = f"{stem:16s} {e['primitive']:6s} scan->prim {a['p50']:.2f}/{a['p95']:.2f}/{a['max']:.2f}  prim->scan {b['p50']:.2f}/{b['p95']:.2f}/{b['max']:.2f} mm  "
    if e.get("exact") and e.get("shape") == "arc_band":
        q, sp_ = e["params"], e["params"]["spine"]
        return head + (f"arc plate: radii {sp_['radius_mm'] - q['offset_hi_mm']:.2f} and {sp_['radius_mm'] - q['offset_lo_mm']:.2f}, "
                       f"{np.degrees(sp_['t1'] - sp_['t0']):.1f} deg, {e['thickness_mm']:.2f} thick")
    if e.get("shape") == "arc_band":
        m, ed = sp.measured(e), f["edges"]
        return head + (f"arc: r_outer {f['r_outer_mm']:.2f}, {f['arc_deg']:.1f} deg, span {m['span_mm']:.1f}, height {m['height_mm']:.1f}, "
                       f"band {m['band_mm']:.2f} (software); edges rms {ed['z0']['rms_mm']:.2f}/{ed['z1']['rms_mm']:.2f}, "
                       f"ends rms {ed['t0']['rms_mm']:.2f}/{ed['t1']['rms_mm']:.2f}")
    if e["primitive"] != "tube":
        return head + f"dims {[round(float(x), 2) for x in e.get('dims_mm', [])]}"
    p, base, top = e["params"], f["base"], f["top"]
    what = {"flat": "square", "plane": f"mitre {base['tilt_deg']:.1f} deg",
            "cylinder": (f"saddle on R {base.get('saddle', {}).get('run_radius_mm', 0):.1f}, "
                         f"tilted {abs(base.get('saddle', {}).get('branch_tilt_deg', 0)):.1f} deg")}[base["kind"]]
    return head + (f"r {p['r_outer_mm']:.2f} wall {p['wall_mm']:.2f} (software) length {p['length_mm']:.1f}; one end {what} "
                   f"(rim rms {base['rms_mm']:.2f}); the other {top['tilt_deg']:.1f} deg off square"
                   + (", cut by the scan" if top.get("scan_cut") else f" (rim rms {top['rms_mm']:.2f})"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("parts", nargs="*", help="model stems or prefixes (default: every .ply in the models folder)")
    ap.add_argument("--models-dir", default=str(PKG / "models"))
    ap.add_argument("--out", default="", help="default: <models-dir>/phase9_primitives.json")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    sfr.import_weldgen()
    models = Path(args.models_dir)
    out = Path(args.out) if args.out else models / "phase9_primitives.json"
    doc = json.loads(out.read_text()) if out.is_file() else {"parts": {}}
    paths = sorted(p for p in models.glob("*.ply")
                   if not args.parts or any(p.stem == a or p.stem.startswith(a + "_") or p.stem.startswith(a) for a in args.parts))
    if not paths:
        print("no model matches", args.parts)
        return 1
    print("scan->prim and prim->scan: median / 95 % / worst distance")
    for path in paths:
        e = fit_one(path)
        doc["parts"][path.stem] = e
        print(line(path.stem, e))
    doc.update({"version": 1, "units": "mm", "written": time.strftime("%Y-%m-%d %H:%M:%S"),
                "note": ("Generator primitives FITTED to the scanned parts, for the synthetic twins and the range flags "
                         "(admittance_control/scan_primitives.py). Not the cell's registry: the cell computes on the scans. "
                         "wall_mm is the scanning software's thickening; an end marked scan_cut was not scanned.")})
    if args.dry_run:
        print("dry run: nothing written")
        return 0
    tmp = out.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=1))
    os.replace(tmp, out)
    done = sum(e.get("primitive") is not None for e in doc["parts"].values())
    print(f"{out}: {done} of {len(doc['parts'])} parts have a primitive")
    return 0


if __name__ == "__main__":
    sys.exit(main())
