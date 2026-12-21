#!/usr/bin/env python3
"""Comparison sheets for the surface examples (`out/surface_examples/`).

For each scene rendered there, one image `compare_<stratum>_<scene>.png`: a row per view
(0, 1, 3, 5, 7), with the stored lab_v1 render of train_v1 (photo on a plane) on the left,
the same camera on the reconstructed surface in the middle, and the surface with added
clutter on the right - seam mask in green in the right column.

Run with the reconstruction venv (it has OpenCV):
    ../.venv_recon/bin/python scripts/surface_examples_sheet.py [folder]

`folder` is another examples folder with the same layout (`surface/`, `surface_clutter/`);
without it the sheets of `out/surface_examples/` are built.
"""
import json
import pathlib
import sys

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
EX = ROOT / "out" / "surface_examples"
VIEWS = (0, 1, 3, 5, 7)


def _img(p: pathlib.Path, label: str, seam: pathlib.Path | None = None) -> np.ndarray:
    im = cv2.imread(str(p)) if p.exists() else None
    if im is None:
        im = np.full((720, 1280, 3), 40, np.uint8); label += " (missing)"
    if seam is not None and seam.exists():
        m = cv2.imread(str(seam), cv2.IMREAD_UNCHANGED) > 0
        im[m] = (0.3 * im[m] + 0.7 * np.array([60, 255, 60])).astype(np.uint8)
    cv2.rectangle(im, (0, 0), (im.shape[1], 46), (0, 0, 0), -1)
    cv2.putText(im, label, (12, 33), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    return im


def main():
    global EX
    if len(sys.argv) > 1:
        EX = pathlib.Path(sys.argv[1]).resolve()
    for sd in sorted((EX / "surface").glob("*/*")):
        if not (sd / "render.json").exists():
            continue
        rel = sd.relative_to(EX / "surface")
        old = ROOT / "out" / "train_v1" / rel; cl = EX / "surface_clutter" / rel
        r = json.loads((sd / "render.json").read_text()); name = r["draws"]["surface"]["name"]
        rc = json.loads((cl / "render.json").read_text()) if (cl / "render.json").exists() else None
        n_cl = len(rc["draws"]["clutter"]["placed"]) if rc else 0
        rows = []
        for v in VIEWS:
            rows.append(np.hstack([
                _img(old / "views" / str(v) / "rgb.png", f"lab_v1: photo on a plane, view {v}"),
                _img(sd / "views" / str(v) / "rgb.png", f"surface '{name}', view {v}"),
                _img(cl / "views" / str(v) / "rgb.png", f"surface + {n_cl} added objects, seam in green",
                     cl / "views" / str(v) / "mask_seam.png")]))
        sheet = cv2.resize(np.vstack(rows), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        out = EX / f"compare_{rel.parts[0]}_{rel.parts[1]}.png"
        cv2.imwrite(str(out), sheet)
        print(out.name, sheet.shape[1], "x", sheet.shape[0])


if __name__ == "__main__":
    main()
