#!/usr/bin/env python3
"""Example pictures of the tier-2 renders of `train_v1` (`out/surface_examples/`), made from the
stored renders themselves - nothing is rendered here.

`compare_<joint type>_<scene>.jpg`: a row per view (0, 1, 3, 5, 7) with the earlier lab_v1 render
(photo on a plane, `out/train_v1_lab_v1_renders/`) on the left, the same view in the current render
in the middle, and the current render with its labels on the right: seam green, clutter orange. The
camera is the same in both, except in views 1 to 9 of the `d435` and `stereo_poor` scenes: there it looks
the same way from further back (the distance rule of `configs/render/lab_v3_range.yaml`).
`overview.jpg`: view 1 of two scenes of each of the 14 families.

Run with the reconstruction venv (it has OpenCV):
    ../.venv_recon/bin/python scripts/surface_examples_sheet.py [output folder]
"""
import json
import pathlib
import sys

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
NEW, OLD = ROOT / "out" / "train_v1", ROOT / "out" / "train_v1_lab_v1_renders"
SCENES = ("T/4139e16d-0003000003", "T/4139e16d-0003000063", "T/91265b5a-0003000029", "T/bcd0f7cb-0003000001",
          "corner/ac78768a-0003000001", "corner/ac78768a-0003000015")
VIEWS = (0, 1, 3, 5, 7)


def _img(d: pathlib.Path, view: int, label: str, labels: bool = False) -> np.ndarray:
    vd = d / "views" / str(view); im = cv2.imread(str(vd / "rgb.png"))
    if im is None:
        im = np.full((720, 1280, 3), 40, np.uint8); label += " (not rendered)"
    elif labels:
        for name, bgr in (("mask_clutter", (0, 140, 255)), ("mask_seam", (60, 255, 60))):
            m = cv2.imread(str(vd / f"{name}.png"), cv2.IMREAD_UNCHANGED) > 0
            im[m] = (0.45 * im[m] + 0.55 * np.array(bgr)).astype(np.uint8)
    cv2.rectangle(im, (0, 0), (im.shape[1], 46), (0, 0, 0), -1)
    cv2.putText(im, label, (12, 33), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    return im


def _facts(rel: str) -> tuple[str, int]:
    d = json.loads((NEW / rel / "render.json").read_text())["draws"]
    return d["surface"]["name"], len(d["clutter"]["placed"])


def main():
    out = pathlib.Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "out" / "surface_examples"
    for rel in SCENES:
        table, n = _facts(rel)
        rows = [np.hstack([_img(OLD / rel, v, f"before: photo on a plane, view {v}"), _img(NEW / rel, v, f"now: {table}, view {v}"),
                           _img(NEW / rel, v, f"labels: seam green, {n} objects orange", True)]) for v in VIEWS]
        f = out / f"compare_{rel.replace('/', '_')}.jpg"
        cv2.imwrite(str(f), cv2.resize(np.vstack(rows), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 90])
        print(f.name, table, n)
    fam: dict = {}
    for d in sorted(NEW.glob("*/*-*")):
        if (d / "render.sha256").exists():
            fam.setdefault((d.parent.name, d.name.rsplit("-", 1)[0]), []).append(d)
    tiles = []
    for (jt, cid), ds in sorted(fam.items()):
        for d in (ds[len(ds) // 3], ds[2 * len(ds) // 3]):
            tiles.append(cv2.resize(_img(d, 1, f"{jt} {d.name}"), (640, 360), interpolation=cv2.INTER_AREA))
    rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
    cv2.imwrite(str(out / "overview.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88]); print("overview.jpg", len(tiles), "scenes,", len(fam), "families")


if __name__ == "__main__":
    main()
