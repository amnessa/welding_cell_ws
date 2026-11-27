#!/usr/bin/env python3
"""How the depth image behaves away from its centre, from board views that already exist.

    python tools/depth_field_check.py --views d435_022422070965/charuco_6x5_b

The Tare calibration sets the depth scale with a target at the image centre and says nothing
about the edges. This does: in every view the board's pose comes from its corners in the
left infrared image (the depth image's own pixel grid), which gives the true distance of 441
points spread over the board. The depth read at each of them, minus that distance, is
collected by WHERE IN THE IMAGE the point fell: a 5 x 3 grid of image cells, and rings by
distance from the image centre. A lens or rectification error that bends the depth field
shows as cells that differ from the centre; a pure scale error shows the same everywhere.

Errors are given in percent of the distance (a stereo error grows with distance) and in mm
at the working distance. Positive = the depth reads too far. Nothing is written anywhere
but the result file.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from charuco_calibrate import K_of, pnp_residuals, sample_depth
from charuco_common import detect, make_board

COLS, ROWS = 5, 3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--views", required=True, type=Path)
    ap.add_argument("--square-length", type=float, default=None)
    ap.add_argument("--working-distance", type=float, default=0.40)
    ap.add_argument("--max-distance", type=float, default=0.60, help="views farther than this are left out (m)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    meta = json.loads((args.views / "meta.json").read_text())
    spec = dict(meta["board"])
    if args.square_length:
        spec["marker_length"] *= args.square_length / spec["square_length"]
        spec["square_length"] = args.square_length
    board, detector = make_board(spec)
    scale = meta["depth_scale_m_per_unit"]
    K = K_of(meta["intrinsics"]["ir_left"])
    W, H = meta["intrinsics"]["depth"]["width"], meta["intrinsics"]["depth"]["height"]
    views = []
    for mv in meta["views"]:
        n = mv["index"]
        img = cv2.imread(str(args.views / f"irl_{n:03d}.png"), cv2.IMREAD_GRAYSCALE)
        d = cv2.imread(str(args.views / f"depth_{n:03d}.png"), cv2.IMREAD_UNCHANGED)
        det = detect(img, board, detector, 6) if img is not None else None
        if det is not None and d is not None:
            views.append({"index": n, "irl": det, "depth": d})
    _r, poses = pnp_residuals(views, "irl", K, np.zeros(5))
    sx, sy, sq = spec["squares_x"], spec["squares_y"], spec["square_length"]
    gx, gy = np.meshgrid(np.linspace(0.15 * sq, sx * sq - 0.15 * sq, 21), np.linspace(0.15 * sq, sy * sq - 0.15 * sq, 21))
    board_pts = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1)
    rows = []                                # u, v, true z (m), error (m), view, tilt of the board (deg)
    for v in views:
        if v["index"] not in poses:
            continue
        R, t = poses[v["index"]]
        cam = board_pts @ R.T + t
        if np.median(cam[:, 2]) > args.max_distance:
            continue
        uv = cam[:, :2] / cam[:, 2:3] * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
        tilt = float(np.degrees(np.arccos(abs(R[2, 2]))))
        for (u, w_), zt in zip(uv, cam[:, 2]):
            if 3 <= u < W - 3 and 3 <= w_ < H - 3:
                z = sample_depth(v["depth"], u, w_) * scale
                if z > 0:
                    rows.append((u, w_, zt, z - zt, v["index"], tilt))
    A = np.array(rows)
    A = A[np.abs(A[:, 3]) < 0.02]            # a hole or a wrong match, not the field
    pct = 100 * A[:, 3] / A[:, 2]
    wd = args.working_distance
    print(f"{len(set(A[:, 4].astype(int)))} views within {args.max_distance} m, {len(A)} points; distance "
          f"{A[:, 2].min():.2f}-{A[:, 2].max():.2f} m; all points: median {np.median(pct):+.3f} % "
          f"({np.median(pct) * wd * 10:+.2f} mm at {wd} m)")
    print(f"\nby image cell ({COLS} x {ROWS}; median error in mm at {wd} m; points; views) - the image as the camera sees it:")
    ci = np.minimum((A[:, 0] / W * COLS).astype(int), COLS - 1)
    ri = np.minimum((A[:, 1] / H * ROWS).astype(int), ROWS - 1)
    cells = []
    for r in range(ROWS):
        line = []
        for c in range(COLS):
            m = (ci == c) & (ri == r)
            nv = len(set(A[m, 4].astype(int)))
            if m.sum() >= 50 and nv >= 3:
                e = float(np.median(pct[m]) * wd * 10)
                line.append(f"{e:+5.2f} ({m.sum():4d}; {nv:2d})")
                cells.append({"col": c, "row": r, "median_mm_at_wd": e, "median_percent": float(np.median(pct[m])),
                              "points": int(m.sum()), "views": nv})
            else:
                line.append(f"  --  ({m.sum():4d}; {nv:2d})")
        print("   " + "   ".join(line))
    print(f"\nby distance from the image centre (0 = centre, 1 = corner):")
    rad = np.hypot(A[:, 0] - K[0, 2], A[:, 1] - K[1, 2]) / np.hypot(W / 2, H / 2)
    rings = []
    for lo, hi in ((0, 0.25), (0.25, 0.5), (0.5, 0.75), (0.75, 1.01)):
        m = (rad >= lo) & (rad < hi)
        if m.sum() < 50:
            continue
        per_view = [np.median(pct[m & (A[:, 4] == i)]) for i in set(A[m, 4]) if (m & (A[:, 4] == i)).sum() >= 10]
        e, sd = float(np.median(pct[m])), float(np.std(per_view)) if per_view else float("nan")
        print(f"   {lo:.2f}-{min(hi, 1):.2f}: median {e:+.3f} % ({e * wd * 10:+.2f} mm at {wd} m), view-to-view sd "
              f"{sd * wd * 10:.2f} mm, noise of one point (MAD) {1.4826 * np.median(np.abs(pct[m] - e)) * wd * 10:.2f} mm; "
              f"{m.sum()} points in {len(per_view)} views")
        rings.append({"from": lo, "to": min(hi, 1), "median_percent": e, "median_mm_at_wd": e * wd * 10,
                      "view_sd_mm_at_wd": sd * wd * 10, "points": int(m.sum()), "views": len(per_view)})
    out = args.out or args.views.parent / f"depth_field_{args.views.name}.json"
    out.write_text(json.dumps({"views_dir": str(args.views), "board": spec, "working_distance_m": wd,
                               "max_distance_m": args.max_distance, "points": int(len(A)),
                               "median_percent": float(np.median(pct)), "cells": cells, "rings": rings,
                               "note": "depth minus the board's distance (PnP in the left infrared image), by image "
                                       "position. Positive = depth reads too far."}, indent=1))
    print(f"\nwritten: {out}")


if __name__ == "__main__":
    main()
