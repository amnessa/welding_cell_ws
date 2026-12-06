#!/usr/bin/env python3
"""Does the DEPTH cloud sit where the left infrared image says the board is? Camera only, no robot.

    python tools/depth_shift_check.py --views d435_022422070965/charuco_6x5 d435_022422070965/charuco_6x5_b

The hand-eye calibration places the camera from the board's corners in the left infrared image; the
pipeline measures with depth. In every saved board view the board's plane comes from the corners
(PnP, as the hand-eye uses them) and depth (projector on, the same pixel grid) is read on 441 points
of the board. Each view gives one number: how far the depth points sit off the board's plane (mm,
+ = toward the camera).

If the depth cloud is displaced by one vector d in the camera frame, a view whose board normal is n
(camera frame, toward the camera) shows n . d. Views tilted in different directions separate the
three components. This is the quantity the multi-view self-correction estimates on the parts
(`multiview_refine.estimate_extrinsic`: the cloud's displacement in the camera frame), so the two can
be compared directly. A bias that only depends on HOW MUCH the board is tilted (not which way) is
fitted beside it, to tell the two apart: that needs views tilted both ways about both image axes.

Nothing is written but the result file.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from charuco_calibrate import K_of, pnp_residuals, sample_depth
from charuco_common import detect, make_board


def view_offsets(folder: Path, max_distance: float) -> list[dict]:
    """Per view: the board normal in the camera frame (toward the camera), the board's distance and
    the median offset of the depth points from the board's plane (mm, + = toward the camera)."""
    meta = json.loads((folder / "meta.json").read_text())
    spec = dict(meta["board"])
    board, detector = make_board(spec)
    scale, K = meta["depth_scale_m_per_unit"], K_of(meta["intrinsics"]["ir_left"])
    W, H = meta["intrinsics"]["depth"]["width"], meta["intrinsics"]["depth"]["height"]
    views = []
    for mv in meta["views"]:
        i = mv["index"]
        img = cv2.imread(str(folder / f"irl_{i:03d}.png"), cv2.IMREAD_GRAYSCALE)
        dep = cv2.imread(str(folder / f"depth_{i:03d}.png"), cv2.IMREAD_UNCHANGED)
        det = detect(img, board, detector, 6) if img is not None else None
        if det is not None and dep is not None:
            views.append({"index": i, "irl": det, "depth": dep})
    _res, poses = pnp_residuals(views, "irl", K, np.zeros(5))
    sx, sy, sq = spec["squares_x"], spec["squares_y"], spec["square_length"]
    gx, gy = np.meshgrid(np.linspace(0.15 * sq, sx * sq - 0.15 * sq, 21), np.linspace(0.15 * sq, sy * sq - 0.15 * sq, 21))
    P = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1)
    out = []
    for v in views:
        if v["index"] not in poses:
            continue
        R, t = poses[v["index"]]
        cam = P @ R.T + t
        if np.median(cam[:, 2]) > max_distance:
            continue
        n = R[:, 2] if R[2, 2] < 0 else -R[:, 2]
        uv = cam[:, :2] / cam[:, 2:3] * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
        r = []
        for (u, w_), p in zip(uv, cam):
            if 3 <= u < W - 3 and 3 <= w_ < H - 3:
                z = sample_depth(v["depth"], u, w_) * scale
                if z > 0 and abs(z - p[2]) < 0.02:
                    r.append(n @ (p / p[2] * z - p))
        if len(r) >= 50:
            out.append({"set": folder.name, "index": int(v["index"]), "normal": n.tolist(),
                        "distance_m": float(np.median(cam[:, 2])), "offset_mm": float(np.median(r) * 1000), "points": len(r)})
    return out


def fit(M: np.ndarray, r: np.ndarray):
    """Least squares with a leave-one-view-out standard error; returns (coefficients, se, rms left)."""
    c = np.linalg.lstsq(M, r, rcond=None)[0]
    jk = np.array([np.linalg.lstsq(np.delete(M, i, 0), np.delete(r, i), rcond=None)[0] for i in range(len(r))])
    se = np.sqrt((len(r) - 1) / len(r) * ((jk - jk.mean(0)) ** 2).sum(0))
    return c, se, float(np.sqrt(np.mean((M @ c - r) ** 2)))


def report(name: str, rows: list[dict]) -> dict:
    N = np.array([v["normal"] for v in rows]); r = np.array([v["offset_mm"] for v in rows]); z = np.array([v["distance_m"] for v in rows])
    tilt = np.degrees(np.arccos(-N[:, 2])); s = np.sin(np.radians(tilt)); one = np.ones(len(r))
    print(f"\n{name}: {len(r)} views, distance {z.min():.2f}-{z.max():.2f} m, tilt {tilt.min():.0f}-{tilt.max():.0f} deg; "
          f"offsets rms {np.sqrt(np.mean(r ** 2)):.2f} mm")
    print(f"   tilted which way: n_y > +0.15 in {(N[:, 1] > 0.15).sum()} views, < -0.15 in {(N[:, 1] < -0.15).sum()}; "
          f"n_x > +0.15 in {(N[:, 0] > 0.15).sum()}, < -0.15 in {(N[:, 0] < -0.15).sum()}")
    res = {"views": len(r), "offset_rms_mm": float(np.sqrt(np.mean(r ** 2)))}
    for key, label, M in (("shift", "a shift d of the cloud (x, y, z; mm)", N),
                          ("slant", "a bias by the amount of tilt (constant, per sin tilt; mm)", np.c_[one, s]),
                          ("shift_and_slant", "both (d, then per sin tilt)", np.c_[N, s]),
                          ("shift_per_distance", "a shift that grows with distance (x, y, z; mm per m)", N * z[:, None])):
        c, se, e = fit(M, r)
        print(f"   {label:58s} {np.round(c, 2)} +- {np.round(se, 2)}   leaves {e:.2f} mm")
        res[key] = {"coef": c.tolist(), "se": se.tolist(), "rms_mm": e}
    for lab, m in (("n_y > +0.15", N[:, 1] > 0.15), ("n_y < -0.15", N[:, 1] < -0.15), ("|n_y| <= 0.15", np.abs(N[:, 1]) <= 0.15)):
        if m.any():
            print(f"   views with {lab:13s}: median offset {np.median(r[m]):+.2f} mm ({m.sum()} views)")
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--views", required=True, type=Path, nargs="+", help="one or more folders of charuco_capture.py")
    ap.add_argument("--max-distance", type=float, default=0.60, help="views farther than this are left out (m)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    sets = {f.name: view_offsets(f, args.max_distance) for f in args.views}
    result = {"note": "per view: offset of the depth points from the board plane found in the left infrared image "
                      "(mm, + = toward the camera). shift = the cloud's displacement in the camera frame, as the "
                      "multi-view self-correction defines its d.",
              "sets": {k: report(k, v) for k, v in sets.items()}}
    if len(sets) > 1:
        result["all"] = report("all sets together", [v for rows in sets.values() for v in rows])
    result["views"] = [v for rows in sets.values() for v in rows]
    out = args.out or args.views[0].parent / "depth_shift_check.json"
    out.write_text(json.dumps(result, indent=1))
    print(f"\nwritten: {out}")


if __name__ == "__main__":
    main()
