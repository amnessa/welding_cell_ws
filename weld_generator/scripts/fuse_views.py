#!/usr/bin/env python3
"""Fuse the views of one scene into a single labelled point cloud. Nothing is rendered or
regenerated: every number comes from files the scene folder already holds.

    python scripts/fuse_views.py <scene_dir>                       # -> <scene_dir>/fused.npz
    python scripts/fuse_views.py <scene_dir> --voxel-mm 0.5 --ply  # thinned, and a PLY to look at
    python scripts/fuse_views.py <scene_dir> --views 0 3 7 --workpieces-only
    python scripts/fuse_views.py <scene_dir> --check               # and compare with the scene's cloud.npz

Works on a rendered scene (tier 2: `views/<k>/`) and on a real configuration of the test set
(tier 3: the same files, written by the cell). For each view it reads `depth.png`,
`depth_valid.png`, the three masks, `rgb.png` and `view.json` (K, T_world_cam), back-projects
every valid depth pixel through its pixel centre and moves it to the world frame with the
stored camera pose. The points of all views are concatenated; `--voxel-mm` keeps one point
per voxel.

Output arrays (world frame, millimetres):
    xyz      float32 (N, 3)
    rgb      uint8   (N, 3)
    object   uint8   (N,)   the mask_object value: object_id + 1, 255 fixture, 254 environment
    seam     uint8   (N,)   the mask_seam value: seam id + 1, 0 = not on a seam
    tack     uint8   (N,)   the mask_tack value: tack index + 1, 0 = none
    view     uint8   (N,)   which view the point came from

What it is, and is not. In tier 2 `depth.png` is the CLEAN ray cast and `depth_valid.png` the
deterministic part of the sensor model (grazing dropout, blind zone); by default only pixels
valid in both are used, so the cloud is what the sensor could see, without its random error.
`--rendered` takes every rendered pixel. The camera poses are exact, so the views agree to the
depth quantum (0.05 mm): this is not a registration, and it has no pose error.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from weldgen.render.conventions import DEPTH_SCALE_MM, LABEL_ENV, LABEL_FIXTURE  # noqa: E402


def read(path: Path) -> np.ndarray:
    return np.array(Image.open(path))


def view_points(view_dir: Path, rendered: bool = False) -> dict:
    """The world points of one view's valid pixels, with their labels and colours."""
    meta = json.loads((view_dir / "view.json").read_text())
    K, T = np.asarray(meta["K"], float), np.asarray(meta["T_world_cam"], float)
    scale = float(meta.get("depth_unit_mm") or (meta.get("depth") or {}).get("scale_mm") or DEPTH_SCALE_MM)
    # tier 2 projects through pixel centres at (j + 0.5, i + 0.5); the cell's images have their
    # centres at whole numbers and say so in view.json
    half = 0.0 if str(meta.get("pixel_centres", "")).startswith("whole") else 0.5
    d16 = read(view_dir / "depth.png")
    ok = d16 > 0
    if not rendered and (view_dir / "depth_valid.png").is_file():
        ok &= read(view_dir / "depth_valid.png") > 0
    rows, cols = np.nonzero(ok)
    z = d16[rows, cols].astype(float) * scale
    cam = np.stack([(cols + half - K[0, 2]) / K[0, 0] * z, (rows + half - K[1, 2]) / K[1, 1] * z, z], axis=1)
    label = lambda name: (read(view_dir / name)[rows, cols].astype(np.uint8) if (view_dir / name).is_file()
                          else np.zeros(len(rows), np.uint8))
    rgb = read(view_dir / "rgb.png")[rows, cols, :3].astype(np.uint8) if (view_dir / "rgb.png").is_file() \
        else np.zeros((len(rows), 3), np.uint8)
    return {"xyz": (cam @ T[:3, :3].T + T[:3, 3]).astype(np.float32), "rgb": rgb, "object": label("mask_object.png"),
            "seam": label("mask_seam.png"), "tack": label("mask_tack.png"),
            "view": np.full(len(rows), int(meta.get("view", view_dir.name)), np.uint8)}


def fuse(scene_dir: Path, views=None, rendered: bool = False, workpieces_only: bool = False,
         voxel_mm: float = 0.0) -> dict:
    """All chosen views of a scene as one cloud (see the module text for the arrays)."""
    dirs = sorted((d for d in (Path(scene_dir) / "views").iterdir() if (d / "view.json").is_file()),
                  key=lambda d: int(d.name))
    if views is not None:
        dirs = [d for d in dirs if int(d.name) in set(views)]
    if not dirs:
        raise SystemExit(f"{scene_dir}: no views to fuse")
    parts = [view_points(d, rendered) for d in dirs]
    out = {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}
    if workpieces_only:
        keep = (out["object"] > 0) & (out["object"] != LABEL_ENV) & (out["object"] != LABEL_FIXTURE)
        out = {k: v[keep] for k, v in out.items()}
    if voxel_mm > 0 and len(out["xyz"]):
        # one point per voxel: of the points that share a voxel, a seam or tack point is kept
        # before a plain one, so thinning does not erase the thin labels
        key = np.floor(out["xyz"] / voxel_mm).astype(np.int64)
        order = np.lexsort((-(out["tack"] > 0).astype(int), -(out["seam"] > 0).astype(int), key[:, 2], key[:, 1], key[:, 0]))
        ks = key[order]
        first = np.ones(len(ks), bool)
        first[1:] = np.any(ks[1:] != ks[:-1], axis=1)
        out = {k: v[order][first] for k, v in out.items()}
    return out


def write_ply(path: Path, cloud: dict) -> None:
    n = len(cloud["xyz"])
    rec = np.empty(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("red", "u1"), ("green", "u1"), ("blue", "u1"),
                             ("object", "u1"), ("seam", "u1"), ("tack", "u1"), ("view", "u1")])
    rec["x"], rec["y"], rec["z"] = cloud["xyz"].T
    rec["red"], rec["green"], rec["blue"] = cloud["rgb"].T
    for k in ("object", "seam", "tack", "view"):
        rec[k] = cloud[k]
    head = ["ply", "format binary_little_endian 1.0", "comment world frame, millimetres", f"element vertex {n}"]
    head += [f"property float {a}" for a in "xyz"] + [f"property uchar {c}" for c in ("red", "green", "blue", "object", "seam", "tack", "view")]
    with open(path, "wb") as f:
        f.write(("\n".join(head) + "\nend_header\n").encode())
        f.write(rec.tobytes())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scene", help="a scene folder that holds views/<k>/")
    ap.add_argument("--views", type=int, nargs="*", default=None, help="only these views (default: all)")
    ap.add_argument("--rendered", action="store_true", help="every rendered pixel, also where the sensor model drops out")
    ap.add_argument("--workpieces-only", action="store_true", help="leave out the environment and the fixture")
    ap.add_argument("--voxel-mm", type=float, default=0.0, help="keep one point per voxel of this size (0 = every pixel)")
    ap.add_argument("--out", default=None, help="default: <scene>/fused.npz")
    ap.add_argument("--ply", action="store_true", help="also write a PLY beside it")
    ap.add_argument("--check", action="store_true",
                    help="compare the fused workpiece points with the scene's own cloud.npz (the exact surface sample)")
    args = ap.parse_args()
    scene = Path(args.scene)
    cloud = fuse(scene, args.views, args.rendered, args.workpieces_only, args.voxel_mm)
    out = Path(args.out) if args.out else scene / "fused.npz"
    np.savez_compressed(out, **cloud)
    if args.ply:
        write_ply(out.with_suffix(".ply"), cloud)
    per_view = np.bincount(cloud["view"])
    print(f"{out}: {len(cloud['xyz'])} points from {int((per_view > 0).sum())} views "
          f"({int((cloud['seam'] > 0).sum())} on a seam, {int((cloud['tack'] > 0).sum())} on a tack)")
    if args.check:
        ref = scene / "cloud.npz"
        if not ref.is_file():
            print("  --check: the scene has no cloud.npz")
            return 0
        from scipy.spatial import cKDTree
        work = (cloud["object"] > 0) & (cloud["object"] != LABEL_ENV) & (cloud["object"] != LABEL_FIXTURE)
        pts = cloud["xyz"][work][:: max(1, int(work.sum()) // 200000)]
        d = cKDTree(np.load(ref)["xyz"]).query(pts)[0]
        # the reference is a SAMPLE of the surface, so the distance cannot go below its spacing;
        # a wrong pose or pixel convention shows as millimetres, not tenths
        print(f"  check against cloud.npz: fused workpiece points lie {np.median(d):.2f} mm (median) and "
              f"{np.percentile(d, 95):.2f} mm (95 %) from the nearest stored surface point")
    return 0


if __name__ == "__main__":
    sys.exit(main())
