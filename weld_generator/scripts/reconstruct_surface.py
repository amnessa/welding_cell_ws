#!/usr/bin/env python3
"""Reconstruct a table top with its clutter from a video: a metric, textured 2.5-D surface.

The tier-2 render used to lay a PHOTO on a plane under the workpiece; a photo taken from one
place is only right from that place, and every other camera saw it stretched (2026-12-18).
A surface reconstructed from a video walk-around is geometry: any camera sees it correctly,
its clutter has parallax and casts depth.

Stages (each cached in `out/surfaces/<name>/`; `--redo` runs a stage again):
  frames   the sharpest frame of every `--step` frames              -> images/
  sfm      COLMAP (pycolmap, CPU): one OPENCV camera, exhaustive matching, incremental mapping
  align    the two ChArUco boards on the table (camera_calibration/boards/boards.json) give the
           scale and the table frame (mm, z up); the second board is the scale check -> align.json
  export   undistorted frames + poses in the table frame            -> dense_in.npz
  dense    `scripts/surface_dense.py`, run with Isaac Sim's python (torch, GPU) -> dsm.npz
  mesh     plane fit of the table top (z = 0), height-map mesh + ortho texture -> surface.obj/.png, surface.json

Run with the reconstruction venv (`.venv_recon`: opencv-contrib, pycolmap, open3d):
    ../.venv_recon/bin/python scripts/reconstruct_surface.py VIDEO [VIDEO2 ...] --name cell_table

Several videos are takes of the same table, with nothing on it moved between them: their frames
go into one reconstruction (2026-12-21, the welding table: a long take and a short one from
other angles).
"""
from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.surface.align import table_frame  # noqa: E402
from weldgen.surface.boards import load_boards  # noqa: E402

ISAAC_PYTHON = "/isaac-sim/python.sh"
LOOK_REACH_MM = 600.0       # how far past what the cameras looked at a table may reach (stage_export)


def clip_of(name: str) -> int:
    """Which take a frame is from: `f00012.png` is the only take, `b_f00012.png` the second of several."""
    return ord(name[0]) - ord("a") if name[1:2] == "_" else 0


def stage_frames(videos: list[pathlib.Path], d: pathlib.Path, step: int, max_frames: int) -> int:
    """The sharpest frame of every `step`, from every take. Several takes of ONE table (the same
    objects, not moved) share the frame budget in proportion to their length; their frames are
    named `a_f…`, `b_f…` so that they sort take by take, and the dense step never pairs a frame
    with a neighbour from another take."""
    (d / "images").mkdir(parents=True, exist_ok=True)
    totals = []
    for video in videos:
        total = int(cv2.VideoCapture(str(video)).get(cv2.CAP_PROP_FRAME_COUNT))
        if total <= 0:
            raise RuntimeError(f"{video} cannot be read (an unfinished upload has no index)")
        totals.append(total)
    step = max(step, -(-sum(totals) // max_frames))                # no more than max_frames images in all
    n = 0
    for c, video in enumerate(videos):
        prefix = f"{chr(ord('a') + c)}_" if len(videos) > 1 else ""
        cap = cv2.VideoCapture(str(video)); win, i = [], 0
        while True:
            ok, im = cap.read()
            if ok:
                win.append(im)
            if (not ok and win) or len(win) == step:
                sharp = [cv2.Laplacian(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var() for f in win]
                j = int(np.argmax(sharp)); cv2.imwrite(str(d / "images" / f"{prefix}f{i + j:05d}.png"), win[j])
                i += len(win); n += 1; win = []
            if not ok:
                break
    return n


def stage_sfm(d: pathlib.Path, sift_features: int, threads: int):
    import pycolmap
    db = d / "sfm.db"
    if db.exists():
        db.unlink()
    ro = pycolmap.ImageReaderOptions(); ro.camera_model = "OPENCV"
    eo = pycolmap.FeatureExtractionOptions(); eo.sift.max_num_features = sift_features; eo.num_threads = threads
    mo = pycolmap.FeatureMatchingOptions(); mo.num_threads = threads
    pycolmap.extract_features(db, d / "images", camera_mode=pycolmap.CameraMode.SINGLE, reader_options=ro,
                              extraction_options=eo)
    pycolmap.match_exhaustive(db, matching_options=mo)
    (d / "sparse").mkdir(exist_ok=True)
    maps = pycolmap.incremental_mapping(db, d / "images", d / "sparse")
    if not maps:
        raise RuntimeError("SfM registered nothing")
    best = max(maps, key=lambda k: maps[k].num_reg_images())
    return best, maps[best]


def load_sfm(d: pathlib.Path):
    import pycolmap
    models = sorted(p for p in (d / "sparse").iterdir() if p.is_dir())
    recs = [pycolmap.Reconstruction(str(p)) for p in models]
    return max(recs, key=lambda r: r.num_reg_images())


def stage_export(d: pathlib.Path, rec, al: dict, margin_mm: float, max_side_mm: float) -> dict:
    K, dist, poses = al["K"], al["dist"], al["poses"]
    s, R, t = al["scale_mm_per_unit"], al["R"], al["t"]
    names = sorted(poses)
    im0 = cv2.imread(str(d / "images" / names[0])); H, W = im0.shape[:2]
    Kn, _ = cv2.getOptimalNewCameraMatrix(K, dist, (W, H), 0.0)                # no black border
    m1, m2 = cv2.initUndistortRectifyMap(K, dist, None, Kn, (W, H), cv2.CV_32FC1)
    imgs, Rs, ts = [], [], []
    for n in names:
        im = cv2.remap(cv2.imread(str(d / "images" / n)), m1, m2, cv2.INTER_LINEAR)
        imgs.append(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
        Rc, tc = poses[n]                           # x_cam = Rc X_sfm + tc ; X_sfm = R^T (X_table - t) / s
        Rt = Rc @ R.T
        Rs.append(Rt); ts.append(s * tc - Rt @ t)   # x_cam(mm) = Rt X_table + (s tc - Rt t)
    pts = np.array([p.xyz for p in rec.points3D.values() if p.track.length() >= 4])
    P = s * (R @ pts.T).T + t
    C = np.array([-(Rt.T @ tt) for Rt, tt in zip(Rs, ts)])
    # the table: sparse points near the board plane
    near = P[np.abs(P[:, 2]) < 150.0]
    lo, hi = np.percentile(near[:, :2], 2, axis=0) - margin_mm, np.percentile(near[:, :2], 98, axis=0) + margin_mm
    if np.any(hi - lo > max_side_mm):
        # the room is in the box (benches and machines at table height, 2026-12-21: a box clipped to
        # its centre then missed the table). Keep to what the cameras looked at: where their optical
        # axes meet the board plane, and `LOOK_REACH_MM` around the middle 90 % of those points.
        ax = np.array([Rt[2] for Rt in Rs]); down = ax[:, 2] < -0.2
        look = C[down] + (-C[down, 2] / ax[down, 2])[:, None] * ax[down]
        clo, chi = np.percentile(look[:, :2], 5, axis=0) - LOOK_REACH_MM, np.percentile(look[:, :2], 95, axis=0) + LOOK_REACH_MM
        near = near[np.all((near[:, :2] > clo) & (near[:, :2] < chi), axis=1)]
        lo, hi = np.percentile(near[:, :2], 2, axis=0) - margin_mm, np.percentile(near[:, :2], 98, axis=0) + margin_mm
    c = 0.5 * (lo + hi); half = np.minimum(0.5 * (hi - lo), max_side_mm / 2)
    bounds = np.array([c[0] - half[0], c[0] + half[0], c[1] - half[1], c[1] + half[1]])
    np.savez(d / "dense_in.npz", images=np.asarray(imgs, np.uint8), K=Kn, R=np.asarray(Rs), t=np.asarray(ts),
             bounds_mm=bounds, names=np.array(names), sparse_mm=P.astype(np.float32),
             clip=np.array([clip_of(n) for n in names], np.int16))
    return {"frames": len(names), "image_size": [W, H], "bounds_mm": [float(v) for v in bounds],
            "camera_height_mm": [float(np.percentile(C[:, 2], q)) for q in (5, 50, 95)],
            "focal_px": float(Kn[0, 0])}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video", nargs="+", help="a walk-around of the table; several takes of the SAME table (nothing moved) are used together")
    ap.add_argument("--name", required=True)
    ap.add_argument("--out", default=str(ROOT / "out" / "surfaces"))
    ap.add_argument("--step", type=int, default=4, help="one frame kept per this many (more, if --max-frames asks)")
    ap.add_argument("--max-frames", type=int, default=160, help="exhaustive matching grows with the square of this")
    ap.add_argument("--sift-features", type=int, default=5000, help="per frame (CPU matching time grows with its square)")
    ap.add_argument("--threads", type=int, default=8)
    ap.add_argument("--margin-mm", type=float, default=60.0)
    ap.add_argument("--max-side-mm", type=float, default=2200.0)
    ap.add_argument("--redo", default="", help="comma list of stages to run again (frames,sfm,align,export,dense,mesh)")
    ap.add_argument("--until", default="mesh", help="stop after this stage")
    ap.add_argument("--dense-args", default="", help="extra arguments for surface_dense.py")
    ap.add_argument("--prune-above-mm", type=float, default=40.0,
                    help="what stands higher than this is taken off the table (weldgen.surface.mesh.prune_tall); 0 keeps everything")
    args = ap.parse_args()
    d = pathlib.Path(args.out) / args.name; d.mkdir(parents=True, exist_ok=True)
    redo = set(filter(None, args.redo.split(","))); log = {}
    order = ["frames", "sfm", "align", "export", "dense", "mesh"]

    def due(stage, marker):
        return stage in redo or not (d / marker).exists()

    t0 = time.time()
    if due("frames", "images"):
        n = stage_frames([pathlib.Path(v) for v in args.video], d, args.step, args.max_frames); print(f"frames: {n}", flush=True)
    if args.until == "frames":
        return
    if due("sfm", "sparse"):
        _, rec = stage_sfm(d, args.sift_features, args.threads)
    rec = load_sfm(d)
    n_img = len(list((d / "images").glob("*.png")))
    print(f"sfm: {rec.num_reg_images()} of {n_img} frames registered, {rec.num_points3D()} points, "
          f"mean reprojection error {rec.compute_mean_reprojection_error():.2f} px ({time.time() - t0:.0f}s)", flush=True)
    if args.until == "sfm":
        return
    boards = load_boards()
    al = table_frame(rec, d / "images", boards)
    rep = {k: v for k, v in al.items() if k not in ("R", "t", "K", "dist", "poses")}
    rep.update(R=al["R"].tolist(), t=al["t"].tolist(), K=al["K"].tolist(), dist=al["dist"].tolist(),
               registered=rec.num_reg_images(), frames=n_img, points=rec.num_points3D(),
               reprojection_px=float(rec.compute_mean_reprojection_error()),
               video=" + ".join(pathlib.Path(v).name for v in args.video))
    (d / "align.json").write_text(json.dumps(rep, indent=1))
    print(f"align: board {al['primary']} ({al['primary_corners']} corners, rms {al['primary_rms_mm']:.2f} mm, "
          f"max {al['primary_max_mm']:.2f} mm), scale {al['scale_mm_per_unit']:.2f} mm/unit, frames read {al['frames_read']}", flush=True)
    for b, c in al["checks"].items():
        print(f"   check {b}: scale ratio {c['scale_ratio']:.4f}, distances rms {c['distance_rms_mm']:.2f} mm, "
              f"{c['height_above_primary_plane_mm']:+.1f} mm from the {al['primary']} plane, tilt {c['tilt_to_primary_deg']:.2f} deg", flush=True)
    if args.until == "align":
        return
    if due("export", "dense_in.npz") or "align" in redo or "sfm" in redo:
        ex = stage_export(d, rec, al, args.margin_mm, args.max_side_mm)
        (d / "export.json").write_text(json.dumps(ex, indent=1))
        print(f"export: {ex}", flush=True)
    if args.until == "export":
        return
    if due("dense", "dsm.npz") or redo & {"export", "align", "sfm"}:
        cmd = [ISAAC_PYTHON, str(ROOT / "scripts" / "surface_dense.py"), str(d)] + args.dense_args.split()
        r = subprocess.run(cmd, cwd="/tmp", capture_output=True, text=True)
        print("\n".join(ln for ln in r.stdout.splitlines() if ln.startswith(("sweep", "stereo", "table", "support", "specks", "dsm"))), flush=True)
        if r.returncode:
            sys.exit(r.stderr[-3000:])
    if args.until == "dense":
        return
    from weldgen.surface.mesh import build_surface, write_manifest
    info = build_surface(d, name=args.name, prune_above_mm=args.prune_above_mm or None)
    print(f"mesh: {info}", flush=True)
    m = write_manifest(d.parent)
    print(f"manifest: {len(m['surfaces'])} surfaces, set_hash {m['set_hash']}", flush=True)


if __name__ == "__main__":
    main()
