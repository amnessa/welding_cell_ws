#!/usr/bin/env python3
"""Capture ChArUco views for an independent check of the camera's calibration.

Each view saves, with the camera standing still:
    color_NNN.png      1280x720 colour (what the camera node publishes)
    irl_NNN.png / irr_NNN.png   left / right infrared with the projector OFF (clean corners)
    depth_NNN.png      16-bit depth, projector ON, median of several frames, native (= left IR) pixel grid
plus meta.json with the intrinsics / extrinsics the camera reported for these exact streams.
Nothing is written to the camera; the projector state is restored on exit.

Keys:  SPACE capture   a toggle auto-capture   u undo last   q / ESC finish

What makes a good set (the solver can only be as good as this):
  * 30+ views; the board must reach every cell of the on-screen grid, corners of the image included
  * tilt the board/camera 20-40 deg in different directions - fronto-parallel views alone cannot
    separate focal length from distance
  * several distances across your working range (e.g. 0.30 - 0.60 m)
  * camera motionless at the moment of capture, no glare on the board

    python charuco_capture.py --out ../d435_<serial>/charuco_views
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

from charuco_common import add_board_args, board_spec, detect, make_board

GRID = (8, 5)          # coverage cells (x, y)


def intr(i):
    return {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
            "model": str(i.model).split(".")[-1], "coeffs": list(i.coeffs)}


def extr(a, b):
    e = a.get_extrinsics_to(b)
    r = list(e.rotation)   # column-major
    return {"R": [[r[0], r[3], r[6]], [r[1], r[4], r[7]], [r[2], r[5], r[8]]], "t_m": list(e.translation)}


def wait_emitter(pipe, want_on, max_frames=30):
    """Frames keep arriving for a moment in the old projector state; skip until it flipped."""
    key = rs.frame_metadata_value.frame_laser_power_mode
    fs = None
    for i in range(max_frames):
        fs = pipe.wait_for_frames()
        ir = fs.get_infrared_frame(1)
        if ir and ir.supports_frame_metadata(key):
            if bool(ir.get_frame_metadata(key)) == want_on and i >= 3:
                return fs
        elif i >= 10:      # no metadata: just wait it out
            return fs
    return fs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--serial", default="")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--min-corners", type=int, default=6)
    ap.add_argument("--depth-frames", type=int, default=7, help="depth frames medianed per view")
    ap.add_argument("--steady-frames", type=int, default=15,
                    help="frames (30 per s) without drift before an automatic capture")
    ap.add_argument("--max-shift-px", type=float, default=0.7,
                    help="a view is rejected when a corner moved more than this while it was taken")
    ap.add_argument("--auto", action=argparse.BooleanOptionalAction, default=True,
                    help="capture by itself when the board is steady and the view is new")
    add_board_args(ap)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    spec = board_spec(args)
    board, detector = make_board(spec)

    cfg = rs.config()
    if args.serial:
        cfg.enable_device(args.serial)
    W, H = args.width, args.height
    cfg.enable_stream(rs.stream.color, W, H, rs.format.bgr8, args.fps)
    cfg.enable_stream(rs.stream.depth, W, H, rs.format.z16, args.fps)
    cfg.enable_stream(rs.stream.infrared, 1, W, H, rs.format.y8, args.fps)
    cfg.enable_stream(rs.stream.infrared, 2, W, H, rs.format.y8, args.fps)
    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    dev = profile.get_device()
    depth_sensor = dev.first_depth_sensor()
    emitter_before = depth_sensor.get_option(rs.option.emitter_enabled)

    cp = profile.get_stream(rs.stream.color).as_video_stream_profile()
    dp = profile.get_stream(rs.stream.depth).as_video_stream_profile()
    lp = profile.get_stream(rs.stream.infrared, 1).as_video_stream_profile()
    rp = profile.get_stream(rs.stream.infrared, 2).as_video_stream_profile()
    meta = {
        "device": {"name": dev.get_info(rs.camera_info.name),
                   "serial": dev.get_info(rs.camera_info.serial_number),
                   "firmware": dev.get_info(rs.camera_info.firmware_version)},
        "board": spec,
        "depth_scale_m_per_unit": depth_sensor.get_depth_scale(),
        "intrinsics": {"color": intr(cp.get_intrinsics()), "depth": intr(dp.get_intrinsics()),
                       "ir_left": intr(lp.get_intrinsics()), "ir_right": intr(rp.get_intrinsics())},
        # p_to = R @ p_from + t
        "extrinsics": {"depth_to_color": extr(dp, cp), "ir_left_to_ir_right": extr(lp, rp),
                       "ir_left_to_color": extr(lp, cp)},
        "views": [],
    }
    K = np.array([[meta["intrinsics"]["color"]["fx"], 0, meta["intrinsics"]["color"]["ppx"]],
                  [0, meta["intrinsics"]["color"]["fy"], meta["intrinsics"]["color"]["ppy"]], [0, 0, 1]])

    existing = sorted(args.out.glob("color_*.png"))
    if existing:
        raise SystemExit(f"{args.out} already holds {len(existing)} views - use a new folder")

    coverage = np.zeros((GRID[1], GRID[0]), int)
    poses, steady, prev_pts, ref_pts, auto, flash = [], 0, None, None, args.auto, 0.0
    win = "charuco capture  [SPACE capture | a auto | u undo | q finish]"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, W, H)

    def capture(trigger_det):
        """One view, or None when the camera moved while it was being taken. The colour image
        saved is the one exposed WITH the infrared pair (the same frameset), not the earlier
        frame that triggered the capture: on 2026-11-26 the two were 0.3-0.6 s apart, the arm
        drifted in between, and colour and IR saw the board 2.3 mm apart (median of 87 views)."""
        n = len(meta["views"])
        stack = []
        for _ in range(args.depth_frames):
            stack.append(np.asanyarray(pipe.wait_for_frames().get_depth_frame().get_data()).astype(np.float32))
        stack = np.stack(stack)
        stack[stack == 0] = np.nan
        with np.errstate(all="ignore"):
            depth = np.nan_to_num(np.nanmedian(stack, axis=0), nan=0.0).astype(np.uint16)
        depth_sensor.set_option(rs.option.emitter_enabled, 0)
        fs = wait_emitter(pipe, want_on=False)
        while not fs.get_color_frame():                 # the colour frame of the same instant
            fs = pipe.wait_for_frames()
        irl = np.asanyarray(fs.get_infrared_frame(1).get_data()).copy()
        irr = np.asanyarray(fs.get_infrared_frame(2).get_data()).copy()
        color_bgr = np.asanyarray(fs.get_color_frame().get_data()).copy()
        depth_sensor.set_option(rs.option.emitter_enabled, 1)
        # did the camera move between the trigger and now (depth frames, projector switch)?
        end = detect(cv2.cvtColor(color_bgr, cv2.COLOR_BGR2GRAY), board, detector, args.min_corners)
        moved = None
        if end is None:
            moved = "board lost"
        else:
            common, ia, ib = np.intersect1d(trigger_det[0], end[0], return_indices=True)
            if len(common) < args.min_corners:
                moved = "board lost"
            else:
                shift = float(np.abs(trigger_det[2][ia] - end[2][ib]).max())
                if shift > args.max_shift_px:
                    moved = f"moved {shift:.1f} px"
        if moved:
            wait_emitter(pipe, want_on=True)
            print(f"view rejected: {moved} during the capture - hold the camera still")
            return None
        cv2.imwrite(str(args.out / f"color_{n:03d}.png"), color_bgr)
        cv2.imwrite(str(args.out / f"irl_{n:03d}.png"), irl)
        cv2.imwrite(str(args.out / f"irr_{n:03d}.png"), irr)
        cv2.imwrite(str(args.out / f"depth_{n:03d}.png"), depth)
        wait_emitter(pipe, want_on=True)
        return n

    try:
        wait_emitter(pipe, want_on=True)
        while True:
            fs = pipe.wait_for_frames()
            c = fs.get_color_frame()
            if not c:
                continue
            color = np.asanyarray(c.get_data()).copy()
            gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
            det = detect(gray, board, detector, args.min_corners)
            view = color.copy()

            # coverage grid
            cw, ch = W / GRID[0], H / GRID[1]
            cells = [((gx, gy), (int(gx * cw), int(gy * ch)), (int((gx + 1) * cw), int((gy + 1) * ch)))
                     for gy in range(GRID[1]) for gx in range(GRID[0])]
            overlay = view.copy()                       # tint the cells no corner has reached yet
            for (gx, gy), p0, p1 in cells:
                if coverage[gy, gx] == 0:
                    cv2.rectangle(overlay, p0, p1, (0, 0, 255), -1)
            view = cv2.addWeighted(overlay, 0.18, view, 0.82, 0)
            for (gx, gy), p0, p1 in cells:
                    cv2.rectangle(view, p0, p1, (90, 90, 90), 1)
                    cv2.putText(view, str(coverage[gy, gx]), (p0[0] + 6, p0[1] + 20),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)

            status, new_view, pose = "no board", False, None
            if det is not None:
                ids, obj, img = det
                for (u, v) in img:
                    cv2.circle(view, (int(round(u)), int(round(v))), 5, (0, 255, 0), 2)
                ok, rvec, tvec = cv2.solvePnP(obj, img, K, None)
                if ok:
                    pose = (cv2.Rodrigues(rvec)[0], tvec.reshape(3))
                    new_view = all(np.linalg.norm(pose[1] - t) > 0.04 or
                                   np.degrees(np.arccos(np.clip((np.trace(pose[0].T @ R) - 1) / 2, -1, 1))) > 8
                                   for R, t in poses)
                # steady = no drift since the run began (a frame-to-frame test lets a slow
                # drift through: 0.3 px per frame is 5 mm/s at 0.5 m)
                if ref_pts is not None and len(ref_pts) == len(img) and np.abs(ref_pts - img).max() < 0.4:
                    steady += 1
                else:
                    steady, ref_pts = 0, img
                prev_pts = img
                dist = f"{pose[1][2] * 1000:.0f} mm" if pose else "?"
                status = (f"{len(ids)} corners  {dist}  "
                          f"{'steady' if steady >= args.steady_frames else 'moving'}  {'NEW view' if new_view else 'seen already'}")
            else:
                prev_pts, ref_pts, steady = None, None, 0

            cv2.putText(view, f"views {len(meta['views'])}   auto {'ON' if auto else 'off'}   {status}",
                        (10, H - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(view, f"views {len(meta['views'])}   auto {'ON' if auto else 'off'}   {status}",
                        (10, H - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)
            if time.time() - flash < 0.25:
                cv2.rectangle(view, (0, 0), (W - 1, H - 1), (255, 255, 255), 12)
            cv2.imshow(win, view)
            key = cv2.waitKey(1) & 0xFF

            want = key == ord(" ") or (auto and det is not None and new_view and steady >= args.steady_frames)
            if want and det is not None:
                n = capture(det)
                if n is None:
                    steady, prev_pts, ref_pts = 0, None, None
                    continue
                ids, obj, img = det
                for (u, v) in img:
                    coverage[min(int(v / ch), GRID[1] - 1), min(int(u / cw), GRID[0] - 1)] += 1
                if pose:
                    poses.append(pose)
                meta["views"].append({"index": n, "corners_color": int(len(ids)),
                                      "distance_m": float(pose[1][2]) if pose else None,
                                      "cells": [[min(int(v / ch), GRID[1] - 1), min(int(u / cw), GRID[0] - 1)]
                                                for (u, v) in img]})
                (args.out / "meta.json").write_text(json.dumps(meta, indent=1))
                print(f"view {n}: {len(ids)} corners, {meta['views'][-1]['distance_m']}")
                flash, steady, prev_pts, ref_pts = time.time(), 0, None, None
            elif key == ord("a"):
                auto = not auto
            elif key == ord("u") and meta["views"]:
                v = meta["views"].pop()
                for gy, gx in v["cells"]:
                    coverage[gy, gx] -= 1
                if poses:
                    poses.pop()
                for stem in ("color", "irl", "irr", "depth"):
                    (args.out / f"{stem}_{v['index']:03d}.png").unlink(missing_ok=True)
                (args.out / "meta.json").write_text(json.dumps(meta, indent=1))
            elif key in (ord("q"), 27):
                break
    finally:
        try:
            depth_sensor.set_option(rs.option.emitter_enabled, emitter_before)
        except Exception:
            pass
        pipe.stop()
        cv2.destroyAllWindows()

    (args.out / "meta.json").write_text(json.dumps(meta, indent=1))
    empty = int((coverage == 0).sum())
    print(f"\n{len(meta['views'])} views in {args.out}; {empty} of {coverage.size} image cells never saw a corner")
    print(f"next:  python charuco_calibrate.py --views {args.out}")


if __name__ == "__main__":
    main()
