#!/usr/bin/env python3
"""Live sanity check at the camera node's stream configuration.

Streams color + depth (+ both IR imagers) for a few seconds, then reports:
  * the intrinsics/extrinsics the running profile actually hands out,
  * frame timing (fps, drops) and per-frame metadata (exposure, gain, laser, temperature),
  * depth fill rate and temporal noise over a static scene,
and saves a snapshot (color / IR / depth / aligned depth) for later inspection.
Read-only with respect to the camera's stored calibration.

    python live_check.py --out ../d435_<serial>/live_check
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs


def intr(i):
    return {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
            "model": str(i.model).split(".")[-1], "coeffs": list(i.coeffs)}


def meta(frame):
    out = {}
    for name, key in rs.frame_metadata_value.__members__.items():
        if frame.supports_frame_metadata(key):
            out[name] = frame.get_frame_metadata(key)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", default="")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--frames", type=int, default=90, help="frames used for the statistics")
    ap.add_argument("--warmup", type=int, default=45, help="frames dropped first (auto-exposure settling)")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    cfg = rs.config()
    if args.serial:
        cfg.enable_device(args.serial)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.rgb8, args.fps)
    cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)
    cfg.enable_stream(rs.stream.infrared, 1, args.width, args.height, rs.format.y8, args.fps)
    cfg.enable_stream(rs.stream.infrared, 2, args.width, args.height, rs.format.y8, args.fps)
    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    try:
        dev = profile.get_device()
        depth_sensor = dev.first_depth_sensor()
        scale = depth_sensor.get_depth_scale()
        cp = profile.get_stream(rs.stream.color).as_video_stream_profile()
        dp = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        e = dp.get_extrinsics_to(cp)
        report = {
            "config": {"width": args.width, "height": args.height, "fps": args.fps},
            "depth_scale_m_per_unit": scale,
            "color_intrinsics": intr(cp.get_intrinsics()),
            "depth_intrinsics": intr(dp.get_intrinsics()),
            "depth_to_color": {"rotation_column_major": list(e.rotation), "translation_m": list(e.translation)},
        }

        align = rs.align(rs.stream.color)
        for _ in range(args.warmup):
            pipe.wait_for_frames()

        depth_stack, aligned_stack = [], []
        c_ts, d_ts, c_num, d_num = [], [], [], []
        last = None
        for _ in range(args.frames):
            fs = pipe.wait_for_frames()
            d, c = fs.get_depth_frame(), fs.get_color_frame()
            if not d or not c:
                continue
            c_ts.append(c.get_timestamp()); d_ts.append(d.get_timestamp())
            c_num.append(c.get_frame_number()); d_num.append(d.get_frame_number())
            depth_stack.append(np.asanyarray(d.get_data()).copy())
            aligned_stack.append(np.asanyarray(align.process(fs).get_depth_frame().get_data()).copy())
            last = fs

        d, c = last.get_depth_frame(), last.get_color_frame()
        report["timestamp_domain"] = {"color": str(c.get_frame_timestamp_domain()).split(".")[-1],
                                      "depth": str(d.get_frame_timestamp_domain()).split(".")[-1]}
        report["metadata_last_frame"] = {"color": meta(c), "depth": meta(d)}

        def timing(ts, nums):
            dt = np.diff(ts)
            return {"frames": len(ts), "fps_mean": float(1000.0 / dt.mean()),
                    "dt_ms_min_max": [float(dt.min()), float(dt.max())],
                    "dropped": int((nums[-1] - nums[0] + 1) - len(nums))}
        report["timing"] = {"color": timing(c_ts, c_num), "depth": timing(d_ts, d_num),
                            "color_minus_depth_ms_mean_absmax": [
                                float(np.mean(np.array(c_ts) - np.array(d_ts))),
                                float(np.max(np.abs(np.array(c_ts) - np.array(d_ts))))]}

        def depth_stats(stack):
            s = np.stack(stack).astype(np.float64) * scale * 1000.0          # mm
            valid = s > 0
            always = valid.all(axis=0)
            std = np.where(always, s.std(axis=0), np.nan)
            med = np.where(always, np.median(s, axis=0), np.nan)
            out = {"fill_rate_mean": float(valid.mean()), "always_valid_fraction": float(always.mean()),
                   "depth_mm_p5_p50_p95": [float(x) for x in np.nanpercentile(med, [5, 50, 95])],
                   "temporal_std_mm_p50_p90": [float(x) for x in np.nanpercentile(std, [50, 90])]}
            # temporal noise by range band, to compare against the ~depth^2 expectation
            bands = {}
            for lo, hi in [(200, 400), (400, 600), (600, 900), (900, 1500), (1500, 3000)]:
                m = always & (med >= lo) & (med < hi)
                if m.sum() > 2000:
                    bands[f"{lo}-{hi}mm"] = {"pixels": int(m.sum()), "std_mm_p50": float(np.nanmedian(std[m]))}
            out["temporal_std_by_range"] = bands
            return out, med
        report["depth_native"], med_native = depth_stats(depth_stack)
        report["depth_aligned_to_color"], med_aligned = depth_stats(aligned_stack)

        color = np.asanyarray(c.get_data())
        cv2.imwrite(str(args.out / "color.png"), cv2.cvtColor(color, cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(args.out / "ir_left.png"), np.asanyarray(last.get_infrared_frame(1).get_data()))
        cv2.imwrite(str(args.out / "ir_right.png"), np.asanyarray(last.get_infrared_frame(2).get_data()))
        np.save(args.out / "depth_median_native_mm.npy", med_native.astype(np.float32))
        np.save(args.out / "depth_median_aligned_mm.npy", med_aligned.astype(np.float32))

        def vis(med):
            v = np.nan_to_num(med, nan=0.0)
            hi = np.nanpercentile(med, 95) if np.isfinite(med).any() else 1.0
            img = cv2.applyColorMap(np.clip(v / hi * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            img[v == 0] = 0
            return img
        cv2.imwrite(str(args.out / "depth_native_vis.png"), vis(med_native))
        cv2.imwrite(str(args.out / "depth_aligned_vis.png"), vis(med_aligned))
    finally:
        pipe.stop()

    (args.out / "live_check.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
