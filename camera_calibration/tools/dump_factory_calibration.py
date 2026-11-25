#!/usr/bin/env python3
"""Dump everything a RealSense D400 camera stores about itself to one JSON file.

Read-only: nothing is written to the camera. Captures device info, every video
stream profile's intrinsics, the extrinsics between the streams, depth scale,
all sensor options (value / range / default), the advanced-mode preset and the
raw depth calibration table (hex + sha256, so a later re-calibration is detectable).

    python dump_factory_calibration.py --out ../d435_<serial>/factory_calibration.json
"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path

import pyrealsense2 as rs


def intrinsics_dict(i):
    return {
        "width": i.width, "height": i.height,
        "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
        "model": str(i.model).split(".")[-1],
        "coeffs": list(i.coeffs),
        "K": [[i.fx, 0.0, i.ppx], [0.0, i.fy, i.ppy], [0.0, 0.0, 1.0]],
    }


def extrinsics_dict(e):
    # librealsense stores rotation column-major: p_to = R * p_from + t
    r = list(e.rotation)
    return {
        "rotation_row_major": [[r[0], r[3], r[6]], [r[1], r[4], r[7]], [r[2], r[5], r[8]]],
        "translation_m": list(e.translation),
    }


def stream_key(p):
    name = p.stream_name()
    return name


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", default="", help="camera serial (default: first device)")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()

    ctx = rs.context()
    devs = [d for d in ctx.query_devices()
            if not args.serial or d.get_info(rs.camera_info.serial_number) == args.serial]
    if not devs:
        raise SystemExit("no matching RealSense device")
    dev = devs[0]

    out = {
        "captured_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
        "source": "device-reported values via pyrealsense2 (factory / on-device calibration)",
        "device": {},
        "sensors": {},
        "intrinsics": {},
        "extrinsics": {},
    }

    for name, ci in rs.camera_info.__members__.items():
        if dev.supports(ci):
            out["device"][name] = dev.get_info(ci)

    representative = {}
    for sensor in dev.query_sensors():
        sname = sensor.get_info(rs.camera_info.name)
        sinfo = {"options": {}}
        for opt in sensor.get_supported_options():
            try:
                rng = sensor.get_option_range(opt)
                sinfo["options"][str(opt).split(".")[-1]] = {
                    "value": sensor.get_option(opt),
                    "min": rng.min, "max": rng.max, "step": rng.step, "default": rng.default,
                    "read_only": sensor.is_option_read_only(opt),
                }
            except Exception as exc:  # some options only answer while streaming
                sinfo["options"][str(opt).split(".")[-1]] = {"error": str(exc)}
        if sensor.is_depth_sensor():
            sinfo["depth_scale_m_per_unit"] = sensor.as_depth_sensor().get_depth_scale()
        out["sensors"][sname] = sinfo

        for p in sensor.get_stream_profiles():
            if not p.is_video_stream_profile():
                continue
            vp = p.as_video_stream_profile()
            key = stream_key(vp)
            res = f"{vp.width()}x{vp.height()}"
            fmt = str(vp.format()).split(".")[-1]
            try:
                intr = intrinsics_dict(vp.get_intrinsics())
            except Exception as exc:
                intr = {"error": str(exc)}
            entry = out["intrinsics"].setdefault(key, {}).setdefault(res, {"formats": [], "fps": []})
            if fmt not in entry["formats"]:
                entry["formats"].append(fmt)
            if vp.fps() not in entry["fps"]:
                entry["fps"].append(vp.fps())
            # rectified (Y8/Z16) and unrectified (Y16) profiles can share a resolution
            tag = "intrinsics_unrectified" if fmt == "Y16" else "intrinsics"
            entry.setdefault(tag, intr)
            # one profile per stream is enough for extrinsics (they are per stream, not per mode)
            if key not in representative and fmt != "Y16":
                representative[key] = vp

    for a, pa in representative.items():
        for b, pb in representative.items():
            if a != b:
                out["extrinsics"][f"{a} -> {b}"] = extrinsics_dict(pa.get_extrinsics_to(pb))
    if "Infrared 1 -> Infrared 2" in out["extrinsics"]:
        out["stereo_baseline_m"] = abs(out["extrinsics"]["Infrared 1 -> Infrared 2"]["translation_m"][0])

    try:
        adv = rs.rs400_advanced_mode(dev)
        if adv.is_enabled():
            out["advanced_mode_preset"] = json.loads(adv.serialize_json())
    except Exception as exc:
        out["advanced_mode_preset"] = {"error": str(exc)}

    try:
        table = bytes(dev.as_auto_calibrated_device().get_calibration_table())
        out["depth_calibration_table"] = {
            "bytes": len(table),
            "sha256": hashlib.sha256(table).hexdigest(),
            "hex": table.hex(),
        }
    except Exception as exc:
        out["depth_calibration_table"] = {"error": str(exc)}

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=2))
    print(f"wrote {args.out}")
    print(f"  {out['device'].get('name')}  s/n {out['device'].get('serial_number')}  "
          f"fw {out['device'].get('firmware_version')}  usb {out['device'].get('usb_type_descriptor')}")


if __name__ == "__main__":
    main()
