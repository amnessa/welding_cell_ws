#!/usr/bin/env python3
"""Report-only run of the D400 on-chip self-calibration: how far is the stored
depth (stereo) calibration from what the camera would choose now?

Nothing is kept: the candidate table the firmware proposes is NOT set and NOT
written to flash. The stored table is hashed before and after to prove it; if it
ever differed, the original is put back in RAM.

Health-check number (Intel's convention):
    |h| < 0.25   good, leave it alone
    0.25 - 0.75  could be improved
    |h| > 0.75   re-calibration needed

Point the camera at a static scene with texture and >50 % valid depth (projector on).

    python onchip_health_check.py --out ../d435_<serial>/onchip_health.json
"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path

import pyrealsense2 as rs

SPEEDS = {"very_fast": 0, "fast": 1, "medium": 2, "slow": 3}
SCANS = {"intrinsic": 0, "extrinsic": 1}


def sha(table):
    return hashlib.sha256(bytes(table)).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", choices=SPEEDS, default="slow")
    ap.add_argument("--repeats", type=int, default=2, help="runs per scan type (repeatability)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    ctx = rs.context()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.depth, 256, 144, rs.format.z16, 90)   # the mode the firmware routine needs
    pipe = rs.pipeline(ctx)
    profile = pipe.start(cfg)
    result = {"captured_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
              "speed": args.speed, "runs": []}
    try:
        for _ in range(30):
            pipe.wait_for_frames()
        dev = profile.get_device()
        adev = dev.as_auto_calibrated_device()
        original = adev.get_calibration_table()
        result["table_sha256_before"] = sha(original)

        for scan in SCANS:
            for i in range(args.repeats):
                params = json.dumps({"calib type": 0, "speed": SPEEDS[args.speed], "scan parameter": SCANS[scan]})
                try:
                    candidate, health = adev.run_on_chip_calibration(params, lambda p: None, 30000)
                    if isinstance(health, (tuple, list)):     # (health, focal-length health) on newer SDKs
                        health = health[0]
                    run = {"scan": scan, "health": health, "candidate_table_sha256": sha(candidate),
                           "candidate_differs_from_stored": bytes(candidate) != bytes(original)}
                except Exception as exc:
                    run = {"scan": scan, "error": str(exc)}
                print(run)
                result["runs"].append(run)

        after = adev.get_calibration_table()
        result["table_sha256_after"] = sha(after)
        result["stored_table_unchanged"] = bytes(after) == bytes(original)
        if not result["stored_table_unchanged"]:
            adev.set_calibration_table(original)          # RAM only; flash was never written
            result["restored_original_in_ram"] = True
    finally:
        pipe.stop()

    print(json.dumps({k: v for k, v in result.items() if k != "runs"}, indent=2))
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
