#!/usr/bin/env python3
"""Dome textures from the lab's sweep panoramas (`weldgen/render/panorama.py`).

    ../.venv_recon/bin/python scripts/make_dome_panoramas.py            # needs OpenCV and Pillow

Reads the originals in `out/background_panorama/` (as the phone wrote them) and writes, for
each, a full-sphere image `out/background_panorama_dome/<stem>.jpeg` with the strip at its
own angles and a soft fill around it, plus `dome.json` (what was assumed, file hashes).

The names end in `.jpeg` on purpose: the render id hashes the panoramas' file names, and the
tier-2 renders were made with `panorama1.jpeg` and `panorama2.jpeg` (render id b1cec5a0). The
same names keep the id, so every scene keeps its cameras, lights and its dome draw.
"""
import argparse
import hashlib
import json
import pathlib
import sys

import cv2
import numpy as np
from PIL import Image, ImageOps

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldgen.render.panorama import RULE, sphere_to_strip, strip_vfov_deg  # noqa: E402

Image.MAX_IMAGE_PIXELS = None


def _blur_wrap(im: np.ndarray, sx: float, sy: float) -> np.ndarray:
    """Gaussian blur that wraps around in azimuth."""
    pad = int(min(im.shape[1], 3 * sx + 1))
    ext = cv2.copyMakeBorder(im, 0, 0, pad, pad, cv2.BORDER_WRAP)
    return cv2.GaussianBlur(ext, (0, 0), sigmaX=sx, sigmaY=max(sy, 0.1), borderType=cv2.BORDER_REPLICATE)[:, pad:-pad]


def dome_image(strip: np.ndarray, out_w: int, coverage_deg: float) -> np.ndarray:
    """The full sphere (out_w x out_w/2, float32 BGR 0-255) with the strip in place."""
    out_h = out_w // 2; H, W = strip.shape[:2]
    mx, my, inside = sphere_to_strip(out_w, out_h, W, H, coverage_deg)
    band = cv2.remap(strip, mx, my, cv2.INTER_AREA if W > out_w * coverage_deg / 360.0 else cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE).astype(np.float32)

    # the fill, built small: the strip's colours carried outward (nearest strip texel), then blurred
    # more the further a texel is from the strip, and drawn to one colour at each pole
    k = max(1, out_w // 1024); sw, sh = out_w // k, out_h // k
    small = cv2.resize(band, (sw, sh), interpolation=cv2.INTER_AREA)
    ins = cv2.resize(inside.astype(np.uint8), (sw, sh), interpolation=cv2.INTER_NEAREST) > 0
    pad = sw // 2                                            # wrap in azimuth, so the gap is filled from both ends
    insx = np.hstack([ins[:, -pad:], ins, ins[:, :pad]]); smx = np.hstack([small[:, -pad:], small, small[:, :pad]])
    dist, lab = cv2.distanceTransformWithLabels((~insx).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    src = np.zeros(int(lab.max()) + 1, np.int64); yy, xx = np.nonzero(insx); src[lab[yy, xx]] = yy * insx.shape[1] + xx
    near = smx.reshape(-1, 3)[src[lab]]                      # each texel takes its nearest strip texel's colour
    near = near[:, pad:-pad]; dist = dist[:, pad:-pad] * (360.0 / sw)          # degrees from the strip
    soft = _blur_wrap(near, sw / 90.0, sh / 60.0); softer = _blur_wrap(near, sw / 12.0, sh / 16.0)
    t = np.clip(dist / 20.0, 0.0, 1.0)[..., None]
    fill = (1.0 - t) * soft + t * softer
    lat = 90.0 - (np.arange(sh) + 0.5) / sh * 180.0
    for half in (lat > 0, lat < 0):                          # one colour at each pole: an equirectangular row there is a point
        pole = softer[half].reshape(-1, 3).mean(0)
        w = np.clip((np.abs(lat) - 60.0) / 25.0, 0.0, 1.0)[:, None, None] * half[:, None, None]
        fill = (1.0 - w) * fill + w * pole
    fill = cv2.resize(fill, (out_w, out_h), interpolation=cv2.INTER_CUBIC)

    # grain on the fill: a smooth 8-bit gradient shows as contour bands once the dome's exposure
    # stretches it; a little noise (the same every run) breaks them up
    g = np.random.default_rng(0).normal(0.0, 1.0, (out_h, out_w)).astype(np.float32)
    fill = fill + (3.0 * cv2.GaussianBlur(g, (0, 0), 0.8) / 0.35)[..., None] * 0.35

    # feather: the last 1.5 degrees of the strip fade into the fill, so its edge is not a line
    edge = cv2.distanceTransform(inside.astype(np.uint8), cv2.DIST_L2, 3) * (360.0 / out_w)
    a = np.clip(edge / 1.5, 0.0, 1.0)[..., None]
    return a * band + (1.0 - a) * fill


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(ROOT / "out" / "background_panorama"))
    ap.add_argument("--out", default=str(ROOT / "out" / "background_panorama_dome"))
    ap.add_argument("--width", type=int, default=8192, help="of the sphere image; its height is half")
    ap.add_argument("--coverage-deg", type=float, default=340.0,
                    help="how much of a turn a strip covers - an estimate (see dome.json)")
    args = ap.parse_args()
    src, out = pathlib.Path(args.src), pathlib.Path(args.out); out.mkdir(parents=True, exist_ok=True)
    info = {"rule": RULE, "sphere_px": [args.width, args.width // 2], "coverage_deg": args.coverage_deg,
            "coverage_is": "an estimate: both strips show nearly a full turn of the room without their ends meeting; "
                           "a cylindrical strip of this shape cannot cover more than 360 degrees with a vertical field under 88",
            "panoramas": []}
    for f in sorted(p for p in src.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png")):
        strip = np.asarray(ImageOps.exif_transpose(Image.open(f)).convert("RGB"))[..., ::-1].copy()   # upright, BGR
        H, W = strip.shape[:2]
        dome = np.clip(dome_image(strip, args.width, args.coverage_deg), 0, 255).astype(np.uint8)
        dst = out / (f.stem + ".jpeg")
        cv2.imwrite(str(dst), dome, [cv2.IMWRITE_JPEG_QUALITY, 95])
        e = {"file": dst.name, "source": f.name, "source_px": [W, H], "source_sha256": hashlib.sha256(f.read_bytes()).hexdigest(),
             "vfov_deg": round(strip_vfov_deg(W, H, args.coverage_deg), 2),
             "strip_px_per_deg": round(W / args.coverage_deg, 1), "sphere_px_per_deg": round(args.width / 360.0, 1),
             "sha256": hashlib.sha256(dst.read_bytes()).hexdigest()}
        info["panoramas"].append(e); print(e, flush=True)
    (out / "dome.json").write_text(json.dumps(info, indent=1))


if __name__ == "__main__":
    main()
