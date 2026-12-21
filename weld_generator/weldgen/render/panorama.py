"""A phone sweep panorama as a dome texture (rule `dome-panorama-0.1`).

A dome light reads its texture as a full sphere: 360 degrees across, 180 degrees top to
bottom (equirectangular). A phone's sweep panorama is neither: it covers part of a turn and
a band about the horizon, on a cylinder (columns are equal steps of azimuth, rows are
`tan(elevation)`). Fed to the dome as it is, it is stretched in both directions - what the
lab panoramas looked like until 2026-12-20.

`sphere_to_strip` gives, for every texel of the sphere, where it falls in the strip, or
nothing: the strip is placed at its own angles, centred on azimuth 0 and on the horizon.
`scripts/make_dome_panoramas.py` resamples the strip with it and fills the rest of the
sphere softly (the fill is light and colour, not content).

The strip does not say how much of a turn it covers; that is an estimate, given as
`coverage_deg`. The vertical field of view follows from it and the strip's shape:
`tan(vfov / 2) = (H / 2) / (W / coverage_rad)`.
"""
from __future__ import annotations

import numpy as np

RULE = "dome-panorama-0.1"


def strip_vfov_deg(width_px: int, height_px: int, coverage_deg: float) -> float:
    """Vertical field of view of a cylindrical strip that covers `coverage_deg` of a turn."""
    f = width_px / np.radians(coverage_deg)                 # pixels per radian of azimuth
    return float(np.degrees(2.0 * np.arctan(0.5 * height_px / f)))


def sphere_to_strip(out_w: int, out_h: int, width_px: int, height_px: int, coverage_deg: float):
    """(map_x, map_y, inside) of an equirectangular image `out_w` x `out_h`: for each texel the
    strip pixel it shows (float32, pixel centres at integers) and whether it lies in the strip.
    Column 0 is azimuth -180 degrees, row 0 is straight up; the strip's centre is at azimuth 0
    on the horizon."""
    f = width_px / np.radians(coverage_deg)
    lon = (np.arange(out_w, dtype=np.float64) + 0.5) / out_w * 2.0 * np.pi - np.pi
    lat = np.pi / 2.0 - (np.arange(out_h, dtype=np.float64) + 0.5) / out_h * np.pi
    x = lon * f + width_px / 2.0 - 0.5
    with np.errstate(over="ignore", invalid="ignore"):
        y = height_px / 2.0 - 0.5 - f * np.tan(np.clip(lat, -1.5, 1.5))
    mx = np.broadcast_to(x[None, :], (out_h, out_w)).astype(np.float32)
    my = np.broadcast_to(y[:, None], (out_h, out_w)).astype(np.float32)
    inside = (mx >= 0) & (mx <= width_px - 1) & (my >= 0) & (my <= height_px - 1)
    return mx, my, inside
