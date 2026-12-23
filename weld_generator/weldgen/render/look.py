"""The look option of a tier-2 render: exposure, metal surfaces, key light - rule `look-0.2`.

A `look:` block on top of a render config (`configs/render/lab_v3.yaml`). It changes colour only:
cameras, alloy, dome and the light's own numbers still come from the base
config's stream and the table from its own, so depth and the part and seam masks are those of the
render without it (the clutter is seeded by the full render id and does change).

What it does (0.2, 2026-12-23; the ranges are the user's, picked on `out/look_examples/scale_*.jpg`):

* **Exposure.** Each view's gain is solved on the renderer's LINEAR image, before the tone curve, so that
  its mean 8-bit level hits a target drawn from `exposure.level`. The curve is the renderer's own (the
  ACES fit of Narkowicz 2015, to 1-2 levels). 0.1 aimed at the cell D435's own frame mean (117.5): with
  metal that is much darker than the table in front of it that is right, but the renders came out washed out.
* **The parts are never lost in the dark.** Where the drawn level leaves the parts' median level under
  `exposure.part_min_level`, the view is exposed until they reach it, at most to the top of the range. A
  black part gives a colour image nothing that depth does not have already.
* **Metal.** `metal_lightness` is the mean reflectance of a part relative to clean steel (iron, RTR4
  Table 9.2), whatever its alloy or set: a bare part keeps its alloy's hue, oxide and rust the set's.
  Measured on 497 views of the cell's real parts, a tube's median level is 0.40 times the frame's mean and
  a plate's 0.89 times; the parts of 0.1 were at about 1.1 times.
* **Shine.** The mean roughness is drawn per surface condition; the set's map varies around it.
* **Stocks.** The surfaces are those of `scripts/fetch_metal_sets.py`: bare CC0 sets with marks of
  handling baked in. No part is painted, few are rusted (`surface_conditions` holds the shares; the base
  draw of the condition is not used). One stock per scene (materials-1.1: the parts of a scene match).
* **Reflections.** The renderer traces them only up to a roughness of 0.3 and approximates them above:
  a map whose roughness crosses 0.3 showed hard-edged white patches. `reflection_max_roughness: 1`
  traces them all, at no measurable cost.
* **Key light.** Its azimuth was applied about the world's y axis, so in half of the scenes it shone
  from below the table. Here it turns about the vertical and always comes from above.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .materials import ALLOYS, F0_TABLE, recipe

RULE = "look-0.2"
LUMA = np.array([0.299, 0.587, 0.114], np.float32)      # 8-bit grey, as the real frames were measured
LUMA_LINEAR = np.array([0.2126, 0.7152, 0.0722])          # luminance of linear RGB
STEEL = float(LUMA_LINEAR @ np.array(F0_TABLE["iron"]))   # metal_lightness 1.0
EV_LIMIT = 12.0
METER_STEP = 4                    # the exposure is metered on every 4th pixel of every 4th row


def load_metal_sets(cfg: dict, root) -> dict | None:
    """The metal library of the `look:` block with its directory, or None without the block."""
    look = cfg.get("look")
    if not look:
        return None
    if look.get("rule") != RULE:
        raise ValueError(f"unknown look rule {look.get('rule')!r}: this code is {RULE}")
    p = Path(root) / look["metal_sets_manifest"]
    if not p.exists():
        raise FileNotFoundError(f"metal set manifest {p} is missing: run scripts/fetch_metal_sets.py")
    m = json.loads(p.read_text()); m["_dir"] = str(p.parent)
    return m


def tone_curve(x: np.ndarray) -> np.ndarray:
    """Linear light -> display value in 0..1: the ACES fit, then the sRGB transfer curve."""
    x = np.maximum(x, 0.0)
    y = np.clip((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0)
    return np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(np.maximum(y, 1e-9), 1 / 2.4) - 0.055)


def _solve(level_at, target: float) -> float:
    """The gain (stops) at which the rising function `level_at(ev)` meets `target`, to 1e-4."""
    lo, hi = -EV_LIMIT, EV_LIMIT
    for _ in range(18):
        ev = 0.5 * (lo + hi)
        lo, hi = (ev, hi) if level_at(ev) < target else (lo, ev)
    return ev


def auto_expose(hdr: np.ndarray, target: float, part: np.ndarray | None = None, part_min: float = 0.0,
                level_max: float = 255.0) -> tuple[np.ndarray, dict]:
    """The 8-bit image of a linear one at the gain that brings its mean grey level to `target` - or higher, up
    to `level_max`, where the median level of the pixels `part` would stay under `part_min`."""
    h = np.nan_to_num(np.asarray(hdr, np.float32)[..., :3], nan=0.0, posinf=65504.0, neginf=0.0)
    meter = h[::METER_STEP, ::METER_STEP]
    grey_of = lambda x, ev: (tone_curve(x * np.float32(2.0 ** ev)) @ LUMA) * 255.0
    ev = _solve(lambda e: float(grey_of(meter, e).mean()), target); drawn = float(target)
    p = h[part] if part is not None and part.any() else None
    if p is not None:
        p = p[:: max(1, len(p) // 20000)]
        if float(np.median(grey_of(p, ev))) < part_min:
            ev = max(ev, min(_solve(lambda e: float(np.median(grey_of(p, e))), part_min), _solve(lambda e: float(grey_of(meter, e).mean()), level_max)))
            target = float(grey_of(meter, ev).mean())
    rgb = (tone_curve(h * np.float32(2.0 ** ev)) * 255.0 + 0.5).astype(np.uint8)
    grey = rgb @ LUMA
    return rgb, {"ev": round(ev, 4), "drawn_level": round(drawn, 2), "target_level": round(float(target), 2), "mean_level": round(float(grey.mean()), 2),
                 "saturated_fraction": round(float((grey > 250).mean()), 5),
                 "part_level": None if p is None else round(float(np.median(grey[part])), 1)}


def draw_targets(rng: np.random.Generator, look: dict, n: int) -> list[float]:
    """One mean level per view, uniform over the range."""
    lo, hi = look["exposure"]["level"]
    return [float(v) for v in rng.uniform(lo, hi, n)]


def key_light_rotation(elevation_deg: float, azimuth_deg: float) -> tuple[float, float, float]:
    """USD RotateXYZ of a DistantLight (it shines along its -z) that comes from `elevation_deg`
    above the horizon: tilted about x, then turned about the vertical."""
    return (90.0 - float(elevation_deg), 0.0, float(azimuth_deg))


def draw_condition(rng: np.random.Generator, look: dict) -> str:
    """A stock's surface condition, by the shares of `surface_conditions`."""
    names = sorted(look["surface_conditions"]); w = np.array([look["surface_conditions"][k] for k in names], float)
    return str(rng.choice(names, p=w / w.sum()))


def draw_finish(rng: np.random.Generator, look: dict, sets: dict, alloy: str, condition: str, jitter: float) -> tuple[dict, dict]:
    """One stock's surface: `(material recipe, record)`. The stock is drawn over the condition's, then the
    size its pattern has on the part, its lightness and its roughness."""
    ids = sets["conditions"][condition]; aid = str(ids[int(rng.integers(len(ids)))])
    tex = next(t for t in sets["textures"] if t["asset_id"] == aid)
    tile = float(rng.uniform(*look["tile_mm"])); light = float(rng.uniform(*look["metal_lightness"])); rough = float(rng.uniform(*look["roughness"][condition]))
    bare = condition in ("ground", "oily")                 # the alloy's hue with the set's pattern around it; oxide and rust are the set's
    hue = np.array(ALLOYS[alloy][1] if bare else tex["color_mean_linear"], float); hue = hue / float(LUMA_LINEAR @ hue)
    rec = {"asset_id": aid, "roughness_jitter": float(jitter), "tile_mm": tile, "lightness": light, "roughness": rough}
    spec = {**recipe(alloy, condition, tex, jitter), "rule": "materials-1.3", "tile_mm": tile, "lightness": light, "assets_dir": sets["_dir"],
            "tint": [float(min(c * light * STEEL, 0.97)) for c in hue], "color_mean_linear": tex["color_mean_linear"],
            "albedo_blend": float(look["pattern_contrast"]) if bare else 1.0,
            "roughness_scale": 1.0, "roughness_bias": rough - float(tex["roughness_mean"])}   # the drawn mean, the map's variation around it
    return spec, rec


def restock(rng: np.random.Generator, look: dict, sets: dict, draws: dict) -> dict:
    """The scene's stock drawn again from the library: `draws` with a new `surface_condition` and new
    `textures` (the placement of the pattern on each part stays the base draw's) and the recipes by part id."""
    old = draws["textures"]; first = next(iter(old.values())); condition = draw_condition(rng, look)
    draws["surface_condition"] = {oid: condition for oid in draws["surface_condition"]}
    spec, rec = draw_finish(rng, look, sets, draws["alloy"], condition, first["roughness_jitter"])
    draws["textures"] = {oid: {**t, **rec} for oid, t in old.items()}
    draws["look"] = {"rule": RULE, "metal_sets": sets["set_hash"], "key_light_from_above": True}
    return {oid: {**spec, "uv_rotation_deg": t["uv_rotation_deg"], "uv_offset": tuple(t["uv_offset"])} for oid, t in old.items()}
