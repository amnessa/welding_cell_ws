"""The look option of a tier-2 render: exposure, metal surfaces, key light - rule `look-0.1`.

A `look:` block on top of a render config (`configs/render/lab_v3.yaml`). It changes colour only:
cameras, alloy, surface condition, dome and the light's own numbers still come from the base
config's stream and the table from its own, so depth and the part and seam masks are those of the
render without it (the clutter is seeded by the full render id and does change).

What it corrects (measured on the 1 119 scenes rendered on 2026-12-22 before it):

* **Exposure.** Nothing adapted the image to the light: the median frame had a mean level of 53 of
  255 and one part in four a median below 20. The cell's D435 runs its auto-exposure: over 355
  stored colour frames of 36 registration runs the frame mean is 117.5, standard deviation 3.9. Here
  each view's gain is solved so that its mean 8-bit level hits a target drawn from that
  distribution, metered over the whole frame as the camera does. It works on the renderer's LINEAR
  image, before the tone curve, so nothing is stretched out of 8 bits. The curve is the renderer's
  own (the ACES fit of Narkowicz 2015, which reproduces its output to 1-2 levels).
* **Metal surfaces.** 19 surface sets, three of them for primed parts and all three black. The
  library of `scripts/fetch_metal_sets.py` replaces them; the size of the pattern and the lightness
  are drawn too, and a primed part gets a primer colour. A bare part keeps the alloy's reflectance on
  average and shows the set's pattern around it, at a drawn roughness between satin and matt: the
  maps' own values are mirror-smooth on most bare sets, which made them all the same chrome. Still one stock per scene (materials-1.1:
  the parts of a scene match).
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

from .materials import ALLOYS, recipe

RULE = "look-0.1"
LUMA = np.array([0.299, 0.587, 0.114], np.float32)      # 8-bit grey, as the real frames were measured
EV_LIMIT = 12.0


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


def srgb_to_linear(v) -> np.ndarray:
    a = np.asarray(v, float) / 255.0
    return np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)


def tone_curve(x: np.ndarray) -> np.ndarray:
    """Linear light -> display value in 0..1: the ACES fit, then the sRGB transfer curve."""
    x = np.maximum(x, 0.0)
    y = np.clip((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0)
    return np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(np.maximum(y, 1e-9), 1 / 2.4) - 0.055)


def auto_expose(hdr: np.ndarray, target: float) -> tuple[np.ndarray, dict]:
    """The 8-bit image of a linear one at the gain that brings its mean grey level to `target`."""
    h = np.nan_to_num(np.asarray(hdr, np.float32)[..., :3], nan=0.0, posinf=65504.0, neginf=0.0)
    meter = h[::4, ::4]
    lo, hi = -EV_LIMIT, EV_LIMIT
    for _ in range(18):                                   # to 1e-4 EV; the mean level rises with the gain
        ev = 0.5 * (lo + hi)
        if float((tone_curve(meter * np.float32(2.0 ** ev)) @ LUMA).mean()) * 255.0 < target:
            lo = ev
        else:
            hi = ev
    rgb = (tone_curve(h * np.float32(2.0 ** ev)) * 255.0 + 0.5).astype(np.uint8)
    grey = rgb @ LUMA
    return rgb, {"ev": round(ev, 4), "target_level": round(float(target), 2), "mean_level": round(float(grey.mean()), 2),
                 "saturated_fraction": round(float((grey > 250).mean()), 5)}


def draw_targets(rng: np.random.Generator, look: dict, n: int) -> list[float]:
    """One mean level per view: the camera's own scatter, cut at two standard deviations."""
    e = look["exposure"]; z = np.clip(rng.standard_normal(n), -2.0, 2.0)
    return [float(e["mean_level"] + e["std_level"] * v) for v in z]


def key_light_rotation(elevation_deg: float, azimuth_deg: float) -> tuple[float, float, float]:
    """USD RotateXYZ of a DistantLight (it shines along its -z) that comes from `elevation_deg`
    above the horizon: tilted about x, then turned about the vertical."""
    return (90.0 - float(elevation_deg), 0.0, float(azimuth_deg))


def draw_finish(rng: np.random.Generator, look: dict, sets: dict, alloy: str, condition: str, jitter: float) -> tuple[dict, dict]:
    """One stock's surface: `(material recipe, record)`. The set is drawn over the condition's sets,
    then the size its pattern has on the part, its lightness and - on a primed part - the primer."""
    ids = sets["conditions"][condition]; aid = str(ids[int(rng.integers(len(ids)))])
    tex = next(t for t in sets["textures"] if t["asset_id"] == aid)
    tile = float(rng.uniform(*look["tile_mm"])); light = float(rng.uniform(*look["lightness"]))
    lo_hi = look["roughness"].get(condition); u = float(rng.uniform()); rough = None if lo_hi is None else lo_hi[0] + u * (lo_hi[1] - lo_hi[0])
    names = sorted(look["primers"]); w = np.array([look["primers"][k]["weight"] for k in names], float)
    primer = str(rng.choice(names, p=w / w.sum()))         # always drawn: the stream does not depend on the condition
    tint = None
    if condition == "primed":
        tint = [float(v) for v in np.minimum(srgb_to_linear(look["primers"][primer]["srgb"]) * light, 0.95)]
    else:
        light = min(light, 0.97 / max(ALLOYS[alloy][1]))   # no metal reflects more than it receives
        if condition in look["roughness"]:                 # bare metal: the alloy's own reflectance, the set's pattern around it
            tint = [float(c * light) for c in ALLOYS[alloy][1]]
    rec = {"asset_id": aid, "roughness_jitter": float(jitter), "tile_mm": tile, "lightness": light,
           **({"primer": primer, "tint_linear": tint} if condition == "primed" else {}), **({} if rough is None else {"roughness": rough})}
    spec = {**recipe(alloy, condition, tex, jitter), "rule": "materials-1.2", "tile_mm": tile, "lightness": light, "assets_dir": sets["_dir"]}
    if tint:
        spec.update(tint=tint, color_mean_linear=tex["color_mean_linear"], albedo_blend=float(look["pattern_contrast"]["primed" if condition == "primed" else "bare"]))
    if rough is not None:                                  # the drawn roughness, with the map's variation around it
        spec.update(roughness_scale=1.0, roughness_bias=rough - float(tex["roughness_mean"]))
    return spec, rec


def restock(rng: np.random.Generator, look: dict, sets: dict, draws: dict) -> dict:
    """The scene's stock drawn again from the library: `draws` with new `textures` (the placement of
    the pattern on each part stays the base draw's) and the recipes by part id."""
    old = draws["textures"]; first = next(iter(old.values()))
    condition = draws["surface_condition"][next(iter(old))]
    spec, rec = draw_finish(rng, look, sets, draws["alloy"], condition, first["roughness_jitter"])
    draws["textures"] = {oid: {**t, **rec} for oid, t in old.items()}
    draws["look"] = {"rule": RULE, "metal_sets": sets["set_hash"], "key_light_from_above": True}
    return {oid: {**spec, "uv_rotation_deg": t["uv_rotation_deg"], "uv_offset": tuple(t["uv_offset"])} for oid, t in old.items()}
