"""Everything a render pass draws - appearance, environment, lights, drawn cameras.

All draws come from ONE generator seeded by sha256(scene_id, render_id) (the D39 pattern),
never from the tier-1 substreams, and are APPENDED in the order below. Adding a draw later
goes at the end; earlier draws must not move.

    1. alloy (one per scene)         2. surface condition (ONE per scene, recorded per workpiece)
    3. substrate photo + span jitter + rotation + roughness
    4. dome (CC0 HDRI or lab panorama) + exposure     5. key light intensity, elevation, azimuth
    6. surface set + roughness jitter (ONE per scene), then per workpiece: uv rotation, uv offset (2)
    7. dome rotation

`materials-1.1` (user, 2026-09-13): the two parts of a scene are cut from the same stock, so
they share alloy, surface condition AND surface set ("parts should have matching texture");
only the texture placement (uv rotation / offset) differs per part. materials-1.0 drew the
condition and the set per workpiece, which put a primed part next to a bare one and read as
two different metals. A rule change is a new render_id, so draws 2 and 6 could be reshaped;
within a rule the order above stays append-only.
    8. drawn views 1..N-1, each: aim jitter (3), elevation, azimuth, roll, framing
       - redrawn until a primary seam is >= min_visible_fraction visible AND >= min_seam_px
    9. `view-retry-1` (2026-12-17, the frame count): a view the main stream cannot draw in
       `max_attempts` is drawn again, the same way, from ITS OWN stream
       sha256(scene_id | render_id | view-retry | k), up to RETRY_ATTEMPTS times. The main
       stream is never touched, so every view drawn before the rule is drawn exactly as
       before, and the views after a retried one too; only views that were `undrawable`
       change. train_v1 had 24 such views of 36 000 (short seams on a large plate, where one
       attempt in a few hundred succeeds), all in plate scenes.

`depth_range:` (option block, rule `range-0.1`, user 2026-12-23) draws nothing: it moves a drawn
camera back along its own line of sight until the nearest point of the workpieces is
`margin_mm` beyond the sensor profile's blind zone (`near_limit`). Without it every view starts
300 mm from the AIM point whatever the sensor, which left half of the part or more unmeasurable in
88 % of the `stereo_poor` views and 21 % of the `d435` ones. The margin is the user's own practice
with the D435: blind under 280 mm, used from 300 mm. View 0 is the tier-1 camera and never moves.
From further away a short seam covers fewer pixels: a view the main stream cannot draw for that
reason is retried (draw 9) with `min_seam_px` scaled by the distance ratio of its move.
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np

from ..camera import project, sample_pose, standoff_for_framing
from ..visibility import visible_mask


def render_rng(scene_id: str, render_id: str) -> np.random.Generator:
    h = hashlib.sha256(f"{scene_id}|{render_id}".encode()).digest()
    return np.random.default_rng(int.from_bytes(h[:8], "big"))


#: Draw 9: the retry stream of a view the main stream could not draw.
RETRY_RULE = "view-retry-1"
RETRY_ATTEMPTS = 2000
#: The `depth_range:` option block: the drawn cameras stand clear of the sensor's blind zone.
RANGE_RULE = "range-0.1"


def retry_rng(scene_id: str, render_id: str, view: int) -> np.random.Generator:
    """Draw 9's stream for view `view`: a pure function of the three, never of other views."""
    return render_rng(scene_id, f"{render_id}|view-retry|{int(view)}")


def _u(rng, lo_hi):
    return float(rng.uniform(float(lo_hi[0]), float(lo_hi[1])))


def draw_appearance(rng: np.random.Generator, cfg: dict, scene: dict, backgrounds: dict,
                    assets: dict | None = None) -> dict:
    """Draws 1-7. Pure; returns a JSON-able dict that goes into render.json verbatim.

    With `assets` (the CC0 manifest) the dome is drawn over HDRIs + lab panoramas and each
    workpiece gets a surface set of its condition (draw 6) - M5. Without it (tests, or no
    download) the dome is a lab panorama and no textures are drawn; the placeholder look.
    """
    mats = cfg["materials"]; env = cfg["environment"]; lit = cfg["lighting"]
    alloy = str(rng.choice(mats["alloys"]))
    workpieces = [o["id"] for o in scene["objects"] if o["role"] == "workpiece"]
    condition = str(rng.choice(mats["surface_conditions"]))          # 2. one per scene (materials-1.1)
    surface = {oid: condition for oid in workpieces}
    photos = backgrounds["photos"]
    ph = photos[int(rng.integers(len(photos)))]
    span = float(ph["span_m"]) * (1.0 + _u(rng, (-env["span_jitter"], env["span_jitter"])))
    substrate = {"photo": ph["file"], "photo_sha256": ph["sha256"], "span_m": span,
                 "span_m_y": span * ph["height_px"] / ph["width_px"],
                 "rotation_deg": _u(rng, (0.0, 360.0)), "roughness": _u(rng, env["roughness"]),
                 "plane_half_m": float(env["plane_half_m"])}
    # 4. dome: one draw over the CC0 HDRIs and (optionally) the lab panoramas, plus an exposure
    choices = [("hdri", h["name"], h["file"]) for h in (assets or {}).get("hdris", [])]
    if env.get("use_lab_panoramas", True) or not choices:
        choices += [("panorama", Path(pp).name, pp) for pp in backgrounds["_panoramas"]]
    kind, name, file = choices[int(rng.integers(len(choices)))] if choices else ("none", None, None)
    dome = {"kind": kind, "name": name, "file": file, "exposure": _u(rng, lit.get("dome_exposure", (1.0, 1.0)))}
    key = {"intensity": _u(rng, lit["key_intensity"]), "elevation_deg": _u(rng, lit["key_elevation_deg"]),
           "azimuth_deg": _u(rng, lit["key_azimuth_deg"])}
    # 6. ONE surface set of the scene's condition + one roughness jitter (materials-1.1), then per
    #    workpiece (object order) the texture placement: uv rotation, uv offset
    textures = {}
    if assets is not None:
        by_cond = {c: [t for t in assets["textures"] if t["asset_id"] in ids] for c, ids in assets["conditions"].items()}
        pool = by_cond.get(condition) or assets["textures"]
        t = pool[int(rng.integers(len(pool)))]
        jitter = _u(rng, mats.get("roughness_jitter", (1.0, 1.0)))
        for oid in workpieces:
            textures[oid] = {"asset_id": t["asset_id"], "uv_rotation_deg": _u(rng, mats.get("uv_rotation_deg", (0.0, 0.0))),
                             "uv_offset": [float(rng.uniform()), float(rng.uniform())],
                             "roughness_jitter": jitter}
    # 7. dome rotation
    dome["rotation_deg"] = _u(rng, lit.get("dome_rotation_deg", (0.0, 0.0)))
    return {"alloy": alloy, "surface_condition": surface, "substrate": substrate, "dome": dome, "key_light": key,
            "textures": textures}


def primary_seams(scene: dict, seams_npz) -> dict[int, tuple[np.ndarray, np.ndarray]]:
    """`{seam id: (points, approach)}` for seams that are weldable AND match the joint type."""
    out = {}
    for s in scene["seams"]:
        if s["weldable"] and s["matches_joint_type"]:
            out[s["id"]] = (np.asarray(seams_npz[f"seam_{s['id']}"], float),
                            np.asarray(seams_npz[f"seam_{s['id']}_approach"], float))
    return out


def seam_visibility(T, K, W, H, parts, seams: dict) -> tuple[float, int]:
    """Best (visible fraction, distinct image pixels) over the primary seams for a camera."""
    best_f, best_px = 0.0, 0
    for pts, ap in seams.values():
        vis = visible_mask(pts, ap, parts, T, K, W, H, 0.0, face_test=False)
        if vis.any():
            uv, _ = project(pts[vis], T, K)
            n_px = len(np.unique(np.round(uv).astype(int), axis=0))
        else:
            n_px = 0
        best_f, best_px = max(best_f, float(vis.mean())), max(best_px, n_px)
    return best_f, best_px


def near_limit(cfg: dict, scene: dict) -> float | None:
    """Least depth (mm) the `depth_range:` block allows any point of the workpieces in a drawn view."""
    block = cfg.get("depth_range")
    if not block:
        return None
    if block.get("rule") != RANGE_RULE:
        raise ValueError(f"depth_range rule {block.get('rule')!r} is not {RANGE_RULE!r}")
    return float(scene["noise_model"]["min_z_mm"]) + float(block["margin_mm"])


def _try_view(rng, k, dv, centre, span, K, fx, W, H, parts, seams, cam, near=None, scale_px=False) -> dict | None:
    """One attempt of draw 8 (or 9) for view `k`: the drawn view, or None if it fails the rules."""
    aim = centre + rng.uniform(-1.0, 1.0, 3) * float(dv["aim_jitter_frac"]) * span
    el, az, roll, fr = _u(rng, dv["elevation_deg"]), _u(rng, (0.0, 360.0)), _u(rng, dv["roll_deg"]), _u(rng, dv["framing_frac"])
    standoff = float(np.clip(standoff_for_framing(span, fr, fx, W, H), *dv["standoff_mm"]))
    T = sample_pose(aim, standoff, el, az, roll)
    extra, min_px = {}, int(dv["min_seam_px"])
    if near is not None:      # (least depth, workpiece vertices): back along the line of sight, same direction and aim
        near_mm, P = near
        nearest = standoff + float(((P - aim) @ T[:3, 2]).min())
        if nearest < near_mm:
            extra = {"standoff_before_range_mm": standoff}
            standoff += near_mm - nearest; nearest = near_mm
            T = sample_pose(aim, standoff, el, az, roll)
            if scale_px:
                min_px = int(np.ceil(min_px * extra["standoff_before_range_mm"] / standoff)); extra["min_seam_px"] = min_px
        extra["nearest_part_mm"] = nearest
    f, px = seam_visibility(T, K, W, H, parts, seams)
    if f >= float(dv["min_visible_fraction"]) and px >= min_px:
        return {"view": k, "view_kind": "drawn", "K": cam["K"], "T_world_cam": T.tolist(),
                "width": W, "height": H, "elevation_deg": el, "azimuth_deg": az, "roll_deg": roll,
                "framing_frac": fr, "standoff_mm": standoff, **extra, "aim_mm": aim.tolist(),
                "best_primary_visible": f, "best_primary_seam_px": px}
    return None


def draw_views(rng: np.random.Generator, cfg: dict, scene: dict, seams: dict, parts,
               n_views: int | None = None, retry=None, near_mm: float | None = None) -> list[dict]:
    """View 0 = the tier-1 camera verbatim; views 1..N-1 drawn with the training ranges.

    `retry(k)` -> the generator of draw 9 for view k (`retry_rng` bound to the scene and the
    render id); None draws no retries, as renders made before `view-retry-1` did.
    `near_mm` (`near_limit`) keeps every point of the workpieces at least that deep in the drawn views.
    """
    cam = scene["camera"]; K = np.asarray(cam["K"], float); W, H = int(cam["width"]), int(cam["height"])
    dv = cfg["drawn_views"]; n_views = int(cfg["views"] if n_views is None else n_views)
    f0, px0 = seam_visibility(np.asarray(cam["T_world_cam"], float), K, W, H, parts, seams)
    views = [{"view": 0, "view_kind": "tier1", "K": cam["K"], "T_world_cam": cam["T_world_cam"],
              "width": W, "height": H, "elevation_deg": cam.get("elevation_deg"),
              "standoff_mm": cam.get("standoff_mm"), "attempts": 0,
              "best_primary_visible": f0, "best_primary_seam_px": px0}]
    span = max(float(np.max(o["dims_mm"])) for o in scene["objects"] if o["role"] == "workpiece")
    centre = (np.mean([p.mean(0) for p, _ in seams.values()], 0) if seams
              else np.mean([np.asarray(o["T_world_part"], float)[:3, 3] for o in scene["objects"]], 0))
    fx = float(K[0, 0])
    near = None
    if near_mm is not None:
        wp = {o["id"] for o in scene["objects"] if o["role"] == "workpiece"}
        near = (float(near_mm), np.vstack([np.asarray(p.mesh().vertices, float) for p in parts if p.id in wp]))
    n_main = int(dv["max_attempts"])
    for k in range(1, n_views):
        chosen = None
        for attempt in range(1, n_main + 1):
            chosen = _try_view(rng, k, dv, centre, span, K, fx, W, H, parts, seams, cam, near)
            if chosen is not None:
                chosen["attempts"] = attempt
                break
        if chosen is None and retry is not None and seams:
            rr = retry(k)
            for attempt in range(1, RETRY_ATTEMPTS + 1):
                chosen = _try_view(rr, k, dv, centre, span, K, fx, W, H, parts, seams, cam, near, scale_px=True)
                if chosen is not None:
                    chosen.update(attempts=n_main, draw_stream="retry", retry_rule=RETRY_RULE,
                                  retry_attempts=attempt)
                    break
            if chosen is None:
                chosen = {"view": k, "view_kind": "undrawable", "attempts": n_main,
                          "retry_rule": RETRY_RULE, "retry_attempts": RETRY_ATTEMPTS}
        if chosen is None:
            chosen = {"view": k, "view_kind": "undrawable", "attempts": n_main}
        views.append(chosen)
    return views
