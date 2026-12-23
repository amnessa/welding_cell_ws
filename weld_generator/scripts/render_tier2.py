"""Render the tier-2 layer of scenes - Phase 8 M3 (batching in M6 builds on this).

    cd /tmp && PYTHONUNBUFFERED=1 /isaac-sim/python.sh scripts/render_tier2.py \
        --config configs/render/lab_v1.yaml <scene_dir>... [--views N] [--resume] [--no-gate-abort] [--overwrite]

Per scene, in one Isaac app: draws (appearance, environment, cameras) from
sha256(scene_id, render_id); stage; view 0 from the tier-1 camera, twin-gated; views 1..N-1
drawn; masks from the truth; `views/<k>/...`, `render.json`, `render.sha256`. Tier-1 files are
never opened for writing. A scene whose view-0 gate fails is written with `twin_gate.pass =
false` and the run aborts unless `--no-gate-abort`.

A config with a `clutter:` block (configs/render/lab_v1_clutter.yaml, render/clutter.py) draws
appearance and cameras from its BASE config's render_id - the same draws as the plain render
of that scene - then places clutter from its own render_id; `render.json` records both ids
(`render_id`, `base_render_id`) and the clutter under `draws.clutter`, and every view gets a
`mask_clutter.png`.

A view the main draw stream cannot draw in `max_attempts` is drawn from its own retry stream
(`view-retry-1`, render/draws.py draw 9); every other draw is unchanged, so re-rendering a
scene that was rendered before the rule changes only its formerly `undrawable` views.

A scene folder holds ONE render. A scene whose `render.json` has another render_id (a plain
render, when the config has clutter, or the reverse) is skipped unless `--overwrite`, so a
second config can never silently replace a stored corpus's renders.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from weldgen.geom import from_object  # noqa: E402
from weldgen.render.clutter import place_clutter  # noqa: E402
from weldgen.render.config import (SURFACE_SEED_DROP, base_config, hashable_config, load_backgrounds, load_clutter_assets,  # noqa: E402
                                   load_render_assets, load_render_config, render_id)
from weldgen.render.draws import draw_appearance, draw_views, near_limit, primary_seams, render_rng, retry_rng  # noqa: E402
from weldgen.render.gate import format_report, twin_gate  # noqa: E402
from weldgen.render.surface import load_surfaces, place_surface  # noqa: E402
from weldgen.render.masks import seam_and_tack_masks  # noqa: E402
from weldgen.render.hdr import dome_intensity_for  # noqa: E402
from weldgen.render.look import auto_expose, draw_targets, key_light_rotation, load_metal_sets, restock  # noqa: E402
from weldgen.render.materials import recipe  # noqa: E402
from weldgen.render.sensor import sensor_validity, tier_comparison  # noqa: E402
from weldgen.render.writer import existing_render_id, write_render, write_view  # noqa: E402


def material_spec(part, draws: dict, tex_by_id: dict, assets: dict | None):
    """materials-1.1 recipe for a workpiece when the surface set is available; None -> default."""
    if part.role != "workpiece":
        return None
    td = draws.get("textures", {}).get(part.id)
    if not td or assets is None or td["asset_id"] not in tex_by_id:
        return None
    rec = recipe(draws["alloy"], draws["surface_condition"].get(part.id, "ground"), tex_by_id[td["asset_id"]], td["roughness_jitter"])
    return {**rec, "assets_dir": assets["_dir"], "uv_rotation_deg": td["uv_rotation_deg"], "uv_offset": tuple(td["uv_offset"])}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("scenes", nargs="+")
    ap.add_argument("--config", default=str(ROOT / "configs" / "render" / "lab_v1.yaml"))
    ap.add_argument("--views", type=int, default=None, help="override the config's view count")
    ap.add_argument("--resume", action="store_true", help="skip scenes that already have render.sha256")
    ap.add_argument("--no-gate-abort", action="store_true")
    ap.add_argument("--overwrite", action="store_true", help="replace a render made with another render_id")
    args = ap.parse_args()

    cfg = load_render_config(args.config)
    bgs = load_backgrounds(cfg, ROOT); assets = load_render_assets(cfg, ROOT)
    ccfg = cfg.get("clutter"); clutter_assets = load_clutter_assets(cfg, ROOT)
    scfg = cfg.get("surface"); surfaces = load_surfaces(cfg, ROOT)
    look = cfg.get("look"); metal_sets = load_metal_sets(cfg, ROOT)
    rid = render_id(cfg, bgs, assets, clutter_assets, surfaces, metal_sets)
    hcfg = hashable_config(cfg, bgs, assets, clutter_assets, surfaces, metal_sets)
    layered = bool(ccfg or scfg or look or cfg.get("depth_range")); bcfg = base_config(cfg); base_rid = render_id(bcfg, bgs, assets) if layered else rid
    # the metals of the clutter's offcuts come from the same library as the parts'
    metal_assets, metal_cfg = (metal_sets, {**cfg["materials"], "look": look}) if look else (assets, cfg["materials"])
    # the surface is placed from the id of the config with the surface and without the clutter
    surf_rid = render_id(base_config(cfg, SURFACE_SEED_DROP), bgs, assets, None, surfaces) if scfg else None
    asset_note = "none" if assets is None else f"{len(assets['hdris'])} HDRIs / {len(assets['textures'])} surface sets ({assets['set_hash']})"
    print(f"render_id {rid} ({cfg['_source']}), backgrounds {len(bgs['photos'])} photos / {len(bgs['_panoramas'])} panoramas, "
          f"assets: {asset_note}", flush=True)
    if ccfg:
        print(f"clutter {ccfg['rule']}: base render_id {base_rid}, "
              f"{len((clutter_assets or {}).get('assets', []))} models ({(clutter_assets or {}).get('set_hash')})", flush=True)
    if scfg:
        print(f"surface {scfg['rule']}: {len(surfaces['surfaces'])} reconstructed surfaces ({surfaces['set_hash']}): "
              f"{', '.join(s['name'] for s in surfaces['surfaces'])}", flush=True)
    if look:
        print(f"look {look['rule']}: {len(metal_sets['textures'])} metal sets ({metal_sets['set_hash']}), mean level "
              f"{look['exposure']['level']}", flush=True)
    tex_by_id = {t["asset_id"]: t for t in (assets or {}).get("textures", [])}
    hdri_by_name = {h["name"]: h for h in (assets or {}).get("hdris", [])}

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.kit.app
    kit_ver = omni.kit.app.get_app().get_build_version()
    if look:      # above this roughness the renderer replaces traced reflections by an approximation: a visible edge on the metal
        import carb
        carb.settings.get_settings().set("/rtx/reflections/maxRoughness", float(look["reflection_max_roughness"]))
    from weldgen.render.replicator import LabelsMissing, Renderer
    from weldgen.render.usd_stage import CAMERA_PATH, build_stage, clear_stage

    renderer, n_fail, n_other = None, 0, 0
    for sd in args.scenes:
        sd = pathlib.Path(sd); t0 = time.time()
        had = existing_render_id(sd)
        if had is not None and had != rid and not args.overwrite:
            n_other += 1
            print(f"{sd.name}: holds render {had}, this config is {rid}: skipped (--overwrite replaces it)", flush=True)
            continue
        if args.resume and (sd / "render.sha256").exists():
            print(f"{sd.name}: exists, skipped", flush=True); continue
        scene = json.loads((sd / "scene.json").read_text())
        cloud = dict(np.load(sd / "cloud.npz")); seams_npz = dict(np.load(sd / "seams.npz"))
        parts = [from_object(o) for o in scene["objects"]]; meshes = [p.mesh() for p in parts]
        rng = render_rng(scene["scene_id"], base_rid)
        draws = draw_appearance(rng, bcfg, scene, bgs, assets)
        seams = primary_seams(scene, seams_npz)
        views = draw_views(rng, bcfg, scene, seams, parts, args.views,
                           retry=lambda k, sid=scene["scene_id"]: retry_rng(sid, base_rid, k), near_mm=near_limit(cfg, scene))
        finish = restock(render_rng(scene["scene_id"], base_rid + "|look"), look, metal_sets, draws) if look else None
        targets = draw_targets(render_rng(scene["scene_id"], base_rid + "|exposure"), look, len(views)) if look else None
        surf = None
        if scfg:      # the reconstructed table the assembly stands on, instead of the photo plane
            surf, draws["surface"] = place_surface(render_rng(scene["scene_id"], surf_rid + "|surface"), scfg, scene,
                                                   parts, meshes, views, cloud, seams, surfaces)
            if surf is None:
                n_fail += 1
                print(f"{sd.parent.name}/{sd.name}: NO PLACE on any surface: {draws['surface']['tried']} - skipped", flush=True)
                continue
        clutter = []
        if ccfg:
            clutter, draws["clutter"] = place_clutter(render_rng(scene["scene_id"], rid), ccfg, scene, parts, meshes, views,
                                                      cloud, seams, clutter_assets, metal_assets, metal_cfg,
                                                      free_at=surf.free_at if surf is not None else None)
        sub = draws["substrate"]; dome = draws["dome"]; key = draws["key_light"]
        clear_stage()
        h = build_stage(parts, meshes, surface=surf,
                        surface_look={"roughness": draws["surface"]["roughness"], "floor": scfg.get("floor")} if surf is not None else None,
                        substrate=None if surf is not None else {"photo": str(pathlib.Path(bgs["_dir"]) / sub["photo"]),
                                   "span_m": (sub["span_m"], sub["span_m_y"]), "rotation_rad": np.radians(sub["rotation_deg"]),
                                   "roughness": sub["roughness"], "half_m": sub["plane_half_m"]},
                        dome={"texture": (str(pathlib.Path(assets["_dir"]) / dome["file"]) if dome["kind"] == "hdri" else dome["file"]),
                              "intensity": dome_intensity_for(dome, cfg["lighting"], hdri_by_name),
                              "rotation_deg": dome.get("rotation_deg", 0.0)},
                        key_light={"intensity": key["intensity"],
                                   "rotation_xyz_deg": (key_light_rotation(key["elevation_deg"], key["azimuth_deg"]) if look
                                                        else (-key["elevation_deg"], key["azimuth_deg"], 0.0))},
                        material_for=(lambda p: finish.get(p.id)) if look else (lambda p: material_spec(p, draws, tex_by_id, assets)),
                        clutter=clutter)
        cam = scene["camera"]; W, H = cam["width"], cam["height"]
        if renderer is None or (renderer.width, renderer.height) != (W, H):
            renderer = Renderer(CAMERA_PATH, W, H, int(cfg["rt_subframes"]), linear=bool(look))
        entries, gate, broken = [], None, None
        for v in views:
            if v["view_kind"] == "undrawable":
                entries.append(v); continue
            h.set_camera(v["K"], v["T_world_cam"], W, H)
            try:
                out = renderer.render(h.label_by_path, extra_labels=h.clutter_by_path if ccfg else None)
            except LabelsMissing as e:
                broken = f"view {v['view']}: {e}"; break
            if out["retakes"]:
                print(f"   view {v['view']}: id buffer empty, frame taken again ({out['retakes']}x)", flush=True)
            if look:      # the camera's auto-exposure, on the linear image
                out["rgb"], v["exposure"] = auto_expose(out["linear"], targets[v["view"]], (out["mask_object"] > 0) & (out["mask_object"] < 254),
                                                            look["exposure"]["part_min_level"], look["exposure"]["level"][1])
            ms, mt, mstats = seam_and_tack_masks(scene, seams_npz, parts, v["K"], v["T_world_cam"], W, H,
                                                 cfg["masks"]["seam_width_mm"], cfg["masks"]["tack_width_mm"],
                                                 occluders=clutter or None, surface=surf)
            if ccfg:      # the analytic seam mask against the rendered clutter: should be ~0 off silhouettes
                mc = out["mask_clutter"]
                mstats.update(clutter_pixels=int((mc > 0).sum()), seam_px_on_clutter=int(((ms > 0) & (mc > 0)).sum()))
            sv = sensor_validity(out["depth_mm"], out["valid"], out["normals"], v["K"], v["T_world_cam"], scene["noise_model"])
            if v["view"] == 0:
                gate = twin_gate(scene, cloud, meshes, out["depth_mm"], out["valid"], out["mask_object"], seams_npz)
                gate["sensor"] = tier_comparison(scene, cloud, out["depth_mm"], out["valid"], out["normals"], out["mask_object"])
            entries.append(write_view(sd / "views" / str(v["view"]), out["rgb"], out["depth_mm"], out["valid"], ms, mt,
                                      out["mask_object"], {**v, "masks": {"rule": cfg["masks"]["rule"], **mstats},
                                                            "sensor": {"profile": scene["noise_model"].get("profile"), "rule": "D16 deterministic validity; realisation via render.sensor.realise",
                                                                       "realisation_seed": int(scene["noise_model"]["seed"]) + int(v["view"])}},
                                      sensor_valid=sv, mask_clutter=out.get("mask_clutter")))
        if broken:                         # not a render: without its digest the scene counts as still to do
            (sd / "render.sha256").unlink(missing_ok=True); n_fail += 1
            print(f"{sd.parent.name}/{sd.name}: NO LABELS, {broken} - skipped", flush=True); continue
        meta = {"render_id": rid, **({"base_render_id": base_rid} if layered else {}),
                "scene_id": scene["scene_id"], "backend": {"name": "isaac_replicator", "kit": kit_ver},
                "draws": draws, "twin_gate": gate,
                "provenance": {"created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "config_source": cfg["_source"]}}
        digest = write_render(sd, meta, entries, hcfg)
        n_ok = sum(e.get("view_kind") != "undrawable" for e in entries)
        if ccfg:
            print(f"   clutter: {len(clutter)} placed of {draws['clutter']['n_drawn']} drawn "
                  f"({', '.join(it.record.get('asset_id', it.kind) for it in clutter)})", flush=True)
        if scfg:
            print(f"   surface: {surf.name}, yaw {draws['surface']['yaw_deg']:.0f} deg, attempt {draws['surface']['attempts']}, "
                  f"seam hidden per view {draws['surface']['seam_hidden_fraction']}", flush=True)
        print(f"{sd.parent.name}/{sd.name}: {n_ok}/{len(views)} views, alloy {draws['alloy']}, {surf.name if surf is not None else sub['photo']}, "
              f"{format_report(gate)}  sensor agree={gate['sensor']['agreement']:.3f} (t1 {gate['sensor']['tier1_valid_fraction']:.3f} vs t2 {gate['sensor']['tier2_valid_fraction_at_those_pixels']:.3f} on {gate['sensor']['compared_points']} pts)  "
              f"render.sha256 {digest[:12]}  [{time.time() - t0:.1f}s]", flush=True)
        if not gate["pass"]:
            n_fail += 1
            if not args.no_gate_abort:
                print("twin gate FAILED - aborting (use --no-gate-abort to continue)", flush=True); break
    app.close()
    if n_other:
        print(f"{n_other} scene(s) skipped: they hold a render with another render_id", flush=True)
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
