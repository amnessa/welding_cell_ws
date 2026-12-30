#!/usr/bin/env python3
"""Phase 9, the real test set: turn one multi-view capture into a configuration folder laid
out like the generator's tiers. No robot motion, no ROS.

    python3 scripts/phase9_record.py list                      # the configurations and which are recorded
    python3 scripts/phase9_record.py next                      # the id of the next one to record
    python3 scripts/phase9_record.py show <id>                 # what to place for it
    python3 scripts/phase9_record.py check <id>                # are exactly its parts saved in the cell?
    python3 scripts/phase9_record.py add <id> [--capture DIR] [--note ".."]
    python3 scripts/phase9_record.py models                    # the model files the list uses
    python3 scripts/phase9_record.py --group plates list       # one group of the list only

`add` is what `run_phase9_capture.sh` calls after refine_pose and welding_points. It writes

    <out>/<joint>/<stratum>/<id>/
        real.json          the configuration, the parts and their poses, the cameras, the seams and
                           tacks, where each number comes from, a QA line per part
        cad/<model>.ply    the parts' models as registered (their own frame, mm)
        cloud.npz          TIER-1 STYLE: the models' surfaces at the refined poses (xyz, normals,
                           object_id), world frame, mm - noiseless, as a rendered scene's cloud is
        scan.npz           the measured cloud of all views near the parts (xyz mm, rgb, view)
        seams.npz          TIER-1 STYLE: seam_<i>, _s, _tangent, _approach, _nA, _nB (world, mm), and
                           seam_<i>_visible: (views, points)
        views/<k>/         TIER-2 STYLE: rgb.png, depth.png (uint16, 0.05 mm per count, 0 = none),
                           depth_valid.png, mask_object.png (object_id + 1), mask_seam.png (seam id + 1),
                           mask_tack.png (tack index + 1), view.json (K, T_world_cam, kind, ...)
        home_rgb.png       the workspace from where the arm stood before the views
        source/            the capture's own records and the cell's seam and tack files

Units are millimetres and the world frame is the robot's base_link (+Z up), cameras in the
OpenCV optical convention: the generator's conventions (weld_generator/docs/SCHEMA.md §1).

WHERE THE LABELS COME FROM. The poses are the cell's multi-view registration. The object masks
and the visibility are ray casts against the models at those poses. The seams and tacks are
what the cell's `welding_points` gave for those poses (`real.json: seams.source`); for parts
without a registry entry that is the cell's fallback estimate, not the generator's closed-form
seam. Everything needed to label a configuration again later (views, poses, models) is kept,
so the labels can be rebuilt without capturing again.
"""
from __future__ import annotations

import argparse
import csv
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[2]
WELDGEN = WS / "weld_generator"
sys.path[:0] = [str(PKG), str(PKG / "scripts")]
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control.icp import load_ply_mesh, sample_mesh_surface  # noqa: E402
from professor_package import find_model, fit_intrinsics, sha1  # noqa: E402

RESULTS = PKG / "scripts" / "foundationpose_results"
CONFIGS = PKG / "config" / "phase9_configurations.json"
DEFAULT_OUT = WELDGEN / "out" / "real_set"
DEPTH_UNIT_MM = 0.05                      # tier 2's depth.png unit
SEAM_WIDTH_MM, TACK_WIDTH_MM = 2.0, 3.0   # maskrule-0.1
OCCLUSION_TOL_MM = 1.5                    # a seam point this far behind the model surface is still seen
FORMAT = "real-capture-0.1"


# ---------------------------------------------------------------- the configuration list
def load_configs(path=CONFIGS) -> list[dict]:
    cs = json.loads(Path(path).read_text())["configurations"]
    ids = [c["id"] for c in cs]
    if len(set(ids)) != len(ids):
        raise SystemExit(f"{path}: configuration ids are not unique")
    return cs


def folder_of(out: Path, c: dict) -> Path:
    return out / c["joint"] / c["stratum"] / c["id"]


def recorded(out: Path, c: dict) -> bool:
    return (folder_of(out, c) / "real.json").is_file()


def describe(c: dict) -> str:
    lines = [f"{c['id']}", f"  joint {c['joint']}, stratum {c['stratum']}"]
    for p in c["parts"]:
        lines.append(f"  {p['role']:7s} {Path(p['model']).stem}" + (f": {p['placement']}" if p.get("placement") else "")
                     + (" [held at its saved pose in the refinement]" if p.get("hold") else ""))
    unit = lambda k: (k[:-3], " mm") if k.endswith("_mm") else (k[:-4], " deg") if k.endswith("_deg") else (k, "")
    # no gap is set by hand (2026-12-16): a gap of 0 is "touching as placed", only placements are named
    fit = [f"{unit(k)[0]} {v:g}{unit(k)[1]}" for k, v in c["fitup"].items() if k != "how" and not (k == "gap_mm" and v == 0)]
    lines.append("  placement: " + ", ".join(fit + [c["fitup"].get("how") or "touching as placed"]))
    for k in ("note", "stratum_note"):
        if c.get(k):
            lines.append(f"  note: {c[k]}")
    return "\n".join(lines)


# ---------------------------------------------------------------- geometry
def to_mm(T) -> np.ndarray:
    """A pose in metres as the same pose in millimetres."""
    T = np.asarray(T, float).copy()
    T[:3, 3] *= 1000.0
    return T


def triangles(faces) -> np.ndarray:
    out = []
    for f in faces:
        out += [(f[0], f[i], f[i + 1]) for i in range(1, len(f) - 1)]
    return np.asarray(out, np.int64)


def ray_scene(meshes_world):
    """Open3D ray-casting scene of the parts' meshes (vertices in world mm, triangle indices)."""
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    for v, t in meshes_world:
        scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(t.astype(np.uint32)))
    return scene


def cast_view(scene, K: dict, T_world_cam_mm: np.ndarray):
    """(object index or -1, depth along the optical axis in mm or inf) per pixel. Pixel (u, v)
    looks along ((u - cx) / fx, (v - cy) / fy, 1): the cloud node's own projection, so the
    ray parameter IS the depth."""
    import open3d as o3d
    W, H = K["width"], K["height"]
    u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    d_cam = np.stack([(u - K["cx"]) / K["fx"], (v - K["cy"]) / K["fy"], np.ones_like(u)], axis=-1)
    R, c = T_world_cam_mm[:3, :3], T_world_cam_mm[:3, 3]
    rays = np.concatenate([np.broadcast_to(c, d_cam.shape), d_cam @ R.T], axis=-1).astype(np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(rays))
    gid = hit["geometry_ids"].numpy().astype(np.int64)
    z = hit["t_hit"].numpy().astype(np.float64)
    gid[~np.isfinite(z)] = -1
    return gid, z


def project(pts_world_mm: np.ndarray, K: dict, T_world_cam_mm: np.ndarray):
    """(pixel coordinates (N, 2), depth mm (N,)) of world points in a view."""
    pc = (pts_world_mm - T_world_cam_mm[:3, 3]) @ T_world_cam_mm[:3, :3]
    z = pc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = np.stack([K["fx"] * pc[:, 0] / z + K["cx"], K["fy"] * pc[:, 1] / z + K["cy"]], axis=1)
    return uv, z


def stamp(mask: np.ndarray, uv: np.ndarray, z: np.ndarray, fx: float, width_mm: float, value: int) -> None:
    """Draw points at a physical width, as the generator's maskrule-0.1 does (its own function
    when weld_generator is there; pixel centres are whole numbers in the cell's images)."""
    if len(uv) == 0:
        return
    try:
        sys.path.insert(0, str(WELDGEN))
        from weldgen.render.masks import stamp as weldgen_stamp
        weldgen_stamp(mask, uv + 0.5, z, fx, width_mm, value)       # it takes pixel CORNER coordinates
    except ImportError:
        from scipy import ndimage
        H, W = mask.shape
        r_px = np.clip(np.round(0.5 * width_mm * fx / np.maximum(z, 1e-6)).astype(int), 1, 25)
        j, i = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
        ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
        for r in np.unique(r_px[ok]):
            sel = ok & (r_px == r)
            base = np.zeros((H, W), bool)
            base[i[sel], j[sel]] = True
            yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
            mask[ndimage.binary_dilation(base, (xx ** 2 + yy ** 2) <= r ** 2) & (mask == 0)] = value


def seen(uv: np.ndarray, z: np.ndarray, z_model: np.ndarray) -> np.ndarray:
    """Which projected points a view sees: in the image, in front of the camera, and not
    behind a part (the model's ray-cast depth at that pixel)."""
    H, W = z_model.shape
    j, i = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
    ok = np.isfinite(uv).all(1) & (z > 0) & (i >= 0) & (i < H) & (j >= 0) & (j < W)
    out = np.zeros(len(uv), bool)
    out[ok] = z[ok] <= z_model[i[ok], j[ok]] + OCCLUSION_TOL_MM
    return out


# ---------------------------------------------------------------- the cell's seams and tacks
def cell_seams(results: Path, objects: list[dict], since: float = 0.0):
    """(seams, tacks, source text) from the cell's welding_seams.json / welding_tacks.json, when
    they were computed for THESE parts at THESE refined poses; else (None, None, why not)."""
    fs, ft = results / "welding_seams.json", results / "welding_tacks.json"
    if not fs.is_file():
        fb = results / "welding_points.npy"
        if fb.is_file() and fb.stat().st_mtime >= since:        # written after this capture, not an older one
            return None, None, (f"NO SEAM LABEL: the parts have no registry entry (no shape), so the cell's welding_points "
                                f"fell back to its point estimate ({len(np.load(fb))} unordered points, kept in "
                                f"source/welding_points_fallback.npy; scattered by millimetres, not drawn into the masks)")
        return None, None, "no welding_seams.json: welding_points was not called"
    doc = json.loads(fs.read_text())
    # two exact plates (plate_joints): the seams were computed at the poses IN CONTACT ("objects"),
    # starting from the refined ones ("objects_registered") - those are the ones to compare
    theirs = doc.get("objects_registered") or doc.get("objects") or []
    if [o["model"] for o in theirs] != [o["model"] for o in objects]:
        return None, None, "welding_seams.json is of other parts"
    for a, b in zip(theirs, objects):
        if not np.allclose(np.asarray(a["pose_static"], float), np.asarray(b["pose_m"], float), atol=1e-6):
            return None, None, "welding_seams.json was computed at other poses than this capture's refined ones"
    tacks = json.loads(ft.read_text()) if ft.is_file() else None
    how = doc.get("method", "?")
    reg = ("from the placed meshes, the parts having no registry entry: mesh_seams.py" if how == "mesh" else
           "two plates that are exactly their CAD, brought into contact: plate_joints.py" if how == "plates" else
           "with a registry entry for the parts" if doc.get("registry") else "without the part registry")
    return doc, tacks, f"the cell's welding_points, method '{how}' ({reg})"


def adopt_contact(objects: list[dict], doc: dict) -> None:
    """Give the parts the poses the seams were computed at (`plate_joints`: the plates in contact), so
    the models, the masks and the seams agree; the refined pose stays beside it."""
    for o, c in zip(objects, doc["objects"]):
        refined, T = to_mm(np.asarray(o["pose_m"], float)), to_mm(np.asarray(c["pose_static"], float))
        o["T_world_part_refined"] = refined.tolist()
        o["T_world_part"] = T.tolist()
        o["pose_m"] = np.asarray(c["pose_static"], float).tolist()
        o["pose_is"] += ", then brought into contact with the other plate (T_world_part_refined is before)"


def twin_of(objects: list[dict], stratum: str, models_dir: Path, cell_seams_: list[dict], pose_tol_mm: float,
            joint: dict | None = None):
    """The parts as FITTED PRIMITIVES (models/phase9_primitives.json, scripts/fit_scan_primitives.py):
    (per-object primitive records, the range flags of this pair, the twin block, the twin's seams).

    The twin is the same configuration made of the generator's primitives at the same poses; its
    seams are the generator's closed form (the cell's mode A). How far they lie from the seams of
    the scans says what the ideal shapes cost. Nothing here changes the labels of the folder."""
    f = models_dir / "phase9_primitives.json"
    if not f.is_file():
        return [None] * len(objects), [], {"available": False, "why": f"no {f.name}: run scripts/fit_scan_primitives.py"}, None
    from admittance_control import scan_primitives as sp
    from admittance_control import seam_from_registration as sfr
    lib = json.loads(f.read_text()).get("parts", {})
    entries, records = [], []
    for o in objects:
        e = lib.get(Path(o["model"]).stem)
        if e is None or e.get("primitive") is None:
            why = "not in the file" if e is None else e.get("reason", "no primitive")
            e = None
        elif e.get("mesh_sha1") != o["mesh_sha1"]:
            why, e = "fitted to another version of this model: run scripts/fit_scan_primitives.py again", None
        entries.append(e)
        records.append({"primitive": None, "why": why} if e is None else
                       {"primitive": e["primitive"], "params": e.get("params"), "dims_mm": e.get("dims_mm"),
                        "T_part_primitive": e["T_cad_prim"], "fit": e.get("fit"), "measured": sp.measured(e)})
    if joint is not None:                          # exact plates: the seams ARE the closed form already
        return (records, sp.plate_flags(stratum, entries, joint),
                {"available": False, "why": "not needed: the parts are exactly their primitives, the seams are the closed form"}, None)
    by_role = {o.get("role"): e for o, e in zip(objects, entries)}
    flags = sp.flags(stratum, by_role.get("member"), by_role.get("base"))
    if any(e is None for e in entries):
        return records, flags, {"available": False, "why": "not every part has a fitted primitive"}, None
    try:
        reg = {"parts": {Path(o["model"]).stem: e for o, e in zip(objects, entries)}}
        parts = sfr.posed_parts([(o["model"], np.asarray(o["pose_m"], float)) for o in objects], reg, pose_units="m")
        access = sfr.runtime_access(parts, pose_tol_mm=pose_tol_mm)
        seams = sfr.compute_seams(parts, access)
    except Exception as exc:  # noqa: BLE001 - the twin is extra: never lose a recording to it
        return records, flags, {"available": False, "why": f"the twin's seams failed: {exc}"}, None

    def dist(P, poly, closed):
        A = np.vstack([poly, poly[:1]]) if closed else poly
        a, b = A[:-1], A[1:]
        best = np.full(len(P), np.inf)
        for i in range(len(a)):
            ab = b[i] - a[i]
            t = np.clip(((P - a[i]) @ ab) / max(ab @ ab, 1e-12), 0, 1)
            best = np.minimum(best, np.linalg.norm(P - (a[i] + t[:, None] * ab), axis=1))
        return best

    rows = []
    for s in seams:
        row = {k: s.get(k) for k in ("id", "seam_class", "role", "closed", "weldable", "reject_reason", "length_mm", "fitup_mm")}
        P = np.asarray(s.get("polyline_mm") or [], float).reshape(-1, 3)
        near = [(float(np.median(d)), c, d) for c in cell_seams_ if c.get("polyline_mm") and len(P)
                for d in [dist(P, np.asarray(c["polyline_mm"], float), bool(c.get("closed")))]]
        if near:
            med, c, d = min(near, key=lambda x: x[0])
            row["scan_seam"] = {"id": c["id"], "same_verdict": bool(c["weldable"]) == bool(s["weldable"]),
                                "median_mm": med, "p95_mm": float(np.percentile(d, 95)), "worst_mm": float(d.max())}
        rows.append(row)
    return records, flags, {"available": True, "file": "twin_seams.json", "seams": rows,
                            "what": "the same parts as the generator's primitives at the same poses; seams by the closed form"}, seams


def seam_arrays(seam: dict) -> dict:
    """Tier-1 style arrays of one seam from the cell's record (already world, mm)."""
    p = np.asarray(seam["polyline_mm"], float)
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(step)])
    tan = np.gradient(p, s, axis=0) if len(p) > 2 and np.all(step > 0) else np.tile(p[-1] - p[0], (len(p), 1))
    tan /= np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-12)
    per = lambda key, one: (np.asarray(seam[key], float) if seam.get(key) else np.tile(np.asarray(seam[one], float), (len(p), 1)))
    return {"": p, "_s": s, "_tangent": tan, "_approach": per("approach_per_point", "approach"),
            "_nA": per("n_a_per_point", "n_a"), "_nB": per("n_b_per_point", "n_b")}


# ---------------------------------------------------------------- add
def add(c: dict, capture: Path, out: Path, results: Path, models_dir: Path, measured: dict, note: str, force: bool,
        dump_params: bool = True) -> Path:
    cap = mc.load_capture(capture)
    rr = capture / "refine_result.json"
    if not rr.is_file():
        raise SystemExit(f"{capture} has no refine_result.json: the node must be restarted (it writes it since 2026-12-10)")
    res = json.loads(rr.read_text())
    want = sorted(p["model"] for p in c["parts"])
    have = sorted(o["model"] for o in cap.assembly["objects"])
    if want != have:
        raise SystemExit(f"configuration {c['id']} is {want}, but the capture holds {have}")
    run = folder_of(out, c)
    if (run / "real.json").is_file() and not force:
        raise SystemExit(f"{c['id']} is already recorded in {run} (--force replaces it)")
    if run.exists():
        shutil.rmtree(run)
    for d in ("cad", "views", "source"):
        (run / d).mkdir(parents=True)

    # ---- the parts: models, poses, the noiseless cloud at the refined poses
    role = {p["model"]: p for p in c["parts"]}
    rng = np.random.default_rng(0)
    objects, meshes, loaded, cloud = [], [], [], {"xyz": [], "normals": [], "object_id": []}
    for i, (oc, r) in enumerate(zip(cap.assembly["objects"], res["parts"])):
        src = find_model(oc["model"], models_dir)
        shutil.copy2(src, run / "cad" / src.name)
        v, f = load_ply_mesh(src)
        v, tri = np.asarray(v, float), triangles(f)
        start = np.asarray(oc["pose_static"], float)
        refined = np.asarray(r["pose_refined"], float) if r["accepted"] else None
        T = to_mm(refined if refined is not None else start)
        loaded.append((v, f, tri))
        stats = dict(oc.get("pose_stats") or {})
        icp = dict(stats.get("icp_refine") or {})
        tracker = icp.pop("pose_static_tracker", None)
        objects.append({
            "id": "AB"[i] if i < 2 else str(i), "object_id": i, "model": oc["model"], "mesh": f"cad/{src.name}",
            "mesh_sha1": sha1(src), "mesh_units": "mm", "role": role[oc["model"]].get("role"),
            "placement": role[oc["model"]].get("placement"),
            "T_world_part": T.tolist(),
            "pose_is": ("held at its single-view pose on purpose (not refined)" if r.get("held") else
                        "refined" if refined is not None else "NOT refined (the single-view pose)"),
            "T_world_part_single_view": to_mm(start).tolist(),
            "T_world_part_foundationpose": None if tracker is None else to_mm(tracker).tolist(),
            "refined_before_this_capture": bool((oc.get("refine") or {}).get("accepted")),
            "pose_m": (refined if refined is not None else start).tolist(),
            # "turned": the twin check found the single-view pose to be the part's twin (a pipe end for
            # end) and turned it before refining; T_world_part_single_view is the pose as registered
            "refinement": {k: r.get(k) for k in ("accepted", "held", "reason", "turned", "settled", "correction_mm", "correction_deg",
                                                 "fitness", "rmse_mm", "view_spread_mm", "not_measured")},
            "single_view_registration": {**stats, "icp_refine": icp}})
    # ---- the cell's seams and tacks; two exact plates: the poses in contact go with them
    seams_doc, tacks_doc, seam_source = cell_seams(results, objects, (capture / "capture.json").stat().st_mtime)
    joint = (seams_doc or {}).get("joint")
    if joint is not None:
        adopt_contact(objects, seams_doc)
    for i, (o, (v, f, tri)) in enumerate(zip(objects, loaded)):
        T = np.asarray(o["T_world_part"], float)
        meshes.append((v @ T[:3, :3].T + T[:3, 3], tri))
        p, n = sample_mesh_surface(v, f, 40000, rng, return_normals=True)
        cloud["xyz"].append(p @ T[:3, :3].T + T[:3, 3])
        cloud["normals"].append(n @ T[:3, :3].T)
        cloud["object_id"].append(np.full(len(p), i, np.uint8))
    np.savez_compressed(run / "cloud.npz", xyz=np.vstack(cloud["xyz"]).astype(np.float32),
                        normals=np.vstack(cloud["normals"]).astype(np.float32), object_id=np.concatenate(cloud["object_id"]))
    scene = ray_scene(meshes)
    allv = np.vstack([m[0] for m in meshes])
    lo, hi = allv.min(0) - 100.0, allv.max(0) + 100.0

    seams = [s for s in (seams_doc or {}).get("seams", [])]
    tacks = (tacks_doc or {}).get("tacks", []) if seams_doc else []
    arrays = {s["id"]: seam_arrays(s) for s in seams if s.get("polyline_mm")}

    # ---- the parts as fitted primitives: the range flags and the twin's seams
    prim_records, ext_flags, twin, twin_seams = twin_of(
        objects, c["stratum"], models_dir, seams, float(((seams_doc or {}).get("access") or {}).get("pose_tol_mm", 10.0)), joint)
    for o, rec in zip(objects, prim_records):
        o["primitive"] = rec
    if twin_seams is not None:
        (run / "twin_seams.json").write_text(json.dumps({"units": "mm", "frame": "world", "seams": twin_seams}, indent=1))

    # ---- the views
    K = fit_intrinsics(np.asarray(cap.views[0].xyz, float))
    d_used = res.get("camera_offset_applied_mm")
    used = set(res.get("views_used") if res.get("views_used") is not None else range(len(cap.views)))
    views, scan = [], {"xyz": [], "rgb": [], "view": []}
    visible = {sid: [] for sid in arrays}
    import cv2
    for raw in cap.views:
        k = int(raw.meta["k"])
        vd = run / "views" / str(k)
        vd.mkdir()
        xyz = np.asarray(raw.xyz, float)
        T_rec = np.asarray(raw.T_base_cam, float)
        T = T_rec.copy()                                         # the pose the refinement used
        if d_used is not None:
            T[:3, 3] -= T[:3, :3] @ (np.asarray(d_used, float) / 1000.0)
        Tmm = to_mm(T)
        ok = np.isfinite(xyz).all(2) & (xyz[:, :, 2] > 0)
        depth = np.zeros(xyz.shape[:2], np.uint16)
        depth[ok] = np.clip(np.round(xyz[:, :, 2][ok] * 1000.0 / DEPTH_UNIT_MM), 1, 65535).astype(np.uint16)
        mc.write_png(vd / "depth.png", depth)
        cv2.imwrite(str(vd / "depth_valid.png"), (ok * 255).astype(np.uint8))
        rgb = None
        if (capture / f"view_{k}_rgb.png").is_file():
            shutil.copy2(capture / f"view_{k}_rgb.png", vd / "rgb.png")
            rgb = cv2.imread(str(vd / "rgb.png"), cv2.IMREAD_COLOR)[:, :, ::-1]
        gid, z_model = cast_view(scene, K, Tmm)
        cv2.imwrite(str(vd / "mask_object.png"), (gid + 1).astype(np.uint8))
        mseam, mtack = np.zeros(depth.shape, np.uint8), np.zeros(depth.shape, np.uint8)
        n_seam = n_tack = 0
        for s in seams:
            a = arrays.get(s["id"])
            if a is None:
                continue
            uv, z = project(a[""], K, Tmm)
            vis = seen(uv, z, z_model)
            visible[s["id"]].append(vis)
            if not s.get("weldable") or not vis.any():
                continue
            stamp(mseam, uv[vis], z[vis], K["fx"], SEAM_WIDTH_MM, int(s["id"]) + 1)
            n_seam += 1
            L = float(a["_s"][-1])
            for ti, t in enumerate(tacks):
                if t["seam_id"] != s["id"]:
                    continue
                ds = np.abs(a["_s"] - float(t["arclength_mm"]))
                if s.get("closed"):
                    ds = np.minimum(ds, L - ds)
                sel = vis & (ds <= float(t["tack_length_mm"]) / 2.0)
                if sel.any():
                    stamp(mtack, uv[sel], z[sel], K["fx"], TACK_WIDTH_MM, ti + 1)
                    n_tack += 1
        cv2.imwrite(str(vd / "mask_seam.png"), mseam)
        cv2.imwrite(str(vd / "mask_tack.png"), mtack)
        base = (xyz.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]) * 1000.0
        half = np.zeros(xyz.shape[:2], bool)
        half[::2, ::2] = True
        sel = ok.reshape(-1) & half.reshape(-1) & np.all((base >= lo) & (base <= hi), axis=1)
        scan["xyz"].append(base[sel].astype(np.float32))
        scan["rgb"].append(rgb.reshape(-1, 3)[sel] if rgb is not None else np.zeros((int(sel.sum()), 3), np.uint8))
        scan["view"].append(np.full(int(sel.sum()), k, np.uint8))
        on_part = (gid >= 0) & ok
        vj = {"view": k, "view_kind": raw.meta.get("kind", "planned"), "used_for_refinement": k in used,
              "K": [[K["fx"], 0.0, K["cx"]], [0.0, K["fy"], K["cy"]], [0.0, 0.0, 1.0]],
              "T_world_cam": Tmm.tolist(), "T_world_cam_recorded": to_mm(T_rec).tolist(),
              "width": K["width"], "height": K["height"], "pixel_centres": "whole numbers (u = column index)",
              "depth_unit_mm": DEPTH_UNIT_MM,
              **{key: raw.meta.get(key) for key in ("azimuth_deg", "elevation_deg", "roll_deg", "q")},
              "distance_mm": None if raw.meta.get("distance_m") is None else raw.meta["distance_m"] * 1000.0,
              "files": ["rgb.png"] * (rgb is not None) + ["depth.png", "depth_valid.png", "mask_object.png", "mask_seam.png", "mask_tack.png"],
              "valid_depth_pixels": int(ok.sum()), "part_pixels": int((gid >= 0).sum()),
              "part_pixels_with_depth": int(on_part.sum()), "seams_drawn": n_seam, "tacks_drawn": n_tack,
              # the measured depth against the models at their poses, on the parts' pixels: the QA number
              "depth_minus_model_mm": None if not on_part.any() else
              {"median": float(np.median(xyz[:, :, 2][on_part] * 1000.0 - z_model[on_part])),
               "median_abs": float(np.median(np.abs(xyz[:, :, 2][on_part] * 1000.0 - z_model[on_part])))}}
        (vd / "view.json").write_text(json.dumps(vj, indent=1))
        views.append(vj)
    np.savez_compressed(run / "scan.npz", xyz=np.vstack(scan["xyz"]), rgb=np.vstack(scan["rgb"]), view=np.concatenate(scan["view"]))
    if arrays:
        npz = {}
        for sid, a in arrays.items():
            for suffix, arr in a.items():
                npz[f"seam_{sid}{suffix}"] = arr.astype(np.float32)
            npz[f"seam_{sid}_visible"] = np.asarray(visible[sid], bool)
        np.savez_compressed(run / "seams.npz", **npz)

    # ---- the records beside it
    home = dict(cap.meta.get("home") or {})
    if (capture / "home_rgb.png").is_file():
        shutil.copy2(capture / "home_rgb.png", run / "home_rgb.png")
        home["rgb"] = "home_rgb.png"
    if home.get("T_base_cam") is not None:
        home["T_world_cam"] = to_mm(home.pop("T_base_cam")).tolist()
    shutil.copy2(capture / "capture.json", run / "source" / "capture.json")
    shutil.copy2(capture / "assembly.json", run / "source" / "assembly_at_capture.json")
    shutil.copy2(rr, run / "source" / "refine_result.json")
    if not seams_doc and "fell back" in seam_source:
        shutil.copy2(results / "welding_points.npy", run / "source" / "welding_points_fallback.npy")
    if seams_doc:
        shutil.copy2(results / "welding_seams.json", run / "source" / "welding_seams.json")
        if tacks_doc:
            shutil.copy2(results / "welding_tacks.json", run / "source" / "welding_tacks.json")
    try:
        if not dump_params:                      # an offline rebuild: the live node's parameters are not this record's
            raise RuntimeError("no dump")
        r = subprocess.run(["ros2", "param", "dump", "/icp_pose_refiner"], capture_output=True, text=True, timeout=15)
        if r.returncode == 0 and r.stdout.strip():
            (run / "source" / "params_icp_pose_refiner.yaml").write_text(r.stdout)
    except Exception:
        pass
    try:
        commit = subprocess.run(["git", "-C", str(PKG), "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception:
        commit = ""
    qa = [v["depth_minus_model_mm"]["median_abs"] for v in views if v["depth_minus_model_mm"]]
    doc = {
        "format": FORMAT, "tier": 3, "id": c["id"], "joint": c["joint"], "stratum": c["stratum"],
        "written": time.strftime("%Y-%m-%d %H:%M:%S"), "note": note,
        "units": {"length": "mm", "angle": "deg"}, "world_frame": "the robot's base_link, +Z up",
        "camera_convention": "OpenCV optical: +X right, +Y down, +Z forward",
        "configuration": {k: c[k] for k in ("parts", "fitup") if k in c} | {k: c[k] for k in ("note", "stratum_note") if c.get(k)},
        "fitup_measured": measured or None,
        # what of the parts lies outside the ranges the generator draws for this stratum (from the fitted
        # primitives; the "note" of the configuration is the planned value, this is the measured one)
        "extension_flags": ext_flags,
        "twin": twin,
        # two exact plates: the joint the cell recognised from the poses, and how far the plates were
        # from touching at their refined poses (the fit-up of the seams is that opening, along the seam)
        "joint_recognised": joint,
        "capture": {"stamp": capture.name, "time": cap.meta.get("time"), "views": len(views),
                    "views_used_for_refinement": sorted(used), "extrinsic_sha1": cap.meta.get("extrinsic_sha1"),
                    "camera_offset_estimated_mm": res.get("camera_offset_d_mm"),
                    "camera_offset_taken_out_mm": d_used, "git_commit": commit},
        "camera": {**K, "sensor": "Intel RealSense D435, depth aligned to colour, per-pixel median of 16 frames"},
        "objects": [{k: v for k, v in o.items() if k != "pose_m"} for o in objects],
        "seams": {"source": seam_source, "file": "seams.npz" if arrays else None,
                  "list": [{k: s.get(k) for k in ("id", "seam_class", "role", "closed", "weldable", "reject_reason", "length_mm",
                                                  "dihedral_deg", "dihedral_deg_range", "separation_mm", "fitup_mm",
                                                  "matches_joint_type")}
                           | {"array": f"seam_{s['id']}" if s["id"] in arrays else None} for s in seams]},
        "tacks": {"rule_version": (tacks_doc or {}).get("rule_version"),
                  "list": [{k: t.get(k) for k in ("id", "seam_id", "order", "arclength_mm", "tack_length_mm", "point_mm", "approach")}
                           for t in tacks]},
        "masks": {"object": "ray cast of the models at T_world_part: object_id + 1, 0 = none",
                  "seam": f"maskrule-0.1: the seam polyline at {SEAM_WIDTH_MM} mm physical width where the ray cast sees it: seam id + 1",
                  "tack": f"maskrule-0.1: the tack's arclength interval at {TACK_WIDTH_MM} mm width: tack index + 1"},
        "home": home or None, "views": views,
        "qa": {"depth_minus_model_median_abs_mm": None if not qa else {"median_over_views": float(np.median(qa)), "worst_view": float(np.max(qa))},
               "all_parts_refined": all(o["refinement"]["accepted"] for o in objects),
               "held_parts": [o["model"] for o in objects if o["refinement"].get("held")],
               # the flat exact plates laid by their outline: the share of the visible top at the right height, or why not
               "plates_by_outline": {k: v for k, v in (res.get("plate_outline") or {}).items() if k in ("agree", "why", "raised", "on_top")} or None},
    }
    (run / "real.json").write_text(json.dumps(doc, indent=1))
    write_index(out)
    size = sum(p.stat().st_size for p in run.rglob("*") if p.is_file()) / 1e6
    print(f"{run}\n  {len(views)} views ({sum(v['view_kind'] == 'planned' for v in views)} planned, "
          f"{sum(v['view_kind'] == 'random' for v in views)} random), {size:.0f} MB")
    for o in objects:
        r = o["refinement"]
        print(f"  {o['model']}: " + ("held at its saved pose (on purpose)" if r.get("held") else
                                    f"refined, moved {r['correction_mm']:.1f} mm, fitness {r['fitness']:.2f}, rmse {r['rmse_mm']:.2f} mm"
                                    if r["accepted"] else f"NOT REFINED ({r['reason']})"))
    print(f"  seams: {len([s for s in seams if s.get('weldable')])} weldable of {len(seams)}, tacks: {len(tacks)}  [{seam_source}]")
    for s in seams:                                          # the whole seam says so: a pose is wrong (9 of 13, 2026-12-29)
        for part, (lo, hi) in (s.get("fitup_mm") or {}).items():
            if s.get("role") == "weld" and (hi < -2.0 or lo > 2.0):
                print(f"    WARNING: along ALL of seam {s['id']} part {part} is {'INSIDE the other by' if hi < 0 else 'off the other by'} "
                      f"{min(abs(lo), abs(hi)):.1f} to {max(abs(lo), abs(hi)):.1f} mm: its pose is wrong, look before recording more")
    for s in seams:                                          # why an outside seam got no tacks (a bore never does)
        if s.get("reject_reason") == "bisector_blocked" and s.get("dihedral_deg_range"):
            print(f"    seam {s['id']} ({s['length_mm']:.0f} mm) was FOUND but is not weldable: along {100 * (1 - (s.get('clear_fraction') or 0)):.0f} % "
                  f"of it the torch does not fit - the part leans to {s['dihedral_deg_range'][0]:.1f} deg over the other, the torch "
                  f"cone needs about 60. No tacks, no seam mask: a rejected seam, as in the synthetic tiers")
    laid = res.get("plate_outline") or {}
    if laid.get("why") and laid.get("flat"):                 # said in refine_pose's report too, but that scrolls away
        print(f"  WARNING: {', '.join(laid['flat'])} was NOT placed by its outline ({laid['why']}).\n"
              f"           It may lie beside the real plate: look at the masks, or register it and record again (--force)")
    if joint is not None:
        print(f"  joint recognised: {joint['type']}{'' if 'on_top' not in joint else ' (standing on the flat plate)' if joint['on_top'] else ' (standing beside the flat plate)'}, the plates brought into contact over {joint['closed_mm']:.1f} mm / {joint['closed_deg']:.1f} deg")
        if joint["type"] != c["joint"]:
            print(f"  WARNING: this configuration is a {c['joint']} joint. The parts were placed or registered as something else:\n"
                  f"           look at the masks, and record it again (--force)")
    if twin.get("available"):
        for t in twin["seams"]:
            m = t.get("scan_seam")
            print(f"  twin (primitives): {t.get('role') or t.get('seam_class')} {'weldable' if t['weldable'] else t['reject_reason']}, {t['length_mm']:.1f} mm"
                  + (f"; {m['median_mm']:.2f} mm (median), {m['worst_mm']:.2f} mm (worst) from the scan's seam {m['id']}"
                     f"{'' if m['same_verdict'] else ', OTHER VERDICT'}" if m else "; no scan seam to compare with"))
    else:
        print(f"  twin: none ({twin.get('why')})")
    for fl in ext_flags:
        print(f"  outside the generator's range: {fl}")
    if qa:
        print(f"  QA: measured depth against the models on the parts' pixels, median |difference| "
              f"{np.median(qa):.2f} mm (worst view {np.max(qa):.2f} mm)")
    if not all(v.get("files") and "rgb.png" in v["files"] for v in views):
        print("  NOTE: some views have no colour image")
    return run


def write_index(out: Path) -> None:
    rows = []
    for rj in sorted(out.glob("*/*/*/real.json")):
        d = json.loads(rj.read_text())
        q = (d["qa"].get("depth_minus_model_median_abs_mm") or {})
        rows.append({"joint": d["joint"], "stratum": d["stratum"], "id": d["id"], "written": d["written"],
                     "parts": " + ".join(Path(o["model"]).stem for o in d["objects"]),
                     "fitup_set": json.dumps(d["configuration"].get("fitup")), "fitup_measured": json.dumps(d.get("fitup_measured")),
                     "views": d["capture"]["views"], "all_refined": "yes" if d["qa"]["all_parts_refined"] else "no",
                     "weldable_seams": sum(bool(s.get("weldable")) for s in d["seams"]["list"]), "tacks": len(d["tacks"]["list"]),
                     "qa_median_abs_mm": "" if not q else f"{q['median_over_views']:.2f}", "seam_source": d["seams"]["source"]})
    if rows:
        with open(out / "index.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def parse_measured(text: str) -> dict:
    """'gap_mm=0.2,0.3 angle_deg=90' -> {'gap_mm': [0.2, 0.3], 'angle_deg': [90.0]}"""
    out = {}
    for item in (text or "").replace(";", " ").split():
        if "=" not in item:
            raise SystemExit(f"--measured: '{item}' is not key=value[,value]")
        k, v = item.split("=", 1)
        out[k] = [float(x) for x in v.split(",") if x != ""]
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--configs", default=str(CONFIGS))
    ap.add_argument("--out", default=str(DEFAULT_OUT), help="the test set's folder")
    ap.add_argument("--group", default="", help="list / next: only this group of the list (profiles, plates)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    sub.add_parser("next").add_argument("--skip", default="", help="ids to pass over, comma separated")
    sub.add_parser("show").add_argument("id")
    sub.add_parser("hold", help="the models this configuration holds at their saved pose, comma separated").add_argument("id")
    sub.add_parser("models", help="the model files the configurations use, one per line")
    ch = sub.add_parser("check", help="does the saved assembly hold this configuration's parts?")
    ch.add_argument("id")
    ch.add_argument("--results", default=str(RESULTS))
    a = sub.add_parser("add")
    a.add_argument("id")
    a.add_argument("--capture", default=None, help="a capture folder (default: the newest)")
    a.add_argument("--results", default=str(RESULTS))
    a.add_argument("--models-dir", default=str(PKG / "models"))
    a.add_argument("--measured", default="", help='what was measured, e.g. "gap_mm=0.2,0.3"')
    a.add_argument("--note", default="")
    a.add_argument("--force", action="store_true")
    args = ap.parse_args()
    cs, out = load_configs(args.configs), Path(args.out)
    by = {c["id"]: c for c in cs}
    if args.group:                                   # list and next look at one group; add / show / check take any id
        cs = [c for c in cs if c.get("group") == args.group]
        if not cs:
            raise SystemExit(f"no configuration of group '{args.group}' in {args.configs}")
    if args.cmd == "list":
        stratum = None
        for c in cs:
            if c["stratum"] != stratum:
                stratum = c["stratum"]
                done = sum(recorded(out, x) for x in cs if x["stratum"] == stratum)
                print(f"{c['joint']} / {stratum}: {done} of {sum(x['stratum'] == stratum for x in cs)} recorded")
            print(f"  [{'x' if recorded(out, c) else ' '}] {c['id']}")
        print(f"{sum(recorded(out, c) for c in cs)} of {len(cs)} recorded in {out}")
        return 0
    if args.cmd == "models":
        print("\n".join(sorted({p["model"] for c in cs for p in c["parts"]})))
        return 0
    if args.cmd == "next":
        skip = set(filter(None, args.skip.split(",")))
        todo = [c["id"] for c in cs if not recorded(out, c) and c["id"] not in skip]
        print(todo[0] if todo else "")
        return 0
    if args.id not in by:
        raise SystemExit(f"no configuration '{args.id}' in {args.configs} (python3 {Path(__file__).name} list)")
    if args.cmd == "show":
        print(describe(by[args.id]))
        return 0
    if args.cmd == "hold":
        print(",".join(p["model"] for p in by[args.id]["parts"] if p.get("hold")))
        return 0
    if args.cmd == "check":
        f = Path(args.results) / "assembly.json"
        have = sorted(o["model"] for o in json.loads(f.read_text()).get("objects", [])) if f.is_file() else []
        want = sorted(p["model"] for p in by[args.id]["parts"])
        if have != want:
            print(f"saved parts: {[Path(m).stem for m in have] or 'none'}; this configuration needs {[Path(m).stem for m in want]}")
            return 1
        return 0
    capture = Path(args.capture) if args.capture else mc.latest_capture(args.results)
    if capture is None or not (capture / "capture.json").is_file():
        raise SystemExit(f"no capture under {args.results}/multiview")
    add(by[args.id], capture, out, Path(args.results), Path(args.models_dir), parse_measured(args.measured), args.note, args.force)
    return 0


if __name__ == "__main__":
    sys.exit(main())
