"""Multi-view captures on disk, their preprocessing, and synthetic captures (steps 4/5 of
notes/multiview_refine_plan.md, designs D3/D4). Pure numpy; no ROS.

A CAPTURE is one refine_pose run's raw data, written by the ICP node (step 5) and
replayed offline by scripts/multiview_refine_offline.py (step 4):

    <results>/multiview/<YYYYmmdd-HHMMSS>/
        capture.json     time, extrinsic file + sha1, kinematics, table-plane file, and per
                         view: azimuth / elevation / roll, joints q, T_base_cam
        view_<k>.npz     xyz: (H, W, 3) float32 organized cloud in the CAMERA optical frame
                         (per-pixel median over the frames, NaN where invalid), T_base_cam
        assembly.json    the saved parts at capture time (the poses being refined)
        view_<k>_rgb.png the colour image of the view (since 2026-12-10; the cloud's own colours,
                         pixel for pixel the same grid as xyz). A record: nothing reads it back
        home_rgb.png     the colour image from where the arm stood when refine_pose was called
                         (its camera pose and joints are `home` in capture.json)
        refine_result.json  what the node's refinement of this capture gave (since 2026-12-10):
                         per part the refined pose and the verdict, and the camera offset d it
                         estimated and took out of the views. A record of the run itself, so
                         the capture can be read later without the saved assembly

The camera frame is kept so a capture can be replayed with a different extrinsic: the
cloud is only moved to base_link in `preprocess_view`, with the T_base_cam that was in TF
at capture time (calibrated kinematics + the extrinsic of that moment).

`preprocess_view` is D4: normals from the organized cloud (oriented to the camera), to
base_link, crop to within `crop_margin_m` of the saved parts, the table-plane cut, voxel
downsampling. `render_synthetic` writes captures of box-shaped parts from given camera poses
(exact ray casting against the part boxes, noise along the ray, optionally an extrinsic
translation error) - the same format, so the whole offline path is testable without the robot.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Sequence

import numpy as np

from .icp import estimate_normals_organized, load_ply_mesh, sample_mesh_surface, voxel_downsample
from .multiview import _points_box_distance
from .multiview_refine import Part, View, box_of


@dataclass
class PreprocessConfig:
    crop_margin_m: float = 0.03
    ground_offset_m: float = 0.002        # drop points less than this above the table plane
    voxel_m: float = 0.003
    min_depth_m: float = 0.15             # D435: nothing valid closer anyway
    max_depth_m: float = 1.0


@dataclass
class RawView:
    xyz: np.ndarray                       # (H, W, 3) camera optical frame, NaN invalid
    T_base_cam: np.ndarray
    meta: dict[str, Any] = field(default_factory=dict)
    rgb: Optional[np.ndarray] = None      # (H, W, 3) uint8, R G B: the colour image of the view


@dataclass
class Capture:
    path: Path
    meta: dict[str, Any]
    views: list[RawView]
    assembly: dict[str, Any]


# ---------------------------------------------------------------- disk ----------------
def cloud_rgb(data, height: int, width: int, point_step: int, rgb_offset: int) -> np.ndarray:
    """The colour image (H, W, 3 uint8, R G B) held in an organized PointCloud2's `rgb` field:
    `data` is the message's byte buffer, `rgb_offset` the field's offset in a point. The field
    is a packed 0x00RRGGBB stored little-endian, so its bytes are B, G, R."""
    buf = np.frombuffer(data, np.uint8)
    if height < 2 or buf.size != height * width * point_step:
        raise ValueError(f"not an organized cloud of {height} x {width} points of {point_step} bytes")
    bgr = buf.reshape(height, width, point_step)[:, :, rgb_offset:rgb_offset + 3]
    return np.ascontiguousarray(bgr[:, :, ::-1])


def write_png(path: str | Path, rgb: np.ndarray) -> bool:
    """Write an (H, W, 3) R G B image, or a (H, W) uint16 one, as PNG. False when no image
    library is there or it fails: a capture is never lost to a picture."""
    try:
        import cv2
        img = np.asarray(rgb)
        return bool(cv2.imwrite(str(path), img[:, :, ::-1] if img.ndim == 3 else img))
    except Exception:
        return False


def save_capture(out_dir: str | Path, views: Sequence[RawView], assembly: dict[str, Any],
                 meta: dict[str, Any], home_rgb: Optional[np.ndarray] = None) -> Path:
    """Write one capture (see the module doc). `meta` holds extrinsic_file,
    extrinsic_sha1, kinematics, ground_plane_file, ... ; per-view metadata goes in each
    RawView.meta. A view's colour image and `home_rgb` are written as PNG beside it."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    vmeta = []
    for k, v in enumerate(views):
        np.savez_compressed(out / f"view_{k}.npz", xyz=np.asarray(v.xyz, np.float32),
                            T_base_cam=np.asarray(v.T_base_cam, float))
        has_rgb = v.rgb is not None and write_png(out / f"view_{k}_rgb.png", v.rgb)
        vmeta.append({"k": k, "T_base_cam": np.asarray(v.T_base_cam, float).tolist(), **v.meta,
                      **({"rgb": f"view_{k}_rgb.png"} if has_rgb else {})})
    if home_rgb is not None:
        write_png(out / "home_rgb.png", home_rgb)
    (out / "assembly.json").write_text(json.dumps(assembly, indent=1))
    (out / "capture.json").write_text(json.dumps({"time": time.strftime("%Y-%m-%d %H:%M:%S"),
                                                  **meta, "views": vmeta}, indent=1))
    return out


def save_result(out_dir: str | Path, results: Sequence[Any], diag: Any, report: str = "",
                views_used: Optional[Sequence[int]] = None) -> Path:
    """Write refine_result.json beside a capture: the refinement's results (PartResult) and its
    camera offset (RefineDiag), as the node applied them."""
    vec = lambda a: None if a is None else [float(x) for x in np.asarray(a, float).ravel()]
    num = lambda x: None if x is None or not np.isfinite(x) else float(x)
    doc = {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
           "camera_offset_d_mm": vec(getattr(diag, "extrinsic_d_mm", None)),
           "camera_offset_applied_mm": vec(getattr(diag, "applied_d_mm", None)),
           "views_used": None if views_used is None else [int(k) for k in views_used],
           # flat plates placed by their outline in the height map (plate_outline.py); None: not that kind of assembly
           "plate_outline": getattr(diag, "plates", None),
           "parts": [{"model": r.name, "accepted": bool(r.accepted), "held": bool(getattr(r, "held", False)),
                      "reason": str(r.reason),
                      "pose_start": np.asarray(r.T_saved, float).tolist(),
                      # the twin check turned the saved pose before refining: pose_start is the
                      # turned one, pose_registered what was saved
                      "turned": str(getattr(r, "turned", "")),
                      # the cut end's spin, settled by its contact (multiview_refine.settle_cut)
                      "settled": str(getattr(r, "settled", "")),
                      "pose_registered": (np.asarray(r.T_registered, float).tolist()
                                          if getattr(r, "T_registered", None) is not None else None),
                      "pose_refined": np.asarray(r.T, float).tolist() if r.accepted else None,
                      "correction_mm": num(r.correction_mm), "correction_deg": num(r.correction_deg),
                      "fitness": num(r.fitness), "rmse_mm": num(r.rmse_mm),
                      "view_spread_mm": num(r.view_spread_mm), "not_measured": list(r.weak)}
                     for r in results],
           "report": report}
    p = Path(out_dir) / "refine_result.json"
    p.write_text(json.dumps(doc, indent=1))
    return p


def frame_deviation_mm(frames: Sequence[np.ndarray], median: np.ndarray, step: int = 4) -> list[float]:
    """How far each single frame of a view sits from the per-pixel median of all of them:
    the median over the image of |z_frame - z_median|, in mm (every `step`-th pixel).
    Sensor noise gives every frame about the same small number; a camera still swinging
    when the first frames were taken shows as first frames that stand out. A measurement
    only: nothing in the capture depends on it."""
    zm = np.asarray(median)[::step, ::step, 2]
    out = []
    for f in frames:
        d = np.abs(np.asarray(f)[::step, ::step, 2] - zm)
        d = d[np.isfinite(d)]
        out.append(round(float(np.median(d)) * 1000.0, 3) if d.size else float("nan"))
    return out


def load_capture(path: str | Path) -> Capture:
    p = Path(path)
    meta = json.loads((p / "capture.json").read_text())
    views = []
    for vm in meta["views"]:
        z = np.load(p / f"view_{vm['k']}.npz")
        views.append(RawView(z["xyz"].astype(float), z["T_base_cam"], vm))
    return Capture(p, meta, views, json.loads((p / "assembly.json").read_text()))


def latest_capture(results_dir: str | Path) -> Optional[Path]:
    root = Path(results_dir) / "multiview"
    caps = sorted(d for d in root.glob("*") if (d / "capture.json").exists()) if root.exists() else []
    return caps[-1] if caps else None


# ---------------------------------------------------------------- parts ----------------
def parts_from_assembly(assembly: dict[str, Any], models_dir: str | Path, n_points: int = 4000,
                        rng: Optional[np.random.Generator] = None) -> list[Part]:
    """The saved objects as refinement Parts: CAD surface samples with outward normals,
    vertices for the box, pose_static as the saved pose, and the registered true shape
    (`part_shapes`, from `<models_dir>/weldgen_objects.json`) when there is one."""
    rng = rng or np.random.default_rng(0)
    from .part_shapes import load_shapes
    notes: dict[str, str] = {}
    shapes = load_shapes(models_dir, [o["model"] for o in assembly["objects"]], notes=notes)
    parts = []
    for o in assembly["objects"]:
        v, f = load_ply_mesh(Path(models_dir) / o["model"])
        scale = 1e-3 if np.abs(v).max() > 5 else 1.0
        p, n = sample_mesh_surface(v, f, n_points, rng, return_normals=True)
        T_scan = np.asarray(o["T_static_camera"], float) if o.get("T_static_camera") is not None else None
        parts.append(Part(o["model"], p * scale, n, v * scale, np.asarray(o["pose_static"], float), T_scan,
                          shapes.get(o["model"]), notes.get(o["model"], "")))
    return parts


# ---------------------------------------------------------------- D4 ------------------
def table_plane(path: str | Path | None):
    """(a, b, c) of z = a x + b y + c from table_plane.json, or None."""
    if not path or not Path(path).exists():
        return None
    pl = json.loads(Path(path).read_text())["plane"]
    return float(pl["a"]), float(pl["b"]), float(pl["c"])


def preprocess_view(raw: RawView, parts: Sequence[Part], cfg: Optional[PreprocessConfig] = None,
                    plane=None) -> View:
    """D4 for one view: organized normals (towards the camera), base_link, crop to the
    saved parts (+ crop_margin_m), table-plane cut, voxel downsampling."""
    cfg = cfg or PreprocessConfig()
    xyz = np.asarray(raw.xyz, float)
    nrm = estimate_normals_organized(xyz)
    ok = np.isfinite(xyz).all(2) & np.isfinite(nrm).all(2)
    ok &= (xyz[..., 2] > cfg.min_depth_m) & (xyz[..., 2] < cfg.max_depth_m)
    pc, nc = xyz[ok], nrm[ok]
    T = np.asarray(raw.T_base_cam, float)
    pb, nb = pc @ T[:3, :3].T + T[:3, 3], nc @ T[:3, :3].T
    boxes = [box_of(p, p.T_saved) for p in parts]
    near = np.min([_points_box_distance(pb, b) for b in boxes], axis=0) < cfg.crop_margin_m
    pb, nb = pb[near], nb[near]
    if plane is not None:
        a, b, c = plane
        keep = pb[:, 2] - (a * pb[:, 0] + b * pb[:, 1] + c) > cfg.ground_offset_m
        pb, nb = pb[keep], nb[keep]
    pb, nb = voxel_downsample(pb, cfg.voxel_m, nb)
    return View(pb, nb, T[:3, :3].copy(), T[:3, 3].copy())


# ---------------------------------------------------------------- synthetic ------------
def pinhole(width: int, height: int, hfov_deg: float = 69.0) -> np.ndarray:
    f = width / 2 / np.tan(np.radians(hfov_deg) / 2)
    return np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1.0]])


def render_view(parts: Sequence[Part], poses: Sequence[np.ndarray], T_base_cam_true: np.ndarray,
                K: np.ndarray, width: int, height: int, noise_m: float = 0.0005,
                rng: Optional[np.random.Generator] = None) -> np.ndarray:
    """An organized cloud (camera frame, NaN invalid) of the parts as the camera at
    T_base_cam_true sees them: every pixel's ray cast exactly against each part's box (the
    plate parts ARE boxes), the nearest hit, noise along the ray. (A first version
    z-buffered surface samples and re-cast them along the pixel-centre ray; at 1.3 mm pixels
    and 45-60 deg incidence that biased every view ~1 mm towards its camera - which looks
    exactly like an extrinsic error along the optical axis.)"""
    rng = rng or np.random.default_rng(0)
    uu, vv = np.meshgrid(np.arange(width), np.arange(height))
    dirs = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], axis=2)
    dirs = dirs.reshape(-1, 3)                              # z = 1: the ray parameter IS the depth
    Tinv = np.linalg.inv(T_base_cam_true)
    depth = np.full(len(dirs), np.inf)
    for p, T in zip(parts, poses):
        bx = box_of(p, T)
        c = Tinv[:3, :3] @ bx["centre"] + Tinv[:3, 3]
        R = Tinv[:3, :3] @ bx["R"]
        o = R.T @ (-c)                                      # camera origin in the box frame
        dl = dirs @ R                                       # ray directions in the box frame
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-bx["half"] - o) / dl
            t2 = (bx["half"] - o) / dl
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tmax >= tmin) & (tmin > 0.05)
        depth = np.where(hit & (tmin < depth), tmin, depth)
    z = np.where(np.isfinite(depth), depth + rng.normal(0, noise_m, depth.shape), np.nan)
    return (dirs * z[:, None]).reshape(height, width, 3).astype(np.float32)


def render_synthetic(out_dir: str | Path, parts: Sequence[Part], poses_true: Sequence[np.ndarray],
                     saved_poses: Sequence[np.ndarray], cam_poses_true: Sequence[np.ndarray],
                     d_cam_mm: Sequence[float] = (0.0, 0.0, 0.0), width: int = 424, height: int = 240,
                     noise_m: float = 0.0005, view_meta: Optional[Sequence[dict]] = None,
                     models_dir: str | Path | None = None, extra_meta: Optional[dict] = None,
                     seed: int = 0, scan_cam: Optional[np.ndarray] = None) -> Path:
    """Write a synthetic capture: each view rendered from its TRUE camera pose, but stored
    with the T_base_cam the robot would believe - shifted by R_cam d, the error of an
    extrinsic whose translation is off by R_tc d in tool0."""
    rng = np.random.default_rng(seed)
    K = pinhole(width, height)
    d = np.asarray(d_cam_mm, float) / 1000
    raws = []
    for k, Tc in enumerate(cam_poses_true):
        xyz = render_view(parts, poses_true, Tc, K, width, height, noise_m, rng=rng)
        T_believed = np.asarray(Tc, float).copy()
        T_believed[:3, 3] += Tc[:3, :3] @ d
        raws.append(RawView(xyz, T_believed, dict((view_meta or [{}] * len(cam_poses_true))[k])))
    assembly = {"static_frame": "base_link",
                "objects": [{"model": p.name, "pose_static": np.asarray(T, float).tolist(),
                             **({"T_static_camera": np.asarray(scan_cam, float).tolist()} if scan_cam is not None else {})}
                            for p, T in zip(parts, saved_poses)]}
    meta = {"synthetic": True, "d_cam_mm_injected": list(map(float, d_cam_mm)),
            "pose_true": [np.asarray(T, float).tolist() for T in poses_true], **(extra_meta or {})}
    return save_capture(out_dir, raws, assembly, meta)


# ---------------------------------------------------------------- the whole path --------
@dataclass
class Replay:
    capture: Capture
    parts: list[Part]
    views: list[View]
    view_points: list[tuple[int, int]]    # (valid pixels, points after preprocessing) per view
    results: list
    diag: Any
    raw_views: Optional[list] = None      # the capture's views that were used (all of them when None)


def refine_capture(cap: Capture, models_dir: str | Path, rcfg=None, pcfg: Optional[PreprocessConfig] = None,
                   ground_plane_file: str | Path | None = None, kinds: Optional[Sequence[str]] = None) -> Replay:
    """D4 + D5-D7 on a capture: what refine_pose does after the robot has moved (step 5
    calls this right after capturing; the offline script replays saved captures)."""
    from .multiview_refine import RefineConfig, refine_assembly
    rcfg = rcfg or RefineConfig()
    parts = parts_from_assembly(cap.assembly, models_dir)
    plane = table_plane(ground_plane_file if ground_plane_file is not None else cap.meta.get("ground_plane_file"))
    views, counts = [], []
    used = [raw for raw in cap.views if kinds is None or raw.meta.get("kind", "planned") in kinds]
    if not used:
        raise ValueError(f"the capture has no view of kind {list(kinds)}")
    for raw in used:
        v = preprocess_view(raw, parts, pcfg, plane)
        views.append(v)
        counts.append((int(np.isfinite(raw.xyz).all(2).sum()), len(v.pts)))
    from .plate_outline import locator_for
    plates = locator_for(used, [p.name for p in parts], models_dir, plane)      # None when none is an exact plate
    results, diag = refine_assembly(parts, views, rcfg, plates=plates)
    if plates is not None:
        diag.plates = plates.info
    return Replay(cap, parts, views, counts, results, diag, used)


def format_replay(rp: Replay) -> str:
    """The report refine_pose replies with (and the offline script prints)."""
    lines = []
    m = rp.capture.meta
    lines.append(f"capture {rp.capture.path.name}: {len(rp.views)} views, taken {m.get('time', '?')}"
                 + (f", SYNTHETIC (injected d = {m.get('d_cam_mm_injected')} mm)" if m.get("synthetic") else ""))
    used = rp.raw_views if rp.raw_views is not None else rp.capture.views
    if len(used) < len(rp.capture.views):
        lines.append(f"  refined from {len(used)} of the capture's {len(rp.capture.views)} views "
                     f"({', '.join(sorted({str(r.meta.get('kind', 'planned')) for r in used}))} only); the others are kept as a record")
    for i, ((n_raw, n_pts), raw) in enumerate(zip(rp.view_points, used)):
        k = raw.meta.get("k", i)
        vm = raw.meta
        ang = (f"az {vm['azimuth_deg']:.0f} el {vm['elevation_deg']:.0f} roll {vm['roll_deg']:.0f}, "
               if "azimuth_deg" in vm else "")
        lines.append(f"  view {k}: {ang}{n_raw} valid pixels -> {n_pts} points near the parts")
    d = rp.diag
    lines.append(f"  rounds {d.rounds_run}, matching distance {d.max_corr_m * 1000:.0f} mm, "
                 f"smallest parallel-face gap {d.parallel_gap_m * 1000:.1f} mm")
    pl = getattr(d, "plates", None)
    if pl is not None and pl.get("why") and pl.get("flat"):
        lines.append(f"  WARNING: PLATES NOT PLACED BY THEIR OUTLINE - {pl['why']}. Point matching alone can move a flat "
                     f"plate 10 mm and more sideways and still be accepted: check the masks, or register it again")
    elif pl is not None and pl.get("on_top"):
        lines.append(f"  plates: {pl['on_top']} lies on top (from the height map)")
    notes = {p.name: p.shape_note for p in rp.parts if p.shape_note}
    for r in rp.results:
        if getattr(r, "held", False):
            lines.append(f"  {r.name}: HELD at its saved pose on purpose (mv_hold_parts): not refined; "
                         f"{r.n_owned} points owned")
            continue
        lines.append(f"  {r.name}: {'ACCEPTED' if r.accepted else 'KEPT AS SAVED'}"
                     f"{'' if r.accepted else ' - ' + r.reason}")
        if r.name in notes:
            lines.append(f"     WARNING: {notes[r.name]}")
        if getattr(r, "turned", ""):
            lines.append(f"     TURNED: {r.turned}"
                         + ("" if r.accepted else " (not applied: it keeps the pose as saved)"))
        if getattr(r, "settled", ""):
            lines.append(f"     SETTLED: {r.settled}"
                         + ("" if r.accepted else " (not applied: it keeps the pose as saved)"))
        if getattr(r, "prior_shift_mm", 0.0):
            lines.append(f"     of the correction below, {r.prior_shift_mm:.2f} mm is the camera error at its scan pose "
                         f"(R_scan d, taken out of the saved pose first; a measured offset, not a limit); beyond it "
                         f"{r.beyond_mm:.2f} mm / {r.beyond_deg:.2f} deg (this is what the limits judge; a pipe: its "
                         f"axis tilt, not its spin)")
        lines.append(f"     {'correction' if r.accepted else 'attempted correction (not applied)'} "
                     f"{r.correction_mm:.2f} mm / {r.correction_deg:.2f} deg; fitness {r.fitness:.2f}, "
                     f"rmse {r.rmse_mm:.2f} mm; {r.n_owned} points owned; overlap {r.max_penetration_mm:.2f} mm; "
                     f"single views spread {r.view_spread_mm:.2f} mm")
        if r.weak:
            lines.append(f"     not measured (held at the saved pose): {', '.join(r.weak)}")
        for nb, (gmin, gmax) in getattr(r, "gaps_mm", {}).items():
            lim = r.gap_limit_mm.get(nb)
            lines.append(f"     resting on {nb}: gap {gmin:+.1f} .. {gmax:+.1f} mm along the contact"
                         + (f" (ISO 5817 no. 617 limit {lim:.1f} mm)" if lim is not None else ""))
        for wn in getattr(r, "warnings", []):
            lines.append(f"     WARNING: {wn}")
        truth = m.get("pose_true")
        if truth:
            from .multiview_refine import pose_delta
            k = rp.results.index(r)
            Tt = np.asarray(truth[k], float)
            c = rp.parts[k].pts.mean(0)
            s_mm, s_deg = pose_delta(r.T_saved, Tt, c)
            f_mm, f_deg = pose_delta(r.T, Tt, c)
            lines.append(f"     vs the synthetic truth: saved {s_mm:.2f} mm / {s_deg:.2f} deg -> "
                         f"result {f_mm:.2f} mm / {f_deg:.2f} deg (unmeasured directions included)")
    if d.extrinsic_d_mm is not None:
        sig = ", ".join(f"{s:.2f}" for s in d.extrinsic_sigma_mm) if d.extrinsic_sigma_mm is not None else "?"
        lines.append(f"  extrinsic translation error d = {np.round(d.extrinsic_d_mm, 2).tolist()} mm "
                     f"(camera frame; std per direction {sig} mm; fit rms {d.extrinsic_rms_mm:.2f} mm)")
        for wk in d.extrinsic_weak:
            lines.append(f"     not determined: {wk}")
        if d.applied_d_mm is not None:
            lines.append(f"  online self-calibration: d taken out of every view and refined again; the "
                         f"corrected views still say {np.round(d.residual_d_mm, 2).tolist() if d.residual_d_mm is not None else '?'} mm")
    return "\n".join(lines)
