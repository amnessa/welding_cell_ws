#!/usr/bin/env python3
"""Build the folder that goes to the professor: the cell's camera configuration, the CAD of
the parts, and one sub-folder per multi-view refinement run. No robot motion, no ROS needed
(the node parameters are added when ROS is there).

    python3 scripts/professor_package.py init          # once: config/, cad/, README.md
    python3 scripts/professor_package.py add           # after EVERY refine_pose run: runs/<NN>_<parts>/
    python3 scripts/professor_package.py add --name S76_alone

`add` takes the newest capture under foundationpose_results/multiview/ and the saved
assembly the refinement was applied to, and writes, readable without this repository:

    run.json                 every pose (4x4, metres, base_link), the camera of every view, what
                             the refinement decided - see README.md in the package
    home_rgb.png             the colour image from where the arm stood when refine_pose was called
    views/view_<k>_rgb.png   the colour image of view k (1280 x 720)
    views/view_<k>_depth.png its depth image, 16 bit, 0.1 mm per count, 0 = no depth, same pixels
    views/view_<k>_cloud.ply the view's points near the parts, in base_link, coloured
    fused_cloud.ply          all views together (every second pixel)
    overlay/<part>_first.ply, <part>_refined.ply
                             the CAD surface as points at the first and at the refined pose
                             (red / green): open them with fused_cloud.ply to see the result
    source/                  the capture's own capture.json and assembly.json, the node parameters

The refined poses come from the capture's own record (refine_result.json, written by the
node since 2026-12-10), so any capture can be added later with --capture. For an older
capture they come from the saved assembly, and it stops rather than guess when that
assembly was not refined by the capture.

The clouds are put into base_link with the camera pose the refinement USED: the recorded
pose with the camera offset the run estimated taken out (`T_base_cam_used`). Both poses are
in run.json.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[2]
sys.path.insert(0, str(PKG))
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control.icp import load_ply_mesh, sample_mesh_surface  # noqa: E402

RESULTS = PKG / "scripts" / "foundationpose_results"
DEFAULT_OUT = WS / "professor_package"
CAD = ("S76_fixed.ply", "RF60_fixed.ply", "E60_fixed.ply", "S60_fixed.ply", "ARC101_170_fixed.ply", "ARC76_170_fixed.ply")
DEPTH_UNIT_M = 1e-4                       # one count of a depth PNG

#: (source, folder in config/, what it is) - the state of the cell the runs were made with
CONFIG = (
    (PKG / "notebooks/T_tcp_to_cam.npy", "camera", "camera pose on the robot flange (tool0 -> colour optical frame), IN USE"),
    (PKG / "notebooks/T_tcp_to_cam.json", "camera", "how that matrix was made (board hand-eye 2026-11-26 + offset 2026-12-07)"),
    (PKG / "notebooks/T_tcp_to_cam_before_selfcal_2026-12-07.npy", "camera", "the board hand-eye alone, before the offset"),
    (PKG / "notebooks/T_tcp_to_cam_before_selfcal_2026-12-07.json", "camera", "its record"),
    (PKG / "notebooks/T_tcp_to_cam_selfcal.json", "camera", "the offset (0.28, 1.46, -2.66) mm and the nine runs it comes from"),
    (PKG / "notebooks/selfcal_history.json", "camera", "the camera offset every multi-view run estimated"),
    (WS / "camera_calibration/d435_022422070965/factory_calibration.json", "camera",
     "the camera's own values: intrinsics of every stream, depth-to-colour transform, depth preset"),
    (WS / "camera_calibration/boards/boards.json", "camera", "the measured ChArUco boards"),
    (PKG / "launch/pointcloud.launch.py", "camera", "stream settings and the point-cloud pipeline as launched"),
    (PKG / "scripts/realsense_camera_node.py", "camera", "the camera node (its parameters and defaults)"),
    (PKG / "config/ur5e_calibration.yaml", "robot", "the robot's calibrated kinematics (the camera pose is flange pose x extrinsic)"),
    (PKG / "notebooks/active_tcp.json", "robot", "the pen tip (TCP) used for the touch checks"),
    (PKG / "notebooks/table_plane.json", "scene", "the table plane in base_link, from pen touches"),
)

README = """# Kaynak hücresi: parça yerleştirme verisi

Bu klasör, robot bileğindeki derinlik kamerasıyla (Intel RealSense D435) alınmış çok görüşlü
(multi-view) ölçümleri, parçaların CAD modellerini ve sistemin kamera ayarlarını içerir.
Dosyalar bu depo olmadan okunabilir: PNG, PLY, JSON.

| Klasör | İçinde ne var |
|---|---|
| `config/camera/` | Kameranın robot flanşına göre konumu (`T_tcp_to_cam.npy`, düz metin hali `T_tcp_to_cam.txt`), bu matrisin nasıl elde edildiği, kameranın fabrika değerleri (`factory_calibration.json`), akış ayarları |
| `config/robot/` | Robotun kalibre edilmiş kinematiği, kalem ucu (TCP) |
| `config/scene/` | Masa düzlemi |
| `config/SOURCES.json` | Her kopyanın kaynağı, tarihi ve sha1 özeti |
| `cad/` | Parçaların modelleri (PLY, **milimetre**, parçanın kendi ekseninde) |
| `runs/<NN>_<parça>/` | Her çok görüşlü iyileştirme koşusu için bir klasör |
| `runs/index.csv` | Koşuların listesi |

## Bir koşu klasörü

| Dosya | Açıklama |
|---|---|
| `run.json` | Bütün pozlar, her görüşün kamera pozu, kamera iç parametreleri, iyileştirmenin sonucu |
| `home_rgb.png` | Robot başlangıç (home) konumundayken çalışma alanının renkli görüntüsü |
| `views/view_<k>_rgb.png` | k. görüşün renkli görüntüsü (1280 x 720) |
| `views/view_<k>_depth.png` | Aynı piksellerde derinlik: 16 bit, 1 birim = 0,1 mm, 0 = ölçüm yok (16 karenin medyanı) |
| `views/view_<k>_cloud.ply` | Görüşün parçalar çevresindeki noktaları, robot taban ekseninde, renkli |
| `fused_cloud.ply` | Bütün görüşler birlikte (her ikinci piksel) |
| `overlay/<parça>_first.ply` | CAD yüzeyi, **ilk** (tek görüşlü) pozda, kırmızı noktalar |
| `overlay/<parça>_refined.ply` | CAD yüzeyi, **iyileştirilmiş** pozda, yeşil noktalar |
| `source/` | Koşunun ham kayıtları ve düğüm parametreleri |

Sonucu görmek için `fused_cloud.ply` ile `overlay/` içindeki dosyaları aynı anda açmak
yeterlidir (CloudCompare, MeshLab): hepsi aynı eksendedir.

## Eksenler ve birimler

- Bütün pozlar 4 x 4 homojen matristir, **metre**, robotun taban ekseninde (`base_link`).
- Parça pozu `T`: CAD noktası `p` (mm) için `p_taban = R * (p / 1000) + t`.
- Kamera pozu `T_base_cam`: kameranın renkli optik ekseni (x sağa, y aşağı, z ileri) taban
  ekseninde. Kalibre kinematik x `T_tcp_to_cam` ile hesaplanır.
- `T_base_cam_used`: iyileştirmenin kullandığı kamera pozu. Koşu, görüşlerin ortak bir kamera
  kayması gösterdiğini bulursa (0,5 mm'den büyükse) bunu çıkarır; PLY nokta bulutları bu pozla
  taban eksenine taşınmıştır, bu yüzden `overlay/` dosyalarıyla doğrudan üst üste gelir.
- Derinlikten nokta: `z = derinlik * 0.0001`, `x = (u - cx) * z / fx`, `y = (v - cy) * z / fy`
  (`fx, fy, cx, cy` `run.json` içinde), sonra `p_taban = T_base_cam_used * [x y z 1]`.

## `run.json` içindeki pozlar (her parça için)

| Alan | Anlamı |
|---|---|
| `pose_foundationpose` | FoundationPose'un tek görüşten verdiği poz |
| `pose_first_registration` | Tek görüşlü kayıt: FoundationPose + ICP (iyileştirmeden önceki poz) |
| `pose_start_of_this_run` | Bu koşunun başladığı poz (parça daha önce iyileştirildiyse o sonuç) |
| `pose_refined` | Çok görüşlü iyileştirmenin sonucu (`accepted` false ise yok) |
| `correction_mm`, `correction_deg` | İyileştirmenin pozu ne kadar değiştirdiği |

## Bilinmesi gerekenler

- Kamera konumuna 2026-12-07'de sabit bir düzeltme eklendi: kamera ekseninde
  (0.28, 1.46, -2.66) mm. Öncesi `config/camera/T_tcp_to_cam_before_selfcal_2026-12-07.npy`.
- Her koşu ayrıca küçük bir kamera kayması kestirir (`camera_offset_estimated_in_this_run_mm`,
  kamera ekseninde); görüşlerden çıkarılan değer `camera_offset_taken_out_of_the_views_mm`
  alanındadır (yoksa hiçbir şey çıkarılmamıştır ve iki kamera pozu aynıdır).
- Derinlik görüntüsü renkli görüntüye hizalanmıştır (kameranın fabrika dönüşümüyle).
- Bu ölçümlerde dokunma ile doğrulama yoktur; pozların doğruluğu ayrı deneylerde ölçüldü
  (dikişe dik yönde 0,2-0,6 mm, 3B baskı parçalarda).
"""


def sha1(path) -> str:
    return hashlib.sha1(Path(path).read_bytes()).hexdigest()


def write_ply(path, pts, rgb=None) -> None:
    """Points (N, 3) in metres, optionally with colours (N, 3 uint8), as a binary PLY."""
    pts = np.asarray(pts, np.float32).reshape(-1, 3)
    fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")] + ([("red", "u1"), ("green", "u1"), ("blue", "u1")] if rgb is not None else [])
    rec = np.empty(len(pts), dtype=fields)
    rec["x"], rec["y"], rec["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    if rgb is not None:
        c = np.asarray(rgb, np.uint8).reshape(-1, 3)
        rec["red"], rec["green"], rec["blue"] = c[:, 0], c[:, 1], c[:, 2]
    head = ["ply", "format binary_little_endian 1.0", "comment units: metres, frame: base_link",
            f"element vertex {len(pts)}", "property float x", "property float y", "property float z"]
    head += ["property uchar red", "property uchar green", "property uchar blue"] if rgb is not None else []
    with open(path, "wb") as f:
        f.write(("\n".join(head) + "\nend_header\n").encode())
        f.write(rec.tobytes())


def fit_intrinsics(xyz: np.ndarray) -> dict:
    """fx, fy, cx, cy of the pinhole camera an organized cloud was made with: the cloud node
    computes x = (u - cx) z / fx, so u is a straight line in x / z."""
    H, W, _ = xyz.shape
    ok = np.isfinite(xyz).all(2) & (xyz[:, :, 2] > 0)
    v, u = np.nonzero(ok)
    x, y, z = xyz[ok].T
    fx, cx = np.polyfit(x / z, u, 1)
    fy, cy = np.polyfit(y / z, v, 1)
    res = max(float(np.abs(fx * x / z + cx - u).max()), float(np.abs(fy * y / z + cy - v).max()))
    return {"width": W, "height": H, "fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy),
            "fit_residual_px": res, "model": "pinhole, no distortion (the cloud node's own projection)"}


def find_model(name: str, models_dir: Path) -> Path:
    hits = [models_dir / name] if (models_dir / name).is_file() else sorted(models_dir.rglob(name))
    if not hits:
        raise SystemExit(f"no model {name} under {models_dir}")
    return hits[0]


# ---------------------------------------------------------------- init ------------------
def init(out: Path, cad: tuple[str, ...], models_dir: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    sources = []
    for src, sub, what in CONFIG:
        if not src.is_file():
            print(f"  MISSING, left out: {src}")
            continue
        dst = out / "config" / sub / src.name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        sources.append({"file": str(dst.relative_to(out)), "what": what, "source": str(src.relative_to(WS)),
                        "sha1": sha1(src), "modified": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(src.stat().st_mtime))})
    T = np.load(PKG / "notebooks/T_tcp_to_cam.npy")
    np.savetxt(out / "config/camera/T_tcp_to_cam.txt", T, fmt="%.9f",
               header="tool0 (flange) -> camera colour optical frame, 4x4, metres; the same matrix as T_tcp_to_cam.npy")
    (out / "config/SOURCES.json").write_text(json.dumps({"copied": time.strftime("%Y-%m-%d %H:%M:%S"), "files": sources}, indent=1))
    (out / "cad").mkdir(exist_ok=True)
    for name in cad:
        src = find_model(name, models_dir)
        shutil.copy2(src, out / "cad" / src.name)
    (out / "runs").mkdir(exist_ok=True)
    (out / "README.md").write_text(README)
    print(f"config ({len(sources)} files), {len(cad)} CAD models and README.md written to {out}")


# ---------------------------------------------------------------- add -------------------
def result_of_capture(capture: Path, cap, results: Path):
    """(per part: accepted, pose_refined, ..., the camera offset estimated, the offset taken out
    of the views, where this comes from). From the capture's own refine_result.json; for a
    capture from before 2026-12-10 from the saved assembly, which must then be the one this
    capture refined, and from the self-calibration history."""
    rr = capture / "refine_result.json"
    if rr.is_file():
        doc = json.loads(rr.read_text())
        if [p["model"] for p in doc["parts"]] != [o["model"] for o in cap.assembly["objects"]]:
            raise SystemExit(f"{rr} does not list the parts of its own capture")
        return doc["parts"], doc.get("camera_offset_d_mm"), doc.get("camera_offset_applied_mm"), "refine_result.json"
    live = json.loads((results / "assembly.json").read_text())
    if [o["model"] for o in live["objects"]] != [o["model"] for o in cap.assembly["objects"]]:
        raise SystemExit(f"capture {capture.name} is from before 2026-12-10 (no refine_result.json) and the saved assembly "
                         f"({[o['model'] for o in live['objects']]}) does not hold its parts "
                         f"({[o['model'] for o in cap.assembly['objects']]})")
    out = []
    for o in live["objects"]:
        ref = o.get("refine") or {}
        if Path(str(ref.get("capture", ""))).name != capture.name:
            raise SystemExit(f"capture {capture.name} is from before 2026-12-10 (no refine_result.json) and {o['model']} in "
                             f"the saved assembly was last refined by {Path(str(ref.get('capture', 'none'))).name}")
        out.append({**ref, "pose_refined": o["pose_static"] if ref.get("accepted") else None})
    d = None
    hist = PKG / "notebooks" / "selfcal_history.json"
    if hist.is_file():
        d = next((h["d_cam_mm"] for h in reversed(json.loads(hist.read_text()).get("runs", []))
                  if Path(str(h.get("capture", ""))).name == capture.name), None)
    # the node takes d out of the views when the views disagree by more than 0.5 mm (and then
    # records the total it took out); below that it records the estimate and changes nothing
    used = d if d is not None and float(np.linalg.norm(d)) > 0.5 else None
    return out, d, used, "the saved assembly and the self-calibration history (a capture from before 2026-12-10)"


def _earlier_first_pose(out: Path, model: str, start: np.ndarray):
    """The first registration of a part that an earlier run of this package already refined:
    the run whose refined pose is the pose this run starts from."""
    for rj in sorted((out / "runs").glob("*/run.json"), reverse=True):
        doc = json.loads(rj.read_text())
        for o in doc.get("objects", []):
            if o["model"] == model and o.get("pose_refined") is not None \
                    and np.allclose(np.asarray(o["pose_refined"]), start, atol=1e-9):
                return o["pose_first_registration"], rj.parent.name
    return None, None


def add(out: Path, capture: Path, name: str | None, results: Path, models_dir: Path, margin: float, force: bool) -> Path:
    if not (out / "README.md").is_file():
        init(out, CAD, models_dir)
    cap = mc.load_capture(capture)
    results_of, d_est, d_used, source = result_of_capture(capture, cap, results)
    runs = out / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    done = {json.loads(p.read_text())["capture"]["stamp"]: p.parent for p in runs.glob("*/run.json")}
    if capture.name in done:
        if not force:
            raise SystemExit(f"capture {capture.name} is already in the package as {done[capture.name].name} (--force writes it again)")
        run = done[capture.name]
        shutil.rmtree(run)
    else:
        stem = name or "+".join(Path(o["model"]).stem.replace("_fixed", "") for o in cap.assembly["objects"])
        run = runs / f"{len(done) + 1:02d}_{stem}"
    (run / "views").mkdir(parents=True)
    (run / "overlay").mkdir()
    (run / "source").mkdir()

    # ---- the parts and their poses
    objects, corners, rng = [], [], np.random.default_rng(0)
    for oc, ref in zip(cap.assembly["objects"], results_of):
        start = np.asarray(oc["pose_static"], float)
        refined = np.asarray(ref["pose_refined"], float) if ref["accepted"] else None
        refined_before = bool((oc.get("refine") or {}).get("accepted"))
        first, first_run, note = start, None, ""
        if refined_before:
            earlier, first_run = _earlier_first_pose(out, oc["model"], start)
            if earlier is not None:
                first = np.asarray(earlier, float)
            elif oc.get("pose_before_refine") is not None:
                first = np.asarray(oc["pose_before_refine"], float)
                note = ("this part had been refined before this run and that run is not in the package: the first "
                        "registration is the pose before its last refinement")
        stats = dict(oc.get("pose_stats") or {})
        icp = dict(stats.get("icp_refine") or {})
        tracker = icp.pop("pose_static_tracker", None)
        stats["icp_refine"] = icp
        v, f = load_ply_mesh(find_model(oc["model"], models_dir))
        surf = sample_mesh_surface(np.asarray(v, float), f, 30000, rng) * 0.001   # the models are in millimetres
        v = np.asarray(v, float) * 0.001
        stem = Path(oc["model"]).stem
        for T, tag, colour in ((first, "first", (220, 40, 40)), (refined, "refined", (30, 170, 60))):
            if T is not None:
                write_ply(run / "overlay" / f"{stem}_{tag}.ply", surf @ T[:3, :3].T + T[:3, 3],
                          np.tile(np.array(colour, np.uint8), (len(surf), 1)))
        for T in (start, refined):
            if T is not None:
                p = v @ T[:3, :3].T + T[:3, 3]
                corners += [p.min(0), p.max(0)]
        in_cad = (out / "cad" / Path(oc["model"]).name).is_file()
        objects.append({
            "model": oc["model"], "cad": f"../../cad/{Path(oc['model']).name}" if in_cad else None, "cad_units": "mm",
            "pose_foundationpose": tracker,
            "pose_first_registration": first.tolist(),
            "first_registration_from_run": first_run,
            "pose_start_of_this_run": start.tolist(),
            "pose_refined": None if refined is None else refined.tolist(),
            "accepted": bool(ref["accepted"]), "reason": ref.get("reason", ""),
            "correction_mm": ref.get("correction_mm"), "correction_deg": ref.get("correction_deg"),
            "view_spread_mm": ref.get("view_spread_mm"), "directions_not_measured": ref.get("not_measured", []),
            "fitness": ref.get("fitness"), "rmse_mm": ref.get("rmse_mm"),
            "single_view_registration": stats, **({"note": note} if note else {}),
            "overlay": {"first": f"overlay/{stem}_first.ply",
                        "refined": None if refined is None else f"overlay/{stem}_refined.ply"}})
        if not in_cad:
            print(f"  note: {oc['model']} is not in the package's cad/ folder")
    lo, hi = np.min(corners, axis=0) - margin, np.max(corners, axis=0) + margin

    # ---- the views
    K = fit_intrinsics(np.asarray(cap.views[0].xyz, float))
    views, fused_p, fused_c = [], [], []
    for raw in cap.views:
        k = int(raw.meta["k"])
        xyz = np.asarray(raw.xyz, float)
        T_rec = np.asarray(raw.T_base_cam, float)
        T = T_rec.copy()                                         # the pose the refinement used
        if d_used is not None:
            T[:3, 3] -= T[:3, :3] @ (np.asarray(d_used, float) / 1000.0)
        ok = np.isfinite(xyz).all(2) & (xyz[:, :, 2] > 0)
        depth = np.zeros(xyz.shape[:2], np.uint16)
        depth[ok] = np.clip(np.round(xyz[:, :, 2][ok] / DEPTH_UNIT_M), 1, 65535).astype(np.uint16)
        mc.write_png(run / "views" / f"view_{k}_depth.png", depth)
        rgb, rgb_name = None, None
        src = capture / f"view_{k}_rgb.png"
        if src.is_file():
            import cv2
            shutil.copy2(src, run / "views" / src.name)
            rgb, rgb_name = cv2.imread(str(src), cv2.IMREAD_COLOR)[:, :, ::-1], f"views/{src.name}"
        base = xyz.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
        near = ok.reshape(-1) & np.all((base >= lo) & (base <= hi), axis=1)
        col = None if rgb is None else rgb.reshape(-1, 3)
        write_ply(run / "views" / f"view_{k}_cloud.ply", base[near], None if col is None else col[near])
        half = np.zeros(xyz.shape[:2], bool)
        half[::2, ::2] = True
        sel = near & half.reshape(-1)
        fused_p.append(base[sel])
        fused_c.append(None if col is None else col[sel])
        views.append({"k": k, "rgb": rgb_name, "depth": f"views/view_{k}_depth.png", "cloud": f"views/view_{k}_cloud.ply",
                      "T_base_cam": T_rec.tolist(), "T_base_cam_used": T.tolist(),
                      "valid_pixels": int(ok.sum()), "cloud_points": int(near.sum()),
                      **{key: raw.meta.get(key) for key in ("azimuth_deg", "elevation_deg", "roll_deg", "kind", "q")}})
    has_colour = all(c is not None for c in fused_c)
    write_ply(run / "fused_cloud.ply", np.vstack(fused_p), np.vstack(fused_c) if has_colour else None)

    # ---- the rest of the record
    home = dict(cap.meta.get("home") or {})
    if (capture / "home_rgb.png").is_file():
        shutil.copy2(capture / "home_rgb.png", run / "home_rgb.png")
        home["rgb"] = "home_rgb.png"
    shutil.copy2(capture / "capture.json", run / "source" / "capture.json")
    shutil.copy2(capture / "assembly.json", run / "source" / "assembly_at_capture.json")
    if (capture / "refine_result.json").is_file():
        shutil.copy2(capture / "refine_result.json", run / "source" / "refine_result.json")
    else:
        shutil.copy2(results / "assembly.json", run / "source" / "assembly_after_refinement.json")
    try:                                                         # the node's parameters, when ROS is there
        r = subprocess.run(["ros2", "param", "dump", "/icp_pose_refiner"], capture_output=True, text=True, timeout=15)
        if r.returncode == 0 and r.stdout.strip():
            (run / "source" / "params_icp_pose_refiner.yaml").write_text(r.stdout)
    except Exception:
        pass
    ext_now = PKG / "notebooks" / "T_tcp_to_cam.npy"
    same_ext = ext_now.is_file() and sha1(ext_now) == cap.meta.get("extrinsic_sha1")
    pkg_ext = out / "config/camera/T_tcp_to_cam.npy"
    if pkg_ext.is_file() and sha1(pkg_ext) != cap.meta.get("extrinsic_sha1"):
        print("  NOTE: this capture was made with a different camera extrinsic than the copy in config/camera/ "
              "(run `init` again if the extrinsic changed)")
    doc = {
        "run": run.name, "written": time.strftime("%Y-%m-%d %H:%M:%S"),
        "capture": {"stamp": capture.name, "time": cap.meta.get("time"), "views": len(views)},
        "frame": cap.assembly.get("static_frame", "base_link"), "poses_from": source,
        "units": {"poses": "4x4 homogeneous, metres", "cad": "millimetres", "depth_png": f"{DEPTH_UNIT_M} m per count, 0 = none",
                  "clouds": "metres, base_link"},
        "camera": {**K, "depth_png_unit_m": DEPTH_UNIT_M,
                   "extrinsic_sha1": cap.meta.get("extrinsic_sha1"),
                   "T_tool0_cam": np.load(ext_now).tolist() if same_ext else None},
        "camera_offset_estimated_in_this_run_mm": d_est,
        "camera_offset_taken_out_of_the_views_mm": d_used,
        "home": home or None, "views": views, "objects": objects,
        "table_plane": json.loads(Path(cap.meta["ground_plane_file"]).read_text()).get("plane")
        if cap.meta.get("ground_plane_file") and Path(cap.meta["ground_plane_file"]).is_file() else None,
        "crop_box_base_m": {"min": lo.tolist(), "max": hi.tolist(), "margin": margin},
        "refinement_plan": cap.meta.get("plan"),
    }
    (run / "run.json").write_text(json.dumps(doc, indent=1))
    rows = []
    for rj in sorted(runs.glob("*/run.json")):
        r = json.loads(rj.read_text())
        rows.append({"run": r["run"], "capture_time": r["capture"]["time"], "views": r["capture"]["views"],
                     "parts": " + ".join(o["model"] for o in r["objects"]),
                     "accepted": " / ".join("yes" if o["accepted"] else "no" for o in r["objects"]),
                     "correction_mm": " / ".join(f"{o['correction_mm']:.2f}" for o in r["objects"]),
                     "colour_images": "yes" if r["views"] and r["views"][0]["rgb"] else "no",
                     "home_image": "yes" if (r.get("home") or {}).get("rgb") else "no"})
    with open(runs / "index.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    size = sum(p.stat().st_size for p in run.rglob("*") if p.is_file()) / 1e6
    print(f"{run}: {len(views)} views, {len(objects)} part(s), {size:.0f} MB")
    for o in objects:
        print(f"  {o['model']}: " + (f"refined, moved {o['correction_mm']:.2f} mm / {o['correction_deg']:.2f} deg"
                                    if o["accepted"] else f"NOT accepted ({o['reason']})"))
    print(f"  camera: fx {K['fx']:.2f} fy {K['fy']:.2f} cx {K['cx']:.2f} cy {K['cy']:.2f} (fit to {K['fit_residual_px']:.3f} px)")
    if not views[0]["rgb"]:
        print("  NOTE: this capture holds no colour images (made before 2026-12-10, or the node was not restarted)")
    if not home.get("rgb"):
        print("  NOTE: no home image in this capture")
    return run


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for cmd in ("init", "add"):
        p = sub.add_parser(cmd)
        p.add_argument("--out", default=str(DEFAULT_OUT), help="the package folder")
        p.add_argument("--models-dir", default=str(PKG / "models"))
    sub.choices["init"].add_argument("--cad", nargs="*", default=list(CAD), help="the model files copied to cad/")
    a = sub.choices["add"]
    a.add_argument("--capture", default=None, help="a capture folder (default: the newest)")
    a.add_argument("--name", default=None, help="the run folder's name after its number (default: the parts)")
    a.add_argument("--results", default=str(RESULTS))
    a.add_argument("--crop-margin", type=float, default=0.10, help="metres kept around the parts in the clouds")
    a.add_argument("--force", action="store_true", help="write a capture that is already in the package again")
    args = ap.parse_args()
    out = Path(args.out)
    if args.cmd == "init":
        init(out, tuple(args.cad), Path(args.models_dir))
        return 0
    capture = Path(args.capture) if args.capture else mc.latest_capture(args.results)
    if capture is None or not (capture / "capture.json").is_file():
        raise SystemExit(f"no capture under {args.results}/multiview")
    add(out, capture, args.name, Path(args.results), Path(args.models_dir), args.crop_margin, args.force)
    return 0


if __name__ == "__main__":
    sys.exit(main())
