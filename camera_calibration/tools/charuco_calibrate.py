#!/usr/bin/env python3
"""Solve the ChArUco views from charuco_capture.py.

Answers four separate questions, each against what the camera itself reports:

  1. COLOUR INTRINSICS   Is the factory K right, and is the lens really distortion-free?
                         Re-fits pinhole / k1k2 / full plumb_bob and picks the simplest that fits.
  2. IR / DEPTH PINHOLE  Does the rectified left imager behave like the pinhole it claims to be?
  3. EXTRINSICS          Left-IR(=depth) -> colour, and left -> right baseline, vs factory.
  4. DEPTH ACCURACY      Stereo depth on the board vs the board's distance from its known geometry,
                         and the end-to-end RGB-D registration error (what rs.align hands downstream).

Every length scales with --square-length: measure the real board with calipers first.

    python charuco_calibrate.py --views ../d435_<serial>/charuco_views
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from charuco_common import detect, make_board

MODELS = {   # name -> calibrateCamera flags (simplest first)
    "pinhole": cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
    "radial_k1k2": cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
    "plumb_bob": 0,
}
GRID = (8, 5)


def K_of(i):
    return np.array([[i["fx"], 0, i["ppx"]], [0, i["fy"], i["ppy"]], [0, 0, 1]], dtype=np.float64)


def rms(x):
    x = np.asarray(x, dtype=np.float64)
    return float(np.sqrt((x ** 2).sum(-1).mean())) if x.size else float("nan")


def rot_angle_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def pnp_residuals(views, key, K, D):
    """Per-view PnP with fixed intrinsics; returns stacked residuals and the poses."""
    res, poses = [], {}
    for v in views:
        if key not in v:
            continue
        ids, obj, img = v[key]
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        proj = cv2.projectPoints(obj, rvec, tvec, K, D)[0].reshape(-1, 2)
        res.append(proj - img)
        poses[v["index"]] = (cv2.Rodrigues(rvec)[0], tvec.reshape(3))
    return (np.concatenate(res) if res else np.zeros((0, 2))), poses


def calibrate(views, key, size, K0, flags):
    obj = [v[key][1] for v in views if key in v]
    img = [v[key][2] for v in views if key in v]
    out = cv2.calibrateCameraExtended(obj, img, size, K0.copy(), np.zeros(5),
                                      flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS)
    r, K, D, _rv, _tv, std_in, _std_ex, per_view = out
    D = np.asarray(D, dtype=np.float64).reshape(-1)[:5]
    s = np.asarray(std_in).reshape(-1)
    return {"rms_px": float(r), "K": K, "D": D,
            "std": {"fx": float(s[0]), "fy": float(s[1]), "cx": float(s[2]), "cy": float(s[3]),
                    "k1": float(s[4]), "k2": float(s[5]), "p1": float(s[6]), "p2": float(s[7]), "k3": float(s[8])},
            "per_view_rms_px": [float(x) for x in np.asarray(per_view).reshape(-1)]}


def ray_difference(K_a, D_a, K_b, D_b, size, distance_m):
    """How differently do two camera models point the same pixels? Reported as lateral mm at a
    distance, raw and after removing the best common rotation (a hand-eye fit absorbs that part)."""
    w, h = size
    u, v = np.meshgrid(np.linspace(0, w - 1, 33), np.linspace(0, h - 1, 19))
    px = np.stack([u.ravel(), v.ravel()], 1).astype(np.float64).reshape(-1, 1, 2)

    def rays(K, D):
        n = cv2.undistortPoints(px, K, D).reshape(-1, 2)
        r = np.concatenate([n, np.ones((len(n), 1))], 1)
        return r / np.linalg.norm(r, axis=1, keepdims=True)
    a, b = rays(K_a, D_a), rays(K_b, D_b)
    raw = np.arccos(np.clip((a * b).sum(1), -1, 1))
    U, _, Vt = np.linalg.svd(b.T @ a)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt        # a -> b
    aligned = np.arccos(np.clip(((a @ R.T) * b).sum(1), -1, 1))
    mm = lambda ang: float(np.tan(ang) * distance_m * 1000)
    return {"at_distance_m": distance_m,
            "raw_mm_median_max": [mm(np.median(raw)), mm(raw.max())],
            "after_common_rotation_mm_median_max": [mm(np.median(aligned)), mm(aligned.max())],
            "common_rotation_deg": rot_angle_deg(R)}


def distortion_displacement(K, D, size):
    """Pixel shift the distortion terms cause, at the image centre-edges and corners."""
    w, h = size
    pts = {"corner": [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)],
           "edge_mid": [(w / 2, 0), (w / 2, h - 1), (0, h / 2), (w - 1, h / 2)]}
    out = {}
    for name, p in pts.items():
        p = np.array(p, dtype=np.float64)
        n = np.stack([(p[:, 0] - K[0, 2]) / K[0, 0], (p[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(p))], 1)
        d = cv2.projectPoints(n, np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
        out[name + "_px_max"] = float(np.linalg.norm(d - p, axis=1).max())
    return out


def stereo(views, key_a, key_b, K_a, D_a, K_b, D_b, size, min_common=6):
    obj, pa, pb = [], [], []
    for v in views:
        if key_a not in v or key_b not in v:
            continue
        ia, oa, ma = v[key_a]
        ib, _ob, mb = v[key_b]
        common, ja, jb = np.intersect1d(ia, ib, return_indices=True)
        if len(common) >= min_common:
            obj.append(oa[ja]); pa.append(ma[ja]); pb.append(mb[jb])
    if len(obj) < 3:
        return None
    out = cv2.stereoCalibrate(obj, pa, pb, K_a.copy(), D_a.copy(), K_b.copy(), D_b.copy(), size,
                              flags=cv2.CALIB_FIX_INTRINSIC)
    return {"views": len(obj), "rms_px": float(out[0]), "R": np.asarray(out[5]), "t_m": np.asarray(out[6]).reshape(3)}


def compare_extrinsics(est, factory):
    Rf, tf = np.array(factory["R"]), np.array(factory["t_m"])
    return {"views": est["views"], "rms_px": est["rms_px"],
            "R": est["R"].tolist(), "t_m": est["t_m"].tolist(),
            "factory_t_m": tf.tolist(),
            "rotation_difference_deg": rot_angle_deg(est["R"] @ Rf.T),
            "translation_difference_mm": ((est["t_m"] - tf) * 1000).tolist(),
            "translation_difference_norm_mm": float(np.linalg.norm(est["t_m"] - tf) * 1000)}


def sample_depth(depth, u, v, win=2):
    """Median of the valid depth in a (2*win+1)^2 window; 0 if none."""
    h, w = depth.shape
    ui, vi = int(round(u)), int(round(v))
    if not (win <= ui < w - win and win <= vi < h - win):
        return 0.0
    patch = depth[vi - win:vi + win + 1, ui - win:ui + win + 1]
    patch = patch[patch > 0]
    return float(np.median(patch)) if patch.size >= 5 else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--views", required=True, type=Path)
    ap.add_argument("--min-corners", type=int, default=6)
    ap.add_argument("--square-length", type=float, default=None,
                    help="override the board square size (m) recorded at capture, e.g. after measuring it")
    ap.add_argument("--working-distance", type=float, default=0.45, help="m, for the 'what it costs' numbers")
    ap.add_argument("--out", type=Path, default=None, help="default: <views>/../charuco_result.json")
    args = ap.parse_args()

    meta = json.loads((args.views / "meta.json").read_text())
    spec = dict(meta["board"])
    if args.square_length:
        spec["marker_length"] *= args.square_length / spec["square_length"]
        spec["square_length"] = args.square_length
    board, detector = make_board(spec)
    scale = meta["depth_scale_m_per_unit"]
    Kc_f, Kl_f, Kr_f, Kd_f = (K_of(meta["intrinsics"][k]) for k in ("color", "ir_left", "ir_right", "depth"))
    Z5 = np.zeros(5)
    size = (meta["intrinsics"]["color"]["width"], meta["intrinsics"]["color"]["height"])

    views = []
    for mv in meta["views"]:
        n = mv["index"]
        v = {"index": n}
        for key, stem in (("color", "color"), ("irl", "irl"), ("irr", "irr")):
            img = cv2.imread(str(args.views / f"{stem}_{n:03d}.png"), cv2.IMREAD_GRAYSCALE)
            if img is not None:
                det = detect(img, board, detector, args.min_corners)
                if det is not None:
                    v[key] = det
        d = cv2.imread(str(args.views / f"depth_{n:03d}.png"), cv2.IMREAD_UNCHANGED)
        if d is not None:
            v["depth"] = d
        views.append(v)
    n_color = sum("color" in v for v in views)
    print(f"{len(views)} views: board found in colour {n_color}, left IR {sum('irl' in v for v in views)}, "
          f"right IR {sum('irr' in v for v in views)}")
    if n_color < 8:
        raise SystemExit("need at least 8 colour views with the board (30+ recommended)")

    result = {"device": meta["device"], "board": spec, "views": len(views), "warnings": []}

    # ---- data quality ---------------------------------------------------------------
    cover = np.zeros((GRID[1], GRID[0]), int)
    for v in views:
        if "color" in v:
            for (u, w_) in v["color"][2]:
                cover[min(int(w_ / size[1] * GRID[1]), GRID[1] - 1), min(int(u / size[0] * GRID[0]), GRID[0] - 1)] += 1
    _res_f, poses_f = pnp_residuals(views, "color", Kc_f, Z5)
    tilts = [float(np.degrees(np.arccos(abs(R[2, 2])))) for R, _ in poses_f.values()]
    dists = [float(t[2]) for _, t in poses_f.values()]
    result["data"] = {"color_views": n_color, "corners": int(cover.sum()),
                      "coverage_fraction": float((cover > 0).mean()), "coverage_grid": cover.tolist(),
                      "tilt_deg_min_median_max": [min(tilts), float(np.median(tilts)), max(tilts)],
                      "distance_m_min_max": [min(dists), max(dists)]}
    if n_color < 25:
        result["warnings"].append(f"only {n_color} colour views - 30+ recommended; uncertainties will be large")
    if (cover > 0).mean() < 0.8:
        result["warnings"].append(f"corners reached only {100 * (cover > 0).mean():.0f}% of the image cells - "
                                  "distortion and principal point are poorly constrained outside them")
    if max(tilts) < 20:
        result["warnings"].append("all views nearly fronto-parallel - focal length is weakly constrained; add 20-40 deg tilts")

    # ---- 1. colour intrinsics ----------------------------------------------------------
    fits = {name: calibrate(views, "color", size, Kc_f, flags) for name, flags in MODELS.items()}
    chosen = next(n for n in MODELS if fits[n]["rms_px"] <= 1.03 * fits["plumb_bob"]["rms_px"])
    fit = fits[chosen]
    halves = [calibrate([v for v in views if "color" in v][i::2], "color", size, Kc_f, MODELS[chosen]) for i in (0, 1)]
    Kc, Dc = fit["K"], fit["D"]
    delta = {"fx": Kc[0, 0] - Kc_f[0, 0], "fy": Kc[1, 1] - Kc_f[1, 1], "cx": Kc[0, 2] - Kc_f[0, 2], "cy": Kc[1, 2] - Kc_f[1, 2]}
    result["color"] = {
        "factory": {"K": Kc_f.tolist(), "D": Z5.tolist(), "pnp_reprojection_rms_px": rms(_res_f)},
        "fits": {n: {"rms_px": f["rms_px"], "K": f["K"].tolist(), "D": f["D"].tolist(), "std": f["std"]}
                 for n, f in fits.items()},
        "chosen_model": chosen,
        "calibrated": {"K": Kc.tolist(), "D_k1_k2_p1_p2_k3": Dc.tolist(), "rms_px": fit["rms_px"], "std": fit["std"]},
        "calibrated_minus_factory": {k: float(x) for k, x in delta.items()},
        "calibrated_minus_factory_in_sigma": {k: float(abs(x) / fit["std"][k]) for k, x in delta.items()},
        "focal_difference_percent": float(100 * delta["fx"] / Kc_f[0, 0]),
        "split_half_difference": {"fx": float(halves[0]["K"][0, 0] - halves[1]["K"][0, 0]),
                                  "fy": float(halves[0]["K"][1, 1] - halves[1]["K"][1, 1]),
                                  "cx": float(halves[0]["K"][0, 2] - halves[1]["K"][0, 2]),
                                  "cy": float(halves[0]["K"][1, 2] - halves[1]["K"][1, 2]),
                                  "k1": float(halves[0]["D"][0] - halves[1]["D"][0])},
        "distortion_displacement": distortion_displacement(Kc, Dc, size),
        "factory_vs_calibrated_rays": ray_difference(Kc_f, Z5, Kc, Dc, size, args.working_distance),
    }

    # ---- 2. rectified IR pinhole check -----------------------------------------------
    for key, Kf, name in (("irl", Kl_f, "ir_left"), ("irr", Kr_f, "ir_right")):
        if sum(key in v for v in views) >= 8:
            res, _ = pnp_residuals(views, key, Kf, Z5)
            ir_fits = {n: calibrate(views, key, size, Kf, MODELS[n]) for n in ("pinhole", "radial_k1k2")}
            pick = "pinhole" if ir_fits["pinhole"]["rms_px"] <= 1.03 * ir_fits["radial_k1k2"]["rms_px"] else "radial_k1k2"
            f = ir_fits[pick]
            result[name] = {"factory_K": Kf.tolist(), "factory_pnp_reprojection_rms_px": rms(res),
                            "refit_model": pick, "pinhole_holds": pick == "pinhole",
                            "refit": {"rms_px": f["rms_px"], "K": f["K"].tolist(), "D": f["D"].tolist(), "std": f["std"]},
                            "refit_focal_difference_percent": float(100 * (f["K"][0, 0] - Kf[0, 0]) / Kf[0, 0]),
                            "refit_focal_difference_in_sigma": float(abs(f["K"][0, 0] - Kf[0, 0]) / f["std"]["fx"]),
                            "refit_distortion_displacement": distortion_displacement(f["K"], f["D"], size)}

    # ---- 3. extrinsics ---------------------------------------------------------------
    ext = {}
    for label, Ka, Da in (("with_factory_color_intrinsics", Kc_f, Z5), ("with_calibrated_color_intrinsics", Kc, Dc)):
        s = stereo(views, "irl", "color", Kl_f, Z5, Ka, Da, size)
        if s:
            ext.setdefault("ir_left_to_color", {})[label] = compare_extrinsics(s, meta["extrinsics"]["ir_left_to_color"])
    s = stereo(views, "irl", "irr", Kl_f, Z5, Kr_f, Z5, size)
    if s:
        ext["ir_left_to_ir_right"] = compare_extrinsics(s, meta["extrinsics"]["ir_left_to_ir_right"])
        ext["ir_left_to_ir_right"]["baseline_mm_measured_vs_factory"] = [
            float(np.linalg.norm(s["t_m"]) * 1000),
            float(np.linalg.norm(meta["extrinsics"]["ir_left_to_ir_right"]["t_m"]) * 1000)]
    result["extrinsics"] = ext

    # ---- 4. depth accuracy and RGB-D registration -------------------------------------
    _r, poses_l = pnp_residuals(views, "irl", Kl_f, Z5)
    sx, sy, sq = spec["squares_x"], spec["squares_y"], spec["square_length"]
    gx, gy = np.meshgrid(np.linspace(0.15 * sq, sx * sq - 0.15 * sq, 21), np.linspace(0.15 * sq, sy * sq - 0.15 * sq, 21))
    board_pts = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1)
    per_view, reg = [], {"factory": [], "calibrated": []}
    Rf, tf = np.array(meta["extrinsics"]["depth_to_color"]["R"]), np.array(meta["extrinsics"]["depth_to_color"]["t_m"])
    e_cal = ext.get("ir_left_to_color", {}).get("with_calibrated_color_intrinsics")
    for v in views:
        if "depth" not in v or v["index"] not in poses_l:
            continue
        R, t = poses_l[v["index"]]
        cam = board_pts @ R.T + t
        uv = cam[:, :2] / cam[:, 2:3] * [Kl_f[0, 0], Kl_f[1, 1]] + [Kl_f[0, 2], Kl_f[1, 2]]
        z = np.array([sample_depth(v["depth"], u, w_) for u, w_ in uv]) * scale
        ok = z > 0
        if ok.sum() >= 50:
            err = (z[ok] - cam[ok, 2]) * 1000
            pts = np.stack([(uv[ok, 0] - Kd_f[0, 2]) / Kd_f[0, 0] * z[ok], (uv[ok, 1] - Kd_f[1, 2]) / Kd_f[1, 1] * z[ok], z[ok]], 1)
            c = pts.mean(0)
            _, sv, vt = np.linalg.svd(pts - c, full_matrices=False)
            per_view.append({"view": v["index"], "distance_m": float(np.median(cam[ok, 2])),
                             "depth_minus_board_mm_median": float(np.median(err)),
                             "depth_minus_board_percent": float(100 * np.median(err) / 1000 / np.median(cam[ok, 2])),
                             "board_plane_rms_mm": float(sv[2] / np.sqrt(len(pts)) * 1000),
                             "plane_normal_vs_board_deg": float(np.degrees(np.arccos(np.clip(abs(vt[2] @ R[:, 2]), 0, 1)))),
                             "valid_fraction": float(ok.mean())})
        if "color" in v:
            il, _ol, ml = v["irl"]
            ic, _oc, mc = v["color"]
            _c, jl, jc = np.intersect1d(il, ic, return_indices=True)
            for (u, w_), target in zip(ml[jl], mc[jc]):
                zc = sample_depth(v["depth"], u, w_) * scale
                if zc <= 0:
                    continue
                p = np.array([(u - Kd_f[0, 2]) / Kd_f[0, 0] * zc, (w_ - Kd_f[1, 2]) / Kd_f[1, 1] * zc, zc])
                for name, (Re, te, Kp, Dp) in {
                    "factory": (Rf, tf, Kc_f, Z5),
                    # re-fitted K and re-fitted extrinsics only ever as a pair: principal point and rotation trade off
                    "calibrated": ((np.array(e_cal["R"]), np.array(e_cal["t_m"]), Kc, Dc) if e_cal else (None,) * 4),
                }.items():
                    if Re is None:
                        continue
                    q = cv2.projectPoints((Re @ p + te).reshape(1, 3), np.zeros(3), np.zeros(3), Kp, Dp)[0].reshape(2)
                    reg[name].append(q - target)
    if per_view:
        e = np.array([p["depth_minus_board_mm_median"] for p in per_view])
        pc = np.array([p["depth_minus_board_percent"] for p in per_view])
        dd = np.array([p["distance_m"] for p in per_view])
        slope = np.polyfit(dd, e, 1) if len(dd) >= 4 and np.ptp(dd) > 0.05 else [float("nan"), float("nan")]
        result["depth"] = {
            "note": "depth minus the board's distance from PnP in the left IR image (factory IR intrinsics, "
                    "board size as given). Positive = depth reads too far. A board-size error of x% shows up as x% here.",
            "views": len(per_view),
            "error_mm_median_min_max": [float(np.median(e)), float(e.min()), float(e.max())],
            "error_percent_median": float(np.median(pc)),
            "error_mm_per_m_slope_and_offset": [float(slope[0]), float(slope[1])],
            "board_plane_rms_mm_median": float(np.median([p["board_plane_rms_mm"] for p in per_view])),
            "plane_normal_vs_board_deg_median": float(np.median([p["plane_normal_vs_board_deg"] for p in per_view])),
            "per_view": per_view}
    result["rgbd_registration"] = {
        "note": "left-IR corner + its depth -> 3D -> colour pixel, minus where the corner really is in colour. "
                "'factory' is exactly what rs.align / the camera node deliver; 'calibrated' uses the re-fitted "
                "colour K, D together with the re-fitted depth->colour extrinsics.",
        **{name: {"points": len(r), "rms_px": rms(r), "mean_px": np.mean(r, axis=0).tolist(),
                  "rms_mm_at_working_distance": rms(r) / Kc_f[0, 0] * args.working_distance * 1000}
           for name, r in reg.items() if r}}

    out = args.out or (args.views.parent / "charuco_result.json")
    out.write_text(json.dumps(result, indent=1))
    cal_out = out.with_name("color_calibrated.json")
    cal_out.write_text(json.dumps({
        "device": meta["device"], "image_size": list(size), "model": chosen, "distortion_model": "plumb_bob",
        "K": Kc.tolist(), "D": Dc.tolist(), "cam_K": Kc.reshape(-1).tolist(),
        "rms_px": fit["rms_px"], "std": fit["std"], "views": n_color,
        "factory_K": Kc_f.tolist(), "board": spec,
        "ir_left_to_color": e_cal and {"R": e_cal["R"], "t_m": e_cal["t_m"]}}, indent=1))

    # ---- summary ---------------------------------------------------------------------
    c = result["color"]
    print(f"\n== data: {n_color} views, coverage {100 * result['data']['coverage_fraction']:.0f}% of cells, "
          f"tilt up to {max(tilts):.0f} deg, {min(dists):.2f}-{max(dists):.2f} m")
    for w_ in result["warnings"]:
        print("   WARNING:", w_)
    print("== 1. colour intrinsics")
    print(f"   factory K + zero distortion : per-view PnP rms {c['factory']['pnp_reprojection_rms_px']:.3f} px")
    for n, f in fits.items():
        print(f"   fit {n:<12}: rms {f['rms_px']:.3f} px  fx {f['K'][0, 0]:.2f} fy {f['K'][1, 1]:.2f} "
              f"cx {f['K'][0, 2]:.2f} cy {f['K'][1, 2]:.2f}  D {np.round(f['D'], 4).tolist()}")
    print(f"   chosen: {chosen}   (factory fx {Kc_f[0, 0]:.2f} fy {Kc_f[1, 1]:.2f} cx {Kc_f[0, 2]:.2f} cy {Kc_f[1, 2]:.2f})")
    print("   calibrated - factory: " + "  ".join(
        f"{k} {delta[k]:+.2f} px ({c['calibrated_minus_factory_in_sigma'][k]:.1f} sigma)" for k in delta)
        + f"   focal {c['focal_difference_percent']:+.3f}%")
    print(f"   split-half repeatability: {({k: round(x, 3) for k, x in c['split_half_difference'].items()})}")
    print(f"   distortion moves pixels by up to {c['distortion_displacement']['corner_px_max']:.2f} px at the corners, "
          f"{c['distortion_displacement']['edge_mid_px_max']:.2f} px at the edge midpoints")
    r = c["factory_vs_calibrated_rays"]
    print(f"   factory vs calibrated ray direction at {r['at_distance_m']} m: median/max {r['raw_mm_median_max'][0]:.2f}/"
          f"{r['raw_mm_median_max'][1]:.2f} mm raw, {r['after_common_rotation_mm_median_max'][0]:.2f}/"
          f"{r['after_common_rotation_mm_median_max'][1]:.2f} mm after a common rotation")
    for name in ("ir_left", "ir_right"):
        if name in result:
            i = result[name]
            print(f"== 2. {name}: factory pinhole PnP rms {i['factory_pnp_reprojection_rms_px']:.3f} px; "
                  + ("a free re-fit finds no distortion worth modelling" if i["pinhole_holds"] else
                     f"re-fit wants distortion: up to {i['refit_distortion_displacement']['corner_px_max']:.2f} px at corners")
                  + f"; re-fit focal {i['refit_focal_difference_percent']:+.3f}% ({i['refit_focal_difference_in_sigma']:.1f} sigma)")
    print("== 3. extrinsics")
    for label, e in ext.get("ir_left_to_color", {}).items():
        print(f"   depth->colour {label}: rotation off by {e['rotation_difference_deg']:.3f} deg, translation off by "
              f"{np.round(e['translation_difference_mm'], 2).tolist()} mm  (stereo rms {e['rms_px']:.3f} px)")
    if "ir_left_to_ir_right" in ext:
        b = ext["ir_left_to_ir_right"]["baseline_mm_measured_vs_factory"]
        print(f"   stereo baseline: measured {b[0]:.3f} mm vs factory {b[1]:.3f} mm")
    if "depth" in result:
        d = result["depth"]
        print(f"== 4. depth vs board ({d['views']} views): median {d['error_mm_median_min_max'][0]:+.2f} mm "
              f"({d['error_percent_median']:+.2f}%), range {d['error_mm_median_min_max'][1]:+.2f}..{d['error_mm_median_min_max'][2]:+.2f} mm; "
              f"board plane rms {d['board_plane_rms_mm_median']:.2f} mm, tilt off by {d['plane_normal_vs_board_deg_median']:.2f} deg")
    for name, s in result["rgbd_registration"].items():
        if isinstance(s, dict):
            print(f"   RGB-D registration [{name}]: rms {s['rms_px']:.2f} px (= {s['rms_mm_at_working_distance']:.2f} mm at "
                  f"{args.working_distance} m), mean offset {np.round(s['mean_px'], 2).tolist()} px")
    print(f"\nwrote {out}\nwrote {cal_out}")


if __name__ == "__main__":
    main()
