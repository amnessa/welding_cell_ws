#!/usr/bin/env python3
"""Which colour-camera model holds on views it was not fitted to?

Two capture sets of the same board. Each candidate model is fitted on one set and judged on
the other (per-view PnP residual), then on both; and it is judged downstream on the clean
set: left-IR corner + its depth -> 3D -> colour pixel through the FACTORY extrinsics,
against where the corner is in the colour image (what rs.align hands the pipeline).

    python compare_color_models.py ../d435_<serial>/charuco_6x5 ../d435_<serial>/charuco_6x5_b
"""
import json, sys
from pathlib import Path
import cv2, numpy as np
from charuco_common import detect, make_board

def K_of(i): return np.array([[i["fx"], 0, i["ppx"]], [0, i["fy"], i["ppy"]], [0, 0, 1.0]])

def load(folder):
    folder = Path(folder); meta = json.loads((folder / "meta.json").read_text())
    board, det = make_board(meta["board"]); views = []
    for v in meta["views"]:
        i = v["index"]; out = {"index": i}
        for key, stem in (("color", "color"), ("irl", "irl")):
            img = cv2.imread(str(folder / f"{stem}_{i:03d}.png"), cv2.IMREAD_GRAYSCALE)
            out[key] = None if img is None else detect(img, board, det, 6)
        out["depth"] = cv2.imread(str(folder / f"depth_{i:03d}.png"), cv2.IMREAD_UNCHANGED)
        if out["color"] is not None: views.append(out)
    return meta, views

FIX_K = cv2.CALIB_FIX_FOCAL_LENGTH | cv2.CALIB_FIX_PRINCIPAL_POINT
MODELS = {   # name -> flags
    "factory K, k1 k2":        FIX_K | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
    "factory K, k1 k2 k3":     FIX_K | cv2.CALIB_ZERO_TANGENT_DIST,
    "free K, k1 k2":           cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
    "free K, k1 k2 k3":        cv2.CALIB_ZERO_TANGENT_DIST,
    "free K, k1 k2 p1 p2 k3":  0,
}

def fit(views, K0, flags, size):
    obj = [v["color"][1] for v in views]; img = [v["color"][2] for v in views]
    rms, K, D, _, _ = cv2.calibrateCamera(obj, img, size, K0.copy(), np.zeros(5), flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS)
    return K, D.ravel()[:5], rms

def pnp_rms(views, K, D):
    e = []
    for v in views:
        _, obj, img = v["color"]
        ok, rv, tv = cv2.solvePnP(obj, img, K, D)
        p, _ = cv2.projectPoints(obj, rv, tv, K, D); e.append(((p.reshape(-1, 2) - img) ** 2).sum(1))
    return float(np.sqrt(np.concatenate(e).mean()))

def registration(views, meta, K, D):
    Ki = K_of(meta["intrinsics"]["ir_left"]); E = meta["extrinsics"]["ir_left_to_color"]
    R = np.array(E["R"]).reshape(3, 3); t = np.array(E["t_m"]).reshape(3); scale = meta["depth_scale_m_per_unit"]
    err = []
    for v in views:
        if v["irl"] is None or v["depth"] is None: continue
        idc, _, pc = v["color"]; idi, _, pi = v["irl"]
        common, ia, ib = np.intersect1d(idc, idi, return_indices=True)
        for a, b in zip(ia, ib):
            u, w = pi[b]; win = v["depth"][int(round(w)) - 2:int(round(w)) + 3, int(round(u)) - 2:int(round(u)) + 3].astype(float)
            win = win[win > 0]
            if win.size < 13: continue
            z = np.median(win) * scale
            P = R @ (z * np.linalg.inv(Ki) @ np.array([u, w, 1.0])) + t
            q, _ = cv2.projectPoints(P.reshape(1, 3), np.zeros(3), np.zeros(3), K, D)
            err.append(q.ravel() - pc[a])
    err = np.array(err)
    return float(np.sqrt((err ** 2).sum(1).mean())), err.mean(0), len(err)

def main():
    metaA, A = load(sys.argv[1]); metaB, B = load(sys.argv[2])
    size = (metaA["intrinsics"]["color"]["width"], metaA["intrinsics"]["color"]["height"])
    Kf = K_of(metaA["intrinsics"]["color"]); Z = np.zeros(5)
    print(f"set A {len(A)} views, set B {len(B)} views; factory fx {Kf[0,0]:.2f} fy {Kf[1,1]:.2f} cx {Kf[0,2]:.2f} cy {Kf[1,2]:.2f}")
    r, m, n = registration(B, metaB, Kf, Z)
    print(f"\n{'model':26s} {'fit on':7s} {'own':>6s} {'other':>6s}   fx      fy      cx      cy      k1      k2      p1      p2      k3    | registration on B")
    print(f"{'factory, no distortion':26s} {'-':7s} {pnp_rms(A,Kf,Z):6.3f} {pnp_rms(B,Kf,Z):6.3f}   {Kf[0,0]:.1f}  {Kf[1,1]:.1f}  {Kf[0,2]:.1f}  {Kf[1,2]:.1f}                                           | {r:.2f} px, mean {np.round(m,2).tolist()}, {n} pts")
    out = {}
    for name, flags in MODELS.items():
        for tag, tr, te in (("A", A, B), ("B", B, A), ("A+B", A + B, None)):
            K, D, rms = fit(tr, Kf, flags, size)
            other = "" if te is None else f"{pnp_rms(te, K, D):6.3f}"
            r, m, n = registration(B, metaB, K, D)
            print(f"{name:26s} {tag:7s} {pnp_rms(tr,K,D):6.3f} {other:>6s}   {K[0,0]:.1f}  {K[1,1]:.1f}  {K[0,2]:.1f}  {K[1,2]:.1f}  " + "  ".join(f"{x:+.3f}" for x in D) + f" | {r:.2f} px, mean {np.round(m,2).tolist()}")
            out[f"{name} | {tag}"] = {"K": K.tolist(), "D": D.tolist(), "registration_rms_px": r}
    if len(sys.argv) > 3: Path(sys.argv[3]).write_text(json.dumps(out, indent=1))

if __name__ == "__main__":
    main()
