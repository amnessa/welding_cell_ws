#!/usr/bin/env python3
"""Hand-eye calibration in the LEFT INFRARED image (eye-in-hand, board fixed on the table).

Why not the colour image (notes/accuracy_chain_log.md, 2026-11-26): the colour lens has
distortion the factory calibration stores as zero, so the board's position solved in the
colour image scatters by 3 mm from view to view. The left infrared camera is a true pinhole
(0.19 px with the factory values), depth is the same pixel grid, and the board's distance in
it agrees with depth to 0.1 %. So the hand-eye is solved there, and the colour frame the
pipeline uses follows through the camera's own depth-to-colour values, the step `rs.align`
takes: the clouds and the hand-eye then share one frame.

The flange pose comes from the JOINTS through the calibrated kinematics
(config/ur5e_calibration.yaml), the chain every node uses, and not from the pendant's TCP
pose: no TCP offset can leak into the result (2026-09-25: a file 129 mm off for that reason).

Capture (needs a display; the projector is switched off and restored on exit):
    python handeye_ir.py --board 6x5
        move the robot, LET GO, wait: a view is taken by itself when the image has not
        drifted for half a second, the joints are still, and the view is new.
        SPACE capture   a toggle auto   u undo last   q solve   ESC abort
Solve saved views again (e.g. after measuring the board again):
    python handeye_ir.py --solve notebooks/handeye_ir_<stamp> [--square-length 0.0349]

Nothing is written to the camera, and notebooks/T_tcp_to_cam.npy is NOT touched: the result
goes to its own folder as a candidate, to be checked against the table before it is adopted.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

SCRIPT = Path(__file__).resolve()
PKG = SCRIPT.parents[2]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(SCRIPT.parent))
BOARDS_FILE = next((p / "camera_calibration" / "boards" / "boards.json" for p in SCRIPT.parents
                    if (p / "camera_calibration" / "boards" / "boards.json").is_file()), None)
BOARD_KEYS = ("squares_x", "squares_y", "square_length", "marker_length", "dictionary", "legacy_pattern")
KINEMATICS = PKG / "config" / "ur5e_calibration.yaml"


# ---------------------------------------------------------------- geometry (pure) ------
def T_of(R, t) -> np.ndarray:
    M = np.eye(4); M[:3, :3] = np.asarray(R, float).reshape(3, 3); M[:3, 3] = np.asarray(t, float).reshape(3)
    return M


def rt_to_T(p) -> np.ndarray:
    return T_of(cv2.Rodrigues(np.asarray(p[:3], float).reshape(3, 1))[0], p[3:])


def T_to_rt(M) -> np.ndarray:
    return np.r_[cv2.Rodrigues(M[:3, :3])[0].ravel(), M[:3, 3]]


def angle_deg(R) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def refine(X0, T_bt, objs, imgs, K):
    """Hand-eye by reprojection: the camera in tool0 (`X`) and the board in base are moved
    until every detected corner of every view is predicted in the image. Unknowns 12;
    residuals in pixels. Returns (X, T_base_board, rms_px, per-view rms)."""
    from scipy.optimize import least_squares
    T_tb = [np.linalg.inv(M) for M in T_bt]
    # the board in base, from the first guess: the chordal mean over the views
    Bs = []
    for M, o, p in zip(T_bt, objs, imgs):
        ok, rv, tv = cv2.solvePnP(o, p, K, None)
        Bs.append(M @ X0 @ T_of(cv2.Rodrigues(rv)[0], tv))
    U, _, Vt = np.linalg.svd(sum(B[:3, :3] for B in Bs))
    B0 = T_of(U @ Vt, np.mean([B[:3, 3] for B in Bs], axis=0))
    sizes = [len(o) for o in objs]

    def res(x):
        Xi = np.linalg.inv(rt_to_T(x[:6])); B = rt_to_T(x[6:])
        out = []
        for M, o, p in zip(T_tb, objs, imgs):
            C = Xi @ M @ B                                  # camera <- board
            q, _ = cv2.projectPoints(o, cv2.Rodrigues(C[:3, :3])[0], C[:3, 3], K, None)
            out.append((q.reshape(-1, 2) - p).ravel())
        return np.concatenate(out)

    sol = least_squares(res, np.r_[T_to_rt(X0), T_to_rt(B0)], method="lm", x_scale="jac")
    r = sol.fun.reshape(-1, 2)
    per_view, k = [], 0
    for n in sizes:
        per_view.append(float(np.sqrt((r[k:k + n] ** 2).sum(1).mean()))); k += n
    return rt_to_T(sol.x[:6]), rt_to_T(sol.x[6:]), float(np.sqrt((r ** 2).sum(1).mean())), per_view


def solve(T_bt, objs, imgs, K):
    """`T_bt`: base_link <- tool0 per view; `objs`/`imgs`: the board's corners (m) and their
    pixels per view; `K`: the infrared camera's pinhole matrix. Returns a dict with
    `X` = tool0 <- infrared camera, the board in base, and how well the views agree."""
    from resolve_handeye import park_martin, residual
    Rb, tb = [], []
    for o, p in zip(objs, imgs):
        ok, rv, tv = cv2.solvePnP(o, p, K, None)
        Rb.append(cv2.Rodrigues(rv)[0]); tb.append(tv.ravel())
    Rg = np.stack([M[:3, :3] for M in T_bt]); tg = np.stack([M[:3, 3] for M in T_bt])
    Rb, tb = np.stack(Rb), np.stack(tb)
    X_pm = park_martin(Rg, tg, Rb, tb)
    X, B, rms, per_view = refine(X_pm, T_bt, objs, imgs, K)
    std_mm, range_mm, rot_rms, _ = residual(X, Rg, tg, Rb, tb)
    return {"X": X, "X_park_martin": X_pm, "board_in_base": B, "rms_px": rms, "per_view_rms_px": per_view,
            "board_spread_std_mm": std_mm, "board_spread_range_mm": range_mm, "board_rotation_rms_deg": rot_rms}


def jackknife(T_bt, objs, imgs, K, X):
    """How far the camera's solved position moves when one view is left out: the spread,
    scaled to a standard error (mm per axis, deg)."""
    n = len(T_bt); dt, da = [], []
    for k in range(n):
        keep = [i for i in range(n) if i != k]
        Xk, *_ = refine(X, [T_bt[i] for i in keep], [objs[i] for i in keep], [imgs[i] for i in keep], K)
        dt.append((Xk[:3, 3] - X[:3, 3]) * 1000); da.append(angle_deg(Xk[:3, :3].T @ X[:3, :3]))
    # jackknife: se^2 = (n - 1) / n * sum of squared deviations = (n - 1) * variance
    return np.sqrt(n - 1) * np.array(dt).std(0), float(np.sqrt(n - 1) * np.sqrt(np.mean(np.square(da))))


def to_color(X_ir, R_ir_to_color, t_ir_to_color) -> np.ndarray:
    """tool0 <- colour camera, from tool0 <- infrared camera and the camera's own
    infrared-to-colour values (p_colour = R p_ir + t), as `rs.align` uses them."""
    return X_ir @ np.linalg.inv(T_of(R_ir_to_color, t_ir_to_color))


def view_spread_deg(T_bt) -> float:
    """The largest angle between two views' VIEWING DIRECTIONS (the tool's z axis, which the
    camera looks along). A hand-eye needs the camera tilted about two axes, 40 degrees and
    up; turning it about its own axis does not count. With 13 degrees of tilt the simulated
    cell of test_handeye_ir.py loses the camera's direction thirty-fold (0.23 against
    0.007 deg), which is 1.8 mm at 0.45 m."""
    z = [M[:3, 2] for M in T_bt]
    return max((float(np.degrees(np.arccos(np.clip(a @ b, -1, 1)))) for i, a in enumerate(z) for b in z[i + 1:]),
               default=0.0)


# ---------------------------------------------------------------- board ----------------
def add_board_args(ap) -> None:
    ap.add_argument("--board", default=None, help="a measured board from camera_calibration/boards/boards.json")
    ap.add_argument("--squares-x", type=int, default=None)
    ap.add_argument("--squares-y", type=int, default=None)
    ap.add_argument("--square-length", type=float, default=None, help="metres, MEASURED; overrides --board")
    ap.add_argument("--marker-length", type=float, default=None)
    ap.add_argument("--dictionary", default=None)
    ap.add_argument("--legacy-pattern", action=argparse.BooleanOptionalAction, default=None)


def board_spec(args, base: dict | None = None) -> dict:
    spec = dict(base or {})
    if not spec:
        if BOARDS_FILE is None:
            raise SystemExit("camera_calibration/boards/boards.json not found: give every board flag")
        doc = json.loads(BOARDS_FILE.read_text()); name = args.board or doc["default"]
        if name not in doc["boards"]:
            raise SystemExit(f"unknown board '{name}': {BOARDS_FILE} has {', '.join(doc['boards'])}")
        spec = {k: doc["boards"][name][k] for k in BOARD_KEYS}; spec["name"] = name
    for k in BOARD_KEYS:
        if getattr(args, k, None) is not None:
            if k == "square_length" and "marker_length" in spec and args.marker_length is None:
                spec["marker_length"] *= args.square_length / spec["square_length"]
            spec[k] = getattr(args, k)
    spec["legacy_pattern"] = bool(spec["legacy_pattern"])
    return spec


def make_board(spec):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec["dictionary"]))
    board = cv2.aruco.CharucoBoard((spec["squares_x"], spec["squares_y"]), spec["square_length"],
                                   spec["marker_length"], d)
    board.setLegacyPattern(spec["legacy_pattern"])
    return board, cv2.aruco.CharucoDetector(board)


def shift_px(a, b, min_common) -> float:
    """The largest move of a corner between two detections `(ids, object points, pixels)`,
    over the corners both hold; inf when they share fewer than `min_common`."""
    common, ia, ib = np.intersect1d(a[0], b[0], return_indices=True)
    if len(common) < min_common:
        return float("inf")
    return float(np.abs(a[2][ia] - b[2][ib]).max())


def detect(gray, board, detector, min_corners):
    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) < min_corners:
        return None
    obj, img = board.matchImagePoints(corners, ids)
    if obj is None or len(obj) < min_corners:
        return None
    return (np.asarray(ids).reshape(-1).astype(int), np.asarray(obj, np.float32).reshape(-1, 3),
            np.asarray(img, np.float32).reshape(-1, 2))


# ---------------------------------------------------------------- solve + report -------
def solve_folder(folder: Path, args) -> int:
    from admittance_control.kinematics import ur5e_fk, use_kinematics
    meta = json.loads((folder / "samples.json").read_text())
    spec = board_spec(args, meta["board"])
    board, detector = make_board(spec)
    print(use_kinematics(str(KINEMATICS)))
    K = np.array(meta["ir_left_K"], float)
    T_bt, objs, imgs, used = [], [], [], []
    for s in meta["samples"]:
        gray = cv2.imread(str(folder / s["image"]), cv2.IMREAD_GRAYSCALE)
        det = None if gray is None else detect(gray, board, detector, args.min_corners)
        if det is None:
            print(f"view {s['index']}: board not found again, left out"); continue
        T_bt.append(ur5e_fk(np.asarray(s["q"], float))); objs.append(det[1]); imgs.append(det[2]); used.append(s["index"])
    if len(T_bt) < 6:
        raise SystemExit(f"only {len(T_bt)} usable views: a hand-eye needs at least 6, better 20-30")
    spread = view_spread_deg(T_bt)
    r = solve(T_bt, objs, imgs, K)
    X = r["X"]
    se_mm, se_deg = jackknife(T_bt, objs, imgs, K, X)
    E = meta["ir_left_to_color"]
    X_color = to_color(X, np.array(E["R"]).reshape(3, 3), np.array(E["t_m"]))
    dist = [float(np.linalg.norm((np.linalg.inv(X) @ np.linalg.inv(M) @ r["board_in_base"])[:3, 3])) for M in T_bt]
    worst = int(np.argmax(r["per_view_rms_px"]))

    print(f"\n{len(T_bt)} views, board {spec['squares_x']}x{spec['squares_y']} at {spec['square_length'] * 1000:.2f} mm, "
          f"{min(dist):.2f}-{max(dist):.2f} m, viewing directions up to {spread:.0f} deg apart")
    if spread < 40:
        print("  WARNING: under 40 deg between viewing directions: the camera's direction is poorly "
              "determined. Tilt the camera more, in two directions.")
    print(f"fit: {r['rms_px']:.3f} px over all corners (worst view {used[worst]}: {r['per_view_rms_px'][worst]:.2f} px)")
    print(f"board in base, seen through the result: std {np.round(r['board_spread_std_mm'], 2).tolist()} mm, "
          f"rotation {r['board_rotation_rms_deg']:.2f} deg")
    print(f"uncertainty (leave one view out): {np.round(se_mm, 2).tolist()} mm, {se_deg:.3f} deg")
    print(f"infrared camera in tool0: {np.round(X[:3, 3] * 1000, 2).tolist()} mm, optical axis {np.round(X[:3, 2], 4).tolist()}")
    print(f"colour camera in tool0:   {np.round(X_color[:3, 3] * 1000, 2).tolist()} mm, optical axis {np.round(X_color[:3, 2], 4).tolist()}")
    current = PKG / "notebooks" / "T_tcp_to_cam.npy"
    report = {"written": time.strftime("%Y-%m-%d %H:%M:%S"), "views": used, "board": spec, "kinematics": str(KINEMATICS),
              "method": "reprojection refinement from Park-Martin, left infrared image, flange from joints",
              "rms_px": r["rms_px"], "per_view_rms_px": r["per_view_rms_px"], "viewing_direction_spread_deg": spread,
              "board_in_base_std_mm": np.asarray(r["board_spread_std_mm"]).tolist(),
              "board_rotation_rms_deg": r["board_rotation_rms_deg"],
              "jackknife_se_mm": np.asarray(se_mm).tolist(), "jackknife_se_deg": se_deg,
              "T_tool0_ir_left": X.tolist(), "T_tool0_color": X_color.tolist(),
              "board_in_base": r["board_in_base"].tolist(), "frame": "tool0"}
    if current.is_file():
        old = np.load(current)
        d = (X_color[:3, 3] - old[:3, 3]) * 1000
        d_cam = old[:3, :3].T @ (X_color[:3, 3] - old[:3, 3]) * 1000
        ang = angle_deg(old[:3, :3].T @ X_color[:3, :3])
        print(f"against the extrinsic in use: camera moves by {np.round(d_cam, 2).tolist()} mm in its own frame "
              f"(|{np.linalg.norm(d):.2f}|), turns by {ang:.3f} deg")
        report["vs_current"] = {"file": str(current), "translation_camera_frame_mm": d_cam.tolist(), "rotation_deg": ang}
    np.save(folder / "T_tool0_to_ir_left.npy", X)
    np.save(folder / "T_tcp_to_cam_candidate.npy", X_color)
    (folder / "result.json").write_text(json.dumps(report, indent=1))
    print(f"\nwrote {folder / 'result.json'}\n      {folder / 'T_tcp_to_cam_candidate.npy'}  (colour frame, tool0; a CANDIDATE: "
          f"notebooks/T_tcp_to_cam.npy is unchanged)")
    return 0


# ---------------------------------------------------------------- capture --------------
def capture(args) -> int:
    import pyrealsense2 as rs
    from rtde_receive import RTDEReceiveInterface
    spec = board_spec(args)
    board, detector = make_board(spec)
    print(f"board '{spec.get('name', 'custom')}': {spec['squares_x']}x{spec['squares_y']}, square "
          f"{spec['square_length'] * 1000:.2f} mm, marker {spec['marker_length'] * 1000:.2f} mm")
    out = args.out or PKG / "notebooks" / f"handeye_ir_{time.strftime('%Y%m%d-%H%M%S')}"
    out.mkdir(parents=True, exist_ok=False)

    robot = RTDEReceiveInterface(args.robot_ip)
    if np.abs(robot.getActualQ()).max() < 1e-6:
        raise SystemExit("the robot reports all joints at zero: it is powered off or not initialised")
    cfg = rs.config()
    cfg.enable_stream(rs.stream.infrared, 1, args.width, args.height, rs.format.y8, args.fps)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    pipe = rs.pipeline(); prof = pipe.start(cfg)
    depth_sensor = prof.get_device().first_depth_sensor()
    emitter_before = depth_sensor.get_option(rs.option.emitter_enabled)
    depth_sensor.set_option(rs.option.emitter_enabled, 0)            # the dots spoil the corners
    lp = prof.get_stream(rs.stream.infrared, 1).as_video_stream_profile()
    cp = prof.get_stream(rs.stream.color).as_video_stream_profile()
    it = lp.get_intrinsics(); ex = lp.get_extrinsics_to(cp)
    if any(abs(c) > 1e-12 for c in it.coeffs):
        print("note: the infrared stream reports distortion terms; they are ignored (expected zero)")
    K = np.array([[it.fx, 0, it.ppx], [0, it.fy, it.ppy], [0, 0, 1.0]])
    meta = {"device": prof.get_device().get_info(rs.camera_info.serial_number), "board": spec,
            "image_size": [args.width, args.height], "ir_left_K": K.tolist(),
            "ir_left_to_color": {"R": np.array(ex.rotation).reshape(3, 3).T.tolist(), "t_m": list(ex.translation)},
            "robot_ip": args.robot_ip, "samples": []}
    win = "hand-eye, left infrared  [SPACE capture | a auto | u undo | q solve | ESC abort]"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.resizeWindow(win, args.width, args.height)
    from admittance_control.kinematics import ur5e_fk, use_kinematics
    print(use_kinematics(str(KINEMATICS)))
    poses, steady, ref_pts, auto, flash, note = [], 0, None, args.auto, 0.0, ""
    try:
        for _ in range(30):
            pipe.wait_for_frames()
        while True:
            fs = pipe.wait_for_frames(); f = fs.get_infrared_frame(1)
            if not f:
                continue
            gray = np.asanyarray(f.get_data()).copy()
            det = detect(gray, board, detector, args.min_corners)
            view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            qd = float(np.abs(robot.getActualQd()).max())
            status, new_view, cam_pose = "no board", False, None
            if det is not None:
                ids, obj, img = det
                for u, v in img:
                    cv2.circle(view, (int(round(u)), int(round(v))), 5, (0, 255, 0), 2)
                ok, rv, tv = cv2.solvePnP(obj, img, K, None)
                if ok:
                    cam_pose = (cv2.Rodrigues(rv)[0], tv.ravel())
                    new_view = all(np.linalg.norm(cam_pose[1] - t) > 0.04 or angle_deg(cam_pose[0].T @ R) > 8
                                   for R, t in poses)
                # still = the corners this frame shares with the start of the run have not
                # drifted (the number found flickers at rest, so the shared ones are compared)
                if ref_pts is not None and shift_px(ref_pts, det, args.min_corners) < 0.4 and qd < args.max_joint_speed:
                    steady += 1
                else:
                    steady, ref_pts = 0, det
                d = f"{cam_pose[1][2] * 1000:.0f} mm" if cam_pose else "?"
                status = (f"{len(ids)} corners  {d}  {'still' if steady >= args.steady_frames else 'moving'}  "
                          f"{'NEW view' if new_view else 'seen already'}")
            else:
                steady, ref_pts = 0, None
            T_bt = [ur5e_fk(np.asarray(s["q"])) for s in meta["samples"]]
            lines = [f"views {len(meta['samples'])}   viewing directions up to {view_spread_deg(T_bt):.0f} deg apart (want 40+)   "
                     f"auto {'ON' if auto else 'off'}", status, note]
            for k, text in enumerate(lines):
                for colour, thick in (((0, 0, 0), 4), ((0, 255, 255), 2)):
                    cv2.putText(view, text, (10, args.height - 62 + 24 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.62, colour, thick, cv2.LINE_AA)
            if time.time() - flash < 0.25:
                cv2.rectangle(view, (0, 0), (args.width - 1, args.height - 1), (255, 255, 255), 12)
            cv2.imshow(win, view)
            key = cv2.waitKey(1) & 0xFF
            want = key == ord(" ") or (auto and det is not None and new_view and steady >= args.steady_frames)
            if want and det is not None:
                # the robot's joints on both sides of ONE more image: all three must agree
                q0 = np.asarray(robot.getActualQ(), float)
                g2 = np.asanyarray(pipe.wait_for_frames().get_infrared_frame(1).get_data()).copy()
                q1 = np.asarray(robot.getActualQ(), float)
                d2 = detect(g2, board, detector, args.min_corners)
                bad = None
                moved = np.inf if d2 is None else shift_px(det, d2, args.min_corners)
                if not np.isfinite(moved):
                    bad = "board lost"
                elif moved > args.max_shift_px:
                    bad = f"image moved {moved:.1f} px"
                if bad is None and np.abs(q1 - q0).max() > args.max_joint_step:
                    bad = f"joints moved {np.degrees(np.abs(q1 - q0).max()):.3f} deg"
                if bad:
                    note = f"view rejected: {bad} - let go of the arm and wait"; print(note)
                    steady, ref_pts = 0, None
                    continue
                n = (meta["samples"][-1]["index"] + 1) if meta["samples"] else 0
                cv2.imwrite(str(out / f"irl_{n:03d}.png"), g2)
                meta["samples"].append({"index": n, "image": f"irl_{n:03d}.png", "q": ((q0 + q1) / 2).tolist(),
                                        "tcp_pose_controller": list(robot.getActualTCPPose()),
                                        "corners": int(len(d2[0])), "distance_m": float(cam_pose[1][2]) if cam_pose else None})
                (out / "samples.json").write_text(json.dumps(meta, indent=1))
                if cam_pose:
                    poses.append(cam_pose)
                note = f"view {n} saved ({len(d2[0])} corners)"; print(note)
                flash, steady, ref_pts = time.time(), 0, None
            elif key == ord("a"):
                auto = not auto
            elif key == ord("u") and meta["samples"]:
                s = meta["samples"].pop(); (out / s["image"]).unlink(missing_ok=True)
                if poses:
                    poses.pop()
                (out / "samples.json").write_text(json.dumps(meta, indent=1)); note = f"view {s['index']} removed"
            elif key == ord("q"):
                break
            elif key == 27:
                print(f"aborted; {len(meta['samples'])} views stay in {out}"); return 1
    finally:
        try:
            depth_sensor.set_option(rs.option.emitter_enabled, emitter_before)
        except Exception:                                   # noqa: BLE001
            pass
        pipe.stop(); cv2.destroyAllWindows()
        try:
            robot.disconnect()
        except Exception:                                   # noqa: BLE001
            pass
    print(f"{len(meta['samples'])} views in {out}")
    return solve_folder(out, args)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--solve", type=Path, default=None, help="solve the views saved in this folder again")
    ap.add_argument("--out", type=Path, default=None, help="default: notebooks/handeye_ir_<stamp>")
    ap.add_argument("--robot-ip", default="192.168.8.4")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--min-corners", type=int, default=10)
    ap.add_argument("--steady-frames", type=int, default=15, help="frames without drift before an automatic capture")
    ap.add_argument("--max-shift-px", type=float, default=0.5)
    ap.add_argument("--max-joint-speed", type=float, default=0.002, help="rad/s")
    ap.add_argument("--max-joint-step", type=float, default=3e-4,
                    help="rad, between the two joint readings of a view (the readings jitter by 1.2e-4 at rest)")
    ap.add_argument("--auto", action=argparse.BooleanOptionalAction, default=True)
    add_board_args(ap)
    args = ap.parse_args()
    return solve_folder(args.solve, args) if args.solve else capture(args)


if __name__ == "__main__":
    raise SystemExit(main())
