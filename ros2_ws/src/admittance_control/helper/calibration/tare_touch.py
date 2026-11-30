#!/usr/bin/env python3
"""A known camera-to-table distance from one pen touch, over RTDE: the ground truth for a
depth check or a RealSense Tare.

    # the UR ROS driver STOPPED (it holds the robot's RTDE inputs), the pendant in Remote
    # Control, the table EMPTY under the arm, the pen pointing down 3-8 cm above the spot
    python helper/calibration/tare_touch.py              # reads the robot, prints the plan, moves NOTHING
    python helper/calibration/tare_touch.py --go         # touch, rise, report
    python helper/calibration/tare_touch.py --depth      # robot untouched: what the camera reads there now

What `--go` does:

    1. the pen touches the table straight below it: a fast descent (4 mm/s) to find it, a
       release, then three slow descents (1 mm/s); contact is 1.5 N over the force at rest.
       The touched point S is the robot's TCP at that moment (the TCP that is active on the
       pendant must be the pen tip).
    2. the arm rises and puts the camera's DEPTH origin 0.500 m from S on the table's
       normal, looking along it: the image centre then looks at S, and the depth there is
       0.500 m whatever the table's tilt. The normal comes from the last
       `table_touchoff.py` run (`--plane`; the table is tilted about 2 deg to the robot's
       vertical), or is the robot's vertical with `--vertical`.
    3. it reads where the arm really stopped and prints the distance along the optical axis
       (the number for the Tare), the camera's tilt to the table and where its axis meets
       the table; all of it goes to notebooks/tare_touch.json. The control script on the
       robot is ended: the arm stays where it is.

Then, with the arm untouched: `--depth` opens the camera (nothing else may hold it), reads
the depth at the image centre and prints it against that distance. Run it BEFORE a Tare (is
one needed?) and AFTER it (did it work?). A Tare writes into the camera.

How good the distance is: the slow touches repeat to a few hundredths of a mm; what remains
is the pen tip against the robot's TCP (2026-11-27: about 0.65 mm short, `--tip-short-mm`
takes a known value out) and the hand-eye's own uncertainty along the camera axis (about
0.2-0.4 mm). At 0.5 m, 0.5 mm is 0.1 % of depth scale.

Safety: without `--go` nothing is sent to the robot (only its state is read). With it, the
plan is printed and waits for Enter. Descents stop at contact, at `--max-travel` or on any
error. ur_rtde runs a speed command in a thread ON THE CONTROLLER that keeps going when the
PC falls silent, so from the first descent on a watchdog is set there: the controller halts
the program when no command arrives for 0.1 s (this script dead, the cable out), and every
loop here sends one. The rise is a straight slow move that stops on a protective stop or a
force over 40 N. Ctrl-C stops the arm.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import warnings
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PKG = HERE.parents[1]
ROOT = PKG.parents[2]
sys.path.insert(0, str(PKG))

from admittance_control import tare_touch as tt  # noqa: E402
from admittance_control.active_tcp import load_active_tcp  # noqa: E402
from admittance_control.kinematics import ik_solve, ur5e_fk, use_kinematics  # noqa: E402

ROBOT_MODE_RUNNING, SAFETY_MODE_NORMAL = 7, 1
DT = 0.002                                   # e-Series control period


class RobotStopped(RuntimeError):
    pass


class UR:
    """The robot over ur_rtde. `control=False` only reads."""

    def __init__(self, ip: str, control: bool, acc: float = 0.1):
        from rtde_receive import RTDEReceiveInterface
        self.r = RTDEReceiveInterface(ip)
        self.c = None
        self.acc = acc
        self.watchdog = False
        self.release_force_n = 40.0
        if control:
            from rtde_control import RTDEControlInterface
            self.c = RTDEControlInterface(ip)        # uploads its script: Remote Control, no other RTDE writer

    def arm_watchdog(self) -> None:
        """From here on the controller halts its program when no command arrives for 0.1 s.
        Every loop below sends one (`_kick`); anything slow runs under `while_kicking`."""
        self.c.setWatchdog(10.0)
        self.watchdog = True

    def while_kicking(self, fn):
        """Run `fn` (which must not talk to the robot) while the watchdog is kept fed."""
        if not self.watchdog:
            return fn()
        box: dict = {}

        def run():
            try:
                box["value"] = fn()
            except BaseException as exc:             # handed to the caller below
                box["error"] = exc
        th = threading.Thread(target=run, daemon=True)
        th.start()
        while th.is_alive():
            self._kick()
            time.sleep(0.01)
        if "error" in box:
            raise box["error"]
        return box["value"]

    # ---- reading
    def tcp(self) -> np.ndarray:
        return np.array(self.r.getActualTCPPose(), float)

    def q(self) -> np.ndarray:
        return np.array(self.r.getActualQ(), float)

    def force(self) -> np.ndarray:
        return np.array(self.r.getActualTCPForce(), float)[:3]

    def check(self) -> None:
        if self.r.isProtectiveStopped():
            raise RobotStopped("protective stop")
        if self.r.isEmergencyStopped():
            raise RobotStopped("emergency stop")
        if self.r.getSafetyMode() != SAFETY_MODE_NORMAL:
            raise RobotStopped(f"safety mode {self.r.getSafetyMode()} (1 is normal)")
        if self.r.getRobotMode() != ROBOT_MODE_RUNNING:
            raise RobotStopped(f"robot mode {self.r.getRobotMode()} (7 is running)")

    # ---- the methods tare_touch.touch_table uses
    def _kick(self) -> None:
        if self.watchdog:
            self.c.kickWatchdog()

    def wait(self, seconds: float) -> None:
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self._kick()
            self.check()
            time.sleep(0.01)

    def forces(self, seconds: float) -> list:
        out, t_end = [], time.monotonic() + seconds
        while time.monotonic() < t_end:
            out.append(self.force())
            self._kick()
            time.sleep(0.004)
        return out

    def jog_down(self, v_m_s: float) -> None:
        t = self.c.initPeriod()
        self.check()
        self.c.speedL([0.0, 0.0, -abs(v_m_s), 0.0, 0.0, 0.0], self.acc, DT)
        self._kick()
        self.c.waitPeriod(t)

    def halt(self) -> None:
        self.c.speedStop(2.0)
        self._kick()

    def move(self, pose, v_m_s: float, pos_tol_m: float = 3e-4, rot_tol_deg: float = 0.05) -> None:
        """A straight move to `pose`, watched: it stops on a protective stop, on a force over
        `release_force_n` against the force at its start, or when it takes far too long."""
        pose = np.asarray(pose, float)
        T_goal = tt.pose_to_T(pose)
        f0 = self.force()
        dist = float(np.linalg.norm(self.tcp()[:3] - pose[:3]))
        slider = min(1.0, max(0.05, float(self.r.getSpeedScalingCombined())))   # the pendant's slider slows every move
        t_limit = time.monotonic() + 3.0 * dist / (max(v_m_s, 1e-4) * slider) + 10.0
        calm = 0
        self._kick()
        self.c.moveL([float(x) for x in pose], float(v_m_s), self.acc, True)
        try:
            while True:
                self._kick()
                self.check()
                T = tt.pose_to_T(self.tcp())
                d_pos = float(np.linalg.norm(T[:3, 3] - T_goal[:3, 3]))
                d_rot = float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ T_goal[:3, :3]) - 1) / 2, -1, 1))))
                still = float(np.linalg.norm(self.r.getActualTCPSpeed()[:3])) < 2e-4
                calm = calm + 1 if (d_pos < pos_tol_m and d_rot < rot_tol_deg and still) else 0
                if calm >= 5:                            # there, and at rest for 50 ms
                    return
                if float(np.linalg.norm(self.force() - f0)) > self.release_force_n:
                    raise RobotStopped(f"force over {self.release_force_n:.0f} N during a move")
                if time.monotonic() > t_limit:
                    raise RobotStopped(f"a move did not arrive ({d_pos * 1000:.1f} mm, {d_rot:.2f} deg left)")
                time.sleep(0.01)
        except BaseException:
            self.stop_motion()
            raise

    # ---- ending
    def stop_motion(self) -> None:
        if self.c is None:
            return
        for stop in (lambda: self.c.speedStop(2.0), lambda: self.c.stopL(2.0)):
            try:
                stop()
            except Exception:
                pass

    def close(self) -> None:
        if self.c is not None:
            try:
                self.c.stopScript()
            except Exception:
                pass
            try:
                self.c.disconnect()
            except Exception:
                pass
        try:
            self.r.disconnect()
        except Exception:
            pass


# ------------------------------------------------------------------------- the camera ---
def flange_to_depth(extrinsic: Path, camera_calibration: Path) -> tuple[np.ndarray, str]:
    """flange -> depth frame, and one line that says how it was obtained."""
    X = np.load(extrinsic)
    meta = extrinsic.with_suffix(".json")
    frame = json.loads(meta.read_text()).get("camera_frame", "") if meta.is_file() else ""
    if frame in ("camera_infra1_optical_frame", "camera_depth_optical_frame"):
        return X, f"{extrinsic.name} is already in the depth frame ({frame})"
    if frame not in ("", "camera_color_optical_frame"):
        raise SystemExit(f"{meta.name} names a camera frame this script does not know: {frame!r}")
    cal = json.loads(camera_calibration.read_text())
    ir_to_color = cal["extrinsics"]["Infrared 1 -> Color"]
    t = np.asarray(ir_to_color["translation_m"]) * 1000
    return (tt.depth_in_flange(X, ir_to_color),
            f"{extrinsic.name} (colour frame{'' if frame else ', assumed'}) taken to the depth frame with the camera's "
            f"own values ({camera_calibration.parent.name}: {t[0]:.2f}, {t[1]:.2f}, {t[2]:.2f} mm)")


def read_centre_depth(serial: str, width: int, height: int, fps: int, frames: int, roi: float) -> dict:
    """The depth the camera reads in the middle of its image (m): the median over `frames`
    frames and over the central `roi` of the image, around the principal point."""
    import pyrealsense2 as rs
    cfg = rs.config()
    if serial:
        cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    try:
        sensor = profile.get_device().first_depth_sensor()
        scale = float(sensor.get_depth_scale())
        emitter = (float(sensor.get_option(rs.option.emitter_enabled))
                   if sensor.supports(rs.option.emitter_enabled) else None)
        intr = profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
        hw, hh = int(width * roi / 2), int(height * roi / 2)
        cx, cy = int(round(intr.ppx)), int(round(intr.ppy))
        for _ in range(30):                              # exposure settles
            pipe.wait_for_frames()
        stack = []
        while len(stack) < frames:
            d = pipe.wait_for_frames().get_depth_frame()
            if d:
                stack.append(np.asanyarray(d.get_data())[cy - hh:cy + hh, cx - hw:cx + hw].astype(float))
    finally:
        pipe.stop()
    A = np.stack(stack)
    A[A == 0] = np.nan
    with warnings.catch_warnings():                      # a pixel without depth in every frame is expected
        warnings.simplefilter("ignore", RuntimeWarning)
        per_pixel = np.nanmedian(A, axis=0) * scale
        per_frame = np.nanmedian(A.reshape(len(A), -1), axis=1) * scale
    # the camera stores depth in whole units (1 mm by default), so a median can only land on a
    # half unit; the MEAN of the readings within 5 mm of the median resolves the steps (the
    # depth noise spreads the readings over neighbouring units)
    centre = float(np.nanmedian(A))
    near = A[np.abs(A - centre) * scale < 0.005]
    return {"depth_m": float(near.mean() * scale) if near.size else float("nan"),
            "depth_median_m": float(np.nanmedian(per_pixel)), "depth_unit_mm": scale * 1000.0,
            "used_fraction": float(near.size / A.size), "valid_fraction": float(np.isfinite(A).mean()),
            "across_roi_sd_mm": float(np.nanstd(per_pixel) * 1000), "frame_to_frame_sd_mm": float(np.nanstd(per_frame) * 1000),
            "frames": frames, "roi": roi, "stream": f"{width}x{height}@{fps}", "emitter": emitter,
            "principal_point_px": [float(intr.ppx), float(intr.ppy)]}


# ------------------------------------------------------------------------------ steps ---
def read_state(ur: UR, kinematics: str) -> dict:
    """The robot's present TCP pose and, from the joints through the calibrated chain, its
    flange: their difference is the TCP that is active on the robot."""
    q, tcp = ur.q(), ur.tcp()
    T_ur_tcp = tt.pose_to_T(tcp)
    T_ur_flange = tt.base_link_to_ur(ur5e_fk(q))
    return {"q": q, "tcp_pose": tcp, "T_ur_tcp": T_ur_tcp, "T_ur_flange": T_ur_flange,
            "T_flange_tcp": tt.tcp_in_flange(T_ur_flange, T_ur_tcp)}


def plan_target(S, n, distance_m, state, T_flange_depth) -> dict:
    T_depth_now = tt.depth_frame(state["T_ur_tcp"], T_flange_depth, state["T_flange_tcp"])
    T_depth_goal = tt.aim_camera(S, n, distance_m, T_depth_now)
    T_tcp_goal = tt.tcp_target(T_depth_goal, T_flange_depth, state["T_flange_tcp"])
    T_flange_goal = T_tcp_goal @ np.linalg.inv(state["T_flange_tcp"])
    # the package's own IK, from the present joints: is the pose there, and how far do the joints go
    q_goal = ik_solve(tt.base_link_to_ur(T_flange_goal), state["q"], max_iter=800)   # the turn is its own inverse
    return {"T_depth_goal": T_depth_goal, "T_tcp_goal": T_tcp_goal, "T_flange_goal": T_flange_goal,
            "pose": tt.T_to_pose(T_tcp_goal), "q_goal": q_goal,
            "flange_rise_mm": float((T_flange_goal[2, 3] - state["T_ur_flange"][2, 3]) * 1000),
            "flange_side_mm": float(np.linalg.norm(T_flange_goal[:2, 3] - state["T_ur_flange"][:2, 3]) * 1000),
            "turn_deg": float(np.degrees(np.arccos(np.clip(
                (np.trace(T_tcp_goal[:3, :3].T @ state["T_ur_tcp"][:3, :3]) - 1) / 2, -1, 1))))}


def print_plan(plan: dict, state: dict) -> bool:
    print(f"  the arm would go: flange up {plan['flange_rise_mm']:.0f} mm, sideways {plan['flange_side_mm']:.0f} mm, "
          f"turning {plan['turn_deg']:.2f} deg; flange then at z = {plan['T_flange_goal'][2, 3] * 1000:.0f} mm "
          f"in the robot's base")
    if plan["q_goal"] is None:
        print("  REACH: the package's IK finds NO joint solution near the present one for that pose")
        return False
    dq = np.degrees(plan["q_goal"] - state["q"])
    print(f"  REACH: joint changes {np.round(dq, 1).tolist()} deg (largest {np.abs(dq).max():.0f})")
    if np.abs(dq).max() > 120:
        print("  that is a large joint change for a straight move: start from a pose nearer to it")
        return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-ip", default="192.168.8.4")
    ap.add_argument("--go", action="store_true", help="move the robot (without it: read and print only)")
    ap.add_argument("--yes", action="store_true", help="with --go: do not wait for Enter after the plan")
    ap.add_argument("--depth", action="store_true", help="read the camera's centre depth against the last run's distance")
    ap.add_argument("--distance", type=float, default=0.500, help="depth origin to the table, m")
    ap.add_argument("--reuse-touch", action="store_true",
                    help="with --go: no new touch; move the camera to --distance from the point the last run touched "
                         "(the same check at 0.3 / 0.4 / 0.6 m tells a depth error, which grows with distance, from "
                         "an offset of the robot's side, which does not)")
    ap.add_argument("--extrinsic", type=Path, default=PKG / "notebooks" / "T_tcp_to_cam.npy")
    ap.add_argument("--camera-calibration", type=Path,
                    default=ROOT / "camera_calibration" / "d435_022422070965" / "factory_calibration.json")
    ap.add_argument("--kinematics", default=str(PKG / "config" / "ur5e_calibration.yaml"))
    ap.add_argument("--plane", type=Path, default=PKG / "notebooks" / "table_plane.json",
                    help="the table's normal comes from this table_touchoff result")
    ap.add_argument("--vertical", action="store_true", help="use the robot's vertical as the table's normal")
    ap.add_argument("--tip-short-mm", type=float, default=0.0,
                    help="the pen tip is this much shorter than the robot's TCP (TCP check); raises the touched point")
    ap.add_argument("--touch-force", type=float, default=1.5)
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--max-travel", type=float, default=0.10, help="the descent gives up after this, m")
    ap.add_argument("--rise-speed", type=float, default=0.05, help="m/s")
    ap.add_argument("--no-watchdog", action="store_true")
    ap.add_argument("--out", type=Path, default=PKG / "notebooks" / "tare_touch.json")
    ap.add_argument("--serial", default="", help="--depth: the camera's serial number")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--roi", type=float, default=0.2, help="--depth: the central part of the image used")
    args = ap.parse_args()
    np.set_printoptions(precision=4, suppress=True)

    if args.depth:
        return depth_check(args)

    print("kinematics: " + use_kinematics(args.kinematics))
    T_flange_depth, how = flange_to_depth(args.extrinsic, args.camera_calibration)
    print("camera:     " + how)
    if args.vertical or not args.plane.is_file():
        p0, n, n_source = None, np.array([0.0, 0.0, 1.0]), "the robot's vertical"
        if not args.vertical:
            print(f"table:      {args.plane} not found - using the robot's vertical as the table's normal")
    else:
        doc = json.loads(args.plane.read_text())
        p0, n = tt.plane_in_ur_base(doc)
        n_source = f"{args.plane.name} (written {doc.get('written', '?')})"
    print(f"table:      normal from {n_source}, {np.degrees(np.arccos(n[2])):.2f} deg from the robot's vertical")

    ur = UR(args.robot_ip, control=False)
    try:
        ur.check()
        state = read_state(ur, args.kinematics)
        f_rest = ur.force()
    except RobotStopped as exc:
        print(f"robot: {exc} - nothing done")
        ur.close()
        return 1
    ur.close()

    tip = state["T_flange_tcp"][:3, 3]
    print(f"robot:      TCP on the robot {np.round(tip * 1000, 2).tolist()} mm from the flange; force reading at rest "
          f"{np.linalg.norm(f_rest):.1f} N")
    stored = load_active_tcp()
    if stored is not None:
        d = float(np.linalg.norm(stored["tip_tool0_m"] - tip) * 1000)
        print(f"            {d:.2f} mm from the TCP stored on {stored.get('read', '?')}"
              + ("" if d < 0.5 else "   <- a different pen or TCP than then"))
    if tip[2] < 0.05:
        print("the active TCP is less than 50 mm from the flange: that is not the pen. Set the pen's TCP on the pendant.")
        return 1
    tilt = tt.pen_tilt_deg(state["T_ur_tcp"])
    print(f"            pen {tilt:.1f} deg from straight down, tip at z = {state['tcp_pose'][2] * 1000:.1f} mm")
    if tilt > 10.0:
        print("the pen must point down (within 10 deg) before the touch")
        return 1

    # where the table should be, if the plane file knows this place: only to show the plan
    prev = None
    if args.reuse_touch:
        if not args.out.is_file():
            print(f"--reuse-touch: {args.out} not found (run once with --go alone first)")
            return 1
        prev = json.loads(args.out.read_text())
        S_guess, n, n_source = np.asarray(prev["surface_point_m"], float), np.asarray(prev["normal"], float), prev["normal_from"]
        print(f"plan:       no new touch: the point touched at {prev['written']}, normal from {n_source}")
    elif p0 is not None:
        h = float((state["tcp_pose"][:3] - p0) @ n / n[2])
        S_guess = state["tcp_pose"][:3] - np.array([0.0, 0.0, h])
        print(f"plan:       the plane file puts the table {h * 1000:.0f} mm below the pen tip")
        # a check of the pen's LENGTH with calipers, no camera and no motion: the flange face (the
        # joint between the robot's flange and the tool's adapter plate) is the origin of the TCP
        flange_mm = tt.height_above_plane_mm(state["T_ur_flange"][:3, 3], p0, n)
        lean = float(np.degrees(np.arccos(np.clip(-state["T_ur_flange"][:3, 2] @ n, -1.0, 1.0))))
        print(f"            pen length check: the centre of the flange face is {flange_mm:.2f} mm from the table, measured "
              f"square to the table - IF the pen is as long as its TCP says.\n"
              f"            Measure it with calipers or a height gauge on two opposite sides of the flange and take the "
              f"middle (the flange leans {lean:.1f} deg to the table: {31.5 * np.sin(np.radians(lean)):.1f} mm from side to "
              f"centre). A reading SMALLER than this by x: the pen is x shorter than its TCP.")
        if not 0.005 < h < args.max_travel - 0.01:
            print(f"            that is outside 5 .. {(args.max_travel - 0.01) * 1000:.0f} mm: jog the pen to 3-8 cm above "
                  f"the table (or the plane file is not of this table)")
            if args.go:
                return 1
    else:
        S_guess = state["tcp_pose"][:3] - np.array([0.0, 0.0, 0.05])
        print("plan:       no plane file: the table is taken as 50 mm below the pen for this preview")
    try:
        plan = plan_target(S_guess, n, args.distance, state, T_flange_depth)
    except ValueError as exc:
        print(f"plan:       {exc}")
        return 1
    reachable = print_plan(plan, state)

    if not args.go:
        print("\nNothing was sent to the robot. With --go: " + ("" if prev else "touch, ") + "move the camera to "
              f"{args.distance * 1000:.0f} mm, report.")
        return 0 if reachable else 2
    if not reachable:
        return 2
    if not args.yes:
        try:
            input("\nTable empty under the arm, hand near the stop? Enter to start, Ctrl-C to leave. ")
        except (KeyboardInterrupt, EOFError):
            print("\nleft; nothing was sent to the robot")
            return 1

    try:
        ur = UR(args.robot_ip, control=True)
    except Exception as exc:
        print(f"could not take control of the robot over RTDE: {exc}\n"
              "  - the pendant must be in Remote Control\n"
              "  - the UR ROS driver must be stopped (it holds the RTDE inputs and runs External Control)")
        return 1
    try:
        ur.check()
        planned_from = state["tcp_pose"][:3]
        state = read_state(ur, args.kinematics)
        if np.linalg.norm(state["tcp_pose"][:3] - planned_from) > 0.001:
            raise RobotStopped("the arm has moved since the plan above was made: run again")
        tip = state["T_flange_tcp"][:3, 3]
        off = tt.pose_to_T(ur.c.getTCPOffset())
        d_off = float(np.linalg.norm(off[:3, 3] - tip) * 1000)
        print(f"go:         the controller's TCP offset is {d_off:.2f} mm from the one read through the joints; "
              f"speed slider {ur.r.getSpeedScalingCombined() * 100:.0f} % (it slows every move here too)")
        if d_off > 0.5:
            raise RobotStopped("the controller's TCP and the calibrated kinematics disagree by more than 0.5 mm")
        for name, pose in (("planned", plan["pose"]),):
            if not ur.c.getInverseKinematicsHasSolution([float(x) for x in pose], [float(x) for x in state["q"]]):
                raise RobotStopped(f"the controller has no joint solution for the {name} camera pose")
            if not ur.c.isPoseWithinSafetyLimits([float(x) for x in pose]):
                raise RobotStopped(f"the {name} camera pose is outside the robot's safety limits")

        cfg = tt.TouchConfig(touch_force_n=args.touch_force, repeats=args.repeats, max_travel_m=args.max_travel)
        if not args.no_watchdog:
            ur.arm_watchdog()
        if prev is None:
            print("touch:")
            touch = tt.touch_table(ur, cfg)
            P = touch["point_m"]
            S = tt.surface_point(P, state["T_ur_tcp"], args.tip_short_mm)  # a short pen: the surface is above the TCP
            print(f"  touched point {np.round(P * 1000, 2).tolist()} mm, {len(touch['forces_n'])} slow touches within "
                  f"{touch['spread_mm']:.3f} mm" + (f"; surface raised {args.tip_short_mm:.2f} mm for the short pen"
                                                   if args.tip_short_mm else ""))
            if p0 is not None:
                print(f"  that is {tt.height_above_plane_mm(S, p0, n):+.2f} mm from the plane of {args.plane.name}")
            state = read_state(ur, args.kinematics)                       # back at the start pose
            plan = ur.while_kicking(lambda: plan_target(S, n, args.distance, state, T_flange_depth))
            if not print_plan(plan, state):
                raise RobotStopped("the camera pose for the touched point is not reachable")
        else:
            S = S_guess                                                   # the plan above is already for that point
        pose = [float(x) for x in plan["pose"]]
        if not (ur.c.getInverseKinematicsHasSolution(pose, [float(x) for x in state["q"]])
                and ur.c.isPoseWithinSafetyLimits(pose)):
            raise RobotStopped("the controller refuses the camera pose for the touched point")
        print(f"move:       straight, at {args.rise_speed * 1000:.0f} mm/s")
        ur.move(plan["pose"], args.rise_speed)
        ur.wait(1.0)

        end = read_state(ur, args.kinematics)
        T_depth = tt.depth_frame(end["T_ur_tcp"], T_flange_depth, end["T_flange_tcp"])
        rep = tt.camera_report(T_depth, S, n)
    except KeyboardInterrupt:
        ur.stop_motion()
        ur.close()
        print("\nstopped by Ctrl-C; the control script on the robot is ended")
        return 1
    except (RobotStopped, tt.TouchError, Exception) as exc:
        ur.stop_motion()
        ur.close()
        print(f"\nSTOPPED: {exc}\n  the arm is where it stopped and the control script on the robot is ended; "
              f"nothing was written")
        return 1
    ur.close()

    now = time.strftime("%Y-%m-%d %H:%M:%S")
    if prev is None:
        result = {"written": now, "robot_ip": args.robot_ip, "frame": "UR controller base",
                  "touched_point_m": P.tolist(), "surface_point_m": S.tolist(),
                  "tip_short_mm": args.tip_short_mm, "touches_m": np.asarray(touch["points_m"]).tolist(),
                  "touch_spread_mm": touch["spread_mm"], "touch_forces_n": touch["forces_n"],
                  "fast_touch_force_n": touch["fast_force_n"], "normal": n.tolist(), "normal_from": n_source,
                  "T_flange_depth": T_flange_depth.tolist(), "camera": how, "kinematics": args.kinematics,
                  "depth_checks": []}
    else:
        result = prev                                    # the same touch; its depth checks are kept
    result.update({"camera_placed": now, "target_distance_m": args.distance, "T_flange_tcp": end["T_flange_tcp"].tolist(),
                   "tcp_pose": end["tcp_pose"].tolist(), "q": end["q"].tolist(), "report": rep})
    args.out.write_text(json.dumps(result, indent=1))
    print_report(rep, args.distance)
    print(f"\nwritten to {args.out}. The arm holds its place; do not jog it.\n"
          "  1. python helper/calibration/tare_touch.py --depth     # what the camera reads now (camera free: no launch, no viewer)\n"
          "  2. if a Tare is needed: realsense-viewer -> Tare with the distance above, close the viewer\n"
          "  3. python helper/calibration/tare_touch.py --depth     # what it reads after\n"
          "  other distances from the same touched point (a depth error grows with distance, an offset on the robot's "
          "side does not):\n"
          "     python helper/calibration/tare_touch.py --go --reuse-touch --distance 0.35   # then --depth again")
    return 0 if rep["tilt_deg"] < 1.0 and rep["axis_off_mm"] < 5.0 else 2


def print_report(rep: dict, wanted_m: float) -> None:
    print(f"\n  GROUND TRUTH FOR TARE: {rep['along_axis_mm']:.1f} mm   (depth origin to the table along the optical axis; "
          f"asked for {wanted_m * 1000:.1f})")
    print(f"  camera tilt to the table: {rep['tilt_deg']:.2f} deg" + ("" if rep["tilt_deg"] < 1.0 else "   <- over 1 deg"))
    print(f"  the optical axis meets the table {rep['axis_off_mm']:.1f} mm from the touched point"
          + ("" if rep["axis_off_mm"] < 5.0 else "   <- not at the point that was touched"))


def depth_check(args) -> int:
    if not args.out.is_file():
        print(f"{args.out} not found: run with --go first")
        return 1
    doc = json.loads(args.out.read_text())
    S, n = np.asarray(doc["surface_point_m"]), np.asarray(doc["normal"])
    rep, moved = doc["report"], None
    try:                                         # is the arm still where the run left it? (reading only)
        ur = UR(args.robot_ip, control=False)
        tcp = ur.tcp()
        ur.close()
        moved = float(np.linalg.norm(tcp[:3] - np.asarray(doc["tcp_pose"])[:3]) * 1000)
        T_depth = tt.depth_frame(tt.pose_to_T(tcp), np.asarray(doc["T_flange_depth"]), np.asarray(doc["T_flange_tcp"]))
        rep = tt.camera_report(T_depth, S, n)
    except Exception as exc:
        print(f"robot not read ({exc}): using the distance stored at {doc['written']}")
    print(f"run of {doc['written']}" + ("" if moved is None else f"; the TCP is {moved:.2f} mm from where it stopped then"))
    if moved is not None and moved > 1.0:
        print("  the arm has moved since the touch: the distance below is for where it is NOW, from the same touched point")
    print_report(rep, doc["target_distance_m"])
    try:
        cam = read_centre_depth(args.serial, 1280, 720, 30, args.frames, args.roi)
    except Exception as exc:
        print(f"\ncamera not read: {exc}\n  (is the perception launch or realsense-viewer still holding it?)")
        return 1
    truth = rep["along_axis_mm"]
    if cam["valid_fraction"] < 0.5 or not np.isfinite(cam["depth_m"]):
        print(f"\n  only {cam['valid_fraction'] * 100:.0f} % of the central patch has depth (too near, glare, or the "
              f"projector is off: emitter {cam['emitter']}): no reading taken")
        return 1
    err = cam["depth_m"] * 1000 - truth
    print(f"\n  the camera reads {cam['depth_m'] * 1000:.2f} mm at its centre (mean of {cam['frames']} frames, central "
          f"{cam['roi'] * 100:.0f} % of {cam['stream']}, {cam['valid_fraction'] * 100:.0f} % valid, emitter {cam['emitter']}; "
          f"median {cam['depth_median_m'] * 1000:.2f}, the camera's depth step is {cam['depth_unit_mm']:.1f} mm)")
    print(f"  camera minus robot: {err:+.2f} mm = {err / truth * 100:+.2f} %   (across the patch sd "
          f"{cam['across_roi_sd_mm']:.2f} mm, frame to frame sd {cam['frame_to_frame_sd_mm']:.2f} mm)")
    print("  the robot's distance is itself good to about 0.5-1 mm (pen tip against TCP, hand-eye): a difference of "
          "that size is not a depth error")
    doc.setdefault("depth_checks", []).append({"at": time.strftime("%Y-%m-%d %H:%M:%S"), "truth_mm": truth,
                                              "camera_mm": cam["depth_m"] * 1000, "error_mm": err,
                                              "error_percent": err / truth * 100, "tcp_moved_mm": moved, **cam})
    args.out.write_text(json.dumps(doc, indent=1))
    print(f"  added to {args.out}")
    print(camera_vs_touch_summary(doc["depth_checks"]))
    return 0


def camera_vs_touch_summary(checks: list) -> str:
    """All the depth checks of one touch, one line per distance, and the same numbers read the
    other way round: IF the camera's depth and the hand-eye are taken as right, how much
    shorter than its TCP the pen is. That is a statement about camera and pen TOGETHER; it
    cannot say which of the two is off (the pen is the camera's independent check, so its
    length is not set from the camera)."""
    by = {}
    for c in checks:                                     # the last reading at each distance
        by[round(c["truth_mm"] / 10.0)] = c
    e = np.array([c["error_mm"] for c in by.values()])
    lines = ["  this touch, camera minus robot: " + ", ".join(
        f"{c['error_mm']:+.2f} mm at {c['truth_mm']:.0f}" for _, c in sorted(by.items()))]
    if len(e) >= 2:
        lines.append(f"  mean {e.mean():+.2f} mm, spread between distances {e.std(ddof=1):.2f} mm. Read the other way: if the "
                     f"camera were exactly right, the pen tip would be {-e.mean():.1f} mm shorter than its TCP - known no "
                     f"better than the spread plus the hand-eye along the view (about 0.3 mm) and the depth scale (0.1 %).")
    return "\n".join(lines)


if __name__ == "__main__":
    sys.exit(main())
