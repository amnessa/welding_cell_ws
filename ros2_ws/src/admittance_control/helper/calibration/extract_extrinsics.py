#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
from rtde_receive import RTDEReceiveInterface


SCRIPT_PATH = Path(__file__).resolve()
PACKAGE_ROOT = next(
    (parent for parent in SCRIPT_PATH.parents if (parent / "notebooks").is_dir()),
    SCRIPT_PATH.parent,
)
NOTEBOOKS_DIR = PACKAGE_ROOT / "notebooks"
DEFAULT_ROBOT_IP = "192.168.8.4"
DEFAULT_INTRINSICS_PATH = NOTEBOOKS_DIR / "realsense_intrinsics.npy"
DEFAULT_SAMPLES_PATH = NOTEBOOKS_DIR / "handeye_samples.npz"
DEFAULT_REFERENCE_BOARD_PATH = NOTEBOOKS_DIR / "charuco_reference.png"
DEFAULT_DEBUG_FRAME_PATH = NOTEBOOKS_DIR / "handeye_debug_latest.png"
DEFAULT_ARUCO_DICTIONARY = "DICT_4X4_250"
# The measured boards (calipers, like edge to like edge), shared with camera_calibration/tools.
# A board's size is never its file's nominal size: notes/accuracy_chain_log.md.
BOARDS_FILE = next(
    (parent / "camera_calibration" / "boards" / "boards.json" for parent in SCRIPT_PATH.parents
     if (parent / "camera_calibration" / "boards" / "boards.json").is_file()),
    None,
)
BOARD_KEYS = ("squares_x", "squares_y", "square_length", "marker_length", "dictionary", "legacy_pattern")
DEFAULT_CALIBRATION_SETUP = "eye-in-hand"

# The solved extrinsic lives in a different frame depending on the setup:
# eye-in-hand yields the camera pose in the TCP frame (constant while the
# camera stays bolted to the wrist), eye-to-hand yields it in the base frame.
DEFAULT_OUTPUT_PATHS = {
    "eye-in-hand": NOTEBOOKS_DIR / "T_tcp_to_cam.npy",
    "eye-to-hand": NOTEBOOKS_DIR / "T_base_to_cam.npy",
}
RESULT_LABELS = {
    "eye-in-hand": "T_tcp_to_cam",
    "eye-to-hand": "T_base_to_cam",
}


def available_dictionary_names() -> list[str]:
    return sorted(name for name in dir(cv2.aruco) if name.startswith("DICT_"))


def resolve_aruco_dictionary(dictionary_name: str):
    if not hasattr(cv2.aruco, dictionary_name):
        raise ValueError(
            f"Unknown ArUco dictionary '{dictionary_name}'. Available values include: {', '.join(available_dictionary_names()[:12])}, ..."
        )
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))


def resolve_board_args(args: argparse.Namespace) -> argparse.Namespace:
    """Fill the board fields of `args` from the measured board `args.board` (boards.json's
    default when None); a field given on the command line wins. Without the file every
    size has to be given: there is no nominal fallback, on purpose."""
    spec: dict = {}
    name = args.board
    if BOARDS_FILE is not None:
        doc = json.loads(BOARDS_FILE.read_text())
        name = name or doc["default"]
        if name not in doc["boards"]:
            raise SystemExit(f"unknown board '{name}': {BOARDS_FILE} has {', '.join(doc['boards'])}")
        spec = {k: doc["boards"][name][k] for k in BOARD_KEYS}
    for key in BOARD_KEYS:
        if getattr(args, key, None) is None:
            if key not in spec:
                raise SystemExit(f"no boards.json found: give --{key.replace('_', '-')} explicitly")
            setattr(args, key, spec[key])
    args.legacy_pattern = bool(args.legacy_pattern)
    args.board = name
    print(f"Board '{name}': {args.squares_x}x{args.squares_y}, square {args.square_length * 1000:.2f} mm, "
          f"marker {args.marker_length * 1000:.2f} mm, {args.dictionary}")
    return args


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture ChArUco samples from a RealSense RGB stream and solve for camera extrinsics."
    )
    parser.add_argument("--robot-ip", default=DEFAULT_ROBOT_IP, help="UR robot IP address.")
    parser.add_argument(
        "--board",
        default=None,
        help="A measured board from camera_calibration/boards/boards.json (default: its 'default' "
             "entry). The size flags below override it.",
    )
    parser.add_argument(
        "--dictionary",
        default=None,
        choices=available_dictionary_names(),
        help="ArUco dictionary used by the ChArUco board (overrides --board).",
    )
    parser.add_argument(
        "--intrinsics-path",
        type=Path,
        default=DEFAULT_INTRINSICS_PATH,
        help="Path to a saved 3x3 camera intrinsics matrix (.npy).",
    )
    parser.add_argument(
        "--output-path",
        type=Path,
        default=None,
        help=(
            "Path for the solved 4x4 extrinsic matrix (.npy). Defaults to "
            "T_tcp_to_cam.npy for eye-in-hand and T_base_to_cam.npy for eye-to-hand."
        ),
    )
    parser.add_argument(
        "--samples-output",
        type=Path,
        default=DEFAULT_SAMPLES_PATH,
        help="Path for captured hand-eye samples (.npz).",
    )
    parser.add_argument(
        "--calibration-setup",
        choices=["eye-to-hand", "eye-in-hand"],
        default=DEFAULT_CALIBRATION_SETUP,
        help=(
            "Hand-eye setup. Use 'eye-in-hand' for a camera mounted on the robot looking at a "
            "fixed board, 'eye-to-hand' for a fixed camera looking at the robot workspace."
        ),
    )
    parser.add_argument(
        "--reference-board-path",
        type=Path,
        default=DEFAULT_REFERENCE_BOARD_PATH,
        help="Path where a generated reference ChArUco board image will be saved.",
    )
    parser.add_argument(
        "--debug-frame-path",
        type=Path,
        default=DEFAULT_DEBUG_FRAME_PATH,
        help="Path where the latest failed detection frame will be saved.",
    )
    parser.add_argument(
        "--tcp-offset",
        nargs=6,
        type=float,
        default=None,
        metavar=("X", "Y", "Z", "RX", "RY", "RZ"),
        help=(
            "The pendant's ACTIVE TCP during this capture (m, axis-angle rad), e.g. the pen tip "
            "'0 0 0.18378 0 0 0'. The robot poses are read in that frame; the solved extrinsic "
            "is composed with it so the saved file is the camera in tool0 (the flange), which "
            "is the frame ROS attaches it to. Required for eye-in-hand unless the TCP is zero."
        ),
    )
    parser.add_argument("--width", type=int, default=1280, help="RGB stream width.")
    parser.add_argument("--height", type=int, default=720, help="RGB stream height.")
    parser.add_argument("--fps", type=int, default=30, help="RGB stream frames per second.")
    parser.add_argument(
        "--target-samples",
        type=int,
        default=15,
        help="Recommended number of captures before solving.",
    )
    parser.add_argument(
        "--min-samples",
        type=int,
        default=5,
        help="Minimum number of captures required before solving.",
    )
    parser.add_argument(
        "--squares-x",
        type=int,
        default=None,
        help="Number of chessboard squares along x (overrides --board).",
    )
    parser.add_argument(
        "--squares-y",
        type=int,
        default=None,
        help="Number of chessboard squares along y (overrides --board).",
    )
    parser.add_argument(
        "--square-length",
        type=float,
        default=None,
        help="MEASURED ChArUco square spacing in meters (overrides --board).",
    )
    parser.add_argument(
        "--marker-length",
        type=float,
        default=None,
        help="ChArUco marker length in meters (overrides --board).",
    )
    parser.add_argument(
        "--legacy-pattern",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Use the legacy OpenCV ChArUco square parity (overrides --board).",
    )
    args = parser.parse_args()
    resolve_board_args(args)
    if args.output_path is None:
        args.output_path = DEFAULT_OUTPUT_PATHS[args.calibration_setup]
    return args


def load_intrinsics(intrinsics_path: Path) -> tuple[np.ndarray, np.ndarray]:
    intrinsics_path = intrinsics_path.expanduser().resolve()
    if not intrinsics_path.exists():
        raise FileNotFoundError(f"Intrinsics file does not exist: {intrinsics_path}")

    matrix = np.load(intrinsics_path)
    matrix = np.asarray(matrix, dtype=float)
    if matrix.shape != (3, 3):
        raise ValueError(
            f"Expected a 3x3 intrinsics matrix at {intrinsics_path}, found shape {matrix.shape}."
        )

    distortion = np.zeros((5, 1), dtype=float)
    print(f"Loaded intrinsics from {intrinsics_path}")
    print("Using zero distortion coefficients because the saved file contains only K.")
    return matrix, distortion


def connect_robot(robot_ip: str) -> RTDEReceiveInterface:
    print(f"Connecting to UR robot at {robot_ip}...")
    try:
        rtde_r = RTDEReceiveInterface(robot_ip)
        tcp_pose = rtde_r.getActualTCPPose()
    except Exception as exc:
        raise RuntimeError(
            f"Failed to connect to the robot at {robot_ip}. Check the IP, network, and External Control state."
        ) from exc

    print("Robot connection OK.")
    print(f"Current TCP pose: {np.round(np.asarray(tcp_pose, dtype=float), 4).tolist()}")
    return rtde_r


def start_camera(serial_number: str | None, width: int, height: int, fps: int):
    ctx = rs.context()
    devices = list(ctx.query_devices())
    if not devices:
        raise RuntimeError(
            "No RealSense device is visible through pyrealsense2. Reopen the devcontainer or reconnect the camera first."
        )

    device = devices[0]
    device_name = device.get_info(rs.camera_info.name) if device.supports(rs.camera_info.name) else "RealSense camera"
    device_serial = (
        device.get_info(rs.camera_info.serial_number)
        if device.supports(rs.camera_info.serial_number)
        else serial_number
    )
    sensor_names = [
        sensor.get_info(rs.camera_info.name)
        for sensor in device.query_sensors()
        if sensor.supports(rs.camera_info.name)
    ]
    if "RGB Camera" not in sensor_names:
        raise RuntimeError(
            f"{device_name} does not expose an RGB Camera sensor right now. Visible sensors: {sensor_names}."
        )

    pipeline = rs.pipeline()
    config = rs.config()
    if device_serial:
        config.enable_device(device_serial)
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)

    print(f"Starting RealSense RGB stream from {device_name} at {width}x{height}@{fps}...")
    profile = pipeline.start(config)
    for _ in range(10):
        pipeline.wait_for_frames()

    print(f"Camera connection OK. Sensors: {sensor_names}")
    return pipeline, profile, device_name, sensor_names


def create_board(args: argparse.Namespace):
    aruco_dict = resolve_aruco_dictionary(args.dictionary)
    board = cv2.aruco.CharucoBoard(
        (args.squares_x, args.squares_y),
        args.square_length,
        args.marker_length,
        aruco_dict,
    )
    board.setLegacyPattern(args.legacy_pattern)
    detector_params = cv2.aruco.DetectorParameters()
    aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, detector_params)
    return board, aruco_detector


def detect_board_pose(image_gray, board, aruco_detector, intrinsics_matrix, distortion_coeffs):
    """Markers -> ChArUco corners -> board pose, on any OpenCV from 4.7 to 5.x.

    OpenCV 5 (and 4.8+ without the legacy module) dropped `interpolateCornersCharuco`
    and `estimatePoseCharucoBoard`; the replacement is `CharucoDetector.detectBoard`
    plus `CharucoBoard.matchImagePoints` + `solvePnP`. Both paths return the same tuple:
    (marker_corners, marker_ids, charuco_corners, charuco_ids, rvec, tvec, found).
    """
    K = np.asarray(intrinsics_matrix, dtype=float)
    dist = np.asarray(distortion_coeffs, dtype=float)
    if hasattr(cv2.aruco, "interpolateCornersCharuco"):
        corners, ids, _rejected = aruco_detector.detectMarkers(image_gray)
        if ids is None or len(ids) == 0:
            return corners, ids, None, None, None, None, False
        _n, ch_corners, ch_ids = cv2.aruco.interpolateCornersCharuco(corners, ids, image_gray, board)
        if ch_corners is None or ch_ids is None or len(ch_corners) <= 3:
            return corners, ids, ch_corners, ch_ids, None, None, False
        ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(ch_corners, ch_ids, board, K, dist, None, None)
        return corners, ids, ch_corners, ch_ids, rvec, tvec, bool(ok)
    detector = cv2.aruco.CharucoDetector(board)
    ch_corners, ch_ids, corners, ids = detector.detectBoard(image_gray)
    if ch_corners is None or ch_ids is None or len(ch_corners) <= 3:
        return corners, ids, ch_corners, ch_ids, None, None, False
    obj_pts, img_pts = board.matchImagePoints(ch_corners, ch_ids)
    if obj_pts is None or len(obj_pts) < 4:
        return corners, ids, ch_corners, ch_ids, None, None, False
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    return corners, ids, ch_corners, ch_ids, rvec, tvec, bool(ok)


def draw_charuco_corners(display_image, charuco_corners, charuco_ids, colour=(0, 255, 0)) -> None:
    """Corners + ids drawn by hand: `cv2.aruco.drawDetectedCornersCharuco` asserts on the
    array shapes the OpenCV 5 detector returns, and a drawing call must never abort a
    capture."""
    if charuco_corners is None or charuco_ids is None:
        return
    pts = np.asarray(charuco_corners, dtype=float).reshape(-1, 2)
    ids = np.asarray(charuco_ids).reshape(-1)
    for (u, v), cid in zip(pts, ids):
        cv2.circle(display_image, (int(round(u)), int(round(v))), 5, colour, 2)
        cv2.putText(display_image, str(int(cid)), (int(round(u)) + 6, int(round(v)) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)


def save_reference_board(board, output_path: Path) -> Path:
    output_path = output_path.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    board_image = board.generateImage((1400, 1400), marginSize=80, borderBits=1)
    if not cv2.imwrite(str(output_path), board_image):
        raise RuntimeError(f"Failed to write reference board image to {output_path}")
    return output_path


def save_debug_frame(output_path: Path, frame: np.ndarray) -> Path:
    output_path = output_path.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_path), frame):
        raise RuntimeError(f"Failed to write debug frame to {output_path}")
    return output_path


def draw_status_lines(image: np.ndarray, lines: list[str]) -> None:
    y = 28
    for line in lines:
        cv2.putText(
            image,
            line,
            (10, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
        y += 28


def save_outputs(
    output_path: Path,
    samples_output: Path,
    transform: np.ndarray,
    robot_rotations: list[np.ndarray],
    robot_translations: list[np.ndarray],
    board_rotations: list[np.ndarray],
    board_translations: list[np.ndarray],
) -> None:
    output_path = output_path.expanduser().resolve()
    samples_output = samples_output.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    samples_output.parent.mkdir(parents=True, exist_ok=True)

    np.save(output_path, transform)
    np.savez(
        samples_output,
        R_gripper2base=np.stack(robot_rotations),
        t_gripper2base=np.stack(robot_translations),
        R_board2cam=np.stack(board_rotations),
        t_board2cam=np.stack(board_translations),
    )

    print(f"Saved extrinsic matrix to {output_path}")
    print(f"Saved capture bundle to {samples_output}")


def invert_pose_sequence(
    rotations: list[np.ndarray],
    translations: list[np.ndarray],
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    inverted_rotations: list[np.ndarray] = []
    inverted_translations: list[np.ndarray] = []

    for rotation, translation in zip(rotations, translations):
        rotation_inverse = rotation.T
        translation_inverse = -rotation_inverse @ translation
        inverted_rotations.append(rotation_inverse)
        inverted_translations.append(translation_inverse)

    return inverted_rotations, inverted_translations


def solve_extrinsics(
    robot_rotations: list[np.ndarray],
    robot_translations: list[np.ndarray],
    board_rotations: list[np.ndarray],
    board_translations: list[np.ndarray],
    calibration_setup: str,
) -> np.ndarray:
    if calibration_setup == "eye-to-hand":
        print(
            "Solving eye-to-hand calibration: inverting robot poses from gripper->base to base->gripper before cv2.calibrateHandEye()."
        )
        calibration_rotations, calibration_translations = invert_pose_sequence(
            robot_rotations,
            robot_translations,
        )
    else:
        print(
            "Solving eye-in-hand calibration directly from gripper->base robot poses. "
            "The result is the camera pose in the TCP frame (T_tcp_to_cam)."
        )
        calibration_rotations = robot_rotations
        calibration_translations = robot_translations

    # eye-in-hand: cv2 returns cam->gripper, i.e. the camera pose in the TCP frame.
    # eye-to-hand (with inverted robot poses): cv2 returns cam->base instead.
    if hasattr(cv2, "calibrateHandEye"):
        rotation, translation = cv2.calibrateHandEye(
            calibration_rotations,
            calibration_translations,
            board_rotations,
            board_translations,
            method=cv2.CALIB_HAND_EYE_TSAI,
        )
        transform = np.eye(4, dtype=float)
        transform[:3, :3] = rotation
        transform[:3, 3] = translation.reshape(3)
        solver_label = "OpenCV TSAI"
    else:
        # OpenCV 5 dropped calibrateHandEye: the numpy Park-Martin solver is the solve
        print("cv2.calibrateHandEye not available in this OpenCV: solving with Park-Martin (numpy).")
        sys.path.insert(0, str(SCRIPT_PATH.parent))
        from resolve_handeye import park_martin
        transform = park_martin(np.stack(calibration_rotations),
                                np.stack(calibration_translations).reshape(-1, 3),
                                np.stack(board_rotations),
                                np.stack(board_translations).reshape(-1, 3))
        solver_label = "Park-Martin (numpy)"

    # Judge the solve on its own samples: mapped through the result, the board must sit
    # at ONE place in the base frame. The 2026-07 file carried a 120 mm spread from a
    # silently failed solve; from here on the number is printed, and the numpy re-solve
    # (resolve_handeye.py) is shown next to it.
    if calibration_setup == "eye-in-hand":
        try:
            sys.path.insert(0, str(SCRIPT_PATH.parent))
            from resolve_handeye import describe, park_martin
            Rg = np.stack(robot_rotations); tg = np.stack(robot_translations).reshape(-1, 3)
            Rb = np.stack(board_rotations); tb = np.stack(board_translations).reshape(-1, 3)
            print(describe(transform, solver_label, Rg, tg, Rb, tb))
            if solver_label != "Park-Martin (numpy)":
                print(describe(park_martin(Rg, tg, Rb, tb), "Park-Martin (numpy)", Rg, tg, Rb, tb))
            print("If TSAI is BAD and Park-Martin GOOD, write the latter: "
                  "python helper/calibration/resolve_handeye.py --write notebooks/T_tcp_to_cam.npy")
        except Exception as exc:  # noqa: BLE001 - the judge must never block the capture
            print(f"(residual check unavailable: {exc})")
    return transform


def compose_tcp_offset(transform: np.ndarray, tcp_offset) -> np.ndarray:
    """T_tool0_cam = T_tool0_tcp @ T_tcp_cam: the pendant's TCP taken back out."""
    if tcp_offset is None:
        raise SystemExit(
            "REFUSING to save: no --tcp-offset given. The robot poses were read at the pendant's "
            "ACTIVE TCP, so the solved extrinsic is in that frame, and ROS attaches it to tool0: "
            "without the composition the camera lands wrong by exactly the TCP (2026-09-25: a file "
            "with the camera 129 mm behind the pen tip). Read the TCP on the pendant and pass it, "
            "e.g. --tcp-offset 0.00135 -0.00017 0.18173 0 0 0, or --tcp-offset 0 0 0 0 0 0 if it "
            "really is zero. The samples were kept: re-solve without recapturing with "
            "helper/calibration/resolve_handeye.py --tcp-offset ... --write notebooks/T_tcp_to_cam.npy"
        )
    off = np.asarray(tcp_offset, dtype=float)
    rot, _ = cv2.Rodrigues(off[3:].reshape(3, 1))
    D = np.eye(4)
    D[:3, :3] = rot
    D[:3, 3] = off[:3]
    out = D @ transform
    print(f"composed with the pendant TCP {off.tolist()}: camera origin in tool0 {np.round(out[:3, 3] * 1000, 1)} mm")
    return out


def main() -> int:
    args = parse_args()

    if args.min_samples < 3:
        raise ValueError("--min-samples must be at least 3.")
    if args.target_samples < args.min_samples:
        raise ValueError("--target-samples must be greater than or equal to --min-samples.")

    intrinsics_matrix, distortion_coeffs = load_intrinsics(args.intrinsics_path)
    board, aruco_detector = create_board(args)
    reference_board_path = save_reference_board(board, args.reference_board_path)
    debug_frame_path = args.debug_frame_path.expanduser().resolve()

    rtde_r = None
    pipeline = None
    pipeline_started = False
    window_name = "Extrinsic Extraction (c: capture, q: solve, Esc: abort)"

    robot_rotations: list[np.ndarray] = []
    robot_translations: list[np.ndarray] = []
    board_rotations: list[np.ndarray] = []
    board_translations: list[np.ndarray] = []

    try:
        rtde_r = connect_robot(args.robot_ip)
        pipeline, _profile, device_name, _sensor_names = start_camera(
            serial_number=None,
            width=args.width,
            height=args.height,
            fps=args.fps,
        )
        pipeline_started = True

        print("Preview ready.")
        if args.calibration_setup == "eye-in-hand":
            print(
                "Eye-in-hand: keep the ChArUco board fixed in the workspace and move the robot "
                "so the wrist camera sees it from varied positions and orientations."
            )
        else:
            print("Move the robot so the ChArUco board is clearly visible to the camera.")
        print("Press 'c' to capture a sample, 'q' to solve, or Esc to abort.")
        print(
            "Expected board: "
            + f"{args.dictionary}, {args.squares_x}x{args.squares_y} squares, "
            + f"square={args.square_length:.3f} m, marker={args.marker_length:.3f} m, "
            + f"legacy_pattern={args.legacy_pattern}"
        )
        print(f"Reference board image saved to {reference_board_path}")

        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        last_status = "Waiting for board detection"
        last_capture_time = None

        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            image = np.asanyarray(color_frame.get_data())
            image_gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            display_image = image.copy()

            (corners, ids, charuco_corners, charuco_ids,
             rvec, tvec, success) = detect_board_pose(
                image_gray, board, aruco_detector, intrinsics_matrix, distortion_coeffs)
            marker_count = 0 if ids is None else len(ids)
            rejected_count = 0
            detected_ids = [] if ids is None else np.asarray(ids).reshape(-1).tolist()
            board_found = False
            charuco_count = 0 if charuco_ids is None else len(charuco_ids)

            if ids is not None and len(ids) > 0:
                try:
                    cv2.aruco.drawDetectedMarkers(display_image, corners, ids)
                except cv2.error:
                    pass                                   # cosmetic only
                draw_charuco_corners(display_image, charuco_corners, charuco_ids)
                if success:
                    board_found = True
                    try:
                        cv2.drawFrameAxes(display_image, intrinsics_matrix, distortion_coeffs,
                                          rvec, tvec, 0.1)
                    except cv2.error:
                        pass                               # cosmetic only

            if board_found:
                last_status = f"Pose solved ({charuco_count} corners)"
            elif marker_count == 0:
                last_status = "No ArUco markers detected"
            elif charuco_count == 0:
                last_status = f"{marker_count} markers detected, no ChArUco corners"
            elif charuco_count < 4:
                last_status = f"{marker_count} markers, {charuco_count} corners; need >= 4"
            else:
                last_status = f"{marker_count} markers, {charuco_count} corners; pose solve failed"

            overlay_lines = [
                f"Robot: connected to {args.robot_ip}",
                f"Camera: {device_name}",
                f"Samples: {len(robot_rotations)}/{args.target_samples} (min {args.min_samples})",
                f"Status: {last_status}",
                f"Markers: {marker_count} | Rejected: {rejected_count} | ChArUco: {charuco_count}",
                "Keys: c=capture, q=solve, Esc=abort",
            ]
            if detected_ids:
                id_text = ",".join(str(marker_id) for marker_id in detected_ids[:8])
                if len(detected_ids) > 8:
                    id_text += ",..."
                overlay_lines.append(f"IDs: {id_text}")
            if last_capture_time is not None:
                overlay_lines.append(f"Last capture: {last_capture_time}")
            draw_status_lines(display_image, overlay_lines)

            cv2.imshow(window_name, display_image)
            key = cv2.waitKey(1) & 0xFF

            if key == 27:
                print("Aborted without saving calibration outputs.")
                return 1

            if key == ord("c"):
                if not board_found or rvec is None or tvec is None:
                    saved_debug_frame = save_debug_frame(debug_frame_path, display_image)
                    print("Capture skipped because the ChArUco board pose is not currently solved.")
                    print(
                        f"  markers={marker_count}, rejected={rejected_count}, charuco_corners={charuco_count}, ids={detected_ids}"
                    )
                    print(f"  Saved debug frame to {saved_debug_frame}")
                    print(f"  Reference board image: {reference_board_path}")
                    continue

                try:
                    tcp_pose = rtde_r.getActualTCPPose()
                except Exception as exc:
                    raise RuntimeError("Lost robot connection while capturing a sample.") from exc

                robot_tvec = np.asarray(tcp_pose[:3], dtype=float).reshape(3, 1)
                robot_rvec = np.asarray(tcp_pose[3:], dtype=float).reshape(3, 1)
                robot_rotation, _ = cv2.Rodrigues(robot_rvec)
                board_rotation, _ = cv2.Rodrigues(rvec)

                robot_rotations.append(robot_rotation)
                robot_translations.append(robot_tvec)
                board_rotations.append(board_rotation)
                board_translations.append(np.asarray(tvec, dtype=float).reshape(3, 1))

                last_capture_time = time.strftime("%H:%M:%S")
                print(f"[{len(robot_rotations)}] Sample captured at {last_capture_time}")
                print(f"  TCP pose: {np.round(np.asarray(tcp_pose, dtype=float), 4).tolist()}")
                print(
                    "  Board tvec: "
                    + str(np.round(np.asarray(tvec, dtype=float).reshape(-1), 4).tolist())
                )

            if key == ord("q"):
                if len(robot_rotations) < args.min_samples:
                    print(
                        f"Need at least {args.min_samples} captures before solving; currently have {len(robot_rotations)}."
                    )
                    continue
                break

        print("Solving hand-eye calibration...")
        transform = solve_extrinsics(
            robot_rotations,
            robot_translations,
            board_rotations,
            board_translations,
            args.calibration_setup,
        )

        if args.calibration_setup == "eye-in-hand":
            transform = compose_tcp_offset(transform, args.tcp_offset)

        print("\n=== Extrinsic Result ===")
        print(f"{RESULT_LABELS[args.calibration_setup]}"
              f"{' (composed into tool0)' if args.tcp_offset is not None else ''}:")
        print(np.round(transform, 4))

        save_outputs(
            args.output_path,
            args.samples_output,
            transform,
            robot_rotations,
            robot_translations,
            board_rotations,
            board_translations,
        )
        return 0

    finally:
        if pipeline_started and pipeline is not None:
            pipeline.stop()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        if rtde_r is not None and hasattr(rtde_r, "disconnect"):
            try:
                rtde_r.disconnect()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted by user.", file=sys.stderr)
        raise SystemExit(1)
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise