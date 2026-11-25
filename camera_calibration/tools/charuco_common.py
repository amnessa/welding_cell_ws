"""Board definition and detection shared by the capture and the solver."""
import cv2
import numpy as np


def add_board_args(ap):
    # defaults = the engraved board in admittance_control/notebooks (charuco_board_engrave_*.svg)
    ap.add_argument("--squares-x", type=int, default=4)
    ap.add_argument("--squares-y", type=int, default=4)
    ap.add_argument("--square-length", type=float, default=0.030, help="metres; MEASURE the real board")
    ap.add_argument("--marker-length", type=float, default=0.022, help="metres")
    ap.add_argument("--dictionary", default="DICT_4X4_250")
    ap.add_argument("--legacy-pattern", action=__import__("argparse").BooleanOptionalAction, default=True)


def board_spec(args):
    return {"squares_x": args.squares_x, "squares_y": args.squares_y,
            "square_length": args.square_length, "marker_length": args.marker_length,
            "dictionary": args.dictionary, "legacy_pattern": bool(args.legacy_pattern)}


def make_board(spec):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec["dictionary"]))
    board = cv2.aruco.CharucoBoard((spec["squares_x"], spec["squares_y"]),
                                   spec["square_length"], spec["marker_length"], dictionary)
    board.setLegacyPattern(bool(spec["legacy_pattern"]))
    return board, cv2.aruco.CharucoDetector(board)


def detect(gray, board, detector, min_corners=4):
    """-> (ids[N], object_points[N,3] m, image_points[N,2] px) or None."""
    corners, ids, _mk, _mk_ids = detector.detectBoard(gray)
    if ids is None or len(ids) < min_corners:
        return None
    obj, img = board.matchImagePoints(corners, ids)
    if obj is None or len(obj) < min_corners:
        return None
    return (np.asarray(ids).reshape(-1).astype(int),
            np.asarray(obj, dtype=np.float32).reshape(-1, 3),
            np.asarray(img, dtype=np.float32).reshape(-1, 2))
