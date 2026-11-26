"""Board definition and detection shared by the capture and the solver."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

#: the measured boards (calipers, like edge to like edge): one file for every calibration tool
BOARDS_FILE = Path(__file__).resolve().parents[1] / "boards" / "boards.json"
_SIZE_KEYS = ("squares_x", "squares_y", "square_length", "marker_length", "dictionary", "legacy_pattern")


def load_boards(path=BOARDS_FILE):
    """-> (default name, {name: spec}) from boards.json."""
    doc = json.loads(Path(path).read_text())
    return doc["default"], doc["boards"]


def resolve_board(name=None, overrides=None, path=BOARDS_FILE):
    """The measured board `name` (the file's default when None), with any explicit
    `overrides` (flags the user typed) on top."""
    default, boards = load_boards(path)
    name = name or default
    if name not in boards:
        raise SystemExit(f"unknown board '{name}': {path} has {', '.join(boards)}")
    spec = {k: boards[name][k] for k in _SIZE_KEYS}
    spec.update({k: v for k, v in (overrides or {}).items() if v is not None})
    spec["legacy_pattern"] = bool(spec["legacy_pattern"])
    return name, spec


def add_board_args(ap):
    ap.add_argument("--board", default=None,
                    help="a measured board from boards/boards.json (default: its 'default' entry)")
    # only to override the measured values of --board
    ap.add_argument("--squares-x", type=int, default=None)
    ap.add_argument("--squares-y", type=int, default=None)
    ap.add_argument("--square-length", type=float, default=None, help="metres, MEASURED, overrides --board")
    ap.add_argument("--marker-length", type=float, default=None, help="metres, overrides --board")
    ap.add_argument("--dictionary", default=None)
    ap.add_argument("--legacy-pattern", action=argparse.BooleanOptionalAction, default=None)


def board_spec(args):
    name, spec = resolve_board(args.board, {k: getattr(args, k) for k in _SIZE_KEYS})
    print(f"board '{name}': {spec['squares_x']}x{spec['squares_y']}, square "
          f"{spec['square_length'] * 1000:.2f} mm, marker {spec['marker_length'] * 1000:.2f} mm")
    return spec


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
