"""ChArUco boards as metric references in a video frame (surface reconstruction, 2026-12-18).

The measured boards live in `camera_calibration/boards/boards.json` (caliper sizes, legacy
pattern, DICT_4X4_250). Both boards start at marker id 0, so two boards in one frame share
ids 0-7: markers are first grouped into spatial clusters (one cluster = one board), then each
cluster is assigned to the board whose layout its marker corners fit with the lower homography
error; a cluster holding an id only the 6x5 board has (8-14) is that board without a test.

Only the MARKER corners are used (four per marker, sub-pixel refined): they are what the
reconstruction triangulates for scale and for the table plane, and they need no chessboard
interpolation, which is fragile on a 478-line video.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

UPSCALE = 2.0
UPSCALE_BELOW_PX = 1300      # frames narrower than this are upscaled before detection
BOARDS_JSON = Path(__file__).resolve().parents[3] / "camera_calibration" / "boards" / "boards.json"


def load_boards(names=("6x5", "4x4"), path: Path = BOARDS_JSON) -> dict:
    """{name: {"board": cv2.aruco.CharucoBoard, "corners_mm": {marker id: (4, 3) mm}, ...}}."""
    spec = json.loads(Path(path).read_text())["boards"]
    out = {}
    for n in names:
        b = spec[n]
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, b["dictionary"]))
        board = cv2.aruco.CharucoBoard((b["squares_x"], b["squares_y"]), b["square_length"], b["marker_length"], d)
        board.setLegacyPattern(bool(b.get("legacy_pattern", False)))
        corners = {int(i): np.asarray(c, float).reshape(4, 3) * 1000.0
                   for i, c in zip(np.asarray(board.getIds()).ravel(), board.getObjPoints())}
        out[n] = {"board": board, "corners_mm": corners, "dictionary": b["dictionary"],
                  "square_mm": b["square_length"] * 1000.0, "marker_mm": b["marker_length"] * 1000.0,
                  "size_mm": (b["squares_x"] * b["square_length"] * 1000.0, b["squares_y"] * b["square_length"] * 1000.0)}
    return out


def _detector(dictionary: str):
    # the smallest dictionary of the family that holds the boards' ids (0-14): the predefined
    # 4X4 dictionaries are prefixes of one another, and the smaller one corrects more bit
    # errors - on a compressed 478-line video DICT_4X4_250 loses most of a board it can read
    if dictionary.startswith("DICT_4X4_"):
        dictionary = "DICT_4X4_50"
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 5
    # measured on the 848x478 WhatsApp videos (2026-12-18): with the defaults a board filling a
    # third of the frame gave 2 of 15 markers; on the frame upscaled x2 (`UPSCALE`), with wider
    # threshold windows and a larger ignored cell margin it gives all 15. The looser bit
    # correction admits false markers; the board-layout fit in `detect_boards` rejects them.
    p.adaptiveThreshWinSizeMin = 3; p.adaptiveThreshWinSizeMax = 83; p.adaptiveThreshWinSizeStep = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.2
    p.errorCorrectionRate = 1.0
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), p)


def _clusters(centres: np.ndarray, sizes: np.ndarray, reach: float = 3.5) -> list[list[int]]:
    n = len(centres); seen = [False] * n; out = []
    for s in range(n):
        if seen[s]:
            continue
        comp, todo = [], [s]; seen[s] = True
        while todo:
            i = todo.pop(); comp.append(i)
            for j in range(n):
                if not seen[j] and np.linalg.norm(centres[i] - centres[j]) < reach * max(sizes[i], sizes[j]):
                    seen[j] = True; todo.append(j)
        out.append(comp)
    return out


def _fit_error(board: dict, ids, corners) -> float:
    """RMS pixel error of the marker corners under the best homography from the board plane."""
    src = np.concatenate([board["corners_mm"][i][:, :2] for i in ids]).astype(np.float32)
    dst = np.concatenate(corners).astype(np.float32)
    H, _ = cv2.findHomography(src, dst, 0)
    if H is None:
        return np.inf
    proj = cv2.perspectiveTransform(src[None], H)[0]
    return float(np.sqrt(np.mean(np.sum((proj - dst) ** 2, axis=1))))


def detect_boards(image_bgr: np.ndarray, boards: dict, max_fit_frac: float = 0.15) -> dict:
    """{board name: {marker id: (4, 2) pixel corners}} for the boards seen in the frame.

    A cluster needs two markers (one marker's four corners fit any board's layout exactly).
    The fit is a plain homography, so a wide lens leaves a few pixels of error on the right
    board: the limit is `max_fit_frac` of the cluster's marker size in pixels, far below the
    error of the wrong layout (whole squares)."""
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr
    dictionary = next(iter(boards.values()))["dictionary"]
    k = UPSCALE if gray.shape[1] < UPSCALE_BELOW_PX else 1.0          # a 1080p frame is read as it is
    up = cv2.resize(gray, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC) if k != 1.0 else gray
    corners, ids, _ = _detector(dictionary).detectMarkers(up)
    if ids is None:
        return {}
    ids = [int(i) for i in ids.ravel()]
    # pixel centres: x_small = (x_up + 0.5) / k - 0.5
    corners = [(np.asarray(c, float).reshape(4, 2) + 0.5) / k - 0.5 for c in corners]
    centres = np.array([c.mean(0) for c in corners])
    sizes = np.array([np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)) for c in corners])
    out: dict = {}
    for comp in _clusters(centres, sizes):
        cid = [ids[i] for i in comp]
        if len(comp) < 2 or len(set(cid)) != len(cid):
            continue
        best, err = None, np.inf
        for name, b in boards.items():
            if not all(i in b["corners_mm"] for i in cid):
                continue
            e = _fit_error(b, cid, [corners[i] for i in comp])
            if e < err:
                best, err = name, e
        if best is None or err > max_fit_frac * float(np.median(sizes[comp])) or best in out:
            continue
        out[best] = {ids[i]: corners[i] for i in comp}
    return out
