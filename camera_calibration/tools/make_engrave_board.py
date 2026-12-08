#!/usr/bin/env python3
"""Write the two laser-engraving files of a ChArUco board (SVG, millimetres).

    python make_engrave_board.py --squares-x 7 --squares-y 7 --square-mm 31 --marker-mm 23

Two files go to boards/: `..._engrave_white.svg` holds the WHITE areas as shapes (engrave
these on a dark panel), `..._engrave_black.svg` the BLACK areas (engrave these where the
laser makes the surface darker). Every shape is a filled rectangle; the two files together
cover the board exactly once.

Before anything is written the shapes are drawn back into an image and checked: against
OpenCV's own picture of the same board, pixel by pixel, and by detecting the board in it at
the sizes the camera will see it.

The file's size is nominal. An engraved board is measured with calipers (like edge to like
edge) and only then entered in boards/boards.json.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

BOARDS = Path(__file__).resolve().parents[1] / "boards"


def board_of(nx, ny, square_mm, marker_mm, dictionary, legacy):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    b = cv2.aruco.CharucoBoard((nx, ny), square_mm / 1000.0, marker_mm / 1000.0, d)
    b.setLegacyPattern(bool(legacy))
    return b, d


def merge(cells):
    """Rectangles (x, y, w, h in cell units) covering the True cells of a 2-D mask: runs along
    each row, a run joined to the same run in the row below."""
    rects, started = [], {}                             # started: run (first column, width) -> its first row
    for r in range(cells.shape[0] + 1):
        runs, c = set(), 0
        row = cells[r] if r < cells.shape[0] else np.zeros(cells.shape[1], bool)
        while c < len(row):
            if row[c]:
                c0 = c
                while c < len(row) and row[c]:
                    c += 1
                runs.add((c0, c - c0))
            else:
                c += 1
        for run in [u for u in started if u not in runs]:        # a run that ended above this row
            r0 = started.pop(run)
            rects.append((run[0], r0, run[1], r - r0))
        for run in runs:
            started.setdefault(run, r)
    return rects


def shapes(board, dictionary, nx, ny, s, m):
    """(black rectangles, white rectangles), each (x, y, w, h) in mm, origin at the top left."""
    n = dictionary.markerSize + 2                      # cells across a marker, its border included
    pad, cell = (s - m) / 2.0, m / n
    ids = np.asarray(board.getIds()).reshape(-1)
    corners = [np.asarray(c).reshape(4, 3)[:, :2] * 1000.0 for c in board.getObjPoints()]
    in_square = {}
    for k, c in zip(ids, corners):                     # the square a marker sits in, from its own corners
        cx, cy = c.mean(0)
        i, j = int(cx // s), int(cy // s)
        assert np.allclose(c.min(0), [i * s + pad, j * s + pad], atol=1e-6), "marker not centred in its square"
        in_square[(i, j)] = int(k)
    assert len(in_square) == len(ids)
    black, white = [], []
    for j in range(ny):
        for i in range(nx):
            x, y = i * s, j * s
            if (i, j) not in in_square:
                black.append((x, y, s, s))
                continue
            white += [(x, y, s, pad), (x, y + s - pad, s, pad), (x, y + pad, pad, m), (x + s - pad, y + pad, pad, m)]
            bits = dictionary.generateImageMarker(in_square[(i, j)], n, borderBits=1) > 127
            for (c0, r0, w, h) in merge(~bits):
                black.append((x + pad + c0 * cell, y + pad + r0 * cell, w * cell, h * cell))
            for (c0, r0, w, h) in merge(bits):
                white.append((x + pad + c0 * cell, y + pad + r0 * cell, w * cell, h * cell))
    return black, white


def draw(rects, width_mm, height_mm, px_per_mm):
    """How often each pixel is covered by the rectangles."""
    img = np.zeros((int(round(height_mm * px_per_mm)), int(round(width_mm * px_per_mm))), np.int32)
    for x, y, w, h in rects:
        e = [v * px_per_mm for v in (x, y, x + w, y + h)]
        q = [int(round(v)) for v in e]
        assert np.allclose(e, q, atol=1e-6), "a rectangle edge is not on the pixel grid of the check"
        img[q[1]:q[3], q[0]:q[2]] += 1
    return img


def check(board, dictionary, black, white, nx, ny, s, m):
    """The shapes against OpenCV's picture of the board, and the board found in them."""
    n = dictionary.markerSize + 2
    scale = n                                           # px per mm: a marker cell is then m px, whole
    for v in (s * scale, (s - m) / 2.0 * scale):
        assert abs(v - round(v)) < 1e-9, "sizes do not land on the check's pixel grid: use whole millimetres"
    W, H = nx * s, ny * s
    kb, kw = draw(black, W, H, scale), draw(white, W, H, scale)
    assert kb.max() == 1 and kw.max() == 1 and np.all(kb + kw == 1), "the shapes overlap or leave a hole"
    ref = board.generateImage((int(round(W * scale)), int(round(H * scale))), marginSize=0, borderBits=1)
    assert np.array_equal(kw == 1, ref > 127), "the shapes are not OpenCV's board"
    detector = cv2.aruco.CharucoDetector(board)
    n_markers, n_corners = len(board.getIds()), (nx - 1) * (ny - 1)
    seen = []
    for px_per_mm in (3.0, 1.6, 1.0):                   # close up, 0.40 m and 0.63 m in the infrared image
        size = (int(round(W * px_per_mm)), int(round(H * px_per_mm)))
        small = cv2.resize((kw * 255).astype(np.uint8), size, interpolation=cv2.INTER_AREA)
        img = cv2.copyMakeBorder(small, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=90)
        corners, ids, mk, mk_ids = detector.detectBoard(img)
        got = (0 if mk_ids is None else len(mk_ids), 0 if ids is None else len(ids))
        seen.append((px_per_mm, got))
        assert got == (n_markers, n_corners), f"at {px_per_mm} px/mm: {got} of {(n_markers, n_corners)} found"
    return seen


def write(path, rects, W, H, note):
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:g}mm" height="{H:g}mm" viewBox="0 0 {W:g} {H:g}">',
             f"<!-- {note} -->"]
    lines += [f'<rect x="{x:.4f}" y="{y:.4f}" width="{w:.4f}" height="{h:.4f}" fill="#000"/>' for x, y, w, h in rects]
    lines.append("</svg>")
    Path(path).write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--squares-x", type=int, required=True)
    ap.add_argument("--squares-y", type=int, required=True)
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--marker-mm", type=float, required=True)
    ap.add_argument("--dictionary", default="DICT_4X4_250")
    ap.add_argument("--legacy-pattern", action=argparse.BooleanOptionalAction, default=True,
                    help="as the boards in boards.json (it only matters for an even number of rows)")
    ap.add_argument("--out-dir", default=str(BOARDS))
    args = ap.parse_args()
    nx, ny, s, m = args.squares_x, args.squares_y, args.square_mm, args.marker_mm
    board, dictionary = board_of(nx, ny, s, m, args.dictionary, args.legacy_pattern)
    black, white = shapes(board, dictionary, nx, ny, s, m)
    seen = check(board, dictionary, black, white, nx, ny, s, m)
    W, H = nx * s, ny * s
    what = (f"ChArUco {args.dictionary}, {nx}x{ny} squares, {'legacy' if args.legacy_pattern else 'new'} pattern, "
            f"square {s:g} mm, marker {m:g} mm, board {W:g} x {H:g} mm, marker ids 0-{len(board.getIds()) - 1}. Units: mm.")
    stem = Path(args.out_dir) / f"charuco_{nx}x{ny}_{s:g}mm_engrave"
    write(f"{stem}_black.svg", black, W, H, what + " Shapes = the BLACK areas (engrave these where the laser makes the "
                                                   "surface DARKER).")
    write(f"{stem}_white.svg", white, W, H, what + " Shapes = the WHITE areas (engrave these on a dark panel).")
    print(what)
    print(f"  {len(board.getIds())} markers, {(nx - 1) * (ny - 1)} inner corners, marker cell {m / (dictionary.markerSize + 2):.3f} mm, "
          f"white edge around a marker {(s - m) / 2:g} mm")
    print("  checked: the shapes cover the board once, equal OpenCV's picture, and the whole board is found at "
          + ", ".join(f"{p:g} px/mm" for p, _ in seen))
    print(f"  wrote {stem}_black.svg ({len(black)} shapes)\n        {stem}_white.svg ({len(white)} shapes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
