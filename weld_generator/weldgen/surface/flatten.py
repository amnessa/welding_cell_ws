"""A table top is flat: take the slow rise of a reconstructed one out of its height map.

Measured 2026-12-19 on the cell table (a flat plywood sheet with an engraved 50 mm grid): after
the plane fit the reconstructed table top is not a plane. It runs from -1.5 mm on one long
side to +8 mm at the other, and the small ChArUco board, lying flat in a corner 1 m from the
board that defines z = 0, triangulates 7.7 mm above it. The rise is the reconstruction's (a
phone's video, intrinsics fitted by SfM), not the table's. Where it crossed the 5 mm snap it
became "objects": a band of square steps along the plywood's edge and a lumpy plateau under
the board.

`table_swell` estimates that rise from the heights themselves - the low level of every 40 mm
block, a median over 3 x 3 blocks so that an object is not taken for it, smoothed - and the
dense step subtracts it BEFORE anything is snapped or called raised.

What this costs: a LOW, WIDE thing (under `max_dev_mm` high, more than about 100 mm across - a
sheet of steel lying on the table) is taken as table top and comes out flat. Its texture
stays. numpy and scipy only: the dense step runs in Isaac Sim's python, which has no OpenCV.
"""
from __future__ import annotations

import warnings

import numpy as np
from scipy import ndimage


def table_swell(h: np.ndarray, ok: np.ndarray, cell_mm: float, block_mm: float = 40.0, low_pct: float = 30.0,
                median_blocks: int = 3, max_dev_mm: float = 15.0, min_share: float = 0.25) -> np.ndarray:
    """The slow part of a table top's height, per cell (mm), to subtract from `h`.

    h    heights above the fitted table plane, mm, nothing snapped
    ok   cells whose height is evidence: seen, voted for, and within `max_dev_mm` of the plane
         (the caller decides; cells further off are objects, or the floor)
    """
    h = np.asarray(h, np.float64); ok = np.asarray(ok, bool) & (np.abs(h) < max_dev_mm)
    nb = max(int(round(block_mm / cell_mm)), 2); Hg, Wg = h.shape
    Hb, Wb = -(-Hg // nb), -(-Wg // nb)
    pad = np.full((Hb * nb, Wb * nb), np.nan); pad[:Hg, :Wg] = np.where(ok, h, np.nan)
    blk = pad.reshape(Hb, nb, Wb, nb).transpose(0, 2, 1, 3).reshape(Hb, Wb, nb * nb)
    cnt = np.isfinite(blk).sum(-1)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")                       # all-NaN blocks: off the table
        low = np.nanpercentile(blk, low_pct, axis=-1)         # the table between what lies on it
        low[cnt < min_share * nb * nb] = np.nan
        low = ndimage.generic_filter(low, np.nanmedian, size=median_blocks, mode="constant", cval=np.nan)
    have = np.isfinite(low)
    if not have.any():
        return np.zeros((Hg, Wg))
    idx = ndimage.distance_transform_edt(~have, return_distances=False, return_indices=True)
    low = ndimage.gaussian_filter(low[tuple(idx)], 1.0, mode="nearest")
    full = ndimage.zoom(low, nb, order=1, mode="nearest", grid_mode=True)[:Hg, :Wg]
    return np.clip(full, -max_dev_mm, max_dev_mm)


def disc(cells: int) -> np.ndarray:
    """A round footprint `cells` across (odd), for the opening that drops raised specks."""
    k = int(cells) | 1; c = (k - 1) / 2.0
    yy, xx = np.mgrid[:k, :k]
    return ((xx - c) ** 2 + (yy - c) ** 2) <= (k / 2.0) ** 2


def drop_specks(h: np.ndarray, valid: np.ndarray, cell_mm: float, min_area_mm2: float = 700.0,
                min_median_mm: float = 8.0) -> tuple[np.ndarray, int]:
    """Put raised regions that are too small or barely raised back on the table top; returns (h, cells).

    On the cell table the plain inside of every engraved square reads a few mm high, and where
    that passes the snap a round bump of 18-30 mm is left: 270-650 mm2. A nut or a bolt is the
    same size and goes with them (it stays in the texture). What is long stays: a 20 mm wide
    bracket is 1400 mm2 and more.

    Barely raised: a region whose median height is under `min_median_mm` is the table top a
    little over the snap - what was left of the cell table's rise at its very edge and around
    the board in its corner had a median of 6 mm; everything that is an object there has 9 mm
    and more. A flat thing that thin (a hex key, a steel rule) goes with it.
    """
    raised = np.asarray(valid, bool) & (np.asarray(h) > 0)
    lab, n = ndimage.label(raised)
    if not n:
        return h, 0
    drop = np.bincount(lab.ravel(), minlength=n + 1)[1:] * cell_mm * cell_mm < min_area_mm2
    if min_median_mm:
        drop |= np.asarray(ndimage.median(h, lab, index=np.arange(1, n + 1))) < min_median_mm
    gone = np.concatenate([[False], drop])[lab]
    return np.where(gone, 0.0, h), int(gone.sum())
