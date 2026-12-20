"""`weldgen/surface/flatten.py`: a table top is flat (numpy and scipy only; any of the venvs).

Claims: the slow rise a reconstruction leaves on a flat table is found and, once subtracted,
the table is within the 5 mm snap everywhere while what lies on it keeps its height; a low
sheet wider than about 100 mm is taken as table (the stated cost); raised regions the size of
a nut go back on the table top and a narrow, long object does not; the footprint is round.
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.surface.flatten import disc, drop_specks, table_swell  # noqa: E402

R = 2.0          # mm per cell


def _table(seed=0):
    """600 x 800 mm of table top as the cell table's came out: -1.5 mm on one side, +8 mm at the
    other (most of it in the last 150 mm), heights in 2 mm steps, every 50 mm square's inside high."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[:300, :400] * R
    rise = -1.5 + 9.5 * np.clip((xx - 450.0) / 350.0, 0.0, 1.0) ** 1.5
    inside = ((xx % 50.0 > 12.0) & (xx % 50.0 < 38.0) & (yy % 50.0 > 12.0) & (yy % 50.0 < 38.0)) * 2.0
    h = np.round((rise + inside + rng.normal(0.0, 0.4, xx.shape)) / 2.0) * 2.0
    return xx, yy, rise, h


def test_the_slow_rise_is_found_and_objects_keep_their_height():
    xx, yy, rise, h = _table()
    bar = (np.abs(xx - 700.0) < 10.0) & (np.abs(yy - 300.0) < 100.0)            # 20 x 200 mm, 30 mm high, on the high side
    clamp = (np.abs(xx - 200.0) < 60.0) & (np.abs(yy - 150.0) < 10.0)           # 120 x 20 mm, 12 mm high
    h = h + 30.0 * bar + 12.0 * clamp
    ok = np.ones_like(bar)
    assert (h[~bar & ~clamp] > 5.0).mean() > 0.10                                # before: a band of "objects"
    sw = table_swell(h, ok, R)
    flat = h - sw
    top = ~bar & ~clamp
    assert (np.abs(flat[top]) <= 5.0).mean() > 0.995                             # after: the table is the table
    assert np.abs(sw - rise)[top].max() < 4.0 and np.abs(sw - rise)[top].mean() < 1.5
    assert abs(np.median(flat[bar]) - 30.0) < 2.5 and abs(np.median(flat[clamp]) - 12.0) < 2.5
    assert np.abs(sw).max() <= 15.0


def test_cells_without_evidence_do_not_bend_it_and_an_empty_map_is_zero():
    xx, yy, rise, h = _table(1)
    ok = np.ones(h.shape, bool)
    floor = xx < 100.0                                                           # off the table: wild heights, no evidence
    h = np.where(floor, -400.0 + 300.0 * np.sin(yy / 7.0), h); ok &= ~floor
    sw = table_swell(h, ok, R)
    assert np.isfinite(sw).all() and np.abs(sw).max() <= 15.0
    assert np.abs(sw - rise)[~floor & (xx > 180.0)].mean() < 1.5
    assert not table_swell(h, np.zeros_like(ok), R).any()


def test_a_low_wide_sheet_is_taken_as_table():
    xx, yy, rise, h = _table(2)
    sheet = (np.abs(xx - 250.0) < 110.0) & (np.abs(yy - 300.0) < 110.0)          # 220 x 220 mm, 6 mm
    h = h + 6.0 * sheet
    flat = h - table_swell(h, np.ones_like(sheet), R)
    core = (np.abs(xx - 250.0) < 40.0) & (np.abs(yy - 300.0) < 40.0)
    assert np.abs(np.median(flat[core])) < 2.5


def test_specks_go_back_on_the_table_and_a_long_object_stays():
    h = np.zeros((200, 200)); valid = np.ones_like(h, bool)
    yy, xx = np.mgrid[:200, :200] * R
    nut = (xx - 100.0) ** 2 + (yy - 100.0) ** 2 < 11.0 ** 2                      # 22 mm across: 380 mm2
    bracket = (np.abs(xx - 300.0) < 10.0) & (np.abs(yy - 200.0) < 40.0)          # 20 x 80 mm: 1600 mm2
    ridge = (np.abs(xx - 150.0) < 60.0) & (np.abs(yy - 330.0) < 8.0)             # 120 x 16 mm, barely over the snap
    h[nut] = 9.0; h[bracket] = 12.0; h[10, 10] = 20.0; h[ridge] = 6.0; h[165, 75] = 9.0
    out, n = drop_specks(h, valid, R)
    assert n == int(nut.sum()) + 1 + int(ridge.sum()) and not out[nut].any() and out[10, 10] == 0.0 and not out[ridge].any()
    assert (out[bracket] == 12.0).all()
    assert (drop_specks(h, valid, R, min_median_mm=0.0)[0][ridge] > 0).all()
    assert drop_specks(np.zeros((8, 8)), np.ones((8, 8), bool), R)[1] == 0


def test_the_footprint_is_round():
    d = disc(9)
    assert d.shape == (9, 9) and d[4, 4] and d[4, 0] and d[0, 4] and not d[0, 0] and not d[8, 8]
    assert (d == d.T).all() and (d == d[::-1]).all()
    assert disc(8).shape == (9, 9)
