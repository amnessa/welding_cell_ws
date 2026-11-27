"""admittance_control/hand_check.py: ruler and angle-gauge readings at the pen's dots.

A plate with a square post on it, REGISTERED at one place and REALLY standing somewhere
else. The pen's dots and the ruler readings (dot to the seam root, along the surface the dot
is on) are made from the real parts; the module must return the difference - including the two things a contact alone cannot see: a wall that is
farther away than registered, and the post's turn about the vertical.
"""
from __future__ import annotations

import json
import pathlib
import sys
from types import SimpleNamespace

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from admittance_control import hand_check as hc  # noqa: E402


class _Box:
    """A box 0..dims (m): signed distance (+ outside) and the outward normal."""

    def __init__(self, dims):
        self.h = np.asarray(dims, float) / 2.0

    def sdf(self, p):
        p = np.atleast_2d(p) - self.h
        q = np.abs(p) - self.h
        out = np.maximum(q, 0.0)
        sd = np.linalg.norm(out, axis=1) + np.minimum(q.max(axis=1), 0.0)
        n = np.zeros_like(p)
        for k in range(len(p)):
            if np.linalg.norm(out[k]) > 1e-12:
                n[k] = np.sign(p[k]) * out[k] / np.linalg.norm(out[k])
            else:                                           # on or inside: the nearest face
                a = int(np.argmax(q[k]))
                n[k, a] = np.sign(p[k, a]) or 1.0
        return sd, n


def _rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _T(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


PLATE = SimpleNamespace(name="plate.ply", shape=_Box([0.2, 0.2, 0.005]))
POST = SimpleNamespace(name="post.ply", shape=_Box([0.04, 0.04, 0.1]))
PARTS = [PLATE, POST]
REG = [_T(), _T(t=(0.08, 0.08, 0.005))]


def _real(shift_mm=(2.0, -1.0), turn_deg=0.5, plate_up_mm=0.5):
    """The post moved and turned about its own centre, the plate (and the post on it) higher."""
    c = np.array([0.10, 0.10, 0.0])
    R = _rz(turn_deg)
    t = c + R @ (np.array([0.08, 0.08, 0.005]) - c) + np.r_[np.asarray(shift_mm) / 1000.0, plate_up_mm / 1000.0]
    return [_T(t=(0, 0, plate_up_mm / 1000.0)), _T(R, t)]


FACES = ((0, +1), (0, -1), (1, +1), (1, -1))                            # +x, -x, +y, -y wall of the post


def _mark(real, axis, sign, along, where, on_plate_mm=1.5, on_wall_mm=2.0):
    """One tack at a wall of the post: the REGISTERED root it aimed at, the pen's axis (45 deg
    into the corner), the dot where the pen REALLY stopped, and what a person would write."""
    foot = np.array([0.02, 0.02, 0.0]); foot[axis] += sign * 0.02; foot[1 - axis] += along   # the wall's foot, post frame
    aim = REG[1][:3, :3] @ foot + REG[1][:3, 3]
    pen = np.zeros(3); pen[axis] = -sign; pen[2] = -1.0
    loc = foot.copy()
    if where == "plate":
        loc[axis] += sign * on_plate_mm / 1000.0
    elif where == "wall":
        loc[2] = on_wall_mm / 1000.0
    c = real[1][:3, :3] @ loc + real[1][:3, 3]
    mark = {"contact": True, "tip_contact_m": c.tolist(), "point_m": aim.tolist(), "axis_m": (pen / np.sqrt(2)).tolist()}
    entry = {"plate": ("plate.ply", on_plate_mm), "wall": ("post.ply", on_wall_mm), "root": ("root", 0.0)}[where]
    return mark, entry


def _dots(real, along=(+0.015, -0.015), where=("plate", "wall")):
    """Two dots per wall, 15 mm either side of its middle: one on the plate 1.5 mm from the
    real wall, one on the wall 2 mm above the real plate."""
    marks, entries = [], []
    for face, (axis, sign) in enumerate(FACES):
        for a, w in zip(along, where):
            m, e = _mark(real, axis, sign, a, w)
            m.update(tack_id=len(marks), seam_id=face)
            marks.append(m); entries.append(e)
    return {"marks": marks}, entries


def _filled(doc, entries, angle=None):
    sheet = hc.make_sheet(doc, PARTS, REG, "tack_marks_x.json")
    for t, (on, d) in zip(sheet["tacks"], entries):
        t["dot_is_on"], t["to_root_mm"], t["open_angle_deg"] = on, d, angle
    return sheet


def test_the_empty_sheet_lists_every_dot_and_predicts_nothing():
    doc, _ = _dots(_real())
    doc["marks"].insert(2, {"contact": False, "tip_contact_m": None, "tack_id": 99})    # a descent that found nothing
    sheet = hc.make_sheet(doc, PARTS, REG, "tack_marks_x.json")
    assert len(sheet["tacks"]) == 8 and all(t["mark"] != 2 for t in sheet["tacks"])
    for t in sheet["tacks"]:
        assert t["parts"] == ["plate.ply", "post.ply"]
        assert t["dot_is_on"] is None and t["to_root_mm"] is None and t["open_angle_deg"] is None
    assert "registered" not in json.dumps(sheet) and "predicted" not in json.dumps(sheet)   # the measurement stays blind
    assert hc.evaluate(sheet, doc, PARTS, REG) == []                                        # nothing filled: nothing claimed


def test_the_ruler_sees_a_wall_that_is_farther_than_registered():
    """The case a contact alone misses: the post really stands 3 mm farther in +x. The dot
    beside its -x wall lands on the plate, UNDER the registered post; the contact says the
    plate is right and nothing more."""
    real = _real(shift_mm=(3.0, 0.0), turn_deg=0.0, plate_up_mm=0.0)
    doc, entries = _dots(real)
    k = 2                                                               # the plate dot beside the -x wall
    assert hc.part_distance(POST, REG[1], np.array(doc["marks"][k]["tip_contact_m"]))[0] <= 0.0   # under the registered post
    rows = [r for r in hc.evaluate(_filled(doc, entries), doc, PARTS, REG) if r["mark"] == k]
    plate = next(r for r in rows if r["part"] == "plate.ply")
    post = next(r for r in rows if r["part"] == "post.ply")
    assert plate["error_mm"] == pytest.approx(0.0, abs=1e-6)            # all the contact knows
    # the real -x wall is 3 mm in +x of the registered one: 3 mm INSIDE its outward (-x) side
    assert post["error_mm"] == pytest.approx(-3.0, abs=1e-6) and post["normal"] == pytest.approx([-1.0, 0, 0])
    # and the wall on the other side shows the same shift the other way round
    other = next(r for r in hc.evaluate(_filled(doc, entries), doc, PARTS, REG) if r["mark"] == 0 and r["part"] == "post.ply")
    assert other["error_mm"] == pytest.approx(+3.0, abs=1e-6)


def test_shift_and_turn_of_the_post_are_recovered_from_eight_dots():
    real = _real(shift_mm=(2.0, -1.0), turn_deg=0.5, plate_up_mm=0.5)
    doc, entries = _dots(real)
    rows = hc.evaluate(_filled(doc, entries), doc, PARTS, REG)
    assert sum(r["part"] == "post.ply" for r in rows) == 8 and sum(r["part"] == "plate.ply" for r in rows) == 8
    f = hc.fit_part(rows, "post.ply")
    assert f["rank"] == 3 and f["turn_determined"]                      # x, y and the turn; its height and lean: not by root dots
    assert f["shift_mm"][:2] == pytest.approx([2.0, -1.0], abs=0.05)
    assert f["turn_about_vertical_deg"] == pytest.approx(0.5, abs=0.02)
    assert f["rms_after_mm"] < 0.03 < f["rms_before_mm"]
    # dots only 15 mm either side of a 40 mm post: the turn is known to about +-0.7 deg at 0.5 mm per reading
    assert 0.5 < f["turn_sd_deg"] < 0.9 and max(f["shift_sd_mm"][:2]) < 0.3 and f["shift_sd_mm"][2] < 1e-9
    g = hc.fit_part(rows, "plate.ply")
    assert g["shift_mm"][2] == pytest.approx(0.5, abs=0.02) and not g["turn_determined"]
    assert abs(g["lean_deg"]) < 0.02


def test_one_dot_in_the_middle_of_each_wall_cannot_see_the_turn():
    """Four tacks, four readings: the shift comes out, the turn does not - a turn about the
    centre slides each wall's middle along itself."""
    real = _real(shift_mm=(2.0, -1.0), turn_deg=0.5, plate_up_mm=0.0)
    doc, entries = _dots(real, along=(0.0,), where=("plate",))
    f = hc.fit_part(hc.evaluate(_filled(doc, entries), doc, PARTS, REG), "post.ply")
    assert f["n"] == 4 and f["rank"] == 2 and not f["turn_determined"]
    assert f["shift_mm"][:2] == pytest.approx([2.0, -1.0], abs=0.05)
    # two dots on ONE wall are enough for the turn
    doc2, entries2 = _dots(real, along=(+0.015, -0.015), where=("plate", "plate"))
    doc2["marks"], entries2 = doc2["marks"][:2] + doc2["marks"][4:6], entries2[:2] + entries2[4:6]   # the +x and the +y wall
    f2 = hc.fit_part(hc.evaluate(_filled(doc2, entries2), doc2, PARTS, REG), "post.ply")
    assert f2["turn_determined"] and f2["turn_about_vertical_deg"] == pytest.approx(0.5, abs=0.03)


def test_a_dot_in_the_root_counts_for_both_parts():
    real = _real(shift_mm=(1.0, 0.0), turn_deg=0.0, plate_up_mm=0.4)
    doc, entries = _dots(real, along=(0.0,), where=("root",))
    rows = hc.evaluate(_filled(doc, entries), doc, PARTS, REG)
    first = [r for r in rows if r["mark"] == 0]
    assert {r["part"]: round(r["error_mm"], 6) for r in first} == {"plate.ply": 0.4, "post.ply": 1.0}


def test_the_angle_gauge_reads_the_lean_the_dots_cannot():
    assert hc.open_angle_deg(np.array([0, 0, 1.0]), np.array([1.0, 0, 0])) == pytest.approx(90.0)
    lean = np.radians(2.0)                                              # the wall leans AWAY from the pen: its normal tips up
    assert hc.open_angle_deg(np.array([0, 0, 1.0]), np.array([np.cos(lean), 0, np.sin(lean)])) == pytest.approx(92.0)
    doc, entries = _dots(_real(shift_mm=(0, 0), turn_deg=0.0, plate_up_mm=0.0))
    sheet = _filled(doc, entries, angle=91.2)
    for t in sheet["tacks"]:
        t["dot_is_on"] = t["to_root_mm"] = None                         # the gauge alone, no ruler
    rows = hc.evaluate(sheet, doc, PARTS, REG)
    assert len(rows) == 8 and all(r["kind"] == "angle" and r["error_deg"] == pytest.approx(90.0 - 91.2) for r in rows)


def test_the_same_readings_score_any_other_poses():
    """The view study: the dots and the ruler readings stay, the poses under test change."""
    real = _real()
    doc, entries = _dots(real)
    rows = hc.evaluate(_filled(doc, entries), doc, PARTS, REG)
    assert hc.score_mm(rows, REG) == pytest.approx([r["error_mm"] for r in rows if r["kind"] == "distance"])
    assert np.abs(hc.score_mm(rows, REG)).max() > 1.5
    assert np.abs(hc.score_mm(rows, real)).max() < 0.03                 # the true poses: nothing left


def test_the_gauge_readings_score_any_other_poses_too():
    """A post that really leans 2 deg about the y axis: the registered (upright) joint is 2 deg
    off on the two walls square to the lean and right on the other two; the true poses: 0."""
    lean = np.radians(2.0)
    Ry = np.array([[np.cos(lean), 0, np.sin(lean)], [0, 1, 0], [-np.sin(lean), 0, np.cos(lean)]])
    real = [REG[0], _T(Ry, REG[1][:3, 3])]
    doc, entries = _dots(_real(shift_mm=(0, 0), turn_deg=0.0, plate_up_mm=0.0), along=(0.0,), where=("root",))
    sheet = _filled(doc, entries)
    for t, (axis, sign) in zip(sheet["tacks"], FACES):                  # what the gauge would read on the real post
        n_wall = np.zeros(3); n_wall[axis] = sign
        t["open_angle_deg"] = hc.open_angle_deg(np.array([0, 0, 1.0]), Ry @ n_wall)
    rows = hc.evaluate(sheet, doc, PARTS, REG)
    assert hc.score_deg(rows, REG) == pytest.approx([r["error_deg"] for r in rows if r["kind"] == "angle"])
    assert np.abs(hc.score_deg(rows, REG)) == pytest.approx([2.0, 2.0, 0.0, 0.0], abs=1e-3)
    assert hc.score_deg(rows, REG)[0] == pytest.approx(-hc.score_deg(rows, REG)[1])      # one side opens, the other closes
    assert np.abs(hc.score_deg(rows, real)).max() < 1e-6
    assert hc.score_deg([r for r in rows if r["kind"] == "distance"], REG).shape == (0,)


def test_a_wrong_entry_is_refused_not_guessed():
    doc, entries = _dots(_real())
    bad = _filled(doc, entries); bad["tacks"][0]["dot_is_on"] = "other.ply"
    with pytest.raises(KeyError):
        hc.evaluate(bad, doc, PARTS, REG)
    bad = _filled(doc, entries); bad["tacks"][0]["to_root_mm"] = None
    with pytest.raises(ValueError):
        hc.evaluate(bad, doc, PARTS, REG)
