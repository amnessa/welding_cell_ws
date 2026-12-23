"""ISO 2553:2013 welding symbol per seam - `weldgen/symbols.py`, schema 2.4.1."""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from weldgen.config import load_config  # noqa: E402
from weldgen.scene import SceneRejected, generate_scene  # noqa: E402
from weldgen.symbols import ELEMENTARY, RULE_VERSION, weld_symbol  # noqa: E402

try:
    import jsonschema
except ImportError:                                   # pragma: no cover
    jsonschema = None
SCHEMA = json.loads((ROOT / "docs" / "scene.schema.json").read_text())

FIT = {"root_gap_mm": 1.5, "throat_thickness_mm": 4.2,
       "linear_misalignment_mm": 0.0, "angular_misalignment_deg": 0.0}


def _seam(cls, faces=("A:+w", "B:+w"), **kw):
    return {"seam_class": cls, "face_pair": list(faces), "weldable": True,
            "matches_joint_type": True, **kw}


def _joint(jt, **kw):
    return {"type": jt, "prep": "square", "groove": None, **kw}


def _groove(kind, ref, angle=50.0):
    return {"kind": kind, "iso_ref": ref, "groove_included_angle_deg": angle,
            "bevel_deg_per_side": angle / 2, "root_face_mm": 1.5, "radius_mm": None}


@pytest.mark.parametrize("jt,cls,name", [
    ("T", "fillet", "fillet"),              # ISO 9692-1 3.1.1
    ("corner", "fillet", "fillet"),         # 3.1.3, the inside weld
    ("corner", "edge", "fillet"),           # the outside weld: ISO 2553 Annex B, 9692-1 4.1.1
    ("lap", "lap_toe", "fillet"),           # 3.1.2
    ("edge", "lap_toe", "fillet"),          # a toe of the stacked pair
    ("edge", "edge", "edge"),               # Table 1 no. 19
    ("butt", "butt", "square_butt"),        # 1.2.1 / 2.1
])
def test_the_elementary_symbol_follows_seam_class_and_joint_type(jt, cls, name):
    b = weld_symbol(_joint(jt), FIT, _seam(cls))
    assert (b["elementary"], b["table_1_no"]) == (name, ELEMENTARY[name])
    assert b["rule_version"] == RULE_VERSION and b["side"] == "arrow"
    assert b["all_around"] is False
    assert set(b["tail"].values()) == {None}          # process, position: not modelled


def test_dimensions_follow_clause_5_and_6():
    # 5.5.1: a fillet carries the nominal throat, letter a
    b = weld_symbol(_joint("T"), FIT, _seam("fillet"))
    assert b["size"] == {"letter": "a", "mm": 4.2}
    assert b["root_gap_mm"] is None and b["groove_angle_deg"] is None
    # 5.4.1: a butt weld without a dimension is full penetration; 6.2: its gap may be given
    b = weld_symbol(_joint("butt"), FIT, _seam("butt"))
    assert b["size"] is None and b["root_gap_mm"] == 1.5 and b["groove_angle_deg"] is None
    # 5.10: an edge weld's dimension is its weld metal thickness, which is not modelled
    assert weld_symbol(_joint("edge"), FIT, _seam("edge"))["size"] is None


@pytest.mark.parametrize("kind,ref,name,angle", [
    ("single_V", "1.3", "single_V_butt", 50.0),
    ("single_V", "1.5", "single_V_butt_broad_root_face", 60.0),
    ("single_bevel", "1.9.1", "single_bevel_butt", 45.0),
    ("single_U", None, "single_U_butt", None),        # 6.4: no angle for a U
])
def test_a_grooved_butt_takes_its_preparations_symbol_and_side(kind, ref, name, angle):
    j = _joint("butt", prep=kind, groove=_groove(kind, ref, angle or 20.0))
    top = weld_symbol(j, FIT, _seam("butt", ("A:+w", "B:+w")))
    root = weld_symbol(j, FIT, _seam("butt", ("A:-w", "B:-w")))
    assert top["elementary"] == root["elementary"] == name
    assert top["table_1_no"] == ELEMENTARY[name]
    assert top["groove_angle_deg"] == angle
    # 4.7.2.1: the groove opens on +w, so the -w seam sees the weld from the other side
    assert (top["side"], root["side"]) == ("arrow", "other")
    # a square butt has no such side
    sq = weld_symbol(_joint("butt"), FIT, _seam("butt", ("A:-w", "B:-w")))
    assert sq["side"] == "arrow"


def test_weld_all_around_is_for_a_closed_seam_on_a_non_circular_section():
    """4.5.2: "Welds extending around the circumference of a circular section ... do not
    require the use of the weld all-around symbol"."""
    for fam, want in (("rounded_rect", True), ("circle", False), ("ellipse", False),
                      ("saddle", False)):
        b = weld_symbol(_joint("T", seam_family=fam), FIT, _seam("fillet", closed=True))
        assert b["all_around"] is want, fam
    open_ = weld_symbol(_joint("T", seam_family="swept_path"), FIT,
                        _seam("fillet", closed=False))
    assert open_["all_around"] is False


def test_a_seam_that_is_not_a_weld_of_the_joint_has_no_symbol():
    assert weld_symbol(_joint("butt"), FIT, _seam("lap_toe", matches_joint_type=False,
                                                  weldable=False)) is None
    assert weld_symbol(_joint("T"), FIT, _seam("fillet", weldable=False)) is None
    assert weld_symbol(_joint("T"), FIT, _seam("fillet", matches_joint_type=False)) is None


def _first(cfg_name, start=2_000_000, want=lambda s: True):
    cfg = load_config(str(ROOT / "configs" / cfg_name))
    for seed in range(start, start + 200):
        try:
            s, a = generate_scene(cfg, seed)
        except SceneRejected:
            continue
        if want(s):
            return s, a
    raise AssertionError(f"no scene from {cfg_name}")


@pytest.mark.parametrize("cfg_name,want", [
    ("bench6a_T.yaml", lambda s: True),
    ("bench6a_corner.yaml", lambda s: True),
    ("bench6a_edge.yaml", lambda s: True),
    ("grooved_butt.yaml", lambda s: s["joint"]["prep"] != "square"),
])
def test_generated_scenes_carry_the_symbol_and_validate(cfg_name, want):
    s, _ = _first(cfg_name, want=want)
    assert s["schema_version"] == "2.6.0"
    welds = [m for m in s["seams"] if m["weldable"] and m["matches_joint_type"]]
    assert welds
    for m in s["seams"]:
        assert (m["iso_2553"] is not None) == (m in welds)
        if m["iso_2553"]:
            assert m["iso_2553"] == weld_symbol(s["joint"], s["fit"], m)
            if m["iso_2553"]["size"]:
                assert m["iso_2553"]["size"]["mm"] == s["fit"]["throat_thickness_mm"]
    if jsonschema is not None:
        jsonschema.validate(s, SCHEMA)
        bad = copy.deepcopy(s)
        next(m for m in bad["seams"] if m["iso_2553"])["iso_2553"]["elementary"] = "plug"
        with pytest.raises(jsonschema.ValidationError):
            jsonschema.validate(bad, SCHEMA)


@pytest.mark.parametrize("stored, name, version", [
    ("stereo_good", "stereo_good", "2.4.1"),   # the symbols alone: the version that introduced them
    ("d435i", "d435", "2.6.0"),                # and the profile's new name: the version that has it
])
def test_relabel_writes_the_symbols_on_a_scene_stored_before_them(stored, name, version):
    from relabel_derived import relabel
    now, _ = _first("bench6a_corner.yaml")
    now["noise_model"]["profile"] = name
    old = copy.deepcopy(now)
    old["schema_version"] = "2.4.0"
    old["noise_model"]["profile"] = stored
    for m in old["seams"]:
        del m["iso_2553"]
    changed = relabel(old)
    assert set(changed) == ({"iso_2553"} if stored == name
                            else {"iso_2553", "noise_model.profile", "schema_version"})
    # a relabelled scene claims the version its labels need, not the generator's
    assert old["schema_version"] == version and now.pop("schema_version") == "2.6.0"
    assert {k: v for k, v in old.items() if k != "schema_version"} == now
    assert relabel(old) == {}                          # idempotent
