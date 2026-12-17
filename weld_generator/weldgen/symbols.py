"""ISO 2553:2013 welding symbol per seam - `seams[].iso_2553` (schema 2.4.1).

ISO 2553 is the drawing notation for a weld: an ELEMENTARY SYMBOL for its type
(Table 1), a cross-sectional DIMENSION to its left (clause 5), the SIDE of the reference
line it sits on (4.7.2.1), SUPPLEMENTARY symbols such as weld all-around (4.5.2), and a
TAIL for process, position, filler and required quality (4.8). The generator knew the
joint type, the preparation and the throat already; this module writes them in the
standard's terms, one block per weld seam.

A DERIVED label, like `iso_9692_ref` and `quality_level`: a function of what the scene
already records (joint type, preparation, seam class, face pair, throat, gap), so a
stored corpus takes it from `scripts/relabel_derived.py` with no regeneration, and this
module works on the scene's own JSON blocks, not on the builder's objects.

Which symbol, and from where (docs/SCHEMA.md 2.5.2 has the same table):

    seam_class  joint.type        elementary symbol (Table 1 no.)       basis
    ----------  ----------------  ------------------------------------  ----------------------
    fillet      T, corner         fillet (10)                           ISO 9692-1 3.1.1, 3.1.3
    lap_toe     lap, edge         fillet (10)                           ISO 9692-1 3.1.2;
                                                                        Annex B "Lap / Fillet"
    edge        corner (outside)  fillet (10)                           Annex B "Corner / Fillet,
                                                                        over 30 and under 135";
                                                                        ISO 9692-1 4.1.1
    edge        edge              edge (19)                             Table 1; Annex B "Edge,
                                                                        0 to 30"
    butt        butt, square      square butt (1)                       ISO 9692-1 1.2.1, 2.1
    butt        butt, single_V    single-V butt (2); drawn from row     ISO 9692-1 1.3, 1.5
                                  1.5: with broad root face (3)
    butt        butt, bevel       single-bevel butt (4)                 ISO 9692-1 1.9.1
    butt        butt, single_U    single-U butt (6)                     ISO 9692-1 1.8 (the
                                                                        symbol; the drawn
                                                                        section is [ours])

"ISO 9692-1" here is that standard's own column "Symbol (in accordance with ISO 2553)";
Annex B of ISO 2553 is informative.

What is NOT written, because the generator does not model it: the welding process
(ISO 4063), the welding position (ISO 6947), the filler, the REQUIRED quality level
(`joint.quality_level` is the level the fit-up satisfies, which is another thing), the
weld's contour, and intermittent lengths. The tail is therefore empty, and `tail` says
so with nulls instead of leaving the question open.
"""

from __future__ import annotations

from typing import Any

#: The rule's version, written into every block (the D8 pattern, as `tackrule-`).
RULE_VERSION = "weldsymbol-0.1"

#: ISO 2553:2013 Table 1: designation -> number.
ELEMENTARY = {
    "square_butt": 1,
    "single_V_butt": 2,
    "single_V_butt_broad_root_face": 3,
    "single_bevel_butt": 4,
    "single_U_butt": 6,
    "fillet": 10,
    "edge": 19,
}

#: Butt preparation -> elementary symbol. A single-V drawn from row 1.5 (root face of
#: 2 to 4 mm) is the "broad root face" symbol; see `_butt_symbol`.
_BUTT = {"square": "square_butt", "single_V": "single_V_butt",
         "single_bevel": "single_bevel_butt", "single_U": "single_U_butt"}

#: Seam families whose closed seam runs around a CIRCULAR section. 4.5.2: "Welds
#: extending around the circumference of a circular section ... do not require the use of
#: the weld all-around symbol". Every other closed seam (the box profile's) takes it.
_CIRCULAR_FAMILIES = ("circle", "ellipse", "saddle")

_NOT_MODELLED = {"process_iso_4063": None, "position_iso_6947": None,
                 "filler": None, "quality_iso_5817": None}


def _butt_symbol(joint: dict[str, Any]) -> str:
    groove = joint.get("groove")
    prep = (groove or {}).get("kind") or joint.get("prep") or "square"
    name = _BUTT[prep]
    if prep == "single_V" and (groove or {}).get("iso_ref") == "1.5":
        name = "single_V_butt_broad_root_face"
    return name


def _is_root_side(seam: dict[str, Any]) -> bool:
    """A grooved butt's seam on the face the groove does NOT open on. Grooves open on
    `+w` (geom.PreparedSlab: "grooves are welded from the top"), so the root-side seam is
    the pair of `-w` faces."""
    return all(str(f).endswith(":-w") for f in seam["face_pair"])


def weld_symbol(joint: dict[str, Any], fit: dict[str, Any],
                seam: dict[str, Any]) -> dict[str, Any] | None:
    """The ISO 2553 block of one seam, or None when the seam is not a weld of this
    joint (`weldable` and `matches_joint_type` both hold for a weld; an off-class or
    unreachable candidate is geometry, not something a drawing calls out).

    Args are the scene's own blocks: `scene["joint"]`, `scene["fit"]`, one of
    `scene["seams"]`.
    """
    if not (seam.get("weldable") and seam.get("matches_joint_type")):
        return None
    cls, jt = seam["seam_class"], joint["type"]
    size = None
    side = "arrow"
    root_gap = groove_angle = None

    if cls == "butt":
        name = _butt_symbol(joint)
        # 5.4.1: no dimension = full penetration. Clause 6: the gap and the groove angle
        # MAY be given with the symbol; both are labels the scene holds.
        root_gap = float(fit["root_gap_mm"])
        groove = joint.get("groove")
        if groove:
            if groove["kind"] in ("single_V", "single_bevel"):       # 6.3, Table 7
                groove_angle = float(groove["groove_included_angle_deg"])
            if _is_root_side(seam):
                side = "other"            # the weld is made from the groove's side
    elif cls == "edge" and jt == "edge":
        name = "edge"                     # 5.10: `s`, the weld metal thickness - not modelled
    elif cls in ("fillet", "lap_toe", "edge"):
        name = "fillet"
        size = {"letter": "a", "mm": float(fit["throat_thickness_mm"])}   # 5.5.1
    else:                                 # pragma: no cover - the four classes are above
        raise ValueError(f"no ISO 2553 symbol for seam_class {cls!r}")

    closed = bool(seam.get("closed"))
    return {
        "rule_version": RULE_VERSION,
        "elementary": name,
        "table_1_no": ELEMENTARY[name],
        "side": side,
        "size": size,
        "all_around": closed and joint.get("seam_family") not in _CIRCULAR_FAMILIES,
        "root_gap_mm": root_gap,
        "groove_angle_deg": groove_angle,
        "tail": dict(_NOT_MODELLED),
    }


def apply_weld_symbols(scene: dict[str, Any]) -> None:
    """Write `iso_2553` on every seam of `scene`, in place (None on non-welds)."""
    for seam in scene["seams"]:
        seam["iso_2553"] = weld_symbol(scene["joint"], scene["fit"], seam)
