"""Seams from the placed meshes (mesh_seams, 2026-12-16): the same seams as the closed form
on the 3D-printed parts, and one weldable seam on a scanned pipe that has no primitive."""
from __future__ import annotations

import json
import pathlib
import sys

import numpy as np
import pytest

pytest.importorskip("open3d")
pytest.importorskip("scipy")
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG)]
from admittance_control import mesh_seams as ms  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402

try:
    sfr.import_weldgen()
except Exception:  # noqa: BLE001 - the generator is not on this machine
    pytest.skip("weld_generator is not importable", allow_module_level=True)

PRINTS = PKG / "models" / "thesis_objects"
EXPERIMENTS = sorted(p.parent.parent for p in (PKG / "experiments").glob("*/refined/welding_seams.json"))


def to_polyline_mm(P, poly, closed):
    """Distance of every point of P to a polyline."""
    A = np.vstack([poly, poly[:1]]) if closed else poly
    a, b = A[:-1], A[1:]
    best = np.full(len(P), np.inf)
    for i in range(len(a)):
        ab = b[i] - a[i]
        t = np.clip(((P - a[i]) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - (a[i] + t[:, None] * ab), axis=1))
    return best


@pytest.mark.parametrize("exp", EXPERIMENTS, ids=[e.name[16:] for e in EXPERIMENTS])
def test_the_meshes_give_the_closed_form_seams(exp):
    """The five recorded 3D-print assemblies: these parts HAVE primitives, and their saved
    welding_seams.json is the closed form. The meshes must give the same seams, the same
    verdicts, the same curves and the same fit-up."""
    asm = json.loads((exp / "refined" / "assembly.json").read_text())
    if not all((PRINTS / o["model"]).is_file() for o in asm["objects"]):
        pytest.skip("the 3D-print models are not here")
    truth = json.loads((exp / "refined" / "welding_seams.json").read_text())["seams"]
    parts = ms.placed_meshes([(o["model"], np.asarray(o["pose_static"], float)) for o in asm["objects"]], PRINTS)
    mine = ms.compute_seams(parts)
    verdict = lambda s: (bool(s["weldable"]), s["reject_reason"])
    assert sorted(map(verdict, mine)) == sorted(map(verdict, truth))
    left = list(truth)
    for s in mine:
        P = np.asarray(s["polyline_mm"], float)
        d = [to_polyline_mm(P, np.asarray(g["polyline_mm"], float), bool(g.get("closed"))) for g in left]
        g = left.pop(int(np.argmin([np.median(x) for x in d])))
        dist = to_polyline_mm(P, np.asarray(g["polyline_mm"], float), bool(g.get("closed")))
        assert verdict(s) == verdict(g)
        assert bool(s["closed"]) == bool(g.get("closed", False))
        # measured 2026-12-16: median <= 0.031, 95 % <= 0.131, worst <= 0.344 mm (at a tight corner)
        assert np.median(dist) < 0.06 and np.percentile(dist, 95) < 0.2 and dist.max() < 0.5
        assert s["length_mm"] == pytest.approx(g["length_mm"], abs=1.5)      # SP3: one open seam ends 1.3 mm short
        assert s["dihedral_deg"] == pytest.approx(g["dihedral_deg"], abs=1.5)
        (lo, hi), (glo, ghi) = next(iter(s["fitup_mm"].values())), next(iter(g["fitup_mm"].values()))
        assert lo == pytest.approx(glo, abs=0.25) and hi == pytest.approx(ghi, abs=0.25)


# base_plate_b2 (held) and S42 as refined from capture 20261214-165445 (static frame, metres)
S42_ON_B2 = [
    ("08mm_parts/base_plate_b2.ply", np.array(
    [[0.705489597, -0.025173099, 0.708273071, -0.509821260],
     [-0.707838487, 0.024809656, 0.705938494, 0.209541516],
     [-0.035342671, -0.999375203, -0.000315535, -0.097353443],
     [0.000000000, 0.000000000, 0.000000000, 1.000000000]])),
    ("S42_20k.ply", np.array(
    [[0.539935826, -0.575235638, 0.614469905, -0.251796949],
     [0.825336821, 0.218550117, -0.520629406, 0.061172675],
     [0.165192119, 0.788251106, 0.592766191, 0.203222686],
     [0.000000000, 0.000000000, 0.000000000, 1.000000000]])),
]


def s42_on_b2():
    if not all((PKG / "models" / n).is_file() for n, _ in S42_ON_B2):
        pytest.skip("the scanned models are not here")
    return ms.placed_meshes(S42_ON_B2, PKG / "models")


def test_a_scanned_pipe_on_a_sheet_gives_one_weldable_seam():
    """S42 has no primitive (hand-cut, scanned). Its seam on the 0.8 mm base: ONE weldable
    closed circle at the pipe's outer radius, and the bore seam inside it, rejected. Nothing
    on the underside of the sheet, which the pipe's end reaches through by 0.8 mm."""
    seams = ms.compute_seams(s42_on_b2())
    assert [(s["role"], s["weldable"], s["reject_reason"], s["closed"]) for s in seams] == [
        ("weld", True, None, True), ("bore", False, "confined_bore", True)]
    weld, bore = seams
    P = np.asarray(weld["polyline_mm"], float)
    r = np.linalg.norm(P - P.mean(0), axis=1)
    assert weld["length_mm"] == pytest.approx(2 * np.pi * 21.2, abs=1.5)      # the pipe: 42.4 mm outside
    assert np.median(r) == pytest.approx(21.2, abs=0.15) and np.ptp(r) < 2.0
    assert np.linalg.norm(np.diff(P, axis=0), axis=1).max() < 2.0             # no jump along the loop
    assert bore["length_mm"] == pytest.approx(2 * np.pi * 19.2, abs=1.5) and bore["cavity_width_mm"] < 200.0
    assert weld["source"] == "mesh" and len(weld["approach_per_point"]) == len(P)
    assert all(np.asarray(weld["approach_per_point"])[:, 2] > 0.5)            # the torch comes from above


def test_the_tack_rule_reads_mesh_seams():
    parts = s42_on_b2()
    seams = ms.compute_seams(parts)
    tacks = sfr.compute_tacks(None, seams, objects=ms.scene_objects(parts))
    assert tacks["params"]["t_mm"] == pytest.approx(0.8, abs=0.02)            # the thinner part: the sheet
    assert len(tacks["tacks"]) == 6 and {t["seam_id"] for t in tacks["tacks"]} == {0}
    P = np.asarray(seams[0]["polyline_mm"], float)
    assert max(np.linalg.norm(P - np.asarray(t["point_mm"]), axis=1).min() for t in tacks["tacks"]) < 0.6
    json.dumps({"seams": seams, **tacks})                                     # what the node writes


def _bar(outer, wall, corner, height, lean_deg):
    """A profile (hollow when `wall` is given) with rounded corners, its foot cut flat on z = 0 and
    leaning towards +x: vertices and triangles (mm)."""
    def ring(w, h, c):
        out = []
        for q, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for a in np.radians(90 * q + np.linspace(0, 90, 4)):
                out.append((sx * (w / 2 - c) + c * np.cos(a), sy * (h / 2 - c) + c * np.sin(a)))
        return np.asarray(out)
    w, h = outer
    a = np.radians(lean_deg)

    def at(r, z):                                    # the section r at height z along the (leaning) axis
        if z == 0.0:                                 # the mitre: along the walls to the plane z = 0
            return np.column_stack([r[:, 0] / np.cos(a), r[:, 1], np.zeros(len(r))])
        return np.column_stack([r[:, 0] * np.cos(a) + z * np.sin(a), r[:, 1], -r[:, 0] * np.sin(a) + z * np.cos(a)])
    o = ring(w, h, corner)
    n = len(o)
    f, quad = [], lambda p, q, r, t: [(p, q, r), (p, r, t)]
    if wall:
        i = ring(w - 2 * wall, h - 2 * wall, 0.2)
        v = np.vstack([at(o, 0.0), at(o, height), at(i, 0.0), at(i, height)])
        for k in range(n):
            j = (k + 1) % n
            f += quad(k, j, n + j, n + k) + quad(2 * n + j, 2 * n + k, 3 * n + k, 3 * n + j)       # outside, bore
            f += quad(j, k, 2 * n + k, 2 * n + j) + quad(n + k, n + j, 3 * n + j, 3 * n + k)       # foot, top
    else:
        v = np.vstack([at(o, 0.0), at(o, height)])
        for k in range(n):
            f += quad(k, (k + 1) % n, n + (k + 1) % n, n + k)
        f += [(0, k + 1, k) for k in range(1, n - 1)] + [(n, n + k, n + k + 1) for k in range(1, n - 1)]
    return v, f


def _on_plate(v, f):
    x, y = 110.0, 80.0
    pv = np.array([(-x, -y, -4), (x, -y, -4), (x, y, -4), (-x, y, -4), (-x, -y, 0), (x, -y, 0), (x, y, 0), (-x, y, 0)], float)
    pf = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return [ms.PlacedMesh("A", "plate", pv, pf), ms.PlacedMesh("B", "bar", v, f)]


@pytest.mark.parametrize("lean", [0.0, 20.0])
def test_a_box_profile_with_sharp_corners_gives_one_closed_seam(lean):
    """RF60's scan (2026-12-29): its corners turn 50 to 73 deg between neighbouring seam points,
    and the seam round it came out in two or three open pieces."""
    seams = [s for s in ms.compute_seams(_on_plate(*_bar((60.0, 60.0), 2.0, 1.0, 90.0, lean))) if s["role"] == "weld"]
    assert [(s["closed"], s["weldable"]) for s in seams] == [(True, True)]
    c = 1.0 / np.cos(np.radians(lean))
    assert seams[0]["length_mm"] == pytest.approx(2 * 60.0 + 2 * 60.0 * c, abs=6.0)


def test_the_faces_of_a_solid_bar_stay_separate_seams():
    """The side and end of a solid stiffener are two seams, as in the closed form."""
    seams = [s for s in ms.compute_seams(_on_plate(*_bar((60.0, 12.0), None, 0.2, 90.0, 0.0))) if s["weldable"]]
    assert len(seams) >= 2 and not any(s["closed"] for s in seams)
