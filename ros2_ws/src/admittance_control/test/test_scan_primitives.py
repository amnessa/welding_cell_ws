"""The generator's primitives fitted to scans (scan_primitives, 2026-12-16): a tube is
recovered from its own mesh, the scanned pipes fit, and the range flags read the fit."""
from __future__ import annotations

import json
import pathlib
import sys

import numpy as np
import pytest

pytest.importorskip("trimesh")
pytest.importorskip("scipy")
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "scripts"), str(PKG / "test")]
from admittance_control import scan_primitives as sp  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402
from admittance_control import weldgen_registry as wr  # noqa: E402

try:
    sfr.import_weldgen()
except Exception:  # noqa: BLE001 - the generator is not on this machine
    pytest.skip("weld_generator is not importable", allow_module_level=True)

MODELS = PKG / "models"


def placed(tube):
    """The tube's mesh in a 'CAD' frame that is not the tube's own (as a scan's is not)."""
    a = np.radians(35.0)
    T = np.eye(4)
    T[:3, :3] = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]]) @ \
        np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    T[:3, 3] = [300.0, -120.0, 80.0]
    mesh = tube.mesh().copy()
    mesh.apply_transform(T)
    return mesh


def test_a_saddle_tube_is_recovered_from_its_mesh():
    from weldgen.geom import Tube
    beta = np.radians(15.0)
    cut = {"kind": "cylinder", "point_local": [0.0, 0.0, -60.0], "axis_local": [float(np.cos(beta)), 0.0, float(np.sin(beta))],
           "radius_mm": 50.0}
    e = sp.fit_tube(placed(Tube("A", "workpiece", 0, 25.0, 3.0, 140.0, np.eye(4), base_cut=cut)))
    assert e["primitive"] == "tube" and e["base_end"] == "cylinder"
    p, f = e["params"], e["fit"]
    assert p["r_outer_mm"] == pytest.approx(25.0, abs=0.05) and p["wall_mm"] == pytest.approx(3.0, abs=0.05)
    assert f["base"]["saddle"]["run_radius_mm"] == pytest.approx(50.0, abs=1.0)
    assert abs(f["base"]["saddle"]["branch_tilt_deg"]) == pytest.approx(15.0, abs=0.5)
    assert f["top"]["tilt_deg"] < 0.1 and f["base"]["rms_mm"] < 0.1
    dev = sp.deviation(e, placed(Tube("A", "workpiece", 0, 25.0, 3.0, 140.0, np.eye(4), base_cut=cut)))
    assert dev["scan_to_primitive_mm"]["max"] < 0.3 and dev["primitive_to_scan_mm"]["max"] < 0.3


def test_a_mitred_tube_is_recovered_from_its_mesh():
    from weldgen.geom import Tube
    t = np.radians(30.0)
    cut = {"kind": "plane", "n_local": [float(np.sin(t)), 0.0, float(np.cos(t))], "d": 0.0}
    mesh = placed(Tube("A", "workpiece", 0, 30.0, 2.0, 150.0, np.eye(4), base_cut=cut))
    e = sp.fit_tube(mesh)
    assert e["base_end"] == "plane" and e["fit"]["base"]["tilt_deg"] == pytest.approx(30.0, abs=0.2)
    assert sp.measured(e)["mitre_tilt_deg"] == pytest.approx(30.0, abs=0.2)
    assert sp.deviation(e, mesh)["scan_to_primitive_mm"]["max"] < 0.3


def test_a_square_tube_has_two_flat_ends():
    from weldgen.geom import Tube
    e = sp.fit_tube(placed(Tube("A", "workpiece", 0, 40.0, 4.0, 200.0, np.eye(4))))
    assert e["base_end"] == "flat" and "base_cut" not in e["params"]
    assert e["params"]["length_mm"] == pytest.approx(200.0, abs=0.05)


def scanned(stem):
    path = MODELS / f"{stem}.ply"
    if not path.is_file():
        pytest.skip("the scanned models are not here")
    mesh = wr._load_mesh(path)
    return sp.fit_tube(mesh), mesh


def test_the_scanned_pipe_s42_fits_a_saddle_tube():
    """S42: Ø42.4, one end a fishmouth cut for a branch tilted 15 deg on the Ø101.6 run pipe,
    the other the end it stood on in the scanner (an exact plane: cut by the scan)."""
    e, mesh = scanned("S42_20k")
    p, f = e["params"], e["fit"]
    assert p["r_outer_mm"] == pytest.approx(21.2, abs=0.1) and f["outer_wall_mm"]["p95"] < 0.5
    assert e["base_end"] == "cylinder" and f["base"]["rms_mm"] < 0.3
    assert f["base"]["saddle"]["run_radius_mm"] == pytest.approx(50.8, abs=4.0)
    assert abs(f["base"]["saddle"]["branch_tilt_deg"]) == pytest.approx(15.0, abs=1.5)
    assert f["top"]["scan_cut"] and f["top"]["tilt_deg"] < 3.0
    dev = sp.deviation(e, mesh)
    assert dev["scan_to_primitive_mm"]["p95"] < 0.5 and dev["scan_to_primitive_mm"]["max"] < 1.5


def test_the_scanned_pipe_e101_is_a_mitre_beyond_the_range():
    e, _ = scanned("E101_20k")
    assert e["base_end"] == "plane" and sp.measured(e)["mitre_tilt_deg"] == pytest.approx(36.0, abs=1.0)
    base = {"primitive": "slab", "dims_mm": [200.0, 200.0, 6.0]}
    # the generator draws 10 to 30 deg since 2026-12-17 (to 40 before), so its 36 deg is flagged
    flags = [f for f in sp.flags("T_ellipse", e, base) if "mitre" in f or "r_outer" in f or "base" in f]
    assert len(flags) == 1 and "mitre_tilt_deg 36.0 is outside the generator's 10 to 30" in flags[0]


def test_flags_name_what_is_outside_the_draws():
    e, _ = scanned("S42_20k")
    sheet = {"primitive": "slab", "dims_mm": [201.0, 201.0, 0.8]}
    got = sp.flags("T_circle", e, sheet)
    assert any(f.startswith("member: r_outer_mm 21.2") for f in got)          # 30 to 80 is drawn
    assert any(f.startswith("base: thickness_mm 0.8") for f in got)           # 4 to 12 is drawn
    run, _ = scanned("R101_20k")
    assert not [f for f in sp.flags("T_saddle", e, run) if "r_outer" in f]    # 21.2 is within 0.3 to 0.7 of 51
    big, _ = scanned("S76_20k")
    assert any("member: r_outer_mm 38.1" in f for f in sp.flags("T_saddle", big, run))
    assert sp.flags("T_circle", None, None) == [] and sp.flags("no_such_stratum", e, sheet) == []


def test_the_twin_of_s42_on_the_sheet_has_the_scans_seams():
    """The recorder's twin: the fitted primitives at the capture's poses give the same two
    seams as the scans, a few tenths of a millimetre away."""
    pytest.importorskip("open3d")
    if not (MODELS / "phase9_primitives.json").is_file():
        pytest.skip("models/phase9_primitives.json is not written (scripts/fit_scan_primitives.py)")
    import phase9_record as rec
    import test_mesh_seams as tms
    from admittance_control import mesh_seams as ms
    objects = [{"model": n, "pose_m": T.tolist(), "mesh_sha1": rec.sha1(MODELS / n), "role": role}
               for (n, T), role in zip(tms.S42_ON_B2, ("base", "member"))]
    scan_seams = ms.compute_seams(tms.s42_on_b2())
    records, flags, twin, seams = rec.twin_of(objects, "T_circle", MODELS, scan_seams, 10.0)
    assert [r["primitive"] for r in records] == ["slab", "tube"] and twin["available"] and len(seams) == 2
    assert any("r_outer_mm 21.2" in f for f in flags)
    for t in twin["seams"]:
        assert t["scan_seam"]["same_verdict"] and t["scan_seam"]["median_mm"] < 0.4 and t["scan_seam"]["worst_mm"] < 1.5
    json.dumps(twin)
    # a model that changed since the fit is not used
    objects[1]["mesh_sha1"] = "0" * 40
    records, _, twin, seams = rec.twin_of(objects, "T_circle", MODELS, scan_seams, 10.0)
    assert records[1]["primitive"] is None and not twin["available"] and seams is None


# ---------------------------------------------------------------- arc bands
def test_an_arc_band_is_recovered_from_its_mesh():
    from weldgen.curves import Arc3D
    from weldgen.geom import SweptSlab
    half = np.radians(80.0)
    arc = Arc3D(np.zeros(3), np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), 49.0, -half, half)
    band = SweptSlab("A", "workpiece", 0, arc, -1.5, 1.5, 0.0, 70.0, np.eye(4))
    mesh = placed(band)
    e = sp.fit_arc_band(mesh)
    assert e["primitive"] == "swept_slab" and e["shape"] == "arc_band"
    m = sp.measured(e)
    assert m["band_mm"] == pytest.approx(3.0, abs=0.05) and m["height_mm"] == pytest.approx(70.0, abs=0.1)
    assert m["arc_radius_mm"] == pytest.approx(49.0, abs=0.05) and e["fit"]["arc_deg"] == pytest.approx(160.0, abs=0.5)
    assert m["span_mm"] == pytest.approx(49.0 * 2 * half, abs=0.5)
    dev = sp.deviation(e, mesh)
    assert dev["scan_to_primitive_mm"]["max"] < 0.3 and dev["primitive_to_scan_mm"]["max"] < 0.3


def stand_on_base(member_stem, lib, base="BASE"):
    """Poses (m): the base as its CAD is; the member's primitive with +z along the base's
    thin axis and its z = 0 edge on the base's top face."""
    bv = np.asarray(wr._load_mesh(MODELS / f"{base}.ply").vertices, float)
    k = int(np.argmin(np.ptp(bv, axis=0)))
    up, c = np.eye(3)[k], bv.mean(0)
    Tp = np.eye(4)
    x = np.eye(3)[(k + 1) % 3]
    Tp[:3, 0], Tp[:3, 1], Tp[:3, 2] = x, np.cross(up, x), up
    Tp[:3, 3] = c + up * (bv[:, k].max() - c[k])
    T = Tp @ np.linalg.inv(np.asarray(lib[member_stem]["T_cad_prim"], float))
    T[:3, 3] /= 1000.0
    return [(base + ".ply", np.eye(4)), (member_stem + ".ply", T)]


@pytest.mark.parametrize("stem", ["ARC101_170_20k", "ARC101_150_20k", "ARC76_170_20k"])
def test_a_scanned_arc_band_on_the_sheet_and_its_twin(stem):
    """The arc stiffeners (rings of pipe wall, cut open): the fit, the flags, and - standing
    on the base - two fillets from the scans that the twin's two fillets lie on. ARC101_150
    is the part whose inner seam came out as 76 of its 129 mm before the seam points' graph
    was joined across the thinning (mesh_seams._order)."""
    pytest.importorskip("open3d")
    if not (MODELS / "phase9_primitives.json").is_file() or not (MODELS / f"{stem}.ply").is_file():
        pytest.skip("the scanned models or models/phase9_primitives.json are not here")
    import phase9_record as rec
    from admittance_control import mesh_seams as ms
    lib = json.loads((MODELS / "phase9_primitives.json").read_text())["parts"]
    e = lib[stem]
    assert e["primitive"] == "swept_slab" and e["fit"]["scan_to_primitive_mm"]["p95"] < 0.6
    objects = stand_on_base(stem, lib)
    scan = ms.compute_seams(ms.placed_meshes(objects, MODELS))
    assert [(s["role"], s["weldable"], s["closed"]) for s in scan] == [("weld", True, False)] * 2
    recs = [{"model": n, "pose_m": T.tolist(), "mesh_sha1": rec.sha1(MODELS / n), "role": r}
            for (n, T), r in zip(objects, ("base", "member"))]
    _, flags, twin, seams = rec.twin_of(recs, "T_swept_path", MODELS, scan, 10.0)
    assert twin["available"] and len(seams) == 2
    for t, s in zip(sorted(twin["seams"], key=lambda t: -t["length_mm"]), sorted(scan, key=lambda s: -s["length_mm"])):
        assert t["weldable"] and t["scan_seam"]["median_mm"] < 0.2 and t["scan_seam"]["p95_mm"] < 0.6
        assert s["length_mm"] == pytest.approx(t["length_mm"], abs=4.0)        # the scan's seam runs round the cut ends a little
    assert any("span_mm" in f for f in flags) == (stem == "ARC76_170_20k")     # 112.6 mm; 120 to 300 is drawn
