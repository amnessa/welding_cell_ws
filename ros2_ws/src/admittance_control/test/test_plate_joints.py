"""The seams between two flat plates that are exactly their drawings (admittance_control/plate_joints.py).
No ROS.

Claims: every plate configuration of the real set gives its joint, and its weld where it was written
down by hand (test/plate_scenes.py); a registration's pose error changes neither the joint nor the
weld, which moves about as far as the poses did; the T joints agree with the independent mesh route;
a pair that does not touch, or whose model file changed, is refused; the off-class seams get no tacks.
"""
from __future__ import annotations

import pathlib
import shutil
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import plate_scenes as ps  # noqa: E402

pytest.importorskip("trimesh")
from admittance_control import mesh_seams as ms  # noqa: E402
from admittance_control import plate_joints as pj  # noqa: E402
from admittance_control import scan_primitives as sp  # noqa: E402
from admittance_control import seam_from_registration as sfr  # noqa: E402

try:
    sfr.import_weldgen()
except Exception:  # noqa: BLE001
    pytest.skip("weld_generator is not here", allow_module_level=True)

CONFIGS = ps.configs()


def solve(objects):
    names = [n for n, _ in objects]
    return pj.seams_of(objects, pj.exact_entries(ps.MODELS, names), pose_units="mm")


def off_line(P, a, b):
    a, d = np.asarray(a, float), np.subtract(b, a)
    t = np.clip((P - a) @ d / (d @ d), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * d), axis=1)


def in_assembly(s):
    Wi = np.linalg.inv(ps.W)
    return np.asarray(s["polyline_mm"]) @ Wi[:3, :3].T + Wi[:3, 3]


@pytest.mark.parametrize("cid", list(CONFIGS))
def test_every_configuration_has_its_joint_and_its_weld(cid):
    c = CONFIGS[cid]
    lines = ps.place(c)[1]
    r = solve(ps.world(c))
    assert r["joint"]["type"] == c["joint"]
    assert r["joint"]["closed_mm"] < 0.05
    weld = [s for s in r["seams"] if s["weldable"] and s["matches_joint_type"]]
    if lines == "arc":
        P = in_assembly(weld[0])
        assert np.abs(np.hypot(P[:, 0], P[:, 1]) - 200.0).max() < 0.05 and np.abs(P[:, 2] - 4.0).max() < 0.05
        assert weld[0]["length_mm"] == pytest.approx(200.0 * np.radians(43.0), abs=0.2)
    else:
        for a, b in lines:
            s = min(weld, key=lambda q: off_line(in_assembly(q), a, b).max())
            # the open side of a tilted T is welded over its opening (up to 4 mm x cos): between its two edges
            tol = 1.5 if c["joint"] in ("T", "corner") and c["fitup"]["angle_deg"] != 90 else 0.05
            assert off_line(in_assembly(s), a, b).max() < tol
            assert s["length_mm"] == pytest.approx(np.linalg.norm(np.subtract(b, a)), abs=tol)
            assert s["approach"][2] > 0.2                     # the torch comes from above the table
    tacks = sfr.compute_tacks(r["parts"], r["seams"])["tacks"]
    assert {t["seam_id"] for t in tacks} == {s["id"] for s in weld} and len(tacks) >= 2
    if c["joint"] == "corner":
        assert r["joint"]["angle_deg"] == pytest.approx(c["fitup"]["angle_deg"], abs=0.1)
    if c["joint"] == "lap":
        assert r["joint"]["overlap_mm"] == pytest.approx(c["fitup"]["overlap_mm"], abs=1.0)
    entries = pj.exact_entries(ps.MODELS, [p["model"] for p in c["parts"]])["parts"]
    flags = sp.plate_flags(c["stratum"], [entries[p["model"][:-4]] for p in c["parts"]], r["joint"])
    assert len(flags) == (1 if cid.startswith(("butt_arc", "corner")) else 0), flags
    assert r["joint"].get("on_top", False) == (c["joint"] == "corner")


@pytest.mark.parametrize("cid", [k for k in CONFIGS if k.startswith("corner")])
def test_a_corner_beside_the_flat_plate_is_the_generators(cid):
    c = CONFIGS[cid]
    (a, b), = ps.place(c, beside=True)[1]
    r = solve(ps.world(c, beside=True))
    assert r["joint"]["type"] == "corner" and not r["joint"]["on_top"] and r["joint"]["closed_mm"] < 0.05
    s = min((q for q in r["seams"] if q["weldable"]), key=lambda q: off_line(in_assembly(q), a, b).max())
    assert off_line(in_assembly(s), a, b).max() < 0.05
    entries = pj.exact_entries(ps.MODELS, [p["model"] for p in c["parts"]])["parts"]
    assert sp.plate_flags(c["stratum"], [entries[p["model"][:-4]] for p in c["parts"]], r["joint"]) == []


@pytest.mark.parametrize("cid", ["T_line__P2__a100_gap0", "corner_line__P2+P3__a110_gap0", "corner_line__P1+P2__a90_gap0", "butt_line_square__P1+P2__gap0",
                                 "lap_line__P1__ov30", "edge_line__T1+T2__flush", "butt_arc__R150+R200__gap0"])
def test_pose_errors_change_neither_the_joint_nor_the_weld(cid):
    c = CONFIGS[cid]
    exact = solve(ps.world(c))
    main, rng, moved = exact["seams"][0], np.random.default_rng(3), []
    for _ in range(12):
        r = solve([(n, ps.jittered(T, rng, 1.0, 0.4)) for n, T in ps.world(c)])
        assert r["joint"]["type"] == c["joint"]
        Q = np.asarray(main["polyline_mm"])
        moved.append(min(float(np.median(np.linalg.norm(Q[:, None] - np.asarray(s["polyline_mm"])[None], axis=2).min(1)))
                         for s in r["seams"] if s["weldable"] and s["seam_class"] == main["seam_class"]))
    assert np.median(moved) < 2.0 and max(moved) < 4.0


def test_a_t_joint_agrees_with_the_mesh_route():
    objects = ps.world(CONFIGS["T_line__P3__a90_gap0"])
    a = [s for s in solve(objects)["seams"] if s["weldable"]]
    parts = ms.placed_meshes(objects, ps.MODELS, pose_units="mm")
    b = [s for s in ms.compute_seams(parts, ms.default_access(pose_tol_mm=10.0)) if s["weldable"]]
    assert len(a) == len(b) == 2
    for s in a:
        P = np.asarray(s["polyline_mm"])[5:-5]
        assert min(np.linalg.norm(P[:, None] - np.asarray(q["polyline_mm"])[None], axis=2).min(1).max() for q in b) < 0.6


def test_plates_that_do_not_touch_are_refused():
    (na, Ta), (nb, Tb) = ps.world(CONFIGS["butt_line_square__P1+P2__gap0"])
    with pytest.raises(pj.PlateJointError):
        solve([(na, Ta), (nb, ps.tr(*(30.0 * Ta[:3, 1] * -1)) @ Tb)])


def test_the_fitup_is_the_opening_at_the_registered_poses():
    (na, Ta), (nb, Tb) = ps.world(CONFIGS["butt_line_square__P1+P2__gap0"])
    r = solve([(na, Ta), (nb, ps.tr(*(-3.0 * Ta[:3, 1])) @ Tb)])          # P2 pulled 3 mm away from P1's seam edge
    lo, hi = next(iter(r["seams"][0]["fitup_mm"].values()))
    assert lo == pytest.approx(3.0, abs=0.05) and hi == pytest.approx(3.0, abs=0.05)


def test_only_the_exact_model_files_count(tmp_path):
    for n in ("phase9_primitives.json", "P1.ply", "P2.ply"):
        shutil.copy(ps.MODELS / n, tmp_path / n)
    assert pj.exact_entries(tmp_path, ["P1.ply", "P2.ply"]) is not None
    assert pj.exact_entries(ps.MODELS, ["BASE.ply", "S42_20k.ply"]) is None          # a scanned pipe: the mesh route
    with open(tmp_path / "P2.ply", "ab") as f:
        f.write(b"\n")
    assert pj.exact_entries(tmp_path, ["P1.ply", "P2.ply"]) is None


@pytest.mark.parametrize("part", ["P1", "P2", "P3"])
def test_a_lap_is_a_lap_at_any_sensible_yaw(part):
    names = ["BASE.ply", part + ".ply"]
    reg = pj.exact_entries(ps.MODELS, names)
    for ov in (25, 40):
        for yaw in range(-30, 31, 5):
            T = ps.tr(110, ov, 4) @ ps.rz(180 + yaw) @ ps.tr(-ps.L[part] / 2, 0, 0)
            A, B = sfr.posed_parts([(names[0], ps.W), (names[1], ps.W @ T)], reg, pose_units="mm")
            assert pj.joint_of(A, B)["type"] == "lap", (ov, yaw)
