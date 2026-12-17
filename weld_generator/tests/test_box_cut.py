"""The box profile with a cut end: D29 families #8 (mitred on a plate) and #9 (coped onto
a pipe), added 2026-12-17.

Claims under test:

  * the mitred seam is the profile's outline stretched along the lean - lines and quarter
    ellipses - and it is the line the placed wall meets the plate along;
  * the box saddle's seam lies on the run pipe and on the profile's wall, to machine
    precision, and survives the scene's pose in its stored form;
  * the swept band with a cut end has its cut face ON the surface it lands on, moved by
    the root gap along its axis, is watertight, and rebuilds from its `objects[]` entry;
  * a band WITHOUT a cut end is what it was (the stored corpora depend on it);
  * the two strata walk a seed block of their own, so no earlier stratum's seeds move;
  * both families emit schema-valid scenes with the seam frames of a fillet weld.

Scene-level checks for the two families are also in `test_scene_curved.py` (the
parametrized family lists) and `test_limits.py` (their draw ranges).
"""

from __future__ import annotations

import itertools
import json
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from make_bench6b import (  # noqa: E402
    BASE_SEED, EXTENSION_SEED_OFFSET, STRATA, _curved, class_stride, source_seeds,
)
from weldgen.constructors import build_d29, en1993_box_on_chs_violations  # noqa: E402
from weldgen.curves import (  # noqa: E402
    EllipseArc3D, SectionTraceCurve, from_parametric, mitred_rounded_rect_curve,
    rounded_rect_curve, transform_parametric,
)
from weldgen.d29 import D29_TABLE, MITRE_TILT_DEG, sample_d29_seam  # noqa: E402
from weldgen.geom import SweptSlab, Tube, from_object  # noqa: E402
from weldgen.rng import Streams  # noqa: E402
from weldgen.scene import SceneRejected  # noqa: E402
from weldgen.scene_curved import _objects_block, generate_curved_scene  # noqa: E402
from weldgen.verify_curved import (  # noqa: E402
    box_cut_residual, curve_distance, curved_seam_set, rediscover_seam,
)

X, Y, Z = np.eye(3)
SCHEMA = json.loads((ROOT / "docs" / "scene.schema.json").read_text())


def _built(family: int, seed: int):
    st = Streams(seed)
    return build_d29(sample_d29_seam(st["seam_curve"], config=family), st["joint_config"])


def _numeric_tangent(curve, ts, eps=1e-5):
    d = curve.point(ts + eps) - curve.point(ts - eps)
    return d / np.linalg.norm(d, axis=1, keepdims=True)


# ---------------------------------------------------------------- the curves

def test_ellipse_arc_is_exact_and_round_trips():
    arc = EllipseArc3D(np.array([3.0, -2.0, 0.0]), X, Y, 9.0, 6.0, 0.0, 0.5 * np.pi)
    ts = np.linspace(0.0, arc.t_period, 50)
    p = arc.point(ts) - arc.center
    assert np.abs((p[:, 0] / 9.0) ** 2 + (p[:, 1] / 6.0) ** 2 - 1.0).max() < 1e-12
    assert np.allclose(arc.point([0.0])[0], [12.0, -2.0, 0.0])
    assert np.allclose(arc.point([arc.t_period])[0], [3.0, 4.0, 0.0])
    inner = np.linspace(0.01, arc.t_period - 0.01, 40)
    assert np.abs(arc.tangent(inner) - _numeric_tangent(arc, inner)).max() < 1e-7
    back = from_parametric(json.loads(json.dumps(arc.to_parametric())))
    assert isinstance(back, EllipseArc3D)
    assert np.abs(back.point(ts) - arc.point(ts)).max() == 0.0


@pytest.mark.parametrize("lean", ["x", "y"])
def test_mitred_outline_is_the_section_stretched_along_the_lean(lean):
    w, h, rc, tilt = 90.0, 60.0, 9.0, 25.0
    curve = mitred_rounded_rect_curve([5.0, -3.0, 0.0], X, Y, w, h, rc, tilt, lean)
    kinds = [s["kind"] for s in curve.to_parametric()["segments"]]
    assert kinds == ["line", "ellipse_arc"] * 4 and curve.closed
    k = 1.0 / np.cos(np.radians(tilt))
    pts = curve.point(np.linspace(0.0, curve.t_period, 2000, endpoint=False))
    ext = np.ptp(pts, axis=0)
    assert ext[2] == 0.0
    assert ext[:2] == pytest.approx([w * k, h] if lean == "x" else [w, h * k])
    # undo the stretch: every point is on the profile's own rounded rectangle
    q = pts[:, :2] - np.array([5.0, -3.0])
    q[:, 0 if lean == "x" else 1] /= k
    d = np.abs(q) - np.array([w / 2.0 - rc, h / 2.0 - rc])
    sdf = np.linalg.norm(np.clip(d, 0.0, None), axis=1) + np.minimum(d.max(1), 0.0) - rc
    assert np.abs(sdf).max() < 1e-9


def test_mitred_outline_without_tilt_is_the_rounded_rectangle():
    a = mitred_rounded_rect_curve([0, 0, 0.0], X, Y, 80.0, 60.0, 8.0, 0.0)
    b = rounded_rect_curve([0, 0, 0.0], X, Y, 80.0, 60.0, 8.0)
    assert a.length_mm == pytest.approx(b.length_mm, abs=1e-4)
    ts = np.linspace(0.0, b.t_period, 400, endpoint=False)
    assert np.abs(a.point(ts) - b.point(ts)).max() < 1e-3      # arclength tables


@pytest.mark.parametrize("tilt_deg", [0.0, 20.0])
def test_section_trace_onto_a_cylinder_lies_on_both_surfaces(tilt_deg):
    R, t = 50.8, np.radians(tilt_deg)
    section = rounded_rect_curve([0, 0, 0.0], X, Y, 100.0, 50.0, 6.0)
    axis = np.array([np.sin(t), 0.0, -np.cos(t)])
    e1 = np.array([np.cos(t), 0.0, np.sin(t)])
    trace = SectionTraceCurve(section, np.array([0.0, 3.0, R + 80.0]), e1, Y, axis,
                              {"kind": "cylinder", "point_mm": [0, 0, 0.0],
                               "axis": [1.0, 0, 0], "radius_mm": R, "root_sign": -1.0})
    ts = np.linspace(0.0, trace.t_period, 1000, endpoint=False)
    p = trace.point(ts)
    assert np.abs(np.hypot(p[:, 1], p[:, 2]) - R).max() < 1e-10
    assert p[:, 2].min() > 0.0                                  # first contact: on top
    assert trace.residual_mm(p).max() < 1e-9
    assert trace.residual_mm(p + 0.3 * Z).max() > 0.1           # and it does measure
    inner = np.linspace(0.01, trace.t_period - 0.01, 500)
    assert np.abs(trace.tangent(inner) - _numeric_tangent(trace, inner)).max() < 1e-6
    # the stored form, posed as a scene poses it, is the posed curve
    T = np.eye(4)
    c, s = np.cos(0.7), np.sin(0.7)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = [10.0, 20.0, 30.0]
    moved = from_parametric(json.loads(json.dumps(
        transform_parametric(trace.to_parametric(), T))))
    assert np.abs(moved.point(ts) - (p @ T[:3, :3].T + T[:3, 3])).max() < 1e-9


def test_a_profile_wider_than_the_pipe_is_refused():
    section = rounded_rect_curve([0, 0, 0.0], X, Y, 60.0, 120.0, 6.0)
    trace = SectionTraceCurve(section, np.array([0.0, 0.0, 200.0]), X, Y, -Z,
                              {"kind": "cylinder", "point_mm": [0, 0, 0.0],
                               "axis": [1.0, 0, 0], "radius_mm": 50.0, "root_sign": -1.0})
    with pytest.raises(ValueError, match="does not fully meet"):
        trace.point(np.linspace(0.0, trace.t_period, 100))


# ---------------------------------------------------------------- the band with a cut end

def _mitred_band(w=100.0, h=50.0, rc=6.0, wall=3.0, tilt=25.0, gap=0.6):
    t = np.radians(tilt)
    T = np.eye(4)
    T[:3, 0], T[:3, 1] = [np.cos(t), 0, -np.sin(t)], [0, 1, 0]
    T[:3, 2], T[:3, 3] = [np.sin(t), 0, np.cos(t)], [5.0, -3.0, 0.0]
    spine = rounded_rect_curve([0, 0, 0.0], X, Y, w, h, rc)
    lip = 0.5 * w * np.tan(t)
    cut = {"kind": "plane", "n_local": [float(v) for v in T[:3, :3].T @ Z], "d": 0.0}
    return SweptSlab("B", "workpiece", 1, spine, 0.0, wall, gap, gap + lip + 100.0, T,
                     base_cut=cut), lip


def test_mitred_band_ends_on_the_plate_plane():
    band, lip = _mitred_band()
    rng = np.random.default_rng(0)
    pts, nrm = band.sample_face("-v", 3000, rng)
    lift = 0.6 * np.cos(np.radians(25.0))               # the gap is along the axis
    assert np.abs(pts[:, 2] - lift).max() < 1e-12
    assert np.abs(nrm - (-Z)).max() < 1e-12
    plane = band.face_plane("-v")
    assert np.abs(pts @ plane.n + plane.d).max() < 1e-12
    assert band.dims_mm[2] == pytest.approx(100.0 + 2.0 * lip)          # the long side
    for name in ("+w", "-w"):                            # walls: from the cut to the top
        p, _ = band.sample_face(name, 3000, rng)
        assert p[:, 2].min() >= lift - 1e-9
    mesh = band.mesh()
    assert mesh.is_watertight and mesh.is_winding_consistent
    assert np.asarray(mesh.vertices)[:, 2].min() == pytest.approx(lift)
    # the wall's section area times its mean height; the mesh is inscribed at the corners
    area = (100 * 50 - (4 - np.pi) * 36) - (94 * 44 - (4 - np.pi) * 9)
    assert mesh.volume == pytest.approx(area * (lip + 100.0), rel=2e-3)


@pytest.mark.parametrize("tilt_deg", [0.0, 20.0])
def test_fishmouthed_band_ends_on_the_pipe(tilt_deg):
    built = None
    for seed in range(50):                               # a draw near the wanted tilt
        b = _built(9, 300 + seed)
        if abs(b["realization"]["tilt_deg"] - tilt_deg) < 4.0:
            built = b
            break
    assert built is not None
    main, band = built["parts"]
    assert isinstance(main, Tube) and isinstance(band, SweptSlab)
    R, gap = main.r_outer_mm, built["gap_mm"]
    axis = band.T_world_part[:3, 2]                      # away from the run
    pts, nrm = band.sample_face("-v", 3000, np.random.default_rng(1))
    back = pts - gap * axis                              # undo the gap: on the pipe
    assert np.abs(np.hypot(back[:, 1], back[:, 2]) - R).max() < 1e-9
    radial = np.column_stack([np.zeros(len(back)), back[:, 1], back[:, 2]]) / R
    assert np.abs(nrm + radial).max() < 1e-9             # the face looks at the pipe
    assert band.face_plane("-v") is None
    surf = band.surface_desc("-v")
    assert surf["kind"] == "cylinder" and surf["radius_mm"] == R and not surf["outward"]
    e = pts - np.asarray(surf["point_mm"])
    m = np.asarray(surf["axis"])
    assert np.abs(np.linalg.norm(e - (e @ m)[:, None] * m, axis=1) - R).max() < 1e-9
    mesh = band.mesh()
    assert mesh.is_watertight and mesh.is_winding_consistent
    assert band.max_chord_error_mm <= 0.25
    # nothing of the band is inside the pipe
    for name in band.face_names():
        p, _ = band.sample_face(name, 2000, np.random.default_rng(2))
        assert np.hypot(p[:, 1], p[:, 2]).min() > R


def test_cut_band_contains_agrees_with_its_definition():
    band, _ = _mitred_band()
    rng = np.random.default_rng(3)
    q = rng.uniform([-90, -50, -5], [130, 50, 150], (100_000, 3))
    T = band.T_world_part
    p = (q - T[:3, 3]) @ T[:3, :3]

    def sdf(xy, w, h, r):
        d = np.abs(xy) - np.array([w / 2 - r, h / 2 - r])
        return np.linalg.norm(np.clip(d, 0, None), axis=1) + np.minimum(d.max(1), 0) - r

    ref = (sdf(p[:, :2], 100, 50, 6) <= 0) & (sdf(p[:, :2], 94, 44, 3) >= 0) \
        & (p[:, 2] <= band.z1_mm) & (p[:, 2] >= band.bottom_z(p))
    got = band.contains(q)
    assert ref.sum() > 2000
    assert (got != ref).mean() < 2e-4          # the fine-polyline boolean, at the corners


def test_cut_band_rebuilds_from_its_objects_entry():
    for band in (_mitred_band()[0], _built(9, 301)["parts"][1]):
        entry = json.loads(json.dumps(_objects_block([band])[0]))
        assert entry["params"]["base_cut"]["kind"] in ("plane", "cylinder")
        back = from_object(entry)
        assert back.base_cut == band.base_cut
        assert back.part_geometry_id == band.part_geometry_id
        assert np.abs(np.asarray(back.mesh().vertices)
                      - np.asarray(band.mesh().vertices)).max() == 0.0


def test_a_band_without_a_cut_end_is_unchanged():
    spine = rounded_rect_curve([0, 0, 0.0], X, Y, 100.0, 50.0, 6.0)
    band = SweptSlab("B", "workpiece", 1, spine, 0.0, 3.0, 0.6, 100.6, np.eye(4))
    assert band.base_cut is None
    entry = _objects_block([band])[0]
    assert "base_cut" not in entry["params"]                 # stored scenes have no key
    assert set(entry["params"]) == {"spine", "offset_lo_mm", "offset_hi_mm",
                                    "z0_mm", "z1_mm"}
    assert entry["part_geometry_id"].startswith("swept_composite_289.699x3x100")
    assert "base_cut" not in band.surface_desc("+w")
    assert band.face_plane("-v") is not None and band.surface_desc("-v") is None
    assert len(band.mesh().vertices) == 4 * band._n_stations()     # four rings
    # the walls' samples still take their height straight from the stream
    a = band.sample_face("-w", 500, np.random.default_rng(5))[0]
    rng = np.random.default_rng(5)
    rng.random(500)                                          # the spine parameters
    assert np.array_equal(a[:, 2], rng.uniform(0.6, 100.6, 500))


# ---------------------------------------------------------------- draws, gate, frames

def test_the_two_families_are_in_the_d29_table():
    assert D29_TABLE[8] == ("rounded_rect_cut", "T")
    assert D29_TABLE[9] == ("box_saddle", "T")
    # a scene names its family (`seam_families`); a draw that names none takes any
    seen = {sample_d29_seam(np.random.default_rng(s))["config"] for s in range(200)}
    assert seen == set(D29_TABLE)


def test_mitred_box_seam_is_where_the_placed_wall_meets_the_plate():
    for seed in range(20):
        built = _built(8, 100 + seed)
        assert built["curve"].to_parametric()["kind"] == "composite"
        assert box_cut_residual(built) < 1e-9
        g = built["realization"]
        assert MITRE_TILT_DEG[0] <= g["tilt_deg"] <= MITRE_TILT_DEG[1]
        plate, band = built["parts"]
        assert band.base_cut["kind"] == "plane"
        # the outer wall's cut edge is the seam, moved by the gap along the axis
        ts = np.linspace(0.0, band.spine.t_period, 300, endpoint=False)
        edge = band.offset_point(ts, 0.0)
        edge[:, 2] = band.bottom_z(edge)
        T = band.T_world_part
        world = edge @ T[:3, :3].T + T[:3, 3] - built["gap_mm"] * T[:3, 2]
        assert np.abs(world[:, 2]).max() < 1e-9                       # on the plate
        assert rediscover_seam(built).residual_mm(world).max() < 1e-9
    # a seam drawn elsewhere fails the gate
    built["curve"] = mitred_rounded_rect_curve(
        g["center_mm"], X, Y, g["tube_w_mm"], g["tube_h_mm"], g["corner_r_mm"],
        g["tilt_deg"] + 1.0)
    assert box_cut_residual(built) > 1e-2


def test_box_saddle_seam_is_rediscovered_from_the_placed_parts():
    n_gated = 0
    for seed in range(20):
        built = _built(9, 100 + seed)
        assert built["curve"].to_parametric()["kind"] == "section_trace"
        assert curve_distance(rediscover_seam(built), built["curve"]) < 1e-9
        main, band = built["parts"]
        assert band.base_cut["kind"] == "cylinder"
        g = built["realization"]
        assert 0.4 <= g["tube_h_mm"] / (2.0 * g["main_radius_mm"]) <= 0.7
        n_gated += bool(en1993_box_on_chs_violations(g))
    assert n_gated <= 2                         # d0/t0 above 50: about 3 draws in 1000


def test_eurocode_gate_for_a_box_profile_on_a_pipe():
    ok = {"main_radius_mm": 50.0, "main_wall_mm": 5.0, "tube_h_mm": 60.0,
          "tube_w_mm": 100.0, "wall_mm": 3.0, "tilt_deg": 10.0}
    assert en1993_box_on_chs_violations(ok) == []
    for change, word in (({"tube_h_mm": 39.0}, "b1/d0"), ({"tube_w_mm": 401.0}, "h1/d0"),
                         ({"main_wall_mm": 1.9}, "d0/t0"), ({"wall_mm": 2.0}, "2.5 mm"),
                         ({"tilt_deg": 61.0}, "brace angle")):
        assert any(word in v for v in en1993_box_on_chs_violations({**ok, **change})), change


@pytest.mark.parametrize("family", [8, 9])
def test_seam_frames_are_a_fillet_between_the_base_and_the_wall(family):
    built = _built(family, 100)
    weld, bore = curved_seam_set(built, n=96)
    assert (weld["role"], bore["role"]) == ("weld", "bore")
    band = next(p for p in built["parts"] if isinstance(p, SweptSlab))
    axis = band.T_world_part[:3, 2]
    for s, sign in ((weld, +1.0), (bore, -1.0)):
        for key in ("nA", "nB", "approach", "tangent"):
            assert np.abs(np.linalg.norm(s[key], axis=1) - 1.0).max() < 1e-9
        assert np.abs(s["nB"] @ axis).max() < 1e-9                 # normal to the wall
        assert np.abs(np.einsum("ij,ij->i", s["nB"], s["tangent"])).max() < 1e-9
        assert np.abs(np.einsum("ij,ij->i", s["nA"], s["tangent"])).max() < 1e-6
        # the wall normal points out of the profile on the weld, into it on the bore
        out = np.einsum("ij,ij->i", s["nB"], s["points"] - band.T_world_part[:3, 3])
        assert (sign * out > 0.0).all()
    tilt = built["realization"]["tilt_deg"]
    if family == 8:                # acute on the side it leans to, obtuse on the other
        assert weld["dihedral_deg"].min() == pytest.approx(90.0 - tilt, abs=1e-6)
        assert weld["dihedral_deg"].max() == pytest.approx(90.0 + tilt, abs=1e-6)
        assert np.abs(weld["nA"] - Z).max() == 0.0
    else:                          # the flanks open as the pipe falls away
        assert weld["dihedral_deg"].max() > 100.0
    assert bore["cavity_width_mm"] == pytest.approx(
        min(built["realization"]["tube_w_mm"], built["realization"]["tube_h_mm"])
        - 2.0 * band.offset_hi_mm)


# ---------------------------------------------------------------- strata and seeds

def test_the_new_strata_walk_their_own_seed_block():
    assert class_stride("T") == 6 and class_stride("butt") == 4      # as the manifests say
    names = [n for n, *_ in STRATA["T"]]
    assert names[-2:] == ["rounded_rect_cut", "box_saddle"]
    old = set()
    for name in names[:6]:
        seeds = list(itertools.islice(source_seeds("T", name), 100))
        assert all(BASE_SEED <= s < BASE_SEED + 600 for s in seeds)
        assert {(s - BASE_SEED) % 6 for s in seeds} == {names.index(name)}
        old |= set(seeds)
    assert old == set(range(BASE_SEED, BASE_SEED + 600))             # nothing moved
    cut = list(itertools.islice(source_seeds("T", "rounded_rect_cut"), 50))
    sad = list(itertools.islice(source_seeds("T", "box_saddle", 3_000_000), 50))
    assert cut[:3] == [BASE_SEED + EXTENSION_SEED_OFFSET + k for k in (0, 2, 4)]
    assert sad[:3] == [3_000_000 + EXTENSION_SEED_OFFSET + k for k in (1, 3, 5)]
    assert not set(cut) & set(sad)
    assert list(itertools.islice(source_seeds("butt", "arc"), 4)) == \
        [BASE_SEED + k for k in (2, 3, 6, 7)]
    for fam in (8, 9):
        cfg, gen = _curved(fam)
        assert cfg["seam_families"] == [fam] and gen is generate_curved_scene
        assert "hollow_section_limits" not in cfg       # they draw EN sections anyway


# ---------------------------------------------------------------- scenes

def _scene(family: int, fixture: bool, seeds=range(30)):
    cfg, _ = _curved(family)
    cfg["fixture_present"] = fixture
    cfg["density_per_mm2"] = [0.2, 0.2]          # a thin cloud: the geometry is the same
    for seed in seeds:
        try:
            return generate_curved_scene(cfg, 9000 + seed), 9000 + seed
        except SceneRejected:
            continue
    pytest.fail(f"no scene of family {family} in {len(seeds)} seeds")


@pytest.mark.parametrize("family,name,kind,contact", [
    (8, "rounded_rect_cut", "composite", "flat"), (9, "box_saddle", "section_trace", "line")])
def test_scene_of_a_cut_box_profile(family, name, kind, contact):
    import jsonschema
    from weldgen.tacks import tack_rule
    (scene, arrays), seed = _scene(family, fixture=False)
    jsonschema.validate(json.loads(json.dumps(scene)), SCHEMA)
    j = scene["joint"]
    assert (j["type"], j["seam_family"], j["seam_shape"]) == ("T", name, "closed")
    assert j["included_angle_deg"] == pytest.approx(90.0 - j["realization"]["tilt_deg"])
    assert 60.0 <= j["included_angle_deg"] <= 90.0
    weld, bore = scene["seams"]
    assert weld["weldable"] and weld["closed"] and weld["seam_class"] == "fillet"
    assert weld["parametric"]["kind"] == kind and bore["parametric"]["kind"] == kind
    assert weld["face_pair"][1] == "B:-w" and bore["face_pair"][1] == "B:+w"
    assert not bore["weldable"] or bore["reject_reason"] is None
    sym = weld["iso_2553"]
    assert (sym["elementary"], sym["side"], sym["all_around"]) == ("fillet", "arrow", True)
    assert sym["size"]["mm"] == pytest.approx(scene["fit"]["throat_thickness_mm"])
    assert bore["iso_2553"] is None or bore["weldable"]
    # the stored form is the stored samples, and they lie on the stored parts
    band = from_object(next(o for o in scene["objects"] if o["id"] == "B"))
    assert band.base_cut is not None
    for s in (weld, bore):
        pts = arrays[f"seams.npz:{s['sampled']['array']}"]
        curve = from_parametric(s["parametric"])
        assert np.abs(curve.sample(s["sampled"]["density_per_mm"]) - pts).max() < 1e-3
    T = band.T_world_part
    wall = SectionTraceCurve(
        band.spine, T[:3, 3], T[:3, 0], T[:3, 1], -T[:3, 2],
        {"kind": "plane", "point_mm": T[:3, 3], "normal": T[:3, 2]})
    wpts = arrays[f"seams.npz:{weld['sampled']['array']}"].astype(float)
    d = wpts - T[:3, 3]
    on_axis_plane = wpts - np.outer(d @ T[:3, 2], T[:3, 2])      # slid along the axis
    assert wall.residual_mm(on_axis_plane).max() < 1e-3          # float32 samples
    # the tack rule reads the scene as it reads any closed fillet
    tacks = tack_rule(scene, arrays)
    assert len(tacks["points_mm"]) >= 4
    assert set(tacks["seam_id"]) == {weld["id"]}                 # all on the weld seam

    # the fixture-on twin: same geometry, resting as its base rests
    (twin, _), _ = _scene(family, fixture=True, seeds=[seed - 9000])
    assert twin["twin_key"] == scene["twin_key"] and twin["scene_id"] != scene["scene_id"]
    assert twin["joint"]["contact_mode"] == contact
    assert twin["joint"]["realization"] == j["realization"]
    assert [o["id"] for o in twin["objects"]] == ["A", "B", "F"]
