"""A part without a registry entry is judged by its own mesh (part_shapes.MeshShape), and a
held part is a support that is solid downwards (multiview_refine, 2026-12-16)."""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

pytest.importorskip("open3d")
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "test")]
from admittance_control import multiview_refine as mr  # noqa: E402
from admittance_control import part_shapes as ps  # noqa: E402
import test_multiview_touching_parts as tt  # noqa: E402


def box_mesh(dx, dy, dz):
    """A box centred on the origin, 12 triangles wound outwards (mm)."""
    v = np.array([[sx * dx / 2, sy * dy / 2, sz * dz / 2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v, f


def tube_mesh(r_out, r_in, length, n=48):
    """A pipe along z with a wall: outer and inner surface and two ring ends (mm)."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = lambda r, z: np.column_stack([r * np.cos(a), r * np.sin(a), np.full(n, z)])
    v = np.vstack([ring(r_out, 0), ring(r_out, length), ring(r_in, 0), ring(r_in, length)])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    f = []
    for k in range(n):
        j = (k + 1) % n
        f += [(o0 + k, o0 + j, o1 + j), (o0 + k, o1 + j, o1 + k)]          # outer wall
        f += [(i0 + k, i1 + j, i0 + j), (i0 + k, i1 + k, i1 + j)]          # inner wall
        f += [(o0 + k, i0 + j, o0 + j), (o0 + k, i0 + k, i0 + j)]          # the end at z = 0
        f += [(o1 + k, o1 + j, i1 + j), (o1 + k, i1 + j, i1 + k)]          # the end at z = length
    return v, f


def write_ply(path, v, f):
    lines = ["ply", "format ascii 1.0", f"element vertex {len(v)}", "property float x", "property float y",
             "property float z", f"element face {len(f)}", "property list uchar int vertex_indices", "end_header"]
    lines += [" ".join(f"{x:.6f}" for x in p) for p in v] + ["3 " + " ".join(str(i) for i in t) for t in f]
    path.write_text("\n".join(lines) + "\n")


def test_a_box_mesh_answers_as_the_box_does():
    s = ps.MeshShape("box.ply", *box_mesh(100.0, 60.0, 10.0))
    assert s.watertight and s.kind == "Mesh" and s.prim is None
    p = np.array([[0, 0, 0.0], [0, 0, 0.020], [0.080, 0, 0], [0, 0, 0.004]])      # metres, CAD frame
    sd, n = s.sdf(p)
    assert np.allclose(sd, [-0.005, 0.015, 0.030, -0.001], atol=2e-5)              # inside 5 mm, 15 and 30 mm out, 1 mm inside
    assert np.allclose(n[1], [0, 0, 1], atol=1e-3) and np.allclose(n[2], [1, 0, 0], atol=1e-3)
    assert np.allclose(n[3], [0, 0, 1], atol=1e-3)                                 # inside: still the OUTWARD normal
    assert s.gauge_mm == pytest.approx(10.0, abs=0.05)
    (bx,) = s.boxes(np.eye(4))
    assert bx["loose"] and np.allclose(sorted(bx["half"]), [0.005, 0.030, 0.050], atol=1e-6)


def test_a_tube_mesh_has_a_hollow_bore_and_a_wall():
    s = ps.MeshShape("tube.ply", *tube_mesh(20.0, 18.0, 50.0))
    assert s.watertight
    sd, n = s.sdf(np.array([[0, 0, 0.025], [0.019, 0, 0.025], [0.030, 0, 0.025]]))
    assert sd[0] > 0.017 and sd[1] < -0.0005 and sd[2] == pytest.approx(0.010, abs=3e-4)   # bore free, wall solid, outside
    assert n[0] @ np.array([1.0, 0, 0]) < -0.9 or abs(n[0][2]) < 0.2               # in the bore the surface faces the axis
    assert s.gauge_mm == pytest.approx(2.0, abs=0.15)


def test_parts_without_a_registry_entry_get_their_mesh_and_open_meshes_do_not(tmp_path):
    v, f = box_mesh(100.0, 60.0, 10.0)
    write_ply(tmp_path / "closed.ply", v, f)
    write_ply(tmp_path / "open.ply", v, f[:-2])                                    # one face missing
    shapes = ps.load_shapes(tmp_path, ["closed.ply", "open.ply", "missing.ply"])
    assert isinstance(shapes["closed.ply"], ps.MeshShape) and shapes["open.ply"] is None and shapes["missing.ply"] is None
    assert ps.load_shapes(tmp_path, ["closed.ply"], mesh_fallback=False)["closed.ply"] is None
    assert ps.stale_entries(tmp_path, ["closed.ply"]) == {}                        # a mesh shape is not a stale entry


def test_a_held_sheet_is_solid_downwards():
    """A block pushed 6 mm THROUGH a 0.8 mm sheet: judged against the sheet alone it overlaps by
    at most half the sheet; with the sheet held (a support on the table) it reads its depth."""
    # tt._box_part has a corner at its origin: the sheet's top face is on z = 0, the block's foot 6 mm below
    sheet = tt._box_part("sheet", (0.200, 0.200, 0.0008), mr._T(np.eye(3), np.array([0.0, 0.0, -0.0008])), seed=1)
    block = tt._box_part("block", (0.020, 0.020, 0.050), mr._T(np.eye(3), np.array([0.090, 0.090, -0.006])), seed=2)
    parts, poses, cfg = [sheet, block], [sheet.T_saved, block.T_saved], mr.RefineConfig()
    assert mr.penetration_mm(parts, poses, 1, cfg) < 0.5
    held = [mr.dataclasses.replace(sheet, support=True), block]
    assert mr.penetration_mm(held, poses, 1, cfg) == pytest.approx(6.0, abs=0.3)
    up = mr._T(np.eye(3), np.array([0.090, 0.090, 0.002]))                         # 2 mm above the sheet: free
    assert mr.penetration_mm(held, [sheet.T_saved, up], 1, cfg) == 0.0
    beside = mr._T(np.eye(3), np.array([0.250, 0.090, -0.006]))                    # past the sheet's edge: not its business
    assert mr.penetration_mm(held, [sheet.T_saved, beside], 1, cfg) == 0.0


def _slab_and_block(block_z, slab_t=0.004, slab_T=None):
    """A 4 mm plate with its top on z = 0 and a 60 mm tall block standing (or not) on it."""
    T = mr._T(np.eye(3), np.array([0.0, 0.0, -slab_t])) if slab_T is None else slab_T
    slab = tt._box_part("slab", (0.220, 0.160, slab_t), T, seed=1)
    block = tt._box_part("block", (0.040, 0.040, 0.060), mr._T(np.eye(3), np.array([0.090, 0.060, block_z])), seed=2)
    return [slab, block], [slab.T_saved, block.T_saved]


def test_a_free_plate_lying_down_has_the_table_under_it():
    """2026-12-29: the 4 mm base was no longer HELD and lost the table; pipes went through it."""
    cfg = mr.RefineConfig()
    parts, poses = _slab_and_block(-0.006)
    assert [p.support for p in mr._on_the_table(parts, poses, cfg)] == [True, False]
    marked = mr._on_the_table(parts, poses, cfg)
    assert mr.penetration_mm(parts, poses, 1, cfg) < 2.1                           # alone: half the plate at most
    assert mr.penetration_mm(marked, poses, 1, cfg) == pytest.approx(6.0, abs=0.3)
    # upside down it is the same plate; standing on its edge it is not on the table
    over = np.diag([1.0, -1.0, -1.0])
    parts, poses = _slab_and_block(-0.006, slab_T=mr._T(over, np.array([0.0, 0.160, 0.0])))
    assert mr.penetration_mm(mr._on_the_table(parts, poses, cfg), poses, 1, cfg) == pytest.approx(6.0, abs=0.3)
    up = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])
    parts, poses = _slab_and_block(0.0, slab_T=mr._T(up, np.array([0.0, 0.0, 0.0])))
    assert not any(p.support for p in mr._on_the_table(parts, poses, cfg))


def test_of_two_stacked_plates_only_the_lower_one_is_on_the_table():
    lower = tt._box_part("lower", (0.220, 0.160, 0.004), mr._T(np.eye(3), np.array([0.0, 0.0, -0.004])), seed=1)
    upper = tt._box_part("upper", (0.220, 0.160, 0.004), mr._T(np.eye(3), np.array([0.120, 0.0, 0.0])), seed=2)
    beside = tt._box_part("beside", (0.100, 0.100, 0.004), mr._T(np.eye(3), np.array([-0.110, 0.0, -0.004])), seed=3)
    parts = [upper, lower, beside]
    assert [p.support for p in mr._on_the_table(parts, [p.T_saved for p in parts], mr.RefineConfig())] == [False, True, True]


def test_a_floating_part_is_lowered_onto_its_plate_and_only_then():
    cfg = mr.RefineConfig(stand_on_plate=True)
    parts, poses = _slab_and_block(0.0061)
    st = mr.stand_on_plate(parts, poses, cfg, [1])
    assert st[1]["mm"] == pytest.approx(6.1, abs=0.01)
    assert (st[1]["D"] @ poses[1])[2, 3] == pytest.approx(0.0, abs=1e-6)
    for z in (0.0003, -0.002, 0.012):                                             # touching, sunk, not a height error
        parts, poses = _slab_and_block(z)
        assert mr.stand_on_plate(parts, poses, cfg, [1]) == {}
