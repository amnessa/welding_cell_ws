"""The plate configurations of the real set at KNOWN poses, and a depth camera that errs like the
bench's: shared by test_plate_joints.py and test_plate_outline.py (not a test itself). Millimetres."""
from __future__ import annotations

import json
import pathlib
import sys

import numpy as np

PKG = pathlib.Path(__file__).resolve().parents[1]
MODELS = PKG / "models"
sys.path.insert(0, str(PKG))
L = {"P1": 225, "P2": 160, "P3": 180, "T1": 130, "T2": 140, "T3": 165}       # the seam edges (y = 0 in the CAD files)
TABLE_Z = -23.5


def rx(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    T = np.eye(4)
    T[1:3, 1:3] = [[c, -s], [s, c]]
    return T


def rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def tr(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


W = tr(-420, 60, TABLE_Z) @ rz(37)                                           # the assembly in the robot's base


def configs() -> dict:
    d = json.loads((PKG / "config" / "phase9_configurations.json").read_text())["configurations"]
    return {c["id"]: c for c in d if c["group"] == "plates"}


def place(c: dict, beside: bool = False):
    """(CAD poses in the assembly frame, the main weld lines [(p0, p1)] written down by hand; the arc: "arc")."""
    n, f, kind = [p["model"][:-4] for p in c["parts"]], c["fitup"], c["stratum"]
    if kind == "T_line":
        ln, R = L[n[1]], rz(25) @ rx(f["angle_deg"])
        low = min((R[:3, :3] @ [0, 0, z])[2] for z in (0, 4))
        T, out = tr(110, 80, 4 - low) @ R @ tr(-ln / 2, 0, 0), []
        for z in (0, 4):                                                    # both broad faces meet the base's top
            up = R[:3, :3] @ [0, 1, 0]
            q = [(T @ [x, 0, z, 1])[:3] for x in (0, ln)]
            out.append(tuple(p - up * (p[2] - 4) / up[2] for p in q))
        return [np.eye(4), T], out
    if kind == "lap_line":
        ln = L[n[1]]
        T = tr(110, f["overlap_mm"], 4) @ rz(194) @ tr(-ln / 2, 0, 0)
        a, b = (T @ [0, 0, 0, 1])[:2], (T @ [ln, 0, 0, 1])[:2]
        P = a + np.linspace(0, 1, 200001)[:, None] * (b - a)
        P = P[(P[:, 0] >= 0) & (P[:, 0] <= 220) & (P[:, 1] >= 0) & (P[:, 1] <= 160)]
        return [np.eye(4), T], [((*P[0], 4), (*P[-1], 4))]
    if kind == "butt_arc":
        return [tr(0, 150, 0), tr(0, 200, 0)], "arc"
    la, lb = L[n[0]], L[n[1]]
    if kind == "corner_line":
        sh, R = (la - lb) / 2, rx(f["angle_deg"])
        if beside:                                                          # edge to edge, as the generator builds it
            return [np.eye(4), tr(sh, 0, 4) @ R], [((max(0, sh), 0, 4), (min(la, sh + lb), 0, 4))]
        # on the flat plate, the outer face's foot on the rim: the weld is where the inner face meets the top
        P = [R[:3, :3] @ [0, 0, z] for z in (0, 4)]                         # the inner (z = 0) and the outer foot
        T = tr(sh, -P[1][1], 4 - min(P[0][2], P[1][2])) @ R
        up = R[:3, :3] @ [0, 1, 0]
        q = (T @ [0, 0, 0, 1])[:3]
        y = float((q - up * (q[2] - 4) / up[2])[1])
        lo, hi = chord(n[0], y)                                              # the flat plate's sides are slanted
        return [np.eye(4), T], [((max(lo, sh), y, 4), (min(hi, sh + lb), y, 4))]
    elif kind == "butt_line_square":
        sh = 20
        T = tr(lb + sh, 0, 0) @ rz(180)
    else:                                                                   # edge: the second part lies on the first
        sh = -f["shift_mm"]
        T = tr(sh, 0, 4)
    return [np.eye(4), T], [((max(0, sh), 0, 4), (min(la, sh + lb), 0, 4))]


def chord(name: str, y: float) -> tuple[float, float]:
    """The x where the line at height y crosses a plate's outline, in its CAD frame."""
    from admittance_control.plate_joints import exact_entries
    e = exact_entries(MODELS, [name + ".ply"])["parts"][name]
    M, o = np.asarray(e["T_cad_prim"], float), np.asarray(e["outline_uv"], float)
    P = np.column_stack([o, np.zeros(len(o))]) @ M[:3, :3].T + M[:3, 3]
    x = [a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) for a, b in zip(P, np.roll(P, -1, axis=0)) if (a[1] - y) * (b[1] - y) < 0]
    return min(x), max(x)


def world(c: dict, beside: bool = False):
    """[(model name, CAD -> world pose, mm)] of a configuration."""
    return [(p["model"], W @ T) for p, T in zip(c["parts"], place(c, beside)[0])]


def jittered(T: np.ndarray, rng, mm: float, deg: float) -> np.ndarray:
    """`T` with a registration's error: `mm` per axis, `deg` per axis, about the plate's middle."""
    from scipy.spatial.transform import Rotation
    D, c = np.eye(4), (T @ [80, 45, 2, 1.0])[:3]
    D[:3, :3] = Rotation.from_rotvec(np.radians(rng.normal(0, deg, 3))).as_matrix()
    D[:3, 3] = c - D[:3, :3] @ c + rng.normal(0, mm, 3)
    return D @ T


def half_turn(name: str) -> np.ndarray | None:
    """The half turn (CAD frame, mm) that puts a plate exactly onto itself, or None when none does.
    T2 is a parallelogram and has one: the two poses are the same plate in the same place."""
    from admittance_control.plate_joints import exact_entries
    e = exact_entries(MODELS, [name])["parts"][name[:-4]]
    if "outline_uv" not in e:
        return None
    o = np.asarray(e["outline_uv"], float)
    r = 2 * o.mean(0) - o
    if np.abs(o[:, None] - r[None]).max(-1).min(1).max() > 1e-6:
        return None
    P = np.asarray(e["T_cad_prim"], float)
    c = P @ np.array([*o.mean(0), 0.0, 1.0])
    return tr(*c[:3]) @ P_rot(P) @ np.diag([-1.0, -1.0, 1.0, 1.0]) @ P_rot(P).T @ tr(*-c[:3])


def P_rot(P: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = P[:3, :3]
    return out


def in_plane_error(T_mm: np.ndarray, truth: np.ndarray, name: str = "") -> tuple[float, float]:
    """(mm sideways at the plate's middle, degrees of spin) of a flat plate's pose. With its `name`,
    a plate that a half turn puts onto itself is compared with the nearer of its two equal poses."""
    H = half_turn(name) if name else None
    if H is not None:
        return min(in_plane_error(T_mm, truth), in_plane_error(T_mm, truth @ H), key=lambda e: e[1])
    E = np.linalg.inv(truth) @ T_mm
    c = np.array([80, 45, 2, 1.0])
    return float(np.hypot(*(E @ c - c)[:2])), abs(float(np.degrees(np.arctan2(E[1, 0], E[0, 0]))))


def capture(out, objects, start_mm, seed: int, n_views: int = 5, block_mm: float = 0.0, extra=()):
    """A capture folder of `objects` on a table as the D435 sees them at 0.4 m: smooth noise of 1.2 mm,
    everything 1 mm too near, small steps smeared, every view's pose off by 0.7 mm / 0.12 deg.
    `block_mm`: the table that much lower, the set-up on a block. `extra`: more boxes (lo, hi), mm."""
    import open3d as o3d
    from scipy.ndimage import gaussian_filter
    from scipy.spatial.transform import Rotation
    from admittance_control import multiview as mv
    from admittance_control import multiview_capture as mc
    from admittance_control.assembly_mesh import load_ply_mesh
    rng = np.random.default_rng(seed)
    w, h = 640, 360
    K = mc.pinhole(w, h)
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    dirs = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], 2)
    M = []
    for name, T in objects:
        vv, f = load_ply_mesh(MODELS / name)
        M.append(((vv @ T[:3, :3].T + T[:3, 3]) / 1e3, np.asarray(f)))
    centre = np.mean([m[0].mean(0) for m in M], 0)
    boxes = [((-1500, -1000, TABLE_Z - block_mm - 5), (700, 1200, TABLE_Z - block_mm)), *extra]
    if block_mm:
        p = np.vstack([m[0] for m in M]) * 1e3
        boxes.append(((*(p.min(0)[:2] + 40), TABLE_Z - block_mm), (*(p.max(0)[:2] - 40), TABLE_Z)))
    scene = o3d.t.geometry.RaycastingScene()
    for vv, f in M:
        scene.add_triangles(o3d.core.Tensor(vv.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    for lo, hi in boxes:
        b = o3d.geometry.TriangleMesh.create_box(*(np.subtract(hi, lo) / 1e3)).translate(np.asarray(lo) / 1e3)
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(b))
    raws = []
    for k in range(n_views):
        az, el = np.radians(360 / n_views * k + rng.uniform(-10, 10)), np.radians([45, 60][k % 2])
        cam = centre + 0.4 * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
        Tc = mv.look_at(cam, centre, 0.0)
        d = (dirs @ Tc[:3, :3].T).astype(np.float32)
        z = scene.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(cam, d.shape).astype(np.float32), d], 2)))["t_hit"].numpy().astype(float)
        zf = np.where(np.isfinite(z), z, 9.0)
        smooth = gaussian_filter(zf, 2.0)
        z = np.where(np.abs(smooth - zf) < 0.006, smooth, z)
        n = gaussian_filter(rng.normal(size=z.shape), 4)
        z = np.where(np.isfinite(z) & (z < 1.2), z + n * (1.2e-3 / n.std()) - 1e-3 / np.sin(el) + rng.normal(0, 0.6e-3), np.nan)
        Tb = Tc.copy()
        Tb[:3, 3] += rng.normal(0, 0.7e-3, 3)
        Tb[:3, :3] = Rotation.from_rotvec(np.radians(rng.normal(0, 0.12, 3))).as_matrix() @ Tb[:3, :3]
        raws.append(mc.RawView((dirs * z[..., None]).astype(np.float32), Tb, {"k": k, "kind": "planned"}))
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    plane = out / "plane.json"
    plane.write_text(json.dumps({"plane": {"a": 0.0, "b": 0.0, "c": (TABLE_Z - block_mm) / 1e3}}))
    start = []
    for name, T in zip([o[0] for o in objects], start_mm):
        T = np.array(T, float)
        T[:3, 3] /= 1e3
        start.append({"model": name, "pose_static": T.tolist()})
    return mc.save_capture(out / "cap", raws, {"static_frame": "base_link", "objects": start}, {"ground_plane_file": str(plane)})


def refine(cap_dir, **cfg):
    """The replay of a capture with the cell's settings."""
    from admittance_control import multiview_capture as mc
    from admittance_control import multiview_refine as mr
    return mc.refine_capture(mc.load_capture(cap_dir), MODELS,
                             mr.RefineConfig(online_selfcal=False, online_selfcal_min_mm=float("inf"), **cfg))


def mm(T) -> np.ndarray:
    T = np.asarray(T, float).copy()
    T[:3, 3] *= 1000.0
    return T
