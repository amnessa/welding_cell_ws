"""The seams between two flat plates that are exactly their drawings (2026-12-29).

`mesh_seams.py` finds the seam of a member standing on a surface. Two plates also meet edge to
edge (butt), face to face (lap, edge) and at a corner, and there the pose error decides the
answer: 1-2 mm against a plate of 4 mm is a step, a gap or an overlap that is not there. But the
real set's parts TOUCH as placed (nothing is set by hand), and their shapes are known exactly.
So, for an assembly of exactly two such plates:

  1. `joint_of`   which joint the two registered poses are: T, corner, butt, lap or edge;
  2. `settle`     the smallest motion that brings the plates into the contact this joint has
                  (faces parallel and touching, edges flush or meeting). What the contact does
                  not fix - the angle of a T, the overlap of a lap, the shift along the seam -
                  stays as registered. How far it had to move is the reported fit-up;
  3. `compute_seams`  the generator's own rule, unchanged (`accessibility.enumerate_candidates`
                  with the joint type, as the benchmark's scenes), with the table as the
                  generator's fixture: what faces the table cannot be welded there.

Units are millimetres, the world is the robot's base (+z up). A pair that would have to move
more than `MAX_MOVE_MM` / `MAX_TURN_DEG` is refused with the number: then a pose is wrong, or the
parts do not touch. The exact shapes are the `"exact": true` entries of
models/phase9_primitives.json (scripts/fit_scan_primitives.py), used only while the model file
is still the one they were read from.
"""
from __future__ import annotations

import dataclasses
import hashlib
import json
from pathlib import Path
from typing import Any, Optional, Sequence

import numpy as np

from . import seam_from_registration as sfr

#: How closely touching faces are placed. Not zero: the rule wants disjoint solids.
EPS_MM = 0.01
#: Two plates are parallel (butt, lap, edge) below this angle, standing on each other above it.
PARALLEL_DEG = 20.0
#: Parallel plates whose outlines overlap by more than this lie on each other; less is pose error.
STACK_MM = 8.0
#: Edges this close (across them) and this parallel in a stack are meant to be flush - an edge
#: joint - when they run side by side for FLUSH_SHARE of the LONGER one. A lap also has edges that
#: come close (a plate's end near the base's side), but only for a short stretch. (6 mm / 5 deg
#: took 4 of 30 simulated edge joints for laps, 2026-12-29.)
FLUSH_MM, FLUSH_DEG, FLUSH_SHARE = 10.0, 12.0, 0.6
#: A standing plate whose edge lies this far inside the other's outline makes a T, else a corner.
#: The generator's T keeps its faces 2 t = 8 mm from the edge (layouts: the clearance c), so its middle is
#: 10 mm inside; a corner's plate on top has it 2 mm inside. (5 mm took a corner for a T under pose errors.)
T_INSIDE_MM = 7.0
#: A corner's standing plate is ON the flat one, its outer face about flush with the rim (its middle
#: then lies half a thickness, 2 mm, inside the outline: how the real set is placed, 2026-12-30), or
#: BESIDE it, edge to edge as the generator builds it (2 mm outside). The limit leans to ON.
ON_TOP_INSIDE_MM = -1.0
#: Plates further apart than this do not touch at their registered poses.
APART_MM = 12.0
MAX_MOVE_MM, MAX_TURN_DEG = 12.0, 8.0


class PlateJointError(RuntimeError):
    """The two plates make no joint this module knows at their registered poses."""


# ---------------------------------------------------------------- the exact shapes ------
def exact_entries(models_dir, names: Sequence[str]) -> Optional[dict[str, Any]]:
    """`{"parts": {stem: entry}}` when EVERY named model is a plate that is its drawing, else None."""
    f = Path(models_dir) / "phase9_primitives.json"
    try:
        lib = json.loads(f.read_text())["parts"]
    except (OSError, ValueError, KeyError):
        return None
    out = {}
    for n in names:
        e, m = lib.get(Path(n).stem), Path(models_dir) / n
        if not e or not e.get("exact") or not m.is_file() or \
                hashlib.sha1(m.read_bytes()).hexdigest() != e.get("mesh_sha1"):
            return None
        out[Path(n).stem] = e
    return {"parts": out}


# ---------------------------------------------------------------- small geometry --------
def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _about(R: np.ndarray, pivot) -> np.ndarray:
    D = np.eye(4)
    D[:3, :3] = R
    D[:3, 3] = np.asarray(pivot, float) - R @ np.asarray(pivot, float)
    return D


def _shift(v) -> np.ndarray:
    D = np.eye(4)
    D[:3, 3] = v
    return D


def _align(a, b, pivot) -> np.ndarray:
    """The smallest rotation about `pivot` that takes direction `a` to `b`."""
    from scipy.spatial.transform import Rotation
    a, b = _unit(a), _unit(b)
    ax = np.cross(a, b)
    s = float(np.linalg.norm(ax))
    if s < 1e-12:
        return np.eye(4)
    return _about(Rotation.from_rotvec(ax / s * np.arctan2(s, float(a @ b))).as_matrix(), pivot)


def _half(D: np.ndarray) -> np.ndarray:
    """The motion that, done twice, is `D`."""
    from scipy.spatial.transform import Rotation
    H = np.eye(4)
    H[:3, :3] = Rotation.from_rotvec(0.5 * Rotation.from_matrix(D[:3, :3]).as_rotvec()).as_matrix()
    H[:3, 3] = np.linalg.solve(H[:3, :3] + np.eye(3), D[:3, 3])
    return H


def _moved(part, D: np.ndarray):
    return dataclasses.replace(part, T_world_part=D @ np.asarray(part.T_world_part, float))


class _Plate:
    """A slab or prism as an outline in its own mid-plane."""

    def __init__(self, part):
        self.part = part
        T = np.asarray(part.T_world_part, float)
        self.R, self.c = T[:3, :3], T[:3, 3]
        self.n = self.R[:, 2]
        self.t = float(part.thickness_mm)
        if type(part).__name__ == "Slab":
            hx, hy = float(part.dims_mm[0]) / 2, float(part.dims_mm[1]) / 2
            self.o = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
        else:
            self.o = np.asarray(part.outline_uv, float)
        self.k = len(self.o)

    def world(self, uv) -> np.ndarray:
        return self.c + np.asarray(uv, float) @ self.R[:, :2].T

    def local(self, p) -> np.ndarray:
        return (np.asarray(p, float) - self.c) @ self.R[:, :2]

    def edges(self):
        """(index, end a, end b, direction, outward normal, length), world, on the mid-plane."""
        for i in range(self.k):
            a, b = self.o[i], self.o[(i + 1) % self.k]
            L = float(np.linalg.norm(b - a))
            d = (b - a) / L
            yield i, self.world(a), self.world(b), self.R[:, :2] @ d, self.R[:, :2] @ np.array([d[1], -d[0]]), L

    def inside(self, p) -> float:
        """How far inside the outline a world point lies (negative: outside), in the plate's plane."""
        q = self.local(p)
        e = np.roll(self.o, -1, axis=0) - self.o
        e /= np.linalg.norm(e, axis=1, keepdims=True)
        return float(np.min(e[:, 0] * (q[1] - self.o[:, 1]) - e[:, 1] * (q[0] - self.o[:, 0])))

    @property
    def centre(self) -> np.ndarray:
        return self.world(self.o.mean(0))


def _overlap_depth(P: np.ndarray, Q: np.ndarray) -> float:
    """How deep two convex outlines overlap (negative: how far apart they are), separating axes."""
    best = np.inf
    for o in (P, Q):
        e = np.roll(o, -1, axis=0) - o
        for d in np.column_stack([e[:, 1], -e[:, 0]]) / np.linalg.norm(e, axis=1, keepdims=True):
            p, q = P @ d, Q @ d
            best = min(best, p.max() - q.min(), q.max() - p.min())
    return float(best)


def _shared_run(a0, a1, b0, b1, d) -> tuple[float, np.ndarray]:
    """(length, middle) of the stretch along `d` that two edges have in common; the middle on edge a."""
    pa, pb = sorted((float((a0 - a0) @ d), float((a1 - a0) @ d))), sorted((float((b0 - a0) @ d), float((b1 - a0) @ d)))
    lo, hi = max(pa[0], pb[0]), min(pa[1], pb[1])
    return hi - lo, a0 + 0.5 * (lo + hi) * d


def _facing_edges(A: _Plate, B: _Plate, same: bool, reach: float, turn_deg: float = 10.0):
    """The pair of edges with the longest shared run whose outward normals point the same way
    (`same`, a stack's flush edges, sharing FLUSH_SHARE of the longer) or at each other (a butt),
    at most `reach` mm apart."""
    best = None
    for i, a0, a1, da, oa, La in A.edges():
        for j, b0, b1, db, ob, Lb in B.edges():
            c = float(oa @ ob) * (1.0 if same else -1.0)
            if c < np.cos(np.radians(turn_deg)):
                continue
            run, mid = _shared_run(a0, a1, b0, b1, da)
            off = float((b0 + db * float((mid - b0) @ db) - mid) @ oa)
            need = FLUSH_SHARE * max(La, Lb) if same else 0.4 * min(La, Lb)
            if abs(off) <= reach and run >= need and (best is None or run > best["run"]):
                best = {"run": run, "edge_a": i, "edge_b": j, "mid": mid, "off": off, "out": oa, "dir_a": da, "dir_b": db}
    return best


# ---------------------------------------------------------------- which joint ------------
def _is_arc(p) -> bool:
    return type(p).__name__ == "SweptSlab" and type(p.spine).__name__ == "Arc3D"


def _standing_on(S: _Plate, F: _Plate) -> Optional[dict[str, Any]]:
    """Plate S on plate F: the edge of S that faces one of F's broad faces and meets it."""
    best = None
    for sg in (1.0, -1.0):
        nf = sg * F.n
        for i, a, b, d, o, L in S.edges():
            if float(o @ nf) > -np.cos(np.radians(45.0)):
                continue
            mid = 0.5 * (a + b)
            h = float((mid - F.c) @ nf) - 0.5 * F.t
            inside = F.inside(mid)
            if abs(h) > APART_MM or inside < -APART_MM:
                continue
            if float((S.centre - F.c) @ nf) < 0:           # the plate must be on that face's side
                continue
            if best is None or abs(h) < abs(best["h"]):
                best = {"edge": i, "nf": nf, "h": h, "inside": inside, "mid": mid, "dir": d, "out": o, "length": L}
    return best


def joint_of(A, B) -> dict[str, Any]:
    """The joint two registered plates make: `type` and what `settle` needs of it."""
    if _is_arc(A) or _is_arc(B):
        if not (_is_arc(A) and _is_arc(B)):
            raise PlateJointError("an arc plate and a straight one: no joint rule")
        return {"type": "butt", "arc": True}
    a, b = _Plate(A), _Plate(B)
    tilt = float(np.degrees(np.arccos(np.clip(abs(a.n @ b.n), 0.0, 1.0))))
    if tilt <= PARALLEL_DEG:
        depth = _overlap_depth(a.o, a.local(b.world(b.o)))
        if depth > STACK_MM:
            near = _facing_edges(a, b, same=True, reach=FLUSH_MM, turn_deg=FLUSH_DEG)
            return {"type": "edge" if near else "lap", "overlap_mm": depth}
        near = _facing_edges(a, b, same=False, reach=APART_MM)
        if near is None:
            raise PlateJointError(f"two parallel plates {-depth:.1f} mm apart with no edges facing each other")
        return {"type": "butt", "arc": False}
    ab, ba = _standing_on(b, a), _standing_on(a, b)       # B on A, A on B
    if ab is None and ba is None:
        raise PlateJointError(f"two plates at {tilt:.0f} deg whose edges and faces do not meet")
    # a T has the edge well inside one plate; a corner looks the same from both sides, and then
    # the flat one is the one lying down
    ins = (ab["inside"] if ab else -np.inf, ba["inside"] if ba else -np.inf)
    b_stands = ins[0] > ins[1] if max(ins) > T_INSIDE_MM or ab is None or ba is None else abs(a.n[2]) >= abs(b.n[2])
    contact = ab if b_stands else ba
    out = {"type": "T" if max(ins) > T_INSIDE_MM else "corner", "standing": 1 if b_stands else 0,
           "angle_deg": tilt, "contact": contact}
    if out["type"] == "corner":
        out["on_top"] = bool(contact["inside"] > ON_TOP_INSIDE_MM)
    return out


# ---------------------------------------------------------------- into contact -----------
def _up(plates: Sequence[_Plate]) -> np.ndarray:
    """The table's normal: a plate that lies within 10 deg of level lies on it; else world +z."""
    flat = max(plates, key=lambda p: abs(p.n[2]))
    n = flat.n if flat.n[2] > 0 else -flat.n
    return n if n[2] > np.cos(np.radians(10.0)) else np.array([0.0, 0.0, 1.0])


def _settle_parallel(A, B, joint) -> np.ndarray:
    """The motion of B that puts two parallel plates in contact with A."""
    a, b = _Plate(A), _Plate(B)
    if joint["type"] == "butt":
        e = _facing_edges(a, b, same=False, reach=APART_MM)
        pivot, up = e["mid"], a.n if a.n[2] >= 0 else -a.n
        D = _align(b.n, np.sign(b.n @ a.n) * a.n, pivot)
        m = _Plate(_moved(B, D))                              # undersides level: both lie on the table
        D = _shift(up * (float((a.c - m.c) @ up) - 0.5 * a.t + 0.5 * m.t)) @ D
        e = _facing_edges(a, _Plate(_moved(B, D)), same=False, reach=2 * APART_MM)
        D = _align(e["dir_b"], -e["dir_a"], e["mid"]) @ D
        e = _facing_edges(a, _Plate(_moved(B, D)), same=False, reach=2 * APART_MM)
        return _shift((EPS_MM - e["off"]) * e["out"]) @ D
    pivot = b.c + ((a.c - b.c) @ a.n) * a.n                   # turn about B's own place over A
    D = _align(b.n, np.sign(b.n @ a.n) * a.n, pivot)
    m = _Plate(_moved(B, D))
    dz = float((m.c - a.c) @ a.n)
    D = _shift((np.sign(dz) * (0.5 * (a.t + b.t) + EPS_MM) - dz) * a.n) @ D
    if joint["type"] == "edge":
        e = _facing_edges(a, _Plate(_moved(B, D)), same=True, reach=2 * FLUSH_MM, turn_deg=FLUSH_DEG + 3.0)
        D = _align(e["dir_b"], e["dir_a"], e["mid"]) @ D
        e = _facing_edges(a, _Plate(_moved(B, D)), same=True, reach=2 * FLUSH_MM, turn_deg=FLUSH_DEG + 3.0)
        D = _shift(-e["off"] * e["out"]) @ D
    return D


def _settle_standing(F, S, joint) -> np.ndarray:
    """The motion of the standing plate S that rests its edge on F (a T, and a corner with S on top:
    where it stands on F is as registered), or puts its inner lower edge on F's upper edge (a corner
    with S beside F: the plates meet at their edges). F stays."""
    f, s, c = _Plate(F), _Plate(S), joint["contact"]
    nf, e, mid = c["nf"], c["dir"], c["mid"]
    if joint["type"] == "T" or joint.get("on_top"):
        D = _align(e, e - (e @ nf) * nf, mid)
        s = _Plate(_moved(S, D))
        _, p0, p1, _, out, _ = next(x for x in s.edges() if x[0] == c["edge"])
        low = min(float((0.5 * (p0 + p1) + sg * 0.5 * s.t * s.n - f.c) @ nf) for sg in (1, -1)) - 0.5 * f.t
        return _shift((EPS_MM - low) / float(out @ nf) * out) @ D       # down in its own plane: the seam stays put
    near = max((x for x in f.edges()), key=lambda x: abs(float(x[3] @ e)) - 0.05 * abs(float((mid - x[1]) @ x[4])))
    _, q0, _, d, out, _ = near
    if abs(float(d @ e)) < np.cos(np.radians(15.0)):
        raise PlateJointError("a corner whose two edges are not parallel")
    inner = -1.0 if float(s.n @ out) > 0 else 1.0              # the side of S that looks over F
    pivot = mid + inner * 0.5 * s.t * s.n
    D = _align(e, np.sign(d @ e) * d, pivot)
    line = q0 + 0.5 * f.t * nf + EPS_MM * out
    gap = line - pivot
    return _shift(gap - (gap @ d) * d) @ D


def _arc_frame(p):
    """(centre, u, v, normal, inner radius, outer radius, t0, t1) of an arc plate, world."""
    T = np.asarray(p.T_world_part, float)
    sp = p.spine
    t = np.linspace(0.0, sp.t_period, 41)
    P = np.asarray(sp.point(t), float)
    c2 = _circle3(P)
    m = _unit(P[20] - c2)
    R = float(np.linalg.norm(P[0] - c2))
    side = np.cross(np.array([0.0, 0.0, 1.0]), np.asarray(sp.tangent(t), float)[20])
    inward = 1.0 if float(side @ -m) > 0 else -1.0            # +offset runs towards the centre or away from it
    r = sorted((R - inward * p.offset_lo_mm, R - inward * p.offset_hi_mm))
    half = float(np.arccos(np.clip(_unit(P[0] - c2) @ m, -1, 1)))
    zc = 0.5 * (p.z0_mm + p.z1_mm)
    n = T[:3, 2]
    u = T[:3, :3] @ np.array([m[0], m[1], 0.0])
    return {"c": T[:3, :3] @ np.array([c2[0], c2[1], zc]) + T[:3, 3], "u": u, "n": n, "ri": r[0], "ro": r[1],
            "half": half, "t": abs(p.z1_mm - p.z0_mm)}


def _circle3(P: np.ndarray) -> np.ndarray:
    A = np.column_stack([P[:, :2], np.ones(len(P))])
    s = np.linalg.lstsq(A, -(P[:, :2] ** 2).sum(1), rcond=None)[0]
    return np.array([-s[0] / 2, -s[1] / 2, float(P[0, 2])])


def _settle_arcs(A, B) -> np.ndarray:
    """B against A along their common arc: level undersides, one centre, the edges touching."""
    def pair(a, b):
        if abs(a["ro"] - b["ri"]) <= abs(b["ro"] - a["ri"]):
            return a["ro"], b["ri"], 1.0
        return a["ri"], b["ro"], -1.0
    a, b = _arc_frame(A), _arc_frame(B)
    ra, rb, sg = pair(a, b)
    if abs(ra - rb) > 3.0:
        raise PlateJointError(f"two arc plates whose edges have no common radius ({ra:.0f} and {rb:.0f} mm)")
    up = a["n"] if a["n"][2] >= 0 else -a["n"]
    edge = b["c"] + rb * b["u"]
    D = _align(b["n"], np.sign(b["n"] @ a["n"]) * a["n"], edge)
    b = _arc_frame(_moved(B, D))
    D = _shift(up * (float((a["c"] - b["c"]) @ up) - 0.5 * a["t"] + 0.5 * b["t"])) @ D
    for _ in range(3):                                        # turn about the edge until A's centre lies on B's radius, then close
        b = _arc_frame(_moved(B, D))
        edge = b["c"] + rb * b["u"]
        D = _align(edge - b["c"], edge - a["c"], edge) @ D
        b = _arc_frame(_moved(B, D))
        r = _unit(b["c"] + rb * b["u"] - a["c"])
        D = _shift((ra + sg * EPS_MM - float((b["c"] + rb * b["u"] - a["c"]) @ r)) * r) @ D
    return D


def _size(D: np.ndarray, at: np.ndarray) -> tuple[float, float]:
    """(mm at the point, degrees) of a motion."""
    ang = float(np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1))))
    return float(np.linalg.norm(D[:3, :3] @ at + D[:3, 3] - at)), ang


def settle(A, B) -> tuple[Any, Any, dict[str, Any]]:
    """(A, B, joint): the two plates moved into contact, and the joint with how far each moved.
    A standing plate does all the moving (the camera sees how high the flat one lies, and does
    not see a plate slide in its own plane); two parallel plates share it."""
    joint = joint_of(A, B)
    if joint["type"] in ("T", "corner"):
        F, S = (A, B) if joint["standing"] == 1 else (B, A)
        D = _settle_standing(F, S, joint)
        DA, DB = (np.eye(4), D) if joint["standing"] == 1 else (D, np.eye(4))
        at = joint["contact"]["mid"]
    else:
        D = _settle_arcs(A, B) if joint.get("arc") else _settle_parallel(A, B, joint)
        H = _half(D)
        DA, DB = np.linalg.inv(H), H
        if joint.get("arc"):
            b = _arc_frame(B)
            at = b["c"] + 0.5 * (b["ri"] + b["ro"]) * b["u"]
        else:
            e = _facing_edges(_Plate(A), _Plate(B), same=joint["type"] == "edge", reach=APART_MM, turn_deg=FLUSH_DEG) if joint["type"] != "lap" else None
            at = e["mid"] if e else _Plate(B).centre
    mm, deg = _size(D, at)
    if mm > MAX_MOVE_MM or deg > MAX_TURN_DEG:
        raise PlateJointError(f"a {joint['type']} joint, but the plates are {mm:.1f} mm / {deg:.1f} deg from touching "
                              f"(limits {MAX_MOVE_MM:.0f} mm, {MAX_TURN_DEG:.0f} deg): a pose is wrong, or they do not touch")
    out = {k: v for k, v in joint.items() if k not in ("contact",)}
    out.update({"closed_mm": mm, "closed_deg": deg, "motion": [DA, DB]})
    return _moved(A, DA), _moved(B, DB), out


# ---------------------------------------------------------------- the seams --------------
def _table(parts):
    """The table as the generator's fixture: a large slab under the assembly's lowest point."""
    _, geom, _ = sfr.import_weldgen()
    flat = [_Plate(p) for p in parts if not _is_arc(p)]
    if flat:
        up = _up(flat)
    else:
        n = _arc_frame(parts[0])["n"]
        up = n if n[2] > 0 else -n
    V = np.vstack([np.asarray(p.mesh().vertices, float) for p in parts])
    c = V.mean(0)
    x = _unit(np.cross([0.0, 1.0, 0.0], up))
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = x, np.cross(up, x), up
    T[:3, 3] = c + (float((V @ up).min()) - c @ up - 5.0 - EPS_MM) * up
    return geom.Slab(id="F", role="fixture", object_id=255, dims_mm=(2000.0, 2000.0, 10.0), T_world_part=T), up


def _gap(p: np.ndarray, joint, across: np.ndarray) -> np.ndarray:
    """The signed opening (mm, > 0 gap) between the two plates as REGISTERED at seam points `p`
    (n,3): the points of A and of B that touch there after `settle`, taken back to where the
    registration had them, their distance along `across` (from A to B)."""
    back = [np.linalg.inv(D) for D in joint["motion"]]
    q = [p @ M[:3, :3].T + M[:3, 3] for M in back]
    return (q[1] - q[0]) @ across


def compute_seams(A, B, density_per_mm: float = 1.0, min_seam_length_mm: float = 10.0
                  ) -> tuple[list[dict[str, Any]], dict[str, Any], list[Any]]:
    """(seams in `seam_from_registration.compute_seams`' format, joint, the two parts in contact);
    `joint["access"]` is the rule's parameter block.

    Two fields are new per seam: `joint_type`, and `matches_joint_type` - the generator's name for
    "a weld of the kind this joint has" (off-class ones get no tacks). `fitup_mm` is the opening the
    registration had where the plates are now in contact: measured, with the poses' error in it."""
    acc, _, sampling = sfr.import_weldgen()
    A, B, joint = settle(A, B)
    kind = joint["type"]
    table, up = _table([A, B])
    # the generator's own settings for parts that touch (scene.py: 2 g + |h| + 0.5 with g = h = 0)
    g = EPS_MM
    if kind == "T" or joint.get("on_top"):            # a tilted plate rests on one edge: the other side's opening is part of the joint, and welded
        S = _Plate(B if joint["standing"] == 1 else A)
        g = max(g, S.t * abs(float(np.cos(np.radians(joint["angle_deg"])))))
    t_min = min(abs(p.gauge_mm) for p in (A, B))
    access = {**acc.DEFAULT_ACCESS, "contact_tol_mm": float(min(2 * g + 0.5, 0.95 * t_min)),
              "min_seam_length_mm": float(min_seam_length_mm), "pose_tol_mm": MAX_MOVE_MM}
    if joint.get("arc"):
        seams = [_arc_seam(A, B, table, joint, access, acc, density_per_mm, up)]
    else:
        a, b = _Plate(A), _Plate(B)
        if kind == "T" or kind == "corner":
            F, S = (a, b) if joint["standing"] == 1 else (b, a)
            across = F.n if float((S.centre - F.c) @ F.n) > 0 else -F.n
            across = across if joint["standing"] == 1 else -across
        elif kind == "butt":
            across = _facing_edges(a, b, same=False, reach=APART_MM)["out"]
        else:
            across = a.n if float((b.c - a.c) @ a.n) > 0 else -a.n
        cands = acc.enumerate_candidates([A, B, table], access, joint_type=kind, class_disjoint=True)
        seams = []
        for c in cands:
            if any(f.split(":")[0] == "F" for f in c.face_pair):
                continue                                       # the table's own contacts are nobody's seam
            line = c.p0 is not None and c.length_mm > 1e-6
            p0, p1 = (np.asarray(c.p0, float), np.asarray(c.p1, float)) if line else (None, None)
            if line and (p1 - p0)[int(np.argmax(np.abs(p1 - p0)))] < 0:
                p0, p1 = p1, p0                                # both sides of a joint count from the same end
            g = _gap(np.array([p0, p1]), joint, across) if line else None
            seams.append({
                "id": -1, "face_pair": list(c.face_pair), "seam_class": c.seam_class, "role": "weld", "closed": False,
                "weldable": bool(c.weldable), "reject_reason": c.reject_reason,
                "dihedral_deg": float(c.dihedral_deg), "separation_mm": float(c.separation_mm), "length_mm": float(c.length_mm),
                "fitup_mm": None if g is None else {B.id: [float(g.min()), float(g.max())]},
                "fitup_along_mm": None if g is None else {B.id: [[0.0, float(g[0])], [float(c.length_mm), float(g[1])]]},
                "pose_tol_mm": MAX_MOVE_MM, "p0_mm": None if p0 is None else p0.tolist(), "p1_mm": None if p1 is None else p1.tolist(),
                "n_a": np.asarray(c.n_a, float).tolist(), "n_b": np.asarray(c.n_b, float).tolist(),
                "approach": None if c.approach is None else np.asarray(c.approach, float).tolist(),
                "polyline_mm": sampling.sample_polyline(p0, p1, density_per_mm).astype(float).tolist() if line else [],
                "matches_joint_type": bool(c.matches_joint_type)})
    if joint.get("on_top"):
        # flush with the rim: what a millimetre of pose error leaves outside the plate is a ledge, not a seat for a weld
        F, S = (_Plate(A), _Plate(B)) if joint["standing"] == 1 else (_Plate(B), _Plate(A))
        for s in seams:
            if s["weldable"] and s["p0_mm"] is not None:
                mid = 0.5 * (np.asarray(s["p0_mm"]) + np.asarray(s["p1_mm"]))
                if float((mid - S.c) @ S.n) * float((F.centre - S.c) @ S.n) < 0:
                    s["weldable"], s["reject_reason"] = False, "narrow_ledge"
    for s in seams:
        s["joint_type"] = kind
    seams.sort(key=lambda s: (not s["weldable"], not s["matches_joint_type"], -s["length_mm"]))
    for k, s in enumerate(seams):
        s["id"] = k
    if kind == "corner" and seams and seams[0]["weldable"]:
        joint["angle_deg"] = seams[0]["dihedral_deg"]        # which way it leans: 75 is not 105
    if kind == "lap" and seams and seams[0]["p0_mm"] is not None:
        mid = 0.5 * (np.asarray(seams[0]["p0_mm"]) + np.asarray(seams[0]["p1_mm"]))     # the toe, inside the other plate
        joint["overlap_mm"] = max(_Plate(A).inside(mid), _Plate(B).inside(mid))
    joint["access"] = access
    return seams, joint, [A, B]


def _arc_seam(A, B, table, joint, access, acc, density, up) -> dict[str, Any]:
    """The arc butt's weld: the common arc on the upper face, as the generator's family 7."""
    from .curved_seams import _record
    a, b = _arc_frame(A), _arc_frame(B)
    r = 0.5 * (a["ro"] + b["ri"]) if abs(a["ro"] - b["ri"]) < abs(b["ro"] - a["ri"]) else 0.5 * (b["ro"] + a["ri"])
    c = 0.5 * (a["c"] + b["c"])
    u = _unit(a["u"] + b["u"])
    v = np.cross(up, u)
    ang = lambda f: float(np.arctan2(f["u"] @ v, f["u"] @ u))                # noqa: E731
    lo, hi = max(ang(f) - f["half"] for f in (a, b)), min(ang(f) + f["half"] for f in (a, b))
    if (hi - lo) * r < access["min_seam_length_mm"]:
        raise PlateJointError("two arc plates whose arcs do not lie side by side")
    t = np.linspace(lo, hi, max(2, int(round((hi - lo) * r * density)) + 1))
    top = min(a["t"], b["t"]) if a["t"] != b["t"] else a["t"]
    height = float((a["c"] - c) @ up) - 0.5 * a["t"] + top
    rad = np.cos(t)[:, None] * u + np.sin(t)[:, None] * v
    pts = c + height * up + r * rad
    if (pts[-1] - pts[0])[int(np.argmax(np.abs(pts[-1] - pts[0])))] < 0:
        pts, rad = pts[::-1], rad[::-1]
    back = [np.linalg.inv(D) for D in joint["motion"]]
    q = [pts @ M[:3, :3].T + M[:3, 3] for M in back]
    sg = 1.0 if a["ro"] < b["ro"] else -1.0                                   # from A to B is outwards, or inwards
    gap = sg * np.einsum("ij,ij->i", q[1] - q[0], rad)
    N = np.tile(up, (len(pts), 1))
    s = _record([f"{A.id}:edge", f"{B.id}:edge"], "weld", False, pts, N, N.copy(), gap, B.id, [A, B, table], access, acc)
    s.update({"seam_class": "butt", "separation_mm": EPS_MM, "matches_joint_type": True})
    return s


def seams_of(objects: Sequence[tuple[str, np.ndarray]], registry: dict[str, Any], density_per_mm: float = 1.0,
             pose_units: str = "m") -> dict[str, Any]:
    """The whole answer for two saved objects `(model, 4x4 pose)`: `seams`, `joint` (JSON-ready),
    `access`, the two `parts` in contact, and `objects` - the same models at the poses in contact."""
    if len(objects) != 2:
        raise PlateJointError(f"{len(objects)} plates: the rule is for two")
    parts = sfr.posed_parts(objects, registry, pose_units=pose_units)
    seams, joint, settled = compute_seams(*parts, density_per_mm=density_per_mm)
    k = 1000.0 if pose_units == "m" else 1.0
    out = []
    for (n, T), D in zip(objects, joint.pop("motion")):
        M = np.asarray(T, float).copy()
        M[:3, 3] *= k
        M = D @ M
        M[:3, 3] /= k
        out.append((n, M))
    access = joint.pop("access")
    return {"seams": seams, "joint": joint, "access": access, "parts": settled, "objects": out}


def describe(joint: dict[str, Any]) -> str:
    """One line for the operator."""
    extra = (f" at {joint['angle_deg']:.1f} deg" if joint["type"] in ("T", "corner") else
             f", overlap {joint['overlap_mm']:.1f} mm" if joint["type"] == "lap" else " along the arc" if joint.get("arc") else "")
    extra += "" if "on_top" not in joint else ", standing on the flat plate" if joint["on_top"] else ", standing beside the flat plate"
    return (f"{joint['type']} joint{extra}; brought into contact over {joint['closed_mm']:.1f} mm / {joint['closed_deg']:.1f} deg")
