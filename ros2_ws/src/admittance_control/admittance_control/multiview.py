"""Multi-view close-range pose refinement: the VIEW PLANNER (step 2 of
notes/multiview_refine_plan.md, design D2). Pure numpy plus the package's IK, collision
model and transit planner; no ROS.

After the parts are registered and saved, the camera looks again at the centre of the
assembly from K close views (0.4 m instead of ~0.5 m from the scan home, from several
directions), so that the per-view camera errors - the extrinsic's translation, which
turns with the wrist, and the depth bias, along each view's own line of sight - average
out in a joint refinement (step 3). This module decides WHERE to look from:

1. the seam region: surface points of each part 1-30 mm from ANOTHER part's box - the
   faces either side of every place two parts meet, i.e. where the weld roots will be
   (the seams themselves are computed later, by welding_points). Other surface points
   count a little (`background_weight`), the touching faces themselves not at all;
2. candidate camera poses: look-at poses at `distance_m` from the target (the centre of
   the parts' combined box), every `azimuth_step_deg`, at each of `elevations_deg`, at
   each roll about the optical axis (`roll_step_deg`);
3. visibility of the targets from each candidate - depth range (D435i minimum 0.28 m),
   field of view, incidence under `max_incidence_deg`, no part box in the way - first,
   because it is cheap; only candidates that see something get the IK;
4. feasibility: IK on the locked elbow-up branch (`solve_on_branch`), wrist_2 and the
   elbow away from their singularities (the elbow straight is the workspace edge: a
   far-side view at 0.78 m from the base came out at elbow -0.16 rad), and the tool
   (camera body included) clear of the parts by the transit clearance (20 mm). Of the
   rolls of a chosen direction, the one with the least joint travel from home is taken;
5. a greedy pick of `n_views` (then, if the picks span less than
   `min_elevation_spread_deg`, the weakest is swapped for the best feasible view that
   widens it - the extrinsic self-calibration needs it): a target point's 1st, 2nd, 3rd sighting are worth
   `repeat_weights` (1, 0.5, 0.25), so the second view of a face from another side still
   pays, and picks closer than `min_separation_deg` in viewing direction are excluded;
6. the order (nearest neighbour in joint space from the current joints) and the
   collision-free transits between the views, ending with the way home (unwinding the
   wrist, `transit_path(..., unwrap=False)`).
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from .collision import CollisionModel
from .icp import load_ply_mesh, sample_mesh_surface
from .kinematics import JOINT_LIMITS
from .marking import transit_model, transit_path
from .tack_reach import MarkingConfig, _unwrap_to, solve_on_branch


@dataclass
class ViewConfig:
    distance_m: float = 0.40              # camera to target (D435i minimum range 0.28 m)
    elevations_deg: tuple[float, ...] = (45.0, 60.0)   # above the table plane
    # optional: the picked views must span this much elevation (the extrinsic
    # self-calibration determines a vertical common shift through the elevation mix). OFF:
    # the planned 45/60 deg views already measure it to 0.16 mm, a 30 deg view is out of
    # reach on the bench at 0.4 m, and its candidates doubled the planning time.
    min_elevation_spread_deg: float = 0.0
    azimuth_step_deg: float = 30.0
    roll_step_deg: float = 90.0           # about the optical axis
    n_views: int = 5                      # 4 until 2026-12-07 (the view study)
    min_views: int = 2                    # fewer feasible views -> the plan fails
    min_separation_deg: float = 30.0      # between the viewing directions of two picks
    max_incidence_deg: float = 60.0       # surface normal vs the ray to the camera
    min_depth_m: float = 0.28
    max_depth_m: float = 0.60
    hfov_deg: float = 69.0                # D435i colour at 1280x720 (depth is aligned to it)
    vfov_deg: float = 42.0
    seam_band_m: float = 0.03             # a part's points this close to another part's box
    contact_gap_m: float = 0.001          # ... but farther than this (touching faces: hidden)
    background_weight: float = 0.1        # every other surface point
    repeat_weights: tuple[float, ...] = (1.0, 0.5, 0.25)
    occlusion_margin_m: float = 0.002     # the ray stops this short of its own surface
    n_surface_points: int = 6000          # per part, for the targets
    # fewer seam-region points than this (a part alone, parts standing apart): there is no
    # seam to look at, and the views are chosen to see the WHOLE part surfaces instead
    # (2026-12-10: single profiles for the professor's set; a part alone had no candidate at all)
    min_seam_points: int = 200
    # the view study (2026-11-27; scripts/multiview_view_study.py): after the planned views,
    # this many more at RANDOM directions - azimuth anywhere, elevation anywhere in
    # random_elevation_range_deg, a random roll step, the same distance, no seam scoring.
    # They only have to see some part surface, be reachable, and stand at least
    # random_min_separation_deg from every other view. 0: none (the normal run).
    n_random_views: int = 0
    random_elevation_range_deg: tuple[float, float] = (30.0, 75.0)
    # ... and each at its own distance, drawn from this range (2026-12-14, the real test set:
    # views that differ in range as the rendered set's do). The camera reads nothing nearer
    # than min_depth_m (0.28): 0.30-0.50 until the same day, 0.35 keeps the top of a tall part
    # in range (the user). Points beyond max_depth_m (0.60) do not count as seen by the planner
    random_distance_range_m: tuple[float, float] = (0.35, 0.55)
    random_min_separation_deg: float = 10.0
    random_seed: int = 0
    # a third set (2026-12-03, the user's question: does it matter that every view looks at
    # the centre?): this many more random directions whose camera does NOT aim at the centre
    # of the parts but at a point up to offset_radius_m beside it, from the same distance.
    # Same rules as the random views (see some surface, reachable, apart from the others).
    n_offset_views: int = 0
    offset_radius_m: float = 0.05


# ---------------------------------------------------------------- geometry ------------
def look_at(cam_pos: np.ndarray, target: np.ndarray, roll_rad: float = 0.0) -> np.ndarray:
    """base <- camera optical frame (z forward, x right, y down) at `cam_pos` looking at
    `target`; roll 0 has the image 'down' along world -Z, roll turns about the optical axis."""
    cam_pos = np.asarray(cam_pos, float)
    z = np.asarray(target, float) - cam_pos
    z /= np.linalg.norm(z)
    down = np.array([0.0, 0.0, -1.0])
    y0 = down - (down @ z) * z
    if np.linalg.norm(y0) < 1e-6:                       # looking straight down: any 'down'
        y0 = np.array([1.0, 0.0, 0.0]) - z[0] * z
    y0 /= np.linalg.norm(y0)
    x0 = np.cross(y0, z)
    c, s = np.cos(roll_rad), np.sin(roll_rad)
    x, y = c * x0 + s * y0, -s * x0 + c * y0
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = cam_pos
    return T


def box_from_model(verts_m: np.ndarray, T: np.ndarray, name: str) -> dict[str, Any]:
    """The posed model's bounding box (in its own frame) as a collision `box` - exact for
    the plate parts."""
    lo, hi = verts_m.min(0), verts_m.max(0)
    return {"name": name, "type": "box", "centre": T[:3, :3] @ ((lo + hi) / 2) + T[:3, 3],
            "R": T[:3, :3].copy(), "half": (hi - lo) / 2, "group": "scene"}


def surfaces_from_models(objects: Sequence[tuple[str, np.ndarray]], models_dir,
                         n_points: int = 6000, rng: Optional[np.random.Generator] = None):
    """[(points, outward normals)] in the static frame and the parts' boxes, for each saved
    object (model file name, 4x4 pose_static in metres). A part with a registry entry
    (`<models_dir>/weldgen_objects.json`) gets its near-exact collision boxes
    (`part_shapes.Shape.boxes`: 6 per pipe, a chain per band) instead of one bounding
    box: SP3's bounding box covered the plate along the S and hid the seam region from
    every candidate view. Every box carries `part` (the object's index). A part WITHOUT a
    registry entry gets the bounding box of its model in the model's own axes, marked
    `loose`: for a scanned model those axes are not the part's, the box is far larger than
    the part and nearly all of its surface lies inside it (2026-12-10: RF60 and ARC101,
    4 to 20 of 12000 points counted as visible). `visible` does not let a loose box hide
    its own part."""
    from pathlib import Path

    from .part_shapes import load_shapes
    rng = rng or np.random.default_rng(0)
    shapes = load_shapes(models_dir, [name for name, _ in objects])
    surfaces, boxes = [], []
    for i, (name, T) in enumerate(objects):
        T = np.asarray(T, float)
        v, f = load_ply_mesh(Path(models_dir) / name)
        scale = 1e-3 if np.abs(v).max() > 5 else 1.0
        p, n = sample_mesh_surface(v, f, n_points, rng, return_normals=True)
        surfaces.append((p * scale @ T[:3, :3].T + T[:3, 3], n @ T[:3, :3].T))
        label = chr(ord("A") + i)
        shape = shapes.get(name)
        own = (shape.boxes(T, label) if shape is not None
               else [{**box_from_model(v * scale, T, f"part_{label}"), "loose": True}])
        boxes.extend({**b, "part": i} for b in own)
    return surfaces, boxes


def _points_box_distance(pts: np.ndarray, bx: dict[str, Any]) -> np.ndarray:
    local = (pts - bx["centre"]) @ bx["R"]
    return np.linalg.norm(np.maximum(np.abs(local) - bx["half"], 0.0), axis=1)


def _segments_hit_box(origin: np.ndarray, ends: np.ndarray, bx: dict[str, Any]) -> np.ndarray:
    """Does the segment origin -> end[i] pass through the box? (slab test, vectorised)"""
    o = bx["R"].T @ (origin - bx["centre"])
    e = (ends - bx["centre"]) @ bx["R"]
    d = e - o
    t0 = np.zeros(len(ends))
    t1 = np.ones(len(ends))
    for k in range(3):
        dk = d[:, k]
        par = np.abs(dk) < 1e-12
        outside = par & (np.abs(o[k]) > bx["half"][k])
        with np.errstate(divide="ignore", invalid="ignore"):
            ta = (-bx["half"][k] - o[k]) / dk
            tb = (bx["half"][k] - o[k]) / dk
        lo = np.where(par, -np.inf, np.minimum(ta, tb))
        hi = np.where(par, np.inf, np.maximum(ta, tb))
        t0 = np.maximum(t0, lo)
        t1 = np.minimum(t1, hi)
        t1 = np.where(outside, -1.0, t1)
    return t0 <= t1


def seam_targets(surfaces, boxes, cfg: ViewConfig):
    """Target points, normals, weights and owning part index: weight 1 in the seam region
    (1-30 mm from another part's box), `background_weight` elsewhere; points on touching
    faces (within `contact_gap_m` of another part) are dropped."""
    pts, nrm, w, own = [], [], [], []
    for i, (p, n) in enumerate(surfaces):
        # boxes carry their part's index (several per curved part); else one per part
        others = [b for j, b in enumerate(boxes) if b.get("part", j) != i]
        d = (np.min([_points_box_distance(p, b) for b in others], axis=0)
             if others else np.full(len(p), np.inf))
        wi = np.where((d > cfg.contact_gap_m) & (d < cfg.seam_band_m), 1.0, cfg.background_weight)
        keep = d > cfg.contact_gap_m
        pts.append(p[keep]); nrm.append(n[keep]); w.append(wi[keep]); own.append(np.full(keep.sum(), i))
    return np.vstack(pts), np.vstack(nrm), np.concatenate(w), np.concatenate(own)


def visible(T_cam: np.ndarray, pts: np.ndarray, nrm: np.ndarray, boxes, cfg: ViewConfig,
            own: Optional[np.ndarray] = None) -> np.ndarray:
    """Which points the camera at `T_cam` (base <- optical) sees: in depth range and in the
    field of view, facing it within `max_incidence_deg`, and with no part box in the way.
    With `own` (each point's part index) a `loose` box does not hide points of its own part:
    it is not that part's shape, and the facing test already drops the far side."""
    R, c = T_cam[:3, :3], T_cam[:3, 3]
    pc = (pts - c) @ R
    z = pc[:, 2]
    ok = (z > cfg.min_depth_m) & (z < cfg.max_depth_m)
    with np.errstate(divide="ignore", invalid="ignore"):
        ok &= np.abs(pc[:, 0] / z) <= np.tan(np.radians(cfg.hfov_deg) / 2)
        ok &= np.abs(pc[:, 1] / z) <= np.tan(np.radians(cfg.vfov_deg) / 2)
    ray = c - pts
    dist = np.linalg.norm(ray, axis=1)
    ok &= np.einsum("ij,ij->i", nrm, ray) >= np.cos(np.radians(cfg.max_incidence_deg)) * dist
    idx = np.flatnonzero(ok)
    if len(idx):
        ends = pts[idx] + cfg.occlusion_margin_m * ray[idx] / dist[idx, None]
        hit = np.zeros(len(idx), bool)
        for b in boxes:
            h = _segments_hit_box(c, ends, b)
            if own is not None and b.get("loose") and "part" in b:
                h &= own[idx] != b["part"]
            hit |= h
        ok[idx[hit]] = False
    return ok


# ---------------------------------------------------------------- the plan ------------
@dataclass
class View:
    azimuth_deg: float
    elevation_deg: float
    roll_deg: float
    T_cam: np.ndarray                     # base <- camera optical frame
    T_tool0: np.ndarray
    q: Optional[np.ndarray] = None
    seen: Optional[np.ndarray] = None     # bool over the targets
    clearance_m: float = np.inf
    gain: float = 0.0                     # what it added in the greedy pick
    kind: str = "planned"                 # or "random" (ViewConfig.n_random_views), "offset" (n_offset_views)
    rank: int = -1                        # a planned view's place in the greedy pick, 0 first
    aim_offset_m: Optional[np.ndarray] = None   # an offset view: where it aims, from the parts' centre

    @property
    def direction(self) -> np.ndarray:
        return self.T_cam[:3, 2]


@dataclass
class ViewPlan:
    ok: bool
    reason: str
    target_m: np.ndarray
    views: list[View] = field(default_factory=list)          # in visiting order
    paths: list[list[np.ndarray]] = field(default_factory=list)   # q_start -> v1 -> ... -> vK
    home_path: Optional[list[np.ndarray]] = None
    n_candidates: int = 0
    n_feasible: int = 0                   # of the candidates the lazy pick checked
    rejected: dict[str, int] = field(default_factory=dict)
    coverage: dict[str, float] = field(default_factory=dict)
    whole_surface: bool = False           # no seam region between the parts: the targets are the whole surfaces

    def summary(self) -> str:
        els = [round(v.elevation_deg, 1) for v in self.views]
        lines = [f"{'VIEWS OK' if self.ok else 'VIEWS FAILED: ' + self.reason}: {len(self.views)} views "
                 f"(elevations {sorted(set(els))}) "
                 f"of {self.n_feasible} feasible / {self.n_candidates} candidates, target "
                 f"{np.round(self.target_m * 1000).astype(int).tolist()} mm"]
        for k, v in enumerate(self.views):
            what = (f"gain {v.gain:.0f} (pick {v.rank + 1})" if v.kind == "planned" else
                    f"RANDOM at {np.linalg.norm(v.T_cam[:3, 3] - self.target_m) * 1000:.0f} mm" if v.kind == "random"
                    else f"OFFSET (aims {np.linalg.norm(v.aim_offset_m) * 1000:.0f} mm beside the centre)")
            lines.append(f"  view {k + 1}: azimuth {v.azimuth_deg:5.0f}, elevation {v.elevation_deg:3.0f}, "
                         f"roll {v.roll_deg:4.0f} deg; sees {int(v.seen.sum()) if v.seen is not None else 0} "
                         f"targets, {what}; clearance {v.clearance_m * 1000:.0f} mm")
        if self.coverage:
            what = ("no seam region between the parts: the views are chosen for the WHOLE part surfaces\n"
                    "  of the surface" if self.whole_surface else "  of the seam region")
            lines.append(("  " if self.whole_surface else "") + what + " any candidate can see ({:.0%} of it): >=1 view {:.0%}, "
                         ">=2 views {:.0%}".format(self.coverage.get("seeable", 0.0),
                                                  self.coverage.get("seam_1", 0.0),
                                                  self.coverage.get("seam_2", 0.0)))
        if self.rejected:
            lines.append("  rejected: " + ", ".join(f"{k} {n}" for k, n in sorted(self.rejected.items())))
        return "\n".join(lines)


def _reject(rejected: dict[str, int], why: str) -> None:
    rejected[why] = rejected.get(why, 0) + 1


def nearest_in_limits(q: np.ndarray, ref: np.ndarray, margin: float = 0.1,
                      mcfg: Optional[MarkingConfig] = None) -> np.ndarray:
    """Per joint, the 2*pi-equivalent of `q` nearest `ref` that is inside the joint
    limits (with `margin`): continuity without winding past them - a plain unwrap to the
    previous view put wrist_3 at -7.97 rad, beyond the UR's +-2*pi (2026-10-01). With
    `mcfg`, wrist_3 also within `wrist3_window_deg` of its centre (the camera cable,
    `tack_reach.to_cable_window`)."""
    q = np.asarray(q, float).copy()
    for k, (lo, hi) in enumerate(JOINT_LIMITS):
        opts = [q[k] + 2 * np.pi * n for n in range(-3, 4)]
        opts = [x for x in opts if lo + margin <= x <= hi - margin]
        if k == 5 and mcfg is not None:
            w = np.deg2rad(mcfg.wrist3_window_deg) + 1e-9
            opts = [x for x in opts if abs(x - mcfg.wrist3_centre) <= w] or opts
        if opts:
            q[k] = min(opts, key=lambda x: abs(x - ref[k]))
    return q


def plan_views(surfaces, boxes, tool, model: CollisionModel, mcfg: MarkingConfig,
               q_start: np.ndarray, vcfg: Optional[ViewConfig] = None, plan_paths: bool = True,
               rng: Optional[np.random.Generator] = None) -> ViewPlan:
    """Choose, order and connect the views (module doc). `surfaces`/`boxes`: one per saved
    part (`surfaces_from_models`); `model`: the collision model with those parts in it."""
    vcfg = vcfg or ViewConfig()
    rng = rng or np.random.default_rng(0)
    q_start = np.asarray(q_start, float)
    allp = np.vstack([p for p, _ in surfaces])
    target = (allp.min(0) + allp.max(0)) / 2
    plan = ViewPlan(ok=False, reason="", target_m=target)
    if tool.T_tool0_cam is None:
        plan.reason = "the tool model has no camera extrinsic"
        return plan
    pts, nrm, w, own = seam_targets(surfaces, boxes, vcfg)
    if int((w >= 1.0).sum()) < vcfg.min_seam_points:          # no seam between the parts: every surface counts
        w = np.ones(len(w))
        plan.whole_surface = True
    seam = w >= 1.0
    T_cam_tool0 = np.linalg.inv(tool.T_tool0_cam)
    free = dataclasses.replace(model, clearance=max(model.clearance, mcfg.transit_clearance_m))
    sing = np.sin(mcfg.wrist_singularity_margin_rad)

    # 1. every candidate's visibility (cheap); the IK only for those the pick wants
    cands: list[View] = []
    for el in vcfg.elevations_deg:
        for az in np.arange(0.0, 360.0, vcfg.azimuth_step_deg):
            e, a = np.radians(el), np.radians(az)
            cam = target + vcfg.distance_m * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
            for roll in np.arange(0.0, 360.0, vcfg.roll_step_deg):
                plan.n_candidates += 1
                T_cam = look_at(cam, target, np.radians(roll))
                seen = visible(T_cam, pts, nrm, boxes, vcfg, own)
                if not (seen & seam).any():
                    _reject(plan.rejected, "sees no seam region")
                    continue
                cands.append(View(float(az), float(el), float(roll), T_cam, T_cam @ T_cam_tool0, None, seen))
    seeable = np.any([v.seen for v in cands], axis=0) if cands else np.zeros(len(pts), bool)

    feasibility: dict[int, bool] = {}

    def reachable(v: View, tag: str = "") -> bool:
        q = solve_on_branch(v.T_tool0, [q_start, mcfg.home_q], mcfg, rng)
        if q is None:
            _reject(plan.rejected, tag + "no IK on the elbow-up branch")
        elif abs(np.sin(q[4])) < sing:
            _reject(plan.rejected, tag + "wrist_2 near its singularity")
        elif abs(np.sin(q[2])) < sing:
            _reject(plan.rejected, tag + "elbow nearly straight (workspace edge)")
        else:
            d, a_name, b_name = free.min_distance(q)
            if d < free.clearance:
                _reject(plan.rejected, tag + f"collision ({a_name} x {b_name})")
            else:
                v.q, v.clearance_m = q, d
                return True
        return False

    def feasible(k: int) -> bool:
        if k not in feasibility:
            feasibility[k] = reachable(cands[k])
        return feasibility[k]

    # 2. lazy greedy pick: a point's repeated sightings are worth less (repeat_weights),
    # directions closer than min_separation_deg to a pick are out; the best remaining
    # candidate by gain is checked for feasibility, the first feasible one is taken
    counts = np.zeros(len(pts), int)
    rw = np.asarray(vcfg.repeat_weights, float)
    value = lambda c: np.where(c < len(rw), rw[np.minimum(c, len(rw) - 1)], 0.0)
    picked: list[View] = []
    cos_sep = np.cos(np.radians(vcfg.min_separation_deg))
    for _ in range(vcfg.n_views):
        vals = w * value(counts)
        gains = [(float((vals * v.seen).sum()), k) for k, v in enumerate(cands)
                 if feasibility.get(k, True)
                 and not any(v.direction @ p.direction > cos_sep for p in picked)]
        gains.sort(key=lambda g: -g[0])
        chosen = next(((g, k) for g, k in gains if g > 0.0 and feasible(k)), None)
        if chosen is None:
            break
        # the same direction at another roll sees (almost) the same: of those within 2 %
        # of the gain, take the feasible one with the least joint travel from home - the
        # first one checked may be a stretched arm near a limit
        c = cands[chosen[1]]
        sibs = [(g, k) for g, k in gains if k != chosen[1] and g >= 0.98 * chosen[0]
                and cands[k].azimuth_deg == c.azimuth_deg and cands[k].elevation_deg == c.elevation_deg]
        travel = lambda k: float(np.abs(nearest_in_limits(cands[k].q, mcfg.home_q, mcfg=mcfg) - mcfg.home_q).sum())
        best = min([chosen] + [sk for sk in sibs if feasible(sk[1])], key=lambda gk: travel(gk[1]))
        chosen = best
        cands[chosen[1]].gain = chosen[0]
        picked.append(cands[chosen[1]])
        counts += cands[chosen[1]].seen
    # elevation spread for the self-calibration: swap the weakest pick for the best
    # feasible view that widens it, if the greedy pick ended too narrow
    def spread(vs):
        el = [v.elevation_deg for v in vs]
        return max(el) - min(el) if el else 0.0
    if len(picked) >= 2 and spread(picked) < vcfg.min_elevation_spread_deg - 1e-9:
        weakest = min(range(len(picked)), key=lambda k: picked[k].gain)
        rest = picked[:weakest] + picked[weakest + 1:]
        vals = w * value(np.sum([v.seen for v in rest], axis=0))
        alts = sorted(((float((vals * v.seen).sum()), k) for k, v in enumerate(cands)
                       if feasibility.get(k, True) and spread(rest + [v]) >= vcfg.min_elevation_spread_deg - 1e-9
                       and not any(v.direction @ p.direction > cos_sep for p in rest)), key=lambda g: -g[0])
        alt = next(((g, k) for g, k in alts if g > 0.0 and feasible(k)), None)
        if alt is not None:
            cands[alt[1]].gain = alt[0]
            picked = rest + [cands[alt[1]]]
        else:
            _reject(plan.rejected, "no feasible view widens the elevation spread")
    plan.n_feasible = sum(feasibility.values())
    for i, v in enumerate(picked):
        v.rank = i

    # 2b. the view study's random views: drawn, not scored (ViewConfig.n_random_views)
    if vcfg.n_random_views > 0:
        rrng = np.random.default_rng(vcfg.random_seed)
        lo, hi = (np.radians(e) for e in vcfg.random_elevation_range_deg)
        cos_rsep = np.cos(np.radians(vcfg.random_min_separation_deg))
        rolls = np.arange(0.0, 360.0, vcfg.roll_step_deg)
        n_random = 0
        for _ in range(40 * vcfg.n_random_views):
            if n_random >= vcfg.n_random_views:
                break
            a, e, roll = rrng.uniform(0.0, 2 * np.pi), rrng.uniform(lo, hi), float(rrng.choice(rolls))
            dist = float(rrng.uniform(*sorted(vcfg.random_distance_range_m)))
            cam = target + dist * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
            T_cam = look_at(cam, target, np.radians(roll))
            v = View(float(np.degrees(a)), float(np.degrees(e)), roll, T_cam, T_cam @ T_cam_tool0, None,
                     visible(T_cam, pts, nrm, boxes, vcfg, own), kind="random")
            if not v.seen.any():
                _reject(plan.rejected, "random: sees no part surface")
            elif any(v.direction @ p.direction > cos_rsep for p in picked):
                _reject(plan.rejected, "random: too close to another view")
            elif reachable(v, "random: "):
                picked.append(v)
                n_random += 1
        if n_random < vcfg.n_random_views:
            _reject(plan.rejected, f"random: only {n_random} of {vcfg.n_random_views} found")

    # 2c. the view study's offset views: random directions as in 2b, aimed beside the centre
    if vcfg.n_offset_views > 0:
        orng = np.random.default_rng(vcfg.random_seed + 1)
        lo, hi = (np.radians(e) for e in vcfg.random_elevation_range_deg)
        cos_rsep = np.cos(np.radians(vcfg.random_min_separation_deg))
        rolls = np.arange(0.0, 360.0, vcfg.roll_step_deg)
        n_offset = 0
        for _ in range(40 * vcfg.n_offset_views):
            if n_offset >= vcfg.n_offset_views:
                break
            a, e, roll = orng.uniform(0.0, 2 * np.pi), orng.uniform(lo, hi), float(orng.choice(rolls))
            off = orng.normal(size=3)
            off *= vcfg.offset_radius_m * orng.uniform(0.3, 1.0) / np.linalg.norm(off)   # 30-100 % of the radius: never the centre
            aim = target + off
            cam = aim + vcfg.distance_m * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
            T_cam = look_at(cam, aim, np.radians(roll))
            v = View(float(np.degrees(a)), float(np.degrees(e)), roll, T_cam, T_cam @ T_cam_tool0, None,
                     visible(T_cam, pts, nrm, boxes, vcfg, own), kind="offset", aim_offset_m=off)
            if not v.seen.any():
                _reject(plan.rejected, "offset: sees no part surface")
            elif any(v.direction @ p.direction > cos_rsep for p in picked):
                _reject(plan.rejected, "offset: too close to another view")
            elif reachable(v, "offset: "):
                picked.append(v)
                n_offset += 1
        if n_offset < vcfg.n_offset_views:
            _reject(plan.rejected, f"offset: only {n_offset} of {vcfg.n_offset_views} found")

    # 3. visiting order: nearest neighbour in joint space, each q the 2*pi-equivalent
    # nearest the previous one inside the joint limits
    order: list[View] = []
    q_prev = q_start
    left = list(picked)
    while left:
        k = int(np.argmin([np.abs(nearest_in_limits(v.q, q_prev, mcfg=mcfg) - q_prev).sum() for v in left]))
        v = left.pop(k)
        v.q = nearest_in_limits(v.q, q_prev, mcfg=mcfg)
        order.append(v)
        q_prev = v.q

    if plan_paths:
        kept: list[View] = []
        q_prev = q_start
        for v in order:
            path = transit_path(q_prev, v.q, transit_model(model, mcfg, q_prev, v.q), unwrap=False)
            if path is None:
                _reject(plan.rejected, "no collision-free transit")
                continue
            v.q = path[-1]
            plan.paths.append(path)
            kept.append(v)
            q_prev = v.q
        order = kept
        if order:
            plan.home_path = transit_path(q_prev, mcfg.home_q,
                                          transit_model(model, mcfg, q_prev, mcfg.home_q), unwrap=False)

    plan.views = order
    planned = [v for v in order if v.kind == "planned"]
    counts = np.sum([v.seen for v in planned], axis=0) if planned else np.zeros(len(pts), int)
    # coverage of the seam region that ANY candidate could see (the underside of a
    # plate is in the seam band too, and no camera above the table ever sees it)
    reach = seam & seeable
    if reach.any():
        plan.coverage = {"seam_1": float((counts[reach] >= 1).mean()),
                         "seam_2": float((counts[reach] >= 2).mean()),
                         "seeable": float(reach.sum() / max(seam.sum(), 1))}
    if len(order) < vcfg.min_views:
        plan.reason = (f"only {len(order)} usable view(s), need {vcfg.min_views} "
                       f"({plan.n_feasible} feasible of {plan.n_candidates})")
    elif plan_paths and plan.home_path is None:
        plan.reason = "no collision-free way home from the last view"
    else:
        plan.ok = True
    return plan
