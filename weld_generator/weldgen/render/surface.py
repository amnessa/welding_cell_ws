"""Tier-2 surface option: the assembly stands on a RECONSTRUCTED table (rule `surface-0.1`).

lab_v1 lays a photograph on a plane under the workpiece. A photograph is right only from where
it was taken; every other camera sees its objects flat and stretched (found 2026-12-18 on the
train_v1 renders). A config with a `surface:` block replaces the plane by a surface
reconstructed from a video walk-around (`scripts/reconstruct_surface.py`, `out/surfaces/`): a
metric height map of a real table with its clutter, textured from the video. It is geometry,
so every camera sees it in correct perspective, its objects have parallax, and they are in the
depth image and can hide things - which is why its placement is checked like clutter's.

Placement (draws from `render_rng(scene_id, render_id + "|surface")`):
  1. a surface of the set; a yaw; a spot on its FREE table (cells at the table top, an eroded
     margin away from anything raised) where the assembly's footprint, turned by that yaw and
     grown by `clearance_mm`, covers free cells only - found for all spots at once by
     correlating the footprint with the map of what is not free (on a coarse grid);
  2. no camera inside or within `camera_margin_mm` of the surface;
  3. view 0 (the tier-1 twin): none of the tier-1-visible points and none of its visible
     primary-seam points may be hidden by the surface - the twin gate compares that view;
  4. every drawn view keeps at most `max_seam_occluded_fraction` of its visible seam hidden.
A spot failing 2-4 is drawn again, up to `max_attempts`; then the next surface is tried.

The placed surface hides points through `SurfaceItem.hides` - a ray march over a coarse map of
its RAISED cells only (the flat table hides nothing above it) - which the analytic seam and
tack masks apply next to the clutter's occluders.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..visibility import visible_mask
from .clutter import _rays, _rot_z, hull2d

#: 0.2 (2026-12-22, before the full tier-2 render): only raised cells block a ray - the bottom seam line of a
#: bent butt lies 1-2 mm under the table top and bare table "hid" it everywhere, so about 1 % of the scenes
#: found no place - and a camera may come nearer to bare table (`camera_table_margin_mm`) than to an object.
RULE = "surface-0.2"
PATH_KEYS = ("surfaces_manifest",)
OCCLUDER_CELL_MM = 8.0
FIT_CELL_MM = 8.0            # the grid the footprint is fitted on (block-wise: a coarse cell is free if all of it is)


def load_surfaces(cfg: dict, root: str | Path) -> dict | None:
    """The surface manifest (`scripts/reconstruct_surface.py --manifest`) with its directory, or
    None when the config has no `surface:` block."""
    rel = (cfg.get("surface") or {}).get("surfaces_manifest")
    if not rel:
        return None
    mpath = Path(root) / rel
    if not mpath.exists():
        raise FileNotFoundError(f"surfaces manifest {mpath} is missing: run scripts/reconstruct_surface.py")
    m = json.loads(mpath.read_text()); m["_dir"] = str(mpath.parent)
    return m


@dataclass
class Surface:
    """A reconstructed surface as loaded: its own frame, mm, z = 0 at the table top."""
    name: str
    vertices: np.ndarray
    faces: np.ndarray
    st: np.ndarray
    height: np.ndarray            # (Hg, Wg), row 0 = y0
    free: np.ndarray
    valid: np.ndarray
    bounds: tuple
    cell: float
    texture: str
    clear_mm: np.ndarray = field(default=None)   # distance of a free cell to the nearest non-free one

    def __post_init__(self):
        from scipy.ndimage import distance_transform_edt
        self.clear_mm = distance_transform_edt(self.free) * self.cell
        k = max(1, int(round(FIT_CELL_MM / self.cell))); Hg, Wg = self.free.shape
        self.fit_k = k
        self.blocked = ~self.free[:Hg // k * k, :Wg // k * k].reshape(Hg // k, k, Wg // k, k).all(axis=(1, 3))

    def spots_for(self, footprint: np.ndarray, clearance_mm: float) -> np.ndarray:
        """Surface-frame points (n, 2) where a convex footprint (its vertices relative to the
        point, surface frame, mm) grown by `clearance_mm` lies on free cells only."""
        from scipy.signal import fftconvolve
        step = self.cell * self.fit_k
        reach = float(np.abs(footprint).max()) + clearance_mm + step
        n = int(np.ceil(reach / step)); off = np.arange(-n, n + 1) * step
        ox, oy = np.meshgrid(off, off)
        P = np.column_stack([ox.ravel(), oy.ravel()])
        e = np.roll(footprint, -1, axis=0) - footprint                       # hull edges, counter-clockwise
        nrm = np.column_stack([e[:, 1], -e[:, 0]]); nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        inward = ((footprint.mean(0)[None] - footprint) * nrm).sum(1) > 0     # make every normal point outwards
        nrm[inward] *= -1.0
        dist = ((P[:, None, :] - footprint[None]) * nrm[None]).sum(-1).max(1)   # > 0 outside
        kern = (dist <= clearance_mm + 0.71 * step).reshape(len(off), len(off)).astype(np.float32)
        hits = fftconvolve(self.blocked.astype(np.float32), kern[::-1, ::-1], mode="same")
        # the footprint must also stay on the map
        inside = fftconvolve(np.ones_like(hits), kern[::-1, ::-1], mode="same") > kern.sum() - 0.5
        iy, ix = np.nonzero((hits < 0.5) & inside)
        x0, _, y0, _ = self.bounds
        return np.column_stack([x0 + (ix + 0.5) * step, y0 + (iy + 0.5) * step])

    def height_at(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(height, inside) at surface-frame points (nearest cell; 0 and False off the map)."""
        x0, x1, y0, y1 = self.bounds
        ix = np.floor((xy[:, 0] - x0) / self.cell).astype(int); iy = np.floor((xy[:, 1] - y0) / self.cell).astype(int)
        ok = (ix >= 0) & (ix < self.height.shape[1]) & (iy >= 0) & (iy < self.height.shape[0])
        h = np.zeros(len(xy)); inside = np.zeros(len(xy), bool)
        h[ok] = self.height[iy[ok], ix[ok]]; inside[ok] = self.valid[iy[ok], ix[ok]]
        return h, inside


_CACHE: dict = {}


def load_surface(surfaces: dict, entry: dict) -> Surface:
    key = (surfaces["_dir"], entry["name"])
    if key not in _CACHE:
        d = Path(surfaces["_dir"]) / entry["name"]
        z = np.load(d / "surface.npz")
        _CACHE[key] = Surface(entry["name"], z["vertices"].astype(float), z["faces"].astype(np.int64), z["st"].astype(float),
                              z["height_mm"].astype(float), z["free"].astype(bool), z["valid"].astype(bool),
                              tuple(float(v) for v in z["bounds_mm"]), float(z["cell_mm"]), str(d / "surface.png"))
    return _CACHE[key]


def _coarse(s: Surface, snap_mm: float) -> tuple[np.ndarray, float]:
    """The occluder: the height map on `OCCLUDER_CELL_MM` cells, each the MAXIMUM of its block
    (never lower than the surface) and 0 where nothing is raised - the flat table hides nothing
    above it. Returns (heights, cell size)."""
    k = max(1, int(round(OCCLUDER_CELL_MM / s.cell)))
    Hg, Wg = s.height.shape; Hc, Wc = Hg // k, Wg // k
    h = np.where(s.valid, s.height, 0.0)[:Hc * k, :Wc * k].reshape(Hc, k, Wc, k).max(axis=(1, 3))
    return np.where(h > snap_mm, h, 0.0), s.cell * k


def heightfield_hits(h: np.ndarray, step: float, x0: float, y0: float, T_world_surface: np.ndarray,
                     origins, directions, t_max, t_min: float = 0.25, march_mm: float = 2.0) -> np.ndarray:
    """True where a world-frame ray (origin, unit direction, length t_max) passes below the
    height field `h` (surface frame, cell `step`, corner (x0, y0)) between t_min and t_max.

    A march in `march_mm` steps, each ray only as far as it is below the field's highest
    point. Brute force against the field's triangles gave the same answer at 60 s per
    placement attempt and 10 s per view (2026-12-18); this is milliseconds."""
    o = np.asarray(origins, float); d = np.asarray(directions, float); tm = np.asarray(t_max, float)
    out = np.zeros(len(o), bool)
    hmax = float(h.max())
    if not len(o) or hmax <= 0.0:
        return out
    Ti = np.linalg.inv(T_world_surface)
    os_ = o @ Ti[:3, :3].T + Ti[:3, 3]; ds = d @ Ti[:3, :3].T
    # the part of the ray under z = hmax
    with np.errstate(divide="ignore", invalid="ignore"):
        t_top = np.where(ds[:, 2] > 1e-9, (hmax - os_[:, 2]) / ds[:, 2], np.where(os_[:, 2] < hmax, np.inf, -1.0))
    t_end = np.minimum(tm, t_top)
    live = np.flatnonzero(t_end > t_min)
    if not len(live):
        return out
    n = int(np.ceil(min(float(t_end[live].max()), 4000.0) / march_mm))
    Hc, Wc = h.shape
    for k in range(1, n + 1):
        t = t_min + (k - 0.5) * march_mm
        live = live[(t_end[live] > t) & ~out[live]]
        if not len(live):
            break
        P = os_[live] + t * ds[live]
        ix = np.floor((P[:, 0] - x0) / step).astype(int); iy = np.floor((P[:, 1] - y0) / step).astype(int)
        ok = (ix >= 0) & (ix < Wc) & (iy >= 0) & (iy < Hc)
        hit = np.zeros(len(live), bool)
        hc = h[iy[ok], ix[ok]]
        hit[ok] = (hc > 0.0) & (P[ok, 2] < hc)        # only what is RAISED blocks: a point just under the table top is not under an object
        out[live[hit]] = True
    return out


@dataclass
class SurfaceItem:
    """A placed surface, in the world frame."""
    name: str
    record: dict
    T_world_surface: np.ndarray
    vertices: np.ndarray          # world, mm
    faces: np.ndarray
    st: np.ndarray
    texture: str
    coarse: np.ndarray = None     # the occluder height map (`_coarse`)
    coarse_step: float = 0.0
    surface: Surface = None

    def hides(self, origins, directions, t_max) -> np.ndarray:
        """True for the rays (as `clutter._rays` returns them) the surface's objects block."""
        x0, _, y0, _ = self.surface.bounds
        return heightfield_hits(self.coarse, self.coarse_step, x0, y0, self.T_world_surface, origins, directions, t_max)

    def free_at(self, xy_world: np.ndarray, margin_mm: float = 0.0) -> np.ndarray:
        """True where a world-frame point is on free table, `margin_mm` from anything raised."""
        Ti = np.linalg.inv(self.T_world_surface)
        p = np.asarray(xy_world, float) @ Ti[:2, :2].T + Ti[:2, 3]
        s = self.surface; x0, _, y0, _ = s.bounds
        ix = np.floor((p[:, 0] - x0) / s.cell).astype(int); iy = np.floor((p[:, 1] - y0) / s.cell).astype(int)
        ok = (ix >= 0) & (ix < s.free.shape[1]) & (iy >= 0) & (iy < s.free.shape[0])
        out = np.zeros(len(p), bool)
        out[ok] = s.clear_mm[iy[ok], ix[ok]] > margin_mm
        return out


def place_surface(rng, scfg: dict, scene: dict, parts, meshes, views: list, cloud: dict, seams: dict,
                  surfaces: dict) -> tuple[SurfaceItem | None, dict]:
    """Draw the surface and the assembly's place on it. Returns `(item, record)`."""
    rec = {"rule": RULE, "placed": False, "tried": []}
    clearance = float(scfg["clearance_mm"]); margin = float(scfg["camera_margin_mm"])
    max_hidden = float(scfg["max_seam_occluded_fraction"]); snap = float(scfg.get("flat_mm", 5.0))
    table_margin = float(scfg.get("camera_table_margin_mm", margin))         # over bare table
    z0 = float(min(m.vertices[:, 2].min() for m in meshes))
    assembly = hull2d(np.concatenate([np.asarray(m.vertices)[:, :2] for m in meshes]))
    centre = assembly.mean(0)
    drawable = [v for v in views if v.get("view_kind") != "undrawable"]
    cams = np.array([np.asarray(v["T_world_cam"], float)[:3, 3] for v in drawable])

    cam0 = scene["camera"]; T0 = np.asarray(cam0["T_world_cam"], float)
    vis_t1 = np.flatnonzero(np.asarray(cloud["visible_from_cam"], bool))
    n_keep = int(scfg.get("view0_points", 4000))
    if len(vis_t1) > n_keep:
        vis_t1 = np.sort(np.random.default_rng(0).choice(vis_t1, n_keep, replace=False))
    prot_pts = [np.asarray(cloud["xyz"], float)[vis_t1]]; prot_lift = [np.asarray(cloud["normals"], float)[vis_t1]]
    seam_pts = np.concatenate([p for p, _ in seams.values()]) if seams else np.zeros((0, 3))
    seam_ap = np.concatenate([a for _, a in seams.values()]) if seams else np.zeros((0, 3))
    per_view = []
    for v in drawable:
        K, T = np.asarray(v["K"], float), np.asarray(v["T_world_cam"], float)
        vis = (visible_mask(seam_pts, seam_ap, parts, T, K, int(v["width"]), int(v["height"]), 0.0, face_test=False)
               if len(seam_pts) else np.zeros(0, bool))
        if v["view"] == 0:
            prot_pts.append(seam_pts[vis]); prot_lift.append(seam_ap[vis])
        else:
            per_view.append((v["view"], _rays(seam_pts[vis], seam_ap[vis], T[:3, 3])))
    prot = _rays(np.concatenate(prot_pts), np.concatenate(prot_lift), T0[:3, 3])

    entries = list(surfaces["surfaces"])
    order = [int(i) for i in rng.permutation(len(entries))]
    for si in order:
        s = load_surface(surfaces, entries[si])
        trial = {"name": s.name, "attempts": 0, "reasons": {}}
        rec["tried"].append(trial)
        hc, hstep = _coarse(s, snap); x0, _, y0, _ = s.bounds
        for attempt in range(1, int(scfg["max_attempts"]) + 1):
            trial["attempts"] = attempt
            yaw = float(rng.uniform(0.0, 360.0))
            T = np.eye(4); T[:3, :3] = _rot_z(yaw)
            fits = s.spots_for((assembly - centre) @ T[:2, :2], clearance)   # the footprint in the surface frame
            if not len(fits):
                trial["reasons"]["no free spot at this yaw"] = trial["reasons"].get("no free spot at this yaw", 0) + 1
                continue
            spot = fits[int(rng.integers(len(fits)))]
            T[:2, 3] = centre - T[:2, :2] @ spot; T[2, 3] = z0            # the spot goes under the assembly's centre
            why = None
            if len(cams):
                Ti = np.linalg.inv(T); cs = cams @ Ti[:3, :3].T + Ti[:3, 3]
                h, inside = s.height_at(cs[:, :2])
                if (inside & (cs[:, 2] < h + np.where(h > snap, margin, table_margin))).any():
                    why = "camera"
            hidden = {}
            if why is None:
                if heightfield_hits(hc, hstep, x0, y0, T, *prot).any():
                    why = "hides view 0"
                else:
                    for view, rays in per_view:
                        f = float(heightfield_hits(hc, hstep, x0, y0, T, *rays).mean()) if len(rays[0]) else 0.0
                        hidden[str(view)] = f
                        if f > max_hidden:
                            why = "hides a drawn view's seam"; break
            if why is not None:
                trial["reasons"][why] = trial["reasons"].get(why, 0) + 1
                continue
            item = SurfaceItem(s.name, {}, T, s.vertices @ T[:3, :3].T + T[:3, 3], s.faces, s.st, s.texture, hc, hstep, s)
            item.record = {"name": s.name, "sha256": entries[si].get("sha256"), "yaw_deg": yaw,
                           "spot_mm": [float(spot[0]), float(spot[1])], "T_world_surface": T.tolist(),
                           "spots_that_fit": int(len(fits)), "attempts": attempt,
                           "seam_hidden_fraction": hidden, "occluder_cell_mm": hstep,
                           "roughness": float(rng.uniform(*scfg.get("roughness", (0.6, 0.9))))}
            rec.update(placed=True, **item.record)
            return item, rec
    return None, rec
