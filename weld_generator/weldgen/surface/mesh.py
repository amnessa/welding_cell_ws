"""Height map -> a renderable surface: mesh, ortho texture, free-space map, record.

`dsm.npz` (scripts/surface_dense.py) holds heights above the table top (z = 0, flat cells
snapped onto it). Here the table itself is cut out - the rectangle around the region where
cells at the table top are dense - and the height map inside it is triangulated on its own grid, with `st` =
the ortho texture; cells too few frames saw are left out.

Files written next to the dsm:
    surface.npz    vertices (mm), faces, st, height_mm, free (bool grid), bounds - what the renderer loads
    surface.png    the ortho texture (row 0 = the largest y, so st = ((x - x0) / Lx, (y - y0) / Ly))
    surface.obj/.mtl   the same mesh for a viewer
    preview_height.png, surface.json

Pruning (rule surface-recon-0.2, `prune_tall`): a height map has one height per cell, so a
tall object comes out as a tower with smeared, jagged walls. Whatever stands higher than
`prune_above_mm` is therefore taken off the table: narrow spikes are levelled, tall objects are
removed with a margin and the table texture is filled in where they stood (patches copied from
the clear table), and a side of the table that tall objects mostly occupy is trimmed away.
Low clutter (knives, clamps, plates, cables) stays as it is.

Flattening (rule surface-recon-0.3, `flatten.py`, 2026-12-19): the dense step now takes the
slow rise of the reconstructed table top out before it snaps (the cell table's plywood read
up to 8 mm high along one side and came out as a band of square steps), and raised regions
smaller than 700 mm2 are put back on the table top, there and here.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .flatten import drop_specks

#: a patch where the views disagree is cut at the table's border only if it is smaller than this share of the table
MAX_BORDER_CUT_SHARE = 0.2



RULE = "surface-recon-0.3"


def prune_tall(h, valid, r, above_mm=40.0, grow_mm=12.0, margin_mm=12.0, spike_mm=18.0, spike_jump_mm=25.0,
               strip_mm=20.0, strip_fraction=1 / 3):
    """Take what stands higher than `above_mm` off a height map `h` (mm, cell `r` mm, bool `valid`).

    1. spikes: a peak narrower than `spike_mm` that rises more than `spike_jump_mm` over the
       grey opening of the map is levelled to it (a thin leg, a stereo outlier);
    2. tall objects: a connected region of cells above `grow_mm` whose top is above `above_mm`,
       widened by `margin_mm`;
    3. sides: while more than `strip_fraction` of the outermost `strip_mm` of a side of the
       table rectangle is tall object, that strip is cut off the table.
    Returns (h, valid, removed, info): `removed` = the cells of tall objects left inside the
    table, set to height 0 - their texture is NOT the table's and must be filled in."""
    h = h.astype(np.float32).copy(); valid = valid.copy()
    ks = max(3, int(round(spike_mm / r)) | 1)
    opened = cv2.morphologyEx(h, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ks, ks)))
    spikes = valid & (h - opened > spike_jump_mm)
    h[spikes] = opened[spikes]
    nlab, lab = cv2.connectedComponents((valid & (h > grow_mm)).astype(np.uint8))
    peak = np.zeros(nlab, np.float32); np.maximum.at(peak, lab.ravel(), h.ravel()); peak[0] = 0.0
    tall = (peak > above_mm)[lab]
    n_tall = int((peak > above_mm).sum())
    km = int(round(2 * margin_mm / r)) | 1
    removed = (cv2.dilate(tall.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (km, km))) > 0) & valid
    trimmed = [0.0, 0.0, 0.0, 0.0]
    if removed.any():
        (cx, cy), _, ang = cv2.minAreaRect(cv2.findNonZero(valid.astype(np.uint8)))
        a = np.radians(ang); jj, ii = np.meshgrid(np.arange(h.shape[1]), np.arange(h.shape[0]))
        u = ((jj - cx) * np.cos(a) + (ii - cy) * np.sin(a)) * r; v = (-(jj - cx) * np.sin(a) + (ii - cy) * np.cos(a)) * r
        lim = [float(u[valid].min()), float(u[valid].max()), float(v[valid].min()), float(v[valid].max())]
        while lim[1] - lim[0] > 4 * strip_mm and lim[3] - lim[2] > 4 * strip_mm:
            inside = valid & (u >= lim[0]) & (u <= lim[1]) & (v >= lim[2]) & (v <= lim[3])
            strips = (inside & (u < lim[0] + strip_mm), inside & (u > lim[1] - strip_mm),
                      inside & (v < lim[2] + strip_mm), inside & (v > lim[3] - strip_mm))
            frac = [float(removed[s].mean()) if s.any() else 0.0 for s in strips]
            k = int(np.argmax(frac))
            if frac[k] <= strip_fraction:
                break
            lim[k] += strip_mm if k in (0, 2) else -strip_mm; trimmed[k] += strip_mm
        valid &= (u >= lim[0]) & (u <= lim[1]) & (v >= lim[2]) & (v <= lim[3])
        removed &= valid
    h[removed] = 0.0; h[~valid] = 0.0
    info = {"above_mm": above_mm, "grow_mm": grow_mm, "margin_mm": margin_mm, "spike_cells_levelled": int(spikes.sum()),
            "tall_regions": n_tall, "removed_area_m2": float(removed.sum() * r * r * 1e-6), "sides_trimmed_mm": trimmed}
    return h, valid, removed, info


def fill_texture(rgb, hole, source):
    """`rgb` with the pixels of `hole` replaced by patches copied from `source` (both bool, the
    texture's size): xphoto's shift-map inpainting, restricted to the box around both, pasted
    with a soft edge. Nothing outside `hole` changes."""
    if not hole.any() or not source.any():
        return rgb
    ys, xs = np.nonzero(hole | source); y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    lab = cv2.cvtColor(np.ascontiguousarray(rgb[y0:y1, x0:x1]), cv2.COLOR_RGB2Lab); out = np.zeros_like(lab)
    cv2.setRNGSeed(0)
    cv2.xphoto.inpaint(lab, source[y0:y1, x0:x1].astype(np.uint8) * 255, out, cv2.xphoto.INPAINT_SHIFTMAP)
    fill = cv2.cvtColor(out, cv2.COLOR_Lab2RGB).astype(np.float32)
    w = cv2.GaussianBlur(hole[y0:y1, x0:x1].astype(np.float32), (0, 0), 3.0)
    w = np.maximum(w, hole[y0:y1, x0:x1].astype(np.float32) * 0.999)[..., None]      # all of the hole, a soft rim outside it
    res = rgb.copy(); res[y0:y1, x0:x1] = np.round(w * fill + (1.0 - w) * rgb[y0:y1, x0:x1]).astype(np.uint8)
    return res


def between_table(table: np.ndarray, cut: np.ndarray, angle_deg: float) -> np.ndarray:
    """The cells of `cut` that have cells of `table` on both sides, along one of the table's own two
    directions (`angle_deg`: of its sides). The floor beyond an edge has table on one side only; a
    glossy patch that merely TOUCHES the edge lies between table - cutting it left a ragged hole of
    600 cm2 in the welding table (seen in the tier-2 renders of 2026-12-22)."""
    H, W = table.shape; n = int(np.ceil(np.hypot(H, W))) + 4
    M = cv2.getRotationMatrix2D((W / 2, H / 2), angle_deg, 1.0); M[:, 2] += (n - W) / 2, (n - H) / 2
    t = cv2.warpAffine(table.astype(np.uint8), M, (n, n), flags=cv2.INTER_NEAREST) > 0
    acc = np.maximum.accumulate
    both = ((acc(t, 0) & acc(t[::-1], 0)[::-1]) | (acc(t, 1) & acc(t[:, ::-1], 1)[:, ::-1])).astype(np.uint8)
    back = cv2.warpAffine(both, M, (W, H), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) > 0
    return cv2.morphologyEx((back & cut).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)) > 0   # not the teeth of an edge


def build_surface(d: str | Path, name: str, min_views: int = 6, prune_above_mm: float | None = 40.0) -> dict:
    d = Path(d); z = np.load(d / "dsm.npz")
    h = z["height_mm"].astype(np.float64); conf = z["confidence"]; seen = z["views_seen"]
    x0, x1, y0, y1 = [float(v) for v in z["bounds_mm"]]; r = float(z["cell_mm"]); rt = float(z["tex_mm"])
    Hg, Wg = h.shape
    xs = x0 + r * (np.arange(Wg) + 0.5); ys = y0 + r * (np.arange(Hg) + 0.5)
    gx, gy = np.meshgrid(xs, ys)
    valid = seen >= min_views

    # the table: where cells AT the table top are dense. On the table most cells with a height
    # are at z = 0; off it the floor is far below the sweep and the few heights found are
    # scattered over the whole range. The smallest rectangle around the largest such region is the table.
    snap = float(z["snap_mm"])
    unsup = z["unsupported"] if "unsupported" in z.files else np.zeros_like(valid)   # noise put back on the table top: no evidence of one
    at_top = (valid & z["known"] & (h <= snap) & ~unsup).astype(np.float32)
    kd = int(round(60.0 / r)) | 1
    dens = cv2.blur(at_top, (kd, kd)) > 0.45
    nlab, lab, stats, _ = cv2.connectedComponentsWithStats(dens.astype(np.uint8))
    if nlab < 2:
        raise RuntimeError("no table found: no region of cells at the table top")
    table = (lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
    # a table is a rectangle: the smallest one around the region takes back the corners that
    # large plain objects (a pipe, a sheet: no texture, no votes at the table top) left out
    (bcx, bcy), (bw, bh), ang = cv2.minAreaRect(cv2.findNonZero(table))
    trim = 2.0 * 35.0 / r                                           # the density window widened the region
    box = cv2.boxPoints(((bcx, bcy), (max(bw - trim, 1.0), max(bh - trim, 1.0)), ang))
    table = np.zeros_like(table); cv2.fillConvexPoly(table, np.round(box).astype(np.int32), 1)
    table = table > 0
    valid = valid & table
    # ... and not where the views disagree on what is there, at the table's border: the floor
    # seen past an edge the rectangle overshot. A patch of disagreement INSIDE the table stays
    # (a glossy sheet, an object's side): a hole in the table would be worse than a blur.
    cut_cells = given_back_cells = 0
    if "tex_spread" in z.files:
        sp = cv2.resize(z["tex_spread"].astype(np.float32) / 255.0, (Wg, Hg), interpolation=cv2.INTER_AREA)
        bad = cv2.morphologyEx((sp > 0.10).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        bad = cv2.morphologyEx(bad, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8)) & valid.astype(np.uint8)
        nb, labb = cv2.connectedComponents(bad)
        edge = cv2.dilate((~valid).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
        touching = np.unique(labb[edge & (labb > 0)])
        # ... unless the patch is a large part of the table: that is no strip of floor but a glossy
        # table top, whose colour changes with the view everywhere (the galvanised welding table,
        # 2026-12-21: the cut took 60 % of it and left holes)
        area = np.bincount(labb.ravel(), minlength=nb)
        touching = touching[area[touching] < MAX_BORDER_CUT_SHARE * valid.sum()]
        cut = np.isin(labb, touching)
        given_back = between_table(valid & ~cut, cut, ang)
        cut &= ~given_back; given_back_cells = int(given_back.sum())
        cut_cells = int(cut.sum()); valid = valid & ~cut
    h = np.where(valid, np.maximum(h, 0.0), 0.0)
    # raised cells must be SUPPORTED: measured on the cell table, an object's cells have a vote
    # confidence of 0.75-0.99 and the spikes at a table's edge (the floor beyond it, a profile's
    # shiny face) 0.02-0.4. A raised cell stays if the confidence around it is fair, and a
    # raised region stays if its mean confidence is; the rest is table top.
    conf = z["confidence"].astype(np.float32)
    local = cv2.blur(conf, (15, 15))
    raised = valid & (h > snap) & (local > 0.35)
    nlab, lab = cv2.connectedComponents(raised.astype(np.uint8))
    if nlab > 1:
        tot = np.bincount(lab.ravel(), weights=conf.ravel(), minlength=nlab); cnt = np.bincount(lab.ravel(), minlength=nlab)
        good = (tot / np.maximum(cnt, 1)) >= 0.5; good[0] = False
        raised = good[lab]
    dropped = int((valid & (h > snap) & ~raised).sum())
    h = np.where(raised | (h <= snap), h, 0.0)
    removed = np.zeros_like(valid); pruned = None
    if prune_above_mm:
        h, valid, removed, pruned = prune_tall(h, valid, r, above_mm=float(prune_above_mm))
    # the ChArUco boards are flat, but they are not table: nothing is to stand on them. Flat
    # also in the mesh: a printed sheet is a few mm thick, and what the heights show on one
    # (lumps at its rim, left of the plateau it was before the flattening) is not there
    al = json.loads((d / "align.json").read_text()) if (d / "align.json").exists() else {}
    on_board = np.zeros(valid.shape, np.uint8); board_cells = 0
    for outline in (al.get("board_outlines_mm") or {}).values():
        px = np.array([[(x - x0) / r, (y - y0) / r] for x, y in outline])
        cv2.fillConvexPoly(on_board, np.round(px).astype(np.int32), 1)
    if on_board.any():
        kb = int(round(2 * 12.0 / r)) | 1
        on_board = cv2.dilate(on_board, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kb, kb)))
        board_cells = int((valid & (on_board > 0) & (h > 0)).sum())
        h = np.where(on_board > 0, 0.0, h)
    # crumbs: what the support test, the pruning and the boards left of a raised region (single
    # cells at a removed object's rim, a ridge along a board) and bumps the size of a nut -
    # `flatten.drop_specks`
    h, specks = drop_specks(np.where(h > snap, h, 0.0), valid, r)
    free = valid & (h <= snap)
    free = cv2.erode(free.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0           # a margin around objects
    free &= on_board == 0
    coef = z["plane"]; rms = float(coef[3]); tilt = float(np.degrees(np.arctan(np.hypot(coef[0], coef[1])))); n_fit = None

    # texture: fill what no frame saw
    rgb = z["rgb"]; tv = z["tex_valid"]
    if (~tv).any():
        rgb = cv2.inpaint(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), (~tv).astype(np.uint8) * 255, 3, cv2.INPAINT_TELEA)
        rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
    # ... and what stood where a tall object was removed: table copied from the clear table. A
    # board keeps its own picture (it is flat: a spike on it was noise, not an object).
    fill = removed & (on_board == 0)
    if fill.any():
        th, tw = rgb.shape[:2]
        up = lambda m, k: cv2.resize(m.astype(np.uint8), (tw, th), interpolation=cv2.INTER_NEAREST)
        hole = cv2.dilate(up(fill, 0), np.ones((9, 9), np.uint8)) > 0
        src = cv2.erode(up(free & ~removed, 0), np.ones((9, 9), np.uint8)) > 0
        rgb = fill_texture(rgb, hole, src & ~hole)
        pruned["texture_filled_px"] = int(hole.sum())
    cv2.imwrite(str(d / "surface.png"), cv2.cvtColor(rgb[::-1], cv2.COLOR_RGB2BGR))

    # mesh on the cell grid; a quad is kept when its four cells are valid
    V = np.column_stack([gx.ravel(), gy.ravel(), h.ravel()]).astype(np.float32)
    st = np.column_stack([(gx.ravel() - x0) / (x1 - x0), (gy.ravel() - y0) / (y1 - y0)]).astype(np.float32)
    idx = np.arange(Hg * Wg).reshape(Hg, Wg)
    q = valid[:-1, :-1] & valid[1:, :-1] & valid[:-1, 1:] & valid[1:, 1:]
    a, b, c, e = idx[:-1, :-1][q], idx[:-1, 1:][q], idx[1:, 1:][q], idx[1:, :-1][q]   # (x, y), (x+1, y), (x+1, y+1), (x, y+1)
    Fc = np.concatenate([np.column_stack([a, b, c]), np.column_stack([a, c, e])]).astype(np.int32)   # CCW seen from +z
    used = np.zeros(len(V), bool); used[Fc.ravel()] = True
    remap = -np.ones(len(V), np.int64); remap[used] = np.arange(int(used.sum()))
    V, st, Fc = V[used], st[used], remap[Fc].astype(np.int32)
    np.savez_compressed(d / "surface.npz", vertices=V, faces=Fc, st=st, height_mm=h.astype(np.float32),
                        free=free, valid=valid, bounds_mm=np.array([x0, x1, y0, y1]), cell_mm=r, tex_mm=rt)
    with open(d / "surface.obj", "w") as f:
        f.write("mtllib surface.mtl\nusemtl surface\n")
        f.write("".join(f"v {v[0] / 1000:.5f} {v[1] / 1000:.5f} {v[2] / 1000:.5f}\n" for v in V))
        f.write("".join(f"vt {t[0]:.5f} {t[1]:.5f}\n" for t in st))
        f.write("".join(f"f {i[0] + 1}/{i[0] + 1} {i[1] + 1}/{i[1] + 1} {i[2] + 1}/{i[2] + 1}\n" for i in Fc))
    (d / "surface.mtl").write_text("newmtl surface\nKd 1 1 1\nmap_Kd surface.png\n")

    hv = np.clip(h / max(60.0, float(np.percentile(h[valid], 99.5))), 0, 1)
    prev = cv2.applyColorMap((hv * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS); prev[~valid] = 0
    cv2.imwrite(str(d / "preview_height.png"), prev[::-1])

    def sha(p):
        return hashlib.sha256((d / p).read_bytes()).hexdigest()

    swell = z["swell_mm"][valid] if "swell_mm" in z.files else None      # over the table that is left
    info = {"name": name, "rule": RULE, "pruned": pruned,
            "flattened": None if swell is None or not swell.any() else {"table_rise_min_max_mm": [float(swell.min()), float(swell.max())]},
            "speck_cells_put_on_the_table": specks, "raised_cells_levelled_on_boards": board_cells, "bounds_mm": [x0, x1, y0, y1], "cell_mm": r, "tex_mm": rt,
            "size_mm": [x1 - x0, y1 - y0], "vertices": int(len(V)), "faces": int(len(Fc)),
            "valid_area_m2": float(valid.sum() * r * r * 1e-6), "free_area_m2": float(free.sum() * r * r * 1e-6),
            "height_p50_p99_max_mm": [float(np.percentile(h[valid], q)) for q in (50, 99, 100)],
            "unsupported_raised_cells_dropped": dropped, "border_cells_cut_for_view_disagreement": cut_cells, "border_cells_given_back": given_back_cells, "boards_marked_not_free": sorted((al.get("board_outlines_mm") or {})),
            "table_plane": {"offset_from_board_mm": float(coef[2]), "tilt_deg": tilt, "fit_rms_mm": rms, "cells": n_fit},
            "texture_px": [int(rgb.shape[1]), int(rgb.shape[0])],
            "sha256": {"surface.npz": sha("surface.npz"), "surface.png": sha("surface.png")}}
    if (d / "align.json").exists():
        al = json.loads((d / "align.json").read_text())
        info["source"] = {k: al.get(k) for k in ("video", "frames", "registered", "reprojection_px", "primary",
                                                 "primary_rms_mm", "checks", "frames_read")}
    (d / "surface.json").write_text(json.dumps(info, indent=1))
    return {k: info[k] for k in ("size_mm", "vertices", "faces", "valid_area_m2", "free_area_m2", "height_p50_p99_max_mm", "table_plane")}


def write_manifest(out_dir: str | Path) -> dict:
    """`manifest.json` of a surfaces folder: every sub-folder holding a built surface (unless it
    holds a file `DISCARDED`), and the set's hash (over the names and file hashes) that enters a surface render's render_id."""
    out_dir = Path(out_dir); entries = []
    for f in sorted(out_dir.glob("*/surface.json")):
        if (f.parent / "DISCARDED").exists():        # judged not good enough to render on: kept on disk, out of the set
            continue
        info = json.loads(f.read_text())
        entries.append({"name": f.parent.name, "sha256": info["sha256"], "size_mm": info["size_mm"],
                        "free_area_m2": info["free_area_m2"], "tex_mm": info["tex_mm"], "cell_mm": info["cell_mm"],
                        "source": (info.get("source") or {}).get("video")})
    set_hash = hashlib.sha256(json.dumps([[e["name"], e["sha256"]] for e in entries], sort_keys=True).encode()).hexdigest()[:12]
    m = {"version": "surfaces-0.1", "rule": RULE, "set_hash": set_hash, "surfaces": entries}
    (out_dir / "manifest.json").write_text(json.dumps(m, indent=1))
    return m
