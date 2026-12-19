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
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import cv2
import numpy as np



def build_surface(d: str | Path, name: str, min_views: int = 6) -> dict:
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
    cut_cells = 0
    if "tex_spread" in z.files:
        sp = cv2.resize(z["tex_spread"].astype(np.float32) / 255.0, (Wg, Hg), interpolation=cv2.INTER_AREA)
        bad = cv2.morphologyEx((sp > 0.10).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        bad = cv2.morphologyEx(bad, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8)) & valid.astype(np.uint8)
        nb, labb = cv2.connectedComponents(bad)
        edge = cv2.dilate((~valid).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
        cut = np.isin(labb, np.unique(labb[edge & (labb > 0)]))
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
    free = valid & (h <= snap)
    free = cv2.erode(free.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0           # a margin around objects
    # the ChArUco boards are flat, but they are not table: nothing is to stand on them
    al = json.loads((d / "align.json").read_text()) if (d / "align.json").exists() else {}
    on_board = np.zeros(free.shape, np.uint8)
    for outline in (al.get("board_outlines_mm") or {}).values():
        px = np.array([[(x - x0) / r, (y - y0) / r] for x, y in outline])
        cv2.fillConvexPoly(on_board, np.round(px).astype(np.int32), 1)
    if on_board.any():
        kb = int(round(2 * 12.0 / r)) | 1
        on_board = cv2.dilate(on_board, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kb, kb)))
        free &= on_board == 0
    coef = z["plane"]; rms = float(coef[3]); tilt = float(np.degrees(np.arctan(np.hypot(coef[0], coef[1])))); n_fit = None

    # texture: fill what no frame saw
    rgb = z["rgb"]; tv = z["tex_valid"]
    if (~tv).any():
        rgb = cv2.inpaint(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), (~tv).astype(np.uint8) * 255, 3, cv2.INPAINT_TELEA)
        rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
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

    info = {"name": name, "rule": "surface-recon-0.1", "bounds_mm": [x0, x1, y0, y1], "cell_mm": r, "tex_mm": rt,
            "size_mm": [x1 - x0, y1 - y0], "vertices": int(len(V)), "faces": int(len(Fc)),
            "valid_area_m2": float(valid.sum() * r * r * 1e-6), "free_area_m2": float(free.sum() * r * r * 1e-6),
            "height_p50_p99_max_mm": [float(np.percentile(h[valid], q)) for q in (50, 99, 100)],
            "unsupported_raised_cells_dropped": dropped, "border_cells_cut_for_view_disagreement": cut_cells, "boards_marked_not_free": sorted((al.get("board_outlines_mm") or {})),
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
    m = {"version": "surfaces-0.1", "rule": "surface-recon-0.1", "set_hash": set_hash, "surfaces": entries}
    (out_dir / "manifest.json").write_text(json.dumps(m, indent=1))
    return m
