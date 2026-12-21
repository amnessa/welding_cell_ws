#!/usr/bin/env python3
"""Dense step of the surface reconstruction: a height map and an ortho texture of a table.

Runs on the GPU with torch only (Isaac Sim's python has it: `/isaac-sim/python.sh
scripts/surface_dense.py <dir>`); reads `<dir>/dense_in.npz`, written by
`reconstruct_surface.py` (undistorted frames IN VIDEO ORDER, pinhole K, poses in the table
frame: mm, z up, z = 0 at the ChArUco board), and writes `<dir>/dsm.npz`.

Method - multi-baseline stereo per frame, fused by voting (2026-12-18):
  1. each reference frame is matched against its neighbours IN THE VIDEO (1, 2, 3, 5, 8 frames
     before and after - not multiples of one another: on a repeating pattern a baseline aliases
     at its own heights, and 4 and 8 alias together): small baselines, so the neighbours see what the reference sees, and
     the shortest ones cannot alias on a repeating pattern (a first version compared all
     frames from all around per table cell and raised a bump at every crossing of the cell
     table's 50 mm grid). The sweep is over HEIGHT: for a height h a pixel's ray meets the
     plane z = h, that point is projected into each neighbour, and a 7x7 window is compared
     by ZNCC; the score of (pixel, h) is the mean of the best 60 % of the neighbours (the
     others may be hidden). A pixel keeps its best height if the score is high and its
     window has texture;
  2. every kept pixel is a 3-D point; the points of all frames vote into a (cell, height)
     histogram of the table grid. A cell's height is the HIGHEST level with solid support
     (a 2.5-D surface shows its top), and needs votes from several frames;
  3. cells with no vote (no texture: a plain table top, a smooth pipe) take the heights
     around them, and the table top where there are none;
  4. the table top becomes z = 0: a plane through the dominant low level, then the slow rise
     the reconstruction leaves on a flat table (`weldgen/surface/flatten.py`, up to 8 mm
     across the cell table) is taken out; cells within `--snap-mm` of it are put on it, raised
     specks under `--min-object-cells` across are dropped (a repeating pattern still wins a
     few false votes at its crossings; the footprint is round - a square one left square steps),
     and so are raised regions under `--min-object-mm2` or barely over the snap (`flatten.drop_specks`);
  5. the colour of a cell is taken at its height from the frames that see it unoccluded (a
     ray march over the height map): of the nine most frontal and nearest ones, the median by
     brightness - a reflection of a lamp is in a different place in every frame.

It is a 2.5-D surface: one height per cell. Overhangs and the sides of objects are not
modelled; a side is a steep slope carrying the texture of the top edge.
"""
import argparse
import math
import pathlib
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from weldgen.surface.flatten import disc, drop_specks, table_swell  # noqa: E402  (numpy and scipy only)


def gauss_blur(x: torch.Tensor, sigma: float) -> torch.Tensor:
    r = max(1, int(3 * sigma)); k = torch.arange(-r, r + 1, device=x.device, dtype=x.dtype)
    k = torch.exp(-k ** 2 / (2 * sigma ** 2)); k = k / k.sum()
    c = x.shape[1]
    x = F.conv2d(F.pad(x, (r, r, 0, 0), mode="reflect"), k.view(1, 1, 1, -1).repeat(c, 1, 1, 1), groups=c)
    return F.conv2d(F.pad(x, (0, 0, r, r), mode="reflect"), k.view(1, 1, -1, 1).repeat(c, 1, 1, 1), groups=c)


def box(x: torch.Tensor, k: int) -> torch.Tensor:
    return F.avg_pool2d(F.pad(x, (k // 2,) * 4, mode="replicate"), k, 1)


def project(K, R, t, X):
    """X (..., 3) table mm -> (u, v, z) per view: shapes (N, ...)."""
    Xc = torch.einsum("nij,...j->n...i", R, X) + t.view(-1, *([1] * (X.dim() - 1)), 3)
    z = Xc[..., 2]
    u = K[0, 0] * Xc[..., 0] / z + K[0, 2]; v = K[1, 1] * Xc[..., 1] / z + K[1, 2]
    return u, v, z


def sample(img, u, v, W, H):
    """Bilinear sample of img (N, C, H, W) at pixel coords (N, h, w) -> (N, C, h, w)."""
    g = torch.stack([(u + 0.5) / W * 2 - 1, (v + 0.5) / H * 2 - 1], dim=-1)
    return F.grid_sample(img, g, mode="bilinear", padding_mode="zeros", align_corners=False)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dir")
    ap.add_argument("--cell-mm", type=float, default=2.0, help="height-map cell")
    ap.add_argument("--tex-mm", type=float, default=0.0, help="texture cell (0: 1 mm for frames under 1000 px wide, else 0.5 mm)")
    ap.add_argument("--z-range-mm", type=float, nargs=2, default=(-14.0, 300.0))
    ap.add_argument("--z-step-mm", type=float, default=2.0)
    ap.add_argument("--ref-step", type=int, default=2, help="every n-th frame is a reference")
    ap.add_argument("--offsets", type=int, nargs="+", default=[1, 2, 3, 5, 8], help="neighbours, frames before and after")
    ap.add_argument("--agree", type=float, default=0.6, help="share of the neighbours whose mean ZNCC is the score")
    ap.add_argument("--window", type=int, default=0, help="ZNCC window, pixels, odd (0: 7 under 1000 px wide, else 11 - about the same patch on the table)")
    ap.add_argument("--min-score", type=float, default=0.6)
    ap.add_argument("--min-texture", type=float, default=0.012, help="least window deviation (0-1 grey) to match at all")
    ap.add_argument("--min-frames", type=int, default=5, help="frames that must vote for a cell's height")
    ap.add_argument("--min-views", type=int, default=6, help="frames that must see a cell for it to exist")
    ap.add_argument("--top-support", type=float, default=0.5, help="a level counts if it has this share of the cell's best level")
    ap.add_argument("--min-object-cells", type=int, default=9, help="raised specks narrower than this are dropped (odd)")
    ap.add_argument("--texture-only", action="store_true", help="keep the heights of the dsm.npz already there; redo the colour")
    ap.add_argument("--tex-views", type=int, default=9, help="best views kept per texture cell; the colour is the median one's")
    ap.add_argument("--snap-mm", type=float, default=5.0, help="a cell this close to the table top IS the table top")
    ap.add_argument("--no-flatten", action="store_true", help="keep the slow rise of the table top (as before 2026-12-19)")
    ap.add_argument("--min-object-mm2", type=float, default=700.0, help="raised regions smaller than this go back on the table top (0: keep)")
    args = ap.parse_args()
    d = pathlib.Path(args.dir); dev = torch.device("cuda")
    z = np.load(d / "dense_in.npz")
    imgs = torch.from_numpy(z["images"]).to(dev).permute(0, 3, 1, 2)                     # (N, 3, H, W) RGB, uint8: 1080p frames in float would not fit
    K = torch.from_numpy(z["K"]).float().to(dev); Kinv = torch.linalg.inv(K)
    R = torch.from_numpy(z["R"]).float().to(dev); t = torch.from_numpy(z["t"]).float().to(dev)
    x0, x1, y0, y1 = [float(v) for v in z["bounds_mm"]]
    N, _, H, W = imgs.shape
    clip = z["clip"].tolist() if "clip" in z.files else [0] * N                       # the take each frame is from (several videos of one table)
    C = -torch.einsum("nji,nj->ni", R, t)                                             # camera centres (N, 3)
    grey = torch.cat([(0.299 * c[:, 0].float() + 0.587 * c[:, 1].float() + 0.114 * c[:, 2].float()).unsqueeze(1) / 255.0
                      for c in imgs.split(16)])
    if not args.window:
        args.window = 7 if W < 1000 else 11
    if not args.tex_mm:
        args.tex_mm = 1.0 if W < 1000 else 0.5
    t0 = time.time()

    r = args.cell_mm
    xs = torch.arange(x0 + r / 2, x1, r, device=dev); ys = torch.arange(y0 + r / 2, y1, r, device=dev)
    gy, gx = torch.meshgrid(ys, xs, indexing="ij"); Hg, Wg = gy.shape
    hs = torch.arange(args.z_range_mm[0], args.z_range_mm[1] + 1e-6, args.z_step_mm, device=dev); D = len(hs)
    votes = torch.zeros((D, Hg, Wg), device=dev)                                      # frames voting per (level, cell)
    vv, uu = torch.meshgrid(torch.arange(H, device=dev, dtype=torch.float32), torch.arange(W, device=dev, dtype=torch.float32), indexing="ij")
    pix = torch.stack([uu, vv, torch.ones_like(uu)], dim=-1)                          # (H, W, 3)
    k = args.window; n_pts = 0

    if args.texture_only:      # the heights of an earlier run, a new texture on them
        z0 = np.load(d / "dsm.npz")
        hsm = torch.from_numpy(z0["height_mm"]).float().to(dev); known = torch.from_numpy(z0["known"]).to(dev)
        conf = torch.from_numpy(z0["confidence"]).float().to(dev); seen = torch.from_numpy(z0["views_seen"]).float().to(dev)
        coef = torch.from_numpy(z0["plane"][:3]).float().to(dev); plane_rms = float(z0["plane"][3])
        assert hsm.shape == (Hg, Wg), "--texture-only needs the dsm of the same grid"
    else:
        # 1. per reference frame: height per pixel by multi-baseline ZNCC
        refs = list(range(0, N, args.ref_step))
        for ri in refs:
            nb = [ri + s * o for o in args.offsets for s in (-1, 1)
                  if 0 <= ri + s * o < N and clip[ri + s * o] == clip[ri]]       # never a frame of another take
            if len(nb) < 3:
                continue
            nb = torch.tensor(nb, device=dev); M = len(nb)
            a = grey[ri:ri + 1]; ma = box(a, k); va = torch.clamp(box(a * a, k) - ma * ma, min=0)
            textured = (va[0, 0] > args.min_texture ** 2)
            dirs = torch.einsum("ji,hwj->hwi", R[ri], torch.einsum("ij,hwj->hwi", Kinv, pix))   # ray directions, table frame
            down = dirs[..., 2] < -1e-3
            best = torch.full((H, W), -2.0, device=dev); best_i = torch.zeros((H, W), dtype=torch.long, device=dev)
            prev = torch.full((H, W), -2.0, device=dev); s_m = torch.zeros((H, W), device=dev); s_p = torch.zeros((H, W), device=dev)
            need_next = torch.zeros((H, W), dtype=torch.bool, device=dev)
            for hi in range(D):
                lam = (hs[hi] - C[ri, 2]) / dirs[..., 2]
                X = C[ri] + lam[..., None] * dirs
                u, v, zc = project(K, R[nb], t[nb], X)
                ok = (zc > 50.0) & (u > k) & (u < W - 1 - k) & (v > k) & (v < H - 1 - k) & (lam > 50.0)[None] & down[None]
                b = sample(grey[nb], u, v, W, H)                                           # (M, 1, H, W)
                mb = box(b, k); vb = torch.clamp(box(b * b, k) - mb * mb, min=0)
                zn = (box(a * b, k) - ma * mb) / torch.sqrt(va * vb + 1e-8)
                zn = torch.where(ok[:, None], zn, torch.full_like(zn, -1.0))[:, 0]        # (M, H, W)
                nv = ok.sum(0)
                top, _ = torch.topk(zn, max(2, int(math.ceil(args.agree * M))), dim=0)
                sc = torch.where(nv >= 2, top.mean(0), torch.full_like(best, -2.0))
                s_p = torch.where(need_next, sc, s_p); need_next = sc > best               # neighbours of the peak, for the parabola
                s_m = torch.where(need_next, prev, s_m)
                best_i = torch.where(need_next, torch.full_like(best_i, hi), best_i); best = torch.maximum(best, sc)
                prev = sc
            off = torch.clamp(0.5 * (s_m - s_p) / (s_m - 2 * best + s_p - 1e-6), -0.5, 0.5)
            off = torch.where((best_i > 0) & (best_i < D - 1), off, torch.zeros_like(off))
            hpx = hs[best_i] + off * args.z_step_mm
            keep = textured & down & (best >= args.min_score) & (best_i > 0) & (best_i < D - 1)
            lam = (hpx - C[ri, 2]) / dirs[..., 2]
            P = (C[ri] + lam[..., None] * dirs)[keep]; hk = hpx[keep]
            ix = torch.floor((P[:, 0] - x0) / r).long(); iy = torch.floor((P[:, 1] - y0) / r).long()
            ih = torch.round((hk - hs[0]) / args.z_step_mm).long()
            inb = (ix >= 0) & (ix < Wg) & (iy >= 0) & (iy < Hg)
            flat = (ih[inb] * Hg + iy[inb]) * Wg + ix[inb]
            one = torch.zeros(D * Hg * Wg, device=dev); one[flat] = 1.0                    # one vote per frame per (level, cell)
            votes += one.view(D, Hg, Wg); n_pts += int(inb.sum())
        print(f"stereo: {len(refs)} reference frames, {n_pts / 1e6:.1f} M points kept, {time.time() - t0:.0f}s", flush=True)

        # 2. the height of a cell: the highest level with solid support
        vs = F.avg_pool3d(votes[None, None], (3, 3, 3), 1, 1)[0, 0] * 27.0                # a level's votes with its 26 neighbours
        vmax, imax = vs.max(0)
        solid = vs >= torch.clamp(args.top_support * vmax, min=float(args.min_frames))[None]
        lev = torch.arange(D, device=dev).view(D, 1, 1)
        itop = torch.where(solid, lev, torch.full_like(lev, -1)).max(0).values
        known = itop >= 0
        w3 = torch.stack([torch.gather(vs, 0, (itop.clamp(1, D - 2) + o)[None])[0] for o in (-1, 0, 1)])
        height = hs[itop.clamp(0, D - 1)] + args.z_step_mm * (w3[2] - w3[0]) / (w3.sum(0) + 1e-6)   # centroid of the top level
        conf = torch.where(known, torch.clamp(torch.gather(vs, 0, itop.clamp(0, D - 1)[None])[0] / 30.0, 0, 1), torch.zeros_like(vmax))
        del votes, vs

        # how many frames see each cell (at the table top): cells too few see do not exist
        seen = torch.zeros((Hg, Wg), device=dev)
        X0 = torch.stack([gx, gy, torch.zeros_like(gx)], dim=-1)
        for i0 in range(0, N, 32):
            u, v, zc = project(K, R[i0:i0 + 32], t[i0:i0 + 32], X0)
            seen += ((zc > 50.0) & (u > 4) & (u < W - 5) & (v > 4) & (v < H - 5)).float().sum(0)
        valid = seen >= args.min_views

        # 3. cells without a vote: the heights around them (normalised convolution at growing
        # scales, the nearest scale that has any), the table top where there are none in reach
        wgt = (known & valid).float()
        fill = torch.zeros_like(height); filled = torch.zeros_like(valid)
        for sg in (1.5, 3.0, 6.0, 12.0):
            num = gauss_blur((height * wgt)[None, None], sg)[0, 0]; den = gauss_blur(wgt[None, None], sg)[0, 0]
            take = ~filled & (den > 0.08)
            fill = torch.where(take, num / (den + 1e-6), fill); filled |= take
        hsm = torch.where(wgt > 0, height, fill)
        patches = F.unfold(F.pad(hsm[None, None], (2, 2, 2, 2), mode="replicate"), 5).view(1, 25, Hg, Wg)
        hsm = patches.median(dim=1).values[0]                                              # 5x5 median against spikes

        # 4. the table top becomes z = 0
        cand = valid & known & (hsm.abs() < 30.0)
        hist = torch.histc(hsm[cand], bins=60, min=-30.0, max=30.0)
        mode = -30.0 + (hist.argmax().float() + 0.5)
        selp = cand & ((hsm - mode).abs() < 5.0)
        A = torch.stack([gx[selp], gy[selp], torch.ones_like(gx[selp])], dim=1); zz = hsm[selp]
        coef = torch.zeros(3, device=dev)
        for _ in range(4):
            coef = torch.linalg.lstsq(A, zz[:, None]).solution[:, 0]
            res = zz - A @ coef; keepp = res.abs() < 3.0
            if keepp.sum() < 100:
                break
            A, zz = A[keepp], zz[keepp]
        plane_rms = float(torch.sqrt(torch.mean((zz - A @ coef) ** 2)))
        hsm = hsm - (coef[0] * gx + coef[1] * gy + coef[2])
        hplane = hsm.clone()                                                             # above the plane, nothing snapped yet
        swell = torch.zeros_like(hsm)
        if not args.no_flatten:        # a table top is flat: what still rises slowly on it is the reconstruction's
            swell = torch.from_numpy(table_swell(hsm.cpu().numpy(), (valid & known).cpu().numpy(), r)).float().to(dev)
            hsm = hsm - swell
            sv = swell[valid & known & (hplane.abs() < 15.0)]
            print(f"table top flattened: its slow rise was {float(sv.min()):+.1f} to {float(sv.max()):+.1f} mm "
                  f"(p5 {float(sv.quantile(0.05)):+.1f}, p95 {float(sv.quantile(0.95)):+.1f})", flush=True)
        raised = (hsm > args.snap_mm).float()[None, None]
        kd = torch.from_numpy(disc(args.min_object_cells)).float().to(dev)[None, None]   # erode, then dilate, round
        pd = kd.shape[-1] // 2
        eroded = (F.conv2d(raised, kd, padding=pd) >= kd.sum() - 0.5).float()
        opened = F.conv2d(eroded, kd, padding=pd)[0, 0] > 0.5
        hsm = torch.where(opened & valid, hsm, torch.zeros_like(hsm))
        print(f"table plane: {float(coef[2]):+.2f} mm from the board plane, tilt "
              f"{math.degrees(math.atan(float(torch.hypot(coef[0], coef[1])))):.2f} deg, rms {plane_rms:.2f} mm over {len(zz)} cells; "
              f"{float(known[valid].float().mean()) * 100:.0f} % of the cells have votes, "
              f"{float((opened & valid).float().sum() / valid.float().sum()) * 100:.1f} % are raised", flush=True)

    # 4b. raised cells must be SUPPORTED before anything is coloured on them: measured on the
    # cell table, an object's cells have a vote confidence of 0.75-0.99 and the spikes at a
    # table's edge (the floor beyond it, a shiny profile) 0.02-0.4. A raised cell stays if the
    # confidence around it is fair and its region's mean confidence is; the rest is table top.
    # (Until 2026-12-18 this was done after the texture, in mesh.py: the texture had been
    # sampled at the wrong heights, and showed the desk through a mouse pad.)
    from scipy import ndimage
    valid = seen >= args.min_views
    local = F.avg_pool2d(F.pad(conf[None, None], (7, 7, 7, 7), mode="replicate"), 15, 1)[0, 0]
    sup = (valid & (hsm > args.snap_mm) & (local > 0.35)).cpu().numpy()
    lab, nlab = ndimage.label(sup)
    if nlab:
        means = ndimage.mean(conf.cpu().numpy(), lab, index=np.arange(1, nlab + 1))
        sup = np.concatenate([[False], np.asarray(means) >= 0.5])[lab]
    sup = torch.from_numpy(sup).to(dev)
    unsup = valid & (hsm > args.snap_mm) & ~sup        # kept: these cells are NOT evidence of a table top
    if args.texture_only and "unsupported" in z0.files:
        unsup |= torch.from_numpy(z0["unsupported"]).to(dev)
    n_drop = int(unsup.sum())
    hsm = torch.where(sup | (hsm <= args.snap_mm), hsm, torch.zeros_like(hsm))
    print(f"support: {n_drop} raised cells without it put back on the table top", flush=True)
    if args.min_object_mm2 and not args.texture_only:
        hs, n_speck = drop_specks(torch.where(hsm > args.snap_mm, hsm, torch.zeros_like(hsm)).cpu().numpy(), valid.cpu().numpy(), r, args.min_object_mm2)
        hsm = torch.where(torch.from_numpy(hs > 0).to(dev) | (hsm <= args.snap_mm), hsm, torch.zeros_like(hsm))
        print(f"specks: {n_speck} cells of raised regions under {args.min_object_mm2:.0f} mm2 put back on the table top", flush=True)

    # 5. colour at the surface, from unoccluded frontal views. The frame poses are in the
    # board frame, so the 3-D points are the height map plus the plane.
    rt = args.tex_mm
    xt = torch.arange(x0 + rt / 2, x1, rt, device=dev); yt = torch.arange(y0 + rt / 2, y1, rt, device=dev)
    Ht, Wt = len(yt), len(xt)
    habs = hsm + (coef[0] * gx + coef[1] * gy + coef[2])                               # heights back in the board frame
    h_tex = F.interpolate(habs[None, None], size=(Ht, Wt), mode="bilinear", align_corners=False)[0, 0]
    KT = args.tex_views
    best = torch.full((KT, Ht, Wt), -1.0, device=dev); best_rgb = torch.zeros((KT, 3, Ht, Wt), device=dev, dtype=torch.float16)
    rows = 128; hmap = habs[None, None]
    for r0 in range(0, Ht, rows):
        sl = slice(r0, min(Ht, r0 + rows))
        gyt, gxt = torch.meshgrid(yt[sl], xt, indexing="ij")
        X = torch.stack([gxt, gyt, h_tex[sl]], dim=-1)                                 # (h, w, 3)
        for i0 in range(0, N, 24):
            idx = slice(i0, min(N, i0 + 24))
            u, v, zc = project(K, R[idx], t[idx], X)
            ok = (zc > 50.0) & (u > 2) & (u < W - 3) & (v > 2) & (v < H - 3)
            ray = C[idx].view(-1, 1, 1, 3) - X                                         # to the camera
            dist = ray.norm(dim=-1); cosv = ray[..., 2] / dist
            occ = torch.zeros_like(ok)
            for sstep in torch.linspace(0.02, 0.6, 24, device=dev):                    # march 2 %..60 % of the way
                P = X + ray * sstep
                gxn = (P[..., 0] - x0) / (x1 - x0) * 2 - 1; gyn = (P[..., 1] - y0) / (y1 - y0) * 2 - 1
                hh = F.grid_sample(hmap.expand(P.shape[0], -1, -1, -1), torch.stack([gxn, gyn], -1), mode="bilinear",
                                   padding_mode="border", align_corners=False)[:, 0]
                occ |= hh > P[..., 2] + 4.0
            wv = torch.where(ok & ~occ & (cosv > 0.25), cosv ** 2 / (dist / 500.0) ** 2, torch.zeros_like(cosv))
            col = sample(imgs[idx].float() / 255.0, u, v, W, H)                         # (n, 3, h, w)
            for j in range(wv.shape[0]):                                               # keep the KT best views per cell
                wj = wv[j]; cj = col[j].half()
                bw = best[:, sl]; bc = best_rgb[:, :, sl]
                mn, am = bw.min(0)
                sel_k = (torch.arange(KT, device=dev).view(KT, 1, 1) == am[None]) & (wj > mn)[None]
                best[:, sl] = torch.where(sel_k, wj[None], bw)
                best_rgb[:, :, sl] = torch.where(sel_k[:, None], cj[None], bc)
    # The colour of a cell is that of its MEDIAN view by brightness (the mean of the three views
    # around the median). A lamp's reflection on a varnished bench or a metal sheet sits in a
    # different place in every view; the mean of the best five views (until 2026-12-18) kept it
    # as bright blotches, the median view does not have it.
    rgb = torch.zeros((3, Ht, Wt), device=dev); wsum = torch.zeros((Ht, Wt), device=dev)
    spread = torch.zeros((Ht, Wt), device=dev)
    for r0 in range(0, Ht, 512):
        sl = slice(r0, min(Ht, r0 + 512))
        bw = best[:, sl]; bc = best_rgb[:, :, sl].float(); okv = bw > 0; nv = okv.sum(0)
        lum = 0.299 * bc[:, 0] + 0.587 * bc[:, 1] + 0.114 * bc[:, 2]
        order = torch.argsort(torch.where(okv, lum, torch.full_like(lum, 9.0)), dim=0)          # valid views first, dark to bright
        mid = torch.clamp((nv - 1) // 2, min=0)
        acc = torch.zeros_like(bc[0]); cnt = torch.zeros_like(lum[0])
        for o in (-1, 0, 1):
            rk = torch.minimum(torch.clamp(mid + o, min=0), torch.clamp(nv - 1, min=0))
            idx = torch.gather(order, 0, rk[None])                                               # (1, h, w)
            acc += torch.gather(bc, 0, idx[:, None].expand(-1, 3, -1, -1))[0]; cnt += 1
        rgb[:, sl] = acc / cnt; wsum[sl] = nv.float()
        # how much the views DISAGREE on a cell's brightness (inter-quartile range): small where
        # the surface is where the height map says, large where it is not - the floor seen past
        # a table's edge is at another place in every view
        q = [torch.gather(lum, 0, torch.gather(order, 0, torch.clamp((nv.float() * f).long(), max=KT - 1).clamp(min=0)[None]))[0]
             for f in (0.25, 0.75)]
        spread[sl] = torch.where(nv >= 4, q[1] - q[0], torch.zeros_like(q[0]))
    out = {"height_mm": hsm.cpu().numpy().astype(np.float32), "known": known.cpu().numpy(), "unsupported": unsup.cpu().numpy(),
           "confidence": conf.cpu().numpy().astype(np.float32), "views_seen": seen.cpu().numpy().astype(np.int16),
           "rgb": (rgb.clamp(0, 1) * 255).round().byte().permute(1, 2, 0).cpu().numpy(),
           "tex_valid": (wsum > 0).cpu().numpy(), "tex_spread": (spread.clamp(0, 1) * 255).round().byte().cpu().numpy(), "bounds_mm": np.array([x0, x1, y0, y1], np.float32),
           "cell_mm": np.float32(r), "tex_mm": np.float32(rt), "snap_mm": np.float32(args.snap_mm),
           "plane": np.array([float(c) for c in coef] + [plane_rms], np.float32)}
    if not args.texture_only:
        out["height_plane_mm"] = hplane.cpu().numpy().astype(np.float32)        # above the plane, nothing flattened or snapped
        out["swell_mm"] = swell.cpu().numpy().astype(np.float32)                 # the slow rise taken out of it
    np.savez_compressed(d / "dsm.npz", **out)
    hv = out["height_mm"][out["views_seen"] >= args.min_views]
    print(f"dsm: {Hg}x{Wg} cells at {r} mm, texture {Ht}x{Wt} at {rt} mm; height p50/p99/max = "
          f"{np.percentile(hv, 50):.1f}/{np.percentile(hv, 99):.1f}/{hv.max():.1f} mm; {time.time() - t0:.0f}s total", flush=True)


if __name__ == "__main__":
    main()
