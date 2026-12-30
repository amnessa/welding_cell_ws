"""Where a flat plate lies on the table, from its OUTLINE in the views (2026-12-29).

The refinement matches measured points to the model's surface. That places a 4 mm plate lying flat
badly IN the table's plane: only the edges say anything about it, and points beside an edge pull
that edge outwards. With all edges in view the pulls cancel; with one edge hidden under another
plate they do not. In simulation the lower plate of a lap or an edge joint was moved 7 to 19 mm
sideways - from a start within 4 mm - and accepted; and with only its rim in view it was tilted by
a degree or two on the table it lies on.

Here the views are fused into a height map over the table (1.5 mm cells), and the plates' outlines
are laid where they explain it best: the table's level outside them, one thickness up on a plate,
two on a plate lying on another. Table seen where a plate is supposed to be counts against that
place as much as a plate seen beside its outline does, so a hidden edge does no harm. Which plate
is on top is decided the same way. A plate's height and tilt are then read off its own cells: when
they agree with lying level (LEVEL_MM, LEVEL_DEG) it IS level, on the table as the views see it or on
the plate below; when not, they are taken as measured. A plate standing on edge is left alone.
A 4 mm plate looks the same from both faces but for its outline, so a one-view pose may have it
turned over: that is tried too, and the pose is turned when it explains the map clearly better.

`Locator` is made by `multiview_capture.refine_capture` when at least one part is a plate that is
exactly its drawing, and used by `multiview_refine.refine_assembly`: `locate` before refining, and the
plates it placed stay there. Millimetres here, metres outside.

2026-12-30: also for the base under a scanned pipe or arc. Until then every part had to be an exact
plate, and 15 recordings had their base from point matching alone: up to 17 mm sideways and 5 deg
turned on the photos, with a good fit number. What STANDS on the plates (a pipe, a plate on edge) is
left out of the height map view by view: averaged in, it made cells beside it look half raised (P1
under a standing P2: 77 % agreement, refused), and on a block it was taken for the plate itself.
"""
from __future__ import annotations

from typing import Any, Optional, Sequence

import numpy as np

CELL_MM = 1.5
NOISE_MM = 1.2                #: a cell's height error after fusing (the D435 at 0.4 m)
CAP = 2.0                     #: a cell further off than this many NOISE_MM counts no more (clutter, a spacer)
FLAT_DEG = 20.0               #: a plate tilted more than this at its registered pose stands
MAX_SHIFT_MM, MAX_TURN_DEG = 20.0, 10.0    #: how far from the registered pose is searched
MIN_AGREE = 0.80              #: below this agreement (see `locate`) the outline is not used
#: A plate is turned over when that costs less than this share of leaving it. Simulated (24 scenes,
#: 2026-12-29): 1.08 and more for a plate that lies as registered (1.0 for the symmetric base), 0.85
#: and less for one on its other face.
FLIP_RATIO = 0.93
NEAR_MM = 40.0                #: raised cells this near a plate and under no outline count against it
LEVEL_MM, LEVEL_DEG = 1.5, 1.2             #: closer than this to lying level is lying level
STANDING_MM = 2.5             #: cells this far above the highest flat plate belong to something standing


def _sd_polygon(o: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Signed distance to a convex, counter-clockwise outline, by its edges' lines (< 0 inside)."""
    best = np.full(x.shape, -np.inf)
    for a, b in zip(o, np.roll(o, -1, axis=0)):
        d = (b - a) / np.linalg.norm(b - a)
        np.maximum(best, d[1] * (x - a[0]) - d[0] * (y - a[1]), out=best)
    return best


class _Outline:
    """An exact entry's outline in its CAD file's own frame (mm): signed distance in the plane."""

    def __init__(self, entry: dict[str, Any]):
        self.T = np.asarray(entry["T_cad_prim"], float)
        self.t = float(entry.get("thickness_mm") or min(entry["dims_mm"]))
        if entry["primitive"] == "slab":
            hx, hy = float(entry["dims_mm"][0]) / 2, float(entry["dims_mm"][1]) / 2
            self.o, self.arc = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]), None
        elif entry["primitive"] == "prism":
            self.o, self.arc = np.asarray(entry["outline_uv"], float), None
        else:
            p, s = entry["params"], entry["params"]["spine"]
            c, u, v = (np.asarray(s[k], float)[:2] for k in ("center_mm", "u_dir", "v_dir"))
            mid, half = 0.5 * (s["t0"] + s["t1"]), 0.5 * (s["t1"] - s["t0"])
            m = np.cos(mid) * u + np.sin(mid) * v
            R, w = float(s["radius_mm"]), 0.5 * float(p["offset_hi_mm"] - p["offset_lo_mm"])
            self.arc = (c, m, half, R - w, R + w)
            a = np.linspace(-half, half, 25)
            n = np.array([-m[1], m[0]])
            ring = lambda r: c + r * (np.cos(a)[:, None] * m + np.sin(a)[:, None] * n)      # noqa: E731
            self.o = np.vstack([ring(R + w), ring(R - w)[::-1]])

    def sd(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        if self.arc is None:
            return _sd_polygon(self.o, x, y)
        c, m, half, ri, ro = self.arc
        dx, dy = x - c[0], y - c[1]
        r = np.hypot(dx, dy)
        phi = np.abs(np.arctan2(m[0] * dy - m[1] * dx, m[0] * dx + m[1] * dy))
        return np.maximum(np.maximum(ri - r, r - ro), r * np.sin(np.clip(phi - half, -np.pi / 2, np.pi / 2)))


def _mm(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, float).copy()
    T[:3, 3] *= 1000.0
    return T


class Locator:
    """The height map of one capture and the plates' outlines. `raws`: objects with `.xyz` (organized
    cloud, m, camera frame) and `.T_base_cam`; `plane`: (a, b, c) of the table, m."""

    def __init__(self, raws: Sequence[Any], entries: Sequence[dict[str, Any]], names: Sequence[str], plane):
        self.shapes = [_Outline(e) if e is not None else None for e in entries]      # None: a scanned part, not laid
        self.all_plates = all(e is not None for e in entries)
        self.names = list(names)
        self.plane = np.asarray(plane, float)
        self.points = []
        for r in raws:
            x = np.asarray(r.xyz, float).reshape(-1, 3)
            x = x[np.isfinite(x).all(1) & (x[:, 2] > 0.15) & (x[:, 2] < 1.0)]
            T = np.asarray(r.T_base_cam, float)
            p = (x @ T[:3, :3].T + T[:3, 3]) * 1000.0
            self.points.append(np.column_stack([p[:, :2], p[:, 2] - self._plane_z(p[:, 0], p[:, 1])]))
        self.info: dict[str, Any] = {}

    def _plane_z(self, x, y):
        return self.plane[0] * x + self.plane[1] * y + self.plane[2] * 1000.0

    # -------------------------------------------------- a plate's pose as a place on the table
    def is_flat(self, i: int, T: np.ndarray) -> bool:
        return self.shapes[i] is not None and \
            abs(float((np.asarray(T, float)[:3, :3] @ self.shapes[i].T[:3, 2])[2])) > np.cos(np.radians(FLAT_DEG))

    def _flat(self, i: int, T: np.ndarray) -> np.ndarray:
        """2 x 3 affine, world (x, y) -> the outline's plane, for the plate at `T` (mm) laid flat."""
        M = T @ self.shapes[i].T
        R = M[:2, :2]
        U, _, Vt = np.linalg.svd(R)                        # the nearest rotation or reflection (face down)
        R = U @ Vt
        return np.column_stack([R.T, -R.T @ M[:2, 3]])

    @staticmethod
    def _move(A: np.ndarray, c: np.ndarray, q: np.ndarray) -> np.ndarray:
        """`A` after the plate moves by q = (dx, dy, turn in degrees) about the world point `c`."""
        a = np.radians(q[2])
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        return np.column_stack([A[:, :2] @ R.T, A[:, 2] + A[:, :2] @ (c - R.T @ (c + q[:2]))])

    # -------------------------------------------------- the height map
    def _map(self, flat: list[int], poses: list[np.ndarray]):
        """(x, y, height above the table) of the cells seen near the flat plates. Each view's own
        table level and tilt is taken out first, from the table it sees around the plates."""
        corners = np.vstack([(self.shapes[i].o @ (poses[i] @ self.shapes[i].T)[:2, :2].T
                              + (poses[i] @ self.shapes[i].T)[:2, 3]) for i in flat])
        lo, hi = corners.min(0) - 60.0, corners.max(0) + 60.0
        # a set-up raised on a block: levels count from the lowest plate's underside
        bottoms = [float((poses[i] @ self.shapes[i].T)[2, 3] - self._plane_z(*(poses[i] @ self.shapes[i].T)[:2, 3])
                         - 0.5 * self.shapes[i].t) for i in flat]
        self.raised = min(bottoms) > 15.0
        standing = len(flat) < len(self.shapes)               # something stands on them, or beside them
        ceiling = (1 if len(flat) == 1 else 2) * max(self.shapes[i].t for i in flat) + STANDING_MM
        n = np.ceil((hi - lo) / CELL_MM).astype(int)
        S, C, top_seen = np.zeros(n[0] * n[1]), np.zeros(n[0] * n[1]), np.full(n[0] * n[1], -np.inf)
        A = [self._flat(i, poses[i]) for i in flat]
        self._c0, seen_at = 0.5 * (lo + hi), []             # what each view adds to the table plane: [1/100 mm, 1/100 mm, mm]
        for p in self.points:
            p = p[np.all((p[:, :2] > lo) & (p[:, :2] < hi - 1e-6), axis=1)]
            if len(p) < 200:
                continue
            sd = np.min([self.shapes[i].sd(a[0, 0] * p[:, 0] + a[0, 1] * p[:, 1] + a[0, 2],
                                           a[1, 0] * p[:, 0] + a[1, 1] * p[:, 1] + a[1, 2]) for i, a in zip(flat, A)], axis=0)
            h = p[:, 2].copy()
            if self.raised:
                own = sd < -15.0
                if own.sum() < 200:
                    continue
                level = float(np.median(h[own]))
                if standing:                                  # the plate's top is the densest level near where it was registered
                    near = own & (np.abs(h - min(bottoms) - self.shapes[flat[0]].t) < 15.0)
                    if near.sum() < 200:
                        continue
                    c, e = np.histogram(h[near], np.arange(h[near].min(), h[near].max() + 1.5, 0.5))
                    c = np.convolve(c, np.ones(5), "same")
                    level = float(np.median(h[near & (np.abs(h - e[int(c.argmax())] - 0.25) < 2.5)]))
                k = np.array([0.0, 0.0, level - self.shapes[flat[0]].t])
                h = np.maximum(h - k[2], 0.0)
            else:
                far = (sd > 12.0) & (np.abs(h) < 6.0)
                k = np.zeros(3)
                if far.sum() >= 300:
                    B = np.column_stack([(p[:, :2] - self._c0) / 100.0, np.ones(len(p))])
                    w = far.astype(float)
                    for _ in range(4):
                        k = np.linalg.lstsq((B * w[:, None])[far], (h * w)[far], rcond=None)[0]
                        w = far / (1.0 + ((h - B @ k) / 1.5) ** 2)
                    h = h - B @ k
            seen_at.append(k)
            ij = ((p[:, :2] - lo) / CELL_MM).astype(int)          # the highest a view sees each cell (its mean there)
            f = ij[:, 0] * n[1] + ij[:, 1]
            c = np.bincount(f, minlength=len(S))
            m = np.bincount(f, h, len(S))
            top_seen[c > 0] = np.maximum(top_seen[c > 0], m[c > 0] / c[c > 0])
            if standing:                                      # what stands there says nothing about the plates under it
                low = h < ceiling
                p, h = p[low], h[low]
            ij = ((p[:, :2] - lo) / CELL_MM).astype(int)
            f = ij[:, 0] * n[1] + ij[:, 1]
            # one vote per view and cell: a near view does not outweigh the others
            s = np.bincount(f, h, len(S))
            c = np.bincount(f, minlength=len(S))
            seen = c > 0
            S[seen] += s[seen] / c[seen]
            C[seen] += 1
        self.table = np.mean(seen_at, axis=0) if seen_at else np.zeros(3)
        k = np.flatnonzero(C > 0)
        self._grid = (n, k, top_seen > ceiling)
        x = lo[0] + (k // n[1] + 0.5) * CELL_MM
        y = lo[1] + (k % n[1] + 0.5) * CELL_MM
        return x, y, S[k] / C[k]

    def _not_a_plate(self, loose: np.ndarray) -> np.ndarray:
        """Which of the `loose` cells (raised, under no outline) belong to something that is not a plate: a
        patch that rises above the plates, near where it does. The bench's clamps are 3 to 10 mm high for
        most of their length and 15 to 35 at their ends, and touch the plates: counted as uncovered plate
        they had a P1 refused that lay right (76 %, 2026-12-30)."""
        from scipy.ndimage import binary_dilation, distance_transform_edt, label
        n, k, tall = self._grid
        if not tall.any() or not loose.any():
            return np.zeros(len(loose), bool)
        g = np.zeros(n[0] * n[1], bool)
        g[k[loose]] = True
        patch, m = label(g.reshape(n), np.ones((3, 3)))
        high = tall.reshape(n)
        with_top = np.zeros(m + 1, bool)
        with_top[np.unique(patch[binary_dilation(high, np.ones((3, 3)), iterations=2)])] = True
        with_top[0] = False
        near = distance_transform_edt(~high) * CELL_MM < NEAR_MM
        return loose & (with_top[patch] & near).ravel()[k]

    # -------------------------------------------------- laying the outlines
    def _cover(self, i: int, A: np.ndarray, x, y) -> np.ndarray:
        s = self.shapes[i].sd(A[0, 0] * x + A[0, 1] * y + A[0, 2], A[1, 0] * x + A[1, 1] * y + A[1, 2])
        return np.clip(0.5 - s / CELL_MM, 0.0, 1.0)

    def _cost(self, covers, order, t, h, top) -> float:
        """How badly the levels explain the map. `order`: the plate on top, or None (side by side)."""
        if len(covers) == 1:
            H, extra = t * covers[0], 0.0
        elif order is None:
            H = t * np.minimum(covers[0] + covers[1], 1.0)
            extra = np.maximum(covers[0] + covers[1] - 1.0, 0.0).sum() * CAP ** 2       # not into each other
        else:
            up, dn = covers[order], covers[1 - order]
            H, extra = 2 * t * up + t * dn * (1.0 - up), 0.0
        r = np.minimum(((h - H) / NOISE_MM) ** 2, CAP ** 2)
        r[h > top + STANDING_MM] = 0.0                       # something standing there: says nothing
        return float(r.sum() + extra)

    def locate(self, poses_m: Sequence[np.ndarray]) -> dict[int, dict[str, Any]]:
        """{part index: {"T": the pose with its place on the table corrected (m), "moved_mm",
        "turned_deg", "agree", "level", "note"}} for the plates lying flat; {} when the outlines
        do not explain what is seen (`info["why"]` says so)."""
        from scipy.optimize import minimize
        poses = [_mm(T) for T in poses_m]
        flat = [i for i in range(len(poses)) if self.is_flat(i, poses[i])]
        self.info = {"flat": [self.names[i] for i in flat]}
        if not flat or len(flat) > 2:
            self.info["why"] = "no plate lies flat" if not flat else "more than two flat plates"
            return {}
        x, y, h = self._map(flat, poses)
        if len(x) < 1000:
            self.info["why"] = "too little seen around the plates"
            return {}
        t = float(np.mean([self.shapes[i].t for i in flat]))
        A = [self._flat(i, poses[i]) for i in flat]
        C = [(poses[i] @ self.shapes[i].T)[:2, :2] @ self.shapes[i].o.mean(0) + (poses[i] @ self.shapes[i].T)[:2, 3] for i in flat]
        scale = np.array([1.0, 1.0, 0.7])                    # degrees that move a rim about as far as 1 mm

        def solve(order, starts, tol, sub):
            xs, ys, hs = x[::sub], y[::sub], h[::sub]
            top = t if order is None else 2 * t

            def f(z):
                q = z.reshape(-1, 3) * scale
                over = np.maximum(np.abs(q) - [MAX_SHIFT_MM, MAX_SHIFT_MM, MAX_TURN_DEG], 0.0).sum()
                return self._cost([self._cover(i, self._move(a, c, u), xs, ys) for i, a, c, u in zip(flat, A, C, q)],
                                  order, t, hs, top) * (1.0 + over)
            best = None
            for z0, step in starts:
                sx = np.vstack([z0, z0 + step * np.eye(len(z0))])
                r = minimize(f, z0, method="Nelder-Mead",
                             options={"initial_simplex": sx, "xatol": tol, "fatol": 1.0, "maxfev": 400 * len(z0), "adaptive": True})
                if best is None or r.fun < best.fun:
                    best = r
            return best.x, float(best.fun)

        orders = [None] if len(flat) == 1 else [None, 0, 1]
        m = 3 * len(flat)

        def coarse():                                         # every order, a few starts, one cell in five
            out = []
            for o in orders:
                z, c = solve(o, [(np.zeros(m), 6.0), (np.zeros(m), -6.0)], 0.3, 5)
                out.append((c, o, z))
            return sorted(out, key=lambda q: q[0])
        found = coarse()
        over: dict[int, float] = {}
        for k, i in enumerate(flat):                          # each plate on its other face, at the best of 24 headings
            A0, best = A[k], None
            xs, ys, hs = x[::5], y[::5], h[::5]
            for o in orders:
                q = found[0][2].reshape(-1, 3) * scale
                for deg in np.arange(0.0, 360.0, 15.0):
                    A1 = self._move(self._flat(i, poses[i] @ self._over(i)), C[k], np.array([0.0, 0.0, deg]))
                    cov = [self._cover(j, self._move(a if n != k else A1, c, u if n != k else np.zeros(3)), xs, ys)
                           for n, (j, a, c, u) in enumerate(zip(flat, A, C, q))]
                    c = self._cost(cov, o, t, hs, t if o is None else 2 * t)
                    if best is None or c < best[0]:
                        best = (c, deg, A1)
            A[k] = best[2]
            turned = coarse()
            self.info.setdefault("flips", {})[self.names[i]] = round(turned[0][0] / max(found[0][0], 1.0), 2)
            if turned[0][0] < FLIP_RATIO * found[0][0]:
                over[i], found = best[1], turned
                a = np.radians(best[1])
                D = np.eye(4)
                D[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
                D[:2, 3] = C[k] - D[:2, :2] @ C[k]
                poses[i] = D @ poses[i] @ self._over(i)
            else:
                A[k] = A0
        _, order, z = found[0]
        z, cost = solve(order, [(z, 2.0), (z, -1.0)], 0.03, 1)
        q = z.reshape(-1, 3) * scale
        cov = [self._cover(i, self._move(a, c, u), x, y) for i, a, c, u in zip(flat, A, C, q)]
        out = {}
        self.info.update({"cells": int(len(x)), "raised": bool(self.raised), "cost_by_order": {str(o): round(c) for c, o, _ in found},
                          "on_top": None if order is None else self.names[flat[order]]})
        dist = np.array([self.shapes[i].sd(*(self._move(a, c, u)[:, :2] @ np.array([x, y]) + self._move(a, c, u)[:, 2:]))
                         for i, a, c, u in zip(flat, A, C, q)])
        top = t if order is None else 2 * t
        loose = np.where((np.max(cov, axis=0) < 0.5) & (h > 0.5 * t) & (h < top + STANDING_MM) & (dist.min(0) < NEAR_MM), dist.argmin(0), -1)
        loose[self._not_a_plate(loose >= 0)] = -1
        for k, i in enumerate(flat):
            level = t if order is None or k != order else 2 * t
            mine = cov[k] > 0.5
            if order is not None and k != order:
                mine &= cov[order] < 0.5
            mine &= h < (t if order is None else 2 * t) + STANDING_MM
            # agreement: its cells at its height, over its cells AND the raised ones beside it that no
            # outline covers (a turned-over or wrong plate leaves some of the real one uncovered)
            right = int((np.abs(h[mine] - level) < 0.5 * t).sum())
            agree = right / (int(mine.sum()) + int((loose == k).sum())) if mine.sum() > 100 else 0.0
            mm, deg = float(np.hypot(*q[k, :2])), float(q[k, 2])
            a = np.radians(deg)
            D = np.eye(4)
            D[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
            c1 = C[k] + q[k, :2]
            D[:2, 3] = c1 - D[:2, :2] @ C[k]
            # height and tilt: its own cells against lying level
            s = self._cover(i, self._move(A[k], C[k], q[k]), x, y) > 0.99
            s &= mine & (np.abs(h - level) < 0.75 * t)
            lean, off = np.zeros(2), 0.0
            if s.sum() > 100:
                B = np.column_stack([(x[s] - c1[0]) / 100.0, (y[s] - c1[1]) / 100.0, np.ones(int(s.sum()))])
                w = np.ones(len(B))
                for _ in range(4):
                    g = np.linalg.lstsq(B * w[:, None], (h[s] - level) * w, rcond=None)[0]
                    w = 1.0 / (1.0 + ((h[s] - level - B @ g) / 1.0) ** 2)
                lean, off = g[:2] / 100.0, float(g[2])
            tilt = float(np.degrees(np.arctan(np.hypot(*lean))))
            is_level = tilt < LEVEL_DEG and abs(off) < LEVEL_MM
            if is_level:
                lean, off = np.zeros(2), 0.0
            slope = self.plane[:2] + self.table[:2] / 100.0 + lean
            n = np.append(-slope, 1.0) / np.sqrt(1.0 + slope @ slope)
            zc = float(self._plane_z(*c1) + self.table[:2] @ (c1 - self._c0) / 100.0 + self.table[2] + level + off) - 0.5 * t
            T = self._lay(i, D @ poses[i], n, np.array([*c1, zc]))
            T[:3, 3] /= 1000.0
            out[i] = {"T": T, "moved_mm": mm, "turned_deg": deg, "agree": agree, "level": 1 if level == t else 2,
                      "is_level": is_level,
                      # turned over: the correction is counted as the shift of its middle, not the turn
                      "start": None if i not in over else self._about_middle(i, T, np.asarray(poses_m[i], float)),
                      "turned": "" if i not in over else "the plate was registered on its other face: turned over, which "
                                                         "fits its outline clearly better",
                      "note": f"placed by its outline: moved {mm:.1f} mm, turned {deg:+.1f} deg, "
                              + ("height and tilt from the points" if not self.all_plates else f"level {'on the table' if level == t else 'on the other plate'}" if is_level else
                                 f"NOT level: {tilt:.1f} deg, {off:+.1f} mm off lying flat (kept as measured)")
                              + f" ({100 * agree:.0f} % of its visible top at the right height)"}
        bad = [f"{self.names[i]} {100 * v['agree']:.0f} %" for i, v in out.items() if v["agree"] < MIN_AGREE]
        far = [self.names[i] for i, v in out.items() if v["moved_mm"] > MAX_SHIFT_MM or abs(v["turned_deg"]) > MAX_TURN_DEG]
        self.info["agree"] = {self.names[i]: round(v["agree"], 3) for i, v in out.items()}
        if bad or far:
            self.info["why"] = ("the outlines do not explain what is seen (" + ", ".join(bad) + " of the visible top at the right "
                                "height): a wrong part, one lying on its other face, or a pose far off" if bad else
                                "the outline of " + ", ".join(far) + " fits only beyond the search range")
            return {}
        return out

    def _about_middle(self, i: int, T: np.ndarray, T_reg: np.ndarray) -> np.ndarray:
        """`T` (m) moved so that the plate's middle is where `T_reg` has it."""
        s = self.shapes[i]
        c = (s.T[:3, :3] @ np.append(s.o.mean(0), 0.0) + s.T[:3, 3]) / 1000.0
        out = np.array(T, float)
        out[:3, 3] += T_reg[:3, :3] @ c + T_reg[:3, 3] - (T[:3, :3] @ c + T[:3, 3])
        return out

    def in_plane(self, i: int, T_laid: np.ndarray, T_fit: np.ndarray) -> np.ndarray:
        """`T_laid`'s place and heading in the plate's own plane, `T_fit`'s height and tilt (all m). The
        outline knows the first, the many points on the top face the second. Taking the outline's level for
        a base on a block turned it by up to 1.4 deg against the depth (2026-12-30)."""
        s = self.shapes[i]
        c = np.append(s.o.mean(0), 0.0)
        L, F = _mm(T_laid), _mm(T_fit)
        mid = lambda T: T[:3, :3] @ (s.T[:3, :3] @ c + s.T[:3, 3]) + T[:3, 3]                  # noqa: E731
        n = F[:3, :3] @ s.T[:3, 2]
        at = mid(L)
        at = at + (float((mid(F) - at) @ n) / n[2]) * np.array([0.0, 0.0, 1.0])                 # straight up or down onto the fitted plane
        out = self._lay(i, L, n if n[2] > 0 else -n, at)
        out[:3, 3] /= 1000.0
        return out

    def _over(self, i: int) -> np.ndarray:
        """The turn, in the plate's own CAD frame (mm), that puts it on its other face in place."""
        s = self.shapes[i]
        c = np.append(s.o.mean(0), 0.0)
        F = np.diag([-1.0, 1.0, -1.0, 1.0])                   # half a turn about the plate's own in-plane axis ...
        F[:3, 3] = c - F[:3, :3] @ c                          # ... through its middle
        return s.T @ F @ np.linalg.inv(s.T)

    def _lay(self, i: int, T: np.ndarray, n: np.ndarray, centre: np.ndarray) -> np.ndarray:
        """The pose `T` (mm) tilted so its broad faces are square to `n`, its outline's centre at `centre`."""
        from .plate_joints import _align
        s = self.shapes[i]
        c = s.T[:3, :3] @ np.array([*s.o.mean(0), 0.0]) + s.T[:3, 3]
        n0 = T[:3, :3] @ s.T[:3, 2]
        D = _align(n0, n if n0 @ n > 0 else -n, centre)
        out = D @ T
        out[:3, 3] += centre - (out[:3, :3] @ c + out[:3, 3])
        return out


def locator_for(raws, names: Sequence[str], models_dir, plane) -> Optional[Locator]:
    """A `Locator` when some named part is a plate that is exactly its drawing and the table is known.
    The other parts are taken as standing on it."""
    from .plate_joints import exact_entries
    from pathlib import Path
    one = [exact_entries(models_dir, [n]) for n in names] if plane is not None else []
    if not any(one):
        return None
    return Locator(raws, [e["parts"][Path(n).stem] if e else None for e, n in zip(one, names)], names, plane)
