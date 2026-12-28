#!/usr/bin/env python3
"""Cutting files and CAD models of the Phase 9 plates, from real_parts/sheet_4mm/parts.json.

    python scripts/make_phase9_sheets.py

parts.json holds each part's outline (mm, the seam edge from (0, 0) to (L, 0)) and its place on
the sheet. Written beside it:

    nest.dxf, nest.svg      all parts on the sheet, true size, cut lines only
    parts/<name>.dxf, .svg  one part each
    models/<name>.ply       the part as a closed mesh (mm), its bottom face on z = 0
    test_square.dxf, .svg   one square in the scrap area, on the same sheet frame: cut it FIRST, alone,
                            and measure it (does the laser get through, is the kerf offset right)
    nest_preview.png        the sheet with names (never cut this one: a name burnt into a part
                            would be visible to the camera and give the part away)

Outlines are the finished size: the cutter's software has to offset the beam by half its kerf to
the OUTSIDE. The gaps between parts and to the sheet's edge are checked before writing.
"""
import json
from pathlib import Path

import numpy as np

DIR = Path(__file__).resolve().parents[1] / "real_parts" / "sheet_4mm"


def outline(part):
    """[(x, y, bulge)]: bulge = tan(angle / 4) of the arc to the next vertex, 0 for a line."""
    if "vertices" in part:
        return [(float(x), float(y), 0.0) for x, y in part["vertices"]]
    r0, r1, a = part["r_inner"], part["r_outer"], np.radians(part["angle_deg"])
    lo, hi, b = np.pi / 2 - a / 2, np.pi / 2 + a / 2, np.tan(a / 4)
    p = [(r1, lo, b), (r1, hi, 0.0), (r0, hi, -b), (r0, lo, 0.0)]
    return [(r * np.cos(t), r * np.sin(t) - r0, k) for r, t, k in p]


def place(o, at):
    """The outline turned by at[2] degrees and moved so that its bounding box starts at at[:2]."""
    a = np.radians(at[2])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    turned = [(*(R @ (x, y)), b) for x, y, b in o]
    lo = dense(turned).min(0)
    return [(x - lo[0] + at[0], y - lo[1] + at[1], b) for x, y, b in turned]


def dense(o, step=1.0):
    """Points along the outline, at most `step` apart (all vertices among them)."""
    out = []
    for (x0, y0, b), (x1, y1, _) in zip(o, o[1:] + o[:1]):
        p, q = np.array([x0, y0]), np.array([x1, y1])
        n = max(1, int(np.ceil(np.linalg.norm(q - p) / step)))
        s = np.arange(n) / n
        if b == 0.0:
            out.append(p + s[:, None] * (q - p))
            continue
        ang, d = 4 * np.arctan(b), q - p
        c = (p + q) / 2 + np.array([-d[1], d[0]]) / 2 * (1 - b * b) / (2 * b)
        t = np.arctan2(*(p - c)[::-1]) + s * ang
        out.append(c + np.linalg.norm(p - c) * np.c_[np.cos(t), np.sin(t)])
    return np.vstack(out)


def area(o):
    p = dense(o, 0.2)
    q = np.roll(p, -1, 0)
    return 0.5 * float(np.sum(p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]))


def dxf(path, outlines):
    g = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4",
         "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for o in outlines:
        g += ["0", "POLYLINE", "8", "CUT", "66", "1", "10", "0", "20", "0", "30", "0", "70", "1"]
        for x, y, b in o:
            g += ["0", "VERTEX", "8", "CUT", "10", f"{x:.4f}", "20", f"{y:.4f}", "30", "0", "42", f"{b:.8f}"]
        g += ["0", "SEQEND", "8", "CUT"]
    path.write_text("\n".join(g + ["0", "ENDSEC", "0", "EOF"]) + "\n")


def svg(path, outlines, W, H):
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:g}mm" height="{H:g}mm" viewBox="0 0 {W:g} {H:g}">']
    for o in outlines:                                       # SVG's y points down
        d = f"M {o[0][0]:.4f} {H - o[0][1]:.4f}"
        for (x0, y0, b), (x1, y1, _) in zip(o, o[1:] + o[:1]):
            if b == 0.0:
                d += f" L {x1:.4f} {H - y1:.4f}"
            else:
                r = np.hypot(x1 - x0, y1 - y0) * (1 + b * b) / (4 * abs(b))
                d += f" A {r:.4f} {r:.4f} 0 0 {0 if b > 0 else 1} {x1:.4f} {H - y1:.4f}"
        s.append(f'<path d="{d} Z" fill="none" stroke="#f00" stroke-width="0.1"/>')
    path.write_text("\n".join(s + ["</svg>"]) + "\n")


def mesh(o, t):
    import trimesh
    if any(b for *_, b in o):                                # an arc band: a strip between its two arcs
        n = 64
        p = dense(o, 0.05)
        k = [int(np.argmin(np.linalg.norm(p - v[:2], axis=1))) for v in o]
        a = p[np.linspace(k[0], k[1], n).round().astype(int)]
        c = p[np.linspace(k[2], k[3], n).round().astype(int)][::-1]
        v = np.vstack([a, c])
        f = [t_ for i in range(n - 1) for t_ in ((i, i + 1, n + i), (i + 1, n + i + 1, n + i))]
    else:
        v = np.array([(x, y) for x, y, _ in o])
        f = [(0, i, i + 1) for i in range(1, len(v) - 1)]
    m = trimesh.creation.extrude_triangulation(v, np.array(f), t)
    m.merge_vertices()
    trimesh.repair.fix_normals(m)
    while len(m.faces) < 12000:                              # every edge halved: the mesh stays closed
        m = m.subdivide()
    assert m.is_watertight and abs(m.volume - area(o) * t) < 2e-3 * area(o) * t, "the mesh is not the part"
    return m


def main():
    d = json.loads((DIR / "parts.json").read_text())
    W, H = d["sheet_mm"]
    base = {n: outline(p) for n, p in d["parts"].items()}
    nest = {n: place(base[n], p["at"]) for n, p in d["parts"].items()}
    pts = {n: dense(o, 0.5) for n, o in nest.items()}
    edge = min(min(p.min(), (np.array([W, H]) - p).min()) for p in pts.values())
    names, gaps = list(pts), []
    from matplotlib.path import Path as Poly
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            assert not Poly(pts[a]).contains_points(pts[b]).any() and not Poly(pts[b]).contains_points(pts[a]).any(), f"{a} and {b} overlap"
            gaps.append((float(min(np.linalg.norm(pts[b] - q, axis=1).min() for q in pts[a])), a, b))
    assert edge >= d["min_edge_mm"] and min(gaps)[0] >= d["min_gap_mm"], (edge, min(gaps))
    for sub in ("parts", "models"):
        (DIR / sub).mkdir(exist_ok=True)
    x, y, a = d["test_square"]                               # lower left corner, side
    test = [(x, y, 0.0), (x + a, y, 0.0), (x + a, y + a, 0.0), (x, y + a, 0.0)]
    clear = min(float(np.linalg.norm(p[:, None] - dense(test)[None], axis=2).min()) for p in pts.values())
    assert clear >= d["min_gap_mm"] and min(x, y, W - x - a, H - y - a) >= d["min_edge_mm"], f"the test square is {clear:.1f} mm from a part"
    dxf(DIR / "test_square.dxf", [test])
    svg(DIR / "test_square.svg", [test], W, H)
    dxf(DIR / "nest.dxf", nest.values())
    svg(DIR / "nest.svg", nest.values(), W, H)
    for n, o in base.items():
        o = place(o, (0, 0, 0))
        dxf(DIR / "parts" / f"{n}.dxf", [o])
        svg(DIR / "parts" / f"{n}.svg", [o], *dense(o).max(0))
        mesh(base[n], d["thickness_mm"]).export(DIR / "models" / f"{n}.ply")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 8.2))
    ax.add_patch(plt.Rectangle((0, 0), W, H, fc="#eeeeee", ec="k"))
    for n, p in pts.items():
        ax.fill(*p.T, fc="#9ec5e8", ec="#1f4e79")
        s = np.array([nest[n][0][:2], nest[n][1][:2]]) if "vertices" in d["parts"][n] and n != "BASE" else None
        if s is not None:
            ax.plot(*s.T, color="#c0392b", lw=3)
        w = p.max(0) - p.min(0)
        ax.text(*(p.mean(0)), n, ha="center", va="center", fontsize=13)
    ax.add_patch(plt.Rectangle((x, y), a, a, fc="none", ec="#c0392b", ls="--"))
    ax.text(x + a / 2, y + a / 2, "test", ha="center", va="center", fontsize=8, color="#c0392b")
    ax.set(xlim=(-5, W + 5), ylim=(-5, H + 5), aspect="equal", xlabel="mm", ylabel="mm",
           title=f"{W:g} x {H:g} mm sheet, {d['thickness_mm']:g} mm (red = seam edge)")
    fig.savefig(DIR / "nest_preview.png", dpi=110, bbox_inches="tight")
    used = sum(area(o) for o in base.values())
    print(f"{len(base)} parts, smallest gap {min(gaps)[0]:.1f} mm ({min(gaps)[1]}-{min(gaps)[2]}), to the sheet's edge {edge:.1f} mm, "
          f"{100 * used / (W * H):.0f} % of the sheet used; cut length {sum(np.linalg.norm(np.roll(p, -1, 0) - p, axis=1).sum() for p in pts.values()) / 1000:.2f} m")


if __name__ == "__main__":
    main()
