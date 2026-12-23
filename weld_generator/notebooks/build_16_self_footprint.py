import nbformat as nbf, pathlib
nb = nbf.v4.new_notebook(); C = []
def md(s): C.append(nbf.v4.new_markdown_cell(s.strip("\n")))
def code(s): C.append(nbf.v4.new_code_cell(s.strip("\n")))

md(r"""
# `self-footprint` — footprint projection and rolling ball, on the analytic benchmark

The extractor in `Self_ideas/test1_ismail_hoca/weld_seam.py`, run through the Phase 4
harness on the **tier-1 analytic corpus** (`out/bench_phase4`, 840 scenes, 14 strata). No
rendered data is read anywhere in this notebook. It is **not** one of the seven literature
reimplementations (the paper's comparison is closed). It is a candidate for the project's
own extractor, scored with the same metrics on the same strata, so its numbers can sit
next to the seven.

| step (script) | what it does |
|---|---|
| 1 | load, voxel-downsample at the point spacing `v` (all thresholds are multiples of `v`) |
| 2 | optional ICP of the base scan into the assembly (off: the poses are exact here) |
| 3 | segment the assembly: A = what the **base scan** explains, B = the rest |
| 4 | bounded point-to-surface distance fields `D_A`, `D_B` (each part to the other) |
| 5 | footprints `F_A = {p ∈ A : D_A(p) < g}`, `g = 3v + gap` |
| 6 | slide every footprint point along `-∇D` until the distance equals the fit-up gap → root candidates |
| 7 | exposure filter (both parts visible nearby) and clustering on position + groove-opening direction |
| 8 | thin, order (MST longest path), smoothing spline, resample at `2v` |
| 9 | joint frame from the two leg directions → included angle, torch axis, joint class |
| 10 | rolling ball per cross-section → toes, leg lengths, bead area (not scored here) |

**Inputs, and how this harness supplies them.** The method needs two scans: part A
alone (`--base`) and the assembly (`--combined`). The assembly is the harness cloud for the
condition, exactly what every other method gets. A scene has no scan of A alone, so
`baselines.self_footprint.base_scan` synthesises one from the generator's own primitive:
an **independent** area-uniform draw of A at the scene's density (so the two clouds never
share a point and step 3 is not trivially exact), with visibility recomputed with A as the
only occluder (`full_exterior`: the exterior of A alone, `single`: the same camera, A
alone). The faces B later covers are in the base scan, as they are in a real pre-scan.

**No oracle.** The seven literature methods are scored at L0 with their paper's learned
coarse stage replaced by a truth-derived equivalent. This method has no such stage. Its
base scan is a physical input, so its rows carry the L0 label only because they come from
the same chunk definition. Its one process parameter is the expected fit-up gap:
`gap="wps"` passes the scene's root gap (what a welding procedure specification states,
i.e. the method's declared input; the headline), `gap="zero"` is the script's CLI default.

**One refactor of the script**, behaviour-preserving: the body of `run(args)` moved into
`extract(A0, C0, args)`, which takes arrays and returns the paths, and `run` became the file
wrapper around it. The script's own six synthetic scenarios (`test_synthetic.py`) give
byte-identical `seam_paths.csv` before and after.
""")

code(r"""
import sys, pathlib, time, warnings
sys.path.insert(0, ".."); sys.path.insert(0, "../scripts")
import numpy as np, pandas as pd
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from IPython.display import Image, display
from scipy.spatial import cKDTree
warnings.filterwarnings("ignore")
from baselines import prepare, run_matrix, spread
from baselines import self_footprint as sf
import weld_seam as ws

FACTS = pd.read_csv("../out/bench_phase4/facts.csv")
def _fam(r):
    if isinstance(r.seam_family, str): return r.seam_family
    return "line_grooved" if (isinstance(r.prep, str) and r.prep != "square") else "line"
FACTS["family"] = FACTS.apply(_fam, axis=1); FACTS["stratum"] = FACTS.joint_type + "/" + FACTS.family
ORDER_STRATA = ["T/line", "T/circle", "T/ellipse", "T/saddle", "T/rounded_rect", "T/rounded_rect_cut", "T/box_saddle", "T/swept_path",
                "corner/line", "butt/line", "butt/line_grooved", "butt/arc_butt", "lap/line", "edge/line"]
ONE = {s: f"../out/bench_phase4/{g.iloc[0].joint_type}/{g.iloc[0].scene_id}" for s, g in FACTS.groupby("stratum")}

METHODS = ["lit-ransac", "lit-regiongrow", "lit-lobb", "lit-ppf", "lit-pcaslice", "lit-modelreg", "lit-quadric", "self-footprint"]
COLOR = dict(zip(METHODS, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#4a3aa7", "#e34948"]))
GRAY = "#b8b7b2"; INK = "#0b0b0b"; INK2 = "#52514e"
SEQ = LinearSegmentedColormap.from_list("seq", ["#f4f8fd", "#cde2fb", "#86b6ef", "#3987e5", "#1c5cab", "#0d366b"])
plt.rcParams.update({"figure.dpi": 110, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#c9c8c3", "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.titlesize": 10.5, "axes.titleweight": "bold",
                     "axes.titlecolor": INK, "font.size": 9, "legend.frameon": False,
                     "axes.grid": True, "grid.color": "#ecebe7", "grid.linewidth": 0.6})
FIG = pathlib.Path("../out/self_footprint/figs"); FIG.mkdir(parents=True, exist_ok=True)
print(len(FACTS), "scenes;", FACTS.stratum.value_counts().reindex(ORDER_STRATA).to_dict())
""")

md(r"""
## The two inputs — assembly cloud and synthesised base scan

One pipe-on-plate scene. Left: the assembly cloud the harness gives every method (grey =
part A, blue = part B, from `object_id`, shown for orientation only; the method never sees
the labels). Right: the base scan of A alone, an independent draw. In the full-exterior
condition it contains the plate area under the tube; in the single view it is what the same
camera sees of the plate with the tube absent.
""")

code(r"""
prep = prepare([ONE["T/circle"]])[0]
fig = plt.figure(figsize=(13, 4.6))
for k, view in enumerate(("full_exterior", "single")):
    c = prep.cloud(view, 0.0); A0 = sf.base_scan(prep, view)
    for j, (P, col, title) in enumerate(((c["xyz"], None, f"assembly · {view} · {len(c['xyz'])} pts"),
                                         (A0, "#8a8984", f"base scan of A · {view} · {len(A0)} pts"))):
        ax = fig.add_subplot(1, 4, 2 * k + j + 1, projection="3d")
        st = max(1, len(P) // 15000)
        cc = col or np.where(c["object_id"][::st, None] == 0, [[0.62, 0.62, 0.6]], [[0.34, 0.58, 0.9]])
        ax.scatter(*P[::st].T, s=0.6, c=cc, alpha=0.5, linewidths=0)
        ax.view_init(35, -60); ax.set_title(title, loc="left", fontsize=8.5); ax.set_axis_off()
        ax.set_box_aspect(np.ptp(c["xyz"], axis=0))
plt.tight_layout(); plt.show()
""")

md(r"""
## One scene through the pipeline, in the script's own plots

`weld_seam.make_plots` is the script's own figure: grey = A in the assembly, blue = B, red
= extracted seams, green = torch axis; and the rolling-ball cross-sections. The extra panel
puts the result next to the constructed truth (green) with the footprint candidates of
step 6 (orange) after the exposure filter.
""")

code(r"""
FAM, VIEW = "T/circle", "full_exterior"
prep = prepare([ONE[FAM]])[0]
c = prep.cloud(VIEW, 0.0); A0 = sf.base_scan(prep, VIEW)
polys, r = sf.detect(A0, c["xyz"], gap=float(prep.facts["root_gap_mm"]))
out = FIG / FAM.replace("/", "_"); out.mkdir(exist_ok=True)
ws.make_plots(str(out), r["CA"], r["CB"], r["A"], r["CB"], r["paths"], r["r_ball"], r["v"])
get_ipython().run_line_magic("matplotlib", "inline")      # make_plots switched the backend to Agg
print(f"v = {r['v']:.2f} mm, g = {r['g']:.2f} mm, ball r = {r['r_ball']:.2f} mm; footprints A {int(r['FA'].sum())}, B {int(r['FB'].sum())}; "
      f"root candidates {r['n_raw']} -> {len(r['X'])} exposed; {len(polys)} path(s)")
for i, p in enumerate(r["paths"]):
    s = p["summary"]; print(f"  S{i}: {s['joint_type']:<8s} L = {s['length']:6.1f} mm  {'closed' if s['closed'] else 'open'}  theta ~ {s['theta_median_deg']:.0f} deg")
display(Image(str(out / "overview.png"), width=900))
if (out / "cross_sections.png").exists(): display(Image(str(out / "cross_sections.png"), width=900))

fig = plt.figure(figsize=(7, 6)); ax = fig.add_subplot(111, projection="3d")
st = max(1, len(c["xyz"]) // 20000); ax.scatter(*c["xyz"][::st].T, s=0.6, color="#d5d4cf", alpha=0.4, linewidths=0)
for g in prep.gt: ax.plot(*np.asarray(g).T, color="#008300", linewidth=3, label="truth" if g is prep.gt[0] else None)
ax.scatter(*r["X"].T, s=2, color="#eb6834", alpha=0.6, label="root candidates (step 6-7)")
for i, p in enumerate(polys): ax.plot(*p.T, color=COLOR["self-footprint"], linewidth=1.8, label="self-footprint" if i == 0 else None)
ctr = np.vstack(prep.gt).mean(0); span = 0.5 * np.ptp(np.vstack(prep.gt), axis=0).max() + 25
ax.set_xlim(ctr[0] - span, ctr[0] + span); ax.set_ylim(ctr[1] - span, ctr[1] + span); ax.set_zlim(ctr[2] - span, ctr[2] + span)
ax.view_init(30, -55); ax.legend(fontsize=8, loc="upper left"); ax.set_title(f"{FAM} · {VIEW}", loc="left")
plt.tight_layout(); plt.show()
""")

md(r"""
## Round 1 — one scene per stratum, run live

The first scene of each of the 14 strata, both conditions, the headline `gap="wps"` arm,
two seeds each. The method draws no random number, so the two seeds must agree exactly;
that is checked, not assumed.
""")

code(r"""
rows = []; t0 = time.time()
for st in ORDER_STRATA:
    prep = prepare([ONE[st]])
    for view in ("full_exterior", "single"):
        df = run_matrix(prep, methods=[sf.spec()], seeds=[0, 1], verify_seeds=2, view=view,
                        method_kw={"self-footprint": {"gap": "wps"}})
        df["stratum"] = st; df["condition"] = view; rows.append(df)
R1 = pd.concat(rows, ignore_index=True)
print(f"{len(R1)} rows in {time.time() - t0:.0f}s")
sp = pd.concat([spread(R1[R1.condition == v]) for v in ("full_exterior", "single")])
assert (sp.spread == 0).all(); print(f"zero spread over seeds on all {len(sp)} scene x condition cells: deterministic\n")
t = R1[R1.seed == 0].pivot_table(index="stratum", columns="condition", values=["f1", "precision", "recall", "n_pred_seams"]).reindex(ORDER_STRATA)
print(t.round(2).to_string())
""")

md(r"""
## Round 2 — every scene of every stratum

`scripts/run_self_footprint.py` over all 840 scenes (resumable, one CSV per
scene under `out/self_footprint/scenes/`), both conditions, both gap arms, one seed (the
method is deterministic, shown above). Scene-level medians per stratum. The 420 scenes of the
seven strata the generator kept in December carry their October rows (14 of them re-run on
2026-12-23: identical); the 420 of the five rebuilt and two new strata were run on 2026-12-23.
""")

code(r"""
SF = pd.read_csv("../out/self_footprint/self_footprint.csv.gz")
print(f"{len(SF)} rows, {SF.scene_id.nunique()} scenes; failures (Part B empty): {int((SF.failure.fillna('') != '').sum())}")
head = SF[SF.gap == "wps"]
tab = head.pivot_table(index="stratum", columns="condition", values=["f1", "precision", "recall", "rmse_med"], aggfunc="median").reindex(ORDER_STRATA)
tab[("n", "")] = head[head.condition == "full_exterior"].groupby("stratum").size().reindex(ORDER_STRATA)
print("gap = wps (headline), median per stratum"); print(tab.round(2).to_string())
""")

md(r"""
## Next to the seven — median F1 per stratum

The seven literature methods' coverage chunks from `out/phase4_batch/phase4_batch.csv.gz`
(L0, clean, the same scenes, the same 3 mm tolerance), scene-level medians, and
`self-footprint` (`gap="wps"`) as the eighth row. Read it with the caveat above: the seven
get a truth-derived coarse stage at L0; this method gets a scan of part A alone and nothing
derived from the truth except the WPS gap.
""")

code(r"""
DF = pd.read_csv("../out/phase4_batch/phase4_batch.csv.gz", low_memory=False,
                 usecols=["chunk", "method", "scene_id", "condition", "seed", "f1", "precision", "recall", "rmse_med"])
cov = DF[DF.chunk.str.startswith("coverage_")].merge(FACTS[["scene_id", "stratum"]], on="scene_id")
cov = cov.groupby(["method", "condition", "stratum", "scene_id"]).f1.median().reset_index()
mine = head[["method", "condition", "stratum", "scene_id", "f1"]]
ALL = pd.concat([cov, mine], ignore_index=True)
fig, axes = plt.subplots(1, 2, figsize=(13, 4.4), sharey=True)
for ax, cond in zip(axes, ("full_exterior", "single")):
    M = ALL[ALL.condition == cond].pivot_table(index="method", columns="stratum", values="f1", aggfunc="median").reindex(index=METHODS, columns=ORDER_STRATA)
    im = ax.imshow(M.values, cmap=SEQ, vmin=0, vmax=1, aspect="auto")
    for i in range(M.shape[0]):
        for j in range(M.shape[1]):
            v = M.values[i, j]
            if np.isfinite(v): ax.text(j, i, f"{v:.2f}", ha="center", va="center", fontsize=7, color="white" if v > 0.6 else INK)
    ax.set_xticks(range(len(ORDER_STRATA))); ax.set_xticklabels(ORDER_STRATA, rotation=40, ha="right")
    ax.set_yticks(range(len(METHODS))); ax.set_yticklabels(METHODS); ax.grid(False)
    ax.axhline(len(METHODS) - 1.5, color="white", linewidth=3)
    ax.set_title(f"median F1 @ 3 mm · {cond}", loc="left")
fig.colorbar(im, ax=axes, shrink=0.8, label="F1")
plt.show()
best7 = ALL[(ALL.method != "self-footprint")].groupby(["condition", "stratum", "method"]).f1.median().groupby(["condition", "stratum"]).max()
me = ALL[ALL.method == "self-footprint"].groupby(["condition", "stratum"]).f1.median()
cmp_ = pd.DataFrame({"self-footprint": me, "best of seven": best7}).unstack("condition").reindex(ORDER_STRATA)
print(cmp_.round(2).to_string())
""")

md(r"""
## Path accuracy on matched seams

RMSE of the matched path against constructed truth (the literature's own metric), median per
stratum, full-exterior condition, against the seven's medians on the same strata. A seam
enters only if it was matched, so read this with the recall column above.
""")

code(r"""
rm = DF[DF.chunk.str.startswith("coverage_") & (DF.condition == "full_exterior")].merge(FACTS[["scene_id", "stratum"]], on="scene_id")
rm = rm.groupby(["method", "stratum", "scene_id"]).rmse_med.median().reset_index()
rm = pd.concat([rm, head[head.condition == "full_exterior"][["method", "stratum", "scene_id", "rmse_med"]]])
print(rm.pivot_table(index="stratum", columns="method", values="rmse_med", aggfunc="median").reindex(index=ORDER_STRATA, columns=METHODS).round(2).to_string())
""")

md(r"""
## The gap rung — the method's one input, priced

`gap="zero"` (the CLI default) against `gap="wps"` per stratum, and, for the zero arm, F1
against the scene's actual root gap in units of the footprint threshold. The projection of
step 6 slides a point until its distance to the other part equals the given gap; with the
gap set to zero on a joint with a real gap there is no such point and the candidate is
rejected (`|t| < max_step`, `|f| < tol`).
""")

code(r"""
g = SF.pivot_table(index="stratum", columns=["condition", "gap"], values="f1", aggfunc="median").reindex(ORDER_STRATA)
print(g.round(2).to_string())
z = SF[(SF.gap == "zero") & (SF.condition == "full_exterior")].copy()
z["gap_over_v"] = z.root_gap_mm / z.voxel_mm
fig, ax = plt.subplots(figsize=(7, 3.4))
ax.scatter(z.gap_over_v, z.f1, s=10, color=COLOR["self-footprint"], alpha=0.5, linewidths=0)
ax.axvline(3.0, color=INK2, linestyle=":", linewidth=1); ax.text(3.05, 0.95, "g = 3v", color=INK2, fontsize=8)
ax.set_xlabel("root gap / voxel size v"); ax.set_ylabel("F1 @ 3 mm"); ax.set_title("gap = zero · full_exterior · every scene", loc="left")
plt.tight_layout(); plt.show()
""")

md(r"""
## Thin sheets — the footprint threshold against the plate thickness

All thresholds are multiples of the voxel size `v` (the point spacing), and the footprint is
`g = 3v + gap`. The question is whether a part thinner than `g` starves the projection of
step 6: on a lap, the upper plate's edge face is the only B surface next to the root, and it
is only `t` tall. F1 against `t_min / v` on the plate strata, headline arm, one panel per
stratum and condition (dotted: `t_min = 3v`), then the median split at `t_min = 3v`.
""")

code(r"""
pl = head[head.stratum.isin(["T/line", "corner/line", "butt/line", "lap/line", "edge/line"])].copy()
pl["t_over_v"] = pl.t_min_mm / pl.voxel_mm
PLATES = ["T/line", "corner/line", "butt/line", "lap/line", "edge/line"]
fig, axes = plt.subplots(2, 5, figsize=(13, 4.8), sharex=True, sharey=True)
for i, cond in enumerate(("full_exterior", "single")):
    for j, st in enumerate(PLATES):
        ax = axes[i, j]; q = pl[(pl.condition == cond) & (pl.stratum == st)]
        ax.scatter(q.t_over_v, q.f1, s=12, alpha=0.6, linewidths=0, color=COLOR["self-footprint"])
        ax.axvline(3.0, color=INK2, linestyle=":", linewidth=1)
        ax.set_xscale("log"); ax.set_title(f"{st} · {cond}", loc="left", fontsize=8.5)
        if i == 1: ax.set_xlabel("t_min / v")
    axes[i, 0].set_ylabel("F1 @ 3 mm")
plt.tight_layout(); plt.show()
print(pl.assign(thin=pl.t_over_v < 3).groupby(["condition", "stratum", "thin"]).f1.agg(["median", "size"]).round(2).unstack("thin").to_string())
""")

md(r"""
## Reading it

**What changed since October.** The benchmark has 14 strata now: five were drawn again (T line, edge,
grooved butt, tilted pipe, box on a plate) and two are new (a box profile cut at an angle on a plate,
a box profile coped onto a pipe). The other seven score exactly as before. The large change is the
**edge joint: 0.44 to 0.72 in full view and 0 to 0.34 in the single view.** October's edge plates were
1 to 2 mm; they are now 1 to 12 mm, and the failure below was the thin plate's. The straight T and the
tilted pipe fell in the single view (0.60 to 0.47, 0.53 to 0.46), the box on a plate rose there (0.42 to
0.49), and all three barely moved in full view. The cause of the single-view changes was not examined.

**Coverage.** Under the perfect multi-view condition, `self-footprint` reaches a median F1 of
0.72 to 1.00 on 12 of the 14 strata (saddle 1.00, swept path 0.93, box on a pipe 0.90, square butt
0.88); the arc butt stands at 0.67 and the grooved butt at 0. Precision is 0.78 or better except on
those two. One camera roughly halves recall on most strata while precision stays at 1.00: half of a
ring and the far side of a plate are out of view.

**The two new box strata suit it.** 0.83 on the cut profile and 0.90 on the box coped onto a pipe, where
every method that detects a seam without the part's model stays at or below 0.76 and 0.71. The method
asks only how far each part is from the other, so flat walls, rounded corners and a curved base are the
same case to it.

**Path accuracy is its strength.** On matched seams it has the lowest median RMSE of the eight entries
on 9 of the 14 strata in full view (the seven curved T strata 0.38 to 0.56 mm, square butt 0.91, arc
butt 0.53). On the straight T it is level with three others (0.71 against 0.63 to 0.70); `lit-lobb` is
lower on corner (0.45 vs 0.64), lap (0.88 vs 0.90) and edge (0.87 vs 1.70), `lit-modelreg` on the
grooved butt. The mechanism explains it: step 6 slides footprint points until their distance to the
other part equals the fit-up gap, so a root candidate is a measured point on the root edge itself, not
an intersection of two fitted surfaces extrapolated to it.

**Against the seven.** In full view its F1 is below the best of the seven on 12 strata, by 0.06 to 0.28
and by 0.98 on the grooved butt; it is level on the saddle and just above on the box on a plate (0.78 vs
0.77). On eight strata the best of the seven is `lit-modelreg`, which is given the model of the
parts. Against the other six it leads on four: box on a plate, cut box, box on a pipe and
saddle. In the single view it matches or just passes the best on the saddle, the box on a pipe and the
arc butt (by at most 0.02) and is below on the rest. The seven are scored at L0 with a truth-derived coarse stage
each; this method gets a scan of part A alone and the WPS gap.

**Where it fails, and why.**
* *Grooved butt: 0 in both views.* The stored seam is the centreline between the two top faces,
  which an ISO 9692-1 groove holds up to ~25 mm apart: no top-face point is within `g` of the
  other part, so there is no footprint there. What candidates exist come from the groove's root
  faces, a groove depth below the truth (matched RMSE 4.5 mm).
* *Arc butt, full view: precision 0.50.* The truth lists one centreline; the method also returns
  the line on the opposite face of the strips. In the single view that face is out of sight and F1 is
  0.94.
* *Thin plates next to the root.* On laps F1 falls from 0.85 to 0.42 (full) and 0.57 to 0.11
  (single) when `t_min < 3v`; on edge joints from 0.80 to 0.52 and 0.40 to 0.17. In both, the B
  surface next to the root is a plate's edge face, only a few samples tall. Thin T and corner joints are
  not hurt (0.82 and 0.89 for thin against 0.75 and 0.64 for thick, full view): there it is a broad face.

**The gap input is worth most where gaps are large.** With `gap = 0` (the CLI default), corner
joints fall from 0.75 to 0.00 and square butts from 0.88 to 0.45 (single view: 0.79 and 0.51, both to
0.00): the projection looks for a distance of zero that a gapped joint never reaches. The curved T
strata, whose gaps stay at or below 1.2 mm, lose 0.06 to 0.18.

**Deterministic.** Zero seed spread on every scene-condition cell of the live round; one seed
per cell in the full run. 10 of 3 360 rows are failures, all in the single view, where the
segmentation leaves part B empty or a cloud is near-empty; they score 0 and are counted.
""")

nb["cells"] = C
nb["metadata"]["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
pathlib.Path(__file__).with_name("16_self_footprint.ipynb").write_text(nbf.writes(nb))
print("wrote 16_self_footprint.ipynb")
