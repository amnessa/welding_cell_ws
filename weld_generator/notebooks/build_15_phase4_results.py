import nbformat as nbf
nb = nbf.v4.new_notebook()
C = []
def md(s): C.append(nbf.v4.new_markdown_cell(s.strip("\n")))
def code(s): C.append(nbf.v4.new_code_cell(s.strip("\n")))

md(r"""
# Phase 4 results — the seven-method comparison on `bench_phase4`

Every figure in this notebook is a `groupby` over **one file**,
`out/phase4_batch/phase4_batch.csv.gz` (315 840 rows: the table of the 2026-09-14 fidelity
audit — first addendum below, `notes/phase8_plan.md` §1.2.4 — with the rows of the seven
strata that the regeneration of 2026-12-17/19 rebuilt or added computed anew — second
addendum), produced by
`scripts/run_phase4_batch.py` over the corpus `out/bench_phase4` (840 scenes, 60 per
family) and its fixture twins `out/bench_phase4_fx`. **No cell here runs a method.** If a
number needs recomputing, delete the chunk file and re-run the batch script; if a stratum
is rebuilt, `--retire` + `--append-missing` repair the dataframe in place.

**What is being measured.** Each method receives a point cloud and returns weld-seam
polylines; they are scored against *constructed* truth — the seam is computed in closed
form from the placement transforms, so there is no annotator anywhere in the label path
(the Phase 5 study measured what an annotator adds: a 1,4 mm median floor). Two input
conditions: `full_exterior` (every exterior point a perfect multi-view scan could return —
**Task 1**) and `single` (what one camera returns — **Task 2**). Full geometry with
buried interior faces is truth only, never a method input.

**Reading rules, fixed before any table.**

* **Report per stratum, never pooled.** The corpus is homogeneous per *family* (60 each),
  so the classes are unequal by design: T holds eight families (480 scenes), butt three
  (180), corner/lap/edge one (60). A pooled mean would be a statement about the corpus
  composition, not about a method.
* **`lit-ransac` rows are distributions** (30 seeds per scene). Every figure shows its
  spread; every table takes the median over seeds *per scene* first, then the statistic
  over scenes. The other six are deterministic — *measured* zero spread (`verify_seeds =
  2`), not assumed.
* **Each method runs on its own paper's coarse stage at L0** (its published segmentation,
  supplied as an oracle from truth). The L1 arm withholds it. The L0→L1 delta prices that
  unpublished stage; it is the ladder, not a fairness violation.
* **`lit-modelreg` is constitutively L0-with-CAD** — its seam is transferred from the
  registered model, never detected. Since 2026-09-14 the model is built from the scene's
  own meshes on every stratum, so it has a cell everywhere; read its column as a
  registration ceiling, never as a detection result.
* **`ours` (radius-PCA) is excluded by ruling** (2026-09-03): the project's own
  contribution is the improvement built on whichever published method wins here.
* **`lit-quadric` was added after the first run** (2026-09-08, notebook 11) and runs with
  its corrected chain ordering in every standard chunk; the as-published distance
  ordering — which folds closed rings — is the `quadric_distance_*` ladder rung. Its L0
  stage (per-face surfaces + part membership) is the richest oracle in the ladder; read
  its L1 row before its L0 row.
* F1 is at a 3 mm lateral tolerance over densified polylines; `rmse_med` is the
  literature's own metric (RMSE of a matched predicted path against its truth seam).
""")

code(r"""
import sys, json, pathlib, warnings
sys.path.insert(0, ".."); sys.path.insert(0, "../scripts")
import numpy as np, pandas as pd
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
warnings.filterwarnings("ignore")

BATCH = pathlib.Path("../out/phase4_batch/phase4_batch.csv.gz")
DF = pd.read_csv(BATCH, low_memory=False)
FACTS = pd.read_csv("../out/bench_phase4/facts.csv")

# --- the stratum: family for curved scenes, line / line_grooved for plates ------------
def _fam(r):
    if isinstance(r.seam_family, str): return r.seam_family
    return "line_grooved" if (isinstance(r.prep, str) and r.prep != "square") else "line"
FACTS["family"] = FACTS.apply(_fam, axis=1)
FACTS["stratum"] = FACTS.joint_type + "/" + FACTS.family
FACTS["angled"] = FACTS.iso_17659_term.str.startswith("angle")
JOIN = ["scene_id", "family", "stratum", "sensor_profile", "density_per_mm2",
        "elevation_deg", "mean_occluded_fraction", "best_visible_fraction",
        "iso_17659_term", "angled", "quality_level", "included_angle_deg", "twin_key"]
DF = DF.drop(columns=[c for c in JOIN[1:] if c in DF.columns], errors="ignore")
DF = DF.merge(FACTS[JOIN], on="scene_id", how="left")

METHODS = ["lit-ransac", "lit-regiongrow", "lit-lobb", "lit-ppf", "lit-pcaslice", "lit-modelreg", "lit-quadric"]
SHORT = {"lit-ransac": "ransac", "lit-regiongrow": "regiongrow", "lit-lobb": "lobb",
         "lit-ppf": "ppf", "lit-pcaslice": "pcaslice", "lit-modelreg": "modelreg", "lit-quadric": "quadric"}
ORDER_JT = ["T", "corner", "butt", "lap", "edge"]
ORDER_STRATA = ["T/line", "T/circle", "T/ellipse", "T/saddle", "T/rounded_rect", "T/rounded_rect_cut",
                "T/box_saddle", "T/swept_path",
                "corner/line", "butt/line", "butt/line_grooved", "butt/arc_butt",
                "lap/line", "edge/line"]
STRAIGHT = {"T/line", "corner/line", "butt/line", "butt/line_grooved", "lap/line", "edge/line"}

# --- palette: the validated categorical order, one slot per method, never cycled ------
COLOR = dict(zip(METHODS, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#4a3aa7"]))
GRAY = "#b8b7b2"; INK = "#0b0b0b"; INK2 = "#52514e"
SEQ = LinearSegmentedColormap.from_list("seq", ["#f4f8fd", "#cde2fb", "#86b6ef", "#3987e5", "#1c5cab", "#0d366b"])
DIV = LinearSegmentedColormap.from_list("div", ["#d03b3b", "#f0efec", "#2a78d6"])
plt.rcParams.update({"figure.dpi": 110, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#c9c8c3", "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.titlesize": 10.5, "axes.titleweight": "bold",
                     "axes.titlecolor": INK, "font.size": 9, "legend.frameon": False,
                     "axes.grid": True, "grid.color": "#ecebe7", "grid.linewidth": 0.6})

def scene_level(d, col):
    # median over seeds per scene first: lit-ransac's 30 seeds never outvote a scene
    return d.groupby(["method", "stratum", "joint_type", "scene_id"], observed=True)[col].median().reset_index()

def heat(tbl, title, cmap=SEQ, vmin=0, vmax=1, fmt="{:.2f}", ax=None, cbar_label="median F1 @ 3 mm"):
    if ax is None:
        fig, ax = plt.subplots(figsize=(0.62 * tbl.shape[1] + 2.6, 0.36 * tbl.shape[0] + 1.6))
    im = ax.imshow(tbl.values.astype(float), cmap=cmap, vmin=vmin, vmax=vmax, aspect="auto")
    ax.set_xticks(range(tbl.shape[1])); ax.set_xticklabels([SHORT.get(c, c) for c in tbl.columns], rotation=0, fontsize=7.5)
    ax.set_yticks(range(tbl.shape[0])); ax.set_yticklabels(tbl.index)
    ax.grid(False)
    for i in range(tbl.shape[0]):
        for j in range(tbl.shape[1]):
            v = tbl.values[i, j]
            if np.isfinite(v):
                rel = (v - vmin) / (vmax - vmin) if vmax > vmin else 0
                ax.text(j, i, fmt.format(v), ha="center", va="center", fontsize=8,
                        color="white" if (cmap is SEQ and rel > 0.55) or (cmap is DIV and abs(rel - 0.5) > 0.32) else INK)
            else:
                ax.text(j, i, "—", ha="center", va="center", fontsize=8, color=GRAY)
    ax.set_title(title, loc="left")
    plt.colorbar(im, ax=ax, shrink=0.85, label=cbar_label)
    return ax

print(f"{BATCH}: {len(DF):,} rows, {DF.scene_id.nunique()} scenes ({FACTS.scene_id.nunique()} base + {DF.scene_id.nunique() - FACTS.scene_id.nunique()} fixture-arm twins), {DF.chunk.nunique()} chunks")
print(DF.groupby(DF.chunk.str.split("_").str[0]).size().rename("rows").to_string())
""")

md(r"""
> **Fidelity-audit addendum (2026-09-14).** Every reimplementation was audited line by line
> against its paper before this run (`notes/phase8_plan.md` §1.2.4). Five methods' headline
> chunks were recomputed with corrected readings; the earlier readings are kept as rungs
> (`ladder` group) so that every number that moved is priced, not overwritten:
>
> | method | what was wrong | now | earlier reading as rung |
> |---|---|---|---|
> | `lit-pcaslice` | the slicer was given a whole closed ring; the paper sees one open arc per view, stitches four, fits a closed NURBS | closed bands split into four arcs, stitched, periodic spline (circle 0,85 / ellipse 0,73 / rounded rect 0,64) | `pcaslice_whole_ring_*` (≤ 0,06 on the closed strata) |
> | `lit-regiongrow` | crop kept 54–97 % of the cloud; the paper's keypoint-prompted crop keeps 12,7 % (Table II) | `keypoint_crop` oracle + §III-D curvature gate + label-boundary test (T line 0,62, corner 0,51, grooved 0,47) | `regiongrow_surface_crop_full_exterior` (≤ 0,28) |
> | `lit-quadric` | selected points were projected onto the fitted intersection; the paper keeps the measured points | `output="points"` (rings/saddles 1,7–2,5 mm RMSE) | `quadric_projected_*` (0,01 mm) |
> | `lit-lobb` | flat K-means instead of the T-ASE hierarchy; 3 mm edge ball where the paper's window is 3×3 px ≈ 1,5 spacings | hierarchical split, l ≥ w ≥ h, window 1,5 × spacing (edge 0,52; corner 0,00 — cannot cross the root gap, §9) | `lobb_flat_3mm_full_exterior` (corner 1,00, butt 0,60, edge 0,68) |
> | `lit-ppf` | 15° orthogonality tolerance invented; per-pair seam emission | tolerance and pair rule switchable; dedup + dominant cluster (changes little: the curved-strata phantoms are top/bottom-face creases 8 mm apart) | `ppf_tol30/tol45/intersecting/perpair_full_exterior` |
> | `lit-ransac` | 30° gate on the corpus's 60°/120° edge; fixed 2 mm threshold vs "3× resolution"; eq. 9 filter skipped | defaults unchanged | `ransac_intersecting/thresh3x/outlierfilter_full_exterior` |
> | `lit-modelreg` | slab/prism model only; no §3.3 B-spline; truth-guided edge features | model from D34 meshes on every stratum; B-spline; classical edge detector rung | `modelreg_edge_features` |
>
> The numbers quoted in this table are from the current dataframe.
""")

md(r"""
> **Regeneration addendum (2026-12-19).** After the limits audit (`docs/LIMITS.md` §4, §5,
> §8) the corpus was regenerated on 2026-12-17/19. Five strata were drawn again under new
> scene ids and two are new; the other seven keep their scenes, and their rows in the
> dataframe are the September ones, untouched.
>
> | stratum | what changed in the draw |
> |---|---|
> | `T/line` | included angle 70–100°, the range of the ISO 9692-1 fillet rows (was 60–120°) |
> | `edge/line` | thickness 1–12 mm, as the other plate strata (was 1–2 mm) |
> | `butt/line_grooved` | the groove is drawn at the joint's thickness (sampler fix) |
> | `T/ellipse` | pipe tilt 10–30° (was 10–40°, of which the torch rule let nothing above 30,6° through) |
> | `T/rounded_rect` | wall first, corner radius from EN 10219-2 Table 3 |
> | `T/rounded_rect_cut` (new) | a rectangular tube with a mitred end on a plate |
> | `T/box_saddle` (new) | a box profile coped onto a pipe (EN 1993-1-8 validity range) |
>
> Every table and figure below is of the regenerated corpus, and **every reading was
> rewritten against it on 2026-12-19**; a number in the prose is printed by a cell of this
> notebook. The version behind the ICRA submission is commit `38e8c21` (a rendered copy:
> `15_phase4_results.html`); the rows of the retired scenes are kept in
> `out/phase4_batch/retired_rows_retired_*_2026-12-17_scene_ids.csv.gz`.
>
> **What moved, in one list.** (1) The seven kept strata did not move at all. (2) Grooved
> butts and the tilted pipe moved by at most 0,07 in any cell of the coverage table: both findings stand on a
> second, independent draw. (3) **The edge joint is a different stratum now** — on 1–12 mm
> plate the registration and the slicer gain (0,36 → 0,63, 0,37 → 0,50), the crease
> detector and the region grower lose (0,63 → 0,52, 0,72 → 0,58), and RANSAC's answer
> starts to depend on its seed (§4). (4) **`lit-ppf`'s collapse on angle joints was a
> property of the 60–70° band**, which ISO 9692-1's fillet rows do not contain: inside
> 70–100° it loses 0,13, all of it below 75° (§9). (5) The two new box profiles behave as
> the box on a plate and the saddle do, and they are where `lit-quadric` stops leading
> (§2). (6) Read per stratum, the covariates show one clean effect that the September text
> missed: **a root gap above 1 mm is where the crease detector stops** (§9). (7) The `sec`
> column of the new rows was measured on a loaded machine and is left out of §10.
""")

md(r"""
## 1. What the corpus is

Before any method number: what it was scored on. `bench_phase4` is the Phase 6 generator
at full width — five joint types, nine seam shapes (the straight line, and eight curved
families: circle, ellipse, saddle, rounded rectangle, the mitred rectangular tube
`rounded_rect_cut`, the box saddle, swept path, arc butt),
Phase 6a polygon outlines and in-plane yaw on every plate so the seam is never
axis-aligned with a free edge (the D28 anti-shortcut gate passes at 0,34 terminal-bin mass
against 0,44 allowed, rerun on the regenerated corpus), ISO 9692-1 groove preparations on a
third of the butts, three sensor
profiles, four ISO 5817 quality bands. Within the T class the ISO 17659 taxonomy further
splits **T-joints (3.10)** from **angle joints (3.12)** — the included angle is
sampled, and the stored term is what the split below uses. Since the regeneration the
straight T is drawn at 70–100° (21 of its 60 scenes are angle joints, all between 71° and
79°), and the hollow sections follow EN 10219-2 and EN 1993-1-8.
""")

code(r"""
comp = FACTS.groupby(["joint_type", "family"], observed=True).agg(
    scenes=("scene_id", "size"), t_min=("t_min_mm", "min"), t_max=("t_min_mm", "max"),
    gap_med=("root_gap_mm", "median"), occl=("mean_occluded_fraction", "median"),
    angled=("angled", "mean")).reindex([tuple(s.split("/")) for s in ORDER_STRATA]).round(2)
print(comp.to_string())
print("\nsensor profiles:", FACTS.sensor_profile.value_counts().to_dict())
print("quality levels :", FACTS.quality_level.value_counts().to_dict())
print("T class by ISO 17659 term:", FACTS[FACTS.joint_type == "T"].iso_17659_term.value_counts().to_dict())

fig, ax = plt.subplots(figsize=(11, 2.8))
left = np.zeros(len(ORDER_JT))
fam_order = ["line", "line_grooved", "circle", "ellipse", "saddle", "rounded_rect", "rounded_rect_cut", "box_saddle",
             "swept_path", "arc_butt"]
# one hue per seam shape, never a ninth: the two cut-end box profiles (2026-12) take the hue of the
# shape they vary - the mitred box that of the box on a plate, the box saddle that of the saddle -
# and a hatch; every segment is also named in place
fam_col = {"line": "#2a78d6", "line_grooved": "#86b6ef", "circle": "#eb6834", "ellipse": "#1baf7a",
           "saddle": "#eda100", "rounded_rect": "#e87ba4", "rounded_rect_cut": "#e87ba4", "box_saddle": "#eda100",
           "swept_path": "#008300", "arc_butt": "#4a3aa7"}
fam_hatch = {"rounded_rect_cut": "////", "box_saddle": "////"}
for fam in fam_order:
    vals = np.array([((FACTS.joint_type == jt) & (FACTS.family == fam)).sum() for jt in ORDER_JT])
    ax.barh(ORDER_JT, vals, left=left, color=fam_col[fam], edgecolor="white", linewidth=2, label=fam, height=0.62,
            hatch=fam_hatch.get(fam))
    for k, v in enumerate(vals):
        if v: ax.text(left[k] + v / 2, k, fam.replace("rect_cut", "rect\ncut") if v >= 60 else "", ha="center", va="center", fontsize=7.5,
                      color="white", bbox=dict(facecolor=fam_col[fam], edgecolor="none", pad=1.2) if fam in fam_hatch else None)
    left += vals
ax.invert_yaxis(); ax.set_xlabel("scenes"); ax.set_title("corpus composition — 60 scenes per family, classes unequal by design", loc="left")
ax.legend(ncol=5, fontsize=7.5, loc="lower right"); ax.grid(axis="y", visible=False)
plt.tight_layout(); plt.show()
""")

md(r"""
## 2. Task 1 — the coverage table

The headline question of the benchmark: *which mechanisms can express which joints?* Median
F1 per stratum × method under the perfect multi-view condition. Read the rows, not the
columns: a method's profile across families is its mechanism's signature.
""")

code(r"""
cov = DF[DF.chunk.str.startswith("coverage")]
def cov_table(view, col="f1"):
    s = scene_level(cov[cov.condition == view], col)
    return s.pivot_table(index="stratum", columns="method", values=col, aggfunc="median").reindex(ORDER_STRATA)[METHODS]
T_full = cov_table("full_exterior"); T_single = cov_table("single")
fig, axes = plt.subplots(1, 2, figsize=(13, 6.2))
heat(T_full, "Task 1 · full_exterior · median F1", ax=axes[0])
heat(T_single, "Task 2 input · single view · median F1", ax=axes[1])
plt.tight_layout(); plt.show()
print("full_exterior"); print(T_full.round(2).to_string()); print("\nsingle"); print(T_single.round(2).to_string())
for m in ("lit-ppf", "lit-lobb", "lit-ransac"):       # how each of the three fails: precision, recall, candidates
    pr = pd.DataFrame({c: scene_level(cov[(cov.condition == "full_exterior") & (cov.method == m)], c).groupby("stratum")[c].median()
                       for c in ("precision", "recall", "n_pred_seams")}).reindex(ORDER_STRATA).round(2)
    print(f"\n{m}, full_exterior: median precision, recall, predicted seams"); print(pr.to_string())
""")

md(r"""
**Reading the table.**

* **The plane-intersection collapse is total where curvature is constant.** `lit-ransac`
  (plane RANSAC + pairwise intersection) holds 0,96 on straight T seams and **0,00 on five
  of the seven curved T families and on all three butt strata** — recall zero, i.e. no
  candidate emitted, not a near miss — and 0,77 on the gently swept stiffener, which a
  plane fits piecewise. The box saddle is the instructive case: the profile's flat walls
  give it planes, so it emits a median six candidates per scene, and 0,02 of them land.
  `lit-ppf` (point-pair features voting for plane pairs) degrades more
  gracefully on curved fillets (0,27–0,42: a saddle or ring is locally a plane pair for
  short runs, so its recall stays between 0,44 and 0,98 while its precision never exceeds
  0,28 — the phantoms are the top-face and bottom-face creases, 8 mm apart through the
  thickness) and dies on butts (≤ 0,03). This is the answer to the plan's question
  *"where does the plane-intersection baseline stop working"*: at the first non-planar
  member, and there is no partial credit.
* **`lit-lobb` has a nonzero median on every stratum but two, corner and grooved butt**,
  and both zeros are the root gap, not the joint (§9: on corners with a gap up to 0,25 mm
  it scores 1,00). Its local-bounding-box flatness feature is a crease detector, which is
  exactly the invariant that survives curvature. On the cut pipe, the saddle and the two
  box profiles on a plate its full-view scores (0,32 / 0,32 / 0,22 / 0,23) are *lower* than
  its single-view ones (0,38 / 0,39 / 0,39 / 0,34): the full exterior cloud includes the far
  side of the tube and the bore crease, both real creases it faithfully reports — on the
  box on a plate it returns ten candidates at a precision of 0,17. That is a precision
  failure of the mechanism, not a detection failure. The plain circle and the box saddle do
  not show the inversion (0,45 vs 0,31, 0,50 vs 0,31).
* **Grooved butts are a wall for five of the six detecting methods in full view** (≤ 0,03);
  the region grower, whose keypoint crop is drawn around the seam so that the groove walls
  become the region boundary it looks for, reaches 0,47, and the registration ceiling 0,98. The groove
  walls put two long parallel creases either side of the root, and crease detectors
  return the wrong lines; the plane-pair methods find the bevel faces and intersect them
  above the joint. In single view the slicer's per-instance masks recover part of it (0,47).
  This finding now stands on three draws: the stratum was rebuilt with polygon outlines
  (`notes/dataset_plan.md`, step 3) and again in 2026-12 with the groove drawn at the
  joint's thickness, and no cell of its row moved by more than 0,01 in full view either
  time — the groove is what defeats them, not the outline and not the plate.
* **`lit-modelreg` posts 0,95–1,00 on ten of the fourteen strata**, which is what a
  CAD-registration method should do when the CAD is the truth. It is the ceiling of the
  L0-with-CAD rung and a warning about how that rung is reported in the literature. The
  four where it does not are the plain circle (0,83), the box on a plate (0,63), the lap
  (0,67) and the edge joint (0,63); the cause was not examined here.
* **Straight plate seams are not solved either** — by the first six. On the edge joint
  the five detectors among them span 0,00–0,58 and on the lap 0,00–0,84. The edge row is
  the one the regeneration changed most: on 1–12 mm plate instead of 1–2 mm sheet the
  region grower and the crease detector lose (0,72 → 0,58, 0,63 → 0,52) and the slicer,
  the point-pair voter and the registration gain (0,37 → 0,50, 0,34 → 0,40, 0,36 → 0,63).
  In single view three of them go the other way and further: the region grower
  0,31 → 0,04, the crease detector 0,25 → 0,05, the slicer 0,24 → 0,05, while the
  point-pair voter rises from 0,04 to 0,28.
* **`lit-quadric` leads the detecting methods on eleven of the fourteen strata** (notebook
  11; added after the first run): 0,97 circle, 0,91 ellipse, 0,91 saddle at 1,7–2,5 mm RMSE
  on the paper's measured points (0,01 mm on the projected rung) — the quadric families
  are inside its surface model where they are outside everyone else's — and 0,99 butt,
  0,93 edge, 0,87 lap on the plates. The three it does not lead are the grooved butt
  (0,00) and **the two box profiles on a plate** (0,51 and 0,58, against the region
  grower's 0,77 and 0,76). Read its L1 row (§5) before crowning it: its L0
  stage, per-face surfaces with part membership, is the richest oracle in the ladder.
* **The two new box profiles take after their parents.** The mitred tube's row is the box
  on a plate's row to within 0,07 in every cell but the registration's (0,95 against 0,63).
  The box saddle sits beside the pipe saddle for the plane methods and the slicer, but is
  harder for `lit-quadric` (0,71 against 0,91) and easier for the crease detector (0,50
  against 0,32).
""")

md(r"""
### 2.1 The straight-to-curved gap, per method

The same numbers as a dumbbell, holding the joint type fixed: each method's median F1 on
the straight T seam (`T/line`) against the mean of its medians over the seven curved T
families. Same joint, same fillet, same L0 stage — only the seam's curvature changes, so
the length of the line is the price of the mechanism's planarity assumption and nothing
else. (`lit-modelreg` is given the model on every stratum — analytic plates, and since
2026-09-14 the exact D34 meshes for tubes, swept bands and prepared plates — so its line
is the price of *registration* under curvature, not of a planarity assumption.)

**Reading it.** The plane fit loses almost everything to curvature (RANSAC 0,96 → 0,11)
and the crease detector half (0,78 → 0,41); the slicer, given the paper's per-view arcs,
keeps most of it (0,97 → 0,68), the region grower, given the paper's crop, all of it
(0,62 → 0,63: the crop is drawn around the seam and a curved seam has no long straight
rim to over-detect), and of the two surface models the registration does not move
(`lit-modelreg` 0,99 → 0,91) while `lit-quadric` gives up 0,19 (0,99 → 0,80) — all of it
on the three box profiles (0,51–0,71); on the quadric families and the swept path it holds
0,91–0,98. `lit-ppf` loses 0,27 (0,59 → 0,32): the point-pair voter
decides *locally*, and a ring or a saddle is a plane pair over any short run; its
straight score is higher than in September (0,46) because the straight T no longer
contains the angles its orthogonality tolerance rejects (§9). In single view — the
view a robot has — the order is different (§2): the slicer falls to 0,04 or less on every
T stratum, and `lit-quadric` leads all seven curved ones.
""")

code(r"""
curvedT = ["T/circle", "T/ellipse", "T/saddle", "T/rounded_rect", "T/rounded_rect_cut", "T/box_saddle", "T/swept_path"]
straight = T_full.loc["T/line"]; curved = T_full.loc[curvedT].mean()
fig, ax = plt.subplots(figsize=(7.5, 2.9))
for i, m in enumerate(METHODS):
    a, b = straight[m], curved[m]
    ax.scatter([a], [i], color=COLOR[m], s=48, zorder=3)
    if np.isfinite(b):
        ax.plot([a, b], [i, i], color=COLOR[m], linewidth=2)
        ax.scatter([b], [i], facecolor="white", edgecolor=COLOR[m], s=48, zorder=3, linewidth=2)
        ax.text(max(a, b) + 0.02, i, f"{a:.2f} → {b:.2f}", va="center", fontsize=8, color=INK2)
    else:
        ax.text(a + 0.02, i, f"{a:.2f}  (no curved coverage by scope)", va="center", fontsize=8, color=INK2)
ax.set_yticks(range(len(METHODS))); ax.set_yticklabels([SHORT[m] for m in METHODS]); ax.invert_yaxis()
ax.set_xlim(0, 1.25); ax.set_xlabel("median F1, full_exterior, T joint  (filled = straight seam, hollow = mean over the seven curved families)")
ax.set_title("the price of assuming planes — same joint, curved seam", loc="left"); ax.grid(axis="y", visible=False)
plt.tight_layout(); plt.show()
print(pd.DataFrame({"T/line": straight, "curved T (mean of medians)": curved}).round(2).to_string())
""")

md(r"""
## 3. Localization — the literature's own metric

F1 says whether a method found the seam; `rmse_med` says how well it placed it *when it
did*: the RMSE of a matched predicted path against its truth seam, resampled over
arclength (Yi et al. report max RMSE 0,64 mm / ME 1,16 mm on four workpieces against a
hand-taught path whose own error budget is ~0,5 mm, so a correct reimplementation against
constructed truth on a clean cloud should come in **below** 0,64 — matching it exactly
would be evidence of a bug). Cells are over matched seams only; a method that matches
nothing has no localization to report.
""")

code(r"""
L = cov_table("full_exterior", "rmse_med")
fig, ax = plt.subplots(figsize=(8.2, 6.0))
heat(L, "localization · matched-path RMSE (mm) · full_exterior", cmap=SEQ, vmin=0, vmax=6, fmt="{:.1f}", ax=ax, cbar_label="median RMSE (mm), lower is better")
plt.tight_layout(); plt.show()
t_line = scene_level(cov[(cov.condition == "full_exterior")], "rmse_med")
t_line = t_line[t_line.stratum == "T/line"].groupby("method").rmse_med.median()
print("T/line median RMSE (mm):", t_line.round(2).to_dict())
print("\nmedian matched-path RMSE (mm), full_exterior:"); print(L.round(2).to_string())
""")

md(r"""
**Reading it.** On the straight T seam the plane-intersection method sits in its paper's
regime — `lit-ransac` 0,63 mm median RMSE against constructed truth, next to the paper's
0,64 mm against a taught path with its own ~0,5 mm error budget; `lit-ppf` 0,66 mm and
`lit-modelreg` 0,70 mm (the registration residual) are beside it. The crease detector
places the straight T seam at 1,0 mm, the plate seams at 0,5–1,3 mm, most curved seams at
1,1–1,5 mm and the plain ring and the two box profiles on a plate at 2,4–2,8 mm — the crease is a band of
points a few millimetres wide and its fitted curve sits inside that band, which is the
precision cost the F1 column already hinted at. `lit-quadric` 1,5 mm; `lit-pcaslice`
2,1 mm (the per-slice centre of a masked strip). `lit-regiongrow` is the surprise of the
table: 1,8 mm on the straight T but 0,5–0,9 mm on six of the seven curved T families — where
its crop finds the seam, the region boundary is the best-placed curve of any detector.
The RMSE table
therefore separates the mechanisms along a different axis from F1: the plane methods
fail by **not finding** curved seams and place the straight ones they find best (a cell
on a stratum where F1 is zero is the rare matched candidate, not a localization); the
crease detector finds more and places it at about a millimetre.
""")

md(r"""
### 3.2 Which seam? — the D19 triple, and why the numbers are scored against `nominal`

With a root gap the two joint faces do not touch, so "the seam" is a **definition, not a
measurement** (`SCHEMA.md` §1.3). Three candidates exist and they are not the same curve:

| curve | definition | stored? |
|---|---|---|
| **`nominal`** | `Π_A ∩ Π_B` — the intersection of the two *extended* face planes, clipped to where both faces have support; the line the seam would occupy at zero gap | **yes — `seams[].sampled`, and every number in this notebook is scored against it** |
| `root` | the boundary edge of the *terminating* face — the deeper side of the gap (a T-fillet's standing-plate bottom edge) | derived array `_root` |
| `gap_mid` | midpoints of the closest-point pairs between the two faces | derived array `_gapmid` |

`nominal` is stored for three reasons, in order of weight: it is a property of the
*design*, so it does not move when the gap is resampled; it is symmetric under A↔B
relabelling (`root` is not — an asymmetric truth silently encodes part ordering); and it
is continuous as the gap goes to zero, where all three coincide. Another researcher may
prefer `root` (it is where a torch's wire actually lands) or `gap_mid` (it is what the
Phase 5 annotators clicked on butt joints — and they clicked `root` on T-joints). The
dataset does not force the choice: both alternatives ship as arrays, and re-scoring
against either is a one-line change in `ground_truth(curve=...)`. What it does force is
that the choice be *stated*, because the spread between them is O(gap): about one gap for
`root`, half for `gap_mid`, and — once the included angle is sampled (D18) — angle-dependent
(the ratio is 0,96 at acute fillets and 1,26 at obtuse ones), so no formula is published
and the offsets are read off per scene. Grooved butts carry `_grooveroot` instead (D36).
""")

code(r"""
demos = [("T", "36f04739-0002000012"), ("butt", "80c0b152-0002000356"), ("lap", "539cd8ca-0002000096")]
OBJ = ["#86b6ef", "#f0a58a", "#9dbf8e"]
fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
for ax, (jt, sid) in zip(axes, demos):
    d = pathlib.Path(f"../out/bench_phase4/{jt}/{sid}")
    scene = json.loads((d / "scene.json").read_text()); z = np.load(d / "seams.npz"); c = np.load(d / "cloud.npz")
    sm = next(x for x in scene["seams"] if x["weldable"] and x["matches_joint_type"])
    k = sm["sampled"]["array"]; nom, root, gm = z[k], z[f"{k}_root"], z[f"{k}_gapmid"]
    i = len(nom) // 2; m = nom[i]; t = nom[-1] - nom[0]; t /= np.linalg.norm(t)
    e1 = np.cross([0, 0, 1.0], t); e1 /= np.linalg.norm(e1); e2 = np.cross(t, e1)        # the cross-section frame
    xyz, oid = c["xyz"], c["object_id"]
    sel = np.abs((xyz - m) @ t) < 1.0                                                     # a 2 mm slab across the seam
    P, o = xyz[sel], oid[sel]; win = 14.0
    near = (np.abs((P - m) @ e1) < win) & (np.abs((P - m) @ e2) < win)
    for k2, ob in enumerate(np.unique(o[near])):
        q = P[near][o[near] == ob]; ax.scatter((q - m) @ e1, (q - m) @ e2, s=4, color=OBJ[k2 % 3], alpha=0.8, label=f"part {ob}")
    for pt, name, col, mk in ((nom[i], "nominal (stored, scored)", INK, "o"), (root[i], "root", "#d03b3b", "s"), (gm[i], "gap_mid", "#2a78d6", "D")):
        ax.scatter([(pt - m) @ e1], [(pt - m) @ e2], s=80, color=col, marker=mk, zorder=5, edgecolor="white", linewidth=1, label=name)
    ax.set_aspect("equal"); ax.set_xlim(-win, win); ax.set_ylim(-win, win); ax.grid(False)
    ax.set_title(f"{jt} · root gap {scene['fit']['root_gap_mm']:.1f} mm · α {scene['joint']['included_angle_deg']:.0f}°", loc="left")
    ax.set_xlabel("across the seam (mm)"); ax.set_ylabel("up (mm)" if jt == "T" else "")
    ax.legend(fontsize=7, loc="lower left")
fig.suptitle("the three seam definitions on real cross-sections (2 mm slice of the stored cloud, mid-seam) — large-gap scenes chosen so the spread is visible", x=0.01, ha="left", fontsize=10, fontweight="bold")
plt.tight_layout(); plt.show()
""")

code(r"""
# the conversion, corpus-wide: mean |root − nominal| and |gap_mid − nominal| per primary seam of the square-prep plate strata
rows = []
for _, r in FACTS[FACTS.seam_family.isna() & (FACTS.prep == "square")].iterrows():
    d = pathlib.Path(f"../out/bench_phase4/{r.joint_type}/{r.scene_id}")
    scene = json.loads((d / "scene.json").read_text()); z = np.load(d / "seams.npz")
    for sm in scene["seams"]:
        if not (sm["weldable"] and sm["matches_joint_type"]): continue
        k = sm["sampled"]["array"]
        if f"{k}_root" not in z.files: continue
        nom, root, gm = z[k], z[f"{k}_root"], z[f"{k}_gapmid"]
        rows.append(dict(joint_type=r.joint_type, seam_class=sm["seam_class"], gap=scene["fit"]["root_gap_mm"],
                         angle=scene["joint"]["included_angle_deg"],
                         off_root=float(np.linalg.norm(root - nom, axis=1).mean()), off_gm=float(np.linalg.norm(gm - nom, axis=1).mean())))
D19 = pd.DataFrame(rows)
CLS_COL = {"fillet": "#2a78d6", "butt": "#eb6834", "lap_toe": "#1baf7a", "edge": "#eda100"}
fig, axes = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
for ax, col, lab in zip(axes, ("off_root", "off_gm"), ("|root − nominal|", "|gap_mid − nominal|")):
    for cls, g in D19.groupby("seam_class"):
        ax.scatter(g.gap, g[col], s=9, color=CLS_COL[cls], alpha=0.55, label=cls, edgecolor="none")
    gg = np.linspace(0, D19.gap.max(), 50)
    ax.plot(gg, gg if col == "off_root" else gg / 2, color=INK2, linewidth=1, linestyle="--", label="= gap" if col == "off_root" else "= gap / 2")
    ax.axhline(3.0, color="#d03b3b", linewidth=1, linestyle=":", label="F1 tolerance (3 mm)")
    ax.set_xlabel("root gap (mm)"); ax.set_title(lab + " per primary seam", loc="left"); ax.grid(axis="x", visible=False)
axes[0].set_ylabel("mean offset along the seam (mm)"); axes[0].legend(fontsize=7.5, loc="upper left")
plt.tight_layout(); plt.show()
tbl = D19.groupby("seam_class").agg(seams=("gap", "size"), gap_med=("gap", "median"), root_med=("off_root", "median"), root_max=("off_root", "max"),
                                    gapmid_med=("off_gm", "median"), root_over_1mm=("off_root", lambda x: (x > 1).mean()), root_over_3mm=("off_root", lambda x: (x > 3).mean())).round(2)
print(tbl.to_string())
fil = D19[D19.seam_class == "fillet"]
print("\nfillet root offset / gap, by included angle:", fil.assign(b=pd.cut(fil.angle, [59, 80, 100, 121])).groupby("b", observed=True).apply(lambda x: (x.off_root / x.gap).median()).round(2).to_dict())
""")

md(r"""
**What the choice costs, in the numbers above.** A method that returns the *root* line
on a scene with a 1 mm gap is charged ~1 mm of lateral error against `nominal` — inside
the 3 mm F1 tolerance, so the coverage table is insensitive to the choice, but visible
in the RMSE column at the 0,6–1 mm level (the median root offset is 0,8–1,2 mm per seam class). And it is not a corner case: the root offset exceeds
the 3 mm tolerance for **23% of butt centrelines, 15% of fillets and 6–7% of lap/edge
seams** (median root offset ≈ one gap, maximum 7 mm), and on those seams the choice of
curve flips a match. Two consequences for the paper: (1) state the curve in every table
caption (this notebook: `nominal`, always); (2) when comparing to a published number,
convert — the literature's hand-taught paths are `root`-like on fillets and
`gap_mid`-like on butts, which is exactly what the Phase 5 annotators reproduced. The
figure above is the visual to put next to that sentence.
""")

md(r"""
## 4. Repeatability — what a seed is worth

`lit-ransac` is the one randomised method. The box plots the advisor asked for: per scene,
the spread of F1 over 30 RANSAC seeds, grouped by joint type. The deterministic six are
included as a *measurement*: their max spread over the verify seeds must be exactly zero.
""")

code(r"""
r = cov[(cov.condition == "full_exterior") & (cov.method == "lit-ransac")]
sp = r.groupby(["joint_type", "scene_id"]).f1.agg(["min", "median", "max"]); sp["spread"] = sp["max"] - sp["min"]
fig, axes = plt.subplots(1, 2, figsize=(11, 3.2), gridspec_kw={"width_ratios": [1.4, 1]})
ax = axes[0]
data = [sp.loc[jt, "spread"].values for jt in ORDER_JT]
bp = ax.boxplot(data, tick_labels=ORDER_JT, widths=0.5, patch_artist=True, showfliers=True,
                flierprops=dict(marker="o", markersize=3, markerfacecolor=COLOR["lit-ransac"], markeredgecolor="none", alpha=0.5))
for b in bp["boxes"]: b.set(facecolor="#cde2fb", edgecolor=COLOR["lit-ransac"], linewidth=1.2)
for k in ("whiskers", "caps", "medians"):
    for l in bp[k]: l.set(color=COLOR["lit-ransac"], linewidth=1.2)
ax.set_ylabel("F1 spread over 30 seeds (max − min), per scene"); ax.set_title("lit-ransac · one scene, thirty answers", loc="left"); ax.grid(axis="x", visible=False)
ax = axes[1]
det = cov[(cov.condition == "full_exterior") & (cov.method != "lit-ransac")]
mx = det.groupby(["method", "scene_id"]).f1.agg(lambda x: x.max() - x.min()).groupby("method").max().reindex([m for m in METHODS if m != "lit-ransac"])
ax.barh([SHORT[m] for m in mx.index], mx.values, color=[COLOR[m] for m in mx.index], height=0.55)
ax.set_xlim(0, 0.05); ax.set_xlabel("max F1 spread over verify seeds (must be 0)"); ax.set_title("the deterministic six · measured zero spread", loc="left"); ax.grid(axis="y", visible=False); ax.invert_yaxis()
plt.tight_layout(); plt.show()
print("lit-ransac: fraction of scenes with spread > 0,25:", (sp.spread > 0.25).groupby(level="joint_type").mean().round(2).to_dict())
print("deterministic max spread:", mx.round(4).to_dict())
sps = r.groupby(["stratum", "scene_id"]).f1.agg(lambda x: x.max() - x.min())
print("lit-ransac, share of scenes with spread > 0,25 per stratum:", (sps > 0.25).groupby(level="stratum").mean().reindex(ORDER_STRATA).round(2).to_dict())
""")

md(r"""
**Reading it.** A single-draw number for `lit-ransac` is not a measurement: on a sizeable
share of scenes — 35% of the T scenes, 44% of the butts, 45% of the laps, 58% of the edge
joints, 82% of the corners — the same cloud gives F1 values more than 0,25 apart depending on
the RANSAC seed alone. The share is zero only where the method returns nothing at all
(the circle and the cut pipe); the swept stiffener (83%) and the box saddle (72%) are as
seed-dependent as the corner. The edge joint is new in this list: on 1–2 mm sheet it had
no spread because it had no candidates, and on 1–12 mm plate it finds planes on some
seeds. Every `lit-ransac` cell in this notebook is therefore a median
over seeds *per scene*, and the paper's box plot should be this figure. The six
deterministic methods show exactly zero spread — a property the generator can measure
and the field does not report.
""")

md(r"""
## 5. The oracle ladder — what each paper's unpublished stage is worth

Each method's L0 run receives its own coarse stage (a segmentation network in the
original paper) as an oracle from truth; L1 withholds it and changes nothing else. The
delta is the price of the stage the paper did not release. `lit-ppf` additionally has an
exact-normals rung (the generator's analytic normals in place of estimated ones), and
`lit-modelreg` has its two published arms (`dense` target features; `global` init outside
the roughly-positioned envelope).
""")

code(r"""
l0 = scene_level(cov[cov.condition == "full_exterior"], "f1").rename(columns={"f1": "L0"})
l1 = scene_level(DF[DF.chunk.str.startswith("l1_")], "f1").rename(columns={"f1": "L1"})
lad = l0.merge(l1, on=["method", "stratum", "joint_type", "scene_id"])
tbl = lad.groupby(["method", "joint_type"])[["L0", "L1"]].median().unstack("joint_type")
d = (tbl["L1"] - tbl["L0"])[ORDER_JT].reindex([m for m in METHODS if m != "lit-modelreg"])
fig, ax = plt.subplots(figsize=(7.5, 3.2))
heat(d, "L1 − L0 · median F1 change when the paper's coarse stage is withheld", cmap=DIV, vmin=-0.6, vmax=0.6, fmt="{:+.2f}", ax=ax, cbar_label="ΔF1 (blue = better without the oracle)")
plt.tight_layout(); plt.show()
print("L0 / L1 medians by joint type:"); print(tbl.round(2).to_string())
print("\npooled over all scenes (median):"); print(lad.groupby("method")[["L0", "L1"]].median().round(2).T.to_string())
print("\nL1 median F1 per stratum:"); print(lad.groupby(["stratum", "method"]).L1.median().unstack("method").reindex(ORDER_STRATA).round(2).to_string())
ppf_ex = scene_level(DF[DF.chunk == "ppf_exact_normals_full_exterior"], "f1").groupby("joint_type").f1.median()
ppf_l0 = l0[l0.method == "lit-ppf"].groupby("joint_type").L0.median()
print("\nlit-ppf exact-normals rung (ΔF1 vs estimated normals):", (ppf_ex - ppf_l0).reindex(ORDER_JT).round(2).to_dict())
mr = {c: scene_level(DF[DF.chunk == c], "f1").groupby("joint_type").f1.median().reindex(ORDER_JT).round(2).to_dict()
      for c in ("modelreg_dense_features", "modelreg_global_init")}
for c in ("quadric_distance_full_exterior", "quadric_distance_single"):
    if (DF.chunk == c).any():
        q = scene_level(DF[DF.chunk == c], "f1").groupby("stratum").f1.median().reindex(ORDER_STRATA)
        q0 = scene_level(cov[(cov.method == "lit-quadric") & (cov.condition == c.split("_", 2)[2])], "f1").groupby("stratum").f1.median().reindex(ORDER_STRATA)
        print(f"\nlit-quadric AS PUBLISHED ({c}) vs chain, median F1 per stratum:"); print(pd.DataFrame({"distance": q, "chain": q0}).round(2).to_string())
print("lit-modelreg L0 (oracle features, near init):", l0[l0.method == "lit-modelreg"].groupby("joint_type").L0.median().reindex(ORDER_JT).round(2).to_dict())
for k, v in mr.items(): print(f"lit-modelreg {k}:", v)
""")

md(r"""
**Reading it.** The steepest drop belongs to the leader: **`lit-quadric` goes from a
pooled 0,82 to 0,00 without its surfaces**, and so does the slicer (0,62 → 0,00) and,
nearly, the region grower (0,58 → 0,10) — the three broadest methods are the three whose
coarse stage carries the most; on thin
plates the grown regions merge through the thickness, and a wrong surface partition yields
wrong pairs and no seams. The mechanism is exact given the welding surfaces, and finding the
welding surfaces is the entire problem. The same story holds, at lower altitude, for the
crease detector: **`lit-lobb` goes from 0,38 to 0,03 without its masks** — the K-Net segmentation in the original paper is what confines
the crease detector to the parts, and without it every crease in the scene (plate edges,
the bore, the outline corners) is a seam. That matters for how the paper frames any
improvement: a modification that helps lobb at L0 must be checked at L1, or it may be
inheriting the oracle's work. `lit-ransac` is the one method whose pooled median goes *up*
at L1 (0,00 → 0,12): it loses a third on the straight T (0,96 → 0,64) and gains 0,18–0,25
on the rings and box profiles on a plate, where its L0 band — which excludes the fixture
and off-class regions but also confines it to a 40 mm corridor — left it nothing to
intersect; the region grower does the same on the corner (0,51 → 0,55). On the classes
where they fail anyway the
corridor was the more binding constraint. `lit-ppf`'s exact-normals rung prices normal
estimation on its own, and the price is its butt failure: with the
generator's analytic normals its butt F1 rises by 0,49 — the mechanism
is sound, the estimated normals on a coplanar pair are not. In September the same rung
was worth 0,42 on the edge joint; on 1–12 mm plate it is worth 0,04, so that part was a
property of 1–2 mm sheet. `lit-modelreg`'s
`dense` arm (raw surfaces as target features) is where its registration slides along the
seam — butt 0,98 → 0,15 — and the `global` arm (init outside the roughly-positioned
envelope) is where near-symmetric assemblies register onto their mirror image (butt 0,77,
lap 0,57, edge 0,48).
""")

md(r"""
## 6. Sensor noise — the axis the literature evaluates without

`noise_scale` multiplies the derived stereo σ_z (0 = clean, 1 = the stored profile,
2 = twice it), realised on the single view — noise on a cloud no sensor returns would be
a condition without an interpretation. Small multiples per sensor profile (`d435i`,
`stereo_good`, `stereo_poor` differ in baseline/focal/subpixel), one line per method,
the crease detector in colour.
""")

code(r"""
n0 = cov[cov.condition == "single"].assign(ns=0.0)
nn = DF[DF.chunk.str.startswith("noise")].assign(ns=lambda d: d.noise_scale)
N = pd.concat([n0, nn]); N = N[N.method != "lit-modelreg"]
fig, axes = plt.subplots(1, 3, figsize=(12, 3.2), sharey=True)
for ax, prof in zip(axes, ["d435i", "stereo_good", "stereo_poor"]):
    sub = N[N.sensor_profile == prof]
    g = sub.groupby(["method", "ns", "scene_id"]).f1.median().groupby(["method", "ns"]).median().unstack("ns")
    for m in METHODS:
        if m not in g.index: continue
        emph = m == "lit-lobb"
        ax.plot(g.columns, g.loc[m], marker="o", markersize=5, linewidth=2 if emph else 1.4,
                color=COLOR[m] if emph else GRAY, zorder=3 if emph else 2, label=SHORT[m])
        ax.text(g.columns[-1] + 0.05, g.loc[m].iloc[-1], SHORT[m], fontsize=7.5, va="center", color=COLOR[m] if emph else INK2)
    ax.set_title(prof, loc="left"); ax.set_xticks([0, 1, 2]); ax.set_xticklabels(["clean", "1×σ", "2×σ"]); ax.set_xlim(-0.15, 2.6); ax.grid(axis="x", visible=False)
axes[0].set_ylabel("median F1, single view")
fig.suptitle("F1 against sensor noise — the crease detector holds, the plane methods die", x=0.01, ha="left", fontsize=10.5, fontweight="bold")
plt.tight_layout(); plt.show()
g = N.groupby(["method", "ns", "scene_id"]).f1.median().groupby(["method", "ns"]).median().unstack("ns")
print("all profiles pooled:"); print(g.round(2).to_string())
for prof in ["d435i", "stereo_good", "stereo_poor"]:
    gp = N[N.sensor_profile == prof].groupby(["method", "ns", "scene_id"]).f1.median().groupby(["method", "ns"]).median().unstack("ns")
    print(f"\n{prof}:"); print(gp.round(2).to_string())
""")

md(r"""
**Reading it.** `lit-quadric` loses a quarter at the stored profile and nothing more at
twice it (0,60 → 0,44 → 0,49 pooled; `stereo_good` 0,64 → 0,48 → 0,56, `d435i`
0,59 → 0,42 → 0,49): a
least-squares surface fit over thousands of points averages the sensor noise out, and the
intersection inherits the averaged surfaces. Of the six detectors it is still the best at
every noise level on every profile. The crease detector and the region grower do
not degrade at all (`lit-lobb` 0,24 → 0,27 → 0,31, `lit-regiongrow` 0,09 → 0,18 → 0,21
pooled): the model's grazing-incidence dropout removes the rim points that feed their
phantom creases, so the noise arm is, for them, a mild cleaning step — a sensor-model
property worth stating, not a robustness claim. The plane
methods go to zero at the stored profile on `d435i` and `stereo_poor` (pooled: RANSAC
0,24 → 0,02 → 0,00, PPF 0,32 → 0,04 → 0,00) and keep about half on `stereo_good`
(0,28 → 0,17, 0,34 → 0,14): RANSAC's inlier threshold and PPF's normal estimation are both tuned for
CAD-clean clouds, and the derived σ_z of a real stereo sensor at these standoffs is
already outside their operating window. This is a table the literature could not produce
— its clouds are either CAD or a single physical sensor — and it is the argument for the
sensor axis being a first-class benchmark dimension (D16).
""")

md(r"""
## 7. Task 2 — the Most Probable Seam

Single view, one answer: which seam is the one a coarse-positioned torch is at? The label
is `mps_rule-0.1` — argmax of *visible* arclength over weldable seams, ties broken by
fold — a **geometric proxy**, a convention over exact geometry (confirmed by the advisor
as the intended scope; it does not claim to identify the load-bearing seam, which no
single view can). Selection: did the MPS seam receive a prediction at all (one-to-one
matching over the weldable truth set)? Localization: the matched pair's path error. On
closed rings every reported metric is distance-based and rotation-invariant, and the one
endpoint quantity is NaN by rule (D39).

Two methods sit at 100% selection for a reason that is not skill: `lit-pcaslice` receives
one mask *per seam instance* and `lit-modelreg` transfers every seam from the model, so
both trivially cover the MPS — read their localization, not their match rate.
""")

code(r"""
t2 = DF[DF.chunk.str.startswith("task2")].copy()
t2["mps_matched"] = t2.mps_matched.astype(str).str.lower() == "true"
t2["mps_null"] = t2.mps_null.astype(str).str.lower() == "true"
t2 = t2[~t2.mps_null]
sel = t2.groupby(["method", "joint_type", "scene_id"]).mps_matched.mean().groupby(["method", "joint_type"]).mean().unstack("joint_type")[ORDER_JT].reindex(METHODS)
loc = t2[t2.mps_matched].groupby(["method", "joint_type", "scene_id"]).rmse.median().groupby(["method", "joint_type"]).median().unstack("joint_type")[ORDER_JT].reindex(METHODS)
fig, axes = plt.subplots(1, 2, figsize=(12.5, 3.4))
heat(sel.T, "Task 2 · selection: MPS seam matched (rate)", ax=axes[0], cbar_label="match rate")
heat(loc.T, "Task 2 · localization on the matched MPS seam (mm)", cmap=SEQ, vmin=0, vmax=8, fmt="{:.1f}", ax=axes[1], cbar_label="median RMSE (mm)")
plt.tight_layout(); plt.show()
print("selection rate:"); print(sel.round(2).to_string()); print("\nlocalization RMSE (mm) on matched:"); print(loc.round(1).to_string())
print("\nselection rate per stratum:"); print(t2.groupby(["method", "stratum", "scene_id"]).mps_matched.mean().groupby(["method", "stratum"]).mean().unstack("method").reindex(ORDER_STRATA)[METHODS].round(2).to_string())
print("\nclosed-ring rows with a finite end_error (must be 0):", int(np.isfinite(t2[t2.mps_closed.astype(str).str.lower() == "true"].end_error_mm).sum()))
""")

md(r"""
### 7.1 The MPS margin — how much of a choice the single view leaves

`mps_margin` is the runner-up's visible arclength over the winner's: 0 means only one seam
is visible at all (the degenerate regime, where MPS reduces to "the seam you can see"),
values inside (0, 1) mean the argmax is a genuine choice. The distribution is a property of
the class geometry, not of any method — and three classes are structurally pinned:
**T → 0** (complementary fillet lobes: one visible at a time), **corner → ~1** (the inside
fillet and the outside corner are the same physical line), **saddle → 0** (a single
weldable seam once the bore is confined). The `approach_cone` camera regime (6c(b))
raises the graded share on the classes where geometry permits; this corpus was generated
under `uniform_sphere`, so what is shown is the unassisted distribution. The figure shows
the pinning directly: `T/saddle`, `T/box_saddle` and `butt/arc_butt` have no graded scene
at all and `T/line` and the two box profiles on a plate almost none (0,03–0,07);
`corner/line` and both straight butt strata sit at ~1 (two seams of equal
visible length — the corner's inside and outside lines, the butt's two coplanar
centrelines); and only the open-faced rings (circle, ellipse), the swept stiffener and
the edge/lap strata spread across (0, 1).
""")

code(r"""
mm = t2.drop_duplicates("scene_id")[["scene_id", "stratum", "joint_type", "mps_margin", "mps_class"]]
fig, ax = plt.subplots(figsize=(11.5, 3.4))
xs = [mm[mm.stratum == s].mps_margin.dropna().values for s in ORDER_STRATA]
bp = ax.boxplot(xs, tick_labels=[s.split("/")[1].replace("rounded_rect", "rounded\nrect").replace("_cut", "\ncut").replace("box_", "box\n").replace("line_", "line\n").replace("swept_", "swept\n").replace("arc_", "arc\n")
                                 for s in ORDER_STRATA], widths=0.55, patch_artist=True, showfliers=False)
for b, s in zip(bp["boxes"], ORDER_STRATA): b.set(facecolor="#cde2fb", edgecolor="#2a78d6", linewidth=1.1)
for k in ("whiskers", "caps", "medians"):
    for l in bp[k]: l.set(color="#2a78d6", linewidth=1.1)
for i, s in enumerate(ORDER_STRATA):
    v = mm[mm.stratum == s].mps_margin.dropna().values
    ax.scatter(np.random.default_rng(0).normal(i + 1, 0.06, len(v)), v, s=6, color="#1c5cab", alpha=0.35, zorder=3)
ax.set_ylabel("MPS margin (runner-up / winner)"); ax.set_title("how much of a choice the single view leaves, per stratum", loc="left"); ax.grid(axis="x", visible=False)
jts = [s.split("/")[0] for s in ORDER_STRATA]
for jt in ORDER_JT:                                   # the joint type under each group of strata
    ii = [i + 1 for i, j in enumerate(jts) if j == jt]
    ax.text(np.mean(ii), -0.36, jt, transform=ax.get_xaxis_transform(), ha="center", fontsize=8, color=INK2)
    if ii[-1] < len(jts): ax.axvline(ii[-1] + 0.5, color="#c9c8c3", linewidth=0.8)
plt.tight_layout(); plt.show()
print("share of scenes with a graded margin (0 < m < 1):")
print(mm.groupby("stratum").mps_margin.apply(lambda x: ((x > 0) & (x < 1)).mean()).reindex(ORDER_STRATA).round(2).to_string())
print("\nMPS class by joint type (which seam class the rule names):")
print(pd.crosstab(mm.joint_type, mm.mps_class).reindex(ORDER_JT).to_string())
""")

md(r"""
**Reading it.** `lit-quadric` localizes the MPS seam at 1,2–1,6 mm on every class with the
paper's measured points, while its selection is mid-pack (0,25 corner to 0,94 T): it finds
the seam it finds and misses the rest outright. `lit-lobb` localizes best where it
selects (0,6–1,1 mm) but selects poorly on the gapped classes (0,30 corner, 0,29 butt: the
faithful window cannot cross the root gap, §9), and on the edge joint its selection fell
with the regeneration (0,80 → 0,52: on 1–12 mm plate the edge joint carries the same
gaps); the region grower selects broadly (0,57–0,83)
at 0,5–6,2 mm;
`lit-ransac` is the precision specialist — exact where its planes exist (corner 0,0 mm,
T 0,8 mm), matched 0,36–0,85 of the time; `lit-ppf` selects the T seam as often as
`lit-quadric` does (0,94) and places it at 5,6 mm. **Corner is the selection trap**
(lobb 0,30, quadric 0,25): the rule breaks the inside-fillet/outside-corner tie by fold, which no
detector knows. Per stratum the two new box profiles are among the easiest selections of
the corpus (0,93–1,00 for every detector but the region grower): one closed seam, and it
is the one in view. The MPS crosstab is a result in itself: butt names an off-class `lap_toe`
(the thickness step) in 20 of 180 scenes — D25's "weldable, not primary" doing real work.
""")

md(r"""
## 8. The fixture — D12, paired twins

The same 40 scenes (8 per joint type, straight plate strata) generated twice, once with
the workpieces resting on a fixture plate, matched on `twin_key` (bit-identical workpiece
geometry and seam truth). Paired ΔF1 per method; the plan's prediction was phantom
plane-pair candidates from `lit-ransac`/`lit-ppf` along every part-fixture contact.
""")

code(r"""
fx = DF[DF.chunk.str.startswith("fixture")].copy()
# fixture-arm scenes are not in facts.csv: twin keys from the twin corpus index
tk = {}
for jt in ORDER_JT:
    for ln in pathlib.Path(f"../out/bench_phase4_fx/{jt}/index.jsonl").read_text().splitlines():
        r = json.loads(ln)
        if r.get("emitted"): tk[r["scene_id"]] = r["twin_key"]
fx["twin_key"] = fx.twin_key.fillna(fx.scene_id.map(tk))
fx["joint_type"] = fx.joint_type.fillna(fx.scene_id.map(lambda s: None))
g = fx.groupby(["method", "fixture", "twin_key"]).agg(f1=("f1", "median"), prec=("precision", "median"), n=("n_pred_seams", "median")).reset_index()
p = g.pivot_table(index=["method", "twin_key"], columns="fixture", values=["f1", "prec", "n"])
d = pd.DataFrame({"dF1": p[("f1", True)] - p[("f1", False)], "dPrec": p[("prec", True)] - p[("prec", False)], "dN": p[("n", True)] - p[("n", False)]}).dropna().reset_index()
jt_of = fx.drop_duplicates("twin_key").set_index("twin_key").joint_type
d["joint_type"] = d.twin_key.map(jt_of)
fig, axes = plt.subplots(1, 2, figsize=(11.5, 3.3), gridspec_kw={"width_ratios": [1.3, 1]})
ax = axes[0]
xs = [d[d.method == m].dF1.values for m in METHODS]
bp = ax.boxplot(xs, tick_labels=[SHORT[m] for m in METHODS], widths=0.5, patch_artist=True, showfliers=True,
                flierprops=dict(marker="o", markersize=3, markerfacecolor=GRAY, markeredgecolor="none"))
for b, m in zip(bp["boxes"], METHODS): b.set(facecolor="white", edgecolor=COLOR[m], linewidth=1.4)
for k in ("whiskers", "caps"):
    for l, m in zip(bp[k], [m for m in METHODS for _ in (0, 1)]): l.set(color=COLOR[m], linewidth=1.2)
for l, m in zip(bp["medians"], METHODS): l.set(color=COLOR[m], linewidth=2)
ax.axhline(0, color=INK2, linewidth=0.8); ax.set_ylabel("paired ΔF1 (fixture on − off)"); ax.set_title("the fixture price, per twin pair", loc="left"); ax.grid(axis="x", visible=False)
ax = axes[1]
dn = d.groupby("method").dN.median().reindex(METHODS)
ax.barh([SHORT[m] for m in METHODS], dn.values, color=[COLOR[m] for m in METHODS], height=0.55); ax.invert_yaxis()
ax.set_xlabel("median extra predicted seams with the fixture on"); ax.set_title("what the fixture adds to the output", loc="left"); ax.grid(axis="y", visible=False)
plt.tight_layout(); plt.show()
print(d.groupby("method").agg(pairs=("dF1", "size"), dF1_med=("dF1", "median"), dPrec_med=("dPrec", "median"), extra_seams=("dN", "median")).reindex(METHODS).round(2).to_string())
print("\nmedian ΔF1 by joint type:"); print(d.pivot_table(index="joint_type", columns="method", values="dF1", aggfunc="median").reindex(ORDER_JT)[METHODS].round(2).to_string())
# the twin yield: how many of each stratum's 60 seeds survive with the fixture on, and why the others do not
yl = []
for jt in ORDER_JT:
    for ln in pathlib.Path(f"../out/bench_phase4_fx/{jt}/index.jsonl").read_text().splitlines():
        r = json.loads(ln); yl.append(dict(stratum=f"{jt}/{r.get('source')}", outcome="twin" if r.get("emitted") and "completed" not in r else str(r.get("reason") or r["completed"]["first_draw"])))
print("\ntwin yield per stratum, first draw (the others were completed on 2026-12-22, camera, side or pose drawn again):"); print(pd.crosstab(pd.DataFrame(yl).stratum, pd.DataFrame(yl).outcome).to_string())
""")

md(r"""
**Reading it.** The prediction was wrong in direction, and the measurement says why: the
plane methods' L0 band oracle excludes the fixture region, so they hardly see the contact
(Δ = 0,00 for RANSAC and −0,01 for PPF over the 40 pairs; −0,09 and −0,17 for RANSAC on T
and corner). The price lands on the crease detector — **`lit-lobb` returns a median 24 extra
seams with the fixture on** (its ΔF1 is 0,00 only because at the faithful window it returns
nothing on the gapped twins in either arm), the region grower loses 0,15 (8 extra seams)
— and, on the lap and the edge joint, on the slicer (`lit-pcaslice` −0,23 and −0,16: fixture
points inside its per-instance
band drag the slice centres; over all pairs −0,05). `lit-modelreg` is unmoved. And the
**largest price of all seven is `lit-quadric`'s, ΔF1
−0,35 (precision −0,54)**: its L0 part membership counts the fixture as a part, so every plate-face ×
fixture-face pair with a contact band becomes a "seam" along the table — the paper's
two-part world has no fixture, and the mechanism has no notion that a seam lies between
*workpieces* (D13, the rule the generator applies to its own candidates). The twin yield
is itself a D12 result: on the first draw 281 of the 360 plate seeds keep a twin (all 480
curved ones do; the other 79 were completed on 2026-12-22 by drawing the camera, the side up or
the pose again, so the twin corpus now has all 840, and the 40 pairs scored here are the ones
chosen before that);
the fixture arm loses seeds by occluding the last visible seam (corner worst at 36 of 60,
lap and square butt 40 of 60) and
the butts lose 13 to a contact under the root closing the joint.
""")

md(r"""
## 9. Covariates — what the crease detector and the plane baseline are sensitive to

The nine "first results" plots the plan asked for, condensed to the ones that carry a
finding for the crease detector (in colour, with the plane baseline): thickness, root gap, sampling density,
camera elevation and occlusion (single view), and the ISO 17659 T-joint / angle-joint
split. Binned medians over scenes; straight strata only, so the family effect is not
confounded with the covariate.
""")

code(r"""
s = scene_level(cov[cov.condition == "full_exterior"], "f1").merge(FACTS[["scene_id", "t_min_mm", "root_gap_mm", "density_per_mm2"]], on="scene_id")
s = s[s.stratum.isin(STRAIGHT)]
ss = scene_level(cov[cov.condition == "single"], "f1").merge(FACTS[["scene_id", "elevation_deg", "mean_occluded_fraction"]], on="scene_id")
ss = ss[ss.stratum.isin(STRAIGHT)]
panels = [(s, "t_min_mm", "member gauge t (mm)", [0, 2, 4, 6, 8, 12, 20]), (s, "root_gap_mm", "root gap (mm)", [0, 0.25, 0.5, 1, 2, 4]),
          (s, "density_per_mm2", "sampling density (pts/mm²)", [0, 0.5, 1, 2, 4, 8]), (ss, "elevation_deg", "camera elevation (°), single view", [0, 20, 40, 60, 80, 90]),
          (ss, "mean_occluded_fraction", "occluded fraction (primary seams), single view", [0, 0.1, 0.25, 0.5, 0.75, 1.0])]
fig, axes = plt.subplots(1, 5, figsize=(15, 2.9), sharey=True)
for ax, (dd, col, lab, bins) in zip(axes, panels):
    dd = dd.copy(); dd["bin"] = pd.cut(dd[col], bins=bins)
    for m in METHODS:
        if m == "lit-modelreg": continue
        g = dd[dd.method == m].groupby("bin", observed=True).f1.median()
        emph = m in ("lit-lobb", "lit-ransac")
        ax.plot(range(len(g)), g.values, marker="o", markersize=4, linewidth=2 if emph else 1.2, color=COLOR[m] if emph else GRAY, label=SHORT[m], zorder=3 if emph else 2)
    ax.set_xticks(range(len(g))); ax.set_xticklabels([f"{iv.left:g}–{iv.right:g}" for iv in g.index], rotation=45, fontsize=7.5)
    ax.set_title(lab, loc="left", fontsize=9); ax.grid(axis="x", visible=False)
axes[0].set_ylabel("median F1 (straight strata)")
fig.legend(*axes[0].get_legend_handles_labels(), ncol=6, fontsize=8, loc="lower center", bbox_to_anchor=(0.5, -0.08))
plt.tight_layout(); plt.show()

# the same panels read per stratum: which pooled effect is a stratum reappearing, and which is not
GAPS = [0, 0.25, 0.5, 1, 2, 4]
sg = s.assign(gap=pd.cut(s.root_gap_mm, GAPS))
print("scenes per straight stratum and root-gap bin (mm):"); print(sg[sg.method == "lit-lobb"].groupby(["stratum", "gap"], observed=True).size().unstack("gap").fillna(0).astype(int).to_string())
for m in ("lit-lobb", "lit-quadric"):
    print(f"\n{m}: median F1 per straight stratum and root-gap bin, full_exterior"); print(sg[sg.method == m].groupby(["stratum", "gap"], observed=True).f1.median().unstack("gap").round(2).to_string())
lb = sg[sg.method == "lit-lobb"]
print("\nlit-lobb over the straight strata, gap up to 1 mm / above:", lb.groupby(lb.root_gap_mm > 1).f1.agg(["size", "median"]).round(2).rename(index={False: "up to 1 mm", True: "above 1 mm"}).to_dict("index"))
print("median root gap (mm) per gauge bin:", {str(k): round(v, 2) for k, v in lb.groupby(pd.cut(lb.t_min_mm, [0, 2, 4, 6, 8, 12, 20]), observed=True).root_gap_mm.median().items()})
print("lit-lobb, median F1 per gap bin and density bin (pts/mm²):"); print(lb.groupby(["gap", pd.cut(lb.density_per_mm2, [0, 0.5, 1, 2, 4])], observed=True).f1.median().unstack().round(2).to_string())
print("scenes per straight stratum and elevation bin, single view:"); print(ss[ss.method == "lit-lobb"].groupby(["stratum", pd.cut(ss[ss.method == "lit-lobb"].elevation_deg, [0, 20, 40, 60, 80, 90])], observed=True).size().unstack().fillna(0).astype(int).to_string())
print()

ang = scene_level(cov[(cov.condition == "full_exterior") & (cov.joint_type == "T")], "f1").merge(FACTS[["scene_id", "angled", "family"]], on="scene_id")
tbl = ang[ang.family == "line"].groupby(["method", "angled"]).f1.median().unstack("angled").rename(columns={False: "T-joint (3.10)", True: "angle joint (3.12)"}).reindex(METHODS)
print("T/line: T-joint vs angle joint (ISO 17659), median F1 full_exterior"); print(tbl.round(2).to_string())
angc = ang[ang.family != "line"].groupby(["method", "angled"]).f1.median().unstack("angled").rename(columns={False: "T-joint (3.10)", True: "angle joint (3.12)"}).reindex(METHODS)
print("\nT curved families: T-joint vs angle joint"); print(angc.round(2).to_string())
# the straight T by included angle: where each drop of the split comes from
tl = FACTS[FACTS.stratum == "T/line"][["scene_id", "angled", "included_angle_deg", "root_gap_mm"]]
print("\nT/line included angle per ISO 17659 term:", tl.groupby("angled").included_angle_deg.agg(["size", "min", "max"]).round(1).rename(index={False: "T-joint", True: "angle joint"}).to_dict("index"))
ABINS = [69, 75, 80, 85, 95, 101]
pa = {c: scene_level(DF[DF.chunk == c], "f1").merge(tl, on="scene_id").assign(b=lambda x: pd.cut(x.included_angle_deg, ABINS)).groupby("b", observed=True).f1.median()
      for c in ("coverage_lit-ppf_full_exterior", "ppf_tol30_full_exterior")}
print("lit-ppf on T/line per included-angle bin (°): 15° orthogonality tolerance against the 30° rung"); print(pd.DataFrame(pa).assign(scenes=tl.groupby(pd.cut(tl.included_angle_deg, ABINS), observed=True).size()).round(2).to_string())
for m in ("lit-lobb", "lit-regiongrow"):
    x = ang[(ang.family == "line") & (ang.method == m)].merge(tl[["scene_id", "root_gap_mm"]], on="scene_id")
    print(f"{m} on T/line, median F1 by term and gap:", {("angle joint" if a else "T-joint") + (", gap > 1 mm" if g else ", gap ≤ 1 mm"): (round(float(v.f1.median()), 2), len(v)) for (a, g), v in x.groupby([x.angled, x.root_gap_mm > 1])})
""")

md(r"""
**Reading it — with the confound named first.** Over the straight strata the covariate
bins are not independent of the stratum: the thickest bin (12–20 mm) is the grooved butt
alone, the largest root gaps (2–4 mm, the ISO 9692-1 row gaps) are grooved butts in 47 of
113 scenes, and the high-occlusion bins are lap and edge. (The edge joint is no longer the
thinnest bin: since the regeneration it spans the same 1–12 mm as the other plates.) The
pooled panels are a first look; every claim below was checked per stratum, and the
tables under the figure are those checks.

* **The root gap is the crease detector's cliff.** Pooled, `lit-lobb` holds 0,77–0,78 up
  to a gap of 1 mm and 0,00 above it, and this is not a stratum reappearing: in *every*
  straight stratum it scores 0,55–1,00 below 1 mm and 0,00 at 2–4 mm, and at 1–2 mm only
  the T (0,71) and the edge joint (0,29) are left. 204 of the 360 straight scenes have a
  gap above 1 mm, and its median over them is 0,00. The faithful window is 1,5 point
  spacings; a gap wider than the window leaves two rims and no crease. This one effect is
  behind its two zero medians in §2 (on corners with a gap up to 0,25 mm it scores 1,00;
  every grooved butt has a gap above 1 mm), its poor Task-2 selection on corner and butt
  (§7), and the drop in the gauge panel after 4 mm — the median gap is 0,24 mm in the
  thinnest gauge bin and 1,3–1,7 mm from 4 to 12 mm. The earlier reading with a 3 mm ball
  crosses the gap (`lobb_flat_3mm` rung: corner 1,00, butt 0,60) and pays on the curved
  strata.
* **`lit-quadric` has the same cliff one bin later**: 0,79–1,00 through 2 mm in every
  square-prepared stratum, and at 2–4 mm 0,64 on the T, 0,31 on the edge joint and 0,00
  on corner, butt and lap — consistent with the contact band its face pairing uses.
* **Sampling density is not a finding.** The pooled crease-detector curve (0,00 below
  2 pts/mm², 0,41 above) is the gap again: at a fixed gap bin up to 1 mm it scores
  0,59–0,88 at every density above 0,5 pts/mm², and the bin below that holds 19 scenes in
  all. The September text read a monotone gain here; per gap bin there is none.
* **The single-view panels carry no trend that survives the split.** The extreme
  elevation bins hold 2 to 8 scenes per stratum, and the pooled curves are the stratum
  mix: the plane-intersection method's hump between 20° and 80° is its T and corner
  scenes diluted by its zeros on butt, lap and edge (its T/line 0,96 is in §2).

**The ISO 17659 split, after the regeneration.** With the straight T drawn at 70–100° its
angle joints are the 21 scenes between 71° and 79°; the T-joints run from 80° to 99°. The
slicer, the registration and `lit-quadric` do not notice (≥ 0,95 on both sides) and
neither does RANSAC (0,94 → 1,00). **`lit-ppf` loses 0,13 (0,63 → 0,50), and the angle
bins say exactly where: 0,04 below 75° and 0,52–0,66 from 75° to 100°.** That is its
orthogonality gate seen as a threshold — the 15° tolerance the audit marked as invented —
and the `ppf_tol30` rung removes it (0,61 below 75°). In September, when the stratum
reached 60° and 120°, the same split read 0,62 → 0,03; that collapse belonged to angles
ISO 9692-1's fillet rows do not contain. The crease detector's and the region grower's
drops (0,83 → 0,60, 0,67 → 0,49) are not the angle but the gap: at a gap up to 1 mm
`lit-lobb` scores 0,96 on T-joints and 0,88 on angle joints, above it 0,00 on both, and
this draw's angle joints simply carry more wide gaps (13 of 21 against 15 of 39). On the
curved families the split is a family comparison — every cut pipe and every mitred tube
is an angle joint and no ring is — so that table prices the families, not the angle.
""")

md(r"""
## 10. Cost

Median seconds per *run* per method (`sec` measures the method call only — not oracle
preparation, not scoring), **on the seven strata whose rows were timed in September on an
idle machine**. The rows of the seven rebuilt or new strata were computed in December
while the machine was also generating scenes and rendering, and their clock is not
comparable: a `T/line` scene stored at 2,0 s for `lit-lobb` took 0,16 s when timed again
alone (2026-12-19). They are printed separately and not read. No accuracy number depends
on `sec`.

Two readings: single-view clouds are 2–3,5× cheaper than full
exterior for the six detectors (the registration's cost is its model, not the cloud:
5,2 s against 4,7 s), and withholding the oracle costs the crease detector 20× (10,2 s
against 0,5 s: it must examine every point instead of the masked parts). Note what this
column does **not** explain: the L1 `lit-ransac` chunk dominated the batch wall-clock
(15,2 h against 1,6 h for its oracle sibling in the 2026-09-12 re-run) while its method time barely moved — the
cost was in *scoring* the hundreds of phantom polylines an unmasked RANSAC returns
(one-to-one matching is quadratic in candidates), which is itself a statement about
what that method emits without its stage.
""")

code(r"""
DECEMBER = ["T/line", "T/ellipse", "T/rounded_rect", "T/rounded_rect_cut", "T/box_saddle", "butt/line_grooved", "edge/line"]
cc = DF[DF.chunk.str.startswith(("coverage", "l1_")) & DF.stratum.notna()]
def cost_table(d):
    return d.groupby(["method", "arm", "condition"]).sec.median().unstack(["arm", "condition"]).reindex(METHODS).round(2)
print("the seven strata timed in September on an idle machine:"); print(cost_table(cc[~cc.stratum.isin(DECEMBER)]).to_string())
print("\nthe seven strata computed in December on a loaded machine (not comparable, not read):"); print(cost_table(cc[cc.stratum.isin(DECEMBER)]).to_string())
""")

md(r"""
## 11. Discussion

**What the benchmark says, in one sentence.** Seam extraction as the field practises it
cannot express half the joint taxonomy: every plane-intersection method (the dominant
mechanism in the literature and in this project's own robot) scores zero on every
curved family of constant curvature, and the one mechanism that survives curvature — the crease detector —
pays for it with precision, on closed sections and near fixtures, stops at a root gap of
a millimetre, and depends above all on the
segmentation masks its paper did not release.

**Two winners, and the question between them.** With the seventh method the table has
two leaders that fail in opposite ways. `lit-quadric` finds the seam wherever its welding
surfaces are given — 0,82 pooled F1, 1,7–2,5 mm on rings and saddles with the paper's
measured points (0,01 mm on the projected rung), the best detector at every noise level —
and collapses to 0,00 the moment they are not. With the surfaces in hand it has three
limits: the grooved butt (0,00), a root gap above 2 mm (§9), and — new with the
regeneration — **the box profiles** (0,51–0,71), the one family where another detector,
the region grower, leads it. Without them its failures are all *segmentation*
failures (thin plates merging through the thickness, the fixture read as a part). `lit-lobb`
never needs to know what a surface is and survives every condition at half the accuracy.
Its precision failures are of one kind — real creases that are not seams: (1) the far
side and bore creases of closed sections in full view (cut pipe, saddle and box on a
plate: 0,22–0,32 against 0,34–0,39 in single view); (2) the corner class in Task 2 (0,30),
where the inside fillet and outside corner are one physical line and the rule's fold
tie-break is unknown to it; (3) fixture-contact lines (24 phantom seams per scene). All
three share a physical prior the detector lacks — *a weld seam lies between two
workpieces* — which keeps a single modification (crease acceptance conditioned on
two-body membership, rather than on flatness alone) a natural candidate for the project's
own contribution, to be evaluated at L1 as well as L0. Read per stratum, the covariates
add a failure of the other kind, and a larger one: **at the paper's window it returns
nothing across a root gap above 1 mm**, which is 204 of the 360 straight scenes (§9). A
two-body prior does not repair that; a window tied to the gap instead of the point
spacing might, and the 3 mm rung shows both the gain (corner 1,00) and the price on
curved strata.

So the improvement with the highest ceiling is still **a welding-surface segmentation
good enough to feed the quadric intersection** — everything downstream of it is exact on
plates and quadric surfaces — evaluated at L1, on the fixture twins, on thin plates, which
is where every unsupervised partition measured here breaks, and now on box profiles, where
the intersection itself is not yet enough. The crease detector's route remains the
fallback that needs no segmentation at all.

**What the regeneration changed in the conclusions.** Nothing in the first sentence. Two
readings of September are withdrawn: `lit-ppf`'s collapse on angle joints is its 15°
gate meeting the 60–70° band, not a property of angle joints inside the ISO range; and
sampling density is not a covariate of the crease detector once the gap is held fixed.
One is new: the root-gap cliff. And one stratum, the edge joint on 1–12 mm plate, is
harder for the crease detector and the region grower and easier for the registration
than the 1–2 mm sheet it replaces.

**What the corpus contributed that the literature could not.** The straight-to-curved
dumbbell (§2.1) exists only because the curved families were constructed with exact truth;
the noise table (§6) exists only because the sensor is a model with named profiles; the
repeatability box plot (§4) exists only because the truth is fixed while the seed varies;
the fixture pairs (§8) exist only because a twin has bit-identical geometry. None of these
is a stronger claim about any method than the method's own paper makes — they are the
*conditions* those papers did not vary.

**Threats to validity, stated.** (a) Every method is a reimplementation; `lit-lobb`'s
was reviewed with its first author (oracle masks, Mean-Shift off, LOBB radius endorsed),
the others are faithful to their papers as read, with the two contradictions found in
`lit-ransac`'s equations documented. (b) L0 oracles are derived from truth, so L0 is an
upper bound on what a real coarse stage would give — the ladder is the honest framing.
(c) `lit-modelreg` is CAD-by-construction on every stratum (its model is the scene's
own geometry, from the D34 meshes on the curved and prepared strata since 2026-09-14),
so its row is a registration ceiling, never a detection result. (d) The corpus is synthetic, tier 1: no sensor artefacts
beyond the analytic stereo model; Phase 8 renders and the Phase 9 real subset are the
next two rungs of that ladder. (e) The MPS label is a geometric proxy by decision, and
this notebook never claims otherwise. (f) A rebuilt stratum is a new draw of 60 scenes:
on the two strata whose draw rule barely changed (grooved butt, cut pipe) no coverage
cell moved by more than 0,07, which is the size of difference a redraw alone produces
here. (g) The dataframe joins rows from two runs, September and December, of the same
code; only the `sec` column differs between them in kind (§10).

**The paper's tables, in order.** §2 (coverage, both views, seven methods) · §2.1 (the gap) · §3
(localization) · §4 (repeatability) · §5 (the ladder) · §6 (noise × profile) · §7 (Task 2,
plus the margin distribution per class) · §8 (fixture) · §9 (covariates and the
ISO 17659 split) · §10 (cost). The batch csv is the single source for all of them.
""")

nb["cells"] = C
nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
import pathlib
pathlib.Path("/workspaces/welding_cell_ws/weld_generator/notebooks/15_phase4_results.ipynb").write_text(nbf.writes(nb))
print("written", len(C), "cells")
