# Where every generation limit comes from (audit of 2026-12-17)

Every range the generator draws from, and every constant that decides a label, with its source:
a standard's row, a paper or data sheet, or **ours**. Companion to [`PARAMETERS.md`](PARAMETERS.md),
which gives the reasoning; this file gives the verdict per limit.

How it was checked: each limit was read from the code that draws it (`weldgen/config.py`,
`d29.py`, `constructors.py`, `layouts.py`, `scene.py`, `scene_curved.py`, `accessibility.py`,
`tacks.py`, `mps.py`, `render/`, `configs/`). Each limit that names a standard was compared with
the standard's page in `notes/` (ISO 9692-1:2013 Tables 1 to 4, ISO 5817:2023 Table 1 and
Table B.1, ISO 17659:2004 clause 3, ISO 6520-1 nos. 507, 508, 617; for the hollow sections
EN 10219-2:2019 and EN 1993-1-8:2005, added to `notes/` on 2026-12-17). Counts are from
`out/bench_phase4` as it stood at the audit (720 scenes, 60 per stratum).

The audit changed nothing. The decisions taken on it the same day, and what the code does
since, are in §4. The corpora were regenerated and relabelled on 2026-12-17/19 (§7 item 3);
the counts of §1 to §3 describe the corpus before that.

The same table as data, which a test holds the generator to: `weldgen/limits.py`
(`DRAW_LIMITS`, one row per draw with its source) and `tests/test_limits.py`, which samples
400 draws of each of the twelve strata against it.

## 1. Citations that do not hold as written

Ordered by how many labels they touch. A1 was known; the others are new.

| # | Claim in the code or PARAMETERS.md | What the page says | Scenes touched |
|---|---|---|---|
| A1 | Edge joints are limited to `t ≤ 2 mm` by ISO 9692-1 ref 1.1 | Ref 1.1 is a raised-edge (flanged) butt preparation; the edge scenes are flat plates. The cap is ours (found 2026-12-14, rebuild decided 2026-12-16) | edge 60/60 |
| A2 | "60 to 120° is [ISO]" for T and corner alike (Tables 3 and 4) | The T-joint row is 3.1.1: **70 to 100°**. 60 to 120° is row 3.1.3, a **corner** joint. The T welded from both sides is row 4.1.3: no angle given, `2 ≤ t ≤ 4`. A T at 60 to 70° or 100 to 120° has no row: that band is ours for T (ISO 17659 calls it an angle joint, which the scenes already say) | T line 26/60 outside 70 to 100° |
| A3 | `iso_9692_ref` = `3.1.1/4.1.1` at 70 to 100°, `3.1.3/4.1.2` outside, for T and corner | Each pair mixes two joints. 3.1.1 is a T, 4.1.1 a corner (`t > 3`). 3.1.3 is a corner, 4.1.2 a corner whose plates overlap by `e` (`t₂ > 5`). The code tests `t > 2` only, so the Table 4 thickness conditions are not checked | T line 50/60, corner 53/60 carry a pair |
| A4 | "No ISO 9692-1 lap preparation exists", so lap scenes get `iso_9692_ref: null` | Table 3 ref **3.1.2 is a lap joint**: `t₁, t₂ > 2`, gap `≤ 2 mm`, no angle. The overlap length has no row; the joint does | lap 60/60 null, 46 of them with `t > 2` |
| A5 | Butt root gap is "≈ t (ref 1.2.1) / ≈ t/2 (ref 2.1) [ISO]"; "the sampler must change" | It never changed. Every joint type draws its gap against ISO 5817 no. 617, a **fillet** clause, under the fillet cap of 2 mm. Square butts labelled 1.2.1 have a gap of 0.04 to 1.09 `t` (median 0.18 `t`); labelled 2.1, 0.03 to 0.70 `t` (median 0.26 `t`). The label names a row whose gap the scene does not have, as with A1 | butt square 43/60 labelled |
| A6 | `quality_level` is the ISO 5817 level of the fit-up | For butt (square, grooved, arc) and edge the gap is judged by no. 617, which PARAMETERS §2.4 itself says does not apply to them. A grooved butt draws its gap from its own ISO 9692-1 row and is then failed by the fillet clause | grooved 30/60 level set by it, 12/60 `below_D` for that reason alone; edge 7/60; butt square 2/60 |
| A7 | Arc-butt scenes: `fit.throat_thickness_mm = 0.7 t` | `scene_curved` takes `thickness_mm`, which for a swept band is its in-plane WIDTH (50 to 123 mm), not the plate's 3 to 10 mm. Stored throats are 35 to 86 mm, the no. 617 limit sits at its cap, and all 60 scenes are level B whatever their gap. `tacks._member_gauge_mm` already works around the same reading | butt arc 60/60 |
| A8 | Single-U groove is row "1.6/2.6": β 8 to 12°, `b` 1 to 3, `c` ≈ 4 to 5, `R` 6 to 9 | Row 1.6 is a U **with a V root** (a different section): its "≈ 4" is the depth `h` of the V root, not a root face, and `R` 6 to 9 belongs to it. The generated section is the plain U: row 2.6 (`c ≈ 5`, sketch `R ≈ 6`, welded from both sides) or row 1.8 (`c ≤ 3`, `b ≤ 4`, one side) | grooved 8/60 |
| A9 | Linear misalignment `h` follows ISO 5817 no. 5071 on every joint type | ISO 6520-1 defines 507 for two pieces whose surfaces are parallel and should lie in one plane: a butt joint. The limit values are the standard's; using them on T, corner, lap and edge is ours | all plate strata but butt |
| A10 | PARAMETERS §2.2 lists no. 5072 "for the pipe-on-plate cases" | 5072 is for circumferential welds between tubes. It is not implemented: every curved scene has `h = 0` and `β = 0` | none (doc only) |

Smaller departures inside rows that are otherwise right: single-V at `t ≤ 10` draws `b` from 1 to 4
and `c` from 0.5 to 2 where row 1.3 says `≤ 4` and `≤ 2` (the lower ends are ours); "α ≈ 60°" of
row 1.5 is drawn as 58 to 62°; grooves start above 4 mm although rows 1.3 and 1.9.1 start above
3 mm; a groove forces equal thickness, which the rows do not state.

Documentation out of step with the code (no label affected): PARAMETERS §3 gives a `contact_mode`
mix of flat 0.6 / on_edge 0.3 / propped 0.1, the code writes only `flat` (or `line` for a lying
pipe); §6 lists presets that are not in `configs/` (`default`, `thin_sheet`, `lab_fixture`,
`annotation_study`, the two ablation presets); MANUAL.md defines the tag `[ds]` as "dataset
design", PARAMETERS.md as "data sheet".

## 2. Checked and right

- ISO 5817 Table 1 no. 5071 and no. 617: every coefficient, offset and cap in
  `linear_misalignment_limit` and `root_gap_limit` matches the page.
- Annex B Table B.1 no. 508 (2° / 1° / 1° for C 63 / B 90 / B 125), and that Table 1 has no 508
  row. The D/C/B mapping 4° / 2° / 1° is ours and is said so.
- ISO 9692-1 rows 1.2.1 (`t ≤ 4`), 2.1 (`t ≤ 8`), 1.3 (`3 < t ≤ 10`, 40 to 60°, `b ≤ 4`, `c ≤ 2`),
  1.5 (`5 ≤ t ≤ 40`, `1 ≤ b ≤ 4`, `2 ≤ c ≤ 4`), 1.9.1 (`3 < t ≤ 10`, 35 to 60°, `2 ≤ b ≤ 4`,
  `1 ≤ c ≤ 2`): thickness scopes and drawn dimensions agree, apart from the lower ends above.
- Fillet rows need `t > 2`: T and corner scenes at `t ≤ 2` are labelled `null` (T 10/60,
  corner 7/60), which is correct.
- The gap cap `b ≤ 2 mm` for T (3.1.1) and corner (3.1.3, 4.1.1).
- Corner at 60 to 120° (row 3.1.3, welded from one side).
- ISO 17659 3.7, 3.9, 3.10, 3.12, 3.13, 3.14 as quoted; the ±10° that splits "T-joint" from
  "angle joint" is ours and is said so in the code.
- The tack rule's sources as `tacks.py` states them (EN 1011-2, JASS 6, Kobe Steel; the 10 `t`
  and 33 `t` spacing is ours).

## 3. Every limit and its source

Source classes: **ISO** (row named), **lit** (a paper, book or other standard), **ds** (a data
sheet), **ours**. "ours*" marks a limit that the code or PARAMETERS.md presents as a standard's.

### 3.1 Plates (`config.py`, `sample_joint`)

| Limit | Value | Source |
|---|---|---|
| Plate thickness | 1 to 12 mm | ours |
| Plate length, each part | 80 to 400 mm | ours |
| Plate width / height | 50 to 250 mm | ours |
| Dissimilar thickness | 30 % of scenes | ours |
| Shared run along the seam | at least 0.6 of the shorter plate | ours |
| Included angle, corner | 60 to 120° | ISO 9692-1 ref 3.1.3 |
| Included angle, T | 70 to 100° from 2026-12-17 (60 to 120° in the corpora on disk) | ISO 9692-1 ref 3.1.1; the bands outside it were **ours*** (A2) |
| Lap overlap | 0.15 to 0.60 of the upper plate's width | ours (no row gives an overlap) |
| Edge-joint thickness | 1 to 12 mm from 2026-12-17 (`≤ 2 mm` in the corpora on disk) | ours; the cap was **ours*** (A1) |
| Edge joints with equal widths | 35 % | ours |
| Tilt cap on stacked joints (lap, edge) | 0.4° | ours |
| In-plane yaw (T, lap) | full circle over the feasible set, 1° grid | ours |
| Outline shapes and weights | trapezoid 0.10, parallelogram 0.10, triangle 0.25, quad 0.30, pentagon 0.25 | ours |
| Outline proportions | the fractions in `layouts.sample_outline` | ours |
| Class clearance (D31) | 2 × thinner plate, 10° parallel test | ours (argued from ISO 17659 3.21, leg length) |

### 3.2 Fit-up (`config.py`)

| Limit | Value | Source |
|---|---|---|
| Linear misalignment limits | Table 1 no. 5071 by level | ISO 5817 for butt; values ISO, use **ours*** on T, corner, lap, edge (A9) |
| Angular misalignment limits | 4° / 2° / 1° for D / C / B | lit (ISO 5817 Annex B fatigue classes) with our mapping |
| Root gap limit, T, corner, lap | Table 1 no. 617 by level | ISO 5817 |
| Root gap limit, edge | the same no. 617 | **ours***, by the lap analogy (decided 2026-12-17) |
| Root gap limit, butt | none since 2026-12-17 (`config.GAP_JUDGED_JOINTS`) | ISO 5817 Table 1 has no gap row for a butt; its level is the misalignments' |
| Root gap cap, T, corner, lap | 2 mm | ISO 9692-1 refs 3.1.1, 3.1.3, 3.1.2 |
| Root gap cap, butt and edge | 2 mm | **ours*** (A5) |
| Over-range gap | to 3 mm, or 1.5 × the level-D limit | ours |
| `below_D` misalignment | 1 to 2 × the level-D limit | ours |
| Throat | 0.7 × thinner plate | ours (the 90° mitre fillet, `a = z/√2`, `z = t`) |
| Quality mix | 25 % each of B, C, D, below D | ours |

### 3.3 Grooves (`config.py`, `valid_preps`, `sample_groove`; `configs/grooved_butt.yaml`)

| Limit | Value | Source |
|---|---|---|
| Thickness of grooved scenes | 3 to 20 mm | ours, inside the rows' scopes |
| Square up to | 8 mm | ISO 9692-1 refs 1.2.1, 2.1 |
| Grooves from | above 4 mm | ours (rows start above 3 mm) |
| Thickness a groove is drawn for | the joint's (part A's, which both plates take) under `groove_at_joint_thickness`; the thinner drawn plate without it | fix of 2026-12-17 (A11) |
| Single bevel | `t` 4 to 10; β 35 to 60°; `b` 2 to 4; `c` 1 to 2 | ISO 9692-1 ref 1.9.1 |
| Single V, `t ≤ 10` | α 40 to 60°; `b` 1 to 4; `c` 0.5 to 2 | ISO 9692-1 ref 1.3; lower ends of `b`, `c` ours |
| Single V, `t > 10` | α 58 to 62°; `b` 1 to 4; `c` 2 to 4 | ISO 9692-1 ref 1.5; the ±2° ours |
| Single U, `t > 12` | β 8 to 12°; `b` 1 to 3; `c` 4 to 5; `R` 6 to 9 | ours since 2026-12-17, no row named (β and `b` agree with ISO 9692-1 ref 2.6; `c`, `R` do not) |

### 3.4 Curved families (`d29.py`, `constructors.py`)

None of these was TAKEN from a standard when it was written, so all were **ours**. Since
2026-12-17 two are held to one (§5): the box profile's corner radius and the saddle's joint
proportions.

| Family | Limits |
|---|---|
| Pipe on plate (circle) | outer radius 30 to 80 mm; centre within ±40 mm |
| Pipe on plate, cut (ellipse) | radius 30 to 70 mm; tilt 10 to 30° (A12, decided 2026-12-17; drawn at 10 to 40° until then, kept only up to about 30.6°); centre within ±30 mm |
| Saddle | run radius 40 to 80 mm; branch radius max(15, 0.3 R) to 0.7 R; branch tilt 0 to 30°; offset across the run ±0.4 (R − r); run length = saddle + 2 × (40 + 0 to 120) mm. A draw outside EN 1993-1-8 Table 7.1, 7.1.1, 7.1.2 is not emitted (§5) |
| Box profile (rounded rectangle) | sides 60 to 160 mm each; wall 3 to 8 mm; outer corner radius by EN 10219-2 Table 3 (1.6 to 2.4 × wall up to 6 mm, 2.0 to 3.0 × wall above); height 80 to 220 mm. Under `hollow_section_limits: EN` (§5); without the key, the draw of the stored corpora: radius 8 mm to 0.25 × the shorter side, wall min(3 to 8, 0.8 × radius) |
| Box profile, mitred on a plate (`rounded_rect_cut`, 2026-12-17) | sides 40 to 160 mm each; wall 3 to min(8, short side / 8) mm; outer corner radius by EN 10219-2 Table 3; tilt 10 to 30°, toward the `w` side; centre within ±30 mm; short side of the profile 80 to 220 mm above the mitre |
| Box profile on a pipe (`box_saddle`, 2026-12-17) | run radius 40 to 80 mm; profile width across the run 0.4 to 0.7 × the run's diameter; depth along the run 40 to 160 mm and within 3:1 of the width; wall 3 to min(8, short side / 8) mm; corner radius by EN 10219-2 Table 3; tilt 0 to 30° along the run; offset across the run ±0.4 (R − width/2); free length 80 to 200 mm. A draw outside EN 1993-1-8 Table 7.4, 7.1, 7.1.1, 7.1.2 is not emitted (§5) |
| Swept stiffener | span 120 to 300 mm; arc radius max(30, span/π) to 400 mm, or a spline of 4 or 5 control points within ±span/6; band 4 to 10 mm; height 50 to 160 mm |
| Arc butt | radius 100 to 400 mm; span 100 to min(300, 0.9 π R) mm; thickness 3 to 10 mm, equal in 70 %; band width min(50 to 150, 0.6 R) mm; gap 0.3 to 2.0 mm |
| All pipes | wall 3 to min(8, 0.4 r) mm; length 80 to 220 mm (branch 80 to 200) |
| Base plate under a curved part | thickness 4 to 12 mm; footprint = seam extent + 50 mm + 0 to 120 mm each way |
| Root gap, the seven curved T families | 0.1 to 1.2 mm; on a cut end it is measured along the member's own axis |
| Smallest seam curvature radius (families 6, 7) | 30 mm |
| Misalignment | none: `h = 0`, `β = 0` in every curved scene |

What the two hollow-section standards say about these draws is in §5.

### 3.5 Placement, camera, sensor (`scene.py`, `scene_curved.py`, `noise.py`)

| Limit | Value | Source |
|---|---|---|
| Fixture presence | paired on/off | ours |
| Fixture size | 480 to 720 × 320 to 480 × 8 to 12 mm | ours (the lab plate was never measured) |
| Fixture tilt, height | ±10°, ±50 mm | ours |
| Assembly position, yaw | ±150 mm in the plane, 0 to 360° | ours |
| Standoff | max(profile min-Z, 300) to 1200 mm | ours; lower end from the profile |
| Elevation, roll | 15 to 85°, ±15° | ours |
| Framing fraction, aim jitter | 0.35 to 1.45, 0.15 | ours |
| Point density | 0.25 to 4 points/mm² | ours |
| Smallest visible fraction kept | 0.1 | ours |
| `d435` profile | baseline 50 mm, 674 px, 0.08 px, min-Z 280 mm | ds (Intel D435), not checked on the camera |
| `stereo_good`, `stereo_poor` | 120 mm / 1100 px / 0.05 px / 200 mm; 35 / 450 / 0.15 / 400 | ours |
| Lateral blur, grazing dropout | 0.8 px, 75° | ours |

On the `d435` row: the lab camera is a D435, and the cell's frames are depth aligned to the
colour image. Fitted from a capture of 2026-12-16, their focal length is 919.5 px (horizontal
field 69.7°), against the profile's 674 px (the depth imager's 87°). The profile's 674 px is
right for the depth noise formula; it is not the K of a real frame.

### 3.6 Label rules

| Limit | Value | Source |
|---|---|---|
| Torch cone | 30° half angle, 15 mm standoff | ours |
| Largest work angle | 45° | ours |
| Dihedral accepted | 30 to 170° | ours |
| Smallest bore a torch enters | 80 mm | ours |
| Contact tolerance | 2 × gap + misalignment + 0.5 mm, held near the plate thickness, between 0.5 and 12 mm | ours |
| Coplanar tolerance, parallel test | 0.5 mm, 8° | ours |
| Shortest seam, cross-run angle | 10 mm, 45° | ours |
| T-joint against angle joint | within 10° of 90° | ours on ISO 17659 3.10 ("approximately right angles") |
| Tack length | 4 `t`, between 10 and 50 mm | lit: EN 1011-2 cl. 13 (it says the THICKER part; the rule takes the thinnest) |
| Tack pitch ceiling | 400 mm | lit: Kobe Steel |
| Tack pitch | 10 `t` to 33 `t` | ours |
| End margin | max(2 `t`, tack length) | ours |
| Most probable seam | longest visible, at least 10 mm | ours |

### 3.7 Rendered tier (`configs/render/lab_v1.yaml`, `render/`)

| Limit | Value | Source |
|---|---|---|
| Alloy base reflectance | seven alloys | lit: Real-Time Rendering 4e, Table 9.2 |
| Surface conditions, roughness jitter | five sets, 0.85 to 1.15 | ours (CC0 ambientCG sets) |
| Drawn views | elevation 25 to 70°, framing 0.5 to 1.0, aim jitter 0.35, roll ±10°, standoff 300 to 1200 mm | ours |
| Nearest part point in a drawn view (`range-0.1`) | profile min-Z + 20 mm: `d435` 300, `stereo_good` 220, `stereo_poor` 420 mm; the 1200 mm cap still holds for the draw, the camera only moves back from it. Not applied to the `stereo_good` scenes of `train_v1` (`docs/MANUAL.md` §7) | min-Z from the profile; the margin from the use of the D435 in the cell (28 cm blind, used from 30 cm) |
| View kept if | a primary seam at least 10 % visible and 100 px long, 40 tries; for a view moved back by the rule above, a retry scales the 100 px with the distance | ours |
| Lighting | dome exposure 0.6 to 1.5, key 100 to 600 at 30 to 70° | ours |
| Mask widths | seam 2 mm, tack 3 mm | ours |
| Depth quantum | 0.05 mm | ours |
| Twin gate | p99 residual 0.25 mm, coverage 0.90, object agreement 0.98 | ours |

### 3.8 Tier-2 clutter (`configs/render/lab_v1_clutter.yaml`, `render/clutter.py`, added 2026-12-17)

| Limit | Value | Source |
|---|---|---|
| Models | 26 CC0 workshop models (hand tools, gas torches, sprays and tins, gloves, a box, a latch, tape) at their modelled size | ours (choice); Poly Haven, CC0 1.0 |
| Resting pose and its probability | quasi-static drop about the solid hull's centre of mass; poses under 0.2 % dropped (at most 0.5 % of a model's mass) | lit: Goldberg et al., IEEE T-RA 15(5), 1999 (the model); the floor is ours |
| Objects per scene, kind weights | 4 to 8; models 0.6, plate 0.14, pipe 0.1, box 0.08, magnet 0.08 | ours |
| Plate offcut | 40 to 250 × 25 to 150 mm, 2 to 12 mm thick | ours (the plate strata's thickness span) |
| Pipe offcut | outside diameter 21.3 to 114.3 mm, wall 2 to 6.3 mm and at most 0.2 D, 30 to 220 mm long | ours, between two standard sizes (ISO 4200 / EN 10220 DN 15 and DN 100) |
| Box offcut | side 30 to 120 mm, aspect 1 to 2, wall 2 to 6.3 mm and at most 1/8 of the short side, 40 to 220 mm long | ours; corner radius from EN 10219-2 Table 3 (1.6 to 2.4 T up to 6 mm, 2.0 to 3.0 T above) |
| Welding magnet | 110 × 75 mm arrow outline (45, 90, 135° faces) scaled 0.7 to 1.3, 15 to 25 mm thick, red, blue or yellow | ours (shape of the common arrow magnet) |
| Placement | 25 to 275 mm from the assembly's footprint, 5 mm apart, no camera within 50 mm | ours |
| Placement on a reconstructed table (`clutter-0.2`, 2026-12-22) | on free table only, the whole footprint checked every 6 mm; an object that finds no place in 60 tries is replaced by another, up to 4 times; 4 to 12 objects, at most two of one model and of each metal kind | ours (the count and the limit: the user, 2026-12-22) |
| The assembly on a reconstructed table (`surface-0.2`) | 15 mm of free table around it; no camera within 50 mm of an object of the table or 10 mm of bare table; objects of the table at most 40 mm high | ours |
| What clutter may hide | nothing tier 1 sees in view 0; at most half of a drawn view's visible primary seam | ours (the twin gate needs the first) |

### 3.9 The look of a render (`configs/render/lab_v3.yaml`, `render/look.py`, added 2026-12-22)

| limit | value | source |
|---|---|---|
| mean grey level of a view | 70-100, uniform | the user, 2026-12-23, on `out/look_examples/scale_A_brightness.jpg`; the cell's D435 exposes to 117.5 (355 frames, 36 runs of 2026-12), over a white table |
| least median level of the parts in a view | 30, by exposing up to the top of the range | ours: a part lost in the dark gives a colour image nothing that depth does not have |
| tone curve | ACES fit (Narkowicz 2015) + sRGB | reproduces the renderer's own output to 1-2 levels |
| metal surface sets | 41 (26 bare, 10 mill scale, 5 light rust), each baked into 8 stocks with marks of handling: 328 | ambientCG, CC0; no paint or primer, no strong patterns, no set with more than 10 % rust (user, 2026-09-11 and 2026-12-23) |
| shares of the surfaces | bare 40 %, mill scale 37 %, oily 15 %, light rust 8 % | ours; "rust, but not that much" (user) |
| length of one repeat of the pattern | 400-1000 mm | ours |
| mean reflectance of a part relative to clean steel | 0.2-0.6 | the user, 2026-12-23, on `scale_B_metal.jpg`. Check against 497 views of the cell's real parts (registered meshes, 26 runs): the part's median level is 65 there (5-95 %: 23-123), 68 (30-127) in a sample of 36 scenes |
| mean roughness | 0.35-0.80 (bare the whole range, oily 0.35-0.50, mill scale 0.45-0.80, rust 0.60-0.80) | the user's range on `scale_C_shine.jpg`; the split by surface is ours |
| key light elevation | 30-70 deg, from above | the range is lab_v1's; until this rule its azimuth turned about the wrong axis and 52 % of the scenes were lit from below the table |

White balance, sensor noise at high gain and lens effects of the real camera are not modelled.

## 4. Decisions of 2026-12-17, and what the code does now

The user's decisions on §1. The code and the presets were changed first, with no stored scene
touched; the corpora were regenerated and relabelled on 2026-12-17/19, once every fix to the
generator was in (§7 item 3).

| # | Decision | In the code |
|---|---|---|
| A1 | Edge joints draw the plate range, 1 to 12 mm | `configs/bench6a_edge.yaml`: `edge_max_thickness_mm: 12.0`. Edge scenes carry `iso_9692_ref: null` |
| A2 | T-joints are drawn at 70 to 100°, the T row | `configs/bench6a_T.yaml`: `included_angle_deg: [70, 100]`. Corner keeps 60 to 120° (its row) |
| A3, A4, A5 | `iso_9692_ref` is recomputed | `scene._iso_9692_ref`: a row is named only when the scene has its joint, thickness, angle and gap. T: 3.1.1, and 4.1.3 at 2 to 4 mm. Corner: 3.1.3, and 4.1.1 above 3 mm at 70 to 100°. Lap: 3.1.2 above 2 mm. Butt: 1.2.1 when the gap is within 20 % of `t` (`t ≤ 4`), 2.1 when the gap is at most `t/2` (`t ≤ 8`). Several rows are joined with "/" |
| A8 | The single-U is ours | `config.valid_preps`: its `iso_ref` is `None`; the draws are unchanged |
| A7 | Arc-butt thickness = the material gauge (accepted) | every primitive has `gauge_mm`; a swept band's is min(band, height). `scene_curved` uses it for the throat and the quality level |
| A6 | A butt joint's quality level has no gap term; T, corner, lap keep no. 617; edge keeps it as ours | `config.GAP_JUDGED_JOINTS`, `classify_quality(..., joint_type)` |
| A11 | The grooved sampler is fixed and the stratum regenerated | preset key `groove_at_joint_thickness: true` in `configs/grooved_butt.yaml`: the groove is drawn at part A's thickness, the one both plates take |
| A12 | The tilted pipe on a plate is drawn at 10 to 30° (decided 2026-12-17, with the regeneration) | preset key `pipe_tilt_max_deg: 30` for family 3 (`make_bench6b.CURVED_KEYS`, `d29._config_3`): the same uniform on the same stream, so without the key the stored scenes reproduce |
| §5 | The hollow-section families are held to EN 10219-2 and EN 1993-1-8 | box profile: preset key `hollow_section_limits: EN` (`make_bench6b.CURVED_KEYS`), wall first, corner radius from Table 3. Saddle: `scene_curved` does not emit a joint outside EN 1993-1-8 section 7 (`constructors.en1993_chs_joint_violations`) |

Five strata changed a geometry key, so they get a new `config_id` and new scene ids and are
regenerated: **T line, edge, butt grooved, T box profile**, and since A12 **T tilted pipe**
(`T/ellipse`). The other seven keep their ids
and their scenes (`tests/test_limits.py` checks both halves against `out/bench_phase4`), and
take the changed labels from the relabel below. The defaults in `config.py` are NOT changed:
`config_id` hashes the resolved config, so a new default would re-identify every corpus on
disk. For the same reason the two new keys are not in `DEFAULT_CONFIG` at all
(`config.OPTIONAL_KEYS`): they are read with the old behaviour as the fallback.

The saddle's gate is not behind a key. It only refuses draws, about 3 in 1000 (the chord's
`d₀/t₀` can reach 53.3 against 50), and no stored saddle is among them: bench_phase4 60 of
60, its fixture twins 60 of 60, train_v1 300 of 300 are inside. So the stratum is not
regenerated, and a stored saddle is reproduced under its id
(`test_fixture_off_reproduces_a_stored_benchmark_scene`).

Two readings in the label rule are ours and are said so in its docstring: row 4.1.3 gives no
angle and is taken inside the T row's 70 to 100°; "≈ t" of row 1.2.1 is taken as ±20 % (the
standard's Introduction: its ranges "represent design limits and are not tolerances for
manufacturing purposes").

**One more mismatch found while relabelling (A11).** `sample_joint` draws a groove for the
THINNER of two unequal plates and then sets both plates to part A's thickness. So a groove of
row 1.3 or 1.9.1 (`3 < t ≤ 10`) can sit on a thicker plate: 2 of the 60 grooved benchmark scenes
(15.6 and 17.0 mm). Decided the same day: fix it and regenerate the stratum. The fix is the
preset key above; `config.groove_row_for` still names a row only while the plate is inside
its thickness scope, which under the key is always.

**What a relabel of the stored benchmark would change** (`scripts/relabel_derived.py
out/bench_phase4`, a dry run; `--write` rewrites `scene.json`, its hash and the index row, and
keeps the scene ids and the arrays, so rendered views stay valid):

| Stratum | Scenes changing | What |
|---|---|---|
| T line | 50 of 60 | 23 lose `3.1.3/4.1.2` (outside 70 to 100°); 16 become `3.1.1`; 2 become `3.1.1/4.1.3`; 9 become null (gap above 2 mm). The stratum is regenerated anyway (A2) |
| corner | 53 of 60 | 20 `3.1.3`; 18 `3.1.3/4.1.1`; 1 `3.1.3`; 14 null (gap above 2 mm) |
| lap | 37 of 60 | null to `3.1.2` |
| butt square | 16 rows, 2 levels | 9 from `1.2.1` to `2.1` (thin plate, small gap); 7 to null; 2 go from level D to B (A6) |
| butt grooved | regenerated (A11) | in the stored 60, A6 changes the level of 30 (12 leave `below_D`), and 10 lose their row (8 single-U, 2 of A11) |
| butt arc | 60 of 60 | the throat. The level stays B for all 60: a butt has no gap term (A6) and an arc butt no misalignment |
| edge | 60 of 60 | `1.1` to null. Regenerated anyway (A1) |
| curved T families | 0 of 300 | (the box profile is regenerated, §5) |

Every stored scene also gains `seams[].iso_2553`, the welding symbol of each weld seam
(schema 2.4.1, `weldgen/symbols.py`, SCHEMA.md §2.5.2), from the same relabel, so the dry
run now reports 720 of 720 scenes; the counts above are the other labels.

## 5. Standards for the hollow-section families (read 2026-12-17)

Two standards are in `notes/` since 2026-12-17 and were read page by page: **EN 10219-2:2019**
(cold-formed welded hollow sections: tolerances, dimensions, sectional properties) and
**EN 1993-1-8:2005** with its corrigenda (Eurocode 3, design of joints). An earlier version of
this section quoted both from secondary pages; two of its statements were wrong for the
editions at hand and are corrected here (the size ranges, and "branch wall ≤ run wall", which
is in the 2020 draft and not in Table 7.1 of 2005).

What each says that bears on a draw:

| Standard | Clause | What it says |
|---|---|---|
| EN 10219-2 | 1 Scope | wall up to 40 mm; circular up to 2500 mm outside diameter; square up to 500 × 500 mm; rectangular up to 500 × 300 mm |
| EN 10219-2 | Table 3 | external corner profile of a square or rectangular section: 1.6 `T` to 2.4 `T` for `T ≤ 6`; 2.0 `T` to 3.0 `T` for `6 < T ≤ 10`; 2.4 `T` to 3.6 `T` for `T > 10` (the sides need not be tangent to the arcs) |
| EN 10219-2 | A.3 | corner radius used for sectional properties: outside 2.0 / 2.5 / 3.0 `T`, inside 1.0 / 1.5 / 2.0 `T`, for the same three thickness classes |
| EN 10219-2 | Annex B | "a limited range of more common sizes": a list, not a limit |
| EN 1993-1-8 | 7.1.1(5), (6) | a hollow section's wall in a welded joint is not below 2.5 mm; a chord's is not above 25 mm |
| EN 1993-1-8 | 7.1.2(3) | the angle between chord and brace is at least 30° |
| EN 1993-1-8 | Table 7.1 (circular brace on circular chord) | 0.2 ≤ `d₁/d₀` ≤ 1.0; 10 ≤ `d₀/t₀` ≤ 50; `d₁/t₁` ≤ 50 |
| EN 1993-1-8 | Table 7.8 (brace on a RECTANGULAR chord) | `b/t`, `h/t` ≤ 35; 0.5 ≤ `h/b` ≤ 2.0; brace-to-chord width ≥ 0.25 |
| EN 1993-1-8 | 4.3.2.1 | fillet welds are for fusion faces at 60° to 120°; below 60° the weld is treated as a partial-penetration butt weld; above 120° its resistance is found by testing |

What the generator does with it:

| Family | Draw | Before | Now |
|---|---|---|---|
| Box profile | outer corner radius | 8 mm to a quarter of the short side, drawn before the wall: radius / wall from 1.3 to 8.6, 28 % of the scenes above 3.0 | **EN 10219-2 Table 3**: the wall is drawn first (3 to 8 mm), the radius inside the band for that wall. A geometry key, so the stratum is regenerated |
| Box profile | sides 60 to 160 mm, wall 3 to 8 mm | ours | ours; inside the scope of EN 10219-2 and above 2.5 mm |
| Saddle | `d₁/d₀` 0.3 to 0.7; `d₁/t₁` 5 to 37; brace angle 60 to 90°; walls 3 to 8 mm | ours | ours; each inside **EN 1993-1-8 Table 7.1, 7.1.1, 7.1.2** by construction |
| Saddle | `d₀/t₀` 10 to 53.3 | ours | **gated to Table 7.1's 10 to 50**: a draw outside is not emitted. No stored scene is outside |
| Pipes on a plate | radius 30 to 80 mm, wall 3 to 8 mm | ours | ours; inside the scope of EN 10219-2. A pipe on a plate is not a joint of EN 1993-1-8 section 7 |
| Swept stiffener, arc butt | | ours | ours: no standard found |
| Box profile with a cut end (both new strata) | wall 3 to 8 mm, corner radius | new | **EN 10219-2 Table 3** from the start, with no preset key: the corner radius is drawn inside the band for the wall |
| Box profile on a pipe | width across the run / run diameter 0.4 to 0.7 | new | low end **EN 1993-1-8 Table 7.4** (β ≥ 0.4); high end ours, the saddle's 0.7 |
| Box profile on a pipe | depth along the run / run diameter 0.25 to 2.0; `d₀/t₀`; walls; brace angle 60 to 90° | new | inside **Table 7.4** (η ≤ 4), **7.1.1, 7.1.2** by construction; `d₀/t₀` **gated to Table 7.1's 10 to 50** as the saddle's is (`constructors.en1993_box_on_chs_violations`) |
| Mitred box profile | tilt 10 to 30° | new | low end ours. High end: the fusion faces reach 60°, the least **EN 1993-1-8 4.3.2.1** gives a fillet weld, and the least the access rule clears (A12) |

Not applied, and why:

- **Table 7.8's proportions on the box profile** (`b/t` ≤ 35, `h/b` between 0.5 and 2). The
  table is for a brace landing on a rectangular chord. The box profile here lands on a plate,
  or on a pipe, where Table 7.4 applies and sets no such proportion. The draws reach
  `b/t` = 53 and `h/b` = 2.7 (3 in the two strata with a cut end), so they are ours, and
  wider than that table would allow.
- **EN 1993-1-8 4.3.2.1's 60 to 120° on the curved seams.** It is a rule for the weld's
  design resistance, not a limit on the joint, and a saddle's local angle leaves that band on
  every real branch connection (7.3.1(2): "a butt weld, a fillet weld, or combinations of the
  two" around the perimeter). The plate strata are inside it (T 70 to 100°, corner 60 to
  120°), and so, in practice, is the tilted pipe: see A12.

**A12, found on the way; decided 2026-12-17 (the user): redraw at 10 to 30°.** The tilted pipe on a plate was drawn at 10 to 40° of
tilt, but no stored scene has more than 30.6° (bench_phase4 60 of 60, train_v1 300 of 300).
Above that, the acute side's faces are closer than 60° and the 30° torch cone does not clear,
so the seam is not weldable and the seed is rejected (`NoVisibleSeams`). The stratum's real
range is therefore 10 to about 30.6°, which is 4.3.2.1's 60° to within the sampling of the
cone; the 10 to 40° in the code is what is drawn, not what is kept. Two consequences:
`joint.included_angle_deg` of 2 benchmark and 13 training scenes is 59.4 to 60.0°, below the
60° minimum `scene.schema.json` sets for a T, so those 15 scenes do not validate; and a
third of the seeds of this stratum are spent on rejections. Open in §7. The mitred box
profile (2026-12-17) is drawn at 10 to 30° from the start, so it has neither problem.

## 6. The camera: D435, not D435i

The profile was named `d435i` until 2026-12-23 and holds for the D435 unchanged. Intel's datasheet (D400 series, document
337029-017, Table 3-49) gives the two cameras in ONE column: depth module D430, baseline 50 mm,
depth field of view 87° × 58° at 16:9, colour field of view 69° × 42°; Table 4-12 gives the
minimum range at 1280 × 720 as 280 mm for the D430 family. The D435i adds an inertial unit
and nothing else. So the profile's four numbers (50 mm, 674 px, 0.08 px, 280 mm) are the
D435's, and tier 1 and tier 2 are not affected. Only the NAME was wrong. Since 2026-12-23 it is
`d435` in the profile key, the presets, the schema (2.6.0), every stored scene of
`bench_phase4`, `bench_phase4_fx` and `train_v1`, and the texts. The ids did not move:
`config_id` still hashes the old spelling (`weldgen.hashing.PROFILE_ID_NAMES`). Retired corpora
(`out/*_pre_limits`, the September renders) keep the old name, which the schema still accepts.
Two things remain as they were
before the name was noticed: the sub-pixel value 0.08 is not on the datasheet (it is the
usual figure of Intel's tuning paper) and has not been measured on the lab camera; and a real
frame's K is the colour camera's (919.5 px), not the profile's (§3.5).

## 7. Decided, and what is left

Decided 2026-12-17 and in the code (§4): the butt's quality level without a gap term (A6);
the arc-butt gauge (A7); the grooved sampler fixed and regenerated (A11); the hollow-section
families held to EN 10219-2 and EN 1993-1-8 (§5). The plan's test, every stratum sampled
against the table of §3, is `tests/test_limits.py` on `weldgen/limits.py`.

Left:

1. ~~**The tilted pipe's range** (A12)~~. Decided 2026-12-17: drawn at 10 to 30°
   (`pipe_tilt_max_deg`), and the stratum is regenerated with the others.
2. ~~**The profile's name**~~ (§6). Renamed to `d435` on 2026-12-23. The name is in every
   preset's `sensor_profiles`, which `config_id` hashes, so a plain rename would have changed
   every scene id; the id function keeps the old spelling instead, and no id changed.
3. ~~**The regeneration itself**~~. Done 2026-12-17/19 for the scenes, the fixture twins
   and the seven-method table; `train_v1` was then rendered again as a whole on the
   reconstructed tables (done 2026-12-23, 4200 scenes, 42 000 frames; its `d435` and `stereo_poor`
   scenes a second time the same day, for the camera distance). `bench_phase4` holds
   840 scenes (300 rebuilt, 120 new, 420 relabelled), its twins 761 (840 since 2026-12-22), `train_v1` 4200 (1500
   rebuilt, 600 new, 2100 relabelled); all verify, and `bench_phase4` passes the D28 gate
   at 0.34 and the D34 gate. The retired scenes are in `out/*_pre_limits`. What was planned:
   T line, edge, butt
   grooved and the box profile in `bench_phase4`, its fixture twins and `train_v1` (with
   their renders); then `scripts/relabel_derived.py --write` on the three corpora for the
   eight strata that stay (seven in the end: A12 added the tilted pipe to the rebuilt
   ones). In the same pass the two strata of §8 are built for the first
   time (`scripts/rebuild_stratum.py <corpus> T rounded_rect_cut --add`, and `box_saddle`).
4. The cell's `scan_primitives.DRAW_RANGES` is a hand copy of four strata of
   `weldgen/limits.py` and has no row for the box profiles yet; `weldgen/limits.py` now has
   rows for all three (`T/rounded_rect`, `T/rounded_rect_cut`, `T/box_saddle`).
5. The cell reads a swept band's `z0_mm` and `z1_mm` as its bottom and top
   (`curved_seams.py`, `collision.py`, `part_shapes.py`, `scan_primitives.py`). For a band
   with `base_cut` the bottom is the cut; `weldgen.geom.from_object` builds it, so the cell
   needs that path (or `SweptSlab.bottom_z`) before it registers a part of §8.

## 8. The box profile with a cut end: two strata added 2026-12-17

The real set has six box-profile parts whose end is cut (the Phase 9 plan: RM60, RM80,
RM50 mitred; RF50, RF60 coped square and RF60T coped at 20°). Two curve families give
them a closed-form seam and a tier-1 and tier-2 twin.

| | `T/rounded_rect_cut` (family 8) | `T/box_saddle` (family 9) |
|---|---|---|
| Parts | a base plate; a box profile standing tilted on it, its end mitred | a run pipe; a box profile on it, its end coped to the pipe, square or tilted along the run |
| Seam | the profile's outline stretched by 1 / cos(tilt) along the lean: four lines and four quarter ellipses (`curves.mitred_rounded_rect_curve`, kind `composite` with `ellipse_arc` members) | each point of the outline traced along the profile's axis onto the run cylinder, one quadratic per point (`curves.SectionTraceCurve`, kind `section_trace`) |
| Band | `SweptSlab` with `base_cut` a plane | `SweptSlab` with `base_cut` a cylinder |
| Gate | the drawn points lie on the placed wall and on the plate (8e-14 mm over 300 draws), and the two forms have one length | the seam recomputed from the placed parts matches the drawn one (1e-13 mm), as the saddle's does |
| Access | fillet all round; fusion faces from 90° − tilt on the side it leans to, to 90° + tilt on the other | fillet all round; fusion faces open to about 140° on the flanks, where the pipe falls away, as on the saddle |
| Fixture twin | the plate rests flat | the pipe rests on a line |
| ISO 2553 | fillet, arrow side, `a` = 0.7 × the thinner wall, weld all round | the same |
| Real parts inside the draws | sides (60, 80, 50 × 100), tilts 15° and 20°; RM50's 30° is the range's end | width ratio 0.49 and 0.59 on Ø101.6, tilts 0 and 20° |
| Real parts outside | the 2 mm wall (3 to 8 mm is drawn, as in every tube family) | the 2 mm wall |

Their seeds are a block of their own, 50 000 000 above the corpus's base seed
(`make_bench6b.EXTENSION_SOURCES`): the six T strata's residues cover every seed from the
base up, so no new stratum can join that walk without moving them. Nothing stored moves.
