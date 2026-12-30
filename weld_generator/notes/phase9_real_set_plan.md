# Phase 9 — the real test set, as it will be built (2026-10-27)

**2026-12-29: cut.** Base +0.3 mm in both lengths, arc bands 49.8 mm wide: the CAD files are the models, the base
is called `BASE`, and the changes listed below are in `phase9_configurations.json`. Thickness 4 mm on all parts.

**2026-12-30: 44 configurations (the user).** `T_ellipse__E101__rest` is out of the test set: its cut measures 36.6 deg, the
30 deg torch cone does not fit on the leaning side, so it has no weldable seam, and the synthetic tiers hold no such
scene. The cone is not changed, because tier 1 and tier 2 are finished with it. T_ellipse keeps two parts, one under the
rule of three below. `T_rounded_rect_cut__RM50__rest` (30.4 deg, at the limit) is recorded again, pressed flat.

**2026-12-29: all 23 plate configurations have seams now** (simulated captures only; first bench run open).

- Edge joints: the SMALLER plate goes on top (T1 on T2, T3 on T2, T1 on T3). Register and save the lower one before the
  other covers it.
- Corner joints (changed 2026-12-30): the flat plate lies on the table, the standing one stands ON it, its outer face flush with the edge, no spacer.
  The generator's stands beside it, edge to edge; each record says so in its flags.
- Lap joints: the overhang rests on a 4 mm spacer.
- The parts are exactly their primitives, so their seams are the closed form itself: no separate twin.
- The arc butt is flagged (root gap 0; the generator draws 0.3 to 2 mm).

**2026-12-28: the 4 mm 304 sheet is here (two pieces, 500 x 400 mm).**
The user: one cut, everything at once; a part that does not match its CAD is 3D-scanned. `test_square.dxf` (30 mm,
in the scrap area) is cut first. One base for all: `base_plate_4mm` (220 x 160); the 16 profile recordings on B2
were deleted to be recorded again on it (raw captures kept in the cell's `foundationpose_results/multiview`).
The user: B1 and B2 are too big to cut again, only ONE of the two sheets is used, P3 and T3 grow by 50 %,
and P1 or T3 changes because they have nearly the same shape. Cutting files, CAD meshes and outlines:
`real_parts/sheet_4mm/` (from `scripts/make_phase9_sheets.py`; replaces the table under "Sheet parts").

- How alike two outlines are = shared area / joint area at the best turn, shift and flip. With only P3 and
  T3 enlarged, P1, P3, T1 and T3 are all one size: P3-T1 0.88, T1-T3 0.87, P1-T1 0.87, P3-T3 0.85, P1-T3 0.81.
- So P1 AND T1 are redrawn, from `layouts.sample_outline`: P1 (0,0) (225,0) (152,59) (-11,70);
  T1 (0,0) (130,0) (68,95) (30,95). Worst pair now P3-T3 0.85 (P2-T2 0.79, T1-T3 0.73). T3 stays at +50 %:
  the cell's own PPF in `ppf_tablesim.py` (0.6 m, 8 views per plate) gets 18 of 48 right with only P3 and T3
  enlarged, 36 of 48 with this set, and also 36 of 48 with T3 at +25 %. P3 and T3 are the pair it still mixes up.
- T2's depth 100 -> 115: two stacked plates count as an edge joint only if their far edges differ by at
  least 2t = 8 mm (`class_ambiguity`); T1, T2, T3 are now 95, 115, 105 deep.
- All eight parts and a base plate of 220 x 160 fit on the one sheet (gaps 9 mm, border 10 mm).
- Every plate is 4 mm now, so P and T plates may be mixed in every joint; the edge joint's range is 1-12 mm.
- Changed in `phase9_configurations.json` on 2026-12-29: base_plate_b1 -> the new base (and
  whether it is still held); `edge ... shift5` -> shift 10 (5 mm is under the 8 mm rule); `lap P1 ov60` ->
  ov40 (60 is 0.86 of the new depth, the range is 0.15-0.60); `T_line P2 a110` -> a100 (the range is now
  70-100 deg); the edge entries' "2 mm or less" note goes; the arc pair no longer has a 1.2 mm kerf gap.

*The metal has arrived, and this plan turns `phase9_plan.md` (2026-09-21) into a two-week build.
Its rules stay:*
- *a test set only;*
- *truth constructed from measured dimensions and registered poses, with its uncertainty
  measured;*
- *no annotator;*
- *≥ 3 part geometries per stratum.*

*What changes: the matrix (6 configurations per stratum, not 10), the views (the cell's own
capture), and a cut list made for what was delivered.*

## 2026-12-14: where the build stands, and what changed

- **The sheet is 0.8 mm, not 2 mm** (bases B1 and B2, P1-P3, T1-T3, the butt-arc pair). That is
  below every plate draw of the generator (plates 1-12 mm, butt arc 3-10, base 4-12), and a sheet
  lying on the table is inside the depth noise and under the cell's 2 mm table cut. **The plate
  strata wait for thicker sheet** (to be ordered); wherever this plan says 2 or 3 mm for a sheet
  part, it is 0.8 mm today.
- **Capture starts with the profile strata:** profile on B2 (T pipe circle, T pipe cut, T rect.
  tube, T rect. tube cut, T swept stiffener) and profile on the run pipe (T saddle, T box saddle):
  7 strata x 6 = 42 configurations, listed in
  `ros2_ws/src/admittance_control/config/phase9_configurations.json`. The 33 plate configurations
  (T line, corner, butt square, lap, edge, butt arc) are in the same list as group `plates`, offered
  last (`run_phase9_capture.sh --group plates`), for the 4 mm sheet.
- **No fit-up is measured by hand** (the user, 2026-12-14): the parts rest on each other, or stand on
  shims of known thickness. The list says what is SET (`rest`, `shim1`); what the cell measures at
  the refined poses is stored with each seam.
- **Ten views per configuration, not five:** 5 planned at 0.40 m, which alone refine the poses,
  and 5 random at 0.35-0.50 m and 30-75 deg elevation, which are only recorded (0.30 would sit at
  the camera's 0.28 m minimum range).
- **The parts are scanned** (`models/*_20k.ply`) and stay PLY; no STEP is made from a scan.
- **The capture script exists:** `scripts/run_phase9_capture.sh` asks for the next configuration,
  takes the views, asks the cell for seams and tacks and writes
  `weld_generator/out/real_set/<joint>/<stratum>/<id>/` through `scripts/phase9_record.py`
  (tier-2 style `views/<k>/`, tier-1 style `cloud.npz` and `seams.npz`, `real.json`).
- **2026-12-16:** the cell computes seams and tacks for scanned parts from their meshes
  (`mesh_seams.py`), so a recorded folder has seam and tack labels and masks. The parts as
  generator primitives are FITTED to the scans (`scripts/fit_scan_primitives.py` ->
  `models/phase9_primitives.json`): done for the 7 pipes and the 3 arc bands; each recorded
  folder then carries the primitives, measured `extension_flags` and the `twin` seams.
  Measured against planned: the cut angles are as planned to 0.6 deg except E101's mitre,
  36.0 deg (planned 45: so it is inside the 10-40 deg draws); S76 on the run pipe is outside
  the saddle's branch range (38.1 > 0.7 x 51.0). Open: the box profiles, the sheet parts,
  the scene writer for a full tier-1 `scene.json`.
- **2026-12-16 (the user): no gap is set by hand.** A shim or a set gap cannot be placed reliably
  on these parts, so the real set has no fit-up axis of its own: every configuration is "parts
  touching as placed", and its fit-up is what the placement gave, measured by the cell at the
  refined poses (`real.json`, per seam). The list went from 75 to 45 configurations (22 profile,
  23 plate): the 20 shim variants and 10 plate variants that differed only by a set gap or
  offset are gone; angles, overlaps and shifts stay. Strata now hold 3 to 5 configurations, the
  butt arc 1. Where the tables below still list shims or gaps, this line decides.
- **Still to write (as of 2026-12-14; see the line above):** the parts as generator primitives with measured dimensions
  (`make_real_parts.py`; the registry builder accepts 2 of the 25 scanned models, the two bases,
  because scans miss its 0.05 mm fit) and the labelling from them (`label_real_scan.py`), plus
  the two box-profile families. Until then the seams and tacks in a recorded folder are the
  cell's own estimate at the refined poses; every folder keeps what is needed to label it again.

## What arrived, and what it changes

- **1 m of each, 304 stainless, 2 mm wall:**
  - RHS 60×60, 80×80 and 50×100;
  - pipes Ø42.4, Ø60.3, Ø76.1 and Ø101.6.

  Plus **3 mm stainless sheet**. The 2026-09-21 list also named Ø114.3, but it is not on the
  invoice: **Ø101.6 is the only run pipe** for the saddles.
- **1–2 mm high-carbon steel sheet** (2026-10-27). It goes to the edge joints, which the
  generator makes only at 1–2 mm (ISO 9692-1 ref 1.1, `edge_max_thickness_mm`). Edge scenes are
  then all carbon steel and every other scene all stainless, so each scene stays one stock, as
  the renderer's `materials-1.1` assumes. Its tier-2 twin uses the renderer's `mild_steel`
  (iron F0), the nearest of its seven alloys.
- **All sheet parts are 2 mm high-carbon steel** (reported 2026-11-10, after cutting): the
  "3 mm stainless sheet" turned out to be aluminium and was not used. Wherever this plan says
  3 mm for a sheet part, read the measured thickness, about 2 mm. What that changes:
  - the plate strata draw 1–12 mm, so T line, corner, butt square and lap stay in range;
  - the butt arc draws 3–10 mm, so the R200 pair is now a flagged extension;
  - the base under the pipe, tube and stiffener scenes draws 4–12 mm: an extension at 3 mm
    already, and still one;
  - the edge joint's limit is 2.0 mm, so the measured thickness decides its flag;
  - **scenes on B2 now mix two stocks** (stainless tube on a carbon-steel base). The
    renderer's `materials-1.1` assumes one stock per scene, so their tier-2 twins need
    per-part materials, and `provenance.real` records the alloy per part;
  - the corner and lap spacers are 2 mm, not 3;
  - magnets hold B1 and B2 to the table;
  - 2 mm sheet bends more easily: check each plate for rocking (Risks), and wipe off rust
    before capture.
- **Everything is cut by hand with power tools** (2026-11-05): the lab's router may not cut
  steel. The flat parts are cut along 1:1 printed templates and the pipes along wrap-around
  templates (both below). Hand-cutting risks are under Risks.
- **304 is (practically) non-magnetic.** Magnets do not hold it. Fix parts with clamps, wedges,
  putty or double-sided tape, and clamp the base plate to the table. The carbon steel is
  magnetic, so magnets do hold the edge pairs.
- **Outside the generator's draw ranges** (labelled extensions per scene, as `phase9_plan.md` §1
  says; checked against `constructors.py`, `d29.py` and `config.py` on 2026-10-27):
  - the 2 mm walls: the tube families draw 3–8 mm, the swept stiffener 4–10 mm;
  - the 3 mm base under the pipe, tube and stiffener scenes: `_plate_for` draws 4–12 mm;
  - C42 as a stub on a plate: outer radius 21.2 against 30–80 (as the saddle branch S42 it is
    inside, 0.3–0.7 R);
  - S76 on Ø101.6: r/R 0.75 against at most 0.7;
  - RR50: 50 against 60–160. Probably every RHS corner radius too, since the generator draws
    8 mm and up: measure them;
  - the Ø76.1 stiffener arc: span ≈ 110 against 120–300;
  - the mitred and fishmouthed box profiles (2026-11-05): no generator family has them yet.
    They form two extension strata, cut now and labelled once weldgen has them (todo);
  - E101's mitre, cut at 45° (2026-11-09) against the family's 10–40° tilt;
  - the free ends of the combined parts (As cut, below): a part standing on one end has its
    other, shaped end on top, where every corpus part has a flat one. The seam is not
    affected; the cloud is. Recorded per configuration as `free_end`, and the tier-1 twin
    has the same shape.

  Inside: Ø60.3 (outer radius 30.15 against 30, so its measured OD decides), the mitres and the
  saddle run, 3 mm in the plate strata (1–12) and in the butt arc (3–10, so a sheet measuring
  under 3.0 flags it), and the thin steel in the edge joints. `label_real_scan.py` computes the
  flags itself (below), so none of this rests on the list above.
- **Stainless is specular** for an active-stereo camera. Day 1 decides whether it is scanned
  raw (see Risks).

## Scope: 10 strata × 6 configurations + 3 for the butt arc = 63 configurations, 315 views

Plus two **extension strata** of box profiles (2026-11-05): mitred on a plate, and
fishmouthed on the run pipe, one of them mitred too. That is 12 more configurations, outside
the 63 until weldgen has the families.

- **The 6 configurations:** 3 part geometries × 2 fit-ups (nominal, and off-nominal by gap or
  angle). That is the smallest matrix that keeps the "≥ 3 geometries" rule (the held-out
  geometry split) and one fit-up axis.
- **Growing later:** to the original 10 per stratum, by adding fit-ups to the same parts. No new
  cutting.
- **Excluded:** butt grooved, as decided on 2026-09-21.
- **Butt arc is in, with one pair (decided 2026-11-10):** R200 only, because each pair takes
  three concentric arc cuts by hand (Sheet parts, below). The stratum then has **one
  geometry and 3 configurations** (three gaps). It is the one exception to the "≥ 3
  geometries" rule: it stays out of the held-out-geometry split and is reported as a
  single-geometry stratum.
- **Plates are polygons, as in the corpus (D28).** In `bench_phase4`, none of the 180 corner, butt
  and edge plate scenes has a rectangular part, and each of the 120 T-line and lap scenes has
  exactly one (the lower plate). Rectangles let "the seam runs parallel to a plate edge" pass for
  seam finding, the shortcut D28 removed on purpose. A rectangular real set would give that
  shortcut back to the methods that use it, and confound real vs synthetic.
  - Every flat part except the two bases B1 and B2 is cut from the **generator's own
    outlines** (from `outline_uv`, printed 1:1). By hand, a polygon costs a few more straight
    cuts than a rectangle (about 80 in all), and that keeps D28.
  - Every T and lap placement also gets a measured in-plane yaw, the corpus's other mechanism.

**Every part is used several times:**

| part (cut from) | strata it serves |
|---|---|
| base plate B1, 300×240×3 | T line and lap: 12 configurations. 240 wide because the plate strata draw widths of 50–250 |
| base plate B2, 200×200×3 | T pipe circle, T pipe cut, T rect. tube, T swept: 24 configurations. The curved scenes' base is the seam's extent plus 50–170 mm (`_plate_for`), and 200 is inside that for every stub here |
| polygons P1, P2, P3 (3 mm) | T line and lap (each on B1); corner and butt square (in pairs: P1+P2, P2+P3, P1+P3) |
| thin polygons T1, T2, T3 (1–2 mm carbon steel) | edge (in pairs: T1+T2, T2+T3, T1+T3) |
| pipe stubs, square-cut | T pipe circle |
| mitred stubs | T pipe cut |
| the Ø101.6 run + fishmouthed branches | T saddle |
| pipe rings cut to arcs | T swept stiffener: the pipe *is* the arc, so nothing is rolled |
| RHS stubs | T rect. tube |
| mitred RHS stubs | T rect. tube cut (extension) |
| fishmouthed RHS branches | T box saddle (extension) |

## Cut list (all by hand: ≈ 35 pipe and tube cuts, ≈ 34 straight sheet cuts, 3 arcs)

A Turkish version with each term explained is in `phase9_kesim_listesi_tr.md`. The pipe and
tube rows are the plan; what was cut is under **As cut** below.

| stock | pieces (mm) | left over |
|---|---|---|
| Ø101.6 pipe | C101 stub 120; E101 mitre (tilt 15°), long side ~140, short ~113; R101 run 250; 2 rings × 70 → a 170° arc and a 150° arc from one, the other spare | ~300 (spares) |
| Ø76.1 pipe | C76 stub 120; E76 mitre (tilt 20°), long ~150, short ~122; ring 70 → a 170° arc; S76 branch 120 (fishmouth to Ø101.6; r/R 0.75 = extension) | ~520 |
| Ø60.3 pipe | C60 stub 120; E60 mitre (tilt 30°), long ~160, short ~125; S60 branch ~140, a mitred fishmouth to Ø101.6 (tilt 20° along the run; its long side 22 mm longer than its short side) | ~530 |
| Ø42.4 pipe | C42 stub 120 (r 21.2 = extension); S42 branch ~130, a mitred fishmouth to Ø101.6 (tilt 15°; its long side 11 mm longer than its short side) | ~690 |
| RHS 60×60 | RR60 100; RM60 mitre (tilt 20°), long ~120, short ~98; RF60 branch 120, fishmouth to Ø101.6; RF60T branch, mitred fishmouth to Ø101.6 (tilt 20° along the run), long side ~140 | ~500 |
| RHS 80×80 | RR80 120; RM80 mitre (tilt 15°), long ~130, short ~109 | ~740 |
| RHS 50×100 | RR50 120 (50 wide = extension); RM50 mitre (tilt 30°, leaning toward a 100 mm face), long ~130, short ~101; RF50 branch 120, fishmouth to Ø101.6 with the 50 side across the run | ~620 |
| 3 mm sheet, **by hand** along 1:1 templates | B1 300×240 and B2 200×200 (the only rectangles); P1, P2, P3: three polygons, one seam edge each; the butt-arc pair R200: an arc band cut in two | — |
| 1–2 mm carbon steel, **by hand** along 1:1 templates | T1, T2, T3: three thin polygons, one seam edge each; one of the other gauge if both are there | — |

### Sheet parts (2026-11-10)

The earlier list had three pairs A, B, C and three thin pairs D, E, F, each "with a matching
seam edge". The generator does not need that: it draws the two plates' lengths independently
(`plate_length_mm`, 80–400 each) and shifts one along the seam by up to 0.4 of the shorter
(`min_overlap_frac` 0.6). So three plates, taken two at a time, give the three geometries a
stratum needs, and 12 plates become 6.

Outlines drawn by `layouts.sample_outline` at the chosen seam length and depth, rounded to
1 mm. Coordinates in mm; the seam edge runs from (0, 0) to (L, 0).

| part | sheet | shape | vertices | blank |
|---|---|---|---|---|
| P1 | 3 mm | quad | (0,0) (200,0) (139,70) (33,110) | 200×110 |
| P2 | 3 mm | pentagon | (0,0) (160,0) (183,61) (66,130) (−9,95) | 192×130 |
| P3 | 3 mm | triangle | (0,0) (120,0) (32,90) | 120×90 |
| T1 | thin | trapezoid | (0,0) (180,0) (153,80) (84,80) | 180×80 |
| T2 | thin | parallelogram | (0,0) (140,0) (105,100) (−35,100) | 175×100 |
| T3 | thin | quad | (0,0) (110,0) (77,45) (18,70) | 110×70 |

- The six cover the sampler's five shape classes.
- **One seam edge per plate** has to be straight and square; the other edges are free.
- **Lap** overlaps are 0.15–0.60 of the depth: P1 16–66, P2 20–78, P3 14–54 mm.
- **Pairs** may be shifted along the seam by up to ±64 (P1+P2) or ±48 mm (the pairs with P3).
- **Fixturing from the layouts:**
  - corner: the standing plate's bottom edge is level with the flat plate's top face, so it
    stands on a 3 mm spacer, just past the flat plate's seam edge;
  - lap: the plate lies on B1 by its overlap and hangs over B1's edge, on a 3 mm spacer;
  - edge: the thin plates lie face to face with their seam edges flush.
- **Why thin plates for the edge joint:** the generator makes edge joints only at t ≤ 2 mm
  (ISO 9692-1 ref 1.1). P1–P3 placed as edge joints would be a flagged extension.
- **The cost of sharing:** a damaged seam edge on one P plate touches four strata, and the
  plate strata share three real plates. A spare of one P is cheap insurance.

**The butt-arc pair R200** (one pair, decided 2026-11-10). The generator's parts are arc
bands (`SweptSlab`): the seam arc, a concentric free arc and two radial ends each. One
183×110 blank, cut along three concentric arcs and two radial lines:

| arc | radius | length | care |
|---|---|---|---|
| inner free edge | 150 | 112 | ±1 mm |
| seam (its kerf is the gap) | 200 | 150 (43°) | cut once, steadily; do not file it |
| outer free edge | 250 | 188 | ±1 mm |

- Mark the three arcs from one centre: a strip with a pivot hole and scriber holes at 150, 200
  and 250 mm. The two radial ends are lines through that centre, 43° apart.
- Cut the free arcs and the ends first, the seam arc last.
- R250 (190 / 250 / 300, span 160) and R300 (250 / 300 / 360, span 180) are the two further
  geometries if the stratum is filled later.

### As cut (2026-11-07 to 11-09; lengths and angles approximate until measured)

The pipes and tubes were cut with **two roles per part**, one per end: a square end where a
stub was planned and a shaped end on the other side. That saved material. Fifteen parts:

| part | stock | end 1 | end 2 | length | roles (stratum) |
|---|---|---|---|---|---|
| E101 | Ø101.6 | square | mitre 45° | ~130 | C101 (T pipe circle) / E101 (T pipe cut, 45° = extension) |
| R101 | Ø101.6 | square | square | 250 | the saddle run |
| A101-170, A101-150 | Ø101.6, one 70 mm ring | — | — | 70 high | T swept stiffener |
| E76 | Ø76.1 | square | mitre 20° | ~120 | C76 / E76 |
| A76-170 | Ø76.1, 70 mm ring | — | — | 70 high | T swept stiffener (span ~110 = extension) |
| S76 | Ø76.1 | fishmouth, square | square | 120 | T saddle |
| E60 | Ø60.3 | square | mitre 30° | to measure | C60 / E60 |
| S60 | Ø60.3 | fishmouth, tilted 20° | square | 120 | T saddle |
| S42 | Ø42.4 | square | fishmouth, tilted 15° | to measure | C42 (r 21.2 = extension) / S42 |
| RF50 | 50×100 | fishmouth, square | square | 120 | T box saddle (extension) |
| RF60T | 60×60 | square | fishmouth, tilted 20° | 140 | RR60 (T rect. tube) / RF60T (T box saddle) |
| RF60 | 60×60 | fishmouth, square | mitre 20° | 120 | RF60 (T box saddle) / RM60 (T rect. tube cut) |
| RM50 | 50×100 | square | mitre 30° | 130 | RR50 (T rect. tube) / RM50 (T rect. tube cut) |
| RR80 | 80×80 | square | mitre 15° | 120 | RR80 (T rect. tube) / RM80 (T rect. tube cut) |

- The angles not restated on 2026-11-09 (E76, E60, S42, RM50, RR80) are the planned ones;
  the measurement decides.
- **The pipe parts** each have one shaped end and one flat end: weldgen's tube primitive as
  it is (`base_cut` and a flat top). The cell tries both ends of a tube, so either can stand.
- **The box profiles** each have one cut end, and RF60 has two. The band primitive has none,
  and the regular T rect. tube stratum needs them too, because its parts' free ends are cut:
  FoundationPose registers against the mesh, and the per-point labels use the true shape.
- E101 at 45° is above the 10–40° draws, so one of T pipe cut's three geometries is flagged.
  About 540 mm of Ø101.6 is left, enough for another mitre inside the range if wanted.

**Mitre tilts and stiffener arcs sit inside the generator's draws** (as planned; E101 was cut
at 45°, above):
- The mitre family draws tilts of 10–40°, so E101 was planned at 15°, off the floor.
- The stiffener family draws spans of 120–300 mm and at most a half circle (radius ≥ span/π).
  So the Ø101.6 arcs are 170° (148 mm along the mid-wall) and 150° (130 mm). The Ø76.1 arc
  (170°, 110 mm) is the one below range.

**The flat parts come from the generator, so each real part is a corpus part:**
- A script runs the generator's own layout code for the plate strata and the butt arc: at t = 3
  for the stainless, at the measured t for the thin steel. It keeps outlines that fit the
  measured sheets and, for T and lap, fit on B1, and writes them as 1:1 templates and DXF. The
  fit test matters: a drawn outline can be up to 2.1 times its seam length across (a trapezoid
  whose far edge overhangs both ends).
- The outlines are convex, so every cut is a straight line from edge to edge, with no inside
  corners. The butt arcs (R ≥ 150) are gentle enough for a jigsaw, or a grinder in short passes.
- **The seam edges are the ones that matter.** The template marks them bold. Cut a little
  outside the line, file to it, and check it straight with a steel rule and square to the face
  with a try square. Deburr without chamfering a seam edge.
- The lap overlaps (30–60 mm on P1, 40 on P2 and P3) are 0.27–0.55 of each plate's depth,
  inside the generator's 0.15–0.60.
- Measure after cutting: every edge, one diagonal, and t at 4 points. The truth outline is the
  template's, checked by these; where an edge is off by more than 0.5 mm, the truth uses the
  measured outline.

**How the pipe cuts are made accurately by hand:**
- A small script prints **wrap-around templates** for every non-square cut from the primitive
  that will model it:
  - the mitre's unrolled ellipse, z(φ) = r·tan τ·cos φ;
  - the saddle's fishmouth, z(φ) = R − √(R² − r² sin² φ), and, tilted by θ along the run,
    the cut at h(φ) = [√(R² − r² sin² φ) − r sin θ cos φ]/cos θ along the branch. The
    templates are drawn from the tube primitive's own `base_height`, which takes the tilt
    (a cylinder base cut along any main axis), so the paper and the truth are the same shape;
  - the box profiles' cuts: each point of the profile's outline traced along its axis onto
    the plate plane or the run cylinder, unrolled along the outline.
- Print them at 1:1, wrap them round the pipe, mark, then cut with the grinder and file.
- 3D-print the angle wedges (75°, 110°) and a spare mitre guide on the K1 Max.
- **After cutting, measure what was made:**
  - the pipe end heights at 4 points;
  - the OD at 3 angles;
  - the wall;
  - the RHS corner radius and its outside dimensions;
  - the plate L, W and t.

  The truth is built from the measurements, never from the nominal sizes.

## The configurations

| stratum | 3 geometries | the 6 configurations |
|---|---|---|
| T line | P1, P2, P3 polygons on B1, each at a measured yaw | P1 90°/gap 0, P1 75°/gap 1; P2 90°/0, P2 110°/0; P3 90°/0, P3 90°/2 |
| T pipe (circle) | the square ends of S42, E60, E76 and E101 (C42, C60, C76, C101) on B2 | each at gap ~0.2 (4); C60 and C101 at gap ~1 (2) |
| T pipe (cut) | E60, E76, E101 (45°, flagged) on B2 | each at gap ~0.2 and ~1 |
| T saddle | S42 tilted 15° and S60 tilted 20° (mitred fishmouths, inside the family's 0–30° tilt), S76 square, on R101 | each at gap ~0.2 and ~1 |
| T rect. tube | the square ends of RF60T, RR80 and RM50 (RR60, RR80, RR50) on B2 | each at gap ~0.2 and ~1 |
| T rect. tube cut (extension) | the mitred ends of RF60, RR80 and RM50 (RM60, RM80, RM50) on B2 | each at gap ~0.2 and ~1 |
| T box saddle (extension) | RF50 and RF60 square, RF60T tilted 20°, on R101 | each at gap ~0.2 and ~1 |
| T swept stiffener | 170° and 150° arcs of Ø101.6, 170° arc of Ø76.1, on B2 | each at gap ~0.2 and ~1 |
| corner | P1+P2, P2+P3, P1+P3 (one flat, one standing) | P1+P2 90°, 75° and 90° with gap 1; P2+P3 90° and 110°; P1+P3 90° |
| butt square | P1+P2, P2+P3, P1+P3 | P1+P2 gap 0 / 1 / 3 and misaligned ~1 mm (0.3 t); P2+P3 gap 0; P1+P3 gap 1 |
| lap | P1, P2, P3 on B1, each at a measured yaw | P1 overlap 30 / 60, P1 30 with a 1 mm shim, P2 40, P2 40 + shim, P3 40 |
| edge | T1+T2, T2+T3, T1+T3 | T1+T2 flush / shifted 5 along the seam / gap 1; T2+T3 flush / shifted 5; T1+T3 flush |
| butt arc (1 geometry, 3 configurations) | the R200 pair | concentric (gap = the kerf, ~1–1.5); one plate moved ~0.7 mm toward the other (≈ 0.5); moved ~0.7 mm away (≈ 1.9) |

**Fit-up:**
- gaps from feeler gauges, or shims at 3 points under a standing part; angles from the printed
  wedges;
- **inside the generator's gap ranges:** the plate strata draw 0–2 mm with a tail to 3, the
  curved T families 0.1–1.2 and the butt arc 0.3–2.0. So the curved T fit-ups are ~0.2 and ~1
  (shims), never contact, and the butt arc the kerf (~1–1.5), ~0.5 and ~1.9. Moving one plate
  0.7 mm changes the gap by 0.7 in the middle and 0.65 at the ends (a 43° span);
- **measured afterwards** (feelers at both ends, a protractor) and stored as measured.

**Speed-ups at capture:**
- **Swap parts, not bases.** Capture all the B2 configurations in one block and all the B1 ones
  in another. Change only the standing part while the base stays clamped, and reuse the base's
  registration.
- **Change the fit-up in place.** The gap 0 → gap ~1 variant is a shim under the same placement:
  re-register only the moved part.

## Capture and truth, per configuration (~12 min)

1. Place the parts, set the fit-up, record what was set (2–5 min).
2. Register each part with the cell, as for any assembly: aim, capture, click, FoundationPose →
   ICP, save (2–4 min).
3. `refine_pose` with `mv_n_views` 5: the planned close views (0.40 m) and the joint refinement
   (2–3 min). It already saves `multiview/<stamp>/` (organized clouds, camera poses, extrinsic
   sha1).
4. **These 5 views are the record.** They sit at the near end of the synthetic standoff range
   (300–1200 mm), because the camera is on the wrist. This is stated as such, and the twins use
   the same camera poses.
5. `label_real_scan.py` builds the truth:
   - the measured primitives at the refined poses;
   - weldgen's D4 rule, giving `scene.json` and `seams.npz`;
   - one `cloud.npz` per view (`tier: 3`) and one fused multi-view cloud, with `object_id` per
     point from the parts' true-shape distance (`part_shapes`, within 3 mm);
   - `provenance.real`: ICP residuals, the refinement diagnostics, the measured fit-up, how the
     parts were fixed, the alloy and surface condition, and the extension flags;
   - **the flags come from a table** of the generator's draw ranges, each row citing its source
     line. A test samples every family and checks that each draw falls inside its row. A value
     is flagged only when it is out of range by more than its measurement uncertainty.

**One folder per configuration, three tiers in it**, the layout the rendered set already uses.
`render_tier2.py` writes `views/<k>/` and `render.json` beside the scene's tier-1 files, which it
only reads. A real configuration's folder holds:
- **tier 1, the analytic model:** `scene.json` (every part as a primitive with its measured
  parameters and its pose; the cameras; the tacks) and `seams.npz` (the exact seams). Next to
  them goes `cloud.npz`, the analytic twin cloud from the real camera poses;
- **tier 3, the real frames:** `real/<k>/`, with the same file names as `views/<k>/`: `rgb.png`,
  `depth.png`, `depth_valid.png`, and `mask_seam`, `mask_tack` and `mask_object` projected from
  the truth by the generator's own mask code. `view.json` holds K and the camera pose from the
  kinematics and the extrinsic;
- **`real.json`:** provenance and the measured uncertainty;
- **tier 2, later:** the renderer can render the same folder into `views/<k>/` (the tier-2 twin)
  without touching the other two.

A loader written for the rendered set therefore reads the real set unchanged, and every real
frame comes with exact masks.

**The truth's uncertainty is measured on subsets, not assumed:**
- **Repeatability:** on ~10 configurations, capture and register again without touching the
  parts. How far the seam moves is the repeatability.
- **Touch bound:** on ~6 configurations, the pen touches 6–10 points on each part's faces near
  the seam. Their distance to the registered surfaces is the bound. This is the cell's existing
  contact tooling, used for evaluation only, which replaces the AprilTag board of the old plan.

## Software to write first (days 2–4, in parallel with the cutting)

0. **`export_templates.py`** (planned as `export_cnc_dxf.py` for the router): the generator's
   outlines (plate strata at t = 3, edge pairs at the thin steel's measured t) and the
   butt-arc pairs, nested onto the measured sheets. It writes:
   - 1:1 PDF templates to glue on the sheet, tiled on A4 with alignment marks, the seam edges
     bold and labelled, part ids, and a 100 mm scale bar to check the print;
   - the same outlines as DXF in mm, for a laser-cutting shop if hand cutting fails (ezdxf is
     not installed, so the script writes plain DXF itself);
   - a parts table with their primitives.

   Needed on day 1, because the sheet cutting is the longest single job.
1. **`make_real_parts.py`:** a table of measured dimensions → weldgen primitives (prism, slab, tube
   with a base cut, a closed rounded-rect band with a cut at either end (plane or cylinder;
   new, see As cut), an arc band). It writes the PLY meshes, the
   registry entries and the server's `CAD_DIR` copies. No CAD drawing at all.
   - The cell's mode A takes prism faces since 2026-10-27.
     - Before, `_face_corners` read slab faces only, and a prism's side face raised
       `ValueError`.
     - `test_prism_standing_plate_yields_its_two_fillets` covers a prism standing on a slab.
     - Prism corner, butt, lap and edge pairs are untested in the cell: run one of each on
       the pilot day.
2. **The templates script:** the mitre and fishmouth wraps, as PDFs at 1:1.
3. **`label_real_scan.py`**, tested on a synthetic "fake scan" (a tier-1 scene made to look
   like a capture).
4. **A QA view:** the truth seams over the fused cloud, and the residual per part. Reject
   configurations above threshold.

## Schedule (≈ 9 working days)

| day | work |
|---|---|
| 1 | `export_templates.py`; a hand test cut in the 3 mm 304 (a 100 mm straight edge and an R200 arc, through): time per edge, straightness after filing and disc wear decide hand or laser shop; measure the stock; scan a raw pipe stub and a plate (specularity go/no-go); print the templates and wedges |
| 2–3 | the sheet cuts by hand (≈ 80 straight cuts and 3 arcs: ≈ 10 m of 3 mm, ≈ 4 m of thin); the pipe and RHS cuts; deburr and measure; generate the parts and copy them to the server |
| 2–4 | the scripts above, with tests |
| 4 | pilot: 3 configurations end to end (T pipe circle, T line, butt square), through the seven methods |
| 5–7 | capture the 63 configurations, ~21 per day; the 12 extension ones once the cell models their cut ends (todo) |
| 8 | the repeatability and touch subsets; QA; re-captures |
| 9 | benchmark the real scenes and their tier-1 twins (same primitives, poses and camera poses); the first `notebooks/17_real_subset.ipynb` table |
| later | the tier-2 twins on the desktop (same folders); growing to 10 configurations per stratum |

## Risks, and what to do

- **Specular stainless.** If the raw depth leaves the parts too sparse to register (pilot, day
  1), use a removable matte scanning spray and record `surface: sprayed`. Scan a raw subset (one
  configuration per stratum) anyway: the drop-outs on metal are themselves a result.
- **Hand-cut accuracy.** The truth uses the measured cut, so a rough cut costs fit-up quality,
  not truth accuracy. Spare stock allows a re-cut.
- **Saddles.** If fishmouthing by template fails twice, ask the workshop for a pipe notcher, or
  drop the stratum and say so.
- **Hand cutting 3 mm 304.**
  - Use thin (1 mm) stainless ("inox") cutting discs, kept for stainless only, so no carbon
    steel is smeared onto it (rust spots).
  - Cut slowly, without pressing, so the edge does not overheat (it work-hardens and
    discolours).
  - A hand cut wanders, so cut outside the line and file to it.
  - Wear a face shield, gloves and ear protection. Keep the sparks off the camera and the robot.
  - The day-1 test cut decides. If a seam edge cannot be made straight to about 0.3 mm (a
    feeler under a steel rule), send the DXF to a laser-cutting shop for the polygons and the
    arcs.
- **The thin carbon steel.** It rusts quickly: keep it dry, wipe it before capture, and record
  its surface condition. Check each plate on the table: one that rocks by more than about
  0.5 mm is not a flat slab, so flatten or re-cut it. Tin snips bend thin sheet: cut seam
  edges with the grinder, or snip outside the line, file to it and flatten. A nominal 2 mm sheet
  can measure over 2.0, the edge-joint limit: the measured value goes into the truth, and the
  flag decides.

## Needed from you before day 1

*Answered on 2026-10-27: 1–2 mm high-carbon steel sheet is available. On 2026-11-05: the
lab's router may not cut steel, so everything is cut by hand with power tools.*

- The size and number of the 3 mm sheets, so the templates can be nested on them.
- The thin steel: which gauges exactly (both 1 and 2 mm?), and the sheet size.
- Which power tools exactly: an angle grinder (disc size?), a jigsaw, a metal chop or band saw,
  files?
- Whether a matte spray is acceptable if the raw scans fail.

**The same parts also serve the thesis cell:** registration and tack marking on metal, and the
advisor's one to three real tacks.
