# Thesis notes: what we ran into, measured and learned

A running log of specific experiences in the welding cell, kept as raw material for the
thesis. Each entry has three parts:

- **What happened:** the symptom.
- **Evidence:** the numbers.
- **What we learned:** the lesson.

Newest first. Code and procedures live in the README (§14 for placement accuracy) and in
the plans under `notes/`; this file keeps the story and the numbers.

---

## 2026-12-30 (evening): The base under pipes laid by its outline, and a corner that stood ON the plate

**What happened.** Two faults repaired offline, 16 recordings made again from their own images. (1) The outline step now also lays the
base under a scanned pipe or arc. (2) The first corner (P2 on P1) was placed the natural way, P2 standing ON P1 flush with its edge;
the instruction asked for "beside it on a 4 mm spacer", which is how the generator builds a corner, and the software assumed it. It moved P2
out by one plate thickness.

**Evidence.**

| | before | after |
|---|---|---|
| base beside the real one, 15 recordings (photos, colour edge) | up to 14-17 mm, up to 5 deg | 0.4 to 1.9 mm, up to 0.8 deg |
| their weld seams | | moved 0.2 to 0.7 mm (median), tacks unchanged |
| corner P1+P2: depth against model | 4.2 mm | 1.5 mm |
| corner P1+P2: seam | on the rim | 4.3 mm further in, where P2's inner face meets P1's top |

Three details mattered. The outline decides only the place IN the plate's plane; taking its "level" as well turned a base on a block by up
to 1.4 deg against the depth and made the mitred RM50 (at the torch limit) unweldable again. Points of what stands on the plate are left out
view by view. And the fixture's clamps, 3 to 10 mm high for most of their length, had been counted as uncovered plate: P1 lay right and was
refused at 76 %; raised patches that somewhere rise above the plate no longer count.

A corner's standing plate is now taken as ON the flat one when its middle is inside the outline (2 mm when flush) and as BESIDE it when outside.
The inside fillet is the same weld as the generator's, one thickness further in; every such record carries a flag that says so. The outer
face is flush, so the generator's second (outside) corner weld does not exist here.

**What we learned.** An instruction that needs a spacer will be read as "put it on the corner". It was easier, and more robust, to teach the software the
natural placement than the operator the generator's. And a check that refuses must know the fixture: a clamp as thick as the plate looks like plate.

## 2026-12-30: All seams were there, but some base plates lay beside the real one

**What happened.** A check of all 24 recordings (17 rebuilt, 7 new: RM50 mitred again, three arcs, three standing plates). Each has
a weldable seam, tacks and non-empty masks in every view. Drawn on the photos, though, the base's outline lay beside the real plate in
some of the pipe and arc recordings.

**Evidence.** Base against the photos (steel/wood colour edge, all views) and against the height map of the stored planned views:

| | sideways | turned |
|---|---|---|
| T_circle S42 | 14 to 17 mm | 1 deg |
| T_rounded_rect_cut RM50 | 2 mm | 4.4 to 5 deg |
| T_rounded_rect_cut RR80, T_ellipse E76 | about 5 mm | up to 1.8 deg |
| the other 11 pipe/arc recordings | 0.6 to 4.5 mm | up to 2.6 deg |
| the 3 standing plates | 0.6 to 1.3 mm | up to 0.2 deg |

Height and tilt of the base are right (within 1.1 mm of the depth), so the seams are not affected: the closest seam point is 14.6 mm
from a rim. The base's pose and its part of `mask_object` are. Cause: point matching hardly sees a 4 mm plate's place in its own plane,
and the step that lays a plate by its outline (`plate_outline.py`) only runs when EVERY part is an exact plate. Run on the base
alone (scratch only) it corrects 10 of 15; the other 5 all stand on the ~50 mm block (8 of the 18 do) and pass too once the pipe's own points
(more than 3 mm above the base) are left out.

The standing plates' real angles, from plane fits to the depth, agree with the poses to 1 deg: P1 "90" stood at 83 deg on its 163 mm
edge (not the 225 mm one), P1 "75" at 81 to 82 deg, P2 "90" at 87 to 88 deg.

**What we learned.** The quality number (depth against model, 1.0 to 2.3 mm) cannot see a flat plate shifted in its own plane. The
outline on the photo can; it belongs in the check of every recording.

## 2026-12-30: The recordings rebuilt from their own images, and one pipe was facing the wrong way

**What happened.** The 17 recordings that stay were made again offline from their stored views with the corrected
refinement. No robot, no new capture: about 25 s each.

**Evidence.** Every record has exactly one closed, weldable outside seam and no empty mask. The pipes on the plate moved 4 to 8 mm
up (RM50 upright 6 mm down), the seams 0.3 to 1.4 mm (median). E76 upright also turned 45 deg about its own axis: a round
pipe on its square end looks the same from the side at any spin, only its cut top shows it. The refinement's check
for such look-alike poses (points one pose explains and the other does not) gave 1.8 mm against 5.8 mm, and the photos
agree in all ten views: the new outline follows the cut top, the old one crosses it. The usual quality number did not show it:
1.49 mm before, 1.39 after.

**What we learned.** Keeping the raw views of every recording made a refinement fault a 5-minute repair instead of a
second day at the bench. And a wrong spin again hid behind a good fit number, as with S42 upside down and the S76 saddle.

## 2026-12-29: The table under the base disappeared, and pipes sank into the plate

**What happened.** RM50 standing on its 30 deg mitre gave no seam and no tacks. Looking for the reason showed three
separate things: that joint really is at the limit of the torch rule, the refined poses of 9 of the 13 recordings on
the new 4 mm base had the pipe 3 to 9 mm inside or below the plate, and the seam extractor broke at sharp corners.

**The sunk pipes: a change with a hidden side effect.** The refinement treated a part as resting on the table only
when it was HELD at its saved pose. The 0.8 mm base was held, so it had the table under it. The 4 mm base can be
measured and was no longer held, and the table went with the hold. A 4 mm plate judged alone shows at most 2 mm of
overlap, and a point past its middle is pushed out at the BOTTOM. The usual quality number did not show it: depth
against the models read 1.4 to 1.9 mm in those records, as in the good ones.

**Evidence.** The measured upper edge of the seven upright pipes stood 1 to 5 mm below the height of a pipe standing on
the plate; the poses had it up to 9 mm too low. Replaying the captures with the table back:

| Recording | Foot against the plate, before | After | Fit error (rmse), before | After |
|---|---|---|---|---|
| S42 upright | -6.4 mm | 0.0 mm | 1.89 mm | 1.72 mm |
| E60 upright | -8.8 mm | -0.3 mm | 1.30 mm | 1.21 mm |
| E76 upright | -8.0 mm | +0.3 mm | 1.55 mm | 1.44 mm |
| E101 upright | -4.4 mm | +0.5 mm | 1.06 mm | 0.86 mm |
| E60 tilted | -4.0 mm | +0.9 mm | 1.70 mm | 1.62 mm |
| E76 tilted | -3.4 mm | +0.6 mm | 1.67 mm | 1.57 mm |
| E101 tilted | -5.3 mm | +0.2 mm | 1.18 mm | 0.90 mm |
| RF60T upright | -3.4 mm | +0.4 mm | 1.73 mm | 1.63 mm |
| RM50 upright (floated) | +6.4 mm | touching | 1.56 mm | 1.56 mm |

The seam labels moved much less than the pipes, 0.3 to 1.4 mm (median, per recording), because the seam is the wall
continued to the plate, whatever height the pipe has.

**RM50 floated instead.** Nothing in the fit pulls a pipe down, and its height hangs on a 2 mm rim. The photos and the
measured upper edge both had it on the plate. When the parts are known to touch, a floating part is now lowered until it
touches (`stand_on_plate`), in height only.

**Why the lean is not corrected.** Turning RM50's cut flat onto the plate (2.5 deg) makes the seam weldable, so it was
tempting. Checked against the colour photos, forcing the pipes flat made the outline fit worse for most of them (S42:
2.9 to 4.3 px). Fitted to the photo edges alone, RM50 still sat 1.7 deg off flat. Neither sensor is good to better than
1 to 2 deg here, and the ends of scanned pipes are partly the scanning software's. The lean stays as measured.

**The joint at the limit.** The torch rule needs about 60 deg on the leaning side. RM50 was cut at 30.4 deg, so flat on
the plate it would have 59.6 to 60.1 deg; the refined pose has 57.6. The verdict (18 % of the seam blocked) hangs on a
degree nobody can measure here. E60 at 30 deg sits on the same edge, and came out weldable.

**Decision (the user, 2026-12-30): tilted E101 is out of the test set, RM50 is recorded again pressed flat.** E101's cut measures
36.6 deg and RM50's 30.4. The generator throws away every scene without a weldable seam, so the synthetic tiers hold none,
and a method cannot be scored on the difference. The list is 44 configurations. The limit is the torch cone
(30 deg half angle at 15 mm, our own number, not a standard's): 26 deg would pass both, but would change the verdicts of
the finished tiers. Lesson: check a part's cut angle against the generator's limits BEFORE cutting it, and take the cone
from a real torch's data sheet, not from a round number.

**The extractor.** (1) RF60's scanned corners turn 50 to 73 deg between neighbouring seam points, about the 60 deg that
pieces of one seam may turn: its seam came out in two or three pieces in three recordings. Pieces are now joined when
they lie on one wall, face the same way and close a loop. (2) The check that a wall continues 12 mm up walked in a
straight line; on a leaning round pipe the surface curves away, it read 11.6 mm, and a whole seam was dropped. All 19
recordings now give exactly one closed outside seam and one closed inner one.

**What we learned.** A switch that does two things (hold the part, and know what is under it) breaks the second when the
first is turned off. A quality number averaged over the image can miss a part that is 9 mm out along a direction where
little is seen; the fit-up along the seam showed it at once, and the recorder now warns on it. And a correction that
gives the wanted result still needs an independent check: the photos refused the convenient one.

---

## 2026-12-29: Seams between plates, and a hidden plate that point matching pushes sideways

**What happened.** The seam extraction for scanned parts continues a wall down to a surface. That covers a plate
standing on another one, not corner, butt, lap and edge joints. Eighteen of the 23 plate configurations gave no
seam. The new method was easy to verify with exact poses; simulating the whole chain then showed that the poses
themselves were the problem.

**The method.** The cut plates are exactly their drawings, so the generator's own shapes and rules apply. The
registered poses only decide which joint it is. The plates are then brought into the contact that joint has, and the
generator's rule gives the seams, the refused candidates and the tacks, with the table as a fixture. The record
keeps the pose before and after the contact step (`plate_joints.py`).

**Evidence: with exact poses.** All 23 configurations: the right joint, the seam within 0.01 mm of hand-written weld
lines (1.3 mm on the open side of a tilted T, by construction). With 1 mm and 0.4 deg of pose noise, 40 draws each,
the joint is always right and the seam moves about 1 mm (95 %: 1.4 to 2.7 mm).

**Evidence: with simulated captures** (five views, noise like the bench camera's, one-view errors of 2.5 mm and
1.2 deg per axis; 69 runs, three per configuration). Sideways error of the refined plates, largest of the runs:

| Joint | Point matching | With the outline step |
|---|---|---|
| T | 3.3 mm | 1.4 mm |
| Corner | 5.2 mm | 1.2 mm |
| Butt, straight | 5.4 mm | 1.5 mm |
| Butt, arc | 7.8 mm | 0.9 mm |
| Lap | 8.6 mm | 1.5 mm |
| Edge | 16.0 mm | 2.1 mm |
| Joint named correctly | 68 of 69 | 69 of 69 |
| Both plates accepted | 65 of 69 | 69 of 69 |

The seams then lie 0.8 to 1.5 mm (median) from the truth, 3.5 mm at worst, on a T. About 1 mm of it is the camera
bias put into the simulation.

**Why point matching fails here.** Measured points beside an edge pull the plate outwards. Normally the opposite edge
pulls back by as much. When the other plate hides that edge, nothing does, and the plate slides 7 to 19 mm. The
refinement still ACCEPTED it: the fit is good everywhere the plate is visible.

**The repair.** All views are merged into one height map over the table. The outlines are laid where the 4 mm and 8 mm
steps fit best, trying each plate as the upper one (`plate_outline.py`).

**Evidence: a plate registered on its other face.** 24 simulated scenes. Turning a plate that lies as registered costs
1.0 to 1.56 times as much as leaving it; for one on its wrong face the ratio is 0.82 or less. The limit is 0.93, and
all 15 wrong faces were found and turned, none of the others.

**Evidence: which plate on top.** With the smaller plate underneath it is hidden almost completely and no method can
place it. In the edge joints the smaller plate goes on top, and the lower one is registered before it is covered.

**Limits.**

- Simulated only. No plate capture from the cell has been through it.
- A look-alike plate is caught only when its outline differs enough: T1 for P3 is reported, P3 for T3 is not.
- A plate placed by its outline is set level when it is within 1.5 mm and 1.2 deg of level, so the gap between two such
  plates is not a measurement. On a T, the reported fit-up is the registration's error, not a gap in the metal.

**What we learned.** A good fit score says the visible part fits. It says nothing about the direction that only the
hidden part would fix. This is the third case after the pipe saved end for end and the spin of a cut pipe, and the
answer has the same form each time: find evidence that does depend on that direction.

A mistake of mine worth keeping: the check of T2 reported a pose "58 mm wrong" that was right. T2 is a parallelogram,
and half a turn puts it onto itself. An error measure needs to know the part's symmetry, exactly like the method.

---

## 2026-12-29: The 4 mm plates are cut, and a renamed file that nothing would have reported

**What happened.** The plates came out of the laser and were measured. Their CAD files went into the cell's
models folder as `BASE`, `P1`-`P3`, `T1`-`T3`, `R150`, `R200`; the 0.8 mm scans moved to `models/08mm_parts`.

**Evidence: the cut.** Base: 0.3 mm over in both lengths (220 x 160 nominal). Width of both arc bands: 49.8 mm
(50 nominal). Measured with a tape measure and a cheap caliper. A wrong kerf setting would make every outer size
wrong in the same direction; here one is over and one is under, so part of it is probably the measuring tools. At
0.1 to 0.15 mm per side it is far below the registration (1 to 2 mm), so the CAD files stay the models.
The thickness is 4 mm on all parts (measured by the user the same day), as in the CAD.

**Evidence: the seams, offline.** P1 (90 and 75 deg), P2 (90 and 100 deg) and P3 (90 deg) standing on the base:
two open weldable fillets each, 158 to 223 mm long (seam edges 225, 160 and 180 mm), 4 to 6 tacks.

**Evidence: the rename.** The configuration list and the fitted base shape still used `base_plate_4mm`. The node
reads the installed copy of the models folder, which had none of the nine new files. It does not stop for a part it
does not have: it loads its start model (an arc) instead. Four tests failed and two skipped without a word, because
they looked for the 0.8 mm base in its old place.

**What we learned.** A part's file name is its identity in five places: the recognition library, the installed
models, the configuration list, the fitted shapes and the tests. The capture script now compares the list with the
folder the node really reads, and stops before the first part is placed.

---

## 2026-12-23: The rendered set is complete, the camera gets its real name, and the two own extractors on the new benchmark

**What happened.** Tier 2 was rendered from the start on the reconstructed tables with clutter. Then
everything that still described the September benchmark was brought to the new one: the paper's working
copy, the two own extractors, the dataset report, this thesis.

**Evidence: the rendered set.** 4200 scenes, 42,000 frames, every image read back. A first full render
was rejected on sight (too bright, too shiny, painted parts). The second one took its ranges from a
scale the user picked from, checked against 355 frames of the cell: the parts' level is 30 / 73 / 143
(5 / 50 / 95 %) against 23 / 65 / 123 on the real parts.

**Evidence: the sensor that sees nothing.** Found while making a figure: a fused cloud with a hole where
the parts should be. The renderer starts every view at 300 mm; the `stereo_poor` profile is blind
below 400 mm. In a sample of 43 of its scenes, 71 % of the views have valid depth on under a tenth of
the parts. It concerns 1026 of the 4200 scenes. The clean depth is stored and complete, so only the
validity mask is useless there. Every check had passed: they test the clean depth.

**Evidence: the repair, the same day.** The cell's own rule was used: the D435 is blind under 28 cm and is used
from 30 cm.

- Starting the distance at the sensor's minimum would not have been enough. It is measured to the point the
  camera aims at, and the parts reach towards the camera: in a test on 86 scenes, 45 % of the views would
  still have had more than half of the parts blind. The rule is now on the nearest point of the parts.
- The D435 scenes had it too, milder: some point under 30 cm in 69 % of the drawn views, half of the parts blind
  in 21 %. Both groups were rendered again, 2495 scenes in about five hours.
- Depth on the parts in the drawn views, median: `stereo_poor` 99 %, `d435` 98 %. The first view of a scene is the
  benchmark's own camera and stays: 35 % and 86 %.
- Counting the result found 2 frames of 42,000 with an empty object mask. One was a first view, and the twin gate
  had passed it with not one part pixel: its agreement also counts the points that neither tier sees.

**Evidence: the name.** The camera is a D435; the noise profile was called `d435i`. The scene ids hash
that name, so a plain rename would have renamed 2129 scenes. The hash keeps the old spelling, and no id moved
(checked on all 28 presets and all 5880 scenes).

**Evidence: the two own extractors** (840 scenes, 14 strata; median F1 per stratum, 3 mm):

| | full view | single view |
|---|---|---|
| seam finder, mean of the strata | 0.81 | 0.62 |
| strata where it beats the best of the seven | 0 | 8 |
| footprint method, strata where it matches or beats it | 2 | 3 |
| edge joint, seam finder, October to now | 0.31 to 0.67 | 0.46 to 0.52 |
| edge joint, footprint, October to now | 0.44 to 0.72 | 0.00 to 0.34 |

- The seam finder has the lowest path error of all nine methods on 10 of the 14 strata (0.20 to 0.43 mm).
- On the two new box strata both do well (0.80 to 0.90); of the methods that are not given the
  model, the best reaches 0.76 and 0.71.
- Seven strata are the same scenes as in October; 28 re-runs gave the same numbers.

**Evidence: the paper.** Bringing it to the new table showed three sentences that were already wrong in
the submitted version: the run time ("under 4 s", the registration takes about 5), "both curved butt
strata" (there is one), and thickness and gap ranges "from the standards" (most are ours).

**What we learned.**

1. *A method can fail on the benchmark's own mistake.* The edge joint looked like both extractors' weak
   point. Most of it was the 1 to 2 mm plate that a wrong citation had fixed.
2. *Look at the data, not only at its checks.* 42,000 frames passed every gate; one picture of a fused
   cloud showed the blind sensor. The gates tested the depth, nobody had tested what the mask left over.
3. *A name inside an identifier is not a label.* Separate the two, or a spelling correction becomes a
   regeneration.
4. *An agreement score needs something to agree on.* Where most points are hidden in both, two empty answers agree
   to 0.91. Ask for the recall of what should be seen as well.
5. *Put a limit on the quantity that matters.* The sensor's minimum was a limit on the camera's distance to its aim;
   what counts is the nearest point of the part.
6. *Show a scale, then render.* The rejected render cost hours of machine time; picking values from a scale of example images took one message.

---

## 2026-12-28: The held 0.8 mm base in all 16 recordings that stand on it

**What happened.** The new 4 mm base (220 x 160) raised the question whether the profile configurations have to
be recorded again. B2 (200 x 200 x 0.8) is unchanged, and the six saddle configurations use no sheet. So the
question is how well the held one-view pose of B2 fits the sheet the planned views measured.

**Evidence.** Measured surface against the model's top face, planned views only, robust plane fit. Height error:
-1.9 to +0.6 mm in 15 of 16 recordings, tilt error 0.19 to 0.93 deg. One outlier: T_circle E101, +4.5 mm (corners
+2.9 to +6.2 mm). The single views of one recording disagree by 1.5 to 4.2 mm, so about 1 mm is the limit of
what this check can tell.

**What we learned.** Nothing has to be recorded again for this: height and tilt can be corrected offline from
the stored views. E101 is the one to look at first after the correction.

---

## 2026-12-28: Making small plates bigger made four plates look alike

**What happened.** For the 4 mm sheet, P3 and T3 were to grow by 50 % and one of P1 and T3 to change, because
their shapes were nearly the same. Scoring all pairs before cutting showed a second effect: size had been what
told the small plates from the large ones.

**Evidence.** Likeness = shared area / joint area of two outlines at the best turn, shift and flip.

| pair | before | P3, T3 +50 % | new P1, T1, T2 |
|---|---|---|---|
| P1-T3 | 0.37 | 0.81 | 0.60 |
| P1-T1 | 0.87 | 0.87 | 0.49 |
| P3-T1 | 0.46 | 0.88 | 0.67 |
| T1-T3 | 0.41 | 0.87 | 0.73 |
| P3-T3 | 0.84 | 0.85 | 0.85 |

The new P1 and T1 are draws of the generator's own outline sampler, the least alike of 700.

The cell's PPF classifier on simulated depth images (`ppf_tablesim.py`, 0.6 m, 4 mm plates lying flat, 9 models in
the library, 8 views per plate, two seeds):

| part set | P1 | P2 | P3 | T1 | T2 | T3 | all |
|---|---|---|---|---|---|---|---|
| only P3, T3 enlarged | 5 | 6 | 3 | 1 | 1 | 2 | 18 of 48 |
| the new set | 8 | 6 | 4 | 7 | 6 | 5 | 36 of 48 |
| the new set, T3 at +25 % | 8 | 6 | 7 | 6 | 6 | 3 | 36 of 48 |

Matching the segmented outline (laid on the plane fitted to the points) against each CAD outline: 108 of 108 for the
new set, 36 each with the exact mask, 4 px too large and 4 px too small. Simulation only: no reflections, no real masks.

**What we learned.** Look-alikes can be measured on the drawing, before anything is cut. A set of parts has to be
judged pair by pair after every change, not part by part. The outline score found the right problem but not the right
fix for T3: it promised a gain from +25 % that the classifier did not show. And a flat plate gives PPF little but
its outline, so the outline itself is the better feature for it.

---

## 2026-12-21: The generator's fix list: a limit that was ours, a regeneration in parts, and what it moved

**What happened.** The edge joint's `t <= 2 mm` cap was written as a standard's limit and was the
generator's own. That started a list of seven fixes to `weld_generator` (todo, 2026-12-16). All
seven are done in the code and in the scenes; the renders of tier 2 are not finished (todo).

**Evidence: the limits.** Every draw range was traced to its source
(`weld_generator/docs/LIMITS.md`). Nine more citations did not hold as written. Decided and fixed:

- the edge joint draws 1 to 12 mm and carries no ISO 9692-1 row;
- the straight T draws 70 to 100 degrees, the range of the fillet rows (it was 60 to 120);
- the row label is recomputed for T, corner, lap and butt;
- a butt's quality level has no gap term (ISO 6520-1 no. 617 is a fillet's);
- the arc butt took the band's in-plane width (50 to 123 mm) as its thickness: fixed;
- the grooved sampler drew the groove for the thinner plate and built both at the other's thickness: fixed;
- the hollow sections follow EN 10219-2 (corner radius) and EN 1993-1-8 section 7 (saddle ranges);
- the tilted pipe draws 10 to 30 degrees: above 30.6 the torch rule let nothing through.

**Evidence: the regeneration, in parts.** Five strata were drawn again under new ids (T line, edge,
grooved butt, tilted pipe, box on a plate), two are new (a mitred rectangular tube on a plate, a
box profile coped onto a pipe), and seven kept their scenes and took corrected labels and an
ISO 2553 symbol per seam.

| corpus | scenes | rebuilt | new | relabelled |
|---|---|---|---|---|
| tier 1 `bench_phase4` | 840 | 300 | 120 | 420 |
| its fixture twins | 761 | 405 rebuilt or new | | the rest |
| tier 2 `train_v1` | 4200 | 1500 | 600 | 2100 |

Every scene verifies; tier 1 passes its two gates (D28 at 0.34, D34). The seven-method table was
recomputed for the changed strata (315,840 rows, no failed chunk) and notebook 15 re-run.

**Evidence: what moved in the comparison** (median F1, oracle stage, full view):

- the seven kept strata: nothing. The grooved butt and the tilted pipe, drawn again: at most 0.07;
- the edge joint on 1 to 12 mm plate: registration 0.36 to 0.63, slicer 0.37 to 0.50, crease
  detector 0.63 to 0.52, region grower 0.72 to 0.58;
- `lit-ppf` on angle joints: 0.62 to 0.03 in September, 0.63 to 0.50 now. The collapse was its
  15 degree gate meeting the 60 to 70 degree band; inside 70 to 100 it loses only below 75;
- new, read per stratum: the crease detector returns nothing across a root gap above 1 mm
  (204 of the 360 straight scenes);
- the box profiles are where `lit-quadric` stops leading (0.51 to 0.71).

**Evidence: the rest of the list.**

- Clutter is an option of the tier-2 render (26 CC0 models, offcuts and magnets made in code).
- The "24 missing frames" are 23 views in six scenes whose cameras the main draw could not place;
  a retry rule draws them at the next render.
- `fuse_views.py --check` on three rendered scenes: fused points lie 0.30 to 0.37 mm (median) and
  0.63 to 0.76 mm (95 %) from the stored surface.

**Evidence: the background.** The tier-2 render laid a photo on a plane; from any camera but the
photo's own it is stretched, and the professor saw it. The table is now reconstructed from a video
walk-around with two ChArUco boards (camera poses by COLMAP, scale from the boards, heights by our
own stereo on the GPU) into a textured height-map mesh. Two tables are kept (the cell table, the
workshop bench); a plain plywood bench gave no heights and desks with loose metal were dropped.
Objects above 40 mm are removed and the table top is flattened: the reconstruction of a flat
table rose by up to 8 mm across it. The lab's two sweep panoramas were wrapped around the whole
sphere at 2048 px; they are now placed at their own angles from the 11,900 px originals.

**What we learned.**

1. *A limit needs its source beside it.* One wrong citation hid nine others. The table of ranges
   with a source line each, and a test that samples every family against it, is what catches the next.
2. *Ids from the resolved config made a partial regeneration possible.* A stratum whose preset did
   not change kept its scenes, its renders and its rows; only what changed was paid for.
3. *A redraw is a measurement.* Two strata drawn again with almost the same rule moved by at most
   0.07: that is the noise a difference between two versions must exceed.
4. *Pooled covariate plots mislead.* The sampling-density "effect" of September was the root gap;
   it showed only per stratum.
5. *A wall-clock column is only comparable within one run.* The December rows were timed on a
   loaded machine, about ten times slower: one scene stored at 2.0 s took 0.16 s alone.
6. *Long jobs must survive a power cut and a pause.* Two mains cuts and one pause interrupted the
   run; indexes written at the end only, and frozen jobs killed by their shell, cost hours until
   the scripts reused finished seeds and wrote atomically.
7. *A background sphere has no distance.* Sharp panoramas show what a metre from the phone looked
   like at that size behind the table; shoot them from open floor.

---

## 2026-12-17: Pipes standing on their cut end: a hidden spin, a sunk branch, and a seam extractor that lost its acute side

**What happened.** The user saw 3 tacks and no seam line on two saddle records (S42 and S76 on
the run pipe R101). All ten records so far were checked against their twins (the same
configuration made of fitted primitives). Every pipe that stands on its CUT end (the three
saddles, the three tilted mitres) was wrong; the four pipes standing on their square end
were right.

**Evidence: the cut end against what it stands on** (gap along the cut's rim, as recorded):

| record | gap along the cut | spin that rests it evenly | after it |
|---|---|---|---|
| T_saddle S76 | -10.2 .. +13.1 mm | 51 deg off | range 1.5 mm |
| T_ellipse E60 (30 deg mitre) | -1.2 .. +17.4 mm | 34 deg off | range 2.5 mm |
| T_ellipse E76 (20 deg) | -2.6 .. +3.7 mm | 14 deg off | range 0.9 mm |
| T_saddle S42 | -5.3 .. -0.5 mm | 16 deg off | range 1.1 mm, but 2.6 to 3.7 mm INTO the run pipe |
| T_saddle S60 | -4.7 .. -1.0 mm | 6 deg off | range 1.6 mm, 2.1 to 3.7 mm into the run pipe |
| T_ellipse E101 (36 deg) | -1.1 .. +1.2 mm | 1 deg off | range 1.6 mm |

**Three causes.**
1. *The spin is invisible.* A round pipe looks the same at any spin about its axis except
   at its ends, and the cut end is hidden in the joint. FoundationPose's one-view pose, the
   twin check (which judges by what the views see) and the refinement left it 6 to 51 deg
   off; the twin check made E60 worse (it turned it 45 deg on weak evidence). The cut was made
   to fit what it stands on, so the spin that makes the gap along it most even is the
   physical one - what `curved_seams.settle_cut_spins` already did for registered parts.
2. *A branch sank through the run pipe's wall unseen.* R101's wall is 2 mm, so a point inside
   the wall is at most 1 mm deep, and the 1 mm overlap rule never fired: S42 and S60 sat 3 to
   5 mm into the pipe. The same blindness as the thin sheet of 12-16, now on a hollow pipe.
3. *The seam extractor* failed where the geometry got harder:
   - on the acute side of a steep mitre, the outside's corner lies nearer to the BORE's lowest
     band points than to its own, so its seam points slid to the bore's corner 2.5 mm away:
     E101's outside seam lost its acute side, came out open, 458 mm with a 54 mm jump, for a
     361 mm ellipse - and was called weldable because the part the torch cannot reach was
     missing;
   - a complete loop (E76, no 10-degree sector empty) was judged open by the graph method and
     ordered round one and a half times (321 mm for 247.5);
   - a fixed band height above the base lost the seam wherever the gap was larger than the
     band (S76's pieces);
   - one bad start of the fit-up walk (a 24 mm "gap" at a mitre's tip) threw away a whole
     bore seam (E60).

**What was changed.**
- `multiview_refine.settle_cut`: the cut end's rim (from the scan, `MeshShape.tube`) is turned
  about the pipe's axis in 1 deg steps against what it stands on; the most even spin is taken
  before refining (from the one-view poses, when it stands out) and checked again after.
  Reported as `SETTLED:`; switch `mv_settle_cut`.
- `MeshShape.filled_sdf`: the part a member stands on counts as filled when it is a pipe. Only
  that way round: judged both ways, a member a few degrees off pushed the run pipe away by
  10 mm / 9 deg.
- `mesh_seams`: each seam point is dropped onto its own wall surface (the outside or the bore,
  `_sheets`); the band starts at the wall's local end; a loop is ordered by its angle about its
  centre; a thin spot is bridged by interpolation; the fit-up walk starts at the band's foot.
- `scripts/phase9_rebuild.py`: a recorded folder made again from its own capture with the
  current code (no robot, no new capture).

**Evidence: the ten records rebuilt from their captures** (in the real set, 16:18 to 16:22)

| record | before | after | twin seam to scan seam (median) |
|---|---|---|---|
| T_saddle S42 | weld open 134.6 mm, fit-up -5.4..-0.6, 3 tacks | closed 137.6 mm, -0.9..-0.1, 4 tacks | 0.11 mm |
| T_saddle S60 | weld closed, bore in 2 pieces, fit-up -4.8..-1.2 | closed 202.1 mm, -1.2..+0.4, 4 tacks | 0.11 mm |
| T_saddle S76 | 3 pieces (one refused), 3 tacks | closed 251.5 mm, +0.4..+1.7, 4 tacks | 0.13 mm |
| T_ellipse E60 | weld open 42.8 mm, 2 tacks | closed 207.3 mm, -1.3..+1.7, 8 tacks | 0.16 mm |
| T_ellipse E76 | open 321 mm (twice round), 13 tacks | closed 247.5 mm, -1.2..-0.2, 10 tacks | 0.21 mm |
| T_ellipse E101 | open 458 mm, "weldable", 18 tacks | closed 361.6 mm, bisector_blocked, 0 tacks | 0.13 mm |
| T_circle (4) | closed, 6 / 8 / 10 / 14 tacks | the same | 0.06 to 0.19 mm |

- Every record now has one closed outside seam and one closed bore seam, as its twin.
- E101 tilted 36 deg: 54 deg on its acute side, where the generator's 30 deg torch cone does
  not fit; its twin says the same. E60 tilted 30 deg sits exactly on that limit (60 deg): the
  scan says weldable, the twin blocked. It flips on tenths of a degree.
- The five 3D-print experiments against the closed form: worst point 0.25 mm (was 0.34).
- Tests: `test/test_cut_ends.py` (a 36 deg mitre seam all round, a spun saddle settled, the
  run pipe filled, the S76 capture replayed); with the other suites 145 pass, 10 skipped.

**What we learned.**
- What no view can see, the contact can: a cut fits what it was cut for. Use the physics for
  the directions the camera cannot measure, and say in the report that it was used.
- A twin built from different primitives found every one of these at once; "one closed seam
  that its twin agrees with" is a check worth running on every record.
- The same blindness twice (a thin sheet, a thin pipe wall): an overlap rule that measures
  depth inside a shell needs the shell filled. Which way round matters.
- A seam that is missing its hardest part can look weldable. Check that a seam is whole
  before trusting its verdict.

---

## 2026-12-17: After a robot restart every move was cancelled within milliseconds

**What happened.** The arm refused to move: the controller accepted each trajectory and
cancelled it 6 ms later on the client's request. Zeroing the force sensor changed nothing.

**Evidence.**
- Controller log: "Accepted new action goal", then "Got request to cancel goal" 6 ms later,
  twice (two attempts, two and a half minutes apart).
- The robot itself was fine: mode RUNNING, safety NORMAL, program running, all controllers
  active, 0.13 N on the wrench topic.
- The robot controller's clock read 1560 s: it had been restarted about 26 minutes before,
  while the perception and gesture nodes kept running. The driver log shows the reconnect
  ("Connection to reverse interface dropped ... Robot requested program").
- The nodes read joints and force straight from the robot (RTDE) and had dropped their topic
  subscriptions for it. Their connection died with the restart. The library does not raise:
  it keeps returning the last values, with a clock that stands still. The move guard reads
  that as "the force reading is too old to see a contact in time" and cancels.

**What was changed.** The executor now notices a clock that has not moved for 0.5 s and
renews the connection itself (`motion.py`, at most every 2 s, with a line in the log).
Test: `test_a_dead_connection_to_the_robot_is_renewed`.

**What we learned.**
- A guard that fails safe still has to say why in a place the operator looks. The reason was
  in the service's reply; the controller's log, which was looked at, only said "cancel".
- A direct connection that replaced a topic needs its own way back after the other side
  restarts. A topic would have recovered by itself.

---

## 2026-12-17: Five records in: the tack counts are the rule's, and the held base is the weak link

**What happened.** The user doubted 14 tacks on the Ø101.6 pipe. Checking it showed the count
is the generator's rule, and a look at the same record's quality numbers showed something
else: the base sheet's pose, which is held at its one-view value, is off by millimetres.

**Evidence: the tacks.** The rule (`tackrule-0.1`, closed seam): n = L / min(33 t, 400 mm),
rounded up, at least 4, made even; t the thinnest part. The base is 0.8 mm, so the pitch is
26.4 mm at most:

| pipe | seam | tacks at t = 0.8 | at t = 2 (4 mm base, 2 mm wall) | at t = 3 (the generator's least) |
|---|---|---|---|---|
| S42 | 133.6 mm | 6 | 4 | 4 |
| E60 | 190.0 mm | 8 | 4 | 4 |
| E76 | 240.8 mm | 10 | 4 | 4 |
| E101 | 326.9 mm | 14 | 6 | 4 |

The generator never draws a base under 4 mm or a wall under 3 mm, so its own scenes of
these sizes carry 4 tacks. The real counts are high because the sheet is thin, and are
flagged with it (base thickness outside 4 to 12 mm).

**Evidence: the base.** Measured depth against the models, per part, over the ten views:

| record | base: measured surface against the model's top face | base normal against the table's | pipe: depth minus model (per view) |
|---|---|---|---|
| S42 | 1.2 mm below (views: 0.4 above to 3.1 below) | 0.06 deg | -0.1 to +13 mm |
| E60 | 1.7 mm below | 0.07 deg | -0.1 to +3.3 mm |
| E76 | 1.5 mm below | 0.78 deg | +0.2 to +2.8 mm |
| E101 | 3.6 mm ABOVE (2.7 to 5.8) | 1.59 deg | -0.1 to +6.7 mm |
| E60, mitre down | 1.9 mm below | 0.10 deg | -0.3 to +4.6 mm |

- The seam is computed on the base's top face, so the seam labels carry the base's error:
  1.2 to 1.9 mm in four records, 3.6 mm in E101.
- The recorder's one QA number (depth against the models over both parts) had shown E101 as
  worse (4.3 mm against 1.8 mm for S42) without saying which part.
- E101's seam length reads 326.9 mm for a circle of 320.7 mm: about 0.1 mm of jitter from
  point to point on the scan's seam. Its position is within 0.4 mm of the twin's seam.
- The twin check fired on E101 for a turn about the axis only (345 deg): 4.0 against 6.1 mm.
  The model's outline follows the mitred top in the ten colour views.

**What we learned.**
- One quality number over two parts hides which one is wrong. Per part, it took one look.
- Holding a part that cannot be fitted freely does not make its saved pose right. What the
  views DO measure well of a flat sheet, its height and tilt, should still be taken from them.
- A rule applied outside the range it was written for still gives a number. The count is
  "correct" and says more about the 0.8 mm sheet than about the joint.

---

## 2026-12-16: The first recorded configuration with labels (S42 on B2, on the bench)

**What happened.** After a rebuild and a restart, `T_circle__S42__rest` was captured again
(15:26) with everything of this day in place: mesh as shape, the base held, the twin check,
seams and tacks from the meshes, the fitted primitives.

**Evidence.**
- Refinement: pipe accepted, moved 13.7 mm / 3.7 deg, fitness 0.47, rmse 1.80 mm; not turned
  (the registration had the cut end up this time). Five planned views.
- Seams: one weldable closed seam of 133.6 mm, the bore seam rejected. Six tacks of 10 mm.
- Twin: the primitives' seam lies 0.16 mm (median), 0.62 mm (worst) from the scan's seam.
- The measured points on the seam mask's own pixels, per view: 0.9 mm below to 3.0 mm above
  the base's top face (within 1 mm in seven of ten views), and 0.6 mm inside to 0.9 mm
  outside the pipe's wall. One pixel is 0.44 mm at 0.40 m; the seam mask is 2 mm wide.
- Depth against the models: 1.06 to 1.44 mm (median, absolute) in views 0 to 4 and 2.1 to
  3.3 mm in views 5 to 9, where the measured surface lies 2 to 3.2 mm BEHIND the models.
  The views ask for a camera offset of (-1.25, 0.10, 4.46) mm, which is not taken out.
- Tack count: the rule spaces tacks at most 33 t apart, t the thinnest part: 0.8 mm gives
  26.4 mm and six tacks on 133.6 mm. With a 4 mm base, t is the pipe's 2 mm: four tacks.

**Decision the same afternoon (the user): no gap is set by hand.** The list asked for the same
parts once resting and once on 1 mm shims. A 1 mm gap under a pipe or between two plates
cannot be set reliably by hand, so those variants were removed (75 -> 45 configurations).
The real set's fit-up is what placing the parts gives, and the cell measures it per seam
(here -0.9 to +1.1 mm). The root gap as a controlled variable stays with the synthetic tiers.

**What we learned.**
- The chain works end to end on the bench: capture, refine, seams, tacks, masks, twin, flags.
- The labels are as good as the poses, and the poses of this pipe carry an unexplained 4 mm
  along the view. Sideways, at the seam, that is about 1 mm here.

---

## 2026-12-16: The generator's shapes fitted to the scans: what the parts measure, and a twin that checks the seams

**What happened.** Step 4 of the mesh route. The cell works on the scans, but the synthetic
tiers are made of primitives with a few dimensions, so each real part is also needed as
one: for the synthetic twin of a real configuration and to say which parts lie outside the
ranges the generator draws from. The registry builder refuses scans (it wants CAD, exact to
0.05 mm), so a fitter was written that reports the misfit instead of refusing on it
(`scan_primitives.py`, `scripts/fit_scan_primitives.py` -> `models/phase9_primitives.json`).
The file is kept apart from the cell's registry on purpose: with an entry there the cell
would compute its seams from the ideal shape and not from the scan.

**Evidence: the pipes** (outer surface only; distance scan -> fitted tube, median / 95 % / worst):

| part | outer radius | cut end, measured (planned) | scan -> tube | other end |
|---|---|---|---|---|
| S42 | 21.20 mm | saddle on R 53.7, branch tilted 15.6 deg (15) | 0.14 / 0.28 / 0.80 mm | 2.1 deg off square, cut by the scan |
| S60 | 30.21 mm | saddle on R 52.5, tilted 20.1 deg (20) | 0.11 / 0.33 / 0.71 mm | 1.1 deg, cut by the scan |
| S76 | 38.15 mm | saddle on R 51.7, tilted 0.7 deg (0) | 0.12 / 0.44 / 0.81 mm | 0.8 deg, cut by the scan |
| E60 | 30.20 mm | mitre 30.0 deg (30) | 0.12 / 0.27 / 0.80 mm | 1.6 deg, cut by the scan |
| E76 | 38.14 mm | mitre 19.6 deg (20) | 0.09 / 0.31 / 0.75 mm | 1.1 deg, cut by the scan |
| E101 | 51.05 mm | mitre 36.0 deg (45) | 0.08 / 0.36 / 1.60 mm | 1.3 deg, cut by the scan |
| R101 | 51.01 mm | 2.2 deg off square | 0.08 / 0.28 / 1.73 mm | 1.7 deg off square |

- The cut angles came out as planned to 0.6 deg, except E101: 36 deg, not 45. That puts it
  INSIDE the generator's 10 to 40 deg, so the "45 deg = extension" note of the plan is wrong
  for the part as cut.
- The saddles were cut for a run radius of 51.7 to 53.7 mm; the run pipe R101 measures 51.0.
- Ovality of the pipes: 0.06 to 0.21 mm.
- The end a pipe stood on in the scanner is an EXACT plane in six of seven scans (rim rms
  0.002 to 0.004 mm, against 0.13 to 0.41 mm for a sawn end): the scan was cut there. That
  end was not scanned. Its 1 to 2 deg "off square" is the cut plane's, and the length is to
  the cut. So the 12-16 note "S42's square end is 2.0 deg off square" describes the scan, not
  the pipe.
- The wall (1.98 to 2.00 mm) is the scanning software's.

**Evidence: the arc stiffeners** (rings of pipe wall, cut open):

| part | outer radius (pipe) | arc (planned) | span | height | scan -> band |
|---|---|---|---|---|---|
| ARC101_150 | 53.47 mm (51.0) | 143.6 deg (150) | 131.6 mm | 70.0 mm | 0.05 / 0.29 / 1.09 mm |
| ARC101_170 | 52.91 mm (51.0) | 166.3 deg (170) | 150.7 mm | 69.8 mm | 0.10 / 0.34 / 2.04 mm |
| ARC76_170 | 39.22 mm (38.1) | 169.2 deg (170) | 113.0 mm | 68.8 mm | 0.06 / 0.40 / 1.32 mm |

The rings sprang open when cut: their radius is 1.1 to 2.5 mm larger than the pipe's.

**Evidence: the twin.** The same configuration made of the fitted primitives at the same
poses, its seams by the generator's closed form, against the seams from the scans:

| configuration | seams, both | twin seam to scan seam (median / 95 % / worst) |
|---|---|---|
| S42 on B2 (capture 16:54) | 1 weldable + bore rejected | 0.15 / 0.39 / 0.85 mm; bore 0.15 / 0.42 / 0.60 mm |
| ARC101_170 on B2 (placed in software) | 2 fillets | 0.12 / 0.24 / 0.56 and 0.12 / 0.24 / 1.33 mm |
| ARC101_150 on B2 (placed in software) | 2 fillets | 0.05 / 0.14 / 0.34 and 0.05 / 0.11 / 0.78 mm |
| ARC76_170 on B2 (placed in software) | 2 fillets | 0.04 / 0.40 / 1.20 and 0.07 / 0.34 / 2.83 mm |

- The twin FOUND TWO FAULTS in the mesh seams of the entry below, both on the arc bands'
  inner wall: one seam came out as 76 of its 129 mm with a 35 mm jump (the ordering graph
  was split where two thinned points stood 2.66 mm apart), and one came out as two pieces
  of 76 + 28 mm (3 mm without points where the scan's inner wall is rough). Both fixed
  (`mesh_seams._order`, `_clusters`); the five 3D-print experiments and the four S42
  captures give the same seams as before.
- The fit-up differs between twin and scan where the pipe stands on its scan-cut end (twin
  -1.5 to +0.2 mm, scan -0.8 to +2.3 mm): the twin's end is square, the scan's is the cut
  plane. Neither is the real end.

**What the recorder writes now** (`real.json`): each part's primitive with its misfit,
`extension_flags` (what lies outside the generator's draws for the stratum, from the
measured values) and `twin` (the twin's seams and their distance to the scan's seams;
`twin_seams.json` beside it).

Flags as measured: every pipe's wall (2.0 mm, drawn 3 to 8) and band (drawn 4 to 10), with
the note that it is the software's number; the base sheet (0.8 mm, drawn 4 to 12); S42 on a
plate (radius 21.2, drawn 30 to 80); S76 on the run pipe (38.1, drawn up to 0.7 of the
run's 51.0 = 35.7): new; ARC76_170's span (113, drawn 120 to 300).

**What we learned.**
- A second, independent construction of the same thing is the cheapest test there is. The
  twin was built to feed the synthetic tiers and found two faults in the seam code on its
  first use, on parts no gate had covered.
- Fitting with a reported misfit beats deriving with a tolerance when the input is a
  measurement. The misfit is itself a result: 0.1 mm median, 0.3 to 0.4 mm at 95 %.
- A scan has edges of its own. An exactly planar end is the scanner's, and everything read
  from it (squareness, length, fit-up at that end) is not the part's.
- Not fitted yet: the five box profiles (the generator has no band with cut ends: an open
  item of PARAMETERS.md section 7, so no twin is possible for them yet) and the sheet parts
  (their models change with the 4 mm sheet). 12 of 25 parts have a primitive.
- Tests: `test/test_scan_primitives.py` (11: a saddle, a mitred and a square tube and an arc
  band recovered from their own meshes; S42, E101, the flags, the twins). With the other
  suites 141 pass, 10 skipped (older tests that look for the 3D-print models where they
  were before they moved).

---

## 2026-12-16: Seams from the placed meshes, and a pipe that was saved upside down

**What happened.** Step 2 of the mesh route: the seams of parts without a primitive are now
computed from their meshes (`mesh_seams.py`), wired into `~/welding_points`, and the Phase 9
recorder gets seam and tack labels for scanned parts. The last gate (one seam on the
scanned pipe S42) failed on two of the four captures of 12-14, and the cause was not the
seam code: in those two the pipe's model had been SAVED end for end, cut end down, while
the real pipe stood on its square end in all four. Nothing had noticed.

**Evidence: how the seam is built.** A member standing on a base: take the member's wall 1.5
to 7 mm above the base, continue it straight, and intersect it with the base's surface. So
the seam does not move when the end stops short (a gap) or is pushed into the base (the
registration's error). The verdict is the generator's own rule (torch cone clear on 95 % of
the seam; a seam on a wall that faces its own part is a bore seam and needs a 200 mm
cavity), with the rays cast against the meshes.

**Evidence: gate 1 and 2, against the closed form on the five 3D-print experiments** (these
parts have primitives; distance of the mesh seam to the closed-form seam line):

| experiment | seam | verdict (both) | median | 95 % | worst |
|---|---|---|---|---|---|
| SP3 on base | fillet 1 | weldable | 0.014 mm | 0.045 mm | 0.17 mm |
| SP3 on base | fillet 2 | weldable | 0.016 mm | 0.038 mm | 0.06 mm |
| S3 on R2 | outside | weldable | 0.016 mm | 0.074 mm | 0.12 mm |
| S3 on R2 | bore | confined_bore | 0.031 mm | 0.096 mm | 0.20 mm |
| E2 on base | outside | weldable | 0.013 mm | 0.104 mm | 0.22 mm |
| E2 on base | bore | confined_bore | 0.018 mm | 0.124 mm | 0.21 mm |
| RR1 on base | outside | weldable | 0.000 mm | 0.131 mm | 0.27 mm |
| RR1 on base | bore | confined_bore | 0.000 mm | 0.112 mm | 0.34 mm |
| C1 on base | outside | weldable | 0.008 mm | 0.067 mm | 0.15 mm |
| C1 on base | bore | confined_bore | 0.007 mm | 0.079 mm | 0.15 mm |

- Same number of seams, same roles, same verdicts in all five (the other tool's prototype
  accepted E2's bore seam and left stray pieces on SP3).
- Lengths within 0.6 mm, except one SP3 fillet that ends 1.3 mm short (330.5 against 331.7).
- Fit-up along the seam: RR1 and C1 to 0.001 mm; SP3 0.20 to 1.16 against 0.19 to 1.17 mm;
  E2 1.47 to 2.10 against 1.63 to 2.17 mm; S3 -0.67 to 0.42 against -0.54 to 0.18 mm.
- 1.5 to 3.9 s per assembly.
- The gate was written as "within 0.2 mm": that holds for the median and the 95 % of every
  seam; the worst single point is 0.34 mm, at a tight corner of RR1.

**Evidence: gate 3, the scanned pipe S42 on the 0.8 mm base B2 (four captures of 12-14).**

| capture | saved as | weldable seam | radius (21.2 nominal) | bore seam |
|---|---|---|---|---|
| 15:25 | right way | 1, closed, 133.5 mm | 21.19 mm | rejected, 120.4 mm |
| 15:39 | right way | 1, closed, 133.6 mm | 21.19 mm | rejected, 120.4 mm |
| 15:53 | end for end | 1, closed, 133.5 mm | 21.16 mm | rejected, 120.5 mm |
| 16:54 | end for end | 1, closed, 133.8 mm | 21.18 mm | rejected, 120.5 mm |

(The circle of a 42.4 mm pipe is 133.2 mm.) Before the twin check the last two gave pieces
of 54 + 24 mm and 74 mm: with the cut end down, the model's wall reaches the base on two
lobes only. Six tacks of 10 mm follow from the tack rule (t = 0.8 mm, the sheet).

**Evidence: the pipe that was upside down.**
- The measured top rim of the pipe varies 11 to 16 mm in height round the pipe in all four
  captures: the cut end is up in all four (the colour images show the same).
- The model's top end in the two bad captures was the square one (3.3 mm of variation).
- The fit could not tell. Refined from the saved pose and from the pose turned end for end:
  fitness 0.52 / 0.51, 0.51 / 0.51, 0.52 / 0.50, 0.48 / 0.49. The wall is the same wall;
  the ends are a few per cent of the surface.
- The distance of all the pipe's measured points to the model could not tell either: 2.14
  against 1.97 mm for a pipe that was upside down, 2.12 against 2.14 mm for one that was not.
- Measured points alone could not tell in one capture: the fit had lifted the upside-down
  model until its ends were where the real ends are, so every measured point lay on it. What
  told was the wall the model has in the notches of the real cut end, where the cameras
  saw nothing.

**What was built: the twin check** (`multiview_refine.resolve_twins`, on by default,
`mv_twin_check`).
- The mesh shape lists the turns that put a part almost onto itself but not exactly
  (`MeshShape.near_symmetries`): for S42, turns about its axis and end for end. Among the 25
  models the pipes and box profiles with one cut end have such twins (S42, S60, S76, E60,
  E76, RF60, RF60T), and some sheets a half turn; a pipe with two equal ends has none to
  decide.
- Before refining, the part is fitted as saved and as its twin, and the two are compared
  only on what tells them apart, both ways: measured points (distance to each model) and
  model surface a view should have seen (distance to that view's nearest measured point).
- The saved pose is turned when the twin's distance is at most 0.7 of the saved model's.

| capture | saved model | twin | decision | top rim misfit before -> after |
|---|---|---|---|---|
| 15:25 | 1.3 mm | 7.4 mm | kept | 1.5 mm |
| 15:39 | 1.2 mm | 7.7 mm | kept | 1.0 mm |
| 15:53 | 5.2 mm | 2.8 mm | turned | 4.3 -> 1.8 mm |
| 16:54 | 6.4 mm | 3.3 mm | turned | 3.4 -> 2.6 mm |

- With the turn, the pipe's bottom is 0.3, 1.8, 0.8 and 0.8 mm into the base and its top at
  111.1, 109.6, 110.1 and 110.4 mm (the scan is 111.3 mm long). The check costs about 4 s
  per run.
- The recorded folder of 16:54, written again offline: 1 weldable seam of 2, 6 tacks, seam
  and tack masks in all 9 views; depth against the models 1.59 mm median, 2.73 mm in the
  worst view (4.83 mm with the model upside down).

**What we learned.**
- A registration can be wrong by a whole symmetry and still fit: the quality numbers of a
  fit measure the surface the two candidates share. Look at what they do NOT share.
- Evidence has two directions. Points the model does not explain are one; model the
  camera should have seen and did not is the other. A fit that is free to slide can hide
  the first completely.
- The 12-14 finding that the pipe's height varied by up to 6 mm between repeats, and the
  first row of numbers in the entry below for 15:53 and 16:54, were partly this: two of the
  four poses were of the pipe upside down.
- Limits: the 0.7 threshold comes from one pipe in four captures. The turn is searched in
  15 deg steps about the axis, and what is left of it counts against the 10 deg limit of the
  refinement (6.5 deg was the most here).
- Not covered by the mesh seams: joints whose seam is not a wall meeting a face (butt, edge,
  lap and corner joints of plates). The plate configurations need their own construction
  before the 4 mm sheet arrives.
- Tests: `test/test_mesh_seams.py` (7: the five experiments, S42, the tacks) and
  `test/test_twin_check.py` (6); with the refinement, planner, capture, seam and tack suites
  130 pass and 10 are skipped (older tests that look for the 3D-print models where they
  were before they moved). The node was run alone on a separate ROS domain with a scratch
  folder: `welding_points` answers `mesh seams: 1 weldable seam(s) ... 6 tacks`.

---

## 2026-12-16: A scanned part is judged by its own mesh; a held sheet is solid downwards

**What happened.** The scanned Phase 9 parts had no shape the cell could use (2026-12-14):
the pipe ended up to 10 mm inside the base sheet and the overlap check did not see it. A
second tool's report proposed using the scan meshes directly instead of fitting ideal
shapes to them. Its claims were checked, the direction taken, and the first step built.

**Evidence: what the scans are.**
- All 25 models are closed (watertight) meshes of 20,000 faces.
- They are scans of the OUTER surface, given a wall in the scanning software (the user). The
  sheet models are 0.800 mm thick everywhere (5 to 95 %: 0.79 to 0.81) and S42's wall is
  2.01 mm: those are the numbers typed in, not measurements. Inner surfaces are not scanned.
- Outer radii against nominal: S42 21.18 (21.2), E60 30.05 (30.15), R101 51.00 (50.8) mm.
- The sheet models bow 0.7 to 1.8 mm (P2 1.78, T1 1.44, P1 0.68): the bow a 0.8 mm sheet
  had on the scanner, not the shape it takes in a joint.
- S42's square end is 2.0 deg off square in its scan; its length is 111.3 mm.

**Evidence: the report's prototype (seams from the placed meshes), re-measured.** Against
the closed-form seams of the five 3D-print experiments, distance to the seam line:

| experiment | median | 95 % |
|---|---|---|
| RR1 on base | 0.000 mm | 0.008 mm |
| C1 on base | 0.004 mm | 0.007 mm |
| SP3 on base | 0.016 mm | 0.06 mm |
| E2 on base | 0.048 mm | 0.12 mm |
| S3 on R2 | 0.132 mm | 0.26 mm |

Every seam is covered in full. But which seams count as weldable is wrong in 3 of 6 cases:
E2's bore seam is accepted (the closed-form method rejects it, `confined_bore`), SP3 gets a
stray 7-point cluster up to 2.3 mm off, and S42 gets three "seams" (the real one, a
119-point phantom, a 7-point one). The report named only the last.

**Evidence: why the overlap check was blind.** Not the bounding box, as first thought (and
as the report says). The check measures how deep one part's surface lies INSIDE the other.
Inside a 0.8 mm sheet nothing can be deeper than 0.4 mm, and below the sheet a point is
outside it again. So a pipe pushed 6 mm through the sheet read 0.39 mm, under the 1 mm rule.

**What was built (step 1).**
- `part_shapes.MeshShape`: a part without a registry entry is judged by its own mesh
  (distance and outward normal by ray casting; a bore is hollow; one tight box for the
  planner). Parts WITH an entry are untouched: the 12-07 capture of C1 replays to the same
  2.71 and 3.76 mm.
- A HELD part is a support: it counts as solid for 50 mm below its top face, because the
  table is under it.

**Evidence: the four S42 captures of 12-14, replayed** (base held, no camera offset taken
out; heights relative to the base's top face):

| capture | pipe bottom, before | after | pipe top, before | after |
|---|---|---|---|---|
| 15:25 | -1.2 mm | -0.3 mm | 110.2 mm | 111.1 mm |
| 15:39 | -8.6 mm | -1.8 mm | 102.7 mm | 109.6 mm |
| 15:53 | -10.0 mm | -1.5 mm | 100.4 mm | 108.9 mm |
| 16:54 | (not replayed before) | -0.9 mm | | 110.7 mm |

(Correction, same day: in the captures of 15:53 and 16:54 the pipe's model was saved end
for end, so those two rows are of an upside-down model; see the entry above.)

The pipe's height now repeats within 2.2 mm (before: 9.8 mm over three). Its axis stands
2.7 to 3.5 deg off the base normal in all four, which fits an end cut 2.0 deg off square.
Resting contact, switched on, changes nothing more. The planner, with the tight box, finds
five planned views on this scene where it found four.

**What we learned.**
- An overlap rule based on depth inside the other part cannot see a part that passes
  THROUGH a thin one. What makes a thin base solid is what it lies on.
- A scan is a better model of a hand-cut part than an ideal shape, but only of what was
  scanned: here the outside. Wall thickness and inner surfaces are assumptions.
- A second opinion's numbers were right and its conclusions too wide: reproduce the table,
  then look at what the table does not count (here, the seams it should have rejected).
- Left: the pipe still sinks 0.3 to 1.8 mm (the overlap rule's own tolerance); the seams
  (step 2) with three gates: agreement with the closed-form seams, the same accept/reject as
  the closed-form method, and one seam on S42.
- Tests: `test/test_mesh_shape.py` (4); the refinement, planner and capture suites pass (59;
  8 skipped because the 3D-print models moved to `models/thesis_objects/`).

## 2026-12-14: A thin sheet on the table cannot be refined, and raising the limits would have hidden it

**What happened.** First Phase 9 capture (S42 standing on the 0.8 mm base sheet B2). The
multi-view refinement refused both parts three times in a row. FoundationPose had put the
pipe about 10 mm into the plate, so the correction looked right and the request was to
raise the limits to 30 mm / 20 deg, or to remove them.

**Evidence** (three captures of the setup, replayed offline).
- The pipe's correction was good every time: 11 to 12 mm, fitness 0.53, rmse 0.9 to 1.1 mm.
  It was refused only because the base was.
- The base came out of the fit turned 14 to 17 deg, fitness 0.15 to 0.19, rmse 4.3 to 4.9 mm:
  in the last capture its lowest point 42 mm below the table and its highest 27 mm above.
  Its saved pose was the right one: flat, 0.4 deg off the table, 1 to 4 mm above the plane.
- With limits of 30 mm / 20 deg nothing changes (fitness 0.19 < 0.2 still refuses the base).
  With no limits both are accepted and the base is written 16 deg through the table.
- With the base HELD at its saved pose (new: `mv_hold_parts`) the pipe is accepted in all
  three. But its height is not the same thing three times: bottom at +3.9, +6.3 and -0.7 mm
  above the table plane where the base top is at 4 to 6 mm; and the camera offset the three
  runs ask for is (0.7, 2.5, 0.6), (1.1, 0.5, 2.5), (-0.4, 0.7, 2.5) mm.
- "Resting contact" does not pull the pipe onto the plate here, and the overlap check reads
  0.3 mm while the pipe is 6 mm inside: both work on the parts' boxes, and a scanned model's
  box is not the part (see 2026-12-10).
  (Corrected 2026-12-16: the 0.3 mm is the thin sheet, not the box. See that entry.)

**What we learned.**
- A refusal has a reason line: read all of it. The turn limit was named first, the fitness
  second, and the second was the one that mattered.
- A part the camera cannot tell from what it lies on should not be fitted at all: hold it.
- One small part and five views do not determine a camera offset (it moves 2 mm between
  repeats) and do not determine a pipe's height (only its top rim measures it).
- Contact, overlap and the seam all need the scanned parts as real shapes (a tube, a plate),
  not as boxes around a scan. That is now the step everything waits for; captures made
  before it keep their raw views and can be refined again offline.

**Decided the same day (the user).** The limits stay at 20 mm / 10 deg. The per-run camera
offset is switched off: it is estimated and recorded, not taken out of the views, because
the calibrated offset is already in the extrinsic. On the next capture of S42 the views
asked for 3.9 mm along the view; left in the data, the pipe's fit reads rmse 2.0 mm where it
read 1.4 mm with the offset taken out. Four of five planned views were taken: the fifth
candidate at least 30 deg from the others was out of the arm's reach (a 20 deg separation, a
15 deg azimuth step or a 30 deg elevation each give a fifth).

## 2026-12-10: The first scanned profile parts: the view planner was nearly blind to them, and nothing was saved because a moved file stopped a node

**What happened.** The first runs with the Phase 9 profile parts (models from scans,
`*_fixed.ply`). (1) Tracking worked in RViz but `save_object` and `refine_pose` were "not
available". (2) After that was fixed, `refine_pose` took 4 views although 5 were set, and
refused both parts.

**Evidence.**
- (1) The ICP node died 3 s after launch: its start model `test_objv2_base.ply` had moved to
  `models/thesis_objects/` the same day. The tracker is another node, so the screen looked
  healthy.
- (2) The settings were live (5 views, 1.0 s, 15 mm). The planner's four views "saw" 9, 20, 4
  and 4 of 12000 surface points, with gains 1, 2, 0, 3: it stopped because nothing more was
  to be gained. Cause: a part without a registry entry gets the bounding box of its model
  in the model's own axes; in a scanned model those axes are not the part's (RF60, a 60 mm
  profile: a box of 119 x 119 x 134 mm, 380 mm from the model's origin), nearly the whole
  surface lies inside the box, and the planner counted it as hidden by its own box.
- With that box no longer hiding its own part: the same scene's views see 3253, 2961, 1764
  points. RF60 alone: 5 views, 96 % of the reachable surface seen. A part alone used to have
  no candidate view at all (no second part, no seam region to aim at); its whole surface is
  the target now.
- The refusal: RF60 needed 18.0 mm / 7.6 deg, over the 15 mm limit; ARC101 was held with it.
  Replayed with a 20 mm limit both are accepted, and the measured cloud lies at a median
  9.6 mm from RF60's model at the one-view pose and 1.9 mm at the multi-view pose: the large
  correction was right, the one-view registration was that far off (its ICP: fitness 0.33,
  rmse 5.8 mm).
- First run with the offset in the extrinsic: the views ask for d = (0.28, 0.51, 0.23) mm,
  0.6 mm in all, where every run before asked for about 3 mm.

**What we learned.**
- A node that dies at start is silent on the screen when another node draws the picture:
  look for "process has died" in the launch terminal first.
- A scanned model brings its own frame. Everything that assumed "the model's axes are the
  part's axes" (boxes, crop, shapes) has to be checked for the scanned parts; the planner was
  the first place it showed.
- Limit 20 mm (the user): one-view poses of single profiles are 10 to 20 mm off.
- Open: the scanned parts have no registry entry (no true shape, no symmetry); two parts
  that only stand near each other are still tied together by the assembly's rules, so one
  part per run (`reset_environment` between) is the clean way for the professor's set.

## 2026-12-07: The view study is complete (five part pairs): 4 to 5 planned views are enough, and the camera offset is the camera's, so it can be fixed in advance

**What happened.** The last two configurations (RR1 on the base, C1 on the base) were run;
with SP3, E2 (base) and S3 on R2 the study has five. Each capture holds 20 to 22 views (4 to
6 planned, 8 random, 8 that aim beside the centre) and 4 pen contacts in 2 opposite pairs.
Every subset of views is refined again from the one-view poses.

**Evidence.** Error across the seam by the opposite pairs (mm, mean of the two pairs),
planned order, camera self-correction on:

| views | SP3 | E2 | RR1 | C1 | S3 on R2 |
|---|---|---|---|---|---|
| one view (the save) | 5.37 | 2.07 | 2.66 | 5.14 | 1.02 |
| 3 | 0.50 | 1.70 | 0.84 | 0.85 | 1.08 |
| 4 | 0.53 | 0.53 | 0.80 | 0.28 | 0.94 |
| 5 | 1.02 (7 of 8 accepted) | 0.26 | 0.70 | 0.27 | 0.86 |
| 8 | 0.95 (7 of 8) | 0.29 | 0.53 | 0.21 | 0.73 |
| all (20 to 22) | 0.13 | 0.11 | 0.14 | 0.25 | 1.04 |
| a pair is exact to | 0.23 | 0.12 | 0.26 | 0.38 | 1.06 |

(SP3 and RR1 have 4 planned views and C1 and E2 have 5: the rows above that add random
views, mean of 8 draws. The all-views row is the floor by construction: the pen was aimed
with that pose.)

- Without the self-correction, all views: 0.68, 0.37, 1.20, 1.18, 0.98 mm. It is needed in
  four of five; on S3 on R2 nothing changes and about 1 mm stays whatever is done.
- Random views need 6 to 8 to be accepted every time (3 random views: 5, 5, 2, 0 and 7 of
  8 draws accepted); the planner's order is accepted from 1 to 3 views on. Views that aim
  beside the centre bring nothing.
- The offset the views ask for, all views: (0.11, 1.48, -2.45), (0.01, 1.88, -2.90),
  (0.12, 1.42, -2.75), (0.29, 1.33, -2.48), (0.34, 0.82, -2.48) mm: mean (0.17, 1.39,
  -2.61), sd (0.14, 0.38, 0.20). With 4 planned views the same estimate scatters: y from
  1.0 to 3.5 mm.
- Replay with the offset FIXED beforehand (for each test the mean of the other four, put
  into the extrinsic and into the one-view prior; no estimate in the run), same subsets:

| views | SP3 | E2 | RR1 | C1 | S3 on R2 |
|---|---|---|---|---|---|
| 2 | 0.28 | 0.70 | 1.53 | 0.56 | 0.75 |
| 3 | 0.23 | 0.56 | 1.02 | 0.33 | 0.75 |
| 4 | 0.17 | 0.41 | 0.63 | 0.22 | 0.62 |
| 5 | 0.20 | 0.15 | 0.59 | 0.09 | 0.82 |
| 8 | 0.19 | 0.15 | 0.55 | 0.18 | 0.86 |
| all | 0.20 | 0.08 | 0.17 | 0.17 | 0.98 |

  (SP3, RR1, C1 with the correction limit at 15 mm; at 15 mm the estimate-in-the-run arm
  gives 0.53, 0.80, 0.28 at 4 views and 0.44, 0.70, 0.27 at 5.) What the views still ask
  for after the fixed offset: at most (0.44, 0.80, 0.60) mm (E2), under 0.3 mm elsewhere.
- The 10 mm limit on a part's correction sits at the edge of what one view gives here: C1,
  SP3 and RR1 subsets were refused for shifts of 10.2 to 11.5 mm. At 15 mm, 0 of 74
  refused with the fixed offset.
- Was the camera still during the 16 frames (new record, RR1 and C1, 41 views)? Each frame
  against the median: first frame 0.65 and 0.76 mm, last quarter 0.55 to 0.60 mm, no view
  with a frame that stands out. The values come in 0.5 mm steps, so this bounds a shake to
  well under 0.5 mm; it does not measure it.

**What we learned.**
- Five views is on the flat part of every curve; four is the edge (E2 needs its fourth).
  More than five gains 0.1 to 0.2 mm, less than a pair can tell.
- The offset is the same for five part pairs on two days, and fixing it in advance from
  other tests does as well with all views and better with few. It belongs in the
  extrinsic. Estimating it inside a 4 or 5 view run is what made few views look worse.
- The planner earns its place by being accepted, not by a wider spread of angles (rank
  correlation of spread with error: -0.19 to +0.01).
- Limits: 2 pairs per test; 3D-printed parts, not steel; S3 on R2 is not explained.
- Scope of "random" (checked 2026-12-14 on the five captures): every view of the study, planned,
  random and offset, stood 400 mm from its aim point. The random views vary direction and roll,
  not distance. The study therefore says nothing about other distances; the cell refines from
  planned views at 0.40 m, which is the case it measured. The real test set's random views
  (0.35-0.50 m, since 2026-12-14) are recorded only and do not enter the refinement;
  `run_view_study.sh` pins its random views to the planned distance so a rerun stays comparable.
- Data: `experiments/*/view_study.json`; the replay in
  `camera_calibration/d435_022422070965/fixed_offset_replay/` (`prepare.py`, `replay.py`).

**Decided and applied the same day (the user).** Five planned views, no random or offset
views, 1 s wait after arriving, correction limit 15 mm, and the offset in the extrinsic
once: d = (0.28, 1.46, -2.66) mm from the 9 runs of 13 to 22 views (spread 0.38 mm); the
three 4-view runs were left out because a 4-view estimate scatters in y. Translation
tool0 to camera (33.16, 88.55, 55.66) -> (33.41, 90.02, 58.31) mm, rotation unchanged,
the old file kept. The online self-correction stays on as a guard. For the thesis this
is a refinement on top of the board hand-eye, described by its size, its stability over
runs and the on/off and fixed/estimated comparisons; the check run at the bench is open.

## 2026-12-07: Showing the live cloud cost more than computing with it: 29.5 MB per frame to RViz

**What happened.** With the coloured point cloud shown in RViz the display fell to about
10 frames a second and stuttered, during the view-study runs.

**Evidence.**
- `/camera/depth/color/points` is a `PointCloud2` with one point per pixel: 1280 x 720 =
  921,600 points of 32 bytes (16 of them padding), 29.5 MB per message, 885 MB/s at 30 Hz,
  copied to every subscriber.
- The display was set to Reliable with a queue of 5 and drew every point as a 1 cm square.
  Best Effort, queue 1 and plain points: 23 fps.
- RViz's DepthCloud display builds the same picture from the two images (4.6 MB per frame):
  23 to 27 fps, still uneven. It showed nothing until it was given the colour camera's
  CameraInfo (it looks beside the depth topic, where nothing was published).
- The laptop was 60 % idle (16 threads), but single processes sat near one core each: the
  ICP node 130 %, RViz 82 %, the cloud node 62 %, the camera node 50 %.

**What we learned.** The stutter was a display cost, not a shortage of CPU, and not in the
measurement: captures go through the ICP node. The camera node now also publishes the
CameraInfo beside the depth topic and a 640 x 360 copy of both images for viewing only
(`/camera/view/...`, every second pixel, intrinsics halved, only while someone listens);
the pipeline's topics are unchanged. Run the same day: with the DepthCloud display and the
camera image panel both on the small topics, RViz holds a constant 31 fps (its target is 30).
The first try showed no change because the saved layout still pointed at the full-size
topics: the new ones had no subscriber. Left for later: the ICP node unpacks the full cloud
30 times a second even when it is idle.

---

## 2026-12-06: The depth cloud and the camera's own infrared image disagree sideways by 1.7 mm, and the board views had the proof all along

**What happened.** The multi-view self-correction keeps asking for a camera offset of
(0.3, 1.7, −2.6) mm although the hand-eye was calibrated carefully on a board in the left
infrared image. The user asked how depth could be brought into the board calibration. The
camera-only board views of 2026-11-26 already held depth beside the infrared image, so the
question could be put to them offline: per view, how far do the depth points sit off the
board plane the corners give?

**Evidence.**
- 90 views, two sets, no robot: the depth cloud is displaced (+0.99, +1.74, +0.10) ±
  (0.27, 0.11, 0.07) mm in the camera frame.
- Image-down: 1.74 mm on the board, 1.73 mm on the parts. Views tilted one way read
  +0.93 mm, the other way −0.59 mm; a bias by the amount of tilt explains nothing.
- Along the view: 0.10 mm on the board against −2.56 mm on the parts.
- Depth and the infrared image report identical intrinsics; the offset is 2.4 image rows.

**What we learned.** A hand-eye made from image corners calibrates the image, not the range
measurement taken through the same lens. Part of the remaining offset (the sideways 1.7 mm)
belongs to the camera and can be measured on a board without the robot; the larger part
along the view does not show on a flat matt board and is still unexplained. A board set
needs tilts in both directions, otherwise a shift and a tilt bias cannot be told apart: the
second set, tilted one way, could not decide it alone.

## 2026-12-03: A board-calibrated camera still stands 3 mm off for its depth clouds, and the parts themselves show it

**What happened.** Every multi-view refinement asks for nearly the same shift of the camera,
whatever the assembly. The hand-eye calibration behind it is a careful one (54 views of a
measured, engraved board in the infrared image).

**Evidence.**
- Nine runs, three assemblies, two days: (0.32, 1.73, -2.56) mm in the camera frame, 3.1 mm;
  spread 0.63 mm; any one run left out moves it by 0.13 mm. With the hand-eye before it:
  (-0.2, 2.9, -4.2) mm with a spread of 1.4 to 1.9 mm.
- The online estimate of it scatters by 0.7 to 2.4 mm per axis with two or three views, by
  0.3 to 0.5 mm at five (one assembly 0.5 to 0.9) and by 0.1 to 0.25 mm at seven.
- Taken out beforehand (offset from one day, captures of the next): one close view 1.5 -> 0.7,
  2.4 -> 1.2, 1.5 -> 0.7 mm across the seam on three assemblies; from four to six views on, no
  difference. The one view of the save is not repaired (5.4 -> 4.7, 1.0 -> 1.5, 2.1 -> 2.7 mm).
- My first version of that test changed the extrinsic for the views and not for the pose
  they start from; it refused every few-view result of one assembly at the 10 mm limit.

**What we learned.** A target-based hand-eye calibration fixes where the camera is for its
IMAGE. The depth it reports has an offset of its own along the view that no board corner
shows, and a registration made from depth clouds inherits it. Several views of the workpiece
make that offset observable, because a wrong camera position moves each view's cloud a
different way; the estimate needs five to seven views to be good to about 0.3 mm. With enough views
the correction can be found on the spot at every run; with few it has to be stored. A test of
a changed calibration has to change everything that was computed with the old one.

**For the related work.** Three threads meet here, to be looked up and cited from the papers
themselves (nothing is cited from memory): (1) hand-eye calibration with a target (the
AX = XB family), which is what the board calibration is; (2) the systematic depth error of
active-stereo cameras with distance, which a target seen in the image does not calibrate;
(3) target-less or online extrinsic calibration from the scene, where the consistency of
several registered views replaces the board. This cell does (1), meets (2) as a steady 3 mm,
and removes it with a small instance of (3) on the workpiece itself.

## 2026-12-03: Two touches on opposite sides measure the shift, whatever the pen's length

**What happened.** The pen's contacts were scored by their distance from the nearest
registered surface. The pen length was known only from the pendant; measured by hand it is
about 183 mm (within 0.5), against 182.39 mm in use. The user pointed out that tacks come on
opposite sides of a part, so a shifted part shows as one touch landing early and the other
late.

**Evidence.**
- Contact score of the one-view pose with the pen at 182.39 / 183.0 / 183.5 mm: 1.42 / 0.92 /
  0.51 mm. Of the 20-view pose: 0.65 / 0.30 / 0.36 mm.
- Half the difference of two opposite touches, same lengths: one view +5.17 / +5.17 / +5.16 mm
  (second pair +5.56 at all three); 20 views -0.23 and +0.03 at all three.
- By the pairs, across the seam: one view 5.4 mm; planned order 1.48, 0.48, 0.50, 0.53 mm for
  1 to 4 views; 0.2 mm from 9 views. By the contact score the same results had looked best at
  3 views and worse after.
- The first version of the pair search took the part's surface direction at the contact
  itself and found no pair on two of three assemblies: in the root the nearest surface of the
  standing part is as often its end face as its wall. The joint's faces at the tack are the
  right ones.

**What we learned.** A difference of two measurements taken with the same tool is free of the
tool's constant error. Opposite touches make the pen a caliper across the part; a single
touch makes it a height gauge that needs its length. The view-count question should be asked
of the pair measure, and a contact score that is "best at three views" was partly the pen.

## 2026-12-03: The pen truth is independent of the camera, but only as exact as the pen

**What happened.** The view study judges every multi-view result by where the pen touched,
and the pen is aimed with a multi-view result. The question was whether that confirms a wrong
belief with itself.

**Evidence.**
- The registration never reads a touch; a touch is recorded from the joints and the TCP. The
  pose the pen was aimed with (20 views) scores 0.65 mm, the planner's first three 0.40 mm.
- The contact score takes the nearer of the two parts: the one-view pose scores 1.42 mm (the
  plate), while SP3 is 3.3 to 8.8 mm from the same four contacts.
- Today's vertical touches on the table read 1.1 to 1.2 mm above the plane touched on
  2026-11-30 with the pen's length as set then; that plane was 1.25 mm above 2026-11-27's.
- The signed mean of the contacts is +0.76 mm with the camera self-correction, -0.88 without.

**What we learned.** A truth measured with a tool on the same robot is independent of the
camera, not of the tool. With the pen length known to about 1 mm, the touches show the large
effect (one view against several: millimetres) and cannot rank results that differ by tenths.
A truth-point score should name the surface it is taken against, part by part.

---

## 2026-12-02: One view left a part tilted 5°; four views stood it on the plate, and a size limit refused it

**What happened.** The first single-view against multi-view test on the printed parts found
no weld seam from the saved poses, and the multi-view refinement, which had the right
answer, was not allowed to apply it.

**Evidence.**
- Saved (one viewpoint): SP3 and the base 5.4 mm inside each other at one end of the joint,
  13.9 mm apart at the other; SP3's save ICP had turned the tracker's pose by 5.66° and
  still fitted at 4.18 mm rmse.
- Four views: SP3 corrected by 4.99 mm and 5.27°, fitness 0.88, rmse 0.86 mm, the four views
  agreeing to 0.32 mm; gap to the plate 0.0–0.7 mm (ISO 5817 limit 1.2 mm).
- The correction was refused because 5.27° is over a 5° limit; the plate was then kept too,
  to keep the pair consistent.
- The same limit had been 3°, then 4°, then 5°, each raised after refusing a real correction.

**What we learned.**
- A tall part seen from one side can be fitted with a wrong tilt and a plausible score; its
  far side is what shows the tilt.
- A limit on how LARGE a correction may be is a statement about how good the first estimate
  is. It was set from experience with good first estimates and refused the refinement
  exactly when the first estimate was poor. What should judge a correction is the evidence
  for the corrected pose: fit, overlap, agreement between views.
- A number printed next to a refusal is read as the limit. "3.50 mm is the camera error"
  stood beside "kept as saved" and was taken for a 3.5 mm limit.

## 2026-11-30: A TCP set by eye was 1.5 mm off; twelve touches of the table found it to 0.1 mm

**What happened.** After the pen was damaged its TCP was set again with the pendant's
four-point method (the tip brought to one point by eye from four directions). The touch-off's
TCP check was then run three times.

**Evidence.**
- Sideways error (+0.62, −1.34), (+0.76, −1.44), (+0.84, −1.30) mm in three runs: 1.5 mm,
  repeatable to 0.1 mm, fits of 0.03–0.10 mm.
- Heights of the contacts rise with tilt by 0.39 mm at 30° and about 0.55 mm at 45°. Read as
  a pen-length error that is −2.9 mm from the 30° touches and −2.0 mm with the 45° ones: two
  answers. Read as a flat tip of half-width 0.78 mm (rise = a·sin tilt) it is one answer for
  both, and 0.3 mm for the pen before it was pressed at 17–19 N.
- At 45° toward one direction the contact came 8–11 mm above the table on two days. The tool
  model at that orientation puts the camera's plug end 3 mm below the table.
- Typing the printed correction into the pendant and running the check again: 1.5 mm →
  0.31 mm → 0.07 mm in two rounds, about five minutes each. No fixture, no extra hardware.

**What we learned.**
- A contact-based TCP check needs no known point and no extra hardware: one flat surface and
  about ten orientations give the sideways TCP to 0.1 mm, an order better than by eye.
- One number that changes with the choice of tilts is a model that does not fit. The
  "pen too short" was the shape of the tip.
- A touch that "stops in the air" is a contact; the question is which part of the tool made
  it. The check now asks the tool model before it tilts.

## 2026-11-30: The table moved 1.25 mm in three days, and one matching number hid it

**What happened.** After the pen was damaged and its TCP calibrated again, the table plane
was touched again. It came out 1.25 mm higher than three days earlier.

**Evidence.**
- Seven touches against the plane of 2026-11-27: +1.18 to +1.46 mm, same tilt to 0.04°.
- A touch made earlier the same day with the OLD pen and the old TCP lies on the new plane
  to 0.1 mm of its neighbour. So the shift was there before the pen was damaged.
- The TCP check of 2026-11-27 had put the pen 0.65–1.36 mm shorter than its TCP.
- Earlier the same day I had explained the difference away as "local to one spot", because
  one touch of a failed run (−97.16 mm) matched a touch of 2026-11-27 (−97.19 mm). The failed
  run's position was not recorded; the two points were not known to be the same.

**What we learned.**
- The table plane and the pen's TCP are one measurement, valid for the day and the pen they
  were made with. A plane three days old was 1.25 mm off, which is half of the cell's whole
  error budget.
- A pen held by friction can move by a millimetre without any number on the robot changing.
  Its seat needs a mark that shows a slip.
- Two numbers that agree are evidence only when it is known that they measure the same
  thing. A run that fails should still write down where it touched.

## 2026-11-30: A touch that the software saw a tenth of a second late pressed the pen at 19 N

**What happened.** The table touch-off, which had worked three days before, pressed the pen
onto the table and left it there. The robot showed "Velocity 44.55 required in joint 1 ...
is exceeding the joint velocity limits. Ignoring commands".

**Evidence.**
- Contact forces at detection: 1.5–1.9 N on 2026-11-27; 5.0 N, then "cancelled" at 9.3 and
  10.3 N on 2026-11-30. Read from the robot afterwards: 17–19 N on the pen, the arm at rest.
- A Python node with three 500 Hz subscriptions handled 140 messages a second per topic; the
  newest force was 9 ms old in the median and up to 122 ms old. At 4 mm/s, 100 ms is 0.4 mm
  into a rigid pen on a rigid table.
- The same day, the touch that read the robot's state directly (RTDE) saw its contacts at
  1.56–1.61 N and repeated to 0.020 mm.
- The stop logic tested "over 8 N: abort" before "over 1.5 N: contact". A contact first seen
  at 10 N was an abort, and only a contact was followed by a release. The retract after it
  started from joints the arm was not at (5° away), which the robot refused.

**What we learned.**
- A force threshold is only as good as the age of the reading it is applied to. The age has
  to be measured and guarded, not assumed from the publisher's rate. A middleware topic at
  500 Hz is not 500 Hz in a Python process.
- A tool that worked is not a tool that is safe: it had worked because the data happened to
  arrive in time.
- Every way a descent can end must end with the tool off the surface. The error path is the
  one that runs when something is already wrong, and it had never run.
- A trajectory has to start where the arm is. A tolerance on the first point (20°) is a
  tolerance on a jump.
- A fault found in one tool is a fault in the pattern it was copied from. The marking node,
  whose contacts are the truth points of the view study, read the force the same way and
  would have left the pen on a part the same way; it descends at 20 mm/s until 6 mm before
  the registered point, so a surface met early would have been pressed 2 mm deep. It was
  found by reading the code the evening before the study, not on the bench.

## 2026-11-30: Four distances told an offset from a depth error

**What happened.** After the single check at 0.5 m (camera 0.48 mm short), the camera was
moved to 0.3, 0.4 and 0.6 m from the same touched point.

**Evidence.** Camera minus robot: −1.57, −1.09, −0.48, −1.71 mm at 0.3, 0.4, 0.5, 0.6 m. A
depth error that grows with the square of the distance leaves 0.69 mm rms and predicts
0.4 mm at 0.3 m; a constant offset of 1.2 mm leaves 0.48 mm.

**What we learned.** One distance cannot tell an offset from a scale error; the 0.5 m point
alone looked like "0.1 %, the same as the board". The near point decides: an error that is
as large at 0.3 m as at 0.6 m is not a stereo depth error. The 1.2 mm belongs to the robot's
side (pen length, hand-eye along the view), where a Tare would have hidden it at one
distance and doubled it at another.

## 2026-11-30: The Tare that was not needed: a touched distance settled it in one run

**What happened.** A new depth Tare was planned, in the belief that the last one had used a
hand-measured distance. Instead of entering a distance into the camera straight away, the
robot touched the table with the pen at 1.5 N and then placed the camera's depth origin
exactly 0.500 m from the touched point, looking straight at it. The camera's reading was
compared with that distance before anything was written into the camera.

**Evidence.**
- Three slow touches (1 mm/s) repeat within 0.020 mm.
- Camera at 499.998 mm from the point, 0.001° from square to the table.
- The camera reads 499.51 mm: −0.48 mm, −0.10 %.
- The measured ChArUco board, which uses neither the robot nor the hand-eye, had given
  −0.09 % four days earlier.
- The distance from the touch is itself good to 0.5–1 mm (pen tip against the robot's TCP,
  hand-eye along the view).
- I had predicted about 2 mm from an earlier comparison of a whole table patch with a
  fitted plane, seen from the home pose. The prediction was wrong by a factor of four.
- The same spot was touched 1.3 mm higher than three days before, with the same TCP on the
  robot.

**What we learned.**
- Measure before writing a calibration into a device. The check cost one run; a Tare
  against a distance good to 1 mm would have replaced a depth scale that was right to
  0.1 % with one that is right to 0.2 %.
- Two references that share no link (a board of measured size; a robot touch) agreeing is
  worth more than either number alone.
- A difference seen obliquely over a patch against a fitted plane is not the depth error at
  the image centre. The claim has to be tested in the geometry the calibration uses.
- A table plane is a measurement with a date. Three days later the same spot was 1.3 mm
  away from it.

## 2026-11-27: What the multi-view can correct by itself, and what needs a ruler

**What happened.** The user asked whether the camera correction of about 3.5 mm is just the
result of finding a more reliable pose from more views. It is not the same thing, and the
difference decides what a ground truth is still needed for.

**Evidence.**
- The saved pose comes from one viewpoint: the tracker's pose, refined by ICP on five clouds
  from the scan pose. The multi-view does not run one ICP per view and average them. It fits
  each part once to the points of all views together, each view with equal weight, starting
  from the saved pose (`multiview_refine.refine_assembly`).
- The camera error d is a second unknown in that same fit: three numbers in the camera
  frame, the same for every view. A point of view v is taken as seen shifted by R_cam,v · d.
  Because the camera is turned differently in every view, one d pushes the clouds in
  different directions in the room, and no movement of a part can imitate that pattern
  (`estimate_extrinsic`).
- A direction of d that pushes every view's cloud the same way cannot be told from all the
  parts standing somewhere else. The code sets that component to zero. For the planned views
  at 45° and 60° the weakest direction is the vertical one, still known to 0.16 mm.
- On the bench the median d over twelve captures, replayed with the new hand-eye, is
  (0.7 to 0.8, 1.6 to 1.7, −3.0) mm, 3.5 mm, whichever table plane is used.
- d takes up anything that turns with the camera, not only a hand-eye error: depth that
  reads every surface a little too near, or a model that is smaller than the real part,
  look the same (mostly along the view direction, where the 3.0 mm is). The camera chain
  agrees with the engraved board to about 1 mm, so most of the 3.5 mm is not yet explained.
  Parts that are known to match their CAD take the model out of the list.

**What we learned.** More views remove what differs between views: noise, sides one view
cannot see, and a camera offset that turns with the camera. They cannot remove an error
that looks the same from every view, and they cannot say whether the parts' final place is
right in the room: the views agreeing with each other is consistency, not truth. That is
what the pen contacts, the ruler and the angle gauge are for. The view study therefore
prints the saved single-view pose and the multi-view pose against the same hand readings.

## 2026-11-27: A pen contact measures one side of the error; a ruler at the dot measures the other

**What happened.** The view study was going to score every registration by how far the
pen's contacts lie from the registered surfaces. The user pointed out that this only sees a
wall the pen hits early. A pen that lands on the plate, because the part really stands
farther away, reports a correct plate and nothing else.

**Evidence.**
- Simulated post on a plate, really 3 mm farther in +x: the dot beside its −x wall gives a
  contact error of 0.00 mm. With the ruler reading from the dot to the wall's foot (1.5 mm)
  the same dot gives −3.00 mm for the wall.
- A first formula, "distance from the dot to the other part's solid", returned −1.5 mm for
  that case: under the registered post the nearest face of the solid is its bottom.
- Eight dots, 15 mm either side of the middle of each wall of a 40 mm post, recover a 0.5°
  turn; one dot in the middle of each wall gives the shift and no turn at all.
- With 0.5 mm per reading the turn from those eight dots is good to ±0.7°.
- Depth image away from its centre, from the 47 board views of 2026-11-26: −0.41 mm at the
  centre, +0.23 mm at 0.5–0.75 of the way to the corner (at 0.40 m).

**What we learned.**
- A touch is a one-sided measurement. The truth for a joint is defined at its root: the dot,
  and the root beside it, along the surface the dot is on.
- A lean cannot be seen at the root. It needs a second instrument (an angle gauge) or a
  touch higher up.
- The sheet a person fills must not show the registration's numbers.
- The pen tip's own error (about 1 mm) is the floor of every number measured this way.

---

## 2026-11-27: Old pen contacts looked like a verdict on the camera correction, and were not

**What happened.** To ask how many views the refinement needs, the three captures of
2026-11-03 were replayed and scored against that day's pen contacts. The contacts agreed
with the result that had the camera self-correction switched off, and disagreed by 2.5 mm
with the one that had it on. It looked like the correction was the error.

**Evidence.**
- All four views, correction on: contacts +2.38 mm (SP3) and +2.53 mm (E2) outside the
  registered parts. Correction off: +0.18 and −0.46 mm.
- The records had been computed with a typed pen length of 180.91 mm. The robot's TCP is
  185.89 mm today, and no record says which pen was mounted on 2026-11-03.
- The contacts sit 12–14 mm above today's touched table (7.5–10.7 mm with today's tip),
  where the top of a 5.5 mm plate should be. Neither tip explains that.
- Recomputed with today's tip, the same contacts favour the correction on SP3 (median 0.22
  against 1.30 mm) and not on E2 (2.01 against 1.30 mm).
- On 2026-11-27 the camera saw the table 2 mm above the touched plane, which supports the
  correction.
- Without any truth: one view gives a result 4–7 mm from the four-view result, three views
  1.3–2.6 mm.

**What we learned.**
- A contact is a truth point only together with the tip it was computed with and the day's
  table. The marks record now stores the tip.
- Two numbers that agree are not a check when both could share one unknown offset.
- Four views are not yet a settled answer. The fresh run takes 8 planned and 8 random views
  per assembly and cuts them into subsets offline (`scripts/multiview_view_study.py`).

---

## 2026-11-26: Checking the camera before trusting anything built on it

**What happened.** Before the multi-view experiments, the camera's calibration was checked
link by link. Four things that had been taken as given were wrong, and one that was
doubted turned out right. The full record, with every number and file, is
`notes/accuracy_chain_log.md`; this is the story.

**Evidence.**
- *The calibration board.* The paper board used for the hand-eye in September was unevenly
  stretched (squares from about 29 to 31 mm, the two directions different). A board 1 %
  off in scale moves the solved camera position by 2.2 mm, almost all along the viewing
  axis. New boards were laser-engraved on aluminium composite panel; the first came out at
  97.0 % of its file, the next two at 99.7 %, uniform.
- *Measuring a board.* The size of one square under-read the spacing by 0.7 %, because the
  laser widens the engraved areas by 0.1 mm per edge. A ratio read from images was biased by
  bright areas blooming. Only calipers between like edges of two squares gave the spacing.
- *The colour lens.* The camera stores zero distortion for it. Two capture sets and the
  infrared camera as an independent witness show it is not zero (k1 +0.11, k2 −0.22): the
  colour and infrared images agree on the board's position to 0.6 mm with the distortion
  modelled and to 2.6 mm without, the difference scattering by 3 mm from view to view.
- *The factory values are a matched set.* Adding the measured distortion to the factory
  focal length and camera position made the depth-to-colour mapping worse (1.46 → 2.6 px).
- *The depth scale, which was doubted, is right:* within 0.2 % by three routes (the robot's
  own distance to the touched table, the board's pose, the board's pose in the infrared
  image).
- *A symptom that had been in the data since October:* every multi-view refinement applied
  nearly the same 5 mm correction to the camera's position. A correction that never
  changes is a calibration error.
- *The capture tool itself:* its first version saved the colour and infrared images half a
  second apart, and a hand-guided arm drifts 2 mm in that time.

**What we learned.**
- Calibrate in the camera that is a pinhole. The hand-eye moved to the left infrared
  image, which shares its pixel grid with depth, and the colour frame follows through the
  camera's own values.
- A calibration target is an instrument: measure it, and measure it the right way.
- An independent second sensor is worth more than a smaller residual. The fit inside the
  colour image alone could not tell whether the distortion was real; the infrared camera
  could.
- A steady correction in a refinement step is a finding, not a convenience.

## 2026-11-03: Three orders on three assemblies: the sequenced one won only where two seams sit side by side

**What happened.** Each visit order (seam by seam, the rule's, the sequenced one) marked SP3
(the double-sided T), C1 (a small tube) and E2 (a large ring), once each with the pen. All
three assemblies had 4 reachable tacks.

**Evidence** (robot time after the first tack; hottest predicted firing at 15 s per tack):

| | seam | rule | sequenced |
|---|---|---|---|
| SP3 | 53.3 s, 195 °C | 51.1 s, 195 °C | **47.9 s, 108 °C** |
| C1 | **43.9 s, 57 °C** | 48.9 s, 64 °C | 49.0 s, 64 °C |
| E2 | 74.1 s, 11 °C | 81.6 s, 15 °C | 49.1 and 64.4 s, 15 °C |

- SP3 has two seams, one on each side of the web. The seam and rule orders each fire a tack
  across the web from one just made; the sequenced order does not, and its transit tie-break also gave
  the shortest cycle.
- C1 is one small ring, and every tack is about as near the others. Going round the ring
  was the shortest and slightly the coolest; farthest-first only added travel.
- On E2 the heat does not matter (the tacks are far apart). The times are the planner's:
  the same sequenced order took 49.1 and 64.4 s, because APS finds a different path at each
  plan, and the camera-cable window forces long wrist_3 unwinds.

**What we learned.**
- At 4 tacks the order matters only when seams are close together. On a single loop, the
  shortest path is as good as anything. The method has to be shown where N is larger (the
  corpus), as the plan expected.
- A time comparison on a cell with a randomized planner needs repeats, or a fixed seed,
  before it says anything about the order.

## 2026-11-03: The 8 N watchdog tripped on a long transit with nothing touching: no payload was set

**What happened.** After the arm-model fix, an E2 run stopped at 8.1 N on the transit
between two opposite tacks, with nothing touching and the cable hanging free.

**Evidence.**
- At rest at home the sensor read 3.9 N and 0.7 N·m: the controller's payload did not
  match the tool (pen holder, camera, bracket, plug). The node zeroes the sensor at the
  start of every move, but the weight error turns with the tool.
- That transit unwound wrist_3 by 322° and turned gravity, as seen from the tool, through
  179°. That can change a 3.8 N weight error by up to 7.6 N.
- After the pendant's payload estimation and zeroing: under 1.3 N at rest in 7 orientations;
  over 12 still poses (some during later runs), the largest change between two was 3.46 N.
  The home reading crept by about 0.8 N in 8 minutes. The next full run passed the same transit.

**What we learned.**
- A force limit on free moves is only as good as the payload behind it. Set it with the
  real tool, and check the reading at rest in several orientations, not just one.
- Long reorientations, such as wrist unwinds forced by a cable window, use up the
  watchdog's margin even when nothing touches.

## 2026-11-03: The camera hit the robot's own forearm, twice, on paths the model called clear

**What happened.** Marking E2 on its plate, the robot stopped twice on its way to the same
tack (s0#2): once from the previous tack (9.1 N, over the 8 N limit), and once on the first
move from home (8.1 N). Both times, the plug end of the wrist camera pressed against the
end of the forearm, where the wrist_1 joint sits. A third stop in the marks archive (15:48,
rule order, after 2 tacks, at the same place) was probably the same hit. The first guess
was that the camera model was too narrow (90 mm against a 110 mm camera with its USB-C
plug). It was not.

**Evidence.**
- Along the saved plan, which the robot followed (at the previous tack its joints matched
  within about 1°), the old model kept the camera at least 91 mm from the forearm. Widening
  the camera box changed nothing.
- The arm model had two faults:
  - the forearm capsule ran diagonally from the elbow to the wrist_1 joint origin, which
    lies d4 = 134 mm to the side of the real tube. The forearm's end and the wrist_1
    housing (the URDF puts its visual 0.127 m back along the wrist_1 axis) were not in it;
  - the tool was checked only against the base, shoulder and upper arm.
- With a straight forearm, a wrist_1 housing and an elbow housing:
  - the tack's start pose overlaps the arm by 32–40 mm;
  - contact starts 80 % of the way along the move from home; the robot stopped at 94 %,
    with 24 mm of overlap, about 4 mm past the ~20 mm of combined margin;
  - the T's tack s1#3, which ran three times without touching, overlaps by 11 mm, inside
    the margin.
- RViz showed the same overlap: the tool markers inside the robot mesh at the stopped pose.
- After the fix the planner keeps all four E2 tacks, turning the pen to roll 150° or 210°,
  which puts the camera on the far side of the pen from the forearm.

**What we learned.**
- When a model says "clear" and the robot hits, measure the robot where it stopped against
  the model before changing margins. Here the error was 134 mm in the arm, not 10 mm in
  the camera.
- A capsule drawn between DH frame origins is not the link. The offsets that the DH
  parameters fold into one frame (d4 here) are real metal.
- The 8 N watchdog made both hits harmless. Without it, the second would have pressed on
  until the controller's own protective stop.

## 2026-11-03: First bench runs of the three tack orders: the sequenced one was also the fastest

**What happened.** The three visit orders (seam by seam, the rule's, the sequenced one) each
marked the T once with the pen, on one registration. Each step took about 15 s, which looked
like the model's 15 s per tack. It is not a timer: `tack_order_step_s` is only the heat
model's assumed time between firings, and the robot never waits.

**Evidence.**
- The T: 4 reachable tacks of 6. Every reachable mark was placed in all three runs.
- From the first tack's end to the last tack's end: seam 53.3 s, rule 51.1 s, sequenced
  47.9 s.
- The TOTG moves after the first tack: 23.1, 21.1 and 16.1 s.
- The planned transits (Σ max abs Δq) rank the same way: 5.83, 4.96 and 3.89 rad.
- One step (transit, descent, 20 mm stroke, retract) took 14.2–19.1 s. Descent, stroke and
  retract take 9–12 s of it in every order; only the transit depends on the order.
- The first tack was chosen by the gap rule: s0#1 at −0.74 mm, where the gap along the pair
  ranged over 1.3 mm.
- The sequenced order's hottest predicted firing was 108 °C, against 195 °C for the other
  two. They each fire a tack across the web 15 s after its neighbour.

**What we learned.**
- On a 4-tack part the order costs only seconds, but it is measurable. The transit
  tie-break turned into the shortest cycle, about 10 % shorter than seam by seam.
- The cycle is about 60 % fixed per-tack work (descent, stroke, retract; 58–66 % over the
  three runs), so the order can only win on the transits.
- Each run's record held the metrics only for the sequenced order; every order is now
  scored on the same sites, so the comparison needs no reconstruction.

## 2026-10-27: Tack sequencing built: gap seed, farthest-first, heat, then transit

**What happened.** The pipeline's last step, ordering the tacks, was built from
`notes/tack_ordering_plan.md` (steps 1–4), once every source it relies on had been read in its
PDF. Three things surfaced on the way:
- the cell had been throwing away where along a seam the gap is smallest;
- the generator's rule order is not a farthest-first order on large loops;
- one source's year was wrong in a secondary reference list.

**Evidence.**
- *Where the gap is.* The fit-up kept only (low, high) per seam: `_edge_fitup` sorted away
  which end was low. Each seam now keeps its gap along its length. On a T with the web tilted
  1.5° (one end 5.2 mm lower), the profile matches the pose to 1e-6 mm and puts the minimum at
  the low end.
- *The bench T* (tacks at 32 and 218 mm on both sides of an 8 mm web; nominal 16 kJ per tack,
  15 s per tack). Both orders hold both seams after two tacks.
  - The rule's round-robin fires the 2nd and 4th tacks across the web from a tack 15 s old:
    a predicted 216 °C rise each.
  - The sequencer fires the 2nd at the far end of the other side (0 °C). Every across-the-web
    tack then comes 30 s after its neighbour: 113 °C at worst. That is the best any order can
    do at a constant step: in four slots, at least one station's two tacks are at most 30 s
    apart.
- *The rule on loops.* On loops of 4, 6 and 8 tacks the rule's order covers the loop as well as
  farthest-first at every prefix. On 10 and 12 its covering radius is twice as large after 4
  and 5 tacks (100.5 vs 50.3 mm and 83.8 vs 41.9 mm), because it bisects the half-loop ends
  first.
- *The guarantee.* r_k ≤ 2·r*_k + ℓ held against brute force on 60 random small cases; an
  id-only order breaks it in 39 of them.
- *The sources.*
  - Jonsson, Karlsson & Lindgren's tack paper is *Welding Journal*, October 1985,
    296-s–301-s. Abid & Siddique's reference list dates it 1995; the companion paper (*J. Eng.
    Mater. Technol.*, October 1985) cites it as accepted, which settles it.
  - Wärmefjord et al.'s "the geometry points lock the geometry" is in their full text, for spot
    welds.

**What we learned.**
- A secondary reference list can carry a wrong year: check the primary PDF.
- A heat criterion may choose *where* the next tack goes, never *when*. Jonsson et al. found
  that letting the first tacks cool before the next raised the forces in the tacks: "the tack
  welding procedure should be performed as fast as possible".
- A rule that reads like bisection is not automatically farthest-first. On a loop it bisects
  the half-loop's indices, which leaves part of the loop uncovered longer.

---

## 2026-10-27: The real test set's parts, checked against the generator's draw ranges

**What happened.** The stock for the real WeldSet test set arrived: 304 stainless (2 mm-wall
pipes Ø42.4–Ø101.6, three RHS sizes, 3 mm sheet), 1–2 mm high-carbon steel sheet, and a CNC
router with a bed of at least 600×600. Checking the planned parts against the generator's code,
not from memory, showed that several first choices put real scenes outside the corpus's own
draws for no reason, and that one flagged extension was not one.

**Evidence.**
- *Needlessly out of range, now fixed:*
  - a 300×300 base (the plate strata draw widths of 50–250; the curved scenes' base is the
    seam's extent plus 50–170 mm) → B1 300×240 for T line and lap, B2 200×200 for the curved T
    scenes;
  - contact fit-ups on the curved T scenes (gaps drawn 0.1–1.2 mm) and the butt arc (0.3–2.0)
    → shims of ~0.2 and ~1 mm; arcs at 0.5 and ~1.5;
  - a 10° mitre (tilts drawn 10–40°) → 15°;
  - a 120° stiffener arc (104 mm; spans drawn 120–300) → 150° and 170° arcs;
  - edge joints in 3 mm (drawn 1–2 mm) → the thin carbon steel.
- *Unavoidable, flagged:* the 2 mm walls (tubes drawn 3–8 mm, the stiffener 4–10), the 3 mm
  base under the curved T scenes (drawn 4–12), C42 (outer radius 21.2 against 30–80), S76 (r/R
  0.75 against at most 0.7), RR50 (50 against 60–160), probably every RHS corner radius (drawn
  from 8 mm), and the Ø76.1 stiffener arc (span 110).
- *Wrongly flagged before:* Ø60.3 (outer radius 30.15, inside 30–80).

**What we learned.** A real test set inherits the stock that was bought. Much of what puts a
scene in or out of distribution is still a free choice, though: base size, fit-up, angles, arc
length. Check those against the generator's code before anything is cut. The extension flags
will be computed from a range table that a test checks against the generator, not kept by hand.
Plan: `weld_generator/notes/phase9_real_set_plan.md`.

---

## 2026-10-22: The review's code defects fixed: the Jacobian, the image stamp, a pipe's gauge

**What happened.** The defects the thesis review found in the cell's code were fixed: the
aim's Jacobian, the camera's image stamps, and the member gauge, which was wrong in two places
(the multi-view ISO 5817 check and the input to the tack rule).

**Evidence.**
- *Jacobian.* `ur5e_jacobian` now divides by 4ε. A new test compares it with the log map of
  the FK over a small step at 20 random poses (to 1e-6); the old code fails it. To keep the
  behaviour tested on 2026-10-15/16, the four angular aim values were halved: gain 2.5 → 1.25 /s,
  roll gain 1.5 → 0.75 /s, cap 15 → 7.5°/s, 60 → 30°/s². In the closed-loop test (three
  targets, 0.1 s image latency), old and new centre the fingertip in the same time (old
  2.20–3.34 s, new 2.18–3.30 s) at the same achieved peak of 7.5°/s, and the optical centre's
  largest wander drops from 4.0–6.5 mm to 0.01–0.2 mm. The closed-loop test now also compares
  the achieved rate (from the FK) with the commanded one.
- *Image stamp.* The camera node stamped every image with `now()` after `wait_for_frames` and the
  depth alignment. It now uses the colour frame's own time: librealsense's global time (the
  camera clock mapped onto the computer's), moved back from the start of readout to
  mid-exposure by the frame metadata (FRAME_TIMESTAMP − SENSOR_TIMESTAMP). Checked on a
  pyrealsense2 software device: global time gives mid-exposure, system time the arrival, the
  hardware clock alone falls back to `now()` with a warning. Not measured on the camera yet:
  the node logs the stamps' age at publish (median, p95) every 30 s.
- *Gauge, multi-view.* The ISO limit took `t` from the bounding box. C1 (r 31 mm, wall 3 mm)
  counted as 62 mm, so on the 8 mm plate the level C limit read 1.62 mm instead of 0.51 mm. It
  now takes the registry primitive's gauge. Found on the way: the registry fits C1's wall at
  3.000002 mm, which falls in ISO's t > 3 mm row (0.92 mm), so `t` is rounded to 0.01 mm.
- *Gauge, tack rule.* `compute_tacks` handed weldgen's tack rule `"sweptslab"` with no params,
  so its swept-band case, min(band, height), never fired. The objects now come from weldgen's
  own serialisers. A curved flat bar 30 mm wide and 6 mm high on the 8 mm plate: `t` 8 → 6 mm,
  tacks 32 → 24 mm. SP3 (band 5 mm, 80 mm high) is unchanged.

**What we learned.**
- When two programs share a data format, write it with the producer's own code. The cell
  re-typed weldgen's object entries, got two names wrong, and nothing complained.
- A table with a boundary at a round number (t ≤ 3 mm) needs the nominal value, not a fitted
  one.
- The stamp of an image is the time the image shows, not the time it is sent.

---

## 2026-10-20: The aim's Jacobian was off by a factor of two, and every test passed

**What happened.** Writing the methodology chapter, the thesis review compared every equation of
the draft with the code. The camera aim's joint rates come from damped least squares on
`kinematics.ur5e_jacobian`, and its angular rows turned out to be twice the true ones. The aim
had been tested on the robot two days before and worked.

**Evidence.**
- The Jacobian takes $R(q+\varepsilon e_i)\,R(q-\varepsilon e_i)^\top\approx I+2\varepsilon[\omega_i]_\times$
  and divides its skew part by $2\varepsilon$ instead of $4\varepsilon$. At a test pose, the true
  angular velocity of wrist 1 is $(-0.296,\ 0.955,\ 0)$ rad/s per rad/s, the Jacobian column
  $(-0.591,\ 1.911,\ 0)$: exactly 2.000×. The linear rows are right.
- So the arm achieves half the commanded rate: 7.5°/s at the "15°/s" cap, an effective gain of
  1.25 /s instead of 2.5 /s. The lever-arm term of the optical-centre hold uses the commanded
  rate, so the optical centre drifts at up to ~8 mm/s, and the P pull holds it.
- The unit test of the optical-centre hold multiplies the joint rates by the same Jacobian, so it
  checks the code against itself. The closed-loop test integrates the true kinematics and passes,
  because a loop with half the gain still converges (centred in < 4 s, drift < 10 mm).

**What we learned.**
- A test that uses the code's own model as its reference cannot find an error in that model. The
  reference must be independent: here, finite differences of the forward kinematics.
- A feedback loop hides a gain error. It converges anyway, just more slowly, and the gain that
  was tuned by feel on the robot (1.2 → 2.5 /s) was really 0.6 → 1.25 /s.
- Writing the method down, equation by equation, against the code is itself a test.

---

## 2026-10-16: A wound-up cable read as a contact, 84 mm above the part

**What happened.** On SP3, two of four reachable tacks stopped their descent in the air:
"contact" at 1.5 N with the pen 66–68 mm above the part, in both runs. A third tack,
which the reachability check had passed, was refused by the marking node: "the pen
reaches the table".

**Evidence.**
- The false contacts were at the same place both runs, 82–84 mm before the registered
  point (16–18 mm into the descent). The planned descent had no kink there: waypoints
  5 mm apart, joint-speed changes ≤ 0.004 rad/s in the fast leg. So the force grew
  slowly, not as an inertial kick. A stroke after one of them read −1 N in the air: the
  reading drifted as the arm moved.
- The marks history separated the cause:
  - every good contact (14 on E2 the day before, one on SP3) had wrist_3 within ±151°
    of home;
  - the two false ones were the only tacks beyond ±180°: −202° and −287°;
  - wrist_1 (to +139° on E2) and the elbow did not separate them.
- The cause in the plan: each transit went to the 2π-equivalent of the next pose
  nearest the previous one (continuity), so the wrist kept winding from tack to tack.
  The same tool pose was available at +73° instead of −287°.
- The table refusal: the root tack sat 4.9 mm above the table (5.5 mm plate), the pen
  was 3.5 mm above it at the tack point, and 5 mm of overshoot along a pen 35° off
  vertical reached it. The reachability check does not look at the overshoot.

**What we learned.**
- A force-gated descent senses everything that pulls on the tool, and the camera cable
  is part of the tool. Joint "continuity" is not free: on a wrist with ±360° of travel
  it can wind a cable without limit. A window of ±180° about home loses no pose (every
  pose has an equivalent inside it) and keeps the cable slack. After the fix the same
  scene plans all four tacks with wrist_3 within −174°..0.
- Rules about measured things should use what is known about them: no surface can lie
  beyond the measured table, so an overshoot that reaches it ends there instead of
  refusing the tack.
- The control group mattered. The user's objection ("yesterday E2 worked with the same
  setup") was answered by E2's own records: it never wound the wrist past 151°.

---

## 2026-10-16: The aim buzz was the command staircase, not the controller

**What happened.** On the robot, the camera aim made the wrist buzz when the fingertip
was near the centre of the image. The first guess was that a P-only controller was
not enough. A 45 s bag of the joint states (500 Hz, with effort) and the velocity
commands (50 Hz) showed that the control law was not the problem.

**Evidence.**
- The wrist joint velocities have a sharp peak at 49–51 Hz, 30–50× the noise floor, and
  the efforts (motor current) at 50 and 100 Hz.
- ~8 ms after every 20 ms command step the effort spikes (−0.4 against a ±0.05
  background) and the velocity overshoots its new value by ~25 %. The UR applies each
  velocity step as a kick.
- The 100 Hz effort tracks the size of the step between commands (correlation 0.84),
  not the commanded speed (0.13). It is 11× the level seen while the trajectory
  controller holds the arm.
- Steady turns at the 15°/s cap are quiet. Starts, stops and reversals are loud.
- Near the centre the aim starts and stops most: a 64-px (≈ 4°) deadband on the
  1280-px image, an engagement that jumps the target rate to ~8°/s, and hand tremor at
  the edge.

**What we learned.** Velocity streaming to a 500 Hz controller at 50 Hz is a staircase.
Each step's size is acceleration × command period, and the arm turns every step into a
torque kick that is audible. That is a problem of signal timing, not of the control
law: adding I or D would not have changed it. The camera rate is no limit on the
command rate here, because between images the error is recomputed from the joint
states. The cure is to interpolate the command to the controller's rate (and to start
gently near the centre). Measure first: the bag took minutes to record, and it pointed
away from the obvious suspect.

**The fix, in two steps** (same day):
1. `rate_hz` 50 → 125: each step is 2.5× smaller. On the robot this "definitely
   improved" the sound (by ear; no bag of it).
2. A C++ relay (`aim_rate_relay`) between the Python node and the controller. It ramps
   linearly between the 125 Hz rates and publishes at the UR's 500 Hz: no steps at all,
   for 8 ms of delay. Against a fake cell the largest jump between commands fell to
   0.0017 rad/s (the 50 Hz bag: p95 0.009). As a by-product it closed a safety gap: a
   `kill -9` of the aim node mid-turn used to leave its last rate on the velocity
   controller, and now the relay ramps the arm to zero within ~0.1 s.

**For a figure later.** The 50 Hz bag is `ros2_ws/rosbag2_2026_10_16-13_49_03` (8.6 MB,
not in git: keep a copy). `scripts/aim_bag_report.py <bags...>` gives the numbers per
bag: command rate, step size, the buzz index (20–250 Hz wrist effort, aiming / idle)
and the strongest vibration line. The first bag: 50 Hz, index 3.4×, a line at 50.8 Hz.
Its `--npz` writes the arrays for plotting. Planned figures:
- the wrist_1 effort spectrum, 50 Hz direct vs the relay;
- an 80 ms zoom of commanded vs measured velocity, showing the kick after each step.

**Confirmed on the robot** (the second bag, `rosbag2_2026_10_16-14_09_33`, 38 s of
aiming; also not in git):

| | 50 Hz direct | relay |
|---|---|---|
| commands | 50 Hz | 500 Hz (input 125 Hz) |
| jump between commands, median / p95 (rad/s) | 0.00104 / 0.0089 | 0.00018 / 0.0009 |
| wrist effort 20–250 Hz, aiming / idle | 3.4× | 1.7× |
| vibration line | 50.8 Hz, 9× its neighbours | none |

At 50 and 100 Hz the second bag is level with the neighbouring frequencies. The
remaining 1.7× is broadband (the aim's own accelerations), with a faint trace at the
125 Hz input rate.

**A trap in the measure.** The first version of the report named the highest bin above
20 Hz as "the peak", and on the relay bag it said "23.4 Hz". That bin was the sloped edge
of the 20 Hz high-pass, not a tone. A line has to stand out from its neighbours, not
from the whole spectrum.

---

## 2026-10-15: Finger-pointing camera aim, where rotation-only motion makes latency compensation exact

**What happened.** For human–robot interaction we added an aim mode: before the
capture, the operator points and the wrist camera turns until the fingertip is centred.
The camera's image is ~0.1 s old when the gesture is recognised, and a visual servo
that acts on old images overshoots. Because the camera only rotates about its own
optical centre (its position is held), the ray to a still fingertip, expressed in the
robot base frame, does not depend on how far away the fingertip is. So the ray from an
old image, turned with the camera pose at that image's stamp (from the joint history),
gives the exact error in the current camera frame. The latency is compensated exactly
instead of being predicted.

**Evidence** (simulation on the UR5e kinematics: 30 Hz camera, 1.5 px landmark noise,
an arm lagging 30 ms; then the node against a fake controller manager):
- A 21° turn (240 px) is centred to ~10 px in ~3.5 s at the 15°/s cap, with no
  overshoot. The roll is held within 0.02° and the optical centre within ~4–6 mm.
- With 0.2 s of image latency: compensated, the camera stops at 20.5° with no
  overshoot; uncompensated, it runs to 21.2° (past the target, then inside the
  deadband).
- The gain could go from 1.2 /s (sized for uncompensated latency) to 2.5 /s: the time
  for 20° fell from ~4.1 s to ~2.9 s to within 32 px.
- The deadband needed hysteresis that ends *inside* the inner radius. Measured from that
  radius itself, the camera crept towards it for ever and never let go of the
  controller.
- Node-level bugs found against the fake cell:
  - one logging line used both info and warn severity, and rclpy raises on that;
  - two aim nodes fought over the velocity controller. A node now refuses when the
    controller is already active.

**What we learned.** Choose the motion so that the measurement becomes easy: restricting
the aim to rotation about the optical centre removes depth from the problem, and the
latency compensation then costs only a joint-state history. Stream rates, not
trajectories, for a human in the loop. Hand the joints back to the trajectory controller
as soon as the arm is still, so the rest of the pipeline never sees the difference.
Bench numbers (time-to-aim, overshoot, the hand-lost stop) are still to be measured.

---

## 2026-10-15: Multi-view on the bench, and the one degree of freedom no camera sees

**What happened.** On the bench, multi-view refinement was first refused for curved
parts, then accepted once its acceptance rules were made consistent. Then a mitred pipe
yielded no seam at all: its spin about its own axis was registered ~36° wrong.

**Evidence.**
- SP3 (S-band): fit-up −0.9..10.4 → 0.0..0.3 mm after `refine_pose`. Marks: 2 on the
  root, one 4.4 mm (was 9.5–12.7 mm).
- E2 (25° mitre): marks 3.7–6 mm from single-view poses; 2–3.2 mm (3–4 mm on the tilted
  side) after `refine_pose`.
- The acceptance rules changed to the user's principle, "apply a correction within the
  limits":
  - the overlap may not be worse than the saved assembly's (the better refinement had
    been refused, the worse saved pose kept);
  - a pipe's spin is not judged (it does not move the seam);
  - a pipe's bore is hollow.
- E2's spin: its axis was right (25.2°), its cut 15.4° off the plate, the seam's gap
  range 26 mm. The spin that rests the cut on the plate (+36.2°) brought it to 0.4 mm.

**What we learned.**
- **A symmetric part's hidden feature is a blind spot.** A cut pipe is symmetric about
  its axis except for its cut, and the cut is exactly where it touches the part it stands
  on, out of sight. Neither single-view nor multi-view registration can measure that
  spin, but physics can: a part standing on its cut rests with the cut on its base.
- **The seam did not depend on the wrong number; the checks did.** The intersection
  curve is spin-free, while the fit-up check that guarded it was not. Knowing which
  quantity a pipeline actually depends on decides which errors matter.

---

## 2026-10-14 (night): Multi-view for curved parts: the views were enough, the neighbours were the problem

**What happened.** Before changing the multi-view refinement for curved parts, its
synthetic test case was run both ways: with the old neighbour model (each part as its
bounding box) and with each part's true shape (a signed distance built from its
registered primitive).

**Evidence** (synthetic views, 4 cameras, 0.5 mm noise):
- C1, registered 8 mm off sideways: back to within 0.08 mm both ways.
- E2 on its 25° mitre: with boxes, the plate's top cut through E2's tilted box; the
  plate was pushed 49.7 mm, both parts were refused, and E2 stayed 5 mm off. True
  shapes: 0.03 mm.
- S3 on R2: with boxes, S3's saddle flanks sit ~5 mm inside R2's box, and both parts
  were refused for overlap. True shapes: 0.08 mm.

**What we learned.** The 8–9 mm sideways error of the round parts on the bench is not a
limit of the method: views from several sides determine a pipe's position, and C1 only
needed `refine_pose`. What did not carry over from the plates was the
NEIGHBOUR model. A bounding box is exact for a plate and wrong for a pipe standing on a
cut or wrapped round another pipe. Making each part's own surface the neighbour model,
the same primitives the seams come from, is what lets the refinement accept curved
joints.

---

## 2026-10-14 (evening): The curved bench without multi-view: flat sides are what pins a pose

**What happened.** All five curved joints were registered, seamed, planned and marked end
to end with the pen: C1, E2, RR1 and SP3 on a plate, and S3 on R2. The seams, tacks,
reachability and motion worked for every stratum. The mark error did not behave the same
on every part.

**Evidence** (by hand from the root, `tack` strokes):
- plate T 2.3–2.7 mm (the 6 Oct reference); RR1 within ~3 mm;
- S3 on R2 1–7 mm, one 11 mm;
- C1 up to 14 mm and E2 up to 14.4 mm, with one side of each pipe near the root and the
  opposite side up its wall;
- SP3 9.5–12.7 mm, with 2 of 6 tacks refused because the pen holder does not fit the
  S-curve's concave side.
- The pen's contacts put C1 and E2 8–9 mm sideways of their registered poses.

**What we learned.**
- The single-view registration of a part is as good as the flat faces it shows. A
  rounded-rect tube's sides pin it to ~3 mm; a round pipe's side leaves its position
  along the view loose by ~8 mm. That is the motivation for multi-view refinement of
  curved parts.
- A 20 mm stroke along the registered seam reports more error than the touch itself on
  tight curves (it climbs the real wall). Measure accuracy with dots, demonstrate with
  strokes.

---

## 2026-10-14 (afternoon): Joint-space shortest is not what a cell should drive round a pipe

**What happened.** With the planner fixed, the transits between the tacks round a pipe
still swung the pen through big loops, up to 0.9 m off, and the arm hit things in the
cell 75 cm away. Giving APS more time made the bad ones rarer, not gone.

**Evidence** (offline, E2, the same transit):
- APS minimises weighted joint travel. Paths of nearly equal joint cost (3.5 vs 3.9 rad)
  had tip paths of 257 vs 772 mm.
- Over repeated runs:
  - 2 s gave 497–1,873 mm of tip travel;
  - 5 s gave 353–595 mm;
  - more threads, or parallel runs, were worse (they share 8 cores).
- Starting each transit 100 mm out along the pen instead of 35 mm made most transits
  consistent, but not all.
- The move a welder would program, the tool sliding in a straight Cartesian line from
  one departure point to the next while it turns, came out at 141–211 mm, at the
  minimum joint cost, identically on every run. A sampling planner only needs to step
  in when that line is blocked.

**What we learned.**
- **Optimise the quantity you care about.** For the cell that is how far the tool sweeps
  through space (what it can hit), not joint-space length.
- **Structure first, then search.** Departure points plus the Cartesian line are the
  common case; APS is the fallback for the hard ones.
- **Re-planning on every small deviation threw the good plan away.** Joining the planned
  path from where the arm actually stands kept it.

---

## 2026-10-14: The pen's contacts measure the registration; the planner was failing on its own margin

**What happened.** The first marks on curved parts (C1, a pipe on a plate; E2, a mitred
pipe) were off by up to 14 mm. On every part one side's tacks were near the root and the
opposite side's were up the pipe's wall, never out on the plate. Separately, planning
took minutes: most transits logged "Invalid start" or "Invalid goal" and fell back to a
slow planner.

**Evidence.**
- Hand-measured, opposite pairs: C1 14 / 1.2 and 6.5 / 3.7 mm; E2 14.4 / 1.2 and
  11.7 / ~0 mm.
- Every descent stops at a 1.5 N touch, so its tip is a point on the real part. Fitting
  "real tube = registered tube moved sideways, real plate = registered plate moved up or
  down" to the four contacts (rms 0.48 mm on E2):
  - E2: 8.1 mm sideways, plate 3.0 mm lower;
  - C1: 8.8 mm sideways, plate 1.2 mm lower.
- A ~45° descent turns a sideways error into one side up the wall and the other near the
  root, which is the measured pattern. The pair sums agree with the ruler (14.2 vs 15.6,
  12.0 vs 11.7 mm).
- The planner: the transit clearance is set to 90 % of an approach pose's own, and the
  2 mm safety margin on top of it made that pose itself invalid. Each fallback transit
  took 1.5–3 min; with the margin capped and the path checks on the C++ model, the same
  plan takes 17.6 s instead of 478 s.

**What we learned.**
- **The force-gated pen is also a probe.** Its contacts measure the registration error
  per joint, with no extra hardware. That is evaluation only; the cell stays
  vision-only.
- **For a small curved part seen from one side, the dominant error is sideways, ~8 mm.**
  That is much larger than the 2.3–2.7 mm of the plate T. Plates have flat faces that
  pin the pose; a pipe's round side does not. This is what multi-view refinement is for.
- **Safety margins compose.** Two individually sensible margins (90 % of the end
  clearance, +2 mm in the optimiser) together made the start of every hard transit
  infeasible, and the planner said so in its first line of output.

---

## 2026-10-09 (night): The first curved-parts bench, and three silent failures

**What happened.** The printed parts went through the live pipeline. Perception worked:
PPF named every part, and FoundationPose registered and tracked them. Behind that,
three things failed quietly:
1. **The seam step never ran.** A new module was missing from the package's explicit
   install list. Every test imports from the source tree and passed. The launched node
   imports the installed package, logged one warning, and fell back to the old
   point-cloud detector.
2. **Re-registration jumped to another part.** When the tracker lost a part, it sent the
   frame with a mask projected from the last pose. The desktop reclassified it and
   answered the plate under the part.
3. **A near miss was invisible.** S3 on R2 produced the right saddle, 69.4° against
   70° drawn, but one end of the gap reached 10.5 mm against a 10 mm tolerance, so the
   pair was dropped without a word.

**Evidence.**
- C1 → `test_objv2_ear` and E2 → ear → base on re-registration.
- PPF margins of 0.04–0.39 (R2 the thinnest).
- ICP at save refused 30.8° on R2: all of it spin about the pipe's own axis, which is
  unobservable.
- S3's axis was registered 7 mm to the side of R2's.

**What we learned.**
- A fallback that only logs makes a failure look like a result. Each one now either
  fails a test (the install list), refuses loudly (a re-registration naming another
  part), or reports the near miss with its numbers.
- Symmetry must be told to the estimator. An axisymmetric part's spin is noise, so the
  gate measures only the tilt of the axis.

---

## 2026-10-09 (evening): A loop round a pipe needs a pen roll per tack

**What happened.** The tack planner chose one pen roll per seam and capped the joint
step between consecutive tacks at 69°. That rule had served the straight plate seams
well. On the first closed seam, the 4 tacks round the 62 mm pipe C1, it failed the
whole seam at the second tack: the wrist would have to turn 115°. The collision model
also boxed each pipe with one box, whose corners stood 41 % of r (13 mm on C1) outside
the wall, right where 45° tacks sit.

**Evidence.**
- With a roll per tack (chosen by clearance up to 10 mm, then the smallest joint step),
  bench-like scenes reach every tack of C1, E2 and RR1, with 6.6–9.7 mm minimum
  clearance.
- The two failures are geometric and reported, not forced:
  - SP3: 4/6, the holder within 1.7 mm of the band at its concave lobes;
  - S3 on R2: 3/4, the far side has no elbow-up solution.
- Pipes as 6 rotated boxes stand ≤ 3.3 % of r proud (1 mm on C1). Mitred and
  saddle-cut pipes become sector boxes, each from its own lowest cut point. Bands become
  box chains within 1 mm. The C++ planner did not change.

**What we learned.** On a straight seam the torch frame is fixed, so "one orientation
per seam" is a smoothness rule. On a closed seam the frame rotates through 360°, and the
same rule becomes an impossibility. The right unit of planning follows the seam's
geometry: per seam for lines, per tack for curves, with each move between tacks left
to the transit planner.

---

## 2026-10-09: Fitting printed parts back to analytic primitives; a CAD that looked right was not

**What happened.** The first six 3D-printed curved parts were fitted back to WeldSet
primitives from their CAD meshes. Each fit was checked in both directions:
- CAD vertices onto the primitive;
- primitive vertices onto the CAD;
- plus the volume.

Five fitted. One, the S-curve stiffener SP3, was refused. Its second side had been
drawn as the first curve **shifted 5 mm sideways**, not offset along the normal. The
model looks right in the CAD view, and the slicer prints it.

**Evidence.**
- C1, E2, R2, S3 (tubes) and RR1 (rounded-rect tube) verify at 0.004–0.057 mm, with
  volume errors of 0.0–0.24 %: only mesh chord error is left.
- SP3's wall ranges from 2.4 to 5.0 mm along the band; the thin parts are where the
  curve runs about 60° to the shift direction. The best constant band would miss the
  real part by about 1.3 mm.
- S3's saddle end is cut at r 51.04 mm, while the run pipe R2 is r 50. The joint
  therefore has a built-in root gap of about 1 mm.

**What we learned.**
- Ground truth from CAD is only as exact as the CAD's construction. A
  translated-copy band is a common drawing shortcut, and it silently breaks "constant
  thickness".
- Checking the fit **both ways** matters: CAD→primitive alone accepts an entry that is
  too long or too thick.
- Fitting refuses with a measured reason instead of approximating. That is the same rule
  as the box registry, and it turned a modelling slip into a one-line finding before
  any bench time was spent.

**Follow-up, same day.** SP3 was redrawn as a true offset and reprinted. The fit split
its cap outline at the four corners and fitted cubic splines to both sides and the
midline. It recovered **the spline that was drawn**: 4 control points (0, −110),
(−200, 0), (200, 0), (0, 110), to 3·10⁻⁶ mm, verified at 0.05 mm. Two numerical
lessons:
- solving the control points and the points' curve parameters together stalls (0.06 mm)
  unless it starts from linear fits alternated with re-projection;
- a "nearest dense sample" error measure adds the sampling gap (≈ 0.1 mm here) to the
  error it reports, while the solver's residual is the real distance.

With the parts registered, the seams of a pipe on a plate, a mitred pipe, a saddle, a
rounded-rect tube and a curved stiffener all follow from the registered surfaces
(`curved_seams.py`). The pose error shows up as fit-up along the curve, for example a
0.4–3.6 mm gap range for a 3° tilt, never as a different seam.

---

## 2026-10-06 (evening): A tracker is not a registration; and a planner needs fast collision checks

**What happened (1).** The first end-to-end run with FoundationPose tracking worked
mechanically, but:
- the saved parts interpenetrated by 6–11 mm;
- `refine_pose` rejected both parts (they would still overlap by 3.8 / 4.0 mm);
- the marks were 12 mm early on one seam, with no contact at all on the other.

With ICP tracking the saved pose had always been an ICP pose; with FoundationPose it was
the tracker's render-and-compare estimate. On a textureless 8 mm plate seen from ~0.6 m
that estimate is good enough to follow a part, but not to weld it.

**Fix:** at `save_object`, ICP on 5 fresh live clouds from the averaged tracker pose,
used only when it fits and the correction stays within limits. On a rendered plate it
took a 4.7 mm / 1.5° tracker error to 0.01 mm along the normal and 0.4° tilt. The
remaining 1–2 mm is in the plate's own plane, the direction one view cannot fix; that
is `refine_pose`'s job.

**What happened (2).** The transits deviated: the planner took the first RRT-Connect
path. OMPL's AnytimePathShortening (parallel planners + path hybridization +
shortcutting) is the remedy, but its Python bindings do not exist, and a Python
collision callback would serialize its threads.

**Fix:** the collision model ported to C++ (a pybind11 module) and checked *against*
the Python model rather than trusted:

| quantity | result |
|---|---|
| FK | equal to 1e-12 |
| `is_valid` | identical on 8 800 random and near-contact configurations |
| distances | equal to 1e-9 |
| speed | 590× faster |
| front↔back transit | ~6× shorter weighted joint travel at a 1 s budget |
| planner threads | CPU/wall 4.8 |

**What we learned:**
1. **A tracker answers "where is it now", a registration answers "where exactly is
   it".** Keep each for its job, and refine before freezing.
2. **To port a model, test the port against the original on the configurations where
   they are most likely to differ** (bisected near the collision boundary), not only on
   random ones.
   - The equivalence test found nothing wrong with the geometry. It did find a pybind11
     output bug that a "looks right" test would have missed, and one exact tie decided
     by the last bit.

---

## 2026-10-06: Live FoundationPose tracking: register on the desktop, track on the laptop

**What happened:** the plan was one GPU host doing both jobs over the network. Hardware
decided otherwise:

- A full-frame `register()` (SAM2 + PPF + the scorer, ~250 hypotheses) does not fit the
  laptop's 8 GB RTX 4060. It stays on the desktop.
- Tracking needs only the refiner (~300 MB), so it runs on the laptop, in the same
  Docker image, next to the camera. Frames never cross the network; only a lost part
  sends one frame (plus the CAD silhouette as mask) back to the desktop to re-register.

**Evidence** (laptop, a stand-in camera publishing a saved frame at 30 Hz):

| quantity | result |
|---|---|
| pose rate | 25–29 Hz (ICP tracking: ~10 Hz on the CPU) |
| delay, image → pose, raw bytes over localhost | 70–90 ms |
| delay with JPEG/PNG encoding | ~100 ms |
| re-registration on the desktop | 4.0 s |

- Encoding only costs time when nothing crosses a network.
- 2 frames in flight doubles the rate over 1 at the same delay.

**Wiring into the cell:**

- The ICP node keeps everything stationary (`run_icp`, `save_object`, `refine_pose`).
  With `tracking_source: fp` it averages the tracker's frames at rest.
- Each tracker pose is put into `base_link` with TF at its **own image stamp** before
  averaging. Camera-frame poses from a moving wrist camera cannot be averaged, because
  each lives in a different frame.
- The bridge now stamps detections with the **registered** frame's stamp instead of the
  reply time. The robot pose at the seed is then the one the image was taken at, even
  when capture, click and registration took a minute. The tracker's "stale seed" rule had
  to change with it: only a latched detection delivered at start-up may be stale.

**What we learned:** split a learned pipeline by what each stage needs, not by where the
software happens to run.

- Registration is rare and heavy, so it goes on the big GPU.
- Tracking is frequent and light, so it goes on the machine with the camera.

The network then carries only the rare event, and the frequent one stays local. Both
machines run the same Docker image, so the split costs no extra maintenance.

---

## 2026-10-02 (evening): Decisions: no touch sensing, FoundationPose for tracking

**What happened:** with the marks at ~2.5 mm by vision alone, two open questions were
settled.

**No touch sensing in the method.** The cell is framed academically: a scenario where the
parts cannot be touched must remain valid. Touches stay in two roles only:

- calibration: pen TCP, table plane, the Tare's ground-truth distance;
- independent measurement of the error (`touch_probe.py`).

They are never a step that corrects a tack. The evidence that this is enough: every
millimetre from 8 mm down to 2.5 mm came from vision and calibration, not from contact:

- the ICP normal gate;
- the depth Tare;
- the extrinsic tilt;
- the multi-view refinement.

**Tracking: FoundationPose instead of ICP, no Kalman for now.**

- ICP runs on the CPU. Each call is seconds of nearest-neighbour search and Gauss-Newton,
  far too slow to follow a part that moves. It is the right tool for what it is used for
  in the literature: aligning point clouds of a stationary object. Here that means the
  `run_icp` seed and the `refine_pose` multi-view refinement.
- FoundationPose's tracking mode registers once and then refines frame to frame on the
  GPU at tens of Hz.
- The planned Kalman fusion of FoundationPose and ICP is dropped for now. It would fuse a
  fast tracker with a slow one that adds nothing while the part moves.

**The open problem this creates is systems, not vision.** FoundationPose runs in Docker on
a GPU host reached over Tailscale. A live pose in RViz needs frames streamed there and
poses streamed back fast enough. The candidates, in `todo.md`, are:

- HTTP keep-alive;
- a WebSocket or gRPC stream;
- ROS 2 inside the container (Zenoh or a discovery server across Tailscale);
- tracking locally on the laptop's RTX 4060.

**What we learned:** split the work by the regime each tool suits.

- A stationary part, millimetre accuracy, seconds allowed: ICP and the multi-view
  refinement (CPU).
- A moving part, tens of Hz: a learned tracker on the GPU.

Choosing one of them does not remove the need for the other; they answer different
questions.

---

## 2026-10-02 (15:00): Headline: all tacks within ~2.5 mm

**The full chain:** calibrated kinematics → Tare-corrected depth → refined extrinsic tilt
→ registration → `refine_pose` (4 close views, online self-calibration iterated, the prior
corrected by R_scan·d, gap measured) → `welding_points` → reachability → marking.

**Results:**

- Both parts ACCEPTED and applied.
- d = (1.61, 3.57, −5.92) mm in the camera frame, 7.1 mm of correction from the camera at
  the scan pose.
- The fit-up warning flagged the ear's foot at 0.6–2.0 mm above the base, against the
  1.6 mm level C limit.
- **Marks:** every tack within about 2.5 mm, on both seams. The first stroke ended early
  but left a dot inside that range.

For comparison:

| when | mark error |
|---|---|
| 28 Sep | 3.7–4.3 mm (with the kinematic error) |
| 1 Oct | 3–8 mm |
| this morning | 14–16 mm (the straddle, the unmodelled plate, the depth bias) |
| now | ≈ 2.5 mm |

**What is left:**

- Contacts 2.8–6.3 mm EARLY along the pen on all four tacks, both sides, so a vertical
  offset, not a sideways one.
- Pen touches: base top +4.8 / +4.7 mm (the real surface is higher than the refined pose);
  ear faces +1.2 / +4.1 mm.

**Reading:** before `refine_pose` the camera placed surfaces about 2 mm high
(`extrinsic_check`); the online correction then lowered the parts by about 7 mm
vertically. So it over-corrected the height by about 4–5 mm. The direction that moves
every view's cloud up or down together is the one the 45°/60° views separate worst: only
via the 60° view, with model leftovers (the depth trend) leaking in.

**Consequences:**

- Do NOT promote a self-calibration from these runs; all of them carry that vertical bias.
- Next step: anchor the height to the pen-referenced table (`extrinsic_check`, which
  agrees to about 2 mm across the working range), and let the online correction apply
  only the horizontal part of d.

**Caveat (the user):** the parts are not fixed in place and can move a millimetre or so
between the scan, the marking and the touches.

---

## 2026-10-02: Multi-view refinement on the bench after the depth fix

### What happened

Three `refine_pose` runs on the same untouched parts:

- **The views were consistent with a pure camera translation:** d = (0.41, 4.54, −5.00),
  (−0.12, 4.05, −4.78) and (0.23, 4.29, −4.99) mm in the camera frame.
- **After taking d out, the views agreed to 0.1–0.2 mm,** with fit RMS 0.73–0.77 mm. The
  RMS was 0.96 mm under the depth bias of the day before.
- **Yet both parts were rejected:** each run "changed the fit-up" by about 8 mm.

### Cause

The saved poses were registered through the same camera, from the scan pose, so they
carry that view's share of the error, R_scan·d. The run took d out of its views, but
held the parts' unmeasured directions at the uncorrected saved pose:

- the base's slide in its own plane stayed put, while
- the ear's measured position moved by the camera error.

The result was a fake relative change between the parts.

### Fix

Take R_scan·d out of the prior too. Each saved object already records its scan camera
(`T_static_camera`). Replaying the same three captures offline with the fix:

- **Runs 2 and 3 accepted.** Corrections of 8–10 mm, of which 6.3–6.6 mm is the camera
  error at the scan pose.
- **The root-relevant quantities repeat to under 1 mm between runs:** the ear's face to
  0.66 mm / 0.08°, the base top at the ear's foot to 0.24 mm.
- **The base's unmeasured in-plane slide and yaw differ by 2.7 mm / 0.48° between runs**:
  in-plane only, and only through the prior.
- **A synthetic test now covers it:** saved poses carrying R_scan·d, views carrying R_cam·d.
  The result lands within 0.5 mm of the truth, the unmeasured slide included.

### Self-calibration says "not ready", and why that is right

- **A fourth run from earlier the same day,** with the same extrinsic file but another
  scene and view set, gave d = (−0.52, 2.04, −3.93): 2.5 mm from the other three. The
  spread rule (1 mm) refused to write a calibration.
- **The three agreeing runs are repeat captures** of one scene from the same four views.
  They show repeatability, not correctness.
- **d therefore absorbs more than the extrinsic translation.** It also picks up
  view-dependent leftovers: the 1.1 mm depth trend over range, the 0.07° tilt residual,
  and kinematic residuals. Different view sets project those differently.

### Then: a standing plate's in-plane rotation is the weak spot

A fresh registration at 14:17 put the ear 3.6° off the 14:06 one, rotated in its own
plane, about its normal. Its lean from vertical was about the same, 0.18° vs 0.35°. The
multi-view refinement wanted to correct that by 3.07°, all of it in-plane.

How the ear's foot sits against the base top:

| ear pose | foot end 1 | foot end 2 | |
|---|---|---|---|
| saved | −2.3 mm | +0.8 mm | one end sunk into the base |
| refined, no limits | +0.8 mm | +3.0 mm | lifted, still tilted 2.3 mm along its 250 mm length |
| reality | ≈ 0 | ≈ 0 | it stands on the base |

- **Why the camera can't pin it down:** only the plate's 8 mm top and end edges constrain
  that rotation, so the views barely measure it ("not measured: turn about its normal").
  The acceptance rules rightly refused a 3° change in that direction.
- **The same weakness behind an older symptom:** the varying "fit-up gap 0.8–3.6 mm" that
  `welding_points` reported registration after registration. The gap was the ear's foot
  tilted along its length: registration error, not a real gap.
- **Why it matters:** the root height changes by that much from one end of the seam to the
  other.
- **First idea: physics.** The ear rests on the base, so a two-sided "resting contact"
  (the foot pulled ONTO the neighbour's face) would fix both the height and that rotation.
  The cost is that the fit-up gap becomes an assumption.

### Resolution: measure the gap and warn; don't assume it

**The user's requirement:** "an operator who places the parts too far apart must be
told." Fillet root gaps have a limit: ISO 5817:2023 Table 1 no. 617, which weldgen already
implements. For 8 mm plates with a throat of a = 0.7·t the limit is 1.06 mm at level B,
1.62 mm at C and 2.68 mm at D. Parts never interpenetrate (the overlap rule), and a
gap is information.

**What the experiments showed:**

1. **The resting pull overrides the data.** A synthetic 3 mm gap was pulled below 1 mm,
   unwarned. On a non-flush synthetic truth the pull moved the ear 1.2 mm off it. So the
   resting contact is an option, OFF by default.
2. **The real cause of the rejections was again a relative criterion.** A part direction
   counted as "measured" only with at least 5% of the strongest direction's information,
   and a plate's faces carry thousands of points. Switched to absolute uncertainty: a
   direction counts as measured at a std of 0.5 mm or better.
3. **With that, the views alone determine the standing plate.** Four real runs, from two
   different registrations, are all accepted. They agree on the surfaces to 0.12–0.41 mm
   (base) and 0.07–0.38 mm (ear), and the run from the other registration agrees to
   0.4 mm.
4. **The gap is measured and warned.** All four runs see the ear's foot 0.5–0.7 mm above
   the base at one end and 2.0–2.8 mm at the other, over the level C limit, so a WARNING.
   It's consistent across registrations, so it's real or a systematic sensor effect, not
   noise. To check by hand: a feeler gauge at the foot.
5. **Exact-box synthetic test:** the ear placed 3 mm off is measured within 0.7 mm and
   warned; placed flush, there is no warning.

**A limitation to report:** the base's slide within its own plane still varies 1–3 mm run
to run, although the absolute criterion counts it as measured. It rests on grazing edge
points, which are noisier and more correlated than the noise model assumes. It doesn't
move the weld roots (base top and ear faces), but the uncertainty estimate is optimistic
there.

### What we learned

1. **A correction learned from the data must be applied consistently** to everything that
   carries the same error, here both the views and the prior. Otherwise the uncorrected
   parts show up as fake geometric changes.
2. **Repeat captures of one scene are not independent evidence for a calibration.** The
   self-calibration should count distinct scenes or view sets: key runs by the registration
   (the assembly) and require 3 distinct ones.
3. **"Online" correction (per run) and "persistent" correction (the extrinsic file) need
   different evidence.** Per run, d only has to make the views agree. Written into the
   extrinsic, it has to hold across scenes.

---

## 2026-10-02: The camera's depth was range-dependent; Tare fixed it on the second try

### What happened

After the kinematics, ICP and holder fixes, every pen mark still met the surface early:
8.3–8.8 mm along the pen on all four tacks, both sides of the T. Marks landed 3–7 mm off.

The registration agreed with the camera's own cloud. `check_registration`: base +0.3 mm,
ear −0.1 mm. The pen disagreed: touching the base top read +6.0 and +7.7 mm above the
registered face, while the ear faces read +0.1 and +3.8 mm.

So the camera's picture and the robot's frame were about 7 mm apart in height.

### Diagnosis

The multi-view capture (`refine_pose`, 4 views at 0.4 m) gave the decisive evidence.
Taking the base top's height from each view separately, against the saved registration:

| source | range to the base top | base top vs registration |
|---|---|---|
| pen touches (truth) | — | +5.9 / +7.8 mm |
| 4 close views | 364–477 mm | +3.9 / +4.1 / +4.3 / +4.3 mm |
| scan-home view (the registration) | ~609 mm | 0 (by definition) |

So the error grows with the distance from the camera:

- **at the scan home:** about 6.9 mm low;
- **in the close views:** about 2.8 mm low.

Including the viewing angles, two models predict different ratios between those:

| model of the depth error | predicted ratio |
|---|---|
| grows linearly with range | 1.8 |
| grows with range² | 2.6 |
| **measured** | **2.5** |

The range² law is a stereo camera's signature: a small disparity offset δ gives a depth
error of z²·δ/(f·B).

### Confirmation

`extrinsic_check`: the camera looking down at the bare table from three heights, all over
the same spot, compared with the pen-touched plane:

| camera range | camera vs pen plane |
|---|---|
| 291 mm | +1.92 mm |
| 439 mm | +0.31 mm |
| 626 mm | −3.28 mm |

- **Fit:** error = a + k·z², with k ≈ −17 mm/m² (depth reported too long). It predicts
  the middle point to 0.2 mm; a straight-line fit misses it by 0.7 mm.
- **Implied disparity offset:** about 0.6 px.
- **Size:** k = −17 mm/m² is about 6.6 mm at 0.62 m and 2.7 mm at 0.4 m, which matches
  the parts.

### Fix, attempt 1: on-chip calibration plus Tare, distance entered by hand

It overshot. The error flipped sign and became linear:

| camera range | camera vs pen plane |
|---|---|
| 285 mm | +1.71 mm |
| 423 mm | +3.25 mm |
| 604 mm | +5.24 mm |

That's +11.1 mm per metre, with the middle point on the line to within 0.01 mm: a depth
SCALE error of about 1.1%, now reading too short.

- **Hypothesis, not confirmed:** the ground truth entered for Tare was measured from the
  wrong origin. The D435 depth origin sits 4.2 mm behind the front glass. A few mm
  wrong at a 0.3–0.6 m target is a 0.7–1.4% scale error, which is the size we saw.

### Fix, attempt 2: Tare against a distance computed from the robot

1. **Re-measured the table plane** with the pen (7 touches, new centre (−0.143, 0.426),
   z −96.15 mm). The old one was from 28 Sep, and by 29 Sep the pen read 1–3 mm off it.
2. **Computed the Tare ground truth in the robot's frame** with `scripts/tare_distance.py`.
   It takes the camera pose from `/joint_states` through the calibrated kinematics and the
   extrinsic file, and returns the depth along the optical axis to the pen plane.
3. **Set up the camera:**
   - square to the TABLE, not to the floor: the table is tilted 1.57°, so "straight
     down" in world terms was 1.69° off;
   - its axis landing on the touched patch;
   - about 0.5 m away.

Result, over the touched patch:

| camera range | camera vs pen plane |
|---|---|
| 297 mm | +0.29 mm |
| 443 mm | +1.06 mm |
| 657 mm | +1.43 mm |

Across the range that's +1.1 mm, against −5.2 mm before any calibration and +3.5 mm after
the first Tare. At the scan home (~0.6 m), surfaces now land about 1.4 mm high instead of
about 7 mm low.

**The remaining tilt, separated:** the same spot at four wrist yaws (−130, −53, 46,
140°; 270° spread, 0.46 m range):

| part of the tilt | size |
|---|---|
| camera-fixed (extrinsic rotation, or the depth sensor after Tare) | 0.49° |
| world-fixed (the table there vs the pen plane) | 0.44° |
| residual | 0.05° |

- `refine_extrinsic_from_table.py` gives a correction of 0.488° about the camera's x axis
  (fit residual 0.07°, conditioning 1.00); it moves points 2.6 mm at a 300 mm range.
- The table's own 0.44° came out separately: it is NOT a camera error, and a single-yaw
  check would have mixed the two.
- Written as `T_tcp_to_cam_refined.npy` and promoted.

**Re-check after promotion** (same spot, wrist at −136, −46, 44, 134°):

- **Every view's tilt now points the same way:** 137–148°, 0.36–0.51°, mean 0.44° toward
  143°. That is the table's own tilt, matching the 0.44° separated above.
- **The part that turns with the wrist (the camera) is about 0.07°,** down from 0.49°.
- **Height:** +1.4 to +2.5 mm. The spread fits the 0.44° table tilt across view spots up
  to 180 mm apart. What remains is a constant of about +2.0 mm at a 0.46 m range: the
  camera places surfaces about 2 mm high.
- **Consequence for marking:** on a 45° approach the pen must travel about 2.8 mm past
  the plan, right at the 3 mm overshoot. Marking tests now use `overshoot_m` 6 mm until
  the constant is calibrated out (multi-view self-calibration, or a touch-based offset).

**Calibration state after 2026-10-02:**

| quantity | value |
|---|---|
| depth trend over 0.3–0.65 m | ≈ 1.1 mm |
| camera tilt | ≈ 0.07° |
| constant height offset | ≈ +2 mm |

Before the day it was −5.2 mm over that range, a 0.49° camera tilt, and about −7 mm at the
scan home.

### Side effects worth reporting

- **The multi-view refinement failed safely under the depth bias.** The close views
  disagreed with each other in a way a camera translation can't explain: fit RMS
  0.96 mm, against 0.35 mm on synthetic data. The online correction couldn't remove a
  range-dependent error. The acceptance rules rejected both parts ("fit-up changed
  11.4 mm / 2.0°"), so the assembly was not corrupted.
- **The self-calibration history recorded a wrong extrinsic offset.** It logged
  (−2.3, −2.0, 1.1) mm, which was the depth bias mis-attributed to the extrinsic. The
  history is keyed on the extrinsic FILE, but recalibrating the camera's depth also
  invalidates earlier runs. The key should include the depth calibration state.

### What we learned

1. **A stereo depth camera's error depends on range, as range² from a disparity offset.**
   A check at one distance says little. Validate at three or more ranges spanning the
   working volume (here 0.3–0.65 m).
2. **The vendor's Tare is only as good as its ground-truth distance.** The distance needs
   a well-defined origin. Deriving it from the robot's own frame (kinematics + extrinsic
   + a pen-touched plane) makes the camera consistent with the frame the robot acts in.
   That consistency is what marking needs.
3. **A touch reference is what exposed it.** The registration agreed with its own camera
   to well under a millimetre, while being 7 mm off in the robot's frame. Vision checking
   vision can't see a shared bias.
4. **Several views at different ranges turn a hidden bias into a measurable
   inconsistency.** That's diagnostic value even when the refinement itself has to be
   rejected.
5. **Order of calibration matters:** robot kinematics, then the pen TCP and touched plane,
   then camera depth (Tare), then the extrinsic (tilt, then translation). A step done on
   top of an uncorrected earlier one learns that earlier error.

---

## Earlier experiences (2026-09-28 … 10-01), in brief

### 2026-09-29: Kinematic model mismatch

- **What:** TF and the planner used nominal UR5e kinematics; the robot uses its factory
  calibration.
- **Size:** 0.55° at the camera, and 2.4–4.2 mm at the pen across poses.
- **Lesson:** every frame consumer must use the same kinematic model. Shared code now
  carries the model, and reports record which one they used.

### 2026-09-29: Thin-plate face straddle in ICP

- **What:** an 8 mm standing plate registered leaning 6.5°: its hidden back face had
  paired with the visible face, so the model straddled its own two faces.
- **Effect:** the weld root was 10 mm off, while the "fit" looked fine.
- **Fix:** a normal-compatibility gate (60°) brought the lean to 0.3–0.8° and the root to
  ±0.2 mm on the same data.
- **Lesson:** model-to-scene ICP needs visibility or normal gating for thin parts.

### 2026-09-29: A too-conservative tool model, hidden by a wrong registration

- **What:** the holder modelled as a 42 mm capsule cleared a square T by only 1.1 mm. Some
  seams counted as reachable only because the straddled registration had opened the
  corner to 96°.
- **Fix:** the envelope from the holder's CAD gives 15.5 mm.
- **Lesson:** fixing one error can unmask another.

### 2026-09-29: An unmodelled 7 mm plate

- **What:** an extra metal plate under the ear produced 9.7 mm early contact (7 mm / cos 45°).
- **The signal was there:** the registration had already reported a fit-up gap of
  0.9–4.6 mm.
- **Lesson:** treat unexpected fit-up gaps as a scene check.

### 2026-09-29 / 10-01: Motion-safety lessons

- **Transit clearance:** with the tack clearance (3 mm) also used for free moves, a
  transit passed 3.7 mm from the ear and hit it at 9 N. Free moves now keep 20 mm.
- **Wrist wind-up:** after rolled tacks, the home path arrived one wrist turn off
  (5.42 rad instead of −0.86). It now returns to the exact home joints.
- **Force-sensor drift:** after a power cycle the F/T sensor read 7 N at rest, and every
  first transit aborted. The bias is now re-measured before every free move.

### 2026-10-01: Time between registration and marking

- **What:** registered at 12:47, marked around 14:40. By then the registration disagreed
  with the live cloud by 3.7–4.6 mm: either the parts moved or the camera drifted.
- **Effect:** the marks were off by 12.5–12.9 mm on one side and 2–2.9 mm on the other.
- **Rule since:** check right after registering, mark right after checking.

### 2026-10-01: Multi-view refinement, synthetic findings

- **The joint fit does NOT cancel an extrinsic translation error.** The part common to
  all views stays. Estimating it (d) and taking it out does: recovered to 0.2 mm, then
  both parts within 0.1 mm of the truth.
- **"Determined" must be judged in absolute terms.** One direction of d looked weak in
  relative terms (4% of the strongest), yet was measured to 0.16 mm.
- **Our own synthetic renderer was biased at first.** Z-buffering surface samples biased
  every view about 1 mm toward its camera, which faked an extrinsic error. Exact ray
  casting removed it.
- **The feared lap-joint swap never happened.** The rule meant to prevent it only cost
  correction range.
