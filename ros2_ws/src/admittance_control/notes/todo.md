# Open work, both projects (2026-10-08)

*Open items only. What was done, why and with which numbers lives in the README (§14
placement accuracy, §15 multi-view refinement, §16 camera depth calibration), in
`notes/thesis_notes.md` (the running log of experiences, newest first) and in the plans:
- `realtime_fp.md` (FoundationPose tracking);
- `aps_transit_plan.md` (the transit planner);
- `multiview_refine_plan.md`;
- `seam_two_modes_plan.md` (perception);
- `pen_marking_plan.md` (motion);
- `curved_parts_print_list.md` (parts to print);
- `weld_generator/notes/dataset_plan.md` + `phase9_plan.md` (dataset).*

## Where we are

Mode A runs end to end on the robot, by gestures, and the pen marks every tack within
**2.3–2.7 mm** (2026-10-06, possibly within the measurement error; ~8 mm on 24 Sep).
The chain:

1. calibrated kinematics; camera depth Tare'd against the robot; extrinsic tilt refined;
2. register (desktop: SAM2 → PPF → FoundationPose);
3. **track the part while it is moved: FoundationPose on the laptop's GPU** (25–29 Hz);
4. **save:** robust mean of the tracker poses at rest, then **ICP on 5 live clouds**;
5. `~/refine_pose`: 4 close views, online camera-offset correction, ISO 5817 fit-up check;
6. seams and tacks (mode A, D4 rule, tackrule-0.1);
7. reachability; transits by **OMPL's AnytimePathShortening (C++)**, spline, TOTG;
   descents with a roll fallback;
8. force-gated touch; dot or stroke.

## Decisions

- **2026-10-02: no touch sensing.** The method is vision-only. Touches are used only to
  calibrate (pen TCP, table plane, Tare distance) and as the independent reference that
  measures the error (`touch_probe.py`).
- **2026-10-02/06: tracking is FoundationPose's** (`tracking_source: fp`, the default).
  - The desktop registers; the laptop tracks.
  - ICP keeps the stationary work: `run_icp`, the ICP at `save_object`, `refine_pose`.
  - No Kalman fusion.
- **2026-10-06: transits by APS** (`transit_planner: aps`, the default), with RRT-Connect
  as the fallback.

## FOUND IN THE THESIS REVIEW (2026-10-20)

The line-by-line review of both projects for the thesis (`thesis/notes/review_2026-10-20/`,
index `thesis/MATERIAL_MAP.md`). Nothing in the code was changed.

**Code (the cell)**
- [x] **`kinematics.ur5e_jacobian` has doubled angular rows** (`kinematics.py:296-303`): the rotation
  difference $R(q+\varepsilon)R(q-\varepsilon)^\top\approx I+2\varepsilon[\omega]_\times$ is divided by
  $2\varepsilon$, not $4\varepsilon$. Reproduced 2026-10-20: every angular entry is exactly 2× the true
  one; the linear rows are right. Effect: the camera aim turns at **half** the commanded rate
  (K_eff = 1.25 /s, cap 7.5°/s, roll gain 0.75 /s) and its optical centre drifts up to ~8 mm/s against the
  P pull; `ik_solve` converges more slowly but to the right pose. The aim test checks with the same
  Jacobian (`test_tool0_twist_keeps_the_optical_centre_still`), so it cannot catch it.
  Fix: divide by $4\varepsilon$ (or use $\log(R(q+\varepsilon e_i)R(q)^\top)/\varepsilon$); to keep the
  behaviour tested on 2026-10-15/16, halve `gain_per_s`, `roll_gain_per_s`, `max_rate_deg_s` and
  `max_acc_deg_s2`; add a test of the Jacobian against finite differences of the FK; re-test on the robot
  (record a bag). Then update Ch. 3 §3.4.2 (the TODO there) and Appendix A. THESIS_PLAN decision #11.
  **Done 2026-10-22**: 4ε, the four values halved (1.25 /s, 0.75 /s, 7.5°/s, 30°/s²), a Jacobian-vs-FK test
  and an achieved-rate check in the closed loop; Ch. 3 and Appendix A updated. Left: re-record one aiming
  bag on the robot.
- [x] Camera images are stamped with the ROS clock when `realsense_camera_node.py` publishes them, not
  with the exposure time; every "pose at the image stamp" inherits the offset. Measure it once (the aim's
  latency test) or use the driver's hardware stamp. **Done 2026-10-22**: the colour frame's global time,
  moved to mid-exposure by the metadata (`admittance_control/frame_stamp.py`, `stamp_source`). Left: read
  the node's 30 s log on the bench (age at publish, depth - colour gap) for Ch. 6.
- [x] `multiview_refine._thickness_mm` takes a part's smallest bounding-box extent as its thickness: for a
  tube that is its diameter or length, not its wall, so the ISO 5817 fit-up warning for tube pairs uses
  the wrong gauge. Use the registry's gauge. **Done 2026-10-22** (`_gauge_mm`, rounded to 0.01 mm: C1's
  wall is fitted at 3.000002 mm).
- [x] Stale comments and docstrings (no behaviour change): `camera_aim.py` says 50 Hz (125 Hz);
  `collision.py:20-22` says box-box inflates by the clearance (it does not); `config/pen_tool.json`
  `_comment` says the planner uses the nominal chain (calibrated since 2026-09-29); the `kinematics.py`
  header "RRT-Connect Planner"; the `package.xml` description; `test_multiview_touching_parts.py`
  docstring (lap rule is off); `srv/ComputeTOTG.srv` default 0.1 (node 0.02); `marking.py` 33 vs 34
  boxes; `marking.aps_path` docstring ("Python model"); `tack_marking_node.py` docstring (bias at the
  approach point: it is at the departure point); `MarkingConfig` defaults (10 mm, 15°) differ from
  `marking.json` (3 mm, 30°); `contact_error.py` docstring ±15 mm vs `span` 25 mm, and the script is not
  installed; `scripts_in_foundationpose/server.py` comment `threaded=False` vs code `True`;
  `scripts_in_foundationpose/foundationpose_bridge_node.py` is an old copy (439 lines of diff): delete
  or mirror. **Done 2026-10-22**, all but the last: `contact_error.py` and `aim_bag_report.py` are now
  installed; `MarkingConfig` keeps its defaults, with a docstring saying marking.json overrides two of
  them; E2 is 33 boxes, its scene 34 (both comments were right about different things).
- [x] DECIDE: delete `scripts/scripts_in_foundationpose/foundationpose_bridge_node.py` (the old copy of
  the bridge) or mirror the live one into it. **Done 2026-10-26**: deleted here and in the FoundationPose
  container.

- [x] `seam_from_registration.compute_tacks` hands weldgen's tack rule `primitive = "sweptslab"` and no
  `params`, so `tacks._member_gauge_mm`'s swept-band case (`"swept_slab"`, z0/z1) never fires: the
  gauge of a band is then its stored thickness, not min(thickness, height). Harmless for the printed
  stiffener (SP3: wall 5 mm < height 80 mm), wrong for a band lower than it is thick, such as an
  arc-butt plate (verification V3 #44). **Done 2026-10-22**: `scene_objects` writes the entries with
  weldgen's own serialisers, for all six primitive types; tests for each type and for a flat curved bar
  (t 8 → 6 mm).

**Code (weld_generator)**: the seam finder's `Self_ideas/test2_cagdas/seamfind/walk.theta_r` uses the
plan's angle formula $\arcsin((1-\bar r)/\alpha)$ for a step the implementation no longer takes; the
implemented step gives $d_{k+1}=d_k(1-\alpha\sin^2\theta)$, so the estimate must be
$\arcsin\sqrt{(1-\bar r)/\alpha}$ (it reads 19/36/55° for 30/45/60° joints). No benchmark score depends
on it (`angle_check` off). Then the P1 defects in `thesis/notes/weldset_code_review_2026-10-20.md` (exterior
flag on thin stacked plates, interpenetrating parts, the coplanar-arm comparison, the fixture twins'
yaw, the grooved butts) and its "smallest fix set" (5 steps, then regenerate and re-run the affected
strata on the desktop). THESIS_PLAN decision #10.

**ICRA submission**: 12 statements that do not match the code or the final batch (the same note, last
section). Fix in the camera-ready if accepted; do not carry them into the thesis. (Checked against the
paper source 2026-10-22: items 1-10 are in the paper, 11-12 are in MANUAL §8.3/§9 and notebook 15, and
one more paper sentence disagrees with its own Table II: "within 1.5 mm on every class", T is 1.55 mm.)

False icra statements:

## The 12 ICRA statements

I checked these against `weld_generator/paper/icra2027/submission/root.tex` (dated 2026-09-18). If the version you submitted from the desktop differs, the line numbers may shift.

1. **Line 79:** "densified to 0.5 mm spacing and matched at a tolerance τ = 3 mm". The code densifies at 1.0 mm and matches seams on 0.25 mm samples. The matching has no tolerance; only F1 uses τ.
2. **Line 108:** "M1 gives 0.60 mm RMSE and 0.81 mm mean error". The 0.81 is the maximum error (`me = d.max()`).
3. **Line 174:** "Every method runs in well under 4 s per scene." The paper's own cost table shows M6 at 5.01 s and M3 at L1 at 10.42 s.
4. **Line 79 and the Fig. 3 caption:** Task 1 is "every weldable seam". The batch scores only the primary seams, so other weldable seams count as false positives (64 seams in 29 of 60 butt scenes).
5. **Line 149:** M2's crop "carries more than any other in the ladder (0.58 → 0.11)". M7 drops 0.87 → 0.00 and M5 drops 0.64 → 0.00.
6. **Line 149:** for M3, "corners and butts… return nothing". Square butts score 0.27 and arc butts 0.49; only corner and grooved are 0.00.
7. **Line 206:** our extractor scores "below 0.05 precision on edge joints". That is an older full-geometry measurement; notebook 12 shows 0.199, and the extractor has no rows in the final batch.
8. **Line 134:** "both curved butt strata". There is only one, the arc butt.
9. **Line 194:** "on fillets 1.3 mm from the root against 2.0 mm". That holds for T joints only (4 scenes); corners give 1.00 mm nominal, 1.03 mm root and 0.96 mm gap-midline.
10. **Line 108:** M3 "median 0.51 mm RMSE on corner joints". That is the value from before the fidelity audit. After it, the reproduction test records 0.112 mm RMSE on one corner scene, and M3's benchmark corner F1 is 0.00.
11. **Not in the paper (MANUAL §8.3):** "~64 h on a 16-core laptop" was the first run, on 2026-09-05. The final run took about 10.5 h on the desktop.
12. **Not in the paper (MANUAL §9 and notebook 15 text):** written before the fidelity audit. For example, "plane intersection scores zero on every curved family" is wrong (PPF scores 0.27–0.37), and LOBB is not "the only method non-zero".

The review list also missed one mismatch in the paper. Line 172 says M7 "localises the named seam within 1.5 mm on every class", but Table II gives 1.55 mm for T.

**From the 2026-10-01 advisor meeting, not listed before** (review V4, the meeting table)
- [ ] Next-best view when two parts score close in PPF (the advisor: "a very interesting topic",
  "I am not telling you to do it"); the view planner of `refine_pose` could serve.
- [ ] A journal paper target with a date and a venue ("bring a journal paper to the goal by New
  Year", 2027-01-01).
- [ ] DECIDE with the advisor: one to three real tacks with a new welding machine, against the
  written no-welding scope (THESIS_PLAN #3).
- [ ] The perception timing table from `timings.csv` (SAM2, PPF per CAD, FoundationPose); the
  advisor asked how long one PPF comparison takes.

**More stale comments found by the verification** (no behaviour change): `tack_reach.py:398`
"1 mm of clearance ~9 deg" (it is 4.3° of the base joint, weight 2); `motion.py:281-284` "7 N alone
reaches abort_force_n" (the limit is 8 N); `weldgen/tacks.py:18` "the THINNER member" (it is the
thinnest workpiece of the scene); README `tack_marking_node` row (budget 2 s, bias at the approach
point, descent 20 mm/s: in use 3 s, the departure point, 50/20/2 mm/s); `multiview_refine_plan.md`
570-579 (4°, dry run true: in use 5°, false); `notes/admitans kontrol açıklama.md` (touch = force
along the pen, bias at the approach point, 4°, 1 s, the thinner of two parts, 3-5 mm: the code and
Ch. 3 are right).

**Thesis: answers only the author has (ASK)**
- [ ] the pen holder's printer, filament and infill; the pen (make, tip); is the clamp rigid?
- [ ] the parts' filament (PLA?); their measured dimensions (callipers); the real MDF thickness; which
  base plate each experiment used;
- [ ] the UR5e payload/CoG setting with the tool; the desktop's RAM (the CPUs, 2026-10-26: desktop AMD
  Ryzen 7 5700X, laptop AMD Ryzen 7 7840HS; in Ch. 5); the controller version;
- [ ] how the true weld root is measured for the mark error (instrument, resolution).

**Thesis: on the desktop (DESKTOP)**
- [ ] FoundationPose's hypothesis count: `estimater.py` `make_rotation_grid(min_n_views=40,
  inplane_step=60)` (the notes say 252 = 42 × 6; the paper uses 504);
- [ ] the Docker image's versions (CUDA, PyTorch, FoundationPose and SAM2 commits, OpenCV contrib), the
  Dockerfile and run scripts;
- [ ] WeldSet corpus sizes and yields per stratum, twin-gate statistics, the final batch numbers.

**Literature to fetch** (D_papers Part 4, "fetch first"): **all in `thesis/supply_papers/`** since
2026-10-26: the Gesture Recognizer model card, MediaPipe Hands (Zhang 2020), SAM (Kirillov 2023), Chen &
Medioni 1992, Low 2004 (TR04-004), Gelfand et al. 2003, Censi 2007, Tsai & Lenz 1989, Park & Martin 1994,
Keselman 2017, Intel's D400 tuning white paper (Grunnet-Jepsen et al., rev. 1.9), Kunz & Stilman 2012,
Geraerts & Overmars 2007, Raveh et al. 2011, MegaPose, CNOS, nvdiffrast, Hartley 2013, Hogan 1985 Parts
I-III, Tsai, Park & Cheng 1999, Kah et al. 2015 (the touch-sensing source), EN 1011-2:2001 and JASS 6
(the English version of the 2007 edition, printed 2012). (`MediaPipe.pdf` is the framework paper,
Lugaresi et al. 2019.) In `thesis.bib` so far, from the PDFs: `en1011_2`, `jass6`, and Kobe Steel's
tack-welding page (`kobelco_tack`, for the ~400 mm pitch). Still to do:
- [ ] write bib entries for the others as they are cited, every field from the PDF;
- [ ] the touch-sensing citation in Ch. 3 §3.1 (Kah et al. 2015; a vendor page for the search time);
- [ ] DECIDE: the tack rule against the standards (checked 2026-10-26, Ch. 4 §Tack Placement Rule).
  EN 1011-2 cl. 13: a tack of at least 50 mm, below 12 mm at least 4 x the THICKER part. JASS 6 (2007)
  4.13 d(4), Table 4.6: at least 30 mm (t <= 6) / 40 mm (t > 6) of the larger member, leg >= 4 mm, the
  intervals only "as required" (the ~400 mm pitch is Kobe Steel's). tackrule-0.1 takes 4t from the
  THINNEST workpiece: right on equal plates for EN 1011-2, short on a thin part against a thick one, and
  below JASS 6's 40 mm on 8 mm plates (32 mm); its 10t-33t spacing has no source. Keep it and state
  this (Ch. 4 does now), or a tackrule-0.2 (t of the thicker member; a 40 mm floor?) re-applied on the
  desktop with `scripts/apply_rule_blocks.py`; the cell follows the same rule.
Verify every bib field against the PDF.

## NEXT (2026-10-08): CAD parts for the strata MDF cannot make

The plate strata (T/line, corner, butt square, lap, edge) are MDF cuts. The curved strata
(T/circle, T/ellipse, T/saddle, T/rounded_rect, T/swept_path, butt arc), and butt grooved
(excluded for metal), are 3D printed. The list, sizes and print notes are in
`curved_parts_print_list.md`.

1. Prune the CAD library: near-duplicates and non-weld parts (the list names candidates).
2. Draw the parts (mm, watertight); export PLY (+ STL to print) from the same CAD.
3. Print, then measure the printed dimensions and record them.
4. Into the cell, per part:
   - the CAD into `models/` and the server's `CAD_DIR` (the same name on both);
   - the PPF library rebuilt;
   - a registry entry;
   - one bench cycle.
5. **Mode A for the curved strata** (`curved_seams_plan.md`): steps 1–3 done on
   2026-10-09.
   - All six printed parts are in the registry (verified to 0.06 mm).
   - `compute_seams` computes their seams with fit-up and per-point approach.
   - Tacks on curved seams are planned with a roll per tack. In front of the robot: C1,
     E2 and RR1 4/4; SP3 4/6 (concave lobes); S3 on R2 3/4 (far side).
   - Pipes and bands are boxed to within ~1 mm.
   - Step 4, first bench (perception only), 2026-10-09: PPF named every part (R2 by a
     thin 0.040 margin). Mode A did not run (an install-list bug, now fixed). Also
     fixed: re-registration switching to the plate, ICP refused on a pipe's arbitrary
     spin, silent near misses.
   - **Deploy the updated `scripts_in_foundationpose/fp_server.py` to the desktop**
     (`object_name` on re-registration).
   - 2026-10-14, C1 and E2 marked:
     - the far marks are 12–14 mm up the part's wall;
     - the contacts say the registered tube is 8–9 mm off sideways and the plate
       1–3 mm high (`scripts/contact_error.py`);
     - **next: step 5** (multi-view refinement for curved parts).
     - Also fixed: APS "Invalid start/goal" (margin), the Python fallbacks (E2 plan
       478 s → 18 s), no table in the collision model (the touched plane is now used),
       fixtures in `marking.json`, runs archived in `marks_history/`.
   - **Fill `marking.json` `fixtures`** (V-blocks, holders): 3–4 pen-tip points on each
     fixture's top, read off the pendant.
   - Transits round a pipe swung up to 0.9 m off (hitting things ~75 cm out). Fixed:
     - 100 mm departure points;
     - the tool's straight (or bowed) Cartesian line tack to tack;
     - the planned path driven instead of re-planned;
     - APS 3 s.
     - E2 tip paths are now 135–211 mm tack to tack, the same every run.
   - RR1 marked (2026-10-14): all within ~3 mm (two close but not touching the root,
     one 3 mm out on the plate, one 2 mm up the wall), clearly better than the round
     pipes' 8–14 mm.
   - **Multi-view (step 5) is needed for curved parts**: one view pins a round part's
     pose poorly.
   - SP3 marked (2026-10-14): reach 4/6 (the concave sides, as predicted); one no
     contact, three 9.5–12.7 mm up the band. Its contacts are 0–8 mm off: a rotated S,
     and the 20 mm stroke climbing the real wall. **Measure accuracy in
     `stroke_mode:=dot`.**
   - S3 on R2 marked (2026-10-14): 4/4, 1–7 mm and one 11 mm (lifted off). **Step 4
     done** (the bench table is in `curved_seams_plan.md`).
   - **Step 5 built (2026-10-14):** the refinement and the view planner use each part's
     true shape (`part_shapes.py`).
     - Synthetic: C1, E2, S3 on R2 and RR1 all come back to within 0.1 mm, where the old
       boxes refused E2 and S3 on R2.
     - C1 needed only `refine_pose`.
     - **Next: bench it**: `refine_pose` before `welding_points`, marks in
       `stroke_mode:=dot`, C1 and E2 first.
     - 2026-10-15 (SP3): first try found no seam because the plate CAD was replaced
       after the registry was built. Rebuilt; a stale entry is now refused loudly.
       `mv_max_correction_deg` raised to 5.
     - SP3 with `refine_pose` (2026-10-15): fit-up −0.9..10.4 → 0.0..0.3 mm. Marks: 2 on
       the root, one 4.4 mm (was 9.5–12.7 mm without multi-view); contacts 2.8–4.2 mm
       early along the pen (was 0–9.4 mm). The first tack hit a fixture: enter
       the fixtures in `marking.json`. The user is testing multi-view further before
       the other todos.
     - E2 (2026-10-15): `refine_pose` refused for overlap; the acceptance rules changed
       (the user's rule, "apply a correction within the limits"):
       - the overlap must not get worse than the saved assembly's;
       - a pipe's spin is not judged;
       - the bore is hollow.
       Replayed, it is accepted and lowers E2's seam 4.5–5.3 mm onto the table-flush plate,
       which the contacts support if the plate lies on the table. **Re-run E2 with
       `refine_pose`, then mark in `stroke_mode:=dot`.**
     - A cut pipe's spin is unobservable to single-view registration (E2 36° off,
       2026-10-15). `welding_points` now settles it on the cut (`settle_cut_spins`).
       E2 with `refine_pose` + the settled spin: marks 2–3.2 mm, 3–4 mm on the tilted
       side (single view: 3.7–6 mm; step 4: up to 14.4 mm). Maybe
       later: the same inside `refine_pose`.
     - The camera error the views estimate is consistent run to run: d ≈ (0–2, 3,
       −3.3..−4.4) mm (SP3, E2), ~5 mm. Applying it to the extrinsic file
       (`scripts/selfcal_extrinsic.py`; first mark or remove the bad 2026-10-06 15:36
       history entry) would take it out of every single-view registration too.
     - **After replacing any CAD in `models/`: `python3
       scripts/build_weldgen_registry.py --verify`** (and the desktop's PPF library).
   - `contact_error.py` reports bands per contact (no fit yet).

## Benchmarks to run (for the thesis)

- **APS vs RRT-Connect** (`aps_transit_plan.md` step 5): `scripts/benchmark_transits.py` on
  a real session, every transit of the plan + home.
  - Planners: RRT-Connect + shortcut + spline, against APS at 0.5 / 1 / 2 s with 2 / 4
    threads.
  - Per transit:
    - planning time;
    - weighted joint travel;
    - tool-tip path length;
    - how far the tip strays from the straight line;
    - the smallest clearance;
    - TOTG duration;
    - validity calls.
  - Output: a table + JSON, and an entry in `thesis_notes.md`.
- **FoundationPose vs ICP tracking** (`realtime_fp.md` step 5): `pose_jitter_probe.py` on
  `/perception/fp/pose` and `/perception/icp/refined_pose` (still part, slow push): noise,
  delay, drift.
- **PPF pose vs FoundationPose pose** on 3–5 scenes: accuracy and time (perception side,
  the 1 Oct meeting).
- **Single view vs multi-view, per stratum** (the curved bench): marks by hand in
  `stroke_mode:=dot`, plus the pen's contacts (`scripts/contact_error.py`, `marks_history/`)
  for each joint. 2026-10-15 so far: E2 3.7–6 → 2–3.2 mm, SP3 9.5–12.7 → 0–4.4 mm. Also the
  multi-view's own numbers: the correction, the camera error d, the view spread.
- **For the thesis, collect the comparisons the project already made** (the user,
  2026-10-15, "not now"):
  - FoundationPose vs ICP tracking;
  - APS vs RRT-Connect (time, path length);
  - single vs multi-view;
  - box vs true-shape neighbours (synthetic: E2 refused → 0.03 mm);
  - the C++ vs Python collision model (590×, E2's plan 478 → 18 s);
  - the Cartesian transit vs APS (tip path 0.14–0.21 vs 0.26–1.6 m).
  `thesis_notes.md` holds most of the numbers.

## LATER, but important: measure everything on this side of the pipeline

The FoundationPose dockers are measured separately (`realtime_fp.md`, the perception
notes). Here: every stage from the received pose to the pen mark, measured, not
estimated, so the thesis can report them. Per stage:

| stage | what to measure |
|---|---|
| bridge reply → detection | delay |
| tracker pose → `base_link` | TF lookup time; rate actually used |
| `save_object` | robust mean; save-time ICP time per cloud, fitness, rmse, correction |
| `refine_pose` | view planning time; motion time per view; capture time (16 frames); preprocessing; refinement rounds and iterations; d estimate; total |
| `welding_points` | seam + tack time |
| `tack_reachability` | time, IK calls, collision checks |
| `~/plan` | per transit: planner, time, cost, validity calls, path points; descent checks; TOTG time |
| execution | per transit duration, descent / contact time, the whole cycle |

- **Quantities:** time (wall and CPU), peak memory (RSS), rmse / fitness wherever ICP
  runs, and point counts.
- **Complexities:** how each stage scales with points, parts, views and transits, both
  measured and stated.
- **How:** one timing/metrics logger shared by the nodes, writing JSON per run, plus a
  script that tabulates runs.

## Multi-view refinement (`multiview_refine_plan.md`)

- **Anchor the camera offset to the pen-measured table** (the main accuracy lever left).
  - On the 2026-10-06 capture, the table per view against `table_plane.json`:

    | | views 0–3 | spread |
    |---|---|---|
    | raw | +2.5 / −1.6 / +2.6 / +5.3 mm | 6.9 mm |
    | with R_v·d taken out | −1.1 / −3.9 / −1.6 / −0.2 mm | 3.7 mm, mean −1.7 mm |

  - So the online correction is real; dropping its vertical part would make it worse.
    But it leaves the scene ~1.7 mm low.
  - Fix: add the table points (every view sees the table) as an observation, with the
    pen plane as the known geometry, in the joint estimate of d.
  - A looser prior does not help: 3 / 8 / 15 mm changed the result by < 0.5 mm
    (`mv_prior_sigma_mm/deg` are parameters now).
- **Self-calibration bench check:**
  1. 3 or more runs from **different** part arrangements;
  2. `selfcal_extrinsic.py --write`;
  3. promote;
  4. a run with d near 0;
  5. `touch_probe` and the marks.

  - Key the history by scene (assembly hash).
  - The 2026-10-06 15:36 entry in `notebooks/selfcal_history.json` came from
    interpenetrating saves, d = (−5.4, −2.3, −1.1): **remove or mark it.**
- **The base's slide in its own plane** varies 1–3 mm between runs while reported as
  measured (grazing, correlated edge points). A noise model that grows for steep points
  would make the σ honest.
- **Turns vs one combined solve:** keep 2 rounds; switch only if the rounds oscillate or
  depend on the order (watch `rounds_run`).
- **Overlap rule and fit-up gap for curved parts:** the distance to the registry's
  `tube` / `swept_slab` surfaces. Together with mode A for the curved strata.
- **A refusal at `save_object`** when `check_registration` fails.
- **FoundationPose per view** as a second measurement in the refinement (plan step 8).
- **Planner transits on APS** (`multiview.plan_views` still uses RRT-Connect).
- **To try:** viewing distance 0.32–0.35 m; a 30° elevation where reachable; tune
  `mv_max_relative_mm`, the 4° limit, `online_selfcal_min_mm`.

## Accuracy: small items

- **Fixture or clamp the parts.** Magnet-held parts can move ~1 mm between scan, marking
  and touches.
- **The ear's foot measured 0.3–2.9 mm above the base,** consistently, with an ISO level C
  warning. Check with a feeler gauge: real, or a camera effect near the contact?
- **Pen length:** the bare table reads +1–3 mm from the plane at some spots. Re-check the
  4-point TCP (it changes only `pen_tool.json` and the table plane).

## OPEN — motion (`pen_marking_plan.md`, `aps_transit_plan.md`)

- **Box–box clearance** (APS plan step 8). A tool box (the camera body) against a part box
  is only an intersection test (0 / ∞), in both the Python and the C++ models: no warning
  margin. On 2026-10-06 it refused a descent ("0.0 mm"), which the roll fallback now works
  around. Add an exact box–box distance (or FCL) to both, with the equivalence test kept
  green.
- **The 29 Sep tack-0 refusal** ("descent clearance 0.0 mm (overshoot)") is probably the same
  box–box case; check that it plans now with the roll fallback.
- **Re-test SP3** with the wrist_3 cable window and the overshoot cut at the table
  (2026-10-16). Offline the same scene now plans all four reachable tacks, with wrist_3
  within −174°..0 (it was −202° and −287°). Confirm that tacks 3 and 4 now touch the
  part, and that tack 2 marks. If a false contact comes back inside the window, log the
  force vector during a descent in the air (only |F| is recorded now).
- **Holding 1.5 N on metal:** UR's `force_mode_controller` (loaded, inactive), or a sprung
  holder. Strokes still stop with "pen lifted off" on some tacks.
- **Marking overshoot:** `overshoot_m` 5–6 mm until the camera offset is anchored.
- Stroke `seam` mode: first full-seam run on the bench.
- Collision model: the tilted table plane and `fixtures` are in (2026-10-14); enter the
  bench's V-blocks and holders in `marking.json` `fixtures`.
- Twin: an adapter from the trajectory action to the Isaac joint-command topic.

## OPEN — perception (`seam_two_modes_plan.md`, `realtime_fp.md`)

- ~~**Mode A covers only the 5 plate strata.**~~ Done: curved seams from the registered
  poses, steps 1–5 of `curved_seams_plan.md` (2026-10-09 .. 10-15).
- **FoundationPose tracking, small items:**
  - ~~does RViz load our PLY meshes for `/perception/fp/marker`?~~ Yes (the user,
    2026-10-16);
  - `use_roi` (off): does the crop raise the rate?
  - symmetric parts (tubes) need `SYMMETRY_INFO` on the server, or the pose may spin about
    the axis.
- **Mode B** (no CAD): PPF no-match, SAM2 per-part masks, region growing + lit-quadric.
  **Probably dropped** (the user, 2026-10-15: "too much hassle and not much improvement
  for a robotics-oriented thesis"; not yet decided).
- **Mode A+:** per-part sensor points kept at save, labelled by CAD face, lit-quadric
  refinement, fit-up diagnostic.
- Quality field and DP tack selection (thesis stages 1–3).
- **Tack length:** 4t (32 mm on 8 mm plate). Shorter tacks for the cell, or a `tackrule-0.2`
  for both projects?
- **The professor's "walking points" seam method** (1 Oct meeting): two points walk toward
  each other over their own surfaces; where they stop lies near the seam; many pairs fit
  the seam. Prototype it outside the pipeline, step by step and visualised; investigate
  why the edges attract (a proof).
- **Laser pointer** next to the pen, to show a tack before touching it (the 1 Oct
  meeting).

## OPEN — tack ordering by a rough heat simulation (asked 2026-10-16)

**Plan (2026-10-26): `notes/tack_ordering_plan.md`.** Gap-seeded farthest-first sequencing, with the
thermal kernel as its tie-break and as an analysis layer (a regime map), not as the optimiser. The
notes below are the first idea; the plan corrects two of its premises: the heat between tacks along
a seam is negligible at this scale, while across a web it is not; and Lowth et al. 2015 make the
measured gap pick the first tack.

**2026-10-27: steps 1–4 done.**
- [x] The literature is read in its PDFs: Gonzalez, Carslaw & Jaeger, Wärmefjord, both Jonsson
  papers (the Welding Journal one is October 1985, 296-s–301-s), Abid & Siddique, Hatala.
- [x] Where the gap is: `fitup_along_mm`, `gap_profile`, `gap_at`.
- [x] `tack_order.py` and its tests.
- [x] The node's `tack_order` parameter (default `seam`), and per-step times in
  tack_marks.json.
- [ ] Run on the bench: O1 against O3 (and O2), 3 runs each, then the measured step times
  into the heat model (plan steps 5–7).
  - 2026-11-03: SP3 (the T), C1 and E2, 1 run of each order (2 of O3 on E2), every
    reachable mark placed after the arm-model fix (results in plan step 7). To do: ≥ 3 runs
    of each order (E2 needs them most: APS varies the transits), and check C1's 8–9 mm gaps
    (its parts registered upside down).
  - [x] Every order's record is scored on the same sites (r_k, hold step, predicted rise,
    transit), not only `sequenced` (2026-11-03).

- **What.** Choose the order of the tacks by simulating, roughly, the heat each tack puts
  into the parts. That replaces the fixed rule of the weld generator's `tackrule-0.1`
  (D38): both ends of a seam first, then bisection, same-class seams interleaved
  round-robin "so heat alternates". `compute_tacks` writes that as each tack's `order`;
  the marking node visits the tacks seam by seam in `tack_no` order (`marking.visit_order`),
  not in `order` (corrected 2026-10-20).
- **Why.** A tack laid next to one that is still hot adds heat where it already is. The
  region grows and shrinks unevenly, and the gap opens or the part pulls out of line. The
  rule's heuristics spread the heat for straight seams on plates. A simulation does it
  for any assembly (pipes, saddles, several seams close together) and gives a number to
  compare orders by.
- **Rough model, to start.**
  - Each tack = a heat source of energy Q (∝ tack length × heat input per mm; nominal
    values, since the cell's pen puts in none) at its `point_mm`.
  - Temperature anywhere = the sum over the tacks laid so far of an analytic cooling
    kernel. For a thin plate: 2-D diffusion
    T(r, t) = Q / (4π k d t) · exp(−r² / 4αt), times a loss term for cooling to air.
    r is the distance over the part, not through the air. Along the seam, and the 3-D
    distance between seams, will do at first.
  - The clock: each tack's weld time, plus the transit between tacks (the marking plan
    already times them).
- **Choosing the order.**
  - Greedy first: next = the tack whose spot is coolest when the torch would get there.
  - Then a cost to compare with: the highest temperature at a tack when it is laid; a
    heat imbalance about the part (a distortion proxy); and travel time.
  - Then search (beam search) if greedy is clearly beaten.
  - Option to keep the rule's must-have: both ends of a seam before its middle, to fix
    the gap.
- **Output.** An `order_heat` beside `order`, and a switch for which one the marking node
  follows.
- **Compare** with `tackrule-0.1` on the bench assemblies (plate T, E2, S3/R2, RR1),
  using the cost above.
- **Check the kernel** once against a small transient FE run on one plate (e.g.
  scikit-fem), so "rough" has a stated error.
- **If it is adopted, it may become `tackrule-0.2` for both projects** (see Tack length
  under perception). The dataset's `order` must stay reproducible.
- **Thesis:** a weld-sequence section (heat-aware ordering vs the rule).

## OPEN — human–robot interaction

- **Finger-pointing camera aim, before the first capture** (asked 2026-10-14; BUILT
  2026-10-15, works on the robot; measurements pending).
  - **Built:** `admittance_control/camera_aim.py` (the control law, 14 tests including a
    closed loop on the UR kinematics), `scripts/camera_aim_node.py`, and `/gesture/aim` in
    the gesture node. It was tested against a fake controller manager and arm: 240 px
    (21°) → 10 px in ~3.5 s, centre drift ≤ 4 mm, the joints handed back 0.6 s after the
    hand drops, and Ctrl-C mid-turn stops it. README §E has the details.
  - **On the bench:**
    1. ~~dry run, then live~~: works on the robot (2026-10-15). Everyday start, both nodes
       in one terminal: `ros2 launch admittance_control gestures.launch.py`
       (`aim_dry_run:=true` to only log, `aim:=false` for gestures without the aim);
    2. measure time-to-aim, overshoot and the hand-lost stop (thesis);
    3. check the image's stamp and `/joint_states` share a clock. If they don't, the node
       says so once ("latency not compensated") and still works, with a little
       overshoot.
  - **To fix: the wrist buzzes when the error is small** (seen on the robot 2026-10-15,
    diagnosed 2026-10-16).
    Large turns are smooth; near the centre the wrist makes a buzzing sound.
    - **Diagnosed 2026-10-16** from a bag (`ros2_ws/rosbag2_2026_10_16-13_49_03`: 45 s,
      32 s of aiming; `/joint_states` 500 Hz with effort, the commands at 50 Hz):
      - **It is the 50 Hz staircase.** The wrist joint velocities peak at 49–51 Hz (30–50×
        the noise floor), and the efforts (motor current) at 50 and 100 Hz. ~8 ms after
        every command step the effort spikes (−0.4 against a ±0.05 background) and the
        velocity overshoots its new value by ~25 %: one kick every 20 ms.
      - **Loudness follows the size of the jump between commands, not the speed.** The
        correlation of the 100 Hz effort with the command step is 0.84, with the
        commanded speed 0.13. During aiming it is 11× the idle level (trajectory
        controller). Cruising at the 15°/s cap is quiet: small steps. Starts, stops and
        reversals are loud: acceleration × 20 ms = big steps.
      - **Why near the centre.** That is where it starts and stops. With the 1280-px
        image the 5 % deadband is 64 px ≈ 4°, and engaging jumps the target from 0 to
        ~8°/s (2.5 /s × 0.8 × 4°). Hand tremor at the edge restarts it, and each restart
        is a full-acceleration burst.
      - **Ruled out:** the I/D question (this is not the loop oscillating); tiny
        commands (the hold-still windows, |cmd| < 0.002 rad/s, are as quiet as idle).
    - **Fixes, in order:**
      1. ~~**Smooth the stream to 500 Hz.**~~ Steps:
         - 2026-10-16: `rate_hz` 50 → 125 (2.5× smaller steps), "definitely improved" by
           ear.
         - Then BUILT: the C++ `aim_rate_relay`. It takes the aim node's 125 Hz rates on
           `/camera_aim/joint_rates`, ramps linearly between them over the measured input
           period (8 ms of delay) and streams to `forward_velocity_controller` at 500 Hz.
           Against the fake cell: 500 Hz (median 1.99 ms), the largest step between
           commands 0.0017 rad/s (the 50 Hz bag: p95 0.009). A `kill -9` of the aim node
           mid-turn: the relay ramps the arm to zero within ~0.1 s (it used to keep the
           last rate). `gestures.launch.py` starts it; the aim node refuses to start
           without it.
         - **CONFIRMED on the robot** (bag `rosbag2_2026_10_16-14_09_33`, compared with
           `scripts/aim_bag_report.py`):
           - commands 50 → 500 Hz;
           - the median jump between commands 0.00104 → 0.00018 rad/s, and the p95
             0.0089 → 0.0009;
           - the buzz index 3.4 → 1.7× idle;
           - the 50.8 Hz line (9× its neighbours) gone, with no new line.

           The 1.7× left is broadband: the motion itself.
      2. **Soften the engagement** (still open; may matter less now). Start the target from zero at the deadband edge and
         let it grow, instead of jumping to ~8°/s. Add a minimum stop time (~0.5 s) so
         tremor cannot restart it at once. Maybe a smaller deadband in degrees for the
         1280-px image.
      3. Alternatives to (1) if the relay disappoints: short spline segments streamed
         to `scaled_joint_trajectory_controller` (interpolated at 500 Hz, no controller
         switching), or MoveIt Servo.
  - **What.** When the gesture node starts, with the robot at home, `Pointing_Up` is a
    live AIM mode: the robot turns the wrist camera to follow the fingertip. The
    operator points the camera at a part in real time. The first `ILoveYou` (capture)
    freezes the frame and hands over to what exists: the FoundationPose bridge, and the
    dwell cursor on the frozen frame.
    - Once a frame is frozen, `Pointing_Up` means the cursor again, so no new gesture is
      needed: the mode follows whether a frame is frozen.
  - **Motion: orientation only.** The camera turns about its own optical centre and its
    position is held.
    - Aiming the optical axis takes 2 rotations (pan, tilt). The third, roll about the
      optical axis, is the over-actuated one: hold it at the home value, so the image
      stays upright.
  - **Control: image-based visual servoing, a filtered P loop, not a full PID.**
    - Error = the index fingertip's pixel (MediaPipe landmark) minus the image centre.
      That error gives an angular velocity about the camera's x and y axes.
    - A gain, a deadband (~5 % of the image, so it stops when roughly centred), a speed
      cap (~15°/s), and acceleration/jerk limits.
    - No integral term: the camera-to-command latency (~70–100 ms) makes it wind up and
      overshoot. No derivative: the landmark is noisy.
    - Smooth the landmark itself: a One-Euro filter at the 30 Hz frame rate (low lag
      when it moves, steady when it is still).
  - **Execution: a streaming interface, not the trajectory action.** Chosen: the velocity
    controller with our own Jacobian. It needs no MoveIt Servo config, and our collision
    model and branch lock run on every cycle anyway. The options were:
    - MoveIt Servo (twist in, joint commands out, with its own singularity and collision
      slowdown and Ruckig/Butterworth smoothing) on the UR driver's
      `forward_position_controller`; or
    - the driver's `forward_velocity_controller` with our own Jacobian solve (6×6, the
      calibrated kinematics).
    - Switch controllers on entering and leaving AIM. `scaled_joint_trajectory_controller`
      must be active again before `refine_pose` and marking.
  - **Safety.**
    - Deadman: no fingertip for 0.3 s → decelerate to a stop. Any other gesture stops it
      too.
    - Excursion limits from home, e.g. ±35° pan and ±25° tilt.
    - Every commanded pose checked with the C++ collision model (µs) and the branch lock.
    - The pendant's speed slider still scales everything.
  - **After it.**
    - The capture happens from the aimed pose: `T_base_cam` comes from TF at the image
      stamp, as now.
    - Decide whether `refine_pose` and marking start from there or from `home_q`. Both
      already plan from the current joints.
  - **Later, option B:** aim where the finger POINTS (a 3D ray from the hand landmarks,
    with depth, onto the table), not where the fingertip is.
  - **Thesis:** a short HRI section. Measure time-to-aim, overshoot, and the hand-lost
    stops.

## OPEN — accuracy chain (`accuracy_chain_log.md`, 2026-11-26)

- [x] Camera check on a measured engraved board; hand-eye redone in the left infrared image
  and installed (`notebooks/T_tcp_to_cam.json`).
- [x] **Pen tip from the controller** (2026-11-26, `active_tcp.py`): the marking node reads the
  robot's active TCP from the UR driver at every `~/plan`, uses it, stores it in
  `notebooks/active_tcp.json`; a session without the robot (simulation) uses the stored one.
  A reach report solved with another tip is refused.
  - [x] Seen on the real driver 2026-11-27: (0.71, −0.41, 185.89) mm, frame `base`. A report
    from before 2026-11-26 (no tip named) is now checked against the typed tip and refused.
  - [ ] The torch will need more than a tip: its own envelope in the tool model, and a TCP
    with a rotation, which the pen model ignores (the node warns above 0.5°).
- [x] **Depth against a touched distance** (2026-11-30, `helper/calibration/tare_touch.py`): at
  0.500 m the camera reads −0.48 mm (−0.10 %), the same as against the board. No Tare.
  - [x] The same at 0.30 / 0.40 / 0.60 m: −1.57 / −1.09 / −1.71 mm. Not growing with
    distance: an offset of about 1.2 mm on the robot's side, not depth. No Tare.
  - [ ] The 1.2 mm along the view: pen length (0.65 mm short on 2026-11-27) and hand-eye.
    After the next TCP check, repeat `tare_touch.py` with `--tip-short-mm` and see what is
    left for the hand-eye.
- [x] **Table touch-off after the 2026-11-30 failure**: node changed, ran with motion at 16:54:
  contacts seen at 1.51–1.72 N, plane fit 0.17 mm. New pen TCP (0.44, 1.03, 183.93) mm stored.
  - [x] TCP check of the new pen (three runs): sideways (+0.74, −1.36) mm off, the along-pen number is
    the tip's flat end (about 1.6 mm across).
  - [x] Corrected TCP typed into the pendant (1.18, −0.33, 183.93); check at 17:30: sideways 0.31 mm.
  - [x] `~/plan` of the marking node to store it (`active_tcp.json` still holds (0.44, 1.03, 183.93)),
    then `tack_reachability.py`. **Done 2026-12-03**: `active_tcp.json` holds the present pen
    (1.29, −0.03, 182.39) mm, read 12:43; the reach reports of the three view-study runs name it.
  - [x] The pen's LENGTH, independent of the camera (suggested 2026-11-30, in this order).
    **Done 2026-12-03, by hand (the user)**: about 183 mm ± 0.5, against 182.39 in use. Coarser than
    method 1 below; the length stays the pendant's, and the error across the seam no longer needs it
    (opposite pairs). Methods 1 and 2 were not used:
    1. calipers or a height gauge from the table to the robot's flange face, pen straight down:
       `helper/calibration/tare_touch.py` (no `--go`) prints what it should read; a smaller reading by x
       means the pen is x shorter than its TCP. About 0.2-0.3 mm with care, five minutes, no motion.
    2. only if 1 shows more than about 0.3 mm or more is needed: a block of measured width on the
       table, its two opposite sides touched with the pen tilted toward each, at two tilts (the second
       tilt separates the tip's flat end from the length). About 0.1 mm; needs a small routine.
    Daily slip check: the pen's protrusion from the holder's nose with calipers, written down.
  - [-] NOT PURSUED (the user's decision, 2026-11-30: iterating the table TCP check reached 0.07 mm
    sideways without it; it would add the pen's length and a fixed reference).
    Reference cube (50 x 50 x 50 mm): mount it 45–50 cm from the
    robot's base axis, a corner pointing at the robot, rigid against the robot's base; measure it
    across both pairs of sides and its height with calipers. Then build the mode: top at 4 rolls,
    top tilted 30° toward 4 directions, 4 sides twice at 45° (16 touches) -> TCP (sideways and
    length) and the cube's position together (`accuracy_chain_log.md`, calculation of 2026-11-30).
    Needs the cube's measured size and roughly where it stands. Fresh pen tip first.
  - [ ] A fresh pen tip before the measured bench runs (same sequence: four-point, check, correct).
  - [ ] Look at the camera and its plug: they touched the table at 45° several times. If the
    mount moved, the hand-eye moved: one `refine_pose` on a known placement shows it (d changes).
  - [x] `tack_reachability.py` again (the report is still for the old tip), then `~/plan`.
    **Done 2026-12-03**: every `run_view_study.sh` run makes both with the tip read that day.
  - [ ] The table reads 1.25 mm higher than on 2026-11-27 with both of today's pens: pen in
    its holder or table height? Mark the pen's seat (a line across pen and holder) so a slip
    can be seen, and touch the table at the start of every bench day.
- [ ] **View study** (2026-11-27, `scripts/multiview_view_study.py`): planned against random
  view directions, and the number of views, on the printed grey parts first. Per assembly:
  TCP check and table touch of the day; `refine_pose` with `mv_n_views:=8
  mv_n_random_views:=8`; two marking runs in `stroke_mode:=dot`; the script on that capture.
  - [ ] **Bench day 2026-12-01, in this order** (the user's decisions of 2026-11-30: the pen's
    length is the pendant's; no reference cube; the TCP by iterating the table check):
    1. Start of day: restart every node (all were rebuilt on 2026-11-30). The pen's protrusion
       from the holder's nose with calipers, written down. Look at the camera and its plug.
    2. `table_touchoff.py` plane run, then `mode:=tcp_check` until sideways is under 0.1 mm,
       then `/tack_marking/plan` once to store the TCP. Both must print "read from the robot
       over RTDE"; contacts must be seen at 1.5–2 N.
    3. FIRST marking move of the day with a hand at the stop: `motion.py` and the marking node
       were changed on 2026-11-30 and have not moved the arm since. One tack on a spare part or
       the bare table first. The node must say "joints and force are read from the robot over
       RTDE"; a contact marked "SEEN LATE" is not a truth point and means stop and look.
    4. Per assembly: register, save; `ros2 param set /icp_pose_refiner mv_n_views 8`,
       `mv_n_random_views 8`; `refine_pose`; `tack_reachability.py`; `/tack_marking/plan`;
       marking in `stroke_mode:=dot`; `hand_sheet.py make`, measure, `report`;
       `multiview_view_study.py <capture> --marks <record>`. Set the two parameters back (4, 0).
    5. Do not touch or bump the parts between `refine_pose`, the marking and the ruler.
  - [-] DROPPED (the user's decision, 2026-12-03: the opposite pairs give the error across the seam
    without a ruler; `hand_measurement_guide.md` stays as an option).
    After each marking run: `hand_sheet.py make`, ruler and angle gauge at every dot
    (`notes/hand_measurement_guide.md`), `hand_sheet.py report`. The contact alone misses a
    part that stands farther away than registered, and every lean. Ask for two tacks on one
    straight wall where the seam allows it (the turn about the vertical).
  - [ ] **The study itself, per configuration** (2026-12-02): parts registered and saved, then
    `bash scripts/run_view_study.sh <name>` (8 planned + 8 random views in ONE capture, seams, reach,
    dots, hand sheet, the study, everything into `experiments/<time>_<name>/`). After the ruler:
    `bash scripts/run_view_study.sh --study-only <folder>`. Order: SP3 on the base, S3 on R2, then the
    others; two or three placements each. The planned-against-random comparison is in the same output.
    First numbers (4 views, 4 contacts): 1.62 mm one view, 0.31 mm four views, 1.98 mm with the
    self-correction off.
    First full run (13 views, `experiments/20261202-141642_sp3_on_base`): elbow at 3 planned views
    (0.33 mm), planned 0.33 against random 0.68 mm at 3 views, the seam settles from 6 views.
    Report: `notebooks/view_study_report.ipynb` (set EXPERIMENT, run all).
  - [ ] 2026-12-03: which views. Every 3-view combination of the 13-view capture: median 0.64 mm, 0.05 to
    2.54; far apart 0.68 against close together 0.80 mm (weak); the planner's first three 0.33 mm. Next
    capture with the third set as well: `run_view_study.sh <name>` (the offset set is on by default since 2026-12-03; restart the perception
    launch first: the ICP node needs `mv_n_offset_views`), ALL tacks as dots, the hand sheet filled.
    Then `multiview_view_study.py ... --which-only --which-k 1 2 3 4 5 6` for the curve over all combinations.
  - [x] 2026-12-03: the pen truth (`accuracy_chain_log.md`). Pen length measured by hand: about 183 mm ± 0.5
    (TCP in use 182.39). The hand sheet is dropped (user): the error across the seam is read from touches
    on OPPOSITE sides of a part, where the pen length drops out (`opposite pairs` in the study, Table 4b
    and figure f2b in the notebook). First result, base + SP3: one view 5.4 mm, 2-4 planned views 0.5, 9+ 0.2
    (pair search corrected the same day: the joint's faces at the tack, not the surface at the contact).
  - [ ] Touch the table plane again with the present pen (today's vertical touches read 1.1 mm above the
    plane of 2026-11-30).
  - [ ] 2026-12-06, depth against the camera's own infrared image (board views, no robot): the cloud sits
    1.7 mm image-down of where the corners put the board, the same y the multi-view finds; nothing along the
    view. At the bench: (a) a hand-eye capture WITH depth at 0.40 m, tilted both ways about both image axes
    (`depth_shift_check.py` reads it; the solve with a depth residual is not written yet); (b) the direct
    check of the 2.4 image rows on a plate's two horizontal edges, infrared against depth; (c) where the
    2.6 mm along the view comes from (robot side or the steel surfaces) is open.
  - [x] 2026-12-06, is the camera still during a view's 16 frames (Done 2026-12-07: read on the RR1 and C1
    captures, 41 views: first frame 0.65 / 0.76 mm against the median, last quarter 0.55 to 0.60, none stands
    out; `mv_settle_s` stays 0.5. accuracy_chain_log 2026-12-07): `colcon build`, run any refine_pose, read
    `frame_dev_mm` in `capture.json` (first frames against the rest). Only if they stand out: `mv_settle_s:=1.0`,
    and take the camera pose at the middle frame instead of the first.
  - [ ] 2026-12-14, Phase 9 capture (user, at the bench): restart the launch (new node options), then
    `bash scripts/run_phase9_capture.sh`. First run: look at one folder's masks over its colour images and at
    what `welding_points` gives for two scanned parts (it has no registry entry for them).
  - [x] 2026-12-14, per-run camera offset on single small parts: it moves 2 mm between repeated captures of
    S42 on B2 (thesis_notes 2026-12-14). (Done the same day, the user's decision: `mv_online_selfcal` is false by
    default - the offset is estimated and recorded, not taken out; the extrinsic is trusted as it is.)
  - [ ] 2026-12-14, S42 on B2: the views still ask for 2.5 to 4 mm along the view on this pipe (0.6 mm on the
    parts of 12-10). Not the camera's pose, by the 12-10 runs. Depth on a small shiny round pipe? Check on S60 and
    E60 standing the same way, and with the pipe dulled (tape or spray) once.
  - [ ] 2026-12-14, the poses of the Phase 9 captures made before the scanned parts are real shapes are
    PROVISIONAL (pipe height off by up to 6 mm between repeats): refine them again offline afterwards.
  - [x] 2026-12-16, step 1 of the mesh route: a part without a registry entry is judged by its own mesh
    (`part_shapes.MeshShape`), and a held part is solid downwards. (Done: thesis_notes 2026-12-16; the four S42
    captures replay with the pipe 0.3 to 1.8 mm into the base instead of up to 10 mm.)
  - [x] 2026-12-16, step 2 and 3: seams from the placed meshes (`mesh_seams.py`), in the existing seam format,
    wired into `~/welding_points` for parts without a registry entry, with the tacks. (Done: thesis_notes
    2026-12-16, second entry. Five 3D-print experiments: same seams and verdicts as the closed form, median
    0.03 mm or less, 95 % 0.13 mm or less, worst 0.34 mm. S42 on B2, four captures: one weldable closed seam
    each. The node and the recorder were run on a scratch folder.)
  - [x] 2026-12-16, the twin check: S42 was SAVED end for end in two of four captures and the fit could not
    tell; `refine_pose` now turns such a pose before refining (`mv_twin_check`). (Done: same entry.)
  - [x] 2026-12-16, on the bench after a restart AND a rebuild (`mesh_seams.py` is a new module in the install
    list): capture T_circle__S42__rest again. (Done 15:26: pipe ACCEPTED, not turned, `mesh seams: 1 weldable
    seam(s)`, 6 tacks, twin 0.16 mm median from the scan's seam; thesis_notes 2026-12-16, first bench record.)
  - [x] 2026-12-16 (the user): no gap is set by hand in the real set. The configuration list is 45 long now (22
    profile, 23 plate; was 75): shim and set-gap variants removed, every configuration is "touching as placed".
    The fit-up of the real set is what the cell measures per seam. Consequence to state in the paper: the real
    set does not sample the root gap on purpose, the synthetic tiers do (0 to 2 mm, and 3 mm over range).
  - [x] 2026-12-17, the arm refused every move after the robot was restarted: the nodes' own connection to the
    robot (RTDE) was dead and kept returning old values, so the move guard cancelled each goal as "force reading
    too old". The executor now renews a dead connection by itself (`motion.py`); until the nodes are restarted
    once, restart them. (thesis_notes 2026-12-17.) Two older tests of `test_motion.py` fail now and then on the
    loaded bench PC, with the committed code too (they count a cancel before it has arrived): make them wait.
  - [x] 2026-12-17, pipes standing on their CUT end (saddles, tilted mitres) were wrong in all six records: the
    spin was 6 to 51 deg off, S42 and S60 sat 3 to 5 mm inside R101, and the seam extractor lost acute sides
    and complete loops. Fixed: `settle_cut`, the base a member stands on judged filled, `mesh_seams` reworked.
    (thesis_notes 2026-12-17, "Pipes standing on their cut end".)
  - [x] 2026-12-17, the ten folders recorded before the fix were made again from their captures
    (`scripts/phase9_rebuild.py --all`, 16:18-16:22): every one has one closed outside seam and one closed bore
    seam, 0.06 to 0.21 mm from its twin's. Tacks: S42/S60/S76 saddles 4/4/4, tilted E60/E76 8/10, E101 tilted 0
    (not weldable by the torch rule, as its twin); the four on their square end unchanged.
  - [ ] 2026-12-17, ON THE BENCH: restart the perception launch before the next capture (the node has the
    settle; `mv_settle_cut` true), or the next records are made with the old code (rebuild them afterwards).
  - [ ] 2026-12-17, E60 tilted 30 deg sits exactly on the torch rule's limit (a 60 deg acute side, a 30 deg cone):
    the scan says weldable, the twin blocked. Decide whether the mesh verdict should match the closed form at
    the boundary (e.g. the same ray start), or report boundary cases as such.
  - [ ] 2026-12-17, the twin check turned E60 45 deg on weak evidence (its cut is hidden): for a part standing on
    its cut end the spin is now the settle's, but the twin check still runs first. Consider skipping its spin
    turns for such parts.
  - [ ] **2026-12-17, the HELD base's pose is the weakest link of the recorded labels.** It is the one-view pose,
    and the seam lies on its top face. Against the depth of all ten views, the base's measured surface is
    1.2 to 1.9 mm BELOW the model in S42, E60, E76 and T_ellipse E60, and 3.6 mm ABOVE it in E101, whose base
    is also 1.6 deg off the table's normal (E76: 0.8 deg; the others 0.1 deg). Per-object numbers, which the
    recorder's single QA figure hid: `scratchpad/per_object_qa.py` of 2026-12-17.
    - Proposed: a held part keeps its position in its own plane and its turn about its normal, but takes its
      HEIGHT AND TILT from a plane fitted to its measured points (inside its outline, away from the other part).
      Three well-measured numbers; the free fit that went through the table (12-14) had six.
    - Then record the folders again offline from their captures (no new capture is needed).
    - The recorder's QA should report depth against the models per part, not one number for both.
    - In the E76 and E101 captures the base's model is 41 to 53 mm above the table plane (raised on something?):
      confirm with the user; the "solid downwards" rule does not mind.
  - [ ] 2026-12-17, mesh seams: the polyline of a seam on a scan carries about 0.1 mm of point-to-point jitter,
    which makes `length_mm` too long (E101 on B2: 326.9 mm for a circle of 320.7; the twin's seam is 320.9 and
    lies within 0.4 mm of it). Position is right, length is 1.9 % long. Smooth the resampled curve along its
    length, or take the length from a smoothed copy. (It did not change the tack count here: 14 either way.)
  - [ ] 2026-12-17 (the user asked): tack counts on the 0.8 mm base are high because the rule spaces tacks by the
    thinnest part (33 t = 26.4 mm): 6, 8, 10, 14 tacks for S42, E60, E76, E101. The generator itself never draws
    a base under 4 mm (t >= 3 there: 4 tacks on each of these). Counts drop with the 4 mm base (t = the pipe's
    2 mm wall: 4, 4, 4, 6). The real pipe wall is still to measure: 2.0 mm is the scanning software's number.
  - [ ] 2026-12-16, same capture: the views again ask for a camera offset of 4.5 mm along the view (not taken out,
    by decision), and the measured depth is 2 to 3.3 mm behind the models in the five views that see the pipe
    from one side (0.3 to 1.3 mm in the others). Is it the shiny pipe? One capture with the pipe dulled
    (masking tape or spray) answers it; S60 standing the same way is the second check.
  - [x] 2026-12-16, step 4, first part: the generator's primitives FITTED to the scans, for the twins and the
    range flags (`scan_primitives.py`, `scripts/fit_scan_primitives.py` -> `models/phase9_primitives.json`; NOT
    the cell's registry). Done for the 7 pipes and the 3 arc bands (scan to primitive 0.05-0.14 mm median,
    0.27-0.44 mm at 95 %); the recorder writes the primitive, `extension_flags` and the `twin` seams.
    (thesis_notes 2026-12-16, third entry. The twin found and fixed two faults in the mesh seams.)
  - [ ] 2026-12-16, step 4, the rest: the five box profiles (RF50, RF60, RF60T, RM50, RR80). Their cross-section
    can be fitted for the flags now; a twin needs the generator's band with cut ends (PARAMETERS.md section 7,
    the user's decision). The sheet parts wait for the 4 mm sheet's models.
  - [ ] 2026-12-16, the end a pipe stood on in the scanner is the scan's cut, an exact plane (six of seven
    pipes): length, squareness and the fit-up at that end are not the part's. Measure each pipe's length with
    calipers once and compare with the fitted length (S42 110.4, S60 109.5, S76 118.3, E60 156.3, E76 116.0,
    E101 111.3, R101 250.0 mm).
  - [ ] 2026-12-16, the configuration list's notes are the PLANNED values: E101's mitre measures 36.0 deg (inside
    10-40, not the "45 = extension" of the plan), S76 on the run pipe is outside (38.1 > 0.7 x 51.0). The
    recorder's `extension_flags` are the measured ones; bring the list's notes in line.
  - [ ] 2026-12-16, a full tier-1 `scene.json` for a real configuration (the plan's `label_real_scan.py`): the
    ingredients are there (primitives, poses, the twin's closed-form seams, the camera poses); the scene writer
    on the generator's side is not.
  - [x] 2026-12-16, seams for plate joints (butt, edge, lap, corner): done 2026-12-29 from the exact shapes, see
    "Seams between plates" below.
  - [ ] 2026-12-16, the twin check's threshold (0.7) comes from one pipe in four captures (saved right: 5.7 and
    6.2; saved upside down: 0.54 and 0.51). Watch the `TURNED:` lines and `twin_scores` on S60, E60, RF60 and
    the mitred profiles. The turn is found in 15 deg steps about the axis; the rest counts against the 10 deg
    limit (6.5 deg at most so far) - a finer last step would remove that.
  - [ ] 2026-12-16, step 4: the folders recorded before today hold seams from no method and, for S42, a pose
    that may be upside down. Capture them again, or replay and record offline (done once, in a scratch folder,
    for the 16:54 capture).
  - [ ] 2026-12-16, after step 1: the pipe still sinks 0.3 to 1.8 mm into a held base (the overlap rule's
    tolerance). The recorded folder T_circle__S42__rest holds the OLD pose: refine it again offline.
  - [ ] 2026-12-16, the scans' wall thickness and inner surfaces come from the scanning software (0.8 mm sheets,
    2.0 mm pipe wall as typed in): say so wherever a gauge or an inner seam is reported. Measure one pipe's
    wall and one sheet with calipers.
  - [ ] 2026-12-14, Phase 9 labels: fit the generator's primitives to the scanned parts (the registry builder
    refuses 23 of 25 at its 0.05 mm tolerance; the scans are about 1 mm off an ideal tube), then relabel the
    recorded folders from them (`label_real_scan.py` of the plan). The two box-profile families are missing.
  - [ ] 2026-12-10, the scanned profile parts (`*_fixed.ply`) have no entry in the part registry and their model
    frames are not the parts' axes (RF60: box 119 x 119 x 134 mm, 380 mm from the origin). The planner is fixed
    for that; still to check: the crop box, the seam finder and the symmetry handling on these parts. One part
    per run for the professor's set (`reset_environment` between parts).
  - [ ] 2026-12-07, CHECK RUN after the offset went into the extrinsic (first reading 2026-12-10: d = 0.6 mm,
    accuracy_chain_log; the pen part is still open) (user, at the bench): restart the
    whole launch (the camera TF is read at start; until then refine_pose refuses, the file and the TF differ
    by 3 mm), register a known pair (SP3 or E2 on the base), `refine_pose`, mark the four tacks. Expected: the
    log's d under about 1 mm (from 5 views it is noisy), opposite pairs as before (0.2 to 0.6 mm). Then
    `selfcal_extrinsic.py` again after a few runs: it should stay near 0.
  - [x] 2026-12-07, the view study is complete (five configurations); the user decided the same day (Done:
    offset (0.28, 1.46, -2.66) mm in the extrinsic from the 9 runs of 13 to 22 views, the file before kept as
    `T_tcp_to_cam_before_selfcal_2026-12-07.npy`; `mv_n_views` 5, `mv_settle_s` 1.0, `mv_max_correction_mm` 15;
    online self-correction stays on; random and offset views stay 0. accuracy_chain_log 2026-12-07).
  - [x] 2026-12-03, the steady camera offset (0.32, 1.73, -2.56) mm, nine runs: NOT applied. The user holds the
    decision until the last two configurations are done: EITHER an optimal view count and view mode (planned /
    random / offset) with the correction found in the code at each run, OR the shift stored in the extrinsic for
    the Phase 9 dataset registration. For the thesis either is described as a refinement on top of the board
    calibration (its size, its stability over runs, the on/off ablation), not as a changed calibration. Stored beforehand it halves the one-view error and changes nothing from four to six views
    on; before it could be applied the online correction's switching needs work (ON refuses SP3's four views
    at its 0.5 mm threshold, OFF refuses SP3's offset-view subsets). `selfcal_extrinsic.py --write` when wanted.
  - [ ] S3 on R2: all 22 views leave 1.0 mm across the seam (random views alone 0.4). Which views pull the
    tube off? A second marking run aimed with a better pose would sharpen its pairs (exact to 1 mm now).
  - [ ] View study: every configuration needs touches on both sides of the standing part (the more pairs
    the better: 2 pairs on SP3, exact to 0.23 mm, do not decide the view count). Choose the count on one
    configuration and confirm it on the others.
  - [ ] The same on more configurations and placements before the number is fixed for Phase 9: one
    assembly with four contacts is an indication. Next: S3 on R2, with dots and the hand sheet.
  - [x] 2026-12-02, first test (base + SP3): the saved poses gave no seam, the multi-view's correction
    (5.27°) was refused by the 5° limit. `mv_max_correction_deg` is now 10 (`accuracy_chain_log.md`).
    On a node started before the change: `ros2 param set /icp_pose_refiner mv_max_correction_deg 10.0`.
  - [x] First question it must settle: is the camera self-correction (d about 3 mm) right?
    The 2026-11-03 contacts say no, the 2026-11-27 table says yes, and the old contacts are
    not a usable truth (pen tip and table of that day unknown). **Answered 2026-12-03 by the
    opposite pairs**: with the correction on against off, all views, 0.13 against 0.68 mm (base + SP3)
    and 0.11 against 0.37 mm (base + E2); no difference on S3 on R2 (1.04 against 0.98, its pairs are
    exact to 1 mm only). Where the offset comes from is a separate open item (2026-12-06).
  - [x] Then set `mv_n_views` for Phase 9 from the curve (the plan says 5). (Done 2026-12-07: 5, now the default.)
- [x] **Table touched again** where the parts stand (2026-11-27). It is 3.6–5.4 mm lower
  there than the extrapolated 2026-10-02 plane, and the table is not one plane. It does NOT
  explain the remaining multi-view correction: 3.5 mm with either plane.
- [x] **TCP length** (2026-11-27, check at 45°): the tip is 0.65 mm shorter than the
  pendant's TCP and 0.6–1.1 mm to the side. One touch stopped in the air and wrecked the
  first result; the tool now finds and leaves out such a touch.
  - [x] What stops the tilted touch toward azimuth 180° in the air: the camera's plug end reaches the
    table first at 45° (2026-11-30, tool model; the check now skips such orientations).
- [ ] **The remaining 3.5 mm belongs to the parts** (models, or depth on their surfaces):
  run one multi-view refinement on a metal part modelled from caliper measurements.
- [x] Thesis and notes said D435i; the camera is a D435 (`camera_calibration/README.md`). Corrected on
  2026-12-23 in the thesis, the notes, the READMEs, the cell's comments and the generator.
- [ ] Colour-to-depth mapping is 1.5 px off with the factory values; a full re-fit reaches
  0.6 px but needs our own alignment in place of `rs.align`. Not planned unless mask edges
  turn out to matter.

## OPEN — fixing the generator (`weld_generator`): what is left (2026-12-21)

The seven items of 2026-12-16 are done in the code and in the scenes (2026-12-17 to 21, on the
desktop). What was done and with which numbers: `thesis_notes.md` (entry of 2026-12-21),
`weld_generator/docs/LIMITS.md` (items 1 and 6), `docs/MANUAL.md` section 7 (the corpora) and
`notebooks/15_phase4_results.ipynb` (the seven-method table, re-run 2026-12-19).

| # | Item | State |
|---|---|---|
| 1 | Edge joints, 1 to 12 mm, reference null | done; stratum rebuilt in tier 1 and tier 2 |
| 2 | Two box-profile strata with a cut end | done in the generator; rendered with the full tier-2 render (below) |
| 3 | ISO 2553 symbol per seam | done; every scene relabelled |
| 4 | Clutter in tier 2, as an option | done; examples in `out/clutter_examples`, `out/surface_examples` |
| 5 | The frame count | cause found and fixed in the code; the views come with the full render (below) |
| 6 | Where every limit comes from | done; `docs/LIMITS.md`, `weldgen/limits.py`, `tests/test_limits.py` |
| 7 | `fuse_views.py --check` on rendered scenes | done: 0.30 to 0.37 mm median, 0.63 to 0.76 mm at 95 % on three scenes |

What is still open from them:

- [x] **Render tier 2** (done 2026-12-23, render ids `5b8beac9` and `da4dc881`). All 4200 scenes from the start, on the four reconstructed lab tables with clutter, 4 to 12
  objects, at most two of the same (the professor agreed to the background and the clutter). A first full render
  (2026-12-22) was rejected: too bright, too shiny, painted parts. The new look (`configs/render/lab_v3.yaml`, rule
  `look-0.2`, ranges picked 2026-12-23) was approved on 2026-12-23 and rendered the same day
  (examples: `weld_generator/out/surface_examples/`).
  - Every scene has 10 of 10 views, passes the twin gate, and reads back whole (`scripts/tier2_audit.py`).
    That includes the 23 views missing until now.
  - The earlier photo-background renders (3170 scenes) are kept in `out/train_v1_lab_v1_renders/`.
  - The set is 4200 scenes x 10 views = 42,000 frames; the generator's docs say so. The submitted paper's
    36,000 frames are the September set, and stay.
- [x] **Fixture twins for every tier-1 scene** (2026-12-22): 840 of 840; 79 plate scenes had none.
- [x] **The paper's figures** (2026-12-23): figures, tables and the sentences that quote them follow the
  14-strata table, in the working copy `paper/icra2027/main.tex` (8 pages). `submission/` is what was sent, unchanged.
  - [ ] Three sentences are wrong in the submitted version too: every method "under 4 s per scene" (the
    registration takes about 5 s), "both curved butt strata" (there is one), and thickness ranges and root gaps
    "from the standards" (most are ours, `docs/LIMITS.md`). Correct them at the camera-ready.
- [x] **The report** (2026-12-23): `weld_generator/notes/WeldSet against public seam datasets - update 2026-12-23.html`
  names `fuse_views.py`, shows two clutter scenes and lists the rows that changed.
  - [ ] On the laptop: merge it into the report's HTML (`adep_cell_literature/reports/`, not in this repo).
- [x] **The two own extractors** (2026-12-23): both scored on all 840 scenes, notebooks 16 and 17 re-run and their
  readings rewritten. From one view the seam finder beats the best of the seven on 8 of the 14 strata.
- [x] **The profile is named `d435`** (2026-12-23, schema 2.6.0). No scene id, render id or camera moved: the id
  still hashes the old spelling (`weldgen/hashing.py`).
- [x] **The rendered cameras stood inside the sensor's blind zone** (found and fixed 2026-12-23). The nearest point of
  the parts is now at least the sensor's minimum plus 20 mm away in the nine drawn views: 300 mm for `d435`, as in
  the cell. The 1469 `d435` and 1026 `stereo_poor` scenes were rendered again (id `da4dc881`); the 1705 `stereo_good`
  scenes were fine and keep `5b8beac9`. A data loader must accept both ids.
  - View 0 is the tier-1 camera and did not move: on `stereo_poor` it has depth on a median 35 % of the parts, on
    `d435` 86 %. Leave it out where the validity mask matters.
  - The same check found 2 frames with an empty object mask; repaired, and the capture, the gate and the audit
    now look for it (`weld_generator/docs/MANUAL.md` section 7).
- [ ] **Small decision:** measure the small 4x4 board at the cell table with a caliper (it reads
  about 3 % short there and on the workshop bench).
- [ ] **For the cell** (laptop): `scan_primitives.DRAW_RANGES` has no rows for the three box-profile
  strata (`weldgen/limits.py` has them); the cell must read a swept band's cut end (schema 2.5.0)
  before these parts are registered; the real parts' 2 mm walls are outside the generator's 3 to
  8 mm draw.

## OPEN — parts, data, paper

- [x] **The 4 mm plates (2026-12-28, cut 2026-12-29).** Base +0.3 mm in both lengths, arc bands 49.8 of 50 mm: the
  CAD files stay the models (`models/BASE, P1-P3, T1-T3, R150, R200`; the 0.8 mm scans are in `models/08mm_parts`). The
  configuration list has the new names and the plan's changes.
- [ ] **Before the first recording on the 4 mm base:** build and restart (the installed models folder had none of the new
  files), rebuild the recognition library with them and without the 0.8 mm ones. In the first run the base must be
  `ACCEPTED`. The thickness is 4 mm on all parts (measured 2026-12-29).
- [x] **Seams between plates (2026-12-29).** All 23 plate configurations give seams: `plate_joints.py` (the joint, the
  contact, the generator's rule) and `plate_outline.py` (places flat plates by their outline in the refinement). For
  two exact 4 mm plates only; everything else is as before (three profile captures replayed: identical).
- [ ] **HELD FOR 2026-12-30 (the user, leaving the lab on 12-29): rebuild the recordings of 2026-12-29 (and the saddles).**
  Ask before starting. First back up the 19 folders of `weld_generator/out/real_set`; first mark the two
  unscored parts (next item) and correct E101's "45 deg" in the configuration list (the scan measures 36). Their poses had the pipe up to 9 mm inside the plate
  (the table under the base was lost when it stopped being held; fixed 2026-12-29, see the thesis notes). The raw views
  are fine: `scripts/phase9_rebuild.py --all`, no robot. RF60's three recordings also get one closed seam instead of pieces.
- [x] **Mitred parts beyond the torch limit: left out of the scoring (the user, 2026-12-29).** E101 tilted (cut 36.6 deg)
  and RM50 mitred (30.4 deg) have no weldable seam, and the generator keeps no such scene (`NoVisibleSeams`), so there is
  nothing to score them against. The scored set is 43 of the 45; the two recordings stay on disk as unscored extras.
  - The torch cone stays 30 deg half angle at 15 mm ("ours", `docs/LIMITS.md`). A 26 deg cone would pass both, but it
    changes the weldable verdicts of tier 1 and tier 2, which are rendered and evaluated (about 3 days to redo).
  - Cuts of the others, on the scans: E76 19.8, RF60 19.4, RR80 14.6, E60 30.25 (just inside, stays scored).
  - [ ] Mark the two `scored: false`, with the reason, in the configuration list and the recordings, and have the
    evaluation skip them (with the held rebuild above).
  - [ ] T_ellipse and T_rounded_rect_cut keep TWO scored parts each, under the plan's own rule of three. Say so in the paper.
  - [ ] **The user's idea (2026-12-29, to decide): keep the reachable stretch of the seam and place tacks on it.** Checked:
    - Right for the robot: E101 keeps one 299 mm piece of 362 (6 tacks), RM50 one 220 mm piece of 316 (5 tacks), with the
      open-seam tack rule as it is, t 2 mm.
    - Not the generator's rule, which rejects a seam under 95 % clear as a whole. 20 of 720 `bench_phase4` scenes (the
      laptop's September copy) hold such a seam: 16 inner seams of pipes, 4 concave sides of stiffeners, 41 to 94 % clear.
      In all 20 another seam is weldable; a scene with none was never kept. So trimming ONLY where the scene would be
      dropped contradicts no stored label, but the tiers then have no example of it.
    - RM50's cut-off is loose: 69 % of its loop has 60 deg between the faces, 93 % has 58 (the pose is good to 1-2 deg).
      E101's is firm (299 against 310 mm).
    - Proposal: a separate label (`reachable` per point, partial seam, tacks), reported as its own group, not in the 43.
- [ ] **Check the plate method on the bench.** So far it has only seen simulated captures. In the first run of each
  joint: `joint recognised` names the right joint, the refinement says `placed by its outline` with 90 % or more, and
  the masks lie on the visible joint. Needs a BUILD, not only a restart (two new modules; the capture script checks).
- [ ] **Recognising the flat plates by their outline (2026-12-28).** In simulation PPF names 36 of 48 plate views
  right; matching the segmented outline, laid on the fitted plane, against each CAD outline names 108 of 108 right,
  also with the mask 4 px too large or too small (smallest lead then 0.00 to 0.01, for T3 and P3). A prototype only:
  no real image, flat parts only. It would go in as a check after PPF when the winner is a plate.

- **Phase 9 real subset** (the metal arrived 2026-10-27; build plan
  `weld_generator/notes/phase9_real_set_plan.md`, everything cut by hand since 2026-11-05, a
  Turkish cut list beside it): `label_real_scan.py`, the view planner (`multiview.py` can
  serve), a fiducial-board pose bound, `d435_measured` (README §16), a 3-configuration pilot.
  - 2026-11-09: the pipes and box profiles are cut, as 15 two-role parts ("As cut" in the
    plan). E101 is mitred at 45°, a flagged extension. The sheet parts wait for
    `export_templates.py`.
- (The generator's two box-profile strata are generated, 2026-12-19: `T/rounded_rect_cut` and
  `T/box_saddle`, 60 scenes each in tier 1 and 300 in tier 2. Their renders are in the section above.)
- [ ] **The cell, for the same box profiles:**
  - the band's cut ends, at **either end** (as the tube's `base_height`, settled like
    `settle_cut_spins`; RF60 has both ends cut);
  - a band-on-pipe rule in `curved_seams.pair_seams` (now `_unsupported`), with tests;
  - then their registry entries from `make_real_parts.py`.

  The cut ends are needed for the regular T rect. tube stratum too (2026-11-09). The parts
  were cut with two roles each, so RF60T, RM50 and RR80 stand on their square ends with a
  cut end on top: the registration mesh and the labels need the true shape. The band-on-pipe
  rule is needed before the 12 extension configurations are captured.
- **weld_generator:** commit the final ICRA figures/PDF/zip from the desktop; notebook 16; a
  training script on `train_v1`; pin numpy; annotator repeat; lap-overlap citation; the
  advisor's written no-welding scope.

## LATER

- **Torch instead of pen:** force-controlled seam following, and real heat for the tack
  order (the rule's `order` today; heat-simulated: OPEN above).
- **MoveIt planning scene** when fixtures become real.
- **Thesis:** the validation chapter (fit-up, contact depth, README §14's error budget,
  `thesis_notes.md`).


## important
path finding algorithm fins a path which has sections go through the table in actual robot this causes collision and robot stops.