# Accuracy chain: what each error is, how it was measured, how it was removed

*Started 2026-11-25. One ledger for the thesis and for the WeldSet paper: the real set is
captured with this cell, so the cell's errors are the dataset's errors and have to be known.
The story of how each millimetre was found is in README §14 and `thesis_notes.md`; this file
keeps the current number for every link, its evidence, and what is still unmeasured.*

## The chain

A seam point reaches the robot through these links, in this order. An error in one is
inherited by everything after it, so they are checked in this order too.

| # | link | error source | how it is measured | current number | state | evidence |
|---|---|---|---|---|---|---|
| 1 | colour camera | focal length, principal point | ChArUco views, camera only, two sets | factory K (fx 919.47, fy 918.94, cx 650.85, cy 350.62 at 1280×720); the sets say −0.36 % and −0.03 % | checked 2026-11-26: no difference from the factory shown | `camera_calibration/d435_022422070965/charuco_result_set_*.json` |
| 2 | colour camera | lens distortion | the same views; agreement with the infrared camera | factory stores 0; real: k1 +0.106, k2 −0.224 (0.36 → 0.20 px; board position against infrared 2.6 → 0.6 mm) | measured 2026-11-26; **not applied** (the factory K, D and position are a matched set) | `camera_calibration/d435_022422070965/color_model_comparison.json` |
| 3 | depth camera | stereo rectification | the camera's on-chip self-check, report only | health 0.017 and 0.025 (good < 0.25) | checked 2026-11-25 | `camera_calibration/d435_022422070965/onchip_health.json` |
| 4 | depth camera | noise | static scene, per-pixel median | 0.7 mm at 0.2–0.4 m, 1.1 mm at 0.4–0.6 m, 1.8 mm at 0.6–0.9 m | checked 2026-11-25 | `camera_calibration/README.md` §3 |
| 5 | depth camera | absolute scale at the working distance | depth against the robot's table distance; depth against a board of measured size | −0.09 % against the board (44 views, −1.6 to +1.0 mm, 2026-11-26); −0.10 % (−0.48 mm) against a pen-touched point at 0.500 m (2026-11-30); within 1.5 mm of the robot at 0.63–0.79 m (2026-11-25) | checked four ways; no Tare needed | this file, `notebooks/tare_touch.json`, `camera_calibration/d435_022422070965/charuco_result_set_b.json` |
| 5b | depth camera | flatness of the depth field away from the image centre | depth against the measured board, by image position | centre −0.41 mm, at 0.5–0.75 of the way to the corner +0.23 mm (at 0.40 m; view-to-view 0.6 mm); the pipeline uses only the central 69 % | checked 2026-11-27 | `camera_calibration/d435_022422070965/depth_field_charuco_6x5_b.json` |
| 5c | depth camera | the depth cloud against the camera's own left infrared image, sideways and along the view | board views that hold both: the depth points against the board plane from the corners, by the board's tilt | cloud displaced (+1.0, +1.7, +0.1) ± (0.3, 0.1, 0.1) mm (90 views, 0.32–0.60 m); the 1.7 mm image-down is what the multi-view also finds | measured 2026-12-06; **not applied**; cause not known | `camera_calibration/d435_022422070965/depth_shift_check.json` |
| 5d | camera on the flange | what is left of the camera's position after the board hand-eye, as the parts' own surfaces see it from many sides | the offset d every multi-view run estimates (`selfcal_history.json`), runs of 13 to 22 views only | d = (0.28, 1.46, −2.66) mm in the camera frame, 9 runs, spread 0.38 mm, leave-one-out 0.07 mm; fixed in advance it does as well as estimated in the run (replay on five captures) | **applied 2026-12-07** (translation only; the file before: `T_tcp_to_cam_before_selfcal_2026-12-07.npy`); check run at the bench open | `notebooks/T_tcp_to_cam_selfcal.json`, `camera_calibration/d435_022422070965/fixed_offset_replay/` |
| 6 | depth → colour | registration of the two images | depth at an infrared corner carried to the colour image, against the corner there | 1.46 px with the factory values (0.7 mm at 0.45 m); 0.6 px possible with a full re-fit | measured 2026-11-26 | `camera_calibration/d435_022422070965/charuco_result_set_b.json` |
| 7 | camera on the wrist | hand-eye extrinsic `T_tcp_to_cam` | 54 views in the left infrared image, flange from the joints, every corner re-projected; checked against the touched table and by replaying 26 multi-view captures | board predicted to 1.4 px (1.0 mm at 0.43 m), also on held-out views; two halves agree to 1.0 mm and 0.16°; steady multi-view correction 5.3 → 3.6 mm | **redone 2026-11-26** (the 2026-09-28 one used a stretched paper board and the colour image) | `notebooks/T_tcp_to_cam.json`, `notebooks/handeye_ir_20261126-150813/` |
| 8 | robot | kinematics | the controller's factory-calibrated chain, loaded by every node; residual seen in the hand-eye views | about 3 mm at the tip against the nominal chain, removed 2026-09-29; what is left: about 1 mm, following the shoulder lift joint (2026-11-26) | removed; residual measured | `config/ur5e_calibration.yaml`, README §14, this file |
| 9 | tool | pen tip offset | the pendant's 4-point TCP as a start, then the touch-off's TCP check on the table, iterated: it prints the TCP to type in; read from the UR driver at every `~/plan` | sideways: 0.07 mm on 2026-11-30 (set by eye: 1.5 mm; after one round 0.31 mm), TCP (0.92, −0.49, 183.93) mm. Along the pen: not measured (the check's number is the tip's flat end, about 1.6 mm across after the presses of that day). 2026-12-03: TCP (1.29, −0.03, 182.39) mm, sideways 0.07 mm; length measured by hand about 183 mm ± 0.5 | **sideways removed 2026-11-30**; length known to about 0.5 mm: it matters for the recorded contact heights, not for where a dot lands and not for the opposite-pair measure | `admittance_control/active_tcp.py`, `notebooks/active_tcp.json`, `notebooks/tcp_check.json` |
| 10 | table | plane height and tilt | pen touches where the parts stand; the camera's surface against it | 2026-11-27: tilt 2.01°, fit 0.27 mm, a spot repeats to 0.02 mm; the camera sees the surface about 2 mm above it; not one plane over the whole table | measured again 2026-11-27 (the 2026-10-02 plane was extrapolated 40–50 cm and 3.6–5.4 mm higher there) | `notebooks/table_plane.json`, this file |
| 11 | part pose | registration (FoundationPose → ICP → multi-view refinement) | pen touches on registered parts; repeat captures; the view study (which views, how many) | marks land about 2.5 mm from the root, vision only (2026-10-02); one view is 4–7 mm from the four-view result, three views 1.3–2.6 mm (2026-11-27, no truth in it); across the seam by opposite touches (2026-12-03, base + SP3, two pairs, exact to 0.23 mm): one view 5.4 mm, 2–4 planned views 0.5 mm, 9 and more 0.2 mm | measured; **view study open** | README §14, this file, `scripts/multiview_view_study.py` |
| 12 | part model | the model's shape against the real part | calipers; 3-D scans as a second check | **not started for the metal parts** | **open** | `weld_generator/notes/phase9_real_set_plan.md` |
| 13 | force sensor | payload (mass, centre of gravity) | sensor at rest in several orientations | under 1.3 N at rest; largest change over 12 poses 3.46 N | set 2026-11-03 | `thesis_notes.md` |
| 14 | planner's arm model | forearm and wrist housings | the pose where the camera hit the arm | corrected 2026-11-03 | removed | `thesis_notes.md` |

## Rules

- **Camera first, then hand-eye.** Any change to the colour K or distortion invalidates
  `T_tcp_to_cam`: redo the hand-eye with the same K and D.
- **Colour K, distortion and the depth-to-colour extrinsics are used together or not at
  all** (`camera_calibration/README.md` §4).
- **Nothing is written into the camera.** A re-fit is applied in the node and stays
  reversible.
- **A calibration board's size is measured, not assumed.** A board that is x % small makes
  every distance derived from it x % short: the hand-eye translation, the depth-scale check.
  Measure four squares in both directions and one diagonal with calipers, and pass the
  measured square size to the scripts.
- Each entry below gives the symptom, the numbers and what was decided, newest first.

## Log

### 2026-12-10: first run with the offset in the extrinsic: the views ask for 0.6 mm (before: about 3 mm). Limit 20 mm

**Check of 12-07's change.** Capture 20261210-165553 (RF60 and ARC101_150 standing 38 mm
apart, 4 views, extrinsic c187a4c1c2): d = (0.28, 0.51, 0.23) mm, std (0.11, 0.07, 0.07),
against (0.28, 1.46, -2.66) taken out on 12-07. The part of the check that needs the pen
(opposite pairs on a known pair) is still open, and this run's four views were badly chosen
(the planner saw 4 to 20 surface points of these scanned models; fixed the same day, see
thesis_notes 2026-12-10), so the number is a first reading, not the final one.

**Limit.** `mv_max_correction_mm` 15 -> 20 (the user): RF60 needed 18.0 mm / 7.6 deg. Replayed
at 20 mm the cloud lies at a median 9.6 mm from its model before and 1.9 mm after.

### 2026-12-07: the camera offset is now in the extrinsic; view count 5, settle 1 s, correction limit 15 mm (the user's decisions)

**Decided (the user, after the view study and the replay below).** Five planned views; no
random and no offset views; distance 0.40 m, elevations 45 / 60 deg, 16 frames as they
were; wait 1.0 s after arriving (the record showed no shake at 0.5 s, the extra wait is
cheap); the camera offset into the extrinsic once; the online self-correction stays on;
correction limit 15 mm.

**The offset.** `selfcal_extrinsic.py --min-views 13 --write`: the 9 runs of 13 to 22
views made with the hand-eye of 11-26 agree on d = (0.28, 1.46, -2.66) mm (camera frame),
spread 0.38 mm, leave-one-out 0.07 mm. The three 4-view runs of 12-02 are left out: they
read y at 2.3 to 2.7 mm, and the view study showed that a 4-view estimate scatters in y
(1.0 to 3.5 mm) by more than its own information says; with them the result is
(0.29, 1.64, -2.54), 0.25 mm away. `--min-views` is new in the tool, with a test.

| | before | now |
|---|---|---|
| translation tool0 -> camera (mm) | (33.16, 88.55, 55.66) | (33.41, 90.02, 58.31) |
| rotation | hand-eye of 2026-11-26 | the same |
| file sha1 | 403e5af1ad | c187a4c1c2 |

The file before is kept as `notebooks/T_tcp_to_cam_before_selfcal_2026-12-07.npy` (+ .json);
`T_tcp_to_cam.json` keeps the hand-eye's record and has a `selfcal` block; the nine runs are
listed in `T_tcp_to_cam_selfcal.json`. The history counts runs per file, so it starts
empty for the new one.

**The code.** Defaults: `mv_n_views` 4 -> 5, `mv_settle_s` 0.5 -> 1.0,
`mv_max_correction_mm` 10 -> 15 (node and `RefineConfig`; the view study's figures were
made at 10). The planner still stops before 5 when a view adds nothing (the bench T: 4).
Tests of the changed modules: 57 pass.

**What this does not do.** It moves the camera frame by a fixed 3 mm; it does not explain
where the 2.7 mm along the view comes from (robot side or the surfaces), and S3 on R2
keeps its 1 mm. Saved one-view poses and assemblies from before today were made with the
old file.

**Open: the check run (bench).** Restart the launch (the camera TF is read at start;
until then refine_pose refuses because the file and the TF differ). A known pair,
`refine_pose`, four marks: d in the log should be small (from 5 views it is noisy, under
about 1 mm) and the opposite pairs 0.2 to 0.6 mm as before.

### 2026-12-07: can the camera offset be fixed in advance instead of estimated in every run? Yes, on the five view-study captures. Offline replay; nothing applied

**The question.** The decision held since 12-03: correct the offset inside each run (as now),
or put it into the extrinsic.

**What was done.** For each of the five captures (SP3, E2, RR1, C1 on the base; S3 on R2) the
offset was taken as the mean of the OTHER four tests' all-views estimates, put into the
extrinsic (t - R_tc d) and into the one-view prior (t - R_scan d), and the study's own
planned subsets were refined again with no estimate in the run and with one on top.
Scripts and results: `camera_calibration/d435_022422070965/fixed_offset_replay/`
(`prepare.py <folder>`, then `replay.py <folder> [tests]` from the package; `LIMIT=15` sets
the correction limit, `NOFIX=1` replays with the extrinsic as it is). Replaying from the
stored joints gives the captured camera poses back within 0.08 mm.

**Result (error across the seam by opposite pairs, mm; planned order).**

| | SP3 | E2 | RR1 | C1 | S3 on R2 |
|---|---|---|---|---|---|
| offset used (from the other four) | (0.19, 1.36, -2.65) | (0.22, 1.26, -2.54) | (0.19, 1.38, -2.58) | (0.15, 1.40, -2.64) | (0.13, 1.53, -2.65) |
| the test's own | (0.11, 1.48, -2.45) | (0.01, 1.88, -2.90) | (0.12, 1.42, -2.75) | (0.29, 1.33, -2.48) | (0.34, 0.82, -2.48) |
| 4 views, estimated in the run | 0.53 | 0.53 | 0.80 | 0.28 | 0.94 |
| 4 views, fixed | 0.17 | 0.41 | 0.63 | 0.22 | 0.62 |
| 4 views, fixed + estimate on top | 0.43 | 0.53 | 0.60 | 0.18 | 0.94 |
| 5 views, estimated in the run | 0.44 | 0.26 | 0.70 | 0.27 | 0.86 |
| 5 views, fixed | 0.20 | 0.15 | 0.59 | 0.09 | 0.82 |
| 5 views, fixed + estimate on top | 0.32 | 0.26 | 0.64 | 0.22 | 0.92 |
| all views, estimated in the run | 0.13 | 0.11 | 0.14 | 0.25 | 1.04 |
| all views, fixed | 0.20 | 0.08 | 0.17 | 0.17 | 0.98 |
| a pair is exact to | 0.23 | 0.12 | 0.26 | 0.38 | 1.06 |

(SP3, RR1, C1: correction limit 15 mm in every arm, see below. Five views = the four
planned plus one random, mean of 8 draws, for SP3 and RR1.)

**Reading.**
- Fixed in advance is as good with all views and equal or better with 4 and 5 views in all
  five tests. Most differences are inside what a pair can tell; the direction is the same
  in all five.
- An estimate on top of the fixed offset does not help at 4 or 5 views: from so few views
  it is noise of its own (with 4 planned views the estimate's y runs from 1.0 to 3.5 mm
  where all views give 0.8 to 1.9).
- At the contacts (which carry the pen's length, +-0.5 mm) no arm is told apart: 0.2 to
  1.0 mm in all of them.
- The 10 mm correction limit refuses subsets whose one-view pose lies 10.2 to 11.5 mm from
  the multi-view pose (C1, SP3 with one view, RR1 with two). At 15 mm: none refused of 74
  (C1, fixed), and the accuracy is as in the table. In the node, turning
  `mv_online_selfcal` off does NOT give the "fixed" arm: any estimate over 0.5 mm then
  refuses the run. The threshold is not a node parameter yet.
- `selfcal_extrinsic.py` (dry run) over the 12 recorded runs with this extrinsic: READY,
  d = (0.29, 1.64, -2.54) mm, spread 0.58 mm, leave-one-out 0.09 mm. The five study
  captures alone: (0.17, 1.39, -2.61). The two differ by 0.3 mm (the 12-02 runs read y
  higher).

**Stillness record (first read).** RR1 and C1 captures, 41 views: each of the 16 frames
against their median, mean over the views: first frame 0.65 / 0.76 mm, frames of the last
quarter 0.55 to 0.60 mm; possible values are 0, 0.5 and 1.0 mm only. No view has a first
frame that stands out. The first frame is taken 0.50 to 0.58 s after the stop and the 16
frames span 0.7 s. `mv_settle_s` stays 0.5.

**Decided.** Nothing applied at the time of the replay; applied the same day on the user's
decision (entry above).

### 2026-12-06: does the depth cloud sit where the infrared image puts the board? Sideways it does not: 1.7 mm, the same the multi-view finds. Camera only, offline

**The question (the user's).** How can depth be brought into the board calibration? The
hand-eye was already made in the left infrared image, the depth camera's own image.

**What the hand-eye uses.** Where the board's corners fall in the left infrared image. Depth
has the same pixel grid and the same intrinsics (the camera reports them identical, fx
632.81, ppy 362.01), so the FRAME is the right one. The depth VALUES are not used anywhere in
the calibration. An offset between the depth cloud and that image is invisible to it.

**Tested with views that already exist** (no robot in it). The camera-only board sets of
2026-11-26 hold, per view, the left infrared image (projector off) and depth (projector on,
median of 7 frames). New tool `camera_calibration/tools/depth_shift_check.py`: the board's
plane from the corners (PnP, as the hand-eye uses them), depth read on 441 points of the
board, one number per view: the offset of the depth points from that plane (+ = toward the
camera). A cloud displaced by one vector d in the camera frame shows n . d in a view whose
board normal is n; views tilted in different directions separate the components. This is the
d of the multi-view self-correction (the cloud's displacement in the camera frame), so the
two compare directly.

| | views | d of the depth cloud, camera frame (mm) | left over |
|---|---|---|---|
| set `charuco_6x5` (tilted both ways: 14 and 31 views in y, 7 and 20 in x) | 56 | (+1.10, +1.75, +0.14) ± (0.29, 0.14, 0.11) | 0.68 of 1.13 mm rms |
| set `charuco_6x5_b` (tilted one way: 19 and 3 in y) | 34 | (+0.04, +1.52, +0.02) ± (0.92, 0.24, 0.13) | 0.47 of 0.71 |
| both | 90 | (+0.99, +1.74, +0.10) ± (0.27, 0.11, 0.07) | 0.62 of 1.00 |
| the multi-view on the parts, nine runs (2026-12-03) | | (+0.32, +1.73, −2.56), spread 0.63 | |

(± = leaving one view out. Distance 0.32 to 0.60 m, tilt 4° to 51°.)

**Reading.**
- **Image-down (y): the board shows the same 1.7 mm as the multi-view**, in two sets taken
  for another purpose and without the robot. Views tilted one way read +0.93 mm, tilted the
  other way −0.59 mm (33 and 34 views). A bias that depends only on how much the board is
  tilted explains nothing of it (0.99 of 1.00 mm left). So this part of the offset is inside
  the camera, between the depth cloud and its own infrared image, and not in the robot, the
  hand-eye solve or the parts. Fitted as an angle it is 3.75 ± 0.24 mm per metre (leaves 0.58
  mm): 2.4 image rows.
- **Along the view (z): the board shows nothing** (+0.10 ± 0.07 mm), where the multi-view
  takes out 2.6 mm. On a flat matt board depth and the image agree along the view. The 2.6 mm
  is therefore not a general property of depth; what is left for it is the robot's side (the
  hand-eye along the view, the kinematics at the view poses) or the parts' own surfaces (bare
  steel, edges, seen at 45° and 60°). Not separated.
- **Across (x): no agreement.** The board gives +1.0 ± 0.3 mm (only the first set can see
  it), the multi-view +0.3. x is the direction of the stereo baseline. Open.
- This corrects the entry of 2026-12-03 ("what is left is most likely in the depth path"):
  shown now for the y part, not shown for the z part.

**Limits.** The second set alone cannot tell a shift from a tilt bias (its views tilt one
way); the first set carries that. How the camera comes to a 2.4-row offset is not known. In
the first set the offsets also go with distance (r = −0.68); a shift fitted together with a
depth scale splits z into an offset and a scale that cancel at 0.44 m, under 0.3 mm at the
working distance of 0.40 m, and the table check of 2026-11-30 saw no trend with distance.
Not pursued.

**How depth can go into the board calibration** (not done: it needs the bench).
1. *Capture.* At each hand-eye view, after the infrared image (projector off), switch the
   projector on and keep the median depth image, as `charuco_capture.py` already does. Views
   at 0.40 m, tilted BOTH ways about BOTH image axes by 30° to 50° (the present 54 hand-eye
   views have no depth).
2. *Solve.* Keep the rotation from the corners (the image fixes it well). For the translation
   add the depth points' distance from the board's plane as a second residual, or simply
   estimate d on the board with the same estimator the parts use. The hand-eye is then
   consistent with the clouds the pipeline measures with, on a target of known shape.
3. *A direct check of the 2.4 rows, no robot:* the two horizontal edges of a plate held above
   the table, in the infrared image and in the depth image.

**Decided.** Nothing changed in the extrinsic; the user's decision on it stays held until the
last two configurations. Result file: `camera_calibration/d435_022422070965/depth_shift_check.json`.

### 2026-12-06: is the camera still when a view's 16 frames are taken? A record added, not yet run

**The suspicion (the user's).** The arm shakes a little on arriving at some multi-view poses;
the first of the 16 frames may be taken while it still swings.

**What the code does** (`multiview_service.py`). After the transit returns it waits
`mv_settle_s` = 0.5 s, then takes the next 16 frames (0.5 s at 30 Hz) and their per-pixel
median. The camera pose comes from TF at the stamp of the FIRST of them. A median forgives a
few early frames on a flat face, less at an edge, and the pose is read at the moment most
likely to be unsettled.

**It cannot be checked on the saved captures:** they hold only the median image.

**Added.** Each view now records how far every single frame sits from the median
(`frame_dev_mm`, the median over the image of |z − z median|) and when it was taken
(`frame_t_s`, `first_frame_after_stop_s`) in `capture.json`, and the node prints the first
frame against the second half. Sensor noise gives all frames the same number; a swinging
camera shows as first frames that stand out. A record only; the capture is unchanged
(`multiview_capture.frame_deviation_mm`, tested). Needs `colcon build` before the next run.
A longer wait is the parameter `mv_settle_s:=1.0`; the default is unchanged until the record
has shown the need.

### 2026-12-03: the camera offset the multi-view finds is the same in every run. Should the extrinsic be changed? Tested offline

**The user's observation.** The camera self-correction comes out alike whatever the
configuration. Should the extrinsic be modified, although it comes from a careful board
calibration?

**The offset is steady.** `selfcal_history.json`, the nine runs made with the present
extrinsic (the infrared hand-eye of 2026-11-26), three assemblies, two days:

| | d in the camera frame (mm) | spread |
|---|---|---|
| nine runs with the present extrinsic | (0.32, 1.73, -2.56), 3.1 mm | 0.63 mm; leaving one run out moves it 0.13 mm |
| the six of them with 13 or more views | (0.30, 1.45, -2.72) | 0.19, 0.35, 0.27 per axis |
| 26 runs with the extrinsic before it | (-0.2, 2.9, -4.2), 5.1 mm | 1.4 to 1.9 per axis |

`selfcal_extrinsic.py` reports READY. The new hand-eye took 2 mm of it away and narrowed the
spread; 3 mm stayed, most of it along the view.

**Why the board calibration and this can both be right.** The hand-eye places the camera from
corners in the infrared image; depth is not used. The multi-view fits depth clouds at 0.40 m.
A depth that reads a little short along the view cannot be seen by the board and looks to the
clouds exactly like a camera standing off along its axis. The table touches of 2026-11-30
found the same direction (about 1.2 mm, part of it the pen's length). So what is left is most
likely in the depth path, not in the board calibration.

**How well does the online correction find it, by view count?** From the study's rows
(self-correction on), spread of the estimate over 8 random draws, per axis: 0.7 to 2.4 mm at
2 to 3 views; at 5 views 0.3 to 0.5 mm on SP3 and S3 and 0.5 to 0.9 on E2; at 7 views 0.1 to
0.25 mm (E2 0.3 to 0.55). With one view nothing is estimated.

**The test.** d from the six runs of 2026-12-02 only, (0.44, 1.96, -2.61) mm, taken out of a
test copy of the extrinsic (scratch folder; nothing in the cell changed) and the three
captures of 2026-12-03 replayed with it. The one-view pose every replay starts from was
shifted the same way (R_scan d taken out, as the online correction does it). Error across
the seam by the opposite pairs, mm, planned order: present pipeline (self-correction on) ->
fixed offset with the online correction off.

| views | base + SP3 | R2 + S3 | base + E2 |
|---|---|---|---|
| 1 | 1.48 -> 0.67 | 2.43 -> 1.24 | 1.50 -> 0.70 |
| 2 | 0.48 -> 0.58 | 1.07 -> 0.86 | 1.33 -> 0.68 |
| 3 | 0.50 -> 0.44 | 1.08 -> 0.89 | 1.70 -> 0.53 |
| 4 | 0.53 -> 0.43 | 0.94 -> 0.85 | 0.53 -> 0.64 |
| 5 | 1.02 -> 0.40 | 0.86 -> 0.91 | 0.26 -> 0.21 |
| 6 | 0.34 -> 0.35 | 0.84 -> 0.96 | 0.28 -> 0.20 |
| 8 | 0.95 -> 0.34 | 0.73 -> 0.78 | 0.29 -> 0.14 |
| 10 | 0.22 -> 0.27 | 0.65 -> 0.80 | 0.18 -> 0.11 |
| all | 0.13 -> 0.21 | 1.04 -> 0.89 | 0.11 -> 0.03 |
| the one view of the save | 5.37 -> 4.69 | 1.02 -> 1.46 | 2.07 -> 2.70 |

- One close view: the error halves on all three. Two and three views: better on E2, the
  same on SP3. From four to six views on: no difference beyond what the pairs resolve - the
  online correction has found the offset by then.
- Random views gain most at 2 to 5 views (E2 1.48, 1.29, 0.90 -> 0.47, 0.44, 0.40 at 2, 3, 4;
  S3 1.43, 0.55 -> 0.57, 0.35 at 2, 3; SP3 2.20, 2.29 -> 0.34, 0.35 at 3, 4).
- The one view of the save is NOT repaired across the seam (moves 0.5 to 0.7 mm either way):
  its 1 to 5 mm are not the camera offset.
- Refused subsets, planned order on SP3 at 5 to 8 views: 4 of 32 -> 1 of 32. But with the
  fixed offset the two settings of the online correction both have a fault: left ON it
  refuses SP3's four planned views (the remaining 0.5 mm sits at its switch-on threshold);
  switched OFF, the subsets of offset views on SP3 are mostly refused (2 to 3 of 8 accepted).
- After the fixed offset the views still ask for 0.5 mm (SP3), 1.0 mm (S3 on R2), 0.8 mm (E2).

*A first version of this test was wrong and was told to the user before it was found:* the
extrinsic was changed for the views but the one-view start pose was left as the old extrinsic
had saved it. E2's correction went from 9.8 to 10.7 mm and every result with 1 to 4 views was
refused by the 10 mm limit. The numbers above are from the repeated test.

**Recommendation given to the user; nothing decided or changed.** The board calibration stays
as it is: it is not shown wrong. At the cell's working point (four planned views and more,
online correction on) a stored offset changes nothing measurable, and it would need the
online correction's switching reworked first. It is worth applying only if the view count is
to go below four: there it halves the error. `selfcal_extrinsic.py --write` would write it
beside the calibration (`T_tcp_to_cam_selfcal.npy`), never over it.

### 2026-12-03: three configurations by the opposite pairs; E2 had been replayed from the wrong start pose

**All three configurations have two opposite pairs** (the corrected pair search of the entry
below): SP3 s1#3/s0#1 and s0#2/s1#2; S3 on R2 s0#1/s0#3 and s0#2/s0#4; E2 s0#3/s0#1 and
s0#2/s0#4, every pair with faces exactly against each other. Error across the seam, mean of
the two pairs in mm, present pipeline, planned order (after the planner's own views, random
ones are added):

| views | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 12 | all | the save's one view | a pair is exact to |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base + SP3 (planner: 4) | 1.48 | 0.48 | 0.50 | 0.53 | 1.02 | 0.34 | 1.63 | 0.95 | 0.27 | 0.22 | 0.19 | 0.13 | 5.37 | 0.23 |
| R2 + S3 (planner: 6) | 2.43 | 1.07 | 1.08 | 0.94 | 0.86 | 0.84 | 0.76 | 0.73 | 0.65 | 0.65 | 0.61 | 1.04 | 1.02 | 1.06 |
| base + E2 (planner: 5) | 1.50 | 1.33 | 1.70 | 0.53 | 0.26 | 0.28 | 0.27 | 0.29 | 0.24 | 0.18 | 0.16 | 0.11 | 2.07 | 0.12 |

- SP3 and E2: under 0.6 mm from four planned views, about 0.2 mm from nine. E2 needs four
  (1.3 to 1.7 mm with fewer); SP3 has it from two.
- SP3 at 5, 7 and 8 views: the mean is raised by single refused draws (they stay at the saved
  5.37 mm), not by worse accepted results.
- S3 on R2 is different: no view count brings it under 0.6 mm in the planned order, and all 22
  views give 1.04 mm, the same as the one view of the save. Its random views alone reach 0.33
  to 0.42 mm from five views. The pen was aimed with the all-views pose there, so its pairs
  are exact only to about 1 mm: the touches may have landed short of the tube. Open: which
  views pull S3 off, and a second marking run aimed with a better pose.

**E2's study was replayed from the wrong start.** The one-view step (`welding_points`) turned
E2 by 41.1 degrees about its axis to rest its cut on the plate; the capture started from that
pose. `run_view_study.sh` had copied `assembly_single_view.json` BEFORE that step, so every
replay of E2 started 41 degrees off in spin and ended 1.3 mm off on one pair with all views
(live: 0.10 mm). Fixed: the script now takes the one-view pose after the step (the copy from
before is kept as `assembly_single_view_at_start.json`); E2's folder was corrected the same
way and its study run again. SP3 and S3 on R2 were not affected (their poses did not change
in that step).

### 2026-12-03: the error across the seam from touches on opposite sides; no hand sheet; the pen length measured

**The user's decisions.** (1) The hand sheet is not filled for the view study: tacks come on
opposite sides of a part, and two touches on opposite sides already say whether the part
stands shifted; a lean is the multi-view's to measure and matters little for the seam's
position. (2) The pen length was measured by hand: about 183 mm, within 0.5 mm. The TCP in
use says 182.39 mm.

**The pair measure.** For two contacts whose tacks are on opposite sides of one part (the
part's faces at the two tacks point against each other), half the difference of their two
distances from that part - each from the face at its own tack - is the part's error across
the seam along the line between them. What the two touches share drops out.

*Corrected the same day.* The first version looked for the pairs with the part's surface
direction AT THE CONTACT. A contact sits in the root, beside the standing part's bottom edge,
where the nearest surface flips between the wall and the end face: S3 on R2 and E2 on the
base gave "no opposite pair" although their tacks are opposite (the user saw it), and on SP3
the one-view numbers came out too small (2.76 and 1.29 mm, mean 2.03). The faces are now the
ones of the joint at each tack (`hand_check.corner`, a little back along the pen), as the
seam measure already used. All numbers below are from the corrected version. Checked on the four contacts of `experiments/20261203-130517_sp3_on_base` (two
pairs on SP3) by recomputing the contacts from the joints with other pen lengths:

| pen length | contact score, one view | contact score, all 20 views | pairs, one view | pairs, all 20 views |
|---|---|---|---|---|
| 182.39 mm (TCP in use) | 1.42 mm | 0.65 mm | +5.17, +5.56 mm | -0.23, +0.03 mm |
| 183.0 mm (measured) | 0.92 | 0.30 | +5.17, +5.56 | -0.23, +0.03 |
| 183.5 mm | 0.51 | 0.36 | +5.16, +5.56 | -0.23, +0.03 |

Inside the measured band the contact score of the one-view pose goes from 1.4 to 0.5 mm; the
pairs stay where they are. So the contact score (nearer part, mostly the height above the
plate) is a measure of the pen length as much as of the registration, and the pairs are the
truth for the seam's position across. Their own limit: a touch that landed on the plate short
of the wall hides its gap, which is about the pair's value at the pose the pen was aimed with
(0.23 and 0.03 mm here). Differences smaller than that between two results are not shown.

**The study with it** (`multiview_view_study.py`: `contact_walls`, `opposite_pairs`, `pair_shift_mm`; a column
in the table, `pair_mean_mm` in the curve, `pairs` and `pair_elbow` in the JSON,
`pair_elbow_views` in `experiments/index.csv`; notebook Table 4b and figure f2b). Same capture
replayed, self-correction on, mean of the two pairs in mm:

| views | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| planned order (random added from 5) | 1.48 | 0.48 | 0.50 | 0.53 | 1.02 | 0.34 | 1.63 | 0.95 | 0.27 | 0.22 | 0.23 | 0.19 |
| random | 3.13 | 2.66 | 2.20 | 2.29 | 1.01 | 0.35 | 0.25 | 0.17 | | | | |
| offset | 1.84 | 2.40 | 2.55 | 2.30 | 0.43 | 0.86 | 0.18 | 0.15 | | | | |

One view of the save: 5.37 mm. All 20 views: 0.13 mm (the pose the pen was aimed with). A
subset the refinement refuses stays at the saved pose and counts with its 5.37 mm: 1 of 8
draws at 5 and 8 views and 2 of 8 at 7 in the planned order, 3 of 8 for random views up to 4.

**Reading.** (a) One view to several views is 5.4 mm to 0.2-0.5 mm across the seam: far above
the measure's limit, and it does not depend on the pen. (b) With few views the planner's
views are better than random or offset ones (0.5 against 2.2-2.6 mm at two to four views).
(c) The contact score had said "three views, and more views are worse" (0.40 mm at 3, 0.59 at
12). The pairs do not say that: more views go on to about 0.2 mm, as the settling measure
does (settles from 9 views). The "worse with more views" was in the height, where the pen
length sits. (d) Two to four planned views stand at 0.5 mm; from 5 to 8 views the mean jumps
between 0.3 and 1.6 mm because single draws are refused; from 9 views it is 0.2 mm. The
refusals, not the accepted results, are what more views cure here.

**Open.** The stored table plane (2026-11-30) was touched with the pen as it was then; today's
vertical touches read 1.1 mm above it: touch the plane again with the present pen. The TCP
length on the pendant (182.39) is 0.6 mm under the hand measurement, at the edge of its
0.5 mm: left as it is by the user's earlier decision; the pairs do not need it.

### 2026-12-03: is the pen truth independent of the camera? Yes; what it can and cannot tell

The user's question after the first run of the restarted study (base + SP3,
`experiments/20261203-130517_sp3_on_base`, 20 views, 4 contacts): the pen is sent to where the
multi-view puts the seam, and the multi-view is then judged by the pen's touches. Is a wrong
belief being confirmed by itself?

**Not circular.** Checked in the code: the registration never reads a mark record
(`multiview_refine.py`, `multiview_service.py`, `multiview_capture.py`; "contact" there is one
part resting on another). The camera's pose decides only WHERE the pen is aimed. What is
recorded is where the pen stopped at 1.5 N, from the joint angles and the TCP
(`tip_contact_m`): a point on the real metal. Every candidate (one view, K views, all views)
is scored offline against the same points, so the order of touching and refining does not
matter. The data agree: the pose the pen was aimed with (all 20 views) scores 0.65 mm, worse
than the planner's first three views (0.40 mm) - it is not favoured.

**But the truth has limits of its own, as large as the differences being read.**

1. *The score takes the nearer part.* In dot mode the pen is aimed at the root, so each
   contact is near both parts and the score is its distance from the nearer one. One-view
   poses, the four contacts: base plate +1.67, +2.47, +1.17, +1.13 mm; SP3 +8.80, +3.27,
   +7.89, +5.32 mm. The score reads the plate: median 1.42 mm. All-views poses: plate +1.11,
   +1.87, +0.60, +0.51; SP3 +0.86, +1.32, +0.44, +0.43 (score 0.65). So "1.42 to 0.65 mm"
   understates what the multi-view did to SP3 (its wall moved 2 to 8 mm toward the contacts;
   the seam moved 3.0 mm across, worst 6.4). The score can understate, not overstate.
2. *One direction per contact.* A touch sees an error across the touched surface only.
3. *Pen length.* All four contacts lie OUTSIDE both parts with the self-correction (mean
   signed +0.76 mm) and inside without it (-0.88 mm). A pen whose real length differs from
   the TCP's moves every contact along the pen by that amount, and it is not verified: today's
   TCP check (12:48, TCP Z 182.39 mm) reports its vertical touches 1.08 to 1.19 mm ABOVE the
   table plane touched on 2026-11-30 with the pen as it was then (TCP Z 183.93 mm), and that
   plane was itself 1.25 mm above the one of 2026-11-27. Unless the table itself rose twice,
   the pendant's length differs by about 1 mm from one setting to the next. The flat end adds
   little now (touches at 30 degrees read 0.18 mm higher than vertical ones).
4. *Same arm.* Camera and pen ride on the same robot: an error of the arm common to both
   does not show. For welding this is the right reference (the torch rides there too).
5. *Four contacts, and the view count chosen with them.* The elbow is picked on the same four
   points the error is reported on; "best combination 0.08 mm" is chance at that size.

**Decided / changed.** Nothing in the pipeline. The notebook's text no longer calls the contact
score "the error", and its Table 9 lists each contact against each part by itself as well as
the score. Open, in this order: (a) one check of the pen length that does not use the pendant
(a caliper from the flange face to the table with the pen down - `tare_touch.py` prints the
number to compare; or a gauge block), then the table plane touched again with that pen;
(b) the hand sheet filled (it sees the part that stands farther away, which the contacts
cannot - dropped the same day, see the entry above: touches on opposite sides do it); (c) the view count chosen on one configuration and confirmed on the others; (d) all
tacks reachable as dots (4 of 6 here). Until (a), differences under about 0.5 mm between view
counts are not shown, and the signed mean is not evidence for or against the self-correction.

### 2026-12-03: the study restarts from the beginning; three view sets in every capture by default

The user restarts the view study from the first configuration. So that no configuration lacks
a set, `run_view_study.sh <name>` now takes all three by default: 8 planned (the planner stops
earlier by itself), 8 random, 8 offset (`--offset 0` leaves the third set out). The
any-combination analysis runs for 3 views by default; `--which-k "1 2 3 4 5 6"` gives the full
curve (about 40 minutes more, offline, and it can be added later to any stored capture with
`multiview_view_study.py ... --which-only`). The two tests of 2026-12-02 (base + SP3,
R2 + S3) stay in `experiments/` as the trial runs: four contacts each, no offset views, no
hand sheet.

### 2026-12-03: the error over ANY combination of views, by view count; and the second configuration (S3 on R2)

**Base plate + SP3** (capture 142004, 13 views; up to 200 combinations per count, each from
the one-view poses; four contacts; self-correction on):

| views used | combinations | median error | middle half | best | worst | the planned order |
|---|---|---|---|---|---|---|
| 1 | 13 | 1.62 mm | 0.67–1.78 | 0.31 | 2.48 | 1.20 |
| 2 | 78 | 1.22 | 0.75–1.62 | 0.23 | 2.48 | 1.37 |
| 3 | 200 | 0.67 | 0.40–0.93 | 0.05 | 2.54 | 0.33 |
| 4 | 200 | 0.55 | 0.38–0.77 | 0.07 | 2.39 | 0.42 |
| 5 | 200 | 0.55 | 0.39–0.68 | 0.11 | 2.20 | 0.35 |
| 6 | 200 | 0.51 | 0.39–0.66 | 0.13 | 1.00 | 0.35 |

One view (the save): 1.62 mm.

**Reading.** This is the view-count curve that does not depend on one order of views.
- The median falls from 1.2 mm at two views to 0.67 at three and 0.55 at four, and is flat
  after that: **the elbow is at three to four views, whichever views are taken.**
- What more views buy is not a lower median but a smaller risk: the worst combination is
  still 2.2–2.5 mm up to five views and 1.0 mm at six.
- The planned order lies in the better part of the spread from three views on (better than
  69–83 % of the combinations), not at one and two.

**The second configuration, R2 + S3** (`experiments/20261202-150739_s3_on_r2`, run by the
user on 2026-12-02 with `run_view_study.sh`: the script's first run with marking; capture
151125, 14 views of which 6 planned; four dots at 1.50–1.56 N, none late; the hand sheet is
not filled yet).

| | error at the four contacts, median |
|---|---|
| one view (the save) | 0.45 mm (worst 3.16) |
| planned order, 1 to 6 views | 1.95, 0.93, 0.48, 0.56, 0.31, 0.32 |
| random views, 1 to 8 | 1.49, 1.44, 1.00, 0.47, 0.54, 0.37, 0.43, 0.43 |
| all 14 views | 0.61 mm (worst 1.56) |

Elbow at the truth points: 5 planned views (0.31 mm); the seam stays within 0.5 mm of the
all-views seam from 6. Here the one-view save was already good in the median (0.45 mm) and
bad in its worst contact (3.16 mm); the multi-view halves the worst.

**R2 + S3 over any combination of views** (capture 151125, 14 views, up to 200 combinations
per count; added the same day):

| views used | median error | middle half | worst | the planned order |
|---|---|---|---|---|
| 1 | 1.76 mm | 0.57–2.35 | 2.74 | 1.95 |
| 2 | 1.72 | 1.01–2.15 | 2.84 | 0.93 |
| 3 | 0.66 | 0.40–1.24 | 2.53 | 0.48 |
| 4 | 0.55 | 0.34–0.97 | 2.69 | 0.56 |
| 5 | 0.50 | 0.35–0.78 | 2.78 | 0.31 |
| 6 | 0.52 | 0.34–0.79 | 1.94 | 0.32 |

Three views: the third standing closest together 1.16 mm, the third standing farthest apart
0.70 mm; rank correlation of angle and error −0.26. On this assembly (a tube on a plate)
standing far apart helps more than on the first (−0.12).

**Both configurations together, so far.** The medians agree closely: 1.6–1.8 mm with one
view, 0.67 and 0.66 with three, 0.55 with four, about 0.5 after that. **The elbow is at three
to four views on both.** The worst combination stays above 2 mm up to five views on both.
Two assemblies, four contacts each.

### 2026-12-03: which views? Every 3-view combination, close against far apart, and a third set of views

**The questions (the user's).** "Three views give the elbow, but which three: the closest
three or the farthest three?" And: are the random views really random, or do they all look at
the centre of the parts?

**What the study did until now.** "Planned order" is the planner's own picks, one after the
other. "Random" draws from the random views. All of them, planned and random, stand 0.40 m
from one point, the centre of the parts' bounding box, and look at it. Only the direction of
a random view is random.

**Every combination of three views** (capture 20261202-142004, 13 views, 286 combinations,
each refined from the one-view poses, four pen contacts as truth, self-correction on):

| | combinations | error at the truth points |
|---|---|---|
| all | 286 | median 0.64 mm, from 0.05 to 2.54 |
| the third standing closest together (mean angle 37°) | 95 | mean 0.80 mm |
| the third standing farthest apart (mean angle 65°) | 95 | mean 0.68 mm |
| both walls of the standing part seen | 128 | mean 0.68 mm, 45 % under 0.5 mm |
| one wall only | 158 | mean 0.79 mm, 28 % under 0.5 mm |
| made of planned views only | 10 | mean 0.92 mm |
| the planner's FIRST three (azimuth 0, 210, 90 at 45°) | 1 | 0.33 mm, better than 82 % of all |

Rank correlation of the error with the angle between the views: −0.12.

**Reading.**
- **Which three matters a great deal**: the same count gives anything from 0.05 to 2.5 mm.
- **How far apart they stand explains little of it.** Farther apart is better on average
  (0.68 against 0.80 mm), seeing both walls is better (0.68 against 0.79 mm), but neither
  predicts a single combination.
- **Yesterday's "planned beats random" needs its limits stated.** The planner's first three
  are good (0.33 mm, top fifth). Three planned views taken in another order are not (0.92 mm
  on average): what helps is the planner's ORDER, which picks for what is seen of the seam,
  not the label "planned". And yesterday's "elbow at 3" is the elbow of that one order.
- **Four truth points cannot rank combinations finely.** A single contact moves the median
  by tenths of a millimetre. More dots (all tacks, dot mode), the hand sheet, and more
  configurations are needed before the numbers are thesis numbers.

**Built for it.**
- `multiview_view_study.py --which-k 1 2 3 4 5 6`: every combination of that many views (a
  sample of `--which-max` beyond), per count the median and the quartiles of the error, the
  closest and farthest thirds, and where the planner's first views rank. `--which-only` adds
  it to an existing study file. Running for counts 1 to 6 on this capture at the time of
  writing.
- A third set of views, `kind: "offset"` (`mv_n_offset_views`, `mv_offset_radius_m` 0.05;
  `run_view_study.sh --offset N`): random directions like the random set, but the camera
  aims at a point 30–100 % of the radius BESIDE the centre, from the same 0.40 m. The study
  treats them as their own policy ("offset") next to "planned" and "random". Tested in the
  planner (the planned and random views are unchanged by it); not yet captured on the bench.
- The notebook has the section "Which views?" (the error over every combination by view
  count; each combination's error against the angle between its views).

### 2026-12-02: first full view-count run (13 views): the elbow is at 3 planned views; a wrong settling measure corrected

**The run.** `run_view_study.sh sp3_on_base` on the untouched base + SP3: one capture of 13
views (5 planned, 8 random; capture 20261202-142004), every subset replayed from the one-view
poses, the four pen contacts of the 13:48 marking run as truth
(`experiments/20261202-141642_sp3_on_base`). The script's first live run; it worked as
written.

**Error at the truth points (median over the four contacts, camera self-correction on).**

| views used | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| planned order (from 6 on: random views added) | 1.20 | 1.37 | **0.33** | 0.42 | 0.35 | 0.35 | 0.42 | 0.48 | 0.47 | 0.43 | 0.53 | 0.56 | 0.66 |
| random views only (mean of 8 draws) | 1.40 | 1.18 | 0.68 | 0.89 | 0.65 | 0.73 | 0.76 | 0.80 | | | | | |

One view (the save): 1.62 mm. With the self-correction off: 1.2 to 2.5 mm at every count,
1.81 mm with all 13.

**Reading.**
- **The elbow is at 3 planned views**: 1.2–1.4 mm with one or two, 0.33 mm with three, and
  nothing gained after that. The same three-view elbow as in the 4-view capture of 13:44.
- **More views are not better here.** Beyond five the error creeps from 0.35 to 0.66 mm as
  random views are added (two of them stand at 30° and 36° of elevation and see a third
  fewer points).
- **Planned beats random at the same count**: 0.33 against 0.68 mm at three views (random
  draws 0.26 to 0.98), 0.35 against 0.65 mm at five. Random views need five to eight to
  reach what three planned ones give, and stay above it.
- **The self-correction is confirmed again**: on 0.3–0.7 mm, off 1.2–2.5 mm.
- Limits as before: four contacts, one assembly, one placement; 0.3 mm is also about what
  the pen tip itself is good for.

**A wrong measure, corrected.** The study also said "no view count settles: take more
views", and the user read that as "no elbow yet". That line came from the truth-free
measure "distance to the all-views result", which compared whole poses and took the part
that moved most. Checked: between view counts the base PLATE slides and turns in its own
plane by 2–4.5 mm (the views hardly measure a plate's in-plane position), while SP3 moves
under 1 mm and the weld root moves 0.2–0.7 mm across the seam. A plate sliding in its own
plane does not move the seam. The measure is now the seam's movement ACROSS the seam at the
tacks (`seam_shift_mm`), and the study reports two things separately: the elbow at the truth
points (the smallest count within 0.15 mm of the best), and from which count the seam stays
within 0.5 mm of the all-views seam.

**With the corrected measure** (the study rerun offline on the same capture): the one-view
seam lies 1.96 mm across from the all-views seam; three planned views bring it to 0.23 mm,
three random ones to 0.94 mm (worst draw 3.19); the seam stays within 0.5 mm of the
all-views seam from six views on. So: the error stops falling at 3 views, and the result
stops moving at 6.

**Also seen.** The camera offset the views ask for is not one fixed vector: (0.21, 1.30,
−2.62) mm with three planned views, (0.85, 2.77, −3.27) with five, (0.40, 1.55, −2.79) with
thirteen. Its component along the view is steady (−2.6 to −3.3); the image-down one moves by
1.5 mm with the choice of views. A pure translation of the camera would not do that.

**The report.** `notebooks/view_study_report.ipynb` reads one experiment folder and writes
the tables and figures (also as CSV, PNG and PDF into `<folder>/figures/`): the setup, the
seams of each stage, the views (polar plot), error and seam movement against the view count,
planned against random, self-correction on and off, the camera offset by view count, each
pen contact before and after, the hand sheet, and the index of all tests.

### 2026-12-02: the view study: how it is run and recorded, and the first numbers (base plate + SP3)

**The questions (the user's).** (1) How many views does the multi-view need: from 2 up to 8,
looking for the elbow. (2) At that number: the planner's views (chosen for what they see of
the seam) against random views. SP3 on the base plate first, then S3 on R2. Every test must
be kept, for the tables and figures.

**How the view count is searched.** Not by moving the robot once per count. One capture with
many views (8 planned asked for, 8 random on top) holds every view; any subset is refined
offline exactly as if only those views had been taken (`scripts/multiview_view_study.py`).
Every subset is replayed from the ONE-VIEW poses (`--prior-assembly`), also when the capture
was taken after a correction had been applied; without that, one view would start from the
answer.

**What the study prints.** Per view count and policy: the distance of the result from the
result of all views (no truth in it), and the error at the truth points (the pen's contacts,
and the ruler and angle readings when the hand sheet is filled). Then a suggested view count:
the smallest one from which the result stays within 0.5 mm (`--elbow-mm`) of the all-views
result with every subset accepted. The count that uses all views of the capture is the
reference itself and is never the answer. At the suggested count: planned against random.

**How a test is kept.** `scripts/run_view_study.sh <name>` runs one configuration (it asks
before each robot motion) and `scripts/experiment_record.py` writes
`experiments/<time>_<name>/`: the cell's state (pen TCP, table plane, TCP check, hand-eye
record and its sha1, git commit, the nodes' parameters), the one-view poses, each stage's
result files and the service's answer, the capture by reference, the marks record and hand
sheet, the study's table and JSON; one line per test in `experiments/index.csv`.

**First numbers** (`experiments/20261202-140328_sp3_on_base_first_test`: the 4-view capture
134426, four pen contacts of the marking run of 13:48, pen TCP (1.10, 0.05, 182.40) mm
checked to 0.03 mm sideways the same day):

| pose | contacts, median distance from the registered surfaces | worst |
|---|---|---|
| saved, one view | 1.62 mm | 2.71 mm |
| 4 views, camera self-correction on | **0.31 mm** | 1.55 mm |
| 4 views, self-correction off | 1.98 mm | 2.36 mm |

| planned views used | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| contacts, median (self-correction on) | 1.87 | 1.87 | 0.32 | 0.31 mm |
| distance to the 4-view result | 5.33 | 6.02 | 0.94 | 0 mm |

Three random ones of the four views: 0.27 mm (0.17 to 0.35 over the four choices).

**Reading, with its limits.**
- The multi-view takes the contact error from 1.62 mm to 0.31 mm on this assembly.
- With the camera self-correction off it is 1.98 mm: the first evidence from contacts made
  with a checked pen that the self-correction is right (the open question since 2026-11-27).
- One or two views are no better than the save; the third makes the difference here.
- Limits: four contacts, one assembly, one placement; the marks were made in tack mode, not
  dot mode, and no hand sheet; the pen's length is the pendant's. A capture of four views
  cannot show where the result settles: its fourth view is the reference. That is what the
  large capture is for.
- The marking run of 13:48 was the first motion through the changed executor
  (`motion.py`, 2026-11-30): four contacts seen at 1.53–1.67 N, none late.

### 2026-12-02: the multi-view refused a good correction for 0.27°; its angle limit goes from 5° to 10°

**What happened.** First test of single-view against multi-view on the printed parts (base
plate and SP3). After the save, `welding_points` found no seam: the two saved parts were
5.4 mm inside each other at one end of the joint and 13.9 mm apart at the other. The
multi-view then kept both parts as saved, and the seams stayed at zero.

**The numbers (capture 20261202-132743, four views).**

| | base plate | SP3 |
|---|---|---|
| ICP at the save, from the tracker's pose | 3.4 mm / 2.60°, fitness 0.47, rmse 2.13 mm | 11.6 mm / 5.66°, fitness 0.42, rmse 4.18 mm |
| multi-view correction beyond the camera's 3.50 mm | 6.45 mm / 0.54° | 4.99 mm / **5.27°** |
| multi-view fit | fitness 0.49, rmse 0.86 mm | fitness 0.88, rmse 0.86 mm, the views agree to 0.32 mm |
| verdict | kept as saved, because SP3 was | **refused: 5.27° over the 5° limit** |

With the correction, SP3 rests on the base with a gap of 0.0 to 0.7 mm and no overlap.
Camera offset d = (0.29, 2.47, −2.46) mm; 3.50 mm of each part's correction is that offset at
the scan pose, not a limit.

**Reading.** The one-view save left SP3 tilted by about 5°: its own ICP had to turn the
tracker's pose by 5.66° and still ended at 4.18 mm rmse. The multi-view saw the part from
four sides, fitted it to 0.86 mm and stood it on the plate. That is the case the refinement
exists for, and a limit on the size of the correction turned it away. The translation limit
was not the cause (it is 10 mm; 4.99 mm was asked).

**Changed (the user's decision).** `mv_max_correction_deg` 5 → 10 (`multiview_service.py`,
`RefineConfig`). Its history: 3° until 2026-10-02, 4° until 2026-10-15, 5° until today,
each time raised because a real correction was refused. What still judges a correction: the
fit (fitness, rmse), overlap of the parts, the spread between views, and the rule that
touching parts are refined together or not at all.

**Checked.** The capture replayed offline with the new limit: both parts accepted, overlap
0.00 mm, gap 0.0–0.7 mm. Nothing was written by the replay.

**For the thesis.** One assembly, one run: single view: no seam found, parts 5 mm inside
each other; four views: a joint within the ISO 5817 fit-up limit (0.7 mm of 1.2 mm).

### 2026-11-30: the marking node had the touch-off's fault; the shared executor now reads the robot directly

**Why looked at.** The view study starts tomorrow and its truth points are the marking
node's contacts. That node moves through `admittance_control/motion.py`
(`TrajectoryExecutor`, also used by the multi-view capture), which was the pattern the table
touch-off had been built on.

**Found, by reading it.**
- Joints and force came from the driver's 500 Hz topics into a Python node: the same 140
  messages a second and up to 120 ms of age measured for the touch-off this afternoon.
- A descent runs at 20 mm/s until 6 mm before the registered point and at 2 mm/s after it.
  A surface met EARLY (a registration that is off, which is what the study measures) is met
  at 20 mm/s: 100 ms of age is 2 mm of pressing into a part, and a recorded contact that
  much too deep.
- A force first seen above the 8 N abort limit was "cancelled", not "contact"; the marking
  step then returned at once, with no retract: the pen would have stayed on the part.

**Changed.**
- `motion.py`: when the robot answers on `rtde_ip` AND its joints are the ones on
  /joint_states (so a simulation is never mixed with the real arm), joints and force are
  read from the controller (the force turned into the TCP frame, as the topic has it) and
  the two subscriptions are dropped. A force over the touch threshold in a watched move is a
  contact whatever its size, marked "SEEN LATE" above the abort force. A move that is not
  `away` is cancelled when the force is older than `max_force_age_s` (0.05 s); a setup with
  no force topic at all is left alone.
- `tack_marking_node.py`: a descent that stops without a contact is retracted from where the
  arm is before the step fails (nothing recorded, the step can be run again); a contact seen
  late is recorded with `seen_late: true`.
- `multiview_view_study.py` and `hand_check.py` leave such contacts out of the truth points.

**Checked.** Three new executor tests against a stand-in arm (a force that jumps to 10.3 N in
a watched move comes back as a contact marked late; the same force stops a move that is not
watching and does not stop a move away; a force topic that falls silent cancels a move
toward a surface after 50 ms, not a move away, and not a setup that never had one); the ten
older ones pass. The changed marking node, started beside the running system in dry-run
mode, printed "joints and force are read from the robot over RTDE". **Not yet run with
motion**: the first tack tomorrow is done with a hand at the stop.

### 2026-11-30: decided: the pen's length stays the pendant's for now

The user's decision. The sideways TCP is set by the iterated table check (0.07 mm); the
length is the value of the pendant's four-point calibration (Z 183.93 mm). Known and
accepted: the length is not checked independently; it does not move a dot (a descent runs
along the pen), it does move the recorded contact heights, the table plane and the
camera-against-touch offset by the same amount. Ways to check it later are in `todo.md`
(calipers to the flange face; a measured block).

### 2026-11-30: the pen's length from the depth camera: the measurement exists, and why it is not typed in

**The idea (the user's).** Put the camera a known distance from the table by its own depth,
touch the table with the pen, and take the pen's length from the difference. Can the D435's
depth not be trusted?

**It is the depth series read the other way round.** `tare_touch.py` already puts the camera
a robot-known distance from a touched point and reads the depth there:

| distance | camera minus robot |
|---|---|
| 300 mm | −1.57 mm |
| 400 mm | −1.09 mm |
| 500 mm | −0.48 mm |
| 600 mm | −1.71 mm |

Mean −1.21 mm, spread between distances 0.55 mm. If the camera were exactly right, the pen
(the one of this morning, TCP Z 185.89 mm) would be 1.2 mm shorter than its TCP.

**How far the camera can be trusted for this.**
- Its own reading moves by 0.5–1.2 mm from one distance to the next over the same touched
  point (the four numbers above).
- The camera's place on the flange along the view is known to 0.2–0.35 mm (hand-eye:
  jackknife 0.20 mm, split halves 0.35 mm), and that sits in the same number.
- The depth scale is good to 0.1 % (0.3–0.6 mm at these distances).

Together about ±0.6 mm on a length error of about 1.2 mm: the camera can say the pen is
probably too long in the TCP by 0.5–2 mm, not by how much to a tenth.

**Why it is not typed into the pendant.** The pen is the reference the camera is judged by
(README §14: measure a link against something that does not depend on it). A pen whose
length was set from the camera agrees with the camera along the view by construction: its
contacts could then no longer show a camera error in that direction, which is the open
question about the multi-view correction (−3.0 mm along the view). The number is kept as
what it is: the offset between camera and pen along the view, 1.2 ± 0.6 mm.

**Changed.** `tare_touch.py --depth` now ends with all readings of the touch and this second
reading of them ("if the camera were exactly right, the pen tip would be ... shorter").

### 2026-11-30: decided: the TCP is set by iterating the table TCP check; no reference cube for now

**Decision (the user's).** The reference cube is not built. The pen's TCP is set by running
the touch-off's TCP check on the table a couple of times, typing the printed correction into
the pendant each time. Reason: it reached 0.07 mm sideways today with no extra hardware.

**The procedure, as it is now.**
1. New pen or tip, or after a hard contact: the pendant's 4-point TCP, as a start.
2. `table_touchoff.py mode:=tcp_check`: four vertical touches at four rolls, four tilted 30°
   toward four directions, on one spot of the touched table. It prints the TCP in use and the
   X, Y, Z to type into the pendant (the sideways error added, Z unchanged).
3. Type them in, run again. Stop under 0.1 mm sideways (the node says OK under 0.3 mm).
4. `~/plan` of the marking node stores the TCP for the other tools; `tack_reachability.py`
   again; restart the tools that read the stored TCP at their start.

**The record of the day.**

| TCP on the pendant (mm) | sideways error |
|---|---|
| (0.44, 1.03, 183.93), set by eye | 1.48 / 1.63 / 1.54 mm (three runs) |
| (1.18, −0.33, 183.93) | 0.31 mm |
| (0.92, −0.49, 183.93) | 0.07 mm |

**What this does not give, so that it is not forgotten.**
- The pen's LENGTH. A dot still lands where it should, because a descent runs along the pen
  until it touches. But the recorded contact (`tip_contact_m`), the table plane and the
  camera-against-touch comparison all carry the length error along the pen. The 1.2 mm
  between camera and touch (depth series) is partly this.
- A fixed reference that would show a pen that slipped in its holder or a table that moved
  (the 1.25 mm of this morning). Until there is one: a line across pen and holder, and the
  table touched at the start of every bench day.
- The cube calculation of the entry below stays valid if it is wanted later.

### 2026-11-30: second TCP correction: 0.07 mm; a reference cube, where it can stand and what must be touched

**The TCP.** A second correction was typed in, (0.92, −0.49, 183.93) mm, and the check then
read (+0.07, −0.01) mm sideways, fit 0.06 mm, 8 touches. Sequence of the day: 1.5 mm (set by
eye) → 0.31 mm → 0.07 mm. I had advised stopping at 0.31 mm as "the method's floor with this
tip"; the second step shows the floor is below 0.1 mm. The check repeats better than I
credited it with.

**The cube (the user's plan: a printed 50 mm cube, fixed rigidly, as a reference for the TCP).**
Calculated before anything is built (`cube_study.py` in the session's scratch, not kept):

*Its position does not have to be measured.* The unknowns are the TCP (3), the cube's
position (3) and its rotation (3); every touch of a face gives one equation, and the faces
are tied to each other by the cube's MEASURED size. What the touches must contain:

| touches | result (0.05 mm per touch) |
|---|---|
| top at 4 rolls + each of the 4 sides twice at 45° (12) | not determined: sideways TCP and cube position trade off |
| top at 4 rolls + top tilted 30° toward 4 directions + 4 sides twice at 45° (16) | TCP to 0.08 mm sideways, 0.02 mm in length; cube position to 0.12 mm |
| top at 4 rolls + 4 sides twice at 30° and at 55° (20) | TCP to 0.09 / 0.16 mm sideways, 0.02 mm in length |
| any plan with only two opposite sides, or one side | not determined |
| the 12 touches with the cube's size NOT known | not determined |

So: all four sides, more than one tilt, and the size measured. The length, which the table
cannot give, comes out ten times better than the sideways part.

*Where it can stand.* The 16 touches checked with the cell's own IK and collision model
(cube on the table, top 50 mm above it, pen 10 mm before each contact, 2 mm clearance):

| distance of the cube from the robot's base axis | cube square to the robot | cube turned 45° |
|---|---|---|
| 20–25 cm | 8–10 of 12: camera against base and shoulder, the side facing the robot unreachable | |
| 30–35 cm | 13–14 of 16: the side facing the robot unreachable | 12–14 of 16 |
| 40 cm | 14 of 16 (flange against the upper arm) | 16 of 16 |
| 45–55 cm | 16 of 16 | 16 of 16 |

"On the side of the robot base" does not work: the pen cannot reach the side that looks at
the robot, and all four are needed. 45–50 cm out, a corner pointing at the robot.

*Not with the flange.* Taking the pen and camera mount off to touch the cube with the flange
would end the hand-eye calibration (the camera is on that mount), and a flat flange on a
flat face is a poor probe: it is not known which edge touches.

*The tip.* A flat-ended tip touches a side face with its edge; on the cube that goes into the
length. A fresh tip before the cube is used.

### 2026-11-30: TCP check of the new pen: the hand-set TCP is 1.5 mm off sideways; the "touch in the air" is the camera

**Three runs on the hand-calibrated TCP (0.44, 1.03, 183.93) mm.**

| run | orientations used | error in the pen frame (mm) | sideways | along the pen | fit |
|---|---|---|---|---|---|
| 1 (tilts 0, 30) | 8 | (+0.62, −1.34, −2.90) | 1.48 mm | −2.90 | 0.03 mm |
| 2 (tilts 0, 30, 45) | 11 (one left out) | (+0.76, −1.44, −2.00) | 1.63 mm | −2.00 | 0.09 mm |
| 3 (tilts 0, 30, 45) | 10 | (+0.84, −1.30, −2.24) | 1.54 mm | −2.24 | 0.10 mm |

**Sideways.** The three runs agree to 0.1 mm: the real tip is (+0.74, −1.36) mm from the TCP
the pendant's four-point method gave. Corrected TCP: **X 1.18, Y −0.33, Z 183.93 mm**. (The
old pen's was (0.71, −0.41): the holder is the same, the hand calibration was off in Y.)

**Along the pen: bluntness, not length.** The contact heights rise with tilt: 0.39 mm at 30°
and about 0.55 mm at 45° above the vertical touches. A pen that is too short by L would rise
by L(1 − cos tilt): 2.9 mm fits 30° and then predicts 0.85 mm at 45°. A tip with a flat end
of half-width a rises by a·sin tilt (its edge touches first): a = 0.78 mm fits 30° and
predicts 0.55 mm at 45°, which is what the runs with 45° show (their "−2.0" is the same
0.39 and 0.55 mm pushed through the length formula). The same reading of the old pen on
2026-11-27 gives a ≈ 0.3 mm. So the pen was not 0.65 mm "short" then, and the presses of
17–19 N flattened its tip from about 0.6 mm to about 1.6 mm across. The along-pen number is
not applied to the TCP.

**The touch that stops in the air.** At 45° toward azimuth 180 the contact came 10.6 mm
above the table (2026-11-27: 8.2 mm, twice), and in run 3 the slow touch then found nothing.
With the tool model placed at that orientation, the camera's box (camera, L-shaped plug,
5 mm margin) is 3 mm below the table plane when the pen tip is on it; at every 30°
orientation the nearest part other than the pen is 25 mm clear. The camera's plug end
reaches the table first. That closes the open point of 2026-11-27, and it means the camera
has been pushed against the table at about 1.5 N several times.

**Changed.**
- The check skips an orientation at which a tool part other than the pen would be within
  `check_clearance_m` (3 mm) of the table at the pen's contact, and says which part
  (`tool_model.lowest_part_mm`, with a test on the cell's tool; the dry run lists the skips).
  Dry run at the bench: 45° / az 180 is skipped, the other eleven stay.
- The TCP in use is read at the start, with the pen down and at rest. Run 3 read it at the
  end as (0.44, 1.12, 183.94); the robot's is (0.44, 1.03, 183.93).

**After the correction (17:30, TCP on the pendant (1.18, −0.33, 183.93) mm, tilts 0 and 30°, 8 touches):** error
(−0.26, −0.16, −2.58) mm, sideways 0.31 mm, fit 0.06 mm. From 1.5 mm to 0.3 mm in one step. The
rest is at the method's floor with this tip: the 30°-only run before the correction had given
an X error 0.2 mm smaller than the runs with 45°, and the flat tip is 1.6 mm across. Left as it is.

**Next.** Type the corrected TCP into the pendant, run the check again (sideways should be
under 0.3 mm), `~/plan` to store it, `tack_reachability.py`. The table plane does not need
re-touching for a sideways change (1.5 mm across a 2° tilt is 0.05 mm). A fresh pen tip
would make the dots 0.6 mm instead of 1.6 mm wide; it needs the same sequence.

### 2026-11-30: computing the TCP from touches: what exists, and a wrong sign in its advice

**The question (the user's).** Can a script compute the TCP by touching one point from about
ten angles, on the robot's own base or on the robot itself, with the robot model as ground
truth?

**Answer.**
- The method needs no known point. For touches of ONE point or ONE plane from several
  orientations, the only inputs are the flange poses, which come from the joints through the
  calibrated chain. The tip offset and the point (or plane) are solved together. The robot's
  kinematics is the ground truth in that sense, and it already is for everything in this
  cell.
- The robot's body is not: its meshes are drawn shapes, not measured surfaces, and where the
  base housing lies against the kinematic origin is not calibrated. Touching the base or
  the arm itself adds a collision risk and removes nothing from the unknowns.
- The cell already has this: `table_touchoff.py mode:=tcp_check` touches one spot of the
  table at four rolls and at tilts toward four azimuths (`check_tilts_deg:="[0.0, 30.0,
  45.0]"` gives twelve orientations) and solves the TCP error by least squares
  (`table_probe.solve_tcp_error`). Sideways it is good to about 0.1 mm (fits of 0.03–0.06 mm).
  Along the pen a plane shows the error only through (1 − cos tilt), 0.29 at 45°, and with a
  rounded tip the touches find the centre of the tip's ball, not the point a vertical pen
  writes with.

**Found.** The check's printed advice said to correct the pendant's TCP "by minus" the
lateral error. The solver's own definition, and its test, say the real tip is the TCP in use
PLUS the error: following the advice would have doubled it. No correction was ever applied
from it (the lateral error stayed under the 1 mm it asked for).

**Changed.** `table_probe.corrected_tcp` and a test that goes the whole way (touches made
with a TCP wrong by (1.2, −0.7, 0.5) mm return exactly the real tip). The check now reads the
TCP in use from the robot and prints the X, Y, Z to type into the pendant (lateral part
corrected), and stores both that and the full correction in `tcp_check.json`.

### 2026-11-30: the changed touch-off runs; new pen TCP; the table reads 1.25 mm higher than on 2026-11-27

**The pen.** The presses of 17–19 N changed the pen tip. The TCP was calibrated again on
the pendant: (0.44, 1.03, 183.93) mm from the flange, against (0.71, −0.41, 185.89) mm
before, 2.45 mm apart. Stored in `notebooks/active_tcp.json` at 16:51 by the marking node's
`~/plan`, the only program that writes it.

**The touch-off, first run with motion since the change (16:54).**

| | 2026-11-30 before the change | after |
|---|---|---|
| fast touches, force when seen | 5.03, 2.08 N, then cancelled at 10.3 N | 1.51–1.72 N (seven) |
| slow touches | 1.55 N, then cancelled at 9.3 N | 1.51–1.58 N (seven) |
| result | pen left on the table at 17–19 N | plane written, pen back at the start |

Plane: z = −100.24 mm at the centroid (−0.5187, 0.1524), tilt 2.05°, fit 0.17 mm over seven
touches (hexagon of 10 cm, one touch per spot).

**Against the plane of 2026-11-27** (kept as `notebooks/table_plane_2026-11-27.json`):

| | |
|---|---|
| today's seven touches minus the old plane | +1.18 to +1.46 mm at the six vertices, +0.88 at the centre; mean +1.25 mm |
| angle between the two planes | 0.04° |
| the RTDE touch of 16:18 (old pen, old TCP, before any hard press) minus today's plane | −0.45 mm, where today's own centre touch is −0.36 mm |

**Reading.**
- The table reads 1.25 mm higher than on 2026-11-27, by the same amount everywhere and
  with the same tilt.
- It already did so at 16:18, with the old pen and the same TCP numbers as on 2026-11-27,
  before the pen was pressed. The new pen and its new TCP then read the same table again
  to 0.1 mm. So today's two pen states agree with each other, and both disagree with
  2026-11-27 by 1.25 mm.
- What changed between 2026-11-27 and today is therefore either the pen in its holder
  (about 1.25 mm longer by 2026-11-30 16:18, with the TCP numbers unchanged) or the height
  of the table against the robot. The TCP check of 2026-11-27 had the pen 0.65 mm (45° run)
  to 1.36 mm (30° run) shorter than its TCP, which is the same direction and size.
- **Withdrawn:** the entry below says the difference is "local to that spot", because the
  first vertex of the failed run read −97.16 mm against −97.19 mm on 2026-11-27. That run's
  position was never written down; the two numbers agreeing was taken for the same point
  without knowing that it was. The whole plane has moved.

**Consequences.**
- `table_plane.json` and the TCP are a pair: both are from today, use them together. The
  marking uses the plane file directly (`table_z_m` is null in `config/marking.json`).
- The depth series stands: its touch (16:18) lies on today's plane to 0.1 mm of the
  neighbouring touch, so "the camera reads about 1.2 mm short" is against today's table.
  The "about 2 mm above the pen's plane" of 2026-11-27 was against a plane 1.25 mm lower.
- The reach report (`tack_reach.json`) is still the one solved with the old tip: the
  marking node refuses it until `tack_reachability.py` is run again.
- Not done yet: the TCP check of the new pen (`mode:=tcp_check`), which says how far the
  new TCP is from the real tip along the pen.

### 2026-11-30: the table touch-off left the pen pressed on the table; cause found, node changed

**What happened.** After the depth series the table touch-off (`scripts/table_touchoff.py`,
over the UR ROS driver) was run to re-measure the table. It failed with "fewer than 3
touches", and the robot's log showed "Velocity 44.55 required in joint 1 to go from
−2.216863 to −2.127756 within 0.002 seconds is exceeding the joint velocity limits.
Ignoring commands until a valid command is received". The pen was left standing on the
table: read from the robot at 16:34:50, 18.7 N upward with the tip 3.4 mm below the plane
of 2026-11-27; in a second run at 16:41, 17.4 N and 2.4 mm below, the arm at rest.

**The run's own log.**

| step | 2026-11-27 | 2026-11-30 |
|---|---|---|
| fast touch (4 mm/s), force when the contact was seen | 1.53–1.91 N | 5.03 N, 2.08 N, then "cancelled (force 10.3 N)" |
| slow touch (1 mm/s) | 1.50–1.68 N | 1.55 N, then "cancelled (force 9.3 N)" |
| moves after that | | "spot 3 move: cancelled (13.5 N)", "return to start: cancelled (12.4 N)" |

**Cause 1: the node saw the force late.** The driver publishes joints, force and TCP pose at
500 Hz each. A listener built like the node (the same three subscriptions, the same
executor), run beside it for 6 s: 140 of the 500 messages a second handled per topic, the
newest force 9 ms old in the median, 93 ms at the 99th percentile, 122 ms at worst. In
100 ms a 4 mm/s descent travels 0.4 mm into a rigid pen on a rigid table. The same day the
RTDE touch (`tare_touch.py`, the robot's state read directly) saw its contacts at
1.56–1.61 N.

**Cause 2: a contact seen late was treated as an abort, and the abort did not lift the pen.**
- The abort test (8 N) came before the contact test (1.5 N): a force first seen at 10 N was
  "cancelled", not "contact", and only a contact was followed by a release.
- After a cancelled fast descent the retract was planned from the HOVER joints, not from
  where the arm was. Its first point asked the robot to be 5° away at once; the robot
  refused it (the velocity message) and stayed down.
- The run then went on to the next spot: sideways moves with the pen on the table, each
  cancelled by the force.

**Changed in `scripts/table_touchoff.py`.**
1. Force, tip and joints are read from the controller over RTDE (reading only, beside the
   driver; `rtde_ip`, '' = the topics as before). The node no longer subscribes to the three
   500 Hz topics when RTDE is connected.
2. A move toward the table stops when the force reading is older than `max_force_age_s`
   (0.05 s).
3. A force over the contact threshold during a descent is a contact whatever its size; one
   first seen over the abort force is marked late, released at once, not recorded, and ends
   the run.
4. After any descent that ends otherwise than in free air the pen is lifted from the arm's
   present joints, then retracted, and both moves are in the log. A run that met such a stop
   makes no further moves ("RUN STOPPED"). The same in the TCP-check mode, along the pen.
5. Every trajectory starts at the arm's present joints: if its first point is elsewhere
   (within the 20° that was always allowed), the present joints are put in front and the way
   there is timed like any other step.

**Checked.** `test/test_table_touchoff_node.py` (4 tests, rclpy, isolated domain, moves
scripted): a descent cancelled by force is followed by lift and retract from the arm's own
joints and nothing else; a late contact in the fast or the slow touch is released, not
recorded, and ends the run; a good run still touches seven spots, writes the plane and
returns; a chain that starts 5° away gets the arm's joints in front, one 29° away is still
refused. The changed node was started beside the running one in dry-run mode: it connects
over RTDE and plans seven reachable spots; its TCP agrees with the driver's topic to
0.05 mm. **Not yet run with motion on the robot.**

**Left to do before trusting any touch again.** The pen stood at 17–19 N at least twice. It
may have moved in its holder: TCP check first, then the table.

### 2026-11-30: the depth check at four distances: an offset, not a depth error

| distance to the touched point | camera reads | camera minus robot | |
|---|---|---|---|
| 300.0 mm | 298.43 mm | −1.57 mm | −0.52 % |
| 400.0 mm | 398.89 mm | −1.09 mm | −0.27 % |
| 500.0 mm | 499.51 mm | −0.48 mm | −0.10 % |
| 600.0 mm | 598.28 mm | −1.71 mm | −0.29 % |

All four from the one touch of 16:18, the camera moved along the table's normal
(`--go --reuse-touch --distance`), each placed within 0.02 mm and 0.001°.

**Reading.**
- The camera reads short at every distance, 1.2 mm on average, and the difference does not
  grow with distance: 1.6 mm at 0.3 m and 1.7 mm at 0.6 m. A depth error of the kind a Tare
  corrects grows with the square of the distance; fitted to these four it leaves 0.69 mm
  rms and predicts 0.4 mm at 0.3 m, where 1.6 mm was measured. One constant offset leaves
  0.48 mm rms.
- So what is there is an offset between the camera and the robot's side of about 1.2 mm
  along the view, not a depth-scale error. The board (camera only) had already put the
  scale at −0.09 %. **No Tare.**
- The pen being 0.65 mm shorter than its TCP (2026-11-27) accounts for half of it, with the
  right sign; the rest, about 0.5 mm, is inside the hand-eye's own uncertainty along the
  view. It is the same direction as the −3.0 mm the multi-view self-correction takes out
  along the view, and explains about a third of it on a bare table.
- The scatter between distances (±0.5 mm) is what the table's flatness under the camera's
  patch (10 cm wide at 0.3 m, 20 cm at 0.6 m; the plane fit of 2026-11-27 left 0.27 mm) and
  the camera's 1 mm depth steps allow.
- The earlier entry's "right to 0.1 %" came from the 0.5 m point alone, which is the
  smallest of the four. Corrected here.

**The 1.3 mm at the centre spot, looked at again.** The first vertex of the touch-off's
hexagon read z = −97.16 mm today against −97.19 mm on 2026-11-27. So neither the pen nor the
table had moved as a whole by the time of that touch. The difference at the centre (−100.11
today, 3.3 mm beside the −101.42 of 2026-11-27) is local to that spot, which on 2026-11-27
was already 0.6 mm below the plane through the six vertices. Not explained.
**Withdrawn the same day:** the whole plane reads 1.25 mm higher; see the entry of the changed
touch-off, above.

### 2026-11-30: the camera reads the touched table 0.48 mm short at 0.500 m: no Tare

**The run** (`helper/calibration/tare_touch.py --go`, then `--depth`; first run of the tool on
the robot, 16:18).

| | |
|---|---|
| fast touch | contact at 1.56 N after 46.2 mm |
| three slow touches | z = −100.105 / −100.106 / −100.126 mm at 1.61 / 1.57 / 1.57 N: within 0.020 mm |
| force noise at rest | 0.35 N |
| camera placed | 499.998 mm from the touched point along its axis, 0.001° from square, axis 0.02 mm from the point |
| camera's centre depth | 499.51 mm (mean of 60 frames, central 20 %, 99.8 % valid) |
| camera minus robot | **−0.48 mm = −0.10 %** |

**Reading.** Two references that share nothing agree: the measured board (camera only,
−0.09 %, 2026-11-26) and the pen-touched table (robot, hand-eye, pen; −0.10 %). The depth
scale at the working distance is right to about 0.1 %. A Tare could not improve on that,
because the touched distance itself is only good to 0.5–1 mm. **No Tare was done.**

**An expectation that was wrong.** The entry below expected the camera to read about 2 mm
short here, from the 2026-11-27 comparison of the camera's table with the pen's plane (one
view from home, the whole patch against a fitted plane). Looking straight down at the
touched point itself, the difference is 0.48 mm. The 2 mm was not a property of the depth
at the image centre.

**Found beside it: the pen touches this spot 1.3 mm higher than on 2026-11-27.** The plane
run of that day touched 3.3 mm from today's point at z = −101.42 and −101.41 mm; today
−100.11 mm. The TCP on the robot is the same to 0.00 mm, the method is the same (1 mm/s,
1.5 N). So either something lies on the table there now, or the table or the pen has moved
in its holder since. It does not touch the depth result (the camera looks at the same
surface the pen touched, whatever it is). (The whole plane reads 1.25 mm higher: see the entry of the changed
touch-off, above.)

**Corrected in the tool after the run.** The camera stores depth in whole millimetres, so
the median first printed (499.50) could only be a whole or half millimetre. The reading is
now the mean of the samples within 5 mm of the median (499.51 on a second reading with the
arm untouched). A harmless numpy warning for pixels without depth is silenced.

**Still open.** The same check at 0.30 / 0.40 / 0.60 m from the same touched point
(`--go --reuse-touch --distance`), for the depth error against distance.

### 2026-11-30: a touched distance for the depth check and the Tare (tool prepared, not yet run)

**Why.** The user wants to redo the Tare against a distance the robot has touched, not one
measured by hand. The records say the hand-measured Tare of 2026-10-02 (1.1 % wrong) was
replaced the same day by one against a distance computed from the robot
(`scripts/tare_distance.py`, README §16), and that the depth was within −0.09 % of the
measured board on 2026-11-26. The new tool removes the computed step: the point the distance
is measured to is touched in the same run.

**The tool.** `helper/calibration/tare_touch.py` (geometry and touch sequence in
`admittance_control/tare_touch.py`), over RTDE:

1. the pen touches the table straight below it: fast descent (4 mm/s), release, three slow
   descents (1 mm/s), contact at 1.5 N over the force at rest, two samples in a row;
2. the camera's depth origin (the left infrared imager, reached from the hand-eye file
   through the camera's own infrared-to-colour values, 0.18 mm along the view) is put
   0.500 m from the touched point on the table's normal, looking along it. The image centre
   then sees the touched point, so the distance is 0.500 m whatever the table's tilt; the
   normal (2.01° from the robot's vertical, `table_plane.json`) only makes the camera square;
3. the distance is recomputed from where the arm really stopped and written to
   `notebooks/tare_touch.json`;
4. `--depth` reads the camera's centre depth (median of 60 frames, central 20 %) against
   it, before and after a Tare; `--go --reuse-touch --distance d` repeats it at another
   distance from the same touched point.

**Checked without moving the robot.**
- 11 tests: the camera ends 500.000 mm from the touched point, square to a table tilted 2°;
  with the robot's vertical as normal the centre distance is still 500.000 mm; the touch
  sequence on a simulated rigid table reports it 0.08 mm deep (1.5 N on 20 N/mm), never
  presses over 3 N, ignores a one-sample force spike and a steady force offset, gives up at
  the travel limit, and refuses a surface that gives way between touches.
- Dry run on the robot (reading only): the TCP read through the joints is 0.00 mm from the
  one stored on 2026-11-27, pen 0.4° from straight down, table 47 mm below it; the camera
  pose needs the flange 322 mm up and 94 mm sideways, largest joint change 45°.
- The camera reading was tried at that pose: 6 % valid depth (the camera is 0.18 m from the
  table, under its minimum distance), which the tool now refuses to call a reading.

**Found while writing it.** ur_rtde runs a speed command in a thread on the controller that
keeps commanding the speed when the PC falls silent (read from the script inside the
library, version 1.6.3). A descent with it therefore needs the controller's own watchdog:
it is set before the first descent and every loop feeds it; no command for 0.1 s halts the
robot's program.

**How good the distance is.** The touch repeats to hundredths of a mm. What remains is the
pen tip against the robot's TCP (0.65 mm short on 2026-11-27, `--tip-short-mm`) and the
hand-eye along the camera axis (0.2–0.4 mm). Together about 0.5–1 mm, 0.1–0.2 % at 0.5 m.

**What to expect, and the caution.** On 2026-11-27 the camera saw the touched table about
2 mm above the pen's plane. If `--depth` shows the camera reading about 2 mm short at
0.5 m, that is this known difference and not new. The board says the depth itself is right
to 0.09 %, so most of the 2 mm is on the robot's side (pen length, hand-eye). A Tare against
the touched distance would move it into the depth, and a Tare's correction grows with the
square of the distance (the stereo relation of README §16): for a 2 mm offset, right at
0.5 m, still 1.3 mm short at 0.3 m and 0.9 mm too far at 0.6 m. The series at 0.30 / 0.40 / 0.50 / 0.60 m decides: the same
millimetres at every distance mean an offset (no Tare; the hand-eye's or the pen's to fix),
millimetres that grow with distance mean depth (Tare).

### 2026-11-27: what a pen contact cannot see, and the ruler and angle gauge that close it

**The gap (the user's point).** A tack descent stops on the first surface it meets. If the
wall is nearer than registered the pen hits it early and the error is measured. If it lands
on the plate, the contact gives the plate's height and, for the wall, only "not nearer than
registered". A part that stands farther away is not seen by that dot, and a standing part's
lean is seen by no dot at all, because every dot is at the root, the pivot of a lean.

**The measurement that closes it.** At every dot: which part the dot is on, and the distance
from the dot's centre to the seam root along that surface, square to the seam. The dot is
then a real point on one part and the root beside it a real point on both. An angle gauge,
zeroed on one part and laid on the other, gives the joint's open angle and so the lean.
Where to measure: `notes/hand_measurement_guide.md`.

**What the dots determine.**

| quantity | from the dots and the ruler | needs |
|---|---|---|
| plate height and tilt | yes | dots spread over the plate |
| standing part's sideways shift | yes, both directions | dots on two walls that are square to each other |
| turn about the vertical | yes | two dots on one straight wall, far apart; a dot in the middle of each wall does not give it |
| lean of the standing part | no | the angle gauge, on two sides square to each other |
| spin of a round tube | no | nothing: it does not move the seam |

Resolution: with readings good to 0.5 mm, eight dots 15 mm either side of a 40 mm post give
the turn to ±0.7°; the same dots 50 mm apart would give ±0.2°.

**The floor.** The dot is where the pen tip was, the record holds where the TCP was. The pen
tip's own error (0.6–1.1 mm to the side on 2026-11-27) is in every one of these numbers.

**A mistake avoided.** The first formulation took "the distance from the dot to the other
part" from the part's solid. For a dot on the plate UNDER the registered post (the very case
of a wall that is farther away) the nearest face of the solid is the post's bottom, and a
3 mm error came out as 1.5 mm. The measurement is now defined at the seam root, against the
two surfaces that meet there.

**Built.** `admittance_control/hand_check.py`, `scripts/hand_sheet.py` (`make` writes the
empty sheet beside the marks record, without any predicted number; `report` prints the
errors and, per part, shift, turn and tilt with a ±), 9 tests. The view study uses a filled
sheet by itself.

**A mistake made and found the same day.** The view study was reported as using a filled
sheet although it had never been run with one: only `hand_sheet.py report` had been. Run
with one, it crashed. Its results table had taken the variable name of the sheet's rows, so
the hand measurements were gone before the first score. The scoring is now one function
(`truth_scorer`) with a test, and the script was run end to end on an old capture with
made-up readings (8 distances, 3 angles). Rule kept from it: a tool counts as working when
it has been run on the input it was built for, not when its parts pass their tests.

**One view against many (the user's comparison).** The view study now prints, before
anything else, the SAVED pose scored on the same truth points: the pose the capture started
from, which is the tracker's pose refined by ICP on five clouds from the one scan pose. The
line "all views" below it is the multi-view result. The difference between the two lines is
what the multi-view gained, measured against the ruler and not against itself. The angle
gauge's readings are compared with the joint angle of both poses in the same lines.

### 2026-11-27: the depth image away from its centre

**The question.** The Tare sets the depth scale with a target at the image centre. How does
the depth behave toward the edges?

**Evidence.** No new capture was needed: the 47 still board views of 2026-11-26 hold the
depth image and the board's true distance (its corners in the left infrared image). 34 views
within 0.6 m, 14 542 points, by position in the image:

| distance from the image centre (0 centre, 1 corner) | depth minus board, at 0.40 m | view-to-view sd | points / views |
|---|---|---|---|
| 0.00–0.25 | −0.41 mm | 0.54 mm | 6119 / 31 |
| 0.25–0.50 | −0.28 mm | 0.59 mm | 7553 / 33 |
| 0.50–0.75 | +0.23 mm | 0.64 mm | 870 / 13 |
| beyond 0.75 | no data | | |

**What it means.** From the centre to three quarters of the way out the depth changes by
0.6 mm at 0.40 m, the size of the view-to-view scatter: no bowl or dome is shown. The
pipeline uses the depth only where the colour image is, and the colour image covers the
central 69 % of the depth image in each direction (focal lengths 919 against 633 px), which
ends at 0.69 on this scale. The outer band of the depth image is never used.

**Decided.** No new Tare. The Tare of 2026-10-02 (against a distance computed from the
robot, `scripts/tare_distance.py`) was checked on 2026-11-26 against the measured board,
independently of the robot and the hand-eye: −0.09 %. A Tare writes into the camera and
would put the depth scale back on the robot's chain. Tool:
`camera_calibration/tools/depth_field_check.py`; result
`camera_calibration/d435_022422070965/depth_field_charuco_6x5_b.json`.

### 2026-11-27: the view study is prepared; the 2026-11-03 pen contacts are not a usable truth

**The question.** Before the Phase 9 scans: how much error is lost (1) by taking the views
the planner chooses for the seams against views at random directions, and (2) by the number
of views. First on the 3-D printed, grey-painted parts, whose shape matches their CAD.

**What counts as the measurement.** Hand measurements with a ruler are not read by any
program and no file defines where to measure; the few in `thesis_notes.md` (2026-10-14) were
typed in as evidence. What the pipeline records is the pen's contact: the TCP at the 1.5 N
touch (`tip_contact_m` in `marks_history/tack_marks_<stamp>.json`). The study uses that.

**A pilot on old data.** The three captures of 2026-11-03 (SP3, C1, E2: 4 views each, 43
contacts) were replayed with the new hand-eye, every subset of their views refined again,
and each result scored by how far the contacts lie from the parts' surfaces
(+ outside the registered parts, − inside):

| all 4 views | camera self-correction ON | OFF | the views ask for d (camera frame) |
|---|---|---|---|
| SP3 | +2.38 mm (median 2.75) | +0.18 mm (median 0.74) | (0.9, 2.6, −3.0) mm |
| E2 | +2.53 mm (median 2.28) | −0.46 mm (median 1.96) | (−0.3, 3.0, −3.1) mm |
| C1 | refused in the replay (the saved pose was registered with the old hand-eye) | same | (0.2, 1.8, −3.1) mm |

Read at face value, the self-correction pushes the base plate about 2.5 mm below where the
pen found it. **It cannot be read at face value**, for three reasons found by checking the
contacts themselves:

1. The records were computed with the typed tip, 180.91 mm long. The robot's TCP today is
   185.89 mm (5.08 mm away), and the records do not say which pen was on the robot that day.
2. The contacts stand 12–14 mm above today's touched table (7.5–10.7 mm with today's tip),
   where the top of a 5.5 mm plate should be. Neither tip explains that, so the table of
   that day is not today's plane either.
3. The pen came down almost vertically, so the contacts test the plate's height and little
   else; the upright part is hardly tested.

Recomputing the contacts with today's tip (`--retip`) does not rescue them. The verdict
changes with the assumed pen and with the assembly:

| all 4 views, median distance | recorded tip, ON | recorded tip, OFF | today's tip, ON | today's tip, OFF |
|---|---|---|---|---|
| SP3 | 2.75 mm | 0.74 mm | 0.22 mm | 1.30 mm |
| E2 | 2.28 mm | 1.96 mm | 2.01 mm | 1.30 mm |

And the one other piece of evidence points the other way: on 2026-11-27 the camera saw the
table about 2 mm ABOVE the touched plane, which is what a correction of d_z = −3 mm would
remove. So whether the self-correction is right is open, and it is the first thing the
fresh run has to decide.

**What the pilot does show without any truth.** A result from one view lies 4–7 mm from the
four-view result; from three views still 1.3–2.6 mm. Four views are not yet a settled
answer, and no old capture has more than four.

**Built for the fresh run.**
- `refine_pose` can take random views after the planned ones: `mv_n_random_views` (azimuth
  anywhere, elevation 30–75°, a random roll step, same distance, no seam scoring; reachable
  and at least 10° from every other view). 0 by default: the normal run is unchanged. Every
  view's kind, pick order and gain go into `capture.json`.
- The marks record now names the pen tip its contacts were computed with (`tool`).
- `scripts/multiview_view_study.py <capture> --marks <records>`: refines the planner's first
  K picks, random K-subsets of the random views, and all the planned views with random ones
  added, with the self-correction on and off, and scores each against the contacts and
  against the all-views result.
- Planned offline on the E2 placement with `mv_n_views:=8 mv_n_random_views:=8`: 13 views.
  The planner stops at 5 by itself (a sixth adds nothing to its seam score), and the 8
  random ones follow. Planning took 98 s.

**The run, per assembly (the parts must not be touched between the steps).**
1. TCP check and table touch-off of the day (the truth is only as good as the pen tip).
2. Register, then `refine_pose` with `mv_n_views:=8 mv_n_random_views:=8`.
3. Mark in `stroke_mode:=dot`, twice, with tacks on every side of the joint.
4. Offline: the study script on that capture and those two records.

### 2026-11-27: the TCP check at 45°: one touch stopped in the air, and the pen is 0.65 mm short

**What happened.** The TCP check was repeated with tilts of 45° to pin down the pen's
length. Twice, the tilted touch toward azimuth 180° stopped in the air. The tool reported
"LATERAL TCP ERROR: 6.02 mm sideways, −8.57 mm along the pen".

**Evidence.** That touch reported contact at 1.53 N with the tip 8.15 mm above the plane;
the other seven lie within 0.7 mm of it. The fit was 1.52 mm, where the 30° run had 0.06.

| | sideways | along the pen | fit |
|---|---|---|---|
| 30° run, 8 touches | 0.62 mm | −1.36 mm (weakly observed) | 0.06 mm |
| 45° run, all 8 touches, as reported | 6.02 mm | −8.57 mm | 1.52 mm |
| 45° run without the touch in the air | 1.07 mm | −0.65 mm (observable at 45°) | 0.03 mm |

**Reading.**
- The pen tip is about 0.65 mm shorter than the pendant's TCP, and 0.6–1.1 mm to the side
  (+x in the pen's frame in both runs). That is what a 4-point TCP calibration gives.
- The camera's 2 mm above the touched plane is therefore only a third explained by the
  pen's length. The rest, 1.3 mm, is the size of the hand-eye's own uncertainty.
- The cause of the touch in the air is not known: a descent is a pure translation, so the
  payload cannot change the force; something pulled or touched at that orientation (the
  camera's cable from the overhead profile, or the camera side of the tool reaching
  something).

**Changed.** `table_probe.solve_tcp_error_robust`: when the fit of all touches is worse than
0.5 mm, each touch is left out in turn; if one brings the fit under 0.3 mm, the solution
without it is reported and the touch is named with its height. A TCP that is simply several
millimetres wrong is not taken for one (every touch fits). `notebooks/tcp_check.json` holds
the corrected solution; the run as reported is kept in it and in
`tcp_check_45deg_false_contact_2026-11-27.json`.

### 2026-11-27: the table touched where the parts stand; it does not explain the remaining correction

**What was done.** With the new pen and its TCP read from the robot, `table_touchoff.py`
touched a hexagon of 15 cm radius around (−0.52, 0.18) m, where the parts stand, each of the
seven spots twice; then its TCP check at one spot (four rolls, four tilts of 30°). The plane
of 2026-10-02 is kept as `notebooks/table_plane_2026-10-02.json`.

**Numbers.**

| | plane of 2026-10-02 | plane of 2026-11-27 |
|---|---|---|
| touched around | (−0.14, 0.43) m, 40–50 cm from the parts | (−0.52, 0.18) m, under the parts |
| fit over the touches | 0.2 mm | 0.27 mm over 14 touches; a spot repeats to 0.02 mm |
| tilt | 1.70° | 2.01°; the two planes are 0.62° apart |
| height under the parts | — | 3.6–5.4 mm lower than the old plane there |
| the camera's table surface minus the plane, under the parts (one view from home, new hand-eye) | −0.1 to −3.2 mm | +1.3 to +3.6 mm |

- **The table is not one plane.** Towards the robot the camera's surface rises 5–14 mm above
  today's plane, and the old touches sit 7–9.5 mm above it. A plane is good where it was
  touched; the old one was an extrapolation over 40–50 cm.
- **The camera puts the surface between the two planes**, about 2 mm above today's.
- **TCP check (row 9):** sideways error 0.62 mm (fit 0.06 mm over 8 touches), so the
  pendant's calibration is good sideways. Along the pen it reads −1.36 mm, weakly observed at
  30° of tilt (0.18 mm of data, amplified). The camera agrees in sign and size: a pen tip
  1.4–2 mm shorter than its TCP would put today's plane that much too low. Two weak
  witnesses, not a measurement; a TCP check at 45° of tilt would decide.
- **The multi-view correction does not move with the plane.** Twelve captures replayed with
  the new hand-eye against the old plane, today's, and today's raised by 1.4, 2.5 and 4.0 mm:
  the median correction stays at (0.7 to 0.8, 1.6 to 1.7, −3.0) mm, 3.5 mm, in all five.

**Reading.** The plane was a wrong suspect for the remaining 3.5 mm. The camera chain is
consistent on the engraved board to about 1 mm (54 hand-eye views 79° apart; depth against
the board −0.09 %), so what is left belongs to the parts: their models, or how depth reads
their surfaces. Every capture replayed is of MDF and printed parts with drawn, not
measured, dimensions. That is row 12, and it is the measuring that the Phase 9 metal parts
need anyway.

**Decided.**
- Today's plane stays in use: it is where the parts stand, and it was touched with the pen
  and TCP that will mark, so pen and plane agree by construction.
- A table plane is touched where the work is, never extrapolated.
- `tack_reachability.py` is run again (the table is in its collision model).

### 2026-11-27: first real run of the TCP reading; a gap in its own check

**Seen on the real driver.** The marking node read the robot's TCP at `~/plan`:
(0.71, −0.41, 185.89) mm, the readings 0.02 mm apart, rotation 0.0007°; the driver's pose is
in frame `base`, as assumed; a direct read of the controller gives the same three numbers.
The tip is 5.1 mm from yesterday's (a new pen), and the node stored it.

**The gap.** The reach report on disk dated from 2026-11-03. It named no tip, the node
could not compare, and it planned: PLAN OK, with joint solutions that put the OLD pen's tip
on the tacks. With the new pen the tip would arrive 4.0–4.7 mm early along the pen and
about 1 mm to the side. The descent stops at the touch force, so nothing would have been
hit, but every contact depth of that run would have carried the 4–5 mm, and those depths
are what the registration is judged by.

**Fixed.** A report that names no tip was solved with the typed one of `pen_tool.json`; the
node now compares against that, and refuses beyond 0.3 mm. Checked on the fake cell: today's
situation is refused with both tips and their distance in the message; the same old report
still plans when the robot reports the typed tip; and it plans after the report is solved
again with today's tip (which the new report then records).

**The rule that follows.** After a pen change: set the TCP on the pendant, then run
`tack_reachability.py` again before `~/plan`. The node now enforces the second half.

### 2026-11-26: the pen tip is read from the robot

**Why.** The pen tip is the TCP set on the pendant with its own calibration, at every pen
change, and later for the torch. `config/pen_tool.json` held a typed copy, 0.7 mm stale that
day. The project also runs in simulation without the robot.

**Changed** (`admittance_control/active_tcp.py`, `test/test_active_tcp.py`).
- *With the real robot:* the marking node listens to the UR driver's TCP pose, takes it back
  through the flange pose from the joints, and at every `~/plan` puts the pen tip there. It
  says so when the tip differs from the one in use, and stores it in
  `notebooks/active_tcp.json`.
- *With only the simulation:* nothing publishes a TCP, so the node uses the stored one, the
  TCP of the last real session, and says which it is using.
- *Every tool that plans or draws with the pen* (reach report, reach and tool markers, table
  touch-off, camera aim, multi-view service) loads the stored TCP, not the typed one.
- *The reach report records the tip it was solved with*, and the marking node refuses a
  report whose tip is more than 0.3 mm from the one in use: its joint solutions put the old
  tip on the tacks.
- The pen's collision capsule follows the tip.
- A reading taken while the arm moves is refused (the pose and the joints are two messages).
- Tests do not see a stored TCP, so they do not depend on what a robot last reported.

**Checked.** Unit tests (the TCP is recovered at any arm pose; forgetting the half turn
between the controller's base and `base_link` is caught; the tool moves by exactly the
tip's change). The real node against a fake driver on an isolated ROS domain: it adopts a
TCP 0.68 mm from the typed one and stores it; with no driver it uses the stored one; it
refuses a report solved with the typed tip; it plans after the report is solved again.
Not yet seen on the real driver: the first `~/plan` on the robot prints the line.

**Row 9** now reads: the tip is the robot's own, read at every plan.

### 2026-11-26: the new hand-eye is in use; a third of the steady correction is gone

**What was done.** 54 views of the 6×5 board with `handeye_ir.py`
(`notebooks/handeye_ir_20261126-150813`): 0.30–0.64 m, viewing directions up to 79° apart.
The result replaced `notebooks/T_tcp_to_cam.npy`; the previous file is
`notebooks/T_tcp_to_cam_before_ir_2026-11-26.npy`.

**The result.** The camera moves by (1.68, 0.42, 1.16) mm in its own frame and turns by
0.29° against the previous extrinsic.

**Three checks, the previous extrinsic against the new one:**

| check | previous | new |
|---|---|---|
| where the board appears, predicted from the robot's joints (54 views; the new one also on views it was not solved on: 1.39 and 1.54 px) | 3.21 px | 1.40 px, about 1.0 mm at 0.43 m |
| depth against the robot's distance to the touched table, one view from home, four patches at 0.63–0.88 m | +1.1, +1.5, −1.5, −5.7 mm | +2.2, +3.0, +1.6, −0.8 mm |
| the correction the multi-view refinement asks for, 26 saved captures replayed (median, camera frame) | (−0.8, +3.2, −4.2) mm, 5.3 mm | (+0.6, +1.7, −3.1) mm, 3.6 mm |

**What limits it now.**
- *The robot (row 8).* The fit is 1.4 px where the camera alone gives 0.2 px. What is left
  is not noise: the board's height as seen through the robot follows the shoulder lift
  joint (correlation −0.77) and scatters by 1.1 mm vertically, 0.6 mm sideways. That is the
  arm's own absolute accuracy over 60–80° of joint travel. Two halves of the views give
  camera positions 1.0 mm and 0.16° apart, so that is the hand-eye's real uncertainty; the
  leave-one-out figure (0.4–0.7 mm, 0.10°) is too kind, because the errors are not random.
- Leaving out the four worst views moves the camera by 0.3 mm.

**What is still unexplained.** The multi-view refinement still asks for 3.6 mm, most of it
along the viewing direction (−3.1 mm). The hand-eye is no longer a likely cause. Next in the
chain are the table plane (row 10) and the pen tip it was touched with (row 9): the
refinement leans on that plane, the table check above shows depth 1.5 mm farther than the
plane on average, and the pendant's active TCP differs from `config/pen_tool.json` by
0.7 mm today. The part models (row 12) come after.

**Decided.**
- The hand-eye does not use the tool centre point at all: the camera is on the flange, so
  changing the pen, or fitting a torch, does not touch it.
- The pen tip is whatever TCP is active on the pendant; a typed copy in `pen_tool.json`
  goes stale at every pen change. Reading it from the controller is the next change.

### 2026-11-26: a hand-eye tool for the infrared camera

**Built.** `helper/calibration/handeye_ir.py`, with `test/test_handeye_ir.py`. It differs from
the colour script (`extract_extrinsics.py`, kept) in five ways:

| | colour script (2026-09) | infrared tool |
|---|---|---|
| image | colour, factory pinhole with no distortion | left infrared, a true pinhole |
| flange pose | the controller's TCP pose, minus a TCP offset typed by hand | the joints through the calibrated kinematics, the chain every node uses |
| solve | closed form on board poses (Park–Martin) | the same as a start, then every corner of every view re-projected (12 unknowns: the camera in tool0, the board in base) |
| stillness | a key press | image not drifted for 15 frames, joints still, and a view rejected if either moved while it was taken |
| output | overwrote `T_tcp_to_cam.npy` | a candidate in its own folder, with the fit, the board's spread, a leave-one-out uncertainty and the change against the file in use |

**Checked before use.**
- The calibrated chain reproduces the controller's flange orientation to 0.0007° and its
  position to 0.7 mm; the 0.7 mm is the pendant's active TCP differing from
  `config/pen_tool.json` (seen through the chain: 0.64, −0.90, 180.63 mm against 1.07,
  −1.35, 180.91). The joints route does not depend on it. Row 9 has to be looked at.
- On a simulated cell (25 views, 0.1 px of corner noise) the camera's pose is recovered to
  0.03 mm and 0.03°.
- A board entered 1 % small moves the camera along its viewing axis by more than 2 mm.
- Tilt matters more than expected for direction: with 13° between viewing directions,
  where 62° gives 0.007°, the camera's direction is off by 0.23° (1.8 mm at 0.45 m), even
  though the camera was spun through a full turn about its own axis. The tool reports the
  spread of viewing directions and warns under 40°.
- A fault found on the real camera: at rest the detector returns all 20 corners in only 25
  of 45 frames, so a stillness counter that compared whole detections never filled. It now
  compares the corners two frames share. Joint readings jitter by 1.2e-4 rad at rest.

### 2026-11-26: second camera check: the distortion is real, the factory focal stands, and the hand-eye moves to the infrared camera

**What was done.** A second set of 47 views (`charuco_6x5_b`) with the fixed capture tool: the
camera let go for each view, every cell of the image covered, 0.28–0.84 m. Then each colour
model was fitted on one set and judged on the other, and judged against the infrared camera
(`camera_calibration/tools/compare_color_models.py`, results in
`camera_calibration/d435_022422070965/color_model_comparison.json`).

**The capture fix worked.** Colour against infrared in one view: 0.45 px, where the first set
gave 2.3 px.

**Numbers** (set B, the still one, unless said otherwise):

| question | factory colour model | with two radial terms (k1 +0.106, k2 −0.224, fitted on both sets) |
|---|---|---|
| fit inside the colour image, on the set it was not fitted to | 0.36 and 0.40 px | 0.20 and 0.31 px |
| board position, colour image against infrared image | 2.6 mm apart (median), scattering by 3.2 mm along the view axis from view to view | 0.6 mm apart, scattering by 0.9 mm (after re-fitting the colour camera's position) |
| depth carried to a colour pixel, against the corner in the colour image | 1.46 px (0.7 mm at 0.45 m) | 0.6 px on held-out views (after the same re-fit) |
| the same, with the factory's colour-camera position kept | 1.46 px | 2.6 px: worse |

- **The distortion is real.** The infrared camera is a second, independent camera, and it
  agrees with the colour camera on where the board is only when the distortion is modelled.
- **The factory values are a matched set.** Adding the distortion to the factory mapping
  makes it worse: the factory focal length and camera position already absorb the average
  of the distortion. A change is all three together (K, D and depth-to-colour) or nothing.
- **The colour focal length is not shown to differ from the factory's.** The first set said
  −0.36 %, the second −0.03 %. The support quoted for −0.36 % in the entry below came from
  the views in which the camera had moved; it is withdrawn.
- **Depth scale (row 5):** −0.49 mm (−0.09 %) against the board over 44 views, range
  −1.6 to +1.0 mm. Three checks now agree to about 0.2 %.
- **What a hand-eye solved in the colour image inherits:** the board's solved position
  moves by 3.8 mm (median, up to 14 mm, mostly along the view axis) between the two colour
  models, and with the factory model it scatters by 3 mm from view to view against the
  infrared camera. That is the same size and axis as the steady multi-view correction
  (entry of 2026-11-25).

**Decided.**
- The colour camera is not re-modelled in the pipeline for now. Geometry comes from depth,
  and depth is right; colour decides only which pixels belong to a part, and there the
  factory mapping is 1.5 px off.
- **The hand-eye is solved in the left infrared image, not in colour.** That camera is a
  true pinhole (0.19 px with the factory values, no distortion found), depth is the same
  pixel grid, and the board's distance in it agrees with depth to 0.1 %. The camera's
  position for the pipeline then follows through the factory depth-to-colour values, which
  is the same step `rs.align` takes, so the clouds and the hand-eye share one frame.

### 2026-11-26: first camera check on the 6×5 board: the colour lens is not distortion-free

**What was done.** 89 views of the 6×5 board (0.32–0.72 m, tilts 7–51°), solved with
`camera_calibration/tools/charuco_calibrate.py`. Results in
`camera_calibration/d435_022422070965/charuco_result.json`.

**What holds** (each uses one camera at one instant, so it does not depend on the camera
standing still):
- *Colour distortion (row 2).* The factory stores zero. A fit with two radial terms halves
  the residual (0.33 → 0.17 px) and gives k1 = +0.126, k2 = −0.293; the two halves of the
  views agree on k1 to 0.003. A pinhole fit without distortion drives the focal length to
  897 px, which is what unmodelled distortion does. Inside the area the views covered, the
  lens moves pixels by up to about 5 px, 2.4 mm at 0.45 m.
- *Colour focal length (row 1).* 916.1 px against the factory's 919.5 (−0.36 %), principal
  point within 2 px. Supported from outside the fit: with the factory value the colour camera
  sits 2.6 mm off its factory position along the view axis, with the re-fitted value 0.03 mm;
  and the board's distance from the colour image read 0.27 % longer than depth on 2026-11-26.
- *Infrared cameras.* No distortion worth modelling; residual 0.19 px with the factory values.
- *Depth scale (row 5).* Depth against the board over 87 views: median +0.36 mm (+0.08 %),
  within ±3.9 mm. This agrees with the robot check of 2026-11-25.

**What does not hold yet.**
- *Colour-to-depth registration (row 6).* The solver reports 6 px, against 0.2 px inside each
  camera. Cause: the capture tool saved the colour frame that triggered a view, then the
  depth frames, then the infrared pair 0.3–0.6 s later, and the arm drifted in between. Per
  view, colour and infrared put the board 2.3 mm apart (median; up to 20 mm), in random
  directions, while the two infrared cameras, exposed together, agree to 0.24 mm. The tool's
  stillness test compared consecutive frames, which a slow drift passes.
- *The edges of the image.* Corners reached the outer columns of the image in 12 of 89
  views. Outside the covered area the distortion is extrapolated (35 px at the corners is
  not a measurement).
- *One still view after the fix* (camera at home, 0.71 m): colour and infrared still put the
  board 3.7 mm apart, nearly all of it along the view axis (0.5 %), with either colour model.
  A scale difference of that size between the two cameras is not explained yet.

**Changed.** `charuco_capture.py` now saves the colour frame exposed with the infrared pair,
waits for 15 frames without drift from the start of the run (not frame to frame), and rejects
a view whose corners moved more than 0.7 px while it was taken.

**Decided.** Nothing is applied to the pipeline from this set. A second set is captured with
the fixed tool, the camera let go and still for each view, and the board pushed into the
image's edges and corners. If it repeats the distortion, the colour model is adopted, and
the hand-eye is redone with it.

### 2026-11-26: the 6×5 board is engraved and measured; one file now holds every board's size

**Measured.** The 6×5 board: 69.8 mm between like edges two squares apart (file 70.0),
markers 25.9 mm (file 26.0). So the square spacing is **34.90 mm**, a scale of 0.997, the
same as the second 4×4 board. Three more readings (both directions, near the middle and near
an edge) all gave 69.8 mm, so the board is uniform to the calipers' resolution.

**First look through the camera** (8 frames from the home pose, 0.72 m away, tilted 30°):
all 20 corners in every frame; the corners fit the measured board to 0.21 px RMS with the
factory intrinsics and no distortion; the board's pose and the depth camera agree at the
corners to +2.0 mm (+0.27 %, sd 1.8 mm).

**Changed.** Until now each calibration script carried its own board size as a default, at
the file's nominal 30.0 / 22.0 mm, which no real board has had. Both the camera tools and
the hand-eye script now take the board from `camera_calibration/boards/boards.json` with
`--board`:

| name | squares | square spacing | marker | state |
|---|---|---|---|---|
| `4x4` (default) | 4 × 4 | 29.92 mm | 21.8 mm | second engraved board |
| `6x5` | 6 × 5 | 34.90 mm | 25.9 mm | for the camera check and the hand-eye |
| `4x4_first` | 4 × 4 | 29.10 mm | 21.3 mm | retired (97 %); same markers as `4x4` |

A size flag on the command line still overrides the file. Without the file there is no
nominal fallback: the script stops and asks for the sizes.

**Why one file.** The camera check and the hand-eye must agree on the board's size, or a
depth-scale result from the first is carried wrongly into the second.

### 2026-11-26: second engraved board at 99.7 %; the large board becomes 6×5

**What was measured.** A second 4×4 board, engraved after adjusting the engraver's settings:
markers 21.8 mm (file 22.0) and black squares 29.7 mm (file 30.0), uniform across the board.

**First reading, wrong.** Both ratios are 0.990–0.991, which looked like a board 1 % small
as a whole with no line growth (square 29.70 mm).

**Like-edge measurements, the same day.** 59.8 mm over two squares (repeated; not 59.4) and
89.8–89.9 mm over three. So the square spacing is **29.92 ± 0.03 mm**, a scale of 0.997, and
the laser widens the white areas by about 0.1 mm per edge. That is why one black square
reads 29.7 and a marker 21.8: both lose two edges' worth. Sizes for this board:
`--square-length 0.02992 --marker-length 0.0218`.

**What it shows.** The size of a single square under-reads the spacing by twice the line
growth, here 0.7 %, which would have been 1.6 mm in the hand-eye (2.2 mm per 1 %, entry of
2026-11-25). Only like-edge distances measure the spacing.

**The large board.** The engraver's field does not take the 7×5 board (245 mm). In a
corner-level simulation the focal length's spread is 0.07 % for 7×5, 0.08 % for 6×6, 0.10 %
for 6×5 and 0.43 % for the 4×4 board (`camera_calibration/README.md`,
`camera_calibration/tools/board_sim.py`). **Chosen: 6×5 with 35 mm squares** (210 × 175 mm,
20 inner corners).

**Decided.** No board is re-engraved to hit its nominal size: a uniform board of known size
is as good as a perfect one. The scripts take the measured sizes.

### 2026-11-25: the paper board behind the hand-eye calibration was unevenly stretched

**What was found.** After the engraved board turned out 3 % small, the old paper board was
measured with calipers. It is not one size: squares run from about 29 to about 31 mm, and
the two directions differ (one marker 21.6 × 21.9 mm, its neighbour 22.6 × 22.0 mm, where
the file says 22.0). The hand-eye calibration of 2026-09-28 (row 7) was solved on this board
with 30.0 mm squares assumed.

**What that can cost**, measured on the 33 saved samples (`notebooks/handeye_samples.npz`,
board 253–449 mm from the camera, re-solved with `helper/calibration/resolve_handeye.py`):
- a board whose scale is off by 1 % moves the camera's solved position by 2.2 mm, almost all
  of it along the viewing axis; 3 % moves it 6.6 mm;
- board-pose errors that change from view to view (1 % of the distance and 0.3°, at random)
  move it by 0.5–0.9 mm per axis and the rotation by 0.07°.

An unevenly stretched board does both: its average scale shifts the result, and its
unevenness makes the error depend on the view.

**A symptom that fits.** Every multi-view refinement since 2026-10-02 has estimated nearly
the same correction to the camera's position: a median of (−0.2, +2.9, −4.2) mm in the camera
frame over 26 runs with the current extrinsic file, about 5 mm in all, with a spread of
1.4–1.9 mm per axis (`notebooks/selfcal_history.json`). The pipeline
absorbs it at each run, so marks still land, but a correction that never changes is a
calibration error, not noise. Its part along the viewing axis is the size a 2 % board
error would give.

**What does not fit yet.** The table check of this same day puts the camera within 1.5 mm
along the viewing axis at 0.63–0.79 m, and the one of 2026-10-02 within 1.2–2.5 mm at
0.46 m. So the table checks and the multi-view correction disagree by a few millimetres on
that axis. Depth error at close range, the hand-eye and the board are mixed in both numbers;
only a new hand-eye on a measured board separates them.

**Decided.** Redo the hand-eye on a measured, rigid, engraved board. This is no longer
conditional on the camera check changing K. Order: camera check on the 7×5 board, then the
hand-eye with the same K and distortion, then the table check and a multi-view refinement.
The test of success is that the multi-view correction falls toward zero.

### 2026-11-25: the laser-engraved 4×4 board reads well, but its size has to be measured

**What was checked.** The first engraved board (light marks on a black aluminium composite
panel, from `notebooks/charuco_board_engrave_white.svg`) lay on the table. Eight colour and
depth frames were taken from the robot's home pose, 0.78 m away and tilted 30°.

**Numbers.**
- Detection: 8 of 8 markers and 9 of 9 inner corners in all eight frames.
- Contrast: white areas 152, black areas 47 on a 0–255 scale; no saturated pixels.
- Corner position repeats to 0.05 px between frames.
- The nine corners fit a perfect square grid to 0.06 px RMS (1 px is 0.85 mm on the board at
  this distance), so the engraving has no visible stretch or skew over its inner 60 mm.
- **Scale does not close.** With 30.00 mm squares, the board's pose puts it 22–24 mm farther
  away than the depth camera does (787 against 764 mm at the centre). The two agree if the
  squares are 29.15 mm, and the corner spacing taken from colour pixels and depth is
  28.9 ± 0.3 mm.

**Reading.** Either the engraving came out about 2.9 % small, or the depth reads 2.9 % short.
Three further measurements, in the order they were made:

1. *Calipers:* the markers are 21 mm, not 22.
2. *Marker side / square spacing in the images:* 0.696 (64 markers, sd 0.004). A board scaled
   as a whole gives 0.733; a 21 mm marker on a true 30 mm spacing gives 0.700. This pointed
   to line growth on a true 30 mm spacing, and so to a depth error. **It was misleading:**
   bright engraved areas bloom in the image, a marker's black border reads about half a
   pixel small on each side, and at 0.85 mm per pixel that is the whole difference.
3. *The robot as a third opinion* (the decisive one). With the arm powered, the camera's
   pose from the calibrated kinematics and the hand-eye, and the table plane from the pen
   touches, give the table's distance along the camera axis with no depth and no board:

   | patch of bare table | robot | depth camera | difference |
   |---|---|---|---|
   | upper left | 634.9 mm | 636.0 mm | +1.1 mm (+0.17 %) |
   | upper middle | 670.9 mm | 672.4 mm | +1.5 mm (+0.23 %) |
   | centre | 787.1 mm | 785.6 mm | −1.5 mm (−0.19 %) |
   | lower left | 883.0 mm | 877.3 mm | −5.7 mm (−0.64 %) |

   The depth is right to about 0.2 % up to 0.8 m. So the mismatch is the board: its squares
   are about 29.1 mm (29.05–29.15 from the depth), 3 % small, and a 22 mm marker at that
   scale is 21.3 mm, which is what the calipers found.

Depth on the board also agrees with depth on the wood beside it (the board surface reads
4.1 mm above the table plane, a panel's thickness), so the black panel does not fool it.

**Decided.**
- The engraving method is good enough for calibration boards.
- Every engraved board is measured with calipers before use, between like edges of two
  squares (left edge to left edge) so that line growth cancels, and the measured square
  spacing goes into the scripts. For this board that distance should be about 58.2 mm over
  two squares, where the file says 60.0.
- A size ratio read from images is not a measurement of the board.

**What this adds to row 5 (depth scale).** Checked against the robot at 0.63–0.88 m: within
1.5 mm up to 0.8 m and 5.7 mm short at 0.88 m. Together with the 1.2–2.5 mm of 2026-10-02 at
0.46 m, no depth-scale error above about 0.5 % is visible in the working range. This check
leans on the hand-eye's translation along the camera axis, so it is not fully independent;
the larger board at 0.3–0.6 m still has to confirm it.

**Closed by calipers (same day).** 58.2 mm between like edges two squares apart: the square
spacing is **29.10 mm**, a scale of 0.970, and the markers are 21.3 mm. With that spacing the
board's pose puts its centre at 763.6 mm, and the depth camera read 762.4–764.0 mm there:
agreement to about 1 mm at 0.77 m. The colour focal length enters that distance directly,
so this is also a first sign that it is right to a few tenths of a percent; the larger board
is still the proper test.

This board is used with `--square-length 0.0291 --marker-length 0.02134`.

**Still open.**
- Answered the same day: the paper board was unevenly stretched (entry above).

### 2026-11-25: camera baseline (host session)

A read-only study of the camera, in `camera_calibration/`. In short:
- the camera is a **RealSense D435** (s/n 022422070965, firmware 5.17.3.10), not a D435i;
- every node already uses the factory colour intrinsics, with no stale copies;
- depth health and noise are normal (rows 3 and 4);
- colour intrinsics, distortion, depth-to-colour and depth scale are unverified (rows 1, 2,
  5, 6), and the 120 mm board is too small to re-fit K: in simulation it missed the focal
  length by about 1 % with 40 views, where a 7×5 board with 35 mm squares reached 0.05 %.

**Next.** Capture 30–40 views of the larger board, solve, and compare with the factory
values. Then redo the hand-eye only if the camera values change.
