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
| 1 | colour camera | focal length, principal point | ChArUco views, camera only | factory K (fx 919.47, fy 918.94, cx 650.85, cy 350.62 at 1280×720) | **unverified** | `camera_calibration/README.md` §2, §4 |
| 2 | colour camera | lens distortion | the same views | factory stores exactly 0 for all five terms | **unverified** | same |
| 3 | depth camera | stereo rectification | the camera's on-chip self-check, report only | health 0.017 and 0.025 (good < 0.25) | checked 2026-11-25 | `camera_calibration/d435_022422070965/onchip_health.json` |
| 4 | depth camera | noise | static scene, per-pixel median | 0.7 mm at 0.2–0.4 m, 1.1 mm at 0.4–0.6 m, 1.8 mm at 0.6–0.9 m | checked 2026-11-25 | `camera_calibration/README.md` §3 |
| 5 | depth camera | absolute scale at the working distance | the table's distance from the robot (kinematics, hand-eye, touched plane) against depth; then depth on a board of measured size | within 1.5 mm at 0.63–0.79 m, −5.7 mm at 0.88 m (2026-11-25); 1.2–2.5 mm at 0.46 m (2026-10-02) | checked against the robot; board check pending | this file, `notebooks/extrinsic_check.json` |
| 6 | depth → colour | registration of the two images | the same views (RGB-D registration error in px) | factory extrinsics (14.83 mm baseline, 0.549°) | **unverified** | `camera_calibration/README.md` §2 |
| 7 | camera on the wrist | hand-eye extrinsic `T_tcp_to_cam` | 33 board views, Park–Martin; then the camera's view of the touched table | board-in-base spread 1.2 / 1.1 / 3.0 mm, rotation spread 1.8°; table seen 1.2–2.5 mm off at 0.46 m | measured 2026-09-28, tilt refined 2026-10-02 | `notebooks/T_tcp_to_cam_unrefined.json`, `notebooks/extrinsic_check.json` |
| 8 | robot | kinematics | the controller's factory-calibrated chain, loaded by every node | about 3 mm at the tip against the nominal chain, removed 2026-09-29 | removed | `config/ur5e_calibration.yaml`, README §14 |
| 9 | tool | pen tip offset | the pendant's 4-point TCP calibration | (1.07, −1.35, 180.91) mm | measured 2026-09-28 | `config/pen_tool.json` |
| 10 | table | plane height and tilt | pen touches | tilt 1.70° | measured 2026-10-02 | `notebooks/table_plane.json` |
| 11 | part pose | registration (FoundationPose → ICP → multi-view refinement) | pen touches on registered parts; repeat captures | marks land about 2.5 mm from the root, vision only (2026-10-02) | measured | README §14 |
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
- Whether the paper board used for the hand-eye of 2026-09-28 was measured. If its squares
  were not 30.0 mm, the hand-eye translation carries the same percentage.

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
