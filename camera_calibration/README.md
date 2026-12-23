# Camera calibration study: RealSense D435, s/n 022422070965

Started 2026-11-25 on the host (librealsense 2.58.4 built from source, tools run with the
workspace `.venv`, pyrealsense2 2.57.7). Nothing in this study has written to the camera.

Inside the devcontainer this folder is `/workspaces/welding_cell_ws/camera_calibration`.

## 1. What the camera is

| | |
|---|---|
| Model | **RealSense D435** (USB PID `0B07`). It is not a D435i (`0B3A`): no IMU, so do not enable gyro/accel streams. The workspace said "D435i" until 2026-12-23; the texts and the generator's sensor profile now say D435. |
| Serial / ASIC serial | 022422070965 / 022523020453 |
| Firmware | 5.17.3.10 |
| Link | USB 3.2, 5 Gbit/s. Colour + depth + both IR at 1280x720 @ 30 ran with 0 dropped frames. |
| Advanced mode | enabled, visual preset 0 (Custom), laser power 150, all options at defaults |
| Depth units | 0.001 m (1 mm steps) |

## 2. Factory calibration (what every node currently uses)

Full precision, every resolution, all options and the raw calibration table are in
`d435_022422070965/factory_calibration.json`. The values at the camera node's mode:

| Stream (1280x720) | fx | fy | cx | cy | distortion |
|---|---|---|---|---|---|
| Colour | 919.46923828125 | 918.9381103515625 | 650.8524169921875 | 350.6199951171875 | inverse Brown-Conrady, **all five coefficients 0** |
| Depth = left IR (rectified) | 632.8125610351562 | 632.8125610351562 | 640.1271362304688 | 362.0084228515625 | Brown-Conrady, all 0 |

- Colour FOV 69.67 x 42.78 deg, depth FOV 90.65 x 59.27 deg.
- Depth to colour: translation [14.826, -0.227, -0.180] mm, rotation 0.549 deg (matrix in the JSON).
- Stereo baseline 49.8914 mm. Minimum depth at 1280x720 is about 0.25 m (fx * baseline / 126 disparities).
- Depth is pixel-identical to the **left IR** image: same intrinsics, identity extrinsics.
- Depth calibration table sha256 `22b38b58...c3ea6e` (512 bytes). If this hash ever changes, the
  depth calibration on the camera was rewritten.

The workspace is consistent with this: `notebooks/realsense_intrinsics.npy`,
`scripts/rgb_depth_to_send/camera.json` and the sim node's hard-coded fx/fy/cx/cy are all exactly
the factory colour K. No stale or mismatched intrinsics anywhere.

## 3. Checks done so far

| Check | Result | Reading |
|---|---|---|
| Live intrinsics at 1280x720 vs the dump | identical | the node gets the factory values |
| Timing, 90 frames | 29.99 fps, 0 drops, colour-depth stamp difference 0.02 ms | fine |
| Depth temporal noise (static scene, median per pixel) | 0.7 mm at 0.2-0.4 m, 1.1 mm at 0.4-0.6 m, 1.8 mm at 0.6-0.9 m, 4.9 mm at 0.9-1.5 m | normal for a D435 |
| Table plane fit, oblique view 0.55-1.0 m | residual RMS 1.9 mm, no bowl shape (a quadratic explains 2 % of it) | no visible depth warp, but this was not the working pose |
| On-chip self-calibration, report only (`onchip_health.json`) | health 0.017 and 0.025 (good is < 0.25); table hash unchanged | stereo depth calibration is healthy, do not re-run it "to be safe" |
| On-chip extrinsic scan | refused: low fill factor in that scene | scene limit, not a fault |

Still unverified, and it is where a few-mm error can hide:

1. **Colour lens distortion.** The factory stores exactly zero. Everything downstream inherits that:
   the node publishes `plumb_bob` with zeros, hand-eye uses `np.zeros(5)`, FoundationPose/SAM-6D get K only.
2. **Colour focal length and principal point** (a 0.5 % focal error is 2.3 mm of board distance at 0.46 m).
3. **Depth to colour extrinsics**, which decide where aligned depth lands in the colour image.
4. **Absolute depth scale at 0.4-0.5 m.** `notebooks/extrinsic_check.json` shows the camera seeing the
   table 1.2-2.5 mm off the probed plane at 0.46 m. That number mixes depth error, hand-eye z error and
   probe error. The board check below measures the depth part alone, with no robot in the loop.

## 4. Next step: ChArUco views

### The board matters

The solver was validated on rendered images with a known, deliberately wrong camera (focal +0.40 %,
k1 = 0.10, k2 = -0.22, shifted principal point). How well each board recovered the focal length:

| Board | Views | Focal error after calibration | Principal point error | Verdict |
|---|---|---|---|---|
| 4x4, 30 mm (the current 120 mm board), 0.30-0.60 m | 40 | -1.1 % | about 2-3 px | cannot beat the factory values |
| 4x4, 30 mm, close range 0.20-0.40 m | 64 | +0.16 % (split halves disagree by 0.7 %) | about 1 px | unreliable |
| 7x5, 35 mm (A4) | 40 | -0.04 % | about 1.5 px | good |
| 9x6, 40 mm (A3) | 40 | +0.07 % | about 1 px | good, tightest uncertainty |

So the 120 mm board is fine for hand-eye, for the depth-scale check and for spotting gross
distortion, but **not for re-fitting K**. With it, expect "factory K is within the uncertainty" as the
only honest conclusion. For intrinsics use `boards/charuco_7x5_35mm_A4_landscape.pdf`:
print at 100 %, check the 200 mm line, glue it flat on something rigid, measure the squares with calipers.
It shares marker ids 0-7 with the small board, so never have both in view.

### The board that fits the engraver (2026-11-26)

The boards are laser-engraved on black aluminium composite panel, and the engraver's field
does not take 245 mm. A 6x6 board does. `tools/board_sim.py` compares the candidates at
corner level (a camera 0.4 % off the factory focal length with k1 = 0.10, k2 = -0.22;
0.15 px corner noise; 40 views at 0.30-0.60 m tilted 20-40 deg; 40 trials each; the
`radial_k1k2` model). It is cruder than the rendered-image test above, so read it as a
ranking:

| Board | Inner corners | Focal error, spread over trials | Principal point error |
|---|---|---|---|
| 4x4, 30 mm (120 x 120) | 9 | 0.43 % | 2.3 px |
| 7x5, 35 mm (245 x 175) | 24 | 0.07 % | 0.4 px |
| 6x5, 35 mm (210 x 175) | 20 | 0.10 % | 0.4 px |
| **6x6, 35 mm (210 x 210)** | 25 | 0.08 % | 0.4 px |
| 6x6, 33 mm (198 x 198) | 25 | 0.08 % | 0.5 px |

So 6x6 is as good as 7x5, and 6x5 is close behind. **Chosen: 6x5 with 35 mm squares**
(210 x 175 mm, 15 markers, 20 inner corners), engrave file
`boards/charuco_6x5_35mm_engrave_white.svg` (marker 26 mm). The 6x6 files stay beside it
(35 mm, and 33 mm for a tighter field). As engraved it measures 34.90 mm per square
(69.8 mm over two) and 25.9 mm per marker: `--board 6x5`.

An engraved board's size is never taken from the file: the first one came out at 97.0 % and
the second at 99.7 %. Measure between like edges of two squares with calipers: the size of
one black square reads small by the width the laser adds to the white areas. A uniform
scale error does not change K or the distortion (it only scales the board's distances), but
it goes straight into the depth-scale check and into the hand-eye.

### Capture (host or container, needs a display)

    cd camera_calibration/tools
    # the engraved 6x5 board (210 x 175 mm):
    python charuco_capture.py --board 6x5 --out ../d435_022422070965/charuco_6x5
    # the engraved 4x4 board (120 mm), the default:
    python charuco_capture.py --out ../d435_022422070965/charuco_4x4

`--board` takes a measured board from `boards/boards.json` (square spacing and marker size from
calipers, not from the file). The hand-eye script
(`admittance_control/helper/calibration/extract_extrinsics.py`) reads the same file with the same
flag, so the camera check and the hand-eye cannot disagree about a board's size.

Board fixed on the table, camera moved by the robot. Each view stores colour, both IR images with the
projector off, and depth with the projector on, so there is no manual switching between RGB and depth.
The camera must stand still for about half a second per view; auto-capture waits for that.

- 30-40 views. Red cells on screen are image regions no corner has reached; clear them all, corners included.
- Tilt 20-40 deg in different directions. Flat-on views alone cannot separate focal length from distance.
- Distances across the working range, 0.30-0.60 m (depth needs > 0.28 m).
- The board must lie flat on a clear patch: not on the steel plate, not over a clamp, cable out of the way.

### Solve

    python charuco_calibrate.py --views ../d435_022422070965/charuco_6x5

The board's measured size was stored with the views at capture; `--square-length` re-solves
with another value if the board is measured again.

Writes `charuco_result.json` (everything) and `color_calibrated.json` (K, D, depth-to-colour) next to the views folder.

How to read it:

- **Colour intrinsics.** Three models are fitted (pinhole, k1k2, full plumb_bob); the simplest one within
  3 % of the best RMS is chosen. If `pinhole` is chosen and every "calibrated - factory" difference is
  under about 2 sigma, the factory calibration stands. Trust a difference only if it is several sigma
  *and* the split-half numbers are small against it.
- **IR pinhole.** Should say a free re-fit finds no distortion worth modelling.
- **Extrinsics.** Depth-to-colour rotation and translation against factory; stereo baseline against 49.891 mm.
- **Depth vs board.** Median depth error in mm and %. This is the depth-scale answer for item 4 above.
  A board-size error of x % shows up as x % here, hence the calipers.
- **RGB-D registration.** `factory` is the pixel error of what `rs.align` delivers today.

### Rules if a re-fit turns out to be justified

- Colour K, D and the depth-to-colour extrinsics are coupled (principal point trades against rotation).
  Use the re-fitted set together or not at all. Re-fitted K with factory extrinsics was *worse* than
  pure factory in the validation runs.
- Any change of K invalidates `T_tcp_to_cam`: redo hand-eye with the same K and D.
- Do not write a re-fit into the camera. Apply it in the node (CameraInfo `k`/`d`, `camera.json`) so it
  stays reversible and the factory table stays as the reference.

## 5. Intel / RealSense calibration tools

| Tool | Where | Changes | Use here |
|---|---|---|---|
| On-chip self-calibration | `realsense-viewer` > Stereo Module > More > On-Chip Calibration; API `run_on_chip_calibration` | depth stereo rectification | health is 0.02: leave it |
| Tare | viewer > Tare Calibration; API `run_tare_calibration` | absolute depth against a known distance to a flat target | only if the board check shows a consistent depth scale error, and after it is confirmed |
| Focal length | viewer > Focal Length Calibration | left/right focal balance, needs Intel's printed target | not indicated |
| UV-mapping | viewer > UV-Mapping Calibration; API `run_uv_map_calibration` | colour px, py (optionally fx, fy) so colour matches depth; needs Intel's specific target centred in a 320x240 ROI at 1280x720 | the official way to fix RGB-depth mapping; it cannot add distortion terms |
| Dynamic Calibration tool | separate download, listed at dev.realsenseai.com/docs/calibration | depth and RGB extrinsics | availability moved after the 2025 RealSense spin-off; firmware 5.17 support not checked |
| Depth Quality tool | `rs-depth-quality` (installed) | nothing, measures plane-fit RMS and fill rate on a flat target | good for a straight-on wall or table check at the working distance |
| Reset | API `reset_to_factory_calibration` | restores the factory table | safety net |

All of these write to the camera only on an explicit apply/write step. None of them calibrates colour lens distortion.

RGB to depth mapping in the SDK (`rs.align`, `rs2_project_color_pixel_to_depth_pixel`, deproject +
`rs2_transform_point_to_point` + project) is exact given the stored numbers; its accuracy is the
accuracy of the colour K, the depth-to-colour extrinsics and the depth value itself. The
"RGB-D registration" line of the solver measures precisely that.

## 6. Notes

- `notebooks/selfcal_history.json` and `selfcal.py` are the workspace's own hand-eye translation
  refinement. They are unrelated to Intel's on-chip "self-calibration" and never touched the camera.
- `requirements.txt` lists both `opencv-python` and `opencv-contrib-python`; the venv has 5.0.0.93 and
  4.13.0.92 installed side by side and `cv2` currently resolves to 5.0.0. ChArUco works, but two
  packages owning one `cv2` module is fragile across reinstalls.
- Depth units of 1 mm quantise depth to 1 mm steps. The camera can do 0.1 mm (`Depth Units` = 0.0001,
  range then 6.5 m); the node would have to stop rounding to integer millimetres to benefit.
- A hand-eye solved in the left IR image gives the depth frame directly, with a true pinhole and no
  dependence on colour K or depth-to-colour. Comparing it with the colour-based hand-eye isolates the
  colour-side error.

## 7. Tools

| Script | Purpose | Touches camera? |
|---|---|---|
| `tools/dump_factory_calibration.py` | everything the camera stores, to JSON | read only |
| `tools/live_check.py` | live intrinsics, timing, metadata, depth noise, snapshot | read only |
| `tools/onchip_health_check.py` | on-chip calibration health, nothing kept, hash-verified | read only |
| `tools/charuco_capture.py` | capture colour / IR / depth views of a board | toggles the projector, restores it |
| `tools/charuco_calibrate.py` | solve the views against factory values | offline |
| `tools/board_sim.py` | which board size recovers a known camera best (corner-level simulation) | offline |
| `tools/depth_field_check.py` | depth against the board by position in the image: how the depth behaves away from the centre (2026-11-27: flat to 0.6 mm at 0.40 m out to 0.75 of the way to the corner) | offline |
