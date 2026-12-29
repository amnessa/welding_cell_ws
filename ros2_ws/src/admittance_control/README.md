# admittance_control

A ROS 2 (Jazzy) package for a **UR5e welding/manipulation cell** that runs
identically against a **real robot + RealSense camera** and an **Isaac Sim
digital twin**. It bundles these cooperating pipelines:

1. **Surface drawing / admittance control** — detect a work surface, generate a
   tool path on it, plan + execute the motion, and (optionally) follow the
   surface under force control.
2. **Perception → object ID → 6D pose → live tracking → stationary refinement** — capture
   RGB‑D, have the server **name the part** (a PPF classifier picks the CAD from a
   library) and run FoundationPose to get its 6D pose + mask; **track the part live on
   the laptop's GPU with FoundationPose** while it is moved into place (25–29 Hz); when it
   rests, **refine that pose with point‑to‑plane ICP** against the live point cloud and
   freeze it. (ICP tracking, `tracking_source:=icp`, is the older alternative.)
   The classified name drives which CAD the ICP node loads, so no part has to be
   selected by hand.
3. **Assembly → weld seams and tacks (mode A) → new-model export** — freeze each
   located part's CAD cloud into a static assembly model; **compute** the seams from
   the registered poses with the `weld_generator` accessibility rule (every face pair
   judged weldable or not, with its fit-up) and place tack welds on them; and
   **rebuild the assembled parts into a single watertight CAD mesh** that can be
   uploaded back to the server as a new classifiable object for the next cycle.
4. **Pen marking on the UR5e** — the validation of everything above, independent of
   the camera: for every tack, an elbow-up, collision-checked approach, a descent
   cancelled at 1.5 N on the wrench, a dot or a force-regulated stroke along the seam,
   and a record of where the pen actually touched against where the model said.
5. **Hands‑free operation** — drive the whole perception cycle from hand gestures
   seen by the same RealSense, including *pointing at the part* to place the SAM2
   click. The operator never touches a keyboard on either machine.

Everything is designed so the **same nodes and topics** work in sim and on
hardware; only the joint‑state source and the camera front‑end differ.

> **New here? Read this file top to bottom.** [Repository layout](#repository-layout)
> names every folder and file; [How the pieces connect](#how-the-pieces-connect) is
> the one-page map of what feeds what, file by file; [Data flow](#data-flow) walks each
> pipeline; the [Node reference](#node-reference) tells you what each piece does;
> [Algorithms](#algorithms-and-the-maths-behind-them) derives the maths and says
> why each choice was made; [Run it](#run-it) gives copy‑paste workflows.

---

## Big picture

```
                          ┌──────────────────────────────────────────┐
                          │              ROBOT + CONTROL             │
   /joint_states (real)   │  robot_state_publisher  → TF tree        │
   /isaac_joint_states ──▶│  ros2_control controllers (UR5e)         │
                          │  totg_service_node (C++)  time-param.    │
                          │  jacobian_node (C++)      Jacobian/twist │
                          └───────────────▲───────────────▲──────────┘
                                          │               │
          ┌───────────────────────────────┘               └───────────────────┐
          │  DRAWING PIPELINE                                ADMITTANCE          │
          │  drawing_dispatcher                              cartesian_          │
          │    └─action:execute_drawing─▶ drawing_action_    admittance_         │
          │                              server ─srv:compute_ controller         │
          │                              totg─▶ TOTG          (wrench → Servo)   │
          └───────────────────────────────────────────────────────────────────-┘

                          ┌──────────────────────────────────────────┐
                          │              PERCEPTION                   │
   camera (real or sim) ─▶│ realsense_camera_node  /  realsense_sim_  │
                          │ camera_node → /camera/color|depth + info  │
                          │        │                                  │
                          │        ├─ depth_image_proc ─▶ pointcloud  │
                          │        │                                  │
                          │        ├─ foundationpose_bridge_node ──HTTP──▶ FoundationPose server (GPU)
                          │        │    → /perception/detections      │
                          │        │         │            │           │
                          │        │  detection_marker_node   icp_pose_│
                          │        │  (RViz markers + box)    refiner_ │
                          │        │                          node     │
                          │        │                    (segmented cloud
                          │        │                     + ICP metrics)│
                          │        └─ gesture_control_node             │
                          │             hand gestures → ~/capture,     │
                          │             SAM2 click, run/stop/save ICP  │
                          └──────────────────────────────────────────┘
```

```
                          ┌──────────────────────────────────────────────────────┐
                          │       SEAMS → REACHABILITY → PEN MARKING (mode A)     │
   icp_pose_refiner_node  │  ~/save_object → assembly.json (poses + spread)        │
      (assembly state) ──▶│  ~/welding_points → weld_generator rule on the posed  │
                          │     primitives (models/weldgen_objects.json)          │
                          │     → welding_seams.json, welding_tacks.json          │
                          │  tack_reachability.py (no ROS) → tack_reach.json      │
                          │     pen_tool.json + marking.json + collision model    │
                          │  tack_marking_node → scaled_joint_trajectory_controller│
                          │     wrench-gated descent, dot / stroke → tack_marks.json│
                          └──────────────────────────────────────────────────────┘
```

The **camera extrinsic** (`camera_extrinsic_tf_publisher`) is the bridge between
the two halves: it publishes the static `tool0 → camera_color_optical_frame`
transform (eye‑in‑hand), so perception results land in the robot's TF tree and
can be commanded to.

---

## Repository layout

Every folder and file, and what it is for. Files under `scripts/foundationpose_results/`
are runtime state (written by the nodes, read by the next step) and are listed in the
map that follows this table.

| Path | What lives there |
|------|------------------|
| `README.md` | This document. `notes/todo.md` is the open-work list of the whole project; `notes/seam_two_modes_plan.md` (perception) and `notes/pen_marking_plan.md` (motion) are the plans of record. |
| `package.xml`, `CMakeLists.txt` | `ament_cmake` package with `rosidl` interfaces. Python library modules are installed by an explicit `FILES` list; node scripts by `install(PROGRAMS ...)` and **must be `chmod +x`**. Adding a module or a script means adding it there. |
| **`scripts/*.py`** | The ROS 2 nodes and CLIs (one process each, see [Node reference](#node-reference)). Grouped by role: camera (`realsense_camera_node`, `realsense_sim_camera_node`, `camera_extrinsic_tf_publisher`), pose server bridge (`foundationpose_bridge_node`, `sam6d_bridge_node`, `detection_marker_node`, `gesture_control_node`, `camera_aim_node`), registration + assembly + seams (`icp_pose_refiner_node`), motion (`tack_marking_node`, `drawing_action_server`, `drawing_dispatcher`, `cartesian_admittance_controller`, `move_to_object_node`), planning CLIs (`build_weldgen_registry`, `tack_reachability`), RViz helpers (`tool_model_marker_node`, `tack_reach_marker_node`), bench probes (`tcp_offset_probe`, `pen_tip_touchoff`, `pose_jitter_probe`, `table_touchoff`, `touch_probe`), calibration and checks (`extrinsic_check`, `tare_distance`, `check_registration`, `compare_registrations`, `selfcal_extrinsic`, `aim_bag_report`), multi-view replay (`multiview_refine_offline`, `multiview_view_study`), hand measurements (`hand_sheet`). |
| `scripts/scripts_in_foundationpose/` | **Reference copies of the GPU host's code**: `fp_server.py` (FoundationPose + SAM2 + PPF Flask server), `ppf_classifier.py`, `build_ppf_library.py`, `ppf_selftest.py`, and the superseded SAM-6D `server.py`. They run on the pose-server machine (reached over its Tailscale IP), not in the ROS graph; kept here so client and server contracts stay in sync. Edit on the host, mirror back. |
| `scripts/foundationpose_results/` | **The live working directory** of one assembly: the pose server's last answer, the registered assembly, the seams, the tacks, the reachability report, the marking plan and the marks. `previous_assemblies/<timestamp>/` holds archived ones. See the map below. |
| `scripts/rgb_depth_to_send/` | Transfer dir: the last `rgb.png` / `depth.png` / `camera.json` the bridge sent to the pose server. |
| `scripts/sam6d_results/` | Frozen captures from the SAM-6D era, replay only. Nothing writes here. |
| **`admittance_control/*.py`** | The importable library (pure numpy except where noted; tested under `test/`). Perception: `icp.py`, `sam6d_io.py`, `assembly_mesh.py`. Multi-view refinement: `multiview.py` (views), `multiview_refine.py` (joint refinement, camera offset, fit-up check), `multiview_capture.py` (captures, preprocessing, replay), `selfcal.py` (extrinsic self-calibration), `multiview_service.py` (the `~/refine_pose` orchestration — uses rclpy). Seams: `weldgen_registry.py`, `seam_from_registration.py`, `curved_seams.py` (tube / band pairs: circle, ellipse, saddle, band fillets). Shapes: `part_shapes.py` (a registered part's signed distance to its real surface and its near-exact boxes - multi-view refinement and view planning judge neighbours by it, not by bounding boxes). Motion: `kinematics.py`, `tool_model.py`, `collision.py`, `tack_reach.py`, `marking.py`, `tack_order.py` (the tack sequencing: gap seed, farthest-first, heat, transit), `motion.py` (trajectory execution with the force watchdog — uses rclpy). Support: `geometry.py`, `pose_stats.py`, `table_probe.py`. See [Shared library modules](#shared-library-modules-admittance_control). |
| `src/*.cpp` | C++ nodes: `totg_service_node` (MoveIt time-optimal trajectory generation, used by the drawing stack) and `admittance_control_jacobian_node`. |
| `srv/`, `action/` | Custom interfaces: `ComputeTOTG.srv`, `ExecuteDrawing.action` (drawing stack only). |
| `launch/` | `pointcloud.launch.py` (real robot: camera, extrinsic TF, point cloud, bridge, ICP, RViz), `digital_twin_pointcloud.launch.py` (the same on Isaac Sim), `admittance_control.launch.py` (the drawing stack), `point_cloud_config.rviz` (the RViz layout both perception launches open). |
| **`config/`** | Two kinds. UR5e description for the drawing stack and ros2_control: `ur5e.srdf`, `kinematics.yaml`, `default_kinematics.yaml`, `joint_limits.yaml`, `physical_parameters.yaml`, `visual_parameters.yaml`, `initial_positions.yaml`, `ros2_controllers.yaml`, `controllers.yaml`, and `ur5e_calibration.yaml` (the robot's factory kinematic calibration: since 2026-09-29 the URDF, the UR driver (`kinematics_params_file:=`) and every planner and tool use it - the nominal chain was 2.4-4.2 mm / 0.55 deg off, see §14). And the two marking configs: **`pen_tool.json`** (the pen tip from the pendant's TCP calibration, the touch force, the standoff, the collision envelope of holder + camera) and **`marking.json`** (the scan-home pose whose branch signs are the elbow-up lock, clearance, work-angle and roll grids, LIN steps). |
| `urdf/`, `meshes/ur5e/` | UR5e robot description (visual + collision meshes) for `robot_state_publisher`. |
| **`models/`** | The CAD library: `*.ply` meshes (mm) that the pose server classifies against and the ICP node registers (`models/<obj_name>.ply` must match the server's library names), their `.usda` twins for Isaac, `assembly_mesh.ply` (the last exported assembly), and **`weldgen_objects.json`**, the part registry mode A needs: for each CAD its `weld_generator` primitive (slab / envelope slab; since 2026-10-09 also `tube` with a flat, mitred or saddle-cut base, and the closed rounded-rect `swept_slab`) and the frame between CAD and primitive, fitted and verified both ways by `scripts/build_weldgen_registry.py --verify` (`notes/curved_seams_plan.md`). |
| **`notebooks/`** | Calibration artefacts, not notebooks only. **`T_tcp_to_cam.npy`** is the hand-eye extrinsic (camera in `tool0`) the extrinsic TF publisher broadcasts; `T_tcp_to_cam.json` says which samples, which TCP offset and how good; `handeye_samples.npz` the raw hand-eye samples (re-solvable offline); `T_tcp_to_cam_wrong.npy` the July file that failed silently, `T_tcp_to_cam_raw_tcpframe_*.npy` an uncomposed solve, both kept as evidence; `realsense_intrinsics.npy`, `charuco_reference.png`, `handeye_debug_latest.png`; `T_base_to_cam.npy` from the old fixed-camera days; **`table_plane.json`** (the table measured by pen touches: the height reference for the ground cut, `extrinsic_check` and the Tare distance), `extrinsic_check.json` (the camera's view of the table vs that plane, per wrist yaw), `T_tcp_to_cam_refined.npy` (+ `.json`, the tilt-refined extrinsic, promoted into `T_tcp_to_cam.npy`), `T_tcp_to_cam_unrefined.npy` / `_before_tilt_*.npy` (the files it replaced), `tcp_check.json`, `selfcal_history.json` (the camera offset each `refine_pose` run estimated, for `selfcal_extrinsic.py`); `gesture_recognizer.task` (MediaPipe model for the gesture node); the notebooks (`Sam_to_Surface_Plane`, `camera_calibration_test`, `force_control_learning`, `gesture_control_sandbox`, `media_pipe_sandbox`, `sam_testing2`) are exploration history; `idea.md` an early plan (Turkish). |
| **`notes/`** | The design record. `todo.md` (all open work), **`thesis_notes.md`** (the running log of what we ran into, measured and learned - raw material for the thesis), `multiview_refine_plan.md` (the multi-view refinement, design and step-by-step results), **`realtime_fp.md`** (live FoundationPose tracking: plan + status, built 2026-10-06), **`aps_transit_plan.md`** (OMPL's AnytimePathShortening in C++ for the transits), **`curved_parts_print_list.md`** (the parts to 3D print for the strata MDF cannot make), `perception_aciklama.md` / `admitans kontrol açıklama.md` / `pipeline map.md` (Turkish explanations for the advisor), `seam_two_modes_plan.md` (mode A / mode B, validation), `pen_marking_plan.md` (milestones 1–6 of the pen marking, with bench results), `Welding_Robots_Approach_and_Trajectory_Literature_Report.md` (the literature the motion design draws on), `realtime_icp.md`, `model_based_background.md`, `ground_removal.md` (the tracker's three filters), `welding_edge_sampling.md` (the radius-PCA fallback; outdated for the seam itself), `sam6d_client_notes.md` (Isaac → server data flow), `implementation_notes.md` (bench recipes), `quality_field_k_point_selection.md` (the thesis' quality field / tack selection, not built yet). |
| **`helper/`** | Run directly, not installed. `calibration/extract_extrinsics.py` (hand-eye capture: ChArUco + RTDE, requires `--tcp-offset`, prints a residual judge), `calibration/handeye_ir.py` (the hand-eye in the LEFT INFRARED image since 2026-11-26: flange from the joints, reprojection solve, writes a candidate, never the file in use; `notes/accuracy_chain_log.md`), `calibration/resolve_handeye.py` (numpy re-solve of saved samples, leave-one-out, TCP composition, `--write`), `calibration/tare_touch.py` (a known camera-to-table distance over RTDE: the pen touches the table at 1.5 N, the camera's depth origin is put 0.500 m from the touched point on the table's normal, `--depth` reads the camera's centre depth against it, `--reuse-touch --distance` repeats it at other distances; dry run unless `--go`; needs the UR ROS driver stopped and Remote Control; §16), `calibration/refine_extrinsic_from_table.py` (rotates the extrinsic by the camera-fixed tilt `extrinsic_check` separated, writes `T_tcp_to_cam_refined.npy`), `calibration/sam6d_client.py` (old), `gui/drawing_gui.py`, `legacy_sand_drawer/` (the pre-welding drawing tools). |
| `test/` | pytest: `test_seam_from_registration.py` (mode A on synthetic and bench assemblies), `test_tool_model.py`, `test_collision.py`, `test_tack_reach.py`, `test_marking.py`, `test_tack_order.py`, `test_pose_stats.py`, `test_charuco_detection.py`, `test_table_probe.py`, `test_kinematics_params.py`, `test_icp_normal_gate.py`, the multi-view set (`test_multiview_views.py`, `test_multiview_touching_parts.py`, `test_multiview_capture.py`, `test_selfcal.py`: synthetic views and rendered captures of the bench T with known truth), and `test_motion.py` (needs a sourced ROS shell, skipped otherwise). Run `.venv/bin/python -m pytest test/` from the package. |
| `world/` | Isaac Sim assets: `welding_world.usda` (robot + eye-in-hand camera + table), `penholder_assembly.step/.usda` (the pen and camera holder), `Realsense435i_custom.usda`, `table_v1.usda`. |
| `generated_planes/` | Work-surface planes for the drawing stack (`sand_drawer_plane.json`: points captured in freedrive). |
| `artifacts/`, `plots/` | Outputs of the legacy segmentation tool and plot scratch; nothing reads them. |

---

## How the pieces connect

One assembly runs through the package in this order. Every arrow is a file in
`scripts/foundationpose_results/` or a ROS topic/service; the calibration inputs on the
right are what every number downstream depends on.

```
 RealSense D435 on the wrist ──► realsense_camera_node ──► /camera/{color,depth}/…, camera_info
       │                                                         │
       │ camera_extrinsic_tf_publisher ◄── notebooks/T_tcp_to_cam.npy   (hand-eye: camera in tool0)
       │ robot_state_publisher         ◄── /joint_states (UR driver)      base_link → tool0 → camera
       ▼
 foundationpose_bridge_node ── HTTP over Tailscale ──► fp_server.py (GPU host):
   ~/capture (freeze a frame)    rgb/depth/camera.json → SAM2 mask ← click (gesture_control_node or operator)
   ~/trigger                     → PPF classifier names the CAD (models/<name>.ply) → FoundationPose 6D pose
       │  writes detection_pem.json (obj_name, R, t), detection_ism.npz (mask), object_name.txt
       ▼
 icp_pose_refiner_node
   (tracking)       tracking_source=fp (default): fp_tracker_node streams every frame to fp_track_server.py
                    (this laptop's FoundationPose container, ws://127.0.0.1:5001, GPU) and publishes
                    /perception/fp/pose; the ICP node puts each pose into base_link and draws the part
                    (green model cloud). tracking_source=icp: ~/run_icp + the ICP tracking tick (Phase 2)
   ~/save_object    robust mean of the tracked poses since the part came to rest, then (fp) ICP on 5 fresh
                    live clouds from it → the part is baked into the SEPC (static_env.ply/.npy) and
                    assembly.json gets {model, pose_static, pose_stats (+ icp_refine)}
   ~/refine_pose    MULTI-VIEW: the robot looks at the saved parts from 4 close views (0.4 m), captures each
                    (median of 16 frames), refines all parts jointly against all views, estimates and takes
                    out the camera's translation error, measures the fit-up gaps (ISO 5817 warning) and
                    writes the refined poses back to assembly.json + the SEPC; capture in multiview/<ts>/
   ~/welding_points MODE A: models/weldgen_objects.json places each part as a weld_generator primitive at
                    its pose_static → D4 accessibility rule under a pose tolerance → welding_seams.json
                    (every face pair: weldable / reason, class, polyline, approach axis, fit-up)
                    → tackrule-0.1 → welding_tacks.json (point, segment, approach, tack_no, order)
                    → topics /perception/icp/{static_env, welding_points, welding_tacks, welding_tack_labels}
       ▼
 scripts/tack_reachability.py (no ROS)   welding_tacks.json + assembly.json + weldgen_objects.json
   + config/pen_tool.json (tip, envelope) + config/marking.json (scan home = branch lock)
   → for every tack: elbow-up IK on the locked branch, one work-angle tilt + roll per seam,
     collision clearance of arm + tool vs parts (admittance_control/collision.py) → tack_reach.json
   tack_reach_marker_node shows it in RViz (pen axis per tack, green/red, arm + tool envelope)
       ▼
 tack_marking_node (real robot)  tack_reach.json (+ welding_tacks/seams.json for strokes)
   ~/plan   transit paths from the current joints (straight, else OMPL's AnytimePathShortening in C++,
            _transit_cpp; spline + TOTG), descent IK chains (the report's roll, else the next free roll)
   ~/next   transit → force-gated descent (FollowJointTrajectory goal cancelled at 1.5 N on the wrench)
            → dot, or the stroke (tack segment / whole seam, contact-referenced, force-corrected depth)
            → retract along the pen        writes tack_marks.json: tip at contact, depth along the pen,
   ~/all, ~/home, ~/abort                  per-chunk stroke forces  ← the validation of the whole chain
```

What depends on what, in one sentence each:

- **The kinematic model** (`config/ur5e_calibration.yaml`) is the robot's own factory calibration; TF, the UR driver and every planner use it. A mismatch here moved the camera 0.55 deg and the pen 2-4 mm (§14).
- **The camera's depth** must agree with the robot's frame across the working range: the D435 read depth too long, growing with range squared (~7 mm at 0.6 m), until a Tare against a distance computed from the robot fixed it (§16).
- **The extrinsic** (`notebooks/T_tcp_to_cam.npy`) turns camera poses into `base_link`; every registered pose, seam, tack and mark inherits its error. It is solved from `handeye_samples.npz` with the pendant TCP composed in; `T_tcp_to_cam.json` records that.
- **The pendant TCP** must be composed into the extrinsic (the capture reads the robot at the active TCP) and is also the pen tip in `config/pen_tool.json`. `tcp_offset_probe.py` reads it from the driver.
- **The CAD library** (`models/`) must hold the same meshes the server classifies against, and every mesh mode A should compute seams for needs an entry in `weldgen_objects.json`. A part without one (the scanned Phase 9 parts) gets its seams from the placed meshes instead (`mesh_seams.py`, 2026-12-16; the reply says so and names the parts): a member standing on a surface is covered, butt / edge / lap / corner joints of plates are not yet.
- **`weld_generator`** (the sibling repo, path in the `weldgen_path` parameter) supplies the seam rule (`accessibility`), the primitives (`geom`) and the tack rule (`tacks`); it is imported at call time, nothing here forks it.
- **`assembly.json`** is the hinge between perception and motion: it is what `~/welding_points`, `tack_reachability.py` and `tack_marking_node.py` all read. `~/reset_environment` archives it with everything derived from it.
- **The controllers**: motion goes to `/scaled_joint_trajectory_controller/follow_joint_trajectory` (active on the UR driver), forces come from `/force_torque_sensor_broadcaster/wrench` at 500 Hz; no Servo, no switching. The drawing stack (drawing_action_server + TOTG) is a separate, older motion path for the orthogonal drawing tool.

Files of one assembly in `scripts/foundationpose_results/`, in the order they appear:

| File | Written by | Read by |
|---|---|---|
| `rgb.png`, `depth.png`, `camera.json` (in `rgb_depth_to_send/`) | bridge `~/capture`/`~/trigger` | the pose server |
| `detection_pem.json`, `detection_ism.npz`, `mask.png`, `vis_pose.png`, `object_name.txt` | bridge (from the server's reply) | ICP `~/run_icp` |
| `static_env.ply/.npy`, `assembly.json` | ICP `~/save_object` | ICP (reloaded after a restart), `~/welding_points`, `~/export_mesh`, `tack_reachability.py`, `tack_marking_node` |
| `assembly_mesh.ply` (also copied to `models/`) | ICP `~/export_mesh` | bridge `~/add_model` → the server |
| `welding_seams.json`, `welding_tacks.json`, `welding_points.npy/.ply` | ICP `~/welding_points` | `tack_reachability.py` (tacks), `tack_marking_node` (strokes), RViz |
| `tack_reach.json` | `tack_reachability.py` | `tack_reach_marker_node`, `tack_marking_node ~/plan` |
| `tack_marking_plan.json`, `tack_marks.json` | `tack_marking_node` | you: the contact depths and stroke forces are the validation numbers |
| `multiview/<timestamp>/` (`capture.json`, `view_<k>.npz`, `assembly.json`) | ICP `~/refine_pose` | `multiview_refine_offline.py` (replay); the record of what the camera saw |
| `previous_assemblies/<timestamp>/` | ICP `~/reset_environment` | nothing; the archive |

---

## Data flow

### A. Surface drawing

```
plane JSON ──▶ drawing_dispatcher
                 │  generate primitive (line/triangle/square/circle) on the plane
                 │  validate reachability with the orthogonal tool
                 ▼
        action: execute_drawing (waypoints + orientation, base_link)
                 │
                 ▼
        drawing_action_server   (state machine, all planned in joint space)
          RETRACT_UP → [HOMING] → RRT → DESCENT → DRAWING → ASCENT
          uses admittance_control.kinematics (FK/IK/RRT-Connect/Bezier)
                 │  raw joint waypoints
                 ▼
        service: compute_totg  →  totg_service_node (C++, MoveIt TOTG)
                 │  time-parameterized JointTrajectory
                 ▼
        ros2_control joint_trajectory_controller  →  robot (real or Isaac)
```

### B. Admittance (surface following under force)

```
/force_torque_sensor_broadcaster/wrench ─▶ cartesian_admittance_controller
    X/Y track nominal path, Z = 1-DoF admittance to hold contact force
                 │  TwistStamped
                 ▼
       /servo_node/delta_twist_cmds  →  MoveIt Servo  →  robot
```

### C. Perception → pose → ICP

```
camera ─▶ /camera/color/image_raw ─┐
         /camera/depth/image_rect_raw ─┼─▶ depth_image_proc ─▶ /camera/depth/color/points
         /camera/color/camera_info ─┘                             (organized XYZRGB)
                 │
   trigger ▶ foundationpose_bridge_node ──HTTP POST rgb+depth+camera+click──▶ FoundationPose server (fp_server.py, GPU)
                 │        (click → SAM2 mask → PPF classifies the CAD → register)
                 │  ◀── pose 4x4 [m] + object_name + classification table
                 │       + artifacts (detection_pem.json[obj_name], detection_ism.npz, mask.png, vis_pose.png, object_name.txt)
                 ▼
        /perception/detections   (Detection3DArray; class_id = classified CAD name)
        /perception/object_name  (std_msgs/String, latched)
                 │                                   │
                 ▼                                   ▼
   detection_marker_node                    icp_pose_refiner_node
   → /perception/detection_markers          Phase 1 (~/run_icp, once): read obj_name →
     (pose triads, labels, and an             load models/<obj_name>.ply → mask ∩ cloud
      oriented CAD wireframe box on            → point-to-plane ICP → seed current_pose
      the highest-scoring detection)         Phase 2 (timer, no pose server): dynamic
                                               CropBox around current_pose → Fast-
                                               ICP (Anderson-accel. point-to-plane)
                                               → update pose every frame
                                               → /perception/icp/scene_cloud (white)
                                               → /perception/icp/model_cloud (green)
                                               → /perception/icp/refined_pose + TF
                                               → /perception/icp/crop_box (Marker)
```

The server no longer needs to be told which part is on the table: a **PPF
classifier** (`ppf_classifier.py`) matches the masked depth cloud against a library
built from every CAD in `CAD_DIR`, and the winning *name* selects the mesh
FoundationPose registers against ([Algorithms §12](#12-ppf-object-classification)).
The bridge republishes that name — as the detection's `class_id` and on the latched
`/perception/object_name` — and the ICP node resolves it to `models/<obj_name>.ply`,
so the whole chain follows the classified part automatically.

**Who supplies the click.** FoundationPose has no detector, so something must say
which pixels are the object. Either the client sends the points, or the server
opens a window on the GPU host and blocks until an operator clicks it. Sending
them from the client is the normal path (and lets the server container run
without X11 forwarding); the window is the fallback and still works untouched.

A click only means something against the exact image it was picked on, so the
capture is split in two ([Gesture control](#e-gesture-control) drives both):

```
~/capture ─▶ bridge freezes one synced RGB-D pair, writes it to the transfer dir,
             republishes the colour image on /perception/frozen_rgb (latched)
                 │
                 ▼   operator picks points on THAT image
             /perception/sam2_click  (std_msgs/String, JSON)
                 {"stamp_ns": <frozen frame stamp>, "points": [[u,v], …],
                  "labels": [1,0,…]}       1 = object, 0 = not-object
                 │
                 ▼
~/trigger  ─▶ POSTs the frozen frame + click + click_labels; SAM2 runs headless
```

`stamp_ns` must match the frame the bridge is holding — that check is what makes
"did the operator point at the picture we are about to send?" an assertion rather
than a hope. Without it the click silently drifts onto a later frame, which is
invisible on a static scene and wrong the moment the arm (and with it the
eye‑in‑hand camera) moves. `~/clear_click` drops both the points and the frame;
`~/trigger` with nothing frozen falls back to grab‑and‑ask‑the‑host.

Negative points let SAM2 be told what *not* to grab, which is how you stop it
swallowing a neighbouring part pushed flush against the target. At least one
positive point is required — negatives only carve, they cannot start a mask.

**Tracking (since 2026-10-06: FoundationPose, `tracking_source:=fp`).** The registration
seeds `fp_tracker_node`, which streams every RGB-D frame to `fp_track_server.py` in this
laptop's FoundationPose container: refiner only, `track_one` from the last pose, 25–29 Hz,
70–90 ms. The robot's own motion is cancelled with TF at each image stamp. A lost part is
re-registered on the desktop from a projected mask, no click. The ICP node consumes
`/perception/fp/pose` (static frame, image stamp), shows the part, and at `~/save_object`
refines the resting pose with ICP: a tracker answers "where is it now", the save needs
"where exactly" (`notes/realtime_fp.md`).

The older **ICP tracking loop** (`tracking_source:=icp`) is the
[`notes/realtime_icp.md`](notes/realtime_icp.md) methodology: the detection only
*initializes* the pose, then a CropBox that follows `current_pose` replaces the mask and
Fast-ICP re-aligns the CAD to the live cloud every tick; if ICP fitness drops below
`lost_fitness` tracking pauses for a fresh re-seed (§7).

### D. Assembly → weld seam

Once a part is tracked, `~/save_object` **bakes its CAD cloud at the refined
pose into the SEPC** (Static Environment Point Cloud) — a growing model of
everything already placed, held in `base_link` because the eye-in-hand camera
frame moves. The SEPC does two jobs: it makes ICP blind to already-assembled
parts, and it *is* the geometry the weld seam is extracted from.

```
        ~/run_icp (part A) → track → ~/save_object ─┐
        ~/run_icp (part B) → track → ~/save_object ─┤  (CAD auto-selected per part
                                                    │   from the classifier)
                       ~/refine_pose (optional, recommended): 4 close views,
                       all parts refined jointly, poses written back ─┤
                                                    ▼
                    SEPC = CAD(A) ∪ CAD(B)  in base_link
                    → /perception/icp/static_env  (orange)
                    → foundationpose_results/static_env.ply + assembly.json
                          │                                 │
           ~/welding_points│                   ~/export_mesh│
                          ▼                                 ▼
     mode A: weldgen primitives at the        re-instantiate each part's CAD at its
     poses → D4 rule (pose tolerance)         stored pose_static → boolean-union
     → seams + fit-up, tacks (tackrule-0.1)   → watertight faced mesh (mm)
     → /perception/icp/welding_points,        → foundationpose_results/assembly_mesh.ply
       welding_tacks, welding_tack_labels
     → foundationpose_results/welding_seams.json,
       welding_tacks.json, welding_points.ply
                                                        │
                                    set bridge model_ply_path + ~/add_model
                                                        ▼
                                    server indexes it as a new classifiable object
                                                        │
                                          ~/reset_environment
                                                        ▼
                                    SEPC dropped, assembly archived, next cycle starts clean
```

**Starting the next assembly.** Once the exported mesh is uploaded, the assembly
*is* one classifiable part and every object in the SEPC is stale — and a stale
SEPC keeps subtracting itself out of the live crop, so ICP goes blind exactly
where the next part gets placed. `~/reset_environment` drops the SEPC, the
saved‑object list and the tracking state, blanks the latched RViz clouds, and
moves `static_env.*` / `assembly.json` / `welding_points.*` / `welding_seams.json` / `welding_tacks.json` / `assembly_mesh.ply`
into `<save_dir>/previous_assemblies/<timestamp>/`.

The files have to *move*, not just be forgotten: `welding_points` and
`export_mesh` reload them from disk whenever the in‑memory SEPC is empty (that
lazy reload is a feature — it survives a node restart), so leaving them in place
would resurrect the old assembly at the next call. They are archived rather than
deleted because you have usually just exported a mesh from them.

`assembly.json` records each frozen part's CAD filename **and** its refined 4×4
`pose_static`, which is what makes `~/export_mesh` possible: rather than
reconstructing a mesh from the faceless SEPC points, it reloads the *original* CADs,
places them at those poses, and boolean-unions them into a CAD-exact watertight mesh
([Algorithms §13](#13-assembly-mesh-export)). That mesh is the one artifact the
server's `/add_model` will accept — the raw `static_env.ply` is a point cloud with no
faces and is rejected.

Every tracking tick, the live crop is transformed into `base_link` and points
within `bg_subtract_dist_m` of the SEPC are deleted, so part B's ICP cannot snap
onto part A when the two are pushed flush ([`notes/model_based_background.md`](notes/model_based_background.md)).
The same transform applies the **ground cut** (`z <= ground_z_m` is the bench;
[`notes/ground_removal.md`](notes/ground_removal.md)).

**Multi-view refinement (`~/refine_pose`, between `save_object` and `welding_points`).**
A single scan from the scan home (~0.6 m) leaves every saved pose with that view's
camera error, and a thin standing plate's rotation in its own plane barely constrained.
`refine_pose` (`multiview_service.py`) plans 4 views around the centre of the saved parts
at 0.4 m (`multiview.py`: seam-region coverage, IK on the elbow-up branch, collision at the
20 mm transit clearance), drives the robot to each **once** (force-watched trajectories,
`motion.py`), takes the per-pixel median of 16 fresh frames and the camera pose from TF,
returns home, and saves the capture to `multiview/<timestamp>/`. Everything after that is
computation on the saved data (`multiview_capture.refine_capture`, the same function the
offline replay runs): the parts **take turns** being refined against all views (2 rounds,
the others held still), the camera's translation error `d` is estimated from how the
views disagree and taken out of the views *and* of the saved poses (online
self-calibration, iterated), the result is judged (correction limits, overlap, fit-up
change in unmeasured directions), the gap between resting parts is measured against the
ISO 5817 no. 617 fillet limit (a warning, never a rejection), and accepted poses are
written back to `assembly.json` and the SEPC. `/perception/icp/multiview_cloud` shows the
stacked views coloured by view, `/perception/icp/multiview_views` the camera arrows.
`mv_dry_run:=true` only plans and shows the views; `mv_capture_here:=true` captures one
view where the arm is, no motion. The maths is [§15](#15-multi-view-close-range-refinement).

### E. Gesture control

`gesture_control_node.py` runs MediaPipe's gesture recognizer on the **RealSense
colour stream** — not a separate webcam — and turns one‑shot gestures into the
service calls above.

Using the same camera is what makes pointing work at all. The hand and the
workpiece are then in one image, so the index fingertip lands on a RealSense
pixel *directly*: no calibration between two cameras, no coordinate mapping, no
mirroring. The cursor appears where the finger physically is, over the thing
being pointed at.

```
/camera/color/image_raw ─▶ GestureRecognizer ─▶ GestureLatch ─▶ Trigger clients
                        └▶ index fingertip ──▶ DwellCursor ──▶ /perception/sam2_click
                                           └─▶ (idle) /gesture/aim ─▶ camera_aim_node
/perception/frozen_rgb  ─▶ the image drawn on and picked against
```

| Gesture | Idle | Segmenting (a frame is frozen) |
|---|---|---|
| `ILoveYou` | `~/capture` — freeze a frame | re‑capture (replaces a bad freeze) |
| `Pointing_Up` | **aim**: the wrist camera turns to centre the fingertip (`camera_aim_node`, below) | move the cursor; hold still `dwell_sec` → *pending* point |
| `Thumb_Down` | `~/clear_click` | commit pending as **negative** — "not this one" |
| `Thumb_Up` | — | commit pending as **positive**, publish, `~/trigger` |
| `Closed_Fist` | fp: **held `motion_hold_sec` (2 s)** → `~/refine_pose`, **the robot moves** to its close views; icp: `~/run_icp` | same |
| `Open_Palm` | fp: `~/welding_points` (an open hand is how a part is placed and false-fires - 20+ times on 2026-10-06 - so it gets the harmless action); icp: `~/stop_tracking` | undo the last point |
| `Victory` | `~/save_object` | `~/save_object` |

With FoundationPose tracking (the default) the tracker starts by itself from the registration `Thumb_Up` produces and needs no gesture, so the fist and the palm drive the rest of the cycle: register → place → `Victory` save → (next part) → `Closed_Fist` held 2 s refine_pose → `Open_Palm` welding_points. Restarting the tracker by hand is `ros2 service call /icp_pose_refiner/start_tracking std_srvs/srv/Trigger`. The gesture node's `tracking_source` must match the ICP node's.

*Camera aim (2026-10-15).* Before the capture, `Pointing_Up` steers the camera: the gesture node publishes the fingertip pixel (with the image's stamp) on `/gesture/aim` after `aim_frames` (3) consecutive pointing frames, and `camera_aim_node.py` turns the camera until the fingertip sits in the middle of the image. The camera turns about its own optical centre with its roll held at the home view, so only where it looks changes. The control law (`admittance_control/camera_aim.py`) is a filtered P loop, not a PID: a One-Euro filter on the fingertip ray, gain 1.25 /s, a deadband of 5 % of the image width with hysteresis, 7.5°/s, a 30°/s² acceleration cap and two smoothing lags. (Until 2026-10-22 these read 2.5 /s, 15°/s and 60°/s²: `kinematics.ur5e_jacobian` doubled its angular rows, so the arm turned at half the command. The fix halved the commanded values, so the speeds are the ones tested.) The latency compensation is exact: with the camera only rotating about its optical centre, the base-frame ray of a still fingertip does not depend on its depth, so the ray measured on a 0.1 s old image is turned into the current camera frame using the camera pose at that image's stamp (the exposure since 2026-10-22, when the camera node stopped stamping the publish time). The node computes joint rates (damped least squares on the calibrated Jacobian) at 125 Hz on `/camera_aim/joint_rates`. The C++ `aim_rate_relay` ramps between them and sends them to the UR driver's `forward_velocity_controller` at the UR's 500 Hz. Sent directly at 50 Hz, every new rate was a velocity step the arm applied as a torque kick, and the wrist buzzed: a 50 Hz line in the joint velocities and 3.4× the idle effort ripple (2026-10-16, `scripts/aim_bag_report.py`). The relay stops the arm by itself if the aim node goes silent for 0.1 s, even after a `kill -9`. The aim node switches the joints back to `scaled_joint_trajectory_controller` once the arm is still again. Safety: a deadman (no fingertip for 0.3 s → it ramps to a stop, so any other gesture stops it too), ±35° pan / ±25° tilt from home, a 0.3 s look-ahead against the collision model (table plane, fixtures, arm and pen), the branch lock, the wrist singularity, |F| > 15 N, and stale joint states. It only starts from a still arm with the camera within 5 cm of its home position, and the gesture node does not aim while a `refine_pose` call is running. `dry_run` (the default) moves a simulated arm and logs where the camera would turn.

`Thumb_Down` is the one gesture that means different things in the two modes,
because a negative click is only meaningful while points are being picked. The
current mode is drawn in the window so it is never ambiguous.

**Two details worth knowing before tuning it.**

*Debouncing.* Raw per‑frame gestures flicker during transitions and a held pose
repeats at frame rate, so `GestureLatch` requires `stable_frames` consecutive
identical frames and fires once on the rising edge. What re‑arms it matters more
than it looks: passing through neutral does, but neutral cannot be *required* —
`Pointing_Up → Thumb_Up` are two poses one finger apart and the recognizer
frequently slides straight between them without ever reporting `None`. A
neutral‑only latch swallows every thumbs‑up that follows a point, which is the
one gesture the segmentation flow depends on. So a stable run of a *different*
gesture re‑arms it too, and `cooldown_sec` stays short (0.4 s) because repeats
are already blocked by tracking which pose last fired.

*Occlusion.* The gesture that triggers the capture needs the hand in view, so the
hand is in the frozen frame. Keep it to the side of the part when signing
`ILoveYou`. The window shows the frozen frame itself, so a hand across the
workpiece is visible immediately — sign `ILoveYou` again to re‑freeze.

**Orientation sensitivity.** MediaPipe's landmark stage tolerates rotation well,
but the *gesture classifier* is deliberately orientation‑dependent: `Thumb_Up`
and `Thumb_Down` have identical hand geometry and differ only by orientation in
the image, so a rotation‑invariant classifier could not separate them at all. It
was trained on roughly upright, camera‑facing hands. On a wrist‑mounted camera
"upright" moves with the arm, so present the hand upright relative to the image,
or retrain the classifier head with MediaPipe Model Maker for your viewing angle.

---

## Node reference

### Robot description & control

| Node (exec) | Lang | Role | Key I/O |
|---|---|---|---|
| `robot_state_publisher` | — | Publishes the UR5e TF tree from joint states | in: `/joint_states` (real) or `/isaac_joint_states` (sim); out: `/tf` |
| `totg_service_node` | C++ | Time‑Optimal Trajectory Generation (MoveIt TOTG, Kunz & Stilman). Turns raw joint waypoints into a timed trajectory. No URDF needed. | srv: `compute_totg` (`ComputeTOTG`) |
| `admittance_control_jacobian_node` | C++ | UR5e Jacobian / twist utilities via MoveIt robot model | in: `/joint_states`; out: twist/Jacobian |
| ros2_control controllers | — | `joint_trajectory_controller`, `force_torque_sensor_broadcaster`, etc. | see `config/ros2_controllers.yaml` |

### Drawing pipeline

| Node (exec) | Role | Key I/O |
|---|---|---|
| `drawing_dispatcher.py` | Loads a plane JSON, generates a geometric primitive on it, checks reachability, and sends it to the action server. `trajectory_key` ∈ {random, line, triangle, square, circle}. | action client: `execute_drawing` |
| `drawing_action_server.py` | Per‑goal state machine (`RETRACT_UP → [HOMING] → RRT → DESCENT → DRAWING → ASCENT`). Pre‑computes the whole motion in joint space (IK, RRT‑Connect, Bézier smoothing) then times it via TOTG. Keeps the tool normal to the surface. | action server: `execute_drawing`; srv client: `compute_totg`; out: JointTrajectory |
| `cartesian_admittance_controller.py` | Surface following: X/Y track the nominal path, Z uses a 1‑DoF admittance model to hold target contact force. | in: `/force_torque_sensor_broadcaster/wrench`; out: `/servo_node/delta_twist_cmds` (MoveIt Servo) |
| `move_to_object_node.py` | Test node: move the pen tip to a standoff in front of the best SAM‑6D detection, approaching along the camera ray. Safety‑gated by a `~/go` service; `dry_run` supported. | in: `/perception/detections`, TF; srv: `~/go`; out: `/welding/target_tip`, `/welding/target_flange`, JointTrajectory |

### Perception & camera

| Node (exec) | Role | Key I/O |
|---|---|---|
| `realsense_camera_node.py` | **Real** RealSense D435 front‑end. Streams color + depth (depth aligned to color), publishes matching `CameraInfo`, writes live intrinsics to `camera.json`. All three carry one stamp: the colour frame's capture time on the host clock, by default mid-exposure (`stamp_source`: `mid_exposure` / `frame` / `now`; `admittance_control/frame_stamp.py`). Until 2026-10-22 it was the publish time, after the alignment. A frame whose own time is unusable gets `now()` and a warning; every `stamp_report_sec` (30) it logs the stamps' age at publish (median, p95). | out: `/camera/color/image_raw`, `/camera/depth/image_rect_raw` (16UC1 mm), `/camera/color/camera_info` |
| `realsense_sim_camera_node.py` | **Sim** front‑end + digital‑twin fixups. Relays Isaac's `*_sim` RGB‑D, adds a realistic depth‑noise model, and (parameters, off by default) **rewrites the empty Isaac `frame_id`** to `camera_color_optical_frame` and **synthesizes `CameraInfo`** (Isaac's graph publishes none). Intrinsics default to the real camera's (the twin shares them). | in: `/camera/color/image_raw_sim`, `/camera/depth/image_rect_raw_sim`; out: same topics as the real node |
| `camera_extrinsic_tf_publisher.py` | Broadcasts the static eye‑in‑hand extrinsic `tool0 → camera_color_optical_frame` from a 4×4 `.npy` (hand‑eye calibration, `notebooks/T_tcp_to_cam.npy`). **This is what puts perception in the robot frame.** | out: static `/tf` |
| `foundationpose_bridge_node.py` | **The pose bridge in use.** `~/capture` freezes one synced RGB‑D pair and republishes its colour image on latched `/perception/frozen_rgb` for the operator to pick points on; `~/trigger` POSTs that frozen frame — plus any click points received on `/perception/sam2_click` — to `fp_server.py`, and republishes the reply as `Detection3DArray` **plus the classified object name** on latched `/perception/object_name`. A click whose `stamp_ns` does not match the held frame is refused, so a pixel picked on one image can never be segmented on another. `~/trigger` with nothing frozen grabs the latest pair and sends no click, leaving the server to ask a human (hence `request_timeout_sec` = 300). The pose comes back as a 4×4 **in metres** — no mm→m division, unlike SAM‑6D. Saves server artifacts to `foundationpose_results/`. `~/add_model` uploads the `.ply` at `model_ply_path` to the server's `/add_model` so a newly-generated part becomes classifiable without a restart. | in: color+depth, `/perception/sam2_click`; srv: `~/capture`, `~/trigger`, `~/clear_click`, `~/add_model`; out: `/perception/detections`, `/perception/object_name`, `/perception/frozen_rgb` (all latched) |
| `fp_tracker_node.py` | **Live FoundationPose tracking** (`notes/realtime_fp.md`). Seeds from the bridge's latched detection (pose + PPF name, stamped with the registered frame), pairs RGB-D by stamp and streams the newest frame (≤ 2 in flight, raw bytes on localhost, `T_base_cam` from TF at each image stamp) to `fp_track_server.py` in this machine's FoundationPose container (`ws://127.0.0.1:5001`, refiner only; the 8 GB laptop GPU cannot register). Publishes the pose every tracked frame (25–29 Hz, 70–90 ms on the laptop), TF `camera_color_optical_frame → fp_object` at the image stamp, a latched CAD mesh marker (frame-locked) and a JSON status at 2 Hz. LOST (fit < 0.5 for 3 frames) → one frame + the CAD silhouette as mask to the desktop's `/predict_pose`, restart from the answer, no click. Reconnects by itself. Started by `pointcloud.launch.py` (`tracking_source:=fp`, the default). | in: rgb, aligned depth, camera_info, `/perception/detections`, TF; out: `/perception/fp/pose`, `/perception/fp/status`, `/perception/fp/marker`, TF `fp_object`; srv: `~/start`, `~/stop`, `~/reseed` |
| `camera_aim_node.py` | **Finger-pointing camera aim.** Turns the wrist camera (about its optical centre, roll held) until the fingertip from `/gesture/aim` is centred: joint rates at 125 Hz through `aim_rate_relay` to `forward_velocity_controller`, which it switches in and out by itself; deadman, excursion limits, collision look-ahead, wrench abort. Refuses to start without the relay. `dry_run` by default. See [§E](#e-gesture-control). | in: `/gesture/aim`, `/joint_states`, `/camera/color/camera_info`, the F/T wrench; out: `/camera_aim/joint_rates`, `~/status`; calls: `/controller_manager/{list,switch}_controller` |
| `aim_rate_relay` (C++) | **The aim's rates at 500 Hz.** Ramps linearly from one input to the next over the measured input period (8 ms of delay) and publishes at the UR's control rate, so the commanded velocity has no steps. Clamps speed (0.6 rad/s) and acceleration (4 rad/s²); no input for 0.1 s → ramps to zero at 2 rad/s² and goes quiet. | in: `/camera_aim/joint_rates`; out: `/forward_velocity_controller/commands` |
| `gesture_control_node.py` | **Hands‑free operator console.** Runs MediaPipe's gesture recognizer on the RealSense colour stream, turns the 7 built‑in gestures into `Trigger` calls on the bridge and the ICP node, and turns the index fingertip into a SAM2 click via dwell‑to‑latch (before the capture, into the camera aim on `/gesture/aim`). Draws the frozen frame with the cursor and picked points so what the server will see is exactly what the operator sees. Needs `gesture_recognizer.task` (`model_path`). See [Data flow §E](#e-gesture-control). | in: `/camera/color/image_raw`, `/perception/frozen_rgb`; out: `/perception/sam2_click`; calls: bridge `~/capture`/`~/trigger`/`~/clear_click`, ICP `~/save_object`, and with FoundationPose tracking `~/refine_pose` (fist held 2 s) / `~/welding_points` (palm), with ICP tracking `~/run_icp` / `~/stop_tracking` |
| `fp_server.py` | The **FoundationPose Flask server** (GPU machine, not the robot). `POST /predict_pose` with rgb/depth/camera → SAM2 mask from a click → **PPF classifier names the CAD** → `reset_object()` to that mesh → `register()`. Has **no detector of its own**: send a `mask` file, or `click` (`{"u":…,"v":…}` or `[[u,v],…]`) with optional parallel `click_labels` (1 = object, 0 = not‑object), to skip the window entirely — with a click it never needs `DISPLAY`, so the container can run without X11 forwarding. Click points are validated against the frame they arrived with, so a client that latched a pixel on a differently‑sized image is rejected (400) rather than quietly segmenting the wrong thing. Also serves `POST /classify` (classification only, ~1 s, for bring-up) and `POST /add_model` (index a new `.ply` into the live library and persist it). Re‑emits the result in SAM‑6D's on‑disk format (now with `obj_name`) so the ICP node needs no changes. Set `PPF_ENABLE=0` to pin it to a single `MESH_PATH` like before. | HTTP `:5000/{predict_pose,classify,add_model,health}` |
| `sam6d_bridge_node.py` | *Superseded by the FoundationPose bridge.* Same trigger→POST→publish cycle against `server.py`, parsing a list of detections (`R`, `t` mm→m). Still installed so an old SAM‑6D setup can be run for comparison. | in: color+depth; srv: `~/trigger`; out: `/perception/detections` (latched) |
| `server.py` | *Superseded by `fp_server.py`.* The SAM‑6D Flask server: instance seg (FastSAM/SAM) + pose estimation against `CAD_PATH`, re‑running `demo.sh` per request. | HTTP `:5000/predict_pose` |
| `detection_marker_node.py` | Converts `Detection3DArray` → RViz `MarkerArray` (RViz has no native `vision_msgs` display). Draws a pose triad + sphere + label per detection, and an **oriented CAD wireframe box** on the highest‑scoring detection. | in: `/perception/detections`; out: `/perception/detection_markers` |
| `icp_pose_refiner_node.py` | **Real‑time object tracker + assembly/weld model** (`notes/realtime_icp.md`). *`tracking_source` (2026‑10‑06): `fp` (default) = FoundationPose's GPU tracker (`fp_tracker_node.py`) follows the part, `icp` = the ICP timer below. With `fp` the ICP timer idles, every `/perception/fp/pose` is put into `base_link` with TF at its own image stamp, `~/save_object` averages the frames at rest, **refines that pose with ICP on 5 fresh live clouds** (`fp_save_icp`: the FoundationPose-only saves interpenetrated 6-11 mm; used only with fitness ≥ 0.2 and a correction ≤ 20 mm / 8°) (`fp_save_pose_window` 75, refused when the last pose is older than `fp_max_pose_age_s` 1 s), stops the tracker and waits for the next registration. RViz shows the tracked part as the usual green `model_cloud` (+ `refined_pose`, TF `sam6d_object`) at the tracker's pose and image stamp, `fp_display_hz` 10, and the layout has an `FP tracked mesh` display for `/perception/fp/marker`. ICP keeps the stationary work (`run_icp`, `refine_pose`).* *Phase 1* `~/run_icp`: reads `obj_name` from the detection, loads `models/<obj_name>.ply` (falling back to `model_path`), uses the mask (`detection_ism.npz`) to segment the object, places the CAD at the FoundationPose pose, runs ICP, and seeds `current_pose`. *Phase 2* (timer at `tracking_rate_hz`, no pose server): builds a **dynamic CropBox** (model AABB + `crop_margin_m`) around `current_pose` to isolate the object, applies **ground removal** + **model‑based background subtraction**, runs **Fast‑ICP** (Anderson‑accelerated, Welsch‑robust point‑to‑plane) from `current_pose`, updates it, and publishes the CropBox as a Marker. Pauses if fitness < `lost_fitness`. *Assembly* `~/save_object`: bakes the CAD into the **SEPC** in `static_frame` at the robust mean of the tracked poses since the part came to rest (`pose_stats.py`; the spread is written to `assembly.json` as `pose_stats`), persists it (with each part's `pose_static`), clears tracking and the latched camera-frame displays for the next part. *Weld* `~/welding_points`: **mode A** — places each saved part's `weld_generator` primitive (registry `models/weldgen_objects.json`) at its `pose_static`, judges every face pair with the D4 accessibility rule under a pose tolerance (`weld_pose_tol_mm`) — pairs with a tube or a swept band are intersected as curves instead (`curved_seams.py`: closed circle / ellipse / saddle / outline seams with per-point approach axes, `notes/curved_seams_plan.md`) —, reports the fit-up per seam, places tacks by `tackrule-0.1`, publishes seams + tacks + labels and writes `welding_seams.json` / `welding_tacks.json`; falls back to the radius-PCA detector when a part has no registry entry (§8). *Export* `~/export_mesh`: boolean-unions the saved parts' CADs at their poses into a watertight `assembly_mesh.ply` for upload as a new model. *Reset* `~/reset_environment`: drops the SEPC, the saved-object list and the tracking state, blanks the latched clouds, and archives the on-disk assembly into `previous_assemblies/<timestamp>/` so the next cycle starts clean without a restart. *Multi-view* `~/refine_pose` / `~/abort_refine` (`multiview_service.py`, parameters `mv_*`: `mv_dry_run`, `mv_capture_here`, `mv_view_distance_m` 0.4, `mv_n_views` 5 (4 until 2026-12-07), `mv_n_random_views` 0 (more views at random directions, for the view study), `mv_n_offset_views` 0 / `mv_offset_radius_m` 0.05 (random directions aimed beside the parts' centre, the study's third set), `mv_n_frames` 16, `mv_online_selfcal`, `mv_quality_level` C, `mv_max_correction_mm/deg` 20/10 (the angle was 5 until 2026-12-02, the shift 10 until 2026-12-07 and 15 until 2026-12-10), `mv_extrinsic_path`, `mv_record_selfcal`): see [Data flow §D](#d-assembly--weld-seam) and [§15](#15-multi-view-close-range-refinement); it refuses to move when the extrinsic in TF is not the file it records. Every ICP match passes a **normal gate** (`normal_gate_deg` 60): a model point pairs only with a scene point whose normal agrees, so the hidden face of a thin plate cannot latch onto its visible face (§4). `scene_from` (init only) = `pointcloud` or `depth_png`. With `use_open3d` (default), the per‑frame voxel downsample + normals run on the *cropped* cloud via Open3D (crop‑first is the key speedup); without Open3D it falls back to NumPy. The tick is further cut by `roi_crop` (slice the organized cloud to the crop box's *image* rectangle before any per‑point maths) and `noise_floor_refresh` (re‑measure the Welsch ν floor every N ticks, not every frame) — ~74 ms → ~23 ms on a 640×480 cloud, with bit‑identical output. Runs on a `MultiThreadedExecutor` so the tick cannot block the incoming cloud. | in: `/camera/depth/color/points`, TF, `/joint_states`, wrench; srv: `~/run_icp`, `~/stop_tracking`, `~/start_tracking`, `~/save_object`, `~/refine_pose`, `~/abort_refine`, `~/welding_points`, `~/export_mesh`, `~/reset_environment`; action client scaled JTC (refine_pose only); out: `/perception/icp/{scene_cloud,model_cloud,refined_pose,crop_box,static_env,welding_points,multiview_cloud,multiview_views}`, TF `sam6d_object` |
| `depth_image_proc::PointCloudXyzrgbNode` | Standard package node (launched, not in this repo). Fuses color + registered depth + `camera_info` into an organized `PointCloud2`. | out: `/camera/depth/color/points` |

### Seams, tacks and pen marking (mode A → motion)

| Node / CLI | Role | Key I/O |
|---|---|---|
| `build_weldgen_registry.py` (CLI) | Builds `models/weldgen_objects.json`: for every `.ply` in `models/`, the `weld_generator` primitive it is (an exact box → `slab`; a plate with small notches/tabs → envelope `slab` with the ignored fraction recorded; a pipe → `tube` with its base cut (flat / plane / cylinder) fitted; a rounded-rect tube → closed `swept_slab`; anything else, e.g. an open band whose wall varies, → unsupported with the measured reason) and the CAD→primitive frame. `--verify` checks every entry both ways (CAD vertices on the primitive, primitive vertices on the CAD, volume) against `--accept-mm` 0.25. `hand_edited` entries and hand-written non-slab entries are kept. | in: `models/*.ply`; out: `models/weldgen_objects.json` |
| `contact_error.py` (CLI) | Registration error of a tube-on-plate joint from the pen's own contacts (each descent stops at the touch: the tip is a point on the real part). Fits the real tube's sideways offset and the real plate's height offset to the contacts, then prints every mark's distance from the real root. Evaluation only - never fed back (2026-10-14: C1 8.8 mm / E2 8.1 mm sideways, plates 1-3 mm high). | in: `tack_marks.json` or `marks_history/tack_marks_<stamp>.json` (carries its assembly), `weldgen_objects.json`; out: a table on stdout, `--json` |
| `tack_reachability.py` (CLI) | Milestone 3: can the pen reach every tack, elbow-up, without touching anything but the tack? Reads the save dir's tacks + assembly, rebuilds the parts as collision boxes (a pipe as 6 rotated boxes, a cut pipe as sector boxes, a band as a box chain: within ~1 mm of the surface), and for every seam tries every work-angle tilt × roll on the locked branch; keeps the combination with the largest minimum clearance over approach pose, tack pose and straight descent. On a **curved** seam (round a pipe, an S-band; 2026-10-09) the approach rotates with the seam, so each tack gets its own tilt × roll (clearance up to 10 mm, then the smallest joint step) and the seam reports `n_reachable / n_tacks` with the reason for every unreachable tack (`notes/curved_seams_plan.md` step 3). `--clearance`, `--roll`, `--tilt`, `--table-z` override the config (the roll override is the tool-vs-world attribution experiment). | in: `welding_tacks.json`, `assembly.json`, `weldgen_objects.json`, `pen_tool.json`, `marking.json`; out: `tack_reach.json`, a table on stdout |
| `tack_reach_marker_node.py` | RViz view of `tack_reach.json`: the pen axis at every tack (green reachable / red not), label `seam.tack_no t<tilt> r<roll>`, the arm capsules (grey) and the tool envelope (blue) at the approach pose. | in: `tack_reach.json`; out: `/tack_reach/markers` |
| `tool_model_marker_node.py` | RViz view of `config/pen_tool.json` riding on `tool0`: holder, pen, camera arm and camera body envelopes, the pen tip, and in green the calibrated camera optical origin + axis (it must sit on the lens). Milestone 1's check. | in: `pen_tool.json`, `T_tcp_to_cam.npy`; out: `/tool_model/markers` |
| `tack_marking_node.py` | **The marking robot** (milestones 4–6). `~/plan`: from the current joints, a collision-checked transit (straight edge, else OMPL's official **AnytimePathShortening** in C++ - `transit_planner` `aps` (default since 2026-10-06; `_transit_cpp`: 4 RRT-Connect threads hybridized + shortcut until `transit_budget_s` 2 s (1 s before 2026-10-14), then until the first path at the latest `transit_max_budget_s` 10 s, on a C++ port of the collision model proven identical to `collision.py`, ~590x faster; ~6x shorter than one RRT-Connect on a front-back transit; the planning margin `aps_clearance_margin_m` is capped at half of the end poses' room, else it made them invalid - "Invalid start/goal", 2026-10-14) or `rrt_connect` (RRT + shortcut; APS's fallback is the C++ RRT-Connect, then the Python one; the path re-checks run on the C++ model); the collision model holds the parts, the **touched tilted table plane** (`notebooks/table_plane.json`, unless `marking.json` `table_z_m` is set) and the `marking.json` `fixtures`; its corners rounded by the drawing server's Catmull-Rom spline and every spline sample re-checked against the collision model - `smooth_transits`, default true since 2026-10-05) to every reachable tack's **departure point** (`marking.json` `departure_m` 100 mm out along the pen, since 2026-10-14; the 35 mm approach point when that segment is not clear) - tack to tack first as the tool's straight, or slightly bowed, **Cartesian line** (`marking.cartesian_transit`), APS only when that is blocked - the descent as an IK chain along the pen axis (departure → approach at `v_approach_m_s` 0.05, then `v_tip_m_s`, the last `slow_zone_m` at `v_slow_m_s`; its overshoot past the registered point ends at the table plane, since no surface lies beyond it, 2026-10-16), the way home; **wrist_3 kept within `marking.json` `wrist3_window_deg` (180°) of `wrist3_centre_rad`** in every pose, as the 2π-equivalent pose (the centre is the 2026-09-24 home's wrist_3, −49.3°, kept when `home_q` moved on 2026-11-03; the camera cable wraps round the wrist: on 2026-10-16 tack-to-tack continuity wound it to −287° from that home, and the cable's pull stopped two descents with a false 1.5 N contact 84 mm above SP3); publishes the tip path. At `~/next` the planned transit is joined from the arm's actual joints when they are near its start (no re-plan). `~/next` / `~/all`: transit on the scaled trajectory controller, timed by MoveIt's TOTG through `/compute_totg` (`v_joint_rad_s` 0.3, `a_joint_rad_s2` 0.5; every blended sample checked against the collision model, a trapezoidal profile when TOTG is down or leaves free space; the log names which; `pointcloud.launch.py` starts the TOTG node, `launch_totg:=false` if another launch already does); wrench bias measured at the approach point; descent at 20 mm/s **cancelled at the touch force** (the joints at the cancel = the contact); then a dot (dwell) or, with `stroke_mode:=tack|seam`, the stroke (on a curved seam each tack draws its own piece of the curve, in both modes): contact-referenced depth (measured contact + press) in 10 mm chunks with the depth corrected between chunks from the force along the pen; retract along the pen. `dry_run:=true` (default) sends nothing and keeps virtual joints. Gates: current joints clear and on the locked branch, first point within 20° of the current joints, 8 N aborts anything. The **pen tip** is the TCP active on the robot: read from the UR driver's `tcp_pose_broadcaster` at every `~/plan` (`active_tcp.py`), stored in `notebooks/active_tcp.json` for sessions without the robot (simulation), and a reach report solved with another tip is refused (since 2026-11-26; `pen_tool.json` `pen_tip_m` is only the fallback). The **visit order** is `tack_order` (`seam`, default: seam by seam, `tack_no` ascending; `rule`: tackrule-0.1's `order`; `sequenced`: `tack_order.py`, with `tack_order_step_s` 15 s for its heat model, since 2026-10-27); `tack_marks.json` records it (`sequence`, `sequence_detail`) and each tack's `t_start` / `t_end`. | in: `tack_reach.json`, `welding_tacks.json`, `welding_seams.json`, `assembly.json`, `/joint_states`, `/force_torque_sensor_broadcaster/wrench`; action client `/scaled_joint_trajectory_controller/follow_joint_trajectory`; srv: `~/plan`, `~/next`, `~/all`, `~/home`, `~/abort`; out: `~/tip_path`, `~/status`, `tack_marking_plan.json`, `tack_marks.json` (+ every run in `marks_history/` with its assembly) |
| `tcp_offset_probe.py` | Reads the pendant's active TCP relative to `tool0` from the driver (`tcp_pose_broadcaster` vs FK) and prints the `--tcp-offset` line for the hand-eye tools. Also shows the nominal-vs-calibrated FK gap (~3 mm at the tip). | in: `/tcp_pose_broadcaster/pose`, `/joint_states` |
| `pen_tip_touchoff.py` | 4-point TCP for the pen without the pendant: the tip on one fixed point from 4+ wrist orientations, `~/record` each, `~/solve` fits the tip in `tool0` and the point in `base_link` with an RMS. A cross-check now that the pendant TCP is calibrated. | in: `/joint_states`; srv: `~/record`, `~/solve`, `~/clear`; out: `notebooks/pen_tip_touchoff.json` |
| `table_touchoff.py` | *Since 2026-11-30 it reads force, tip and joints from the controller over RTDE (`rtde_ip`, reading only, beside the driver): the driver's 500 Hz topics reached the node up to 120 ms late and a contact seen late left the pen pressed on the table. Any descent that ends otherwise than in free air is followed by a lift from the arm's present joints; a run that met a force it does not understand makes no further moves (`notes/accuracy_chain_log.md`).* Measures the table plane with the pen, no camera: from a pen-down start 3–8 cm above an empty table, touches a regular hexagon (10 cm edges) plus its centre; each touch is two-speed (fast to find the table, back off 3 mm, slow touch recorded), cancelled at the touch force; the tip is read from the driver's calibrated TCP pose. Fits the plane (height at the centroid, tilt, RMSE over 7 points, repeatability with `repeats` > 1) and writes `notebooks/table_plane.json`, which the real-robot launch hands to the ICP node's ground cut automatically (the cut follows the measured plane: the bench table is tilted 1.57° in `base_link`). Two-speed touches with an immediate, never-blocked release. `dry_run:=true` by default checks every spot's IK. `mode:=tcp_check` is the roll test quantified: one spot of the measured plane touched vertically at rolls 0/90/180/270 and tilted 30° toward four azimuths; the contact heights against the plane give the pen-tip (TCP) error by least squares → `notebooks/tcp_check.json`. | in: `/joint_states`, wrench, `/tcp_pose_broadcaster/pose`; action client scaled JTC; srv: `~/run`, `~/abort`; out: `notebooks/table_plane.json` |
| `check_registration.py` | The registration against the LIVE cloud, face by face: per visible face the median offset and its drift across the face (a plate straddling its own two faces drifts by about its thickness). Run right after registering, with the parts untouched. Both sides go through the same TF and extrinsic, so a calibration error is invisible here - that is what `touch_probe` is for. | in: `/camera/depth/color/points`, TF, `assembly.json` |
| `touch_probe.py` | The pen as the reference: freedrive the tip lightly onto a surface, run it; prints the tip against the pen-measured table plane (the pen-length check on the bare table) and against the nearest face of every registered part (+ = the real surface lies outside the registered one), and against the tacks. | in: TF `tool0_controller`, `table_plane.json`, `assembly.json`, `welding_tacks.json` |
| `extrinsic_check.py` | The camera's view of the bare table against the pen-measured plane: `~/capture` per view, `~/report` separates a camera-fixed tilt from the table's own when the wrist yaws span 90 deg+ (`helper/calibration/refine_extrinsic_from_table.py` then corrects the camera part). Also the depth check: the same spot from 3 heights shows how the error grows with range (§16). | srv: `~/capture`, `~/report`, `~/clear`; out: `notebooks/extrinsic_check.json` |
| *(all moving nodes)* | *Since 2026-11-30 the shared executor (`admittance_control/motion.py`, used by `tack_marking_node` and the multi-view capture) reads joints and force from the controller over RTDE (`rtde_ip` / `mv_rtde_ip`, reading only) when that robot is the one on `/joint_states`, cancels a move toward a surface when the force is older than `max_force_age_s`, and returns a force over the touch threshold as a contact whatever its size (marked SEEN LATE above the abort force; `seen_late` in the marks record, left out of the view study's truth points). A descent that stops without a contact is retracted.* | |
| `notebooks/view_study_report.ipynb` | The report of one experiment folder: set `EXPERIMENT`, run all. Tables (setup, seams per stage, views, error and seam movement by view count, planned against random, self-correction on/off, camera offset, each contact, hand sheet, all tests) and figures, also written to `<folder>/figures/` as CSV, PNG and PDF. | reads `experiments/<time>_<name>/` |
| `run_view_study.sh` / `experiment_record.py` | One configuration of the view study from the saved parts to the table: one large multi-view capture (8 planned + 8 random views), seams, reach, dots, hand sheet, then `multiview_view_study.py` over every view count and both policies, replayed from the one-view poses, with a suggested view count. Everything is kept in `experiments/<time>_<name>/` (cell state, poses, each stage, the study) and `experiments/index.csv`. Asks before each robot motion; `--study-only <folder>` repeats the offline part. | run from the source tree |
| `tare_distance.py` | The ground-truth distance for the RealSense Tare calibration, from the robot: camera pose from `/joint_states` (calibrated kinematics) + the extrinsic file, the table from `table_plane.json`; also the camera's tilt to the table and how far its axis lands from the touched patch (§16). No perception launch needed. | in: `/joint_states` |
| `hand_sheet.py` (CLI) | Hand measurements at the pen's dots (`notes/hand_measurement_guide.md`). `make <marks record>` writes an empty sheet beside it (one entry per dot: which part the dot is on, its distance to the seam root along that surface, the joint's open angle; no predicted number in it). `report` turns the filled sheet into real points on both parts, their distance from the registered surfaces, and per part the shift, the turn about the vertical and the tilt with a ± (`hand_check.py`). Evaluation only. No ROS. | in: `marks_history/tack_marks_<ts>.json` (+ `_hand.json`) |
| `multiview_view_study.py` (CLI) | The view study: cuts one capture into subsets of its views (the planner's first K picks; random K-subsets of the views taken with `mv_n_random_views`), refines each with the camera self-correction on and off, and scores it against the pen's contacts (`--marks`, the distance of each contact from the parts' surfaces) and against the all-views result. With a filled hand sheet beside a record it scores the sheet's distances and angles instead of the bare contacts, and prints the SAVED pose (one view, before the multi-view) on the same readings first. `--retip` recomputes old contacts with another pen tip, `--extrinsic` replays with another hand-eye, `--json` keeps every row. Evaluation only. No ROS. | in: `multiview/<ts>/`, `marks_history/tack_marks_<ts>.json` |
| `multiview_refine_offline.py` (CLI) | Replays a saved `refine_pose` capture with everything printed (`--write` → `<capture>/assembly_refined.json`, `--record` → the self-calibration history, `--set name=value` for any knob, `--make-synthetic DIR --d x y z` for a rendered capture of the bench T with known truth). No ROS. | in: `multiview/<ts>/` |
| `selfcal_extrinsic.py` (CLI) | Combines the camera offsets the `refine_pose` runs recorded (by their information, same extrinsic file only); with 3+ agreeing runs `--write` puts `T_tcp_to_cam_selfcal.npy` next to the extrinsic, to promote by hand. | in: `notebooks/selfcal_history.json` |
| `compare_registrations.py` (CLI) | Two archived registrations of the same untouched part (e.g. wrist 180 deg apart): their difference in `base_link`. | in: `previous_assemblies/` |
| `pose_jitter_probe.py` | The registration's noise floor: listens to the ICP pose on a stationary part for N seconds and prints position std/range and orientation swing (2026-09-25: 5 mm std, 24 mm range, 6° — the reason `~/save_object` averages). Point it at `/perception/fp/pose` too, once that exists. | in: `/perception/icp/refined_pose` |

---

## Shared library modules (`admittance_control/`)

Pure Python, no rclpy — unit‑testable without ROS.

| Module | Contents |
|---|---|
| `geometry.py` | `rotmat_to_quat`, `quat_to_rotmat` |
| `kinematics.py` | UR5e FK/Jacobian, damped‑least‑squares `ik_solve`, `rrt_connect`, path smoothing (`bezier_smooth_path`, Catmull‑Rom), `plan_to_pose`. Used by the drawing action server. |
| `sam6d_io.py` | Image/HTTP/JSON plumbing for the SAM‑6D bridge: `resolve_transfer_dir`, image normalization, PNG encode, multipart POST, `parse_pem_response`, `save_artifacts`. |
| `icp.py` | NumPy ICP stack: `load_ply_mesh`, `sample_mesh_surface`, `backproject_depth`, `estimate_normals_organized` (organized‑cloud normals, no KD‑tree), `voxel_downsample`, `crop_box_mask` (oriented CropBox for tracking), `infer_pinhole_from_organized` + `box_image_roi` (project the crop box into the image so only its pixel rectangle is unpacked — see [Algorithms §7](#7-tracking-three-filters-replace-the-mask)), `NNIndex` (nearest‑neighbour structure built **once** over a fixed target; picks Open3D `core.nns` → `scipy.spatial.cKDTree` → brute force), `nearest_neighbor` (one‑shot wrapper over it), `icp_point_to_plane` (point‑to‑plane; `anderson_depth>0` enables **Fast‑ICP** — se(3)‑parameterized Anderson acceleration with a monotone‑energy safeguard; accepts a prebuilt `index` and a cached `noise_floor`). Runs pure‑NumPy on the robot side; SciPy/Open3D are optional accelerators. |
| `assembly_mesh.py` | Rebuilds a watertight CAD mesh of an assembled scene for `~/export_mesh`: `load_assembly` (read `assembly.json`), `build_assembly_mesh` (re-instantiate each CAD at its `pose_static`, scale to metres, **boolean-union**, re-centre, emit in mm), `build_and_write`. Needs `trimesh` + `manifold3d` (`pip install trimesh manifold3d`) — used only by that one service, so the rest of the stack has no new deps. |
| `table_probe.py` | `touch_pattern` (regular polygon + centre, default hexagon with 10 cm edges), `fit_plane` (least-squares plane: height at the centroid, tilt, residuals, RMSE; flags a 3-point fit as residual-free), `repeatability`. Used by `table_touchoff.py`. |
| `pose_stats.py` | `stationary_tail` (the newest run of tracked poses that describe one resting place — moving a part by hand before saving stays allowed) and `robust_pose_mean` (median translation, chordal-mean rotation, jumps rejected, spread reported). Used by `~/save_object`. |
| `weldgen_registry.py` | The part registry: `derive_box` (exact box or envelope slab + `T_cad_prim`, or unsupported with a reason), `verify_entry` (max distance of the CAD's vertices to the primitive's surface), `build_registry`, `load_registry`. |
| `seam_from_registration.py` | **Mode A.** `posed_parts` (registry entries at `pose_static`, mm), `runtime_access` (pose tolerance instead of the generator's contact tolerance), `judge_registered` / `enumerate_registered` (the D4 rule for registered parts: `clip_registered` for tilted members, the face-extent rule instead of the thickness cap, `fitup_mm`, `member_within_pose_tol`), `compute_seams` (seams as dicts, consistently oriented), `compute_tacks` (tackrule-0.1 with `tack_no` and `order`), `seams_points_m` / `tacks_points_m` (RViz clouds), `summarize`. Imports `weldgen` at call time from `weldgen_path`. |
| `tool_model.py` | `load_tool_model` (`config/pen_tool.json` + the calibration file → `ToolModel`: tip, touch force, standoff, primitives), `primitives_in` (placed by a `tool0` pose), `T_tool0_for_tip` (the `tool0` pose that puts the tip on a point with the pen along an axis at a given roll — the free-roll redundancy), `solve_tip_offset` (4-point TCP least squares). |
| `collision.py` | `ur5e_capsules` (the arm as eight capsules on `kinematics.ur5e_link_frames`: tubes displaced by the URDF's shoulder/elbow offsets and the joint housings that bridge them - shoulder, elbow, wrist_1; until 2026-11-03 the forearm ran diagonally to the wrist_1 joint origin and the elbow and wrist_1 housings were missing, so the camera hit the forearm's end twice on E2 on paths called clear), `boxes_from_parts` (mode A parts → boxes in metres), closed-form distances (segment–segment, golden-section segment–box, separating-axis box–box with no clearance margin, lowest point vs plane), `CollisionModel` (`min_distance`, `in_collision`, `is_valid` for the RRT, `report`; the tool checked against every arm capsule but the wrist_3 housing it is bolted to - only base, shoulder and upper arm before 2026-11-03). No full arm self-collision; stated. |
| `tack_reach.py` | `MarkingConfig` / `load_marking_config` (`config/marking.json`), `joint_state_to_ur_order`, the branch lock (`branch_signature`, `same_branch`, `solve_on_branch`), `pen_axis_for` (work-angle tilt about the seam tangent), `tool_only_clearance` (pose-only precheck), `plan_tacks` (tilt × roll per seam, largest minimum clearance, then least travel) and `format_report`. |
| `marking.py` | The motion computed for the marking node: `transit_path` (straight edge or RRT + `shortcut_path` under the collision model, `edge_resolution` 0.01 rad), `descent_chain`, `line_chain`, `stroke_chain`, `resample_polyline`, `stroke_targets` (dot / tack segment / seam polyline), `time_joint_path`, `time_descent`, `contact_depth_m`, `build_marking_plan` (with the overshoot judged against the tack pose's own clearance; `order` from `plan_visit`), `plan_to_dict`, `plan_visit` / `visit_order` (the visit order, `TACK_ORDERS`: `seam` = seam by seam, `rule` = tackrule-0.1's `order`, `sequenced` = `tack_order.py` on the tacks, the seams' gaps and the report's approach poses). |
| `tack_order.py` | The tack sequencing (notes/tack_ordering_plan.md, 2026-10-27), pure Python: `sequence` (the first tack between two parts at their smallest measured gap when it varies by more than 0.4 mm; then farthest-first in the seam metric; ties within one tack length broken by the coolest site under the thin-sheet source of Carslaw & Jaeger 10.2 (10), then the shortest transit, then the id; `decided_by` per step), `evaluate` (covering radius per prefix, hold step, predicted rise at each firing, travel) and `best_radius` (brute force, for the guarantee r_k <= 2 r*_k + tol). |
| `motion.py` | `TrajectoryExecutor` (uses rclpy): joint states, the wrench with a bias re-measured before free moves, FollowJointTrajectory goals with the force watchdog (abort force, a higher release limit for moves away from a contact), the joint-jump gate, abort, dry run. Parameters declared under a prefix (`''` for the marking node, `mv_` for refine_pose). Shared by `tack_marking_node` and `~/refine_pose`. |
| `_transit_cpp` (C++, `src/transit_cpp.cpp`) | The collision model ported to C++ (FK on the active kinematics, the arm capsules, the tool primitives, scene boxes, table, tool-vs-arm pairs, clearance, joint limits; built from `CollisionModel.export_spec()`, so Python stays the source of truth) and `plan()`: OMPL's official AnytimePathShortening (ROS's libompl 1.7, parallel RRT-Connect threads, hybridization, shortcutting) or one RRT-Connect, in scaled joint coordinates (path length = weighted joint travel), the GIL released while planning. `test/test_transit_cpp.py` proves it equal to the Python model. Imported from the source tree too: `admittance_control/__init__.py` extends the package path to the install space's built parts (`_transit_cpp`, `srv`, `action`). |
| `fp_stream.py` | The wire protocol to the FoundationPose tracking server (identical copy of `scripts/scripts_in_foundationpose/fp_stream.py`, checked by `test_fp_stream_copy.py`). |
| `multiview.py` | The view planner: `look_at`, `surfaces_from_models` / `box_from_model`, `seam_targets` (the seam region: a part's surface 1-30 mm from another part, with the owner per point), `visible` (depth range, field of view, incidence, occlusion by the part boxes), `nearest_in_limits`, `plan_views` (visibility first, then a lazy greedy pick with diminishing value per repeated sighting, IK on the branch, singularity and collision checks, nearest-neighbour order, transits and the way home). |
| `multiview_refine.py` | The joint refinement of touching parts (§15): `ownership` (+ dead band), `refine_part` (Gauss-Newton about the part's centre: point-to-plane data with the normal gate and Welsch weights, the saved-pose prior, the overlap rule, optional resting contact), `refine_assembly` (rounds, per-view diagnostics, the online self-calibration iterated, the prior corrected by the scan view's share), `estimate_extrinsic` (the camera translation `d` with every part's pose, one least-squares problem; information by Schur complement), `weak_directions` (absolute: std <= 0.5 mm), `judge` / `_fallback` (D7), `fitup_gap_limit_mm` (weldgen's ISO 5817 no. 617) and `fitup_warnings`. |
| `multiview_capture.py` | Captures on disk (`save_capture`, `load_capture`, `latest_capture`), `parts_from_assembly`, `preprocess_view` (organized normals towards the camera, `base_link`, crop to the parts, table cut, voxel), `refine_capture` + `format_replay` (what `refine_pose` and the offline replay both run), and synthetic captures (`render_view`: exact ray casting against the part boxes; `render_synthetic`). |
| `multiview_service.py` | `MultiviewRefiner` (uses rclpy): the `~/refine_pose` orchestration attached to the ICP node - checks, plan, motion, capture, refine, apply, record. |
| `selfcal.py` | The extrinsic translation self-calibration: `record_run`, `combine` (information-weighted over runs), `evaluate` (agreement rules), `corrected_extrinsic` (`t - R_tc d`), `write_selfcal`. |
| `kinematics.py` (additions) | `load_kinematics` / `use_kinematics` / `active_kinematics` (the calibrated kinematics file drives `ur5e_fk`, the link frames, the Jacobian and the IK), `ur5e_link_frames` (every joint frame, for the capsules), `rrt_connect(..., is_valid=, edge_resolution=)` (validity callback for the collision model; a path-order bug after odd tree swaps fixed 2026-09-24), `_edge_valid(..., is_valid=)`. |

---

## Algorithms and the maths behind them

Everything below is implemented in `admittance_control/icp.py` and
`admittance_control/kinematics.py` (pure NumPy) or in the nodes that call them.
Units are **metres and radians** unless stated. FoundationPose returns metres
directly (the server scales the CAD on load), so the bridge does **no** unit
conversion. The one place mm survives is `detection_pem.json`, which keeps
SAM‑6D's mm convention on purpose so the ICP node — which divides by 1000 — reads
both backends' captures unchanged.

### 1. Frames: how a pixel becomes a robot target

Perception happens in the camera's optical frame, but the robot only understands
`base_link`. Three transforms chain them:

```
T_base←cam(t) = T_base←tool0(q(t)) · T_tool0←cam
T_base←obj(t) = T_base←cam(t) · T_cam←obj
```

`T_base←tool0` comes from forward kinematics of the measured joint angles `q(t)`
(published by `robot_state_publisher`). `T_tool0←cam` is the **fixed hand‑eye
extrinsic**, calibrated offline into `notebooks/T_tcp_to_cam.npy`. `T_cam←obj` is
what SAM‑6D estimates and ICP refines.

The camera is **eye‑in‑hand**, so `T_base←cam` changes every time the arm moves.
This single fact drives three design decisions: the SEPC is stored in
`base_link` (a static frame) rather than the camera frame; TF lookups use the
*cloud's own timestamp*, not "now", so the pose matches where the camera was at
capture (the camera node stamps the exposure, not the publish, since 2026-10-22); and the SAM‑6D mask is only valid for the frame it was captured from.

### 2. Depth image → organized point cloud → normals

Back‑projection inverts the pinhole model. For pixel `(u,v)` with depth `z`:

```
x = (u − cx)·z / fx      y = (v − cy)·z / fz      point = (x, y, z)
```

Invalid pixels (`z ≤ 0`) become `NaN` so they survive as holes rather than
collapsing to the origin. Keeping the cloud **organized** (an `H×W×3` array, not
a flat list) is what lets normals be computed without a KD‑tree: neighbouring
array elements are neighbouring points in space, so central differences over the
pixel grid give two surface tangents, and their cross product is the normal.

```
∂X/∂u ≈ X[v, u+1] − X[v, u−1]
∂X/∂v ≈ X[v+1, u] − X[v−1, u]
n     = normalize(∂X/∂u × ∂X/∂v),   flipped so n·X < 0  (faces the camera)
```

This is O(N) with no neighbour search — the reason `depth_image_proc` is asked
for an *organized* cloud and why `icp_pose_refiner_node` rejects clouds with
`height ≤ 1`.

### 3. Voxel downsampling

Points are bucketed by `⌊p / voxel⌋` and each bucket is replaced by its
**centroid** (not by a representative point). Averaging is what makes the same
routine usable for the weld‑seam midline trick in §8. Normals carried along as
`extra` are averaged then renormalized.

### 4. Point‑to‑plane ICP

Given model points `pᵢ` and, for each, the nearest scene point `qᵢ` with unit
normal `nᵢ`, ICP minimizes the squared distance **to the tangent plane** rather
than to the point:

```
E(R, t) = Σᵢ ( ((R·pᵢ + t) − qᵢ) · nᵢ )²
```

Point‑to‑plane converges far faster than point‑to‑point because it lets the
model slide freely *along* a surface and only penalizes motion *through* it —
exactly the freedom you want when two sampled surfaces don't have corresponding
samples.

It is solved by **Gauss‑Newton under a small‑angle approximation**. Writing the
incremental rotation as `R ≈ I + [ω]ₓ` linearizes the residual to

```
rᵢ(x) ≈ (pᵢ − qᵢ)·nᵢ + x·[ pᵢ × nᵢ ; nᵢ ],     x = [ω(3), t(3)] ∈ ℝ⁶
```

so each correspondence contributes one row `Aᵢ = [pᵢ × nᵢ, nᵢ]` and one
right‑hand side `bᵢ = −(pᵢ − qᵢ)·nᵢ`, and the 6‑DoF update is the least‑squares
solution of `A x = b` (`np.linalg.lstsq`). The exact rotation is recovered from
`ω` via **Rodrigues**, `R = I + sin θ·K + (1 − cos θ)·K²` with `K = [ω̂]ₓ`, and
applied on the left: `T ← ΔT · T`. Correspondences beyond `max_corr_dist` are
dropped as outliers.

Reported metrics: `fitness = n_inliers / n_model` (what fraction of the CAD
found support — this is the number `lost_fitness` gates on) and `inlier_rmse`
(the RMS point‑to‑plane residual over inliers).

**The normal gate (2026-09-29).** The model is sampled from *every* face of the CAD,
but the camera sees only the faces turned towards it; without a gate a hidden face finds
its nearest scene point on the visible face too. On an 8 mm plate that makes a false
minimum where the model straddles its own two faces — visible face on the data at one
end, back face at the other, a lean of `atan(8/99)` — which on the bench put the weld root
10 mm off while the fit looked fine. With outward model normals `n_i` (from the mesh
winding, `sample_mesh_surface(..., return_normals=True)`) and scene normals `m_j`
oriented to the camera, a pair counts only if `(R n_i)·m_j ≥ cos 60°`; the back face is
~180° off and drops out. On the same data the ear returned to 0.3–0.8° lean and the root
to ±0.2 mm. Fitness now counts only compatible pairs (≈ 0.5 for a plate seen from one
side, not 1.0 — the old 1.0 was the warning sign).

### 5. Fast‑ICP: Anderson acceleration on SE(3)

Plain ICP is a **fixed‑point iteration** `xₖ₊₁ = G(xₖ)` on the pose, and it
converges linearly — often needing tens of iterations. Anderson Acceleration
(AA) reuses the last `m` iterates to extrapolate a better next one, turning
linear convergence into something closer to quasi‑Newton, at negligible cost.

The subtlety: AA needs a **vector space**, and `SE(3)` is a manifold — you cannot
linearly combine 4×4 transforms. So the pose is parameterized as an increment
relative to the initial guess, in the **Lie algebra** `se(3)`:

```
ξ = log(T · T₀⁻¹) ∈ ℝ⁶,      T = exp(ξ) · T₀
```

Keeping `ξ` near the origin keeps `log` well‑conditioned. AA then solves a tiny
least‑squares problem for the mixing coefficients `θ` over the residual history
`F = G(x) − x`,

```
θ* = argmin ‖ Fₖ − ΔF·θ ‖²,       x_accel = G(xₖ) − ΔG·θ*
```

and the safeguard makes it robust: the extrapolated iterate is **accepted only
if the ICP energy did not increase**, otherwise the code falls back to one plain
step and resets the history. That guarantees monotone energy decrease — AA can
only help. `anderson_depth = 0` disables it (baseline Gauss‑Newton); `5` is the
default.

### 6. Robust ICP: the Welsch kernel with dynamic ν

A hard `max_corr_dist` cutoff is a *binary* outlier decision, and it makes the
energy discontinuous — a gripper or fixture drifting into the crop box flips
points in and out and the fit jitters. `robust=true` replaces it with the smooth
**Welsch** loss on the signed point‑to‑plane residual `rᵢ`:

```
ψ_ν(r) = 1 − exp(−r² / 2ν²)          E = Σᵢ ψ_ν(rᵢ)
```

Its IRLS weight is `wᵢ = exp(−rᵢ² / 2ν²)`: a point 3ν away contributes ~1% of
its weight, so outliers *fade out* instead of being cut off. Each iteration
solves the same normal equations as §4, but with rows scaled by `√wᵢ`. This
weighted system is the **MM (majorize‑minimize) surrogate** of the Welsch
energy, so decreasing it provably decreases `E`.

The bandwidth `ν` is what decides "how far is an outlier", and the right answer
changes during convergence — so it is **annealed** rather than fixed:

```
ν_begin = 3.0 · median(|r|)                 (loose: tolerate the initial misalignment)
ν      ← 0.5 · ν  after each stage           (tighten)
ν_end   = 1/(3√3) · noise_floor(target)      (stop at the sensor's own noise)
```

`noise_floor` is measured from the data (`welsch_nu_end`): for each scene point,
take its 7 nearest neighbours, measure how far they lie **along that point's own
normal** (the local surface "thickness"), and take the median of medians. Below
that scale, residuals are sensor noise, not misalignment, and shrinking `ν`
further would start rejecting valid points. Anderson acceleration (§5) runs
inside each fixed‑`ν` stage.

This is a NumPy port of Zhang et al., *Fast and Robust Iterative Closest Point*
(the `yaoyx689/Fast-Robust-ICP` reference implementation).

### 7. Tracking: three filters replace the mask

*The ICP tracker (`tracking_source:=icp`). Since 2026-10-06 the default tracker is
FoundationPose's (`fp_tracker_node`, Data flow §C); ICP keeps the stationary refinement.*

SAM‑6D is expensive (a GPU round trip), so it runs **once**, to initialize. Every
subsequent frame the object is isolated geometrically instead
([`notes/realtime_icp.md`](notes/realtime_icp.md)):

1. **Oriented CropBox** — the model's AABB `[lo, hi]` grown by `crop_margin_m`,
   placed at the current pose. A point is kept iff `lo ≤ Rᵀ(p − t) ≤ hi`, i.e.
   tested in the *box's own frame*, so it rotates with the object.
2. **Ground removal** — transform the crop into `base_link` and drop `z ≤
   ground_z_m`. A hard Z‑cut, not RANSAC: the bench is a known constant and
   plane‑fitting can latch onto the workpiece instead.
3. **Model‑based background subtraction** — drop points within
   `bg_subtract_dist_m` of the SEPC (KD‑tree query). ICP literally cannot see
   already‑assembled parts, so part B won't snap onto part A when pushed flush.

The survivors get voxel‑downsampled, normals estimated (Open3D on the *cropped*
cloud — cropping first is the whole speedup), and fed to Fast‑ICP seeded from
the previous pose. If `fitness < lost_fitness` the object is presumed lost and
tracking pauses for a fresh SAM‑6D seed.

**Making the tick fit its period.** At `tracking_rate_hz` the whole tick has one
period to run in, and profiling a 640×480 cloud put it at ~74 ms — over budget
even at 15 Hz. Three changes bring it to ~23 ms *without changing what comes
out* (each was checked for a bit‑identical result, not just a similar one):

1. **Crop in image space first** (`roi_crop`, on by default). Filter 1 above is
   a bounded 3‑D box, so a pinhole camera sees it inside a bounded **rectangle**.
   Projecting the box's 8 corners gives that rectangle, and slicing the organized
   cloud to it means the float64 cast, the finiteness test and the oriented‑box
   test only ever touch pixels that *could* be inside the box — instead of all
   307k. The intrinsics come from the cloud itself (`infer_pinhole_from_organized`:
   an organized cloud is a back‑projection, so `u = fx·(x/z) + cx` is a straight
   line and two least‑squares fits recover K), so no `CameraInfo` subscription can
   drift out of sync with the frame being processed. When the box straddles the
   image plane the projection is unbounded and the ROI is `None`, which falls back
   to the full‑frame scan. **38 ms → 5 ms.**
2. **One `NNIndex` per tick.** ICP is ~80% of the tick and ICP is almost entirely
   nearest‑neighbour lookup — ~43 queries against the *same* target — yet the
   structure used to be rebuilt inside every one. Building it once and sharing it
   also lets Open3D's `core.nns` back it, which is ~3× faster than `cKDTree` at
   these sizes (0.31 ms vs 1.02 ms per query) for identical indices. Note
   `cKDTree`'s `workers=-1` is *slower* than a small fixed worker count here —
   thread dispatch costs more than the parallelism returns.
3. **Cache the Welsch ν floor** (`noise_floor_refresh`, default 60 ticks).
   `welsch_nu_end` measures the depth sensor's noise, which does not change as the
   object moves, but re‑deriving it cost ~2.5 ms every frame. It is re‑measured
   periodically and whenever the tracker is re‑seeded.

**Threading.** The tick is tens of milliseconds, and on the default
single‑threaded executor it blocks the pointcloud subscription for that whole
time — so every tick refined against a frame at least one tick stale, which is a
latency bug in a *tracker*. The node now puts the cloud subscription, the timer
and the services in three callback groups behind a `MultiThreadedExecutor`, so
the newest cloud keeps landing while ICP runs. Shared pose/SEPC state is guarded
by a lock, since the services now genuinely run concurrently with the tick.

### 8. Weld‑seam extraction (`~/welding_points`)

after replacing any CAD in models/, run python3 scripts/build_weldgen_registry.py --verify

> **Plan of record (2026-09-21): [`notes/seam_two_modes_plan.md`](notes/seam_two_modes_plan.md).** The SEPC is the CAD at its ICP poses, so the seam is *computed* from the poses (mode A) and detected only when there is no CAD (mode B, sensor-only).

**Mode A — the seam computed from the registered poses (default since 2026-09-21).**
`~/welding_points` now dispatches on `weld_method`: `registration` (default) or
`radius_pca` (the detector below, also the automatic fallback when a saved part has no
registry entry and `weld_fallback_pca` is true). Mode A places each saved part's
`weld_generator` primitive at its `pose_static` and runs the generator's D4 accessibility
rule on the assembly (`admittance_control/seam_from_registration.py`): every inter-part
face pair becomes a candidate with an analytic polyline, a class (`fillet`, `butt`,
`lap_toe`, `edge`), the cleared torch approach axis, and `weldable` or a reject reason -
the negatives are kept because the planner must avoid them. Its only error is the
registration's; the ICP metrics belong next to it.

```
python scripts/build_weldgen_registry.py --verify   # models/weldgen_objects.json:
                                                    #   box CADs -> slab + frame, verified
                                                    #   against the mesh; others UNSUPPORTED
ros2 service call /icp_pose_refiner/welding_points std_srvs/srv/Trigger
#   -> /perception/icp/welding_points  (weldable seams, one colour each)
#   -> /perception/icp/welding_tacks   (tack segments, yellow = first ... blue = last)
#   -> /perception/icp/welding_tack_labels (MarkerArray text "seam.tack_no (w<order>)")
#   -> <save_dir>/welding_seams.json   (every candidate, mm, static_frame)
#   -> <save_dir>/welding_tacks.json   (tackrule-0.1: point, segment, tack_no, order)
#   -> <save_dir>/welding_points.npy/.ply (weldable points, as before)
```

**Tacks.** The same call places tack welds on the weldable seams with the generator's
`tackrule-0.1` (`weld_tacks`, default true): tack length clip(4t, 10, 50) mm, spacing
ceiling min(33t, 400) mm, both effective ends always tacked, evenly spaced between, `t`
the thinnest member. Each tack in `welding_tacks.json` carries two numbers: `tack_no`, its
1-based position along its seam from the seam's `p0_mm` (1, 2, 3 ...; `n_on_seam` says
how many), and `order`, the scene-wide weld sequence the rule prescribes (ends first,
then bisection, the two sides of a joint interleaved so heat alternates). Seams are
oriented consistently (dominant axis positive), so both fillets of one T count from the
same end. A tack is a short weld: `p0_mm`/`p1_mm` bound its `tack_length_mm` on the seam
polyline, `approach` is the torch axis. The reply prints the sequence, e.g.
`6 tacks (seam 0: 3, seam 1: 3), 16 mm each; weld order s0#1 > s1#1 > s0#3 > s1#3 > s0#2 > s1#2`.

Parameters: `weldgen_path` (the `weld_generator` checkout), `weldgen_registry`
(default `model_dir/weldgen_objects.json`), `weld_pose_tol_mm` (10 mm),
`weld_seam_density_per_mm`, `weld_fallback_pca`.

**Parts without a registry entry: seams from the placed meshes (2026-12-16).** When a saved
part has no entry in `weldgen_objects.json` (a scanned, hand-cut part fits no primitive),
`~/welding_points` computes the assembly's seams from the meshes at their saved poses
(`admittance_control/mesh_seams.py`): the seam of a member on a base is where the member's
wall, continued, meets the base's surface, so it does not move with a gap or with a
registration that pushes the end into the base. The verdict is the generator's own rule,
its rays cast against the meshes; the output is mode A's (`welding_seams.json` with
`"method": "mesh"`, `welding_tacks.json`), so the tacks, the reach report, the marking and
the Phase 9 recorder read it unchanged. Checked against the closed form on the five
3D-print experiments (same seams and verdicts, median 0.03 mm or less, worst 0.34 mm) and
on four captures of the scanned pipe S42 (one weldable closed seam, radius 21.16 to
21.19 mm against 21.2). Joints between two plates are covered by the next paragraph.

**Two plates that are exactly their drawing (2026-12-29).** For two parts marked `"exact": true`
in `models/phase9_primitives.json` (the cut 4 mm plates), `~/welding_points` names the joint the
registered poses make (T, corner, butt, lap, edge, arc butt), brings the plates into contact and
applies the generator's rule to the exact shapes, the table as fixture
(`admittance_control/plate_joints.py`; `"method": "plates"`). `welding_seams.json` keeps the
registered poses beside the ones in contact, and a second call starts from the registered ones.
Before that, `refine_pose` places plates that lie flat by their outline in a height map of all
views (`plate_outline.py`): point matching slides a plate that another one half hides. The reply
says `placed by its outline`, names the upper plate, and turns a plate that was registered on its
other face. When the outlines do not explain what is seen it says `PLATES NOT PLACED BY THEIR
OUTLINE` and the point matching stands. Checked on simulated captures only so far.

**The scanned parts as generator primitives (2026-12-16).** For the synthetic twins and the
range flags only, `scripts/fit_scan_primitives.py` fits the generator's primitives to the
scans and writes `models/phase9_primitives.json` (registry format plus a `fit` block with
the misfit; run it with the virtual environment's Python, and again whenever a model file
changes). Fitted: round pipes (tube with a square, mitred or saddle end) and arc bands.
It is not `weldgen_objects.json`: the cell keeps computing on the scans. The Phase 9
recorder reads it and adds to `real.json` each part's primitive, `extension_flags` (what is
outside the generator's draws for the stratum) and `twin` (the seams of the same
configuration made of primitives, with their distance to the scan's seams).

**Pipes standing on their cut end (`mv_settle_cut`, on; 2026-12-17).** A saddle-cut or mitred
pipe standing on its cut shows every spin about its own axis the same, except at the cut,
which is hidden in the joint. `refine_pose` turns its rim (from the scan) about the axis
against what it stands on and takes the spin that rests it most evenly - before refining,
from the one-view poses, and once more after. The reply says `SETTLED: turned ... deg`.
The part it stands on is judged FILLED when that is a pipe, so it cannot sink through the
pipe's wall unseen. A folder recorded with older code is made again from its own capture with
`scripts/phase9_rebuild.py <id> | --all` (no robot; `--out` to compare first).

**What is under a flat plate, and parts that touch (2026-12-29).** A flat plate lying down has the
table under it: another part cannot sink through it, whether the plate is held or not. With
`mv_stand_on_plate` (off; `run_phase9_capture.sh` switches it on for its runs, where the parts
always touch), a part that comes out of the fit floating over the plate it stands on is lowered
until it touches: `SETTLED: ... lowered 6.1 mm`. Height only; its lean stays as measured.

**The twin check (`mv_twin_check`, on).** A part whose model nearly maps onto itself when
turned (a pipe with one square and one cut end, turned end for end) can be SAVED as that
twin: one view cannot tell, and the multi-view fit is as good either way. Before refining,
`refine_pose` fits both, compares them on what tells them apart (measured points the
model has no surface for, and model surface the views should have seen and did not), and
turns the saved pose when the twin is clearly better; the report says `TURNED: ...`.
`ros2 param set /icp_pose_refiner mv_twin_check false` switches it off.

**Registered parts do not touch.** The generator's D4 gates assume exact contact; the
bench's ICP poses put the standing plate of the T 8-11 mm *inside* the base in one run and
1-8 mm above it, tilted, in the next (`scripts/sam6d_results`, `foundationpose_results/
previous_assemblies/20260812-113902`) - a thin plate sliding in its own plane is what
single-view ICP cannot observe. The seam line is the intersection of the two face
*planes* and is invariant to exactly that slide, so mode A judges each face pair with a
**pose tolerance** (`weld_pose_tol_mm`: how far a registered face may miss the other part
and still be the same joint) rather than a contact tolerance, and never rejects on
fit-up: every seam carries `fitup_mm` - the signed distance of each member's near edge
to the other's face plane (gap > 0, penetration < 0) - and the service reply prints it
(`fillet 250mm (A:+wxB:-w) penetration 8.1..10.8mm`). That number is the fit-up
diagnostic of the plan and what the fiducial-board bound on the poses has to explain;
once that bound is measured it replaces the 10 mm default. A member tilted end to end
(the bench's third assembly: 2 mm into the base at one end, 11 mm above it at the other)
gets its seam as far as it stays within the tolerance - at 15 mm the full 250 mm, at
10 mm the run up to where the gap reaches 10 mm - never longer than the parts
themselves. Because the tolerance may
exceed the sheet thickness, the generator's thickness cap is replaced by a face-extent
rule (each face must reach past the other's plane by more than the tolerance), which
keeps a plate's own underside from pairing with the standing plate. Its stated limit:
a lapping sheet thinner than the pose tolerance cannot be told from a penetrating one,
so its toes come back `member_within_pose_tol` until the pose bound is tighter than the
sheet - laps on 2-3 mm sheet need the fiducial bound, T-fillets do not.
The registry accepts an exact box (`approx: exact`) and a plate with small edge notches,
locating tabs or holes as its envelope slab (`approx: envelope`, the ignored fraction in
`envelope_deficit`, at most 10 %) - the slotted `test_objv1` parts are such plates. The
features are ignored: a seam across a notch is labelled at its nominal length, and a tab
that passes through the other part reads as a nominal penetration of the tab length in
`fitup_mm`. Non-box parts (pipe stubs, the `270circle` band, bent plates, the L-shaped
composites) get hand-written registry entries when they enter the library (`tube` /
`swept_slab` in the same JSON, or a `hand_edited` slab, verified by `--verify` against the
D34 chord budget); until then the service falls back to radius-PCA and says so in the
node log (`mode A (registration seam) unavailable: <part>: <reason>`), or fails with that
reason when `weld_fallback_pca` is false.
Mode B (no CAD, sensor points, quadric intersection) is the next step of the plan.


**Status 2026-10-06: mode A validated on the robot with FoundationPose tracking**; the marking error went from ~8 mm (24 Sep) to ~2.5 mm (2 Oct, ICP tracking) and 2.3–2.7 mm (6 Oct, FoundationPose tracking + ICP at save + APS transits). [§14](#14-placement-accuracy-from-8-mm-to-25-mm-and-how-each-millimetre-was-found) tells how, with the error budget.
The full open list of both projects is [`notes/todo.md`](notes/todo.md).

**Pen-marking the tacks** ([`notes/pen_marking_plan.md`](notes/pen_marking_plan.md)):
force-gated approach along each tack's axis, dot at contact, elbow-up with the free roll
about the pen. Milestone 1 is in: the tool model `config/pen_tool.json` (pen tip, 1.5 N
touch force, 35 mm standoff, collision envelope of holder + pen + camera arm, camera box
at the hand-eye calibration) read by `admittance_control/tool_model.py`; check it on the
robot with

```
ros2 run admittance_control tool_model_marker_node.py --ros-args \
  -p extrinsic_path:=<ws>/src/admittance_control/notebooks/T_tcp_to_cam.npy
#   RViz: MarkerArray on /tool_model/markers, in tool0 - the boxes must cover the real holder
```

Milestone 3 answers "can the arm reach every tack, elbow-up, without touching anything
but the tack" before any motion: `python scripts/tack_reachability.py` (reads the save
dir's `welding_tacks.json` + `assembly.json`, `config/marking.json` holds the scan home
whose branch is locked; one work-angle tilt and roll per seam; per tack the approach /
tack / descent clearances), then `tack_reach_marker_node.py -p report:=<save_dir>/tack_reach.json`
draws the pen axis at every tack in RViz, green or red.

Milestone 4 is the marking node itself, `tack_marking_node.py` (services `~/plan`,
`~/next`, `~/all`, `~/home`, `~/abort`; `dry_run:=true` by default): transit on the
active scaled trajectory controller, descent at 20 mm/s cancelled at 1.5 N on the wrench,
then a dot (dwell) or a stroke (`stroke_mode:=tack` draws each tack's segment,
`stroke_mode:=seam` the whole weldable seam: contact-referenced, in 10 mm chunks with the
depth corrected between chunks from the force along the pen), retract; `tack_marks.json`
records the tip at contact, the depth along the pen axis, and per-chunk stroke forces -
the placement check the pipeline is validated by.

Milestone 2, the collision model, is in too: `admittance_control/collision.py` (arm
capsules on the joint frames, the tool envelope, the registered parts as boxes, the table
as a plane; `CollisionModel.is_valid` plugs into `rrt_connect(..., is_valid=...)`).

Full derivation of the radius-PCA fallback in [`notes/welding_edge_sampling.md`](notes/welding_edge_sampling.md).
Input is the SEPC — the CAD clouds of two near‑orthogonal parts separated by a
small physical gap. Output is the line where they meet.

**Surface variation via PCA.** For each point, take all neighbours within radius
`R`, form the covariance of the centred neighbourhood, and take its eigenvalues
`λ₁ ≥ λ₂ ≥ λ₃`:

```
C = (1/N) Σⱼ (pⱼ − p̄)(pⱼ − p̄)ᵀ ,        V = λ₃ / (λ₁ + λ₂ + λ₃)
```

`V` is the fraction of variance normal to the best‑fit local plane. On a flat
face `λ₃ ≈ 0` so `V ≈ 0`; at a 90° fold the neighbourhood spans two planes and
`V` spikes to 0.05–0.15.

**Why radius search, not k‑NN.** The parts don't touch — there's a ~1 mm gap. A
k‑NN neighbourhood on a point at the edge of part A contains only part‑A points,
so it looks flat. A **radius** ball with `R` larger than the gap reaches *across*
it and pulls in part‑B points, and the covariance sees both planes. This is the
one substitution that makes the whole method work.

**`R` is bounded on both sides**, which the note doesn't say and the code
comments now do:

```
gap + point_spacing  <  R  <  part_thickness
```

Too small and the ball never crosses the gap. Too large and it bridges a plate's
*own two faces* — on our 8.4 mm‑thick T‑joint, `R = 10 mm` gives a median `V` of
0.15 across the **entire** cloud, i.e. everything looks like an edge. Measured
gap 1.1 mm, SEPC spacing 2.7 mm, thickness 8.4 mm ⇒ usable window ≈ 4–8 mm,
default `weld_radius_m = 6 mm`.

**Curvature alone is not enough.** Each plate's own outer border is also a 90°
fold, so it fires too — at `R = 6 mm` it accounted for *half* the high‑`V`
points, and the result was a 266×211×134 mm blob rather than a seam. The fix
(`weld_require_cross_object`, default on) keeps an edge point only if some point
of a **different object** lies within the same radius `R`. Object membership is
free: the SEPC is a stack of per‑object clouds and `assembly.json` records each
part's point count. That single condition is true only along the joint, and it
collapses the blob to a 232×16 mm line.

**Double‑line artifact.** Thresholding returns two roughly parallel edge lines —
one on each part, either side of the gap. A voxel grid with `weld_voxel_m >` gap
averages a pair straddling the joint into a single point in the middle of it
(§3 averages, which is why this works). *Honest caveat:* on our T‑joint the
surviving band is ~16 mm wide rather than two thin lines, because points on both
plates within `R` of each other all survive; the voxel merge narrows it only to
~15 mm. For a true single‑line toolpath, fit a line/spline through the band and
project onto it. The published seam is the band, not a centreline.

### 9. Kinematics (drawing pipeline)

- **FK** — fixed UR5e DH/URDF chain of `Rz·trans·Rx` factors, `T = Π Tᵢ(qᵢ)`.
- **Jacobian** — computed by **central finite differences** on FK
  (`J[:,i] = (FK(q+εeᵢ) − FK(q−εeᵢ)) / 2ε`, angular part read out of the skew
  part of `ΔR`). Numerically simple and fast enough at 6 joints; no analytic
  derivation to keep in sync with the URDF.
- **IK** — damped least squares (Levenberg‑Marquardt):

  ```
  Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ · e
  ```

  with `e` the 6‑vector pose error (translation + angle‑axis of `R_target R_curᵀ`)
  and `λ = ik_damping`. The damping term is what keeps `Δq` bounded near
  singularities, where `J Jᵀ` becomes ill‑conditioned and an undamped pseudo‑
  inverse would command enormous joint velocities. Steps are clipped to 0.3 rad
  and multiple random seeds (`ik_num_seeds`) are tried for a solution inside the
  joint limits.
- **RRT‑Connect** — bidirectional tree search in joint space, weighted‑L2
  distance metric, greedy `_steer` extension; used for the collision‑free
  transit between drawing strokes.
- **Smoothing** — Bézier / Catmull‑Rom resampling of the RRT polyline, so the
  path has continuous curvature before timing.
- **TOTG** — `totg_service_node` (C++) applies MoveIt's Time‑Optimal Trajectory
  Generation (Kunz & Stilman 2012): it fits the path with circular blends at the
  waypoints and integrates the velocity profile forward/backward against the
  joint velocity *and* acceleration limits, yielding the fastest timing that
  respects both. The Python side only ever produces geometry; time comes from here.

### 10. Cartesian admittance (surface following)

X/Y track the nominal path; **Z is a 1‑DoF mass‑spring‑damper driven by force
error**, integrated at `control_hz`:

```
z̈ = ( (f_target − f_measured) − D·ż − K·z ) / M
ż ← clamp(ż + z̈·dt),      z ← clamp(z + ż·dt)
```

with `M = admittance_mass_z`, `D = admittance_damping_z`, `K =
admittance_stiffness_z` (default `0`, i.e. pure damping — the tool holds a force
rather than a position). The offset `z` is added to the path setpoint, and the
resulting Cartesian error is emitted as a `TwistStamped` to MoveIt Servo. Low `M`
and high `D` give a soft, non‑oscillatory contact; `K = 0` means a steady force
error integrates into a steady offset instead of fighting the surface.

### 11. Simulated depth noise

The twin would otherwise hand ICP a perfect cloud and flatter every threshold.
`realsense_sim_camera_node` adds zero‑mean Gaussian depth noise with the
**quadratic range dependence** of real stereo depth:

```
σ(z) = depth_noise_std_m + depth_noise_z2_coeff · z²
```

Stereo triangulation error grows with the square of range (disparity resolution
is constant in pixels), so this shape — not constant σ — is what makes sim
thresholds transfer to hardware.

### 12. PPF object classification

The server is handed a masked object with no label. **Point Pair Features** (PPF,
Drost et al. 2010, via OpenCV's `cv2.ppf_match_3d`) name it by matching the masked
depth cloud against a library of CAD models. A PPF is the 4‑tuple of a point pair
`(p₁, n₁), (p₂, n₂)`:

```
F(p₁, p₂) = ( ‖d‖,  ∠(n₁, d),  ∠(n₂, d),  ∠(n₁, n₂) ),   d = p₂ − p₁
```

It is invariant to rigid motion, so a model is summarised offline as a hash table
over the quantised features of all its point pairs, and a scene is recognised by
letting its pairs vote (a generalised Hough scheme) for a model + pose. Here the
pose is a means, not the end: the classifier computes one *only* to score how well
each CAD explains the cloud, then discards it — FoundationPose re‑estimates the pose
from scratch on the chosen mesh.

Two guards make the "which part" answer trustworthy:

- **Extent pre‑filter.** A model whose physical diameter is far from the scene
  cloud's is skipped before any matching, so a wrong FreeCAD export unit (a 1000×
  mis‑scale) shows up as "unclassifiable" rather than a silent mismatch.
- **Margin + verification.** Every candidate's inliers are counted at radius
  `PPF_TAU` (your depth noise, ~8 mm), and the winner's lead over the runner‑up is
  the **margin**. Two thin plates of similar size are genuinely indistinguishable
  from one view; `PPF_MIN_MARGIN` (with `PPF_STRICT`) makes the server *refuse*
  rather than guess when the margin is thin. The full score table always comes back
  in the reply, and the bridge logs it — the margin is the number to watch during
  bring‑up (`POST /classify` returns it in ~1 s without spending GPU on a pose).

The library is built once (`build_ppf_library.py`) from every `.ply` in `CAD_DIR`;
`POST /add_model` adds one incrementally (each model owns its own detector, so
nothing else retrains) and persists it. Details live on the host in
`ppf_classifier.py`; `ppf_selftest.py` scores each model against itself to find the
per‑model sampling step a thin curved part needs.

### 13. Assembly mesh export

`~/export_mesh` turns an assembled scene back into a single CAD mesh — the input a
*new* PPF model needs. The naive route is surface reconstruction from the fused SEPC
points (Delaunay + graph‑cut + manifold repair; see `notes/triangulation_idea.md`),
but that is lossy at ~2500 pts/part and needs a heavy stack. It is also
unnecessary: every SEPC part was *sampled from a known CAD at a known pose*, both
recorded in `assembly.json`. So instead we **re‑instantiate the originals**:

```
for each saved part:  M ← load CAD (faces intact)
                      M ← (M · mesh_scale)     # mm → m, the frame pose_static expects
                      M ← pose_static · M      # place in base_link
mesh ← ⋃ boolean-union(parts)                  # manifold3d backend, via trimesh
mesh ← recenter(mesh);  mesh ← mesh · 1000     # m → mm library convention
```

The result is CAD‑exact (no reconstruction error), watertight by construction (a
union of watertight solids is watertight; disjoint parts return as multiple
components in one mesh), and written in millimetres so the host's `MESH_SCALE=0.001`
reads it at true size like any other library `.ply`. The build validates
`is_watertight`/`volume` and warns if the union came back open. This is exactly the
"boolean union of the original CAD B‑reps" that `notes/triangulation_idea.md` names
as its own ground truth — available directly because the CADs and poses were kept.

---

### 14. Placement accuracy: from 8 mm to 2.5 mm, and how each millimetre was found

The pen marks are the camera-independent check of the whole chain: camera depth → hand-eye
extrinsic → kinematics → registration → seam → planner → pen tip. Between 2026-09-24 and
2026-10-02 the placement error of a marked tack went from **~8 mm to ~2.5 mm**. Every step
followed the same rule: **measure a link against something that does not depend on it,
before changing it.** The references were made with the robot itself, not the camera:
the **pen tip** (the pendant's 4-point TCP, then `tcp_check`), the **table plane measured
by pen touches** (`notebooks/table_plane.json`), and **pen touches on the parts**
(`touch_probe.py`). The day-by-day story, with every number, is in
[`notes/thesis_notes.md`](notes/thesis_notes.md).

**Up to 28 Sep (8 mm → 3.7–4.3 mm):**

| Date | Symptom on the bench | How it was measured | Cause | Fix | After |
|---|---|---|---|---|---|
| 24 Sep | contacts 19–29 mm early, others in air | the stored extrinsic judged against its **own** hand-eye samples: board-in-base range 120 mm | the July OpenCV Tsai solve had failed silently; nothing printed a residual | numpy Park–Martin re-solve (2–4 mm on the same samples); `extract_extrinsics.py` now prints the residual judge after every solve | depth right, 6 cm off in the table plane |
| 24 Sep | Z right, XY off by ~6 cm | re-solved camera 62 mm from the camera body seen in RViz, same radius, 37° apart around the flange | the capture reads the robot at the pendant's **active TCP**; the solve is the camera in *that* frame, but ROS hangs it on `tool0`. The residual cannot see this: a rigid change of the gripper frame is invisible to it | pendant TCP calibrated to the pen tip; recapture with `--tcp-offset`, composed into `tool0`; both calibration tools now **refuse** to write without it | contact depth −0.4 / −0.6 mm, lateral ~8 mm |
| 25 Sep | marks 5–8 mm off | `pose_jitter_probe.py`, part and arm still: ICP pose std (5.2, 2.5, 3.0) mm, range 24 mm, swings to 6.4° | the tracker wanders on a static scene; `save_object` took the last tick, one draw from that spread | robust mean at save (`pose_stats.py`: median translation, chordal rotation, jumps rejected; only the ticks since the part came to rest, so moving a part by hand before saving still works); spread stored in `assembly.json` | registrations with a recorded spread (~3.6–3.9 mm per tick) |
| 28 Sep | still 5–8 mm | table touched with the pen: **tilt 1.57°** in `base_link`, 8 mm of height change across the work patch | the flat ICP ground cut at −100 mm left the table **in** (up to 6 mm above the cut) right under the base plate - a large plane next to the model every tracking tick | the ground cut follows the measured plane (`ground_plane_file`, 2 mm offset) | **3–5 mm** |
| 28 Sep | is it the pen? | `table_touchoff.py mode:=tcp_check`: 4 vertical rolls + 4 tilted touches on the known plane, least squares for the TCP error | – | none needed: **lateral TCP error 0.21 mm**. (The printed −4 mm along the pen is the tilted touches' +0.54 mm × 1/(1−cos 30°): a rounded or flexing tip, not a length error; not applied) | tool cleared |
| 28 Sep | recalibrations graded BAD/FAIR and disagreed | grade fixed (rotation spread about the mean, not the worst pair vs sample 0: 6.8° → 1.8°, GOOD); `extrinsic_check.py`: the camera's view of the table vs the pen plane at wrist yaws 180°+ apart, tilt split into a camera-fixed and a table-fixed part | camera-fixed tilt **0.36°** (~2 mm at 300 mm) - exactly the ChArUco solve's own rotation uncertainty (~1.8°/√33), which is why recalibrating kept wandering | `refine_extrinsic_from_table.py`: rotate the extrinsic by the camera-fixed tilt | camera tilt **0.04°**; marks **4.3 / 3.7 mm**, contact depth +4.2 / +2.8 mm |

Two process lessons the table makes visible. (1) **A calibration residual only says a
solution fits its own samples.** It missed a failed solve (it was never printed), a TCP
composed in the wrong frame (invisible by construction), and a 0.36° rotation bias (inside
its own noise). Each was found by comparing against an independent reference. (2)
**Contact on rigid parts is a force problem, not a position problem.** The pen is not
sprung: at 10 mm/s the stopping distance alone turned a 1.5 N detection into ~10 N on the
table, and a 1 mm stroke press read 8 N on steel. Hence the two-speed approach (last 6 mm
at 2 mm/s), releases that the abort force can never block, press 0 and a stroke depth
gain far below 1/stiffness.

**29 Sep – 2 Oct (3.7–4.3 mm → ~2.5 mm):**

| Date | Symptom on the bench | How it was measured | Cause | Fix | After |
|---|---|---|---|---|---|
| 29 Sep | marks 3.7–4.3 mm with a model predicting 5.4/5.9 mm | `tcp_offset_probe.py`: the calibrated FK reproduces the pendant TCP at every pose (0.001°), the nominal one wanders 2.4–4.2 mm / 0.55° | TF and the planner used the **nominal** UR5e chain, the robot and the hand-eye capture its **calibrated** one | `config/ur5e_calibration.yaml` in the URDF, the driver and every tool (`use_kinematics`); reports record the model | the model error gone (and exposed the next ones) |
| 29 Sep | marks got worse, 14–16 mm | `check_registration.py`: the standing plate's visible face drifts ~7 mm from top to foot against the live cloud | ICP **straddled the 8 mm plate's two faces** (6.5° lean, root 10 mm off) | the normal gate (§4) | lean 0.3–0.8°, root ±0.2 mm |
| 29 Sep | square tees "unreachable"; earlier "reachable" ones were a registration artefact | holder CAD: tube r 17.4 mm | one 42 mm capsule for the holder cleared a 90° corner by 1.1 mm | envelope from the CAD | 15.5 mm clearance |
| 29 Sep | contact 9.7 mm early | 7 mm / cos 45°; the registration's own "fit-up gap 0.9–4.6 mm" | an extra 7 mm metal plate under the ear | removed | – |
| 1 Oct | contact 8.5–9 mm early on both sides, registration OK | pen touches: base top +6 / +8 mm vs the registration; the multi-view capture: close views see the base +4 mm, the 0.6 m view 0 → error grows with range; `extrinsic_check` at 3 heights: +1.9 / +0.3 / −3.3 mm at 0.29 / 0.44 / 0.63 m | **D435 depth too long, growing with range²** (a ~0.6 px disparity offset) | RealSense Tare against a distance computed from the robot (`tare_distance.py`), after re-measuring the table; a first Tare with a hand-measured distance over-corrected to a 1.1 % scale error | over 0.3–0.65 m the camera vs the pen varies 1.1 mm (§16) |
| 2 Oct | 0.5° tilt left | `extrinsic_check` at 4 wrist yaws: camera-fixed 0.49°, table 0.44°, residual 0.05° | the extrinsic's rotation | `refine_extrinsic_from_table.py` | camera ≈ 0.07° |
| 2 Oct | marks 3–7 mm, one side early, one late | contact depths of both seams; `refine_pose` | the extrinsic's **translation** (never measured by the table) and the scan view's share of it in every saved pose; the standing plate's rotation in its own plane | `~/refine_pose`: 4 close views, the camera offset estimated and taken out of views and prior (§15) | **all tacks ~2.5 mm** |
| 6 Oct | tracking moved to FoundationPose: ear 6–11 mm *inside* the base, marks 12 mm early / no contact, `refine_pose` rejected both parts (overlap 3.8 / 4.0 mm) | the `refine_pose` report; `welding_points` fit-up | the saved pose was now the tracker's render-and-compare estimate (a textureless 8 mm plate at ~0.6 m), not an ICP pose | ICP on 5 live clouds from the averaged tracker pose at `~/save_object` (`fp_save_icp`) | both parts accepted, gap 0.3–2.9 mm, marks 5.3–5.6 mm early, then **2.3–2.7 mm** with the APS transits and the roll fallback |

**Error budget now (2 Oct):**

| Link | Status | Size |
|---|---|---|
| kinematics | calibrated model everywhere | < 0.1 mm |
| pen tip (TCP) | measured on the plane | 0.2 mm lateral; length within ~2 mm |
| camera depth vs range | Tare against the robot | 1.1 mm across 0.3–0.65 m, a constant ≈ +2 mm left |
| camera tilt | separated at 4 yaws, refined | ≈ 0.07° |
| extrinsic translation | estimated per run by `refine_pose` (online) | the correction is real (it halves the views' disagreement about the table, 6.9 → 3.7 mm), but leaves the scene ~1.7 mm below the pen-measured table (6 Oct capture) |
| registration of the parts | multi-view, 2 registrations agree | ~0.4 mm on the surfaces; the base's slide in its own plane 1–3 mm (does not move the roots) |
| parts not fixed | magnets | can move ~1 mm between scan, marking and touches |

Next steps are in [`notes/todo.md`](notes/todo.md): add the pen-measured table to the
camera-offset estimate (every view sees it), re-check the pen length, and fixture the parts.

### 15. Multi-view close-range refinement

**Views** (`multiview.py`). Target = the centre of the saved parts. Candidates: look-at
camera poses at 0.4 m, elevation 45°/60°, azimuth every 30°, 4 rolls each. Each scores the
**seam region** (a part's surface 1–30 mm from another part) it sees: in depth range
(> 0.28 m), in the field of view, incidence < 60°, not occluded by another part's box.
A greedy pick values a point's 1st/2nd/3rd sighting 1/0.5/0.25 and keeps directions 30°
apart; IK, singularity (wrist and elbow) and collision checks run only on the candidates
the pick wants (lazy), so planning takes seconds, not a minute.

**Parts take turns** (block-coordinate descent, 2 rounds for the two-part cell). Each
scene point belongs to the part with the nearest registered surface; points within 4 mm
of two parts are dropped (`ownership`). One part is refined against its points while the
others stay still, then the next; ownership is recomputed between rounds.

**One part's solve** (`refine_part`), about the part's own centre `c` (a 1° turn about the
`base_link` origin would move it 9 mm): minimise

    Σ_k w_k ρ(nₖ·(T pₖ − qₖ))²  +  ξᵀ Σ⁻¹ ξ · σ²  +  w_o Σ_c max(0, −sd_c − ε)²

the point-to-plane residuals of the CAD points against their nearest scene points (the
normal gate of §4; Welsch weights ρ with ν annealed from max(3·median, p90) of |r| down to
the 1.5 mm point noise σ; each view equal total weight), the **prior** pulling the
correction ξ ∈ se(3) towards the saved pose (Σ: 3 mm, 1°), and the **overlap rule**: CAD
points on faces next to a neighbour may not sink more than ε = 0.5 mm into its box (`sd` is
the signed distance to the box, one-sided). Which directions the data actually measure is
read from the information matrix `H = Jᵀ W J` (rotation scaled by the part's radius, so
both are in mm): a direction counts as measured when σ/√λ ≤ 0.5 mm. That has to be an
**absolute** criterion - a "5 % of the strongest direction" rule called the standing
plate's in-plane rotation unmeasured although thousands of points pinned it.

**The camera's translation error** (`estimate_extrinsic`). An extrinsic translation error
`d` (camera frame) shifts view v's cloud by `R_v d`, so a scene point's residual is
`n·(T p − q + R_v d)`: linear in `d` and in every part's correction. One least-squares
problem over all owned points gives both; `d`'s information is the Schur complement
`S = N_dd − N_dx N_xx⁺ N_xd`, and only directions with σ ≤ 0.5 mm are kept. (A first
version registered each part to each view alone and regressed: from the *true* poses it
returned (7, 13, −15) mm for an injected (3, −2, 1) - the points, not the per-view poses,
carry the information.)

**Online self-calibration.** When `|d| > 0.5 mm` the run takes `R_v d` out of every view
**and** `R_scan d` out of every saved pose (each object records the camera that registered
it, `T_static_camera`) and refines again, iterating on what the corrected views still say
until it is < 0.5 mm. Correcting only the views left the plate's unmeasured slide at the
uncorrected saved pose while its measured part moved - a fake 8 mm fit-up change and both
parts rejected. The *joint* fit alone does not remove `d`: the part common to all views
stays in the poses (synthetic: recovered to 0.2 mm only by estimating `d`).

**Acceptance (D7).** Rejected (the saved pose kept, with the reason): a correction beyond
the camera share over 10 mm / 4°, fitness < 0.2, an overlap > 1 mm, or a change of the
pose between touching parts > 2 mm / 1° *in directions the data do not measure*. A
rejected part is held at its saved pose and the others are refined once more against it;
an accepted part whose fit-up with a held one would change too much is kept too - the
assembly is refined together or not at all.

**Fit-up gap.** The gap between faces resting on a neighbour (down-facing faces opposite
the neighbour's) is measured along the whole contact and checked against ISO 5817:2023
Table 1 no. 617 (fillet root gap) via weldgen's `root_gap_limit` with a = 0.7·t: 1.06 /
1.62 / 2.68 mm at levels B / C / D for 8 mm plates (`mv_quality_level`, default C). `t` is
the thinner member's gauge from its registry primitive, as the tack rule reads it (a
plate's thickness, a pipe's wall, a band's min(band, height)); a part without a
registered shape falls back to its bounding box's smallest extent. Until 2026-10-22 every
part used the box: C1 counted as its 62 mm diameter, not its 3 mm wall, and its limit on
the 8 mm plate read 1.62 mm instead of 0.51 mm. Over
it: a **warning**, never a rejection - an operator who placed a part too far off must be
told. A resting-contact pull (`resting_contact`) is available but off: it closed a real
synthetic 3 mm gap, unwarned.

**Self-calibration across runs** (`selfcal.py`, `selfcal_extrinsic.py`). Each run records
`d` and its 3×3 information under the extrinsic file's sha1; runs are combined
`d = (ΣI)⁺ Σ I d` and judged in each run's own determined directions; a corrected
extrinsic (`t − R_tc d`) is written only when 3+ runs agree within 1 mm. Repeat captures
of one scene are not independent evidence - do not promote from them.

### 16. Camera depth calibration against the robot

A stereo depth camera with a disparity offset δ reports depth with an error
`Δz = z²·δ/(f·B)` - it **grows with range squared**, so a check at one distance says
little. Measured with `extrinsic_check` from three heights over the same spot of the
pen-touched table: +1.92 / +0.31 / −3.28 mm at 291 / 439 / 626 mm (the camera's table vs
the pen's) - an `a + k z²` fit (k ≈ −17 mm/m²) predicts the middle point to 0.2 mm, a
straight line misses it by 0.7 mm; δ ≈ 0.6 px. From the scan home (~0.6 m) that put every
registration ~7 mm too low.

The fix is the RealSense **Tare** calibration (realsense-viewer, after the on-chip
calibration), but it is only as good as the ground-truth distance entered. Measured by
hand it over-corrected into a 1.1 % scale error (+1.7 / +3.3 / +5.2 mm at 0.29 / 0.42 /
0.60 m; the D435's depth origin sits 4.2 mm behind the glass). Computed from the robot it
worked:

1. re-measure the table plane with the pen (`table_touchoff.py`) - it is the reference;
2. put the camera **square to the table** (not to the floor: the table is tilted 1.57°)
   over the touched patch at ~0.5 m; `tare_distance.py` prints the depth along the optical
   axis from the calibrated kinematics, the extrinsic and the plane, and the tilt / patch
   distance to adjust until both are inside the limits;
3. stop the perception launch, Tare with that distance in realsense-viewer, restart;
4. check: `extrinsic_check` at 0.3 / 0.45 / 0.6 m over the patch (after: +0.29 / +1.06 /
   +1.43 mm, i.e. 1.1 mm across the range), then at 4 wrist yaws for the tilt.

**A touched distance instead of a computed one (2026-11-30).** `tare_distance.py` computes
the distance to a plane fitted through touches made earlier. `helper/calibration/tare_touch.py`
touches the table under the pen in the same run and then puts the camera's depth origin
0.500 m from that very point, on the table's normal, so the image centre looks at the point
that was touched. It talks to the robot over RTDE (the UR ROS driver stopped, the pendant in
Remote Control), moves nothing without `--go`, and `--depth` then reads the camera's centre
depth against the distance - before a Tare (is one needed?) and after it. A depth error
grows with distance and an offset on the robot's side (pen length, hand-eye) does not:
`--go --reuse-touch --distance 0.35` repeats the check at another distance from the same
touched point. A Tare against a distance that carries a robot-side offset teaches the camera
that offset.

Order matters: kinematics → pen TCP and table plane → camera depth → extrinsic rotation →
extrinsic translation. A step done on top of an uncorrected earlier one learns its error
(the self-calibration history recorded the depth bias as an extrinsic offset).

## Interfaces

| Interface | Type | Summary |
|---|---|---|
| `execute_drawing` | action `ExecuteDrawing` | Goal: Cartesian `waypoints` + `orientation` (base_link). Feedback: `current_phase`, `drawing_progress`. Result: `success`, `message`. |
| `compute_totg` | service `ComputeTOTG` | Request: flattened joint waypoints + per‑joint vel/accel limits + `path_tolerance` + `resample_dt`. Response: timed positions/velocities + timestamps. |
| `~/capture` (foundationpose_bridge) | `std_srvs/Trigger` | Freeze one synced RGB‑D pair and republish its colour image on `/perception/frozen_rgb`. Nothing is sent. Re‑capturing replaces a bad freeze and drops the points picked on the old image. |
| `~/trigger` (foundationpose_bridge) | `std_srvs/Trigger` | POST the frozen frame (+ any matching click) → FoundationPose → publish. With no frame frozen and no click, grabs the latest pair and blocks until the object is clicked on the server host. Reply names the part (PPF), republished on `/perception/object_name`. |
| `~/clear_click` (foundationpose_bridge) | `std_srvs/Trigger` | Drop the frozen frame and the points picked on it. |
| `~/add_model` (foundationpose_bridge) | `std_srvs/Trigger` | Upload the `.ply` at the `model_ply_path` param to the server's `/add_model`, indexing it into the live PPF library. Must be a **faced mesh** (a point cloud is rejected). |
| `~/run_icp` (icp_pose_refiner) | `std_srvs/Trigger` | Phase‑1 init: segment (mask) + ICP‑refine the best detection, seed the tracker, and (if `auto_track`) start Phase‑2 tracking. |
| `~/stop_tracking` / `~/start_tracking` (icp_pose_refiner) | `std_srvs/Trigger` | Pause / resume tracking. With FoundationPose tracking they forward to `fp_tracker_node` (`~/stop` / `~/start` from the last registration); a stop freezes the pose (a later save uses the frames before it). |
| `~/save_object` (icp_pose_refiner) | `std_srvs/Trigger` | Freeze the tracked CAD into the SEPC at the robust mean of the tracked poses since the part came to rest (with FoundationPose tracking: then refined by ICP on 5 live clouds) (the tracker wanders 5 mm / 6° on a stationary part; moving the part by hand before saving stays allowed, earlier resting places are excluded; the spread goes into `assembly.json` as `pose_stats`); persist `static_env.*` + `assembly.json`; clear tracking for the next part. Hold still a few seconds before saving. |
| `~/welding_points` (icp_pose_refiner) | `std_srvs/Trigger` | Mode A: compute every seam of the saved assembly from the poses (D4 rule, pose tolerance `weld_pose_tol_mm`, fit-up reported) and the tacks (tackrule-0.1, `tack_no` + `order`); publish seams, tacks and labels; persist `welding_seams.json`, `welding_tacks.json`, `welding_points.*`. Needs ≥ 2 saved objects with registry entries; otherwise falls back to radius-PCA (or fails, `weld_fallback_pca=false`). |
| `~/export_mesh` (icp_pose_refiner) | `std_srvs/Trigger` | Boolean-union the saved parts' CADs at their poses → watertight `assembly_mesh.ply` (mm), ready to feed the bridge's `~/add_model`. Needs `trimesh`+`manifold3d`. |
| `~/reset_environment` (icp_pose_refiner) | `std_srvs/Trigger` | Start a new assembly: drop the SEPC + saved objects + tracking state, blank the latched SEPC/weld clouds, and archive the on-disk assembly into `previous_assemblies/<timestamp>/`. Call it after `add_model`, or the stale SEPC keeps subtracting itself out of the live crop. |
| `~/go` (move_to_object) | `std_srvs/Trigger` | Execute the standoff move (safety gate). |

### Key topics

| Topic | Type | Producer → Consumer |
|---|---|---|
| `/joint_states` / `/isaac_joint_states` | `sensor_msgs/JointState` | robot/Isaac → robot_state_publisher |
| `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info` | `Image`/`CameraInfo` | camera node → pointcloud + bridge |
| `/camera/depth/color/points` | `PointCloud2` | depth_image_proc → ICP / RViz |
| `/perception/detections` | `vision_msgs/Detection3DArray` | foundationpose_bridge → markers / ICP / move_to_object (`class_id` = classified CAD name) |
| `/perception/object_name` | `std_msgs/String` (latched) | foundationpose_bridge → ICP / trackers (which `.ply` the classifier picked) |
| `/perception/frozen_rgb` | `sensor_msgs/Image` bgr8 (latched) | foundationpose_bridge → gesture_control / RViz (the held frame points are picked on; its `header.stamp` is the handle the click quotes back) |
| `/camera_aim/joint_rates` | `std_msgs/Float64MultiArray` (UR order, rad/s) | camera_aim (125 Hz) → aim_rate_relay (→ `/forward_velocity_controller/commands` at 500 Hz) |
| `/gesture/aim` | `geometry_msgs/PointStamped` | gesture_control → camera_aim (the fingertip pixel u, v and the gesture score in z; the image's stamp, for the latency compensation) |
| `/perception/sam2_click` | `std_msgs/String` (JSON) | gesture_control → foundationpose_bridge (`{"stamp_ns":…, "points":[[u,v],…], "labels":[1,0,…]}`) |
| `/perception/detection_markers` | `visualization_msgs/MarkerArray` | detection_marker → RViz |
| `/perception/icp/{scene_cloud,model_cloud}` | `PointCloud2` | icp_pose_refiner → RViz |
| `/perception/icp/crop_box` | `visualization_msgs/Marker` | icp_pose_refiner → RViz (dynamic CropBox wireframe) |
| `/perception/icp/static_env` | `PointCloud2` | icp_pose_refiner → RViz (orange SEPC, `base_link`) |
| `/perception/icp/welding_points` | `PointCloud2` | icp_pose_refiner → RViz (weldable seams, one colour each; red in the radius-PCA fallback; `base_link`) |
| `/perception/icp/welding_tacks` | `PointCloud2` | icp_pose_refiner → RViz (tack segments, yellow = first … blue = last in weld order) |
| `/perception/icp/welding_tack_labels` | `visualization_msgs/MarkerArray` | icp_pose_refiner → RViz (text `seam.tack_no (w<order>)` above each tack) |
| `/perception/icp/refined_pose` | `PoseStamped` | icp_pose_refiner → RViz / downstream |
| `/force_torque_sensor_broadcaster/wrench` | `WrenchStamped` | FT broadcaster → admittance controller |
| `/servo_node/delta_twist_cmds` | `TwistStamped` | admittance controller → MoveIt Servo |

---

## Coordinate frames & TF tree

```
world (sim) ─ base_link ─ … ─ wrist_3_link ─ flange ─ tool0
                                                         └─(static, T_tcp_to_cam.npy)─▶ camera_color_optical_frame
                                                                                          └─(ICP)─▶ sam6d_object
```

- Robot links come from the URDF via `robot_state_publisher`.
- `tool0 → camera_color_optical_frame` is the **eye‑in‑hand extrinsic**, published
  by `camera_extrinsic_tf_publisher` from the hand‑eye calibration `.npy`.
- `camera_color_optical_frame → sam6d_object` is the **ICP‑refined object pose**.
- SAM‑6D poses/points are in the **color optical frame** (x right, y down, z fwd),
  translations in **mm** (converted to metres in the ROS nodes).

---

## Real robot vs digital twin

| | Real | Digital twin (Isaac Sim) |
|---|---|---|
| Joint states | `/joint_states` | `/isaac_joint_states` |
| Camera front‑end | `realsense_camera_node.py` | `realsense_sim_camera_node.py` (relay + noise + frame/CameraInfo fixups) |
| `frame_id` | set by driver | Isaac leaves it empty → rewritten to `camera_color_optical_frame` |
| `camera_info` | published by driver | **synthesized** by the sim node (Isaac has no CameraInfo publisher) |
| Intrinsics | live from device | same values as the real camera (twin shares them) |
| Scene | physical cell | `world/welding_world.usda` (camera mounted on `flange`) |

The perception + drawing nodes are **identical** across both; only the two rows
above differ. This is why the sim is a true digital twin.

---

## Launch files

| File | Brings up |
|---|---|
| `admittance_control.launch.py` | The **drawing stack**: robot_state_publisher + drawing_action_server + TOTG + drawing_dispatcher. Args: `real_robot`, `use_sim_time`, `trajectory_key`, `continuous`, `plane_json`, `approach_height`, `surface_z_offset`, `orthogonal_tool_length_m`, `max_joint_speed_deg`, `max_joint_accel_deg`. |
| `gestures.launch.py` | **The hands‑free operator console**: `gesture_control_node` + `camera_aim_node` + `aim_rate_relay` in one terminal; closing the gesture window shuts both down. Args: `model_path` (default `notebooks/gesture_recognizer.task`), `tracking_source` (fp/icp), `aim` (true), `aim_dry_run` (false: the aim moves the arm), `display_scale`. |
| `pointcloud.launch.py` | **Full real‑hardware perception stack**: robot_state_publisher (`/joint_states`) + camera extrinsic TF + `realsense_camera_node` + pointcloud + detection markers + (optional) FoundationPose bridge + ICP refiner + (optional) RViz. Everything runs on the wall clock (`use_sim_time:=false`). Args: as the twin below, plus `launch_camera`, `camera_serial_no`, `camera_width`, `camera_height`, `camera_fps`. |
| `digital_twin_pointcloud.launch.py` | **Full sim perception stack**: robot_state_publisher (`/isaac_joint_states`) + camera extrinsic TF + sim camera relay + pointcloud + detection markers + (optional) FoundationPose bridge + ICP refiner + (optional) RViz, all with `use_sim_time:=true`. Args: `launch_robot_state`, `launch_rviz`, `extrinsic_parent`, `extrinsic_path`, `launch_foundationpose`, `foundationpose_server_url`, `detection_min_score`, `bbox_model_path`, `bbox_model_units`, `launch_icp`, `icp_model_path`, `icp_scene_from`, `icp_anderson_depth`, `icp_use_open3d`, `icp_crop_margin_m`, `icp_tracking_rate_hz`, `icp_auto_track`, `icp_ground_removal`, `icp_ground_z_m`. |

The two are **the same node graph on the same topics**, so an RViz config, a
service call, or a downstream subscriber written against one works unchanged on
the other. The only differences are the joint‑state topic, the camera front‑end,
and the clock.

**RViz layout.** Both launches open RViz with `-d launch/point_cloud_config.rviz`
(robot model, the point cloud, the ICP scene/model clouds, the orange SEPC, the
red weld seam, detection markers, and the live + frozen colour images). Override
with `rviz_config:=/path/to/other.rviz`, or `rviz_config:=''` for a bare RViz. A
missing file logs a warning and falls back to RViz's default layout rather than
failing the launch.

The file is installed by the existing `install(DIRECTORY launch …)` rule, so it
resolves under `install/`, not `src/`. This workspace is built with
`--symlink-install`, so re‑saving the layout over
`src/admittance_control/launch/point_cloud_config.rviz` takes effect on the next
launch — just make sure RViz's *Save Config As* points at the `src/` path.
Without `--symlink-install` you need a `colcon build` after each save.

Requires `ros-jazzy-depth-image-proc` for the point‑cloud node:
`sudo apt install ros-jazzy-depth-image-proc`.

---

## Run it

### Build

```bash
cd ros2_ws
colcon build --packages-select admittance_control --symlink-install
source install/setup.bash
```

### Digital‑twin perception + ICP (with RViz)

```bash
# Isaac Sim playing welding_world.usda (publishes *_sim topics + /isaac_joint_states)
ros2 launch admittance_control digital_twin_pointcloud.launch.py \
  launch_rviz:=true \
  launch_foundationpose:=true \
  foundationpose_server_url:=http://<gpu-host>:5000/predict_pose \
  detection_min_score:=0.1

# In another terminal:
ros2 service call /foundationpose_bridge/trigger   std_srvs/srv/Trigger   # RGB-D → FoundationPose (click the object on the GPU host) → detections
ros2 service call /icp_pose_refiner/run_icp std_srvs/srv/Trigger # Phase-1 seed + start tracking
```

Once `run_icp` returns, the **tracking loop is live**: **move the object in Isaac
Sim** and the CropBox (`/perception/icp/crop_box`) and the green model cloud
follow it, re-aligned by Fast-ICP every frame. Pause/resume or re-seed with:

```bash
ros2 service call /icp_pose_refiner/stop_tracking  std_srvs/srv/Trigger
ros2 service call /icp_pose_refiner/start_tracking std_srvs/srv/Trigger
# moved too fast and lost tracking? re-seed:
ros2 service call /foundationpose_bridge/trigger     std_srvs/srv/Trigger
ros2 service call /icp_pose_refiner/run_icp std_srvs/srv/Trigger
```

RViz displays to add (Fixed Frame `base_link`):
`PointCloud2` on `/camera/depth/color/points`, `MarkerArray` on
`/perception/detection_markers`, `PointCloud2` on
`/perception/icp/{scene_cloud,model_cloud}`, `Marker` on
`/perception/icp/crop_box` (the CropBox that follows the object), and
`PointCloud2` on `/perception/icp/{static_env,welding_points}` (orange assembly,
red seam). All are latched, so adding a display after the fact still shows data.

### Real robot + real camera (same stack)

```bash
ros2 launch admittance_control pointcloud.launch.py \
  launch_rviz:=true \
  launch_foundationpose:=true \
  foundationpose_server_url:=http://<gpu-host>:5000/predict_pose

# the bench is not the sim floor — tune the ground cut live:
ros2 param set /icp_pose_refiner ground_z_m -0.10

# live FoundationPose tracking instead of ICP (registration stays on the desktop):
#   1. in this laptop's FoundationPose container:   python scripts/fp_track_server.py
#   2. the same launch (tracking_source:=fp is the default; it starts fp_tracker_node;
#      register / save_object / refine_pose as before). tracking_source:=icp = the old ICP tracking
```

The service calls below are identical in sim and on hardware.

### Assemble two parts, then extract the weld seam

```bash
# Point the ICP node at the CAD folder once; each part's CAD is then chosen
# automatically from the classifier (models/<obj_name>.ply). model_path is only
# a fallback for when classification is off.
ros2 param set /icp_pose_refiner model_path <ws>/src/admittance_control/models/test_objv2_base.ply

# --- part A ---
ros2 service call /foundationpose_bridge/trigger        std_srvs/srv/Trigger   # classify + pose
ros2 service call /icp_pose_refiner/run_icp    std_srvs/srv/Trigger   # loads the classified CAD, seed + track
ros2 service call /icp_pose_refiner/save_object std_srvs/srv/Trigger  # freeze into the SEPC

# --- part B (place it against A, then locate it) — no model_path change needed ---
ros2 service call /foundationpose_bridge/trigger        std_srvs/srv/Trigger
ros2 service call /icp_pose_refiner/run_icp    std_srvs/srv/Trigger
ros2 service call /icp_pose_refiner/save_object std_srvs/srv/Trigger

# --- right after saving: check, then refine from close views (the robot moves) ---
ros2 run admittance_control check_registration.py                    # parts untouched, robot at the scan pose
ros2 service call /icp_pose_refiner/refine_pose std_srvs/srv/Trigger  # 4 views; reply: per part ACCEPTED /
                                                                     # KEPT AS SAVED + why, camera offset d,
                                                                     # fit-up gaps (ISO warning)
# (ros2 service call /icp_pose_refiner/abort_refine ... stops it; -p mv_dry_run:=true only shows the views)

# --- the joint between them: seams + tacks computed from the two poses (mode A) ---
ros2 service call /icp_pose_refiner/welding_points std_srvs/srv/Trigger
# → "mode A: 2 weldable seam(s): fillet 180mm (A:+wxB:-w) gap 0.0..4.8mm, fillet 180mm
#    (A:+wxB:+w) gap 0.0..4.8mm; rejected {'too_short': 2}; 6 tacks (seam 0: 3,
#    seam 1: 3), 16 mm each; weld order s0#1 > s1#1 > s0#3 > s1#3 > s0#2 > s1#2"
# A reply starting "N welding points from ..." is the radius-PCA fallback: a saved part
# has no registry entry - the node log names it (see §8 / build_weldgen_registry.py).

# --- export the assembly as a new CAD model and teach the server ---
ros2 service call /icp_pose_refiner/export_mesh std_srvs/srv/Trigger   # → foundationpose_results/assembly_mesh.ply
ros2 param set /foundationpose_bridge model_ply_path \
  <ws>/src/admittance_control/scripts/foundationpose_results/assembly_mesh.ply
ros2 service call /foundationpose_bridge/add_model std_srvs/srv/Trigger # server indexes it; classifiable next cycle

# --- start the next assembly with a clean environment (no restart needed) ---
ros2 service call /icp_pose_refiner/reset_environment std_srvs/srv/Trigger
```

**Do not skip the reset.** The assembly is now a single classifiable part, so the
individual objects in the SEPC are stale — and a stale SEPC keeps subtracting
itself out of the live crop, so ICP goes blind exactly where the next part gets
placed. Restarting the node is *not* an equivalent workaround: it clears the
in‑memory SEPC (so background subtraction does stop), but `welding_points` and
`export_mesh` reload `static_env.npy` + `assembly.json` from disk, so the first
call after a restart quietly resurrects the previous assembly.

The classified `obj_name` must resolve to `models/<obj_name>.ply` on the ROS side,
which must be the **same CAD** the server holds in its library, and to an entry in
`models/weldgen_objects.json` for mode A. The seams are written to
`foundationpose_results/welding_seams.json` (+ `welding_points.ply/.npy`), the tacks to
`welding_tacks.json`, and published on `/perception/icp/welding_points`,
`/perception/icp/welding_tacks` and `/perception/icp/welding_tack_labels` in
`base_link`. `export_mesh` needs `trimesh` + `manifold3d` in the ROS‑side Python env
(`pip install trimesh manifold3d`); mode A needs `trimesh` and the `weld_generator`
checkout (`weldgen_path`).

`welding_points` reloads `static_env.npy` + `assembly.json` from `save_dir` if
the node was restarted, so you can re‑run it with other knobs without re‑locating
the parts:

```bash
ros2 param set /icp_pose_refiner weld_pose_tol_mm 15.0        # pose error the two registrations may have
ros2 param set /icp_pose_refiner weld_tacks true              # tacks on the weldable seams
ros2 param set /icp_pose_refiner weld_fallback_pca false      # fail with the reason instead of falling back
ros2 service call /icp_pose_refiner/welding_points std_srvs/srv/Trigger

ros2 param set /icp_pose_refiner weld_method radius_pca       # the old detector, if you want it
ros2 param set /icp_pose_refiner weld_radius_m 0.006          #   must exceed the gap...
ros2 param set /icp_pose_refiner weld_curvature_thresh 0.03   #   ...and stay under part thickness
ros2 service call /icp_pose_refiner/welding_points std_srvs/srv/Trigger
```

### Calibration routine (in this order)

Each step is checked against the robot, not the camera; a step done on top of an
uncorrected earlier one learns its error (§14, §16).

```bash
# 0. the UR driver with the robot's own kinematics (workspace README)
#    ... ur_control.launch.py ... kinematics_params_file:=<pkg>/config/ur5e_calibration.yaml
# 1. pen TCP (at every pen or tip change, and after any hard contact). The pendant's 4-point TCP is only
#    the START: set by eye it was 1.5 mm off sideways (2026-11-30). Then iterate the touch-off's TCP check
#    on the table until it reads under 0.1 mm sideways (1.5 → 0.31 → 0.07 mm in two rounds that day):
ros2 run admittance_control table_touchoff.py --ros-args -p mode:=tcp_check -p dry_run:=false
ros2 service call /table_touchoff/run std_srvs/srv/Trigger              # prints the X, Y, Z to type into the pendant
#    type them in (Z unchanged), call the service again; repeat. Needs a table plane (step 2) no older than
#    the day; the first round can use yesterday's. The check gives the SIDEWAYS TCP only: its "along the pen"
#    number is the shape of the tip, never typed in. Then store the TCP for every other tool:
ros2 run admittance_control tack_marking_node.py                        #   (the only writer of notebooks/active_tcp.json)
ros2 service call /tack_marking/plan std_srvs/srv/Trigger               #   stores it even if it then refuses the old reach report
# 2. the table plane by pen touches (empty table around the hexagon)
ros2 run admittance_control table_touchoff.py --ros-args -p dry_run:=false
ros2 service call /table_touchoff/run std_srvs/srv/Trigger              # → notebooks/table_plane.json
# 3. camera depth: first MEASURE it against a touched point (UR driver stopped, pendant in Remote Control):
#      python helper/calibration/tare_touch.py --go ; python helper/calibration/tare_touch.py --depth
#      (2026-11-30: 1.2 mm short at 0.3-0.6 m and not growing with distance: an offset, no Tare needed)
#    only if the difference GROWS with distance, a Tare, square to the table over the touched patch, ~0.5 m:
ros2 run admittance_control tare_distance.py                            # → the Tare ground truth
#    stop the perception launch, realsense-viewer → Tare with that distance, restart the launch
# 4. check depth vs range, then the tilt (wrist at 4 yaws over the same spot)
ros2 run admittance_control extrinsic_check.py
ros2 service call /extrinsic_check/capture std_srvs/srv/Trigger          # per view
ros2 service call /extrinsic_check/report  std_srvs/srv/Trigger
python3 helper/calibration/refine_extrinsic_from_table.py --extrinsic notebooks/T_tcp_to_cam.npy --write
#    back up T_tcp_to_cam.npy, promote T_tcp_to_cam_refined.npy, restart the launch, check again
# 5. the extrinsic translation: estimated by every refine_pose run; across distinct scenes
python3 scripts/selfcal_extrinsic.py                                    # --write once 3+ runs agree
```

### Run the cycle by hand gestures

One‑time: fetch MediaPipe's recognizer bundle.

```bash
wget -O notebooks/gesture_recognizer.task \
  https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task
pip install mediapipe
```

With the perception stack and the UR driver already up, one launch starts the gesture
node and the camera aim together (closing the gesture window, `q`, ends both):

```bash
ros2 launch admittance_control gestures.launch.py                     # the aim is LIVE
ros2 launch admittance_control gestures.launch.py aim_dry_run:=true   # aim logged only
ros2 launch admittance_control gestures.launch.py aim:=false          # gestures, no aim
```

The nodes on their own: `ros2 run admittance_control gesture_control_node.py --ros-args -p
model_path:=<...>/gesture_recognizer.task`, `ros2 run admittance_control aim_rate_relay`
(the live aim refuses to start without it), and `ros2 run admittance_control
camera_aim_node.py`, which is a dry run unless you add `--ros-args -p dry_run:=false`.
Without `--ros-args` the `-p` is ignored.

A window opens on the RealSense stream. Then, entirely by hand:

```
Pointing_Up (before capture) aim: the camera turns to centre the fingertip; lower the hand to stop
ILoveYou                     freeze a frame  (keep the hand clear of the part)
Pointing_Up + hold still     cursor → pending point (hollow yellow)
  Pointing_Up elsewhere      → the previous pending point is KEPT as positive (green);
    + hold still               one point per part of an assembly, so SAM2 gets them all
  Thumb_Down                 → mark the pending point "not this one" (red), repeat as needed
  Open_Palm                  → undo: drop the pending point, else the last kept one
Thumb_Up                     → pending point positive + segment ALL points: SAM2 → PPF → FoundationPose
Closed_Fist, held 2 s        refine_pose - the robot moves (tracking_source:=icp: run ICP)
Open_Palm                    welding_points; undo while picking (tracking_source:=icp: stop tracking)
Victory                      save object into the SEPC
```

The status line at the bottom of the window echoes every service reply, so a
failed call is visible without watching the logs. `welding_points`,
`export_mesh` and `reset_environment` stay service calls — there are only 7
built‑in gestures and they are spent. See [Data flow §E](#e-gesture-control).

### Real robot drawing

```bash
ros2 launch admittance_control admittance_control.launch.py real_robot:=true trajectory_key:=circle
```

### Real camera point cloud only

```bash
ros2 launch admittance_control pointcloud.launch.py launch_rviz:=true launch_icp:=false
```

---

## Extending the project — where to start

- **New perception consumer?** Subscribe to `/perception/detections` (latched) or
  `/perception/icp/refined_pose`. Both are in `camera_color_optical_frame`; use TF
  to get `base_link`.
- **Different object?** Put its CAD `.ply` in `models/` (ROS side) **and** in the
  server's `CAD_DIR` under the **same filename** — the classifier returns that stem
  as `obj_name` and the ICP node loads `models/<obj_name>.ply`. Rebuild the PPF
  library (`build_ppf_library.py`) or upload live via the bridge's `~/add_model`. To
  bypass classification, set `PPF_ENABLE=0` on the server and use ICP `model_path`.
- **Generated a new part (an assembly)?** `~/export_mesh` writes a watertight
  `assembly_mesh.ply`; feed it to the bridge's `~/add_model`. Do **not** upload the
  raw `static_env.ply` — it is a faceless point cloud and the server rejects it.
- **New Python library code?** Add the file under `admittance_control/` **and** to the
  `install(FILES …)` list in `CMakeLists.txt`.
- **New node script?** Put it in `scripts/`, `chmod +x`, and add it to the
  `install(PROGRAMS …)` list.
- **Tune ICP?** Params on `icp_pose_refiner_node`: `voxel_size_m`, `max_corr_dist_m`,
  `max_iter`, `n_model_points`, `max_target_points`, `detection_index`, and
  `anderson_depth` (Fast-ICP acceleration; 0 = plain point-to-plane). Logic is in
  `admittance_control/icp.py` (pure NumPy — testable offline against
  `sam6d_results/` + a saved `depth.png`).
- **Tune tracking?** Params on `icp_pose_refiner_node`: `crop_margin_m` (CropBox
  slack around the model AABB — grow it if fast motion drops the object out of the
  box), `tracking_rate_hz`, `lost_fitness` (re-seed threshold), `min_scene_points`,
  `auto_track`, `use_open3d`, `roi_crop` / `roi_pad_px`, `noise_floor_refresh`.
  Launch args: `icp_anderson_depth`, `icp_use_open3d`, `icp_crop_margin_m`,
  `icp_tracking_rate_hz`, `icp_auto_track`.
- **Tracking too slow?** The tick cost is *crop → downsample+normals → ICP*, and
  ICP is ~80% of it — almost entirely nearest‑neighbour lookup. The structural
  wins are already in ([Algorithms §7](#7-tracking-three-filters-replace-the-mask)):
  image‑space ROI cropping, one shared `NNIndex` per tick, and a cached ν floor
  take a 640×480 tick from ~74 ms to ~23 ms without changing the result. So first
  check they are actually on — the startup log prints `roi_crop=` and `nn=`, and
  you want `nn=open3d` (`pip install open3d`, which pulls in SciPy too). After
  that the remaining levers all trade accuracy for speed and should be tuned
  against *your* data, watching the per‑tick `fitness` and `iters` in the log:
  lower `max_iter` (from a warm start, ICP re‑anneals ν from scratch every frame,
  so the default 30 is generous), lower `n_model_points` (query cost is linear in
  it), raise `voxel_size_m` (fewer scene points → faster normals *and* ICP).
- **Tune the weld seam?** `weld_radius_m` first — it must satisfy `gap +
  spacing < R < part_thickness` (§8), and nothing else matters until it does.
  Then `weld_curvature_thresh` (lower ⇒ longer but noisier seam),
  `weld_voxel_m`, `weld_min_neighbors`, `weld_require_cross_object`. All are
  read at call time, so `ros2 param set` then re‑call `~/welding_points`.
- **Tune the assembly filters?** `ground_z_m` (bench height in `base_link`) and
  `bg_subtract_dist_m` (how close a live point must be to the SEPC to be
  considered "already assembled"). Both are live‑settable via `ros2 param set`.
- **New drawing shape?** Extend the primitive generation in `drawing_dispatcher.py`;
  the action server + TOTG handle any waypoint list.
- **Recalibrate the camera?** Regenerate `notebooks/T_tcp_to_cam.npy` (hand‑eye);
  `camera_extrinsic_tf_publisher` picks it up as the `tool0 → camera` extrinsic.

---

## Gotchas learned the hard way

- **Node not found by `ros2 run`?** The script is missing its execute bit
  (`chmod +x scripts/your_node.py`) or isn't in `install(PROGRAMS …)`.
- **`ModuleNotFoundError: admittance_control.<x>`?** Add the module to the
  `install(FILES …)` list — this package does *not* use
  `ament_python_install_package()` — and `colcon build --symlink-install
  --packages-select admittance_control`. A source-tree run works without it, the
  installed node does not: on 2026-10-01 the ICP node died at start-up on a new import
  (it now starts without `refine_pose` and says why).
- **Registration "OK" but the marks are off?** `check_registration` compares the
  registration with its own camera; a calibration error moves both together. Touch with
  the pen (`touch_probe.py`): base top and both faces of a standing part.
- **Contact early on BOTH sides of a standing plate?** A vertical error (camera depth,
  something under a part), not a sideways one: a sideways shift makes one side early and
  the other late. 1 mm of height ≈ 1.4 mm of contact along a 45° pen.
- **Registered, then marked hours later?** Check right after registering and mark right
  after the check: a 2 h gap left a 4 mm disagreement (parts moved or the camera drifted).
- **`refine_pose` says KEPT AS SAVED?** Read the reason: an overlap, a correction beyond
  the limits, or a fit-up change in unmeasured directions. The attempted correction and
  the camera share are printed; replay the capture with `multiview_refine_offline.py
  --set ...` to see what a knob would change.
- **Transit aborts at ~8 N with nothing touching?** The F/T sensor's zero drifted (7 N at
  rest after a power cycle). Free moves re-measure the bias first; if it still trips,
  check the payload on the pendant and `zero_ftsensor`.
- **Self-calibration "ready" from three runs of one scene?** Not independent evidence; and
  any run made before a depth recalibration learned the depth error. Promote only from
  distinct scenes after the last camera change.
- **RViz shows nothing for a point cloud / detection?** Check the **Fixed Frame**
  resolves through TF to the cloud's `frame_id`, and that `camera_info` is actually
  being published (in sim it must be synthesized by the sim camera node).
- **ICP mask/cloud mismatch?** The SAM‑6D mask and the point cloud must be the
  **same frame**. For a moving eye‑in‑hand camera, keep the scene static between the
  SAM‑6D trigger and the ICP trigger, or use `icp_scene_from:=depth_png`.
- **`welding_points` says "no points above curvature"?** `weld_radius_m` is
  smaller than the gap, so no PCA ball ever spans it. Raise it — but not past the
  part thickness, or the opposite failure appears: *every* point looks curved
  because the ball bridges a plate's own two faces.
- **The seam is a blob, not a line?** `weld_require_cross_object` got turned off.
  Curvature alone also fires on each part's outer border, which is a 90° fold too.
- **`welding_points` says fewer than two objects?** It needs `assembly.json` to
  agree with `static_env.npy`. Call `~/save_object` once per part; a single saved
  part has no joint to find.
- **Second part's ICP snaps onto the first?** That's what `bg_subtract` prevents —
  check the SEPC actually contains part A (`/perception/icp/static_env` should show
  it in orange) and that TF `base_link ← camera` resolves.
- **Sim thresholds don't transfer to hardware?** Check `ground_z_m` first (bench ≠
  sim floor), then remember real depth noise grows as `z²` (§11) — a threshold
  tuned at 0.4 m is ~4× tighter than the same threshold at 0.8 m.
- **ICP still shows the previous object's CAD after the part changed?** The running
  node loaded the old module at startup — a source edit (or `--symlink-install`)
  doesn't hot‑reload it. **Restart `icp_pose_refiner`.** Then confirm the log line
  `model <obj_name>.ply (classified <obj_name>)`; if it fell back to `model_path`,
  `models/<obj_name>.ply` is missing or misnamed.
- **`add_model` returns HTTP 500 `NoneType * NoneType` (or 400 "0 faces")?** You
  uploaded a point cloud, not a mesh — almost always `static_env.ply`. Run
  `~/export_mesh` and upload the resulting `assembly_mesh.ply` instead.
- **`export_mesh` fails to import / "needs manifold3d"?** `pip install trimesh
  manifold3d` into the **ROS‑side** Python env (not the server's).
- **Classifier keeps confusing two parts?** Their diameters are within the extent
  pre‑filter's tolerance, so it comes down to the verification margin. Watch the
  score table the bridge logs; if the margin is genuinely thin from that viewpoint,
  set `PPF_MIN_MARGIN` + `PPF_STRICT` on the server so it refuses rather than guesses
  (§12).
- **Second assembly's ICP goes blind where you put the part?** The previous
  assembly is still in the SEPC, subtracting itself out of the live crop. Call
  `~/reset_environment` after `add_model`. Restarting the node is not equivalent —
  it clears memory but `welding_points`/`export_mesh` reload the old
  `static_env.npy` from disk.
- **Bridge logs "ignoring click … the client is pointing at a stale image"?** The
  click's `stamp_ns` does not match the frozen frame — usually a `~/capture` landed
  between picking the points and triggering. Re‑capture and pick again. This is the
  check working: the alternative is segmenting a pixel nobody looked at.
- **Server returns 400 "click … is outside the WxH frame"?** The client latched a
  pixel on a differently‑sized image than it sent. In the gesture node that means
  the live and frozen streams disagree on resolution (someone reconfigured the
  camera mid‑run); it logs an error and suppresses the cursor when it detects this.
- **Gestures only recognized in one hand orientation?** Expected. MediaPipe's
  gesture classifier is deliberately orientation‑dependent — `Thumb_Up` and
  `Thumb_Down` are the same hand geometry and differ *only* by orientation, so it
  cannot be rotation‑invariant. Present the hand upright relative to the image, or
  retrain the head with Model Maker for your camera angle ([§E](#e-gesture-control)).
- **A gesture fires but the next one is swallowed?** `cooldown_sec` is longer than
  the gap between them. The `Pointing_Up → dwell → Thumb_Up` sequence puts ~1 s
  between two fires, so anything above that eats the thumbs‑up. Repeats are already
  blocked by the latch tracking which pose last fired; the cooldown only has to
  absorb recognizer jitter.
- **`QFontDatabase: Cannot find font directory` from the gesture node?** Cosmetic.
  cv2's bundled Qt ships no fonts; `cv2.putText` doesn't use them. Ignore it.
