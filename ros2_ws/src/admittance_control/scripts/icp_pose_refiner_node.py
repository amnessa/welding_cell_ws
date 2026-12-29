#!/usr/bin/env python3
"""Real-time ICP object tracking, seeded by a 6D pose detection.

The seed comes from the pose bridge (``foundationpose_bridge_node.py``, which
saves the server's artifacts into ``results_dir``). The file format is SAM-6D's
-- the FoundationPose server re-emits its result in it deliberately -- so this
node reads the same two files it always has, whichever backend produced them.

Two phases, following notes/realtime_icp.md:

Phase 1 - Initialization (``~/run_icp``, runs once per object)
    Take the segmentation mask (detection_ism.npz) to cut the object region out
    of the camera pointcloud, place the CAD .ply at the detected 6D pose, and
    run point-to-plane ICP to get the initial pose T0. This seeds the tracker's
    ``current_pose`` and (if ``auto_track``) starts Phase 2.

Phase 2 - Tracking loop (timer at ``tracking_rate_hz``, no pose server)
    Each tick: grab the live organized cloud, build a **dynamic CropBox** around
    ``current_pose`` (the model AABB + ``crop_margin_m``) to isolate the object
    -- this replaces the detection mask -- then run **Fast & Robust ICP**
    (Welsch-reweighted, dynamic-nu, Anderson-accelerated point-to-plane;
    ``robust`` + ``anderson_depth``) from ``current_pose`` and update it. The
    Welsch kernel smoothly rejects a gripper/fixture that enters the crop box. The crop box is published as an RViz Marker so you can watch it
    follow the object as you move it. If ICP fitness drops below
    ``lost_fitness`` (object escaped the box) tracking pauses; re-trigger the
    pose bridge and call ``~/run_icp`` again to re-seed.

    The tick is budgeted, because at ``tracking_rate_hz`` it has to fit in one
    period. Three things keep it there, all of which leave the result unchanged:
      * ``roi_crop`` -- the crop box is a bounded 3-D region, so the camera sees
        it inside a bounded *rectangle*. That rectangle is computed first (from
        intrinsics recovered off the organized cloud itself) and the cloud is
        sliced to it, so the float64 cast, the finiteness test and the oriented
        box test only touch pixels that could possibly be inside the box.
      * one ``NNIndex`` per tick, shared by the noise-floor measurement and all
        ~43 of ICP's nearest-neighbour queries, instead of one structure rebuilt
        per solver iteration.
      * ``noise_floor_refresh`` -- the Welsch nu floor measures the depth
        sensor's noise, not the pose, so it is re-measured every N ticks.
    Measured on a 640x480 cloud: ~74 ms/tick before, ~23 ms after.

Multi-object assembly (Model-Based Background Subtraction)
---------------------------------------------------------
    Once an object is placed, ``~/save_object`` bakes its CAD cloud (at the
    refined pose) into a Static Environment Point Cloud (SEPC) held in
    ``static_frame`` (default base_link -- the camera is eye-in-hand, so the SEPC
    cannot live in the moving camera frame). Every subsequent tracking tick
    transforms the live crop into ``static_frame`` and deletes points within
    ``bg_subtract_dist_m`` of the SEPC, so ICP goes blind to already-assembled
    parts and won't snap onto them when the new object is pushed flush. Workflow:
    run_icp (obj A) -> ... -> save_object -> run_icp (obj B). The CAD for each
    object is selected automatically from the server's PPF classification (the
    detection's ``obj_name`` -> ``model_dir/<name>.ply``); ``model_path`` is only
    the fallback/override for when classification is off or names an unknown part.

Services (all std_srvs/srv/Trigger; the reply's `message` says what happened)
-----------------------------------------------------------------------------
    ros2 service call /icp_pose_refiner/run_icp           std_srvs/srv/Trigger
        Phase 1. Needs a fresh capture from the bridge (`/foundationpose_bridge/
        trigger`) in <results_dir>. Loads the classified part's CAD, cuts the
        object out of the cloud with the mask, ICP-refines the detected pose,
        seeds the tracker and (auto_track) starts Phase 2. Reply: fitness / RMSE
        of the seed. Call it again to re-seed after tracking is lost.
    ros2 service call /icp_pose_refiner/stop_tracking     std_srvs/srv/Trigger
    ros2 service call /icp_pose_refiner/start_tracking    std_srvs/srv/Trigger
        Pause / resume the Phase-2 loop (start needs a pose: run_icp first).
    ros2 service call /icp_pose_refiner/save_object       std_srvs/srv/Trigger
        Freeze the tracked CAD into the SEPC (static_frame) at the ROBUST MEAN of
        the tracked poses since the part came to rest (median translation,
        chordal-mean rotation, jumps rejected; earlier resting places in the window
        are excluded, so moving the part by hand before saving is fine; the spread
        is written as pose_stats into assembly.json and printed) - hold still a few
        seconds before saving -
        write static_env.ply/.npy + assembly.json to <save_dir>, stop tracking,
        clear the latched model/scene clouds and the crop box. Reply: object
        number and SEPC size. One call per placed part.
    ros2 service call /icp_pose_refiner/welding_points    std_srvs/srv/Trigger
        Needs >= 2 saved objects. Mode A (weld_method=registration, default):
        the seams COMPUTED from the saved poses with weld_generator's D4 rule,
        plus tack welds by tackrule-0.1. Reply, e.g.
          "mode A: 2 weldable seam(s): fillet 180mm (A:+wxB:-w) gap 0.0..4.8mm,
           ...; rejected {'too_short': 2}; 6 tacks (seam 0: 3, seam 1: 3), 16 mm
           each; weld order s0#1 > s1#1 > s0#3 > s1#3 > s0#2 > s1#2"
        Publishes the seams (<weld_points_topic>), the tack segments
        (<weld_tacks_topic>) and their text labels (<weld_tack_labels_topic>);
        writes welding_seams.json, welding_tacks.json, welding_points.npy/.ply.
        Knobs: weld_pose_tol_mm (how far a registered face may miss the other
        part and still be one joint; 10 mm default, set it from the fiducial
        bound), weld_tacks (on/off). If a saved part has no registry entry
        (models/weldgen_objects.json) the call falls back to the radius-PCA
        detector and the log says why; weld_fallback_pca=false makes it fail
        with that reason instead. weld_method=radius_pca forces the detector
        (weld_radius_m / weld_curvature_thresh / weld_voxel_m). Reloads the
        assembly from disk after a restart, so it can be re-run with other
        knobs without re-locating the parts.
        "ros2 param set /icp_pose_refiner weld_pose_tol_mm " default is 10mm but increase it when weldline is shorter than expected.

    ros2 service call /icp_pose_refiner/export_mesh       std_srvs/srv/Trigger
        Boolean-union the saved parts' CADs at their poses into a watertight
        assembly_mesh.ply (mm), written to <save_dir> and copied into
        model_dir; feed it to the bridge's ~/add_model. Needs trimesh+manifold3d.
    ros2 service call /icp_pose_refiner/reset_environment std_srvs/srv/Trigger
        Start the next assembly: drop the SEPC, saved objects and tracking
        state, blank the latched clouds, archive static_env.* / assembly.json /
        welding_* / assembly_mesh.ply into <save_dir>/previous_assemblies/<ts>/.

    A full cycle:
        (bridge) trigger -> run_icp -> save_object      # part A
        (bridge) trigger -> run_icp -> save_object      # part B, placed against A
        welding_points                                  # seams + tacks
        export_mesh -> (bridge) add_model -> reset_environment

Starting the next assembly
--------------------------
    ``export_mesh`` + the bridge's ``~/add_model`` turn the finished assembly
    into one classifiable part. ``export_mesh`` writes the mesh twice on purpose:
    once into ``save_dir`` (what ``add_model`` uploads, and what the archive keeps)
    and once into ``model_dir`` (the local CAD library), because the server and
    this node each resolve the classified name against their *own* copy. Skip the
    second and the next detection comes back named 'assembly_mesh', finds no such
    .ply here, and quietly falls back to ``model_path`` -- RViz shows the right
    label while ICP fits an old single part.

    Once uploaded, every object in the SEPC is stale
    -- and a stale SEPC keeps subtracting itself out of the live crop, so
    ICP goes blind exactly where the next part gets placed. ``~/reset_environment``
    drops the SEPC, the saved-object list and the tracking state, blanks the
    latched RViz clouds, and moves ``static_env.*`` / ``assembly.json`` into
    ``<save_dir>/previous_assemblies/<timestamp>/``. The files are archived
    rather than deleted, and they have to move: ``_sepc_or_load()`` reloads them
    from disk whenever the in-memory SEPC is None, so leaving them would
    resurrect the old assembly on the next ``welding_points`` call.

        export_mesh -> (bridge) add_model -> reset_environment -> next assembly

Welding points
--------------
    Mode A (default): the SEPC is the parts' CAD at their ICP poses, so the seam
    is implied by the poses. `seam_from_registration` places each saved part's
    weld_generator primitive (registry models/weldgen_objects.json, built by
    scripts/build_weldgen_registry.py) at its pose_static and judges every
    face pair with the D4 accessibility rule under a POSE tolerance: weldable
    seams with class, polyline, torch approach axis and a fit-up figure (gap /
    penetration of the abutting edge - the registration's error, reported, never
    used to reject); rejected candidates are kept with their reason. Tacks by
    tackrule-0.1 on top, each with tack_no (1-based along its seam) and order
    (scene-wide weld sequence). README §8 has the details and the limits.

    Fallback (weld_method=radius_pca, or a part without a registry entry): a
    *radius* PCA neighbourhood (weld_radius_m, which must exceed the gap between
    the parts) makes surface variation spike on the edges bounding the gap, the
    threshold (weld_curvature_thresh) keeps only those, and a voxel grid coarser
    than the gap (weld_voxel_m) averages the two parallel edge lines into a
    single seam, published red on <weld_points_topic>.

Init inputs (from the pose-bridge capture, read fresh on run_icp)
----------------------------------------------------------------
  <results_dir>/detection_pem.json   6D poses (R, t[mm], score, category)
  <results_dir>/detection_ism.npz    per-detection masks: segmentation (K,H,W)
  ``results_dir`` defaults to the FoundationPose bridge's output directory
  (``scripts/foundationpose_results``). Point it at ``scripts/sam6d_results`` to
  replay an old SAM-6D capture -- but do not leave it there by accident, or the
  ICP seeds off a stale mask while the bridge writes elsewhere.
  scene cloud, chosen by ``scene_from``:
    'pointcloud' : latest <pointcloud_topic> (organized sensor_msgs/PointCloud2)
    'depth_png'  : <transfer_dir>/depth.png + camera.json (the exact frame the
                   pose server saw -> guaranteed pixel alignment with the mask)

Publishes
---------
  <scene_cloud_topic>  sensor_msgs/PointCloud2  segmented/cropped scene (white)
  <model_cloud_topic>  sensor_msgs/PointCloud2  CAD model at the refined pose (green)
  <refined_pose_topic> geometry_msgs/PoseStamped
  <crop_box_topic>     visualization_msgs/Marker  the dynamic CropBox wireframe
  <sepc_topic>         sensor_msgs/PointCloud2  frozen assembly cloud (orange, static_frame)
  <weld_points_topic>  sensor_msgs/PointCloud2  weld seams (one colour each; red in the
                                                radius-PCA fallback), static_frame
  <weld_tacks_topic>   sensor_msgs/PointCloud2  tack segments, yellow (first) -> blue (last)
  <weld_tack_labels_topic> visualization_msgs/MarkerArray  "seam.tack_no (w<order>)" texts
  TF: <camera_frame> -> <object_frame>          refined model->camera transform

The point-to-plane / Fast-ICP solver and geometry live in
admittance_control/icp.py (pure NumPy).

Object CAD selection
--------------------
By default the CAD is chosen from the classifier: the detection's ``obj_name`` is
resolved to ``model_dir/<obj_name>.ply``, and ``model_dir`` defaults to the folder
``model_path`` points at. So a single ``model_path`` set to any file in the models
folder is enough to make every classified part resolve:

    ros2 param set /icp_pose_refiner model_path src/admittance_control/models/test_objv2.ply

To pin one CAD regardless of classification (classifier off, or replaying a
capture), set ``model_path`` and the un-classified detections fall back to it.



reachability check
python scripts/tack_reachability.py                 # -> foundationpose_results/tack_reach.json
ros2 run admittance_control tack_reach_marker_node.py --ros-args -p report:=<save_dir>/tack_reach.json


"""

from __future__ import annotations

import json
import shutil
import struct
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformListener, TransformException
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from admittance_control.geometry import quat_to_rotmat, rotmat_to_quat
from admittance_control.icp import (
    NNIndex,
    backproject_depth,
    box_image_roi,
    crop_box_mask,
    estimate_normals_organized,
    icp_point_to_plane,
    infer_pinhole_from_organized,
    load_ply_mesh,
    nearest_neighbor,
    sample_mesh_surface,
    voxel_downsample,
    welsch_nu_end,
)
from admittance_control.sam6d_io import resolve_transfer_dir

# Open3D is optional: if present it does the per-frame voxel downsample + normal
# estimation on the *cropped* cloud (fast C++/KD-tree). Without it we fall back
# to the pure-NumPy path (organized normals + numpy voxel), which also keeps the
# robot side dependency-free.
try:
    import open3d as o3d
    _HAS_OPEN3D = True
except Exception:  # noqa: BLE001 - any import failure -> numpy fallback
    _HAS_OPEN3D = False

try:  # KD-tree for background subtraction against the static environment cloud
    from scipy.spatial import cKDTree as _cKDTree
except Exception:  # noqa: BLE001
    _cKDTree = None


def write_ply_points(path: Path, pts: np.ndarray) -> None:
    """Write an ascii XYZ point cloud to a .ply (viewable / reloadable)."""
    lines = ['ply', 'format ascii 1.0', f'element vertex {len(pts)}',
             'property float x', 'property float y', 'property float z',
             'end_header']
    body = '\n'.join(f'{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}' for p in pts)
    path.write_text('\n'.join(lines) + '\n' + body + ('\n' if len(pts) else ''))


def surface_variation(pts: np.ndarray, radius: float, min_neighbors: int
                      ) -> np.ndarray:
    """Per-point PCA surface variation V = l3 / (l1+l2+l3) over a radius ball.

    A *radius* neighbourhood (not kNN) is what lets the covariance straddle the
    gap between two nearly-orthogonal parts: with R larger than the gap, a point
    on the edge of part A pulls in points from part B, and V spikes exactly as
    if the parts touched. Flat faces give V ~ 0; edges give V ~ 0.05-0.15.

    Points with fewer than ``min_neighbors`` neighbours get V = 0 (isolated
    specks would otherwise produce a degenerate, high-variation covariance).
    """
    n = len(pts)
    var = np.zeros(n)
    if n == 0:
        return var

    if _cKDTree is not None:
        neighbor_ids = _cKDTree(pts).query_ball_point(pts, radius, workers=-1)
    else:  # no scipy: O(N^2) distance matrix (SEPC clouds are small)
        d2 = np.sum((pts[:, None, :] - pts[None, :, :]) ** 2, axis=-1)
        r2 = radius * radius
        neighbor_ids = [np.flatnonzero(row <= r2) for row in d2]

    for i, ids in enumerate(neighbor_ids):
        if len(ids) < min_neighbors:
            continue
        nb = pts[ids]
        cov = np.cov((nb - nb.mean(0)).T, bias=True)
        lam = np.linalg.eigvalsh(cov)          # ascending: l3 <= l2 <= l1
        total = lam.sum()
        if total > 1e-18:
            var[i] = max(lam[0], 0.0) / total
    return var


def make_xyzrgb_cloud(header, pts: np.ndarray, colors: np.ndarray) -> PointCloud2:
    """PointCloud2 (XYZRGB) from (N,3) float points and (N,3) uint8 colors."""
    n = len(pts)
    data = np.zeros(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                              ('rgb', '<f4')])
    data['x'], data['y'], data['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    r, g, b = colors[:, 0].astype(np.uint32), colors[:, 1].astype(np.uint32), \
        colors[:, 2].astype(np.uint32)
    packed = (r << 16) | (g << 8) | b
    data['rgb'] = packed.view(np.float32)

    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = n
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * n
    msg.is_dense = True
    msg.data = data.tobytes()
    return msg


class IcpPoseRefinerNode(Node):
    def __init__(self) -> None:
        super().__init__('icp_pose_refiner')

        self.declare_parameter('results_dir', '')
        # `model_path` is the explicit / fallback CAD. `model_dir` is the directory
        # of CAD .ply files the PPF classifier's answer is resolved against
        # (model_dir/<obj_name>.ply); left empty it defaults to model_path's own
        # directory, so classification just works for the usual single-folder setup.
        self.declare_parameter('model_path', '')
        self.declare_parameter('model_dir', '')
        self.declare_parameter('model_units', 'mm')
        self.declare_parameter('scene_from', 'pointcloud')  # or 'depth_png'
        self.declare_parameter('pointcloud_topic', '/camera/depth/color/points')
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('object_frame', 'sam6d_object')
        self.declare_parameter('scene_cloud_topic', '/perception/icp/scene_cloud')
        self.declare_parameter('model_cloud_topic', '/perception/icp/model_cloud')
        self.declare_parameter('refined_pose_topic', '/perception/icp/refined_pose')
        self.declare_parameter('crop_box_topic', '/perception/icp/crop_box')
        self.declare_parameter('detection_index', -1)   # -1 = best PEM score
        # ICP / sampling knobs.
        self.declare_parameter('n_model_points', 2500)
        self.declare_parameter('voxel_size_m', 0.006)
        self.declare_parameter('max_target_points', 15000)
        self.declare_parameter('max_corr_dist_m', 0.02)
        self.declare_parameter('max_iter', 30)
        self.declare_parameter('anderson_depth', 5)     # 0 = plain point-to-plane
        self.declare_parameter('robust', True)          # Welsch kernel + dynamic-nu (Robust-ICP)
        # Normal gate: a model point pairs with a scene point only if their normals
        # agree within this angle, so the hidden face of a thin plate cannot latch
        # onto its visible face (2026-09-29: the ear registered straddling its two
        # faces, 6.5 deg lean, weld root 10 mm off). <= 0 = off (the old behaviour).
        self.declare_parameter('normal_gate_deg', 60.0)
        self.declare_parameter('use_open3d', True)       # fast crop-cloud voxel+normals
        # Front-end: project the crop box into the image and only unpack its
        # pixel rectangle. Exact (the surviving point set is unchanged), but it
        # skips the finiteness + oriented-box test on every pixel that could not
        # possibly be inside the box -- the dominant front-end cost. Turn off to
        # fall back to scanning the whole cloud.
        self.declare_parameter('roi_crop', True)
        self.declare_parameter('roi_pad_px', 2)
        # The Welsch nu floor measures the *sensor's* noise, not the pose, so it
        # is re-measured only every N ticks instead of every frame (~2.5 ms).
        self.declare_parameter('noise_floor_refresh', 60)
        # Real-time tracking loop (Phase 2).
        self.declare_parameter('crop_margin_m', 0.03)
        self.declare_parameter('tracking_rate_hz', 10.0)
        # save_object averages the ticks since the part came to REST (robust: median
        # translation, chordal-mean rotation, jumps rejected) instead of taking the last
        # one: on a stationary part the tracker wandered 5 mm std / 24 mm range / 6 deg
        # (pose_jitter_probe, 2026-09-25). Moving the part by hand between run_icp and
        # save_object stays allowed: only the newest resting place is averaged.
        self.declare_parameter('save_pose_window', 30)
        self.declare_parameter('save_pose_min', 5)
        # Who follows the part while it is moved (notes/realtime_fp.md, step 6):
        #   'fp'  - (default since 2026-10-06) FoundationPose's GPU tracker on the laptop (fp_tracker_node.py,
        #           <fp_pose_topic>, ~25 Hz). The ICP timer then idles, and save_object
        #           averages the tracker's poses, each put into static_frame with TF at
        #           its OWN image stamp (the wrist camera moves between them).
        #   'icp' - the tracking timer below (CPU, ~10 Hz).
        # ICP keeps the stationary work either way: run_icp, refine_pose.
        self.declare_parameter('tracking_source', 'fp')
        self.declare_parameter('fp_pose_topic', '/perception/fp/pose')
        self.declare_parameter('fp_status_topic', '/perception/fp/status')
        self.declare_parameter('fp_detections_topic', '/perception/detections')
        self.declare_parameter('fp_tracker_node', '/fp_tracker')
        self.declare_parameter('fp_save_pose_window', 75)   # ~3 s at the tracker's ~25 Hz
        self.declare_parameter('fp_max_pose_age_s', 1.0)    # save refuses an older last pose
        # RViz: the tracked part drawn as the usual green model cloud (+ refined_pose and
        # TF <object_frame>) at the tracker's pose, at most this often (0 = off)
        self.declare_parameter('fp_display_hz', 10.0)
        # save_object in fp mode: refine the averaged FoundationPose pose with ICP on
        # fresh live clouds before saving (ICP is the tool for a STATIONARY part:
        # normal gate, ground plane, background subtraction). 2026-10-06: the pure
        # FoundationPose saves interpenetrated by 6-11 mm and refine_pose could not
        # recover them. The ICP result is used only if enough clouds fit and the
        # correction stays within the limits; otherwise the tracker's pose is saved.
        self.declare_parameter('fp_save_icp', True)
        self.declare_parameter('fp_save_icp_frames', 5)        # ICP runs, one per fresh cloud
        self.declare_parameter('fp_save_icp_min_fitness', 0.2)
        self.declare_parameter('fp_save_icp_max_mm', 20.0)     # beyond: keep the tracker pose
        self.declare_parameter('fp_save_icp_max_deg', 8.0)
        self.declare_parameter('auto_track', True)
        self.declare_parameter('lost_fitness', 0.1)
        self.declare_parameter('min_scene_points', 50)
        # Model-based background subtraction (multi-object assembly).
        # SEPC = Static Environment Point Cloud: the CAD clouds of already-placed
        # objects, held in the *static* frame (the camera is eye-in-hand, so the
        # camera frame moves; the SEPC must not). Each tick the live crop is
        # transformed into static_frame and points within bg_subtract_dist_m of
        # the SEPC are deleted, so ICP goes blind to previously assembled parts.
        self.declare_parameter('static_frame', 'base_link')
        self.declare_parameter('bg_subtract', True)
        self.declare_parameter('bg_subtract_dist_m', 0.005)
        self.declare_parameter('sepc_topic', '/perception/icp/static_env')
        self.declare_parameter('save_dir', '')          # '' -> results_dir
        # Ground/table removal: hard Z-truncation in static_frame. Anything at or
        # below ground_z_m is deleted before ICP (sim floor and the real bench
        # sit at different heights, so this is a knob to tune per setup).
        self.declare_parameter('ground_removal', True)
        self.declare_parameter('ground_z_m', -0.10)     # base_link Z of the floor
        # The table is not level in base_link (measured 2026-09-28: 1.57 deg, 8 mm of
        # height change across the work patch - the thickness of a plate), so a flat Z
        # cut either leaves the table in or eats the part. With a plane measured by pen
        # touches (scripts/table_touchoff.py -> notebooks/table_plane.json) the cut
        # follows the plane: points less than ground_plane_offset_m above it are dropped.
        # '' -> the flat ground_z_m cut, as before (the digital twin's floor).
        self.declare_parameter('ground_plane_file', '')
        self.declare_parameter('ground_plane_offset_m', 0.002)
        # Welding-seam extraction from the SEPC (~/welding_points). All lengths
        # are in metres and live in static_frame, like the SEPC itself.
        self.declare_parameter('weld_points_topic', '/perception/icp/welding_points')
        # radius must exceed (gap + SEPC point spacing) so the PCA ball bridges
        # the gap, yet stay under the part thickness or it bridges a plate's own
        # two faces and every point looks curved.
        self.declare_parameter('weld_radius_m', 0.006)
        self.declare_parameter('weld_curvature_thresh', 0.03)
        self.declare_parameter('weld_min_neighbors', 5)
        self.declare_parameter('weld_voxel_m', 0.004)       # > gap: merges the
        #                                    two parallel edge lines into one seam
        # A part's own outer border is a 90-degree fold too, so curvature alone
        # also fires there. Keeping only edge points that see a *different*
        # object within weld_radius_m leaves just the joint between the parts.
        self.declare_parameter('weld_require_cross_object', True)
        # Mode A (notes/seam_two_modes_plan.md): the seam is COMPUTED from the saved
        # parts' registered poses with weld_generator's D4 rule, never detected. The
        # registry says which weldgen primitive each library CAD is
        # (scripts/build_weldgen_registry.py). A part without an entry falls back to
        # the radius-PCA detector above when weld_fallback_pca is true.
        self.declare_parameter('weld_method', 'registration')     # registration | radius_pca
        self.declare_parameter('weldgen_path', '/workspaces/welding_cell_ws/weld_generator')
        self.declare_parameter('weldgen_registry', '')             # '' -> model_dir/weldgen_objects.json
        self.declare_parameter('weld_pose_tol_mm', 10.0)          # relative pose error the two
        #   registrations may have and still be one joint (the bench showed 8-11 mm);
        #   replace by the fiducial-board bound once measured. Not a fit-up tolerance:
        #   gap / penetration is reported per seam as fitup_mm, never used to reject.
        self.declare_parameter('weld_seam_density_per_mm', 1.0)
        self.declare_parameter('weld_fallback_pca', True)
        # Tack welds on the mode-A seams by the generator's tackrule-0.1: each tack
        # carries tack_no (1-based along its seam) and order (scene-wide weld sequence).
        self.declare_parameter('weld_tacks', True)
        self.declare_parameter('weld_tacks_topic', '/perception/icp/welding_tacks')
        self.declare_parameter('weld_tack_labels_topic', '/perception/icp/welding_tack_labels')

        self._camera_frame = str(self.get_parameter('camera_frame').value)
        self._object_frame = str(self.get_parameter('object_frame').value)
        self._scene_from = str(self.get_parameter('scene_from').value)
        self._det_index = int(self.get_parameter('detection_index').value)
        self._n_model = int(self.get_parameter('n_model_points').value)
        self._voxel = float(self.get_parameter('voxel_size_m').value)
        self._max_target = int(self.get_parameter('max_target_points').value)
        self._max_corr = float(self.get_parameter('max_corr_dist_m').value)
        self._max_iter = int(self.get_parameter('max_iter').value)
        self._anderson = int(self.get_parameter('anderson_depth').value)
        self._robust = bool(self.get_parameter('robust').value)
        self._use_o3d = bool(self.get_parameter('use_open3d').value) and _HAS_OPEN3D
        self._roi_crop = bool(self.get_parameter('roi_crop').value)
        self._roi_pad = int(self.get_parameter('roi_pad_px').value)
        self._noise_refresh = int(self.get_parameter('noise_floor_refresh').value)
        if bool(self.get_parameter('use_open3d').value) and not _HAS_OPEN3D:
            self.get_logger().warn(
                'use_open3d=true but open3d is not importable; falling back to '
                'the NumPy voxel/normals path (slower). pip install open3d.')
        self._crop_margin = float(self.get_parameter('crop_margin_m').value)
        self._track_hz = float(self.get_parameter('tracking_rate_hz').value)
        from collections import deque
        self._pose_window = deque(maxlen=max(1, int(self.get_parameter('save_pose_window').value)))
        self._source = str(self.get_parameter('tracking_source').value).strip().lower()
        if self._source not in ('icp', 'fp'):
            self.get_logger().warn(f"tracking_source={self._source!r} unknown; using 'icp'")
            self._source = 'icp'
        # tracking_source=fp: the tracker's poses in STATIC frame (camera poses taken at
        # different stamps cannot be averaged with the wrist camera moving)
        self._fp_window = deque(maxlen=max(1, int(self.get_parameter('fp_save_pose_window').value)))
        self._fp_last = None        # (monotonic receive time, frame_id, image stamp)
        self._fp_object = None      # CAD stem the tracker follows (the bridge's class_id)
        self._fp_state = None       # the tracker's own state, from its status topic
        self._fp_paused = False     # after save_object / stop: ignore until a new registration
        self._fp_shown = 0.0        # monotonic time of the last RViz update from a tracker pose
        self._auto_track = bool(self.get_parameter('auto_track').value)
        self._lost_fitness = float(self.get_parameter('lost_fitness').value)
        self._min_scene = int(self.get_parameter('min_scene_points').value)
        self._static_frame = str(self.get_parameter('static_frame').value)
        self._bg_subtract = bool(self.get_parameter('bg_subtract').value)
        self._bg_dist = float(self.get_parameter('bg_subtract_dist_m').value)
        self._ground_removal = bool(self.get_parameter('ground_removal').value)
        self._ground_z = float(self.get_parameter('ground_z_m').value)
        self._ground_offset = float(self.get_parameter('ground_plane_offset_m').value)
        self._ground_plane = self._load_ground_plane(str(self.get_parameter('ground_plane_file').value))
        save_dir = str(self.get_parameter('save_dir').value)

        # Tracking state (Phase 2). Guarded by _state_lock: with the
        # MultiThreadedExecutor (see main()) the tracking tick and the Trigger
        # services run on different threads and both mutate this state, so a
        # save_object landing halfway through a tick would otherwise freeze a
        # torn pose. The cloud subscription deliberately does *not* take the
        # lock -- keeping it free to run during a tick is the point of the split.
        self._state_lock = threading.RLock()
        self._current_pose: Optional[np.ndarray] = None
        self._tracking = False

        # Pinhole K recovered from the organized cloud (for the ROI crop), and
        # the cached Welsch noise floor. Both are properties of the camera, not
        # of the object, so they survive across ticks.
        self._pinhole_K: Optional[np.ndarray] = None
        self._pinhole_shape = None
        self._noise_floor: Optional[float] = None
        self._noise_age = 0

        # Assembly state: Static Environment Point Cloud (in static_frame) and
        # its KD-tree, plus a record of every object frozen into it so far.
        self._sepc: Optional[np.ndarray] = None
        self._sepc_tree = None
        self._saved: list = []
        self._weld: Optional[np.ndarray] = None

        results_dir = str(self.get_parameter('results_dir').value)
        self._results_dir = (Path(results_dir) if results_dir
                             else resolve_transfer_dir().parent / 'foundationpose_results')
        self._transfer_dir = resolve_transfer_dir()
        self._save_dir = Path(save_dir).expanduser() if save_dir else self._results_dir

        # Load + sample the CAD model (metres). The model is re-resolved on every
        # run_icp from the classifier's answer, so the next object in the assembly
        # loads its own CAD automatically. Load eagerly here only if a static
        # model_path is set; otherwise wait for the first classified detection.
        self._rng = np.random.default_rng(0)
        self._model_name = ''
        self._model = None
        self._model_n = None
        if str(self.get_parameter('model_path').value):
            self._load_model()

        # Three callback groups so the MultiThreadedExecutor can overlap them.
        # The tracking tick is long (tens of ms); on the default single group it
        # blocks the cloud subscription for its whole duration, so every tick
        # ends up refining against a frame that is at least one tick stale --
        # a latency bug in a *tracker*. Separate groups let the newest cloud keep
        # arriving while ICP runs. Services share one group so they serialize
        # with each other, and the lock serializes them against the tick.
        self._cloud_cbg = MutuallyExclusiveCallbackGroup()
        self._timer_cbg = MutuallyExclusiveCallbackGroup()
        self._srv_cbg = MutuallyExclusiveCallbackGroup()

        self._latest_cloud: Optional[PointCloud2] = None
        self.create_subscription(
            PointCloud2, str(self.get_parameter('pointcloud_topic').value),
            self._on_cloud, qos_profile_sensor_data,
            callback_group=self._cloud_cbg)
        if self._source == 'fp':
            fp_cbg = MutuallyExclusiveCallbackGroup()
            g = lambda n: str(self.get_parameter(n).value)  # noqa: E731
            self.create_subscription(PoseStamped, g('fp_pose_topic'), self._on_fp_pose, 10,
                                     callback_group=fp_cbg)
            self.create_subscription(String, g('fp_status_topic'), self._on_fp_status, 10,
                                     callback_group=fp_cbg)
            self.create_subscription(
                Detection3DArray, g('fp_detections_topic'), self._on_fp_detection,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=fp_cbg)
            ns = g('fp_tracker_node').rstrip('/')
            self._fp_stop_cli = self.create_client(Trigger, f'{ns}/stop', callback_group=fp_cbg)
            self._fp_start_cli = self.create_client(Trigger, f'{ns}/start', callback_group=fp_cbg)

        # Latched: each trigger is a discrete result, so a late-joining RViz
        # still sees the last ICP output.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._scene_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('scene_cloud_topic').value), latched)
        self._model_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('model_cloud_topic').value), latched)
        self._pose_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter('refined_pose_topic').value), latched)
        self._box_pub = self.create_publisher(
            Marker, str(self.get_parameter('crop_box_topic').value), latched)
        self._sepc_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('sepc_topic').value), latched)
        self._weld_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('weld_points_topic').value), latched)
        self._tack_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('weld_tacks_topic').value), latched)
        self._tack_label_pub = self.create_publisher(
            MarkerArray, str(self.get_parameter('weld_tack_labels_topic').value), latched)
        self._tf = TransformBroadcaster(self)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        for name, handler in (
                ('~/run_icp', self._on_trigger),
                ('~/stop_tracking', self._on_stop_tracking),
                ('~/start_tracking', self._on_start_tracking),
                ('~/save_object', self._on_save_object),
                ('~/welding_points', self._on_welding_points),
                ('~/export_mesh', self._on_export_mesh),
                ('~/reset_environment', self._on_reset_environment),
                ('~/refine_pose', self._on_refine_pose)):
            self.create_service(Trigger, name, handler,
                                callback_group=self._srv_cbg)

        # Multi-view close-range refinement (notes/multiview_refine_plan.md, step 5):
        # its motion (joint states, wrench, the trajectory action) runs in a reentrant
        # group of its own, and ~/abort_refine in another, so it is not stuck behind a
        # refine_pose that holds the services' group for the whole run.
        # An optional feature must never take registration down with it: if it cannot
        # load (2026-10-01: a restart before the new modules were installed killed the
        # whole node at this import), the node runs without refine_pose and says why.
        self._mv = None
        try:
            from admittance_control.multiview_service import MultiviewRefiner
            self._mv = MultiviewRefiner(self, ReentrantCallbackGroup())
            self.create_service(Trigger, '~/abort_refine', self._on_abort_refine,
                                callback_group=MutuallyExclusiveCallbackGroup())
        except Exception as exc:  # noqa: BLE001
            self._mv_error = repr(exc)
            self.get_logger().error(
                f'refine_pose unavailable ({exc!r}); everything else runs. After adding '
                'modules: colcon build --symlink-install --packages-select admittance_control')

        # Live-tunable filter knobs (ros2 param set ... takes effect next frame).
        self.add_on_set_parameters_callback(self._on_set_params)

        # Tracking timer (Phase 2): always spinning, but a no-op until seeded.
        period = 1.0 / self._track_hz if self._track_hz > 0 else 1.0 / 15.0
        self._track_timer = self.create_timer(period, self._on_track_tick,
                                              callback_group=self._timer_cbg)

        self.get_logger().info(
            f'ICP refiner ready. scene_from={self._scene_from}, '
            f'anderson_depth={self._anderson}, robust={self._robust}, '
            f'track@{self._track_hz:g}Hz, '
            f'scene_prep={"open3d" if self._use_o3d else "numpy"}, '
            f'roi_crop={self._roi_crop}, nn={NNIndex(np.zeros((1, 3))).backend}, '
            f'bg_subtract={self._bg_subtract}@{self._bg_dist * 1000:g}mm, '
            f'ground_removal={self._ground_removal}@z>{self._ground_z:g}m '
            f'(static_frame={self._static_frame}). '
            f'results_dir={self._results_dir}. Call ~/run_icp to seed + track.')

    # ── CAD model (re-resolved each run_icp to the classified object) ─────
    def _resolve_model_path(self, object_name: str) -> str:
        """Which .ply to load: the classified object first, then model_path.

        The PPF classifier on the server names the CAD it registered against and
        puts that name in the detection (`obj_name`). Resolving it here to
        ``model_dir/<name>.ply`` is what keeps ICP matching the *same* mesh the
        server used -- without it, the second object in an assembly is refined
        against the first object's CAD, which is exactly the "wrong point cloud"
        symptom. `model_path` remains the fallback (classifier off, or an unknown
        name) and the override (set it and leave the object un-classified).
        """
        model_path = str(self.get_parameter('model_path').value)
        model_dir = str(self.get_parameter('model_dir').value)
        # Default the CAD directory to model_path's own folder, so an existing
        # single-object setup resolves classified names with no extra config.
        if not model_dir and model_path:
            model_dir = str(Path(model_path).expanduser().parent)

        if object_name and model_dir:
            cand = Path(model_dir).expanduser() / f'{object_name}.ply'
            if cand.is_file():
                return str(cand)
            self.get_logger().warn(
                f"classifier named '{object_name}' but {cand} does not exist; "
                f"falling back to model_path={model_path or '(unset)'}")
        if model_path:
            return model_path
        raise RuntimeError(
            f"no CAD to load: classification returned '{object_name or 'nothing'}' "
            f"with no matching .ply in model_dir={model_dir or '(unset)'}, and "
            'model_path is unset.')

    def _load_model(self, object_name: str = '') -> None:
        resolved = self._resolve_model_path(object_name)
        name = Path(resolved).name
        # Skip the (fairly costly) mesh sample if nothing changed since last call.
        n_model = int(self.get_parameter('n_model_points').value)
        units = str(self.get_parameter('model_units').value).lower()
        key = (resolved, n_model, units)
        if getattr(self, '_model_key', None) == key:
            return
        scale = 0.001 if units == 'mm' else 1.0
        verts, faces = load_ply_mesh(Path(resolved).expanduser())
        self._n_model = n_model
        self._model, self._model_n = sample_mesh_surface(verts, faces, n_model, self._rng,
                                                         return_normals=True)
        self._model = self._model * scale
        # Model-frame AABB -> dynamic CropBox extent (+ margin) for tracking.
        self._model_lo = self._model.min(0)
        self._model_hi = self._model.max(0)
        self._model_name = name
        self._model_key = key
        self.get_logger().info(
            f'model {name}{f" (classified {object_name})" if object_name else ""}: '
            f'{len(self._model)} pts, '
            f'extent(m)={np.round(self._model_hi - self._model_lo, 3)}')

    # ── Cloud cache ──────────────────────────────────────────────────────
    def _on_cloud(self, msg: PointCloud2) -> None:
        self._latest_cloud = msg

    # ── Triggers ─────────────────────────────────────────────────────────
    def _on_trigger(self, request, response):
        """Phase 1: FoundationPose-mask ICP init, then (auto_track) start tracking."""
        with self._state_lock:
            try:
                # _run_once resolves the CAD from the classified detection itself.
                ok, message = self._run_once()
            except Exception as exc:  # noqa: BLE001 - report any failure to caller
                self.get_logger().error(f'ICP init failed: {exc}')
                response.success = False
                response.message = f'ICP init failed: {exc}'
                return response
            # Re-seeding is the one moment the scene really can change (new part,
            # new stand-off), so drop the cached sensor-noise estimate with it.
            self._noise_floor, self._noise_age = None, 0
            if ok and self._source == 'fp':
                message += (' | the part is followed by the FoundationPose tracker '
                            '(tracking_source=fp); the ICP tick idles')
            elif ok and self._auto_track:
                self._tracking = True
                self.get_logger().info('tracking started (Phase 2).')
                message += ' | tracking started'
        response.success = ok
        response.message = message
        return response

    def _on_stop_tracking(self, request, response):
        with self._state_lock:
            self._tracking = False
            if self._source == 'fp':
                self._fp_freeze()
        response.success = True
        response.message = ('tracking stopped; the pose is frozen (save_object uses the frames '
                            'before the stop, start_tracking resumes)'
                            if self._source == 'fp' else 'tracking stopped')
        self.get_logger().info('tracking stopped.')
        return response

    def _on_start_tracking(self, request, response):
        if self._source == 'fp':
            with self._state_lock:
                self._fp_paused = False
                self._fp_window.clear()
            ok = self._fp_start_cli.service_is_ready()
            if ok:
                self._fp_start_cli.call_async(Trigger.Request())
            response.success = ok
            response.message = ('FoundationPose tracker restarted from the last registration'
                                if ok else 'fp_tracker_node is not running (its ~/start is not available)')
            return response
        with self._state_lock:
            if self._current_pose is None:
                response.success = False
                response.message = 'no pose to track yet; call ~/run_icp first'
                return response
            self._tracking = True
        response.success = True
        response.message = 'tracking started'
        self.get_logger().info('tracking started (Phase 2).')
        return response

    def _on_set_params(self, params):
        """Apply live changes to the filter knobs (ground / bg-subtract / lost).

        Lets you sweep ground_z_m etc. with ``ros2 param set`` while tracking,
        without relaunching -- handy since sim and real ground heights differ.
        """
        for p in params:
            if p.name == 'ground_removal':
                self._ground_removal = bool(p.value)
            elif p.name == 'ground_z_m':
                self._ground_z = float(p.value)
            elif p.name == 'ground_plane_offset_m':
                self._ground_offset = float(p.value)
            elif p.name == 'ground_plane_file':
                self._ground_plane = self._load_ground_plane(str(p.value))
            elif p.name == 'bg_subtract':
                self._bg_subtract = bool(p.value)
            elif p.name == 'bg_subtract_dist_m':
                self._bg_dist = float(p.value)
            elif p.name == 'lost_fitness':
                self._lost_fitness = float(p.value)
        self.get_logger().info(
            f'params updated: ground_removal={self._ground_removal} '
            f'ground_z_m={self._ground_z:g}m bg_subtract={self._bg_subtract} '
            f'bg_dist={self._bg_dist:g}m lost_fitness={self._lost_fitness:g}')
        return SetParametersResult(successful=True)

    def _on_save_object(self, request, response):
        """Freeze the current object into the SEPC (Model-Based Background Sub).

        Bakes the CAD model at its refined pose into the Static Environment
        Point Cloud (held in static_frame), rebuilds the background KD-tree,
        persists it, and clears the tracking state so the next object can be
        introduced (set model_path if it differs, then call ~/run_icp).
        """
        with self._state_lock:
            if self._current_pose is None:
                response.success = False
                response.message = (
                    'no pose from the FoundationPose tracker yet (tracking_source=fp): '
                    'register the part, check /perception/fp/status'
                    if self._source == 'fp' else 'no refined pose to save; call ~/run_icp first')
                return response
            try:
                ok, message = self._save_object()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'save_object failed: {exc}')
                response.success = False
                response.message = f'save_object failed: {exc}'
                return response
        response.success = ok
        response.message = message
        return response

    def _on_refine_pose(self, request, response):
        """Multi-view close-range refinement of the saved parts (multiview_service.py).
        mv_dry_run:=true only plans the views and shows them in RViz (default false: it moves)."""
        if self._mv is None:
            response.success = False
            response.message = f'refine_pose unavailable: {getattr(self, "_mv_error", "?")}'
            return response
        try:
            response.success, response.message = self._mv.run()
        except Exception as exc:  # noqa: BLE001 - report, never kill the node
            self.get_logger().error(f'refine_pose failed: {exc!r}')
            response.success, response.message = False, f'refine_pose failed: {exc!r}'
        return response

    def _on_abort_refine(self, request, response):
        self._mv.exec.abort()
        response.success, response.message = True, 'abort requested (the arm stops where it is)'
        return response

    def _model_dir(self) -> Path:
        """The CAD folder: model_dir, else model_path's folder (as the loader resolves it)."""
        model_dir = str(self.get_parameter('model_dir').value)
        if not model_dir:
            model_dir = str(Path(str(self.get_parameter('model_path').value)).expanduser().parent)
        return Path(model_dir).expanduser()

    _make_cloud = staticmethod(lambda header, pts, colors: make_xyzrgb_cloud(header, pts, colors))

    def _apply_multiview(self, results, capture: str) -> str:
        """Take refine_pose's accepted poses into the saved parts, rebuild the SEPC from
        the CAD at the new poses (each object keeps its point count: the SEPC's object
        labels are derived from them), persist assembly.json, publish."""
        units = str(self.get_parameter('model_units').value).lower()
        scale = 0.001 if units == 'mm' else 1.0
        with self._state_lock:
            n_acc = 0
            for o, r in zip(self._saved, results):
                o['refine'] = {'capture': capture, 'accepted': bool(r.accepted), 'reason': r.reason,
                               'correction_mm': float(r.correction_mm), 'correction_deg': float(r.correction_deg),
                               'not_measured': list(r.weak), 'view_spread_mm': float(r.view_spread_mm),
                               # the twin check turned the saved pose before refining (a pipe end for end)
                               'turned': str(getattr(r, 'turned', '')),
                               # a cut end's spin settled by its contact (multiview_refine.settle_cut)
                               'settled': str(getattr(r, 'settled', ''))}
                if r.accepted:
                    o['pose_before_refine'] = o['pose_static']
                    o['pose_static'] = np.asarray(r.T, float).tolist()
                    n_acc += 1
            if n_acc:
                pts = []
                for o in self._saved:
                    v, f = load_ply_mesh(self._model_dir() / o['model'])
                    p = sample_mesh_surface(v, f, int(o['n_points']), self._rng) * scale
                    T = np.asarray(o['pose_static'], float)
                    pts.append(p @ T[:3, :3].T + T[:3, 3])
                self._sepc = np.vstack(pts)
                self._sepc_tree = _cKDTree(self._sepc) if _cKDTree is not None else None
                self._publish_sepc()
            note = self._persist_sepc()
        return (f'{n_acc}/{len(results)} part(s) refined and applied to the saved assembly '
                f'(rejected ones keep their saved pose); {note} Next: ~/welding_points.')

    def _on_export_mesh(self, request, response):
        """Build a watertight CAD mesh of the assembled scene, ready to upload.

        The SEPC (static_env.ply) is a point cloud with no faces, so the host's
        /add_model rejects it. But each saved object's original CAD and its refined
        ``pose_static`` are known, so we re-instantiate those CADs at their poses and
        boolean-union them (admittance_control.assembly_mesh) into a faced, watertight
        .ply in millimetres -- exactly what /add_model wants. It is written to
        ``<save_dir>/assembly_mesh.ply``, which is where the bridge looks by
        default, so uploading it takes no parameter:

            ros2 service call /foundationpose_bridge/add_model std_srvs/srv/Trigger

        A second copy goes into ``model_dir``, because the upload only teaches the
        *server*: the detection then comes back classified 'assembly_mesh' and this
        node has to be able to resolve that name to a local .ply. See below.
        """
        try:
            from admittance_control.assembly_mesh import (
                build_assembly_mesh, load_assembly)
        except Exception as exc:  # noqa: BLE001 - missing trimesh/manifold3d etc.
            response.success = False
            response.message = (f'could not import assembly_mesh ({exc}); '
                                'pip install trimesh manifold3d')
            return response

        # Prefer the fresh in-memory manifest; fall back to the persisted one so a
        # restarted node can still export the last assembly. Snapshot it under the
        # lock so a concurrent save_object cannot grow the list mid-read.
        with self._state_lock:
            objects = [(o['model'],
                        np.asarray(o['pose_static'], dtype=np.float64).reshape(4, 4))
                       for o in self._saved]
        if not objects:
            assembly_json = self._save_dir / 'assembly.json'
            if not assembly_json.is_file():
                response.success = False
                response.message = ('no saved objects and no assembly.json; '
                                    'call ~/save_object first')
                return response
            _, objects = load_assembly(assembly_json)

        # Same CAD folder and unit convention the model loader uses.
        model_dir = str(self.get_parameter('model_dir').value)
        model_path = str(self.get_parameter('model_path').value)
        if not model_dir and model_path:
            model_dir = str(Path(model_path).expanduser().parent)
        mesh_scale = 0.001 if str(self.get_parameter('model_units').value).lower() == 'mm' else 1.0
        out_path = self._save_dir / 'assembly_mesh.ply'

        try:
            mesh, stats = build_assembly_mesh(objects, model_dir, mesh_scale=mesh_scale)
            self._save_dir.mkdir(parents=True, exist_ok=True)
            mesh.export(str(out_path))
        except Exception as exc:  # noqa: BLE001 - report any build/export failure
            self.get_logger().error(f'export_mesh failed: {exc}')
            response.success = False
            response.message = f'export_mesh failed: {exc}'
            return response

        # The upload teaches the *server* this part, under the name of the file it
        # was sent as ('assembly_mesh'). From the next trigger on, detections come
        # back classified as that -- and _resolve_model_path turns the name into
        # model_dir/<name>.ply on THIS side. Without a copy there the lookup misses,
        # falls back to model_path, and ICP silently refines the finished assembly
        # against a single old part while RViz shows the right label. So the export
        # lands in the CAD library too: same file, same mm units, both sides agree.
        # (Deliberately not in save_dir's archive path -- reset_environment retires
        # the assembly artifacts, but this is a library part now and must persist.)
        library_copy = ''
        if model_dir:
            try:
                dest = Path(model_dir).expanduser() / out_path.name
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(out_path, dest)
                library_copy = str(dest)
            except Exception as exc:  # noqa: BLE001 - the upload copy is still good
                self.get_logger().error(
                    f'could not copy the assembly into model_dir ({exc}); ICP will '
                    f'fall back to model_path when the server classifies '
                    f'{out_path.stem}. Copy {out_path} to {model_dir} by hand.')
        else:
            self.get_logger().warn(
                'model_dir and model_path are both unset, so the assembly could not '
                f'be added to the local CAD library; copy {out_path} next to your '
                'other .ply models or ICP will not find it when it is classified.')

        if not stats['watertight']:
            self.get_logger().warn(
                'assembly mesh is NOT watertight; the union may have holes. It will '
                'still upload, but check it before trusting the model.')
        summary = (f"wrote {out_path} from {len(objects)} part(s): "
                   f"{stats['vertices']}v/{stats['faces']}f, "
                   f"watertight={stats['watertight']}, extents(mm)={stats['extents_mm']}"
                   + (f"; copied into the CAD library at {library_copy}"
                      if library_copy else '')
                   + f". Upload it with: ros2 service call "
                   f"/foundationpose_bridge/add_model std_srvs/srv/Trigger")
        self.get_logger().info(summary)
        response.success = True
        response.message = summary
        return response

    # ── Start a new assembly ─────────────────────────────────────────────
    def _on_reset_environment(self, request, response):
        """Forget the current assembly so the next one starts from an empty scene.

        Needed once the exported mesh has been uploaded with ~/add_model: from
        that point the assembly is a single classifiable part, and every object
        baked into the SEPC is stale. Left in place it keeps subtracting itself
        out of the live crop, so ICP goes blind to the very region the next part
        is placed in.

        Clearing memory alone is not enough. `_sepc_or_load()` lazily reloads
        `static_env.npy` (and `assembly.json`) from `save_dir` whenever `_sepc`
        is None, so an in-memory-only reset would look clean until the next
        ~/welding_points or ~/export_mesh silently resurrected the old assembly.
        The files are moved aside, not deleted -- you have usually just exported a
        mesh from them, and losing that provenance to a reset would be its own
        bug.
        """
        with self._state_lock:
            archived = self._archive_assembly()

            had = len(self._saved)
            n_points = 0 if self._sepc is None else len(self._sepc)
            self._sepc = None
            self._sepc_tree = None
            self._saved = []
            self._weld = None
            self._tracking = False
            self._current_pose = None
            self._noise_floor, self._noise_age = None, 0
            if self._source == 'fp':
                self._fp_pause_and_stop()

        # The SEPC and weld topics are latched, so RViz holds the last cloud it
        # was sent until something replaces it. Publish empties, or the orange
        # assembly stays on screen after the state behind it is gone -- exactly
        # the confusion this service exists to end.
        self._publish_empty_cloud(self._sepc_pub)
        self._publish_empty_cloud(self._weld_pub)

        message = (f'environment reset: dropped {had} saved object(s) '
                   f'({n_points} SEPC points) and cleared tracking. {archived}')
        self.get_logger().info(message)
        response.success = True
        response.message = message
        return response

    def _archive_assembly(self) -> str:
        """Move the on-disk assembly artifacts into a timestamped subdirectory."""
        names = ('static_env.npy', 'static_env.ply', 'assembly.json',
                 'assembly_mesh.ply', 'welding_points.npy', 'welding_points.ply',
                 'welding_seams.json', 'welding_tacks.json')
        present = [n for n in names if (self._save_dir / n).is_file()]
        if not present:
            return 'nothing on disk to archive.'
        dest = self._save_dir / 'previous_assemblies' / time.strftime('%Y%m%d-%H%M%S')
        try:
            dest.mkdir(parents=True, exist_ok=True)
            for name in present:
                shutil.move(str(self._save_dir / name), str(dest / name))
        except Exception as exc:  # noqa: BLE001
            # A half-moved directory would leave a stale static_env.npy behind and
            # silently reload it later, so say so loudly rather than report success.
            self.get_logger().error(
                f'could not archive the old assembly ({exc}); files may remain in '
                f'{self._save_dir} and will be reloaded on the next welding_points '
                f'or export_mesh call. Move them aside by hand.')
            return f'(warning: archiving failed: {exc})'
        return f'moved {len(present)} file(s) to {dest}.'

    def _publish_empty_cloud(self, publisher) -> None:
        header = self._make_header(self._static_frame,
                                   self.get_clock().now().to_msg())
        empty = np.zeros((0, 3), dtype=np.float32)
        publisher.publish(make_xyzrgb_cloud(header, empty,
                                            np.zeros((0, 3), dtype=np.uint8)))

    def _on_welding_points(self, request, response):
        """Extract the weld seam from the SEPC and publish it (red) for RViz."""
        with self._state_lock:
            try:
                ok, message = self._welding_points()
            except Exception as exc:  # noqa: BLE001 - report any failure to caller
                self.get_logger().error(f'welding_points failed: {exc}')
                response.success = False
                response.message = f'welding_points failed: {exc}'
                return response
        response.success = ok
        response.message = message
        return response

    # ── Weld seam: PCA curvature over a gap-bridging radius ───────────────
    def _sepc_or_load(self) -> Optional[np.ndarray]:
        """The in-memory SEPC, or the last persisted one (node may have restarted)."""
        if self._sepc is not None:
            return self._sepc
        cached = self._save_dir / 'static_env.npy'
        if not cached.exists():
            return None
        self._sepc = np.load(cached)
        self._sepc_tree = _cKDTree(self._sepc) if _cKDTree is not None else None
        manifest = self._save_dir / 'assembly.json'
        if manifest.exists():   # restore _saved so object ids can be rebuilt
            self._saved = json.loads(manifest.read_text()).get('objects', [])
        self.get_logger().info(f'loaded SEPC from {cached} ({len(self._sepc)} pts)')
        return self._sepc

    def _sepc_object_ids(self) -> Optional[np.ndarray]:
        """Per-point object index, from the order objects were stacked into the SEPC."""
        counts = [int(o['n_points']) for o in self._saved]
        if len(counts) < 2 or sum(counts) != len(self._sepc):
            return None
        return np.repeat(np.arange(len(counts)), counts)

    def _welding_points(self):
        """Dispatch: mode A (seam from the registered poses) or the radius-PCA detector."""
        method = str(self.get_parameter('weld_method').value).lower()
        if method == 'registration':
            try:
                return self._welding_seams_registration()
            except Exception as exc:  # noqa: BLE001 - RegistryError or an import failure
                if not bool(self.get_parameter('weld_fallback_pca').value):
                    raise
                self.get_logger().warn(
                    f'mode A (registration seam) unavailable: {exc}; falling back to '
                    'radius-PCA on the SEPC')
        return self._welding_points_pca()

    def _welding_seams_registration(self):
        """Mode A: every seam of the saved assembly, computed from `pose_static`.

        The SEPC is the CAD at the ICP poses, so the seam is implied by the poses:
        the placed primitives' surface intersections, judged by the D4 accessibility
        rule (weldable / reject reason / torch approach). Publishes the weldable seams
        as a coloured cloud (one colour per seam) for RViz and writes
        welding_seams.json (every candidate, negatives included) next to
        welding_points.npy/.ply (weldable points only, for existing consumers).
        """
        from admittance_control import seam_from_registration as sfr
        from admittance_control.weldgen_registry import load_registry

        self._sepc_or_load()                     # also restores self._saved after a restart
        if len(self._saved) < 2:
            return False, ('mode A needs at least two saved objects (assembly.json); '
                           f'have {len(self._saved)}')
        reg_path = self._registry_path()
        objects = [(o['model'], np.asarray(o['pose_static'], dtype=np.float64).reshape(4, 4))
                   for o in self._saved]
        try:
            registry = load_registry(reg_path)
        except (OSError, ValueError):
            registry = {'parts': {}}
        # a part without a registry entry (a scanned, hand-cut part fits no primitive): the
        # seams of the whole assembly come from the placed meshes instead (mesh_seams.py)
        missing = [n for n, _ in objects if Path(n).stem not in (registry.get('parts') or {})]
        if missing:
            # two plates that are exactly their drawings meet edge to edge or face to face too:
            # their joint is recognised and the plates are put in contact (plate_joints.py)
            from admittance_control import plate_joints
            exact = plate_joints.exact_entries(Path(reg_path).parent, [n for n, _ in objects])
            if exact is not None and len(objects) == 2:
                return self._welding_seams_plates(objects, exact)
            return self._welding_seams_mesh(objects, Path(reg_path).parent, missing)
        # a CAD replaced after the registry was built: its entry describes another part
        # (2026-10-15: the new plate kept the old plate's entry, turned 90 deg, no seam)
        from admittance_control.part_shapes import stale_entries
        stale = stale_entries(Path(reg_path).parent, [n for n, _ in objects],
                              str(self.get_parameter('weldgen_path').value) or None)
        if stale:
            return False, ('mode A: the registry no longer describes ' + ', '.join(
                f'{n} (its CAD is {d:.0f} mm off the entry)' for n, d in stale.items())
                + ' - the CAD changed: python3 scripts/build_weldgen_registry.py --verify')
        wg = str(self.get_parameter('weldgen_path').value) or None
        parts = sfr.posed_parts(objects, registry, pose_units='m', weldgen_path=wg)
        access = sfr.runtime_access(
            parts, pose_tol_mm=float(self.get_parameter('weld_pose_tol_mm').value))
        settle_note = self._settle_cut_spins(parts, access, objects, registry)
        seams = sfr.compute_seams(
            parts, access, density_per_mm=float(self.get_parameter('weld_seam_density_per_mm').value),
            weldgen_path=wg)
        return self._emit_seams(
            seams, objects, access, 'registration', reg_path, 'mode A', settle_note,
            lambda: sfr.compute_tacks(parts, seams, scene_id=str(self._save_dir), weldgen_path=wg))

    def _welding_seams_mesh(self, objects, models_dir, missing):
        """The seams of an assembly with parts that have no registry entry: from the placed
        meshes (`mesh_seams`: a member's wall, continued, meeting the base's surface), judged
        by the generator's rule and written in mode A's format, so the tacks, the reach
        report, the marking and the Phase 9 recorder read them unchanged. Covers a member
        standing on a surface; two flat plates go to `_welding_seams_plates`."""
        from admittance_control import mesh_seams as ms
        from admittance_control import seam_from_registration as sfr
        wg = str(self.get_parameter('weldgen_path').value) or None
        parts = ms.placed_meshes(objects, models_dir, pose_units='m')
        access = ms.default_access(pose_tol_mm=float(self.get_parameter('weld_pose_tol_mm').value))
        seams = ms.compute_seams(
            parts, access, density_per_mm=float(self.get_parameter('weld_seam_density_per_mm').value),
            weldgen_path=wg)
        why = f" (from the meshes: no registry entry for {', '.join(missing)})"
        return self._emit_seams(
            seams, objects, access, 'mesh', None, 'mesh seams', why,
            lambda: sfr.compute_tacks(None, seams, scene_id=str(self._save_dir), weldgen_path=wg,
                                      objects=ms.scene_objects(parts)))

    def _welding_seams_plates(self, objects, exact):
        """The seams of two flat plates that are exactly their drawings (`plate_joints`): which
        joint the registered poses make, the smallest motion that brings the plates into the
        contact this joint has, then the generator's rule with the table as its fixture. The
        poses in contact are saved like a settled spin: the seam lies on the parts, and
        reachability and marking use the same poses. The registered poses stay beside them, so a
        second call starts from the registration again and not from its own result."""
        from admittance_control import plate_joints as pj
        from admittance_control import seam_from_registration as sfr
        registered = []
        for o, (name, T) in zip(self._saved, objects):
            c = (o.get('pose_stats') or {}).get('plate_contact') or {}
            again = c and np.allclose(np.asarray(c['pose_contact'], float), T, atol=1e-9)
            registered.append((name, np.asarray(c['pose_registered'], float) if again else T))
        try:
            r = pj.seams_of(registered, exact, pose_units='m',
                            density_per_mm=float(self.get_parameter('weld_seam_density_per_mm').value))
        except pj.PlateJointError as exc:       # nothing is computed from poses that make no joint
            return False, f'plate seams: {exc}. Register the parts again; no seam is computed.'
        moved = []
        for i, ((name, T_reg), (_, T_new)) in enumerate(zip(registered, r['objects'])):
            moved.append(float(np.linalg.norm(T_new[:3, 3] - T_reg[:3, 3]) * 1000.0))
            self._saved[i].setdefault('pose_stats', {})['plate_contact'] = {
                'joint': r['joint']['type'], 'pose_registered': np.asarray(T_reg, float).tolist(),
                'pose_contact': np.asarray(T_new, float).tolist()}
        self._move_saved({i: T for i, (_, T) in enumerate(r['objects'])}, objects)
        note = self._persist_sepc()
        self.get_logger().info(f"plates: {pj.describe(r['joint'])}. {note}")
        weg = str(self.get_parameter('weldgen_path').value) or None
        return self._emit_seams(
            r['seams'], r['objects'], r['access'], 'plates', None, 'plate seams',
            f" ({pj.describe(r['joint'])})",
            lambda: sfr.compute_tacks(r['parts'], r['seams'], scene_id=str(self._save_dir), weldgen_path=weg),
            more={'joint': r['joint'],
                  'objects_registered': [{'model': n, 'pose_static': np.asarray(T, float).tolist()} for n, T in registered]})

    def _move_saved(self, poses, objects):
        """Give saved parts new poses `{index: 4x4, m}`: pose_static and their SEPC points."""
        counts = [int(o.get('n_points', 0)) for o in self._saved]
        starts = np.concatenate([[0], np.cumsum(counts)]).astype(int)
        for i, T_new in poses.items():
            S = np.asarray(T_new, float) @ np.linalg.inv(np.asarray(objects[i][1], float))
            self._saved[i]['pose_static'] = np.asarray(T_new, float).tolist()
            if self._sepc is not None and sum(counts) == len(self._sepc):
                sl = slice(starts[i], starts[i + 1])
                self._sepc[sl] = self._sepc[sl] @ S[:3, :3].T + S[:3, 3]
        if self._sepc is not None:
            self._sepc_tree = _cKDTree(self._sepc) if _cKDTree is not None else None

    def _emit_seams(self, seams, objects, access, method, reg_path, label, extra, tacks_fn, more=None):
        """Publish the weldable seams and their tacks and write welding_seams.json /
        welding_tacks.json (every candidate, negatives included; `more`: extra top-level keys)."""
        from admittance_control import seam_from_registration as sfr
        xyz, rgb, _ = sfr.seams_points_m(seams, weldable_only=True)
        header = self._make_header(self._static_frame, self.get_clock().now().to_msg())
        self._weld_pub.publish(make_xyzrgb_cloud(header, xyz, rgb))
        self._weld = xyz
        note = self._persist_weld(xyz)
        try:
            (self._save_dir / 'welding_seams.json').write_text(json.dumps({
                'method': method, 'registry': reg_path,
                'access': access, 'frame': self._static_frame, 'units': 'mm',
                'objects': [{'model': n, 'pose_static': T.tolist()} for n, T in objects],
                **(more or {}), 'seams': seams}, indent=1))
        except Exception as exc:  # noqa: BLE001 - persistence is best-effort
            note += f' (warning: could not write welding_seams.json: {exc})'
        summary = sfr.summarize(seams) + extra
        if bool(self.get_parameter('weld_tacks').value):
            tacks = tacks_fn()
            txyz, trgb, _ = sfr.tacks_points_m(tacks['tacks'])
            self._tack_pub.publish(make_xyzrgb_cloud(header, txyz, trgb))
            self._tack_label_pub.publish(self._tack_labels(tacks['tacks'], header))
            try:
                (self._save_dir / 'welding_tacks.json').write_text(json.dumps({
                    'method': method, 'frame': self._static_frame, 'units': 'mm',
                    **tacks}, indent=1))
            except Exception as exc:  # noqa: BLE001
                note += f' (warning: could not write welding_tacks.json: {exc})'
            summary += '; ' + sfr.summarize_tacks(tacks['tacks'])
        self.get_logger().info(f'{label}: {summary}. {note}')
        return True, f'{label}: {summary}'

    def _settle_cut_spins(self, parts, access, objects, registry) -> str:
        """A pipe standing on its cut (mitre, saddle) gets the spin that rests the cut on
        its base (`curved_seams.settle_cut_spins`): registration cannot see the cut and got
        E2 36 deg wrong (2026-10-15), which refused its seam. The settled pose is saved -
        assembly.json and the part's SEPC points - so reachability and marking (their
        collision boxes at the foot) use it too. Returns a note for the summary."""
        from admittance_control import curved_seams
        settled = curved_seams.settle_cut_spins(parts, access)
        if not settled:
            return ''
        counts = [int(o.get('n_points', 0)) for o in self._saved]
        starts = np.concatenate([[0], np.cumsum(counts)]).astype(int)
        notes = []
        for st in settled:
            i = st['part']
            name, T_old = objects[i]
            T_cad_prim = np.asarray(registry['parts'][Path(name).stem]['T_cad_prim'], float)
            T_mm = np.asarray(parts[i].T_world_part, float) @ np.linalg.inv(T_cad_prim)  # CAD -> world, mm
            T_new = T_mm.copy()
            T_new[:3, 3] /= 1000.0
            S = T_new @ np.linalg.inv(np.asarray(T_old, float))          # the turn, world, m
            self._saved[i]['pose_static'] = T_new.tolist()
            self._saved[i].setdefault('pose_stats', {})['spin_settled'] = {
                k: (float(v) if isinstance(v, (int, float, np.floating)) else v) for k, v in st.items()}
            objects[i] = (name, T_new)
            if self._sepc is not None and sum(counts) == len(self._sepc):
                sl = slice(starts[i], starts[i + 1])
                self._sepc[sl] = self._sepc[sl] @ S[:3, :3].T + S[:3, 3]
            notes.append(f"{name} turned {st['spin_deg']:+.1f} deg about its axis to rest its cut on "
                         f"{objects[st['base']][0]} (gap range {st['gap_range_before_mm']:.1f} -> "
                         f"{st['gap_range_after_mm']:.1f} mm)")
        if self._sepc is not None:
            self._sepc_tree = _cKDTree(self._sepc) if _cKDTree is not None else None
        persist = self._persist_sepc()
        msg = '; spin settled: ' + '; '.join(notes)
        self.get_logger().info(msg[2:] + ' ' + persist)
        return msg

    def _tack_labels(self, tacks, header):
        """One text marker per tack: "<seam>.<tack_no> (w<order+1>)" above the tack."""
        arr = MarkerArray()
        wipe = Marker(); wipe.header = header; wipe.ns = 'tack_labels'; wipe.action = Marker.DELETEALL
        wipe.id = 1_000_000                    # never the id of a label (RViz rejects duplicates)
        arr.markers.append(wipe)
        for t in tacks:
            mk = Marker()
            mk.header = header
            mk.ns = 'tack_labels'
            mk.id = int(t['id'])
            mk.type = Marker.TEXT_VIEW_FACING
            mk.action = Marker.ADD
            p = np.asarray(t['point_mm'], float) / 1000.0
            a = np.asarray(t['approach'] or [0.0, 0.0, 1.0], float)
            p = p + 0.012 * a                      # lift the label off the seam
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = map(float, p)
            mk.pose.orientation.w = 1.0
            mk.scale.z = 0.012
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 1.0, 1.0, 1.0
            mk.text = f"{t['seam_id']}.{t['tack_no']}(w{t['order'] + 1})"   # no space in an RViz text label: RViz draws one about a metre wide next to 3 cm letters (2026-12-02)
            arr.markers.append(mk)
        return arr

    def _welding_points_pca(self):
        """Radius-PCA seam detection on the SEPC (the pre-mode-A method, kept as fallback).

        The SEPC holds the CAD clouds of the assembled parts, separated by a
        physical gap. A radius (not kNN) PCA neighbourhood spans that gap, so
        surface variation spikes on both edges bounding it; thresholding keeps
        those. Each part's own outer border is a fold as well, so we additionally
        require an edge point to see a *different* object inside the same radius
        -- that condition is only true along the joint. A voxel grid coarser than
        the gap then averages the two parallel edge lines into one seam.
        """
        sepc = self._sepc_or_load()
        if sepc is None:
            return False, ('no static environment cloud; call ~/save_object at '
                           'least once (or point save_dir at a static_env.npy)')

        radius = float(self.get_parameter('weld_radius_m').value)
        thresh = float(self.get_parameter('weld_curvature_thresh').value)
        min_nb = int(self.get_parameter('weld_min_neighbors').value)
        voxel = float(self.get_parameter('weld_voxel_m').value)
        want_cross = bool(self.get_parameter('weld_require_cross_object').value)

        var = surface_variation(sepc, radius, min_nb)
        keep = var >= thresh
        if not keep.any():
            return False, (f'no points above curvature {thresh:g} (max was '
                           f'{var.max():.4f}); lower weld_curvature_thresh or '
                           f'raise weld_radius_m (now {radius * 1000:g}mm, must '
                           'exceed the gap)')

        n_edges = int(keep.sum())
        ids = self._sepc_object_ids() if want_cross else None
        if want_cross and ids is None:
            self.get_logger().warn(
                'weld_require_cross_object=true but the SEPC holds fewer than '
                'two objects (or assembly.json disagrees with static_env.npy); '
                'keeping every high-curvature point, which will include each '
                "part's outer borders, not just the joint.")
        elif ids is not None:
            keep &= self._cross_object_mask(sepc, ids, radius, keep)
            if not keep.any():
                return False, (f'{n_edges} high-curvature points, but none lie '
                               f'within {radius * 1000:g}mm of another object; '
                               'raise weld_radius_m or check the parts touch')

        # Voxel coarser than the gap: averages the two parallel edge lines into
        # a single line of points down the middle of the joint.
        seam, _ = voxel_downsample(sepc[keep], voxel)

        self._weld = seam
        self._publish_weld(seam)
        note = self._persist_weld(seam)
        self.get_logger().info(
            f'weld seam: {n_edges} edge pts (V>={thresh:g}, R={radius * 1000:g}mm) '
            f'-> {int(keep.sum())} on the joint -> {len(seam)} seam pts after '
            f'{voxel * 1000:g}mm voxel. {note}')
        return True, (f'{len(seam)} welding points from {n_edges} edge points '
                      f'(of {len(sepc)} SEPC points)')

    def _cross_object_mask(self, sepc, ids, radius, candidates):
        """True where a candidate point has a neighbour from another object within radius."""
        mask = np.zeros(len(sepc), dtype=bool)
        idx = np.flatnonzero(candidates)
        if _cKDTree is not None:
            tree = self._sepc_tree if self._sepc_tree is not None else _cKDTree(sepc)
            neighbor_ids = tree.query_ball_point(sepc[idx], radius, workers=-1)
        else:
            d2 = np.sum((sepc[idx][:, None, :] - sepc[None, :, :]) ** 2, axis=-1)
            neighbor_ids = [np.flatnonzero(row <= radius * radius) for row in d2]
        for i, nb in zip(idx, neighbor_ids):
            mask[i] = bool((ids[nb] != ids[i]).any())
        return mask

    def _publish_weld(self, seam):
        header = self._make_header(self._static_frame,
                                   self.get_clock().now().to_msg())
        red = np.tile(np.array([255, 20, 20], np.uint8), (len(seam), 1))
        self._weld_pub.publish(make_xyzrgb_cloud(header, seam, red))

    def _persist_weld(self, seam):
        try:
            self._save_dir.mkdir(parents=True, exist_ok=True)
            np.save(self._save_dir / 'welding_points.npy', seam)
            write_ply_points(self._save_dir / 'welding_points.ply', seam)
        except Exception as exc:  # noqa: BLE001 - persistence is best-effort
            return f'(warning: could not persist weld seam: {exc})'
        return f'wrote welding_points.ply/.npy to {self._save_dir}.'

    # ── Detection selection ──────────────────────────────────────────────
    def _load_detection(self):
        pem = json.loads((self._results_dir / 'detection_pem.json').read_text())
        ism = np.load(self._results_dir / 'detection_ism.npz')
        masks = ism['segmentation']  # (K,H,W)
        scores = [float(d.get('score', 0.0)) for d in pem]
        idx = int(np.argmax(scores)) if self._det_index < 0 else self._det_index
        det = pem[idx]
        R = np.array(det['R'], dtype=np.float64)
        t = np.array(det['t'], dtype=np.float64) / 1000.0  # mm -> m
        init = np.eye(4)
        init[:3, :3], init[:3, 3] = R, t
        return idx, det, init, masks[idx] > 0.5

    # ── Scene cloud (organized xyz + normals) ────────────────────────────
    def _scene_organized(self):
        if self._scene_from == 'depth_png':
            from PIL import Image
            cam = json.loads((self._transfer_dir / 'camera.json').read_text())
            K = np.array(cam['cam_K'], dtype=np.float64).reshape(3, 3)
            depth = np.array(Image.open(self._transfer_dir / 'depth.png'))
            depth_m = depth.astype(np.float64) * float(cam['depth_scale']) / 1000.0
            xyz = backproject_depth(depth_m, K)
            return xyz, estimate_normals_organized(xyz), self._camera_frame, None

        if self._latest_cloud is None:
            raise RuntimeError('no PointCloud2 received yet on the camera topic')
        msg = self._latest_cloud
        if msg.height <= 1:
            raise RuntimeError('cloud is not organized (height<=1); need the '
                               'depth_image_proc organized cloud for normals')
        arr = point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=False)
        xyz = arr.reshape(msg.height, msg.width, 3).astype(np.float64)
        return (xyz, estimate_normals_organized(xyz),
                msg.header.frame_id or self._camera_frame, msg.header.stamp)

    # ── One refinement ───────────────────────────────────────────────────
    def _run_once(self):
        idx, det, init, mask = self._load_detection()
        # Match the CAD to whatever the server classified this frame as, before
        # ICP (and the tracker it seeds) touch self._model.
        self._load_model(str(det.get('obj_name') or ''))
        xyz, normals, frame_id, stamp = self._scene_organized()

        if mask.shape != xyz.shape[:2]:
            return False, (f'mask {mask.shape} does not match cloud '
                           f'{xyz.shape[:2]}; scene and FoundationPose frame differ')

        valid = mask & np.isfinite(xyz).all(2) & np.isfinite(normals).all(2)
        scene = xyz[valid]
        scene_n = normals[valid]
        if len(scene) < 10:
            return False, f'segmented scene has too few points ({len(scene)})'

        # Subtract already-assembled objects (only meaningful for the live cloud,
        # whose frame_id + stamp match the current TF; the stored depth_png frame
        # may predate arm motion, so skip it there).
        if self._scene_from == 'pointcloud':
            keep = self._static_keep_mask(scene, frame_id, stamp)
            if keep is not None:
                scene, scene_n = scene[keep], scene_n[keep]
                if len(scene) < 10:
                    return False, (f'only {len(scene)} points left after '
                                   'background subtraction')

        scene, scene_n = voxel_downsample(scene, self._voxel, scene_n)
        if len(scene) > self._max_target:  # cap for brute-force NN speed
            sel = self._rng.choice(len(scene), self._max_target, replace=False)
            scene, scene_n = scene[sel], scene_n[sel]

        T, info = icp_point_to_plane(
            self._model, scene, scene_n, init=init,
            max_corr_dist=self._max_corr, max_iter=self._max_iter,
            anderson_depth=self._anderson, robust=self._robust,
            source_normals=self._model_n, normal_gate_deg=self._normal_gate())

        self._current_pose = T                  # seed the tracker (Phase 2)
        self._pose_window.clear()
        self._pose_window.append(T.copy())
        self._publish(frame_id, scene, T)
        self._log_metrics(idx, det, init, T, info, len(scene))
        return True, (f'det #{idx} refined: fitness={info["fitness"]:.3f} '
                      f'rmse={info["inlier_rmse"]:.4f}m corr={info["correspondences"]}')

    # ── Live raw cloud (organized xyz only; tracking uses the latest cloud) ─
    def _live_xyz(self):
        """Organized (H,W,3) cloud in its native dtype, plus frame and stamp.

        Deliberately *not* cast to float64 here: the ROI crop below slices this
        down to the crop box's pixel rectangle first, and casting the ~0.3 Mpx
        full frame only to throw away 80-95% of it is wasted bandwidth.
        """
        if self._latest_cloud is None:
            raise RuntimeError('no PointCloud2 received yet on the camera topic')
        msg = self._latest_cloud
        if msg.height <= 1:
            raise RuntimeError('cloud is not organized (height<=1)')
        arr = point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=False)
        xyz = arr.reshape(msg.height, msg.width, 3)
        frame = msg.header.frame_id or self._camera_frame
        return xyz, frame, msg.header.stamp

    # ── Pinhole K of the live cloud (recovered from the cloud itself) ──────
    def _pinhole_for(self, xyz):
        """Cached K for ``xyz``'s image size, or None if it isn't a projection.

        Read off the organized cloud rather than a CameraInfo subscription, so
        it can never disagree with the cloud actually being processed and needs
        no extra topic wiring. Only *successful* fits are cached, so a frame that
        arrives too empty to fit doesn't poison the cache for the whole session.
        """
        if not self._roi_crop:
            return None
        shape = xyz.shape[:2]
        if self._pinhole_shape == shape:
            return self._pinhole_K
        K = infer_pinhole_from_organized(xyz)
        if K is None:
            self.get_logger().warn(
                'could not recover the camera intrinsics from the organized '
                'cloud; cropping the full frame this tick (slower). Set '
                'roi_crop=false to silence this.', throttle_duration_sec=10.0)
            return None
        self._pinhole_K, self._pinhole_shape = K, shape
        self.get_logger().info(
            f'ROI crop enabled: recovered K from the {shape[1]}x{shape[0]} cloud '
            f'(fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} '
            f'cx={K[0, 2]:.1f} cy={K[1, 2]:.1f})')
        return self._pinhole_K

    # ── CropBox the live cloud around current_pose (the "macro-filter") ────
    def _crop_live_scene(self):
        """Return (scene_pts, scene_normals_or_None, frame_id, (lo, hi)).

        The crop box is a bounded 3-D region, so the camera sees it inside a
        bounded *rectangle*. That rectangle is computed first and the organized
        cloud is sliced to it, so the expensive per-point work (float64 cast,
        finiteness test, oriented-box test, and on the NumPy path the normals)
        only ever touches pixels that could possibly be inside the box. This is
        exact -- the surviving point set is identical to scanning the whole frame
        -- and it is the front-end speedup (38 ms -> 5 ms on a 640x480 cloud).
        When the box straddles the image plane or K is unavailable the ROI is
        None and the full-frame path runs unchanged.

        Open3D path: crop the raw cloud (normals computed later on the small
        cropped set). NumPy path: compute organized normals up-front, then crop
        both points and normals together. In both paths the cropped set then
        goes through Model-Based Background Subtraction (removing points that
        belong to already-assembled objects) before it is returned.
        """
        lo = self._model_lo - self._crop_margin
        hi = self._model_hi + self._crop_margin
        xyz, frame_id, stamp = self._live_xyz()

        K = self._pinhole_for(xyz)
        roi = (box_image_roi(xyz.shape[:2], self._current_pose, lo, hi, K,
                             pad=self._roi_pad) if K is not None else None)
        if roi is not None:
            v0, v1, u0, u1 = roi
            if not self._use_o3d:
                # estimate_normals_organized needs one pixel of context on each
                # side (it central-differences and NaNs the border), so widen the
                # slice by one before cutting it out of the frame.
                v0, v1 = max(v0 - 1, 0), min(v1 + 1, xyz.shape[0])
                u0, u1 = max(u0 - 1, 0), min(u1 + 1, xyz.shape[1])
            xyz = xyz[v0:v1, u0:u1]
        xyz = np.ascontiguousarray(xyz, dtype=np.float64)

        if self._use_o3d:
            pts = xyz[np.isfinite(xyz).all(2)]
            inside = crop_box_mask(pts, self._current_pose, lo, hi)
            pts = pts[inside]
            keep = self._static_keep_mask(pts, frame_id, stamp)
            if keep is not None:
                pts = pts[keep]
            return pts, None, frame_id, (lo, hi)

        normals = estimate_normals_organized(xyz)
        finite = np.isfinite(xyz).all(2) & np.isfinite(normals).all(2)
        pts, nrm = xyz[finite], normals[finite]
        inside = crop_box_mask(pts, self._current_pose, lo, hi)
        pts, nrm = pts[inside], nrm[inside]
        keep = self._static_keep_mask(pts, frame_id, stamp)
        if keep is not None:
            pts, nrm = pts[keep], nrm[keep]
        return pts, nrm, frame_id, (lo, hi)

    # ── Voxel downsample + normals of the cropped scene (Open3D fast path) ─
    def _prep_scene_o3d(self, scene_pts):
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(scene_pts))
        if self._voxel > 0:
            pc = pc.voxel_down_sample(self._voxel)
        radius = max(self._voxel * 3.0, 0.01)
        pc.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=radius, max_nn=30))
        # optical-frame origin = camera centre; point-to-plane is sign-agnostic
        # but a consistent orientation keeps the normals tidy for viz/debug.
        pc.orient_normals_towards_camera_location(np.zeros(3))
        return np.asarray(pc.points), np.asarray(pc.normals)

    # ── Tracking loop tick (Phase 2) ─────────────────────────────────────
    def _on_track_tick(self):
        # Held for the whole tick: the services run on another thread now and
        # mutate the same pose/SEPC state. The cloud subscription is in its own
        # group and never waits on this.
        with self._state_lock:
            self._track_tick_locked()

    def _track_tick_locked(self):
        if self._source == 'fp':
            return                              # FoundationPose follows the part
        if not self._tracking or self._current_pose is None:
            return
        try:
            scene, scene_n, frame_id, (lo, hi) = self._crop_live_scene()
        except RuntimeError:
            return                              # no live cloud yet; wait

        # Keep the box visible (and its object frame fresh) every tick.
        self._send_object_tf(frame_id, self._current_pose)
        self._publish_cropbox(lo, hi)

        if len(scene) < self._min_scene:
            self.get_logger().warn(
                f'only {len(scene)} pts in crop box; object may have escaped -- '
                're-run FoundationPose + ~/run_icp to re-seed', throttle_duration_sec=2.0)
            return

        # Downsample + normals of the cropped set only (crop-first = the speedup).
        if self._use_o3d:
            scene, scene_n = self._prep_scene_o3d(scene)
        else:
            scene, scene_n = voxel_downsample(scene, self._voxel, scene_n)
        if len(scene) > self._max_target:
            sel = self._rng.choice(len(scene), self._max_target, replace=False)
            scene, scene_n = scene[sel], scene_n[sel]
        if len(scene) < 6:
            self.get_logger().warn(
                f'too few points after downsample ({len(scene)})',
                throttle_duration_sec=2.0)
            return

        # Build the NN structure once and share it between the noise-floor
        # measurement and every ICP iteration (~43 queries hit this same target).
        index = NNIndex(scene)
        T, info = icp_point_to_plane(
            self._model, scene, scene_n, init=self._current_pose,
            max_corr_dist=self._max_corr, max_iter=self._max_iter,
            anderson_depth=self._anderson, robust=self._robust,
            noise_floor=self._noise_floor_for(scene, scene_n, index),
            index=index, source_normals=self._model_n,
            normal_gate_deg=self._normal_gate())

        if info['fitness'] < self._lost_fitness:
            self._tracking = False
            self.get_logger().warn(
                f'tracking lost (fitness {info["fitness"]:.3f} < '
                f'{self._lost_fitness}); paused. Re-run FoundationPose + ~/run_icp.')
            return

        self._current_pose = T
        self._pose_window.append(T.copy())
        self._publish(frame_id, scene, T)
        self.get_logger().info(
            f'track: fitness={info["fitness"]:.3f} rmse={info["inlier_rmse"]:.4f}m '
            f'iters={info["iterations"]} scene={len(scene)}',
            throttle_duration_sec=1.0)

    def _normal_gate(self):
        """The ICP normal gate in degrees, or None when it is switched off."""
        deg = float(self.get_parameter('normal_gate_deg').value)
        return deg if deg > 0 else None

    # ── Welsch noise floor (a camera property, so cached across ticks) ────
    def _noise_floor_for(self, scene, scene_n, index):
        """The cached Welsch nu floor, re-measured every ``noise_floor_refresh``.

        ``welsch_nu_end`` measures the local surface thickness of the scene --
        i.e. the depth sensor's own noise. That does not change as the object
        moves, but re-deriving it costs ~2.5 ms of a tracking tick, so it is
        measured once and refreshed only occasionally (and whenever the tracker
        is re-seeded, which is where the scene really can change).
        """
        if self._noise_refresh > 0 and self._noise_floor is not None:
            self._noise_age += 1
            if self._noise_age < self._noise_refresh:
                return self._noise_floor
        if scene_n is None or len(scene) < 2:
            return self._noise_floor
        self._noise_floor = welsch_nu_end(scene, scene_n, index=index)
        self._noise_age = 0
        return self._noise_floor

    # ── Publish clouds + pose + TF ───────────────────────────────────────
    def _publish(self, frame_id, scene, T):
        stamp = self.get_clock().now().to_msg()
        header = self._make_header(frame_id, stamp)

        white = np.full((len(scene), 3), 220, dtype=np.uint8)
        self._scene_pub.publish(make_xyzrgb_cloud(header, scene, white))

        model_cam = self._model @ T[:3, :3].T + T[:3, 3]
        green = np.tile(np.array([30, 220, 60], np.uint8), (len(model_cam), 1))
        self._model_pub.publish(make_xyzrgb_cloud(header, model_cam, green))

        qx, qy, qz, qw = rotmat_to_quat(T[:3, :3])
        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = \
            float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self._pose_pub.publish(pose)

        self._send_object_tf(frame_id, T, stamp)

    # ── TF: <camera_frame> -> <object_frame> = refined model->camera pose ──
    def _send_object_tf(self, frame_id, T, stamp=None):
        stamp = stamp or self.get_clock().now().to_msg()
        qx, qy, qz, qw = rotmat_to_quat(T[:3, :3])
        tf = TransformStamped()
        tf.header = self._make_header(frame_id, stamp)
        tf.child_frame_id = self._object_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = \
            float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self._tf.sendTransform(tf)

    # ── Dynamic CropBox wireframe (drawn in the object frame; follows TF) ──
    def _publish_cropbox(self, lo, hi):
        # 8 corners of the AABB [lo, hi], expressed in the object frame.
        corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                            for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        # 12 edges as index pairs into the corner list (bit-flip neighbours).
        edges = [(i, i ^ b) for i in range(8) for b in (1, 2, 4) if i < (i ^ b)]

        mk = Marker()
        mk.header.frame_id = self._object_frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns = 'icp_crop_box'
        mk.id = 0
        mk.type = Marker.LINE_LIST
        mk.action = Marker.ADD
        mk.scale.x = 0.002  # line width (m)
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.55, 0.0, 0.9
        mk.pose.orientation.w = 1.0
        for a, b in edges:
            for c in (corners[a], corners[b]):
                mk.points.append(Point(x=float(c[0]), y=float(c[1]), z=float(c[2])))
        self._box_pub.publish(mk)

    def _delete_cropbox(self):
        mk = Marker()
        mk.header.frame_id = self._object_frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns = 'icp_crop_box'
        mk.id = 0
        mk.action = Marker.DELETE
        self._box_pub.publish(mk)

    # ── TF + Model-Based Background Subtraction (assembly) ────────────────
    def _lookup_tf(self, target, source, stamp=None):
        """4x4 mapping points in ``source`` frame into ``target`` frame, or None.

        Tries the cloud's own stamp first (correct for the eye-in-hand camera at
        capture time), then falls back to the latest available transform.
        """
        from rclpy.time import Time
        whens = ([Time.from_msg(stamp)] if stamp is not None else []) + [Time()]
        for when in whens:
            try:
                tf = self._tf_buffer.lookup_transform(target, source, when)
            except TransformException:
                continue
            r = tf.transform.rotation
            t = tf.transform.translation
            T = np.eye(4)
            T[:3, :3] = quat_to_rotmat([r.x, r.y, r.z, r.w])
            T[:3, 3] = [t.x, t.y, t.z]
            return T
        return None

    def _load_ground_plane(self, path: str):
        """(unit normal pointing up, a point on the plane) from table_plane.json, or None."""
        if not path:
            return None
        try:
            d = json.loads(Path(path).expanduser().read_text())
            pl = d['plane']
            nrm = np.asarray(pl['normal'], dtype=np.float64)
            nrm = nrm / np.linalg.norm(nrm)
            p0 = np.asarray(pl['centroid_m'], dtype=np.float64).copy()
            p0[2] = float(pl['z_at_centroid_m'])
            self.get_logger().info(
                f"ground cut: PLANE from {path} (z {p0[2] * 1000:.1f} mm at "
                f"({p0[0]:.3f}, {p0[1]:.3f}), tilt {pl.get('tilt_deg', 0.0):.2f} deg, "
                f"RMSE {pl.get('rmse_mm', 0.0):.2f} mm); keeping points > "
                f"{self._ground_offset * 1000:.1f} mm above it")
            return nrm, p0
        except Exception as exc:  # noqa: BLE001 - fall back to the flat cut, loudly
            self.get_logger().warn(f'ground_plane_file {path!r} unusable ({exc}); '
                                   f'using the flat ground_z_m cut')
            return None

    def _static_keep_mask(self, pts_cam, frame_id, stamp):
        """Boolean 'keep' mask built in the static frame: ground cut + SEPC sub.

        Both filters need the points in ``static_frame``, so the (small) cropped
        live cloud is transformed there once via TF, then:
          * ground removal -- drop anything less than ``ground_plane_offset_m`` above
            the measured table plane (``ground_plane_file``), or at/below the flat
            ``ground_z_m`` when no plane is given;
          * background subtraction -- drop points within ``bg_dist`` of the SEPC
            (an already-assembled object), so ICP never sees the previous part.
        Returns None when neither filter is active or TF is unavailable (caller
        then keeps every point).
        """
        want_ground = self._ground_removal
        want_sepc = self._bg_subtract and self._sepc is not None
        if (not (want_ground or want_sepc)) or len(pts_cam) == 0:
            return None
        T = self._lookup_tf(self._static_frame, frame_id, stamp)
        if T is None:
            self.get_logger().warn(
                f'static filter: TF {self._static_frame}<-{frame_id} unavailable; '
                'keeping all points this frame', throttle_duration_sec=2.0)
            return None
        pts_static = pts_cam @ T[:3, :3].T + T[:3, 3]
        keep = np.ones(len(pts_cam), dtype=bool)
        if want_ground:
            if self._ground_plane is not None:                # the measured table plane
                nrm, p0 = self._ground_plane
                keep &= (pts_static - p0) @ nrm > self._ground_offset
            else:
                keep &= pts_static[:, 2] > self._ground_z    # delete the floor (flat)
        if want_sepc:
            if self._sepc_tree is not None:
                dist, _ = self._sepc_tree.query(pts_static, workers=-1)
            else:                               # no scipy: brute-force fallback
                _, dist = nearest_neighbor(pts_static, self._sepc)
            keep &= dist > self._bg_dist
        return keep

    # ── tracking_source=fp: FoundationPose's tracker follows the part ─────
    def _on_fp_detection(self, msg: Detection3DArray) -> None:
        """A registration from the bridge: the tracker seeds itself from it, so from now
        on its poses are of THIS part (resume after a save, drop the old window)."""
        if not msg.detections or not msg.detections[0].results:
            return
        name = msg.detections[0].results[0].hypothesis.class_id or None
        with self._state_lock:
            if self._fp_paused:
                self.get_logger().info(f'new registration ({name}): following the '
                                       'FoundationPose tracker again')
            self._fp_paused = False
            self._fp_window.clear()
            self._fp_last = None
            if name:
                self._fp_object = name

    def _on_fp_status(self, msg: String) -> None:
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        self._fp_state = st.get('state')
        if st.get('object'):
            self._fp_object = st['object']

    def _on_fp_pose(self, msg: PoseStamped) -> None:
        """Every tracked frame: the pose into static_frame with TF at the IMAGE stamp."""
        q, t = msg.pose.orientation, msg.pose.position
        T = np.eye(4)
        T[:3, :3] = quat_to_rotmat([q.x, q.y, q.z, q.w])
        T[:3, 3] = [t.x, t.y, t.z]
        frame_id = msg.header.frame_id or self._camera_frame
        T_sc = self._lookup_tf(self._static_frame, frame_id, msg.header.stamp)
        if T_sc is None:
            self.get_logger().warn(f'FoundationPose pose: TF {self._static_frame}<-{frame_id} '
                                   'unavailable; pose dropped', throttle_duration_sec=2.0)
            return
        with self._state_lock:
            if self._fp_paused:
                return
            if self._fp_object:
                try:
                    self._load_model(self._fp_object)     # no-op unless the part changed
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f'FoundationPose pose: no CAD for '
                                           f'{self._fp_object!r} ({exc})', throttle_duration_sec=5.0)
                    return
            self._current_pose = T
            self._tracking = True
            self._fp_last = (time.monotonic(), frame_id, msg.header.stamp)
            self._fp_window.append(T_sc @ T)
            hz = float(self.get_parameter('fp_display_hz').value)
            if hz > 0 and time.monotonic() - self._fp_shown >= 1.0 / hz:
                self._fp_shown = time.monotonic()
                self._publish_tracked(frame_id, T, msg.header.stamp)

    def _publish_tracked(self, frame_id, T, stamp):
        """The tracked part in RViz as during ICP tracking: the green model cloud,
        refined_pose and TF <object_frame>, all at the IMAGE stamp, so RViz places them
        where the moving camera was. (No white scene crop: FoundationPose does not crop.)"""
        header = self._make_header(frame_id, stamp)
        model_cam = self._model @ T[:3, :3].T + T[:3, 3]
        green = np.tile(np.array([30, 220, 60], np.uint8), (len(model_cam), 1))
        self._model_pub.publish(make_xyzrgb_cloud(header, model_cam, green))
        qx, qy, qz, qw = rotmat_to_quat(T[:3, :3])
        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = \
            float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self._pose_pub.publish(pose)
        self._send_object_tf(frame_id, T, stamp)

    def _fp_pose_for_save(self, min_n: int):
        """(T_static_obj, pose_stats) from the tracker's recent poses, or a reason."""
        from admittance_control.pose_stats import robust_pose_mean, stationary_tail
        if self._fp_last is None or not self._fp_window:
            return ('no pose from the FoundationPose tracker yet (tracking_source=fp): is '
                    f'fp_tracker_node tracking? state={self._fp_state}, see /perception/fp/status')
        age = time.monotonic() - self._fp_last[0]
        max_age = float(self.get_parameter('fp_max_pose_age_s').value)
        if self._fp_paused:
            self.get_logger().info(f'save_object: tracking was stopped {age:.1f} s ago; saving '
                                   'from the frames before the stop')
        elif age > max_age:
            return (f'the FoundationPose tracker sent its last pose {age:.1f} s ago '
                    f'(> fp_max_pose_age_s={max_age:g}; state={self._fp_state}): the part is '
                    'lost or the tracker stopped. Re-register it, then save.')
        tail = stationary_tail(list(self._fp_window))
        if len(tail) >= min_n:
            T, stats = robust_pose_mean(tail)
            stats['window'] = int(len(self._fp_window))
            stats['source'] = 'foundationpose'
            self.get_logger().info(
                f"save_object: pose = robust mean of {stats['n_used']}/{stats['n']} "
                f"FoundationPose frames at rest (window {len(self._fp_window)}); spread std "
                f"{np.round(stats['std_mm'], 1)} mm, {stats['std_deg']:.2f} deg "
                f"(range {np.round(stats['range_mm'], 1)} mm, max {stats['max_deg']:.1f} deg)")
            return T, stats
        self.get_logger().warn(
            f'save_object: only {len(tail)} FoundationPose frame(s) at rest (window '
            f'{len(self._fp_window)}, save_pose_min={min_n}); saving the last pose unaveraged. '
            'Hold still a moment, then save.')
        return self._fp_window[-1].copy(), None

    def _registry_path(self) -> str:
        reg_path = str(self.get_parameter('weldgen_registry').value)
        if not reg_path:
            model_dir = str(self.get_parameter('model_dir').value) or \
                str(Path(str(self.get_parameter('model_path').value)).expanduser().parent)
            reg_path = str(Path(model_dir).expanduser() / 'weldgen_objects.json')
        return reg_path

    def _symmetry_axis(self):
        """The current part's full-symmetry axis (CAD frame) from the registry, or None
        (no entry, no registry, or not an uncut tube)."""
        from admittance_control.weldgen_registry import load_registry, symmetry_axis
        try:
            reg = load_registry(self._registry_path())
        except (OSError, ValueError):
            return None
        return symmetry_axis(reg.get('parts', {}).get(Path(self._model_name).stem))

    def _fp_icp_refine(self, T_static_fp: np.ndarray):
        """One-shot ICP at save: (T_static, info). Runs ICP from the averaged tracker pose
        on `fp_save_icp_frames` fresh live clouds (each through the tracker's own crop,
        ground cut, background subtraction and normal gate), averages the results in
        static_frame, and returns them only if enough fit and the correction from the
        tracker pose stays within the limits. The arm is at rest while a part is saved,
        so every cloud sees the same scene."""
        from admittance_control.pose_stats import (remove_twist, robust_pose_mean,
                                                   rotation_angle_deg)
        n_want = max(1, int(self.get_parameter('fp_save_icp_frames').value))
        min_fit = float(self.get_parameter('fp_save_icp_min_fitness').value)
        max_mm = float(self.get_parameter('fp_save_icp_max_mm').value)
        max_deg = float(self.get_parameter('fp_save_icp_max_deg').value)
        results, fits, rmses, low_fit = [], [], [], 0
        seen = None
        saved_pose = self._current_pose
        deadline = time.monotonic() + 0.4 * n_want + 1.5
        try:
            while len(results) < n_want and time.monotonic() < deadline:
                msg = self._latest_cloud
                key = None if msg is None else (msg.header.stamp.sec, msg.header.stamp.nanosec)
                if msg is None or key == seen:
                    time.sleep(0.02)                 # wait for a fresh cloud
                    continue
                seen = key
                frame_id = msg.header.frame_id or self._camera_frame
                T_sc = self._lookup_tf(self._static_frame, frame_id, msg.header.stamp)
                if T_sc is None:
                    continue
                self._current_pose = np.linalg.inv(T_sc) @ T_static_fp   # crop around it
                try:
                    scene, scene_n, _, _ = self._crop_live_scene()
                except RuntimeError:
                    continue
                if self._use_o3d:
                    scene, scene_n = self._prep_scene_o3d(scene) if len(scene) else (scene, scene_n)
                else:
                    scene, scene_n = voxel_downsample(scene, self._voxel, scene_n)
                if len(scene) < max(10, self._min_scene // 5):
                    continue
                if len(scene) > self._max_target:
                    sel = self._rng.choice(len(scene), self._max_target, replace=False)
                    scene, scene_n = scene[sel], scene_n[sel]
                index = NNIndex(scene)
                T, info = icp_point_to_plane(
                    self._model, scene, scene_n, init=self._current_pose,
                    max_corr_dist=self._max_corr, max_iter=self._max_iter,
                    anderson_depth=self._anderson, robust=self._robust,
                    noise_floor=self._noise_floor_for(scene, scene_n, index),
                    index=index, source_normals=self._model_n,
                    normal_gate_deg=self._normal_gate())
                if info['fitness'] < min_fit:
                    low_fit += 1
                    continue
                results.append(T_sc @ T)
                fits.append(float(info['fitness']))
                rmses.append(float(info['inlier_rmse']))
        finally:
            self._current_pose = saved_pose
        if not results:
            reason = (f'no live cloud gave an ICP fit >= {min_fit:g} ({low_fit} below)'
                      if low_fit else 'no fresh live cloud / TF within the time limit')
            self.get_logger().warn(f'save_object: ICP refinement skipped ({reason}); saving '
                                   'the FoundationPose pose')
            return T_static_fp, {'applied': False, 'reason': reason}
        T_icp = results[0] if len(results) == 1 else robust_pose_mean(results)[0]
        d_mm = float(np.linalg.norm(T_icp[:3, 3] - T_static_fp[:3, 3]) * 1000.0)
        d_deg = float(rotation_angle_deg(T_icp[:3, :3], T_static_fp[:3, :3]))
        info = {'frames': len(results), 'fitness': float(np.mean(fits)),
                'rmse_mm': float(np.mean(rmses) * 1000.0),
                'correction_mm': round(d_mm, 2), 'correction_deg': round(d_deg, 2)}
        axis = self._symmetry_axis()
        if axis is not None:
            # a pipe with flat ends: its spin about its own axis is arbitrary (R2: ICP
            # "corrected" 30.8 deg of it, 2026-10-09) - keep the tracker's spin, gate
            # and apply only the tilt of the axis
            R_keep, swing, twist = remove_twist(T_static_fp[:3, :3], T_icp[:3, :3], axis)
            T_icp = T_icp.copy()
            T_icp[:3, :3] = R_keep
            d_deg = swing
            info.update(correction_deg=round(swing, 2), spin_ignored_deg=round(twist, 2))
        if d_mm > max_mm or d_deg > max_deg:
            info.update(applied=False, reason=f'correction {d_mm:.1f} mm / {d_deg:.1f} deg beyond '
                                              f'{max_mm:g} mm / {max_deg:g} deg')
            self.get_logger().warn(f"save_object: ICP refinement NOT applied: {info['reason']}; "
                                   'saving the FoundationPose pose')
            return T_static_fp, info
        info['applied'] = True
        self.get_logger().info(
            f"save_object: ICP refined the FoundationPose pose on {len(results)} cloud(s): "
            f"{d_mm:.1f} mm / {d_deg:.2f} deg, fitness {info['fitness']:.2f}, "
            f"rmse {info['rmse_mm']:.2f} mm"
            + (f" (spin about the pipe axis {info['spin_ignored_deg']:.1f} deg ignored)"
               if 'spin_ignored_deg' in info else ''))
        return T_icp, info

    def _fp_freeze(self) -> None:
        """A deliberate stop (~/stop_tracking): stop following and free the tracker, but
        KEEP the frames collected so far, like ICP tracking, whose stop only froze the
        pose. save_object then uses them; start_tracking resumes."""
        self._fp_paused = True
        if self._fp_stop_cli.service_is_ready():
            self._fp_stop_cli.call_async(Trigger.Request())

    def _fp_pause_and_stop(self) -> None:
        """Stop following: ignore the tracker's poses until the next registration, and
        free its GPU loop (fp_tracker ~/stop)."""
        self._fp_paused = True
        self._fp_window.clear()
        self._fp_last = None
        if self._fp_stop_cli.service_is_ready():
            self._fp_stop_cli.call_async(Trigger.Request())

    def _save_object(self):
        """Bake the current object's CAD into the SEPC; clear tracking state."""
        frame_id = self._camera_frame
        stamp = None
        if self._latest_cloud is not None:
            frame_id = self._latest_cloud.header.frame_id or self._camera_frame
            stamp = self._latest_cloud.header.stamp
        T_sc = self._lookup_tf(self._static_frame, frame_id, stamp)
        if T_sc is None:
            return False, (f'TF {self._static_frame}<-{frame_id} unavailable; '
                           'cannot place the object in the static frame')

        # CAD model at its refined pose: model -> camera -> static_frame. The pose is
        # the robust mean of the tracking window, not the last tick (see the
        # save_pose_window parameter); its spread is recorded next to it.
        from admittance_control.pose_stats import robust_pose_mean, stationary_tail
        min_n = int(self.get_parameter('save_pose_min').value)
        pose_stats = None
        if self._source == 'fp':
            got = self._fp_pose_for_save(min_n)
            if isinstance(got, str):
                return False, got
            T_static_obj, pose_stats = got
            if bool(self.get_parameter('fp_save_icp').value):
                T_tracker = T_static_obj.copy()
                T_static_obj, icp_info = self._fp_icp_refine(T_static_obj)
                # the tracker's pose before ICP, kept so a bench can tell whether the save
                # ICP helped (2026-10-14: C1 moved 13.1 mm at rmse 3.6 mm, and the pen's
                # contacts put the real part ~5.5 mm off - from which pose was unknowable)
                icp_info['pose_static_tracker'] = T_tracker.tolist()
                pose_stats = dict(pose_stats or {}, icp_refine=icp_info)
            T = np.linalg.inv(T_sc) @ T_static_obj     # so pose_static below == T_static_obj
            tail = None
        else:
            # the part may have been moved by hand since it was registered: average only
            # the ticks since it came to rest
            tail = stationary_tail(list(self._pose_window))
        if tail is None:
            pass
        elif len(tail) >= min_n:
            T, pose_stats = robust_pose_mean(tail)
            pose_stats['window'] = int(len(self._pose_window))
            self.get_logger().info(
                f"save_object: pose = robust mean of {pose_stats['n_used']}/{pose_stats['n']} "
                f"ticks at rest (window {len(self._pose_window)}); spread std "
                f"{np.round(pose_stats['std_mm'], 1)} mm, {pose_stats['std_deg']:.2f} deg "
                f"(range {np.round(pose_stats['range_mm'], 1)} mm, max {pose_stats['max_deg']:.1f} deg)")
        else:
            T = self._current_pose
            self.get_logger().warn(
                f'save_object: only {len(tail)} tick(s) at rest (window {len(self._pose_window)}, '
                f'save_pose_min={min_n}) - the part was moving or tracking just started; saving '
                f'the last pose unaveraged. Hold still a few seconds, then save.')
        model_cam = self._model @ T[:3, :3].T + T[:3, 3]
        model_static = model_cam @ T_sc[:3, :3].T + T_sc[:3, 3]
        pose_static = T_sc @ T                  # final model->static 6D pose

        self._sepc = (model_static if self._sepc is None
                      else np.vstack([self._sepc, model_static]))
        self._sepc_tree = _cKDTree(self._sepc) if _cKDTree is not None else None
        self._saved.append({'model': self._model_name,
                            'n_points': int(len(model_static)),
                            'pose_static': pose_static.tolist(),
                            'pose_stats': pose_stats,
                            # the camera where the part was seen (static <- camera at the save):
                            # lets any later analysis recompute the registration under a
                            # different extrinsic or kinematics model
                            'T_static_camera': T_sc.tolist()})

        self._publish_sepc()
        note = self._persist_sepc()

        self._tracking = False                  # ready for the next object
        self._current_pose = None
        self._pose_window.clear()
        if self._source == 'fp':
            self._fp_pause_and_stop()           # until the next part is registered
        # The part now lives in the SEPC (static frame). The green model cloud and
        # the scene crop were latched in the CAMERA frame at their last stamp: with
        # the eye-in-hand camera moving on, RViz keeps re-placing that old cloud with
        # the current TF and it drifts through the assembly - a leftover box that
        # looks like a wrong pose. Clear them, and the crop box drawn in the now
        # frozen object frame, exactly as reset_environment clears the SEPC topics.
        self._publish_empty_cloud(self._model_pub)
        self._publish_empty_cloud(self._scene_pub)
        self._delete_cropbox()
        n = len(self._saved)
        self.get_logger().info(
            f'saved object #{n} ({self._model_name}) into SEPC: '
            f'+{len(model_static)} pts -> {len(self._sepc)} total. {note} '
            'Tracking cleared; trigger the next object and ~/run_icp -- its CAD is '
            'selected from the classifier automatically.')
        spread = ('' if not pose_stats or 'n_used' not in pose_stats else
                  f" pose = mean of {pose_stats['n_used']}/{pose_stats['n']} ticks, std "
                  f"{np.round(pose_stats['std_mm'], 1)} mm / {pose_stats['std_deg']:.2f} deg;")
        icp = (pose_stats or {}).get('icp_refine')
        if icp:
            spread += (f" ICP-refined at save: {icp['correction_mm']} mm / {icp['correction_deg']} deg "
                       f"on {icp['frames']} cloud(s);" if icp.get('applied') else
                       f" ICP refinement not applied ({icp.get('reason')});")
        return True, (f'object #{n} ({self._model_name}) saved into SEPC;{spread} '
                      f'({len(self._sepc)} pts total); tracking cleared')

    def _publish_sepc(self):
        if self._sepc is None:
            return
        header = self._make_header(self._static_frame,
                                   self.get_clock().now().to_msg())
        colors = np.tile(np.array([230, 120, 20], np.uint8),  # orange = frozen
                         (len(self._sepc), 1))
        self._sepc_pub.publish(make_xyzrgb_cloud(header, self._sepc, colors))

    def _persist_sepc(self):
        """Write the SEPC (.ply + .npy) and the assembly manifest (.json)."""
        try:
            self._save_dir.mkdir(parents=True, exist_ok=True)
            np.save(self._save_dir / 'static_env.npy', self._sepc)
            write_ply_points(self._save_dir / 'static_env.ply', self._sepc)
            (self._save_dir / 'assembly.json').write_text(json.dumps(
                {'static_frame': self._static_frame, 'objects': self._saved},
                indent=2))
        except Exception as exc:  # noqa: BLE001 - persistence is best-effort
            return f'(warning: could not persist SEPC: {exc})'
        return f'wrote static_env.ply/.npy + assembly.json to {self._save_dir}.'

    def _make_header(self, frame_id, stamp):
        from std_msgs.msg import Header
        h = Header()
        h.stamp = stamp
        h.frame_id = frame_id
        return h

    def _log_metrics(self, idx, det, init, T, info, n_scene):
        dt = float(np.linalg.norm(T[:3, 3] - init[:3, 3]))
        dR = T[:3, :3] @ init[:3, :3].T
        ang = float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))))
        self.get_logger().info(
            '── ICP point-to-plane ─────────────────────────────\n'
            f'  detection #{idx}  category={det.get("category_id")}  '
            f'score={float(det.get("score", 0.0)):.3f}\n'
            f'  scene points (after voxel/cap): {n_scene}\n'
            f'  iterations: {info["iterations"]}  converged: {info["converged"]}\n'
            f'  fitness: {info["fitness"]:.3f}   inlier_rmse: {info["inlier_rmse"]:.4f} m\n'
            f'  correspondences: {info["correspondences"]}\n'
            f'  refinement delta: translation {dt * 1000:.1f} mm  rotation {ang:.2f} deg\n'
            f'  refined t (m): [{T[0,3]:.4f}, {T[1,3]:.4f}, {T[2,3]:.4f}]\n'
            '───────────────────────────────────────────────────')


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = IcpPoseRefinerNode()
    # MultiThreaded, not the default single-threaded spin: the tracking tick
    # takes tens of milliseconds, and on one thread it blocks the pointcloud
    # subscription for that whole time, so each tick refines against a frame at
    # least one tick old. The node's three callback groups (cloud / timer /
    # services) let the newest cloud keep landing while ICP runs; shared state is
    # guarded by the node's lock. Three threads is enough -- one per group.
    # (6: cloud, timer, services, plus refine_pose's motion group - its trajectory
    # action and joint/wrench callbacks must run while the refine_pose service waits -
    # and abort_refine)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        # SIGINT gives KeyboardInterrupt, but SIGTERM (ros2 launch teardown, a
        # supervisor) just invalidates the context underneath spin(), which
        # surfaces as ExternalShutdownException or -- if a worker thread is
        # already rebuilding its wait set -- a raw RCLError. All three mean the
        # same thing here: stop spinning and tear down.
        pass
    finally:
        # Teardown itself races the shutdown that got us here, and a second
        # signal can land mid-destroy; none of that should turn a normal Ctrl-C
        # into a traceback and a non-zero exit.
        for close in (executor.shutdown, node.destroy_node):
            try:
                close()
            except (KeyboardInterrupt, Exception):  # noqa: B014 - best effort
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
