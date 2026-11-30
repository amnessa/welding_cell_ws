#!/usr/bin/env python3
"""Mark the tacks with the pen: transit, force-gated descent, dwell, retract.

Milestone 4 of notes/pen_marking_plan.md. Inputs are what the earlier steps wrote in the
save dir: `tack_reach.json` (poses on the elbow-up branch, one tilt/roll per seam),
`welding_tacks.json` + `assembly.json` (the parts, for the collision model). Motion goes
through the controller that is already active on the UR driver,
`scaled_joint_trajectory_controller`, as FollowJointTrajectory goals; the descent goal
is CANCELLED the moment the wrench exceeds `touch_force_n` (1.5 N, from
config/pen_tool.json) and the joints at that moment are the contact record. No Servo,
no controller switching.

    ros2 run admittance_control tack_marking_node.py --ros-args -p dry_run:=false -p stroke_mode:=tack -p tack_order:=sequenced
    ros2 service call /tack_marking/plan  std_srvs/srv/Trigger   # from the current joints
    ros2 service call /tack_marking/next  std_srvs/srv/Trigger   # one tack (transit, descend, dwell, retract)
    ros2 service call /tack_marking/all   std_srvs/srv/Trigger   # every remaining tack, then home
    ros2 service call /tack_marking/home  std_srvs/srv/Trigger
    ros2 service call /tack_marking/abort std_srvs/srv/Trigger   # cancel the running goal
    # -p stroke_mode:=tack   draw each tack's own segment (p0 -> p1, welding_tacks.json;
    #                        on a curved seam its own piece of the curve)
    # -p stroke_mode:=seam   draw the whole weldable seam (welding_seams.json), once per seam
    #                        (a curved seam: each tack draws its piece - one pen axis
    #                        cannot draw a loop round a pipe)
    # -p tack_order:=sequenced   the visit order: seam (default: seam by seam, tack_no
    #                        ascending) | rule (tackrule-0.1's order) | sequenced
    #                        (tack_order.py: gap seed, farthest-first, heat, transit)

`dry_run:=true` (default) computes and publishes everything (the planned tip path on
/tack_marking/tip_path, the log) and sends NO goal. Set it false only after the plan
has been looked at in RViz.

Safety gates, all of them before any goal: the current joints must be clear in the
collision model and on the locked branch; every trajectory's first point must be within
`max_joint_jump_rad` of the current joints; |F| above `abort_force_n` at ANY time
cancels whatever runs; the wrench bias is re-measured where each transit ends, at the
departure point (`departure_m` out along the pen; the approach point when the departure
is not clear), over `bias_window_s` before the descent.

The stroke (stroke_mode tack | seam) is contact-referenced: the descent finds the
surface at the stroke's start, the stroke runs at that depth plus `press_m` along the
pen, in `stroke_chunk_m` chunks; between chunks the depth moves by
`depth_gain_m_per_n` x (hold force - measured force along the pen), clipped, and two
chunks under `min_contact_force_n` stop it. Per-chunk forces and depths are recorded.

Writes `<save_dir>/tack_marks.json`: per tack the commanded point, the tip at contact
(FK of the joints when the goal was cancelled), the contact depth along the pen axis
(+ = surface met before the registered point), the force, and `no_contact` when the
descent ran to its overshoot without meeting anything.

if you get force error during the moves try resetting force sensor

ros2 service call /io_and_status_controller/zero_ftsensor std_srvs/srv/Trigger

"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG.parents[2] / "weld_generator"))

from admittance_control import seam_from_registration as sfr  # noqa: E402
from admittance_control import active_tcp as atcp  # noqa: E402
from admittance_control.collision import CollisionModel, boxes_from_parts  # noqa: E402
from admittance_control.geometry import quat_to_rotmat  # noqa: E402
from admittance_control.kinematics import active_kinematics, ur5e_fk, use_kinematics  # noqa: E402
from admittance_control.marking import (TACK_ORDERS, build_marking_plan,  # noqa: E402
                                        contact_depth_m, fast_is_valid, line_chain,
                                        plan_to_dict, plan_visit, stroke_chain, stroke_modes,
                                        stroke_targets,
                                        time_descent, transit_model)
from admittance_control.tack_order import SequenceConfig  # noqa: E402
from admittance_control.motion import TrajectoryExecutor  # noqa: E402
from admittance_control.tack_reach import load_marking_config, same_branch  # noqa: E402
from admittance_control.tool_model import load_tool_model  # noqa: E402
from admittance_control.weldgen_registry import load_registry  # noqa: E402


class TackMarkingNode(Node):
    def __init__(self) -> None:
        super().__init__('tack_marking')
        # the robot's controller and its TCP poses use the FACTORY-CALIBRATED chain;
        # FK / IK here must too ('' = nominal, the pre-2026-09-29 behaviour)
        self.declare_parameter('kinematics_file', str(PKG / 'config' / 'ur5e_calibration.yaml'))
        self.get_logger().info('kinematics: ' + use_kinematics(
            str(self.get_parameter('kinematics_file').value) or None))
        p = self.declare_parameter
        p('save_dir', str(PKG / 'scripts' / 'foundationpose_results'))
        p('registry', str(PKG / 'models' / 'weldgen_objects.json'))
        p('tool_config', '')
        p('marking_config', '')
        p('extrinsic_path', '')
        # the pen tip is the TCP ACTIVE on the robot (set on the pendant at every pen change):
        # read from the UR driver when it runs, else the one the last real session stored
        # ('' = notebooks/active_tcp.json). `tcp_tolerance_m`: how far the tip a reach
        # report was solved with may be from the tip in use.
        p('tcp_pose_topic', '/tcp_pose_broadcaster/pose')
        p('active_tcp_file', '')
        p('tcp_tolerance_m', 0.0003)
        # dry_run, action, wrench_topic, joint_states_topic, abort_force_n,
        # release_abort_force_n, bias_window_s, max_joint_jump_rad: declared by the
        # TrajectoryExecutor below (admittance_control/motion.py), same names and defaults
        p('v_joint_rad_s', 0.3)            # transit speed cap
        p('a_joint_rad_s2', 0.5)           # transit acceleration cap (TOTG / trapezoid)
        # the free moves' planner (notes/aps_transit_plan.md): 'aps' = OMPL's official
        # AnytimePathShortening in C++ (_transit_cpp: num_planners RRT-Connect threads,
        # hybridized + shortcut until the budget; 2026-10-06 front<->back transit 6x
        # shorter than one RRT-Connect), 'rrt_connect' = the first RRT-Connect path
        # (before 2026-10-06; also APS's fallback)
        p('transit_planner', 'aps')
        p('transit_budget_s', 3.0)         # per transit that is not a straight edge (1.0
                                           # before 2026-10-14); APS shortens for this long
        p('transit_max_budget_s', 10.0)    # ... and past it waits for a first path up to this
        p('aps_num_planners', 4)
        p('aps_max_paths', 8)
        p('aps_clearance_margin_m', 0.002)   # APS plans this much wider than the Python re-check
        p('smooth_transits', True)         # round the transit corners (spline) and time them
                                           # with TOTG, as the drawing server does; false = the
                                           # straight shortcut segments (before 2026-10-05)
        p('v_tip_m_s', 0.02)               # descent tip speed from the approach point (standoff_m)
        p('v_approach_m_s', 0.05)          # ... from the departure point (departure_m) to it
        p('v_slow_m_s', 0.002)             # ... in the last slow_zone_m before the tack
        p('slow_zone_m', 0.006)            # (rigid parts: keeps the contact near 1.5 N)
        p('overshoot_m', 0.005)
        p('dwell_s', 0.5)
        # the stroke (C2): what to draw after contact and how to hold the pen on it
        p('stroke_mode', 'dot')            # dot | tack (own segment) | seam (whole seam)
        p('v_stroke_m_s', 0.02)
        p('press_m', 0.0)                  # past the measured contact (rigid part + unsprung pen:
                                           # 1 mm read 8 N on steel, 2026-09-28)
        p('stroke_chunk_m', 0.01)          # depth is corrected between chunks
        p('hold_force_n', 0.0)             # 0 -> the touch force
        p('depth_gain_m_per_n', 0.00002)   # per chunk, clipped to +/- max_depth_step_m; must be
        p('max_depth_step_m', 0.0002)      # << 1/stiffness (tens of N/mm on steel) to be stable
        p('min_contact_force_n', 0.4)      # below this for 2 chunks = pen lifted off -> stop
        # the visit order (notes/tack_ordering_plan.md step 4): 'seam' = seam by seam, tack_no
        # ascending (the only order before 2026-10-27); 'rule' = the generator's tackrule-0.1
        # order; 'sequenced' = tack_order.py (gap seed, farthest-first, heat, transit). The
        # default stays 'seam' until the bench run compares them.
        p('tack_order', 'seam')
        p('tack_order_step_s', 15.0)       # time per tack for the heat model (until measured)

        self._save_dir = Path(str(self.get_parameter('save_dir').value))
        self._tcp_file = str(self.get_parameter('active_tcp_file').value) or None
        self._tool = load_tool_model(str(self.get_parameter('tool_config').value) or None,
                                     str(self.get_parameter('extrinsic_path').value) or None,
                                     active_tcp=self._tcp_file or True)
        self._tcp_samples: list[np.ndarray] = []
        self._tcp_time = 0.0
        self._tcp_said = ''
        self._cfg = load_marking_config(str(self.get_parameter('marking_config').value) or None)
        self._touch_force = float(self._tool.touch_force_n)
        self._model = None
        self._report = None
        self._plan = None
        self._next_step = 0
        self._marks: list[dict] = []

        self._axis_sign = -1.0             # sign of the pen-axis force at contact (set then)

        sub_cbg = ReentrantCallbackGroup()
        self._srv_cbg = MutuallyExclusiveCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._path_pub = self.create_publisher(Marker, '~/tip_path', latched)
        self._status_pub = self.create_publisher(String, '~/status', latched)
        # joints, wrench, the trajectory action and its safety gates (shared with the ICP
        # node's multi-view refinement)
        self._exec = TrajectoryExecutor(self, '', touch_force_n=self._touch_force,
                                        callback_group=sub_cbg, say=self._say)
        for name, cb in (('~/plan', self._srv_plan), ('~/next', self._srv_next),
                         ('~/all', self._srv_all), ('~/home', self._srv_home),
                         ('~/abort', self._srv_abort)):
            self.create_service(Trigger, name, cb, callback_group=self._srv_cbg)
        self.create_subscription(PoseStamped, str(self.get_parameter('tcp_pose_topic').value),
                                 self._on_tcp_pose, qos_profile_sensor_data, callback_group=sub_cbg)
        self.get_logger().info(f"dry_run={self.dry_run}; touch {self._touch_force} N; "
                               f"action {self.get_parameter('action').value}")
        self.get_logger().info(f"pen tip {atcp.describe(self._tool.tip_tool0)} in tool0, from "
                               f"{self._tool.source['tip_source']}; the robot's active TCP replaces it "
                               f"at ~/plan when the UR driver publishes one")

    # ---------------------------------------------------------------- state ---------
    @property
    def dry_run(self) -> bool:
        return self._exec.dry_run

    def _force_mag(self) -> float:
        return self._exec.force_mag()

    def _measure_bias(self) -> None:
        self._exec.measure_bias()

    def _current_q(self) -> np.ndarray | None:
        return self._exec.current_q()

    def _where(self) -> np.ndarray | None:
        """The real joints, or in a dry run where the last pretended motion ended."""
        return self._exec.where()

    def _transit_opts(self) -> dict:
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        return {'planner': str(g('transit_planner')), 'budget_s': float(g('transit_budget_s')),
                'num_planners': int(g('aps_num_planners')), 'max_paths': int(g('aps_max_paths')),
                'margin_m': float(g('aps_clearance_margin_m')),
                'max_budget_s': float(g('transit_max_budget_s'))}

    def _time_transit(self, path, label: str):
        """Time a free move with TOTG (velocity and acceleration caps, blended corners),
        every sample checked against the transit collision model; trapezoid otherwise."""
        model = transit_model(self._model, self._cfg, path[0], path[-1])
        timed, src = self._exec.time_path(path, float(self.get_parameter('v_joint_rad_s').value),
                                          float(self.get_parameter('a_joint_rad_s2').value),
                                          is_valid=fast_is_valid(model))
        self._say(f'{label}: {len(path)} path points -> {len(timed)} samples, '
                  f'{timed[-1][1]:.1f} s, timed by {src}')
        return timed

    def _join_planned(self, q_now, path, max_rad: float = 0.35):
        """The planned transit, entered from where the arm is: after a stroke and its
        retract the arm stands near, not at, the planned start. Re-planning there replaced
        a path APS had shortened at `~/plan` with a fresh random one (2026-10-14: every
        transit). When the arm is within `max_rad` of the start on every joint and the
        straight edge to it is clear in the planned path's own transit model, prepend it;
        else None (re-plan)."""
        if q_now is None or not path:
            return None
        q_now = np.asarray(q_now, float)
        if np.abs(q_now - path[0]).max() > max_rad:
            return None
        from admittance_control.kinematics import _edge_valid
        valid = fast_is_valid(transit_model(self._model, self._cfg, path[0], path[-1]))
        if not (valid(q_now) and _edge_valid(q_now, path[0], resolution=0.01, is_valid=valid)):
            return None
        return [q_now] + list(path)

    def _replan_transit(self, target: np.ndarray, label: str, unwrap: bool = False):
        """The plan froze the transit at the joints of `~/plan`; if the arm has been jogged
        since (a TCP calibration, freedrive), re-plan from where it is now instead of
        refusing. Returns (path or None, message). It arrives at `target` exactly: the
        plan chose each tack's 2*pi-equivalent (wrist_3 in its cable window,
        `to_cable_window`) and planned the descent from it; unwrapping to the current
        joints could arrive a turn away from where that descent starts. Home likewise:
        the home joints themselves, unwinding the wrist."""
        from admittance_control.marking import transit_path
        q_now = self._where()
        if q_now is None:
            return None, f'{label}: no joint states'
        if self._model.in_collision(q_now):
            return None, f'{label}: current joints are in collision - ' + self._model.report(q_now)
        how: dict = {}
        path = transit_path(q_now, target, transit_model(self._model, self._cfg, q_now, target),
                            unwrap=unwrap, smooth=bool(self.get_parameter('smooth_transits').value),
                            info=how, cartesian_cfg=self._cfg, **self._transit_opts())
        if path is None:
            return None, f'{label}: no collision-free transit from the current joints'
        self._say(f"{label}: re-planned from the current joints ({how.get('how', '')})")
        return path, ''


    def _say(self, text: str) -> None:
        self.get_logger().info(text)
        self._status_pub.publish(String(data=text))

    # ---------------------------------------------------------------- the pen tip ---
    def _on_tcp_pose(self, msg: PoseStamped) -> None:
        """The UR driver's TCP pose (the pendant's active TCP), taken back to tool0 through
        the flange pose from the joints. Ten readings a second are plenty."""
        now = time.time()
        if now - self._tcp_time < 0.1:
            return
        q = self._current_q()
        if q is None:
            return
        pos, o = msg.pose.position, msg.pose.orientation
        T = np.eye(4)
        T[:3, :3] = quat_to_rotmat([o.x, o.y, o.z, o.w])
        T[:3, 3] = [pos.x, pos.y, pos.z]
        self._tcp_samples = (self._tcp_samples + [atcp.tcp_in_tool0(ur5e_fk(q), T, msg.header.frame_id)])[-10:]
        self._tcp_time = now

    def _sync_tcp(self) -> str | None:
        """Put the pen tip at the robot's active TCP when the UR driver reports one (and
        store it for the sessions that run without the robot); otherwise say which tip is
        in use. Returns a refusal, or None."""
        tip, src = self._tool.tip_tool0, self._tool.source.get('tip_source', '?')
        fresh = time.time() - self._tcp_time < 1.0 and len(self._tcp_samples) >= 5
        if not fresh:
            text = (f"no TCP from the robot (simulation only, or the UR driver's tcp_pose_broadcaster "
                    f"is not running): pen tip {atcp.describe(tip)} from {src}")
            if text != self._tcp_said:
                self._say(text)
                self._tcp_said = text
            return None
        s = atcp.summarise(self._tcp_samples)
        if s['spread_mm'] > 0.3:
            return (f"the robot's active TCP cannot be read while the arm moves (readings "
                    f"{s['spread_mm']:.1f} mm apart): call ~/plan with the arm still")
        if s['rotation_deg'] > 0.5:
            self._say(f"WARNING: the pendant's TCP is rotated {s['rotation_deg']:.1f} deg against tool0; "
                      f"the pen model uses its position only")
        d = atcp.difference_mm(s['tip_tool0_m'], tip)
        if d > atcp.SAME_TCP_M * 1000.0:
            self._say(f"pen tip: the robot's active TCP is {atcp.describe(s['tip_tool0_m'])}, {d:.2f} mm from "
                      f"the one in use {atcp.describe(tip)} ({src}): using the robot's")
            self._tool = self._tool.with_tip(s['tip_tool0_m'], "the robot's TCP, read from the UR driver now")
        else:
            text = f"pen tip = the robot's active TCP {atcp.describe(s['tip_tool0_m'])}"
            if text != self._tcp_said:
                self._say(text)
                self._tcp_said = text
        stored = atcp.load_active_tcp(self._tcp_file)
        if stored is None or atcp.difference_mm(stored['tip_tool0_m'], s['tip_tool0_m']) > atcp.SAME_TCP_M * 1000.0:
            atcp.save_active_tcp(s['tip_tool0_m'], self._tcp_file, source='UR driver tcp_pose_broadcaster, '
                                 'through the flange pose from the joints', kinematics=active_kinematics(),
                                 rotation_deg=s['rotation_deg'], spread_mm=s['spread_mm'])
        return None

    def _report_tip_error(self) -> str | None:
        """A reach report's joint solutions put ITS pen tip on the tacks: refuse one solved
        with another tip than the one in use."""
        rep = (self._report or {}).get('tool') or {}
        if 'tip_tool0_m' in rep:
            rep_tip, how = np.asarray(rep['tip_tool0_m'], float), ''
        else:
            # a report from before 2026-11-26 names no tip: it was solved with the typed one
            # of pen_tool.json (2026-11-27: such a report was planned with a pen 5 mm longer)
            rep_tip = load_tool_model(str(self.get_parameter('tool_config').value) or None).tip_tool0
            how = " (it names no tip, so pen_tool.json's typed one)"
        d = atcp.difference_mm(rep_tip, self._tool.tip_tool0)
        if d > float(self.get_parameter('tcp_tolerance_m').value) * 1000.0:
            return (f"tack_reach.json was solved with the pen tip at {atcp.describe(rep_tip)}{how}; the tip "
                    f"in use is {atcp.describe(self._tool.tip_tool0)}, {d:.2f} mm away - re-run tack_reachability.py")
        return None

    # ---------------------------------------------------------------- scene ---------
    def _load_scene(self) -> str | None:
        try:
            report = json.loads((self._save_dir / 'tack_reach.json').read_text())
            assembly = json.loads((self._save_dir / 'assembly.json').read_text())
        except FileNotFoundError as exc:
            return f"missing input: {exc}"
        objects = [(o['model'], np.asarray(o['pose_static'], float).reshape(4, 4))
                   for o in assembly['objects']]
        parts = sfr.posed_parts(objects, load_registry(str(self.get_parameter('registry').value)))
        # the clearance the reachability report was made with (it may have been overridden
        # on its command line); the plan must judge with the same number or the two disagree
        rep_cfg = report.get('config', {})
        self._cfg.clearance_m = float(rep_cfg.get('clearance_m', self._cfg.clearance_m))
        if rep_cfg.get('table_z_m') is not None:
            self._cfg.table_z_m = float(rep_cfg['table_z_m'])
        # the table (the touched, tilted plane unless table_z_m is set) and the fixtures
        # of marking.json: before 2026-10-14 there was no table at all (table_z_m null)
        # and transits ran through it
        self._model = CollisionModel(tool=self._tool,
                                     scene_boxes=boxes_from_parts(parts) + self._cfg.fixture_boxes(),
                                     clearance=self._cfg.clearance_m, **self._cfg.collision_kwargs())
        self.get_logger().info(f'collision model: {len(parts)} part(s), {self._cfg.describe_table()}')
        # the report's joint solutions are only valid for the kinematics they were solved with
        rep_kin = report.get('kinematics', 'nominal')
        if rep_kin != active_kinematics():
            return (f"tack_reach.json was solved with kinematics '{rep_kin}' but this node uses "
                    f"'{active_kinematics()}' - re-run tack_reachability.py")
        self._report = report
        self._tacks_json = self._seams_json = self._tacks_params = None
        try:
            tacks_doc = json.loads((self._save_dir / 'welding_tacks.json').read_text())
            self._tacks_json, self._tacks_params = tacks_doc['tacks'], tacks_doc.get('params')
            self._seams_json = json.loads((self._save_dir / 'welding_seams.json').read_text())['seams']
        except (FileNotFoundError, KeyError):
            pass
        return None

    # ---------------------------------------------------------------- services ------
    def _srv_plan(self, request, response):
        err = self._sync_tcp() or self._load_scene() or self._report_tip_error()
        q = self._current_q()
        if err or q is None:
            response.success = False
            response.message = err or 'no /joint_states yet'
            return response
        if not same_branch(q, self._cfg.branch_signature, self._cfg.branch_joints):
            response.success = False
            response.message = f'current joints are not on the locked branch {self._cfg.branch_signature}'
            return response
        if self._model.in_collision(q):
            response.success = False
            response.message = 'current joints are in collision: ' + self._model.report(q)
            return response
        mode = str(self.get_parameter('stroke_mode').value)
        if mode != 'dot' and (self._tacks_json is None or self._seams_json is None):
            response.success = False
            response.message = f'stroke_mode={mode} needs welding_tacks.json + welding_seams.json in the save dir'
            return response
        order_mode = str(self.get_parameter('tack_order').value)
        try:
            order, self._sequence = plan_visit(
                self._report['tacks'], order_mode, self._tacks_json, self._seams_json, q_start=q,
                cfg=SequenceConfig(step_s=float(self.get_parameter('tack_order_step_s').value)),
                gauge_mm=(self._tacks_params or {}).get('t_mm'))
        except ValueError as exc:
            response.success = False
            response.message = f'tack_order={order_mode} ({"|".join(TACK_ORDERS)}): {exc}'
            return response
        self._say(f"visit order ({self._sequence['sequence']}): "
                  + ' > '.join(f"s{t['seam_id']}#{t['tack_no']}" for t in order)
                  + (f"; decided by {self._sequence['decided_by']}" if 'decided_by' in self._sequence else ''))
        strokes = stroke_targets(mode, self._report['tacks'], self._tacks_json, self._seams_json)
        self._plan = build_marking_plan(self._report, self._tool, self._model, self._cfg, q,
                                        float(self.get_parameter('overshoot_m').value),
                                        strokes=strokes,
                                        stroke_mode=stroke_modes(mode, self._report['tacks'],
                                                                 self._seams_json),
                                        smooth_transits=bool(self.get_parameter('smooth_transits').value),
                                        transit_opts=self._transit_opts(), order=order)
        self._drawn_seams = set()
        self._exec.set_sim(q)
        self._next_step = 0
        self._marks = []
        self._run_stamp = time.strftime('%Y%m%d-%H%M%S')
        (self._save_dir / 'tack_marking_plan.json').write_text(json.dumps(plan_to_dict(self._plan), indent=1))
        self._publish_tip_path()
        response.success = self._plan.ok
        response.message = self._plan.summary()
        self._say(response.message)
        return response

    def _srv_next(self, request, response):
        ok, msg = self._run_next()
        response.success, response.message = ok, msg
        return response

    def _srv_all(self, request, response):
        msgs = []
        while self._plan is not None and self._next_step < len(self._plan.steps):
            ok, msg = self._run_next()
            msgs.append(msg)
            if not ok:
                response.success, response.message = False, ' | '.join(msgs)
                return response
        ok, msg = self._go_home()
        msgs.append(msg)
        response.success, response.message = ok, ' | '.join(msgs)
        return response

    def _srv_home(self, request, response):
        ok, msg = self._go_home()
        response.success, response.message = ok, msg
        return response

    def _srv_abort(self, request, response):
        self._exec.abort()
        response.success, response.message = True, 'abort requested'
        return response

    # ---------------------------------------------------------------- execution -----
    def _run_next(self) -> tuple[bool, str]:
        if self._plan is None:
            return False, 'no plan; call ~/plan first'
        if self._next_step >= len(self._plan.steps):
            return False, 'all tacks done; call ~/home'
        step = self._plan.steps[self._next_step]
        if not (step.transit_ok and step.descent_ok):
            self._next_step += 1
            return False, f'tack {step.tack_id} skipped: {step.reason}'
        self._exec.clear_abort()
        t_start = time.time()                  # the step's start: what the order costs in seconds
        tag = f'tack {step.tack_id} (seam {step.seam_id} #{step.tack_no})'
        # 1. transit - from where the arm IS, which may not be where the plan started
        q_now = self._where()
        transit = step.transit
        if q_now is None or np.abs(q_now - transit[0]).max() > 1e-3:
            joined = self._join_planned(q_now, transit)
            if joined is not None:
                transit = joined
                self._say(f'{tag} transit: the planned path, joined from the current joints')
            else:
                transit, err = self._replan_transit(step.q_app, f'{tag} transit')
                if transit is None:
                    return False, err
        ok, msg = self._execute(self._time_transit(transit, f'{tag} transit'),
                                f'{tag} transit', watch_touch=False, rebias=True)
        if not ok:
            return False, msg
        # 2. descent, force-gated
        self._measure_bias()
        # departure -> approach point fast (v_approach_m_s), then v_tip, the last slow_zone_m slow
        timed = time_descent(step.descent, self._tool, float(self.get_parameter('v_tip_m_s').value),
                             v_slow=float(self.get_parameter('v_slow_m_s').value),
                             slow_zone_m=float(self.get_parameter('slow_zone_m').value),
                             point=step.point_m, axis=step.axis_m,
                             v_fast=float(self.get_parameter('v_approach_m_s').value),
                             fast_beyond_m=self._cfg.standoff_m)
        # a dry run pretends the contact at the registered point: the chain sample nearest it
        tips = [self._tool.tip_in(ur5e_fk(q)) for q, _ in timed]
        k_pt = int(np.argmin([np.linalg.norm(t - step.point_m) for t in tips]))
        ok, msg, contact = self._execute(timed, f'{tag} descent', watch_touch=True, want_contact=True,
                                         sim_fraction=k_pt / max(1, len(timed) - 1))
        # stopped without a contact (a force over the limit while not watching, late force data,
        # a controller error): the pen may be ON the part, so it is retracted before anything
        # else (until 2026-11-30 the step returned here and left the pen where it was)
        failed = msg if (not ok and contact is None) else None
        record = {'tack_id': step.tack_id, 'seam_id': step.seam_id, 'tack_no': step.tack_no,
                  'point_m': step.point_m.tolist(), 'axis_m': step.axis_m.tolist(),
                  'tack_point_m': None if step.tack_point_m is None else step.tack_point_m.tolist(),
                  'roll_deg': step.roll_deg, 'tilt_deg': step.tilt_deg, 'stroke_mode': step.stroke_mode,
                  'dry_run': self.dry_run, 'time': time.time(), 't_start': t_start}
        if contact is not None:
            q_c, f_c = contact
            tip = self._tool.tip_in(ur5e_fk(q_c))
            record.update({'contact': True, 'q_contact': q_c.tolist(), 'tip_contact_m': tip.tolist(),
                           'force_n': f_c, 'contact_depth_m': contact_depth_m(step.point_m, tip, step.axis_m)})
            # a contact first seen above the abort force was seen LATE: the pen pressed in
            # before it stopped, so the recorded point is past the surface - kept, but marked
            record['seen_late'] = bool(f_c > float(self.get_parameter('abort_force_n').value))
            self._say(f"{tag}: contact at {f_c:.2f} N, depth {record['contact_depth_m'] * 1000:+.1f} mm "
                      f"along the pen axis (+ = surface before the registered point)"
                      + (' - SEEN LATE: not a usable truth point' if record['seen_late'] else ''))
        else:
            record.update({'contact': False, 'contact_depth_m': None})
            self._say(f'{tag}: ' + ('descent stopped - retracting' if failed else 'NO CONTACT within the overshoot'))
        # 3. the mark: a dot (dwell) or the stroke, contact-referenced
        if step.stroke_points_m is not None and record['contact']:
            if step.stroke_mode == 'seam' and step.seam_id in self._drawn_seams:
                self._say(f'{tag}: seam {step.seam_id} already drawn - skipping the stroke')
            else:
                record['stroke'] = self._stroke(step, contact, record['contact_depth_m'], tag)
                if step.stroke_mode == 'seam':
                    self._drawn_seams.add(step.seam_id)
        elif not self.dry_run and not failed:
            # dwell only if the contact is gentle; a stiff contact is released at once
            if self._force_mag() < 2.0 * self._touch_force:
                time.sleep(float(self.get_parameter('dwell_s').value))
        # 4. retract: straight back along the pen axis from wherever the pen is
        q_now = self._where()
        tip_now = self._tool.tip_in(ur5e_fk(q_now))
        # out to the departure point (where the planned transit to the next tack starts):
        # the first standoff at the descent speed, the rest at v_approach_m_s
        out_m = max(float(step.descent_from_m or self._cfg.standoff_m), self._cfg.standoff_m)
        n_out = max(8, int(np.ceil(out_m / 0.005)))
        lift = np.linspace(0.0, 1.0, n_out + 1)[1:, None] * (-out_m * step.axis_m)[None, :] + tip_now
        back = line_chain(self._tool, lift, step.axis_m, np.deg2rad(step.roll_deg), q_now, self._cfg)
        if back is None:                                     # fall back to the descent chain reversed
            k_stop = int(np.argmin([np.abs(q - q_now).max() for q in step.descent]))
            back = step.descent[:k_stop][::-1]
        ok, msg = self._execute(time_descent([q_now] + list(back), self._tool,
                                             float(self.get_parameter('v_tip_m_s').value),
                                             point=tip_now, axis=step.axis_m,
                                             v_fast=float(self.get_parameter('v_approach_m_s').value),
                                             fast_beyond_m=self._cfg.standoff_m),
                                f'{tag} retract', watch_touch=False, away=True)
        if failed:
            # nothing is recorded and the step is not counted: it can be run again
            return False, f'{failed} | {msg}'
        record['t_end'] = time.time()          # retracted to the departure point
        self._marks.append(record)
        self._write_marks()
        self._next_step += 1
        return ok, f'{tag}: ' + ('contact ' if record['contact'] else 'no contact ') + msg

    def _stroke(self, step, contact, contact_depth: float, tag: str) -> dict:
        """Draw `step.stroke_points_m` from the contact: the surface is where the pen met
        it, so the stroke runs at (press - contact_depth) along the pen axis relative to
        the registered polyline, in chunks; between chunks the depth is corrected from
        the mean force along the pen (a first-order admittance at chunk rate), and two
        chunks without contact stop the stroke (the pen lifted off: a tilt larger than
        the press can follow)."""
        q_c, f_c = contact
        press = float(self.get_parameter('press_m').value)
        chunk_m = float(self.get_parameter('stroke_chunk_m').value)
        gain = float(self.get_parameter('depth_gain_m_per_n').value)
        max_step = float(self.get_parameter('max_depth_step_m').value)
        f_hold = float(self.get_parameter('hold_force_n').value) or self._touch_force
        f_min = float(self.get_parameter('min_contact_force_n').value)
        v = float(self.get_parameter('v_stroke_m_s').value)
        pts = step.stroke_points_m
        depth = press - float(contact_depth)
        # which way does the pen-axis force go when pressed? read it at the contact
        fz = float(self._exec.force_vector()[2])
        self._axis_sign = -1.0 if fz < 0 else 1.0
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1); cum = np.concatenate([[0.0], np.cumsum(seg)])
        length = float(cum[-1])
        n_chunks = max(1, int(np.ceil(length / chunk_m)))
        out = {'mode': step.stroke_mode, 'length_mm': length * 1000.0, 'depth_start_mm': depth * 1000.0,
               'hold_force_n': f_hold, 'chunks': [], 'completed': False, 'reason': ''}
        q_prev = q_c
        lost = 0
        from admittance_control.marking import resample_polyline
        dense = resample_polyline(pts, 0.002)
        s_dense = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))])
        for k in range(n_chunks):
            s0, s1 = k * length / n_chunks, (k + 1) * length / n_chunks
            sel = dense[(s_dense >= s0 - 1e-9) & (s_dense <= s1 + 1e-9)]
            if len(sel) < 2:
                continue
            chain = line_chain(self._tool, sel + depth * step.axis_m, step.axis_m,
                               np.deg2rad(step.roll_deg), q_prev, self._cfg)
            if chain is None:
                out['reason'] = f'chunk {k}: IK chain broke'
                break
            self._exec.start_trace()
            ok, msg = self._execute(time_descent([q_prev] + chain, self._tool, v),
                                    f'{tag} stroke chunk {k + 1}/{n_chunks}', watch_touch=False)
            trace = self._exec.stop_trace()
            if not ok:
                out['reason'] = msg
                break
            f_axis = float(np.mean(self._axis_sign * trace[:, 2])) if len(trace) else f_hold
            f_mag = float(np.mean(np.linalg.norm(trace, axis=1))) if len(trace) else f_hold
            out['chunks'].append({'depth_mm': depth * 1000.0, 'force_axis_n': f_axis, 'force_mag_n': f_mag,
                                  'n_samples': int(len(trace))})
            if f_axis < f_min:
                lost += 1
                if lost >= 2:
                    out['reason'] = f'pen lifted off (force {f_axis:.2f} N for 2 chunks)'
                    break
            else:
                lost = 0
            depth += float(np.clip(gain * (f_hold - f_axis), -max_step, max_step))
            q_prev = chain[-1]
        else:
            out['completed'] = True
        self._say(f"{tag}: stroke {'done' if out['completed'] else 'STOPPED: ' + out['reason']}, "
                  f"{length * 1000:.0f} mm in {len(out['chunks'])}/{n_chunks} chunks, depth "
                  f"{out['depth_start_mm']:+.1f} -> {depth * 1000:+.1f} mm, force "
                  f"{np.mean([c['force_axis_n'] for c in out['chunks']]) if out['chunks'] else 0:.2f} N mean")
        return out

    def _go_home(self) -> tuple[bool, str]:
        if self._plan is None or self._plan.home_path is None:
            return False, 'no home path'
        path, err = self._replan_transit(self._cfg.home_q, 'home', unwrap=False)
        if path is None:
            return False, err
        return self._execute(self._time_transit(path, 'home'), 'home', watch_touch=False, rebias=True)

    def _write_marks(self) -> None:
        seq = getattr(self, '_sequence', None) or {'sequence': 'seam by seam, tack_no ascending'}
        doc = {'touch_force_n': self._touch_force, 'overshoot_m': float(self.get_parameter('overshoot_m').value),
               # the pen tip every tip_contact_m was computed with: a contact is a truth point
               # only as far as this is the real tip (the 2026-11-03 records name none)
               'tool': {'tip_tool0_m': [float(v) for v in self._tool.tip_tool0],
                        'tip_source': self._tool.source.get('tip_source', '?')},
               'sequence': seq['sequence'], 'sequence_detail': seq, 'marks': self._marks}
        (self._save_dir / 'tack_marks.json').write_text(json.dumps(doc, indent=1))
        # every run kept, with the assembly it was planned on: the contacts are a measurement
        # of the registration (scripts/contact_error.py), and the next run used to overwrite
        # them (2026-10-14: C1's were lost to E2's)
        try:
            assembly = json.loads((self._save_dir / 'assembly.json').read_text())
            hist = self._save_dir / 'marks_history'
            hist.mkdir(exist_ok=True)
            (hist / f"tack_marks_{getattr(self, '_run_stamp', 'run')}.json").write_text(json.dumps(
                {**doc, 'assembly': {'objects': [{'model': o['model'], 'pose_static': o['pose_static'],
                                                  'pose_stats': o.get('pose_stats')}
                                                 for o in assembly['objects']]}}, indent=1))
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().warn(f'could not archive the marks: {exc}')

    def _execute(self, timed, label: str, watch_touch: bool, want_contact: bool = False,
                 away: bool = False, rebias: bool = False, sim_fraction: float | None = None):
        """One trajectory goal through the shared executor (admittance_control/motion.py);
        with `watch_touch` cancelled at the touch force. Returns (ok, msg) or, with
        `want_contact`, (ok, msg, contact|None). In a dry run the pretended contact is where
        the model puts the surface: `sim_fraction` of the way along `timed` (the descent
        passes the chain sample nearest the tack point), else
        standoff/(standoff+overshoot)."""
        cfg, over = self._cfg, float(self.get_parameter('overshoot_m').value)
        frac = cfg.standoff_m / (cfg.standoff_m + over) if sim_fraction is None else float(sim_fraction)
        return self._exec.execute(timed, label, watch_touch=watch_touch, want_contact=want_contact,
                                  away=away, sim_contact_fraction=frac, rebias=rebias)

    # ---------------------------------------------------------------- RViz ----------
    def _publish_tip_path(self) -> None:
        mk = Marker()
        mk.header.frame_id = 'base_link'
        mk.ns, mk.id, mk.type, mk.action = 'tip_path', 0, Marker.LINE_STRIP, Marker.ADD
        mk.scale.x = 0.002
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.2, 0.8, 1.0, 0.9
        mk.pose.orientation.w = 1.0
        for s in self._plan.steps:
            for q in list(s.transit) + list(s.descent) + list(s.descent[::-1]):
                t = self._tool.tip_in(ur5e_fk(q))
                mk.points.append(Point(x=float(t[0]), y=float(t[1]), z=float(t[2])))
        if self._plan.home_path:
            for q in self._plan.home_path:
                t = self._tool.tip_in(ur5e_fk(q))
                mk.points.append(Point(x=float(t[0]), y=float(t[1]), z=float(t[2])))
        self._path_pub.publish(mk)


def main() -> None:
    rclpy.init()
    node = TackMarkingNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
