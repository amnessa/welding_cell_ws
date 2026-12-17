"""Joint-trajectory execution with a wrench watchdog, shared by the nodes that move the arm.

`TrajectoryExecutor` is attached to a node (composition, not a base class) and owns
everything one FollowJointTrajectory move needs:
  * /joint_states (the arm's joints, UR order) and the F/T wrench, with a bias that is
    re-measured on demand and an optional trace of the bias-free force while a move runs;
  * the action client on `scaled_joint_trajectory_controller` (no Servo, no controller
    switching);
  * the gates every goal passes: the first point within `max_joint_jump_rad` of the
    current joints, |F| above `abort_force_n` cancels whatever runs (above
    `release_abort_force_n` for moves AWAY from a contact, which a stopped pen pressing
    on a rigid part would otherwise block), an abort request cancels too;
  * the dry run: no goal is sent, and `where()` then follows the end of the last
    pretended move, since /joint_states never will.

Where the joints and the force come from (2026-11-30). The UR driver publishes them at
500 Hz; a Python node handles about 140 of those messages a second and sees the force up
to 120 ms late (measured). That day the table touch-off, built like this executor, pressed
the pen to 17-19 N before it saw the 1.5 N contact. So when the robot answers on `rtde_ip`
AND its joints are the ones on /joint_states (a simulation's are not), joints and force
are read from the controller itself (ur_rtde, reading only) and the two subscriptions are
dropped. Otherwise the topics are used, and a move that is not `away` is cancelled when
the force is older than `max_force_age_s`.

A force over the touch threshold during a watched move is a CONTACT, whatever its size:
until 2026-11-30 one first seen above `abort_force_n` was an abort, and the caller, having
no contact, did not release the pen.

It was the execution half of tack_marking_node.py (2026-09-24 .. 09-29) and moved here
on 2026-10-01 so the ICP node's multi-view refinement (notes/multiview_refine_plan.md,
step 1) drives the arm with the same safety gates.

Parameters are declared on the owning node under `prefix` and read at every use, so
`ros2 param set` takes effect on the next move. The marking node uses prefix '' (the
names it always had: dry_run, abort_force_n, ...), the ICP node 'mv_'.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Optional, Sequence

import numpy as np
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import WrenchStamped
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .tack_reach import UR_ORDER, joint_state_to_ur_order



def _import_compute_totg():
    """`admittance_control.srv.ComputeTOTG`, also when the package was imported from the
    SOURCE tree. The scripts put the source dir first on sys.path and a symlink install
    resolves them there, but the generated `srv` (and its type support) exists only in
    the install space's copy of the package - add that copy to the package's path."""
    try:
        from admittance_control.srv import ComputeTOTG
        return ComputeTOTG
    except ImportError:
        pass
    import os
    import sys
    import admittance_control as pkg
    for p in sys.path:
        d = os.path.join(p, 'admittance_control')
        if os.path.isdir(os.path.join(d, 'srv')) and d not in list(pkg.__path__):
            pkg.__path__.append(d)
    try:
        from admittance_control.srv import ComputeTOTG
        return ComputeTOTG
    except ImportError:                 # a bare checkout without a build
        return None


ComputeTOTG = _import_compute_totg()

# name -> default; declared as prefix + name on the owning node
PARAMS: dict[str, Any] = {
    'dry_run': True,
    'action': '/scaled_joint_trajectory_controller/follow_joint_trajectory',
    'wrench_topic': '/force_torque_sensor_broadcaster/wrench',
    'joint_states_topic': '/joint_states',
    'abort_force_n': 8.0,
    'release_abort_force_n': 40.0,     # retract (moving away) is never blocked by abort_force_n
    'bias_window_s': 0.5,
    'max_joint_jump_rad': 0.35,
    # joints and force straight from the controller (see the module doc); '' = the topics
    'rtde_ip': '192.168.8.4',
    'max_force_age_s': 0.05,           # a move toward a surface is cancelled when the force is older
    # time_path: MoveIt's TOTG via the package's C++ service (src/totg_service_node.cpp),
    # the drawing server's timing; a trapezoidal profile when it is not running
    'totg_service': '/compute_totg',
    'totg_path_tolerance': 0.005,      # rad a blended corner may leave the given points by
    'totg_resample_dt': 0.02,          # s between the returned samples
}

Timed = Sequence[tuple[np.ndarray, float]]


#: A connection whose controller clock has not moved for this long is dead, and is renewed at
#: most this often.
RTDE_DEAD_S, RTDE_RETRY_S = 0.5, 2.0


class TrajectoryExecutor:
    """Send joint trajectories and watch the wrench while they run (see the module doc).

    `touch_force_n`: the contact threshold for `execute(..., watch_touch=True)`, the pen's
    touch force for the marking node; settable at any time. `say`: where the executor's
    own messages go (the marking node also publishes them on ~/status); default the
    node's logger.
    """

    def __init__(self, node: Node, prefix: str = '', touch_force_n: float = 1.5,
                 callback_group=None, say=None) -> None:
        self._node = node
        self._prefix = prefix
        self._say = say or (lambda text: node.get_logger().info(text))
        for name, default in PARAMS.items():
            if not node.has_parameter(prefix + name):
                node.declare_parameter(prefix + name, default)
        self.touch_force_n = float(touch_force_n)

        self._q: Optional[np.ndarray] = None
        self._q_sim: Optional[np.ndarray] = None       # where the DRY RUN pretends the arm is
        self._q_lock = threading.Lock()
        self._force = np.zeros(3)
        self._force_bias = np.zeros(3)
        self._force_trace: Optional[list] = None       # bias-free samples while tracing
        self._force_lock = threading.Lock()
        self._goal_handle = None
        self._abort = False

        # the controller itself, when it answers and is the robot on /joint_states
        self._rtde = None                      # in use (decided in _on_joints)
        self._rtde_candidate = None            # connected, not yet compared with /joint_states
        self._rtde_seen = (None, time.monotonic())     # (controller time, when it last changed)
        self._rtde_retry = 0.0                 # when a dead RTDE connection was last reconnected
        self._drop_subs = False
        self._force_rx = 0.0                   # when the last wrench message arrived
        ip = str(self.param('rtde_ip') or '')
        if ip:
            try:
                from rtde_receive import RTDEReceiveInterface
                self._rtde_candidate = RTDEReceiveInterface(ip)
            except Exception as exc:  # noqa: BLE001
                self._say(f'RTDE ({ip}) not available ({exc}): joints and force from the topics')

        cbg = callback_group or ReentrantCallbackGroup()
        self._sub_joints = node.create_subscription(
            JointState, str(self.param('joint_states_topic')), self._on_joints, qos_profile_sensor_data,
            callback_group=cbg)
        self._sub_wrench = node.create_subscription(
            WrenchStamped, str(self.param('wrench_topic')), self._on_wrench, qos_profile_sensor_data,
            callback_group=cbg)
        self._client = ActionClient(node, FollowJointTrajectory, str(self.param('action')),
                                    callback_group=cbg)
        self._totg = (node.create_client(ComputeTOTG, str(self.param('totg_service')),
                                         callback_group=cbg) if ComputeTOTG is not None else None)

    # ------------------------------------------------------------- parameters -------
    def param(self, name: str) -> Any:
        return self._node.get_parameter(self._prefix + name).value

    @property
    def dry_run(self) -> bool:
        return bool(self.param('dry_run'))

    # ------------------------------------------------------------- joints -----------
    def _on_joints(self, msg: JointState) -> None:
        if self._rtde is not None:
            return
        if all(n in msg.name for n in UR_ORDER):
            q = joint_state_to_ur_order(msg.name, msg.position)
            with self._q_lock:
                self._q = q
            if self._rtde_candidate is not None:
                self._decide_rtde(q)

    def _decide_rtde(self, q_topic: np.ndarray) -> None:
        """Use the controller only if it is the robot this ROS graph drives: its joints must
        be the ones on /joint_states (a simulation publishes its own)."""
        cand, self._rtde_candidate = self._rtde_candidate, None
        try:
            q_robot = np.array(cand.getActualQ(), float)
            same = len(q_robot) == 6 and float(np.abs(q_robot - q_topic).max()) < 0.01
        except Exception:  # noqa: BLE001
            same = False
        if not same:
            self._say('the robot on RTDE is not the one on /joint_states (a simulation?): joints and force '
                      'from the topics')
            try:
                cand.disconnect()
            except Exception:  # noqa: BLE001
                pass
            return
        self._rtde = cand
        self._drop_subs = True                 # done outside this callback, in _read_rtde
        self._say('joints and force are read from the robot over RTDE')

    def _read_rtde(self) -> None:
        """The newest joints and force from the controller. The force comes in the base
        frame and is turned into the TCP's, the frame the wrench topic uses (the stroke reads
        its z as the pen axis). A reading that fails leaves the old values; `data_age` grows."""
        r = self._rtde
        if r is None:
            return
        if self._drop_subs:                    # 1000 callbacks a second less for the node's executor
            self._drop_subs = False
            for sub in (self._sub_joints, self._sub_wrench):
                try:
                    self._node.destroy_subscription(sub)
                except Exception:  # noqa: BLE001
                    pass
        try:
            q = np.array(r.getActualQ(), float)
            pose = np.array(r.getActualTCPPose(), float)
            F = np.array(r.getActualTCPForce(), float)
            ts = float(r.getTimestamp())
        except Exception:  # noqa: BLE001
            return
        if len(q) != 6 or len(pose) != 6 or len(F) < 3:
            return
        f_tool = Rotation.from_rotvec(pose[3:6]).as_matrix().T @ F[:3]
        now = time.monotonic()
        if ts == self._rtde_seen[0] and now - self._rtde_seen[1] > RTDE_DEAD_S and now - self._rtde_retry > RTDE_RETRY_S:
            # the controller's clock stands still: the connection is dead (the robot was restarted
            # or its controller rebooted). The library keeps answering with the last values, so
            # every move was cancelled at once as "force reading too old", for as long as the node
            # lived (2026-12-17). A live connection renews the clock 500 times a second.
            self._rtde_retry = now
            try:
                ok = bool(r.reconnect())
            except Exception as exc:  # noqa: BLE001
                ok = False
                self._say(f'RTDE: the connection to the robot is dead and could not be renewed ({exc})')
            else:
                self._say('RTDE: the connection to the robot was dead (robot restarted?) and is '
                          + ('renewed' if ok else 'NOT renewed yet'))
            return
        with self._q_lock:
            self._q = q
        with self._force_lock:
            self._force = f_tool
            if ts != self._rtde_seen[0]:
                self._rtde_seen = (ts, now)
                if self._force_trace is not None:
                    self._force_trace.append(self._force - self._force_bias)

    def data_age(self) -> float:
        """Seconds since the force was last renewed: the controller's clock last advanced
        (RTDE) or the last wrench message arrived (topics)."""
        with self._force_lock:
            t = self._rtde_seen[1] if self._rtde is not None else self._force_rx
        if self._rtde is None and t == 0.0:
            return 0.0                         # no force topic at all (a simulation): nothing to be late
        return time.monotonic() - t

    @property
    def source(self) -> str:
        return 'RTDE' if self._rtde is not None else 'topics'

    def current_q(self) -> Optional[np.ndarray]:
        """The real joints, from the controller or /joint_states (None before the first reading)."""
        self._read_rtde()
        with self._q_lock:
            return None if self._q is None else self._q.copy()

    def where(self) -> Optional[np.ndarray]:
        """The arm's joints for planning and gating: the real ones, or in a dry run the
        end of the last pretended motion (nothing moves, so /joint_states never follows)."""
        if self.dry_run and self._q_sim is not None:
            return self._q_sim.copy()
        return self.current_q()

    def set_sim(self, q) -> None:
        """Where a dry run starts pretending from (e.g. the joints a plan was made at)."""
        self._q_sim = None if q is None else np.asarray(q, float).copy()

    # ------------------------------------------------------------- force ------------
    def _on_wrench(self, msg: WrenchStamped) -> None:
        if self._rtde is not None:
            return
        f = msg.wrench.force
        with self._force_lock:
            self._force = np.array([f.x, f.y, f.z])
            self._force_rx = time.monotonic()
            if self._force_trace is not None:
                self._force_trace.append(self._force - self._force_bias)

    def force_mag(self) -> float:
        """|F| with the bias removed."""
        self._read_rtde()
        with self._force_lock:
            return float(np.linalg.norm(self._force - self._force_bias))

    def force_vector(self) -> np.ndarray:
        """F with the bias removed (sensor frame)."""
        self._read_rtde()
        with self._force_lock:
            return (self._force - self._force_bias).copy()

    def measure_bias(self, window_s: Optional[float] = None) -> None:
        """Average the raw force over `window_s` (default the bias_window_s parameter)
        and subtract it from now on: call it with the arm still and nothing touching."""
        samples = []
        t_end = time.time() + float(self.param('bias_window_s') if window_s is None else window_s)
        while time.time() < t_end:
            self._read_rtde()
            with self._force_lock:
                samples.append(self._force.copy())
            time.sleep(0.005)
        with self._force_lock:
            self._force_bias = np.mean(samples, axis=0) if samples else np.zeros(3)

    def start_trace(self) -> None:
        with self._force_lock:
            self._force_trace = []

    def stop_trace(self) -> np.ndarray:
        """The bias-free force samples since `start_trace`, (n, 3)."""
        with self._force_lock:
            trace = np.array(self._force_trace) if self._force_trace else np.zeros((0, 3))
            self._force_trace = None
        return trace

    # ------------------------------------------------------------- abort ------------
    def abort(self) -> None:
        """Cancel the running goal and refuse to continue it (until `clear_abort`)."""
        self._abort = True
        self.cancel()

    def clear_abort(self) -> None:
        self._abort = False

    @property
    def aborted(self) -> bool:
        return self._abort

    def cancel(self) -> None:
        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------- execute ----------
    # ------------------------------------------------------------- timing -----------
    def time_path(self, path: Sequence[np.ndarray], v_max: float, a_max: float,
                  is_valid=None) -> tuple[list[tuple[np.ndarray, float]], str]:
        """Time a free joint path (a transit, home) for `execute`. Returns (timed, source).

        First choice is MoveIt's time-optimal parameterisation (TOTG, Kunz & Stilman),
        through the same `compute_totg` service the drawing server uses: joint velocity
        `v_max` and acceleration `a_max` on every joint, corners blended. Blending leaves
        the given points by up to `totg_path_tolerance`, so with `is_valid` (the planner's
        collision test) every returned sample is checked. If any is not clear, or the
        service is not running, or the answer does not start and end on the path, the
        path is timed with `marking.time_trapezoid`, which keeps the given points.
        """
        from .marking import time_trapezoid
        path = [np.asarray(q, float) for q in path]
        fallback = time_trapezoid(path, v_max, a_max)
        if len(path) < 2 or self._totg is None:
            return fallback, 'trapezoid (no TOTG interface)'
        if not self._totg.service_is_ready() and not self._totg.wait_for_service(timeout_sec=0.5):
            return fallback, 'trapezoid (TOTG service not running)'
        req = ComputeTOTG.Request()
        n = len(path[0])
        req.num_joints = n
        req.waypoints_flat = [float(v) for q in path for v in q]
        req.max_velocity = [float(v_max)] * n
        req.max_acceleration = [float(a_max)] * n
        req.path_tolerance = float(self.param('totg_path_tolerance'))
        req.resample_dt = float(self.param('totg_resample_dt'))
        fut = self._totg.call_async(req)
        deadline = time.monotonic() + 5.0
        while not fut.done():
            if time.monotonic() > deadline:
                return fallback, 'trapezoid (TOTG timed out)'
            time.sleep(0.005)
        res = fut.result()
        if res is None or not res.success or res.num_output_points < 2:
            return fallback, f"trapezoid (TOTG failed: {getattr(res, 'message', 'no reply')})"
        qs = np.asarray(res.timed_positions_flat, float).reshape(-1, n)
        ts = list(res.timestamps)
        if (np.abs(qs[0] - path[0]).max() > 1e-3 or np.abs(qs[-1] - path[-1]).max() > 1e-3
                or any(b <= a for a, b in zip(ts[:-1], ts[1:]))):
            return fallback, 'trapezoid (TOTG answer off the path)'
        if is_valid is not None:
            bad = sum(1 for q in qs if not is_valid(q))
            if bad:
                return fallback, f'trapezoid (TOTG blending left free space at {bad} samples)'
        qs[0], qs[-1] = path[0], path[-1]
        return [(q.copy(), float(t)) for q, t in zip(qs, ts)], 'TOTG'

    def execute(self, timed: Timed, label: str, watch_touch: bool = False,
                want_contact: bool = False, away: bool = False,
                sim_contact_fraction: float = 1.0, rebias: bool = False):
        """Send one trajectory goal and wait; with `watch_touch` cancel at the touch force.

        `timed`: [(q, t_from_start)], UR joint order. `away`: a move away from a contact
        (only `release_abort_force_n` stops it). `sim_contact_fraction`: in a dry run with
        `want_contact`, the pretended contact is that fraction of the way along `timed`
        (the marking node passes standoff / (standoff + overshoot): the registered surface).
        `rebias`: re-measure the force bias right before sending, for a move that starts at
        rest and touching nothing (a transit, home). The sensor's zero drifts, e.g. by 7 N
        after a power cycle (2026-10-01); with a bias from minutes ago, or none yet, that
        offset alone reaches `abort_force_n`. Never for a move that starts in contact
        (retract, stroke): it would zero the contact force.

        Returns (ok, msg) or, with `want_contact`, (ok, msg, (q_contact, force) | None).
        """
        def out(ok, msg, contact=None):
            return (ok, msg, contact) if want_contact else (ok, msg)

        q = self.where()
        if q is None:
            return out(False, 'no joint states')
        jump = float(np.abs(np.asarray(timed[0][0], float) - q).max())
        if jump > float(self.param('max_joint_jump_rad')):
            return out(False, f'{label}: first point is {np.degrees(jump):.0f} deg from the current '
                              f'joints - refused')
        if self.dry_run:
            msg = f'{label}: dry run, {len(timed)} points, {timed[-1][1]:.1f} s'
            self._say(msg)
            if want_contact:
                k = int(round((len(timed) - 1) * float(sim_contact_fraction)))
                self._q_sim = np.asarray(timed[k][0], float).copy()
                return out(True, msg, (np.asarray(timed[k][0], float), self.touch_force_n))
            self._q_sim = np.asarray(timed[-1][0], float).copy()
            return out(True, msg)

        if rebias:
            self.measure_bias()
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(UR_ORDER)
        for qk, tk in timed:
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in qk]
            sec = int(tk)
            pt.time_from_start = Duration(sec=sec, nanosec=int((tk - sec) * 1e9))
            traj.points.append(pt)
        goal.trajectory = traj
        if not self._client.wait_for_server(timeout_sec=2.0):
            return out(False, f'{label}: action server not available')
        send = self._client.send_goal_async(goal)
        while not send.done():
            time.sleep(0.005)
        self._goal_handle = send.result()
        if not self._goal_handle.accepted:
            return out(False, f'{label}: goal REJECTED by the controller before any motion. It prints '
                              f'the reason in the ur_control terminal; the usual one after using the '
                              f'pendant is that the External Control program is not running (press '
                              f'Play on the pendant), else the controller is inactive or the '
                              f'trajectory is malformed.')
        result_fut = self._goal_handle.get_result_async()
        contact = None
        # a move AWAY from the surface (retract) must not be cancelled by the force of the
        # contact it is releasing: on a rigid part a stopped pen presses at ~10 N
        abort_force = float(self.param('release_abort_force_n' if away else 'abort_force_n'))
        max_age = float(self.param('max_force_age_s'))
        while not result_fut.done():
            f = self.force_mag()
            age = self.data_age()
            late_data = (not away) and age > max_age
            if self._abort or f > abort_force or late_data or (watch_touch and f > self.touch_force_n):
                q_c = self.current_q()
                self.cancel()
                if self._abort:
                    return out(False, f'{label}: cancelled (abort)')
                if watch_touch and f > self.touch_force_n:
                    # a contact, whatever its size: the pen IS on the surface, the caller must
                    # get the contact to release it (2026-11-30: one first seen above the abort
                    # force was "cancelled", and the pen stayed down)
                    contact = (q_c, f)
                    break
                if late_data and f <= abort_force:
                    return out(False, f'{label}: cancelled (the force reading is {age * 1000:.0f} ms old, from '
                                      f'the {self.source}: a contact would be seen too late)')
                return out(False, f'{label}: cancelled (force {f:.1f} N over the {abort_force:g} N limit, '
                                  f'bias removed). Touching nothing? Then the reading drifts during the '
                                  f'move: check the payload (mass, CoG) on the pendant, zero the sensor '
                                  f'(ros2 service call /io_and_status_controller/zero_ftsensor '
                                  f'std_srvs/srv/Trigger) with the arm still')
            time.sleep(0.002)
        if contact is None:
            res = result_fut.result()
            code = res.result.error_code if res is not None else -99
            ok = code == FollowJointTrajectory.Result.SUCCESSFUL
            return out(ok, f'{label}: {"done" if ok else f"controller error {code}"}')
        # no settling pause: the caller releases the pen (a stopped pen on a rigid part
        # keeps pressing; the joints at the cancel are already the contact record)
        late = contact[1] > float(self.param('abort_force_n'))
        return out(True, f'{label}: contact at {contact[1]:.2f} N'
                         + (' - SEEN LATE (already over the abort force)' if late else ''), contact)
