"""The shared TrajectoryExecutor (admittance_control/motion.py), without a robot.

Needs rclpy (a sourced ROS shell); skipped otherwise. Everything here runs in the dry
run, where no goal is sent: the gates (joint jump), the pretended position that
`where()` follows, the pretended contact, the force bias and trace, abort, and the
parameter prefix that lets the marking node ('') and the ICP node ('mv_') share it.
"""

from __future__ import annotations

import pathlib
import time
import sys

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from geometry_msgs.msg import WrenchStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402

from admittance_control.motion import PARAMS, TrajectoryExecutor  # noqa: E402

Q0 = np.array([-0.34, -1.44, -1.56, -1.55, 1.94, -0.86])


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture(autouse=True)
def _no_robot(monkeypatch):
    """No test here may reach the robot: the executor's `rtde_ip` default is switched off."""
    monkeypatch.setitem(PARAMS, "rtde_ip", "")


@pytest.fixture
def ex(ros):
    node = Node("test_motion")
    said = []
    e = TrajectoryExecutor(node, prefix="t_", touch_force_n=1.5, say=said.append)
    e.said = said
    yield e
    node.destroy_node()


def _path(q_from, q_to, n=11, T=2.0):
    return [(q_from + s * (q_to - q_from), s * T) for s in np.linspace(0, 1, n)]


def _wrench(e, f):
    m = WrenchStamped()
    m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, f)
    e._on_wrench(m)


def test_parameters_are_declared_with_the_prefix(ex):
    for name, default in PARAMS.items():
        assert ex._node.get_parameter("t_" + name).value == default
    assert ex.dry_run is True


def test_existing_parameters_are_kept(ros):
    node = Node("test_motion_existing")
    node.declare_parameter("dry_run", False)            # the owner declared it first
    e = TrajectoryExecutor(node)
    assert e.dry_run is False
    node.destroy_node()


def test_dry_run_moves_the_pretended_arm(ex):
    assert ex.where() is None
    ok, msg = ex.execute(_path(Q0, Q0), "x")
    assert not ok and "no joint states" in msg
    ex.set_sim(Q0)
    q1 = Q0 + 0.2
    ok, msg = ex.execute(_path(Q0, q1), "transit")
    assert ok and "dry run" in msg and ex.said and "transit" in ex.said[-1]
    assert np.allclose(ex.where(), q1)


def test_joint_jump_is_refused(ex):
    ex.set_sim(Q0)
    ok, msg = ex.execute(_path(Q0 + 0.5, Q0 + 0.6), "far")
    assert not ok and "refused" in msg
    assert np.allclose(ex.where(), Q0)                  # nothing pretended to move


def test_dry_run_contact_at_the_given_fraction(ex):
    ex.set_sim(Q0)
    timed = _path(Q0, Q0 + 0.1, n=11)
    ok, msg, contact = ex.execute(timed, "descent", watch_touch=True, want_contact=True,
                                  sim_contact_fraction=0.5)
    assert ok and contact is not None
    q_c, f = contact
    assert np.allclose(q_c, timed[5][0]) and f == pytest.approx(1.5)
    assert np.allclose(ex.where(), timed[5][0])


def test_force_bias_and_trace(ex):
    _wrench(ex, [1.0, -2.0, 3.0])                       # a constant offset (the tool's weight)
    ex.measure_bias(window_s=0.02)
    assert ex.force_mag() == pytest.approx(0.0, abs=1e-9)
    ex.start_trace()
    _wrench(ex, [1.0, -2.0, 5.0])
    _wrench(ex, [1.0, -2.0, 4.0])
    trace = ex.stop_trace()
    assert trace.shape == (2, 3) and np.allclose(trace[:, 2], [2.0, 1.0])
    assert ex.force_mag() == pytest.approx(1.0)
    assert np.allclose(ex.force_vector(), [0.0, 0.0, 1.0])
    assert ex.stop_trace().shape == (0, 3)              # tracing is off again


def test_abort_flag(ex):
    assert not ex.aborted
    ex.abort()                                           # no goal running: just the flag
    assert ex.aborted
    ex.clear_abort()
    assert not ex.aborted


# ---------------------------------------------------------------- time_path (TOTG) -----
def _fake_totg(node, name):
    """A stand-in for totg_service_node: linear resampling of the waypoints at 0.1 rad/s."""
    from admittance_control.motion import ComputeTOTG

    def handle(req, res):
        n = req.num_joints
        q = np.asarray(req.waypoints_flat, float).reshape(-1, n)
        dense = [q[0]]
        for a, b in zip(q[:-1], q[1:]):
            k = max(1, int(np.ceil(np.abs(b - a).max() / 0.01)))
            dense += [a + (b - a) * (i / k) for i in range(1, k + 1)]
        res.timed_positions_flat = [float(v) for p in dense for v in p]
        res.timed_velocities_flat = [0.0] * (len(dense) * n)
        res.timestamps = [0.1 * i for i in range(len(dense))]
        res.num_output_points = len(dense)
        res.success = True
        return res
    return node.create_service(ComputeTOTG, name, handle)


@pytest.fixture
def totg_ex(ros):
    import threading

    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from admittance_control.motion import ComputeTOTG
    if ComputeTOTG is None:
        pytest.skip("ComputeTOTG not built")
    server = Node("fake_totg")
    _fake_totg(server, "/test_fake_totg")
    client = Node("test_motion_totg",
                  parameter_overrides=[Parameter("t_totg_service", value="/test_fake_totg")])
    e = TrajectoryExecutor(client, prefix="t_", say=lambda s: None)
    exe = MultiThreadedExecutor(num_threads=2)
    exe.add_node(server); exe.add_node(client)
    th = threading.Thread(target=exe.spin, daemon=True); th.start()
    yield e
    exe.shutdown(); server.destroy_node(); client.destroy_node()


def test_time_path_uses_totg_when_it_answers(totg_ex):
    path = [Q0, Q0 + np.array([0.2, 0, 0, 0, 0, 0]), Q0 + np.array([0.2, 0.1, 0, 0, 0, 0])]
    timed, src = totg_ex.time_path(path, 0.3, 0.5, is_valid=lambda q: True)
    assert src == "TOTG"
    assert np.allclose(timed[0][0], path[0]) and np.allclose(timed[-1][0], path[-1])
    assert len(timed) >= 31 and timed[-1][1] == pytest.approx(0.1 * (len(timed) - 1))   # the server's samples


def test_time_path_falls_back_when_blending_leaves_free_space(totg_ex):
    path = [Q0, Q0 + np.array([0.2, 0, 0, 0, 0, 0])]
    timed, src = totg_ex.time_path(path, 0.3, 0.5, is_valid=lambda q: q[0] < Q0[0] + 0.1)
    assert src.startswith("trapezoid (TOTG blending left free space")
    from admittance_control.marking import time_trapezoid
    assert [t for _, t in timed] == [t for _, t in time_trapezoid(path, 0.3, 0.5)]


def test_time_path_without_the_service_is_a_trapezoid(ros):
    from rclpy.parameter import Parameter
    node = Node("test_motion_nototg",
                parameter_overrides=[Parameter("t_totg_service", value="/no_such_totg")])
    e = TrajectoryExecutor(node, prefix="t_", say=lambda s: None)
    timed, src = e.time_path([Q0, Q0 + 0.1], 0.3, 0.5)
    assert src.startswith("trapezoid") and timed[-1][1] > 0
    node.destroy_node()


# ------------------------------------------------- real moves against a stand-in arm -----
class _Arm:
    """A stand-in for the robot's trajectory controller: it accepts any goal and runs it until
    it is cancelled or `duration` has passed. The test feeds the joints and the force."""

    def __init__(self, ros):
        import threading
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionServer, CancelResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        self.node = Node("stand_in_arm")
        self.duration = 1.5
        self.cancelled = 0

        def run(handle):
            import time
            t0 = time.monotonic()
            while time.monotonic() - t0 < self.duration:
                if handle.is_cancel_requested:
                    self.cancelled += 1
                    handle.canceled()
                    return FollowJointTrajectory.Result()
                time.sleep(0.005)
            handle.succeed()
            return FollowJointTrajectory.Result()
        self.server = ActionServer(self.node, FollowJointTrajectory, "/t_arm/follow", run,
                                   cancel_callback=lambda h: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.client_node = Node("test_motion_moves")
        self.client_node.declare_parameter("t_action", "/t_arm/follow")
        self.client_node.declare_parameter("t_dry_run", False)
        self.e = TrajectoryExecutor(self.client_node, prefix="t_", touch_force_n=1.5, say=lambda s: None)
        self.e._q = Q0.copy()
        self.exec = MultiThreadedExecutor(num_threads=4)
        self.exec.add_node(self.node); self.exec.add_node(self.client_node)
        self.thread = threading.Thread(target=self.exec.spin, daemon=True)
        self.thread.start()

    def close(self):
        self.exec.shutdown()
        self.node.destroy_node(); self.client_node.destroy_node()

    def move(self, forces, **kw):
        """Run one move while the force follows `forces`: [(seconds from the start, F or None)],
        None = the force topic falls silent from then on."""
        import threading, time
        stop = threading.Event()

        def feed():
            t0 = time.monotonic()
            while not stop.is_set():
                t = time.monotonic() - t0
                f = [f for ts, f in forces if ts <= t][-1]
                if f is not None:
                    _wrench(self.e, f)
                time.sleep(0.004)
        th = threading.Thread(target=feed, daemon=True)
        th.start()
        time.sleep(0.05)
        try:
            return self.e.execute(_path(Q0, Q0 + 0.05), "move", **kw)
        finally:
            stop.set(); th.join()


@pytest.fixture
def arm(ros):
    a = _Arm(ros)
    yield a
    a.close()


def test_a_contact_first_seen_above_the_abort_force_is_still_a_contact(arm):
    """2026-11-30: the force reached the node late, the first reading over 1.5 N was already
    over the 8 N abort limit, the move was 'cancelled' instead of 'contact', and the pen was
    left pressed. The caller must get the contact, to release it."""
    ok, msg, contact = arm.move([(0.0, [0, 0, 0.0]), (0.3, [0, 0, 10.3])], watch_touch=True, want_contact=True)
    assert ok and contact is not None and contact[1] == pytest.approx(10.3)
    assert "SEEN LATE" in msg and arm.cancelled == 1
    # an ordinary contact is not marked
    ok, msg, contact = arm.move([(0.0, [0, 0, 0.0]), (0.3, [0, 0, 1.7])], watch_touch=True, want_contact=True)
    assert ok and contact[1] == pytest.approx(1.7) and "SEEN LATE" not in msg


def test_a_force_over_the_limit_stops_a_move_that_is_not_watching(arm):
    ok, msg = arm.move([(0.0, [0, 0, 0.0]), (0.3, [0, 0, 10.3])])
    assert not ok and "force 10.3 N" in msg and arm.cancelled == 1
    # a move AWAY from a contact is not stopped by it
    arm.duration = 0.6
    ok, msg = arm.move([(0.0, [0, 0, 0.0]), (0.2, [0, 0, 10.3])], away=True)
    assert ok and arm.cancelled == 1


def test_a_move_toward_a_surface_stops_when_the_force_goes_stale(arm):
    """The force topic falls silent mid-move (the node cannot keep up): the move is cancelled
    after max_force_age_s; a move away is not, and a setup that never had a force topic (a
    simulation) is not held up at all."""
    ok, msg, contact = arm.move([(0.0, [0, 0, 0.0]), (0.3, None)], watch_touch=True, want_contact=True)
    assert not ok and contact is None and "ms old" in msg and "topics" in msg
    arm.duration = 0.6
    ok, msg = arm.move([(0.0, [0, 0, 0.0]), (0.2, None)], away=True)
    assert ok
    arm.e._force_rx = 0.0                                       # as if no wrench had ever arrived
    ok, msg = arm.move([(0.0, None)])
    assert ok and arm.e.data_age() == 0.0


class _DeadThenAliveRtde:
    """The robot interface after the robot restarted: it keeps answering with the last
    values and a clock that stands still, until it is reconnected."""

    def __init__(self):
        self.alive, self.t, self.reconnects = False, 100.0, 0

    def getActualQ(self):
        return [0.0, -1.5, 1.5, 0.0, 0.0, 0.0]

    def getActualTCPPose(self):
        return [0.3, 0.0, 0.3, 0.0, 0.0, 0.0]

    def getActualTCPForce(self):
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    def getTimestamp(self):
        if self.alive:
            self.t += 0.002
        return self.t

    def reconnect(self):
        self.reconnects += 1
        self.alive = True
        return True


def test_a_dead_connection_to_the_robot_is_renewed(ex, monkeypatch):
    """2026-12-17: the robot was restarted while the nodes ran. Their RTDE connection was
    dead, the library kept returning the last values, and every move was cancelled within
    milliseconds as "the force reading is too old" until the nodes were restarted."""
    from admittance_control import motion
    monkeypatch.setattr(motion, "RTDE_DEAD_S", 0.05)
    monkeypatch.setattr(motion, "RTDE_RETRY_S", 0.05)
    fake = _DeadThenAliveRtde()
    ex._rtde, ex._drop_subs = fake, False
    ex._read_rtde()                                   # the first reading: the clock's value is new
    assert ex.data_age() < 0.05 and fake.reconnects == 0
    time.sleep(0.12)
    ex._read_rtde()                                   # the clock has not moved: dead -> renewed
    assert fake.reconnects == 1 and any("dead" in s for s in ex.said)
    ex._read_rtde()
    assert ex.data_age() < 0.05                       # readings are fresh again
    time.sleep(0.12)
    ex._read_rtde()
    assert fake.reconnects == 1                       # a live connection is left alone
