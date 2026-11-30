"""scripts/table_touchoff.py: what the node does when a descent ends badly (2026-11-30).

That day the force reached the node late, a descent was stopped at 10 N instead of 1.5 N, the
"retract" started from joints where the arm was not, the robot refused it ("Velocity ... is
exceeding the joint velocity limits"), and the run went on with sideways moves while the pen
stood pressed on the table at 12-19 N. The rules tested here: after ANY descent that ends
otherwise than in free air the pen is lifted from where the arm IS, a run that met a force
it does not understand makes no further moves, and no trajectory starts away from the arm.

Needs rclpy (run with the system python after sourcing ROS); the robot is never contacted:
`rtde_ip` is empty and `_execute` is replaced by a script of outcomes.
"""
from __future__ import annotations

import os
import pathlib
import sys
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
os.environ.setdefault("ROS_DOMAIN_ID", "77")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
sys.path.insert(0, str(PKG))
import table_touchoff as touchoff  # noqa: E402
from admittance_control.kinematics import ur5e_fk  # noqa: E402

Q0 = np.array([-0.78, -1.62, -1.03, -2.06, 1.571, -1.64])      # pen roughly down over the table


@pytest.fixture(scope="module")
def node():
    rclpy.init(args=["--ros-args", "-p", "rtde_ip:=''", "-p", "dry_run:=false", "-p", "bias_window_s:=0.01"])
    n = touchoff.TableTouchoff()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _vertical(q):
    """Joints with the pen straight down at the place `q` reaches (the node refuses a tilted start)."""
    from admittance_control.tack_reach import MarkingConfig, solve_on_branch
    T = ur5e_fk(q)
    z = np.array([0.0, 0.0, -1.0]); x = T[:3, 0] - (T[:3, 0] @ z) * z; x /= np.linalg.norm(x)
    T[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    out = solve_on_branch(T, [q], MarkingConfig(home_q=q.copy()), n_random=0)
    assert out is not None
    return out


def _run(node, outcomes):
    """Run the plane mode with `_execute` replaced: `outcomes` maps a label ending to what the
    move returns; anything else succeeds. Returns (the calls made, the service's message)."""
    calls = []
    node._q = _vertical(Q0)
    node._abort = False

    def fake(chain, v, label, watch=False, away=False):
        calls.append(SimpleNamespace(label=label, away=away, watch=watch, start=np.asarray(chain[0], float).copy()))
        for ending, result in outcomes.items():
            if label.endswith(ending):
                return result
        return True, f"{label}: done", None
    node._execute = fake
    try:
        res = node._srv_run(None, SimpleNamespace(success=None, message=""))
    finally:
        del node._execute                                        # the class's own again
    return calls, res.message


def _hit(force, late=False):
    return {"tcp": np.array([-0.5, 0.2, -0.1]), "fk": np.array([-0.5, 0.2, -0.1]), "force": force, "q": Q0, "late": late}


def test_a_descent_stopped_by_force_is_lifted_from_where_the_arm_is_and_the_run_ends(node):
    calls, msg = _run(node, {"0.0 fast": (False, "spot 0.0 fast: cancelled (force 10.3 N)", None)})
    labels = [c.label for c in calls]
    assert labels == ["spot 0 move", "spot 0.0 fast", "spot 0.0 lift", "retract"]     # and nothing after it
    lift, retract = calls[2], calls[3]
    assert lift.away and retract.away                                                  # never held up by the force
    assert np.allclose(lift.start, node._q) and np.allclose(retract.start, node._q)   # from the arm's own joints
    assert "RUN STOPPED" in msg and "spot 1 move" not in msg and "return to start" not in msg


def test_a_contact_seen_late_is_released_and_not_built_on(node):
    late = (True, "spot 0.0 fast: contact at 9.30 N - SEEN LATE (already over the abort force)", _hit(9.3, late=True))
    calls, msg = _run(node, {"0.0 fast": late})
    assert [c.label for c in calls] == ["spot 0 move", "spot 0.0 fast", "spot 0.0 back off", "retract"]
    assert "the force reading is late" in msg and "RUN STOPPED" in msg
    # the same in the slow touch: released, not recorded, the run ends
    calls, msg = _run(node, {"0.0 fast": (True, "spot 0.0 fast: contact at 1.60 N", _hit(1.6)),
                             "0.0 slow": (True, "spot 0.0 slow: contact at 8.80 N - SEEN LATE", _hit(8.8, late=True))})
    assert [c.label for c in calls] == ["spot 0 move", "spot 0.0 fast", "spot 0.0 back off", "spot 0.0 slow",
                                        "spot 0.0 release", "retract"]
    assert "not recorded" in msg and "RUN STOPPED" in msg
    # and a slow descent cancelled by a force (no contact reported at all) is released too
    calls, msg = _run(node, {"0.0 fast": (True, "spot 0.0 fast: contact at 1.60 N", _hit(1.6)),
                             "0.0 slow": (False, "spot 0.0 slow: cancelled (force 9.3 N)", None)})
    assert [c.label for c in calls][-2:] == ["spot 0.0 release", "retract"] and "RUN STOPPED" in msg


def test_a_good_run_touches_every_spot_and_comes_back(node, tmp_path):
    node.set_parameters([rclpy.parameter.Parameter("out", value=str(tmp_path / "plane.json"))])
    spots = iter(range(100))

    def touch(k):
        z = -0.1 + 0.0001 * k
        return {"tcp": np.array([-0.5 + 0.05 * (k % 3), 0.2 + 0.05 * (k // 3), z]), "fk": np.array([-0.5, 0.2, z]),
                "force": 1.55, "q": Q0, "late": False}
    calls = []
    node._q = _vertical(Q0)

    def fake(chain, v, label, watch=False, away=False):
        calls.append(label)
        if label.endswith("fast"):
            return True, f"{label}: contact at 1.60 N", touch(0)
        if label.endswith("slow"):
            return True, f"{label}: contact at 1.55 N", touch(next(spots))
        return True, f"{label}: done", None
    node._execute = fake
    try:
        res = node._srv_run(None, SimpleNamespace(success=None, message=""))
    finally:
        del node._execute
    assert res.success and (tmp_path / "plane.json").is_file()
    assert sum(c.endswith("slow") for c in calls) == 7 and calls[-1] == "return to start"
    assert "RUN STOPPED" not in res.message


def test_no_trajectory_starts_away_from_the_arm(node):
    """A chain whose first point is not where the arm is gets the arm's joints put in front:
    the robot is never asked to be somewhere else at t = 0."""
    node._q = _vertical(Q0)
    node.set_parameters([rclpy.parameter.Parameter("dry_run", value=True)])
    try:
        elsewhere = node._q + np.array([0.0, 0.089, 0.0, 0.0, 0.0, 0.0])           # the 5 deg of 2026-11-30
        ok, msg, _ = node._execute([elsewhere, elsewhere + 0.01], 0.03, "move")
        assert ok and "3 pts" in msg                                                # the arm's joints, then the two
        ok, msg, _ = node._execute([node._q.copy(), node._q + 0.01], 0.03, "move")
        assert ok and "2 pts" in msg                                                # already there: nothing added
        far = node._q + np.array([0.0, 0.5, 0.0, 0.0, 0.0, 0.0])
        ok, msg, _ = node._execute([far, far], 0.03, "move")
        assert not ok and "refused" in msg                                          # 29 deg away is still refused
    finally:
        node.set_parameters([rclpy.parameter.Parameter("dry_run", value=False)])
