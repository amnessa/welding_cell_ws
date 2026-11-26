"""admittance_control/active_tcp.py: the pen tip is the TCP active on the robot.

The UR driver publishes the controller's TCP pose in its own `base` frame; taken back
through the flange pose from the joints it must give the pendant's TCP in tool0, at any arm
pose. The tool model then carries that tip (and its pen capsule follows), a session without
the robot gets the one stored by the last real session, and a test never does.
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from admittance_control import active_tcp as atcp  # noqa: E402
from admittance_control.kinematics import ur5e_fk  # noqa: E402
from admittance_control.tool_model import load_tool_model  # noqa: E402

TYPED = np.array([0.00107, -0.00135, 0.18091])            # pen_tool.json
ACTIVE = np.array([0.00064, -0.00090, 0.18063])           # what the robot said on 2026-11-26


def _controller_tcp_pose(q, tip):
    """What the driver publishes: base (= base_link turned 180 deg about z) <- TCP."""
    D = np.eye(4); D[:3, 3] = tip
    return np.diag([-1.0, -1.0, 1.0, 1.0]) @ ur5e_fk(q) @ D


def test_the_active_tcp_is_recovered_at_any_arm_pose():
    rng = np.random.default_rng(0)
    samples = []
    for _ in range(8):
        q = rng.uniform(-2.5, 2.5, 6)
        D = atcp.tcp_in_tool0(ur5e_fk(q), _controller_tcp_pose(q, ACTIVE), "base")
        assert np.allclose(D[:3, 3], ACTIVE, atol=1e-12) and np.allclose(D[:3, :3], np.eye(3), atol=1e-12)
        samples.append(D)
    s = atcp.summarise(samples)
    assert np.allclose(s["tip_tool0_m"], ACTIVE) and s["spread_mm"] < 1e-6 and s["rotation_deg"] < 1e-6
    # a pose already in base_link is not turned again
    q = rng.uniform(-2.5, 2.5, 6); D = np.eye(4); D[:3, 3] = ACTIVE
    assert np.allclose(atcp.tcp_in_tool0(ur5e_fk(q), ur5e_fk(q) @ D, "base_link")[:3, 3], ACTIVE)
    # forgetting the 180 deg turn is not a small error: it must not pass for the TCP
    wrong = atcp.tcp_in_tool0(ur5e_fk(q), _controller_tcp_pose(q, ACTIVE), "base_link")
    assert np.linalg.norm(wrong[:3, 3] - ACTIVE) > 0.1


def test_readings_taken_while_the_arm_moves_show_as_spread():
    """The TCP pose and the joints are two messages; with the arm moving they describe two
    instants, and the readings scatter. The node refuses above 0.3 mm."""
    q = np.array([0.3, -1.4, 1.6, -1.8, -1.5, 0.2])
    still = [atcp.tcp_in_tool0(ur5e_fk(q), _controller_tcp_pose(q, ACTIVE)) for _ in range(5)]
    moving = [atcp.tcp_in_tool0(ur5e_fk(q), _controller_tcp_pose(q + k * np.array([0.002, 0, 0, 0, 0, 0]), ACTIVE))
              for k in range(5)]
    assert atcp.summarise(still)["spread_mm"] < 1e-6 < 0.3 < atcp.summarise(moving)["spread_mm"]


def test_the_stored_tcp_survives_a_session_and_moves_the_pen_with_it(tmp_path):
    f = tmp_path / "active_tcp.json"
    assert atcp.load_active_tcp(f) is None
    atcp.save_active_tcp(ACTIVE, f, source="test")
    stored = atcp.load_active_tcp(f)
    assert np.allclose(stored["tip_tool0_m"], ACTIVE) and stored["source"] == "test" and "read" in stored
    assert atcp.difference_mm(TYPED, ACTIVE) == pytest.approx(0.68, abs=0.01)

    typed = load_tool_model()                                   # a test never sees a robot's TCP
    assert np.allclose(typed.tip_tool0, TYPED) and "typed" in typed.source["tip_source"]
    tool = load_tool_model(active_tcp=f)
    assert np.allclose(tool.tip_tool0, ACTIVE) and "robot" in tool.source["tip_source"]
    pen = next(p for p in tool.primitives if p["name"] == "pen")
    assert np.allclose(pen["p1"], ACTIVE - [0, 0, pen["radius"]])           # the cap ends at the tip
    assert np.allclose(next(p for p in typed.primitives if p["name"] == "pen")["p1"], TYPED - [0, 0, pen["radius"]])
    others = [(a["name"], b["name"]) for a, b in zip(typed.primitives, tool.primitives) if a["name"] != "pen"]
    assert all(a == b for a, b in others) and len(tool.primitives) == len(typed.primitives)
    # no stored TCP: the typed one, without complaint (a machine that never saw the robot)
    assert np.allclose(load_tool_model(active_tcp=tmp_path / "none.json").tip_tool0, TYPED)


def test_the_tip_moves_where_the_flange_has_to_stand():
    """Same tack point, other tip: tool0 moves by exactly the tip's change."""
    typed = load_tool_model(); tool = typed.with_tip(ACTIVE, "test")
    point, axis = np.array([0.4, 0.1, 0.02]), np.array([0.0, 0.0, -1.0])
    A, B = typed.T_tool0_for_tip(point, axis), tool.T_tool0_for_tip(point, axis)
    assert np.allclose(typed.tip_in(A), point) and np.allclose(tool.tip_in(B), point)
    assert np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000 == pytest.approx(atcp.difference_mm(TYPED, ACTIVE), abs=1e-6)
