"""The tool centre point that is ACTIVE on the robot, and its memory between sessions.

The pen tip is whatever TCP the pendant's own calibration set, and that changes with every
pen (and with the torch that will replace it). `config/pen_tool.json` holds a typed copy,
which goes stale: on 2026-11-26 it was 0.7 mm from the robot's.

    with the real robot (the UR driver running)
        the driver publishes the controller's TCP pose; taken back through the flange pose
        from the joints, it gives the TCP in tool0. The nodes use THAT, and store it.
    with only the simulation
        nothing publishes a TCP, so the nodes use the one stored by the last real session
        (`notebooks/active_tcp.json`), or `pen_tool.json` when none was ever read.

Nothing here imports ROS. The hand-eye calibration does not use any of this: the camera is
on the flange, so a pen change never touches it.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
ACTIVE_TCP_FILE = PACKAGE_ROOT / "notebooks" / "active_tcp.json"
#: a stored and a read TCP closer than this are the same TCP (the reading's own noise)
SAME_TCP_M = 5e-5


def _rotvec(R: np.ndarray) -> np.ndarray:
    c = np.clip((np.trace(R) - 1) / 2, -1, 1); th = np.arccos(c)
    if th < 1e-9:
        return np.zeros(3)
    return th / (2 * np.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def tcp_in_tool0(T_base_link_tool0: np.ndarray, T_frame_tcp: np.ndarray, frame_id: str = "base") -> np.ndarray:
    """The controller's TCP seen from tool0 (4x4): `T_base_link_tool0` is the flange from the
    joints (the calibrated chain the nodes use), `T_frame_tcp` the TCP pose the driver's
    `tcp_pose_broadcaster` publishes in `frame_id`. The UR `base` frame is base_link turned
    180 deg about z (ur_description); a pose already in base_link is used as it is."""
    T = np.asarray(T_frame_tcp, float)
    if frame_id != "base_link":
        T = np.diag([-1.0, -1.0, 1.0, 1.0]) @ T
    return np.linalg.inv(np.asarray(T_base_link_tool0, float)) @ T


def summarise(samples: list[np.ndarray]) -> dict[str, Any] | None:
    """Several `tcp_in_tool0` readings -> the TCP (median position), the spread of the
    readings (mm, the largest axis range: large means the arm was moving) and the TCP's own
    rotation against tool0 (deg; the pen model assumes none)."""
    if not samples:
        return None
    P = np.array([np.asarray(D)[:3, 3] for D in samples])
    rot = float(np.degrees(np.linalg.norm(_rotvec(np.asarray(samples[-1])[:3, :3]))))
    return {"tip_tool0_m": np.median(P, axis=0), "spread_mm": float(np.ptp(P, axis=0).max() * 1000),
            "rotation_deg": rot, "n": len(samples)}


def load_active_tcp(path: str | Path | None = None) -> dict[str, Any] | None:
    """The TCP stored by the last real session, or None."""
    p = Path(path) if path else ACTIVE_TCP_FILE
    if not p.is_file():
        return None
    doc = json.loads(p.read_text())
    doc["tip_tool0_m"] = np.asarray(doc["tip_tool0_m"], float)
    doc["file"] = str(p)
    return doc


def save_active_tcp(tip_tool0_m, path: str | Path | None = None, **meta: Any) -> Path:
    p = Path(path) if path else ACTIVE_TCP_FILE
    p.parent.mkdir(parents=True, exist_ok=True)
    doc = {"_comment": "the TCP active on the robot when a node last read it from the UR driver "
                       "(admittance_control/active_tcp.py); used when only the simulation runs",
           "tip_tool0_m": [float(v) for v in np.asarray(tip_tool0_m, float)],
           "read": time.strftime("%Y-%m-%d %H:%M:%S"), **meta}
    p.write_text(json.dumps(doc, indent=1))
    return p


def difference_mm(a, b) -> float:
    return float(np.linalg.norm(np.asarray(a, float) - np.asarray(b, float)) * 1000.0)


def describe(tip) -> str:
    x, y, z = np.asarray(tip, float) * 1000.0
    return f"({x:.2f}, {y:.2f}, {z:.2f}) mm"
