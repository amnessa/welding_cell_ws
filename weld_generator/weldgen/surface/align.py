"""Metric table frame for a COLMAP sparse model, from the ChArUco boards on the table.

SfM fixes a scene up to a similarity. The boards' marker corners, seen in many frames, are
triangulated in the SfM frame and fitted to the board's measured layout (Umeyama): that gives
the scale and a frame with x, y in the board plane and z up, in mm. The second board is not
used for the fit - its corners, mapped into the frame, are the check: their mutual distances
against the caliper sizes say how good the scale is away from the first board.

Pixel convention: OpenCV's (the centre of the first pixel is (0, 0)); COLMAP's principal point
is half a pixel larger.
"""
from __future__ import annotations

import cv2
import numpy as np

from .boards import detect_boards


def colmap_cameras(rec) -> tuple[np.ndarray, np.ndarray, dict]:
    """(K, dist, {image name: (R, t)}) of a single-camera OPENCV / SIMPLE_RADIAL / PINHOLE model;
    x_cam = R X_sfm + t, K in the OpenCV pixel convention."""
    cam = next(iter(rec.cameras.values()))
    p = np.asarray(cam.params, float); model = cam.model.name
    if model == "OPENCV":
        fx, fy, cx, cy, k1, k2, p1, p2 = p; dist = np.array([k1, k2, p1, p2, 0.0])
    elif model == "SIMPLE_RADIAL":
        f, cx, cy, k1 = p; fx = fy = f; dist = np.array([k1, 0.0, 0.0, 0.0, 0.0])
    elif model == "PINHOLE":
        fx, fy, cx, cy = p; dist = np.zeros(5)
    else:
        raise ValueError(f"camera model {model} is not handled")
    K = np.array([[fx, 0.0, cx - 0.5], [0.0, fy, cy - 0.5], [0.0, 0.0, 1.0]])
    poses = {}
    for im in rec.images.values():
        if not im.has_pose:
            continue
        T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
        poses[im.name] = (np.asarray(T.rotation.matrix(), float), np.asarray(T.translation, float))
    return K, dist, poses


def triangulate(obs: list[tuple[np.ndarray, np.ndarray, np.ndarray]]) -> tuple[np.ndarray, float]:
    """Linear multi-view triangulation. obs: (R, t, normalised image point (2,)).
    Returns (X, rms angular residual in normalised units)."""
    A = []
    for R, t, x in obs:
        P = np.hstack([R, t[:, None]])
        A.append(x[0] * P[2] - P[0]); A.append(x[1] * P[2] - P[1])
    _, _, Vt = np.linalg.svd(np.asarray(A))
    X = Vt[-1, :3] / Vt[-1, 3]
    res = []
    for R, t, x in obs:
        pc = R @ X + t
        res.append(np.sum((pc[:2] / pc[2] - x) ** 2) if pc[2] > 0 else 1.0)
    return X, float(np.sqrt(np.mean(res)))


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Least-squares similarity dst = s R src + t."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S, D = src - mu_s, dst - mu_d
    U, sig, Vt = np.linalg.svd(D.T @ S / len(src))
    E = np.eye(3); E[2, 2] = np.sign(np.linalg.det(U) * np.linalg.det(Vt))
    R = U @ E @ Vt
    s = float(np.trace(np.diag(sig) @ E) / np.mean(np.sum(S ** 2, axis=1)))
    return s, R, mu_d - s * R @ mu_s


def board_points_sfm(image_dir, K, dist, poses, boards, min_views: int = 4, max_res: float = 0.004):
    """Triangulated marker corners per board: {board: {(marker id, corner): X_sfm}} and the
    number of frames each board was read in."""
    obs: dict = {}; frames = {n: 0 for n in boards}
    for name, (R, t) in sorted(poses.items()):
        im = cv2.imread(str(image_dir / name))
        for bname, markers in detect_boards(im, boards).items():
            frames[bname] += 1
            for mid, c in markers.items():
                xn = cv2.undistortPoints(c.reshape(-1, 1, 2).astype(np.float64), K, dist).reshape(4, 2)
                for k in range(4):
                    obs.setdefault(bname, {}).setdefault((mid, k), []).append((R, t, xn[k]))
    pts: dict = {}
    for bname, d in obs.items():
        for key, o in d.items():
            if len(o) < min_views:
                continue
            X, res = triangulate(o)
            if res < max_res:
                pts.setdefault(bname, {})[key] = X
    return pts, frames


def table_frame(rec, image_dir, boards, primary: str = "6x5") -> dict:
    """The similarity SfM -> table (mm, z up, origin and axes those of the primary board) and
    its checks. X_table = s * R @ X_sfm + t."""
    K, dist, poses = colmap_cameras(rec)
    pts, frames = board_points_sfm(image_dir, K, dist, poses, boards)
    if primary not in pts or len(pts[primary]) < 12:
        other = [b for b in pts if b != primary and len(pts[b]) >= 12]
        if not other:
            raise RuntimeError(f"no board has 12 triangulated corners (frames read: {frames})")
        primary = other[0]
    keys = sorted(pts[primary])
    src = np.array([pts[primary][k] for k in keys])
    dst = np.array([boards[primary]["corners_mm"][m][c] for m, c in keys])
    s, R, t = umeyama(src, dst)
    res = np.linalg.norm((s * (R @ src.T).T + t) - dst, axis=1)
    keep = res < max(3.0 * np.median(res), 0.5)                      # one refit without the worst corners
    s, R, t = umeyama(src[keep], dst[keep])
    res = np.linalg.norm((s * (R @ src[keep].T).T + t) - dst[keep], axis=1)
    centres = np.array([-(Rc.T @ tc) for Rc, tc in poses.values()])
    F = np.eye(3)
    if np.median((s * (R @ centres.T).T + t)[:, 2]) < 0:             # cameras must be above the board
        F = np.diag([1.0, -1.0, -1.0]); R, t = F @ R, F @ t

    def rect(b):                                                     # a board's outline in ITS frame, mm
        w, h = boards[b]["size_mm"]
        return np.array([[0.0, 0.0, 0.0], [w, 0.0, 0.0], [w, h, 0.0], [0.0, h, 0.0]])
    out = {"scale_mm_per_unit": s, "R": R, "t": t, "primary": primary, "frames_read": frames,
           "primary_corners": int(keep.sum()), "primary_rms_mm": float(np.sqrt(np.mean(res ** 2))),
           "primary_max_mm": float(res.max()), "K": K, "dist": dist, "poses": poses, "checks": {},
           # where the boards lie on the table (table frame, mm): they are not table top to stand on
           "board_outlines_mm": {primary: (rect(primary) @ F.T)[:, :2].tolist()}}
    for bname, d in pts.items():
        if bname == primary or len(d) < 8:
            continue
        keys = sorted(d)
        got = s * (R @ np.array([d[k] for k in keys]).T).T + t
        want = np.array([boards[bname]["corners_mm"][m][c] for m, c in keys])
        i, j = np.triu_indices(len(keys), 1)
        dg = np.linalg.norm(got[i] - got[j], axis=1); dw = np.linalg.norm(want[i] - want[j], axis=1)
        far = dw > 0.5 * dw.max()                                    # long baselines carry the scale
        sb, Rb, tb = umeyama(want, got)                              # the board's own plane in the table frame
        out["board_outlines_mm"][bname] = (sb * (Rb @ rect(bname).T).T + tb)[:, :2].tolist()
        normal = Rb[:, 2] * np.sign(Rb[2, 2])
        out["checks"][bname] = {
            "corners": len(keys), "scale_ratio": float(np.median(dg[far] / dw[far])),
            "distance_rms_mm": float(np.sqrt(np.mean((dg - dw) ** 2))),
            "height_above_primary_plane_mm": float(np.median(got[:, 2])),
            "tilt_to_primary_deg": float(np.degrees(np.arccos(np.clip(normal[2], -1, 1)))),
            "centre_mm": [float(v) for v in got.mean(0)]}
    return out
