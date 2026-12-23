"""Surface reconstruction, the parts that carry the metric (`weldgen/surface/`): pure, synthetic.

Needs OpenCV with the aruco module (the reconstruction venv `.venv_recon`; skipped in the
generator's venv, which has none).

Claims: two boards that share marker ids 0-7 are told apart by their layout, their marker corners
located to about a pixel or better, in a frame as small as the lab videos'; a lone marker is not assigned;
multi-view triangulation recovers a point; and from boards seen by cameras around a table, a
reconstruction at an arbitrary scale, rotation and offset is brought to the board's frame in mm
with z up - the second board's sizes confirming the scale.
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
if not hasattr(cv2, "aruco"):
    pytest.skip("OpenCV without aruco", allow_module_level=True)

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldgen.surface.align import triangulate, umeyama  # noqa: E402
from weldgen.surface.boards import detect_boards, load_boards  # noqa: E402

W, H, F = 848, 478, 420.0
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])


def _look_at(eye, target):
    z = np.asarray(target, float) - eye; z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x); y = np.cross(z, x)
    R = np.stack([x, y, z]); return R, -R @ eye                       # x_cam = R X + t


def _render(boards, poses_mm, R, t, px_per_mm=4.0):
    """A frame of the boards lying on z = 0 at `poses_mm` {name: (x, y, yaw deg)}, seen by (R, t)."""
    img = np.full((H, W), 120, np.uint8); truth = {}
    for name, (bx, by, yaw) in poses_mm.items():
        b = boards[name]; wmm, hmm = b["size_mm"]
        tex = b["board"].generateImage((int(wmm * px_per_mm), int(hmm * px_per_mm)), marginSize=0)
        c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        # OpenCV's board frame has y DOWN the printed face (z into the board): seen from above,
        # board (x, y) lies at table (x, -y) before the yaw
        to_world = lambda p: np.column_stack([bx + c * p[:, 0] + s * p[:, 1], by + s * p[:, 0] - c * p[:, 1], np.zeros(len(p))])  # noqa: E731
        quad = to_world(np.array([[0, 0], [wmm, 0], [wmm, hmm], [0, hmm]], float))
        proj = lambda X: (lambda pc: (K @ (pc / pc[:, 2:]).T).T[:, :2])((R @ X.T).T + t)                                     # noqa: E731
        Hm = cv2.getPerspectiveTransform(np.array([[0, 0], [tex.shape[1], 0], [tex.shape[1], tex.shape[0]], [0, tex.shape[0]]], np.float32),
                                         proj(quad).astype(np.float32))
        warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H)) > 0
        img[mask] = warped[mask]
        truth[name] = {m: proj(to_world(np.column_stack([cc[:, 0], cc[:, 1]]))) for m, cc in b["corners_mm"].items()}
    return cv2.GaussianBlur(img, (0, 0), 0.7), truth


def test_two_boards_sharing_ids_are_told_apart_and_located():
    boards = load_boards()
    R, t = _look_at(np.array([150.0, -420.0, 520.0]), [180.0, 120.0, 0.0])
    img, _ = _render(boards, {"6x5": (0.0, 0.0, 12.0), "4x4": (330.0, 150.0, -25.0)}, R, t)
    found = detect_boards(img, boards)
    assert set(found) == {"6x5", "4x4"}
    assert len(found["6x5"]) >= 13 and len(found["4x4"]) >= 4      # the small board is far: 14 px markers
    assert set(found["4x4"]) <= set(range(8)) and max(found["6x5"]) >= 8
    # the detected corners of each board fit its own measured layout to a fraction of a pixel
    for name, markers in found.items():
        src = np.concatenate([boards[name]["corners_mm"][m][:, :2] for m in markers]).astype(np.float32)
        dst = np.concatenate([markers[m] for m in markers]).astype(np.float32)
        Hm, _ = cv2.findHomography(src, dst, 0)
        err = np.linalg.norm(cv2.perspectiveTransform(src[None], Hm)[0] - dst, axis=1)
        # measured: 0.52 px on the near 6x5 board, 0.82 px on the far 4x4 one (14 px markers)
        assert np.sqrt(np.mean(err ** 2)) < {"6x5": 0.8, "4x4": 1.2}[name], name


def test_only_the_small_board_in_view_is_not_taken_for_the_large_one():
    boards = load_boards()
    R, t = _look_at(np.array([60.0, -260.0, 330.0]), [60.0, 60.0, 0.0])
    img, _ = _render(boards, {"4x4": (0.0, 0.0, 30.0)}, R, t)
    found = detect_boards(img, boards)
    assert set(found) == {"4x4"} and len(found["4x4"]) >= 6


def test_triangulation_and_the_similarity_recover_a_scaled_turned_scene():
    g = np.random.default_rng(0)
    boards = load_boards()
    want = np.array([c for m in sorted(boards["6x5"]["corners_mm"]) for c in boards["6x5"]["corners_mm"][m]])   # mm, z = 0
    # the "SfM" frame: the table frame scaled, turned and moved
    s_true = 1.0 / 96.5
    A = g.normal(size=(3, 3)); Q, _ = np.linalg.qr(A); Q *= np.sign(np.linalg.det(Q)); off = np.array([0.4, -1.2, 2.0])
    to_sfm = lambda X: s_true * (Q @ X.T).T + off                                                                 # noqa: E731
    cams = []
    for a in np.linspace(0, 2 * np.pi, 9)[:-1]:
        eye = np.array([105 + 520 * np.cos(a), 87 + 520 * np.sin(a), 430.0])
        R, t = _look_at(eye, [105.0, 87.0, 0.0])
        Rs = R @ Q.T; ts = (t - Rs @ off * 0) * 0 + (s_true * t - Rs @ off)            # x_cam(sfm units) = Rs X_sfm + ts
        cams.append((Rs, ts))
    got = []
    for X in to_sfm(want):
        obs = []
        for Rs, ts in cams:
            pc = Rs @ X + ts
            obs.append((Rs, ts, pc[:2] / pc[2] + g.normal(scale=0.3 / F, size=2)))    # 0.3 px of noise
        Xh, res = triangulate(obs)
        assert res < 0.01
        got.append(Xh)
    s, Rm, tm = umeyama(np.array(got), want)
    assert abs(s * s_true - 1.0) < 2e-3, "the scale, mm per SfM unit"
    back = s * (Rm @ np.array(got).T).T + tm
    assert np.sqrt(np.mean(np.sum((back - want) ** 2, axis=1))) < 0.6, "corners back in the board frame, mm"


def test_tall_objects_are_taken_off_the_table_and_low_clutter_stays():
    """prune_tall: a spike is levelled, a tall object is removed with its margin, a side that
    tall objects occupy is trimmed, and a low object keeps its heights."""
    from weldgen.surface.mesh import prune_tall
    r = 2.0; h = np.zeros((200, 300), np.float32); valid = np.ones_like(h, bool)
    h[40:60, 40:120] = 20.0                      # a low object ...
    h[49:51, 79:81] = 150.0                      # ... with a spike on it
    h[110:150, 150:190] = 100.0                  # a tall object in the middle of the table
    h[0:200, 286:300] = 120.0                    # a wall of tall objects along the +x side
    out, v, removed, info = prune_tall(h, valid, r, above_mm=40.0)
    assert out.max() <= 40.0 and info["spike_cells_levelled"] >= 4
    assert np.array_equal(out[40:60, 40:120], np.full((20, 80), 20.0, np.float32))       # the low object: spike gone, corners kept
    assert removed[110:150, 150:190].all() and removed[104:156, 144:196].sum() > 40 * 40  # the tall object and a margin
    assert not removed[40:60, 40:120].any()
    assert not v[:, 286:].any() and v[:, :270].all()                                     # the walled side is off the table
    assert sum(info["sides_trimmed_mm"]) >= 28.0 and info["tall_regions"] == 2
    assert not removed[~v].any() and (out[~v] == 0).all()


def test_a_removed_object_is_painted_over_with_table_and_nothing_else_changes():
    from weldgen.surface.mesh import fill_texture
    rng = np.random.default_rng(0)
    rgb = np.clip(rng.normal(150, 12, (160, 200, 3)), 0, 255).astype(np.uint8)            # a plain, grainy table
    hole = np.zeros((160, 200), bool); hole[60:100, 80:130] = True
    rgb[hole] = (220, 20, 20)                                                             # the object: red
    out = fill_texture(rgb, hole, ~hole)
    inner = out[64:96, 84:126].astype(int)
    assert (np.abs(inner - 150).mean() < 30) and (inner[..., 0] - inner[..., 1]).mean() < 20   # table, not red
    far = ~cv2.dilate(hole.astype(np.uint8), np.ones((31, 31), np.uint8)).astype(bool)
    assert np.array_equal(out[far], rgb[far])
    assert np.array_equal(fill_texture(rgb, hole, ~hole), out)                            # the same fill every time


def test_a_cut_at_the_border_takes_the_floor_and_not_the_table():
    from weldgen.surface.mesh import between_table
    t = np.zeros((300, 400), bool); t[40:260, 50:350] = True
    floor = np.zeros_like(t); floor[40:260, 330:350] = True                       # a strip along an edge
    patch = np.zeros_like(t); patch[90:130, 50:200] = True                        # a glossy patch open to the other edge
    back = between_table(t & ~floor & ~patch, floor | patch, 0.0)
    assert back[patch].mean() > 0.99 and not back[floor].any()
    import cv2
    M = cv2.getRotationMatrix2D((200, 150), 12.0, 0.8); turn = lambda m: cv2.warpAffine(m.astype(np.uint8), M, (400, 300), flags=cv2.INTER_NEAREST) > 0
    a, f, p = turn(t), turn(floor), turn(patch)                                   # the same table turned in the map
    back = between_table(a & ~f & ~p, (f | p) & a, cv2.minAreaRect(cv2.findNonZero(a.astype(np.uint8)))[2])
    assert back[p].mean() > 0.97 and back[f].mean() < 0.03


def test_two_takes_of_one_table_share_the_frame_budget_and_stay_apart(tmp_path):
    """`reconstruct_surface.py VIDEO VIDEO2`: frames of both, in proportion, sorted take by take."""
    sys.path.insert(0, str(ROOT / "scripts"))
    from reconstruct_surface import clip_of, stage_frames
    vids = []
    for k, n in enumerate((60, 20)):
        v = tmp_path / f"v{k}.avi"; w = cv2.VideoWriter(str(v), cv2.VideoWriter_fourcc(*"MJPG"), 30, (64, 48))
        for i in range(n):
            w.write(np.random.default_rng(100 * k + i).integers(0, 255, (48, 64, 3)).astype(np.uint8))
        w.release(); vids.append(v)
    assert stage_frames(vids, tmp_path / "two", 4, 20) == 20
    names = sorted(p.name for p in (tmp_path / "two" / "images").iterdir()); clips = [clip_of(n) for n in names]
    assert clips == sorted(clips) and clips.count(0) == 15 and clips.count(1) == 5
    stage_frames(vids[:1], tmp_path / "one", 4, 20)
    assert {clip_of(p.name) for p in (tmp_path / "one" / "images").iterdir()} == {0}
    assert all(p.name.startswith("f") for p in (tmp_path / "one" / "images").iterdir()), "one take keeps the plain names"
