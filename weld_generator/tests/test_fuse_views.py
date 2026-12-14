"""scripts/fuse_views.py: the views of a scene, fused with the stored camera poses, land on the
surface they were rendered from, and carry their labels."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import fuse_views as fv  # noqa: E402
from weldgen.render.conventions import LABEL_ENV, pixel_rays  # noqa: E402
from weldgen.render.writer import write_view  # noqa: E402

W, H = 320, 240
K = [[400.0, 0.0, W / 2], [0.0, 400.0, H / 2], [0.0, 0.0, 1.0]]


def look_at(cam, target=(0.0, 0.0, 0.0)):
    cam, target = np.asarray(cam, float), np.asarray(target, float)
    z = (target - cam) / np.linalg.norm(target - cam)
    x = np.cross(z, [0.0, 0.0, 1.0]); x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, cam
    return T


def plane_view(T, half: float):
    """Depth of the world plane z = 0 seen from T (rays through pixel centres at `half`), and
    its labels: a 100 x 100 mm plate (object 0) on the environment, a seam along x = 0."""
    u = (np.arange(W) + half - K[0][2]) / K[0][0]
    v = (np.arange(H) + half - K[1][2]) / K[1][1]
    uu, vv = np.meshgrid(u, v)
    rays = np.stack([uu, vv, np.ones_like(uu)], -1) @ T[:3, :3].T
    depth = -T[2, 3] / rays[..., 2]                       # z_cam of the hit, since the ray's own z_cam is 1
    hit = T[:3, 3] + rays * depth[..., None]
    plate = (np.abs(hit[..., 0]) < 50) & (np.abs(hit[..., 1]) < 50)
    mo = np.where(plate, 1, LABEL_ENV).astype(np.uint8)
    ms = (plate & (np.abs(hit[..., 0]) < 1.0)).astype(np.uint8)
    rgb = np.dstack([mo, mo, mo])
    return depth, rgb, mo, ms


def scene(tmp_path, half=0.5, extra=None):
    cams = [(250.0, 0.0, 300.0), (-150.0, 200.0, 350.0), (0.0, -260.0, 280.0)]
    for k, c in enumerate(cams):
        T = look_at(c)
        depth, rgb, mo, ms = plane_view(T, half)
        sensor = np.ones((H, W), bool)
        sensor[:10] = False                                # the sensor model drops the top rows
        write_view(tmp_path / "views" / str(k), rgb, depth, depth > 0, ms, np.zeros_like(ms), mo,
                   {"view": k, "view_kind": "drawn", "K": K, "T_world_cam": T.tolist(), "width": W, "height": H,
                    **(extra or {})}, sensor_valid=sensor)
    return tmp_path


def test_fused_points_lie_on_the_rendered_surface_with_their_labels(tmp_path):
    cloud = fv.fuse(scene(tmp_path))
    assert len(cloud["xyz"]) == 3 * (H - 10) * W and set(np.unique(cloud["view"])) == {0, 1, 2}
    assert np.abs(cloud["xyz"][:, 2]).max() < 0.06         # on z = 0 to the depth quantum (0.05 mm along the ray)
    x, y = cloud["xyz"][:, 0], cloud["xyz"][:, 1]
    inside = (np.abs(x) < 49.5) & (np.abs(y) < 49.5)
    outside = (np.abs(x) > 50.5) | (np.abs(y) > 50.5)
    assert np.all(cloud["object"][inside] == 1) and np.all(cloud["object"][outside] == LABEL_ENV)
    assert np.all(np.abs(x[cloud["seam"] > 0]) < 1.1) and (cloud["seam"] > 0).sum() > 100
    assert len(fv.fuse(tmp_path, rendered=True)["xyz"]) == 3 * H * W            # with the dropped rows
    assert set(np.unique(fv.fuse(tmp_path, views=[1])["view"])) == {1}
    only = fv.fuse(tmp_path, workpieces_only=True)
    assert len(only["xyz"]) and np.all(only["object"] == 1)


def test_thinning_keeps_the_seam(tmp_path):
    full, thin = fv.fuse(scene(tmp_path)), fv.fuse(tmp_path, voxel_mm=2.0)
    assert len(thin["xyz"]) < len(full["xyz"]) / 3
    key = np.floor(thin["xyz"] / 2.0).astype(np.int64)
    assert len(np.unique(key, axis=0)) == len(key)         # one point per voxel
    seam_voxels = np.unique(np.floor(full["xyz"][full["seam"] > 0] / 2.0).astype(np.int64), axis=0)
    assert (thin["seam"] > 0).sum() == len(seam_voxels)    # every voxel that held a seam point still says so


def test_a_real_configuration_uses_whole_number_pixel_centres(tmp_path):
    """The cell's images have their pixel centres at whole numbers and say so in view.json;
    read with the renderer's half-pixel offset they would sit beside the surface."""
    scene(tmp_path, half=0.0, extra={"pixel_centres": "whole numbers (u = column index)", "depth_unit_mm": 0.05})
    assert np.abs(fv.fuse(tmp_path)["xyz"][:, 2]).max() < 0.06
    for k in range(3):                                     # the same files read as a render: off the plane
        p = tmp_path / "views" / str(k) / "view.json"
        m = json.loads(p.read_text()); m.pop("pixel_centres"); p.write_text(json.dumps(m))
    assert np.abs(fv.fuse(tmp_path)["xyz"][:, 2]).max() > 0.1
