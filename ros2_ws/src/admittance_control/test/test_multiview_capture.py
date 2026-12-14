"""Multi-view captures and their offline replay (admittance_control/multiview_capture.py,
scripts/multiview_refine_offline.py; step 4 of notes/multiview_refine_plan.md). No ROS.

Claims: a capture survives the disk round trip; the synthetic renderer is exact (ray cast
against the part boxes: no depth bias, which a z-buffer of surface samples had - it
looked like an extrinsic error); preprocessing crops to the parts, cuts the table, keeps
normals facing each camera; and the whole replay of a synthetic capture of the bench T
lands within 0.5 mm / 0.2 deg of the truth - with no camera error, and with an
extrinsic error that the run estimates and takes out itself (online self-calibration);
with that switched off, the disagreeing views reject the refinement.
"""

from __future__ import annotations

import json
import pathlib
import subprocess
import sys

import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
# the bench CADs the recorded poses and captures were made with (not the live models/)
BENCH = PKG / "test" / "data" / "bench_models"
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG / "scripts"))

from admittance_control import multiview as mv  # noqa: E402
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control import multiview_refine as mr  # noqa: E402
import multiview_refine_offline as offline  # noqa: E402

D_CAM_MM = (3.0, -2.0, 1.0)


@pytest.fixture(scope="module")
def caps(tmp_path_factory):
    root = tmp_path_factory.mktemp("captures")
    return offline.make_synthetic(root / "d0", (0, 0, 0)), offline.make_synthetic(root / "d", D_CAM_MM)


def _truth_err(rp):
    out = []
    for r, p, Tt in zip(rp.results, rp.parts, rp.capture.meta["pose_true"]):
        out.append(mr.pose_delta(r.T, np.asarray(Tt), p.pts.mean(0)))
    return out


def test_round_trip(tmp_path):
    xyz = np.random.default_rng(0).normal(size=(6, 8, 3)).astype(np.float32)
    xyz[0, 0] = np.nan
    T = np.eye(4)
    T[:3, 3] = [0.1, -0.2, 0.3]
    p = mc.save_capture(tmp_path / "c", [mc.RawView(xyz, T, {"azimuth_deg": 60.0})],
                        {"objects": []}, {"extrinsic_sha1": "abc"})
    cap = mc.load_capture(p)
    assert np.array_equal(np.isnan(cap.views[0].xyz), np.isnan(xyz))
    assert np.allclose(np.nan_to_num(cap.views[0].xyz), np.nan_to_num(xyz))
    assert np.allclose(cap.views[0].T_base_cam, T) and cap.views[0].meta["azimuth_deg"] == 60.0
    assert cap.meta["extrinsic_sha1"] == "abc" and cap.assembly == {"objects": []}
    assert mc.latest_capture(tmp_path) is None                       # only under <results>/multiview


def test_renderer_is_exact():
    """A 200 x 200 x 8 mm plate, its top 0.4 m straight below the camera: every hit on
    the top reads 0.4 m exactly (no noise), and the plate's outline lands where the
    pinhole puts it."""
    v = np.array([[0, 0, 0], [0.2, 0, 0], [0.2, 0.2, 0], [0, 0.2, 0],
                  [0, 0, 0.008], [0.2, 0, 0.008], [0.2, 0.2, 0.008], [0, 0.2, 0.008]], float)
    plate = mr.Part("plate", v, np.tile([0, 0, 1.0], (8, 1)), v, mr._T(np.eye(3), np.array([-0.1, -0.1, -0.008])))
    T_cam = mv.look_at(np.array([0.0, 0.0, 0.4]), np.zeros(3))
    K = mc.pinhole(200, 120)
    xyz = mc.render_view([plate], [plate.T_saved], T_cam, K, 200, 120, noise_m=0.0)
    z = xyz[..., 2]
    hit = np.isfinite(z)
    assert hit.any() and np.allclose(z[hit], 0.4, atol=1e-9)
    half_px = 0.1 / 0.4 * K[0, 0]                                     # the plate's half-width in pixels
    cols = np.flatnonzero(hit[60])
    assert abs((cols.max() - cols.min() + 1) / 2 - half_px) <= 1.0


def test_preprocess_crops_cuts_and_faces_the_camera(caps):
    cap = mc.load_capture(caps[0])
    parts = mc.parts_from_assembly(cap.assembly, BENCH)
    raw = cap.views[0]
    v = mc.preprocess_view(raw, parts)
    cam = raw.T_base_cam[:3, 3]
    assert len(v.pts) > 1000
    assert np.all(np.einsum("ij,ij->i", v.nrm, cam - v.pts) > 0)      # normals face that camera
    boxes = [mr.box_of(p, p.T_saved) for p in parts]
    d = np.min([mv._points_box_distance(v.pts, b) for b in boxes], axis=0)
    assert d.max() < mc.PreprocessConfig().crop_margin_m
    # a table plane just under the base's top: the base top points are cut
    top_z = float(np.percentile(v.pts[:, 2], 30))
    v2 = mc.preprocess_view(raw, parts, plane=(0.0, 0.0, top_z + 0.001))
    assert len(v2.pts) < len(v.pts)


def test_replay_without_camera_error_lands_on_truth(caps):
    rp = mc.refine_capture(mc.load_capture(caps[0]), BENCH)
    assert all(r.accepted for r in rp.results), [r.reason for r in rp.results]
    for mm, deg in _truth_err(rp):
        assert mm < 0.5 and deg < 0.2
    assert np.linalg.norm(rp.diag.extrinsic_d_mm) < 0.3 and rp.diag.applied_d_mm is None
    text = mc.format_replay(rp)
    assert "ACCEPTED" in text and "vs the synthetic truth" in text


def test_replay_with_camera_error_self_calibrates_online(caps):
    rp = mc.refine_capture(mc.load_capture(caps[1]), BENCH)
    assert np.allclose(rp.diag.extrinsic_d_mm, D_CAM_MM, atol=0.3)
    assert np.allclose(rp.diag.applied_d_mm, D_CAM_MM, atol=0.3)
    assert np.linalg.norm(rp.diag.residual_d_mm) < 0.3
    assert all(r.accepted for r in rp.results), [r.reason for r in rp.results]
    for mm, deg in _truth_err(rp):
        assert mm < 0.5 and deg < 0.2
    # without the online correction the disagreeing views reject the refinement
    off = mc.refine_capture(mc.load_capture(caps[1]), BENCH, mr.RefineConfig(online_selfcal=False))
    assert not any(r.accepted for r in off.results)
    assert all("disagree" in r.reason for r in off.results)
    assert all(np.allclose(r.T, r.T_saved) for r in off.results)


def test_offline_script(caps, tmp_path):
    hist = tmp_path / "hist.json"
    out = subprocess.run([sys.executable, str(PKG / "scripts" / "multiview_refine_offline.py"), str(caps[1]),
                          "--models", str(BENCH), "--write", "--record", "--history", str(hist)],
                         capture_output=True, text=True, timeout=300)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "online self-calibration" in out.stdout
    refined = json.loads((caps[1] / "assembly_refined.json").read_text())
    assert all(o["refine"]["accepted"] for o in refined["objects"])
    runs = json.loads(hist.read_text())["runs"]
    assert len(runs) == 1 and np.allclose(runs[0]["d_cam_mm"], D_CAM_MM, atol=0.3)
    # --set overrides a config field; an unknown one is refused
    bad = subprocess.run([sys.executable, str(PKG / "scripts" / "multiview_refine_offline.py"), str(caps[0]),
                          "--set", "no_such_knob=1"], capture_output=True, text=True, timeout=300)
    assert bad.returncode != 0 and "no such" in (bad.stdout + bad.stderr)


def test_saved_poses_carrying_the_scan_views_error(tmp_path):
    """The bench case of 2026-10-02: the saved poses were registered through the same
    camera from the scan pose, so they carry R_scan d; the views carry R_cam d. Taking d
    out of the views but NOT out of the prior left the base's unmeasured slide at the
    uncorrected saved pose - a fake fit-up change, both parts rejected. With the prior
    corrected too, both are accepted and land on the truth, the slide included."""
    import multiview_refine_offline as off
    d = np.array(D_CAM_MM)
    models = BENCH
    assembly = {"objects": [{"model": "test_objv2_base.ply", "pose_static": off._ortho(off.BASE).tolist()},
                            {"model": "test_objv2_ear.ply", "pose_static": off._ortho(off.EAR).tolist()}]}
    parts = mc.parts_from_assembly(assembly, models)
    truth = [p.T_saved for p in parts]
    allp = np.vstack([mr.posed(p, T)[0] for p, T in zip(parts, truth)])
    target = (allp.min(0) + allp.max(0)) / 2
    scan = mv.look_at(target + np.array([0.15, 0.25, 0.52]), target)          # the scan home, ~0.6 m
    saved = []
    for T in truth:                                                              # registered through the error
        Ts = T.copy()
        Ts[:3, 3] += scan[:3, :3] @ (d / 1000)
        saved.append(Ts)
    cams, metas = [], []
    for az, el, roll in off.T_VIEWS:
        e, a = np.radians(el), np.radians(az)
        cam = target + 0.4 * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        cams.append(mv.look_at(cam, target, np.radians(roll)))
        metas.append({"azimuth_deg": az, "elevation_deg": el, "roll_deg": roll})
    path = mc.render_synthetic(tmp_path / "cap", parts, truth, saved, cams, d, view_meta=metas,
                               models_dir=models, scan_cam=scan)
    rp = mc.refine_capture(mc.load_capture(path), models)
    assert all(r.accepted for r in rp.results), [r.reason for r in rp.results]
    for r, p, Tt in zip(rp.results, rp.parts, truth):
        mm, deg = mr.pose_delta(r.T, Tt, p.pts.mean(0))
        assert mm < 0.5 and deg < 0.2, (r.name, mm, deg)
        assert r.prior_shift_mm == pytest.approx(np.linalg.norm(d), abs=0.3)
        assert r.beyond_mm < 0.5
    assert "camera error at its scan pose" in mc.format_replay(rp)



def _tee_boxes(gap_mm: float):
    """A 250 x 256 x 8 base lying flat and a 250 x 8 x 99 ear standing on it, its foot
    `gap_mm` above the base top - exact boxes, so the true gap is unambiguous."""
    import test_multiview_touching_parts as tt
    base = tt._box_part("base", (0.250, 0.256, 0.008), mr._T(np.eye(3), np.array([-0.65, -0.03, -0.06])), seed=5)
    R = mr._rodrigues(np.radians(-42.0) * np.array([0, 0, 1.0]))
    ear_T = mr._T(R, np.array([-0.62, 0.17, -0.052 + gap_mm / 1000]))
    ear = tt._box_part("ear", (0.250, 0.008, 0.099), ear_T, seed=6)
    return [base, ear]


def _refine_rendered(parts, cfg=None):
    import multiview_refine_offline as off
    poses = [p.T_saved for p in parts]
    allp = np.vstack([mr.posed(p, T)[0] for p, T in zip(parts, poses)])
    target = (allp.min(0) + allp.max(0)) / 2
    K = mc.pinhole(424, 240)
    views = []
    for k, (az, el, roll) in enumerate(off.T_VIEWS):
        e, a = np.radians(el), np.radians(az)
        cam = target + 0.4 * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        Tc = mv.look_at(cam, target, np.radians(roll))
        raw = mc.RawView(mc.render_view(parts, poses, Tc, K, 424, 240, rng=np.random.default_rng(k)), Tc)
        views.append(mc.preprocess_view(raw, parts))
    return mr.refine_assembly(parts, views, cfg)


@pytest.mark.parametrize("gap_mm,warn", [(0.0, False), (3.0, True)])
def test_a_real_fitup_gap_is_measured_and_warned(gap_mm, warn):
    """An operator who places the ear 3 mm off the base must be told: the gap is MEASURED
    from the views (resting contact off, the default) and over the ISO 5817 no. 617 level C
    fillet limit (1.6 mm for 8 mm plates) it is a WARNING; flush, there is none."""
    res, _ = _refine_rendered(_tee_boxes(gap_mm))
    ear = res[1]
    gmin, gmax = ear.gaps_mm["base"]
    assert abs(gmin - gap_mm) < 0.7 and abs(gmax - gap_mm) < 0.7, (gmin, gmax)
    has = any("exceeds the ISO 5817" in w for w in ear.warnings)
    assert has == warn, ear.warnings
    if mr.fitup_gap_limit_mm(8, 8, "C") is not None:
        assert ear.gap_limit_mm["base"] == pytest.approx(1.62, abs=0.01)


def test_resting_contact_would_hide_that_gap():
    """Why resting_contact is off by default: its pull closes the same 3 mm gap."""
    res, _ = _refine_rendered(_tee_boxes(3.0), mr.RefineConfig(resting_contact=True))
    assert res[1].gaps_mm["base"][1] < 2.0


def test_a_frame_taken_while_the_camera_still_swings_stands_out_from_the_median():
    rng = np.random.default_rng(0)
    scene = np.zeros((40, 60, 3)); scene[..., 2] = 0.40
    frames = [scene + np.r_[0, 0, 1][None, None, :] * rng.normal(0, 0.0005, (40, 60, 1)) for _ in range(16)]
    frames[0] = frames[0] + np.array([0, 0, 0.003])                 # the first frame 3 mm off: still moving
    frames[1][5:9, 5:9] = np.nan                                    # holes are skipped
    med = np.nanmedian(np.stack(frames), axis=0)
    dev = mc.frame_deviation_mm(frames, med)
    assert len(dev) == 16 and dev[0] > 2.5 and max(dev[1:]) < 0.6


def test_the_colour_image_comes_out_of_the_cloud_and_is_kept_beside_the_view(tmp_path):
    """An organized XYZRGB cloud as the camera node sends it (32 bytes a point, the packed
    colour at byte 16, stored B G R): the image is read out of it, written as PNG beside the
    view and named in capture.json; the home image too. Loading the capture is unchanged."""
    cv2 = pytest.importorskip("cv2")
    H, W, step, off = 6, 8, 32, 16
    rgb = np.random.default_rng(0).integers(0, 256, (H, W, 3), dtype=np.uint8)
    buf = np.zeros((H, W, step), np.uint8)
    buf[:, :, off:off + 3] = rgb[:, :, ::-1]                    # B, G, R
    out = mc.cloud_rgb(buf.tobytes(), H, W, step, off)
    assert out.dtype == np.uint8 and np.array_equal(out, rgb)
    with pytest.raises(ValueError):
        mc.cloud_rgb(buf.tobytes(), 1, H * W, step, off)        # not organized
    xyz = np.full((H, W, 3), 0.4, np.float32)
    p = mc.save_capture(tmp_path / "c", [mc.RawView(xyz, np.eye(4), {"azimuth_deg": 30.0}, rgb=rgb),
                                         mc.RawView(xyz, np.eye(4), {"azimuth_deg": 60.0})],
                        {"static_frame": "base_link", "objects": []}, {"home": {"q": [0.0] * 6}}, home_rgb=rgb)
    meta = json.loads((p / "capture.json").read_text())
    assert meta["views"][0]["rgb"] == "view_0_rgb.png" and "rgb" not in meta["views"][1]
    assert not (p / "view_1_rgb.png").exists() and meta["home"]["q"] == [0.0] * 6
    for name in ("view_0_rgb.png", "home_rgb.png"):
        back = cv2.imread(str(p / name), cv2.IMREAD_COLOR)[:, :, ::-1]
        assert np.array_equal(back, rgb)
    cap = mc.load_capture(p)
    assert len(cap.views) == 2 and cap.views[0].rgb is None and np.allclose(cap.views[0].xyz, 0.4)


def test_the_result_of_a_run_is_written_beside_its_capture(tmp_path):
    """refine_result.json: per part the verdict and the refined pose (none for a rejected
    part), and the camera offset the run estimated and took out."""
    T = np.eye(4); T[:3, 3] = [0.1, 0.2, 0.3]
    good = mr.PartResult(name="S76_fixed.ply", T_saved=np.eye(4), T=T, fitness=0.8, rmse_mm=0.6,
                         correction_mm=2.5, correction_deg=0.4)
    bad = mr.PartResult(name="E60_fixed.ply", T_saved=np.eye(4), T=np.eye(4), accepted=False, reason="fitness 0.1 < 0.3")
    diag = type("Diag", (), {})()                               # the two fields of AssemblyDiag that are read
    diag.extrinsic_d_mm, diag.applied_d_mm = np.array([0.3, 0.9, -0.4]), None
    doc = json.loads(mc.save_result(tmp_path, [good, bad], diag, "report").read_text())
    assert doc["camera_offset_d_mm"] == [0.3, 0.9, -0.4] and doc["camera_offset_applied_mm"] is None
    assert doc["parts"][0]["accepted"] and np.allclose(doc["parts"][0]["pose_refined"], T)
    assert not doc["parts"][1]["accepted"] and doc["parts"][1]["pose_refined"] is None
    assert doc["parts"][1]["reason"] == "fitness 0.1 < 0.3" and doc["parts"][1]["view_spread_mm"] is None


def test_the_refinement_can_use_the_planned_views_only(caps, tmp_path):
    """A capture of planned and random views, refined from the planned ones: the random views
    stay in the capture as a record, and the report and the run's record say which were used."""
    cap = mc.load_capture(caps[0])
    n = len(cap.views)
    assert n >= 3
    for k, raw in enumerate(cap.views):
        raw.meta["kind"] = "planned" if k < n - 1 else "random"
    rp_all = mc.refine_capture(cap, BENCH)
    rp = mc.refine_capture(cap, BENCH, kinds=("planned",))
    assert len(rp_all.views) == n and len(rp.views) == n - 1
    assert [r.meta["k"] for r in rp.raw_views] == list(range(n - 1))
    assert f"refined from {n - 1} of the capture's {n} views" in mc.format_replay(rp)
    assert "refined from" not in mc.format_replay(rp_all)
    with pytest.raises(ValueError):
        mc.refine_capture(cap, BENCH, kinds=("offset",))
    doc = json.loads(mc.save_result(tmp_path, rp.results, rp.diag, "", [r.meta["k"] for r in rp.raw_views]).read_text())
    assert doc["views_used"] == list(range(n - 1))


def test_a_held_part_stays_where_it_was_saved_and_the_other_is_refined_against_it():
    """RefineConfig.hold: the base is neither refined nor judged (its saved pose is kept
    exactly, whatever the fit would say), the ear is refined and accepted."""
    parts = _tee_boxes(0.0)
    res, _ = _refine_rendered(parts, mr.RefineConfig(hold=("base",)))
    base, ear = res
    assert base.held and base.accepted and np.allclose(base.T, parts[0].T_saved, atol=1e-12)
    assert any("held" in w for w in base.warnings)
    assert not ear.held and ear.accepted and ear.fitness > 0.5
    assert mr.pose_delta(ear.T, parts[1].T_saved, parts[1].pts.mean(0))[0] < 1.0      # rendered at the saved poses
    free, _ = _refine_rendered(parts)
    assert not free[0].held and free[0].fitness > 0.5                                  # without the hold it is fitted

