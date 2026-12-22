"""Scene assembly — produces a dict conforming to docs/scene.schema.json v2.0.0."""

from __future__ import annotations

import datetime as _dt
import platform
import subprocess
from typing import Any

import numpy as np

from . import GENERATOR_VERSION, SCHEMA_VERSION
from .accessibility import d19_curves, enumerate_candidates
from .camera import intrinsics, sample_pose, standoff_for_framing
from .config import SENSOR_PROFILES, geometry_config, groove_row_for, sample_joint
from .symbols import apply_weld_symbols
from .geom import (PreparedPrism, PreparedSlab, Prism, Slab, approach_dir, rot_x,
                   rot_y, rot_z, translate)
from .hashing import config_id, twin_key
from .layouts import build as build_layout
from .rng import Streams
from .sampling import (sample_polyline, sample_scene_camera_raster,
                       sample_scene_surface)
from .visibility import seam_masks, visible_mask


#: samples per mm along a stored seam polyline
SEAM_DENSITY_PER_MM = 10.0


class SceneRejected(ValueError):
    """A scene was built but carries no usable ground truth, so it is not emitted.

    Not a crash and not a silent empty scene: the caller decides whether to resample or to
    treat it as a degenerate case worth recording separately. `cli.generate` skips the seed
    and reports it.
    """


class NoSeamsFound(SceneRejected):
    """D4 found no candidate at all for the sampled configuration.

    A root gap comparable to the plate thickness can leave no face pair adjacent, so there
    is nothing to construct ground truth from.
    """


class AmbiguousClassConfiguration(SceneRejected):
    """D31: the sampled configuration sits inside a class-boundary band.

    A T whose contact line runs near-parallel within the clearance of A's boundary is
    locally a corner; a lap whose overlap is under the clearance is an edge joint with a
    lip. Disjoint corpora skip these seeds; the D32 stratum presets keep ONLY them.
    """


class ClassBoundaryMiss(SceneRejected):
    """D32 stratum preset: the seed fell OUTSIDE every class-boundary band.

    The stratum inverts the D31 acceptance - it exists to sample the forbidden bands, so
    a cleanly in-class configuration is the rejection here.
    """


class NoVisibleSeams(SceneRejected):
    """Every weldable seam is hidden from the camera, so tier 1 omits the scene.

    Omitting rather than keeping it under a "no seam" label, because that label would not
    mean what it says. Whether a seam is visible depends on where the camera happened to
    land, and *structurally* on the joint type - the lower toe of a lap joint is never
    visible from above the table, so 75% of lap seams are hidden against ~50% for the other
    four types. A "no seam" class would therefore encode joint type and camera placement,
    and a model would learn to predict it from the wrong evidence. That is a false positive
    manufactured by a design choice, not a property of the task.

    The occlusion figures are still recorded on every scene that IS emitted. Tier 1 does not
    use them; tier 2 does, and keeping them costs nothing.
    """


def _aim_point(cands, slabs, jitter: np.ndarray, jitter_frac: float) -> np.ndarray:
    """Where the camera looks: the joint region, deliberately off-centre.

    Aiming at the assembly's centroid is wrong for a joint: the standing plate of a T
    drags it upward, so the camera looks over the top of the very seam it is there to
    see. An eye-in-hand welding camera is pointed at the work.

    But aiming *exactly* at the seam would pin the seam to the image centre, and a model
    could then read the answer off the camera pose. That is the same leak SCHEMA.md §1.1
    avoids by refusing to pin the assembly to the world origin, and it deserves the same
    answer: aim at the joint, then miss it by a random fraction of the assembly's size. No
    one aims perfectly, and now nothing is recoverable from the pose alone.
    """
    weldable = [c for c in cands if c.weldable and c.p0 is not None]
    pts = [0.5 * (c.p0 + c.p1) for c in (weldable or [c for c in cands if c.p0 is not None])]
    centre = (np.mean(pts, axis=0) if pts
              else np.mean([s.T_world_part[:3, 3] for s in slabs], axis=0))

    span = max((float(np.max(s.dims_mm)) for s in slabs if s.role == "workpiece"),
               default=100.0)
    return centre + np.asarray(jitter, dtype=float) * (jitter_frac * span)


def _view_retry_rng(seed: int, attempt: int) -> np.random.Generator:
    """The generator of the `attempt`-th camera redraw (`view_retries`): apart from the eight
    substreams, so what they draw does not depend on whether a camera was drawn again."""
    return np.random.default_rng(np.random.SeedSequence([int(seed), 0x71E3, int(attempt)]))


def _has_primary(cands) -> bool:
    """Is there a weld of the joint's own class a torch can reach?"""
    return any(c.weldable and c.matches_joint_type and c.p0 is not None and c.length_mm > 1e-6 for c in cands)


def _git_commit() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            stderr=subprocess.DEVNULL, text=True,
        ).strip()
    except Exception:  # pragma: no cover - git absent or not a repo
        return "unknown"


def _assert_watertight(slabs: list[Slab]) -> None:
    """D21: every object watertight and winding-consistent; the union is neither.

    On plain slabs this is trivially satisfied and costs nothing. It is here because it
    is what catches Phase 6, where swept and revolved primitives produce degenerate caps
    and duplicated seam vertices that a box never could.
    """
    for s in slabs:
        m = s.mesh()
        if not m.is_watertight:
            raise ValueError(f"object {s.id} is not watertight (D21)")
        if not m.is_winding_consistent:
            raise ValueError(f"object {s.id} has inconsistent winding (D21)")


def _object_entry(s) -> dict[str, Any]:
    entry = {
        "id": s.id, "role": s.role, "object_id": s.object_id,
        "dims_mm": [float(v) for v in s.dims_mm],
        "thickness_mm": float(s.thickness_mm),
        "part_geometry_id": s.part_geometry_id,
        "mesh": None,
        "T_world_part": [[float(v) for v in row] for row in s.T_world_part],
    }
    if isinstance(s, Slab):
        entry["primitive"] = "slab"
    elif isinstance(s, PreparedSlab):
        entry["primitive"] = "prepared_slab"
        entry["params"] = {k: (float(v) if isinstance(v, (int, float)) else v)
                           for k, v in s.prep.items()}
    elif isinstance(s, PreparedPrism):
        entry["primitive"] = "prepared_prism"
        entry["params"] = {k: (float(v) if isinstance(v, (int, float)) else v)
                           for k, v in s.prep.items()}
        entry["outline_uv"] = [[float(u), float(v)] for u, v in s.outline_uv]
        entry["outline_shape"] = s.shape
    else:
        entry["primitive"] = "prism"
        entry["outline_uv"] = [[float(u), float(v)] for u, v in s.outline_uv]
        entry["outline_shape"] = s.shape
    return entry


def _faces_block(slabs: list[Slab]) -> list[dict[str, Any]]:
    """Flat scene-wide face registry. Index IS the per-point `face_id` (SCHEMA.md §2.3)."""
    out = []
    fid = 0
    for s in slabs:
        for name in s.face_names():
            plane = s.face_plane(name)
            surface = (s.surface_desc(name)
                       if hasattr(s, "surface_desc") else None)
            out.append({
                "face_id": fid,
                "ref": f"{s.id}:{name}",
                "object": s.id,
                "name": name,
                "plane": None if plane is None else
                {"n": [float(v) for v in plane.n], "d": float(plane.d)},
                "surface": surface,
                "area_mm2": float(s.face_area(name)),
            })
            fid += 1
    return out


def _iso_17659_term(joint_type: str, included_angle_deg: float) -> str:
    """The BS EN ISO 17659:2004 name for the sampled configuration, by sub-clause."""
    if joint_type == "T":
        # 3.10 says "approximately right angles" without a number; 10 deg is our
        # recorded tolerance, and beyond it the standard's term is the angle joint.
        return ("T-joint (3.10)" if abs(included_angle_deg - 90.0) <= 10.0
                else "angle joint (3.12)")
    return {"corner": "corner joint (3.13)",
            "butt": "butt joint (3.7)",
            "lap": "lap joint (3.9)",
            "edge": "edge joint (3.14)"}[joint_type]


#: "b ~ t" of ISO 9692-1 ref 1.2.1 is read as within this fraction of t. [ours]: the
#: standard gives no tolerance (its ranges "represent design limits and are not
#: tolerances for manufacturing purposes", Introduction).
ISO_9692_APPROX_FRAC = 0.2


def _iso_9692_ref(joint_type: str, included_angle_deg: float, t_A: float, t_B: float,
                  prep: str, gap_mm: float) -> str | None:
    """The ISO 9692-1:2013 row(s) whose JOINT, THICKNESS, ANGLE and GAP the scene has.

    Square preparation only (grooved butts carry their row in `groove.iso_ref`). Each
    row was read off the page with its cross-section on 2026-12-17 (docs/LIMITS.md):

        3.1.1  T-joint, one side      t1, t2 > 2      70 <= alpha <= 100   b <= 2
        4.1.3  T-joint, both sides    2 <= t1, t2 <= 4   (no angle given)  b <= 2
        3.1.3  corner, one side       t1, t2 > 2      60 <= alpha <= 120   b <= 2
        4.1.1  corner, both sides     t1, t2 > 3      70 <= alpha <= 100   b <= 2
        3.1.2  lap                    t1, t2 > 2      (no angle)           b <= 2
        1.2.1  square butt, one side  t <= 4          b ~ t
        2.1    square butt, both      t <= 8          b <= t/2 (process 13; ~t/2 for 111, 141)

    Several rows can hold at once (a T is welded on both sides here, so 3.1.1 and 4.1.3
    are both its rows where the thicknesses allow): they are joined with "/". None
    where no row holds - which is the honest record, not a failure:
      * 4.1.3 gives no angle; it is taken inside the T row's 70-100 deg. [ours]
      * 4.1.2 (a corner whose plates overlap by `e`) is not this generator's corner.
      * an edge joint of flat stacked plates has no row (ref 1.1 is a raised-edge butt).
      * a butt of unequal thickness is read at the thinner plate; the rows assume equal.
      * a gap above the row's is a fit-up outside the preparation, so the row is not named.
    """
    if prep != "square":
        return None
    lo, hi = min(t_A, t_B), max(t_A, t_B)
    a = included_angle_deg
    rows: list[str] = []
    if joint_type == "T":
        if 70.0 <= a <= 100.0 and gap_mm <= 2.0:
            if lo > 2.0:
                rows.append("3.1.1")
            if lo >= 2.0 and hi <= 4.0:
                rows.append("4.1.3")
    elif joint_type == "corner":
        if gap_mm <= 2.0:
            if lo > 2.0 and 60.0 <= a <= 120.0:
                rows.append("3.1.3")
            if lo > 3.0 and 70.0 <= a <= 100.0:
                rows.append("4.1.1")
    elif joint_type == "lap":
        if lo > 2.0 and gap_mm <= 2.0:
            rows.append("3.1.2")
    elif joint_type == "butt":
        if lo <= 4.0 and abs(gap_mm - lo) <= ISO_9692_APPROX_FRAC * lo:
            rows.append("1.2.1")
        if lo <= 8.0 and gap_mm <= lo / 2.0:
            rows.append("2.1")
    return "/".join(rows) or None


def generate_scene(cfg: dict[str, Any], seed: int) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    """Generate one scene. Returns `(scene_json, arrays)`.

    `arrays` is keyed as the content hash expects: ``"cloud.npz:xyz"``, ``"seams.npz:seam_0"``.
    """
    streams = Streams(seed)
    spec, quality_level, joint_type = sample_joint(cfg, streams)

    # --- D31 / D32: class-boundary acceptance (no stream draws consumed) ----------
    class_disjoint = bool(cfg.get("class_disjoint", False))
    ambiguous: list[str] = []
    if class_disjoint or bool(cfg.get("class_boundary_stratum", False)):
        from .layouts import class_ambiguity
        ambiguous = class_ambiguity(spec, joint_type)
    if bool(cfg.get("class_boundary_stratum", False)):
        if not ambiguous:
            raise ClassBoundaryMiss(
                f"joint_type={joint_type!r} seed={seed}: configuration is cleanly "
                f"in-class; the D32 stratum keeps only class-boundary seeds")
    elif class_disjoint and ambiguous:
        raise AmbiguousClassConfiguration(
            f"joint_type={joint_type!r} seed={seed}: configuration resembles "
            f"{ambiguous} within the D31 clearance; disjoint corpora skip it")

    # --- placement, substream 3 -------------------------------------------------
    # Fixture presence, pose and dims live here (not in substream 0) so that turning the
    # fixture on or off leaves workpiece geometry bit-identical - SCHEMA.md §6.1/§6.4.
    g3 = streams["placement"]
    span = float(cfg["assembly_translation_mm"])
    fixture_on = bool(cfg.get("fixture_present", False))
    tilt = float(cfg["fixture_tilt_deg"]) if fixture_on else 0.0

    T_world_joint = (
        translate(*(g3.uniform(-span, span, size=3) * np.array([1.0, 1.0, 0.0])))
        @ translate(0.0, 0.0, float(g3.uniform(*cfg["fixture_height_mm"])) if fixture_on else 0.0)
        @ rot_z(float(g3.uniform(0.0, 360.0)))
        @ rot_x(float(g3.uniform(-tilt, tilt)))
        @ rot_y(float(g3.uniform(-tilt, tilt)))
    )

    slabs = build_layout(spec, joint_type, T_world_joint)

    contact_mode = "free"
    if fixture_on:
        # The fixture and the assembly share T_world_joint, so they tilt together and
        # stay physically consistent: A rests flat on the working surface.
        fw, fl, ft = (float(g3.uniform(*cfg["fixture_dims_mm"][k]))
                      for k in ("length", "width", "thickness"))
        drop = float(np.min([np.min((s_.mesh().vertices - T_world_joint[:3, 3])
                                    @ T_world_joint[:3, 2]) for s_ in slabs]))
        slabs.append(Slab("F", "fixture", 255, (fw, fl, ft),
                          T_world_joint @ translate(0.0, 0.0, drop - ft / 2.0)))
        contact_mode = "flat"

    _assert_watertight(slabs)

    # --- seams: derived by the D4 rule, not declared by the constructor -----------
    # `contact_tol_mm` decides whether two faces are adjacent at all. A fixed constant
    # cannot serve both a 1 mm gap on 12 mm plate and a 5 mm gap on 2 mm sheet: too tight
    # and the below_D scenes lose their seams, too loose and a 2 mm edge joint admits
    # every face pair within 8 mm. So it tracks the gap it has to accommodate, and is
    # stored per scene so every rejection stays reproducible.
    access = {k: (v.copy() if isinstance(v, dict) else v)
              for k, v in cfg["accessibility"].items()}
    t_min = min(o.thickness_mm for o in slabs if o.role == "workpiece")
    # Track the gap AND the misalignment. Both separate the joint faces, and a scene can
    # have a near-perfect gap with a real misalignment: at g = 0.01 mm the gap term alone
    # gives 0.52 mm, which a 0.6 mm misalignment then exceeds, and the corner joint - the
    # one whose members are displaced perpendicular to their gap - lost 5% of its scenes
    # to a fit-up that was, by ISO, in tolerance.
    separation = spec.root_gap_mm + abs(spec.linear_misalignment_mm)
    tol = 2.0 * spec.root_gap_mm + abs(spec.linear_misalignment_mm) + 0.5
    # ...but never exceed the plate thickness, or a plate's own two faces become mutually
    # reachable and seams wrap around to the wrong surface (on 1.8 mm plate a 2.0 mm
    # tolerance put phantom seams on the underside). This is the same bound radius-PCA
    # lives under - R < thickness - reached from the other direction. The floor keeps the
    # real seam reachable when the gap is large on thin sheet.
    access["contact_tol_mm"] = float(
        np.clip(min(tol, max(0.95 * t_min, 1.1 * separation)), 0.5, 12.0))
    # D35: a groove's MOUTH is far wider than its root gap, and the coplanar arm
    # measures adjacency at the top surface - give it its own bound (mouth + margin)
    # WITHOUT touching contact_tol, whose thin-sheet cap closes the wrap-around hole.
    if spec.prep != "square":
        mouth = sum(abs(p.mouth_v_mm) for p in slabs
                    if isinstance(p, (PreparedSlab, PreparedPrism)))
        access["coplanar_gap_tol_mm"] = float(
            1.1 * (spec.root_gap_mm + mouth) + 0.5)
    cands = enumerate_candidates(slabs, access, joint_type=joint_type,
                                 class_disjoint=class_disjoint)
    up_sign, turned_over, pose_attempt = 1.0, False, 0
    if fixture_on and cfg.get("turn_over_on_fixture", False):
        def on_table(T, side):
            """The assembly at pose T on the table `side` (-1: under the joint frame, +1: over it, i.e. turned over)."""
            parts_ = build_layout(spec, joint_type, T)
            z = np.concatenate([(s_.mesh().vertices - T[:3, 3]) @ T[:3, 2] for s_ in parts_])
            lie = float(z.min()) - ft / 2.0 if side < 0 else float(z.max()) + ft / 2.0
            parts_.append(Slab("F", "fixture", 255, (fw, fl, ft), T @ translate(0.0, 0.0, lie)))
            return parts_, enumerate_candidates(parts_, access, joint_type=joint_type, class_disjoint=class_disjoint)

        T_up = T_world_joint
        while not _has_primary(cands):
            # the joint's own weld faces the table: the same assembly, other side up, on the same table
            T_turned = T_up @ rot_x(180.0)
            slabs_, cands_ = on_table(T_turned, +1)
            if _has_primary(cands_):
                slabs, cands, T_world_joint = slabs_, cands_, T_turned
                up_sign, turned_over = -1.0, True      # the joint frame's z now points into the table
                break
            if pose_attempt >= int(cfg.get("pose_retries", 0)):
                break
            pose_attempt += 1
            gp = _view_retry_rng(seed, 1_000_000 + pose_attempt)
            T_up = (translate(*(gp.uniform(-span, span, size=3) * np.array([1.0, 1.0, 0.0])))
                    @ translate(0.0, 0.0, float(gp.uniform(*cfg["fixture_height_mm"]))) @ rot_z(float(gp.uniform(0.0, 360.0)))
                    @ rot_x(float(gp.uniform(-tilt, tilt))) @ rot_y(float(gp.uniform(-tilt, tilt))))
            slabs_, cands_ = on_table(T_up, -1)
            if _has_primary(cands_):
                slabs, cands, T_world_joint = slabs_, cands_, T_up
        _assert_watertight(slabs)

    # --- camera, substream 5 -----------------------------------------------------
    # Sampled BEFORE the cloud, because `camera_raster` needs the pose to know its own
    # density (D20). Substreams are independent generators, so the order in which two of
    # them are read does not change what either draws - but the order WITHIN substream 5
    # does, so azimuth and roll are appended after the Phase 1 draws (SCHEMA.md §6.1).
    g5 = streams["camera"]
    profile = str(g5.choice(cfg["sensor_profiles"]))
    prof = SENSOR_PROFILES[profile]
    standoff = float(g5.uniform(max(prof["min_z_mm"], cfg["standoff_mm"][0]),
                                cfg["standoff_mm"][1]))
    elevation = float(g5.uniform(*cfg["elevation_deg"]))
    azimuth = float(g5.uniform(0.0, 360.0))
    roll = float(g5.uniform(*cfg["camera_roll_deg"]))
    aim_jitter = g5.uniform(-1.0, 1.0, size=3)
    framing = float(g5.uniform(*cfg["framing_frac"]))

    width, height = int(cfg["image_size"][0]), int(cfg["image_size"][1])
    K = intrinsics(prof["focal_px"], width, height)
    target = _aim_point(cands, slabs, aim_jitter, float(cfg["aim_jitter_frac"]))

    # Standoff comes from the FRAMING, not from a uniform draw over range: see
    # `camera.standoff_for_framing`. The uniform draw above is still made, and still first,
    # so substream 5 stays append-only (SCHEMA.md §6.1); it is the fallback when framing is
    # switched off, and the clamp bound when it is on.
    if cfg.get("frame_by_extent", True):
        extent = float(np.ptp(np.vstack([s_.mesh().vertices for s_ in slabs
                                         if s_.role == "workpiece"]), axis=0).max())
        standoff = float(np.clip(
            standoff_for_framing(extent, framing, prof["focal_px"], width, height),
            max(prof["min_z_mm"], cfg["standoff_mm"][0]), cfg["standoff_mm"][1]))
    T_cam = sample_pose(target, standoff, elevation, azimuth, roll)

    # --- D26 / Phase 6c: the approach_cone regime, opt-in per config file ---------
    # Coarse positioning modelled honestly: draw a target seam, then rejection-sample
    # (elevation, azimuth) inside its observable region. Everything is APPENDED to
    # substream 5 after the base draws, and `camera_regime` is not a geometry key, so
    # the uniform_sphere config on the same seed is this scene's exact twin.
    cam_extra: dict[str, object] = {}
    cone_target = None
    regime = cfg.get("camera_regime")
    if regime is not None:
        cam_extra["regime"] = str(regime)
    if regime == "approach_cone":
        from .camera import approach_cone_draws
        from .visibility import seam_visibility
        # a seam whose approach points below the table has no observable region from
        # a camera above it (the lap underside toe, structurally) - drawing it as the
        # target would burn every attempt on a region that does not exist
        eligible = [c for c in cands
                    if c.weldable and c.p0 is not None and c.length_mm > 1e-6
                    and float(c.approach[2]) > 0.0]
        if eligible:
            cone_target = eligible[int(g5.integers(len(eligible)))]
            t_pts = sample_polyline(cone_target.p0, cone_target.p1, 1.0)
            t_app = np.tile(cone_target.approach, (len(t_pts), 1))
            res = approach_cone_draws(
                g5,
                lambda el, az: sample_pose(target, standoff, el, az, roll),
                lambda T: float(seam_visibility(
                    t_pts, t_app, slabs, T, K, width, height,
                    prof["min_z_mm"]).mean()),
                cfg["elevation_deg"],
                float(cfg.get("approach_visibility_min", 0.5)),
                int(cfg.get("approach_max_attempts", 40)))
            T_cam, elevation = res["T_cam"], res["elevation_deg"]
            cam_extra.update(
                target_face_pair=list(cone_target.face_pair),
                target_visible_fraction=res["visible_fraction"],
                approach_attempts=res["attempts"],
                approach_cleared=res["cleared"])
        else:
            cam_extra.update(target_face_pair=None, target_visible_fraction=None,
                             approach_attempts=0, approach_cleared=False)

    view_attempt = 0
    if int(cfg.get("view_retries", 0)) and regime is None:
        # the test of the omission policy below, made before the cloud is sampled
        primaries = [c for c in cands if c.weldable and c.matches_joint_type and c.p0 is not None and c.length_mm > 1e-6]

        def _sees(T) -> bool:
            for c in primaries:
                pts = sample_polyline(c.p0, c.p1, SEAM_DENSITY_PER_MM)
                appr = c.approach if c.approach is not None else approach_dir(c.n_a, c.n_b)
                if seam_masks(pts, np.tile(appr, (len(pts), 1)), slabs, T, K, width, height,
                              prof["min_z_mm"])["visible"].mean() >= float(cfg["min_visible_fraction"]):
                    return True
            return False

        while primaries and not _sees(T_cam) and view_attempt < int(cfg["view_retries"]):
            view_attempt += 1
            gr = _view_retry_rng(seed, view_attempt)
            standoff = float(gr.uniform(max(prof["min_z_mm"], cfg["standoff_mm"][0]), cfg["standoff_mm"][1]))
            elevation = float(gr.uniform(*cfg["elevation_deg"])); azimuth = float(gr.uniform(0.0, 360.0))
            roll = float(gr.uniform(*cfg["camera_roll_deg"])); aim_jitter = gr.uniform(-1.0, 1.0, size=3)
            framing = float(gr.uniform(*cfg["framing_frac"]))
            if cfg.get("frame_by_extent", True):
                standoff = float(np.clip(standoff_for_framing(extent, framing, prof["focal_px"], width, height),
                                         max(prof["min_z_mm"], cfg["standoff_mm"][0]), cfg["standoff_mm"][1]))
            T_cam = sample_pose(_aim_point(cands, slabs, aim_jitter, float(cfg["aim_jitter_frac"])),
                                standoff, elevation, azimuth, roll)

    def _visible(pts, nrm):
        return visible_mask(pts, nrm, slabs, T_cam, K, width, height, prof["min_z_mm"])

    # --- surface sampling, substream 4 ------------------------------------------
    g4 = streams["surface_sample"]
    density = float(g4.uniform(*cfg["density_per_mm2"]))
    sampling_mode = str(cfg["sampling_mode"])
    if sampling_mode == "camera_raster":
        cloud = sample_scene_camera_raster(slabs, _visible, standoff,
                                           prof["focal_px"], g4)
        density = float(len(cloud["xyz"])
                        / sum(s_.surface_area_mm2 for s_ in slabs))
    else:
        cloud = sample_scene_surface(slabs, density, g4)
        cloud["visible_from_cam"] = _visible(cloud["xyz"], cloud["normals"])

    # The Task 1 input condition (plan §Phase 4, "HPR: part of the condition, not part of
    # any method"): a perfect multi-view SCAN returns the exterior, never the buried
    # face-to-face interface a CAD-built cloud contains. Computed once here, analytically
    # (the generator knows the slabs), deterministic, identical for every method - so no
    # method carries an exteriority gate of its own.
    from .visibility import exterior_scan_subsampled
    cloud["exterior"] = exterior_scan_subsampled(cloud["xyz"], cloud["normals"], slabs)

    # --- seams ------------------------------------------------------------------
    density_per_mm = SEAM_DENSITY_PER_MM
    arrays: dict[str, np.ndarray] = {}
    seam_blocks = []
    by_id = {s_.id: s_ for s_ in slabs}
    # Facing pairs carry no line (p0 is None) and cannot be sampled; degenerate
    # zero-length runs are numerical debris. Neither belongs in `seams[]`.
    ordered = [c for c in cands
               if c.p0 is not None and c.length_mm > 1e-6]   # SCHEMA.md §2.7 order
    if cone_target is not None:
        cam_extra["target_seam_id"] = ordered.index(cone_target)

    for i, c in enumerate(ordered):
        pts = sample_polyline(c.p0, c.p1, density_per_mm)
        n = len(pts)
        ida, fa = c.face_pair[0].split(":")
        idb, fb = c.face_pair[1].split(":")
        arrays[f"seams.npz:seam_{i}"] = pts.astype(np.float32)
        grooved_centreline = (spec.prep != "square" and c.seam_class == "butt")
        if grooved_centreline:
            # D36: the D19 triple is square-prep only (its derivation is the coplanar
            # square gap); a grooved centreline instead carries `groove_root` - the
            # gap centreline at the top of the root face, THE line a groove makes a
            # butt joint a single seam at. Computed from the preparation the sampler
            # drew (D3 applied to preparation), in A's own frame.
            A_part = by_id["A"]
            TA = A_part.T_world_part
            local = (pts - TA[:3, 3]) @ TA[:3, :3]
            root_local = np.column_stack([
                local[:, 0],
                np.full(n, spec.root_gap_mm / 2.0),
                np.full(n, -(A_part.t_mm - float(spec.groove["root_face_mm"])))])
            arrays[f"seams.npz:seam_{i}_grooveroot"] = (
                root_local @ TA[:3, :3].T + TA[:3, 3]).astype(np.float32)
        else:
            root, gapmid = d19_curves(by_id[ida], fa, by_id[idb], fb, c.p0, c.p1, n)
            arrays[f"seams.npz:seam_{i}_root"] = root.astype(np.float32)
            arrays[f"seams.npz:seam_{i}_gapmid"] = gapmid.astype(np.float32)
        arrays[f"seams.npz:seam_{i}_s"] = np.linspace(
            0.0, c.length_mm, n).astype(np.float32)
        tangent = (c.p1 - c.p0) / max(c.length_mm, 1e-12)
        # The bisector unless an obstruction forced a work-angle tilt, in which case the
        # tilted axis is the one the torch can actually take (accessibility._clear_axis).
        appr = c.approach if c.approach is not None else approach_dir(c.n_a, c.n_b)
        arrays[f"seams.npz:seam_{i}_tangent"] = np.tile(tangent, (n, 1)).astype(np.float32)
        arrays[f"seams.npz:seam_{i}_approach"] = np.tile(appr, (n, 1)).astype(np.float32)
        arrays[f"seams.npz:seam_{i}_nA"] = np.tile(c.n_a, (n, 1)).astype(np.float32)
        arrays[f"seams.npz:seam_{i}_nB"] = np.tile(c.n_b, (n, 1)).astype(np.float32)
        masks = seam_masks(pts, np.tile(appr, (n, 1)), slabs, T_cam, K,
                           width, height, prof["min_z_mm"])
        arrays[f"seams.npz:seam_{i}_visible"] = masks["visible"]

        seam_blocks.append({
            "id": i,
            "weldable": bool(c.weldable),
            "reject_reason": c.reject_reason,
            "face_pair": list(c.face_pair),
            "parametric": {"kind": "line",
                           "p0_mm": [float(v) for v in c.p0],
                           "p1_mm": [float(v) for v in c.p1]},
            "length_mm": float(c.length_mm),
            "dihedral_deg": float(c.dihedral_deg),
            "seam_class": c.seam_class,
            # Reachability and taxonomy, split apart: `weldable` above is "a torch can
            # reach it", this is "and it is a weld this joint type declares as its own".
            "matches_joint_type": bool(c.matches_joint_type),
            # D31: a lap toe whose torch axis points below the stack plane. Reachable in
            # a positioner (stays weldable), invisible from any viewpoint above the
            # table - the single-view arm scores these separately. Null for non-toe
            # seams, where the notion has no meaning.
            "underside": (bool(up_sign * (appr @ T_world_joint[:3, 2]) < 0.0)
                          if c.seam_class == "lap_toe" else None),
            "sampled": {"array": f"seam_{i}", "density_per_mm": density_per_mm, "n": n},
            # Per seam, not per scene: one seam of a joint can be fully visible while the
            # other is entirely hidden behind the standing plate, and averaging that away
            # discards the difficulty axis the camera sampler exists to create.
            #
            # The two fractions are DIFFERENT physics and are stored apart. Occlusion is
            # another part in the way, all-or-nothing on a straight seam. Framing is the
            # image edge and the blind zone, which cut a seam partway - so this is the
            # field that carries the graded axis Phase 4's error-vs-occlusion plot needs.
            "occluded_fraction": float(1.0 - masks["unoccluded"].mean()),
            "in_frame_fraction": float(masks["in_frame"].mean()),
            "visible_fraction": float(masks["visible"].mean()),
        })

    # --- tier-1 omission policy --------------------------------------------------
    # A scene with nothing worth supervising is omitted rather than relabelled - see
    # `NoVisibleSeams` for why a "no seam" class would be a trap. Two ways to have nothing:
    # no weldable seam was constructed at all, or every one there is happens to be hidden.
    # The first is not a visibility question, but it is the same policy question, so it
    # lives under the same switch and mechanics presets stay unaffected by both.
    if cfg.get("require_visible_seam", True):
        # Primary seams, not merely weldable ones: an out-of-class seam is real geometry
        # but is not what this scene's joint-type label promises to supervise.
        seen = [b["visible_fraction"] for b in seam_blocks
                if b["weldable"] and b["matches_joint_type"]]
        if not seen:
            raise NoSeamsFound(
                f"joint_type={joint_type!r} seed={seed}: {len(seam_blocks)} candidate(s), "
                f"none of them a primary weld, so the scene carries no ground truth. "
                # A weldable off-class seam has no reject_reason, so `None` needs a name
                # here - sorting a set of str against None raises.
                f"Reasons: {sorted({b['reject_reason'] or 'off-class' for b in seam_blocks})}.")
        thresh = float(cfg["min_visible_fraction"])
        if max(seen) < thresh:
            raise NoVisibleSeams(
                f"joint_type={joint_type!r} seed={seed}: {len(seen)} primary seam(s), "
                f"best visible {max(seen):.3f} < min_visible_fraction={thresh:.2f} "
                f"(elevation={elevation:.1f} deg, azimuth={azimuth:.1f} deg, "
                f"standoff={standoff:.0f} mm, framing={framing:.2f}, profile={profile}).")

    for k, v in cloud.items():
        arrays[f"cloud.npz:{k}"] = v

    # --- joint frame: from seam 0 (SCHEMA.md §1.1) --------------------------------
    if not ordered:
        # A scene with no seam carries no ground truth and is useless in the dataset.
        # Raise rather than emit it - and rather than crash on ordered[0], which is what
        # happened before and hid the real cause behind an IndexError.
        raise NoSeamsFound(
            f"joint_type={joint_type!r} seed={seed} produced no seam candidates "
            f"(root_gap={spec.root_gap_mm:.3f} mm, t_min="
            f"{min(o.thickness_mm for o in slabs if o.role == 'workpiece'):.3f} mm, "
            f"contact_tol={access['contact_tol_mm']:.3f} mm). The accessibility "
            f"tolerance is capped by plate thickness, so a gap comparable to the "
            f"thickness can leave nothing adjacent.")
    s0 = ordered[0]
    x_axis = (s0.p1 - s0.p0) / max(s0.length_mm, 1e-12)
    z_axis = s0.approach if s0.approach is not None else approach_dir(s0.n_a, s0.n_b)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    z_axis = np.cross(x_axis, y_axis)
    T_joint = np.eye(4)
    T_joint[:3, 0], T_joint[:3, 1], T_joint[:3, 2] = x_axis, y_axis, z_axis
    T_joint[:3, 3] = s0.p0

    cid = config_id(cfg)
    scene = {
        "schema_version": SCHEMA_VERSION,
        "generator_version": GENERATOR_VERSION,
        "scene_id": f"{cid}-{seed:010d}",
        "config_id": cid,
        "seed": int(seed),
        "tier": 1,
        "twin_key": twin_key(geometry_config(cfg), seed),
        "units": {"length": "mm", "angle": "deg"},
        "joint": {
            "type": joint_type,
            "seam_shape": cfg["seam_shape"],
            "quality_level": quality_level,
            "contact_mode": contact_mode,    # D12: "free" iff no fixture
            "included_angle_deg": spec.included_angle_deg,
            "in_plane_yaw_deg": spec.in_plane_yaw_deg,   # D28, Phase 6a
            # ISO 17659 term, derived (clause 5: "the type of joint is determined by
            # the number, dimensions and relative orientation of the parts"). `type`
            # above stays the name the pipeline stratifies on; this is the standard's
            # own word for what was sampled: a T away from ~90 deg is the angle joint
            # (3.12, US "skewed T"); our edge class sits at alpha = 0 inside the edge
            # joint's 0-30 deg band (3.14); lap is guaranteed PARTIAL overlap (3.9,
            # "en se recouvrant partiellement") by the D31 clearance. The parallel
            # joint (3.8, total overlap, e.g. explosive cladding) is excluded from the
            # dataset outright: its join is an area bond, not a linear seam, so there
            # is no seam curve to construct - outside the problem definition.
            "iso_17659_term": _iso_17659_term(joint_type, spec.included_angle_deg),
            # ISO 9692-1 preparation sub-clause, derived - see _iso_9692_ref.
            "iso_9692_ref": (groove_row_for(spec.groove, min(spec.t_A, spec.t_B))
                             if spec.groove else
                             _iso_9692_ref(joint_type, spec.included_angle_deg,
                                           spec.t_A, spec.t_B, spec.prep,
                                           spec.root_gap_mm)),
            # D32: candidate other-types when this scene is class-boundary stratum
            # material; null in disjoint and pre-D31 corpora.
            "ambiguous_with": ambiguous if ambiguous else None,
            # D35: the preparation actually drawn, with its 9692-1 row; None for the
            # square prep every phase before 6b implicitly used.
            "groove": spec.groove,
            "stack_offset_mm": spec.stack_offset_mm,
            "prep": spec.prep,
        },
        "seam_definition": "nominal",        # D19
        "accessibility": access,
        "objects": [
            _object_entry(s)
            for s in slabs
        ],
        "faces": _faces_block(slabs),
        "fit": {
            "root_gap_mm": spec.root_gap_mm,
            "linear_misalignment_mm": spec.linear_misalignment_mm,
            "angular_misalignment_deg": spec.angular_misalignment_deg,
            "throat_thickness_mm": spec.throat_thickness_mm,
        },
        "T_world_joint": [[float(v) for v in row] for row in T_joint],
        "seams": seam_blocks,
        "tacks": None,                        # Phase 7
        "camera": {
            "model": "pinhole", "K": K, "width": width, "height": height,
            "T_world_cam": [[float(v) for v in row] for row in T_cam],
            "standoff_mm": standoff,
            "elevation_deg": elevation,
            **cam_extra,                      # D26: regime + target, opt-in configs only
        },
        "noise_model": {
            "kind": "stereo_z2",
            "profile": profile,
            "subpixel_px": prof["subpixel_px"],
            "baseline_mm": prof["baseline_mm"],
            "focal_px": prof["focal_px"],
            "min_z_mm": prof["min_z_mm"],
            "lateral_sigma_px": 0.8,
            "grazing_dropout_deg": 75.0,
            "seed": int(seed),
        },
        "cloud": {
            "file": "cloud.npz", "frame": "world",
            "sampling_mode": sampling_mode,
            # Under `camera_raster` this is the REALISED mean, not a request: D20 splits
            # the cloud into a visible raster and a rate-matched hidden sample, so density
            # is not uniform across the mask boundary (SCHEMA.md §5.1).
            "density_per_mm2": density,
            "n_points": int(len(cloud["xyz"])),
        },
        "rgb": None,
        "depth": None,
        # EXCLUDED from the content hash (SCHEMA.md §6.2) - holds a timestamp.
        "provenance": {
            "created_utc": _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "git_commit": _git_commit(),
            "python": platform.python_version(),
            "numpy": np.__version__,
            # how a twin was completed (`view_retries`, `turn_over_on_fixture`, `pose_retries`); the config says it was allowed
            **({"camera_redraws": view_attempt} if view_attempt else {}),
            **({"turned_over": True} if turned_over else {}),
            **({"pose_redraws": pose_attempt} if pose_attempt else {}),
        },
    }
    # ISO 2553 welding symbol per weld seam: derived from the blocks above, no draw
    # (weldgen/symbols.py; schema 2.4.1).
    apply_weld_symbols(scene)
    if cfg.get("emit_mps", False):        # D25, Phase 6c: derived, no random draw
        from .mps import mps_rule
        scene["mps"] = mps_rule(scene)
    if cfg.get("emit_tacks", False):      # D8/D38, Phase 7: derived, no random draw
        from .tacks import tack_rule
        scene["tacks"] = tack_rule(scene, arrays)
    return scene, arrays
