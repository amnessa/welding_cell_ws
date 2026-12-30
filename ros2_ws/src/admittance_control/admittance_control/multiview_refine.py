"""Multi-view close-range pose refinement: the JOINT REFINEMENT of touching parts
(step 3 of notes/multiview_refine_plan.md, designs D5-D7). Pure numpy; no ROS.

Input: the saved parts (CAD surface samples with outward normals, their saved
`pose_static`) and K views of the same static scene, each a cloud in the static frame
with normals facing that view's camera. Output: refined poses, what each view alone
says (spread, extrinsic estimate) and an accept/reject verdict per part.

The four guards against touching parts drifting into each other (plan D5):

1. **Ownership.** Every scene point belongs to the part whose registered surface is
   nearest; points within `dead_band_m` (4 mm) of two parts' surfaces at once are
   dropped (the strip where parts meet pulls both ways and the root does not need it).
   Ownership is fixed inside a solve and recomputed between rounds. The ICP's normal
   gate separates parts that meet at a right angle, so for a T ownership changes nothing
   (tested); it is there for parallel faces. Capping `max_corr_dist` at half the
   parallel-face gap (`parallel_gap_rule`) is available but OFF: in the synthetic lap
   joint no swap happened without it, and it cost correction range.
2. **A prior on the correction.** Each part minimises the point-to-plane energy plus
   `xi^T Sigma^-1 xi` (xi: the correction from the saved pose, in se(3) about the part's
   own centre; Sigma from `prior_sigma_mm` / `prior_sigma_deg`), scaled by the point
   noise so the two terms are in the same units: a MAP estimate with the saved pose as
   the prior. Where the views measure a direction the data wins; where they do not
   (a plate seen from above sliding in its own plane) the part stays put. The data's
   information matrix at the solution shows which directions were measured
   (`weak_directions`).
3. **The overlap rule.** Points on a part's faces near a neighbour (`contact_samples`)
   may not sink more than `penetration_tol_m` into the neighbour's box: a one-sided
   point-to-plane penalty against the box face, active only while penetrating. A gap
   costs nothing - the fit-up gap is real information, mode A measures it.
4. **Equal weight per view.** Each scene point carries 1/(points in its view), so the
   closest or densest view does not dominate.

Parts take turns (`rounds`, 2 by default: the cell registers two parts): each refines
against the others held at their current poses, the best-supported part (most owned
points) first.

The solver is a small Gauss-Newton loop of its own rather than `icp.icp_point_to_plane`
because the prior must be expressed about the part's centre (a 1 deg turn about the
base_link origin, 0.5 m away, would move the part 9 mm) and the overlap rule is a
second residual type; it reuses the ICP's building blocks (NNIndex, the normal gate,
Welsch weights). The ICP itself is unchanged.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from .icp import NNIndex, _rodrigues, _welsch_weight
from .multiview import _points_box_distance


@dataclass
class RefineConfig:
    noise_m: float = 0.0015               # point-to-plane noise of one scene point (D435, ~0.4 m)
    max_corr_m: float = 0.010
    min_corr_m: float = 0.003             # floor for the parallel-face rule
    # cap max_corr at half the smallest parallel-face gap between parts (D5 layer 1). OFF:
    # in the synthetic lap joint no swap happened even without ownership at 10 mm (the
    # lower plate's exposed top lies BESIDE the upper plate, never under its visible top),
    # while the cap cost correction range (a 6 mm error was corrected without it, stuck
    # with it). The gap is still measured and reported (AssemblyDiag.parallel_gap_m).
    parallel_gap_rule: bool = False
    normal_gate_deg: float = 60.0
    dead_band_m: float = 0.004
    own_max_m: float = 0.015              # scene points farther than this from every part: nobody's
    prior_sigma_mm: float = 3.0
    prior_sigma_deg: float = 1.0
    overlap_band_m: float = 0.008         # model points this close to a neighbour's box: contact samples
    contact_samples: int = 200
    # resting contact (2026-10-02): a part standing on another rests ON it - parts never
    # go into each other (the overlap rule) and do not float. Facing faces (outward normals
    # opposite within resting_facing_deg, e.g. the ear's foot on the base top) get a gentle
    # pull towards touching, weighted like resting_weight camera points per sample: where
    # the views measure the gap the data win and a real gap stays visible; where they
    # cannot see (a standing plate's rotation in its own plane, constrained only by 8 mm
    # edges) the pull decides. The gap that remains is measured and checked against the
    # ISO 5817:2023 no. 617 fillet root-gap limit at quality_level (weldgen's own
    # root_gap_limit): over it, a WARNING, not a rejection - a bad fit-up is information.
    # OFF by default (2026-10-02, the user's call): the gap must be MEASURED and warned
    # about - an operator who places a part too far off must be told. On the bench the
    # pull overrode the data (a synthetic 3 mm gap closed to < 1 mm, unwarned) and, with
    # the absolute observability rule, the views alone already determine the standing
    # plate (4 real runs, two registrations: consistent to 0.4 mm). Kept as an option for
    # scenes where resting is known and the views are poor.
    resting_contact: bool = False         # the faces that rest are the DOWN-facing ones (gravity)
    resting_weight: float = 1.0
    resting_facing_deg: float = 20.0
    quality_level: str = "C"
    penetration_tol_m: float = 0.0005
    overlap_weight: float = 10.0          # x the per-point data weight (1 / mean view size)
    rounds: int = 2
    max_iter: int = 30
    welsch_k: float = 3.0                 # nu starts at max(k * median |r|, p90 |r|), shrinks to noise_m
    observable_ratio: float = 0.05        # (kept for older callers; the criterion is absolute now)
    # a part direction counts as measured when its std (from the information of the data
    # AND the contacts, a point = noise_m) is at most this - absolute, as for d: a relative
    # rule called the ear's in-plane rotation "not measured" although its resting contact
    # (~50 samples) pinned it to a fraction of a mm, because the faces carry thousands
    observable_max_sigma_mm: float = 0.5
    # a direction of the extrinsic error d counts as determined when its standard deviation
    # (from the information, a point = noise_m) is at most this. Absolute, not relative: the
    # planned T views measure their weakest direction of d to 0.16 mm (actual errors
    # 0.2-0.33 mm over 4 noise draws) - a 5 % relative rule had thrown it away.
    extrinsic_max_sigma_mm: float = 0.5
    # online self-calibration: when this run's d (its determined part) exceeds
    # online_selfcal_min_mm, take R_cam d out of every view and refine again - the views
    # then agree and the parts land where they are (synthetic: within 0.5 mm, against a
    # 1.2 deg tilt the uncorrected joint fit had accepted). The ORIGINAL d is what the
    # persistent self-calibration records. Off: a d that large rejects every part instead.
    online_selfcal: bool = True
    online_selfcal_min_mm: float = 0.5
    # the estimate is linearised: after taking d out, the views may still say a few tenths
    # of a mm (bench 2026-10-02: 0.8 mm left after one pass, which the inner pass then
    # REJECTED as "the views disagree"). Iterate, adding what is left, up to this many times.
    online_selfcal_iters: int = 4
    converge_mm: float = 0.2
    converge_deg: float = 0.05
    # acceptance (plan D7)
    max_correction_mm: float = 20.0       # 10 until 2026-12-07, 15 until 2026-12-10 (see multiview_service.DEFAULTS)
    # 3 until 2026-10-02 (an ear correction of 3.07 deg was refused), 4 until 2026-10-15 (SP3's 4.5 deg refused),
    # 5 until 2026-12-02 (SP3's 5.27 deg refused although the fit was good: fitness 0.88, rmse 0.86 mm, gap
    # 0-0.7 mm). 10: the user's decision that day - the multi-view is the refinement and must be free to correct
    # what the one-view save got wrong (the save step's own ICP may correct up to 8 deg). The fit's own evidence
    # (fitness, overlap, the views' spread, the relative-pose rule) still judges every correction.
    max_correction_deg: float = 10.0
    min_fitness: float = 0.2
    max_penetration_mm: float = 1.0
    max_relative_mm: float = 2.0
    max_relative_deg: float = 1.0
    # parts (model names) HELD at their saved pose: not refined, not judged, and no part of
    # the camera-offset estimate; the others are refined against them. For a part the depth
    # camera cannot tell from what it lies on (2026-12-14: the 0.8 mm base sheet on the table
    # came out of the fit turned 16 deg THROUGH the table, fitness 0.19, and took the pipe's
    # good correction down with it). Its saved pose - flat on the table - was the right one.
    hold: tuple = ()
    # a flat plate lying down has the TABLE under it, held or not (`_on_the_table`): solid
    # downwards for the overlap rule. Until 2026-12-29 only a held part was; the day the 4 mm base
    # was no longer held, 9 of 13 captures put the pipe 3 to 9 mm into or below it (a 4 mm plate
    # judged alone shows at most 2 mm of overlap, and past its middle it pushes OUT AT THE BOTTOM)
    flat_plate_mm: float = 15.0           # at most this thick, and a fifth of its narrower side
    flat_plate_tilt_deg: float = 10.0
    # the parts are known to TOUCH (Phase 9: no gap is set by hand): a part standing on a flat
    # plate that comes out of the fit floating over it is lowered along the plate's normal until it
    # touches (`stand_on_plate`). Its height hangs on a thin upper rim: RM50 on its square end came
    # out 6.1 mm above the plate, its measured upper edge and the photos had it on the plate
    # (2026-12-29). Height only; the lean stays as measured. OFF by default: elsewhere a gap must
    # be measured and warned about (the user's call of 2026-10-02)
    stand_on_plate: bool = False
    stand_max_mm: float = 10.0            # a larger gap is not a height error of the fit: left alone
    # twin check (2026-12-16): a part whose model has a near-symmetry (part_shapes.MeshShape.
    # near_symmetries: a pipe with one cut end, turned end for end) may have been SAVED as its
    # twin - one view cannot tell, and neither can the fit quality here (S42: fitness 0.52
    # against 0.50). Before refining, both are fitted and compared on the measured points that
    # tell them apart and on the model surface that tells them apart (`resolve_twins`); the
    # saved pose is replaced by its twin only when there are `twin_min_points` of those and
    # their rms distance for the twin is at most `twin_ratio` of the saved model's.
    # 0.7 against the four S42 captures of 2026-12-14 (one pipe, cut end up in all four): the
    # two saved upside down read 0.54 and 0.51, the two saved right 5.7 and 6.2.
    twin_check: bool = True
    twin_ratio: float = 0.7
    twin_min_points: int = 40
    twin_differ_m: float = 0.0015         # a point tells two candidates apart when its distances to them differ by this
    # settling a CUT end (2026-12-17): a pipe standing on its mitred or saddle-cut end shows
    # every spin about its own axis the same, except at the cut, which is hidden in the joint.
    # FoundationPose, the twin check and the refinement got it 6 to 51 deg wrong (S76 on R101:
    # the gap along its foot ran from -10 to +13 mm, and the seam came out in pieces). The cut
    # was made to fit what it stands on, so the spin that makes the gap most even is the
    # physical one (`settle_cut`, as `curved_seams.settle_cut_spins` does for registered
    # parts). Taken when the gap range (2 to 98 %) then is at most `settle_fit_mm`, or a third
    # of before, and better by `settle_min_gain_mm`.
    settle_cut: bool = True
    settle_fit_mm: float = 2.0
    settle_min_gain_mm: float = 1.0
    settle_reach_mm: float = 15.0          # the cut end stands on a part whose surface it is this near (median)
    # flat plates that are exactly their drawings (2026-12-29, plate_outline.py): their place ON the
    # table comes from their outline in the views' height map, not from point matching. Only when
    # refine_assembly is given a locator (every part such a plate).
    plate_outline: bool = True
    # ... and then plates that touch may come out of the fit this much into each other: the noise of
    # two poses, which the contact step (plate_joints.settle) takes out. A warning, not a refusal;
    # refusing kept the one-view poses, further off (3 of 69 simulated runs)
    plate_overlap_mm: float = 3.0


@dataclass
class Part:
    name: str
    pts: np.ndarray                       # model-frame surface samples (m)
    nrm: np.ndarray                       # outward normals, model frame
    verts: np.ndarray                     # model-frame vertices (m) - for the box
    T_saved: np.ndarray                   # 4x4 pose_static
    # the camera that registered it (assembly.json T_static_camera): its share of a camera
    # translation error, R_scan d, sits in T_saved too - the online self-calibration takes
    # it out of the prior as well as out of the views
    T_scan: Optional[np.ndarray] = None
    # the true surface (part_shapes.Shape, from the registry): neighbours are judged against
    # it instead of the bounding box - a pipe, a band, a cut end (curved_seams_plan.md
    # step 5); None keeps the box
    shape: Optional[Any] = None
    shape_note: str = ""                  # why it has no shape (e.g. a stale registry entry)
    # a HELD part (RefineConfig.hold) is a support: what lies under it is the table, so it is
    # solid downwards. Without this a pipe pushed THROUGH a 0.8 mm base sheet reads at most
    # 0.4 mm of overlap (half the sheet) however far its end is below it (2026-12-16: 6 mm
    # below, reported 0.39 mm, accepted)
    support: bool = False
    # the part this one STANDS ON with its cut end (`_stands_on`, 2026-12-17): that neighbour is
    # judged FILLED for it (`MeshShape.filled_sdf`), so it cannot sink through a pipe's wall.
    # Only that way round: the base is not judged against the member filled - a member a few
    # degrees off at its one-view pose pushed the run pipe away 10 mm / 9 deg (S76 on R101)
    stands_on: str = ""


@dataclass
class View:
    pts: np.ndarray                       # static frame (m)
    nrm: np.ndarray                       # facing that view's camera
    R_cam: Optional[np.ndarray] = None    # camera rotation in the static frame (for the extrinsic estimate)
    t_cam: Optional[np.ndarray] = None    # camera position in the static frame (for the twin check: what it should see)


@dataclass
class AssemblyDiag:
    """What the views say together (D6): the extrinsic translation error `d` in the camera
    frame (`estimate_extrinsic`), only the components the views determine, its 3x3
    information (1/mm^2) for combining runs, and the directions they cannot see."""
    max_corr_m: float = 0.0
    parallel_gap_m: float = float("inf")  # smallest same-facing parallel gap between parts (reported)
    rounds_run: int = 0
    extrinsic_d_mm: Optional[np.ndarray] = None      # its DETERMINED part only (camera frame)
    extrinsic_info: Optional[np.ndarray] = None      # 3x3 information of d, 1/mm^2 (camera frame)
    extrinsic_weak: list[str] = field(default_factory=list)   # directions of d the views cannot see
    extrinsic_sigma_mm: Optional[np.ndarray] = None  # std per eigen-direction of the information
    extrinsic_cond: float = float("nan")             # smallest / largest eigenvalue of the information
    extrinsic_rms_mm: float = float("nan")           # point-to-plane RMS with d taken out
    applied_d_mm: Optional[np.ndarray] = None        # online self-calibration: d taken out of the views
    plates: Optional[dict] = None                    # plate_outline.Locator.info: what the outlines said
    residual_d_mm: Optional[np.ndarray] = None       # ... and what the corrected views still say


@dataclass
class PartResult:
    name: str
    T_saved: np.ndarray
    T: np.ndarray
    accepted: bool = True
    reason: str = ""
    n_owned: int = 0
    fitness: float = 0.0
    rmse_mm: float = float("nan")
    correction_mm: float = 0.0
    correction_deg: float = 0.0
    weak: list[str] = field(default_factory=list)
    weak_vectors: Optional[np.ndarray] = None   # (k, 6) unit, in (rho*w, t) coordinates
    max_penetration_mm: float = 0.0
    per_view: list[Optional[np.ndarray]] = field(default_factory=list)
    view_spread_mm: float = float("nan")
    view_spread_deg: float = float("nan")
    H: Optional[np.ndarray] = None        # data information at the joint pose, (rho*w, t)
    prior_shift_mm: float = 0.0           # online self-calibration: R_scan d taken out of the prior
    beyond_mm: float = 0.0                # ... and the correction beyond that (what the limits judge)
    beyond_deg: float = 0.0
    T_attempt: Optional[np.ndarray] = None   # the refined pose before judge/fallback (kept for the report)
    gaps_mm: dict = field(default_factory=dict)   # neighbour -> (min, max) gap of the faces resting on it
    gap_limit_mm: dict = field(default_factory=dict)  # neighbour -> ISO 5817 no. 617 limit used
    warnings: list = field(default_factory=list)
    held: bool = False                    # RefineConfig.hold: kept at its saved pose on purpose
    # twin check: what was done to the saved pose before refining ("" = nothing), the pose as
    # it was really saved (T_saved is then the turned one: the limits judge the correction
    # beyond the turn), and the scores (mm) of every candidate, for the record
    turned: str = ""
    T_registered: Optional[np.ndarray] = None
    twin_scores: list = field(default_factory=list)
    settled: str = ""                     # settle_cut: what was done to the spin, and why


# ---------------------------------------------------------------- small helpers -------
def _T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def _rotvec(R: np.ndarray) -> np.ndarray:
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    if th < 1e-12:
        return np.zeros(3)
    return th / (2 * np.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def pose_delta(Ta: np.ndarray, Tb: np.ndarray, about: Optional[np.ndarray] = None) -> tuple[float, float]:
    """(mm, deg) between two poses of one part: the rotation angle and how far the point
    `about` (default: the pose's origin) moves."""
    p = np.zeros(3) if about is None else np.asarray(about, float)
    pa = Ta[:3, :3] @ p + Ta[:3, 3]
    pb = Tb[:3, :3] @ p + Tb[:3, 3]
    return float(np.linalg.norm(pb - pa) * 1000), float(np.degrees(np.linalg.norm(_rotvec(Tb[:3, :3] @ Ta[:3, :3].T))))


#: how far below its top face a held part counts as solid (the table is under it)
SUPPORT_DEPTH_M = 0.05


def box_of(part: Part, T: np.ndarray, filled: bool = False) -> dict[str, Any]:
    """A neighbour as the overlap rule sees it: its bounding box, plus - when the part has
    a registered `shape` - that shape at pose T, which `signed_distance_box` and
    `neighbour_distance` then use instead of the box."""
    lo, hi = part.verts.min(0), part.verts.max(0)
    out = {"name": part.name, "type": "box", "centre": T[:3, :3] @ ((lo + hi) / 2) + T[:3, 3],
           "R": T[:3, :3].copy(), "half": (hi - lo) / 2, "group": "scene"}
    if part.shape is not None:
        out["shape"], out["T"] = part.shape, np.asarray(T, float).copy()
        out["filled"] = bool(filled)
    if part.support:
        # the same footprint, from the part's top face SUPPORT_DEPTH_M downwards (its thin axis,
        # turned towards the ground): the part and the table under it as one block
        k = int(np.argmin(out["half"]))
        down = -np.sign(out["R"][2, k]) or -1.0
        half = out["half"].copy()
        half[k] = out["half"][k] + SUPPORT_DEPTH_M / 2.0
        out["support"] = {"centre": out["centre"] + out["R"][:, k] * down * SUPPORT_DEPTH_M / 2.0,
                          "R": out["R"], "half": half}
    return out


def _on_the_table(parts: Sequence[Part], poses: Sequence[np.ndarray], cfg: RefineConfig) -> list[Part]:
    """The parts with `support` set on those that have the table under them: the held ones, and
    every flat plate lying down that lies on no other plate (see RefineConfig.flat_plate_mm)."""
    flat = {}
    for i, p in enumerate(parts):
        ext = np.ptp(p.verts, axis=0)
        k = int(np.argmin(ext))
        T = np.asarray(poses[i], float)
        if ext[k] * 1000.0 <= cfg.flat_plate_mm and ext[k] <= 0.2 * np.sort(ext)[1] \
                and abs(T[2, k]) >= np.cos(np.radians(cfg.flat_plate_tilt_deg)):
            flat[i] = (k, T[:3, :3] @ ((p.verts.min(0) + p.verts.max(0)) / 2) + T[:3, 3])

    def lies_on(i: int, j: int) -> bool:
        """Plate i's footprint is over plate j's, and i is the higher one."""
        k, cj = flat[j]
        x = (posed(parts[i], np.asarray(poses[i], float))[0] - cj) @ np.asarray(poses[j], float)[:3, :3]
        half = np.ptp(parts[j].verts, axis=0) / 2
        side = [a for a in range(3) if a != k]
        return flat[i][1][2] > cj[2] + 0.001 and float(np.all(np.abs(x[:, side]) < half[side], axis=1).mean()) > 0.02

    return [dataclasses.replace(p, support=True) if not p.support and (
                p.name in cfg.hold or (i in flat and not any(lies_on(i, j) for j in flat if j != i))) else p
            for i, p in enumerate(parts)]


def stand_on_plate(parts: Sequence[Part], poses: Sequence[np.ndarray], cfg: RefineConfig,
                   only: Sequence[int]) -> dict[int, dict[str, Any]]:
    """{index: {"D": 4x4 to apply on the left of its pose (metres), "note"}} for the parts that float
    over the flat plate they stand on (see RefineConfig.stand_on_plate)."""
    out: dict[int, dict[str, Any]] = {}
    marked = _on_the_table(parts, poses, cfg)
    for i in only:
        if marked[i].support:
            continue
        v = parts[i].verts @ np.asarray(poses[i], float)[:3, :3].T + np.asarray(poses[i], float)[:3, 3]
        for j, q in enumerate(marked):
            ext = np.ptp(q.verts, axis=0)
            k = int(np.argmin(ext))
            if j == i or not q.support or ext[k] * 1000.0 > cfg.flat_plate_mm:
                continue
            bx = box_of(q, poses[j])
            up = bx["R"][:, k] * (np.sign(bx["R"][2, k]) or 1.0)
            loc = (v - bx["centre"]) @ bx["R"]
            over = np.all(np.abs(np.delete(loc, k, axis=1)) < np.delete(bx["half"], k), axis=1)
            if not over.any():
                continue
            low = float(((v[over] - bx["centre"]) @ up).min() - bx["half"][k])
            # its lowest point over the plate is its foot (a part leaning out past the plate's edge
            # and down beside it does not stand on it)
            if low <= cfg.penetration_tol_m or low * 1000.0 > cfg.stand_max_mm or \
                    float(((v - bx["centre"]) @ up).min() - bx["half"][k]) < low - 0.001:
                continue
            out[i] = {"D": _T(np.eye(3), -low * up), "base": q.name, "mm": low * 1000.0,
                      "note": f"lowered {low * 1000.0:.1f} mm until it touches {q.name} (it floated; the parts are known to touch)"}
            break
    return out


def _neighbours(parts: Sequence[Part], poses: Sequence[np.ndarray], i: int) -> list[dict[str, Any]]:
    """Part i's neighbours as the overlap rule sees them; the one it stands on, filled."""
    return [box_of(parts[j], poses[j], filled=bool(parts[i].stands_on) and parts[j].name == parts[i].stands_on)
            for j in range(len(parts)) if j != i]


def _shifted(bx: dict[str, Any], c: np.ndarray) -> dict[str, Any]:
    """The neighbour in coordinates shifted by -c (refine_part works about a part's centre)."""
    out = {**bx, "centre": bx["centre"] - c}
    if "support" in bx:
        out["support"] = {**bx["support"], "centre": bx["support"]["centre"] - c}
    if "T" in bx:
        T = bx["T"].copy()
        T[:3, 3] = T[:3, 3] - c
        out["T"] = T
    return out


def neighbour_distance(p: np.ndarray, bx: dict[str, Any]) -> np.ndarray:
    """Unsigned distance of points to a neighbour (0 inside): its shape, else its box."""
    if "shape" in bx or "support" in bx:
        return np.maximum(signed_distance_box(p, bx)[0], 0.0)
    return _points_box_distance(p, bx)


def signed_distance_box(p: np.ndarray, bx: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """Signed distance of points to a neighbour (negative inside) and the outward normal of
    the surface that distance is measured to: the neighbour's registered shape when it has
    one (`box_of`), else its box (the nearest face from inside)."""
    if "support" in bx:                         # a held part: its own surface or the block under it
        own = {k: v for k, v in bx.items() if k != "support"}
        sd, n = signed_distance_box(p, own)
        sd2, n2 = signed_distance_box(p, {**bx["support"], "name": bx["name"]})
        deeper = sd2 < sd
        return np.where(deeper, sd2, sd), np.where(deeper[:, None], n2, n)
    if "shape" in bx:
        T = bx["T"]
        # the part a member stands on counts as FILLED when it is a pipe: what passes through
        # its wall into the bore is inside it (`MeshShape.filled_sdf`; a Shape has no such call)
        f = (getattr(bx["shape"], "filled_sdf", None) if bx.get("filled") else None) or bx["shape"].sdf
        sd, n_cad = f((np.asarray(p, float) - T[:3, 3]) @ T[:3, :3])
        return sd, n_cad @ T[:3, :3].T
    local = (p - bx["centre"]) @ bx["R"]
    q = np.abs(local) - bx["half"]
    outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
    inside = np.minimum(q.max(axis=1), 0.0)
    sd = outside + inside
    k = np.argmax(q, axis=1)                                    # the face the point is nearest to
    n_local = np.zeros_like(local)
    n_local[np.arange(len(p)), k] = np.sign(local[np.arange(len(p)), k]) + (local[np.arange(len(p)), k] == 0)
    return sd, n_local @ bx["R"].T


def posed(part: Part, T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return part.pts @ T[:3, :3].T + T[:3, 3], part.nrm @ T[:3, :3].T


# ---------------------------------------------------------------- guard 1: ownership --
def ownership(scene: np.ndarray, parts: Sequence[Part], poses: Sequence[np.ndarray],
              cfg: RefineConfig) -> np.ndarray:
    """Owner index per scene point: the part with the nearest registered surface; -1 for
    points within `dead_band_m` of two parts' surfaces at once, or farther than
    `own_max_m` from every part."""
    d = np.stack([NNIndex(posed(p, T)[0]).query(scene)[1] for p, T in zip(parts, poses)], axis=1)
    order = np.sort(d, axis=1)
    owner = np.argmin(d, axis=1)
    owner = np.where(order[:, 0] > cfg.own_max_m, -1, owner)
    if d.shape[1] > 1:
        owner = np.where(order[:, 1] < cfg.dead_band_m, -1, owner)
    return owner


def parallel_face_gap(parts: Sequence[Part], poses: Sequence[np.ndarray], cfg: RefineConfig,
                      view_dirs: Optional[np.ndarray] = None, lateral_m: float = 0.005) -> float:
    """The smallest gap between same-facing parallel faces of DIFFERENT parts that sit one
    above the other (within `lateral_m` sideways), touching faces excluded - the case the
    normal gate cannot separate (a lap joint: the two top faces). Only faces turned
    towards at least one view count (`view_dirs`: the optical axes): the base's underside
    and the ear's foot face are 8.9 mm apart and both face down, and no camera above the
    table ever confuses them. inf when there is none."""
    best = np.inf
    surf = []
    for p, T in zip(parts, poses):
        pw, nw = posed(p, T)
        if view_dirs is not None and len(view_dirs):
            seen = (nw @ (-np.asarray(view_dirs)).T).max(axis=1) > 0.1
            pw, nw = pw[seen], nw[seen]
        surf.append((pw, nw))
    for i in range(len(parts)):
        for j in range(len(parts)):
            if i == j:
                continue
            (pi, ni), (pj, nj) = surf[i], surf[j]
            if len(pi) == 0 or len(pj) == 0:
                continue
            idx = NNIndex(pj)
            k = min(8, len(pj))
            nb, _ = idx.knn(pi, k)
            nb = np.atleast_2d(nb)
            for c in range(nb.shape[1]):
                q, nq = pj[nb[:, c]], nj[nb[:, c]]
                same = np.einsum("ij,ij->i", ni, nq) > 0.95
                v = q - pi
                along = np.abs(np.einsum("ij,ij->i", v, ni))
                lat = np.linalg.norm(v - np.einsum("ij,ij->i", v, ni)[:, None] * ni, axis=1)
                ok = same & (lat < lateral_m) & (along > 2 * cfg.penetration_tol_m + 0.001)
                if ok.any():
                    best = min(best, float(along[ok].min()))
    return best


def corr_distance(parts, poses, cfg: RefineConfig, view_dirs: Optional[np.ndarray] = None) -> float:
    """`max_corr_m`, or with `parallel_gap_rule` at most half the parallel-face gap."""
    if not cfg.parallel_gap_rule:
        return cfg.max_corr_m
    gap = parallel_face_gap(parts, poses, cfg, view_dirs)
    return float(np.clip(gap / 2, cfg.min_corr_m, cfg.max_corr_m)) if np.isfinite(gap) else cfg.max_corr_m


# ---------------------------------------------------------------- one part -------------
def contact_samples(part: Part, T: np.ndarray, neighbours: Sequence[dict[str, Any]], cfg: RefineConfig,
                    rng: Optional[np.random.Generator] = None) -> np.ndarray:
    """(N, 6) model-frame points and outward normals of `part` within `overlap_band_m` of a
    neighbour's box at pose T: the faces the overlap rule and the resting contact watch."""
    if not neighbours:
        return np.zeros((0, 6))
    pw, _ = posed(part, T)
    d = np.min([neighbour_distance(pw, b) for b in neighbours], axis=0)
    sel = np.flatnonzero(d < cfg.overlap_band_m)
    if len(sel) > cfg.contact_samples:
        sel = (rng or np.random.default_rng(0)).choice(sel, cfg.contact_samples, replace=False)
    return np.hstack([part.pts[sel], part.nrm[sel]])


def refine_part(part: Part, T_start: np.ndarray, T_prior: np.ndarray, scene: np.ndarray,
                scene_n: np.ndarray, scene_w: np.ndarray, neighbours: Sequence[dict[str, Any]],
                contacts: np.ndarray, cfg: RefineConfig, max_corr: Optional[float] = None,
                use_prior: bool = True, translation_only: bool = False) -> tuple[np.ndarray, dict[str, Any]]:
    """One part's MAP pose against its owned scene points (guards 2-4).

    Works about the part's centre: everything is shifted by -c, so the rotation part of
    the correction (and of the prior) turns about the part itself. Returns (T, info) with
    fitness, rmse, the data information matrix H (6x6, in (rho*w, t) coordinates, rho the
    part's radius) and the largest penetration.

    `translation_only` (with `use_prior=False`) is the per-view diagnostic: a camera
    translation error shifts a view's cloud rigidly, so that view's pose must differ from
    the joint one by a translation only - letting it turn, or pulling it back with the
    prior, bent the per-view poses and biased the extrinsic estimate by up to 1.5 mm."""
    max_corr = cfg.max_corr_m if max_corr is None else max_corr
    c = T_prior[:3, :3] @ part.pts.mean(0) + T_prior[:3, 3]
    S = _T(np.eye(3), -c)
    T = S @ T_start
    T0 = S @ T_prior
    q_all, n_all = scene - c, scene_n
    rho = float(np.percentile(np.linalg.norm(part.pts - part.pts.mean(0), axis=1), 90))
    cos_gate = np.cos(np.radians(cfg.normal_gate_deg))
    w_mean = float(np.mean(scene_w)) if len(scene_w) else 1.0
    prior_L = np.concatenate([np.full(3, cfg.noise_m / np.radians(cfg.prior_sigma_deg)),
                              np.full(3, cfg.noise_m / (cfg.prior_sigma_mm / 1000))])
    nb_shift = [_shifted(b, c) for b in neighbours]
    info: dict[str, Any] = {"fitness": 0.0, "rmse": float("nan"), "H": np.zeros((6, 6)), "penetration": 0.0}
    if len(q_all) < 6:
        return T_start.copy(), info
    index = NNIndex(q_all)
    nu = None
    for it in range(cfg.max_iter):
        R, t = T[:3, :3], T[:3, 3]
        src = part.pts @ R.T + t
        srcn = part.nrm @ R.T
        idx, dist = index.query(src)
        qn = n_all[idx]
        r = np.einsum("ij,ij->i", src - q_all[idx], qn)
        ok = (dist < max_corr) & (np.einsum("ij,ij->i", srcn, qn) >= cos_gate)
        if ok.sum() < 6:
            break
        if nu is None:
            # from the 90th percentile too: when most matched points slide along their
            # faces (residual 0) the median says nothing, and the few faces that DO see
            # the error (a plate's end faces, 3 mm) were weighted away before the first step
            ra = np.abs(r[ok])
            nu = max(cfg.welsch_k * float(np.median(ra)), float(np.percentile(ra, 90)), cfg.noise_m)
        wv = scene_w[idx] / w_mean
        w = np.where(ok, _welsch_weight(np.abs(r), nu) * wv, 0.0)
        sw = np.sqrt(w)
        rows = [np.hstack((np.cross(src, qn), qn)) * sw[:, None]]
        rhs = [-r * sw]
        # overlap rule: contact samples may not sink deeper than penetration_tol into a neighbour
        pen = 0.0
        if len(contacts) and nb_shift:
            s = contacts[:, :3] @ R.T + t
            ns = contacts[:, 3:] @ R.T
            cos_face = np.cos(np.radians(cfg.resting_facing_deg))
            for b in nb_shift:
                sd, nb_n = signed_distance_box(s, b)
                act = sd < -cfg.penetration_tol_m
                pen = max(pen, float(-sd.min()))
                if act.any():
                    ow = np.sqrt(cfg.overlap_weight)
                    rows.append(np.hstack((np.cross(s[act], nb_n[act]), nb_n[act])) * ow)
                    rhs.append(-(sd[act] + cfg.penetration_tol_m) * ow)
                if cfg.resting_contact:
                    # resting: facing faces not penetrating are pulled gently towards touching
                    # only a face pointing DOWN rests on its neighbour (gravity): the part on
                    # top rests on the one below, never the other way - pulling the base's top
                    # up to the ear's foot tilted the base after the ear and made the two
                    # chase each other (bench, 2026-10-02: the base differed 2-3 mm run to run)
                    rest = (~act) & (np.einsum("ij,ij->i", ns, nb_n) < -cos_face) & (ns[:, 2] < -cos_face)
                    if rest.any():
                        rw = np.sqrt(cfg.resting_weight)
                        rows.append(np.hstack((np.cross(s[rest], nb_n[rest]), nb_n[rest])) * rw)
                        rhs.append(-sd[rest] * rw)
        # prior: xi = the left correction from the prior pose, (rotvec, translation) about c
        if use_prior:
            D = T @ np.linalg.inv(T0)
            xi = np.concatenate([_rotvec(D[:3, :3]), D[:3, 3]])
            rows.append(np.diag(prior_L))
            rhs.append(-prior_L * xi)
        A = np.vstack(rows)
        b = np.concatenate(rhs)
        if translation_only:
            xt, *_ = np.linalg.lstsq(A[:, 3:], b, rcond=None)
            x = np.concatenate([np.zeros(3), xt])
        else:
            x, *_ = np.linalg.lstsq(A, b, rcond=None)
        T = _T(_rodrigues(x[:3]), x[3:]) @ T
        nu = max(nu * 0.7, cfg.noise_m)
        if np.linalg.norm(x[3:]) < 1e-6 and np.linalg.norm(x[:3]) < 1e-6 and nu <= cfg.noise_m * 1.0001:
            break
    # final metrics and the data information matrix (rotation scaled by rho -> metres)
    R, t = T[:3, :3], T[:3, 3]
    src = part.pts @ R.T + t
    srcn = part.nrm @ R.T
    idx, dist = index.query(src)
    qn = n_all[idx]
    r = np.einsum("ij,ij->i", src - q_all[idx], qn)
    ok = (dist < max_corr) & (np.einsum("ij,ij->i", srcn, qn) >= cos_gate)
    J = np.hstack((np.cross(src[ok], qn[ok]) / rho, qn[ok]))
    wv = (scene_w[idx] / w_mean)[ok]
    info["H"] = (J * wv[:, None]).T @ J
    info["rho"] = rho
    info["fitness"] = float(ok.mean())
    info["rmse"] = float(np.sqrt(np.mean(r[ok] ** 2))) if ok.any() else float("nan")
    info["gaps"] = {}
    if len(contacts) and nb_shift:
        s = contacts[:, :3] @ R.T + t
        ns = contacts[:, 3:] @ R.T
        info["penetration"] = max(0.0, max(float(-signed_distance_box(s, b)[0].min()) for b in nb_shift))
        cos_face = np.cos(np.radians(cfg.resting_facing_deg))
        for b in nb_shift:
            sd, nb_n = signed_distance_box(s, b)
            facing = (np.einsum("ij,ij->i", ns, nb_n) < -cos_face) & (ns[:, 2] < -cos_face)
            if facing.sum() >= 3:                     # the gap along the faces resting on b (pointing down)
                info["gaps"][b["name"]] = (float(sd[facing].min()), float(sd[facing].max()))
                if cfg.resting_contact:
                    # the resting contact MEASURES directions too (a standing plate's height
                    # and its rotation in its own plane, which the views hardly see): its
                    # information joins the data's, so the observability report and the
                    # fit-up rule count those directions as determined
                    Jc = np.hstack((np.cross(s[facing], nb_n[facing]) / rho, nb_n[facing]))
                    info["H"] = info["H"] + cfg.resting_weight * (Jc.T @ Jc)
    return _T(np.eye(3), c) @ T, info


def weak_directions(H: np.ndarray, noise_m: float, max_sigma_mm: float) -> tuple[list[str], np.ndarray]:
    """Directions hardly measured: eigenvectors of H (rho*w, t; a point of weight 1 has
    std noise_m) whose std noise_m / sqrt(eigenvalue) exceeds max_sigma_mm. Described as
    a slide (translation-dominated) or a turn."""
    lam, V = np.linalg.eigh(H)
    if lam.max() <= 0:
        return ["nothing measured"], np.eye(6)
    lam_min = (noise_m * 1000 / max_sigma_mm) ** 2
    weak = [(l, V[:, k]) for k, l in enumerate(lam) if l < lam_min]
    out = []
    for l, v in weak:
        rot, tr = v[:3], v[3:]
        if np.linalg.norm(tr) >= np.linalg.norm(rot):
            a = tr / np.linalg.norm(tr)
            out.append(f"slide along {np.round(a, 2).tolist()}")
        else:
            a = rot / np.linalg.norm(rot)
            out.append(f"turn about {np.round(a, 2).tolist()}")
    return out, (np.array([v for _, v in weak]) if weak else np.zeros((0, 6)))


def _symmetric_spin(weak: list[str], wv: np.ndarray, part: Part, T: np.ndarray
                    ) -> tuple[list[str], np.ndarray]:
    """A pipe with two flat ends looks the same at any spin about its own axis, so no view
    can measure that spin, and it changes no fit-up either. It is named as such and dropped
    from the vectors the relative-pose rule (`judge`) checks; the prior holds it."""
    axis = None if part.shape is None else part.shape.symmetry_axis
    if axis is None or not len(wv):
        return weak, wv
    a = np.asarray(T, float)[:3, :3] @ axis
    a /= np.linalg.norm(a)
    names, keep = [], []
    for k, (name, v) in enumerate(zip(weak, wv)):
        rot, tr = v[:3], v[3:]
        if np.linalg.norm(rot) > np.linalg.norm(tr) and abs(rot @ a) > 0.95 * np.linalg.norm(rot):
            names.append("spin about its own axis (symmetric: needs no measuring)")
        else:
            names.append(name)
            keep.append(k)
    return names, (wv[keep] if keep else np.zeros((0, 6)))


# ---------------------------------------------------------------- the assembly ---------
def _stack(views: Sequence[View]):
    pts = np.vstack([v.pts for v in views])
    nrm = np.vstack([v.nrm for v in views])
    lab = np.concatenate([np.full(len(v.pts), k) for k, v in enumerate(views)])
    w = np.concatenate([np.full(len(v.pts), 1.0 / max(len(v.pts), 1)) for v in views])
    return pts, nrm, w, lab


def _unseen(p: Part, T: np.ndarray, T_other: Optional[np.ndarray], views: Sequence[View], trees: Sequence[Any],
            cfg: RefineConfig) -> np.ndarray:
    """Model-side evidence for the twin check: the surface of the model at pose T that the
    model at T_other does NOT have (farther than `twin_differ_m` from it; all of it when
    T_other is None), wherever a view
    should have seen it - facing that camera within `normal_gate_deg` and not hidden by the
    part itself - with the distance (clipped at `max_corr_m`) to that view's nearest
    measured point. A pipe standing on its square end, saved cut end down: the fit lifts it
    until its ends are where the real ends are, every measured point then lies on the model,
    and only the wall the model has in the notches of the real cut end, where the camera saw
    nothing, tells (S42, capture 20261214-165445).

    Other parts are not checked for hiding it, nor the image border: both candidates differ
    in the same places, so what is hidden for one is hidden for the other."""
    xw, nw = posed(p, T)
    far = (np.ones(len(xw), bool) if T_other is None else
           np.abs(p.shape.sdf((xw - T_other[:3, 3]) @ T_other[:3, :3])[0]) > cfg.twin_differ_m)
    out = [np.zeros(0)]
    if not far.any() or not hasattr(p.shape, "first_hit"):
        return out[0]
    xs, ns = xw[far], nw[far]
    cos_gate = np.cos(np.radians(cfg.normal_gate_deg))
    for v, tree in zip(views, trees):
        if v.t_cam is None or tree is None:
            continue
        ray = v.t_cam - xs
        L = np.linalg.norm(ray, axis=1)
        u = ray / L[:, None]
        see = np.einsum("ij,ij->i", ns, u) > cos_gate
        if not see.any():
            continue
        o = (xs[see] + 5e-4 * u[see] - T[:3, 3]) @ T[:3, :3]
        see[np.flatnonzero(see)[p.shape.first_hit(o, u[see] @ T[:3, :3]) < L[see]]] = False
        if see.any():
            out.append(np.minimum(tree.query(xs[see])[1], cfg.max_corr_m))
    return np.concatenate(out)


def resolve_twins(parts: Sequence[Part], views: Sequence[View], cfg: RefineConfig,
                  rng: Optional[np.random.Generator] = None,
                  use_ownership: bool = True) -> tuple[list[Part], dict[int, dict]]:
    """The twin check (`RefineConfig.twin_check`): for every part that is not held and whose
    shape knows near-symmetries, fit the model as saved and as each class of twin (one
    part alone, the others at their saved poses), take each class's best turn, and compare
    the best of another class with the best of the saved one - and, failing that, the best
    turn within the saved class with the saved pose - on what TELLS THEM APART, both ways:

      * the measured points whose distance to the two models differs by more than
        `twin_differ_m` (the part's points: within `own_max_m` of it in some class and
        nearer to it than to any other part): how far are they from each model;
      * the surface each model has and the other has not, where a view should have seen it
        (`_unseen`): how far is the nearest measured point of that view.

    Why not the fit's own numbers, nor the distance over all the points: the wall is the
    same wall either way, so fitness and rmse hardly move (S42: 0.52 against 0.50), and over
    all the part's points the rms distance is the sensor's noise (2.14 against 1.97 mm for
    the pipe that WAS upside down, 2.12 against 2.14 mm for one that was not).

    Returns (parts, with the saved pose of a turned part replaced by its twin; {index:
    {"note", "T_registered", "scores"}} for the parts that were compared)."""
    out, found = list(parts), {}
    idx = [i for i, p in enumerate(parts)
           if p.name not in cfg.hold and callable(getattr(p.shape, "near_symmetries", None))]
    if not idx or not views:
        return out, found
    pts, nrm, w, _ = _stack(views)
    trees = [NNIndex(v.pts) if len(v.pts) else None for v in views]
    for i in idx:
        classes = parts[i].shape.near_symmetries()
        if not classes:
            continue
        marked = _on_the_table(out, [q.T_saved for q in out], cfg)
        p = marked[i]
        poses = [np.asarray(q.T_saved, float).copy() for q in marked]
        nbrs = _neighbours(marked, poses, i)
        d_other = (np.min([neighbour_distance(pts, b) for b in nbrs], axis=0) if nbrs
                   else np.full(len(pts), np.inf))
        dist = lambda T, x: np.abs(p.shape.sdf((x - T[:3, 3]) @ T[:3, :3])[0])

        def fit(G: np.ndarray) -> np.ndarray:
            """The part alone, fitted from its saved pose turned by G."""
            T0 = p.T_saved @ G
            T = T0.copy()
            for _ in range(2):
                trial = list(poses)
                trial[i] = T
                mine = (ownership(pts, marked, trial, cfg) == i) if use_ownership else np.ones(len(pts), bool)
                if mine.sum() < 50:
                    break
                T, _info = refine_part(p, T, T0, pts[mine], nrm[mine], w[mine], nbrs,
                                       contact_samples(p, T, nbrs, cfg, rng), cfg, cfg.max_corr_m)
            return T

        first = [fit(c["turns"][0][1]) for c in classes]
        d_self = np.min([dist(T, pts) for T in first], axis=0)
        use = (d_self < cfg.own_max_m) & (d_other > np.maximum(cfg.dead_band_m, d_self))
        if use.sum() < 200:
            continue
        q = pts[use]

        def cost(Tc: np.ndarray) -> float:
            """How badly the model at Tc and the views disagree, both ways, over everything
            (mm^2, summed). Only for turns of ONE class at ONE fit: there the wall is the same
            wall, so the difference between two turns is their ends alone."""
            u = _unseen(p, Tc, None, views, trees, cfg)
            return float(np.sum(np.minimum(dist(Tc, q), cfg.max_corr_m) ** 2) + np.sum(u ** 2)) * 1e6

        def compare(Tc: np.ndarray, Tr: np.ndarray) -> dict:
            """The model at Tc against the model at Tr, on what tells the two apart."""
            d, dr = np.minimum(dist(Tc, q), cfg.max_corr_m), np.minimum(dist(Tr, q), cfg.max_corr_m)
            tell = np.abs(d - dr) > cfg.twin_differ_m
            ur, uc = _unseen(p, Tr, Tc, views, trees, cfg), _unseen(p, Tc, Tr, views, trees, cfg)
            nr, nc = int(tell.sum()) + len(ur), int(tell.sum()) + len(uc)
            ssr = float(np.sum(dr[tell] ** 2) + np.sum(ur ** 2)) * 1e6
            ssc = float(np.sum(d[tell] ** 2) + np.sum(uc ** 2)) * 1e6
            m = {"n": min(nr, nc), "gain": ssr - ssc, "points": int(tell.sum()), "surface_saved": len(ur),
                 "surface_turned": len(uc), "saved_mm": float(np.sqrt(ssr / nr)) if nr else float("nan"),
                 "turned_mm": float(np.sqrt(ssc / nc)) if nc else float("nan")}
            m["better"] = bool(m["n"] >= cfg.twin_min_points and m["turned_mm"] <= cfg.twin_ratio * m["saved_mm"])
            return m

        # 1. each class: its best turn, by the cost over everything at one fit of the class. The
        #    class is fitted from its first turn; when another turn comes out best it is fitted
        #    again from THAT turn and the turns are ranked once more (a cut end fitted a quarter
        #    turn off drags the whole fit with it, and then no turn of the class looks right)
        tops = []                                          # per class: (deg, G, pose of that turn, pose of the class's first turn)
        for ci, c in enumerate(classes):
            G_a, T_a = c["turns"][0][1], first[ci]
            for again in (False, True):
                pose = lambda G: T_a @ np.linalg.inv(G_a) @ G
                deg, G = min(c["turns"], key=lambda t: cost(pose(t[1])))
                if again or G is G_a:
                    break
                G_a, T_a = G, fit(G)
            tops.append((float(deg), G, pose(G), pose(c["turns"][0][1])))
        # 2. another class than the saved one (end for end, upside down): its best turn against
        #    the saved class's best turn. 3. else another turn within the saved class, against
        #    the saved pose AT THE SAME FIT (two fits of one model differ by more than a turn does)
        best, scores = None, []
        for ci in range(1, len(classes)):
            m = compare(tops[ci][2], tops[0][2])
            scores.append({"turn": classes[ci]["label"], "deg": tops[ci][0], **{k: (round(v, 2) if isinstance(v, float) else v)
                                                                         for k, v in m.items() if k != "gain"}})
            if m["better"] and (best is None or m["gain"] > best[0]):
                best = (m["gain"], classes[ci]["label"], tops[ci][0], tops[ci][1], m["n"], m["saved_mm"], m["turned_mm"])
        if tops[0][0] != 0.0:
            m = compare(tops[0][2], tops[0][3])
            scores.append({"turn": classes[0]["label"], "deg": tops[0][0], **{k: (round(v, 2) if isinstance(v, float) else v)
                                                                        for k, v in m.items() if k != "gain"}})
            if best is None and m["better"]:
                best = (m["gain"], classes[0]["label"], tops[0][0], tops[0][1], m["n"], m["saved_mm"], m["turned_mm"])
        found[i] = {"note": "", "T_registered": np.asarray(parts[i].T_saved, float).copy(), "scores": scores}
        if best is not None:
            _, lab, deg, G, n, r0, r1 = best
            how = (f"turned {deg:.0f} deg about its own axis" if lab == "as registered"
                   else lab + (f" and {deg:.0f} deg about its own axis" if deg else ""))
            found[i]["note"] = (f"the saved pose was the part's twin, so the model was {how} before refining: what "
                                f"tells the two apart ({n} measured points and model points the views should have "
                                f"seen) is off by {r1:.1f} mm (rms) that way and by {r0:.1f} mm as saved (one view "
                                f"cannot tell them apart)")
            out[i] = dataclasses.replace(parts[i], T_saved=np.asarray(parts[i].T_saved, float) @ G)
    return out, found


def _spin(t: dict[str, Any], psi: float) -> np.ndarray:
    """4x4 (CAD frame, metres): a turn by psi (rad) about a fitted tube's own axis."""
    T = np.asarray(t["T"], float).copy()
    T[:3, 3] /= 1000.0
    c, s_ = np.cos(psi), np.sin(psi)
    Rz = np.eye(4)
    Rz[:2, :2] = [[c, -s_], [s_, c]]
    return T @ Rz @ np.linalg.inv(T)


def settle_cut(parts: Sequence[Part], poses: Sequence[np.ndarray], cfg: RefineConfig,
               only: Optional[Sequence[int]] = None, strict: bool = True,
               stands: Optional[dict[int, int]] = None) -> dict[int, dict[str, Any]]:
    """For every part that stands on its CUT end (`MeshShape.tube` with a cut base, not held):
    the turn about its own axis that rests the cut evenly on what it stands on. Returns
    {index: {"M": 4x4 to apply on the right of its pose (metres), "note", "base", "spin_deg",
    "range_before_mm", "range_after_mm"}} for the turns worth taking (see RefineConfig).

    The cut end's RIM (the scan's outer edge there) is turned in 1 deg steps, then 0.05 deg,
    and its signed distance to each neighbour - a pipe filled, a held sheet with the table
    under it - is taken; the range of those distances (2 to 98 %) is how unevenly it rests.

    `strict=False` is for the one-view poses, before refining: their axes are a few degrees
    off, so no spin makes the cut rest evenly (S76 on R101: 27.5 mm at the saved spin, 9.3 mm
    at the best one, 1.6 mm at the same spin once refined). There the best spin is taken as
    the start when it stands out (at most half the median range over all spins); the strict
    rule decides after refining. `stands`, when given, is filled with {part: the part its cut
    end stands on}, whether a turn was worth taking or not."""
    out: dict[int, dict[str, Any]] = {}
    stands = {} if stands is None else stands
    marked = _on_the_table(parts, poses, cfg)
    for i, p in enumerate(marked):
        if (only is not None and i not in only) or p.name in cfg.hold:
            continue
        f = getattr(p.shape, "tube", None)
        t = f() if callable(f) else None
        if t is None or t["base_cut"] is None or len(t["rim"]) < 24:
            continue
        Tw = np.asarray(poses[i], float)
        Tt = Tw.copy()
        Tt[:3, 3] *= 1000.0
        Tt = Tt @ t["T"]                                            # the tube frame in the world (mm)
        rim = t["rim"]
        top = np.array([[0.0, 0.0, t["length_mm"]]])
        best = None
        for j, q in enumerate(marked):
            if j == i:
                continue
            bx = box_of(q, poses[j], filled=True)
            sd_mm = lambda loc: signed_distance_box((loc @ Tt[:3, :3].T + Tt[:3, 3]) / 1000.0, bx)[0] * 1000.0
            g0 = sd_mm(rim)
            if np.median(np.abs(g0)) > cfg.settle_reach_mm or float(sd_mm(top)[0]) < np.median(g0) + 0.5 * t["length_mm"]:
                continue                                            # not standing on j with its cut end
            rng_of = lambda g: float(np.percentile(g, 98) - np.percentile(g, 2))

            def ranges(psis):
                c, s_ = np.cos(psis), np.sin(psis)
                x = rim[None, :, 0] * c[:, None] - rim[None, :, 1] * s_[:, None]
                y = rim[None, :, 0] * s_[:, None] + rim[None, :, 1] * c[:, None]
                loc = np.stack([x, y, np.broadcast_to(rim[None, :, 2], x.shape)], axis=-1).reshape(-1, 3)
                g = sd_mm(loc).reshape(len(psis), len(rim))
                return np.percentile(g, 98, axis=1) - np.percentile(g, 2, axis=1)
            coarse = np.radians(np.arange(-180.0, 180.0, 1.0))
            rc = ranges(coarse)
            fine = coarse[int(np.argmin(rc))] + np.radians(np.arange(-1.0, 1.0001, 0.05))
            rf = ranges(fine)
            k = int(np.argmin(rf))
            cand = (float(rf[k]), float(fine[k]), rng_of(g0), j, float(np.median(rc)))
            if best is None or cand[0] < best[0]:
                best = cand
        if best is None:
            continue
        stands[i] = best[3]
        after, psi, before, j, typical = best
        psi = float(np.angle(np.exp(1j * psi)))
        # strict: it must fit. Not strict (one-view poses): the best spin must stand out from
        # the spins round the axis (half their typical range), whatever spin the pose had
        if before - after < cfg.settle_min_gain_mm or \
                after > (max(cfg.settle_fit_mm, before / 3.0) if strict else 0.5 * typical):
            continue
        out[i] = {"M": _spin(t, psi), "base": parts[j].name, "base_index": j, "spin_deg": float(np.degrees(psi)),
                  "range_before_mm": before, "range_after_mm": after,
                  "note": (f"turned {np.degrees(psi):+.1f} deg about its own axis so its {t['base_kind']} cut rests "
                           f"evenly on {parts[j].name}: the gap along the cut ranged {before:.1f} mm, now "
                           f"{after:.1f} mm (the cut is hidden in the joint; no view can see this spin)")}
    return out


def refine_assembly(parts: Sequence[Part], views: Sequence[View], cfg: Optional[RefineConfig] = None,
                    use_ownership: bool = True, per_view: bool = True,
                    rng: Optional[np.random.Generator] = None,
                    _inner: bool = False, plates=None) -> tuple[list[PartResult], AssemblyDiag]:
    """Refine every part against all views (D5), take the per-view diagnostics (D6) and
    judge the result (D7), after the twin check (`resolve_twins`). `use_ownership=False` is
    for the tests: every part sees every point. `plates`: a `plate_outline.Locator` for an
    assembly with flat plates that are exactly their drawings."""
    cfg = cfg or RefineConfig()
    rng = rng or np.random.default_rng(0)
    found: dict[int, dict] = {}
    registered = [np.asarray(p.T_saved, float).copy() for p in parts]
    if cfg.twin_check and not _inner:
        parts, found = resolve_twins(parts, views, cfg, rng, use_ownership)
    settled: dict[int, list[str]] = {}
    if cfg.settle_cut and not _inner:
        # before refining: the spin from the cut's contact, at the saved poses, so the fit
        # starts from it and its prior holds it (the views cannot move it)
        stands: dict[int, int] = {}
        for i, st in settle_cut(parts, [p.T_saved for p in parts], cfg, strict=False, stands=stands).items():
            parts = list(parts)
            parts[i] = dataclasses.replace(parts[i], T_saved=np.asarray(parts[i].T_saved, float) @ st["M"])
            settled.setdefault(i, []).append("before refining: " + st["note"])
        parts = [dataclasses.replace(p, stands_on=parts[stands[i]].name) if i in stands else p
                 for i, p in enumerate(parts)]
    laid = plates.locate([p.T_saved for p in parts]) if plates is not None and cfg.plate_outline and not _inner else {}
    if laid:
        # these plates are placed; the point matching still runs over them, for its diagnostics and
        # for a plate standing on them
        parts = [dataclasses.replace(p, T_saved=laid[i]["T"]) if i in laid and p.name not in cfg.hold else p
                 for i, p in enumerate(parts)]
        for i, st in laid.items():
            settled.setdefault(i, []).append(st["note"])
            if st["turned"] and parts[i].name not in cfg.hold:
                found[i] = {"note": st["turned"], "scores": []}
    results, diag = _refine_assembly(parts, views, cfg, use_ownership, per_view, rng, _inner,
                                     plates=(plates, set(laid)) if laid else None)
    for i in laid:
        # the limits judge the WHOLE correction, the outline's part included
        r = results[i]
        start = laid[i]["start"] if laid[i]["start"] is not None else registered[i]
        mm, deg = pose_delta(start, r.T_attempt if r.T_attempt is not None else r.T, parts[i].pts.mean(0))
        r.correction_mm, r.correction_deg = mm, deg
        if r.accepted and not r.held and (mm > cfg.max_correction_mm or deg > cfg.max_correction_deg):
            r.accepted = False
            r.reason = (f"correction too large: {mm:.1f} mm / {deg:.2f} deg from the registered pose, over "
                        f"{cfg.max_correction_mm:g} mm / {cfg.max_correction_deg:g} deg")
    if cfg.settle_cut and not _inner:
        # after refining: once more at the refined poses (the axis is better known now)
        acc = [i for i, r in enumerate(results) if r.accepted and not r.held]
        for i, st in settle_cut(parts, [r.T for r in results], cfg, only=acc).items():
            results[i].T = results[i].T @ st["M"]
            settled.setdefault(i, []).append("after refining: " + st["note"])
    if cfg.stand_on_plate and not _inner:
        acc = [i for i, r in enumerate(results) if r.accepted and not r.held and i not in laid]
        for i, st in stand_on_plate(parts, [r.T for r in results], cfg, acc).items():
            r, T = results[i], st["D"] @ results[i].T
            mm, deg = pose_delta(np.asarray(parts[i].T_saved, float), T, parts[i].pts.mean(0))
            if mm > cfg.max_correction_mm:
                r.warnings.append(f"floats {st['mm']:.1f} mm over {st['base']}: not lowered, the correction would be {mm:.1f} mm")
                continue
            r.T, r.correction_mm, r.correction_deg = T, mm, deg
            settled.setdefault(i, []).append("after refining: " + st["note"])
    for i, f in found.items():
        r = results[i]
        r.twin_scores = f["scores"]
        if f["note"]:
            r.turned = f["note"]
    for i, notes in settled.items():
        results[i].settled = "; ".join(notes)
    for i, r in enumerate(results):
        if r.turned or r.settled:
            r.T_registered = registered[i]
            if not r.accepted:                           # kept as saved means as it WAS saved
                r.T = registered[i].copy()
    return results, diag


def _refine_assembly(parts: Sequence[Part], views: Sequence[View], cfg: Optional[RefineConfig] = None,
                     use_ownership: bool = True, per_view: bool = True,
                     rng: Optional[np.random.Generator] = None,
                     _inner: bool = False, plates=None) -> tuple[list[PartResult], AssemblyDiag]:
    cfg = cfg or RefineConfig()
    rng = rng or np.random.default_rng(0)
    parts = _on_the_table(parts, [p.T_saved for p in parts], cfg)
    pts, nrm, w, lab = _stack(views)
    poses = [np.asarray(p.T_saved, float).copy() for p in parts]
    view_dirs = np.array([v.R_cam[:, 2] for v in views if v.R_cam is not None])
    max_corr = corr_distance(parts, poses, cfg, view_dirs)
    diag = AssemblyDiag(max_corr_m=max_corr, parallel_gap_m=parallel_face_gap(parts, poses, cfg, view_dirs))
    owner = ownership(pts, parts, poses, cfg) if use_ownership else np.zeros(len(pts), int)
    counts = [int((owner == i).sum()) if use_ownership else len(pts) for i in range(len(parts))]
    order = sorted(range(len(parts)), key=lambda i: -counts[i])
    infos: dict[int, dict] = {}
    for rnd in range(cfg.rounds):
        diag.rounds_run = rnd + 1
        moved = 0.0, 0.0
        for i in order:
            if parts[i].name in cfg.hold:            # held: it still owns its points and stands in the others' way
                continue
            mine = (owner == i) if use_ownership else np.ones(len(pts), bool)
            nbrs = _neighbours(parts, poses, i)
            contacts = contact_samples(parts[i], poses[i], nbrs, cfg, rng)
            T_new, info = refine_part(parts[i], poses[i], parts[i].T_saved, pts[mine], nrm[mine], w[mine],
                                      nbrs, contacts, cfg, max_corr)
            if plates is not None and i in plates[1]:       # a flat plate stays where its outline put it
                T_laid = np.asarray(parts[i].T_saved, float)
                T_new = T_laid.copy() if plates[0].all_plates else plates[0].in_plane(i, T_laid, T_new)
                info["penetration"] = penetration_mm(parts, [T_new if j == i else q for j, q in enumerate(poses)], i, cfg) / 1000
            dmm, ddeg = pose_delta(poses[i], T_new, parts[i].pts.mean(0))
            moved = max(moved[0], dmm), max(moved[1], ddeg)
            poses[i], infos[i] = T_new, info
        if use_ownership:
            owner = ownership(pts, parts, poses, cfg)
        if moved[0] < cfg.converge_mm and moved[1] < cfg.converge_deg:
            break

    results = []
    for i, p in enumerate(parts):
        info = infos.get(i, {"fitness": 0.0, "rmse": float("nan"), "H": np.zeros((6, 6)), "penetration": 0.0})
        weak, wv = weak_directions(info["H"], cfg.noise_m, cfg.observable_max_sigma_mm)
        weak, wv = _symmetric_spin(weak, wv, p, poses[i])
        cmm, cdeg = pose_delta(p.T_saved, poses[i], p.pts.mean(0))
        res = PartResult(name=p.name, T_saved=p.T_saved, T=poses[i], n_owned=int((owner == i).sum()),
                         fitness=info["fitness"], rmse_mm=info["rmse"] * 1000, correction_mm=cmm,
                         correction_deg=cdeg, weak=weak, weak_vectors=wv,
                         max_penetration_mm=info["penetration"] * 1000, H=info["H"],
                         gaps_mm={k: (v[0] * 1000, v[1] * 1000) for k, v in info.get("gaps", {}).items()})
        res.held = p.name in cfg.hold
        if per_view and not res.held:
            _per_view(res, p, i, poses, parts, pts, nrm, w, lab, owner, views, cfg, max_corr, rng, use_ownership)
        results.append(res)
    for r in results:
        r.T_attempt = r.T.copy()
    if per_view:
        estimate_extrinsic(parts, poses, views, owner, cfg, max_corr, diag, use_ownership)
        big = diag.extrinsic_d_mm is not None and np.linalg.norm(diag.extrinsic_d_mm) > cfg.online_selfcal_min_mm
        if big and cfg.online_selfcal and not _inner:
            # the views disagree by a camera translation: take it out of the views AND out
            # of the prior - each saved pose was registered through the same camera from
            # its scan pose and carries R_scan d too (without it, what the views do not
            # measure stayed at the uncorrected saved pose: a fake 8 mm fit-up change on
            # the bench, 2026-10-02). Iterate on what the corrected views still say.
            d_total = diag.extrinsic_d_mm / 1000
            for _ in range(max(1, cfg.online_selfcal_iters)):
                fixed = [View(v.pts - v.R_cam @ d_total, v.nrm, v.R_cam) for v in views]
                prior = []
                for p in parts:
                    Tp = p.T_saved.copy()
                    if p.T_scan is not None:
                        Tp[:3, 3] -= np.asarray(p.T_scan, float)[:3, :3] @ d_total
                    prior.append(dataclasses.replace(p, T_saved=Tp))
                results2, diag2 = _refine_assembly(prior, fixed, cfg, use_ownership, per_view, rng, _inner=True)
                left = diag2.extrinsic_d_mm
                if left is None or np.linalg.norm(left) < cfg.online_selfcal_min_mm:
                    break
                d_total = d_total + left / 1000
            for r, p, q in zip(results2, parts, prior):
                # judged against the corrected prior; reported against what was saved
                r.prior_shift_mm = float(np.linalg.norm(q.T_saved[:3, 3] - p.T_saved[:3, 3]) * 1000)
                r.beyond_mm, r.beyond_deg = pose_delta(q.T_saved, r.T_attempt if r.T_attempt is not None else r.T,
                                                       p.pts.mean(0))
                r.T_saved = p.T_saved
                if not r.accepted:
                    r.T = p.T_saved.copy()
                # the correction as ATTEMPTED (a rejected part's T is back at its saved pose)
                r.correction_mm, r.correction_deg = pose_delta(
                    p.T_saved, r.T_attempt if r.T_attempt is not None else r.T, p.pts.mean(0))
            diag2.residual_d_mm = diag2.extrinsic_d_mm
            for name in ("extrinsic_info", "extrinsic_weak", "extrinsic_sigma_mm",
                         "extrinsic_cond", "extrinsic_rms_mm"):
                setattr(diag2, name, getattr(diag, name))
            # the history records the converged total (the first, linearised estimate is short)
            diag2.extrinsic_d_mm = d_total * 1000
            diag2.applied_d_mm = d_total * 1000
            return results2, diag2
        if big and not _inner:
            for r in results:
                r.accepted = False
                r.reason = (f"the views disagree by an extrinsic translation error d = "
                            f"{np.round(diag.extrinsic_d_mm, 1).tolist()} mm (camera frame); refine with "
                            f"online_selfcal, or self-calibrate the extrinsic first")
                r.T = r.T_saved.copy()
            return results, diag
    judge(results, parts, cfg, plates[1] if plates is not None else (), plates is not None and plates[0].all_plates)
    _fallback(results, parts, pts, nrm, w, owner, use_ownership, order, cfg, max_corr, rng, plates)
    fitup_warnings(results, parts, cfg)
    return results, diag


def _fallback(results, parts, pts, nrm, w, owner, use_ownership, order, cfg: RefineConfig,
              max_corr: float, rng, plates=None) -> None:
    """D7 fallback: a rejected part keeps its saved pose; every accepted part is refined
    once more against it (so no accepted part was fitted next to a pose that is no longer
    there), and an accepted part whose pose relative to a held one still changed beyond
    `max_relative_*` is kept as saved too - the assembly stays consistent, refined
    together or not at all."""
    held = [i for i, r in enumerate(results) if not r.accepted]
    if not held:
        return
    for i in held:
        results[i].T = parts[i].T_saved.copy()
    for i in order:
        r = results[i]
        if not r.accepted:
            continue
        mine = (owner == i) if use_ownership else np.ones(len(pts), bool)
        nbrs = _neighbours(parts, [r_.T for r_ in results], i)
        contacts = contact_samples(parts[i], r.T, nbrs, cfg, rng)
        r.T, info = refine_part(parts[i], r.T, parts[i].T_saved, pts[mine], nrm[mine], w[mine],
                                nbrs, contacts, cfg, max_corr)
        if plates is not None and i in plates[1]:
            r.T = np.asarray(parts[i].T_saved, float).copy()
            info["penetration"] = penetration_mm(parts, [r.T if j == i else r_.T for j, r_ in enumerate(results)], i, cfg) / 1000
        r.correction_mm, r.correction_deg = pose_delta(parts[i].T_saved, r.T, parts[i].pts.mean(0))
        r.max_penetration_mm = info["penetration"] * 1000
        r.gaps_mm = {k: (v[0] * 1000, v[1] * 1000) for k, v in info.get("gaps", {}).items()}
    changed = True
    while changed:
        changed = False
        for i, r in enumerate(results):
            if not r.accepted:
                continue
            for j in held:
                dmm, ddeg = pose_delta(np.linalg.inv(parts[j].T_saved) @ parts[i].T_saved,
                                       np.linalg.inv(parts[j].T_saved) @ r.T, parts[i].pts.mean(0))
                if dmm > cfg.max_relative_mm or ddeg > cfg.max_relative_deg:
                    r.accepted = False
                    r.reason = (f"kept as saved with {parts[j].name} (rejected): refined alone it would "
                                f"change their fit-up by {dmm:.1f} mm / {ddeg:.2f} deg")
                    r.T = parts[i].T_saved.copy()
                    held.append(i)
                    changed = True
                    break


def _per_view(res: PartResult, part: Part, i: int, poses, parts, pts, nrm, w, lab, owner, views,
              cfg: RefineConfig, max_corr: float, rng, use_ownership: bool) -> None:
    """D6: the part registered to each view alone (from the joint pose, same prior), the
    spread of those poses, and the extrinsic translation `d` (camera frame) from
    t_v = t0 + R_cam,v d."""
    nbrs = _neighbours(parts, poses, i)
    contacts = contact_samples(part, poses[i], nbrs, cfg, rng)
    c_local = part.pts.mean(0)
    per, centres, Rs = [], [], []
    for k, v in enumerate(views):
        mine = (lab == k) & ((owner == i) if use_ownership else True)
        if mine.sum() < 50:
            per.append(None)
            continue
        Tk, _ = refine_part(part, poses[i], poses[i], pts[mine], nrm[mine], w[mine], nbrs, contacts, cfg, max_corr,
                            use_prior=False, translation_only=True)
        per.append(Tk)
        centres.append(Tk[:3, :3] @ c_local + Tk[:3, 3])
        Rs.append(v.R_cam)
    res.per_view = per
    good = [T for T in per if T is not None]
    if len(good) >= 2:
        # only in the directions the part measures: a plate's unmeasured in-plane slide
        # wanders per view and says nothing about the camera
        C = np.array(centres)
        P = np.eye(3)
        if res.H is not None:
            lam, U = np.linalg.eigh(res.H[3:, 3:])
            Us = U[:, lam >= (cfg.noise_m * 1000 / cfg.observable_max_sigma_mm) ** 2]
            P = Us @ Us.T
        res.view_spread_mm = float(np.linalg.norm(((C - C.mean(0)) @ P).std(0)) * 1000)
        res.view_spread_deg = max(pose_delta(poses[i], T, c_local)[1] for T in good)


def estimate_extrinsic(parts: Sequence[Part], poses: Sequence[np.ndarray], views: Sequence[View],
                       owner: np.ndarray, cfg: RefineConfig, max_corr: float, diag: AssemblyDiag,
                       use_ownership: bool = True, iters: int = 20) -> None:
    """D6: the extrinsic translation error d (camera frame) together with every part's pose,
    in ONE least-squares problem over all owned points: a point of view v is where the
    camera saw it shifted by R_cam,v d, so its residual is n . (T_i p - q + R_cam,v d),
    linear in d and in the parts' corrections (each about its own centre, no prior).

    Not every direction of d is determined by the views: one that moves EVERY view's cloud
    the same way is indistinguishable from all parts sitting elsewhere (for views at one
    elevation, the combination of image-down and forward that is purely vertical). The
    information of d is therefore the Schur complement of the normal matrix (the parts'
    corrections eliminated); eigen-directions whose standard deviation exceeds
    `extrinsic_max_sigma_mm` are reported and their component of d is set to 0 - only
    what the views see is kept. (For the planned T views, 45/60 deg, the weakest is a
    purely vertical common shift, still measured to 0.16 mm through the 60 deg view.)

    (The first version fitted each part to each view alone and regressed the per-view
    positions on R_cam: from the TRUE poses it returned (7, 13, -15) mm for an injected
    (3, -2, 1). This one uses the points directly.)"""
    if not views or any(v.R_cam is None for v in views):
        return
    pts, nrm, w, lab = _stack(views)
    RV = np.stack([v.R_cam for v in views])
    n = len(parts)
    Ts = [np.asarray(T, float).copy() for T in poses]
    d = np.zeros(3)
    cos_gate = np.cos(np.radians(cfg.normal_gate_deg))
    w_mean = float(np.mean(w))
    nu = None

    def system(Ts, d, nu):
        q = pts - np.einsum("kij,j->ki", RV[lab], d)
        rows, rhs, r_ok = [], [], []
        cs = [T[:3, :3] @ p.pts.mean(0) + T[:3, 3] for p, T in zip(parts, Ts)]
        for i, (p, T) in enumerate(zip(parts, Ts)):
            mine = (owner == i) if use_ownership else np.ones(len(q), bool)
            if mine.sum() < 6 or p.name in cfg.hold:     # a held part's pose is not the data's: it says nothing about d
                continue
            qi, ni, wi, li = q[mine], nrm[mine], w[mine] / w_mean, lab[mine]
            src = p.pts @ T[:3, :3].T + T[:3, 3]
            srcn = p.nrm @ T[:3, :3].T
            idx, dist = NNIndex(qi).query(src)
            qn = ni[idx]
            r = np.einsum("ij,ij->i", src - qi[idx], qn)
            ok = (dist < max_corr) & (np.einsum("ij,ij->i", srcn, qn) >= cos_gate)
            if nu is None:
                ra = np.abs(r[ok])
                nu_i = max(float(np.percentile(ra, 90)) if len(ra) else cfg.noise_m, 2 * cfg.noise_m)
            else:
                nu_i = nu
            ww = np.where(ok, _welsch_weight(np.abs(r), nu_i) * wi[idx], 0.0)
            sw = np.sqrt(ww)
            J = np.zeros((len(src), 6 * n + 3))
            J[:, 6 * i:6 * i + 3] = np.cross(src - cs[i], qn)
            J[:, 6 * i + 3:6 * i + 6] = qn
            J[:, 6 * n:] = np.einsum("kj,kji->ki", qn, RV[li[idx]])
            rows.append(J * sw[:, None])
            rhs.append(-r * sw)
            r_ok.append(r[ok])
        return rows, rhs, cs, r_ok

    for it in range(iters):
        rows, rhs, cs, r_ok = system(Ts, d, nu)
        if not rows:
            return
        if nu is None:
            ra = np.abs(np.concatenate(r_ok))
            nu = max(float(np.percentile(ra, 90)) if len(ra) else cfg.noise_m, 2 * cfg.noise_m)
        A, b = np.vstack(rows), np.concatenate(rhs)
        x, *_ = np.linalg.lstsq(A, b, rcond=1e-9)
        for i in range(n):
            xi = x[6 * i:6 * i + 6]
            S = _T(np.eye(3), cs[i]) @ _T(_rodrigues(xi[:3]), xi[3:]) @ _T(np.eye(3), -cs[i])
            Ts[i] = S @ Ts[i]
        d = d + x[6 * n:]
        nu = max(nu * 0.7, cfg.noise_m)
        if np.linalg.norm(x) < 1e-7 and nu <= cfg.noise_m * 1.0001:
            break
    rows, rhs, _, r_ok = system(Ts, d, nu)
    A = np.vstack(rows)
    N = A.T @ A
    k = 6 * n
    Sd = N[k:, k:] - N[k:, :k] @ np.linalg.pinv(N[:k, :k], rcond=1e-10) @ N[:k, k:]
    Sd = (Sd + Sd.T) / 2
    lam, U = np.linalg.eigh(Sd)
    lam = np.maximum(lam, 0.0)
    lam_mm = lam / (cfg.noise_m ** 2) / 1e6                  # information, 1/mm^2
    sigma = np.where(lam_mm > 0, 1.0 / np.sqrt(np.maximum(lam_mm, 1e-30)), np.inf)
    strong = sigma <= cfg.extrinsic_max_sigma_mm
    Us = U[:, strong]
    diag.extrinsic_d_mm = (Us @ Us.T @ d) * 1000
    diag.extrinsic_info = (U * lam_mm) @ U.T                 # all directions; selfcal judges them
    diag.extrinsic_sigma_mm = sigma
    diag.extrinsic_weak = [f"camera-frame direction {np.round(U[:, k2], 2).tolist()} "
                           f"(sigma {sigma[k2]:.2f} mm)" for k2 in np.flatnonzero(~strong)]
    diag.extrinsic_cond = float(max(lam.min(), 0.0) / lam.max()) if lam.max() > 0 else 0.0
    ra = np.concatenate(r_ok) if r_ok else np.zeros(0)
    diag.extrinsic_rms_mm = float(np.sqrt(np.mean(ra ** 2)) * 1000) if len(ra) else float("nan")


def _gauge_mm(part: Part) -> float:
    """The part's material thickness for the ISO 5817 limit: its registered primitive's
    gauge, as the tack rule reads it (`seam_from_registration.member_gauge_mm`: a plate's
    t, a pipe's wall, a band's min(band, height)). A part without a registered shape
    falls back to the smallest extent of its bounding box, right for a plate only. Until
    2026-10-22 every part used the box: a pipe counted as its diameter (C1: 62 mm, not
    its 3 mm wall), so the plate under it set a limit three times too loose."""
    if part.shape is not None and getattr(part.shape, "prim", None) is not None:
        from .seam_from_registration import member_gauge_mm
        return member_gauge_mm(part.shape.prim)
    if part.shape is not None and hasattr(part.shape, "gauge_mm"):     # its own mesh: the mesh's wall
        return float(part.shape.gauge_mm)
    return float((part.verts.max(0) - part.verts.min(0)).min() * 1000)


def fitup_gap_limit_mm(t_a_mm: float, t_b_mm: float, level: str) -> Optional[float]:
    """ISO 5817:2023 Table 1 no. 617, incorrect root gap for FILLET welds, at `level`,
    computed by weldgen's own root_gap_limit (throat a = 0.7 t_min, as weldgen draws it).
    None when weldgen cannot be imported. Butt and edge joints take their gap from ISO
    9692-1 instead - this cell's parts meet as fillets (T, corner, lap)."""
    try:
        from .seam_from_registration import import_weldgen
        import_weldgen()
        from weldgen.config import root_gap_limit
    except Exception:  # noqa: BLE001
        return None
    # the nominal gauge: C1's 3 mm wall, fitted from its CAD at 3.000002 mm, must stay in
    # ISO's t <= 3 row (0.51 mm at level C, not the 0.92 of t > 3)
    t = round(min(t_a_mm, t_b_mm), 2)
    return float(root_gap_limit(t, 0.7 * t, level))


def fitup_warnings(results: Sequence[PartResult], parts: Sequence[Part], cfg: RefineConfig) -> None:
    """A gap between faces resting on each other beyond the ISO fillet root-gap limit is
    WARNED about (never a rejection: a real bad fit-up is information to act on)."""
    by_name = {p.name: p for p in parts}
    for r, p in zip(results, parts):
        r.warnings = [w for w in r.warnings if not w.startswith("fit-up gap")]
        for nb, (gmin, gmax) in r.gaps_mm.items():
            other = by_name.get(nb)
            if other is None:
                continue
            t_p, t_o = _gauge_mm(p), _gauge_mm(other)
            lim = fitup_gap_limit_mm(t_p, t_o, cfg.quality_level)
            if lim is None:
                continue
            r.gap_limit_mm[nb] = lim
            if gmax > lim:
                r.warnings.append(f"fit-up gap to {nb} up to {gmax:.1f} mm exceeds the ISO 5817 no. 617 "
                                  f"level {cfg.quality_level} fillet limit {lim:.1f} mm (t "
                                  f"{min(t_p, t_o):.1f} mm, the thinner member's gauge; a = 0.7 t)")


def penetration_mm(parts: Sequence[Part], poses: Sequence[np.ndarray], i: int, cfg: RefineConfig,
                   rng: Optional[np.random.Generator] = None) -> float:
    """How deep part i's surface sinks into its neighbours at these poses (mm, >= 0)."""
    nbrs = _neighbours(parts, poses, i)
    if not nbrs:
        return 0.0
    c = contact_samples(parts[i], poses[i], nbrs, cfg, rng)
    if not len(c):
        return 0.0
    s = c[:, :3] @ poses[i][:3, :3].T + poses[i][:3, 3]
    return max(0.0, max(float(-signed_distance_box(s, b)[0].min()) for b in nbrs)) * 1000.0


def _tube_spin_deg(part: Part, T0: np.ndarray, T1: np.ndarray) -> Optional[tuple[float, float]]:
    """(axis tilt deg, spin about the axis deg) of a pipe's correction T0 -> T1, or None for
    a part that is not a pipe."""
    if part.shape is None or getattr(part.shape, "kind", "") != "Tube":
        return None
    from .pose_stats import remove_twist
    axis = np.asarray(part.shape.prim.T_world_part, float)[:3, 2]       # CAD frame
    _, swing, twist = remove_twist(np.asarray(T0, float)[:3, :3], np.asarray(T1, float)[:3, :3], axis)
    return swing, twist


def judge(results: Sequence[PartResult], parts: Sequence[Part], cfg: RefineConfig,
          placed: Sequence[int] = (), all_plates: bool = False) -> None:
    """D7: reject a part's refinement (keep its saved pose) when the correction is too
    large, the fit too thin, it overlaps a neighbour MORE than the saved assembly did, or
    the pose between two touching parts changed beyond `max_relative_*` along a direction
    the views did not measure.

    2026-10-15, the user's rule: a correction within the limits is applied. So:
      * the overlap rule compares with the saved poses. E2's saved pose overlapped its
        plate as much or more, and the refinement was refused for exceeding
        `max_penetration_mm`, keeping the worse assembly. An overlap over the limit now
        refuses only a pose that makes it WORSE; otherwise it is applied with a warning;
      * for a pipe the rotation limit judges the tilt of its axis, not its spin about it
        (`_tube_spin_deg`): the spin does not move the seam."""
    saved_poses = [np.asarray(r.T_saved, float) for r in results]
    saved_pen = [penetration_mm(parts, saved_poses, i, cfg) for i in range(len(parts))]
    # `placed`: flat plates that `plate_outline` put where their outline fits (at least 85 % of the
    # visible top at the right height). That is their evidence, not the share of the model with a
    # matched point: a plate lying under another shows a rim (fitness 0.19 against the 0.2 limit)
    for i, r in enumerate(results):
        if r.held:
            r.warnings.append("held at its saved pose (hold): not refined, not judged")
            continue
        why = []
        deg = r.correction_deg
        spin = _tube_spin_deg(parts[i], r.T_saved, r.T)
        if spin is not None:
            # a pipe's turn about its own axis does not move its seam (plate plane x outer
            # wall, saddle x run pipe); the limit judges the axis tilt (2026-10-15: E2's
            # 5.13 deg was 5.08 spin + 0.71 tilt, and the 5 deg limit refused it)
            deg, spin_deg = spin
            if spin_deg > 0.5:
                r.warnings.append(f"spin about its own axis {spin_deg:.1f} deg (not judged: it does "
                                  "not move the seam; it turns a cut end's low side)")
        if r.correction_mm > cfg.max_correction_mm or deg > cfg.max_correction_deg:
            # say WHICH limit, in its own unit (2026-12-02: "5.0 mm / 5.27 deg over 10 / 5" was a
            # refusal for 0.27 deg, and was read as a limit in millimetres)
            over = []
            if r.correction_mm > cfg.max_correction_mm:
                over.append(f"its shift of {r.correction_mm:.1f} mm is over the {cfg.max_correction_mm:g} mm limit")
            if deg > cfg.max_correction_deg:
                over.append(f"its turn of {deg:.2f} deg is over the {cfg.max_correction_deg:g} deg limit")
            why.append("correction too large: " + " and ".join(over)
                       + " (max_correction_mm / max_correction_deg; 'mv_' in front on the ICP node)")
        if r.fitness < cfg.min_fitness and i not in placed:
            why.append(f"fitness {r.fitness:.2f} < {cfg.min_fitness:g}")
        if r.max_penetration_mm > cfg.max_penetration_mm:
            if len(placed) and all_plates and r.max_penetration_mm <= cfg.plate_overlap_mm:
                r.warnings.append(f"overlaps the other plate by {r.max_penetration_mm:.1f} mm: pose noise of two "
                                  "plates that touch, taken out when welding_points brings them into contact")
            elif r.max_penetration_mm > saved_pen[i] + 0.2:
                why.append(f"overlaps a neighbour by {r.max_penetration_mm:.1f} mm, more than the "
                           f"saved {saved_pen[i]:.1f} mm")
            else:
                r.warnings.append(f"overlaps a neighbour by {r.max_penetration_mm:.1f} mm (over "
                                  f"{cfg.max_penetration_mm:g} mm, but no worse than the saved "
                                  f"{saved_pen[i]:.1f} mm): applied")
        if why:
            r.accepted, r.reason = False, "; ".join(why)
    # relative pose of touching parts: only measured directions may change it beyond the limit
    for a in range(len(results)):
        for b in range(a + 1, len(results)):
            ra, rb = results[a], results[b]
            rel0 = np.linalg.inv(ra.T_saved) @ rb.T_saved
            rel1 = np.linalg.inv(ra.T) @ rb.T
            dmm, ddeg = pose_delta(rel0, rel1, parts[b].pts.mean(0))
            if dmm <= cfg.max_relative_mm and ddeg <= cfg.max_relative_deg:
                continue
            # each part's own correction in its centred (rho*w, t) coordinates - the ones
            # its information matrix (and so its weak directions) is expressed in
            for r, other in ((rb, ra), (ra, rb)):
                if r.weak_vectors is None or not len(r.weak_vectors):
                    continue
                part = parts[results.index(r)]
                c_loc = part.pts.mean(0)
                rho = float(np.percentile(np.linalg.norm(part.pts - c_loc, axis=1), 90))
                c0 = r.T_saved[:3, :3] @ c_loc + r.T_saved[:3, 3]
                c1 = r.T[:3, :3] @ c_loc + r.T[:3, 3]
                xi = np.concatenate([_rotvec(r.T[:3, :3] @ r.T_saved[:3, :3].T) * rho, c1 - c0])
                weak_part = float(np.linalg.norm(r.weak_vectors @ xi)) * 1000
                if weak_part > cfg.max_relative_mm and r.accepted:
                    r.accepted = False
                    r.reason = (f"its pose relative to {other.name} changed {dmm:.1f} mm / {ddeg:.2f} deg, "
                                f"{weak_part:.1f} mm of it along directions the views did not measure")
