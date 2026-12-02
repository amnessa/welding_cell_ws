#!/usr/bin/env python3
"""The view study: how the registration error depends on WHICH views are taken and on HOW
MANY, measured offline on one capture.

    # on the bench, once per assembly (the parts must not be touched in between):
    #   1. refine_pose with many views, planned AND random
    #        mv_n_views:=8  mv_n_random_views:=8
    #   2. one marking run in stroke_mode:=dot (the pen's contacts are the truth points)
    # then, offline:
    python scripts/multiview_view_study.py <save_dir>/multiview/<stamp> \
        --marks <save_dir>/marks_history/tack_marks_<stamp>.json [more marks ...]

A capture stores every view's cloud in the camera frame, so any subset of its views can be
refined again as if only those had been taken. This script does that for

    planned   the planner's first K picks (K = 1, 2, ...): what `mv_n_views:=K` would take
    random    K of the capture's random views, `--draws` different draws per K
    planned+  ALL the planned views and some of the random ones on top (K counts both): the
              planner stops by itself when another view adds nothing to its seam score (5
              views on the bench), so this is where the view count goes past that

each with the camera self-correction on and off (`RefineConfig.online_selfcal`), and scores
every result two ways:

    contact   the pen stopped on the REAL surfaces (`tip_contact_m`, the TCP at the touch
              force). With the right poses every contact lies ON the surface of the parts:
              the score is its distance from the nearest part surface (mm; + outside the
              parts, - inside). It sees an error ACROSS the touched surface only, so the
              contacts should come from several sides of the joint. It is the truth only as
              far as the pen tip is the robot's TCP (notebooks/tcp_check.json).
              A record with a filled hand sheet beside it (scripts/hand_sheet.py: the ruler
              from each dot to the seam root) is scored on both parts at every dot instead -
              that also sees a part that stands farther away than registered.
    to all    how far each part's seam-side points are from where the refinement of ALL the
              capture's views puts them (mm). No truth in it: it shows when adding views
              stops changing the answer.

With truth points it also prints, first, the SAVED pose scored the same way: the pose the
capture started from, which is what the one view of the save gave (the tracker's pose refined
by ICP from the scan pose). Saved pose against all views is the gain of the multi-view itself.
A filled sheet's angle-gauge readings are compared with the joint angle of both.

Evaluation only: nothing is fed back and no file of the cell is written.
"""
from __future__ import annotations

import argparse
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))

from admittance_control import hand_check as hc  # noqa: E402
from admittance_control import multiview_capture as mc  # noqa: E402
from admittance_control.kinematics import ur5e_fk, use_kinematics  # noqa: E402
from admittance_control.multiview_refine import RefineConfig, refine_assembly  # noqa: E402

MODES = {"on": {}, "off": {"online_selfcal_min_mm": float("inf")}}   # off: d is never "large": no correction, the normal judging
_G: dict = {}


def contact_points(marks_files, retip=None) -> np.ndarray:
    """The pen's contacts (m, base_link) of the mark records; with `retip` (a tip in tool0,
    m) recomputed from the joints at the contact instead of read from the record."""
    out = []
    for f in marks_files:
        for m in json.loads(Path(f).read_text())["marks"]:
            if not (m.get("contact") and m.get("tip_contact_m")) or m.get("seen_late"):
                continue                     # no contact, or one seen late (the pen had pressed in)
            if retip is not None:
                out.append((ur5e_fk(np.asarray(m["q_contact"], float)) @ np.r_[retip, 1.0])[:3])
            else:
                out.append(m["tip_contact_m"])
    return np.asarray(out, float).reshape(-1, 3)


def hand_rows(marks_files, parts) -> tuple[list[dict], list[np.ndarray]]:
    """(the rows - distances and angles - of every record that has a filled hand sheet, the
    contacts of the records that have none). A sheet's distance rows replace its record's
    contacts: the dot on the part it is on is one of the rows."""
    rows, loose = [], []
    for f in marks_files:
        f = Path(f)
        doc = json.loads(f.read_text())
        sheet_file = f.with_name(f.stem + "_hand.json")
        got = []
        if sheet_file.is_file() and doc.get("assembly"):
            poses = [np.asarray(o["pose_static"], float).reshape(4, 4) for o in doc["assembly"]["objects"]]
            got = hc.evaluate(json.loads(sheet_file.read_text()), doc, parts, poses)
        if any(r["kind"] == "distance" for r in got):
            rows += got
        else:
            rows += got                      # a sheet with angles only: the contacts still count
            loose.append(contact_points([f]))
    return rows, loose


def contact_residuals_mm(parts, poses, contacts: np.ndarray) -> np.ndarray:
    """Each contact's signed distance from the surface of the parts taken together (mm):
    the smallest part distance, which is negative as soon as the point is inside one."""
    if not len(contacts):
        return np.zeros(0)
    sd = []
    for p, T in zip(parts, poses):
        Ti = np.linalg.inv(T)
        local = contacts @ Ti[:3, :3].T + Ti[:3, 3]
        sd.append(np.asarray(p.shape.sdf(local)[0], float))
    return np.min(sd, axis=0) * 1000.0


def truth_scorer(parts, contacts: np.ndarray, hand: list[dict]):
    """(distance(poses) -> mm, angle(poses) -> deg, how many distances): every truth point
    scored for one set of poses - the contacts that have no sheet against the parts' surfaces,
    then the sheets' distances; and the sheets' angles."""
    contacts = np.asarray(contacts, float).reshape(-1, 3)
    hand = list(hand)

    def distance(poses) -> np.ndarray:
        return np.r_[contact_residuals_mm(parts, poses, contacts), hc.score_mm(hand, poses)]

    def angle(poses) -> np.ndarray:
        return hc.score_deg(hand, poses)
    return distance, angle, len(contacts) + sum(r["kind"] == "distance" for r in hand)


def _truth_text(e: np.ndarray, a: np.ndarray) -> str:
    out = (f"distances median |e| {np.median(np.abs(e)):.2f} mm, mean signed {e.mean():+.2f}, "
           f"worst {np.abs(e).max():.2f}") if len(e) else "no distances"
    if len(a):
        out += f"; {len(a)} angles mean |e| {np.abs(a).mean():.2f} deg, worst {np.abs(a).max():.2f}"
    return out


def seam_corners(marks_files, parts) -> list[dict]:
    """The registered joint at every tack of the mark records, held in the parts' own frames:
    for each of the two parts that meet there, the root point and the surface normal. With
    them the seam can be followed from one set of poses to another."""
    out = []
    for f in marks_files:
        doc = json.loads(Path(f).read_text())
        if not doc.get("assembly"):
            continue
        poses = [np.asarray(o["pose_static"], float).reshape(4, 4) for o in doc["assembly"]["objects"]]
        for m in doc.get("marks", []):
            if m.get("point_m") is None or m.get("axis_m") is None:
                continue
            co = hc.corner(parts, poses, m)
            for i, n in zip(co["parts"], co["normals"]):
                Ti = np.linalg.inv(poses[i])
                out.append({"part_index": int(i), "point_local": Ti[:3, :3] @ co["point_m"] + Ti[:3, 3],
                            "normal_local": poses[i][:3, :3].T @ n})
    return out


def seam_shift_mm(corners: list[dict], poses, ref) -> np.ndarray:
    """How far each tack's two surfaces lie from where the poses `ref` put them, ACROSS the seam
    (along each surface's own normal), in mm. A part that slides along the seam, or a plate
    that slides in its own plane, does not show here - and does not move the weld root."""
    out = []
    for c in corners:
        T, T0 = np.asarray(poses[c["part_index"]], float), np.asarray(ref[c["part_index"]], float)
        n0 = T0[:3, :3] @ c["normal_local"]
        out.append(float(n0 @ ((T[:3, :3] @ c["point_local"] + T[:3, 3]) - (T0[:3, :3] @ c["point_local"] + T0[:3, 3])) * 1000.0))
    return np.asarray(out, float)


def use_prior(assembly: dict, prior: dict) -> str:
    """Put the poses of `prior` (an assembly.json: pose_static and T_static_camera per model)
    into the capture's `assembly`, in place: every refinement of the study then starts from
    them. Returns a line that says so."""
    by = {o["model"]: o for o in prior["objects"]}
    moved = []
    for o in assembly["objects"]:
        if o["model"] not in by:
            raise SystemExit(f"--prior-assembly has no {o['model']} (it holds {sorted(by)})")
        a, b = np.asarray(o["pose_static"], float).reshape(4, 4), np.asarray(by[o["model"]]["pose_static"], float).reshape(4, 4)
        ang = float(np.degrees(np.arccos(np.clip((np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2, -1, 1))))
        moved.append(f"{o['model']} {np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000:.1f} mm / {ang:.2f} deg")
        o["pose_static"] = by[o["model"]]["pose_static"]
        if by[o["model"]].get("T_static_camera") is not None:
            o["T_static_camera"] = by[o["model"]]["T_static_camera"]
    return ("every subset starts from the poses of --prior-assembly (the one-view save), not from the capture's own: "
            + "; ".join(moved) + " apart")


def best_truth_k(curve: list[dict], tol_mm: float = 0.15):
    """The smallest view count (planned order) whose error at the truth points is within
    `tol_mm` of the smallest error any count reached: the elbow of the truth curve. More views
    after it may be no better, or worse; that is a finding, not a reason to go on."""
    seq = sorted((c for c in curve if c["policy"] in ("planned", "planned+") and c["truth_median_mean_mm"] is not None
                  and c["accepted"] == c["n"]), key=lambda c: c["K"])
    if not seq:
        return None
    best = min(c["truth_median_mean_mm"] for c in seq)
    return int(next(c["K"] for c in seq if c["truth_median_mean_mm"] <= best + tol_mm))


def suggest_k(curve: list[dict], tol_mm: float, n_views: int | None = None):
    """The smallest view count from which the result stays put: along the planner's own order
    ('planned', then 'planned+' when the capture has random views on top), the first K whose
    mean distance to the all-views result is within `tol_mm`, with every subset accepted, and
    for which the same holds at every larger K. None: no such count in this capture. The
    count that uses ALL `n_views` of the capture is the reference itself (distance 0 by
    construction) and cannot be the answer: a capture must hold more views than it suggests."""
    seq = sorted((c for c in curve if c["policy"] in ("planned", "planned+")), key=lambda c: c["K"])
    good = [c["settle_mm"] <= tol_mm and c["accepted"] == c["n"] for c in seq]
    for i, c in enumerate(seq):
        if all(good[i:]) and (n_views is None or c["K"] < n_views):
            return int(c["K"])
    return None


def suggestion_text(curve: list[dict], k, tol_mm: float, n_views: int, k_truth=None) -> str:
    """The two answers in words - where the error at the truth points stops falling, and from
    where the result stays put - and, at the count to use, planned views against random ones."""
    seq = sorted((c for c in curve if c["policy"] in ("planned", "planned+")), key=lambda c: c["K"])
    what = seq[0]["settle_measure"] if seq else "result"
    lines = [f"{what}, distance to the all-views result by view count (planned order): "
             + ", ".join(f"{c['K']}: {c['settle_mm']:.2f}" for c in seq)]
    if any(c["truth_median_mean_mm"] is not None for c in seq):
        lines.append("error at the truth points by view count (planned order): "
                     + ", ".join(f"{c['K']}: {c['truth_median_mean_mm']:.2f}" for c in seq))
    if k_truth is not None:
        at = next(c for c in seq if c["K"] == k_truth)
        last = seq[-1]
        lines.append(f"ELBOW AT THE TRUTH POINTS: {k_truth} views ({at['truth_median_mean_mm']:.2f} mm; with all "
                     f"{last['K']} views {last['truth_median_mean_mm']:.2f} mm) - the smallest count within 0.15 mm of "
                     f"the best any count reached")
    if k is None:
        lines.append(f"SETTLES ({what} within {tol_mm:g} mm of the all-views result from there on): not below the "
                     f"capture's own {n_views} views")
    else:
        lines.append(f"SETTLES ({what} within {tol_mm:g} mm of the all-views result from there on, every subset "
                     f"accepted): from {k} views")
    use = k_truth if k_truth is not None else k
    if use is not None:
        here = {c["policy"]: c for c in curve if c["K"] == use}
        a, b = here.get("planned") or here.get("planned+"), here.get("random")
        if a and b:
            def t(c):
                truth = "" if c["truth_median_mean_mm"] is None else (
                    f"truth median |e| {c['truth_median_mean_mm']:.2f} mm ({c['truth_median_best_mm']:.2f} .. "
                    f"{c['truth_median_worst_mm']:.2f}), ")
                return (f"{truth}{what} to all views {c['settle_mm']:.2f} mm (worst {c['settle_worst_mm']:.2f}), "
                        f"accepted {c['accepted']}/{c['n']}")
            lines.append(f"at {use} views - planned: {t(a)}")
            lines.append(f"at {use} views - random:  {t(b)}")
    return "\n  ".join(lines)


def pose_shift_mm(parts, poses, ref) -> float:
    """The largest mean displacement of a part's model points between two pose sets (mm)."""
    worst = 0.0
    for p, T, T0 in zip(parts, poses, ref):
        a = p.pts @ T[:3, :3].T + T[:3, 3]
        b = p.pts @ T0[:3, :3].T + T0[:3, 3]
        worst = max(worst, float(np.linalg.norm(a - b, axis=1).mean() * 1000.0))
    return worst


def subsets(view_meta, draws: int, rng: np.random.Generator, max_k: int | None = None):
    """[(policy, K, view indices)]: the planner's first K picks; `draws` random K-subsets of
    the random views (of all the views when the capture has none marked random); and all the
    planned views with 1, 2, ... of the random ones added ("planned+")."""
    kinds = [m.get("kind") for m in view_meta]
    planned = [i for i, k in enumerate(kinds) if k == "planned"]
    random_ = [i for i, k in enumerate(kinds) if k == "random"]
    note = ""
    if planned:
        planned.sort(key=lambda i: view_meta[i].get("rank", i))
    else:                                    # a capture from before 2026-11-27: no kinds
        planned = list(range(len(view_meta)))
        note = "no pick order stored: 'planned' takes the views in the order they were visited; "
    has_random = bool(random_)
    if not random_:
        random_ = list(range(len(view_meta)))
        note += "no random views in this capture: 'random' draws from the planned ones"
    out = []
    for K in range(1, len(planned) + 1):
        if max_k is None or K <= max_k:
            out.append(("planned", K, tuple(planned[:K])))
    for K in range(1, len(random_) + 1):
        if max_k is not None and K > max_k:
            break
        seen = set()
        for _ in range(20 * draws):
            if len(seen) >= draws:
                break
            seen.add(tuple(sorted(rng.choice(random_, K, replace=False).tolist())))
        out += [("random", K, s) for s in sorted(seen)]
    for j in range(1, len(random_) + 1 if has_random else 0):
        K = len(planned) + j
        if max_k is not None and K > max_k:
            break
        seen = set()
        for _ in range(20 * draws):
            if len(seen) >= draws:
                break
            seen.add(tuple(planned) + tuple(sorted(rng.choice(random_, j, replace=False).tolist())))
        out += [("planned+", K, s) for s in sorted(seen)]
    return out, note


def _run(job):
    mode, idx = job
    parts, views = _G["parts"], _G["views"]
    try:
        results, diag = refine_assembly(parts, [views[i] for i in idx], RefineConfig(**MODES[mode]))
    except Exception as exc:                 # a subset the refinement cannot use at all
        return {"mode": mode, "views": list(idx), "error": repr(exc)[:200]}
    d = diag.extrinsic_d_mm
    return {"mode": mode, "views": list(idx), "poses": [np.asarray(r.T, float).tolist() for r in results],
            "accepted": [bool(r.accepted) for r in results],
            "reasons": [("" if r.accepted else str(r.reason)) for r in results],
            "d_mm": None if d is None else [float(x) for x in d]}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("capture", help="a capture directory (<save_dir>/multiview/<stamp>)")
    ap.add_argument("--marks", nargs="*", default=[], help="tack_marks_<stamp>.json of runs on the SAME placement")
    ap.add_argument("--models", default=str(PKG / "models"))
    ap.add_argument("--draws", type=int, default=10, help="random subsets per view count")
    ap.add_argument("--max-k", type=int, default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--selfcal", choices=("both", "on", "off"), default="both")
    ap.add_argument("--extrinsic", default=None, help="replay with this T_tool0_cam (.npy) instead of the capture's")
    ap.add_argument("--kinematics", default=str(PKG / "config" / "ur5e_calibration.yaml"))
    ap.add_argument("--retip", default=None, help="recompute the contacts from the joints with the TCP of this "
                                                  "active_tcp.json (a record made with a wrong pen tip)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--json", default=None, help="also write every row here")
    ap.add_argument("--prior-assembly", default=None,
                    help="an assembly.json whose pose_static are the poses every subset STARTS from (the one-view "
                         "save). Needed when the capture was taken after a refinement had already been applied: "
                         "its own saved poses are then the refined ones, and one view would look as good as eight")
    ap.add_argument("--elbow-mm", type=float, default=0.5,
                    help="the suggested view count is the smallest one from which every result stays within this "
                         "of the all-views result")
    args = ap.parse_args()

    use_kinematics(args.kinematics)
    cap = mc.load_capture(args.capture)
    if args.extrinsic:
        X = np.load(args.extrinsic)
        for v in cap.views:
            v.T_base_cam = ur5e_fk(np.asarray(v.meta["q"], float)) @ X
    prior_note = ""
    if args.prior_assembly:
        prior_note = use_prior(cap.assembly, json.loads(Path(args.prior_assembly).read_text()))
    parts = mc.parts_from_assembly(cap.assembly, args.models)
    if any(p.shape is None for p in parts):
        print("a part has no true shape (part_shapes): the contact score needs one")
        return 1
    plane = mc.table_plane(cap.meta.get("ground_plane_file"))
    views = [mc.preprocess_view(raw, parts, None, plane) for raw in cap.views]
    _G.update(parts=parts, views=views)
    retip = None
    if args.retip:
        retip = np.asarray(json.loads(Path(args.retip).read_text())["tip_tool0_m"], float)
    hand, loose = hand_rows(args.marks, parts) if retip is None else ([], [])
    C = contact_points(args.marks, retip) if retip is not None else (
        np.vstack(loose) if loose else np.zeros((0, 3)))
    residuals, angles, n_truth = truth_scorer(parts, C, hand)
    corners = seam_corners(args.marks, parts)
    n_hand = n_truth - len(C)
    n_angles = sum(r["kind"] == "angle" for r in hand)
    meta = [v.meta for v in cap.views]
    subs, note = subsets(meta, args.draws, np.random.default_rng(args.seed), args.max_k)
    modes = ("on", "off") if args.selfcal == "both" else (args.selfcal,)
    everything = tuple(range(len(views)))
    jobs = [(m, everything) for m in modes] + [(m, s) for m in modes for _, _, s in subs]
    uniq = list(dict.fromkeys(jobs))
    print(f"capture {cap.path.name}: {[o['model'] for o in cap.assembly['objects']]}, {len(views)} views "
          f"({sum(m.get('kind') == 'random' for m in meta)} random), {len(C)} contacts"
          + (f", {n_hand} hand-sheet distances and {n_angles} angles" if hand else "") + f" from {len(args.marks)} mark "
          f"record(s); {len(uniq)} refinements")
    if note:
        print("  NOTE: " + note)
    if prior_note:
        print("  " + prior_note)
    for f in args.marks:                     # the contacts are the truth only as far as the tip was right
        tool = json.loads(Path(f).read_text()).get("tool")
        tip = (f"pen tip {np.round(np.asarray(tool['tip_tool0_m']) * 1000, 2).tolist()} mm ({tool.get('tip_source', '?')})"
               if tool else "names NO pen tip (a record from before 2026-11-27): its contacts are not a checked truth")
        print(f"  {Path(f).name}: {tip}" + (f"; recomputed with {args.retip}" if args.retip else ""))
    if args.jobs > 1:
        with get_context("fork").Pool(args.jobs) as pool:
            done = pool.map(_run, uniq, chunksize=1)
    else:
        done = [_run(j) for j in uniq]
    by = {(r["mode"], tuple(r["views"])): r for r in done}

    # the pose the capture started from: what the ONE view of the save gave (the tracker's pose
    # refined by ICP from the scan pose) - unless refine_pose had already run on this placement
    saved = [np.asarray(p.T_saved, float) for p in parts]
    saved_row = None
    if n_truth or n_angles:
        e, a = residuals(saved), angles(saved)
        print(f"\nsaved pose (before the multi-view, as the capture found it): {_truth_text(e, a)}")
        saved_row = {"distance_median_abs_mm": float(np.median(np.abs(e))) if len(e) else None,
                     "distance_signed_mm": float(e.mean()) if len(e) else None,
                     "distance_worst_mm": float(np.abs(e).max()) if len(e) else None,
                     "angle_mean_abs_deg": float(np.abs(a).mean()) if len(a) else None}

    out_rows, all_views, curve, suggestion = [], {}, [], {}
    for mode in modes:
        ref = by[(mode, everything)]
        if "error" in ref:
            print(f"  self-correction {mode}: all views failed: {ref['error']}")
            continue
        ref_poses = [np.asarray(T) for T in ref["poses"]]
        e, a = residuals(ref_poses), angles(ref_poses)
        dtxt = "" if ref["d_mm"] is None else f"; the views ask for d = {np.round(ref['d_mm'], 2).tolist()} mm"
        print(f"\ncamera self-correction {mode.upper()}{dtxt}")
        if n_truth or n_angles:
            print(f"  all {len(views)} views: {_truth_text(e, a)}; accepted {ref['accepted']}")
            print(f"  moved from the saved pose by {pose_shift_mm(parts, ref_poses, saved):.2f} mm (the part that moved most)")
            all_views[mode] = {"distance_median_abs_mm": float(np.median(np.abs(e))) if len(e) else None,
                               "distance_signed_mm": float(e.mean()) if len(e) else None,
                               "distance_worst_mm": float(np.abs(e).max()) if len(e) else None,
                               "angle_mean_abs_deg": float(np.abs(a).mean()) if len(a) else None,
                               "accepted": ref["accepted"], "d_mm": ref["d_mm"]}
        for part, why in zip(parts, ref["reasons"]):
            if why:                          # a rejected part stays at its saved pose: every row then scores THAT
                print(f"  {part.name} KEPT AS SAVED with all views: {why}")
        # how far a result is from the all-views result: at the tacks ACROSS the seam when the
        # mark records give the tacks, else the whole pose (which also counts a plate sliding in
        # its own plane - 2-4 mm on 2026-12-02 with the seam within 0.7 mm)
        measure = "seam across" if corners else "whole pose"
        if corners:
            s0 = np.abs(seam_shift_mm(corners, saved, ref_poses))
            print(f"  the saved (one-view) seam lies {s0.mean():.2f} mm across from the all-views seam (worst {s0.max():.2f})")
            all_views.setdefault(mode, {})["saved_seam_across_mean_mm"] = float(s0.mean())
            all_views[mode]["saved_seam_across_worst_mm"] = float(s0.max())
        print(f"  {'policy':<8} {'K':>2} {'n':>3}   {'contact median |e| (best .. worst subset)':<42} {'signed':>7}   "
              f"{measure + ', to all views (worst)':<34} accepted")
        for policy in ("planned", "random", "planned+"):
            for K in sorted({k for p, k, _ in subs if p == policy}):
                med, sig, shift, settle, settle_w, acc, n = [], [], [], [], [], 0, 0
                for p, k, s in subs:
                    if p != policy or k != K:
                        continue
                    r = by[(mode, s)]
                    n += 1
                    if "error" in r:
                        continue
                    poses = [np.asarray(T) for T in r["poses"]]
                    ee = residuals(poses)
                    sh = pose_shift_mm(parts, poses, ref_poses)
                    ok = all(r["accepted"])
                    acc += ok
                    med.append(float(np.median(np.abs(ee))) if len(ee) else float("nan"))
                    sig.append(float(ee.mean()) if len(ee) else float("nan"))
                    shift.append(sh)
                    ss = np.abs(seam_shift_mm(corners, poses, ref_poses)) if corners else np.array([sh])
                    settle.append(float(ss.mean())); settle_w.append(float(ss.max()))
                    out_rows.append({"selfcal": mode, "policy": policy, "K": K, "views": list(s),
                                 "contact_median_abs_mm": med[-1], "contact_signed_mm": sig[-1],
                                 "contact_worst_mm": float(np.abs(ee).max()) if len(ee) else float("nan"),
                                 "to_all_views_mm": sh, "accepted": ok, "d_mm": r["d_mm"],
                                 "seam_across_mean_mm": settle[-1] if corners else None,
                                 "seam_across_worst_mm": settle_w[-1] if corners else None})
                if not med:
                    print(f"  {policy:<8} {K:>2} {n:>3}   every subset failed")
                    continue
                ctxt = f"{np.mean(med):5.2f}  ({np.min(med):.2f} .. {np.max(med):.2f})" if n_truth else "no contacts"
                print(f"  {policy:<8} {K:>2} {n:>3}   {ctxt:<42} {np.mean(sig):+7.2f}   "
                      f"{np.mean(settle):5.2f}  ({np.max(settle_w):.2f})".ljust(106) + f" {acc}/{n}")
                curve.append({"selfcal": mode, "policy": policy, "K": K, "n": n, "accepted": acc,
                              "settle_measure": measure, "settle_mm": float(np.mean(settle)),
                              "settle_worst_mm": float(np.max(settle_w)),
                              "to_all_mean_mm": float(np.mean(shift)), "to_all_worst_mm": float(np.max(shift)),
                              "truth_median_mean_mm": float(np.mean(med)) if n_truth else None,
                              "truth_median_best_mm": float(np.min(med)) if n_truth else None,
                              "truth_median_worst_mm": float(np.max(med)) if n_truth else None})
        mine = [c for c in curve if c["selfcal"] == mode]
        k = suggest_k(mine, args.elbow_mm, len(views))
        kt = best_truth_k(mine) if n_truth else None
        suggestion[mode] = {"truth_elbow": kt, "settles_at": k, "settle_measure": measure}
        print("  " + suggestion_text(mine, k, args.elbow_mm, len(views), kt))
    if args.json:
        Path(args.json).write_text(json.dumps({"capture": str(cap.path), "marks": args.marks, "n_contacts": len(C), "n_hand_distances": n_hand, "n_hand_angles": n_angles,
                                               "saved_pose": saved_row, "all_views": all_views,
                                               "prior_assembly": args.prior_assembly, "elbow_mm": args.elbow_mm,
                                               "suggested_views": suggestion, "curve": curve,
                                               "view_meta": [{k: v for k, v in m.items() if k != "q"} for m in meta],
                                               "rows": out_rows}, indent=1))
        print(f"\nrows written to {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
