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
    pairs     two contacts whose tacks are on OPPOSITE sides of one part (the part's faces at
              the two tacks point against each other). Half the difference of their two distances
              from that part - each from the face at its own tack - is how far the part is
              registered off across the seam, along the line between them (mm). What
              is common to both touches drops out of it: a wrong pen LENGTH, the width of the
              pen's tip, a part a little thicker or thinner than its model. It is exact to about
              its own value at the pose the pen was aimed with (a touch that landed on the plate
              short of the wall hides that much). This is the truth for the seam's position
              ACROSS; the contact score above also carries the height, which is only as good as
              the pen length.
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


def contact_labels(marks_files) -> list[str]:
    """A name for every contact `contact_points` returns, in the same order: s<seam>#<tack>."""
    out = []
    for f in marks_files:
        for m in json.loads(Path(f).read_text())["marks"]:
            if not (m.get("contact") and m.get("tip_contact_m")) or m.get("seen_late"):
                continue
            out.append(f"s{m.get('seam_id')}#{m.get('tack_no')}")
    return out


def aim_poses(marks_files, n_parts: int):
    """The poses the pen was aimed with: the assembly stored in the first mark record that has
    one for `n_parts` parts (None without)."""
    for f in marks_files:
        objs = (json.loads(Path(f).read_text()).get("assembly") or {}).get("objects") or []
        if len(objs) == n_parts and all("pose_static" in o for o in objs):
            return [np.asarray(o["pose_static"], float).reshape(4, 4) for o in objs]
    return None


def contact_walls(marks_files, parts) -> list[list[dict]]:
    """For every contact `contact_points` returns, in the same order: the faces of the joint at
    its tack. For each of the two parts that meet there, the root point and the part's outward
    normal in the open corner, held in the part's own frame (`hand_check.corner` at the poses
    the pen was aimed with: the record's own assembly). The normal is taken a little back
    along the pen, not at the contact: a contact sits in the root, beside the standing part's
    bottom edge, where the nearest surface flips between the wall and the end face. Empty for
    a record without an assembly, or a mark without its target."""
    out = []
    for f in marks_files:
        doc = json.loads(Path(f).read_text())
        objs = (doc.get("assembly") or {}).get("objects") or []
        poses = ([np.asarray(o["pose_static"], float).reshape(4, 4) for o in objs]
                 if len(objs) == len(parts) and all("pose_static" in o for o in objs) else None)
        for m in doc["marks"]:
            if not (m.get("contact") and m.get("tip_contact_m")) or m.get("seen_late"):
                continue
            walls = []
            if poses is not None and m.get("point_m") is not None and m.get("axis_m") is not None:
                co = hc.corner(parts, poses, m)
                for i, n in zip(co["parts"], co["normals"]):
                    Ti = np.linalg.inv(poses[i])
                    walls.append({"part_index": int(i), "point_local": Ti[:3, :3] @ co["point_m"] + Ti[:3, 3],
                                  "normal_local": poses[i][:3, :3].T @ np.asarray(n, float)})
            out.append(walls)
    return out


def _wall(walls: list[list[dict]], i: int, j: int):
    return next((w for w in walls[i] if w["part_index"] == j), None)


def opposite_pairs(walls: list[list[dict]], opposed: float = -0.5) -> list[dict]:
    """The pairs of contacts whose tacks lie on OPPOSITE sides of one part: that part's faces
    at the two tacks point against each other (dot product of the normals under `opposed`).
    The most opposed pairs first, every contact in one pair per part at most. A plate touched
    from above never gives one: its normal is the same at every tack."""
    out = []
    for j in sorted({w["part_index"] for ws in walls for w in ws}):
        have = [(i, _wall(walls, i, j)) for i in range(len(walls)) if _wall(walls, i, j) is not None]
        cand = sorted((float(wa["normal_local"] @ wb["normal_local"]), ia, ib)
                      for x, (ia, wa) in enumerate(have) for ib, wb in have[x + 1:]
                      if float(wa["normal_local"] @ wb["normal_local"]) < opposed)
        used: set[int] = set()
        for dot, ia, ib in cand:
            if ia in used or ib in used:
                continue
            used |= {ia, ib}
            out.append({"part_index": j, "a": ia, "b": ib, "dot": dot})
    return out


def wall_distance_mm(poses, contact: np.ndarray, wall: dict) -> float:
    """How far a contact lies in front of one face of its tack's joint at `poses` (mm, along
    the face's outward normal; - = behind it)."""
    T = np.asarray(poses[wall["part_index"]], float)
    return float((T[:3, :3] @ wall["normal_local"]) @ (np.asarray(contact, float) - (T[:3, :3] @ wall["point_local"] + T[:3, 3]))
                 * 1000.0)


def pair_shift_mm(poses, contacts: np.ndarray, pairs: list[dict], walls: list[list[dict]]) -> np.ndarray:
    """For every opposite pair: half the difference of its two contacts' distances from the
    pair's part, each from the part's face at its own tack, at `poses` (mm). + : the real part
    stands toward contact `a` of where it is registered. A common offset of the two touches
    (pen length, tip width, a part thicker than its model) is not in it; on a round part the
    faces are tangent planes, and what that leaves out is the same on both sides."""
    contacts = np.asarray(contacts, float).reshape(-1, 3)
    out = []
    for pr in pairs:
        j = pr["part_index"]
        out.append(0.5 * (wall_distance_mm(poses, contacts[pr["a"]], _wall(walls, pr["a"], j))
                          - wall_distance_mm(poses, contacts[pr["b"]], _wall(walls, pr["b"], j))))
    return np.asarray(out, float)


def _pair_text(v: np.ndarray) -> str:
    return ("opposite pairs " + ", ".join(f"{x:+.2f}" for x in v) + " mm") if len(v) else "no opposite pairs"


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


def best_truth_k(curve: list[dict], tol_mm: float = 0.15, key: str = "truth_median_mean_mm"):
    """The smallest view count (planned order) whose error at the truth points is within
    `tol_mm` of the smallest error any count reached: the elbow of the truth curve. More views
    after it may be no better, or worse; that is a finding, not a reason to go on. `key`: the
    column it is read on (the contact score, or "pair_mean_mm" for the opposite pairs)."""
    seq = sorted((c for c in curve if c["policy"] in ("planned", "planned+") and c.get(key) is not None
                  and c["accepted"] == c["n"]), key=lambda c: c["K"])
    if not seq:
        return None
    best = min(c[key] for c in seq)
    return int(next(c["K"] for c in seq if c[key] <= best + tol_mm))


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
        if a and (b or here.get("offset")):
            def t(c):
                truth = "" if c["truth_median_mean_mm"] is None else (
                    f"truth median |e| {c['truth_median_mean_mm']:.2f} mm ({c['truth_median_best_mm']:.2f} .. "
                    f"{c['truth_median_worst_mm']:.2f}), ")
                return (f"{truth}{what} to all views {c['settle_mm']:.2f} mm (worst {c['settle_worst_mm']:.2f}), "
                        f"accepted {c['accepted']}/{c['n']}")
            lines.append(f"at {use} views - planned: {t(a)}")
            if b:
                lines.append(f"at {use} views - random:  {t(b)}")
            if here.get("offset"):
                lines.append(f"at {use} views - offset:  {t(here['offset'])}")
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
    offset_ = [i for i, k in enumerate(kinds) if k == "offset"]     # random views that aim beside the centre
    for K in range(1, len(offset_) + 1):
        if max_k is not None and K > max_k:
            break
        seen = set()
        for _ in range(20 * draws):
            if len(seen) >= draws:
                break
            seen.add(tuple(sorted(rng.choice(offset_, K, replace=False).tolist())))
        out += [("offset", K, s) for s in sorted(seen)]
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


def view_directions(view_meta) -> np.ndarray:
    """Unit vectors from the parts to each camera position (azimuth, elevation)."""
    a = np.radians([float(m.get("azimuth_deg", 0.0)) for m in view_meta])
    e = np.radians([float(m.get("elevation_deg", 0.0)) for m in view_meta])
    return np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])


def spread_deg(dirs: np.ndarray, idx) -> tuple[float, float]:
    """(mean, smallest) angle between the viewing directions of the views `idx`, in degrees:
    how far apart the cameras stood around the parts."""
    d = dirs[list(idx)]
    ang = [float(np.degrees(np.arccos(np.clip(d[i] @ d[j], -1.0, 1.0))))
           for i in range(len(d)) for j in range(i + 1, len(d))]
    return (float(np.mean(ang)), float(np.min(ang))) if ang else (0.0, 0.0)


def spread_subsets(n_views: int, k: int, max_n: int, rng: np.random.Generator) -> list[tuple]:
    """Every combination of `k` of the capture's views; a random `max_n` of them when there are more."""
    import itertools
    every = list(itertools.combinations(range(n_views), k))
    if len(every) <= max_n:
        return every
    return [every[i] for i in sorted(rng.choice(len(every), max_n, replace=False).tolist())]


def which_views_summary(rows: list[dict], planned_first: tuple | None) -> tuple[dict, str]:
    """Does it matter WHICH views are taken? `rows`: one per combination (views, mean_angle_deg,
    min_angle_deg, truth_mm or None, seam_mm, accepted). Compares the third of the combinations
    that stand closest together with the third that stand farthest apart, names the closest and
    the farthest combination, and says where the planner's own first views rank among them all."""
    key = "truth_mm" if rows and rows[0].get("truth_mm") is not None else "seam_mm"
    what = "error at the truth points" if key == "truth_mm" else "seam across, to all views"
    rs = sorted(rows, key=lambda r: r["mean_angle_deg"])
    n = len(rs)
    third = max(1, n // 3)
    close, far = rs[:third], rs[-third:]
    val = np.array([r[key] for r in rs]); ang = np.array([r["mean_angle_deg"] for r in rs])
    rank = lambda v: np.argsort(np.argsort(v)).astype(float)
    rho = float(np.corrcoef(rank(ang), rank(val))[0, 1]) if n > 2 and val.std() > 0 and ang.std() > 0 else float("nan")
    out = {"k": len(rs[0]["views"]) if rs else 0, "n": n, "measure": what, "spearman_angle_vs_error": rho,
           "closest_third": {"mean_angle_deg": float(np.mean([r["mean_angle_deg"] for r in close])),
                             "mean_mm": float(np.mean([r[key] for r in close])), "worst_mm": float(np.max([r[key] for r in close])),
                             "accepted": int(sum(r["accepted"] for r in close)), "n": len(close)},
           "farthest_third": {"mean_angle_deg": float(np.mean([r["mean_angle_deg"] for r in far])),
                              "mean_mm": float(np.mean([r[key] for r in far])), "worst_mm": float(np.max([r[key] for r in far])),
                              "accepted": int(sum(r["accepted"] for r in far)), "n": len(far)},
           "closest": rs[0], "farthest": rs[-1], "best": min(rs, key=lambda r: r[key]), "worst": max(rs, key=lambda r: r[key]),
           "median_mm": float(np.median(val)), "q25_mm": float(np.percentile(val, 25)),
           "q75_mm": float(np.percentile(val, 75)), "best_mm": float(val.min()), "worst_mm": float(val.max()),
           "accepted_percent": float(np.mean([r["accepted"] for r in rs]) * 100.0)}
    lines = [f"WHICH {out['k']} VIEWS? all {n} combinations of the capture's views, by how far apart the cameras stood "
             f"({what}, mm):",
             f"  the third standing CLOSEST together (mean angle {out['closest_third']['mean_angle_deg']:.0f} deg): mean "
             f"{out['closest_third']['mean_mm']:.2f}, worst {out['closest_third']['worst_mm']:.2f}, accepted "
             f"{out['closest_third']['accepted']}/{out['closest_third']['n']}",
             f"  the third standing FARTHEST apart (mean angle {out['farthest_third']['mean_angle_deg']:.0f} deg): mean "
             f"{out['farthest_third']['mean_mm']:.2f}, worst {out['farthest_third']['worst_mm']:.2f}, accepted "
             f"{out['farthest_third']['accepted']}/{out['farthest_third']['n']}",
             f"  the closest combination {list(rs[0]['views'])} ({rs[0]['mean_angle_deg']:.0f} deg): {rs[0][key]:.2f};   "
             f"the farthest {list(rs[-1]['views'])} ({rs[-1]['mean_angle_deg']:.0f} deg): {rs[-1][key]:.2f}",
             f"  best of all {list(out['best']['views'])}: {out['best'][key]:.2f};   worst {list(out['worst']['views'])}: "
             f"{out['worst'][key]:.2f};   median {out['median_mm']:.2f}",
             f"  rank correlation between the angle and the error: {rho:+.2f} (negative: farther apart is better)"]
    if planned_first is not None:
        mine = next((r for r in rs if tuple(r["views"]) == tuple(sorted(planned_first))), None)
        if mine is not None:
            better = float(np.mean(val > mine[key])) * 100.0
            out["planned"] = {**mine, "better_than_percent": better}
            lines.append(f"  the planner's own first {out['k']} views {list(mine['views'])} ({mine['mean_angle_deg']:.0f} deg): "
                         f"{mine[key]:.2f} - better than {better:.0f} % of all combinations")
    return out, "\n".join(lines)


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
    ap.add_argument("--which-k", type=int, nargs="*", default=[3],
                    help="also refine EVERY combination of this many views (of all kinds): how much does it matter "
                         "WHICH views are taken, and do views that stand far apart do better than views close "
                         "together? Several counts (e.g. 1 2 3 4 5 6) give the error over all combinations by "
                         "view count; none = not")
    ap.add_argument("--which-max", type=int, default=300, help="at most this many combinations (a random sample beyond)")
    ap.add_argument("--which-only", action="store_true", help="only the --which-k analysis (and the all-views reference)")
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
    CP, labels = contact_points(args.marks, retip), contact_labels(args.marks)   # every contact, sheet or not
    aimed = aim_poses(args.marks, len(parts))
    walls = contact_walls(args.marks, parts)
    pairs = opposite_pairs(walls) if aimed is not None else []
    pair_aim = pair_shift_mm(aimed, CP, pairs, walls) if pairs else np.zeros(0)
    pair_names = [f"{parts[pr['part_index']].name} {labels[pr['a']]}/{labels[pr['b']]}" for pr in pairs]

    def pair_abs(poses) -> np.ndarray:
        return np.abs(pair_shift_mm(poses, CP, pairs, walls)) if pairs else np.zeros(0)
    corners = seam_corners(args.marks, parts)
    n_hand = n_truth - len(C)
    n_angles = sum(r["kind"] == "angle" for r in hand)
    meta = [v.meta for v in cap.views]
    subs, note = subsets(meta, args.draws, np.random.default_rng(args.seed), args.max_k)
    modes = ("on", "off") if args.selfcal == "both" else (args.selfcal,)
    everything = tuple(range(len(views)))
    if args.which_only:
        subs, modes = [], (("on",) if "on" in modes else modes[:1])
    which_mode = "on" if "on" in modes else modes[0]
    which_subs = {k: spread_subsets(len(views), k, args.which_max, np.random.default_rng(args.seed + k))
                  for k in sorted(set(args.which_k)) if 0 < k < len(views)}
    _planned = sorted([i for i, m in enumerate(meta) if m.get("kind") == "planned"], key=lambda i: meta[i].get("rank", i))
    for k, ss in which_subs.items():         # the planner's own first k is always among them, to be ranked
        first = tuple(sorted(_planned[:k]))
        if len(_planned) >= k and first not in set(ss):
            ss.append(first)
    jobs = ([(m, everything) for m in modes] + [(m, s) for m in modes for _, _, s in subs]
            + [(which_mode, s) for ss in which_subs.values() for s in ss])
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
    if pairs:
        print(f"  {len(pairs)} opposite pair(s) of contacts: " + "; ".join(pair_names))
        print("    half the difference of a pair's two distances from its part = the part's error ACROSS the seam there; "
              "the pen length drops out")
        print(f"    at the poses the pen was aimed with: {_pair_text(pair_aim)} - a pair is exact to about this much")
    elif len(CP):
        print("  no two contacts at tacks on opposite sides of one part" + ("" if aimed is not None else
              " could be looked for: the mark record stores no assembly") + ": no opposite-pair measure")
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
        pv = pair_shift_mm(saved, CP, pairs, walls) if pairs else np.zeros(0)
        print(f"\nsaved pose (before the multi-view, as the capture found it): {_truth_text(e, a)}"
              + (f"; {_pair_text(pv)}" if pairs else ""))
        saved_row = {"distance_median_abs_mm": float(np.median(np.abs(e))) if len(e) else None,
                     "distance_signed_mm": float(e.mean()) if len(e) else None,
                     "distance_worst_mm": float(np.abs(e).max()) if len(e) else None,
                     "angle_mean_abs_deg": float(np.abs(a).mean()) if len(a) else None,
                     "pair_shift_mm": pv.tolist() if pairs else None,
                     "pair_mean_abs_mm": float(np.abs(pv).mean()) if pairs else None}

    out_rows, all_views, curve, suggestion = [], {}, [], {}
    for mode in (() if args.which_only else modes):
        ref = by[(mode, everything)]
        if "error" in ref:
            print(f"  self-correction {mode}: all views failed: {ref['error']}")
            continue
        ref_poses = [np.asarray(T) for T in ref["poses"]]
        e, a = residuals(ref_poses), angles(ref_poses)
        dtxt = "" if ref["d_mm"] is None else f"; the views ask for d = {np.round(ref['d_mm'], 2).tolist()} mm"
        print(f"\ncamera self-correction {mode.upper()}{dtxt}")
        if n_truth or n_angles:
            pv = pair_shift_mm(ref_poses, CP, pairs, walls) if pairs else np.zeros(0)
            print(f"  all {len(views)} views: {_truth_text(e, a)}" + (f"; {_pair_text(pv)}" if pairs else "")
                  + f"; accepted {ref['accepted']}")
            print(f"  moved from the saved pose by {pose_shift_mm(parts, ref_poses, saved):.2f} mm (the part that moved most)")
            all_views[mode] = {"distance_median_abs_mm": float(np.median(np.abs(e))) if len(e) else None,
                               "distance_signed_mm": float(e.mean()) if len(e) else None,
                               "distance_worst_mm": float(np.abs(e).max()) if len(e) else None,
                               "angle_mean_abs_deg": float(np.abs(a).mean()) if len(a) else None,
                               "accepted": ref["accepted"], "d_mm": ref["d_mm"],
                               "pair_shift_mm": pv.tolist() if pairs else None,
                               "pair_mean_abs_mm": float(np.abs(pv).mean()) if pairs else None}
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
              f"{'opposite pairs |e| (best .. worst)':<36} {measure + ', to all views (worst)':<34} accepted")
        for policy in ("planned", "random", "offset", "planned+"):
            for K in sorted({k for p, k, _ in subs if p == policy}):
                med, sig, shift, settle, settle_w, acc, n, pair = [], [], [], [], [], 0, 0, []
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
                    pa = pair_abs(poses)
                    pair.append(float(pa.mean()) if len(pa) else float("nan"))
                    shift.append(sh)
                    ss = np.abs(seam_shift_mm(corners, poses, ref_poses)) if corners else np.array([sh])
                    settle.append(float(ss.mean())); settle_w.append(float(ss.max()))
                    out_rows.append({"selfcal": mode, "policy": policy, "K": K, "views": list(s),
                                 "contact_median_abs_mm": med[-1], "contact_signed_mm": sig[-1],
                                 "contact_worst_mm": float(np.abs(ee).max()) if len(ee) else float("nan"),
                                 "to_all_views_mm": sh, "accepted": ok, "d_mm": r["d_mm"],
                                 "pair_mean_abs_mm": pair[-1] if pairs else None,
                                 "pair_worst_abs_mm": float(pa.max()) if pairs else None,
                                 "seam_across_mean_mm": settle[-1] if corners else None,
                                 "seam_across_worst_mm": settle_w[-1] if corners else None})
                if not med:
                    print(f"  {policy:<8} {K:>2} {n:>3}   every subset failed")
                    continue
                ctxt = f"{np.mean(med):5.2f}  ({np.min(med):.2f} .. {np.max(med):.2f})" if n_truth else "no contacts"
                ptxt = f"{np.mean(pair):5.2f}  ({np.min(pair):.2f} .. {np.max(pair):.2f})" if pairs else "no pairs"
                print(f"  {policy:<8} {K:>2} {n:>3}   {ctxt:<42} {np.mean(sig):+7.2f}   {ptxt:<36} "
                      f"{np.mean(settle):5.2f}  ({np.max(settle_w):.2f})".ljust(143) + f" {acc}/{n}")
                curve.append({"selfcal": mode, "policy": policy, "K": K, "n": n, "accepted": acc,
                              "settle_measure": measure, "settle_mm": float(np.mean(settle)),
                              "settle_worst_mm": float(np.max(settle_w)),
                              "to_all_mean_mm": float(np.mean(shift)), "to_all_worst_mm": float(np.max(shift)),
                              "truth_median_mean_mm": float(np.mean(med)) if n_truth else None,
                              "truth_median_best_mm": float(np.min(med)) if n_truth else None,
                              "truth_median_worst_mm": float(np.max(med)) if n_truth else None,
                              "pair_mean_mm": float(np.mean(pair)) if pairs else None,
                              "pair_best_mm": float(np.min(pair)) if pairs else None,
                              "pair_worst_mm": float(np.max(pair)) if pairs else None})
        mine = [c for c in curve if c["selfcal"] == mode]
        k = suggest_k(mine, args.elbow_mm, len(views))
        kt = best_truth_k(mine) if n_truth else None
        kp = best_truth_k(mine, key="pair_mean_mm") if pairs else None
        suggestion[mode] = {"truth_elbow": kt, "settles_at": k, "settle_measure": measure, "pair_elbow": kp}
        print("  " + suggestion_text(mine, k, args.elbow_mm, len(views), kt))
        if pairs:
            seq = sorted((c for c in mine if c["policy"] in ("planned", "planned+")), key=lambda c: c["K"])
            print("  across the seam by the opposite pairs, by view count (planned order): "
                  + ", ".join(f"{c['K']}: {c['pair_mean_mm']:.2f}" for c in seq))
            if kp is not None:
                at = next(c for c in seq if c["K"] == kp)
                print(f"  ELBOW BY THE OPPOSITE PAIRS: {kp} views ({at['pair_mean_mm']:.2f} mm; a pair is exact to about "
                      f"{np.abs(pair_aim).max():.2f} mm, so counts closer together than that are not told apart)")
    which = None
    if which_subs and "error" not in by[(which_mode, everything)]:
        ref_poses = [np.asarray(T) for T in by[(which_mode, everything)]["poses"]]
        dirs = view_directions(meta)
        kinds = [m.get("kind") for m in meta]
        planned = sorted([i for i, k in enumerate(kinds) if k == "planned"], key=lambda i: meta[i].get("rank", i))
        by_k, texts = {}, {}
        for k, ss_k in which_subs.items():
            wrows = []
            for s in ss_k:
                r = by[(which_mode, s)]
                if "error" in r:
                    continue
                poses = [np.asarray(T) for T in r["poses"]]
                ee = residuals(poses)
                mean_a, min_a = spread_deg(dirs, s)
                ss = (np.abs(seam_shift_mm(corners, poses, ref_poses)) if corners
                      else np.array([pose_shift_mm(parts, poses, ref_poses)]))
                wrows.append({"views": list(s), "kinds": [str(meta[i].get("kind")) for i in s], "mean_angle_deg": mean_a,
                              "min_angle_deg": min_a, "truth_mm": float(np.median(np.abs(ee))) if len(ee) else None,
                              "pair_mm": float(pair_abs(poses).mean()) if pairs else None,
                              "seam_mm": float(ss.mean()), "accepted": bool(all(r["accepted"]))})
            if wrows:
                first = tuple(planned[:k]) if len(planned) >= k else None
                summary, texts[k] = which_views_summary(wrows, first)
                by_k[str(k)] = {"summary": summary, "rows": wrows}
        if by_k:
            print(f"\ncamera self-correction {which_mode.upper()}: every combination of views, whichever kind")
            print(f"  {'K':>2} {'combinations':>12}   {'median':>6} {'quartiles':>13}   {'best':>5} {'worst':>6}   accepted   "
                  f"planner's first K")
            for k, v in sorted(by_k.items(), key=lambda kv: int(kv[0])):
                sm = v["summary"]
                mine = (f"{sm['planned'][('truth_mm' if sm['measure'].startswith('error') else 'seam_mm')]:.2f} (better than "
                        f"{sm['planned']['better_than_percent']:.0f} %)") if "planned" in sm else "-"
                print(f"  {int(k):>2} {sm['n']:>12}   {sm['median_mm']:>6.2f} {sm['q25_mm']:>6.2f}-{sm['q75_mm']:<6.2f}   "
                      f"{sm['best_mm']:>5.2f} {sm['worst_mm']:>6.2f}   {sm['accepted_percent']:>5.0f} %    {mine}")
            for k in sorted(texts):
                if k >= 2:
                    print("\n" + texts[k])
            which = {"selfcal": which_mode, "by_k": by_k}
    if args.json:
        if args.which_only and Path(args.json).is_file():      # keep the tables of the full study, add this part
            doc = json.loads(Path(args.json).read_text())
            old = doc.get("which_views") or {}
            if which and isinstance(old.get("by_k"), dict):       # keep the counts analysed earlier
                which["by_k"] = {**old["by_k"], **which["by_k"]}
            doc["which_views"] = which
            Path(args.json).write_text(json.dumps(doc, indent=1))
            print(f"\nwhich-views part written into {args.json}")
            return 0
        Path(args.json).write_text(json.dumps({"capture": str(cap.path), "marks": args.marks, "n_contacts": len(C), "n_hand_distances": n_hand, "n_hand_angles": n_angles,
                                               "saved_pose": saved_row, "all_views": all_views,
                                               "pairs": [{"part": parts[pr["part_index"]].name, "a": labels[pr["a"]],
                                                          "b": labels[pr["b"]], "normals_dot": pr["dot"],
                                                          "at_aim_mm": float(v)} for pr, v in zip(pairs, pair_aim)],
                                               "prior_assembly": args.prior_assembly, "elbow_mm": args.elbow_mm,
                                               "suggested_views": suggestion, "curve": curve,
                                               "view_meta": [{k: v for k, v in m.items() if k != "q"} for m in meta],
                                               "which_views": which, "rows": out_rows}, indent=1))
        print(f"\nrows written to {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
