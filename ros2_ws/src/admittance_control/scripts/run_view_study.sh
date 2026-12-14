#!/usr/bin/env bash
# One configuration of the view study, start to finish, and everything kept.
#
#   The parts are on the table, registered and SAVED (the gestures, as always), and are not
#   touched again until this script has finished. Then, in a sourced ROS shell with the venv:
#
#     bash src/admittance_control/scripts/run_view_study.sh sp3_on_base
#     bash src/admittance_control/scripts/run_view_study.sh s3_on_r2 --note "second placement"
#
#   What it does (it asks before each step that moves the robot):
#     1. opens experiments/<time>_<name>/ and keeps the state of the cell and the ONE-VIEW poses
#     2. one-view result: welding_points on the saved poses (how many seams, the fit-up)
#     3. ONE large multi-view capture: --views planned + --random random + --offset offset views
#        (ROBOT MOVES, about 24 camera poses), refined with all of them; the counts are set back afterwards
#     4. welding_points again, the reach report, the marking plan
#     5. marks every tack as a DOT (ROBOT TOUCHES THE PARTS). Touches on OPPOSITE sides of a part
#        are what the study reads the error across the seam from (the pen length drops out of
#        a pair), so the more tacks reachable on both sides, the better. An empty hand sheet
#        is written too; filling it is optional
#     6. the view study on that capture: every view count from 1 up, planned against random,
#        each replayed from the one-view poses -> the table, the suggested view count, and
#        planned against random at that count (view_study.txt / view_study.json)
#     7. one line in experiments/index.csv
#
#   The view counts are NOT searched by moving the robot again and again: the capture stores
#   every view, so any subset is refined offline exactly as if only those had been taken.
#
#   Options:
#     --views N        planned views to ask for (default 8; the planner stops earlier by itself)
#     --random N       random views on top (default 8)
#     --offset N       random views that aim BESIDE the parts' centre, a third set (default 8; 0 = none)
#     --which-k "K .." view counts for which EVERY combination of views is refined as well (default "3";
#                      "1 2 3 4 5 6" gives the curve over all combinations and takes about 40 minutes more)
#     --offset-radius M  how far beside the centre, at most, in metres (default 0.05)
#     --draws N        random subsets per view count in the study (default 8)
#     --note "text"    kept in the manifest and the index
#     --use-marks F    do not mark: use this existing marks record of the SAME placement
#     --no-marking     no marking and no marks (the study then has no truth points)
#     --study-only D   only step 6 and 7 again for the folder D (after the hand sheet was filled)
#     --yes            do not wait for Enter before the robot moves (not recommended)
set -uo pipefail

PKG="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
RESULTS="$PKG/scripts/foundationpose_results"
REC="python3 $PKG/scripts/experiment_record.py"
VIEWS=8; RANDOM_VIEWS=8; OFFSET_VIEWS=8; OFFSET_RADIUS=0.05; WHICH_K="3"; DRAWS=8; NOTE=""; USE_MARKS=""; NO_MARKING=0; STUDY_ONLY=""; YES=0; NAME=""

while [ $# -gt 0 ]; do
  case "$1" in
    --views) VIEWS="$2"; shift 2;;
    --random) RANDOM_VIEWS="$2"; shift 2;;
    --offset) OFFSET_VIEWS="$2"; shift 2;;
    --offset-radius) OFFSET_RADIUS="$2"; shift 2;;
    --which-k) WHICH_K="$2"; shift 2;;
    --draws) DRAWS="$2"; shift 2;;
    --note) NOTE="$2"; shift 2;;
    --use-marks) USE_MARKS="$(readlink -f "$2")"; shift 2;;
    --no-marking) NO_MARKING=1; shift;;
    --study-only) STUDY_ONLY="$(readlink -f "$2")"; shift 2;;
    --yes) YES=1; shift;;
    -h|--help) sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0;;
    -*) echo "unknown option $1"; exit 2;;
    *) NAME="$1"; shift;;
  esac
done

say()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
stop() { printf '\n\033[1mSTOPPED: %s\033[0m\n' "$*"; exit 1; }
ask()  { [ "$YES" = 1 ] && return 0; read -r -p "   $* - Enter to go on, Ctrl-C to stop. " _; }
LAST=""
call() {            # call <service>: the answer in $LAST; true when success=True
  LAST="$(ros2 service call "$1" std_srvs/srv/Trigger 2>&1)"
  grep -q "success=True" <<<"$LAST"
}
message() { sed -n "s/.*message=['\"]\(.*\)['\"])$/\1/p" <<<"$LAST" | sed 's/\\n/\n/g'; }

study() {           # study <folder>
  local exp="$1" cap marks prior
  cap="$(python3 - "$exp" <<'PY'
import json, sys
m = json.load(open(sys.argv[1] + "/manifest.json"))
print((m.get("captures") or [{}])[-1].get("path", ""))
PY
)"
  [ -n "$cap" ] && [ -d "$cap" ] || stop "no capture recorded in $exp/manifest.json"
  marks="$(ls "$exp"/tack_marks_*[0-9].json 2>/dev/null | tail -1 || true)"
  if [ -n "$marks" ]; then
    # the record beside its hand sheet in marks_history/ is the one the study reads the sheet from
    local live="$RESULTS/marks_history/$(basename "$marks")"
    [ -f "$live" ] && marks="$live"
  fi
  say "view study on $(basename "$cap")${marks:+ with $(basename "$marks")} (this takes a while: every subset is refined)"
  # shellcheck disable=SC2086
  python3 "$PKG/scripts/multiview_view_study.py" "$cap" ${marks:+--marks "$marks"} \
      --prior-assembly "$exp/assembly_single_view.json" --draws "$DRAWS" --which-k $WHICH_K \
      --json "$exp/view_study.json" 2>&1 | tee "$exp/view_study.txt"
  if [ -n "$marks" ] && [ -f "${marks%.json}_hand.json" ]; then cp -f "${marks%.json}_hand.json" "$exp/"; fi
  $REC index "$exp"
}

if [ -n "$STUDY_ONLY" ]; then
  [ -f "$STUDY_ONLY/manifest.json" ] || stop "$STUDY_ONLY is not an experiment folder"
  study "$STUDY_ONLY"
  say "done: $STUDY_ONLY"
  exit 0
fi

[ -n "$NAME" ] || { sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2; }
command -v ros2 >/dev/null || stop "ros2 is not on the PATH: source ROS and install/setup.bash first"
ros2 node list 2>/dev/null | grep -q "^/icp_pose_refiner$" || stop "/icp_pose_refiner is not running (the perception launch)"
[ -f "$RESULTS/assembly.json" ] || stop "no saved assembly: register and save the parts first"

# ---------------------------------------------------------------- 1. the folder
say "1. the experiment folder"
EXP="$($REC start "$NAME" --note "$NOTE" | tail -1)"
[ -d "$EXP" ] || stop "could not open the experiment folder"
echo "   $EXP"
python3 - "$EXP" <<'PY'
import json, sys
m = json.load(open(sys.argv[1] + "/manifest.json"))
print("   parts:", " + ".join(m["parts"]))
for line in m["single_view_prior"]:
    print("   one-view poses:", line)
PY
ALREADY_REFINED="$(python3 - "$EXP" <<'PY'
import json, sys
a = json.load(open(sys.argv[1] + "/assembly_at_start.json"))
print(int(any((o.get("refine") or {}).get("accepted") for o in a.get("objects", []))))
PY
)"

# ---------------------------------------------------------------- 2. the one-view result
say "2. the one-view result"
if [ "$ALREADY_REFINED" = 1 ]; then
  echo "   a multi-view correction is already applied to this assembly: the node no longer holds the"
  echo "   one-view poses, so its seams cannot be asked for again. The one-view POSES are kept"
  echo "   (assembly_single_view.json) and the study replays from them."
else
  call /icp_pose_refiner/welding_points || true
  message
  $REC snap "$EXP" single_view --message "$(message)"
  # welding_points may turn a part about its axis to rest its cut on the other ("spin settled"): the
  # capture then starts from THAT pose, so it is the one-view pose the study has to replay from
  # (until 2026-12-03 the copy made at the start was kept: E2 on the base was replayed 41 deg off)
  if [ -f "$EXP/single_view/assembly.json" ]; then
    cp -f "$EXP/assembly_single_view.json" "$EXP/assembly_single_view_at_start.json"
    cp -f "$EXP/single_view/assembly.json" "$EXP/assembly_single_view.json"
  fi
fi

# ---------------------------------------------------------------- 3. the large capture
say "3. the multi-view capture: $VIEWS planned + $RANDOM_VIEWS random + $OFFSET_VIEWS offset views"
OLD_VIEWS="$(ros2 param get /icp_pose_refiner mv_n_views 2>/dev/null | grep -o '[0-9]\+' | tail -1)"
OLD_RANDOM="$(ros2 param get /icp_pose_refiner mv_n_random_views 2>/dev/null | grep -o '[0-9]\+' | tail -1)"
[ -n "$OLD_RANDOM" ] || stop "the ICP node has no mv_n_random_views: restart the perception launch (it was rebuilt)"
# the study's random views stand at the planned views' distance, as in the five configurations of
# 2026-12-03 and 12-07 (all at 0.40 m). Since 2026-12-14 the node draws a random view's distance from
# mv_random_distance_range_m (0.35-0.50 m, for the real test set): pinned here, set back afterwards
OLD_RANGE="$(ros2 param get /icp_pose_refiner mv_random_distance_range_m 2>/dev/null | grep -o '\[[^]]*\]' | tail -1)"
STUDY_DIST="$(ros2 param get /icp_pose_refiner mv_view_distance_m 2>/dev/null | grep -o '[0-9.]\+' | tail -1)"
if [ "$OFFSET_VIEWS" != 0 ]; then
  ros2 param get /icp_pose_refiner mv_n_offset_views >/dev/null 2>&1 \
    || stop "the ICP node has no mv_n_offset_views (added 2026-12-03): restart the perception launch, or run without --offset"
fi
restore() {
  ros2 param set /icp_pose_refiner mv_n_views "${OLD_VIEWS:-4}" >/dev/null 2>&1
  ros2 param set /icp_pose_refiner mv_n_random_views "${OLD_RANDOM:-0}" >/dev/null 2>&1
  [ "$OFFSET_VIEWS" = 0 ] || ros2 param set /icp_pose_refiner mv_n_offset_views 0 >/dev/null 2>&1
  [ -z "$OLD_RANGE" ] || ros2 param set /icp_pose_refiner mv_random_distance_range_m "$OLD_RANGE" >/dev/null 2>&1
  echo "   view counts set back to ${OLD_VIEWS:-4} planned + ${OLD_RANDOM:-0} random + 0 offset"
}
trap restore EXIT
ask "THE ROBOT MOVES to about $((VIEWS + RANDOM_VIEWS + OFFSET_VIEWS)) camera poses around the parts (several minutes)"
ros2 param set /icp_pose_refiner mv_n_views "$VIEWS" >/dev/null || stop "could not set mv_n_views"
ros2 param set /icp_pose_refiner mv_n_random_views "$RANDOM_VIEWS" >/dev/null || stop "could not set mv_n_random_views"
if [ -n "$OLD_RANGE" ]; then
  ros2 param set /icp_pose_refiner mv_random_distance_range_m "[${STUDY_DIST:-0.4}, ${STUDY_DIST:-0.4}]" >/dev/null \
    || stop "could not pin mv_random_distance_range_m"
fi
if [ "$OFFSET_VIEWS" != 0 ]; then
  ros2 param set /icp_pose_refiner mv_n_offset_views "$OFFSET_VIEWS" >/dev/null || stop "could not set mv_n_offset_views"
  ros2 param set /icp_pose_refiner mv_offset_radius_m "$OFFSET_RADIUS" >/dev/null || stop "could not set mv_offset_radius_m"
fi
call /icp_pose_refiner/refine_pose; REFINED=$?
message
CAP_ID="$(grep -o 'capture [0-9]\{8\}-[0-9]\{6\}' <<<"$LAST" | head -1 | cut -d' ' -f2)"
[ -n "$CAP_ID" ] || CAP_ID="$(ls "$RESULTS/multiview" | tail -1)"
CAP="$RESULTS/multiview/$CAP_ID"
restore; trap - EXIT
[ -d "$CAP" ] || stop "no capture was written"
$REC snap "$EXP" refined --message "$(message)" --capture "$CAP"
[ "$REFINED" = 0 ] || ask "refine_pose did not report success (read its answer above)"

# ---------------------------------------------------------------- 4. seams, reach
say "4. seams and tacks from the refined poses"
call /icp_pose_refiner/welding_points || true
message
$REC snap "$EXP" refined --message "$(message)" --capture "$CAP" >/dev/null

if [ -n "$USE_MARKS" ]; then
  say "5. marks: using $(basename "$USE_MARKS") (no marking now)"
  [ -f "$USE_MARKS" ] || stop "$USE_MARKS not found"
  cp -f "$USE_MARKS" "$EXP/"
  python3 - "$EXP" "$USE_MARKS" <<'PY'
import json, sys
exp, rec = sys.argv[1], sys.argv[2]
man = json.load(open(exp + "/manifest.json")); marks = json.load(open(rec)).get("marks", [])
man["marks"] = {"record": rec, "tacks": len(marks), "contacts": sum(bool(m.get("contact")) for m in marks),
                "seen_late": sum(bool(m.get("seen_late")) for m in marks),
                "stroke_modes": sorted({str(m.get("stroke_mode")) for m in marks}), "hand_sheet": None,
                "note": "made before this run, on the same placement"}
json.dump(man, open(exp + "/manifest.json", "w"), indent=1)
print(f"   {man['marks']['contacts']} contacts of {len(marks)} tacks")
PY
elif [ "$NO_MARKING" = 0 ]; then
  say "5. marking the tacks as dots"
  ros2 node list 2>/dev/null | grep -q "^/tack_marking$" || stop "/tack_marking is not running. The capture is kept in $EXP.
   Start the node in another terminal:
     ros2 run admittance_control tack_marking_node.py --ros-args -p dry_run:=false -p stroke_mode:=dot
   mark by hand (tack_reachability.py, /tack_marking/plan, /tack_marking/all), then:
     cp <the new marks_history record> $EXP/ ; bash $0 --study-only $EXP"
  ros2 param get /tack_marking dry_run 2>/dev/null | grep -qi false || stop "/tack_marking runs with dry_run:=true: restart it with -p dry_run:=false"
  ros2 param set /tack_marking stroke_mode dot >/dev/null || stop "could not set stroke_mode"
  python3 "$PKG/scripts/tack_reachability.py" 2>&1 | tee "$EXP/tack_reachability.txt" | tail -12
  call /tack_marking/plan || { message; stop "the marking plan was refused"; }
  message
  ask "THE ROBOT TOUCHES THE PARTS with the pen at every planned tack, then goes home. Hand at the stop"
  call /tack_marking/all || true
  message
  $REC snap "$EXP" marked --message "$(message)"
  RECORD="$($REC marks "$EXP" | tail -1)"
  python3 "$PKG/scripts/hand_sheet.py" make "$RECORD" || true
  echo
  echo "   The study reads the error across the seam from touches on opposite sides of a part: no ruler needed."
  echo "   Optional hand sheet: ${RECORD%.json}_hand.json   (how: notes/hand_measurement_guide.md)"
  echo "   If you fill it, measure before anything on the table is touched, then:"
  echo "     python3 $PKG/scripts/hand_sheet.py report $RECORD"
  echo "     bash $0 --study-only $EXP"
else
  say "5. no marking (--no-marking): the study will have no truth points"
fi

# ---------------------------------------------------------------- 6-7. the study
study "$EXP"
say "done. Everything of this test is in"
echo "   $EXP"
echo "   and it has its line in $PKG/experiments/index.csv"
