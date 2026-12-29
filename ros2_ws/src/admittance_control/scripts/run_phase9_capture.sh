#!/usr/bin/env bash
# Phase 9, the real test set: record the configurations one after the other.
#
#   In a sourced ROS shell, with the perception launch running:
#
#     bash src/admittance_control/scripts/run_phase9_capture.sh
#     bash src/admittance_control/scripts/run_phase9_capture.sh --config T_saddle__S60__rest    # only this one
#     bash src/admittance_control/scripts/run_phase9_capture.sh --list                           # what is recorded
#
#   For each configuration the script
#     1. says WHICH joint, stratum, parts and fit-up it wants next (config/phase9_configurations.json)
#     2. waits while you place the parts and register and SAVE each part (the gestures); Enter starts it
#     3. takes the views: 5 planned + 5 random (0.35-0.50 m), THE ROBOT MOVES; the poses are refined
#        from the 5 planned views, the 5 random ones are only recorded
#     4. has the perception node compute the seams and the tacks at the refined poses (its
#        welding_points service; nothing is asked of you, nothing is measured by hand)
#     5. writes the configuration's folder: <out>/<joint>/<stratum>/<id>/
#        (scripts/phase9_record.py says what is in it)
#     6. asks whether the saved parts are forgotten (new parts next) or kept (only the fit-up changes:
#        then nothing has to be registered again, the next refinement starts from these poses)
#
#   The list has two groups: the profile configurations first, the plate ones last. --group plates
#   offers the plate ones only.
#
#   Options:
#     --config ID     record this configuration only
#     --group NAME    only the configurations of this group: profiles | plates
#     --planned N     planned views (default 5; the planner stops earlier when a view adds nothing)
#     --random N      random views on top (default 5)
#     --out DIR       the test set's folder (default weld_generator/out/real_set)
#     --configs FILE  another configuration list
#     --list          list the configurations and stop
set -uo pipefail

PKG="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
RESULTS="${PHASE9_RESULTS:-$PKG/scripts/foundationpose_results}"   # where the node saves (its save_dir)
PLANNED=5; RANDOM_VIEWS=5; OUT=""; CONFIGS=""; ONE=""; LIST=0; GROUP=""

while [ $# -gt 0 ]; do
  case "$1" in
    --config) ONE="$2"; shift 2;;
    --group) GROUP="$2"; shift 2;;
    --planned) PLANNED="$2"; shift 2;;
    --random) RANDOM_VIEWS="$2"; shift 2;;
    --out) OUT="$(readlink -f "$2")"; shift 2;;
    --configs) CONFIGS="$(readlink -f "$2")"; shift 2;;
    --list) LIST=1; shift;;
    -h|--help) sed -n '2,34p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0;;
    *) echo "unknown option $1"; exit 2;;
  esac
done

REC=(python3 "$PKG/scripts/phase9_record.py")
[ -n "$CONFIGS" ] && REC+=(--configs "$CONFIGS")
[ -n "$OUT" ] && REC+=(--out "$OUT")
[ -n "$GROUP" ] && REC+=(--group "$GROUP")

say()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
stop() { printf '\n\033[1mSTOPPED: %s\033[0m\n' "$*"; exit 1; }
LAST=""
call() {            # call <service>: the answer in $LAST; true when success=True
  LAST="$(ros2 service call "$1" std_srvs/srv/Trigger 2>&1)"
  grep -q "success=True" <<<"$LAST"
}
message() { sed -n "s/.*message=['\"]\(.*\)['\"])$/\1/p" <<<"$LAST" | sed 's/\\n/\n/g'; }
getp() { ros2 param get /icp_pose_refiner "$1" 2>/dev/null | sed -n 's/.*\(value is\|values are\): //p' | tail -1; }

if [ "$LIST" = 1 ]; then "${REC[@]}" list; exit $?; fi

command -v ros2 >/dev/null || stop "ros2 is not on the PATH: source ROS and install/setup.bash first"
ros2 node list 2>/dev/null | grep -q "^/icp_pose_refiner$" || stop "/icp_pose_refiner is not running (the perception launch)"
OLD_VIEWS="$(getp mv_n_views)"; OLD_RANDOM="$(getp mv_n_random_views)"; OLD_REFINE="$(getp mv_refine_views)"
ros2 param get /icp_pose_refiner mv_hold_parts >/dev/null 2>&1 \
  || stop "the ICP node has no mv_hold_parts (added 2026-12-14): restart the perception launch"
OLD_HOLD="$(getp mv_hold_parts)"
OLD_STAND="$(getp mv_stand_on_plate)"
[ -n "$OLD_STAND" ] || stop "the ICP node has no mv_stand_on_plate (added 2026-12-29, with the table under the base): restart the perception launch"
[ -n "$OLD_REFINE" ] || stop "the ICP node has no mv_refine_views (added 2026-12-14): restart the perception launch"
[ -n "$(getp mv_random_distance_range_m)" ] || stop "the ICP node has no mv_random_distance_range_m (added 2026-12-14): restart the perception launch"
# the node reads the INSTALLED models folder; a part that is not in it is silently replaced by the start model
MODELS="$(getp model_dir)"; START="$(getp model_path)"
[ -n "$MODELS" ] || [ -z "$START" ] || MODELS="$(dirname "$START")"
if [ -d "$MODELS" ]; then
  ABSENT="$("${REC[@]}" models | while read -r m; do [ -e "$MODELS/$m" ] || printf '%s ' "$m"; done)"
  [ -z "$ABSENT" ] || stop "the cell's models folder ($MODELS) does not have: $ABSENT
   Build (colcon build --packages-select admittance_control --symlink-install), then restart the perception launch."
  # the modules refine_pose and welding_points load for flat plates: added 2026-12-29, installed by a build only
  for m in plate_outline plate_joints; do
    ls "$MODELS"/../../../lib/python*/site-packages/admittance_control/$m.py >/dev/null 2>&1 \
      || stop "the module $m.py is not installed: refine_pose would fail after taking its views.
   Build (colcon build --packages-select admittance_control --symlink-install), then restart the perception launch."
  done
fi
ros2 param get /icp_pose_refiner mv_dry_run 2>/dev/null | grep -qi true \
  && stop "the ICP node runs with mv_dry_run:=true: it would plan the views and not move. Set it to false first."

restore() {
  ros2 param set /icp_pose_refiner mv_n_views "${OLD_VIEWS:-5}" >/dev/null 2>&1
  ros2 param set /icp_pose_refiner mv_n_random_views "${OLD_RANDOM:-0}" >/dev/null 2>&1
  ros2 param set /icp_pose_refiner mv_refine_views "${OLD_REFINE:-all}" >/dev/null 2>&1
  ros2 param set /icp_pose_refiner mv_hold_parts "'${OLD_HOLD}'" >/dev/null 2>&1
  ros2 param set /icp_pose_refiner mv_stand_on_plate "${OLD_STAND:-false}" >/dev/null 2>&1
  echo "   the node's view settings are back to ${OLD_VIEWS:-5} planned + ${OLD_RANDOM:-0} random, refined from '${OLD_REFINE:-all}'"
}
trap restore EXIT

SKIPPED=""
while true; do
  # ---------------------------------------------------------------- 1. which one
  ID="$ONE"
  [ -n "$ID" ] || ID="$("${REC[@]}" next --skip "$SKIPPED")"
  if [ -z "$ID" ]; then say "every configuration of the list is recorded (or skipped)"; "${REC[@]}" list | tail -1; break; fi
  say "NEXT CONFIGURATION"
  "${REC[@]}" show "$ID" || stop "no such configuration"
  echo
  echo "   Place the parts, touching (no gap is set by hand). Register and SAVE each part (the gestures), unless they are"
  echo "   still saved from the configuration before. Enter then takes the views: THE ROBOT MOVES to about"
  echo "   $((PLANNED + RANDOM_VIEWS)) camera poses around the parts."
  read -r -p "   Enter = ready, THE ROBOT MOVES | s = skip this one | an id = record that one instead | q = quit: " ans || { echo; echo "   end of input: stopping"; exit 0; }
  case "$ans" in
    q|Q) break;;
    s|S) SKIPPED="$SKIPPED,$ID"; [ -n "$ONE" ] && break; continue;;
    "") ;;
    *) "${REC[@]}" show "$ans" >/dev/null 2>&1 || { echo "   no configuration '$ans'"; continue; }
       ID="$ans"; "${REC[@]}" show "$ID";;
  esac
  if ! "${REC[@]}" check "$ID" --results "$RESULTS"; then
    echo "   The cell's saved parts are not this configuration's. Save exactly its parts (reset the environment"
    echo "   first if others are saved:  ros2 service call /icp_pose_refiner/reset_environment std_srvs/srv/Trigger)."
    continue
  fi

  # ---------------------------------------------------------------- 3. the views
  say "the views: $PLANNED planned + $RANDOM_VIEWS random, refined from the planned ones"
  ros2 param set /icp_pose_refiner mv_n_views "$PLANNED" >/dev/null || stop "could not set mv_n_views"
  ros2 param set /icp_pose_refiner mv_n_random_views "$RANDOM_VIEWS" >/dev/null || stop "could not set mv_n_random_views"
  ros2 param set /icp_pose_refiner mv_refine_views planned >/dev/null || stop "could not set mv_refine_views"
  ros2 param set /icp_pose_refiner mv_stand_on_plate true >/dev/null || stop "could not set mv_stand_on_plate"   # every configuration: the parts touch
  HOLD="$("${REC[@]}" hold "$ID")"
  ros2 param set /icp_pose_refiner mv_hold_parts "'${HOLD}'" >/dev/null || stop "could not set mv_hold_parts"
  [ -z "$HOLD" ] || echo "   held at its saved pose: $HOLD"
  BEFORE="$(ls "$RESULTS/multiview" 2>/dev/null | tail -1)"
  call /icp_pose_refiner/refine_pose; REFINED=$?
  message
  CAP_ID="$(ls "$RESULTS/multiview" 2>/dev/null | tail -1)"
  if [ -z "$CAP_ID" ] || [ "$CAP_ID" = "$BEFORE" ]; then
    echo "   No new capture was written (read the answer above): nothing is recorded for $ID."
    [ -n "$ONE" ] && break
    continue
  fi
  CAP="$RESULTS/multiview/$CAP_ID"
  if [ "$REFINED" != 0 ]; then
    read -r -p "   refine_pose did not report success. Enter = record it anyway (marked as not refined) | r = do not record: " ans || { echo; echo "   end of input: stopping"; exit 0; }
    if [ "$ans" = r ] || [ "$ans" = R ]; then [ -n "$ONE" ] && break; continue; fi
  fi

  # ---------------------------------------------------------------- 4. seams and tacks
  say "seams and tacks at the refined poses"
  call /icp_pose_refiner/welding_points || true
  message

  # ---------------------------------------------------------------- 5. the record
  say "the record"
  if "${REC[@]}" add "$ID" --capture "$CAP" --results "$RESULTS"; then
    "${REC[@]}" list | tail -1
  else
    echo "   NOT RECORDED (the message above says why). The capture is kept: $CAP"
    echo "   When fixed:  ${REC[*]} add $ID --capture $CAP"
  fi
  [ -n "$ONE" ] && break

  # ---------------------------------------------------------------- 6. what stays saved
  echo
  echo "   Next. If the SAME parts stay and only their placement changes, keep them saved: nothing is registered"
  echo "   again and the next refinement starts from these poses."
  read -r -p "   Enter = forget the saved parts (new parts next) | k = keep them | q = quit: " ans || { echo; echo "   end of input: stopping"; exit 0; }
  case "$ans" in
    q|Q) break;;
    k|K) echo "   kept";;
    *) call /icp_pose_refiner/reset_environment || echo "   reset_environment did not report success:"; message;;
  esac
done
say "done"
"${REC[@]}" list | tail -1
