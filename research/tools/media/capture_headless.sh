#!/bin/bash
# Headless demo capture for the launch videos (never a test run). One mission with:
#   - headless render cameras (OmniLRS demo_camera.py): frames + camera and rover poses at sim-time rates
#   - the Ops console (headless Chrome screenshots, wall clock; sync.jsonl maps wall to sim time)
#   - demo_recorder.py (rover camera, costmap, points, events) and the GT-recording evaluator
# No GUI window and no screen grab. Missions use the DEMO PROFILE (research/config/demo/) unless MISSION_PARAMS is set.
#
# Usage: research/tools/media/capture_headless.sh <seed> <explore_radius|sample_return|teleop_click> <tag>
# Environment:
#   CAMS            OMNILRS_DEMO_CAMS JSON (default: follow 10 Hz + overview 2 Hz)
#   MISSION_PARAMS  mission parameter file inside the repo (default research/config/demo/<mission>.yaml; "release" = release file)
#   CENTERS         OMNILRS_RESOURCE_CENTERS "x,y,sigma,amp;..." (world frame)
#   GOALS           teleop_click route, map-frame "x,y x,y ..." (sent by demo_goals.py)
#   EVAL_DUR        evaluator duration, sim-s (default per mission)
#   CONSOLE=0       skip the Ops console capture
# Outputs: runs/<stamp>-seed<seed>-<mission>-demo/ (eval.json, record/, sim/, result.json, command.txt)
#          runs/media/<tag>/ cams/<name>/NNNNNN.jpg + frames.jsonl, console/, sync.jsonl, recorder/
set -o pipefail
cd "$(dirname "$0")/../../.." || exit 2
SEED="${1:?seed}"; MISSION="${2:?mission}"; TAG="${3:?tag}"
case "$MISSION" in
  explore_radius) EVAL_DUR="${EVAL_DUR:-2600}"; MODE=explore_radius ;;
  sample_return) EVAL_DUR="${EVAL_DUR:-1500}"; MODE=sample_return ;;
  teleop_click) EVAL_DUR="${EVAL_DUR:-900}"; MODE="" ;;
  *) echo "mission must be explore_radius, sample_return or teleop_click" >&2; exit 2 ;;
esac
[ -n "${CENTERS:-}" ] && export OMNILRS_RESOURCE_CENTERS="$CENTERS"
DEFAULT_CAMS='[{"name":"follow","mode":"follow","offset":[-4.5,-5.5,3.2],"hz":10,"depth_ds":2},{"name":"overview","mode":"static","eye":[31,3,17],"target":[19,17,0],"hz":2,"depth_ds":2}]'
export OMNILRS_DEMO_CAMS="${CAMS:-$DEFAULT_CAMS}"
COMPOSE=(docker compose -f docker-compose.yml -f research/docker/docker-compose.capture-headless.yml)
SIM=astrobot-sim; DEV=astrobot-dev; WS=/workspace/astrobot-lab
SRC="source /etc/ros_setup.sh >/dev/null 2>&1 && source $WS/astrobot-lab/install/setup.bash && cd $WS"
if [ "$(docker inspect $SIM --format '{{.State.Running}}' 2>/dev/null)" = true ]; then
  echo "Simulator already running" >&2; exit 2
fi
RUN=runs/$(date +%Y%m%d-%H%M%S)-seed$SEED-$MISSION-demo; MEDIA=runs/media/$TAG
mkdir -p "$RUN" "$MEDIA/console"
export OMNILRS_DEMO_CAMS_DIR=/$MEDIA/cams
echo "Run: $RUN  media: $MEDIA"
LAUNCH="mission:=$MISSION"
if [ "$MISSION" != teleop_click ]; then
  P="${MISSION_PARAMS:-research/config/demo/$MISSION.yaml}"
  [ "$P" != release ] && LAUNCH="$LAUNCH mission_params:=$WS/$P"
fi
PIDS=()
teardown() {
  trap - EXIT INT TERM
  echo "[capture] teardown"
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  docker exec $DEV pkill -INT -f "[d]emo_goals.py" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[d]emo_recorder.py" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[m]ission_eval" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[r]os2 launch astrobot_bringup" >/dev/null 2>&1
  sleep 10
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  "${COMPOSE[@]}" stop $SIM >/dev/null 2>&1; "${COMPOSE[@]}" rm -f $SIM >/dev/null 2>&1
  echo "[capture] done"
}
trap teardown EXIT
trap 'teardown; exit 130' INT TERM

OMNILRS_ENVIRONMENT_SEED=$SEED OMNILRS_CAMERA_ENABLED=true OMNILRS_RUN_DIR=/$RUN/sim \
  "${COMPOSE[@]}" up -d --no-deps $SIM >/dev/null 2>&1 || { echo "ABORT: sim up failed" >&2; exit 2; }
for _ in $(seq 1 120); do
  docker logs $SIM 2>&1 | grep -q "SELECTED_NAV tile" && break
  docker ps --format '{{.Names}}' | grep -qx $SIM || { echo "ABORT: sim exited during boot" >&2; exit 2; }
  docker logs $SIM 2>&1 | grep -qE "SELECTED_NAV FAILED|Traceback" && { echo "ABORT: sim stream failed" >&2; exit 2; }
  sleep 5
done
[ -f "$RUN/sim/clearance_tile.npz" ] || { echo "ABORT: no sim scene" >&2; exit 2; }
docker logs $SIM 2>&1 | grep "DEMO_CAM\|resource layer" | sed 's/^/[sim] /'
if [ "${CONSOLE:-1}" = 1 ]; then
  docker exec -d $DEV bash -c "$SRC && ros2 launch astrobot_bringup console.launch.py gt_scene_path:=/$RUN/sim/natural_scene.json > /$RUN/console.log 2>&1"
  (cd ui/astrobot-console && exec npx vite --host 127.0.0.1 > "../../$MEDIA/vite.log" 2>&1) &
  PIDS+=($!)
fi
docker exec -d $DEV bash -c "$SRC && python3 research/tools/media/demo_recorder.py --out /$MEDIA/recorder --points-every 3 > /$MEDIA/recorder.log 2>&1"
docker exec -d $DEV bash -c "$SRC && ros2 run astrobot_eval mission_eval ${MODE:+--mission-mode $MODE} --duration $EVAL_DUR \
  --home-from-gt-start --output /$RUN/eval.json --record-dir /$RUN/record > /$RUN/eval_stdout.log 2>&1; touch /$RUN/eval.done"
sleep 15
if [ "${CONSOLE:-1}" = 1 ]; then
  node research/tools/media/console_capture.mjs "$MEDIA/console" "http://127.0.0.1:5173/?view=follow" 1000 &
  PIDS+=($!)
  ( while true; do
      s=$(curl -s --max-time 1 "http://127.0.0.1:8080/api/state?include_maps=false" | python3 -c \
        "import json,sys;j=json.load(sys.stdin);m=j.get('mission') or {};print(json.dumps(dict(simTime=j.get('simTime'),state=m.get('state'),loc=(j.get('localization') or {}).get('state'))))" 2>/dev/null)
      [ -n "$s" ] && echo "{\"wall\": $(date +%s.%N), \"s\": $s}" >> "$MEDIA/sync.jsonl"
      sleep 1
    done ) &
  PIDS+=($!)
fi
CMD="ros2 launch astrobot_bringup mission.launch.py $LAUNCH"
{ echo "$CMD"; echo "seed=$SEED centers=${OMNILRS_RESOURCE_CENTERS:-} goals=${GOALS:-} wall=$(date +%s.%N)"; echo "cams=$OMNILRS_DEMO_CAMS"; } > "$RUN/command.txt"
cp "$RUN/command.txt" "$MEDIA/command.txt"
echo "[mission $MISSION seed$SEED] launch: $CMD"
docker exec -d $DEV bash -c "$SRC && $CMD > /$RUN/mission.log 2>&1"
if [ "$MISSION" = teleop_click ]; then
  docker exec -d $DEV bash -c "$SRC && python3 research/tools/media/demo_goals.py $GOALS --start-delay 45 > /$MEDIA/goals.log 2>&1; touch /$RUN/route.done"
  until [ -f "$RUN/route.done" ] || [ -f "$RUN/eval.done" ]; do sleep 20; done
  sleep 15
  docker exec $DEV pkill -INT -f "[m]ission_eval" >/dev/null 2>&1
  for _ in $(seq 1 12); do [ -f "$RUN/eval.done" ] && break; sleep 5; done
else
  until [ -f "$RUN/eval.done" ]; do sleep 20; done
  sleep 20   # hold the final state
fi
docker exec $DEV bash -c "$SRC && ros2 run astrobot_eval score_contacts /$RUN/record/gt_base.tum --scene /$RUN/sim \
  --output /$RUN/contacts.json > /dev/null"
python3 - "$RUN" "$MISSION" "$SEED" <<'PYEOF'
import json, sys
from pathlib import Path
run, mission, seed = Path(sys.argv[1]), sys.argv[2], int(sys.argv[3])
verdict = (json.loads((run / "eval.json").read_text()).get("verdict") or {}) if (run / "eval.json").exists() else {}
contacts = json.loads((run / "contacts.json").read_text()) if (run / "contacts.json").exists() else {}
ok = contacts.get("contacts_by_height", {}).get("ge_0.10", 1) == 0
result = dict(mission=mission, seed=seed, demo_capture=True, demo_profile=True, verdict=verdict, contacts=contacts,
              passed=(bool(verdict.get("pass")) or mission == "teleop_click") and ok)
(run / "result.json").write_text(json.dumps(result, indent=2))
print(f"===== DEMO {mission} seed={seed}: {'PASS' if result['passed'] else 'FAIL'} reasons={verdict.get('reasons')} "
      f"contacts={contacts.get('contacts_by_height')} =====")
PYEOF
python3 research/tools/media/run_quality.py "$RUN"
