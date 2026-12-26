#!/bin/bash
# Demo capture for the launch video (never a gate run): one mission with the Isaac Sim GUI viewport
# (follow camera), the front camera, the Ops console, the GT-scored eval and demo_recorder, all from
# the same run. The mission is started from the CLI exactly as run_mission.sh does.
#
# Usage: research/tools/media/capture_demo.sh <seed> <explore_radius|sample_return> <tag> [--dry]
#   --dry  start the GUI sim only, screenshot the window, tear down (checks the window and camera).
# Outputs: runs/<stamp>-seed<seed>-<mission>-demo/ (as run_mission.sh --eval, plus command.txt)
#          runs/media/<tag>/ isaac.mkv + isaac_geometry.txt, console/<wall ms>.jpg, sync.jsonl
#          (wall time <-> sim time from the console backend), recorder/ (demo_recorder.py).
# Grants the local root user X access for the run (the sim container is root) and revokes it after.
set -o pipefail
cd "$(dirname "$0")/../../.." || exit 2
SEED="${1:?seed}"; MISSION="${2:?mission}"; TAG="${3:?tag}"; DRY=0; [ "${4:-}" = --dry ] && DRY=1
case "$MISSION" in
  explore_radius) EVAL_DUR=2600 ;;
  sample_return) EVAL_DUR=1500; export OMNILRS_RESOURCE_CENTERS="${OMNILRS_RESOURCE_CENTERS:-11.875,12.133,8.0,1.0}" ;;
  *) echo "mission must be explore_radius or sample_return" >&2; exit 2 ;;
esac
COMPOSE=(docker compose -f docker-compose.yml -f research/docker/docker-compose.capture-gui.yml)
SIM=astrobot-sim; DEV=astrobot-dev; WS=/workspace/astrobot-lab
SRC="source /etc/ros_setup.sh >/dev/null 2>&1 && source $WS/astrobot-lab/install/setup.bash && cd $WS"
if [ "$(docker inspect $SIM --format '{{.State.Running}}' 2>/dev/null)" = true ]; then
  echo "Simulator already running" >&2; exit 2
fi
RUN=runs/$(date +%Y%m%d-%H%M%S)-seed$SEED-$MISSION-demo; MEDIA=runs/media/$TAG
mkdir -p "$RUN" "$MEDIA/console"
echo "Run: $RUN  media: $MEDIA"
PIDS=()
teardown() {
  trap - EXIT INT TERM
  echo "[capture] teardown"
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  docker exec $DEV pkill -INT -f "[d]emo_recorder.py" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[m]ission_eval --mission-mode" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[r]os2 launch astrobot_bringup" >/dev/null 2>&1
  sleep 10
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  "${COMPOSE[@]}" stop $SIM >/dev/null 2>&1; "${COMPOSE[@]}" rm -f $SIM >/dev/null 2>&1
  xhost -SI:localuser:root >/dev/null 2>&1
  echo "[capture] done"
}
trap teardown EXIT
trap 'teardown; exit 130' INT TERM

xhost +SI:localuser:root >/dev/null
OMNILRS_ENVIRONMENT_SEED=$SEED OMNILRS_CAMERA_ENABLED=true OMNILRS_RUN_DIR=/$RUN/sim \
  "${COMPOSE[@]}" up -d --no-deps $SIM >/dev/null 2>&1 || { echo "ABORT: sim up failed" >&2; exit 2; }
for _ in $(seq 1 120); do
  docker logs $SIM 2>&1 | grep -q "SELECTED_NAV tile" && break
  docker ps --format '{{.Names}}' | grep -qx $SIM || { echo "ABORT: sim exited during boot" >&2; exit 2; }
  docker logs $SIM 2>&1 | grep -qE "SELECTED_NAV FAILED|Traceback" && { echo "ABORT: sim stream failed" >&2; exit 2; }
  sleep 5
done
[ -f "$RUN/sim/clearance_tile.npz" ] || { echo "ABORT: no sim scene" >&2; exit 2; }
WIN=$(xwininfo -root -tree | grep -i '"Isaac Sim' | head -1 | awk '{print $1}')
[ -n "$WIN" ] || { echo "ABORT: no Isaac Sim window" >&2; exit 2; }
GEO=$(xwininfo -id "$WIN" | awk '/Absolute upper-left X/{x=$4} /Absolute upper-left Y/{y=$4} /Width:/{w=$2} /Height:/{h=$2} END{print w, h, x, y}')
echo "$WIN $GEO" > "$MEDIA/isaac_geometry.txt"; read -r W H X Y <<< "$GEO"; W=$((W/2*2)); H=$((H/2*2))
echo "[capture] Isaac window $WIN ${W}x${H}+${X}+${Y}"
if [ "$DRY" = 1 ]; then
  sleep 60
  ffmpeg -loglevel error -y -f x11grab -video_size ${W}x${H} -i ":1+$X,$Y" -frames:v 1 "$MEDIA/dry_isaac.png"
  echo "[capture] dry screenshot $MEDIA/dry_isaac.png"; exit 0
fi
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 10 -video_size ${W}x${H} -i ":1+$X,$Y" \
  -c:v libx264 -preset veryfast -crf 24 -pix_fmt yuv420p "$MEDIA/isaac.mkv" < /dev/null &
PIDS+=($!)
docker exec -d $DEV bash -c "$SRC && ros2 launch astrobot_bringup console.launch.py gt_scene_path:=/$RUN/sim/natural_scene.json > /$RUN/console.log 2>&1"
(cd ui/astrobot-console && exec npx vite --host 127.0.0.1 > "../../$MEDIA/vite.log" 2>&1) &
PIDS+=($!)
docker exec -d $DEV bash -c "$SRC && python3 research/tools/media/demo_recorder.py --out /$MEDIA/recorder --points-every 3 > /$MEDIA/recorder.log 2>&1"
echo "[mission $MISSION seed$SEED] GT-scored eval -> $RUN/eval.json"
docker exec -d $DEV bash -c "$SRC && ros2 run astrobot_eval mission_eval --mission-mode $MISSION --duration $EVAL_DUR \
  --home-from-gt-start --output /$RUN/eval.json --record-dir /$RUN/record > /$RUN/eval_stdout.log 2>&1; touch /$RUN/eval.done"
sleep 15
node research/tools/media/console_capture.mjs "$MEDIA/console" "http://127.0.0.1:5173/?view=follow" 1000 &
PIDS+=($!)
( while true; do
    s=$(curl -s --max-time 1 "http://127.0.0.1:8080/api/state?include_maps=false" | python3 -c \
      "import json,sys;j=json.load(sys.stdin);m=j.get('mission') or {};print(json.dumps(dict(simTime=j.get('simTime'),state=m.get('state'),loc=(j.get('localization') or {}).get('state'))))" 2>/dev/null)
    [ -n "$s" ] && echo "{\"wall\": $(date +%s.%N), \"s\": $s}" >> "$MEDIA/sync.jsonl"
    sleep 1
  done ) &
PIDS+=($!)
CMD="ros2 launch astrobot_bringup mission.launch.py mission:=$MISSION"
echo "scripts/run_mission.sh $SEED $MISSION --eval --console --camera  (as launched: $CMD; wall $(date +%s.%N))" > "$RUN/command.txt"
echo "[mission $MISSION seed$SEED] launch"
docker exec -d $DEV bash -c "$SRC && $CMD > /$RUN/mission.log 2>&1"
until [ -f "$RUN/eval.done" ]; do sleep 20; done
sleep 20   # hold the final state on screen
docker exec $DEV bash -c "$SRC && ros2 run astrobot_eval score_contacts /$RUN/record/gt_base.tum --scene /$RUN/sim \
  --output /$RUN/contacts.json > /dev/null"
python3 - "$RUN" "$MISSION" "$SEED" <<'PYEOF'
import json, sys
from pathlib import Path
run, mission, seed = Path(sys.argv[1]), sys.argv[2], int(sys.argv[3])
verdict = (json.loads((run / "eval.json").read_text()).get("verdict") or {}) if (run / "eval.json").exists() else {}
contacts = json.loads((run / "contacts.json").read_text()) if (run / "contacts.json").exists() else {}
result = dict(mission=mission, seed=seed, demo_capture=True, verdict=verdict, contacts=contacts,
              passed=bool(verdict.get("pass")) and contacts.get("contacts_by_height", {}).get("ge_0.10", 1) == 0)
(run / "result.json").write_text(json.dumps(result, indent=2))
print(f"===== DEMO {mission} seed={seed}: {'PASS' if result['passed'] else 'FAIL'} reasons={verdict.get('reasons')} "
      f"contacts={contacts.get('contacts_by_height')} =====")
PYEOF
