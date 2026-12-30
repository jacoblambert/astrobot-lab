#!/bin/bash
# Record a SLAM fixture bag: one mission (or a scripted drive) in the simulator on the 0.2 rover
# launch, with the raw LiDAR and IMU, ground truth and the estimator's pose recorded for replay
# through lio_replay and groundmap_replay (bag_to_fixture.py converts the bag).
# This is a capture run, not a behaviour run: the recorder adds load and its verdict is not used.
#
# Usage: research/tools/record_fixture_bag.sh <seed> <seconds> [mission]
# Output: runs/fixture-seed<seed>-<stamp>/ (bag/, mission.log, sim/)
set -o pipefail
cd "$(dirname "$0")/../.." || exit 2
SEED="${1:?usage: $0 <seed> <seconds> [mission]}"
DURATION="${2:?usage: $0 <seed> <seconds> [mission]}"
MISSION="${3:-explore_radius}"
# ASTROBOT_COMPOSE_OVERRIDE=<file> adds a compose override file.
COMPOSE=(docker compose -f docker-compose.yml ${ASTROBOT_COMPOSE_OVERRIDE:+-f "$ASTROBOT_COMPOSE_OVERRIDE"})
SIM=astrobot-sim
DEV=astrobot-dev
WS=/workspace/astrobot-lab
SRC="source /etc/ros_setup.sh >/dev/null 2>&1 && source $WS/astrobot-lab/install/setup.bash && cd $WS"
TOPICS="/astrobot_0/lidar_selected/points /astrobot_0/imu_physics /gt/base_link_pose /clock"
TOPICS="$TOPICS /astrobot_0/slam/pose_corrected /astrobot_0/cmd_vel"
TOPICS="$TOPICS /astrobot_0/localization/status"
TOPICS="$TOPICS /astrobot_0/imu_physics/clock /astrobot_0/imu /astrobot_0/odom"

if [ "$(docker inspect $SIM --format '{{.State.Running}}' 2>/dev/null)" = true ]; then
  echo "Simulator already running; refusing to replace an active world." >&2; exit 2
fi
OUT=runs/fixture-seed$SEED-$(date +%Y%m%d-%H%M%S)
mkdir -p "$OUT"
echo "Fixture: $OUT"

teardown() {
  trap - EXIT INT TERM
  echo "[fixture] stopping the recorder and the mission, then the simulator (stop + rm)"
  docker exec $DEV pkill -INT -f "[r]os2 bag record .*$OUT" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[r]ough_drive.py" >/dev/null 2>&1
  docker exec $DEV pkill -INT -f "[r]os2 launch astrobot_" >/dev/null 2>&1
  sleep 10
  "${COMPOSE[@]}" stop $SIM >/dev/null 2>&1; "${COMPOSE[@]}" rm -f $SIM >/dev/null 2>&1
}
trap teardown EXIT
trap 'teardown; exit 130' INT TERM

OMNILRS_ENVIRONMENT_SEED=$SEED OMNILRS_CAMERA_ENABLED=false OMNILRS_RUN_DIR=/$OUT/sim \
  "${COMPOSE[@]}" up -d --no-deps $SIM >/dev/null 2>&1 || { echo "ABORT: sim up failed" >&2; exit 2; }
for _ in $(seq 1 90); do
  # grep -c reads to the end: with -q the early exit breaks the pipe and pipefail hides the match.
  [ "$(docker logs $SIM 2>&1 | grep -c "SELECTED_NAV tile")" -gt 0 ] && break
  docker ps --format '{{.Names}}' | grep -qx $SIM || { echo "ABORT: sim exited during boot" >&2; exit 2; }
  [ "$(docker logs $SIM 2>&1 | grep -cE "SELECTED_NAV FAILED|Traceback")" -gt 0 ] && { echo "ABORT: sim stream failed" >&2; exit 2; }
  sleep 5
done
[ -f "$OUT/sim/clearance_tile.npz" ] || { echo "ABORT: no sim scene in $OUT/sim" >&2; exit 2; }

# The recorder first, so the standstill before the mission starts is in the bag.
# shellcheck disable=SC2086
docker exec -d $DEV bash -c "$SRC && ros2 bag record --storage mcap --storage-preset-profile zstd_fast -o $OUT/bag $TOPICS ${FIXTURE_EXTRA_TOPICS:-} > $OUT/record.log 2>&1"
sleep 8
docker exec -d $DEV bash -c "$SRC && ros2 launch astrobot_sim sim_tooling.launch.py > $OUT/tooling.log 2>&1"
docker exec -d $DEV bash -c "$SRC && ros2 launch astrobot_launch rover.launch.py mission:=$MISSION lidar:=${FIXTURE_LIDAR:-${OMNILRS_NAV_LIDAR:-physx}} ${FIXTURE_LAUNCH_ARGS:-} > $OUT/mission.log 2>&1"
# FIXTURE_DRIVER: a command run in the dev container once the stack is up (e.g. a scripted drive
# with start_mission:=false); "@OUT@" is replaced by the run folder.
if [ -n "${FIXTURE_DRIVER:-}" ]; then
  sleep "${FIXTURE_DRIVER_DELAY:-45}"
  docker exec -d $DEV bash -c "$SRC && ${FIXTURE_DRIVER//@OUT@/$OUT} > $OUT/driver.log 2>&1"
fi
echo "[fixture] recording $DURATION s of $MISSION on seed $SEED"
# Ends at the duration, or 20 s after a scripted drive reports that it is done.
END=$((SECONDS + DURATION))
while [ $SECONDS -lt $END ]; do
  grep -q '"event": "done"' "$OUT/driver.log" 2>/dev/null && { sleep 20; break; }
  sleep 5
done
teardown
du -sh "$OUT/bag" 2>/dev/null
