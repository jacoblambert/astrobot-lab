#!/bin/bash
# Release-film capture (0.2): one run on the rough world with the rover in the Space ROS core image,
# a 1080p chase camera with depth, the regolith ground material, and a recorder for everything the
# film draws (ground map, sweeps, odometry, corrections, path, mission events, truth). Demo runs
# load the machine (cameras + recorder): their verdict is not a behaviour result.
#
#   research/tools/media/capture_film.sh <hero|explore> [seed] [archive dir]
#
#   hero     teleop_click with the fixed route ROUTE (map frame "x,y ...", sent by demo_goals.py)
#   explore  explore_radius as released, scored (--eval)
#   QUALITY=final (1080p, 15 Hz, depth) | probe (960x540, 5 Hz, depth): probe for quick tests
#   SUN="elevation azimuth intensity" overrides the sun (capture only), unset = the world's own
#
# Afterwards (astrobot-dev cannot see an external disk: mount the archive in a docker run):
#   rough_extract.py <run>/demobag <run>/viz --points 4000 --sweep-stride 1 --grid-period 0.25
#   film/film.py <edit.json> out.mp4
cd "$(dirname "$0")/../../.." || exit 2
KIND=${1:?usage: $0 <hero|explore> [seed] [archive dir]}
SEED=${2:-411}; ARCHIVE=${3:-}; N=/astrobot_0
QUALITY=${QUALITY:-final}
ROUTE=${ROUTE:-"7,2.75 6.5,10 -2.75,8.75 -7.25,1.5 -4.5,-6 0.25,-0.25"}
case "$KIND" in
  hero) MISSION=teleop_click; EXTRA=() ;;
  explore) MISSION=explore_radius; EXTRA=(--eval) ;;
  *) echo "kind must be hero or explore" >&2; exit 2 ;;
esac
if [ "$QUALITY" = final ]; then SIZE="[1920,1080]"; HZ=15; else SIZE="[960,540]"; HZ=5; fi
export OMNILRS_ENVIRONMENT=lunaryard_40m_rough
export OMNILRS_DEMO_CAMS='[{"name":"chase","mode":"chase","chase":[5.6,1.6,3.3],"lead":2.4,"yaw_smooth":0.005,"hz":'$HZ',"size":'$SIZE',"depth_ds":2}]'
EXTRA_ARGS="environment.terrain_manager.texture_path=/Lunaryard/Looks/LunarRegolith8k"
if [ -n "${SUN:-}" ]; then
  read -r ELEV AZ INT <<< "$SUN"
  EXTRA_ARGS="$EXTRA_ARGS environment.sun_settings.elevation=$ELEV environment.sun_settings.azimuth=$AZ environment.sun_settings.intensity=$INT"
fi
export OMNILRS_EXTRA_ARGS="$EXTRA_ARGS"
TAG=film-$KIND-seed$SEED-$(date +%H%M%S)
BAG=/runs/$TAG-bag
TOPICS="$N/groundmap/local $N/groundmap/status $N/lio/registered_sweep $N/lio/odom $N/lio/keyframe_correction \
$N/lio/status $N/cmd_vel_nav $N/follow_path/path $N/localization/status $N/exploration/events $N/exploration/status \
$N/system/health /gt/base_link_pose"
wait_map() {
  for _ in $(seq 1 240); do
    docker exec astrobot-dev bash -c "source /etc/ros_setup.sh 2>/dev/null; ros2 topic list 2>/dev/null | grep -q $N/groundmap/local" && return 0
    sleep 5
  done
  return 1
}
record() {
  docker exec -d astrobot-dev bash -c "source /etc/ros_setup.sh 2>/dev/null; ros2 bag record --storage mcap -o $BAG --use-sim-time $TOPICS > $BAG.log 2>&1"
}
LOG=runs/$TAG.log
if [ "$KIND" = explore ]; then
  ( wait_map && record ) &
  scripts/run_mission.sh "$SEED" "$MISSION" "${EXTRA[@]}" --core-image | tee "$LOG"
else
  scripts/run_mission.sh "$SEED" "$MISSION" --core-image > "$LOG" 2>&1 &
  RM=$!
  wait_map || { echo "no ground map" >&2; kill -TERM $RM; wait $RM; exit 1; }
  record
  # The route starts after the map has a first tile; demo_goals waits --start-delay sim-s.
  docker exec astrobot-dev bash -c "source /etc/ros_setup.sh >/dev/null 2>&1 && source /workspace/astrobot-lab/astrobot-lab/install/setup.bash && \
    cd /workspace/astrobot-lab && timeout 2400 python3 research/tools/media/demo_goals.py --start-delay 12 --timeout 240 -- $ROUTE" 2>&1 | tee runs/$TAG-goals.log
  sleep 8
  kill -TERM $RM; wait $RM
fi
docker exec astrobot-dev pkill -INT -f "ros2 bag record"; sleep 6
R=$(ls -d runs/*-seed"$SEED"-"$MISSION" | tail -1)
docker exec astrobot-dev bash -c "mv $BAG /runs/$(basename "$R")/demobag; mv $BAG.log /runs/$(basename "$R")/demobag.log"
mv "$LOG" "$R/capture.log"; [ -f "runs/$TAG-goals.log" ] && mv "runs/$TAG-goals.log" "$R/goals.log"
echo "cams=$OMNILRS_DEMO_CAMS extra=$OMNILRS_EXTRA_ARGS route=$ROUTE" > "$R/film_capture.txt"
echo "run: $R"
if [ -n "$ARCHIVE" ]; then
  rsync -a "$R" "$ARCHIVE/" && docker exec astrobot-dev rm -rf "/runs/$(basename "$R")"
  echo "archived: $ARCHIVE/$(basename "$R")"
fi
