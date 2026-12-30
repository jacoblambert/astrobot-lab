#!/bin/bash
# Release-video capture: one scored explore_radius on the rough world with the rover in the Space
# ROS core image, 1080p cameras, the regolith ground material, and a recorder for the cost map,
# path, sweeps and poses. A demo run: the cameras and the recorder load the machine (about 0.3 of
# real time on an RTX 4070 Laptop), so its verdict is not a behaviour result.
#
#   research/tools/media/capture_hero.sh [seed] [archive dir]
#
# Then, for the video (astrobot-dev cannot see an external disk: run the extraction with the run
# folder mounted, e.g. docker run -v <archive>:/ssd astrobot-dev:latest):
#   research/tools/media/rough_extract.py <run>/demobag <run>/viz
#   VIDEO_GAMMA=1.2 research/tools/media/nav_video.py <run> out.mp4 --speed 8
cd "$(dirname "$0")/../../.." || exit 2
SEED=${1:-411}; ARCHIVE=${2:-}; N=/astrobot_0
BAG=/runs/demo-core-seed$SEED-$(date +%H%M%S)
export OMNILRS_ENVIRONMENT=lunaryard_40m_rough
export OMNILRS_DEMO_CAMS='[{"name":"chase","mode":"chase","chase":[5,1.2,2.6],"lead":2,"hz":10,"size":[1920,1080],"depth_ds":0},{"name":"side","mode":"follow","offset":[0.5,-4.5,1.6],"hz":20,"size":[1920,1080],"depth_ds":0}]'
export OMNILRS_EXTRA_ARGS="environment.terrain_manager.texture_path=/Lunaryard/Looks/LunarRegolith8k"
# The recorder starts when the ground map appears.
( for _ in $(seq 1 240); do
    docker exec astrobot-dev bash -c "source /etc/ros_setup.sh 2>/dev/null; ros2 topic list 2>/dev/null | grep -q $N/groundmap/local" && break
    sleep 5
  done
  docker exec -d astrobot-dev bash -c "source /etc/ros_setup.sh 2>/dev/null; ros2 bag record --storage mcap -o $BAG --use-sim-time $N/groundmap/local $N/groundmap/status $N/lio/registered_sweep $N/lio/odom $N/lio/keyframe_correction $N/cmd_vel_nav $N/follow_path/path $N/localization/status /gt/base_link_pose > $BAG.log 2>&1" ) &
scripts/run_mission.sh "$SEED" explore_radius --eval --core-image | tee "runs/hero-seed$SEED.log"
docker exec astrobot-dev pkill -INT -f "ros2 bag record"; sleep 5
R=$(ls -d runs/*-seed"$SEED"-explore_radius | tail -1)
docker exec astrobot-dev bash -c "mv $BAG /runs/$(basename "$R")/demobag; mv $BAG.log /runs/$(basename "$R")/demobag.log"
mv "runs/hero-seed$SEED.log" "$R/"
echo "run: $R"
if [ -n "$ARCHIVE" ]; then
  rsync -a "$R" "$ARCHIVE/" && docker exec astrobot-dev rm -rf "/runs/$(basename "$R")"
  echo "archived: $ARCHIVE/$(basename "$R")"
fi
