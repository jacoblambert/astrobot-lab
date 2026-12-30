#!/bin/bash
# Commit the stage C wrap-up and the first part of stage D: the topic supervisor, the mission
# node on the core's own topics, the core-only launch (astrobot_rover) and the rover running
# from the Space ROS core image. Run by the maintainer; review `git status` first. Nothing is
# pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_rover.sh \
  research/docs/implementation/0.2-progress.md \
  astrobot-lab/src/astrobot_rover \
  astrobot-lab/src/astrobot_supervisor \
  astrobot-lab/src/astrobot_exploration \
  astrobot-lab/src/astrobot_control \
  astrobot-lab/src/astrobot_planning/src/planner_node.cpp \
  astrobot-lab/src/astrobot_planning/test/test_navigate.cpp \
  astrobot-lab/src/astrobot_lio/src/lio_node.cpp \
  astrobot-lab/src/astrobot_bringup/config/command_mux.yaml \
  astrobot-lab/src/astrobot_bringup/config/system_monitor.yaml \
  astrobot-lab/src/astrobot_bringup/launch/mission.launch.py \
  astrobot-lab/src/astrobot_bringup/launch/sim_tooling.launch.py \
  docker-compose.yml scripts/check.sh scripts/check_core.sh scripts/run_mission.sh
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: topic supervisor, mission on the core's topics, core-only launch on Space ROS

- SUP-03/04: system_monitor in astrobot_supervisor, a general topic and node supervisor on
  the ROS clock (ok / slow / silent / never heard; nodes missing from the graph). It reports
  on system/health and in the log; nothing subscribes to it. config/system_monitor.yaml lists
  the key topics of the stack
- Clocks: mux and planner timers and the mission node's health freshness run on the ROS clock
  (they were on the wall clock). The localization supervisor's tick stays on the wall clock:
  its status must keep coming while the estimator is rebuilt (LOC-07)
- EXP-18: a return home that ends away from home is retried up to three times by way of a
  place the rover stood on its way out; node tests with a scripted navigator
- EXP-19: the mission reads groundmap/tiles itself (map_source:=ground_tiles) and waits for
  the first tile; EXP-20: it takes its pose from lio/odom and the keyframe corrections
  (pose_source:=odometry) and takes none before the first correction
- astrobot_lio keeps its keyframe corrections for late joiners (transient local); planner,
  tracker and mission ask for them, so a node started after the estimator knows map <- odom
- PLN-05: a start inside a rock's clearance band is planned out keeping the clearance it has
  (the cell-by-cell rule had no way out of 1-3 % of such places; rough seed 411 failed its
  return on it). CTL-19: the tracker creeps back the way it came when its padded footprint
  touches a lethal cell and nothing else is admissible
- astrobot_rover (new): rover.launch.py starts only core nodes (estimator and supervisor,
  ground map, planner, tracker, mux, system monitor, mission); no Nav2, GLIM, 0.1 terrain or
  Python. astrobot_bringup sim_tooling.launch.py holds what the scorer and console read
- docker-compose: astrobot-rover (profile rover) runs the rover from the Space ROS core
  image; scripts/run_mission.sh --rover [--core-image]
- astrobot_control and astrobot_exploration join the Space ROS lint suite of check_core.sh
  (include order, header guards, formatter); check_core.sh builds and tests astrobot_exploration
  and astrobot_rover
- Rough world (lunaryard_40m_rough), explore_radius, 0 contacts each: seed 7 PASS (0.75,
  0.77 m) on mission.launch.py; seed 42 PASS (0.77, 0.18 m) on rover.launch.py in the dev
  image; seed 411 PASS (0.77, 0.11 m, 35/35 goals) with the rover in the Space ROS core image

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
