#!/bin/bash
# Commit the Isaac Sim 6.2 set-up and the RTX LiDAR driver. Run by the maintainer after
# commit_0.2_stage0.sh; review `git status` first. Nothing is pushed. The simulator port itself
# lives in OmniLRS-v4/ (upstream v4.0.0 plus uncommitted edits): commit it in that checkout and
# swap the submodule separately.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_sim62_rtx.sh \
  research/docs/implementation/0.2-progress.md \
  docker-compose.sim62.yml docker/sim62.Dockerfile docker/run_omnilrs.sh \
  scripts/run_mission.sh scripts/check.sh scripts/check_core.sh \
  astrobot-lab/src/astrobot_lidar_driver astrobot-lab/src/astrobot_lio \
  astrobot-lab/src/astrobot_supervisor astrobot-lab/src/astrobot_bringup \
  research/tools/archive_runs.sh research/tools/record_fixture_bag.sh \
  research/tools/bag_to_fixture.py research/tools/rtx_lidar_check.py \
  research/tools/align_fixture_imu.py research/tools/error_sources.py \
  research/tools/imu_against_truth.py research/tools/lidar_timing.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: Isaac Sim 6.2 set-up, rtx_lidar_driver, closure limit that follows sensor noise

- docker/sim62.Dockerfile, docker-compose.sim62.yml: OmniLRS v4 on Isaac Sim 6.2
  (ASTROBOT_COMPOSE_OVERRIDE=docker-compose.sim62.yml); the 5.1 set-up stays the default
- astrobot_lidar_driver: rtx_lidar_driver turns Isaac's raw RTX scan into the navigation sweep and
  chunk topics (crop box, range limits, sensor clock to /clock); core image, LDR-01..04
- mission.launch.py lidar:=physx|rtx|physx_rtx_shadow; run_mission.sh passes OMNILRS_NAV_LIDAR
- astrobot_lio: the registration reports the thickness of the target's surfaces and the closure
  fit limit is taken relative to it (LIO-044); lio_replay closure log and overrides
- astrobot_supervisor: a wait begun before /clock arrives counts from the clock's first value
- research/tools: run archiving to the data disk, RTX LiDAR checks, IMU and LiDAR timing tools

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
