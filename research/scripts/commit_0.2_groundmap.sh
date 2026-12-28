#!/bin/bash
# Commit the ground map (scan accumulation and ground estimate, first half of M4). Run by the
# maintainer after commit_0.2_sim62_rtx.sh; review `git status` first. Nothing is pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_groundmap.sh \
  research/docs/implementation/0.2-progress.md \
  scripts/check.sh scripts/check_core.sh \
  astrobot-lab/src/astrobot_groundmap \
  astrobot-lab/src/astrobot_interfaces/msg/GroundGrid.msg \
  astrobot-lab/src/astrobot_interfaces/msg/GroundMapStatus.msg \
  astrobot-lab/src/astrobot_interfaces/CMakeLists.txt \
  astrobot-lab/src/astrobot_interfaces/test \
  astrobot-lab/src/astrobot_bringup/launch/mission.launch.py \
  astrobot-lab/src/astrobot_bringup/package.xml \
  research/tools/terrain_score.py research/tools/layered_terrain.py \
  research/tools/groundmap_from_bag.py research/tools/rock_score.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: astrobot_groundmap, scan accumulation and ground estimate on the new SLAM

- astrobot_groundmap (core image, GMP-01..16): registered sweeps folded into elevation patches
  anchored to keyframes (no point stored, fixed memory ceiling); a keyframe correction moves the
  patches and rewrites no cell; maps composed on demand in the map or the odometry frame; ground
  estimate (plane under what stands on it), relief, slope, roughness
- relief is the mean of a cell's returns plus twice their spread, capped by the highest return,
  so it does not grow with dwell time under range noise; a 0.05 m obstacle threshold leaves
  open ground clean on the recorded drives (test_obstacles, GMP-16)
- groundmap node: lio/registered_sweep and lio/keyframe_correction in; groundmap/local (rover
  window, odometry frame), groundmap/tiles (map frame, budget per tick), groundmap/status
- astrobot_interfaces: GroundGrid, GroundMapStatus
- mission.launch.py groundmap:=true runs it beside the 0.1 terrain (slam:=lio); off by default
- research/tools: terrain_score.py (thickness, height error, coverage for every method),
  groundmap_from_bag.py, rock_score.py (false obstacles and rocks found per threshold),
  groundmap_replay

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
