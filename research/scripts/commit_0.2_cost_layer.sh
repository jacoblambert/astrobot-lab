#!/bin/bash
# Commit the cost layer of the ground map, the measured crossing limits and the temporary Nav2
# bridge. Run by the maintainer after switch_omnilrs_v4.sh; review `git status` first. Nothing
# is pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_cost_layer.sh \
  research/docs/implementation/0.2-progress.md \
  astrobot-lab/src/astrobot_groundmap/CMakeLists.txt \
  astrobot-lab/src/astrobot_groundmap/requirements.yml \
  astrobot-lab/src/astrobot_groundmap/include/astrobot_groundmap/cost.hpp \
  astrobot-lab/src/astrobot_groundmap/src/cost.cpp \
  astrobot-lab/src/astrobot_groundmap/src/ground_map_node.cpp \
  astrobot-lab/src/astrobot_groundmap/test/test_cost.cpp \
  astrobot-lab/src/astrobot_groundmap/test/test_ground_map_node.cpp \
  astrobot-lab/src/astrobot_groundmap/tools/groundmap_replay.cpp \
  astrobot-lab/src/astrobot_interfaces/msg/GroundGrid.msg \
  astrobot-lab/src/astrobot_interfaces/test/contract.json \
  astrobot-lab/src/astrobot_lio/CMakeLists.txt \
  astrobot-lab/src/astrobot_localization/src/lio_adapter_node.cpp \
  astrobot-lab/src/astrobot_bringup/launch/mission.launch.py \
  astrobot-lab/src/astrobot_sim/package.xml astrobot-lab/src/astrobot_sim/setup.py \
  astrobot-lab/src/astrobot_sim/astrobot_sim/groundmap_nav2_adapter.py \
  astrobot-lab/src/astrobot_sim/test/test_groundmap_nav2_adapter.py \
  scripts/check.sh scripts/check_core.sh scripts/run_mission.sh \
  research/tools/rough_drive.py research/tools/cost_score.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: cost layer on the ground map, crossing limits, temporary Nav2 bridge

- astrobot_groundmap: CostEstimator (GMP-18..21, test_cost): cost 0..90, 100 lethal, 255
  unknown and a reason per cell, a function of the ground estimate alone (nothing kept,
  nothing inflated). Relief free under 0.05 m and lethal from 0.07 m (the 0.132 m the body
  cleared minus five sigma of the map's rock-height error, 1.2 cm), slope free under 10 and
  lethal from 15 degrees, drops lethal from 0.10 m on both sides (their own threshold),
  unknown beside a step or drop lethal
- GroundGrid: cost and reason layers with their constants; the node fills them for the local
  window and the tiles (cost_* parameters)
- Crossing limits measured on the rough world (three scripted drives): the body clears
  0.132 m and high-centres at 0.145 m; a wheel climbs to about 0.18-0.20 m
- rough_drive.py: rising height bands, passes under the middle of the body, keeps clear of the
  other rocks of the test range, wedge detection
- Cost on the recordings (cost_score.py, groundmap_replay writes slope, cost, reason): no
  lethal open cell within 4 m of the path; on the rough world every rock of 0.08 m and more
  passed within 4 m is lethal (30 of 30 at 0.08-0.13 m, 76 of 76 above)
- mission.launch.py terrain:=groundmap: Nav2 and the exploration read the ground map's cost
  through astrobot_sim/groundmap_nav2_adapter (temporary; mosaic, 0.1 taper for Nav2, free
  where the body stood); lio_adapter reset_terrain:=false without the 0.1 terrain. Seed 42
  explore_radius on Isaac Sim 6.2 (at the first thresholds, 0.10 m and 5 degrees): PASS,
  coverage 0.81, home 0.46 m, 0 contacts
- run_mission.sh: boot wait no longer runs to its 450 s limit
- astrobot_lio: 7,200 s limit for test_ladder_l3 (its loops take about 30 min before the soak)

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
