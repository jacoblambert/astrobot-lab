#!/bin/bash
# Commit the removal of the 0.1 stack (stage D of the 0.2 plan): Nav2, GLIM, the 0.1 terrain and
# the bridge leave the tree; the rover launch is the only one. Run AFTER
# research/scripts/commit_0.2_sim_clock_analyzers.sh. Run by the maintainer; review `git status`
# first. Nothing is pushed. The glim and glim_ros2 submodules are removed here (git rm).
set -euo pipefail
cd "$(dirname "$0")/../.."
git rm -q -r --ignore-unmatch astrobot-lab/src/glim astrobot-lab/src/glim_ros2
git add -A research/scripts/commit_0.2_remove_old_stack.sh \
  research/docs/implementation/0.2-progress.md \
  README.md CLAUDE.md CHANGELOG.md docs/architecture.md docs/running.md docs/extending.md \
  docker-compose.yml docker/dev.Dockerfile docker/dev_entrypoint.sh docker/run_omnilrs.sh \
  scripts/run_mission.sh scripts/check.sh scripts/check_core.sh \
  astrobot-lab/src/astrobot_terrain astrobot-lab/src/astrobot_glim_extensions \
  astrobot-lab/src/astrobot_localization astrobot-lab/src/astrobot_bringup \
  astrobot-lab/src/astrobot_rover astrobot-lab/src/astrobot_sim \
  astrobot-lab/src/astrobot_groundmap/requirements.yml \
  astrobot-lab/src/astrobot_ui_backend/astrobot_ui_backend/ui_backend.py \
  research/tools/media/rough_video.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: remove the 0.1 stack (Nav2, GLIM, 0.1 terrain); the rover launch is the only one

- Removed: astrobot_terrain, astrobot_glim_extensions, the glim and glim_ros2 submodules,
  mission.launch.py, the Nav2 and GLIM configuration and behaviour trees, core_nav_bridge.py,
  the GLIM-era supervisor in astrobot_localization
- astrobot_localization keeps lio_adapter and map_to_odom_tf, astrobot_bringup the
  sim_tooling and console launches: simulation tooling beside the rover (what the scorer and
  the console read)
- The rover's configuration (robot, lio, command_mux, system_monitor) lives in astrobot_rover
- scripts/run_mission.sh always launches astrobot_rover (--rover is accepted and ignored;
  --core-image runs it from the Space ROS core image)
- docker/dev.Dockerfile: no CUDA, GTSAM, gtsam_points, GLIM or Nav2 stack; nav2_msgs stays
  for the scorer
- The 0.1 terrain's audit entries (TER-*) move to astrobot_groundmap/requirements.yml, still
  to be closed against the ground map
- README, architecture, running, extending, CHANGELOG and CLAUDE.md describe the 0.2 stack

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
