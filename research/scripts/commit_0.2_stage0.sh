#!/bin/bash
# Commit the 0.2 Stage 0 work (audit, roadmap, foundation). Run by the maintainer from the dev
# branch; review `git status` first. Nothing is pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add docs/roadmap-0.2.md research/docs/reviews/2026-12-26-audit-0.1.md \
  research/docs/implementation/0.2-progress.md \
  research/docs/implementation/requirements-unassigned.yml \
  research/scripts/commit_0.2_stage0.sh \
  .gitignore docker/core.Dockerfile \
  scripts/check.sh scripts/check_core.sh scripts/check_tests.py scripts/check_requirements.py \
  scripts/requirements.yml scripts/test \
  astrobot-lab/src/astrobot_interfaces astrobot-lab/src/astrobot_sim_lite \
  astrobot-lab/src/astrobot_testing astrobot-lab/src/astrobot_control \
  astrobot-lab/src/astrobot_lio astrobot-lab/src/astrobot_supervisor \
  astrobot-lab/src/astrobot_localization astrobot-lab/src/astrobot_bringup \
  research/tools/record_fixture_bag.sh research/tools/bag_to_fixture.py \
  research/tools/score_replay.py \
  astrobot-lab/src/*/requirements.yml
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: audit ledger, roadmap, core image, fail-closed checks, synthetic world, LIO front end

- docs/roadmap-0.2.md: SLAM first (LiDAR-inertial, pose graph, landmarks), no absolute fixes
- audit of 0.1 with a bug ledger; one requirements.yml per package, traced to tests
- scripts/check.sh fails closed; scripts/check_core.sh builds, tests and lints on Space ROS alone
- docker/core.Dockerfile: pinned Space ROS release, no ROS 2 apt packages
- astrobot_interfaces: RegisteredSweep, KeyframeCorrection, LandmarkObservation, LioStatus
- astrobot_sim_lite: synthetic worlds, trajectories, IMU and ray-cast LiDAR with ground truth
- astrobot_testing: node test harness; first node test (command mux)
- astrobot_lio: LiDAR-inertial front end (IESKF, voxel map, gravity state, degeneracy), ladder L0-L2
- astrobot_lio back end: pose graph, submap registration, rock landmarks, mapper (loop closure,
  odometry restart, cloud reuse), estimator (health, restart, keyframe reports), ladder L3
- astrobot_supervisor: localization supervisor on the estimator's own health (no fixes), hosting
  the estimator in its process; LocalizationStatus gains a recovery request and an error estimate
- astrobot_lio: back end on its own thread (a closure attempt took 0.2-0.4 s per sweep on OmniLRS
  data), lio_replay; research/tools: fixture recording, conversion and scoring (ladder L4)
- mission.launch.py slam:=lio: astrobot_lio under the 0.1 terrain and Nav2 through a temporary
  adapter (astrobot_localization lio_adapter); the default (glim) is unchanged

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
