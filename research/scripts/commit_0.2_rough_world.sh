#!/bin/bash
# Commit the rough-world test of SLAM and ground map, and the small-rock relief fix. Run by the
# maintainer after commit_0.2_groundmap.sh; review `git status` first. Nothing is pushed.
# The simulator side (OmniLRS-v4/: lunaryard_40m_rough.yaml, camera_view.py, demo cameras) lives
# in that checkout and is not part of this commit.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_rough_world.sh \
  research/docs/implementation/0.2-progress.md \
  astrobot-lab/src/astrobot_groundmap/include/astrobot_groundmap/ground_estimate.hpp \
  astrobot-lab/src/astrobot_groundmap/src/ground_estimate.cpp \
  astrobot-lab/src/astrobot_groundmap/tools/groundmap_replay.cpp \
  astrobot-lab/src/astrobot_lio/include/astrobot_lio/estimator.hpp \
  astrobot-lab/src/astrobot_lio/include/astrobot_lio/odometry.hpp \
  astrobot-lab/src/astrobot_lio/src/estimator.cpp \
  astrobot-lab/src/astrobot_lio/src/lio_node.cpp \
  astrobot-lab/src/astrobot_lio/src/odometry.cpp \
  docker-compose.sim62.yml \
  astrobot-lab/src/astrobot_groundmap/requirements.yml \
  astrobot-lab/src/astrobot_groundmap/test/test_ground_estimate.cpp \
  astrobot-lab/src/astrobot_interfaces/msg/GroundGrid.msg \
  astrobot-lab/src/astrobot_bringup/config/lio.yaml \
  scripts/check.sh scripts/check_core.sh \
  research/scripts/commit_omnilrs_v4.sh \
  research/tools/record_fixture_bag.sh research/tools/rock_score.py \
  research/tools/rough_drive.py research/tools/rough_report.py \
  research/tools/media/rough_extract.py research/tools/media/rough_video.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: rough-world test of SLAM and ground map, relief measured from the ground plane

- astrobot_groundmap: relief is measured from the fitted ground plane, not from the cell's own
  ground (relief_from_plane, default on): a low flat-topped rock was taken as ground at its own
  height and read near zero. On the rough drive at a 0.04 m threshold, rocks of 5-8 cm found
  go from 17 to 48 of 53, 8-12 cm from 52 to 54 of 56, no open-ground cell flagged
  (GMP-17, test ALowRockLyingThinOnThePlaneKeepsItsRelief)
- astrobot_lio: optional denser sweep for the ground map (sweep_downsample, sweep_range; off by
  default, the 0.10 m sweep gave the same rock table)
- groundmap_replay: environment overrides for sweep density, ground radii and relief reference
- docker-compose.sim62.yml: OMNILRS_ENVIRONMENT and demo camera passthrough
- research/tools: rough_drive.py (ground-truth steered tour that puts a wheel on small rocks),
  rough_report.py (tilt, rock crossings, SLAM error), record_fixture_bag.sh (driver hook, boot
  wait fix), rock_score.py (finer height bins), media/rough_extract.py and rough_video.py
  (four-view video with rocks ringed caught / missed and false-alarm cells)

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
