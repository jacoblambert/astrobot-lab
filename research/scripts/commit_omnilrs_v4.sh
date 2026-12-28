#!/bin/bash
# Put the Isaac Sim 6.2 port of our simulator changes into the OmniLRS fork, as a new branch on
# upstream v4.0.0. Run by the maintainer. Works in the second checkout OmniLRS-v4/ (a clone of
# upstream at the v4.0.0 tag with the port as uncommitted edits); the OmniLRS submodule and this
# repository are not touched. Two prompts: one before the commit, one before the push.
#
# The push sends upstream's v4 history to the fork and, through git-lfs, the assets of v4 the
# fork does not hold yet (the local LFS store is 6.3 GB; how much is uploaded depends on what the
# fork already has).
set -euo pipefail
cd "$(dirname "$0")/../../OmniLRS-v4"
BRANCH=astrobot/v4-isaac62
FORK=git@github.com:Open-Space-Systems/OmniLRS.git

[ "$(git describe --tags --exact-match 2>/dev/null)" = "v4.0.0" ] || [ "$(git branch --show-current)" = "$BRANCH" ] \
  || { echo "OmniLRS-v4 is neither at v4.0.0 nor on $BRANCH: stop"; exit 1; }
[ "$(git branch --show-current)" = "$BRANCH" ] || git switch -c "$BRANCH"
git add -A    # __pycache__ and run.log are ignored by the repository's .gitignore
git status --short
read -rp "Commit these files on $BRANCH -- Enter to commit, Ctrl-C to abort "
git commit -m "Astrobot simulator on OmniLRS v4.0.0 / Isaac Sim 6.2

Port of the astrobot/phase4-resource-layer changes onto upstream v4.0.0:
- navigation stream (selected_nav_stream, selected_nav_lidar: PhysX range sensor, 60 Hz chunks
  joined into 10 Hz sweeps with per-chunk stamps), simulation clock, ground-truth pose and map,
  resource map, physics IMU on the 6.2 sensor class
- RTX LiDAR as a second navigation LiDAR (rtx_nav_lidar, rtx_lidar_profile, cfg/sensors:
  32 beams +10..-60 deg, noise levels ideal / nominal / harsh, crop box in the profile), rover
  USD with the housing replaced by a post and a cap outside the beam fan
- cfg/robot/astrobot.yaml, lunaryard_40m with our rock fields (no point instancer, no collider
  walls), lunaryard_40m_rough (rocks from 1 cm up, fixed small-rock seed)
- demo cameras and viewport follow on the 6.2 camera API (camera_view), capture and audit tools
  copied from the 0.1 fork (not adapted to 6.2)

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
git remote get-url fork >/dev/null 2>&1 || git remote add fork "$FORK"
read -rp "Push $BRANCH to $FORK -- Enter to push, Ctrl-C to keep it local "
git push -u fork "$BRANCH"
git log --oneline -1
