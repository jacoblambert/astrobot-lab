#!/bin/bash
# OmniLRS fork (submodule, branch astrobot/v4-isaac62): commit the capture-only renderer switch
# (OMNILRS_RENDER_SETTINGS in demo_camera.py) and push it. Run before commit_0.2_wrapup.sh, which
# records the new submodule commit in astrobot-lab.
set -euo pipefail
cd "$(dirname "$0")/../../OmniLRS"
[ "$(git rev-parse --abbrev-ref HEAD)" = astrobot/v4-isaac62 ] || { echo "not on astrobot/v4-isaac62" >&2; exit 2; }
git add src/environments_wrappers/ros2/demo_camera.py
git status --short
read -rp "Commit this in the OmniLRS fork -- Enter to commit, Ctrl-C to abort "
git commit -m "demo cameras: OMNILRS_RENDER_SETTINGS applies renderer settings for captures

A JSON object of carb setting -> value, read once when the demo cameras are created. Unset by
default: development runs are unchanged.

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
read -rp "Push astrobot/v4-isaac62 to origin -- Enter to push, Ctrl-C to stop here "
git push origin astrobot/v4-isaac62
