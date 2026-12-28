#!/bin/bash
# Switch the OmniLRS submodule to the fork's astrobot/v4-isaac62 branch (upstream v4.0.0 plus our
# port) and commit that with the compose change that makes Isaac Sim 6.2 the default simulator.
# Run by the maintainer, with no simulator running. Nothing is pushed.
#
# The v4 assets (git-lfs) are copied from the second checkout OmniLRS-v4/ when it is still there,
# so nothing is downloaded again. OmniLRS-v4/ itself is left alone: remove it once a run on the
# submodule works (rm -rf OmniLRS-v4; about 15 GB).
set -euo pipefail
cd "$(dirname "$0")/../.."
BRANCH=astrobot/v4-isaac62
if docker ps --format '{{.Names}}' | grep -qx astrobot-sim; then
  echo "astrobot-sim is running: stop it first"; exit 1
fi
[ -z "$(git -C OmniLRS status --porcelain --untracked-files=no)" ] \
  || { echo "OmniLRS has uncommitted changes: stop"; exit 1; }
if [ -d OmniLRS-v4/.git/lfs/objects ]; then
  mkdir -p .git/modules/OmniLRS/lfs/objects
  cp -rn OmniLRS-v4/.git/lfs/objects/. .git/modules/OmniLRS/lfs/objects/
fi
git -C OmniLRS fetch origin "$BRANCH"
git -C OmniLRS switch -c "$BRANCH" --track "origin/$BRANCH" 2>/dev/null || git -C OmniLRS switch "$BRANCH"
git -C OmniLRS merge --ff-only "origin/$BRANCH"
git -C OmniLRS lfs pull origin
git config -f .gitmodules submodule.OmniLRS.branch "$BRANCH"
git add .gitmodules OmniLRS docker-compose.yml docker/build_omnilrs_base.sh docker/run_omnilrs.sh \
  docker/sim62.Dockerfile scripts/run_mission.sh research/tools/record_fixture_bag.sh CLAUDE.md \
  research/tools/rough_drive.py research/docs/implementation/0.2-progress.md \
  research/scripts/switch_omnilrs_v4.sh
git rm -q --cached --ignore-unmatch docker-compose.sim62.yml
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: OmniLRS submodule on v4.0.0 / Isaac Sim 6.2, the default simulator

- OmniLRS submodule: branch astrobot/v4-isaac62 of the fork (upstream v4.0.0 plus our port)
- docker-compose.yml: astrobot-sim runs isaac-sim-omnilrs:6.2 with the settings of the former
  docker-compose.sim62.yml override (removed); ASTROBOT_OMNILRS_DIR mounts another checkout
- docker/build_omnilrs_base.sh builds docker/sim62.Dockerfile
- The Isaac Sim 5.1 set-up of release 0.1 stays on the fork's astrobot/phase4-resource-layer
  branch; GLIM (slam:=glim) has not been run on 6.2
- research/tools/rough_drive.py: rising height bands, passes under the middle of the body,
  wedge detection

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
