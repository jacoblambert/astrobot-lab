#!/bin/bash
# 0.2 wrap-up: astrobot_launch (former astrobot_rover; astrobot_bringup is gone), a launch per
# package in Python and XML, node configs with their nodes, console and scorer on the core's
# topics, docs for 0.2 and the handover. Run research/scripts/commit_omnilrs_render.sh first if
# the OmniLRS submodule change should be part of this commit.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add -A astrobot-lab/src docs README.md CHANGELOG.md CLAUDE.md docker-compose.yml scripts \
  ui/astrobot-console/BACKEND_CONTRACT.md research/docs research/scripts research/tools
git diff --quiet -- OmniLRS || echo "note: OmniLRS has uncommitted or unrecorded changes (not staged unless committed there)"
git -C OmniLRS diff --quiet && git add OmniLRS
git status --short
read -rp "Commit the 0.2 wrap-up -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: astrobot_launch, a launch per package (py and xml), console on core topics, docs

- astrobot_launch replaces astrobot_rover: rover.launch.py/.xml and config/robot.yaml, core
  packages only. astrobot_bringup is removed: sim_tooling.launch moved to astrobot_sim,
  console.launch to astrobot_ui_backend.
- Node configs live with their nodes: astrobot_lio/config/lio.yaml,
  astrobot_control/config/command_mux.yaml, astrobot_supervisor/config/system_monitor.yaml.
- Every package with a node has launch/<name>.launch.py and .launch.xml; check.sh lints them
  and checks that both frontends parse.
- Console backend, gt_diagnostics and mission_eval read follow_path/path, navigate_to feedback
  and groundmap/status; no nav2_msgs. synthetic_rtk and sim.yaml removed (no consumer).
- Docs: README and docs/ for 0.2 with 0.2 media; the roadmap and the presentation links moved
  to research/docs; research/docs/handover-0.2.md is the record of 0.2.
- research: fixture recorder on the 0.2 launches, capture_hero.sh; used commit scripts removed.
- Packages at version 0.2.0.

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
