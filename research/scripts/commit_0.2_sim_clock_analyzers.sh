#!/bin/bash
# Commit: the localization supervisor on the ROS clock only, and the static analyzers of the
# core check run from each package's compile database. Run by the maintainer; review
# `git status` first. Nothing is pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git rm -q --cached --ignore-unmatch astrobot-lab/src/astrobot_supervisor/_Autosar_.txt
rm -f astrobot-lab/src/astrobot_supervisor/_Autosar_.txt
git add research/scripts/commit_0.2_sim_clock_analyzers.sh \
  research/docs/implementation/0.2-progress.md \
  scripts/analyze_core.sh scripts/cobra_gate.py scripts/cobra_deviations.txt scripts/check_core.sh \
  astrobot-lab/src/astrobot_supervisor \
  astrobot-lab/src/astrobot_control \
  astrobot-lab/src/astrobot_exploration \
  astrobot-lab/src/astrobot_planning \
  astrobot-lab/src/astrobot_groundmap \
  astrobot-lab/src/astrobot_lio \
  astrobot-lab/src/astrobot_sim_lite
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: localization supervisor on the ROS clock, analyzers on the compile database

- astrobot_supervisor: the health supervisor is stepped on the ROS clock only (decision
  2026-12-30). The wall-clock pause detection, its parameter (clock_pause) and the second
  time input of tick() are gone; motion is held until the clock arrives (waiting_for_clock).
  LOC-05 and LOC-07 reworded; the node test runs the clock during the reset and measures the
  status gaps in ROS time
- scripts/analyze_core.sh (called by check_core.sh full): cppcheck, clang-tidy and Cobra on
  each core package's own sources with its compile database. Through ament_lint_auto they
  reported only what they could not resolve (422 misra-config lines, no compile database).
  All three fail the check. Cobra's basic rule set passes with the deviations recorded in
  scripts/cobra_deviations.txt: four rules written for C are waived (Shadow, Rval, Braces,
  SideEffect) and six findings on range-based for loops are allowed. IKOS is not wired
- Cobra findings fixed: a final else on 14 else-if chains, a default on 7 switches, two
  if-with-initializer conditions rewritten. A Cobra output file committed by mistake in
  Stage 0 (astrobot_supervisor/_Autosar_.txt) is removed
- Findings fixed: configs passed by const reference (CommandMux, MissionPlanner), the status
  publisher in the supervisor's initializer list, an unused field, an integer counter for
  the tracker's turn check. The synthetic trajectory keeps its accumulated sample time (noted)
- Rough world, seed 42, rover in the Space ROS core image with this supervisor: PASS twice
  (coverage 0.77, home 0.16 and 0.18 m, 0 contacts). Both start with two refused look-around
  goals, as this seed did before; a mission-layer item

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
