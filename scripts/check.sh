#!/bin/bash
# Build, test and lint the release packages (inside astrobot-dev). Fails closed: a package whose
# tests did not run, or ran fewer than its recorded minimum, fails the check.
#
#   scripts/check.sh [fast]   build, unit tests (counted), requirement trace, linters
#   scripts/check.sh full     fast + static analysis (cppcheck, clang-tidy, Cobra, IKOS) on the
#                             core C++ packages; a tool that cannot run is a failure
#
# Linters: ament_cpplint, ament_uncrustify (ROS 2 Jazzy configs), ament_copyright,
# ament_xmllint, ament_lint_cmake and Space ROS ament_clang_tidy on C++; ament_flake8 /
# ament_pep257 on the launch files and the scripts (enforced) and on the sim/tooling packages
# (reported only). Moving to the Space ROS ament_lint_auto suite with SARIF output is tracked in
# docs/roadmap-0.2.md (M0).
#
# From the host the script re-runs itself inside the astrobot-dev container.
# NOTE: no `set -u` (ROS setup scripts reference unbound variables).
set -o pipefail
cd "$(dirname "$0")/.." || exit 2
MODE=${1:-fast}
case "$MODE" in fast | full) ;; *) echo "usage: $0 [fast|full]" >&2; exit 2 ;; esac

if [ ! -f /etc/ros_setup.sh ]; then
  exec docker exec astrobot-dev bash -lc "cd /workspace/astrobot-lab && scripts/check.sh $MODE"
fi
REPO=$PWD
CORE_CPP=(astrobot_terrain astrobot_localization astrobot_glim_extensions astrobot_control
  astrobot_exploration)
CORE=(astrobot_interfaces "${CORE_CPP[@]}" astrobot_bringup astrobot_rover)
# 0.2 packages: built and tested here, linted by scripts/check_core.sh (Space ROS suite).
NEW=(astrobot_sim_lite astrobot_testing astrobot_lio astrobot_supervisor astrobot_lidar_driver
  astrobot_groundmap astrobot_planning)
TOOLING=(astrobot_sim astrobot_eval astrobot_ui_backend)
# Minimum number of unit tests that must run per package. Raise a number when tests are added;
# 0 records that a package has none yet.
MIN_TESTS=(astrobot_interfaces:4 astrobot_terrain:16 astrobot_localization:21
  astrobot_glim_extensions:2 astrobot_control:20 astrobot_exploration:14 astrobot_bringup:0 astrobot_rover:0
  astrobot_sim:8 astrobot_eval:12 astrobot_ui_backend:9 astrobot_sim_lite:26
  astrobot_testing:6 astrobot_lio:53
  astrobot_supervisor:19 astrobot_lidar_driver:4 astrobot_groundmap:30 astrobot_planning:9)

# shellcheck disable=SC1091
source /etc/ros_setup.sh >/dev/null 2>&1
cd astrobot-lab || exit 2
colcon build --symlink-install --packages-select "${CORE[@]}" "${NEW[@]}" "${TOOLING[@]}" \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON || exit 1
# shellcheck disable=SC1091
source install/setup.bash

status=0
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT
step() {
  local name=$1; shift
  if "$@" >"$LOG" 2>&1; then
    echo "  ok    $name"
  else
    echo "  FAIL  $name"; sed 's/^/        /' "$LOG" | tail -40; status=1
  fi
}

echo "== unit tests"
for package in "${CORE[@]}" "${NEW[@]}" "${TOOLING[@]}"; do
  rm -rf "build/$package/test_results" "build/$package/pytest.xml" "build/$package/Testing"
done
if ! colcon test --packages-select "${CORE[@]}" "${NEW[@]}" "${TOOLING[@]}" >"$LOG" 2>&1; then
  echo "  FAIL  colcon test"; tail -20 "$LOG" | sed 's/^/        /'; status=1
fi
python3 "$REPO/scripts/check_tests.py" build "${MIN_TESTS[@]}" || status=1
step "scripts" python3 -m pytest -q "$REPO/scripts/test"

echo "== requirements"
python3 "$REPO/scripts/check_requirements.py" || status=1

echo "== C++ lint"
for package in "${CORE_CPP[@]}"; do
  step "$package cpplint" ament_cpplint "src/$package"
  # astrobot_control is formatted to the Space ROS config by check_core.sh; the Jazzy config
  # indents lambda bodies differently, so the two cannot both pass on it.
  [ "$package" = astrobot_control ] || [ "$package" = astrobot_exploration ] ||
    step "$package uncrustify" ament_uncrustify "src/$package"
  step "$package copyright" ament_copyright "src/$package"
  step "$package lint_cmake" ament_lint_cmake "src/$package/CMakeLists.txt"
  step "$package xmllint" ament_xmllint "src/$package"
  step "$package clang-tidy" /opt/ros/spaceros/bin/ament_clang_tidy \
    "$PWD/build/$package/compile_commands.json"
done
step "astrobot_interfaces xmllint" ament_xmllint src/astrobot_interfaces
step "astrobot_bringup xmllint" ament_xmllint src/astrobot_bringup

echo "== Python lint"
step "astrobot_bringup flake8" ament_flake8 src/astrobot_bringup/launch
step "astrobot_bringup pep257" ament_pep257 src/astrobot_bringup/launch
step "astrobot_bringup copyright" ament_copyright src/astrobot_bringup
step "astrobot_rover xmllint" ament_xmllint src/astrobot_rover
step "astrobot_rover flake8" ament_flake8 src/astrobot_rover/launch
step "astrobot_rover pep257" ament_pep257 src/astrobot_rover/launch
step "astrobot_rover copyright" ament_copyright src/astrobot_rover
step "scripts flake8" ament_flake8 "$REPO/scripts"
step "astrobot_interfaces flake8" ament_flake8 src/astrobot_interfaces/test
for package in "${TOOLING[@]}"; do
  count=$(ament_flake8 "src/$package" 2>/dev/null | grep -cE ': [A-Z][0-9]+ ')
  echo "  info  $package flake8: $count findings (not enforced)"
done

if [ "$MODE" = full ]; then
  echo "== static analysis"
  for package in "${CORE_CPP[@]}"; do
    step "$package cppcheck" /opt/ros/spaceros/bin/ament_cppcheck "src/$package"
    step "$package cobra" /opt/ros/spaceros/bin/ament_cobra "src/$package"
    step "$package ikos" /opt/ros/spaceros/bin/ament_ikos "build/$package"
  done
fi

[ "$status" = 0 ] && echo "CHECK PASSED ($MODE)" || echo "CHECK FAILED ($MODE)"
exit $status
