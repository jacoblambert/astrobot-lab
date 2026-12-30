#!/bin/bash
# Build, test and lint the Space ROS clean packages in the core image (docker/core.Dockerfile),
# which holds the Space ROS underlay and no ROS 2 apt packages. A package joins CLEAN when it
# builds on Space ROS alone, and LINTED when it also passes the Space ROS ament_lint_auto suite.
#
#   scripts/check_core.sh [fast]   build, unit tests (counted), copyright/cpplint/uncrustify/
#                                  xmllint/lint_cmake, SARIF collected
#   scripts/check_core.sh full     fast + the full SLAM ladder + scripts/analyze_core.sh
#                                  (cppcheck, clang-tidy, Cobra; IKOS is not wired yet)
#
# From the host the script runs itself in a fresh astrobot-core container (built on demand). It
# uses its own build tree (astrobot-lab/build-core), separate from the dev container's.
set -o pipefail
cd "$(dirname "$0")/.." || exit 2
MODE=${1:-fast}
case "$MODE" in fast | full) ;; *) echo "usage: $0 [fast|full]" >&2; exit 2 ;; esac

if [ ! -d /opt/ros/spaceros ] || [ -d /opt/ros/jazzy ]; then
  docker image inspect astrobot-core:latest >/dev/null 2>&1 ||
    docker build -q -f docker/core.Dockerfile -t astrobot-core:latest docker || exit 2
  exec docker run --rm -v "$PWD:/workspace/astrobot-lab" astrobot-core:latest \
    scripts/check_core.sh "$MODE"
fi
REPO=$PWD
# package:minimum number of unit tests. Lint tests are counted apart.
CLEAN=(astrobot_interfaces:4 astrobot_control:20 astrobot_sim_lite:26
  astrobot_testing:6 astrobot_lio:53
  astrobot_supervisor:19 astrobot_lidar_driver:4 astrobot_groundmap:30 astrobot_planning:9
  astrobot_exploration:14 astrobot_launch:0)
LINTED=(astrobot_interfaces astrobot_sim_lite astrobot_testing astrobot_lio
  astrobot_supervisor astrobot_lidar_driver astrobot_groundmap astrobot_planning
  astrobot_control astrobot_exploration)

status=0
if dpkg-query -W -f '${Package}\n' | grep -E '^ros-' |
  grep -vxE 'ros-build-essential|ros-dev-tools'; then
  echo "  FAIL  ROS 2 apt packages present in the core image"; status=1
fi
names=("${CLEAN[@]%%:*}")
cd astrobot-lab || exit 2
# Linters left out of the suite. flake8 and pep257: the Space ROS ament_lint fork (0.11.2) does
# not run against the flake8 7 / pydocstyle 6.3 of its own base image; Python is linted by
# scripts/check.sh instead.
EXCLUDE="ament_cmake_flake8;ament_cmake_pep257"
# The analyzers are run by scripts/analyze_core.sh (full mode), each on the package's compile
# database: through ament_lint_auto they miss it and report only what they could not resolve.
EXCLUDE="$EXCLUDE;ament_cmake_cppcheck;ament_cmake_clang_tidy;ament_cmake_cobra;ament_cmake_ikos"
# The full SLAM test ladder (minutes) runs in full mode only.
LADDER=OFF
[ "$MODE" = full ] && LADDER=ON
base=(--build-base build-core --install-base install-core)
colcon --log-base log-core build "${base[@]}" --packages-select "${names[@]}" \
  --cmake-args --no-warn-unused-cli -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DASTROBOT_SPACEROS_LINT=ON -DASTROBOT_LADDER_FULL=$LADDER \
  "-DAMENT_LINT_AUTO_EXCLUDE=$EXCLUDE" || exit 1

echo "== unit tests and lint ($MODE)"
for package in "${names[@]}"; do
  rm -rf "build-core/$package/test_results" "build-core/$package/Testing"
done
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT
if ! colcon --log-base log-core test "${base[@]}" --packages-select "${names[@]}" >"$LOG" 2>&1
then
  echo "  FAIL  colcon test"; tail -20 "$LOG" | sed 's/^/        /'; status=1
fi
# Lint results are xunit files too: add the suites each linted package must have produced.
expected=()
for item in "${CLEAN[@]}"; do
  package=${item%%:*}; minimum=${item##*:}
  for linted in "${LINTED[@]}"; do
    [ "$linted" = "$package" ] && minimum=$((minimum + 1))
  done
  expected+=("$package:$minimum")
done
python3 "$REPO/scripts/check_tests.py" build-core "${expected[@]}" || status=1
colcon test-result --test-result-base build-core 2>&1 | tail -15 | grep -vE '^Summary' |
  sed 's/^/        /'

if [ "$MODE" = full ]; then
  echo "== static analysis (cppcheck, clang-tidy, Cobra)"
  "$REPO/scripts/analyze_core.sh" "${LINTED[@]}" || status=1
fi

echo "== SARIF"
mkdir -p build-core/sarif
for package in "${LINTED[@]}"; do
  count=0
  for file in "build-core/$package"/test_results/"$package"/*.sarif; do
    [ -f "$file" ] || continue
    cp "$file" "build-core/sarif/$package.$(basename "$file")"; count=$((count + 1))
  done
  if [ "$count" = 0 ]; then echo "  FAIL  $package: no SARIF report"; status=1
  else echo "  ok    $package ($count reports in build-core/sarif)"; fi
done

[ "$status" = 0 ] && echo "CORE CHECK PASSED ($MODE)" || echo "CORE CHECK FAILED ($MODE)"
exit $status
