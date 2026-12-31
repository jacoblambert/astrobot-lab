#!/bin/bash
# Static analysis of the rover's own C++ in the Space ROS core image: cppcheck, clang-tidy and
# Cobra, each given the package's compile database (build-core/<package>), so that every
# finding is about our sources and not about a header the tool could not resolve. Called by
# scripts/check_core.sh full, after its build; reports go to build-core/analysis.
#
#   scripts/analyze_core.sh <package> ...
#
# cppcheck: warning, performance and portability checks. clang-tidy: the Space ROS
# ament_clang_tidy configuration, without the struct padding check (field order follows meaning
# in the configuration structs). Cobra: the basic rule set, one
# source file at a time as ament_cobra runs it. All three fail the check on a finding in our
# sources; Cobra's recorded deviations are in scripts/cobra_deviations.txt. The sources analysed are the package's src/ and include/; tests are
# left out (gtest macros).
set -o pipefail
[ -d /opt/ros/spaceros ] || { echo "run through scripts/check_core.sh full" >&2; exit 2; }
# shellcheck disable=SC1091
source /opt/ros/spaceros/setup.bash
cd "$(dirname "$0")/../astrobot-lab" || exit 2
WS=$PWD
OUT=$WS/build-core/analysis
mkdir -p "$OUT"
TIDY_CONFIG=$(python3 -c \
  "import ament_clang_tidy, os; print(os.path.dirname(ament_clang_tidy.__file__))"
)/configuration/.clang-tidy
DEVIATIONS=$(cd "$(dirname "$0")" && pwd)/cobra_deviations.txt
SCRIPTS=$(cd "$(dirname "$0")" && pwd)
status=0
report() {  # report <label> <log>: ok when the log is empty
  if [ -s "$2" ]; then
    echo "  FAIL  $1 ($(wc -l <"$2") lines in ${2#"$WS"/})"; head -12 "$2" | sed 's/^/        /'
    status=1
  else echo "  ok    $1"; fi
}
for package in "$@"; do
  db=$WS/build-core/$package/compile_commands.json
  mapfile -t sources < <(python3 - "$db" "$WS/src/$package/src/" <<'PY'
import json
import sys
seen = set()
for entry in json.load(open(sys.argv[1])):
    if entry['file'].startswith(sys.argv[2]) and entry['file'] not in seen:
        seen.add(entry['file'])
        print(entry['file'])
PY
  )
  if [ "${#sources[@]}" = 0 ]; then echo "  none  $package (no C++ sources)"; continue; fi

  log=$OUT/$package.cppcheck.txt
  cppcheck --project="$db" --enable=warning,performance,portability --inline-suppr -q \
    --suppress='*:/opt/*' --suppress='*:*/install-core/*' --suppress='*:*/test/*' \
    '-DPLUGINLIB_EXPORT_CLASS(a,b)=' \
    --suppress='*:*/build-core/*' --cppcheck-build-dir="$(mktemp -d)" 2>&1 |
    grep -v '^$' >"$log"
  report "$package cppcheck" "$log"

  log=$OUT/$package.clang_tidy.txt
  : >"$log"
  for file in "${sources[@]}"; do
    clang-tidy -p "$WS/build-core/$package" --config-file="$TIDY_CONFIG" --quiet \
      --checks=-clang-analyzer-optin.performance.Padding \
      --header-filter="$WS/src/$package/.*" "$file" 2>/dev/null |
      grep -E "^$WS/src/.*(warning|error):" >>"$log"
  done
  sort -u -o "$log" "$log"
  report "$package clang-tidy" "$log"

  log=$OUT/$package.cobra.txt
  : >"$log"
  for file in "${sources[@]}"; do
    (cd "$(mktemp -d)" && ament_cobra --ruleset basic --compile_cmds "$db" "$file" 2>&1) |
      python3 "$SCRIPTS/cobra_gate.py" "$DEVIATIONS" "${file#"$WS"/src/}" >>"$log"
  done
  report "$package cobra" "$log"
done
exit $status
