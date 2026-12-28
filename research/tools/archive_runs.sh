#!/bin/bash
# Move finished run folders from runs/ (home disk) to the data disk, keeping runs/ empty between runs.
# Fixtures go to fixtures/, everything else to runs/. A folder is removed from runs/ only after its copy
# has the same size. Run folders are root-owned (written by the containers), so removal goes through
# astrobot-dev. Usage: research/tools/archive_runs.sh [destination root]
set -u
cd "$(dirname "$0")/../.." || exit 2
DEST="${1:-${ASTROBOT_DATA_DIR:-/media/jacoblambert/6c8aadd0-9332-4357-aea4-437b6aadef261/astrobot-lab}}"
[ -d "$DEST" ] || { echo "no data disk at $DEST" >&2; exit 2; }
if [ "$(docker inspect astrobot-sim --format '{{.State.Running}}' 2>/dev/null)" = true ]; then
  echo "simulator running: not moving run folders" >&2; exit 2
fi
mkdir -p "$DEST/runs" "$DEST/fixtures"
for d in runs/*/; do
  [ -d "$d" ] || continue
  [ -L "${d%/}" ] && continue  # already a link to the data disk
  [ "$(basename "$d")" = media ] && continue  # holds links to the data disk only
  name=$(basename "$d")
  case "$name" in fixture-*) target="$DEST/fixtures/$name" ;; *) target="$DEST/runs/$name" ;; esac
  mkdir -p "$target"
  cp -a "$d." "$target/" 2>/dev/null || cp -r "$d." "$target/" || { echo "copy failed: $name" >&2; continue; }
  if [ "$(du -sb "$d" | cut -f1)" = "$(du -sb "$target" | cut -f1)" ]; then
    docker exec astrobot-dev rm -rf "/workspace/astrobot-lab/runs/$name" && echo "moved $name"
  else
    echo "size differs, kept: $name" >&2
  fi
done
df -h . "$DEST" | tail -2
