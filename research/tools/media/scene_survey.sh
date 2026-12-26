#!/bin/bash
# Boot the headless sim per seed only to dump its world (natural_scene.json, clearance_tile.npz), then tear down.
# Demo world selection only.  Usage: research/tools/media/scene_survey.sh <out dir under runs/> <seed>...
cd "$(dirname "$0")/../../.." || exit 2
OUT="${1:?out dir}"; shift
for SEED in "$@"; do
  D="$OUT/seed$SEED"; [ -f "$D/natural_scene.json" ] && { echo "seed $SEED cached"; continue; }
  mkdir -p "$D"
  OMNILRS_ENVIRONMENT_SEED=$SEED OMNILRS_RUN_DIR=/$D docker compose up -d --no-deps astrobot-sim >/dev/null 2>&1
  ok=0
  for _ in $(seq 1 72); do
    [ -f "$D/natural_scene.json" ] && [ -f "$D/clearance_tile.npz" ] && { ok=1; break; }
    docker ps --format '{{.Names}}' | grep -qx astrobot-sim || break
    sleep 5
  done
  sleep 3
  docker compose stop astrobot-sim >/dev/null 2>&1; docker compose rm -f astrobot-sim >/dev/null 2>&1
  echo "seed $SEED ok=$ok"
done
echo SURVEY_DONE
