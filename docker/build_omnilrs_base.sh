#!/usr/bin/env bash
set -euo pipefail
# Simulator image: Isaac Sim 6.2 for OmniLRS v4 (the OmniLRS code itself is mounted, not built in).
IMAGE_TAG="isaac-sim-omnilrs:6.2"

docker build \
  -f docker/sim62.Dockerfile \
  -t "${IMAGE_TAG}" \
  docker

echo "✅  Built ${IMAGE_TAG}"
