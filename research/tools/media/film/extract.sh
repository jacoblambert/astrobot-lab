#!/bin/bash
# Extract what the film draws from an archived capture on the external disk (astrobot-dev cannot
# see it): runs rough_extract.py in a throwaway astrobot-dev container with the run mounted, and
# hands the files back to the user.
#   research/tools/media/film/extract.sh <archived run dir> [rough_extract args]
set -euo pipefail
RUN=$(realpath "${1:?usage: $0 <run dir> [args]}"); shift
REPO=$(cd "$(dirname "$0")/../../../.." && pwd)
ARGS=${*:---points 4000 --sweep-stride 1 --grid-period 0.25}
docker run --rm -v "$RUN:/run_dir" -v "$REPO:/workspace/astrobot-lab:ro" astrobot-dev:latest bash -c \
  "source /etc/ros_setup.sh >/dev/null 2>&1 && source /workspace/astrobot-lab/astrobot-lab/install/setup.bash && \
   python3 /workspace/astrobot-lab/research/tools/media/rough_extract.py /run_dir/demobag /run_dir/viz $ARGS && \
   chown -R $(id -u):$(id -g) /run_dir/viz"
