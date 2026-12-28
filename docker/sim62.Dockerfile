# Simulator image for OmniLRS v4 (Isaac Sim 6.2, Python 3.12, bundled ROS 2 Jazzy libraries).
# Build: docker build -f docker/sim62.Dockerfile -t isaac-sim-omnilrs:6.2 docker
# Upstream OmniLRS v4 installs with pixi and keeps Docker for CI only; this image keeps the Astrobot
# container workflow (docker-compose astrobot-sim, docker/run_omnilrs.sh) on the NVIDIA base image.
FROM nvcr.io/nvidia/isaac-sim:6.2.0

# The 6.2 image runs as the user isaac-sim. The compose service mounts its caches under /root and
# writes run folders as root, as the 5.1 image did.
USER root

ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8

RUN echo 'Etc/UTC' > /etc/timezone && \
    ln -sf /usr/share/zoneinfo/Etc/UTC /etc/localtime && \
    apt-get update && \
    apt-get install -q -y --no-install-recommends \
      tzdata curl libglib2.0-0 gdal-bin libgdal-dev g++ && \
    rm -rf /var/lib/apt/lists/*

# Python packages OmniLRS needs beyond Isaac Sim (pixi.toml, feature "core"). numpy, scipy, OpenCV,
# torch and warp are pinned by Isaac Sim and must not be replaced: numba 0.63 matches its llvmlite.
RUN /isaac-sim/python.sh -m pip install --no-cache-dir \
      av omegaconf hydra-core skyfield zfpy "numba==0.63.*" gdown em lark pandas numpy-quaternion && \
    /isaac-sim/python.sh -m pip install --no-cache-dir "gdal==$(gdal-config --version)" && \
    /isaac-sim/python.sh -m pip install --no-cache-dir --upgrade coverage
# coverage: numba 0.63 imports coverage.types.Tracer, which the coverage 7.4 shipped in the image lacks.

# ROS 2: Isaac Sim's python.sh (setup_ros_env.sh) selects the bundled Jazzy libraries, but only when
# ROS_DISTRO is not already set: do not set it here.
# The compose service runs as root, which Kit 110 refuses without this.
ENV OMNI_KIT_ALLOW_ROOT=1

# The base image starts the streaming app (runheadless.sh); the compose service runs docker/run_omnilrs.sh.
ENTRYPOINT []
WORKDIR /workspace/omnilrs
CMD ["bash"]
