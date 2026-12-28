# Core image: the Space ROS underlay only. No ROS 2 apt packages: the flight-path packages must
# build, test and lint against Space ROS alone (scripts/check_core.sh proves it on every run).
#
# The base is pinned by digest (osrf/space-ros:jazzy-2026.10.0-dev). To move to a newer Space ROS
# release, change the digest and the label together and re-run scripts/check_core.sh.
FROM osrf/space-ros@sha256:0cebc6222c3d7af18438c6cedb10213bb0c5ffb9f898e459069550c27d9344bf
LABEL org.astrobot.spaceros-release="jazzy-2026.10.0-dev"

USER root

# Ubuntu (not ROS) packages: nlohmann-json for the core's JSON status and config; build tools
# for Cobra. Eigen ships with the base image.
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends nlohmann-json3-dev bison flex; \
    rm -rf /var/lib/apt/lists/*

# Cobra static analyzer: the Space ROS image ships ament_cobra without the binary.
ARG COBRA_COMMIT=411e7abf1af27954a03d4f83a63b45efb5ed9250
RUN set -eux; \
    git clone https://github.com/nimble-code/Cobra.git /opt/cobra; \
    cd /opt/cobra; \
    git checkout "${COBRA_COMMIT}"; \
    cd src; \
    make all; \
    install -m 0755 cobra /usr/local/bin/cobra; \
    make clean; \
    rm -rf /opt/cobra/.git
ENV C_BASE=/opt/cobra/rules

# The image must stay free of ROS 2 distribution packages (ros-<distro>-*). The base carries two
# build-tool metapackages, ros-build-essential and ros-dev-tools, which are not ROS packages.
RUN ! dpkg-query -W -f '${Package}\n' | grep -E '^ros-' \
      | grep -vxE 'ros-build-essential|ros-dev-tools'

USER spaceros-user
WORKDIR /workspace/astrobot-lab
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/spaceros/setup.bash && exec \"$@\"", "--"]
CMD ["bash"]
