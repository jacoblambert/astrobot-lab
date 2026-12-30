# The same Space ROS base as the core image (docker/core.Dockerfile), pinned by digest.
FROM osrf/space-ros@sha256:0cebc6222c3d7af18438c6cedb10213bb0c5ffb9f898e459069550c27d9344bf

USER root

# Install the ROS 2 tools we rely on from the Jazzy overlay.
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      curl \
      build-essential \
      cmake \
      iproute2 \
      python3-fastapi \
      python3-numpy \
      python3-opencv \
      python3-scipy \
      ros-jazzy-ament-cmake \
      python3-colcon-common-extensions \
      python3-uvicorn \
      python3-yaml \
      sudo \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-nav2-msgs \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-ros2bag \
      ros-jazzy-rosbag2-storage-default-plugins \
      ros-jazzy-teleop-twist-keyboard; \
    rm -rf /var/lib/apt/lists/*

# The 0.1 image built CUDA, GTSAM, gtsam_points and the GLIM forks here. 0.2 has its own SLAM
# (astrobot_lio, plain Eigen), so the tooling image needs none of them. The rover itself runs
# from the Space ROS core image (docker/core.Dockerfile); this image adds the Jazzy packages
# that the simulation tooling (scorer, console backend, recorders) uses.
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      git \
      libeigen3-dev \
      nlohmann-json3-dev \
      ros-jazzy-geometry-msgs \
      ros-jazzy-nav-msgs \
      ros-jazzy-rclcpp \
      ros-jazzy-rclcpp-components \
      ros-jazzy-rosbag2-compression \
      ros-jazzy-rosbag2-cpp \
      ros-jazzy-rosbag2-storage \
      ros-jazzy-sensor-msgs \
      ros-jazzy-tf2-ros; \
    rm -rf /var/lib/apt/lists/*

ENV ROS_DOMAIN_ID=177 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///config/cyclonedds_config.xml

RUN cat <<'EOF' >/etc/ros_setup.sh
if [ -f /opt/ros/spaceros/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/spaceros/setup.bash
fi
if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
fi
if [ -f /workspace/astrobot-lab/astrobot-lab/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /workspace/astrobot-lab/astrobot-lab/install/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-177}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file:///config/cyclonedds_config.xml}"
EOF
RUN chmod 644 /etc/ros_setup.sh && \
    echo 'source /etc/ros_setup.sh' >> /etc/bash.bashrc

COPY docker/dev_entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

ENV BASH_ENV=/etc/ros_setup.sh
EXPOSE 8765 8080

WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
