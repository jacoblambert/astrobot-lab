# Changelog

## 0.1.0 (2026-12-26)

First release: lunar-rover autonomy in simulation (OmniLRS / Isaac Sim, ROS 2 Jazzy on a Space ROS
base image).

- Localization supervisor owning GLIM LiDAR-IMU SLAM, with RTK fix gating, epoch restarts and
  motion permission (`astrobot_localization`, `astrobot_glim_extensions`).
- Layered terrain from raw LiDAR feeding Nav2 (`astrobot_terrain`).
- Mission manager with pluginlib strategies `explore_radius`, `sample_return`, `teleop_click`
  (`astrobot_exploration`) and a command mux (`astrobot_control`).
- One launch file, Nav2 and GLIM configuration (`astrobot_bringup`); `scripts/run_mission.sh`.
- Simulation tooling: synthetic RTK, ground-truth scoring, web Ops console.
- Dev image with GTSAM and gtsam_points built from pinned tags.

Known limitations: simulation only (fixes from ground truth, simulator LiDAR). Space ROS linter
compliance is planned for 0.2.
