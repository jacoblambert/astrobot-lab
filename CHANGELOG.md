# Changelog

## 0.2.0 (2026-12-30)

The rover's software rebuilt as a Space ROS core: C++ packages that build on the Space ROS
underlay alone, with no Nav2, GLIM or position fixes.

- `astrobot_lio`: LiDAR-inertial SLAM with a keyframe pose graph and loop closure; no absolute fixes.
- `astrobot_groundmap`: ground map of keyframe-anchored elevation patches that follows pose-graph
  corrections, with a cost layer (rocks lethal from 7 cm, slope cost).
- `astrobot_planning`, `astrobot_control`: planner and path tracker on the ground map's cost.
- `astrobot_supervisor`: localization supervisor and a general topic supervisor, on the ROS clock.
- `astrobot_launch`: one launch of core nodes only (`rover.launch.py`); it runs from the Space
  ROS core image (`scripts/run_mission.sh --core-image`). Every package with a node also has a
  launch of its own, in Python and XML.
- Simulator on OmniLRS v4 / Isaac Sim 6.2; RTX LiDAR through `rtx_lidar_driver`; a rough world
  with rocks from 3 cm.
- Checks: `scripts/check_core.sh` (Space ROS lint suite; cppcheck, clang-tidy and Cobra enforced).
- The scorer and the console read the core's topics (`follow_path/path`, `navigate_to`,
  `groundmap/status`); no Nav2 message is used.
- Removed: the GLIM supervisor and extensions, the 0.1 terrain package, the Nav2 configuration and
  bridge, the GLIM submodules, `astrobot_bringup` (its launches moved into `astrobot_launch`,
  `astrobot_sim` and `astrobot_ui_backend`) and the synthetic RTK node.

Known limitations: simulation only. Long loops are proven on the synthetic world only (the yard
is 40 m). Rocks under 5 cm are not seen. The console's terrain panel shows ground-map figures
under its 0.1 labels.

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
