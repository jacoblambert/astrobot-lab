# Architecture

The rover's own software is the Space ROS core: C++ packages that build on the Space ROS underlay
alone and run in the `astrobot_0` namespace. It runs either in the Space ROS core image
(`astrobot-rover`, `docker/core.Dockerfile`, no ROS 2 distribution packages) or in the tooling
container `astrobot-dev`, which also holds the simulation tooling on ROS 2 Jazzy. The simulator
runs in `astrobot-sim`. All use ROS domain 177 with Cyclone DDS (`config/cyclonedds_config.xml`).

## Packages

| Package | Role |
|---|---|
| **Core (Space ROS, C++)** | |
| `astrobot_lio` | LiDAR-inertial SLAM: odometry, keyframe pose graph, loop closure |
| `astrobot_supervisor` | Localization supervisor (hosts the SLAM, motion permission) and the topic supervisor (`system_monitor`) |
| `astrobot_groundmap` | Ground map from registered sweeps: keyframe-anchored patches, ground estimate, cost layer |
| `astrobot_planning` | Planner on the ground map's cost and the `navigate_to` action |
| `astrobot_control` | Path tracker (`follow_path`) and command mux (navigation, teleop, e-stop, motion permission) |
| `astrobot_exploration` | Mission manager with pluginlib mission strategies |
| `astrobot_lidar_driver` | `rtx_lidar_driver`: RTX LiDAR scans to the navigation LiDAR topics |
| `astrobot_interfaces` | Messages, services and actions |
| `astrobot_launch` | `rover.launch.py`: the rover as one launch, and the rover's geometry and limits (`config/robot.yaml`) |
| `astrobot_sim_lite` | Synthetic world for tests: terrain, rocks, LiDAR and IMU with exact ground truth (library, tests only) |
| `astrobot_testing` | Test harness for node tests: simulated clock, scripted action servers (library, tests only) |
| **Simulation tooling (ROS 2 Jazzy)** | |
| `astrobot_localization` | `lio_adapter`, `map_to_odom_tf`: the pose and transform the scorer and console read |
| `astrobot_sim` | `sim_tooling.launch.py`: ground-truth diagnostics and occupancy-grid views of the ground map |
| `astrobot_eval` | Ground-truth scoring of a simulated mission (`mission_eval`, `score_contacts`) |
| `astrobot_ui_backend` | Ops console backend, `console.launch.py` (frontend: `ui/astrobot-console`) |

## Launch files

`astrobot_launch rover.launch.py` starts the whole rover and nothing else. Every package with a
node also has a launch of its own nodes, as `.launch.py` and an equivalent `.launch.xml`:

| Package | Launch | Starts |
|---|---|---|
| `astrobot_launch` | `rover` | every core node below, then the mission |
| `astrobot_lio` | `lio` | the estimator alone (a lifecycle node, configured and activated by the launch) |
| `astrobot_supervisor` | `supervisor` | `localization_supervisor` (hosts the estimator), `system_monitor` |
| `astrobot_groundmap` | `groundmap` | `groundmap` |
| `astrobot_planning` | `planner` | `planner` |
| `astrobot_control` | `control` | `path_tracker`, `command_mux` |
| `astrobot_exploration` | `exploration` | `exploration_manager` (`mission:=`) |
| `astrobot_lidar_driver` | `rtx_lidar_driver` | `rtx_lidar_driver` |
| `astrobot_localization` | `localization_tooling` | `lio_adapter`, `map_to_odom_tf` |
| `astrobot_sim` | `sim_tooling` | the scorer's and console's helpers |
| `astrobot_ui_backend` | `console` | the console backend |
| `astrobot_eval` | `mission_eval` | the scorer |

`astrobot_interfaces`, `astrobot_sim_lite` and `astrobot_testing` have no nodes. Node
configuration lives with the node: `astrobot_lio/config/lio.yaml`,
`astrobot_control/config/command_mux.yaml`, `astrobot_supervisor/config/system_monitor.yaml`,
`astrobot_exploration/config/<mission>.yaml`.

## Nodes and topics

```
astrobot-sim (Isaac Sim + OmniLRS)
  lidar_selected/points   10 Hz LiDAR sweeps with per-point times
  imu_physics             60 Hz IMU
  /gt/*, resource/*       ground truth (tooling and scoring only)
  <- cmd_vel

localization_supervisor   hosts astrobot_lio; localization/status (motion permission)
  astrobot_lio            lio/odom (odom frame), lio/registered_sweep,
                          lio/keyframe_correction (map <- odom, corrected keyframes), lio/status
groundmap                 registered sweeps + corrections -> groundmap/local (20 m window, odom
                          frame, 2 Hz), groundmap/tiles (map frame), groundmap/status
planner                   groundmap/local -> compute_path service, navigate_to action
path_tracker              follow_path action -> cmd_vel_nav, follow_path/path (the path followed)
command_mux               cmd_vel_nav, teleop, e-stop, localization/status -> cmd_vel
system_monitor            rates and silences of the key topics, presence of the nodes -> system/health
exploration_manager       groundmap/tiles + lio/odom + corrections -> navigate_to goals
```

## Frames

- `map`: the SLAM map; its origin is where the rover started. No absolute position fix is used.
- `odom`: the SLAM's odometry frame, which never jumps. The path tracker works here; the planner
  and the mission work in `map`. A pose-graph correction changes only `map` <- `odom`, published
  with each `lio/keyframe_correction` and kept for nodes that start late.
- `base_link` <- IMU and LiDAR: `astrobot_launch/config/robot.yaml`.

## Localization

The supervisor starts the estimator and grants motion once it tracks and has settled. It holds
motion when the estimator is lost, initializing or silent, restarts it within a budget, and
faults otherwise. Everything is timed on the ROS clock. The command mux stops the rover when the
permission is older than 0.5 s.

## Ground map and cost

Each registered sweep is folded into small elevation patches anchored to keyframes; no point cloud
is kept. When a loop closure moves keyframes, the patches move with them and the map is
recomposed. Ground is estimated per cell and the relief above the ground plane gives the cost:
0..99, 100 lethal, 255 unknown. A rock is lethal from 0.07 m (the body clears 0.13 m; the margin
is five standard deviations of the measured height error), slopes cost from 10 degrees and are
lethal at 15.

## Navigation

The planner searches the cost with the rover's clearance and re-plans when cost changes ahead or
the map is corrected. The tracker rolls out velocity samples against the footprint, slows on
costly ground, reports no progress, and creeps back the way it came when boxed in.

## Missions

`astrobot_exploration` ranks goals from a `MissionStrategy` plugin, remembers failures, sends
short reveal goals when nothing is reachable and returns home, retrying by way of places it stood
on the way out ([extending.md](extending.md#add-a-mission)).

## Simulation tooling

Nothing here is in the rover's control loop. `astrobot_sim sim_tooling.launch.py` turns the core's
topics into what the scorer and the console read: `slam/pose_corrected`, `map` -> `odom` on `/tf`,
`terrain/exploration_map` and the cost maps as occupancy grids, and `diagnostics`. The console
backend reads those plus `groundmap/status`, `follow_path/path`, `localization/status` and the
mission's `exploration/*` topics, and publishes `teleop/goal`.
