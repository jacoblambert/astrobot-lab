# Architecture

The rover nodes run in the `astrobot_0` namespace in the `astrobot-dev` container; the simulator
runs in `astrobot-sim`. Both use ROS domain 177 with Cyclone DDS (`config/cyclonedds_config.xml`).

## Packages

| Package | Lang | Role |
|---|---|---|
| `astrobot_localization` | C++ | Localization supervisor (owns GLIM, gates fixes, motion permission), map -> odom TF |
| `astrobot_glim_extensions` | C++ | GLIM modules: RTK position + heading constraint, SLAM revision publisher |
| `astrobot_terrain` | C++ | Layered terrain from raw LiDAR: Nav2 local window, global mosaic, exploration map |
| `astrobot_exploration` | C++ | Mission manager on Nav2 with pluginlib mission strategies |
| `astrobot_control` | C++ | Command mux (navigation, teleop, e-stop, motion permission) |
| `astrobot_interfaces` | IDL | SLAM revisions, localization status, map reset |
| `astrobot_bringup` | launch | `mission.launch.py`, `console.launch.py`, robot geometry, Nav2 and GLIM config |
| `astrobot_sim`, `astrobot_eval` | Python | Simulation only: synthetic RTK, GT diagnostics, GT scoring |
| `astrobot_ui_backend` | Python | Ops console backend (frontend: `ui/astrobot-console`) |
| `glim`, `glim_ros2` | C++ | GLIM forks (submodules): lunar gravity, IMU/odometry fixes |

## Nodes and topics

```
astrobot-sim (Isaac Sim + OmniLRS)
  lidar_selected/points   10 Hz LiDAR windows     -> GLIM
  lidar_selected/chunks   60 Hz native returns    -> terrain
  imu_physics, imu, odom  IMU, gravity reference, wheel odometry
  /gt/*, resource/*       ground truth (sim and eval only)
  <- cmd_vel

localization_supervisor   spawns GLIM (slam_raw/*), gates /rtk/pose -> localization/absolute_pose,
                          relays slam_raw/* -> slam/* from a validated epoch, localization/status
synthetic_rtk (sim)       /gt/base_link_pose -> /rtk/pose (position 0.02 m + 1 mm/m, heading 0.01 rad)
GLIM RTK constraint       localization/absolute_pose -> position factor + yaw prior on the smoother
map_to_odom_tf            slam/pose_corrected + odom -> TF map -> odom
terrain                   chunks + slam_raw/revisions -> terrain/local_costmap (6 m, 10 Hz),
                          terrain/global_costmap (60 m, 1 Hz), terrain/exploration_map (1 Hz)
Nav2                      Smac 2D + MPPI -> velocity_smoother -> command_mux -> cmd_vel
exploration_manager       exploration_map + pose + localization/status -> NavigateToPose goals
ui_backend (optional)     web console on :8080
```

## Frames

- `map`: the SLAM map, anchored by the RTK fixes; map = world − home, home (−20, −20)
  (`astrobot_bringup/config/sim.yaml`).
- `odom` -> `base_link`: wheel odometry; `map` -> `odom` from `map_to_odom_tf`.
- GLIM's `pose_corrected` is the IMU frame (`base_from_imu` in `config/robot.yaml`).

## Localization

`STARTING` → `REINITIALIZING` (stationary RTK + gravity reference, map reset) → `REBUILDING`
(first GLIM pose) → `HEALTHY` (terrain window ready, costmaps cleared). Motion is allowed in
`HEALTHY` and `DEGRADED` (RTK older than 0.25 s). A bad pose, an RTK disagreement, stale data or
an RTK outage over 2 s leads to `STOPPING`: navigation is cancelled, GLIM stops and the cycle
restarts (at most 2 attempts in a row), otherwise `FAULTED`.

## Terrain

Raw LiDAR returns, placed with GLIM's latest poses, build a layered height model (0.1 m cells, up
to four surfaces each). Obstacles are 0.08 m above local ground; unsupported cells stay unknown,
and unknown cells within 0.2 m of an obstacle are lethal. Each projection merges into a map-frame
mosaic from which the Nav2 local window is cut, so rocks out of view stay lethal. A SLAM
correction that would move frozen evidence faults the terrain and the supervisor rebuilds.

## Missions

`astrobot_exploration` checks each goal with the planner, remembers failures, sends short reveal
goals when nothing is reachable and handles the return home. A `MissionStrategy` plugin ranks the
goal candidates and decides when the mission is done ([extending.md](extending.md#add-a-mission)).
