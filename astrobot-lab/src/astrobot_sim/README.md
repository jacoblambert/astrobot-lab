# astrobot_sim

Simulation tooling beside the rover. None of it is part of the rover or in its control loop;
`ros2 launch astrobot_sim sim_tooling.launch.py` starts it for a scored or viewed run.

| Node | Role |
|---|---|
| `gt_diagnostics` | Navigation diagnostics against ground truth (`diagnostics`, JSON) for the scorer's records and the Ops console |
| `groundmap_nav2_adapter` | The ground map's cost tiles as occupancy grids: `terrain/exploration_map`, `terrain/global_costmap`, `terrain/local_costmap` |

`integrity.py` holds the pose-sample checks the scorer (astrobot_eval) uses.

Ground truth is expressed in the map frame as world - `home_xy` (-20, -20 for the 40 m yard).
The launch also starts astrobot_localization's `lio_adapter` (`slam/pose_corrected`) and
`map_to_odom_tf`.
