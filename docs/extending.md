# Extending Astrobot

## World: seed, rocks, resources

The simulator reads its settings from the environment of `astrobot-sim` (`docker-compose.yml`).

| Setting | Where |
|---|---|
| Terrain and rock seed | `OMNILRS_ENVIRONMENT_SEED` (first argument of `run_mission.sh`) |
| Rock density and size | `OmniLRS/cfg/environment/lunaryard_40m.yaml` (`lambda_parent`, `req_scale`); keep `use_point_instancer: False`, instanced rocks are invisible to the RTX LiDAR |
| Resource field | `OMNILRS_RESOURCE_CENTERS=x,y,sigma,amplitude[;...]` in world metres (sample_return: `11.875,12.133,8.0,1.0`), or `OMNILRS_RESOURCE_MODE=random` with `OMNILRS_RESOURCE_SEED` |
| Spawn | `lunaryard_40m.yaml`; the RTK home in `astrobot_bringup/config/sim.yaml` must follow it |

Keep `OMNILRS_GT_TF_ENABLED=false`: SLAM owns `map` -> `odom`.

## Mission parameters

`astrobot_exploration/config/<mission>.yaml` holds the radius, coverage goal, sample threshold,
durations and weights. Pass another file with `mission_params:=/path/to/file.yaml`.

## Add a mission

A mission is a `pluginlib` class deriving from `astrobot_exploration::MissionStrategy`
(`include/astrobot_exploration/mission_strategy.hpp`):

```cpp
class PatrolWaypoints : public astrobot_exploration::MissionStrategy
{
public:
  void initialize(rclcpp::Node & node) override {/* declare your parameters */}
  // Ranked goals, best first. Empty: the manager tries reveal goals, then returns home.
  std::vector<Candidate> candidates(MissionContext & c) override;
  // Mission complete between goals (or urgent_return to preempt an active goal).
  std::optional<std::string> return_reason(const MissionContext & c) override;
};
PLUGINLIB_EXPORT_CLASS(PatrolWaypoints, astrobot_exploration::MissionStrategy)
```

`MissionContext::planner` gives the map, pose, home, reachability, frontier and coverage
candidates and goal checks (`mission_planner.hpp`). Export the class in your package's
`plugins.xml` (`pluginlib_export_plugin_description_file(astrobot_exploration plugins.xml)`) and
select it with `mission_plugin: my_pkg/PatrolWaypoints` in a mission YAML.

## Rover

`astrobot_bringup/config/robot.yaml` holds the shared geometry: base <- IMU, base <- LiDAR, the
chassis self-return box and the footprint. Keep the Nav2 footprint in `config/nav2.yaml` equal.

## Swap a component

Nodes talk through namespaced topics; a replacement keeps the contract:

- **Terrain**: publish `terrain/{local_costmap,global_costmap,exploration_map}`
  (`nav_msgs/OccupancyGrid`, frame `map`) and serve `slam/reset_map`.
- **SLAM**: publish `slam_raw/pose_corrected` (IMU frame) and `slam_raw/revisions`
  (`astrobot_interfaces/msg/SlamRevision`); the supervisor starts it (`glim_config`).
- **Absolute fixes**: publish `/rtk/pose` (`PoseWithCovarianceStamped`, frame `map`) in place of
  `synthetic_rtk`.
