# Extending Astrobot

## World: seed, rocks, resources

The simulator reads its settings from the environment of `astrobot-sim` (`docker-compose.yml`).

| Setting | Where |
|---|---|
| Terrain and rock seed | `OMNILRS_ENVIRONMENT_SEED` (first argument of `run_mission.sh`) |
| World | `OMNILRS_ENVIRONMENT`: `lunaryard_40m` or `lunaryard_40m_rough` (`OmniLRS/cfg/environment/`); rock density and size are `lambda_parent` and `req_scale` there. Keep `use_point_instancer: False`: instanced rocks are invisible to the RTX LiDAR |
| Resource field | `OMNILRS_RESOURCE_CENTERS=x,y,sigma,amplitude[;...]` in world metres (sample_return: `11.875,12.133,8.0,1.0`), or `OMNILRS_RESOURCE_MODE=random` with `OMNILRS_RESOURCE_SEED` |
| Spawn | the environment file; the map's origin is where the rover starts |

Keep `OMNILRS_GT_TF_ENABLED=false`: the SLAM owns `map` <- `odom`.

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

`astrobot_launch/config/robot.yaml` holds the shared geometry: base <- IMU, base <- LiDAR, the
chassis self-return box and the footprint. The crossing limits (lethal height, slopes) are the
ground map's parameters. The sensor mounts the SLAM uses are in `astrobot_lio/config/lio.yaml`.

## Swap a component

Nodes talk through namespaced topics; a replacement keeps the contract
([architecture.md](architecture.md#nodes-and-topics)):

- **SLAM**: publish `lio/odom`, `lio/registered_sweep`, `lio/keyframe_correction` and `lio/status`.
- **Ground map**: publish `groundmap/local` and `groundmap/tiles` (`astrobot_interfaces/GroundGrid`).
- **Planner or tracker**: serve `compute_path` and `navigate_to`, or `follow_path`.
- **LiDAR**: publish `lidar_selected/points` with a per-point time field, as `rtx_lidar_driver` does.

A core package must build on the Space ROS underlay alone and pass `scripts/check_core.sh`.
