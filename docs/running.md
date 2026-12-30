# Running missions

```bash
scripts/run_mission.sh <seed> <explore_radius|sample_return|teleop_click> [--eval] [--console] [--camera] \
    [--core-image] [<launch_arg>:=<value> ...]
```

- `--eval` scores the run against ground truth; `--console` starts the console backend
  (frontend: `cd ui/astrobot-console && npm install && npm run dev`, http://localhost:5173);
  `--camera` adds the simulator's front camera to the console.
- `--core-image` runs the rover in the Space ROS core image (container `astrobot-rover`); build it
  first with `scripts/check_core.sh fast`. Without it the rover runs in `astrobot-dev`.
- `name:=value` arguments go to `astrobot_launch rover.launch.py`. Ctrl-C tears the simulator down.
- The simulator boots in 2-3 minutes; the rover moves once the localization supervisor grants
  motion.

Each run writes `runs/<stamp>-seed<seed>-<mission>/`: `mission.log` (the rover), `tooling.log`, the
simulator's scene in `sim/`, and with `--eval` `result.json`, `eval.json`, `contacts.json` and the
ground-truth and SLAM trajectories in `record/`.

## Worlds and LiDAR

| Setting | Values |
|---|---|
| `OMNILRS_ENVIRONMENT` | `lunaryard_40m` (few large rocks), `lunaryard_40m_rough` (rocks from 3 cm up) |
| `OMNILRS_NAV_LIDAR` | `physx` (ray casts, noiseless) or `rtx` (RTX LiDAR through `rtx_lidar_driver`) |
| `OMNILRS_RTX_LIDAR_NOISE` | `ideal`, `nominal` (10 mm, 0.01 degrees) |

## Evaluation

| Mission | Pass |
|---|---|
| explore_radius | ground-truth coverage of at least 0.70 of the 2 m cells in an 8 m disc around the start, back within 1 m |
| sample_return | best sample of at least 0.75, back within 1 m |
| both | no contact between the body and a rock 0.10 m or more above local ground |

Keep evaluated runs free of extra load (recorders, `--camera`): the evaluator records inside its
own node.

## Manual control

```bash
scripts/run_mission.sh 42 teleop_click --console
```

Stop the simulator with `docker compose stop astrobot-sim && docker compose rm -f astrobot-sim`.

## Launching by hand

`run_mission.sh` is a wrapper around three launches; with the simulator up they can be run one by
one (an `.xml` twin exists for each):

```bash
ros2 launch astrobot_launch rover.launch.py mission:=explore_radius      # the rover
ros2 launch astrobot_sim sim_tooling.launch.py                           # scorer and console helpers
ros2 launch astrobot_ui_backend console.launch.py                        # console backend
```

Each package's own launch starts just its nodes, for example
`ros2 launch astrobot_groundmap groundmap.launch.py` ([architecture.md](architecture.md#launch-files)).

## Checks

- `scripts/check.sh` in `astrobot-dev`: build, unit tests, requirement trace, linters.
- `scripts/check_core.sh [fast|full]` in the Space ROS core image: build and tests on the Space ROS
  underlay alone and the Space ROS lint suite; `full` adds the long SLAM test ladder and the static
  analyzers (cppcheck, clang-tidy, Cobra; deviations in `scripts/cobra_deviations.txt`).

## Configuration

- Rover geometry and limits: `astrobot_launch/config/robot.yaml`.
- Nodes: `astrobot_lio/config/lio.yaml` (SLAM and its supervisor),
  `astrobot_control/config/command_mux.yaml`, `astrobot_supervisor/config/system_monitor.yaml`
  (watched topics). `rover.launch.py` takes another file for each (`lio_config:=`, ...).
- Missions: `astrobot_exploration/config/<mission>.yaml`.
- Simulated LiDAR: `OmniLRS/cfg/sensors/`.
