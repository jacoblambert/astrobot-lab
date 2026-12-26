# Running missions

```bash
scripts/run_mission.sh <seed> <explore_radius|sample_return|teleop_click> [--eval] [--console] [--camera] \
    [<launch_arg>:=<value> ...]
```

- `--eval` scores the run against ground truth; `--console` starts the console backend
  (frontend: `cd ui/astrobot-console && npm install && npm run dev`, http://localhost:5173);
  `--camera` adds the simulator's front camera to the console.
- `name:=value` arguments go to `mission.launch.py`. Ctrl-C tears the simulator down.
- The simulator boots in 2–3 minutes; the rover moves once the localization supervisor has
  validated SLAM and the map.

Each run writes `runs/<stamp>-seed<seed>-<mission>/`: `mission.log`, the simulator's scene and
LiDAR logs in `sim/`, and with `--eval` `result.json`, `eval.json`, `contacts.json` and the GT and
SLAM trajectories in `record/`.

## Evaluation

| Mission | Pass |
|---|---|
| explore_radius | GT coverage ≥ 0.70 of the 2 m cells in an 8 m disc around the start, back within 1 m |
| sample_return | best sample ≥ 0.75, back within 1 m |
| both | no contact between the body and a rock ≥ 0.10 m above local ground |

The release was tested on seeds 42, 411 and 7. Keep evaluated runs free of extra load (recorders,
`--camera`): the evaluator records inside its own node.

## Fault injection (RTK outage)

```bash
scripts/run_mission.sh 42 explore_radius --eval rtk_occlusion_period_s:=300 rtk_occlusion_duration_s:=10
```

The synthetic RTK drops every fix while `sim_time % period < duration`. The supervisor holds
motion about 2 s into the outage, cancels the goal, resets the map, restarts GLIM once RTK is back
and the mission resumes. The verdict reads FAIL (`localization_fault_observed`) by design.

## Manual control

```bash
docker compose up -d astrobot-dev
OMNILRS_ENVIRONMENT_SEED=42 docker compose up -d --no-deps astrobot-sim
docker compose exec astrobot-dev bash -lc "ros2 launch astrobot_bringup mission.launch.py mission:=teleop_click"
docker compose exec astrobot-dev bash -lc "ros2 launch astrobot_bringup console.launch.py"
```

Stop the simulator with `docker compose stop astrobot-sim && docker compose rm -f astrobot-sim`.

## Configuration

- GLIM: `astrobot_bringup/config/glim/` (or `glim_config:=<dir>`).
- Simulated LiDAR: `OmniLRS/cfg/sensors/selected_lidar_optical.json`; the terrain node's copy of
  the mount and chassis box is `astrobot_bringup/config/robot.yaml`.
- Development checks: `scripts/check.sh` (build, unit tests, linters).
