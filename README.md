<p align="center">
  <a href="https://github.com/jacoblambert/astrobot-lab/releases/tag/v0.1.0">
    <img src="docs/media/banner.jpg" alt="Astrobot 0.1: open-source autonomy for planetary mobility. The rover in the 3D map its SLAM built, rocks in pink, its planned path in magenta." width="100%">
  </a>
</p>

<p align="center">
  <a href="https://github.com/jacoblambert/astrobot-lab/releases/tag/v0.1.0"><img src="https://img.shields.io/badge/release-v0.1.0-2dd4bf" alt="Release v0.1.0"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-Apache--2.0-blue" alt="Licence: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/base-Space_ROS-5b21b6" alt="Space ROS base image">
  <img src="https://img.shields.io/badge/status-simulation_only-f59e0b" alt="Status: simulation only">
</p>

<p align="center">
  <b><a href="https://github.com/jacoblambert/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-demo.mp4">Demo video</a></b> ·
  <b><a href="https://github.com/jacoblambert/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-launch-deck.pdf">Launch deck (PDF)</a></b> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="docs/architecture.md">Architecture</a> ·
  <a href="docs/extending.md">Extending</a>
</p>

# Astrobot

**Open-source autonomy for lunar and planetary rovers.** A rover explores a rock-strewn
lunar yard in [OmniLRS](https://github.com/OmniLRS/OmniLRS) (NVIDIA Isaac Sim) with no one
driving. It localizes with GLIM LiDAR-IMU SLAM, anchored by RTK-style position and heading
fixes. It builds its own terrain map from raw LiDAR returns and drives with Nav2. A pluggable
mission manager runs the mission: cover the area around base, or find a resource and return.

Astrobot is the first contribution of Open Space Systems: modular robotics software that
anyone can use, adapt and build on.

> [!NOTE]
> Release 0.1 is a **simulation and demo** release. It is not ready for hardware: the position
> and heading fixes come from simulator ground truth, and terrain is built from the simulator's
> native LiDAR stream. The flight-path packages are C++ (ROS 2 Jazzy on a Space ROS base
> image). Making them Space ROS compliant is the goal of 0.2.

## Give it a goal, it finds the way

<p align="center">
  <a href="https://github.com/jacoblambert/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-demo.mp4">
    <img src="docs/media/demo.webp" alt="The rover drives between rocks to a gold goal beacon in the simulator, then the view switches to its own LiDAR map with rocks in pink and the planned path in magenta." width="880">
  </a>
  <br>
  <sub>The operator places six goals; the stack drives through the rock field on its own (6 of 6
  goals, 38 m, no manual driving). Shown at 6× speed. Click for the full 36 s video.</sub>
</p>

| | |
|---|---|
| **Localize** | GLIM LiDAR-IMU SLAM with an RTK position and heading constraint. A supervisor checks each fix, holds motion when localization is in doubt and restarts SLAM. |
| **Understand terrain** | A layered height map and costmaps built from raw LiDAR returns: rocks are found in the rover's own data, not taken from the simulator. |
| **Navigate** | Nav2 (Smac 2D planner, MPPI controller) with a standard configuration. |
| **Supervise** | Mission plugins choose the goals. A web Ops console shows the maps, the mission and the localization state, and accepts operator goals. |

## Whole missions, not only waypoints

<table>
  <tr>
    <td width="50%"><img src="docs/media/explore.webp" alt="Overview of the 8 m mission disc filling with visited cells as the rover drives, then the rover returns to base." width="100%"></td>
    <td width="50%"><img src="docs/media/resource.webp" alt="A ground-truth water heat map with a weak bump and a stronger peak; the rover climbs to the peak, then drives back to base." width="100%"></td>
  </tr>
  <tr>
    <td><b>Explore an area</b>: cover 70 % of an 8 m disc around base, then return. The rover
    decides where to look next.<br><sub>79 % covered, 0.26 m from base at the end.</sub></td>
    <td><b>Find a resource</b>: find a reading of 0.75 or more, then return. The rover decides
    where to search from the signal it reads under itself.<br><sub>Best reading 0.775, 0.32 m
    from base at the end.</sub></td>
  </tr>
</table>

<sub>Two runs on the seed 11 world, sped up 5–40×. The overlays (mission disc, visited cells,
water map) are drawn from ground truth for the viewer; the rover never sees them. The resource
run used a labelled demo parameter profile (fewer, longer goals; on the development branch under
`research/config/demo`). The release tests below use the release defaults.</sub>

## Results

Six runs in three simulated worlds, scored against ground truth (C++ stack, 2026-11-21):

| Mission gate (seeds 42 / 411 / 7) | Result |
|---|---|
| explore_radius: coverage ≥ 0.70 of an 8 m disc, home ≤ 1 m | **3 / 3** (coverage 0.77–0.81, home 0.29–0.77 m) |
| sample_return: reading ≥ 0.75, home ≤ 1 m | **3 / 3** (reading 0.751–0.757, home 0.47–0.81 m) |
| Rock contacts (rocks of 10 cm or more, from ground truth) | **0** in all six runs |
| RTK outage (10 s every 300 sim-s) | motion held within 2 s, SLAM restarted, mission resumed |

See [docs/running.md](docs/running.md#gates) for the gates and
[fault injection](docs/running.md#fault-injection-rtk-outage).

## Architecture

<p align="center">
  <img src="docs/media/architecture.png" alt="Sensors feed Localization (GLIM plus the fix constraint) and Terrain (height map, costmaps). The Mission manager sends goals to Navigation (Nav2), which feeds the Command mux and the Robot. The Localization supervisor gates fixes, holds motion and restarts SLAM." width="100%">
</p>

Astrobot adds terrain from raw LiDAR, the fix constraint in GLIM, localization supervision,
mission plugins and the command mux; the rest is standard ROS 2 and Nav2. Every component sits
behind ROS topics, so it can be swapped. [docs/architecture.md](docs/architecture.md)
describes the node graph, frames and the localization state machine.

## Quick start

Requirements: an NVIDIA RTX GPU with the container toolkit, Docker Compose v2, about 40 GB of disk.

```bash
git clone --recursive https://github.com/jacoblambert/astrobot-lab.git astrobot && cd astrobot
./docker/build_omnilrs_base.sh                    # Isaac Sim + OmniLRS image (isaac-sim-omnilrs)
docker compose build astrobot-dev                 # ROS 2 workspace image (astrobot-dev)
scripts/run_mission.sh 42 explore_radius --console --eval
```

`run_mission.sh <seed> <mission> [--eval] [--console] [--camera]` starts the workspace
container (building the packages on first start), brings up the lunar yard for the seed, waits
for the simulator stream and launches the mission. Ctrl-C tears the simulator down.

- Missions: `explore_radius`, `sample_return`, `teleop_click` (click goals in the console).
- `--eval` scores the run against ground truth and writes `runs/<run>/result.json`.
- `--console` starts the console backend. Then run the frontend and open http://localhost:5173:

  ```bash
  cd ui/astrobot-console && npm install && npm run dev
  ```

See [docs/running.md](docs/running.md) for gates, fault injection and manual control.

## Build on it

1. **Read**: this README, [docs/architecture.md](docs/architecture.md) and [docs/extending.md](docs/extending.md).
2. **Adapt**: a new mission is a pluginlib `MissionStrategy`; a new world is a seed, rock and
   resource settings; a new rover is `robot.yaml` geometry; any component can be swapped behind
   its topics.
3. **Test**: run the release missions with `--eval`.
4. **Evaluate**: check `result.json` against ground truth (`"passed": true`).
5. **Contribute**: open a pull request; accepted changes go into a future release.

## Packages

| Package | Language | Role |
|---|---|---|
| `astrobot_interfaces` | IDL | Messages and services (SLAM revisions, localization status, map reset) |
| `astrobot_localization` | C++ | Localization supervisor (owns GLIM, gates RTK position fixes, motion permission) and map->odom TF |
| `astrobot_glim_extensions` | C++ | GLIM extension modules: RTK position and heading constraint on the odometry smoother, SLAM revision publisher |
| `astrobot_terrain` | C++ | Layered geometric terrain from native LiDAR chunks: Nav2 local window, global cost mosaic, exploration map |
| `astrobot_exploration` | C++ | Mission manager on Nav2 with pluginlib mission strategies |
| `astrobot_control` | C++ | Velocity command mux (navigation, teleop, e-stop, localization permission) |
| `astrobot_bringup` | launch / YAML | `mission.launch.py`, `console.launch.py`, robot geometry, Nav2 parameters, behaviour trees |
| `astrobot_sim` | Python | Simulation only: synthetic RTK (position and heading) and GT diagnostics |
| `astrobot_eval` | Python | Simulation only: GT mission verdict and rock-contact scoring |
| `astrobot_ui_backend` | Python | Ops console backend (`ui/astrobot-console` is the web frontend) |
| `glim`, `glim_ros2` | C++ | GLIM forks (submodules): lunar gravity, IMU/odometry fixes, clean extension teardown |

## What 0.1 is not, yet

| | |
|---|---|
| **Position** | SLAM is held to simulated position and heading fixes (a home-base position fix). |
| **Sensors** | The simulator's LiDAR and IMU are idealized: no dust, limited noise and wheel-slip modelling. |
| **Resource** | A synthetic resource signal read under the rover; no instrument noise model. |
| **Hardware** | Nothing runs on a real robot yet. Flight-class compute budgets are not evaluated. |
| **Scope** | One rover, one lunar-like yard, two mission types, three test worlds. |
| **Assurance** | Not flight software. Space ROS compliance of the core is the goal of 0.2. |

**Next:** 0.2 brings Space ROS compliance of the core packages. Field tests on analog terrain
with a real position source come after.

## Development

- `scripts/check.sh` builds the release packages and runs the unit tests and linters.
- Research, capture and debugging tooling lives on the development branch (`dev/phase-5`)
  under `research/`. `main` is cut from it without `research/`.
- Changes are listed in [CHANGELOG.md](CHANGELOG.md).

## Licence and credits

Astrobot is Apache-2.0 ([LICENSE](LICENSE)). It builds on ROS 2, Space ROS and Nav2 (Apache-2.0),
GLIM and gtsam_points (MIT), GTSAM (BSD), Cyclone DDS (EPL-2.0 or BSD-3-Clause),
BehaviorTree.CPP (MIT), OmniLRS (BSD-3-Clause) and NVIDIA Isaac Sim (Apache-2.0 code on closed
NVIDIA components). Third-party components keep their own licences.
