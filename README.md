<img src="docs/media/hero-0.2.jpg" width="100%" alt="Astrobot 0.2: one moment of a drive through a rock field, cut in three bands from the same camera: the simulator, the rover's LiDAR map with rocks marked as obstacles, and its cost map with the planned path and the goal.">

<p align="center">
  <a href="CHANGELOG.md"><img src="https://img.shields.io/badge/release-v0.2.0-2dd4bf" alt="Release v0.2.0"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-Apache--2.0-blue" alt="Licence: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/Space_ROS-core-22314E" alt="Space ROS core">
</p>

Astrobot drives a rover through a rock field in [OmniLRS](https://github.com/OmniLRS/OmniLRS)
(NVIDIA Isaac Sim 6.2) with no one at the controls. It localizes with its own LiDAR-inertial SLAM
and no position fixes, maps the ground and its rocks from the LiDAR, plans and drives on that map,
and runs pluggable missions: explore an area, or find a resource and return. The rover's software
is C++ that builds on [Space ROS](https://space.ros.org) alone.

> [!NOTE]
> 0.2 is a simulation release: nothing runs on hardware yet.

<img src="docs/media/demo-0.2.webp" width="100%" alt="The rover drives toward a goal between rocks in the simulator; the view then turns into the rover's own LiDAR map from the same camera, then into the obstacles it finds in that map, in red, with the goal, the planned path and its track.">
<p align="center"><sub>A goal on the rough world (rocks from 3 cm up), rover running from the Space ROS core image, 8× speed: the simulator, the rover's own LiDAR map, then the rocks it marks as obstacles. Overlays are drawn after the run from the rover's recorded topics. Full films (waypoints, exploration) are on the <a href="https://github.com/Open-Space-Systems/astrobot-lab/releases/tag/v0.2.0">release page</a>.</sub></p>

## Architecture

```mermaid
flowchart LR
  S[Sensors<br/>LiDAR · IMU] --> L[SLAM<br/>LiDAR-inertial · pose graph]
  L -->|registered sweeps<br/>corrections| G[Ground map<br/>elevation patches · cost]
  G --> P[Planner] --> K[Path tracker]
  M[Mission manager<br/>strategy plugins] -->|goals| P
  K --> C[Command mux] --> R[Rover]
  V[Supervisors<br/>localization · topics] -.->|motion permission| C
```

The rover runs from a Space ROS core image with no ROS 2 distribution packages; the scorer and
the console are simulation tooling on ROS 2 Jazzy.

## Quick start

Needs an NVIDIA RTX GPU with the container toolkit, Docker Compose v2 and about 40 GB of disk.

```bash
git clone --recursive https://github.com/Open-Space-Systems/astrobot-lab.git astrobot && cd astrobot
./docker/build_omnilrs_base.sh        # Isaac Sim + OmniLRS image
docker compose build astrobot-dev     # tooling image (scorer, console)
scripts/check_core.sh fast            # Space ROS core image: build and test the rover
scripts/run_mission.sh 42 explore_radius --console --eval --core-image
cd ui/astrobot-console && npm install && npm run dev   # console at http://localhost:5173
```

## Docs

- [Running missions](docs/running.md): missions, worlds, evaluation, manual control, checks.
- [Architecture](docs/architecture.md): packages, launch files, nodes and topics, frames, SLAM, ground map, navigation.
- [Extending](docs/extending.md): worlds, mission parameters, new missions, rovers, swapping components.
- [Changelog](CHANGELOG.md).

## Licence

Apache-2.0 ([LICENSE](LICENSE)). OmniLRS is BSD-3-Clause (submodule); other dependencies keep
their own licences.
