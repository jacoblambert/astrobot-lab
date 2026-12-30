<a href="https://github.com/Open-Space-Systems/astrobot-lab/releases/tag/v0.1.0"><img src="docs/media/banner.jpg" width="100%" alt="Astrobot 0.1: open-source autonomy for planetary mobility. The rover in the 3D map its SLAM built, rocks in pink, its planned path in magenta."></a>

<p align="center">
  <a href="https://github.com/Open-Space-Systems/astrobot-lab/releases/tag/v0.1.0"><img src="https://img.shields.io/badge/release-v0.1.0-2dd4bf" alt="Release v0.1.0"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-Apache--2.0-blue" alt="Licence: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E" alt="ROS 2 Jazzy">
</p>

Astrobot drives a rover through a rock field in [OmniLRS](https://github.com/OmniLRS/OmniLRS)
(NVIDIA Isaac Sim) with no one at the controls. It localizes with its own LiDAR-inertial SLAM
and no position fixes, maps the ground and its rocks from the LiDAR, plans and drives on that map,
and runs pluggable missions: explore an area, or find a resource and return. The rover's software
is C++ that builds on [Space ROS](https://space.ros.org) alone.

**[Demo video](https://github.com/Open-Space-Systems/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-demo.mp4)** ·
**[Launch deck (PDF)](https://github.com/Open-Space-Systems/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-launch-deck.pdf)** ·
[Docs](#docs)

> [!NOTE]
> 0.2 (in preparation) is a simulation release: nothing runs on hardware yet. The media on this
> page are from 0.1.

<a href="https://github.com/Open-Space-Systems/astrobot-lab/releases/download/v0.1.0/astrobot-0.1-demo.mp4"><img src="docs/media/demo.webp" width="100%" alt="The rover drives between rocks to a gold goal beacon in the simulator; an inset shows its own LiDAR map."></a>
<p align="center"><sub>Six operator goals through a rock field, 6× speed. Click for the full video.</sub></p>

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
scripts/run_mission.sh 42 explore_radius --console --eval
cd ui/astrobot-console && npm install && npm run dev   # console at http://localhost:5173
```

## Docs

- [Running missions](docs/running.md): missions, worlds, evaluation, manual control, checks.
- [Architecture](docs/architecture.md): packages, nodes and topics, frames, SLAM, ground map, navigation.
- [Extending](docs/extending.md): worlds, mission parameters, new missions, rovers, swapping components.
- [Changelog](CHANGELOG.md).

## Licence

Apache-2.0 ([LICENSE](LICENSE)). OmniLRS is BSD-3-Clause (submodule); other dependencies keep
their own licences.
