# Astrobot 0.2: what was built, how it runs, how to look at it

The companion of `roadmap-0.2.md` (the plan). This file is the record: read it first, then the
roadmap for the reasoning behind a module, and `implementation/0.2-progress.md` for the dated log
with every number and dead end. `reviews/2026-12-26-audit-0.1.md` is the ledger of 0.1 defects
the requirement IDs (`TER-01`, `CTL-04`, ...) come from.

Everything here is simulation. Nothing has run on hardware.

## 1. The system in one page

```
OmniLRS v4 / Isaac Sim 6.2 (container astrobot-sim)
  /astrobot_0/imu_physics 60 Hz, /astrobot_0/lidar_selected/points 10 Hz, /gt/* (truth), <- cmd_vel

Rover = Space ROS core, C++ (container astrobot-rover, or astrobot-dev), namespace astrobot_0
  astrobot_supervisor/localization_supervisor   hosts astrobot_lio, grants motion (localization/status)
    astrobot_lio        LiDAR-inertial odometry + keyframe pose graph + loop closure, no position fix
                        lio/odom, lio/registered_sweep, lio/keyframe_correction, lio/status
  astrobot_groundmap    keyframe-anchored elevation patches -> ground, relief, cost
                        groundmap/local (20 m window, odom frame), groundmap/tiles (map frame)
  astrobot_planning     planner on the cost; compute_path service, navigate_to action
  astrobot_control      path_tracker (follow_path -> cmd_vel_nav), command_mux (-> cmd_vel)
  astrobot_supervisor/system_monitor   topic rates and node presence -> system/health (report only)
  astrobot_exploration  mission manager, pluginlib strategies (explore_radius, sample_return, teleop_click)
  astrobot_lidar_driver rtx_lidar_driver (only with the RTX LiDAR)

Simulation tooling = ROS 2 Jazzy, Python and two small C++ nodes (container astrobot-dev)
  astrobot_sim          sim_tooling.launch.py: gt_diagnostics, groundmap_nav2_adapter (grid views)
  astrobot_localization lio_adapter (slam/pose_corrected), map_to_odom_tf
  astrobot_eval         mission_eval (verdict), score_contacts
  astrobot_ui_backend   console backend; frontend in ui/astrobot-console
```

Design choices that matter when changing anything:

- **No absolute position.** The map origin is where the rover starts. Home accuracy comes from
  loop closure against the keyframes around home.
- **Two frames.** `odom` never jumps: the tracker and the 20 m window live there. `map` is
  corrected by the pose graph: the planner and the mission live there. A correction changes only
  `map <- odom`, carried by `lio/keyframe_correction` (transient local).
- **No stored point cloud.** Each registered sweep is folded into small elevation patches tied to
  keyframes. A loop closure moves keyframes, the patches follow, the tiles are recomposed.
  Memory is bounded by a ceiling (farthest patches go first).
- **Cost** per 0.1 m cell: 0..99, 100 lethal, 255 unknown, with a reason (step, slope, drop).
  `step_free` 0.05 m, `step_lethal` 0.07 m, `slope_free` 10 deg, `slope_lethal` 15 deg,
  `drop_lethal` 0.10 m. The 7 cm line is the measured belly limit (13.2 cm crossed, wedged at
  14.5 cm) minus five standard deviations of the measured rock-height error (1.2 cm).
- **Everything on the ROS clock.** No wall timers in the rover. The simulator runs at 0.3 to 1.0
  of real time.
- **Noise models before gates** (user direction): when the estimator misbehaved, the fix was the
  sensor noise setting, reproduced in the synthetic world, not a threshold.
- **Fundamental fixes before watchdogs** (user direction): the system monitor reports; nothing
  subscribes to it.

## 2. Repository layout

| Path | What |
|---|---|
| `astrobot-lab/src/astrobot_*` | The packages (table in `docs/architecture.md`) |
| `astrobot-lab/src/astrobot_launch` | `rover.launch.py` / `.xml`, `config/robot.yaml` |
| `astrobot-lab/src/<pkg>/launch` | Every package with a node: its own `.launch.py` and `.launch.xml` |
| `astrobot-lab/src/<pkg>/requirements.yml` | Requirements; a test carries `// Covers: <ID>` |
| `OmniLRS` (submodule) | Fork branch `astrobot/v4-isaac62` = upstream v4.0.0 + our port |
| `docker/`, `docker-compose.yml` | Images: simulator, `astrobot-dev` (tooling), `astrobot-core` (rover) |
| `scripts/` | `run_mission.sh`, `check.sh`, `check_core.sh`, `analyze_core.sh`, Cobra gate |
| `ui/astrobot-console` | Web console (Vite/React) |
| `docs/` | Public docs: architecture, running, extending, media |
| `research/` | Development only (cut from `main`): this file, tools, legacy code |

Package questions that came up:

- **astrobot_launch** is the former `astrobot_rover` (and takes the name the former
  `astrobot_bringup` was meant to get). It depends on core packages only, so it builds in the
  Space ROS image. The tooling launches moved into the tooling packages that own the nodes.
- **astrobot_eval vs astrobot_testing.** `astrobot_eval` scores a simulated mission against
  ground truth (Python, Jazzy). `astrobot_testing` is a C++ header library for unit and node tests
  of the core (recorder, harness, scripted action server). They share nothing.
- **astrobot_sim vs astrobot_sim_lite.** `astrobot_sim` is tooling beside Isaac Sim (ground-truth
  diagnostics, occupancy-grid views). `astrobot_sim_lite` is the synthetic world the core's tests
  run on (terrain, rocks, sweeping LiDAR, IMU with bias and wheel jolts, exact truth).
- **astrobot_localization** is two tooling nodes left over from 0.1's supervisor package. They
  go when the scorer and console read `lio/odom` directly.

## 3. Running

Containers: `astrobot-sim` (simulator, started per run), `astrobot-dev` (tooling, always up),
`astrobot-rover` (core image, compose profile `rover`). ROS domain 177, Cyclone DDS.

```bash
scripts/check_core.sh fast            # builds astrobot-core image if absent, build-core/install-core, tests, lint
scripts/check.sh fast                 # same workspace in astrobot-dev (build/, install/), plus launch-file checks
scripts/run_mission.sh <seed> <explore_radius|sample_return|teleop_click> [--eval] [--console] [--camera] [--core-image] [name:=value ...]
```

- `--core-image` runs the rover from `install-core` in `astrobot-rover`; without it the rover runs
  in `astrobot-dev`. Results have been the same; release runs used `--core-image`.
- Environment switches (read by `docker-compose.yml`): `OMNILRS_ENVIRONMENT=lunaryard_40m |
  lunaryard_40m_rough`, `OMNILRS_NAV_LIDAR=physx | rtx`, `OMNILRS_RTX_LIDAR_NOISE=ideal | nominal`,
  `ASTROBOT_OMNILRS_DIR` (another simulator checkout).
- A run writes `runs/<stamp>-seed<seed>-<mission>/`: `mission.log`, `tooling.log`, `sim/`
  (`natural_scene.json` rocks, `clearance_tile.npz` terrain), and with `--eval` `result.json`,
  `eval.json`, `contacts.json`, `record/`.
- Teardown, always: `docker compose stop astrobot-sim && docker compose rm -f astrobot-sim`.
  Never `docker compose down`.
- Rules for a behaviour run: `OMNILRS_GT_TF_ENABLED=false`, no recorder, no camera, nothing else
  loading the CPU (no check or build at the same time).
- Seeds used throughout: 42, 411, 7. A full explore_radius takes 10 to 25 minutes of wall time.

Checks:

| Command | What it proves |
|---|---|
| `scripts/check_core.sh fast` | Core builds and passes its tests on Space ROS alone; Space ROS lint suite. Must print `CORE CHECK PASSED` |
| `scripts/check_core.sh full` | Adds the long SLAM ladder (1 km loop, 2 km soak) and `analyze_core.sh`: cppcheck, clang-tidy, Cobra basic rules with `scripts/cobra_deviations.txt` |
| `scripts/check.sh [fast]` | Everything in the Jazzy tooling container, requirement trace, launch files lint and parse. Must print `CHECK PASSED` |

## 4. Test method (how each module was proven)

The same ladder for every module, cheapest first:

1. **Synthetic world** (`astrobot_sim_lite`, in unit tests): exact truth, sensor noise and timing
   harsher than the simulator. SLAM ladder L1 odometry, L2 hard ground and jolts, L3 loops to
   1 km and a 2 km soak; ground-map accumulation, corrections and memory ceiling; planner and
   tracker in a simulated loop.
2. **Recorded drives** replayed offline: `record_fixture_bag.sh` -> `bag_to_fixture.py` (`.alf`)
   -> `lio_replay` / `groundmap_replay` -> scorers below.
3. **Online** in OmniLRS, first shadowing, then driving, then scored missions.

Scorers and tools (all in `research/tools`, run in `astrobot-dev` unless noted):

| Tool | Use |
|---|---|
| `record_fixture_bag.sh <seed> <seconds> [mission]` | Capture run: raw LiDAR, IMU, truth into a bag. `FIXTURE_DRIVER` runs a scripted drive |
| `bag_to_fixture.py <bag> <out.alf>` | Bag to the compact fixture the replay tools read |
| `astrobot_lio/lio_replay <alf> <csv>` | The SLAM offline. `score_replay.py <alf> <csv>` scores it against truth |
| `astrobot_groundmap/groundmap_replay` | The ground map offline, with the SLAM in the loop or on true poses |
| `terrain_score.py` | Ground thickness, height error, coverage of a map against the simulator's terrain |
| `rock_score.py` | Obstacle calls against the simulator's rocks per height threshold |
| `cost_score.py` | Cost classes on open ground, on rocks by height, under the driven track |
| `groundmap_from_bag.py` | The map an online run built, in the scorers' format |
| `rough_drive.py` | Scripted ground-truth drive over rocks of chosen heights (crossing limits) |
| `rough_report.py` | Tilt, crossings and SLAM error of a rough drive |
| `rtx_lidar_check.py` | RTX LiDAR probe in the simulator image (instancing, noise, timing) |
| `imu_against_truth.py`, `lidar_timing.py`, `error_sources.py` | Sensor-model checks of the simulator |

Most other files in `research/tools` and `research/docs/implementation` are from 0.1 (GLIM,
Nav2, the layered terrain). They are kept for reference and many no longer run.

## 5. Visualization

- **Ops console**: `scripts/run_mission.sh <seed> <mission> --console`, then
  `cd ui/astrobot-console && npm install && npm run dev` (http://localhost:5173). It shows the
  pose and trail, the cost maps (grid views from `groundmap_nav2_adapter`), the path followed,
  mission state and events, and takes click goals in `teleop_click`. Wired to the 0.2 topics but
  not redesigned: the terrain panel shows ground-map figures under 0.1 labels.
- **Videos** (`research/tools/media`):
  1. `capture_hero.sh [seed] [archive dir]`: scored rough-world run with 1080p cameras, regolith
     ground and a recorder. Camera set-up is the JSON in `OMNILRS_DEMO_CAMS`; renderer overrides
     go in `OMNILRS_RENDER_SETTINGS` (JSON of carb settings) and Hydra overrides in
     `OMNILRS_EXTRA_ARGS`. All three are off by default.
  2. `rough_extract.py <run>/demobag <run>/viz`: pulls grids, paths, sweeps and poses out of the bag.
  3. `nav_video.py <run> out.mp4 --speed 8`: two cameras, live cost window with the path, cost of
     everything seen, simulator rocks ringed by how the map classed them. `VIDEO_GAMMA=1.2` for
     regolith footage. `rough_video.py` is the same layout with accumulated LiDAR points instead
     of the cost map.
- **Release films** (`research/tools/media/film`, plan in `research/docs/media-0.2-plan.md`):
  1. `capture_film.sh <hero|explore> [seed]`: one chase camera with depth (`QUALITY=final` 1080p
     15 Hz, `probe` 540p 5 Hz), regolith ground, the core image, a recorder; `hero` sends a fixed
     six-goal route with `demo_goals.py`, `explore` runs scored `explore_radius`. Archives to the SSD.
  2. `film/extract.sh <run>`: `rough_extract.py` in a throwaway container (adds `viz/events.jsonl`
     and `viz/lio_status.json`).
  3. `film.py edits/<film>.json out.mp4 --workers 3`: renders an edit list of shots (simulator,
     LiDAR points, obstacles, cost map, cards) all from the recorded chase camera, so views
     dissolve with the same framing; camera moves (crane to a top view), lower thirds, HUD. The
     simulator grade is in `core.grade` (no gamma lift). `--review "t1,t2" sheet.jpg` renders a
     contact sheet. About 1.5 GB of memory per worker.
  4. `banner.py <run> <t> out.jpg` (README banner) and `release_media.sh` (release encodes,
     posters, `docs/media/hero-0.2.jpg` and `demo-0.2.webp`).
- **Costs measured**: 1080p at 10 and 20 Hz fits the 8 GB GPU (6.4 GB) at about 0.2 to 0.3 of
  real time, against 0.4 at 960x540. The regolith material is the main visual gain.
- **Foxglove**: port 8765 is forwarded from `astrobot-dev`; no 0.2 layout is maintained.

## 6. Results on record

Hardware: Intel Core Ultra 7 165H, RTX 4070 Laptop 8 GB. Full tables are in the progress log.

| Subject | Result |
|---|---|
| SLAM odometry on OmniLRS drives | 0.03 to 0.14 % drift, every sweep tracked, both simulators and both LiDARs |
| SLAM loops (synthetic) | 1 km loop: home 0.013 m after closure (odometry alone 0.28 m), trajectory 0.45 m RMS (accepted by the user) |
| SLAM compute | about 10 to 12 ms per 100 ms sweep, 60 MB, on drives under 60 m |
| Ground map against truth | local height error 1.2 to 1.4 mm, thickness 0.7 to 1.1 mm (SLAM in the loop); 2.2 mm at 10 mm LiDAR noise |
| Ground map budget | 0.1 ms per sweep, 20 m window 2.5 to 18 ms, 2.5 to 9.5 MiB online, 16 MiB ceiling held over 2 km |
| Rocks (rough world, 4 cm threshold) | 12 cm and up 142/142, 8 to 12 cm 54/56, 5 to 8 cm 48/53, under 5 cm mostly unseen; no open ground called obstacle |
| Rock height error | mean -0.1 cm, std 1.2 to 1.3 cm, worst low reading -3.0 cm (noiseless LiDAR) |
| Missed 5 to 12 cm rocks | all farther than 4.6 m from the rover at closest approach (beam spacing) |
| Cost layer on six recordings | no lethal open ground within 4 m of the path; every rock of 13 cm or more lethal |
| Scored missions, rough world, core navigation | seeds 42, 411 and 7 pass explore_radius on 2026-12-30 (coverage 0.75 to 0.77, home 0.11 to 0.77 m, 0 contacts) |
| Hero run (seed 411, rough, core image, recorder on) | PASS, coverage 0.77, home 0.12 m, 37/37 goals, 0 contacts, 107.4 m in 840 s |
| sample_return, flat yard, seed 42, core image | PASS, best sample 0.78, home 0.22 m |

Faults found and fixed on the way (each has a test): IMU wheel jolts tilting the estimator (noise
setting), fixed loop-closure fit limit refusing closures under noise (limit follows the map's own
surface thickness), low flat rocks read as ground (relief from the surrounding plane), re-planning
resetting the tracker's no-progress clock (24-minute stall), rover boxed between rocks (creep back),
planner unable to leave a clearance band, stacked goal tolerances missing home, home taken before
the first map correction.

## 7. Commits (branch dev/v0.2; made on dev/v0.1 and moved, dev/v0.1 is back at the 0.1 release 7931460)

| Commit | Content |
|---|---|
| 308fe73 | Audit ledger, roadmap, core image, fail-closed checks, synthetic world, LIO front end |
| 06e8e92 | Isaac Sim 6.2 set-up, `rtx_lidar_driver`, noise-following closure limit |
| e7e0435, bccd311 | `astrobot_groundmap`: accumulation and ground estimate |
| bab3a3d, ba9c20b | Rough world, relief from the ground plane |
| c81f99f | OmniLRS submodule on v4.0.0 / Isaac Sim 6.2 |
| e24eaca | Cost layer, crossing limits |
| 199b5c3 | Core planner and path tracker |
| 196ec99 | Topic supervisor, mission on core topics, core-only launch |
| 5de75d8 | Supervisor on the ROS clock, analyzers |
| ff2adae | 0.1 stack removed |
| (next) | `astrobot_launch`, per-package launches, console wiring, docs, this file |

The user commits. Prepare a script in `research/scripts/` that stages, shows the list and waits.
`research/scripts/cut_release.sh <tag>` cuts `main` without `research/` and `CLAUDE.md`;
`publish_public.sh` publishes one commit per release.

## 8. Data outside the repository

SSD folder `/media/jacoblambert/6c8aadd0-9332-4357-aea4-437b6aadef261/astrobot-lab`:

| Folder | Content |
|---|---|
| `fixtures/` | Recorded drives (`bag/`, `.alf`, `sim/`). `fixture-seed42-20261228-153133` is the rough-world drive over small rocks |
| `terrain/` | Replay outputs and score tables (`baseline.jsonl`, `groundmap.jsonl`, `rocks/`, `cost7/`, `rough/`) |
| `runs/` | Archived missions. `20261230-172426-seed411-explore_radius` is the hero run (bag, camera frames, `viz/`) |
| `media/` | Videos: `astrobot-0.2-hero-seed411.mp4`, `astrobot-0.2-closeup-seed411.mp4`, earlier ones |
| `runs/20261230-233344-seed411-teleop_click` | Film hero capture: six goals, 6/6, 93 m, 0 contacts |
| `runs/20261231-000237-seed411-explore_radius` | Film explore capture: PASS, 77 % coverage, 0.12 m from home, 0 contacts |
| `film/` | `cache/` (voxel maps per run), `out/` (film masters and frames, `banner.jpg`) |
| `release/v0.2.0/` | Release encodes and posters (`release_media.sh`) |

`runs/` in the repository holds only the run in progress; archive with
`rsync -a runs/<name> <ssd>/runs/ && docker exec astrobot-dev rm -rf /runs/<name>`. The dev
container cannot see the SSD: mount it in a `docker run` when a tool needs it.

## 9. Open at release

- **Requirement ledger**: 72 entries are still `planned` (`scripts/check_requirements.py`); the
  roadmap's release criteria ask for none. Many are 0.1 audit entries whose code is gone and can
  be closed with that reason; nobody has gone through them.
- **Not run**: `check_core.sh full` since the Cobra clean-up and the package moves; flat-yard
  explore_radius and seed 7 from the core image; RTX LiDAR at nominal noise in a scored mission
  with the final thresholds; the per-package launch files beyond lint and parse (only the rover,
  tooling and console launches run in missions).
- **Dev image**: `docker/dev.Dockerfile` builds the slim image (tested as `astrobot-dev:0.2`,
  273 tests); the running container may still be the old image. After switching, delete
  `astrobot-lab/build` and `install` once. `ros-jazzy-nav2-msgs` is still installed there and is
  no longer used by any package.
- **IKOS** is not wired (it needs a driver program per pure library). Cobra's AUTOSAR and MISRA
  rule sets were not attempted.
- **Known limits**: rocks under 5 cm are invisible; loop closure weights are constants (a closure
  on a short drive can leave the map 1 to 2 cm worse than odometry); long loops are proven only
  on the synthetic world; the mission does not act on the supervisor's recovery request; reveal
  goals at start can fail once before the first map tile.

## 10. Next (agreed direction, not started)

1. Mission layer: frontier redesign, look-around at start, recovery requests, mission reading
   only core topics.
2. GUI layer: console on the core's topics directly (`lio/odom`, `groundmap/tiles`), which also
   removes `astrobot_localization` and the grid adapter.
3. Harder worlds and longer courses in OmniLRS (the yard is 40 m), RTX noise as the default.
4. Closure and odometry weights from each fit's own uncertainty.
