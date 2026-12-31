# CLAUDE.md — Astrobot

Single-rover lunar autonomy in simulation: OmniLRS v4 / Isaac Sim 6.2 (lunar yard). The rover is
a Space ROS core in C++: astrobot_lio (LiDAR-inertial SLAM, pose graph) -> astrobot_groundmap
(keyframe-anchored ground map and cost) -> astrobot_planning -> astrobot_control (path tracker,
command mux) -> astrobot_exploration (mission manager, pluginlib strategies), with
astrobot_supervisor (localization and topic supervisors). Scorer and web Ops console are
simulation tooling on ROS 2 Jazzy. Release 0.1 = sim/demo on GLIM and Nav2; 0.2 = the Space ROS
core. README.md, docs/architecture.md, docs/extending.md, docs/running.md describe the system;
research/docs/handover-0.2.md is the record of 0.2 (what was built, how to run and view it);
research/docs/roadmap-0.2.md the plan, research/docs/implementation/0.2-progress.md the log.

## Rules

- The user manages git: never commit, tag, push or branch. Prepare a script instead.
- Branches: `dev/v0.2` holds everything, research and debug tooling under `research/`; `main`
  is cut from it without `research/` (research/scripts/cut_release.sh, run by the user).
  `dev/v0.1` stays at the 0.1 release state (7931460).
- Simulator teardown: `docker compose stop astrobot-sim && docker compose rm -f astrobot-sim`.
  Never `docker compose down` (it would remove astrobot-dev too).
- `OMNILRS_GT_TF_ENABLED=false` for every SLAM/nav run (SLAM owns map -> odom).
- No extra recorders or load in behaviour runs (the eval records in its own node).
- Sim checks are convenience: relax capture/test guards freely and use ground truth; change the
  simulated world (rocks, terrain, LiDAR) only with care.
- Every rover node runs in `astrobot_0`; the map topics are `/astrobot_0/groundmap/*`
  (`terrain/*` are the tooling's occupancy-grid views).

## Layout

- `astrobot-lab/src/` — core (Space ROS, C++): astrobot_interfaces, astrobot_lio,
  astrobot_supervisor, astrobot_groundmap, astrobot_planning, astrobot_control,
  astrobot_exploration, astrobot_lidar_driver, astrobot_launch (rover.launch.py, robot.yaml),
  astrobot_sim_lite and astrobot_testing (test libraries only). Tooling (Jazzy):
  astrobot_localization (lio_adapter, map_to_odom_tf), astrobot_sim (sim_tooling launch, GT
  diagnostics, grid views), astrobot_eval (scorer), astrobot_ui_backend (console launch).
  Each package with a node has launch/<name>.launch.py and .launch.xml; node config is in the
  node's package (astrobot_lio/config/lio.yaml, ...).
- `OmniLRS` (fork submodule, branch `astrobot/v4-isaac62` = upstream v4.0.0 plus our port): the nav
  stream is `src/environments_wrappers/ros2/selected_nav_*.py` (PhysX LiDAR) and `rtx_nav_lidar.py`
  (RTX), profiles in `cfg/sensors/`; worlds `cfg/environment/lunaryard_40m*.yaml`; it writes into
  `OMNILRS_RUN_DIR`.
- `scripts/run_mission.sh <seed> <mission> [--eval] [--console] [--camera] [--core-image]`,
  `scripts/check.sh`, `scripts/check_core.sh [fast|full]`, `scripts/analyze_core.sh`.
- `docker-compose.yml` (astrobot-sim, astrobot-dev = tooling, astrobot-rover = core image),
  `docker/` (images, entrypoints).
- `ui/astrobot-console` — web console (Vite/React).
- `research/` (dev only): `tools/` (capture harness, audits, media), `docs/` (experiment ledger,
  progress), `legacy/` (0.1 reference implementations, COLCON_IGNORE), `scripts/` (commit scripts).

## Build and test

- Tooling container: `docker compose exec astrobot-dev bash`, then
  `source /etc/ros_setup.sh && cd /workspace/astrobot-lab/astrobot-lab && colcon build --symlink-install`.
  `scripts/check.sh` = build + unit tests + requirement trace + linters (must print CHECK PASSED).
- Core image: `scripts/check_core.sh fast` builds and tests the core on the Space ROS underlay
  alone (trees `build-core`, `install-core`) with the Space ROS lint suite (must print CORE CHECK
  PASSED); `full` adds the long SLAM ladder and cppcheck, clang-tidy and Cobra
  (`scripts/cobra_deviations.txt`).
- A core package is formatted with the Space ROS uncrustify (in the core image:
  `ament_uncrustify --reformat src include test`); `// Covers: <ID>` in a test file traces a
  requirement (`scripts/check_requirements.py`).

## Gotchas

- ament_uncrustify removes the `;` after a brace-init in a one-line block
  (`{return {};}` → `{return {}}`): write `return Type{};` or use a multi-line block.
- cpplint 0.11 (Space ROS) takes `<optional>` for a C header: include it first with
  `// NOLINT(build/include_order)`; a NOLINT category it does not know is itself an error.
- Node tests of several packages run at once on one ROS domain: give a node test its own namespace.
- Every timer and timeout of the rover is on the ROS clock (`rclcpp::create_timer(this,
  get_clock(), ...)`), never a wall timer.
- `lio/keyframe_correction` is transient local: a late node still learns map <- odom.
- `use_point_instancer` must stay False in the lunaryard config (instanced rocks are invisible
  to the RTX LiDAR).
- The static analyzers leave files (`*.ctu-info`, `_Autosar_.txt`) where they run: run them
  through `scripts/analyze_core.sh`, which works in temporary folders.
