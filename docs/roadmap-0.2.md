# Roadmap: Astrobot 0.2

Status: planned (2026-12-26), revised 2026-12-27 after the 0.1 audit
(`research/docs/reviews/2026-12-26-audit-0.1.md` on the development branch). IDs such as `TER-01`
refer to that audit's ledger: every entry is closed by a test in the module named here.

## Goals

0.1 shows the full loop in simulation: localization, terrain, navigation and missions. It got
there with shortcuts:

- Localization leans on continuous RTK-style fixes. GLIM runs with its pose-graph optimisation
  switched off, and the terrain faults if a past pose ever changes.
- The image is the Space ROS base with a ROS 2 Jazzy apt overlay (Nav2, Cyclone DDS, foxglove).
- GLIM brings GTSAM, gtsam_points, CUDA, Boost and OpenCV; Nav2 is used for a small part of what
  it ships.
- The Space ROS lint and static-analysis suite does not run yet.
- The world is easy: a flat 40 m yard, sparse rocks, 30-minute missions.

0.2 targets, in priority order:

1. **Solid SLAM first.** LiDAR-inertial only, with a pose graph, loop closure and fixed landmarks.
   No absolute position fixes in normal operation. Home is a known place the rover can return
   to and re-anchor on, which bounds the error of the whole map.
2. **Space ROS core.** The flight-path packages build on the Space ROS underlay alone and pass its
   lint and static-analysis suite. Requirements are traceable to tests.
3. **Fewer dependencies.** GLIM and all of Nav2 are replaced by in-house C++ that depends only on
   Space ROS packages and Eigen.
4. **Scalable by design.** Per-step compute does not grow with distance travelled; memory grows
   with area visited, not with time; nothing has a mission-length limit.
5. **Harder worlds.** Slopes and craters, denser and larger rock fields, feature-poor stretches.
6. **A more convincing demo.**

**Scope.** The "core" is the flight-path packages. Simulation, evaluation, the Ops console and the
research tooling stay in Python on a separate tooling image and talk to the core over DDS.

**What changes from the first draft of this roadmap.** SLAM moves to the front and is developed
alone, tested on a ladder of progressively harder synthetic conditions before any OmniLRS bag.
Terrain follows on top of it, then navigation. Nav2 stays in place as the known-good reference
until the new SLAM and terrain have passed the 0.1 gates under it, so one thing changes at a time.

## Design decisions

These settle the gaps the audit found. They shape the interfaces, so they are fixed before code.

1. **Two frames, two jobs.** `odom` is continuous and never jumps: the LIO front end owns it, and
   the controller and the local cost window live in it. `map` is globally consistent: the pose
   graph owns `map -> odom`, and the planner and missions live in it. A loop closure moves
   `map -> odom`; it never moves anything the controller is tracking.
2. **The map is a set of submaps anchored to keyframes.** The LIO back end keeps keyframes; each
   terrain patch is stored in the frame of one keyframe. A pose-graph correction moves anchors,
   and the global cost map is recomposed from the patches it affects. Raw points are never
   re-projected. This is what lets the terrain accept corrections (`TER-04`) and what lets both
   sides page old data out.
3. **Landmarks bind the world.** The pose graph takes three kinds of constraint beyond odometry:
   scan-to-submap loop closures; a *home anchor*; and *natural* landmarks (rocks, observed
   repeatedly). The home anchor is the submap built while the rover sits and first drives at
   its surveyed start pose: it is frozen, it fixes the gauge of the map, and matching against
   it on return is the closing constraint. So "home" means the same place at the end of a
   mission as at the start, with nothing added to the world. A built structure at home (a
   lander, marker posts) makes that match stronger and is supported as a surveyed landmark, but
   nothing depends on it.
4. **LIO hands the terrain what it needs.** The front end already deskews every sweep. It
   publishes the deskewed sweep with its pose and keyframe id as one message, in-process. The
   terrain no longer keeps its own pose timeline, ledger and deadline (`TER-02`, `TER-03`,
   `TER-12` disappear with the code that caused them).
5. **Corrections travel as deltas.** A revision lists only the keyframes whose pose changed. Message
   size, ledgers and queues are bounded and tested over hours (`GLX-02`).
6. **Absolute fixes are optional, never required.** The graph accepts an absolute-position prior
   as one more factor, for hardware that has one. No gate, no start-up step and no health check
   depends on it. The 0.1 continuous-fix mode survives only as a regression instrument in the
   tooling image.
7. **Cameras are a later option, with the door left open.** Landmark observations enter the graph
   through one message type (`LandmarkObservation`), whatever sensor produced them. A visual
   front end could feed it later without touching the back end. 0.2 does not build one, unless
   the SLAM ladder shows LiDAR-inertial cannot meet its targets (see "Decision points").

## Architecture target

```mermaid
flowchart LR
  S[Sensors<br/>LiDAR · IMU] --> FE[astrobot_lio front end<br/>IESKF · local map · odom]
  FE -- registered sweep + keyframe --> T[astrobot_terrain<br/>patches per keyframe<br/>slope · step · roughness]
  FE --> BE[astrobot_lio back end<br/>pose graph · loop closure · landmarks]
  BE -- keyframe corrections --> T
  BE -- map->odom --> LOC[astrobot_supervisor<br/>supervisor · health]
  T -- global cost, map --> P[astrobot_planning<br/>global path]
  T -- local cost, odom --> C[astrobot_control<br/>path tracker · limits · mux]
  X[astrobot_exploration<br/>missions + executor] --> P
  X --> C
  P --> C
  LOC -. motion permission .-> C
  C --> R[Rover]
```

- **Retired** (kept as references on the development branch): `astrobot_glim_extensions`, the
  `glim` and `glim_ros2` submodules, `nav2.yaml` and the behaviour trees, and every `nav2_msgs`
  dependency.
- **`astrobot_interfaces`** gains actions (`ComputePath`, `FollowPath`, `NavigateTo`) and messages
  (`RegisteredSweep`, `KeyframeCorrection`, `LandmarkObservation`, `LioStatus`, `PathWithLimits`,
  `TerrainInfo`).

## Scalability rules

Every core module is held to these, and each has a test:

- Fixed-capacity containers on the hot path; the steady-state loop allocates no memory.
- Per-sweep and per-tick cost independent of distance travelled and of mission time.
- Old data is paged out, not dropped silently: local map voxels by LRU, keyframes by graph
  sparsification, terrain patches and cost tiles by distance, each to bounded storage.
- A correction costs work proportional to what it moves, spread over ticks under a budget.
- Soak test: a synthetic 2 km, 3-hour run with flat memory after the first hour and no
  time-limited component.

## Modules

Each module lists its implementation, its tests and, where it applies, its targets.

### M0. Foundation: images, checks, test worlds, baselines

Everything else depends on this module, so it comes first. It is kept small: only what the SLAM
work needs is built before SLAM starts; the rest lands when its first user does.

**Implementation**

- **Core image** (`docker/core.Dockerfile`): the Space ROS base pinned by digest, plus the
  workspace. No apt ROS packages. Eigen and nlohmann-json are checked against Space ROS rosdep,
  and vendored if missing. Sources pinned by commit; the installed package list is recorded per
  release (`OPS-04`).
- **Tooling image** (`docker/tools.Dockerfile`): ROS 2 Jazzy, for the simulator bridge, evaluation,
  the console, research, and the reference stacks (GLIM, Nav2). It adds `rosbag2`, which neither
  underlay has today.
- **Transition.** Until navigation is replaced, the 0.1 dev image keeps running the full stack.
  The core image is the build and test target for each package as it becomes Space ROS clean.
- **Checks** (`scripts/check.sh`):
  - *fast*, on every change: build, unit tests, and the Space ROS `ament_lint_auto` with SARIF
    output;
  - *full*, nightly and before a release: cppcheck, clang-tidy, Cobra and IKOS on the core
    libraries.
  - It fails closed: an explicit package list, a minimum test count per package, and a failure
    when results are missing (`OPS-01`).
  - Toolchain repairs found by the audit: `ament_copyright` crashes on Python 3.12; cppcheck
    needs a gtest configuration; the Cobra binary is missing from the image.
  - Code conventions: header guards instead of `#pragma once` (16 headers), include order and
    include-what-you-use (about 110 cpplint findings). uncrustify is already clean.
- **Requirements:** each core package gets a `requirements.yml` with IDs such as `LIO-012`. Tests
  name the IDs they cover, and a trace check fails on any requirement without a test. The audit
  ledger and the 0.1 lessons enter here.
- **Synthetic world (`astrobot_sim_lite`, C++, Eigen only, not a flight package).** One world
  model with two uses:
  - *sensor level*, for SLAM and terrain: a height field with rocks, craters and landmarks; a
    ray-cast LiDAR with the scan pattern, range noise and dropouts of the simulated sensor; an
    IMU with bias, noise and lunar gravity; exact ground truth. Deterministic from a seed, and
    faster than real time.
  - *closed loop*, for planning, control and missions: a kinematic skid-steer rover with slip on
    the same world, no Isaac Sim.
- **Node test harness:** fake clock, fake action servers and message recorders, so every ROS node
  gets tests. No node has one in 0.1.
- **Fixture bags and replay benchmark** (after the synthetic ladder, before online runs): bags per
  seed from OmniLRS, and a replay that records CPU, RSS, latencies, ATE and RPE, and false and
  missed obstacle rates.
- **0.1 baseline:** the benchmark run on the 0.1 stack. Its numbers are the reference for 0.2.
- **Run scripts:** boot detection from a log file, a preflight that refuses to start over a
  running stack, teardown that waits for exit, an exit status that separates FAIL from a crashed
  evaluation (`OPS-02`, `OPS-03`, `OPS-05`, `OPS-08`).

**Tests**

- The core image builds with no Jazzy packages (a scripted `dpkg` check).
- `check.sh fast` passes on `astrobot_interfaces` and one existing core package; a deliberately
  empty test run fails it.
- The synthetic LiDAR reproduces a recorded OmniLRS sweep of a known scene within sensor noise.
- A straight synthetic drive is replayed end to end, and a kinematic mission completes.

### M1. astrobot_interfaces

**Implementation**

- `RegisteredSweep`: deskewed points in the body frame, the `odom` pose, stamp, keyframe id.
- `KeyframeCorrection`: epoch, revision, and only the keyframes whose `map` pose changed.
- `LandmarkObservation`: landmark id or descriptor, position in the body frame, covariance, kind.
- `LioStatus`: degeneracy per direction, covariance, residuals, landmark and closure counts.
- Actions `ComputePath`, `FollowPath`, `NavigateTo`; messages `PathWithLimits`, `TerrainInfo`.
- `LocalizationStatus` and `ResetMap` stay. `SlamRevision`, `SlamObservation` and
  `GetSlamSnapshot` are retired with GLIM.
- Remove `nav2_msgs` from every package as its user is replaced.

**Tests**

- The interfaces build with rosidl and pass the Space ROS lint.
- A field-contract test shared by core and tooling, including the status and event JSON that the
  evaluation and the console read.
- Size bounds: a correction after a 2 km loop closure fits the declared maximum.

### M2. astrobot_lio (new; replaces GLIM, gtsam_points, GTSAM, CUDA and OpenCV)

The first thing built and the most deeply tested. Nothing else starts until its front end passes
the synthetic ladder.

**Implementation**

- **Front end, LiDAR-inertial only:**
  - an iterated error-state Kalman filter in the style of FAST-LIO2, Eigen only;
  - IMU propagation with gravity as a parameter (lunar in the sim, `LSN-01`), roll and pitch
    initialised from the stationary accelerometer;
  - per-point deskew from the native 60 Hz returns;
  - point-to-plane updates against a voxel-hash local map with fixed capacity and LRU eviction;
  - degeneracy handling: the weakly observed directions are detected from the update's
    information matrix and held by the IMU and by zero-velocity updates when stationary,
    instead of being filled by a confident wrong match (`LSN-02`);
  - outputs `odom -> base`, `RegisteredSweep`, and keyframes chosen by distance, rotation and
    overlap.
- **Back end, pose graph:**
  - an in-house SE(3) Gauss-Newton / Levenberg-Marquardt solver on Eigen sparse Cholesky, with
    robust kernels and incremental re-linearisation of the affected part only;
  - odometry factors between keyframes, with covariance from the filter;
  - loop closure: candidates by proximity and by landmark constellation, verified by
    scan-to-submap ICP and a consistency check before acceptance. A rejected candidate costs
    nothing; a wrong accepted one is the failure this check exists to prevent;
  - graph sparsification beyond the active window, so the solve stays bounded.
- **Landmarks:**
  - *home anchor:* the frozen submap of the start area at its surveyed pose. Its factor fixes
    the gauge. On return the rover is matched against it (scan-to-submap, seeded by the rock
    constellation around home), which closes the loop. The start area must therefore be mapped
    well before leaving: the mission begins with a short look-around;
  - *fixed structures,* optional: an object of known geometry at a surveyed pose enters as a
    landmark with a prior. Used where the world has one; no test or gate requires it;
  - *natural:* rocks segmented from the sweep above local ground, tracked across keyframes,
    promoted to landmarks once observed consistently. On feature-poor ground they are the
    features. Association is by constellation geometry, with the same verification as closures;
  - both arrive through `LandmarkObservation`, so another sensor can feed the graph later.
- **Optional inputs,** off in the default configuration: an absolute-position prior; wheel
  odometry as a body-velocity measurement. Each fused at its own stamp, one measurement at a
  time, with no need for a later one to arrive (`GLX-01`, `GLX-05`). Heading, where an input has
  it, uses a true heading model that is exact on slopes (`GLX-04`).
- **Outputs:** `map -> odom`; `KeyframeCorrection` deltas; `LioStatus`.
- **Runtime:** an in-process lifecycle node. Reset is a non-blocking service. A recoverable solver
  failure skips the update and is reported; an unrecoverable one stops the node cleanly
  (`GLX-03`, `LOC-04`, `LOC-07`). The steady-state loop allocates no memory.

**Test ladder.** Each level must pass before the next is attempted. Levels 1 to 3 run in CI on the
core image, from `astrobot_sim_lite`, with exact ground truth.

- **L0, mathematics:** IMU propagation against analytic trajectories; every Jacobian against
  numeric differentiation; deskew on synthetic sweeps; the solver recovering perturbed synthetic
  graphs; voxel-map capacity and eviction; the allocation counter on the hot loop.
- **L1, front end on easy ground:** a flat field with rocks, straight lines, arcs, turns in place,
  stops. Then sensor noise, IMU bias and dropouts, one at a time.
- **L2, front end where it is hard:** a featureless plain; a long gentle slope; a crater traverse;
  fast turns; a step change in IMU bias; a sweep with half its points missing. The pass
  condition includes the status: degeneracy must be reported when it exists.
- **L3, back end:** loops of 50, 200 and 1,000 m with return to home; home anchor matched only at
  the start and the end, on a home area with few rocks and with many; natural landmarks only; a planted false loop-closure candidate that
  must be rejected; a reset mid-run; the 2 km, 3-hour soak.
- **L4, OmniLRS bags:** the fixture bags of seeds 42, 411 and 7 and of the new worlds, against
  ground truth and against GLIM on the same bags.
- **L5, online:** in Isaac Sim under the 0.1 navigation stack, flat seeds first.

**Targets** (LiDAR-inertial only, no absolute fixes)

- Front-end drift at most 1 % of distance travelled on L1, and at most 2 % on the L2 worlds with
  degeneracy reported.
- After a loop closed at home: home position error at most 0.10 m on loops up to 1,000 m.
  Trajectory error (ATE) at most 0.15 m RMS on loops up to 200 m; on a single 1,000 m loop,
  closed only at home, at most 0.60 m RMS (measured 0.45 m: the home error is what matters
  there, decided 2026-12-27).
- No accepted false loop closure in any ladder run.
- At most one CPU core at 1× real time; flat memory on the soak.

### M3. astrobot_supervisor (localization supervisor)

**Implementation**

A new package: the GLIM-era `astrobot_localization` stays untouched beside it until Gate 1 and
is then removed.

- Host `astrobot_lio` in the supervisor's process, on a thread of its own, and bring it up
  through its lifecycle transitions without blocking the supervisor (`LOC-04`, `LOC-07`).
- **Health from the estimator itself,** not from agreement with a fix: its state, degeneracy,
  filter uncertainty, and the distance since the last closure. These feed an error budget, an
  estimate of the position error in the map; motion permission follows it (`LOC-01`).
- **Start and restart without fixes** (`LOC-02`): start from the surveyed home pose with the
  rover stationary. A loss mid-mission is mended by the estimator: it restarts its odometry
  standing still and keeps the map; the supervisor holds motion meanwhile, and treats the new
  run as untied until a closure ties it to the map. The supervisor never discards the map on
  its own: only the operator's reset builds a new estimator.
- **Recovery behaviour:** when health degrades the supervisor asks the mission for a move before
  it holds motion (`SUP-01`): look around when the estimator is degenerate or a restarted run
  is untied, return to known ground when the error budget passes its first limit. Motion stays
  permitted for that move. It is held when the budget is spent, on a terrain fault, and while
  the estimator has no pose.
- State machine repairs: every wait has a timeout and says what it waits for; all timeouts are
  on the simulation clock; no sensor data, a terrain fault and a paused clock hold motion but
  are not faults and use no restart budget; the budget counts odometry restarts per time window
  (`LOC-05`, `LOC-06`, `LOC-09`). A fault is left only by the operator's reset (`SUP-02`).
- A terrain fault reaches the supervisor with its reason (`LOC-08`).
- TF: `map -> odom` from the estimator with each pose, never while it has none, no repeated
  stamps (`LOC-10`).
- Test hooks leave the production class (`LOC-15`).

**Tests**

- Scripted tests of every decision, including the fault paths the audit found untested. The 0.1
  gtests covered fix gating and output relaying, which no longer exist.
- State-machine cases: start at home, restart away from home, degraded then recovered by a
  landmark, degraded then held.
- Node tests on the harness, the supervisor hosting the real estimator on the synthetic world:
  a LiDAR outage (motion held, odometry restarted, relocalised on the kept map, motion
  resumes), a terrain fault, the operator's reset, teardown.
- The mission obeying a recovery request in closed loop is tested with the mission executor
  (M7).

### M4. astrobot_terrain (patches, relief, compute)

Starts once M2 passes L3, so it is built on poses that can be trusted and corrected.

**Implementation**

- **Patches anchored to keyframes.** Each patch holds layered evidence around its keyframe, in that
  keyframe's frame, built from `RegisteredSweep` messages. The pose timeline, ledger and
  receipt scheduler are removed.
- **Composition instead of overwrite.** Cost is computed from the evidence of all patches that
  cover a cell, every time a tile is composed. A cell seen as ground from afar and as a drop-off
  from near is a drop-off; a lethal shadow whose obstacle was re-observed as ground is retracted;
  a rock out of view behind the rover stays lethal because its evidence is still there
  (`TER-01`, `TER-05`, `LSN-06`).
- **Corrections.** A `KeyframeCorrection` moves anchors; the tiles they touch are recomposed under
  a per-tick budget, nearest to the rover first.
- **Two outputs, two frames.** `terrain/local_cost`: a window around the rover in `odom`, for the
  controller, never disturbed by a correction. `terrain/cost` and `terrain/exploration_map`:
  tiles in `map`, for the planner and missions.
- **Traversability on relief:** the obstacle test moves from "0.08 m above local ground" to slope,
  step and roughness relative to a fitted local plane.
  - Tilt-aware, using the gravity estimate from LIO.
  - Hard limits: slope up to 15°, step up to 0.10 m. Below the limits, cost is continuous.
  - Crater rims count as negative obstacles: unknown ground beyond a drop is hazardous.
  - Unknown under the unpadded body is free; an obstacle's unknown flank is lethal (`LSN-04`).
- **Evidence decay,** tuned once SLAM is clean: with consistent poses, evidence can live longer
  and the gates can tighten. Lifetimes, thresholds and the inflation taper become documented
  parameters with one owner; the hard-coded 1 m taper goes (`TER-06`, `TER-13`, `TER-14`).
- **Bounded memory:** patches and tiles allocated on demand from fixed pools and paged out by
  distance. No silent clipping at a map edge (`TER-17`).
- **Code health:** one validated configuration checked at construction (`TER-09`); no compile-time
  variants; one native vote path; the reset and fault paths defined and tested (`TER-07`,
  `TER-08`, `TER-10`, `TER-18`); mount rotation honoured (`TER-16`).
- **Compute:** a fixed thread pool sized for the real grid (today's OpenMP regions never activate,
  `TER-11`), preallocated buffers, vectorised hot loops.

**Tests**

- **Direct tests of the layered model** on synthetic height fixtures: planes at 5, 10, 15 and 20°,
  a crater bowl with a rim, a step, a rock field. Each one's expected costs and lethal cells are
  recorded with a requirement. Written first, against the 0.1 code, to pin its behaviour.
- **Composition rules:** the downgrade, retraction and rock-behind-rover cases above.
- **Corrections:** a correction moving ten keyframes by 0.2 m; a 1,000 m loop closure; the map
  after correction matches a map built from the corrected poses directly.
- **Flat-world parity with 0.1** on the existing fixture. Differences are allowed only where they
  are intended and listed.
- **Benchmark:** false and missed obstacle rates against ground truth; CPU and RSS on a 100 m map;
  the allocation counter; the soak.

### M5. astrobot_planning (new; replaces Smac 2D and the global costmap)

**Implementation**

- A* on the terrain cost tiles in `map`, slope-weighted, with a full-area check of the padded
  footprint along the path and at the goal (`LSN-05`, `LSN-08`). Clearance at least the
  circumscribed radius, 0.737 m (`LSN-03`).
- Path smoothing, then a speed limit for each segment from slope and roughness.
- Incremental re-planning when cost changes or a correction arrives, with a bounded time per call.
- A `ComputePath` action server, plus a precheck API (path cost, unknown fraction) judged on the
  same map the path is planned on (`EXP-17`).
- Hierarchical search over tiles for long goals, so planning time does not grow with map area.

**Tests**

- **Unit:** optimal paths on hand-built grids, footprint clearance, a bound on planning time.
- **Comparison with Smac 2D** on recorded 0.1 costmaps (Smac stays in the tooling image). Path length
  and cost within 5 %, at least 3× faster.
- **Closed loop** in `astrobot_sim_lite`, including a re-plan after a map correction.

### M6. astrobot_control (replaces MPPI, the velocity smoother and the local costmap; keeps the mux)

**Implementation**

- **Path tracker:** an in-house sampling controller (MPPI-lite) for the skid-steer rover, in
  `odom`, with a fixed sample count and preallocated buffers. Rollouts are collision-checked on
  `terrain/local_cost` with the full padded footprint.
- **Limits, at or after the permission gate:** acceleration and jerk limits and slope-dependent
  speed caps apply to the final command, so a release from a hold ramps up (`CTL-01`). One set
  of limits, shared by mux and controller (`CTL-04`): 0.18 m/s, 0.8 rad/s, 0.25 m/s², 1.0 rad/s²
  as in 0.1.
- **No motion into unobserved space:** reversing and turning are checked against what has been
  observed, and in-place turns are capped where the base skids (`LSN-07`, `LSN-13`).
- **Recoveries** inside the controller: backing up, rotating in place, waiting.
- **Mux:** the heartbeat timeout becomes a parameter in the right clock; the e-stop is latched and
  has a publisher (`CTL-02`, `CTL-03`).
- A `FollowPath` action server whose goal tolerance is consistent with the mission's visit
  margin (`EXP-10`).

**Tests**

- **Unit:** rollout dynamics; each cost term; a fixed seed reproduces the same command; the
  allocation counter; the ramp after a hold; the latched e-stop.
- **Node tests** on the harness for the mux and the tracker.
- **Closed loop** in `astrobot_sim_lite`: tracking error and clearance distributions, including on
  15° slopes and across a `map -> odom` correction mid-path.
- **Timing:** control-loop jitter at 20 Hz of at most 5 ms on the target CPU.

### M7. astrobot_exploration (missions plus a navigation executor; replaces the BT navigator)

**Implementation**

- **Executor:** plans, follows, monitors progress, then recovers or re-plans, calling `ComputePath`
  and `FollowPath` directly. Every action has a watchdog, timeouts scale with distance, and a
  server that never answers cannot hang the mission (`EXP-01`).
- **Return home:** staged over long distances, retried, and finished by matching against the home
  anchor, which also closes the loop. Missions start with a look-around that maps the home area (`EXP-02`, `LSN-09`).
- **Frontier exploration that works:** the 0.1 frontier tier can never produce a goal, because a
  frontier must touch a cell that clearance excludes (`EXP-03`, `EXP-06`). It is redesigned and
  given behavioural tests; parity with the Python reference stops being the acceptance test.
- **Localization-aware missions:** goals are ranked with their value for SLAM as well as for
  coverage (revisiting landmarks, closing loops before uncertainty grows), and the executor
  serves the supervisor's relocalising moves.
- **State in world coordinates,** independent of map size or origin: coverage, resource samples,
  blacklists (`EXP-08`). Poses are validated before they set home or mark a visit (`EXP-09`).
- State-machine repairs: fresh coverage statistics, no rejection livelock, a mission clock that
  starts with the mission, health checks off the heavy thread, bounded lists, exceptions
  contained (`EXP-04`, `EXP-05`, `EXP-07`, `EXP-11` to `EXP-16`).
- Inert parameters and dead code removed (listed in the audit).
- Missions on bigger worlds and relief: `explore_radius` scales and avoids slopes over the limit;
  `sample_return` keeps its goals inside the mapped area (`LSN-10`, `LSN-11`).
- The `MissionStrategy` plugin API stays source-compatible where possible, and the package
  exports its targets so an external plugin can link.

**Tests**

- The existing mission gtests, ported; unit tests for the planner functions that have none.
- **Node state machine** on the harness: blocked path, controller failure, silent server, re-plan,
  recovery limits, localization hold and resume, budget and return.
- **Missions** in `astrobot_sim_lite`: coverage and return on flat, crater, dense and 100 m
  fixtures; a return from 60 m.

### M8. astrobot_bringup

**Implementation**

- One `mission.launch.py` with no Nav2 nodes, and a small in-house lifecycle manager that orders
  startup by readiness, not by timers (`OPS-07`).
- **One source of truth** for robot geometry and frames: every node reads `robot.yaml`; a test
  fails on a second definition (`CFG-01`). The 1 cm disagreement between chassis and footprint is
  resolved.
- A config file per module: `lio.yaml`, `terrain.yaml`, `planning.yaml`, `control.yaml`. Namespace
  and `use_sim_time` reach every node from the launch arguments (`OPS-06`).
- Presets for worlds.

**Tests**

- A launch smoke test in the core image.
- A parameter-schema test: every declared parameter is documented, has a range, and none goes
  unused.
- Space ROS lint on the launch files and YAML.

### M9. Worlds and evaluation (simulator, astrobot_sim, astrobot_eval; tooling image)

Changes to the simulated world are made with care: each new world is surveyed before it is used.

**Implementation**

- **Worlds:**
  - no home structure is required. One variant adds a simple fixed object at home (placed like
    the fixed demo rocks of the October captures), to measure what a structure would add;
  - lunar-yard variants with craters and slopes up to 20°, so part of the terrain is beyond the
    rover's limits;
  - denser rock distributions, and a feature-poor stretch between rock fields;
  - a 100 m yard.
  - Rocks stay non-instanced, so the RTX LiDAR can see them (`LSN-14`).
- **Evaluation:**
  - ATE and RPE, drift per distance, home error after closure, closure and landmark counts;
  - map consistency: the composed terrain against ground-truth height and rocks;
  - slope-limit violations and tip-over margin;
  - rock contacts on relief, against local ground, with the body at its true length and no
    whole-run exemption for a spawn rock (`EVAL-03`);
  - mission time and path efficiency.
  - Verdict repairs: no status means no pass; validity independent of wall time; one meaning per
    metric (`EVAL-01`, `EVAL-02`, `EVAL-04`, `LSN-12`).
- **Diagnostics** on sim time, with progress tracking that works at rover speed (`SIM-01`).
- **0.2 test suite, all without absolute fixes:**
  - flat seeds 42, 411 and 7;
  - three crater and slope seeds;
  - two large, dense seeds;
  - one long loop with a feature-poor stretch.

**Tests**

- Evaluation unit tests on synthetic trajectories.
- A world survey per new seed: home is reachable, every rock is visible to the LiDAR, the home
  area has enough structure for the anchor match from its approach directions.
- The full suite runs from the gate runner.

### M10. Console and demo

**Console**

- New views: LIO status and uncertainty, landmarks and loop closures, the slope cost layer,
  planner and controller state.
- An e-stop control wired to the latched mux input.
- The backend binds to localhost by default, with an opt-in flag to expose it; goal inputs are
  validated; shared state is locked (`UI-01`, `UI-02`, `UI-03`).

**Demo**

- A long mission on a large cratered yard with no position fixes: out, around, and home, with the
  loop closing on screen.
- A split view centred on the rover's own map; ground truth appears only in a clearly labelled
  evidence cut.
- A side-by-side benchmark of 0.1 and 0.2: accuracy without fixes, and CPU.
- Produced with the existing capture and editing pipeline on the development branch.

## Order of work

One thing changes at a time, and each stage ends on a gate.

1. **Stage 0, foundation:** the part of M0 that SLAM needs (core image, fail-closed checks,
   requirements trace, synthetic world at sensor level, node harness) and the M1 messages that
   SLAM and terrain share. Gate: M0 tests pass.
2. **Stage 1, SLAM:** M2 up the ladder L0 to L3, then M3. Then fixture bags and the replay
   benchmark, L4, and L5 online under the 0.1 terrain and Nav2 (through an adapter that feeds the
   0.1 terrain its old contract). Gate: ladder targets met; flat seeds pass without absolute
   fixes; GLIM is removed.
3. **Stage 2, terrain:** M4 on synthetic fixtures, then bags, then online under Nav2. Cost and
   decay are tuned here. Gate: flat seeds no worse than 0.1; correction tests pass; the 0.1
   terrain pipeline is removed.
4. **Stage 3, navigation:** M5, M6, M7, M8 in `astrobot_sim_lite` closed loop, then online. Gate:
   flat seeds pass; Nav2 is removed; the core image holds the whole flight path.
5. **Stage 4, worlds:** M9, then tuning against the full 0.2 suite.
6. **Stage 5:** M10, docs and release.

## Decision points

Taken on measured results, not in advance:

- **After L2:** if the front end cannot hold 2 % drift on feature-poor ground with degeneracy
  reported, add wheel odometry to the default configuration. It is already an optional input.
- **After L3 and L4:** if natural landmarks and scan closures do not give reliable loop closure on
  feature-poor loops, choose between artificial landmarks (a home structure, waypoint markers
  dropped or pre-placed) and a visual landmark front end feeding `LandmarkObservation`. The visual option
  costs compute and a camera pipeline in the core; it is taken only if the cheaper one fails.
- **After Stage 2:** how long terrain evidence may live, from measured map consistency.

## Release criteria

- The core image contains no Jazzy or apt ROS packages.
- `check.sh full` is clean: no lint or SARIF errors, no cppcheck, clang-tidy or Cobra errors, and
  every IKOS finding triaged.
- Every requirement traces to a passing test, and the audit ledger has no open entry.
- The 0.2 suite passes with no absolute fixes: flat-seed mission results no worse than 0.1, and
  new seeds meet their pass criteria with no rock contacts.
- SLAM: the M2 targets on the synthetic ladder and on the fixture bags, and no accepted false
  loop closure in any suite run.
- Benchmarks against the 0.1 baseline:
  - total core CPU of at most 2 cores and RSS of at most 1.5 GB at 1× real-time replay;
  - control-loop jitter of at most 5 ms;
  - flat memory on the 3-hour soak.
- Demo and docs updated; the README stays a compact landing page.

## Verification

- **Every change:** `scripts/check.sh` (fast), unit tests tagged with requirement IDs, and the
  synthetic ladder or closed-loop missions for the module touched.
- **Each module milestone:** the replay benchmark on the fixture bags, against the reference
  implementations kept in the tooling image (GLIM, Smac 2D, MPPI) and the 0.1 baseline.
- **Each stage gate:** the Isaac Sim seeds through the gate runner, a short confirmation run
  first, without extra recorders or load during behaviour runs.
- **Before release:** `check.sh full`, the soak, and the complete 0.2 suite on a freshly built
  image.
