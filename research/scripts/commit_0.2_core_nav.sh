#!/bin/bash
# Commit the core navigation: astrobot_planning, the path tracker in astrobot_control, their
# interfaces and the temporary bridge to the mission layer. Run by the maintainer after
# commit_0.2_cost_layer.sh (files both batches touch go in with that one); review `git status`
# first. Nothing is pushed.
set -euo pipefail
cd "$(dirname "$0")/../.."
git add research/scripts/commit_0.2_core_nav.sh \
  research/docs/implementation/0.2-progress.md \
  astrobot-lab/src/astrobot_planning \
  astrobot-lab/src/astrobot_exploration/CMakeLists.txt \
  astrobot-lab/src/astrobot_exploration/package.xml \
  astrobot-lab/src/astrobot_exploration/src/exploration_node.cpp \
  astrobot-lab/src/astrobot_exploration/include/astrobot_exploration/mission_planner.hpp \
  astrobot-lab/src/astrobot_exploration/requirements.yml \
  astrobot-lab/src/astrobot_exploration/test \
  astrobot-lab/src/astrobot_control/CMakeLists.txt \
  astrobot-lab/src/astrobot_control/package.xml \
  astrobot-lab/src/astrobot_control/requirements.yml \
  astrobot-lab/src/astrobot_control/include/astrobot_control/path_tracker.hpp \
  astrobot-lab/src/astrobot_control/include/astrobot_control/path_tracker_node.hpp \
  astrobot-lab/src/astrobot_control/src/path_tracker.cpp \
  astrobot-lab/src/astrobot_control/src/path_tracker_node.cpp \
  astrobot-lab/src/astrobot_control/src/path_tracker_node_main.cpp \
  astrobot-lab/src/astrobot_control/test/test_path_tracker.cpp \
  astrobot-lab/src/astrobot_control/test/test_navigation_loop.cpp \
  astrobot-lab/src/astrobot_control/test/test_path_tracker_node.cpp \
  astrobot-lab/src/astrobot_control/include/astrobot_control/command_mux.hpp \
  astrobot-lab/src/astrobot_control/src/command_mux.cpp \
  astrobot-lab/src/astrobot_control/src/command_mux_node.cpp \
  astrobot-lab/src/astrobot_control/test/test_command_mux.cpp \
  astrobot-lab/src/astrobot_control/test/test_command_mux_node.cpp \
  astrobot-lab/src/astrobot_bringup/config/command_mux.yaml \
  astrobot-lab/src/astrobot_interfaces/CMakeLists.txt \
  astrobot-lab/src/astrobot_interfaces/package.xml \
  astrobot-lab/src/astrobot_interfaces/action \
  astrobot-lab/src/astrobot_interfaces/srv/ComputePath.srv \
  astrobot-lab/src/astrobot_interfaces/test/contract.json \
  astrobot-lab/src/astrobot_interfaces/test/test_contract.py \
  astrobot-lab/src/astrobot_bringup/config/robot.yaml \
  astrobot-lab/src/astrobot_bringup/launch/mission.launch.py \
  astrobot-lab/src/astrobot_sim/setup.py \
  astrobot-lab/src/astrobot_sim/astrobot_sim/core_nav_bridge.py \
  scripts/check.sh scripts/check_core.sh \
  research/tools/media/nav_video.py research/tools/media/rough_extract.py
git status --short
read -rp "Commit the staged files -- Enter to commit, Ctrl-C to abort "
git commit -m "0.2: core navigation, planner and path tracker on the ground map's cost

- astrobot_planning (new, core image): CostField and an A* planner on the ground map's tiles,
  0.74 m hard clearance for the rover centre, soft cost to 1.2 m, escape rule for a start
  inside the band; node planner, service compute_path
- astrobot_control: PathTracker (67-target lattice, 3 s rollouts, hard footprint check on the
  local grid), node path_tracker, action follow_path, output cmd_vel_nav; publishes the path it
  follows on follow_path/path
- CTL-14: the rollout uses the rover's measured answer to commands (speed x1.1, turn rate
  x0.45 on the simulated skid steer, robot.yaml) and turns on the spot first when a new path
  starts more than align_angle off the heading. Before this the rover swung 0.5-1.15 m wide
  of new paths and seed 7 grazed two rock outlines
- CTL-15: a path that replaces the one being followed keeps the blocked and no-progress
  clocks; progress is ground covered (0.25 m in 20 s). Before this, re-planning every 6 s hid
  a rover that stood 24 minutes on rough seed 411. The bridge gives a goal up after two
  tracker give-ups; tracker and planner log why they refuse
- CTL-16: a turn on the spot that would sweep the footprint onto a lethal cell is made the
  long way round, else the rover backs off 0.2 m over known ground; the manoeuvre is kept
  between steps and a motion must be of some use (the least turn can no longer win)
- CTL-17: the tracker caps its speed over costly ground, down to half speed on the worst
  crossable cells.
- Goals: a path ends on the goal's own cell when the rover can stand there (it ended up to
  0.35 m short), and the tracker stops within 0.15 m of the path's end (was 0.35 m); a rough
  world return home had ended 0.92 m from home for this reason.
- CTL-18: a control step and a plan allocate nothing (counted in the navigation-loop test);
  a step takes under 2 ms, a plan under 10 ms there.
- CTL-19: with the padded footprint on a lethal cell and no admissible motion, the tracker
  creeps back toward the last pose where the footprint was clear (0.08 m/s at most, 2 cm of
  padding kept); a rover above the speed cap may slow down to it. A rough seed 42 mission had
  stood blocked between two rocks from goal 29 on
- PLN-05: a start inside a rock's clearance band is planned out keeping the clearance it has,
  no longer cell by cell; the old rule had no way out of about 3 % of such places and a rough
  seed 411 mission failed its return home on it. A failed plan logs cells searched and the
  clearance at the start
- Mission node (astrobot_exploration) calls NavigateTo and ComputePath itself: nav2_msgs
  dependency gone, core_nav_bridge out of the launch (nav:=nav2 no longer drives missions)
- EXP-18: a return home that ends away from home is retried up to three times by way of a
  place the rover stood on its way out, each retry further back; node test with a scripted
  navigator (test_exploration_node)
- PLN-11..13: the planner node serves NavigateTo: it plans, hands the path to the tracker and
  plans again on new lethal cost within the clearance of the path ahead, on a map correction,
  at a 6 s period and when the tracker ends a path; it gives up after two tracker give-ups or
  five failed plans. core_nav_bridge only translates the Nav2 actions the mission layer calls
- Command mux (audit CTL-01..04): output ramps within the acceleration limits after any hold
  and stops at once; localization_timeout_sec (0.5 s) in the node's clock, a late permission
  drops no command; control/estop is transient local; one set of limits in robot.yaml for mux
  and tracker; motion permission required by default
- astrobot_interfaces: ComputePath.srv, FollowPath.action, NavigateTo.action
- mission.launch.py nav:=core|nav2 (default nav2); astrobot_sim/core_nav_bridge serves the
  Nav2 actions the mission layer calls (temporary)
- explore_radius on Isaac Sim 6.2 with slam:=lio terrain:=groundmap nav:=core, after CTL-14
  (before CTL-15/16 and at the first cost thresholds): seed 7 PASS (coverage 0.75, home
  0.64 m), seed 42 PASS (0.73, 0.62 m), seed 411 PASS (0.81, 0.48 m); 0 contacts
- Rough world (lunaryard_40m_rough, 447 rocks), final code and the 0.07 m lethal line:
  seed 42 PASS (0.73, 0.67 m), seed 7 PASS (0.83, 0.61 m), seed 411 PASS (0.79, 0.59 m);
  0 contacts and 41 of 41 goals on each. With the RTX LiDAR at 10 mm noise: seed 42 PASS
  (0.77), seed 411 PASS (0.87). With the navigator and the mux repairs: seed 411 PASS
  (0.79, 0.64 m), seed 42 PASS (0.73, 0.59 m), 0 contacts, every goal reached
- check.sh leaves astrobot_control's uncrustify to check_core.sh (the two configs differ on
  lambda bodies); research/tools/media/nav_video.py: demo video with the cost map and path

Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>"
