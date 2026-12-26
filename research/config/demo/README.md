# Demo profile (launch videos only; never used for release tests)

Mission parameter files for the 0.1 launch recordings. Each is a copy of the release file in
astrobot-lab/src/astrobot_exploration/config/ with a few overrides, marked `# DEMO`, that give
fewer, longer goal legs so the footage reads smoothly. Release defaults and the release tests
(seeds 42/411/7) are unchanged. Passed with `mission_params:=<file>` to mission.launch.py by
research/tools/media/capture_headless.sh. Disclosed in the deck's speaker notes and limitations.

Used for the recordings kept on 2026-12-22: sample_return.yaml only (resource run 20261222-012231).
explore_radius.yaml (3 m mission cells) was tried and not kept: the mission stopped at 70 % of its
3 m cells, which was 52 % of the evaluator's 2 m cells. The kept explore run uses the release file
(MISSION_PARAMS=release).

2026-12-23: sample_return.yaml also caps max_goal_distance_m at 3.0 (release 5.0): the terrain map reaches only
3-4 m around the rover, so a 5 m up-gradient goal is usually dropped and the mission falls back to short,
directionless expansion goals. Kept resource run: 20261223-090514 (replaces 20261222-012231).
