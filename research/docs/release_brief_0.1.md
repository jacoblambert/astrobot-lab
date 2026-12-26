# Astrobot 0.1 — release brief

The single source for the 0.1 launch deck, the GitHub README, the website and the Claude app
project. Numbers come only from `runs/*/result.json` (gate runs of 2026-11-21 and 2026-11-22);
outside facts are dated and sourced below. Design: the Open Space Systems design system
(https://claude.ai/artifact/16RsA1yyB4YJ3p2zh5xSoG), Site register for the deck and site, Ops
register only inside console footage.

## Positioning

- **Company:** Open Space Systems builds open-source autonomy software for robots in remote,
  rugged and GPS-denied places, from field robotics on Earth to space.
- **Product:** Astrobot, an open autonomy stack: SLAM, terrain mapping, planning and control,
  with a safety supervisor. Release 0.1 runs on a simulated rover (Isaac Sim / OmniLRS).
- **Lead with the stack and the demo, not the Moon and not the test gates.** The mission gates
  validated the stack; the story is "give it a goal, it finds the way".
- **Model:** one common open platform that many teams co-fund; each keeps what is specific to its
  robot and mission.
- **One line:** Open-source autonomy for space robots.
- **Short paragraph:** Astrobot is an open-source autonomy stack for space and field robots:
  LiDAR-inertial SLAM, a terrain map built from raw LiDAR, path planning and control, and a
  supervisor that stops and recovers when localization fails. In release 0.1 it drives a
  simulated rover to operator goals through a rock field on its own. C++ on ROS 2 and a Space
  ROS base image, Apache-2.0.

## Voice (from the design system)

- Headlines: full sentences, sentence case, ending with a full stop.
- Eyebrows: one to three words, UPPERCASE.
- Plain, specific, honest about the stage of the work. Name the hard conditions: delayed
  communication, no GPS, uncertain terrain, limited recovery.
- Never "next-gen", "revolutionary", "AI-powered". No emoji. "We" for the company, "teams" or
  "engineers" for the reader.
- Progress as stage words with a percentage: Design, Prototype, Testing, Scoping, Queued.
- Copy must translate cleanly to Japanese: no idioms or puns; Astrobot and Open Space Systems
  stay in Latin script.

## Numbers (quote exactly)

| Claim | Value | Source |
|---|---|---|
| Demo route | 6 / 6 operator goals reached, 66 m shown in the video through a rock field, no input between goals. The full run is 67 m and 385 sim-s: goal 6 was re-placed 3 m away after the planner rejected its first spot as blocked, and that attempt (1.4 m) is cut from the video | `runs/media/raw/demo42b` (2026-12-01, seed 42, teleop_click) |
| Localization on the demo | Synthetic RTK-style fixes were on (ground truth + 2 cm noise, ~15 Hz), so the 3.5 cm median pose error mostly reflects the fixes: do not quote it as SLAM accuracy. Say "position fixes are simulated" | same |
| Validation (background only) | 6 / 6 mission gates, 0 rock contacts; beacon outage held within 2 s and recovered | `runs/20261121-*/result.json` |

Demo runs carry camera, console and recorder load: never quote their timing as performance.

## Facts for "why now" (checked 2026-11-23)

- Artemis II flew four astronauts around the Moon, 1–10 April 2026 (NASA; splashdown 10 April).
  https://www.nasa.gov/gallery/artemis-ii-splashdown-and-return/
- NASA's Moon Base plan (26 May 2026): Phase 1 to 2029 with up to 25 missions and 21 landings,
  including crewed and autonomous rovers; Phase 2 (2029–2032) about 24 cargo landings.
  https://www.nasa.gov/news-release/NASA-provides-update-on-moon-base-rovers-landers-missions/
  https://www.nasa.gov/wp-content/uploads/2026/03/building-the-moon-base.pdf
- Commercial landers: Firefly Blue Ghost 1 landed 2 March 2025; Griffin (Voyager / Astrobotic)
  targets late 2026; IM-3 and Blue Origin Mark 1 early 2027.
  https://www.space.com/astronomy/moon/moon-rush-these-private-spacecraft-will-attempt-lunar-landings-in-2026
- Japan: JAXA's SLIM landed January 2024; ispace's next lander (ULTRA, Mission 3) flies on H3
  in 2028, with a Space Strategy Fund grant for polar precision landing (August 2026).
  https://www.ispace-inc.com/2026/07/29/ispace-and-mitsubishi-heavy-industries-agree-to-launch-mission-3-ultra-lunar-lander-aboard-h3-rocket/
- Space ROS: Jazzy releases every quarter (2026.01.0 in February 2026).
  https://discourse.openrobotics.org/t/space-ros-jazzy-2026-01-0-release/52245
- Treaty basis for "no one owns the Moon": Outer Space Treaty (1967), Article II.

Dates on landers move often: re-check them before any public use.

## Deck: "Astrobot 0.1" (V4, 2026-12-02: 9 slides + appendix)

Dark theme. Arc from abstract to concrete, then what it means. The answer to "the same demo from a
closed company" is slide 7: Astrobot is built on others' open work and released for the next team.

1. **The future:** "The first settlers beyond Earth will be robots." Rover camera frame.
2. **ACCESS:** "The technologies we build today will shape who can operate in space tomorrow." Artemis II Earth photo.
3. **THE OPPORTUNITY:** "Every new mission should be able to build on the last." Four missions alone vs on one shared foundation (illustrative).
4. **OUR MISSION:** Open Space Systems, the mission statement, three principles (open access, interoperability, collaboration).
5. **OUR FIRST CONTRIBUTION:** Astrobot 0.1, autonomous mobility: why mobility first, four capabilities, software not a rover.
6. **IN SIMULATION:** "Give it a goal. It finds the way." Hero video; 6/6, 66 m, 0 inputs.
7. **THE PHILOSOPHY IN PRACTICE:** "Built on the work of others. Open for others to build upon." We build on / we added / we release.
8. **THE LONG-TERM DIRECTION:** "From autonomous mobility to robotic infrastructure." Robotic and shared capability; work under way vs direction.
9. **BUILT IN THE OPEN:** "The technology that takes us there can be built together." Use it, build on it, fund it together.
10. **Appendix:** "From observation to action." Camera, LiDAR + SLAM, traversability loops.

## Assets

| Id | What | File |
|---|---|---|
| Hero | Chase view (LiDAR + SLAM map, plan, rover) with camera and estimated-traversability picture-in-picture, 8x sim time, failed goal attempt cut | `runs/media/demo42b/hero.mp4` (deck: `deck/hero_1600.mp4`) |
| Loops | Camera, chase and traversability loops of one leg (140-210 sim-s) | `runs/media/demo42b/deck/loop_*.mp4` |
| Still | Portrait chase still for the Astrobot slide | `runs/media/still42b/frames/f00520.png` |
| Cover | Camera frame at t = 190 s | `runs/media/demo42_cover.jpg` |
| Background | Gate figures, architecture diagrams, log replay (earlier draft) | `docs/media/` |

Generators: `research/tools/media/` (demo_recorder.py, demo_goals.py, console_capture.mjs,
render_chase.py, render_bev.py, compose_demo.py; render_run_figures.py, render_diagrams.py, render_replay.py).
