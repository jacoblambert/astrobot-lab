# 0.2 release media: plan

User brief (2026-12-30): release media, not dev media. The rendered bird's-eye view is good; the
four-panel layout is too dev-like (it may appear briefly). Keep the 0.1 organisation (waypoints,
title and result cards, labelled shots, sim clock) and add a progression of views:
Isaac -> point cloud -> obstacles -> cost map -> bird's-eye. Final quality over speed; the last
videos were too bright (watch contrast).

## Deliverables

| File | Length | Content |
|---|---|---|
| `astrobot-0.2-hero.mp4` | ~75-90 s | Waypoint drive through the rough world, one view per leg (below), result card |
| `astrobot-0.2-explore.mp4` | ~45 s | explore_radius: Isaac and bird's-eye timelapse, coverage, return home, measured result |
| README loop (`docs/media/demo-0.2.webp`) | ~8 s | The Isaac -> point-cloud dissolve |
| Slide clips, posters | 5-15 s each | Cut from the two films |

## The hero film: one leg per view

The views share one camera: every synthetic view is rendered from the simulator chase camera's
recorded pose and lens, so a view change is a dissolve with identical framing. The rover is kept
in every view (its pixels are cut out of the Isaac frame with the depth image).

| Leg | View | What it shows | Source |
|---|---|---|---|
| title | Isaac, rover at rest | "Astrobot 0.2", one line on what it is | camera frames |
| 1 | Isaac | goal beacon, path followed, trail, draped on the ground (depth-tested) | frames + depth + bag |
| 2 | Point cloud | the registered sweeps on the SLAM's poses, newest sweep bright | bag `lio/registered_sweep` |
| 3 | Obstacles | the same points, coloured by the ground map's verdict: rocks from 7 cm red | bag `groundmap/local` |
| 4 | Cost map | the cost draped on the ground in 3D, path on it | bag `groundmap/local`, `follow_path/path` |
| 5 | Bird's-eye | camera cranes up; hillshaded cost of everything seen, trail, goals | the same, accumulated |
| 6 | Isaac | back down, last goal home, all overlays | frames + depth |
| card | | measured result (scorer vs ground truth), compute on CPU | `result.json`, progress log |

Then an evidence beat in the bird's-eye view: the simulator's rocks fade in as rings over the map
("ground truth, never seen by the rover").

Labels as in 0.1: a view tag top left ("SIMULATOR VIEW", "ROVER'S LIDAR MAP", ...), lower thirds,
goal counter, sim clock, speed badge. Text is rendered by headless Chrome (Inter, Space Grotesk,
JetBrains Mono).

## Captures (new; capture-only settings, release defaults untouched)

- Rough world (`lunaryard_40m_rough`), seed 411, rover from the core image (`--core-image`).
- Hero: `teleop_click` with a fixed route (`demo_goals.py`), six goals of 7-9 m through the
  rock clusters, ending at home. Explore: `explore_radius` as released.
- Chase camera 1080p at 15 Hz with depth (`depth_ds` 2); regolith ground material; recorder on the
  ground map, sweeps, odometry, corrections, path, localization and truth.
- Contrast: no `VIDEO_GAMMA` lift; a grade in post (tone curve, slightly lower midtones);
  a lighting probe first (sun elevation 45 vs 30 deg, exposure) at reduced quality.
- Demo runs load the machine: their verdict is not a behaviour result.

## Tooling (research/tools/media/film/)

- `run.py` loads a capture (frames, depth, the bag extraction, goal events, scene).
- `splat.py` renders points from any camera (supersampled, eye-dome lighting).
- `views.py` one function per view, each `(run, sim_t, camera) -> image`.
- `film.py` an edit list (JSON) of shots: view, sim-time span, speed, transitions, text.
- Rendered on the CPU in parallel chunks, encoded with x264 (crf 16 master, crf 23 release).

## Order

1. Checks and test runs (done before this plan).
2. Lighting probe; tools on the existing hero run (seed 411) to prove each view.
3. Hero capture, explore capture.
4. Edit, review frames in Chrome, iterate.
5. Release encodes, README loop, posters, slide clips.
