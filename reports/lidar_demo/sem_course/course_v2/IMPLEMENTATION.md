# Course v2: implementation report (2026-12-07; no run)

Spec: DEVIATIONS "COURSE V2 FINAL SPEC" and "COURSE V2 IMPLEMENTATION NOTES". Presets `sem_course_v2_w12` /
`sem_course_v2_w14` in `scripts/eval_corridor.py`; code `src/gfsem/sim/course_v2.py`. **Nothing has run on course v2
beyond the tests and 3 smoke episodes; every course v2 result will carry "speed band under review (Art. 238)".**

## What is built

| part | where | spec |
|---|---|---|
| curvature-profile track (0.1 m stations, table + exact Frenet), PROPOSED curvature range | `ProfileTrack`, `curvature_profile`, `CurvatureConfig` | 2 |
| layout: approach 15-20 m, sector 25-30 m with 8-12 pins, 30-70 m road to the stop line, +10 m; cones in 30% of scenes | `generate_v2_scene` | 1 |
| rolling entry (offset, heading, 6-8 km/h) | `generate_v2_scene`, `run_episode_v2` | 3 |
| road follower, entry / exit handovers, hand-back | `HandoverMonitor`, `run_episode_v2` | 4 |
| receding goal 12 m ahead in the goal slot | `receding_goal` | 5 |
| ZED 2i camera edges: 110 deg, 2-12 / 15 m, 8.5 Hz jittered frames, 60 ms latency, odometry move, re-projection noise, occlusion, dropouts; no LiDAR edges | `CameraConfig`, `CameraEdges`, `project_ground` | 6 |
| base_link mapping (ego = base_link + 1.20 m) | `BASE_LINK_X` | 7 |
| odometry levels zed_spec / zed_2x | `NOISE_LEVELS`, `Odometry` | 8 |
| success, stop_miss, time limit, composite score, handover / camera logging, summary section | `run_episode_v2`, `eval_corridor.summarise` | 9 |

## Tests (`tests/test_course_v2.py`, 15 passed; full suite 81 passed, 1 skipped)

- Course v1 reproduces committed `baselines_v3` rows (outcome, time, replans) after the shared-module edits.
- Track: Frenet round trip < 2 mm over 5000 points; heading = integrated curvature; station spacing exact.
- Curvature profile within the proposed ranges, knots ordered (a test-found bug fixed: see the notes).
- Scene: every range, pins inside the sector and the track, determinism.
- Receding goal 12 m ahead, inset 0.5 m.
- Camera: constants (x 2.30 m, fx 448.1 = 110 deg); exact at zero noise; a 0.3 deg pitch error grows with x^2
  (ratio 4.5 -> 15 m within 10% of (15/4.5)^2); field of view and range limits; a pin hides the line behind it;
  frame intervals 0.10-0.15 s on the 0.05 s grid, ~8.5 Hz; nothing before the 60 ms latency; the odometry move keeps
  the world line; L2 dropouts and noise.
- zed odometry: heading std = rate x distance; position RMS >= 0.35% x distance; L0-L4 / EMX unchanged.
- Handovers: 2-scan debounce, different-spot and > 8 m detections ignored, exit after the last pin + 5 clear scans,
  hand-back.
- One end-to-end episode per preset with (a) through `run_one`.

## Odometry: zed levels next to L0-L4 (rigid odometry, straight at 2 m/s, replans every 0.2 m, 1000 Monte Carlo episodes; `scripts/odometry_levels.py`)

| level | position RMS at 25 m [m] | heading std at 25 m [deg] | position RMS at 100 m [m] | heading std at 100 m [deg] | position RMS / distance at 100 m |
|---|---|---|---|---|---|
| L0 | 0.000 | 0.00 | 0.000 | 0.00 | 0.00% |
| L1 | 0.135 | 0.46 | 0.905 | 0.89 | 0.90% |
| L2 | 0.270 | 0.91 | 1.810 | 1.78 | 1.81% |
| L3 | 0.540 | 1.83 | 3.619 | 3.55 | 3.62% |
| L4 | 1.080 | 3.66 | 7.230 | 7.11 | 7.23% |
| EMX | 0.135 | 0.46 | 0.905 | 0.89 | 0.90% |
| zed_spec | 0.091 | 0.12 | 0.546 | 0.50 | 0.55% |
| zed_2x | 0.181 | 0.25 | 1.092 | 1.00 | 1.09% |

- Over the obstacle sector (about 25-35 m driven under the planner), **zed_spec lies between L0 and L1 in position
  (0.09 m at 25 m vs L1 0.14 m) and far below L1 in heading (0.12 vs 0.46 deg)**; zed_2x is about L1 in position and
  half of L1 in heading. L2-L4 are 3-30x the ZED spec in heading.
- The VIO model is a per-episode bias, so its error grows linearly (heading) and quadratically (lateral, from the yaw
  bias) with distance, where L0-L4's random walk grows with the square root; at 100 m zed_spec reaches 0.55 m (0.55%,
  above the 0.35% translation figure because of the yaw term).

## Smoke episodes ((a), w12, simulator v3 errors; not a result)

| seed | level | outcome | time [s] | entry at s [m] | front bumper to first pin at entry [m] | exit at s [m] | stop position [m] | camera age mean / max [s] | wall [s] |
|---|---|---|---|---|---|---|---|---|---|
| 800001 | L0 | success | 48.9 | 29.4 | 5.13 | 47.4 | -1.28 | 0.137 / 0.20 | 5.0 |
| 800002 | L2 | success | 39.0 | 19.4 | 5.43 | 40.5 | -1.41 | 0.136 / 0.20 | 8.9 |
| 800003 | L4 | stalled (planner refusal) | 43.0 | 18.7 | 5.26 | - | - | 0.136 / 0.20 | 11.4 |

Renders: `renders/sem_course_v2_w12_L2.png` (`scripts/render_course_v2.py`): layout, curvature profile, camera edges
at L2 and the receding goal at two poses.

## Open points for Can (before any run)

1. **Curvature range (spec 2) is a proposal:** sector |kappa| <= 1/100 (p 0.5 straight), road after the sector
   |kappa| <= 1/30 (p 0.4 straight), 10-30 m segments, 5 m transitions. Art. 240 says the track coordinates are on the
   Shell Eco-marathon Data and Telemetry Portal: with that file (or the colleague's `.xodr`) the real profile replaces it
   through `track_loader.PolylineTrack`.
2. **Handover range from the rear axle** gives entry 5.1-5.4 m before the first pin; from the front bumper it would be
   ~7.5 m.
3. **Camera height:** 1.00 m (base_link at the ground + 1.0 m) vs 1.25 m in `configs/vehicle.yaml` (SVO2, 2026-11-18).
4. **Camera FOV:** 110 deg as instructed; AD-SEM's rectified HD720 intrinsics imply ~100 deg.
5. **stop_miss score -20** (same as a stall) is my proposal; step 5 defined only collision / exit / stall / success.
6. **Run-time estimate:** (a) episodes take ~1.5x course v1 (5-11 s single-thread): about 45-75 min per classical config
   with 6 workers, plus a one-time scene cache (~10 min per preset). GoalFlow plans only between the handovers (~35 m),
   so about 5 h per width as on course v1. Course v1 GoalFlow checkpoints are out of distribution here (goal channel,
   camera edges); a fair GoalFlow comparison needs retraining on course v2 data.
