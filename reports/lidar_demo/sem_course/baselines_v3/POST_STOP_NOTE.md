# Failures before vs after the stop-line stop, and the L0 post-stop failures (read-only, 2026-12-07)

**Course v1** (mid-sector stop line, fixed goal line, LiDAR edges); see DEVIATIONS "COURSE LABEL".

Scripts: `scripts/stop_split.py` (table), `scripts/replay_post_stop.py` (replays). Replay JSONs and contact sheets:
`diagnostic/post_stop/`. No planner or chain change.

## Where the stop line is (answer to question 3 first)

- **The segment after the stop is part of the intended task.** The Phase-1 scene definition (DEVIATIONS, 2026-11-28)
  places the stop line at **0.4-0.6 of the 25 m obstacle sector**: about 10-15 m of pins follow the stop. The goal
  line is 2 m after the sector end, and success = reaching it.
- So "after the stop" here means **the second half of the obstacle sector plus the goal-line approach**, not a leftover
  of the course layout.
- Any car that reaches the second half has already made its stop, so "after stop" collects every failure there.
- **This differs from the real-car description (Can, 2026-12-07).** There, GoalFlow drives only the obstacle sector and
  the TwinLiteNet road-centre mode does the stop after it.
  - It matters for step 5. With the stop line mid-sector, the handover rule (no bollard ahead within 8 m for 5 scans,
    past the last pin) cannot fire before the stop line, so the step-5 "stop within 3.5 m" would never be the
    follower's.
  - Moving the stop line after the sector would be a new scene preset, i.e. a task change. That is Can's decision;
    nothing has changed.

## Split per run (feasible scenes only; a stall on an infeasible scene is the correct brake)

Each cell: before the stop / after a completed stop-line stop / crossed the line without a stop. No failure crossed
the line without a stop.


**sem_course_w12_a** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 1 / 0 |
| L1 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| L2 | 0 / 1 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 3 / 0 |
| L3 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 1 / 0 |
| L4 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| all | 0 / 1 / 0 | 0 / 7 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 9 / 0 |

**sem_course_w14_a** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 3 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 4 / 0 |
| L1 | 0 / 0 / 0 | 0 / 1 / 0 | 2 / 0 / 0 | 0 / 0 / 0 | 2 / 1 / 0 |
| L2 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| L3 | 0 / 1 / 0 | 0 / 0 / 0 | 1 / 0 / 0 | 0 / 0 / 0 | 1 / 1 / 0 |
| L4 | 1 / 0 / 0 | 0 / 0 / 0 | 1 / 1 / 0 | 0 / 0 / 0 | 2 / 1 / 0 |
| all | 1 / 1 / 0 | 0 / 4 / 0 | 4 / 2 / 0 | 0 / 0 / 0 | 5 / 7 / 0 |

**sem_course_w12_a_filter** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 4 / 0 | 0 / 0 / 0 | 0 / 4 / 0 |
| L1 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 4 / 0 |
| L2 | 0 / 0 / 0 | 0 / 2 / 0 | 1 / 2 / 0 | 0 / 0 / 0 | 1 / 4 / 0 |
| L3 | 0 / 0 / 0 | 0 / 1 / 0 | 2 / 3 / 0 | 0 / 0 / 0 | 2 / 4 / 0 |
| L4 | 0 / 0 / 0 | 0 / 2 / 0 | 2 / 6 / 0 | 0 / 0 / 0 | 2 / 8 / 0 |
| all | 0 / 0 / 0 | 0 / 7 / 0 | 5 / 17 / 0 | 0 / 0 / 0 | 5 / 24 / 0 |

**R1_seed0_B_best_w12** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 2 / 6 / 0 | 3 / 6 / 0 | 0 / 0 / 0 | 5 / 12 / 0 |
| L1 | 0 / 0 / 0 | 2 / 5 / 0 | 4 / 10 / 0 | 0 / 0 / 0 | 6 / 15 / 0 |
| L2 | 0 / 0 / 0 | 1 / 2 / 0 | 4 / 20 / 0 | 0 / 0 / 0 | 5 / 22 / 0 |
| L3 | 0 / 0 / 0 | 0 / 0 / 0 | 6 / 25 / 0 | 0 / 0 / 0 | 6 / 25 / 0 |
| L4 | 0 / 0 / 0 | 1 / 0 / 0 | 14 / 38 / 0 | 0 / 0 / 0 | 15 / 38 / 0 |
| all | 0 / 0 / 0 | 6 / 13 / 0 | 31 / 99 / 0 | 0 / 0 / 0 | 37 / 112 / 0 |

**R2_seed0_B_best_w14** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 2 / 1 / 0 | 2 / 2 / 0 | 0 / 0 / 0 | 4 / 3 / 0 |
| L1 | 0 / 0 / 0 | 2 / 2 / 0 | 3 / 8 / 0 | 0 / 0 / 0 | 5 / 10 / 0 |
| L2 | 0 / 0 / 0 | 2 / 0 / 0 | 6 / 10 / 0 | 0 / 0 / 0 | 8 / 10 / 0 |
| L3 | 0 / 0 / 0 | 0 / 0 / 0 | 10 / 14 / 0 | 0 / 0 / 0 | 10 / 14 / 0 |
| L4 | 0 / 0 / 0 | 0 / 0 / 0 | 12 / 23 / 0 | 0 / 0 / 0 | 12 / 23 / 0 |
| all | 0 / 0 / 0 | 6 / 3 / 0 | 33 / 57 / 0 | 0 / 0 / 0 | 39 / 60 / 0 |

**R7_seed0_B_w12** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 2 / 5 / 0 | 3 / 5 / 0 | 0 / 0 / 0 | 5 / 10 / 0 |
| L1 | 0 / 0 / 0 | 1 / 4 / 0 | 4 / 9 / 0 | 0 / 0 / 0 | 5 / 13 / 0 |
| L2 | 0 / 0 / 0 | 1 / 2 / 0 | 8 / 16 / 0 | 0 / 0 / 0 | 9 / 18 / 0 |
| L3 | 0 / 0 / 0 | 0 / 1 / 0 | 6 / 20 / 0 | 0 / 0 / 0 | 6 / 21 / 0 |
| L4 | 0 / 0 / 0 | 0 / 0 / 0 | 15 / 38 / 0 | 0 / 0 / 0 | 15 / 38 / 0 |
| all | 0 / 0 / 0 | 4 / 12 / 0 | 36 / 88 / 0 | 0 / 0 / 0 | 40 / 100 / 0 |

- **Classical (a) and (a)+filter, v3:** almost every feasible failure comes after the stop: w12 0 before / 9 after,
  w14 5 / 7. The w14 "before" cases are stalls (4) and the 800190 collision.
- **GoalFlow, v1 (R1 / R2 / R7):** failures after the stop are about 1.5-3x those before (112 / 37, 60 / 39, 100 / 40).
  Exits are spread over both halves; stalls mostly come after the stop.
- No failure is a "restart" failure (see the replays): after the stop each car resumes on its plan.

## The 5 deterministic L0 failures ((a), v3)

| seed | width | outcome | stop pose (d, heading vs track) | after the stop | end |
|---|---|---|---|---|---|
| 800112 | w14 | exit 23.95 s | -1.21 m, -2.0 deg | 115 plans ("keep"), 2 brakes | s 40.3 (1.6 m before goal), d -5.41, heading -29 deg |
| 800116 | w14 | exit 24.30 s | -1.01 m, +2.2 deg | 129 plans, 3 brakes | at the goal line (-0.05 m), d +5.35, heading +30 deg |
| 800283 | w14 | exit 24.30 s | -2.70 m, +3.9 deg | 134 plans, 4 brakes | 0.36 m before goal, d +5.40, heading +29 deg |
| 800277 | w14 | stall 49.05 s | +3.60 m, +1.8 deg | 379 plans ("keep"), 0 brakes | stopped at s 31.1, 5.7 m before goal, pin 2.6 m ahead |
| 800308 | w12 | stall 51.30 s | -0.46 m, -12.6 deg | 382 plans ("keep"), 0 brakes | stopped at s 34.4, 5.7 m before goal, pin 3.3 m ahead |

Course after the stop in each: 3-5 pins in the second half of the sector, the last pin 3-8 m before the sector end,
the goal 2 m after it, and 20 m of track after the goal. All five restart from the stop on their kept plan: the
lattice's "keep" trigger, no failure on restart.

**Exits (800112, 800116, 800283; all w14): goal-line approach, not the restart.**
- After the last pin, the kept plan swerves to one end of the goal line: it ends at the sector end at |d| = 5.0-5.3 m
  of the 7 m half-width, heading about 30 deg towards that edge. This is the corridor snapping its ends to the
  goal-line endpoints (`ODOMETRY_V2_FINDINGS.md`).
- When the plan runs out about 2 m short of the line, the car is 1.6-1.9 m from the edge, heading 30 deg at it. The
  lattice finds **no curvature-feasible route** from that pose (no route can turn back within that distance).
- Fallback: the simulator keeps following the last accepted plan, then the track-direction path (pure pursuit, slow
  mode, 4 km/h). The front corner crosses the edge 0-1.6 m before the goal line.
- On w12 the same seeds succeed (narrower track, the endpoints are 1 m closer to the centre).

**Stalls (800277 w14, 800308 w12): a margin mismatch on a kept plan, not the restart.**
- The kept plan passes a real pin at a **true clearance of 0.119 m / 0.08 m** (filter circle on the pin, offset 0.0).
- The simulator's emergency check (0.12 m margin, this scan's clusters for (a)) brakes the car to a standstill.
- The planner keeps the same plan ("keep", never a brake), so nothing changes and the car stands until the 30 s rule.

Contact sheets (the whole course plus a zoom at the end; red box = pose at the stop, blue = end, purple = accepted plans
after the stop): `diagnostic/post_stop/post_stop_800112_L0_w14_a.png` (exit),
`diagnostic/post_stop/post_stop_800277_L0_w14_a.png` (stall).

**sem_course_w14_a_filter** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 3 / 0 | 0 / 4 / 0 | 0 / 0 / 0 | 0 / 7 / 0 |
| L1 | 0 / 0 / 0 | 0 / 1 / 0 | 2 / 1 / 0 | 0 / 0 / 0 | 2 / 2 / 0 |
| L2 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| L3 | 0 / 0 / 0 | 0 / 1 / 0 | 2 / 6 / 0 | 0 / 0 / 0 | 2 / 7 / 0 |
| L4 | 0 / 0 / 0 | 0 / 0 / 0 | 2 / 11 / 0 | 0 / 0 / 0 | 2 / 11 / 0 |
| all | 0 / 0 / 0 | 0 / 5 / 0 | 6 / 24 / 0 | 0 / 0 / 0 | 6 / 29 / 0 |


**sem_course_w12_c** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 3 / 0 |
| L1 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | 0 / 3 / 0 |
| L2 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| L3 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| L4 | 0 / 0 / 0 | 0 / 3 / 0 | 6 / 3 / 0 | 0 / 0 / 0 | 6 / 6 / 0 |
| all | 0 / 0 / 0 | 0 / 8 / 0 | 6 / 8 / 0 | 0 / 0 / 0 | 6 / 16 / 0 |


**sem_course_w14_c** (2390 feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop

| level | collision | exit | stalled | timeout | all |
|---|---|---|---|---|---|
| L0 | 0 / 0 / 0 | 0 / 2 / 0 | 0 / 3 / 0 | 0 / 0 / 0 | 0 / 5 / 0 |
| L1 | 0 / 0 / 0 | 0 / 2 / 0 | 1 / 0 / 0 | 0 / 0 / 0 | 1 / 2 / 0 |
| L2 | 0 / 0 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 2 / 0 |
| L3 | 0 / 0 / 0 | 0 / 4 / 0 | 1 / 0 / 0 | 0 / 0 / 0 | 1 / 4 / 0 |
| L4 | 0 / 1 / 0 | 0 / 2 / 0 | 3 / 2 / 0 | 0 / 0 / 0 | 3 / 5 / 0 |
| all | 0 / 1 / 0 | 0 / 11 / 0 | 5 / 6 / 0 | 0 / 0 / 0 | 5 / 18 / 0 |

