# V3_seed0_B_best_w14_goalflow_juno: stalls and track exits (diagnostic, existing rows)

Feasible scenes: 478 of 500. Opponent rows: `baselines_v3/sem_course_w14_a/results.csv` (same seeds; they predate final_cause and the held-path clearance, so for (a) only outcomes and fail_cause exist). Planning latency is not modelled in the closed loop.

## (1) Stalls on feasible scenes

False alarm = held path clear of the true pins (stall_followed_true_clearance >= 0.12 m); truly blocked = < 0.12 m; n/a = no held-path clearance recorded.

| level | GoalFlow stalls | by final_cause | false alarm | truly blocked | n/a | a clear candidate existed (best true clearance >= 0.12) | (a) on these seeds | (a) stalls (all feasible) | (a) fail_cause |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 4 | planner_refusal 3, emergency_check_with_plan 1 | 0 | 4 | 0 | 0 | success 4 | 1 | ? (1) |
| L1 | 10 | planner_refusal 10 | 6 | 4 | 0 | 7 | success 9, stalled 1 | 2 | lattice found no curvature-feasible path (1); ? (1) |
| L2 | 20 | planner_refusal 20 | 14 | 6 | 0 | 16 | success 20 | 0 | - |
| L3 | 23 | planner_refusal 23 | 16 | 7 | 0 | 19 | success 22, stalled 1 | 1 | lattice found no curvature-feasible path (1) |
| L4 | 29 | planner_refusal 29 | 19 | 10 | 0 | 25 | success 27, stalled 1, collision 1 | 2 | lattice found no curvature-feasible path (2) |

All levels: 86 stalls, 55 false alarms (64%). Per-episode list: `stalls.csv`.

## (2) Track exits (feasible scenes)

Rule for the renders (RULE.txt, fixed before any replay): the 3 lowest-numbered L0 exit seeds: [800254, 800475, 800499]. Each was replayed with the run's exact settings; geometry is used only if the replay reproduces the row (outcome, time, replans). Side, place and path-vs-tracking for the other exits would need their replays (not done).

| level | seed | time [s] | stopped at stop line | stop_pos [m] | (a) on this seed | side | s - stop line [m] | s - goal line [m] | verdict |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 800254 | 13.25 | False | nan | success | right | -2.22 | -14.37 | chosen path left the track |
| L0 | 800475 | 17.400000000000002 | True | -1.226 | success | right | 6.38 | -9.71 | chosen path left the track |
| L0 | 800499 | 12.8 | False | nan | success | right | -1.87 | -14.81 | chosen path left the track |
| L1 | 800059 | 17.7 | True | -1.183 | success |  |  |  |  |
| L1 | 800254 | 13.15 | False | nan | success |  |  |  |  |
| L1 | 800499 | 12.8 | False | nan | success |  |  |  |  |
| L2 | 800254 | 13.65 | False | nan | success |  |  |  |  |
| L3 | 800254 | 13.3 | False | nan | success |  |  |  |  |

By level: {'L0': 3, 'L1': 3, 'L2': 1, 'L3': 1}. Per-exit details (incl. the last chosen path's largest excursion beyond the edge and the car's distance to it): `exits.csv`.

