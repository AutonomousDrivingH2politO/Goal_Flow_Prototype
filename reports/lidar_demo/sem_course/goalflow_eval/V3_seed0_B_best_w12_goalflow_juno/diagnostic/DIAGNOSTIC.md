# V3_seed0_B_best_w12_goalflow_juno: stalls and track exits (diagnostic, existing rows)

Feasible scenes: 478 of 500. Opponent rows: `baselines_v3/sem_course_w12_a/results.csv` (same seeds; they predate final_cause and the held-path clearance, so for (a) only outcomes and fail_cause exist). Planning latency is not modelled in the closed loop.

## (1) Stalls on feasible scenes

False alarm = held path clear of the true pins (stall_followed_true_clearance >= 0.12 m); truly blocked = < 0.12 m; n/a = no held-path clearance recorded.

| level | GoalFlow stalls | by final_cause | false alarm | truly blocked | n/a | a clear candidate existed (best true clearance >= 0.12) | (a) on these seeds | (a) stalls (all feasible) | (a) fail_cause |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 9 | planner_refusal 8, emergency_check_with_plan 1 | 0 | 9 | 0 | 1 | success 9 | 1 | ? (1) |
| L1 | 15 | planner_refusal 13, emergency_check_with_plan 2 | 9 | 6 | 0 | 9 | success 15 | 0 | - |
| L2 | 19 | planner_refusal 19 | 12 | 7 | 0 | 11 | success 19 | 0 | - |
| L3 | 23 | planner_refusal 22, emergency_check_with_plan 1 | 12 | 11 | 0 | 18 | success 23 | 0 | - |
| L4 | 41 | planner_refusal 40, emergency_check_with_plan 1 | 24 | 17 | 0 | 32 | success 41 | 0 | - |

All levels: 107 stalls, 57 false alarms (53%). Per-episode list: `stalls.csv`.

## (2) Track exits (feasible scenes)

Rule for the renders (RULE.txt, fixed before any replay): the 3 lowest-numbered L0 exit seeds: [800052, 800113, 800115]. Each was replayed with the run's exact settings; geometry is used only if the replay reproduces the row (outcome, time, replans). Side, place and path-vs-tracking for the other exits would need their replays (not done).

| level | seed | time [s] | stopped at stop line | stop_pos [m] | (a) on this seed | side | s - stop line [m] | s - goal line [m] | verdict |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 800052 | 21.8 | True | -1.147 | success | right | 16.56 | 1.64 | chosen path left the track |
| L0 | 800113 | 17.5 | True | -1.104 | success | right | 8.02 | -6.95 | chosen path left the track |
| L0 | 800115 | 19.25 | True | -1.151 | success | right | 9.22 | -3.55 | chosen path left the track |
| L0 | 800123 | 17.0 | True | -1.004 | success |  |  |  |  |
| L0 | 800164 | 21.200000000000003 | True | -1.066 | success |  |  |  |  |
| L0 | 800182 | 19.85 | True | -1.162 | success |  |  |  |  |
| L0 | 800254 | 12.350000000000001 | False | nan | success |  |  |  |  |
| L0 | 800499 | 10.850000000000001 | False | nan | success |  |  |  |  |
| L1 | 800052 | 21.150000000000002 | True | -1.603 | success |  |  |  |  |
| L1 | 800113 | 18.45 | True | -1.089 | success |  |  |  |  |
| L1 | 800123 | 16.85 | True | -1.011 | success |  |  |  |  |
| L1 | 800182 | 20.35 | True | -1.167 | success |  |  |  |  |
| L1 | 800254 | 12.25 | False | nan | success |  |  |  |  |
| L2 | 800113 | 19.35 | True | -1.098 | success |  |  |  |  |
| L2 | 800123 | 17.6 | True | -1.024 | success |  |  |  |  |

By level: {'L0': 8, 'L1': 5, 'L2': 2}. Per-exit details (incl. the last chosen path's largest excursion beyond the edge and the car's distance to it): `exits.csv`.

