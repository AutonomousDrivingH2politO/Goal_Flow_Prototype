# R1_seed0_B_best_w12: stalls and track exits (diagnostic, existing rows)

Feasible scenes: 478 of 500. Opponent rows: `baselines/sem_course_w12_a/results.csv` (same seeds; they predate final_cause and the held-path clearance, so for (a) only outcomes and fail_cause exist). Planning latency is not modelled in the closed loop.

## (1) Stalls on feasible scenes

False alarm = held path clear of the true pins (stall_followed_true_clearance >= 0.12 m); truly blocked = < 0.12 m; n/a = no held-path clearance recorded.

| level | GoalFlow stalls | by final_cause | false alarm | truly blocked | n/a | a clear candidate existed (best true clearance >= 0.12) | (a) on these seeds | (a) stalls (all feasible) | (a) fail_cause |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 9 | planner_refusal 8, emergency_check_with_plan 1 | 0 | 9 | 0 | 1 | success 9 | 1 | ? (1) |
| L1 | 14 | planner_refusal 14 | 9 | 5 | 0 | 6 | success 14 | 0 | - |
| L2 | 24 | planner_refusal 23, emergency_check_with_plan 1 | 21 | 3 | 0 | 17 | success 24 | 1 | lattice found no curvature-feasible path (1) |
| L3 | 31 | planner_refusal 31 | 24 | 7 | 0 | 24 | success 31 | 1 | lattice found no curvature-feasible path (1) |
| L4 | 52 | planner_refusal 52 | 36 | 16 | 0 | 48 | success 51, exit 1 | 3 | lattice found no curvature-feasible path (3) |

All levels: 130 stalls, 90 false alarms (69%). Per-episode list: `stalls.csv`.

## (2) Track exits (feasible scenes)

Rule for the renders (RULE.txt, fixed before any replay): the 3 lowest-numbered L0 exit seeds: [800052, 800113, 800115]. Each was replayed with the run's exact settings; geometry is used only if the replay reproduces the row (outcome, time, replans). All exits replayed (--all-exits).

| level | seed | time [s] | stopped at stop line | stop_pos [m] | (a) on this seed | side | s - stop line [m] | s - goal line [m] | verdict |
|---|---|---|---|---|---|---|---|---|---|
| L0 | 800052 | 21.8 | True | -1.147 | success | right | 16.56 | 1.64 | chosen path left the track |
| L0 | 800113 | 17.5 | True | -1.104 | success | right | 8.02 | -6.95 | chosen path left the track |
| L0 | 800115 | 19.25 | True | -1.151 | success | right | 9.22 | -3.55 | chosen path left the track |
| L0 | 800123 | 17.0 | True | -1.004 | success | right | 4.69 | -10.54 | chosen path left the track |
| L0 | 800164 | 21.200000000000003 | True | -1.066 | success | right | 13.45 | -0.35 | chosen path left the track |
| L0 | 800182 | 19.85 | True | -1.162 | success | right | 11.84 | -2.59 | chosen path left the track |
| L0 | 800254 | 12.350000000000001 | False | nan | success | right | -4.08 | -16.23 | chosen path left the track |
| L0 | 800499 | 10.850000000000001 | False | nan | success | right | -6.14 | -19.08 | chosen path left the track |
| L1 | 800113 | 16.85 | True | -1.312 | success | right | 8.35 | -6.62 | chosen path left the track |
| L1 | 800115 | 18.55 | True | -1.122 | success | right | 9.46 | -3.31 | chosen path left the track |
| L1 | 800123 | 17.1 | True | -1.292 | success | right | 4.86 | -10.38 | chosen path left the track |
| L1 | 800164 | 21.150000000000002 | True | -1.06 | success | right | 13.36 | -0.44 | chosen path left the track |
| L1 | 800254 | 13.55 | False | nan | success | right | -1.51 | -13.65 | chosen path left the track |
| L1 | 800385 | 21.950000000000003 | True | -1.184 | success | right | 13.94 | 1.09 | chosen path left the track |
| L1 | 800417 | 13.4 | False | nan | success | right | -8.87 | -23.6 | chosen path left the track |
| L2 | 800113 | 17.75 | True | -1.301 | success | right | 10.28 | -4.69 | chosen path left the track |
| L2 | 800123 | 17.7 | True | -1.296 | success | right | 6.27 | -8.97 | chosen path left the track |
| L2 | 800417 | 13.450000000000001 | False | nan | success | right | -8.72 | -23.45 | chosen path left the track |
| L4 | 800417 | 13.4 | False | nan | success | right | -8.93 | -23.65 | chosen path left the track |

By level: {'L0': 8, 'L1': 7, 'L2': 3, 'L4': 1}. Per-exit details (incl. the last chosen path's largest excursion beyond the edge and the car's distance to it): `exits.csv`.

