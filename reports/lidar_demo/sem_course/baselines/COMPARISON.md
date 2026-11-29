# Phase 2 baselines: sem_course presets (dev seeds 800000-800499)

Roof mount, juno_bangbang, slow_not_stop (light braking unless noted), EMX beams (0.08 deg) on L0-L4; built from each run's `results.csv` by `scripts/compile_phase2.py`. Percentages of feasible scenes unless noted; "stalled" = stationary > 30 s (rule 407f).

## Layouts

| preset | scenes | oracle-infeasible | teacher success (feasible) | doors / scene | door width p10 / p50 / p90 [m] |
|---|---|---|---|---|---|
| sem_course_w12 | 500 | 22 (4.4%) | 478/478 | 15.88 | 2.09 / 3.68 / 5.40 |
| sem_course_w14 | 500 | 22 (4.4%) | 478/478 | 15.63 | 2.14 / 3.88 / 5.86 |

## Outcomes, sem_course_w12

| config | level | success | collision | track exit | stalled | feasible failures (n) | correct stop, no-route | min clearance p5 [m] | time to goal [s] |
|---|---|---|---|---|---|---|---|---|---|
| (a)+filter | L0 | 99.2 | 0.0 | 0.0 | 0.8 | 4 | 95.5 (22) | 0.24 | 23.1 |
| (a) | L0 | 99.8 | 0.0 | 0.0 | 0.2 | 1 | 95.5 (22) | 0.24 | 23.1 |
| (b) | L0 | 99.8 | 0.0 | 0.2 | 0.0 | 1 | 100.0 (22) | 0.25 | 23.1 |
| (c) | L0 | 99.4 | 0.0 | 0.4 | 0.2 | 3 | 100.0 (22) | 0.25 | 23.1 |
| (a)+filter | L1 | 99.8 | 0.0 | 0.2 | 0.0 | 1 | 95.5 (22) | 0.24 | 23.1 |
| (a) | L1 | 99.8 | 0.0 | 0.2 | 0.0 | 1 | 90.9 (22) | 0.24 | 23.1 |
| (b) | L1 | 99.8 | 0.0 | 0.0 | 0.2 | 1 | 100.0 (22) | 0.21 | 23.1 |
| (c) | L1 | 99.8 | 0.0 | 0.2 | 0.0 | 1 | 100.0 (22) | 0.22 | 23.1 |
| (a)+filter | L2 | 98.5 | 0.0 | 0.2 | 1.3 | 7 | 95.5 (22) | 0.24 | 23.1 |
| (a) | L2 | 99.6 | 0.0 | 0.2 | 0.2 | 2 | 95.5 (22) | 0.23 | 23.1 |
| (b) | L2 | 99.2 | 0.0 | 0.0 | 0.8 | 4 | 95.5 (22) | 0.23 | 23.2 |
| (c) | L2 | 99.0 | 0.0 | 0.0 | 1.0 | 5 | 95.5 (22) | 0.22 | 23.2 |
| (a)+filter | L3 | 98.5 | 0.0 | 0.4 | 1.0 | 7 | 95.5 (22) | 0.26 | 23.4 |
| (a) | L3 | 99.6 | 0.0 | 0.2 | 0.2 | 2 | 86.4 (22) | 0.26 | 23.3 |
| (b) | L3 | 98.3 | 0.0 | 0.2 | 1.5 | 8 | 100.0 (22) | 0.25 | 23.3 |
| (c) | L3 | 98.5 | 0.0 | 0.0 | 1.5 | 7 | 95.5 (22) | 0.21 | 23.4 |
| (a)+filter | L4 | 94.1 | 0.0 | 0.8 | 5.0 | 28 | 100.0 (22) | 0.22 | 23.6 |
| (a) | L4 | 98.5 | 0.0 | 0.8 | 0.6 | 7 | 100.0 (22) | 0.20 | 23.5 |
| (b) | L4 | 96.0 | 0.2 | 0.2 | 3.6 | 19 | 95.5 (22) | 0.17 | 23.8 |
| (c) | L4 | 94.8 | 0.4 | 0.8 | 4.0 | 25 | 100.0 (22) | 0.19 | 23.7 |

## Outcomes, sem_course_w14

| config | level | success | collision | track exit | stalled | feasible failures (n) | correct stop, no-route | min clearance p5 [m] | time to goal [s] |
|---|---|---|---|---|---|---|---|---|---|
| (a)+filter | L0 | 98.5 | 0.0 | 0.6 | 0.8 | 7 | 100.0 (22) | 0.27 | 23.1 |
| (a) | L0 | 99.2 | 0.0 | 0.6 | 0.2 | 4 | 100.0 (22) | 0.27 | 23.1 |
| (b) | L0 | 99.0 | 0.0 | 0.4 | 0.6 | 5 | 100.0 (22) | 0.27 | 23.2 |
| (c) | L0 | 99.0 | 0.0 | 0.4 | 0.6 | 5 | 100.0 (22) | 0.27 | 23.1 |
| (a)+filter | L1 | 99.4 | 0.0 | 0.2 | 0.4 | 3 | 100.0 (22) | 0.26 | 23.1 |
| (a) | L1 | 99.4 | 0.0 | 0.2 | 0.4 | 3 | 100.0 (22) | 0.26 | 23.1 |
| (b) | L1 | 98.5 | 0.0 | 0.2 | 1.3 | 7 | 100.0 (22) | 0.24 | 23.1 |
| (c) | L1 | 98.1 | 0.0 | 0.2 | 1.7 | 9 | 100.0 (22) | 0.23 | 23.1 |
| (a)+filter | L2 | 99.2 | 0.0 | 0.4 | 0.4 | 4 | 100.0 (22) | 0.26 | 23.2 |
| (a) | L2 | 99.4 | 0.0 | 0.4 | 0.2 | 3 | 100.0 (22) | 0.26 | 23.2 |
| (b) | L2 | 99.2 | 0.0 | 0.2 | 0.6 | 4 | 100.0 (22) | 0.26 | 23.2 |
| (c) | L2 | 99.4 | 0.0 | 0.2 | 0.4 | 3 | 100.0 (22) | 0.26 | 23.2 |
| (a)+filter | L3 | 98.5 | 0.0 | 0.2 | 1.3 | 7 | 90.9 (22) | 0.25 | 23.3 |
| (a) | L3 | 99.8 | 0.0 | 0.0 | 0.2 | 1 | 90.9 (22) | 0.26 | 23.3 |
| (b) | L3 | 98.7 | 0.0 | 0.0 | 1.3 | 6 | 100.0 (22) | 0.25 | 23.3 |
| (c) | L3 | 98.3 | 0.0 | 0.2 | 1.5 | 8 | 95.5 (22) | 0.25 | 23.3 |
| (a)+filter | L4 | 96.7 | 0.0 | 0.4 | 2.9 | 16 | 90.9 (22) | 0.26 | 23.6 |
| (a) | L4 | 99.0 | 0.0 | 0.2 | 0.8 | 5 | 90.9 (22) | 0.27 | 23.5 |
| (b) | L4 | 98.7 | 0.0 | 0.0 | 1.3 | 6 | 95.5 (22) | 0.20 | 23.6 |
| (c) | L4 | 96.2 | 0.0 | 0.8 | 2.9 | 18 | 95.5 (22) | 0.22 | 23.6 |

## Failure causes (feasible scenes, all levels pooled; per level in brackets L0/L1/L2/L3/L4)

**Caveat:** `fail_cause` lists every cause the planner logged at any replan of the episode, not what ended it; the most common one ("lattice found no curvature-feasible path in any route corridor") is also logged in ~60% of *successful* episodes (column "in successes"). The two tables after this one attribute failures better: the end state of each stall, and the paired comparison of (a)+filter with (a).

### sem_course_w12

| config | outcome | n | causes |
|---|---|---|---|
| (a)+filter | exit | 8 (0/1/1/2/4) | lattice found no curvature-feasible path in any route corridor (8; in successes 61.3%); no route (A*) (1; in successes 1.4%); tracked path broke the 0.12 m acceptance tolerance in every route (1; in successes 3.5%) |
| (a)+filter | stalled | 39 (4/0/6/5/24) | lattice found no curvature-feasible path in any route corridor (34; in successes 61.3%); (none logged) (5; in successes 0.0%); tracked path broke the 0.12 m acceptance tolerance in every route (4; in successes 3.5%); no route (A*) (2; in successes 1.4%) |
| (a) | exit | 7 (0/1/1/1/4) | lattice found no curvature-feasible path in any route corridor (7; in successes 62.2%); no route (A*) (1; in successes 1.6%) |
| (a) | stalled | 6 (1/0/1/1/3) | lattice found no curvature-feasible path in any route corridor (5; in successes 62.2%); (none logged) (1; in successes 0.0%) |
| (b) | collision | 1 (0/0/0/0/1) | lattice found no curvature-feasible path in any route corridor (1; in successes 60.2%) |
| (b) | exit | 3 (1/0/0/1/1) | lattice found no curvature-feasible path in any route corridor (3; in successes 60.2%) |
| (b) | stalled | 28 (0/1/3/7/17) | lattice found no curvature-feasible path in any route corridor (27; in successes 60.2%); (none logged) (1; in successes 0.0%) |
| (b) | timeout | 1 (0/0/1/0/0) | lattice found no curvature-feasible path in any route corridor (1; in successes 60.2%) |
| (c) | collision | 2 (0/0/0/0/2) | lattice found no curvature-feasible path in any route corridor (2; in successes 62.2%); no route (A*) (1; in successes 1.6%) |
| (c) | exit | 7 (2/1/0/0/4) | lattice found no curvature-feasible path in any route corridor (7; in successes 62.2%); tracked path broke the 0.12 m acceptance tolerance in every route (1; in successes 3.2%); no route (A*) (1; in successes 1.6%) |
| (c) | stalled | 32 (1/0/5/7/19) | lattice found no curvature-feasible path in any route corridor (30; in successes 62.2%); (none logged) (2; in successes 0.0%); no route (A*) (2; in successes 1.6%) |

### sem_course_w14

| config | outcome | n | causes |
|---|---|---|---|
| (a)+filter | exit | 9 (3/1/2/1/2) | lattice found no curvature-feasible path in any route corridor (9; in successes 59.7%) |
| (a)+filter | stalled | 28 (4/2/2/6/14) | lattice found no curvature-feasible path in any route corridor (23; in successes 59.7%); (none logged) (5; in successes 0.0%); tracked path broke the 0.12 m acceptance tolerance in every route (2; in successes 2.8%); no route (A*) (1; in successes 1.0%) |
| (a) | exit | 7 (3/1/2/0/1) | lattice found no curvature-feasible path in any route corridor (7; in successes 60.0%) |
| (a) | stalled | 9 (1/2/1/1/4) | lattice found no curvature-feasible path in any route corridor (6; in successes 60.0%); (none logged) (3; in successes 0.0%) |
| (b) | exit | 4 (2/1/1/0/0) | lattice found no curvature-feasible path in any route corridor (4; in successes 59.7%); tracked path broke the 0.12 m acceptance tolerance in every route (1; in successes 1.1%) |
| (b) | stalled | 24 (3/6/3/6/6) | lattice found no curvature-feasible path in any route corridor (16; in successes 59.7%); (none logged) (8; in successes 0.0%) |
| (c) | exit | 9 (2/1/1/1/4) | lattice found no curvature-feasible path in any route corridor (9; in successes 59.7%); no route (A*) (1; in successes 1.4%) |
| (c) | stalled | 34 (3/8/2/7/14) | lattice found no curvature-feasible path in any route corridor (25; in successes 59.7%); (none logged) (9; in successes 0.0%); tracked path broke the 0.12 m acceptance tolerance in every route (2; in successes 3.0%); no route (A*) (1; in successes 1.4%) |

## Stalls: what held the car at the end (feasible scenes, all levels pooled)

"refusing": the last command before the end was a brake (planner refusal, or for (a)+filter the planner or its filter; the CSV does not separate the two); "plan, held by the emergency check": the planner had a plan and slow_not_stop's emergency check (stopping-distance circle test) kept the car stationary.

| preset | config | stalls | refusing | plan, held by the emergency check | with >= 1 emergency brake |
|---|---|---|---|---|---|
| sem_course_w12 | (a)+filter | 39 | 39 | 0 | 36 |
| sem_course_w12 | (a) | 6 | 5 | 1 | 6 |
| sem_course_w12 | (b) | 29 | 27 | 2 | 29 |
| sem_course_w12 | (c) | 32 | 28 | 4 | 31 |
| sem_course_w14 | (a)+filter | 28 | 28 | 0 | 24 |
| sem_course_w14 | (a) | 9 | 6 | 3 | 8 |
| sem_course_w14 | (b) | 24 | 16 | 8 | 22 |
| sem_course_w14 | (c) | 34 | 25 | 9 | 32 |

## (a)+filter vs (a), paired by seed (feasible scenes)

Failures of (a)+filter where (a) succeeds on the same seed and level come from the filter and its near-field memory (the only difference). McNemar exact, two-sided.

| preset | level | (a)+filter | (a) | filter-only failures (by outcome) | (a)-only failures | p |
|---|---|---|---|---|---|---|
| sem_course_w12 | L0 | 99.2 | 99.8 | 3 (stalled 3) | 0 | 0.250 |
| sem_course_w12 | L1 | 99.8 | 99.8 | 0 () | 0 | 1.000 |
| sem_course_w12 | L2 | 98.5 | 99.6 | 5 (stalled 5) | 0 | 0.062 |
| sem_course_w12 | L3 | 98.5 | 99.6 | 6 (stalled 4, exit 2) | 1 | 0.125 |
| sem_course_w12 | L4 | 94.1 | 98.5 | 25 (stalled 21, exit 4) | 4 | 0.000 |
| sem_course_w14 | L0 | 98.5 | 99.2 | 3 (stalled 3) | 0 | 0.250 |
| sem_course_w14 | L1 | 99.4 | 99.4 | 1 (stalled 1) | 1 | 1.000 |
| sem_course_w14 | L2 | 99.2 | 99.4 | 1 (stalled 1) | 0 | 1.000 |
| sem_course_w14 | L3 | 98.5 | 99.8 | 6 (stalled 5, exit 1) | 0 | 0.031 |
| sem_course_w14 | L4 | 96.7 | 99.0 | 13 (stalled 12, exit 1) | 2 | 0.007 |

## slow_not_stop metrics (all scenes, mean per episode)

| preset | config | level | time at 4 km/h [s] | distance at 4 km/h [m] | emergency brakes | stop-line brakes | light-brake events | braking events | speed changes | stop within 3.5 m (of reached) | collisions nominal / slow / braking |
|---|---|---|---|---|---|---|---|---|---|---|---|
| sem_course_w12 | (a)+filter | L0 | 0.9 | 1.0 | 0.06 | 1.47 | 0.69 | 2.17 | 3.4 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter | L1 | 0.8 | 0.9 | 0.07 | 1.46 | 1.06 | 2.51 | 4.4 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter | L2 | 1.0 | 1.3 | 0.11 | 1.45 | 2.44 | 3.89 | 7.5 | 100.0% (488) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter | L3 | 1.6 | 2.2 | 0.15 | 1.48 | 6.44 | 7.86 | 16.9 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter | L4 | 2.3 | 3.5 | 0.40 | 1.51 | 11.30 | 12.87 | 28.2 | 100.0% (485) | 0 / 0 / 0 |
| sem_course_w12 | (a) | L0 | 0.8 | 0.9 | 0.06 | 1.47 | 0.56 | 2.05 | 3.2 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a) | L1 | 0.8 | 0.9 | 0.06 | 1.46 | 0.90 | 2.35 | 4.0 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a) | L2 | 0.9 | 1.1 | 0.08 | 1.45 | 1.98 | 3.42 | 6.5 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a) | L3 | 1.4 | 1.9 | 0.11 | 1.47 | 5.18 | 6.61 | 14.3 | 100.0% (490) | 0 / 1 / 0 |
| sem_course_w12 | (a) | L4 | 2.0 | 3.0 | 0.27 | 1.51 | 9.83 | 11.37 | 25.1 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (b) | L0 | 0.7 | 0.8 | 0.06 | 1.46 | 0.49 | 1.97 | 3.1 | 100.0% (489) | 0 / 0 / 0 |
| sem_course_w12 | (b) | L1 | 0.8 | 0.9 | 0.07 | 1.45 | 0.80 | 2.27 | 3.8 | 100.0% (489) | 0 / 0 / 0 |
| sem_course_w12 | (b) | L2 | 1.1 | 1.4 | 0.26 | 1.49 | 1.80 | 3.42 | 6.5 | 100.0% (488) | 0 / 0 / 0 |
| sem_course_w12 | (b) | L3 | 1.9 | 2.8 | 0.16 | 1.47 | 4.74 | 6.17 | 12.9 | 100.0% (487) | 0 / 0 / 0 |
| sem_course_w12 | (b) | L4 | 3.2 | 4.8 | 0.39 | 1.47 | 8.47 | 9.93 | 21.5 | 100.0% (482) | 1 / 0 / 0 |
| sem_course_w12 | (c) | L0 | 0.8 | 0.9 | 0.06 | 1.46 | 0.54 | 2.02 | 3.1 | 100.0% (489) | 0 / 0 / 0 |
| sem_course_w12 | (c) | L1 | 0.9 | 1.0 | 0.06 | 1.46 | 0.90 | 2.34 | 4.0 | 100.0% (489) | 0 / 0 / 0 |
| sem_course_w12 | (c) | L2 | 1.1 | 1.4 | 0.11 | 1.48 | 1.83 | 3.29 | 6.3 | 100.0% (489) | 0 / 0 / 0 |
| sem_course_w12 | (c) | L3 | 2.0 | 2.9 | 0.21 | 1.49 | 4.99 | 6.44 | 13.7 | 100.0% (488) | 0 / 0 / 0 |
| sem_course_w12 | (c) | L4 | 3.3 | 5.0 | 0.39 | 1.47 | 8.80 | 10.24 | 22.4 | 100.0% (489) | 2 / 0 / 0 |
| sem_course_w12 | (a)+filter, coasting | L0 | 0.8 | 1.1 | 0.05 | 1.47 | 0.00 | 1.52 | 3.3 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter, coasting | L1 | 0.7 | 0.9 | 0.07 | 1.47 | 0.00 | 1.54 | 4.4 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter, coasting | L2 | 0.9 | 1.3 | 0.11 | 1.47 | 0.00 | 1.58 | 7.8 | 100.0% (487) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter, coasting | L3 | 1.4 | 2.2 | 0.17 | 1.48 | 0.00 | 1.65 | 16.5 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w12 | (a)+filter, coasting | L4 | 2.2 | 3.5 | 0.30 | 1.46 | 0.00 | 1.76 | 27.7 | 100.0% (485) | 1 / 0 / 0 |
| sem_course_w14 | (a)+filter | L0 | 0.9 | 1.1 | 0.06 | 1.47 | 0.64 | 2.10 | 3.2 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter | L1 | 0.8 | 1.0 | 0.06 | 1.46 | 0.94 | 2.40 | 4.1 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter | L2 | 1.0 | 1.3 | 0.08 | 1.47 | 2.23 | 3.68 | 7.0 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter | L3 | 1.4 | 2.0 | 0.13 | 1.46 | 5.51 | 6.89 | 14.5 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter | L4 | 2.1 | 3.1 | 0.29 | 1.46 | 9.84 | 11.30 | 24.6 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a) | L0 | 0.8 | 1.0 | 0.06 | 1.47 | 0.58 | 2.05 | 3.2 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a) | L1 | 0.8 | 0.9 | 0.06 | 1.45 | 0.87 | 2.32 | 4.0 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a) | L2 | 0.9 | 1.1 | 0.07 | 1.47 | 1.80 | 3.27 | 6.2 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (a) | L3 | 1.3 | 1.8 | 0.10 | 1.46 | 4.60 | 6.00 | 12.7 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a) | L4 | 1.9 | 2.7 | 0.11 | 1.46 | 8.65 | 9.98 | 21.9 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (b) | L0 | 0.8 | 0.9 | 0.06 | 1.47 | 0.57 | 2.05 | 3.2 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (b) | L1 | 0.8 | 1.0 | 0.13 | 1.47 | 0.79 | 2.32 | 3.9 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (b) | L2 | 1.1 | 1.4 | 0.08 | 1.46 | 1.74 | 3.17 | 5.9 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (b) | L3 | 1.9 | 2.7 | 0.23 | 1.48 | 4.58 | 6.10 | 12.7 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (b) | L4 | 2.9 | 4.3 | 0.24 | 1.46 | 7.68 | 9.07 | 19.7 | 100.0% (488) | 0 / 0 / 0 |
| sem_course_w14 | (c) | L0 | 0.9 | 1.0 | 0.06 | 1.47 | 0.59 | 2.07 | 3.2 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (c) | L1 | 0.8 | 1.0 | 0.14 | 1.45 | 0.80 | 2.35 | 3.9 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (c) | L2 | 1.1 | 1.4 | 0.09 | 1.45 | 1.77 | 3.21 | 6.0 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (c) | L3 | 1.8 | 2.6 | 0.21 | 1.47 | 4.36 | 5.85 | 12.2 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w14 | (c) | L4 | 2.9 | 4.3 | 0.25 | 1.49 | 7.62 | 9.00 | 19.7 | 100.0% (485) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter, coasting | L0 | 0.8 | 1.1 | 0.06 | 1.47 | 0.00 | 1.53 | 3.2 | 100.0% (492) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter, coasting | L1 | 0.7 | 1.0 | 0.06 | 1.45 | 0.00 | 1.51 | 4.1 | 100.0% (491) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter, coasting | L2 | 0.9 | 1.2 | 0.10 | 1.46 | 0.00 | 1.56 | 6.9 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter, coasting | L3 | 1.3 | 2.0 | 0.11 | 1.46 | 0.00 | 1.58 | 14.2 | 100.0% (490) | 0 / 0 / 0 |
| sem_course_w14 | (a)+filter, coasting | L4 | 1.9 | 3.1 | 0.16 | 1.46 | 0.00 | 1.61 | 23.9 | 100.0% (490) | 0 / 0 / 0 |

## Coasting sensitivity: (a)+filter, light braking vs coasting (feasible success, McNemar)

| preset | level | light braking | coasting | brake-only / coast-only | p |
|---|---|---|---|---|---|
| sem_course_w12 | L0 | 99.2 | 99.2 | 0 / 0 | 1.000 |
| sem_course_w12 | L1 | 99.8 | 99.6 | 1 / 0 | 1.000 |
| sem_course_w12 | L2 | 98.5 | 98.1 | 4 / 2 | 0.688 |
| sem_course_w12 | L3 | 98.5 | 99.0 | 3 / 5 | 0.727 |
| sem_course_w12 | L4 | 94.1 | 94.8 | 15 / 18 | 0.728 |
| sem_course_w14 | L0 | 98.5 | 98.5 | 0 / 0 | 1.000 |
| sem_course_w14 | L1 | 99.4 | 99.2 | 1 / 0 | 1.000 |
| sem_course_w14 | L2 | 99.2 | 98.3 | 5 / 1 | 0.219 |
| sem_course_w14 | L3 | 98.5 | 99.2 | 3 / 6 | 0.508 |
| sem_course_w14 | L4 | 96.7 | 96.7 | 13 / 13 | 1.000 |

## Opponent proposal (existing rule: best classical observed config per level by feasible-scene success, among (a), (b), (c), chosen from these runs alone)

| preset | level | (a) | (b) | (c) | best | runner-up margin (scenes) | (a)+filter |
|---|---|---|---|---|---|---|---|
| sem_course_w12 | L0 | 99.8 | 99.8 | 99.4 | (a) (tie (a) = (b): the rule does not decide) | 0 | 99.2 |
| sem_course_w12 | L1 | 99.8 | 99.8 | 99.8 | (a) (tie (a) = (b) = (c): the rule does not decide) | 0 | 99.8 |
| sem_course_w12 | L2 | 99.6 | 99.2 | 99.0 | (a) | 2 | 98.5 |
| sem_course_w12 | L3 | 99.6 | 98.3 | 98.5 | (a) | 5 | 98.5 |
| sem_course_w12 | L4 | 98.5 | 96.0 | 94.8 | (a) | 12 | 94.1 |
| sem_course_w14 | L0 | 99.2 | 99.0 | 99.0 | (a) | 1 | 98.5 |
| sem_course_w14 | L1 | 99.4 | 98.5 | 98.1 | (a) | 4 | 99.4 |
| sem_course_w14 | L2 | 99.4 | 99.2 | 99.4 | (a) (tie (a) = (c): the rule does not decide) | 0 | 99.2 |
| sem_course_w14 | L3 | 99.8 | 98.7 | 98.3 | (a) | 5 | 98.5 |
| sem_course_w14 | L4 | 99.0 | 98.7 | 96.2 | (a) | 1 | 96.7 |
