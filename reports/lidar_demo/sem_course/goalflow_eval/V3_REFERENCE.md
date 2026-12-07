# v3 GoalFlow reference (step 4): course v1, simulator v3, goalflow_juno, seed 0 B_best

The equivalence gate failed, so this is `goalflow_juno` (torch rollout, shadow samples), setting E, dev seeds 800000-800499
x L0-L4, `--odometry rigid --maploc bounded`. **R1 / R2 (v1) vs v3 changes odometry and map localisation together**; the
rollout backend is unchanged (torch in both).

## w12 (`V3_seed0_B_best_w12_goalflow_juno`, 2500 episodes, 06:26-11:07)

### vs R1 (simulator v1, same planner and checkpoint)

| level | R1 (v1): success % (feasible) | V3: success % | R1 (v1) coll / stall / exit | V3 coll / stall / exit | McNemar b (R1 (v1) only) / c (V3 only), p |
|---|---|---|---|---|---|
| L0 | 96.4 (461/478) | 96.4 (461/478) | 0 / 29 / 10 | 0 / 29 / 10 | 0 / 0, p = 1 |
| L1 | 95.6 (457/478) | 95.8 (458/478) | 0 / 35 / 8 | 0 / 31 / 10 | 5 / 6, p = 1 |
| L2 | 94.4 (451/478) | 95.6 (457/478) | 0 / 44 / 4 | 0 / 39 / 3 | 9 / 15, p = 0.307 |
| L3 | 93.5 (447/478) | 95.2 (455/478) | 0 / 52 / 1 | 0 / 44 / 1 | 8 / 16, p = 0.152 |
| L4 | 88.9 (425/478) | 91.4 (437/478) | 0 / 74 / 1 | 0 / 60 / 3 | 18 / 30, p = 0.111 |
| all | 93.8 | 94.9 | 0 / 234 / 24 | 0 / 203 / 27 | |

### vs (a) on v3 (same seeds)

| level | (a) v3: success % (feasible) | GoalFlow v3: success % | (a) v3 coll / stall / exit | GoalFlow v3 coll / stall / exit | McNemar b ((a) v3 only) / c (GoalFlow v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 96.4 (461/478) | 0 / 22 / 0 | 0 / 29 / 10 | 17 / 1, p = 0.000145 |
| L1 | 99.6 (476/478) | 95.8 (458/478) | 0 / 20 / 3 | 0 / 31 / 10 | 20 / 2, p = 0.000121 |
| L2 | 99.4 (475/478) | 95.6 (457/478) | 1 / 20 / 3 | 0 / 39 / 3 | 21 / 3, p = 0.000277 |
| L3 | 99.8 (477/478) | 95.2 (455/478) | 0 / 19 / 3 | 0 / 44 / 1 | 23 / 1, p = 2.98e-06 |
| L4 | 99.6 (476/478) | 91.4 (437/478) | 0 / 20 / 4 | 0 / 60 / 3 | 41 / 2, p = 2.15e-10 |
| all | 99.6 | 94.9 | 1 / 101 / 13 | 0 / 203 / 27 | |

- **Success 94.9%** (R1 93.8%), **no collision**. No level differs from R1 (L4 18 / 30, p = 0.11). (a) on v3 is better
  at every level (p <= 3e-4; L4 99.6 vs 91.4%).
- **Stalls (feasible): 107, of which 57 (53%) are false alarms** (held path clear of the true pins, >= 0.12 m) and
  50 are truly blocked. By level, false / blocked: L0 0 / 9, L1 9 / 6, L2 12 / 7, L3 12 / 11, L4 24 / 17. A clear
  candidate existed in 71 of the 107. (a) succeeds on every one of these seeds. Details: `diagnostic/DIAGNOSTIC.md`,
  `stalls.csv`.
- **Exits (feasible): 15** (L0 8, L1 5, L2 2; none at L3 / L4). All replayed (all reproduce) and classified: **15 / 15
  class (ii)** (the chosen path crosses the true edge while clear of the observed one), 0 (i) / (iii) / (iv).
  - They concentrate on a few low-noise seeds (800052, 800113, 800123, 800182, 800254, ... at several levels); the
    three rendered L0 exits (800052, 800113, 800115) are the same seeds R1 rendered.
  - Those three leave on the right, 7.0 m before to 1.6 m after the goal line, after the stop. This is consistent with
    the goal-line-corner mechanism seen for (a) (`baselines_v3/POST_STOP_NOTE.md`), not checked for the others. `diagnostic/EXIT_CLASSES.md`, `exits_classified.csv`.
- **Before / after the stop-line stop** (feasible failures): 35 before / 87 after.
- **Plan time** over the whole run (all scans, 6 workers in parallel):
  - plan calls: 546,538 scans, p50 154.9 ms, p90 189.3 ms, p99 217.8 ms, max 732.5 ms, mean 157.1 ms;
  - brake calls: 75,873 scans, p50 172.9 ms, p99 231.2 ms;
  - R1: plan p50 155.8 ms, p99 220.0 ms, max 1055.7 ms.

## w14 (`V3_seed0_B_best_w14_goalflow_juno`, 2500 episodes, 11:10-15:51)

### vs R2 (simulator v1, same planner and checkpoint)

| level | R2 (v1): success % (feasible) | V3: success % | R2 (v1) coll / stall / exit | V3 coll / stall / exit | McNemar b (R2 (v1) only) / c (V3 only), p |
|---|---|---|---|---|---|
| L0 | 98.5 (471/478) | 98.5 (471/478) | 0 / 22 / 7 | 0 / 22 / 7 | 0 / 0, p = 1 |
| L1 | 96.9 (463/478) | 97.3 (465/478) | 0 / 31 / 6 | 0 / 27 / 8 | 4 / 6, p = 0.754 |
| L2 | 96.2 (460/478) | 95.6 (457/478) | 0 / 33 / 7 | 0 / 40 / 3 | 11 / 8, p = 0.648 |
| L3 | 95.0 (454/478) | 95.0 (454/478) | 0 / 45 / 1 | 0 / 44 / 2 | 13 / 13, p = 1 |
| L4 | 92.7 (443/478) | 93.9 (449/478) | 0 / 55 / 2 | 0 / 49 / 2 | 13 / 19, p = 0.377 |
| all | 95.9 | 96.1 | 0 / 186 / 23 | 0 / 182 / 22 | |

### vs (a) on v3 (same seeds)

| level | (a) v3: success % (feasible) | GoalFlow v3: success % | (a) v3 coll / stall / exit | GoalFlow v3 coll / stall / exit | McNemar b ((a) v3 only) / c (GoalFlow v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 98.5 (471/478) | 0 / 23 / 3 | 0 / 22 / 7 | 7 / 4, p = 0.549 |
| L1 | 99.4 (475/478) | 97.3 (465/478) | 0 / 24 / 1 | 0 / 27 / 8 | 12 / 2, p = 0.0129 |
| L2 | 100.0 (478/478) | 95.6 (457/478) | 0 / 22 / 0 | 0 / 40 / 3 | 21 / 0, p = 9.54e-07 |
| L3 | 99.6 (476/478) | 95.0 (454/478) | 1 / 22 / 1 | 0 / 44 / 2 | 23 / 1, p = 2.98e-06 |
| L4 | 99.4 (475/478) | 93.9 (449/478) | 1 / 23 / 1 | 0 / 49 / 2 | 27 / 1, p = 2.16e-07 |
| all | 99.5 | 96.1 | 2 / 114 / 6 | 0 / 182 / 22 | |

- **Success 96.1%** (R2 95.9%), **no collision**. No level differs from R2. (a) on v3 is better at L1-L4 (p <= 0.013;
  L4 99.4 vs 93.9%); L0 does not differ (7 / 4).
- **Stalls (feasible): 86, of which 55 (64%) are false alarms** and 31 are truly blocked. By level, false / blocked:
  L0 0 / 4, L1 6 / 4, L2 14 / 6, L3 16 / 7, L4 19 / 10. A clear candidate existed in 67 of the 86. (a) succeeds on 82
  of these seeds (stalls on 3, collides on 1). `diagnostic/DIAGNOSTIC.md`, `stalls.csv`.
- **Exits (feasible): 8** (L0 3, L1 3, L2 1, L3 1), all replayed (all reproduce): **7 class (ii), 1 unclassifiable**
  (L3 800254: the last call before the exit was a brake).
  - Seeds 800254 and 800499 account for 6 of the 8, at several levels.
  - Unlike w12, two of the rendered exits (800254, 800499 at L0) leave on the right **before** the stop line (about 2 m
    before it, 14-15 m before the goal); 800475 leaves 6.4 m after the stop.
  - `diagnostic/EXIT_CLASSES.md`, `exits_classified.csv`.
- **Before / after the stop-line stop** (feasible failures): 30 before / 63 after / 1 crossed the line without a stop.
- **Plan time** over the whole run:
  - plan calls: 547,663 scans, p50 156.3 ms, p90 188.2 ms, p99 216.4 ms, max 546.8 ms, mean 157.0 ms;
  - brake calls: 68,303 scans, p50 174.5 ms, p99 230.7 ms;
  - R2: plan p50 158.5 ms, p99 226.2 ms, max 1341.3 ms.

## Summary (step 4)

| run | success | L4 | coll / stall / exit (all episodes) | stalls false alarm | exits (ii) | vs (a) v3 |
|---|---|---|---|---|---|---|
| V3 w12 | 94.9 (R1 93.8) | 91.4 (R1 88.9) | 0 / 203 / 27 | 57 / 107 (53%) | 15 / 15 | worse at L0-L4 |
| V3 w14 | 96.1 (R2 95.9) | 93.9 (R2 92.7) | 0 / 182 / 22 | 55 / 86 (64%) | 7 / 7 classified | worse at L1-L4 |

- On v3, GoalFlow (goalflow_juno, seed 0 B_best) keeps its v1 level (no level differs from R1 / R2) and has no
  collision in 5000 episodes.
- It stays clearly below (a) on v3. Stalls are the main gap: about 2x (a)'s, and more than half are false alarms with a
  clear candidate available.
- Exits are few and all class (ii).
- Plan time is unchanged from v1 (p50 about 155 ms, p99 about 217 ms); v3 removes the v1 latency outliers (max 547-733
  vs 1056-1341 ms).
