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
