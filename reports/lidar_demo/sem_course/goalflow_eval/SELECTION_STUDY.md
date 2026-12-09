# Selection study: likelihood-based path selection (offline, read-only; 2026-12-07)

DEVIATIONS "SELECTION STUDY" (rule and set-A list fixed before running). Script: `scripts/selection_study.py`; numbers: `SELECTION_STUDY.json`. **All scans are recorded simulator-v1 scans** (R1 / R2 / R7: additive odometry, map through odometry), replayed with each run's exact settings; every override restores the random state, and each replay must reproduce its row. Nothing in the planner or in goalflow_juno changed.

## Set A: normal driving (R1 successes, 500 plan scans)

Episodes 100 (replays reproducing their row: 100); scans 500 of 500. Check: S0 (circle mask) = the planner's choice on 500 of 500 scans; samples equal to the planner's (max abs diff 0 m).

| variant | mask | differs from S0 | ADE to teacher p50 / p90 (m) | true-pin clearance p5 / p50 (m) | crosses true edge | crosses observed edge | raw kappa-feasible | brake rate |
|---|---|---|---|---|---|---|---|---|
| S0 | circle | 0.0% | 0.138 / 0.614 | 0.330 / 1.160 | 0 | 4 | 38.0% | 0.0% |
| S1 | circle | 13.0% | 0.137 / 0.587 | 0.330 / 1.160 | 0 | 9 | 39.4% | 0.0% |
| S2 | circle | 98.4% | 0.139 / 0.592 | 0.342 / 1.157 | 0 | 9 | 65.0% | 0.0% |
| S3 | circle | 98.6% | 0.139 / 0.608 | 0.342 / 1.158 | 0 | 9 | 64.8% | 0.0% |
| G2 | circle | 98.6% | 0.139 / 0.592 | 0.342 / 1.155 | 0 | 9 | 65.4% | 0.0% |
| S0 | circle+edge | 0.0% | 0.140 / 0.619 | 0.327 / 1.158 | 0 | 0 | 37.9% | 0.2% |
| S1 | circle+edge | 12.4% | 0.140 / 0.603 | 0.327 / 1.158 | 0 | 0 | 38.9% | 0.2% |
| S2 | circle+edge | 98.0% | 0.140 / 0.609 | 0.328 / 1.157 | 0 | 0 | 64.9% | 0.2% |
| S3 | circle+edge | 98.2% | 0.140 / 0.615 | 0.328 / 1.158 | 0 | 0 | 64.7% | 0.2% |
| G2 | circle+edge | 98.2% | 0.140 / 0.609 | 0.328 / 1.154 | 0 | 0 | 65.1% | 0.2% |

G2 distinct goals per scan: before (S0's goals) mean 2.77 {3: 401, 2: 82, 1: 17}, after mean 3.00 {3: 500}. Teacher braked (no ADE) on 1 scans.

## Set B: exit decision scans (the 32 class (ii) exits of R1 + R2 + R7)

Episodes 32 (replays reproducing their row: 32); scans 32 of 32. Check: S0 (circle mask) = the planner's choice on 32 of 32 scans; samples equal to the planner's (max abs diff 0 m).

| variant | mask | differs from S0 | ADE to teacher p50 / p90 (m) | true-pin clearance p5 / p50 (m) | crosses true edge | crosses observed edge | raw kappa-feasible | brake rate |
|---|---|---|---|---|---|---|---|---|
| S0 | circle | 0.0% | 0.250 / 0.836 | 1.169 / 4.411 | 32 | 32 | 34.4% | 0.0% |
| S1 | circle | 12.5% | 0.250 / 0.836 | 1.169 / 4.411 | 32 | 32 | 34.4% | 0.0% |
| S2 | circle | 100.0% | 0.243 / 0.834 | 1.169 / 4.411 | 32 | 32 | 53.1% | 0.0% |
| S3 | circle | 100.0% | 0.244 / 0.834 | 1.169 / 4.411 | 32 | 32 | 46.9% | 0.0% |
| G2 | circle | 100.0% | 0.244 / 0.834 | 1.169 / 4.411 | 32 | 32 | 62.5% | 0.0% |
| S0 | circle+edge | 0.0% | 0.498 / 0.578 | 1.405 / 5.103 | 1 | 0 | 21.4% | 56.2% |
| S1 | circle+edge | 28.1% | 0.492 / 0.577 | 1.405 / 5.103 | 2 | 0 | 28.6% | 56.2% |
| S2 | circle+edge | 43.8% | 0.496 / 0.577 | 1.428 / 5.102 | 2 | 0 | 21.4% | 56.2% |
| S3 | circle+edge | 43.8% | 0.496 / 0.577 | 1.428 / 5.102 | 2 | 0 | 21.4% | 56.2% |
| G2 | circle+edge | 65.6% | 0.496 / 0.922 | 1.113 / 4.741 | 2 | 0 | 14.3% | 34.4% |

G2 distinct goals per scan: before (S0's goals) mean 2.00 {2: 30, 1: 1, 3: 1}, after mean 3.00 {3: 32}. Teacher braked (no ADE) on 4 scans.

## Set C: pre-stall scans (65 real-pin stalls, last 10 plan scans before the stall's first brake)

Episodes 65 (replays reproducing their row: 65); scans 650 of 650. Check: S0 (circle mask) = the planner's choice on 650 of 650 scans; samples equal to the planner's (max abs diff 0 m).

| variant | mask | differs from S0 | ADE to teacher p50 / p90 (m) | true-pin clearance p5 / p50 (m) | crosses true edge | crosses observed edge | raw kappa-feasible | brake rate |
|---|---|---|---|---|---|---|---|---|
| S0 | circle | 0.0% | 0.143 / 0.538 | 0.122 / 0.215 | 26 | 49 | 15.7% | 0.0% |
| S1 | circle | 22.3% | 0.142 / 0.528 | 0.123 / 0.215 | 26 | 58 | 14.6% | 0.0% |
| S2 | circle | 94.6% | 0.143 / 0.538 | 0.124 / 0.217 | 29 | 64 | 32.0% | 0.0% |
| S3 | circle | 94.0% | 0.141 / 0.529 | 0.123 / 0.215 | 29 | 64 | 32.2% | 0.0% |
| G2 | circle | 95.2% | 0.142 / 0.541 | 0.124 / 0.218 | 28 | 62 | 31.5% | 0.5% |
| S0 | circle+edge | 0.0% | 0.150 / 0.527 | 0.122 / 0.215 | 0 | 0 | 16.5% | 6.8% |
| S1 | circle+edge | 20.6% | 0.150 / 0.509 | 0.122 / 0.215 | 0 | 0 | 15.3% | 6.8% |
| S2 | circle+edge | 88.2% | 0.152 / 0.518 | 0.123 / 0.216 | 0 | 0 | 32.8% | 6.8% |
| S3 | circle+edge | 87.4% | 0.152 / 0.513 | 0.123 / 0.215 | 0 | 0 | 33.0% | 6.8% |
| G2 | circle+edge | 89.1% | 0.153 / 0.518 | 0.123 / 0.217 | 0 | 0 | 32.2% | 6.9% |

G2 distinct goals per scan: before (S0's goals) mean 2.62 {2: 189, 3: 433, 1: 28}, after mean 3.00 {3: 650}. Teacher braked (no ADE) on 114 scans.

## Pre-registered rule

| variant | mask | A: ADE p50 <= S0 | A: clearance p5 >= S0 - 0.02 | A: brake +<= 1 pt | B: fewer true-edge crossings | qualifies |
|---|---|---|---|---|---|---|
| S1 | circle | yes | yes | yes | no | **no** |
| S1 | circle+edge | yes | yes | yes | no | **no** |
| S2 | circle | no | yes | yes | no | **no** |
| S2 | circle+edge | no | yes | yes | no | **no** |
| S3 | circle | no | yes | yes | no | **no** |
| S3 | circle+edge | no | yes | yes | no | **no** |
| G2 | circle | no | yes | yes | no | **no** |
| G2 | circle+edge | no | yes | yes | no | **no** |

**Selected for a closed-loop pilot: none** (contact sheets show the lowest set-A ADE variant instead: S1, mask circle).

Contact sheets (set B, S0 left, the variant right; grey = rejected by the mask, green = passing, blue = chosen, orange dashed = teacher, black = true pins, purple dashed = filter circles, red = LiDAR hits, grey dots = observed edge): `selection_study/sheet_R1_L0_800254.png`, `selection_study/sheet_R1_L0_800499.png`, `selection_study/sheet_R2_L0_800254.png`

## Disclosure: one rerun

The first full run had a bug in mask (ii): the observed-edge check called `observed_collision_exact(..., margin=0)`.
That flags `distance < 0`, and the box-to-point distance is exactly 0 for an edge point inside the box, so the mask never
rejected anything. It was found while checking the first report (mask (ii) identical to mask (i) everywhere, while
67-100% of the set-B candidates crossed the true edge), before any result was reported. The fix matches the
pre-registered definition (reject if the footprint contains an observed edge point: minimum box-to-point distance 0).
All 197 replays were rerun; the numbers above are from the rerun. Mask (i) numbers are identical in both runs.

## Per variant

- **S1 (raw goal log-probability).** It differs from S0 on 13% of normal scans and slightly lowers ADE (p50 0.137 vs 0.138,
  p90 0.587 vs 0.614 with the circle mask), with the same clearance and no brakes. On the exit scans it changes nothing
  that matters: 32 of 32 still cross the true edge with the circle mask; 2 vs S0's 1 with the edge mask. It **fails
  only the set-B criterion**.
- **S2 (S1 + log sample density, lambda 1).** It changes almost every choice (98%), towards the dense centre of a goal
  group. That nearly doubles the share of curvature-feasible raw paths (65% vs 38%) and raises p5 pin clearance by
  0.012 m (circle mask). ADE p50 is 0.001 m worse (0.139 vs 0.138; p90 better), so it fails the strict "not worse"
  criterion. No effect on the exit scans.
- **S3 (S2 + progress).** Like S2: ADE p50 0.139, same clearance, no set-B effect.
- **G2 (S2 with three distinct goals).** It always yields 3 distinct goals (S0: 2.77 on set A, only 2.00 on set B). With
  the edge mask on set B it brakes less than any other variant (34% vs 56%), because the third goal gives an inside
  option. But it still crosses the true edge on 2 scans vs S0's 1, and its p5 pin clearance on set B is lower
  (1.11 vs 1.41 m). It fails the ADE and set-B criteria.

## What the data say beyond the rule

1. **The edge hard check, not the selection, is what acts on exits.** On the exit decision scans, the circle-only
   variants all cross the true edge (32 / 32). With mask (ii), S0 drops to 1 / 32, but brakes on 56% of them: at that
   last plan call no candidate stays inside on more than half the scans. On the pre-stall scans (set C), mask (ii)
   removes all 26 true-edge crossings for 6.8% brakes. On normal driving it costs 0.2% brakes and +0.002 m ADE. (The
   rule compares variants to S0 with the same mask, so the mask's own effect is not a qualification.)
2. **The set-B criterion is nearly unattainable at the decision scan.** At the last plan call before an exit, the car
   is already at the edge, so 67-100% of the candidates cross the true edge from the start (fit_viz sheets show the box
   touching the line). Selection changes before that scan would need an earlier scan set.
3. **The density term improves path quality without hurting safety:** 38% -> 65% of raw paths are curvature-feasible,
   and p5 clearance is +0.01 m. If any selection change is piloted, this is the candidate, but it did not qualify, and
   nothing is proposed without Can's go.

The contact sheets show S0 vs S1 (the lowest set-A ADE, as pre-registered when none qualifies). On these three exit scans
the two choices are different samples that nearly coincide; both cross the true edge.
