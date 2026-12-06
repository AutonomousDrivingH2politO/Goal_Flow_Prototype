# R7 gate (pre-registered 2026-12-05, DEVIATIONS "the last checkpoint fixes the stalls")

Rule: R7's feasible-scene stalls over L0-L4 (w12) <= 91 (70% of R1's 130), with collisions and track exits (feasible,
L0-L4) not above R1's (0, 19).

| | R1 (seed 0, B_best, w12) | R7 (seed 0, B, w12) | limit |
|---|---|---|---|
| stalls L0 / L1 / L2 / L3 / L4 | 9 / 14 / 24 / 31 / 52 | 8 / 13 / 24 / 26 / 53 | |
| stalls total | 130 | **124** | <= 91 |
| collisions | 0 | 0 | <= 0 |
| track exits L0-L4 | 8 / 7 / 3 / 0 / 1 = 19 | 7 / 5 / 3 / 1 / 0 = 16 | <= 19 |
| success % L0-L4 | 96.4 / 95.6 / 94.4 / 93.5 / 88.9 | 96.9 / 96.2 / 94.4 / 94.4 / 88.9 | |

**Result: the gate does NOT hold** (124 > 91; collisions and exits within R1's). "The last checkpoint fixes the stalls"
is rejected; the follow-up named by the rule (change of checkpoint selection) does not apply. 2,390 feasible scenes in
both runs (478 per level).

R7 exits: 16, all replays reproduce their rows; 11 classified, all (ii); 5 unclassifiable (last call a brake). 12 of the
16 exit scenes also exited in R1. Pooled classified exits so far: R1 14 + R7 11 = 25, all (ii) (R2's 9 exits not yet
classified); the exit-fix rule needs >= 30.

## McNemar R7 vs R1 per level (record only; the gate is count-based)

Same seeds, feasible scenes (478 per level), success yes/no; exact two-sided binomial test on the discordant pairs.

| level | n | both succeed | R1 only | R7 only | both fail | p |
|---|---|---|---|---|---|---|
| L0 | 478 | 458 | 3 | 5 | 12 | 0.727 |
| L1 | 478 | 451 | 6 | 9 | 12 | 0.607 |
| L2 | 478 | 439 | 12 | 12 | 15 | 1 |
| L3 | 478 | 436 | 11 | 15 | 16 | 0.557 |
| L4 | 478 | 409 | 16 | 16 | 37 | 1 |

No level differs (all p well above 0.05): B and B_best tie in closed loop on these seeds.
