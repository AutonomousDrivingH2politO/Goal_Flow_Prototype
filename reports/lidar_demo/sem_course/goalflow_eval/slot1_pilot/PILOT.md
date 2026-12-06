# Slot 1 pilot (2026-12-06): part 1 FAILED its pass criterion; stopped before part 2

`scripts/pilot_phantomfix.py`; goalflow_juno_phantomfix, seed 0 B_best, w12, setting E, R1's settings; episode lists and
criteria in DEVIATIONS "Slot 1 PILOT" (written before running). Pilot results do not count toward acceptance.

**Part 1:** false-alarm stalls resolved **2 of 20** (criterion >= 10: **fail**); successes broken 0 of 10; collisions 0. Outcomes of the 20 stalls: {'stalled': 16, 'exit': 2, 'success': 2}. Plan time 177.0 ms mean, 228.1 ms p95 (6 workers).

| level | seed | R1 blocking circle to nearest true pin [m] | R1 held path true clearance [m] | pilot outcome | pilot blocking circle offset [m] |
|---|---|---|---|---|---|
| L1 | 800295 | 0.085 | 0.142 | stalled | 0.085 |
| L2 | 800115 | 10.509 | 9.392 | stalled | 10.509 |
| L2 | 800119 | 0.108 | 0.125 | stalled | 0.108 |
| L2 | 800217 | 0.184 | 0.245 | stalled | 0.184 |
| L2 | 800254 | 10.817 | 9.197 | exit | nan |
| L2 | 800289 | 0.094 | 0.202 | stalled | 0.094 |
| L2 | 800295 | 0.212 | 0.299 | stalled | 0.212 |
| L2 | 800358 | 0.106 | 0.165 | stalled | 0.106 |
| L2 | 800363 | 0.036 | 0.157 | stalled | 0.036 |
| L2 | 800369 | 0.027 | 0.161 | stalled | 0.027 |
| L2 | 800413 | 0.247 | 0.313 | stalled | 0.258 |
| L2 | 800499 | 3.847 | 2.578 | exit | nan |
| L3 | 800358 | 0.210 | 0.229 | stalled | 0.21 |
| L3 | 800453 | 0.106 | 0.177 | stalled | 0.119 |
| L4 | 800009 | 8.397 | 4.181 | success | nan |
| L4 | 800115 | 7.210 | 6.898 | stalled | 10.406 |
| L4 | 800123 | 3.517 | 2.019 | success | nan |
| L4 | 800217 | 0.790 | 0.635 | stalled | 0.79 |
| L4 | 800265 | 0.653 | 0.246 | stalled | 0.655 |
| L4 | 800408 | 0.956 | 1.067 | stalled | 0.956 |

## Why: the spec does not target what R1's "false alarms" mostly are

R1's 90 false-alarm stalls (held path >= 0.12 m clear of the true pins), by the distance of the blocking circle to the
nearest TRUE pin (`R1_.../diagnostic/stalls.csv`, circle_offset): **0-0.3 m: 32; 0.3-1.0 m: 33; 1-3 m: 1; >= 3 m: 24.**
65 of 90 blocking circles sit on or next to a real pin: the pin is seen every scan, so it is confirmed and never fades;
the stall comes from the circle's position / radius error against the 0.12 m filter margin with true clearances of
0.12-0.3 m (39 of 90 under 0.3 m), which persistence and decay cannot change. Only the ~25 circles >= 1 m from any pin
are phantom-like (or a non-pin object such as the stop-sign post / board). In the pilot: the 6 sampled stalls with an
offset >= 3 m gave 2 successes, 2 track exits (the car now drives on into known exit stretches: 800254, 800499 exit in
R1 / R2 / R7 at other levels) and 2 still stalled (L2 / L4 800115, offset ~10 m: a persistent object, confirmed); all
14 sampled stalls with offset < 1 m stalled again on the same circle (identical offsets).

No code-vs-spec bug found: the blocking circles of the unresolved stalls are the R1 ones (same offsets); the scenario
tests pass; flag off is identical to goalflow_juno. The pass mark (10 of 20) was unreachable by design (expected ~5).
Per the pilot rules nothing was changed and part 2 (fresh seeds 900000-900049) was not run.
