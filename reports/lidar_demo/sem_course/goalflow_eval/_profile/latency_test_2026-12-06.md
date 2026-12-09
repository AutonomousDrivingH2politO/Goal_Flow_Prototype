# Latency test, 2026-12-06 (profiling only)

`scripts/latency_test.py`; numbers in `latency_test_2026-12-06.json`. Same 216 recorded scans as
`replay_goalflow_juno_split_t1.json` (goalflow_juno, seed 0 B_best, 800001 w12 L4; re-captured with
`profile_latency.py --capture`, 216 calls, success), open loop, setting E (network on MPS, post on CPU), torch threads 1,
one process, nothing else running. Variants are overrides inside the script; nothing in `src/` changed. Order: one untimed
warm-up pass of each variant, then A B C2 C4 x 3 interleaved (uninstrumented; per-scan time = the planner's plan() time),
then one instrumented pass each for the components.

| variant | median ms/scan | p95 | mean | per-repeat median | chosen path vs A, max abs diff | chosen index differs |
|---|---|---|---|---|---|---|
| A as is | 101.6 | 133.4 | 107.3 | 101.2 / 102.7 / 101.4 | 0 (A vs A over repeats: 0) | - |
| B no shadow | **81.0** | **102.6** | 84.6 | 80.1 / 81.8 / 80.5 | 0.0 (all 3 repeats) | 0 scans |
| C2 B + overlap, 2 chunks | 92.1 | 121.5 | 97.7 | 92.6 / 92.1 / 91.7 | 0.0 | 0 scans |
| C4 B + overlap, 4 chunks | 124.4 | 182.7 | 137.0 | 125.7 / 127.7 / 119.6 | 0.0 | 0 scans |

Brake decisions identical on every scan in all variants. C2 / C4 are bit-identical to A too (tolerance was 1e-4 m).

Components (instrumented pass, ms per scan; MPS synchronised after the network pieces; in C, sample = enqueue + wait for
each chunk's copy):

| component | A | B | C2 | C4 |
|---|---|---|---|---|
| sample | 34.0 | 28.0 | 19.0 | 26.8 |
| rollout | 34.2 | 19.8 | 33.0 | 59.4 |
| edge_critic | 9.5 | 9.5 | 9.5 | 9.5 |
| perceive | 9.2 | 8.3 | 8.0 | 8.6 |
| scorer | 7.7 | 6.9 | 6.9 | 7.6 |
| safety_filter | 5.6 | 5.6 | 5.6 | 5.6 |
| rasterize | 4.6 | 4.6 | 4.6 | 4.6 |
| circles_memory | 1.6 | 1.6 | 1.5 | 1.5 |
| goal_select | 1.0 | 0.9 | 0.9 | 1.0 |
| other | 4.7 | 4.6 | 6.9 | 6.9 |
| total (instrumented) | 112.1 | 90.0 | 96.1 | 131.5 |

Reading:
- Dropping the shadow saves ~20 ms median (-20%) and ~31 ms at p95 with the same output on every scan: 6 ms of
  sampling and 14 ms of rollout (the shadow's own 16-candidate rollout costs almost as much as the 126-candidate one).
- Overlap does not pay. The distance rollout is a Python loop of a fixed number of steps whose cost barely depends on
  the batch size, so each chunk pays the full loop again (rollout 19.8 -> 33.0 -> 59.4 ms for 1 / 2 / 4 chunks); that
  outweighs the ~9 ms of sampling hidden behind it in C2. A cheaper rollout per call (fewer steps or a vectorised
  loop) would have to come first.
- Not a decision: no planner change follows from this test.
