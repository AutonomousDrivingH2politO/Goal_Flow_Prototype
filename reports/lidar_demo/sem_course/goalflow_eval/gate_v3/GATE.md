# Equivalence gate on simulator v3: goalflow_juno vs goalflow_juno_fast

Folders: `reports/lidar_demo/sem_course/goalflow_eval/gate_v3/juno` (goalflow_juno: torch rollout, shadow samples) and `reports/lidar_demo/sem_course/goalflow_eval/gate_v3/fast` (goalflow_juno_fast: C++ rollout, no shadow).
50 episodes = dev seeds 800000-800009 x L0-L4, w12, B_best, setting E, `--odometry rigid --maploc bounded`.

**FAIL**: outcomes identical 50/50; metric differences > 0.001: 45.

| metric | max abs difference over the 50 episodes |
|---|---|
| min_clearance | 0.1 |
| time | 1.8 |
| stalled | 0 |
| flips | 0 |

Metric differences > 1e-3: L0 800001 min_clearance: 0.9807565162573558 vs 0.9771219332732243; L0 800001 time: 20.75 vs 20.8; L1 800001 min_clearance: 0.9571044077167713 vs 1.0007280995315753; L1 800001 time: 20.8 vs 20.75; L1 800002 min_clearance: 1.0757981596965445 vs 1.0778198305462312; L1 800003 min_clearance: 0.8486119905820765 vs 0.860887453758758; L1 800004 min_clearance: 1.153155843203117 vs 1.1584043847801062; L1 800005 min_clearance: 0.3352485972132938 vs 0.32994255807179373; L1 800006 min_clearance: 0.9714994658437889 vs 0.9558118554972342; L1 800007 min_clearance: 0.6332238957549315 vs 0.5963893227594926; L1 800009 min_clearance: 0.745699899906698 vs 0.7366505379630254; L2 800001 min_clearance: 1.0017583928272935 vs 1.1021181979001125; L2 800001 time: 20.75 vs 20.650000000000002; L2 800002 min_clearance: 1.0784236701018497 vs 1.089315029069589; L2 800003 min_clearance: 0.8754096764083735 vs 0.8559708547050134; L2 800004 min_clearance: 1.1592023580800108 vs 1.179766174759635; L2 800005 min_clearance: 0.29336706399001733 vs 0.2890547975587152; L2 800006 min_clearance: 0.9848869428560166 vs 0.9693036209374332; L2 800006 time: 24.0 vs 24.900000000000002; L2 800007 min_clearance: 0.6193982453791457 vs 0.6354796297620123

Per-scan plan time (ms, all plan calls of the 50 episodes; 6 workers in parallel, setting E):

| planner | scans | p50 | p90 | p99 | max | mean |
|---|---|---|---|---|---|---|
| goalflow_juno | 10469 | 153.5 | 190.4 | 220.3 | 539.0 | 155.9 |
| goalflow_juno_fast | 10498 | 137.2 | 145.6 | 152.2 | 309.4 | 132.3 |

**Consequence (pre-registered):** the gate failed, so the v3 GoalFlow reference (step 4) runs with `goalflow_juno` (torch
rollout, shadow samples), not `goalflow_juno_fast`.

Note: the outcomes match 50/50, but the trajectories are not identical, even at L0. The 216-scan check (cd2afbb) found the
same decisions on those scans, with path differences at float precision. Over ~210 scans per episode, an occasional
float-level difference changes a chosen candidate, and the trajectories diverge from there (min clearance up to 0.10 m,
time up to 1.8 s). Fast is 11% faster at p50 (137 vs 154 ms) and has a much shorter tail (p99 152 vs 220 ms).
