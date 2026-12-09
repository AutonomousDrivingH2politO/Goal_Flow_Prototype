# Pre-R7 read-only checks (2026-12-06): vocabulary coverage, teacher clearance

`scripts/check_vocab_teacher.py`; numbers in `vocab_teacher_check.json`. Val = `data/sim_juno/juno_val_*.npz`, all 125,029 frames (1495 scenes with frames); scenes regenerated from each frame's seed. Mode 0 = the teacher's driven future (16 distance-based poses). Nothing trained or changed.

## (a) Vocabulary: mode-0 endpoint to the nearest goal of runs/l2_juno_seed0/vocab.npy (m)

vocab.npy identical for seeds 0-2: **True** (SHA-256 `a203f569f61e646f...`).

| frames | n | goal metric (x, y, 2 theta) median / p95 / max | xy median / p95 / max |
|---|---|---|---|
| all | 125,029 | 0.035 / 0.079 / 0.266 | 0.012 / 0.038 / 0.161 |
| 0-20 m past stop line | 7,868 | 0.03 / 0.081 / 0.146 | 0.013 / 0.043 / 0.107 |
| endpoint <= 1.5 m from true right edge | 3,411 | 0.036 / 0.083 / 0.26 | 0.014 / 0.041 / 0.134 |
| endpoint <= 1.5 m from true left edge | 2,399 | 0.039 / 0.088 / 0.162 | 0.014 / 0.045 / 0.1 |
| endpoint <= 1.5 m from either edge | 5,810 | 0.037 / 0.085 / 0.26 | 0.014 / 0.043 / 0.134 |

"0-20 m past stop line": the frame's pose (rear axle) 0-20 m past the stop line in Frenet s. Edge splits: the endpoint point within 1.5 m of the true edge (half width - |d|).

## (b) Teacher: minimum footprint clearance to the TRUE edge, val (m; negative = crosses)

Corners of Juno's box at the current pose and the 16 mode-0 poses.

| frames | n | either edge p5 / p25 / median | share < 0.10 / < 0.20 | right edge p5 / p25 / median | share < 0.10 / < 0.20 |
|---|---|---|---|---|---|
| all | 125,029 | 0.515 / 2.117 / 3.308 | 1.4% / 2.5% | 1.016 / 3.171 / 5.047 | 0.9% / 1.5% |
| 0-20 m past stop line | 7,868 | 0.227 / 1.469 / 2.608 | 2.2% / 4.3% | 0.426 / 2.428 / 4.309 | 1.5% / 2.8% |
| all, no recovery frames | 90,632 | 0.528 / 2.145 / 3.348 | 1.4% / 2.4% | 1.053 / 3.201 / 5.14 | 0.9% / 1.5% |
| 0-20 m past stop line, no recovery frames | 5,680 | 0.267 / 1.591 / 2.648 | 1.9% / 3.9% | 0.461 / 2.436 / 4.306 | 1.3% / 2.6% |

## (b) The 14 class-(ii) exits of R1: teacher vs GoalFlow, TRUE right edge (m)

Teacher = eval_corridor `teacher` (privileged corridor-lattice, plan once) driving the same scene with the R1 row's settings; minimum footprint clearance over the stretch (stop line to +20 m if the exit lies there, else s_exit +- 5 m; car pose s). GoalFlow: d_true of the chosen path at the decision scan and of the car at the exit (`R1_.../diagnostic/exits_classified.csv`).

| level | seed | stretch | teacher outcome | teacher min right clearance | teacher, whole run | GoalFlow chosen path d_true | GoalFlow car at exit |
|---|---|---|---|---|---|---|---|
| L0 | 800052 | stop line to +20 m (20.91-40.91) | success | 1.141 | 1.141 | -0.0961 | -0.0019 |
| L0 | 800113 | stop line to +20 m (21.19-41.19) | success | 1.772 | 1.676 | -0.1062 | -0.0059 |
| L0 | 800115 | stop line to +20 m (23.12-43.12) | success | 0.06 | 0.06 | -0.0348 | -0.0017 |
| L0 | 800123 | stop line to +20 m (24.38-44.38) | success | 0.824 | 0.824 | -0.1545 | -0.0041 |
| L0 | 800164 | stop line to +20 m (25.0-45.0) | success | 0.676 | 0.676 | -0.0836 | -0.0005 |
| L0 | 800182 | stop line to +20 m (22.19-42.19) | success | 1.37 | 1.37 | -0.0706 | -0.002 |
| L0 | 800254 | s_exit +- 5 m (19.77-29.77) | success | 0.097 | 0.097 | -0.1036 | -0.0046 |
| L0 | 800499 | s_exit +- 5 m (16.2-26.2) | success | 4.267 | 3.268 | -0.308 | -0.0024 |
| L1 | 800113 | stop line to +20 m (21.19-41.19) | success | 1.772 | 1.676 | -0.0435 | -0.0006 |
| L1 | 800115 | stop line to +20 m (23.12-43.12) | success | 0.061 | 0.061 | -0.0309 | -0.0009 |
| L1 | 800164 | stop line to +20 m (25.0-45.0) | success | 0.676 | 0.676 | -0.0789 | -0.0024 |
| L1 | 800254 | s_exit +- 5 m (22.34-32.34) | success | 0.133 | 0.097 | -0.0591 | -0.0008 |
| L2 | 800113 | stop line to +20 m (21.19-41.19) | success | 1.772 | 1.676 | -0.0402 | -0.0024 |
| L2 | 800123 | stop line to +20 m (24.38-44.38) | success | 0.824 | 0.824 | -0.113 | -0.0018 |
