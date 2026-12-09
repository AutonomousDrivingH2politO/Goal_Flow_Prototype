# Rollout port test, 2026-12-06 (profiling only; **no planner change follows from this test**)

`scripts/rollout_port/` (Numba `rollout_numba.py`, C++/pybind11 `rollout_cpp.cpp` + `build.sh`, test
`test_rollout_port.py`); numbers in `rollout_port_2026-12-06.json`. Both ports reimplement `rollout_distance` (pure pursuit
with the windowed nearest point, steer-rate and steer limits, v clamped to v_drive_min..v_max, positions at equal
arc-length stations, `truncate_arc`), float32, same operation order, candidates outside / steps inside; float64 variants
too. C++: -O3, no fast-math, FP contraction off, OpenMP via torch's bundled libomp. `src/` and goalflow_juno untouched.

Environment: a separate venv `.rollout_port` (git-ignored), cloned from `.venv`'s exact freeze plus numba 0.68.1,
llvmlite 0.50.0, pybind11 3.1.0 (`.goalflow` holds only the Kaggle CLI, no numpy / torch). `.venv` freeze before and
after: identical (`freeze_venv_before.txt` / `freeze_venv_after.txt`); port venv = `.venv` + those 3 packages
(`freeze_port.txt`). Same capture as the latency test (800001 w12 L4, 216 scans), setting E, torch threads 1, nothing
else running.

## Equivalence (acceptance: positions within 1e-4 m and 0 chosen-index changes)

| | Numba f32 | C++ f32 (1 / 4 threads) |
|---|---|---|
| 10,000 random candidates: max abs diff vs torch | 3.8e-6 m | 3.8e-6 m / 3.8e-6 m |
| 216 recorded 126-candidate sets: max abs diff | 4.8e-6 m | 4.8e-6 m / 4.8e-6 m |
| planner (B + port, 216 scans x 3): chosen path max abs diff vs B | 1.9e-6 m | 1.9e-6 m |
| chosen index differs | 0 scans | 0 scans |
| brake decisions identical | yes | yes |
| **verdict** | **equivalent** | **equivalent** |

float64 ports vs torch on float64 inputs: 7e-15 m (same algorithm). float64 ports vs torch float32: up to 2.6e-3 m on 1
random candidate (7.9e-5 m on the recorded sets); torch float64 vs torch float32 shows the same 2.6e-3 m, i.e. that is
float32 rounding in the reference itself, which the float32 ports reproduce (3.8e-6 m there).

## Timing

Rollout, ms per call (126 candidates, 216 recorded sets x 3, interleaved):

| | median | p95 |
|---|---|---|
| PyTorch (CPU, 1 thread) | 15.7 | 30.7 |
| Numba (1 thread) | 1.34 | 2.53 |
| C++ (1 thread) | 1.28 | 2.44 |
| C++ (4 threads, OpenMP over candidates) | 0.48 | 0.78 |

plan() ms per scan (warm-up, then B, B+Numba, B+C++ x 3 interleaved; B = no shadow):

| | median | p95 | per-repeat median |
|---|---|---|---|
| B (torch rollout) | 78.7 | 101.0 | 78.2 / 78.9 / 79.1 |
| B + Numba | 62.9 | 66.2 | 62.9 / 62.9 / 63.2 |
| B + C++ (1 thread) | 63.0 | 65.7 | 62.9 / 63.0 / 63.1 |

Reading: either port runs the rollout ~12x faster and gives the same chosen path on every scan; plan() drops ~16 ms at
the median and ~35 ms at p95 vs B (vs A of the latency test, 101.6 -> ~63 ms). Numba and C++ are equal single-threaded.
Not a decision: R7 and every registered run use the unchanged planner.
