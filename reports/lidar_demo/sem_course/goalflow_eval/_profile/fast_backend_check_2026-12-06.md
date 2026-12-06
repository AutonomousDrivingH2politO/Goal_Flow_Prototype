# Simulator-v2 GoalFlow backend integration checks (2026-12-06)

DEVIATIONS "Simulator-v2 GoalFlow runs: C++ rollout, no shadow samples". `goalflow_juno_fast` = goalflow_juno +
`rollout_backend="cpp"` + `no_shadow=True`.

- **Build:** `scripts/build_rollout_ext.sh` (clang++ -O3 -ffp-contract=off -std=c++17, no OpenMP, pybind11 3.1.0 headers)
  -> `src/gfsem/ext/rollout_cpp.cpython-310-darwin.so` (git-ignored). Rebuild bit-identical (sha256 ce7cd402...). Source =
  scripts/rollout_port/rollout_cpp.cpp with a new header comment only (body identical). Workers import the prebuilt module
  (`gfsem.ext.load_rollout_cpp`); the planner fails at construction if it is missing; nothing is compiled at run time.
- **.venv:** `uv pip freeze` before / after differs by one line: `+ pybind11==3.1.0` (35 -> 36 packages).
- **Unit equivalence** (`tests/test_rollout_cpp.py`, 10,000 random candidates as in the port test): C++ vs torch within
  1e-4 m (float32) and 1e-9 m (float64): pass. Default backend is torch.
- **Flag off = goalflow_juno** (`scripts/check_fast_backend.py`, the 216 recorded scans, setting E): the planner with the
  default flags vs the pre-change tree (41f5821): executed paths, chosen index, no_safe, filter circles, returned paths and
  brakes **identical on 216 of 216 scans**.
- **goalflow_juno_fast vs goalflow_juno** (same scans): chosen index, no_safe and brake identical on 216 of 216; executed
  paths differ on 114 scans by at most **1.9e-6 m** (float32 rounding in the rollout).
- Full test suite: 61 passed, 1 skipped.
