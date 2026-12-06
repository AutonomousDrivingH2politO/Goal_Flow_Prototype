#!/bin/bash
# Build the C++ rollout port into .rollout_port/work/ (git-ignored); nothing is installed.
# -O3 without fast-math, FP contraction off (no fused multiply-add), OpenMP from torch's bundled libomp (one OpenMP
# runtime in the process). Run from the repo root: scripts/rollout_port/build.sh
set -euo pipefail
PY=.rollout_port/bin/python
OUT=.rollout_port/work
mkdir -p "$OUT"
TL=$($PY -c 'import torch, os; print(os.path.join(os.path.dirname(torch.__file__), "lib"))')
OMPINC=$(brew --prefix libomp)/include
EXT=$($PY -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
xcrun clang++ -O3 -ffp-contract=off -std=c++17 -shared -fPIC -undefined dynamic_lookup \
  -Xpreprocessor -fopenmp -I"$OMPINC" $($PY -m pybind11 --includes) \
  scripts/rollout_port/rollout_cpp.cpp -o "$OUT/rollout_cpp$EXT" -L"$TL" -lomp -Wl,-rpath,"$TL"
echo "built $OUT/rollout_cpp$EXT"
