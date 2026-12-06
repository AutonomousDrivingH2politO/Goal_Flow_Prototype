#!/bin/bash
# Build the C++ rollout backend (src/gfsem/ext/rollout_cpp.cpp) into src/gfsem/ext/rollout_cpp<EXT_SUFFIX> for the
# project's .venv (DEVIATIONS 2026-12-06). Reproducible: fixed flags, -O3 without fast-math, FP contraction off (no fused
# multiply-add), no OpenMP (the planner runs it single-threaded), headers from the .venv's pybind11 (3.1.0) only.
# Writes BUILD_INFO (compiler, flags, sha256 of source and binary). Run from anywhere:  scripts/build_rollout_ext.sh
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python
SRC=src/gfsem/ext/rollout_cpp.cpp
EXT=$($PY -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
OUT=src/gfsem/ext/rollout_cpp$EXT
FLAGS="-O3 -ffp-contract=off -std=c++17 -shared -fPIC -undefined dynamic_lookup"
xcrun clang++ $FLAGS $($PY -m pybind11 --includes) "$SRC" -o "$OUT"
{ echo "built $(date -u +%Y-%m-%dT%H:%M:%SZ)"; echo "compiler $(xcrun clang++ --version | head -1)"; echo "flags $FLAGS"
  echo "pybind11 $($PY -c 'import pybind11; print(pybind11.__version__)')"
  echo "source_sha256 $(shasum -a 256 "$SRC" | cut -d' ' -f1)"; echo "binary_sha256 $(shasum -a 256 "$OUT" | cut -d' ' -f1)"
} > src/gfsem/ext/BUILD_INFO
$PY -c "import sys; sys.path.insert(0, 'src'); from gfsem.ext import load_rollout_cpp; m = load_rollout_cpp(); print('ok', m.__file__)"
cat src/gfsem/ext/BUILD_INFO
