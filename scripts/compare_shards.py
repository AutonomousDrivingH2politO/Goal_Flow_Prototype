#!/usr/bin/env python
"""Compare two shard files array by array: identical, or the largest difference.

    python scripts/compare_shards.py mac.npz kaggle.npz
"""
import sys

import numpy as np

a, b = np.load(sys.argv[1]), np.load(sys.argv[2])
ok = set(a.files) == set(b.files)
print("same keys:", ok, sorted(set(a.files) ^ set(b.files)))
for k in sorted(set(a.files) & set(b.files)):
    x, y = a[k], b[k]
    if x.shape != y.shape:
        print(f"{k}: shape {x.shape} vs {y.shape}"); ok = False; continue
    if np.array_equal(x, y, equal_nan=x.dtype.kind == "f"):   # NaN = no return on that ray, equal if both NaN
        continue
    ok = False
    if np.issubdtype(x.dtype, np.number):
        print(f"{k}: differs, max |diff| = {np.nanmax(np.abs(x.astype(np.float64) - y.astype(np.float64))):.3g}, "
              f"NaN pattern equal: {bool((np.isnan(x) == np.isnan(y)).all()) if x.dtype.kind == 'f' else True}")
    else:
        print(f"{k}: differs ({int((x != y).sum())} entries)")
print("IDENTICAL" if ok else "DIFFERENT")
