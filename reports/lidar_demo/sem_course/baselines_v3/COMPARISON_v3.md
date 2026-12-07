

**Course v1** (mid-sector stop line, fixed goal line, LiDAR edges); see DEVIATIONS "COURSE LABEL".
### (a) w12: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w12_a` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.8 (477/478) | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 99.6 (476/478) | 0 / 20 / 1 | 0 / 20 / 3 | 2 / 1, p = 1 |
| L2 | 99.6 (476/478) | 99.4 (475/478) | 0 / 22 / 1 | 1 / 20 / 3 | 3 / 2, p = 1 |
| L3 | 99.6 (476/478) | 99.8 (477/478) | 1 / 20 / 2 | 0 / 19 / 3 | 1 / 2, p = 1 |
| L4 | 98.5 (471/478) | 99.6 (476/478) | 0 / 25 / 4 | 0 / 20 / 4 | 2 / 7, p = 0.18 |
| all | 99.5 | 99.6 | 1 / 109 / 8 | 1 / 101 / 13 | |

### (a) w12: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_a` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.8 (477/478) | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 99.6 (476/478) | 0 / 20 / 2 | 0 / 20 / 3 | 1 / 0, p = 1 |
| L2 | 98.1 (469/478) | 99.4 (475/478) | 0 / 20 / 10 | 1 / 20 / 3 | 2 / 8, p = 0.109 |
| L3 | 95.4 (456/478) | 99.8 (477/478) | 0 / 20 / 23 | 0 / 19 / 3 | 1 / 22, p = 5.72e-06 |
| L4 | 86.0 (411/478) | 99.6 (476/478) | 0 / 21 / 68 | 0 / 20 / 4 | 2 / 67, p = 8.19e-18 |
| all | 95.8 | 99.6 | 0 / 103 / 103 | 1 / 101 / 13 | |

#### (a) w12 v3 collision: L2 seed 800106 (`diagnostic/collision_800106_L2_w12_a.json`)

- **Reproduced:** collision at 14.8 s, min clearance -0.003 m. Belief error at the last scan: 0.41 m, -0.6 deg.
- **What happened:** side swipe of a pin on the right, 0.63 m ahead and 0.81 m right of the true ego at the last scan.
- **Why:** the pin was last in the scan's clusters 33 scans (3.3 s) before impact; from then on it sat in the
  near-field blind zone. (a) is a single-scan planner with no obstacle memory, so its last plan passed the pin's centre
  at 0.77 m, which is contact distance for this car.
- **Same seed on v1 and v2:** success (min clearance 0.27 / 0.21 m).

### (a) w14: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w14_a` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 23 / 3 | 0 / 23 / 3 | 0 / 0, p = 1 |
| L1 | 99.4 (475/478) | 99.4 (475/478) | 0 / 24 / 1 | 0 / 24 / 1 | 3 / 3, p = 1 |
| L2 | 99.4 (475/478) | 100.0 (478/478) | 0 / 23 / 2 | 0 / 22 / 0 | 0 / 3, p = 0.25 |
| L3 | 99.8 (477/478) | 99.6 (476/478) | 0 / 21 / 2 | 1 / 22 / 1 | 2 / 1, p = 1 |
| L4 | 99.0 (473/478) | 99.4 (475/478) | 0 / 24 / 3 | 1 / 23 / 1 | 3 / 5, p = 0.727 |
| all | 99.3 | 99.5 | 0 / 115 / 11 | 2 / 114 / 6 | |

### (a) w14: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_a` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 23 / 3 | 0 / 23 / 3 | 0 / 0, p = 1 |
| L1 | 99.0 (473/478) | 99.4 (475/478) | 0 / 24 / 3 | 0 / 24 / 1 | 1 / 3, p = 0.625 |
| L2 | 99.0 (473/478) | 100.0 (478/478) | 0 / 22 / 5 | 0 / 22 / 0 | 0 / 5, p = 0.0625 |
| L3 | 93.9 (449/478) | 99.6 (476/478) | 0 / 21 / 30 | 1 / 22 / 1 | 1 / 28, p = 1.12e-07 |
| L4 | 89.7 (429/478) | 99.4 (475/478) | 1 / 22 / 48 | 1 / 23 / 1 | 1 / 47, p = 3.48e-13 |
| all | 96.2 | 99.5 | 1 / 112 / 89 | 2 / 114 / 6 | |

#### (a) w14 v3 collisions (`diagnostic/collision_800314_L3_w14_a.json`, `collision_800190_L4_w14_a.json`)

Both are the same mechanism as 800106 w12: a side swipe of a pin on the right, about 0.8 m right of the ego, after the
pin left the scan's clusters into the near-field blind zone. (a) has no obstacle memory.

| seed | level | time | belief error (last scan) | pin last seen | last plan: min centre distance to pin | v1 / v2 same seed |
|---|---|---|---|---|---|---|
| 800314 | L3 | 14.05 s | 0.17 m, -0.3 deg | 41 scans (4.1 s) before | 0.82 m | success / success |
| 800190 | L4 | 7.8 s | 0.58 m, 3.4 deg | 13 scans (1.3 s) before | 0.87 m | success / collision (7.9 s) |

All three (a) collisions on v3 have small belief errors (0.17-0.58 m), so they are not localisation failures. They are
blind-zone passes that single-scan (a) can't see.

### (a)+filter w12: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w12_a_filter` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a_filter` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 25 / 0 | 0 / 25 / 0 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 99.2 (474/478) | 0 / 21 / 1 | 0 / 22 / 3 | 4 / 1, p = 0.375 |
| L2 | 98.5 (471/478) | 99.0 (473/478) | 0 / 27 / 2 | 0 / 24 / 3 | 5 / 7, p = 0.774 |
| L3 | 98.5 (471/478) | 98.7 (472/478) | 0 / 26 / 3 | 0 / 25 / 2 | 5 / 6, p = 1 |
| L4 | 94.1 (450/478) | 97.9 (468/478) | 0 / 46 / 4 | 0 / 29 / 3 | 9 / 27, p = 0.00393 |
| all | 98.0 | 98.8 | 0 / 145 / 10 | 0 / 125 / 11 | |

### (a)+filter w12: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_a_filter` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a_filter` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 25 / 0 | 0 / 25 / 0 | 0 / 0, p = 1 |
| L1 | 98.7 (472/478) | 99.2 (474/478) | 0 / 24 / 3 | 0 / 22 / 3 | 1 / 3, p = 0.625 |
| L2 | 97.5 (466/478) | 99.0 (473/478) | 0 / 23 / 10 | 0 / 24 / 3 | 4 / 11, p = 0.118 |
| L3 | 93.1 (445/478) | 98.7 (472/478) | 0 / 28 / 27 | 0 / 25 / 2 | 4 / 31, p = 3.47e-06 |
| L4 | 85.8 (410/478) | 97.9 (468/478) | 1 / 36 / 52 | 0 / 29 / 3 | 6 / 64, p = 2.44e-13 |
| all | 94.9 | 98.8 | 1 / 136 / 92 | 0 / 125 / 11 | |

### w12 on v3: (a) vs (a)+filter

(a): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a` {'rigid+bounded': 2500}; (a)+filter: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a_filter` {'rigid+bounded': 2500}.

| level | (a): success % (feasible) | (a)+filter: success % | (a) coll / stall / exit | (a)+filter coll / stall / exit | McNemar b ((a) only) / c ((a)+filter only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.2 (474/478) | 0 / 22 / 0 | 0 / 25 / 0 | 3 / 0, p = 0.25 |
| L1 | 99.6 (476/478) | 99.2 (474/478) | 0 / 20 / 3 | 0 / 22 / 3 | 2 / 0, p = 0.5 |
| L2 | 99.4 (475/478) | 99.0 (473/478) | 1 / 20 / 3 | 0 / 24 / 3 | 3 / 1, p = 0.625 |
| L3 | 99.8 (477/478) | 98.7 (472/478) | 0 / 19 / 3 | 0 / 25 / 2 | 5 / 0, p = 0.0625 |
| L4 | 99.6 (476/478) | 97.9 (468/478) | 0 / 20 / 4 | 0 / 29 / 3 | 9 / 1, p = 0.0215 |
| all | 99.6 | 98.8 | 1 / 101 / 13 | 0 / 125 / 11 | |

(a)+filter w12 on v3: 98.8% (v1 98.0, v2 94.9), no collision. vs v1: L4 better (9 / 27, p = 0.004). vs (a) on v3: (a)
higher at every level, significant only at L4 (9 / 1, p = 0.02); the filter's extra stalls (125 vs 101) are the cost.
Before vs after the stop-line stop: `POST_STOP_NOTE.md`.

### (a)+filter w14: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w14_a_filter` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a_filter` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 98.5 (471/478) | 98.5 (471/478) | 0 / 26 / 3 | 0 / 26 / 3 | 0 / 0, p = 1 |
| L1 | 99.4 (475/478) | 99.2 (474/478) | 0 / 24 / 1 | 0 / 25 / 1 | 4 / 3, p = 1 |
| L2 | 99.2 (474/478) | 99.6 (476/478) | 0 / 24 / 2 | 0 / 24 / 0 | 2 / 4, p = 0.688 |
| L3 | 98.5 (471/478) | 98.1 (469/478) | 0 / 26 / 3 | 0 / 29 / 2 | 7 / 5, p = 0.774 |
| L4 | 96.7 (462/478) | 97.3 (465/478) | 0 / 34 / 4 | 0 / 34 / 1 | 10 / 13, p = 0.678 |
| all | 98.5 | 98.5 | 0 / 134 / 13 | 0 / 138 / 7 | |

### (a)+filter w14: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_a_filter` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a_filter` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 98.5 (471/478) | 98.5 (471/478) | 0 / 26 / 3 | 0 / 26 / 3 | 0 / 0, p = 1 |
| L1 | 98.7 (472/478) | 99.2 (474/478) | 0 / 27 / 1 | 0 / 25 / 1 | 1 / 3, p = 0.625 |
| L2 | 97.5 (466/478) | 99.6 (476/478) | 0 / 25 / 9 | 0 / 24 / 0 | 2 / 12, p = 0.0129 |
| L3 | 92.7 (443/478) | 98.1 (469/478) | 0 / 24 / 33 | 0 / 29 / 2 | 6 / 32, p = 2.43e-05 |
| L4 | 87.2 (417/478) | 97.3 (465/478) | 0 / 33 / 50 | 0 / 34 / 1 | 8 / 56, p = 5.56e-10 |
| all | 94.9 | 98.5 | 0 / 135 / 96 | 0 / 138 / 7 | |

### w14 on v3: (a) vs (a)+filter

(a): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a` {'rigid+bounded': 2500}; (a)+filter: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a_filter` {'rigid+bounded': 2500}.

| level | (a): success % (feasible) | (a)+filter: success % | (a) coll / stall / exit | (a)+filter coll / stall / exit | McNemar b ((a) only) / c ((a)+filter only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 98.5 (471/478) | 0 / 23 / 3 | 0 / 26 / 3 | 3 / 0, p = 0.25 |
| L1 | 99.4 (475/478) | 99.2 (474/478) | 0 / 24 / 1 | 0 / 25 / 1 | 1 / 0, p = 1 |
| L2 | 100.0 (478/478) | 99.6 (476/478) | 0 / 22 / 0 | 0 / 24 / 0 | 2 / 0, p = 0.5 |
| L3 | 99.6 (476/478) | 98.1 (469/478) | 1 / 22 / 1 | 0 / 29 / 2 | 7 / 0, p = 0.0156 |
| L4 | 99.4 (475/478) | 97.3 (465/478) | 1 / 23 / 1 | 0 / 34 / 1 | 11 / 1, p = 0.00635 |
| all | 99.5 | 98.5 | 2 / 114 / 6 | 0 / 138 / 7 | |

(a)+filter w14 on v3: 98.5% (v1 98.5, v2 94.9), no collision. vs v1: no level differs. vs (a) on v3: (a) higher, significant
at L3 (7 / 0, p = 0.016) and L4 (11 / 1, p = 0.006); the filter adds stalls (138 vs 114) but no collision on either width,
while (a) has 3 blind-zone collisions over both widths.

### (c) w12: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w12_c` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_c` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.4 (475/478) | 99.4 (475/478) | 0 / 23 / 2 | 0 / 23 / 2 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 99.4 (475/478) | 0 / 22 / 1 | 0 / 23 / 1 | 3 / 1, p = 0.625 |
| L2 | 99.0 (473/478) | 99.6 (476/478) | 0 / 26 / 0 | 0 / 23 / 1 | 2 / 5, p = 0.453 |
| L3 | 98.5 (471/478) | 99.6 (476/478) | 0 / 28 / 0 | 0 / 21 / 2 | 1 / 6, p = 0.125 |
| L4 | 94.8 (453/478) | 97.5 (466/478) | 2 / 41 / 4 | 0 / 30 / 4 | 10 / 23, p = 0.0351 |
| all | 98.3 | 99.1 | 2 / 140 / 7 | 0 / 120 / 10 | |

### (c) w12: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_c` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_c` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.4 (475/478) | 99.4 (475/478) | 0 / 23 / 2 | 0 / 23 / 2 | 0 / 0, p = 1 |
| L1 | 98.7 (472/478) | 99.4 (475/478) | 0 / 24 / 3 | 0 / 23 / 1 | 1 / 4, p = 0.375 |
| L2 | 98.3 (470/478) | 99.6 (476/478) | 0 / 24 / 6 | 0 / 23 / 1 | 2 / 8, p = 0.109 |
| L3 | 92.7 (443/478) | 99.6 (476/478) | 0 / 21 / 35 | 0 / 21 / 2 | 2 / 35, p = 1.02e-08 |
| L4 | 86.2 (412/478) | 97.5 (466/478) | 1 / 31 / 56 | 0 / 30 / 4 | 7 / 61, p = 7.39e-12 |
| all | 95.1 | 99.1 | 1 / 123 / 102 | 0 / 120 / 10 | |

### w12 on v3: (a) vs (c)

(a): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a` {'rigid+bounded': 2500}; (c): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_c` {'rigid+bounded': 2500}.

| level | (a): success % (feasible) | (c): success % | (a) coll / stall / exit | (c) coll / stall / exit | McNemar b ((a) only) / c ((c) only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.4 (475/478) | 0 / 22 / 0 | 0 / 23 / 2 | 2 / 0, p = 0.5 |
| L1 | 99.6 (476/478) | 99.4 (475/478) | 0 / 20 / 3 | 0 / 23 / 1 | 2 / 1, p = 1 |
| L2 | 99.4 (475/478) | 99.6 (476/478) | 1 / 20 / 3 | 0 / 23 / 1 | 1 / 2, p = 1 |
| L3 | 99.8 (477/478) | 99.6 (476/478) | 0 / 19 / 3 | 0 / 21 / 2 | 2 / 1, p = 1 |
| L4 | 99.6 (476/478) | 97.5 (466/478) | 0 / 20 / 4 | 0 / 30 / 4 | 10 / 0, p = 0.00195 |
| all | 99.6 | 99.1 | 1 / 101 / 13 | 0 / 120 / 10 | |

(c) w12 on v3: 99.1% (v1 98.3, v2 95.1), no collision. vs v1: L4 better (10 / 23, p = 0.035). vs (a) on v3: equal except
L4, where (a) is better (10 / 0, p = 0.002; (c) stalls more, 30 vs 20).

### (c) w14: v1 vs v3

v1: `reports/lidar_demo/sem_course/baselines/sem_course_w14_c` {'additive+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_c` {'rigid+bounded': 2500}.

| level | v1: success % (feasible) | v3: success % | v1 coll / stall / exit | v3 coll / stall / exit | McNemar b (v1 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.0 (473/478) | 99.0 (473/478) | 0 / 25 / 2 | 0 / 25 / 2 | 0 / 0, p = 1 |
| L1 | 98.1 (469/478) | 99.4 (475/478) | 0 / 30 / 1 | 0 / 23 / 2 | 3 / 9, p = 0.146 |
| L2 | 99.4 (475/478) | 99.6 (476/478) | 0 / 24 / 1 | 0 / 23 / 1 | 2 / 3, p = 1 |
| L3 | 98.3 (470/478) | 99.0 (473/478) | 0 / 28 / 2 | 0 / 22 / 5 | 5 / 8, p = 0.581 |
| L4 | 96.2 (460/478) | 98.3 (470/478) | 0 / 35 / 5 | 1 / 26 / 3 | 8 / 18, p = 0.0755 |
| all | 98.2 | 99.0 | 0 / 142 / 11 | 1 / 119 / 13 | |

### (c) w14: v2 vs v3

v2: `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_c` {'rigid+odom': 2500}; v3: `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_c` {'rigid+bounded': 2500}.

| level | v2: success % (feasible) | v3: success % | v2 coll / stall / exit | v3 coll / stall / exit | McNemar b (v2 only) / c (v3 only), p |
|---|---|---|---|---|---|
| L0 | 99.0 (473/478) | 99.0 (473/478) | 0 / 25 / 2 | 0 / 25 / 2 | 0 / 0, p = 1 |
| L1 | 98.5 (471/478) | 99.4 (475/478) | 0 / 23 / 6 | 0 / 23 / 2 | 1 / 5, p = 0.219 |
| L2 | 97.5 (466/478) | 99.6 (476/478) | 0 / 24 / 10 | 0 / 23 / 1 | 1 / 11, p = 0.00635 |
| L3 | 93.7 (448/478) | 99.0 (473/478) | 0 / 24 / 28 | 0 / 22 / 5 | 4 / 29, p = 1.09e-05 |
| L4 | 87.0 (416/478) | 98.3 (470/478) | 1 / 25 / 58 | 1 / 26 / 3 | 6 / 60, p = 2.73e-12 |
| all | 95.1 | 99.0 | 1 / 121 / 104 | 1 / 119 / 13 | |

### w14 on v3: (a) vs (c)

(a): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_a` {'rigid+bounded': 2500}; (c): `reports/lidar_demo/sem_course/baselines_v3/sem_course_w14_c` {'rigid+bounded': 2500}.

| level | (a): success % (feasible) | (c): success % | (a) coll / stall / exit | (c) coll / stall / exit | McNemar b ((a) only) / c ((c) only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.0 (473/478) | 0 / 23 / 3 | 0 / 25 / 2 | 2 / 1, p = 1 |
| L1 | 99.4 (475/478) | 99.4 (475/478) | 0 / 24 / 1 | 0 / 23 / 2 | 1 / 1, p = 1 |
| L2 | 100.0 (478/478) | 99.6 (476/478) | 0 / 22 / 0 | 0 / 23 / 1 | 2 / 0, p = 0.5 |
| L3 | 99.6 (476/478) | 99.0 (473/478) | 1 / 22 / 1 | 0 / 22 / 5 | 5 / 2, p = 0.453 |
| L4 | 99.4 (475/478) | 98.3 (470/478) | 1 / 23 / 1 | 1 / 26 / 3 | 8 / 3, p = 0.227 |
| all | 99.5 | 99.0 | 2 / 114 / 6 | 1 / 119 / 13 | |

(c) w14 on v3: 99.0% (v1 98.2, v2 95.1). vs v1: no level differs (L4 8 / 18, p = 0.08). vs (a) on v3: no level differs.

#### (c) w14 v3 collision: L4 seed 800083 (`diagnostic/collision_800083_L4_w14_c.json`)

- **What happened:** collision at 22.45 s, min clearance -0.003 m. A side swipe of a pin on the left, 0.76 m ahead and
  0.81 m left of the ego at the last scan, in the second half of the sector (the stop line is at 25.4 m, the pin at
  about 35 m).
- **Why:** the pin was last in the scan's clusters 17 scans (1.7 s) before impact. The followed plan passed its centre at
  0.77 m and passed the filter.
- **Belief error at the last scan: 2.83 m, -13.3 deg.** That is large; rigid L4 odometry after about 35 m (v3 bounds
  only the map localisation, not odometry). The pin was out of sight for its last 1.7 s, so a drift-displaced memory
  is the likely cause, as for 800016 on v2; not proven.
- **Same seed:** success on v1, exit on v2.

### Step 1 summary (course v1, simulator v3; success % on feasible scenes, collisions / stalls / exits over 2500 episodes)

| config | v1 | v2 | v3 | v3 L4 | v3 coll / stall / exit |
|---|---|---|---|---|---|
| (a) w12 | 99.5 | 95.8 | 99.6 | 99.6 | 1 / 101 / 13 |
| (a) w14 | 99.3 | 96.2 | 99.5 | 99.4 | 2 / 114 / 6 |
| (a)+filter w12 | 98.0 | 94.9 | 98.8 | 97.9 | 0 / 125 / 11 |
| (a)+filter w14 | 98.5 | 94.9 | 98.5 | 97.3 | 0 / 138 / 7 |
| (c) w12 | 98.3 | 95.1 | 99.1 | 97.5 | 0 / 120 / 10 |
| (c) w14 | 98.2 | 95.1 | 99.0 | 98.3 | 1 / 119 / 13 |

v3 restores v1-level success everywhere (no level of any config is significantly worse than v1, three are better at
L4), and removes the v2 drift exits (91-104 per config on v2 -> 6-13). Collisions: 4 in 15000 episodes, all side swipes
of a pin out of the scan (blind zone); (a)+filter has none.
