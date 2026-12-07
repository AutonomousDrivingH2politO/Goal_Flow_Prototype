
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
