
### (a) w12: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w12_a`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_a` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.8 (477/478) | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 99.8 (477/478) | 0 / 20 / 1 | 0 / 20 / 2 | 1 / 1, p = 1 |
| L2 | 99.6 (476/478) | 98.1 (469/478) | 0 / 22 / 1 | 0 / 20 / 10 | 9 / 2, p = 0.0654 |
| L3 | 99.6 (476/478) | 95.4 (456/478) | 1 / 20 / 2 | 0 / 20 / 23 | 22 / 2, p = 3.59e-05 |
| L4 | 98.5 (471/478) | 86.0 (411/478) | 0 / 25 / 4 | 0 / 21 / 68 | 67 / 7, p = 2.12e-13 |
| all | 99.5 | 95.8 | 1 / 109 / 8 | 0 / 103 / 103 | |

Note (a) w12: the extra exits at L3/L4 are the rigid-odometry model working as specified. In v2, heading drift moves the believed position (yaw error x distance driven); in v1 it did not. Three new L4 exits re-run (800022, 800037, 800068) reproduce the row and end with belief-true errors of 1.8-2.7 m and 3-10 deg: the car believes it is 1.6-2.6 m closer to the centreline than it is.

### (a) w14: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w14_a`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_a` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 23 / 3 | 0 / 23 / 3 | 0 / 0, p = 1 |
| L1 | 99.4 (475/478) | 99.0 (473/478) | 0 / 24 / 1 | 0 / 24 / 3 | 5 / 3, p = 0.727 |
| L2 | 99.4 (475/478) | 99.0 (473/478) | 0 / 23 / 2 | 0 / 22 / 5 | 5 / 3, p = 0.727 |
| L3 | 99.8 (477/478) | 93.9 (449/478) | 0 / 21 / 2 | 0 / 21 / 30 | 28 / 0, p = 7.45e-09 |
| L4 | 99.0 (473/478) | 89.7 (429/478) | 0 / 24 / 3 | 1 / 22 / 48 | 48 / 4, p = 1.31e-10 |
| all | 99.3 | 96.2 | 0 / 115 / 11 | 1 / 112 / 89 | |

### (a)+filter w12: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w12_a_filter`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_a_filter` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 99.2 (474/478) | 0 / 25 / 0 | 0 / 25 / 0 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 98.7 (472/478) | 0 / 21 / 1 | 0 / 24 / 3 | 6 / 1, p = 0.125 |
| L2 | 98.5 (471/478) | 97.5 (466/478) | 0 / 27 / 2 | 0 / 23 / 10 | 12 / 7, p = 0.359 |
| L3 | 98.5 (471/478) | 93.1 (445/478) | 0 / 26 / 3 | 0 / 28 / 27 | 33 / 7, p = 4.23e-05 |
| L4 | 94.1 (450/478) | 85.8 (410/478) | 0 / 46 / 4 | 1 / 36 / 52 | 58 / 18, p = 4.71e-06 |
| all | 98.0 | 94.9 | 0 / 145 / 10 | 1 / 136 / 92 | |

### (a) w12 vs (a)+filter w12, both simulator v2

| level | (a) w12: success % (feasible) | (a)+filter w12: success % | (a) w12 coll / stall / exit | (a)+filter w12 coll / stall / exit | McNemar b ((a) w12 only) / c ((a)+filter w12 only), p |
|---|---|---|---|---|---|
| L0 | 99.8 (477/478) | 99.2 (474/478) | 0 / 22 / 0 | 0 / 25 / 0 | 3 / 0, p = 0.25 |
| L1 | 99.8 (477/478) | 98.7 (472/478) | 0 / 20 / 2 | 0 / 24 / 3 | 5 / 0, p = 0.0625 |
| L2 | 98.1 (469/478) | 97.5 (466/478) | 0 / 20 / 10 | 0 / 23 / 10 | 8 / 5, p = 0.581 |
| L3 | 95.4 (456/478) | 93.1 (445/478) | 0 / 20 / 23 | 0 / 28 / 27 | 25 / 14, p = 0.108 |
| L4 | 86.0 (411/478) | 85.8 (410/478) | 0 / 21 / 68 | 1 / 36 / 52 | 33 / 32, p = 1 |
| all | 95.8 | 94.9 | 0 / 103 / 103 | 1 / 136 / 92 | |


### The one (a)+filter v2 collision: L4 w12 seed 800016 (replay, `scripts/replay_baseline_collision.py`)

The replay reproduces the row: collision at 13.95 s, min clearance -0.0004 m, mode nominal. Outputs are in
`diagnostic/collision_800016_L4_w12_{a_filter,a}.json`.

- **Belief error at impact:** 0.26 m and 0.6 deg (last scan; at most 0.31 m in this episode). That is small for L4.
- **Struck obstacle:** a pin (r 0.225 m) at 0.51 m ahead and 0.81 m left of the true ego at the last scan. This is a
  side swipe: lateral gap 0.81 - 0.58 (half width) - 0.225 = 0.003 m.
- **Was it in the filter's memory?** Yes. The filter had a circle for this pin on all 140 scans. The roof LiDAR's own
  clusters last contained it 14 scans (1.4 s) before impact. From then on only the near-field memory held it.
  - At impact the memory circle had the correct radius (0.225 m = true).
  - Its centre was 0.22 m too far left, away from the car. The offset grew from 0.13 m at first sight to 0.22-0.25 m
    in the last scans, because the memory is stored in the believed odom frame and the belief error changed after the
    pin was stored.
  - Believed lateral clearance was therefore about 0.23 m, above the 0.12 m margin. The filter passed the path; it
    raised no filter brake in the last 5 scans.
- **Filter or planner?** The planner (a) chose the path; the filter only vetoes (brakes) and does not choose paths.
  After the pin left the scan the planner had nothing to avoid, so its path passed the pin's centre at 0.84 m (true
  frame), which is contact distance for this car. The filter's displaced circle let that path through.
- **(a) without the filter on the same seed:** success (21.3 s, min clearance 0.37 m, same as its row). The 11 filter
  brakes earlier in the (a)+filter episode changed its timing and line, so the two episodes reach this pin differently.
- **Cause:** a near-field blind-zone pass that relied on memory, with the memory displaced 0.22 m outward by odometry
  drift. That is enough to fit inside the 0.12 m margin with 0.1 m to spare.

### (a)+filter w14: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w14_a_filter`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_a_filter` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 98.5 (471/478) | 98.5 (471/478) | 0 / 26 / 3 | 0 / 26 / 3 | 0 / 0, p = 1 |
| L1 | 99.4 (475/478) | 98.7 (472/478) | 0 / 24 / 1 | 0 / 27 / 1 | 6 / 3, p = 0.508 |
| L2 | 99.2 (474/478) | 97.5 (466/478) | 0 / 24 / 2 | 0 / 25 / 9 | 12 / 4, p = 0.0768 |
| L3 | 98.5 (471/478) | 92.7 (443/478) | 0 / 26 / 3 | 0 / 24 / 33 | 33 / 5, p = 4.26e-06 |
| L4 | 96.7 (462/478) | 87.2 (417/478) | 0 / 34 / 4 | 0 / 33 / 50 | 55 / 10, p = 1.18e-08 |
| all | 98.5 | 94.9 | 0 / 134 / 13 | 0 / 135 / 96 | |

### (a) w14 vs (a)+filter w14, both simulator v2

| level | (a) w14: success % (feasible) | (a)+filter w14: success % | (a) w14 coll / stall / exit | (a)+filter w14 coll / stall / exit | McNemar b ((a) w14 only) / c ((a)+filter w14 only), p |
|---|---|---|---|---|---|
| L0 | 99.2 (474/478) | 98.5 (471/478) | 0 / 23 / 3 | 0 / 26 / 3 | 3 / 0, p = 0.25 |
| L1 | 99.0 (473/478) | 98.7 (472/478) | 0 / 24 / 3 | 0 / 27 / 1 | 4 / 3, p = 1 |
| L2 | 99.0 (473/478) | 97.5 (466/478) | 0 / 22 / 5 | 0 / 25 / 9 | 9 / 2, p = 0.0654 |
| L3 | 93.9 (449/478) | 92.7 (443/478) | 0 / 21 / 30 | 0 / 24 / 33 | 21 / 15, p = 0.405 |
| L4 | 89.7 (429/478) | 87.2 (417/478) | 1 / 22 / 48 | 0 / 33 / 50 | 33 / 21, p = 0.134 |
| all | 96.2 | 94.9 | 1 / 112 / 89 | 0 / 135 / 96 | |


### (c) w12: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w12_c`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_c` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 99.4 (475/478) | 99.4 (475/478) | 0 / 23 / 2 | 0 / 23 / 2 | 0 / 0, p = 1 |
| L1 | 99.8 (477/478) | 98.7 (472/478) | 0 / 22 / 1 | 0 / 24 / 3 | 6 / 1, p = 0.125 |
| L2 | 99.0 (473/478) | 98.3 (470/478) | 0 / 26 / 0 | 0 / 24 / 6 | 8 / 5, p = 0.581 |
| L3 | 98.5 (471/478) | 92.7 (443/478) | 0 / 28 / 0 | 0 / 21 / 35 | 35 / 7, p = 1.51e-05 |
| L4 | 94.8 (453/478) | 86.2 (412/478) | 2 / 41 / 4 | 1 / 31 / 56 | 59 / 18, p = 3.06e-06 |
| all | 98.3 | 95.1 | 2 / 140 / 7 | 1 / 123 / 102 | |

### (c) w14: simulator v1 vs v2

v1 `reports/lidar_demo/sem_course/baselines/sem_course_w14_c`, v2 `reports/lidar_demo/sem_course/baselines_v2/sem_course_w14_c` (2500 rows, odometry {'rigid': 2500}).

| level | v1: success % (feasible) | v2: success % | v1 coll / stall / exit | v2 coll / stall / exit | McNemar b (v1 only) / c (v2 only), p |
|---|---|---|---|---|---|
| L0 | 99.0 (473/478) | 99.0 (473/478) | 0 / 25 / 2 | 0 / 25 / 2 | 0 / 0, p = 1 |
| L1 | 98.1 (469/478) | 98.5 (471/478) | 0 / 30 / 1 | 0 / 23 / 6 | 7 / 9, p = 0.804 |
| L2 | 99.4 (475/478) | 97.5 (466/478) | 0 / 24 / 1 | 0 / 24 / 10 | 12 / 3, p = 0.0352 |
| L3 | 98.3 (470/478) | 93.7 (448/478) | 0 / 28 / 2 | 0 / 24 / 28 | 29 / 7, p = 0.000313 |
| L4 | 96.2 (460/478) | 87.0 (416/478) | 0 / 35 / 5 | 1 / 25 / 58 | 59 / 15, p = 2.55e-07 |
| all | 98.2 | 95.1 | 0 / 142 / 11 | 1 / 121 / 104 | |
