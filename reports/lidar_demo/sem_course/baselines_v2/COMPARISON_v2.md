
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
