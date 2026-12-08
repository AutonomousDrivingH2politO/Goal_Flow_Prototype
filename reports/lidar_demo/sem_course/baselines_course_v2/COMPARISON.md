# Course v2 classical baselines (DEVIATIONS "COURSE V2 FINAL SPEC" + "COURSE V2 DECISIONS")

Dev seeds 800000-800499 x L0-L4, simulator v3 (`--odometry rigid --maploc bounded`), roof mount, EMX beams, juno_bangbang,
light-brake slow mode; road mode 12 km/h, coasting from the first pin within 40 m of the front bumper, planning handover
at 11 m from the front bumper; camera edges (ZED 2i model); LiDAR 45 m. Per config: `scripts/course_v2_report.py`. The
course v1 column (simulator v3, same planner and width) is context only: course v2 is a new draw, not paired by seed, and
course v1 counted a stop-line overshoot as success.

### sem_course_v2_w12_a (2500 episodes)

| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) | speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % | exit handover % | hand-backs / run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 478 | 96.4 | 0.0 | 0.0 | 3.6 | 0.0 | 0.25 | 99.8 | 10.9 | 99.8 | 8.6 | 73.1 | 96.7 | 0.06 |
| L1 | 478 | 96.9 | 0.2 | 0.0 | 2.9 | 0.0 | 0.17 | 99.6 | 10.8 | 99.8 | 8.2 | 58.2 | 96.9 | 0.07 |
| L2 | 478 | 96.2 | 0.2 | 0.0 | 3.3 | 0.2 | 0.04 | 99.4 | 10.9 | 99.8 | 8.3 | 57.5 | 96.4 | 0.08 |
| L3 | 478 | 94.1 | 0.0 | 0.0 | 3.6 | 2.3 | -0.23 | 99.8 | 10.9 | 99.8 | 8.4 | 60.3 | 96.4 | 0.15 |
| L4 | 478 | 81.8 | 0.2 | 0.2 | 4.6 | 13.2 | -3.05 | 99.6 | 10.9 | 99.8 | 8.4 | 63.2 | 95.4 | 0.45 |

All levels (feasible, 2390): success 2225, collision 3, exit 1, stalled 86, timeout 0, stop_miss 75; score mean -0.56. No-route scenes: 109 of 110 stopped without contact, 0 collisions.
Collisions / exits (level, seed, speed mode, controller at the end): L1 800173 slow obstacle; L2 800342 nominal obstacle; L4 800228  obstacle; L4 800255 nominal obstacle.
stop_miss causes: no exit handover 0, stop outside 3.5 m 0, crossed without stop 75.

- **Success 96.4 / 96.9 / 96.2 / 94.1 / 81.8 %** (L0-L4); collisions 3 and exits 1 in 2,390 feasible episodes; no-route
  scenes 109 of 110 stopped without contact.
- **The L4 drop is the stop line, not the obstacle sector:** 63 of 87 L4 failures are stop_miss, all "crossed without a
  stop" after a normal exit handover, by a median of **0.04 m** (L3: 11, median 0.04 m). Road mode brakes from 12 km/h
  for a target 1.0 m before the line, placed through the map pose; the L4 along-track map error (sigma 0.6 m + jitter)
  plus the 0.1 s decision step (0.33 m at 12 km/h) eat the 1.0 m. Course v1 had 12 such overshoots at L4 at 6-8 km/h,
  but there an overshoot was not a failure. Not changed (needs Can): e.g. a larger stop target or a 20 Hz stop check.
- **Speed:** the planning handover happens at a median 10.9 km/h (p10-p90 9.9-11.9), **above 8 km/h in 99.8%** of
  episodes (coasting starts a median 19.3 m before the first pin, i.e. at the spawn: the 15-20 m approach is shorter than
  the ~31 m a 0.1 m/s^2 coast needs from 12 to 8 km/h). At the first pin the median is 8.2-8.6 km/h, above 8 km/h in
  58-73%.
- Stalls 2.9-4.6% per level (course v1 (a): 4-5% stalls incl. the post-stop ones).

### sem_course_v2_w14_a (2500 episodes)

| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) | speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % | exit handover % | hand-backs / run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 478 | 95.8 | 0.0 | 0.0 | 4.2 | 0.0 | 0.12 | 99.2 | 10.8 | 99.0 | 8.6 | 72.9 | 96.2 | 0.08 |
| L1 | 478 | 96.7 | 0.0 | 0.0 | 3.1 | 0.2 | 0.30 | 99.4 | 10.8 | 99.0 | 8.4 | 61.9 | 97.1 | 0.09 |
| L2 | 478 | 95.8 | 0.2 | 0.2 | 3.8 | 0.0 | -0.11 | 100.0 | 10.8 | 99.0 | 8.4 | 59.9 | 96.2 | 0.11 |
| L3 | 478 | 93.1 | 0.0 | 0.2 | 3.8 | 2.9 | -0.51 | 99.6 | 10.8 | 99.0 | 8.4 | 64.1 | 96.4 | 0.18 |
| L4 | 478 | 85.1 | 0.0 | 0.0 | 5.9 | 9.0 | -2.12 | 99.4 | 10.8 | 99.0 | 8.5 | 65.4 | 94.4 | 0.35 |

All levels (feasible, 2390): success 2230, collision 1, exit 2, stalled 99, timeout 0, stop_miss 58; score mean -0.46. No-route scenes: 110 of 110 stopped without contact, 0 collisions.
Collisions / exits (level, seed, speed mode, controller at the end): L2 800131  obstacle; L2 800313 nominal obstacle; L3 800473  obstacle.
stop_miss causes: no exit handover 0, stop outside 3.5 m 0, crossed without stop 58.

- **Success 95.8 / 96.7 / 95.8 / 93.1 / 85.1 %**; 1 collision and 2 exits in 2,390 feasible episodes; no-route 110 of 110
  stopped without contact. The run was interrupted at 1974/2500 (client teardown ~21:30) and resumed from rows.jsonl.
- Same pattern as w12: the L3-L4 drop is the stop line (58 stop_miss, all crossed without a stop, median 0.05 m).
- Speed at the planning handover median 10.8 km/h, above 8 km/h in 99.0%; at the first pin 8.4-8.6 km/h, above 8 km/h in
  60-73%.

### sem_course_v2_w12_a_filter (2500 episodes)

| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) | speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % | exit handover % | hand-backs / run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 478 | 96.9 | 0.0 | 0.0 | 3.1 | 0.0 | 0.34 | 99.2 | 10.9 | 99.8 | 8.1 | 55.6 | 96.9 | 0.06 |
| L1 | 478 | 96.0 | 0.0 | 0.2 | 3.8 | 0.0 | 0.10 | 99.2 | 10.8 | 99.8 | 7.6 | 41.4 | 96.0 | 0.07 |
| L2 | 478 | 94.1 | 0.0 | 0.2 | 4.4 | 1.3 | -0.29 | 99.0 | 10.9 | 99.8 | 7.6 | 40.0 | 95.4 | 0.09 |
| L3 | 478 | 88.9 | 0.0 | 0.6 | 6.3 | 4.2 | -1.52 | 98.7 | 10.9 | 99.8 | 7.7 | 41.1 | 93.3 | 0.19 |
| L4 | 478 | 77.6 | 0.0 | 0.4 | 10.7 | 11.3 | -3.83 | 97.9 | 10.9 | 99.8 | 7.8 | 41.9 | 89.7 | 0.41 |

All levels (feasible, 2390): success 2168, collision 0, exit 7, stalled 135, timeout 0, stop_miss 80; score mean -1.04. No-route scenes: 107 of 110 stopped without contact, 0 collisions.
Collisions / exits (level, seed, speed mode, controller at the end): L1 800430  obstacle; L2 800307  obstacle; L3 800264  obstacle; L3 800307  obstacle; L3 800466  obstacle; L4 800190  obstacle; L4 800475  obstacle.
stop_miss causes: no exit handover 0, stop outside 3.5 m 0, crossed without stop 80.

- **Success 96.9 / 96.0 / 94.1 / 88.9 / 77.6 %**; **0 collisions** (vs (a) 3), 7 exits, 135 stalls (vs (a) 86); no-route
  107 of 110 stopped without contact.
- **(a)+filter vs (a), same course v2 seeds (paired):** the filter trades (a)'s 3 collisions for more stalls and exits. Stalls
  where (a) succeeded on the same seed and level: L0 3, L1 8, L2 14, L3 18, L4 31; final cause at L3-L4 about half the
  filter (filter_refusal 10 / 24) and half the planner. Same direction as on course v1 ((a)+filter below (a) at L3-L4).
- Stop line: 80 stop_miss, all crossed without a stop (median 0.03-0.05 m).
- Speed at the planning handover median 10.9 km/h, above 8 km/h in 99.8%; at the first pin lower than (a) (median 7.6-8.1
  km/h, above 8 km/h in 40-56%): the filter brakes / slows earlier.

### sem_course_v2_w14_a_filter (2500 episodes)

| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) | speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % | exit handover % | hand-backs / run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 478 | 96.9 | 0.0 | 0.0 | 3.1 | 0.0 | 0.34 | 98.5 | 10.8 | 99.0 | 8.3 | 58.1 | 97.1 | 0.08 |
| L1 | 478 | 96.9 | 0.0 | 0.2 | 2.9 | 0.0 | 0.28 | 99.2 | 10.8 | 99.0 | 8.0 | 48.7 | 97.1 | 0.09 |
| L2 | 478 | 96.7 | 0.0 | 0.0 | 3.3 | 0.0 | 0.30 | 99.6 | 10.8 | 99.0 | 7.9 | 45.8 | 96.7 | 0.09 |
| L3 | 478 | 89.5 | 0.0 | 0.4 | 6.5 | 3.6 | -1.32 | 98.1 | 10.8 | 99.0 | 7.9 | 47.0 | 93.3 | 0.18 |
| L4 | 478 | 79.7 | 0.0 | 1.0 | 8.8 | 10.5 | -3.58 | 97.3 | 10.8 | 99.0 | 7.9 | 48.8 | 90.8 | 0.37 |

All levels (feasible, 2390): success 2197, collision 0, exit 8, stalled 118, timeout 0, stop_miss 67; score mean -0.80. No-route scenes: 110 of 110 stopped without contact, 0 collisions.
Collisions / exits (level, seed, speed mode, controller at the end): L1 800307  obstacle; L3 800234  obstacle; L3 800269  obstacle; L4 800047  obstacle; L4 800211  obstacle; L4 800475  obstacle; L4 800496  obstacle; L4 800497  obstacle.
stop_miss causes: no exit handover 0, stop outside 3.5 m 0, crossed without stop 67.

- **Success 96.9 / 96.9 / 96.7 / 89.5 / 79.7 %**; **0 collisions** (vs (a) w14 1), 8 exits (vs 2), 118 stalls (vs 99);
  no-route 110 of 110 stopped without contact.
- Paired vs (a) w14: stalls where (a) succeeded on the same seed: L0 1, L1 5, L2 4, L3 17, L4 23; final cause at L3-L4
  about one third the filter (9 / 15), the rest the planner. Same picture as w12.
- Stop line: 67 stop_miss, all crossed without a stop.
- Speed at the planning handover median 10.8 km/h (above 8 km/h in 99.0%); at the first pin median 7.9-8.3 km/h (above
  8 km/h in 46-58%).

### sem_course_v2_w12_c (2500 episodes)

| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) | speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % | exit handover % | hand-backs / run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 478 | 94.4 | 0.0 | 0.0 | 5.6 | 0.0 | -0.19 | 99.4 | 10.9 | 99.8 | 8.1 | 53.3 | 94.4 | 0.06 |
| L1 | 478 | 95.2 | 0.0 | 0.0 | 4.8 | 0.0 | -0.01 | 99.4 | 10.8 | 99.8 | 7.2 | 30.9 | 95.6 | 0.07 |
| L2 | 478 | 92.5 | 0.2 | 0.2 | 5.9 | 1.3 | -0.81 | 99.6 | 10.9 | 99.8 | 7.5 | 36.2 | 93.9 | 0.10 |
| L3 | 478 | 90.2 | 0.2 | 0.2 | 6.5 | 2.9 | -1.29 | 99.6 | 10.9 | 99.8 | 7.5 | 34.8 | 93.3 | 0.18 |
| L4 | 478 | 79.1 | 0.0 | 0.0 | 10.5 | 10.5 | -3.39 | 97.5 | 10.9 | 99.8 | 7.5 | 36.9 | 90.2 | 0.39 |

All levels (feasible, 2390): success 2157, collision 2, exit 2, stalled 159, timeout 0, stop_miss 70; score mean -1.14. No-route scenes: 110 of 110 stopped without contact, 0 collisions.
Collisions / exits (level, seed, speed mode, controller at the end): L2 800173 nominal obstacle; L2 800232  obstacle; L3 800138 slow obstacle; L3 800401  obstacle.
stop_miss causes: no exit handover 0, stop outside 3.5 m 0, crossed without stop 70.

- **Success 94.4 / 95.2 / 92.5 / 90.2 / 79.1 %**; 2 collisions, 2 exits, 159 stalls (the most of the three configs); no-route
  110 of 110 stopped without contact.
- Paired vs (a) w12 (episodes only (a) / only (c) succeeded): L0 14 / 4, L1 13 / 5, L2 24 / 6, L3 31 / 12, L4 59 / 46: (a)
  is ahead at every level, as on course v1.
- Stop line: 70 stop_miss, all crossed without a stop.
- Speed at the planning handover median 10.9 km/h (above 8 km/h in 99.8%); at the first pin the slowest of the three
  (median 7.2-8.1 km/h, above 8 km/h in 31-53%).
- Chain held after this config (Can, 2026-12-08 02:53): (c) w14 and the coast sensitivity not started.

