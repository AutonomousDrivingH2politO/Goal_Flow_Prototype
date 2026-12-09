# R1 circle-fit diagnostic (2026-12-06; read-only, no planner change)

`scripts/fit_diag.py`; numbers in `diagnostic/fit_diag.json`. Episodes: R1's 90 false-alarm stalls (65 whose blocking circle
is <= 1 m from a true pin, 25 >= 1 m) and 30 random R1 successes (default_rng(20261207)), each replayed with R1's settings;
**all 120 replays reproduce their rows**.

## How circles are computed today (code path)

`GoalFlowPlanner._circles` -> `corridor.cluster_obstacles(obs)`: Euclidean clustering of this scan's hits (`cluster_tol`
0.35 m, `min_cluster_pts` 1); per cluster the radius is FIXED by the camera class of the majority of its hits (bollard /
pin label -> 0.225 m, cone label -> 0.25 m); centre = `fit_circle_fixed_r`: start at the cluster mean + r along the sensor
ray, then <= 8 Gauss-Newton steps minimising (|c - p| - r) over the hits (>= 3 hits), falling back to the start if the
fit moves > 2r. Near-field circles (<= 4 m from the sensor) also enter the memory (running mean of the centre over
sightings within 0.6 m, radius = max seen). The filter rejects a candidate whose rolled-out box comes within 0.12 m of any
circle (current + remembered).

## 1. Fit error of near-field circles matched to a true pin (<= 0.5 m), every plan() scan

Radial: + = circle centre closer to the car (sensor) than the pin. Lateral: + = left of the sensor ray. Radius error vs
0.225 m (0 when the cluster is labelled pin, +0.025 when labelled cone). Values: median / p5 / p95 [m].

| band (sensor to pin) | circles | radial | lateral | abs lateral | radius error | labelled cone |
|---|---|---|---|---|---|---|
| all <= 4 m | 22,011 | +0.019 / -0.011 / +0.103 | -0.000 / -0.043 / +0.041 | +0.009 / +0.001 / +0.057 | +0.000 / +0.000 / +0.025 | 13.2% |
| 1.5-2.5 m | 8,938 | +0.019 / -0.012 / +0.104 | -0.001 / -0.046 / +0.040 | +0.009 / +0.000 / +0.059 | +0.000 / +0.000 / +0.025 | 12.3% |
| 2.5-4 m | 12,513 | +0.017 / -0.012 / +0.099 | +0.000 / -0.040 / +0.041 | +0.009 / +0.000 / +0.056 | +0.000 / +0.000 / +0.025 | 14.0% |

(No matched circle closer than 1.5 m: blind zone.) The fit itself is good: centres sit ~2 cm toward the car at the
median, up to ~10 cm toward the car at p95, laterally within +-4-6 cm; 13% of pin clusters are labelled cone and get
r = 0.25 (+2.5 cm). Both errors shrink the apparent gap, and they are of the same size as the true clearances of the
stalls (0.12-0.3 m) against the 0.12 m margin.

## 2. Counterfactuals on the 65 real-pin stalls (final scan of each stall)

| filter circles at the final scan | stalls with >= 1 safe candidate (of 65) | red flags (a safe candidate within 0.12 m of a TRUE pin) |
|---|---|---|
| as logged (R1) | 1 | - |
| (a) blocking circles <= 1 m from a pin replaced by the true pin (true position, r 0.225) | **46** | **0** |
| (b) such circles replaced by a refit, r fixed 0.225, centre = cluster mean + r along the ray (no iterations; replaced in 38 stalls, the rest had no current cluster within 0.6 m, e.g. memory circles in the blind zone) | 3 | 2 episodes |
| reference: true pins only, no other circle | 46 | 0 by construction |

- (a): with exact circles **46 of 65** stalls would have had a safe candidate, with **no** red flag: in those the stall
  is the circle error (centre offset toward the car and/or the cone radius) against the 0.12 m margin.
- The other **19 of 65** have no safe candidate even with perfect pins (identical to the true-pins-only reference): the
  candidate set has nothing that clears the real pins by 0.12 m at that scan (narrow gaps; candidate-side, not
  perception). They come from a few scenes (800119, 800139, 800222, 800289, 800295, 800358, 800363, 800371, 800407) at
  several levels. (The false-alarm label came from the held path's clearance; at the final scan no candidate matches it.)
- **What is wrong with the blocking circles in the 46 fixable stalls:** 73 blocking circles near a pin; median offset
  from the true pin **0.10 m** (p95 0.42), and **71% carry the cone radius 0.25 m**; 45 of the 46 stalls have at least
  one cone-radius blocker. In the 19 unfixable stalls the blocking circles are close to exact (median offset 0.015 m).
  Single-scan fits (section 1) are better than this (median 0.02 m, 13% cone-labelled): the filter circles also come
  from the **near-field memory**, which keeps the **largest radius ever seen** (one cone-labelled scan makes a pin 0.25 m
  for as long as it is remembered) and a **running-mean centre** (which lags as the car moves and the fit changes). The
  error in these stalls is therefore mostly memory (radius max + centre averaging), not the single-scan fit.
- (b): the simple fixed-radius placement is worse than today's fit (3 of 65 safe, 2 red-flag episodes): the cluster
  mean of the visible arc already lies behind the front surface, so + r pushes the centre too far from the car; today's
  Gauss-Newton fit corrects most of that. Not a candidate fix.

## 3. The 25 phantom-like stalls (blocking circle >= 1 m from any pin)

Final-scan blocking circles classified against the scene: edge-marker cones / stop-sign post and board (scene.side,
<= 0.6 m), the simulator's edge-clutter band (|d| - W/2 in -0.3..1.2 m; clutter points also carry 0.12 m noise), else
unexplained. With true pins only, every one of the 25 has all 126 candidates safe.

**edge clutter** (15):
- L1 800052: edge clutter band (|d| - W/2 = -0.15 m), 4.447 m from nearest pin; edge clutter band (|d| - W/2 = -0.10 m), 5.044 m from nearest pin
- L1 800182: edge clutter band (|d| - W/2 = 0.03 m), 4.641 m from nearest pin; edge clutter band (|d| - W/2 = 0.07 m), 5.918 m from nearest pin
- L2 800052: edge clutter band (|d| - W/2 = -0.13 m), 9.089 m from nearest pin; edge clutter band (|d| - W/2 = -0.09 m), 9.681 m from nearest pin
- L2 800159: edge clutter band (|d| - W/2 = -0.24 m), 7.171 m from nearest pin; edge clutter band (|d| - W/2 = -0.02 m), 9.825 m from nearest pin
- L2 800226: edge clutter band (|d| - W/2 = -0.01 m), 9.116 m from nearest pin; edge clutter band (|d| - W/2 = 0.11 m), 9.624 m from nearest pin
- L2 800254: edge clutter band (|d| - W/2 = 0.15 m), 10.905 m from nearest pin; edge clutter band (|d| - W/2 = 0.07 m), 10.889 m from nearest pin; edge clutter band (|d| - W/2 = -0.03 m), 10.884 m from nearest pin
- L2 800385: edge clutter band (|d| - W/2 = -0.26 m), 7.609 m from nearest pin; edge clutter band (|d| - W/2 = 0.09 m), 9.074 m from nearest pin
- L2 800407: edge clutter band (|d| - W/2 = -0.13 m), 5.242 m from nearest pin
- L3 800059: edge clutter band (|d| - W/2 = -0.16 m), 17.336 m from nearest pin
- L3 800113: edge clutter band (|d| - W/2 = 0.08 m), 8.278 m from nearest pin; edge clutter band (|d| - W/2 = 0.05 m), 9.377 m from nearest pin
- L3 800115: edge clutter band (|d| - W/2 = 0.03 m), 10.848 m from nearest pin; edge clutter band (|d| - W/2 = -0.00 m), 11.002 m from nearest pin; edge clutter band (|d| - W/2 = -0.09 m), 10.866 m from nearest pin
- L4 800009: edge clutter band (|d| - W/2 = 0.04 m), 7.705 m from nearest pin; edge clutter band (|d| - W/2 = -0.06 m), 8.299 m from nearest pin; edge clutter band (|d| - W/2 = -0.02 m), 8.779 m from nearest pin
- L4 800113: edge clutter band (|d| - W/2 = -0.28 m), 7.283 m from nearest pin; edge clutter band (|d| - W/2 = -0.01 m), 7.986 m from nearest pin
- L4 800123: edge clutter band (|d| - W/2 = -0.26 m), 3.476 m from nearest pin
- L4 800385: edge clutter band (|d| - W/2 = -0.17 m), 10.324 m from nearest pin

**edge clutter + just inside the edge (|d| - W/2 -0.3..-0.8 m)** (6):
- L2 800115: unexplained (|d| - W/2 = -0.41 m), 10.575 m from nearest pin; edge clutter band (|d| - W/2 = 0.34 m), 11.687 m from nearest pin
- L2 800499: edge clutter band (|d| - W/2 = 0.02 m), 4.844 m from nearest pin; edge clutter band (|d| - W/2 = 0.41 m), 4.6 m from nearest pin; edge clutter band (|d| - W/2 = 0.41 m), 4.504 m from nearest pin; unexplained (|d| - W/2 = -0.31 m), 3.838 m from nearest pin; unexplained (|d| - W/2 = -0.43 m), 3.638 m from nearest pin
- L3 800042: unexplained (|d| - W/2 = -0.40 m), 20.203 m from nearest pin; edge clutter band (|d| - W/2 = -0.19 m), 11.845 m from nearest pin
- L3 800052: unexplained (|d| - W/2 = -0.46 m), 6.086 m from nearest pin; edge clutter band (|d| - W/2 = -0.04 m), 7.08 m from nearest pin
- L3 800123: unexplained (|d| - W/2 = -0.36 m), 2.882 m from nearest pin; edge clutter band (|d| - W/2 = -0.19 m), 2.573 m from nearest pin; unexplained (|d| - W/2 = -0.41 m), 4.067 m from nearest pin
- L4 800115: unexplained (|d| - W/2 = -0.51 m), 6.985 m from nearest pin; edge clutter band (|d| - W/2 = 0.04 m), 11.086 m from nearest pin

**just inside the edge (|d| - W/2 -0.3..-0.8 m)** (2):
- L3 800147: unexplained (|d| - W/2 = -0.37 m), 5.62 m from nearest pin
- L4 800411: unexplained (|d| - W/2 = -0.81 m), 10.975 m from nearest pin

**unexplained (|d| - W/2 = -0.30 m)** (1):
- L2 800227: unexplained (|d| - W/2 = -0.30 m), 11.969 m from nearest pin

**unexplained (|d| - W/2 = -5.66 m)** (1):
- L4 800277: unexplained (|d| - W/2 = -5.66 m), 0.874 m from nearest pin

Summary: none is a stop-sign post / board or an edge-marker cone. 15 are inside the simulator's clutter band (|d| - W/2 in
-0.3..1.2 m, `LidarConfig.clutter_band`, false-positive clusters labelled pin or cone at random). 9 have at least one
blocker 0.3-0.8 m inside the edge, just outside the band: likely clutter clusters whose points have the clutter's 0.12 m
spread (plausible to about -0.5 m, less so for 800411 at -0.81 m); not confirmed, listed as unexplained. 1, L4 800277,
is mid-track 0.87 m from a pin (a merged or mis-fitted pin cluster). So the phantom-like stalls are the simulator's
clutter model; real trackside clutter on the car may differ.

## 4. Memory attribution on the 65 real-pin stalls (added 2026-12-06; read-only)

`scripts/fit_diag_memory.py`; numbers in `diagnostic/fit_diag_memory.json`. Each stall replayed with R1's settings (**65 of
65 reproduce**). Shadow memories get the same scans as the planner (open loop: the car drives R1's path); at the same
final scan as (a) the filter circles = this scan's circles (unchanged) + the variant's memory circles. The final scan's
network call is re-run with the same RNG state (samples identical in 65 of 65 for every variant) and the variant's circles,
so "chosen" is the candidate the planner would execute. Checks: the shadow of the R1 memory equals R1's filter circles in
65 of 65. (g) covariance per fit along / across the sensor ray from section 1's single-scan spread (std): < 2.5 m
radial 0.041 / lateral 0.047 m, 2.5-4 m 0.038 / 0.031 m (not tuned on the stalls).

| variant | stalls with a safe candidate (of 65) | of those within (a)'s 46 | red flag: chosen candidate within 0.12 m of a TRUE pin | stalls where any safe candidate is within 0.12 m of a TRUE pin |
|---|---|---|---|---|
| base: R1 memory (running-mean centre, radius = max seen) | 1 | 1 | 0 | 0 |
| (a) blocking circles <= 1 m from a pin -> true pin | 46 | 46 | 0 | 0 |
| (c) memory radius 0.225 inside the track, centres unchanged | 14 | 14 | 0 | 0 |
| (d) memory centre = latest single-scan fit (frozen when not seen), radius unchanged | 23 | 23 | 0 | 4 |
| (e) = (c) + (d) | 30 | 30 | 0 | 5 |
| (g) inverse-variance weighted centre + in-track radius 0.225 | 13 | 13 | 0 | 0 |
| (f) mem_fix (a2) as in the code | 25 | 25 | 0 | 2 |
| info: this scan's circles only (no memory) | 52 | 46 | 6 | 12 |
| info: (e) + radius 0.225 on this scan's in-track circles too | 30 | 30 | 0 | 5 |

Reading:
- **No variant reaches (a)'s 46; the best memory-only change is (e) = 30** (radius alone 14, centre alone 23). Every
  unblocked stall is inside (a)'s 46. No chosen candidate is within 0.12 m of a true pin in any variant.
- **Both memory parts contribute, the centre more than the radius.** (d) / (e) unblock more but let some safe candidates
  pass within 0.12 m of a true pin (4 / 5 stalls; never the chosen one here): the latest fit is sometimes worse than the
  mean, the same mechanism as the 9 re-anchoring collisions of the combined run (section 5).
- **(g) ~ (c):** the measured spread is nearly the same in both bands (0.03-0.05 m), so the inverse-variance weights are
  close to equal and (g) is essentially the running mean with the pin radius. Range-dependent weighting adds nothing at
  the measured spreads.
- **This scan's circles are not what blocks:** with this scan's circles only, 52 stalls (all 46 + 6) have a safe
  candidate, and the pin radius on this scan's circles changes nothing ((e) 30 = info row 30). The blockers are memory
  circles. But memory is needed for safety: without it 6 chosen candidates come within 0.12 m of a true pin (pins in
  the blind zone).
- The 16 of 46 that (e) does not unblock still have a memory circle off by enough to close the gap; which memory
  circles and why (e.g. last fit taken at close range from a partial arc) is not resolved here.

## 5. mem_fix (a2): what it does, and why goalflow_final left it out

Code: `GoalFlowPlanner._circles` calls `_mem_fix(obs, C, R, pose, used)` before the normal memory update when
`mem_fix=True` and the memory is not empty. For each remembered circle:
- **Centre and radius update:** if a current-scan circle lies within **0.3 m** (odom frame), the remembered centre AND
  radius are **replaced** by that circle's (latest observation, not averaged), the sighting count goes up, and that
  current circle is marked used (not averaged in again by the running-mean step).
- **Visibility / drop rule (not re-observed):** kept if its near surface is inside the blind zone or closer than the
  range where the lowest beam passes over it (`(mount_height - object height) / tan(lowest beam)`, object height by its
  radius: pin or cone), or if its angular span is (partly) outside the field of view. Otherwise it is **dropped** when
  every ray across its angular span is finite and returns beyond `dist + r` (free space behind its whole footprint).
- Unmatched current near-field circles then go through the plain running-mean step (gate 0.6 m, radius max).

Why it was left out (DEVIATIONS, "FREEZE: final configs and the test-seed run", Can, 2026-11-27, frozen at f3f4a51):

> **goalflow_final** = `goalflow_l3_circles` + track-edge critic (1.0 x clamp((0.12 - d) / 0.12, 0, 1), vectorised), no
> memory fix, no lambda3, no 2-scan entry rule, no refinement (`eval_corridor.py` planner `goalflow_final`: circle filter,
> 0.12 m margin, near-field circle memory with the running mean, edge_w 1.0). **Evidence:** the combined run (memory fix
> + edge critic) had 15 collisions = 13 memory-fix filter misses (replay: 9 re-anchored to an offset observation, 3
> dropped by the free-ray rule, 1 drifted) + 2, the same level as the circles run (2); the edge critic cut exits at L0 / L1
> from 11 / 10 to 4 / 2.

and the replay entry before it: "So the memory fix's replacement step is the main cause: the running mean of sightings
(old behaviour) is a better centre than the latest near-field observation."

Here (f) unblocks 25 of 65 with no chosen red flag but 2 stalls with a safe candidate within 0.12 m of a true pin; it was
frozen out on collisions measured at 3 m/s constant speed (setting before roof / juno_bangbang / EMX).

## 6. Slot 1 memory-design counterfactuals (2026-12-06; read-only; selection rule in DEVIATIONS, cbc97b0)

`scripts/fit_diag_memory2.py`; numbers in `diagnostic/fit_diag_memory2_{open,closed}.json`. Open loop: the 65 real-pin
stalls + the 30 R1 successes of section 1, each replayed with R1's settings (**95 of 95 reproduce**); shadow memories fed
R1's scans; the R1-memory shadow equals R1's filter circles in 65 of 65; every network re-run gives identical samples.
(l) / (o): sightings whose fitted centre is < 1.7 m from the sensor do not update memory. (o): class = majority of the
sightings' labels (ties pin), radius from the class. (m): memory stored and read with the true pose.

### 6a. Final scans of the 65 stalls

| variant | stalls with a safe candidate | chosen within 0.12 m of a TRUE pin | stalls with any safe candidate within 0.12 m of a TRUE pin | by level L1 / L2 / L3 / L4 (stalls 7 / 12 / 17 / 29) |
|---|---|---|---|---|
| R1 memory (reference) | 1 | 0 | 0 | 0 / 1 / 0 / 0 |
| (k) radius 0.225 inside the track (= (c)) | 14 | 0 | 0 | 2 / 5 / 4 / 3 |
| (l) (k) + no memory update from sightings < 1.7 m | 15 | 0 | 0 | 2 / 6 / 4 / 3 |
| (o) (l) with label fusion instead of the radius rule | 15 | 0 | 0 | 2 / 6 / 4 / 3 |
| (m) drift-free memory transform (open loop) | 46 | 2 | 4 | 2 / 6 / 13 / 25 |
| (n) (l) + (m) | 47 | 1 | 4 | 3 / 6 / 13 / 25 |
| (n2) (o) + (m) | 47 | 1 | 4 | 3 / 6 / 13 / 25 |

(No L0 stall among the 65.)

### 6b. Safety set

Definition (DEVIATIONS): plan() scans where a non-visible memory circle ((a2) rule, pin height) is binding: some candidate
is rejected only by non-visible memory circles and its pre-filter score is above the best safe candidate's (or R1
braked); plus the 6 final scans of the earlier no-memory row (L1 800358, L1 800363, L1 800371, L2 800358, L2 800371,
L3 800358). Result: **16,255 scans, all in 54 of the stall episodes** (mostly the braked scans of the stalls themselves);
**none in the 30 success episodes** (no non-visible memory circle was binding there).

| variant | scans: chosen within 0.12 m of a TRUE pin | scans: any safe candidate within 0.12 m | episodes with either | the 6 no-memory final scans (chosen / any) |
|---|---|---|---|---|
| R1 memory (reference) | 4 | 5 | 3 | 0 / 0 |
| (k) radius 0.225 inside the track (= (c)) | 4 | 69 | 11 | 0 / 0 |
| (l) (k) + no memory update from sightings < 1.7 m | 4 | 67 | 10 | 0 / 0 |
| (o) (l) with label fusion instead of the radius rule | 4 | 67 | 10 | 0 / 0 |
| (m) drift-free memory transform (open loop) | 654 | 1079 | 18 | 2 / 2 |
| (n) (l) + (m) | 366 | 1289 | 22 | 1 / 1 |
| (n2) (o) + (m) | 366 | 1289 | 22 | 1 / 1 |
| info: no memory at all | 1928 | 3313 | 33 | - |

- **R1 itself is not clean on this set:** 4 scans in 3 episodes (L1 800363 scan 135, L3 800466 scans 160-168, L4
  800466 scan 162) where R1's chosen path passes within 0.12 m of a true pin (no collision in R1).
- **(k)**: the same 4 chosen scans (R1's own); plus safe-but-not-chosen candidates within 0.12 m of a true pin on 69
  scans in 11 episodes, almost all scans where R1 braked (L4 800043: 42 scans; L1 / L3 800369: 13).
- **(l) = (o)** (identical everywhere: no blocking circle has a cone majority, see 6d): 5 chosen scans (R1's L1 800363
  and L3 800466 x2, L4 800466 no longer; one NEW at L3 800466 on a scan where R1 braked), 67 any-safe scans, 10 episodes.
- (m) / (n) / (n2) (drift-free memory) have many more red flags here (366-654 chosen scans, 18-22 episodes) and 1-2 chosen
  red flags on the 65 stalls. Not explained here (hypothesis: on these scans the drift-displaced R1 circle happens to
  cover a pin that the drift-free memory does not hold, e.g. a pin first seen inside the blind zone); diagnostic only.

### 6c. Selection rule applied

Unblocked stalls: (k) 14, (l) 15, (o) 15. **No variant among (k), (l), (o) has zero on the safety set** (nor does R1's own
memory). The rule's fallback names (k), but (k) does not meet the zero condition either; the rule does not cover this
case. **No Slot 1 memory design is selected; decision for Can.** (Also: (l) / (o) gain 1 stall over (k).)

### 6d. Diagnostics: drift (m, m2, n, n2)

**Closed loop** (the episode replayed; harness check: 3 of 3 R1 episodes reproduce their outcome in this mode):

| run | L1 | L2 | L3 | L4 | all |
|---|---|---|---|---|---|
| (m) drift-free memory transform, 65 stalls | 1 of 7 succeed | 4 of 12 succeed | 9 of 17 succeed | 23 of 29 succeed | 37 of 65 succeed; other outcomes {'stalled': 28} |
| (m2) L3 / L4 stalls with L1 drift (= EMX drift) | - | - | 11 of 17 succeed | 23 of 29 succeed | 34 of 46 succeed; other outcomes {'stalled': 12} |

No collision in either closed-loop run. Open loop, (m) unblocks 46 of 65 (L1 2/7, L2 6/12, L3 13/17, L4 25/29) and
(n) / (n2) 47: **after removing drift, radius and the < 1.7 m band, 18 of 65 are still blocked (mostly L1 / L2)**;
these are the stalls whose candidate set cannot clear the true pins by 0.12 m (section 2: 19 of 65).

**Drift is mostly a stress-level effect, and partly a simulator artefact.** Closed loop, drift-free memory resolves 23 of
29 L4 stalls, and L1 drift at L3 / L4 resolves 34 of 46 (L3 11/17, L4 23/29). In the simulator the belief is
`belief = true pose + drift` with the drift a world-frame random walk in (x, y, yaw), so a heading error does not rotate
the believed displacement: the odom frame is not rigid. A remembered point then moves by about (absolute heading error) x
(distance driven since it was seen) even with NO new drift. In the 16 stalls of the fit_viz set, freezing the drift at its
value at the last sighting still leaves 0.20-0.38 m of the memory error in the 5 largest cases (absolute heading error
5.4-11.4 deg at L3 / L4 after ~40-60 m, times 2-2.6 m driven). Real dead reckoning with a constant heading offset is a
rigid rotation and keeps relative positions. So the L3 / L4 drift stalls overstate what odometry drift would do on the car.

### 6e. Simulator models (as implemented)

**Odometry drift** (`sim/sem.py run_episode_sem`, `sim/config.py NOISE_LEVELS`): at every replan (each scan) an increment
N(0, drift_xy) in x and y and N(0, drift_yaw_deg) in yaw is scaled by sqrt(ds / 0.30 m), ds = true distance moved since the
last replan (no drift while standing), and added to the drift (random walk, zero mean, no bias); the believed pose =
true pose + drift, componentwise in the world frame. Per-level sigmas per 0.30 m: L0 0 / 0; L1 0.005 m / 0.05 deg; L2
0.010 / 0.10; L3 0.020 / 0.20; L4 0.040 / 0.40; EMX = L1. Resulting 1-sigma after D metres (per axis; sigma x sqrt(D / 0.3)):

| level | xy after 1 m | yaw after 1 m | xy after 3 m | yaw after 3 m |
|---|---|---|---|---|
| L1 / EMX | 0.009 m | 0.09 deg | 0.016 m | 0.16 deg |
| L2 | 0.018 m | 0.18 deg | 0.032 m | 0.32 deg |
| L3 | 0.037 m | 0.37 deg | 0.063 m | 0.63 deg |
| L4 | 0.073 m | 0.73 deg | 0.126 m | 1.26 deg |

(Over a whole ~50 m episode at L4: yaw sigma ~5 deg, which with the non-rigid frame above is what moves remembered pins.)

**Camera labels** (`sim/lidar.py scan`): per scan, each object gets one class for all its hits, flipped pin <-> cone with
probability p_mis (L0 0, L1 / EMX 0.05, L2 0.08, L3 0.12, L4 0.20), independently per scan; trackside objects (post /
board) keep their class; clutter clusters get a random pin or cone label (50/50) per cluster. Every in-track object in the
sem_course scenes is a pin (r 0.225 m); a cluster's label is the majority of its hits' labels. **Blocking circles of the
65 stalls (R1 memory, final scan): 67 circles; sightings median 17; 62 of 67 had >= 1 cone-labelled sighting; none had a
cone majority** (so label fusion gives every one r 0.225: (o) = (l) here).

## 7. The drift-free red flags of (m) / (n) / (n2), and which baselines use memory / pose_odom (2026-12-06; read-only)

`scripts/drift_free_redflags.py`; numbers in `diagnostic/drift_free_redflags.json`. The 5 episodes with (m) chosen red flags
on the safety set, replayed with R1's settings (5 of 5 reproduce); at the first, middle and last red-flag scan the network
is re-run with the (m) circles (same RNG) and the violated true pin is inspected.

**No frame inconsistency.** The simulated scan (points, edges, ranges) is relative to the TRUE pose; the belief enters only
the map-derived quantities (goal line, ego status) and `pose_odom`. In the counterfactual, (m) stores and reads memory with
the true pose, the candidates are in the true sensor frame, and the true pins are taken with the true pose; the R1-memory
shadow equals R1's filter circles at every inspected scan. The drift-free memory circle of the violated pin sits 1.6-2.4 cm
from it with r 0.225, i.e. correct.

**Cause: near misses inside the margin, counted once per stall scan.** 650 of the 654 red-flag scans are three episodes of
one scene (800371 at L1 / L2 / L4), on the braked scans of the stall (the car stands ~300 scans). Examples:
- L1 800371, scan 182 (and 336, 489, car standing): R1 brakes; with (m) the chosen path passes pin 10 (1.0 m from the
  sensor, in the blind zone) at **0.105 m** true clearance. The (m) memory circle is 1.6 cm off (on the far side), the R1
  circle 0.4 cm off; the filter is satisfied at 0.12 m to the circle, the true clearance is 1.5 cm less.
- L2 800371, scan 190: same pin, true clearance **0.108 m**; (m) circle 2.4 cm off, R1's 3.1 cm off (on the near side,
  which is why R1 blocks).
- L4 800371, scan 170 (and L3 800466 scan 160, L4 800217 scan 306): the violated pin is FAR (3.5-6.9 m), protected only by
  this scan's circle, whose fit is 5-10 cm off; true clearance **0.08-0.117 m**. R1 braked here because a drift-displaced
  memory circle elsewhere blocked; drift-free, that circle no longer blocks and the planner takes a path past the far pin.
So drift-free memory removes drift-made blocks and exposes ordinary circle-fit error (1-10 cm) against the 0.12 m margin;
smallest true clearance seen 0.08 m, nothing near contact. Same mechanism as R1's own 4 chosen red-flag scans.

**Which planners use near-field memory, observed edges / edge memory, and pose_odom** (code as of this commit):

| planner (`eval_corridor.py`) | near-field / obstacle memory | edges | consumes `pose_odom` for |
|---|---|---|---|
| (a) `observed_stubfix` (lattice, observed) | none (this scan's circles) | this scan's observed edges | kept plan `plan_w` and failed-search cache (odom frame); commit memory |
| (a)+filter `observed_stubfix_filter` | (a)'s planner + `safety_wrap._CircleMemory` near-field circle memory **with the memory fix (a2)** (`mem_fix=True`) | as (a) | as (a) + the circle memory |
| (b) `observed_l3` (`l3_config`) | obstacle tracker (`tracking.py`, odom frame) | **edge memory** (`tracking.py`, odom frame) | tracker, edge memory, kept plan, fail cache |
| (c) `observed_l3_noedge` | obstacle tracker | this scan's observed edges | tracker, kept plan, fail cache |
| GoalFlow `goalflow_juno` | near-field circle memory, running mean (no mem_fix) | this scan's edges (BEV + densified for the edge critic) | circle memory (`_memory_hits` is computed but unused with the circle filter; `prev_path` only with lambda3, off) |

All planners also get the goal line and ego status through the belief, and the closed loop's controller follows the planned
path in the odom frame with the believed pose (`run_episode_sem`: `belief_now = true pose + drift` between replans), so every
planner is exposed to the odometry model, the memory-based ones most.
