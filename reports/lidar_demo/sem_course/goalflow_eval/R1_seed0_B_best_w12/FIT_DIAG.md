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
