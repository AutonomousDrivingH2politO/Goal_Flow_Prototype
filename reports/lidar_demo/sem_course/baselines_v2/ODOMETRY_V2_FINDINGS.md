# Simulator v2 (rigid odometry): belief-error findings and a v3 proposal (2026-12-06, read-only)

Scripts: `scripts/odometry_v2_findings.py` (`--part odo`, `--part replay`). Outputs:
`diagnostic/odometry_v2_odo.json` and `diagnostic/odometry_v2_replay.json`. No simulator or planner code was changed.

## 1. What changed from v1 to v2

The Odometry class was run alone along a straight 40 m drive (0.30 m per replan, 2000 draws per level). Values are
median / 90th percentile of the believed-vs-true error.

| level | at 40 m | lateral v1 (additive) | lateral v2 (rigid) | yaw (both) |
|---|---|---|---|---|
| L1 | | 0.04 / 0.09 m | 0.16 / 0.39 m | 0.4 / 0.9 deg |
| L2 | | 0.08 / 0.19 m | 0.33 / 0.78 m | 0.8 / 1.9 deg |
| L3 | | 0.16 / 0.38 m | 0.66 / 1.56 m | 1.5 / 3.7 deg |
| L4 | | 0.32 / 0.76 m | 1.31 / 3.12 m | 3.0 / 7.5 deg |

The yaw draws are identical in both versions. In v2 the yaw error integrates into position error (about yaw x distance
driven, growing roughly as distance^1.5); in v1 it never moved the position. The per-level sigmas were set under v1, so
under v2 the same levels mean about 4x the lateral belief error at the end of the course.

## 2. Where the belief error reaches the car

The believed pose (`obs.pose_odom`) is used in two ways:

- **Odometry-frame quantities.** The near-field circle memory, the kept plan, the edge memory of (c), and the controller
  between scans. These only see the change in belief error over a few metres, which stays small (the 800016 collision,
  0.22 m, is the largest case seen).
- **Map quantities placed through the belief.**
  - In `lidar.scan`: the goal line and `ego_state` (believed lateral offset and heading relative to the track).
  - In `sem.py`: the stop line and the track-direction fallback path.

  These see the full accumulated error (metres at L4).

**Baseline (a)** reads only the goal line. Its corridor sets the corridor's last left and right vertices to the goal
line's endpoints (`corridor.py:382-394`). With the belief displaced towards the centre, the endpoint on the side the car
really is on lands outside the real track edge, by about the lateral belief error.

**GoalFlow** reads both: the goal line is BEV channel 5 (`raster.py:101`), and `ego_state` is its ego vector. So the
v2 GoalFlow reference will see the same effect.

## 3. Replays of (a) w12 on v2

Re-run: all 91 L3/L4 exits plus 91 random L3/L4 successes. All 182 reproduce their rows exactly.

| group | n | belief xy error at end (p50 / p90) | belief more central than truth | distance to goal at the end (p50) | v1 outcome, same seed |
|---|---|---|---|---|---|
| L3 exits | 23 | 1.17 / 2.01 m | 23 of 23 | 0.6 m | 22 success, 1 collision |
| L3 successes | 23 | 0.59 / 1.17 m | | | 23 success |
| L4 exits | 68 | 2.32 / 3.91 m | 68 of 68 | 1.1 m | 66 success, 2 stalled |
| L4 successes | 68 | 1.23 / 2.53 m | | | 66 success |

- **Where the exits happen:** every one of them in the last metre or two before the goal line, with the belief
  displaced towards the centre. Exits carry about twice the belief error of successes at the same level.
- **Counterfactual** (goal line placed through the true pose, everything else unchanged, belief error included):
  **88 of 91 exits become successes** (L3 22 of 23, L4 66 of 68). The remaining 3 still exit.

**Conclusion.** The v2 drop of (a) and (a)+filter at L3 and L4 is almost entirely one mechanism: the map's goal line,
placed through a belief that has drifted 1-4 m, opens the corridor past the real edge at the goal. It is not the planner
losing the obstacles or the track edges.

## 4. Proposal: simulator v3, separate map localisation from odometry

**(A, recommended) Two pose estimates.**
- **Odometry:** v2 rigid, unchanged. It is used for the odom-frame quantities (memory, kept plans, controller).
- **Map localisation:** a separate believed pose for everything placed from the map: goal line, stop line, `ego_state`
  offset and heading, and the track fallback. Its error is bounded rather than drifting: a per-episode constant offset
  plus a small per-scan jitter, with sigmas per level (to be set, e.g. from GNSS/RTK or line-detection accuracy).

Rationale: on the real car the goal and stop lines come from detection or a GNSS fix, and neither drifts with distance
driven. The counterfactual in section 3 is the zero-error limit of (A); it removes 88 of 91 exits. With (A), v2's
odometry effects stay (memory displacement, as in the 800016 collision), and the map errors become a separately
controlled factor.

**(B, alternative) One pose, recalibrated yaw.** Scale the yaw sigmas down (about /4) so v2's lateral error at 40 m
matches v1's. Simpler, but it changes the meaning of the noise levels, and it still makes map placement drift.

**(C, not proposed as a simulator change) Planner-side clamp.** Corridor endpoints would be clamped to the observed
edges. This would fix (a) only, not GoalFlow's raster or ego vector, and it changes a frozen baseline.

**Open question for Can:** the Juno's real source of the goal and stop lines (detection, map + GNSS, or map + odometry)
decides between (A) and (B). If the real car really places them through odometry alone, v2 is the honest model and the
exits are a real finding.

**Effect on step 5:** the v2 GoalFlow reference would run under the same map-through-odometry effect. Its L3/L4 results
will mix planner quality with goal-line displacement, unless v3 (A) lands first.
