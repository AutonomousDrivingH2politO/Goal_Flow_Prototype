# Deviations and findings

Every departure from the GoalFlow paper (`docs/GoalFlow.pdf`, arXiv 2503.05689v6) and from the
agreed designs in `PROMPT_LIDAR_DEMO.md`, with the reason. Newest findings first within each part.

## Part A. Findings from Phase L0 (simulator and corridor planners)

### A1. Funnel smoothing + pure pursuit is not feasible with a 10° steering limit

The agreed corridor design smooths the A* door sequence with line-of-sight (funnel) smoothing and
then checks curvature. Implemented as specified (`src/gfsem/planners/corridor.py`, kept as the
baseline **"corridor-funnel (original design)"**), it fails on scenes that are kinematically
feasible for Juno:

* The funnel path is a polyline that hugs the inflated obstacle corners. Juno can turn at most
  R = 1.60 m / tan 10° = 9.07 m. Lateral shifts at doors need an S-curve that starts about 10 m
  before the door. A polyline aimed straight at the door corner turns too late, so the rollout
  collides and the door is blocked even though a smooth path through it exists.
* Replanning at 10 Hz from the current pose makes it worse. Each new funnel path starts from
  wherever the car is, so the car is never on the early-turn line, and it can drift into a state
  with no feasible continuation.
* Measured on seeds 0–149 at L0, with the version that also reused plans and remembered blocked
  doors ("step 7"): 139/144 oracle-feasible scenes succeeded (96.5%), 0 collisions. Every failure
  braked at spawn with every door blocked by the curvature check (seeds 11, 58, 124, 134, 149).
  Pure original design at the single 0.25 m margin, seeds 0–499 at L0 (privileged, true
  scene): **361/477 (75.7%)**, all failures braking with doors blocked by the curvature check.
  The corridor-lattice teacher gets 474/477 (99.4%) on the same scenes
  (`reports/lidar_demo/l0/summary.md`).

**This also applies to the real AD-SEM stack.** Any planner that hands a corner-hugging polyline to
pure pursuit on Juno with the 10° limit will, in tight door sequences, either cut corners into
bollards or brake. The smoother has to be curvature-aware: it must plan in the space of
paths Juno can drive, not smooth geometrically and check afterwards.

### A2. Corridor-lattice planner (replaces step 5 of the agreed design)

`src/gfsem/planners/corridor_lattice.py`. Steps 1–4 and 6 are unchanged: Delaunay doors and walls,
A* with narrow-door and tentative-door costs, braking when there is no route. Step 5 is replaced:

* A* gives the top routes, as distinct door sequences found by blocking one obstacle door at a time.
* For each route, a forward-arc lattice search runs inside the route's **homotopy corridor**: a
  flood fill of triangles from the start that crosses only edges with no obstacle endpoint, or
  edges equivalent to one of the route's doors. All left-edge vertices count as one "L" vertex and
  all right-edge vertices as one "R".
  An earlier version used "chain triangles + every triangle sharing a vertex". That leaked
  around shared bollards, so alternative routes collapsed into the same path.
* Curvature ladder: 0.8 κ_max, then 0.9, then 0.95 (the oracle's limit). The level each plan needed
  is logged. On seeds 0–499: 469 plans needed 0.8, 3 needed 0.9, 2 needed 0.95.
* Curvature continuity: at most 2 curvature steps (of 7) between consecutive 1 m primitives, so pure
  pursuit can track the path.
* Validation is a closed-loop simulation: pure pursuit with a 2.5 m lookahead, the bicycle model,
  dt = 0.05 s. If that fails, the same route is retried with a stronger clearance preference in the
  lattice cost (cost shaping only, the margin is unchanged).
* **Teacher (privileged)**: the world is static and fully known, so it plans once per episode. It
  replans only if the car leaves the plan by more than 0.5 m (never happened at L0).
* **Observed baseline**: event-triggered. A kept plan is re-checked against each new observation
  and replanned only when it collides (0.25 m), ends more than 4 m short of the horizon, or the car
  deviates. Replans warm-start from the valid prefix of the old plan (dropping 4 m before the first
  invalid pose). The beam is 300, against 800 for the teacher.
* Multimodal labels: the lattice inside each of the top-K distinct routes, deduplicated by homotopy
  signature. This replaces the "±15% edge-cost noise" in the prompt.
* Plans are extended 5 m straight past the goal line. Without that, the kept plan ran out
  next to the goal and the replan failed.

### A3. Margins: plan with 0.25 m, accept tracked rollouts at 0.12 m

* The oracle, the door rule, the lattice and the warm-start validity check all keep **0.25 m** from
  obstacles.
* A **tracked rollout** (pure pursuit following the plan) is accepted if it keeps **0.12 m**.
  Pure-pursuit corner cutting of a few cm is expected (measured: 0.1–7.5 cm into the 0.25 m band on
  the paths that failed a single-margin check). With one 0.25 m margin everywhere, the teacher
  reached 464/477 (97.3%), with tracking error as the main failure cause.
* Episode success is unchanged: goal line reached with no contact and no track exit. Minimum
  clearance is reported separately (5th percentile in the results table).

### A4. Definition of "feasible" (the scene oracle)

`src/gfsem/sim/scene.py::oracle_feasible`. A scene is feasible if a forward-arc lattice
(1 m arcs, 7 curvatures up to **0.95 κ_max**) reaches the goal line with Juno's box keeping
**0.25 m** from every obstacle disc and staying inside the track (0 m to the edge).
Two changes from the first L0 version, both recorded here:

1. The obstacle inflation went from 0.15 m to **0.25 m**, so "feasible" matches the door rule
   (gap − 2r ≥ width + 2 × 0.25 m).
2. The box is now checked **every 0.25 m** along each arc (it was the middle and end of each 1 m
   arc). One "feasible" scene (seed 58 at the time) existed only because its path broke the margin
   by 1.5 cm between samples.

About 5% of scenes are generated without a feasible route (half of them as full bollard walls),
and their label comes from the same oracle.

### A5. Door rule against the track edge

The prompt's door rule is for gaps between obstacles. For a gap between an obstacle and the track
edge, the planners now measure the distance to the edge **line** (not to the nearest 1 m edge
sample) and require width + 0.25 m. That is clearance on the obstacle side only, matching the
oracle, which keeps 0 m from the edge. Found on seed 170: its only route passed a bollard 1.62 m
from the edge, which the two-sided rule (1.665 m) called a wall.

### A6. Observed-lattice is worse at L0 than at L1/L2: two edge-test artefacts (analysed 2026-11-25)

Observed corridor-lattice succeeded on 91.2% of feasible scenes at L0 but 97.1% at L1 and 98.1% at L2
(3513584); 33 seeds failed only at L0. Full analysis: `reports/lidar_demo/l0/a6/README.md` (original
planner, worktree at bb0a9c1 = 50e9ad9 planner code, no L3 additions). With the edge-fill fix (A6b) 9 of the
33 already succeed at L0. The rest:

* **Goal-line edge stub (10 seeds; first brake 0.1-1.6 m before the goal).** On a curved track the goal
  line is oblique in the ego frame; after the observed edges are cut at it, one side keeps a 2-point stub
  (~0.15 m) at the line's end. The track-exit test in `CollisionWorld.clearance` (corner behind the inward
  normal of the nearest edge point) then puts all four corners "outside": the car's own pose is a track
  exit and every replan is rejected.
* **Fill edge inside the true edge beside the car (7 seeds; 3.7-20 m before the goal).** The forward
  LiDAR sees no edge beside the car; the 12 m fill lies 0.21-1.94 m inside the true edge there, and the
  car's corners (truly 0.15-0.2 m inside the track) fail the 0.12 m check against it.
* **Plan fails, own pose OK (11 seeds; 5 near the goal, 6 mid-course; incl. collisions 287 and 451).**
  The lattice finds no curvature-feasible path. Still open.
* One other own-pose failure (397) and 4 seeds that never brake (106 exits).

**Why only at L0:** the same own-pose failures occur at L1/L2 (8 and 6 of these seeds), but noisy edges
change from scan to scan, so a later scan passes; at L0 the faulty geometry repeats in every scan and the
brake is permanent.

**Rejected hypothesis:** smaller fitted radii at L1/L2 making tight gaps look wider. The planner fits only
circle centres (radius from the camera class); class flips are 4.9% / 8.2% at L1 / L2, and the narrowest
route gap looks 2-3 mm *narrower* than the truth, not wider.

**Approved fixes (2026-11-25):** (1) fix the goal-line stub at its source, where the edges are cut at the
goal line (`corridor.py`), observed mode only; the privileged teacher must keep 474/477 feasible successes,
0 collisions, 23/23 correct brakes on seeds 0-499 at L0. (2) Edge memory beside the car, in the L3 config
only (start relief is not used as a stand-in). Note for the L3 report: the corridor baseline then has edge
memory while GoalFlow's BEV stays single-scan. After both, the A6 table is rerun and the 11 plan-failure
seeds are classified (collisions 287 and 451 first).

### A6b. Bug found and fixed: the 12 m edge fill put points inside the track (L1–L4)

The opposite-edge fill offset each noisy edge point by the track width along a tangent from its
two neighbours. With noisy edges that tangent swung wildly, and the 12 m lever turned it into fill
points up to ~4 m inside the track (and behind the car). Both the observed planners' corridor and
the BEV drivable channel were affected. Fix (`sim/edges.py`): fit a curve to the source edge in its
chord frame (degree by length: line under 12 m, quadratic under 25 m, cubic above, one round of
outlier rejection), offset the *fitted* curve, and reject fill points closer than width − 1 m
to the source edge. Worst per-edge error at L4 is now 1.31 m (from observed points; median 0.69 m).
Test: `tests/test_sim_data.py::test_edge_fill_rejects_bad_offsets_on_noisy_edges`.

Effect: of the 18 seeds checked that succeeded at L3 but stalled at L4 in the evaluation, 16 now
succeed at L4. **The L1–L4 observed numbers in `reports/lidar_demo/l0/summary.md` predate this fix**
and will be regenerated together with the A6 fixes (Part C, item 1). The L1 shards are
unaffected (raw observations, rasterised at load time).

### A7. Why corridor-funnel is worse on the true scene (75.7%) than observed (81.6%)

On the 58 scenes funnel-observed solves and funnel-privileged does not, the observed run sees 92%
of the obstacles at spawn (those behind rows appear late) and plans only to its ~25 m edge
horizon, so its curvature check blocks fewer doors. Its successes there keep a median clearance
of 0.17 m (p10 0.04 m), below the 0.25 m the privileged run requires. Its higher collision rate
is mostly a separate effect: 14 of its 18 collisions are on scenes the privileged run solves
(noisy detections), only 4 on scenes it fails.

### A8. Other simulator choices

* Juno's overhangs are not in the data sheet. Assumed symmetric: 0.6375 m front and rear of the
  axles (`configs/vehicle.yaml`, TODO(Can)). The ego frame origin is the rear-axle centre.
* The LiDAR is mounted on the front axle (x = 1.60 m), 1.10 m high, pitched 7° down. The cone
  visibility limit (≈ 2.03 m) and occlusion follow from the beam geometry. Cones do not hide
  bollards behind them, since beams pass over the cone. A beam exactly level with a bollard top
  does not count as passing over it.
* Free space in the raster is a Nav2-style raytrace. Rays without a return clear out to the
  maximum range, because ground returns would. Dropped returns clear nothing.
* **Observed edges.** Where one road edge is not observed (outside the 120° FOV near the car, or
  hidden behind a bollard row), it is filled from the opposite observed edge offset by the nominal
  track width (12 m). Observed points always take precedence. This is a map prior. Without it the
  observed planners braked on the inner edge of curves. The BEV raster's drivable channel uses the
  same function (`sim/edges.py::observed_edges`), so the learned planner and the corridor planners
  see the same road (`tests/test_sim_data.py`). The L1 shards store raw observations and are
  rasterised at load time, so the change needs no regeneration.
* BEV goal channel (5): the goal segment is clipped to the raster and drawn 2 px thick. If no part
  of it is inside, the far edge (rows 0–1, max x) is drawn inside the drivable corridor. Earlier it
  was a 1 px row that vanished in renders, and a goal segment beside the raster on a curve drew
  nothing. Test: channel 5 non-empty in every frame of a shard.
* Localisation drift is a random walk of the odom-frame offset, updated at each replan. It affects
  the goal line, the track-relative ego status and anything a planner keeps in the odom frame.
* Noise presets L0–L4 are listed in `src/gfsem/sim/config.py`. L0 is noise-free but still has
  occlusion and limited FOV and range, so "observed L0" is not "privileged".

## Part B. Planned model against the GoalFlow paper (checked before L1, model not built yet)

| Item | Paper | Plan (PROMPT_LIDAR_DEMO §3) | Status |
|---|---|---|---|
| Input / perception | Transfuser camera + LiDAR fusion into F_bev, aux losses on HD map (CE) + 3D boxes (CE, L1), w = 10/1/10 (Eq. 13) | 6-channel BEV raster from simulated LiDAR + edges, small ResNet → 16×16×D; optional aux head on true obstacle discs + drivable area (BCE) | **Deviation** (simulator has no camera; the raster mirrors the Nav2 costmap) |
| Hidden size | 256 baseline, 1024 best (Table 5) | D = 256 | Same as the paper's baseline; scaling not planned |
| Goal vocabulary | k-means on training endpoints (x, y, θ); N = 4096 or 8192 | k-means on teacher endpoints, θ scaled 1 rad = 2 m; N = 1024, sweep {256, 1024, 4096} | **Deviation**: smaller N (4 s horizons in a 12 m track give a much smaller endpoint space); the θ scaling is ours (paper does not state one) |
| Distance score target | softmax(−‖g_i − g_gt‖₂), no temperature (Eq. 3) | temperature T = 0.5 m | **Deviation** (sharper target for a small, dense vocabulary); listed in the prompt |
| DAC target | binary; all 4 corners of the shadow vehicle inside the drivable polygon | full Juno polygon inside track polygon minus *true obstacle discs* | **Deviation**: full polygon (corners alone miss a bollard between them) and obstacles included (the paper's DAC ignores them) |
| Scorer decoder | query = F_V + F_ego, key/value = F_bev, transformer decoder, two MLP heads | 3 layers of **cross-attention + FFN only, no self-attention among the goal queries** (each goal is scored independently given the BEV); the standard decoder is kept as `scorer_self_attn=True` for an ablation | **Deviation** (found when the first full run thrashed): self-attention over the 1,024 vocabulary queries is a 1024 × 1024 map per head; at batch 64 stage A needed 17.65 GB of MPS memory on the 16 GB Mac (119 s/step). The paper does not say whether its decoder has goal self-attention. Layer count not given in the paper |
| Batch size (stage A) | — | effective batch 64 as specified, as **2 accumulated micro-batches of 32** (4.65 GB, ~0.83 s/step on MPS); stages B and regression at batch 64 directly (1.4 GB) | Memory on the Mac. Gradients verified equal to a full batch (float64, max relative difference 3e-6); BatchNorm statistics are per micro-batch |
| Goal selection | δ̂_final = w1 log δ̂_dis + w2 log δ̂_dac | same | w1, w2 not given in the paper; to be tuned on validation |
| Goal loss | L_goal = w4 L_dis + w5 L_dac, w4 = 1.0, w5 = 0.005; L_dis soft-target CE (Eq. 15), L_dac BCE (Eq. 16) | **w5 = 0.1 for the main seed-0 run**; 0.005 (paper) kept as an ablation on the P16v; sweep w5 ∈ {0.005, 0.1, 1.0} | **Deviation**: with w5 = 0.005 the shared encoder gets almost no obstacle signal (L_dac is ~0.5 against L_dis ~5), and in an early render g* landed next to an obstacle between the two modes. Our DAC target includes obstacles (the paper's does not), which makes it the encoder's main obstacle signal |
| Rectified flow | x0 ~ N(0, σ²I), σ = 0.1 best (Table 4); x_t = (1−t)x0 + tτ_norm; v = τ_norm − x0; τ_norm = H(τ_gt); L1 loss (Eq. 17) | same, σ = 0.1, L1, sweep σ ∈ {0.05, 0.1, 0.2} | Same. The intro notes use σ = 1 and MSE, which is the generic form |
| Normalisation H | not specified | per-axis affine to ≈ [−1, 1] from 1st/99th percentiles, stored in the checkpoint | Our choice |
| Trajectory | 2 Hz, 4 s → 8 waypoints (NAVSIM) | 4 Hz, 4 s → 16 waypoints (x, y), heading by finite differences | **Deviation** (finer for 3 m/s door manoeuvres) |
| Generator network | x_t linear, t and goal sinusoidal; F_env = E_env(Q, F_bev+F_ego, …) with learnable Q; F_all = concat(F_env, F_goal, F_traj, F_t) → N attention layers (Eqs. 7–9) | 16 waypoint tokens, 1 time, 1 goal, 16 env queries cross-attending to F_bev + F_ego, 4 encoder layers | Same structure; N not given in the paper |
| Condition dropout | "follows classifier-free guidance, conditioning set randomly masked"; probability not given | goal token → learned null token with p = 0.1 | Our probability; we mask only the goal (needed for the shadow trajectory) |
| Timestep distribution (training) | not stated | switchable uniform / logit-normal | Our choice; the intro notes use uniform |
| Sampling | Euler, Eq. 11; "smoothing method in [9] that re-scales the timesteps nonlinearly" (SD3 timestep shift) | Euler, n ∈ {1, 2, 5, 10}, uniform steps | **Deviation** unless we add the SD3 shift; to be ablated (matters only for n > 1) |
| Samples | 128 / 256 | M = 128 | Same |
| Trajectory scorer | f = −λ1 Φ(f_dis) + λ2 Φ(f_pg), Φ = min–max (Eq. 12) | same + λ3 · Φ(distance to the previously chosen path) | **Deviation**: λ3 is ours (commit / consistency); report λ3 = 0 and tuned |
| Shadow trajectory | goal masked; used if it "deviates significantly" from the main one | 16 shadow samples, threshold tuned on validation | Count and threshold not given in the paper |
| Ablation M3 | Table 2: M3 = M2 + trajectory scorer (the text says "builds upon M1", a typo by the table) | M3 = M2 + scorer + shadow | Follows the table |
| Training stages | perception first, then goal constructor; generator schedule not explicit | Stage A encoder + goal scorer, Stage B generator with A frozen, optional joint fine-tune | Our schedule |
| Goal selection | single best goal g* (argmax of δ̂_final) | **planned for L3**: best goal per route for the top-K routes (K = 2–3), M/K samples toward each, critics choose across all | **Extension** (not in tonight's run): one g* that lands between two modes, or next to an obstacle, commits every sample to it |
| Selection with critics | not in the paper | MPPI-style critics and softmax within the best homotopy cluster | **Extension** (team's idea) |
| Safety filter | not in the paper | drop candidates whose swept box touches hit/unknown cells; brake if none survive | **Extension**; results reported with it on and off |
| Executed-path horizon | — | the rollout is sampled at the candidate's own 16 timestamps (4 s); its speed command comes from a smoothed copy of the candidate, capped at 4.5 m/s, and the executed path is truncated at the smoothed candidate's arc length | Ours: a zigzag raw candidate implied much higher speeds than its net progress, so the executed path reached further than the candidate. Used for scoring, the shadow comparison and every ADE/FDE |
| Candidate feasibility | candidates scored as generated | every candidate rolled out through pure pursuit (2.5 m) + bicycle with the 10° limit before scoring; the rolled-out path is scored and returned; share of raw samples within κ_max logged (`kappa_ok_raw`) | **Deviation** (`models/rollout.py`): the paper's vehicle is not steering-limited like Juno; scoring raw samples would rank paths Juno cannot drive. Applies to M0–M3 (averaged trajectories are rolled out too), the scorer, the shadow comparison and, later, the critics |
| Goal-score evaluation | DAC/EP and PDMS | before ADE: share of multi-mode frames whose top-k goals cover every teacher mode (cover@5, cover@10) and whose distance score puts ≥ 10% mass near every mode | Ours (the multimodality question this demo is about) |
| Teacher | human driving logs | privileged corridor-lattice planner on the true scene | **Deviation**: student learns from our own planner; on clean input it can at best match it |

Docs note: the flow-matching notes are in `docs/` as
`Flow Matching_ A visual introduction _ Peter’s Notes.pdf` (the prompt calls it
`docs/flow_matching_intro.pdf`).

## Part C. Future work and queued items

### Future work (decided not to do now)

* **Track-edge margin of 0.10 m** in the oracle and planners. It would remove the seed 58/170-type
  cases (oracle paths 3–6 mm from the edge). Not done, so the current oracle and the L1 shards
  stay valid (decision 2026-11-24).

### Open item: Orin latency plan for the rollout (Can, 2026-12-05; no work now)

On the Mac the distance-waypoint rollout dominates planning time (DEVIATIONS "Mac thread setting and network device").
For the Orin, in this order:
1. Measure the current rollout on the Orin CPU, parallelised over the 128 candidates.
2. If too slow: batched CUDA with CUDA Graphs and no syncs inside the step loop; the critics move to the GPU only
   together with the rollout.
3. A fused kernel only if (2) misses about 50 ms.
4. Separate, results-changing option: a curvature-profile rollout (curvature clamped to kappa_max, integrated with running
   sums), compared against the pure-pursuit rollout before any use.

Always: the chosen path gets a final 0.12 m check on CPU in float64, and any GPU version is validated against the CPU
reference with the same-scan mode (`scripts/profile_latency.py --capture / --replay`).

### Queued for Phase L3

1. Fix the observed-lattice L0 goal stall (A6), then rerun observed-lattice only (L0–L4, which also
   picks up the edge-fill fix A6b) and update `reports/lidar_demo/l0/summary.md`. Remaining L4 stall
   pattern to look at: fitted circles jitter at 45% dropout, so kept plans keep failing the 0.25 m
   check and replans alternate between a path and a brake (seed 288 crawls for 15 s).
2. **Obstacle tracking for the observed planners**: track fitted obstacles over time in the odom
   frame (smoothed positions, short persistence through dropouts) instead of re-fitting every
   scan from scratch.
3. **Kept-plan validation at the 0.12 m acceptance margin with hysteresis** (not 0.25 m), so
   jittering fits do not invalidate a good plan every scan (the seed 288 crawl).
4. **Hold position instead of creeping** while no valid plan exists (no alternating brake/plan).
5. GoalFlow's safety filter uses the same tracked obstacles and the same hysteresis, so the race
   is fair.
6. Rerun observed corridor-lattice at L0–L4 after the edge-fill (A6b) and goal-stall (A6) fixes and
   **replace every pre-fix number** (summary, chart, README, DEVIATIONS).
7. **Per-route goal selection** (our extension; the paper uses only the single best goal):
   * Group the vocabulary goals by route: by the homotopy class of a short teacher-style path to each
     goal, or by which side of each obstacle the goal lies on.
   * Take the best-scoring goal in each of the top-K routes (K = 2–3), generate M/K samples toward each,
     roll them all out, and let the critics choose across all of them.
   * Compare against single-g* selection on the g* collision rate, success at L0–L4, door flips per run,
     and latency (one extra sample batch per extra route).
8. Same real-time budget for every planner (fixed per-replan time cap; when the cap is hit,
   keep the previous plan or brake).
9. Failed-search caching: after a replan fails, skip the full retry ladder until the observation
   changes materially (today a failing L4 replan can cost seconds).
10. Numba (or vectorised) lattice expansion and collision checks.
11. Try routes strictly in A* cost order, stopping at the first that validates (no route lookahead).
12. Lookahead sweep on the corridor-funnel baseline: 2.5 / 4 / 6 m.
13. **Safety filter on fitted/tracked obstacle circles.** The open-loop filter checks the raw hits channel.
    On 1,600 validation frames it flags the colliding candidates in 20 of the 21 frames that have one
    (95%; per candidate 1,686 of 1,814, 92.9%). All 128 missed candidates are one obstacle in one frame
    (val frame 22919, noise L1), clipped at the end of the horizon (first contact at 3.75 s): a bollard 11.8 m ahead fully occluded by a nearer
    bollard at the same bearing (no hit cell on it; nearest hit 1.79 m from the collision point). No miss
    was "seen but clipped on an unobserved side" (`reports/lidar_demo/l2_selection/safety_misses.json`).
    Occluded obstacles need memory: feed the filter the same fitted/tracked circles as the observed planner
    (`tracking.py`), so both planners use identical perception. Not implemented yet.
14. **Terminal feasibility for the observed lattice.** Accept a plan only if its end state admits a
    continuation, or extend plans through the next door. The 4 seeds still failing under the L3 config
    (108, 190, 203, 399) are dead-end states reached on a kept plan; for 190 and 399 the blocking door was
    observed from t = 0 at 22-35 m (`reports/lidar_demo/l0/a6/README.md`).
15. **Circle fit with flank-only hits.** `fit_circle_fixed_r` pushes the centre by r along the sensor ray,
    which assumes front-face hits. When a cluster's front face is below the lowest beam or in the blind zone,
    use a two-point geometric solution or keep the tracked centre (the 287 / 451 cone grazes, 0.30-0.33 m
    offset). Config (a) stays as it is.
16. **MPPI refinement around the chosen GoalFlow sample.** In tight gaps GoalFlow's best candidate clears the
    true obstacles by ~0.01 m (seed 17), so the safety filter brakes; a local MPPI refinement of the chosen sample
    could add margin. Not implemented.
17. **Stall diagnosis and a "second chance" before braking (queued 2026-11-25, not run).** For the 6 goalflow_l3
    smoke-test stalls (L0: 4, 36; L4: 1, 18, 28, 32), at the stalled scans: is baseline (a)'s route (homotopy
    signature of its driven path vs the true obstacles) among the routes of GoalFlow's 3 NMS goals, and what is the
    best true clearance per goal? If another route was available but not sampled, try a "second chance" before
    braking: resample once with K = 6 goals, excluding goals whose candidates were all flagged; brake only if that
    also yields no safe candidate. Order vs item 16 (MPPI refinement): run this diagnosis first (replays only); if
    (a)'s route is mostly missing from the 3 goals, try the second chance first (one extra model call on ~3% of
    replans, targets route choice, e.g. seed 28); if it is mostly present but its candidates clear by only a few cm,
    MPPI refinement first (targets precision in tight gaps, e.g. seed 17).
18. **Candidate margin against the fitted circles (queued 2026-11-26, rules to be pre-registered before running):**
    (1) the gradient refinement (step C variant b) run against the fitted obstacle circles instead of raw hits;
    (2) a clearance critic: among candidates passing the 0.12 m circle filter, prefer larger clearance to the circles
    (soft, saturating toward 0.25 m), weight fixed in advance. MPPI refinement (item 16) only if both fail. Then
    steps 5 (latency profile), 6 (brake-rate column in the selection table) and 7 (tracker birth rule).
    **Plan (decided 2026-11-25):** this diagnosis first, before the full run. If it points to the second chance or
    to MPPI, implement that one and rerun the same 80-episode smoke test (seeds 0-39, L0 and L4) under a rule fixed
    here before the run: fewest stalls + collisions on feasible scenes, ties to fewer collisions; goalflow_l3 is kept
    unless the new variant wins. The full run then uses the winner, on Can's go.

### L2 findings on validation (2026-11-25)

**Goal scorer: not a single-route predictor** (`reports/lidar_demo/l2_selection/goal_scorer_val.json`,
full validation split, 66,063 frames; replaces the earlier "scorer keeps one mode" and "vocabulary range"
diagnoses). The vocabulary covers every teacher route (nearest goal median 0.015–0.02 m, p95 <= 0.07 m, 0%
beyond 0.5 m); the y in [-3.56, 3.58] m in the training log is the trajectory normaliser, not the
vocabulary (y in [-6.56, 6.57] m). The driven route ranks first; with 1.5 m suppression the other route is
the 2nd distinct pick in 76% (all routes) / 61% (endpoint-distinct) and within 5 in 96.5% / 94%. Suppressed
cover@2/3/5 = 0.71/0.84/0.96 (all) and 0.57/0.75/0.94 (distinct), against plain cover@5 0.35/0.02: plain
top-k on the dense vocabulary is used up by neighbours of the best goal. The l_dis plateau (5.83) is mostly
the entropy floor (mixture gap 0.29 nats; non-driven routes 1.26). The sample collapse in the renders comes
from conditioning all samples on one g*. Hence per-route / multi-goal selection (Part C item 7) is the lever,
not the vocabulary.

**Safety-filter slack: pre-set rule changed on validation.** `scripts/calibrate_safety.py` (1,600
validation frames) pre-set the rule "largest slack with driven-route false alarms <= 1%", which picks
0.05 m. The rule ignored recall, and recall turned out flat: 92.9% (1,686 of 1,814 truly colliding M3
candidates) at slack 0, 0.05 and 0.1 m. False alarms rise with slack: driven routes 0.25% / 0.88% / 2.3%,
all teacher routes 0.84% / 1.56% / 3.06%, collision-free candidates 1.06% / 2.36% / 3.85%. Slack 0 dominates
on every rate, so the filter uses cell_slack = 0 (changed after seeing these numbers, for that reason).



### L2 selection decisions (2026-11-25; `reports/lidar_demo/l2_selection/REPORT.md`)

* **GoalFlow configuration for L3: NMS-K3 goals + safety filter, shadow path off, 1 Euler step, M = 128.**
  All 11,331 validation frames, open loop: collisions M3 0.79% -> NMS-K3 + safety 0.59% (paired 41 vs 18
  frames, exact McNemar p = 0.004); main path only 0.36% (vs M3's main path 0.66%: 37 vs 3, p = 2e-8).
  M3 + safety = M3 (collapsed samples leave no safe alternative). The shadow switch fires in 305 frames (near
  g*), collides there in 23 frames vs 8 for the main path, and bypasses the safety filter, so it is off.
* **Route-based goal selection (item 7): parked.** Route goals from single-scan observed corridors displace
  g* (g* collision 2.8% vs 0.2% for NMS-K). Likely cause: corridors of reconverging routes share the region
  past the obstacles, so few goals are exclusive to one route; about half the slots fell back to the best goal
  anywhere in the corridor, replacing the scorer's best goal with a worse one.
* **Euler steps: keep n = 1.** Raw samples within kappa_max: 63% / 91% / 95% for n = 1 / 2 / 4 (1.1x: 72% /
  94% / 97%); Mac throughput (batch 32, MPS) 22.7 / 38.6 / 71.0 ms per frame. Executed paths are drivable for
  every n (rollout before scoring); ADE and collisions do not change.
* **Honest gap:** the observed corridor planner (cold, single scan) collides in 0.07% of frames (braking in
  3.8%) against 0.36-0.59% for GoalFlow, so "collisions <= either baseline" is not met open loop. GoalFlow
  beats regression (3.17%). The closed-loop L3 comparison, with identical tracked perception for both, decides.

### Pre-registered L3 comparison baseline (2026-11-25)

GoalFlow (L3 configuration) is compared, at each noise level, against the **best classical observed config at
that level**: currently (a) pre-L3 + stub fix at L2-L4 and (b) stub fix + L3 at L0-L1
(`reports/lidar_demo/l0_rerun/REPORT.md`). Config (c), (b) without edge memory, is reported alongside as the
same-information baseline (single-scan edges like GoalFlow's BEV, with tracked obstacles). If the stall
ablation changes which config is best at a level, the best config is re-picked on these validation scenes
before any GoalFlow closed-loop result exists, and recorded here.
**Re-pick after the drift change (2026-11-26):** with distance-proportional drift the best classical config is (b) at
L0 (unchanged; no drift) and **(a) at L1-L4** (L1: (a) 97.9% vs (b) 97.1%, a 4-scene margin; previously (b) 97.3% vs
(a) 97.1%). Chosen from the baseline rerun alone (`reports/lidar_demo/l0_rerun_distdrift/REPORT.md`); the only
GoalFlow closed-loop results so far are 40-seed smoke tests used for variant selection, not for this choice.

### L3 observed additions: findings and frozen baselines (2026-11-25)

`reports/lidar_demo/l0_rerun/REPORT.md`, `reports/lidar_demo/l0_rerun/ablation_L4/`. The L3 set (tracking, edge
memory, kept-plan hysteresis + fallback, hold, failed-search cache) helps at L0-L1 (zero collisions) but stalls
at L3-L4. Stall ablation of (b) at L4 (success / collision / exit / stalled %, seeds 0-499):

| L4 | Success | Collision | Exit | Stalled |
|---|---|---|---|---|
| (a) pre-L3 + stub fix | 93.7 | 2.3 | 0.4 | 3.6 |
| (b) stub fix + L3 | 74.8 | 1.9 | 0.8 | 22.4 |
| (b) without failed-search cache | 74.8 | 1.9 | 0.8 | 22.4 (identical in all 500: the cache never fires at L4) |
| (b) without hold | 86.8 | 3.8 | 0.8 | 8.6 |
| (b) without hysteresis + fallback | 77.8 | 0.8 | 0.4 | 21.0 |

* The cache hypothesis is falsified: under L4 noise the tracked positions change every scan, so its "tracks
  unchanged" condition never holds (0 hits; it fires at L0-L3: 477 / 76 / 36 / 7 hits, mostly in no-route
  scenes, without changing outcomes). Kept for now; decided with the real-time budget after the Orin
  measurement.
* Hold is a filter, not a bug: in (b) a stalled episode spends 40 braked scans, 11 with a plan found but
  held, 29 with no plan. Without hold, stalls drop (22.4 -> 8.6%) but collisions double (1.9 -> 3.8%): it
  rejects flickering bad plans.
* "No route (A*)" stalls at L4 (perception check, `perception_noroute_*.json`): at the failing scans the planner
  holds ~21 tracked obstacles in view against ~11 true ones: ~5.2 phantoms per scan (no true obstacle within
  0.6 m; in 99% of failing scans, close to the L4 clutter rate of 5 per scan) and, by difference, ~4.9 extra
  tracks within 0.6 m of true obstacles (likely duplicate tracks of displaced fits); 0.2 true obstacles missed;
  matched centre error 0.15 m. Not fixed yet.
* **Stop rule applied:** no L3 variant beats (a) at L3-L4, so the L3-level rerun is skipped and the comparison
  baselines are frozen as pre-registered: (a) at L2-L4, (b) at L0-L1, (c) reported as the same-information
  baseline. Next: the closed-loop GoalFlow planner.

### Closed-loop GoalFlow: hit memory in the safety filter (2026-11-25)

GoalFlow's safety filter checks candidates against the current scan's observed hits plus remembered hits: a map
of 0.2 m cells in the odom frame (believed, noisy, drifting pose; never the true pose), a cell used once hit in
>= 2 scans and while it is ahead of the rear bumper and within 4 m of the car (position-based, no time limit).
First version (1.5 s time window) replaced after the smoke test: the cone collisions came 2.05-2.15 s after the
cone vanished below the lowest beam, with the car crawling (1.1-1.2 m travelled); remembered single-scan clutter
blocked candidates at L4. A cone-only memory was rejected: it would let a learned camera label gate which
obstacles the filter keeps (team rule), drop ~1 in 5 cones at L4 (label flips), and forget bollards beside the
car. Seed 17's L0 stall is mostly correct braking: the best candidate cleared the true obstacles by a median
0.010 m, and only ~0.9 of 128 per stalled scan by more than 0.12 m (candidate quality in tight gaps).

Position-based memory without a time limit removed all collisions but stalled 18 of 39 feasible L4 scenes
(seeds 0-39). Replay of L4 stall seeds 1, 4, 9: the blocking remembered cells lie where the current scan cannot
see (~6 per stalled scan vs 0.1-0.6 visible), and most are not on real obstacles (median 0.51 / 0.14 / 0.96 m from
the nearest true surface): cells stored 10-20 m ahead are displaced by accumulated heading drift when mapped back.

**Pre-set rule (2026-11-25, before the smoke test):** two memory variants run the same 80-episode smoke test
(seeds 0-39, L0 and L4): (i) visibility gate (remembered cells used only where the current scan cannot see), and
(ii) near-observation memory (only hits observed within 4 m of the sensor are remembered; position-based
retention and the 2-scan rule in both). The full run uses the variant with the fewest collisions + stalls over
those 80 episodes (feasible scenes; ties: fewer collisions).
**Result:** near-observation memory: L0 37 / 0 / 2 / 0, L4 35 / 0 / 4 / 0 (success / collision / stalled / exit,
feasible scenes), 6 collisions + stalls, "no safe candidate" brakes 3.0% of replans; visibility gate: L0
38 / 0 / 1 / 0, L4 19 / 0 / 20 / 0, 21 collisions + stalls, 7.6%. **The full run uses the near-observation memory**
(`eval_corridor.py --planners goalflow_l3`, the default; the losing variant is `goalflow_l3_visgate`). The BEV input stays single-scan, as trained. Reason: a 0.40 m cone falls below the lowest
beam within ~2.03 m of the sensor, so a single scan loses it exactly when the car reaches it (the closed-loop
smoke test's only collisions were such cones), while the corridor baseline (a) has implicit memory through its
kept plan. If no candidate survives the filter, the planner brakes.

### Closed-loop GoalFlow: critics off, and the tight-gap precision rule (2026-11-26)

**Critics off.** GoalFlow's trajectory score uses only the distance to the candidate's goal, progress and the goal's
own score (NMS-K); the lambda3 consistency term (distance to the previous chosen path), a smoothness critic and a
track-edge critic are off. Reasons: lambda3 = 0 was the validated configuration (open loop has no previous path to
tune it on); every candidate is already a rolled-out, curvature-feasible executed path, so smoothness is largely
enforced by the rollout; track exits stayed at 0 in the smoke tests, so no edge critic was needed yet. Check in the
full run: door flips per run for every planner, with the baselines' definition (the chosen path's side signature
changing between consecutive replans). If GoalFlow flips more than the baseline, lambda3 is turned on and the run
repeated.

**Tight-gap precision, pre-set rule (before any run).** Variants, cheapest first, each on top of the step-2 filter
(exact box-to-point, 0.12 m): (a) goal jitter: per NMS goal also goals shifted +-0.3 m sideways, M = 128 in total
(3 goals x 3 offsets, ~14 samples each); (b) a few gradient steps on the chosen candidates' waypoints away from the
hit points (exact distances), then re-rollout. Both run the same 80-episode smoke test (seeds 0-39, L0 and L4). The
winner is the one with the fewest stalls + collisions on feasible scenes, ties to fewer collisions; if neither beats
the step-2 variant, the step-2 variant is kept. MPPI refinement (Part C item 16) only if both fail.
**Amendment (2026-11-26, before running), split by noise model:** the L0 half of that smoke test (seeds 0-39) runs
now, since L0 has no odometry drift; the L4 half waits for the distance-proportional drift. Variant names:
`goalflow_l3_exact_jitter` (a; +-0.3 m) and `goalflow_l3_exact_refine` (b; 8 gradient steps, only when no candidate
is safe). Reference: `goalflow_l3_exact`. The rule is applied once both halves exist; the L0 half alone is
reported, not used to choose.
**Final choice rule (2026-11-26, before the L4 half):** candidates `goalflow_l3_exact`, `goalflow_l3_exact_jitter`,
`goalflow_l3_exact_refine`. Score = stalls + collisions on feasible scenes over seeds 0-39 at L0 and L4 (80
episodes), L4 run with the distance-proportional drift; the L0 halves already run are reused (no drift at L0, so
identical under either drift model). Lowest score wins; ties go to fewer collisions; a remaining tie keeps
`goalflow_l3_exact`. The winner is the GoalFlow variant for the full run.
**Result:** exact L0 37/0/2/0, L4 27/0/12/0 (score 14); jitter 38/0/1/0, 23/0/16/0 (17); refine 36/0/3/0, 28/0/11/0
(14) (success / collision / stalled / exit, feasible scenes). Exact and refine tie at 14 with 0 collisions each, so
the rule keeps **`goalflow_l3_exact`** for the full run. Note: at L4 its stalls rose from 8 (time-based drift) to 12
with the distance-proportional drift; the drift fix did not remove the L4 stalls.

**Halo diagnosis and `goalflow_l3_circles` (pre-registered 2026-11-26, before running).** Replays of 5 of the 12 L4
stalls (1, 13, 21, 29, 35; `reports/lidar_demo/l3_goalflow/diagnose_halo.json`): the points that block truly clear
candidates lie a median 0.17-0.36 m outside the true obstacle surface (on the free/gap side), are 65-100%
remembered, come from 23-80 scans per obstacle, and sit in the outer part of the scatter (above the obstacle's own
median protrusion, but only 5-39% in its outermost decile). L4 range noise scatters raw hits and the memory keeps their
union, so each obstacle grows a ~0.3 m halo that closes tight gaps; the corridor baseline fits circles, which
averages the noise. **Variant:** the safety filter checks the exact 0.12 m clearance (Juno's box to the circle
surface) against obstacle circles fitted per scan by the same `cluster_obstacles` code as baseline (a), plus a
near-field memory of circles: circles observed within 4 m of the sensor update it (centre averaged over sightings,
associated within 0.6 m, in the believed odom frame), kept until behind the rear bumper or > 4 m away; position
only, no time limit. **Rule:** 80-episode smoke test (seeds 0-39, L0 and L4; L4 with the distance-proportional
drift; L0 is rerun because the filter changes L0 too), score = stalls + collisions on feasible scenes, compared with
`goalflow_l3_exact` (score 14); lower wins, ties to fewer collisions, otherwise `goalflow_l3_exact` is kept. Full run
only after that, on Can's go.
**Result:** circles L0 36/0/3/0, L4 31/0/8/0 (score 11, 0 collisions; brake 2.9% / 7.5%, 215 ms per replan) vs exact
14 -> the rule picks **`goalflow_l3_circles`**. L4 still trails (a) on these seeds (37/1/1/0). Phantom check on the 8
L4 stalls (`diagnose_phantom_circles.json`): 30-65% of the filter's circles are phantoms (no true obstacle within
0.5 m), but none of the circles blocking truly clear candidates is a phantom; every blocker is a real obstacle's
fitted circle, slightly off the true disc, against candidates that clear the truth by only a little. A 2-sighting
rule would not remove these stalls; the remaining lever is candidate margin.

### Odometry drift proportional to distance driven (decided 2026-11-26, before any rerun)

**Change.** The closed-loop noise model's odometry drift was a time-based random walk: every replan (10 Hz) added
N(0, drift_xy) to x and y and N(0, drift_yaw) to the heading, whatever the car did. It now scales with the distance
driven since the previous replan: each increment is multiplied by sqrt(ds / 0.30 m), so the variance grows in
proportion to distance. **Calibration:** 0.30 m is one replan at 3 m/s, so at cruising speed the drift per scan
equals the old value and each noise level keeps its meaning; only slow and stopped driving change (a stopped car
no longer drifts). Same random draws as before (the streams stay aligned); only their scale changes.
**Reason.** With the time-based walk a car crawling at 0.5 m/s accrued ~6x more drift per metre than at 3 m/s, and a
stopped car kept drifting; real wheel odometry error grows with distance. The GoalFlow filter memory exposed it:
80-100% of the remembered points blocking truly clear candidates at the L4 stalls had drifted while moving slowly,
and at seed 1 drifted points (median 0.28 m off the true surface) let a path through a remembered cone
(`reports/lidar_demo/l3_goalflow/diagnose_drift_exposure.json`). A zero-velocity update was rejected: it would
remove at most ~15-20% of that drift.
**Scope.** Applies to every planner (corridor baselines and GoalFlow). The baselines (a)-(d) are rerun at L1-L4
(L0 has no drift); the old L1-L4 tables stay, labelled "time-based drift". Training data is **not** regenerated:
drift affects only map-derived inputs there (the goal line and the track-relative ego status), and the shards
used the time-based model. `run_episode(drift_per_distance=False)` reproduces the old model (the 50e9ad9 planner
regression test uses it).
**Real-car lesson.** The filter memory is only as good as the odometry: on Juno it needs wheel odometry + IMU in the
EKF (the ZED visual odometry read 10-60% low).

### Run hygiene

Run hygiene (house rules, 2026-11-26): (1) stopping a chain stops its whole process group (`kill -- -<PGID>`,
or `pkill -f` on eval_corridor for that output folder), then `ps` confirms no eval_corridor / worker processes remain
before anything is relaunched (killing a bash chain script leaves its running child evaluation alive; on 2026-11-26
config (a) briefly ran twice into one folder because of this); (2) never two runs writing to the same output folder:
`scripts/eval_corridor.py` holds `RUNNING.lock` in its output folder and refuses to start if a live process holds it;
(3) more load on request still keeps >= 5% CPU idle, about 7 CPU-bound workers in total on the 8-core Mac.

### EMX sensor level (2026-11-27)

**Sensor facts (RoboSense EMX user guide, Table 1 "EMX Specifications", p. 8; generationrobots.com copy):** range
1.5-200 m (200 m @ 10% NIST), blind zone <= 1.5 m; horizontal FOV 120 deg (-60 to +60), resolution 0.08 deg; vertical
FOV 20 deg (-12 to +8), resolution 0.1 deg (192 lines); accuracy +-5 cm @ 1 sigma (typical); frame rate 10 Hz;
2,880,000 pts/s. These match `LidarConfig` (blind zone 1.5 m, 120 deg, -12/+8 deg, 10 Hz), so L0-L4 are unchanged.
A reseller's 140 deg horizontal FOV contradicts the manufacturer's guide; 120 deg is used. The guide gives 0.1 deg
vertical resolution but no per-beam table: uniform spacing is assumed (the simulator models the vertical span as
continuous, which 0.1 deg spacing approximates).

**Preset `EMX`** (added alongside L0-L4, never replacing them; `NOISE_LEVELS["EMX"]`, not in `LADDER`):

| Parameter | EMX value | Source |
|---|---|---|
| range noise (1 sigma) | 0.05 m | spec (accuracy +-5 cm @ 1 sigma) |
| horizontal ray step | 0.08 deg (1,501 rays over 120 deg) | spec (horizontal resolution) |
| vertical span | continuous, -12 to +8 deg | spec (0.1 deg over 20 deg) |
| frame rate | 10 Hz | spec; Juno's planning rate |
| bearing jitter | 0.05 deg | **assumption** (L1 value) |
| point dropout | 5% | **assumption** (L1) |
| clutter | 0.5 clusters / scan | **assumption** (L1) |
| edge noise / edge dropouts | 0.10 m / 0.3 per side per scan | **assumption** (L1) |
| class flips | 5% | **assumption** (L1) |
| odometry drift | 0.005 m, 0.05 deg per 0.30 m driven | **assumption** (L1; distance-proportional model) |

Unit check (2D simulator, one return per horizontal ray per obstacle; not comparable to the 3D 2.88 M pts/s): hits per
bollard EMX vs L2 at 3 / 10 / 20 m from the sensor: 104 vs 40 / 32 vs 15 / 18 vs 11 (mean of 20 scans); per scan on
scene 3: 238 vs 87 points, simulation 0.7 vs 0.5 ms, rasterisation 4.7 vs 2.5 ms. `observation_from_shard` now
derives the ray geometry from the stored scan length, so 0.08 deg shards rebuild correctly (0.2 deg shards
unchanged).

**Pre-registered (2026-11-27, before any EMX result):** EMX is the realistic headline level of the final comparison;
L0-L4 remain robustness and stress levels (L4 in particular is far noisier and sparser than the real sensor). The
per-level baseline rule (best classical config per level, chosen from the baseline run alone) applies to EMX too.
GoalFlow runs at EMX only after the baselines at EMX and the open-loop distribution-shift check
(`scripts/emx_shift_check.py`: GoalFlow was trained on 0.2 deg rays; same validation scenes, seeds 250000+, at EMX vs L2;
a clear drop is a sim-to-real warning and puts retraining with EMX-level data in the queue).

**How to read "EMX ~ L1-L2":** every noise component is on in the EMX preset. Range noise is the spec's 0.05 m (= L2;
L1 0.03); the beam pattern is finer than every ladder level (0.08 deg horizontal vs 0.2, i.e. 2.5x the hits per
obstacle); all other artefacts (bearing jitter 0.05 deg, dropout 5%, clutter 0.5 clusters/scan, edge noise 0.10 m with
0.3 dropouts per side, class flips 5%, drift 0.005 m / 0.05 deg) sit at L1, lighter than L2 (0.10 deg, 15%, 1.5, 0.15 m /
0.6, 8%, 0.010 m / 0.10 deg). So EMX = L2 range noise + L1 artefacts + a denser beam pattern; the blind zone (1.5 m),
lowest-beam cut-off, 120 deg FOV, 40 m sim range and 25 m edge range are the same as at every level. None is off, so
the "EMX + L2 artefacts" shift-check variant is not triggered; the L1 artefact values remain assumptions.

**Beams-only comparison (Can's question "EMX vs our L4"; queued 2026-11-27):** because EMX mixes the denser beam pattern
with lighter (assumed L1) artefacts, two levels separate the two: `emx_L2art` / `emx_L4art` = EMX beam pattern (0.08 deg)
and range noise (0.05 m) with the L2 / L4 artefacts. Baselines (a) and (c), seeds 0-499, vs the existing L2 and L4
baselines (`scripts/run_emx_art.sh`, after the lambda3 spread replay, before the per-change runs; output
`reports/lidar_demo/emx_art/`). Hits per obstacle (`scripts/hits_per_obstacle.py`, 60 scenes x 3 poses, mean returns
within r + 0.15 m, occluded = 0; bollard at 2-5 / 8-12 / 18-22 m; cone likewise): L2 29.6 / 10.4 / 5.0 and 30.8 / 12.0 /
5.3; L4 17.8 / 6.2 / 2.7 and 19.1 / 7.1 / 3.2; EMX 82.8 / 29.0 / 13.9 and 86.3 / 33.1 / 15.1; emx_L2art 74.9 / 26.0 /
12.6 and 76.2 / 29.6 / 13.5; emx_L4art 49.2 / 16.9 / 7.8 and 47.6 / 19.4 / 8.1.

**Beams-only result (2026-11-27; `reports/lidar_demo/emx_art/README.md`):** with the same artefacts the denser beam
pattern does not help the classical baselines ((a): L2 98.7 vs emx_L2art 96.9, L4 93.1 vs emx_L4art 91.6; (c): 95.0 vs
95.6, 78.0 vs 78.6). EMX scoring like L1-L2 comes from its assumed L1 artefacts, so the EMX headline depends on the
real dropout / clutter / edge-noise / class-flip rates (to be measured from Juno recordings).

**EMX baselines (2026-11-27, seeds 0-499; `reports/lidar_demo/emx_baselines/`):** success / collision / stalled % /
exits: (b) 97.7 / 0.0 / 1.9 / 2, (a) 98.7 / 0.0 / 1.0 / 1, (c) 97.9 / 0.0 / 1.9 / 1; **EMX baseline = (a)** by the
rule (reviewed). These use the **front-axle mount (1.60 m, 1.10 m, 7 deg) and constant 3 m/s**; the roof-mount and
`juno_bangbang` checks come later.

**EMX mounting (analytic; height 1.10 m, vertical FOV -12/+8 deg about the pitched axis, blind zone 1.5 m, Juno's body
front at 2.24 m from the rear axle, assuming symmetric 0.6375 m overhangs, still unmeasured):**

| mount_x [m] | pitch [deg] | lowest / highest beam [deg] | blind zone past bumper [m] | 0.40 m cone invisible within [m from sensor / past bumper] | lowest beam hits ground [m from sensor / past bumper] | 0.40 m cone hit up to | 1.10 m bollard hit up to |
|---|---|---|---|---|---|---|---|
| 1.60 (front axle) | 10 | -22 / -2 | +0.86 | 1.73 / +1.10 | 2.72 / +2.09 | 31.5 m | 31.5 m |
| 1.60 | 8 | -20 / +0 | +0.86 | 1.92 / +1.29 | 3.02 / +2.38 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.60 | 7 | -19 / +1 | +0.86 | 2.03 / +1.40 | 3.19 / +2.56 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.60 | 4 | -16 / +4 | +0.86 | 2.44 / +1.80 | 3.84 / +3.20 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.60 | 0 | -12 / +8 | +0.86 | 3.29 / +2.66 | 5.18 / +4.54 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.00 | 10 | -22 / -2 | +0.26 | 1.73 / +0.50 | 2.72 / +1.49 | 31.5 m | 31.5 m |
| 1.00 | 8 | -20 / +0 | +0.26 | 1.92 / +0.69 | 3.02 / +1.78 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.00 | 7 | -19 / +1 | +0.26 | 2.03 / +0.80 | 3.19 / +1.96 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.00 | 4 | -16 / +4 | +0.26 | 2.44 / +1.20 | 3.84 / +2.60 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 1.00 | 0 | -12 / +8 | +0.26 | 3.29 / +2.06 | 5.18 / +3.94 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 0.50 | 10 | -22 / -2 | -0.24 | 1.73 / -0.00 | 2.72 / +0.99 | 31.5 m | 31.5 m |
| 0.50 | 8 | -20 / +0 | -0.24 | 1.92 / +0.19 | 3.02 / +1.28 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 0.50 | 7 | -19 / +1 | -0.24 | 2.03 / +0.30 | 3.19 / +1.46 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 0.50 | 4 | -16 / +4 | -0.24 | 2.44 / +0.70 | 3.84 / +2.10 | beyond sim max range (40 m) | beyond sim max range (40 m) |
| 0.50 | 0 | -12 / +8 | -0.24 | 3.29 / +1.56 | 5.18 / +3.44 | beyond sim max range (40 m) | beyond sim max range (40 m) |

Far coverage (geometric; height 1.1 m): at pitch <= 8 deg the top beam is at or above the horizontal, so cones and
bollards are hit beyond the simulator's 40 m max range (real reach is limited by the EMX's rated range on
low-reflectivity targets, 200 m @ 10% NIST, and by beam density); above 8 deg every beam points down
and nothing standing on the ground is hit beyond where the top beam meets the ground (1.1 m / tan(pitch - 8 deg): 31.5
m at 10 deg). Every pitch below 8 deg leaves some beams above the horizontal (+1 / +4 / +8 deg at 7 / 4 / 0 deg pitch).
**Far range needed:** a gap must be seen ~10 m before the swerve at 3 m/s, plus planning, so ~15-20 m; geometrically
the steepest pitch that keeps 20 m is 11.1 deg (15 m: 12.2 deg), so 10 deg still meets it (31.5 m) while
cutting the cone blind range to 1.73 m from the sensor; this ignores reflectivity and beam density at range. Mounting the
sensor further back shrinks the blind region in front of the bumper, and more downward pitch shrinks the region where
low cones vanish. But both cost far range and upward coverage, and at 1.10 m height a rearward sensor may have its
near field hidden by Juno's own body (not modelled).

### Vehicle data and the roof LiDAR mount (2026-11-27)

**Juno data (Juno data sheet, internal spreadsheet, not committed; values recorded here):** overall height 1,165 mm,
ground clearance 100 mm, length 2,875 mm, width 1,165 mm, wheelbase 1,600 mm, track 1,000 mm, tyre radius 0.2792 m. The
sheet's 5.5 m turning radius is mechanical; the planners keep the 10 deg software steering limit (~9.1 m radius). From
a side photo: nose ~2.35 m ahead of the rear axle (front overhang ~0.75 m); the AD-SEM footprint says +2.445 m. The
simulator still assumes symmetric 0.6375 m overhangs (body front 2.2375 m) for every run so far.

**Roof mount.** The EMX will sit on the roof at the base of the ZED support, at the top edge of the windshield,
outside the glass (the ZED stays on top of the support): ~1.0-1.1 m ahead of the rear axle, optical centre ~1.20 m
(roof 1.165 m + half the housing). The LiDAR mount is one config entry, `LidarConfig` (mount_x from the rear axle,
height, pitch), with presets in `LIDAR_MOUNTS`: `front_axle` (1.60 m, 1.10 m, 7 deg; the default, every run so far)
and `roof` (1.05 m, 1.20 m, 7 deg; provisional until measured). Sim, raster and planners take the mount from it;
`eval_corridor.py --mount roof` selects it.

**Self-occlusion (placeholder geometry, assumptions until measured).** The windshield and hood are a polyline in the
sensor's vertical plane: roof edge 3.5 cm below the optical centre just ahead of it, windshield sloping 20 deg below
the horizontal (from the photo) over 0.6 m, a mid-hood point, the nose top at 0.55 m height at the body front
(`placeholder_body_profile`). Beams below its clearance angle hit the car; with a profile set, the simulator clips the
lowest beam there (`LidarConfig.body_clearance_rad`; the `roof` preset sets it, `front_axle` does not). Removing beams
that hit the car is a simulator simplification: the real EMX returns points on the glass and hood, so AD-SEM needs a
body crop box that drops them (car bring-up item, not simulation work). Roof preset:
clearance -22.9 deg, so the steepest usable pitch is ~10.9 deg (lowest beam = -12 deg - pitch). It depends on the
unmeasured windshield length: 0.4 / 0.6 / 0.9 / 1.2 m of glass give -24.3 / -22.9 / -21.9 / -21.5 deg, i.e. a steepest
pitch of 12.3 / 10.9 / 9.9 / 9.5 deg; a long 20 deg windshield tends to ~8 deg.

**Roof mounting table (analytic; blind zone 1.5 m; -12/+8 deg about the pitched axis; placeholder body profile):**

Summary (full table: `reports/lidar_demo/mounting/roof_table.csv`, 30 rows; mount_x 1.0 / 1.1 m, height 1.15 /
1.20 / 1.25 m, pitch 5-9 deg, body front 2.35 / 2.445 m): blind zone past the bumper 0.06-0.25 m; 0.40 m cone
invisible past the bumper 0.5-1.5 m (smaller with more pitch, larger with more height; ~1.0 m at 7 deg); with the
placeholder windshield no lowest beam hits the car in any row; cones and bollards are hit beyond the sim's 40 m max
range up to 8 deg pitch and up to 66-72 m at 9 deg (geometric); 12 vertical beams on a cone at 20 m.

Beams on a cone at 20 m: vertical count at 0.1 deg spacing (12 for every row; the 2D simulator models one row).
**Recommended pitch:** 7-8 deg. 8 deg is the steepest that keeps the top beam at the horizontal (far reach beyond the sim's 40 m, limited in reality by
the EMX's rated range on dark targets)
and still clears a 20 deg windshield of any length, but with no margin against an unmeasured steeper glass or mounting
tolerance; 7 deg leaves 1 deg. Final choice after the measurement and the simulated pitch check.

**All results so far use the front-axle mount (1.60 m, 1.10 m, 7 deg).** The final comparison uses the measured roof
mount: it moves the blind area and the cone-invisible zone in GoalFlow's input, so the front-axle numbers do not
transfer as they are. Before any retraining, a roof-mount shift check (current model, `roof` preset, validation seeds
250000+, same protocol as the EMX shift check, `scripts/emx_shift_check.py`); retrain only if it degrades. Queued after
the EMX shift check.

**Measurements needed (Can):** LiDAR optical-centre position (x from the rear axle) and height, and its pitch;
windshield top edge and base (x, height); nose top (x, height); front and rear overhang. At first power-on: check the
point cloud for a fixed cluster on the windshield or hood (self-hits).

**Queued after the full run:** pitch check in simulation: EMX preset, roof mount, pitch 5-9 deg; hits per cone and
bollard at 10-30 m, and whether `cluster_obstacles` returns a circle for each.

### After the full run: pre-registered changes (2026-11-27, before running; dev seeds only)

Full run reviewed: GoalFlow is the safest planner at every level and matches (c) on success at L3-L4 with fewer
collisions; the success gap is stalls. Changes, in this order (lambda3 and the edge critic go with the margin fixes, not
behind them), each tested alone on seeds 0-99 at L0, L2 and L4; **a change is accepted only if collisions do not
rise AND stalls drop (or success rises)** on those seeds and levels; the per-change numbers go in one small table; then
the accepted set combined on seeds 0-499 x L0-L4:
(a) filter false alarms (69 of 99 L4 stalls had a candidate truly clear by >= 0.12 m): circle radius capped at the class radius + an allowance instead of the fitted radius;
clusters enter the filter after 2 scans, except the near-field memory; the 0.12 m clearance is kept.
(b) lambda3 on (door flips at L0-L2 exceed the baseline: 0.30 / 0.25 / 0.27 vs 0.05 / 0.14 / 0.26, per the rule above).
(c) track-edge critic on (exits 11 / 10 at L0 / L1 vs 3 / 1; the smoke-test reason for leaving it off no longer holds).
(d) refinement against the fitted circles for the L0-L1 precision stalls (item 18).
Weights and allowances are fixed in this file before the first of these runs.

**Principles for the values (2026-11-27; derived from a stated principle, not from results; no sweeps on dev seeds;
values confirmed by Can before any per-change run):**
- lambda3: the consistency term is lambda3 * minmax(mean distance to the previous chosen path), so a full door flip (the
  farthest candidate) costs lambda3. lambda3 = the median, over all scans of the filter-on scanlog run (seeds 0-99, L0 /
  L2 / L4), of the pre-filter critic-score spread between the best and the 3rd-best goal group (`top3_goal_score_spread`
  in `scans.csv`; a deterministic rerun of that run with the spread logged, `scripts/run_spread_replay.sh`). A
  measurement of the existing score's scale, not a tuning result.
- edge critic: hinge on the distance d from Juno's box along the path to the observed track edge,
  1.0 * clamp((0.12 - d) / 0.12, 0, 1) (zero beyond the 0.12 m filter margin, 1 at contact), weighted like lambda1 = 1.0;
  one value, no sweep. Not min-max normalised (that would amplify differences when every candidate is clear).
- **Decisions (Can, 2026-11-27):** radius allowance dropped, class radii unchanged. **(a) = the 2-scan entry rule
  only:** a circle from the current scan enters the filter only if a circle was also seen within the association gate
  (0.6 m, odom frame) in the previous scan; near-field circles (observed within 4 m of the sensor, the circle memory's
  range) are exempt and enter at once (`entry_scans=2`). lambda3 and the edge critic confirmed as defined here.
  **(d) refinement against circles:** step C's settings (8 Adam steps, top 16, lr 0.03, hinge at 0.12 + 0.08 m) with
  the distance taken to the circle surface (the refinement previously ignored the radius column; fixed). **Acceptance**
  per change vs the full run's rows for the same seeds, pooled over L0 / L2 / L4 (300 episodes): collisions not above
  the reference AND stalls below it (or success above it); per-level numbers reported alongside. The per-change runs
  start once lambda3 is written here, unless lambda3 is outside 0.5-3 (then stop and report).
- **False-alarm diagnostic (replays, before the per-change runs; `scripts/diagnose_false_alarms.py`):** each full-run
  stall with a candidate truly clear by >= 0.12 m, the blocking circle classified as phantom / remembered near-field /
  class-flipped / real, with centre errors (single scan and 3-scan mean). If real obstacles with offset centres
  dominate, change (a2) = centre averaging (mean of the associated cluster centres over the last 3 scans, odom frame,
  gate 0.3 m) is pre-registered here and tested alone like the others; otherwise dropped.
  **Amended (Can, 2026-11-27), (a2) by the dominant category:** remembered near-field circles (which (a) exempts) ->
  (a2) = memory fix: a remembered circle's centre is replaced by the matching current observation when the obstacle is
  seen again (gate 0.3 m), and a remembered circle is dropped when the current scan's free channel covers its
  footprint; real obstacles with offset centres -> centre averaging as above; phantoms -> no (a2), (a) as is.
  (a2) is tested alone like the others.
- **lambda3 = 1.29** (written 2026-11-27 05:20, before any per-change run): median best-vs-3rd goal-group gap of the
  pre-filter critic score over 38,431 scans (seeds 0-99, L0 / L2 / L4; per level 1.30 / 1.29 / 1.28; interquartile
  1.06-1.43), from `model_or_system/scanlog_spread/scans.csv`, a deterministic rerun that reproduced all 300 episodes of
  the filter-on run (which itself reproduced the full run's 300 rows). Within 0.5-3, so the per-change runs start.
  Values for the per-change runs: (a) entry_scans = 2; (b) lambda3 = 1.29; (c) edge_w = 1.0, margin 0.12 m; (d) refine
  8 steps, top 16, lr 0.03.
- **False-alarm diagnostic result (2026-11-27 06:05; `reports/lidar_demo/l3_goalflow/false_alarms/SUMMARY.md`; 139
  episodes, all reproduced):** blocking circles at L2 / L3 / L4: remembered near-field 18 / 30 / 53, phantom 10 / 15 /
  31, real 1 / 3 / 5, class-flipped 0 / 0 / 1. Remembered circles dominate (103 of 170 over all levels; centre error
  median 0.08 / 0.14 / 0.23 m single vs 0.02 / 0.10 m for a 3-scan mean of current observations), so **(a2) = the
  memory fix** (not centre averaging). **Visibility guard added to the drop rule** (necessary, flagged to Can): the
  free channel clears cells along each ray regardless of obstacle height, so a near-field cone below the lowest beam
  looks "free"; a remembered circle is therefore dropped only where the lowest beam would hit an obstacle of its class
  (distance from the sensor >= (mount height - class height) / tan(lowest beam), outside the blind zone, fully inside
  the FOV, every ray across its angular span returning beyond it). Without the guard the rule would delete exactly the
  near-field cone memories the memory exists for. Replacement: the nearest current circle within 0.3 m (odom frame)
  replaces the remembered centre and radius. `mem_fix=True`, variant `goalflow_l3_circles_memfix`, tested alone on
  seeds 0-99 at L0 / L2 / L4 after the four (`scripts/run_memfix.sh`), same acceptance rule.
- **Per-change results (2026-11-27; `reports/lidar_demo/l3_goalflow/per_change/TABLE.md`, `scripts/per_change_table.py`):**
  pooled over seeds 0-99 x L0 / L2 / L4 vs the full run on the same seeds (success 89.2%, 1 collision, 29 stalls):
  (a) 89.2% / 1 / 27 accepted (flag: L4 success -2.1 points); (b) lambda3 88.5% / 0 / 31 not accepted (stalls rise);
  (c) edge critic 89.6% / 0 / 30 accepted (success +1 episode, exits 1 -> 0); (d) refinement 89.6% / 1 / 28 accepted.
  Every difference is 1-4 episodes of 300, i.e. within noise; the rule is applied as registered. (a2) first run:
  89.9% / 3 / 24, the 3 collisions at L0 caused by a bug in the visibility guard (distance to the circle centre instead
  of its near surface; the simulator decides visibility at the near surface, so near-field cones below the lowest beam
  were dropped; seed 4: cone dropped at 2.04 m centre / 1.79 m near surface vs the 2.03 m lowest-beam reach). Fixed to the
  near surface, as the registered rule intends (b2e61a7); seeds 4 / 17 / 37 then match the reference with no collision.
  (a2) rerun alone, same seeds and rule; both runs are reported. **(a2) rerun (09:34): 90.3% / 0 / 26 accepted, no
  flag** (L0 94.8 / 0 / 4, L2 92.7 / 0 / 6, L4 83.3 / 0 / 16). Accepted set: (a), (c), (d), (a2); (a) flagged (L4 -2.1
  points); the combined run (0-499 x L0-L4) waits for Can's decision on (a).
- **Decisions after the per-change runs (Can, 2026-11-27):**
  - **Combined config = (a2) memory fix + (c) edge critic** (+ (d) refinement only if its latency cost is small; see
    below: it is not, so (d) is out). (a) dropped: no pooled gain, the L4 flag, and (a2) covers the larger false-alarm
    source (103 remembered vs 56 phantom blocking circles). lambda3 stays off. Note: lambda3's acceptance should have
    measured door flips rather than stalls; its flips were mixed (L0 0.19 -> 0.08, L2 0.12 -> 0.21, L4 0.20 -> 0.15),
    so off stands.
  - **(d) latency, from the per-change runs' plan_times.csv** (5 workers sharing the GPU, same load for every run; ms per
    replan): all scans 245.5 (refine) vs 239.3-245.2 for (a2) / (a) / lambda3 (+~5 ms, +2%), p95 302.9 vs 288.0-295.0;
    **brake scans 337.2 vs 238.0-247.1 (+~95 ms, +40%), p95 399.4 vs 286.0-295.6.** Refinement runs exactly when no
    candidate is safe, so it delays the brake decision by ~95 ms on this machine (~0.2 m more stopping distance at
    2.22 m/s); judged noticeable, so (d) is out of the combined config (reversible if the Orin cost is small). Also
    noted: the edge critic costs ~+22 ms on every scan (262.6 vs ~240, +9%); kept (not conditional), to be revisited in
    the latency profile.
  - **All per-change differences are within noise** (1-4 of 300 episodes); the combined run on seeds 0-499 x L0-L4 is
    the real test. (c)'s test had only 1 exit in the reference, so it barely measured its purpose.
  - **Filter-off L2 / L4 check:** the identical totals (89.6 / 9.4 / 0) are a coincidence, not a duplicated row: the
    results file has 300 distinct (level, seed) rows, no L2 / L4 row pair is identical (outcome, replans, flips), and
    the colliding seeds differ (L2: 1, 4, 11, 23, 28, 36, 37, 58, 80; L4: 4, 11, 23, 28, 36, 58, 75, 78, 80).
  - **Recorded findings:** the safety is the system's (filter off: 8-9 collisions per 100 episodes; filter on 0 / 0 / 1);
    denser EMX beams alone do not help the classical planner; **EMX numbers stay unquoted until the artefact rates
    (dropout, clutter, edge noise, class flips) are measured from Juno recordings.**
  - Combined run prepared, not launched (`scripts/run_combined.sh`, planner `goalflow_l3_combined`); Can starts it.
  - **Edge critic vectorised (2026-11-27, before the combined run; definition unchanged):** `observed_min_distance`
    forward-fills the headings with cummax instead of a loop over steps, computes all candidates x steps x edge points in
    one batched operation, and first skips edge points outside the bounding box of every densified reference pose
    expanded by the box reach + 0.12 m (they cannot come within 0.12 m, where the critic is 0 anyway).
    Equivalence: (a) 260 logged scans (L0 / L2 / L4, 32,760 candidates, 514 with a non-zero critic): max |old - new| = 0
    and the same top-ranked candidate in 260 / 260 scans; (b) seeds 17 (L0), 4 (L2), 4 (L4) of the (c) per-change run
    rerun: every episode column identical (incl. triggers). Cost per replan, single worker, machine otherwise idle, 4
    episodes x 3 configs (534 replans each): no critic 142.7 ms, old critic 157.4 ms (+14.8), new 148.9 ms (+6.3).
- **Flag before the combined run:** an accepted change that lowers success by more than 2 points, or adds a collision,
  at any single level is flagged to Can before the combined run.
- radius allowance: the filter's circles already use the fixed class radius (bollard 0.225 m, cone 0.25 m; at most
  0.25 m under a class flip), not a fitted radius (`cluster_obstacles`, `fit_circle_fixed_r`), so a cap at class radius +
  allowance is a no-op. Part (a) therefore reduces to the 2-scan entry rule unless Can replaces the cap.

### Is GoalFlow's low collision rate the model or the system around it? (2026-11-27)

**Input check (code-traced, `sim/lidar.py`, `sim/raster.py`):** none of the 6 BEV channels uses privileged information.
hits = simulated LiDAR returns (noise, dropout, clutter, occlusion, blind zone, lowest-beam cut-off); free = per-ray
clearing from the same scan; unknown = cells no ray reached; drivable = observed noisy road-edge points within 25 m with
the nominal 12 m width fill (a constant); class = camera label per hit with flips; goal line = the map's goal line
through the believed (drifting) pose. The ego vector (speed, steer, yaw rate, heading and lateral offset relative to the
track) uses the believed pose too. The true scene, teacher routes and true edges appear only as training targets.

**Dev seeds are optimistic.** Seeds 0-499 drove design decisions (safety filter, memory, NMS goals, selection rules),
so every dev-seed result is optimistic. The unbiased number is the fresh test set (seeds 400000+), which stays untouched
until the final configuration is frozen.

**Queued behind the EMX baselines:** (1) filter-off ablation: goalflow_l3_circles with the safety filter off (memory on),
seeds 0-99 at L0 / L2 / L4, vs the full run on the same seeds; per level, the share of scans where the top-ranked
candidate was rejected by the filter and how many of those would truly have collided, from per-scan logging in both
runs (filter on and filter off; `scans.csv`), not a replay of the full run. (2) Scene overlap: for each dev scene 0-499, the nearest training scene (100000+) by obstacle
layout; report any near-copy.

### Juno's real speed control: `juno_bangbang` speed mode (2026-11-27)

**Real controller (from Can):** 6-8 km/h band (1.67-2.22 m/s), bang-bang on the ICE valve: open until 2.22 m/s, then
closed (coasting) until 1.67 m/s. The speed controller never brakes; the AD stack commands the real brake for stops (it
stopped at a stop sign at SEM). **All simulation results so far use a constant 3 m/s with 3 m/s^2 braking.**

**Config:** `ControllerConfig.speed_mode` = `"constant"` (default, every result so far; reproduces exactly, regression
test passes) or `"juno_bangbang"` (`JunoSpeedConfig`, `sim/vehicle.py: JunoSpeed`; `eval_corridor.py --speed-mode`).
Valve and brake commands pass through FIFO delays; the planner's brake command closes the valve and applies the brake;
in this mode the planner's speed command is ignored. **Placeholders (assumptions until measured):** valve-open accel
1.0 m/s^2, coast decel 0.1 m/s^2, valve delay 0.2 s; brake decel 3.0 m/s^2, brake delay 0.3 s. With the valve delay the
speed overshoots the band: steady state 1.645-2.445 m/s, mean 2.03 m/s (one episode: 17.5 s vs 12.0 s at 3 m/s).

**Stopping distance** (brake decision to standstill; delay at constant speed, then 3.0 m/s^2): from 2.22 m/s **1.49 m**;
1.71 m with one scan (0.1 s) of perception latency; from the 2.445 m/s overshoot 1.70 m (simulated) to 1.94 m (with the
scan latency). **Against the roof mount's cone-invisible zone** (0.40 m cone, `roof` preset: 0.93-1.02 m past the
bumper for a body front at 2.445 / 2.35 m): the stopping distance is longer, so a cone must be detected and acted on
while still >= ~1.7-1.9 m (+ 0.12 m margin) past the bumper. It is visible there; the margin is ~0.8 m. A cone first
seen inside that distance (out of occlusion) cannot be stopped for. **Safety checks** (filter rollouts and the brake
decision) are to assume 2.22 m/s plus the brake delay; the planners brake immediately when no checked path is safe, and
their checked paths reach well beyond 1.9 m, so the requirement is that an obstacle is flagged at that range; the
rollouts' path geometry is near speed-independent (pure pursuit + bicycle) and stays as trained.

**Stopping distance with the planner's own latency** (reaction = planner latency + 0.1 s scan + 0.3 s brake delay at
constant speed, then 3.0 m/s^2; placeholders):

| speed | planner latency | reaction | stopping distance | can't stop if first seen closer than (past the bumper, + 0.12 m margin) |
|---|---|---|---|---|
| 2.220 m/s | 241 ms (Mac, 5 workers) | 0.641 s | 2.24 m | 2.36 m |
| 2.220 m/s | 50 ms (Orin target) | 0.450 s | 1.82 m | 1.94 m |
| 2.445 m/s | 241 ms (Mac, 5 workers) | 0.641 s | 2.56 m | 2.68 m |
| 2.445 m/s | 50 ms (Orin target) | 0.450 s | 2.10 m | 2.22 m |

So with the roof mount, an obstacle first seen closer than ~1.8-2.1 m (Orin target) or ~2.2-2.6 m (current Mac latency)
past the bumper, e.g. appearing from behind another obstacle, cannot be stopped for (+0.12 m to keep the filter margin).
The 0.40 m cone's invisible zone (0.93-1.02 m past the bumper) lies inside that range; cones seen from farther away
are unaffected. 241 ms is the 5-worker shared-GPU number; the single-worker latency profile (step 5) replaces it.

**Queued after the margin-fix run:** GoalFlow (final accepted config) and the frozen baselines with `juno_bangbang`,
seeds 0-99 at L0 / L2 / L4, vs constant 3 m/s on the same seeds.

**Measurements needed (Can):** from the SEM stop-sign recording, if it exists: brake decel and command-to-braking delay
(otherwise a short logged brake test at 8 km/h); a coast-down from 8 km/h with the valve closed (coast decel);
valve-open accel in the 6-8 km/h band and the valve delay.

### (a)+filter: does GoalFlow's safety advantage transfer to the classical planner? (pre-registered 2026-11-27, before running)

**Config `observed_stubfix_filter`** (`gfsem/planners/safety_wrap.py`): baseline (a) unchanged, plus GoalFlow's safety
layer from `goalflow_l3_combined`: every scan the same circle set (this scan's `cluster_obstacles` circles, class radii)
and near-field circle memory with the memory fix (a2); the executed path is simulated (the closed loop's pure pursuit,
lookahead 2.5 m, and vehicle model from the current speed and steering, along (a)'s path, for GoalFlow's horizon of
12 m or the path's end) and checked with the exact 0.12 m box-to-circle filter; if it fails, the scan brakes. (a)'s own
planning, keep logic and checks are untouched. The filter's time is not in (a)'s plan_times (only (a)'s own planning).
**Run:** seeds 0-499 x L0-L4, 7 workers. **Report** per level success / collision / stall vs (a) and vs
`goalflow_l3_combined` (+ McNemar on success vs (a), paired by seed). **Reading, fixed in advance:** if (a)+filter's
collisions fall to GoalFlow's level without a larger stall increase than GoalFlow's, the safety advantage is the
filter's and transfers; if its stalls rise sharply, the filter's false alarms (remembered-circle drift) cost the
classical planner the same way; either way the result informs whether GoalFlow-specific work (item 7) is worth it.
No change to (a) or the filter is made on the basis of this run without Can.

### Combined run, chain results and decisions (2026-11-27 evening)

**Combined run** (`goalflow_l3_combined` = circles + (a2) memory fix + (c) edge critic; seeds 0-499 x L0-L4): success
93.3 / 91.6 / 89.1 / 87.8 / 80.5%, collisions 0.2 / 0.4 / 0.6 / 0.8 / 1.0% (15 vs 2 for `goalflow_l3_circles`; 13
"safety-filter miss, obstacle in hit memory"), stalls down at L2-L4, exits at L0 / L1 11 / 10 -> 4 / 2. **Decision
(Can): goalflow_l3_combined is not the final config.**

**Replay of the 13 filter-miss collisions** (`scripts/diagnose_combined_collisions.py`, all reproduced;
`reports/lidar_demo/l3_goalflow/combined_collisions/`, one render per cause): **9 re-anchored to an offset observation**
(the memory fix replaced the remembered centre with a current circle within 0.3 m that was farther from the truth;
remembered centre then 0.23-0.29 m off, the filter saw 0.13-0.24 m clearance, the truth was -0.10 to 0.00 m; also at
L0, so near-field partial clusters, not only range noise), **3 dropped by the free-ray rule** (L3 / L4), **1 drifted**;
none re-anchored to a different obstacle or a noise cluster. So the memory fix's replacement step is the main cause:
the running mean of sightings (old behaviour) is a better centre than the latest near-field observation.

**Recorded (Can):**
- **The per-change screening (300 episodes) cannot detect collision-rate changes around 0.5%; it only rules out large
  harm.** (A 0.5% rate means ~1.5 expected collisions in 300 episodes.)
- **(a)+filter beats goalflow_l3_combined on success and collisions at every level** ((a)+filter L0-L4: 94.8 / 0.0,
  96.2 / 0.0, 96.4 / 0.0, 95.2 / 0.0, 85.5 / 0.2 % success / collision; (a) alone at L4 93.1 / 2.3). So the safety
  advantage is the filter + memory, not the network. **The recommended planner for the car is the corridor-lattice
  planner + this safety layer.** GoalFlow continues as a research track for real data.

**juno_bangbang (item 5; seeds 0-99, L0 / L2 / L4; success % / collisions / stalls, vs constant 3 m/s on the same seeds):**
GoalFlow combined 47.9 / 12 / 38, 51.0 / 9 / 37, 38.5 / 14 / 45 (vs 95.8 / 0 / 4, 93.8 / 0 / 6, 84.4 / 1 / 14);
(b) 97.9 / 0 / 2, 96.9 / 0 / 3, 82.3 / 0 / 17; (a) 96.9 / 0 / 3, 99.0 / 0 / 1, 90.6 / 1 / 7; (c) 96.9 / 0 / 3, 99.0 / 0
/ 1, 79.2 / 0 / 20. The baselines are unaffected (or better); **GoalFlow collapses**: 35 of its 40 collisions are
"no safe candidate" (braking, but too late with the 0.3 s brake delay), stalls 120 (61 truly blocked). Untested
hypotheses: the model was trained at 3 m/s only (ego speed 1.6-2.4 m/s is out of distribution, and its rollouts use the
current speed), and its "no safe candidate" decisions come late, which the brake delay turns into contact. A separating
test (e.g. zero brake delay, or the speed input fixed at 3 m/s) needs Can's approval. Another point for the
corridor-lattice planner + safety layer on the car.

**Scene overlap (item 8):** no dev scene (0-499) is a near-copy of a training scene (15,000 scenes, 100000+); nearest
symmetric chamfer distance min 0.36 m, 5th percentile 0.81 m, median 1.35 m (sanity: a training scene finds itself at
0). The closest pairs have 6-9 obstacles about 0.4-0.5 m apart on average; no memorisation concern.

**Queue changes (Can):** item 7 drops "GoalFlow at EMX"; the EMX shift and roof-mount checks will be done for
(a)+filter (waiting for Can). Item 9 drops the tracker birth rule. **Planned, not approved:** after the replay, freeze
both final configs (GoalFlow and (a)+filter) and run each once on the fresh test seeds (400000+, all levels) for the
final numbers.

### FREEZE: final configs and the test-seed run (Can, 2026-11-27; frozen at commit f3f4a51)

**goalflow_final** = `goalflow_l3_circles` + track-edge critic (1.0 x clamp((0.12 - d) / 0.12, 0, 1), vectorised), no
memory fix, no lambda3, no 2-scan entry rule, no refinement (`eval_corridor.py` planner `goalflow_final`: circle filter,
0.12 m margin, near-field circle memory with the running mean, edge_w 1.0). **Evidence:** the combined run (memory fix
+ edge critic) had 15 collisions = 13 memory-fix filter misses (replay: 9 re-anchored to an offset observation, 3
dropped by the free-ray rule, 1 drifted) + 2, the same level as the circles run (2); the edge critic cut exits at L0 / L1
from 11 / 10 to 4 / 2.

**(a)+filter** (`observed_stubfix_filter`) frozen as pre-registered above (baseline (a) + the exact 0.12 m circle filter
on the simulated executed path + the near-field memory with the memory fix, as run on the dev seeds).

**Final run (approved):** fresh test seeds 400000-400499 (never used), L0-L4, one at a time: goalflow_final,
(a)+filter, (a), (b), (c) (`scripts/run_final_test.sh`, output `reports/lidar_demo/final_test/`), then
`FINAL_COMPARISON.md` (`scripts/build_final_comparison.py`): success / collision / stall / exits, brake rate, door flips,
correct brakes; McNemar per level: GoalFlow vs the opponent, vs (c), vs (a)+filter; (a)+filter vs (a) and (b). The
per-level opponent stays as frozen ((b) at L0, (a) at L1-L4; (c) alongside); nothing is re-picked on test results.
**No changes of any kind after seeing these numbers.** Note: (a)+filter keeps the memory fix as pre-registered and run
on the dev seeds, although GoalFlow's final config drops it.

### Follow-ups after the final run (approved 2026-11-28; pre-registered before any of these runs)

Nothing changes in the frozen configs or `FINAL_COMPARISON.md`. Code for these is added only after the final run has
finished (the final run's later configs import the same files). One run at a time, >= 5% CPU idle.

1. **Memory variant for the car: `observed_stubfix_filter_nofix`** = (a)+filter with the plain near-field circle memory
   (running mean of sightings; no re-anchoring, no free-ray drop), i.e. the same memory as `goalflow_final`. Run on dev
   seeds 0-499 x L0-L4, reported next to (a)+filter. **Rule:** port nofix to the car unless its collisions are higher
   than (a)+filter's (count, pooled over L0-L4 and at any level); success is secondary.
2. **Juno speed profile for the car candidate:** (a)+filter and nofix with `--speed-mode juno_bangbang`, seeds 0-99 at
   L0 / L2 / L4, vs constant 3 m/s on the same seeds; collisions split into "while braking" (the last planner command
   before contact was a brake) and not.
3. **GoalFlow juno_bangbang cause test** (lower priority), same seeds: (i) constant speed 2.0 m/s (planner speed command
   and spawn speed 2.0; is the speed out of the training range?), (ii) juno_bangbang with brake delay 0 (late brake +
   delay?). Report which removes the collisions (vs juno_bangbang and vs constant 3 m/s on the same seeds).
   *Note (before running):* the juno collapse was measured on `goalflow_l3_combined`; the cause test uses the frozen
   `goalflow_final`, so its own references (juno_bangbang and constant 3 m/s, same seeds) are run too. Constant 3 m/s
   references for (a)+filter and nofix come from their dev runs on the same seeds. "While braking" = column
   `brake_at_end` (the last planner command before the episode ended was a brake). Classical runs at 6 workers (the
   final run's 7 workers left ~0-5% CPU idle). Script `scripts/run_followups.sh`, output `reports/lidar_demo/followups/`.

### Follow-up results (2026-11-28 07:56; `reports/lidar_demo/followups/`)

**1. nofix memory variant (dev seeds 0-499 x L0-L4; success % / collisions / stalls):** (a)+filter 94.8 / 0 / 21,
96.2 / 0 / 17, 96.4 / 0 / 17, 95.2 / 0 / 23, 85.5 / 1 / 66 (pooled 93.6% / 1 / 144); nofix 94.8 / 0 / 21, 96.6 / 0 / 15,
95.8 / 0 / 20, 95.8 / 1 / 19, 85.3 / 1 / 67 (pooled 93.7% / 2 / 142). **By the pre-registered rule nofix is not ported:**
its collisions are higher pooled (2 vs 1) and at L3 (1 vs 0). The difference is one episode (within noise); the rule is
applied as registered, so the car candidate stays (a)+filter with the memory fix as frozen.

**2. juno_bangbang for the car candidate (seeds 0-99, L0 / L2 / L4):** (a)+filter juno 95.8 / 0 / 4, 97.9 / 0 / 2,
86.5 / 0 / 13 vs 3 m/s 95.8 / 0 / 2, 96.9 / 0 / 3, 83.3 / 0 / 15; nofix juno 95.8 / 0 / 4, 97.9 / 0 / 2, 86.5 / 0 / 13 vs
3 m/s 95.8 / 0 / 2, 95.8 / 0 / 4, 85.4 / 0 / 13. No collisions in either speed mode (none while braking); success equal
or slightly higher under Juno's speed control.

**3. GoalFlow juno cause test (goalflow_final, seeds 0-99; success % / collisions / stalls, all collisions "while
braking", cause "no safe candidate"):**

| level | 3 m/s | juno_bangbang | constant 2.0 m/s | juno, brake delay 0 |
|---|---|---|---|---|
| L0 | 95.8 / 0 / 4 | 49.0 / 9 / 40 | 55.2 / 0 / 43 | 52.1 / 0 / 46 |
| L2 | 92.7 / 0 / 7 | 54.2 / 10 / 34 | 53.1 / 0 / 45 | 44.8 / 0 / 53 |
| L4 | 80.2 / 0 / 19 | 38.5 / 10 / 49 | 31.2 / 1 / 65 | 32.3 / 1 / 64 |

**Two separate causes:** removing the brake delay removes the collisions (32 -> 1), so the collisions are late "no safe
candidate" brakes made worse by the 0.3 s delay; the constant 2.0 m/s run (instant braking) has the same low success
(31-55%) and high stalls without the delay, so the success collapse comes from driving below GoalFlow's training speed
(3 m/s; speed out of range). The classical planners are unaffected by either. GoalFlow would need training data at
Juno's 1.6-2.4 m/s before it could run with the real speed control.

### Juno-conditions track: sem_course, slow_not_stop, GoalFlow retraining (PRE-REGISTERED 2026-11-28, before any data or run)

Research track; (a)+filter stays the car planner. Frozen configs and all earlier results stay untouched. Phases, each
started only on Can's approval: 1 data generation (+ the code below and the new baselines), 2 training (Kaggle), 3
evaluation. Every value marked *estimate* is a parameter until confirmed.

**Amendment (consolidated prompt, 2026-11-28; supersedes the phase list above where they differ).** Phases, each
started only on Can's approval: 0 analysis + pre-registration (this section); 1 track export + loader + sem_course
scenes + slow_not_stop, with a regression check that existing configs reproduce their logged rows exactly and renders of
3 scenes on the real track (fixed rule: the first 3 feasible dev seeds at L0, recorded in the folder's RULE.txt); 2 new
classical baselines (C); 3 GoalFlow data generation (Mac); 4 training (Kaggle, Can runs the notebook); 5 GoalFlow
evaluation on dev seeds, then (after Can's go) the fresh test range once.
- **Real track (Silesia Ring).** Source to be exported from the team's Blender model (or the CARLA map's OpenDRIVE file
  if one exists): centreline and left / right edge polylines with edge type per segment (white line / curb / grass) and
  width along the track, committed as a versioned polyline file with its source noted (no proprietary model files).
  **Status at Phase 0: no Blender model or OpenDRIVE file is on this Mac;** the only track files found are recorded GNSS
  waypoints in the AD-SEM repo near 45.15 N, 8.35 E (not the Silesia Ring; driven paths without edges or widths; not
  used, not copied). Phase 1 needs the export from Can or a teammate; a Blender export script (`bpy`, centreline + edge
  curves to the polyline format) is written in Phase 1 for them to run. Until the track exists, the generic track stays
  the default (earlier results reproduce) and sem_course runs on the generic track are not started. The loader adds a
  polyline track (Frenet s, d along the centreline; width and edge type per station); the obstacle sector (25-30 m) and
  the stop line are placed on a straight-enough part of the ring (rule fixed when the polylines exist). Reported once
  loaded: width range, tightest curvature vs Juno's 9.1 m minimum radius, and whether any curve itself needs more than
  10 deg steering.
- **Seed ranges.** C and D(e) name dev seeds 0-499 for evaluation; under the sem_course preset these seed numbers
  generate new scenes (a scene is a function of preset and seed), so earlier generic-scene results are not reused. Train
  600000-614999, val 700000-701499, fresh test 500000-500499 (never used). (If Can prefers a separate dev range for the
  new scenes, 800000-800499 is reserved for it.)
- **Kaggle (E).** Phase 3 ends with `scripts/prepare_kaggle_upload.py` (copies the memmap dataset, scene index and the
  seed-0 checkpoint / vocabulary / norm into an upload folder outside git, with a manifest and checksums) and a private
  notebook `kaggle/train_juno.ipynb` (installs the repo at the training commit from the fork, runs `gfsem.train` with the
  settings above on cuda with AMP, resumes from the latest checkpoint in /kaggle/working, writes checkpoints and logs
  every 30 min). Stage A (<= 2 h) + B (<= 3 h) fit one 12 h session. Can uploads the datasets (private), runs the
  notebook and downloads the outputs into `runs/l2_juno_seed0/`. GPU type, versions and wall time recorded here.

**Amendment 2 (Can, 2026-11-28; source: Can, the two layouts are the options for the event; supersedes the course
length, width and dev-seed entries above):**
- **Two presets on the generic track: `sem_course_w12` and `sem_course_w14`.** Obstacle sector 25 m long (fixed;
  replaces 25-30 m) and 12 m or 14 m wide (the generic track's width). Pin count stays an estimate: 8-12, uniform per
  seed. Everything else as in A (pins only, radius 0.225 m, height 1.10 m; edge-marker cones; stop line with board and
  post; 3.5 m stop rule; 30 s stall limit). The real Silesia track stays a later item (not needed for these presets).
- **New classical baselines (C):** both presets, **dev seeds 800000-800499** x L0-L4 (this resolves the dev-seed
  question), reported side by side with the share of infeasible layouts and the door-width distribution per preset. The
  GoalFlow opponent is re-picked **per preset** from these runs alone, before any GoalFlow result.
- **GoalFlow data and training:** 50/50 mix of the two widths by seed (even seed -> w12, odd seed -> w14), train
  600000-614999, val 700000-701499.
- **GoalFlow evaluation (dev 800000-800499) and the final test (500000-500499):** both presets, reported separately.

**Phase 1 implementation and order (Can, 2026-11-28).** Cones confirmed: pins only as obstacles; orange cones only as
edge markers. Implemented (`src/gfsem/sim/sem.py`; existing code paths unchanged by default):
- Presets: `sem_scene_config` sets track width 12 / 14 m, sector 25 m, 8-12 pins, no obstacle cones; the generic
  track's width and curvature range (`track_width`, `kappa_max_track`, `p_straight`) are the parameters. Pins come from
  the existing generator (same seed -> same pin layout in both presets, so the presets are paired by seed); edge markers
  (centre 0.27 m outside the edge, 50% of scenes, 1-6), the stop line (0.4-0.6 of the sector) and the stop-sign post +
  board (6 links of 0.05 m) come from a separate random stream. The LiDAR sees them (`visible_hits` with bottom
  heights); collisions and the teacher use the pins only (contact with an edge object = track exit).
- `run_episode_sem`: standing start, Juno valve dynamics with modes nominal / slow / brake (`JunoPolicySpeed`), the
  slow_not_stop rules, the stop line from the map through the believed pose (target: front bumper 1.0 m before the line,
  hold 1.0 s; ok if the stop is 0-3.5 m before the line), the 30 s stationary limit (outcome "stalled"), 120 s limit.
  Emergency-brake circles: the planner's own filter circles ((a)+filter, GoalFlow), the true pins for the teacher, else
  this scan's `cluster_obstacles`. Metrics per episode: time_slow, dist_slow, emergency_brakes, braking_events,
  speed_changes, stop_reached, stop_ok, stop_pos, stalled, collision_mode (+ min_clearance, flips as before).
- Distance-based waypoints behind a flag: `RolloutConfig(mode="distance")` (drive at the current speed, 16 stations
  over 12 m), `DatasetConfig(waypoints="distance")` (driven and tracked futures resampled by arc length; frames need
  12 m of future), `gfsem.train --waypoints`, `GoalFlowPlanner(waypoints=...)`. Unit check: executed arc 12.0 m at 1.2 /
  2.0 / 2.4 m/s.
- Optional polyline track (`src/gfsem/sim/track_loader.py`): JSON / CSV of centreline, left / right widths and edge
  types (e.g. a teammate's CARLA export); same interface as the generic track; nothing waits on it.
- Regression: 7 episodes of frozen configs across the changed paths (corridor, (a)+filter, nofix, juno_bangbang, EMX,
  goalflow_final constant and juno) reproduce their logged rows exactly; 37 fast tests and the slow planner regression
  pass. Renders: `reports/lidar_demo/sem_course/renders/` (rule in RULE.txt: first 3 feasible seeds from 800000, L0).
- **Order swapped (Can):** 2 smoke check -> 3 GoalFlow data + memmap + Kaggle upload folder -> 4 Kaggle training while
  the Mac runs the full Phase 2 baselines -> 5 opponent per preset recorded before any GoalFlow evaluation.
- **Smoke check (pre-registered):** seeds 800000-800039 x L0 and L4, both presets, privileged teacher and (a)+filter with
  slow_not_stop (light braking). Reported: teacher success and collisions, infeasible share, door-width distribution,
  stop-line stops within 3.5 m, 30 s stalls, time at 4 km/h. **Stop instead of generating data** if the teacher fails on
  more than a few feasible scenes (more than 2 of the feasible ones per preset and level), or if the stop-line or stall
  logic misbehaves (a stop outside 0-3.5 m, a stall caused by the stop-line hold, or an episode that never resumes).

**Smoke check result (2026-11-28; `reports/lidar_demo/sem_course/smoke/`): pre-registered stop rule triggered, no data
generated.** Teacher: 38 / 38 feasible scenes succeed in both presets (the evaluation runs the privileged teacher at L0
only), no collisions, every stop 0-3.5 m before the line (median 1.14-1.16 m). Infeasible share 2 / 40 in both presets
(same pin layouts by seed). (a)+filter: w12 L0 38 / 38, L4 38 / 38; w14 L0 34 / 38 with 4 collisions, L4 38 / 38. Three
problems, all in the new code, none in the frozen configs:
1. **Edge-fill width (cause of the w14 collisions):** the observed planners (`scfg.track_width`) and GoalFlow's raster
   (`RasterConfig.track_width`) fill unseen edges with a nominal 12 m width; on the 14 m preset the filled edge lies 2 m
   inside the real one, so the planner sees a narrower track (w14 L0: 12.3 s per episode at 4 km/h vs 1.2 s on w12).
   Proposed fix: planners and the raster use the preset's width (known from the event layout); training data carry the
   width per frame (from the seed's preset).
2. **Creeping after an emergency stop (all 6 infeasible-scene episodes end in a collision instead of a 30 s stall):**
   the emergency check uses the stopping distance at the current speed and is skipped below 0.05 m/s, so a stopped car
   in "slow" mode accelerates again and closes in on the blockage scan by scan until the delayed brake is too late.
   Proposed fix: check over the stopping distance at max(current speed, 4 km/h), also when stopped, so a blocked path
   keeps the car stopped (then the 30 s limit ends the episode as a stall: a correct brake on infeasible scenes).
3. **Stop-line accounting (2 stops "outside 0-3.5 m", at -5.9 and -8.6 m):** any standstill in brake mode before the
   line was counted as the stop-line stop, including emergency stops. Proposed fix: count it only when the stop-line
   braking caused it; after an emergency stop the stop-line logic continues.
**Fixes applied (Can's go, 2026-11-28), first smoke run kept in `reports/lidar_demo/sem_course/smoke_v1/`:** (1) the
corridor planners get the preset's scene config and GoalFlow's raster the preset's width (`eval_corridor.py`); training
data carry the layout width per frame (`width` in the shards, used when rasterising in `SimFrames`); (2) the emergency
check runs over the stopping distance at max(current speed, 4 km/h), also when stopped (the stop-line braking still uses
the current speed); (3) a standstill counts as the stop-line stop only when the stop-line logic caused it; the logic
keeps running after an emergency stop. Braking events are split into speed-policy light braking
(`light_brake_events`), emergency brakes (`emergency_brakes`) and stop-line stops (`stopline_brakes`); `braking_events`
stays the total of actuator onsets. Regression after the fixes: the 7 frozen-config episodes reproduce their logged
rows exactly, 37 fast tests and the slow planner regression pass (the stored sensor position is rounded back from
float32 so shards rebuild the exact mount).
**Lessons for the AD-SEM port:** the track width is a per-event parameter (12 or 14 m here), not a constant, wherever an
unseen edge is filled; and the emergency check must stay active at standstill, over the distance the car needs at its
creep speed, or a stopped car closes in on a blockage scan by scan.

**Smoke rerun after the fixes (2026-11-28; `reports/lidar_demo/sem_course/smoke/`): passes the pre-registered rule.**
Teacher 38 / 38 feasible scenes in both presets (L0), no collisions; infeasible scenes end as 30 s stalls (correct
brakes), no longer collisions; every recorded stop 0-3.5 m before the line (the misses are infeasible scenes that stall
before reaching it); no stall caused by the stop-line hold, every episode resumed after its stop (stalls on feasible
scenes come after resuming: (a)'s own near-field failures in front of a pin row, then the emergency brake holds). Success /
collisions / stalls of 38 feasible, (a)+filter: w12 L0 38 / 0 / 0, L4 36 / 0 / 2; w14 L0 37 / 0 / 1, L4 36 / 0 / 2. Time at
4 km/h 0.9-2.2 s per episode; per episode light brakes 0.6-11, emergency brakes 0.05-0.25, stop-line stops 1.3-1.5.
Door widths (`door_widths.json`, sector gaps >= 1.665 m): generic 23.1 doors per scene (median width 3.69 m, 2.5%
infeasible), w12 14.9 (3.68 m, 5%), w14 15.2 (3.84 m, 5%).

**Part 2, generator check (seeds 600000-600004; `reports/lidar_demo/sem_course/data_check/`):** all 5 feasible, teacher
success, stop-line stop ok (1.04-1.15 m before the line); targets exactly 12.0 m (16 points); teacher speed while moving
median 2.0 m/s, p95 2.4, max 2.45 (p5 0.6-0.75 from the standing start and the stop); recovery frames 25-31% (target
30%; existing data 28.7%); modes per frame 1.11 and multi-mode frames 10.6% pooled (existing data 1.15 / 12.4%). Frames
per scene 82-101 (existing 44: slower speed, standing start, stop), so the data per seed is ~3.5 x larger: 0.23 GB per
1,000 seeds compressed (EMX 1501-ray scans), ~3.8 GB for train + val, ~1.4 M frames.
**Profile (cProfile, 5 seeds, 58 s single process; one-scene split):** lattice search 71% of the time, almost all in
`CollisionWorld.clearance`; inside it the track-edge exit test (KD-tree nearest-point queries for the 4 footprint
corners of every candidate pose against both edge polylines, ~21.6 M queries per scene) takes 55% of all generation
time; obstacle clearance 9%, route A* 9%, LiDAR ray casting 2%, scene generation / oracle 9% (half of it the check
script's own second scene build), I/O negligible. **Proposed (not implemented):** a pre-check per pose: query the edge
trees once for the footprint centre and skip the 4-corner test when the centre is farther from every edge point than
the footprint's half-diagonal + the edge resampling step + 0.1 m (no corner can then be outside); the full test runs
only near the edges. Equivalence check: the same 5 seeds regenerated must give byte-identical shards
(`scripts/compare_shards.py`), plus old-vs-new clearance arrays on 10^5 random poses. Expected: edge part ~3-4 x faster,
whole generator ~1.6-1.8 x (one scene 9.1 s -> ~5.5 s). Full generation without it: ~10.8 s per scene single process,
~49 CPU-hours for 16,500 scenes, ~8.5-9 h at 6 workers on the Mac.

**Edge pre-check implemented (Can's go, 2026-11-28; `CollisionWorld(edge_precheck=True)`, used only for the privileged
teacher's true track edges).** Per pose one edge query at the footprint centre; the 4-corner exit test runs only if the
centre is outside an edge or within half-diagonal + edge step + 0.1 m of it. Acceptance: old vs new clearance on 100,001
random poses (5 generic + 3 x 2 preset scenes, both inflations; half of the poses within 2.5 m of an edge or beyond it):
0 mismatches; the 5 seeds 600000-600004 regenerate identical shards (every array equal, NaN patterns included);
generator 51.7 s -> 32.0 s for the 5 seeds (1.6 x). A first version applied it to every planner and broke the
regression (observed edges are noisy polylines where the nearest-point side test is not consistent: (a)+filter seed
11 L4 changed, slow regression failed); restricted to privileged mode, all checks pass again: 5 frozen observed
episodes and 3 logged teacher episodes reproduce exactly, 37 fast tests and the slow planner regression pass.
`scripts/compare_shards.py` treats equal NaNs (rays without a return) as equal.

**Phase 3 started (Can's go, 2026-11-29 00:16):** Mac, commit 069ca0b, `scripts/run_phase3_data.sh` (juno_train
600000-614999 = shards 0-299, then juno_val 700000-701499 = shards 0-29; 6 workers; resumable; lock
`data/sim_juno/RUNNING.lock`; platform "mac" per shard in `data/sim_juno/manifest.jsonl`). Decision rule for Kaggle (Can):
identity check fails -> Mac only; Kaggle only if it brings the total wall time below ~3 h together with the Mac, and then
only on shard ranges the Mac has not reached. After generation: `prepare_training.py --root data/sim_juno --splits
juno_train,juno_val --scenes --memmap`, `scripts/prepare_kaggle_upload.py` (two private datasets: data, init; manifest
with SHA-256), notebook `kaggle/train_juno.ipynb`.
**Training setup (pre-registered settings, D(c)):** `gfsem.train --init runs/l2_full_seed0` (new option: vocabulary and
normaliser kept from the seed-0 run, all weights loaded from its goalflow_B_best.pt; checked on 2 CPU steps: vocabulary
identical, ADE 0.152 m after init) `--waypoints distance --stages A,B --hours-A 2.0 --hours-B 3.0 --bs 64 --accum-A 2
--lr 3e-4 --wd 0.01 --w5 0.1 --eval-minutes 30 --patience 4 --ckpt-minutes 30 --resume`. Kaggle environment fixed to
the Mac's numeric libraries: numpy 1.26.4, scipy 1.15.3, OpenCV 4.11.0.86 (headless; the raster uses cv2.fillPoly /
cv2.line); PyTorch = Kaggle's CUDA build (Mac: torch 2.14.1 on MPS, Python 3.10.13); the notebook prints Python, library
versions and GPU; all recorded here after the run.
**Kaggle data test and decision (2026-11-29, Can's 30-min run, commit 069ca0b, 4 CPUs):** 6 shards in 30 min, 50,179
frames/h (Mac: ~250,000 frames/h with 6 workers), 0.22 GB per 1000 seeds. Identity check on seeds 600000-600002 vs the
Mac: all keys bitwise equal except `targets` (max |diff| 8.9e-16, float64 rounding; NaN pattern equal), so not
byte-identical -> decision rule: **Mac only**. (Throughput alone would also rule it out: at the time of the result the
Mac had ~95 min left, which no Kaggle share could shorten meaningfully.) Cause of the rounding difference, as far as
seen: the Kaggle image runs Python 3.13 with numpy 2.1.3 preinstalled; the pinned numpy 1.26.4 has no Python 3.13 wheel
and was built from source (the workers' tracebacks show numpy 1.x paths, while the notebook's version line printed
the kernel's already-imported 2.1.3). Consequence for training: `kaggle/train_juno.ipynb` now builds a Python 3.10 venv
with uv and installs the Mac's exact versions (numpy 1.26.4, scipy 1.15.3, OpenCV 4.11.0.86 headless, PyYAML 6.0.4,
matplotlib 3.10.9, torch 2.14.1 from PyPI = CUDA build); training and the version print run with the venv's Python,
not the image's.
**Two GPUs (Can, 2026-11-29: Kaggle GPU T4 x2).** `gfsem.train` runs data-parallel when launched with
`python -m torch.distributed.run --standalone --nproc_per_node 2` (one process per GPU, NCCL, CUDA AMP as before). Same
pre-registered settings: effective batch 64 per optimizer step (each rank 32 frames; stage A's accum 2 becomes one
32-frame micro-batch per rank, i.e. the same micro-batch size and BatchNorm batch as on one GPU; stage B 32 per rank
instead of one 64-frame batch, with perception and its BatchNorm frozen), AdamW 3e-4, cosine over the step total fitted
to the same hour budgets (A 2.0 h, B 3.0 h), evaluation every 30 min on validation, patience 4, same selection
metrics. Mechanism: gradients are averaged over the ranks in one all-reduce before GradScaler unscaling and clipping
(every loss is a per-sample mean, so the average of the two half-batch gradients equals the 64-frame gradient; an
inf/NaN reaches both ranks, so a skipped step is skipped on both); BatchNorm running statistics are averaged after each
step; the training split is divided by a DistributedSampler (new split every epoch); flow noise and goal dropout use
seed + rank; weights are broadcast from rank 0 at the start of each stage. Rank 0 alone evaluates, logs, saves, and
decides the step total, evaluation and checkpoint times and early stopping (broadcast to rank 1). Chosen over
DistributedDataParallel / DataParallel because training calls the model's parts stage by stage (perceive, scorer,
flow loss) rather than `forward`, which both wrappers need to hook into. With two GPUs more steps fit the same hour
budgets; that is the only intended difference. The log prints the visible GPUs and each GPU's peak memory after 20
steps. Data loading: 2 workers and 1 thread per rank (Kaggle has 4 CPUs). Check before the run:
`scripts/check_ddp_equivalence.py` compares two CPU ranks (gloo) with the single-device gradient (stage A accum 2,
stage B) on a fixed batch from the seed-0 weights. **Result (2026-11-29):** 16-frame batch from the old validation
memmap: stage A 4,676,610 gradient entries, max |diff| 0.0; stage B 5,442,050 entries, max |diff| 0.0 (bit-identical;
`reports/lidar_demo/sem_course/ddp_check/result.txt`). A first version showed 7.7e-4 in stage B because the test ran
stage A first in train mode, which updates the BatchNorm running statistics differently on the two paths (twice on one
device, once per half per rank) and stage B reads them frozen; the test now starts each stage from the seed-0 weights.
End-to-end `gfsem.train` on 2 CPU ranks (gloo, old validation data, A and B with 24 steps each): runs, evaluates and
saves on rank 0; `--resume` skips finished stages; early stop and the time-budget step total are taken by both ranks
(both stop at the same step); single-device run unchanged in behaviour; 37 fast tests pass. On Kaggle the per-GPU
memory line confirms both T4s are used.
**Phase 3 data generation done (2026-11-29 05:31):** 330/330 shards (juno_train 0-299, juno_val 0-29), Mac only,
commit 069ca0b, 6 workers, 314 min wall time, 3.3 GB of shards, 1,254,628 train + 125,029 val frames, no errors; platform "mac" for every shard in
`data/sim_juno/manifest.jsonl`.
**Phase 2 baselines: pre-registration amendment (Can, 2026-11-29, before the run).** Beam pattern: **EMX 0.08 deg
horizontal step on top of each level's L0-L4 noise** (`eval_corridor.py --beams emx`), for every planner here and for
the later GoalFlow evaluation, so both match the training data and the real sensor (the plain L0-L4 ladder keeps its
0.2 deg step). Check: with `--beams default` the new option reproduces the smoke run's (a)+filter rows exactly (w14,
L4, seeds 800000-800011: every outcome, clearance and stop metric equal; only planner wall time and the `speed_mode` label
differ, the preset path always drives juno_bangbang); with `--beams emx` outcomes change (1 stall fewer of 12).
Runs (`scripts/run_phase2_baselines.sh`, Mac, 6 workers, one config at a time, `reports/lidar_demo/sem_course/
baselines/<preset>_<config>/`): dev seeds 800000-800499 x L0-L4, both presets (w12, w14), roof mount, juno_bangbang,
slow_not_stop with light braking (variant ii), EMX beams: (a)+filter (`observed_stubfix_filter`), (a)
(`observed_stubfix`), (b) (`observed_l3`), (c) (`observed_l3_noedge`), the privileged teacher (L0; infeasible share),
then the coasting sensitivity run (variant i) for (a)+filter. Reported per preset side by side with the infeasible
share and door widths. The GoalFlow opponent per preset and level is picked from these runs alone by the existing rule
and recorded here before any GoalFlow evaluation.
**Phase 2 baselines done (2026-11-29 22:15):** 12 runs (4 configs x 2 presets x 2500 episodes, teacher x 2, coasting x
2), all exit 0, 8.5 h, commit 658bf61; `reports/lidar_demo/sem_course/baselines/COMPARISON.md`.
Layouts (dev seeds, `door_widths_dev.json`): both presets 22/500 oracle-infeasible (4.4%; the same seeds, pins are
paired by seed), teacher 478/478 feasible; doors per scene 15.9 (w12) / 15.6 (w14), door width p10 / p50 / p90 2.09 /
3.68 / 5.40 m (w12) and 2.14 / 3.88 / 5.86 m (w14).
**Summary bug (found by Can) and fix.** The `stalled` column of `summary.md` counted outcomes `stopped` / `timeout`
(the generic loop's) and missed the competition loop's `stalled` (30 s limit), so it read 0.0 in every preset run;
`correct_brake` (closed_loop.py) and the "correct brake (no-route)" column had the same omission (0.0% where no-route
scenes correctly ended stalled), and so did the condition for the stall diagnostics columns. All now use
("stopped", "timeout", "stalled"); the generic loop never produces "stalled", so earlier results are unaffected. All 12
summaries were rebuilt from the CSVs (`scripts/resummarise.py`; no reruns; the old ones kept as
`summary_before_resummarise.md`): only the stalled and no-route columns changed, plus one planning-time max (148.9 ->
148.8 ms, rounding of plan_times.csv). The w14 coasting run started after the fix and was already correct. The stall
diagnostics columns stay empty in these CSVs (not recomputable without rerunning).
**Failure causes.** `fail_cause` lists every cause logged at any replan, not what ended the episode: "lattice found no
curvature-feasible path in any route corridor" appears in ~60% of successful episodes too, so it does not attribute
failures. Better attributions in COMPARISON.md: the end state of each stall (almost all stalls end with the planner or,
for (a)+filter, planner/filter refusing; 1-9 per config end with a plan held by the emergency check), and the paired
comparison (a)+filter vs (a): filter-only failures (mostly stalls) w12 L4 25 vs 4 (a)-only (McNemar p < 0.001), w14 L4
13 vs 2 (p = 0.007), w14 L3 6 vs 0 (p = 0.031); not significant at L0-L2. Under slow_not_stop + Juno dynamics
(a)+filter is therefore *worse* than (a) at L3-L4 (no collisions to prevent: (a) has 0 at every level and preset).
Coasting vs light braking for (a)+filter: no significant difference at any level (p >= 0.22).
**Opponent (existing rule, these runs alone) — CONFIRMED by Can 2026-11-29, before any GoalFlow evaluation:** (a) at
every level on both presets, ties included. Ties where the rule does not decide (equal success and collisions): w12 L0 (a) = (b),
w12 L1 (a) = (b) = (c), w14 L2 (a) = (c); proposed (a) there too (one opponent throughout, never worse than the tied
configs). Small margins: w14 L0 and L4 (1 scene each over (b)). (c) and (a)+filter reported alongside as before.
**Open question (not a decision; Can 2026-11-29):** under Juno conditions (slow_not_stop, juno_bangbang, EMX beams)
(a)+filter stalls significantly more than (a) at L3-L4, with no collisions for the filter to prevent ((a) has none).
Whether the car planner drops the filter is decided on the test seeds (500000-500499), by a rule written here before
those runs. No planner config is changed until then.
**New per-episode fields before any GoalFlow evaluation (Can, 2026-11-29; bookkeeping only, behaviour unchanged).**
In the competition loop (`sim/sem.py`), for outcomes stalled / timeout:
- `final_cause`: what held the car at the end (last scan), separate from `fail_cause` (which lists every cause logged
  at any replan): `filter_refusal` (last planner result a brake by the safety filter), `planner_refusal` (any other
  brake: under slow_not_stop the car then follows the last accepted plan and the speed policy stops it),
  `emergency_check_with_plan` (plan in hand, emergency check braking), `other` (e.g. stop-line hold, not braking);
  `final_detail` gives the planner's last brake reason, mode, emergency and stop-line state.
- Stall diagnostics for every planner: `stall_followed_true_clearance` (true clearance, Juno's box vs the true pins,
  of the held path over the emergency check's stopping distance at the last scan; >= 0.12 m means the observed circles
  blocked a truly clear path), `stall_circle_offset` / `stall_circle_radius` (the observed circle that blocked it:
  distance to the nearest true pin, radius). GoalFlow's own candidate diagnostics (`stall_best_true_clearance`,
  `stall_blocker_*`) now also fill on `stalled` (condition fixed earlier today); before, they never applied to the
  classical planners at all.
Check (`reports/lidar_demo/sem_course/smoke_final_cause/`, (a), w12 L4, 20 dev seeds: (a)'s 7 feasible failures + the
13 lowest other seeds): every logged column reproduces the baseline rows except `correct_brake` on no-route seed 800000
(now True, the earlier fix); 4 stalls, all `planner_refusal` with the emergency check braking; held-path true
clearance -0.007 (800000, no route) / -0.335 (800292): truly blocked; 0.325 (800169) / 0.236 (800433): truly clear, held
by an observed circle 1.11 m / 0.43 m from the nearest pin; exits and successes leave the fields empty. 37 fast tests
pass.
**Diagnostic replay (Can; dev seeds, no config change):** (a)+filter, w12 L4, the first 3 feasible stalled seeds,
replayed as frozen (reproduces the logged rows exactly) and with the near-field circle memory off (memory_range 0; the
filter and the emergency check see only this scan's circles): 800060 and 800061 succeed with memory off (22.6 / 24.9 s,
min true clearance 0.31 / 0.25 m, 0 emergency brakes vs 4 / 1 with memory), 800043 stalls identically with memory on
or off (33 emergency brakes; memory not involved). `reports/lidar_demo/sem_course/replay_memoff/`. Diagnostic only.
**Seed-0 Juno training, as run (Kaggle, GPU T4 x2, commit 75f6019; recorded 2026-12-04).** Three notebook versions ran
in parallel on 2026-12-03 (queued commits; ~13 GPU-h of quota). All three crashed only at the very end, in
`plot_samples`: matplotlib rejected Kaggle's `MPLBACKEND` (`module://matplotlib_inline.backend_inline`); summary.json
and all checkpoints had been written before. Log: 2 visible T4s, both used (peak memory after 20 steps 1.35 / 1.35 GB in
A, 1.94 / 1.35 GB in B).

| | registered: 377392911 | dup1 (first committed) | dup2 |
|---|---|---|---|
| start / end (UTC) | ~00:30 / 04:06 | ~01:20 / 05:17 | ~01:22 / 04:55 |
| A fit speed -> A steps | 3.64 s/step -> 1976 | 3.03 -> 2373 | 15.69 -> 458 |
| B steps | 19945 fitted, early stop 18554 | 21075, full | 18998 fitted, early stop 13034 |
| best ADE_driven @ step | 1.168 @ 6251 | 1.195 @ 12653 | 1.177 @ 1444 |
| kappa_ok_raw best -> last | 0.445 -> 0.747 | 0.661 -> 0.754 | (not in Can's copy) |

**Registered seed-0 run: version 377392911**, fixed before the three were compared; `runs/l2_juno_seed0/` (downloaded
2026-12-04; complete: goalflow_A_best / A / B_best / B, state_A / state_B, vocab.npy, norm.npy, summary.json, log.csv,
train.log, kernel log; A 1976 steps, B early stop at 18554, best ADE_driven 1.168 at 6251 reproduce from its
train.log). Both B checkpoints load in the closed-loop planner (distance waypoints) and plan a 12.0 m path on a dev
scan. dup1 and dup2 are kept only as a same-seed reproducibility check: no closed-loop evaluation, no swapping.
**Observations (as run).** Stage A's step total is fitted from steps 10-60, which run slowly on cold dataset reads
(steady speed ~0.6 s/step), so A trained 458-2373 steps instead of ~2 h depending on the machine. Within a run,
validation ADE_driven moves between 1.17 and 1.24 with no trend while kappa_ok_raw rises steadily (0.39 -> 0.75), so
best-by-ADE selection barely separates well-trained from barely-trained models (dup2's best is at step 1444).
**Pre-registration for seeds 1 and 2 and the GoalFlow evaluation (Can, 2026-12-04, before any closed-loop evaluation):**
- Every seed is evaluated with goalflow_B_best.pt (primary) and goalflow_B.pt (last checkpoint, secondary); both are
  reported, no swapping.
- Seeds 1 and 2: same data, initialisation (runs/l2_full_seed0), waypoints, lr, wd, batch and early-stop rule as seed 0;
  only `--seed` differs. Fixed step counts replace time fitting, matching the registered run: stage A 1976 steps,
  stage B up to 19945 steps with the same early-stop rule (evaluation every 30 min, patience 4). Notebook
  `kaggle/train_juno.ipynb`: `SEED` is the only per-run change (output `l2_juno_seed{SEED}`); `MPLBACKEND=Agg` in the
  training process (fixes the end-of-run crash; checked locally: a run with fixed 3 + 3 steps writes the sample plots).
  One notebook version per seed: seed 1, then seed 2 after seed 1 is done.
- Results: the three seeds individually, plus mean and range. No best-seed selection.
**GoalFlow dev evaluation on Kaggle CPU (Can, 2026-12-04; change of plan: CPU-only notebooks, no GPU quota).** Order as
agreed: goalflow_B_best for all seeds first, then goalflow_B. Notebook `kaggle/eval_juno.ipynb` (same pinned Python 3.10
environment as training, torch 2.14.1 CPU wheel; eval code cloned at 2490761 (first version b7e25b1); checkpoints from the private dataset
`gfsem-juno-eval-weights`, `scripts/prepare_kaggle_eval_weights.py`, never public). Planner `goalflow_juno` =
goalflow_final's settings (circles filter 0.12 m + track-edge critic, no memory fix) + distance waypoints + the given
checkpoint (label per row); conditions as the baselines (dev 800000-800499 x L0-L4, both presets, roof, juno_bangbang,
light braking, EMX beams). Each episode is appended to `rows.jsonl` as it finishes; a rerun into the same folder skips
finished episodes (checked locally: a run killed after 3 of 6 episodes and resumed gives the same rows as an
uninterrupted run; the 6 rows equal the Mac baseline rows).
- **No change since the baseline commit (658bf61) affects simulation or dynamics.** `git diff 658bf61..b7e25b1 -- src`:
  `closed_loop.py` (the `correct_brake` property: a reported column), `sim/sem.py` (final_cause, final_detail and the
  stall diagnostics, computed after the episode ends from state already there). `eval_corridor.py`: summary columns,
  the GoalFlow-only stall-diagnostic condition, `goalflow_juno` / `--gf-ckpt`, rows.jsonl, chunksize 1 (scheduling
  only: corridor planners are built per episode, GoalFlow reseeds every plan from (seed, scan index) and is reset per
  episode). Checked: 20 + 6 episodes rerun with the new code reproduce the baseline rows in every column except plan_ms
  and the fixed `correct_brake`.
- **Planning latency is not modelled in the dynamics.** The plan computed at a scan is applied in the same simulation
  step; planning wall time is only measured (`plan_ms`). Latency enters only as the 0.1 s `scan_latency` in the
  stopping distances (emergency check, stop-line trigger); the 0.3 s brake delay and the valve dynamics are modelled.
  The lattice search's wall-clock budget is off (`budget_s` 0) in every config, so results do not depend on CPU speed.
- **Environment and threads (Can, 2026-12-04):** `eval_juno.ipynb` builds exactly `train_juno.ipynb`'s uv venv (Python
  3.10, numpy 1.26.4, scipy 1.15.3, OpenCV 4.11.0.86 headless, PyYAML 6.0.4, matplotlib 3.10.9, torch 2.14.1 from PyPI)
  and sets OMP_NUM_THREADS = OPENBLAS_NUM_THREADS = MKL_NUM_THREADS = 1 and OPENBLAS_CORETYPE = Haswell for every process;
  `eval_corridor.py` calls torch.set_num_threads(1) in every worker; parallelism only through worker processes. Every
  output folder gets `run_env.jsonl` (one line per (re)start: lscpu, Python / numpy / scipy / OpenCV / torch versions,
  the thread variables in the main process and in a worker, torch threads in a worker); identity_result.json and
  throughput_result.json include it.
- **Identity rule, extended (Can, 2026-12-04; supersedes the next item where they differ):** (1) Kaggle vs Kaggle: the
  20-episode (a) check is run in two separate Kaggle sessions (MODE='test' pushed twice) and must match exactly (every
  column except plan_ms); any mismatch -> stop and report, no shards. (2) Kaggle vs Mac: as written below (exact ->
  reuse the Mac rows; otherwise (a) is rerun on Kaggle with the same shard plan). `scripts/compare_identity.py` applies
  both (checked locally on two Mac runs of the same 20 episodes, 2026-11-29 and 2026-12-04: equal in all 47 columns,
  and equal to the baseline rows).
- **Identity rule (pre-registered before the check):** (a) on w12 L4, the 20 dev seeds of the final-cause check
  (800000-800012 + (a)'s 7 feasible failures), on Kaggle vs the stored Mac rows (`sem_course_w12_a/results.csv`), every
  column except plan_ms and correct_brake (derived from feasible + outcome, both compared). All equal -> the Mac
  baseline rows are reused for the comparison. Any mismatch -> (a) is rerun on Kaggle for both presets (same shard
  plan) and GoalFlow is compared against those rows.
- **Throughput test:** 30 min, goalflow_juno seed 0 B_best, w12 L4 (the slowest level), 4 workers. The shard plan
  (preset x level x seed range, sized to finish within an 11 h session) is fixed from it and recorded here before any
  shard runs.

**Kaggle CPU results (2026-12-04; two `MODE='test'` sessions, versions 1 and 2).** Outputs are local only (`runs/kaggle_eval_test1`,
`runs/kaggle_eval_test2`, gitignored).
1. **Kaggle vs Kaggle: EXACT.** `scripts/compare_identity.py`: both sessions complete (20/20 episodes); equal in all 47
   columns except plan_ms. Both ran on the same CPU (Intel Xeon @ 2.20 GHz, family 6, model 79, 4 vCPU) with
   the pinned venv and one thread per process (run_env.jsonl).
2. **Kaggle vs Mac: MISMATCH.** 286 differing values in 41 columns, identical lists for both sessions. They start
   as last-digit differences (800000 peak_lat_acc 0.12521343121745404 vs 0.125213431217454) and diverge in closed
   loop (800001: 215 vs 209 replans, min clearance 1.104 vs 1.317 m). Cause: floating-point results differ between
   ARM (Mac, Apple M1 Pro) and x86 (Kaggle), despite the identical pinned environment and single-thread settings.
   Under the rule above this means rerunning (a) on Kaggle; that is superseded by the move to the Mac below.
3. **Throughput:** 24 GoalFlow episodes/h with 4 workers (session 2: 12 episodes in 30 min; planning about 1.9 s per
   plan, single-threaded), about 22x slower than the Mac. About 30,000 GoalFlow episodes (3 seeds x 2 checkpoints x 2 presets x
   2,500) are not feasible on Kaggle CPU.
4. **Output size:** both notebooks built the venv and cloned the repo inside `/kaggle/working`, so every version's output
   held the whole repo and the venv (paged CLI download; this CLI version cannot fetch later pages). Fixed: both notebooks build
   them under `/tmp/gfsem`; `/kaggle/working` keeps only result folders, logs, checkpoints and run_env. Training resume is
   unaffected (it copies `l2_juno_seed{SEED}/*` from the previous output, and `gfsem.train --resume` reads only `--out`).
5. Session 1's throughput test crashed because the weights dataset was not yet ready when the kernel started (not a code issue).
6. Glimpse only, not a result: of the 12 throughput episodes (seed 0 B_best, w12 L4), 10 succeeded and 2 stalled. 800000 has
   no route (correct stop); 800005 stalled with a clear path (best true clearance 0.353 m), blocked by a perceived
   circle about 1 m from any real pin.

**GoalFlow dev evaluation on the Mac (Can, 2026-12-04; PRE-REGISTERED before any run; supersedes the Kaggle CPU plan).**
- Same protocol as agreed: `goalflow_juno` (frozen goalflow_final settings + distance waypoints + the given checkpoint),
  dev seeds 800000-800499 x L0-L4, roof mount, juno_bangbang, light braking (slow_mode brake), EMX beams, final_cause
  and stall fields logged. Environment: the Mac's `.venv` (the baselines'), 6 workers, OMP / OPENBLAS / MKL threads 1,
  torch one thread per worker.
- Opponent: the existing Mac (a) baseline rows (same machine, so no identity issue and no (a) rerun). McNemar per level
  and preset; (c) and (a)+filter reported alongside.
- Planning latency is not modelled in the closed loop; this is stated next to every results table.
- Kaggle stays for training only (GPU). `kaggle/eval_juno.ipynb` is kept for a possible GPU or HPC route, not used now.
- Independent runs, 2,500 episodes each, about 5-6 h on the Mac:

  | | B_best (primary) | B (secondary) |
  |---|---|---|
  | seed 0, w12 | R1 | R7 |
  | seed 0, w14 | R2 | R8 |
  | seed 1, w12 | R3 | R9 |
  | seed 1, w14 | R4 | R10 |
  | seed 2, w12 | R5 | R11 |
  | seed 2, w14 | R6 | R12 |

  Order R1-R6 before R7-R12. Seeds 1 and 2 run only once their weights are in `runs/l2_juno_seed1` / `seed2` and pass
  the same completeness and load check as seed 0 (`scripts/check_juno_weights.py`: all files present; stage A 1976
  steps, stage B at or before 19945; final validation present; B_best and B load, vocabulary equals vocab.npy, one
  closed-loop dev episode each; writes `WEIGHTS_CHECK.json` with both checkpoints' SHA-256). Seed 0 passed on
  2026-12-04; its train.log traceback is the known sample-plot crash after the final validation, and is the only
  traceback tolerated.
- Each run: `scripts/goalflow_eval.sh start R<k>`, detached in its own session and process group under `caffeinate -i`
  (survives Claude Code closing and network loss). One folder per run,
  `reports/lidar_demo/sem_course/goalflow_eval/R<k>_seed<s>_<ckpt>_<preset>/`, with rows.jsonl appended per finished
  episode, run.log, run_env.jsonl and start/stop/end times (times.txt). Resumable from rows.jsonl without duplicates.
  One run at a time: start refuses while any eval_corridor process exists; no run starts the next; each run needs Can's
  go. Commands: `goalflow_eval/RUNBOOK.md`.
- Kill / resume check through `scripts/goalflow_eval.sh` (2026-12-05; `scripts/test_goalflow_eval_resume.sh`, output
  `goalflow_eval/_resume_test/`): R1's settings on 12 episodes (w12 L4, 800001-800012), run uninterrupted, then run
  again, stopped after 5 episodes (`stop`: no processes left) and resumed (`start`). The results are identical: 12 rows each, no
  duplicates, all 54 columns except the planning wall time (plan_ms, plan_times) equal. The first comparison reported 33
  differences: NaN == NaN in the stall fields of non-stalled episodes, fixed in the comparison.
- Runtime (measured in the same test, not an assumption): about 480 ms per GoalFlow plan with 6 workers (earlier Mac
  GoalFlow runs: about 260 ms with 5 workers) and about 220 replans per episode, so about 125 s of planning per episode,
  **about 12-15 h per 2,500-episode run**, not 5-6 h. The table and order are unchanged; only the time per run differs. (Superseded by the
  speed check below: about 5-6 h per run with setting E.)

**Mac thread setting and network device (Can, 2026-12-05; fixed before R1 and kept for all runs).** Speed check: 24 dev
episodes, seed 0 B_best, w12 L4, 800000-800023, one setting at a time (`scripts/speed_check_threads.sh`, output
`goalflow_eval/_speed_check/`, `speed_check.json`). AC power, Low Power Mode off.

| | network | torch threads / worker | workers | ms per plan (mean / median) | episodes/h | outcomes | vs A |
|---|---|---|---|---|---|---|---|
| A | MPS | 1 | 6 | 539 / 470 | 119 | 21 success, 3 stalled | - |
| B (as run) | MPS | 1 (see note) | 5 | 481 / 416 | 115 | same | identical |
| B2 | MPS | default (6) | 5 | 487 / 424 | 116 | same | identical |
| C | MPS | 2 | 4 | 434 / 372 | 111 | same | identical |
| D | CPU | 1 | 6 | 261 / 235 | 263 | same | 173 values differ in all 24 episodes, no outcome change |
| E | MPS network, CPU after sampling | 1 | 6 | 158 / 155 | **411** | 20 success, 4 stalled | 175 values differ in all 24 episodes; 800009 success -> stalled (also vs D) |

Note on B: `eval_corridor.py` sets OMP_NUM_THREADS = 1 before torch loads, so "unset" still gave 1 thread; fixed
(`TORCH_THREADS=default` now leaves every thread setting alone) and rerun as B2. On MPS, threads and worker count do not
change results (all columns identical) and barely change throughput.
- **Why plans take ~470 ms, not ~260 ms as in earlier Mac GoalFlow runs** (same-scan profile: `scripts/profile_latency.py
  --capture / --replay`; 216 recorded plan() inputs of 800001 w12 L4, one process, `goalflow_eval/_profile/`). Both the
  earlier runs and the current runs use MPS for the network (`device="auto"`; the earlier profile logged `mps`). Per plan:

  | config | device | total | rollout | flow sampling | scorer | perceive | safety filter | edge critic | raster |
  |---|---|---|---|---|---|---|---|---|---|
  | goalflow_final (time waypoints) | MPS | 156 ms | 83 | 34 | 4.5 | 6.3 | 10.3 | 7.3 | 4.8 |
  | goalflow_juno (distance waypoints) | MPS | 346 ms | **272** | 34 | 4.5 | 6.3 | 10.0 | 7.8 | 4.7 |
  | goalflow_final | CPU | 152 ms | 18 | 81 | 21 | 9.5 | 5.6 | 8.8 | 4.6 |
  | goalflow_juno | CPU | 167 ms | 33 | 81 | 21 | 9.6 | 5.6 | 9.8 | 4.7 |
  | goalflow_juno, E | MPS network, CPU after sampling | 112 ms | 33 | 35 | 7.6 | 9.1 | 5.5 | 9.7 | 4.6 |

  Cause: the distance-waypoint rollout (`rollout_distance`) is about 3.3x slower than the time rollout on MPS (272 vs
  83 ms); on CPU it costs 33 ms. With 6 workers sharing the GPU, ~350 ms becomes ~470-540 ms.
- **Setting E (Can, 2026-12-05):** encoder, scorer and flow sampling on MPS; the candidates (and the 16 shadow samples, drawn
  right after the main samples, so the random-number order is unchanged) are moved to CPU in one transfer right after
  sampling; rollout, scoring, track-edge critic, safety filter and the shadow rollout run on CPU (`GoalFlow.plan(...,
  post_device="cpu")`, runner `GF_DEVICE=split`). Checked on 40 recorded scans: raw samples identical to A, rolled-out
  paths within 2.9e-6 m of A's (CPU vs MPS float arithmetic), same brake decisions.
- **FIXED for all 12 runs, before any GoalFlow result of this round (Can, 2026-12-05): E**, the faster of D and E
  (411 vs 263 episodes/h). Runner defaults: `GF_DEVICE=split`, `TORCH_THREADS=1`, `WORKERS=6`, logged per start in
  times.txt and run_env.jsonl. Expected time per 2,500-episode run: **about 5-6 h** (planning-only bound 4.9 h,
  measured L4 rate 6.1 h). Like D, E is not results-identical to A (float differences grow in closed loop; one of 24
  outcomes changed); nothing of this round was produced with A, so every R1-R12 row uses E.
- *Superseded:* the earlier choice of A (network on MPS, as every earlier Mac GoalFlow run; torch 1 thread per worker; 6 workers). These are the
  runner's defaults (`TORCH_THREADS=1`, `GF_DEVICE=auto`, `WORKERS=6`), logged per start in times.txt and run_env.jsonl.
  Expected time per 2,500-episode run: about **16-21 h** (planning-only bound 15.9 h; measured L4 rate 21 h).
- *Not adopted (slower than E):* network on CPU (D). About 2.2x faster (about 8-10 h per run), but not a
  device-only change for the results: every episode's trajectory numbers differ (clearance, lateral acceleration,
  stop position, replans), no outcome changed in 24 episodes, and over 2,500 some outcomes would. It would be a protocol
  change; if adopted, it must be fixed before R1 and used for all 12 runs.

**PRE-REGISTERED (Can, 2026-12-05, before R7 exists): "the last checkpoint fixes the stalls"** if R7's feasible-scene
stalls summed over L0-L4 (w12) are <= 70% of R1's (<= 91 of 130), with R7's collisions and track exits (summed over
L0-L4, feasible scenes) not higher than R1's (R1: 0 collisions, 19 exits). If it holds, the follow-up is a change of
checkpoint selection, not the curvature penalty.

**Curvature penalty in stage B: DRAFT pre-registration (Can, 2026-12-05; NOT registered, NOT run; lower priority:
the R1 diagnostic shows only L0's 9 stalls are model-side).** Becomes binding only when Can confirms it; the decision to
train comes after R1's stall diagnostic and R7 (gate above).
- *Change:* stage-B loss = l_flow + lambda * mean(relu(|kappa| - kappa_max)^2), kappa from the one-step predicted path
  x1_hat = x_t + (1 - t) v_theta(x_t, t) (de-normalised, metric ego frame): discrete curvature at the 15 interior points of
  the 16 distance-spaced waypoints with the ego origin prepended (`discrete_curvature`); kappa_max = tan(10 deg) / 1.60 m
  = 0.1102 1/m (Juno's steering limit), used x 1.01 (= 0.1113 1/m; Can, 2026-12-05) so the teacher paths get exactly
  zero penalty (checked: all 1,443,577 target paths of the 300 training shards, max |kappa| 0.1108). Code: `train.py --curv-lambda` (default 0 = off; with 0 the old code path runs
  unchanged, same random draws, so seeds 0-2 are unaffected; the training notebooks pin commit 75f6019, which predates
  the flag), `GoalFlow.flow_loss_curv`, `rollout.curvature_penalty`; tests `tests/test_curvature_penalty.py` (zero on
  feasible arcs, positive and growing on over-curved ones, differentiable, flag off = bit-identical loss, flag on =
  same flow term + lambda * penalty).
- *Teacher paths:* at kappa_max itself, 1.9% of paths exceed it at some waypoint by at most 0.6% (discretisation); hence
  the x 1.01 threshold (`train.CURV_KAPPA_TOL`, tested).
- *lambda, fixed before training:* lambda = 0.1 x mean(l_flow) / mean(l_curv), both measured without updates over 50 fixed
  stage-B training batches (batch 64, data order of training seed 0) at stage B's starting point (the registered
  seed-0 run's goalflow_A.pt: encoder after stage A, generator from the init), rounded to 2 significant digits and
  recorded here before training. If mean(l_curv) < 1e-6 (the generator's predictions are already within kappa_max),
  stop and report: the penalty would be inactive.
- *Training:* same data, init, steps (A 1976, B up to 19945), batch, lr, wd, waypoints and early-stop rule as seeds 0-2;
  one training seed. Proposed: seed 0 (paired with seed 0's run: same init, data order and noise until the weights
  diverge); Can decides. Notebook: a separate copy (`train_juno_curv.ipynb`) at the commit that has the flag, with
  `--curv-lambda <value>`.
- *Evaluation:* dev 800000-800499 x L0-L4, w12, B_best and B (as R1 / R7), setting E. Compared against the 3-seed spread
  (each seed, mean, range) per level: success, stalled (false alarm vs truly blocked, as the R1 diagnostic), exits,
  collisions; an effect is claimed only outside the 3-seed range; paired McNemar vs seed 0 alongside.
- *Gate (before any training):* after R1's diagnostic and R7, by the pre-registered criterion above.

**Training data contains restarts from standstill (read-only check, 2026-12-05; 13 of R1's 19 exits came after moving
off from the stop line).** All 300 training shards (1,254,628 frames, 14,951 episodes, frames every 0.2 s): 107,800
frames with speed < 0.5 m/s and accelerating to the next frame of the same episode; 44,846 at the episode start
(t < 1 s) and 62,954 mid-episode (t >= 1 s) in 14,231 episodes; 106,260 stationary mid-episode frames. Mid-episode
restarts are therefore well represented (most likely the stop-line hold; not matched against the stop-line position).
Missing restart data is not the explanation for the post-stop exits.

**Follow-up experiments: DRAFTS (Can, 2026-12-05; nothing runs; evaluated after R1-R12 on dev seeds; each to be
pre-registered like the rest before it runs).**
1. *Hard track-edge check in the safety filter:* reject any candidate whose rolled-out footprint crosses an observed
   edge (observed road-edge points, as the edge critic); if none survive, the brake fallback as now. Motivation: in the
   3 replayed R1 exits the chosen path's footprint ran 4-11 cm past the right edge (the edge critic is a soft penalty,
   the filter checks circles only).
2. *2-scan persistence in GoalFlow's near-field memory:* a new circle must be seen in >= 2 consecutive scans before it
   can block, plus memory decay (a remembered circle not re-observed while visible fades out); compared with the
   current memory. (The existing `entry_scans` option exempts near-field circles; this applies to them.) Motivation:
   69% of R1's stalls were false alarms (held path clear of the true pins).
3. *XGBoost phantom classifier for GoalFlow's (and (a)'s) obstacle circles:* one row per perceived cluster per scan
   with tabular features (hit count, consecutive-scan persistence, range, cluster spread / size, distance to the nearest
   observed edge, age in near-field memory, displacement since the last scan); label: matches a true pin within 0.3 m
   (sim ground truth). Trained on circles logged from training seeds only, class-weighted for recall; threshold set for
   >= 99.5% pin recall on validation seeds. Output used as tiers: hard (blocks) / soft (adds path cost and triggers
   4 km/h). Never-erase rule in plain code: any cluster with >= N hits inside stopping distance + margin stays hard,
   whatever the classifier says. Compared on dev against (2): false-alarm stalls, missed pins, collisions.
   *First step only (no training):* none of the features is logged today; all are computable from what the planner
   already holds, with a logging hook that does not change any decision: hit count and spread (the cluster's point mask
   inside `cluster_obstacles`, not returned today: one addition), radius (returned), range (sensor position, available),
   persistence and displacement (previous scan's centres are kept for `entry_scans`; a per-cluster track counter is
   needed for runs longer than one scan), distance to the nearest observed edge (observed edge points, as the edge
   critic), memory age (circle memory keeps a sighting count; a birth scan index is needed), label (true pins and true
   pose, available in the simulator). Logging pass, closed loop on training seeds 600000-614999 (deployment
   distribution, 0.1 s scans), 6 workers on this Mac: GoalFlow (setting E, ~530 episodes/h): 1,000 scenes x L0-L4 =
   5,000 episodes ~9.5 h (all 15,000 scenes ~140 h); (a) (~3,900 episodes/h): the same 5,000 episodes ~1.3 h. An
   open-loop pass over the stored frames would take minutes but has 0.2 s frame spacing and the teacher's path, so
   persistence and memory age would not match deployment; not proposed.

**PRE-REGISTERED (Can, 2026-12-05 17:50): choice of the track-exit fix, the `_refine` gate and the post-R12 order.**
*Known when this was written:* replays of all 19 R1 exits with the old logging (`R1_seed0_B_best_w12/diagnostic/exits.csv`):
every chosen path crossed the TRUE right edge (so class (iii) is effectively empty for R1); 13 exits followed the
stop-line stop; grazes: the car crossed by 0-24 mm, the last chosen path's largest excursion past the true edge was
0.03-0.32 m (800417: 0.9-3.8 m, 93-96 brake plans). *Not seen:* the observed-edge split ((i) vs (ii) vs (iv)).
- *Scope and sample size:* the exit-fix choice uses ALL exits of R1-R12, replayed and classified into (i)-(iv); R1's 19
  exits are a preview only. Minimum evidence: >= 30 classified exits; below 30 the rule still selects the fix, marked
  "low confidence". Unclassifiable exits (unclear decision scan, or shadow / brake state) are counted and reported but
  left out of the shares.
- *Classification* at the decision scan (the last `plan` before the exit), for the chosen candidate; s = the
  `_densify_edges` point spacing = 0.1 m (default, as called by the planner), so s/2 = 0.05 m; d_true = signed minimum
  distance of its rolled-out footprint to the TRUE edge (negative = crosses; logging only); d_obs = unclamped minimum
  distance of the planned footprint to the observed (densified) edge points:
  (i) d_true < 0, and either no observed edge points within 2 m of the exiting corner, or the crossing lies in an
  undensified gap (> 2 m between consecutive observed points on that side);
  (ii) d_true < 0, observed edge points within 2 m, no undensified gap at the crossing, d_obs <= s/2;
  (iii) d_true >= 0;
  (iv) d_true < 0, observed edge points within 2 m, no undensified gap at the crossing, d_obs > s/2.
- *Decision (first match wins):*
  1. (ii) >= 50% -> hard edge check, without `_refine`.
  2. (i) >= 50% -> edge memory (observed edges kept across scans, as in corridor config (b)).
  3. (iii) >= 50% -> lateral margin (larger edge margin in the hard check), or inspect the controller if the
     plan-to-car gap > 0.1 m.
  4. (iv) >= 50% -> no planner fix; inspect edge extraction (bias, binning, EMX noise).
  5. No class >= 50% but (i)+(iv) >= 50% -> edge memory if (i) > (iv), else edge-extraction inspection.
  6. Otherwise -> the largest class; ties go to the cheaper fix: hard check < margin < edge memory < edge-extraction
     inspection.
- *`_refine` gate:* only if the selected exit fix is the hard edge check (otherwise `_refine` is not considered this
  round); never built first. Triggered only if, comparing Slot 3 (phantom fix + hard check) with Slot 1 (phantom fix
  alone) on dev seeds, feasible-scene success does not improve (McNemar per level, same seeds) AND the added stalls are
  >= half the exits removed. `_refine` is accepted only if it recovers >= half of those added stalls AND adds <= 40 ms
  p95 per refined scan on the Mac.
- *Post-R12 order:* Slot 1 = phantom fix (2-scan persistence + decay) alone on goalflow_juno; Slot 2 = the exit fix
  selected above, alone on goalflow_juno; Slot 3 = both combined. Exception: if R7 passes its stall gate (stalls <= 91),
  the stall diagnostic is re-run on R7 before Slot 1 is built.

**Validation rollout bug in stage-B `evaluate()`: DRAFT fix (Can, 2026-12-05; found by reading the code; not applied).**
`train.py` `evaluate()` calls `model.plan(b["bev"], b["ego"], M=SAMPLES_M, n_steps=1)` without `roll`, so `plan()` uses
its default `RolloutConfig()` = time mode; `--waypoints distance` is applied only in the `reg` branch. The Juno runs use
distance waypoints, so every stage-B validation (ADE_driven, minADE_modes, minADE_samples, the early-stop and B_best
selection) rolled distance-spaced paths out as if they were time-spaced. Raw-path metrics and kappa_ok_raw do not use
the rollout and are unaffected.
*Check* (seed 0, first 50 val batches = 3,200 of the 4,000 validation frames, same subset rule; CPU, same torch seed in
both modes; script outside the repo, `train.py` untouched):

| checkpoint | rollout | ADE_driven | ADE_driven_raw | minADE_modes | minADE_samples | kappa_ok_raw |
|---|---|---|---|---|---|---|
| B_best | time (as trained) | 1.163 | 0.232 | 1.157 | 1.161 | 0.441 |
| B_best | distance | 0.174 | 0.227 | 0.164 | 0.166 | 0.441 |
| B | time (as trained) | 1.201 | 0.184 | 1.196 | 1.202 | 0.748 |
| B | distance | 0.172 | 0.182 | 0.162 | 0.171 | 0.748 |

kappa_ok_raw is identical between modes (same raw samples). ADE_driven_raw differs slightly because it is the raw path of
the *selected* candidate, and selection uses the rolled-out paths. Under the matched (distance) rollout, B is marginally
better than B_best on ADE_driven (0.172 vs 0.174).
*Consequence, recorded:* B_best of all three seeds was selected on the time-rollout ADE_driven, a mismatched metric. In
R1-R6, "B_best" means "best by a mismatched metric", not "best validation checkpoint". The R7 gate stays valid as
registered (it compares R7 with R1 as run).
*Draft fix:* pass `roll=RolloutConfig(mode=args.waypoints)` in the stage-B branch of `evaluate()`, with a test that
`evaluate()` uses the run's waypoint mode. It affects only future training runs; no current checkpoint, run or registered
comparison changes.

**OPEN ISSUE (Can, 2026-12-05; no fix during R1-R12): `diverse_goals` repeats the top goal.** At all 14 class-(ii) R1
exit scans (`classify_exits.py`, diagnostic B) the 3 NMS goal slots held only 2 distinct goals (800499 L0: 1). The repeat
is the `goal_floor` rule: after the top goal and the next goal >= `goal_sep` = 1.5 m away, the best remaining goal
>= 1.5 m from both was more than `goal_floor` = 3.0 below the top score (top about -4.8 to -5.4, second -6.4 to -7.6, best
remaining -8.0 to -10.5), so the slot repeats the top goal and 84 of the 126 candidates go to it. Consequence seen there:
the route term (min-max of the goals' scores) gives the top goal's candidates +1 and the second goal's 0.

**PLAN CHANGE (Can, 2026-12-05 19:21; before any further run).** Next run is **R7** (seed 0, `goalflow_B.pt`, w12), not R3.
*Reason:* the R1 exit diagnostics A/B (`classify_exits.py`) show the registered configuration has known defects:
edge-crossing candidates (most raw paths already cross the observed edge), a saturating edge critic, an all-or-nothing
route term, and duplicate goals; plus the phantom stalls (69% of R1's stalls were false alarms). The rest of the
R1-R12 grid would mostly measure a configuration already known to be flawed.
*New order:* R7 decides the checkpoint by the registered gate (stalls <= 91 of 130, collisions and exits not above R1's).
Then Slots 1-3 (pre-registered above: 1 phantom fix, 2 exit fix, 3 both) run on that checkpoint. Then the seed grid
(seeds 1-2, w12 and w14) runs on the fixed planner.
- R3 stays at 40/2,500 episodes on disk (stopped 2026-12-05 18:50). Completing or replacing it is decided after the slots.
- The exit-fix rule (pre-registered above) now uses all exits of the runs actually completed (R1, R2, R7, plus any
  later), still >= 30 classified exits (below 30: "low confidence").
- Settings of every run are unchanged; R1 and R2 stay valid as run.
- *Edge-margin addendum (written after diagnostics A/B; disclosed as such):* the hard edge check, if selected, rejects
  any candidate whose rolled-out footprint crosses the observed edge, margin 0 m (not 0.12 m). Diagnostic A had shown
  that no candidate cleared the observed edge by 0.05 m at any of the 14 class-(ii) scans, so a 0.12 m margin would leave
  only the brake fallback there.
- *Open issues (no fix during the runs above unless a slot is registered for it):* (a) the edge critic saturates: a
  candidate inside the 0.12 m band is penalised almost as much as one crossing the edge (about 0.8 vs 1.0), so it barely
  separates them; (b) the route term is all-or-nothing: min-max over only 2 distinct goals gives +1 or 0; (c) duplicate
  goals from the `goal_floor` rule (open issue above).
- *Clarification (Can, 2026-12-06, before any further run):* the addendum was written after diagnostics A/B on **R1
  preview data** (disclosed). The 0 m margin applies only to the hard edge check; the **0.12 m circle (safety filter)
  margin and the edge critic's 0.12 m band are unchanged**. Issue (a) stated exactly: the critic penalty is
  `edge_w * clamp((0.12 - d) / 0.12, 0, 1)`, which **saturates at d = 0**: every crossing candidate gets the same 1.0,
  however deep it crosses. Issues (a)-(c): no change during R1-R12.

**R7 result and checkpoint for Slots 1-3 (Can, 2026-12-06, after R7).** R7 (seed 0, `goalflow_B.pt`, w12) failed the
registered gate: feasible stalls 124 > 91 (R1 130), collisions 0, exits 16 (<= 19)
(`R7_seed0_B_w12/diagnostic/R7_GATE.md`). Slots 1-3 therefore run on **B_best**, the registered default after a failed
R7 gate. Noted for the record: B and B_best tie in closed loop (R1 vs R7, same seeds, per-level McNemar in R7_GATE.md);
B_best was selected by the mismatched time-rollout validation metric (validation rollout bug above), so "best" carries
no closed-loop meaning; there is no post-hoc switch to B.

**Exit-fix rule applied (2026-12-06; R1 + R2 + R7, all completed runs).** 44 exits replayed (all reproduce their
rows): 32 classified, all (ii); 12 unclassifiable (last call a brake). 32 >= 30, minimum met. Selected by rule 1: **hard
edge check without `_refine`** (Slot 2; margin 0 m as in the addendum). Table: `goalflow_eval/EXIT_RULE_POOLED.md`.

**SLOT 1 SPEC, phantom fix (Can, 2026-12-06; fixed before any code; supersedes the draft "2-scan persistence" item).**
Variant `goalflow_juno_phantomfix` (planner flag `phantom_fix`, default off; `goalflow_juno` stays byte-identical).
1. *Association gate:* 0.6 m (existing `circle_gate`).
2. *Confirmation:* a new near-field circle enters memory at once with count 1 but blocks only once confirmed = matched in
   2 consecutive scans. A match with any circle of the previous scan counts (any range, 0.6 m gate, the centres
   `entry_scans` keeps), so a pin approached from far is confirmed when it enters the near field. *Fail-safe:* an
   unconfirmed circle that can no longer be observed (not visible as in 3) blocks.
3. *Visible* (for decay and the fail-safe) = the memory-fix (a2) condition: inside the field of view, near surface
   beyond the 1.5 m blind zone, and beyond the range below which the lowest beam passes over a pin (pin height 1.10 m for
   every circle). No decay where not visible (never-erase in the blind zone).
4. *Fade:* an unconfirmed circle is removed after 1 visible scan without a match; a confirmed circle after 2 consecutive
   visible scans without a match. Scans where the circle is not visible neither count as misses nor reset the count.
5. *Scope:* near-field circles only. A current-scan circle that is near-field (observed within memory_obs_range = 4 m
   of the sensor and within memory_range = 4 m of the car) does not enter the filter directly; it blocks only through
   its memory entry (confirmed, or unconfirmed and not visible). Far-field current-scan circles unchanged.
   (Readings of 2, 3 and 5 confirmed by Can 2026-12-06 before code: item 5 as first written, "current-scan circles
   unchanged", contradicted the tests below.)
*Tests before any run:* a single-scan spurious near-field cluster never blocks; a real pin approached from far blocks
continuously; a pin first seen inside 4 m blocks from its 2nd consecutive sighting; an unconfirmed circle that drops into
the blind zone blocks; a confirmed circle in the blind zone is never removed; flag off: outputs identical to
`goalflow_juno` on the 216 recorded scans.
*Acceptance (pre-registered):* vs R1 (w12) and R2 (w14), same seeds, B_best, setting E: accepted if feasible-scene
success improves at >= 1 level (McNemar p < 0.05) with no level significantly worse; any collision blocks acceptance until
investigated. Slot 1 runs need Can's go.

**Slot 1 PILOT (Can, 2026-12-06; written before running; pilot results do not count toward acceptance).**
`goalflow_juno_phantomfix`, seed 0 B_best, setting E, roof, juno_bangbang, brake slow mode, EMX beams; nothing else running.
1. *Targeted replay:* 20 of R1's 90 false-alarm stalls (held path >= 0.12 m clear of the true pins; R1 diagnostic
   `stalls.csv`) and 10 of R1's 2,241 feasible successes, drawn with numpy default_rng(20261206) from the lists sorted by
   (level, seed), w12. False-alarm stalls: L1 800295, L2 800115, L2 800119, L2 800217, L2 800254, L2 800289, L2 800295, L2 800358, L2 800363, L2 800369, L2 800413, L2 800499, L3 800358, L3 800453, L4 800009, L4 800115, L4 800123, L4 800217, L4 800265, L4 800408. Successes: L0 800066, L1 800114, L1 800438, L2 800031, L2 800046, L3 800301, L3 800329, L4 800153, L4 800169, L4 800324.
2. *Fresh-seed pilot:* seeds **900000-900049 = "pilot" range** (outside every existing split), w12, L0 and L4, 100
   episodes.
*Pass criteria (fixed now):* part 1: >= 10 of the 20 stalls resolve (outcome success), none of the 10 successes breaks,
zero collisions; part 2: zero collisions and no errors; fresh-seed stall rate and plan time reported, not judged. Bugs
(code not matching the spec) are fixed and reported; no spec parameter changes to pass; a spec change needs a new dated
entry and Can's go.

**Slot 1 memory design: selection rule (Can, 2026-12-06; written before running the memory counterfactuals).**
Read-only counterfactuals on R1's 65 real-pin false-alarm stalls (FIT_DIAG.md), same harness and final scans as
`fit_diag_memory.py` (shadow memories fed R1's scans, open loop; the final scan's network call re-run with the same RNG
state). Columns: stalls with a safe candidate; chosen candidate within 0.12 m of a TRUE pin; stalls where any safe
candidate is within 0.12 m of a TRUE pin. Variants for Slot 1: **(k)** r = 0.225 m for every memory circle inside the
track (= (c)); **(l)** (k) + no memory update (no association, no new circle) from sightings whose fitted centre is
< 1.7 m from the sensor, running mean otherwise unchanged; **(o)** as (l) but label fusion instead of the radius rule
(memory circle class = majority of its sightings' camera labels, ties -> pin; radius from that class). Diagnostic only
(decide whether drift handling gets its own later slot, not Slot 1): **(m)** drift-free odometry for the memory transform
(true pose), as an open-loop shadow on the same scans and as a closed-loop replay of the 65 episodes, by level; **(m2)**
the L3 / L4 stalls replayed closed loop with L1 drift (0.005 m, 0.05 deg per 0.30 m; the EMX preset uses the same
values), all other noise unchanged; **(n)** (l) + (m); **(n2)** (o) + (m).
*Safety set* (every variant is also run on it): plan() scans of the 65 stall replays and of the 30 R1 successes of
FIT_DIAG section 1 (default_rng(20261207)) where a memory circle that is not visible (the (a2) visibility rule, pin
height) is binding for the chosen path: at least one candidate is rejected only by non-visible memory circles and that
candidate's pre-filter score is above R1's chosen candidate's (or R1 braked); plus the 6 final scans where the no-memory
row's chosen candidate came within 0.12 m of a true pin. Reported: chosen or any safe candidate within 0.12 m of a true pin.
*Rule:* among (k), (l) and (o), the Slot 1 memory design is the variant with the most unblocked stalls that has ZERO in
both safety columns on the 65 stalls AND zero on the safety set. If none beats (k), Slot 1 is (k). Ties go to (o) (no
track-geometry assumption), then (l). No spec, no planner change from this entry.

**Decisions after the memory counterfactuals (Can, 2026-12-06): no Slot 1 yet; the simulator's odometry model first.**
(FIT_DIAG.md sections 6-7: the (k) / (l) / (o) rule selected nothing; the drift-free red flags are near misses from circle-fit
error, no frame bug; the simulator's odom frame is not rigid.)

**SIMULATOR VERSION CHANGE "rigid odometry" (simulator v2; written before any code).** One change, same parameters:
- *v1 (additive, R1 and everything before):* `belief = true pose + drift`, the drift a world-frame random walk in
  (x, y, yaw) with per-replan increments N(0, drift_xy), N(0, drift_xy), N(0, drift_yaw_deg) scaled by sqrt(ds / 0.30 m);
  a heading error does not rotate the believed displacement, so the odom frame is not rigid.
- *v2 (rigid):* the believed pose is propagated: `belief_{k+1} = belief_k (+) (Delta_k (+) n_k)`, with `Delta_k` = the true
  motion from replan k to k+1 expressed in the car frame at k (`inv(true_k) (+) true_{k+1}`) and `n_k` = the same per-level
  noise as v1 (x, y, yaw; same sigmas, same sqrt(ds / 0.30 m) scaling, same random draws in the same order), applied in the
  car frame. Between replans the controller uses `belief_k (+) (inv(true_k) (+) true_now)` (no noise between replans, as in
  v1 where the drift is constant between replans). With zero noise the belief equals the true pose in both versions. With
  a constant heading error the odom frame is a rigid transform of the world, so remembered points stay fixed relative to
  the true world.
- *Flag:* `run_episode_sem(..., odometry="rigid" | "additive")` and `closed_loop.run_episode` likewise;
  `eval_corridor.py --odometry` (default `rigid` = v2; `additive` = v1); every row records `odometry`. Replays of v1 runs
  (R1 / R2 / R7 and the December baselines; `diagnose_goalflow_run.replay` and the FIT_DIAG scripts) use `additive`.
  Training-data generation is not regenerated (unchanged unless asked).
- *Tests (before any run):* (1) with zero noise both versions give identical episodes; (2) with a constant heading offset
  (and no other noise) remembered points stay fixed relative to the true world (no lateral creep with distance driven) in
  v2, and creep in v1; (3) `additive` reproduces R1 rows exactly.

**Re-baseline plan on simulator v2** (nothing runs before Can's go): (a), (a)+filter, (c) at w12 and w14 on dev seeds
800000-800499 x L0-L4; then GoalFlow (`goalflow_juno`, B_best) at w12 and w14; setting E for GoalFlow. Old results stay valid
as "simulator v1"; reports label every number with its simulator version.

**REVISED Slot 1 selection rule (replaces the rule above; applied on the new v2 GoalFlow reference).** Among (k), (l), (o),
pick the variant with the most unblocked stalls such that (i) chosen-candidate red flags (within 0.12 m of a true pin) on
the safety set are <= the reference's on the same scans; (ii) no chosen candidate has true clearance < 0.05 m; (iii) the
"any safe candidate within 0.12 m" column is reported but not decisive; (iv) the later pilot has zero collisions. Ties go to
the simpler variant ((k) < (l) < (o)).

**Simulator-v2 GoalFlow runs: C++ rollout, no shadow samples (Can, 2026-12-06; written before code).** All simulator-v2
GoalFlow runs (the reference and every later slot) use `rollout_backend = cpp` and `no_shadow = true`. Reason: run time and
latency. `no_shadow` is output-identical (latency test 2026-12-06, `_profile/latency_test_2026-12-06.md`: variant B,
chosen path identical on all 216 recorded scans; per-scan reseeding); the C++ rollout matched PyTorch within 5e-6 m on the
216 scans with no index changes (`_profile/rollout_port_2026-12-06.md`). The equivalence gate below decides. **Caveat:** the
v1-vs-v2 GoalFlow comparison changes odometry and rollout together; the gate is what makes that acceptable.
Integration: the C++ rollout moves into `src` as a per-planner backend, `rollout_backend` in {torch (default), cpp},
`no_shadow` (default false); `goalflow_juno` stays byte-identical; new variant `goalflow_juno_fast` = goalflow_juno + cpp +
no_shadow; reproducible build script, source committed, no binaries; the .venv package list unchanged apart from pybind11 if
needed (uv pip freeze diffed before / after); workers load the prebuilt extension (no JIT compile at start).
**Training data:** before the next training-data generation, the data scripts must run with `--odometry rigid` explicitly
(the library default stays additive = v1).
**Equivalence gate (fixed before running; closed loop, simulator v2):** 50 episodes = dev seeds 800000-800009 x L0-L4, w12,
B_best, setting E, `goalflow_juno` (torch, shadow) vs `goalflow_juno_fast`. **PASS** if all 50 have the identical outcome and
every per-episode metric (min clearance, time to goal, stalls, door flips) is within 1e-3 of each other; otherwise **FAIL**,
and the v2 reference uses `goalflow_juno` (torch) instead. Per-scan plan-time distributions reported for both.
(Classical v2 baselines started 19:15 with `--odometry rigid`: `scripts/run_baselines_v2.sh`.)

**SIMULATOR VERSION CHANGE "bounded map localisation" (simulator v3; Can, 2026-12-07; written before any code).**
Reason: `reports/lidar_demo/sem_course/baselines_v2/ODOMETRY_V2_FINDINGS.md`. In v2 every map-placed quantity goes through
the drifting odometry belief (1-4 m lateral at L3 / L4 near the goal). Placing the goal line through the true pose turns 88
of 91 (a) w12 L3 / L4 exits into successes. On Juno the goal and stop lines come from perception (last year: road-centre
segmentation) or from map + RTK (planned); neither drifts with distance driven. v3 = option (A) of the findings: two
believed poses.
- *Odometry:* the v2 rigid model, per-level noise unchanged (`belief`, `obs.pose_odom`). Used for every odometry-frame
  quantity: near-field circle memory, kept plans, (c)'s edge memory and tracker, the controller between scans.
- *Map localisation (new):* a separate believed pose (`map_pose`) for everything placed from the map: the goal line, the
  stop line, `ego_state` (lateral offset and heading relative to the track), and the track-direction fallback path.
  `map_pose` = the true pose displaced in the track frame (along-track, lateral; heading added) by a per-episode constant
  offset, drawn once per episode, plus per-scan Gaussian jitter at 1/3 of the offset sigmas (drawn once per replan;
  between replans the last value is held). The offset and jitter come from their own random stream, so the odometry and
  scan draws are unchanged. All values are *assumptions until measured on Juno*.

  | level | offset sigma: lateral | along-track | heading |
  |---|---|---|---|
  | L0 | 0 | 0 | 0 |
  | L1 | 0.05 m | 0.10 m | 0.5 deg |
  | L2 | 0.10 m | 0.20 m | 1.0 deg |
  | L3 | 0.20 m | 0.40 m | 1.5 deg |
  | L4 | 0.30 m | 0.60 m | 2.0 deg |

  The track-direction fallback path is placed from `map_pose` (parallel to the centreline at the map-localised lateral
  offset) and expressed in the odometry frame through the car frame, so the controller still follows it with the odometry
  belief.
- *Flags:* `--odometry {additive, rigid}` stays. New `--maploc {odom, bounded}`: `odom` = v2 behaviour (map quantities
  through the odometry belief), `bounded` = v3. `run_episode_sem` and `closed_loop.run_episode` take `maploc` likewise.
  Every row records `odometry` and `maploc`. Old job tuples without the field mean `odom`. The library default stays
  `odom` (every existing caller unchanged); the `eval_corridor.py` default becomes `bounded` (v3 is the current
  simulator), as `--odometry` defaults to `rigid`. Simulator labels: v1 = additive + odom, v2 = rigid + odom,
  v3 = rigid + bounded.
- *Tests (before any run):*
  1. With zero map-localisation error, v3 equals v2 with the goal line through the true pose: the
     ODOMETRY_V2_FINDINGS counterfactual is reproduced on a few rows. (a) reads no `ego_state`, but the stop line and the
     fallback also move to the true pose, so exact identity is expected only where they do not bind; reported per row.
  2. The map error stays bounded over a 40 m drive (no growth with distance).
  3. `--maploc odom` reproduces v2 rows exactly.
  4. v1 still reproduces R1.
- *Plan (nothing runs before Can's go):*
  1. Re-run the classical baselines (a), (a)+filter, (c) at w12 and w14 on v3.
  2. Then the equivalence gate (`goalflow_juno` vs `goalflow_juno_fast`, 50 episodes, criteria as pre-registered above)
     on v3.
  3. Then the GoalFlow reference with `goalflow_juno_fast` (B_best, w12 and w14) on v3.

  v1 and v2 results stay as labelled references; the REVISED Slot 1 rule applies to the v3 GoalFlow reference.
- *Training data:* GoalFlow's BEV goal line (raster channel 5) and its ego vector come from the map pose. The next
  training-data generation must use v3 explicitly (`--odometry rigid --maploc bounded`).

**"No standing still" variants (Can, 2026-12-07; exploratory, simulator only; written before any code).** Reported, not
used for any pre-registered decision. Runs after the v3 GoalFlow reference (step 5 of the v3 plan).
- *Rule.* Apart from the mandatory stop at the stop line (unchanged: target the stop, hold 1.0 s, resume), the car may
  not stand still by choice. If no candidate passes the safety filter, the planner does not brake. It returns the
  *least-bad* candidate at the slow speed (4 km/h, as `slow_not_stop`; the simulator treats it as slow mode):
  - the candidate with the largest observed clearance to the filter circles (box-to-circle-surface distance along the
    executed path, as the filter measures it);
  - among candidates that do not cross the observed edge (densified edge points, margin 0 m);
  - ties go to the current score.
- *Emergency floor (fixed).*
  - The planner brakes if the least-bad candidate's observed clearance is < 0.05 m, or if no candidate avoids the
    observed edge.
  - The simulator's emergency check (followed path vs observed circles inside the stopping distance at the current
    speed, `SemConfig.margin` = 0.12 m for every other planner) uses 0.05 m for these variants, so a creep path is not
    braked by the 0.12 m check it was chosen to undercut.
  - After an emergency brake the car resumes creeping as soon as a candidate clears the floor (every scan re-decides).
- *Unchanged.* The 30 s stationary rule. Collisions end the episode as before.
- *Variants.* Planner flag `nostall`, default off; existing variants unchanged.
  - `goalflow_juno_fast_nostall` = goalflow_juno_fast + nostall: the least-bad choice is over GoalFlow's 126 candidates.
  - `observed_stubfix_filter_nostall` = (a)+filter + nostall. (a) yields one path, so the rule applies to it: if the
    filter rejects (a)'s path, the car drives it at 4 km/h if its observed clearance is >= 0.05 m and it does not
    cross the observed edge, else brakes. When (a) itself finds no path, slow_not_stop already keeps following the last
    accepted plan at 4 km/h, now with the 0.05 m emergency check.
- *Tests (before any run).*
  1. Flag off is identical to the base variants: GoalFlow on the 216 recorded scans, (a)+filter on a few recorded
     episodes.
  2. Scripted phantom: the filter rejects every candidate because of a phantom circle; the car creeps and passes once
     the phantom clears.
  3. Scripted real pin dead ahead: the emergency floor brakes, no collision.
- *Runs (exploratory).*
  - Dev seeds 800000-800499 x L0-L4, w12 and w14, simulator v3, both variants, setting E for GoalFlow.
  - Compared with the v3 references on the same seeds: success, collisions, stalls and exits per level, McNemar per
    level (variant vs reference).
  - Every collision replayed with its cause: creep decision or not, which circle and pin, true vs observed clearance.
  - How many of the reference's false-alarm stalls become successes, and how many truly-blocked stalls become
    collisions or exits.
- *REVISION (Can, 2026-12-07, before any code; replaces "Emergency floor" and the stop-line clause above).* The car
  never brakes to a standstill (inside the course, at the goal line, or after it). It only lowers its speed to 4 km/h. Reasons (Can):
  Juno's safety driver stops the car in real time if a crash is imminent, so the planner needs no emergency stop; and
  Juno has a combustion engine that chokes below 4 km/h, so 4 km/h is the floor, not an arbitrary value. Therefore, for
  these variants:
  - no emergency floor and no planner brake: when no candidate passes the filter, the least-bad candidate is driven at
    4 km/h whatever its clearance (largest observed clearance among candidates not crossing the observed edge; if every
    candidate crosses the observed edge, the largest-clearance candidate overall; ties go to the current score);
  - the simulator's emergency check is off and speed never goes below 4 km/h before the goal line (light braking down
    to 4 km/h as in slow_not_stop is allowed; braking to a standstill is not);
  - no stop at the stop line (the car passes it at its current speed, at least 4 km/h);
  - no stop at the goal line either (Can, 2026-12-07, addendum): in the competition the car must finish the rest of the
    track after the obstacle course, so it keeps driving at >= 4 km/h; the simulator ends the episode as a success when
    the car crosses the goal line, so nothing after the goal line is simulated;
  - a contact with a pin is a collision and ends the episode (it stands for a safety-driver intervention); the 30 s
    stationary rule can no longer trigger.

  Tests 1 (flag off identical) and 2 (phantom: the car creeps and passes) unchanged. Test 3 becomes: a scripted real
  pin dead ahead -> the car never stops; it keeps driving at >= 4 km/h on the largest-clearance candidate, and the
  outcome (pass or collision) is reported.

**STEP 5 (final plan, Can 2026-12-07; written before any code; supersedes the "No standing still" entry and its
REVISION / addendum above, 2cf1b1e / 2aa87b3): never-stop GoalFlow + handover + composite score + decision-scan
logging.** Simulator only, exploratory; nothing is adopted into any planner variant without Can's go. Runs after steps
1-4 of the v3 plan.
*Real-car context (Can):* on Juno, GoalFlow drives only the obstacle sector; after it, control switches to the
TwinLiteNet road-centre mode, which does the stop at the stop line. The engine can't run below 4 km/h; a safety driver
is on board. In the simulator GoalFlow is deliberately allowed to crash, to collect failure data.
- *Never-stop rule.* Before the handover the car never brakes to a standstill. If no candidate passes the safety
  filter it drives the least-bad candidate at the minimum speed of 4 km/h:
  - least-bad = the largest observed clearance to the filter circles (box to circle surface along the executed path),
    among candidates not crossing the observed edge (densified edge points, margin 0 m);
  - if every candidate crosses the observed edge: the largest-clearance candidate overall;
  - ties go to the current score.

  No emergency floor, and the simulator's emergency check is off before the handover. This is a **simulator-only**
  choice for collecting crash data. On the car the hard safety filter and the emergency stop stay, and any never-stop
  behaviour on the car needs Can's explicit go.
- *Handover.* GoalFlow drives until both hold:
  - no bollard-class circle is ahead within 8 m (current scan and near-field memory, ego x > 0) for 5 consecutive scans;
  - the car is past the last remembered pin (every remembered pin at ego x < 0).

  Then a road-centre follower takes over: pure pursuit on the track centreline placed through the v3 map-localisation
  pose, under the current speed policy (`slow_not_stop` bands), stopping within the 3.5 m stop-line window (the existing
  stop-line behaviour; the follower brakes for the stop line only). Hand back to GoalFlow if a bollard-class circle
  reappears ahead within 8 m. Values fixed now; they are assumptions until tuned on the car.
- *Success* for the step-5 variants = the full task: obstacle sector without collision or exit, handover, stop within
  3.5 m, goal reached. That makes it comparable with the references.
- *Composite run score* (fixed, never tunable): collision -100, exit -50, stall (30 s rule) -20, success +1; any other
  outcome (e.g. timeout) 0. Reported next to success from now on. The stall term can't trigger for the never-stop
  variants before the handover, but it still applies to the references.
- *Variants* (flags `nostall`, `handover`, default off; existing variants unchanged):
  - `goalflow_juno_fast_nostall` (`goalflow_juno_nostall` if the equivalence gate failed);
  - `observed_stubfix_filter_nostall` = (a)+filter with the same never-stop rule (applied to (a)'s single path: rejected
    by the filter -> driven at 4 km/h anyway, unless it crosses the observed edge and the previous accepted path does
    not) and the same handover.
- *Tests (before any run).*
  1. Flags off: identical to the base variants on the 216 recorded scans and a few recorded episodes.
  2. A scripted phantom circle makes the filter reject everything: the car creeps at 4 km/h and passes once the
     phantom clears.
  3. A scripted course with a pin occluded until 6 m: no premature handover (memory / hand-back covers it).
  4. A clean sector: the handover fires once and the follower stops within 3.5 m.
- *Runs.* Dev seeds 800000-800499 x L0-L4, w12 and w14, both variants, simulator v3, setting E for GoalFlow.
- *Logging.*
  - Per episode: handover position, distance past the last true pin, premature handovers (a true pin still ahead
    within 8 m at handover), hand-backs, and any collision or exit after the handover (attributed to the follower).
  - Decision scans (every scan before the handover): the candidate set (executed paths) and per-candidate observed
    features: clearance to circles and to the observed edge, curvature, goal score, progress, chosen or not. True
    clearances are logged for diagnostics only. The chosen candidate gets an outcome label within the next 3 s of
    driving: collision / exit / fine. Stored per run as npz, git-ignored, with a committed schema note.
- *Report* vs the v3 references on the same seeds, per level:
  - success, composite score, collisions, exits, stalls; McNemar per level;
  - every collision replayed with its cause: creep decision or not, which circle and pin, true vs observed clearance;
  - reference false-alarm stalls that became successes, and truly-blocked stalls that became collisions or exits;
  - handover statistics; failure-labelled scans by type and level.
- *Supervision* (steps 5, 5b, 6):
  - a read-only Sonnet monitor subagent checks every ~15 min during runs (progress vs ETA, log errors, dead workers,
    CPU idle >= 5%, RAM, anomalies);
  - a fresh read-only Sonnet verifier recomputes the headline numbers from the raw files and checks compliance with
    this entry before the report; a mismatch blocks the report.
  - Both get the project rules: simulator only, never actuate the car, public repo, test seeds never used.
- *Queued after step 5 (each gets its own DEVIATIONS entry before code):*
  - 5b: an offline failure-risk critic on the step-5 decision scans (observed inputs only, split by seed).
  - 6: Optuna weight tuning on the composite score, with **tuning seeds 920000-920199 and confirmation seeds
    930000-930199 (new ranges)**; test seeds untouched; dev seeds reserved for slot comparisons.

**SELECTION STUDY (Can, 2026-12-07; step 3 of the v3 plan; rule and set-A list written before running).** A read-only,
offline study of likelihood-based path selection. No planner change, no closed-loop run, no change to goalflow_juno or
the v3 work. `scripts/selection_study.py` implements the variants as overrides next to the real `GoalFlow.plan` call
(like the latency test) and runs at nice 19 with 5 workers.
- **The scans are recorded simulator-v1 scans** (course v1; R1 / R2 / R7: additive odometry, map through odometry).
  - Each episode is replayed with its run's exact settings (`diagnose_goalflow_run.replay`) and must reproduce its row
    (outcome, time, replans); a replay that doesn't is excluded and counted.
  - At each selected scan the variants are computed after the real call, from the same seed
    (`seed * 1_000_003 + k`). The torch CPU and MPS random states are saved and restored around them, so the episode is
    unchanged.
  - Check on every scan: the recomputed samples equal the planner's, and S0 (circle mask) equals the planner's choice.
- **Variants** (the same 126 samples per scan, M = 128, goal_K = 3, Mk = 42; the same per-scan seed):
  - S0: the current score: -l1 minmax(goal distance) + l2 minmax(progress) + l4 minmax(goal score) + edge critic
    (l1 1, l2 0.5, l4 1, edge_w as run).
  - S1: raw goal log-probability of the candidate's own goal (log_softmax(dis) + logsigmoid(dac), not normalised);
    within a goal group, ties go to the smaller endpoint-to-goal distance. No edge critic, no progress.
  - S2: S1 + lambda log(sample density in the goal group). Gaussian kernel over the executed paths; distance = mean
    point distance; bandwidth = median pairwise distance in the group; lambda = 1.
  - S3: S2 + l2 minmax(progress), l2 = 0.5.
  - G2: S2 with distinct goals: diverse_goals without the goal_floor cut (up to 3 goals >= goal_sep 1.5 m apart, best
    first), 42 samples per goal, new samples drawn from the same per-scan seed.
- **Masks**, applied before ranking; no survivor = brake (counted):
  - (i) circle filter (the planner's circles, margin 0.12 m);
  - (ii) circle filter + observed-edge hard check (the footprint along the executed path must not contain a densified
    observed edge point, margin 0 m).
- **Scan sets.**
  - A: 500 plan scans from R1 successful feasible episodes. 20 episodes per level, drawn at random with rng seed
    20261208, x 5 random "plan"-trigger scan indices each (list below).
  - B: the 32 class (ii) exits of R1 + R2 + R7 (14 / 7 / 11), at the decision scan (the last plan call).
  - C: the 65 real-pin stalls of R1 (fit_diag group `stall_real_pin`): the last 10 plan scans before the first brake of
    the stall's terminal brake run. One stall ends on plan calls; for it the last brake run before those is used.
- **Teacher reference.** The privileged lattice teacher (as the training data), planned from the true state at that scan
  and tracked by pure pursuit. It is resampled at the 16 distance stations over 12 m, the training targets'
  definition, in the ego frame. ADE = mean distance between the chosen executed path and the teacher's, over the 16
  stations. If the teacher brakes, there is no ADE (counted).
- **Metrics** per variant x mask x set:
  - share of scans where the choice differs from S0 (same mask);
  - ADE to the teacher (median, p90);
  - true min clearance to the nearest true pin (p5, median; box to circle along the densified chosen path);
  - chosen path crosses the TRUE edge (count; footprint corners beyond the half-width) and the observed edge (count);
  - raw path curvature-feasible (share);
  - brake rate;
  - G2: distinct goals per scan, before vs after.
- **Pre-registered rule.** A variant (per mask, against S0 with the same mask) qualifies for a pilot only if, on set A:
  - median ADE is not worse than S0;
  - p5 true-pin clearance is not lower than S0 by more than 0.02 m;
  - the brake rate rises by at most 1 percentage point;
  - AND on set B it has fewer chosen paths crossing the true edge than S0.

  Among qualifiers, the lowest set-A median ADE is picked; ties go S1 < S2 < S3 < G2, then mask (i) < (ii). All variants
  are reported. Output: `goalflow_eval/SELECTION_STUDY.md` (tables per set, a paragraph per variant),
  `SELECTION_STUDY.json`, and 3 set-B contact sheets where S0 and the selected variant differ.
- **Set-A scan list** (R1 = seed 0 B_best w12; "seed: plan-call indices", 0-based over the episode's plan calls):
  - L0: 800036: 53 73 148 174 198; 800067: 12 64 70 135 151; 800072: 40 44 110 138 156; 800081: 60 87 142 167 229; 800135: 33 64 116 167 197; 800147: 17 106 132 162 203; 800189: 26 100 171 215 220; 800190: 2 9 21 26 85; 800195: 24 130 179 219 244; 800196: 35 58 68 129 185; 800220: 92 118 187 189 226; 800251: 6 44 55 61 62; 800314: 36 83 86 98 198; 800331: 104 115 162 204 215; 800348: 24 91 97 108 196; 800375: 25 103 162 176 177; 800431: 38 108 122 156 227; 800442: 2 63 65 102 185; 800447: 10 13 16 88 112; 800493: 41 56 115 143 208.
  - L1: 800003: 5 173 199 204 235; 800008: 67 122 190 210 215; 800023: 73 98 121 131 216; 800025: 70 81 87 149 220; 800044: 17 29 56 137 199; 800196: 24 67 94 187 216; 800238: 56 80 156 180 183; 800240: 74 143 164 184 191; 800246: 81 141 146 152 187; 800255: 9 56 65 180 221; 800283: 21 23 58 224 227; 800313: 92 109 159 217 218; 800320: 40 59 154 162 173; 800333: 53 88 131 174 183; 800335: 9 41 49 165 194; 800352: 74 77 122 137 177; 800354: 123 159 172 177 227; 800356: 102 120 132 136 240; 800452: 1 30 39 111 175; 800495: 32 49 112 180 200.
  - L2: 800009: 18 55 75 156 171; 800033: 88 90 162 184 192; 800048: 13 25 91 97 185; 800070: 28 82 100 134 213; 800076: 26 30 92 109 185; 800086: 35 41 161 171 221; 800109: 8 13 49 136 204; 800111: 1 61 116 133 168; 800175: 32 76 80 136 152; 800241: 48 68 120 124 177; 800250: 18 59 81 176 216; 800269: 51 69 83 177 211; 800333: 42 46 51 126 140; 800351: 6 60 89 152 218; 800418: 27 37 146 185 191; 800431: 52 123 153 183 190; 800439: 3 70 105 147 178; 800442: 68 180 208 216 221; 800479: 69 167 169 191 210; 800491: 64 108 141 143 161.
  - L3: 800027: 67 93 106 138 175; 800035: 42 84 95 122 197; 800046: 59 83 104 158 168; 800087: 11 92 126 215 219; 800126: 72 130 162 173 199; 800128: 11 40 44 58 158; 800145: 6 101 118 128 166; 800146: 16 30 102 104 219; 800153: 31 56 59 66 211; 800157: 52 64 102 115 161; 800179: 17 58 76 144 172; 800216: 3 149 179 188 208; 800224: 43 58 183 203 227; 800239: 3 33 52 171 215; 800288: 92 140 142 176 199; 800305: 32 50 61 101 225; 800307: 22 84 140 185 213; 800401: 26 28 102 179 240; 800405: 72 112 130 146 148; 800436: 42 71 103 154 175.
  - L4: 800014: 98 130 156 170 216; 800064: 45 47 87 118 177; 800104: 41 42 64 100 132; 800154: 13 39 121 185 219; 800181: 12 26 140 178 193; 800194: 0 99 111 163 199; 800236: 20 41 43 53 100; 800293: 9 29 30 134 147; 800308: 4 23 116 184 235; 800321: 27 30 52 133 176; 800325: 22 38 112 183 185; 800330: 29 54 99 171 192; 800331: 68 127 155 185 197; 800334: 71 103 133 181 205; 800342: 12 72 79 152 175; 800345: 10 68 102 159 226; 800379: 0 18 79 175 206; 800401: 14 60 89 98 224; 800448: 112 116 155 166 175; 800494: 82 128 132 171 193.

**STEP 6 REPLACED: autoresearch-style selection loop (Can, 2026-12-07; written before any code).** Replaces the Optuna
weight-tuning protocol of step 6 (no Optuna, no package change). Modelled on Karpathy's "autoresearch": a fixed
evaluation harness, one editable file, a human-written `program.md`, a fixed budget per experiment, keep only
improvements. Runs after steps 5 and 5b. Simulator only; nothing is adopted into any planner variant without Can's go.
- *Branch.* `autoresearch/selection`, off `feature/lidar-sim-demo` at the time of setup. Experiments are commits on
  this branch; a rejected experiment is undone with `git revert` (no force-push, no history rewrite).
- *Fixed harness (immutable).* `scripts/ar_eval.py`:
  - simulator v3 (`--odometry rigid --maploc bounded`), tuning seeds 920000-920199;
  - the composite score (collision -100, exit -50, stall -20, success +1, other 0);
  - the safety filter, the observed-edge hard check, the handover rules of step 5.

  Its SHA-256 is recorded at setup in `autoresearch/HARNESS_SHA256`. Every experiment checks it first and aborts if it
  changed.
- *The one editable file.* `src/gfsem/planners/selection.py`: candidate scoring and selection only. That covers the
  weights, the use of the 5b failure-risk critic, goal handling, tie-breaks, and the creep choice within 4-5 km/h.
  - `goalflow_juno_fast_nostall` calls it. With the default contents it reproduces the current behaviour exactly; a
    test runs on the 216 recorded scans and on a few recorded step-5 episodes.
  - Nothing else may change: no planner, simulator, harness, model, test or data file.
- *program.md.* Written by the main session from this entry: goal, rules, allowed changes, budget. **Can reviews it
  before the loop starts.**
- *Budget per experiment (fixed).*
  - Stage 1, offline: the new selection is applied to the logged step-5 decision scans (seconds). The score is the
    composite score's analogue on the logged candidates: the chosen candidate's outcome label (collision -100, exit
    -50, fine +1) summed over scans.
  - Stage 2, closed loop, only if stage 1 beats the current best's stage-1 score: 100 tuning episodes (seeds
    920000-920019 x L0-L4, w12, fast variant, setting E).
  - **KEPT** only if the stage-2 composite score beats the current best AND its collisions are <= the current best's.
    Otherwise the experiment is reverted.
  - The starting "current best" is the default `selection.py`, run once through both stages before the first
    experiment.
- *Log.* `autoresearch/results.tsv`, one line per experiment, kept or not: id, idea in one line, offline score,
  closed-loop score, collisions, exits, kept (yes / no), commit.
- *Roles (subagents, model sonnet).*
  - Researcher: runs the loop and proposes and implements one idea per experiment, in `selection.py` only. At most 50
    experiments per night, then it stops.
  - Verifier (fresh context, read-only), for every KEPT experiment: checks the harness SHA-256, checks that only
    `selection.py` changed (diff against the previous best), and recomputes the stage-2 numbers from the raw files. A
    mismatch reverts the experiment.
  - Monitor (read-only): as in step 5, during long runs.
  - Main session, after the loop: runs the best kept version **once** on the confirmation seeds 930000-930199 (all
    levels, w12, fast variant) vs the untuned variant on the same seeds. Accepted only if the composite score improves
    AND collisions do not increase. Then writes `AUTORESEARCH_REPORT.md`: results.tsv summary, kept ideas, the
    confirmation result, the verdict.
- *Rules for all three subagents.* Simulator only; never actuate the car; public repo (no names, credentials or local
  paths); test seeds never used; dev seeds untouched; no edits outside `selection.py`.
- *Open points for Can (flagged, not decided).*
  1. Stage 1 can only score re-ranking ideas, because the logged candidate sets are fixed. Ideas that change candidate
     generation (goal handling, number of goals, sampling) have no offline score. Options: they skip stage 1 and go
     straight to stage 2 (counting against the 50), or they are not allowed.
  2. Selection bias: 50 tries against the same 100 episodes will keep some improvements that are noise (one collision
     moves the score by 100). The confirmation run guards against this. A minimum margin for KEEP (e.g. beat the best
     by >= 5 points) would reduce false keeps; not added.
  3. Time: stage 2 is about 15 min (about 400 episodes/h), so 50 experiments that all reach stage 2 take about 12.5 h,
     more than a night. Stage 1 filters most.
  4. Step 5 (and so the logged decision scans and the harness's handover rules) is on hold pending course v2. If
     course v2 is approved, the harness uses the course v2 preset.

**COURSE LABEL (Can, 2026-12-07).** Every sem_course result so far (December baselines, R1-R12, v2 and v3 baselines,
the running v3 chain, the equivalence gate, the selection study and the v3 GoalFlow reference) is **"course v1"
(mid-sector stop line, fixed goal line, LiDAR edges)**. The running chain finishes unchanged under this label. **Step 5
(never-stop + handover) is on hold** until course v2 is decided: its handover cannot fire before a mid-sector stop line
(`baselines_v3/POST_STOP_NOTE.md`).

**COURSE V2 PROPOSAL (DRAFT, Can 2026-12-07; approved with values: see COURSE V2 FINAL SPEC below, which supersedes it).** Corrections from the
real competition:
- there is no stop line inside the obstacle sector; the real stop line with the stop sign comes much later, in the
  road-centre mode's part;
- there is no goal line across the track; the obstacle area ends and the road continues between white edge lines;
- the edges are mostly painted white lines (LiDAR barely sees paint; the camera detects them), sometimes cones.

*Rules check (Chapter IV 2026 v1.1 of 26/11/2025; Chapter II Poland 2026, Silesia Ring, 24-28 June 2026; read
2026-12-07 from copies Can supplied).*
- **Chapter IV, layout.**
  - Art. 406b: the challenge area is marked by a start line and a finish line spanning the track width.
  - Art. 406c: **one stop line at a fixed location between start and finish**.
  - Art. 406d: static obstacles, which may be moved between attempts.
  - Art. 406e: edge = a white line (as in motorsport), racing curbs or a transition to grass; traffic cones or barriers
    where the white line is not clear.
- **Chapter IV, markings (Art. 408).**
  - Start and finish lines: 0.15 m yellow. Stop line: 0.15 m orange, spanning the track.
  - Boundaries: solid white line, visual road-edge markers, inflatable protection or cones where necessary.
  - Track exits: broken white line with orange cones.
  - Stop sign: red octagon on a yellow board, 0.5-1 m above the track.
  - Obstacle: blue inflatable pin, 1.10 m high, 0.45 m diameter.
- **Chapter IV, validity (Art. 407).**
  - 407b: the vehicle waits behind the start line; 407d: the attempt begins when the whole body crosses it.
  - 407e: no contact with obstacles or barriers; a complete stop within 3.5 m of each stop line; stay entirely within the
    boundaries; fully cross the finish line within the maximum time; autonomous from the front crossing the start line
    to the rear crossing the finish.
  - 407f: stationary for more than 30 s = invalid.
- **Chapter IV, other.** Art. 409: track characteristics and time limits are in Chapter II. Art. 415: ranking by
  efficiency, then by sectors completed; an efficiency score needs all sectors.
- **Chapter II.**
  - Art. 238: **maximum 8 min for 1.30 km**, i.e. an average of at least 2.71 m/s = 9.75 km/h.
  - Art. 240: **3 sectors; "the vehicle should continue through all sectors continuously, stopping only at the
    designated stop line"**.
  - Art. 242: the safety driver may stop the car manually after the rear crosses the finish line.
- **Chapter II track map (Art. 240).** The "Obstacle Avoidance" zone lies on the final straight in sector 3; the finish
  line is at the end of that straight. A rough estimate, scaling the drawn lap to 1.30 km (+-50%): the zone is
  ~80-120 m long and ends ~60-90 m before the finish line (the marked zone, not the pinned stretch; see 2 below). The map
  does not show the stop line.
- **Not specified anywhere:** the number of pins, the length of the obstacle area (beyond the map), the track width, and
  the stop line's position.
- **Consequences for this draft.**
  1. A finish line spanning the track does exist, after the obstacle zone, but not right after the pins. A receding goal
     inside the zone is still the right planner input; the episode ends at the stop line or the finish.
  2. **Sector length decided (Can, 2026-12-07, final): the pinned stretch is 25-30 m with 8-12 pins.** The ~100 m
     "Obstacle Avoidance" box on the map is not the pinned stretch.
  3. Never standing still except at the stop line is a rule (Art. 240), not only a simulator choice. On the car the
     safety filter and the emergency stop stay (Can).
  4. **Time limit vs Juno's speed band:** 1.30 km in 8 min needs >= 9.75 km/h on average. Juno's 6-8 km/h band would
     take 9.8-13 min, so the attempt would be invalid under Art. 238 unless the speed is raised on the road parts. This
     is outside the simulator's scope but decides the speed policy. Flagged to Can.

*Proposed course v2 (simulator).*
- **Layout.** On the car: about 2/3 normal road (road-centre mode), then the obstacle sector, then about 50 m of road to
  the stop line. In the simulator:
  - an approach of 15-20 m (uniform) before the first pin, driven by the road-centre follower;
  - the obstacle sector (final, Can): length uniform 25-30 m, 8-12 pins (uniform, not scaled with the length), and
    today's placement rules (rows / scatter / wall, door rule, edge keep-out, oracle
    feasibility);
  - then 30-70 m (uniform) of road to the stop line, with the stop sign (post + board as today).
  - The track continues 10 m past the stop line. Curvature: today's track model (straight or constant curvature)
    over the whole length.
- **Entry.**
  - The car arrives driving at the nominal speed band, not from a standing start.
  - Lateral offset ~ N(0, 0.35 m), clipped to +-0.7 m from the centre; heading error ~ N(0, 2 deg), clipped to +-5 deg.
  - Own random stream: `default_rng([seed, 5])`.
- **Entry handover (road mode -> obstacle planner).**
  - Fires when a bollard-class circle is detected ahead within 8 m (current scan) on 2 consecutive scans.
  - Mirrors the exit trigger; it is debounced so that a single false cluster doesn't take control.
  - The obstacle planner gets the near-field memory from then on.
- **Goal: receding, no goal line.**
  - The obstacle planners get a short segment across the road at a fixed arc distance ahead of the car (12 m, the
    GoalFlow horizon), with half-length = the track half-width minus 0.5 m.
  - It is placed from the v3 map pose and goes in the same input slot as today's goal line (`goal_line`, endpoints
    right / left; GoalFlow raster channel 5).
  - It is recomputed every scan, so it never leaves the road and has no endpoints at the edges to snap to.
- **Exit handover (obstacle planner -> road-centre follower).**
  - Fires when no bollard-class circle is ahead within 8 m (current scan and memory, ego x > 0) for 5 consecutive
    scans AND the car is past the last remembered pin.
  - Hand back if a bollard reappears ahead within 8 m.
  - The follower is pure pursuit on the track centreline placed through the v3 map pose. It drives under the speed
    policy to the stop line and stops within 3.5 m: target 1.0 m before the line, hold 1.0 s. The episode ends after
    the hold.
- **Edges: camera model from Juno's ZED 2i** (Can, 2026-12-07; AD-SEM `dev` as described by Can at 03c7bf8; intrinsics
  and mount checked read-only on the local AD-SEM `origin/dev` 287ffca). Painted white lines are seen by the camera
  only; the LiDAR doesn't see paint.
  - *Sensor.* ZED 2i left camera, HD720 1280 x 720, 30 fps grab; fx 532.655, fy 532.595, cx 621.155, cy 349.68
    (distortion ignored: rectified image). The edge is the boundary of the TwinLiteNet+ road mask projected to the
    ground by a flat-ground homography (the BEV), as AD-SEM's road-centre pipeline does.
  - *Mount.* `base_link -> zed_camera_link` = (+1.1, 0, +1.0) m, no rotation (pitch 0). **Where base_link is on Juno**
    (Can, 2026-12-07): to the left of the car, about 0.4 m from the front axle. The simulator's reference is the rear
    axle (wheelbase 1.60 m; front overhang 0.64 m assumed, not measured).
    - If base_link is 0.4 m *behind* the front axle: base_link x = 1.20 m and the camera x = 2.30 m from the rear
      axle, about 0.06 m ahead of the assumed front bumper (2.24 m). If 0.4 m *ahead*: camera x = 3.10 m, 0.86 m past
      the bumper, implausible. The draft assumes behind: **camera at x = 2.30 m from the rear axle**.
    - The camera shares base_link's lateral offset (y = 0 in the transform), so it sits **left of the centreline by
      base_link's offset** (value open). Height 1.0 m above base_link: base_link's height (ground or axle) is open.
    - The derived numbers below assume the camera height above the ground h = 1.0 m and lateral offset 0. A left offset
      e shifts the visible-edge distances: the left edge enters view (|y| - e) x 0.86 earlier, the right edge
      (|y| + e) x 0.86 later.
  - *Field of view (derived).* Horizontal 49.4 deg left / 51.0 deg right of the axis; vertical 34.8 deg below the axis.
    - The ground is visible from 1.44 m ahead of the camera (2.54 m ahead of base_link).
    - An edge at |y| m enters the image at camera x >= |y| / tan(49.4 deg) = 0.86 |y|. With the car centred: 5.2 m on
      w12, 6.0 m on w14.
    - So **the edges beside the car and up to ~5-6 m ahead are out of view**. The planners need edge memory (as
      today's `edge_memory`), or the map.
  - *Range.* Detections from the near limit to 12 m ahead of the camera. The BEV is calibrated at 7.5 m and 10 m
    (`bev_matrix.npz` rows `y_7_5`, `y_10`); beyond 10 m it is extrapolated. Depth max 20 m is irrelevant for paint.
  - *Noise (derived, per detected edge point).*
    - Boundary pixel noise sigma 2 px (estimate) gives:
      - along-range error 2 x^2 / (fy h): 0.09 m at 5 m, 0.21 m at 7.5 m, 0.38 m at 10 m;
      - lateral error 2 x / fx: 0.02 / 0.03 / 0.04 m.
    - Attitude: the flat-ground homography assumes pitch 0 and roll 0. A per-frame pitch error delta (vibration, braking
      squat, road slope) scales the projected distance by about (1 + x delta / h), so a lateral edge at y shifts by
      about y x delta / h. With a 0.5 deg pitch error: 0.26 m at x 5 m, 0.39 m at 7.5 m, 0.52 m at 10 m for y = 6 m.
      Model it as a per-frame pitch sigma 0.3 deg and roll sigma 0.3 deg plus a per-episode bias sigma 0.2 deg
      (estimates; Juno's attitude spread unmeasured). It is applied as a real re-projection of the true line points, so
      the error grows with x^2 as on the car.
  - *Occlusion.* A pin between the camera and the line hides the line behind it (a ray test from the camera to each
    line point against the pin circles, 0.225 m).
  - *Dropouts (estimates).* Each 1 m line segment missing with p = 0.1 per frame (worn paint, glare), and a whole side
    missing with p = 0.02 per frame (segmentation failure).
  - *Rate and latency (estimates, to be measured on the Orin).* Segmentation at 10 Hz (the scan rate), 0.1 s latency.
  - *Option:* cone edge markers (Art. 406e / 408b-c, "where the white line is not clear", and at track exits) in 30% of
    scenes, placed as today and visible to the LiDAR and as cones.
  - The camera's depth also sees the pins (AD-SEM's Nav2 costmap uses the ZED point cloud: obstacle height 0.8-1.5 m,
    range 0.5-15 m, ~5 Hz). It is not modelled: pins stay LiDAR-only, as today, unless Can wants camera depth as a
    second obstacle source.
- **Success** = the obstacle sector without collision or exit, both handovers, and a stop within 3.5 m of the stop
  line. Composite score as in step 5 (collision -100, exit -50, stall -20, success +1). The 30 s stationary rule
  applies; the time limit scales with the length (120 s + 2 s per metre over 45 m).
- **Simulator errors:** v3 (rigid odometry, bounded map localisation). It is a new preset, `sem_course_v2_w12 / _w14`;
  course v1 presets stay unchanged and reproducible.
- **Seeds:** same split ranges (train 100000+, val, dev 800000-800499, test 500000-500499). The course v2 layouts are a
  new draw, so course v1 and course v2 results are not paired by seed.

*What changes per planner.*
- **(a) observed_stubfix:**
  - The corridor end logic snaps to the goal line's endpoints. With the receding segment it targets the segment
    instead. This removes the goal-line-corner exits (800112 / 800116 / 800283) by construction.
  - The goal-cut guard and "no edges" brake need re-checking with camera edges (sparser, noisier, dropouts).
- **(a)+filter:** as (a). Its filter circles and memory are unchanged; it gets the same handovers.
- **(c) observed_l3_noedge:** as (a) for the goal. It doesn't use edges, so the camera model only affects the exit
  check.
- **GoalFlow:**
  - Raster channel 5 (goal) becomes the receding segment. The edge channels come from the camera model.
  - The edge channels then show only the camera's view (from ~5-6 m ahead) plus memory.
  - The ego vector: speed and steer are unchanged; any goal-relative entry is recomputed from the receding goal.
  - The training data must be regenerated: teacher on course v2, v3 errors, receding goal, camera edges, rolling entry.
    Course v1 checkpoints are out of distribution on course v2 (different goal channel), so a course v2 comparison
    needs the retrained model.
- **Teacher (privileged lattice):** it plans to the receding segment and uses true edges and pins. It drives the
  obstacle sector only; the follower drives the road.

*What has to be re-run / retrained.*
- Classical baselines (a), (a)+filter, (c) on course v2, w12 and w14, dev seeds x L0-L4 (6 configs), compared with
  course v1 only descriptively (not paired).
- GoalFlow: the next training round with the validation fix, v3 errors and course v2 data. Then the reference run (w12,
  w14) and, if needed, the equivalence gate for the fast backend on the new inputs.
- The selection study and failure-risk critic (5b) are re-done on course v2 decision scans if pursued.

*Never-stop (step 5) and the handover on course v2.*
- The step-5 design fits course v2 directly. The never-stop variants (sim only) apply between the entry and exit
  handovers; the follower does the stop at the real stop line.
- Step 5 success (sector clean, handovers, stop within 3.5 m) = course v2 success.
- Logging as in step 5, plus the entry-handover position.
- Step 5 runs on course v2 after the classical course v2 baselines and the retrained GoalFlow, and is re-registered
  then.

*Expected run times (estimates).*
- Course v2 episodes are longer: about 70-120 m vs about 45 m today. The road parts are cheap (follower, no lattice /
  network), so the planner time stays about the same.
- Classical: about 1.3-1.6x today's 30-47 min per config, i.e. 45-75 min per config and about 5-7 h for six.
- GoalFlow reference: about 5-6 h per width with the fast backend.
- Training data generation and training: to be measured on a small pilot first (a 100-scene smoke run reported before
  any full generation).
- Implementation (preset, entry, receding goal, handovers, camera edge model, tests): about a day of code and tests
  before any run.

**COURSE V2 FINAL SPEC (Can's approval with values, 2026-12-07; written before any code; supersedes the draft above
where they differ).** Course v1 (`sem_course_w12 / _w14`) stays unchanged and reproducible; course v2 is the new presets
`sem_course_v2_w12 / _w14`. **Nothing runs on course v2 until Can's go** (after the implementation report).

*1. Layout (decided).*
- Spawn at s = 0. Approach 15-20 m (uniform) from the spawn to the sector start (the first pin is at or after it).
- Obstacle sector: length uniform 25-30 m, **8-12 pins** (uniform, any length; final), today's placement rules (rows /
  scatter / wall, door rule, edge keep-out, ~5% no-route scenes); feasibility by the oracle from the entry pose to 2 m
  past the sector end.
- After the sector, 30-70 m (uniform) of road to the stop line with the stop sign (post + board as today); the track
  continues 10 m past the stop line.
- Edge-marker cones in **30%** of scenes (1-6, just outside the edge, as today); LiDAR-visible, not obstacles.
- Own random streams: layout as the generic generator; trackside objects `[seed, 77]` (as v1); course v2 extras (lengths,
  curvature, entry) `[seed, 5]`.

*2. Track curvature (Can: the Silesia Ring profile, or an agreed range).* No `.xodr` exists on this machine. Chapter II
Art. 240 says the track coordinates are on the Shell Eco-marathon Data and Telemetry Portal; that file (or the
colleague's `.xodr`) can be dropped in through `track_loader.PolylineTrack` and then replaces the generated profile.
Until then, **PROPOSED range (to be agreed by Can; implemented as parameters):**
- The centreline is a curvature profile kappa(s): piecewise-constant segments, 10-30 m long (uniform), joined by
  linear-curvature (clothoid) transitions of 5 m.
- Approach and obstacle sector: straight with p 0.5, else |kappa| ~ U(1/300, 1/100) (R 100-300 m: the map's zone is on
  the final straight).
- Road after the sector: straight with p 0.4, else |kappa| ~ U(1/200, 1/30) (R 30-200 m; 1/30 = today's generic-track
  maximum, 3.3 x Juno's R_min 9.07 m), random sign per segment.
- Implemented as a dense polyline (0.1 m stations) with a KD-tree Frenet projection, the same interface as `Track`.

*3. Entry (decided in the draft).* Rolling start in the nominal band: v0 ~ U(6, 8 km/h); lateral offset ~ N(0, 0.35 m)
clipped to +-0.7 m; heading error ~ N(0, 2 deg) clipped to +-5 deg; stream `[seed, 5]`.

*4. Modes and handovers.*
- **Road mode** (the TwinLiteNet road-centre follower stand-in): pure pursuit on the track centreline placed through the
  map pose (v3), nominal band.
- **Entry handover (road -> obstacle planner):** a bollard-class circle (`cluster_obstacles` of the LiDAR scan, camera
  class pin) ahead (ego x > 0) within 8 m and inside the track (lateral |d| < half-width from the map pose) on 2
  consecutive scans. The obstacle planner is reset at the handover and called from then on (its memory starts there).
- **Exit handover (obstacle planner -> road mode):** no bollard-class circle ahead within 8 m in the current scan or in
  the handover monitor's memory (pins seen, kept in the odometry frame, merged within 0.5 m) for 5 consecutive scans,
  AND every remembered pin is behind the car's rear bumper (ego x < -0.64 m).
- **Hand back** (road -> obstacle) by the entry rule (2 scans) if a pin reappears ahead within 8 m.
- The emergency check (0.12 m on the followed path inside the stopping distance) stays active in every mode, as on the
  car (Can: the safety filter and emergency stop stay); in road mode its circles are this scan's clusters.
- **Stop:** in road mode only, the existing stop-line logic: target the front bumper 1.0 m before the line, hold 1.0 s;
  the episode ends after the hold.

*5. Goal: receding segment, no goal line.* Every scan, a segment across the road at arc distance 12 m ahead of the map
pose's s, half-length = half-width - 0.5 m, placed through the map pose into the ego frame; it goes into the
`goal_line` slot (endpoints right, left). The goal never reaches the stop line's side objects (the follower drives
there).

*6. Edges: camera model (Can's values; assumptions labelled).* The LiDAR sees no paint: course v2 has **no LiDAR
road-edge points**. Edges come from the ZED 2i model:
- Camera at base_link + (1.1, 0, 1.0) m = **ego (2.30, 0.0), 1.00 m above the ground** (item 7), pitch 0.
- **Lens 2.1 mm, HFOV 110 deg** (+-55 deg; Can). Pinhole with fx = fy = 640 / tan(55 deg) = 448.1 px on HD720 (derived;
  AD-SEM's rectified HD720 intrinsics, fx 532.655, imply ~100 deg after rectification; the 110 deg value is used).
  Ground visible from 1.24 m (VFOV +-38.8 deg); edges at |y| enter the view from x = 0.70 |y| ahead of the camera
  (w12 centred: 4.2 m, w14: 4.9 m).
- **Range:** reliable 2-12 m (ground distance from the camera), degraded 12-15 m, nothing beyond 15 m (Can).
- **Timing (Can):** camera 24-27 fps real, segmentation every 3rd frame: update intervals 3 / f with f ~ U(24, 27) fps
  per interval (0.111-0.125 s, mean 8.5 Hz). Capture at the first simulator step (0.05 s) at or after the scheduled
  time; the update becomes available at the first step >= capture + **60 ms inference latency** (assumption until
  measured on the Orin). Each update keeps its capture time and the believed (odometry) pose at capture; it is held
  between updates and at each replan moved into the current ego frame with the odometry (`to_frame(from_frame(p,
  belief_capture), belief_now)`). Its age at the replan is logged.
- **Geometry and noise (assumptions, labelled):** each true edge point (0.5 m spacing along both lines) is projected
  into the image by the true camera (per-update pitch and roll errors), pixel noise is added, and it is projected back
  to the ground by the nominal flat-ground model (pitch 0, roll 0, h 1.0 m). So range error grows with x^2 as on the
  car. Pixel noise sigma 2 px (12-15 m band: 4 px); attitude per update: pitch sigma 0.3 deg, roll sigma 0.3 deg; per
  episode bias: pitch sigma 0.2 deg, roll sigma 0.2 deg.
- **Occlusion:** a ray from the camera to the ground point is blocked by an object whose height at that distance
  ((1 - t/T) x 1.0 m) lies between its bottom and top: pins (1.10 m) always block, cones (0.40 m) block points
  beyond 1/0.6 of their distance, the stop-sign board by its height band.
- **Dropouts (assumptions):** each 1 m line segment missing with p 0.1 per update (0.3 in the 12-15 m band); a whole
  side missing with p 0.02 per update.
- Own random stream `[seed, 6]`; the LiDAR's draws are unchanged.
- The pins stay LiDAR-only (camera depth not modelled).

*7. Reference point (Can).* **base_link = 0.4 m behind the front axle = 1.20 m ahead of the rear axle (wheelbase 1.60
m), at ground level, on the centreline.** The simulator's vehicle model (kinematic bicycle), footprint (body x from
-0.6375 to +2.2375 m, overhangs assumed symmetric), controller (pure pursuit at the rear axle), LiDAR mount and every
observation use the **rear-axle centre** as the ego origin. Mapping: ego = base_link + (1.20, 0, 0); a base_link point
(x, y, z) is ego (x + 1.20, y, z). Recorded as `BASE_LINK_X = 1.20` in `sim/config.py`.
- Flags: `configs/vehicle.yaml` gives the camera at 1.25 m above the ground (SVO2, 2026-11-18); the AD-SEM transform
  with base_link at the ground gives 1.00 m. Course v2 uses 1.00 m (Can's item 4). The camera then sits 0.06 m ahead of
  the assumed front bumper (front overhang unmeasured).

*8. Odometry levels zed_spec / zed_2x (Can).* ZED 2i spec visual-inertial drift: **0.35% of distance (translation),
0.005 deg/m (rotation)**; zed_2x = twice both. Model (rigid odometry, as v2 / v3): per-episode biases drawn once,
along-track and lateral translation bias each ~ N(0, 0.35% / sqrt 2) per metre, yaw bias ~ N(0, 0.005 deg) per metre,
applied in the car frame to each replan's true motion (so the 2D error is 0.35% of the distance at 1 sigma, plus the
heading-driven lateral error). Perception noise and map-localisation sigmas of zed_spec / zed_2x = L1's (assumption,
as for EMX). Reported next to L0-L4, with a table of each level's odometry error (position and heading, 1 sigma, by
Monte Carlo) after 25 m and 100 m.

*9. Success, score, limits.*
- **Success** = no collision, no exit, both handovers fired, and a stop within 3.5 m before the stop line (front bumper)
  followed by the 1 s hold.
- Other outcomes: collision, exit, stalled (stationary > 30 s, rule 407f), timeout, **stop_miss** (the front crosses
  the stop line without a valid stop).
- Time limit: 120 s + 2 s per metre of course (spawn to stop line) over 45 m.
- Composite score per episode (as step 5): collision -100, exit -50, stalled / timeout -20, stop_miss -20 (proposed,
  same as a stall), success +1.
- Logged per episode: entry / exit handover s and time, hand-backs, stop position, camera update age (mean / max).

*10. Time limit (Art. 238), quoted.* Chapter II (Poland 2026), section "5. Autonomous Driving Competition", Article 238
"Attempt Requirements": *"For the attempt to be valid, teams must complete the course in a maximum time of eight (8)
minutes for a total distance of 1.30 km. The time requirement for Prototype and Urban Concept vehicle categories is the
same."* Section 5 says it is read with Chapter IV, and Chapter IV Art. 409 sends time limits to Chapter II, so the
limit applies to the autonomous event: >= 9.75 km/h on average. Until clarified, the simulator keeps the 6-8 km/h band,
and every course v2 summary is marked **"speed band under review (Art. 238)"**.

*11. Planners.* No planner change. The receding segment fills the goal slot of every planner; the camera edges fill the
edge inputs. Course v1 GoalFlow checkpoints are out of distribution on course v2 (goal channel, camera edges);
reported as such.

*12. Tests (before any run).* Course v1 reproduces its logged rows; profile-track geometry (Frenet round trip,
curvature bounds, continuity); course v2 scene ranges and determinism; entry draws; receding goal; camera model (FOV,
range, occlusion, zero-noise exactness, x^2 error growth, update timing and latency, odometry move); handover state
machine (entry debounce, exit rule, hand-back); zed odometry statistics; one end-to-end episode per preset with (a).

**COURSE V2 IMPLEMENTATION NOTES (2026-12-07; implementation decisions and clarifications where the spec left a
choice; no run).** Code: `src/gfsem/sim/course_v2.py`; tests `tests/test_course_v2.py`; report
`reports/lidar_demo/sem_course/course_v2/IMPLEMENTATION.md`.
- *Handover debounce (clarifies spec 4).* "On 2 consecutive scans" = the same pin (within 0.5 m in the odometry frame)
  seen within 8 m on 2 consecutive scans; only such confirmed pins enter the handover memory. Reason: the simulator's
  clutter clusters (up to 5 per scan at L4, half pin-labelled, some just inside the edge) are independent per scan;
  counting any pin on 2 scans would hand control over in most L4 approaches and keep the exit from ever firing. The exit's
  current-scan check stays raw (any pin-class cluster ahead within 8 m resets the count).
- *Handover range* is measured from the ego origin (rear axle): in the smoke episodes the entry fired 5.1-5.4 m between
  the front bumper and the first pin. Measuring from the front bumper instead would give ~7.5 m. Kept as specified; flagged.
- *Planner reset* only at the first entry; a hand-back keeps the planner's state.
- *Camera noise by level:* L0 = exact edges (no pixel / attitude noise, no dropouts), as the LiDAR edges at L0; L1-L4,
  EMX and the zed levels share the same camera noise (spec 6 values; not scaled with the level).
- *Oracle:* from the entry pose (s 0, entry offset and heading) to 2 m past the sector end, standing start (the oracle
  has no speed).
- *Outcome stop_miss* also covers a stop outside the 3.5 m window and a stop without both handovers.
- *Stop-line logic* only in road mode after the exit handover; the emergency check is active in every mode.
- *Curvature profile:* where a 5 m transition does not fit before the sector end, the last sector segment is held to the
  sector end, so the road range always starts at the sector end (test-found bug, fixed before any run).
- *Scene cache:* `data/scene_cache/course_v2/<hash of the generator's sources>/` (git-ignored). Generation costs about
  2-6 s per feasible scene and up to ~80 s for some no-route scenes (the oracle searches the longer course); course v1
  generation is unchanged (0.5 s).
- *Shared-module edits (course v1 unchanged, tested):* `NoiseLevel` gets optional `vio_*` fields; `Odometry` uses them
  only when set; `lidar.scan(road_edges=False)` skips the LiDAR edges (default True); `Scene` gets optional `course`,
  `preset`, `v2`; `BASE_LINK_X` in `sim/config.py`; `eval_corridor.py --scene-preset sem_course_v2_w12 / _w14`.

**COURSE V2 DECISIONS (Can, 2026-12-07 evening; written before any course v2 run; supersede the final spec and the
implementation notes where they differ).**
1. *Curvature:* the proposed range is adopted as an **assumption** (approach and sector straight with p 0.5, else R
   100-300 m; after the sector down to R 30 m). It is replaced by the real profile once Can has the track coordinates
   from the SEM Data & Telemetry Portal (Art. 240).
2. *Planning handover (road mode -> obstacle planner):* measured from the **front bumper**: the first pin detected within
   **11 m of the front bumper** on two consecutive scans at the same place (0.5 m, odometry frame). Hand-back uses the
   same rule. The exit handover is unchanged (no pin ahead within 8 m of the ego origin, raw scan and memory, 5 scans,
   all remembered pins behind the rear bumper); the handover memory holds the pins confirmed by the 11 m rule.
3. *Camera height* 1.00 m (AD-SEM transform, base_link at the ground + 1.0 m) until Can measures it. **Conflict noted:**
   `configs/vehicle.yaml` gives 1.25 m (SVO2 headers, 2026-11-18).
4. *Camera FOV: the rectified intrinsics* (AD-SEM HD720: fx 532.655, fy 532.595, cx 621.155, cy 349.68), i.e. 100.4 deg
   horizontal (49.4 deg left, 51.0 deg right of the axis), 34.8 deg below the axis; not 110 deg.
5. *stop_miss = -20* in the composite score.
6. *Judgment calls kept, labelled:* (i) the two-scan same-place confirmation for handovers (a single clutter cluster
   never takes control); (ii) camera noise zero at L0 and constant (spec values) at L1-L4 (and EMX / zed levels).
7. *Speed (Can: last year Juno drove the road at ~12 km/h and slowed to 6-8 km/h for the obstacles; Art. 238 is met).*
   The "speed band under review" label is dropped.
   - **Road mode: 12 km/h**, Juno's valve bang-bang in an 11-13 km/h band (+-1 km/h as the 6-8 km/h band around 7;
     assumption). The rolling entry speed is drawn in the same band. 12-15 km/h only as a later sensitivity check.
   - **Slow-down by coasting, no braking:** when the first pin is detected within **40 m of the front bumper** on two
     consecutive scans (same place), road mode cuts the drive and coasts (existing coast model, 0.1 m/s^2; assumption
     until Can measures Juno's coast-down) until the planning handover. In the obstacle planner the speed policy is
     unchanged (nominal band 6-8 km/h by the valve, i.e. coasting down from above; light braking only in its slow mode
     when uncertain; emergency brake).
   - **Expected consequence (stated before the runs):** coasting from 12 to 8 km/h at 0.1 m/s^2 takes ~31 m, and the
     pins are 15-20 m + the sector away at the spawn, so the obstacle planner will usually start above 8 km/h. Reported,
     not hidden: speed at the planning handover and at the first pin (front bumper reaching the first pin's arc
     position) per episode, and the share above 8 km/h.
   - After the exit handover road mode accelerates back to 12 km/h with Juno's valve model; the stop at the stop line is
     road mode's (full brake from 12 km/h, as on the car's road-centre mode).
   - **Sensitivity:** coast deceleration 0.05 m/s^2 on (a), w12 (`--coast-decel 0.05`).
8. *LiDAR range:* the simulator's max range was **40 m** for every run so far (EMX rated 200 m at 10% reflectivity). A
   pin 40 m from the front bumper is ~41.2 m from the roof sensor, so **course v2 uses 45 m** (`V2Config.lidar_max_range`;
   course v1 keeps 40 m). Checked: at L2 the first pin is clustered as a pin in 20 of 20 scans at 40, 30 and 11 m from the
   bumper.
9. *Runs (Can's go):* course v2 classical baselines (a), (a)+filter, (c) at w12 and w14, dev seeds 800000-800499 x
   L0-L4, simulator v3 (`--odometry rigid --maploc bounded`), roof mount, EMX beams, juno_bangbang, light-brake slow
   mode; one at a time; then the coast sensitivity; per-config report (success, composite score, collisions, stalls,
   exits per level, handover and speed statistics). Then the GoalFlow course v2 training plan is drafted, not run.

**QUEUED (colleague's CARLA seed 9005, Can 2026-12-07; memory work; diagnostic first, needs Can's go to run).**
Footprint-only side circles: filter circles beside or behind the front edge of the footprint (circle centre at ego x
<= body front 2.2375 m) constrain each candidate only through its swept footprint along the candidate (poses after the
current one), instead of blocking every candidate at the current pose. Read-only counterfactual on R1's 65 real-pin
stalls (FIT_DIAG harness, final scans, same RNG state) and the v3 reference stalls (w12 107, w14 86): stalls with a safe
candidate; chosen candidate within 0.12 m of a TRUE pin; stalls where any safe candidate is within 0.12 m of a TRUE pin
(the memory counterfactuals' safety columns), plus the safety set. No planner change from this entry.

**Local data housekeeping (Can, 2026-12-05; nothing in R1-R12 or the Kaggle training reads these folders).**
- `data/sim` (old generic-track data, 3.3 GB) is archived as `sim.zip` (2.3 GB) in a private Google Drive folder;
  SHA-256 `e958d8b44ed87f2d3119cf28747844444edf2b6972181b67eaf00c95629051d5`, stored in `data/sim_archive.sha256`.
  The local copy is moved out of the repo. Restore:
  1. download `sim.zip` from the private Drive folder into the repo root;
  2. check it: `shasum -a 256 -c data/sim_archive.sha256` (run from the repo root, where `sim.zip` sits; it must print
     `sim.zip: OK`);
  3. unpack: `unzip sim.zip -d data/` (gives `data/sim/`).
- `data/sim_juno/mm_juno_train` and `mm_juno_val` (8.05 GB) are moved out of the repo. They are an exact repack of the
  330 shards in `data/sim_juno` (checked: all 20 arrays, every frame, byte-identical with NaN equal). Rebuild:
  `.venv/bin/python scripts/prepare_training.py --splits juno_val,juno_train --memmap --root data/sim_juno` (a few
  minutes, about 11 GB RAM peak; not during an evaluation run); verify against `data/sim_juno/MANIFEST_memmaps.json`
  (SHA-256 per file, the same files as the private Kaggle dataset `gfsem-juno-data`). The shards stay: they also hold
  `scene_outcome` (teacher outcome per scene), which exists nowhere else.
- Also moved out: the local copy of the Kaggle data upload folder (`data/kaggle_upload/gfsem-juno-data`, the same memmaps
  plus the scene indexes; the uploaded private dataset is unchanged), `runs/l2_resume_test` and `runs/l2_smoke`
  (obsolete tests).

Data-generator integration (competition branch, seed dispatch for scenes 600000-799999, stored sensor position,
`juno_train` / `juno_val` splits) is written but not run (part 2 held by the stop rule); also written: Kaggle notebook
`kaggle/gen_juno_data.ipynb`, `scripts/gen_seed_shard.py` / `compare_shards.py` (identity check), `--shards` /
`--platform` in `gen_sim_dataset.py` (platform per shard, OS and architecture only), `scripts/door_widths.py`,
`scripts/check_juno_data.py`.

**Phase 0 finding (mechanism, confirmed).** Waypoints are time-based: targets are the teacher's driven future, 16 poses
at 0.25 s at the scene's 3 m/s (`DatasetConfig.horizon_dt`, `track_future`), and the rollout drives each candidate at
its own timestamps with the speed from its spacing (`models/rollout.py`). Diagnostic replay (`scripts/diagnose_speed_
mechanism.py`, goalflow_final, dev seeds 0-5 at L0; per-scan medians): at 3.0 m/s executed path 11.94 m, raw sample
11.94 m, selected goals 11.92 m, brake rate 4.8%; at 2.0 m/s executed 7.91 m, raw 9.35 m, selected goals 8.48 m, brake
rate 10.1%. The goal vocabulary's endpoints sit at 11.62-11.98 m (10th-90th percentile; median 11.88 m), so at 2 m/s
the scorer is pushed to the vocabulary's rare short tail and the executed paths are a third shorter, below the ~10 m a
10 deg car needs to change lane around a pin. The 0.3 s brake-delay collisions are separate (follow-up 3).

**A. Scene preset `sem_course`** (source: Shell Eco-marathon 2026 Autonomous Competition Rules, Chapter IV, Art.
406-408; Chapter II not yet published):
- Obstacles: blue inflatable pins only, radius 0.225 m, height 1.10 m (the rules' 0.45 m diameter; identical to the
  simulator's bollards, so earlier results remain valid for obstacle size). Static. No cones as obstacles.
- Course length 25-30 m and 8-12 pins, uniform per seed (*estimates*); track width 12 m (*estimate*). Placement rules
  otherwise as the current generator (rows / scatter / wall, min spacing, edge keep-out, ~5% no-route scenes);
  feasibility by the privileged teacher (oracle). Door rule unchanged: gap - 2r >= 1.165 + 0.5 m, i.e. >= 2.115 m
  between pin centres.
- Edge markers: orange cones on or outside the edge only (never inside), in a share of scenes (where the line would be
  unclear and at the track exit); boundary, not obstacles (contact = track exit). Placement: 0-6 per scene at the
  edge (*estimate*), cone geometry as before.
- Stop line: one per scene at a fixed fraction of the course (uniform 0.4-0.6 of the field length, *estimate*), with a
  stop sign on a yellow board at the side: post (radius 0.03 m, ground to board top) outside the edge plus a 0.6 m wide
  board whose lower edge is 0.5-1.0 m above the track (uniform) and 0.6 m tall. Simulator change: obstacles get a
  bottom height (default 0), and a beam hits an obstacle only if its height at that range lies between bottom and top
  (pins and cones unchanged). The board is modelled as a chain of 0.05 m circles; it has no camera class of its own
  (label "other"), so perception and the filter are tested against a non-pin trackside object.
- Mandatory stop: the car must stop completely within 3.5 m before the stop line, then continue (rule). All planners get
  the same stop-line behaviour from the speed policy (B): target the stop, hold 1.0 s stationary, resume.
- Stall limit: an episode fails if the car is stationary for more than 30 s at any point (rule 407f); this replaces the
  40 s timeout for these scenes, and the mandatory stop counts toward it. Overall episode time limit 120 s.
- Report before any planner run: share of infeasible scenes and the distribution of door widths, sem_course vs the
  current generator (dev seeds 0-499).

**B. Speed policy `slow_not_stop`** (all planners: classical, (a)+filter, GoalFlow; with juno_bangbang dynamics):
- Safe plan with full margin -> nominal speed (the 6-8 km/h valve band).
- Uncertain (the planner would brake: the filter rejects the new plan, no safe candidate, or no route found) -> target
  4 km/h (1.11 m/s), keep following the last accepted plan (or the track direction if there is none), keep replanning.
- Brake only if the executed path of the plan being followed (simulated at the current speed) comes within 0.12 m of an
  observed obstacle circle inside the stopping distance at the current speed (v * (0.1 s scan + 0.3 s brake delay) +
  v^2 / (2 * 3.0 m/s^2)). Planners without their own circle set ((a), (b), (c)) use `cluster_obstacles` of the scan.
- Slowing from 8 to 4 km/h, two variants, both reported: (i) coasting with the valve closed (0.1 m/s^2, *assumption*;
  ~11 s and ~18 m from 2.22 to 1.11 m/s) and (ii) light braking (0.5 m/s^2, *assumption*; ~2.2 s and ~3.7 m). Primary
  = (ii); (i) as a sensitivity run for (a)+filter.
- Metrics added: time and distance at 4 km/h; minimum true clearance per episode (p5 over episodes); emergency brakes
  per episode; collisions split by speed level (nominal / slow / braking); braking events and speed changes per episode
  (energy proxy: the competition is scored on efficiency); stop-line stop within 3.5 m (yes/no); stall-limit failures.

**C. New baselines (before any GoalFlow result):** dev seeds 0-499 x L0-L4 with sem_course + slow_not_stop (variant ii)
+ roof mount + juno_bangbang: (a), (b), (c), (a)+filter (memory fix, as frozen). The per-level opponent for GoalFlow is
re-picked from these runs alone by the existing rule (best classical config per level) and recorded here before any
GoalFlow run under these conditions.

**D. GoalFlow retraining:**
- (a) Parameterisation: **distance-based** waypoints: 16 points at equal arc length over 12 m (0.75 m spacing) along the
  teacher's driven path; speed handled separately (the speed policy commands speed; the rollout drives every candidate
  at the commanded speed and returns executed positions at the same arc-length stations). Reasons: path geometry no
  longer depends on speed, so 1.6-2.4 m/s and the 4 km/h slow mode see the same ~12 m horizon; the existing vocabulary
  (endpoints at 11.6-12.0 m) stays valid, so the goal scorer and vocabulary need no rebuild. Rejected: time-based with a
  1.6-2.4 m/s speed range, which makes goal distance speed-dependent (8-10 m paths at 2 m/s) and needs a rebuilt,
  speed-conditioned vocabulary.
- (b) Data: sem_course scenes, roof mount, EMX beam pattern (0.08 deg steps) with the L0-L4 noise mix as before (L0 15,
  L1 25, L2 25, L3 20, L4 15%), teacher driving with juno_bangbang under slow_not_stop (speeds 1.1-2.45 m/s), stops at
  the stop line, recovery frames as before (p 0.3, 1.0 m / 15 deg). New seeds: train 600000-614999 (300 shards x 50
  scenes), val 700000-701499 (30 shards); output `data/sim_juno/` (the 100000+/200000+ files are not reused or
  overwritten). Dev evaluation seeds 0-499 (sem_course); fresh test 500000-500499.
- (c) Training: initialise encoder, goal scorer (incl. vocabulary and norm) and generator from
  `runs/l2_full_seed0`; nothing is re-initialised (the parameterisation keeps the 16 x 2 output and the ~12 m endpoints);
  fine-tune all weights. Output `runs/l2_juno_seed0` (seed0 never overwritten). Settings as the seed-0 run (AdamW 3e-4
  cosine, wd 0.01, bs 64, accum-A 2, vocab 1024, w5 0.1) except budgets: stage A at most 2.0 h, stage B at most 3.0 h of
  GPU time, eval every 30 min, early stop after 4 evaluations without improvement (patience 4), best checkpoint by the
  existing metrics (A: l_goal; B: ADE_driven). No regression baseline. Compute: Kaggle GPU, CUDA AMP (torch.autocast
  fp16 + GradScaler, as `gfsem.train` already does on CUDA); checkpoints and logs every 30 min to /kaggle/working;
  resume from the latest checkpoint. Data and weights as PRIVATE Kaggle datasets only. GPU type, versions and wall time
  recorded here after the run.
- (d) Earlier braking, one change tested alone: a soft clearance critic on the circle set, -1.0 * clamp((0.25 - d) /
  0.25, 0, 1) with d the box-to-circle distance along the executed path (same form as the edge critic, weight 1.0, no
  normalisation), so GoalFlow prefers candidates with margin instead of keeping 0.12 m paths until they are rejected at
  the last moment. The 0.12 m filter stays. Tested alone on dev seeds 0-99 x L0 / L2 / L4 vs the retrained model
  without it; acceptance: collisions do not rise AND emergency brakes or stalls drop.
- (e) Evaluation: dev seeds 0-499 x L0-L4, roof mount, juno_bangbang, slow_not_stop (ii), sem_course, vs (a)+filter and
  the re-picked opponent under the same conditions (McNemar per level). Fresh test range 500000-500499, never touched,
  used once at the end for the frozen retrained config and the baselines.

### Real-stack note: near-field visibility of the EMX (2026-11-25)

With the sensor at the front axle (1.60 m ahead of the rear axle, 1.10 m high, pitched 7 deg down, lower beam
-12 deg): the 1.5 m blind zone applies to every obstacle and reaches ~0.86 m past the front bumper; in addition,
a 0.40 m cone is invisible within 0.70 / tan 19 deg = 2.03 m of the sensor, because its top is below the
lowest beam (-19 deg absolute). Obstacles near the car therefore need persistence (tracking), not just the
current scan; in simulation this caused the 287 / 451 cone grazes. This bears on the EMX mounting decision and
on the AD-SEM costmap's obstacle persistence (no changes to AD-SEM from here).

### Curvature-feasibility metric (reference values)

`kappa_ok_raw` is the share of raw samples whose discrete curvature (16 waypoints, 0.25 s) stays within
κ_max = tan 10° / 1.60 m at every interior point; `kappa_ok_raw_1.1` allows 1.1 × κ_max. Reference: the
teacher's own driven trajectories (val_0001, 2,573 paths) pass 98.1% at 1.0 × and 100% at 1.1 × (the gap
is discretisation where the teacher's steering saturates at 10°). The metric is very sensitive to
waypoint jitter: a 3 cm lateral wiggle at 0.75 m spacing already implies about κ_max.

### Phase L2 plan (decided 2026-11-24)

* Full training (seed 0, Stage A, Stage B, regression) runs on the Mac (MPS) as soon as the L1
  train split is complete (the P16v is not set up yet). Full training-state checkpoints at least every
  30 min, mid-stage resume, early stopping on the validation split only. The 3-seed runs and
  ablations come later on the P16v.
* **Correction (2026-11-25): the L1 test split is spent.** It was read once after training
  (`reports/lidar_demo/l2_full/test_report.json`, frozen seed-0 checkpoints), and a decision then
  used that result: giving per-route goal selection priority for L3, because test cover@k (0.32 /
  0.34) confirmed the validation finding. Its numbers can no longer count as held-out. The split is
  frozen (kept, never re-read for any choice), and **before L4 a fresh test set is generated with
  new, disjoint scene seeds**; every final number in L4 comes from that set, read once at the end.
  **Fresh test seeds (decided 2026-11-26): 400000+.** 300000+ is the spent L1 test split; training uses
  100000+, validation 200000+, and closed-loop development seeds 0-499.
  Until then all comparisons (selection variants, thresholds, the shadow trigger) use validation only.
* **Training-target mode (checked 2026-11-25).** `SimFrames` is built with `driven_only=False`
  (`train.py:453`), so each time a frame is loaded one teacher mode is drawn uniformly
  (`sim_torch.py:122`), and both the goal target (Stage A, `train.py:95`) and the trajectory target
  (Stage B and regression, `train.py:104`, `108`) come from that same mode. Stage A therefore sees a
  single-mode distance target per step and the mixture only across epochs. The validation loader drew
  modes the same way, and with persistent workers the draw changed between evaluations, so the
  Stage A selection metric (validation `L_goal`) was measured against a different mode on the ~11%
  multi-mode frames at each evaluation (noise in early stopping). Stage B and regression select on
  `ADE_driven` (mode 0), which is unaffected. Planned fix: a mixture distance target over all
  modes (deterministic on validation) and random-mode sampling for Stage B, behind config flags.
* Model selection / early stopping: stage A on validation L_goal; stage B and regression on validation
  ADE of the executed path against the driven teacher mode. (Stage A first used goal error; it was
  switched mid-run on 2026-11-25 at step 8,422 because goal error stopped improving while L_goal,
  DAC accuracy and the g* collision rate kept improving: it penalises choosing the other valid mode.)
* Goal-scorer diagnostics: g* collision rate (Juno box at g* overlapping a true obstacle, from the
  scene index), DAC accuracy on frames with an obstacle within 2 m of the driven path, balanced DAC
  accuracy, and the mean distance of sample endpoints from g* (raw and executed).
* Report order after training: cover@5 / cover@10, **g* collision rate**, mode-mass share, share of
  raw samples within κ_max, ADE / FDE (raw and executed, GoalFlow and regression), training time and
  checkpoint path.
* Open-loop metrics are reported for both the raw path and the executed path (after the pure-pursuit +
  bicycle rollout), for GoalFlow and the regression baseline alike.
