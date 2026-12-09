# HANDOFF (updated 2026-12-07, 00:50; older sections below are history)

## 00. Current status: simulator v3 re-baseline (Can's go 2026-12-07)

**Repo:** fork, branch `feature/lidar-sim-demo`, PR #8. Check `gh pr view 8 --json state` before every push. Stage by
explicit path only. Not ours to commit: `.gitignore`, `reports/status/2026-11-25_handoff.md`, stray untracked files
(scans.csv, false_alarms.json, PGID files, `_speed_check`, `smoke/chain.txt`, R3 leftovers, pyrightconfig.json).

**Simulators** (DEVIATIONS): v1 = additive odometry + map through odometry (R1-R7, December baselines); v2 = rigid odometry
(`--odometry rigid --maploc odom`; `baselines_v2/`, ODOMETRY_V2_FINDINGS.md); **v3 = rigid odometry + bounded map
localisation** (`--odometry rigid --maploc bounded`, the `eval_corridor.py` defaults; tests in ae11baa). GoalFlow v2/v3
runs use `goalflow_juno_fast` (C++ rollout + no shadow, `scripts/build_rollout_ext.sh` must have been run) if the gate passes.

**Can's go (2026-12-07), in order, one at a time, report + commit + push + update this file after each step; hold after 4:**
1. **[DONE 04:57]** Classical baselines on v3: `nohup ./scripts/run_baselines_v3.sh > /dev/null 2>&1 &` ->
   `reports/lidar_demo/sem_course/baselines_v3/` ((a), (a)+filter, (c) x w12, w14; resumable; chain.log, RUNNING.lock).
   Per config: `scripts/compare_runs.py` vs v1 (`baselines/`) and v2 (`baselines_v2/`), (a) vs (a)+filter on v3, into
   `baselines_v3/COMPARISON_v3.md`; replay every collision (`scripts/replay_baseline_collision.py`, add `maploc`).
2. **[DONE 05:10: FAIL -> step 4 uses goalflow_juno]** Equivalence gate on v3 (`goalflow_eval/gate_v3/GATE.md`: outcomes
   50/50 identical, 45 episodes with a metric > 1e-3) (`OUTDIR=.../goalflow_eval/gate_v3/{juno,fast} SEEDS=800000-800009 PLANNER=... scripts/goalflow_eval.sh start V3w12`, juno first, then fast; then `scripts/equivalence_gate.py --a gate_v3/juno --b gate_v3/fast --md gate_v3/GATE.md`) (DEVIATIONS pre-registered: 800000-800009 x L0-L4, w12, B_best, goalflow_juno vs
   goalflow_juno_fast, PASS iff all 50 outcomes identical and every per-episode metric within 1e-3; plan-time distributions).
3. **[DONE 06:25: no variant qualifies]** Selection study `scripts/selection_study.py` (`goalflow_eval/SELECTION_STUDY.md`) (read-only, recorded v1 scans; DEVIATIONS rule + set-A list before running;
   nice 19).
4. **[DONE 15:51, w12 + w14, `goalflow_eval/V3_REFERENCE.md`. HOLD after step 4 (Can). Was: `PLANNER=goalflow_juno scripts/goalflow_eval.sh start V3w12` / `V3w14`, folders
   `goalflow_eval/V3_seed0_B_best_{w12,w14}_goalflow_juno`]** GoalFlow reference on v3 (gate FAILED -> goalflow_juno; B_best, w12 then w14, setting E): usual
   table, McNemar vs (a) v3, stalls false alarm vs truly blocked, exits classified (i)-(iv), plan-time distribution.

**Step 1 result:** (a) 99.6 / 99.5%, (a)+filter 98.8 / 98.5%, (c) 99.1 / 99.0% (w12 / w14); v1 level restored, v2 drift exits
gone; 4 collisions in 15000 episodes, all blind-zone side swipes (COMPARISON_v3.md "Step 1 summary", replays in
`baselines_v3/diagnostic/`). Post-stop analysis: `baselines_v3/POST_STOP_NOTE.md`.

**Course v2: decisions adopted (DEVIATIONS "COURSE V2 DECISIONS": bumper-referenced 11 m handover, 40 m coast trigger, road 12 km/h,
FOV 100.4 deg, LiDAR 45 m). HELD by Can after (c) w12 (2026-12-08 02:53; done: (a), (a)+filter x w12 / w14, (c) w12; COMPARISON.md); NOT started: (c) w14,
coast sensitivity. Resume (Can's go only): `perl -MPOSIX -e 'POSIX::setsid(); exec @ARGV' nohup ./scripts/run_baselines_course_v2.sh > /dev/null 2>&1 &` ->
`reports/lidar_demo/sem_course/baselines_course_v2/` ((a), (a)+filter, (c) x w12, w14, then (a) w12 coast 0.05; resumable;
chain.log, RUNNING.lock). After it: draft (not run) the GoalFlow course v2 training plan, then HOLD.** Earlier state: Spec DEVIATIONS "COURSE V2 FINAL
SPEC" + "COURSE V2 IMPLEMENTATION NOTES"; code `src/gfsem/sim/course_v2.py`; presets `--scene-preset sem_course_v2_w12 /
_w14` (scene cache in git-ignored `data/scene_cache/`); tests `tests/test_course_v2.py`; report
`reports/lidar_demo/sem_course/course_v2/IMPLEMENTATION.md` with 6 open points for Can (curvature range is a PROPOSAL;
handover range reference; camera height 1.00 vs 1.25 m; FOV; stop_miss score; run times). Next after Can's go: classical
baselines on course v2; steps 5 / 6 re-registered on course v2 (send Can program.md for review at step 6). Queued, needs
go: footprint-only side-circle counterfactual (DEVIATIONS "QUEUED (colleague's CARLA seed 9005").

**All results so far = "course v1"** (mid-sector stop line, fixed goal line, LiDAR edges; DEVIATIONS "COURSE LABEL").
**Course v2 proposal = DRAFT in DEVIATIONS, not implemented; nothing built until Can approves.** Queued after step 4 and
**ON HOLD:** step 5 (never-stop + handover + composite score + decision-scan logging; DEVIATIONS "STEP 5"), 5b (failure-risk
critic), 6 (autoresearch selection loop, replaces Optuna; DEVIATIONS "STEP 6 REPLACED"; seeds 920000-920199 /
930000-930199). Step 5 is to be re-registered on course v2.


## 0. Current status: Juno-conditions track, GoalFlow dev evaluation on the Mac

**Repo:** fork `ozaydincan/Goal_Flow_Prototype`, branch `feature/lidar-sim-demo`, **PR #8** open into
`feature/phase0-audit` (PR #7 merged 2026-12-03). Pushed through this handoff. Check `gh pr view 8 --json state` before every
push. Uncommitted on purpose: `reports/status/2026-11-25_handoff.md` (stays out of PR #8), stray `scans.csv`,
`false_alarms.json`, `smoke/chain.txt`, PGID files.

**Nothing running; HOLDING for Can.** R7 (seed 0, goalflow_B.pt, w12, setting E) finished 2026-12-06 08:01 (exit 0,
2,500/2,500, commit 3e0dc8f). **R7 gate does NOT hold** (`R7_seed0_B_w12/diagnostic/R7_GATE.md`): feasible stalls 124 > 91,
0 collisions, 16 exits (<= 19); R7 exits 11 classified, all (ii), 5 unclassifiable (a93fe88). Next step needs Can's go. R3 stays at 40/2,500 on disk (do not resume). Plan change (DEVIATIONS 336846f, 570128b): R7 -> Slots 1-3 on
R7's checkpoint -> seed grid. Done before R7 (b5fdd24, 022c57d; profiling / read-only, no planner change): latency test
(no shadow -20%, overlap no gain), vocabulary + teacher clearance (`diagnostic_pre_r7/`), rollout ports (Numba / C++
equivalent, plan() ~63 ms vs 79; port venv `.rollout_port`, git-ignored). A completed run commits its summary.md,
results.csv and times.txt locally (not pushed).

**Run table** (DEVIATIONS "GoalFlow dev evaluation on the Mac"): R1-R6 B_best, R7-R12 B; per checkpoint seed 0 w12, seed 0
w14, seed 1 w12, seed 1 w14, seed 2 w12, seed 2 w14; each dev 800000-800499 x L0-L4 = 2,500 episodes, goalflow_juno, roof,
juno_bangbang, light braking, EMX. One run at a time, each needs Can's go. **Setting E fixed for all 12** (runner
defaults: `GF_DEVICE=split` = network on MPS, rollout / scoring / critics / filter on CPU; `TORCH_THREADS=1`; `WORKERS=6`);
~5 h per run. Opponent: the Mac (a) baseline rows (no rerun); McNemar per level and preset, (c) and (a)+filter alongside;
planning latency not modelled (state next to every table).

**Done:**
- **R1** (seed 0, B_best, w12) 02:07-06:54, commit a4123c9: feasible success L0-L4 96.4 / 95.6 / 94.4 / 93.5 / 88.9 %, 0
  collisions, stalls 1.9-10.9 %, exits 1.7 / 1.5 / 0.6 / 0 / 0.2 %; (a) 99.8 / 99.8 / 99.6 / 99.6 / 98.5 %.
- **R1 diagnostic** (`R1_seed0_B_best_w12/diagnostic/`): 130 stalls, 90 false alarms (held path clear of the true pins);
  L0's 9 all truly blocked (model-side); (a) succeeds on all stall seeds. 19 exits, 13 after the stop-line stop; the 3
  replayed L0 exits (800052, 800113, 800115): chosen path's footprint 4-11 cm past the right edge.
- **Seed 1 weights** in `runs/l2_juno_seed1`: `check_juno_weights.py --seed 1` PASSED (A 1976, B early stop 15900, best
  ADE 1.187). Seed 2: Can runs `kaggle/train_juno.ipynb` (SEED = 2, pins 75f6019) on Kaggle; then check the weights the
  same way before R5 / R6.
- **R2** (seed 0, B_best, w14): success L0-L4 98.5 / 96.9 / 96.2 / 95.0 / 92.7 % vs (a) 99.2 / 99.4 / 99.4 / 99.8 / 99.0 %;
  McNemar p 0.55 / 0.008 / 0.002 / 2e-6 / 1e-6; 0 collisions; stalls 4 / 11 / 16 / 24 / 35, exits 3 / 4 / 2 / 0 / 0
  (vs R1: 90 stalls instead of 130, 9 exits instead of 19).
- **R1 exits, all 19 replayed:** all reproduce their rows, all right edge, the chosen path crossed the true edge in each.
  Classified (`scripts/classify_exits.py`, pre-registered classes): (ii) 14 of 14 classifiable, 5 unclassifiable (brake
  state); no candidate cleared the observed edge by 0.12 m at any decision scan. Preview only: the exit-fix decision
  uses all R1-R12 exits (>= 30).
- **Seed 2 weights** PASSED (A 1976, B early stop 14,847, best ADE 1.191 @ 3,084). Training logs of seeds 0-2 in
  `reports/lidar_demo/sem_course/training/` (Kaggle username replaced).
- **Exit diagnostics A and B** (`classify_exits.py`, 14 (ii) scans): circles pass all 126 candidates; raw paths already
  cross the observed right edge (84-126 of 126), initial steer is not the cause (steer0 = 0 gives the same counts); where
  non-crossing candidates exist they lose on route (+1 vs 0) and progress, the edge critic separates by only ~0.2; NMS
  repeats the top goal (DEVIATIONS open issue).
- **Validation rollout bug** (DEVIATIONS DRAFT): stage-B `evaluate()` used the time rollout on distance waypoints, so
  B_best of all seeds was picked on a mismatched ADE (time 1.16-1.20 m vs distance 0.17 m). R7 gate unchanged; fix not applied.
- Speed check and same-scan profile (DEVIATIONS "Mac thread setting and network device"): distance-waypoint rollout on
  MPS was the bottleneck (272 ms); E = 411 episodes/h.

**Pre-registered (DEVIATIONS):** exit-fix choice from classes (i)-(iv) over all R1-R12 exits, `_refine` gate, post-R12
slots (1 phantom fix, 2 exit fix, 3 both). R7 gate: "the last checkpoint fixes the stalls" if R7's feasible stalls over L0-L4 (w12)
<= 91 of 130 with collisions and exits not above R1's (0, 19) -> then change checkpoint selection, not the curvature penalty.
**Drafts (not registered, nothing runs):** curvature penalty in stage B (`train.py --curv-lambda`, default off,
kappa_max x 1.01, tests; lower priority); hard track-edge check in the filter; 2-scan persistence + decay for near-field
circles; XGBoost phantom classifier (features / logging cost recorded). Open item: Orin rollout latency plan.

**Kaggle:** training only (GPU). Eval notebook kept for a GPU / HPC route, not used. Kaggle vs Mac results differ (ARM vs x86).
Datasets and notebooks private; username stays out of the repo.

**Local data:** `data/sim` archived as sim.zip in a private Drive folder (SHA-256 in DEVIATIONS, restore steps there);
memmaps moved out (rebuild command and SHA-256 manifest `data/sim_juno/MANIFEST_memmaps.json`); shards stay.

**Rules (current):** dev seeds for decisions, test seeds 500000-500499 once; pre-register before the runs they govern;
one run at a time, nothing starts without Can's go, stop after each phase; >=5% CPU idle; kill whole process groups and
verify with ps; read logs before any delete or relaunch; edit a running bash script only via copy + mv; public repo: no
personal data, local paths, internal data sheets or weights; never modify the AD-SEM repo; no force-push; commits end
with the Co-Authored-By and Claude-Session lines; report negative results plainly.

# HANDOFF (2026-11-27, 03:20)

## 1. Full closed-loop run: finished
- `goalflow_l3_circles`, seeds 0-499, L0-L4, 5 workers, front-axle LiDAR mount. Started 22:38 from commit **3fe727b**,
  ended 03:12.
- Output: `reports/lidar_demo/l3_goalflow/full_goalflow_l3_circles/` with `summary.md`, `results.csv`, `plan_times.csv`
  (git-ignored) and `COMPARISON.md`; log `full_goalflow_l3_circles.log`, `full_goalflow_l3_circles.chain.log`.
- `COMPARISON.md` is built by `python scripts/build_comparison.py reports/lidar_demo/l3_goalflow/full_goalflow_l3_circles`.
- Mid-run-edit check passed: one spawn pool created at start, workers never replaced (no maxtasksperchild), so no code
  was reloaded; 2,500 rows, all from the start code, none with the later `mount` field.

## 2. Repo
- Fork `ozaydincan/Goal_Flow_Prototype`, branch `feature/lidar-sim-demo`, **PR #4** open into `feature/phase0-audit`.
- Last pushed commit: **4b70bbf** (full-run results). After it: 8e101c4 (EMX baselines script) and this handoff, pushed
  with this file.
- **Running now: EMX baselines** (b) -> (a) -> (c), seeds 0-499, level EMX, front-axle mount, 7 workers, detached:
  - command: `nohup ./scripts/run_emx_baselines.sh > /dev/null 2>&1 &` (each config: `caffeinate -i .venv/bin/python
    scripts/eval_corridor.py --planners <observed_l3|observed_stubfix|observed_l3_noedge> --levels EMX --seeds 0-499
    --workers 7 --out reports/lidar_demo/emx_baselines/<b|a|c>`), started 03:13 from 8e101c4;
  - process group 95152 (chain script 95163; eval 95170 for config b); `RUNNING.lock` in the config's folder holds the
    eval PID; progress `reports/lidar_demo/emx_baselines/<b|a|c>.log`, `chain.log` ends with "done";
  - resumable (finished configs are skipped); to stop: `kill -- -95152`, then confirm with ps.
  - Nothing else may run until it has finished.
- Uncommitted: `docs/report/report.pdf` and `report.tex` (Can's edits, not touched by Claude); `reports/status/`
  handoff notes; `reports/lidar_demo/emx_baselines/` (run in progress).

- EMX baselines finished 03:36 (`reports/lidar_demo/emx_baselines/`): (b) 97.7/0.0/1.9, (a) 98.7/0.0/1.0, (c)
  97.9/0.0/1.9; EMX baseline = (a) by the rule. The model-or-system runs started 03:36 (item 1b).

## 3. Frozen baselines (per level, chosen from baseline runs alone)
- (b) stub fix + L3 at **L0**: `reports/lidar_demo/l0_rerun/b/`.
- (a) pre-L3 + stub fix at **L1-L4**: `reports/lidar_demo/l0_rerun_distdrift/a/` (distance-proportional drift).
- (c) (b) without edge memory, reported alongside: `l0_rerun/c/` (L0), `l0_rerun_distdrift/c/` (L1-L4).
- EMX level: chosen by the same rule from `reports/lidar_demo/emx_baselines/` once it exists.

## 4. COMPARISON.md: reviewed (Can, 2026-11-27)
Headline: GoalFlow is the safest planner at every level and matches (c) on success at L3-L4 with fewer collisions; the
success gap is stalls (L0-L1 mostly truly blocked, L2-L4 mostly filter false alarms). Door flips at L0-L2 trigger
lambda3 (pre-registered); track exits 11 / 10 at L0 / L1 vs 3 / 1.

## 5. Queue (updated 2026-11-27; final test run)

**Frozen at f3f4a51 (DEVIATIONS "FREEZE"):** `goalflow_final` = circles + edge critic (no memory fix); (a)+filter as
pre-registered. **Running (approved): final test-seed run**, seeds 400000-400499 x L0-L4, one at a time: goalflow_final
(5 workers, ~4.5 h) -> (a)+filter -> (a) -> (b) -> (c) (7 workers each), then `FINAL_COMPARISON.md`.
`nohup ./scripts/run_final_test.sh > /dev/null 2>&1 &`, output `reports/lidar_demo/final_test/`, log `chain.log` ends with
"end"; each eval writes `RUNNING.lock`. Started 21:54 from 99434c0, process group 11915 (stop: `kill -- -11915`, confirm ps). **No changes of any kind after the numbers; nothing starts after it.**

**Final test run DONE 2026-11-28 04:29** (`reports/lidar_demo/final_test/FINAL_COMPARISON.md`; frozen configs, seeds
400000-400499 x L0-L4; no changes after these numbers). (a)+filter: collisions 0 / 0 / 0 / 0.2 / 0.0 %, success 93.2 /
94.9 / 93.2 / 91.3 / 86.0 %; goalflow_final: collisions 0 / 0 / 0 / 0.2 / 0.2 %, success 87.9 / 89.0 / 86.3 / 81.0 /
73.4 %, below the opponent, (c) (except L4, n.s.) and (a)+filter at every level.

**Juno-conditions track (research; PR #7; plan in DEVIATIONS "Juno-conditions track", Amendment 2 status):**
presets `sem_course_w12` / `sem_course_w14` on the generic track (25 m sector, pins only, edge-marker cones, stop line
+ board, 30 s stall limit), `slow_not_stop` for every planner, dev seeds 800000-800499, both presets reported
separately. **Phase 1 (code) done 2026-11-28:** `src/gfsem/sim/sem.py`, `track_loader.py` (optional polyline file),
distance-based waypoints behind `--waypoints` / `RolloutConfig(mode="distance")`, `eval_corridor.py --scene-preset
--slow-mode`; existing configs reproduce their logged rows; renders in `reports/lidar_demo/sem_course/renders/`.
**Seed-0 Juno training DONE (Kaggle, 2026-12-03):** registered version 377392911 in `runs/l2_juno_seed0/` (complete,
loads in the planner); dup1 / dup2 to be downloaded by Can (reproducibility check only). Seeds 1-2 pre-registered
(fixed steps A 1976 / B <= 19945, best + last checkpoint, mean and range); notebook has `SEED`. **Next: Can runs seed 1
then seed 2 on Kaggle; GoalFlow dev evaluation vs (a) waits for Can's go. Nothing running.**
**Phase 2 baselines DONE 2026-11-29 22:15** (`reports/lidar_demo/sem_course/baselines/COMPARISON.md`): opponent
proposal (a) at every level on both presets (3 ties, see DEVIATIONS); (a)+filter worse than (a) at L3-L4 (filter-only
stalls); summaries rebuilt after the stalled-column fix. **Waiting for Can: opponent confirmation; Kaggle training.
Nothing running.**
**Phase 3 DONE 2026-11-29** (Mac only; Kaggle CPU failed the identity rule: `targets` differ by 8.9e-16): 330/330
shards in 314 min (069ca0b), 1,254,628 train + 125,029 val frames; memmaps `data/sim_juno/mm_juno_{train,val}`, scene
index `scenes_juno_{train,val}.npz`; private upload folders `data/kaggle_upload/gfsem-juno-{data,init}` (8.05 GB + 0.04
GB, SHA-256 manifest; replace KAGGLE_USERNAME before a CLI upload). Training: `kaggle/train_juno.ipynb` (Python 3.10
venv with the Mac's versions; GPU T4 x2, training commit 75f6019, one process per GPU, effective batch 64; gradient equivalence checked, max
diff 0.0). **Next: Can uploads the datasets and runs the notebook; Mac runs the full Phase 2 baselines after Can's go.
Nothing running.**
Earlier: **smoke check 2026-11-28: stop rule triggered** (DEVIATIONS "Smoke check result": edge-fill width 12 m on the 14 m
preset, creeping after emergency stops, stop-line accounting); fixes proposed, waiting for Can; data generation held.
**Next (approved order, each stops for review):** 2 smoke check (teacher + (a)+filter, seeds 800000-800039 x L0/L4,
both presets) -> 3 data generation + memmap + Kaggle upload folder -> 4 Kaggle training while the Mac runs the full
baselines -> 5 opponent per preset recorded before any GoalFlow evaluation. Nothing running.

**Follow-ups DONE 07:56 (DEVIATIONS "Follow-up results"):** nofix not ported (2 vs 1 collisions pooled, L3 1 vs 0;
within noise, rule applied as registered); (a)+filter and nofix unaffected by juno_bangbang (0 collisions); GoalFlow
juno: collisions from the brake delay (delay 0: 32 -> 1), success collapse from the speed below its 3 m/s training speed.
Nothing running; nothing approved.

**Was approved, after the final run (DEVIATIONS "Follow-ups after the final run"; one at a time):** (1)
`observed_stubfix_filter_nofix` on dev 0-499 x L0-L4 (port to the car unless its collisions exceed (a)+filter's);
(2) (a)+filter and nofix under juno_bangbang, seeds 0-99 x L0/L2/L4, collisions split while braking / not; (3)
GoalFlow juno cause test: constant 2.0 m/s, juno with brake delay 0. **Running since 04:5x:**
`nohup ./scripts/run_followups.sh > /dev/null 2>&1 &`, output `reports/lidar_demo/followups/`, ~3.5 h; progress lines
are appended at the end of this file.

**Waiting for Can after the final run:** GoalFlow juno_bangbang separating test (optional); item 7 for (a)+filter (EMX
shift, roof mount); item 9 (brake column, seed 190/399 render fix, Orin expansion budget).

**Results today (details in DEVIATIONS and the report folders):**
- Combined run (`reports/lidar_demo/l3_goalflow/full_goalflow_l3_combined/COMPARISON.md`, McNemar + stall overlap
  included): success vs (a) significantly lower at every level (p <= 1e-3); vs (c) not significant at L0 / L3 / L4.
- L4 collisions of the circles run (seeds 93, 443): memory position drift, remembered circle 0.26-0.31 m off; the
  filter saw 0.16-0.19 m clearance, the truth was -0.08 to -0.11 m; radius and lookup fine (`l4_collisions/`).
- **(a)+filter** (`reports/lidar_demo/a_filter/`, seeds 0-499): success / collision / stalled % L0 94.8 / 0.0 / 4.4,
  L1 96.2 / 0.0 / 3.6, L2 96.4 / 0.0 / 3.6, L3 95.2 / 0.0 / 4.8, L4 85.5 / 0.2 / 13.8 (vs (a) L4 93.1 / 2.3 / 4.4). The
  safety transfers: collisions fall to ~0 for a cost of 0-2.3 points of success at L0-L3 and 7.6 at L4 (stalls). It
  beats `goalflow_l3_combined` on both success and collisions at every level.
- Latency, single worker (`l3_goalflow/latency/goalflow_l3_combined.json`, 12 episodes, 1,479 replans): 152 ms per
  replan; rollout 86 ms (56%), flow sampling 33, safety filter 10, encoder 6, edge critic 6, scorer 4, raster 2.5,
  circles + memory 0.9, goal selection 0.8, other 3.
- EMX pitch check, roof mount (`reports/lidar_demo/mounting/pitch_check.md`): pitch 5-8 deg give the same hits and circle
  rates (cones 34 / 21 / 15 / 11 / 8 returns at 10-30 m, circle 100 / 100 / 96 / 96 / 82%; bollards 100%); at 9 deg far
  bollards lose returns (circle 95-98% at 15-25 m, 90% at 30 m). The 2D sim does not model vertical beam count, so this
  only separates the top-beam cut-off; recommendation 7-8 deg stands.

## 6. Can's TODO
- LiDAR optical centre x (from the rear axle), height, pitch.
- Windshield top edge and base (x, height); nose top (x, height); front and rear overhang.
- At first power-on: check the point cloud for a fixed cluster on the glass or hood.
- Body crop box in AD-SEM at bring-up.
- Speed control: from the SEM stop-sign recording (if it exists) brake decel and command-to-braking delay, otherwise a
  short logged brake test at 8 km/h; a coast-down from 8 km/h with the valve closed (coast decel); valve-open accel in
  the 6-8 km/h band and the valve delay.

## 7. Rules (verbatim)
- validation and dev seeds only;
- never tune on test seeds, and the test split never drives decisions;
- seeds: dev 0-499, train 100000+, val 200000+, EMX shift 250000+, spent test 300000+, fresh test 400000+;
- read logs before any delete or relaunch;
- kill the whole process group and confirm with ps before relaunching; one run per output folder (RUNNING.lock);
- keep >=5% CPU idle;
- public repo: no raw recording names, no personal names, no images of people; don't commit the Juno data sheet;
- never modify the AD-SEM repo, launch files or Nav2 configs; don't delete raw data;
- no force-push over Can's commits (rebase);
- commits end with Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com> plus the session line; messages lean.

## Chain after the combined run (approved by Can 2026-11-27; one at a time, no review stops)

Order: 2 McNemar + stall overlap (in COMPARISON.md) -> 3 the two L4 collisions (diagnose, report, no fix) -> (a)+filter
(seeds 0-499 x L0-L4) -> 4 latency profile (single worker) -> 6 EMX pitch check (roof) -> 5 juno_bangbang (combined
GoalFlow + (a), (b), (c); seeds 0-99 x L0/L2/L4) -> 8 scene overlap. Script `scripts/run_chain_after_combined.sh`, log
`reports/lidar_demo/chain_after_combined.log`. Not approved (wait for Can): item 7 (EMX shift check, GoalFlow at EMX,
roof-mount shift), item 9. Progress lines below are appended by the script as items finish.

- 11-27 19:14 item 2 McNemar + stall overlap: exit 0 (COMPARISON.md of combined and circles runs)
- 11-27 19:14 item 3 L4 collisions diagnosed: exit 0 (reports/lidar_demo/l3_goalflow/l4_collisions/)
- 11-27 19:45 (a)+filter run: exit 0 (reports/lidar_demo/a_filter/)
- 11-27 19:50 item 4 latency profile: exit 0 (reports/lidar_demo/l3_goalflow/latency/)
- 11-27 19:50 item 6 EMX pitch check: exit 0 (reports/lidar_demo/mounting/pitch_check.md)
- 11-27 20:46 item 5 juno_bangbang: GoalFlow exit 0, baselines last exit 0 (reports/lidar_demo/juno/)
- 11-27 20:52 item 8 scene overlap: exit 0 (reports/lidar_demo/scene_overlap/)
- 11-27 20:52 chain done
- 11-28 05:07 follow-up 1 nofix on dev 0-499 x L0-L4 done (reports/lidar_demo/followups/nofix_dev/)
- 11-28 05:19 follow-up 2 juno for (a)+filter and nofix done
- 11-28 07:55 follow-up 3 GoalFlow juno cause test done
- 11-28 07:55 follow-ups done
