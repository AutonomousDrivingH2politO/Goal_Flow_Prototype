# GoalFlow dev evaluation on the Mac: runbook

Protocol and run table: `docs/DEVIATIONS.md`, "GoalFlow dev evaluation on the Mac". Every command is run from the repo
root in a normal terminal. Nothing here needs Claude Code or the network.

| Run | Checkpoint | Training seed | Preset | Folder |
|---|---|---|---|---|
| R1 | B_best | 0 | w12 | `R1_seed0_B_best_w12/` |
| R2 | B_best | 0 | w14 | `R2_seed0_B_best_w14/` |
| R3 | B_best | 1 | w12 | `R3_seed1_B_best_w12/` |
| R4 | B_best | 1 | w14 | `R4_seed1_B_best_w14/` |
| R5 | B_best | 2 | w12 | `R5_seed2_B_best_w12/` |
| R6 | B_best | 2 | w14 | `R6_seed2_B_best_w14/` |
| R7–R12 | B | same order as R1–R6 | | `R7_seed0_B_w12/` … `R12_seed2_B_w14/` |

Each run is goalflow_juno on dev seeds 800000–800499 × L0–L4 (2,500 episodes), with the roof mount, juno_bangbang,
light braking and EMX beams. It uses 6 workers and 1 torch thread per worker, with the network on MPS and the rollout, critics and filter on CPU (setting E). It takes **about 5–6 h**. R1–R6 come before R7–R12. **One run at a time**:
`start` refuses while any evaluation is running, and a run never starts the next one.

That estimate comes from the speed check (DEVIATIONS "Mac thread setting and network device"): 24 w12 L4 episodes ran at
411 episodes/h, about 158 ms per plan. `status` shows the real rate and ETA once a run is going. Don't change
`WORKERS`, `TORCH_THREADS` or `GF_DEVICE` for R1–R12: the setting is fixed for all runs.

## Start run R<k> (also: resume)

```bash
cd Goal_Flow_Prototype          # the repo root (wherever it is on this Mac)
scripts/goalflow_eval.sh start R1
```

The run detaches from the terminal into its own process group under `caffeinate -i`, so you can close the terminal or
Claude Code, or lose wifi. `start` refuses in these cases:
- the run is already complete;
- another evaluation is running;
- the seed's weights have no passing check, or the checkpoint has changed since its check.

**Seeds 1 and 2:** once their weights are in `runs/l2_juno_seed1/` (or `seed2`), check them before their first run:

```bash
.venv/bin/python scripts/check_juno_weights.py --seed 1      # ~3 min; must print WEIGHTS CHECK PASSED
```

## Progress (episodes done / 2,500, ETA)

```bash
scripts/goalflow_eval.sh status R1     # done/total, %, RUNNING or not, rate and ETA, start/stop/end times
scripts/goalflow_eval.sh list          # one line for each of R1..R12
```

## Still alive?

```bash
scripts/goalflow_eval.sh alive R1      # lists the run's processes (caffeinate, bash, python + 6 workers); exit 1 if none
```

## Resume after a sleep, restart or kill

**Sleep:** a sleeping Mac pauses the run and it continues on wake, so there's nothing to do. `caffeinate -i` stops idle
sleep, but closing the lid or Apple menu → Sleep still sleeps the Mac.

**Restart, kill or crash:** the processes are gone. Run `status` (shows "not running" and the episodes kept), then:

```bash
scripts/goalflow_eval.sh start R1      # same command: continues from rows.jsonl, finished episodes are skipped
```

A line cut by the kill is dropped, and that episode is run again, so there are no duplicates.

## Stop cleanly

```bash
scripts/goalflow_eval.sh stop R1       # SIGTERM to the whole process group (SIGKILL after 20 s), checks nothing is left
```

Finished episodes stay in `rows.jsonl`; `start R1` continues later.

## When a run finishes: results are committed at once

A completed run commits its `summary.md`, `results.csv` and `times.txt` to git on its own. It's a local commit of those
three files only, whatever else is staged, and it isn't pushed. `status R1` shows the commit line. If it says
`COMMIT FAILED` (for example, git was busy), commit by hand:

```bash
D=$(ls -d reports/lidar_demo/sem_course/goalflow_eval/R1_*)
git add -- $D/summary.md $D/results.csv $D/times.txt
git commit -m "GoalFlow dev evaluation R1: summary, results.csv, times" -- $D/summary.md $D/results.csv $D/times.txt
```

Push when convenient. First check the PR is still open: `gh pr view 8 --json state`.

## What a run folder holds

- `rows.jsonl`: one line per finished episode, appended as it finishes.
- `times.txt`: start, stop and end times, episodes done at each, the commit, the process group and the exit code.
- `run.log`: the evaluation's output.
- `run_env.jsonl`: CPU, library versions and thread settings, one line per start.
- `PGID`: the process group.
- When all 2,500 episodes are done: `results.csv`, `summary.md` and `plan_times.csv` (not committed).

Planning latency is not modelled in the closed loop. A plan is applied in the step it is computed; `plan_ms` is
measured only.

## Diagnostics (read-only; nothing else running)

- `OMP_NUM_THREADS=1 .venv/bin/python scripts/latency_test.py --calls CALLS.pkl`: goalflow_juno variants A / B (no
  shadow) / C2 / C4 (overlap) on the same recorded scans (`profile_latency.py --capture CALLS.pkl`); writes
  `_profile/latency_test_<date>.json` (+ `.md` by hand). Profiling only, nothing in `src/` changes.
- `OMP_NUM_THREADS=1 .venv/bin/python scripts/check_vocab_teacher.py`: vocabulary coverage of the val teacher endpoints
  and teacher clearance to the true edge (val + R1's class-(ii) exit scenes); ~20 min, one process; writes
  `diagnostic_pre_r7/vocab_teacher_check.json` and `VOCAB_TEACHER.md`.
