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
light braking and EMX beams. It uses 6 workers and takes **about 12–15 h**, a projection from the resume test (see below). R1–R6 come before R7–R12. **One run at a time**:
`start` refuses while any evaluation is running, and a run never starts the next one.

Projection: 12 w12 L4 episodes averaged about 220 replans at about 480 ms per plan, so about 125 s of planning per episode;
2,500 episodes / 6 workers ≈ 14.5 h. `status` shows the real rate and ETA once a run is going.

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

## What a run folder holds

- `rows.jsonl`: one line per finished episode, appended as it finishes.
- `times.txt`: start, stop and end times, episodes done at each, the commit, the process group and the exit code.
- `run.log`: the evaluation's output.
- `run_env.jsonl`: CPU, library versions and thread settings, one line per start.
- `PGID`: the process group.
- When all 2,500 episodes are done: `results.csv`, `summary.md` and `plan_times.csv` (not committed).

Planning latency is not modelled in the closed loop. A plan is applied in the step it is computed; `plan_ms` is
measured only.
