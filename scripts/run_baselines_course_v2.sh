#!/bin/bash
# Course v2 classical baselines (DEVIATIONS "COURSE V2 FINAL SPEC" + "COURSE V2 DECISIONS", Can 2026-12-07): (a), (a)+filter,
# (c) at sem_course_v2_w12 and _w14, dev seeds 800000-800499 x L0-L4, simulator v3 (--odometry rigid --maploc bounded), roof
# mount, EMX beams, juno_bangbang, light-brake slow mode; then the coast sensitivity ((a), w12, --coast-decel 0.05).
# One config at a time; resumable (configs with summary.md are skipped). Run detached:
#   nohup ./scripts/run_baselines_course_v2.sh > /dev/null 2>&1 &
cd "$(dirname "$0")/.."
D=reports/lidar_demo/sem_course/baselines_course_v2; LOG=$D/chain.log; mkdir -p $D
W=${WORKERS:-6}
if [ -f $D/RUNNING.lock ] && kill -0 "$(cut -d' ' -f1 $D/RUNNING.lock)" 2>/dev/null; then
  echo "chain already running (pid $(cut -d' ' -f1 $D/RUNNING.lock)); not starting"; exit 1; fi
echo "$$ $(date)" > $D/RUNNING.lock
trap 'rm -f $D/RUNNING.lock' EXIT
echo "start $(date) head $(git rev-parse --short HEAD) workers $W" >> $LOG
run() {  # out-name preset planner [extra args]
  local out=$D/$1
  [ -f $out/summary.md ] && { echo "$1 already done" >> $LOG; return; }
  echo "$1 ($3) start $(date)" >> $LOG
  OMP_NUM_THREADS=1 .venv/bin/python scripts/eval_corridor.py --planners $3 --levels L0,L1,L2,L3,L4 --seeds 800000-800499 \
      --workers $W --mount roof --speed-mode juno_bangbang --scene-preset $2 --slow-mode brake --beams emx \
      --odometry rigid --maploc bounded --out $out ${@:4} > $out.log 2>&1
  echo "$1 exit $? end $(date)" >> $LOG
}
for cfg in "a observed_stubfix" "a_filter observed_stubfix_filter" "c observed_l3_noedge"; do
  set -- $cfg
  for w in w12 w14; do run sem_course_v2_${w}_$1 sem_course_v2_$w $2; done
done
run sem_course_v2_w12_a_coast005 sem_course_v2_w12 observed_stubfix --coast-decel 0.05
echo "end $(date)" >> $LOG
