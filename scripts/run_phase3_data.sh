#!/bin/bash
# Phase 3 (DEVIATIONS "Juno-conditions track"): juno_train then juno_val on the Mac, 6 workers, resumable
# (existing shards are skipped). One run per output folder: data/sim_juno/RUNNING.lock.
cd "$(dirname "$0")/.."
OUT=data/sim_juno; mkdir -p $OUT
if [ -f $OUT/RUNNING.lock ] && kill -0 "$(cat $OUT/RUNNING.lock)" 2>/dev/null; then echo "already running"; exit 1; fi
echo $$ > $OUT/RUNNING.lock
echo "start $(date) head $(git rev-parse --short HEAD)" >> $OUT/chain.log
SHARDS_ARG=${SHARDS:+--shards $SHARDS}
caffeinate -i nice -n 5 .venv/bin/python scripts/gen_sim_dataset.py --splits ${SPLITS:-juno_train,juno_val} --workers 6 \
    --out $OUT --platform mac $SHARDS_ARG >> $OUT/gen.log 2>&1
echo "gen exit $? $(date)" >> $OUT/chain.log
rm -f $OUT/RUNNING.lock
