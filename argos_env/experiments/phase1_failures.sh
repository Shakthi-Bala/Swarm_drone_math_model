#!/bin/bash
# Phase 1 failure cases: where ORCA breaks down or degrades.
#
#   headon_nojitter    perfectly symmetric head-on, no perturbation
#   headon_comm1.5     radio range 1.5 m, below tau x closing speed (6 m)
#   headon_selfish     drone 1 ignores ORCA and flies straight
#   antipodal50_*      50-drone sphere swap with one non-cooperating drone,
#                      or with odometry noise (sigma 0.05 m and 0.1 m)
#
# Results go to results/fail/. Takes about 10 minutes.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python
R=buzz/phases/phase1_orca.bzz

run() {  # name formations duration seed [run.py options...]
  local name=$1 formations=$2 duration=$3 seed=$4; shift 4
  if [ -f "results/fail/$name/summary.json" ]; then echo "skip $name"; return; fi
  $PY tools/run.py $R --formations "$formations" --duration "$duration" --seed "$seed" \
    --param segment_time="$duration" --name "fail/$name" "$@" | grep -E '^done' | sed "s|^|$name: |"
}

run headon_nojitter formations/headon.csv 30 1 --param jitter=0
run headon_comm1.5 formations/headon.csv 30 1 --comm-range 1.5
run headon_selfish formations/headon.csv 30 1 --param selfish_id=1
run antipodal50_noise0.05_s1 formations/antipodal50.csv 60 1 --odom-noise 0.05
for seed in 1 2 3; do
  run antipodal50_selfish_s$seed formations/antipodal50.csv 60 $seed --param selfish_id=0
  run antipodal50_noise0.1_s$seed formations/antipodal50.csv 60 $seed --odom-noise 0.1
done
