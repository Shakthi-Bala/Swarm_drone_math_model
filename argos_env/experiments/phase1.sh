#!/bin/bash
# Phase 1 experiments: ORCA with preassigned slots.
#
#   crossing  N drones on a sphere (r = 3.5 m) swap to the antipodal point;
#             density grows with N. ORCA, 3 seeds; straight-line flight, 1 seed.
#   spacing   launch pad to a ring whose slot spacing goes from below to above
#             the ORCA protected distance (2 x 0.45 m). ORCA, 3 seeds.
#   margin    crossing with 100 drones and a larger protected radius (0.5 m).
#
# Results go to results/phase1/; summarize with experiments/phase1_report.py.
# Usage: experiments/phase1.sh [parallel runs, default 2]
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python
OUT=results/phase1
JOBS=${1:-2}
mkdir -p $OUT/formations

runs=()
for n in 10 25 50 75 100 125; do
  f=$OUT/formations/crossing_n$n.csv
  $PY tools/gen_scenario.py antipodal --drones $n --radius 3.5 --out $f > /dev/null
  for seed in 1 2 3; do
    runs+=("buzz/phases/phase1_orca.bzz $f 90 phase1/crossing_n${n}_orca_s$seed $seed")
  done
  runs+=("buzz/examples/naive_goto.bzz $f 90 phase1/crossing_n${n}_naive_s1 1")
done
for scale in 0.8 1.0 1.2 1.4 1.5; do
  f=$OUT/formations/spacing_s$scale.csv
  $PY tools/gen_formations.py --drones 50 --shapes ring --scale $scale --min-sep 0 --out $f > /dev/null
  for seed in 1 2 3; do
    runs+=("buzz/phases/phase1_orca.bzz $f 40 phase1/spacing_s${scale}_orca_s$seed $seed")
  done
done

for seed in 1 2 3; do
  runs+=("buzz/phases/phase1_orca.bzz $OUT/formations/crossing_n100.csv 90 phase1/margin_n100_r0.5_s$seed $seed radius=0.5")
done

one() {
  read -r script formations duration name seed extra <<< "$1"
  local params=(--param segment_time="$duration")
  [ -n "${extra:-}" ] && params+=(--param "$extra")
  if [ -f "results/$name/summary.json" ]; then echo "skip $name"; return; fi
  .venv/bin/python tools/run.py "$script" --formations "$formations" --duration "$duration" \
    --seed "$seed" "${params[@]}" --name "$name" --threads 4 --log-every 5 \
    | grep -E '^done' | sed "s|^|$name: |"
}
export -f one
printf '%s\n' "${runs[@]}" | xargs -P "$JOBS" -I{} bash -c 'one "$@"' _ {}
echo "all runs finished"
