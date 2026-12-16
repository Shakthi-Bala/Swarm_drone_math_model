# Phase 5: CBBA bundle assignment

`buzz/phases/phase5_cbba.bzz` -- decentralized CBBA (Choi, Brunet, How 2009). Every drone bids for an
ordered bundle of 8 slots (one per formation, show order) minimising total distance, and the
swarm reaches consensus over the radio. Navigation is straight-line (swap in ORCA at `nav_velocity`).

How it runs: drones hover on the launch pad for PLAN_TIME (45 s) while CBBA runs, then the show
clock starts. So every Phase 5 command uses `--duration 275` (= 45 + 230) and `--start-offset 45`.

## Run (real ARGoS)
    cd argos_env
    .venv/bin/python tools/run.py buzz/phases/phase5_cbba.bzz --name p5_cbba --duration 275
    .venv/bin/python tools/analyze.py results/p5_cbba --segment-time 25 --start-offset 45 --csv results/p5_compare.csv
    .venv/bin/python tools/phase5_report.py results/p5_cbba --segment-time 25 --start-offset 45
    .venv/bin/python tools/render.py results/p5_cbba --segment-time 25 --start-offset 45 --gif

Everything lands in `results/p5_cbba/` (plots/ included) plus `results/phase5_summary.csv`.

## Sweeps
    for r in 3 4 5; do .venv/bin/python tools/run.py buzz/phases/phase5_cbba.bzz --name p5_range$r --comm-range $r --duration 275; done
    .venv/bin/python tools/phase5_report.py results/p5_range3 results/p5_range4 results/p5_range5 --start-offset 45

## Without ARGoS (Python stand-in, same protocol and dynamics)
    python3 emulator/emu_phase5.py --name emu_p5_cbba
    python3 tools/phase5_report.py results/emu_p5_cbba --start-offset 45
