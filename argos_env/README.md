# Indoor drone-show environment (ARGoS + Buzz)

This is a simulation environment for the course project: 50 drones in a 20 × 20 × 8 m room flying through a sequence of formations. Every drone runs the same Buzz script. It knows only its own position and velocity, the show file, and what nearby drones send it over the radio. There is no central controller. All five phases are implemented as Buzz scripts; the [main README](../README.md) explains each one with its math, animations and a side-by-side comparison.

![The 50-drone show flying through its formations](docs/show.gif)

![Every formation of the default show, as flown in the simulator](docs/formations.png)

*The default show flown by `buzz/template.bzz` (straight-line flight, no collision avoidance) in the 20 × 20 × 8 m room. Colors identify drones; grey dots are their shadows on the floor. Rendered from the run's logged trajectories with `tools/render.py results/<name> --segment-time 25 --gif`.*

**Phase 1, ORCA collision avoidance:** two drones head-on, and 50 drones swapping across a sphere. Results, and the cases where ORCA fails, are in [docs/phase1/](docs/phase1/README.md).

| Two drones head-on | 50 drones swap across a sphere |
|---|---|
| ![Two drones sidestep each other with ORCA](docs/phase1/headon.gif) | ![50 drones swap to the opposite side of a sphere with ORCA](docs/phase1/antipodal.gif) |

## Requirements

- ARGoS 3 (`argos3`) and Buzz (`bzzc`), installed as in `../argos_buzz_installation.pdf`
- CMake, a C++17 compiler and Python 3

## Setup (once)

```bash
cd argos_env
./setup.sh
```

This builds the plugin and the ORCA unit test into `build/`, creates a Python environment in `.venv/` (numpy, matplotlib), generates the default show `formations/show50.csv` with a preview image `formations/show50.png`, and runs a 10 s headless smoke test.

## Running

```bash
# Headless: fast, writes results only
.venv/bin/python tools/run.py buzz/examples/naive_goto.bzz

# With the ARGoS window: press Play. F1/F2/F3 switch between corner, top and side cameras.
.venv/bin/python tools/run.py buzz/examples/naive_goto.bzz --gui

# Analyze one or more runs
.venv/bin/python tools/analyze.py results/naive_goto --segment-time 25

# 3D figure of every formation (+ animated GIF) from a run's trajectories
.venv/bin/python tools/render.py results/naive_goto --segment-time 25 --gif

# Phase 1: preassigned slots with ORCA collision avoidance
.venv/bin/python tools/run.py buzz/phases/phase1_orca.bzz --name show_orca
```

`buzz/examples/naive_goto.bzz` flies every drone straight to its preassigned slot with no collision avoidance. It is a working example and the unsafe baseline: 370 collisions over the default show.

To start a phase, copy the template and fill in its two TODOs (assignment and navigation):

```bash
cp buzz/template.bzz buzz/phase1.bzz
.venv/bin/python tools/run.py buzz/phase1.bzz --name phase1_seed1 --seed 1
```

Each run writes to `results/<name>/`. Use a different `--name` per run so results aren't overwritten.

## Phase 3 (modular): probabilistic assignment + optional claims + optional ORCA

`buzz/phases/phase3_modular.bzz` is the Phase 3 controller. Every drone picks a
formation slot probabilistically from local information (nearer slots weighted by
`exp(-beta * distance)`). Two independent layers are toggled with `--param`:

- `use_claims` — coordination in the assignment: a drone broadcasts the slot it
  wants and yields to any in-range neighbor that wants it from closer.
- `use_orca` — ORCA as a reactive local planner underneath the assignment
  (`orca_velocity`), bending the straight-line velocity to stay collision-free.

The two toggles give four configurations:

```bash
PHASE=buzz/phases/phase3_modular.bzz

# 1. Probabilistic baseline (no coordination, no avoidance)
.venv/bin/python tools/run.py $PHASE --name phase3_modular/baseline/seed1 --seed 1

# 2. Probabilistic + ORCA
.venv/bin/python tools/run.py $PHASE --name phase3_modular/orca/seed1 --seed 1 \
    --param use_orca=1

# 3. Probabilistic + Claims
.venv/bin/python tools/run.py $PHASE --name phase3_modular/claims/seed1 --seed 1 \
    --param use_claims=1

# 4. Probabilistic + ORCA + Claims
.venv/bin/python tools/run.py $PHASE --name phase3_modular/orca_claims/seed1 --seed 1 \
    --param use_orca=1 --param use_claims=1

# analyze / watch any run
.venv/bin/python tools/analyze.py results/phase3_modular/orca_claims/seed1 --segment-time 25
.venv/bin/python tools/render.py  results/phase3_modular/orca_claims/seed1 --segment-time 25 --gif
```

Default (no `--param`) is the baseline (both layers off). Other tunables:
`beta`, `pick_range` (assignment), `tau`, `radius`, `neighbors` (ORCA),
`claim_age`, `eps` (claims). ORCA needs the compiled plugin, so run `./setup.sh`
(or rebuild `build/`) first.

**Note on paths with spaces:** ARGoS fails to load files from a path containing a
space. If the repo lives under such a path, run through a space-free symlink, e.g.
`ln -sfn "<abs>/argos_env" /tmp/argosenv` and call the tools from `/tmp/argosenv`.

## Phase 4: single-item auction

Phase 4 replaces the Phase 3 assignment with a **distributed single-item auction**:
at each formation a drone bids on slots (value = `r0 - distance`), raises a slot's
price above the second-best by `eps`, and keeps the slot while it holds the highest
price (max-consensus over the radio). One auction per formation, one slot per drone.
Full write-up and results in [docs/phase4/](docs/phase4/README.md).

Three controllers in `buzz/phases/`:

- `phase4_auction.bzz` — the base auction.
- `phase4_auction_v2.bzz` — adds four improvement toggles (`freeze`, `switch`,
  `eps_scale`, `warm`) for the ablation study; only `eps_scale` helped.
- `phase4_auction_v3.bzz` — the **final decide-then-fly** controller: each drone
  freezes its position and hovers for a short `decide_time` while the auction
  settles (eps-scaled), then flies to its committed slot without re-bidding.

```bash
PHASE=buzz/phases/phase4_auction_v3.bzz

# final auction, assignment only
.venv/bin/python tools/run.py $PHASE --name phase4/v3/seed1 --seed 1 --param decide_time=3
# with ORCA underneath (collision-free)
.venv/bin/python tools/run.py $PHASE --name phase4/v3_orca/seed1 --seed 1 \
    --param decide_time=3 --param use_orca=1
# analyze / watch
.venv/bin/python tools/analyze.py results/phase4/v3/seed1 --segment-time 25
.venv/bin/python tools/render.py  results/phase4/v3/seed1 --segment-time 25 --gif
```

Tunables: `decide_time`, `pick_range`, `beta`→`r0`/`eps` (auction), `use_orca`,
`tau`, `radius`, `neighbors` (ORCA). The offline optimal assignment distance (the
Phase 4/5 yardstick) is computed with `scipy.optimize.linear_sum_assignment`.

## What a drone knows

| Source | Buzz name | Notes |
| --- | --- | --- |
| Own state ("odometry") | `odom.position`, `odom.velocity`, `odom.yaw` | Tables with `.x .y .z`. Position is exact by default (GPS with zero noise); `--odom-noise` adds Gaussian noise. Velocity is the drone's own finite difference. |
| Show clock | `tick`, `time` | Steps and seconds since start; identical on every drone. |
| Show file | `formation_count()`, `formation_size(f)`, `formation_slot(f, i)`, `formation_name(f)` | Loaded on every drone before launch. Formation 0 is the launch pad. Slot `i` of every formation is drone `i`'s preassigned target. |
| Constants | `cfg.num_drones`, `cfg.max_speed`, `cfg.radius`, `cfg.comm_range`, `cfg.room_size`, `cfg.dt` | Same on every drone. |
| Own id | `id` | 0 … N−1 |
| Neighbors | `neighbors.broadcast/listen`, `neighbors.foreach`, `stigmergy.create(...)` | Standard Buzz, over a radio of range `--comm-range` (default 5 m) and `--rab-size` bytes per drone per step (default 2000). Messages arrive one step later. |
| Actuator | `set_velocity(vx, vy, vz)` | World-frame velocity in m/s, capped at `cfg.max_speed`. Lasts one step: a script that stops calling it hovers. |
| Collision avoidance | `orca_velocity(pref, nbr, p)` | 3D ORCA, computed on the drone from its own state and `nbr`. `p` is a table `{.tau, .radius, .max_neighbors, .walls}`. Returns the velocity closest to `pref` that keeps clear of neighbors (and walls/ceiling if `.walls = 1`). Implemented in `plugin/orca.cpp`. |
| Experiment parameters | `params`, `param(name, default)` | Numbers passed with `run.py --param KEY=VALUE`, so sweeps don't need script edits. |

`buzz/lib/show.bzz` adds helpers on top of these:

- **3D vectors:** `v3.new/add/sub/scale/dot/len/dist/limit`.
- **Neighbor table:** call `nbr_init()` once. Each step, call `nbr_update(max_age)` first, then `command(v)`, then `nbr_share()`. `nbr[rid]` holds `.p` (position, extrapolated to the current tick), `.v` (the velocity that drone last commanded) and `.tick` for each drone heard within `max_age` ticks.
- **Show schedule:** `show_formation_at(time, seg_time)` gives the current target formation, with each formation getting `seg_time` seconds.
- **Motion:** `vel_toward(target, gain)` gives a straight-line velocity toward a point, and `command(v)` sends a velocity.

Buzz reference: `~/argos_install/buzz/doc/api.md`. `math.floor` and `math.round` exist although that document doesn't list them.

## Run options (`tools/run.py --help`)

| Option | Default | Use |
| --- | --- | --- |
| `--formations` | `formations/show50.csv` | Show file (also fixes the number of drones) |
| `--duration` | 230 | Seconds; the default show is 9 formations × 25 s |
| `--seed` | 1 | ARGoS random seed (Buzz `math.rng` is seeded from it) |
| `--max-speed` / `--max-accel` | 1.0 / 2.0 | Vehicle limits (m/s, m/s²) |
| `--radius` | 0.35 | Drone radius exposed to scripts; also the wall-contact distance |
| `--collision-distance` | 0.7 | Center distance counted as a drone–drone collision |
| `--comm-range`, `--rab-size` | 5.0, 2000 | Radio range (m) and bytes per drone per step |
| `--odom-noise` | 0 | Position noise std dev (m) |
| `--room` | 20,20,8 | Room size (m); centered on x = y = 0, floor at z = 0 |
| `--log-every` | 5 | Trajectory log period (ticks; 10 ticks = 1 s) |
| `--param KEY=VALUE` | | Number visible to the script as `params.KEY`; repeatable |
| `--gui`, `--no-run` | | Open the window; only write the experiment |
| `--frames N` | | Render without a window and save a PNG every N ticks to `results/<name>/frames/` (for figures and videos; no Buzz overlay) |

## Outputs (`results/<name>/`)

| File | Contents |
| --- | --- |
| `summary.json` | Drone–drone and wall collisions, minimum separation (with tick and pair), path length per drone, mean and total |
| `metrics.csv` | Per tick: minimum separation, pairs in contact, cumulative collisions |
| `collisions.csv` | One row per collision onset: time, type, drones, distance |
| `trajectory.csv` | Position and velocity of every drone every `--log-every` ticks |
| `experiment.argos`, `config.json`, `formations.csv`, `script.bo` | Exact inputs, to reproduce the run |
| `plots/` | `timeline.png` and `paths.png` from `analyze.py`; `formations.png` and `show.gif` from `render.py` |

A collision is counted when two drones come closer than `--collision-distance`, and counted once per contact, not once per tick.

`analyze.py` measures completion two ways, both with tolerance `--tol` (default 0.3 m):

- **Occupancy:** a slot is filled when any drone is near it, whoever was assigned to it. Use it for Phases 2–5. It reports `best_F`, `end_F` (at the end of the formation's window) and `t_full_F` (first time every slot is filled).
- **Own slot:** drone i is at slot i, its preassigned target. Use it for Phase 1. It reports `own_end_F`, `t_mean_F` (mean time for a drone to reach its slot) and `t_last_F` (time until every drone is at its slot).

Times count from the start of the formation's window (`--segment-time`). When drones swap places, occupancy is complete from the start, which is why Phase 1 uses the own-slot measure. Pass `--csv` to write a comparison table across runs.

## Formations

```bash
.venv/bin/python tools/gen_formations.py --drones 50 --shapes ring,sphere,heart,helix,box,wall,wave,land \
    --out formations/show50.csv --plot
```

- **Shapes:** `ring sphere heart helix box wall wave land`. `land` returns to the launch pad.
- **`--scale`:** shrinks or grows the airborne shapes. Use it for density sweeps, e.g. 0.6, 0.8, 1.0.
- **`--pad-spacing`:** sets the launch grid spacing.
- **`--preassign shuffle`:** randomizes which drone gets which slot.
- **Checks:** the generator warns when slots in a formation are closer than `--min-sep` and refuses shapes that don't fit the room.
- **Test scenarios:** `tools/gen_scenario.py headon` (two drones flying at each other) and `tools/gen_scenario.py antipodal --drones N --radius R` (N drones on a sphere, each flying to the opposite point). Drones start in the air at formation 0 and fly to formation 1.
- **Your own formations:** any CSV with the columns `formation,name,slot,x,y,z` works, provided formation 0 is the launch pad, every formation has N slots, and slots are numbered 0 … N−1.

## Rendering

`tools/render.py` draws a run in 3D from its logged trajectory: one panel per formation (`--segment-time`) or at chosen times (`--times 0,5,10`), with `--trail` seconds of path behind each drone, `--zoom` to fit the view to where the drones flew, and `--gif` for an animation (`--gif-until` to stop it early).

## Simulation model and limitations

- **Motion is modelled by this environment, not by ARGoS physics.** In the installed ARGoS 3.0.0-beta59 package, the `pointmass3d` engine does not move quadrotors: velocity commands reach the drone but its position never changes. So `plugin/show_loop_functions.cpp` integrates each drone's motion itself every tick. Velocity tracks the command at up to `--max-accel`, and walls, floor and ceiling are hard limits.
- **Drones pass through each other.** Contacts are detected and counted, not simulated.
- **The radio is ideal within range:** no packet loss and no occlusion, but bandwidth is limited by `--rab-size` bytes per drone per step. Messages that don't fit in this step's packet wait for the next step, so heavy traffic adds delay. A single message larger than one packet is discarded and logged as `Discarded oversize message` in `argos.log`. Keep bid tables smaller than `--rab-size`, or raise it.
- **The monitor's ground truth is never visible to the drones.** Only `odom`, the radio and the show file are.

## Layout

```
argos_env/
  setup.sh                 build + Python env + default show + smoke test
  CMakeLists.txt
  plugin/                  C++: drone controller (Buzz API above), ORCA, dynamics + monitor, show loader
  tests/orca_test.cpp      ORCA solver check without ARGoS (ctest --test-dir build)
  buzz/lib/show.bzz        shared Buzz helpers
  buzz/template.bzz        starting point for a phase
  buzz/phases/             one controller per phase: phase1_orca, phase2_greedy(_claims),
                           phase3_modular, phase4_auction(_v2, _v3), phase5_cbba
  buzz/examples/           naive_goto.bzz (no avoidance)
  emulator/                Python stand-in for Phase 5 (same CBBA protocol, no ARGoS needed)
  formations/              show files and test scenarios (+ preview PNG)
  experiments/             phase1.sh (sweeps) and phase1_report.py (figures, tables)
  docs/                    write-ups, figures and videos for each phase (docs/phase1 ... phase5)
  report/                  written report (report.tex, report.pdf)
  figures/                 its figures, drawn by tools/report_figures.py
  slurm/                   Blender render job for a GPU cluster
  tools/                   gen_formations.py, gen_scenario.py, run.py, analyze.py, render.py,
                           optimal.py (shortest possible distance, centralized),
                           phase5_report.py, blender_render.py, blender_title.py
  results/                 run outputs (not tracked by Git)
```
