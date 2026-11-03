# Indoor drone-show environment (ARGoS + Buzz)

This is a simulation environment for the course project: 50 drones in a 20 × 20 × 8 m room flying through a sequence of formations. Every drone runs the same Buzz script. It knows only its own position and velocity, the show file, and what nearby drones send it over the radio. There is no central controller. The environment does not implement Phases 1–5. You write those as Buzz scripts.

![The 50-drone show flying through its formations](docs/show.gif)

![Every formation of the default show, as flown in the simulator](docs/formations.png)

*The default show flown by `buzz/template.bzz` (straight-line flight, no collision avoidance) in the 20 × 20 × 8 m room. Colors identify drones; grey dots are their shadows on the floor. Rendered from the run's logged trajectories with `tools/render.py results/<name> --segment-time 25 --gif`.*

## Requirements

- ARGoS 3 (`argos3`) and Buzz (`bzzc`), installed as in `../argos_buzz_installation.pdf`
- CMake, a C++17 compiler and Python 3

## Setup (once)

```bash
cd argos_env
./setup.sh
```

This builds the plugin into `build/`, creates a Python environment in `.venv/` (numpy, matplotlib), generates the default show `formations/show50.csv` with a preview image `formations/show50.png`, and runs a 10 s headless smoke test.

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
```

`buzz/examples/naive_goto.bzz` flies every drone straight to its preassigned slot with no collision avoidance. It is a working example and the unsafe baseline: 370 collisions over the default show.

To start a phase, copy the template and fill in its two TODOs (assignment and navigation):

```bash
cp buzz/template.bzz buzz/phase1.bzz
.venv/bin/python tools/run.py buzz/phase1.bzz --name phase1_seed1 --seed 1
```

Each run writes to `results/<name>/`. Use a different `--name` per run so results aren't overwritten.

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

`buzz/lib/show.bzz` adds helpers on top of these:

- **3D vectors:** `v3.new/add/sub/scale/dot/len/dist/limit`.
- **Neighbor table:** call `nbr_init()` once, then `nbr_share()` every step. `nbr[rid]` then holds `.p` (position), `.v` (velocity) and `.tick` for each drone in radio range; `nbr_prune(age)` drops stale entries.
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

A collision is counted when two drones come closer than `--collision-distance`, and counted once per contact, not once per tick. `analyze.py` treats a slot as filled when any drone is within `--tol` (default 0.3 m), so completion does not depend on who was assigned where. It reports the best completion per formation, the completion at the end of its window, and the time to full completion within the window (`--segment-time`). Pass `--csv` to write a comparison table across runs.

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
- **Your own formations:** any CSV with the columns `formation,name,slot,x,y,z` works, provided formation 0 is the launch pad, every formation has N slots, and slots are numbered 0 … N−1.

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
  plugin/                  C++: drone controller (Buzz API above), dynamics + monitor, show loader
  buzz/lib/show.bzz        shared Buzz helpers
  buzz/template.bzz        starting point for a phase
  buzz/examples/           naive_goto.bzz (no avoidance)
  formations/              show files (+ preview PNG)
  docs/                    README images
  tools/                   gen_formations.py, run.py, analyze.py, render.py
  results/                 run outputs (not tracked by Git)
```
