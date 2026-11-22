# Phase 1: safe navigation with ORCA

Every drone has a preassigned slot in each formation (drone i takes slot i) and must get there without hitting the others. Each drone runs Optimal Reciprocal Collision Avoidance (ORCA) [1] in 3D on board, using only its own odometry and what its neighbors broadcast over the radio. Nothing is planned centrally.

| Two drones head-on | 50 drones swap across a sphere |
|---|---|
| ![Two drones sidestep each other with ORCA](headon.gif) | ![50 drones swap to the opposite side of a sphere with ORCA](antipodal.gif) |

![The full 50-drone show flown with ORCA](show.gif)

*Rendered from the simulator's logged trajectories (`tools/render.py ... --gif`). Colors identify drones; grey dots are their shadows on the floor.*

## How it works

**Each control step (10 Hz), every drone:**

1. Refreshes its neighbor table from the radio (`nbr_update`). Each entry holds a neighbor's position, extrapolated to the current tick, and the velocity that neighbor last commanded.
2. Computes a preferred velocity: straight at its slot, at most 1 m/s, slowing down within 1 m of the slot (`vel_toward`). A tiny random perturbation (±0.01 m/s per axis) breaks perfectly symmetric situations, which otherwise freeze.
3. Calls `orca_velocity`, which:
   - builds one half-space of allowed velocities per neighbor, for the 10 closest, plus one per wall or ceiling within reach;
   - solves a small 3D linear program for the allowed velocity closest to the preferred one;
   - if no velocity satisfies every constraint, returns the one that violates them least.
4. Commands that velocity, then broadcasts its position, the commanded velocity and the current tick.

**The ORCA half-space for one neighbor:**
- **Velocity obstacle:** in relative-velocity space, the obstacle is a cone toward the neighbor, cut off by a sphere of radius 2r/τ centered at (neighbor's relative position)/τ.
- **Correction:** u is the smallest change to the current relative velocity that leaves the obstacle, and n is the direction of u.
- **Shared responsibility:** each drone takes half of the correction. Allowed velocities satisfy (v − (v_now + u/2)) · n ≥ 0.
- **Already overlapping:** the obstacle uses the 0.1 s control step instead of τ, so the drones separate immediately.

The linear programs follow the structure of the RVO2-3D library by the same authors. The code is in [`plugin/orca.cpp`](../../plugin/orca.cpp), the Buzz binding is `orca_velocity` in [`plugin/show_controller.cpp`](../../plugin/show_controller.cpp), and the drone script is [`buzz/phases/phase1_orca.bzz`](../../buzz/phases/phase1_orca.bzz).

### Parameters

| Parameter | Value | Why |
| --- | --- | --- |
| Time horizon τ | 3 s | Larger τ reacts earlier but is more cautious and slower. Ideally τ × closing speed ≤ radio range, i.e. 5 m ÷ 2 m/s = 2.5 s for two drones flying head-on at full speed. 3 s slightly exceeds that, so such a pair starts avoiding with less room than ORCA assumes; it didn't cause collisions in these runs, but it's a reason to try 2.5 s. |
| Protected radius | 0.45 m | The collision distance is 0.7 m (2 × 0.35 m). The extra 0.1 m per drone absorbs the acceleration limit, since ORCA assumes velocity changes instantly. |
| Neighbors considered | 10 closest | Keeps each linear program small; distant drones can't reach you within τ. |
| Max speed / acceleration | 1 m/s / 2 m/s² | The vehicle limits of the environment. |

All of these can be changed per run, e.g. `--param tau=4 --param radius=0.5`.

### Keeping the information consistent

The first version collided 29 times in the 50-drone sphere swap, while the same solver with perfect information collided zero times. The cause was inconsistent information. Neighbors' positions arrived one step late, and the velocity they reported was a measured one from two steps back. Two drones then based their halves of the shared avoidance on different numbers, so they oscillated and drifted into each other.

The fix matches how RVO2 itself works:
- Each drone broadcasts the velocity it just **commanded**, with a timestamp.
- Receivers extrapolate the neighbor's position by the message age.
- Each drone uses its own last command as its velocity inside ORCA.

After this change, the 50-drone swap had zero collisions.

## Reproducing

```bash
cd argos_env
ctest --test-dir build                       # solver check without ARGoS
experiments/phase1.sh                        # all sweep runs, ~40 min (2 in parallel)
experiments/phase1_failures.sh               # failure cases, ~10 min
.venv/bin/python experiments/phase1_report.py   # figures and tables below
```

## Results

All runs use the 20 × 20 × 8 m room, 1 m/s top speed and 2 m/s² acceleration limit. A **collision** is two drone centers closer than 0.7 m (2 × 0.35 m body radius), counted once per contact. "Straight line" is [`naive_goto.bzz`](../../buzz/examples/naive_goto.bzz): the same preferred velocity, with no avoidance.

### Head-on: two drones

![Two drones flying at each other sidestep with ORCA](headon.png)

The animation at the top of this page shows the same run.

Without avoidance, the two drones pass through each other: 1 collision, 0.00 m apart. With ORCA, each sidesteps half the distance. They never get closer than 0.90 m, the protected distance, and fly 10.2 m instead of 10.0 m. They arrive at the same time as straight flight, 10.5 s; trajectories are logged every 0.5 s, so the delay is below that.

### Crossing traffic: N drones swap across a sphere

N drones start evenly spread over a sphere of radius 3.5 m (center 4 m above the floor), and each flies to the opposite point. Every path crosses the center, so this is the worst case for congestion. Density grows with N. Averages are over 3 seeds; collisions are totals over the 3 seeds.

![Crossing-traffic results](crossing.png)

| Drones | Start spacing | ORCA collisions | Closest approach | Mean arrival | Last arrival | Distance ÷ straight | Straight-line collisions |
|---|---|---|---|---|---|---|---|
| 10 | 3.42 m | 0 | 0.90 m | 10.6 s | 11.8 s | 1.14 | 45 |
| 25 | 2.16 m | 0 | 0.87 m | 15.3 s | 19.2 s | 1.23 | 300 |
| 50 | 1.53 m | 1 | 0.73 m | 13.8 s | 18.5 s | 1.36 | 1,225 |
| 75 | 1.25 m | 3 | 0.69 m | 16.2 s | 21.3 s | 1.47 | 2,775 |
| 100 | 1.08 m | 4 | 0.63 m | 18.1 s | 27.0 s | 1.61 | 4,950 |
| 125 | 0.97 m | 4 | 0.69 m | 20.7 s | 44.5 s | 1.73 | 7,750 |

Straight-line flight takes 7.5 s at every size, and every pair of drones collides once at the center: N(N−1)/2 collisions.

**What the ORCA collisions are:** all 12 are grazes, between 0.645 and 0.698 m apart against the 0.7 m threshold, so at most 5.5 cm of overlap. They happen in the densest traffic. ORCA assumes a drone changes velocity instantly, while these drones are limited to 2 m/s², and the 0.1 m margin per drone doesn't always cover the difference. Raising the protected radius from 0.45 m to 0.5 m removes them at 100 drones:

| 100 drones, 3 seeds | Collisions | Closest approach | Mean arrival | Last arrival | Distance ÷ straight |
|---|---|---|---|---|---|
| radius 0.45 m (default) | 4 | 0.63 m | 18.1 s | 27.0 s | 1.61 |
| radius 0.50 m | 0 | 0.84 m | 21.1 s | 37.0 s | 1.69 |

![50 drones swapping across a sphere](antipodal.png)

### Formation density: how close can slots be?

50 drones take off from the launch pad and fly to a ring. The ring is scaled so that neighboring slots go from 0.60 m to 1.13 m apart.

![Formation-density results](spacing.png)

| Slot spacing | Drones at their slot after 40 s | Last arrival | Collisions (3 seeds) |
|---|---|---|---|
| 0.60 m | 33% | never | 0 |
| 0.75 m | 48% | never | 0 |
| 0.90 m | 100% | 16.0 s | 1 |
| 1.05 m | 100% | 17.5 s | 0 |
| 1.13 m | 100% | 18.3 s | 1 |

Below the protected distance (0.9 m), the formation can never be completed. ORCA puts separation first: drones whose slots are too close keep pushing each other aside, hovering around their slots indefinitely. That is the intended trade, but it means the formation has to be designed for the avoidance radius.

### Full show

| 50 drones, 9 formations | Collisions | Closest approach | Mean distance flown | Ring at slot | Heart at slot | Other formations at slot |
|---|---|---|---|---|---|---|
| Straight line | 370 | 0.00 m | 54.0 m | 100% | 100% | 100% |
| ORCA | 1 | 0.68 m | 58.2 m | 44% | 90% | 100% |

![The show flown with ORCA](show.png)

ORCA flies the show with one graze (0.694 m, during landing), for 8% more distance. The ring and heart of the default show put slots 0.75 m and 0.78 m apart. That is below the protected distance, so those formations stay incomplete, exactly as in the density sweep: in the ring panel, drones squeezed out of their slots bulge above and below the ring. Every other formation completes, at most 1 s later than straight-line flight.

## When does ORCA become inefficient?

1. **When slots are closer than the protected distance.** Below 2 × (radius + margin) = 0.9 m, a formation is never completed: 33–48% of drones at their slot in the sweep, and 44% for the show's ring. This is the hard limit. Formations must be designed with spacing at or above the protected distance. Alternatively, a drone could shrink its radius once it is close to its own slot, which trades safety for completion.
2. **When traffic converges.** Time until the last drone arrives grows from 1.6× the straight-line time at 10 drones to 3.6× at 100 and 5.9× at 125. Detours grow from 14% to 73% longer than a straight line. Beyond about 100 drones on the 3.5 m sphere, where start spacing approaches the protected distance, the center jams. The last arrival time jumps and varies a lot between seeds: 27.5 s to 70 s at 125 drones.
3. **When the vehicle can't follow ORCA's velocity changes.** ORCA's guarantee assumes instant velocity changes. With a 2 m/s² limit, dense traffic produces grazes. A bigger margin restores safety but costs time (last arrival 27 s → 37 s at 100 drones) and raises the minimum slot spacing from 0.9 m to 1.0 m, which makes point 1 worse. Acceleration-aware variants such as AVO and the quadrotor work in [3] address this directly.

## Where ORCA fails

Every case below was run in the simulator (`experiments/phase1.sh` and `experiments/phase1_failures.sh`). The 50-drone cases are compared with the normal 50-drone sphere swap: 1 collision over 3 seeds, closest approach 0.73 m on average, paths 1.36× the straight line.

| Case | Setup | What happened | What helps |
|---|---|---|---|
| **Slots closer than the protected distance** | Ring slots 0.60 m and 0.75 m apart; the show's ring (0.75 m) and heart (0.78 m) | Formation never completes: 33% and 48% of drones at their slot after 40 s; 44% for the show's ring, 90% for its heart. Drones hover around their slots, pushing each other aside. | Design formations with slots ≥ 0.9 m apart (2 × protected radius), or shrink the radius once a drone is near its own slot. |
| **Dense converging traffic** | 125 drones crossing a 3.5 m sphere | No crash, but the center jams. The last drone arrives after 44.5 s on average (27.5–70 s across seeds), against 7.5 s for straight flight, and drones fly 1.73× the straight distance. | Spread traffic out: stagger departures, use altitude layers. Better assignment (Phases 4–5) shortens crossings. |
| **Acceleration limit** | 50–125 drones crossing | 12 grazes in the 12 runs with 50–125 drones, at most 5.5 cm overlap. ORCA assumes instant velocity changes; these drones are limited to 2 m/s². | A larger protected radius (0.5 m) removes them at 100 drones but slows the last arrival from 27 s to 37 s. Acceleration-aware variants (AVO, [3]). |
| **Stale or inconsistent neighbor data** | 50-drone sphere, first version, which shared measured velocities without timestamps | 29 collisions; drones oscillated, because each pair based its shared avoidance on different numbers. | Fixed: share the commanded velocity with a timestamp and extrapolate positions (see above). |
| **Perfect symmetry** | Two drones exactly head-on, no jitter | The idealized test deadlocks: both drones stop 0.90 m apart and hover forever. With the relative velocity exactly on the line between them, the first version also divided by zero and both drones' state became NaN. | Jitter of 0.01 m/s on the preferred velocity (on by default). Fixed the division: in the exact case each drone now sidesteps to its right. One no-jitter run in the simulator happened to resolve itself; don't rely on that. |
| **Radio range too short** | Head-on with a 1.5 m radio range, well below τ × closing speed = 6 m | No collision, but drones learn about each other late: closest approach 0.76 m instead of 0.90 m. | Keep τ ≤ radio range ÷ closing speed, or fly slower near others. |
| **A drone that doesn't cooperate** | 1 of 50 drones ignores ORCA and flies straight (a faulty or foreign drone), 3 seeds | 4 collisions (against 1), 2 of them involving that drone; closest approach 0.65 m on average, 0.57 m at worst. ORCA's guarantee assumes everyone takes half the responsibility. | Detect non-cooperating neighbors and take full responsibility for them: a plain velocity obstacle instead of the reciprocal one. |
| **Noisy positioning** | Odometry noise σ = 0.1 m, 3 seeds | 11 collisions (against 1); closest approach 0.65 m on average. Noisy neighbor positions keep shifting the constraints, so drones swerve constantly: paths 2.3× the straight line. With σ = 0.05 m (1 seed): no collision, but paths 1.86×. | A protected margin of a few σ, and filtering positions before using them. |

## Limitations

- The main results use exact positions (zero GPS noise) and a radio that never drops packets. The failure cases above test noise and short range; packet loss isn't modeled.
- Drones don't physically collide in the simulator; contacts are counted. Downwash between stacked drones isn't modeled.
- 3 seeds per point. The trends are clear, but the spread at 125 drones shows that the dense end needs more seeds before quoting precise numbers.


## References

1. J. van den Berg, S. J. Guy, M. Lin and D. Manocha, "Reciprocal n-body collision avoidance," in *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70, 2011, pp. 3–19. https://gamma.cs.unc.edu/ORCA/
2. J. van den Berg, M. Lin and D. Manocha, "Reciprocal velocity obstacles for real-time multi-agent navigation," in *Proc. IEEE ICRA*, 2008.
3. J. Alonso-Mora, T. Naegeli, R. Siegwart and P. Beardsley, "Collision avoidance for aerial vehicles in multi-agent scenarios," *Autonomous Robots*, vol. 39, no. 1, 2015.
