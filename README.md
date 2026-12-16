# Decentralized indoor drone show

[![CI](https://github.com/Shakthi-Bala/Swarm_drone_math_model/actions/workflows/ci.yml/badge.svg)](https://github.com/Shakthi-Bala/Swarm_drone_math_model/actions/workflows/ci.yml)
![Python 3.10 | 3.11 | 3.12](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12-3776AB?logo=python&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
[![ARGoS 3.0.0-beta59](https://img.shields.io/badge/ARGoS-3.0.0--beta59-2E7D32)](https://www.argos-sim.info/)
[![Buzz](https://img.shields.io/badge/Buzz-swarm%20language-6A1B9A)](https://github.com/NESTLab/Buzz)
[![Blender 5.1](https://img.shields.io/badge/Blender-5.1%20Cycles-E87D0D?logo=blender&logoColor=white)](argos_env/tools/blender_render.py)
[![Report PDF](https://img.shields.io/badge/report-PDF-B31B1B?logo=adobeacrobatreader&logoColor=white)](argos_env/report/report.pdf)

<p align="center">
  <img src="argos_env/docs/phase5/blender.webp" width="100%" alt="50 drones fly the full show with decentralized CBBA, rendered in Blender">
</p>

<p align="center"><b>50 drones · no central controller · every LED is one drone flying to the slots it won in a decentralized auction (CBBA)</b><br>
<sub>Simulated flight paths rendered in Blender Cycles: 8 formations, 17 camera shots, launch to landing. 12× real time; <a href="#blender-render">100- and 150-drone versions and how it's made</a>.</sub></p>

**[Read the full report (PDF, 11 pages)](argos_env/report/report.pdf)**: the problem formulation, the math behind every phase, and all experiments.

Fifty drones fly through a sequence of 3D formations in a 20 × 20 × 8 m room, with **no central controller**. Every drone runs the same Buzz script in the ARGoS simulator. It knows only its own position, the show file, and what nearby drones tell it over a 5 m radio. Five phases build up the show, one question at a time: how to fly safely, and how to decide who goes where.

| Phase 1: ORCA, preassigned slots | Phase 5: CBBA, bundle auction |
|---|---|
| ![Phase 1: the full show flown with ORCA collision avoidance](argos_env/docs/phase1/show.gif) | ![Phase 5: the full show with slots assigned by CBBA](argos_env/docs/phase5/cbba.gif) |

## Contents

- [Results at a glance](#results-at-a-glance)
- [Problem and notation](#problem-and-notation)
- [Phase 1: safe navigation with ORCA](#phase-1-safe-navigation-with-orca)
- [Phase 2: greedy assignment](#phase-2-greedy-assignment)
- [Phase 3: probabilistic assignment](#phase-3-probabilistic-assignment)
- [Phase 4: auction, one formation at a time](#phase-4-auction-one-formation-at-a-time)
- [Phase 5: CBBA, bundles across formations](#phase-5-cbba-bundles-across-formations) · [Blender render](#blender-render)
- [Challenge: the optimal assignment](#challenge-the-optimal-assignment)
- [Running it](#running-it)
- [Course project scope](#course-project-scope) · [References](#references)

## Results at a glance

Default show: 50 drones, launch pad → ring → sphere → heart → helix → box → wall → wave → land, 25 s per formation.

| Method | Collisions | Closest approach | Distance per drone | ÷ optimal | Formation completion |
|---|---:|---:|---:|---:|---:|
| Preassigned slots, straight lines (no avoidance) | 370 | 0.00 m | 54.0 m | 1.80 | 100% |
| **Phase 1** ORCA, preassigned slots | **1** | 0.68 m | 58.2 m | 1.94 | 92% |
| **Phase 2** greedy | 398 | 0.00 m | 19.2 m | — | 18% |
| **Phase 2** greedy + claims | 205 | 0.04 m | 36.1 m | 1.21 | 96% |
| **Phase 3** probabilistic | 533 | 0.00 m | 30.6 m | — | 55% |
| **Phase 3** probabilistic + ORCA | 13 | 0.47 m | 41.5 m | — | 51% |
| **Phase 4** auction | 85 | 0.00 m | 29.7 m | 0.99* | 89% |
| **Phase 4** auction + ORCA | **0** | 0.88 m | 32.0 m | 1.07 | 81% |
| **Phase 5** CBBA | 45 | 0.19 m | 31.6 m | **1.06** | **100%** |
| Optimal assignment (centralized, straight lines) | — | — | 29.9 m | 1.00 | 100% |

- **Collision:** two drone centers closer than 0.7 m (2 × 0.35 m body radius), counted once per contact.
- **Completion:** share of slots with a drone within 0.3 m at the end of each formation's 25 s window, averaged over the 8 formations.
- **÷ optimal** is shown only where completion is at least 80%. Below that, drones fly little because they never spread out, so a short distance isn't a success. *Below 1 only because 11% of slots were never reached.
- **One run each** (seed 1), with the committed scripts and default parameters. Each phase's own write-up has its multi-seed experiments.

**What the table says:**
- **Safety comes from navigation:** with ORCA underneath, collisions fall to 0–13, whatever the assignment.
- **Completion comes from coordination:** uncoordinated choices (Phases 2 and 3) leave most slots empty. Claims, auctions and CBBA fill them.
- **Distance comes from planning ahead:** CBBA, which plans the whole show at once, flies 1.06× the optimum, against 1.80× for the fixed preassignment.

## Problem and notation

- $N = 50$ drones; drone $i$ is at $x_i \in \mathbb{R}^3$, known exactly from its own odometry.
- Formations $k = 0, \dots, K$ with $K = 8$; formation $0$ is the launch pad. Slot $j$ of formation $k$ is at $s^k_j \in \mathbb{R}^3$, and every drone carries the whole show file.
- **Schedule:** formation $k$ is the target during $[(k-1)T,\ kT)$ with $T = 25$ s, on a clock shared by all drones.
- **Assignment:** a map $\sigma_k$ from drones to slots of formation $k$. Ideally it's a bijection, so every slot is filled exactly once.
- **Distance:** drone $i$ to slot $j$ is $d_{ij} = \lVert x_i - s^k_j \rVert$.
- **Motion:** each drone commands a velocity $v_i$ with $\lVert v_i \rVert \le v_{\max} = 1$ m/s, and the simulator follows it with acceleration at most $2$ m/s².

Every phase splits the problem the same way. **Assignment** decides where drone $i$ goes, $\sigma_k(i)$. **Navigation** decides how it gets there: a preferred velocity straight at the slot, $v^{\text{pref}}_i = \text{sat}_{v_{\max}}\big(K_p\,(s^k_{\sigma_k(i)} - x_i)\big)$ with $K_p = 1$ s⁻¹, optionally made safe by ORCA.

The simulation environment (room, drones, radio, show files, runner, analysis and rendering tools) is described in [argos_env/README.md](argos_env/README.md).

## Phase 1: safe navigation with ORCA

**Assignment:** preassigned, $\sigma_k(i) = i$. **Navigation:** Optimal Reciprocal Collision Avoidance [1], computed on board by every drone.

| Two drones head-on | 50 drones swap across a sphere |
|---|---|
| ![Two drones sidestep each other with ORCA](argos_env/docs/phase1/headon.gif) | ![50 drones swap to the opposite side of a sphere with ORCA](argos_env/docs/phase1/antipodal.gif) |

**Velocity obstacle.** For neighbor $j$, with relative position $p = x_j - x_i$ and combined radius $R = 2r$, the set of relative velocities that cause a collision within the time horizon $\tau$ is

$$
VO^{\tau}_{i|j} = \lbrace\, v \;:\; \exists\, t \in [0, \tau],\ \lVert t\,v - p \rVert < R \,\rbrace,
$$

a cone toward the neighbor, cut off by a sphere of radius $R/\tau$ around $p/\tau$.

**Reciprocal half-space.** Let $u$ be the smallest change to the current relative velocity $v_i - v_j$ that leaves $VO^{\tau}_{i|j}$, and $n = u/\lVert u \rVert$. Each drone takes half of the correction:

$$
ORCA^{\tau}_{i|j} = \lbrace\, v \;:\; \big(v - (v_i + \tfrac{1}{2}u)\big)\cdot n \ge 0 \,\rbrace .
$$

**New velocity.** It's the allowed velocity closest to the preferred one, found with a small 3D linear program solved incrementally, as in RVO2-3D:

$$
v^{\text{new}}_i = \arg\min_{v} \lVert v - v^{\text{pref}}_i \rVert
\quad \text{s.t.}\quad v \in \bigcap_{j} ORCA^{\tau}_{i|j},\ \ \lVert v \rVert \le v_{\max}.
$$

When the constraints have no common solution (very dense traffic), the drone takes the velocity that minimizes the largest violation instead.

**Settings:**
- **Time horizon:** $\tau = 3$ s.
- **Radius:** $r = 0.45$ m, i.e. the 0.35 m body plus a 0.1 m margin for the acceleration limit.
- **Neighbors:** the 10 closest.
- **Walls and ceiling** enter as extra half-spaces.
- **Consistent information:** drones broadcast the velocity they just commanded with a timestamp, and receivers extrapolate positions to the current tick. Without this, both drones in a pair base their halves of the avoidance on different numbers. The first version had 29 collisions in the 50-drone swap because of it.

**Results:**
- **Two drones head-on:** 0 collisions, closest approach 0.90 m.
- **50-drone sphere swap:** 0 collisions; every drone arrives within 18.5 s on paths 1.36× the straight line.
- **Full show:** 1 graze, against 370 collisions without avoidance.

**Where ORCA fails** (measured):
- **Slots closer than 2r = 0.9 m can't all be filled.** The show's ring (0.75 m) reaches 48%.
- **Dense crossings jam:** 125 drones take 44.5 s instead of 7.5 s.
- **The acceleration limit causes small grazes.**
- **A non-cooperating drone breaks the shared-responsibility assumption.**
- **Position noise of σ = 0.1 m** gives 11 collisions.

→ Full method, density sweeps and every failure case: [argos_env/docs/phase1/](argos_env/docs/phase1/README.md)

## Phase 2: greedy assignment

**Assignment:** each drone independently takes the closest slot of the new formation. There's no communication about slots:

$$
\sigma_k(i) = \arg\min_{j} \; d_{ij}.
$$

| Greedy: drones pile onto the same slots | Greedy + claims: conflicts resolved locally |
|---|---|
| ![Phase 2 greedy: many drones choose the same slots](argos_env/docs/phase2/greedy.gif) | ![Phase 2 greedy with claims](argos_env/docs/phase2/claims.gif) |

**Failure mode: many-to-one collapse.** Nothing stops several drones from choosing the same slot, and once they share a position they keep choosing the same slots in every later formation. Completion falls from 60% (ring) to 6% (from the box onward), with 398 collisions. The short mean distance, 19.2 m, comes from drones bunching up, not from efficiency.

**Variant with claims.** Each drone broadcasts its choice $(j, d_{ij})$. Drone $i$ keeps slot $j$ unless a neighbor $m$ in radio range claims it from closer:

$$
d_{mj} < d_{ij} - \epsilon \quad\text{or}\quad \big(\lvert d_{mj} - d_{ij} \rvert \le \epsilon \ \text{and}\ m < i\big), \qquad \epsilon = 0.05 \text{ m},
$$

in which case it re-picks the closest slot not claimed by such a neighbor. This one local rule lifts completion to 96%. It flies without avoidance, hence 205 collisions.

## Phase 3: probabilistic assignment

**Assignment:** each drone samples a slot among those within range $R = 8$ m, favoring near ones, and keeps it for the whole window:

$$
P_i(j) = \frac{e^{-\beta d_{ij}}}{\sum_{l \,:\, d_{il} \le R} e^{-\beta d_{il}}} \quad (d_{ij} \le R), \qquad \beta = 1 \text{ m}^{-1}.
$$

Sampling uses one uniform draw, $u \sim \mathcal{U}(0, \sum_l e^{-\beta d_{il}})$, against the cumulative weights. As $\beta \to \infty$ this becomes greedy; with $\beta = 0$ the choice is uniform within range.

![Phase 3: drones pick slots at random, weighted by distance](argos_env/docs/phase3/phase3_working.gif)

**Why completion stays low.** The choices are independent, so the expected share of slots filled is

$$
\mathbb{E}[\text{completion}] = \frac{1}{N} \sum_{j} \Big(1 - \prod_{i} \big(1 - P_i(j)\big)\Big),
$$

assuming every drone reaches the slot it picked. This is well below 1 whenever several drones put weight on the same slots, the "birthday problem" of slot choice. Randomness spreads choices better than greedy (55% against 18%) but can't remove duplicates. Adding ORCA removes collisions (533 → 13) and barely changes completion (51%). The bottleneck is the assignment, not the flying.

→ Parameter, density and separation studies: [argos_env/docs/phase3/](argos_env/docs/phase3/README.md)

## Phase 4: auction, one formation at a time

**Assignment:** a distributed auction [3] at the start of each formation. Each drone values slot $j$ at $a_{ij} = R_0 - d_{ij}$ with $R_0 = 100$ m, and slots have prices $p_j$ that only go up, learned from neighbors' broadcast bids. A drone without a slot bids for its best one:

$$
j^{\ast} = \arg\max_j \,(a_{ij} - p_j), \qquad
w^{\ast} = \max_{j \ne j^{\ast}} \,(a_{ij} - p_j), \qquad
p_{j^{\ast}} \leftarrow p_{j^{\ast}} + \big(a_{ij^{\ast}} - p_{j^{\ast}} - w^{\ast}\big) + \varepsilon .
$$

The highest bid wins a slot, and an outbid drone bids again. In the classic auction, where every bidder sees every price, the result is within $N\varepsilon$ of the best total value $\sum_i a_{i\sigma(i)}$, which is the same as the shortest total distance. Here drones hear only radio neighbors, so that bound is a target rather than a guarantee.

**Decide-then-fly:** for the first 3 s of each formation every drone hovers and bids from its frozen position, with $\varepsilon$ shrinking from $10\varepsilon_0$ to $\varepsilon_0 = 0.05$ ($\varepsilon$-scaling: fast first, precise later). Then it flies to the slot it won, without re-bidding. Bidding while moving made assignments flip back and forth.

| Auction + ORCA | Auction, no avoidance |
|---|---|
| ![Phase 4 auction with ORCA](argos_env/docs/phase4/v3_orca_on.gif) | ![Phase 4 auction without ORCA](argos_env/docs/phase4/v3_orca_off.gif) |

**Results:** with ORCA, **0 collisions** and 32.0 m per drone, 1.07× the optimum and 41% less than the preassigned 54.0 m, with 81% completion. The auction only sees slots within range and neighbors within the radio, so a few conflicts remain unresolved in the hardest shapes.

→ Variations, coordination cost and density studies: [argos_env/docs/phase4/](argos_env/docs/phase4/README.md)

## Phase 5: CBBA, bundles across formations

**Assignment:** the Consensus-Based Bundle Algorithm [2]. Instead of one slot at a time, each drone bids for a **bundle**: one slot in every formation, in show order. That way it minimizes its distance over the whole show, not one transition at a time.

- **Tasks** are all pairs $g = (k, j)$. Drone $i$'s bundle is a path $b_i = (g_1, \dots, g_K)$ through the formations, starting from its pad position $y_0$.
- **Score:** the marginal score of the next task is $c_{ig} = R - \lVert y_{\text{last}} - s_g \rVert$, with $R = 100$ m, so the bundle's total score is $K R$ minus the path length.

**Bundle construction.** Each drone repeatedly adds the task with the best marginal score that beats the current winning bid $y_g$:

$$
g^{\ast} = \arg\max_{g} \; c_{ig}\cdot \mathbf{1}\left[\, c_{ig} > y_g \,\right].
$$

**Consensus.** Drones exchange winning bids $y$, winners $z$ and timestamps $s$ with radio neighbors, and update each task with CBBA's rule table: *update*, *reset* or *leave*, decided by bids and by who has newer information. A drone outbid on the task at position $n$ of its bundle releases that task **and every task after it**, because their scores depended on it.

**Running it:** drones negotiate on the pad for 45 s, then fly the whole show with the agreed bundles. The task table doesn't fit in one 2 kB radio packet, so each step a drone sends one chunk of 25 tasks with that chunk's timestamps.

![Phase 5: CBBA plans every drone's path through all formations before take-off](argos_env/docs/phase5/cbba.gif)

**Results:** **100% completion in every formation**, and 31.6 m per drone, 1.06× the optimum: the shortest of any method here that completes the show. Navigation is still straight-line (45 collisions). ORCA can be added at `nav_velocity` in the script.

→ [argos_env/PHASE5.md](argos_env/PHASE5.md)

**Scaling.** The same controller, run with more drones (formations and room scaled linearly, radio budget scaled to fit the growing task table). CBBA still reaches consensus on the pad and flies the full show; collision avoidance is ORCA at `nav_velocity`.

| 100 drones | 150 drones |
|---|---|
| ![Phase 5 scaled to 100 drones](argos_env/docs/phase5/phase5_N100.gif) | ![Phase 5 scaled to 150 drones](argos_env/docs/phase5/phase5_N150.gif) |

### Blender render

The animation at the top is this 50-drone CBBA run, rendered in Blender (Cycles) as a cinematic video: quadcopter models with LEDs, 17 camera shots that cut on each formation change, and one caption per phase. Each LED takes its color from its slot in the formation.

**100 drones.** The same show and renderer with twice the drones: every shape and the room scaled 2× (44 × 44 × 20 m), max speed 2 m/s, and a 100-task radio chunk, with which CBBA agrees on a valid plan in 30 s on the pad.

<p align="center">
  <img src="argos_env/docs/phase5/blender_n100.webp" width="100%" alt="100 drones fly the full show with decentralized CBBA, rendered in Blender">
</p>

**150 drones.** Shapes and room scaled 3× (78 × 78 × 38 m), max speed 3 m/s and a 300-task radio chunk; CBBA agrees on a valid plan in 21 s. LEDs grow with the room (size and brightness × √(width / 20 m)) so they stay visible in the wide shots.

<p align="center">
  <img src="argos_env/docs/phase5/blender_n150.webp" width="100%" alt="150 drones fly the full show with decentralized CBBA, rendered in Blender">
</p>

```bash
cd argos_env
sbatch slurm/blender_render.sbatch          # run (if missing) -> GPU render -> results/emu_p5_cbba/blender/emu_p5_cbba.mp4
RUN=emu_p5_n100 FORMATIONS=formations/show100.csv ARGS="--room 44,44,20" \
  EMU_ARGS="--room 44,44,20 --chunk 100 --max-speed 2 --max-accel 4" sbatch slurm/blender_render.sbatch   # 100 drones
RUN=emu_p5_n150 FORMATIONS=formations/show150.csv ARGS="--room 78,78,38" \
  EMU_ARGS="--room 78,78,38 --chunk 300 --max-speed 3 --max-accel 6" sbatch slurm/blender_render.sbatch   # 150 drones
```

The README animations are animated WebP (full color, unlike a 256-color GIF) at 1280 px, playing the video 3× faster (20 s). Each full video is 1080p, 30 fps, 59 s (4× real time): the [50-drone video](argos_env/docs/phase5/blender_n50.mp4) and the [100- and 150-drone videos side by side](argos_env/docs/phase5/phase5_scaled_n100_n150.mp4). Rendering takes about 4 GPU-hours for either show (≈ 8 s per frame); `FRAMES=a-b` splits it across GPUs, and `ARGS="--preview"` renders one still per shot. Options are in `argos_env/tools/blender_render.py`.

## Challenge: the optimal assignment

With centralized preplanning, the shortest total distance has an exact answer. After every transition the drones occupy exactly the slots of the new formation, whoever went where. So the transitions don't affect each other, and the minimum is a sum of independent assignment problems:

$$
D^{\ast} = \sum_{k=1}^{K} \; \min_{\pi_k} \sum_{j=1}^{N} \big\lVert s^{k-1}_j - s^{k}_{\pi_k(j)} \big\rVert ,
$$

where $\pi_k$ ranges over all bijections between the slots of formations $k-1$ and $k$. Each term is solved exactly by the Hungarian method [4] in $O(N^3)$. For the default show this gives **29.9 m per drone**, against 54.0 m for the preassigned order (`tools/optimal.py formations/show50.csv` prints each transition).

This optimum ignores collisions: straight lines between matched slots can still cross. In practice it's paired with safe navigation, either ORCA as above, or offline time offsets or altitude layers that separate crossing paths.

## Running it

```bash
cd argos_env
./setup.sh                                                       # once: build, Python env, default show, tests
PY=.venv/bin/python

$PY tools/run.py buzz/phases/phase1_orca.bzz --name p1                         # Phase 1
$PY tools/run.py buzz/phases/phase2_greedy.bzz --name p2                       # Phase 2 (phase2_greedy_claims.bzz for claims)
$PY tools/run.py buzz/phases/phase3_modular.bzz --param use_orca=1 --name p3   # Phase 3
$PY tools/run.py buzz/phases/phase4_auction_v3.bzz --param use_orca=1 --name p4  # Phase 4
$PY tools/run.py buzz/phases/phase5_cbba.bzz --duration 275 --name p5          # Phase 5 (45 s planning first)

$PY tools/analyze.py results/p1 --segment-time 25                 # collisions, completion, distance
$PY tools/analyze.py results/p5 --segment-time 25 --start-offset 45
$PY tools/render.py results/p1 --segment-time 25 --gif            # 3D stills and GIF
python3 tools/optimal.py formations/show50.csv                    # optimal-assignment reference
```

Without ARGoS, Phase 5 runs in a Python stand-in that uses the same CBBA protocol and dynamics (about 20 s; this is what CI runs):

```bash
pip install -r tools/requirements.txt
python3 emulator/emu_phase5.py --name emu_p5
python3 tools/phase5_report.py results/emu_p5 --start-offset 45
```

Add `--gui` to any run to watch it in the ARGoS window. Phases 3 and 4 default to `use_orca=0`, so pass `--param use_orca=1` for collision avoidance.

## Course project scope

Feedback from the live meeting: the original proposal was centralized, but the course expects a swarm (decentralized) approach.

**Problem:** 50+ robots move through a sequence of formations, as in a drone show. How can they do so quickly and safely?

1. **Safe navigation.** Each robot has a preassigned position in every formation and must navigate between them safely. Robots have GPS with zero noise. Possible approach: ORCA [1] or one of its variants.
2. **Greedy assignment.** Robots are not given an assignment; each greedily picks the closest location in the next formation. What failure modes appear?
3. **Random assignment.** Like Phase 2, but robots choose probabilistically: they consider the locations within a certain range and assign each a probability according to its distance.
4. **Auction-based single assignment.** Robots bid for locations within range according to distance; the auction is repeated once per formation.
5. **Auction-based bundle assignment.** Robots implement CBBA [2], bidding for a sequence of locations across subsequent formations to minimize the total distance covered over the whole show.

**Analysis:**
- **Phase 1:** collisions and time to reach targets across densities. When does ORCA become inefficient?
- **Phases 2–3:** failure modes and their impact on formation completion.
- **Phases 4–5:** distance covered, compared with the preassigned assignment.
- **Challenge:** the optimal assignment, allowing any trick in the book, including centralized preplanning.

## References

1. J. van den Berg, S. J. Guy, M. Lin and D. Manocha, "Reciprocal n-body collision avoidance," in *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70, 2011, pp. 3–19. https://gamma.cs.unc.edu/ORCA/
2. H.-L. Choi, L. Brunet and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Transactions on Robotics*, vol. 25, no. 4, pp. 912–926, 2009.
3. D. P. Bertsekas, "The auction algorithm: A distributed relaxation method for the assignment problem," *Annals of Operations Research*, vol. 14, pp. 105–123, 1988.
4. H. W. Kuhn, "The Hungarian method for the assignment problem," *Naval Research Logistics Quarterly*, vol. 2, pp. 83–97, 1955.
