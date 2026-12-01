# Phase 4 Auction — Improvement Variations: Report

Date: 2026-11-30. Branch: `phase4-auction`. Controller: `buzz/phases/phase4_auction_v2.bzz`.

## Goal

Base Phase 4 (distributed Bertsekas auction) reached coverage 0.528, distance 49.6 m/drone (1.66× the offline optimum), with 306 drone collisions when run without avoidance. We tested four proposed improvements, each as an independent `--param` toggle, separately and combined, to find what actually helps.

The four toggles:
- **freeze** — snapshot each drone's position at the formation start and auction on those frozen positions (motion still live), so bids don't thrash as drones move.
- **switch** — let an assigned drone move to a strictly better (value − price) slot, eps-guarded, to lower distance.
- **eps_scale** — eps starts 10× large at a formation's start and decays to eps by its end (Bertsekas eps-scaling) for faster, nearer-optimal convergence.
- **warm** — carry the previous formation's slot assignment into the next as the auction's warm start instead of resetting cold.

Plus **comm_wide** (radio range 10 m vs 5 m) as an env knob, and **all** = freeze+switch+eps_scale+warm.

## Setup

50 drones, default 9-formation show (230 s), seeds 1–3. Metrics from the monitor + `analyze.py`. Comparisons are run **ORCA off** so the assignment effect is visible (ORCA zeroes drone collisions regardless); the `*_orca` rows add ORCA. Reference: offline optimal (Hungarian) = **29.9 m/drone**, preassigned = **54.0**.

## Results (means, seeds 1–3)

| variation | drone coll | wall coll | path (m) | coverage | path / optimal |
| --- | --- | --- | --- | --- | --- |
| base | 306 | 21 | 49.6 | 0.528 | 1.66× |
| **eps_scale** | **139** | 20 | 48.8 | 0.525 | 1.63× |
| comm_wide | 329 | 19 | 49.4 | 0.529 | 1.65× |
| warm | 355 | 20 | 63.6 | 0.466 | 2.12× |
| freeze | 718 | 33 | 73.1 | 0.458 | 2.44× |
| switch | 1456 | 29 | 112.9 | 0.443 | 3.77× |
| all | 1789 | 37 | 133.7 | 0.302 | 4.47× |
| all_comm_wide | 1076 | 30 | 91.5 | 0.367 | 3.06× |
| base + ORCA | 0 | 20 | 51.2 | 0.481 | — |
| eps_scale + ORCA | 0 | 19 | 50.0 | 0.470 | — |
| all + ORCA | 0 | 30 | 139.1 | 0.247 | — |

Figures in `figures/`: `fig1_collisions.png`, `fig2_coverage.png`, `fig3_distance.png`, `fig4_tradeoff.png` (coverage vs collisions). Per-variation videos: `results/phase4_variations/<name>/seed1/plots/<name>_seed1_show.mp4`.

## Per-idea analysis

**eps_scale — the only win.** Collisions fell 306 → **139 (−55%)** with coverage unchanged (0.525) and distance unchanged (48.8). Starting with a coarse eps lets the auction settle quickly early in each formation window, then refine; fewer thrashing re-bids means fewer crossing paths. This is the one toggle to keep.

**freeze — hurt.** 718 collisions, distance 73.1, coverage 0.458. Bidding on positions frozen at the formation start makes the assignment ignore where drones actually are as they fly, so matches go stale and paths lengthen. In this decentralized setting the auction is *better* off re-evaluating on live positions — unless motion is also halted during convergence (see root cause).

**switch — hurt badly.** 1456 collisions, distance **112.9 (2.3× base)**, coverage 0.443. Letting assigned drones chase a cheaper slot causes oscillation: as every drone moves, the "best" slot keeps changing, drones keep switching and re-crossing, and paths explode. The eps guard is not enough under continuous per-tick motion.

**warm — hurt.** 355 collisions, distance 63.6, coverage 0.466. Slot *i* of the next formation is unrelated to slot *i* of the current one, so carrying the old assignment starts each window from a poor match that the drone must then fly away from.

**comm_wide — neutral.** Doubling the radio range changed nothing (0.529 vs 0.528). At this density the auction is not range-bottlenecked: local neighborhoods already carry enough bids. (True multi-hop *relay* of prices was not tested; a wider single hop alone gives nothing here.)

**all / all_comm_wide — worst.** Because they include switch/freeze/warm, the harm compounds (coverage 0.302 / 0.367).

**With ORCA.** Collisions go to 0 for every config. Coverage: base+ORCA 0.481 ≈ eps_scale+ORCA 0.470; all+ORCA collapses to 0.247 — ORCA cannot rescue a thrashing assignment. So the best safe config is plain **auction + ORCA** (eps_scale+ORCA is equivalent).

## What is better — conclusion

- **Only eps-scaling improves Phase 4.** It halves collisions in the no-avoidance case at equal coverage and distance. Keep it.
- **freeze, switch, warm each make it worse** in this decentralized, continuously-moving setting; switch is catastrophic. The earlier hypotheses were wrong here — the auction wants live positions and stable commitment, not freezing, switching, or warm-starting.
- **comm_wide (single-hop) does nothing** at this density.
- No variation beat the greedy baseline's raw distance (44.2) or lifted coverage above ~0.53; the coverage ceiling is assignment/time-limited, not fixable by these micro-tweaks.

**Recommended Phase 4 config: base auction + eps_scale + ORCA** (0 collisions, ~0.47 coverage). Drop freeze/switch/warm.

## Root cause of the failures, and the proper next step

freeze and switch both fail for the same reason: the auction assumes quasi-static bidders, but drones move every control tick. freeze ignores that motion; switch chases a moving optimum. The correct design is to **decouple decision from motion**: a short "decide" phase at each formation start where the auction converges on frozen positions **with the drones held still (no re-bidding, no flight)**, followed by a "fly" phase that moves to the committed slots without re-auctioning. My freeze toggle froze positions but kept re-bidding during flight, which is why it backfired. That two-phase controller is the next thing to try.

Beyond that, the real levers for coverage/distance are a longer window (`segment_time`), true multi-hop price propagation, and Phase 5 CBBA (bundle assignment across formations, optimizing whole-show distance).

## Artifacts

- Controller: `buzz/phases/phase4_auction_v2.bzz` (toggles `freeze/switch/eps_scale/warm`, `use_orca`)
- Runs: `results/phase4_variations/<name>/seed{1,2,3}/`
- Videos: `results/phase4_variations/<name>/seed1/plots/<name>_seed1_show.mp4` (+ `.gif`, `_formations.png`)
- Figures: `results/phase4_variations/figures/`
- Offline optimum computed with `scipy.optimize.linear_sum_assignment` (installed into `.venv`).

All of `results/` is gitignored (local only). Nothing committed or pushed.
