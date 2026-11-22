# Swarm drone math model

An indoor drone-show concept, mathematical implementation plan, and five-drone choreography preview.

- [Simulation implementation guide](output/pdf/swarm_drone_simulation_implementation_guide.pdf)
- [Current preview source](sim/demo_preview.py) and [existing video](output/video/swarm_demo_preview.mp4)
- [Technical review, measured defects, and next milestone](REVIEW.md)

`swarm_drone_startup_roadmap.pdf` is a local planning document excluded from Git and new checkouts. References to it in the technical review and implementation guide refer to that local document.

The preview renders assigned positions; it does not simulate flight dynamics or verify safety. It currently has trajectory discontinuities and a machine-specific output path. See the review before using it as an implementation reference.

Commit project changes locally; pushing is left to the repository owner. Discord milestones should include the commit/run ID, metrics, and limitations. Keep webhook credentials outside Git.

## Simulation environment

[argos_env/](argos_env/README.md) is the ARGoS + Buzz environment for the phases below: 50 drones in a 20 × 20 × 8 m room, each with its own odometry and a short-range radio, plus a show-file generator, an experiment runner and analysis tools. Setup: `cd argos_env && ./setup.sh`.

![The 50-drone show flying through its formations](argos_env/docs/show.gif)

**Phase 1 (ORCA) is done:** method, 3D results and the answer to "when does ORCA become inefficient" are in [argos_env/docs/phase1/](argos_env/docs/phase1/README.md).

| Two drones head-on | 50 drones swap across a sphere |
|---|---|
| ![Two drones sidestep each other with ORCA](argos_env/docs/phase1/headon.gif) | ![50 drones swap to the opposite side of a sphere with ORCA](argos_env/docs/phase1/antipodal.gif) |

![The full 50-drone show flown with ORCA](argos_env/docs/phase1/show.gif)

**Where ORCA fails** (all measured in the simulator; details and numbers in [Where ORCA fails](argos_env/docs/phase1/README.md#where-orca-fails)):

- **Slots closer than 0.9 m** (twice the protected radius) can never all be filled. In the default show, only 44% of drones reach their ring slot and 90% their heart slot.
- **Dense converging traffic jams:** with 125 drones crossing a sphere, the last drone arrives after 44.5 s instead of 7.5 s.
- **The acceleration limit** causes small grazes (≤ 5.5 cm overlap) once 50 or more drones cross. A larger safety radius removes them but slows everyone down.
- **A drone that doesn't cooperate** breaks ORCA's shared-responsibility assumption: 4 collisions instead of 1.
- **Noisy positions** (σ = 0.1 m): 11 collisions instead of 1, and paths 2.3× the straight line.
- **A radio range shorter than τ × closing speed** lets drones get closer than intended.
- **Perfect symmetry** deadlocks without the small random jitter. It also exposed a division-by-zero bug, now fixed.
- **Stale neighbor data** caused 29 collisions in the first version; fixed by sharing commanded velocities with timestamps.

## Course project scope

Feedback from the live meeting: the original proposal is centralized, but the course expects a swarm (decentralized) approach.

**Problem:** 50+ robots move through a sequence of formations, as in a drone show. How can they do so quickly and safely?

### Phases

1. **Safe navigation.** Each robot has a preassigned position in every formation and must navigate between them safely. Robots have GPS with zero noise. Possible approach: ORCA [1] or one of its variants.
2. **Greedy assignment.** Robots are not given an assignment; each greedily picks the closest location in the next formation. What failure modes appear?
3. **Random assignment.** Like Phase 2, but robots choose probabilistically: they consider the locations within a certain range and assign each a probability according to its distance.
4. **Auction-based single assignment.** Each robot builds a bid vector, one bid per location within range, according to distance. Robots exchange vectors so each has the vectors of the others, then each runs the auction locally to find what it won. The auction is repeated once per formation.
5. **Auction-based bundle assignment.** Robots implement CBBA [2], bidding for a sequence of locations across subsequent formations to minimize the total distance covered over the whole show.

### Analysis

- **Phase 1:** Number of collisions and time to reach target locations across different densities. When does ORCA become inefficient?
- **Phases 2–3:** What failure modes appear? Quantify their impact on formation completion.
- **Phases 4–5:** Distance covered as the main metric, compared with the preassigned assignment from Phase 1.
- **Challenge:** How can the optimal assignment be obtained, allowing any trick in the book, including centralized preplanning?

## References

1. J. van den Berg, S. J. Guy, M. Lin, and D. Manocha, "Reciprocal n-body collision avoidance," in *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70, 2011, pp. 3–19. ORCA project page: https://gamma.cs.unc.edu/ORCA/
2. H.-L. Choi, L. Brunet, and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Transactions on Robotics*, vol. 25, no. 4, pp. 912–926, 2009.
