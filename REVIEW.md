# Project review — 19 October 2026

## Scope and conclusion

Reviewed the README, ignore rules, complete Python source, both PDFs (11-page startup roadmap and 25-page implementation guide), and embedded equation images. Inspected Git history and numerically evaluated the existing preview timeline. Decoded representative MP4 frames spanning its 14-second, 420-frame timeline; the video is a presentation artifact. No flight simulation was run.

The idea is feasible as an engineering project: compile timed shows, independently verify them, execute them, and evaluate faults. The implementation guide makes the right distinctions between assignment and collision avoidance, reference and achieved motion, and fault detection and recoverability. Its quintic peak-derivative formulas, braking example, EKF equations, and zero-failure binomial bound are internally consistent under their stated assumptions. This is not a complete independent validation of the proposed flight stack or aircraft.

The repository currently contains a specification and a moving-point preview. It does not yet implement dynamics, estimation, a show compiler, a verifier, or PX4 integration. Its output cannot establish flight feasibility or fault tolerance.

## Measured preview defects

All findings refer to the original `sim/demo_preview.py`; this review does not change choreography code. Drone numbers below are one-based.

| Priority | Finding | Evidence and consequence |
| --- | --- | --- |
| High | Fault trigger teleports drone 3 | Before normalized segment time 0.35, the faulty drone evaluates `blend(RING, STAR, s / 0.35)`, reaching STAR. At the trigger it switches to `blend(RING, STAR, 0.35)`. The limiting position jump is **3.5464 m**. Use the same show time before the trigger; a physically valid contingency must also match current velocity and acceleration. |
| High | Faulted slot is not kept empty | The subsequent generic STAR hold returns all drones active at STAR, moving the landed drone **4.6293 m** and resurrecting it. The next landing segment places it at its original RING ground coordinates, another **5.5 m** jump. Preserve its landed position and state across every later segment. |
| High | Preview timing violates the proposed motion envelope | Takeoff travels 6.3246 m in 59/30 s between endpoint samples: quintic peak speed **6.03 m/s**, acceleration **9.44 m/s²**, jerk **49.89 m/s³**. Line-to-ring peaks at **6.69 m/s**. Guide p.5 proposes 1 m/s, 1 m/s², 2 m/s³. This compressed preview must not be used as executable timing. |
| High | No clearance gate | Across all 420 frames, the smallest sampled center separation is **0.37546 m**, drones 2 and 3 at **7.30 s**. This is below the guide's illustrative robust margin of **0.85 m** (p.11). It is not proof of physical contact: the illustrative combined radius is 0.30 m. Sampling cannot exclude a smaller separation between frames. Include landed and faulted vehicles in checks. |
| Medium | Recoverable fault stops motion without a braking transition | Even correcting the position jump leaves a switch from moving horizontal trajectory to fixed XY descent. Match p/v/a at entry and reserve the swept fallback volume. A rest-to-rest quintic is not a general moving-state recovery. |
| Medium | Landing status and description disagree | Healthy drones remain `active=True` at touchdown; landing intervals overlap despite “one at a time” wording. `active` conflates participation, visibility, airborne state, and health. Introduce explicit states and verify touchdown separately. |
| Medium | Script is not portable or importable | It writes to `/home/alien/Downloads/...`, creates rendering objects and saves on import, assumes NumPy/Matplotlib/FFmpeg without environment instructions, and modifies a Python 3.10 user package path. Use a main guard, repository-relative or CLI output path, and declared dependencies. |
| Low | “Star” is under-specified | Five outer vertices alone also describe a regular pentagon. `R_in` is unused and no inner vertices are generated. Specify the intended viewer projection and recognizable symbol before increasing fleet count. |

![Measured preview audit](output/review/preview_audit.png)

The plot evaluates each frame's positions, all ten pair distances, and finite frame displacement divided by 1/30 s. Spikes are discontinuities, not physically achieved velocities. The plot deliberately retains every vehicle after its fault. The 0.85 m line is an example from the guide, not a certified universal requirement.

## Assumptions worth challenging

1. **Indoor wedding suitability needs evidence.** Test venue setup time, anchor surveying, lighting occlusion, music interaction, rotor noise, downwash, and audience separation with the intended guarded airframe. The guide's 20 × 20 × 8 m room is a generous starting assumption. A technically successful empty-room show may be unsuitable for a crowded venue. My suggestion is a separated demonstration area first, then venue validation.
2. **Pick the product before expanding infrastructure.** A show operator, choreography software supplier, and indoor positioning vendor have different customers and support costs. Interview event planners and existing operators; ask what they would pay to fix and whether they need custom aircraft. A Delaware parent plus Indian subsidiary should follow actual business requirements rather than be treated as the default prototype milestone.
3. **Fault containment is the interesting technical claim.** Keeping a slot empty is straightforward only when the exit trajectory clears continuing traffic. Preverified exits for every show state, shared tracking loss, ground-station loss, and uncontrolled descent are harder. Define exactly which faults are recoverable and report failed containment honestly. Do not equate a low-energy descent with motor-loss resilience.
4. **Uncertainty must stay visible.** The guide correctly says sigma is not a bound. A 0.25 m tracking allowance still needs a declared operating envelope and evidence; test common frame shifts and correlated anchor faults, not just independent Gaussian noise. The supervisor should act before the validated tube is exhausted.
5. **Reference verification and runtime assurance are different.** Independently check the emitted artifact rather than accepting planner-internal success. Define when deviations invalidate the plan, which fallback remains reachable, and how much detection/actuation time remains. A watchdog cannot restore a lost sensor or link.
6. **Reliability claims need a target.** The guide correctly calculates a roughly 2.95% one-sided upper bound after 100 independent failure-free simulations. That is weak evidence for an event reliability claim, and only describes the sampled simulator distribution. About 2,995 independent zero-failure runs are required to put the same bound below 0.1%; model mismatch remains. Define the claim before choosing seed counts.
7. **Costs are hypotheses.** The roadmap's $80k–$150k MVP headline and $67k–$230k detailed range need a consistent scenario. Price indoor tracking separately from outdoor RTK. Include venue setup labor, repairs, battery replacements, cancellations, travel, insurance, storage, and depreciation when calculating contribution per show. Validate willingness to pay and bookings per month before buying a fleet.
8. **The 12-week schedule is an estimate.** Integration, calibration, frame/clock handling, and estimator debugging can dominate. Use exit gates; do not buy hardware or promise a show because a calendar week passed.

## Roadmap correction and verification boundary

The roadmap p.6 treats a Part 107.29 night waiver as generally required. FAA guidance permits routine night operations when the applicable training and anti-collision lighting conditions are met. A show that cannot meet those conditions may still need a waiver; multi-aircraft operations are a separate question. Source checked 19 October 2026: [FAA operations over people and night overview](https://www.faa.gov/uas/commercial_operators/operations_over_people) and [FAA waiver guidance](https://www.faa.gov/uas/commercial_operators/part_107_waivers).

The roadmap's immigration, tax, cross-border ownership, defense eligibility, incentive, and market-size claims have not been individually verified in this review. Do not treat the document's unsourced statements as established facts. Keep operational legal checks separate from the technical prototype.

## Proposed next milestone

Build one deterministic five-drone show compiler and independent verifier before installing the fleet stack. Export explicit IDs, units, segment durations, p/v/a polynomials, RGB, limits, and fault assumptions. Use the guide's analytical quintic duration bounds and shared timing. Verify every segment, hold, launch, landing, and declared contingency. Include an intentionally crossing plan that must fail. Produce a machine-readable report naming the closest pair and time. Only then add achieved dynamics, lag, sensing, and randomized faults, followed by one PX4 vehicle.

The first useful evidence is a rejected unsafe plan and a reproducible passing plan with clearance and derivative plots. A prettier animation alone does not close the current gap.

## Discord progress convention

Use Discord for concise milestones and selected GIF/MP4/PNG artifacts. Each post should say: commit or run ID; what changed; model type; key metrics; pass/fail; and known limitation. Share failing runs too. Keep full logs and reproducible configurations in the project; Discord is a notification stream, not the experiment database.

Supply webhook credentials through an environment variable such as `DISCORD_WEBHOOK_URL`; never commit the URL/token or print it in logs. Upload via multipart file fields with a `payload_json` message and `wait=true` to confirm creation. Disable mentions in generated text, honor server rate limits, and keep delivery outside the simulation/control loop. Documentation: [Discord webhook resource](https://docs.discord.com/developers/resources/webhook).

Questions for brainstorming: Is the near-term goal a research portfolio, paid show operations, or software sold to operators? Which airframe and actual venue dimensions should define the first experiment? Which single fault do we want to make a defensible claim about first?
