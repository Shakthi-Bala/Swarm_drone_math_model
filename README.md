# Swarm drone math model

An indoor drone-show concept, mathematical implementation plan, and five-drone choreography preview.

- [Simulation implementation guide](output/pdf/swarm_drone_simulation_implementation_guide.pdf)
- [Current preview source](sim/demo_preview.py) and [existing video](output/video/swarm_demo_preview.mp4)
- [Technical review, measured defects, and next milestone](REVIEW.md)

`swarm_drone_startup_roadmap.pdf` is a local planning document excluded from Git and new checkouts. References to it in the technical review and implementation guide refer to that local document.

The preview renders assigned positions; it does not simulate flight dynamics or verify safety. It currently has trajectory discontinuities and a machine-specific output path. See the review before using it as an implementation reference.

Commit project changes locally; pushing is left to the repository owner. Discord milestones should include the commit/run ID, metrics, and limitations. Keep webhook credentials outside Git.
