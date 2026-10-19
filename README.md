# Swarm drone math model

An indoor drone-show concept, mathematical implementation plan, and five-drone choreography preview.

- [Startup roadmap](swarm_drone_startup_roadmap.pdf)
- [Simulation implementation guide](output/pdf/swarm_drone_simulation_implementation_guide.pdf)
- [Current preview source](sim/demo_preview.py) and [existing video](output/video/swarm_demo_preview.mp4)
- [Technical review, measured defects, and next milestone](REVIEW.md)

The preview renders assigned positions; it does not simulate flight dynamics or verify safety. It currently has trajectory discontinuities and a machine-specific output path. See the review before using it as an implementation reference.

Commit project changes locally; pushing is left to the repository owner. Discord milestones should include the commit/run ID, metrics, and limitations. Keep webhook credentials outside Git.
