# Provenance

- Upstream: `roscore/urdf-check@b607cfb0801a0774d06c16278dc8a492acc86e56` (MIT).
- Retained components: XML/URDF/MJCF parser, model and checks, WebGL2 browser viewer, original sample, documentation; original MIT notice is unmodified.
- New components: iterative, validated mimic graph resolution; bilingual findings; analytic FK/dependency regressions; standalone CLI and synthetic reverse-declaration fixture.
- Reference semantics: ROS 2 joint_state_publisher at `ros/joint_state_publisher@f3fa4de567ea522c9c6fb870cbd5dba569bb5f7b`, file `joint_state_publisher/joint_state_publisher/joint_state_publisher.py`, lines 512–526 describes composing multiplier and offset through dependency chains and detects cycles. This implementation was written independently against a hand-calculated fixture, not copied.
- No robot/company data, external assets, new crate dependencies, or simulator/hardware qualification claims.
