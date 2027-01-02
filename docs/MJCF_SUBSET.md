# MJCF import boundary

This loader builds a local-frame rigid-body preview and a scalar joint tree,
not a MuJoCo compiler or simulator.

- Body frames use local position and one of quaternion (wxyz), axis-angle,
  xyaxes, zaxis or Euler angles. Euler sequences follow MJCF intrinsic
  lowercase and extrinsic uppercase axes; angles default to degrees,
  with explicit radians supported.
- Hinge and slide axes and pivots are body-local. One joint per body is
  represented; a body without a joint is welded. Hinge ranges convert to
  radians, slide ranges remain metres. Explicit limits and autolimits are
  respected. Free and ball joint metadata is retained for DOF inspection;
  the scalar FK preview does not evaluate their poses.
- Explicit inertial frames require position, mass and either diagonal
  inertia or a six-component symmetric full tensor. A full tensor is
  retained in body coordinates; a diagonal tensor can have a separate
  inertial orientation. Mass is kg, moments are kg m^2. Geometry-derived
  mass/inertia is only a bounding-shape approximation, marked
  InertialSource::Inferred, never verified dynamics input.
- Unsupported semantics fail closed: multiple joints on one body,
  nonzero reference offsets or armature, mocap or gravity compensation,
  equality/tendon constraints, unexpanded defaults/classes and compiler
  meta-elements such as include/frame/replicate/attach. Unsupported
  compiler transforms must be expanded by MuJoCo first.
- Meshes are visual proxies; primitive geometry is approximate. Contacts,
  actuator and sensor models, passive forces, solver settings, keyframes
  and device-specific dynamics are not represented. A successful load is
  not compilation, collision correctness or dynamics validation.

Primary reference:
[MuJoCo XML reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)
and [modeling guide](https://mujoco.readthedocs.io/en/stable/modeling.html).
