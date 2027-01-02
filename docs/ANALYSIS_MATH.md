# Fixed-base rigid-body analysis

```text
model + independent q
       |
 validated tree + mimic chain
       |
  link SE(3) + joint axes/pivots
       |               |
 point Jacobian      explicit body inertias
       |               |
       +----> M(q), g(q), total mass, COM, inertia about COM
```

## Contract

The core API uses SI units and independent scalar joint coordinates in
model declaration order. Revolute/continuous coordinates are radians;
prismatic coordinates are metres. The root is fixed. Fixed joints and
scalar mimic chains are included; unsupported multi-DOF joints, multiple
parents, disconnected/cyclic topology, non-finite values, invalid axes
and malformed inertial tensors are errors. The existing preview FK can
show incomplete models, but the analysis API never uses preview
fallbacks. Inputs are explicit; no joint limit is automatically clamped.
Bounds: 1,024 links and 128 independent DOF.

```rust,ignore
use uc_core::{analysis::kinematics, load};

let m = load(urdf_or_mjcf)?;
let k = kinematics(&m, &q)?; // one value per independent joint
let tip = m.link_index("tip").ok_or("unknown link")?;
let jac = k.point_jacobian(tip, [0., 0., 0.])?;
let d = k.dynamics([0., 0., -9.81])?;
```

The transform list follows link declaration order, the Jacobian columns
and mass-matrix rows/columns follow independent joint order.

## Jacobians

For a point p on the target link, each ancestor's revolute contribution
is Jv = a x (p - o), Jw = a; a is the normalized world axis and o the
world pivot. A prismatic joint contributes Jv = a, Jw = 0.
A scalar mimic coordinate q_f = A q_leader + b contributes A times its
local Jacobian to the independent leader column. Multipliers compose
through chains, including a leader in a separate branch. Offsets alter
the configuration but not the derivative.

Linear columns map rates to world point velocity, angular columns map
rates to world angular velocity. A point offset is in the target link
frame, not the inertial or world frame.

## Dynamics

For every real body, mass m_i and tensor I_i must be authored explicitly;
the tensor is about its body COM, in the inertial frame. Rotate it into
the world frame before using it. A synthetic MJCF world root contributes
no mass. A real fixed body is still a body; missing or preview-inferred
inertia is rejected. For a converted URDF with a coordinate-only stage
frame, callers may explicitly assert the root index using
`k.dynamics_with_massless_root(gravity, root_index)`. It must be the
validated unique URDF root, with no authored inertial or geometry and
exactly one direct fixed child. Only that frame is exempt; all actual
rigid bodies still require valid explicit inertia. No name-based or
missing-data inference is performed. The default `dynamics` remains
strict. The parser records `Link::geometry_declared` even for unknown
or empty geometry tags, so such a declaration cannot disappear during
this check. Direct callers constructing `Link` struct literals must now
initialize this provenance field (or use `Link::default()` and set it
accurately); parsed geometry is checked independently.

```text
M(q) = sum_i [m_i Jv_i^T Jv_i + Jw_i^T I_world_i Jw_i]
gravity_applied(q) = sum_i Jv_i^T m_i g_world
gravity_compensation(q) = -gravity_applied(q)
total mass = sum_i m_i
COM = sum_i m_i p_i / total mass
I_total_about_COM = sum_i [I_world_i + m_i (|r_i|² I - r_i r_i^T)]
  where p_i is world COM, r_i = p_i - COM.
```

The mass matrix is symmetric and satisfies T = 0.5 qdot^T M qdot for
rigid-body kinetic energy. Applied gravity is the negative gradient of
potential energy U = -sum_i m_i g_world dot p_i. Compensation uses the
opposite sign. The algorithm checks finite values, positive masses,
symmetric positive-definite inertia tensors and the rigid-body
principal-moment triangle inequality. Scaled Cholesky pivots must
exceed 1e-12. Inertia tensors are scaled by their largest absolute
entry; the mass matrix is normalized by sqrt(M_ii) sqrt(M_jj) so mixed
coordinate units do not distort the criterion. Non-positive mass
diagonals and numerically ill-conditioned matrices are rejected, even
if a higher-precision representation might be valid. A nonzero mimic
derivative that underflows (or overflows) also fails closed; actual
zero multipliers remain valid. No numerical overflow is converted into
a model value.

## Validation

Synthetic fixtures compare planar Jacobians against analytic expressions
and central finite differences; chained cross-branch mimic coefficients
against an independent finite difference; MJCF offset pivots against
their analytic world position and derivative; two-link mass matrices
against closed-form expressions, kinetic energy and finite differences of
gravitational potential. A 2 kg arm with COM 1 m from a hinge and
Iyy = 0.2 kg m² gives M = 2.2 kg m² and applied gravity 19.62 Nm at
the tested configuration; the MJCF fixture has no fabricated world mass.
A rotated-prismatic example validates inertia-frame rotation and
mass/force units. Error cases exercise missing or inferred inertia,
nonphysical tensors, topology, unsupported joints and bounds. A
subnormal indefinite tensor previously returned a negative mass matrix
entry (-9.9e-321); it is now rejected. An extreme finite mimic chain
previously lost its 1e-200 derivative by multiplying in reverse order;
it now returns the representable derivative. A mass matrix that rounds
to rank one is rejected; a tiny isotropic inertia is accepted while
a near-singular tensor is rejected. The quaternion and scale-invariance
regressions remain separate and intact. The integrated core passed
58 tests, including 19 rigid-body analysis and two parser-cardinality
tests; strict Clippy and scoped formatting checks passed. An explicit
coordinate-only root with a translated/rotated fixed mount preserves
the analytic pendulum mass matrix and gravity torque without adding
mass. Default analysis rejects the missing root inertia, and the opt-in
rejects non-root, authored geometry (including unknown/empty tags),
authored inertia, articulated or multiple/no child mounts, and missing
inertia on any real body.

## Limitations

This is a static/fixed-base rigid-body analysis, not a full physics
simulator or certification. There is no collision response, contact,
fluid force, inverse dynamics velocity term, Coriolis/centrifugal
vector, damping, friction, motor/armature/transmission inertia,
compliance, closed-chain constraints, or floating-base dynamics.
The caller must transform real measured inertial data into the correct
model frame, choose gravity and supply measured configuration values.
Model-level mass limits and controller behavior are not qualified.
Refer to [MJCF subset](MJCF_SUBSET.md) for accepted features and preview
inertia limitations. No inference from mesh bounds enters strict dynamics.
