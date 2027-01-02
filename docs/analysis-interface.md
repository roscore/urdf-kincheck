# Strict kinematics and rigid-body analysis

The browser Analysis tab uses the current joint-slider pose. Select a link
name and a link-local point in metres to compute a world-frame Jacobian; enter
world gravity in m/s^2 to compute the rigid-body dynamics quantities. Results
are cleared on model, pose or input changes; no computation runs per frame.
An unsupported model or missing/invalid real-body inertial produces an explicit error,
never a synthetic mass matrix. The preview's mass estimate is not used.

The same checked core is available in the CLI. From the repository root:

```sh
cargo run --locked -p urdf-kincheck -- jacobian crates/urdf-kincheck/tests/fixtures/analysis_pendulum.urdf --link arm --point 1,0,0 --position hinge=1.5707963267948966
cargo run --locked -p urdf-kincheck -- dynamics crates/urdf-kincheck/tests/fixtures/analysis_pendulum.urdf --gravity 10,0,0 --position hinge=1.5707963267948966
cargo test --locked -p urdf-kincheck
```

Both commands accept named joint values in radians (rotary) or metres
(prismatic); unspecified independent joints default to zero. Mimic follower
values are resolved in the core. The analysis does not clamp joint limits.
Jacobian output is CSV with one row per independent coordinate in document
order; each linear component has units m/q_unit and each angular component
rad/q_unit, expressed in world coordinates. Point input is link-local.

Dynamics output is a long-format CSV: quantity, row, column, value, unit.
The aggregate mass is kg; the position of the COM is world-frame metres;
the inertia about the COM is in world axes (kg*m^2). Mass matrix entries
are in independent coordinate order with explicit mixed-DoF units: kg*m^2
for rotary/rotary, kg*m for mixed, kg for linear/linear. Generalized applied
gravity force is Jv^T m g; static compensation is its negative. Their units
are N*m for rotary and N for linear coordinates. Explicit world gravity is
required. No partial numeric output is emitted on an analysis error.

The direct [USD bridge](ISAAC_USD.md) generates one synthetic coordinate
root, with no physical inertia, linked rigidly to the first body. By default
the strict analysis rejects this missing inertia. Only after confirming
that this frame has no physical mass or geometry, supply the exact name
explicitly using the CLI option or the corresponding browser input:

```sh
python tools/usd_kincheck_bridge.py examples/usd_rigid_tree.usda > robot.urdf
cargo run --locked -p urdf-kincheck -- dynamics robot.urdf --gravity 0,0,-9.81 --massless-root stage_world
```

The opt-in is a caller assertion, validated as a unique empty URDF root with
one fixed child. It does not trust a name automatically and never skips any
other body. The browser clears the assertion on model replacement.


For the synthetic `analysis_pendulum.urdf` fixture, the +90 degree hinge rotates a point one
metre along local x into world y. Its Jacobian is linear (-1,0,0) and angular
(0,0,1). With a 2 kg moving link centred one metre from the hinge and
0.1 kg*m^2 inertia about z, the scalar mass-matrix entry is 2.1 kg*m^2.
World gravity (10,0,0) gives -20 N*m applied gravity and +20 N*m compensation.

The matching synthetic MJCF fixture `crates/urdf-kincheck/tests/fixtures/analysis_pendulum.xml` has explicitly authored inertials. The CLI regression compares both formats for the same pose and world gravity. See [analysis equations](ANALYSIS_MATH.md) and [supported MJCF subset](MJCF_SUBSET.md).

These are fixed-base, scalar-joint rigid-body formulas at a specified pose,
not inverse dynamics with acceleration/velocity terms, contact, friction,
motor/transmission inertia, floating base, or simulator/hardware validation.
