# Isaac Sim / OpenUSD input

```text
local USD robot asset -- official Isaac Sim USD-to-URDF exporter --+
                                                                 |
local, self-contained USDA -- OpenUSD pxr -- strict snapshot -----+-- Kincheck
                                             |                   |  URDF 1.1
local snapshot JSON -------------------------+-------------------+
```

For ordinary Isaac Sim assets, use its own **File > Export to URDF** workflow
or `isaacsim.asset.exporter.urdf.UsdToUrdfConverter` from an installed,
version-matched Isaac Sim environment. Select the intended robot articulation
instead of the complete scene. Export locally; then run Kincheck on the resulting
URDF. The exporter can approximate unsupported data or supply placeholder
limits; inspect its warnings. Kincheck is not a USD composition engine and does
not retrieve or open meshes. Use a local source that you have permission to
process; the repository includes no Isaac assets.

## Small self-contained layers and inspection fixtures

A separate optional Python boundary uses the official `pxr` OpenUSD bindings
for reading USDA, with no Rust or WASM dependency changes. Install those
bindings yourself in an isolated environment if needed. The script will not
install any package, open network assets, launch Isaac Sim or run physics.
It also accepts the documented intermediate JSON with the Python standard
library alone. The checked-in examples were generated from scratch.

```sh
python tools/usd_kincheck_bridge.py examples/usd_rigid_tree.usda > robot.urdf
cargo run --locked -p urdf-kincheck -- fk robot.urdf
cargo run --locked -p urdf-kincheck -- fk robot.urdf --position joint_0_Hinge=1.5707963267948966
cargo run --locked -p urdf-kincheck -- check robot.urdf
cargo run --locked -p urdf-kincheck -- jacobian robot.urdf --link body_1_Tip --point 0.1,-0.01,0
cargo run --locked -p urdf-kincheck -- dynamics robot.urdf --gravity 0,0,-9.81 --massless-root stage_world
python tools/usd_kincheck_bridge.py examples/usd_rigid_tree.json > snapshot.urdf
python -m unittest discover -s tools -p test_usd_kincheck_bridge.py -v
```

The direct bridge is a **kinematic inspection** adapter, not simulator-ready
URDF. It deliberately does not synthesize effort, rate or actuator limits
from USD drives. Its generated fixed `stage_world` link is a coordinate frame,
not a physical rigid body. The checker may report missing inertia on this
frame or missing effort/velocity ratings; do not misinterpret these as measured
properties. Existing Kincheck CLI exit semantics are unchanged.
Strict dynamics rejects missing inertia by default. The optional `--massless-root stage_world`
assertion is valid only for an explicitly confirmed empty coordinate root with one
fixed child; it never skips any other rigid body. See [the analysis interface](analysis-interface.md).

### Supported direct subset

- One local `#usda 1.0` layer, explicitly authored positive `metersPerUnit`,
  `kilogramsPerUnit`, and `upAxis` Y or Z. Real `.usd`, `.usdc`, `.usdz`,
  composition, references/payloads (including internal composition), variants,
  asset paths, instances, time samples, overrides and classes are rejected.
- One connected, directed rigid-body tree. `body0` is the parent; `body1` is
  the child, both exact rigid-body prim paths. Fixed, revolute, prismatic and
  unbounded revolute (continuous) joints are supported; no reversing of body
  relationships, loops, world-attached joints, multi-axis/PhysX joints or drives.
- Default zero pose: both joint attachment frames must coincide in the
  authored world pose within 1 micrometre and 1 microradian. The adapter
  re-expresses the child link in its incoming joint frame and moves its inertial,
  collision/visual and outgoing joint transforms accordingly. The artificial
  root joint retains the stage pose. Only finite rigid transforms, not scale,
  shear, reflections or projective transforms.
- Radians for revolute angles, metres for prismatic distance and translation,
  kilograms for mass, kilograms times metres squared for diagonal inertia.
  Y-up is rotated +90 degrees about X to Z-up. Explicit mass, centre of mass,
  inertia diagonal and principal-axis quaternion required per rigid body;
  no inferred inertia or omitted mass properties.
- Cube, sphere and cylinder primitive geometry only; collision flags and
  default visibility supported. No mesh, material, texture, nondefault purpose,
  collision filtering, drive configuration, physics scene, custom schemas or
  unrecognized authored attributes. USD dimensions are converted to SI and
  cylinder geometry is rotated from its authored axis to the URDF Z axis.

The lexical preflight intentionally rejects reserved composition terms even
inside comments/strings. It is a conservative input gate, not a USDA parser;
only OpenUSD interprets the scene syntax. A layer is parsed into anonymous
memory before creating a stage, after excluding asset references and composition.
Input/output are bounded at 5 MB. A rejected model emits no partial XML to stdout,
and reports the reason on stderr with exit code 2.

### Snapshot schema (v1)

See `examples/usd_rigid_tree.json` for a complete example. Unknown fields,
missing fields, duplicate JSON keys, nonfinite values and inconsistent graphs
are errors. All positions, geometry dimensions and mass properties are in
**stage units** and all rotations are unit WXYZ quaternions. Each body transform
is body-to-stage-world; joint frames are local to their respective body0/body1;
geometry transform and principal axes/centre of mass are local to the body.

- `schema`: `kincheck-usd-rigid-v1`, `meters_per_unit`, `kilograms_per_unit`,
  `up_axis`, `bodies`, `joints`.
- Body: unique absolute `path`, `transform` (`translation`, `rotation_wxyz`),
  `mass`, `center_of_mass`, `principal_axes_wxyz`, `diagonal_inertia`, `geometry`.
- Geometry: `type` (`box` full edge lengths, `sphere` radius, `cylinder` radius
  then height along Z), `dimensions`, `transform`, `visual`, `collision`.
- Joint: `path`, `type`, `body0`, `body1`, `frame0`, `frame1`, `axis` (`X/Y/Z`
  or null for fixed), `lower`, `upper` (degrees for revolute; stage distance for
  prismatic; both null for continuous/fixed).

The fixture checks a Y-up stage in centimetres and half-kilogram mass units.
The tip's original world COM is `(11,20,0)` stage units; in the generated URDF
it is `(0.11,0,0.20)` metres in Z-up world coordinates. The tip link itself
is at its incoming joint `(0.10,0,0.10)` metres, not the original body frame.
The tip mass is 1 kg, diagonal inertia is `(0.00010,0.00015,0.00020)` kg m^2,
and the hinge limits become `[-pi/2,+pi/2]` rad.

## References and licensing

- OpenUSD release API: `openusd.org/release/api/usd_physics_page_front.html`,
  `openusd.org/release/api/class_usd_physics_joint.html`,
  `openusd.org/release/api/class_usd_physics_mass_a_p_i.html`,
  `openusd.org/release/api/class_usd_geom_xform_cache.html`.
- NVIDIA Isaac Sim documentation: `docs.isaacsim.omniverse.nvidia.com`,
  Tutorial: Export URDF and USD to URDF Exporter Extension.
- OpenUSD's optional runtime is separately licensed under Pixar's TOST license
  (`openusd.org/license`); neither its binaries nor NVIDIA/third-party assets
  are redistributed by this MIT repository. See the installed package notices.

The pure converter is tested without OpenUSD; the optional runtime tests use
an actual self-contained layer when `pxr` is installed and otherwise skip.
The synthetic fixture also exercises strict fixed-base mass matrix, gravity and Jacobian calculations after explicit coordinate-root opt-in. This is not a qualification of general USD/Isaac assets or simulator dynamics.
