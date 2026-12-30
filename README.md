# urdf-kincheck

```text
 URDF / basic MJCF
        |
   parse + topology
        |
   mimic graph ---> findings (text / CSV)
        |
   rigid FK -----> joint positions / SE(3) frame data
```

Offline Rust checker and forward-kinematics reference. A browser viewer is included; no uploaded models or external assets are required.

## Quick start

Requires Rust 1.88+.

```sh
gh repo clone roscore/urdf-kincheck
cd urdf-kincheck
cargo test --workspace
cargo run -p urdf-kincheck -- check examples/mimic_chain.urdf
cargo run -p urdf-kincheck -- joints examples/mimic_chain.urdf --position leader=0.2
cargo run -p urdf-kincheck -- fk examples/mimic_chain.urdf --position leader=0.2
```

Expected joint values (rad): `leader=0.2`, `first=-0.3`, `second=0.05`.
FK exports position in metres and a row-major 3×3 rotation. Joint angles are radians; prismatic values are metres. Use `check FILE --csv` for findings. Exit status: 0 success (warnings permitted), 1 model Problems from check, 2 input/parse/FK errors.

## Scope

- URDF scalar mimic dependencies resolve through chains independent of declaration order. Missing/ambiguous references, unsupported joints, cycles and non-finite values are rejected by the CLI.
- No physical simulation, controller, mesh loading, dynamic collision guarantee or joint limit clamping. FK assumes fixed and one-DoF joints; the GUI still previews unsupported multi-DoF joints at rest.
- [Rules and thresholds](docs/RULES.md), [provenance](PROVENANCE.md).

## Browser demo

```sh
rustup target add wasm32-unknown-unknown
cargo install trunk --version 0.22.1 --locked
trunk build --release
bash tools/check_dist_csp.sh
trunk serve
```

Open the URL printed by Trunk. The build's public path is `/urdf-kincheck/`.

MIT. Derived from `roscore/urdf-check`, with original copyright retained.
