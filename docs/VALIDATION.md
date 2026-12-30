# Validation

Baseline: `roscore/urdf-check@b607cfb0801a0774d06c16278dc8a492acc86e56`, 13 core tests passed. Two new independent regressions reproduced the defects: a two-hop mimic position was 49.7 instead of 0.05 in the synthetic test; a missing mimic target returned no mimic diagnostic.

Candidate: Rust 1.88.0, Linux x86_64 host. The full workspace passed 35 tests: 13 upstream core tests, 5 new mimic regressions, 13 upstream viewer tests, 4 CLI subprocess tests.

```sh
cargo test --locked --workspace
cargo build --locked --release --target wasm32-unknown-unknown -p uc_web
trunk build --release
bash tools/check_dist_csp.sh
bash tools/privacy_check.sh
```

The Trunk 0.22.1 release build produced JavaScript/WASM and one inline bootstrap; the bootstrap hash matches the actual generated script under the new public path. The candidate was not deployed. Browser runtime smoke testing was unavailable because the executor's Chromium launcher had no installed browser binary.

## Independent fixture

`examples/mimic_chain.urdf` declares scalar joints in reverse dependency order.
At leader = 0.2 rad:

| Quantity | Analytical value | CLI result |
|---|---:|---:|
| First follower [rad] | -0.3 | -0.300000000000 |
| Second follower [rad] | 0.05 | 0.050000000000 |
| Tip x [m] | 1+cos(0.2)+cos(-0.1) | 2.975070743119 |
| Tip y [m] | sin(0.2)+sin(-0.1) | 0.098835914148 |

`examples/mimic_cycle.urdf` produces Problems; check exits 1 and FK exits 2 without numeric CSV. No physical tests, performance benchmarks, physics-engine validation or safety certification are claimed.
