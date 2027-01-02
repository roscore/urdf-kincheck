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

## Scale-safe kinematics and viewer (2027-01-01)

Windows x86-64, Rust 1.100.1; 42 workspace tests passed and strict
workspace Clippy (all targets, warnings denied) passed. Seven numeric
regressions exercise finite axis/quaternion scaling, cutoff behavior, and
preview-basis orthogonality. Before the preview fix, the finite direction
(1.7e308, 1.7e308, 0) returned a non-finite basis; after the fix it matches
(1, 1, 0). The existing 35-test Linux result above applies to the earlier candidate.

Trunk 0.22.1 with wasm-bindgen 0.2.130 produced a 331,855-byte WASM
artifact. The generated inline bootstrap matched CSP. A local headless
browser loaded the WASM (HTTP 200, application/wasm), changed the sample
verdict from two Problems and two Warnings to no findings, and recorded
zero runtime errors or external requests. Trunk 0.22.2 is not interchangeable
with the pinned version because it changes the bootstrap hash.

The inherited workspace does not yet pass full rustfmt --check. This change
does not claim physical validation or safety certification.

## Versioned URDF origin orientation (2027-01-02)

Windows x86-64, Rust 1.100.1: 50 workspace tests passed (including the
previous 42), strict workspace Clippy passed. Six orientation cases
failed on the pre-fix parser, then passed after correction. Seven
independent orientation tests plus one CLI integration test were added.
Scoped rustfmt checks for the changed/new test files passed; full
workspace rustfmt still encounters inherited formatting.

The synthetic 90-degree fixed-joint fixture previously placed the tip
at (1, 0, 0) m; both explicit XYZW and the RPY equivalent now place it
at (0, 1, 0) m. Conflicting or zero quaternions previously exited 0;
now exit 2 without numeric CSV. The tests cover all four origin
consumers, asymmetric component order, quaternion sign/scale invariance,
malformed values, duplicate attributes/origins and unsupported versions.
MJCF WXYZ and the large-vector regressions remain intact.

Pinned Trunk 0.22.1 and wasm-bindgen 0.2.130 built offline (333,942-byte
WASM); CSP exact hash and headless viewer sample-switch smoke passed,
with no runtime errors or external requests. Quaternion FK is
verified in core and CLI tests; the browser smoke exercises the
ordinary sample UI, not a separate quaternion rendering oracle.
No physical or full URDF 1.2 conformance claims are made.
