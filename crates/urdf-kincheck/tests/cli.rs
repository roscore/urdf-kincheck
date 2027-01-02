use std::path::PathBuf;
use std::process::{Command, Output};

fn fixture(name: &str) -> String {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name)
        .to_string_lossy()
        .into_owned()
}
fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_urdf-kincheck"))
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn check_and_fk_demo_match_expected_values() {
    let path = fixture("mimic_chain.urdf");
    let checked = run(&["check", &path]);
    assert!(checked.status.success());
    assert!(String::from_utf8_lossy(&checked.stdout).contains("All OK"));
    let joints = run(&["joints", &path, "--position", "leader=0.2"]);
    assert!(joints.status.success(), "{joints:?}");
    let output = String::from_utf8(joints.stdout).unwrap();
    assert!(output.contains("\"first\",continuous,-0.300000000000,rad"));
    assert!(output.contains("\"second\",continuous,0.050000000000,rad"));
    let fk = run(&["fk", &path, "--position", "leader=0.2"]);
    assert!(fk.status.success(), "{fk:?}");
    let output = String::from_utf8(fk.stdout).unwrap();
    let tip = output.lines().find(|l| l.starts_with("\"tip\",")).unwrap();
    let values: Vec<f64> = tip.split(',').skip(1).map(|v| v.parse().unwrap()).collect();
    assert!((values[0] - (1. + 0.2f64.cos() + (-0.1f64).cos())).abs() < 1e-10);
    assert!((values[1] - (0.2f64.sin() + (-0.1f64).sin())).abs() < 1e-10);
    assert!((values[3] - (-0.05f64).cos()).abs() < 1e-10);
}

#[test]
fn invalid_mimic_is_a_problem_and_no_fk_csv_is_emitted() {
    let path = fixture("mimic_cycle.urdf");
    let checked = run(&["check", &path, "--csv"]);
    assert_eq!(checked.status.code(), Some(1));
    assert!(
        String::from_utf8_lossy(&checked.stdout).contains("mimic chain reaches a dependency cycle")
    );
    let fk = run(&["fk", &path]);
    assert_eq!(fk.status.code(), Some(2));
    assert!(fk.stdout.is_empty());
    assert!(String::from_utf8_lossy(&fk.stderr).contains("Cycle"));
}

#[test]
fn malformed_or_dependent_command_values_are_not_accepted() {
    let path = fixture("mimic_chain.urdf");
    for params in [
        vec!["--position", "first=0.2"],
        vec!["--position", "leader=NaN"],
        vec!["--position", "absent=0.2"],
        vec!["--position", "leader=0.2", "--position", "leader=0.3"],
    ] {
        let mut args = vec!["joints", path.as_str()];
        args.extend(params);
        let o = run(&args);
        assert_eq!(o.status.code(), Some(2), "{args:?}");
        assert!(o.stdout.is_empty(), "{args:?}");
    }
}

#[test]
fn help_is_success_and_missing_input_is_an_error() {
    assert!(run(&["--help"]).status.success());
    assert_eq!(run(&["check"]).status.code(), Some(2));
}

#[test]
fn quaternion_fixture_cli_validates_fk_and_rejects_conflicts() {
    let path = fixture("quat_xyzw.urdf");
    let result = run(&["fk", &path]);
    assert!(result.status.success());
    let output = String::from_utf8(result.stdout).unwrap();
    let tip = output.lines().find(|l| l.starts_with("\"tip\",")).unwrap();
    let values: Vec<f64> = tip.split(',').skip(1).map(|v| v.parse().unwrap()).collect();
    assert!(values[0].abs() < 1e-12);
    assert!((values[1] - 1.0).abs() < 1e-12);

    let conflict = fixture("quat_xyzw_conflict.urdf");
    for command in ["check", "joints", "fk"] {
        let result = run(&[command, &conflict]);
        assert_eq!(result.status.code(), Some(2));
        assert!(result.stdout.is_empty());
        assert!(String::from_utf8_lossy(&result.stderr).contains("mutually exclusive"));
    }
}

fn analysis_fixture() -> String {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/analysis_pendulum.urdf")
        .to_string_lossy()
        .into_owned()
}

#[test]
fn strict_jacobian_and_dynamics_match_analytic_pendulum() {
    let path = analysis_fixture();
    let q = "hinge=1.5707963267948966";
    let jac = run(&[
        "jacobian",
        &path,
        "--position",
        q,
        "--link",
        "arm",
        "--point",
        "1,0,0",
    ]);
    assert!(jac.status.success(), "{jac:?}");
    let csv = String::from_utf8(jac.stdout).unwrap();
    let row = csv.lines().nth(1).unwrap();
    let values: Vec<f64> = row.split(',').skip(2).map(|v| v.parse().unwrap()).collect();
    assert_eq!(values.len(), 6);
    for (actual, expected) in values.iter().zip([-1., 0., 0., 0., 0., 1.]) {
        assert!((actual - expected).abs() < 1e-12);
    }
    let dynamics = run(&["dynamics", &path, "--position", q, "--gravity", "10,0,0"]);
    assert!(dynamics.status.success(), "{dynamics:?}");
    let csv = String::from_utf8(dynamics.stdout).unwrap();
    for (key, expected, unit) in [
        ("total_mass,\"\",\"\"", 3., "kg"),
        ("com_world,\"y\",\"\"", 2. / 3., "m"),
        (
            "inertia_about_com_world,\"z\",\"z\"",
            0.2 + 2. / 3.,
            "kg*m^2",
        ),
        ("mass_matrix,\"hinge\",\"hinge\"", 2.1, "kg*m^2"),
        ("gravity_force,\"hinge\",\"\"", -20., "N*m"),
        ("gravity_compensation,\"hinge\",\"\"", 20., "N*m"),
    ] {
        let line = csv.lines().find(|l| l.starts_with(key)).unwrap();
        let cols: Vec<_> = line.split(',').collect();
        assert!(
            (cols[3].parse::<f64>().unwrap() - expected).abs() < 1e-12,
            "{line}"
        );
        assert_eq!(cols[4], unit);
    }
}

#[test]
fn analysis_requires_explicit_finite_inputs_and_never_prints_partial_output() {
    let path = analysis_fixture();
    for args in [
        vec!["jacobian", &path, "--link", "arm"],
        vec!["jacobian", &path, "--link", "absent", "--point", "1,0,0"],
        vec!["jacobian", &path, "--link", "arm", "--point", "NaN,0,0"],
        vec!["jacobian", &path, "--link", "arm", "--point", "1,0"],
        vec!["dynamics", &path],
        vec!["dynamics", &path, "--gravity", "0,0,inf"],
        vec![
            "dynamics",
            &path,
            "--gravity",
            "0,0,-9.81",
            "--gravity",
            "0,0,0",
        ],
    ] {
        let output = run(&args);
        assert_eq!(output.status.code(), Some(2), "{output:?}");
        assert!(output.stdout.is_empty());
    }
    let missing = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/analysis_no_inertia.urdf")
        .to_string_lossy()
        .into_owned();
    let result = run(&["dynamics", &missing, "--gravity", "0,0,-9.81"]);
    assert_eq!(result.status.code(), Some(2));
    assert!(result.stdout.is_empty());
}

#[test]
fn explicit_mjcf_and_urdf_pendulum_analysis_agree() {
    let urdf = analysis_fixture();
    let mjcf = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/analysis_pendulum.xml")
        .to_string_lossy()
        .into_owned();
    for params in [
        vec![
            "--link",
            "arm",
            "--point",
            "1,0,0",
            "--position",
            "hinge=0.3",
        ],
        vec!["--gravity", "10,0,-9.81", "--position", "hinge=0.3"],
    ] {
        let command = if params[0] == "--link" {
            "jacobian"
        } else {
            "dynamics"
        };
        let collect = |path: &str| {
            let mut args = vec![command, path];
            args.extend(&params);
            let output = run(&args);
            assert!(output.status.success(), "{output:?}");
            String::from_utf8(output.stdout).unwrap()
        };
        let a = collect(&urdf);
        let b = collect(&mjcf);
        let a_lines: Vec<_> = a.lines().collect();
        let b_lines: Vec<_> = b.lines().collect();
        assert_eq!(a_lines.len(), b_lines.len());
        assert_eq!(a_lines[0], b_lines[0]);
        for (a, b) in a_lines.iter().skip(1).zip(b_lines.iter().skip(1)) {
            let aa: Vec<_> = a.split(',').collect();
            let bb: Vec<_> = b.split(',').collect();
            assert_eq!(aa.len(), bb.len());
            for (x, y) in aa.iter().zip(bb.iter()) {
                if let (Ok(x), Ok(y)) = (x.parse::<f64>(), y.parse::<f64>()) {
                    assert!((x - y).abs() < 1e-12, "{x} != {y}");
                } else {
                    assert_eq!(x, y);
                }
            }
        }
    }
}

#[test]
fn massless_coordinate_root_is_explicit_and_narrowly_validated() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/analysis_massless_root.urdf")
        .to_string_lossy()
        .into_owned();
    let base = analysis_fixture();
    let gravity = "0,10,0";
    let strict = run(&["dynamics", &path, "--gravity", gravity]);
    assert_eq!(strict.status.code(), Some(2));
    assert!(strict.stdout.is_empty());
    let explicit = run(&[
        "dynamics",
        &path,
        "--gravity",
        gravity,
        "--massless-root",
        "frame_root",
    ]);
    assert!(explicit.status.success(), "{explicit:?}");
    let expected = run(&["dynamics", &base, "--gravity", gravity]);
    assert!(expected.status.success());
    assert_eq!(explicit.stdout, expected.stdout);
    for (file, name) in [(&path, "base"), (&path, "absent"), (&base, "base")] {
        let bad = run(&[
            "dynamics",
            file,
            "--gravity",
            gravity,
            "--massless-root",
            name,
        ]);
        assert_eq!(bad.status.code(), Some(2), "{bad:?}");
        assert!(bad.stdout.is_empty());
    }
}
