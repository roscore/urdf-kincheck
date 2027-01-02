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
    assert!(joints.status.success(), "{:?}", joints);
    let output = String::from_utf8(joints.stdout).unwrap();
    assert!(output.contains("\"first\",continuous,-0.300000000000,rad"));
    assert!(output.contains("\"second\",continuous,0.050000000000,rad"));
    let fk = run(&["fk", &path, "--position", "leader=0.2"]);
    assert!(fk.status.success(), "{:?}", fk);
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
