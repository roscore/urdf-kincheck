use uc_core::kin::{effective, fk};
use uc_core::{check, load, Sev};

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} != {expected}");
}

fn robot(joints: &str) -> String {
    format!("<robot name='mimic_fixture'><link name='root'/><link name='a'/><link name='b'/><link name='c'/><link name='d'/>{joints}</robot>")
}

fn rev(name: &str, parent: &str, child: &str, mimic: &str) -> String {
    format!("<joint name='{name}' type='continuous'><parent link='{parent}'/><child link='{child}'/><origin xyz='1 0 0'/><axis xyz='0 0 1'/>{mimic}</joint>")
}

#[test]
fn multi_hop_fk_matches_hand_calculated_transform_in_either_declaration_order() {
    let j0 = rev("leader", "root", "a", "");
    let j1 = rev(
        "first",
        "a",
        "b",
        "<mimic joint='leader' multiplier='-2' offset='0.1'/>",
    );
    let j2 = rev(
        "second",
        "b",
        "c",
        "<mimic joint='first' multiplier='0.5' offset='0.2'/>",
    );
    let j3 = rev("default", "c", "d", "<mimic joint='second'/>");
    for order in [format!("{j0}{j1}{j2}{j3}"), format!("{j3}{j2}{j1}{j0}")] {
        let m = load(&robot(&order)).unwrap();
        let q: Vec<_> = m
            .joints
            .iter()
            .map(|j| if j.name == "leader" { 0.2 } else { 99.0 })
            .collect();
        let expected = [
            ("leader", 0.2),
            ("first", -0.3),
            ("second", 0.05),
            ("default", 0.05),
        ];
        let resolved = effective(&m, &q);
        for (j, value) in m.joints.iter().zip(resolved) {
            close(
                value,
                expected.iter().find(|(name, _)| j.name == *name).unwrap().1,
            );
        }

        // Independent analytic serial chain: each joint origin is +1 m on its
        // parent's x axis; accumulated angles are 0.2, -0.1, -0.05, 0 radians.
        let tf = fk(&m, &q);
        let tip = tf[m.link_index("d").unwrap()];
        close(
            tip.t[0],
            1.0 + 0.2f64.cos() + (-0.1f64).cos() + (-0.05f64).cos(),
        );
        close(tip.t[1], 0.2f64.sin() + (-0.1f64).sin() + (-0.05f64).sin());
        close(tip.r[0][0], 1.0);
        close(tip.r[1][0], 0.0);
        assert_eq!(m.dof(), 1);
    }
}

#[test]
fn missing_and_cyclic_mimic_chains_are_reported_not_silently_previewed_as_independent() {
    let bodies = [
        rev("missing", "root", "a", "<mimic joint='absent'/>")
            + &rev("dependent", "a", "b", "<mimic joint='missing'/>"),
        rev("self", "root", "a", "<mimic joint='self'/>")
            + &rev("dependent", "a", "b", "<mimic joint='self'/>"),
        rev("first", "root", "a", "<mimic joint='second'/>")
            + &rev("second", "a", "b", "<mimic joint='first'/>"),
    ];
    for body in bodies {
        let m = load(&robot(&body)).unwrap();
        let findings = check(&m);
        for (idx, joint) in m.joints.iter().enumerate() {
            assert!(
                findings.iter().any(|f| f.joint == Some(idx)
                    && f.sev() == Sev::Bad
                    && f.reason(true).contains("mimic")),
                "no mimic diagnostic for {}",
                joint.name
            );
        }
        assert_eq!(effective(&m, &[7.0, 8.0]), vec![0.0, 0.0]);
    }
}

#[test]
fn ambiguous_non_scalar_and_nonfinite_mimic_chains_have_specific_findings() {
    use uc_core::Code;
    let fixed = "<joint name='leader' type='fixed'><parent link='root'/><child link='a'/></joint>";
    let cases = [
        (
            rev("leader", "root", "a", "") + &rev("leader", "a", "b", "")
                + &rev("follower", "b", "c", "<mimic joint='leader'/>"),
            Code::MimicAmbiguous,
        ),
        (
            fixed.to_string() + &rev("follower", "a", "b", "<mimic joint='leader'/>"),
            Code::MimicNonScalar,
        ),
        (
            rev("leader", "root", "a", "")
                + "<joint name='follower' type='fixed'><parent link='a'/><child link='b'/><mimic joint='leader'/></joint>",
            Code::MimicNonScalar,
        ),
        (
            rev("leader", "root", "a", "")
                + &rev("intermediate", "a", "b", "<mimic joint='leader' offset='1e308'/>")
                + &rev("follower", "b", "c", "<mimic joint='intermediate' multiplier='10'/>"),
            Code::MimicNonFinite,
        ),
    ];
    for (src, code) in cases {
        let m = load(&robot(&src)).unwrap();
        let f = check(&m);
        let finding = f
            .iter()
            .find(|f| f.code == code && f.subject == "follower")
            .expect("specific diagnostic");
        assert_eq!(finding.sev(), Sev::Bad);
        assert!(finding.reason(true).contains("mimic"));
        assert!(finding.reason(false).contains("mimic"));
        assert!(finding.joint.is_some() && finding.link.is_some());
        assert_eq!(effective(&m, &[])[finding.joint.unwrap()], 0.);
    }
}

#[test]
fn shared_prismatic_leader_couples_motion_and_zero_multiplier_is_constant() {
    let m = load(&robot(
        "<joint name='leader' type='prismatic'><parent link='root'/><child link='a'/><axis xyz='1 0 0'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>
         <joint name='left' type='prismatic'><parent link='root'/><child link='b'/><axis xyz='0 1 0'/><mimic joint='leader' multiplier='2' offset='0.1'/><limit lower='-2' upper='2' effort='1' velocity='1'/></joint>
         <joint name='right' type='prismatic'><parent link='root'/><child link='c'/><axis xyz='0 1 0'/><mimic joint='leader' multiplier='-2' offset='-0.1'/><limit lower='-2' upper='2' effort='1' velocity='1'/></joint>
         <joint name='constant' type='prismatic'><parent link='root'/><child link='d'/><axis xyz='0 0 1'/><mimic joint='left' multiplier='0' offset='0.3'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>"
    )).unwrap();
    let tf = fk(&m, &[0.2, 99., 99., 99.]);
    close(tf[m.link_index("a").unwrap()].t[0], 0.2);
    close(tf[m.link_index("b").unwrap()].t[1], 0.5);
    close(tf[m.link_index("c").unwrap()].t[1], -0.5);
    close(tf[m.link_index("d").unwrap()].t[2], 0.3);
    assert_eq!(m.dof(), 1);
}

#[test]
fn long_dependency_chain_is_iterative_and_does_not_use_follower_input() {
    // Model-internal synthetic fixture isolates the resolver from XML/link tree.
    let mut m = load(&robot(&rev("leader", "root", "a", ""))).unwrap();
    let template = m.joints[0].clone();
    let n = 4096;
    let mut joints = Vec::with_capacity(n);
    for i in (0..n).rev() {
        let mut j = template.clone();
        j.name = format!("joint{i}");
        j.mimic = (i != 0).then(|| (format!("joint{}", i - 1), 1., 0.125));
        joints.push(j);
    }
    m.joints = joints;
    let mut q = vec![99.; n];
    q[n - 1] = 0.5;
    let result = effective(&m, &q);
    close(result[0], 0.5 + 4095. * 0.125);
    close(result[n - 1], 0.5);
}
