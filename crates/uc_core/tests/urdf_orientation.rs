use uc_core::{kin::fk, load};

fn chain(version: &str, orientation: &str) -> String {
    format!(
        "<robot name='q90' {version}><link name='base'/><link name='mid'/><link name='tip'/>
        <joint name='j0' type='fixed'><parent link='base'/><child link='mid'/>
        <origin xyz='0 0 0' {orientation}/></joint>
        <joint name='j1' type='fixed'><parent link='mid'/><child link='tip'/>
        <origin xyz='1 0 0'/></joint></robot>"
    )
}

fn close(a: [f64; 3], b: [f64; 3]) {
    for (a, b) in a.into_iter().zip(b) {
        assert!((a - b).abs() < 1e-12, "{a} != {b}");
    }
}

const QZ: &str = "quat_xyzw='0 0 0.7071067811865476 0.7071067811865476'";

#[test]
fn xyzw_fixed_joint_matches_analytic_and_rpy_fk() {
    for version in ["version='1.1'", "version='1.2'"] {
        let m = load(&chain(version, QZ)).unwrap();
        let t = fk(&m, &[0., 0.])[m.link_index("tip").unwrap()];
        close(t.t, [0., 1., 0.]);
        close(t.r[0], [0., -1., 0.]);
        close(t.r[1], [1., 0., 0.]);
        let rpy = load(&chain(version, "rpy='0 0 1.5707963267948966'")).unwrap();
        close(t.t, fk(&rpy, &[0., 0.])[rpy.link_index("tip").unwrap()].t);
    }
}

#[test]
fn quaternion_scale_sign_and_asymmetric_component_order() {
    for q in [
        "quat_xyzw='1 2 3 4'",
        "quat_xyzw='-1 -2 -3 -4'",
        "quat_xyzw='1e307 2e307 3e307 4e307'",
    ] {
        let m = load(&chain("version='1.1'", q)).unwrap();
        let t = fk(&m, &[0., 0.])[m.link_index("tip").unwrap()];
        // Matrix first column, independent analytic formula for xyzw=(1,2,3,4).
        close(t.t, [2. / 15., 14. / 15., -1. / 3.]);
    }
}

#[test]
fn all_origin_consumers_share_xyzw_semantics() {
    let origin = format!("<origin xyz='1 2 3' {QZ}/>");
    let src = format!(
        "<robot name='origins' version='1.2'><link name='base'>
        <inertial>{origin}<mass value='1'/><inertia ixx='1' iyy='1' izz='1'/></inertial>
        <visual>{origin}<geometry><box size='1 2 3'/></geometry></visual>
        <collision>{origin}<geometry><box size='1 2 3'/></geometry></collision>
        </link></robot>"
    );
    let m = load(&src).unwrap();
    let l = &m.links[0];
    for tf in [
        l.inertial.as_ref().unwrap().origin,
        l.visuals[0].origin,
        l.collisions[0].origin,
    ] {
        close(tf.t, [1., 2., 3.]);
        close(tf.apply([1., 0., 0.]), [1., 3., 3.]);
    }
}

#[test]
fn invalid_quaternions_and_conflicts_fail_closed() {
    for attrs in [
        "quat_xyzw='0 0 0 0'",
        "quat_xyzw='1e-30 0 0 0'",
        "quat_xyzw='0 0 1'",
        "quat_xyzw='0 0 1 1 1'",
        "quat_xyzw='NaN 0 0 1'",
        "quat_xyzw='0 0 inf 1'",
        "quat_xyzw='0 0 1e400 1'",
        "quat_xyzw=''",
        "rpy='0 0 0' quat_xyzw='0 0 0 1'",
        "quat_xyzw='0 0 0 1' quat_xyzw='1 0 0 0'",
        "rpy='0 0 0' rpy='0 0 1'",
    ] {
        assert!(load(&chain("version='1.1'", attrs)).is_err(), "{attrs}");
    }
}

#[test]
fn legacy_and_future_versions_are_handled_explicitly() {
    for version in ["", "version='1.0'"] {
        assert!(load(&chain(version, QZ)).is_err(), "{version}");
        let m = load(&chain(version, "rpy='0 0 1.5707963267948966'")).unwrap();
        close(
            fk(&m, &[0., 0.])[m.link_index("tip").unwrap()].t,
            [0., 1., 0.],
        );
    }
    for version in [
        "version='1.3'",
        "version='2.0'",
        "version='garbage'",
        "version=''",
        "version='1.0' version='1.1'",
    ] {
        assert!(load(&chain(version, "")).is_err(), "{version}");
    }
}

#[test]
fn invalid_orientation_rejected_for_geometry_and_inertia() {
    for tag in ["visual", "collision", "inertial"] {
        let src = format!(
            "<robot name='bad' version='1.2'><link name='base'><{tag}>
            <origin quat_xyzw='0 0 0 0'/>
            <geometry><box size='1 2 3'/></geometry>
            </{tag}></link></robot>"
        );
        assert!(load(&src).is_err(), "{tag}");
    }
}

#[test]
fn duplicate_origin_elements_and_xyz_are_rejected() {
    let duplicate = chain("version='1.1'", QZ).replace("</joint>", "<origin rpy='0 0 0'/></joint>");
    assert!(load(&duplicate).is_err());
    assert!(load(&chain("version='1.1'", "xyz='1 2 3'")).is_err());
}
