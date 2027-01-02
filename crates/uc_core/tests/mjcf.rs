use std::f64::consts::FRAC_PI_2;
use uc_core::{
    kin,
    model::{load, InertialSource, JKind},
};

fn close(a: [f64; 3], b: [f64; 3]) {
    for i in 0..3 {
        assert!((a[i] - b[i]).abs() < 1e-10, "{a:?} != {b:?}");
    }
}
fn rotation(src: &str) -> [[f64; 3]; 3] {
    load(src).unwrap().joints[0].origin.r
}

#[test]
fn local_joint_axis_pivot_and_slide_units() {
    let src = r#"<mujoco><worldbody><body name="hinge" pos="1 2 3"
        quat="0.7071067811865476 0 0 0.7071067811865476">
        <joint type="hinge" pos="1 0 0" axis="0 0 2" range="-90 90"/>
        <body name="slide" pos="2 0 0"><joint type="slide" axis="0 1 0"
            range="-0.2 0.3"/></body>
        </body></worldbody></mujoco>"#;
    let m = load(src).unwrap();
    assert_eq!(m.joints[0].kind, JKind::Revolute);
    assert_eq!(m.joints[1].kind, JKind::Prismatic);
    let lim = m.joints[0].limit.as_ref().unwrap();
    assert_eq!((lim.lower, lim.upper), (-FRAC_PI_2, FRAC_PI_2));
    let lim = m.joints[1].limit.as_ref().unwrap();
    assert_eq!((lim.lower, lim.upper), (-0.2, 0.3));
    let tf = kin::fk(&m, &[FRAC_PI_2, 0.25]);
    // Hinge local +x pivot stays at (1,3,3); body-local origin
    // rotates about it and body frame's accumulated yaw becomes 180 deg.
    close(tf[1].apply([1., 0., 0.]), [1., 3., 3.]);
    close(tf[1].t, [2., 3., 3.]);
    close(tf[2].t, [0., 2.75, 3.]);
}

#[test]
fn orientation_representations_and_euler_conventions() {
    let xyz = rotation(r#"<mujoco><worldbody><body euler="90 90 0"/></worldbody></mujoco>"#);
    let fixed = rotation(
        r#"<mujoco><compiler eulerseq="XYZ" angle="radian"/><worldbody>
        <body euler="1.5707963267948966 1.5707963267948966 0"/></worldbody></mujoco>"#,
    );
    close(kin::mat_vec(&xyz, [0., 0., 1.]), [1., 0., 0.]);
    close(kin::mat_vec(&fixed, [0., 0., 1.]), [0., -1., 0.]);
    let axisangle =
        rotation(r#"<mujoco><worldbody><body axisangle="0 0 2 90"/></worldbody></mujoco>"#);
    let xyaxes =
        rotation(r#"<mujoco><worldbody><body xyaxes="0 2 0 -3 1 0"/></worldbody></mujoco>"#);
    let zaxis = rotation(r#"<mujoco><worldbody><body zaxis="1 0 0"/></worldbody></mujoco>"#);
    close(kin::mat_vec(&axisangle, [1., 0., 0.]), [0., 1., 0.]);
    close(kin::mat_vec(&xyaxes, [0., 1., 0.]), [-1., 0., 0.]);
    close(kin::mat_vec(&zaxis, [0., 0., 1.]), [1., 0., 0.]);
}

#[test]
fn explicit_inertial_frames_and_preview_provenance() {
    let m = load(r#"<mujoco><worldbody>
       <body name="diag"><inertial pos="1 2 3" mass="3" quat="0.7071067811865476 0 0 0.7071067811865476"
       diaginertia="1 2 2.5"/></body>
       <body name="full"><inertial pos="0 1 0" mass="2" fullinertia="2 3 4 0.2 0.3 0.4"/></body>
       <body name="inferred"><geom type="box" size="1 1 1" mass="3"/></body>
       </worldbody></mujoco>"#).unwrap();
    let d = m.links[1].inertial.as_ref().unwrap();
    assert_eq!(d.source, InertialSource::Explicit);
    assert_eq!(d.mass, 3.);
    close(d.origin.t, [1., 2., 3.]);
    close(kin::mat_vec(&d.origin.r, [1., 0., 0.]), [0., 1., 0.]);
    assert_eq!(d.inertia, [[1., 0., 0.], [0., 2., 0.], [0., 0., 2.5]]);
    let f = m.links[2].inertial.as_ref().unwrap();
    assert_eq!(f.source, InertialSource::Explicit);
    assert_eq!(f.origin.r, kin::I3);
    assert_eq!(f.inertia, [[2., 0.2, 0.3], [0.2, 3., 0.4], [0.3, 0.4, 4.]]);
    assert_eq!(
        m.links[3].inertial.as_ref().unwrap().source,
        InertialSource::Inferred
    );
}

#[test]
fn reject_ambiguous_or_unimplemented_transformations() {
    for body in [
        r#"<body><joint/><joint type="slide"/></body>"#,
        r#"<body><joint type="unknown"/></body>"#,
        r#"<body><joint axis="0 0 0"/></body>"#,
        r#"<body><joint ref="10"/></body>"#,
        r#"<body><joint armature="0.1"/></body>"#,
        r#"<body><joint range="1"/></body>"#,
        r#"<body><joint limited="true"/></body>"#,
        r#"<body quat="0 0 0 0"/>"#,
        r#"<body quat="1 0 0 0" euler="0 0 0"/>"#,
        r#"<body xyaxes="1 0 0 2 0 0"/>"#,
        r#"<body><inertial mass="1" diaginertia="1 2 3"/></body>"#,
        r#"<body><inertial pos="0 0 0" mass="1" fullinertia="1 2 3"/></body>"#,
        r#"<body><inertial pos="0 0 0" mass="1" quat="1 0 0 0" fullinertia="1 2 3 0 0 0"/></body>"#,
        r#"<body><body><freejoint/></body></body>"#,
        r#"<body childclass="unexpanded"/>"#,
        r#"<frame><body/></frame>"#,
        r#"<joint/>"#,
        r#"<body><geom type="capsule" size="1" fromto="0 0 0 0 0 0"/></body>"#,
    ] {
        let xml = format!("<mujoco><worldbody>{body}</worldbody></mujoco>");
        assert!(load(&xml).is_err(), "accepted {body}");
    }
    for extra in [
        r#"<default><joint type="slide"/></default>"#,
        r#"<compiler angle="gradians"/>"#,
        r#"<compiler eulerseq="xyw"/>"#,
        r#"<compiler settotalmass="1"/>"#,
        r#"<compiler autolimits="false"/>"#,
        r#"<include file="external.xml"/>"#,
        r#"<equality><joint joint1="j"/></equality>"#,
        r#"<tendon><fixed name="t"/></tendon>"#,
    ] {
        let xml = format!(
            r#"<mujoco>{extra}<worldbody><body><joint range="-90 90"/></body></worldbody></mujoco>"#
        );
        assert!(load(&xml).is_err(), "accepted {extra}");
    }
}

#[test]
fn autolimits_explicit_and_free_ball_metadata() {
    let m = load(
        r#"<mujoco><compiler autolimits="false"/><worldbody>
       <body><joint limited="true" range="-90 90"/></body>
       <body><joint limited="false" range="-90 90"/></body>
       <body><freejoint/><body><joint type="ball"/></body></body>
       </worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(m.joints[0].kind, JKind::Revolute);
    assert_eq!(m.joints[1].kind, JKind::Continuous);
    assert_eq!(m.joints[2].kind, JKind::Floating);
    assert_eq!(m.joints[3].kind, JKind::Ball);
    assert_eq!(m.dof(), 11);
}
