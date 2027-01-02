use uc_core::{load, model::InertialSource};

#[test]
fn duplicate_attribute_is_error_in_both_formats() {
    for src in [
        "<mujoco><worldbody><body><inertial pos='0 0 0' mass='1' mass='100' diaginertia='1 1 1'/></body></worldbody></mujoco>",
        "<mujoco><compiler angle='degree' angle='radian'/><worldbody><body/></worldbody></mujoco>",
        "<robot><link name='a'><inertial><mass value='1' value='100'/><inertia ixx='1' iyy='1' izz='1'/></inertial></link></robot>",
        "<robot><link name='a' name='b'/></robot>",
        "<robot><link name='a' name='a'/></robot>",
    ] {
        let error = load(src).unwrap_err();
        assert!(error.message(true).contains("duplicate attribute"), "{error:?}");
        assert!(error.col > 0);
    }
}

#[test]
fn urdf_inertial_children_have_exact_cardinality_when_present() {
    let mass = "<mass value='1'/>";
    let inertia = "<inertia ixx='1' iyy='1' izz='1'/>";
    let valid = format!("<inertial>{mass}{inertia}</inertial>");
    for body in [
        format!("{valid}{valid}"),
        format!("<inertial>{mass}{mass}{inertia}</inertial>"),
        format!("<inertial>{mass}{inertia}{inertia}</inertial>"),
        format!("<inertial>{mass}</inertial>"),
        format!("<inertial>{inertia}</inertial>"),
        "<inertial/>".into(),
    ] {
        let src = format!("<robot><link name='a'>{body}</link></robot>");
        assert!(load(&src).is_err(), "accepted {body}");
    }
    let src = format!("<robot><link name='a'>{valid}</link></robot>");
    let m = load(&src).unwrap();
    assert_eq!(
        m.links[0].inertial.as_ref().unwrap().source,
        InertialSource::Explicit
    );
    assert!(load("<robot><link name='a'/></robot>").unwrap().links[0]
        .inertial
        .is_none());
}
