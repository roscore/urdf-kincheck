use uc_core::{
    analysis::{kinematics, MAX_ANALYSIS_DOF},
    kin::{dot, fk, mat_vec, sub},
    load,
};

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b}");
}
fn vnear(a: [f64; 3], b: [f64; 3], tol: f64) {
    for (a, b) in a.into_iter().zip(b) {
        near(a, b, tol);
    }
}
fn link(name: &str, mass: f64, x: f64, inertia: [f64; 3]) -> String {
    format!(
        "<link name='{name}'><inertial><origin xyz='{x} 0 0'/>
         <mass value='{mass}'/><inertia ixx='{}' iyy='{}' izz='{}'
         ixy='0' ixz='0' iyz='0'/></inertial></link>",
        inertia[0], inertia[1], inertia[2]
    )
}
fn fixed(name: &str, p: &str, c: &str) -> String {
    format!("<joint name='{name}' type='fixed'><parent link='{p}'/><child link='{c}'/></joint>")
}
fn j(name: &str, p: &str, c: &str, kind: &str, origin: &str, axis: &str, extra: &str) -> String {
    format!(
        "<joint name='{name}' type='{kind}'><parent link='{p}'/><child link='{c}'/>
         {origin}<axis xyz='{axis}'/>{extra}</joint>"
    )
}
fn robot(body: &str) -> String {
    format!("<robot name='synthetic'>{body}</robot>")
}
fn two_link() -> String {
    robot(&format!(
        "{}{}{}{}{}",
        link("base", 1., 0., [0.1, 0.1, 0.1]),
        link("a", 2., 0.5, [0.2, 0.2, 0.2]),
        link("b", 3., 0.4, [0.3, 0.3, 0.3]),
        j("j1", "base", "a", "continuous", "", "0 0 1", ""),
        j(
            "j2",
            "a",
            "b",
            "continuous",
            "<origin xyz='1 0 0'/>",
            "0 0 1",
            ""
        )
    ))
}
#[test]
fn planar_jacobian_matches_analytic_and_finite_differences() {
    let m = load(&two_link()).unwrap();
    let q: [f64; 2] = [0.3, -0.7];
    let a = kinematics(&m, &q).unwrap();
    let tip = m.link_index("b").unwrap();
    let p = [1., 0., 0.];
    let j = a.point_jacobian(tip, p).unwrap();
    assert_eq!(a.joint_indices(), &[0, 1]);
    let (s1, c1) = q[0].sin_cos();
    let (s12, c12) = (q[0] + q[1]).sin_cos();
    vnear(j.linear[0], [-s1 - s12, c1 + c12, 0.], 1e-12);
    vnear(j.linear[1], [-s12, c12, 0.], 1e-12);
    for col in 0..2 {
        vnear(j.angular[col], [0., 0., 1.], 1e-12);
        let mut qp = q;
        let mut qm = q;
        qp[col] += 1e-6;
        qm[col] -= 1e-6;
        let fp = kinematics(&m, &qp).unwrap().link_transforms()[tip].apply(p);
        let fm = kinematics(&m, &qm).unwrap().link_transforms()[tip].apply(p);
        vnear(j.linear[col], sub(fp, fm).map(|x| x / 2e-6), 1e-9);
    }
    let preview = fk(&m, &q);
    for (a, b) in a.link_transforms().iter().zip(preview) {
        vnear(a.t, b.t, 1e-12);
        for i in 0..3 {
            vnear(a.r[i], b.r[i], 1e-12);
        }
    }
}
#[test]
fn rotated_prismatic_axis_is_world_oriented() {
    let m = load(&robot(&format!(
        "<link name='base'/><link name='slider'/>{}",
        j(
            "slide",
            "base",
            "slider",
            "prismatic",
            "<origin rpy='0 0 1.5707963267948966'/>",
            "5 0 0",
            ""
        )
    )))
    .unwrap();
    let k = kinematics(&m, &[0.4]).unwrap();
    vnear(k.link_transforms()[1].t, [0., 0.4, 0.], 1e-12);
    let jac = k.point_jacobian(1, [0.1, 0.2, 0.3]).unwrap();
    vnear(jac.linear[0], [0., 1., 0.], 1e-12);
    vnear(jac.angular[0], [0.; 3], 1e-12);
}
#[test]
fn mujoco_local_pivot_is_not_body_origin() {
    let m = load(
        "<mujoco><compiler angle='radian'/><worldbody>
         <body name='pendulum' pos='2 0 0'><joint name='hinge' axis='0 0 1' pos='1 0 0'/>
         <geom type='sphere' size='0.1'/></body></worldbody></mujoco>",
    )
    .unwrap();
    let k = kinematics(&m, &[std::f64::consts::FRAC_PI_2]).unwrap();
    let l = m.link_index("pendulum").unwrap();
    vnear(k.link_transforms()[l].t, [3., -1., 0.], 1e-12);
    let jac = k.point_jacobian(l, [0., 0., 0.]).unwrap();
    vnear(jac.linear[0], [1., 0., 0.], 1e-12);
    vnear(jac.angular[0], [0., 0., 1.], 1e-12);
}
#[test]
fn mimic_chain_cross_branch_contributes_exact_derivative() {
    let m = load(&robot(&format!(
        "<link name='base'/><link name='leader'/><link name='a'/><link name='b'/>{}{}{}",
        j(
            "second",
            "a",
            "b",
            "prismatic",
            "",
            "0 1 0",
            "<mimic joint='first' multiplier='0.5' offset='0.25'/>"
        ),
        j(
            "first",
            "base",
            "a",
            "prismatic",
            "",
            "1 0 0",
            "<mimic joint='drive' multiplier='-2' offset='1'/>"
        ),
        j("drive", "base", "leader", "prismatic", "", "0 0 1", "")
    )))
    .unwrap();
    let k = kinematics(&m, &[0.3]).unwrap();
    assert_eq!(k.joint_indices(), &[2]);
    let b = m.link_index("b").unwrap();
    vnear(k.link_transforms()[b].t, [0.4, 0.45, 0.], 1e-12);
    let jac = k.point_jacobian(b, [0.; 3]).unwrap();
    vnear(jac.linear[0], [-2., -1., 0.], 1e-12);
    let plus = kinematics(&m, &[0.300001]).unwrap().link_transforms()[b].t;
    let minus = kinematics(&m, &[0.299999]).unwrap().link_transforms()[b].t;
    vnear(jac.linear[0], sub(plus, minus).map(|x| x / 2e-6), 1e-9);
}
#[test]
fn analytic_pendulum_mass_gravity_and_com() {
    let m = load(&robot(&format!(
        "{}{}{}",
        link("base", 1., 0., [0.1; 3]),
        link("arm", 2., 1., [0.1, 0.2, 0.2]),
        j("hinge", "base", "arm", "continuous", "", "0 1 0", "")
    )))
    .unwrap();
    let d = kinematics(&m, &[0.])
        .unwrap()
        .dynamics([0., 0., -9.81])
        .unwrap();
    near(d.total_mass, 3., 1e-12);
    vnear(d.com, [2. / 3., 0., 0.], 1e-12);
    near(d.mass_matrix[0][0], 2.2, 1e-12);
    near(d.gravity_forces[0], 19.62, 1e-12);
    near(d.gravity_compensation[0], -19.62, 1e-12);
    near(d.inertia_about_com[0][0], 0.2, 1e-12);
    near(d.inertia_about_com[1][1], 0.3 + 2. / 3., 1e-12);
    near(d.inertia_about_com[2][2], 0.3 + 2. / 3., 1e-12);
}
#[test]
fn planar_mass_matrix_matches_closed_form_and_gravity_potential_gradient() {
    let m = load(&two_link()).unwrap();
    let q: [f64; 2] = [0.3, -0.7];
    let g = [0., -9.81, 0.];
    let k = kinematics(&m, &q).unwrap();
    let d = k.dynamics(g).unwrap();
    let c = q[1].cos();
    // m1=2,r1=.5,I1=.2; m2=3,r2=.4,I2=.3; L1=1.
    let a = 0.2 + 0.3 + 2. * 0.25 + 3. * (1. + 0.16 + 0.8 * c);
    let b = 0.3 + 3. * (0.16 + 0.4 * c);
    let c = 0.3 + 3. * 0.16;
    near(d.mass_matrix[0][0], a, 1e-12);
    near(d.mass_matrix[0][1], b, 1e-12);
    near(d.mass_matrix[1][0], b, 1e-12);
    near(d.mass_matrix[1][1], c, 1e-12);
    assert!(a > 0. && a * c - b * b > 0.);
    for col in 0..2 {
        let mut qp = q;
        let mut qm = q;
        qp[col] += 1e-6;
        qm[col] -= 1e-6;
        let dp = kinematics(&m, &qp).unwrap().dynamics(g).unwrap();
        let dm = kinematics(&m, &qm).unwrap().dynamics(g).unwrap();
        let vp = -dp.total_mass * dot(g, dp.com);
        let vm = -dm.total_mass * dot(g, dm.com);
        near(d.gravity_forces[col], -(vp - vm) / 2e-6, 1e-8);
    }
    // Independent closed-form kinetic energy for qdot=(0.8,-1.2).
    let qdot = [0.8, -1.2];
    let expected =
        0.5 * (a * qdot[0] * qdot[0] + 2. * b * qdot[0] * qdot[1] + c * qdot[1] * qdot[1]);
    let mut actual = 0.;
    for l in [1, 2] {
        let link = &m.links[l];
        let inertia = link.inertial.as_ref().unwrap();
        let jac = k.point_jacobian(l, inertia.origin.t).unwrap();
        let v = std::array::from_fn(|i| jac.linear[0][i] * qdot[0] + jac.linear[1][i] * qdot[1]);
        let w = std::array::from_fn(|i| jac.angular[0][i] * qdot[0] + jac.angular[1][i] * qdot[1]);
        actual += 0.5 * (inertia.mass * dot(v, v) + dot(w, mat_vec(&inertia.inertia, w)));
    }
    near(actual, expected, 1e-12);
}
#[test]
fn strict_dynamics_rejects_missing_nonphysical_and_overflow_inertia() {
    for body in [
        "<link name='base'/><link name='a'/>".to_string() + &fixed("f", "base", "a"),
        link("base", 0., 0., [1.; 3]),
        link("base", 1., 0., [1., 1., 3.]),
        link("base", 1., 0., [-1., 1., 1.]),
        link("base", 1e308, 1e308, [1.; 3]),
    ] {
        let m = load(&robot(&body)).unwrap();
        assert!(kinematics(&m, &[]).unwrap().dynamics([0.; 3]).is_err());
    }
}
#[test]
fn rotated_tensor_and_prismatic_inertia() {
    let base = link("base", 1., 0., [1.; 3]);
    let slider="<link name='slider'><inertial><origin rpy='0 0 1.5707963267948966'/><mass value='2'/><inertia ixx='1' iyy='2' izz='2'/></inertial></link>";
    let m = load(&robot(&format!(
        "{base}{slider}{}",
        j("slide", "base", "slider", "prismatic", "", "0 0 1", "")
    )))
    .unwrap();
    let d = kinematics(&m, &[0.])
        .unwrap()
        .dynamics([0., 0., -9.81])
        .unwrap();
    near(d.mass_matrix[0][0], 2., 1e-12);
    near(d.gravity_forces[0], -19.62, 1e-12);
    near(d.inertia_about_com[0][0], 3., 1e-12);
    near(d.inertia_about_com[1][1], 2., 1e-12);
}
#[test]
fn invalid_topology_positions_and_unsupported_joint_fail_closed() {
    let model = load(&two_link()).unwrap();
    assert!(kinematics(&model, &[]).is_err());
    assert!(kinematics(&model, &[f64::NAN, 0.]).is_err());
    let k = kinematics(&model, &[0., 0.]).unwrap();
    assert!(k.point_jacobian(9, [0.; 3]).is_err());
    assert!(k.point_jacobian(1, [f64::INFINITY, 0., 0.]).is_err());
    assert!(k.dynamics([f64::INFINITY, 0., 0.]).is_err());
    for body in [
        "<link name='base'/><link name='a'/>".to_string(),
        "<link name='base'/><link name='base'/>".to_string(),
        "<link name='base'/><link name='a'/>".to_string() + &fixed("bad", "base", "missing"),
        "<link name='base'/><link name='a'/>".to_string()
            + &j("bad", "base", "a", "floating", "", "0 0 1", ""),
        "<link name='base'/><link name='a'/>".to_string()
            + &j("bad", "base", "a", "continuous", "", "0 0 0", ""),
        "<link name='base'/><link name='a'/>".to_string()
            + &j(
                "bad",
                "base",
                "a",
                "continuous",
                "",
                "0 0 1",
                "<mimic joint='bad'/>",
            ),
    ] {
        let m = load(&robot(&body)).unwrap();
        let q = vec![0.; uc_core::analysis::independent_joint_indices(&m).len()];
        assert!(kinematics(&m, &q).is_err(), "{body}");
    }
}
#[test]
fn bounded_dof_before_dense_allocation() {
    let mut body = "<link name='base'/>".to_string();
    for i in 0..=MAX_ANALYSIS_DOF {
        let name = format!("a{i}");
        body += &format!("<link name='{name}'/>");
        body += &j(
            &format!("j{i}"),
            "base",
            &name,
            "continuous",
            "",
            "0 0 1",
            "",
        );
    }
    let m = load(&robot(&body)).unwrap();
    assert!(kinematics(&m, &vec![0.; MAX_ANALYSIS_DOF + 1]).is_err());
}

#[test]
fn mjcf_authored_inertia_matches_analytic_pendulum_without_world_mass() {
    let m = load(
        "<mujoco><compiler angle='radian'/><worldbody>
         <body name='arm'><joint name='hinge' type='hinge' axis='0 1 0'/>
         <inertial pos='1 0 0' mass='2' diaginertia='0.1 0.2 0.2'/>
         </body></worldbody></mujoco>",
    )
    .unwrap();
    assert!(m.links[m.link_index("world").unwrap()].inertial.is_none());
    let d = kinematics(&m, &[0.])
        .unwrap()
        .dynamics([0., 0., -9.81])
        .unwrap();
    near(d.total_mass, 2., 1e-12);
    vnear(d.com, [1., 0., 0.], 1e-12);
    near(d.mass_matrix[0][0], 2.2, 1e-12);
    near(d.gravity_forces[0], 19.62, 1e-12);
}
#[test]
fn mjcf_preview_inferred_and_missing_real_inertials_are_rejected() {
    for body in [
        "<body name='a'><geom type='sphere' size='0.1' mass='1'/></body>",
        "<body name='a'/>",
    ] {
        let m = load(&format!("<mujoco><worldbody>{body}</worldbody></mujoco>")).unwrap();
        assert!(kinematics(&m, &[]).unwrap().dynamics([0.; 3]).is_err());
    }
}

#[test]
fn indefinite_subnormal_inertia_is_rejected_before_negative_mass_matrix() {
    let base = link("base", 1., 0., [1.; 3]);
    let arm = "<link name='arm'><inertial><mass value='1'/>
        <inertia ixx='1e-322' iyy='1' izz='1' ixy='1e-160' ixz='0' iyz='0'/>
        </inertial></link>";
    let m = load(&robot(&format!(
        "{base}{arm}{}",
        j("hinge", "base", "arm", "continuous", "", "1 -1e-160 0", "")
    )))
    .unwrap();
    let result = kinematics(&m, &[0.]).unwrap().dynamics([0.; 3]);
    assert!(result.is_err(), "accepted indefinite inertia: {result:?}");
}

#[test]
fn representable_mimic_gain_survives_extreme_chain_order() {
    let m = load(&robot(&format!(
        "<link name='base'/><link name='d'/><link name='a'/><link name='b'/><link name='c'/>{}{}{}{}",
        j("drive", "base", "d", "prismatic", "", "1 0 0", ""),
        j("first", "base", "a", "prismatic", "", "1 0 0", "<mimic joint='drive' multiplier='1e200'/>"),
        j("second", "base", "b", "prismatic", "", "1 0 0", "<mimic joint='first' multiplier='1e-200'/>"),
        j("third", "base", "c", "prismatic", "", "1 0 0", "<mimic joint='second' multiplier='1e-200'/>")
    ))).unwrap();
    let k = kinematics(&m, &[1e-100]).unwrap();
    let c = m.link_index("c").unwrap();
    let a = k.point_jacobian(c, [0.; 3]).unwrap().linear[0][0];
    assert!((a / 1e-200 - 1.).abs() < 1e-12, "derivative={a}");
}

#[test]
fn unrepresentable_nonzero_mimic_gain_fails_closed() {
    let m = load(&robot(&format!(
        "<link name='base'/><link name='d'/><link name='a'/><link name='b'/>{}{}{}",
        j("drive", "base", "d", "prismatic", "", "1 0 0", ""),
        j(
            "first",
            "base",
            "a",
            "prismatic",
            "",
            "1 0 0",
            "<mimic joint='drive' multiplier='1e-200'/>"
        ),
        j(
            "second",
            "base",
            "b",
            "prismatic",
            "",
            "1 0 0",
            "<mimic joint='first' multiplier='1e-200'/>"
        )
    )))
    .unwrap();
    assert!(kinematics(&m, &[1e200]).is_err());
}

#[test]
fn conservative_conditioning_rejects_numerically_singular_mass_matrix() {
    let m = load(&robot(&format!(
        "{}{}{}{}{}",
        link("base", 1., 0., [1.; 3]),
        link("a", 1., 0., [1e-18; 3]),
        link("b", 1., 0., [1.; 3]),
        j("a", "base", "a", "continuous", "", "0 0 1", ""),
        j("b", "a", "b", "continuous", "", "0 0 1", "")
    )))
    .unwrap();
    // True M=[[1+1e-18,1],[1,1]], but f64 represents it as rank one.
    assert!(kinematics(&m, &[0., 0.])
        .unwrap()
        .dynamics([0.; 3])
        .is_err());
}

#[test]
fn scale_conditioning_distinguishes_tiny_isotropic_from_near_singular_tensor() {
    for (tensor, expected) in [([1e-300; 3], true), ([1e-14, 1., 1.], false)] {
        let m = load(&robot(&link("base", 1., 0., tensor))).unwrap();
        assert_eq!(
            kinematics(&m, &[]).unwrap().dynamics([0.; 3]).is_ok(),
            expected
        );
    }
}

#[test]
fn opt_in_coordinate_root_preserves_stage_transform_and_rigid_dynamics() {
    for frame in ["stage_world", "arbitrary_coordinate_frame"] {
        let body = format!(
            "<link name='{frame}'/>{}{}{}{}",
            link("base", 1., 0., [0.1; 3]),
            link("arm", 2., 1., [0.1, 0.2, 0.2]),
            j(
                "stage_mount",
                frame,
                "base",
                "fixed",
                "<origin xyz='3 4 5' rpy='0 0 1.5707963267948966'/>",
                "0 0 1",
                ""
            ),
            j("hinge", "base", "arm", "continuous", "", "0 1 0", "")
        );
        let m = load(&robot(&body)).unwrap();
        let k = kinematics(&m, &[0.]).unwrap();
        let gravity = [0., 0., -9.81];
        assert!(
            k.dynamics(gravity).is_err(),
            "default must not infer massless root from name"
        );
        let d = k
            .dynamics_with_massless_root(gravity, m.link_index(frame).unwrap())
            .unwrap();
        near(d.total_mass, 3., 1e-12);
        vnear(d.com, [3., 4. + 2. / 3., 5.], 1e-12);
        near(d.mass_matrix[0][0], 2.2, 1e-12);
        near(d.gravity_forces[0], 19.62, 1e-12);
        assert!(k
            .dynamics_with_massless_root(gravity, m.link_index("base").unwrap())
            .is_err());
        assert!(k.dynamics_with_massless_root(gravity, 99).is_err());
    }
}
#[test]
fn opt_in_massless_root_rejects_physical_geometry_authored_inertia_and_bad_topology() {
    let child = link("a", 1., 0., [1.; 3]);
    for root in [
        "<link name='frame'><visual><geometry><box size='1 1 1'/></geometry></visual></link>".to_string(),
        "<link name='frame'><collision><geometry><sphere radius='1'/></geometry></collision></link>".to_string(),
        "<link name='frame'><visual><geometry><unknown/></geometry></visual></link>".to_string(),
        "<link name='frame'><collision/></link>".to_string(),
        link("frame",1.,0.,[1.;3]),
    ] {
        let m=load(&robot(&format!("{root}{child}{}",fixed("mount","frame","a")))).unwrap();
        let k=kinematics(&m,&[]).unwrap();
        assert!(k.dynamics_with_massless_root([0.;3],0).is_err());
    }
    let root = "<link name='frame'/>";
    for body in [
        root.to_string(),
        format!(
            "{root}{child}{}",
            j("moving", "frame", "a", "continuous", "", "0 0 1", "")
        ),
        format!(
            "{root}{child}{}{}{}",
            link("b", 1., 0., [1.; 3]),
            fixed("a", "frame", "a"),
            fixed("b", "frame", "b")
        ),
        format!("{root}<link name='a'/>{}", fixed("mount", "frame", "a")),
    ] {
        let m = load(&robot(&body)).unwrap();
        let q = vec![0.; uc_core::analysis::independent_joint_indices(&m).len()];
        assert!(kinematics(&m, &q)
            .unwrap()
            .dynamics_with_massless_root([0.; 3], 0)
            .is_err());
    }
}
