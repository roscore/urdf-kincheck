use uc_core::{
    kin::{fk, quat},
    load,
};

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-12, "{a} != {b}");
}
fn tip(kind: &str, axis: &str, q: f64) -> uc_core::kin::Tf {
    let xml = format!("<robot name='scale_fixture'><link name='root'/><link name='tip'/><joint name='j' type='{kind}'><parent link='root'/><child link='tip'/><axis xyz='{axis}'/><limit lower='-10' upper='10' effort='1' velocity='1'/></joint></robot>");
    let m = load(&xml).unwrap();
    fk(&m, &[q])[m.link_index("tip").unwrap()]
}
fn same_rotation(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) {
    for i in 0..3 {
        for j in 0..3 {
            close(a[i][j], b[i][j]);
            let gram = (0..3).map(|k| a[k][i] * a[k][j]).sum::<f64>();
            close(gram, if i == j { 1.0 } else { 0.0 });
        }
    }
}
#[test]
fn huge_revolute_axis_preserves_rotation_and_orthogonality() {
    let q = std::f64::consts::FRAC_PI_2;
    let want = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    same_rotation(tip("continuous", "0 0 1e308", q).r, want);
}
#[test]
fn huge_prismatic_axis_preserves_distance() {
    let t = tip("prismatic", "1e308 1e308 0", 2.0).t;
    close(t[0], 2.0_f64.sqrt());
    close(t[1], 2.0_f64.sqrt());
    close(t[2], 0.0);
}
#[test]
fn huge_quaternion_preserves_rotation() {
    let want = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    same_rotation(quat([1e308, 0.0, 0.0, 1e308]), want);
}
#[test]
fn normal_and_tiny_axis_behaviour_is_unchanged() {
    let q = std::f64::consts::FRAC_PI_2;
    same_rotation(
        tip("continuous", "0 0 1", q).r,
        [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
    );
    same_rotation(
        tip("continuous", "0 0 1e-20", q).r,
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    );
}

#[test]
fn scale_invariance_holds_across_finite_magnitudes() {
    let angle = 0.71;
    let reference = tip("continuous", "1 -2 3", angle).r;
    for k in [1e-9_f64, 1.0, 1e100, 1e200, 1e307] {
        let axis = format!("{} {} {}", k, -2.0 * k, 3.0 * k);
        same_rotation(tip("continuous", &axis, angle).r, reference);
    }
    let reference_quat = quat([1.0, -2.0, 3.0, -4.0]);
    for k in [1e-9_f64, 1.0, 1e100, 1e200, 1e307, -1e307] {
        same_rotation(quat([k, -2.0 * k, 3.0 * k, -4.0 * k]), reference_quat);
    }
}
#[test]
fn norm_cutoff_and_parser_nonfinite_rejection_are_preserved() {
    let ident = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    same_rotation(quat([0.0; 4]), ident);
    same_rotation(quat([1e-30, 0.0, 1e-30, 0.0]), ident);
    let invalid="<robot name='bad'><link name='a'/><link name='b'/><joint name='j' type='continuous'><parent link='a'/><child link='b'/><axis xyz='0 0 NaN'/></joint></robot>";
    assert!(load(invalid).is_err());
}

#[test]
fn huge_direction_preserves_preview_basis() {
    let ordinary = uc_core::kin::z_to([1.0, 1.0, 0.0]);
    let huge = uc_core::kin::z_to([1.7e308, 1.7e308, 0.0]);
    same_rotation(huge, ordinary);
    let mixed = uc_core::kin::z_to([1.7e308, -1.7e308, 1.7e308]);
    same_rotation(mixed, uc_core::kin::z_to([1.0, -1.0, 1.0]));
}
