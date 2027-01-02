//! f64 rigid transforms, rotations (URDF rpy, quaternions, axis-angle), FK over the link tree.
use crate::model::{JKind, Model};

pub type V3 = [f64; 3];
/// Row-major 3×3.
pub type M3 = [[f64; 3]; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len(a: V3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
pub fn mat_mul(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
pub fn mat_vec(a: &M3, v: V3) -> V3 {
    std::array::from_fn(|i| dot(a[i], v))
}
pub fn col(a: &M3, j: usize) -> V3 {
    [a[0][j], a[1][j], a[2][j]]
}
pub const I3: M3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

fn rx(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[1., 0., 0.], [0., c, -s], [0., s, c]]
}
fn ry(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, 0., s], [0., 1., 0.], [-s, 0., c]]
}
fn rz(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]
}
/// URDF rpy: fixed-axis roll about X, then pitch about Y, then yaw about Z, so Rz·Ry·Rx.
pub fn rpy(r: V3) -> M3 {
    mat_mul(&rz(r[2]), &mat_mul(&ry(r[1]), &rx(r[0])))
}
/// MJCF default euler "xyz" (intrinsic, rotating axes), so Rx·Ry·Rz.
pub fn euler_xyz(e: V3) -> M3 {
    mat_mul(&rx(e[0]), &mat_mul(&ry(e[1]), &rz(e[2])))
}
fn normalized<const N: usize>(v: [f64; N]) -> Option<[f64; N]> {
    if v.iter().any(|x| !x.is_finite()) {
        return None;
    }
    let max = v.iter().map(|x| x.abs()).fold(0.0_f64, f64::max);
    if max == 0.0 {
        return None;
    }
    // Scale before squaring: the original norm may overflow even when
    // the unit vector is entirely representable.
    let scaled = v.map(|x| x / max);
    let n = scaled.iter().map(|x| x * x).sum::<f64>().sqrt();
    if max < 1e-12 / n {
        return None;
    }
    Some(scaled.map(|x| x / n))
}

/// Quaternion (w, x, y, z), normalised; a degenerate input previews identity.
pub fn quat(q: [f64; 4]) -> M3 {
    try_quat(q).unwrap_or(I3)
}

/// Strict quaternion conversion; rejects non-finite or degenerate input.
pub fn try_quat(q: [f64; 4]) -> Option<M3> {
    let [w, x, y, z] = normalized(q)?;
    Some([
        [1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)],
        [2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)],
        [2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)],
    ])
}
/// Rotation by angle a about unit axis k (Rodrigues).
pub fn axis_angle(k: V3, a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    let t = 1. - c;
    let [x, y, z] = k;
    [
        [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
        [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
        [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
    ]
}
/// Unit direction for finite vectors with norm at least 1e-12.
pub fn unit_vector(v: V3) -> Option<V3> {
    normalized(v)
}

/// Rotation whose z axis points along d (any twist).
pub fn z_to(d: V3) -> M3 {
    let Some(z) = unit_vector(d) else {
        return I3;
    };
    let h = if z[0].abs() < 0.9 { [1., 0., 0.] } else { [0., 1., 0.] };
    let y = cross(z, h);
    let y = scale(y, 1. / len(y));
    let x = cross(y, z);
    [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
}

/// Rigid transform: p_world = r · p + t.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tf {
    pub r: M3,
    pub t: V3,
}

impl Default for Tf {
    fn default() -> Self {
        Tf { r: I3, t: [0.; 3] }
    }
}

impl Tf {
    pub fn new(r: M3, t: V3) -> Self {
        Tf { r, t }
    }
    pub fn mul(&self, o: &Tf) -> Tf {
        Tf { r: mat_mul(&self.r, &o.r), t: add(mat_vec(&self.r, o.t), self.t) }
    }
    pub fn apply(&self, p: V3) -> V3 {
        add(mat_vec(&self.r, p), self.t)
    }
}

/// Eigenvalues of a symmetric 3×3 (ascending), closed form.
pub fn eig_sym(m: &M3) -> V3 {
    let p1 = m[0][1].powi(2) + m[0][2].powi(2) + m[1][2].powi(2);
    let q = (m[0][0] + m[1][1] + m[2][2]) / 3.;
    if p1 < 1e-300 {
        let mut d = [m[0][0], m[1][1], m[2][2]];
        d.sort_by(|a, b| a.total_cmp(b));
        return d;
    }
    let p2 = (m[0][0] - q).powi(2) + (m[1][1] - q).powi(2) + (m[2][2] - q).powi(2) + 2. * p1;
    let p = (p2 / 6.).sqrt();
    let b: M3 = std::array::from_fn(|i| std::array::from_fn(|j| (m[i][j] - if i == j { q } else { 0. }) / p));
    let det = b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
        + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
    let phi = (det / 2.).clamp(-1., 1.).acos() / 3.;
    let e1 = q + 2. * p * phi.cos();
    let e3 = q + 2. * p * (phi + 2. * std::f64::consts::PI / 3.).cos();
    [e3, 3. * q - e1 - e3, e1]
}

/// Why a joint's scalar mimic dependency cannot be resolved.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MimicIssue {
    MissingTarget,
    AmbiguousTarget,
    NonScalarJoint,
    Cycle,
    NonFinite,
}

/// Resolve every scalar mimic dependency in declaration-independent order.
///
/// The URDF relationship is q_follower = multiplier * q_leader + offset.
/// A leader can itself follow another joint. Walk the dependency graph
/// iteratively (no recursive stack), cache each result, and propagate failures
/// to all joints depending on an invalid chain.
pub fn resolve_mimic(m: &Model, q: &[f64]) -> Vec<Result<f64, MimicIssue>> {
    use MimicIssue::*;
    use std::collections::HashMap;

    // A duplicate name is ambiguous, not a valid reference to the first entry.
    let mut names = HashMap::with_capacity(m.joints.len());
    for (i, j) in m.joints.iter().enumerate() {
        names.entry(j.name.as_str()).and_modify(|v| *v = None).or_insert(Some(i));
    }
    type MimicTarget = Result<Option<(usize, f64, f64)>, MimicIssue>;
    let targets: Vec<MimicTarget> = m.joints.iter().map(|j| {
        let Some((name, multiplier, offset)) = &j.mimic else { return Ok(None) };
        if !j.kind.is_1dof() {
            return Err(NonScalarJoint);
        }
        match names.get(name.as_str()) {
            None => Err(MissingTarget),
            Some(None) => Err(AmbiguousTarget),
            Some(Some(k)) if !m.joints[*k].kind.is_1dof() => Err(NonScalarJoint),
            Some(Some(k)) => Ok(Some((*k, *multiplier, *offset))),
        }
    }).collect();

    let n = m.joints.len();
    let mut resolved = vec![None; n];
    let mut visiting = vec![false; n];
    for start in 0..n {
        if resolved[start].is_some() {
            continue;
        }
        let mut path = Vec::new();
        let mut current = start;
        let mut result = loop {
            if let Some(r) = resolved[current] {
                break r;
            }
            if visiting[current] {
                break Err(Cycle);
            }
            match targets[current] {
                Ok(Some((k, multiplier, offset))) => {
                    visiting[current] = true;
                    path.push((current, multiplier, offset));
                    current = k;
                }
                Ok(None) => {
                    let v = q.get(current).copied().unwrap_or(0.);
                    let r = if v.is_finite() { Ok(v) } else { Err(NonFinite) };
                    resolved[current] = Some(r);
                    break r;
                }
                Err(e) => {
                    resolved[current] = Some(Err(e));
                    break Err(e);
                }
            }
        };
        // Unwind in reverse: the leader's effective position is now available.
        for (i, multiplier, offset) in path.into_iter().rev() {
            result = result.and_then(|v| {
                let value = multiplier * v + offset;
                if value.is_finite() { Ok(value) } else { Err(NonFinite) }
            });
            resolved[i] = Some(result);
            visiting[i] = false;
        }
    }
    resolved.into_iter().map(|v| v.unwrap_or(Err(Cycle))).collect()
}

/// Effective joint values after mimic (q indexed by joint).
///
/// Invalid dependencies use zero joint motion only as a preview fallback;
/// the checker exposes the associated model errors. They are not valid poses.
pub fn effective(m: &Model, q: &[f64]) -> Vec<f64> {
    resolve_mimic(m, q).into_iter().map(|v| v.unwrap_or(0.)).collect()
}

/// World transform of every link frame (unreachable links stay at identity).
pub fn fk(m: &Model, q: &[f64]) -> Vec<Tf> {
    let q = effective(m, q);
    let mut out = vec![Tf::default(); m.links.len()];
    for &j in &m.tree.order {
        let jt = &m.joints[j];
        let (Some(p), Some(c)) = (m.link_index(&jt.parent), m.link_index(&jt.child)) else { continue };
        let motion = if let Some(k) = normalized(jt.axis) {
            match jt.kind {
                // Rotate about the pivot point: T(p) · R · T(-p).
                JKind::Revolute | JKind::Continuous => {
                    let r = axis_angle(k, q[j]);
                    Tf::new(r, sub(jt.pivot, mat_vec(&r, jt.pivot)))
                }
                JKind::Prismatic => Tf::new(I3, scale(k, q[j])),
                _ => Tf::default(),
            }
        } else {
            Tf::default()
        };
        out[c] = out[p].mul(&jt.origin).mul(&motion);
    }
    out
}
