//! Strict analysis of a fixed-base scalar-joint rigid-body tree.
//! Units are SI. No limits, friction, motor/transmission inertia, contacts,
//! Coriolis terms, flexible bodies or floating-base dynamics are modelled.

use crate::kin::{
    add, axis_angle, cross, dot, eig_sym, mat_mul, mat_vec, resolve_mimic, scale, sub, unit_vector,
    Tf, I3, M3, V3,
};
use crate::model::{Format, InertialSource, JKind, Model};
use std::collections::HashMap;
use std::fmt;

/// Conservative work bounds for the dense mass matrix and tree traversal.
pub const MAX_ANALYSIS_LINKS: usize = 1024;
pub const MAX_ANALYSIS_DOF: usize = 128;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AnalysisError(String);

impl fmt::Display for AnalysisError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for AnalysisError {}

type Result<T> = std::result::Result<T, AnalysisError>;

fn error(message: impl Into<String>) -> AnalysisError {
    AnalysisError(message.into())
}
fn finite(v: V3) -> bool {
    v.iter().all(|x| x.is_finite())
}
fn finite_matrix(m: &M3) -> bool {
    m.iter().flatten().all(|x| x.is_finite())
}
fn transpose(r: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]))
}
fn valid_transform(tf: &Tf) -> bool {
    if !finite(tf.t) || !finite_matrix(&tf.r) {
        return false;
    }
    let gram = mat_mul(&transpose(&tf.r), &tf.r);
    let cols = transpose(&tf.r);
    let det = dot(cols[0], cross(cols[1], cols[2]));
    (det - 1.).abs() <= 1e-9
        && (0..3).all(|i| (0..3).all(|j| (gram[i][j] - I3[i][j]).abs() <= 1e-9))
}

/// Independent scalar joints in document order, excluding mimic followers.
/// Call kinematics for full validation.
pub fn independent_joint_indices(m: &Model) -> Vec<usize> {
    m.joints
        .iter()
        .enumerate()
        .filter_map(|(i, j)| (j.kind.is_1dof() && j.mimic.is_none()).then_some(i))
        .collect()
}

/// Geometric Jacobian columns, expressed in world coordinates. Linear
/// columns are derivatives of a link-local point's world position; angular
/// columns map independent generalized rates to world angular velocity.
#[derive(Clone, Debug, PartialEq)]
pub struct Jacobian {
    pub linear: Vec<V3>,
    pub angular: Vec<V3>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Dynamics {
    pub total_mass: f64,
    pub com: V3,
    /// World-oriented inertia tensor about the aggregate centre of mass.
    pub inertia_about_com: M3,
    /// Symmetric joint-space inertia, rows/columns in independent joint order.
    pub mass_matrix: Vec<Vec<f64>>,
    /// Applied generalized gravity force, Jv^T m g (not the compensation).
    pub gravity_forces: Vec<f64>,
    /// Static actuator force needed to cancel gravity, -gravity_forces.
    pub gravity_compensation: Vec<f64>,
}

pub struct Kinematics<'a> {
    model: &'a Model,
    joint_indices: Vec<usize>,
    parent_joint: Vec<Option<usize>>,
    joint_parent: Vec<usize>,
    world_axis: Vec<V3>,
    world_pivot: Vec<V3>,
    influence: Vec<Option<(usize, f64)>>,
    transforms: Vec<Tf>,
}

/// Prepare a validated fixed-base configuration at exactly one value per
/// independent joint, in document order. Mimic offsets and multipliers are
/// applied; joint limits are not clamped. The tree is verified independently
/// of the preview cache, so malformed caller-built Models cannot silently
/// return identity frames.
pub fn kinematics<'a>(m: &'a Model, q: &[f64]) -> Result<Kinematics<'a>> {
    let nl = m.links.len();
    let nj = m.joints.len();
    if nl == 0 || nl > MAX_ANALYSIS_LINKS || nj >= nl {
        return Err(error("analysis requires a bounded, non-empty single tree"));
    }
    let joint_indices = independent_joint_indices(m);
    let dof = joint_indices.len();
    if dof > MAX_ANALYSIS_DOF || q.len() != dof || q.iter().any(|v| !v.is_finite()) {
        return Err(error(
            "wrong or non-finite position vector, or analysis DOF bound exceeded",
        ));
    }
    let mut links = HashMap::new();
    let mut names = HashMap::new();
    for (i, l) in m.links.iter().enumerate() {
        if l.name.is_empty() || links.insert(l.name.as_str(), i).is_some() {
            return Err(error("empty or duplicate link name"));
        }
    }
    for (i, j) in m.joints.iter().enumerate() {
        if j.name.is_empty() || names.insert(j.name.as_str(), i).is_some() {
            return Err(error("empty or duplicate joint name"));
        }
    }
    let mut parent_joint = vec![None; nl];
    let mut children = vec![Vec::new(); nl];
    let mut joint_parent = vec![0; nj];
    let mut joint_child = vec![0; nj];
    let mut local_axes = vec![[0.; 3]; nj];
    for (i, j) in m.joints.iter().enumerate() {
        if !valid_transform(&j.origin) || !finite(j.pivot) {
            return Err(error(format!("invalid joint transform: {}", j.name)));
        }
        if j.kind.is_1dof() {
            local_axes[i] = unit_vector(j.axis)
                .ok_or_else(|| error(format!("invalid joint axis: {}", j.name)))?;
        } else if j.kind != JKind::Fixed || j.mimic.is_some() {
            return Err(error(format!("unsupported joint: {}", j.name)));
        }
        let p = *links
            .get(j.parent.as_str())
            .ok_or_else(|| error("missing parent link"))?;
        let c = *links
            .get(j.child.as_str())
            .ok_or_else(|| error("missing child link"))?;
        if p == c || parent_joint[c].replace(i).is_some() {
            return Err(error("self-loop or multiple parents"));
        }
        joint_parent[i] = p;
        joint_child[i] = c;
        children[p].push(i);
    }
    let roots: Vec<_> = (0..nl).filter(|&l| parent_joint[l].is_none()).collect();
    if roots.len() != 1 || nj + 1 != nl {
        return Err(error("analysis requires one connected tree"));
    }
    let mut columns = vec![None; nj];
    let mut q_full = vec![0.; nj];
    for (column, &i) in joint_indices.iter().enumerate() {
        columns[i] = Some(column);
        q_full[i] = q[column];
    }
    let values = resolve_mimic(m, &q_full)
        .into_iter()
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(|e| error(format!("invalid mimic chain: {e:?}")))?;
    let mut influence = vec![None; nj];
    // Each scalar can depend on exactly one independent coordinate. Compose
    // the derivative directly (not via subtraction of large mimic offsets).
    for (i, j) in m.joints.iter().enumerate() {
        if !j.kind.is_1dof() {
            continue;
        }
        let mut target = i;
        let mut multipliers = Vec::new();
        for _ in 0..=nj {
            if let Some(column) = columns[target] {
                // Compose in independent-to-follower order, matching the
                // evaluation of effective positions. An unrepresentable
                // nonzero derivative is an error, not a zero column.
                let mut gain = 1.;
                for &multiplier in multipliers.iter().rev() {
                    let next: f64 = gain * multiplier;
                    if !next.is_finite() || (next == 0. && gain != 0. && multiplier != 0.) {
                        return Err(error("unrepresentable mimic derivative"));
                    }
                    gain = next;
                }
                influence[i] = Some((column, gain));
                break;
            }
            let (leader, multiplier, _) = m.joints[target]
                .mimic
                .as_ref()
                .ok_or_else(|| error("mimic does not reach independent joint"))?;
            multipliers.push(*multiplier);
            target = *names
                .get(leader.as_str())
                .ok_or_else(|| error("unknown mimic target"))?;
        }
        if influence[i].is_none() {
            return Err(error("cyclic mimic derivative"));
        }
    }
    let mut transforms = vec![Tf::default(); nl];
    let mut world_axis = vec![[0.; 3]; nj];
    let mut world_pivot = vec![[0.; 3]; nj];
    let mut queue = vec![roots[0]];
    let mut reached = vec![false; nl];
    reached[roots[0]] = true;
    let mut at = 0;
    while at < queue.len() {
        let p = queue[at];
        at += 1;
        for &i in &children[p] {
            let c = joint_child[i];
            if reached[c] {
                return Err(error("cycle in link tree"));
            }
            reached[c] = true;
            queue.push(c);
            let j = &m.joints[i];
            let pre = transforms[p].mul(&j.origin);
            world_axis[i] = mat_vec(&pre.r, local_axes[i]);
            world_pivot[i] = pre.apply(j.pivot);
            let motion = match j.kind {
                JKind::Revolute | JKind::Continuous => {
                    let r = axis_angle(local_axes[i], values[i]);
                    Tf::new(r, sub(j.pivot, mat_vec(&r, j.pivot)))
                }
                JKind::Prismatic => Tf::new(I3, scale(local_axes[i], values[i])),
                JKind::Fixed => Tf::default(),
                _ => return Err(error("unsupported joint")),
            };
            transforms[c] = pre.mul(&motion);
            if !valid_transform(&transforms[c]) || !finite(world_axis[i]) || !finite(world_pivot[i])
            {
                return Err(error("non-finite or invalid world transform"));
            }
        }
    }
    if reached.iter().any(|&r| !r) {
        return Err(error("unreachable link or cycle"));
    }
    Ok(Kinematics {
        model: m,
        joint_indices,
        parent_joint,
        joint_parent,
        world_axis,
        world_pivot,
        influence,
        transforms,
    })
}

impl Kinematics<'_> {
    pub fn joint_indices(&self) -> &[usize] {
        &self.joint_indices
    }
    pub fn link_transforms(&self) -> &[Tf] {
        &self.transforms
    }

    pub fn point_jacobian(&self, link: usize, point_local: V3) -> Result<Jacobian> {
        let tf = self
            .transforms
            .get(link)
            .ok_or_else(|| error("unknown link index"))?;
        let point = tf.apply(point_local);
        if !finite(point_local) || !finite(point) {
            return Err(error("non-finite analysis point"));
        }
        let mut j = Jacobian {
            linear: vec![[0.; 3]; self.joint_indices.len()],
            angular: vec![[0.; 3]; self.joint_indices.len()],
        };
        let mut current = link;
        while let Some(i) = self.parent_joint[current] {
            if let Some((col, gain)) = self.influence[i] {
                let axis = self.world_axis[i];
                if self.model.joints[i].kind == JKind::Prismatic {
                    j.linear[col] = add(j.linear[col], scale(axis, gain));
                } else {
                    let arm = sub(point, self.world_pivot[i]);
                    j.linear[col] = add(j.linear[col], scale(cross(axis, arm), gain));
                    j.angular[col] = add(j.angular[col], scale(axis, gain));
                }
            }
            current = self.joint_parent[i];
        }
        if j.linear.iter().chain(&j.angular).any(|&v| !finite(v)) {
            return Err(error("non-finite Jacobian"));
        }
        Ok(j)
    }

    /// Strict rigid-body dynamics using authored inertial tensors only.
    /// The reserved synthetic MJCF world root contributes no mass. Real
    /// bodies with missing or preview-inferred inertials are rejected.
    pub fn dynamics(&self, gravity_world: V3) -> Result<Dynamics> {
        self.dynamics_impl(gravity_world, None)
    }

    /// Explicit opt-in for an authored URDF coordinate-only root, such as
    /// the fixed stage frame of a converted USD asset. The caller asserts
    /// that this link is not a physical body. It must be the actual root,
    /// carry neither inertial nor geometry, and have exactly one direct
    /// fixed-joint child (the real rigid-body root). No other link is exempt.
    pub fn dynamics_with_massless_root(
        &self,
        gravity_world: V3,
        root_index: usize,
    ) -> Result<Dynamics> {
        if self.model.format != Format::Urdf {
            return Err(error("massless root assertion requires a URDF model"));
        }
        let root = self
            .model
            .links
            .get(root_index)
            .ok_or_else(|| error("unknown massless root index"))?;
        if self.parent_joint[root_index].is_some()
            || root.inertial.is_some()
            || root.geometry_declared
            || !root.visuals.is_empty()
            || !root.collisions.is_empty()
        {
            return Err(error("massless root must be an empty coordinate-only root"));
        }
        let mut children = self
            .joint_parent
            .iter()
            .enumerate()
            .filter(|(_, p)| **p == root_index);
        let Some((j, _)) = children.next() else {
            return Err(error("massless root must have exactly one fixed child"));
        };
        if children.next().is_some() || self.model.joints[j].kind != JKind::Fixed {
            return Err(error("massless root must have exactly one fixed child"));
        }
        self.dynamics_impl(gravity_world, Some(root_index))
    }

    fn dynamics_impl(&self, gravity_world: V3, asserted_root: Option<usize>) -> Result<Dynamics> {
        if !finite(gravity_world) {
            return Err(error("non-finite gravity"));
        }
        let n = self.joint_indices.len();
        let mut d = Dynamics {
            total_mass: 0.,
            com: [0.; 3],
            inertia_about_com: [[0.; 3]; 3],
            mass_matrix: vec![vec![0.; n]; n],
            gravity_forces: vec![0.; n],
            gravity_compensation: vec![0.; n],
        };
        let mut bodies = Vec::with_capacity(self.model.links.len());
        for (l, link) in self.model.links.iter().enumerate() {
            if asserted_root == Some(l) {
                continue;
            }
            if self.model.format == Format::Mjcf
                && self.parent_joint[l].is_none()
                && link.name == "world"
            {
                if link.inertial.is_some() {
                    return Err(error("synthetic MJCF world must not carry mass"));
                }
                continue;
            }
            let inertial = link
                .inertial
                .as_ref()
                .ok_or_else(|| error(format!("missing inertial: {}", link.name)))?;
            if inertial.source != InertialSource::Explicit {
                return Err(error(format!("preview-inferred inertial: {}", link.name)));
            }
            if !inertial.mass.is_finite()
                || inertial.mass <= 0.
                || !valid_transform(&inertial.origin)
                || !physical_inertia(&inertial.inertia)
            {
                return Err(error(format!("invalid inertial: {}", link.name)));
            }
            let frame = self.transforms[l].mul(&inertial.origin);
            if !valid_transform(&frame) {
                return Err(error("invalid world inertial frame"));
            }
            let world_inertia =
                mat_mul(&frame.r, &mat_mul(&inertial.inertia, &transpose(&frame.r)));
            if !finite_matrix(&world_inertia) {
                return Err(error("non-finite world inertia"));
            }
            let mass = inertial.mass;
            let jac = self.point_jacobian(l, inertial.origin.t)?;
            d.total_mass += mass;
            d.com = add(d.com, scale(frame.t, mass));
            for i in 0..n {
                d.gravity_forces[i] += mass * dot(jac.linear[i], gravity_world);
                for j in 0..=i {
                    let v = mass * dot(jac.linear[i], jac.linear[j])
                        + dot(jac.angular[i], mat_vec(&world_inertia, jac.angular[j]));
                    d.mass_matrix[i][j] += v;
                }
            }
            bodies.push((mass, frame.t, world_inertia));
        }
        if !d.total_mass.is_finite() || d.total_mass <= 0. {
            return Err(error("non-finite or missing total mass"));
        }
        d.com = scale(d.com, 1. / d.total_mass);
        for (mass, point, inertia) in bodies {
            let r = sub(point, d.com);
            let rr = dot(r, r);
            for i in 0..3 {
                for j in 0..3 {
                    let parallel = mass * ((if i == j { rr } else { 0. }) - r[i] * r[j]);
                    d.inertia_about_com[i][j] += inertia[i][j] + parallel;
                }
            }
        }
        for i in 0..n {
            for j in 0..i {
                d.mass_matrix[j][i] = d.mass_matrix[i][j];
            }
            d.gravity_compensation[i] = -d.gravity_forces[i];
        }
        if !finite(d.com)
            || !finite_matrix(&d.inertia_about_com)
            || d.mass_matrix.iter().flatten().any(|x| !x.is_finite())
            || d.gravity_forces.iter().any(|x| !x.is_finite())
        {
            return Err(error("non-finite rigid-body dynamics"));
        }
        if !physical_inertia(&d.inertia_about_com) || !mass_matrix_spd(&d.mass_matrix) {
            return Err(error(
                "ill-conditioned or non-positive aggregate inertia/mass matrix",
            ));
        }
        Ok(d)
    }
}

/// Relative Cholesky pivot threshold for matrices normalized to unit scale.
/// A near-singular numerical result is rejected rather than used as valid.
const MIN_SCALED_PIVOT: f64 = 1e-12;

fn well_conditioned_spd(n: usize, entry: impl Fn(usize, usize) -> f64) -> bool {
    let mut lower = vec![vec![0.; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut v = entry(i, j);
            for k in 0..j {
                v -= lower[i][k] * lower[j][k];
            }
            if !v.is_finite() {
                return false;
            }
            if i == j {
                if v <= MIN_SCALED_PIVOT {
                    return false;
                }
                lower[i][j] = v.sqrt();
            } else {
                lower[i][j] = v / lower[j][j];
            }
        }
    }
    true
}

fn mass_matrix_spd(matrix: &[Vec<f64>]) -> bool {
    // Diagonal congruence normalization is dimensionless even when joint
    // coordinates mix radians and metres. Check positive finite diagonals
    // before dividing; a representational zero is not an inertial mode.
    let n = matrix.len();
    let scales: Vec<f64> = (0..n).map(|i| matrix[i][i].sqrt()).collect();
    scales.iter().all(|s| s.is_finite() && *s > 0.)
        && well_conditioned_spd(n, |i, j| matrix[i][j] / scales[i] / scales[j])
}

/// Scale before eigenanalysis. In addition to symmetry and positive
/// definiteness, principal moments of a physical rigid body obey the
/// triangle inequalities. Reject unresolved/degenerate inertial tensors.
fn physical_inertia(inertia: &M3) -> bool {
    if !finite_matrix(inertia) {
        return false;
    }
    let norm = inertia.iter().flatten().map(|v| v.abs()).fold(0., f64::max);
    if norm == 0. {
        return false;
    }
    let scaled: M3 = std::array::from_fn(|i| std::array::from_fn(|j| inertia[i][j] / norm));
    if (0..3).any(|i| (0..3).any(|j| (scaled[i][j] - scaled[j][i]).abs() > 1e-12)) {
        return false;
    }
    // Eigenvalue shortcuts alone can miss an indefinite tensor when
    // off-diagonal squares underflow. A scaled Cholesky gate independently
    // certifies positive pivots before the principal-moment test.
    if !well_conditioned_spd(3, |i, j| scaled[i][j]) {
        return false;
    }
    let e = eig_sym(&scaled);
    finite(e) && e[0] > 0. && e[0] + e[1] >= e[2] - 1e-10
}
