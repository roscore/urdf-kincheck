//! Internal robot model shared by the URDF and MJCF loaders, plus both loaders.
use crate::kin::{self, len, scale, sub, Tf, M3, V3, I3};
use crate::xml::{self, ErrKind, Error, Node};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JKind {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    Ball,
}

impl JKind {
    /// Joints the user can pose with one slider.
    pub fn is_1dof(self) -> bool {
        matches!(self, JKind::Revolute | JKind::Continuous | JKind::Prismatic)
    }
    pub fn name(self) -> &'static str {
        ["revolute", "continuous", "prismatic", "fixed", "floating", "planar", "ball"][self as usize]
    }
}

/// Primitive shapes in their own frame. Cylinders and capsules run along z.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// Full edge lengths.
    Box(V3),
    Cylinder { r: f64, len: f64 },
    Sphere(f64),
    /// Straight part length (without the end caps).
    Capsule { r: f64, len: f64 },
    Mesh(String),
}

impl Shape {
    /// Half extents of the shape's own bounding box (mesh: small proxy cube).
    pub fn half(&self) -> V3 {
        match *self {
            Shape::Box(s) => scale(s, 0.5),
            Shape::Cylinder { r, len } => [r, r, len / 2.],
            Shape::Sphere(r) => [r; 3],
            Shape::Capsule { r, len } => [r, r, len / 2. + r],
            Shape::Mesh(_) => [0.025; 3],
        }
    }
    pub fn volume(&self) -> f64 {
        use std::f64::consts::PI;
        match *self {
            Shape::Box(s) => s[0] * s[1] * s[2],
            Shape::Cylinder { r, len } => PI * r * r * len,
            Shape::Sphere(r) => 4. / 3. * PI * r * r * r,
            Shape::Capsule { r, len } => PI * r * r * (len + 4. / 3. * r),
            Shape::Mesh(_) => 0.,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Geom {
    pub origin: Tf,
    pub shape: Shape,
    pub rgba: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InertialSource {
    Explicit,
    /// Preview-only approximation; not suitable for strict dynamics.
    Inferred,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Inertial {
    pub source: InertialSource,
    pub origin: Tf,
    pub mass: f64,
    /// Inertia tensor about the COM, in the inertial frame.
    pub inertia: M3,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Link {
    pub name: String,
    pub inertial: Option<Inertial>,
    /// Authored visual/collision (URDF) or geom (MJCF) declaration, even
    /// if its shape is not represented by the preview.
    pub geometry_declared: bool,
    pub visuals: Vec<Geom>,
    pub collisions: Vec<Geom>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limit {
    pub lower: f64,
    pub upper: f64,
    pub effort: f64,
    pub velocity: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub name: String,
    pub kind: JKind,
    pub parent: String,
    pub child: String,
    pub origin: Tf,
    pub axis: V3,
    /// Point (child frame) the rotation is about; MJCF joint pos, zero for URDF.
    pub pivot: V3,
    pub limit: Option<Limit>,
    /// (leader joint, multiplier, offset)
    pub mimic: Option<(String, f64, f64)>,
}

/// Link tree derived from the joints. Garbage-tolerant: duplicates, cycles and dangling
/// references are recorded, never followed.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tree {
    /// Joints in parent-before-child order (only those reachable from a root).
    pub order: Vec<usize>,
    /// First joint whose child is this link.
    pub parent_joint: Vec<Option<usize>>,
    /// Links without a parent joint, biggest subtree first.
    pub roots: Vec<usize>,
    /// Links reachable from some root.
    pub reached: Vec<bool>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    Urdf,
    Mjcf,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Model {
    pub name: String,
    pub format: Format,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub tree: Tree,
}

impl Model {
    pub fn link_index(&self, n: &str) -> Option<usize> {
        self.links.iter().position(|l| l.name == n)
    }
    /// Joint driving this link (only when the link is reached from a root).
    pub fn parent_joint(&self, l: usize) -> Option<&Joint> {
        self.tree.parent_joint.get(l).copied().flatten().map(|j| &self.joints[j])
    }
    /// True when the link moves relative to its parent (non-fixed parent joint).
    pub fn moving(&self, l: usize) -> bool {
        self.parent_joint(l).is_some_and(|j| j.kind != JKind::Fixed)
    }
    /// Parent link index of a link.
    pub fn parent_link(&self, l: usize) -> Option<usize> {
        self.parent_joint(l).and_then(|j| self.link_index(&j.parent))
    }
    pub fn dof(&self) -> usize {
        self.joints
            .iter()
            .map(|j| match j.kind {
                JKind::Fixed => 0,
                JKind::Floating => 6,
                JKind::Planar | JKind::Ball => 3,
                _ if j.mimic.is_some() => 0,
                _ => 1,
            })
            .sum()
    }

    pub fn build_tree(&mut self) {
        let n = self.links.len();
        let mut parent_joint = vec![None; n];
        let mut children: Vec<Vec<usize>> = vec![vec![]; n];
        for (j, jt) in self.joints.iter().enumerate() {
            let (Some(p), Some(c)) = (self.link_index(&jt.parent), self.link_index(&jt.child)) else { continue };
            if parent_joint[c].is_none() {
                parent_joint[c] = Some(j);
                children[p].push(j);
            }
        }
        let mut reached = vec![false; n];
        let mut roots_sized = vec![];
        let mut order = vec![];
        for r in (0..n).filter(|&l| parent_joint[l].is_none()) {
            let start = order.len();
            let mut queue = vec![r];
            reached[r] = true;
            let mut k = 0;
            while k < queue.len() {
                let l = queue[k];
                k += 1;
                for &j in &children[l] {
                    let c = self.link_index(&self.joints[j].child).unwrap_or(0);
                    if !reached[c] && parent_joint[c] == Some(j) {
                        reached[c] = true;
                        order.push(j);
                        queue.push(c);
                    }
                }
            }
            roots_sized.push((r, order.len() - start));
        }
        // Stable: equal sizes keep document order, so the first root stays first.
        roots_sized.sort_by_key(|a| std::cmp::Reverse(a.1));
        for l in 0..n {
            if !reached[l] {
                parent_joint[l] = None;
            }
        }
        self.tree = Tree { order, parent_joint, roots: roots_sized.into_iter().map(|r| r.0).collect(), reached };
    }
}

// ---------- attribute helpers ----------

fn err(n: &Node, kind: ErrKind) -> Error {
    Error::new(n.line, n.col, kind)
}

fn nums(n: &Node, k: &str) -> Result<Option<Vec<f64>>, Error> {
    let Some(v) = n.attr(k) else { return Ok(None) };
    let bad = || err(n, ErrKind::Number { attr: k.into(), value: v.chars().take(40).collect() });
    v.split_whitespace().map(|t| t.parse::<f64>().ok().filter(|x| x.is_finite()).ok_or_else(bad)).collect::<Result<Vec<_>, _>>().map(Some)
}

fn vec_n<const N: usize>(n: &Node, k: &str, def: [f64; N]) -> Result<[f64; N], Error> {
    match nums(n, k)? {
        None => Ok(def),
        Some(v) if v.len() == N => Ok(std::array::from_fn(|i| v[i])),
        Some(_) => Err(err(n, ErrKind::Number { attr: k.into(), value: n.attr(k).unwrap_or("").chars().take(40).collect() })),
    }
}

fn num(n: &Node, k: &str, def: f64) -> Result<f64, Error> {
    Ok(vec_n::<1>(n, k, [def])?[0])
}

fn req<'a>(n: &'a Node, k: &str) -> Result<&'a str, Error> {
    n.attr(k).ok_or_else(|| err(n, ErrKind::Missing { tag: n.name.clone(), attr: k.into() }))
}

fn has_xacro(n: &Node) -> bool {
    n.name.starts_with("xacro:")
        || n.attrs.iter().any(|(_, v)| v.contains("\x24{"))
        || n.children.iter().any(has_xacro)
}

/// Parse URDF or MJCF text into a model (tree built).
pub fn load(src: &str) -> Result<Model, Error> {
    let root = xml::parse(src)?;
    if has_xacro(&root) {
        return Err(Error::new(root.line, root.col, ErrKind::Xacro));
    }
    let mut m = match root.name.as_str() {
        "robot" => urdf(&root)?,
        "mujoco" => mjcf(&root)?,
        other => return Err(err(&root, ErrKind::UnknownRoot(other.into()))),
    };
    m.build_tree();
    Ok(m)
}

// ---------- URDF ----------

fn urdf_quaternion_allowed(root: &Node) -> Result<bool, Error> {
    if root.attrs.iter().filter(|(k, _)| k == "version").count() > 1 {
        return Err(err(root, ErrKind::UrdfVersion("duplicate version".into())));
    }
    match root.attr("version") {
        None | Some("1.0") => Ok(false),
        Some("1.1" | "1.2") => Ok(true),
        Some(v) => Err(err(
            root,
            ErrKind::UrdfVersion(v.chars().take(40).collect()),
        )),
    }
}

fn urdf_origin(parent: &Node, quaternion_allowed: bool) -> Result<Tf, Error> {
    let mut origins = parent.all("origin");
    let Some(o) = origins.next() else {
        return Ok(Tf::default());
    };
    let bad = |why| err(o, ErrKind::UrdfOrigin(why));
    if origins.next().is_some() {
        return Err(bad("multiple origin elements"));
    }
    for k in ["rpy", "quat_xyzw", "xyz"] {
        if o.attrs.iter().filter(|(name, _)| name == k).count() > 1 {
            return Err(bad("duplicate origin attribute"));
        }
    }

    let r = if o.attr("quat_xyzw").is_some() {
        if !quaternion_allowed {
            return Err(bad("quat_xyzw requires URDF version 1.1 or 1.2"));
        }
        if o.attr("rpy").is_some() {
            return Err(bad("rpy and quat_xyzw are mutually exclusive"));
        }
        // URDF uses xyzw; the internal conversion and MJCF use wxyz.
        let [x, y, z, w] = vec_n(o, "quat_xyzw", [0.; 4])?;
        kin::try_quat([w, x, y, z]).ok_or_else(|| bad("degenerate quat_xyzw"))?
    } else {
        kin::rpy(vec_n(o, "rpy", [0.; 3])?)
    };
    Ok(Tf::new(r, vec_n(o, "xyz", [0.; 3])?))
}

fn rgba_of(mat: Option<&Node>, named: &[(String, [f64; 4])]) -> Result<[f64; 4], Error> {
    let def = [0.7, 0.72, 0.76, 1.];
    let Some(mat) = mat else { return Ok(def) };
    if let Some(c) = mat.child("color") {
        return vec_n(c, "rgba", def);
    }
    Ok(mat.attr("name").and_then(|nm| named.iter().find(|(k, _)| k == nm)).map_or(def, |(_, c)| *c))
}

fn urdf_geoms(
    link: &Node,
    tag: &str,
    named: &[(String, [f64; 4])],
    quaternion_allowed: bool,
) -> Result<Vec<Geom>, Error> {
    let mut out = vec![];
    for v in link.all(tag) {
        let origin = urdf_origin(v, quaternion_allowed)?;
        let Some(g) = v.child("geometry") else { continue };
        let Some(s) = g.children.first() else { continue };
        let shape = match s.name.as_str() {
            "box" => Shape::Box(vec_n(s, "size", [0.; 3])?),
            "cylinder" => Shape::Cylinder { r: num(s, "radius", 0.)?, len: num(s, "length", 0.)? },
            "sphere" => Shape::Sphere(num(s, "radius", 0.)?),
            "capsule" => Shape::Capsule { r: num(s, "radius", 0.)?, len: num(s, "length", 0.)? },
            "mesh" => Shape::Mesh(s.attr("filename").unwrap_or("?").into()),
            _ => continue,
        };
        out.push(Geom {
            origin,
            shape,
            rgba: rgba_of(v.child("material"), named)?,
        });
    }
    Ok(out)
}

fn urdf(root: &Node) -> Result<Model, Error> {
    let quaternion_allowed = urdf_quaternion_allowed(root)?;
    let mut named = vec![];
    for mat in root.all("material") {
        if let (Some(nm), Some(c)) = (mat.attr("name"), mat.child("color")) {
            named.push((nm.to_string(), vec_n(c, "rgba", [0.7, 0.7, 0.7, 1.])?));
        }
    }
    let mut links = vec![];
    for l in root.all("link") {
        if l.all("inertial").count() > 1 {
            return Err(err(l, ErrKind::Syntax("multiple inertial elements")));
        }
        let inertial = match l.child("inertial") {
            None => None,
            Some(i) => {
                if i.all("mass").count() != 1 || i.all("inertia").count() != 1 {
                    return Err(err(i, ErrKind::Syntax("inertial requires exactly one mass and inertia")));
                }
                let mass = i.child("mass").map_or(Ok(0.), |m| num(m, "value", 0.))?;
                let t = match i.child("inertia") {
                    None => [[0.; 3]; 3],
                    Some(t) => {
                        let g = |k| num(t, k, 0.);
                        let (xx, xy, xz, yy, yz, zz) = (g("ixx")?, g("ixy")?, g("ixz")?, g("iyy")?, g("iyz")?, g("izz")?);
                        [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
                    }
                };
                Some(Inertial {
                    source: InertialSource::Explicit,
                    origin: urdf_origin(i, quaternion_allowed)?,
                    mass,
                    inertia: t,
                })
            }
        };
        links.push(Link {
            name: req(l, "name")?.into(),
            inertial,
            geometry_declared: l.child("visual").is_some() || l.child("collision").is_some(),
            visuals: urdf_geoms(l, "visual", &named, quaternion_allowed)?,
            collisions: urdf_geoms(l, "collision", &named, quaternion_allowed)?,
        });
    }
    let mut joints = vec![];
    for j in root.all("joint") {
        let kind = match req(j, "type")? {
            "revolute" => JKind::Revolute,
            "continuous" => JKind::Continuous,
            "prismatic" => JKind::Prismatic,
            "fixed" => JKind::Fixed,
            "floating" => JKind::Floating,
            "planar" => JKind::Planar,
            other => return Err(err(j, ErrKind::Number { attr: "type".into(), value: other.chars().take(40).collect() })),
        };
        let link_of = |t: &str| -> Result<String, Error> {
            let n = j.child(t).ok_or_else(|| err(j, ErrKind::Missing { tag: "joint".into(), attr: t.into() }))?;
            Ok(req(n, "link")?.into())
        };
        let limit = match j.child("limit") {
            None => None,
            Some(l) => Some(Limit { lower: num(l, "lower", 0.)?, upper: num(l, "upper", 0.)?, effort: num(l, "effort", 0.)?, velocity: num(l, "velocity", 0.)? }),
        };
        let mimic = match j.child("mimic") {
            None => None,
            Some(mm) => Some((req(mm, "joint")?.to_string(), num(mm, "multiplier", 1.)?, num(mm, "offset", 0.)?)),
        };
        joints.push(Joint {
            name: req(j, "name")?.into(),
            kind,
            parent: link_of("parent")?,
            child: link_of("child")?,
            origin: urdf_origin(j, quaternion_allowed)?,
            axis: j.child("axis").map_or(Ok([1., 0., 0.]), |a| vec_n(a, "xyz", [1., 0., 0.]))?,
            pivot: [0.; 3],
            limit,
            mimic,
        });
    }
    Ok(Model { name: root.attr("name").unwrap_or("robot").into(), format: Format::Urdf, links, joints, tree: Tree::default() })
}

// ---------- MJCF subset ----------

const MJ_ORIENTATIONS: [&str; 5] = ["quat", "euler", "axisangle", "xyaxes", "zaxis"];
fn mj_error(n: &Node, message: &'static str) -> Error {
    err(n, ErrKind::Mjcf(message))
}
fn mj_orientation_count(n: &Node) -> usize {
    n.attrs.iter().filter(|(k, _)| MJ_ORIENTATIONS.contains(&k.as_str())).count()
}
struct Mj {
    deg: bool,
    eulerseq: [u8; 3],
    autolimits: bool,
    m: Model,
}

impl Mj {
    fn ang(&self, a: f64) -> f64 {
        if self.deg { a.to_radians() } else { a }
    }
    fn frame(&self, n: &Node) -> Result<Tf, Error> {
        let t = vec_n(n, "pos", [0.; 3])?;
        if mj_orientation_count(n) > 1 {
            return Err(mj_error(n, "multiple orientation attributes"));
        }
        let direction = |v| kin::unit_vector(v).ok_or_else(|| mj_error(n, "zero orientation axis"));
        let r = if n.attr("quat").is_some() {
            kin::try_quat(vec_n(n, "quat", [1., 0., 0., 0.])?)
                .ok_or_else(|| mj_error(n, "zero quaternion"))?
        } else if n.attr("euler").is_some() {
            let mut r = I3;
            for (axis, angle) in self.eulerseq.into_iter().zip(vec_n(n, "euler", [0.; 3])?) {
                let mut unit = [0.; 3];
                unit[usize::from(axis.to_ascii_lowercase() - b'x')] = 1.;
                let rotation = kin::axis_angle(unit, self.ang(angle));
                r = if axis.is_ascii_lowercase() {
                    kin::mat_mul(&r, &rotation)
                } else {
                    kin::mat_mul(&rotation, &r)
                };
            }
            r
        } else if n.attr("axisangle").is_some() {
            let [x, y, z, angle] = vec_n(n, "axisangle", [0.; 4])?;
            kin::axis_angle(direction([x, y, z])?, self.ang(angle))
        } else if n.attr("xyaxes").is_some() {
            let [x1, x2, x3, y1, y2, y3] = vec_n(n, "xyaxes", [0.; 6])?;
            let x = direction([x1, x2, x3])?;
            let y0 = direction([y1, y2, y3])?;
            let z = direction(kin::cross(x, y0))?;
            let y = kin::cross(z, x);
            std::array::from_fn(|i| [x[i], y[i], z[i]])
        } else if n.attr("zaxis").is_some() {
            let z = direction(vec_n(n, "zaxis", [0.; 3])?)?;
            let cross = [-z[1], z[0], 0.];
            if let Some(k) = kin::unit_vector(cross) {
                kin::axis_angle(k, len(cross).atan2(z[2]))
            } else if z[2] < 0. {
                kin::axis_angle([1., 0., 0.], std::f64::consts::PI)
            } else {
                I3
            }
        } else {
            I3
        };
        Ok(Tf::new(r, t))
    }
    fn geom(&self, g: &Node) -> Result<Option<(Geom, f64)>, Error> {
        let size = nums(g, "size")?.unwrap_or_default();
        let s = |i: usize| size.get(i).copied().unwrap_or(if i == 0 { 0.05 } else { size.first().copied().unwrap_or(0.05) });
        let ty = g.attr("type").unwrap_or("sphere");
        let mut origin = self.frame(g)?;
        let mut shape = match ty {
            "box" | "ellipsoid" => Shape::Box([s(0) * 2., s(1) * 2., s(2) * 2.]),
            "sphere" => Shape::Sphere(s(0)),
            "capsule" => Shape::Capsule { r: s(0), len: s(1) * 2. },
            "cylinder" => Shape::Cylinder { r: s(0), len: s(1) * 2. },
            "mesh" => Shape::Mesh(g.attr("mesh").unwrap_or("?").into()),
            _ => return Ok(None), // plane, hfield, sdf: scenery, not robot parts
        };
        if let Some(ft) = nums(g, "fromto")? {
            if ft.len() != 6 || !matches!(ty, "box" | "ellipsoid" | "capsule" | "cylinder") {
                return Err(mj_error(g, "invalid fromto shape or length"));
            }
            let (a, b) = ([ft[0], ft[1], ft[2]], [ft[3], ft[4], ft[5]]);
            let d = sub(b, a);
            if kin::unit_vector(d).is_none() || !len(d).is_finite() {
                return Err(mj_error(g, "degenerate fromto endpoints"));
            }
            origin = Tf::new(kin::z_to(d), scale(kin::add(a, b), 0.5));
            let r = s(0);
            shape = match ty {
                "box" | "ellipsoid" => Shape::Box([r * 2., r * 2., len(d)]),
                "cylinder" => Shape::Cylinder { r, len: len(d) },
                _ => Shape::Capsule { r, len: len(d) },
            };
        }
        let rgba = vec_n(g, "rgba", [0.6, 0.65, 0.72, 1.])?;
        let mass = match g.attr("mass") {
            Some(_) => num(g, "mass", 0.)?,
            None => num(g, "density", 1000.)? * shape.volume(),
        };
        Ok(Some((Geom { origin, shape, rgba }, mass)))
    }
    fn body(&mut self, b: &Node, parent: &str, idx: &mut usize) -> Result<(), Error> {
        *idx += 1;
        let name = b.attr("name").map_or_else(|| format!("body{idx}"), String::from);
        if self.m.links.iter().any(|l| l.name == name) {
            return Err(mj_error(b, "duplicate body name"));
        }
        if b.attr("mocap").is_some_and(|v| v != "false") || num(b, "gravcomp", 0.)? != 0. {
            return Err(mj_error(b, "mocap and gravity compensation are unsupported"));
        }
        if b.all("inertial").count() > 1 {
            return Err(mj_error(b, "multiple inertial elements"));
        }
        let mut link = Link {
            name: name.clone(),
            geometry_declared: b.child("geom").is_some(),
            ..Link::default()
        };
        let mut inferred: Vec<(Geom, f64)> = vec![];
        for g in b.all("geom") {
            if let Some(gm) = self.geom(g)? {
                link.visuals.push(gm.0.clone());
                link.collisions.push(gm.0.clone());
                inferred.push(gm);
            }
        }
        link.inertial = match b.child("inertial") {
            Some(i) => {
                req(i, "pos")?;
                req(i, "mass")?;
                let fr = self.frame(i)?;
                let mass = num(i, "mass", 0.)?;
                if mass < 0. {
                    return Err(mj_error(i, "negative explicit body mass"));
                }
                let t = if i.attr("fullinertia").is_some() {
                    if i.attr("diaginertia").is_some() || mj_orientation_count(i) != 0 {
                        return Err(mj_error(i, "fullinertia must not be combined with diagonal inertia or a frame rotation"));
                    }
                    // Full inertia is given in body-local coordinates; retain
                    // its symmetric tensor there instead of diagonalizing it.
                    let f = vec_n(i, "fullinertia", [0.; 6])?;
                    [[f[0], f[3], f[4]], [f[3], f[1], f[5]], [f[4], f[5], f[2]]]
                } else {
                    req(i, "diaginertia")?;
                    let d = vec_n(i, "diaginertia", [0.; 3])?;
                    [[d[0], 0., 0.], [0., d[1], 0.], [0., 0., d[2]]]
                };
                Some(Inertial { source: InertialSource::Explicit, origin: fr, mass, inertia: t })
            }
            None => infer_inertial(&inferred),
        };
        self.m.links.push(link);
        let joints: Vec<&Node> = b.all("joint").chain(b.all("freejoint")).collect();
        let origin = self.frame(b)?;
        let mut jt = Joint {
            name: format!("{name}_weld"),
            kind: JKind::Fixed,
            parent: parent.into(),
            child: name.clone(),
            origin,
            axis: [0., 0., 1.],
            pivot: [0.; 3],
            limit: None,
            mimic: None,
        };
        if joints.len() > 1 {
            return Err(mj_error(b, "multiple joints per body are unsupported"));
        }
        if let Some(j) = joints.first() {
            jt.name = j.attr("name").map_or_else(|| format!("{name}_joint"), String::from);
            jt.axis = vec_n(j, "axis", [0., 0., 1.])?;
            jt.pivot = vec_n(j, "pos", [0.; 3])?;
            let ty = if j.name == "freejoint" { "free" } else { j.attr("type").unwrap_or("hinge") };
            if num(j, "ref", 0.)? != 0. || num(j, "armature", 0.)? != 0. {
                return Err(mj_error(j, "nonzero joint ref or armature is unsupported"));
            }
            if matches!(ty, "hinge" | "slide") && kin::unit_vector(jt.axis).is_none() {
                return Err(mj_error(j, "zero joint axis"));
            }
            if ty == "free" && parent != "world" {
                return Err(mj_error(j, "free joint must be a direct child of worldbody"));
            }
            let range = if j.attr("range").is_some() { Some(vec_n(j, "range", [0.; 2])?) } else { None };
            let limited = match j.attr("limited") {
                Some("true") => true,
                Some("false") => false,
                None | Some("auto") if self.autolimits => range.is_some(),
                None | Some("auto") if range.is_none() => false,
                None | Some("auto") => return Err(mj_error(j, "range requires explicit limited when autolimits is false")),
                _ => return Err(mj_error(j, "invalid limited attribute")),
            };
            if limited && range.is_none_or(|r| r[0] >= r[1]) {
                return Err(mj_error(j, "limited joint requires ordered range"));
            }
            if matches!(ty, "ball" | "free") && limited {
                return Err(mj_error(j, "ball and free joint limits are unsupported"));
            }
            let lim = |a: f64, b: f64| Some(Limit { lower: a, upper: b, effort: f64::INFINITY, velocity: f64::INFINITY });
            let r = range.unwrap_or([0., 0.]);
            (jt.kind, jt.limit) = match ty {
                "hinge" if limited => (JKind::Revolute, lim(self.ang(r[0]), self.ang(r[1]))),
                "hinge" => (JKind::Continuous, None),
                "slide" => (JKind::Prismatic, if limited { lim(r[0], r[1]) } else { None }),
                "ball" => (JKind::Ball, None),
                "free" => (JKind::Floating, None),
                _ => return Err(mj_error(j, "unknown joint type")),
            };
        }
        self.m.joints.push(jt);
        for c in b.all("body") {
            self.body(c, &name, idx)?;
        }
        Ok(())
    }
}

/// MuJoCo-style inertia from geoms when a body has no inertial: each primitive as a solid
/// box of its bounding size, combined about the common COM (parallel axis theorem).
fn infer_inertial(gs: &[(Geom, f64)]) -> Option<Inertial> {
    let mass: f64 = gs.iter().map(|g| g.1).sum();
    if gs.is_empty() || mass <= 0. {
        return None;
    }
    let com = scale(gs.iter().fold([0.; 3], |a, (g, m)| kin::add(a, scale(g.origin.t, *m))), 1. / mass);
    let mut t = [[0.; 3]; 3];
    for (g, m) in gs {
        let h = g.shape.half();
        let d = |a: f64, b: f64| m * 4. * (a * a + b * b) / 12.;
        let own = [[d(h[1], h[2]), 0., 0.], [0., d(h[0], h[2]), 0.], [0., 0., d(h[0], h[1])]];
        let r = &g.origin.r;
        let rt: M3 = std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]));
        let w = kin::mat_mul(r, &kin::mat_mul(&own, &rt));
        let o = sub(g.origin.t, com);
        let oo = kin::dot(o, o);
        for i in 0..3 {
            for j in 0..3 {
                t[i][j] += w[i][j] + m * (if i == j { oo } else { 0. } - o[i] * o[j]);
            }
        }
    }
    Some(Inertial { source: InertialSource::Inferred, origin: Tf::new(I3, com), mass, inertia: t })
}

fn mjcf(root: &Node) -> Result<Model, Error> {
    // Refuse compiler features that change the body tree, coordinate frames or
    // inertial values without a corresponding representation in Model.
    let mut stack = vec![root];
    while let Some(n) = stack.pop() {
        if matches!(n.name.as_str(), "default" | "include" | "frame" | "replicate" | "attach" | "composite" | "flexcomp")
            || n.attr("class").is_some() || n.attr("childclass").is_some()
        {
            return Err(mj_error(n, "defaults/classes and compiler meta-elements require expansion"));
        }
        if matches!(n.name.as_str(), "equality" | "tendon") && !n.children.is_empty() {
            return Err(mj_error(n, "equality and tendon constraints are unsupported"));
        }
        stack.extend(&n.children);
    }
    if root.all("compiler").count() > 1 || root.all("worldbody").count() > 1 {
        return Err(mj_error(root, "multiple compiler or worldbody sections"));
    }
    let compiler = root.child("compiler");
    let attr = |key| compiler.and_then(|c| c.attr(key));
    let deg = match attr("angle") {
        None | Some("degree") => true,
        Some("radian") => false,
        _ => return Err(mj_error(root, "unknown angle unit")),
    };
    let seq = attr("eulerseq").unwrap_or("xyz").as_bytes();
    let eulerseq: [u8; 3] = seq.try_into().map_err(|_| mj_error(root, "eulerseq must have three axes"))?;
    if eulerseq.iter().any(|s| !matches!(s, b'x' | b'y' | b'z' | b'X' | b'Y' | b'Z')) {
        return Err(mj_error(root, "invalid eulerseq axis"));
    }
    let autolimits = match attr("autolimits") {
        None | Some("true") => true,
        Some("false") => false,
        _ => return Err(mj_error(root, "invalid autolimits attribute")),
    };
    if let Some(c) = compiler {
        for (key, value) in &c.attrs {
            let supported = matches!(key.as_str(), "angle" | "eulerseq" | "autolimits" | "meshdir" | "texturedir" | "assetdir")
                || (key == "coordinate" && value == "local")
                || (key == "inertiafromgeom" && value == "auto");
            if !supported {
                return Err(mj_error(c, "unsupported compiler attribute"));
            }
        }
    }
    let mut mj = Mj { deg, eulerseq, autolimits, m: Model { name: root.attr("model").unwrap_or("mujoco").into(), format: Format::Mjcf, links: vec![], joints: vec![], tree: Tree::default() } };
    let mut world = Link { name: "world".into(), ..Link::default() };
    let wb = root.child("worldbody");
    world.geometry_declared = wb.is_some_and(|w| w.child("geom").is_some());
    if let Some(w) = wb {
        if !w.attrs.is_empty() || w.children.iter().any(|n| matches!(n.name.as_str(), "joint" | "freejoint" | "inertial")) {
            return Err(mj_error(w, "worldbody cannot have pose, joint or inertial attributes"));
        }
    }
    for g in wb.iter().flat_map(|w| w.all("geom")) {
        if let Some((gm, _)) = mj.geom(g)? {
            world.visuals.push(gm.clone());
            world.collisions.push(gm);
        }
    }
    mj.m.links.push(world);
    let mut idx = 0;
    for b in wb.iter().flat_map(|w| w.all("body")) {
        mj.body(b, "world", &mut idx)?;
    }
    Ok(mj.m)
}
