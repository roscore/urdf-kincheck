//! Strict CLI analysis adapters. All calculations belong to uc_core.
use std::fmt::Write;
use uc_core::analysis::{independent_joint_indices, kinematics};
use uc_core::kin::V3;
use uc_core::model::JKind;
use uc_core::Model;

fn vector(value: &str, label: &str) -> Result<V3, String> {
    let v = value
        .split(',')
        .map(|x| x.trim().parse::<f64>())
        .collect::<Result<Vec<_>, _>>()
        .map_err(|_| format!("{label} must be finite X,Y,Z"))?;
    if v.len() != 3 || v.iter().any(|x| !x.is_finite()) {
        return Err(format!("{label} must be finite X,Y,Z"));
    }
    Ok([v[0], v[1], v[2]])
}

fn unique<'a>(slot: &mut Option<&'a str>, value: &'a str, flag: &str) -> Result<(), String> {
    if slot.replace(value).is_some() {
        return Err(format!("{flag} specified twice"));
    }
    Ok(())
}

fn finite(mut values: impl Iterator<Item = f64>) -> Result<(), String> {
    if values.any(|x| !x.is_finite()) {
        Err("analysis produced non-finite results".into())
    } else {
        Ok(())
    }
}

fn matrix_unit(row: JKind, col: JKind) -> &'static str {
    match (row == JKind::Prismatic, col == JKind::Prismatic) {
        (true, true) => "kg",
        (false, false) => "kg*m^2",
        _ => "kg*m",
    }
}

pub(super) fn run(command: &str, m: &Model, flags: &[String]) -> Result<String, String> {
    let mut position_args = Vec::new();
    let (mut link, mut point, mut gravity, mut massless_root) = (None, None, None, None);
    for pair in flags.chunks(2) {
        let [flag, value] = pair else {
            return Err(super::HELP.into());
        };
        match flag.as_str() {
            "--position" => position_args.extend(pair.iter().cloned()),
            "--link" if command == "jacobian" => unique(&mut link, value, flag)?,
            "--point" if command == "jacobian" => unique(&mut point, value, flag)?,
            "--gravity" if command == "dynamics" => unique(&mut gravity, value, flag)?,
            "--massless-root" if command == "dynamics" => unique(&mut massless_root, value, flag)?,
            _ => return Err(format!("unexpected analysis flag: {flag}")),
        }
    }
    // Reuse the existing independent-name parser (its full-vector result is
    // converted to the analysis API's documented independent order).
    let full = super::positions(m, &position_args)?;
    let q: Vec<_> = independent_joint_indices(m)
        .iter()
        .map(|&i| full[i])
        .collect();
    let kin = kinematics(m, &q).map_err(|e| e.to_string())?;
    let mut out = String::new();

    if command == "jacobian" {
        let name = link.ok_or("jacobian requires --link LINK")?;
        let idx = m
            .links
            .iter()
            .position(|l| l.name == name)
            .ok_or_else(|| format!("unknown link: {name}"))?;
        let p = vector(point.ok_or("jacobian requires --point X,Y,Z")?, "point")?;
        let jac = kin.point_jacobian(idx, p).map_err(|e| e.to_string())?;
        finite(jac.linear.iter().chain(&jac.angular).flatten().copied())?;
        // Columns are world-frame derivatives with respect to q (coordinate
        // unit rad or m). One record per independent coordinate.
        out.push_str("joint,q_unit,linear_x,linear_y,linear_z,angular_x,angular_y,angular_z\n");
        for (col, &i) in kin.joint_indices().iter().enumerate() {
            let j = &m.joints[i];
            let unit = if j.kind == JKind::Prismatic {
                "m"
            } else {
                "rad"
            };
            write!(out, "{},{}", super::quote(&j.name), unit).unwrap();
            for v in jac.linear[col].iter().chain(&jac.angular[col]) {
                write!(out, ",{v:.17e}").unwrap();
            }
            out.push('\n');
        }
        return Ok(out);
    }

    let g = vector(
        gravity.ok_or("dynamics requires --gravity X,Y,Z")?,
        "gravity",
    )?;
    let d = if let Some(name) = massless_root {
        let idx = m
            .links
            .iter()
            .position(|l| l.name == name)
            .ok_or_else(|| format!("unknown massless root: {name}"))?;
        kin.dynamics_with_massless_root(g, idx)
    } else {
        kin.dynamics(g)
    }
    .map_err(|e| e.to_string())?;
    finite(
        std::iter::once(d.total_mass)
            .chain(d.com)
            .chain(d.inertia_about_com.into_iter().flatten())
            .chain(d.mass_matrix.iter().flatten().copied())
            .chain(d.gravity_forces.iter().copied())
            .chain(d.gravity_compensation.iter().copied()),
    )?;
    // Long-format CSV encodes mixed-DOF matrices without ambiguous units;
    // joint names are quoted using the legacy RFC-style CSV escaping.
    out.push_str("quantity,row,column,value,unit\n");
    let mut record = |quantity: &str, row: &str, col: &str, v: f64, unit: &str| {
        writeln!(
            out,
            "{},{},{},{:.17e},{}",
            quantity,
            super::quote(row),
            super::quote(col),
            v,
            unit
        )
        .unwrap();
    };
    record("total_mass", "", "", d.total_mass, "kg");
    let axes = ["x", "y", "z"];
    for (i, axis) in axes.iter().enumerate() {
        record("com_world", axis, "", d.com[i], "m");
        record("gravity_world", axis, "", g[i], "m/s^2");
        for (j, col) in axes.iter().enumerate() {
            record(
                "inertia_about_com_world",
                axis,
                col,
                d.inertia_about_com[i][j],
                "kg*m^2",
            );
        }
    }
    for (i, &row_idx) in kin.joint_indices().iter().enumerate() {
        let row = &m.joints[row_idx];
        let force_unit = if row.kind == JKind::Prismatic {
            "N"
        } else {
            "N*m"
        };
        record(
            "gravity_force",
            &row.name,
            "",
            d.gravity_forces[i],
            force_unit,
        );
        record(
            "gravity_compensation",
            &row.name,
            "",
            d.gravity_compensation[i],
            force_unit,
        );
        for (j, &col_idx) in kin.joint_indices().iter().enumerate() {
            let col = &m.joints[col_idx];
            record(
                "mass_matrix",
                &row.name,
                &col.name,
                d.mass_matrix[i][j],
                matrix_unit(row.kind, col.kind),
            );
        }
    }
    Ok(out)
}
