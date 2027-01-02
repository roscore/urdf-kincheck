//! On-demand browser analysis at the current pose. No preview mass fallback.
use super::{el, with, App};
use std::fmt::Write;
use uc_core::analysis::{independent_joint_indices, kinematics};
use uc_core::kin::V3;
use uc_core::model::JKind;
use wasm_bindgen::JsCast;
use web_sys::HtmlInputElement;

fn value(id: &str) -> String {
    el(id).unchecked_into::<HtmlInputElement>().value()
}

fn vector(id: &str) -> Result<V3, String> {
    let v = value(id)
        .split(',')
        .map(|x| x.trim().parse::<f64>())
        .collect::<Result<Vec<_>, _>>()
        .map_err(|_| "Expected finite X,Y,Z".to_owned())?;
    if v.len() != 3 || v.iter().any(|x| !x.is_finite()) {
        return Err("Expected finite X,Y,Z".into());
    }
    Ok([v[0], v[1], v[2]])
}

pub(super) fn reset_link(app: &App) {
    el("analysis-massless-root")
        .unchecked_into::<HtmlInputElement>()
        .set_value("");
    let input = el("analysis-link").unchecked_into::<HtmlInputElement>();
    let model = app.model.as_ref();
    input.set_value(model.and_then(|m| m.links.last()).map_or("", |l| &l.name));
    let options = el("analysis-links");
    options.set_text_content(None);
    if let Some(m) = model {
        // Use DOM attributes instead of injecting untrusted names into HTML.
        for link in &m.links {
            if let Ok(option) = super::doc().create_element("option") {
                let _ = option.set_attribute("value", &link.name);
                let _ = options.append_child(&option);
            }
        }
    }
    invalidate();
}

pub(super) fn invalidate() {
    el("analysis-result").set_text_content(None);
    el("analysis-error").set_text_content(None);
    el("analysis-error").set_hidden(true);
}

pub(super) fn calculate(dynamics: bool) {
    invalidate();
    if let Some(result) = with(|a| result(a, dynamics)) {
        match result {
            Ok(output) => el("analysis-result").set_text_content(Some(&output)),
            Err(err) => {
                let e = el("analysis-error");
                e.set_text_content(Some(&err));
                e.set_hidden(false);
            }
        }
    }
}

fn fmt_values(v: &[f64]) -> String {
    v.iter()
        .map(|x| format!("{x:.8e}"))
        .collect::<Vec<_>>()
        .join(", ")
}

fn result(app: &App, dynamics: bool) -> Result<String, String> {
    let m = app.model.as_ref().ok_or("Load a model first")?;
    let q: Vec<_> = independent_joint_indices(m)
        .iter()
        .map(|&i| app.q[i])
        .collect();
    let kin = kinematics(m, &q).map_err(|e| e.to_string())?;
    let mut out = String::new();
    if !dynamics {
        let name = value("analysis-link");
        let link = m
            .links
            .iter()
            .position(|l| l.name == name)
            .ok_or("Unknown link name")?;
        let point = vector("analysis-point")?;
        let j = kin.point_jacobian(link, point).map_err(|e| e.to_string())?;
        writeln!(
            out,
            "World-frame point Jacobian: {name}\nlocal point [m]: {point:?}"
        )
        .unwrap();
        for (col, &i) in kin.joint_indices().iter().enumerate() {
            let joint = &m.joints[i];
            let unit = if joint.kind == JKind::Prismatic {
                "m"
            } else {
                "rad"
            };
            writeln!(
                out,
                "{} [q={unit}]\n  linear [m/{unit}]  {}\n  angular [rad/{unit}] {}",
                joint.name,
                fmt_values(&j.linear[col]),
                fmt_values(&j.angular[col])
            )
            .unwrap();
        }
        return Ok(out);
    }

    let g = vector("analysis-gravity")?;
    let asserted_root = value("analysis-massless-root");
    let d = if asserted_root.is_empty() {
        kin.dynamics(g)
    } else {
        let idx = m
            .links
            .iter()
            .position(|l| l.name == asserted_root)
            .ok_or("Unknown massless root name")?;
        kin.dynamics_with_massless_root(g, idx)
    }
    .map_err(|e| e.to_string())?;
    writeln!(out, "Gravity world [m/s^2]: {g:?}\nTotal mass [kg]: {:.8e}\nCOM world [m]: {}\nInertia about COM, world axes [kg*m^2]:",d.total_mass,fmt_values(&d.com)).unwrap();
    for row in d.inertia_about_com {
        writeln!(out, "{}", fmt_values(&row)).unwrap();
    }
    writeln!(
        out,
        "\nGravity force / static compensation (positive coordinate direction):"
    )
    .unwrap();
    for (i, &idx) in kin.joint_indices().iter().enumerate() {
        let j = &m.joints[idx];
        let unit = if j.kind == JKind::Prismatic {
            "N"
        } else {
            "N*m"
        };
        writeln!(
            out,
            "{}: {:.8e} / {:.8e} {unit}",
            j.name, d.gravity_forces[i], d.gravity_compensation[i]
        )
        .unwrap();
    }
    writeln!(out, "\nMass matrix, independent coordinate order:").unwrap();
    for &idx in kin.joint_indices() {
        let j = &m.joints[idx];
        let unit = if j.kind == JKind::Prismatic {
            "m"
        } else {
            "rad"
        };
        writeln!(out, "  {} [{unit}]", j.name).unwrap();
    }
    writeln!(
        out,
        "Entry units: rotary/rotary kg*m^2; mixed kg*m; linear/linear kg"
    )
    .unwrap();
    for row in d.mass_matrix {
        writeln!(out, "{}", fmt_values(&row)).unwrap();
    }
    Ok(out)
}
