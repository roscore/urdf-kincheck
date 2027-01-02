mod analysis;

use std::fs;
use std::process::ExitCode;
use uc_core::check::{csv, report};
use uc_core::kin::{fk, resolve_mimic};
use uc_core::{check, load, Code, Model, Sev};

const HELP: &str = "Usage: urdf-kincheck check FILE [--csv]\n       urdf-kincheck joints FILE [--position JOINT=VALUE]...\n       urdf-kincheck fk FILE [--position JOINT=VALUE]...\n\n       urdf-kincheck jacobian FILE --link LINK --point X,Y,Z [--position JOINT=VALUE]...\n       urdf-kincheck dynamics FILE --gravity X,Y,Z [--massless-root LINK] [--position JOINT=VALUE]...\n\nPosition units: radians (revolute/continuous), metres (prismatic).\nPoint: link-local metres; gravity: world m/s^2. Analysis uses a fixed-base scalar-joint tree.";

fn quote(s: &str) -> String {
    format!("\"{}\"", s.replace('"', "\"\""))
}

fn positions(m: &Model, args: &[String]) -> Result<Vec<f64>, String> {
    let mut q = vec![0.; m.joints.len()];
    let mut seen = vec![false; q.len()];
    for pair in args.chunks(2) {
        let [flag, assignment] = pair else {
            return Err(HELP.into());
        };
        if flag != "--position" {
            return Err(HELP.into());
        }
        let (name, value) = assignment.split_once('=').ok_or("expected JOINT=VALUE")?;
        let mut matches = m.joints.iter().enumerate().filter(|(_, j)| j.name == name);
        let (i, j) = matches
            .next()
            .ok_or_else(|| format!("unknown joint: {name}"))?;
        if matches.next().is_some() {
            return Err(format!("ambiguous joint: {name}"));
        }
        if !j.kind.is_1dof() || j.mimic.is_some() {
            return Err(format!("{name} is not an independent one-DoF joint"));
        }
        if seen[i] {
            return Err(format!("position specified twice: {name}"));
        }
        q[i] = value
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| format!("not a finite number: {value}"))?;
        seen[i] = true;
    }
    Ok(q)
}

fn run(args: &[String]) -> Result<u8, String> {
    if args == ["--help"] || args == ["-h"] {
        println!("{HELP}");
        return Ok(0);
    }
    let [command, path, flags @ ..] = args else {
        return Err(HELP.into());
    };
    if !matches!(
        command.as_str(),
        "check" | "joints" | "fk" | "jacobian" | "dynamics"
    ) {
        return Err(HELP.into());
    }
    let raw = fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let m = load(&raw).map_err(|e| format!("{path}: {}", e.message(true)))?;

    if matches!(command.as_str(), "jacobian" | "dynamics") {
        print!("{}", analysis::run(command, &m, flags)?);
        return Ok(0);
    }

    if command == "check" {
        let findings = check(&m);
        match flags {
            [] => print!("{}", report(&m, &findings, true)),
            [flag] if flag == "--csv" => print!("{}", csv(&findings, true)),
            _ => return Err(HELP.into()),
        };
        return Ok(u8::from(findings.iter().any(|f| f.sev() == Sev::Bad)));
    }

    // Do not emit apparently valid numeric FK for an invalid link tree.
    // Other rules (inertia, effort, collision etc.) remain advisory to FK.
    let findings = check(&m);
    if let Some(f) = findings.iter().find(|f| {
        matches!(
            f.code,
            Code::Empty
                | Code::DupLink
                | Code::DupJoint
                | Code::MissingLink
                | Code::TwoParents
                | Code::Cycle
                | Code::Disconnected
                | Code::AxisZero
        )
    }) {
        return Err(format!("invalid kinematics: {}", f.reason(true)));
    }
    if m.joints
        .iter()
        .any(|j| !j.kind.is_1dof() && j.kind != uc_core::model::JKind::Fixed)
    {
        return Err("FK CLI supports only fixed and scalar (revolute/continuous/prismatic) joints; multi-DoF motion is not modelled".into());
    }

    let q = positions(&m, flags)?;
    let resolved = resolve_mimic(&m, &q);
    let mut values = Vec::with_capacity(resolved.len());
    for (joint, effective) in m.joints.iter().zip(resolved) {
        values.push(
            effective.map_err(|e| format!("{}: unresolved mimic/position ({e:?})", joint.name))?,
        );
    }
    if command == "joints" {
        println!("joint,type,position,unit");
        for (joint, value) in m.joints.iter().zip(values) {
            if joint.kind.is_1dof() {
                let unit = if joint.kind == uc_core::model::JKind::Prismatic {
                    "m"
                } else {
                    "rad"
                };
                println!(
                    "{},{},{:.12},{}",
                    quote(&joint.name),
                    joint.kind.name(),
                    value,
                    unit
                );
            }
        }
    } else {
        let transforms = fk(&m, &q);
        if transforms.iter().any(|t| {
            t.t.iter()
                .chain(t.r.iter().flatten())
                .any(|x| !x.is_finite())
        }) {
            return Err("FK produced non-finite transform".into());
        }
        println!("link,x_m,y_m,z_m,r00,r01,r02,r10,r11,r12,r20,r21,r22");
        for (link, transform) in m.links.iter().zip(transforms) {
            print!("{}", quote(&link.name));
            for value in transform.t.iter().chain(transform.r.iter().flatten()) {
                print!(",{value:.12}");
            }
            println!();
        }
    }
    Ok(0)
}

fn main() -> ExitCode {
    match run(&std::env::args().skip(1).collect::<Vec<_>>()) {
        Ok(code) => ExitCode::from(code),
        Err(e) => {
            eprintln!("urdf-kincheck: {e}");
            ExitCode::from(2)
        }
    }
}
