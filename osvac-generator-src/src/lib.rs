wit_bindgen::generate!({ path: "wit", world: "command-plugin" });

mod coupling;
mod branch;
mod elbow;
mod hose;
mod profile;
mod toolport;
mod straight;

use craft::plugin::commands;
use craft::plugin::types::{FieldFailure, PluginError};
use exports::craft::plugin::entry::Guest;
use serde_json::{Value, json};

struct Plugin;

impl Guest for Plugin {
    fn execute(entry: String, params: String) -> Result<String, PluginError> {
        let params: Value = serde_json::from_str(&params).map_err(|e| invalid("params", e))?;
        match entry.as_str() {
            "adapter" => adapter(&params),
            _ => Err(invalid("entry", format!("no entry `{entry}`"))),
        }
    }
}

fn adapter(p: &Value) -> Result<String, PluginError> {
    let kind = p["adapter_type"].as_str().unwrap_or("hose_coupling");
    match kind {
        "hose_coupling" => {
            let h = hose::Hose::parse(p);
            build(p, kind, h.label(), h.outer_r(), |n, body, x, has| {
                hose::plan(&h, n, body, x, has).map_err(|e| invalid("hose_diameter", e))
            })
        }
        "tool_port" => {
            let t = toolport::Port::parse(p);
            build(p, kind, t.label(), t.outer_r(), |n, body, x, has| toolport::plan(&t, n, body, x, has).map_err(|m| invalid("port_diameter", m)))
        }
        "coupling_coupling" => match p["shape"].as_str().unwrap_or("straight") {
            "straight" => {
                let s = straight::Straight::parse(p);
                build(p, kind, s.label(), s.outer_r(), |n, body, x, has| straight::plan(&s, n, body, x, has).map_err(|m| invalid("length", m)))
            }
            "elbow" => {
                let e = elbow::Elbow::parse(p);
                build(p, kind, e.label(), e.outer_r(), |n, body, x, has| elbow::plan(&e, n, body, x, has).map_err(|m| invalid("bend_radius", m)))
            }
            shape @ ("wye" | "tee") => {
                let s = branch::Branch::parse(p, shape == "tee");
                build(p, kind, s.label(), s.outer_r(), |n, body, x, has| branch::plan(&s, n, body, x, has).map_err(|m| invalid("length", m)))
            }
            other => Err(PluginError::Unsupported(format!("the {other} joint is not built yet"))),
        },
        other => Err(PluginError::Unsupported(format!("adapter type `{other}` is not built yet"))),
    }
}

/// The steps every adapter shares: pick a unique name and parameter prefix, find a free place in
/// the design, plan the commands and run them. `radius` is the adapter's widest outer radius.
fn build<F>(p: &Value, kind: &str, label: String, radius: f64, plan: F) -> Result<String, PluginError>
where
    F: FnOnce(&coupling::Names, &str, f64, &dyn Fn(&str) -> bool) -> Result<Vec<coupling::Cmd>, PluginError>,
{
    let custom = p["name"].as_str().map(str::trim).filter(|n| !n.is_empty());
    let label = custom.map(str::to_string).unwrap_or(label);
    let existing = parameter_names()?;
    let (inst, copy) = unique_instance(&sanitize(&label), &existing);
    let body = if copy > 1 && custom.is_none() { format!("{label} ({copy})") } else { label };
    let has = |n: &str| existing.iter().any(|e| e == n);
    let mut names = coupling::Names::new(&inst);
    names.grip = p["grip"].as_str() == Some("ribbed");
    let plan = plan(&names, &body, free_x(radius)?, &has)?;
    run(&plan)?;
    Ok(json!({"adapter_type": kind, "name": body, "parameters": inst, "commands": plan.len()}).to_string())
}

/// Every parameter name the design already has.
fn parameter_names() -> Result<Vec<String>, PluginError> {
    let reply = commands::run("parameters.list", "{}")?;
    let reply: Value = serde_json::from_str(&reply).map_err(|e| invalid("parameters.list", e))?;
    Ok(reply["parameters"]
        .as_array()
        .map(|a| a.iter().filter_map(|p| p["name"].as_str().map(str::to_string)).collect())
        .unwrap_or_default())
}

/// Where to put a new adapter's axis: the origin in an empty design, otherwise clear of
/// everything already in it, to the right.
fn free_x(radius: f64) -> Result<f64, PluginError> {
    let reply = commands::run("inspect.measure", r#"{"summary": true}"#)?;
    let reply: Value = serde_json::from_str(&reply).map_err(|e| invalid("inspect.measure", e))?;
    let right = reply["bodies"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|b| b["bbox"]["max"][0].as_f64())
        .fold(f64::NEG_INFINITY, f64::max);
    Ok(if right.is_finite() { ((right + 10.0 + radius) * 10.0).ceil() / 10.0 } else { 0.0 })
}

/// A parameter-name prefix from a label: letters, digits and underscores, starting with a letter.
fn sanitize(label: &str) -> String {
    let s: String = label.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
    let s = s.trim_matches('_').to_string();
    if s.chars().next().is_some_and(|c| c.is_ascii_alphabetic()) { s } else { format!("A{s}") }
}

/// `base`, or `base_2`, `base_3`... when the design already has parameters under that prefix.
fn unique_instance(base: &str, existing: &[String]) -> (String, u32) {
    let taken = |prefix: &str| existing.iter().any(|e| e.starts_with(&format!("{prefix}_")));
    let mut copy = 1;
    let mut inst = base.to_string();
    while taken(&inst) {
        copy += 1;
        inst = format!("{base}_{copy}");
    }
    (inst, copy)
}

/// Runs the planned commands in order. An error ends the run, and SolidCraft undoes all of it.
fn run(plan: &[coupling::Cmd]) -> Result<(), PluginError> {
    for (command, args) in plan {
        commands::run(command, &args.to_string())?;
    }
    Ok(())
}

fn invalid(field: &str, reason: impl ToString) -> PluginError {
    PluginError::InvalidInput(FieldFailure { field: field.into(), reason: reason.to_string() })
}

export!(Plugin);
