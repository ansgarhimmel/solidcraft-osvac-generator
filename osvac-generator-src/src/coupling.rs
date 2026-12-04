//! The osVAC neo 32 mm bayonet coupling, from `coupling-dimensions.md`.
//!
//! Every adapter is a revolved body about world Z. A sketch's x is the radius and its y is -z
//! (the XZ plane's convention). Sketch points and revolve angles are expressions over named
//! parameters, so the finished design follows a parameter change. The coupling's own dimensions
//! are shared `neo_*` parameters, created once per design.

use serde_json::{Value, json};

pub type Cmd = (&'static str, Value);

/// (name, expression, unit) of the shared coupling parameters. An empty unit lets the
/// expression's own unit stand.
pub const SHARED: &[(&str, &str, &str)] = &[
    ("neo_zero", "0 mm", ""),
    ("neo_sectors", "3", "none"),
    ("neo_bore_r", "16 mm", ""),
    ("neo_male_r", "18.9 mm", ""),
    ("neo_lug_r", "20.9 mm", ""),
    ("neo_lug_sweep", "28 deg", ""),
    ("neo_lug_flat", "5.2 mm", ""),
    ("neo_lug_chamfer", "1.8 mm", ""),
    ("neo_lug_from_tip", "3 mm", ""),
    ("neo_male_length", "32 mm", ""),
    ("neo_female_depth", "33.5 mm", ""),
    ("neo_female_floor", "1 mm", ""),
    ("neo_slot_z0", "6.7 mm", ""),
    ("neo_slot_z1", "12.5 mm", ""),
    ("neo_slot_sweep", "37 deg", ""),
    ("neo_ridge_sweep", "5 deg", ""),
    ("neo_ridge_interference", "0.2 mm", ""),
    ("neo_lead_in", "0.8 mm", ""),
    ("neo_roof_slope", "0.6", "none"),
    ("neo_twist_chamfer_t", "1.2 mm", ""),
    ("neo_twist_chamfer_r", "1.8 mm", ""),
    ("neo_twist_foot_t", "3.2 mm", ""),
    ("neo_twist_foot_h", "3.5 mm", ""),
    ("neo_grip_count", "24", "none"),
    ("neo_grip_height", "0.8 mm", ""),
    ("neo_grip_width", "1.6 mm", ""),
];

// The same dimensions as numbers, for the planners' structural decisions (which points coincide,
// whether a cone is needed). The drawn geometry uses the `neo_*` parameters above.
pub const BORE_R: f64 = 16.0;
pub const MALE_R: f64 = 18.9;
pub const LUG_R: f64 = 20.9;
pub const MALE_LENGTH: f64 = 32.0;
pub const FEMALE_DEPTH: f64 = 33.5;
pub const FEMALE_FLOOR: f64 = 1.0;
pub const LEAD_IN: f64 = 0.8;

/// Outer radius of a female coupling: the pocket radius plus a wall.
pub fn female_outer_r(clearance: f64, wall: f64) -> f64 {
    LUG_R + clearance + wall
}

// Centre angle of each sector feature, counter-clockwise from +X seen from +Z. Each feature is
// revolved symmetrically about its centre, so its sweep is a parameter and its centre is not.
const LUG_CENTRE_DEG: f64 = 14.0;
const SLOT_CENTRE_DEG: f64 = -18.5;
const RIDGE_CENTRE_DEG: f64 = -4.5;

#[derive(Clone, Copy, PartialEq)]
pub enum End {
    Male,
    Female,
}

impl End {
    pub fn parse(s: &str) -> End {
        if s == "male" { End::Male } else { End::Female }
    }
    pub fn letter(self) -> char {
        if self == End::Male { 'M' } else { 'F' }
    }
}

/// Where a revolved feature stands: a point on its axis, the axis direction and a radial direction
/// at right angles to it (the sketch's x). Directions are numbers; only the origin may be an
/// expression, so it follows parameters.
#[derive(Clone)]
pub struct Frame {
    pub origin: [Value; 3],
    pub dir: [f64; 3],
    pub radial: [f64; 3],
}

impl Frame {
    /// The axis parallel to Z at the X held by `x`.
    pub fn upright(x: &str) -> Frame {
        Frame { origin: [json!(x), json!(0), json!(0)], dir: [0.0, 0.0, 1.0], radial: [1.0, 0.0, 0.0] }
    }

    /// `radial` turned by `deg` about the axis, counter-clockwise looking against `dir`.
    fn radial_at(&self, deg: f64) -> [f64; 3] {
        let (d, e) = (self.dir, self.radial);
        let c = [d[1] * e[2] - d[2] * e[1], d[2] * e[0] - d[0] * e[2], d[0] * e[1] - d[1] * e[0]];
        let t = deg.to_radians();
        [0, 1, 2].map(|i| e[i] * t.cos() + c[i] * t.sin())
    }
}

/// One adapter's parameter names, `<inst>_<short>`, and the frame its features are built in.
pub struct Names {
    pub inst: String,
    pub frame: Frame,
    /// Whether the outside carries grip ribs.
    pub grip: bool,
    /// The adapter's body, for the features that look its edges up.
    pub body: String,
}

impl Names {
    pub fn new(inst: &str) -> Names {
        let n = Names { inst: inst.to_string(), frame: Frame::upright(""), grip: false, body: String::new() };
        let x = n.p("x");
        Names { frame: Frame::upright(&x), ..n }
    }

    /// The same adapter, building in another frame.
    pub fn in_frame(&self, frame: Frame) -> Names {
        Names { inst: self.inst.clone(), frame, grip: self.grip, body: self.body.clone() }
    }

    pub fn p(&self, short: &str) -> String {
        format!("{}_{short}", self.inst)
    }

    fn origin(&self) -> Value {
        json!(self.frame.origin)
    }

    fn axis(&self) -> Value {
        json!({"origin": self.origin(), "dir": self.frame.dir})
    }

    /// A sketch plane across the axis `z` along it, for a profile that is extruded along the axis.
    /// x runs along the radius turned by `deg`; y is the way the angle grows times `turn`, so the
    /// plane's normal is the axis times `turn`.
    fn plane_across(&self, deg: f64, turn: f64, z: &str) -> Value {
        let d = self.frame.dir;
        let e = self.frame.radial_at(deg);
        let c = [d[1] * e[2] - d[2] * e[1], d[2] * e[0] - d[0] * e[2], d[0] * e[1] - d[1] * e[0]];
        let origin: Vec<Value> = (0..3)
            .map(|i| {
                let o = match &self.frame.origin[i] {
                    Value::String(s) => s.clone(),
                    v => format!("{} mm", v),
                };
                json!(format!("({o}) + ({:.12}) * ({z})", d[i]))
            })
            .collect();
        json!({"origin": origin, "x_dir": e, "y_dir": [c[0] * turn, c[1] * turn, c[2] * turn]})
    }

    /// The sketch plane for a profile: x along the radius turned by `deg`, y against the axis.
    fn plane(&self, deg: f64) -> Value {
        let d = self.frame.dir;
        json!({"origin": self.origin(), "x_dir": self.frame.radial_at(deg), "y_dir": [-d[0], -d[1], -d[2]]})
    }
}

/// `parameters.add` for every shared parameter the design does not have yet.
pub fn add_shared(plan: &mut Vec<Cmd>, existing: &dyn Fn(&str) -> bool) {
    for &(name, expr, unit) in SHARED {
        if !existing(name) {
            let mut args = json!({"name": name, "expression": expr});
            if unit == "none" {
                args["unit"] = json!("");
            }
            plan.push(("parameters.add", args));
        }
    }
}

pub fn add_param(plan: &mut Vec<Cmd>, name: &str, expr: &str) {
    plan.push(("parameters.add", json!({"name": name, "expression": expr})));
}

/// `-(expr)`: sketch y is -z.
fn neg(e: &str) -> String {
    format!("-({e})")
}

/// A closed polygon revolved about the frame's axis. `pts` are (radius, axial) expressions; `part`
/// tells apart the profiles of an adapter with several, `body` names the body a new one makes.
pub fn revolve_profile(plan: &mut Vec<Cmd>, n: &Names, part: &str, op: &str, body: Option<&str>, pts: &[(String, String)]) {
    let points: Vec<Value> = pts.iter().map(|(r, z)| json!([r, neg(z)])).collect();
    let label = if part.is_empty() { n.inst.clone() } else { format!("{} {part}", n.inst) };
    plan.push(("sketch.create", json!({"plane": n.plane(0.0), "name": format!("{label} profile")})));
    plan.push(("sketch.line", json!({"points": points, "closed": true})));
    plan.push(("sketch.finish", json!({})));
    let mut args = json!({"axis": n.axis(), "operation": op, "name": format!("{label} body")});
    if let Some(b) = body {
        args["body_name"] = json!(b);
    }
    plan.push(("solid.revolve", args));
}

/// A circle revolved about the frame's axis: a round groove (cut) or ring (join). `centre` is
/// (radius, axial) as expressions.
pub fn revolve_circle(plan: &mut Vec<Cmd>, n: &Names, name: &str, centre: (&str, &str), radius: &str, op: &str) {
    plan.push(("sketch.create", json!({"plane": n.plane(0.0), "name": format!("{name} sketch")})));
    plan.push(("sketch.circle.center", json!({"center": [centre.0, neg(centre.1)], "radius": radius})));
    plan.push(("sketch.finish", json!({})));
    plan.push(("solid.revolve", json!({"axis": n.axis(), "operation": op, "name": name})));
}

/// A rectangle (r0..r1, z0..z1) revolved by the `sweep` expression, centred on `centre_deg`.
fn revolve_sector(plan: &mut Vec<Cmd>, n: &Names, name: &str, centre_deg: f64, sweep: &str, r: (&str, &str), z: (&str, &str), op: &str) {
    let rect = [(r.0, z.0), (r.1, z.0), (r.1, z.1), (r.0, z.1)];
    revolve_sector_poly(plan, n, name, centre_deg, sweep, &rect, op);
}

/// A polygon of (radius, axial) expressions revolved by the `sweep` expression, centred on `centre_deg`.
fn revolve_sector_poly(plan: &mut Vec<Cmd>, n: &Names, name: &str, centre_deg: f64, sweep: &str, pts: &[(&str, &str)], op: &str) {
    let plane = n.plane(centre_deg);
    let rect: Vec<Value> = pts.iter().map(|(r, z)| json!([r, neg(z)])).collect();
    plan.push(("sketch.create", json!({"plane": plane, "name": format!("{name} sketch")})));
    plan.push(("sketch.line", json!({"points": rect, "closed": true})));
    plan.push(("sketch.finish", json!({})));
    plan.push(("solid.revolve", json!({"axis": n.axis(), "angle": sweep, "direction": "symmetric", "operation": op, "name": name})));
}

fn pattern(plan: &mut Vec<Cmd>, n: &Names, features: &[&str], name: &str) {
    pattern_count(plan, n, features, name, "neo_sectors");
}

fn pattern_count(plan: &mut Vec<Cmd>, n: &Names, features: &[&str], name: &str, count: &str) {
    plan.push(("solid.pattern.circular", json!({"features": features, "axis": n.axis(), "count": count, "name": name})));
}

/// Straight ribs along the outside of a cylinder of radius `r_out` between the axial positions
/// `z0` and `z1`, for a grip. One rib is revolved, then patterned round the axis.
pub fn grip_ribs(plan: &mut Vec<Cmd>, n: &Names, name: &str, r_out: &str, z0: &str, z1: &str) {
    let inner = format!("{r_out} - 0.3 mm");
    let outer = format!("{r_out} + neo_grip_height");
    let sweep = format!("(neo_grip_width / ({r_out})) * 1 rad");
    revolve_sector(plan, n, name, 0.0, &sweep, (&inner, &outer), (z0, z1), "join");
    pattern_count(plan, n, &[name], &format!("{name}s"), "neo_grip_count");
}

/// Which end of an adapter a coupling is: the tag names its parameters and features, `dir` is +1
/// when the coupling extends towards +Z from its base and -1 when it extends towards -Z. An
/// adapter with one coupling uses the empty tag.
#[derive(Clone, Copy)]
pub struct Site {
    pub tag: &'static str,
    pub dir: f64,
}

impl Site {
    pub const ONLY: Site = Site { tag: "", dir: 1.0 };

    /// `<inst>_<tag>_<short>`, or `<inst>_<short>` without a tag.
    fn param(&self, n: &Names, short: &str) -> String {
        if self.tag.is_empty() { n.p(short) } else { n.p(&format!("{}_{short}", self.tag.to_lowercase())) }
    }

    fn feature(&self, n: &Names, what: &str) -> String {
        if self.tag.is_empty() { format!("{} {what}", n.inst) } else { format!("{} {} {what}", n.inst, self.tag) }
    }

    /// `+` when the coupling extends towards +Z, `-` towards -Z: how its offsets are added.
    fn sign(&self) -> &'static str {
        if self.dir > 0.0 { "+" } else { "-" }
    }

    /// Looking into the socket from its open end the slot runs clockwise from the channel, so on a
    /// coupling facing the other way every sector sits at the mirrored angle.
    fn angle(&self, deg: f64) -> f64 {
        deg * self.dir
    }
}

/// Bayonet lugs near the tip of a male coupling. `z_end` names the parameter holding the tip.
pub fn male_lugs(plan: &mut Vec<Cmd>, n: &Names, site: Site, z_end: &str) {
    let top = site.param(n, "lug_top");
    let foot = site.param(n, "lug_foot");
    let full = site.param(n, "lug_full");
    let back = if site.dir > 0.0 { "-" } else { "+" };
    add_param(plan, &top, &format!("{z_end} {back} neo_lug_from_tip"));
    add_param(plan, &full, &format!("{top} {back} neo_lug_flat"));
    add_param(plan, &foot, &format!("{full} {back} neo_lug_chamfer"));
    let name = site.feature(n, "Lug");
    // The lug is flat at its full radius up to its top edge; towards the base a chamfer brings it
    // back down to the wall of the coupling, so it prints without support with the tip up.
    let root = "neo_male_r - 0.5 mm";
    let profile = [(root, foot.as_str()), ("neo_male_r", foot.as_str()), ("neo_lug_r", full.as_str()), ("neo_lug_r", top.as_str()), (root, top.as_str())];
    revolve_sector_poly(plan, n, &name, site.angle(LUG_CENTRE_DEG), "neo_lug_sweep", &profile, "join");
    pattern(plan, n, &[&name], &site.feature(n, "Lugs"));
    plan.push((ROUND_LUGS, json!({"body": n.body, "dir": n.frame.dir, "name": format!("{} Lug rounding", n.inst)})));
}

/// A pseudo-command the runner expands once the whole adapter is built: it needs the edges that
/// exist then, and rounding an edge twice would round the rounding's own tangent edges.
pub const ROUND_LUGS: &str = "@round_lugs";

/// Radius of the rounded corners of a lug in plan.
const LUG_ROUND: f64 = 0.9;
/// Length of the lug's outer corner edge, as drawn. The slanted edge of the chamfer is left
/// sharp: the kernel fails to round it on a coupling that opens the other way.
const LUG_FLAT: f64 = 5.2;

/// The fillet that rounds the outer corners of every lug of the given axes (each `dir`), or `None`
/// when no edge matches. `edges` is the body's `model.edges` reply.
pub fn lug_rounding(edges: &Value, body: &str, dirs: &[[f64; 3]], name: &str) -> Option<Cmd> {
    let list = edges["edges"].as_array()?;
    let vec = |e: &Value, k: &str| -> Option<[f64; 3]> {
        let a = e[k].as_array()?;
        Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?])
    };
    let mut picked: Vec<[f64; 3]> = Vec::new();
    for e in list {
        let (Some(s), Some(t), Some(len), Some(mid)) = (vec(e, "start"), vec(e, "end"), e["length"].as_f64(), vec(e, "mid")) else { continue };
        let d = [(t[0] - s[0]) / len, (t[1] - s[1]) / len, (t[2] - s[2]) / len];
        let along = dirs.iter().any(|a| (d[0] * a[0] + d[1] * a[1] + d[2] * a[2]).abs() > 0.9999);
        if along && (len - LUG_FLAT).abs() < 0.01 {
            picked.push(mid);
        }
    }
    if picked.is_empty() {
        return None;
    }
    Some(("solid.fillet", json!({"body": body, "edges": picked, "radius": LUG_ROUND, "tangent_chain": false, "name": name})))
}

/// Entry channels, slots and detent ridges in the socket of a female coupling. One sector is
/// cut, then patterned. `z_base` and `z_rim` name the parameters holding the coupling's base and
/// rim, `clearance` the one holding the radial clearance.
pub fn female_pockets(plan: &mut Vec<Cmd>, n: &Names, site: Site, z_base: &str, z_rim: &str, clearance: &str) {
    let pocket_r = site.param(n, "pocket_r");
    let band0 = site.param(n, "slot_z0");
    let band1 = site.param(n, "slot_z1");
    let channel_sweep = site.param(n, "channel_sweep");
    let s = site.sign();
    add_param(plan, &pocket_r, &format!("neo_lug_r + {clearance}"));
    add_param(plan, &band0, &format!("{z_base} {s} neo_slot_z0"));
    add_param(plan, &band1, &format!("{z_base} {s} neo_slot_z1"));
    // The channel is as wide as a lug plus the clearance on each side.
    add_param(plan, &channel_sweep, &format!("neo_lug_sweep + 2 * ({clearance} / neo_lug_r) * 1 rad"));
    let inner = format!("neo_male_r + {clearance} - 0.3 mm");
    let top = format!("{z_rim} {s} 1 mm");
    let channel = site.feature(n, "Channel");
    let slot = site.feature(n, "Slot");
    let ridge = site.feature(n, "Ridge");
    revolve_sector(plan, n, &channel, site.angle(LUG_CENTRE_DEG), &channel_sweep, (&inner, &pocket_r), (&band0, &top), "cut");
    revolve_sector(plan, n, &slot, site.angle(SLOT_CENTRE_DEG), "neo_slot_sweep", (&inner, &pocket_r), (&band0, &band1), "cut");
    // The detent ridge narrows the way between slot and channel to a little under the lug radius.
    let ridge_in = "neo_lug_r - neo_ridge_interference";
    let ridge_out = format!("{pocket_r} + 0.2 mm");
    revolve_sector(plan, n, &ridge, site.angle(RIDGE_CENTRE_DEG), "neo_ridge_sweep", (ridge_in, &ridge_out), (&band0, &band1), "join");

    // The lug is a little taller than the slot, so above the slot the roof is relieved with a cone
    // that gives its top edge room to turn into the slot (the reference parts have the same ramp).
    let relief = site.feature(n, "Roof relief");
    let rise = format!("{band1} {s} neo_roof_slope * ({pocket_r} - ({inner}))");
    let cone = [(inner.as_str(), band1.as_str()), (pocket_r.as_str(), band1.as_str()), (inner.as_str(), rise.as_str())];
    revolve_sector_poly(plan, n, &relief, site.angle(SLOT_CENTRE_DEG), "neo_slot_sweep", &cone, "cut");

    // Where the channel meets the slot, the edge of its side wall on the socket is bevelled so the
    // lug's leading edge does not catch on it while twisting. The bevel is a triangle across the
    // axis cut up to the rim. Towards the slot roof it widens (the reference parts have the bevel
    // fan out over the last few millimetres), a loft from a wide triangle at the roof to the
    // regular one.
    let socket = format!("neo_male_r + {clearance}");
    let h = format!("{channel_sweep} / 2");
    let corner = |plan: &mut Vec<Cmd>, name: &str, z: &str, along: &str| {
        let step = format!("(({along}) / ({socket})) * 1 rad");
        let tri: Vec<Value> = [
            (format!("({socket}) * cos({h})"), format!("-({socket}) * sin({h})")),
            (format!("({socket}) * cos({h} + {step})"), format!("-({socket}) * sin({h} + {step})")),
            (format!("({socket} + neo_twist_chamfer_r) * cos({h})"), format!("-({socket} + neo_twist_chamfer_r) * sin({h})")),
        ]
        .iter()
        .map(|(x, y)| json!([x, y]))
        .collect();
        plan.push(("sketch.create", json!({"plane": n.plane_across(site.angle(LUG_CENTRE_DEG), site.dir, z), "name": name})));
        plan.push(("sketch.line", json!({"points": tri, "closed": true})));
        plan.push(("sketch.finish", json!({})));
    };
    let bevel = site.feature(n, "Twist chamfer");
    let foot = site.feature(n, "Twist chamfer foot");
    let band_top = format!("{band1} {s} neo_twist_foot_h");
    let (foot_wide, foot_narrow, bevel_sketch) = (format!("{foot} wide sketch"), format!("{foot} narrow sketch"), format!("{bevel} sketch"));
    corner(plan, &foot_wide, &band1, "neo_twist_foot_t");
    corner(plan, &foot_narrow, &band_top, "neo_twist_chamfer_t");
    plan.push(("solid.loft", json!({"sections": [{"sketch": foot_wide}, {"sketch": foot_narrow}], "operation": "cut", "name": foot})));
    corner(plan, &bevel_sketch, &band_top, "neo_twist_chamfer_t");
    let reach = if site.dir > 0.0 { format!("{z_rim} - ({band_top}) + 1 mm") } else { format!("({band_top}) - {z_rim} + 1 mm") };
    plan.push(("solid.extrude", json!({"sketch": bevel_sketch, "distance": reach, "operation": "cut", "name": bevel})));
    pattern(plan, n, &[&channel, &slot, &ridge, &relief, &foot, &bevel], &site.feature(n, "Pockets"));

    if n.grip {
        let r_out = format!("{pocket_r} + {}", n.p("wall"));
        let (lo, hi) = (format!("{z_base} {s} 4 mm"), format!("{z_rim} {} 1.5 mm", if site.dir > 0.0 { "-" } else { "+" }));
        grip_ribs(plan, n, &site.feature(n, "Grip rib"), &r_out, &lo, &hi);
    }
}
