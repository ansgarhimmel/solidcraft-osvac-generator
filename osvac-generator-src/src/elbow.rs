//! Coupling to coupling, elbow: leg A along Z, a bend, and leg B turned by the bend angle.
//!
//! Three revolved bodies joined into one: leg A (end A, a cone and a straight run), the bend (a
//! ring revolved about an axis parallel to Y) and leg B (a run, a cone and end B) in a frame
//! turned by the bend angle. Radii, lengths and wall follow parameters; the bend angle is fixed
//! when the part is generated, because a sketch plane's direction cannot follow a parameter.

use crate::coupling::*;
use crate::profile::*;
use serde_json::{Value, json};

pub struct Elbow {
    pub a: End,
    pub b: End,
    pub length: f64,
    pub angle: f64,
    pub radius: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Elbow {
    pub fn parse(p: &Value) -> Elbow {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        Elbow {
            a: End::parse(p["end_a"].as_str().unwrap_or("male")),
            b: End::parse(p["end_b"].as_str().unwrap_or("female")),
            length: num("length", 40.0),
            angle: num("bend_angle", 90.0),
            radius: num("bend_radius", 50.0),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
        }
    }

    /// The part's automatic name, e.g. M32F32-90.
    pub fn label(&self) -> String {
        format!("{}{s}{}{s}-{}", self.a.letter(), self.b.letter(), self.angle.round() as i64, s = size_label())
    }

    fn outer(&self, e: End) -> f64 {
        match e {
            End::Male => male_r(),
            End::Female => female_outer_r(self.clearance, self.wall),
        }
    }

    /// Outer radius of the tube: the larger of the two couplings'.
    pub fn outer_r(&self) -> f64 {
        self.outer(self.a).max(self.outer(self.b))
    }
}

pub fn plan(e: &Elbow, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    let rm = e.outer_r();
    if e.radius < rm + 2.0 {
        return Err(format!("the bend radius {} must be at least {} (the tube radius plus 2)", e.radius, rm + 2.0));
    }
    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);
    let mm = |v: f64| format!("{v} mm");

    let [length, bend_r, wall, clearance, r_socket] = ["length", "bend_radius", "wall", "clearance", "r_socket"].map(|k| n.p(k));
    add_param(&mut cmds, &n.p("x"), &mm(x));
    add_param(&mut cmds, &length, &mm(e.length));
    add_param(&mut cmds, &bend_r, &mm(e.radius));
    add_param(&mut cmds, &wall, &mm(e.wall));
    add_param(&mut cmds, &clearance, &mm(e.clearance));
    add_param(&mut cmds, &r_socket, &format!("neo_male_r + {clearance}"));

    let zone = |k: End| if k == End::Male { ("neo_male_length", MALE_LENGTH) } else { ("neo_female_depth", FEMALE_DEPTH) };
    let [a_len, b_len, a_r, b_r, r_mid, a_cone, b_cone, zr0, zr1, b_base, b_tip] =
        ["a_len", "b_len", "a_r", "b_r", "r_mid", "a_cone", "b_cone", "run_start", "run_end", "b_base", "b_tip"].map(|k| n.p(k));
    add_param(&mut cmds, &a_len, zone(e.a).0);
    add_param(&mut cmds, &b_len, zone(e.b).0);
    for (name, k) in [(&a_r, e.a), (&b_r, e.b)] {
        let expr = if k == End::Male { "neo_male_r".to_string() } else { format!("neo_lug_r + {clearance} + {wall}") };
        add_param(&mut cmds, name, &expr);
    }
    add_param(&mut cmds, &r_mid, &format!("max({a_r}, {b_r})"));
    let (ra, rb) = (e.outer(e.a), e.outer(e.b));
    let cone_a = if e.chamfers { rm - ra } else { 0.0 };
    let cone_b = if e.chamfers { rm - rb } else { 0.0 };
    for (name, r, on) in [(&a_cone, &a_r, cone_a > 0.0), (&b_cone, &b_r, cone_b > 0.0)] {
        add_param(&mut cmds, name, &if on { format!("{r_mid} - {r}") } else { "0 mm".to_string() });
    }
    add_param(&mut cmds, &zr0, &format!("{a_len} + {a_cone}"));
    add_param(&mut cmds, &zr1, &format!("{zr0} + {length}"));
    // Leg B's own heights, measured along its axis from where the bend ends.
    add_param(&mut cmds, &b_base, &format!("{length} + {b_cone}"));
    add_param(&mut cmds, &b_tip, &format!("{b_base} + {b_len}"));

    let ctx = Ctx { lead: if e.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + e.clearance, r_socket: r_socket.clone() };
    let spec_a = EndSpec { kind: e.a, r: ra, r_e: a_r.clone(), len: zone(e.a).1, len_e: a_len.clone() };
    let spec_b = EndSpec { kind: e.b, r: rb, r_e: b_r.clone(), len: zone(e.b).1, len_e: b_len.clone() };
    let zr0_n = spec_a.len + cone_a;
    let zr1_n = zr0_n + e.length;
    let zb_n = e.length + cone_b;
    let z_end_n = zb_n + spec_b.len;

    // Leg A: end A out to its base, up to the run, along it, then back down the bore.
    let mut p: Vec<Pt> = Vec::new();
    a_end(&mut p, &ctx, &spec_a);
    a_rise(&mut p, rm, &r_mid, zr0_n, &zr0, &spec_a, cone_a > 0.0);
    push(&mut p, rm, zr1_n, &r_mid, &zr1);
    push(&mut p, bore_r(), zr1_n, "neo_bore_r", &zr1);
    a_close(&mut p, &ctx, &spec_a);
    revolve_profile(&mut cmds, n, "leg A", "new", Some(body), &expressions(p)?);
    let site_a = Site { tag: "A", dir: -1.0 };
    end_features(&mut cmds, n, site_a, e.a, &a_len, "neo_zero", &clearance);

    // The bend: a ring in the plane where leg A ends, turned about an axis parallel to Y that
    // lies a bend radius towards +X. A positive angle about +Y bends towards +X.
    let alpha = e.angle.to_radians();
    let x = n.p("x");
    let ring_plane = json!({"origin": [x, 0, zr1], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]});
    cmds.push(("sketch.create", json!({"plane": ring_plane, "name": format!("{} bend sketch", n.inst)})));
    cmds.push(("sketch.circle.center", json!({"center": [0, 0], "radius": r_mid})));
    cmds.push(("sketch.circle.center", json!({"center": [0, 0], "radius": "neo_bore_r"})));
    cmds.push(("sketch.finish", json!({})));
    let bend_axis = json!({"origin": [format!("{x} + {bend_r}"), 0, zr1], "dir": [0, 1, 0]});
    cmds.push(("solid.revolve", json!({"axis": bend_axis, "angle": format!("{} deg", e.angle), "operation": "join", "name": format!("{} bend", n.inst)})));

    // Leg B in a frame at the far end of the bend, its axis turned by the bend angle.
    let (sin, cos) = (alpha.sin(), alpha.cos());
    let origin_b = [json!(format!("{x} + {bend_r} * {:.10}", 1.0 - cos)), json!(0), json!(format!("{zr1} + {bend_r} * {:.10}", sin))];
    let n_b = n.in_frame(Frame { origin: origin_b, dir: [sin, 0.0, cos], radial: [cos, 0.0, -sin] });
    let mut q: Vec<Pt> = Vec::new();
    push(&mut q, rm, 0.0, &r_mid, "neo_zero");
    push(&mut q, rm, e.length, &r_mid, &length);
    transition(&mut q, rm, &r_mid, e.length, &length, &spec_b, zb_n, &b_base, cone_b > 0.0);
    b_end(&mut q, &ctx, &spec_b, zb_n, &b_base, z_end_n, &b_tip);
    push(&mut q, bore_r(), 0.0, "neo_bore_r", "neo_zero");
    revolve_profile(&mut cmds, &n_b, "leg B", "join", None, &expressions(q)?);
    let site_b = Site { tag: "B", dir: 1.0 };
    end_features(&mut cmds, &n_b, site_b, e.b, &b_base, &b_tip, &clearance);
    Ok(cmds)
}
