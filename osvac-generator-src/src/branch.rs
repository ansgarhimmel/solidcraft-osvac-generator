//! Coupling to coupling, Y and T: a straight main tube with a third coupling on a branch.
//!
//! The main tube runs along Z from end A to end B, as the straight extender does. The branch leg
//! (a run, a cone and end C) starts on the main axis at the junction and leaves towards +X at the
//! branch angle from +Z. Its start face lies inside the main tube, so the join is clean; both
//! bores are then cut through the junction, because each wall otherwise blocks the other bore.
//!
//! Radii, lengths and wall follow parameters; the branch angle is fixed when the part is
//! generated, because a sketch plane's direction cannot follow a parameter.

use crate::coupling::*;
use crate::profile::*;
use serde_json::{Value, json};

pub struct Branch {
    pub a: End,
    pub b: End,
    pub c: End,
    pub tee: bool,
    pub length: f64,
    pub angle: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Branch {
    pub fn parse(p: &Value, tee: bool) -> Branch {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        Branch {
            a: End::parse(p["end_a"].as_str().unwrap_or("male")),
            b: End::parse(p["end_b"].as_str().unwrap_or("female")),
            c: End::parse(p["end_c"].as_str().unwrap_or("female")),
            tee,
            length: num("length", 40.0),
            angle: if tee { 90.0 } else { num("branch_angle", 45.0) },
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
        }
    }

    /// The part's automatic name, e.g. M32F32F32-Y45 or M32F32F32-T.
    pub fn label(&self) -> String {
        let ends = format!("{}{s}{}{s}{}{s}", self.a.letter(), self.b.letter(), self.c.letter(), s = size_label());
        if self.tee { format!("{ends}-T") } else { format!("{ends}-Y{}", self.angle.round() as i64) }
    }

    fn outer(&self, e: End) -> f64 {
        match e {
            End::Male => male_r(),
            End::Female => female_outer_r(self.clearance, self.wall),
        }
    }

    /// Outer radius of the tubes: the largest of the three couplings'.
    pub fn outer_r(&self) -> f64 {
        self.outer(self.a).max(self.outer(self.b)).max(self.outer(self.c))
    }
}

pub fn plan(s: &Branch, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    let rm = s.outer_r();
    if s.length < rm + 2.0 {
        return Err(format!("the length {} must be at least {} (the tube radius plus 2) so the junction clears the couplings", s.length, rm + 2.0));
    }
    let beta = s.angle.to_radians();
    let (sin, cos) = (beta.sin(), beta.cos());
    let inv_sin = 1.0 / sin;

    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);
    let mm = |v: f64| format!("{v} mm");

    let [length, wall, clearance, r_socket] = ["length", "wall", "clearance", "r_socket"].map(|k| n.p(k));
    add_param(&mut cmds, &n.p("x"), &mm(x));
    add_param(&mut cmds, &length, &mm(s.length));
    add_param(&mut cmds, &wall, &mm(s.wall));
    add_param(&mut cmds, &clearance, &mm(s.clearance));
    add_param(&mut cmds, &r_socket, &format!("neo_male_r + {clearance}"));

    let zone = |k: End| if k == End::Male { ("neo_male_length", MALE_LENGTH) } else { ("neo_female_depth", FEMALE_DEPTH) };
    let [a_len, b_len, c_len, a_r, b_r, c_r, r_mid] = ["a_len", "b_len", "c_len", "a_r", "b_r", "c_r", "r_mid"].map(|k| n.p(k));
    add_param(&mut cmds, &a_len, zone(s.a).0);
    add_param(&mut cmds, &b_len, zone(s.b).0);
    add_param(&mut cmds, &c_len, zone(s.c).0);
    for (name, k) in [(&a_r, s.a), (&b_r, s.b), (&c_r, s.c)] {
        let expr = if k == End::Male { "neo_male_r".to_string() } else { format!("neo_lug_r + {clearance} + {wall}") };
        add_param(&mut cmds, name, &expr);
    }
    add_param(&mut cmds, &r_mid, &format!("max(max({a_r}, {b_r}), {c_r})"));
    let (ra, rb, rc) = (s.outer(s.a), s.outer(s.b), s.outer(s.c));
    let cone = |r: f64| if s.chamfers { rm - r } else { 0.0 };
    let (cone_a, cone_b, cone_c) = (cone(ra), cone(rb), cone(rc));
    let [a_cone, b_cone, c_cone] = ["a_cone", "b_cone", "c_cone"].map(|k| n.p(k));
    for (name, r, c) in [(&a_cone, &a_r, cone_a), (&b_cone, &b_r, cone_b), (&c_cone, &c_r, cone_c)] {
        add_param(&mut cmds, name, &if c > 0.0 { format!("{r_mid} - {r}") } else { "0 mm".to_string() });
    }

    // The main run: `length` below the junction, and above it as much as the two tubes need to
    // part before end B begins (their axes are a branch angle apart).
    let [zr0, zj, upper, zr1, z_b, z_end] = ["run_start", "junction", "upper_run", "run_end", "b_base", "b_tip"].map(|k| n.p(k));
    add_param(&mut cmds, &zr0, &format!("{a_len} + {a_cone}"));
    add_param(&mut cmds, &zj, &format!("{zr0} + {length}"));
    add_param(&mut cmds, &upper, &format!("max({length}, 2 * {r_mid} * {inv_sin:.10})"));
    add_param(&mut cmds, &zr1, &format!("{zj} + {upper}"));
    add_param(&mut cmds, &z_b, &format!("{zr1} + {b_cone}"));
    add_param(&mut cmds, &z_end, &format!("{z_b} + {b_len}"));
    // The branch leg's own heights along its axis from the junction: its run clears the main tube
    // by `length`.
    let [c_run, c_base, c_tip] = ["c_run", "c_base", "c_tip"].map(|k| n.p(k));
    add_param(&mut cmds, &c_run, &format!("{length} + {r_mid} * {inv_sin:.10}"));
    add_param(&mut cmds, &c_base, &format!("{c_run} + {c_cone}"));
    add_param(&mut cmds, &c_tip, &format!("{c_base} + {c_len}"));

    let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() };
    let spec = |kind: End, r: f64, r_e: &String, len_e: &String| EndSpec { kind, r, r_e: r_e.clone(), len: zone(kind).1, len_e: len_e.clone() };
    let (spec_a, spec_b, spec_c) = (spec(s.a, ra, &a_r, &a_len), spec(s.b, rb, &b_r, &b_len), spec(s.c, rc, &c_r, &c_len));
    let zr0_n = spec_a.len + cone_a;
    let zj_n = zr0_n + s.length;
    let zr1_n = zj_n + s.length.max(2.0 * rm * inv_sin);
    let zb_n = zr1_n + cone_b;
    let z_end_n = zb_n + spec_b.len;
    let c_run_n = s.length + rm * inv_sin;
    let c_base_n = c_run_n + cone_c;
    let c_tip_n = c_base_n + spec_c.len;

    // The main tube, as the straight extender's.
    let mut p: Vec<Pt> = Vec::new();
    a_end(&mut p, &ctx, &spec_a);
    a_rise(&mut p, rm, &r_mid, zr0_n, &zr0, &spec_a, cone_a > 0.0);
    push(&mut p, rm, zr1_n, &r_mid, &zr1);
    transition(&mut p, rm, &r_mid, zr1_n, &zr1, &spec_b, zb_n, &z_b, cone_b > 0.0);
    b_end(&mut p, &ctx, &spec_b, zb_n, &z_b, z_end_n, &z_end);
    a_close(&mut p, &ctx, &spec_a);
    revolve_profile(&mut cmds, n, "main", "new", Some(body), &expressions(p)?);
    end_features(&mut cmds, n, Site { tag: "A", dir: -1.0 }, s.a, &a_len, "neo_zero", &clearance);
    end_features(&mut cmds, n, Site { tag: "B", dir: 1.0 }, s.b, &z_b, &z_end, &clearance);

    // The branch leg, in a frame on the main axis at the junction, its axis turned towards +X.
    let x = n.p("x");
    let origin = [json!(x), json!(0), json!(zj)];
    let n_c = n.in_frame(Frame { origin, dir: [sin, 0.0, cos], radial: [cos, 0.0, -sin] });
    let mut q: Vec<Pt> = Vec::new();
    push(&mut q, rm, 0.0, &r_mid, "neo_zero");
    push(&mut q, rm, c_run_n, &r_mid, &c_run);
    transition(&mut q, rm, &r_mid, c_run_n, &c_run, &spec_c, c_base_n, &c_base, cone_c > 0.0);
    b_end(&mut q, &ctx, &spec_c, c_base_n, &c_base, c_tip_n, &c_tip);
    push(&mut q, bore_r(), 0.0, "neo_bore_r", "neo_zero");
    revolve_profile(&mut cmds, &n_c, "branch", "join", None, &expressions(q)?);

    // Open the junction: the leg's wall reaches into the main bore and the main wall closes the
    // branch bore, so cut both bores through it.
    let reach = format!("{r_mid} + 2 mm");
    cmds.push(("solid.cylinder", json!({
        "radius": "neo_bore_r",
        "height": format!("2 * ({reach})"),
        "base": [x, 0, format!("{zj} - ({reach})")],
        "axis": [0, 0, 1],
        "operation": "cut",
        "targets": [body],
        "name": format!("{} main bore", n.inst),
    })));
    cmds.push(("solid.cylinder", json!({
        "radius": "neo_bore_r",
        "height": format!("{r_mid} * {inv_sin:.10} + 3 mm"),
        "base": [x, 0, zj],
        "axis": [sin, 0, cos],
        "operation": "cut",
        "targets": [body],
        "name": format!("{} branch bore", n.inst),
    })));
    end_features(&mut cmds, &n_c, Site { tag: "C", dir: 1.0 }, s.c, &c_base, &c_tip, &clearance);
    Ok(cmds)
}
