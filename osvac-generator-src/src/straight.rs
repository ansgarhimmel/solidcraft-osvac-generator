//! Coupling to coupling, straight: an osVAC neo coupling on each end of a plain tube.
//!
//! End A opens towards -Z and ends at z = 0; end B opens towards +Z. Between them the body keeps
//! the larger of the two couplings' outer radii, with a 45 degree cone down to a smaller coupling
//! (a step when chamfers are off). Every dimension is a parameter.

use crate::coupling::*;
use crate::profile::*;
use serde_json::Value;

pub struct Straight {
    pub a: End,
    pub b: End,
    pub length: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Straight {
    pub fn parse(p: &Value) -> Straight {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        Straight {
            a: End::parse(p["end_a"].as_str().unwrap_or("male")),
            b: End::parse(p["end_b"].as_str().unwrap_or("female")),
            length: num("length", 40.0),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
        }
    }

    /// The part's automatic name, e.g. M32F32.
    pub fn label(&self) -> String {
        format!("{}32{}32", self.a.letter(), self.b.letter())
    }

    fn outer(&self, e: End) -> f64 {
        match e {
            End::Male => MALE_R,
            End::Female => female_outer_r(self.clearance, self.wall),
        }
    }

    /// Outer radius of the widest part: where the next adapter must keep clear of.
    pub fn outer_r(&self) -> f64 {
        self.outer(self.a).max(self.outer(self.b))
    }
}

pub fn plan(s: &Straight, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);
    let mm = |v: f64| format!("{v} mm");

    let [length, wall, clearance] = ["length", "wall", "clearance"].map(|k| n.p(k));
    add_param(&mut cmds, &n.p("x"), &mm(x));
    add_param(&mut cmds, &length, &mm(s.length));
    add_param(&mut cmds, &wall, &mm(s.wall));
    add_param(&mut cmds, &clearance, &mm(s.clearance));
    let r_socket = n.p("r_socket");
    add_param(&mut cmds, &r_socket, &format!("neo_male_r + {clearance}"));

    // Each end: the length of its coupling zone and the outer radius of its coupling.
    let zone = |e: End| if e == End::Male { ("neo_male_length", MALE_LENGTH) } else { ("neo_female_depth", FEMALE_DEPTH) };
    let [a_len, b_len, a_r, b_r, r_mid, a_cone, b_cone, zr0, zr1, z_b, z_end] =
        ["a_len", "b_len", "a_r", "b_r", "r_mid", "a_cone", "b_cone", "run_start", "run_end", "b_base", "b_end"].map(|k| n.p(k));
    add_param(&mut cmds, &a_len, zone(s.a).0);
    add_param(&mut cmds, &b_len, zone(s.b).0);
    for (name, e) in [(&a_r, s.a), (&b_r, s.b)] {
        let expr = if e == End::Male { "neo_male_r".to_string() } else { format!("neo_lug_r + {clearance} + {wall}") };
        add_param(&mut cmds, name, &expr);
    }
    add_param(&mut cmds, &r_mid, &format!("max({a_r}, {b_r})"));
    let (ra, rb, rm) = (s.outer(s.a), s.outer(s.b), s.outer_r());
    let cone_a = if s.chamfers { rm - ra } else { 0.0 };
    let cone_b = if s.chamfers { rm - rb } else { 0.0 };
    for (name, r, on) in [(&a_cone, &a_r, cone_a > 0.0), (&b_cone, &b_r, cone_b > 0.0)] {
        add_param(&mut cmds, name, &if on { format!("{r_mid} - {r}") } else { "0 mm".to_string() });
    }
    add_param(&mut cmds, &zr0, &format!("{a_len} + {a_cone}"));
    add_param(&mut cmds, &zr1, &format!("{zr0} + {length}"));
    add_param(&mut cmds, &z_b, &format!("{zr1} + {b_cone}"));
    add_param(&mut cmds, &z_end, &format!("{z_b} + {b_len}"));

    let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: MALE_R + s.clearance, r_socket: r_socket.clone() };
    let spec_a = EndSpec { kind: s.a, r: ra, r_e: a_r.clone(), len: zone(s.a).1, len_e: a_len.clone() };
    let spec_b = EndSpec { kind: s.b, r: rb, r_e: b_r.clone(), len: zone(s.b).1, len_e: b_len.clone() };
    let zr0_n = spec_a.len + cone_a;
    let zr1_n = zr0_n + s.length;
    let zb_n = zr1_n + cone_b;
    let z_end_n = zb_n + spec_b.len;

    // End A out to its base, up to the run, along it, down to end B, and back along the bore.
    let mut p: Vec<Pt> = Vec::new();
    a_end(&mut p, &ctx, &spec_a);
    a_rise(&mut p, rm, &r_mid, zr0_n, &zr0, &spec_a, cone_a > 0.0);
    push(&mut p, rm, zr1_n, &r_mid, &zr1);
    transition(&mut p, rm, &r_mid, zr1_n, &zr1, &spec_b, zb_n, &z_b, cone_b > 0.0);
    b_end(&mut p, &ctx, &spec_b, zb_n, &z_b, z_end_n, &z_end);
    a_close(&mut p, &ctx, &spec_a);
    revolve_profile(&mut cmds, n, "", "new", Some(body), &expressions(p)?);

    let site_a = Site { tag: "A", dir: -1.0 };
    let site_b = Site { tag: "B", dir: 1.0 };
    end_features(&mut cmds, n, site_a, s.a, &a_len, "neo_zero", &clearance);
    end_features(&mut cmds, n, site_b, s.b, &z_b, &z_end, &clearance);
    Ok(cmds)
}
