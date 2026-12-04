//! Coupling to coupling, straight: an osVAC neo coupling on each end of a plain tube.
//!
//! End A opens towards -Z and ends at z = 0; end B opens towards +Z. Between them the body keeps
//! the larger of the two couplings' outer radii, with a 45 degree cone down to a smaller coupling
//! (a step when chamfers are off). The two ends may be of different sizes, which makes the part a
//! reducer: the bore then changes size in a 45 degree cone inside the run, starting where the run
//! starts. Every dimension is a parameter.

use crate::coupling::*;
use crate::profile::*;
use serde_json::Value;

pub struct Straight {
    pub a: End,
    pub b: End,
    /// The coupling size (bore diameter in mm) of each end.
    pub size_a: f64,
    pub size_b: f64,
    pub length: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Straight {
    pub fn parse(p: &Value, size_a: f64, size_b: f64) -> Straight {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        Straight {
            a: End::parse(p["end_a"].as_str().unwrap_or("male")),
            b: End::parse(p["end_b"].as_str().unwrap_or("female")),
            size_a,
            size_b,
            length: num("length", 40.0),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
        }
    }

    /// The part's automatic name, e.g. M32F32, or M32F50 for a reducer.
    pub fn label(&self) -> String {
        format!("{}{}{}{}", self.a.letter(), self.size_a.round() as i64, self.b.letter(), self.size_b.round() as i64)
    }

    fn mixed(&self) -> bool {
        self.size_a != self.size_b
    }

    fn outer(&self, e: End, size: f64) -> f64 {
        with_size(size, || match e {
            End::Male => male_r(),
            End::Female => female_outer_r(self.clearance, self.wall),
        })
    }

    /// Outer radius of the widest part: where the next adapter must keep clear of.
    pub fn outer_r(&self) -> f64 {
        self.outer(self.a, self.size_a).max(self.outer(self.b, self.size_b))
    }
}

pub fn plan(s: &Straight, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    let mut cmds = Vec::new();
    scoped(&mut cmds, s.size_a, |c| add_shared(c, existing));
    if s.mixed() {
        scoped(&mut cmds, s.size_b, |c| add_shared(c, existing));
    }
    let mm = |v: f64| format!("{v} mm");

    let [length, wall, clearance] = ["length", "wall", "clearance"].map(|k| n.p(k));
    add_param(&mut cmds, &n.p("x"), &mm(x));
    add_param(&mut cmds, &length, &mm(s.length));
    add_param(&mut cmds, &wall, &mm(s.wall));
    add_param(&mut cmds, &clearance, &mm(s.clearance));
    // A female end's socket radius belongs to its size, so a reducer has one for each end.
    let r_sock_a = n.p("r_socket");
    let r_sock_b = if s.mixed() { n.p("r_socket_b") } else { r_sock_a.clone() };
    add_param(&mut cmds, &r_sock_a, &with_size(s.size_a, || format!("{} + {clearance}", q("male_r"))));
    if s.mixed() {
        add_param(&mut cmds, &r_sock_b, &with_size(s.size_b, || format!("{} + {clearance}", q("male_r"))));
    }

    // Each end: the length of its coupling zone and the outer radius of its coupling.
    let zone = |e: End, size: f64| {
        with_size(size, || if e == End::Male { (q("male_length"), MALE_LENGTH) } else { (q("female_depth"), FEMALE_DEPTH) })
    };
    let (zone_a, zone_b) = (zone(s.a, s.size_a), zone(s.b, s.size_b));
    let [a_len, b_len, a_r, b_r, r_mid, a_cone, b_cone, zr0, zr1, z_b, z_end] =
        ["a_len", "b_len", "a_r", "b_r", "r_mid", "a_cone", "b_cone", "run_start", "run_end", "b_base", "b_end"].map(|k| n.p(k));
    add_param(&mut cmds, &a_len, &zone_a.0);
    add_param(&mut cmds, &b_len, &zone_b.0);
    for (name, e, size) in [(&a_r, s.a, s.size_a), (&b_r, s.b, s.size_b)] {
        let expr = with_size(size, || if e == End::Male { q("male_r") } else { format!("{} + {clearance} + {wall}", q("lug_r")) });
        add_param(&mut cmds, name, &expr);
    }
    add_param(&mut cmds, &r_mid, &format!("max({a_r}, {b_r})"));
    let (ra, rb, rm) = (s.outer(s.a, s.size_a), s.outer(s.b, s.size_b), s.outer_r());
    let cone_a = if s.chamfers { rm - ra } else { 0.0 };
    let cone_b = if s.chamfers { rm - rb } else { 0.0 };
    for (name, r, on) in [(&a_cone, &a_r, cone_a > 0.0), (&b_cone, &b_r, cone_b > 0.0)] {
        add_param(&mut cmds, name, &if on { format!("{r_mid} - {r}") } else { "0 mm".to_string() });
    }
    add_param(&mut cmds, &zr0, &format!("{a_len} + {a_cone}"));
    add_param(&mut cmds, &zr1, &format!("{zr0} + {length}"));
    add_param(&mut cmds, &z_b, &format!("{zr1} + {b_cone}"));
    add_param(&mut cmds, &z_end, &format!("{z_b} + {b_len}"));

    // The bore changes from one size to the other in a 45 degree cone (a step without chamfers)
    // at the start of the run.
    let bore_a = with_size(s.size_a, || (bore_r(), q("bore_r")));
    let bore_b = with_size(s.size_b, || (bore_r(), q("bore_r")));
    let step = if s.chamfers { (bore_a.0 - bore_b.0).abs() } else { 0.0 };
    let bore_step = n.p("bore_step");
    if s.mixed() {
        if step > s.length {
            return Err(format!("the bore changes from {} to {} mm in a 45 degree cone, which needs a length of at least {step:.1} mm", s.size_a, s.size_b));
        }
        let expr = if !s.chamfers {
            "0 mm".to_string()
        } else if bore_a.0 > bore_b.0 {
            format!("{} - {}", bore_a.1, bore_b.1)
        } else {
            format!("{} - {}", bore_b.1, bore_a.1)
        };
        add_param(&mut cmds, &bore_step, &expr);
    }

    let ctx = |size: f64, r_socket: &String| {
        with_size(size, || Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() })
    };
    let (ctx_a, ctx_b) = (ctx(s.size_a, &r_sock_a), ctx(s.size_b, &r_sock_b));
    let spec_a = EndSpec { kind: s.a, r: ra, r_e: a_r.clone(), len: zone_a.1, len_e: a_len.clone() };
    let spec_b = EndSpec { kind: s.b, r: rb, r_e: b_r.clone(), len: zone_b.1, len_e: b_len.clone() };
    let zr0_n = spec_a.len + cone_a;
    let zr1_n = zr0_n + s.length;
    let zb_n = zr1_n + cone_b;
    let z_end_n = zb_n + spec_b.len;

    // End A out to its base, up to the run, along it, down to end B, and back along the bore.
    let mut p: Vec<Pt> = Vec::new();
    with_size(s.size_a, || a_end(&mut p, &ctx_a, &spec_a));
    a_rise(&mut p, rm, &r_mid, zr0_n, &zr0, &spec_a, cone_a > 0.0);
    push(&mut p, rm, zr1_n, &r_mid, &zr1);
    transition(&mut p, rm, &r_mid, zr1_n, &zr1, &spec_b, zb_n, &z_b, cone_b > 0.0);
    with_size(s.size_b, || b_end(&mut p, &ctx_b, &spec_b, zb_n, &z_b, z_end_n, &z_end));
    if s.mixed() {
        push(&mut p, bore_b.0, zr0_n + step, &bore_b.1, &format!("{zr0} + {bore_step}"));
        push(&mut p, bore_a.0, zr0_n, &bore_a.1, &zr0);
    }
    with_size(s.size_a, || a_close(&mut p, &ctx_a, &spec_a));
    revolve_profile(&mut cmds, n, "", "new", Some(body), &expressions(p)?);

    let site_a = Site { tag: "A", dir: -1.0 };
    let site_b = Site { tag: "B", dir: 1.0 };
    scoped(&mut cmds, s.size_a, |c| end_features(c, n, site_a, s.a, &a_len, "neo_zero", &clearance));
    scoped(&mut cmds, s.size_b, |c| end_features(c, n, site_b, s.b, &z_b, &z_end, &clearance));
    Ok(cmds)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan_for(a: End, b: End, sa: f64, sb: f64, length: f64, chamfers: bool) -> Result<(Vec<Cmd>, String), String> {
        let s = Straight { a, b, size_a: sa, size_b: sb, length, wall: 2.0, clearance: 0.2, chamfers };
        set_size(sa);
        let n = Names::new("T");
        let cmds = plan(&s, &n, "T", 0.0, &|_| false)?;
        Ok((cmds, s.label()))
    }

    #[test]
    fn reducer_plans() {
        for (a, b, sa, sb) in [(End::Male, End::Female, 32.0, 50.0), (End::Female, End::Male, 50.0, 32.0), (End::Female, End::Female, 25.0, 52.0), (End::Male, End::Male, 52.0, 25.0)] {
            for ch in [true, false] {
                let (cmds, label) = plan_for(a, b, sa, sb, 40.0, ch).unwrap();
                assert_eq!(label, format!("{}{}{}{}", a.letter(), sa, b.letter(), sb));
                assert!(cmds.iter().any(|c| c.0 == "solid.revolve"), "{label} chamfers={ch}");
            }
        }
        assert!(plan_for(End::Male, End::Female, 25.0, 52.0, 5.0, true).is_err());
    }
}
