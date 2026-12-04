//! Tool port: an adapter between a tool's dust port and an osVAC neo coupling.
//!
//! The port side starts at z = 0 and is `depth` long, followed by a transition zone up to the
//! coupling's base. Two fits:
//!   over_port  a socket takes the tool's port. The bore is the port's diameter at its tip plus the
//!              clearance and flares wider towards the mouth by the taper angle. A stop is a flat
//!              ledge at the socket's end.
//!   into_port  a plug goes into the port. Its outside is the port's diameter at its mouth minus
//!              the clearance, narrowing towards the tip by the taper angle. If the plug is too
//!              narrow for the 32 mm bore, the bore is reduced through the plug and widens behind
//!              it. A stop is a collar at the plug's base.
//! Every dimension is a parameter; the fit, the stop, the groove and the chamfers are structure.

use crate::coupling::*;
use crate::profile::*;
use serde_json::Value;

const FOOT: f64 = 1.0;
const TIP_CHAMFER: f64 = 1.0;
const STOP_WIDTH: f64 = 3.0;
const STOP_THICKNESS: f64 = 3.0;
const LEDGE: f64 = 2.0;
const GROOVE_WIDTH: f64 = 5.0;
const GROOVE_DEPTH: f64 = 1.5;

pub struct Port {
    pub into: bool,
    pub port_d: f64,
    pub depth: f64,
    pub taper: f64,
    pub port_clearance: f64,
    pub stop: bool,
    pub groove: bool,
    pub end: End,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Port {
    pub fn parse(p: &Value) -> Port {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        let flag = |k: &str, d: bool| p[k].as_bool().unwrap_or(d);
        Port {
            into: p["port_fit"].as_str() == Some("into_port"),
            port_d: num("port_diameter", 35.0),
            depth: num("port_depth", 25.0),
            taper: num("port_taper", 1.0),
            port_clearance: num("port_clearance", 0.2),
            stop: flag("port_stop", true),
            groove: flag("port_groove", false),
            end: End::parse(p["coupling_end"].as_str().unwrap_or("female")),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: flag("print_chamfers", true),
        }
    }

    /// The part's automatic name: P35F32 for a socket over a 35 mm port, I35F32 for a plug into one.
    pub fn label(&self) -> String {
        format!("{}{}{}{}", if self.into { 'I' } else { 'P' }, self.port_d.round() as i64, self.end.letter(), size_label())
    }

    fn r_coupling(&self) -> f64 {
        match self.end {
            End::Male => male_r(),
            End::Female => female_outer_r(self.clearance, self.wall),
        }
    }

    fn tan(&self) -> f64 {
        self.taper.to_radians().tan()
    }

    /// Outer radius of the widest part: where the next adapter must keep clear of.
    pub fn outer_r(&self) -> f64 {
        let port_side = if self.into {
            (self.port_d / 2.0 - self.port_clearance) + if self.stop { STOP_WIDTH } else { 0.0 }
        } else {
            self.port_d / 2.0 + self.port_clearance + self.depth * self.tan() + self.wall
        };
        port_side.max(self.r_coupling())
    }
}

pub fn plan(s: &Port, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    let t = s.tan();
    let r_cpl_n = s.r_coupling();
    // What the port side needs to make sense.
    if s.into {
        let r_tip = s.port_d / 2.0 - s.port_clearance - s.depth * t;
        if r_tip - s.wall < 6.0 {
            return Err(format!("the plug is too narrow: its tip radius {:.1} leaves a bore under 6 mm radius with this wall", r_tip));
        }
    } else {
        let r_deep = s.port_d / 2.0 + s.port_clearance;
        if s.stop && r_deep - LEDGE < 6.0 {
            return Err(format!("the port diameter {} is too small for a stop ledge", s.port_d));
        }
        if s.groove && s.depth < GROOVE_WIDTH + 3.0 {
            return Err(format!("the depth {} is too short for a strap groove (needs {})", s.depth, GROOVE_WIDTH + 3.0));
        }
    }

    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);
    let mm = |v: f64| format!("{v} mm");
    let [port_d, depth, pclr, wall, clearance, r_socket, r_cpl] =
        ["port_d", "depth", "port_clearance", "wall", "clearance", "r_socket", "r_coupling"].map(|k| n.p(k));
    add_param(&mut cmds, &n.p("x"), &mm(x));
    add_param(&mut cmds, &port_d, &mm(s.port_d));
    add_param(&mut cmds, &depth, &mm(s.depth));
    add_param(&mut cmds, &pclr, &mm(s.port_clearance));
    add_param(&mut cmds, &wall, &mm(s.wall));
    add_param(&mut cmds, &clearance, &mm(s.clearance));
    let taper = n.p("taper");
    cmds.push(("parameters.add", serde_json::json!({"name": taper, "expression": format!("{} deg", s.taper)})));
    add_param(&mut cmds, &r_socket, &format!("neo_male_r + {clearance}"));
    let cpl_expr = if s.end == End::Male { "neo_male_r".to_string() } else { format!("neo_lug_r + {clearance} + {wall}") };
    add_param(&mut cmds, &r_cpl, &cpl_expr);
    let foot = n.p("foot");
    if s.chamfers {
        add_param(&mut cmds, &foot, &mm(FOOT));
    }

    let [tin, tout, trans, z_base, z_end] = ["tin", "tout", "trans", "z_base", "z_tip"].map(|k| n.p(k));
    let zero = "neo_zero";
    let abs_diff = |a: &str, b: &str| format!("max({a} - {b}, {b} - {a})");
    let zone_len = if s.end == End::Male { ("neo_male_length", MALE_LENGTH) } else { ("neo_female_depth", FEMALE_DEPTH) };
    let mut p: Vec<Pt> = Vec::new();
    let (trans_n, tout_n);

    if !s.into {
        // ---- socket over the port ----
        let [r_deep, r_mouth, r_out] = ["r_deep", "r_mouth", "r_out"].map(|k| n.p(k));
        add_param(&mut cmds, &r_deep, &format!("{port_d} / 2 + {pclr}"));
        add_param(&mut cmds, &r_mouth, &format!("{r_deep} + {depth} * tan({taper})"));
        add_param(&mut cmds, &r_out, &format!("{r_mouth} + {wall}"));
        let (rd, rmo) = (s.port_d / 2.0 + s.port_clearance, s.port_d / 2.0 + s.port_clearance + s.depth * t);
        let ro = rmo + s.wall;
        // The passage behind the socket: with a stop, a ledge and a bore of at most the coupling's.
        let r_pass = n.p("r_pass");
        let (rp, tin_n) = if s.stop {
            add_param(&mut cmds, &r_pass, &format!("min(neo_bore_r, {r_deep} - {} mm)", LEDGE));
            let rp = bore_r().min(rd - LEDGE);
            add_param(&mut cmds, &tin, &format!("neo_bore_r - {r_pass}"));
            (rp, bore_r() - rp)
        } else {
            add_param(&mut cmds, &tin, &abs_diff(&r_deep, "neo_bore_r"));
            (rd, (rd - bore_r()).abs())
        };
        // The outside always narrows (or widens) to the coupling by a 45 degree cone: a step there
        // would cross the bore's cone, whose radius can exceed the coupling's.
        tout_n = (ro - r_cpl_n).abs();
        add_param(&mut cmds, &tout, &abs_diff(&r_out, &r_cpl));
        trans_n = tin_n.max(tout_n);
        add_param(&mut cmds, &trans, &format!("max({tin}, {tout})"));
        add_param(&mut cmds, &z_base, &format!("{depth} + {trans}"));
        let zb_expr = z_base.clone();
        add_param(&mut cmds, &z_end, &format!("{z_base} + {}", zone_len.0));
        let (db, zb, ze) = (s.depth, s.depth + trans_n, s.depth + trans_n + zone_len.1);

        // Outside from the mouth, over the socket, the transition and the coupling.
        push(&mut p, rmo, 0.0, &r_mouth, zero);
        if s.chamfers {
            push(&mut p, ro - FOOT, 0.0, &format!("{r_out} - {foot}"), zero);
            push(&mut p, ro, FOOT, &r_out, &foot);
        } else {
            push(&mut p, ro, 0.0, &r_out, zero);
        }
        if s.groove {
            let [gw, gd, gz] = ["groove_w", "groove_d", "groove_z"].map(|k| n.p(k));
            add_param(&mut cmds, &gw, &mm(GROOVE_WIDTH));
            add_param(&mut cmds, &gd, &format!("min({} mm, {wall} / 2)", GROOVE_DEPTH));
            add_param(&mut cmds, &gz, &format!("{depth} / 2"));
            let gdn = GROOVE_DEPTH.min(s.wall / 2.0);
            let zc = s.depth / 2.0;
            push(&mut p, ro, zc - GROOVE_WIDTH / 2.0, &r_out, &format!("{gz} - {gw} / 2"));
            push(&mut p, ro - gdn, zc - GROOVE_WIDTH / 2.0, &format!("{r_out} - {gd}"), &format!("{gz} - {gw} / 2"));
            push(&mut p, ro - gdn, zc + GROOVE_WIDTH / 2.0, &format!("{r_out} - {gd}"), &format!("{gz} + {gw} / 2"));
            push(&mut p, ro, zc + GROOVE_WIDTH / 2.0, &r_out, &format!("{gz} + {gw} / 2"));
        }
        push(&mut p, ro, db, &r_out, &depth);
        if tout_n > 0.0 {
            push(&mut p, r_cpl_n, db + tout_n, &r_cpl, &format!("{depth} + {tout}"));
        } else {
            push(&mut p, r_cpl_n, db, &r_cpl, &depth);
        }
        push(&mut p, r_cpl_n, zb, &r_cpl, &z_base);
        let spec = EndSpec { kind: s.end, r: r_cpl_n, r_e: r_cpl.clone(), len: zone_len.1, len_e: zone_len.0.to_string() };
        let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() };
        b_end(&mut p, &ctx, &spec, zb, &zb_expr, ze, &z_end);
        // Back down the bore, through the passage and out along the socket's taper.
        push(&mut p, bore_r(), zb, "neo_bore_r", &z_base);
        if s.stop {
            push(&mut p, bore_r(), db + tin_n, "neo_bore_r", &format!("{depth} + {tin}"));
            push(&mut p, rp, db, &r_pass, &depth);
            push(&mut p, rd, db, &r_deep, &depth);
        } else {
            push(&mut p, rd, db, &r_deep, &depth);
        }
        revolve_profile(&mut cmds, n, "", "new", Some(body), &expressions(p)?);
        end_features(&mut cmds, n, Site::ONLY, s.end, &z_base, &z_end, &clearance);
        return Ok(cmds);
    }

    // ---- plug into the port ----
    let [r_base, r_tip, r_ib, r_h, tipc, stop_w, stop_t, zc] = ["r_base", "r_tip", "r_inner", "r_hub", "tip_chamfer", "stop_width", "stop_thickness", "z_hub"].map(|k| n.p(k));
    add_param(&mut cmds, &r_base, &format!("{port_d} / 2 - {pclr}"));
    add_param(&mut cmds, &r_tip, &format!("{r_base} - {depth} * tan({taper})"));
    add_param(&mut cmds, &r_ib, &format!("min(neo_bore_r, {r_tip} - {wall})"));
    let rb = s.port_d / 2.0 - s.port_clearance;
    let rt = rb - s.depth * t;
    let rib = bore_r().min(rt - s.wall);
    let tin_n = bore_r() - rib;
    add_param(&mut cmds, &tin, &format!("neo_bore_r - {r_ib}"));
    let (rh, th) = if s.stop {
        add_param(&mut cmds, &stop_w, &mm(STOP_WIDTH));
        add_param(&mut cmds, &stop_t, &mm(STOP_THICKNESS));
        add_param(&mut cmds, &r_h, &format!("{r_base} + {stop_w}"));
        (rb + STOP_WIDTH, STOP_THICKNESS)
    } else {
        add_param(&mut cmds, &r_h, &r_base);
        (rb, 0.0)
    };
    add_param(&mut cmds, &zc, &if s.stop { format!("{depth} + {stop_t}") } else { depth.clone() });
    tout_n = if s.chamfers { (rh - r_cpl_n).abs() } else { 0.0 };
    add_param(&mut cmds, &tout, &if s.chamfers { abs_diff(&r_h, &r_cpl) } else { "0 mm".to_string() });
    trans_n = tin_n.max(th + tout_n);
    add_param(&mut cmds, &trans, &format!("max({tin}, {} + {tout})", if s.stop { stop_t.as_str() } else { "0 mm" }));
    add_param(&mut cmds, &z_base, &format!("{depth} + {trans}"));
    add_param(&mut cmds, &z_end, &format!("{z_base} + {}", zone_len.0));
    let (db, zcn, zb, ze) = (s.depth, s.depth + th, s.depth + trans_n, s.depth + trans_n + zone_len.1);

    // Outside from the plug's tip, along the plug, the stop, the transition and the coupling.
    push(&mut p, rib, 0.0, &r_ib, zero);
    if s.chamfers && rt - TIP_CHAMFER > rib + 0.5 {
        add_param(&mut cmds, &tipc, &mm(TIP_CHAMFER));
        push(&mut p, rt - TIP_CHAMFER, 0.0, &format!("{r_tip} - {tipc}"), zero);
        push(&mut p, rt, TIP_CHAMFER, &r_tip, &tipc);
    } else {
        push(&mut p, rt, 0.0, &r_tip, zero);
    }
    push(&mut p, rb, db, &r_base, &depth);
    if s.stop {
        push(&mut p, rh, db, &r_h, &depth);
        push(&mut p, rh, zcn, &r_h, &zc);
    }
    if tout_n > 0.0 {
        push(&mut p, r_cpl_n, zcn + tout_n, &r_cpl, &format!("{zc} + {tout}"));
    } else {
        push(&mut p, r_cpl_n, zcn, &r_cpl, &zc);
    }
    push(&mut p, r_cpl_n, zb, &r_cpl, &z_base);
    let spec = EndSpec { kind: s.end, r: r_cpl_n, r_e: r_cpl.clone(), len: zone_len.1, len_e: zone_len.0.to_string() };
    let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() };
    b_end(&mut p, &ctx, &spec, zb, &z_base, ze, &z_end);
    // Back down the bore: widened behind the plug, reduced through it.
    push(&mut p, bore_r(), zb, "neo_bore_r", &z_base);
    push(&mut p, bore_r(), db + tin_n, "neo_bore_r", &format!("{depth} + {tin}"));
    push(&mut p, rib, db, &r_ib, &depth);
    revolve_profile(&mut cmds, n, "", "new", Some(body), &expressions(p)?);
    end_features(&mut cmds, n, Site::ONLY, s.end, &z_base, &z_end, &clearance);
    Ok(cmds)
}
