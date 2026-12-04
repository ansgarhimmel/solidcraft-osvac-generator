//! Hose to coupling: a hose socket on one end, an osVAC neo coupling on the other.
//!
//! The hose bore is `hose_d + 0.5` at its deep end and widens by `taper` towards the mouth. A
//! cone narrows it to the 32 mm coupling bore. Structural choices (male or female, tapered or
//! straight, chamfers) are fixed when the part is generated; every dimension is a parameter.

use crate::coupling::*;
use serde_json::{Value, json};

#[derive(Clone, Copy, PartialEq)]
pub enum Style {
    Taper,
    Straight,
    Thread,
}

/// A round groove cut as a helix, taking the rib of a corrugated hose.
pub struct Thread {
    pub pitch: f64,
    pub rib: f64,
    pub groove: f64,
    pub clearance: f64,
    pub left: bool,
}

pub struct Hose {
    pub style: Style,
    pub thread: Thread,
    pub hose_d: f64,
    pub taper: f64,
    pub depth: f64,
    pub transition: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
    pub end: End,
}

impl Hose {
    pub fn parse(p: &Value) -> Hose {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        let style = match p["hose_style"].as_str().unwrap_or("taper") {
            "straight" => Style::Straight,
            "thread" => Style::Thread,
            _ => Style::Taper,
        };
        Hose {
            style,
            thread: Thread {
                pitch: num("thread_pitch", 8.0),
                rib: num("thread_rib", 3.0),
                groove: num("thread_groove", 5.0),
                clearance: num("thread_clearance", 0.4),
                left: p["thread_hand"].as_str() == Some("left"),
            },
            hose_d: num("hose_diameter", 46.0),
            taper: if style == Style::Taper { num("hose_taper", 3.9) } else { 0.0 },
            depth: num("hose_depth", 30.0),
            transition: num("transition_length", 6.0),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
            end: End::parse(p["coupling_end"].as_str().unwrap_or("female")),
        }
    }

    /// Radius of the bore at the deep end of the hose side.
    pub fn deep_r(&self) -> f64 {
        match self.style {
            Style::Thread => (self.hose_d - 2.0 * self.thread.rib) / 2.0 + self.thread.clearance,
            _ => (self.hose_d + 0.5) / 2.0,
        }
    }

    /// Outermost radius the hose side's cut reaches: the mouth, or the bottom of the thread groove.
    pub fn cut_r(&self) -> f64 {
        match self.style {
            Style::Thread => self.hose_d / 2.0 + self.thread.clearance,
            _ => self.deep_r() + self.taper / 2.0,
        }
    }

    /// Outer radius of the widest part: where the next adapter must keep clear of.
    pub fn outer_r(&self) -> f64 {
        let r_coupling = match self.end {
            End::Male => male_r(),
            End::Female => lug_r() + self.clearance + self.wall,
        };
        (self.cut_r() + self.wall).max(r_coupling)
    }

    /// The part's automatic name in the osVAC convention, e.g. H46F32.
    pub fn label(&self) -> String {
        format!("H{}{}{}", self.hose_d.round() as i64, self.end.letter(), size_label())
    }
}

/// The commands that build the part. `body` names the body; `n.inst` prefixes its parameters and
/// features, `x` is where its axis stands, `existing` says which parameter names the design
/// already has.
pub fn plan(h: &Hose, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, String> {
    if h.deep_r() <= bore_r() {
        return Err(format!("the hose bore is not larger than the {} mm coupling bore (hose size {}, rib height {})", size_label(), h.hose_d, h.thread.rib));
    }
    if h.style == Style::Thread && h.thread.groove >= h.thread.pitch {
        return Err(format!("the groove width {} must stay below the pitch {}", h.thread.groove, h.thread.pitch));
    }
    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);

    // Inputs, then the values derived from them.
    let mm = |v: f64| format!("{v} mm");
    add_param(&mut cmds, &n.p("x"), &mm(x));
    let [hose_d, taper, depth, transition, wall, clearance] =
        ["hose_d", "taper", "depth", "transition", "wall", "clearance"].map(|s| n.p(s));
    add_param(&mut cmds, &hose_d, &mm(h.hose_d));
    add_param(&mut cmds, &taper, &mm(h.taper));
    add_param(&mut cmds, &depth, &mm(h.depth));
    add_param(&mut cmds, &transition, &mm(h.transition));
    add_param(&mut cmds, &wall, &mm(h.wall));
    add_param(&mut cmds, &clearance, &mm(h.clearance));

    let [r_deep, r_mouth, trans_eff, r_cpl, r_hose, z_base, z_end] =
        ["r_deep", "r_mouth", "trans_eff", "r_coupling", "r_hose", "z_base", "z_end"].map(|s| n.p(s));
    let [pitch, rib, groove, thread_clr, r_cut] =
        ["pitch", "rib", "groove", "thread_clearance", "r_cut"].map(|s| n.p(s));
    if h.style == Style::Thread {
        add_param(&mut cmds, &pitch, &mm(h.thread.pitch));
        add_param(&mut cmds, &rib, &mm(h.thread.rib));
        add_param(&mut cmds, &groove, &mm(h.thread.groove));
        add_param(&mut cmds, &thread_clr, &mm(h.thread.clearance));
        // The bore sits in the hose's valleys; the groove reaches out to the rib's crest.
        add_param(&mut cmds, &r_deep, &format!("({hose_d} - 2 * {rib}) / 2 + {thread_clr}"));
        add_param(&mut cmds, &r_cut, &format!("{hose_d} / 2 + {thread_clr}"));
    } else {
        add_param(&mut cmds, &r_deep, &format!("({hose_d} + 0.5 mm) / 2"));
        add_param(&mut cmds, &r_cut, &format!("{r_deep} + {taper} / 2"));
    }
    add_param(&mut cmds, &r_mouth, &format!("{r_deep} + {taper} / 2"));
    // Printed with the hose end down, the bore's cone is a ceiling: keep it at 45 degrees or less.
    let trans_expr = if h.chamfers { format!("max({transition}, {r_deep} - neo_bore_r)") } else { transition.clone() };
    add_param(&mut cmds, &trans_eff, &trans_expr);
    let cpl_expr = match h.end {
        End::Male => "neo_male_r".to_string(),
        End::Female => format!("neo_lug_r + {clearance} + {wall}"),
    };
    add_param(&mut cmds, &r_cpl, &cpl_expr);
    add_param(&mut cmds, &r_hose, &format!("max({r_cut} + {wall}, {r_cpl})"));
    add_param(&mut cmds, &z_base, &format!("{depth} + {trans_eff}"));
    let end_len = if h.end == End::Male { "neo_male_length" } else { "neo_female_depth" };
    add_param(&mut cmds, &z_end, &format!("{z_base} + {end_len}"));
    let foot = n.p("foot");
    if h.chamfers {
        add_param(&mut cmds, &foot, "1 mm");
    }

    // Outside from the mouth along the hose, then the coupling, then back down the bore.
    let pt = |r: &str, z: &str| (r.to_string(), z.to_string());
    let zero = "neo_zero";
    let mut pts = vec![pt(&r_mouth, zero)];
    if h.chamfers {
        pts.push(pt(&format!("{r_hose} - {foot}"), zero));
        pts.push(pt(&r_hose, &foot));
    } else {
        pts.push(pt(&r_hose, zero));
    }
    pts.push(pt(&r_hose, &depth));
    pts.push(pt(&r_cpl, &z_base));
    match h.end {
        End::Male => {
            if h.chamfers {
                pts.push(pt("neo_male_r", &format!("{z_end} - neo_lead_in")));
                pts.push(pt("neo_male_r - neo_lead_in", &z_end));
            } else {
                pts.push(pt("neo_male_r", &z_end));
            }
            pts.push(pt("neo_bore_r", &z_end));
        }
        End::Female => {
            let r_socket = n.p("r_socket");
            add_param(&mut cmds, &r_socket, &format!("neo_male_r + {clearance}"));
            pts.push(pt(&r_cpl, &z_end));
            if h.chamfers {
                pts.push(pt(&format!("{r_socket} + neo_lead_in"), &z_end));
                pts.push(pt(&r_socket, &format!("{z_end} - neo_lead_in")));
            } else {
                pts.push(pt(&r_socket, &z_end));
            }
            pts.push(pt(&r_socket, &format!("{z_base} + neo_female_floor")));
            pts.push(pt("neo_bore_r", &format!("{z_base} + neo_female_floor")));
        }
    }
    pts.push(pt("neo_bore_r", &z_base));
    pts.push(pt(&r_deep, &depth));

    revolve_profile(&mut cmds, n, "", "new", Some(body), &pts);
    if h.style == Style::Thread {
        // A helix of round section from one pitch below the mouth to just short of the thread's
        // depth, so the groove runs out of the mouth and stops inside.
        cmds.push(("solid.coil", json!({
            "diameter": format!("2 * ({r_cut} - {groove} / 2)"),
            "height": format!("{depth} + {pitch} - {groove} / 2"),
            "pitch": pitch,
            "section": "circular",
            "section_size": groove,
            "section_position": "center",
            "base": [n.p("x"), 0, format!("-{pitch}")],
            "axis": "Z",
            "clockwise": h.thread.left,
            "operation": "cut",
            "targets": [body],
            "name": format!("{} Thread", n.inst),
        })));
    }
    if n.grip {
        // Ribs along the hose socket; the coupling zone has its own when it is female.
        grip_ribs(&mut cmds, n, &format!("{} Hose grip rib", n.inst), &r_hose, "3 mm", &format!("{depth} - 3 mm"));
    }
    match h.end {
        End::Male => male_lugs(&mut cmds, n, Site::ONLY, &z_end),
        End::Female => female_pockets(&mut cmds, n, Site::ONLY, &z_base, &z_end, &clearance),
    }
    Ok(cmds)
}
