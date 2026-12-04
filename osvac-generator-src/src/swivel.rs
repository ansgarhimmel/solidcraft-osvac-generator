//! Swivel joint: two printed parts, a housing and a stem, that turn against each other and are
//! locked together after printing by a length of filament.
//!
//! The stem's neck goes into the housing's bell. Both carry a round groove on the same radius;
//! together they make a ring channel the size of the filament. A straight hole through the
//! housing's bell, tangent to the ring, takes the filament in; it winds into the channel and keeps
//! the parts together while they rotate. The two parts are built side by side, each with its axis
//! upright, the housing's open face and the stem's far end both on z = 0.
//!
//! Each part has a free end: a male or female coupling, or a hose socket. The neck, bell and
//! channel follow the reference design (two printed parts that fit with 0.3 mm radial and 0.5 mm
//! axial clearance, filament groove 2.0 mm round); every dimension is a parameter.

use crate::coupling::*;
use crate::hose::Hose;
use crate::profile::*;
use serde_json::{Value, json};

/// The neck's radius beyond the bore's: 3.35 mm, at every coupling size.
const NECK_WALL: f64 = 3.35;

/// Radius of the stem's neck.
fn neck_radius() -> f64 {
    bore_r() + NECK_WALL
}
/// Axial run per radial step of the cones (the neck's shoulder, tip and the housing's seats).
const CONE_K: f64 = 0.7;
/// Length of the neck, from the start of the shoulder cone to the tip.
const NECK_LEN: f64 = 9.4;
/// Width of the flat ring at the neck's tip, beyond the bore.
const TIP_EXTRA: f64 = 0.3;
/// Length of the full-radius collar before the stem's shoulder cone.
const COLLAR: f64 = 1.2;
/// Height of the groove's centre above the start of the shoulder.
const GROOVE_Z: f64 = 4.9;
/// Axial clearance between the housing's open face and the stem's shoulder.
const AXIAL_GAP: f64 = 0.5;
/// Width of the flat ring on the housing's open face.
const FACE_FLAT: f64 = 0.2;
/// How much wider than the filament the channel is.
const FILAMENT_PLAY: f64 = 0.25;
/// Wall left over the filament hole.
const BELL_MARGIN: f64 = 1.5;
/// Wall beyond the channel is the form's wall plus this.
const BELL_EXTRA: f64 = 0.5;
/// Space between the two printed parts.
const BODY_GAP: f64 = 10.0;

#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    Male,
    Female,
    Hose,
}

impl Kind {
    fn parse(s: &str, default: Kind) -> Kind {
        match s {
            "male" => Kind::Male,
            "female" => Kind::Female,
            "hose" => Kind::Hose,
            _ => default,
        }
    }

    fn end(self) -> End {
        if self == Kind::Male { End::Male } else { End::Female }
    }
}

pub struct Swivel {
    pub housing: Kind,
    pub stem: Kind,
    /// The hose socket settings, shared by every hose end.
    pub hose: Hose,
    pub gap: f64,
    pub filament: f64,
    pub wall: f64,
    pub clearance: f64,
    pub chamfers: bool,
}

impl Swivel {
    pub fn parse(p: &Value) -> Swivel {
        let num = |k: &str, d: f64| p[k].as_f64().unwrap_or(d);
        Swivel {
            housing: Kind::parse(p["swivel_housing"].as_str().unwrap_or(""), Kind::Female),
            stem: Kind::parse(p["swivel_stem"].as_str().unwrap_or(""), Kind::Hose),
            hose: Hose::parse(p),
            gap: num("swivel_gap", 0.3),
            filament: num("swivel_filament", 1.75),
            wall: num("wall", 2.0),
            clearance: num("clearance", 0.2),
            chamfers: p["print_chamfers"].as_bool().unwrap_or(true),
        }
    }

    fn kind_label(&self, k: Kind) -> String {
        match k {
            Kind::Male => format!("M{}", size_label()),
            Kind::Female => format!("F{}", size_label()),
            Kind::Hose => format!("H{}", self.hose.hose_d.round() as i64),
        }
    }

    /// The automatic name, e.g. `Swivel F32-H46` (housing end, stem end).
    pub fn label(&self) -> String {
        format!("Swivel {}-{}", self.kind_label(self.housing), self.kind_label(self.stem))
    }

    fn r_hb(&self) -> f64 {
        neck_radius() + self.gap
    }
    fn r_c(&self) -> f64 {
        neck_radius() + self.gap / 2.0
    }
    fn ch_r(&self) -> f64 {
        (self.filament + FILAMENT_PLAY) / 2.0
    }
    fn r_bell(&self) -> f64 {
        self.r_c() + self.ch_r() + self.wall + BELL_EXTRA
    }
    fn trans_eff(&self) -> f64 {
        if self.chamfers { self.hose.transition.max(self.hose.deep_r() - bore_r()) } else { self.hose.transition }
    }

    /// Outer radius of a part's free end.
    fn end_r(&self, k: Kind) -> f64 {
        match k {
            Kind::Male => male_r(),
            Kind::Female => female_outer_r(self.clearance, self.wall),
            Kind::Hose => self.hose.cut_r() + self.wall,
        }
    }

    /// Length of a part's free end, base to tip.
    fn zone(&self, k: Kind) -> f64 {
        match k {
            Kind::Male => MALE_LENGTH,
            Kind::Female => FEMALE_DEPTH,
            Kind::Hose => self.hose.depth + self.trans_eff(),
        }
    }

    /// Outer radius of a whole part: where the next one must keep clear of.
    fn body_r(&self, k: Kind) -> f64 {
        self.r_bell().max(self.end_r(k))
    }

    /// Outer radius of the housing, the part that is placed first.
    pub fn outer_r(&self) -> f64 {
        self.body_r(self.housing)
    }

    fn check(&self) -> Result<(), (&'static str, String)> {
        if self.gap < 0.05 {
            return Err(("swivel_gap", "the clearance must be at least 0.05 mm".into()));
        }
        if self.r_c() - self.ch_r() < bore_r() + 1.0 {
            return Err(("swivel_filament", format!("the filament channel leaves less than 1 mm of wall around the {} mm bore", size_label())));
        }
        for k in [self.housing, self.stem] {
            if k != Kind::Hose {
                continue;
            }
            let h = &self.hose;
            if h.deep_r() <= bore_r() {
                return Err(("hose_diameter", format!("the hose bore is not larger than the {} mm coupling bore (hose size {}, rib height {})", size_label(), h.hose_d, h.thread.rib)));
            }
            if h.style == crate::hose::Style::Thread && h.thread.groove >= h.thread.pitch {
                return Err(("thread_groove", format!("the groove width {} must stay below the pitch {}", h.thread.groove, h.thread.pitch)));
            }
        }
        Ok(())
    }
}

/// The names of a hose end's parameters.
struct HoseP {
    depth: String,
    trans_eff: String,
    r_deep: String,
    r_mouth: String,
    r_hose: String,
    r_cut: String,
    foot: String,
    pitch: String,
    groove: String,
}

/// The parameters of a hose end of the part `b`; the formulas are those of `hose.rs`.
fn hose_params(cmds: &mut Vec<Cmd>, s: &Swivel, n: &Names, b: &Names) -> HoseP {
    let h = &s.hose;
    let mm = |v: f64| format!("{v} mm");
    let [hose_d, taper, depth, transition, trans_eff, r_deep, r_mouth, r_cut, r_hose, foot] =
        ["hose_d", "taper", "depth", "transition", "trans_eff", "r_deep", "r_mouth", "r_cut", "r_hose", "foot"].map(|k| b.p(k));
    let [pitch, rib, groove, thread_clr] = ["pitch", "rib", "groove", "thread_clearance"].map(|k| b.p(k));
    add_param(cmds, &hose_d, &mm(h.hose_d));
    add_param(cmds, &taper, &mm(h.taper));
    add_param(cmds, &depth, &mm(h.depth));
    add_param(cmds, &transition, &mm(h.transition));
    if h.style == crate::hose::Style::Thread {
        add_param(cmds, &pitch, &mm(h.thread.pitch));
        add_param(cmds, &rib, &mm(h.thread.rib));
        add_param(cmds, &groove, &mm(h.thread.groove));
        add_param(cmds, &thread_clr, &mm(h.thread.clearance));
        add_param(cmds, &r_deep, &format!("({hose_d} - 2 * {rib}) / 2 + {thread_clr}"));
        add_param(cmds, &r_cut, &format!("{hose_d} / 2 + {thread_clr}"));
    } else {
        add_param(cmds, &r_deep, &format!("({hose_d} + 0.5 mm) / 2"));
        add_param(cmds, &r_cut, &format!("{r_deep} + {taper} / 2"));
    }
    add_param(cmds, &r_mouth, &format!("{r_deep} + {taper} / 2"));
    let trans = if s.chamfers { format!("max({transition}, {r_deep} - neo_bore_r)") } else { transition.clone() };
    add_param(cmds, &trans_eff, &trans);
    add_param(cmds, &r_hose, &format!("{r_cut} + {}", n.p("wall")));
    if s.chamfers {
        add_param(cmds, &foot, "1 mm");
    }
    HoseP { depth, trans_eff, r_deep, r_mouth, r_hose, r_cut, foot, pitch, groove }
}

/// The helical groove that takes a hose's rib. `mirrored` runs it down from the mouth at `z_mouth`
/// (a hose end that opens towards +Z), otherwise up from the mouth at z = 0.
fn hose_thread(cmds: &mut Vec<Cmd>, s: &Swivel, b: &Names, hp: &HoseP, body: &str, z_mouth: Option<&str>) {
    if s.hose.style != crate::hose::Style::Thread {
        return;
    }
    let (base_z, axis) = match z_mouth {
        Some(z) => (format!("{z} + {}", hp.pitch), json!([0, 0, -1])),
        None => (format!("-{}", hp.pitch), json!("Z")),
    };
    cmds.push(("solid.coil", json!({
        "diameter": format!("2 * ({} - {} / 2)", hp.r_cut, hp.groove),
        "height": format!("{} + {} - {} / 2", hp.depth, hp.pitch, hp.groove),
        "pitch": hp.pitch,
        "section": "circular",
        "section_size": hp.groove,
        "section_position": "center",
        "base": [b.p("x"), 0, base_z],
        "axis": axis,
        "clockwise": s.hose.thread.left,
        "operation": "cut",
        "targets": [body],
        "name": format!("{} Thread", b.inst),
    })));
}

pub fn plan(s: &Swivel, n: &Names, body: &str, x: f64, existing: &dyn Fn(&str) -> bool) -> Result<Vec<Cmd>, (&'static str, String)> {
    s.check()?;
    let mut cmds = Vec::new();
    add_shared(&mut cmds, existing);
    let mm = |v: f64| format!("{v} mm");

    // The two parts: each with its own parameters, frame and body.
    let mut hn = Names::new(&format!("{}_H", n.inst));
    let mut sn = Names::new(&format!("{}_S", n.inst));
    let (housing_body, stem_body) = (format!("{body} housing"), format!("{body} stem"));
    hn.grip = n.grip;
    sn.grip = n.grip;
    hn.body = housing_body.clone();
    sn.body = stem_body.clone();
    add_param(&mut cmds, &hn.p("x"), &mm(x));
    add_param(&mut cmds, &sn.p("x"), &format!("{} + {}", hn.p("x"), mm(s.outer_r() + BODY_GAP + s.body_r(s.stem))));

    // Shared dimensions of the joint.
    let [wall, clearance, gap, filament, neck_r, r_hb, r_c, ch_r, r_bell, tip_r, neck_len, collar, groove_z, ax_gap, face_flat, bell_h] = [
        "wall", "clearance", "gap", "filament", "neck_r", "r_hb", "r_c", "ch_r", "r_bell", "tip_r", "neck_len", "collar", "groove_z", "ax_gap", "face_flat", "bell_h",
    ]
    .map(|k| n.p(k));
    add_param(&mut cmds, &wall, &mm(s.wall));
    add_param(&mut cmds, &clearance, &mm(s.clearance));
    add_param(&mut cmds, &gap, &mm(s.gap));
    add_param(&mut cmds, &filament, &mm(s.filament));
    add_param(&mut cmds, &neck_r, &format!("neo_bore_r + {NECK_WALL} mm"));
    add_param(&mut cmds, &r_hb, &format!("{neck_r} + {gap}"));
    add_param(&mut cmds, &r_c, &format!("{neck_r} + {gap} / 2"));
    add_param(&mut cmds, &ch_r, &format!("({filament} + {FILAMENT_PLAY} mm) / 2"));
    add_param(&mut cmds, &r_bell, &format!("{r_c} + {ch_r} + {wall} + {BELL_EXTRA} mm"));
    add_param(&mut cmds, &tip_r, &format!("neo_bore_r + {TIP_EXTRA} mm"));
    add_param(&mut cmds, &neck_len, &mm(NECK_LEN));
    add_param(&mut cmds, &collar, &mm(COLLAR));
    add_param(&mut cmds, &groove_z, &mm(GROOVE_Z));
    add_param(&mut cmds, &ax_gap, &mm(AXIAL_GAP));
    add_param(&mut cmds, &face_flat, &mm(FACE_FLAT));
    add_param(&mut cmds, &bell_h, &format!("{groove_z} - {ax_gap} + {ch_r} + {BELL_MARGIN} mm"));
    for b in [&hn, &sn] {
        add_param(&mut cmds, &b.p("wall"), &wall);
    }

    let dims = Dims { wall, clearance, neck_r, r_hb, r_c, ch_r, r_bell, tip_r, neck_len, collar, groove_z, ax_gap, face_flat, bell_h };
    housing(&mut cmds, s, n, &hn, &dims, &housing_body)?;
    stem(&mut cmds, s, n, &sn, &dims, &stem_body)?;
    Ok(cmds)
}

/// The names of the joint's shared parameters.
struct Dims {
    wall: String,
    clearance: String,
    neck_r: String,
    r_hb: String,
    r_c: String,
    ch_r: String,
    r_bell: String,
    tip_r: String,
    neck_len: String,
    collar: String,
    groove_z: String,
    ax_gap: String,
    face_flat: String,
    bell_h: String,
}

fn invalid_outline(e: String) -> (&'static str, String) {
    ("swivel_housing", e)
}

/// The expression for the distance between two radii, for the cone between them, and its number.
fn run_between(r_from: (f64, &str), r_to: (f64, &str)) -> (f64, String) {
    if r_to.0 > r_from.0 {
        (r_to.0 - r_from.0, format!("{} - {}", r_to.1, r_from.1))
    } else {
        (r_from.0 - r_to.0, format!("{} - {}", r_from.1, r_to.1))
    }
}

/// The stem: its free end on the bed (z = 0, opening towards -Z), then the collar, shoulder and neck.
fn stem(cmds: &mut Vec<Cmd>, s: &Swivel, n: &Names, sn: &Names, d: &Dims, body: &str) -> Result<(), (&'static str, String)> {
    let kind = s.stem;
    let b = |k: &str| sn.p(k);
    let [r_e, z_e, dz_t, z_s, z_n0, z_tc, z_tip] = ["r_e", "z_e", "dz_t", "z_shoulder", "z_neck", "z_tip_cone", "z_tip"].map(|k| b(k));
    let clearance = d.clearance.clone();
    let r_socket = b("r_socket");
    let (r_bell_n, r_e_n, z_e_n) = (s.r_bell(), s.end_r(kind), s.zone(kind));
    let hp = (kind == Kind::Hose).then(|| hose_params(cmds, s, n, sn));

    // The end: its outer radius and length.
    match kind {
        Kind::Male => {
            add_param(cmds, &r_e, "neo_male_r");
            add_param(cmds, &z_e, "neo_male_length");
        }
        Kind::Female => {
            add_param(cmds, &r_e, &format!("neo_lug_r + {clearance} + {}", d.wall));
            add_param(cmds, &z_e, "neo_female_depth");
            add_param(cmds, &r_socket, &format!("neo_male_r + {clearance}"));
        }
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            add_param(cmds, &r_e, &hp.r_hose);
            add_param(cmds, &z_e, &format!("{} + {}", hp.depth, hp.trans_eff));
        }
    }
    // From the end's radius to the bell's radius: a 45 degree cone, or a step without chamfers.
    let (run_n, run_e) = run_between((r_e_n, &r_e), (r_bell_n, &d.r_bell));
    let cone = s.chamfers && run_n > 1e-9;
    let dz_t_n = if cone { run_n } else { 0.0 };
    add_param(cmds, &dz_t, &if cone { run_e } else { "0 mm".to_string() });
    let z_s_n = z_e_n + dz_t_n + COLLAR;
    let z_n0_n = z_s_n + CONE_K * (r_bell_n - neck_radius());
    let z_tip_n = z_s_n + NECK_LEN;
    let tip_r_n = bore_r() + TIP_EXTRA;
    let z_tc_n = z_tip_n - CONE_K * (neck_radius() - tip_r_n);
    add_param(cmds, &z_s, &format!("{z_e} + {dz_t} + {}", d.collar));
    add_param(cmds, &z_n0, &format!("{z_s} + {CONE_K} * ({} - {})", d.r_bell, d.neck_r));
    add_param(cmds, &z_tip, &format!("{z_s} + {}", d.neck_len));
    add_param(cmds, &z_tc, &format!("{z_tip} - {CONE_K} * ({} - {})", d.neck_r, d.tip_r));

    let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() };
    let spec = EndSpec { kind: kind.end(), r: r_e_n, r_e: r_e.clone(), len: z_e_n, len_e: z_e.clone() };
    let mut p: Vec<Pt> = Vec::new();
    match kind {
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            let (deep, cut) = (s.hose.deep_r(), s.hose.cut_r());
            let mouth = deep + s.hose.taper / 2.0;
            let foot = 1.0;
            push(&mut p, mouth, 0.0, &hp.r_mouth, "neo_zero");
            if s.chamfers {
                push(&mut p, cut + s.wall - foot, 0.0, &format!("{} - {}", hp.r_hose, hp.foot), "neo_zero");
                push(&mut p, cut + s.wall, foot, &hp.r_hose, &hp.foot);
            } else {
                push(&mut p, cut + s.wall, 0.0, &hp.r_hose, "neo_zero");
            }
        }
        _ => a_end(&mut p, &ctx, &spec),
    }
    push(&mut p, r_e_n, z_e_n, &r_e, &z_e);
    push(&mut p, r_bell_n, z_e_n + dz_t_n, &d.r_bell, &format!("{z_e} + {dz_t}"));
    push(&mut p, r_bell_n, z_s_n, &d.r_bell, &z_s);
    push(&mut p, neck_radius(), z_n0_n, &d.neck_r, &z_n0);
    push(&mut p, neck_radius(), z_tc_n, &d.neck_r, &z_tc);
    push(&mut p, tip_r_n, z_tip_n, &d.tip_r, &z_tip);
    push(&mut p, bore_r(), z_tip_n, "neo_bore_r", &z_tip);
    match kind {
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            push(&mut p, bore_r(), z_e_n, "neo_bore_r", &z_e);
            push(&mut p, s.hose.deep_r(), s.hose.depth, &hp.r_deep, &hp.depth);
        }
        _ => a_close(&mut p, &ctx, &spec),
    }
    revolve_profile(cmds, sn, "", "new", Some(body), &expressions(p).map_err(invalid_outline)?);

    // The channel's half in the neck.
    let z_groove = format!("{z_s} + {}", d.groove_z);
    revolve_circle(cmds, sn, &format!("{} Groove", sn.inst), (&d.r_c, &z_groove), &d.ch_r, "cut");

    let site = Site { tag: "A", dir: -1.0 };
    match kind {
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            hose_thread(cmds, s, sn, hp, body, None);
            if sn.grip {
                grip_ribs(cmds, sn, &format!("{} Hose grip rib", sn.inst), &hp.r_hose, "3 mm", &format!("{} - 3 mm", hp.depth));
            }
        }
        Kind::Male => male_lugs(cmds, sn, site, "neo_zero"),
        Kind::Female => female_pockets(cmds, sn, site, &z_e, "neo_zero", &clearance),
    }
    Ok(())
}

/// The housing: its open face on the bed (z = 0), the bell round the neck, then the free end
/// opening towards +Z.
fn housing(cmds: &mut Vec<Cmd>, s: &Swivel, n: &Names, hn: &Names, d: &Dims, body: &str) -> Result<(), (&'static str, String)> {
    let kind = s.housing;
    let b = |k: &str| hn.p(k);
    let [r_e, z_hb0, z_hs, z_se, dz_c, z_b, z_end] = ["r_e", "z_bevel", "z_seat", "z_seat_end", "dz_c", "z_base", "z_end"].map(|k| b(k));
    let clearance = d.clearance.clone();
    let r_socket = b("r_socket");
    let (r_bell_n, r_hb_n, r_e_n) = (s.r_bell(), s.r_hb(), s.end_r(kind));
    let hp = (kind == Kind::Hose).then(|| hose_params(cmds, s, n, hn));

    match kind {
        Kind::Male => add_param(cmds, &r_e, "neo_male_r"),
        Kind::Female => {
            add_param(cmds, &r_e, &format!("neo_lug_r + {clearance} + {}", d.wall));
            add_param(cmds, &r_socket, &format!("neo_male_r + {clearance}"));
        }
        Kind::Hose => add_param(cmds, &r_e, &hp.as_ref().unwrap().r_hose),
    }

    // The inside from the open face: the bevel, the bore round the neck, the seat for its tip.
    let tip_r_n = bore_r() + TIP_EXTRA;
    let z_hb0_n = CONE_K * (r_bell_n - FACE_FLAT - r_hb_n);
    let z_hs_n = NECK_LEN - CONE_K * (neck_radius() - tip_r_n) - AXIAL_GAP;
    let z_se_n = z_hs_n + CONE_K * (r_hb_n - bore_r());
    add_param(cmds, &z_hb0, &format!("{CONE_K} * ({} - {} - {})", d.r_bell, d.face_flat, d.r_hb));
    add_param(cmds, &z_hs, &format!("{} - {CONE_K} * ({} - {}) - {}", d.neck_len, d.neck_r, d.tip_r, d.ax_gap));
    add_param(cmds, &z_se, &format!("{z_hs} + {CONE_K} * ({} - neo_bore_r)", d.r_hb));

    // The outside from the bell's radius to the end's, then the end from its base.
    let bell_h_n = GROOVE_Z - AXIAL_GAP + s.ch_r() + BELL_MARGIN;
    let (run_n, run_e) = run_between((r_bell_n, &d.r_bell), (r_e_n, &r_e));
    let cone = s.chamfers && run_n > 1e-9;
    let dz_c_n = if cone { run_n } else { 0.0 };
    add_param(cmds, &dz_c, &if cone { run_e } else { "0 mm".to_string() });
    let z_b_n = z_se_n.max(bell_h_n + dz_c_n);
    add_param(cmds, &z_b, &format!("max({z_se}, {} + {dz_c})", d.bell_h));
    let z_end_n = z_b_n + s.zone(kind);
    let z_end_e = match kind {
        Kind::Male => "neo_male_length".to_string(),
        Kind::Female => "neo_female_depth".to_string(),
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            format!("{} + {}", hp.trans_eff, hp.depth)
        }
    };
    add_param(cmds, &z_end, &format!("{z_b} + {z_end_e}"));

    let ctx = Ctx { lead: if s.chamfers { LEAD_IN } else { 0.0 }, socket: male_r() + s.clearance, r_socket: r_socket.clone() };
    let spec = EndSpec { kind: kind.end(), r: r_e_n, r_e: r_e.clone(), len: s.zone(kind), len_e: z_end_e };
    let mut p: Vec<Pt> = Vec::new();
    push(&mut p, r_bell_n, 0.0, &d.r_bell, "neo_zero");
    push(&mut p, r_bell_n, bell_h_n, &d.r_bell, &d.bell_h);
    push(&mut p, r_e_n, bell_h_n + dz_c_n, &r_e, &format!("{} + {dz_c}", d.bell_h));
    push(&mut p, r_e_n, z_b_n, &r_e, &z_b);
    match kind {
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            let (deep, mouth) = (s.hose.deep_r(), s.hose.deep_r() + s.hose.taper / 2.0);
            push(&mut p, r_e_n, z_end_n, &r_e, &z_end);
            push(&mut p, mouth, z_end_n, &hp.r_mouth, &z_end);
            push(&mut p, deep, z_end_n - s.hose.depth, &hp.r_deep, &format!("{z_end} - {}", hp.depth));
            push(&mut p, bore_r(), z_b_n, "neo_bore_r", &z_b);
        }
        _ => b_end(&mut p, &ctx, &spec, z_b_n, &z_b, z_end_n, &z_end),
    }
    push(&mut p, bore_r(), z_se_n, "neo_bore_r", &z_se);
    push(&mut p, r_hb_n, z_hs_n, &d.r_hb, &z_hs);
    push(&mut p, r_hb_n, z_hb0_n, &d.r_hb, &z_hb0);
    push(&mut p, r_bell_n - FACE_FLAT, 0.0, &format!("{} - {}", d.r_bell, d.face_flat), "neo_zero");
    revolve_profile(cmds, hn, "", "new", Some(body), &expressions(p).map_err(invalid_outline)?);

    // The channel's half in the bell, and the hole the filament goes in by: a straight cylinder
    // the size of the channel, tangent to it, out through the bell's wall.
    let z_groove = format!("{} - {}", d.groove_z, d.ax_gap);
    revolve_circle(cmds, hn, &format!("{} Groove", hn.inst), (&d.r_c, &z_groove), &d.ch_r, "cut");
    cmds.push(("solid.cylinder", json!({
        "base": [format!("{} + {}", hn.p("x"), d.r_c), 0, z_groove],
        "axis": [0, 1, 0],
        "diameter": format!("2 * {}", d.ch_r),
        "height": format!("{} + 5 mm", d.r_bell),
        "operation": "cut",
        "targets": [body],
        "name": format!("{} Filament hole", hn.inst),
    })));

    match kind {
        Kind::Hose => {
            let hp = hp.as_ref().unwrap();
            hose_thread(cmds, s, hn, hp, body, Some(&z_end));
            if hn.grip {
                grip_ribs(cmds, hn, &format!("{} Hose grip rib", hn.inst), &hp.r_hose, &format!("{z_end} - {} + 3 mm", hp.depth), &format!("{z_end} - 3 mm"));
            }
        }
        Kind::Male => male_lugs(cmds, hn, Site::ONLY, &z_end),
        Kind::Female => female_pockets(cmds, hn, Site::ONLY, &z_b, &z_end, &clearance),
    }
    Ok(())
}
