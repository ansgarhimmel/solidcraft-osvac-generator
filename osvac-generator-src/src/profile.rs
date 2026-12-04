//! Outlines of a coupling end, shared by the adapters made of a tube with a coupling on each end.
//!
//! An outline is a list of points that is revolved about the adapter's axis. Each point is kept as
//! numbers (to see where points coincide, and so which cones are needed) and as expressions (what
//! is drawn, so the part follows its parameters).

use crate::coupling::*;

pub struct Pt {
    pub r: f64,
    pub z: f64,
    pub re: String,
    pub ze: String,
}

/// Adds a point unless it coincides with the last one.
pub fn push(pts: &mut Vec<Pt>, r: f64, z: f64, re: &str, ze: &str) {
    if pts.last().is_some_and(|p| (p.r - r).abs() < 1e-9 && (p.z - z).abs() < 1e-9) {
        return;
    }
    pts.push(Pt { r, z, re: re.to_string(), ze: ze.to_string() });
}

/// The drawn expressions of an outline, after checking that it does not cross itself: revolving
/// such an outline gives several bodies, or none, with no message that points at the cause.
pub fn expressions(pts: Vec<Pt>) -> Result<Vec<(String, String)>, String> {
    let n = pts.len();
    let side = |a: &Pt, b: &Pt, c: &Pt| (b.r - a.r) * (c.z - a.z) - (b.z - a.z) * (c.r - a.r);
    for i in 0..n {
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (p1, p2, p3, p4) = (&pts[i], &pts[(i + 1) % n], &pts[j], &pts[(j + 1) % n]);
            let (d1, d2, d3, d4) = (side(p3, p4, p1), side(p3, p4, p2), side(p1, p2, p3), side(p1, p2, p4));
            if d1 * d2 < -1e-12 && d3 * d4 < -1e-12 {
                return Err(format!(
                    "these dimensions give an outline that crosses itself, between ({:.1}, {:.1})-({:.1}, {:.1}) and ({:.1}, {:.1})-({:.1}, {:.1}); try a thicker wall, a longer transition or a smaller taper",
                    p1.r, p1.z, p2.r, p2.z, p3.r, p3.z, p4.r, p4.z
                ));
            }
        }
    }
    Ok(pts.into_iter().map(|p| (p.re, p.ze)).collect())
}

/// What the outline of every end shares.
pub struct Ctx {
    /// The lead-in chamfer: 0 without chamfers.
    pub lead: f64,
    /// Socket radius of a female coupling.
    pub socket: f64,
    /// The parameter holding it.
    pub r_socket: String,
}

/// One end: its kind, the outer radius of its coupling and the length of its coupling zone, each
/// as a number and as the name of the parameter holding it.
pub struct EndSpec {
    pub kind: End,
    pub r: f64,
    pub r_e: String,
    pub len: f64,
    pub len_e: String,
}

/// The name of a shared coupling parameter at the size the planner is working with. Written out
/// in full (`neo50_bore_r`, `neo32_bore_r`) so an outline can mix the sizes of its ends.
pub fn q(short: &str) -> String {
    format!("neo{}_{short}", size_label())
}

/// End A, from its tip at 0 out to its base at `len`: it opens towards -Z.
pub fn a_end(p: &mut Vec<Pt>, c: &Ctx, a: &EndSpec) {
    let (zero, lead_e, bore, male) = (q("zero"), q("lead_in"), q("bore_r"), q("male_r"));
    match a.kind {
        End::Male => {
            push(p, bore_r(), 0.0, &bore, &zero);
            if c.lead > 0.0 {
                push(p, male_r() - c.lead, 0.0, &format!("{male} - {lead_e}"), &zero);
                push(p, male_r(), c.lead, &male, &lead_e);
            } else {
                push(p, male_r(), 0.0, &male, &zero);
            }
        }
        End::Female => {
            if c.lead > 0.0 {
                push(p, c.socket, c.lead, &c.r_socket, &lead_e);
                push(p, c.socket + c.lead, 0.0, &format!("{} + {lead_e}", c.r_socket), &zero);
            } else {
                push(p, c.socket, 0.0, &c.r_socket, &zero);
            }
            push(p, a.r, 0.0, &a.r_e, &zero);
        }
    }
    push(p, a.r, a.len, &a.r_e, &a.len_e);
}

/// The way back down the bore to end A, and the inside of A's socket when it is female.
pub fn a_close(p: &mut Vec<Pt>, c: &Ctx, a: &EndSpec) {
    let bore = q("bore_r");
    push(p, bore_r(), a.len, &bore, &a.len_e);
    if a.kind == End::Female {
        // The floor of A's socket lies on the open side of its base.
        let floor = format!("{} - {}", a.len_e, q("female_floor"));
        push(p, bore_r(), a.len - FEMALE_FLOOR, &bore, &floor);
        push(p, c.socket, a.len - FEMALE_FLOOR, &c.r_socket, &floor);
    }
}

/// From the end of A's coupling zone up to the run's radius `rm`, reached at `z0`: a cone, or a
/// step without one. With a step `z0` is where the zone ends, so its expression is the zone's.
pub fn a_rise(p: &mut Vec<Pt>, rm: f64, rm_e: &str, z0: f64, z0_e: &str, a: &EndSpec, cone: bool) {
    push(p, rm, z0, rm_e, if cone { z0_e } else { &a.len_e });
}

/// From the run's radius `rm` at `z0` to end B's base at `zb`: a cone, or a step without one.
/// `z0_e` and `zb_e` are the expressions of those two heights, `rm_e` the radius's.
#[allow(clippy::too_many_arguments)]
pub fn transition(p: &mut Vec<Pt>, rm: f64, rm_e: &str, z0: f64, z0_e: &str, b: &EndSpec, zb: f64, zb_e: &str, cone: bool) {
    push(p, rm, z0, rm_e, z0_e);
    if cone {
        push(p, b.r, zb, &b.r_e, zb_e);
    } else {
        push(p, b.r, z0, &b.r_e, z0_e);
    }
}

/// End B from its base at `zb` out to its tip at `z_end`, and down its bore to where the bore
/// meets the rest of the adapter. It opens towards +Z.
pub fn b_end(p: &mut Vec<Pt>, c: &Ctx, b: &EndSpec, zb: f64, zb_e: &str, z_end: f64, z_end_e: &str) {
    let (lead_e, bore, male) = (q("lead_in"), q("bore_r"), q("male_r"));
    match b.kind {
        End::Male => {
            if c.lead > 0.0 {
                push(p, male_r(), z_end - c.lead, &male, &format!("{z_end_e} - {lead_e}"));
                push(p, male_r() - c.lead, z_end, &format!("{male} - {lead_e}"), z_end_e);
            } else {
                push(p, male_r(), z_end, &male, z_end_e);
            }
            push(p, bore_r(), z_end, &bore, z_end_e);
        }
        End::Female => {
            push(p, b.r, z_end, &b.r_e, z_end_e);
            if c.lead > 0.0 {
                push(p, c.socket + c.lead, z_end, &format!("{} + {lead_e}", c.r_socket), z_end_e);
                push(p, c.socket, z_end - c.lead, &c.r_socket, &format!("{z_end_e} - {lead_e}"));
            } else {
                push(p, c.socket, z_end, &c.r_socket, z_end_e);
            }
            let floor = format!("{zb_e} + {}", q("female_floor"));
            push(p, c.socket, zb + FEMALE_FLOOR, &c.r_socket, &floor);
            push(p, bore_r(), zb + FEMALE_FLOOR, &bore, &floor);
        }
    }
}

/// The lugs or pockets of an end whose coupling zone is described by `spec`, placed at `base`
/// and `tip` (parameter names).
pub fn end_features(cmds: &mut Vec<Cmd>, n: &Names, site: Site, kind: End, base: &str, tip: &str, clearance: &str) {
    match kind {
        End::Male => male_lugs(cmds, n, site, tip),
        End::Female => female_pockets(cmds, n, site, base, tip, clearance),
    }
}
