//! **What a region's set defines, recognised from its terms** (#737): a solid is `solid(SET)`,
//! the points inside a set, and the language has no prism, draft or revolution of its own.  Those
//! are words of `std.solids` written in Solvent; a set that says what one of them says — by its
//! terms, whoever wrote them, never by the word's name — is built as the evaluator's sweep of the
//! same points (`SolidDef::Prism`, `SolidDef::Revolve`), exactly, its faces named by the rule
//! below.  A set none of these entries recognises stays a region (`solid::region`), read by its
//! field and built exactly where the region's own routes build it.  Which facts make which sweep
//! is `solid::says`'s table, which the flattener's reader of a set's text fills too (#744).
//!
//! **The rule a set's bounds name its faces by**, which a hand-written set obeys as `std`'s words
//! do: a section's sides are named by the edges they are swept from; of two ordinates along the
//! section's normal the greater bounds the cap `near` and the lesser the cap `far`; a turn short of
//! a whole one is capped `start` where its interval begins and `end` where it ends.
//!
//! | the region's terms | built as |
//! |---|---|
//! | `p inside sec` (`Section`), an ordinate along `sec`'s normal at least `a` and one at most `b` | `Prism { face: sec, from: a, to: b }` |
//! | the same, an ordinate written along a held axis or line square to `sec`'s plane, from a held point (#310) | the same (`along_the_normal`) |
//! | the same, and `distance(p, beyond) − distance(p, within) ≥ tan θ · distance(p, sec's plane)` over `beyond := { q \| q outside sec }`, `within := { q \| q inside sec }` | `Prism { …, draft: θ }` |
//! | `p coincident(under: m, over t in (a, b)) sec` (`Swept`: a face's patch), `m` a turn about a line in `sec`'s plane, one end of the interval nothing | `Revolve { face: sec, axis, sweep: b − a, sense }` |
//! | `p inside sec` alone, unbounded along its normal | `Through { face: sec }`, naming no body: bounded by every body it is cut from (#746) |
//! | `p inside A` and `p inside`/`p outside` other solids, or `p outside { q \| q outside a; q outside b }`, each solid named whole | `Body { stock, on, through, bound }` |
//! | `p inside A` (and other solids named whole, kept or cut) with terms that read no face — a half-space, `p in water` | `Body` over the same solids, kept in common with a region of the other terms of the same name (`trimmed`, #953) |

use crate::fmath::Det;
use crate::model::{EntKind, EntRef, Extent, RegionShape, RegionTerm, Roll, Sketch, SolidDef};
use crate::vocab::Cmp;
use super::says::{once, Says, Shape};

/// The sweep a region's terms define, where an entry recognises them; `None` otherwise.  Every
/// number recognised is stated: a term reading an unknown of the drawing stays the region's.
pub fn recognised(sk: &Sketch, terms: &[RegionTerm]) -> Option<SolidDef> {
    swept(sk, terms).or_else(|| swept(sk, &along_the_normal(sk, terms)?))
        .or_else(|| boolean(terms))
}

/// The solid whose whole material a term is within (`Cmp::Le`) or outside (`Cmp::Ge`) — `p
/// inside A`, `p outside A`, `A` a solid named bare — where it is one.
fn whole(t: &RegionTerm) -> Option<(u32, Cmp)> {
    let RegionShape::FaceSide { face } = &t.shape else { return None };
    let bare = face.path.is_whole() && !face.surface && !face.smooth;
    (bare && t.hi.is_none() && t.cmp != Cmp::In && stated(t)? == 0.0).then_some((face.solid, t.cmp))
}

/// **A Boolean of solids** (#737 P3): the points inside a solid `A` and every solid in common with
/// it, outside every solid cut from it — or, for `A`'s place, outside what is outside each of
/// several (`{ q | q outside a; q outside b }`): their union.  Built as the body term over the
/// same solids (`SolidDef::Body`): the stock, what is in union with it, what cuts it, what it is in
/// common with — so `solid({ p | p inside plate; p outside bore })` is `plate` with `bore` cut
/// from it, whichever is written.
fn boolean(terms: &[RegionTerm]) -> Option<SolidDef> {
    let (mut united, mut within, mut cut) = (Vec::new(), Vec::new(), Vec::new());
    for t in terms {
        if let RegionShape::Outside { set } = &t.shape {
            let crate::model::Target::Set { terms: inner, .. } = set.as_ref() else { return None };
            if t.cmp != Cmp::Le || stated(t)? != 0.0 || !united.is_empty() || inner.len() < 2 {
                return None;
            }
            for u in inner {
                let (s, Cmp::Ge) = whole(u)? else { return None };
                united.push(s);
            }
            continue;
        }
        match whole(t)? {
            (s, Cmp::Le) => within.push(s),
            (s, _) => cut.push(s),
        }
    }
    // the stock: the first of a union, else the first solid it is within
    let (stock, on, bound) = match united.split_first() {
        Some((&s, rest)) => (s, rest.to_vec(), within),
        None => {
            let (&s, rest) = within.split_first()?;
            if rest.is_empty() && cut.is_empty() {
                return None;
            }
            (s, Vec::new(), rest.to_vec())
        }
    };
    Some(SolidDef::Body { stock, on, through: cut, bound })
}

/// **One membership of a whole solid is that solid's body** (#993's review, R3): solid `i`, a
/// region whose one term keeps it within a solid `S` named whole and nothing more — `solid({ p |
/// p in S })` — made the body whose stock is `S`, as `solid(S)` is: two spellings of one set, one
/// solid, its faces named and built as the body's.  Asked once the body rule has joined every
/// body (the elaborator's), since a region within `S`'s faces reads them as `S`'s other terms
/// leave it (its stratum, `faces::cached`): where `S` is made of `i` — a shell's cavity, within the
/// body it is then cut from (`std.rounds`'s `shell`) — the body of `S` would be made of itself,
/// and the set is that stratum, which no body of `S`'s says, so `i` stays the region.  `false`,
/// leaving `i` as it is, for any other set.
pub fn membership(sk: &mut Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    let [t] = &terms[..] else { return false };
    let Some((s, Cmp::Le)) = whole(t) else { return false };
    if s as usize == i || super::reaches(sk, s, i as u32) {
        return false;
    }
    sk.solids[i].def = SolidDef::Body { stock: s, on: Vec::new(), through: Vec::new(), bound: Vec::new() };
    true
}

/// **A body trimmed by sets that read no face** (#953): solid `i`, a region whose terms keep it
/// within one solid named whole or more (`p in hull`), outside any others named whole, and within
/// terms that read no face (`p in water`, a half-space) — the hull in water.  It is made the body
/// over those solids, kept in common with a region of the other terms, which is pushed as a solid
/// of the same name (as `Sketch::as_body` pushes a sweep's own stock), so its faces are named from
/// it with no step of their own: the hull's `immersed.low`, the waterplane's `immersed.water`.
/// It is pushed past the last solid, so the elaborator asks this once every solid the document
/// declares is built: between two, it would move every solid after it one on from where the
/// terms already read of them say they stand.  The region alone may be unbounded — a half-space is — and is bounded by the material it is
/// kept with (`kept_endless`), as a prism through everything is by what it is cut from.  `false`,
/// leaving `i` as it is, for any other set.
pub fn trimmed(sk: &mut Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { probe, terms }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    let (mut within, mut cut, mut rest) = (Vec::new(), Vec::new(), Vec::new());
    for t in terms {
        match whole(t) {
            Some((s, Cmp::Le)) => within.push(s),
            Some((s, _)) => cut.push(s),
            None if !super::faces::reads_faces(&t.shape)
                && !matches!(t.shape, RegionShape::Outside { .. }) => rest.push(t.clone()),
            None => return false,
        }
    }
    let Some((&stock, bound)) = within.split_first() else { return false };
    if rest.is_empty() {
        return false;
    }
    let mut bound = bound.to_vec();
    let half = sk.solids.len() as u32;
    bound.push(half);
    let region = SolidDef::Region { probe: *probe, terms: rest };
    sk.solids.push(crate::model::SolidE { material: None, def: region, ..sk.solids[i].clone() });
    sk.solids[i].def = SolidDef::Body { stock, on: Vec::new(), through: cut, bound };
    true
}

/// **Whether region solid `i` is a set of half-spaces kept in common with a body** (#953,
/// `trimmed`): every term an ordinate (`RegionShape::Plane`), and `i` in the set some body keeps
/// in common with it — bounded by that body's material, not by anything of its own, so read with
/// no end (`region::general`) and built over that material's box (`bounded`, `Node::Half`).
pub fn kept_half(sk: &Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    !terms.is_empty() && terms.iter().all(|t| matches!(t.shape, RegionShape::Plane { .. }))
        && in_common(sk, i)
}

/// Whether some body keeps solid `i` in common with it.
fn in_common(sk: &Sketch, i: usize) -> bool {
    sk.solids.iter().any(|s| matches!(&s.def,
        SolidDef::Body { bound, .. } if bound.contains(&(i as u32))))
}

/// **A body whose stock has no end stands on one of the solids it is kept within that has**
/// (#1911): `{ q | q in slot; q in plate }`, `slot` a prism through everything, is `{ q | q in
/// plate; q in slot }`, one set however it is written, and `plate` ends `slot` in both.  A tool
/// with no end is ended by the bodies it is applied to (`applied_to`), which a stock never is, so
/// solid `i`'s stock and the first of `bound` with an end change places, which common material
/// allows wherever nothing is in union with the stock but what reads the body's own faces, and so
/// acts after both (`faces::stratum`).  Any other body is left as it is, and a stock no solid ends
/// is refused.  One whose numbers the drawing is still to find (`Unsolved`) stands on what is known to
/// have an end, and ends a stock known to have none.
pub fn stock_ended(sk: &mut Sketch, i: usize) {
    let Some(SolidDef::Body { stock, on, bound, .. }) = sk.solids.get(i).map(|s| &s.def) else { return };
    let ended = |s: u32, unsolved| has_end(sk, s, unsolved, &|t| through(sk, t));
    if bound.is_empty() || ended(*stock, Unsolved::Open) {
        return;
    }
    let first = |unsolved| bound.iter().position(|&b| ended(b, unsolved));
    let known = first(Unsolved::Open);
    let Some(k) = known.or_else(|| first(Unsolved::Ended).filter(|_| !ended(*stock, Unsolved::Ended))) else { return };
    let [on, ..] = super::faces::stratum(sk, i, on.iter().copied(), []);
    if !on.is_empty() {
        return;
    }
    let SolidDef::Body { stock, bound, .. } = &mut sk.solids[i].def else { unreachable!("a body") };
    // the rest of them stand as they were written
    let ended = bound.remove(k);
    bound.insert(0, std::mem::replace(stock, ended));
}

/// **The tools through everything that nothing ends** (#737, #1911): a prism or a roll of no end
/// applied to no body (`applied_to`), or only to bodies of such tools — `{ q | q in slot; q in
/// other }`, each a prism through everything, ends neither, whichever is written first.  One a body
/// made of it would end is made of itself, which is another refusal's to say (`reaches`).  Asked before
/// the drawing is solved, so a set whose numbers it is still to find is no reason to refuse one.
pub fn unended(sk: &Sketch) -> Vec<usize> {
    let mut left: Vec<usize> = (0..sk.solids.len())
        .filter(|&i| through(sk, i) && !super::reaches(sk, i as u32, i as u32)).collect();
    loop {
        // one ended by a body may be what ends the next
        let ended: Vec<usize> = left.iter().copied().filter(|&t| {
            super::applied_to(sk, t).iter().any(|&b| has_end(sk, b, Unsolved::Ended, &|o| left.contains(&o)))
        }).collect();
        if ended.is_empty() {
            return left;
        }
        left.retain(|t| !ended.contains(t));
    }
}

/// Whether solid `i` is a prism or a roll through everything, whose end is its bodies'.
fn through(sk: &Sketch, i: usize) -> bool {
    matches!(sk.solids[i].def, SolidDef::Through { .. } | SolidDef::Swept { roll: Roll::Through, .. })
}

/// What a set is taken for whose terms may close it or not, by a number the drawing is still to find: a
/// cylinder's planes, where a point stated on one sets how far off it stands.
#[derive(Clone, Copy, PartialEq)]
enum Unsolved { Open, Ended }

/// Whether anything solid `i` is made of or kept within has an end of its own: what is neither a
/// tool `none` says has none nor a set its terms do not close (`open`), `unsolved` one they are not
/// yet known to.  What reads a body's own faces ends nothing, being made of the body.
fn has_end(sk: &Sketch, i: u32, unsolved: Unsolved, none: &dyn Fn(usize) -> bool) -> bool {
    let (mut pending, mut seen) = (vec![i], std::collections::BTreeSet::new());
    while let Some(i) = pending.pop().filter(|&i| (i as usize) < sk.solids.len()) {
        if !seen.insert(i) || none(i as usize) {
            continue;
        }
        let def = &sk.solids[i as usize].def;
        if let Some((source, _)) = super::document::copied(def) {
            pending.push(source);
            continue;
        }
        match def {
            SolidDef::Body { stock, on, bound, .. } => {
                let [on, ..] = super::faces::stratum(sk, i as usize, on.iter().copied(), []);
                pending.extend(std::iter::once(*stock).chain(on).chain(bound.iter().copied()));
            }
            SolidDef::Region { terms, .. } => match terms.iter().map(whole).collect::<Option<Vec<_>>>() {
                // a Boolean of solids named whole, not yet read as the body it is (`membership`)
                Some(of) => pending.extend(of.iter().filter(|(_, c)| *c == Cmp::Le).map(|(s, _)| *s)),
                None if open(sk, terms) =>
                    if unsolved == Unsolved::Ended && terms.iter().any(|t| t.stood(sk).is_err()) { return true },
                None => return true,
            },
            _ => return true,
        }
    }
    false
}

/// **Whether region solid `i` is ended by the body it is kept in common with, and by nothing of
/// its own** (#953, #1870): a set of half-spaces (`kept_half`), or one of half-spaces, balls,
/// cylinders and cones, a cone grown or shrunk too (#1896; a ball's and a cylinder's offset is its
/// radius moved), within them or outside, that they do not close (`region::closes`) — a
/// ring outside a cylinder.  Read with no end (`region::general`) and built over that body's
/// material (`bounded::kept`).  One its own terms close is the region it is, kept in common as
/// any solid is.
pub fn kept_endless(sk: &Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    kept_half(sk, i) || in_common(sk, i) && open(sk, terms)
}

/// Whether `terms` are half-spaces, balls, cylinders and cones that close no region.
fn open(sk: &Sketch, terms: &[RegionTerm]) -> bool {
    !terms.is_empty() && terms.iter().all(|t| match t.shape {
        RegionShape::Plane { .. } | RegionShape::Cone { .. } => true,
        RegionShape::Ball { .. } | RegionShape::Cylinder { .. } => t.grow.is_none(),
        _ => false,
    }) && !super::region::closes(sk, terms)
}

/// **A revolution**: a face's patch swept by a turn about a line in its plane, over an interval
/// of the roll one end of which is nothing — turned `sweep` from where it is drawn, the way the
/// interval runs (`sense: cw` for one below nothing).
fn revolution(Turned { face, axis, ends, .. }: Turned) -> Option<SolidDef> {
    use std::f64::consts::TAU;
    let (sweep, sense) = crate::model::turn_between(ends[0], ends[1])?;
    if sweep > TAU {
        return None;
    }
    let sweep = if sweep == TAU { Extent::whole() } else { Extent::at(sweep) };
    Some(SolidDef::Revolve { face, axis, sweep, sense })
}

/// A face turned about a line or an axis in its plane between two angles, wherever they are: the
/// angles from where it is drawn (radians, right-handed about the axis), and how far it turns a
/// radian of the roll its region's interval is stated in.
pub struct Turned {
    pub face: u32,
    pub axis: EntRef,
    pub ends: [f64; 2],
    pub ratio: f64,
}

/// **Region solid `i` as a turn that starts off its face** (#747, #162 F6): `Revolution(f, about:
/// ax, from: 10deg, to: 60deg)`, no sweep of the evaluator's, so it stays the region it is; read
/// here for the handles its two ends are sized by.  `None` for any other solid.
pub fn turned(sk: &Sketch, i: usize) -> Option<Turned> {
    match &sk.solids.get(i)?.def {
        SolidDef::Region { terms, .. } => turned_face(sk, terms),
        _ => None,
    }
}

fn turned_face(sk: &Sketch, terms: &[RegionTerm]) -> Option<Turned> {
    let [t] = terms else { return None };
    let RegionShape::Swept { motion, roll, face } = t.shape else { return None };
    if !held(t) {
        return None;
    }
    let (axis, a, d, ratio) = turn_of(sk, motion)?;
    let f = sk.faces.get(face as usize)?;
    let b = match f.plane { Some(p) => sk.basis(p as usize), None => crate::plane::Basis::page() };
    if !lies_in(&b, a, d) {
        return None;
    }
    // a line turned about lies in the face's own plane as drawn, as `about:` held it
    if axis.kind == EntKind::Line {
        let l = sk.lines.get(axis.i())?;
        if [l.p1, l.p2].iter().any(|&p| sk.plane_of(p as usize).map(|x| x as u32) != f.plane) {
            return None;
        }
    }
    Some(Turned { face, axis, ends: roll.map(|r| ratio * r), ratio })
}

/// **An ordinate along an axis square to the section's plane is one along its normal** (#310):
/// `std.origin distance(>= -52mm, along: std.y) p` beside `p`'s section on the front plane, whose
/// normal runs against y, bounds the same points as an ordinate of at most 52 along that normal —
/// so it is written as that one, and a set saying a prism by a world's axis is recognised as the
/// prism it is.  Only where nothing the two read can move: the axis, the point it is measured from
/// and the section's plane all held, and the number stated.  Any other stays as written, and
/// `None` where none is rewritten.
fn along_the_normal(sk: &Sketch, terms: &[RegionTerm]) -> Option<Vec<RegionTerm>> {
    let face = terms.iter().find_map(|t| match t.shape {
        RegionShape::Section { face } if t.cmp == Cmp::Le => Some(face),
        _ => None,
    })?;
    let (frame, origin) = face_plane(sk, face).filter(|&(f, _)| sk.plane_fixed(f))?;
    let mut out = terms.to_vec();
    let mut any = false;
    let (n, at) = (sk.basis(frame).normal(), sk.world_point(origin as usize));
    for t in &mut out {
        let RegionShape::Plane { along, from, sign } = t.shape else { continue };
        let from = from as usize;
        let held = sk.direction_held(along) && sk.point_held(from) && sk.points[from].chart.is_none()
            && sk.plane_of(from).is_none_or(|v| sk.plane_fixed(v));
        let (Some(v), Some(d), true) = (stated(t), t.shape.normal(sk), held) else { continue };
        let along_n = crate::space::dot(d, n);
        if (along_n.abs() - 1.0).abs() > 1e-12 {
            continue;
        }
        // where the ordinate is counted from, along the normal from the plane
        let c = crate::space::dot(crate::space::sub(sk.world_point(from), at), n);
        let (lo, hi, cmp) = if along_n * sign > 0.0 {
            (c + v, t.hi.map(|h| c + h), t.cmp)
        } else {
            match (t.cmp, t.hi) {
                (Cmp::In, Some(h)) => (c - h, Some(c - v), Cmp::In),
                (Cmp::Ge, _) => (c - v, None, Cmp::Le),
                (Cmp::Le, _) => (c - v, None, Cmp::Ge),
                (Cmp::In, None) => continue,
            }
        };
        t.lo.c = lo;
        t.hi = hi;
        t.cmp = cmp;
        t.shape = RegionShape::Plane { along: EntRef::frame(frame), from: origin, sign: 1.0 };
        any = true;
    }
    any.then_some(out)
}

/// **The rule's names written on a region's terms** (#765), for the region no entry here
/// recognises: a section's term, or a draft's lean's, named by its face's edge where the face is
/// one edge and no hole (a circle), and an ordinate along that face's plane `near` where it bounds
/// the points from above and `far` from below — so every reader of the region's faces (its paths,
/// the field, a meridian, the exact solid) names them as a prism's, as a countersink's cone is.
/// Called once the ordinates are along the planes (`program::solids::build`'s `face_planes`).
pub fn name_terms(sk: &Sketch, terms: &mut [RegionTerm]) {
    let face_of = |t: &RegionTerm| match &t.shape {
        RegionShape::Section { face } if t.cmp == Cmp::Le => Some(*face),
        RegionShape::Measured { of } => lean(of).map(|(f, _, _)| f),
        _ => None,
    };
    let planes: Vec<EntRef> = terms.iter().filter_map(face_of)
        .filter_map(|f| face_plane(sk, f).map(|(p, _)| EntRef::frame(p))).collect();
    for t in terms.iter_mut() {
        if let Some(f) = face_of(t).and_then(|f| sk.faces.get(f as usize)) {
            if let ([edge], true) = (f.edge_names.as_slice(), f.holes.is_empty()) {
                if !edge.is_empty() {
                    t.name = edge.clone();
                }
            }
        } else if let RegionShape::Plane { along, sign, .. } = t.shape {
            if t.cmp != Cmp::In && planes.contains(&along) {
                t.name = if (t.cmp == Cmp::Le) == (sign > 0.0) { "near" } else { "far" }.into();
            }
        }
    }
}

/// Whether a term holds where its shape is at most nothing, stated: the one way a set is applied to
/// a region's point (`p in sec at(…) t`).
pub(crate) fn held(t: &RegionTerm) -> bool {
    t.cmp == Cmp::Le && t.hi.is_none() && stated(t) == Some(0.0)
}

/// A stated number of a term, its `lo`, where nothing grows it.
fn stated(t: &RegionTerm) -> Option<f64> {
    (t.unmoved() && t.lo.free.is_none()).then_some(t.lo.c)
}

/// The face plane's frame and the frame's origin point, where the face is drawn in a plane.
pub fn face_plane(sk: &Sketch, face: u32) -> Option<(usize, u32)> {
    let p = sk.faces.get(face as usize)?.plane? as usize;
    let origin = sk.frames.get(p)?.chart.as_ref()?.origin;
    Some((p, origin))
}

/// **What the terms say, each a fact of the table's** (`solid::says`): a section, an ordinate
/// along its plane's normal from its origin, a draft's lean — over the face's own plane — and a
/// face turned.  `None` where a term says anything else, or a number that is not stated.
fn gathered(sk: &Sketch, terms: &[RegionTerm]) -> Option<Says<u32, f64, Turned>> {
    let mut says = Says::default();
    // the face an ordinate or a lean is over: the section's, or the lean's
    let face = terms.iter().find_map(|t| match &t.shape {
        RegionShape::Section { face } => Some(*face),
        RegionShape::Measured { of } => lean(of).map(|(f, ..)| f),
        _ => None,
    });
    for t in terms {
        match &t.shape {
            RegionShape::Section { face } if t.cmp == Cmp::Le && t.hi.is_none() => {
                (stated(t)? == 0.0).then_some(())?;
                says.within(*face)?;
            }
            RegionShape::Plane { along, from, sign } => {
                let face = face?;
                let (frame, origin) = face_plane(sk, face)?;
                if *along != EntRef::frame(frame) || *from != origin || *sign != 1.0 {
                    return None;
                }
                let v = stated(t)?;
                match t.cmp {
                    Cmp::Ge => says.between(face, Some(v), None)?,
                    Cmp::Le => says.between(face, None, Some(v))?,
                    Cmp::In => says.between(face, Some(v), Some(t.hi?))?,
                }
            }
            RegionShape::Measured { of } if t.cmp == Cmp::Ge => {
                let (f, k, plane) = lean(of)?;
                // the drawn plane a lean is measured from is the face's own
                if stated(t)? != 0.0 || plane != EntRef::frame(face_plane(sk, f)?.0) {
                    return None;
                }
                once(&mut says.lean, (f, k))?;
            }
            RegionShape::Swept { .. } => {
                once(&mut says.turn, turned_face(sk, std::slice::from_ref(t))?)?;
            }
            _ => return None,
        }
    }
    Some(says)
}

/// **The sweep of a face the terms say**: a prism between two ordinates along its section's normal
/// — drafted, its section at each ordinate its own moved in by the ordinate's size times the
/// draft's tangent — one through everything (#746), or a revolution.
fn swept(sk: &Sketch, terms: &[RegionTerm]) -> Option<SolidDef> {
    match gathered(sk, terms)?.shape()? {
        Shape::Through(face) => Some(SolidDef::Through { face }),
        Shape::Turn(t) => revolution(t),
        Shape::Prism { face, from, to, draft, sectioned } => {
            if sectioned && draft.is_some_and(|k| k < 0.0) {
                return None;
            }
            let draft = draft.and_then(|k| {
                // the angle as a draughtsman states it, to a billionth of a degree
                let degrees = (k.datan().to_degrees() * 1e9).round() / 1e9;
                (degrees != 0.0).then(|| Extent {
                    text: format!("{}deg", crate::vocab::num(degrees)),
                    value: degrees.to_radians(),
                })
            });
            (from < to).then(|| SolidDef::Prism { face, from: Extent::at(from), to: Extent::at(to),
                                                  draft })
        }
    }
}

/// **A draft's lean**, `distance(p, beyond) − distance(p, within) ≥ k · distance(p, P)` over
/// `beyond := { q | q outside sec }`, `within := { q | q inside sec }` and `sec`'s plane `P`: the
/// face and `k`, the draft's tangent — the signed distance into the section at least `k` times
/// the ordinate's size.  `None` for any other sum.
pub(crate) fn lean(of: &[(crate::model::Target, f64)]) -> Option<(u32, f64, EntRef)> {
    use crate::model::Target;
    let mut face = None;
    let (mut out, mut into, mut plane) = (None, None, None);
    for (t, c) in of {
        match t {
            Target::Set { terms, .. } => {
                let [s] = terms.as_slice() else { return None };
                let RegionShape::Section { face: f } = s.shape else { return None };
                if s.hi.is_some() || stated(s)? != 0.0 || face.replace(f).is_some_and(|g| g != f) {
                    return None;
                }
                let slot = match s.cmp { Cmp::Ge => &mut out, Cmp::Le => &mut into, Cmp::In => return None };
                if slot.replace(*c).is_some() {
                    return None;
                }
            }
            Target::Ent(e) if e.kind == EntKind::Frame => {
                if plane.replace((*e, *c)).is_some() {
                    return None;
                }
            }
            _ => return None,
        }
    }
    let (a, b, (e, c)) = (out?, into?, plane?);
    (a > 0.0 && b == -a).then(|| (face.expect("a set"), -c / a, e))
}

/// **A turn**: motion `m` as a rotation about a fixed line with no advance — the line it turns
/// about as an entity (a drawn line, or a frame's axis), a point of it and its unit direction in
/// space, and its ratio (radians turned a radian of the roll).  `None` for any other motion.
pub fn turn_of(sk: &Sketch, m: u32) -> Option<(EntRef, [f64; 3], [f64; 3], f64)> {
    use crate::model::MotionDef;
    let node = sk.motions.get(m as usize)?;
    match node.def {
        MotionDef::Rotation { axis, .. } => {
            let (ratio, advance) = node.rotation(sk).ok()?;
            let l = sk.lines.get(axis as usize)?;
            let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
            let d = crate::space::normalised(crate::space::sub(b, a))?;
            (advance == 0.0).then_some((EntRef::line(axis as usize), a, d, ratio))
        }
        MotionDef::Joint { axis, ratio, advance } => {
            let x = sk.axes.get(axis as usize)?;
            let a = x.a.map(|q| sk.params[q as usize].value);
            let d = crate::space::normalised(x.d.map(|q| sk.params[q as usize].value))?;
            (advance == 0.0).then_some((EntRef::new(EntKind::Axis, axis as usize), a, d, ratio))
        }
        _ => None,
    }
}

/// Whether the line through `a` along the unit `d` lies in the plane of `b`, to the solve's
/// acceptance at the plane's reach.
pub fn lies_in(b: &crate::plane::Basis, a: [f64; 3], d: [f64; 3]) -> bool {
    use crate::space::{dot, norm, sub};
    let n = b.normal();
    let reach = 1.0 + norm(sub(a, b.o));
    dot(n, d).abs() < 1e-9 && dot(n, sub(a, b.o)).abs() < 1e-9 * reach
}
