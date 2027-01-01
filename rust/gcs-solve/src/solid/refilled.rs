//! **A union joined after the cuts, filling one** (#993, W124): a term that reads the body's own
//! faces acts on the body the others make (`faces::stratum`, rounds.md), so `raised union part`,
//! `raised` drawn over `part.low.near`, is joined after `drill cut part` has cut — and where the
//! two share space, the hole is filled there.  Drawn over `low.near`, it is cut like the rest.
//!
//! **What is said.**  A union of the body's stratum's late ones that shares material with one of
//! the body's cuts, and reads none of that cut's faces: one that does (`p not in part.drill.wall`,
//! the hole taken out) fills it by what it says.  A round's own fill (`lowering::face_name`) is not
//! said: it is made of the edge the cut left.  Whether the body had material there before the cut is
//! not asked: a boss raised over a drilled face covers the hole, though the drill took nothing of it.
//!
//! **What it costs.**  Nothing for a body with no such union or no cut.  Else, for each cut whose
//! box meets the union's: a vertex, or the middle of an edge, of one strictly inside the other
//! settles it; where none is, the arrangement of the two alone.  The body is never built for it.

use super::*;
use crate::brep::boolean::{arrangement, members, overlap};
use crate::brep::geom::Rigid;
use crate::brep::query::{Located, Place};
use crate::brep::topo::{Brep, EdgeCurve};
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target};
use std::collections::BTreeSet;

/// Late union `union` of body `body` (solid indices) and the body's cuts it fills.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Refilled {
    pub body: usize,
    pub union: usize,
    pub cuts: Vec<usize>,
}

/// The faces of `body` a region's terms read, each by its path from it.
fn paths(terms: &[RegionTerm], body: usize, out: &mut BTreeSet<String>) {
    fn target(t: &Target, body: usize, out: &mut BTreeSet<String>) {
        match t {
            Target::Face(f) => face(f, body, out),
            Target::Set { terms, .. } => paths(terms, body, out),
            Target::Ent(_) => {}
        }
    }
    fn face(f: &FaceRef, body: usize, out: &mut BTreeSet<String>) {
        if f.solid as usize == body {
            out.extend(f.path.paths().iter().map(|p| p.join(".")));
        }
    }
    for t in terms {
        match &t.shape {
            RegionShape::FaceSide { face: f } => face(f, body, out),
            RegionShape::Angle { a, b } => { face(a, body, out); face(b, body, out); }
            RegionShape::Measured { of } => of.iter().for_each(|(t, _)| target(t, body, out)),
            RegionShape::Ends { edge: t } | RegionShape::Reach { edge: t } | RegionShape::Outside { set: t } => target(t, body, out),
            RegionShape::Join { of } => of.iter().for_each(|t| target(t, body, out)),
            _ => {}
        }
    }
}

/// Whether dotted path `path` is `of`, or goes on from it.
fn under(path: &str, of: &str) -> bool {
    of.is_empty() || path.strip_prefix(of).is_some_and(|rest| rest.is_empty() || rest.starts_with('.'))
}

/// Whether `a` and `b` share material: some point strictly inside both.
fn share(a: &Brep, b: &Brep) -> Result<bool, String> {
    let tol = crate::brep::geom::tolerance_over(a.size().max(b.size()), 0.0);
    if !overlap(&a.bounds(), &b.bounds(), tol) {
        return Ok(false);
    }
    let within = |x: &Brep, y: &Brep| {
        let y = Located::new(y, tol);
        let middles = x.edges().iter().filter_map(|e| match &e.curve {
            EdgeCurve::Curve(c) => Some(c.point((e.t[0] + e.t[1]) / 2.0)),
            _ => None,
        });
        x.vertices().iter().map(|v| v.p).chain(middles).any(|p| y.solid_place(p) == Place::In)
    };
    if within(a, b) || within(b, a) {
        return Ok(true);
    }
    let of = [a, b];
    let cells = members(&arrangement(&of, tol)?, &of, tol)?;
    Ok(cells.iter().skip(1).any(|m| m[0] && m[1]))
}

/// The late unions of body `body` that fill what its cuts take (`Refilled`), in the order its
/// unions are listed.  Refused where a solid asked of is not built exactly: its own refusal is
/// said where it is built.
#[inline]
pub fn refilled(sk: &Sketch, body: usize) -> Result<Vec<Refilled>, String> {
    if !super::EVALUATES {
        return Err(super::UNEVALUATED.into());
    }
    let SolidDef::Body { on, through, .. } = &sk.solids[body].def else { return Ok(Vec::new()) };
    if on.is_empty() || through.is_empty() {
        return Ok(Vec::new());
    }
    let [_, cuts, late, _] = faces::stratum(sk, body, on.iter().copied(), through.iter().copied());
    let mut out = Vec::new();
    for u in late {
        let SolidDef::Region { terms, .. } = &sk.solids[u as usize].def else { continue };
        if cuts.is_empty() || lowering::face_name(sk, terms).is_some() {
            continue;
        }
        let mut read = BTreeSet::new();
        paths(terms, body, &mut read);
        let made: Vec<u32> = document::operand_primitives(sk, body).into_values()
            .filter(|(route, _)| read.iter().any(|path| under(path, route) || under(route, path)))
            .map(|(_, p)| p).collect();
        let mut filled = Vec::new();
        let mut fill = None;
        for &c in &cuts {
            if made.iter().any(|&p| p == c || document::reaches(sk, c, p)) {
                continue;
            }
            let u = match &fill { Some(b) => b, None => fill.insert(sk.exact_solid(u as usize)?) };
            let cut = sk.exact_solid(c as usize)?;
            // each built about its own origin: the cut moved to the union's
            let by = std::array::from_fn(|k| (cut.origin[k] - u.origin[k]) * cut.mm);
            if share(&u.brep, &cut.brep.moved(&Rigid { t: by, ..Rigid::identity() }))? {
                filled.push(c as usize);
            }
        }
        if !filled.is_empty() {
            out.push(Refilled { body, union: u as usize, cuts: filled });
        }
    }
    Ok(out)
}
