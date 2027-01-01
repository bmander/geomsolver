//! **A body grown, built exactly** (`std.rounds.Grown`): a region solid read in general position
//! whose one term bounds the distance from a body's material, `{ p | distance(p, within) <= d }`
//! with `within := { c | c inside B }`, is every point within `d` of `B`.  This module recognises
//! that region by what its terms say — never by the word that wrote it — and hands its
//! construction to the kernel's own offset (`brep::offset::grown`, the recipe's `offset` node):
//! each face's sweep `d` out along its normal, a tube about each convex edge and a ball about each
//! convex corner, united with the body, whatever surfaces its faces lie on.  Every face of it is
//! called what the term's set is.
//!
//! What it builds stands only where the region's own field agrees with it (`gate`), as every
//! exact construction does.  Refused by name, and read by the field: the reach of only some of a
//! body's faces, a body whose faces another solid reads (a round), and what the kernel's offset
//! refuses, in its words.
use crate::brep::recipe::{Names, Node, Offset, Writer};
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target};
use crate::vocab::Cmp;
use super::faces::BodyFaces;
use std::rc::Rc;

/// A body grown: the solid grown, by how much (model units), and what its faces are called.
#[derive(Clone, Debug)]
pub struct Grown {
    body: u32,
    d: f64,
    /// What its faces are called: the term's set.
    name: String,
    /// The body's boundary as its faces are read, given in place of its node where that node would
    /// be made from the body grown: a tool through everything that cuts both is ended by the one
    /// grown, and cuts the one it is grown from (#1904).
    given: Option<std::sync::Arc<BodyFaces>>,
}

impl Grown {
    /// The recipe's node, written by `w`: `offset`, the body's own node grown by the reach.
    pub fn node(&self, w: &Writer) -> Node {
        Node::Offset {
            body: Box::new(match &self.given {
                Some(faces) => Node::Given(faces.given(w)),
                None => Node::unmoved(self.body as i64),
            }),
            by: Offset::Grown { d: w.length(self.d) },
            names: Names::Every(self.name.clone()),
        }
    }

    /// The solid it is grown from, whose recipe node its own reads; none where its boundary is given.
    pub fn body(&self) -> Option<u32> { self.given.is_none().then_some(self.body) }
}

/// The body region solid `solid` is within reach of, and the reach, where it is that region: one
/// term, the distance from a set whose one term is the inside of a body's faces, at most a stated
/// number with no offset.
fn recognised(sk: &Sketch, solid: usize) -> Option<(&FaceRef, &RegionTerm)> {
    let SolidDef::Region { terms, .. } = &sk.solids.get(solid)?.def else { return None };
    let [t] = &terms[..] else { return None };
    let RegionShape::Measured { of } = &t.shape else { return None };
    let [(Target::Set { terms: inner, .. }, c)] = &of[..] else { return None };
    if *c != 1.0 || t.cmp != Cmp::Le || t.hi.is_some() || !t.unmoved() {
        return None;
    }
    let [s] = &inner[..] else { return None };
    let RegionShape::FaceSide { face } = &s.shape else { return None };
    let at_nothing = s.lo.free.is_none() && s.lo.c == 0.0;
    (s.cmp == Cmp::Le && s.hi.is_none() && s.unmoved() && at_nothing && !face.surface && !face.smooth)
        .then_some((face, t))
}

/// Region solid `solid` built as its body grown, where it is that region (`None` otherwise): the
/// construction, or why it stands not.  Remembered against `solid::reads` (`Caches::grown`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Grown>, String>> {
    let (face, t) = recognised(sk, solid)?;
    sk.caches.grown.get_or(solid, super::MemoKey::of(sk, solid), || {
        Some(construction(sk, solid, face, t).and_then(|(g, body)| {
            gate(sk, solid, &g, &body)?;
            Ok(Rc::new(g))
        }))
    })
}

/// The body `face` names grown by `t`'s reach, the region `solid`, and the faces of the body it is
/// grown from.
fn construction(sk: &Sketch, solid: usize, face: &FaceRef, t: &RegionTerm)
    -> Result<(Grown, std::sync::Arc<BodyFaces>), String> {
    let d = t.lo.read(sk).ok_or("its reach reads an unknown nothing determines")?;
    if !(d > 0.0) {
        return Err("a body grown by nothing is the body itself".to_string());
    }
    let mut read = Vec::new();
    let reading = super::faces::reading(sk, face, &mut read)?;
    if reading.faces.len() != reading.body.brep().0.faces().len() {
        return Err("within reach of only some of a body's faces is read by the field".to_string());
    }
    let body = face.solid as usize;
    // the faces it is grown from are the body's own, as its recipe node builds it
    if !super::faces::stratum_is_whole(sk, body) {
        return Err("a body grown whose faces a term of it reads (a round) is read by the field".to_string());
    }
    let given = super::document::made_from(sk, body as u32, solid as u32).then(|| reading.body.clone());
    Ok((Grown { body: body as u32, d, name: t.name.clone(), given }, reading.body))
}

/// **The gate**, as the other constructions': the body grown stands only where the region's own
/// field agrees with it — built from the body's boundary as its faces read it.
fn gate(sk: &Sketch, solid: usize, g: &Grown, body: &BodyFaces) -> Result<(), String> {
    super::agreement::gate_over(sk, solid, body, g.body as i64, |w| g.node(w))
}
