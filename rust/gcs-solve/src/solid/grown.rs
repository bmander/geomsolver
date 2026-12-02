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
use crate::brep::recipe::{Node, Offset, Writer};
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target};
use crate::vocab::Cmp;
use super::faces::BodyFaces;
use std::rc::Rc;

#[allow(unused_imports)]
use crate::fmath::Det;

type V = [f64; 3];

/// A body grown: the solid grown, by how much (model units), and what its faces are called.
#[derive(Clone, Debug)]
pub struct Grown {
    body: u32,
    d: f64,
    /// What its faces are called: the term's set.
    name: String,
}

/// The identity, row-major 3x4: a recipe node standing for a node built before it, unmoved.
const IDENTITY: [f64; 12] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];

impl Grown {
    /// The recipe's node, written by `w`: `offset`, the body's own node grown by the reach.
    pub fn node(&self, w: &Writer) -> Result<Node, String> {
        Ok(Node::Offset {
            body: Box::new(Node::Placed { source: self.body as i64, matrix: IDENTITY }),
            by: Offset::Grown { d: w.length(self.d) },
            every: Some(self.name.clone()),
            joins: String::new(),
        })
    }

    /// The solid it is grown from, whose recipe node its own reads.
    pub fn body(&self) -> Option<u32> { Some(self.body) }
}

/// The body region solid `solid` is within reach of, and the reach, where it is that region: one
/// term, the distance from a set whose one term is the inside of a body's faces, at most a stated
/// number with no offset.
fn recognised(sk: &Sketch, solid: usize) -> Option<(&FaceRef, &RegionTerm)> {
    let SolidDef::Region { terms, .. } = &sk.solids.get(solid)?.def else { return None };
    let [t] = &terms[..] else { return None };
    let RegionShape::Measured { of } = &t.shape else { return None };
    let [(Target::Set { terms: inner, .. }, c)] = &of[..] else { return None };
    if *c != 1.0 || t.cmp != Cmp::Le || t.hi.is_some() || t.grow.is_some() {
        return None;
    }
    let [s] = &inner[..] else { return None };
    let RegionShape::FaceSide { face } = &s.shape else { return None };
    let at_nothing = s.lo.free.is_none() && s.lo.c == 0.0;
    (s.cmp == Cmp::Le && s.hi.is_none() && s.grow.is_none() && at_nothing && !face.surface && !face.smooth)
        .then_some((face, t))
}

/// Region solid `solid` built as its body grown, where it is that region (`None` otherwise): the
/// construction, or why it stands not.  Remembered against `solid::reads` (`Caches::grown`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Grown>, String>> {
    let (face, t) = recognised(sk, solid)?;
    sk.caches.grown.get_or(solid, super::MemoKey::of(sk, solid), || {
        Some(construction(sk, face, t).and_then(|(g, body)| {
            gate(sk, solid, &g, &body)?;
            Ok(Rc::new(g))
        }))
    })
}

/// The body `face` names grown by `t`'s reach, and the faces of the body it is grown from.
fn construction(sk: &Sketch, face: &FaceRef, t: &RegionTerm)
    -> Result<(Grown, std::sync::Arc<BodyFaces>), String> {
    let d = t.lo.read(sk).ok_or("its reach reads an unknown nothing determines")?;
    if !(d > 0.0) {
        return Err("a body grown by nothing is the body itself".to_string());
    }
    let mut read = Vec::new();
    let reading = super::faces::reading(sk, face, &mut read)?;
    if reading.faces.len() != reading.body.brep().0.faces.len() {
        return Err("within reach of only some of a body's faces is read by the field".to_string());
    }
    let body = face.solid as usize;
    // the faces it is grown from are the body's own, as its recipe node builds it
    if !super::faces::stratum_is_whole(sk, body) {
        return Err("a body grown whose faces a term of it reads (a round) is read by the field".to_string());
    }
    Ok((Grown { body: body as u32, d, name: t.name.clone() }, reading.body))
}

/// **The gate**, as the other constructions': the body grown stands only where the region's own
/// field agrees with it — built from the body's boundary as its faces read it.
fn gate(sk: &Sketch, solid: usize, g: &Grown, body: &BodyFaces) -> Result<(), String> {
    let (b, mm, origin) = body.brep();
    let w = Writer::about(mm, origin.map(|x| x * mm));
    let built = std::collections::BTreeMap::from([(g.body as i64, b.clone())]);
    let brep = crate::brep::recipe::node(&g.node(&w)?, &built)?;
    let field = super::MaterialField::read(sk, solid, super::cad::AXIS_TOLERANCE)?;
    let back = |p: V| body.back(p);
    super::agreement::gate(&field, &brep, Some((&back, mm)), "its exact construction disagrees with the field")
}
