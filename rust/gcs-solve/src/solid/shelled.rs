//! **A body shelled, built exactly** (`std.rounds`' `shell`): the word cuts from a body its
//! cavity, the points within the body at least `t` from each of its faces not left open — `{ c |
//! c inside B }` with each kept face's wall `{ p | p distance(<= t) w }` cut from it, or, every
//! face closed, the one region `{ p | p inside B; distance(p, beyond) >= t }`, which is `B` shrunk
//! by `t` (`std.rounds.Grown` for a negative reach says the same set, and is the same cavity).
//! This module recognises that cavity by what its sets say — never by the word that wrote them —
//! and hands its construction to the kernel's own offset (`brep::offset::hollow`, the recipe's
//! `offset` node): the body as its other terms make it (its stratum), less what lies within `t`
//! of each face kept — each face's sweep `t` in along its normal, a tube within each concave edge
//! and a ball within each concave corner — whatever surfaces its faces lie on.  The faces left
//! open are named to the kernel by a point well inside each (`brep::query::face_points`), so the
//! build finds them whatever order its faces stand in.  Each face of the cavity a wall moves to is
//! called what the face it lines is called (`.cavity.south`), and each a join makes `round`.
//!
//! What it builds stands only where the cavity's own field agrees with it (`gate`), as every
//! exact construction does.  Refused by name, and read by the field: walls of several thicknesses,
//! a body whose faces another of its terms reads as well (a round, a second shell), and what the
//! kernel's offset refuses, in its words.
use crate::brep::recipe::{Names, Node, Offset, Writer};
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target, TermNumber};
use crate::vocab::Cmp;
use super::faces::BodyFaces;
use std::rc::Rc;

type V = [f64; 3];

/// A shell's cavity built (model units): the body it is the hollow of, as its other terms make it;
/// the walls' thickness; and a point well inside each face left open.
#[derive(Clone, Debug)]
pub struct Shelled {
    stratum: Stratum,
    t: f64,
    open: Vec<V>,
}

/// What the body hollowed is made of: a body's terms but those reading its faces, or a solid of
/// its own (a prism shrunk); or its boundary as those make it, given where one of them would be
/// made from the hollow — a tool through everything that cuts the body, and is ended by what the
/// hollow is material of (#1904).
#[derive(Clone, Debug)]
enum Stratum {
    Terms { stock: u32, on: Vec<u32>, cut: Vec<u32>, bound: Vec<u32> },
    Solid(u32),
    Given(std::sync::Arc<BodyFaces>),
}

impl Shelled {
    /// The recipe's node, written by `w`: `offset`, the hollow of the body as its other terms
    /// make it.
    pub fn node(&self, w: &Writer) -> Node {
        let stratum = match &self.stratum {
            Stratum::Terms { stock, on, cut, bound } => Node::Body(super::cad::body_terms(*stock, on, cut, bound)),
            &Stratum::Solid(s) => Node::unmoved(s as i64),
            Stratum::Given(faces) => Node::Given(faces.given(w)),
        };
        self.hollow(stratum, w)
    }

    /// The hollow of the body `stratum` stands for, written by `w`.
    fn hollow(&self, stratum: Node, w: &Writer) -> Node {
        Node::Offset {
            body: Box::new(stratum),
            by: Offset::Hollow { t: w.length(self.t), open: self.open.iter().map(|&p| w.point(p)).collect() },
            names: Names::ByFace { joins: JOINS.to_string() },
        }
    }

    /// The solids whose recipe nodes its own reads: the body's other terms, or the solid shrunk; none
    /// where its boundary is given.
    pub fn reads(&self) -> Vec<u32> {
        match &self.stratum {
            Stratum::Terms { stock, on, cut, bound } => std::iter::once(*stock).chain(on.iter().copied())
                .chain(cut.iter().copied()).chain(bound.iter().copied()).collect(),
            &Stratum::Solid(s) => vec![s],
            Stratum::Given(_) => Vec::new(),
        }
    }
}

/// Which of the faces `body` stay shut: those `kept` names, or every one where it is `None`.
fn shut(body: &BodyFaces, kept: Option<&[FaceRef]>) -> Vec<bool> {
    let Some(refs) = kept else { return vec![true; body.paths().len()] };
    let mut shut = vec![false; body.paths().len()];
    for i in refs.iter().flat_map(|f| body.faces(f)) {
        shut[i] = true;
    }
    shut
}

/// What a cavity's sets say: the body it is within, its thickness (each wall's, or the region's
/// bound), the faces kept (none named where every face is), and the solids it is made of.
struct Recognised {
    body: u32,
    thickness: Vec<TermNumber>,
    kept: Option<Vec<FaceRef>>,
    under: Vec<u32>,
}

/// The body whose material `t` bounds, the inside of every face of it (`Le`) or the outside
/// (`Ge`) at nothing: `{ c | c inside B }`'s term, or `{ c | c outside B }`'s.
fn whole(t: &RegionTerm, cmp: Cmp) -> Option<u32> {
    let RegionShape::FaceSide { face } = &t.shape else { return None };
    let at_nothing = t.lo.free.is_none() && t.lo.c == 0.0;
    (t.cmp == cmp && at_nothing && t.hi.is_none() && t.unmoved() && face.path.is_whole() && !face.surface
        && !face.smooth).then_some(face.solid)
}

/// Solid `solid` read as a shell's cavity, where it is one: open, the region within a body's
/// faces with each kept face's wall cut from it; closed, the region within them at least the
/// thickness from what is outside.
fn recognised(sk: &Sketch, solid: usize) -> Option<Recognised> {
    match &sk.solids.get(solid)?.def {
        SolidDef::Body { stock, on, through, bound } if on.is_empty() && bound.is_empty() && !through.is_empty() => {
            let SolidDef::Region { terms, .. } = &sk.solids.get(*stock as usize)?.def else { return None };
            let [inside] = &terms[..] else { return None };
            let body = whole(inside, Cmp::Le)?;
            let (mut thickness, mut kept) = (Vec::new(), Vec::new());
            for &w in through {
                let SolidDef::Region { terms, .. } = &sk.solids.get(w as usize)?.def else { return None };
                let [t] = &terms[..] else { return None };
                let RegionShape::Measured { of } = &t.shape else { return None };
                let [(Target::Face(f), c)] = &of[..] else { return None };
                if *c != 1.0 || f.solid != body || f.surface || f.smooth || t.cmp != Cmp::Le || t.hi.is_some()
                    || !t.unmoved() {
                    return None;
                }
                thickness.push(t.lo.clone());
                kept.push(f.clone());
            }
            let under = std::iter::once(*stock).chain(through.iter().copied()).collect();
            Some(Recognised { body, thickness, kept: Some(kept), under })
        }
        SolidDef::Region { terms, .. } => {
            let [a, b] = &terms[..] else { return None };
            // the two conditions of the set, whichever is written first (P2)
            let (body, reach) = match whole(a, Cmp::Le) {
                Some(body) => (body, b),
                None => (whole(b, Cmp::Le)?, a),
            };
            let RegionShape::Measured { of } = &reach.shape else { return None };
            let [(Target::Set { terms: beyond, .. }, c)] = &of[..] else { return None };
            let [beyond] = &beyond[..] else { return None };
            (*c == 1.0 && whole(beyond, Cmp::Ge) == Some(body) && reach.cmp == Cmp::Ge && reach.hi.is_none()
                && reach.unmoved())
                .then(|| Recognised { body, thickness: vec![reach.lo.clone()], kept: None, under: Vec::new() })
        }
        _ => None,
    }
}

/// The solids shell's cavity `solid` is made of — its stock and walls, or none but itself — where
/// it is one (by what its sets say, nothing built): what its construction stands for, where it is
/// built.
pub fn stands_for(sk: &Sketch, solid: usize) -> Option<Vec<u32>> {
    recognised(sk, solid).map(|r| r.under)
}

/// What the faces of the region `solid` are called where it is a body shrunk (a sealed shell's
/// cavity): each what the face it lines is called from that body (`south`, `form.port`), and
/// `round` where a tube or a ball stands within a concave edge or corner.  `None` where it is no
/// such region.
pub fn face_names(sk: &Sketch, solid: usize) -> Option<Vec<String>> {
    let r = recognised(sk, solid).filter(|r| r.kept.is_none())?;
    let mut names: Vec<String> = super::faces::face_paths(sk, r.body as usize).iter()
        .map(super::faces::FacePath::text).collect();
    names.push(JOINS.to_string());
    Some(names)
}

/// What a face a join makes is called.
const JOINS: &str = "round";

/// Solid `solid` built as a shell's cavity, where it is one (`None` otherwise): the construction,
/// or why it stands not.  Remembered against what it reads: its sets' numbers and the stratum of
/// the body it hollows (`Caches::shelled`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Shelled>, String>> {
    let r = recognised(sk, solid)?;
    let faces = super::faces::cached(sk, r.body as usize);
    let mut key = r.under.iter().fold(super::MemoKey::own(sk, solid, faces.iter().cloned().collect()),
        |k, &u| k.and(super::MemoKey::own(sk, u as usize, Vec::new())));
    // (which another body's cut decides, and nothing else in the key says)
    let given = waits(sk, r.body as usize, solid);
    std::sync::Arc::make_mut(&mut key.reads).push(f64::from(u8::from(given)));
    sk.caches.shelled.get_or(solid, key, || {
        Some(faces.clone().and_then(|faces| {
            let mut s = construction(sk, solid, &r, &faces)?;
            if given {
                s.stratum = Stratum::Given(faces.clone());
            }
            gate(sk, solid, &s, &faces)?;
            Ok(Rc::new(s))
        }))
    })
}

/// Whether what `body` is made of, but the terms that read its faces, is made from its cavity
/// `solid`: a tool through everything that cuts both (#1904).
fn waits(sk: &Sketch, body: usize, solid: usize) -> bool {
    let readers = super::faces::readers_of(sk, body);
    sk.solids[body].operands().into_iter().filter(|o| !readers.contains(&(*o as usize)))
        .any(|o| super::document::made_from(sk, o, solid as u32))
}

/// The cavity of the body `r` names, whose faces as its other terms make them are `faces`.
fn construction(sk: &Sketch, solid: usize, r: &Recognised, faces: &BodyFaces) -> Result<Shelled, String> {
    let mut thickness = r.thickness.iter().map(|n| n.read(sk).ok_or("its thickness reads an unknown nothing determines"));
    let t = thickness.next().ok_or("a shell of no thickness")??;
    for other in thickness {
        if (other? - t).abs() > 1e-12 * t.abs() {
            return Err("walls of several thicknesses are read by the field".to_string());
        }
    }
    if !(t > 0.0) {
        return Err("a shell no thicker than nothing".to_string());
    }
    let body = r.body as usize;
    let stratum = match &sk.solids[body].def {
        SolidDef::Body { stock, on, through, bound } => {
            let readers = super::faces::readers_of(sk, body);
            let reads = |o: &u32| readers.contains(&(*o as usize));
            if on.iter().chain(through).any(|o| reads(o) && *o as usize != solid) {
                return Err("a body shelled whose faces another of its terms reads as well (a round, a second shell) is read \
                            by the field".to_string());
            }
            let cut = through.iter().copied().filter(|o| !reads(o)).collect();
            Stratum::Terms { stock: *stock, on: on.clone(), cut, bound: bound.clone() }
        }
        _ => Stratum::Solid(body as u32),
    };
    // a point well inside each face left open, where the faces as the body's other terms make
    // them stand: the kernel finds the face through it in the build it shells
    let shut = shut(faces, r.kept.as_deref());
    let left: Vec<usize> = (0..shut.len()).filter(|&i| !shut[i]).collect();
    let (b, _, _) = faces.brep();
    let points = crate::brep::query::face_points(b, &left)
        .map_err(|why| format!("its faces left open not found: {why}"))?;
    let open = left.iter().zip(points).map(|(&fi, q)| {
        q.map(|q| faces.back(q))
            .ok_or_else(|| format!("a face left open ({}) no point of which is found inside it", faces.said(fi)))
    }).collect::<Result<Vec<_>, _>>()?;
    Ok(Shelled { stratum, t, open })
}

/// The id the body's own boundary is read under where the gate builds the cavity from it.
const STRATUM: i64 = -1;

/// **The gate**, as the other constructions': the cavity stands only where its own field agrees
/// with it — built from the body's boundary as its other terms make it.
fn gate(sk: &Sketch, solid: usize, s: &Shelled, faces: &BodyFaces) -> Result<(), String> {
    super::agreement::gate_over(sk, solid, faces, STRATUM, |w| s.hollow(Node::unmoved(STRATUM), w))
}
