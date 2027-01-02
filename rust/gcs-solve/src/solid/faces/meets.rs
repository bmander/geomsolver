//! **Which faces of a body meet** (#625): what `a meets b` reads, so a block over a body's
//! faces in pairs and threes (`A round(r) B`'s edges and corners) makes copies only for faces
//! that share a point, and not for every pair and three of the names a body lists.
use super::{FacePath, ListedFaces};
use crate::model::Sketch;
use std::collections::{BTreeMap, BTreeSet};

/// The faces a solid lists (`face_paths`), each by its name as written from the solid
/// (`FacePath::text`), and the listed faces it shares a point with, read off the stratum
/// (`cached`: the body as made by the terms that do not read its faces) where the drawing
/// stands: a corner of its boundary, so every edge's ends too.  A face a Boolean ate shares none.
/// `None` where that boundary cannot say — a face a round of the body made, which the stratum
/// may not have.
#[derive(Clone, Debug)]
pub struct Meets {
    faces: BTreeMap<String, Option<BTreeSet<String>>>,
}

impl Meets {
    /// The faces `listed` of solid `body` (its `face_paths`), or `None` where its boundary is
    /// not read here (`ListedFaces::read`).
    pub fn read(sk: &Sketch, body: usize, listed: &[FacePath]) -> Option<Meets> {
        ListedFaces::read(sk, body, listed).map(|l| Meets::of(&l))
    }

    /// The faces of `listed` that meet.
    pub fn of(listed: &ListedFaces) -> Meets {
        let read = &listed.read;
        // each patch's corners: two patches sharing an edge share its ends
        let corners: Vec<BTreeSet<u32>> = (0..read.brep().0.faces().len())
            .map(|fi| read.edges_of(fi).iter().flat_map(|&e| read.ends(e)).collect())
            .collect();
        // (two names sharing a patch — a face and a cap lying on it, `BodyFaces::with_caps` —
        // meet where the rest of each does: a face does not meet itself.  Two faces of two
        // operands on one patch of both, each going on past it, share its points, #1930)
        let touch = |a: &[usize], b: &[usize]| {
            if across(read, a, b) { return true }
            let (a, b) = apart(a, b);
            if each_s(read, &a, &b) { return false }
            a.iter().any(|&i| b.iter().any(|&j| !corners[i].is_disjoint(&corners[j])))
        };
        let faces = listed.faces.iter().map(|(text, own)| {
            let meets = own.as_ref().map(|own| listed.faces.iter()
                .filter(|(_, other)| other.as_ref().is_some_and(|other| touch(own, other)))
                .map(|(t, _)| t.clone()).collect());
            (text.clone(), meets)
        }).collect();
        Meets { faces }
    }

    /// The faces face `a` (by its name from the solid) shares a point with, itself among them:
    /// `None` where it is a face the boundary cannot say of, or is not listed.
    pub fn neighbours(&self, a: &str) -> Option<&BTreeSet<String>> {
        self.faces.get(a)?.as_ref()
    }

    /// Whether faces `a` and `b` (each by its name from the solid) share a point: where either
    /// is a face the boundary cannot say of, or neither is listed, they are taken to.
    pub fn meets(&self, a: &str, b: &str) -> bool {
        match (self.faces.get(a), self.faces.get(b)) {
            (Some(Some(x)), Some(Some(_))) => x.contains(b),
            _ => true,
        }
    }
}

/// The patches of `a` not `b`'s, and of `b` not `a`'s: where two names share patches (a face
/// with the caps lying on it and a cap named alone, #994), what each holds beside the other.
fn apart(a: &[usize], b: &[usize]) -> (Vec<usize>, Vec<usize>) {
    (a.iter().copied().filter(|i| !b.contains(i)).collect(), b.iter().copied().filter(|j| !a.contains(j)).collect())
}

/// Whether names `a` and `b` are two faces lying on one patch in part, each with a patch the other has
/// not (#1930): two operands' faces flush over some of each.  A cap on both is a round's, and neither's.
fn across(read: &super::BodyFaces, a: &[usize], b: &[usize]) -> bool {
    a.iter().any(|&i| b.contains(&i) && !read.is_cap(i))
        && a.iter().any(|i| !b.contains(i)) && b.iter().any(|j| !a.contains(j))
}

/// Whether faces `a` and `b` share edges, and each is an edge of each one's own operand
/// (`BodyFaces::creases`): two operands flush on both sides of it, where neither meets the other.
fn each_s(read: &super::BodyFaces, a: &[usize], b: &[usize]) -> bool {
    !read.edges_between(a, b).is_empty() && read.creases(a, b).is_empty()
}

/// **How two listed faces of a body meet** (#962), worst first: what a round or a chamfer
/// between them has to go along.  Two faces sharing a point (`Meets`) need share no edge: they
/// may touch only at a corner, or only along a seam where one goes on tangent into the other,
/// which is no edge (`BodyFaces::seam`) — and a ball rolled there, or a flat cut, takes nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Meeting {
    /// No point in common, or one of them a face the body's other terms took in.
    Apart,
    /// Only a corner.
    Corner,
    /// Only seams.
    Seam,
    /// An edge.
    Edge,
}

impl ListedFaces {
    /// Whether face `a` (by its name from the solid) is listed and none of it is on the
    /// boundary: a Boolean took it in.  Not where the boundary cannot say.
    pub fn eaten(&self, a: &str) -> bool {
        self.own(a).is_some_and(|x| x.is_empty())
    }

    /// The operand face `a` is of, where the boundary has that operand's faces as one without names
    /// of their own (#1979): nothing is made over a face that cannot be told from the others.
    pub fn unnamed(&self, a: &str) -> Option<&str> {
        self.unnamed.get(a).map(String::as_str)
    }

    /// Why face `a`, listed and not told of, is not read: a round of the body made it, or the boundary
    /// has it under no name of its own (`unnamed`).
    pub(super) fn untold(&self, a: &str) -> String {
        self.unnamed(a).map_or_else(|| super::lays::ROUNDS_OWN.to_string(), |of| nameless(of))
    }

    /// How faces `a` and `b` meet (`Meeting`); `None` where the boundary cannot say of either.
    pub fn meeting(&self, a: &str, b: &str) -> Option<Meeting> {
        let read = &self.read;
        let (x, y) = (self.own(a)?, self.own(b)?);
        let (x, y) = if across(read, x, y) { (x.to_vec(), y.to_vec()) } else { apart(x, y) };
        let (x, y) = (&x[..], &y[..]);
        if each_s(read, x, y) { return Some(Meeting::Apart) }
        let edges = read.creases(x, y);
        if !edges.is_empty() {
            let edge = edges.iter().any(|&e| !read.seam(e));
            return Some(if edge { Meeting::Edge } else { Meeting::Seam });
        }
        let corners = |fs: &[usize]| -> BTreeSet<u32> {
            fs.iter().flat_map(|&fi| read.edges_of(fi).iter().flat_map(|&e| read.ends(e))).collect()
        };
        let apart = x.iter().all(|i| !y.contains(i)) && corners(x).is_disjoint(&corners(y));
        Some(if apart { Meeting::Apart } else { Meeting::Corner })
    }

    /// Face `a`'s patches, where it is listed and the boundary can say of it.
    fn own(&self, a: &str) -> Option<&[usize]> {
        self.faces.iter().find(|(t, _)| t == a).and_then(|(_, own)| own.as_deref())
    }
}

/// What is said of a face of the operand `of`, by its name from the solid, that the boundary has under no
/// name of its own (`ListedFaces::unnamed`).
pub fn nameless(of: &str) -> String {
    format!("the faces `{}` makes there carry no name of their own", crate::vocab::public_path(of))
}
