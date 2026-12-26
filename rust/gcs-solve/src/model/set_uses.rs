//! **What puts a point on a set** (§6.21, #106): each use of one, `q in S` or the contact of `l
//! tangent S`, with the statements its body made at that point.  Written by the elaborator, saved
//! and grafted; no unknown and no row of the drawing, only which rows are the set's — what
//! `set_trace` reads the set by.

use super::{EntRef, Owner, Sketch};
use crate::constraints::Constraint;

/// One use of a set at a point.
#[derive(Clone, Debug, PartialEq)]
pub struct SetUse {
    /// The set: its name in the document wherever the use stands (`u.ball`, `boundary(k)`), or what
    /// the use wrote where it has none.
    pub set: String,
    /// Whether it has none: a set written in place, or made in a block's copy.
    pub unnamed: bool,
    /// The point it is used at.
    pub point: u32,
    /// The constraints its body stated of that point, by id, in the order written: its equations,
    /// and the bounds that say where on them it is.
    pub rows: Vec<u32>,
    /// Which way its body says three points turn (`ccw(a, b, p)` is `true`).
    pub turns: Vec<([u32; 3], bool)>,
    /// What its body makes of its own that the solve moves, the point's place deciding where: a foot
    /// on an axis.
    pub made: Vec<EntRef>,
    /// Why its body is not those alone, in words, where it is not: it says something that is no
    /// equation and no side, or makes more than points and lines.
    pub unread: Option<String>,
}

impl SetUse {
    /// The use's rows on the drawing, or `None` where one is gone.
    pub fn stated<'s>(&self, sk: &'s Sketch) -> Option<Vec<&'s Constraint>> {
        self.rows.iter().map(|&id| sk.constraint(id)).collect()
    }

    /// Whether what `of` derives rows from is of the body's own making: an arc's ends on its circle,
    /// an axis of unit length and its place on it.  A point's hidden place in space is no row of the
    /// set's: it goes where the point's own numbers put it.
    pub fn owns(&self, of: Owner) -> bool {
        let made = |e: EntRef| self.made.contains(&e);
        match of {
            Owner::Axis(a) => made(EntRef::axis(a as usize)),
            Owner::Arc(a) => made(EntRef::arc(a as usize)),
            Owner::Frame(_) | Owner::Normal(_) | Owner::Round(_) | Owner::Lift(_)
            | Owner::Twin(..) | Owner::Developed(_) => false,
        }
    }
}

// Object file schema.
crate::record!(SetUse { set, unnamed, point, rows, turns, made, unread });
