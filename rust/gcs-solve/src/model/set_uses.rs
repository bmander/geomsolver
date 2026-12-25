//! **What puts a point on a set** (§6.21, #106): each use of one, `q in S` or the contact of `l
//! tangent S`, with the statements its body made at that point.  Written by the elaborator, saved
//! and grafted; no unknown and no row of the drawing, only which rows are the set's — what
//! `set_trace` reads the set by.

use super::{EntRef, Sketch};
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
}

// Object file schema.
crate::record!(SetUse { set, unnamed, point, rows, turns, made, unread });
