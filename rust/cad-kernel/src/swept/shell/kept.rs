//! The sheet of a surface the motion keeps.
//!
//! What the tool covers of it is bounded by its trims and is nothing but the
//! surface itself, so the sheet is that and is not fitted.
use super::piece::{Material, Piece};
use super::solve::{Leaf, Sheet};
use crate::V;

pub fn sheet(m: &Material, i: usize, piece: &Piece, loops: &[Vec<V>]) -> Leaf {
    Leaf {
        piece: piece.clone(),
        sheet: Sheet::Moved(m.src.kept[i].clone()),
        size: m.size(&loops.concat()),
        origin: [0.; 3],
        rows: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        view: None,
    }
}
