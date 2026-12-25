//! **What a curve on a face adds to a drawing** (#1394, §6.9): `score in plate.body.far` lays the
//! curve in the face's plane, a row for each point that holds it there (`flatten::faces`).  Drawn
//! in that plane, or in a view hung on the face, the curve is held there already, and the author
//! has said one thing once: the rows that would say it again are left out
//! (`diagnose::surplus`), so the drawing is neither over-constrained nor told it is.

use super::Elaborated;
use std::collections::BTreeSet;

/// Leave out of `e` every row a curve stated on a face adds nothing by.
pub(super) fn settle(e: &mut Elaborated) {
    let stated: BTreeSet<u32> =
        e.sketch.on_faces.iter().filter(|m| !m.claim).map(|m| m.stmt).collect();
    if stated.is_empty() {
        return;
    }
    let rows: Vec<u32> = e.map.of_constraint.iter()
        .filter(|(_, site)| stated.contains(&site.stmt.0)).map(|(&id, _)| id).collect();
    let tol = crate::diagnose::DiagnoseOptions::default().tol;
    for id in crate::diagnose::surplus(&e.sketch, &rows, tol) {
        e.sketch.remove(id);
        e.map.forget_constraint(id);
    }
}
