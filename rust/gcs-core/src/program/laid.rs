//! **What a curve on a face adds to a drawing** (#1394, §6.9): `score in plate.body.far` lays the
//! curve in the face's plane, a row for each point that holds it there (`flatten::faces`).  Drawn
//! in that plane, or in a view hung on the face, the curve is held there already, and the author
//! has said one thing once: the rows that would say it again are left out
//! (`diagnose::surplus`), so the drawing is neither over-constrained nor told it is.  Held off the
//! face, the statement is wrong and is said to be, by itself: its rows would have every statement
//! that places the curve's plane, and every curve on a face elsewhere, said to be one too many.

use super::{public_path, Code, Diag, Elaborated};
use crate::constraints::SpecKind;
use crate::model::{OnFace, Sketch};
use std::collections::BTreeSet;

/// Leave out of `e` every row a curve stated on a face adds nothing by; the statements the drawing
/// holds false, said.
pub(super) fn settle(e: &mut Elaborated) -> Vec<Diag> {
    let stated: BTreeSet<u32> =
        e.sketch.on_faces.iter().filter(|m| !m.claim).map(|m| m.stmt).collect();
    if stated.is_empty() {
        return Vec::new();
    }
    let rows: Vec<u32> = e.map.of_constraint.iter()
        .filter(|(_, site)| stated.contains(&site.stmt.0)).map(|(&id, _)| id).collect();
    let tol = crate::diagnose::DiagnoseOptions::default().tol;
    let found = crate::diagnose::surplus(&e.sketch, &rows, tol);
    let mut off: Vec<(OnFace, crate::syntax::Span, usize)> = Vec::new();
    for m in e.sketch.on_faces.iter().filter(|m| !m.claim) {
        // the rows that lay this curve, of all its statement laid
        let mut ents = e.sketch.children(m.curve);
        ents.push(m.curve);
        let of = found.broken.iter().filter_map(|&id| Some((e.map.of_constraint.get(&id)?, id)))
            .find(|(site, id)| site.stmt.0 == m.stmt && e.sketch.constraints.iter()
                .any(|c| c.id == *id && c.entities().iter().any(|x| ents.contains(x))));
        let Some((site, _)) = of else { continue };
        // once a statement, of the first of its curves, and how many more there are
        match off.iter_mut().find(|(o, ..)| o.stmt == m.stmt) {
            Some((.., more)) => *more += 1,
            None => off.push((m.clone(), site.span, 0)),
        }
    }
    let wrong = off.into_iter().map(|(m, span, more)| {
        let message = held_off(found.at.as_ref().unwrap_or(&e.sketch), &m, more);
        Diag::within(Code::E040, span, crate::syntax::StmtId(m.stmt), message)
    }).collect();
    for id in found.surplus {
        e.sketch.remove(id);
        e.map.forget_constraint(id);
    }
    wrong
}

/// A curve stated to lie on a face the rest of the drawing, standing in `at`, holds it off: how
/// far, where the exact face says.
fn held_off(at: &Sketch, m: &OnFace, more: usize) -> String {
    let far = match crate::solid::on_face::verdict(at, m).off {
        Ok(Some(off)) => format!("{} {} ", crate::expr::reading(SpecKind::Length, off.by),
                                 at.units.name()),
        _ => String::new(),
    };
    let more = match more {
        0 => String::new(),
        n => format!(" (and {n} more it is stated of)"),
    };
    format!("`{}` is held {far}off {} by the rest of the drawing{more}: state it on the face it \
             is drawn on, or leave what it is drawn in free to move there",
            public_path(&m.name), crate::vocab::face_quoted(&m.face_key(at)))
}
