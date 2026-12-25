//! **A body without the rounds and chamfers that were refused** (#961): what a front end draws of a
//! body one of whose rounds is not built, beside the reason — every other step of it exact, so the
//! reader sees the part and where it stops, never a field meshed in the round's place (#671).
//!
//! It is a picture's and no more: the drawing states the round, so the body without it is another
//! body.  It is therefore a copy of the drawing, and the drawing's own solid stays refused: a claim,
//! a measure and an export read that one, and are told so.
use crate::model::{Sketch, SolidDef};

/// `sk` as `body` is built with each round and chamfer it reaches that is refused left out, and which
/// those are, in the drawing's own indices; `None` where none is, or where one is not a body's own
/// to leave out (its stock, or what a placement or a sweep carries).  A round over a face one left
/// out would have made is refused in its turn once that is gone, and left out too.
pub fn refused(sk: &Sketch, body: usize) -> Option<(Sketch, Vec<usize>)> {
    let mut out: Option<Sketch> = None;
    let mut left: Vec<usize> = Vec::new();
    loop {
        let of = out.as_ref().unwrap_or(sk);
        let reached = super::operands_reached(of, body).ok()?;
        let gone: Vec<u32> = reached.iter().filter(|&&i| i != body && is_refused(of, i)).map(|&i| i as u32).collect();
        if gone.is_empty() {
            return out.map(|out| (out, left));
        }
        let mut next = of.clone();
        for &b in &reached {
            if let SolidDef::Body { on, through, bound, .. } = &mut next.solids[b].def {
                for set in [on, through, bound] {
                    set.retain(|x| !gone.contains(x));
                }
            }
        }
        // one still reached is no body's own to leave out
        let still = super::operands_reached(&next, body).ok()?;
        if gone.iter().any(|&g| still.contains(&(g as usize))) {
            return None;
        }
        left.extend(gone.iter().map(|&g| g as usize));
        out = Some(next);
    }
}

/// Whether solid `i` is a round's or a chamfer's region that its entry of the lowering table refuses.
fn is_refused(sk: &Sketch, i: usize) -> bool {
    matches!(sk.solids[i].def, SolidDef::Region { .. })
        && matches!(super::region::route(sk, i), Ok(super::region::Route::Lowered(Err(_))))
}
