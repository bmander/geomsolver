//! **Which of some constraints say nothing the rest do not** (#1394): a statement that lays a
//! curve in a face's plane states a row for each end of it, and where the drawing holds the curve
//! there already — it is drawn in the face's plane, or in a view hung on the face — those rows are
//! surplus by how the statement is made and not by anything the author said twice.  The
//! elaboration asks here which they are and leaves them out, so the drawing it hands on has none —
//! and which of them the drawing holds false, a curve said to lie on a face it is held off.

use super::{parts, violated_constraints};
use crate::model::Sketch;
use crate::system::System;
use std::collections::{BTreeMap, BTreeSet};

/// How much of a row must be new, against the row, for it to say something the rest do not: the
/// diagnosis' own rank tolerance.
const NEW: f64 = crate::system::RANK_TOL;

/// What some constraints come to beside the rest of a drawing.
#[derive(Default)]
pub struct Beside {
    /// Those that say nothing the rest do not, each still true of the drawing without them.
    pub surplus: Vec<u32>,
    /// Those the rest hold false: they move nothing, and are not so where the drawing stands.
    pub broken: Vec<u32>,
    /// The drawing where `broken` was read, solved without them.
    pub at: Option<Sketch>,
}

/// The constraints among `ids` whose rows add no rank to the rest of the drawing and to those of
/// `ids` before them, each read where the drawing stands solved.
///
/// Where the drawing does not solve with them, one of them may be what is wrong, and it says
/// nothing of the others: they are read over the rest of the drawing solved alone, and what the
/// rest hold false is `broken`.  Where the rest do not solve either, that is the diagnosis' to say,
/// over every row stated: what they hold where they were left is surplus still, and none is broken.
pub fn surplus(sk: &Sketch, ids: &[u32], tol: f64) -> Beside {
    if ids.is_empty() {
        return Beside::default();
    }
    if let (mut at, true) = solved(sk, &[]) {
        let out = dependent(&mut at, ids).into_iter().map(|(id, _)| id).collect::<Vec<_>>();
        // and without them the drawing stands where they hold: a row flat where it was read, and
        // not everywhere, is no surplus
        let sound = out.is_empty() || matches!(solved(sk, &out), (without, true)
            if false_at(sk, &without, &out, tol).is_empty());
        return Beside { surplus: if sound { out } else { Vec::new() }, ..Beside::default() };
    }
    let (rest, settled) = solved(sk, ids);
    let mut whole = stood(sk, &rest);
    let out = dependent(&mut whole, ids);
    // one that hangs on others of them is read where those hold, or not at all
    let (alone, hung): (Vec<_>, Vec<_>) = out.iter().partition(|(_, alone)| *alone);
    let [alone, hung] = [alone, hung].map(|v| v.into_iter().map(|(id, _)| id).collect::<Vec<u32>>());
    let wrong = false_at(sk, &rest, &alone, tol);
    let mut surplus: Vec<u32> = alone.iter().copied().filter(|id| !wrong.contains(id)).collect();
    if !settled {
        return Beside { surplus, ..Beside::default() };
    }
    let mut broken: Vec<u32> = alone.into_iter().filter(|id| wrong.contains(id)).collect();
    let dropped: Vec<u32> = out.iter().map(|(id, _)| *id).collect();
    let mut at = rest;
    if let (kept, true) = solved(sk, &dropped) {
        let wrong = false_at(sk, &kept, &hung, tol);
        let (no, yes): (Vec<u32>, Vec<u32>) = hung.into_iter().partition(|id| wrong.contains(id));
        broken.extend(no);
        surplus.extend(yes);
        at = kept;
    }
    Beside { surplus, broken, at: Some(at) }
}

/// The drawing solved without the constraints `but`, and whether it came to a pose.
fn solved(sk: &Sketch, but: &[u32]) -> (Sketch, bool) {
    let mut at = sk.clone();
    but.iter().for_each(|&id| at.remove(id));
    let settled = crate::solve::solve(&mut at, crate::solve::SolveOpts::default()).settled();
    (at, settled)
}

/// `sk`, every constraint of it, where `at` stands.
fn stood(sk: &Sketch, at: &Sketch) -> Sketch {
    let mut all = sk.clone();
    all.set_x(&at.params.iter().map(|p| p.value).collect::<Vec<_>>());
    all
}

/// Those of `ids` that are false where `at` stands.
fn false_at(sk: &Sketch, at: &Sketch, ids: &[u32], tol: f64) -> BTreeSet<u32> {
    let mut all = stood(sk, at);
    let mut sys = System::new(&mut all);
    violated_constraints(&all, &mut sys, tol).into_iter().filter(|id| ids.contains(id)).collect()
}

/// Those of `ids` whose rows add no rank where `at` stands, to the rows of the others and of those
/// before them; and whether the others alone leave them none.
fn dependent(at: &mut Sketch, ids: &[u32]) -> Vec<(u32, bool)> {
    let mut sys = System::new(at);
    let z = sys.z0(at);
    let j = sys.conditioned_sparse(&z);
    let hard = sys.hard_rows();
    let (_, owner) = sys.structure();
    let asked: BTreeSet<u32> = ids.iter().copied().collect();
    let mut rows: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    let mut rest = Vec::new();
    for (&r, &c) in hard.iter().zip(&owner) {
        match asked.contains(&c) {
            true => rows.entry(c).or_default().push(r),
            false => rest.push(r),
        }
    }
    // what the rest leaves free, and each row asked about read over it: a row that moves nothing
    // the rows kept before it leave free is surplus
    let null = parts::right_null(&j, &parts::order(&j, &rest));
    let mut kept: Vec<Vec<f64>> = Vec::new();
    let mut out = Vec::new();
    for &id in ids {
        let (mut adds, mut alone) = (false, true);
        for &r in rows.get(&id).into_iter().flatten() {
            let row = || j.row(r);
            let size = row().map(|(_, v)| v * v).sum::<f64>().sqrt();
            let mut over: Vec<f64> =
                null.iter().map(|n| row().map(|(c, v)| v * n[c]).sum()).collect();
            let norm = |v: &[f64]| v.iter().map(|v| v * v).sum::<f64>().sqrt();
            alone &= norm(&over) <= NEW * size;
            // twice, so what is left is square to what was kept to rounding
            for _ in 0..2 {
                for q in &kept {
                    let along: f64 = over.iter().zip(q).map(|(a, b)| a * b).sum();
                    over.iter_mut().zip(q).for_each(|(a, b)| *a -= along * b);
                }
            }
            let left = norm(&over);
            if left > NEW * size {
                over.iter_mut().for_each(|v| *v /= left);
                kept.push(over);
                adds = true;
            }
        }
        if !adds {
            out.push((id, alone));
        }
    }
    out
}
