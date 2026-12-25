//! **Which of some constraints say nothing the rest do not** (#1394): a statement that lays a
//! curve in a face's plane states a row for each end of it, and where the drawing holds the curve
//! there already — it is drawn in the face's plane, or in a view hung on the face — those rows are
//! surplus by how the statement is made and not by anything the author said twice.  The
//! elaboration asks here which they are and leaves them out, so the drawing it hands on has none.

use super::{parts, violated_constraints};
use crate::model::Sketch;
use crate::system::System;
use std::collections::{BTreeMap, BTreeSet};

/// How much of a row must be new, against the row, for it to say something the rest do not: the
/// diagnosis' own rank tolerance.
const NEW: f64 = crate::system::RANK_TOL;

/// The constraints among `ids` whose rows add no rank to the rest of the drawing and to those of
/// `ids` before them, where it solves — each still true of the drawing solved without them.  None
/// where the drawing does not solve with them (a conflict is the diagnosis' to say, over every row
/// stated), or where leaving them out moves it off one.
pub fn surplus(sk: &Sketch, ids: &[u32], tol: f64) -> Vec<u32> {
    let solved = |sk: &Sketch| {
        let mut at = sk.clone();
        crate::solve::solve(&mut at, crate::solve::SolveOpts::default()).settled().then_some(at)
    };
    let Some(mut at) = solved(sk).filter(|_| !ids.is_empty()) else { return Vec::new() };
    let mut sys = System::new(&mut at);
    let z = sys.z0(&at);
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
        let mut adds = false;
        for &r in rows.get(&id).into_iter().flatten() {
            let row = || j.row(r);
            let size = row().map(|(_, v)| v * v).sum::<f64>().sqrt();
            let mut over: Vec<f64> =
                null.iter().map(|n| row().map(|(c, v)| v * n[c]).sum()).collect();
            // twice, so what is left is square to what was kept to rounding
            for _ in 0..2 {
                for q in &kept {
                    let along: f64 = over.iter().zip(q).map(|(a, b)| a * b).sum();
                    over.iter_mut().zip(q).for_each(|(a, b)| *a -= along * b);
                }
            }
            let left = over.iter().map(|v| v * v).sum::<f64>().sqrt();
            if left > NEW * size {
                over.iter_mut().for_each(|v| *v /= left);
                kept.push(over);
                adds = true;
            }
        }
        if !adds {
            out.push(id);
        }
    }
    if out.is_empty() {
        return out;
    }
    // and without them the drawing stands where they hold: a row flat where it was read, and not
    // everywhere, is no surplus
    let mut fewer = sk.clone();
    out.iter().for_each(|&id| fewer.remove(id));
    let Some(without) = solved(&fewer) else { return Vec::new() };
    let mut all = sk.clone();
    all.set_x(&without.params.iter().map(|p| p.value).collect::<Vec<_>>());
    let mut sys = System::new(&mut all);
    let broken = violated_constraints(&all, &mut sys, tol);
    if out.iter().any(|id| broken.contains(id)) { Vec::new() } else { out }
}
