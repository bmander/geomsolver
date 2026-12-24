//! **The dimensions that make a drawing move** (#67).  A linkage may move though its count says
//! it is rigid: three equal parallel cranks between two congruent triangles, a parallelogram with
//! a middle bar.  Its rows are dependent at every pose of the motion because of the numbers its
//! dimensions have, not of what they are dimensions of, so none of them is a surplus: change one
//! and the drawing is not in conflict, it locks.  The Jacobian cannot tell this from a surplus —
//! both are a dependency with a dimension in it — and so it is asked of the drawing: the number
//! is changed and the drawing solved again.

use super::*;
use crate::constraints::SpecKind;
use crate::solve::{solve, SolveOpts};

/// How far a dimension is changed to see what the drawing does, of its own size (an angle, of a
/// radian).  Large enough that the answer is another figure and not a pose within the solve's
/// tolerance of this one, small enough that the figure is still the one drawn.
const CHANGE: f64 = 1e-2;
/// At most this many dimensions are tried in one diagnosis, each at most two solves.  Past it
/// none is said to make the drawing move, and they stay `over`.
const TRIED: usize = 32;

/// Of the constraints `over`, those that make the drawing move rather than say it twice.
///
/// Asked only of a solved drawing with a dependency the matching cannot see (`hidden`, past the
/// motions the settle test blocked): a surplus the graph itself counts is there whatever the
/// numbers are.  A dimension is one where some change of its number is answered by a solution
/// with fewer freedoms than `dof`.  A relation among them has no number to change; it is one where
/// every dimension beside it is, since then nothing in the dependency is a surplus.
pub(super) fn makes_it_move(sk: &Sketch, over: &[u32], hidden: usize, dof: i64) -> Vec<u32> {
    let slot = |id: u32| {
        let c = sk.constraint(id)?;
        let (at, _, kind) = *c.dimensions().first()?;
        // one written over an unknown states no number (`witness::make_witness`)
        (c.free.is_none() && c.along.is_none()).then_some((at, kind))
    };
    let numbered: Vec<(u32, usize, SpecKind)> =
        over.iter().filter_map(|&id| slot(id).map(|(at, kind)| (id, at, kind))).collect();
    if hidden == 0 || dof <= 0 || numbered.is_empty() || numbered.len() > TRIED {
        return Vec::new();
    }
    let moving: Vec<u32> = numbered.iter()
        .filter(|&&(id, at, kind)| [1.0, -1.0].iter().any(|s| locks(sk, id, at, kind, s * CHANGE, dof)))
        .map(|&(id, ..)| id)
        .collect();
    if moving.len() == numbered.len() { over.to_vec() } else { moving }
}

/// Whether the drawing with constraint `id`'s number changed by `by` has a solution, and stands
/// there with fewer freedoms than `dof`.
fn locks(sk: &Sketch, id: u32, at: usize, kind: SpecKind, by: f64, dof: i64) -> bool {
    let mut k = sk.clone();
    let Some(c) = k.constraints.iter_mut().find(|c| c.id == id) else { return false };
    let v = c.args[at].num();
    let to = if kind == SpecKind::Length { v * (1.0 + by) } else { v + by };
    if to == v {
        return false;
    }
    c.args[at] = crate::constraints::Arg::Num(to);
    if !solve(&mut k, SolveOpts::default()).settled() {
        return false;
    }
    let mut sys = System::new(&k);
    let z = sys.z0(&k);
    let rank = sys.conditioned(&z).rank_rrqr(RANK_TOL);
    (sys.n_free as i64 - rank as i64) < dof
}
