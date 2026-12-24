//! **The dimensions that make a drawing move** (#67).  A linkage may move though its count says
//! it is rigid: three equal parallel cranks between two congruent triangles, a parallelogram with
//! a middle bar.  Its rows are dependent at every pose of the motion because of the numbers its
//! dimensions have, not of what they are dimensions of, so none of them is a surplus: change one
//! and the drawing is not in conflict, it locks.  The Jacobian cannot tell this from a surplus —
//! both are a dependency with a dimension in it — and so it is asked of the drawing: the number
//! is changed and the drawing solved again.

use super::*;
use crate::constraints::SpecKind;
use crate::linalg::{dot, norm, null_tail};
use crate::solve::{solve, SolveOpts};

/// How far a dimension is changed to see what the drawing does, of its own size (an angle, of a
/// radian).  Large enough that the answer is another figure and not a pose within the solve's
/// tolerance of this one, small enough that the figure is still the one drawn.
const CHANGE: f64 = 1e-2;
/// At most this many dimensions are tried in one diagnosis, each at most two solves.  Past it
/// none is said to make the drawing move, and they stay `over`.
const TRIED: usize = 32;
/// How far a step along the motion goes, of the drawing's extent, and at most how many are taken
/// each way in search of a singular pose.
const STEP: f64 = 0.1;
const STEPS: usize = 24;
/// How near a singular pose is near enough, of the stiffness where the drawing stands.
const NEAR: f64 = 0.1;

/// Of the constraints `over`, those that make the drawing move rather than say it twice.
///
/// Asked only of a solved drawing with a dependency the matching cannot see (`hidden`, past the
/// motions the settle test blocked): a surplus the graph itself counts is there whatever the
/// numbers are.  A dimension is one where some change of its number is answered by a solution
/// with fewer freedoms than `dof`, looked for from where the drawing stands and then from where
/// its motion takes it nearest singular (`toward_dead_centre`) — but not there for one the graph
/// itself calls `surplus`: its rows are more than their unknowns take, so a changed number has no
/// pose of the motion to be answered at.  A relation among them has no number to change; it is
/// one where every dimension beside it is, since then nothing in the dependency is a surplus.
pub(super) fn makes_it_move(
    sk: &Sketch,
    over: &[u32],
    surplus: &[u32],
    hidden: usize,
    dof: i64,
) -> Vec<u32> {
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
    let locked = |from: &Sketch, id, at, kind| {
        [1.0, -1.0].iter().any(|s| locks(from, id, at, kind, s * CHANGE, dof))
    };
    // tried where the drawing stands, and what conflicts there near where it is singular
    let mut singular: Option<Option<Sketch>> = None;
    let moving: Vec<u32> = numbered.iter()
        .filter(|&&(id, at, kind)| {
            locked(sk, id, at, kind) || !surplus.contains(&id) && {
                let near = singular.get_or_insert_with(|| toward_dead_centre(sk, dof as usize));
                near.as_ref().is_some_and(|k| locked(k, id, at, kind))
            }
        })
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

/// **The linkage carried along its own motion to where it is nearest singular**: a parallelogram's
/// dead centre, its cranks in line with its bars.  A changed number may be answered only near
/// there — three equal parallel cranks on one straight bar, an outer one longer: no pose beside
/// the one drawn holds it, for its rows are as dependent as they were, and the bar turns off the
/// frame's line only where the cranks all but lie along it.  Carried both ways, each step settled,
/// and then closer by shorter steps; the pose given is beside the singular one and not at it,
/// where a solve could not tell which way to leave.  `None` where it comes no nearer one.
fn toward_dead_centre(sk: &Sketch, dof: usize) -> Option<Sketch> {
    let start = Pose::of(sk.clone(), dof, None)?;
    let first = start.stiffness;
    let near = |p: &Pose| p.stiffness <= NEAR * first;
    let mut best = start.clone();
    for way in [1.0, -1.0] {
        let mut at = start.clone();
        for v in &mut at.motion {
            *v *= way;
        }
        for _ in 0..STEPS {
            if near(&best) {
                break;
            }
            let Some(next) = at.carried(STEP, dof) else { break };
            if next.stiffness < best.stiffness {
                best = next.clone();
            }
            at = next;
        }
    }
    let mut step = STEP / 2.0;
    while !near(&best) && step > STEP / 20.0 {
        let closer = [step, -step].into_iter()
            .filter_map(|by| best.carried(by, dof))
            .find(|p| p.stiffness < best.stiffness);
        match closer {
            Some(p) => best = p,
            None => step /= 2.0,
        }
    }
    (best.stiffness < first / 2.0).then_some(best.sk)
}

/// A drawing where it stands solved: the least singular value its rows have past its motions, and
/// the motion, of unit length, it is carried along.
#[derive(Clone)]
struct Pose {
    sk: Sketch,
    stiffness: f64,
    motion: Vec<f64>,
}

impl Pose {
    /// `sk` as it stands, carried on the way it came (`along`), as near as its motions allow; with
    /// no way yet, along the one the stiffness changes fastest by, which of several freedoms is
    /// the linkage's own and not a turn of it whole.
    fn of(sk: Sketch, dof: usize, along: Option<&[f64]>) -> Option<Pose> {
        let mut sys = System::new(&sk);
        let z = sys.z0(&sk);
        let least = |sys: &mut System, z: &[f64]| {
            let d = sys.conditioned(z).rank_and_nullspace(RANK_TOL);
            let s = d.s.get(sys.n_free.checked_sub(dof + 1)?).copied()?;
            d.converged.then_some((s, d.vt))
        };
        let (stiffness, vt) = least(&mut sys, &z)?;
        let motions = null_tail(&vt, sys.n_free - dof);
        let h = 1e-4 * sys.extent.max(1.0);
        let mut motion = vec![0.0; sys.n_free];
        for j in 0..motions.cols {
            let v = motions.col(j);
            let much = match along {
                Some(way) => dot(way, &v),
                None if motions.cols == 1 => 1.0,
                None => {
                    let mut at = |h: f64| {
                        let z: Vec<f64> = z.iter().zip(&v).map(|(a, b)| a + h * b).collect();
                        least(&mut sys, &z).map(|(s, _)| s)
                    };
                    at(h)? - at(-h)?
                }
            };
            for (m, b) in motion.iter_mut().zip(&v) {
                *m += much * b;
            }
        }
        let n = norm(&motion);
        (n > 0.0).then(|| Pose { sk, stiffness, motion: motion.iter().map(|m| m / n).collect() })
    }

    /// Carried `by` of the drawing's extent along the motion, and settled there.
    fn carried(&self, by: f64, dof: usize) -> Option<Pose> {
        let mut sk = self.sk.clone();
        let mut sys = System::new(&sk);
        let by = by * sys.extent.max(1.0);
        let z: Vec<f64> =
            sys.z0(&sk).iter().zip(&self.motion).map(|(a, m)| a + by * m).collect();
        sk.set_x(&sys.full_x(&z));
        let settled = sys.solve(&mut sk, SolveOpts::default()).settled();
        settled.then(|| Pose::of(sk, dof, Some(&self.motion))).flatten()
    }
}
