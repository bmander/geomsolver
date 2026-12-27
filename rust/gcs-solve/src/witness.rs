//! Stage 4 — the witness configuration method (Michelucci & Foufou 2006).
//!
//! Structural analysis (Stage 2) cannot see dependencies that follow from geometric theorems
//! (three concurrent altitudes, an EqualLength cycle, Pappus).  A witness is a configuration with
//! the sketch's incidence structure but generic dimensions; the Jacobian there tells the truth
//! about the system:
//!
//! * rank deficiency in the rows = dependent constraints (theorem-induced ones included) — pivoted
//!   QR on Jᵀ picks a maximal independent set and, for each leftover equation, the equations it is
//!   implied by;
//! * the null space of J = the infinitesimal motions = exactly which DOFs remain and what they
//!   look like (rigid-body motions separated from internal ones, modes localised).
//!
//! The user's own sketch is often an adequate witness (it satisfies the incidences by
//! construction).  Otherwise we jitter every dimension the constraints declare and re-solve; if
//! that cannot converge we satisfy the incidence-type constraints alone from a perturbed start.
//! The rank test is relative, and pivoted QR is cross-checked against the SVD.

use crate::follow::Aside;
use crate::graph::{bipartite_components, BipComponents};
use crate::linalg::{absmax, dot, min_norm_lstsq, norm, null_tail, orthonormalize, rrqr, svd, Mat};
use crate::model::Sketch;
use crate::newton::Method;
use crate::rng::Rng;
use crate::solve::SolveOpts;
use crate::system::{System, RANK_TOL};
use std::collections::BTreeSet;

#[derive(Clone, Debug)]
pub struct Dependency {
    /// A dependent (redundant) equation's constraint.
    pub constraint: u32,
    /// Constraints whose equations span it.
    pub implied_by: Vec<u32>,
    /// Structural analysis could not see it.
    pub theorem: bool,
}

/// An infinitesimal motion: velocity per free parameter, scaled to unit max displacement.
#[derive(Clone, Debug)]
pub struct Motion {
    pub velocity: Vec<f64>,
    /// A rigid-body motion of the whole sketch.
    pub rigid: bool,
}

#[derive(Clone, Debug)]
pub struct WitnessReport {
    pub x_witness: Vec<f64>,
    /// The sketch itself served as witness.
    pub used_current: bool,
    pub numeric_rank: usize,
    pub dependencies: Vec<Dependency>,
    /// Null-space basis: rigid modes first, then internal DOFs.
    pub motions: Vec<Motion>,
    /// Free-parameter indices taking part in some motion.
    pub movable: Vec<usize>,
    /// How many of `numeric_rank` the settle test contributed: first-order motions blocked at
    /// second order — a tangency evaluated at its own contact point is a double root, and its
    /// "motion" walks straight back when the solver settles.  Not in `motions` and not DOF;
    /// `numeric_rank` already counts them, so nothing downstream adds it back.
    pub blocked: usize,
    /// The sketch Param index behind each column of a motion's velocity.
    pub params: Vec<u32>,
    pub warnings: Vec<String>,
}

impl WitnessReport {
    pub fn n_dof(&self) -> usize {
        self.motions.len()
    }
    pub fn n_internal_dof(&self) -> usize {
        self.motions.iter().filter(|m| !m.rigid).count()
    }

    pub fn summary(&self) -> String {
        let mut parts = vec![
            format!("witness rank {}", self.numeric_rank),
            format!(
                "{} DOF ({} internal, {} rigid-body)",
                self.n_dof(),
                self.n_internal_dof(),
                self.n_dof() - self.n_internal_dof()
            ),
        ];
        if !self.dependencies.is_empty() {
            let th = self.dependencies.iter().filter(|d| d.theorem).count();
            parts.push(format!(
                "{} dependent constraint(s){}",
                self.dependencies.len(),
                if th > 0 { format!(", {th} theorem-type") } else { String::new() }
            ));
        }
        parts.extend(self.warnings.iter().cloned());
        parts.join("; ")
    }

    /// The Params a motion actually moves.
    pub fn moving_params(&self, m: &Motion, rel: f64) -> Vec<u32> {
        let mx = {
            let a = absmax(&m.velocity);
            if a == 0.0 {
                1.0
            } else {
                a
            }
        };
        self.params
            .iter()
            .enumerate()
            .filter(|(i, _)| m.velocity[*i].abs() > rel * mx)
            .map(|(_, &p)| p)
            .collect()
    }
}

/// A configuration with the sketch's incidence structure and generic dimensions.  Leaves the
/// sketch's values and dimensions untouched.
pub fn make_witness(sk: &mut Sketch, seed: u32, jitter: f64, tol: f64) -> Vec<f64> {
    let x0 = sk.get_x();
    let saved_constraints = sk.constraints.clone();
    let mut rng = Rng::new(seed);

    // 1. generic dimensions (lengths scaled, angles offset), re-solved from current geometry
    let mut edits: Vec<(usize, usize, f64)> = Vec::new(); // (constraint index, arg, new value)
    for (ci, c) in sk.constraints.iter().enumerate() {
        // a dimension written in terms of a free variable states no number, so there is no
        // number to make generic: it is structure, and it stays exactly as it is.  A claim's
        // number is not an input either — no system reads it, so a jitter would measure nothing.
        // a set's derivative row (§6.21) reads its row's number only to differentiate it, so a
        // jitter of it would only make it and its row disagree
        if c.soft || !c.states_rows() || c.free.is_some() || c.along.is_some() {
            continue;
        }
        for (ai, _, kind) in c.dimensions() {
            let v = c.args[ai].num();
            let nv = if kind == crate::constraints::SpecKind::Length {
                v * (1.0 + jitter * rng.normal(0.0, 1.0))
            } else {
                v + jitter * rng.normal(0.0, 1.0)
            };
            edits.push((ci, ai, nv));
        }
    }
    for &(ci, ai, nv) in &edits {
        sk.constraints[ci].args[ai] = crate::constraints::Arg::Num(nv);
    }
    // nor a bound, which a witness's pose is free to break: it chooses the drawing's root, and a
    // witness solves for any (§9.6)
    sk.keep_rows(|c| !c.soft && c.bound.is_none());
    let mut sys = System::new(sk);
    let res = sys.solve(sk, SolveOpts { max_iter: 60, ..SolveOpts::default() });
    let z = sys.z0(sk);
    if res.success && sys.max_relative_residual(&z) <= tol {
        let xw = sk.get_x();
        sk.constraints = saved_constraints;
        sk.set_x(&x0);
        return xw;
    }
    // 2. incidences only (always satisfiable) from a perturbed start
    sk.set_x(&x0);
    // the free ones stay for the same reason, and because dropping them would leave the
    // unknowns they name in the parameter vector with no equation mentioning them
    sk.keep_rows(|c| c.dimensions().is_empty() || c.free.is_some());
    let sigma = 0.02 * sk.extent().max(1.0);
    sk.perturb(sigma, seed);
    let mut sys2 = System::new(sk);
    sys2.solve(sk, SolveOpts { max_iter: 60, ..SolveOpts::default() });
    let xw = sk.get_x();
    sk.constraints = saved_constraints;
    sk.set_x(&x0);
    xw
}

/// Rows of the null-space basis that are nonzero: the parameters taking part in some infinitesimal
/// motion of the configuration.
pub fn movable_columns(n: &Mat, rtol: f64) -> Vec<usize> {
    if n.rows == 0 || n.cols == 0 {
        return Vec::new();
    }
    let mut w = vec![0.0; n.rows];
    let mut wmax = 0.0f64;
    for i in 0..n.rows {
        w[i] = absmax(n.row(i));
        wmax = wmax.max(w[i]);
    }
    (0..n.rows).filter(|&i| w[i] > rtol * wmax).collect()
}

/// Rank, dependencies and motions of the sketch's constraint system at a witness.
///
/// How far the second-order settle test steps along a candidate motion, as a fraction of the
/// sketch's extent: far enough that a blocked contact's quadratic residual stands well clear of
/// the solve tolerance, small enough that a genuine motion stays in its own branch.
const SCREEN_STEP: f64 = 1e-2;
/// At most this many null directions are settle-tested per analysis — each test is a solve.
/// The columns come ordered by descending singular value, and a blocked contact's sigma is
/// set by how far the last solve stopped from the double root (~1e-9) where a genuine motion's
/// is roundoff (~1e-16), so the blocked ones are at the front and a cap loses nothing.
const SCREEN_MAX: usize = 8;
/// The part of the step a settle that does not hold it must come to rest at to say where the motion
/// goes: less is a double root's own slack, the root of the solve's tolerance.
const SCREEN_PART: f64 = 0.2;
/// How far a pose with the step held may stand off, in steps: farther is another assembly.
const SCREEN_FAR: f64 = 10.0;
/// The part of itself one motion runs across those found already, to be another: motions tried from
/// different cuts of the null space end along the same one but for how it bends in a step.
const SCREEN_APART: f64 = 0.3;
/// The settle test measures the geometry only at a solution; anywhere else it measures the
/// solve.  `screen` refuses to run above this, so no caller states the precondition again.
const SCREEN_SOLVED: f64 = 1e-9;

/// What a blocked motion is called wherever it is reported — one sentence, so the diagnosis
/// and the witness cannot word it two ways.
pub fn shaky_warning(n: usize) -> String {
    format!(
        "{n} first-order motion(s) blocked at second order (a double root: a tangency at its own \
         contact, or a number stated at the least or most it can be): rigid in practice, not \
         counted in the DOF"
    )
}

/// **Where a first-order motion takes the drawing** (`v`, a unit null direction in z): what it moved
/// by to a pose it holds at, or nothing where it goes nowhere — blocked at second order.  The
/// sketch is stepped a visible distance along `v` and let settle.  A genuine motion settles near
/// where it stepped; a double root — a tangency evaluated at its own contact point — has no
/// solution out there, and the settle walks back to where it started.  The sketch is restored
/// either way.
///
/// **One that walks back is asked again with the step held** (#1723): the settle goes the shortest
/// way, and back along a motion that bends more than it runs is shorter than out to it (Bennett's
/// linkage, two contacts sliding along one dip).  So the unknown the motion moves most is held
/// where it stepped, one way and the other, and the rest solved from where it stood — stepped too,
/// it may start past the pose two contacts merge at, and rest there.  Solved to the bar a drawing
/// at a solution is held to (`SCREEN_SOLVED`), the drawing stands there and the motion is real.
/// The solver's own tolerance is no such bar: what is blocked at third order is under it a step
/// out.
///
/// `rehome` is off: a re-homing solve rebuilds `sys` from the *stepped* pose, and the caller is
/// holding a null space whose rows are this system's columns.
///
/// **Only what the motion can reach is solved**, `reach`'s own system (`Reach`).
fn reached(
    sk: &mut Sketch,
    sys: &mut System,
    reach: &mut Reach,
    x0: &[f64],
    z0: &[f64],
    v: &[f64],
) -> Option<Vec<f64>> {
    let h = SCREEN_STEP * sys.extent.max(1.0);
    let opts = SolveOpts { max_iter: 40, rehome: false, ..SolveOpts::default() };
    let less = |z: &[f64]| -> Vec<f64> { z.iter().zip(z0).map(|(a, b)| a - b).collect() };
    let stepped: Vec<f64> = z0.iter().zip(v).map(|(a, b)| a + h * b).collect();
    sk.set_x(&sys.full_x(&stepped));
    reach.rest.set(sk);
    let res = reach.sys.solve(sk, opts);
    let z = reach.sys.z0(sk);
    let off = reach.sys.max_relative_residual(&z);
    reach.rest.give_back(sk);
    let settled = less(&sys.z0(sk));
    sk.set_x(x0);
    if !res.success {
        return Some(v.to_vec()); // nothing known of it: it stays a motion
    }
    let moved = norm(&settled) / h;
    if moved >= 0.5 {
        return Some(settled);
    }
    let most = (0..v.len()).max_by(|&i, &j| v[i].abs().total_cmp(&v[j].abs()))?;
    let held = sys.free[most] as usize;
    let out = [h, -h].into_iter().find_map(|h| {
        let mut z = z0.to_vec();
        z[most] += h * v[most];
        sk.set_x(&sys.full_x(&z));
        reach.rest.set(sk);
        sk.params[held].fixed = true;
        let mut out = System::new(sk);
        out.solve(sk, opts);
        let z = out.z0(sk);
        let off = out.max_relative_residual(&z);
        sk.params[held].fixed = false;
        reach.rest.give_back(sk);
        let went = less(&sys.z0(sk));
        sk.set_x(x0);
        (off <= SCREEN_SOLVED && norm(&went) <= SCREEN_FAR * h.abs()).then_some(went)
    });
    // part of the way is where the motion's real part goes, the rest of it blocked
    out.or_else(|| (moved >= SCREEN_PART && off <= SCREEN_SOLVED).then_some(settled))
}

/// **What a motion can reach, compiled alone where the drawing stands**: the connected `pieces` of
/// the statements it moves something of, the `rest` set aside — no row is shared between them, so
/// the settle of these is the whole's.  A drawing of thousands of unknowns with a handful of views
/// left turning asks one solve a view, each of that view alone; the motions of one piece share it.
struct Reach {
    pieces: BTreeSet<usize>,
    rest: Aside,
    sys: System,
}

impl Reach {
    /// `of` numbers each hard row and each free column of `sys` by its piece, and `row_c` says
    /// whose each row is.
    fn new(sk: &mut Sketch, sys: &System, of: &BipComponents, row_c: &[u32], pieces: BTreeSet<usize>)
        -> Reach {
        let beyond = |k: &usize| !pieces.contains(k);
        let ids: BTreeSet<u32> =
            row_c.iter().zip(&of.comp_row).filter(|(_, k)| beyond(k)).map(|(&c, _)| c).collect();
        let rest = Aside {
            rows: (0..sk.constraints.len()).filter(|&i| ids.contains(&sk.constraints[i].id)).collect(),
            params: sys.free.iter().zip(&of.comp_col).filter(|(_, k)| beyond(k))
                .map(|(&p, _)| p as usize).collect(),
        };
        rest.set(sk);
        let sys = System::new(sk);
        rest.give_back(sk);
        Reach { pieces, rest, sys }
    }
}

/// How many of the motions the solved system `sys` leaves to first order are blocked at second
/// (`screen`): what the diagnosis takes from the degrees of freedom.  None where the drawing is
/// past what its numbers are read whole at (`NUMERIC_MAX`).
pub(crate) fn blocked(sk: &mut Sketch, sys: &mut System) -> usize {
    if sys.n_free > crate::diagnose::NUMERIC_MAX {
        return 0;
    }
    let z = sys.z0(sk);
    let read = sys.conditioned(&z).rank_and_nullspace(crate::system::RANK_TOL);
    if !read.converged {
        return 0;
    }
    let (adj, row_c) = sys.structure();
    let cap = crate::graph::dulmage_mendelsohn(&adj, sys.n_free).rank.saturating_sub(read.rank);
    screen(sk, sys, (&adj, &row_c), &z, read.null(), cap).1
}

/// Settle-test the suspect columns of a null-space basis and drop the blocked ones: the
/// surviving basis, and how many went.
///
/// Every guard lives here so no caller repeats one.  The sketch must be at a solution, or the
/// settle measures the solve rather than the geometry.  And `cap` — how many rows the matching
/// cannot account for — bounds the *removals*, so a settle that lands short can never eat a
/// genuine DOF; at `cap` 0, where the numbers see every row the matching does, no solve runs.
///
/// No kind of constraint is asked for (#961).  A double root is any pose where two statements
/// meet without crossing, and a tangency at its own contact is only the one written as a word:
/// a circle of stated radius through two points a diameter apart (an arc of a half turn whose
/// ends and radius are all held) is the circles about its ends touching, and a coordinate held
/// where the circle runs square to it is the circle touching that line.  Neither carries a
/// tangency, and gated on one the first read a freedom and a surplus radius where there is
/// neither.
///
/// **The columns are one cut of the null space of many** (#1723), and a column is as a rule neither
/// blocked nor real but some of each: a point rigid between two bars laid straight, with another
/// swinging about it.  So what is counted is how many ways apart the drawing was found to go from
/// all of them, and a motion is blocked for each it is short of the columns; what is left is the
/// part of the null space along the ways found.
///
/// A candidate cannot be recognised any more cheaply than by trying it: at a solution reached
/// exactly, a double root's singular value is as small as a real freedom's, so there is nothing
/// in the spectrum to sort on.
///
/// `adj` and `row_c` are `sys.structure()`, which every caller has matched.
pub fn screen(
    sk: &mut Sketch,
    sys: &mut System,
    (adj, row_c): (&[Vec<usize>], &[u32]),
    z0: &[f64],
    null: Mat,
    cap: usize,
) -> (Mat, usize) {
    if cap == 0 || null.cols == 0 || sys.max_relative_residual(z0) > SCREEN_SOLVED {
        return (null, 0);
    }
    let x0 = sk.get_x();
    let piece = bipartite_components(adj, sys.n_free);
    let mut last: Option<Reach> = None;
    let tried = null.cols.min(SCREEN_MAX);
    // what is tried is read across the motions that are not, which are taken as real
    let beyond: Vec<Vec<f64>> = (tried..null.cols).map(|j| null.col(j)).collect();
    let mut real: Vec<Vec<f64>> = Vec::new();
    for j in 0..tried {
        let v = null.col(j);
        let pieces: BTreeSet<usize> =
            piece.comp_col.iter().zip(&v).filter(|(_, x)| **x != 0.0).map(|(&k, _)| k).collect();
        let reach = match last.take() {
            Some(r) if r.pieces == pieces => r,
            _ => Reach::new(sk, sys, &piece, row_c, pieces),
        };
        if let Some(mut to) = reached(sk, sys, last.insert(reach), &x0, z0, &v) {
            across(&mut to, &beyond);
            let long = norm(&to);
            if long > 0.0 && across(&mut to, &real) > SCREEN_APART * long {
                real.push(unit(to));
            }
        }
    }
    let blocked = (tried - real.len()).min(cap);
    if blocked == 0 {
        return (null, 0);
    }
    // the motions left: the real ones as the null space has them, then what of it they leave
    let mut kept: Vec<Vec<f64>> = beyond;
    let within: Vec<Vec<f64>> = real.iter().map(|r| {
        let mut w = vec![0.0; r.len()];
        for j in 0..null.cols {
            let v = null.col(j);
            let along = dot(&v, r);
            w.iter_mut().zip(&v).for_each(|(w, v)| *w += along * v);
        }
        w
    }).collect();
    for mut w in within.into_iter().chain((0..tried).map(|j| null.col(j))) {
        if kept.len() == null.cols - blocked {
            break;
        }
        if across(&mut w, &kept) > SCREEN_APART {
            kept.push(unit(w));
        }
    }
    let mut left = Mat::zeros(null.rows, kept.len());
    for (j, c) in kept.iter().enumerate() {
        for (i, x) in c.iter().enumerate() {
            left.set(i, j, *x);
        }
    }
    (left, blocked)
}

/// `v` less what of it lies along the orthonormal `basis`, and how long that is.
fn across(v: &mut [f64], basis: &[Vec<f64>]) -> f64 {
    for _ in 0..2 {
        for b in basis {
            let along = dot(v, b);
            v.iter_mut().zip(b).for_each(|(v, b)| *v -= along * b);
        }
    }
    norm(v)
}

fn unit(mut v: Vec<f64>) -> Vec<f64> {
    let n = norm(&v);
    v.iter_mut().for_each(|x| *x /= n);
    v
}


/// `over_ids` are the constraints the structural analysis already put in its over-determined
/// block; a dependency outside that set is theorem-type — invisible to the graph.
pub fn analyze_with(
    sk: &mut Sketch,
    sys: &mut System,
    x_witness: Option<Vec<f64>>,
    over_ids: &BTreeSet<u32>,
    tol: f64,
    seed: u32,
) -> WitnessReport {
    let x0 = sk.get_x();
    let used_current = if x_witness.is_none() {
        let z = sys.z0(sk);
        sys.max_relative_residual(&z) <= 1e-9
    } else {
        false
    };
    let xw = match x_witness {
        Some(x) => x,
        None => {
            if used_current {
                x0.clone()
            } else {
                make_witness(sk, seed, 0.05, 1e-8)
            }
        }
    };
    sk.set_x(&xw);
    let free_params: Vec<u32> = sys.free.iter().map(|&i| i as u32).collect();
    let z = sys.z0(sk);
    let j = sys.conditioned(&z);
    let (adj, row_c) = sys.structure();
    let (m, n) = (j.rows(), j.cols());
    let mut warnings: Vec<String> = Vec::new();
    if m == 0 || n == 0 {
        let identity = Mat::identity(n);
        let motions = classify_motions(&identity, &free_params, sk);
        sk.set_x(&x0);
        return WitnessReport {
            x_witness: xw,
            used_current,
            numeric_rank: 0,
            dependencies: Vec::new(),
            motions,
            movable: (0..n).collect(),
            blocked: 0,
            params: free_params,
            warnings,
        };
    }
    // rank: RRQR on Jᵀ (pivots = a maximal independent row set), cross-checked with the SVD that
    // also yields the null space
    let (rank_qr, piv) = j.independent_rows(tol);
    let d = j.rank_and_nullspace(tol);
    let mut rank_svd = d.rank;
    if !d.converged {
        warnings.push(
            "the SVD did not converge: the null space and the rank below are the QR's alone"
                .to_string(),
        );
        rank_svd = rank_qr; // do not let a failed factorisation drag the rank down to zero
    }
    let mut rank = rank_qr;
    if rank_qr != rank_svd {
        warnings.push(format!(
            "rank ambiguous: QR {rank_qr} vs SVD {rank_svd} (near-degenerate witness)"
        ));
        rank = rank_qr.min(rank_svd);
    }
    // dependent rows: the non-pivot rows, each expressed in the pivot rows' span (one
    // factorisation for all of them)
    let indep: Vec<usize> = piv[..rank].iter().map(|&x| x as usize).collect();
    let dep_rows: Vec<usize> =
        piv[rank..].iter().map(|&x| x as usize).filter(|&r| r < row_c.len()).collect();
    let mut deps: Vec<Dependency> = Vec::new();
    if !dep_rows.is_empty() && !indep.is_empty() {
        let a = j.select_rows(&indep).as_mat().transpose(); // n x rank
        let b = j.select_rows(&dep_rows).as_mat().transpose(); // n x |dep|
        let (coefs, _) = min_norm_lstsq(&a, &b, 1e-12); // rank x |dep|
        for (col, &r) in dep_rows.iter().enumerate() {
            let c = row_c[r];
            if deps.iter().any(|d| d.constraint == c) {
                continue;
            }
            let coef: Vec<f64> = (0..rank).map(|k| coefs.data[k * coefs.cols + col]).collect();
            let lim = 1e-6 * { let a = absmax(&coef); if a == 0.0 { 1.0 } else { a } };
            let mut order: Vec<(f64, usize)> =
                coef.iter().enumerate().map(|(k, v)| (v.abs(), k)).collect();
            order.sort_by(|x, y| y.0.partial_cmp(&x.0).unwrap());
            let mut implied: Vec<u32> = Vec::new();
            for (a, k) in order {
                if a <= lim {
                    continue;
                }
                let s2 = row_c[indep[k]];
                if s2 != c && !implied.contains(&s2) {
                    implied.push(s2);
                }
            }
            deps.push(Dependency { constraint: c, implied_by: implied, theorem: !over_ids.contains(&c) });
        }
    }
    let null = null_tail(&d.vt, rank);
    // second-order screen, only where it means something: the sketch at a solved pose serving
    // as its own witness.  A jittered witness carries the original dimensions, so "settle" has
    // nowhere honest to settle to there.
    let deficit = if used_current {
        crate::graph::dulmage_mendelsohn(&adj, n).rank.saturating_sub(rank)
    } else {
        0
    };
    let (null, blocked) = screen(sk, sys, (&adj, &row_c), &z, null, deficit);
    if blocked > 0 {
        warnings.push(shaky_warning(blocked));
    }
    let motions = classify_motions(&null, &free_params, sk);
    let movable = movable_columns(&null, 1e-8);
    sk.set_x(&x0);
    WitnessReport {
        x_witness: xw,
        used_current,
        // the rank at this configuration, second order included — so this and `n_dof` agree
        numeric_rank: rank + blocked,
        dependencies: deps,
        motions,
        movable,
        blocked,
        params: free_params,
        warnings,
    }
}

pub fn analyze(sk: &mut Sketch, x_witness: Option<Vec<f64>>, seed: u32) -> WitnessReport {
    let mut sys = System::new(sk);
    // the structural over-block, so a dependency the graph *can* see is not reported as
    // theorem-type.  `diagnose_with` passes the set it already has; standing alone we compute it,
    // rather than passing an empty set and labelling every dependency invisible to the graph.
    let over = structural_over(&mut sys);
    analyze_with(sk, &mut sys, x_witness, &over, RANK_TOL, seed)
}

/// Constraints in the Dulmage–Mendelsohn over-determined block — the redundancy structural
/// analysis can see for itself.
pub fn structural_over(sys: &mut System) -> BTreeSet<u32> {
    let (adj, row_c) = sys.structure();
    let dm = crate::graph::dulmage_mendelsohn(&adj, sys.n_free);
    dm.over_rows.iter().map(|&r| row_c[r]).collect()
}

/// Split the null space into rigid-body modes (translations/rotation of everything that can move
/// together) and internal DOFs; localise the internal ones (sparse basis).
fn classify_motions(null: &Mat, params: &[u32], sk: &Sketch) -> Vec<Motion> {
    let (n, d) = (null.rows, null.cols);
    if d == 0 {
        return Vec::new();
    }
    // rigid-body generators, from the model's own parameter identity (not from names)
    // axis[param] = (which coordinate, x, y)
    let mut axis: Vec<Option<(u8, f64, f64)>> = vec![None; sk.params.len()];
    for i in 0..sk.points.len() {
        let (x, y) = sk.point_xy(i);
        let p = &sk.points[i];
        axis[p.x as usize] = Some((0, x, y));
        axis[p.y as usize] = Some((1, x, y));
    }
    let (mut cx, mut cy) = (0.0, 0.0);
    if !sk.points.is_empty() {
        for i in 0..sk.points.len() {
            let (x, y) = sk.point_xy(i);
            cx += x;
            cy += y;
        }
        cx /= sk.points.len() as f64;
        cy /= sk.points.len() as f64;
    }
    let mut tx = vec![0.0; n];
    let mut ty = vec![0.0; n];
    let mut rot = vec![0.0; n];
    for (i, &p) in params.iter().enumerate() {
        // a radius: invariant under rigid motions
        let Some((which, x, y)) = axis[p as usize] else { continue };
        if which == 0 {
            tx[i] = 1.0;
            rot[i] = -(y - cy);
        } else {
            ty[i] = 1.0;
            rot[i] = x - cx;
        }
    }
    // N has orthonormal columns, so a vector lies in its span iff the projection keeps its norm
    let in_null = |v: &[f64]| -> bool {
        let mut s = 0.0;
        for jj in 0..d {
            let mut acc = 0.0;
            for i in 0..n {
                acc += null.data[i * d + jj] * v[i];
            }
            s += acc * acc;
        }
        s.sqrt() >= (1.0 - 1e-6) * norm(v)
    };
    let scaled = |v: &[f64]| -> Vec<f64> {
        let mx = {
            let a = absmax(v);
            if a == 0.0 {
                1.0
            } else {
                a
            }
        };
        v.iter().map(|x| x / mx).collect()
    };
    let mut rigid: Vec<Vec<f64>> = Vec::new();
    for v in [&tx, &ty, &rot] {
        if v.iter().any(|&a| a != 0.0) && in_null(v) {
            rigid.push(scaled(v));
        }
    }
    let mut motions: Vec<Motion> =
        rigid.iter().map(|v| Motion { velocity: v.clone(), rigid: true }).collect();

    let ni: Mat = if !rigid.is_empty() {
        // internal DOFs = the null space minus the rigid span
        let q = orthonormalize(&rigid, 1e-12);
        let mut m = null.clone();
        for qv in &q {
            let mut proj = vec![0.0; d];
            for jj in 0..d {
                let mut acc = 0.0;
                for i in 0..n {
                    acc += qv[i] * m.data[i * d + jj];
                }
                proj[jj] = acc;
            }
            for i in 0..n {
                for jj in 0..d {
                    m.data[i * d + jj] -= qv[i] * proj[jj];
                }
            }
        }
        let sv = svd(&m, true);
        // N orthonormal: an absolute threshold is right here
        let keep: Vec<usize> = (0..sv.s.len()).filter(|&jj| sv.s[jj] > 1e-6).collect();
        let mut out = Mat::zeros(n, keep.len());
        for i in 0..n {
            for (c, &jj) in keep.iter().enumerate() {
                out.data[i * keep.len().max(1) + c] = sv.u.data[i * sv.u.cols + jj];
            }
        }
        out
    } else {
        null.clone()
    };

    if ni.cols > 0 {
        // localise: rotate the basis so each mode is 1 at a pivot parameter and 0 at the others
        let k = ni.cols;
        let (_, piv) = rrqr(&ni.transpose(), 1e-10);
        let rows: Vec<usize> = piv[..k].iter().map(|&x| x as usize).collect();
        let a = ni.select_rows(&rows).transpose(); // k x k
        let b = ni.transpose(); // k x n
        let (sol, _) = min_norm_lstsq(&a, &b, 1e-12); // k x n
        for c in 0..k {
            let v: Vec<f64> = (0..n).map(|i| sol.data[c * sol.cols + i]).collect();
            motions.push(Motion { velocity: scaled(&v), rigid: false });
        }
    }
    motions
}

/// The solver method witness construction uses (the default everywhere).
pub const WITNESS_METHOD: Method = Method::DogLeg;
