//! Solving and interactive dragging.
//!
//! `System::solve` is a document's solve: a minimisation (`System::solve_compiled`, retried by
//! `RETRIES`), its curve contacts re-homed, its constants read again where it ends, a failure
//! recovered by `RECOVERIES`, and a bound it breaks steered (`bounds`), as is an orientation the
//! document states (`orientations`, #157).  The block-triangular
//! pass and its root search are `blocks`; the drags `drag`, and a body turned whole `turn`.

mod blocks;
mod bounds;
mod drag;
mod orientations;
pub mod ranged;
mod turn;

use crate::fmath::Det;
pub use bounds::cross_bounds;
pub use bounds::{bound_reading, bound_tol, bounds_hold, claim_reading, BoundReading};
pub use drag::{Drag, PullPolish, RadiusDrag, Triangle};
pub use orientations::{
    broken as orientations_broken, orientations_hold, plane as orientation_plane,
    triangle as orientation_triangle, turn as orientation_turn,
};
pub(crate) use orientations::{mirrored as orientation_mirrored, stand as orientations_stand};
pub use turn::{TurnDrag, Turning};

use crate::curve;
use crate::model::Sketch;
use crate::newton::{self, Info, Method};
use crate::system::{Stop, System};

/// A `SolveResult::status` of its own: every row holds, and a bound does not (§9.6).
pub const BOUND_BROKEN: i32 = 5;

/// A `SolveResult::status` of its own: every row holds, and a line one of them reads only by its
/// direction (a tangency, `parallel`, a point on it, …) has no length (#479, `collapsed`), or the
/// curve one is tangent to has none at the contact (#70, a cusp).
pub const COLLAPSED: i32 = 6;

/// A `SolveResult::status` of its own: every row holds, and an orientation the document states
/// does not (§9.6, #157).
pub const ORIENTATION_BROKEN: i32 = 7;

/// A `SolveResult::status` of its own: every row holds, and a radius is less than nothing
/// (`System::positive`).
pub const NEGATIVE_RADIUS: i32 = 8;

/// A `SolveResult::status` of its own: the drawing ran off, and its rows hold only by the size it
/// ran to (`unless_run_off`).
pub const RUN_OFF: i32 = 9;

/// A `SolveResult::status` of its own: every row holds, and a relation is held to a trace at a
/// place its motion does not come to (`unreached`).
pub const UNREACHED: i32 = 12;

/// How many times a document solve that ends on a negative radius is solved on from there with its
/// sign turned (`System::positive`).
const TURNS: usize = 3;

/// The radii of the drawing's circles and arcs that are its to find and stand at less than nothing,
/// as parameters.
pub(crate) fn negative_radii(sk: &Sketch) -> Vec<u32> {
    let mut out: Vec<u32> = sk.circles.iter().map(|c| c.radius)
        .chain(sk.arcs.iter().map(|a| a.radius))
        .filter(|&r| sk.params[r as usize].value < 0.0 && !sk.params[r as usize].fixed)
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Whether a radius the drawing finds is negative (`negative_radii`).
pub fn radius_negative(sk: &Sketch) -> bool {
    !negative_radii(sk).is_empty()
}

/// The status of a solve that ended where no `least` the document states is met (§9.13, #74).
pub const NOT_LEAST: i32 = 11;

/// `res`, of a drawing whose rows it met and whose `least` is not.
pub(crate) fn unleast(res: SolveResult) -> SolveResult {
    SolveResult { success: false, status: NOT_LEAST,
                  message: "no least of a number the drawing states is found".into(), ..res }
}

/// A `SolveResult::status` of its own: every row holds, and a limit along a parameter does not, or
/// has no answer (§9.6, #74).
pub const LIMIT_BROKEN: i32 = 10;

/// How short, over the drawing's extent, a line a row reads by its direction may be and still be
/// a line (`collapsed`): the solve's own relative tolerance, as a bound's.
pub(crate) const COLLAPSE_TOL: f64 = 1e-6;

/// **The residual of a row, over its own units, within which a drawing is solved**
/// (`SolveOpts::acceptance_tol`): so a point stands off a circle it is held on by as much as this of
/// the drawing's extent.
pub const SOLVED: f64 = 1e-6;

/// The step, relative to the size of the unknowns, below which a document's minimisation stops
/// (`System::tolerances`): two poses nearer than that are one to the solve, which takes no step
/// between them — what an evaluated solid's shape is compared to (`solid::ShapeKey`, #498).
pub const XTOL: f64 = 1e-12;

/// How many times larger or smaller than the extent a system was compiled at a failed solve's
/// pose must be for it to be compiled again at that size (`System::resized`).
pub const RESIZE: f64 = 4.0;

/// How many times a solve that ends on a root of the constants it was compiled with, and no
/// root of the drawing's, is solved on from there (`System::solve_unsteered`).
pub(super) const REFRAMES: usize = 3;

/// Whether a row of the drawing has constants read off the pose (`CKind::reads_pose`): only then
/// are they read again as a solve goes (`REFRAMES`, the block pass).  A peg the drawing places is
/// one of its curve's (`Sketch::pegs_placed`).
fn reads_pose(sk: &Sketch) -> bool {
    sk.pegs_placed() || sk.constraints.iter().any(|c| c.kind.reads_pose() && c.states_rows())
}

/// **A tangency at a contact is no tangency along a line of no length** (#479), **nor is a
/// `parallel` or a `perpendicular`**, in a view or in space (#496), **nor does such a line hold a
/// point or mirror a pair** (#495): every acting constraint, by
/// id, whose row reads a line only by its direction (`Constraint::direction_lines`) where that
/// line is shorter, in space, than `COLLAPSE_TOL` of the extent.  The rows read the line's unit
/// direction, so a shrinking line is no nearer their root; but a line of no length has no
/// direction, and its floored unit is nil, so each still holds there whatever else: a run tangent
/// at both its ends held together where its two rounds cross, a rectangle's side pinned to a
/// point.  One that says which way the line runs (`Constraint::sensed_lines`) holds at none, but
/// at one a millionth of a millionth long it does (#1056), which is no direction either.  A document solve ending there is a
/// failed solve, recovered as any is (`RECOVERIES`, whose solve is never kept collapsed), else
/// fails (`COLLAPSED`), never reported solved.
///
/// A tangency at a cusp is the same hole on the curve's side (#70, `at_cusps`), and is listed.
pub fn collapsed(sk: &Sketch) -> Vec<u32> {
    let floor = COLLAPSE_TOL * sk.extent();
    let cusps = at_cusps(sk);
    sk.constraints.iter().filter(|c| c.acts())
        .filter(|c| c.direction_lines().chain(c.sensed_lines()).any(|l| short(sk, l, floor))
            || cusps.contains(&c.id))
        .map(|c| c.id)
        .collect()
}

/// Whether line `l` is no longer, in space, than `floor`.
fn short(sk: &Sketch, l: usize, floor: f64) -> bool {
    let ln = &sk.lines[l];
    !(crate::space::distance(sk.world_point(ln.p1 as usize), sk.world_point(ln.p2 as usize))
        > floor)
}

/// Whether any of `lines` has no length, by `collapsed`'s measure: what a block's root is judged
/// by (`blocks::Search::holds`).
fn any_short(sk: &Sketch, lines: &[usize]) -> bool {
    let floor = COLLAPSE_TOL * sk.extent();
    lines.iter().any(|&l| short(sk, l, floor))
}

/// **A tangency at a cusp is no tangency** (#70): every acting tangency of a curve and a line, by
/// id, whose contact stands where the curve stops, `C′(t) = 0` — an involute's start on its base
/// circle, where the profile a rack cuts turns back.  The row reads `C′` across the line, so there
/// it holds for every line through the point.  A speed is nil where, held over the curve's whole
/// interval, it would run less than `COLLAPSE_TOL` of the extent.
fn at_cusps(sk: &Sketch) -> Vec<u32> {
    use crate::constraints::{Arg, CKind};
    let floor = COLLAPSE_TOL * sk.extent();
    let slow = |c: &crate::constraints::Constraint| {
        let Some(Arg::Ent(e)) = c.args.first() else { return false };
        let (from, to) = match c.kind {
            CKind::CurveTangentLine => sk.curve_domain(e.i()),
            CKind::SplineTangentLine => {
                let knots = &sk.splines[e.i()].knots;
                (knots.first().copied().unwrap_or(0.0), knots.last().copied().unwrap_or(1.0))
            }
            _ => return false,
        };
        // the row's second component is `C′ × d̂` for the line's unit `d̂`, its ends the last four
        // columns: read against a line along each axis, it is each component of `C′`
        let mut v = c.local_values(sk);
        let ends = v.len() - 4;
        let mut across = |d: [f64; 2]| {
            v[ends..].copy_from_slice(&[0.0, 0.0, d[0], d[1]]);
            c.residual(sk, &v)[1]
        };
        let speed = across([1.0, 0.0]).dhypot(across([0.0, 1.0]));
        speed * (to - from).abs() <= floor
    };
    sk.constraints.iter().filter(|c| c.acts() && c.along.is_none() && slow(c)).map(|c| c.id)
        .collect()
}

/// **A place on a trace its motion does not come to** (#1636): each acting relation, by id, held to
/// a point's trace past where the trace stops, carried there from where the drawing stands
/// (`locus::carry`), with the place it asks for, where the motion stops and why.  Its row reads the
/// linkage where it stopped, so the relation holds of a point the trace never passes.  A document
/// solve ending there is a failed solve (`UNREACHED`), and the diagnosis names these
/// (`Diagnosis::out_of_reach`).
pub fn unreached(sk: &Sketch) -> Vec<(u32, String)> {
    use crate::constraints::SpecKind;
    let stopped = |c: &crate::constraints::Constraint| -> Option<String> {
        let (at, over, stop) = if let Some((e, t)) = c.family_contact() {
            let u = sk.params[t as usize].value;
            (u, sk.curve_over(e.i()), sk.curve_halt(e.i(), u)?)
        } else {
            let (e, t) = c.contact_at(c.kind.contact_on(SpecKind::Traced))?;
            let u = sk.params[t as usize].value;
            (u, sk.traced.get(e.i())?.over.first()?.clone(), crate::traced::halt(sk, e.i(), u)?)
        };
        Some(format!("it asks for the place at {}, and the motion does not come there: {}",
                     crate::follow::at_text(&over, at, sk.units), stop.text(&over, sk.units)))
    };
    sk.constraints.iter().filter(|c| c.acts()).filter_map(|c| Some((c.id, stopped(c)?))).collect()
}

/// `res` judged as a document's answer: one that holds every row with a line a row reads by its
/// direction of no length is no solution (`collapsed`), nor one with a relation held to a trace at a
/// place it does not come to (`unreached`).
fn unless_collapsed(sk: &Sketch, mut res: SolveResult) -> SolveResult {
    if res.success && !collapsed(sk).is_empty() {
        res.success = false;
        res.status = COLLAPSED;
        res.message = if at_cusps(sk).is_empty() {
            newton::status_message(COLLAPSED).to_string()
        } else {
            "a tangency stands at a cusp of its curve, where the curve has no direction".to_string()
        };
    }
    if res.success && !unreached(sk).is_empty() {
        res.success = false;
        res.status = UNREACHED;
        res.message = newton::status_message(UNREACHED).to_string();
    }
    res
}

/// **A drawing that ran off is not solved by how far it ran.**  A row is judged over its own size,
/// so one that comes to a number and not to nothing as a point goes to infinity — `|p − q| − d`
/// with `p` and `d` going together, 1.5 mm off at every size — reads as holding from far enough
/// out.  So a document solve that ended more than `RESIZE` times as wide as it `began` holds only
/// where what it is off by would be within the tolerance too had it been let fall as the square of
/// how far the drawing ran: a length left over falls as that distance, and a rate of an angle, which
/// a tangency to a set stated by one is, faster (a cone's tip 196 m off read as touching, #1798).  A
/// drawing that grew to its own size from a heap of seeds has converged, and is off by rounding.
fn unless_run_off(sk: &Sketch, mut res: SolveResult, began: f64) -> SolveResult {
    let (began, now) = (began.max(1.0), sk.extent());
    if res.success && now > RESIZE * began
        && !(res.max_residual * (now / (RESIZE * began)).dpowi(2) <= SOLVED)
    {
        res.success = false;
        res.status = RUN_OFF;
        res.message = newton::status_message(RUN_OFF).to_string();
    }
    res
}

#[derive(Clone, Debug)]
pub struct SolveResult {
    /// Hard residuals satisfy the caller's acceptance tolerance. This is independent
    /// of why the numerical iteration stopped (`status`).
    pub success: bool,
    pub status: i32,
    pub message: String,
    /// Over all residuals, soft ones included.
    pub residual_norm: f64,
    /// Over hard residuals only — what "solved" means.
    pub max_residual: f64,
    pub nfev: i32,
    pub njev: i32,
    /// Filled in by the bindings, which own the clock.
    pub time_s: f64,
    pub method: String,
    pub iterations: i32,
    /// Numerical rank of J at the solution (dense path).
    pub rank: Option<i32>,
}

impl SolveResult {
    /// The pose is a solve's answer: accepted, *and* stopped for a reason other than the
    /// iteration limit.  A DogLeg still descending when its budget runs out can be under
    /// `acceptance_tol` in an ill-conditioned direction and a thousandth of the extent from the
    /// solution; it is a success, and not settled (docs/iteration-limit-rescue-plan.md).
    pub fn settled(&self) -> bool {
        self.success && self.status != 4
    }

    /// What the solve came to, in the words every surface reports it in (#449): *solved* only
    /// where it settled, since a stop on the iteration limit is no answer however small its
    /// residual reads.
    pub fn outcome(&self) -> &'static str {
        if self.settled() {
            "solved"
        } else if self.success {
            "stopped at the iteration limit"
        } else {
            "did not solve"
        }
    }

    pub fn plain(method: &str, success: bool, max_residual: f64, nfev: i32) -> SolveResult {
        SolveResult {
            success,
            status: 0,
            message: method.to_string(),
            residual_norm: max_residual,
            max_residual,
            nfev,
            njev: 0,
            time_s: 0.0,
            method: method.to_string(),
            iterations: 0,
            rank: None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SolveOpts {
    pub method: Method,
    /// The residual, in each row's own units (`System::row_scale`), below which the iteration
    /// stops. This is separate from the hard-row acceptance criterion below.
    pub tol: f64,
    /// Finite positive hard-row residual limit for success and the DogLeg-to-LM retry.
    /// Defaults to the interactive solver's 1e-6. Analytic geometry can require tighter
    /// accuracy without choosing an optimizer or reimplementing the retry policy.
    /// This scaled equation residual is not a bound on spatial position error.
    pub acceptance_tol: f64,
    pub max_nfev: i32,
    pub writeback: bool,
    pub max_iter: i32,
    pub dense: Option<bool>,
    /// Put curve contacts back on their curves and rebuild when one has moved to another span.
    /// True everywhere except where the caller owns a *pair* of systems that have to stay in
    /// step — `PullPolish`, which re-homes both of its own.
    pub rehome: bool,
    /// Rerun an unconverged DogLeg solve with LM, from the start it had — a stall is a
    /// stationary point, so restarting *there* learns nothing on either method.  True except in
    /// the per-frame drag systems, whose cost per frame is bounded on purpose (and whose pull is
    /// a compromise that rarely "converges" by the hard rows' measure anyway).
    pub retry: bool,
    /// Whether and when the equations are solved block by block, in their block-triangular
    /// order (`System::block_order`), before a whole-system polish.  See `BlockMode`.
    pub blocks: BlockMode,
}

/// When a solve takes the block-triangular path: each strongly connected block of the equations
/// minimised on its own, in order, every column it does not own held where the blocks before it
/// put them, and then one whole-system DogLeg from there (the *polish*, which also settles the
/// over- and under-determined parts no block holds).  Only a DogLeg solve takes it, and never a
/// system of fewer than two blocks, where the pass would be the whole-system solve again.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockMode {
    /// After a whole-system DogLeg that did not settle (`SolveResult::settled`) and before the LM
    /// retry, only with `retry`: kept only if it succeeds after a failure, and only if it settles
    /// after a stop on the iteration limit (`System::block_rescue`).  A document the whole-system
    /// solve settles never sees it.  A failure is tried a part at a time as well, whatever its
    /// blocks, and so is a solve still going after `PATIENCE` iterations
    /// (`System::whole_or_parts`).
    Rescue,
    /// Before the whole-system DogLeg — the block pass and its polish first, with the plain
    /// DogLeg and then LM as the retries.  For measuring; not the default.
    First,
    /// Never.
    Off,
}

impl SolveOpts {
    /// Whether this is a document's solve, not a drag's frame: it retries (`retry`) and writes
    /// its answer back (`writeback`), so it may be recovered, read again where it ends and
    /// steered.
    pub fn document(&self) -> bool {
        self.retry && self.writeback
    }
}

/// What a failed document solve is tried again under, in order, each only while the solve has
/// not succeeded (`System::solve`): at the drawing's own size, then with its charts gauged where
/// it ended.  Each says whether it applies, setting up the sketch the system is compiled from
/// again, and where that solve starts and what is put back where it fails (`Recovery`).  (A
/// contact on an envelope or a meshing needs none: it is seeded where its block comes up,
/// `blocks::seed_contacts`.)  Then its regions are meshed where it ended, up to `REMESHES`
/// times (`System::remeshed`).  None is tried where a requirement is out of reach where the
/// solve ended (`Stop::OutOfReach`): each would solve again toward the same extreme.
const RECOVERIES: [fn(&System, &mut Sketch, &[f64]) -> Option<Recovery>; 3] =
    [System::resized, System::recharted, System::parted];

/// How far apart the ends of a line that starts with no length are put, of the extent, or two
/// points that start as one, of the length stated between them (`System::parted`), and which way:
/// along neither axis of a view, nor evenly between them, so that no row square to or along one is
/// at a stationary point there.
const PARTED: [f64; 2] = [0.054, 0.084];

/// How many times a failed document solve folded on its regions' meshes is meshed again where
/// it ended and solved on (`System::remeshed`), each kept only nearer to holding: enough for a
/// drawing started folded — on a mesh an earlier solve made, the drawing since put back — to be
/// meshed where it stands and then again where that mesh folds.
const REMESHES: usize = 3;

/// **The sketch's meshes made again by `make`** (`Sketch::remesh`, `Sketch::refine`), as a
/// recovery solved on from where it stands; none where `make` made none.  The meshes are all it
/// changes, so the sketch is copied only where one was made, its old meshes put in the copy.
fn remade(sk: &mut Sketch, make: fn(&mut Sketch) -> bool) -> Option<Recovery> {
    let (meshed, at) = (sk.meshed.clone(), sk.meshed_at.clone());
    if !make(sk) {
        return None;
    }
    let mut before = sk.clone();
    (before.meshed, before.meshed_at) = (meshed, at);
    Some(Recovery { from: None, back: Back::Sketch(Box::new(before)) })
}

/// One recovery of a failed document solve (`RECOVERIES`): the system compiled again where the
/// sketch stands, solved on from `from` (where it stands, when `None`), and kept only where that
/// succeeds; else `back` puts the sketch back as it was (`System::recompiled`).
struct Recovery {
    from: Option<Vec<f64>>,
    back: Back,
}

/// What a recovery that fails puts back (`Recovery::back`).
enum Back {
    /// The pose the failed solve ended at.
    Pose(Vec<f64>),
    /// The whole sketch, where the recovery changed more than its pose.
    Sketch(Box<Sketch>),
}

/// How a DogLeg document solve that did not come out is tried again (`System::solve_compiled`),
/// each in turn where it is wanted (`System::wants`), on what the tries before it left.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Retry {
    /// The block pass, after a DogLeg that did not settle, under `BlockMode::Rescue`
    /// (`System::block_rescue`).
    Rescue,
    /// The plain whole-system DogLeg from the start, after a failure under `BlockMode::First`,
    /// which ran the block pass already; the better pose kept.
    DogLeg,
    /// LM from the start, after a failure.  DogLeg is a local method, and a squared kernel's full
    /// Gauss–Newton step can overshoot clean out of the solution's basin — a rectangle carrying
    /// its redundant perpendiculars, asked for its second side length, stalls in a residual
    /// minimum that is no solution.  LM's damping takes the gradient path and converges; the
    /// stall itself is a stationary point, so the retry is from the start the first run had, and
    /// the better pose is kept.
    Lm,
}

/// The retries, in the order they are tried.
const RETRIES: [Retry; 3] = [Retry::Rescue, Retry::DogLeg, Retry::Lm];

/// How many iterations a document's whole-system DogLeg runs before its parts are tried apart
/// (`System::whole_or_parts`): a drawing seeded near where it solves takes ten or twenty.
const PATIENCE: i32 = 25;

impl Default for SolveOpts {
    fn default() -> SolveOpts {
        SolveOpts {
            method: Method::DogLeg,
            tol: 1e-14,
            acceptance_tol: SOLVED,
            max_nfev: 0,
            writeback: true,
            max_iter: 100,
            dense: None,
            rehome: true,
            retry: true,
            blocks: BlockMode::Rescue,
        }
    }
}

impl System {
    /// Solve, and put any curve contact back on the curve it names.
    ///
    /// A compiled system names one span of a spline in its columns, and the parameter that chose
    /// that span is itself an unknown the solve moves — so a contact can finish on a different
    /// piece of the curve than it started on, or off the end of it entirely.  Either way the
    /// columns are no longer the ones the answer belongs to, and the system rebuilds itself; a
    /// parameter pinned to the end of its curve is held for the retry, since free it walks
    /// straight back off the end and nothing is learned.  Neither can happen many times and
    /// `curve::MAX_REHOME` bounds it regardless.
    ///
    /// This is the one place the rule lives, so every caller gets it — the one-shot `solve`, the
    /// plan solver's fallback and a front end that compiled a system for itself alike.
    pub fn solve(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        let res = self.solve_steered(sk, opts);
        // a filled body's last row read is let go: its mesh, its factors, its stiffness
        if opts.document() {
            crate::interior::forget();
        }
        // a circle's gauge taken again where the normal now stands: it moves nothing a row
        // reads but the gauge's own, which still holds (`Sketch::retake_round_gauges`)
        if sk.retake_round_gauges() {
            self.resync(sk);
        }
        if opts.document() && res.success {
            self.land_where_read(sk, opts);
        }
        res
    }

    /// **A document solve ends where the elaboration read the drawing's solids** (#1980), where it
    /// came back within its step tolerance of there (`Sketch::stand_where_read`) and the rows
    /// hold there too.
    fn land_where_read(&mut self, sk: &mut Sketch, opts: SolveOpts) {
        let solved = sk.get_x();
        if !sk.stand_where_read() {
            return;
        }
        let z = self.z0(sk);
        if !(self.max_relative_residual(&z) < opts.acceptance_tol) {
            sk.set_x(&solved);
        }
        self.resync(sk);
    }

    fn solve_steered(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        // a document solve over bounds starts where it may be steered back to (§9.6), and one
        // that fails is tried again from there (`RECOVERIES`)
        self.rootless.clear();
        self.searched = 0;
        // a `least` is met last, from where the other rows leave the drawing: its own are none
        // until then (#74)
        let least = opts.document() && crate::least::lowers(sk)
            && !crate::least::kept(sk);
        let drawn = if least { sk.get_x() } else { Vec::new() };
        if least && !sk.leasts.is_empty() {
            sk.leasts.clear();
            *self = System::new(sk);
        }
        // a number bounds alone read stands where they hold once the rows do
        if least && self.solve_unsteered(sk, opts).success && crate::least::raise(sk) {
            *self = System::new(sk);
        }
        let steers = opts.document()
            && (sk.constraints.iter().any(|c| c.bound.is_some() && !c.claim)
                || !sk.orientations.is_empty());
        let start = if opts.document() { sk.get_x() } else { Vec::new() };
        let began = if opts.document() { sk.extent() } else { 0.0 };
        // a surface refused where the drawing stood is asked again, not refused for good (#379)
        if opts.document() && sk.unrefused() {
            *self = System::new(sk);
        }
        let mut res = self.solve_unsteered(sk, opts);
        if opts.document() {
            res = unless_run_off(sk, unless_collapsed(sk, res), began);
            // a requirement out of reach where the solve stopped is met by no recovery
            if !matches!(self.stop, Stop::OutOfReach(_)) {
                for recovery in RECOVERIES {
                    if res.success {
                        break;
                    }
                    if let Some(again) = recovery(self, sk, &start) {
                        res = self.recompiled(sk, opts, res, again, false, began).0;
                    }
                }
                for _ in 0..REMESHES {
                    if res.success {
                        break;
                    }
                    let Some(again) = self.remeshed(sk) else { break };
                    let kept;
                    (res, kept) = self.recompiled(sk, opts, res, again, true, began);
                    // put back: meshing there again comes to the same
                    if !kept {
                        break;
                    }
                }
            }
        }
        if opts.document() && !res.success {
            res = self.at_own_sizes(sk, opts, res, began);
        }
        // a filled body's driving row solved coarse first is meshed finer where it holds, and
        // solved on from there, to a reading's own size (#567)
        while opts.document() && res.success {
            let Some(again) = self.refined(sk) else { break };
            let kept;
            (res, kept) = self.recompiled(sk, opts, res, again, false, began);
            if !kept {
                break;
            }
        }
        res = self.resampled(sk, opts, res);
        res = self.retraced(sk, opts, res);
        self.stopped_from = (opts.document() && !res.success).then(|| start.clone());
        // what the recoveries leave is judged already; a steer moves it again.  The lines are
        // named where it is reported (`Diagnosis::collapsed`), not here
        if steers && res.success {
            // steered again where reading the traces again moved the drawing
            for _ in 0..curve::MAX_REHOME {
                let steered = self.steer(sk, opts, start.clone(), res);
                res = unless_collapsed(sk, steered);
                res = self.resampled(sk, opts, res);
                let stood = sk.get_x();
                res = self.retraced(sk, opts, res);
                if !res.success || sk.get_x() == stood {
                    break;
                }
            }
        }
        // where the rows alone lead to no start for it, the numbers they leave free are held first
        let held = (least && !res.success).then(|| crate::least::from_hints(sk, &drawn, opts));
        if let Some(met) = held.flatten() {
            res = met;
            *self = System::new(sk);
        } else if least && res.success {
            if !crate::least::settle(sk) {
                res = unleast(res);
            }
            *self = System::new(sk);
        }
        res
    }

    /// **A marched surface is sampled finely enough where the solve holds** (#379): the count of
    /// pieces is fixed while a solve runs, so what its rows read does not jump, and is checked
    /// where a document solve ends (`Sketch::resample`, `lines::settle`).  Where a surface wants
    /// more the drawing is compiled again and solved on from there, until the count stands.  One
    /// the most pieces do not hold is read no more, so a drawing with a contact on it does not
    /// solve: never put back on the coarse surface, which is no answer.
    fn resampled(&mut self, sk: &mut Sketch, opts: SolveOpts, mut res: SolveResult)
        -> SolveResult {
        while opts.document() && res.success && sk.resample() {
            *self = System::new(sk);
            let solved = self.solve_unsteered(sk, opts);
            res = unless_collapsed(sk, solved);
        }
        res
    }

    /// **A relation held to a trace holds on the assembly the drawing stands in** (#1636).  A trace
    /// of a drawn linkage is marched from where the linkage stands (`locus::Anchor`), read when the
    /// system is compiled.  While the drawing is being solved that is no assembly yet, and what it
    /// comes to nearest may be another than the solve ends in: the relation then held on a curve the
    /// linkage does not draw.  So where a document solve holds, the traces are read again from where
    /// it ended, and solved on from there where a row no longer holds, until every one does; a
    /// drawing still at it after `MAX_REHOME` readings does not solve.
    ///
    /// **So for every curve read on a branch** (#1723, `CurveBody::carries_a_branch`): a planar
    /// envelope's root is carried through the solve and sought afresh by the next compile, so a
    /// drawing could solve on one root and be drawn, and judged, on the other: "solved" and
    /// "unsatisfied" in one report.
    fn retraced(&mut self, sk: &mut Sketch, opts: SolveOpts, mut res: SolveResult) -> SolveResult {
        if !opts.document() || !sk.holds_to_a_branch() {
            return res;
        }
        let mut left = curve::MAX_REHOME;
        while res.success {
            *self = System::new(sk);
            let z = self.z0(sk);
            let r = self.residuals(&z);
            let worst = self.hard_rows().iter().map(|&i| self.judged(i, r[i]))
                .fold(0.0, |m: f64, x| if x > m || x.is_nan() { x } else { m });
            if worst < opts.acceptance_tol {
                break;
            }
            if left == 0 {
                res.success = false;
                res.max_residual = worst;
                res.message = "a relation held to a curve holds on another branch of it than the \
                               one drawn".to_string();
                break;
            }
            left -= 1;
            let solved = self.solve_unsteered(sk, opts);
            res = unless_collapsed(sk, solved);
        }
        res
    }

    /// **A drawing is judged at its own size** (#217): a system's rows and columns are scaled by
    /// the extent the sketch had where it was compiled (`System::new`), and a start that is not
    /// the drawing's size — every point unseeded, about the origin at the size of a unit, in a
    /// drawing hundreds of millimetres across — judges a root against the wrong one: a squared
    /// length's last bits read as a residual over the acceptance, and the block pass stops at the
    /// first block that places something at the drawing's size.  A document solve that fails
    /// where it ends at another size, more than `RESIZE` either way, is compiled again there and
    /// solved again from where it began; kept where it succeeds, else the first stands.
    fn resized(&self, sk: &mut Sketch, start: &[f64]) -> Option<Recovery> {
        let (was, now) = (self.extent.max(1.0), sk.extent());
        if !(now > RESIZE * was || now * RESIZE < was) {
            return None;
        }
        Some(Recovery { from: Some(start.to_vec()), back: Back::Pose(sk.get_x()) })
    }

    /// **A chart is gauged where the solve ends** (#217): a set's derivative along a chart
    /// (`Toward::Chart`) takes the point's tangent as `e_a + s·e_c`, `c` the world axis the sets'
    /// normal ran most along where the point stood when the chart was chosen
    /// (`Sketch::choose_charts`) — for an unseeded point, about the origin, its sets' geometry
    /// turned from where the solve puts it.  There `c` can lie in the tangent plane the solve ends
    /// at, a direction no tangent there takes, and the derivative's rows cannot hold.  A document
    /// solve that fails is gauged again where it ends (`Sketch::charts_moved`) and, where a
    /// chart changed, compiled again and solved on from there; kept where it succeeds, else the
    /// first stands, its charts as they were.
    fn recharted(&self, sk: &mut Sketch, _start: &[f64]) -> Option<Recovery> {
        let moved = sk.charts_moved();
        if moved.is_empty() {
            return None;
        }
        let before = sk.clone();
        for (d, c) in moved {
            sk.set_chart(d, c); // which tangents are free: compiled with them
        }
        Some(Recovery { from: None, back: Back::Sketch(Box::new(before)) })
    }

    /// **A line starts with a direction** (#1056): a row that reads one by its direction reads
    /// none where its ends are seeded at one place — a point `hint(at: p)`, set off `p` by the
    /// drawing's rows — and its floored unit gives the step nothing to go by, or everything.
    /// Where the ends stand is the seed's alone, so a document solve that fails from such a start
    /// is started again with the ends of each such line `PARTED`, one of them moved in its view;
    /// kept where it settles, else the first stands.
    ///
    /// **So do two points a length is stated between**, seeded as one (`p := point hint(at: a)`,
    /// `a distance(2) p`), and a point on a circle seeded at its centre: the row reads the square
    /// of how far apart they stand, which there is least and pulls neither way.
    /// They are judged one, and set apart, by that distance or radius and never by the extent,
    /// which one point far out makes larger than either (#492).
    fn parted(&self, sk: &mut Sketch, start: &[f64]) -> Option<Recovery> {
        let ended = sk.get_x();
        let mut size = sk.extent();
        sk.set_x(start);
        size = size.max(sk.extent());
        let lines: std::collections::BTreeSet<usize> = sk.constraints.iter()
            .filter(|c| c.acts())
            .flat_map(|c| c.entities())
            .filter(|e| e.kind == crate::model::EntKind::Line)
            .map(|e| e.i())
            .collect();
        // each with what it is measured against, and set apart by: a line the drawing's size, two
        // points what is stated between them, however far out the rest of the drawing reaches
        let stated: Vec<([usize; 2], f64)> = sk.constraints.iter().filter(|c| c.acts())
            .filter_map(|c| {
                use crate::constraints::CKind;
                let e = c.entities();
                match c.kind {
                    CKind::Distance | CKind::Distance3 => {
                        Some(([e[1].i(), e[0].i()], c.args[2].value(sk).abs()))
                    }
                    CKind::PointOnCircle | CKind::PointOnCircle3 => {
                        let r = sk.params[sk.round_radius(e[1])].value.abs();
                        Some(([e[0].i(), sk.round_center(e[1])], r))
                    }
                    _ => None,
                }
            })
            .collect();
        let pairs: Vec<([usize; 2], f64)> = lines.into_iter()
            .map(|l| ([sk.lines[l].p2, sk.lines[l].p1].map(|p| p as usize), size))
            .chain(stated)
            .collect();
        let mut moved = false;
        for (ends, size) in pairs {
            // read as it now stands: a point of two pairs may have been parted already.  Points at
            // no distance are one, and start as they should
            let apart = crate::space::distance(sk.world_point(ends[0]), sk.world_point(ends[1]));
            if size == 0.0 || apart > COLLAPSE_TOL * size {
                continue;
            }
            let free = ends.into_iter().find(|&p| {
                sk.point_params(p).iter().any(|&q| !sk.params[q as usize].fixed)
            });
            let Some(p) = free else { continue };
            for (q, by) in sk.point_params(p).into_iter().zip(PARTED) {
                let q = &mut sk.params[q as usize];
                if !q.fixed {
                    q.value += by * size;
                    moved = true;
                }
            }
            // its hidden point goes with it
            if let Some(k) = sk.lift_of(p) {
                let (at, x) = (sk.world_point(p), sk.lifts[k].x);
                for (q, v) in x.into_iter().zip(at) {
                    sk.params[q as usize].value = v;
                }
            }
        }
        if !moved {
            sk.set_x(&ended);
            return None;
        }
        Some(Recovery { from: None, back: Back::Pose(ended) })
    }

    /// **A region is meshed again where the solve ended** (#510 S2): a driven deflection over a
    /// region or a solid reads one mesh, made where the drawing stood when its row was compiled
    /// (`Sketch::meshed`), its nodes moving with the drawing — and a mesh moved far enough folds:
    /// a hole driven from 18mm toward the plate's edge cannot be read past 27mm of the mesh made
    /// at 18, short of the radius that meets its sag.  A document solve whose attempt stopped
    /// folded — a driven row over a mesh that cannot be read where it ended, or a step on
    /// (`Stop::Folded`) — has its meshes made again where it ended (`Sketch::remesh`), compiled
    /// again there and solved on from there; kept where that settles or ends nearer to holding —
    /// how far the drawing reads is what the diagnosis says — else the sketch and its meshes are
    /// put back.  Folded where it starts — a mesh made where an earlier solve stopped, the
    /// drawing since put back — it is meshed where it stands.
    fn remeshed(&self, sk: &mut Sketch) -> Option<Recovery> {
        if !matches!(self.stop, Stop::Folded(_)) {
            return None;
        }
        remade(sk, Sketch::remesh)
    }

    /// **A filled body's driving row is meshed finer where its coarse solve holds** (#567,
    /// `bodies::COARSEST`): each step of a drive over a filled body's mesh is a solve of its
    /// structure and one of its adjoint, so it is drawn first at four times a reading's size,
    /// where a step costs a sixtieth; a document solve that holds there has its mesh made again
    /// twice as fine where it ended (`Sketch::refine`), compiled again and solved on from there,
    /// until it is a reading's own size — kept where that settles, else the sketch and its meshes
    /// are put back, the drive held on the coarser mesh.
    fn refined(&self, sk: &mut Sketch) -> Option<Recovery> {
        remade(sk, Sketch::refine)
    }

    /// A system compiled where `sk` stands — as the recovery left it — then solved on from the
    /// recovery's start: kept where that settles (`SolveResult::settled`) uncollapsed
    /// (`unless_collapsed`), else the system that was is put back, the sketch it stood on with
    /// it, and `res` stands.  A stop on the iteration limit is not kept even under the acceptance
    /// (#449): a recompile changes the yardstick, and a solve that ran a point off to infinity is
    /// compiled at the extent the runaway left — two equal circles' external tangents held to
    /// meet, every row then over a drawing ten kilometres across, read a contact 0.13 mm off its
    /// 20 mm circle as 3e-8 and the drawing as solved.  Compiled at its own size from an unseeded
    /// start, a drawing converges there.  Where `nearer` — a remesh, whose news is how far the
    /// drawing reads — one that ends nearer to holding is kept as well.  Whether it was kept.
    /// One the extent's measure stopped is solved on at its rows' own sizes first
    /// (`at_own_sizes`), as the first solve is: a point set 2 mm off another in a drawing ten
    /// metres long, started apart from it (`parted`), stops at once by the extent's measure.
    fn recompiled(
        &mut self,
        sk: &mut Sketch,
        opts: SolveOpts,
        res: SolveResult,
        again: Recovery,
        nearer: bool,
        began: f64,
    ) -> (SolveResult, bool) {
        let compiled = std::mem::replace(self, System::new(sk));
        if let Some(from) = &again.from {
            sk.set_x(from);
        }
        let solved = self.solve_unsteered(sk, opts);
        let mut solved = unless_run_off(sk, unless_collapsed(sk, solved), began);
        // stopped by the extent's measure, as a first solve is: put back, it would be lost
        if !solved.settled() {
            solved = self.at_own_sizes(sk, opts, solved, began);
        }
        // a reading is nearer than none
        let closer = solved.max_residual < res.max_residual
            || (res.max_residual.is_nan() && !solved.max_residual.is_nan());
        if solved.settled() || (nearer && closer) {
            return (solved, true);
        }
        *self = compiled;
        match again.back {
            Back::Pose(x) => {
                sk.set_x(&x);
            }
            Back::Sketch(before) => *sk = *before,
        }
        self.resync(sk);
        (res, false)
    }

    /// **A drawing is solved at its rows' own sizes** (#492): a failed document solve whose
    /// every row holds over the drawing's extent, and not over its own size (`System::row_size`),
    /// stopped where the extent, stretched by a point far out, read the rows it left as solved —
    /// a DogLeg ending on its gradient after one step, `1e-16 / extent` with the extent at 1e6,
    /// its contacts on a 20 mm circle a micrometre off, or on its residual at once, `1e-14` of
    /// a squared extent.  It is solved on from where it stands with every row over its own size
    /// for the iteration as well (`System::scale_rows`), and kept where that settles nearer to
    /// holding than it was, no more than `RESIZE` times as wide as it began: a solve that runs a
    /// point off to infinity reads as holding there at any measure — two parallel tangents meet
    /// within 1e-14 of a 20 mm circle some 1e16 out.  Its rows are put back over the extent
    /// either way, which a rank is judged at.  A solve the extent's measure calls failed too,
    /// and every solve that succeeds, never sees it; one that ends collapsed is not kept
    /// (`unless_collapsed`).
    fn at_own_sizes(
        &mut self,
        sk: &mut Sketch,
        opts: SolveOpts,
        res: SolveResult,
        began: f64,
    ) -> SolveResult {
        let z = self.z0(sk);
        let r = self.residuals(&z);
        let rows = self.hard_rows();
        if !rows.iter().all(|&i| r[i].abs() < opts.acceptance_tol) {
            return res;
        }
        let (x, wide, compiled) = (sk.get_x(), RESIZE * sk.extent(), self.compiled_size.clone());
        // its rows' sizes where it stopped, which is where it is solved on from
        self.take_sizes();
        let own = rows.iter().map(|&i| self.judged(i, r[i])).fold(0.0, f64::max);
        self.scale_rows(true);
        let solved = self.solve_unsteered(sk, opts);
        // every row holding where a line it reads by direction has none is still no answer
        let solved = unless_run_off(sk, unless_collapsed(sk, solved), began);
        if solved.settled() && solved.max_residual < own && sk.extent() <= wide {
            self.scale_rows(false);
            self.resync(sk);
            return solved;
        }
        sk.set_x(&x);
        self.compiled_size = compiled;
        self.scale_rows(false);
        self.resync(sk);
        self.size_rows();
        res
    }

    /// The system's own numbers back in step with the pose `sk` stands at.
    fn resync(&mut self, sk: &Sketch) {
        let z = self.z0(sk);
        let _ = self.residuals(&z);
    }


    fn solve_unsteered(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        let res = self.solve_signed(sk, opts);
        self.positive(sk, opts, res)
    }

    /// **A document solve does not end on a negative radius.**  A radius is a length, and the rows
    /// that read one read its square (a point on a circle, two circles touching) or a gap over its
    /// sign (a line on a stated side), so each holds at some negative one too.  Where a solve ends
    /// there the radius's sign is turned: where every row still holds it was the same figure, and
    /// only the number is.  Where one does not — two circles touching from outside were one inside
    /// the other — the drawing is solved on from there, up to `TURNS` times, and one that comes back
    /// to a negative radius is a failed solve (`NEGATIVE_RADIUS`), left with the sign turned, where
    /// its rows say what does not hold (`Diagnosis::negative`).
    fn positive(&mut self, sk: &mut Sketch, opts: SolveOpts, mut res: SolveResult) -> SolveResult {
        for turn in 0..=TURNS {
            if !opts.document() || !res.success {
                break;
            }
            let below = negative_radii(sk);
            if below.is_empty() {
                break;
            }
            for r in below {
                sk.params[r as usize].value *= -1.0;
            }
            let z = self.z0(sk);
            let rel = self.max_relative_residual(&z);
            if rel < opts.acceptance_tol {
                break;
            }
            if turn == TURNS {
                res.success = false;
                res.status = NEGATIVE_RADIUS;
                res.message = newton::status_message(NEGATIVE_RADIUS).to_string();
                res.max_residual = rel;
                break;
            }
            res = self.solve_signed(sk, opts);
        }
        res
    }

    /// `solve_unsteered` before its radii's signs are read (`positive`).
    pub(crate) fn solve_signed(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        let mut res = self.solve_rehomed(sk, opts);
        // **Constants read off the pose are read again where the solve ends** (#217): a row in
        // space taken across a line (`parallel`, a point on a line, a plane over a line's hidden
        // axis) is measured along two directions across the line as it stood when the system was
        // compiled, and its zero holds there only where the line has not turned square to that —
        // a seed far from the drawing, every point unseeded, can end on such a root, which is no
        // root of the drawing's.  So a document solve that succeeds re-reads its constants there
        // (`refresh_consts`) and, where its rows no longer hold, solves on from where it stopped.
        if opts.document() && reads_pose(sk) {
            for _ in 0..REFRAMES {
                if !res.success {
                    break;
                }
                self.refresh_consts(sk);
                let z = self.z0(sk);
                if self.max_relative_residual(&z) < opts.acceptance_tol {
                    break;
                }
                res = self.solve_rehomed(sk, opts);
            }
        }
        res
    }

    fn solve_rehomed(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        if !opts.acceptance_tol.is_finite() || opts.acceptance_tol <= 0. {
            let mut result = SolveResult::plain(opts.method.as_str(),false,f64::INFINITY,0);
            result.status = -1;
            result.message = "acceptance tolerance must be finite and positive".into();
            return result;
        }
        // a curve family's contact has no span to walk off, but a domain to be clamped to
        // and a fraction of an arc's turn, held to the arc (#248)
        let rehome = opts.rehome && opts.writeback
            && !(self.spans().is_empty() && sk.curves.is_empty() && !self.on_arcs());
        // A contact *seeded* off the end of its curve is brought onto it before anything is
        // solved, and left free.  The pin below is for a solve that walked off — free again, it
        // walks straight back — but a seed is only where the search begins, and one written a
        // knot span too far says nothing about where the answer is: pinned to the end for the
        // retry, `p coincident s hint(t: 2)` nailed `p` to the curve's last point and a document
        // with a unique solution came back UNSOLVED (#45.7, spec P3).  From the end and free, the
        // solve walks in to the answer, or back off to be clamped and pinned as before.
        if rehome && !curve::clamp_contacts(sk).is_empty()
            && curve::contact_spans(sk) != *self.spans()
        {
            *self = System::new(sk);
        }
        let mut res = self.solve_compiled(sk, opts);
        if !rehome {
            return res;
        }
        for _ in 0..curve::MAX_REHOME {
            let pinned = curve::clamp_contacts(sk);
            if pinned.is_empty() && curve::contact_spans(sk) == *self.spans() {
                break;
            }
            for &t in &pinned {
                sk.params[t as usize].fixed = true;
            }
            *self = System::new(sk);
            res = self.solve_compiled(sk, opts);
            if !pinned.is_empty() {
                for &t in &pinned {
                    sk.params[t as usize].fixed = false;
                }
                *self = System::new(sk); // the caller's system has to match the sketch it left
            }
        }
        res
    }

    fn solve_compiled(&mut self, sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
        // a document holding a point to an envelope or a meshing is solved a block at a time
        // first: each contact is seeded where its sources stand once the blocks before it have
        // placed them (#304), which a whole-system DogLeg from the seeds never sees.  So is one
        // holding a row a search reads (a flank's least area factor, #904): from the seeds, the
        // search reads a flank its blank does not yet hold, and the whole-system DogLeg steps
        // on nothing, each trial a search afresh
        let first = opts.blocks == BlockMode::Rescue && opts.document()
            && (blocks::holds_contacts(sk) || blocks::holds_searches(sk));
        let opts = if first {
            SolveOpts { blocks: BlockMode::First, ..opts }
        } else {
            opts
        };
        let z0 = self.z0(sk);
        let dogleg = opts.method == Method::DogLeg;
        let mut z = z0.clone();
        // the drawing a part at a time, where that was tried and did not settle
        let mut parted = None;
        let (mut res, mut rel) = if dogleg && opts.blocks == BlockMode::First {
            self.blocks_then_polish(sk, &mut z, &opts)
        } else if dogleg && opts.blocks == BlockMode::Rescue && opts.retry
            && opts.max_iter > PATIENCE
        {
            self.whole_or_parts(sk, &mut z, &opts, &mut parted)
        } else {
            self.minimise(&mut z, opts.method, &opts)
        };
        // the pose `self`'s x was last evaluated at is `z`'s, until a retry that is not kept
        let mut in_step = true;
        // why the attempt stopped, read once for every retry and recovery after it: a
        // requirement out of reach (#510 P7), or a mesh that folds a step on (#510 S2), is not
        // the path's doing — every retry starts again from `z0` toward the same extreme or the
        // same fold, each step of it an analysis factored again, and the drawing still fails;
        // the fold is a recovery's, meshed where it stopped
        self.stop = if res.success || !opts.retry {
            Stop::Other
        } else {
            self.stop_at(sk, &z, opts.acceptance_tol)
        };
        if opts.retry && dogleg && self.stop == Stop::Other {
            for retry in RETRIES {
                if !self.wants(retry, &res, &opts) {
                    continue;
                }
                in_step = match retry {
                    Retry::Rescue => {
                        self.block_rescue(sk, &z0, &mut z, &mut res, &mut rel, &opts, parted.take())
                    }
                    Retry::DogLeg | Retry::Lm => {
                        let method = if retry == Retry::Lm { Method::Lm } else { Method::DogLeg };
                        let mut z2 = z0.clone();
                        let (res2, rel2) = self.minimise(&mut z2, method, &opts);
                        let kept = res2.success || rel2 < rel || rel.is_nan();
                        if kept {
                            (z, res, rel) = (z2, res2, rel2);
                        }
                        kept
                    }
                };
            }
        }
        if !in_step {
            let _ = self.residuals(&z); // the core's x back in step with the pose kept
        }
        if opts.writeback {
            let x = self.full_x(&z);
            sk.set_x(&x);
        }
        res
    }

    /// The whole-system DogLeg from `z`, and where it has not come out in `PATIENCE` iterations the
    /// drawing's parts first (`blocks::parts_then_polish`): a drawing of several, tied by no more
    /// than what its seeds settle, is as quick to solve as its slowest part, and whole it goes at
    /// the pace of all of them together.  Where it is one part, or its parts do not settle alone,
    /// it is the whole-system DogLeg from the start, as it was, and what the parts came to is
    /// left in `parted` for the rescue of a failure (`block_rescue`).
    fn whole_or_parts(&mut self, sk: &Sketch, z: &mut Vec<f64>, opts: &SolveOpts,
                      parted: &mut Option<blocks::Pose>) -> (SolveResult, f64) {
        let z0 = z.clone();
        let brief = SolveOpts { max_iter: PATIENCE, ..*opts };
        let (res, rel) = self.minimise(z, Method::DogLeg, &brief);
        if res.status != 4 {
            return (res, rel);
        }
        let mut zp = z0.clone();
        if let Some((mut apart, rel)) = self.parts_then_polish(sk, &mut zp, opts) {
            if apart.settled() {
                *z = zp;
                (apart.nfev, apart.njev) = (apart.nfev + res.nfev, apart.njev + res.njev);
                return (apart, rel);
            }
            *parted = Some((zp, apart, rel));
        }
        *z = z0;
        self.minimise(z, Method::DogLeg, opts)
    }

    /// Whether a DogLeg solve ending at `res` is tried again by `retry` (`RETRIES`).
    fn wants(&mut self, retry: Retry, res: &SolveResult, opts: &SolveOpts) -> bool {
        match retry {
            Retry::Rescue => opts.blocks == BlockMode::Rescue && !res.settled(),
            Retry::DogLeg => opts.blocks == BlockMode::First && !res.success,
            Retry::Lm => !res.success,
        }
    }


    /// One minimisation from `z`, updated in place, measured on the hard rows: the result and
    /// the max residual relative to each row's own units, which is what "solved" means.
    /// Where a document's minimisation stops: `opts.tol` as stated, a step of `XTOL` of `z`, and
    /// a gradient in 1/length.
    pub(super) fn tolerances(&self, opts: &SolveOpts) -> newton::Tol {
        newton::Tol { ftol: opts.tol, xtol: XTOL, gtol: 1e-16 / self.extent.max(1.0) }
    }

    fn minimise(&mut self, z: &mut [f64], method: Method, opts: &SolveOpts) -> (SolveResult, f64) {
        // Every residual the system hands out is over its row's own units (`System::row_scale`),
        // so `tol` is the tolerance as stated and the gradient's units are 1/length: a scaled
        // row's derivative with respect to a world-length column is O(1/extent) whatever the
        // row's degree, so stationarity is judged against that.
        let tol = self.tolerances(opts);
        let info: Info = newton::solve_system(
            self,
            method,
            tol.ftol,
            tol.xtol,
            tol.gtol,
            opts.max_iter,
            opts.max_nfev,
            opts.dense,
            opts.document(),
            z,
        );
        let r = self.residuals(z);
        self.size_rows();
        let mut n2 = 0.0;
        let mut rel = 0.0f64;
        // NaN is not "no error", and `f64::max` would drop it: track it and let it win at the end
        let mut nan = false;
        for i in 0..r.len() {
            n2 += r[i] * r[i];
            if self.hard[i] {
                // over the row's own size (#492): the iteration's `row_scale` is the drawing's
                // extent, which one far-out point stretches
                let a = self.judged(i, r[i]);
                if a.is_nan() {
                    nan = true;
                } else {
                    rel = rel.max(a);
                }
            }
        }
        if nan {
            rel = f64::NAN;
        }
        let mx = rel;
        let res = SolveResult {
            // relative, not absolute: a radius kernel's residual is a length and a distance
            // kernel's is a length squared, so one absolute threshold cannot judge both
            success: info.status >= 0 && rel < opts.acceptance_tol,
            status: info.status,
            message: newton::status_message(info.status).to_string(),
            residual_norm: n2.sqrt(),
            max_residual: mx,
            nfev: info.nfev,
            njev: info.njev,
            time_s: 0.0,
            method: method.as_str().to_string(),
            iterations: info.iterations,
            rank: if info.rank < 0 { None } else { Some(info.rank) },
        };
        (res, rel)
    }
}

/// One-shot: compile and solve, writing the result back into the sketch.
///
/// A sketch with curve contacts in it solves in rounds.  A compiled system names one span of a
/// spline in its columns, and the parameter that chose that span is itself an unknown the solve
/// moves — so a contact can finish the solve on a different piece of the curve than it started
/// on, or off the end of it entirely.  Both are re-homed and the system built again; neither can
/// happen many times, and `curve::MAX_REHOME` bounds it regardless.  A sketch with no curves in
/// it never enters the loop.
pub fn solve(sk: &mut Sketch, opts: SolveOpts) -> SolveResult {
    System::new(sk).solve(sk, opts)
}

// Object file schema.
crate::record!(SolveResult { success, status, message, residual_norm, max_residual, nfev, njev, time_s,
    method, iterations, rank });
