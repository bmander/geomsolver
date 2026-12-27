//! A locus: a curve defined by the constraints that force it, rather than by expressions.
//!
//! `curve involute(c: circle, ...)(u) = trace p where { ... }` says what Wikipedia says about an
//! involute — "the curve traced by the end of a taut string as it unwinds" — and leaves working
//! out where that puts `p` to the solver.  The block's statements are ordinary constraints, so
//! `C(u)` has no formula: it is the position the block forces on the traced point, given `u` and
//! the geometry the family is written over, and evaluating it is a little Newton solve.
//!
//! The block is lowered once, at family compile time (`program::compile_trace`), to *rows*: the
//! same static kernels every other constraint runs on, each with a map from its columns into one
//! variable table — the outer variables `[u, θ…, values…]` the family's tapes read, then the
//! inner unknowns `q` (the block's points), then the derived values `w` (a dimension written as
//! an expression over `u` and the geometry, computed by a tape and read by the dimension's free
//! twin kernel, so `(m, c)` absorb the units and no new derivative code exists anywhere).
//!
//! Derivatives are the implicit function theorem on the same rows: with `r(q; u, θ, w(u, θ)) = 0`
//! at the solution, one factorisation of `∂r/∂q` answers `∂C/∂u` and `∂C/∂θ` together — which is
//! exactly the pair a contact kernel needs (spec §6.5), and why a point solved onto a trace curve
//! follows it when the geometry it is written over is dragged.
//!
//! Like a tape, a locus encodes to a flat `Vec<f64>` and rides in the contact's constants, so no
//! kernel signature learns about curves — and `eval_at` here is the one evaluator: the kernel,
//! the tessellation and the tests all run the flat form, so there is no second walker to drift.
//! (`eval_flat` is its cold entry, the same walk named a contact it may carry a pose for.)
//!
//! **Branches are picked by seeds and carried by continuity.**  A taut string unwinds clockwise
//! or counter-clockwise, and no regular residual can say which — chirality is discrete.  This
//! solver's answer to branches everywhere else is a seed and a warm start, and it is the answer
//! here: the block's `at (…)` seeds are expressions over `(u, θ)`, evaluation starts from them at
//! the target parameter, and when that solve fails it marches from the anchor (`Anchor::u`), each
//! step warm-started from the last, so the branch chosen at the anchor is the branch the whole
//! curve is on.
//!
//! **And a branch once carried is kept.**  The outer solver moves `(u, θ)` a little and asks the
//! same contact again, which is a continuation step like any other — so each contact's pose is
//! remembered (`Seen`) and the next evaluation *resumes* from it rather than re-walking the
//! march from the home.  Replaying instead cost the traced gear thirty-four block solves for
//! every one it needed.  A resumed step is only trusted as far as it can be checked, and
//! `continues` checks it against the tangent that predicted it; what fails falls back to the
//! home and the full march, so the doctrine above is what decides every branch either way.
//!
//! So the kernel path carries a *history* where the drawing path (`sweep`, and `curve::closest`
//! through it) is always cold.  That is the intended reading and not an oversight: the drawn
//! curve is what a march from the home makes of `(u, θ)`, a contact is a point that got to its
//! `u` by a road, and the two agree because every step of that road was checked against the
//! curve's own tangent.  A change that lets them disagree is a change to `continues`.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::kernels::{Kernel, KERNELS};
use crate::traced::{spline_rate_shape, spline_shape, RowKind};
use crate::newton::SquareTol;
use crate::tape::{self, Tape};
use crate::taylor::{self, Jet};

/// Bounds on what a document may ask for.  A document is untrusted input and
/// `wasm32-unknown-unknown` aborts rather than unwinding, so the flat form is range-checked as
/// it is read and these keep a hostile encoding from asking for unbounded work.
pub const MAX_Q: usize = 32;
pub const MAX_ROWS: usize = 64;
pub const MAX_W: usize = 16;
pub const MAX_PREDS: usize = 8;

/// Continuation steps when the answer is carried rather than found in place: the parameter walks
/// from the home to the target, each step seeded with the last step's answer.  A place asked for is
/// come to in at least so many, a step halved where it leaves the branch (`carry`).
const MARCH: usize = 32;
/// Deterministic retries when the seeds are no use — a block with no seeds starts every point at
/// the origin, which for a point on a circle is the one singular spot.
const RESTARTS: usize = 8;
/// Rounds of predicate enforcement at the home: reflect, re-solve, re-read.
const PRED_ROUNDS: usize = 4;

/* -- the compiled form -------------------------------------------------------------- */

/// One residual row: a static kernel — or a point on a spline the block is written over, as wide
/// as the spline (#339 D6) — the variable-table slot each of its columns reads, and its constants.
/// The kernel is the *free twin* for a dimension whose value is a `w` — the twin reads the value as
/// its last column, which is what lets `∂r/∂w` come from the kernel like every other derivative.
#[derive(Clone, Debug)]
pub struct Row {
    pub kind: RowKind,
    pub cols: Vec<u32>,
    pub consts: Vec<f64>,
}

impl Row {
    /// How many residuals it makes: none for widths no kernel of its kind has.
    pub fn n_res(&self) -> usize {
        match self.kind {
            k if fits(k, self.cols.len(), &self.consts) => {
                k.at_widths(self.cols.len(), self.consts.len()).n_res
            }
            _ => 0,
        }
    }
}

/// Whether a row of `n_par` columns and these constants is one a block states: a static kernel's
/// at its widths, or a spline's over points in the block's plane.
fn fits(kind: RowKind, n_par: usize, consts: &[f64]) -> bool {
    match kind {
        RowKind::Kernel(k) => KERNELS.get(k)
            .is_some_and(|kn| kn.n_par == n_par && kn.n_const == consts.len()),
        RowKind::Spline => spline_shape(n_par, consts.len(), consts).is_some_and(|(_, d)| d == 2),
        RowKind::SplineRate => spline_rate_shape(n_par, consts.len(), consts).is_some(),
        _ => false,
    }
}

/// An orientation predicate — `ccw(a, b, x)` in the block.  It contributes no residual: it
/// *selects among the discrete solution components* (spec §9.6), which is exactly what a branch
/// is.  Enforced at the home solve only — reflect the placed point across the oriented line and
/// solve again — and carried everywhere else by continuity, since along a march the components
/// never meet.  Six columns: a, b, then the point the block places.
#[derive(Clone, Debug)]
pub struct Pred {
    pub ccw: bool,
    pub cols: [u32; 6],
}

/// A compiled trace block, held only as its encoding — what rides in a contact's constants and
/// what `eval_flat` runs.  Nothing ever reads the structured pieces back after `new`, so keeping
/// them would be a second representation waiting to drift.  The variable table the rows index is
/// `[u, θ…, values…] ++ q ++ w`: the outer variables in the family's tape order (so `n_outer`
/// is `CurveDef::vars.len()`), then the inner unknowns, then the derived values.
#[derive(Clone, Debug)]
pub struct Locus {
    pub flat: Vec<f64>,
}

impl Locus {
    /// How many inner unknowns the block has — the width of an anchor pose.  Read through the
    /// one decoder of the encoding, so a malformed flat is 0 and never a garbage width.
    pub fn n_q(&self) -> usize {
        view(&self.flat).map_or(0, |v| v.n_q)
    }

    /// The first kernel among the block's rows with no Taylor form (`taylor.rs`), by name — what
    /// keeps the curve from giving `C''` exactly, and so what a curvature against it is refused
    /// for.  `None` when every row has one.
    pub fn without_form(&self) -> Option<&'static str> {
        let v = view(&self.flat)?;
        v.rows.iter().find(|r| !has_form(r)).map(|r| kernel(r).name)
    }

    /// Whether the block states a rate (#339 D2): its curve is integrated from its home
    /// (`rates.rs`), not solved again at each place.
    pub fn states_rate(&self) -> bool {
        view(&self.flat).is_some_and(|v| !v.rates.is_empty())
    }

    /// Validate and encode.  An `Err` is a diagnostic for the family, not a panic.  `rates` is
    /// what a block that states a rate adds (#339 D2): its rate rows, the rows that hold at its
    /// home alone, and whether its drawn instance's pose is the initial value — the last `n_q`
    /// of the θ columns.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        n_outer: usize,
        n_theta: usize,
        n_q: usize,
        traced: usize,
        w: Vec<Tape>,
        seeds: Vec<Tape>,
        rows: Vec<Row>,
        preds: Vec<Pred>,
        rates: Rates,
    ) -> Result<Locus, String> {
        if n_q == 0 || n_q > MAX_Q {
            return Err(format!("a trace block declares between 1 and {MAX_Q} unknowns"));
        }
        if rows.len() > MAX_ROWS || w.len() > MAX_W || preds.len() > MAX_PREDS {
            return Err(format!(
                "a trace block may state at most {MAX_ROWS} constraints, {MAX_W} expressions \
                 and {MAX_PREDS} orientations"
            ));
        }
        if seeds.len() != n_q || traced + 2 > n_q {
            return Err("trace block shape mismatch".to_string());
        }
        let stated = !rates.rows.is_empty();
        if !stated && !rates.init.is_empty() {
            return Err("`initially { … }` says what holds at a home, and only a body that \
                        states a rate has one: its rates are integrated from it".to_string());
        }
        let n_res: usize = rows.iter().map(Row::n_res).sum();
        if !stated && n_res != n_q {
            return Err(format!(
                "a trace block must determine its points: {n_q} unknowns against {n_res} equations"
            ));
        }
        if stated && !preds.is_empty() {
            return Err("a body that states a rate is integrated from its home, so it has no \
                        branch an orientation could pick".to_string());
        }
        for r in rows.iter().chain(&rates.rows).chain(&rates.init) {
            if !fits(r.kind, r.cols.len(), &r.consts) {
                return Err("trace row shape mismatch".to_string());
            }
        }
        for p in &preds {
            if p.cols.iter().any(|&c| c as usize >= n_outer + n_q) {
                return Err("an orientation names a column the block does not have".to_string());
            }
        }
        // the instructions as plain numbers — see the module docs and `Tape::flat`
        let mut f = vec![
            n_outer as f64,
            n_theta as f64,
            n_q as f64,
            w.len() as f64,
            rows.len() as f64,
            traced as f64,
            preds.len() as f64,
            rates.rows.len() as f64,
            rates.init.len() as f64,
            if rates.pose { 1.0 } else { 0.0 },
        ];
        for t in &w {
            f.push(t.flat.len() as f64);
            f.extend_from_slice(&t.flat);
        }
        for r in rows.iter().chain(&rates.rows).chain(&rates.init) {
            f.push(r.kind.code());
            f.push(r.cols.len() as f64);
            f.push(r.consts.len() as f64);
            f.extend(r.cols.iter().map(|&c| c as f64));
            f.extend_from_slice(&r.consts);
        }
        for t in &seeds {
            f.push(t.flat.len() as f64);
            f.extend_from_slice(&t.flat);
        }
        for p in &preds {
            f.push(if p.ccw { 1.0 } else { 0.0 });
            f.extend(p.cols.iter().map(|&c| c as f64));
        }
        let v = view(&f).ok_or("trace block shape mismatch")?;
        if stated {
            v.rate_body().check()?;
        }
        Ok(Locus { flat: f })
    }
}

/// What a block that states a rate adds to its rows (#339 D2): the rows that read a rate, those
/// that hold at its home alone, and whether its drawn instance's pose is the initial value.
#[derive(Clone, Debug, Default)]
pub struct Rates {
    pub rows: Vec<Row>,
    pub init: Vec<Row>,
    pub pose: bool,
}

/* -- evaluation --------------------------------------------------------------------- */

/// What one evaluation came to: the traced point and its derivatives in `[u, θ…]` — the same
/// width and order as a tape's gradient, so the contact kernel fills its row the same way for
/// either kind of family.  `ok` is false when the inner solve did not converge; the position is
/// then where the block stops, and the drawing that ends there is not solved (`solve::unreached`).  A flat form that
/// could not be read at all comes back NaN — a residual through it must never read as satisfied,
/// and `System` already treats NaN as "not converged", never as "no error".
///
/// Asked for (`need` above 1), it also carries `C''` and `C'''` in `u`, exactly — the Taylor
/// orders of the implicit function, one more solve each with the factorisation the first
/// derivative paid for (`higher_orders`).  NaN where they were not asked for or the block has a
/// row with no Taylor form.  `orders` is 0 where the block was not had there at all.
#[derive(Clone, Copy, Debug)]
pub struct Val<const W: usize = { tape::MAX_VARS }> {
    pub x: f64,
    pub y: f64,
    pub dx: [f64; W],
    pub dy: [f64; W],
    /// `d²C/du²` and `d³C/du³`, as (x, y).
    pub d2: [f64; 2],
    pub d3: [f64; 2],
    /// How many orders in `u` are exact: 1 (`C'`), 2 (`C''` too) or 3 (`C'''` too).
    pub orders: u8,
    pub ok: bool,
}

impl<const W: usize> Default for Val<W> {
    fn default() -> Val<W> {
        Val {
            x: f64::NAN,
            y: f64::NAN,
            dx: [0.0; W],
            dy: [0.0; W],
            d2: [f64::NAN; 2],
            d3: [f64::NAN; 2],
            orders: 0,
            ok: false,
        }
    }
}

/// Where one contact's evaluation last got to: the outer vector it was asked at, what it came
/// to, and the inner pose that answered it.  Both of its uses are the same fact read twice —
/// asked again at the *same* outer it is the answer (`System` asks for the Jacobian at the point
/// it just asked the residual of), and asked at a *neighbouring* one it is where the
/// continuation had reached, which is what `eval_at` carries forward.
#[derive(Default)]
struct Seen {
    outer: Vec<f64>,
    val: Val,
    q: Vec<f64>,
}

/// How many contacts' poses are remembered at once.  A cache, not a table: past it they all go,
/// so a document with thousands of contacts costs bounded memory and merely loses the warm
/// start — never an answer, since a forgotten pose is one the march works out again.
const SEEN_MAX: usize = 4096;

/// Scratch an evaluation runs in — held by the caller and reused, like `tape::Scratch`, because
/// a kernel evaluates the same locus for every constraint in its block.  It also carries the
/// kernel path's memory of where each contact last was (`Seen`), keyed by the address of the
/// contact's own constants.
pub struct Scratch {
    ts: tape::Scratch,
    xv: Vec<f64>,
    r: Vec<f64>,
    jq: Vec<f64>,
    b: Vec<f64>,
    lu: Vec<f64>,
    piv: Vec<usize>,
    rhs: Vec<f64>,
    /// What the block's Newton works in (`newton::square`).
    sq: crate::newton::SquareWork,
    wd: Vec<[f64; tape::MAX_VARS]>,
    v: Vec<f64>,
    jrow: Vec<f64>,
    /// The first-order coefficients of every inner unknown, and the Taylor path the higher
    /// orders are read along (`higher_orders`): a `Jet` per column of the variable table, and
    /// one row's columns and residuals over it.
    q1: Vec<f64>,
    path: Vec<Jet>,
    vj: Vec<Jet>,
    rj: Vec<Jet>,
    seen: std::collections::BTreeMap<(usize, usize), Seen>,
}

impl Scratch {
    /// Forget the pose remembered under `key`.
    pub(crate) fn forget_one(&mut self, key: (usize, usize)) {
        self.seen.remove(&key);
    }

    /// Forget every pose remembered.
    pub(crate) fn forget(&mut self) {
        self.seen.clear();
    }

    pub fn new() -> Scratch {
        Scratch {
            ts: tape::Scratch::new(),
            xv: Vec::new(),
            r: Vec::new(),
            jq: Vec::new(),
            b: Vec::new(),
            lu: Vec::new(),
            piv: Vec::new(),
            rhs: Vec::new(),
            sq: crate::newton::SquareWork::default(),
            wd: Vec::new(),
            v: Vec::new(),
            jrow: Vec::new(),
            q1: Vec::new(),
            path: Vec::new(),
            vj: Vec::new(),
            rj: Vec::new(),
            seen: std::collections::BTreeMap::new(),
        }
    }
}

impl Default for Scratch {
    fn default() -> Scratch {
        Scratch::new()
    }
}

/// A row as the encoding is read back: what it states, its columns and its constants.
type Decoded<'a> = (RowKind, &'a [f64], &'a [f64]);

/// A decoded row's kernel at its widths, which `view` checked.
fn kernel(&(kind, cols, consts): &Decoded) -> Kernel {
    kind.at_widths(cols.len(), consts.len())
}

/// Whether a decoded row is read over jets: a static kernel with a Taylor form, or a spline's.
fn has_form(&(kind, ..): &Decoded) -> bool {
    kind.id().map_or(true, taylor::has_form)
}

/// The flat form, decoded to borrowed slices.  Every length and column index is checked on the
/// way in, because on `wasm32-unknown-unknown` an out-of-range index aborts.  The embedded tape
/// slices are trusted the way `Tape::flat` is everywhere else: a locus flat is only ever
/// produced by `Locus::encode` — a document carries the *source* of a trace block, never its
/// encoding — so a malformed one is a bug here, not input.
struct View<'a> {
    n_outer: usize,
    n_theta: usize,
    n_q: usize,
    traced: usize,
    w: Vec<&'a [f64]>,
    rows: Vec<Decoded<'a>>,
    seeds: Vec<&'a [f64]>,
    preds: Vec<(bool, [usize; 6])>,
    /// A body that states a rate (#339 D2): its rate rows, the rows of its home, and whether its
    /// pose is columns.  Empty and false for every other block.
    rates: Vec<Decoded<'a>>,
    init: Vec<Decoded<'a>>,
    pose: bool,
}

impl<'a> View<'a> {
    /// The block as the integrator reads it (`rates.rs`).
    fn rate_body(&self) -> crate::rates::Body<'a> {
        let rows = |rs: &[Decoded<'a>]| -> Vec<crate::rates::Row<'a>> {
            rs.iter().map(|&(kind, cols, consts)| crate::rates::Row {
                kind,
                cols: cols.iter().map(|&c| c as usize).collect(),
                consts,
            }).collect()
        };
        crate::rates::Body {
            n_outer: self.n_outer,
            n_theta: self.n_theta,
            n_q: self.n_q,
            pose: self.pose,
            traced: self.traced,
            dim: 2,
            w: self.w.clone(),
            seeds: self.seeds.clone(),
            alg: rows(&self.rows),
            rate: rows(&self.rates),
            init: rows(&self.init),
        }
    }
}

/// Decode the flat form.  Trailing numbers past the encoding are ignored: a contact's constants
/// carry the anchor pose after the flat (`kernel_eval_to`), and the flat says where it ends.
fn view(flat: &[f64]) -> Option<View<'_>> {
    let g = |i: usize| flat.get(i).copied().filter(|v| v.is_finite() && *v >= 0.0);
    let n_outer = g(0)? as usize;
    let n_theta = g(1)? as usize;
    let n_q = g(2)? as usize;
    let n_w = g(3)? as usize;
    let n_rows = g(4)? as usize;
    let traced = g(5)? as usize;
    let n_preds = g(6)? as usize;
    let n_rates = g(7)? as usize;
    let n_init = g(8)? as usize;
    let pose = g(9)? == 1.0;
    if n_rates > MAX_ROWS || n_init > MAX_ROWS {
        return None;
    }
    if n_outer == 0
        || n_outer > tape::MAX_VARS
        || 1 + n_theta > n_outer
        || n_q == 0
        || n_q > MAX_Q
        || n_w > MAX_W
        || n_rows > MAX_ROWS
        || n_preds > MAX_PREDS
        || traced + 2 > n_q
    {
        return None;
    }
    let mut at = 10usize;
    // a length is bounded by the whole encoding before it indexes anything, so a corrupt one
    // is a `None` and never an overflow
    let take = |at: &mut usize, len: usize| -> Option<&[f64]> {
        if len > flat.len() {
            return None;
        }
        let s = flat.get(*at..at.checked_add(len)?)?;
        *at += len;
        Some(s)
    };
    let mut w = Vec::with_capacity(n_w);
    for _ in 0..n_w {
        let len = g(at)? as usize;
        at += 1;
        w.push(take(&mut at, len)?);
    }
    // a body that states a rate has its rates as columns past `w` (#339 D2)
    let width = n_outer + n_q + n_w + if n_rates > 0 { n_q } else { 0 };
    let row_set = |n: usize, at: &mut usize| -> Option<Vec<Decoded>> {
        let mut rows = Vec::with_capacity(n);
        for _ in 0..n {
            let kind = match flat.get(*at).copied()? {
                c if c == RowKind::Spline.code() => RowKind::Spline,
                c if c == RowKind::SplineRate.code() => RowKind::SplineRate,
                _ => RowKind::Kernel(g(*at)? as usize),
            };
            let n_par = g(*at + 1)? as usize;
            let n_const = g(*at + 2)? as usize;
            *at += 3;
            let cols = take(at, n_par)?;
            if cols.iter().any(|&c| !(c >= 0.0 && (c as usize) < width)) {
                return None;
            }
            let consts = take(at, n_const)?;
            if !fits(kind, n_par, consts) {
                return None;
            }
            rows.push((kind, cols, consts));
        }
        Some(rows)
    };
    let rows = row_set(n_rows, &mut at)?;
    let rates = row_set(n_rates, &mut at)?;
    let init = row_set(n_init, &mut at)?;
    let mut seeds = Vec::with_capacity(n_q);
    for _ in 0..n_q {
        let len = g(at)? as usize;
        at += 1;
        seeds.push(take(&mut at, len)?);
    }
    let mut preds = Vec::with_capacity(n_preds);
    for _ in 0..n_preds {
        let ccw = g(at)? != 0.0;
        at += 1;
        let mut cols = [0usize; 6];
        for c in cols.iter_mut() {
            let s = g(at)? as usize;
            if s >= n_outer + n_q {
                return None;
            }
            *c = s;
            at += 1;
        }
        preds.push((ccw, cols));
    }
    Some(View { n_outer, n_theta, n_q, traced, w, rows, seeds, preds, rates, init, pose })
}

/// Where an evaluation is anchored: the parameter value the block's predicates are read at,
/// and — for a curve of a drawn instance — the pose on the sheet the anchor solve starts from.
/// `None` for the pose leaves the seeds to start it.
#[derive(Clone, Copy, Debug)]
pub struct Anchor<'a> {
    pub u: f64,
    pub pose: Option<&'a [f64]>,
}

/// One Newton solve of the block at the parameter already written into `s.xv[0]`, from the `q`
/// already in `s.xv`: `newton::square`.  Residual rows are judged against their own kernel's power of length over
/// the magnitude of what they read — the same reasoning as `System::max_relative_residual`, in
/// miniature — so one tolerance serves a block at any size.
fn newton(v: &View, s: &mut Scratch) -> bool {
    // taken out while the block borrows the scratch it reads, and put back, so a warm scratch
    // allocates nothing
    let mut w = std::mem::take(&mut s.sq);
    let ok = crate::newton::square(&mut Block { v, s }, &mut w, SquareTol::BLOCK);
    s.sq = w;
    ok
}

/// The block at one place, as `newton::square` reads it: its unknowns are the `q` of `s.xv`.
struct Block<'a, 'b> {
    v: &'a View<'b>,
    s: &'a mut Scratch,
}

impl crate::newton::Square for Block<'_, '_> {
    fn n(&self) -> usize {
        self.v.n_q
    }
    fn get(&self, q: &mut Vec<f64>) {
        let q0 = self.v.n_outer;
        q.clear();
        q.extend_from_slice(&self.s.xv[q0..q0 + self.v.n_q]);
    }
    fn put(&mut self, q: &[f64]) {
        let q0 = self.v.n_outer;
        self.s.xv[q0..q0 + self.v.n_q].copy_from_slice(q);
    }
    fn assemble(&mut self, jac: bool) -> f64 {
        assemble(self.v, self.s, if jac { Fill::Jac } else { Fill::Res })
    }
    fn residual(&self) -> &[f64] {
        &self.s.r
    }
    fn jacobian(&self) -> &[f64] {
        &self.s.jq
    }
}

/// How much of the block `assemble` is asked for: residuals alone (a trial step needs only the
/// norm), the Jacobian in `q` too (a Newton iteration), or additionally `b` — the columns for
/// `[u, θ…]`, with a derived value's contribution chained through its tape (the implicit
/// function theorem at the end).
#[derive(Clone, Copy, PartialEq, PartialOrd)]
enum Fill {
    Res,
    Jac,
    JacB,
}

/// Residuals — and per `fill`, the Jacobian — of the block at `s.xv`.  Returns the worst
/// residual over its own row's units, which is dimensionless, so one tolerance judges a block
/// at any size.
fn assemble(v: &View, s: &mut Scratch, fill: Fill) -> f64 {
    let n_q = v.n_q;
    let n_dc = 1 + v.n_theta;
    let (q0, w0) = (v.n_outer, v.n_outer + n_q);
    s.r.clear();
    s.r.resize(n_q, 0.0);
    if fill >= Fill::Jac {
        s.jq.clear();
        s.jq.resize(n_q * n_q, 0.0);
    }
    if fill == Fill::JacB {
        s.b.clear();
        s.b.resize(n_q * n_dc, 0.0);
    }
    let mut row0 = 0usize;
    let mut worst = 0.0f64;
    for row @ &(_, cols, consts) in &v.rows {
        let kn = kernel(row);
        s.v.clear();
        let mut mag = 1.0f64;
        for &c in cols {
            let x = s.xv[c as usize];
            // the units a row is judged in come from the *lengths* it reads — a derived value
            // may be an angle in degrees, and letting one into the magnitude would loosen the
            // row's tolerance by the square of a number that is not a length
            if (c as usize) < w0 {
                mag = mag.max(x.abs());
            }
            s.v.push(x);
        }
        if row0 + kn.n_res > n_q {
            return f64::NAN;
        }
        (kn.res)(1, &s.v, consts, &mut s.r[row0..row0 + kn.n_res]);
        let unit = mag.dpowi(kn.degree as i32);
        for t in 0..kn.n_res {
            worst = worst.max(s.r[row0 + t].abs() / unit);
        }
        if fill >= Fill::Jac {
            s.jrow.clear();
            s.jrow.resize(kn.n_res * kn.n_par, 0.0);
            kn.jac_into(&s.v, consts, &mut s.jrow);
            for t in 0..kn.n_res {
                for (c, &col) in cols.iter().enumerate() {
                    let g = s.jrow[t * kn.n_par + c];
                    if g == 0.0 {
                        continue;
                    }
                    let col = col as usize;
                    if col >= w0 {
                        if fill == Fill::JacB {
                            let wd = &s.wd[col - w0];
                            for d in 0..n_dc {
                                s.b[(row0 + t) * n_dc + d] += g * wd[d];
                            }
                        }
                    } else if col >= q0 {
                        s.jq[(row0 + t) * n_q + (col - q0)] += g;
                    } else if fill == Fill::JacB && col < n_dc {
                        s.b[(row0 + t) * n_dc + col] += g;
                    }
                    // an outer column past the θ block is one of the instance's given numbers:
                    // a constant of this curve, whose gradient nobody is owed
                }
            }
        }
        row0 += kn.n_res;
    }
    if row0 != n_q {
        return f64::NAN;
    }
    worst
}

/// Write `[u, θ…, values…]` and the derived values into `s.xv`, leaving `q` alone.
fn refresh(v: &View, s: &mut Scratch, u: f64, outer: &[f64]) {
    s.xv[0] = u;
    s.xv[1..v.n_outer].copy_from_slice(&outer[1..v.n_outer]);
    let n_dc = 1 + v.n_theta;
    for (j, t) in v.w.iter().enumerate() {
        let val = tape::eval_flat(t, v.n_outer, &s.xv[..v.n_outer], &mut s.ts);
        s.xv[v.n_outer + v.n_q + j] = val.v;
        let mut d = [0.0; tape::MAX_VARS];
        d[..n_dc].copy_from_slice(&val.d[..n_dc]);
        s.wd[j] = d;
    }
}

/// Seed every `q` from its tape at the parameter already in `s.xv[0]`.
fn seed(v: &View, s: &mut Scratch) {
    for (i, t) in v.seeds.iter().enumerate() {
        s.xv[v.n_outer + i] = tape::eval_flat(t, v.n_outer, &s.xv[..v.n_outer], &mut s.ts).v;
    }
}

/// Decode the flat form and size the scratch for it — the shared preamble of `eval_flat` and
/// `sweep`, so the two cannot disagree about what a well-formed encoding is.
fn prepare<'a>(flat: &'a [f64], outer: &[f64], s: &mut Scratch) -> Option<View<'a>> {
    let v = view(flat)?;
    if outer.len() < v.n_outer {
        return None;
    }
    s.xv.clear();
    s.xv.resize(v.n_outer + v.n_q + v.w.len(), 0.0);
    s.wd.clear();
    s.wd.resize(v.w.len(), [0.0; tape::MAX_VARS]);
    Some(v)
}

/// **The block carried from `from`, where it stands, to `to`** in `steps` or more, each along
/// the tangent and corrected: taken where the correction is one of the same branch's
/// (`newton::continues`) and the block keeps its orientation, and halved where not, as a body in
/// space is (`traced`).  Corrected from the tangent and not from the last pose, which beside a place
/// two branches cross goes over to the other, its orientation the same.  So it crosses no stretch of the parameter where the block
/// has no answer, and an `Err` is how far it got: the last place on the branch, whose pose is left
/// in `s`.
fn carry(v: &View, s: &mut Scratch, outer: &[f64], from: f64, to: f64, steps: usize)
    -> Result<(), f64> {
    let q = v.n_outer..v.n_outer + v.n_q;
    let whole = 1.0 / steps as f64;
    let (mut done, mut step, mut at) = (0.0, whole, from);
    // the tangent where it stands and which way round the block does: none at a place its rows do
    // not fix, and no way on
    let tangent = |s: &mut Scratch| finish(v, s, true, 1).ok
        .then(|| (s.q1.clone(), crate::newton::orientation(v.n_q, &s.lu, &s.piv)));
    let length = |d: &mut dyn Iterator<Item = f64>| d.map(|x| x * x).sum::<f64>().sqrt();
    let (mut along, sense) = tangent(s).ok_or(from)?;
    while done < 1.0 {
        let next = if done + step > 1.0 - 1e-9 { 1.0 } else { done + step };
        let u = if next == 1.0 { to } else { from + next * (to - from) };
        let was = s.xv[q.clone()].to_vec();
        let guess: Vec<f64> = was.iter().zip(&along).map(|(q, d)| q + d * (u - at)).collect();
        let there = if warm(v, s, u, outer, &guess) { tangent(s) } else { None };
        let there = there.filter(|&(_, turned)| {
            let scale = guess.iter().fold(1.0f64, |a, x| a.max(x.abs()));
            let off = length(&mut s.xv[q.clone()].iter().zip(&guess).map(|(a, b)| a - b));
            let ahead = length(&mut along.iter().map(|d| d * (u - at)));
            turned == sense && crate::newton::continues(off, ahead, scale)
        });
        if let Some((t, _)) = there {
            (done, at, along) = (next, u, t);
            step = (2.0 * step).min(whole);
            continue;
        }
        s.xv[q.clone()].copy_from_slice(&was);
        if step < whole * crate::newton::SHORTEST {
            return Err(at);
        }
        step *= 0.5;
    }
    Ok(())
}

/// How far past where a block stops an answer is looked for, as a share of the way it came, to tell
/// two branches crossing from a motion that turns back (`follow::beyond`).
pub(crate) const PROBE: f64 = 1e-4;

/// **Where the block stops short of the place asked for** (#1636): the last place on the branch it
/// is carried along from its home, and what stops it there.  `None` where the place is had, where
/// the block has no home to be carried from (`homeless`), and for a body that states a rate, which
/// says its own reach.
pub fn halt(flat: &[f64], outer: &[f64], anchor: Anchor, s: &mut Scratch)
    -> Option<crate::follow::Singular> {
    use crate::follow::Kind;
    let v = prepare(flat, outer, s)?;
    if !v.rates.is_empty() || cold_start(&v, s, outer, anchor).is_err() {
        return None;
    }
    let at = carry(&v, s, outer, anchor.u, outer[0], MARCH).err()?;
    refresh(&v, s, at + PROBE * (outer[0] - anchor.u), outer);
    Some(crate::follow::Singular { at, kind: if newton(&v, s) { Kind::Branch } else { Kind::Limit } })
}

/// Evaluate the locus at `outer = [u, θ…, values…]`: solve the block, then the implicit function
/// theorem for the derivatives.  It is solved at the home and marched from there, as the curve is
/// drawn (`sweep`), and never from the seeds at the place asked for: the home picks the branch, the
/// drawn instance's pose or the seeds', and an answer had without it may be on another (#1636).
///
/// This is the cold form, which starts from the home however often it is called.  A caller that
/// names a contact (`eval_at`) gets the same walk with a branch it already holds carried into it.
pub fn eval_flat(flat: &[f64], outer: &[f64], anchor: Anchor, s: &mut Scratch) -> Val {
    eval_at(flat, outer, anchor, None, 1, s)
}

/// `eval_flat` for one curve read at many places, each beside the last: carried on from where the last
/// evaluation of the same curve on `s` left off, if that carries the branch there (`eval_at`), else
/// marched from the home.
pub fn eval_beside(flat: &[f64], outer: &[f64], anchor: Anchor, s: &mut Scratch) -> Val {
    eval_at(flat, outer, anchor, Some((0, 0)), 1, s)
}

/// `eval_flat`, with the orders in `u` worked out to `need` (`Val::orders`).
pub fn eval_flat_to(flat: &[f64], outer: &[f64], anchor: Anchor, need: u8, s: &mut Scratch) -> Val {
    eval_at(flat, outer, anchor, None, need, s)
}

/// `key` is where this contact's constants live: it both *resumes* from the pose remembered
/// there and remembers the pose this evaluation ends on.  `None` is the cold form.
///
/// **Why resuming is the same statement about branches.**  The march exists because the branch
/// is chosen at the home and carried by continuity (spec §6.5.1), and re-walking it from the
/// home is one way to carry it — but the outer solver moves `(u, θ)` by a little and asks again,
/// and *that* is a continuation step too.  Resuming honours the doctrine and replaying merely
/// pays for it again: 1056 evaluations of the traced gear cost 35904 block solves, one per march
/// step, for answers a hair from the ones beside them.  What it must not do is take the *hair*
/// on trust, so `continues` checks the step against the tangent it was predicted by, and
/// anything that fails falls back to the home and the full march below.
fn eval_at(
    flat: &[f64],
    outer: &[f64],
    anchor: Anchor,
    key: Option<(usize, usize)>,
    need: u8,
    s: &mut Scratch,
) -> Val {
    let Some(v) = prepare(flat, outer, s) else { return Val::default() };
    if !v.rates.is_empty() {
        // the drawing's question: where, and no gradient
        return rate_val(flat, &v, outer, anchor.u, None, need, key.is_some(), false).0;
    }
    let u = outer[0];
    // taken out of the map rather than borrowed from it: the solve below wants the scratch the
    // pose lives in.  It goes back in `keep`, whatever this evaluation makes of it.
    let from = key.and_then(|k| s.seen.remove(&k)).filter(|p| p.val.ok);
    if let Some(prev) = &from {
        // read where it landed before paying `finish` for it: a rejected resume owes no
        // factorisation, and the traced point is all `continues` ever asks about
        if warm(&v, s, u, outer, &prev.q) && continues(&v, s, prev) {
            let val = finish(&v, s, true, need);
            if val.ok {
                return keep(&v, s, key, outer, val);
            }
        }
    }
    let mut ok = cold_start(&v, s, outer, anchor).is_ok();
    if ok && u != anchor.u {
        ok = carry(&v, s, outer, anchor.u, u, MARCH).is_ok();
    }
    let val = finish(&v, s, ok, need);
    keep(&v, s, key, outer, val)
}

/// Remember the pose this evaluation ended on, under the contact it belongs to.
fn keep(v: &View, s: &mut Scratch, key: Option<(usize, usize)>, outer: &[f64], val: Val) -> Val {
    let Some(k) = key else { return val };
    // a cache and not a table: past the bound every entry goes, since a forgotten pose is one
    // the march works out again.  `k` was removed on the way in, so it is not among them.
    if s.seen.len() >= SEEN_MAX {
        s.seen.clear();
    }
    let q0 = v.n_outer;
    let e = s.seen.entry(k).or_default();
    e.outer.clear();
    e.outer.extend_from_slice(outer);
    e.q.clear();
    e.q.extend_from_slice(&s.xv[q0..q0 + v.n_q]);
    e.val = val;
    val
}

/// Whether the pose just found *continues* the one resumed from, or is a different branch Newton
/// happened to fall into.
///
/// The old pose carries its own derivatives — `∂C/∂(u, θ)`, which its own `finish` already paid a
/// factorisation for — so where the point should have gone is a tangent step away, and the only
/// question is how much Newton had to correct it.  On the same branch the correction is second
/// order in the step and vanishes beside it; onto another branch it is the distance between the
/// branches, which no step made it small.  So the test is the two against each other and needs
/// no length of its own — the one absolute term is the inner solve's own accuracy, below which
/// nothing about a pose is knowable anyway.
fn continues(v: &View, s: &Scratch, prev: &Seen) -> bool {
    let q0 = v.n_outer;
    let (x, y) = (s.xv[q0 + v.traced], s.xv[q0 + v.traced + 1]);
    // the tangent step and the correction to it, both as displacements from the old pose: the
    // point itself is far from the origin and the two quantities compared here are not
    let (mut dx, mut dy) = (0.0f64, 0.0f64);
    for d in 0..1 + v.n_theta {
        let step = s.xv[d] - prev.outer[d];
        dx += prev.val.dx[d] * step;
        dy += prev.val.dy[d] * step;
    }
    let corrected = (x - prev.val.x - dx).dhypot(y - prev.val.y - dy);
    let scale = 1.0 + prev.val.x.abs().max(prev.val.y.abs());
    crate::newton::continues(corrected, dx.dhypot(dy), scale)
}

/// What the solve from one start came to at the home.
#[derive(Clone, Copy, PartialEq)]
enum Home {
    /// Every row holds and every predicate reads the side it names.
    Settled,
    /// Every row holds, and a predicate is read on its boundary, its three points apart: a
    /// collinear moment, which says nothing of the branch either way.
    Edge,
    /// The start is no home, and why.
    Lost(Homeless),
}

/// Why a block has no home: what the start that came nearest to one came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Homeless {
    /// No start came to a place where every row holds.
    Unmet,
    /// Every row holds, and a predicate is read on the side it does not name, or with its points
    /// together: the collapsed assembly, which satisfies the rows and is no branch of the block's.
    Astray,
}

/// Whether the block is had at its home — where `anchor` puts it, at `outer = [u, θ…, values…]` —
/// and why not where it is not (#46): from its pose, its seeds or any restart (`cold_start`).  A
/// block that states a rate is integrated and says its own (`rate_reach`).
pub fn homeless(flat: &[f64], outer: &[f64], anchor: Anchor, s: &mut Scratch) -> Option<Homeless> {
    let v = prepare(flat, outer, s)?;
    if !v.rates.is_empty() {
        return None;
    }
    cold_start(&v, s, outer, anchor).err()
}

/// The solve everything else is carried from: the **pose** a drawn instance stands at when
/// there is one, else the seeds (or restarts) at the home, each held to the predicates
/// (`settle`).  A pose is the strongest start there is — the sheet already holds the assembly the
/// predicates name, at the very parameter the home is — so it goes first and the seeds are the
/// fallback.  The restarts are drawn from a *fixed* seed, so every evaluation tries the same
/// starts and the answer cannot depend on history.
///
/// **The home is where a predicate is read, so an answer it cannot read is no home** (#9): a
/// block whose points started together folds flat, every row satisfied and every predicate on its
/// boundary, and was taken for the branch.  Such an answer sends the solve on to its next start.
/// One found on a boundary with its points apart is a collinear moment the home may truly be at,
/// so the first is kept, and stands where no start does better; the sheet's own pose stands there
/// at once, since it is the branch drawn.
fn cold_start(v: &View, s: &mut Scratch, outer: &[f64], anchor: Anchor) -> Result<(), Homeless> {
    refresh(v, s, anchor.u, outer);
    let mut why = Homeless::Unmet;
    let q = v.n_outer..v.n_outer + v.n_q;
    if let Some(p) = anchor.pose.filter(|p| p.len() == v.n_q) {
        s.xv[q.clone()].copy_from_slice(p);
        match settle(v, s) {
            Home::Lost(at) => why = at,
            _ => return Ok(()),
        }
    }
    seed(v, s);
    let mut edge: Option<Vec<f64>> = None;
    // the geometry's scale — the entity formals' coordinates and where the seeds put the
    // block's own points, and nothing else.  Not the parameter, which is the value asked
    // for (a restart that read it made the anchor solve a lottery in `u`), and not the
    // values, which may be angles: a tooth's `phase` of 129° scattered the restarts across
    // eight times the base circle's radius, and the string never found the circle again.
    // The seeds count so that a component written over a point at the origin is not
    // restarted within a unit of it whatever size its linkage is
    let scale = outer[1..1 + v.n_theta]
        .iter()
        .chain(&s.xv[q.clone()])
        .fold(1.0f64, |m, &x| m.max(x.abs()));
    let mut rng = crate::rng::Rng::new(0x7ace);
    for start in 0..=RESTARTS {
        if start > 0 {
            seed(v, s);
            for x in &mut s.xv[q.clone()] {
                *x += rng.uniform(-scale, scale);
            }
        }
        match settle(v, s) {
            Home::Settled => return Ok(()),
            Home::Edge if edge.is_none() => edge = Some(s.xv[q.clone()].to_vec()),
            Home::Edge => {}
            Home::Lost(at) => why = why.max(at),
        }
    }
    let kept = edge.ok_or(why)?;
    s.xv[q].copy_from_slice(&kept);
    Ok(())
}

/// Solve the block from the `q` in `s.xv` and hold it to its predicates: each violated one
/// reflects its point across the oriented line and solves again, which is the move between the
/// two components with Newton finishing it.
fn settle(v: &View, s: &mut Scratch) -> Home {
    if !newton(v, s) {
        return Home::Lost(Homeless::Unmet);
    }
    for _ in 0..PRED_ROUNDS {
        let Some(&(_, cols)) = v.preds.iter().find(|&&(ccw, cols)| !holds(s, ccw, cols)) else {
            break;
        };
        reflect(s, cols);
        if !newton(v, s) {
            return Home::Lost(Homeless::Astray);
        }
    }
    if !v.preds.iter().all(|&(ccw, cols)| holds(s, ccw, cols)) {
        return Home::Lost(Homeless::Astray);
    }
    v.preds.iter().map(|&(_, cols)| testifies(v, s, cols)).fold(Home::Settled, |worst, at| {
        match (worst, at) {
            (Home::Lost(at), _) | (_, Home::Lost(at)) => Home::Lost(at),
            (Home::Edge, _) | (_, Home::Edge) => Home::Edge,
            _ => Home::Settled,
        }
    })
}

/// How a predicate that holds is read: `Lost` with two of its three points together, `Edge` with
/// the three on one line, else `Settled`.  Both to `BOUNDARY`, of the block's size and of a turn:
/// a collapsed or a collinear answer is a double root, reached to the root of the solve's own
/// tolerance.
fn testifies(v: &View, s: &Scratch, cols: [usize; 6]) -> Home {
    const BOUNDARY: f64 = 1e-6;
    let at = |i: usize| (s.xv[cols[2 * i]], s.xv[cols[2 * i + 1]]);
    let gap = |i: usize, j: usize| {
        let (p, q) = (at(i), at(j));
        (q.0 - p.0).dhypot(q.1 - p.1)
    };
    let (ab, ax, bx) = (gap(0, 1), gap(0, 2), gap(1, 2));
    let size = s.xv[1..1 + v.n_theta]
        .iter()
        .chain(&s.xv[v.n_outer..v.n_outer + v.n_q])
        .fold(1.0f64, |m, &x| m.max(x.abs()));
    if ab.min(ax).min(bx) <= BOUNDARY * size {
        return Home::Lost(Homeless::Astray);
    }
    let g = |i: usize| s.xv[cols[i]];
    let cross = crate::model::orientation_xy(g(0), g(1), g(2), g(3), g(4), g(5));
    if cross.abs() <= BOUNDARY * ab * ax {
        return Home::Edge;
    }
    Home::Settled
}

/// Whether `ccw(a, b, x)` holds at the current solution.  Collinear passes either way: a
/// predicate read exactly on its boundary has nothing to say (which the home alone asks about,
/// `testifies`).
fn holds(s: &Scratch, ccw: bool, cols: [usize; 6]) -> bool {
    let g = |i: usize| s.xv[cols[i]];
    let cross = crate::model::orientation_xy(g(0), g(1), g(2), g(3), g(4), g(5));
    if ccw {
        cross >= 0.0
    } else {
        cross <= 0.0
    }
}

/// Reflect the predicate's placed point across the oriented line through its first two.
fn reflect(s: &mut Scratch, cols: [usize; 6]) {
    let (ax, ay) = (s.xv[cols[0]], s.xv[cols[1]]);
    let (dx, dy) = (s.xv[cols[2]] - ax, s.xv[cols[3]] - ay);
    let l2 = dx * dx + dy * dy;
    if l2 <= 1e-30 {
        return;
    }
    let (wx, wy) = (s.xv[cols[4]] - ax, s.xv[cols[5]] - ay);
    let t = (wx * dx + wy * dy) / l2;
    let (fx, fy) = (ax + t * dx, ay + t * dy);
    s.xv[cols[4]] = 2.0 * fx - s.xv[cols[4]];
    s.xv[cols[5]] = 2.0 * fy - s.xv[cols[5]];
}

/// The implicit function theorem at the solution in `s.xv`: `Jq · S = −B`, and the traced
/// point's rows of `S` are the derivatives the contact kernel wants — and, asked for, the
/// higher orders in `u`, to `need`, from the same factorisation (`higher_orders`).
fn finish(v: &View, s: &mut Scratch, ok: bool, need: u8) -> Val {
    let n_q = v.n_q;
    let n_dc = 1 + v.n_theta;
    let q0 = v.n_outer;
    let mut out = Val {
        x: s.xv[q0 + v.traced],
        y: s.xv[q0 + v.traced + 1],
        dx: [0.0; tape::MAX_VARS],
        dy: [0.0; tape::MAX_VARS],
        ok,
        orders: u8::from(ok),
        ..Val::default()
    };
    if !ok {
        return out;
    }
    if !assemble(v, s, Fill::JacB).is_finite() {
        out.ok = false;
        return out;
    }
    // one factorisation for every derivative direction
    s.lu.clear();
    s.lu.extend_from_slice(&s.jq);
    if !crate::linalg::lu_factor(n_q, &mut s.lu, &mut s.piv) {
        out.ok = false;
        return out;
    }
    for d in 0..n_dc {
        s.rhs.clear();
        s.rhs.extend((0..n_q).map(|i| -s.b[i * n_dc + d]));
        crate::linalg::lu_apply(n_q, &s.lu, &s.piv, &mut s.rhs);
        out.dx[d] = s.rhs[v.traced];
        out.dy[d] = s.rhs[v.traced + 1];
        if d == 0 {
            s.q1.clear();
            s.q1.extend_from_slice(&s.rhs);
        }
    }
    if need > 1 {
        higher_orders(v, s, &mut out, need.min(3));
    }
    out
}

/// `C''` and `C'''` exactly: the Taylor coefficients of the block's solution in `u`, each order
/// one solve with the factorisation `finish` already made (Wagner, Walther & Schaefer 2010).
/// Along the path `u + ε` — the geometry and the values standing, each `q` its coefficients so
/// far, each derived value `w` its own series from its tape — every row's residual is read in
/// Taylor arithmetic; with `q_k` not yet known (0), its ε^k coefficient is `R_k`, and
/// `Jq q_k = −R_k` since `q_k` enters that coefficient only through `Jq`.  Left NaN when a row's
/// kernel has no form (`taylor::has_form`).
fn higher_orders(v: &View, s: &mut Scratch, out: &mut Val, need: u8) {
    let (n_q, q0) = (v.n_q, v.n_outer);
    if s.q1.len() != n_q || v.rows.iter().any(|r| !has_form(r)) {
        return;
    }
    s.path.clear();
    s.path.push(Jet::var(s.xv[0]));
    for i in 1..q0 {
        s.path.push(Jet::constant(s.xv[i]));
    }
    for i in 0..n_q {
        s.path.push(Jet::from(&[s.xv[q0 + i], s.q1[i]]));
    }
    for t in &v.w {
        let sr = tape::eval_series_flat(t, v.n_outer, &s.xv[..v.n_outer], &mut s.ts);
        s.path.push(Jet::from_derivatives(&sr.c));
    }
    // to the third at most: a tape's series stops there, and the frame reads no further
    for order in 2..=need as usize {
        s.rhs.clear();
        s.rhs.resize(n_q, 0.0);
        let mut row0 = 0usize;
        for row @ &(kind, cols, consts) in &v.rows {
            let n_res = kernel(row).n_res;
            s.vj.clear();
            s.vj.extend(cols.iter().map(|&c| s.path[c as usize]));
            s.rj.clear();
            s.rj.resize(n_res, Jet::default());
            if !kind.jets(&s.vj, consts, &mut s.rj, &mut s.jrow) {
                return;
            }
            for t in 0..n_res {
                s.rhs[row0 + t] = -s.rj[t].0[order];
            }
            row0 += n_res;
        }
        crate::linalg::lu_apply(n_q, &s.lu, &s.piv, &mut s.rhs);
        for i in 0..n_q {
            s.path[q0 + i].0[order] = s.rhs[i];
        }
    }
    let (x, y) = (s.path[q0 + v.traced], s.path[q0 + v.traced + 1]);
    out.d2 = [x.nth(2), y.nth(2)];
    if need >= 3 {
        out.d3 = [x.nth(3), y.nth(3)];
    }
    let known = if need >= 3 { [out.d2, out.d3] } else { [out.d2, out.d2] };
    if known.iter().flatten().all(|x| x.is_finite()) {
        out.orders = need;
    }
}

/// The curve as a polyline: one march across `[u0, u1]`, each sample warm-started from the last.
/// What `Sketch::curve_polyline` draws and the pick test measures for a trace family.
///
/// The samples are walked **outward from the anchor** — down to `u0`, then, from the anchor's
/// pose again, up to `u1` — so every solve is a sample and the branch is still carried by one
/// continuation from the pose.  Marching from the anchor to `u0` first and then sampling paid
/// for the stretch between them twice, on every repaint of a curve of a drawn instance, whose
/// anchor is wherever the crank stands.  An anchor outside the interval is marched to the
/// nearer end, once, and the samples walked across from there.  Where the block stops (`carry`),
/// the samples past it stand at the last place it came to.
pub fn sweep(
    flat: &[f64],
    outer: &[f64],
    u0: f64,
    u1: f64,
    n: usize,
    anchor: Anchor,
    s: &mut Scratch,
) -> Vec<(f64, f64)> {
    let Some(v) = prepare(flat, outer, s) else { return Vec::new() };
    if n == 0 {
        return Vec::new();
    }
    if !v.rates.is_empty() {
        return rate_sweep(flat, &v, outer, u0, u1, n, anchor.u);
    }
    let q0 = v.n_outer;
    let at = |k: usize| u0 + (u1 - u0) * k as f64 / n as f64;
    // on to `u` from where it stands at `from`, and there no further once it has stopped
    let on = |s: &mut Scratch, from: &mut Option<f64>, u: f64, steps: usize| {
        if let Some(at) = *from {
            if u != at {
                refresh(&v, s, at, outer);
                *from = carry(&v, s, outer, at, u, steps).ok().map(|()| u);
            }
        }
        (s.xv[q0 + v.traced], s.xv[q0 + v.traced + 1])
    };
    let _ = cold_start(&v, s, outer, anchor);
    let mut out = vec![(0.0, 0.0); n + 1];
    // the samples on the anchor's near side of u0 (none when the anchor is before u0, all when
    // it is past u1), walked toward u0; the rest walked toward u1 from the anchor's pose again
    let toward_u0 = (0..=n).filter(|&k| (at(k) - anchor.u) * (u1 - u0) <= 0.0).count();
    let mut from = Some(anchor.u);
    if toward_u0 == 0 {
        on(s, &mut from, u0, MARCH);
    } else if toward_u0 == n + 1 {
        on(s, &mut from, u1, MARCH);
    }
    let (start, pose) = (from, s.xv[q0..q0 + v.n_q].to_vec());
    for k in (0..toward_u0).rev() {
        out[k] = on(s, &mut from, at(k), 1);
    }
    s.xv[q0..q0 + v.n_q].copy_from_slice(&pose);
    from = start;
    for (k, o) in out.iter_mut().enumerate().skip(toward_u0) {
        *o = on(s, &mut from, at(k), 1);
    }
    out
}

/// The two derivative-carrying evaluations a contact kernel makes, bundled: `kernels` calls this
/// so the residual and the Jacobian read one code path.  What each contact last came to sits in
/// front of the solve, because `System` asks for the Jacobian at the point it just asked the
/// residual of: the answer is a pure function of the constants and the columns past the contact
/// point, so remembering it is deterministic and halves the block solves.
///
/// It is remembered **per contact** and not once for the whole path.  A block evaluates every
/// contact of its kernel before the Jacobian pass begins (`point_on_body_res` walks all `n`,
/// then `point_on_body_jac` walks all `n` again), so a single slot holds the *last* contact when
/// the Jacobian asks for the *first* and never once hits — the halving it was written for only
/// ever happened for a block of one.
///
/// Given the parameter and the θ columns outright, whatever the kernel's own column layout.
pub fn kernel_eval_at(consts: &[f64], u: f64, theta_cols: &[f64]) -> Val {
    kernel_eval_to(consts, u, theta_cols, 1)
}

/// `kernel_eval_at` with the orders in `u` worked out to `need` — 2 for a curvature's residual.
///
/// **At a place the block does not come to it is where the block stops** (#1636), with no gradient:
/// a solve on its way may ask for one and go on, and one that ends there is judged by it
/// (`solve::unreached`), whatever its rows read.
pub fn kernel_eval_to(consts: &[f64], u: f64, theta_cols: &[f64], need: u8) -> Val {
    let Some((anchor_u, values, has_pose, flat)) = decode(consts) else { return Val::default() };
    let Some(n_q) = view(flat).map(|w| w.n_q) else { return Val::default() };
    if flat.len() < n_q {
        return Val::default();
    }
    let pose = has_pose.then(|| &flat[flat.len() - n_q..]);
    let mut outer = [0.0f64; tape::MAX_VARS];
    let Some(outer) = outer_of(u, theta_cols, values, &mut outer) else { return Val::default() };
    if let Some((val, _)) = rate_contact(flat, outer, anchor_u, need, false) {
        return val;
    }
    LOCUS_SCRATCH.with(|s| {
        let s = &mut *s.borrow_mut();
        // A compiled block's constants stay where they are put: `refresh_consts` rewrites a
        // trace contact's in place (it is not among `System::spans` — those are a *spline*
        // contact's knots), so the address is the contact's for the life of the system.  What
        // the rewrite may change is the instance's `values`, and those ride in `outer` too, so
        // a changed one misses below rather than reading stale.  Only a **recompile** can put
        // another contact at this address, which is why `System::new` calls `forget`.
        let key = key_of(flat);
        if let Some(seen) = s.seen.get(&key) {
            if seen.outer == outer && (seen.val.orders >= need || seen.val.orders == 0) {
                return seen.val;
            }
        }
        eval_at(flat, outer, Anchor { u: anchor_u, pose }, Some(key), need, s)
    })
}

/// **A traced curve as a tool cutting a profile** (#70, `generate::Tool::Traced`): its point and its
/// first three derivatives at `outer[0]`, exact, or `None` where it has none there.  `flat` is the
/// block and its tail (`Sketch::trace_tail`), as a contact on the curve carries them.  What was
/// answered last under `key` is carried on from — a profile's root is looked for step by step — and
/// anything further off is marched to from the home, as the curve is drawn (`sweep`).
pub(crate) fn tool(flat: &[f64], outer: &[f64], home: f64, has_pose: bool, key: (usize, usize), s: &mut Scratch)
    -> Option<[[f64; 4]; 2]>
{
    let v = view(flat)?;
    let tail = &flat[flat.len().checked_sub(v.n_q)?..];
    let val = if !v.rates.is_empty() {
        rate_val(flat, &v, outer, home, Some((*tail.first()?, *tail.get(1)?)), 3, false, false).0
    } else {
        match s.seen.get(&key) {
            Some(seen) if seen.outer == outer && seen.val.orders >= 3 => seen.val,
            _ => eval_at(flat, outer, Anchor { u: home, pose: has_pose.then_some(tail) }, Some(key), 3, s),
        }
    };
    (val.ok && val.orders >= 3).then(|| [[val.x, val.dx[0], val.d2[0], val.d3[0]],
                                         [val.y, val.dy[0], val.d2[1], val.d3[1]]])
}

/// A contact's constants, read once for both entries: `[anchor u, n_values, values…, has_pose,
/// locus flat…, pose…]` — the pose is the drawn instance's, `n_q` wide (the flat says how wide)
/// and meaningful when `has_pose` says so, reserved either way so the block's constants are one
/// width.  The flat handed back still carries the pose after it, which `view` ignores.
fn decode(consts: &[f64]) -> Option<(f64, &[f64], bool, &[f64])> {
    let (u, values, rest) = contact_prefix(consts, tape::MAX_VARS)?;
    let (&has_pose, flat) = rest.split_first()?;
    Some((u, values, has_pose == 1.0, flat))
}

/// The prefix every family contact's constants start with — `[anchor, n_values, values…]` —
/// and what follows it.  At most `max` values.
pub(crate) fn contact_prefix(consts: &[f64], max: usize) -> Option<(f64, &[f64], &[f64])> {
    let &u = consts.first()?;
    let &nv = consts.get(1)?;
    if !(nv >= 0.0 && nv <= max as f64) {
        return None;
    }
    let nv = nv as usize;
    Some((u, consts.get(2..2 + nv)?, consts.get(2 + nv..)?))
}

/// Where a contact's constants live, which is what its remembered pose is keyed by: a compile
/// is the one thing that moves them.
pub(crate) fn key_of(flat: &[f64]) -> (usize, usize) {
    (flat.as_ptr() as usize, flat.len())
}

/// The outer vector: the parameter column, the θ columns, then the given numbers — the columns
/// the whole at most `N`.
pub(crate) fn outer_of<'a, const N: usize>(u: f64, theta: &[f64], values: &[f64], into: &'a mut [f64; N])
    -> Option<&'a [f64]>
{
    let width = 1 + theta.len() + values.len();
    if width > N {
        return None;
    }
    into[0] = u;
    into[1..1 + theta.len()].copy_from_slice(theta);
    into[1 + theta.len()..width].copy_from_slice(values);
    Some(&into[..width])
}

/// One Newton solve of the block at `u` from a pose already found — the step a resume and a
/// difference both take.  `true` when it converged; the pose is then in `s.xv`.
fn warm(v: &View, s: &mut Scratch, u: f64, outer: &[f64], q: &[f64]) -> bool {
    refresh(v, s, u, outer);
    s.xv[v.n_outer..v.n_outer + v.n_q].copy_from_slice(q);
    newton(v, s)
}

/// A traced curve's **frame** at a contact: the point, its exact first derivative in `[u, θ…]`
/// (the implicit function theorem, as `kernel_eval_to` gives it), and the Jacobian of that first
/// derivative — and, asked for (`need` 3), `C''`, `C'''` and the Jacobian of `C''`.  Along `u`
/// the Jacobians are exact where the block has Taylor forms (`∂C'/∂u` is `C''`, `∂C''/∂u` is
/// `C'''`); along θ they are a **forward difference** of the exact derivatives from the
/// memoised centre, one warm-started block solve per column.  A contact's residual is exact;
/// its Jacobian is accurate to the difference, which is what a solver's Jacobian needs and no
/// more.
#[derive(Clone, Copy, Debug)]
pub struct Frame<const W: usize = { tape::MAX_VARS }> {
    pub val: Val<W>,
    /// `d1[k][j] = ∂(dC_k/du)/∂outer[j]` for `k` in x, y.
    pub d1: [[f64; W]; 2],
    /// `d2[k][j] = ∂(d²C_k/du²)/∂outer[j]` — NaN unless asked for and the block has forms.
    pub d2: [[f64; W]; 2],
}

pub fn kernel_frame(consts: &[f64], u: f64, theta_cols: &[f64], need: u8) -> Frame {
    if let Some((anchor_u, values, _, flat)) = decode(consts) {
        let mut outer = [0.0f64; tape::MAX_VARS];
        if let Some(outer) = outer_of(u, theta_cols, values, &mut outer) {
            if let Some((val, r)) = rate_contact(flat, outer, anchor_u, need, true) {
                return rate_frame(val, r.as_ref());
            }
        }
    }
    let val = kernel_eval_to(consts, u, theta_cols, need);
    let mut d1 = [[0.0f64; tape::MAX_VARS]; 2];
    let mut d2 = [[f64::NAN; tape::MAX_VARS]; 2];
    if !val.ok {
        return Frame { val, d1, d2 };
    }
    let Some((_, values, _, flat)) = decode(consts) else { return Frame { val, d1, d2 } };
    let mut outer = [0.0f64; tape::MAX_VARS];
    let Some(outer) = outer_of(u, theta_cols, values, &mut outer) else {
        return Frame { val, d1, d2 };
    };
    let key = key_of(flat);
    LOCUS_SCRATCH.with(|s| {
        let s = &mut *s.borrow_mut();
        // the pose the centre was answered at — `kernel_eval_at` always leaves it here
        let mut q = [0.0f64; MAX_Q];
        let Some(n_q) = s.seen.get(&key).map(|p| {
            q[..p.q.len()].copy_from_slice(&p.q);
            p.q.len()
        }) else { return };
        let Some(vw) = prepare(flat, outer, s) else { return };
        let mut probe = [0.0f64; tape::MAX_VARS];
        probe[..outer.len()].copy_from_slice(outer);
        // along u the theorem's own higher orders, where the block gave them
        let exact = val.orders >= 2;
        if exact {
            d1[0][0] = val.d2[0];
            d1[1][0] = val.d2[1];
            d2[0][0] = val.d3[0];
            d2[1][0] = val.d3[1];
        }
        // a probe needs one order fewer than the centre: it is differenced once
        let probe_need = val.orders.saturating_sub(1).max(1);
        for j in usize::from(exact)..1 + theta_cols.len() {
            let h = 1e-5 * outer[j].abs().max(1.0);
            probe[j] = outer[j] + h;
            // a continuation step of one difference from the remembered pose, never a cold
            // start, so the branch cannot change under it; the perturbed pose is not kept
            let ok = warm(&vw, s, probe[0], &probe[..outer.len()], &q[..n_q]);
            let f = if ok { finish(&vw, s, true, probe_need) } else { Val::default() };
            probe[j] = outer[j];
            if !f.ok || f.orders < probe_need {
                d1 = [[f64::NAN; tape::MAX_VARS]; 2];
                d2 = [[f64::NAN; tape::MAX_VARS]; 2];
                return;
            }
            d1[0][j] = (f.dx[0] - val.dx[0]) / h;
            d1[1][j] = (f.dy[0] - val.dy[0]) / h;
            if val.orders >= 3 {
                d2[0][j] = (f.d2[0] - val.d2[0]) / h;
                d2[1][j] = (f.d2[1] - val.d2[1]) / h;
            }
        }
    });
    Frame { val, d1, d2 }
}

/* -- a body that states a rate (#339 D2) ------------------------------------------------------ */

/// A contact on a body that states a rate, read at `outer[0]` with its gradient (and, `frame`,
/// its derivatives' too) — `None` for any other block.  The contact's constants carry the curve's
/// interval where a pose would be, so every contact inside it reads one march.
fn rate_contact(flat: &[f64], outer: &[f64], home: f64, need: u8, frame: bool)
    -> Option<(Val, Option<crate::rates::Reading>)> {
    let v = view(flat).filter(|v| !v.rates.is_empty() && flat.len() >= v.n_q)?;
    let tail = &flat[flat.len() - v.n_q..];
    Some(rate_val(flat, &v, outer, home, Some((tail[0], tail[1])), need, true, frame))
}

/// A body that states a rate, read at `outer[0]`: the flow from its home, as a `Val` — and the
/// reading behind it, the sensitivities of its derivatives too where `frame`.
fn rate_val(flat: &[f64], v: &View, outer: &[f64], home: f64, domain: Option<(f64, f64)>,
            need: u8, sens: bool, frame: bool) -> (Val, Option<crate::rates::Reading>) {
    let (u, body) = (outer[0], v.rate_body());
    let to = crate::rates::reach(home, u, domain);
    let Ok(m) = crate::rates::remembered(&body, flat, outer, home, to) else {
        return (Val::default(), None);
    };
    let Some(r) = body.read(&m, u, need.max(1), sens, frame) else {
        return (Val::default(), None);
    };
    let mut val = Val { ok: true, orders: r.orders, ..Val::default() };
    val.x = r.d[0][0];
    val.y = r.d[0][1];
    val.dx[0] = r.d[1][0];
    val.dy[0] = r.d[1][1];
    for (j, g) in r.dc.iter().enumerate().take(tape::MAX_VARS - 1) {
        val.dx[1 + j] = g[0];
        val.dy[1 + j] = g[1];
    }
    if r.orders >= 2 {
        val.d2 = [r.d[2][0], r.d[2][1]];
    }
    if r.orders >= 3 {
        val.d3 = [r.d[3][0], r.d[3][1]];
    }
    (val, Some(r))
}

/// A `Frame` from a rate body's reading: along `u` its own higher orders, along each column the
/// sensitivities of its derivatives.
fn rate_frame(val: Val, r: Option<&crate::rates::Reading>) -> Frame {
    let mut d1 = [[0.0f64; tape::MAX_VARS]; 2];
    let mut d2 = [[f64::NAN; tape::MAX_VARS]; 2];
    let Some(r) = r.filter(|_| val.ok) else { return Frame { val, d1, d2 } };
    for k in 0..2 {
        d1[k][0] = r.d[2][k];
        if r.orders >= 3 {
            d2[k][0] = r.d[3][k];
        }
        for (j, g) in r.dd1.iter().enumerate().take(tape::MAX_VARS - 1) {
            d1[k][1 + j] = g[k];
        }
        for (j, g) in r.dd2.iter().enumerate().take(tape::MAX_VARS - 1) {
            d2[k][1 + j] = g[k];
        }
    }
    Frame { val, d1, d2 }
}

/// A rate body's curve over `[u0, u1]` in `n` chords: the march from the home to each end, read
/// at every sample.  Where a march is refused the samples stop at the last place it reached.
fn rate_sweep(flat: &[f64], v: &View, outer: &[f64], u0: f64, u1: f64, n: usize, home: f64)
    -> Vec<(f64, f64)> {
    let body = v.rate_body();
    let mut out = Vec::with_capacity(n + 1);
    let at = |k: usize| u0 + (u1 - u0) * k as f64 / n as f64;
    let marches: Vec<Option<std::rc::Rc<crate::rates::March>>> = [u0, u1]
        .iter()
        .map(|&end| {
            let to = crate::rates::reach(home, end, Some((u0, u1)));
            crate::rates::remembered(&body, flat, outer, home, to).ok()
        })
        .collect();
    for k in 0..=n {
        let u = at(k);
        let m = if (u - home) * (u0 - home) > 0.0 { &marches[0] } else { &marches[1] };
        let Some(r) = m.as_ref().and_then(|m| body.read(m, u, 1, false, false)) else { continue };
        out.push((r.d[0][0], r.d[0][1]));
    }
    out
}

/// How far a body that states a rate is integrated across `domain` from `home` (#339 D2), each
/// way (`rates::reaches`): `None` for any other block.
pub fn rate_reach(flat: &[f64], outer: &[f64], home: f64, domain: (f64, f64))
    -> Option<[crate::rates::Reached; 2]> {
    let v = view(flat).filter(|v| !v.rates.is_empty())?;
    let ends = [domain.0.min(domain.1), domain.0.max(domain.1)];
    Some(crate::rates::reaches(&v.rate_body(), flat, outer, home, ends))
}

/// Drop every remembered pose.  Every compile calls it (`system::forget_at_compile`): a contact's
/// constants are addressed by where they live, and a compile is the one thing that moves them.
pub fn forget() {
    LOCUS_SCRATCH.with(|s| s.borrow_mut().seen.clear());
}

thread_local! {
    /// Scratch the kernel path runs in — a kernel is a `fn` and cannot own state, and allocating
    /// per residual is the one thing the compile-to-plan seam exists to prevent.
    static LOCUS_SCRATCH: std::cell::RefCell<Scratch> = {
        crate::system::forget_at_compile(forget);
        std::cell::RefCell::new(Scratch::new())
    };
}

// Object file schema.
crate::record!(Locus { flat });
