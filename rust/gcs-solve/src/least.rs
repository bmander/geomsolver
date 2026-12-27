//! **The least of a number** (`least L`, §9.13, #74): no freedom of the drawing makes the unknown
//! `L` smaller, near where things are drawn.
//!
//! The rows are solved first without the statement, and `L` lowered from there along the freedoms
//! they leave (`lower`): a step of Newton's with the second order in it, so it goes down and never
//! to a greatest value, the rows solved again after each.  **A bound still only rules out; it is
//! `least` that moves, and the bound is where it stops**: one the step would break is held as the
//! equation at its edge from there on, and let go again where `L` falls inside it.
//!
//! What it comes to is kept (`Settled`), as rows: at the least, the rate of `L` along each freedom
//! is nothing, and the rate of *that* along the drawing is a row (`Settled::rows`), linear and
//! exact there.  The bounds it stands on are rows of the statement's too.  So rank, freedoms, a
//! drag and a claim read the statement as they read any other (`CKind::Least`, one kernel to a
//! statement), and a drag takes the rows again where each frame ends (`follow`).
//!
//! **The second order is differences of the rows' own Jacobian**, which is written out for every
//! kernel.  A second derivative reads the same in either order, so what the differences come to is
//! checked against itself (`Local::read`), and a drawing whose rows do not say it surely is refused
//! by the statement that does not (`Verdict::Unread`).

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::constraints::{Arg, CKind, Constraint, SpecKind};
use crate::kernels::Kernel;
use crate::linalg::{dot, min_norm_solve, norm, sym_eigen, Mat};
use crate::model::Sketch;
use crate::rng::Rng;
use crate::solve::{bound_reading, bound_tol, collapsed, negative_radii, orientations_hold,
                   radius_negative, BlockMode, SolveOpts, COLLAPSE_TOL};
use crate::system::{System, RANK_TOL};
use crate::units::Dim;

mod band;

/// How many steps are taken toward a least.
const STEPS: usize = 200;
/// How many times a step is halved before it is given up.
const HALVINGS: usize = 30;
/// A step this small beside the drawing is the last.
const STILL: f64 = 1e-10;
/// A curvature of `L` this small, times the drawing's extent, is none.
const FLAT: f64 = 1e-7;
/// How far a difference is taken, of the extent: it is read there and at half of it, and what the
/// two say together has lost the error that goes as the step's square.
const STEP: f64 = 1e-6;
/// The parts of `STEP` it is taken over in turn, until a second derivative reads the same in either
/// order: a length about to vanish curves as one over it, and is shorter than the first of them.
const STEPPED: [f64; 3] = [1.0, 0.1, 0.01];
/// How far two readings of one second derivative may stand apart, of the largest.
const AGREE: f64 = 1e-4;
/// How far a freedom that seems to leave `L` as it is is tried, of the extent.
const PROBE: f64 = 3e-2;
/// How many times its size the drawing grows before `L` is said to fall without end.
const AWAY: f64 = 1e3;

/// What a `least` came to.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// `L` is least here, near where things are drawn.
    Least,
    /// Least here so far as is told: a freedom moves `L` by less than its second order can say.
    Degenerate,
    /// `L` still falls along what the bounds it stands on leave, by less in several steps than a
    /// bound is held to: as low as the solve can tell, and no freedom but the bounds' is taken.
    Slow,
    /// No freedom of the drawing moves `L`: the statement takes nothing.
    Unmoved,
    /// Nothing holds `L` up: it falls without end, point `.0` running off (`None` where none does,
    /// an angle that turns and turns).
    Falls(Option<u32>),
    /// Nothing holds `L` up: it shrinks to nothing, and the drawing with it.
    Vanishes,
    /// The least is exactly nothing, every other statement still met there.
    Nothing,
    /// `L` falls until the magnitude the statement `.0` gives comes to nothing.
    Spent(u32),
    /// `L` falls until a circle the drawing finds has shrunk to nothing.
    Shrinks(u32),
    /// `L` falls until a stated orientation would turn over.
    Turns,
    /// Another `least`, by its constraint, moves by a freedom this one takes.
    Shared(u32),
    /// The second order of the statement `.0` is not surely known.
    Unread(u32),
    /// No least was found.
    Lost,
}

impl Verdict {
    /// Whether the statement is met.
    pub fn met(&self) -> bool {
        matches!(self, Verdict::Least | Verdict::Degenerate | Verdict::Slow | Verdict::Unmoved)
    }

    /// Whether `L` is told to be the least there: met, and nothing left to say of it.  A `Slow` one
    /// still falls and a `Degenerate` one may, so a reader is shown what is said of either.
    pub fn told(&self) -> bool {
        matches!(self, Verdict::Least | Verdict::Unmoved)
    }
}

/// What a `least` came to at one pose, and the rows it holds the drawing by there.
#[derive(Clone, Debug)]
pub struct Settled {
    /// the statement's constraint
    pub cid: u32,
    pub verdict: Verdict,
    /// the bounds `L` stands on
    pub held_by: Vec<u32>,
    /// the parameters its rows read
    pub cols: Vec<u32>,
    /// its rows, over `cols`, each of unit length in world lengths
    pub rows: Vec<Vec<f64>>,
    /// what each comes to where `L` is least
    pub rhs: Vec<f64>,
    /// the pose it was read at
    at: Vec<f64>,
    /// whether what it is least by reads its own columns alone: it is the same wherever the rest of
    /// the drawing stands
    closed: bool,
    /// whether a drawing followed keeps it as it is (`keep`)
    kept: bool,
}

impl Settled {
    fn none(cid: u32, verdict: Verdict, sk: &Sketch) -> Settled {
        Settled { cid, verdict, held_by: Vec::new(), cols: Vec::new(), rows: Vec::new(),
                  rhs: Vec::new(), at: sk.get_x(), closed: false, kept: false }
    }
}

/* -- the statement as a constraint -------------------------------------------------------------- */

fn settled(sk: &Sketch, cid: u32) -> Option<&Settled> {
    sk.leasts.iter().find(|s| s.cid == cid)
}

/// The rows it states: none until it is settled.
pub fn rows(sk: &Sketch, cid: u32) -> usize {
    settled(sk, cid).map_or(0, |s| s.rows.len())
}

pub fn columns(sk: &Sketch, cid: u32) -> Vec<u32> {
    settled(sk, cid).map(|s| s.cols.clone()).unwrap_or_default()
}

/// Its constants: each row and what it comes to.
pub fn pack(sk: &Sketch, cid: u32) -> Vec<f64> {
    settled(sk, cid).map(|s| {
        s.rows.iter().zip(&s.rhs).flat_map(|(r, c)| r.iter().copied().chain([*c])).collect()
    }).unwrap_or_default()
}

pub fn kernel(sk: &Sketch, cid: u32) -> Kernel {
    let (n_res, n_par) = settled(sk, cid).map_or((0, 0), |s| (s.rows.len(), s.cols.len()));
    Kernel { name: "least", n_res, n_par, n_const: n_res * (n_par + 1), degree: 1, res, jac,
             const_jac: None, form: None }
}

/// How many rows and columns one instance has, of its values and its constants.
fn widths(n: usize, v: &[f64], k: &[f64]) -> (usize, usize) {
    let n_par = v.len() / n;
    (k.len() / n / (n_par + 1), n_par)
}

fn res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (m, p) = widths(n, v, k);
    for i in 0..n * m {
        let row = &k[i * (p + 1)..(i + 1) * (p + 1)];
        r[i] = dot(&row[..p], &v[(i / m) * p..(i / m + 1) * p]) - row[p];
    }
}

fn jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (m, p) = widths(n, v, k);
    for i in 0..n * m {
        j[i * p..(i + 1) * p].copy_from_slice(&k[i * (p + 1)..i * (p + 1) + p]);
    }
}

/* -- what the drawing is where it stands -------------------------------------------------------- */

/// `L` where the drawing stands: how the freedoms it depends on move it, to second order.
struct Local {
    /// the free columns of `L`'s part of the drawing
    cols: Vec<usize>,
    /// a basis of its freedoms, over `cols`
    n: Mat,
    /// `L`'s rate along each
    g: Vec<f64>,
    /// its curvature along each two, on the rows
    h: Mat,
    /// the same before the last basis is taken: the rate of each `g` over `cols`
    wn: Mat,
}

impl Local {
    /// `None` where `L` is held outright.  `Err` names the statement whose second order is not
    /// surely known.
    fn read(sk: &Sketch, sys: &mut System, p: u32) -> Result<Option<Local>, u32> {
        let Ok(at) = usize::try_from(sys.col_of[p as usize]) else { return Ok(None) };
        let (adj, row_c) = sys.structure();
        let (rows, cols) = part_of(&adj, sys.n_free, at);
        let z = sys.z0(sk);
        let j = sys.conditioned(&z).select(&rows, &cols);
        let null = j.rank_and_nullspace(RANK_TOL);
        let n = null.null();
        let mut grad = vec![0.0; cols.len()];
        grad[cols.iter().position(|&c| c == at).expect("its own part")] = 1.0 / sys.col_scale[at];
        let back: Vec<f64> = grad.iter().map(|x| -x).collect();
        let (lambda, _) = min_norm_solve(&j.as_mat().transpose(), &back, RANK_TOL);
        let g = n.mul_t_vec(&grad);
        for part in STEPPED {
            let step = STEP * part * sys.extent.max(1.0);
            let mut wn = Mat::zeros(cols.len(), n.cols);
            for k in 0..n.cols {
                let mut pull = |s: f64| -> Vec<f64> {
                    let mut y = z.clone();
                    for (i, &c) in cols.iter().enumerate() {
                        y[c] += s * n.at(i, k);
                    }
                    sys.conditioned(&y).select(&rows, &cols).as_mat().mul_t_vec(&lambda)
                };
                let mut rate = |s: f64| -> Vec<f64> {
                    pull(s).iter().zip(&pull(-s)).map(|(a, b)| (a - b) / (2.0 * s)).collect()
                };
                let (whole, half) = (rate(step), rate(step / 2.0));
                for (i, (w, h)) in whole.iter().zip(&half).enumerate() {
                    wn.set(i, k, (4.0 * h - w) / 3.0);
                }
            }
            let mut h = Mat::zeros(n.cols, n.cols);
            for k in 0..n.cols {
                for (i, x) in n.mul_t_vec(&wn.col(k)).into_iter().enumerate() {
                    h.set(i, k, x);
                }
            }
            let most = h.data.iter().fold(0.0f64, |m, x| m.max(x.abs()));
            let apart = (0..n.cols).flat_map(|i| (0..i).map(move |k| (i, k)))
                .map(|(i, k)| (h.at(i, k) - h.at(k, i)).abs()).fold(0.0, f64::max);
            let sure = AGREE * most.max(FLAT / sys.extent.max(1.0));
            if most.is_finite() && g.iter().all(|x| x.is_finite()) && apart <= sure {
                return Ok(Some(Local { cols, n, g, h, wn }));
            }
        }
        Err(rows.iter().map(|&r| row_c[r])
            .find(|&c| sk.constraint(c).is_some_and(|c| c.solves(sk)))
            .unwrap_or_else(|| rows.first().map_or(0, |&r| row_c[r])))
    }
}

/// The rows and columns of the part of the drawing column `at` is in.
fn part_of(adj: &[Vec<usize>], n: usize, at: usize) -> (Vec<usize>, Vec<usize>) {
    let mut of_col = vec![Vec::new(); n];
    for (r, cs) in adj.iter().enumerate() {
        for &c in cs {
            of_col[c].push(r);
        }
    }
    let (mut row, mut col) = (vec![false; adj.len()], vec![false; n]);
    let mut left = vec![at];
    col[at] = true;
    while let Some(c) = left.pop() {
        for &r in &of_col[c] {
            if std::mem::replace(&mut row[r], true) {
                continue;
            }
            for &k in &adj[r] {
                if !std::mem::replace(&mut col[k], true) {
                    left.push(k);
                }
            }
        }
    }
    let on = |v: Vec<bool>| v.into_iter().enumerate().filter(|x| x.1).map(|x| x.0).collect();
    (on(row), on(col))
}

/* -- lowered ------------------------------------------------------------------------------------ */

/// A bound held at an edge: its place among the constraints, and whether that is its interval's
/// high end, where it has one.
#[derive(Clone, Copy, PartialEq)]
struct Held {
    c: usize,
    hi: bool,
}

/// `sk` with each of `held` the equation at its edge, `inside` that far within it.
fn pressed(sk: &Sketch, held: &[Held], inside: Option<(usize, f64)>) -> Sketch {
    let mut out = sk.clone();
    for (k, h) in held.iter().enumerate() {
        let c = &mut out.constraints[h.c];
        let (Some(b), Some(at)) = (c.bound.take(), c.kind.dimension_slot()) else { continue };
        let upper = h.hi || b.cmp == crate::vocab::Cmp::Le;
        let by = inside.filter(|i| i.0 == k).map_or(0.0, |i| if upper { -i.1 } else { i.1 });
        match &mut c.free {
            // an edge that reads an unknown is the equation it would be, not a number (§9.6)
            Some(f) if !h.hi => f.c += by,
            _ => {
                let at_edge = if h.hi { b.hi.unwrap_or(0.0) } else { c.args[at].num() };
                c.free = None;
                c.args[at] = Arg::Num(at_edge + by);
            }
        }
    }
    // what a drag pulls by is no statement of the drawing
    out.constraints.retain(|c| !c.soft);
    out
}

/// The solve a step ends with: from where it stands, and no farther afield.
const BACK: SolveOpts = SolveOpts {
    method: crate::newton::Method::DogLeg,
    tol: 1e-14,
    acceptance_tol: 1e-9,
    max_nfev: 0,
    writeback: true,
    max_iter: 60,
    dense: None,
    rehome: true,
    retry: false,
    blocks: BlockMode::Off,
};

/// The unknown statement `cid` names, and what it is a number of: as declared, or in a part of a
/// drawing, which carries no declaration, as what reads it.
fn named(sk: &Sketch, cid: u32) -> Option<(u32, Dim)> {
    let c = sk.constraint(cid)?;
    let Some(Arg::Str(name)) = c.args.first() else { return None };
    let p = *sk.free_vars.get(name)?;
    let read = || sk.free_dimensions.get(name).copied();
    Some((p, sk.declared.get(name).map(|d| d.dim).or_else(read).unwrap_or(Dim::SCALAR)))
}

/// Whether statement `c` reads the unknown `p`.
fn reads(sk: &Sketch, c: u32, p: u32) -> bool {
    sk.constraint(c).and_then(|c| c.free).is_some_and(|f| f.param == p)
}

/// The magnitude whose stated number has come to nothing, or below, as `sk` stands: past there it
/// is met nowhere, so what lowers `L` stops.  `below` asks for one past nothing alone.
fn spent(sk: &Sketch, below: bool) -> Option<u32> {
    let none = 1e-6 * sk.extent().max(1.0);
    sk.constraints.iter().filter(|c| c.states_rows() && c.free.is_some())
        .filter(|c| c.reading_range().0 == 0.0 && c.kind.dimension_kind() == SpecKind::Length)
        .find(|c| {
            let d = c.kind.dimension_slot().map_or(1.0, |at| c.args[at].num());
            if below { d < -1e-3 * none } else { d <= none }
        })
        .map(|c| c.id)
}

/// What statement `cid` is the least of, as it names it.
pub fn name_of(sk: &Sketch, cid: u32) -> String {
    match sk.constraint(cid).and_then(|c| c.args.first()) {
        Some(Arg::Str(name)) => name.clone(),
        _ => String::new(),
    }
}

/// What its number is where `sk` stands, and of what.
pub fn value(sk: &Sketch, cid: u32) -> Option<(f64, Dim)> {
    named(sk, cid).map(|(p, d)| (sk.params[p as usize].value, d))
}

/// `L` lowered from where `sk` stands to its least, the drawing left there; every other statement
/// in `sk.leasts` held by its rows.
fn lower(sk: &mut Sketch, cid: u32) -> Settled {
    sk.leasts.retain(|s| s.cid != cid);
    let Some((p, dim)) = named(sk, cid) else {
        return Settled::none(cid, Verdict::Unmoved, sk);
    };
    // a number held, as a march holds it, is no drawing's to lower
    if sk.params[p as usize].fixed {
        return Settled::none(cid, Verdict::Unmoved, sk);
    }
    // held at places of a curve that move as the drawing does (#74)
    let limits = crate::follow::limited();
    if sk.constraints.iter().any(|c| {
        c.bound.is_some() && !c.claim && (c.ranged.is_some() || c.over.is_some() && limits)
    }) {
        return band::lower(sk, cid, p, dim);
    }
    let first = sk.get_x();
    let size = sk.extent().max(1.0);
    let turned = orientations_hold(sk);
    let value = |sk: &Sketch| sk.params[p as usize].value;
    let began = value(sk);
    let mut trust = 0.25 * size;
    let mut held: Vec<Held> = Vec::new();
    let mut rng = Rng::new(74);
    for _ in 0..STEPS {
        // a length at nothing is a magnitude's end, or a signed measure's on its way past
        if dim == Dim::LENGTH && value(sk).abs() <= 1e-6 * size {
            let on = pressed(sk, &held, None);
            match [-1e-3, -1e-5].into_iter().find_map(|v| past(&on, p, v * size)) {
                Some(there) if keeps(&there, &held, turned) => put(sk, &there),
                _ => return Settled::none(cid, nothing(sk, p), sk),
            };
            continue;
        }
        let grown = sk.extent() > AWAY * size;
        if grown || (dim == Dim::ANGLE && value(sk) < began - 720.0) {
            let who = grown.then(|| farthest(sk, &first)).flatten();
            return Settled::none(cid, Verdict::Falls(who), sk);
        }
        let mut on = pressed(sk, &held, None);
        let mut sys = System::new(&on);
        let local = match Local::read(&on, &mut sys, p) {
            Ok(Some(l)) => l,
            Ok(None) => return Settled::none(cid, Verdict::Unmoved, sk),
            Err(c) => return Settled::none(cid, Verdict::Unread(c), sk),
        };
        let (d, v) = sym_eigen(&local.h);
        let along: Vec<Vec<f64>> = (0..d.len()).map(|k| v.col(k)).collect();
        let flat = FLAT / size;
        // each freedom's own Newton step: down its slope, however it curves
        let mut y = vec![0.0; d.len()];
        for (&d, v) in d.iter().zip(&along) {
            let s = dot(v, &local.g);
            // a slope the differences' own error makes along a flat freedom is none
            if d.abs() <= flat && s.abs() <= 1e-9 {
                continue;
            }
            let t = -s / d.abs().max(flat);
            y.iter_mut().zip(v).for_each(|(y, v)| *y += t * v);
        }
        let len = norm(&y);
        if len <= STILL * size {
            // still: is it a least?  One freedom that curves the other way, or a flat one along
            // which `L` falls farther off, goes on down; a bound `L` falls inside is let go
            let probes = d.iter().zip(&along).filter(|(d, _)| **d < -flat)
                .map(|(_, v)| (v.clone(), 1e-2)).take(1);
            let level: Vec<&Vec<f64>> =
                d.iter().zip(&along).filter(|(d, _)| d.abs() <= flat).map(|x| x.1).collect();
            let mixed: Vec<(Vec<f64>, f64)> = (0..if level.is_empty() { 0 } else { 2 }).map(|_| {
                let mut y = vec![0.0; d.len()];
                for v in &level {
                    let t = rng.next() - 0.5;
                    y.iter_mut().zip(*v).for_each(|(y, v)| *y += t * v);
                }
                let n = norm(&y);
                y.iter_mut().for_each(|y| *y /= n);
                (y, PROBE)
            }).collect();
            let (mut lower, mut rises) = (None, false);
            for (dir, far) in probes.chain(mixed) {
                for s in [far * size, -far * size] {
                    let to: Vec<f64> = dir.iter().map(|x| s * x).collect();
                    let Some(there) = stepped(&on, &local, &to)
                        .and_then(|t| valley(t, p, &local.n.mul_vec(&dir))) else {
                        continue;
                    };
                    let fell = value(&there) - value(sk);
                    if fell < -1e-9 * size && keeps(&there, &held, turned) {
                        lower = Some(there);
                        break;
                    }
                    rises |= fell > 1e-9 * size;
                }
                if lower.is_some() {
                    break;
                }
            }
            if let Some(there) = lower {
                put(sk, &there);
                continue;
            }
            if let Some(k) = (0..held.len()).find(|&k| lets_go(sk, &held, k, p)) {
                held.remove(k);
                continue;
            }
            if let Some(c) = spent(sk, false).filter(|&c| reads(sk, c, p)) {
                return Settled::none(cid, Verdict::Spent(c), sk);
            }
            let taken: Vec<&Vec<f64>> =
                d.iter().zip(&along).filter(|(d, _)| **d > flat).map(|x| x.1).collect();
            return finish(sk, cid, &mut on, &mut sys, &local, &taken, &held, rises);
        }
        let mut scale = (trust / len).min(1.0);
        let full = scale >= 1.0;
        let (mut went, mut turns) = (false, false);
        for k in 0..HALVINGS {
            let to: Vec<f64> = y.iter().map(|y| scale * y).collect();
            let next = stepped(&on, &local, &to)
                .filter(|t| value(t) < value(sk) + 1e-13 * size && spent(t, true).is_none())
                .filter(|t| {
                    let ok = !turned || orientations_hold(t);
                    turns |= !ok;
                    ok
                });
            let Some(next) = next else {
                scale *= 0.5;
                continue;
            };
            trust = if k > 0 { scale * len } else if full { trust } else { 2.0 * trust };
            match broken(&next, &held) {
                None => put(sk, &next),
                // the first bound broken is held where it is met: from there on `L` runs along it
                Some(h) => {
                    held.push(h);
                    let mut met = pressed(sk, &held, None);
                    let ok = System::new(&met).solve(&mut met, BACK).success
                        && upright(sk, &mut met);
                    if !ok || value(&met) > value(sk) + 1e-9 * size {
                        held.pop();
                        scale *= 0.5;
                        continue;
                    }
                    put(sk, &met);
                }
            }
            went = true;
            break;
        }
        // stopped, or only creeping at what stops it
        if !went || (scale < 1.0 && scale * len <= 1e-7 * size) {
            return Settled::none(cid, stopped(sk, turns), sk);
        }
    }
    Settled::none(cid, Verdict::Lost, sk)
}

/// `sk` stood where `there` is, the numbers its dimensions come to with it.
fn put(sk: &mut Sketch, there: &Sketch) {
    sk.set_x(&there.get_x());
    crate::expr::sync_free(sk);
}

/// `on` with the unknown `p` held at `v` and its rows solved from there, let go again after.
fn past(on: &Sketch, p: u32, v: f64) -> Option<Sketch> {
    let mut out = on.clone();
    out.params[p as usize].value = v;
    out.params[p as usize].fixed = true;
    crate::expr::sync_free(&mut out);
    let met = System::new(&out).solve(&mut out, BACK).success;
    out.params[p as usize].fixed = false;
    (met && upright(on, &mut out) && spent(&out, true).is_none()).then_some(out)
}

/// `on` moved by `to` along the freedoms `local` reads, its rows solved again from there; `None`
/// where they are not met, or are met somewhere else.
fn stepped(on: &Sketch, local: &Local, to: &[f64]) -> Option<Sketch> {
    moved(on, &local.cols, &local.n.mul_vec(to))
}

/// `on` moved `by` over the free columns `cols`, its rows solved again from there.
fn moved(on: &Sketch, cols: &[usize], by: &[f64]) -> Option<Sketch> {
    let mut out = on.clone();
    let mut sys = System::new(&out);
    let z = sys.z0(&out);
    let mut there = z.clone();
    cols.iter().zip(by).for_each(|(&c, d)| there[c] += d);
    out.set_x(&sys.full_x(&there));
    if !sys.solve(&mut out, BACK).success {
        return None;
    }
    let end = sys.z0(&out);
    let back: Vec<f64> = end.iter().zip(&there).map(|(a, b)| a - b).collect();
    (norm(&back) <= 2.0 * norm(by) + 1e-9 * sys.extent.max(1.0) && upright(on, &mut out))
        .then_some(out)
}

/// **A step ends on no negative radius**, as a document solve does (`System::positive`): one that
/// takes a found radius of `on` through nothing has its sign turned, the same figure where every
/// row still holds.  Where one does not (circles touching from outside, one now inside the other)
/// the step goes past what the drawing says, and is not taken.
fn upright(on: &Sketch, out: &mut Sketch) -> bool {
    let below = negative_radii(out);
    if below.is_empty() || radius_negative(on) {
        return true;
    }
    for r in below {
        out.params[r as usize].value *= -1.0;
    }
    let mut sys = System::new(out);
    let z = sys.z0(out);
    sys.max_relative_residual(&z) < BACK.acceptance_tol
}

/// The circle the drawing finds that has shrunk to nothing where `sk` stands.
fn shrunk(sk: &Sketch) -> Option<u32> {
    let none = 1e-6 * sk.extent().max(1.0);
    sk.circles.iter().position(|c| {
        let r = &sk.params[c.radius as usize];
        !r.fixed && r.value.abs() <= none
    }).map(|i| i as u32)
}

/// Why a lowering stops where `sk` stands, short of a least: `turns`, an orientation would turn.
fn stopped(sk: &Sketch, turns: bool) -> Verdict {
    match (spent(sk, false), shrunk(sk)) {
        _ if turns => Verdict::Turns,
        (Some(c), _) => Verdict::Spent(c),
        (_, Some(k)) => Verdict::Shrinks(k),
        _ => Verdict::Lost,
    }
}

/// `on` brought down the freedoms `L` curves up along, but the one it was stepped by, `off`: a
/// drawing that swings whole with `L` least is as low wherever it swings, though a straight step off
/// it need not be.
fn valley(mut on: Sketch, p: u32, off: &[f64]) -> Option<Sketch> {
    let size = on.extent().max(1.0);
    for _ in 0..12 {
        let mut sys = System::new(&on);
        let local = Local::read(&on, &mut sys, p).ok()??;
        let n = local.g.len();
        let mut u = if off.len() == local.cols.len() { local.n.mul_t_vec(off) } else { vec![0.0; n] };
        let len = norm(&u).max(f64::MIN_POSITIVE);
        u.iter_mut().for_each(|x| *x /= len);
        // the curvature across `u`: `(1 − uuᵀ) H (1 − uuᵀ)`
        let hu = local.h.mul_vec(&u);
        let uhu = dot(&u, &hu);
        let mut h = Mat::zeros(n, n);
        for i in 0..n {
            for k in 0..n {
                h.set(i, k, local.h.at(i, k) - u[i] * hu[k] - hu[i] * u[k] + uhu * u[i] * u[k]);
            }
        }
        let (d, v) = sym_eigen(&h);
        let mut y = vec![0.0; n];
        for k in (0..d.len()).filter(|&k| d[k] > FLAT / size) {
            let v = v.col(k);
            let t = -dot(&v, &local.g) / d[k];
            y.iter_mut().zip(&v).for_each(|(y, v)| *y += t * v);
        }
        if norm(&y) <= 1e-8 * size {
            break;
        }
        on = stepped(&on, &local, &y)?;
    }
    Some(on)
}

/// The bound broken farthest of those not held, at the edge it is broken over.
fn broken(sk: &Sketch, held: &[Held]) -> Option<Held> {
    let tol = bound_tol(sk);
    sk.constraints.iter().enumerate()
        .filter(|(i, c)| c.bound.is_some() && !held.iter().any(|h| h.c == *i))
        .filter_map(|(i, c)| {
            let r = bound_reading(sk, c, tol)?;
            let (m, b) = (c.reading(sk)?, c.bound?);
            let lo = c.args[c.kind.dimension_slot()?].num();
            let hi = b.hi.is_some_and(|hi| m > hi);
            let off = if hi { m - b.hi.unwrap_or(m) } else { (m - lo).abs() };
            (!r.holds).then_some((Held { c: i, hi }, off))
        })
        .max_by(|a, b| a.1.total_cmp(&b.1)).map(|x| x.0)
}

/// Whether `there` keeps every bound, and every orientation where the drawing did.
fn keeps(there: &Sketch, held: &[Held], turned: bool) -> bool {
    broken(there, held).is_none() && (!turned || orientations_hold(there))
}

/// Whether `L` falls as the drawing leaves the edge of bound `held[k]` for its inside: it is not
/// what holds `L` up.
fn lets_go(sk: &Sketch, held: &[Held], k: usize, p: u32) -> bool {
    let by = 1e-5 * sk.extent().max(1.0);
    let mut inside = pressed(sk, held, Some((k, by)));
    System::new(&inside).solve(&mut inside, BACK).success
        && inside.params[p as usize].value < sk.params[p as usize].value - 1e-6 * by
}

/// The point farthest from where the lowering began.
fn farthest(sk: &Sketch, first: &[f64]) -> Option<u32> {
    let mut was = sk.clone();
    was.set_x(first);
    (0..sk.points.len()).map(|i| {
        let ((x, y), (a, b)) = (sk.point_xy(i), was.point_xy(i));
        (i as u32, (x - a).dhypot(y - b))
    }).max_by(|a, b| a.1.total_cmp(&b.1)).map(|x| x.0)
}

/// Which of the two a length come to nothing is: a least of exactly nothing, every other statement
/// met there, or a drawing that shrinks away.
fn nothing(sk: &Sketch, p: u32) -> Verdict {
    let met = past(sk, p, 0.0);
    let at = met.as_ref().unwrap_or(sk);
    let none = COLLAPSE_TOL * at.extent();
    let gone = (0..at.lines.len()).any(|l| at.line_length(l) <= none)
        || at.circles.iter().any(|c| at.params[c.radius as usize].value.abs() <= none);
    if met.is_some() && !gone && collapsed(at).is_empty() { Verdict::Nothing } else { Verdict::Vanishes }
}

/// The statement met where `sk` stands: its rows, one for each freedom of `taken` and one for each
/// bound it stands on.
#[allow(clippy::too_many_arguments)]
fn finish(sk: &Sketch, cid: u32, on: &mut Sketch, sys: &mut System, local: &Local,
          taken: &[&Vec<f64>], held: &[Held], rises: bool) -> Settled {
    let mut rows: Vec<Vec<f64>> = Vec::new();
    let z = sys.z0(on);
    let (adj, row_c) = sys.structure();
    let whole = sys.conditioned(&z);
    for h in held {
        let id = sk.constraints[h.c].id;
        for r in (0..adj.len()).filter(|&r| row_c[r] == id) {
            rows.push(local.cols.iter().map(|&c| whole.as_mat().at(r, c)).collect());
        }
    }
    rows.extend(taken.iter().map(|v| local.wn.mul_vec(v)));
    let held_by = held.iter().map(|h| sk.constraints[h.c].id).collect();
    stood(sk, cid, sys, &local.cols, rows, held_by, rises)
}

/// The statement met where `sk` stands, held by `rows` over the free columns `over`.
fn stood(sk: &Sketch, cid: u32, sys: &System, over: &[usize], mut rows: Vec<Vec<f64>>,
         held_by: Vec<u32>, rises: bool) -> Settled {
    // over the parameters themselves, each row of unit length in world lengths
    for r in &mut rows {
        let n = norm(r);
        for (x, &c) in r.iter_mut().zip(over) {
            *x *= sys.col_scale[c] / n;
        }
    }
    let read: Vec<usize> = (0..over.len())
        .filter(|&i| rows.iter().any(|r| r[i].abs() > 1e-12)).collect();
    let cols: Vec<u32> = read.iter().map(|&i| sys.free[over[i]] as u32).collect();
    let rows: Vec<Vec<f64>> =
        rows.iter().map(|r| read.iter().map(|&i| r[i]).collect()).collect();
    let x: Vec<f64> = cols.iter().map(|&p| sk.params[p as usize].value).collect();
    let rhs = rows.iter().map(|r: &Vec<f64>| dot(r, &x)).collect();
    let verdict = match (rows.is_empty(), rises) {
        (_, true) => Verdict::Degenerate,
        (true, _) => Verdict::Unmoved,
        _ => Verdict::Least,
    };
    Settled { cid, verdict, held_by, cols, rows, rhs, at: sk.get_x(), closed: false, kept: false }
}

/* -- a drawing's statements ---------------------------------------------------------------------- */

/// The drawing's `least` statements, by constraint.
pub fn stated(sk: &Sketch) -> Vec<u32> {
    sk.constraints.iter().filter(|c| c.kind == CKind::Least && !c.claim).map(|c| c.id).collect()
}

/// Whether the drawing states a least of a number that is not held.
pub(crate) fn lowers(sk: &Sketch) -> bool {
    stated(sk).into_iter().filter_map(|id| named(sk, id)).any(|(p, _)| !sk.params[p as usize].fixed)
}

/// **Every `least` of the drawing met, from where it stands**, its other rows met already: each
/// lowered with those before it held by their rows, and every one asked again once all are.  Where
/// one is not met the drawing is left as it was.  Whether all are met.
pub fn settle(sk: &mut Sketch) -> bool {
    let ids = stated(sk);
    let was = sk.get_x();
    sk.leasts.clear();
    for &id in &ids {
        let s = lower(sk, id);
        let met = s.verdict.met();
        sk.leasts.push(s);
        if !met {
            return refused(sk, id, &was);
        }
    }
    // two that move by one freedom: the later moved the earlier off its least
    if ids.len() > 1 {
        let size = sk.extent().max(1.0);
        for &id in &ids {
            let mut alone = sk.clone();
            alone.leasts.clear();
            let here = alone.get_x();
            let l = named(&alone, id).map(|n| alone.params[n.0 as usize].value);
            lower(&mut alone, id);
            let to = named(&alone, id).map(|n| alone.params[n.0 as usize].value);
            let off = l.zip(to).map_or(0.0, |(a, b)| (a - b).abs());
            // held along a curve it is least to within what a bound is held to
            let told = if sk.constraints.iter().any(|c| c.ranged.is_some()) { bound_tol(sk) }
                else { 1e-9 * size };
            if off > told && here != alone.get_x() {
                let other = ids.iter().copied().find(|&o| o != id).unwrap_or(id);
                let s = Settled::none(id, Verdict::Shared(other), sk);
                sk.leasts.retain(|s| s.cid != id);
                sk.leasts.push(s);
                return refused(sk, id, &was);
            }
        }
    }
    let x = sk.get_x();
    sk.leasts.iter_mut().for_each(|s| s.at = x.clone());
    true
}

/// **A drawing that is followed keeps the least of a whole motion**: one whose bounds are read along
/// a trace is the same at every station, so its rows stand there and it is not looked for again.
/// Every other is met afresh at each.
pub(crate) fn keep(sk: &mut Sketch) {
    let all = sk.leasts.iter().all(|s| s.closed && s.verdict.met());
    sk.leasts.iter_mut().for_each(|s| s.kept = all);
}

/// Whether the drawing's leasts are kept as they are (`keep`): none of what they read has moved.
pub(crate) fn kept(sk: &Sketch) -> bool {
    !sk.leasts.is_empty() && sk.leasts.iter().all(|s| {
        let still = |&p: &u32| (sk.params[p as usize].value - s.at[p as usize]).abs()
            <= 1e-7 * (1.0 + s.at[p as usize].abs());
        s.kept && s.cols.iter().all(still)
    })
}

/// **A number only bounds read starts where they hold** (`p distance(<= L) q`): no row gives it
/// one, so it is raised, or lowered, to the nearest at which each does.  Where they part, nothing
/// is moved and the bounds say what is broken.  Whether it moved.
pub fn raise(sk: &mut Sketch) -> bool {
    let mut moved = false;
    let of: Vec<u32> = stated(sk).into_iter().filter_map(|id| named(sk, id)).map(|n| n.0).collect();
    for p in of {
        let reads = |c: &&Constraint| c.free.is_some_and(|f| f.param == p) && !c.claim;
        if sk.params[p as usize].fixed
            || sk.constraints.iter().filter(reads).any(|c| c.states_rows()) {
            continue;
        }
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for c in sk.constraints.iter().filter(reads) {
            let (Some(f), Some(b), Some(m)) = (c.free, c.bound, c.reading(sk)) else { continue };
            let at = (m - f.c) / f.m;
            if (b.cmp == crate::vocab::Cmp::Le) == (f.m > 0.0) { lo = lo.max(at) } else { hi = hi.min(at) }
        }
        let v = sk.params[p as usize].value;
        if lo <= hi && !(lo..=hi).contains(&v) {
            sk.params[p as usize].value = v.clamp(lo, hi);
            moved = true;
        }
    }
    if moved {
        crate::expr::sync_free(sk);
    }
    moved
}

/// **A drag's frame ended**: the statements met again from where its rows left the drawing, or
/// the drawing as it stood at `was` where they are not.  Whether the rows are to be compiled again.
pub fn follow(sk: &mut Sketch, was: &[f64]) -> bool {
    if stated(sk).is_empty() {
        return false;
    }
    let rows = sk.leasts.clone();
    if !settle(sk) {
        sk.set_x(was);
        crate::expr::sync_free(sk);
        sk.leasts = rows;
    }
    true
}

/// The drawing put back where it stood, statement `id`'s verdict alone kept, with no row.
fn refused(sk: &mut Sketch, id: u32, was: &[f64]) -> bool {
    sk.set_x(was);
    crate::expr::sync_free(sk);
    sk.leasts.retain(|s| s.cid == id);
    sk.leasts.iter_mut().for_each(|s| s.at = was.to_vec());
    false
}

/// **What the drawing's `least` statements are where it stands**, read there and nothing moved:
/// what a diagnosis asks of a drawing no solve has just left.  One that is not met here holds
/// nothing.
/// Whether its rows were taken again, and a system compiled before is out of step.
pub fn read(sk: &mut Sketch) -> bool {
    let x = sk.get_x();
    let ids = stated(sk);
    if ids.iter().all(|&id| settled(sk, id).is_some_and(|s| s.at == x))
        || sk.leasts.iter().any(|s| s.at == x && !s.verdict.met()) {
        return false;
    }
    let mut there = sk.clone();
    let met = settle(&mut there);
    let off = there.get_x().iter().zip(&x).fold(0.0f64, |m, (a, b)| m.max((a - b).abs()));
    if met && off > 1e-6 * sk.extent().max(1.0) {
        sk.leasts.clear();
        return true;
    }
    sk.leasts = there.leasts;
    true
}
