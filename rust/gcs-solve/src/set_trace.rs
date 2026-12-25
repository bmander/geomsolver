//! **A set traced from a point on it** (§6.21, #106): the parameterisation a set written as a
//! predicate does not state, found from the predicate.
//!
//! `q in S` holds `q` to the statements of `S`'s body.  With everything else where it stands, the
//! places those statements allow `q` are the set, read where `q` is drawn: in its plane, or in
//! space.  Where they leave it one way to move the set is a curve there, and it is followed from
//! `q` along the null space of the statements' Jacobian.  **Nothing recognises a shape**: an
//! ellipse, the section of a sphere and a curve no one has named are one march.
//!
//! **The contract** (#106):
//!
//! - *Which piece*: the one `q` stands on, whole.  A set may have others, which nothing on this one
//!   leads to; `elsewhere` looks for them and a report says where one is, and a point put there
//!   draws it.
//! - *Where the parameter starts, and which way it runs*: at `q`, as length along the curve; and the
//!   way that keeps the body's statements oriented — in a plane, what a single statement measures
//!   falls to its left, so a disc's edge runs counter-clockwise; in space, along the cross product of
//!   two statements' gradients in the order written; and with geometry the body makes, by the same
//!   determinant over all of it.  Neither is chosen by a comparison, so neither
//!   jumps: both move as smoothly as `q` and the set do, however a dimension changes.
//! - *Closed or open*: closed where the march comes back to `q`, met there exactly.  Open otherwise,
//!   each end where a bound of the body stops it (a turn, `>=`), or where it runs on past the
//!   drawing's reach and is cut (`Stop`).
//! - *A crossing* (`Why::Crossing`): where the statements leave more than one way on — two branches
//!   cross, or the curve comes to a point, or a surface only touches the view it is drawn in —
//!   nothing says which is the set's, so none is guessed: it is refused, with the place.
//! - *Held*: every place kept satisfies the body's own statements (`HELD`) and its bounds.  The
//!   march proposes; the predicate is the set.
//! - *What the body makes* goes with the point: points and circles of its own, places on curves, and
//!   the directions along a set a foot on it is square to (`Spread`).
//! - A **surface** is no curve (`Why::Surface`), and is meshed from the point (`sheet`).

mod sheet;

pub use sheet::{beyond, meshed, sheets, Sheet};

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::constraints::{Arg, CKind, Constraint};
use crate::kernels::KernelKey;
use crate::linalg::{lu_det_sign, lu_factor, lu_solve, min_norm_solve, norm, svd, Mat};
use crate::model::{orientation_xy, EntKind, EntRef, Origin, SetUse, Sketch};
use crate::space::{add, distance, dot as dot3, scale, sub};
use crate::vocab::Cmp;

type P3 = [f64; 3];

/// How far a place kept may be from satisfying a statement, as a fraction of the drawing's size.
pub const HELD: f64 = 1e-9;

/// The most the curve may turn between two places, in radians, and how far a prediction may be
/// moved by its correction, as a fraction of the step.
const TURN: f64 = 0.1;

/// The first step, the longest, and the shortest, as fractions of the drawing's size.
const FIRST_STEP: f64 = 1.0 / 64.0;
const COARSEST: f64 = 1.0 / 24.0;
const FINEST: f64 = 1e-7;

/// How far from the point the march goes looking for its way back, in the drawing's sizes: a closed
/// curve within that is drawn whole.  An open one is drawn to `REACH`.
const FAR: f64 = 4.0;
const REACH: f64 = 1.0;

/// Below this a singular value of the statements' scaled Jacobian says they no longer hold the
/// point to a curve; and how much of the largest seen a dip must fall under to be looked into.
const SINGULAR: f64 = 1e-5;
const DIP: f64 = 0.25;

/// The most places one side of a march keeps.
const MOST: usize = 20_000;

/// Why a set is not drawn from a point on it.
#[derive(Clone, Debug, PartialEq)]
pub enum Why {
    /// It is a surface there, or more.
    Surface,
    /// Its statements allow the point nowhere beside where it stands.
    Alone,
    /// They leave the way on open at this place: more than one goes on, or the curve comes to a
    /// point, or the set only touches the plane the point is drawn in there.
    Crossing(P3),
    /// What the body says is not read apart from the drawing, in words.
    Unread(String),
    /// The drawing does not hold the point on it.
    Broken,
}

/// What an open curve's end is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Where a bound of the body stops it.
    Bound,
    /// It runs on, past the drawing's reach.
    Past,
}

/// Whether the curve comes back to its start, or how it ends: behind the start, and on from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ends {
    Closed,
    Open { back: Stop, on: Stop },
}

/// The piece of a set a point stands on, as a polyline in space.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    /// Its places in the order it runs; a closed one's last is its first.
    pub pts: Vec<P3>,
    /// The length along it at each, from the point it was traced from: none before a closed one's
    /// start, negative behind an open one's.
    pub at: Vec<f64>,
    pub ends: Ends,
    /// As far as it was followed: past `pts` where a side runs on and is cut.
    followed: Vec<P3>,
    /// The unknowns at each place of `followed`.
    states: Vec<Vec<f64>>,
}

impl Piece {
    pub fn length(&self) -> f64 {
        self.at.last().unwrap_or(&0.0) - self.at.first().unwrap_or(&0.0)
    }

    /// How far `p` stands from the polyline, and how far the curve itself may be from it there.
    fn near(&self, p: P3) -> (f64, f64) {
        self.followed.windows(2).map(|w| {
            let d = sub(w[1], w[0]);
            let l2 = dot3(d, d);
            let s = if l2 > 0.0 { (dot3(sub(p, w[0]), d) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (distance(p, add(w[0], scale(d, s))), l2.sqrt() * TURN / 4.0)
        }).fold((f64::INFINITY, 0.0), |a, b| if b.0 < a.0 { b } else { a })
    }

    /// Whether `p` is on it, to what the polyline says of it.
    pub fn passes(&self, p: P3) -> bool {
        let (d, sag) = self.near(p);
        d <= sag
    }
}

/// A number of the drawing as the unknowns give it: `at + Σ by · z[k]`.
#[derive(Clone, Debug, Default)]
struct Moves {
    at: f64,
    by: Vec<(usize, f64)>,
}

impl Moves {
    fn value(&self, z: &[f64]) -> f64 {
        self.by.iter().fold(self.at, |v, &(k, c)| v + c * z[k])
    }
}

/// One statement: its values as the drawing stands, the columns the unknowns move, and what a
/// residual of it is multiplied by to be a length.
struct Row<'s> {
    c: &'s Constraint,
    v: Vec<f64>,
    cols: Vec<(usize, Moves)>,
    unit: f64,
    /// The spline it holds a point on, whose columns are those of the span its place is in, and the
    /// number that place is.
    spline: Option<(usize, u32)>,
}

/// A condition on where the point may be: the way three points turn, or a statement's bound.
enum Limit<'s> {
    /// The other two in the plane `basis`, and the sign the point's height over them has.
    Turn { basis: crate::plane::Basis, a: (f64, f64), b: (f64, f64), sign: f64 },
    Bound { c: &'s Constraint },
    /// The unknown that is a place on a drawn curve, between the curve's ends.
    Place { k: usize, lo: f64, hi: f64 },
}

/// Two directions along a set at a point of the body (`Toward::Chart`), as the unknowns' columns:
/// the point's three, and everything the direction moves.  Any two that span the set's tangent
/// plane say the same, so a place holds the pair to what it already is made square and of unit
/// length (`Local::squared`): no axis of the world gauges them, and none is ever square to them.
struct Spread {
    point: [[usize; 3]; 2],
    /// The derivative each of the first direction's rows states, and every column it moves by.
    along: usize,
    moved: [Vec<usize>; 2],
}

/// A use of a set as a system of its own.  The unknowns, each a length, are the point's own numbers
/// — two where it is drawn in a plane, three in space — then what the solve moves of anything the
/// body makes, the places on curves its statements find, and the directions along a set they read;
/// everything else is held where it stands.
struct Local<'s> {
    sk: &'s Sketch,
    rows: Vec<Row<'s>>,
    limits: Vec<Limit<'s>>,
    /// The number each unknown is — none where the point is read in a plane it is not drawn in, whose
    /// two are no number of the drawing's — and the length one unit of it is worth.
    unknowns: Vec<(Option<u32>, f64)>,
    /// How many of them are the point's and what the body makes: what says two places are one.
    firm: usize,
    /// How many come before the ways things move along a set, which no document keeps.
    placed: usize,
    spreads: Vec<Spread>,
    /// Every number of the drawing the unknowns move.
    moves: BTreeMap<u32, Moves>,
    /// Where the point stands in space: `o + Σ z[k] · axes[k]`.
    o: P3,
    axes: Vec<P3>,
    /// Where the drawing stands it.
    from: P3,
    /// The drawing copied to be read with the point elsewhere, where a bound is, or a row whose
    /// constants follow what moves (`Constraint::consts_follow`).
    moved: Option<RefCell<Sketch>>,
    size: f64,
}

/// The curve at a place: its direction, a unit of length in space a unit of it, and how far the
/// statements are from letting go of it.
#[derive(Clone)]
struct Heading {
    t: Vec<f64>,
    hold: f64,
}

/// Where point `q`'s own numbers put it in space: an origin and an axis for each.
fn frame_of(sk: &Sketch, q: usize) -> Result<(P3, Vec<P3>), Why> {
    if sk.twin_group(q).len() > 1 {
        return Err(Why::Unread("a point of it is drawn in more than one plane".into()));
    }
    // a frame's point: along its u, up and out, the frame held where it stands
    if let Some(f) = sk.points[q].chart {
        let b = sk.basis(f as usize);
        return Ok((b.o, vec![b.u, b.v, b.normal()]));
    }
    if sk.points[q].z.is_some() {
        return Ok(([0.0; 3], vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]));
    }
    let b = sk.plane_of(q).map_or_else(crate::plane::Basis::page, |p| sk.basis(p));
    Ok((b.o, vec![b.u, b.v]))
}

impl<'s> Local<'s> {
    fn new(sk: &'s Sketch, u: &SetUse) -> Result<Local<'s>, Why> {
        Local::read_in(sk, u, None)
    }

    /// The same, a point standing in space held to the plane `plane` where one is given.
    fn read_in(sk: &'s Sketch, u: &SetUse, plane: Option<usize>) -> Result<Local<'s>, Why> {
        if let Some(m) = &u.unread {
            return Err(Why::Unread(m.clone()));
        }
        let q = EntRef::point(u.point as usize);
        let stated = u.stated(sk).ok_or(Why::Broken)?;
        let (mut o, mut axes) = frame_of(sk, q.i())?;
        let mut unknowns: Vec<(Option<u32>, f64)> = Vec::new();
        let mut moves: BTreeMap<u32, Moves> = BTreeMap::new();
        if let Some(f) = plane {
            let b = sk.basis(f);
            for (k, p) in sk.own_params(q).into_iter().enumerate() {
                moves.insert(p, Moves { at: b.o[k], by: vec![(0, b.u[k]), (1, b.v[k])] });
            }
            unknowns.extend([(None, 1.0); 2]);
            (o, axes) = (b.o, vec![b.u, b.v]);
        }
        for &e in std::iter::once(&q).filter(|_| plane.is_none()).chain(&u.made) {
            let first = unknowns.len();
            let own = sk.own_params(e);
            // the point goes where the set does, held in the drawing or not
            let held = |p: u32| e != q && sk.params[p as usize].fixed;
            for &p in &own {
                if !held(p) {
                    let unit = if e == q { 1.0 } else { sk.params[p as usize].scale };
                    moves.insert(p, Moves { at: 0.0, by: vec![(unknowns.len(), 1.0 / unit)] });
                    unknowns.push((Some(p), unit));
                }
            }
            // and where a point drawn in a plane stands in space, which a relation in space reads
            let lift = if e.kind == EntKind::Point { sk.lift_of(e.i()) } else { None };
            let Some(x) = lift.map(|k| sk.lifts[k].x).filter(|_| unknowns.len() > first) else {
                continue;
            };
            let (at, by) = frame_of(sk, e.i())?;
            for k in 0..3 {
                let mut m = Moves { at: at[k], by: Vec::new() };
                for (&p, a) in own.iter().zip(&by) {
                    match moves.get(&p) {
                        Some(of) => m.by.extend(of.by.iter().map(|&(j, c)| (j, c * a[k]))),
                        None => m.at += sk.params[p as usize].value * a[k],
                    }
                }
                moves.insert(x[k], m);
            }
        }
        let firm = unknowns.len();
        let size = reach(sk);
        let mut rows = Vec::new();
        let mut limits = Vec::new();
        for c in &stated {
            for p in c.aux_params() {
                if moves.contains_key(&p) || sk.params[p as usize].fixed {
                    continue;
                }
                let (lo, hi) = place_of(sk, c, p)?;
                let unit = sk.params[p as usize].scale;
                if lo.is_finite() {
                    limits.push(Limit::Place { k: unknowns.len(), lo: lo * unit, hi: hi * unit });
                }
                moves.insert(p, Moves { at: 0.0, by: vec![(unknowns.len(), 1.0 / unit)] });
                unknowns.push((Some(p), unit));
            }
        }
        let mut duals: Vec<usize> = stated.iter().filter_map(|c| c.along).collect();
        duals.sort_unstable();
        duals.dedup();
        let placed = unknowns.len();
        let mut spreads: Vec<Spread> = Vec::new();
        for &d in &duals {
            let dual = &sk.duals[d];
            let chart = matches!(dual.toward, crate::model::Toward::Chart { .. });
            let point = sk.lifted_cols(dual.point).filter(|_| chart);
            let first = unknowns.len();
            for (&p, &t) in &dual.tangent {
                // one gauged by the drawing is free here; one no row reads is not there
                let gauged = point.is_some_and(|x| x.contains(&p));
                if sk.params[t as usize].fixed && !gauged {
                    continue;
                }
                let unit = size * sk.params[p as usize].scale;
                moves.insert(t, Moves { at: 0.0, by: vec![(unknowns.len(), 1.0 / unit)] });
                unknowns.push((Some(t), unit));
            }
            let Some(x) = point else { continue };
            let col = |p: u32| {
                let t = dual.tangent.get(&p)?;
                (first..unknowns.len()).find(|&k| unknowns[k].0 == Some(*t))
            };
            let (Some(a), Some(b), Some(c)) = (col(x[0]), col(x[1]), col(x[2])) else {
                return Err(Why::Unread("it reads which way another set runs in part".into()));
            };
            let (point, moved) = ([a, b, c], (first..unknowns.len()).collect());
            let k = |d: usize| match sk.duals[d].toward {
                crate::model::Toward::Chart { k, .. } => k,
                _ => u8::MAX,
            };
            match spreads.last_mut().filter(|s| {
                k(s.along) == 0 && k(d) == 1 && s.point[1] == s.point[0]
                    && sk.duals[s.along].point == dual.point
            }) {
                Some(s) => (s.point[1], s.moved[1]) = (point, moved),
                None => {
                    let moved = [moved, Vec::new()];
                    spreads.push(Spread { point: [point; 2], along: d, moved });
                }
            }
        }
        if spreads.iter().any(|s| s.moved[1].is_empty()) {
            return Err(Why::Unread("it reads one direction along another set and not both".into()));
        }
        // what the body makes stands where its own rows put it, and moves as they do
        let intrinsic = sk.constraints.iter().filter(|c| match (c.along, c.origin) {
            (Some(d), _) => c.is_intrinsic() && duals.binary_search(&d).is_ok(),
            (None, Origin::Intrinsic(of)) => u.owns(of),
            _ => false,
        });
        let stated: Vec<&Constraint> = stated.into_iter().chain(intrinsic).collect();
        for c in &stated {
            if c.bound.is_some() {
                limits.push(Limit::Bound { c });
                continue;
            }
            if !matches!(c.kernel_key(sk), KernelKey::Static(_) | KernelKey::Dual(_)
                | KernelKey::Family { .. } | KernelKey::Envelope { .. } | KernelKey::Meshing { .. })
            {
                return Err(Why::Unread("it reads a surface or a motion the drawing solves \
                                        for".into()));
            }
            let cols = c.params(sk).iter().enumerate()
                .filter_map(|(i, p)| Some((i, moves.get(p)?.clone()))).collect();
            // a derivative's is one power of length less
            let degree = c.kernel_in(sk).degree as i32 - c.along.is_some() as i32;
            let unit = crate::fmath::powi(size, 1 - degree);
            let spline = c.curve_contact().filter(|_| c.along.is_none());
            rows.push(Row { c, v: c.local_values(sk), cols, unit, spline });
        }
        for &(t, ccw) in &u.turns {
            if t.iter().any(|&p| u.made.contains(&EntRef::point(p as usize))) {
                return Err(Why::Unread("it says which way a point its body makes turns".into()));
            }
            limits.push(turn(sk, q.i(), t, ccw)?);
        }
        let follows = |c: &&Constraint| c.bound.is_some() || c.consts_follow();
        let moved = stated.iter().any(follows)
            .then(|| RefCell::new(sk.clone_with(Default::default())));
        let from = sk.world_point(q.i());
        Ok(Local {
            sk, rows, limits, unknowns, firm, placed, spreads, moves, o, axes, from, moved, size,
        })
    }

    fn n(&self) -> usize {
        self.unknowns.len()
    }

    /// Where the drawing stands.
    fn home(&self) -> Vec<f64> {
        let z = self.unknowns.iter().enumerate().map(|(k, &(p, unit))| match p {
            Some(p) => self.sk.params[p as usize].value * unit,
            None => dot3(sub(self.from, self.o), self.axes[k]),
        });
        let mut z = self.squared(z.collect());
        // a drawing copied or read has the places and not the ways things move there: solved for
        if self.placed < self.n() {
            z = self.settled(&z, self.placed).unwrap_or(z);
        }
        // each pair of directions the one way round that the statements they differentiate give,
        // whichever way the drawing gauged them: what the curve's own way is read against
        let (_, j) = self.read(&z);
        for s in &self.spreads {
            let cols = &s.moved[0];
            let mut at = 0;
            let mut m: Vec<f64> = Vec::new();
            for row in &self.rows {
                let n = row.c.kernel_in(self.sk).n_res;
                if row.c.along == Some(s.along) {
                    m.extend((at..at + n).flat_map(|i| cols.iter().map(move |&k| (i, k)))
                        .map(|(i, k)| j.row(i)[k]));
                }
                at += n;
            }
            let rows = independent(&Mat::from_vec(m.len() / cols.len(), cols.len(), m), cols.len() - 2);
            let on = |k: usize| -> Vec<f64> {
                let at = |c: &usize| s.point[0].iter().position(|p| p == c);
                cols.iter().map(|c| at(c).map_or(0.0, |e| z[s.point[k][e]])).collect()
            };
            let mut a: Vec<f64> = rows.concat();
            a.extend([on(0), on(1)].concat());
            if turned(cols.len(), a) {
                s.moved[1].iter().for_each(|&k| z[k] = -z[k]);
            }
        }
        z
    }

    /// `z` with each pair of directions made square and of unit length, which they span alike.
    fn squared(&self, mut z: Vec<f64>) -> Vec<f64> {
        for s in &self.spreads {
            let len = |z: &[f64], k: usize| norm(&s.point[k].map(|c| z[c]));
            let to = |z: &mut [f64], k: usize, by: f64| s.moved[k].iter().for_each(|&c| z[c] *= by);
            let by = self.size / len(&z, 0);
            to(&mut z, 0, by);
            let over = (0..3).map(|e| z[s.point[0][e]] * z[s.point[1][e]]).sum::<f64>()
                / (self.size * self.size);
            for (&a, &b) in s.moved[0].iter().zip(&s.moved[1]) {
                z[b] -= over * z[a];
            }
            let by = self.size / len(&z, 1);
            to(&mut z, 1, by);
        }
        z
    }

    fn world(&self, z: &[f64]) -> P3 {
        self.axes.iter().zip(z).fold(self.o, |w, (a, &x)| add(w, scale(*a, x)))
    }

    /// The part of a direction of the unknowns that moves the point.
    fn carried<'t>(&self, t: &'t [f64]) -> &'t [f64] {
        &t[..self.axes.len()]
    }

    /// The copied drawing with every number the unknowns move at `z`.
    fn placed_at(&self, z: &[f64]) -> Option<std::cell::RefMut<'_, Sketch>> {
        let mut sk = self.moved.as_ref()?.borrow_mut();
        for (&p, m) in &self.moves {
            sk.params[p as usize].value = m.value(z);
        }
        Some(sk)
    }

    /// The statements at `z`: how far each is from holding, as a length, and what moves it.
    fn read(&self, z: &[f64]) -> (Vec<f64>, Mat) {
        let n = self.n();
        let there = self.rows.iter().any(|r| r.c.consts_follow()).then(|| self.placed_at(z)).flatten();
        let (mut r, mut j) = (Vec::new(), Vec::new());
        for row in &self.rows {
            let elsewhere;
            let (mut v, cols, consts) = match row.spline {
                None => {
                    // two directions across a line turn with it: as it stands here
                    let at = there.as_deref().filter(|_| row.c.consts_follow()).unwrap_or(self.sk);
                    (row.v.clone(), &row.cols, row.c.consts(at))
                }
                // the span its place is in now
                Some((s, t)) => {
                    let t = self.number(t, z);
                    let span = Some(crate::curve::span_of(self.sk, s, t));
                    let ps = row.c.params_on(self.sk, span);
                    elsewhere = ps.iter().enumerate()
                        .filter_map(|(i, p)| Some((i, self.moves.get(p)?.clone())))
                        .collect::<Vec<_>>();
                    let v = ps.iter().map(|&p| self.sk.params[p as usize].value).collect();
                    (v, &elsewhere, row.c.consts_on(self.sk, span))
                }
            };
            for (i, m) in cols {
                v[*i] = m.value(z);
            }
            let (res, jac) = crate::kernels::eval_with(&row.c.kernel_in(self.sk), &v, &consts);
            r.extend(res.iter().map(|x| x * row.unit));
            for line in jac.chunks(v.len()) {
                let mut out = vec![0.0; n];
                for (i, m) in cols {
                    for &(k, c) in &m.by {
                        out[k] += line[*i] * row.unit * c;
                    }
                }
                j.extend(out);
            }
        }
        // each pair of directions held as it is, square and of unit length
        for s in &self.spreads {
            let is = s.point.map(|x| x.map(|c| z[c] / self.size));
            for (k, x) in s.point.iter().enumerate() {
                for (i, g) in is.iter().enumerate() {
                    r.push(self.size * (dot3(is[k], *g) - f64::from(i == k)));
                    let mut out = vec![0.0; n];
                    x.iter().zip(g).for_each(|(&c, g)| out[c] = *g);
                    j.extend(out);
                }
            }
        }
        (r, Mat::from_vec(j.len() / n, n, j))
    }

    /// The drawing's number `p` with the unknowns at `z`.
    fn number(&self, p: u32, z: &[f64]) -> f64 {
        self.moves.get(&p).map_or(self.sk.params[p as usize].value, |m| m.value(z))
    }

    /// Whether every statement holds at `z`.
    fn holds(&self, z: &[f64]) -> bool {
        self.read(z).0.iter().all(|x| x.abs() <= HELD * self.size)
    }

    /// The nearest place on the set to `z`, by Newton's least steps, and held to its statements.
    fn onto(&self, z: &[f64]) -> Option<Vec<f64>> {
        self.settled(z, 0).filter(|z| self.holds(z))
    }

    /// Newton's least steps from `z`, the first `still` unknowns held where they are, whether the
    /// statements hold at the last or not.
    fn settled(&self, z: &[f64], still: usize) -> Option<Vec<f64>> {
        let mut z = self.squared(z.to_vec());
        for _ in 0..16 {
            let (r, mut j) = self.read(&z);
            for row in j.data.chunks_mut(self.n()) {
                row[..still].fill(0.0);
            }
            if !r.iter().chain(&j.data).all(|x| x.is_finite()) {
                return None;
            }
            // a gradient that is nothing but rounding says nothing of where to go
            let steep = norm(&j.data);
            if steep <= 1e-9 {
                break;
            }
            let (dz, _) = min_norm_solve(&j, &r, 1e-9 / steep.min(1.0));
            for (x, d) in z.iter_mut().zip(&dz) {
                *x -= d;
            }
            z = self.squared(z);
            if norm(&dz) <= 1e-13 * self.size.max(norm(&z)) {
                break;
            }
        }
        z.iter().all(|x| x.is_finite()).then_some(z)
    }

    /// The way the curve runs at `z`, going on as `toward` does.
    fn heading(&self, z: &[f64], toward: &[f64]) -> Option<Heading> {
        let n = self.n();
        let (_, j) = self.read(z);
        let s = svd(&j, false);
        let t = s.vt.row(n - 1);
        let along = norm(self.carried(t));
        // only what the body makes moves: the point stands still as it runs
        if !s.converged || along <= SINGULAR {
            return None;
        }
        // by the point's own way, which is one whatever pair of directions a place holds
        let way = crate::linalg::dot(self.carried(t), self.carried(toward));
        let sign = if way < 0.0 { -1.0 } else { 1.0 };
        let hold = s.s.get(n - 2).copied().unwrap_or(0.0);
        Some(Heading { t: t.iter().map(|x| x * sign / along).collect(), hold })
    }

    /// How far inside every bound of the body `z` is, as a length or a number; none, endlessly.
    fn within(&self, z: &[f64]) -> f64 {
        let w = self.world(z);
        self.limits.iter().map(|l| match l {
            Limit::Turn { basis, a, b, sign } => {
                let (x, y) = basis.view_coords(w);
                let base = (b.0 - a.0).dhypot(b.1 - a.1);
                sign * orientation_xy(a.0, a.1, b.0, b.1, x, y) / base
            }
            Limit::Bound { c } => self.margin(c, z),
            Limit::Place { k, lo, hi } => (z[*k] - lo).min(hi - z[*k]),
        }).fold(f64::INFINITY, f64::min)
    }

    /// How far inside its bound a statement reads with the point at `z`.
    fn margin(&self, c: &Constraint, z: &[f64]) -> f64 {
        let (Some(b), Some(at)) = (c.bound, c.kind.dimension_slot()) else { return f64::NAN };
        let Some(sk) = self.placed_at(z) else { return f64::NAN };
        let Some(r) = c.reading(&sk) else { return f64::NAN };
        let lo = c.args[at].num();
        match b.cmp {
            Cmp::Ge => r - lo,
            Cmp::Le => lo - r,
            Cmp::In => (r - lo).min(b.hi.unwrap_or(f64::INFINITY) - r),
        }
    }

    /// Whether every bound of the body holds at `z`, a place on one's edge held as well as the rest.
    fn inside(&self, z: &[f64]) -> bool {
        self.within(z) >= -HELD * self.size
    }

    /// The last place from `a` toward `b` that `inside` allows, on the set.
    fn last(&self, a: &[f64], b: &[f64], inside: &dyn Fn(&[f64]) -> bool) -> Vec<f64> {
        let (mut lo, mut hi, mut at) = (0.0, 1.0, a.to_vec());
        for _ in 0..48 {
            let m = 0.5 * (lo + hi);
            match self.onto(&between(a, b, m)) {
                Some(z) if inside(&z) => (lo, at) = (m, z),
                _ => hi = m,
            }
        }
        at
    }

    /// Where between `a` and `b` the statements hold the point least, and how much.
    fn weakest(&self, a: &[f64], b: &[f64]) -> (f64, Vec<f64>) {
        let hold = |s: f64| {
            let z = between(a, b, s);
            let z = self.onto(&z).unwrap_or(z);
            let (_, j) = self.read(&z);
            (svd(&j, false).s.get(self.n() - 2).copied().unwrap_or(0.0), z)
        };
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..80 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if hold(m1).0 <= hold(m2).0 { hi = m2 } else { lo = m1 }
        }
        hold(0.5 * (lo + hi))
    }
}

fn between(a: &[f64], b: &[f64], s: f64) -> Vec<f64> {
    a.iter().zip(b).map(|(x, y)| x + s * (y - x)).collect()
}

/// Where the place `p` on a curve that `c` finds may be: between the curve's ends, or anywhere where
/// it has none.
fn place_of(sk: &Sketch, c: &Constraint, p: u32) -> Result<(f64, f64), Why> {
    // the roll an envelope or a meshing is met at, and its places, end nowhere of their own: what
    // `over` states holds no contact (§6.15.3), a bound of the body does
    if matches!(c.kind, CKind::PointOnEnvelope | CKind::PointOnMeshing) {
        return match sk.tied_to(p).0 == p {
            true => Ok((f64::NEG_INFINITY, f64::INFINITY)),
            false => Err(Why::Unread("its place on an envelope is a number of the drawing's".into())),
        };
    }
    let on = c.curve_contact().map(|(s, t)| (EntRef::spline(s), t)).or_else(|| c.family_contact());
    let Some((e, _)) = on.filter(|&(_, t)| t == p) else {
        return Err(Why::Unread("it finds a place on what is no curve, envelope or meshing".into()));
    };
    if sk.tied_to(p).0 != p {
        return Err(Why::Unread("its place on a curve is a number of the drawing's".into()));
    }
    Ok(match e.kind {
        EntKind::Spline => crate::curve::domain(sk, e.i()),
        _ if sk.curve_closed(e.i()) => (f64::NEG_INFINITY, f64::INFINITY),
        _ => {
            let (a, b) = sk.curve_domain(e.i());
            (a.min(b), a.max(b))
        }
    })
}

/// A turn of three points as a limit on where the third of them, the traced point, may be: read in
/// the plane it is drawn in, or, standing in space, in the one the other two are.
fn turn<'s>(sk: &Sketch, q: usize, t: [u32; 3], ccw: bool) -> Result<Limit<'s>, Why> {
    let unread = || Why::Unread("the points it says turn are not drawn in one plane".into());
    let k = t.iter().position(|&p| p as usize == q).ok_or_else(unread)?;
    // turned round until the point is last, which keeps the way they turn
    let (a, b) = (t[(k + 1) % 3] as usize, t[(k + 2) % 3] as usize);
    let flat = sk.points[q].z.is_none();
    let plane = sk.plane_of(if flat { q } else { a });
    let there = |p: usize| match plane {
        Some(f) => sk.twin_in(p, f),
        None => (sk.points[p].z.is_none() && sk.points[p].plane.is_none()).then_some(p),
    };
    let (a, b) = (there(a).ok_or_else(unread)?, there(b).ok_or_else(unread)?);
    let basis = match plane {
        Some(p) => sk.basis(p),
        None if flat => crate::plane::Basis::page(),
        None => return Err(unread()),
    };
    let (a, b) = (sk.point_xy(a), sk.point_xy(b));
    if a == b {
        return Err(Why::Broken);
    }
    Ok(Limit::Turn { basis, a, b, sign: if ccw { 1.0 } else { -1.0 } })
}

/// How a march one way ended.
enum End {
    Closed,
    Stopped(Stop),
}

/// The piece of the set the use `u` puts its point on.
fn trace(sk: &Sketch, u: &SetUse) -> Result<Piece, Why> {
    let l = Local::new(sk, u)?;
    let home = l.home();
    follow(&l, home)
}

/// The piece of the set `l` reads that `home` is on.
fn follow(l: &Local, home: Vec<f64>) -> Result<Piece, Why> {
    let n = l.n();
    // a set of bounds alone is a region: no curve
    if l.rows.is_empty() {
        return Err(Why::Surface);
    }
    let z0 = l.onto(&home).ok_or(Why::Broken)?;
    let slack = HELD.sqrt() * l.size;
    if distance(l.world(&z0), l.world(&home)) > slack || !(l.within(&z0) >= -slack) {
        return Err(Why::Broken);
    }
    let (_, j) = l.read(&z0);
    let s = svd(&j, false);
    let rank = s.s.iter().filter(|&&x| x > SINGULAR).count();
    if rank == n {
        return Err(Why::Alone);
    }
    if rank + 1 < n {
        // what its body makes may be free to move with the point still
        let still = svd(&Mat::from_vec(n - rank, l.axes.len(), (rank..n)
            .flat_map(|k| l.carried(s.vt.row(k)).to_vec()).collect()), false);
        let ways = still.s.iter().filter(|&&x| x > SINGULAR).count();
        return Err(match ways {
            0 => Why::Alone,
            ways if ways < n - rank => Why::Unread("what its body makes is not held by the point: \
                                                  it leaves more free than the point's own way \
                                                  along it".into()),
            _ => freed(l, &z0, &s.vt, rank),
        });
    }
    let first = oriented(&j, s.vt.row(n - 1).to_vec());
    let Some(h) = l.heading(&z0, &first) else { return Err(Why::Crossing(l.world(&z0))) };
    let (on, end) = march(l, &z0, &h)?;
    let lengths = |zs: &[Vec<f64>]| -> Vec<P3> { zs.iter().map(|z| l.world(z)).collect() };
    let stop_on = match end {
        End::Closed => {
            let pts = lengths(&on);
            let at = along(&pts);
            return Ok(Piece { followed: pts.clone(), pts, at, ends: Ends::Closed, states: on });
        }
        End::Stopped(s) => s,
    };
    let back = Heading { t: h.t.iter().map(|x| -x).collect(), hold: h.hold };
    let (behind, end) = march(l, &z0, &back)?;
    let stop_back = match end {
        End::Stopped(s) => s,
        // it closed one way and not the other: the way it goes on is not one
        End::Closed => return Err(Why::Crossing(l.world(&z0))),
    };
    let states: Vec<Vec<f64>> = behind.iter().rev().chain(on.iter().skip(1)).cloned().collect();
    let followed = lengths(&states);
    let on = cut(l, on, stop_on);
    let mut behind = cut(l, behind, stop_back);
    let start = behind.len() - 1;
    behind.reverse();
    behind.extend(on.into_iter().skip(1));
    let pts = lengths(&behind);
    let mut at = along(&pts);
    let zero = at[start];
    at.iter_mut().for_each(|x| *x -= zero);
    Ok(Piece { pts, at, ends: Ends::Open { back: stop_back, on: stop_on }, followed, states })
}

/// The null direction `t` of `j`, signed so the statements and it are right-handed: the determinant
/// of the first independent of them, in the order written, over `t` is positive.
fn oriented(j: &Mat, t: Vec<f64>) -> Vec<f64> {
    let mut a: Vec<f64> = independent(j, j.cols - 1).concat();
    a.extend(&t);
    if turned(j.cols, a) { t.iter().map(|x| -x).collect() } else { t }
}

/// Whether the `n` rows `a` are left-handed: their determinant is negative.
fn turned(n: usize, mut a: Vec<f64>) -> bool {
    let mut piv = Vec::new();
    a.len() == n * n && lu_factor(n, &mut a, &mut piv) && lu_det_sign(n, &a, &piv) < 0
}

/// The first `most` rows of `j` that say something the ones before them do not.
fn independent(j: &Mat, most: usize) -> Vec<Vec<f64>> {
    let mut picked: Vec<Vec<f64>> = Vec::new();
    let mut spanned: Vec<Vec<f64>> = Vec::new();
    for i in 0..j.rows {
        if picked.len() == most {
            break;
        }
        let mut left = j.row(i).to_vec();
        for s in &spanned {
            let d = crate::linalg::dot(&left, s);
            left.iter_mut().zip(s).for_each(|(x, y)| *x -= d * y);
        }
        let len = norm(&left);
        if len > SINGULAR {
            spanned.push(left.iter().map(|x| x / len).collect());
            picked.push(j.row(i).to_vec());
        }
    }
    picked
}

/// What the set is at `z`, where its statements leave the point more than one way to move: a surface
/// where it goes on every way they leave, two branches or more where only some of them lead
/// anywhere, and the place alone where none does.
fn freed(l: &Local, z: &[f64], vt: &Mat, rank: usize) -> Why {
    let step = 1e-2 * l.size;
    let free: Vec<&[f64]> = (rank..l.n()).map(|k| vt.row(k)).collect();
    let (mut all, mut any) = (true, false);
    for (i, a) in free.iter().enumerate() {
        for b in free.iter().skip(i + 1) {
            for k in 0..16 {
                let (s, c) = (std::f64::consts::TAU * k as f64 / 16.0).dsin_cos();
                let to: Vec<f64> =
                    (0..z.len()).map(|e| z[e] + step * (c * a[e] + s * b[e])).collect();
                let gap = |x: &[f64], y: &[f64]| distance(l.world(x), l.world(y));
                let at = l.onto(&to);
                all &= at.as_ref().is_some_and(|at| gap(at, &to) <= 0.1 * step);
                any |= at.is_some_and(|at| gap(&at, z) >= 0.3 * step);
            }
        }
    }
    match (all, any) {
        (true, _) => Why::Surface,
        (_, true) => Why::Crossing(l.world(z)),
        _ => Why::Alone,
    }
}

/// The curve followed one way from `z0`.
fn march(l: &Local, z0: &[f64], h0: &Heading) -> Result<(Vec<Vec<f64>>, End), Why> {
    let w0 = l.world(z0);
    let mut out = vec![z0.to_vec()];
    let mut h = FIRST_STEP * l.size;
    let mut most = h0.hold;
    let mut was = f64::INFINITY;
    let (mut z, mut at) = (z0.to_vec(), h0.clone());
    while out.len() < MOST {
        let to: Vec<f64> = z.iter().zip(&at.t).map(|(x, t)| x + h * t).collect();
        let next = l.onto(&to).filter(|n| {
            let moved: Vec<f64> = n.iter().zip(&to).take(l.firm).map(|(a, b)| a - b).collect();
            norm(&moved) <= TURN * h
        }).and_then(|n| Some((l.heading(&n, &at.t)?, n)));
        let turned = |a: &Heading| {
            crate::linalg::dot(l.carried(&a.t), l.carried(&at.t)).clamp(-1.0, 1.0).dacos()
        };
        let Some((ahead, n)) = next.filter(|(a, _)| turned(a) <= TURN) else {
            h *= 0.5;
            if h < FINEST * l.size {
                return Err(Why::Crossing(l.world(&z)));
            }
            continue;
        };
        let bend = turned(&ahead);
        // the statements let go of the point somewhere about here: two ways on, or nearly
        most = most.max(ahead.hold);
        if at.hold <= was && at.hold <= ahead.hold && at.hold < DIP * most
            || ahead.hold < SINGULAR * most
        {
            let from = if out.len() > 1 { out[out.len() - 2].clone() } else { z.clone() };
            let (hold, there) = l.weakest(&from, &n);
            if hold < SINGULAR * most {
                return Err(Why::Crossing(l.world(&there)));
            }
        }
        // back at the start, and met there
        let (a, b) = (l.world(&z), l.world(&n));
        let chord = sub(b, a);
        let s = dot3(sub(w0, a), chord) / dot3(chord, chord);
        if out.len() > 2 && (-1e-9..=1.0 + 1e-9).contains(&s) && crate::linalg::dot(l.carried(&ahead.t), l.carried(&h0.t)) > 0.5
            && distance(w0, add(a, scale(chord, s))) <= TURN * h
            && meets(l, z0, &h0.t, &between(&z, &n, s))
        {
            out.push(z0.to_vec());
            return Ok((out, End::Closed));
        }
        let inside = |z: &[f64]| l.inside(z);
        if !inside(&n) {
            let end = l.last(&z, &n, &inside);
            if distance(l.world(&end), a) > HELD * l.size {
                out.push(end);
            }
            return Ok((out, End::Stopped(Stop::Bound)));
        }
        let far = distance(b, w0) > FAR * l.size;
        out.push(n.clone());
        if far {
            return Ok((out, End::Stopped(Stop::Past)));
        }
        was = at.hold;
        (z, at) = (n, ahead);
        if bend < 0.6 * TURN {
            h = (h * (0.8 * TURN / bend.max(0.4 * TURN))).min(COARSEST * l.size);
        }
    }
    Ok((out, End::Stopped(Stop::Past)))
}

/// Whether the curve near `z` goes through `z0`: the place on it abreast of `z0` is `z0`, and not
/// one on another turn of it alongside.
fn meets(l: &Local, z0: &[f64], t0: &[f64], z: &[f64]) -> bool {
    let n = l.n();
    let mut z = z.to_vec();
    for _ in 0..16 {
        let (mut r, j) = l.read(&z);
        let mut a = j.data;
        a.extend((0..n).map(|k| if k < l.firm { t0[k] } else { 0.0 }));
        r.push((0..l.firm).map(|k| t0[k] * (z[k] - z0[k])).sum());
        let dz = if r.len() == n {
            lu_solve(n, &mut a, &mut r).then_some(r)
        } else {
            Some(min_norm_solve(&Mat::from_vec(r.len(), n, a), &r, 1e-9).0)
        };
        let Some(dz) = dz else { return false };
        z.iter_mut().zip(&dz).for_each(|(x, d)| *x -= d);
        z = l.squared(z);
    }
    let gap: Vec<f64> = z.iter().zip(z0).take(l.firm).map(|(a, b)| a - b).collect();
    norm(&gap) <= 1e-7 * l.size
}

/// A side that runs on past the drawing, cut at its reach.
fn cut(l: &Local, side: Vec<Vec<f64>>, stop: Stop) -> Vec<Vec<f64>> {
    let w0 = l.world(&side[0]);
    let near = |z: &[f64]| distance(l.world(z), w0) <= REACH * l.size;
    if stop != Stop::Past {
        return side;
    }
    let Some(k) = side.iter().position(|z| !near(z)) else { return side };
    let mut out = side[..k].to_vec();
    out.push(l.last(&side[k - 1], &side[k], &near));
    out
}

/// The length along `pts` at each: a chord's, and what the curve bows from it by the turn there.
fn along(pts: &[P3]) -> Vec<f64> {
    let dir = |i: usize| {
        let d = sub(pts[i + 1], pts[i]);
        scale(d, 1.0 / crate::space::norm(d))
    };
    let n = pts.len();
    // the turn over a chord: half of that from the one before to it, and half on to the next
    let turn = |i: usize| dot3(dir(i), dir(i + 1)).clamp(-1.0, 1.0).dacos();
    let mut at = vec![0.0];
    for i in 0..n.saturating_sub(1) {
        let (mut a, mut k) = (0.0, 0);
        if i > 0 { a += turn(i - 1); k += 1 }
        if i + 2 < n { a += turn(i); k += 1 }
        let half = if k > 0 { a / k as f64 / 2.0 } else { 0.0 };
        let bow = if half > 1e-6 { half / half.dsin() } else { 1.0 };
        at.push(at[i] + distance(pts[i], pts[i + 1]) * bow);
    }
    at
}

/// The drawing's size, what stands in space measured where it stands: `extent` reads a page, on which
/// a drawing going up has none.
fn reach(sk: &Sketch) -> f64 {
    let at: Vec<P3> = (0..sk.points.len())
        .filter(|&p| sk.points[p].z.is_some()).map(|p| sk.world_point(p)).collect();
    let across = |k: usize| {
        let on = at.iter().map(|w| w[k]);
        on.clone().fold(f64::NEG_INFINITY, f64::max) - on.fold(f64::INFINITY, f64::min)
    };
    (0..3).map(across).fold(sk.extent(), f64::max)
}

/// What a trace reads: the numbers its statements do, where the point stands, and the size.
fn key(sk: &Sketch, u: &SetUse) -> Vec<f64> {
    let mut k = vec![reach(sk)];
    k.extend(sk.world_point(u.point as usize));
    for e in std::iter::once(EntRef::point(u.point as usize)).chain(u.made.iter().copied()) {
        k.extend(sk.own_params(e).iter().map(|&p| sk.params[p as usize].value));
    }
    let p = &sk.points[u.point as usize];
    if let Some(f) = p.plane.or(p.chart).map(|f| f as usize) {
        let b = sk.basis(f);
        k.extend([b.u, b.v, b.o].concat());
    }
    for c in u.stated(sk).into_iter().flatten() {
        k.extend(c.local_values(sk));
        // a curve is read all along it, and not at one place's span
        k.extend(c.args.iter().filter_map(|a| match a {
            Arg::Ent(e) if matches!(e.kind, EntKind::Spline | EntKind::Curve) => Some(*e),
            _ => None,
        }).flat_map(|e| sk.entity_params(e)).map(|p| sk.params[p as usize].value));
        k.extend(c.args.iter().filter(|a| matches!(a, Arg::Num(_) | Arg::Expr(_))).map(Arg::num));
        k.extend(c.bound.and_then(|b| b.hi));
        // what carries an envelope or a meshing is the contact's constants, none of its own numbers
        if matches!(c.kind, CKind::PointOnEnvelope | CKind::PointOnMeshing) {
            k.extend(c.consts(sk));
        }
    }
    for &p in u.turns.iter().flat_map(|(t, _)| t) {
        k.extend(sk.world_point(p as usize));
    }
    k
}

/// **The set the use `i` puts its point on, drawn from that point** (`Sketch::set_uses`) —
/// remembered against what it reads, since a scene asks for it every time it is drawn.
pub fn traced(sk: &Sketch, i: usize) -> Rc<Result<Piece, Why>> {
    let u = &sk.set_uses[i];
    let k = key(sk, u);
    if let Some((was, piece)) = sk.caches.set_traces.borrow().get(&i) {
        if *was == k {
            return piece.clone();
        }
    }
    let piece = Rc::new(trace(sk, u));
    sk.caches.set_traces.borrow_mut().insert(i, (k, piece.clone()));
    piece
}

/// **The pieces a drawing shows** (#106), by use: each curve once, however many points stand on it.
pub fn pieces(sk: &Sketch) -> Vec<(usize, Rc<Result<Piece, Why>>)> {
    let mut out: Vec<(usize, Rc<Result<Piece, Why>>)> = Vec::new();
    for i in 0..sk.set_uses.len() {
        let u = &sk.set_uses[i];
        // bounds alone are a region, and no curve or surface to draw
        let equation = |c: &&Constraint| c.bound.is_none();
        if u.unread.is_none() && !u.stated(sk).is_some_and(|c| c.iter().any(equation)) {
            continue;
        }
        let at = sk.world_point(u.point as usize);
        let same = out.iter().any(|(k, piece)| {
            let v = &sk.set_uses[*k];
            v.set == u.set && sk.points[v.point as usize].plane == sk.points[u.point as usize].plane
                && piece.as_ref().as_ref().is_ok_and(|p| {
                    p.passes(at) && Local::new(sk, v).is_ok_and(|l| on(&l, p, at))
                })
        });
        if !same {
            out.push((i, traced(sk, i)));
        }
    }
    out
}

/// Whether the place `w` in space, on the plane its point is drawn in, satisfies `l`'s statements,
/// what its body makes going where they put it from where it stood nearest by on `piece`.
fn on(l: &Local, piece: &Piece, w: P3) -> bool {
    let far = |i: &usize| distance(piece.followed[*i], w);
    let Some(i) = (0..piece.followed.len()).min_by(|a, b| far(a).total_cmp(&far(b))) else {
        return false;
    };
    let (d, mut z) = (sub(w, l.o), piece.states[i].clone());
    for (x, a) in z.iter_mut().zip(&l.axes) {
        *x = dot3(d, *a);
    }
    // on the plane the point is drawn in, and what the body makes solved for with it still
    distance(l.world(&z), w) <= HELD.sqrt() * l.size && l.settled(&z, l.axes.len()).is_some_and(|z| l.holds(&z))
}

/// **Another piece of the set**, where one is found: a place on it, within the drawing's reach of
/// the point, that `piece` does not pass through.  Looked for from a grid of places about the
/// point, so one found is there, and one not found is not said to be nowhere.
pub fn elsewhere(sk: &Sketch, i: usize, piece: &Piece) -> Option<P3> {
    let l = Local::new(sk, &sk.set_uses[i]).ok()?;
    about(&l, &|w| piece.passes(w))
}

/// The nearest place on the set found from a grid about the point that `known` does not hold.
fn about(l: &Local, known: &dyn Fn(P3) -> bool) -> Option<P3> {
    let (home, d) = (l.home(), l.axes.len());
    let w0 = l.world(&home);
    let m: usize = if d == 2 { 13 } else { 5 };
    let mut best: Option<(f64, P3)> = None;
    for k in 0..m.pow(d as u32) {
        let mut z = home.clone();
        for e in 0..d {
            let c = (k / m.pow(e as u32) % m) as f64 / (m - 1) as f64;
            z[e] += (2.0 * c - 1.0) * REACH * l.size;
        }
        let Some(z) = l.onto(&z).filter(|z| l.inside(z)) else { continue };
        let w = l.world(&z);
        let away = distance(w, w0);
        // what an open piece was cut at runs on past it, and is no other
        if away > 0.9 * REACH * l.size || known(w) || best.is_some_and(|(b, _)| b <= away) {
            continue;
        }
        best = Some((away, w));
    }
    best.map(|(_, w)| w)
}

/// How many places a side the grid a tangency's start is looked for from has.
const LOOKED: usize = 9;

/// **Where the contact of a line with the set of use `i` starts** (#106): the place where the set, met
/// by the plane `plane` the line is drawn in, runs along the line, the nearest the line of them.  The
/// line passes through `a` along `d` as drawn, and the piece of the set read is the one nearest where
/// the contact stands.  Every number to start at — the contact's, and what the body makes with it —
/// or `None` where there is no such curve, or none of it runs that way.
pub fn beside_line(sk: &Sketch, i: usize, a: P3, d: P3, plane: usize) -> Option<Vec<(u32, f64)>> {
    let u = &sk.set_uses[i];
    let q = &sk.points[u.point as usize];
    if q.z.is_none() || q.chart.is_some() {
        return None;
    }
    let d = crate::space::normalised(d)?;
    let l = Local::read_in(sk, u, Some(plane)).ok()?;
    let home = l.home();
    let from = l.onto(&home).or_else(|| {
        let places = (0..LOOKED * LOOKED).filter_map(|k| {
            let mut z = home.clone();
            for (x, c) in z.iter_mut().zip([k % LOOKED, k / LOOKED]) {
                *x += (2.0 * c as f64 / (LOOKED - 1) as f64 - 1.0) * l.size;
            }
            let z = l.onto(&z)?;
            Some((distance(l.world(&z), l.world(&home)), z))
        });
        places.min_by(|a, b| a.0.total_cmp(&b.0)).map(|p| p.1)
    })?;
    let piece = follow(&l, from).ok()?;
    let p = &piece.followed;
    let ways: Vec<P3> = p.windows(2).map(|w| crate::space::cross(d, sub(w[1], w[0]))).collect();
    let shut = piece.ends == Ends::Closed;
    // where the side of the line the curve goes to changes, it runs along it
    let turns = (0..ways.len()).filter(|&k| match k {
        0 => shut && dot3(ways[ways.len() - 1], ways[0]) <= 0.0,
        _ => dot3(ways[k - 1], ways[k]) <= 0.0,
    });
    let off = |k: &usize| crate::space::norm(crate::space::cross(sub(p[*k], a), d));
    let z = &piece.states[turns.min_by(|a, b| off(a).total_cmp(&off(b)))?];
    let own = l.unknowns.iter().zip(z).filter_map(|(&(p, unit), x)| Some((p?, x / unit)));
    let mut out: Vec<(u32, f64)> = own.collect();
    out.extend(l.moves.iter().map(|(&p, m)| (p, m.value(z))));
    Some(out)
}
