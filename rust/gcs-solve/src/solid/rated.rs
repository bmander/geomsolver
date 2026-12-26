//! **A station that states a rate** (#339 D3): a face family whose station reads a rate along its
//! running number (`rate(x over s) perpendicular y`, `model::RateRow`) is **integrated** from the
//! drawn station, its home, in both directions, instead of solved again at every station.
//!
//! The station's unknowns `x` are the state.  At a running number `s` they satisfy the station's
//! rows `g(x, s) = 0` — every row but those stated `initially`, which hold at the home alone — and
//! its rate rows `R(x)·x′ = 0`.  Differentiated along `s`, the rows are `G·x′ + g_s = 0`, `G` their
//! Jacobian and `g_s` how they move with the running number: a pin to it (`t == s`) its own column,
//! a number written over it (`distance(s * 10mm, …)`) by its free twin, the number's derivative
//! along `s` read off the number's text as a tape (`tape::derivatives_along`) — nothing is
//! differenced.  Stacked, `[G; R]·x′ = [−g_s; 0]` is the station's rate, wherever the stack is of
//! full column rank: that rank is the **index check**, asked at every evaluation, and a place where
//! it fails is refused there (`ode::Refusal`), as an inside station that loses rank is.  At the
//! home a stack short of rank is a station short of rate rows, reported with the freedom it
//! leaves.
//!
//! The flow is integrated by `ode::march` (Gragg–Bulirsch–Stoer, `ode::TOL`) from the home to each
//! end, and a station anywhere is one more step from the node before (`ode::Path::at`), so the
//! family's stepping and its exact walls read the integrated station where they solved one before
//! — and L2's check of a piece against a station between its nodes is a check against one more
//! integration.  An integrated station has one value at each place: there is no branch to carry.

use crate::constraints::{Arg, Constraint, SpecKind};
use crate::linalg::{min_norm_lstsq, Mat};
use crate::model::{EntKind, EntRef, RateRow, RateWord, Sketch};
use crate::ode;
use crate::system::System;
use crate::vocab::num;
use std::collections::BTreeSet;

type V = [f64; 3];

/// How far the stacked rates may leave their rows unmet, against the rows' own size, before the
/// rows are said to disagree about the station's rate.
const CONSISTENT: f64 = 1e-8;

/// The pivot below which the stacked rows (each of unit length) are short of rank.
const INDEX_TOL: f64 = 1e-9;

/// How far a station read off its flow may leave its rows, each in its own units, before a
/// Newton step brings it back (`Rated::meet`), and how many steps are taken.
const MET: f64 = 1e-13;
const MEETS: usize = 4;

/// How many columns a station's flow is extrapolated over (order twice that): fewer than
/// `ode::STEPS` offers, so its steps are shorter and a station between two of its nodes — one more
/// step from the node before (`ode::Path::at`) — costs a third of the evaluations.
const COLUMNS: usize = 4;

/// Whether `sk` states a rate along the running number `held`.
pub fn states_rates(sk: &Sketch, held: &str) -> bool {
    sk.rates.iter().any(|r| r.over == held)
}

/// **A station whose frame cannot turn** (#367): every rate it states along `held` holds one of
/// its axes to the least turning about a direction that stands still — `rate(u over s)
/// perpendicular v`, `u` and `v` stated square to each other and to `d`, `d` a line or an axis the
/// station does not move, or one stated parallel to such a line.  `u` stays square to `d` and has
/// no rate along `v`, the one direction left it, so its rate is nothing: it points one way along
/// the whole run.  What is stated `initially` of such axes and of directions that stand still then
/// holds at every station as it does at the home, and says where they point, so nothing is left
/// to integrate: the same station, stated without a rate (`rested`).  Read off the statements and
/// never sampled; a station with anything else among them is marched.
///
/// `mine` says which rows are the station's, `still` which directions it does not move.
fn rests(sk: &Sketch, held: &str, mine: impl Fn(&Constraint) -> bool,
         still: impl Fn(EntRef) -> bool) -> bool {
    use crate::constraints::CKind;
    // the pairs of directions the station states one way about
    let pairs = |kind: CKind| -> Vec<(EntRef, EntRef)> {
        sk.constraints.iter()
            .filter(|c| c.kind == kind && !c.initially && c.states_rows() && mine(c))
            .filter_map(|c| match c.entities()[..] { [a, b] => Some((a, b)), _ => None })
            .collect()
    };
    let (square, along) = (pairs(CKind::Perpendicular3), pairs(CKind::Parallel3));
    let has = |list: &[(EntRef, EntRef)], a, b| list.contains(&(a, b)) || list.contains(&(b, a));
    let beside = |list: &[(EntRef, EntRef)], a: EntRef| -> Vec<EntRef> {
        list.iter().filter_map(|&(p, q)| {
            if p == a { Some(q) } else if q == a { Some(p) } else { None }
        }).collect()
    };
    let steady = |d: EntRef| {
        still(d) || beside(&along, d).into_iter().any(&still)
    };
    let mut fixed: Vec<EntRef> = Vec::new();
    for r in sk.rates.iter().filter(|r| r.over == held) {
        let (u, v) = (r.of, r.to);
        let axes = u.kind == EntKind::Axis && v.kind != EntKind::Frame;
        let about = beside(&square, u).into_iter()
            .any(|d| d != v && has(&square, d, v) && steady(d));
        if r.word != RateWord::Perpendicular || !axes || !has(&square, u, v) || !about {
            return false;
        }
        fixed.extend([u, v]);
    }
    !fixed.is_empty() && sk.constraints.iter().filter(|c| c.initially && c.states_rows() && mine(c))
        .all(|c| matches!(c.kind, CKind::Perpendicular3 | CKind::Parallel3)
            && c.entities().iter().all(|e| fixed.contains(e) || steady(*e)))
}

/// The station of `sk`, whose frame `rests`, stated without its rates: its rows of the home rows
/// of every station.  Whether it was.
pub(crate) fn rested(sk: &mut Sketch, held: &str) -> bool {
    let rests = rests(sk, held, |_| true, |d| sk.direction_held(d));
    if rests {
        sk.rates.retain(|r| r.over != held);
        for c in sk.constraints.iter_mut() {
            c.initially = false;
        }
    }
    rests
}

/// **One more station of a family drawn beside it** (#243, #367), its running number `over` the
/// drawing's own unknown, `made` what the station made and `beside` what of the drawing it did not,
/// each with a plane's axes beside the plane (`with_axes`): where its frame rests or keeps level
/// (`level`), its rows are the station wherever that number is, and the rates it states, which a
/// drawing's one solve does not read, are dropped.  `Err`, the first of them, where they say how
/// it turns.
pub fn rest_beside(sk: &mut Sketch, over: &str, made: &BTreeSet<EntRef>,
                   beside: &BTreeSet<EntRef>) -> Result<(), String> {
    let rests = rests_beside(sk, over, made, beside);
    sk.rates.retain(|r| r.over != over);
    rests
}

/// Whether the frame of a family's station rests along its running number `over` or keeps level
/// (`level`), `made` and `beside` as `rest_beside` reads them: `Err`, the first of its rates,
/// where neither is said.
pub fn rests_beside(sk: &Sketch, over: &str, made: &BTreeSet<EntRef>,
                    beside: &BTreeSet<EntRef>) -> Result<(), String> {
    let Some(first) = sk.rates.iter().find(|r| r.over == over) else { return Ok(()) };
    let text = first.text.clone();
    let (made, beside) = (with_axes(sk, made), with_axes(sk, beside));
    let rests = rests(sk, over, |c| c.entities().iter().any(|e| made.contains(e)),
                      |d| beside.contains(&d) && !made.contains(&d));
    if rests || level(sk, over, &made, &beside) { Ok(()) } else { Err(text) }
}

/// Whether the station's frame keeps level (`level`), `made` and `beside` as `rests_beside` reads
/// them: what a family over a chain asks of each link up to the one it is read on, whose frame
/// the links before carry on.
pub fn levels(sk: &Sketch, over: &str, made: &BTreeSet<EntRef>, beside: &BTreeSet<EntRef>) -> bool {
    level(sk, over, &with_axes(sk, made), &with_axes(sk, beside))
}

/// **A station whose frame keeps level** (#1576), its number `over`, `made` and `beside` as
/// `rests_beside` reads them: every rate holds one of its axes to the least turning about the
/// tangent `t` of a path that lies in one plane, `rate(u over s) perpendicular v` with `u` and `v`
/// square to each other and to `t`, and `initially` one of the two is square to a direction `up`
/// the station does not move, the plane's normal.  Such an axis stays so: `up` is no more turned
/// than `t` leaves the plane, so the axis square to `t` and to `up` turns within the plane, along
/// `t` alone, and has no rate along the other.  What is stated `initially` is then a row of every
/// station and nothing is integrated.  Read off the statements, as `rests` is.
///
/// A drawing's own solve asks it (`rest_beside`); the family is marched all the same.
fn level(sk: &Sketch, over: &str, made: &BTreeSet<EntRef>, beside: &BTreeSet<EntRef>) -> bool {
    use crate::constraints::CKind;
    let mine = |c: &&Constraint| c.entities().iter().any(|e| made.contains(e));
    // (a plane's normal is square to its `v` by the row that says which way it faces)
    let pairs = |kinds: &[CKind]| -> Vec<[EntRef; 2]> {
        sk.constraints.iter()
            .filter(|c| kinds.contains(&c.kind) && !c.initially && c.states_rows())
            .filter(mine).filter_map(|c| c.entities().first_chunk().copied()).collect()
    };
    let square = pairs(&[CKind::Perpendicular3, CKind::PerpendicularAbout]);
    let along = pairs(&[CKind::Parallel3]);
    let has = |list: &[[EntRef; 2]], a, b| list.contains(&[a, b]) || list.contains(&[b, a]);
    let still = |d: EntRef| beside.contains(&d) && !made.contains(&d);
    // whether `t` is square to `up`: said of a direction along it, or it runs along a line drawn in
    // a plane `up` is square to
    let drawn = |t: EntRef, up: EntRef| t.kind == EntKind::Line && {
        let l = &sk.lines[t.i()];
        let on = [l.p1, l.p2].map(|p| sk.plane_of(p as usize));
        on[0] == on[1] && on[0].is_some_and(|p| still(EntRef::new(EntKind::Frame, p))
                                                && square_to_plane(sk, up, p))
    };
    let within = |t: EntRef, up: EntRef| {
        let said = square.iter().filter_map(|&[a, b]| match t {
            _ if a == t => Some(b),
            _ if b == t => Some(a),
            _ => None,
        }).any(|d| d == up || has(&along, d, up));
        said || drawn(t, up) || along.iter().any(|&[a, b]| a == t && drawn(b, up)
                                                     || b == t && drawn(a, up))
    };
    let first: Vec<(CKind, [EntRef; 2])> = sk.constraints.iter()
        .filter(|c| c.initially && c.states_rows()).filter(mine)
        .filter_map(|c| Some((c.kind, *c.entities().first_chunk()?))).collect();
    let mut told = 0;
    for r in sk.rates.iter().filter(|r| r.over == over) {
        let pair = [r.of, r.to];
        if r.word != RateWord::Perpendicular || pair.iter().any(|e| e.kind != EntKind::Axis)
            || !has(&square, r.of, r.to) {
            return false;
        }
        // the one row that says how the two stand, and the direction it says it of
        let mut said = first.iter().filter(|(k, _)| *k == CKind::Perpendicular3)
            .filter_map(|&(_, [a, b])| {
                if pair.contains(&a) { Some(b) } else { pair.contains(&b).then_some(a) }
            });
        let (Some(up), None) = (said.next(), said.next()) else { return false };
        let tangent = |t: EntRef| !pair.contains(&t) && pair.iter().all(|&a| has(&square, a, t))
            && within(t, up);
        if !still(up) || !square.iter().flatten().any(|&t| tangent(t)) {
            return false;
        }
        told += 1;
    }
    told > 0 && told == first.len()
}

/// Whether direction `d` is plane `p`'s normal wherever the drawing stands: it is that axis, it is
/// said to run along it or to be square to both of the plane's, or both are held and so they
/// stand.
fn square_to_plane(sk: &Sketch, d: EntRef, p: usize) -> bool {
    use crate::constraints::CKind;
    let f = &sk.frames[p];
    let axis = |a: u32| EntRef { kind: EntKind::Axis, idx: a };
    let said = |kind: CKind, a: EntRef| sk.constraints.iter()
        .any(|c| c.kind == kind && !c.initially && c.states_rows()
            && matches!(c.entities()[..], [x, y] if (x, y) == (a, d) || (y, x) == (a, d)));
    if f.normal.is_some_and(|n| axis(n) == d || said(CKind::Parallel3, axis(n)))
        || [f.u, f.v].iter().all(|&a| said(CKind::Perpendicular3, axis(a))) {
        return true;
    }
    d.kind == EntKind::Axis && sk.direction_held(d) && sk.plane_fixed(p) && {
        let d: V = sk.axes[d.i()].d.map(|q| sk.params[q as usize].value);
        let n = sk.basis(p).normal();
        let off = crate::space::cross(d, n);
        off.iter().all(|x| x.abs() < 1e-12)
    }
}

/// `of`, and the axes of each plane among them, which are filed under the plane's name alone.
fn with_axes(sk: &Sketch, of: &BTreeSet<EntRef>) -> BTreeSet<EntRef> {
    let axes = of.iter().filter(|e| e.kind == EntKind::Frame).flat_map(|e| {
        let f = &sk.frames[e.i()];
        [f.u, f.v].map(|a| EntRef { kind: EntKind::Axis, idx: a })
    });
    axes.chain(of.iter().copied()).collect()
}

/// A number of the station written over the running number: constraint `ci`'s argument `ai`, of
/// slot `kind`, its text compiled over the held numbers.
struct Lever {
    ci: usize,
    ai: usize,
    kind: SpecKind,
    text: String,
    tape: Vec<f64>,
}

/// Every number of a station written over its running number, and what their tapes read: the held
/// numbers' parameters in name order, the running number `at` among them and `held` its own.
struct Levers {
    list: Vec<Lever>,
    vars: Vec<u32>,
    at: usize,
    held: u32,
}

impl Levers {
    /// The numbers of `sk` written over the running number `held`, or why one cannot be followed
    /// along it: only a dimension has a column to lean on (its free twin), one a statement.
    fn of(sk: &Sketch, held: &str) -> Result<Levers, String> {
        let names: Vec<String> = sk.held.keys().cloned().collect();
        let at = names.iter().position(|n| n == held).ok_or("its running number is not held")?;
        let vars: Vec<u32> = names.iter().map(|n| sk.held[n].param).collect();
        let mut list: Vec<Lever> = Vec::new();
        for (ci, c) in sk.constraints.iter().enumerate().filter(|(_, c)| c.states_rows()) {
            for ai in 0..c.kind.spec().len() {
                let Arg::Expr(e) = &c.args[ai] else { continue };
                let kind = c.arg_kind(ai);
                let parsed = crate::expr::parse_in(&e.text, sk.units)?;
                if !parsed.body.deps().contains(held) {
                    continue;
                }
                let formal = held.rsplit('.').next().unwrap_or(held);
                let said = format!("`{}`", e.text.replace(held, formal));
                let twin = kind.is_dimension()
                    && (c.kind.free_kernel().is_some() || c.kind.built());
                if !twin || c.free.is_some() || list.iter().any(|l| l.ci == ci) {
                    return Err(format!("its number {said} is read along its running number where \
                        no rate of it can be had: a station that states a rate reads its running \
                        number in a dimension, one a statement"));
                }
                let tape = crate::tape::Tape::compile_wide(&parsed.body, &names)
                    .map_err(|m| format!("its number {said}: {m}"))?;
                list.push(Lever { ci, ai, kind, text: e.text.clone(), tape: tape.flat });
            }
        }
        Ok(Levers { list, vars, at, held: sk.held[held].param })
    }

    /// Every number worked out at `s` in `sk`, and its constraint made its free twin over the
    /// running number there: `value = m·s + c`, `m` its derivative along the running number.
    /// `false` where one does not work out there.
    fn lean(&self, sk: &mut Sketch, s: f64) -> bool {
        let mut x: Vec<f64> = self.vars.iter().map(|&p| sk.params[p as usize].value).collect();
        x[self.at] = s;
        let mut dir = vec![0.0; x.len()];
        dir[self.at] = 1.0;
        for l in &self.list {
            let Some(d) = crate::tape::derivatives_along(&l.tape, &x, &dir) else { return false };
            if !(d[0].is_finite() && d[1].is_finite()) {
                return false;
            }
            let units = |x: f64| crate::expr::to_arg_units(l.kind, x);
            let (v, m) = (units(d[0]), units(d[1]));
            let c = &mut sk.constraints[l.ci];
            c.args[l.ai] = Arg::Expr(crate::expr::Expr::new(l.text.clone(), v));
            c.free = Some(crate::expr::Free { param: self.held, m, c: v - m * s });
        }
        true
    }
}

/// **The flow of a station**: the part's sketch without its rows of the home, its running number
/// a column of its own, and what its rate is read from.
struct Rated {
    sk: Sketch,
    sys: System,
    levers: Levers,
    /// The running number's column.
    hc: usize,
    /// The state: the system's other columns, and their parameters.
    cols: Vec<usize>,
    params: Vec<u32>,
    rows: Vec<RateRow>,
    /// Why the last rate asked for could not be had.
    why: String,
    /// The stacked rows a square solve reads, found independent where the flow first asked.
    keep: Option<Vec<usize>>,
}

impl Rated {
    /// The flow of the station `sk` stands at, solved at its home: `held` the running number's
    /// name.  Refused where a number written over the running number cannot be followed along it.
    fn new(sk: &Sketch, held: &str) -> Result<Rated, String> {
        let mut sk = sk.clone();
        sk.caches = Default::default();
        // the home's own rows are no rows of any other station
        for c in sk.constraints.iter_mut().filter(|c| c.initially) {
            c.claim = true;
        }
        let levers = Levers::of(&sk, held)?;
        sk.params[levers.held as usize].fixed = false;
        // each number over the running number made a column of it before the compile (whether
        // it works out at the home is the home's index check)
        let home = sk.params[levers.held as usize].value;
        levers.lean(&mut sk, home);
        let sys = System::new(&sk);
        let hc = sys.free.iter().position(|&p| p as u32 == levers.held)
            .ok_or("its running number reads nothing of the station")?;
        let cols: Vec<usize> = (0..sys.n_free).filter(|&c| c != hc).collect();
        let params = cols.iter().map(|&c| sys.free[c] as u32).collect();
        let rows = sk.rates.iter().filter(|r| r.over == held).cloned().collect();
        Ok(Rated { sk, sys, levers, hc, cols, params, rows, why: String::new(), keep: None })
    }

    /// The state where the part stands.
    fn state(&self, part: &Sketch) -> Vec<f64> {
        self.params.iter().map(|&p| part.params[p as usize].value).collect()
    }

    /// Each component's size, which a step's error is a fraction of: a world length over the
    /// motion one unit of the column is worth.
    fn scale(&self) -> Vec<f64> {
        let world = self.sys.extent.max(1.0);
        self.cols.iter().map(|&c| world / self.sys.col_scale[c].max(f64::MIN_POSITIVE)).collect()
    }

    /// The rate rows at the state the sketch stands at, over the state's columns in the system's
    /// units: one row a direction the rate is held square to.
    fn rate_rows(&self, out: &mut Vec<Vec<f64>>) -> Result<(), String> {
        let sk = &self.sk;
        let value = |p: u32| sk.params[p as usize].value;
        let dir = |e: EntRef| -> Option<V> {
            match e.kind {
                EntKind::Axis => crate::plane::unit(sk.axes[e.i()].d.map(value)),
                EntKind::Line => {
                    let l = &sk.lines[e.i()];
                    let (a, b) = (sk.lifted(l.p1 as usize), sk.lifted(l.p2 as usize));
                    crate::plane::unit(crate::space::sub(b, a))
                }
                EntKind::Frame => crate::plane::unit(sk.basis(e.i()).normal()),
                _ => None,
            }
        };
        for r in &self.rows {
            // the rate as a map of the state's rates: the axis's direction made unit, or the
            // point where it stands in space
            let (cols, jac): ([u32; 3], [[f64; 3]; 3]) = match r.of.kind {
                EntKind::Axis => {
                    let d = sk.axes[r.of.i()].d.map(value);
                    let n = crate::plane::norm(d);
                    if n == 0.0 {
                        return Err(format!("`{}` reads the rate of an axis of no direction",
                                           r.text));
                    }
                    let u = d.map(|q| q / n);
                    let p = std::array::from_fn(|i| std::array::from_fn(|j| {
                        (if i == j { 1.0 } else { 0.0 } - u[i] * u[j]) / n
                    }));
                    (sk.axes[r.of.i()].d, p)
                }
                _ => {
                    let p = r.of.i();
                    let cols = match (sk.points[p].z, sk.lift_of(p)) {
                        (Some(z), _) => [sk.points[p].x, sk.points[p].y, z],
                        (None, Some(k)) => sk.lifts[k].x,
                        (None, None) => {
                            return Err(format!("`{}` reads the rate of a point drawn in a plane, \
                                which is read in space only where it stands there", r.text));
                        }
                    };
                    (cols, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
                }
            };
            let to = dir(r.to).ok_or_else(|| format!("`{}` is held against no direction", r.text))?;
            // square to `to` is one row along it; along it, two across it — and a plane's normal
            // the other way round
            let plane = r.to.kind == EntKind::Frame;
            let across = (r.word == RateWord::Parallel) != plane;
            let dirs: Vec<V> = if across { square_to(to).to_vec() } else { vec![to] };
            for e in dirs {
                let mut row = vec![0.0; self.cols.len()];
                for (k, &p) in cols.iter().enumerate() {
                    let Some(at) = self.params.iter().position(|&q| q == p) else { continue };
                    let w: f64 = (0..3).map(|i| e[i] * jac[i][k]).sum();
                    // over the system's units: `z = x · col_scale`
                    row[at] += w / self.sys.col_scale[self.cols[at]];
                }
                out.push(row);
            }
        }
        Ok(())
    }

    /// The system compiled again where a contact on a spline has run onto another span, whose
    /// control points its columns name (`curve::contact_spans`), as a solve compiles it again: its
    /// columns are the same parameters, and the rows found independent are found again.
    fn respan(&mut self) {
        if crate::curve::contact_spans(&self.sk) == *self.sys.spans() {
            return;
        }
        self.sys = System::new(&self.sk);
        let free = &self.sys.free;
        self.hc = free.iter().position(|&p| p as u32 == self.levers.held).unwrap_or(self.hc);
        self.cols = (0..self.sys.n_free).filter(|&c| c != self.hc).collect();
        debug_assert!(self.cols.iter().map(|&c| free[c] as u32).eq(self.params.iter().copied()));
        self.keep = None;
    }

    /// The station stood at `(s, x)`: its state written, its running number held at `s`, its
    /// numbers over it worked out there, and the system compiled and its constants read where it
    /// now stands — `false` where a number does not work out.
    fn stand(&mut self, s: f64, x: &[f64]) -> bool {
        for (&p, &v) in self.params.iter().zip(x) {
            self.sk.params[p as usize].value = v;
        }
        self.sk.params[self.levers.held as usize].value = s;
        if !self.levers.lean(&mut self.sk, s) {
            return false;
        }
        self.respan();
        self.sys.refresh_consts(&self.sk);
        true
    }

    /// The station's rate at `(s, x)`, or why there is none: the stacked rows and their rank.
    fn rate_at(&mut self, s: f64, x: &[f64], f: &mut [f64]) -> Result<(), String> {
        if !self.stand(s, x) {
            return Err("has a number over its running number that does not work out there".into());
        }
        let z = self.sys.z0(&self.sk);
        let g = self.sys.conditioned(&z);
        let g = g.as_mat();
        // `G·z′ = −g_s`, the running number's column moving at `col_scale` a unit
        let ds = self.sys.col_scale[self.hc];
        let mut rows: Vec<Vec<f64>> = (0..g.rows)
            .map(|i| self.cols.iter().map(|&c| g.at(i, c)).collect())
            .collect();
        let mut rhs: Vec<f64> = (0..g.rows).map(|i| -g.at(i, self.hc) * ds).collect();
        self.rate_rows(&mut rows)?;
        rhs.resize(rows.len(), 0.0);
        // each row of unit length, so a rank is one statement about every row
        let n = self.cols.len();
        let mut a = Mat::zeros(rows.len(), n);
        let mut b = Mat::zeros(rows.len(), 1);
        for (i, (row, &r)) in rows.iter().zip(&rhs).enumerate() {
            let len = crate::linalg::norm(row);
            if len == 0.0 {
                if r != 0.0 {
                    return Err("has a row that moves with its running number and reads nothing \
                                that can".into());
                }
                continue;
            }
            for (j, &v) in row.iter().enumerate() {
                a.set(i, j, v / len);
            }
            b.set(i, 0, r / len);
        }
        let zp = match self.square(&a, &b) {
            Some(zp) => zp,
            None => verdict(&a, &b, !self.rows.is_empty())?,
        };
        let miss = a.mul_vec(&zp).iter().zip(&b.data).map(|(p, q)| (p - q).abs())
            .fold(0.0f64, f64::max);
        if miss > CONSISTENT * (1.0 + crate::linalg::absmax(&b.data)) {
            return Err("has rows and rates that disagree about how it moves".into());
        }
        for (k, &c) in self.cols.iter().enumerate() {
            f[k] = zp[k] / self.sys.col_scale[c];
        }
        Ok(())
    }

    /// **The station's rows met where the flow put it** (#363 S2): minimum-norm Newton steps over
    /// the state, the running number held at `s`, from the state integrated there — so what the
    /// rows determine (a place on the guide, a radius by its law) is the rows' to the solve's
    /// accuracy, whatever the integration made of it across a kink in a law, and only the
    /// freedom the rates hold (a minimum-norm step has no part along it) is the flow's.
    fn meet(&mut self, s: f64, y: &[f64]) {
        if !self.stand(s, y) {
            return;
        }
        let mut z = self.sys.z0(&self.sk);
        let hard = self.sys.hard_rows();
        for _ in 0..MEETS {
            let r = self.sys.residuals(&z);
            if hard.iter().all(|&i| r[i].abs() <= MET) {
                break;
            }
            let j = self.sys.jacobian_dense(&z);
            let mut a = Mat::zeros(hard.len(), self.cols.len());
            let mut b = Mat::zeros(hard.len(), 1);
            for (i, &row) in hard.iter().enumerate() {
                for (k, &c) in self.cols.iter().enumerate() {
                    a.set(i, k, j.at(row, c));
                }
                b.set(i, 0, -r[row]);
            }
            let (d, _) = min_norm_lstsq(&a, &b, INDEX_TOL);
            if !d.data.iter().all(|v| v.is_finite()) {
                break;
            }
            for (k, &c) in self.cols.iter().enumerate() {
                z[c] += d.data[k];
            }
        }
        let x = self.sys.full_x(&z);
        for &p in &self.params {
            self.sk.params[p as usize].value = x[p as usize];
        }
    }

    /// The stacked rows solved square: over the rows found independent where the station first
    /// stood (`keep`), by an LU — `None` where those rows are not of full rank here, for the
    /// rank-revealing solve to say why (`verdict`), or where none were found yet.
    fn square(&mut self, a: &Mat, b: &Mat) -> Option<Vec<f64>> {
        let n = a.cols;
        if self.keep.is_none() {
            let (rank, piv) = crate::linalg::rrqr(&a.transpose(), INDEX_TOL);
            if rank < n {
                return None;
            }
            let mut keep: Vec<usize> = piv[..n].iter().map(|&p| p as usize).collect();
            keep.sort_unstable();
            self.keep = Some(keep);
        }
        let keep = self.keep.as_ref()?;
        let mut m = Vec::with_capacity(n * n);
        for &r in keep {
            m.extend_from_slice(a.row(r));
        }
        let mut x: Vec<f64> = keep.iter().map(|&r| b.at(r, 0)).collect();
        let mut piv = Vec::with_capacity(n);
        if !crate::linalg::lu_factor(n, &mut m, &mut piv) {
            return None;
        }
        // a pivot this far below the largest is a rank lost, which the rank-revealing solve says
        let d = (0..n).map(|k| m[k * n + k].abs());
        let (lo, hi) = d.fold((f64::INFINITY, 0.0f64), |(lo, hi), v| (lo.min(v), hi.max(v)));
        if lo <= INDEX_TOL * hi {
            return None;
        }
        crate::linalg::lu_apply(n, &m, &piv, &mut x);
        Some(x)
    }
}

/// The stacked rows `a` solved by their minimum-norm least squares, or the freedom along the
/// running number they leave — `rates` whether any of them is a rate row: the index check's
/// verdict.
fn verdict(a: &Mat, b: &Mat, rates: bool) -> Result<Vec<f64>, String> {
    let (zp, rank) = min_norm_lstsq(a, b, INDEX_TOL);
    if rank < a.cols {
        let short = a.cols - rank;
        let free = if rates { "is short of rates" } else { "states no rate" };
        let plural = if short == 1 { "" } else { "s" };
        return Err(format!("{free}: {short} degree{plural} of freedom along its running number"));
    }
    Ok(zp.data)
}

impl ode::Rate for Rated {
    type Branch = ();

    fn width(&self) -> usize {
        self.params.len()
    }

    fn rate(&mut self, u: f64, y: &[f64], f: &mut [f64], jac: Option<&mut [f64]>) -> bool {
        // no sensitivity is carried: a family's walls are read, and nothing solves against them
        if jac.is_some() {
            return false;
        }
        match self.rate_at(u, y, f) {
            Ok(()) => true,
            Err(why) => {
                self.why = why;
                false
            }
        }
    }

    fn branch(&self) {}

    fn set_branch(&mut self, _: ()) {}
}

/// Two unit directions square to the unit `d`, and to each other.
fn square_to(d: V) -> [V; 2] {
    let k = (0..3).min_by(|&a, &b| d[a].abs().total_cmp(&d[b].abs())).unwrap_or(0);
    let mut e = [0.0; 3];
    e[k] = 1.0;
    let a = crate::plane::unit(crate::plane::cross(d, e)).unwrap_or([1.0, 0.0, 0.0]);
    [a, crate::plane::cross(d, a)]
}

/// A flow shared by everything that reads one family's stations: its faceted stepping and its
/// exact walls march it once.
#[derive(Clone, Default)]
pub(crate) struct Shared(pub Option<std::rc::Rc<std::cell::RefCell<Flow>>>);

impl std::fmt::Debug for Shared {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() { "Shared(flow)" } else { "Shared(none)" })
    }
}

/// **A station's flow, marched** from its home to each end of its leg.
pub(crate) struct Flow {
    rated: Rated,
    home: f64,
    up: ode::Path<()>,
    down: ode::Path<()>,
}

impl Flow {
    /// The flow of the station `part` stands at, its home `home`, over `(from, to)`: refused at
    /// the home where it is short of rates, and anywhere its rate cannot be had or its tolerance
    /// met.
    pub(crate) fn march(part: &Sketch, held: &str, home: f64, from: f64, to: f64)
        -> Result<Flow, String> {
        let mut rated = Rated::new(part, held)?;
        let y0 = rated.state(part);
        // the index check at the home, before any step is taken
        rated.rate_at(home, &y0, &mut vec![0.0; y0.len()])
            .map_err(|why| format!("the station at {} {why}", num(home)))?;
        let scale = rated.scale();
        let settings = ode::Settings { columns: COLUMNS, ..ode::Settings::default() };
        let leg = |span: f64, rated: &mut Rated| {
            ode::march(rated, home, &y0, 0, span, &scale, &settings).map_err(|r| match r {
                ode::Refusal::Undefined { at } => {
                    format!("the station at {} {}", num(at), rated.why)
                }
                ode::Refusal::Steps { at } => format!("its flow is not followed past {} in {} \
                    steps within its tolerance", num(at), settings.steps_max),
            })
        };
        let up = leg(to - home, &mut rated)?;
        let down = leg(from - home, &mut rated)?;
        Ok(Flow { rated, home, up, down })
    }

    /// Put the station at `s` into `part`: the state integrated there, the running number moved.
    pub(crate) fn put(&mut self, part: &mut Sketch, s: f64) -> Result<(), String> {
        let path = if s >= self.home { &self.up } else { &self.down };
        let rated = &mut self.rated;
        let node = path.at(rated, s, false)
            .map_err(|r| format!("the station at {} {}", num(r.at()), rated.why))?;
        rated.meet(s, &node.y);
        for &p in &rated.params {
            part.params[p as usize].value = rated.sk.params[p as usize].value;
        }
        part.params[rated.levers.held as usize].value = s;
        Ok(())
    }
}
