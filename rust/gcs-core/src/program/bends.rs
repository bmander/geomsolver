//! **A walk's seeds carry across its fillets** (#338): where a walk of steps (#330) turns through
//! an arc touching the run before it and the run after it, `step(dv: a) (ab := line) -> tangent ->
//! radius(r) (f := arc(…)) -> tangent -> step(u: s) (cd := line)` or a corner round's
//! `-> round(r: r) step(u: s) (cd := line)`, the arc's far end follows from what is stated: where
//! the run before it ends and which way that run goes, the radius, the arc's turn, and which way
//! the run after it goes, which its step says.  So the end, the centre and the radius start
//! there, and the walk goes on from the end — where it stopped before, the step after an arc
//! starting from a scattered point.
//!
//! Which way the run after it goes is its step's: a step keeping one ordinate runs along the
//! other, toward the station it names or by the sign of the run it states, and one stating both
//! from the line's start runs along the two.  The turn is the arc's, `sense: cw` read; a round's
//! is whichever is less than a half turn, a round lying inside its corner.  Where a station can
//! be reached either way the smaller turn is taken.  A step that says neither (both ordinates
//! stations), a radius reading an unknown and an arc touching a curve leave the end where it was.

use super::entities::Seeds;
use crate::constraints::{Arg, CKind, Constraint, OrdinateForm as F};
use crate::model::{EntKind, EntRef, Sketch};
use std::collections::{BTreeMap, BTreeSet};

/// An arc the walk turns through: the run it leaves, the one it enters, and the arc's end there.
pub(super) struct Bend {
    arc: usize,
    /// The run before it, and the point the two share.
    from: usize,
    start: usize,
    /// The point the run after it starts at.
    end: usize,
    /// Counter-clockwise from `start` (1), clockwise (-1), or a round's: either.
    turn: Option<f64>,
    radius: f64,
    along: Along,
}

/// What the step after the arc says of the way its run goes.
enum Along {
    /// Both components, from the run's start.
    Run((f64, f64)),
    /// Along one axis of the page, the way a run is signed.
    Signed(usize, f64),
    /// Along one axis, toward the station its constraint states.
    Toward(usize, usize),
}

/// The page's axis an ordinate or a level is along, where it is one of the page's.
fn axis_of(c: &Constraint) -> Option<usize> {
    let form = match c.kind.form_slot().and_then(|k| c.args.get(k)) {
        Some(Arg::Int(f)) => F::from_int(*f),
        _ => return None,
    };
    match form {
        F::PageU | F::CoordU => Some(0),
        F::PageV | F::CoordV => Some(1),
        _ => None,
    }
}

/// Where a step's row puts its end along its axis: `None` where its number reads an unknown.
pub(super) fn station(sk: &Sketch, c: &Constraint) -> Option<(usize, f64)> {
    let axis = axis_of(c)?;
    let at = sk.point_xy(c.args.first()?.ent().i());
    let from = [at.0, at.1][axis];
    if c.kind == CKind::Level {
        return Some((axis, from));
    }
    let d = number(sk, c.args.get(3)?)?;
    Some((axis, match c.kind.form_slot().and_then(|k| c.args.get(k)) {
        Some(Arg::Int(f)) if matches!(F::from_int(*f), F::CoordU | F::CoordV) => d,
        _ => from + d,
    }))
}

/// A number as stated.  One the flattener left naming something reads an unknown, which has no
/// place to start from yet: walked at its provisional zero, the line would start collapsed onto
/// its own start, a stationary point of every direction read off it.
fn number(sk: &Sketch, a: &Arg) -> Option<f64> {
    if let Arg::Expr(x) = a {
        let p = crate::expr::parse_in(&x.text, sk.units).ok()?;
        if !p.body.deps().is_empty() {
            return None;
        }
    }
    Some(a.value(sk))
}

/// Every bend of the walk `steps` (indices of the steps' rows) whose far end nothing seeded, by
/// that end.  `rounds`: the arcs that are corner rounds.
pub(super) fn bends(sk: &Sketch, steps: &[usize], scattered: &BTreeSet<usize>,
                    rounds: &BTreeSet<usize>) -> BTreeMap<usize, Bend> {
    // the runs each arc touches
    let mut touching: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for c in &sk.constraints {
        if c.claim || !matches!(c.kind, CKind::TangentArcLine | CKind::TangentLineCircleAt
            | CKind::TangentLineCircle | CKind::TangentCircleAt) {
            continue;
        }
        let of = |kind: EntKind| c.args.iter().find_map(|a| match a {
            Arg::Ent(e) if e.kind == kind => Some(e.i()),
            _ => None,
        });
        if let (Some(arc), Some(line)) = (of(EntKind::Arc), of(EntKind::Line)) {
            touching.entry(arc).or_default().insert(line);
        }
    }
    let mut out = BTreeMap::new();
    for (&arc, lines) in &touching {
        let a = &sk.arcs[arc];
        let (s, e) = (a.start as usize, a.end as usize);
        let Some(radius) = radius_of(sk, arc) else { continue };
        for (start, end, turn) in [(s, e, 1.0), (e, s, -1.0)] {
            let from = lines.iter().copied().find(|&l| sk.lines[l].p2 as usize == start);
            let to = lines.iter().copied().find(|&l| sk.lines[l].p1 as usize == end);
            let (Some(from), Some(to)) = (from, to) else { continue };
            if !scattered.contains(&end) {
                continue;
            }
            let Some(along) = run_of(sk, steps, end, sk.lines[to].p2 as usize) else { continue };
            let turn = (!rounds.contains(&arc)).then_some(turn);
            out.insert(end, Bend { arc, from, start, end, turn, radius, along });
        }
    }
    out
}

/// The radius an arc states, where it states a number.
fn radius_of(sk: &Sketch, arc: usize) -> Option<f64> {
    let e = EntRef::arc(arc);
    let r = match sk.constraints.iter()
        .find(|c| c.kind == CKind::Radius && !c.claim && c.args[0].ent() == e) {
        Some(c) => number(sk, &c.args[1])?,
        None => {
            let p = &sk.params[sk.arcs[arc].radius as usize];
            p.fixed.then_some(p.value)?
        }
    };
    (r > 0.0).then_some(r)
}

/// Which way the run from `start` to `end` goes, as its step says.
fn run_of(sk: &Sketch, steps: &[usize], start: usize, end: usize) -> Option<Along> {
    // each axis's row, and whether it is measured from the run's start
    let row = |axis: usize| steps.iter().copied().find_map(|i| {
        let c = &sk.constraints[i];
        let (p, q) = (c.args.first()?.ent(), c.args.get(1)?.ent());
        (q == EntRef::point(end) && axis_of(c) == Some(axis))
            .then_some((i, p == EntRef::point(start)))
    });
    let (u, v) = (row(0)?, row(1)?);
    let kept = |(i, own): (usize, bool)| own && sk.constraints[i].kind == CKind::Level;
    let run = |i: usize| number(sk, sk.constraints[i].args.get(3)?);
    match (kept(u), kept(v)) {
        (true, true) => None,
        (false, false) => (u.1 && v.1).then(|| Some(Along::Run((run(u.0)?, run(v.0)?))))?,
        (true, false) | (false, true) => {
            let (axis, (i, own)) = if kept(u) { (1, v) } else { (0, u) };
            Some(if own { Along::Signed(axis, run(i)?) } else { Along::Toward(axis, i) })
        }
    }
}

impl Bend {
    /// The point the walk reaches it at.
    pub(super) fn start(&self) -> usize {
        self.start
    }

    /// The end, the centre and the radius put where the walk so far has them.
    pub(super) fn place(&self, sk: &mut Sketch, seeds: &Seeds<'_>, scattered: &BTreeSet<usize>) {
        let (far, s) = (sk.point_xy(sk.lines[self.from].p1 as usize), sk.point_xy(self.start));
        let unit = |(x, y): (f64, f64)| {
            let n = x.hypot(y);
            (n > 1e-12).then(|| (x / n, y / n))
        };
        let Some(a) = unit((s.0 - far.0, s.1 - far.1)) else { return };
        // each way the run after it may go, with the station it is to reach
        let on = |axis: usize, sign: f64| if axis == 0 { (sign, 0.0) } else { (0.0, sign) };
        let (ways, reach) = match self.along {
            Along::Run(d) => (unit(d).into_iter().collect(), None),
            Along::Signed(axis, d) if d != 0.0 => (vec![on(axis, d.signum())], None),
            Along::Signed(..) => return,
            Along::Toward(axis, row) => {
                let Some((_, to)) = station(sk, &sk.constraints[row]) else { return };
                (vec![on(axis, 1.0), on(axis, -1.0)], Some((axis, to)))
            }
        };
        let r = self.radius;
        let mut best: Option<(f64, (f64, f64), (f64, f64))> = None;
        for turn in self.turn.map_or(vec![1.0, -1.0], |t| vec![t]) {
            for &b in &ways {
                let (cross, dot) = (a.0 * b.1 - a.1 * b.0, a.0 * b.0 + a.1 * b.1);
                let by = (turn * cross).atan2(dot).rem_euclid(std::f64::consts::TAU);
                // straight on, or, of a round, a half turn or more: no corner to round
                let half = std::f64::consts::PI;
                let most = if self.turn.is_none() { half } else { 2.0 * half };
                if by < 1e-9 || by > most - 1e-9 {
                    continue;
                }
                let c = (s.0 - turn * r * a.1, s.1 + turn * r * a.0);
                let e = (c.0 + turn * r * b.1, c.1 - turn * r * b.0);
                let ahead = reach.is_none_or(|(axis, to)| {
                    (to - [e.0, e.1][axis]) * [b.0, b.1][axis] > 0.0
                });
                if ahead && best.is_none_or(|(t, ..)| by < t) {
                    best = Some((by, e, c));
                }
            }
        }
        let Some((_, e, c)) = best else { return };
        let centre = sk.arcs[self.arc].center as usize;
        for (p, at) in [(self.end, e), (centre, c)] {
            if scattered.contains(&p) {
                for (q, v) in sk.point_params(p).into_iter().zip([at.0, at.1]) {
                    seeds.write(sk, q, v);
                }
            }
        }
        seeds.write(sk, sk.arcs[self.arc].radius, r);
    }
}
