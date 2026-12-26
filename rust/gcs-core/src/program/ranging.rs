//! **A bound at every point of a curve, or at some** (#74): `every q in path: q distance(<= 2mm)
//! l`.  The statement binds a point, says what curve it runs along, and bounds it: the point is
//! built where the curve is drawn, its membership gives the curve and states no row, and the bound
//! carries both (`constraints::Ranged`).  The point's numbers are no unknowns of the drawing.

use std::collections::BTreeMap;

use crate::constraints::{Constraint, Ranged};
use super::{Code, Diag};
use crate::ir::{Relation, Statement};
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::{Span, StmtId};

use super::elaborate::Elab;
use super::resolve::Resolver;

/// One point a statement binds along a curve: whether every point of it is meant, where its curve
/// is written, and the curve once its membership is read.
pub(super) struct Bound {
    every: bool,
    at: (Span, StmtId),
    on: Option<EntRef>,
}

/// The points bound, by the point.
pub(super) type Ranging = BTreeMap<usize, Bound>;

/// The points the expansion says are bound along drawn curves (`Expansion::ranging`).
pub(super) fn bound(res: &Resolver, ranging: &BTreeMap<String, (bool, Span, StmtId)>) -> Ranging {
    ranging.iter()
        .filter_map(|(key, &(every, span, id))| {
            Some((res.of.get(key)?.i(), Bound { every, at: (span, id), on: None }))
        })
        .collect()
}

/// Whether `r` says what curve a bound point runs along: read here, and no row.
pub(super) fn member(cx: &mut Elab<'_>, r: &Relation, st: &Statement) -> bool {
    if cx.ranging.is_empty() {
        return false;
    }
    let Some(w) = r.form.written().filter(|w| w.word.text == "coincident") else { return false };
    let [q, on] = &w.ops[..] else { return false };
    let Some(q) = cx.res.entity(&cx.sk, q).filter(|q| q.kind == EntKind::Point) else {
        return false;
    };
    if cx.ranging.get(&q.i()).is_none_or(|b| b.on.is_some()) {
        return false;
    }
    let named = cx.res.entity(&cx.sk, on);
    let why = match named {
        Some(e) if e.kind.runs_along() || super::relations::traced_curve(&cx.sk, e) =>
            crate::solve::ranged::unread(&cx.sk, e),
        Some(e) if e.kind == EntKind::Solid => Some("this is a solid, and one solid within another \
            is asked in a claim, `claim every q in a: q in b`".into()),
        Some(e) => Some(format!("this is {}", super::relations::said_kind(e))),
        // said where the name is read (E101)
        None => {
            cx.ranging.remove(&q.i());
            return false;
        }
    };
    match (named, why) {
        (Some(e), None) => {
            if let Some(b) = cx.ranging.get_mut(&q.i()) {
                b.on = Some(e);
            }
        }
        (_, why) => {
            // the bound it was made for is said with it, once
            cx.ranging.remove(&q.i());
            let m = format!("what holds of every point, or of some, is read along a curve — a \
                line, an arc, a circle, a spline, a curve or a trace: {}", why.unwrap_or_default());
            cx.diags.push(Diag::within(Code::E040, on.span, st.id, m));
        }
    }
    true
}

/// `c`, where it reads a point bound along a curve, made a bound along it; or why it is none.
pub(super) fn range(cx: &Elab<'_>, c: &mut Constraint) -> Result<(), String> {
    if cx.ranging.is_empty() {
        return Ok(());
    }
    // read in another plane, it is a twin of the point bound (§6.7)
    let found = c.entities().into_iter().filter(|e| e.kind == EntKind::Point)
        .find_map(|e| cx.sk.twin_group(e.i()).into_iter().find(|p| cx.ranging.contains_key(p)));
    let Some(q) = found else { return Ok(()) };
    if c.bound.is_none() {
        return Err("what holds of a curve's points is a bound, which gives a distance or an angle \
            room — `distance(<= 2mm)`, `distance(>= 2mm)`, `distance(in: (1mm, 2mm))`: an equation \
            at every point of a curve is no statement of a drawing with so many numbers, and one \
            at some point is a point drawn on it, `q coincident path`".into());
    }
    let b = &cx.ranging[&q];
    // its curve is read with the bound where the bound is stated first (`settle`)
    let on = b.on.unwrap_or(EntRef::point(q));
    c.ranged = Some(Ranged { point: EntRef::point(q), on, every: b.every });
    Ok(())
}

/// The plane curve `on` is drawn in; `None` for one in space.
fn drawn_in(sk: &Sketch, on: EntRef) -> Option<usize> {
    if on.kind == EntKind::Curve {
        return sk.curve_view(on.i());
    }
    let mut planes = sk.children(on).into_iter().filter(|e| e.kind == EntKind::Point)
        .map(|p| sk.plane_of(p.i()));
    let first = planes.next()?;
    first.filter(|_| planes.all(|p| p == first))
}

/// Once every statement is read: each bound given its curve, and the bound points' numbers held.
pub(super) fn settle(cx: &mut Elab<'_>) {
    for (&q, b) in &cx.ranging {
        for i in cx.sk.own_params(EntRef::point(q)) {
            cx.sk.params[i as usize].fixed = true;
        }
        let stated = |c: &Constraint| c.ranged.is_some_and(|r| r.point == EntRef::point(q));
        // a point of a block is one of the block's plane, and stands on no curve that leaves it
        let flat = cx.sk.plane_of(q);
        let off = b.on.filter(|&on| flat.is_some() && drawn_in(&cx.sk, on) != flat);
        if let (Some(_), Some(p)) = (off, flat) {
            let plane = cx.sk.plane_name(p);
            cx.diags.push(Diag::within(Code::E040, b.at.0, b.at.1, format!(
                "this curve is not drawn in `{plane}`, whose block the statement is written in, so \
                 its points are not the block's: write the statement outside `in {plane} {{ … }}`, \
                 or in the curve's own")));
        }
        match b.on.filter(|_| off.is_none()) {
            Some(on) => {
                for r in cx.sk.constraints.iter_mut().filter(|c| stated(c))
                    .filter_map(|c| c.ranged.as_mut()) {
                    r.on = on;
                }
            }
            None => {
                // one refused in `member` is said there and is here no more: this is no curve, a set
                // whose own statements took the membership
                if off.is_none() {
                    cx.diags.push(Diag::within(Code::E040, b.at.0, b.at.1, "what holds of every \
                        point, or of some, is read along a curve — a line, an arc, a circle, a \
                        spline, a curve or a trace: this is a set, or what is in one".into()));
                }
                cx.sk.constraints.retain(|c| !stated(c));
            }
        }
    }
}
