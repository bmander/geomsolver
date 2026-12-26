//! `k minimizes …` and `k maximizes …` (#121, #144), lowered: one `Stationary` constraint per term
//! over the statement's free curve, its integrand compiled once here so a bad one is refused where
//! it was written.  The curve's definition, pegs and free length are the sketch's
//! (`Sketch::settle_variational`), worked out once every row is stated.

use super::resolve::Resolver;
use super::{Code, Diag, Made, Severity, SourceMap};
use crate::constraints::{Arg, CKind, Constraint};
use crate::ir::Statement;
use crate::model::{EntKind, Sketch};
use crate::syntax::Minimize;

pub(super) fn state(
    sk: &mut Sketch,
    res: &Resolver,
    m: &Minimize,
    st: &Statement,
    map: &mut SourceMap,
    diags: &mut Vec<Diag>,
) {
    let err = |code: Code, span, message: String| Diag::within(code, span, st.id, message);
    let Some(e) = res.entity(sk, &m.curve) else {
        diags.push(err(Code::E101, m.curve.span, format!("`{}` names nothing", m.curve.root.text)));
        return;
    };
    // one in space is named as the curve traced there (#138)
    let hung = sk.hung_curve(e);
    let e = hung.map_or(e, |i| crate::model::EntRef::new(EntKind::Curve, i));
    if !(e.kind == EntKind::Curve && sk.curve_extremal(e.i())) {
        let what = if e.kind == EntKind::Curve { "a curve of its own definition".to_string() } else { e.kind.a().to_string() };
        diags.push(err(
            Code::E040,
            m.curve.span,
            format!(
                "an energy states the shape of a free curve, `{} := curve(a, b)`, and `{}` is {what}",
                m.curve.root.text, m.curve.root.text,
            ),
        ));
        return;
    }
    let mut degree = None;
    for t in &m.terms {
        if let Some(why) = crate::variational::unbound(&t.body, sk.units, hung.is_some()) {
            diags.push(err(Code::E101, t.body_span, why.into()));
            continue;
        }
        let d = match crate::variational::integrand(&t.body, sk.units, hung.is_some()) {
            Ok(d) => d,
            Err(why) => {
                diags.push(err(Code::E103, t.body_span, why));
                continue;
            }
        };
        if degree.is_some_and(|was| was != d) {
            diags.push(err(
                Code::E103,
                t.span,
                "the terms of one energy are of one dimension: this one is not the first's".into(),
            ));
            continue;
        }
        degree = Some(d);
        let c = Constraint::new(
            CKind::Stationary,
            vec![
                Arg::Ent(e),
                Arg::Num(t.coef),
                Arg::Str(t.body.clone()),
                Arg::Int(d as i64),
                Arg::Bool(m.maximize),
            ],
        );
        let id = sk.add_quiet(c);
        map.record(st, Made::Con(id));
    }
}

/// The energies brought into step once every row is stated, each refusal said at the statement
/// the refused row came from.
///
/// **Nothing is settled in a document already refused.**  A curve's shape is a boundary-value
/// problem, solved, and searched for over its length where nothing holds one; in a drawing that
/// is not the one its text means the search may be hopeless — `fisheye.sv` without its `use std`
/// was over two minutes finding that its ray, no longer in a plane, settles nowhere — and what it
/// finds nobody reads, since no such document is solved.
pub(super) fn settle(sk: &mut Sketch, map: &SourceMap, diags: &mut Vec<Diag>) {
    if diags.iter().any(|d| d.severity() == Severity::Error) {
        return;
    }
    for (id, why) in sk.settle_variational() {
        let site = map.site_of_constraint(id);
        diags.push(Diag::new(
            Code::E040,
            site.map(|s| s.span).unwrap_or_default(),
            site.map(|s| s.stmt),
            why,
        ));
    }
    // a free curve whose length nothing holds and settles nowhere: said where its energy is
    for i in sk.seed_extremals() {
        let Some(lead) = sk.energy_of(i).and_then(|e| e.leader()) else { continue };
        let Some(site) = map.site_of_constraint(lead) else { continue };
        let e = named(sk, i);
        let name = map.name_of(e).cloned().unwrap_or_else(|| "the curve".into());
        diags.push(Diag::within(
            Code::W114,
            site.span,
            site.stmt,
            format!(
                "nothing holds `{name}`'s length and no length makes its energy stationary: state its \
                 length, or something that fixes it (a point it passes, a line it touches)"
            ),
        ));
    }
    // a free curve whose shape nothing states
    for i in 0..sk.curves.len() {
        if !sk.curve_extremal(i) || sk.energy_of(i).is_some() {
            continue;
        }
        let e = named(sk, i);
        let Some(site) = map.site_of(e) else { continue };
        let name = map.name_of(e).cloned().unwrap_or_else(|| "the curve".into());
        let up = if sk.hung(i).is_some() { "p.z" } else { "p.y" };
        diags.push(Diag::within(
            Code::E040,
            site.span,
            site.stmt,
            format!(
                "`{name}` is a free curve, and no energy states its shape: say what it is, \
                 `{name} minimizes integral({up} over p)`"
            ),
        ));
    }
}

/// Free curve `i` as the document names it: the curve traced in space it is read as, where it
/// stands there (#138).
fn named(sk: &Sketch, i: usize) -> crate::model::EntRef {
    match sk.hung(i) {
        Some(t) => crate::model::EntRef::new(EntKind::Traced, t),
        None => crate::model::EntRef::new(EntKind::Curve, i),
    }
}
