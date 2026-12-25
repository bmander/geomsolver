//! **A point carried by a frame the drawing moves** (#398 F): `y coincident x at(under: f) τ`,
//! `f` placed by relations on geometry a declared parameter `t` moves (`coupler :=
//! std.Turned(b, c)`), so that where it stands at `τ` is the drawing's own solve there.
//!
//! A joint's carried point is a row over the joint's axis (`CKind::CarriedPoint`); this one is
//! written out in what a followed drawing already holds a relation by:
//!
//! * *a twin of `x` drawn in the frame* (`Sketch::draw_held`), three numbers along the frame's
//!   axes, tied to `x` where the drawing stands.  The frame holds it as it holds a body placed
//!   under it, so carried it is `x ↦ R(τ) R⁻¹ (x − o) + c(τ)`, the pose `motion::Track` gives;
//! * *its trace as `t` runs*, lowered to a traced body (`followed::lower`) whose columns are the
//!   drawing's free values and the twin's three numbers: what does not run;
//! * *a point on that trace*, at `τ` or wherever the relation puts it, which the relation is then
//!   stated of: in space three rows, and at a stated roll of a point drawn in a view that view's
//!   two (`level` along each of its axes), as a joint's carried point is (`CarriedPointIn`).
//!
//! None of the three is declared or drawn (`Sketch::carried_owned`).

use super::elaborate::Elab;
use super::source_map::Made;
use crate::constraints::{Arg as CArg, CKind, Constraint};
use crate::ir::{Relation, Statement};
use crate::model::{EntKind, EntRef, MotionDef, Sketch};
use crate::syntax::{Arg, Name, OpArg, Ref, RelationForm, Span};
use crate::units::Dim;
use super::{Code, Diag};

/// What a relation carries: the frame and the parameter that moves it, and the point.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Carry {
    frame: u32,
    over: String,
    point: EntRef,
}

/// What relation `r` carries, where it is a point read under a frame the drawing moves; `None`
/// for any other, a reading that is refused among them (`relations::carried_motion` says why).
pub(super) fn carry(cx: &mut Elab<'_>, r: &Relation, st: &Statement) -> Option<Carry> {
    let w = r.form.written().filter(|w| w.word.text == "coincident" && w.ops.len() == 2)?;
    if w.args.iter().any(|a| matches!(a, OpArg::Over { .. })
        || matches!(a, OpArg::Named(n, _) if n.text == "seen_from")) {
        return None;
    }
    let under = w.args.iter().find_map(|a| match a {
        OpArg::Named(n, Arg::Ref(f)) if n.text == "under" => Some(f),
        _ => None,
    })?;
    let point = |o: &Ref| cx.res.entity(&cx.sk, o).filter(|e| e.kind == EntKind::Point);
    let (Some(_), Some(x)) = (point(&w.ops[0]), point(&w.ops[1])) else { return None };
    if super::motions::under_riding(&cx.sk, &cx.res, x).is_some() {
        return None;
    }
    let sole = super::motions::sole(&cx.sk, &cx.map, st)?;
    let m = super::motions::reading(&mut cx.sk, &cx.res, under, Default::default(), Some(&sole)).ok()?;
    match &cx.sk.motions[m].def {
        MotionDef::Followed { frame, over } =>
            Some(Carry { frame: *frame, over: over.clone(), point: x }),
        _ => None,
    }
}

/// The twin of what `c` carries and its trace, minted, where the drawing stands: the curve.
pub(super) fn trace(cx: &mut Elab<'_>, c: &Carry) -> usize {
    let sk = &mut cx.sk;
    let at = sk.chart_coords(c.frame as usize, sk.world_point(c.point.i()));
    let name = format!("{}#held{}", sk.point_label(c.point.i()), sk.curves.len());
    let p = sk.draw_held(at, c.frame as usize, &name);
    let running = sk.parameters[&c.over].clone();
    let def = super::curves::followed_def(sk, &running, &c.over);
    let over = crate::model::Running::new(&c.over, running.dim, running.from, running.to);
    sk.curves.push(super::curves::followed_curve(def, EntRef::point(p), over, Default::default()));
    sk.curves.len() - 1
}

/// Why the relation carrying `c` is refused, `why` its trace could not be lowered.
pub(super) fn refusal(cx: &Elab<'_>, c: &Carry, why: &str) -> String {
    let name = |e| super::motions::name_of(&cx.res, e);
    format!("`{}` carries `{}` as `{}` runs, and the solve cannot hold to it: {why}",
            name(EntRef::frame(c.frame as usize)), name(c.point), c.over)
}

/// The twin tied to the point it is of, once every followed point is lowered: a row of the drawing
/// where it stands, and none of what a trace moves by.
pub(super) fn tie(cx: &mut Elab<'_>, c: &Carry, traced: usize, st: &Statement) {
    let Some(twin) = cx.sk.traced[traced].held().map(EntRef::point) else { return };
    let row = Constraint::new(CKind::Coincident3, vec![CArg::Ent(twin), CArg::Ent(c.point)]);
    let id = cx.sk.add_quiet(row);
    cx.map.record(st, Made::Con(id));
}

/// The roll `text` states, an instant of the parameter `over`, as the trace's own: its number, or
/// the unknown it is written over (`at(under: f) θ`), which every contact so stated shares.
fn roll(sk: &Sketch, text: &str, over: &str, span: Span) -> Result<Arg, String> {
    let said = |m: String| format!("`{}`: {m}", text.trim());
    let ast = crate::expr::parse_in(text.trim(), sk.units).map_err(said)?.body;
    let names = crate::expr::declared_reads(&ast, |_| false, &sk.declared);
    let a = crate::expr::eval(&ast, &names).map_err(|e| said(e.to_string()))?;
    a.dim.require(Dim::ANGLE, over).map_err(said)?;
    let a = a.as_dim(Dim::ANGLE);
    Ok(match (a.number(), a.free) {
        (Some(value), _) => Arg::Seed { value, pinned: true },
        (None, Some(name)) => {
            let seed = sk.declared.get(&name).and_then(|d| d.seed);
            Arg::Tie { name, seed, m: a.m, c: a.c, span }
        }
        (None, None) => return Err(said("an instant is a finite number".into())),
    })
}

/// **The relation `r` stated of what `c` carries**: the point on its trace `traced`, minted there at
/// the relation's roll, and the relations it comes to between `r`'s own point and that one.
pub(super) fn stated(cx: &mut Elab<'_>, r: &Relation, c: &Carry, traced: EntRef,
                     st: &Statement) -> Vec<Relation> {
    let Some(w) = r.form.written() else { return Vec::new() };
    let Some(y) = cx.res.entity(&cx.sk, &w.ops[0]) else { return Vec::new() };
    let at = cx.sk.world_point(y.i());
    let key = format!("#carried{}", cx.sk.points.len());
    let q = cx.sk.point3(at, false, &key);
    cx.map.record(st, Made::Ent(EntRef::point(q)));
    let mut bind = |key: String, e: EntRef| {
        cx.res.of.insert(key.clone(), e);
        Ref { root: Name { text: key, span: w.span }, path: Vec::new(), span: w.span }
    };
    let on = bind(key, EntRef::point(q));
    let along = bind(format!("#trace{}", traced.i()), traced);
    // the point on the trace, at the roll the relation states: `at(under: f) τ` as `t == τ`
    let mut held = w.clone();
    held.ops = vec![on.clone(), along];
    held.args.retain(|a| !matches!(a, OpArg::Named(n, _) if n.text == "under"));
    let mut stated_roll = false;
    for a in &mut held.args {
        let OpArg::Dim(text, span) = a else { continue };
        stated_roll = true;
        match roll(&cx.sk, text, &c.over, *span) {
            Ok(arg) => *a = OpArg::Slot { key: Name { text: "t".into(), span: *span }, arg },
            Err(m) => {
                cx.diags.push(Diag::within(Code::E103, *span, st.id, m));
                return Vec::new();
            }
        }
    }
    // past the parameter's interval the drawing is not followed, and a solid placed there is
    // refused alike
    let over = &cx.sk.parameters[&c.over];
    let past = held.args.iter().find_map(|a| match a {
        OpArg::Slot { arg: Arg::Seed { value, pinned: true }, .. }
            if !(over.from..=over.to).contains(value) => Some(*value),
        _ => None,
    });
    if let Some(t) = past {
        let f = super::motions::name_of(&cx.res, EntRef::frame(c.frame as usize));
        let why = crate::motion::past(&f, over, over.to, t);
        cx.diags.push(Diag::within(Code::E080, w.span, st.id, why));
        return Vec::new();
    }
    let of = |form, claim| Relation { form: RelationForm::Written(form), claim, ..r.clone() };
    let mut out = vec![of(held, false)];
    // and the relation's own point at it: in the view it is drawn in at a stated roll, by its two
    // numbers there; else in space
    let plane = cx.sk.plane_of(y.i()).filter(|_| stated_roll)
        .and_then(|f| cx.sk.frames[f].chart.as_ref()).map(|c| [c.u, c.v]);
    let Some(axes) = plane else {
        let mut own = w.clone();
        own.args.clear();
        own.ops = vec![w.ops[0].clone(), on];
        out.push(of(own, r.claim));
        return out;
    };
    for a in axes {
        let mut row = Constraint::level(EntRef::point(q), y, EntRef::axis(a as usize));
        row.claim = r.claim;
        row.class = r.class.clone();
        let id = cx.sk.add_quiet(row);
        cx.map.record(st, Made::Con(id));
    }
    out
}
