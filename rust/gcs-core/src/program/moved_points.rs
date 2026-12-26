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
//!
//! **Through several frames** — one riding on a frame the drawing moves, `under: wheel` with
//! `in coupler { wheel := frame … }`, or a carried point seen from another that moves,
//! `seen_from: g` — the reading is `g(τ)⁻¹·f(τ)·x`, each a path of legs (`motions::legs_of`), and
//! the point goes a leg at a time (`Plan`): a run of joints a joint's carried point, a frame the
//! drawing moves the three things above, and one undone the same with the places changed about —
//! what it carries to where the leg starts is where the leg ends.

use super::elaborate::Elab;
use super::source_map::Made;
use crate::constraints::{Arg as CArg, CKind, Constraint};
use crate::ir::{Relation, Statement};
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::{Arg, Name, OpArg, Ref, RelationForm, Span};
use crate::units::Dim;
use super::{Code, Diag};

/// What a frame the drawing moves carries: the frame, the parameter that moves it, and the point.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Carry {
    frame: u32,
    over: String,
    point: EntRef,
}

/// One leg a point goes: its motion's node and the places it goes from and to, or what a frame the
/// drawing moves carries and where to — `from` its point, or, `back`, the place it starts at.
#[derive(Clone, Debug)]
enum Leg {
    Joints { motion: usize, from: EntRef, to: EntRef },
    Drawn { carry: Carry, to: EntRef },
}

/// **What a relation reading a point through a frame the drawing moves comes to**: its legs in the
/// order the point goes them, and, the last of them undone, the place it ends at, which the
/// relation is then stated of.
#[derive(Clone, Debug)]
pub(super) struct Plan {
    legs: Vec<Leg>,
    end: Option<EntRef>,
}

impl Plan {
    /// What its frames the drawing moves carry, each to be traced.
    pub(super) fn carries(&self) -> impl Iterator<Item = &Carry> {
        self.legs.iter().filter_map(|l| match l {
            Leg::Drawn { carry, .. } => Some(carry),
            Leg::Joints { .. } => None,
        })
    }
}

/// What `r` reads, where it is a point read under a frame, or drawn riding, at a roll: the point,
/// what carries it (the frame `under:` names, or the point itself), and what it is seen from.
struct Read {
    y: EntRef,
    x: EntRef,
    source: EntRef,
    observer: Option<EntRef>,
}

fn read(cx: &Elab<'_>, r: &Relation) -> Option<Read> {
    let w = r.form.written().filter(|w| w.word.text == "coincident" && w.ops.len() == 2)?;
    let other = |n: &Name| [crate::syntax::DRAWN_IN, crate::syntax::SLID_ALONG]
        .contains(&n.text.as_str());
    if w.args.iter().any(|a| matches!(a, OpArg::Over { .. })
        || matches!(a, OpArg::Named(n, _) if other(n))) {
        return None;
    }
    let named = |k: &str| w.args.iter().find_map(|a| match a {
        OpArg::Named(n, Arg::Ref(f)) if n.text == k => Some(f),
        _ => None,
    });
    let point = |o: &Ref| cx.res.entity(&cx.sk, o).filter(|e| e.kind == EntKind::Point);
    let frame = |f: &Ref| cx.res.entity(&cx.sk, f).filter(|e| e.kind == EntKind::Frame);
    let (y, x) = (point(&w.ops[0])?, point(&w.ops[1])?);
    let seen = named("seen_from").map(|g| frame(g).ok_or(())).transpose().ok()?;
    match named("under") {
        Some(f) => {
            let source = frame(f)?;
            let rode = super::motions::under_riding(&cx.sk, &cx.res, x).is_some();
            (!rode).then_some(Read { y, x, source, observer: seen })
        }
        // riding, read across frames at a roll: from where the other rides, or the one named
        None => {
            let rides = |e| super::motions::carriers(&cx.sk, &cx.res, e);
            let (on, to) = (rides(x).ok()?, rides(y).ok()?);
            let apart = seen.is_some() || on != to;
            (rolled(w).is_some() && !(on.is_empty() && to.is_empty()) && apart)
                .then_some(Read { y, x, source: x, observer: Some(seen.unwrap_or(y)) })
        }
    }
}

/// The instant `w` states, or the relation owns, and whether it is stated.
fn rolled(w: &crate::syntax::Written) -> Option<bool> {
    w.args.iter().find_map(|a| match a {
        OpArg::Dim(..) => Some(true),
        OpArg::Slot { key, arg } if key.text == "t" =>
            Some(!matches!(arg, Arg::Seed { pinned: false, .. })),
        _ => None,
    })
}

/// Whether relation `r` reads a point through a frame the drawing may move as the one parameter
/// declared where it stands runs: which it moves is known once the rows are (`plan`).
pub(super) fn waits(cx: &Elab<'_>, r: &Relation, st: &Statement) -> bool {
    let Some(read) = read(cx, r) else { return false };
    let angle = |o: String| cx.sk.parameters.get(&o).is_some_and(|p| p.dim == Dim::ANGLE);
    let may = |e| super::motions::may_be_borne(&cx.sk, &cx.res, e);
    (may(read.source) || read.observer.is_some_and(may))
        && super::motions::sole(&cx.sk, &cx.map, st).is_some_and(angle)
}

/// **What `r` comes to**, the drawing's rows stated: `None` where no frame of its paths is one the
/// drawing moves, and it is stated as any relation is; why not, where it is refused.
pub(super) fn plan(cx: &mut Elab<'_>, r: &Relation, st: &Statement,
                   known: &mut super::motions::Moved)
    -> Result<Option<Plan>, String> {
    use super::motions::Leg as Of;
    if !waits(cx, r, st) {
        return Ok(None);
    }
    let (Some(read), Some(over)) = (read(cx, r), super::motions::sole(&cx.sk, &cx.map, st)) else {
        return Ok(None);
    };
    let source = super::motions::legs_of(&cx.sk, &cx.res, read.source, &over, known)?;
    let observer = match read.observer {
        Some(g) => super::motions::legs_of(&cx.sk, &cx.res, g, &over, known)?,
        None => Vec::new(),
    };
    if !source.iter().chain(&observer).any(|l| matches!(l, Of::Drawn { .. })) {
        return Ok(None);
    }
    let (source, observer) = super::motions::parted(source, observer);
    // the legs as the point goes them: the source's from the innermost out, then the observer's
    // undone from the outermost in
    let mut go: Vec<(Of, bool)> = source.into_iter().rev().map(|l| (l, false))
        .chain(observer.into_iter().map(|l| (l, true))).collect();
    if go.is_empty() {
        return Err(format!("`{}` stands still as `{}` is carried: the two ride alike",
                           super::motions::name_of(&cx.res, read.x),
                           super::motions::name_of(&cx.res, read.y)));
    }
    // each leg is read at the one instant, and one the solve finds is a joint's roll or a place
    // along one march, never two of them
    let w = r.form.written().expect("read off its written form");
    let found = rolled(w) != Some(true) || w.args.iter().any(|a| match a {
        OpArg::Dim(text, span) => matches!(roll(&cx.sk, text, &over, *span), Ok(Arg::Tie { .. })),
        OpArg::Slot { arg, .. } => matches!(arg, Arg::Tie { .. }),
        _ => false,
    });
    if go.len() > 1 && found {
        return Err(format!("the instant `{}` is carried to is left to the solve, and it is carried \
            through {} motions, each read at it: what the solve finds is an instant of one (#398) \
            — state its number, `at(…) 90deg`",
            super::motions::name_of(&cx.res, read.x), go.len()));
    }
    let mut legs = Vec::new();
    let mut at = read.x;
    let last = go.len() - 1;
    let mut end = None;
    for (k, (leg, undone)) in go.drain(..).enumerate() {
        let back = match &leg {
            Of::Drawn { back, .. } => *back != undone,
            Of::Joints(_) => false,
        };
        let to = if k == last && !back { read.y } else { place(cx, st, at) };
        legs.push(match leg {
            Of::Joints(frames) => {
                let m = super::motions::carried(&mut cx.sk, &cx.res, &frames)?.ok_or("no motion")?;
                let motion = if undone { super::motions::inverse(&mut cx.sk, m) } else { m };
                Leg::Joints { motion, from: at, to }
            }
            // what the frame carries to where the leg starts is where it ends
            Of::Drawn { frame, .. } if back =>
                Leg::Drawn { carry: Carry { frame, over: over.clone(), point: to }, to: at },
            Of::Drawn { frame, .. } =>
                Leg::Drawn { carry: Carry { frame, over: over.clone(), point: at }, to },
        });
        end = (k == last && back).then_some(to);
        at = to;
    }
    Ok(Some(Plan { legs, end }))
}

/// A place a point passes on its way, minted where `from` stands.
fn place(cx: &mut Elab<'_>, st: &Statement, from: EntRef) -> EntRef {
    let key = format!("#carried{}", cx.sk.points.len());
    let q = EntRef::point(cx.sk.point3(cx.sk.world_point(from.i()), false, &key));
    cx.map.record(st, Made::Ent(q));
    cx.res.of.insert(key, q);
    q
}

/// The twin of what `c` carries and its trace, minted, where the drawing stands: the curve.
pub(super) fn trace(cx: &mut Elab<'_>, c: &Carry) -> usize {
    let sk = &mut cx.sk;
    let at = sk.chart_coords(c.frame as usize, sk.world_point(c.point.i()));
    let name = format!("{}#held{}", sk.point_label(c.point.i()), sk.curves.len());
    let p = sk.draw_held(at, c.frame as usize, &name);
    let running = sk.parameters[&c.over].clone();
    let def = super::curves::followed_def(sk, &running, &c.over, None);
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

/// **The relations `r` comes to**, its legs in order, each frame's trace in `traced`: a run of
/// joints a joint's carried point; a frame the drawing moves a point on its trace, minted there at
/// the relation's roll, and the place the leg goes to stated at it.  The relation's own point is
/// the last stated of, which alone is claimed where the relation is.
pub(super) fn stated(cx: &mut Elab<'_>, r: &Relation, plan: &Plan,
                     traced: &std::collections::BTreeMap<Carry, usize>, st: &Statement)
    -> Vec<Relation> {
    let Some(w) = r.form.written().cloned() else { return Vec::new() };
    let mut out = Vec::new();
    let last = plan.legs.len() - 1;
    for (k, leg) in plan.legs.iter().enumerate() {
        let own = k == last && plan.end.is_none();
        match leg {
            Leg::Joints { motion, from, to } => {
                let under = bind(cx, w.span, format!("#motion{motion}"),
                                 EntRef::new(EntKind::Motion, *motion));
                let mut form = w.clone();
                form.ops = vec![operand(cx, &w, *to), operand(cx, &w, *from)];
                form.args.retain(|a| !matches!(a, OpArg::Named(..)));
                form.args.insert(0, OpArg::Named(Name { text: "under".into(), span: w.span },
                                                 Arg::Ref(under)));
                out.push(Relation { form: RelationForm::Written(form), claim: own && r.claim,
                                    ..r.clone() });
            }
            Leg::Drawn { carry, to } => {
                let Some(q) = on_trace(cx, r, &w, carry, traced[carry], &mut out, st) else {
                    return Vec::new();
                };
                match own {
                    true => land(cx, r, &w, *to, q, &mut out, st),
                    false => out.push(meet(cx, r, &w, *to, q, false)),
                }
            }
        }
    }
    if let Some(end) = plan.end {
        let y = cx.res.entity(&cx.sk, &w.ops[0]).expect("read off the relation");
        land(cx, r, &w, y, end, &mut out, st);
    }
    out
}

/// `key` naming `e` in what is stated.
fn bind(cx: &mut Elab<'_>, span: Span, key: String, e: EntRef) -> Ref {
    cx.res.of.insert(key.clone(), e);
    Ref { root: Name { text: key, span }, path: Vec::new(), span }
}

/// The point `p` as an operand: the relation's own as it wrote it, or a place minted on the way.
fn operand(cx: &mut Elab<'_>, w: &crate::syntax::Written, p: EntRef) -> Ref {
    let wrote = w.ops.iter().find(|o| cx.res.entity(&cx.sk, o) == Some(p)).cloned();
    wrote.unwrap_or_else(|| bind(cx, w.span, format!("#carried{}", p.i()), p))
}

/// `a` where `b` is, in space.
fn meet(cx: &mut Elab<'_>, r: &Relation, w: &crate::syntax::Written, a: EntRef, b: EntRef,
        claim: bool) -> Relation {
    let mut own = w.clone();
    own.args.clear();
    own.ops = vec![operand(cx, w, a), operand(cx, w, b)];
    Relation { form: RelationForm::Written(own), claim, ..r.clone() }
}

/// The point on the trace `traced` of what `c` carries, minted at the roll `w` states or finds, and
/// the relation holding it there; `None` where the roll is refused, said here.
fn on_trace(cx: &mut Elab<'_>, r: &Relation, w: &crate::syntax::Written, c: &Carry, traced: usize,
            out: &mut Vec<Relation>, st: &Statement) -> Option<EntRef> {
    let y = cx.res.entity(&cx.sk, &w.ops[0])?;
    let q = place(cx, st, y);
    let on = operand(cx, w, q);
    let along = bind(cx, w.span, format!("#trace{traced}"), EntRef::new(EntKind::Traced, traced));
    // the point on the trace, at the roll the relation states: `at(under: f) τ` as `t == τ`
    let mut held = w.clone();
    held.ops = vec![on, along];
    held.args.retain(|a| !matches!(a, OpArg::Named(..)));
    for a in &mut held.args {
        let OpArg::Dim(text, span) = a else { continue };
        match roll(&cx.sk, text, &c.over, *span) {
            Ok(arg) => *a = OpArg::Slot { key: Name { text: "t".into(), span: *span }, arg },
            Err(m) => {
                cx.diags.push(Diag::within(Code::E103, *span, st.id, m));
                return None;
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
        return None;
    }
    out.push(Relation { form: RelationForm::Written(held), claim: false, ..r.clone() });
    Some(q)
}

/// **The relation's own point `y` at `q`**: in the view it is drawn in at a stated roll, by its two
/// numbers there; else in space.
fn land(cx: &mut Elab<'_>, r: &Relation, w: &crate::syntax::Written, y: EntRef, q: EntRef,
        out: &mut Vec<Relation>, st: &Statement) {
    let stated = w.args.iter().any(|a| matches!(a, OpArg::Dim(..)));
    let plane = cx.sk.plane_of(y.i()).filter(|_| stated)
        .and_then(|f| cx.sk.frames[f].chart.as_ref()).map(|c| [c.u, c.v]);
    let Some(axes) = plane else {
        out.push(meet(cx, r, w, y, q, r.claim));
        return;
    };
    for a in axes {
        let mut row = Constraint::level(q, y, EntRef::axis(a as usize));
        row.claim = r.claim;
        row.class = r.class.clone();
        let id = cx.sk.add_quiet(row);
        cx.map.record(st, Made::Con(id));
    }
}
