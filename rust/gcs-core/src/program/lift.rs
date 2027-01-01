//! Convert a sketch back to Solvent syntax and text.

use super::plane_of_entity;
use crate::constraints::{Arg as CArg, CKind, Constraint, SpecKind};
use crate::model::{EntKind, EntRef, Field, Sketch};
use crate::syntax::{
    is_name, num, Arg, Decl, DeclName, Input, Kid, Name, ParamDecl, Program, Ref, Relation, Span,
    StmtKind, Ty,
};
use crate::{curve, decompose, expr};
use std::collections::{BTreeMap, BTreeSet};

/// What a lifted program calls an entity: its own name, except a plane's origin and its normal,
/// which are the plane's — `v0.origin`, `v0.normal` — since the plane mints them.
fn name(sk: &Sketch, e: EntRef) -> String {
    if e.kind == EntKind::Point {
        if let Some(i) = sk.plane_of_origin(e.i()) {
            return format!("{}.origin", crate::syntax::entity_name(EntRef::frame(i)));
        }
        // a twin is its point, drawn in a further plane: written by the point's name (§6.7)
        if let Some(p) = twin_of(sk, e.i()) {
            return crate::syntax::entity_name(EntRef::point(p));
        }
    }
    // a plane's normal is the plane's, minted where it is read: `v0.normal`
    if e.kind == EntKind::Axis {
        if let Some(i) = sk.normal_of(e.i()) {
            return format!("{}.{}", crate::syntax::entity_name(EntRef::frame(i)), super::NORMAL);
        }
    }
    // an axis or a line turned round, by the sign it is read with (#1897)
    if let Some(of) = sk.opposite_of(e) {
        return format!("-{}", name(sk, of));
    }
    crate::syntax::entity_name(e)
}

/// The point `t` is a twin of, where it is one (`Sketch::twins`).
fn twin_of(sk: &Sketch, t: usize) -> Option<usize> {
    sk.twins.iter().find(|(_, ts)| ts.contains(&t)).map(|(&p, _)| p)
}

/// The canonical program for a sketch.
///
/// Every `.json` document ever saved becomes a program through this, which is the whole of the
/// migration — and, while the parser is still being written, the whole of the bootstrap: a panel
/// can show a program before anything can read one back.
pub fn to_program(sk: &Sketch) -> Program {
    // a point of a 2D sketch — a plane-less sketch built in code or read from an older document
    // — has no place a document can write but a plane: it is drawn in a front plane of its own
    let flat: Vec<usize> = (0..sk.points.len())
        .filter(|&i| sk.points[i].plane.is_none() && sk.points[i].z.is_none())
        .collect();
    let owned;
    let sk = if flat.is_empty() {
        sk
    } else {
        let mut s = sk.clone();
        let front = s.fixed_plane(crate::plane::Basis::page(), "front");
        for p in flat {
            s.set_plane(p, Some(front));
        }
        owned = s;
        &owned
    };
    let mut p = Program::new();
    // what its numbers are in, first: every number after it is read in them (spec §3.3.2)
    if let Some(n) = sk.units.stated() {
        p.push(StmtKind::Unit(Name::new(n)));
    }
    // the unknowns its dimensions and contacts read, declared, each seeded where it stands, under
    // a name a program can declare
    let names = declarable(sk);
    for st in unknowns(sk, &names) {
        p.push(st);
    }
    // the materials it states (#510 P3), under a name a program can declare
    for st in materials(sk, &names) {
        p.push(st);
    }
    // what an arc or a circle over points in space is drawn over is its own, and written in it
    // (#363 S6): declared nowhere and held by no `fix`
    // — and what a point a moving frame carries is written over (#398 F), and the surface a face
    // family's side is read as (#1576)
    let rounds: std::collections::BTreeSet<_> = sk.round_owned().into_iter()
        .chain(sk.carried_owned()).chain(sk.swept_owned()).collect();
    // a plane's origin is the plane's own, minted with it and never declared apart — minted with
    // the points, in statement order, so the plane is written where its origin stands among them
    let ranging: BTreeSet<EntRef> =
        sk.constraints.iter().filter_map(|c| c.ranged).map(|r| r.point).collect();
    for e in sk.primitives().into_iter().filter(|e| !rounds.contains(e) && !ranging.contains(e)) {
        match e.kind {
            EntKind::Frame => continue,
            // and a normal by a statement reading it, never declared
            EntKind::Axis if sk.normal_of(e.i()).is_some() => continue,
            // nor one turned round, or a line so (#1897)
            EntKind::Axis | EntKind::Line if sk.opposite_of(e).is_some() => continue,
            // a twin is said by its point's `in` (§6.7)
            EntKind::Point if twin_of(sk, e.i()).is_some() => continue,
            EntKind::Point => match sk.plane_of_origin(e.i()).or_else(|| spatial_origin(sk, e.i())) {
                Some(pl) => p.push(StmtKind::Decl(lift_decl(sk, EntRef::frame(pl)))),
                None => p.push(StmtKind::Decl(lift_decl(sk, e))),
            },
            _ => p.push(StmtKind::Decl(lift_decl(sk, e))),
        };
    }
    // a frame declared bare owns no origin to be written beside (#383)
    for f in (0..sk.frames.len()).filter(|&f| sk.frames[f].chart.is_none()) {
        p.push(StmtKind::Decl(lift_decl(sk, EntRef::frame(f))));
    }
    // and a plane written over a drawn line says so with the axis it gave it: `r parallel l`,
    // and `p coincident r` for the end it stands on (`Chart::along`).  Where both of a plane's
    // axes stand on one point, the plane stands there by its own rows once read back.
    let along: Vec<crate::constraints::Constraint> = (0..sk.frames.len() as u32)
        .flat_map(|f| sk.rows_of(crate::model::Owner::Frame(f)))
        .filter(|c| matches!(c.kind, CKind::Parallel3 | CKind::PointOnAxis))
        .collect();
    // a set's derivative row (§6.21) is one no flat statement spells: a flat program keeps the
    // contact and the set's rows at it, and says nothing of the tangency
    let stated: Vec<&Constraint> = sk.user_constraints().into_iter()
        .filter(|c| c.along.is_none() && !c.kind.of_source()).collect();
    // a contact whose place is bounded is one statement with its bound, `p coincident(t in (0,
    // 1)) k`, which says both (#109)
    let said = |i: usize| stated.get(i + 1).is_some_and(|b| b.kind.places()
        && stated[i].kind.operator().is_some_and(|(w, _)| w == "coincident")
        && !stated[i].kind.places() && stated[i].entities() == b.entities()
        && stated[i].free.is_none());
    let whole = (0..stated.len()).filter(|&i| !said(i)).map(|i| stated[i]);
    let mut along_curves = Vec::new();
    for c in whole.chain(along.iter()) {
        if let Some(r) = c.ranged {
            along_curves.push((r, renamed(lift_relation(sk, c), &names)));
            continue;
        }
        // a least is a statement of its own, of a number declared above (§9.13)
        if let (CKind::Least, Some(CArg::Str(of))) = (c.kind, c.args.first()) {
            p.push(StmtKind::Least(Name::new(names.get(of).unwrap_or(of))));
            continue;
        }
        p.push(StmtKind::Relation(renamed(lift_relation(sk, c), &names)));
        if matches!(c.kind, CKind::RunsOn | CKind::RunsOn3 | CKind::TangentArcsAt) {
            // the walk runs on through a joint alone, which is how these print
            p.root_mut().body.last_mut().expect("just pushed").chained = crate::syntax::Chained::Joint;
        }
    }
    ranged(&mut p, sk, along_curves);
    // every held number is said, with what it is held at; a plane's origin is not, since the
    // plane holds it at its own `(0, 0)` and no `fix` says so (`holds`)
    let twin = |e: &EntRef| e.kind == EntKind::Point && twin_of(sk, e.i()).is_some();
    for e in sk.primitives().into_iter()
        .filter(|e| !twin(e) && !rounds.contains(e) && !ranging.contains(e)) {
        let held = holds(sk, e);
        if !held.is_empty() {
            p.push(StmtKind::Relation(lift_gauge(&name(sk, e), e.kind, point_len(sk, e), &held)));
        }
    }
    for (key, &v) in &sk.branches {
        p.push(match decompose::branch_key_points(key) {
            // clockwise is counter-clockwise from the second to the first (#76)
            Some([a, b, c]) => StmtKind::Relation(built(
                CKind::Ccw,
                (if v >= 0 { [a, b, c] } else { [b, a, c] }).iter()
                    .map(|&i| Some(Arg::Ref(Ref::new(name(sk, EntRef::point(i))))))
                    .collect(),
            )),
            // a key that is not a triple of points has no name to travel under; it is kept
            // verbatim so a document never silently loses one
            None => StmtKind::Branch(crate::syntax::Branch { key: key.clone(), value: v }),
        });
    }
    crate::syntax::render_flat(&mut p).expect("a lifted sketch uses the printable flat subset");
    p
}

/// `param beta: Angle hint(30)` for each unknown the document names (`Sketch::free_vars`), a
/// number a dimension reads or a place contacts share: an unknown is declared, never implied
/// (§6.3).
/// Then `param t: Angle over (0, 360)` for each parameter axis the sketch was declared with
/// (`Sketch::parameters`, #391 S1).
fn unknowns(sk: &Sketch, names: &BTreeMap<String, String>) -> Vec<StmtKind> {
    let free = sk.free_vars.iter().filter(|(_, &p)| !sk.params[p as usize].fixed).map(|(n, &p)| {
        (n, p, sk.free_dimensions.get(n).and_then(|&d| Ty::of_dim(d)).unwrap_or(Ty::Scalar))
    });
    free.map(|(name, p, ty)| {
            StmtKind::Param(ParamDecl {
                name: Name::new(names.get(name).unwrap_or(name)),
                text: String::new(),
                span: Span::default(),
                input: Some(Input {
                    ty: Some(ty),
                    seed: Some((num(sk.params[p as usize].value), Span::default())),
                    over: None,
                }),
            })
        })
        .chain(sk.parameters.values().map(|r| StmtKind::Param(ParamDecl {
            name: Name::new(names.get(&r.name).unwrap_or(&r.name)),
            text: String::new(),
            span: Span::default(),
            input: Some(Input {
                ty: Some(Ty::of_dim(r.dim).unwrap_or(Ty::Scalar)),
                seed: None,
                over: Some(crate::syntax::Over {
                    from: (num(r.from), Span::default()),
                    to: (num(r.to), Span::default()),
                    span: Span::default(),
                }),
            }),
        })))
        .collect()
}

/// `steel := material(E: 200GPa, nu: 0.3)` for each material the sketch states (#510 P3), its
/// properties in SI as Solvent writes them (`Property::source`); one inside an instance
/// (`p.steel`) under the name `declarable` gave it (`p_steel`).  A lifted program has no solids,
/// so nothing is made of one.
fn materials(sk: &Sketch, names: &BTreeMap<String, String>) -> Vec<StmtKind> {
    use crate::model::{Criterion, FAILS};
    use crate::syntax::{GroupDecl, InstArg, InstVal};
    sk.materials.values().map(|m| {
        let name = names.get(&m.name).unwrap_or(&m.name);
        let field = |label: &str, text: String| InstArg {
            label: Some(Name::new(label)),
            value: InstVal::Expr(text),
            span: Span::default(),
        };
        let mut fields: Vec<InstArg> =
            m.props.iter().map(|(p, &v)| field(p.name(), p.source(v))).collect();
        if m.fails != Criterion::default() {
            fields.push(field(FAILS, m.fails.word().into()));
        }
        let material = Some(Span::default());
        StmtKind::Group(GroupDecl { name: Name::new(name), fields, material })
    }).collect()
}

/// What a lifted program calls each unknown, each running parameter and each material whose name
/// no program can declare — an instance's (`pc.half`, `#c3.u`, `p.steel`): every character a name
/// cannot hold written `_` (`pc_half`), apart from every other's.  A name a program can declare
/// keeps itself and is not in the map.
fn declarable(sk: &Sketch) -> BTreeMap<String, String> {
    let all: Vec<&String> =
        sk.free_vars.keys().chain(sk.parameters.keys()).chain(sk.materials.keys()).collect();
    let mut taken: BTreeSet<String> =
        all.iter().filter(|n| is_name(n)).map(|n| n.to_string()).collect();
    let mut out = BTreeMap::new();
    for n in all.into_iter().filter(|n| !is_name(n)) {
        let base: String = n.chars().map(|c| if c.is_alphanumeric() { c } else { '_' }).collect();
        let name = (1..)
            .map(|k| if k == 1 { base.clone() } else { format!("{base}_{k}") })
            .find(|m| is_name(m) && !taken.contains(m))
            .expect("a suffix frees a name");
        taken.insert(name.clone());
        out.insert(n.clone(), name);
    }
    out
}

/// A lifted relation with the unknowns it reads — in a dimension's text, or as the place it
/// shares — under the names `declarable` gave them.
fn renamed(mut rel: Relation, names: &BTreeMap<String, String>) -> Relation {
    if names.is_empty() {
        return rel;
    }
    if let crate::syntax::RelationForm::Canonical { args, .. } = &mut rel.form {
        for a in args.iter_mut().flatten() {
            match a {
                Arg::Dim { text, .. } => {
                    *text = crate::flatten::substitute_with(text, |w| names.get(w).cloned());
                }
                Arg::Tie { name, .. } => {
                    if let Some(n) = names.get(name.as_str()) {
                        *name = n.clone();
                    }
                }
                _ => {}
            }
        }
    }
    rel
}

/// **The children a declaration writes** (#363 S6): an arc or a circle over points in space is
/// drawn over points of its own, each standing for the one the document wrote
/// (`Sketch::stands_for`), and is written over those.
pub(crate) fn written_children(sk: &Sketch, e: EntRef) -> Vec<EntRef> {
    let kids = sk.children(e);
    if sk.round(e).is_none() {
        return kids;
    }
    kids.into_iter()
        .map(|k| match k.kind {
            EntKind::Point => sk.stands_for(k.i() as u32).map_or(k, |p| EntRef::point(p as usize)),
            _ => k,
        })
        .collect()
}

/// **A circle's `normal:`, as written** (#363 S6): the axis or line it stands square to by name,
/// or, where the normal is its own, the seed of that axis's direction.  `None` for a circle drawn
/// in a plane and for every other kind.
fn lift_normal(sk: &Sketch, e: EntRef) -> Option<crate::syntax::Normal> {
    use crate::syntax::{KidSeed, Normal};
    let r = sk.round(e).filter(|_| e.kind == EntKind::Circle)?;
    let (n, _) = r.normal?;
    Some(match r.own {
        true => {
            let d = sk.axes[n.i()].d.map(|p| sk.seed_value(n, p));
            Normal::Seed(KidSeed { v: d, axis: true, ..KidSeed::default() })
        }
        false => Normal::Axis(Ref::new(name(sk, n))),
    })
}

pub(crate) fn lift_decl(sk: &Sketch, e: EntRef) -> Decl {
    let mut kids = written_children(sk, e);
    // a plane's origin is its own, never written: `plane(u: r0, v: r1)`
    if e.kind == EntKind::Frame {
        kids.truncate(2);
    }
    // an arc said to turn clockwise is drawn from its end, and written as it was said (#573)
    let reversed = e.kind == EntKind::Arc && sk.arc_reversed(e.i());
    if reversed {
        kids.swap(1, 2);
    }
    let mut children: Vec<Vec<Kid>> = Vec::new();
    let mut taken = 0usize;
    for (_, field) in e.kind.fields() {
        match field {
            Field::Child => {
                children.push(
                    kids.get(taken)
                        .map(|&k| vec![Kid::Ref(Ref::new(name(sk, k)))])
                        .unwrap_or_default(),
                );
                taken += 1;
            }
            Field::List => {
                children.push(
                    kids[taken..].iter().map(|&k| Kid::Ref(Ref::new(name(sk, k)))).collect(),
                );
                taken = kids.len();
            }
            Field::Scalar => {}
        }
    }
    let seed: Vec<f64> = sk.own_params(e).iter().map(|&p| sk.seed_value(e, p)).collect();
    // a knot vector prints only when it is not the one a control polygon of that length would
    // get anyway: it is document data, and most of it says nothing
    let knots = match e.kind {
        EntKind::Spline => {
            let u = &sk.splines[e.i()].knots;
            let d = curve::clamped_uniform(sk.splines[e.i()].ctrl.len());
            (u.len() != d.len() || u.iter().zip(&d).any(|(a, b)| a != b)).then(|| u.clone())
        }
        _ => None,
    };
    let weights = match e.kind {
        EntKind::Spline => sk.splines[e.i()].weights.as_ref().map(|w| {
            w.iter().map(|&value| crate::syntax::Weight { value, text: None, span: Span::default() }).collect()
        }),
        _ => None,
    };
    Decl {
        annotations: crate::semantics::Annotations { roles: sk.roles_of(e), private: false },
        kind: e.kind,
        name: DeclName::Written(Name::new(name(sk, e))),
        children,
        seed_text: vec![None; seed.len()],
        seed_spans: vec![Span::default(); seed.len()],
        hint_span: None,
        seed,
        // a free curve is the two points it runs between, `curve(a, b)`
        curve: (e.kind == EntKind::Curve && !sk.curve_extremal(e.i())).then(|| lift_curve(sk, e.i())),
        computed: None,
        knots,
        weights,
        class: Default::default(),
        class_span: Span::default(),
        seed_at: None,
        seed_names: Vec::new(),
        sweep: None, seen_from: None, angular_span: None,
        membership: lift_plane(sk, e),
        list_span: Span::default(),
        close: None,
        mint_close: None,
        through: None,
        normal: lift_normal(sk, e),
        sense: reversed.then_some(crate::syntax::Sense::Cw),
        bare: e.kind == EntKind::Frame && !sk.frames[e.i()].planar(),
        carried: None,
        material: None,
        round: None, rounded: Vec::new(),
    }
}

/// A curve as a statement spells it: an instance written in place — the component, what it was
/// given, the swept formal at the home — and the point, over the interval.  The component's
/// own text is not in the sketch, so a lifted program parses only beside it.
fn lift_curve(sk: &Sketch, i: usize) -> crate::syntax::CurveSpec {
    use crate::syntax::{CurveSpec, CurveTarget, InstArg, InstVal, Instance};
    let cv = &sk.curves[i];
    let def = &sk.curve_defs[cv.def as usize];
    // a point of the drawing followed along a declared parameter (#391 S4): the point, over the
    // stretch it is traced on
    if let (crate::model::CurveBody::Followed(_), Some(&p)) = (&def.body, cv.args.first()) {
        return CurveSpec {
            target: CurveTarget::Drawn(Ref::new(name(sk, p))),
            swept: Name::new(def.param.clone()),
            domain: (crate::syntax::num(cv.over.from), crate::syntax::num(cv.over.to)),
            second: None,
            ends: Vec::new(),
            of: None,
        };
    }
    let arg = |n: &str, v: InstVal| InstArg {
        label: Some(Name::new(n)),
        value: v,
        span: Span::default(),
    };
    let mut args: Vec<InstArg> = def
        .formals
        .iter()
        .zip(&cv.args)
        .map(|((n, _), a)| arg(n, InstVal::Ref(Ref::new(name(sk, *a)))))
        .collect();
    args.extend(
        def.values
            .iter()
            .zip(&cv.values)
            .map(|(n, v)| arg(n, InstVal::Expr(crate::syntax::num(*v)))),
    );
    if let crate::model::Home::At(u) = cv.home {
        args.push(arg(&def.param, InstVal::Expr(crate::syntax::num(u))));
    }
    CurveSpec {
        target: CurveTarget::Anon(
            Instance {
                annotations: Default::default(),
                name: Name::new("#c"),
                component: Name::new(def.component.clone()),
                args,
                span: Span::default(),
                membership: Default::default(),
                class: Default::default(),
                mirror: None,
            },
            Ref::new(def.port.clone()),
        ),
        swept: Name::new(def.param.clone()),
        domain: (crate::syntax::num(cv.over.from), crate::syntax::num(cv.over.to)),
        second: None,
        ends: Vec::new(),
        of: None,
    }
}

/// The plane an entity's points are all on, when they are all on one — the clause its
/// statement writes.  A point with none, or a line whose ends are on two planes (which no one
/// statement can say), lifts without one.
pub(crate) fn lift_plane(sk: &Sketch, e: EntRef) -> crate::syntax::Membership {
    let plane = |p: usize| Ref::new(name(sk, EntRef::frame(p)));
    // an arc or a circle over points in space is drawn in a plane of its own, and in none written
    if sk.round(e).is_some() {
        return Default::default();
    }
    match plane_of_entity(sk, e) {
        // and a point drawn in further planes names each, its twins' (§6.7)
        Some(p) if e.kind == EntKind::Point && sk.twins.contains_key(&e.i()) => {
            let also = sk.twins[&e.i()].iter().filter_map(|&t| sk.plane_of(t)).map(plane).collect();
            crate::syntax::Membership::written_on(plane(p), also, Span::default())
        }
        Some(p) => crate::syntax::Membership::lifted(plane(p)),
        None => Default::default(),
    }
}

/// The numbers of an entity's own a `fix` holds, by member and at what — written as a hint
/// writes them (`Sketch::seed_value`: a cone's half-angle in degrees).  None for a plane's
/// origin, which the plane holds at its own `(0, 0)` and no `fix` says.
pub(crate) fn holds(sk: &Sketch, e: EntRef) -> Vec<(&'static str, f64)> {
    holds_except(sk, e, &Default::default())
}

/// `holds`, leaving out the numbers in `skip`: those a statement other than the one being
/// written already holds (`SourceMap::held_within`).
pub(crate) fn holds_except(sk: &Sketch, e: EntRef, skip: &BTreeSet<u32>)
    -> Vec<(&'static str, f64)> {
    if e.kind == EntKind::Point && sk.plane_of_origin(e.i()).is_some() {
        return Vec::new();
    }
    let own = sk.own_params(e);
    // a frame's are what it has, a chart's place and a joint's numbers, each where it has one
    let frame = (e.kind == EntKind::Frame).then(|| sk.frame_members(e.i()));
    frame.as_deref().unwrap_or(e.kind.members())
        .iter()
        .zip(own.iter().copied())
        .filter(|&(_, p)| sk.params[p as usize].fixed && !skip.contains(&p))
        .map(|(n, p)| (*n, sk.seed_value(e, p)))
        .collect()
}

/// A `fix` statement, built: `fix((0, 0)) p`, `fix(x == 3) p`, `fix(r == 25) c` — the numbers it
/// holds, each vector whole where all of it is held (`point` coordinates for a point: two in a
/// plane, three in space), else by member.  What `to_program` writes for every held entity and
/// what `edit::reconcile` appends when the app holds one.
pub(crate) fn lift_gauge(name: &str, kind: EntKind, point: usize, held: &[(&str, f64)]) -> Relation {
    use crate::syntax::{Name, OpArg, Written};
    let members = kind.members();
    let given: Vec<usize> =
        held.iter().filter_map(|(m, _)| members.iter().position(|n| n == m)).collect();
    let value = |i: usize| {
        let v = held.iter().find(|(m, _)| *m == members[i]).map_or(0.0, |(_, v)| *v);
        Arg::seed(v, true)
    };
    let args = crate::syntax::said(kind, point, &given)
        .into_iter()
        .map(|s| match s {
            crate::syntax::Said::Whole(key, comps) => OpArg::Vector {
                key: (!key.is_empty()).then(|| Name::new(key)),
                parts: comps.into_iter().map(value).collect(),
                span: Span::default(),
            },
            crate::syntax::Said::One(i) => OpArg::Slot { key: Name::new(members[i]), arg: value(i) },
        })
        .collect();
    Relation::of(crate::syntax::RelationForm::Written(Written {
        word: Name::new("fix"),
        fixity: crate::constraints::Fixity::Prefix,
        ops: vec![Ref::new(name.to_string())],
        args,
        span: Span::default(),
        rates: Vec::new(),
        lowered: crate::syntax::Lowered::No,
    }))
}

/// How many coordinates a point's own vector has: two drawn in a plane, three in space.
pub(crate) fn point_len(sk: &Sketch, e: EntRef) -> usize {
    if e.kind == EntKind::Point { sk.own_params(e).len() } else { 3 }
}

/// A relation somebody built rather than wrote: the kind and its arguments, and nothing else.
fn built(kind: CKind, args: Vec<Option<Arg>>) -> Relation {
    Relation::of(crate::syntax::RelationForm::Canonical { kind, args, bound: None })
}

/// An angle in space between two lines drawn in one plane — a set's body, read in space (§6.21) —
/// said as the plane's angle turning the way the pose does: a program has no unsigned angle in a
/// plane, and written bare the plane's turns counter-clockwise, so read back the drawing would
/// move to the mirror.  `None` for any other relation.
fn in_plane_angle(sk: &Sketch, c: &Constraint) -> Option<Constraint> {
    use crate::space::{cross, dot, sub};
    let [CArg::Ent(a), CArg::Ent(b), theta] = c.args.as_slice() else { return None };
    if c.kind != CKind::Angle3 || c.bound.is_some() || [a, b].iter().any(|l| l.kind != EntKind::Line) {
        return None;
    }
    let ends = [sk.line_ends(a.i()), sk.line_ends(b.i())];
    let plane = sk.plane_of(ends[0][0])?;
    if ends.iter().flatten().any(|&p| sk.plane_of(p) != Some(plane)) {
        return None;
    }
    let run = |[p, q]: [usize; 2]| sub(sk.world_point(q), sk.world_point(p));
    let turn = dot(cross(run(ends[0]), run(ends[1])), sk.basis(plane).normal());
    let theta = match theta {
        _ if turn >= 0.0 => theta.clone(),
        CArg::Expr(e) => CArg::Expr(crate::expr::Expr { text: crate::syntax::negated(&e.text), value: -e.value, ..e.clone() }),
        n => CArg::Num(-n.num()),
    };
    Some(Constraint {
        kind: CKind::Angle,
        args: vec![CArg::Ent(*a), CArg::Ent(*b), theta],
        ..c.clone()
    })
}

/// Each bound read along a curve (#74) said as its statement, `every q in k: …`, its relation the
/// bound at its own point: what the parser makes of the text, so the statement is written in one way,
/// and of all of them at once, so each binds a point of its own (`syntax::bound_key`).
fn ranged(p: &mut Program, sk: &Sketch, along: Vec<(crate::constraints::Ranged, Relation)>) {
    let mut text = String::new();
    for (r, mut rel) in along {
        let word = if r.every { "every" } else { "some" };
        // claimed, the word stands before the quantifier (#1669)
        if std::mem::take(&mut rel.claim) {
            text += "claim ";
        }
        text += &format!("{word} {} in {}: ", name(sk, r.point), name(sk, r.on));
        if crate::syntax::write_stmt_to(&mut text, &StmtKind::Relation(rel)).is_err() {
            return;
        }
        text.push('\n');
    }
    let (made, _) = crate::syntax::parse(&text);
    let body = made.root().body.clone();
    // each id the statement was read under, and the one it is given here
    let first = p.root().body.len();
    let ids: Vec<_> = body.iter().map(|st| st.id).collect();
    for st in &body {
        p.push(st.kind.clone());
    }
    let made: Vec<_> = p.root().body[first..].iter().map(|st| st.id).collect();
    for (st, was) in p.root_mut().body[first..].iter_mut().zip(&body) {
        st.chained = match was.chained {
            crate::syntax::Chained::InPlace(host) => ids.iter().position(|&i| i == host)
                .map_or(was.chained, |k| crate::syntax::Chained::InPlace(made[k])),
            c => c,
        };
    }
}

pub(crate) fn lift_relation(sk: &Sketch, c: &Constraint) -> Relation {
    let angle = in_plane_angle(sk, c);
    let c = angle.as_ref().unwrap_or(c);
    let spec = c.kind.spec();
    let mut args: Vec<Option<Arg>> = Vec::with_capacity(spec.len());
    for (i, (_, kind)) in spec.iter().enumerate() {
        args.push(lift_arg(sk, *kind, &c.args[i]));
    }
    // a claim's block is kept by its index (#460), which the printer refuses rather than write
    // the block's statements loose, where they would restrict the drawing
    let witness = c.witness.map(crate::syntax::StmtId);
    // a contact's place bounded is written as the contact over its interval (#645, #109)
    if let (true, Some(b), Some(i)) = (c.kind.places(), c.bound, c.kind.dimension_slot()) {
        let end = |a: Option<Arg>| (a.map_or(String::new(), |a| crate::syntax::sel_text(&a)),
                                    Span::default());
        let ops = args.iter().filter_map(|a| match a {
            Some(Arg::Ref(r)) => Some(r.clone()),
            _ => None,
        }).collect();
        let hi = b.hi.map(|h| end(lift_arg(sk, c.kind.dimension_kind(), &CArg::Num(h))));
        // and a curve's place where it stands, as the contact's own statement says it
        let place = c.kind.param_slots().first().and_then(|&(k, t)| Some(crate::syntax::OpArg::Slot {
            key: crate::syntax::Name::new(t), arg: args[k].clone()? }));
        let within = crate::syntax::OpArg::Within {
            key: crate::syntax::Name::new("t"), cmp: b.cmp, lo: end(args[i].clone()), hi };
        let form = crate::syntax::RelationForm::Written(crate::syntax::Written {
            word: crate::syntax::Name::new("coincident"),
            fixity: crate::constraints::Fixity::Infix,
            ops,
            args: std::iter::once(within).chain(place).collect(),
            span: Span::default(),
            rates: Vec::new(),
            lowered: crate::syntax::Lowered::No,
        });
        return Relation { claim: c.claim, witness, ..Relation::of(form) };
    }
    let mut rel = Relation { claim: c.claim, witness, ..built(c.kind, args) };
    // a bound is said as one (§9.6), its interval's high end in the document's units
    let form = &mut rel.form;
    if let (Some(b), crate::syntax::RelationForm::Canonical { bound, .. }) = (c.bound, form) {
        let hi = b.hi.and_then(|h| lift_arg(sk, c.kind.dimension_kind(), &CArg::Num(h)));
        *bound = Some((b.cmp, hi));
    }
    // and a limit along a parameter in its block (#74), the stretch in the units it is written in
    rel.over = c.over.as_ref().map(|s| {
        let dim = sk.parameters.get(&s.name).map_or(crate::units::Dim::SCALAR, |p| p.dim);
        let end = |v: f64| Arg::Dim { text: dim.number_text(v, sk.units),
                                      span: Span::default() };
        Box::new(crate::syntax::Stretch { formal: Ref::new(s.name.as_str()), from: end(s.from),
                                          to: end(s.to), span: Span::default() })
    });
    rel
}

fn lift_arg(sk: &Sketch, kind: SpecKind, a: &CArg) -> Option<Arg> {
    Some(match a {
        CArg::Ent(e) => Arg::Ref(Ref::new(name(sk, *e))),
        // a hidden unknown travels as the number it holds, and as `==` when it was pinned: a fit
        // chose it, and a document that came back with it free would have degrees of freedom
        // nobody drew — or as the name it is shared under (`t == s`): `Sketch::owned_arg`
        CArg::Param(i) => return lift_arg(sk, kind, &sk.owned_arg(*i)),
        CArg::Seed { value, pinned } => Arg::seed(*value, *pinned),
        CArg::Shared { name, seed, m, c } => {
            Arg::Tie { name: name.clone(), seed: *seed, m: *m, c: *c, span: Span::default() }
        }
        // a dimension is written as it was written: `h = w / 2` and `3 1/8` each tell a reader
        // what 40 and 3.125 do not
        CArg::Expr(e) => Arg::Dim { text: expr::limits::unlimited(&e.text), span: Span::default() },
        CArg::Num(v) if kind.is_dimension() => {
            Arg::Dim { text: num(expr::to_user_units(kind, *v)), span: Span::default() }
        }
        CArg::Num(v) => Arg::Num(*v),
        CArg::Int(v) => Arg::Int(*v),
        CArg::Bool(b) => Arg::Bool(*b),
        CArg::Str(s) => Arg::Word(s.clone()),
    })
}
/// A sketch as a program.  The counterpart of `io::dumps`.
pub fn dumps(sk: &Sketch) -> String {
    to_program(sk).text().to_string()
}

/// The spatial frame point `p` is the origin of, where it is one (#383).
fn spatial_origin(sk: &Sketch, p: usize) -> Option<usize> {
    let f = sk.points[p].chart? as usize;
    (sk.frames.get(f)?.chart.as_ref()?.origin as usize == p).then_some(f)
}
