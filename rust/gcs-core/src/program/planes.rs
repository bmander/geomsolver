//! Which plane each point is drawn in (§6.7).

use crate::fmath::Det;
use super::resolve::Resolver;
use super::{Code, Diag, SourceMap};
use crate::ir::{Operation as StmtKind, Statement as Stmt};
use crate::constraints::CKind;
use crate::model::{entity_name, EntKind, EntRef, Sketch};
use crate::syntax::{hidden, Kid, Span, StmtId};
use std::collections::{BTreeMap, BTreeSet};

pub(super) fn memberships(
    sk: &mut Sketch,
    res: &Resolver,
    map: &SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    diags: &mut Vec<Diag>,
) {
    // a point drawn in several planes and its twins first (§6.7), so a reader drawn in one of
    // them that names the point finds it there, whatever order they are written in
    let imaged: BTreeSet<usize> =
        sk.twins.iter().flat_map(|(&p, ts)| std::iter::once(p).chain(ts.iter().copied())).collect();
    let first = |st: &&&Stmt| match &st.kind {
        StmtKind::Decl(d) => res.of.get(&d.name.key().text)
            .is_some_and(|e| e.kind == EntKind::Point && imaged.contains(&e.i())),
        _ => false,
    };
    // a frame read off a point, `in o.plane` (#461), is known once that point is drawn: such a
    // statement waits for the rest, round by round while a round draws one, and what still waits
    // after the last is said (`frame_of`)
    let reads = |st: &&&Stmt| match &st.kind {
        StmtKind::Decl(d) => d.membership.path().any(|r| !r.path.is_empty()),
        _ => false,
    };
    let ready: Vec<&&Stmt> = body.iter().filter(first)
        .chain(body.iter().filter(|st| !first(st) && !reads(st))).collect();
    let mut waiting: Vec<&&Stmt> = body.iter().filter(|st| !first(st) && reads(st)).collect();
    let mut nested: Vec<Nested> = Vec::new();
    for st in ready {
        member(sk, res, map, st, skip, false, &mut nested, diags);
    }
    loop {
        let (now, later): (Vec<&&Stmt>, Vec<&&Stmt>) =
            waiting.into_iter().partition(|st| !waits(sk, res, st));
        waiting = later;
        if now.is_empty() {
            break;
        }
        for st in now {
            member(sk, res, map, st, skip, false, &mut nested, diags);
        }
    }
    for st in waiting {
        member(sk, res, map, st, skip, true, &mut nested, diags);
    }
    // judged once every frame's own path is known, whatever order they are declared in
    for n in nested {
        said_nothing(sk, map, n, diags);
    }
}

/// A point drawn in a frame with axes inside another with axes (§6.7, #383): drawn in the inner
/// one, and only riding the outer one.
struct Nested {
    inner: usize,
    outer: usize,
    at: Span,
    stmt: StmtId,
}

/// Whether the outer frame of a `Nested` says nothing of where the point is (W115): it does
/// when the inner frame is one of its own — a datum standing at its place (#542), or a frame
/// declared standing in it, which rides it (#820): a body's `normal := plane(…)` and
/// `in normal { … }`, its instance seated in a frame of its own.  A plane is no frame a body
/// stands in, so a frame declared in a plane is no plane of its.
fn said_nothing(sk: &Sketch, map: &SourceMap, n: Nested, diags: &mut Vec<Diag>) {
    let Nested { inner, outer, at, stmt } = n;
    let (fi, fo) = (&sk.frames[inner], &sk.frames[outer]);
    if fi.o == fo.o || (!fo.planar() && fi.rides.contains(&(outer as u32))) {
        return;
    }
    let who = |f: usize| said(sk, map, EntRef::frame(f));
    diags.push(Diag::within(Code::W115, at, stmt, format!(
        "drawn in `{}`, so the `{}` around it says nothing of where: a frame with axes \
         inside another draws what is in it, and the outer one is ridden on",
        who(inner), who(outer))));
}

/// Whether statement `st` names a frame through a point not drawn yet (`in o.plane`).
fn waits(sk: &Sketch, res: &Resolver, st: &Stmt) -> bool {
    let StmtKind::Decl(d) = &st.kind else { return false };
    d.membership.path().any(|r| {
        let Some(e) = res.lookup(r) else { return false };
        r.path.iter().enumerate().any(|(k, seg)| {
            matches!(seg, crate::syntax::Seg::Field(f) if f.text == super::resolve::PLANE)
                && super::resolve::follow(sk, e, &r.path[..k])
                    .is_ok_and(|p| p.kind == EntKind::Point && !super::resolve::placed(sk, p.i()))
        })
    })
}

/// The frame a membership's reference names: a frame, or the plane a point it reaches is drawn
/// in (`o.plane`, #461).  `last` says the memberships are all read, so a point still drawn
/// nowhere is drawn in no plane.
fn frame_of(sk: &Sketch, res: &Resolver, r: &crate::syntax::Ref, last: bool)
    -> Result<usize, (Code, String)> {
    let Some(e) = res.lookup(r) else {
        return Err((Code::E101, format!("no such entity: `{}`", r.root.text)));
    };
    let name = crate::syntax::ref_text(r);
    match super::resolve::follow(sk, e, &r.path) {
        Ok(f) if f.kind == EntKind::Frame => Ok(f.i()),
        Ok(f) => Err((Code::E040, format!("`{name}` is {}, and `in` names a plane", f.kind.a()))),
        Err(_) if last => Err((Code::E040, format!(
            "`{name}` reads the plane a point is drawn in, and that point is drawn in no plane: \
             name the plane itself"))),
        Err(m) => Err((Code::E040, format!("`{name}`: {m}"))),
    }
}

/// What a diagnostic calls `e`: what the source calls it, and a plane a valued frame's block draws
/// in, which the source names by no key of its own, as it reads it, `std.top in carrier` (#823).
fn said(sk: &Sketch, map: &SourceMap, e: EntRef) -> String {
    let name = map.name_of(e);
    let shown = (e.kind == EntKind::Frame && name.is_none_or(|n| hidden(n)))
        .then(|| sk.plane_names.get(&(e.i() as u32))).flatten().filter(|n| !hidden(n));
    shown.or(name).cloned().unwrap_or_else(|| entity_name(e))
}

/// One declaration's membership (§6.7): the frames of its path, outermost first, and the plane
/// it is drawn in, the innermost of them with axes.
fn member(
    sk: &mut Sketch,
    res: &Resolver,
    map: &SourceMap,
    st: &Stmt,
    skip: &BTreeSet<StmtId>,
    last: bool,
    nested: &mut Vec<Nested>,
    diags: &mut Vec<Diag>,
) {
    let StmtKind::Decl(d) = &st.kind else { return };
    let Some(r) = d.membership.plane() else { return };
    if skip.contains(&st.id) {
        return;
    }
    let mut fail = |code: Code, span: Span, message: String| {
        diags.push(Diag::within(code, span, st.id, message));
    };
    // every frame it is in, outermost first (#383): the blocks around it and its plane
    let mut path: Vec<(usize, Span)> = Vec::new();
    let mut bad = false;
    for r in d.membership.path() {
        match frame_of(sk, res, r, last) {
            Err((code, message)) => {
                fail(code, r.span, message);
                bad = true;
            }
            Ok(f) if !path.iter().any(|&(g, _)| g == f) => path.push((f, r.span)),
            Ok(_) => {}
        }
    }
    if bad {
        return;
    }
    // a declaration that could not be built made nothing to put anywhere
    let Some(me) = res.of.get(&d.name.key().text).copied() else { return };
    let frames: Vec<u32> = path.iter().map(|&(f, _)| f as u32).collect();
    // a frame declared in a block rides on the block's frames
    if me.kind == EntKind::Frame {
        sk.frames[me.i()].rides =
            frames.into_iter().filter(|&f| f as usize != me.i()).collect();
        return;
    }
    // it is drawn in the innermost frame of the path with axes; one further out with axes
    // may say nothing, which is said once every frame's path is read (`said_nothing`)
    let charted = |sk: &Sketch, f: usize| sk.frames[f].planar() || sk.frames[f].chart.is_some();
    let charts: Vec<(usize, Span)> =
        path.iter().copied().filter(|&(f, _)| charted(sk, f)).collect();
    if let [.., (outer, at), (inner, _)] = charts[..] {
        nested.push(Nested { inner, outer, at, stmt: st.id });
    }
    let (plane, r_span) = charts.last().copied()
        .or_else(|| path.last().copied()).expect("a membership names a frame");
    let r = &crate::syntax::Ref { span: r_span, ..r.clone() };
    let rides = path.len() > 1 || !sk.carriers_of(&frames).is_empty();
    let mut points: Vec<usize> = match me.kind {
        EntKind::Point => vec![me.i()],
        _ => sk.children(me).into_iter().map(|k| k.i()).collect(),
    };
    // a part drawn already where it was declared — in a plane, or along a frame's axes — is read
    // there by what is drawn in a spatial frame, as a line in space reads it, and keeps its own
    // path (#624): a cone's lines in a seated part through a point drawn in its front
    if me.kind != EntKind::Point && !sk.frames[plane].planar() {
        points.retain(|&p| sk.plane_of(p).is_none() && sk.points[p].chart.is_none());
    }
    // what it rides on, kept for the readings at a roll: a point declared elsewhere keeps
    // the path it was drawn with
    if rides {
        for &p in &points {
            let at = EntRef::point(p);
            match sk.rides.get(&at) {
                Some(was) if *was != frames => {
                    let who = |e: EntRef| said(sk, map, e);
                    fail(Code::E060, r.span, format!("`{}` rides on frames of its own \
                        already: it is drawn once, where it is declared", who(at)));
                }
                Some(_) => {}
                None => {
                    sk.rides.insert(at, frames.clone());
                }
            }
        }
    }
    // a spatial frame (#383): its points are read along its axes where it has them, and
    // stand in space where it has none — drawn in its parent's coordinates, the world's
    if !sk.frames[plane].planar() {
        let charted = sk.frames[plane].chart.is_some();
        for p in points {
            if let Some(q) = sk.plane_of(p) {
                let who = |e: EntRef| said(sk, map, e);
                fail(Code::E060, r.span, format!("`{}` is already in `{}`",
                    who(EntRef::point(p)), who(EntRef::frame(q))));
            } else if charted {
                sk.draw_in_chart(p, plane);
            }
        }
        return;
    }
    for p in points {
        // a point drawn in this plane too is read here by its twin (§6.7)
        let twin = if me.kind == EntKind::Point { None } else { sk.twin_in(p, plane) };
        match sk.plane_of(p) {
            Some(q) if q != plane && twin.is_some() => {
                sk.replace_point(me, p, twin.expect("matched"));
            }
            Some(q) if q != plane => {
                let who = |e: EntRef| said(sk, map, e);
                fail(
                    Code::E060,
                    // the ref's own span: the clause's word, or the block header's
                    r.span,
                    format!(
                        "`{}` is already in `{}`",
                        who(EntRef::point(p)),
                        who(EntRef::frame(q))
                    ),
                );
            }
            _ => sk.set_plane(p, Some(plane)),
        }
    }
}

/// Each point drawn in further planes tied to its twins in space (§6.7, `Sketch::tie_twin`), so
/// the point has the one freedom of the line its planes meet on.  A point drawn twice in one
/// plane is refused where it is declared.
pub(super) fn tie_twins(sk: &mut Sketch, map: &SourceMap, diags: &mut Vec<Diag>) {
    let twins: Vec<(usize, Vec<usize>)> = sk.twins.iter().map(|(&p, t)| (p, t.clone())).collect();
    for (p, ts) in twins {
        let mut planes: Vec<Option<usize>> = vec![sk.plane_of(p)];
        for t in ts {
            let plane = sk.plane_of(t);
            if plane.is_none() || planes.contains(&plane) {
                let site = map.site_of(EntRef::point(p));
                let who = map.name_of(EntRef::point(p)).cloned()
                    .unwrap_or_else(|| entity_name(EntRef::point(p)));
                diags.push(Diag::new(
                    Code::E040,
                    site.map(|s| s.span).unwrap_or_default(),
                    site.map(|s| s.stmt),
                    format!("`{who}` is drawn in each plane it names once"),
                ));
                continue;
            }
            planes.push(plane);
            sk.tie_twin(p, t);
        }
    }
}

/// A point drawn in two planes that are parallel, where they stand once placed: they meet on no
/// line, so the point can be on both only were they one (E061, the rule `project` states).
/// Judged only of planes turned as the statements say (`placed`, from `views::place`): one that
/// merely starts at its seed is judged where the solve leaves it (`views::degenerate`).
pub(super) fn parallel_twins(sk: &Sketch, map: &SourceMap, placed: &[bool], diags: &mut Vec<Diag>) {
    let placed = |pl: usize| placed.get(pl).copied().unwrap_or(false);
    for (&p, ts) in &sk.twins {
        let Some(first) = sk.plane_of(p).filter(|&pl| placed(pl)) else { continue };
        for &t in ts {
            let Some(other) = sk.plane_of(t).filter(|&q| q != first && placed(q)) else { continue };
            diags.extend(twin_parallel(sk, map, p, first, other));
        }
    }
}

/// E061 for point `p`, drawn in `first` and `other`, where the two stand parallel.
pub(super) fn twin_parallel(sk: &Sketch, map: &SourceMap, p: usize, first: usize, other: usize)
    -> Option<Diag> {
    let (n, m) = (sk.basis(first).normal(), sk.basis(other).normal());
    if crate::space::norm(crate::space::cross(n, m)) > crate::plane::PARALLEL_TOL {
        return None;
    }
    let site = map.site_of(EntRef::point(p));
    let name = |e: EntRef| map.name_of(e).cloned().unwrap_or_else(|| entity_name(e));
    Some(Diag::new(
        Code::E061,
        site.map(|s| s.span).unwrap_or_default(),
        site.map(|s| s.stmt),
        format!(
            "`{}` and `{}` are parallel, and meet on no line `{}` could be on",
            name(EntRef::frame(first)),
            name(EntRef::frame(other)),
            name(EntRef::point(p)),
        ),
    ))
}

/// **A plane is a set, and `in` is membership of it** (§6.7, #105): `q coincident P`, said of a
/// point that no `in` reached, draws it in `P` as `q := point in P` would — two coordinates of
/// `P`'s and its lift, where a point in space would be three unknowns and a row holding one of
/// them to the plane.  One statement, two spellings, the same rows.  A line is its ends, so `l
/// coincident P` draws each end not yet in `P` there.  Read once every membership is in, and every
/// statement gathered before one draws anything, so their order says nothing (P2, #141): **a point
/// said to be on two planes is drawn in neither**, and each statement stays a row in space — `in
/// P, G` is what draws it in both, `P` first.  The index of each statement read so (into `stating`), which
/// then states nothing, and of each refused here.
///
/// A point stays in space, its statement a row, where its own declaration or a statement says
/// it stands there: its seed has a height (`hint(z: …)`), a `fix` holds its three numbers, a
/// tangency's derivative moves it (§6.21), or it is a `ring`'s, whose copies turn it in space.
/// Nor can a statement draw a **mirror image** (`star := port mirrored(side)`): it stands where its
/// original's numbers put it, in the image of the plane that one is drawn in or in space.
///
/// **A curve drawn in a plane is read the same way** (#249): `m coincident g`, `g` a spline or a
/// traced curve drawn in `P` and `m` standing in space, draws `m` in `P` and the statement is the
/// contact in `P` it always was; `l tangent g` draws `l`'s free ends there.  Neither has a contact
/// in space, so a point kept there is refused with what keeps it (E062), said once: its
/// statement is the second set returned.  **A planar envelope is one of these** (#243): built
/// once the memberships are in, its plane is read here off what its declaration generates it
/// from (`generated_from`).
pub(super) fn incidences(
    sk: &mut Sketch,
    res: &Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    stating: &[&Stmt],
    deferred: &[super::Deferred],
    rings: &[crate::flatten::RingInfo],
    images: &[crate::flatten::Reflected],
    diags: &mut Vec<Diag>,
) -> (BTreeSet<usize>, BTreeSet<usize>) {
    let ent = |r: &crate::syntax::Ref, sk: &Sketch| {
        res.entity(sk, r)
    };
    let envelopes: BTreeMap<&str, &crate::syntax::Ref> = body.iter().filter_map(|st| match &st.kind {
        StmtKind::Decl(d) if d.kind == EntKind::Envelope => match d.children.first()?.as_slice() {
            [Kid::Ref(tool)] => Some((d.name.key().text.as_str(), tool)),
            _ => None,
        },
        _ => None,
    }).collect();
    // each point a statement or its declaration keeps in space, and what keeps it there
    let mut kept: BTreeMap<usize, &str> = BTreeMap::new();
    for d in deferred {
        if let super::Deferred::Height { point, .. } = d {
            kept.insert(*point, "its seed has a `z`");
        }
    }
    for r in rings {
        kept.extend(map.ents_under(&r.prefix).into_iter()
            .filter(|e| e.kind == EntKind::Point).map(|e| (e.i(), "a ring turns it there")));
    }
    for st in stating {
        let StmtKind::Relation(r) = &st.kind else { continue };
        if let Some(e) = r.along.as_ref().and_then(|a| ent(&a.point, sk)) {
            kept.insert(e.i(), "a tangency's derivative moves it there");
        }
        if super::gauges::is_fix(r) {
            let held = r.form.written().and_then(|w| w.ops.first()).and_then(|o| ent(o, sk));
            kept.extend(held.filter(|e| e.kind == EntKind::Point)
                .map(|e| (e.i(), "a `fix` holds it there")));
        }
    }
    // each mirror image, whose plane is its original's to say (`mirrors::drawn_as`): a statement of
    // a plane is a row of it, and a contact is read where the image comes to stand
    let imaged: BTreeSet<usize> = images.iter().filter_map(|m| res.of.get(&m.copy))
        .filter(|e| e.kind == EntKind::Point).map(|e| e.i()).collect();
    // every statement read so, gathered before any of them draws a point
    let mut on_planes: Vec<Incidence> = Vec::new();
    let mut on_curves: Vec<Incidence> = Vec::new();
    for (i, st) in stating.iter().enumerate() {
        let StmtKind::Relation(r) = &st.kind else { continue };
        // the inner control point of a sheet's edge is drawn in the edge's plane (0.379)
        if let crate::syntax::RelationForm::Canonical { kind: CKind::ArcPole | CKind::LinePole,
                                                        args, .. } = &r.form {
            let of = |k: usize| match args.get(k) {
                Some(Some(crate::syntax::Arg::Ref(o))) => ent(o, sk),
                _ => None,
            };
            if let (Some(p), Some(on)) = (of(0), of(1)) {
                on_curves.push(Incidence { i, on, envelope: None, what: p, points: vec![p.i()] });
            }
            continue;
        }
        let Some(w) = r.form.written() else { continue };
        if r.claim || r.initially || r.reads_rate() || r.along.is_some()
            || !matches!(w.word.text.as_str(), "coincident" | "tangent")
            || w.ops.len() != 2 || w.bound().is_some()
        {
            continue;
        }
        // an envelope not built yet stands as what it is generated from: a curve, in its plane
        let made = |r: &crate::syntax::Ref| {
            generated_from(&envelopes, r).and_then(|t| ent(t, sk)).filter(|t| !t.kind.spatial())
        };
        let read = |r: &crate::syntax::Ref| made(r).or_else(|| ent(r, sk));
        let (Some(a), Some(b)) = (read(&w.ops[0]), read(&w.ops[1])) else { continue };
        // what the statement says is the kind it settles to, as `constrain` reads it: a word
        // the operands do not take is left for `constrain` to refuse
        let kind_of = |r: &crate::syntax::Ref| match made(r) {
            Some(_) => Some(EntKind::Curve),
            None => ent(r, sk).map(|e| e.kind),
        };
        let Ok((kind, _)) = super::relations::settle(w, &kind_of) else { continue };
        let on_curve = match kind {
            CKind::PointOnPlane | CKind::LineOnPlane if w.args.is_empty() => false,
            CKind::PointOnSpline | CKind::PointOnCurve | CKind::SplineTangentLine
            | CKind::CurveTangentLine => true,
            // a rate of a point on a spline or a curve: its line is drawn in the curve's plane
            // (#365)
            CKind::Rate if [0, 1].iter().any(|&k| matches!(kind_of(&w.ops[k]),
                Some(EntKind::Spline | EntKind::Curve))) => true,
            // a line touching an arc or a circle at a point of it lies in the round's plane
            // (#243 L4): the tangency is the plane's, its contact read in space or drawn there
            CKind::TangentCircleAt => true,
            _ => continue,
        };
        // the operand drawn in a plane (the plane itself, a spline, a curve) and the point or
        // line said to be on it
        let curves = [0, 1].map(|k| kind_of(&w.ops[k]) == Some(EntKind::Curve));
        let (on, what) = match curves {
            [true, _] => (a, b),
            [_, true] => (b, a),
            _ if matches!(a.kind, EntKind::Point | EntKind::Line) => (b, a),
            _ => (a, b),
        };
        let envelope = w.ops.iter().find(|r| made(r).is_some()).map(|r| r.root.text.clone());
        match on.kind {
            // a spatial frame is no set: the row's own refusal says so (#383)
            EntKind::Frame if !sk.frames[on.i()].planar() => continue,
            // a curve standing for a surface (a prism's side) is met in space as it is
            EntKind::Curve if sk.curves[on.i()].extrusion => continue,
            _ => {}
        }
        let points = match what.kind {
            EntKind::Point => vec![what.i()],
            _ => sk.children(what).into_iter().map(|k| k.i()).collect(),
        };
        let said = Incidence { i, on, envelope, what, points };
        if on_curve { on_curves.push(said) } else { on_planes.push(said) }
    }
    // a statement of a plane draws points there unless one of them is kept in space, or drawn by
    // its `in` in another view: on a plane, such a point's statement stays a row in space
    on_planes.retain(|s| s.points.iter().all(|p| match sk.plane_of(*p) {
        Some(v) => v == s.on.i(),
        None => !kept.contains_key(p) && !imaged.contains(p),
    }));
    // or unless one of them is said to be on two planes (#141): neither statement is the one that
    // draws it, whichever comes first, so it stands in space and each is a row
    let mut said_on: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for s in &on_planes {
        for &p in &s.points {
            said_on.entry(p).or_default().insert(s.on.i());
        }
    }
    let told_apart = |s: &Incidence| s.points.iter().all(|p| said_on[p].len() == 1);
    // a point on a curve is drawn where the curve is, whatever planes it is said to be on: its
    // contact is there and nowhere else.  A curve is drawn where its own points are, so the
    // points no curve asks for are drawn first, and the rest as the curves come to be known.
    let met: BTreeSet<usize> = on_curves.iter().flat_map(|s| s.points.iter().copied()).collect();
    let mut drawn: BTreeSet<usize> = BTreeSet::new();
    let mut refused = BTreeSet::new();
    let mut draw = |sk: &mut Sketch, map: &mut SourceMap, p: usize, plane: usize| {
        if sk.plane_of(p).is_none() && !imaged.contains(&p) {
            sk.set_plane(p, Some(plane));
            map.drawn.insert(p, plane);
            drawn.insert(p);
        }
    };
    for unmet in [true, false] {
        for s in on_planes.iter().filter(|s| told_apart(s)) {
            // all of its points or none: one drawn elsewhere leaves the statement a row
            let ready = |p: &usize| !(unmet && met.contains(p))
                && sk.plane_of(*p).is_none_or(|v| v == s.on.i());
            if s.points.iter().all(ready) {
                for &p in &s.points {
                    draw(sk, map, p, s.on.i());
                }
            }
        }
        loop {
            let before = on_curves.len();
            on_curves.retain(|s| {
                let Some(plane) = drawn_plane(sk, s.on) else { return true };
                // a point of another view meets the curve there or not at all, which the row's
                // own refusal says
                if s.points.iter().any(|&p| sk.plane_of(p).is_some_and(|v| v != plane)) {
                    return false;
                }
                let free: Vec<usize> =
                    s.points.iter().copied().filter(|&p| sk.plane_of(p).is_none()).collect();
                // a curve has no contact in space, so a point kept there is refused here, once
                if let Some((&p, why)) = free.iter().find_map(|p| kept.get_key_value(p)) {
                    diags.push(kept_off_curve(map, stating[s.i], s, (p, *why), plane));
                    refused.insert(s.i);
                    return false;
                }
                for p in free {
                    draw(sk, map, p, plane);
                }
                false
            });
            if on_curves.len() == before {
                break;
            }
        }
    }
    // a statement whose points all came to stand in its plane states nothing more, where one of
    // them is drawn there by it: a point is told once, those said alone before a line's ends
    let mut lowered = BTreeSet::new();
    on_planes.sort_by_key(|s| s.what.kind != EntKind::Point);
    for s in &on_planes {
        let there = s.points.iter().all(|&p| sk.plane_of(p) == Some(s.on.i()));
        let mut told = false;
        for p in s.points.iter().filter(|_| there) {
            told |= drawn.remove(p);
        }
        if told {
            lowered.insert(s.i);
        }
    }
    (lowered, refused)
}

/// What the envelope `r` names is generated from, by the declarations `envelopes`: its tool, or
/// its tool's where that is an envelope too — `None` for a name that is no envelope's, one
/// through a part, and a set's, whose tool is the hidden point the set is applied to (#283).
fn generated_from<'a>(envelopes: &BTreeMap<&str, &'a crate::syntax::Ref>, r: &crate::syntax::Ref)
    -> Option<&'a crate::syntax::Ref> {
    let of = |r: &crate::syntax::Ref| match r.path.is_empty() {
        true => envelopes.get(r.root.text.as_str()).copied(),
        false => None,
    };
    let mut tool = of(r)?;
    // two generated from each other are refused where they are built
    for _ in 0..envelopes.len() {
        let Some(next) = of(tool) else { break };
        tool = next;
    }
    (!crate::flatten::is_probe(&tool.root.text)).then_some(tool)
}

/// A statement read as membership (`incidences`): the statement's place in `stating`, what a
/// point or a line is said to be on — an envelope's tool, and the envelope's name — that point or
/// line, and the points it is made of.
struct Incidence {
    i: usize,
    on: EntRef,
    envelope: Option<String>,
    what: EntRef,
    points: Vec<usize>,
}

/// A point something keeps in space said to be on a curve drawn in `plane` (E062).
fn kept_off_curve(
    map: &SourceMap,
    st: &Stmt,
    s: &Incidence,
    (p, why): (usize, &str),
    plane: usize,
) -> Diag {
    let name = |e: EntRef| map.name_of(e).cloned().unwrap_or_else(|| entity_name(e));
    let kind = match s.on.kind {
        _ if s.envelope.is_some() => "curve",
        EntKind::Spline => "spline",
        EntKind::Arc => "arc",
        EntKind::Circle => "circle",
        _ => "curve",
    };
    Diag::on(
        Code::E062,
        st,
        format!(
            "`{}` stands in space ({why}), and a {} `{}` is drawn in `{}`, the plane the {kind} \
             is drawn in: a {kind} has no contact in space",
            name(EntRef::point(p)),
            if s.what.kind == EntKind::Point { "point on" } else { "line tangent to" },
            s.envelope.clone().unwrap_or_else(|| name(s.on)),
            name(EntRef::frame(plane)),
        ),
    )
}

/// The plane an entity is drawn in: a curve, owning no point, its tool's (`Sketch::curve_view`),
/// and anything else the one every point of it is on.
pub(crate) fn drawn_plane(sk: &Sketch, e: EntRef) -> Option<usize> {
    match e.kind {
        EntKind::Curve => sk.curve_view(e.i()),
        _ => plane_of_entity(sk, e),
    }
}

/// The one plane every point of an entity is on, or `None` — for a point, its own.
pub(crate) fn plane_of_entity(sk: &Sketch, e: EntRef) -> Option<usize> {
    plane_of_entity_by(sk, e, |p| sk.plane_of(p))
}

/// The same walk over any reading of where a point is — membership here, and the overview's
/// table of it read once for every point (`overview::views`) — so the rule "every point it is
/// made of agrees" is written once.
pub(crate) fn plane_of_entity_by(
    sk: &Sketch,
    e: EntRef,
    at: impl Fn(usize) -> Option<usize>,
) -> Option<usize> {
    // a point answers for itself, and a datum or a curve has no points of its own to answer
    // for; everything else is its children, walked without collecting them twice
    if !e.kind.bears_points() {
        return None;
    }
    if e.kind == EntKind::Point {
        return at(e.i());
    }
    let kids = sk.children(e);
    let first = at(kids.first()?.i())?;
    kids.iter().all(|k| at(k.i()) == Some(first)).then_some(first)
}

/// The entity an absolute dotted name the flattener wrote names, its fields followed.
fn ent(sk: &Sketch, res: &Resolver, name: &str) -> Option<EntRef> {
    let segs: Vec<&str> = name.split('.').collect();
    res.dotted(&segs).and_then(|(e, path)| super::resolve::follow(sk, e, &path).ok())
}

/// **Every frame whose normal the document reads has one** (#469): each name the flattener wrote
/// a `.normal` of is followed to the frame it names, whatever path reaches it, and its normal
/// minted (`Sketch::frame_normal`).  One a declaration names has its own already, minted as it
/// was built; `o.plane` (#463) names its frame only once the memberships say which plane `o` is
/// in, so this runs after them.  A name that reaches no frame, or one with no axes, is said
/// where the reference is read.
pub(super) fn drawn_normals(sk: &mut Sketch, res: &Resolver) {
    for key in &res.normals {
        let Some(f) = ent(sk, res, key).filter(|e| e.kind == EntKind::Frame) else { continue };
        let name = format!("{}.{}", sk.plane_name(f.i()), crate::program::NORMAL);
        sk.frame_normal(f.i(), &name);
    }
}

/// **The plane each face used as a set is drawn in** (`flatten::faces`, #162 F5): bound under the
/// hidden name its carrier reads (`{face}#plane`), once memberships are in and before any
/// relation reads it — the plane every item of the face agrees about, the rule a face is built
/// by.  And each side's hidden axis seeded square to its edge within that plane, so the solve
/// starts where the side is.
pub(super) fn face_planes(
    sk: &mut Sketch,
    res: &mut Resolver,
    planes: &[crate::flatten::FacePlane],
    axes: &[crate::flatten::FaceAxis],
    diags: &mut Vec<Diag>,
) {
    for f in planes {
        let views: Vec<Option<usize>> =
            f.edges.iter().map(|n| ent(sk, res, n).and_then(|e| plane_of_entity(sk, e))).collect();
        match views.first().copied().flatten() {
            Some(p) if views.iter().all(|v| *v == Some(p)) => {
                res.of.insert(f.key.clone(), EntRef::new(EntKind::Frame, p));
                if f.normal {
                    let name = format!("{}.{}", sk.plane_name(p), crate::program::NORMAL);
                    sk.frame_normal(p, &name);
                }
            }
            _ => diags.push(Diag::new(
                Code::E040,
                f.span,
                None,
                format!("`{}` is drawn in no one plane, so a solid swept from it has \
                                  no faces to draw on", f.face),
            )),
        }
    }
    use crate::flatten::AxisToward;
    for a in axes {
        let (Some(m), Some(p)) = (ent(sk, res, &a.key), res.of.get(&a.plane).copied()) else {
            continue;
        };
        if m.kind != EntKind::Axis {
            continue;
        }
        let normal = sk.basis(p.i()).normal();
        let dir = match &a.toward {
            AxisToward::Side(edge) => {
                let Some(e) = ent(sk, res, edge).filter(|e| e.kind == EntKind::Line) else {
                    continue;
                };
                let l = &sk.lines[e.i()];
                let d = crate::space::sub(sk.world_point(l.p2 as usize),
                                          sk.world_point(l.p1 as usize));
                crate::plane::unit(crate::space::cross(normal, d))
            }
            // (the face itself is built after the solids' sets are read: its edges are what is known)
            AxisToward::Lean { edge, off } => {
                let Some(e) = ent(sk, res, edge).filter(|e| e.kind == EntKind::Line) else {
                    continue;
                };
                let edges: Vec<EntRef> = planes.iter().filter(|f| f.key == a.plane)
                    .flat_map(|f| &f.edges).filter_map(|n| ent(sk, res, n)).collect();
                let b = sk.basis(p.i());
                gcs_solve::solid::material_side(sk, &edges, e.i())
                    .map(|(x, y)| {
                        let into = crate::space::sub(b.lift(x, y), b.o);
                        let (sin, cos) = off.unwrap_or(90.0).to_radians().dsin_cos();
                        std::array::from_fn(|k| cos * normal[k] + sin * into[k])
                    })
            }
            AxisToward::End { about, turn } => {
                let Some(axis) = ent(sk, res, about) else { continue };
                let Some((_, along)) = stands_along(sk, axis) else { continue };
                let (sin, cos) = turn.to_radians().dsin_cos();
                crate::plane::unit(along).map(|a| {
                    let across = crate::space::cross(a, normal);
                    std::array::from_fn(|k| cos * normal[k] + sin * across[k])
                })
            }
        };
        let Some(dir) = dir else { continue };
        for (q, v) in sk.axes[m.i()].d.into_iter().zip(dir) {
            sk.params[q as usize].value = v;
        }
    }
}

/// A point of a line or an axis and the direction it runs in, in space, where it stands.
fn stands_along(sk: &Sketch, e: EntRef) -> Option<([f64; 3], [f64; 3])> {
    match e.kind {
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            let [a, b] = [l.p1, l.p2].map(|p| sk.world_point(p as usize));
            Some((a, crate::space::sub(b, a)))
        }
        EntKind::Axis => {
            let a = &sk.axes[e.i()];
            let [at, d] = [a.a, a.d].map(|v| v.map(|q| sk.params[q as usize].value));
            Some((at, d))
        }
        _ => None,
    }
}

/// **The parts of a prism's round side** (`flatten::faces`, #162) start where they stand: the axis
/// through the centre along the face's normal, and the line parallel to it from the arc's start or
/// from the circle's point along its plane's `u`, a drafted side's leaning into the material.  Once
/// every seed the source gives is in, `planes` those the faces are drawn in.
pub(super) fn round_sides(sk: &mut Sketch, res: &Resolver, sides: &[crate::flatten::RoundSide],
                          planes: &[crate::flatten::FacePlane]) {
    use crate::space::{add, dot, scale, sub};
    for f in sides {
        let of = |name: &str, kind| ent(sk, res, name).filter(|e| e.kind == kind);
        let (Some(m), Some(far), Some(curve)) =
            (of(&f.axis, EntKind::Axis), of(&f.far, EntKind::Point), ent(sk, res, &f.curve))
            else { continue };
        let Some(view) = plane_of_entity(sk, curve) else { continue };
        let (centre, start) = match curve.kind {
            EntKind::Circle => (sk.circles[curve.i()].center, None),
            EntKind::Arc => (sk.arcs[curve.i()].center, Some(sk.arcs[curve.i()].start)),
            _ => continue,
        };
        let normal = sk.basis(view).normal();
        let c = sk.world_point(centre as usize);
        let foot = scale(normal, dot(c, normal));
        let axis = &sk.axes[m.i()];
        let mut set: Vec<(u32, f64)> = axis.d.into_iter().zip(normal)
            .chain(axis.a.into_iter().zip(sub(c, foot))).collect();
        let stands = match (start, f.at.as_deref().and_then(|n| of(n, EntKind::Point))) {
            (Some(p), _) => sk.world_point(p as usize),
            (None, Some(at)) => {
                let (x, y) = sk.point_xy(centre as usize);
                let x = x + sk.params[sk.circles[curve.i()].radius as usize].value;
                let p = &sk.points[at.i()];
                set.extend([(p.x, x), (p.y, y)]);
                sk.world_in(Some(view), (x, y))
            }
            (None, None) => continue,
        };
        let mut along = normal;
        if let Some(lean) = &f.lean {
            let out = sub(stands, c);
            let Some(out) = crate::plane::unit(sub(out, scale(normal, dot(out, normal))))
                else { continue };
            if let Some(t) = of(&lean.square, EntKind::Axis) {
                set.extend(sk.axes[t.i()].d.into_iter().zip(crate::space::cross(normal, out)));
            }
            let edges: Vec<EntRef> = planes.iter().filter(|p| p.key == lean.plane)
                .flat_map(|p| &p.edges).filter_map(|n| ent(sk, res, n)).collect();
            // into the material, which a face not closed as it stands has on neither side
            let within = gcs_solve::solid::material_within(sk, &edges, curve).unwrap_or(true);
            let (sin, cos) = lean.draft.unwrap_or(0.0).to_radians().dsin_cos();
            along = add(scale(normal, cos), scale(out, if within { -sin } else { sin }));
        }
        let reach = add(stands, scale(along, crate::flatten::REACH));
        let far = &sk.points[far.i()];
        set.extend([(far.x, reach[0]), (far.y, reach[1])]);
        set.extend(far.z.map(|z| (z, reach[2])));
        for (q, v) in set {
            sk.params[q as usize].value = v;
        }
    }
}

/// **Where a point put on what a curve sweeps is read on the curve** starts where that point stands
/// (`flatten::faces`, #373): carried back into the curve's plane, square to it or about the axis —
/// on the side of the axis the curve is — and the line it is carried along starts out that way.
/// Once every seed the source gives is in.
pub(super) fn curve_places(sk: &mut Sketch, res: &Resolver, places: &[crate::flatten::CurvePlace]) {
    use crate::space::{add, cross, dot, scale, sub};
    for f in places {
        let point = |name: &str| ent(sk, res, name).filter(|e| e.kind == EntKind::Point);
        let (Some(c), Some(far), Some(curve)) =
            (point(&f.at), point(&f.far), ent(sk, res, &f.curve)) else { continue };
        let Some(view) = plane_of_entity(sk, curve) else { continue };
        let normal = sk.basis(view).normal();
        let like = f.like.as_deref().and_then(point).map(|q| sk.world_point(q.i()));
        // the middle of what the curve is drawn over, which side of the axis it is on
        let over: Vec<[f64; 3]> = sk.children(curve).iter().filter(|k| k.kind == EntKind::Point)
            .map(|k| sk.world_point(k.i())).collect();
        if over.is_empty() {
            continue;
        }
        let middle = scale(over.iter().copied().fold([0.0; 3], add), 1.0 / over.len() as f64);
        let (stands, along) = match &f.about {
            None => (like.unwrap_or(middle), normal),
            Some(about) => {
                let Some((at, d)) = ent(sk, res, about).and_then(|e| stands_along(sk, e)) else {
                    continue;
                };
                let Some(d) = crate::plane::unit(d) else { continue };
                let Some(out) = crate::plane::unit(cross(d, normal)) else { continue };
                let q = sub(like.unwrap_or(middle), at);
                let up = dot(q, d);
                let r = sub(q, scale(d, up));
                let r = dot(r, r).sqrt().copysign(dot(sub(middle, at), out));
                (add(at, add(scale(d, up), scale(out, r))), d)
            }
        };
        let [x, y, _] = sk.chart_coords(view, stands);
        let reach = add(sk.world_in(Some(view), (x, y)), scale(along, crate::flatten::REACH));
        let (c, far) = (&sk.points[c.i()], &sk.points[far.i()]);
        let set = [(Some(c.x), x), (Some(c.y), y), (Some(far.x), reach[0]), (Some(far.y), reach[1]),
                   (far.z, reach[2])];
        for (q, v) in set {
            if let Some(q) = q { sk.params[q as usize].value = v; }
        }
        // and the tangent line a plane touching it there is read off, where the curve is nearest
        let Some(touch) = f.touch.as_ref().filter(|_| curve.kind == EntKind::Spline) else {
            continue;
        };
        let (t, _) = crate::curve::closest(sk, curve.i(), x, y);
        let (dx, dy) = crate::curve::eval(sk, curve.i(), t).d1;
        let long = dx.dhypot(dy);
        if long.is_nan() || long <= 0.0 {
            continue;
        }
        let (dx, dy) = (dx / long, dy / long);
        if let Some(e) = ent(sk, res, &touch.far).filter(|e| e.kind == EntKind::Point) {
            let e = &sk.points[e.i()];
            let (px, py) = (e.x, e.y);
            sk.params[px as usize].value = x + crate::flatten::REACH * dx;
            sk.params[py as usize].value = y + crate::flatten::REACH * dy;
        }
        let square = touch.square.as_deref().and_then(|n| ent(sk, res, n));
        if let Some(m) = square.filter(|m| m.kind == EntKind::Axis) {
            let b = sk.basis(view);
            let across = sub(b.lift(-dy, dx), b.o);
            for (q, v) in sk.axes[m.i()].d.into_iter().zip(across) {
                sk.params[q as usize].value = v;
            }
        }
    }
}
