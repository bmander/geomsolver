//! Settle relations into constraints and resolve their arguments.  Gauges are applied in
//! `gauges`, and region terms built in `regions`.

use super::resolve::{follow, Operand, Resolver};
use super::gauges::{apply_gauge, fix_spelling};
use super::regions::{
    ends_term, face_term, probe_of, region_term, settled_number, term_name, term_number,
    written_number,
};
use super::motions::Seen;
use super::{Code, Diag, Elab, SourceMap};
use crate::constraints::{seed_omitted_named, Arg as CArg, CKind, Constraint, SpecKind};
use crate::ir::{PathStep, Relation, ResolvedRelation, Statement as Stmt};
use crate::model::{entity_name, EntKind, EntRef, Sketch, Toward};
use crate::syntax::{Arg, Name, Ref, RelationForm, Seg, Span, StmtId};
use std::collections::BTreeSet;
use crate::fmath::Det;
use crate::{expr, io};

/// Resolve an operator to its constraint kind and registry-ordered arguments.
pub(crate) fn settle(
    w: &crate::syntax::Written,
    kind_of: &dyn Fn(&Ref) -> Option<EntKind>,
) -> Result<(CKind, Vec<Option<Arg>>), (Span, String)> {
    use crate::constraints::Fixity;
    let word = w.word.text.as_str();
    // a rate of a contact is its own kind, whatever word holds it (#365)
    if w.rates.iter().any(|r| r.slot) {
        return settle_rate(w, kind_of);
    }
    // a gauge or an orientation is settled by its word alone: which numbers `fix` may hold is
    // the entity's, and `ccw(a, b, c)` has no operand outside its parentheses; what each operand
    // must be is checked where the statement is applied
    if let Some(k) = crate::constraints::gauge_op(word) {
        if k == CKind::Fix {
            fix_spelling(w)?;
        }
        return Ok((k, w.assemble(k)?));
    }
    // `along:` is a direction word or a reference (the parser reads a name outside the table as
    // one); anything else — a number, a flag — is neither, said at the key before the operands
    // are asked about (issue #48, item 4)
    let along = w.args.iter().find_map(|a| match a {
        crate::syntax::OpArg::Named(n, v) if n.text == "along" => Some(v),
        _ => None,
    });
    if let Some(v) = along.filter(|v| !matches!(v, Arg::Ref(_) | Arg::Word(_))) {
        let m = no_direction(&crate::syntax::sel_text(v), Some(w));
        return Err((w.key_span("along").unwrap_or(w.word.span), m));
    }
    let kinds: Vec<Option<EntKind>> = w.ops.iter().map(kind_of).collect();
    let kind = match w.fixity {
        Fixity::Prefix => {
            let Some(a) = kinds.first().copied().flatten() else {
                let m = format!("`{word}` needs to know what `{}` is", w.ops[0].root.text);
                return Err((w.word.span, m));
            };
            crate::constraints::prefix_op(word, a).ok_or_else(|| {
                let m = match crate::constraints::retired_prefix(word, a) {
                    // a retired spelling (#269), said with the one it became — without the
                    // operand, which in a block's copy is a name the source never wrote
                    Some(now) => format!(
                        "`{word}` relates two things and `{now}` measures one: the {now} of {} \
                         is written `{now}(…)` before it",
                        a.a(),
                    ),
                    None => format!("`{word}` does not apply to {}", a.a()),
                };
                (w.word.span, m)
            })?
        }
        Fixity::Infix => {
            let (a, b) = (kinds.first().copied().flatten(), kinds.get(1).copied().flatten());
            let (Some(a), Some(b)) = (a, b) else {
                return Err((w.word.span, format!("`{}` needs to know what its operands are", w.spelled())));
            };
            // **a symmetric word reads either way round**: `P coincident p` is `p coincident P`,
            // and `t perpendicular P` and `P perpendicular t` are one statement — the operands are
            // put in the order the kind names them
            let symmetric = matches!(word, "coincident" | "parallel" | "perpendicular");
            // a selector by name, and a contact's place where it is written, pinned or seeded
            // (`t == 0.25`, `hint(t: 0.3)`): what makes a point on a run a fraction of it (#248)
            let place = w.slots().find(|(k, _)| k.text == "t").map(|(k, _)| k.span);
            // and how many pairs a map was written with (#357): three an affine map, two the
            // similarity
            let pairs = mapped_pairs(w)?;
            let sel = |n: &str| {
                w.sel(n)
                    .or_else(|| (n == "t" && place.is_some()).then(String::new))
                    .or_else(|| (n == "pairs").then(|| pairs.to_string()))
                    // an interval of a contact's place, its incidence stated apart (#645)
                    .or_else(|| (n == "fraction").then(|| w.sel(crate::syntax::WITHIN)).flatten())
            };
            let circle = matches!((a, b), (EntKind::Point, EntKind::Circle) | (EntKind::Circle, EntKind::Point));
            let within = w.key_span(crate::syntax::WITHIN);
            if let (true, Some(at)) = (word == "coincident" && circle, place.or(within)) {
                return Err((at, "a circle has no start or end, so no fraction of its turn: \
                    draw an arc, whose `t` runs from its start to its end".to_string()));
            }
            // **and a tangency between a line and a curve** (#251): the curve is named first
            // (`g tangent l`, `g tangent(at: m) l`), and a line written first is put second —
            // but for `l tangent c` of a circle, its own kind, and `arc tangent line`, at the arc's
            // end, apart from it
            let at_point = w.sel("at").is_some_and(|s| s.is_empty());
            let curved = matches!(b, EntKind::Spline | EntKind::Curve);
            let curve_last = word == "tangent"
                && a == EntKind::Line
                && (curved || (at_point && b != EntKind::Line));
            if curve_last {
                let mut swapped = w.clone();
                swapped.ops.swap(0, 1);
                return settle(&swapped, kind_of);
            }
            // a plane touching a curve of a view (#645): what it holds is a tangent in space
            if word == "tangent" && at_point && a == EntKind::Frame && curved {
                return Err((w.word.span, "a plane in space touches a curve whose tangent is in \
                    space: a curve traced in space (a spline over points in space), a line, a \
                    circle or an arc — a curve drawn in a view is a panel's rail \
                    (`std.panels.Developable`) and no plane's here".to_string()));
            }
            // and an envelope in space is named first by whatever touches it (#283), as a body
            // traced in space is (#326)
            let either_way = symmetric || b == EntKind::Envelope || b == EntKind::Traced;
            if either_way && crate::constraints::infix_op(word, a, b, &sel).is_none() {
                if let Some(k) = crate::constraints::infix_op(word, b, a, &sel) {
                    let mut swapped = w.clone();
                    swapped.ops.swap(0, 1);
                    // a rate's slot is filled below, where it is settled the right way round
                    if k == CKind::Rate {
                        return settle(&swapped, kind_of);
                    }
                    return Ok((k, swapped.assemble(k)?));
                }
            }
            // **a line touching a curve traced in space at no point named**: the contact is an
            // unknown of its own there, which the drawing holds by a point on the curve — so the
            // refusal says how, rather than that the two are unrelated
            let traced_line = matches!((a, b), (EntKind::Line, EntKind::Traced)
                | (EntKind::Traced, EntKind::Line));
            if word == "tangent" && traced_line && w.sel("at").is_none() {
                let name = |i: usize| crate::syntax::ref_text(&w.ops[i]);
                let (curve, line) = match a {
                    EntKind::Traced => (name(0), name(1)),
                    _ => (name(1), name(0)),
                };
                return Err((w.word.span, format!(
                    "a line touches a curve in space at a point of it, which nothing here names: \
                     hold one on the curve and say the tangent there, `m in {curve}` and \
                     `{curve} tangent(at: m) {line}` — `m` the line's end, where the line leaves \
                     the curve"
                )));
            }
            if word == "touches" && traced_line {
                return Err((w.word.span, "`touches` holds a free curve drawn in a plane at a \
                    corner on a line: a free curve in space takes none yet".to_string()));
            }
            // a circle under an affine map is an ellipse (#357): carried by two pairs only
            if word == "mapped" && pairs == 3 && a == EntKind::Circle && b == EntKind::Circle {
                return Err((w.word.span, "under a map of three pairs a circle is an ellipse, \
                    which a circle cannot be: carry it by two pairs, the similarity".to_string()));
            }
            crate::constraints::infix_op(word, a, b, &sel).ok_or_else(|| {
                (w.word.span, format!("`{}` does not relate {} to {}", w.spelled(), a.a(), b.a()))
            })?
        }
        // only a gauge word is written as a call, and those were settled above
        Fixity::Call => return Err((w.word.span, format!("`{word}` is not a call"))),
    };
    // an entity in the parentheses, and one there that is an axis
    let in_parens = |axis: bool| w.args.iter().any(|a| matches!(a, crate::syntax::OpArg::Ent(r)
        if !axis || kind_of(r) == Some(EntKind::Axis)));
    let kind = match kind {
        // **an angle stated as another angle** (`l1 angle(l3, l4) l2`): the second pair of lines
        // stands in the parentheses where the number would, so the word between two lines is the
        // equality whenever its parentheses hold entities.  A kind states at most one number, so
        // a pair there can be nothing else — `op_args` has already read it as two references
        CKind::Angle if in_parens(false) => CKind::EqualAngle,
        // **the mirror in an axis** (`a symmetry(std.x) b`): the half turn about its line, in
        // space whatever the points are drawn in — an axis is a place, and has no page to mirror
        CKind::Symmetric if in_parens(true) => CKind::SymmetricAxis,
        k => k,
    };
    // the tangent at a point of a line is the line's direction (#251): `parallel`, the point
    // saying nothing a line does not
    if kind == CKind::Parallel && word == "tangent" {
        let mut along = w.clone();
        along.args.retain(|a| !matches!(a, crate::syntax::OpArg::Named(n, _) if n.text == "at"));
        return Ok((kind, along.assemble(kind)?));
    }
    // two rounds touching at an arc's own end (#952): the row reads a point, and the end's word is
    // that point of the arc written first
    if kind == CKind::TangentCirclesAt {
        let mut at = w.clone();
        for a in &mut at.args {
            let crate::syntax::OpArg::Named(n, v) = a else { continue };
            if let (true, Arg::Word(end)) = (n.text == "at", &*v) {
                let mut point = w.ops[0].clone();
                point.path.push(Seg::Field(Name { text: end.clone(), span: n.span }));
                *v = Arg::Ref(point);
            }
        }
        return Ok((kind, at.assemble(kind)?));
    }
    // what a contact holding a point there reads of its place is its frame, a rate of it (#365):
    // the tangent of a curve its rate along the line, written as the tangent it is; a surface's
    // normal (`perpendicular`), a plane or a line touching it (`tangent`), its section's circle
    // (`curvature`) — a traced surface's line touching it is told from a curve's tangent where
    // the body is known (`traced_contact`)
    if kind == CKind::Rate {
        let mut args = w.assemble(kind)?;
        let on = w.ops.first().and_then(kind_of);
        let to = w.ops.get(1).and_then(kind_of);
        let said = match (word, on, to) {
            ("tangent", _, Some(EntKind::Frame)) => "plane",
            ("tangent", Some(EntKind::Envelope), _) => "in_plane",
            ("tangent", ..) => "tangent",
            ("perpendicular", ..) => "normal",
            (_, _, Some(EntKind::Point)) => "centre",
            _ => "curvature",
        };
        let traced = on == Some(EntKind::Traced);
        args[4] = Some(Arg::Word(if traced { "u" } else { "t" }.to_string()));
        args[5] = Some(Arg::Word(said.to_string()));
        return Ok((kind, args));
    }
    if let Some(at) = w.key_span(crate::syntax::WITHIN).filter(|_| !kind.places()) {
        return Err((at, "an interval of a contact's place is of a line, an arc, a spline, a curve, \
            an envelope or a meshing: this contact has no `t` to bound".to_string()));
    }
    // the interval's marker is the flattener's, no selector of the kind's
    if kind.places() {
        let mut bare = w.clone();
        bare.args.retain(|a| !matches!(a, crate::syntax::OpArg::Named(n, _)
            if n.text == crate::syntax::WITHIN));
        return Ok((kind, bare.assemble(kind)?));
    }
    Ok((kind, w.assemble(kind)?))
}

/// **A rate of a contact** (#365): `rate(p over t) parallel l` and `perpendicular l` a `Rate`,
/// `rate(p over t) distance(d, along: l)` a `RateDistance` — the point's, over the slot `t` of the
/// contact holding it, which is what the contact holds it on (`constraints::seed_omitted` infers
/// it).
fn settle_rate(
    w: &crate::syntax::Written,
    kind_of: &dyn Fn(&Ref) -> Option<EntKind>,
) -> Result<(CKind, Vec<Option<Arg>>), (Span, String)> {
    let [rate] = &w.rates[..] else {
        return Err((w.word.span, "a relation reads one rate of a contact: two compared are read \
            in a body that runs over the formal they are along".to_string()));
    };
    if rate.op >= w.ops.len() || w.word.text == "equal" {
        return Err((w.word.span, "a rate compared with a rate or a length is read in a body that \
            runs over the formal it is along, never of a contact's slot".to_string()));
    }
    let held = "a rate of a contact is held along a direction or square to one, `rate(p over t) \
                parallel l` or `perpendicular l`, or measured along one, `rate(p over t) \
                distance(d, along: l)`";
    let point = &w.ops[rate.op];
    if kind_of(point) != Some(EntKind::Point) {
        return Err((point.span, "a rate of a contact is of the point the contact holds".to_string()));
    }
    let direction = |r: &Ref| match kind_of(r) {
        Some(EntKind::Line | EntKind::Axis) => Ok(Arg::Ref(r.clone())),
        _ => Err((r.span, format!("{held}: `{}` is no line or axis", crate::syntax::ref_text(r)))),
    };
    let over = Some(Arg::Word(rate.over.text.clone()));
    match (w.word.text.as_str(), w.ops.len()) {
        (word @ ("parallel" | "perpendicular"), 2) => {
            if !w.args.is_empty() {
                return Err((w.word.span, format!("`{word}` of a rate takes nothing in \
                    parentheses")));
            }
            let other = direction(&w.ops[1 - rate.op])?;
            let word = Some(Arg::Word(word.to_string()));
            Ok((CKind::Rate, vec![None, Some(other), Some(Arg::Ref(point.clone())), None, over, word]))
        }
        ("distance", 1) => {
            let along = w.args.iter().find_map(|a| match a {
                crate::syntax::OpArg::Named(n, Arg::Ref(r)) if n.text == "along" => Some(r),
                _ => None,
            });
            let (Some(along), Some((text, span)), 2) = (along, w.dim(), w.args_said()) else {
                return Err((w.word.span, format!("{held}: `distance(d, along: l)`, `l` a line or \
                    an axis")));
            };
            let d = Some(Arg::Dim { text: text.to_string(), span });
            Ok((CKind::RateDistance,
                vec![None, Some(direction(along)?), Some(Arg::Ref(point.clone())), d, None, over]))
        }
        _ => Err((w.word.span, format!("{held}, not `{}`", w.word.text))),
    }
}

/// How many pairs `mapped`'s parentheses hold (#357), each `source -> target` read as two
/// unlabelled references (`op_args`): three or two, or refused at the word — and 0 for every
/// other word.  `mirror:` reverses the turn of the two-pair similarity; three pairs say their
/// turn by where their targets stand.
fn mapped_pairs(w: &crate::syntax::Written) -> Result<usize, (Span, String)> {
    if w.word.text != "mapped" {
        return Ok(0);
    }
    let refs = w.args.iter().filter(|a| matches!(a, crate::syntax::OpArg::Ent(_))).count();
    let pairs = refs / 2;
    if refs % 2 != 0 || !(2..=3).contains(&pairs) {
        return Err((w.word.span, "`mapped` takes two or three pairs, each a point of the source \
            and where it goes: `q mapped(from -> a, to -> b, third -> c) p`, or two for the \
            similarity".to_string()));
    }
    if let (3, Some(at)) = (pairs, w.key_span("mirror")) {
        return Err((at, "`mirror:` reverses the similarity two pairs make: three pairs say \
            their turn by where their targets stand".to_string()));
    }
    Ok(pairs)
}

/// Whether a plane's membership (`p coincident P`, `l coincident P`) is of geometry drawn in `P`
/// already — itself or its twin there (§6.7) — so that the row would be identically zero.
fn drawn_on(sk: &Sketch, ckind: CKind, args: &[CArg]) -> bool {
    let on = |p: usize, plane: EntRef| sk.twin_in(p, plane.i()).is_some();
    match (ckind, args) {
        (CKind::PointOnPlane, [CArg::Ent(p), CArg::Ent(plane), ..]) => on(p.i(), *plane),
        (CKind::LineOnPlane, [CArg::Ent(l), CArg::Ent(plane), ..]) => {
            crate::model::edge_ends(sk, *l)
                .is_some_and(|(a, b)| on(a as usize, *plane) && on(b as usize, *plane))
        }
        _ => false,
    }
}

/// An E040 said once at its span, however many of a use's rows find it.
fn say_once(diags: &mut Vec<Diag>, span: Span, stmt: StmtId, message: String) {
    if !diags.iter().any(|d| d.span == span && d.message == message) {
        diags.push(Diag::within(Code::E040, span, stmt, message));
    }
}

/// **An instance named where a set or an entity is wanted** (#49, item 6): it stands for no solid
/// of its own, so the refusal names the ones it holds, `x.body` first where it has one.
fn whole_instance(cx: &Elab<'_>, o: &Ref) -> Option<String> {
    let name = &o.root.text;
    if !o.path.is_empty() || cx.res.lookup(o).is_some()
        || !cx.map.instances.iter().any(|i| i.prefix.strip_suffix('.') == Some(name)) {
        return None;
    }
    let mut solids = cx.res.solids_in(name);
    if let Some(body) = solids.iter().position(|s| s == "body") {
        solids = vec![solids.swap_remove(body)];
    }
    Some(an_instance(name, &solids))
}

/// What the instance `name` is told, named where a set or an entity is wanted: which of the solids
/// it holds, `solids`, to name.
pub(crate) fn an_instance(name: &str, solids: &[String]) -> String {
    let named = |s: &String| format!("`{name}.{s}`");
    match solids {
        [] => format!("`{name}` is an instance of a component, which is no point, set or solid \
                       itself: name what is meant in it, `{name}.NAME`"),
        [one] => format!("`{name}` is an instance of a component, not a solid: its solid is \
                          {}", named(one)),
        many => format!("`{name}` is an instance of a component, not a solid: name one of its \
                         solids, {}", many.iter().take(4).map(named).collect::<Vec<_>>().join(", ")),
    }
}

/// Why an entity of kind `is`, named `name`, does not fill a slot that wants `wants`.
pub(crate) fn wrong_kind(name: &str, is: EntKind, wants: SpecKind) -> String {
    format!("`{name}` is {}, and {} is wanted here", is.a(), wants.a())
}

/// A direction that is a plane, in place of its word `spelled` (`distance(…, along: n)`).
pub(crate) fn along_a_plane(spelled: &str) -> String {
    format!("a direction along a plane reads as one within it: its normal is `n`, against the \
             plane — `p {spelled} P`")
}

/// A relation stated: settled into a constraint and added to the sketch, its id returned — or
/// applied as a gauge, taken as a region's term, or refused, and no id. The steps below, in the
/// order each may end it.
pub(super) fn constrain(cx: &mut Elab<'_>, r: &Relation, st: &Stmt) -> Option<u32> {
    cx.came_to = Default::default();
    let id = settled(cx, r, st);
    super::set_uses::record(cx, r, id);
    // a set's own number is the set's, not each use's (#108): the full callout layout leaves it
    // out, and asking for the row draws it.  One written in place is this statement's
    if let Some(id) = id.filter(|_| r.used.as_ref().is_some_and(|u| !u.unnamed)) {
        if let Some(c) = cx.sk.constraint_mut(id) {
            c.elsewhere = true;
        }
    }
    if let Some(within) = id.and_then(|_| within_arc(cx, r)) {
        constrain(cx, &within, st);
    }
    id
}

/// Why nothing is outside a line, a curve or a plane, said of `p not in l`.
pub(crate) const NO_INSIDE: &str = "a line, a circle, an arc, a curve, an axis and a plane have no inside, so \
    no point is outside one: a point off it is a distance from it, `p distance(>= 1mm) l`, and off \
    the disc of a circle one from its centre";

/// What the notation's `in` relates (`member_of`).
pub(super) enum Member {
    /// Something drawn with no inside, read still as a region's side.
    Drawn,
    /// Two like things, or what nothing is outside of.
    Refused(String),
    /// A set, a solid, a face, or a contact already.
    Other,
}

/// What `w`, written `p in X` or `p not in X`, puts its first operand in, where that is an entity.
/// A frame that is no plane is a set neither way, and its own reader says so.
pub(super) fn member_of(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written) -> Member {
    let [a, b] = w.ops.as_slice() else { return Member::Other };
    let (Some(x), Some(y)) = (res.entity(sk, a), res.entity(sk, b)) else {
        return Member::Other;
    };
    let word = w.word.text.as_str();
    // (the point a set is read at is no point of the source's)
    let own = |r: &Ref| !r.root.text.contains('#');
    if matches!(word, "inside" | "coincident") && own(a) && own(b) {
        if let Some(m) = w.like_things(x.kind, y.kind) {
            return Member::Refused(m);
        }
    }
    if x.kind.holds_points() && y.kind == EntKind::Point {
        return Member::Refused(format!("{} is in no point: say the point is in it, `{} in {}`",
            x.kind.a(), crate::syntax::ref_text(b), crate::syntax::ref_text(a)));
    }
    let drawn = y.kind.holds_points()
        && (y.kind != EntKind::Frame || sk.frames[y.i()].planar());
    match word {
        "inside" if drawn => Member::Drawn,
        // as a set's body holds it (`Written::lower_side`)
        "coincident" if drawn && w.side().is_some_and(|(c, _)| c == crate::syntax::Cmp::Le) =>
            Member::Drawn,
        "outside" if drawn => Member::Refused(NO_INSIDE.to_string()),
        _ => Member::Other,
    }
}

/// **An arc is the arc, and no more of its circle** (#1922): `p in w` puts `p` on the circle and
/// bounds its place on it, as `p in(t in (0, 1)) w` does — this is the bound, stated after the
/// contact.  None where the statement says the place itself, where it states a derivative, or at
/// a point no row places.
fn within_arc(cx: &Elab<'_>, r: &Relation) -> Option<Relation> {
    let w = r.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Set)?;
    if !matches!(w.word.text.as_str(), "inside" | "coincident") || r.along.is_some()
        || !(w.args.is_empty() || w.side().is_some()) || !w.rates.is_empty() {
        return None;
    }
    let [p, on] = w.ops.as_slice() else { return None };
    let p = cx.res.entity(&cx.sk, p).filter(|p| p.kind == EntKind::Point)?;
    cx.res.entity(&cx.sk, on).filter(|w| w.kind == EntKind::Arc)?;
    if cx.probes.holds(p.i()) {
        return None;
    }
    let at = w.word.span;
    let mut within = w.clone();
    within.to_within(crate::syntax::Name { text: "t".into(), span: at }, crate::syntax::Cmp::In,
                     ("0".into(), at), Some(("1".into(), at)));
    Some(Relation { form: crate::syntax::RelationForm::Written(within), ..r.clone() })
}

/// `constrain`, but for what it came to recorded against the set's use that stated it.
fn settled(cx: &mut Elab<'_>, r: &Relation, st: &Stmt) -> Option<u32> {
    // a point a frame carries (#383): its `under:` and `seen_from:` read as the one motion node
    // the carried point's slot names
    if super::ranging::member(cx, r, st) {
        return None;
    }
    if let Some(carried) = carried_motion(cx, r, st) {
        return carried.and_then(|r| settled(cx, &r, st));
    }
    // a rate's relation is no row of the drawing, but what its family integrates by (#339 D3) —
    // but for a rate of a contact, which is a row like any other (#365)
    let contact_rate = r.form.written().is_some_and(|w| w.rates.iter().any(|x| x.slot));
    if r.reads_rate() && !contact_rate {
        rate_row(cx, r, st);
        return None;
    }
    let initially = r.initially;
    // the claim block it was written in, one claim per block and copy (#460)
    let witness = r.witness.map(|k| cx.witness_block(k, &st.path));
    // what the relation is, by what its operands resolve to (`shape`)
    let shape = r.form.written().map_or(Shape::Other, |w| shape(&cx.sk, &cx.res, w));
    // **the notation of sets against a face or a plane** (#783): `p in a`, `a` one face of a
    // solid, is on the face (`p in a.side` its material's side); `p in P`, `P` a plane, is no
    // side of it
    if let Some(w) = r.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Set) {
        let contact = || {
            let mut on = w.clone();
            on.to_contact();
            Relation { form: crate::syntax::RelationForm::Written(on), ..r.clone() }
        };
        let face = matches!(&shape, Shape::Face { face, .. } if !face.path.is_whole()
            && !face.surface && !face.smooth) && w.args.is_empty();
        if face && w.word.text == "outside" {
            let m = "a face has no inside, so nothing is outside it: off the side its \
                     material is on is `p not in a.side`";
            cx.diags.push(Diag::on(Code::E040, st, m.to_string()));
            return None;
        }
        if face && w.word.text == "inside" {
            return settled(cx, &contact(), st);
        }
        // **and against what is drawn** (#1922): `p in l` is on the line, on the circle, on the
        // arc and no more of its circle, in the plane — said here where only a name's own kind
        // tells it (a formal's, a path's)
        match member_of(&cx.sk, &cx.res, w) {
            Member::Drawn => return settled(cx, &contact(), st),
            Member::Refused(m) => {
                say_once(&mut cx.diags, w.word.span, st.id, m);
                return None;
            }
            Member::Other => {}
        }
    }
    // **and `p coincident l`, which that is written for** (#1922): told here of a name whose kind
    // only its own declaration says
    if let Some(w) = r.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Like) {
        let kind = |o: &crate::syntax::Ref| cx.res.entity(&cx.sk, o)
            .filter(|e| e.kind != EntKind::Frame || cx.sk.frames[e.i()].planar()).map(|e| e.kind);
        let kinds = match w.ops.as_slice() {
            [a, b] => kind(a).zip(kind(b)),
            _ => None,
        };
        if let Some(m) = kinds.and_then(|(a, b)| w.retired(a, b)) {
            say_once(&mut cx.diags, w.word.span, st.id, m);
            return None;
        }
    }
    if face_or_ends(cx, r, st, &shape) {
        return None;
    }
    // **a point inside or outside a plane is a bound** (§9.6): the point's ordinate along the
    // plane's normal from its origin, at most or at least zero
    if let (Shape::PlaneSide, Some(w)) = (&shape, r.form.written()) {
        let spatial = w.ops.iter().filter_map(|o| cx.res.entity(&cx.sk, o))
            .find(|e| e.kind == EntKind::Frame && !cx.sk.frames[e.i()].planar());
        if let Some(f) = spatial {
            let name = cx.map.name_of(f).cloned().unwrap_or_else(|| entity_name(f));
            let message = format!("`{name}` is a frame, which is no set: nothing is inside or \
                                   outside it (a plane is `plane(u: a, v: b)`)");
            cx.diags.push(Diag::on(Code::E040, st, message));
            return None;
        }
        let lowered = side_of_plane(r, w);
        return settled(cx, &lowered, st);
    }
    if solid_word(cx, r, st) {
        return None;
    }
    // the defined word it was written with, its operands the entities they name (§9.9) — but
    // for a set (§6.21), which is no entity and is named as written, and an instance whose frame
    // the word's body reads (#595), named as the instance
    let word = r.word.as_ref().and_then(|w| {
        let mut ops = Vec::new();
        let mut sets = w.sets.clone();
        for (i, o) in w.ops.iter().enumerate() {
            match cx.res.entity(&cx.sk, o) {
                Some(e) => ops.push(e),
                None if o.path.is_empty() && cx.res
                    .lookup(&Ref::new(crate::flatten::instance_frame(&o.root.text)))
                    .is_some() => sets.push((i, o.root.text.clone())),
                None => return None,
            }
        }
        sets.sort();
        Some(super::WordUse { word: w.word.clone(), ops, args: w.args.clone(), sets })
    });
    // a region's term is named by the set the region's body used, where it used one (#212):
    // `tip` for `p inside tip` in `region`'s body, else the region's own name
    let sets = r.word.as_ref().map_or(&[][..], |w| &w.through);
    let term_name = term_name(sets);
    // where a set's use was written, said there
    let used = r.word.as_ref().filter(|w| !w.sets.is_empty()).map(|w| w.span);
    let touch = set_words(cx, r, st, &word)?;
    // a set's body row stated as its derivative at a tangency's point (§6.21)
    // — what moves its point, or the kind a line was expected in place of
    let along = r.along.as_ref().map(|a| {
        let ent = |x: &Ref| cx.res.entity(&cx.sk, x);
        let toward = match &a.toward {
            crate::syntax::AlongBy::Line(l) => ent(l).map(|l| match l.kind {
                EntKind::Line => Ok(Toward::Line(l.i())),
                EntKind::Axis => Ok(Toward::Axis(l.i())),
                kind => Err(kind),
            }),
            crate::syntax::AlongBy::Chart(k) => Some(Ok(Toward::Chart { k: *k, axis: None })),
        };
        (ent(&a.point), toward, a)
    });
    // what reads the operands' planes: a set's body (§6.21), its derivative along a chart moving
    // its point out of any plane (only a set's body is stated as one)
    let chart = r.along.as_ref().is_some_and(|a| matches!(a.toward, crate::syntax::AlongBy::Chart(_)));
    // made by a set's body (§6.21): read before `r` is resolved into what it states
    let from_set = r.space;
    let reader = if chart {
        super::reading::Reader::Moved
    } else if r.space {
        super::reading::Reader::Set
    } else {
        super::reading::Reader::Drawn
    };
    let measured = r.form.written().is_some_and(|w| w.word.text == "length");
    let r = match r
        .resolve(&|o| cx.res.entity(&cx.sk, o).map(|e| match cx.sk.hung_curve(e) {
            // a free curve in space is measured as the curve it is (#138)
            Some(_) if measured => EntKind::Curve,
            _ => e.kind,
        }))
    {
        Ok(r) => r,
        Err(why) => {
            // an operand whose name is found but whose path past it names nothing (`o.plane` of
            // a point in space, #463) says why in its own words, at the operand — or, in a
            // word's body, where the word is used — rather than as an operand of no kind
            let past = r.form.written().and_then(|w| w.ops.iter().find_map(|o| {
                cx.res.lookup(o)?;
                let m = cx.res.operand(&cx.sk, o).err()?;
                let here = st.span.lo <= o.span.lo && o.span.hi <= st.span.hi;
                Some((if here { o.span } else { st.span }, m))
            }));
            let whole = || r.form.written().and_then(|w| w.ops.iter().find_map(|o| {
                let here = st.span.lo <= o.span.lo && o.span.hi <= st.span.hi;
                Some((if here { o.span } else { st.span }, whole_instance(cx, o)?))
            }));
            let named = past.is_none().then(whole).flatten();
            let (span, message) = past.or(named).unwrap_or(why);
            cx.diags.push(Diag::within(Code::E040, span, st.id, message));
            return None;
        }
    };
    let r = arcs_run_on(cx, r, st);
    let ckind = r.kind;
    if beside_an_arc(cx, &r.args, st) {
        return None;
    }
    // a gauge is applied, not added: it holds parameters or records a root choice, and there
    // is no constraint for the map to know it by.  A claim on one is refused below the way any
    // unclaimable kind is, so it is checked first.
    if ckind.gauge() {
        gauge(cx, &r, st);
        return None;
    }
    let spec = ckind.spec();
    let (mut args, mut left_out) = arguments(cx, &r, st)?;
    if let Some(message) = spatial_as_set(&cx.sk, &cx.map, ckind, &args) {
        cx.diags.push(Diag::on(Code::E040, st, message));
        return None;
    }
    // a plane's membership of what is drawn on it already holds by construction: no row.  The
    // point a plane touches a set at, and a set's body met by a point of the plane — the body is
    // a predicate, true of that point, where the same words said of it directly ask nothing
    // (E061)
    if (touch || from_set) && along.is_none() && drawn_on(&cx.sk, ckind, &args) {
        cx.came_to = super::set_uses::CameTo::Drawn;
        return None;
    }
    // a curve standing for a surface (a prism's side generating, `CurveE::extrusion`) is met in
    // space, by the point's place in the curve's view, whatever view the point is drawn in
    let ckind = match (ckind, args.get(1)) {
        (CKind::PointOnCurve, Some(CArg::Ent(e))) if cx.sk.curves[e.i()].extrusion => CKind::PointOnExtrusion,
        _ => ckind,
    };
    if ckind.word_slot().is_some() {
        if let Err((span, message)) =
            ordinate_operands(&cx.sk, &r, st, &mut args, &mut left_out)
        {
            cx.diags.push(Diag::within(Code::E040, span, st.id, message));
            return None;
        }
    }
    let (ckind, _, mut args, mut left_out) =
        across_views(cx, &r, st, (ckind, spec), args, left_out, reader)?;
    // a body traced in space (#326): a line touching a surface lies in its tangent plane, and a
    // curve's second place is held at none — the normal, a plane and a curvature are a surface's
    let ckind = match traced_contact(cx, ckind, &mut args, &mut left_out) {
        Ok(k) => k,
        Err(message) => {
            cx.diags.push(Diag::on(Code::E040, st, message));
            return None;
        }
    };
    if refused_value(cx, &r, st, ckind, ckind.spec(), &args) {
        return None;
    }
    let mut bound = inferred(cx, &r, st, ckind, &mut args, &left_out)?;
    // a flank said regular with no number is one with no fold: its least area factor at least
    // nothing (#345)
    let margin = ckind.dimension_slot().filter(|&i| ckind == CKind::RegularWithin && left_out[i]);
    if let (Some(i), None) = (margin, &bound) {
        args[i] = CArg::Num(0.0);
        bound = Some((crate::constraints::Bound { cmp: crate::syntax::Cmp::Ge, hi: None }, None));
    }
    // a claim's block draws what it asks of by equations, and a bound states none; one of a curve's
    // points is said in its own words (`ranging::range`), and where on a curve a witness is, an
    // arc's own ends among them, is judged with the block (`diagnose::witnessed`)
    if witness.is_some() && r.bound.is_some() && !ckind.places() && !super::ranging::reads(cx, &args) {
        let message = "a `claim { … }` block draws what it asks of by its equations, and a bound \
                       states none: claim it by itself, `claim a distance(<= 40mm) b`".to_string();
        cx.diags.push(Diag::on(Code::E040, st, message));
        return None;
    }
    let mut c = Constraint::new(ckind, args);
    c.claim = r.claim;
    c.witness = witness;
    c.initially = initially;
    // an interval runs upward from its low end, the number as settled
    if let (Some((b, at)), Some(i)) = (bound, ckind.dimension_slot()) {
        if b.hi.is_some_and(|hi| hi < c.args[i].num()) {
            let message = "an interval runs from its low end to its high end".to_string();
            let span = at.unwrap_or(st.span);
            cx.diags.push(Diag::within(Code::E040, span, st.id, message));
            return None;
        }
    }
    c.bound = bound.map(|(b, _)| b);
    if let Some(over) = r.over {
        c.over = Some(super::solids::stretch(cx, over, st)?);
    }
    c.class = r.class.clone();
    c.written = written(&r.args, r.kind.spec(), st, cx.doc)
        .or_else(|| called(&r.args, r.kind.spec()));
    if let Some(found) = along {
        // said once at the use, however many of the body's rows find it
        derivative(cx, st, &mut c, found, used.unwrap_or(st.span))?;
    }
    // a plane touching a curve in space passes through the point it touches at (#645): the
    // tangent it holds is a rate's row, and the incidence a row beside it, of one statement
    if c.kind == CKind::Rate && c.rate_word() == crate::contact_rate::Word::Holds {
        if let (Some(&CArg::Ent(plane)), Some(&CArg::Ent(at))) = (c.args.get(1), c.args.get(2)) {
            let mut on = Constraint::new(CKind::PointOnPlane, vec![CArg::Ent(at), CArg::Ent(plane)]);
            on.claim = c.claim;
            on.class = c.class.clone();
            let id = cx.sk.add_quiet(on);
            cx.map.say(id, word.clone());
            cx.map.record(st, super::source_map::Made::Con(id));
        }
    }
    let sought = c.kind == CKind::PointOnSpline && left_out[2];
    let id = region_or_row(cx, &r, st, c, term_name, sets)?;
    if sought {
        cx.sought.extend([id]);
    }
    cx.map.say(id, word);
    Some(id)
}

/// **A point a frame carries** (#383): `X coincident(under: f, seen_from: g, t == τ) x` is the
/// carried point over the motion node of `f` seen from `g` (`motions::reading`) — bound under a
/// key no source can spell, `#motion{n}`, so the slot reads it as the motion it is.  `None` for a
/// relation naming no `under:`, `Some(None)` where the reading was refused (said here), else the
/// relation as the slot reads it.  A carried point is at one roll: a relation over an interval of
/// it, `over t in (a, b)`, carries none (a face's patch swept is a region's term, `swept_term`).
fn carried_motion(cx: &mut Elab<'_>, r: &Relation, st: &Stmt) -> Option<Option<Relation>> {
    let w = r.form.written()?;
    if w.args.iter().any(|a| matches!(a, crate::syntax::OpArg::Over { .. })) {
        return None;
    }
    let named = |k: &str| w.args.iter().position(|a| matches!(a,
        crate::syntax::OpArg::Named(n, Arg::Ref(_)) if n.text == k));
    let seen = named("seen_from");
    let seen_ref = seen.and_then(|i| match &w.args[i] {
        crate::syntax::OpArg::Named(_, Arg::Ref(g)) => Some(g.clone()),
        _ => None,
    });
    // drawn in a jointed frame (#391 S3), `x in f`: carried by that frame to its value, whatever
    // `x` rides on — its drawing is where it stands, and the frame carries that
    let drawn_in = named(crate::syntax::DRAWN_IN);
    // slid along a line or an axis (#1056), `x at(along: l) d`, from where it is drawn too — an
    // instant's `along:`, no other relation's: a `coincident` stating a number
    let slid = named(crate::syntax::SLID_ALONG).filter(|_| w.word.text == "coincident"
        && w.args.iter().any(|a| matches!(a, crate::syntax::OpArg::Dim(..))));
    let Some(under) = named("under").or(drawn_in).or(slid) else {
        return riding_point(cx, r, w, seen, seen_ref.as_ref(), st);
    };
    let crate::syntax::OpArg::Named(_, Arg::Ref(under_ref)) = &w.args[under] else { return None };
    if under_ref.root.text.starts_with("#motion") {
        return None;
    }
    // what rides already is read where it rides (#383)
    let carried = w.ops.get(1).and_then(|o| cx.res.entity(&cx.sk, o));
    let riding = carried.filter(|_| drawn_in.is_none() && slid.is_none())
        .and_then(|x| super::motions::under_riding(&cx.sk, &cx.res, x));
    if let Some(why) = riding {
        cx.diags.push(Diag::within(Code::E040, under_ref.span, st.id, why));
        return Some(None);
    }
    // the instant is the frame's value
    let value = drawn_in.and_then(|_| super::motions::value_of(&cx.sk, &cx.res, under_ref));
    let sole = super::motions::sole(&cx.sk, &cx.map, st);
    let read = match slid {
        Some(_) => super::motions::slide(&mut cx.sk, &cx.res, under_ref),
        None if drawn_in.is_some() => super::motions::at_value(&mut cx.sk, &cx.res, under_ref),
        None => super::motions::reading(&mut cx.sk, &cx.res, under_ref,
                                        Seen::from(seen_ref.as_ref()), sole.as_deref()),
    };
    let m = match read {
        Ok(m) => m,
        Err(message) => {
            cx.diags.push(Diag::within(Code::E040, under_ref.span, st.id, message));
            return Some(None);
        }
    };
    // what is drawn in a driven frame is read at its value worked out, by the joint itself; a
    // point carried to a roll reads the frame's motion, the law carried in the row's constants
    // (#398 G) where it reads stated numbers alone
    let m = match (drawn_in, super::motions::drive_in(&cx.sk, m)) {
        (Some(_), _) => super::motions::undriven(&cx.sk, m),
        (None, Some(_)) => {
            if let Err(message) = crate::envelope::held::Moving::driven(&cx.sk, m) {
                cx.diags.push(Diag::within(Code::E080, under_ref.span, st.id, message));
                return Some(None);
            }
            m
        }
        (None, None) => m,
    };
    // and a frame the drawing moves is read off its march after the solve (#398 F)
    if let Some((f, over)) = super::motions::followed_in(&cx.sk, m) {
        cx.diags.push(Diag::within(Code::E080, under_ref.span, st.id,
                                   crate::motion::unread_march(&f, &over)));
        return Some(None);
    }
    let key = format!("#motion{m}");
    cx.res.of.insert(key.clone(), EntRef::new(EntKind::Motion, m));
    let mut w = w.clone();
    // the turn about a line and the slide along it are called by the line
    if let Some(l) = cx.res.entity(&cx.sk, under_ref).filter(|_| cx.sk.motions[m].about) {
        cx.map.read_as.insert(EntRef::new(EntKind::Motion, m), l);
    }
    // a slide's length, as the roll of its motion
    for a in w.args.iter_mut().filter(|_| slid.is_some()) {
        let crate::syntax::OpArg::Dim(text, span) = a else { continue };
        match super::motions::slid(&cx.sk, under_ref, text) {
            Ok(roll) => *text = roll,
            Err(message) => {
                cx.diags.push(Diag::within(Code::E103, *span, st.id, message));
                return Some(None);
            }
        }
    }
    if let crate::syntax::OpArg::Named(n, Arg::Ref(u)) = &mut w.args[under] {
        n.text = "under".into();
        *u = Ref { root: crate::syntax::Name { text: key, span: u.root.span }, path: Vec::new(),
                   span: u.span };
    }
    if let Some(i) = seen {
        w.args.remove(i);
    }
    w.args.extend(value.map(|(text, span)| crate::syntax::OpArg::Dim(text, span)));
    let mut out = r.clone();
    out.form = RelationForm::Written(w);
    Some(Some(out))
}

/// **A point read across frames at a roll** (#383): `X coincident(t == τ) x`, `x` and `X`
/// riding on different paths of frames, is `x` carried as `X`'s frames see it — the carried
/// point over `path(X)⁻¹·path(x)`, or over `x`'s path seen from the frame `seen_from:` names.
/// `None` where it is no such relation (no roll named, an operand no point, both riding alike),
/// which is then read as written.
fn riding_point(cx: &mut Elab<'_>, r: &Relation, w: &crate::syntax::Written, seen: Option<usize>,
                seen_ref: Option<&Ref>, st: &Stmt) -> Option<Option<Relation>> {
    use crate::syntax::OpArg;
    // a roll the relation owns, `t == τ`, or one it states, `at: τ` (#366)
    let rolls = w.args.iter().any(|a| matches!(a, OpArg::Slot { key, .. } if key.text == "t")
        || matches!(a, OpArg::Dim(..)));
    if w.word.text != "coincident" || w.ops.len() != 2 || !rolls {
        return None;
    }
    let ops: Vec<EntRef> = w.ops.iter().filter_map(|o| cx.res.entity(&cx.sk, o)).collect();
    let [at, x] = ops[..] else { return None };
    if at.kind != EntKind::Point || x.kind != EntKind::Point {
        return None;
    }
    let paths = super::motions::carriers(&cx.sk, &cx.res, x)
        .and_then(|p| Ok((p, super::motions::carriers(&cx.sk, &cx.res, at)?)));
    let (source, observer) = match paths {
        Ok(p) => p,
        Err(message) => {
            cx.diags.push(Diag::within(Code::E040, w.span, st.id, message));
            return Some(None);
        }
    };
    // a roll read off nothing that moves: said so, rather than as a slot `coincident` lacks —
    // a carried frame written without `under:` over a plane riding on nothing among them (#366)
    if seen_ref.is_none() && source.is_empty() && observer.is_empty() {
        let name = super::motions::name_of(&cx.res, x);
        cx.diags.push(Diag::within(Code::E040, w.span, st.id, format!(
            "a roll is read off a frame's motion, and {name} rides on none: name the frame it is \
             carried by, `under: f`, or draw it in that frame's block, `in f {{ … }}`")));
        return Some(None);
    }
    if seen_ref.is_none() && source == observer {
        return None;
    }
    let sk = &mut cx.sk;
    let m = (|| {
        let s = super::motions::carried(sk, &cx.res, &source)?;
        let o = match seen_ref {
            Some(g) => super::motions::frame_motion(sk, &cx.res, g, None)?,
            None => super::motions::carried(sk, &cx.res, &observer)?,
        };
        Ok::<_, String>(super::motions::seen_by(sk, s, o))
    })();
    let m = match m {
        Ok(Some(m)) => m,
        Ok(None) => return None,
        Err(message) => {
            cx.diags.push(Diag::within(Code::E040, w.span, st.id, message));
            return Some(None);
        }
    };
    let key = format!("#motion{m}");
    cx.res.of.insert(key.clone(), EntRef::new(EntKind::Motion, m));
    let mut w = w.clone();
    if let Some(i) = seen {
        w.args.remove(i);
    }
    let at = crate::syntax::Span::at(w.word.span.hi as usize);
    w.args.insert(0, OpArg::Named(crate::syntax::Name { text: "under".into(), span: at },
        Arg::Ref(Ref { root: crate::syntax::Name { text: key, span: at }, path: Vec::new(),
                       span: at })));
    let mut out = r.clone();
    out.form = RelationForm::Written(w);
    Some(Some(out))
}

/// **A spatial frame is no set** (#383): a plane is also a set the language relates — a point on
/// it, a distance between two, two parallel — and a frame declared bare is not, whatever axes it
/// has.  Why a relation naming one as a plane is refused, or `None`: an ordinate measured from a
/// frame's origin along its axes reads its chart, and is no set's.
fn spatial_as_set(sk: &Sketch, map: &SourceMap, kind: CKind, args: &[CArg]) -> Option<String> {
    if kind.word_slot().is_some() {
        return None;
    }
    kind.spec().iter().zip(args).find_map(|((_, k), a)| match a {
        CArg::Ent(e) if *k == SpecKind::Plane && e.kind == EntKind::Frame && !sk.frames[e.i()].planar() => {
            let name = map.name_of(*e).cloned().unwrap_or_else(|| entity_name(*e));
            Some(format!("`{name}` is a frame, which is no set: a point is drawn in it with \
                          `in {name}`, and measured from its origin along its axes \
                          (`p distance(d, along: u) {name}`); a plane is `plane(u: a, v: b)`"))
        }
        _ => None,
    })
}

/// `rate(x over s) word y` (#339 D3), kept beside the constraints (`Sketch::rates`): a rate is
/// of an axis's direction or of a point, and is held against a direction or a plane.
fn rate_row(cx: &mut Elab<'_>, r: &Relation, st: &Stmt) {
    let Some(w) = r.form.written() else { return };
    let said = |r: &Ref| super::source_map::public_path(&crate::syntax::ref_text(r));
    // a face family's rate is its first operand's, held as a direction against the second
    let ([x, y], [rate], "parallel" | "perpendicular") = (&w.ops[..], &w.rates[..],
        w.word.text.as_str()) else {
        cx.diags.push(Diag::on(Code::E040, st, "a face family holds a rate of its first operand \
            against a direction: `rate(x over s) parallel y` or `perpendicular y`".into()));
        return;
    };
    if rate.op != 0 || !w.args.is_empty() {
        cx.diags.push(Diag::on(Code::E040, st, "a face family holds a rate of its first operand \
            against a direction: `rate(x over s) parallel y` or `perpendicular y`".into()));
        return;
    }
    let over = rate.over.text.as_str();
    let formal = over.rsplit('.').next().unwrap_or(over);
    let text = format!("rate({} over {formal}) {} {}", said(x), w.word.text, said(y));
    let word = match w.word.text.as_str() {
        "parallel" => crate::model::RateWord::Parallel,
        _ => crate::model::RateWord::Perpendicular,
    };
    let mut refuse = |message: String| cx.diags.push(Diag::on(Code::E040, st, message));
    match (cx.res.entity(&cx.sk, x), cx.res.entity(&cx.sk, y)) {
        (Some(of), _) if !matches!(of.kind, EntKind::Axis | EntKind::Point) => refuse(format!(
            "`{text}`: a rate is of an axis's direction or of a point, and `{}` is {}",
            said(x), of.kind.a())),
        (_, Some(to)) if !matches!(to.kind, EntKind::Axis | EntKind::Line | EntKind::Frame) => {
            refuse(format!("`{text}`: a rate is held against a direction, an axis or a line, or \
                a plane, and `{}` is {}", said(y), to.kind.a()))
        }
        (Some(of), Some(to)) => {
            cx.sk.rates.push(crate::model::RateRow { of, word, to, over: over.to_string(), text })
        }
        _ => refuse(format!("`{text}` relates two things drawn: a rate of an axis or a point, \
            and a direction or a plane")),
    }
}

/// A contact with a body traced in space, read as its body runs over one formal or two (#326):
/// the kind it is, its curve's second place pinned at none.
fn traced_contact(cx: &Elab<'_>, kind: CKind, args: &mut Vec<CArg>, left_out: &mut Vec<bool>)
    -> Result<CKind, String> {
    // a rate of a point on a traced body (#365): a surface's tangent at a point is a line in its
    // tangent plane; a curve has no normal or section, and its curvature is a centre, which a
    // surface has not; a marched surface's curvature reads its
    // second derivatives, whose Jacobian is a third order the march does not carry (#339 D4)
    if kind == CKind::Rate {
        let Some(CArg::Ent(e)) = args.first() else { return Ok(kind) };
        let Some(t) = cx.sk.traced.get(e.i()).filter(|_| e.kind == EntKind::Traced) else {
            return Ok(kind);
        };
        let surface = t.formals() == 2;
        let word = match args.get(5) {
            Some(CArg::Str(w)) => w.clone(),
            _ => String::new(),
        };
        match word.as_str() {
            "tangent" if surface => args[5] = CArg::Str("in_plane".to_string()),
            // a plane touching a curve in space holds its tangent (#645)
            "plane" if !surface => args[5] = CArg::Str("holds".to_string()),
            "normal" | "curvature" if !surface => {
                return Err(format!("`{}` is a curve in space, which has a tangent at a point and \
                    no normal or section this relation reads: a surface has them; its curvature is \
                    a centre, `{} curvature(at: m) c` of a point `c`", t.name, t.name));
            }
            "centre" if surface => {
                return Err(format!("`{}` is a surface, which has no one centre of curvature at a \
                    point: the circle osculating its section by a plane is `curvature` of a circle",
                    t.name));
            }
            "curvature" if t.body.states_rate() => {
                return Err(format!("`{}` is marched by the method of lines, and its curvature is \
                    not yet read: its point, its tangent plane and its normal are", t.name));
            }
            _ => {}
        }
        return Ok(kind);
    }
    if kind == CKind::CurvePlace {
        if let Some(t) = args.get(1).and_then(|a| match a {
            CArg::Ent(e) if e.kind == EntKind::Traced => cx.sk.traced.get(e.i()),
            _ => None,
        }).filter(|t| t.formals() == 2) {
            return Err(format!("`{}` is a surface, where a point's place is two numbers: an \
                interval bounds a place along a curve", t.name));
        }
    }
    if kind.traced_contact().is_none() {
        return Ok(kind);
    }
    let at = if kind == CKind::PointOnTraced { 1 } else { 0 };
    let Some(CArg::Ent(e)) = args.get(at) else { return Ok(kind) };
    let Some(t) = cx.sk.traced.get(e.i()) else { return Ok(kind) };
    let surface = t.formals() == 2;
    if !surface {
        let s = kind.spec().iter().rposition(|(_, k)| k.is_param()).expect("a place");
        args[s] = CArg::Seed { value: 0.0, pinned: true };
        left_out[s] = false;
    }
    Ok(kind)
}

/// `shape` a term of a region solid, held where it is at most nothing.
pub(super) fn held(shape: crate::model::RegionShape) -> crate::model::RegionTerm {
    crate::model::RegionTerm::new(shape, crate::syntax::Cmp::Le,
                                  crate::model::TermNumber::stated(0.0))
}

/// **Outside a set** (#737 P3, `Shape::Outside`): `p outside q`, both a region solid's points —
/// `q` the point of the set `p` is outside of, which the flattener made (`sets::complement`) —
/// the complement of what holds at `q` (`RegionShape::Outside`), filled when the solid is built.
/// `None` where either is a drawn point, which is read as written.
fn outside_term(probes: &super::regions::Probes, point: EntRef, of: EntRef)
    -> Option<(usize, crate::model::RegionTerm)> {
    use crate::model::{RegionShape, Target};
    if !probes.terms.contains_key(&point.i()) || !probes.terms.contains_key(&of.i()) {
        return None;
    }
    let set = Target::Set { probe: of.i() as u32, terms: Vec::new() };
    Some((point.i(), held(RegionShape::Outside { set: Box::new(set) })))
}

/// A reference as its author wrote it: one off a call written in place reads a key no source has.
fn as_written(r: &Ref) -> String {
    let text = crate::syntax::ref_text(r);
    // (past the key: `#s4[0].0.#i9.f` is the call's `f`)
    match text.rsplit_once("#i").and_then(|(_, called)| called.split_once('.')) {
        Some((_, path)) => format!("Component(…).{path}"),
        None => text,
    }
}

/// **What a face occupies under a motion over an interval of its roll** (#737, `Shape::Swept`),
/// `p coincident(under: m, over t in (a, b)) sec` with `p` a region solid's point: the existential
/// over the roll, the region's term (`RegionShape::Swept`).  `under:` names a frame, or a line it
/// turns about (`motions::reading`).  The term, or why not and where — at `under:` where the
/// reading is refused, else the statement.
fn swept_term(cx: &mut Elab<'_>, s: &Swept, st: &Stmt)
    -> Result<(usize, crate::model::RegionTerm), (Option<Span>, String)> {
    let Swept { point: p, face: x, under, seen, key, ends, patch } = s;
    // a body, or a face's material side, swept: no patch, whatever the operand names
    if !patch {
        let t = &key.text;
        return Err((Some(x.span), format!("what `{x}` occupies over an interval of a roll is a solid of its \
            own here, a face's patch alone being swept among a set's other statements: name it, \
            `s := solid({{ q | some {t} in (a, b): q in {x} at(under: m) {t} }})`, and read it, \
            `p in s`", x = as_written(x))));
    }
    let Some([lo, hi]) = ends else {
        return Err((None, format!("a face swept by a motion is swept over an interval of its \
            roll written in place: `over {} in (a, b)`", key.text)));
    };
    let point = cx.res.entity(&cx.sk, p).filter(|e| e.kind == EntKind::Point);
    let Some(point) = point.filter(|e| cx.probes.terms.contains_key(&e.i())) else {
        return Err((None, format!("`{}` is a drawn point: what a face occupies over an interval \
            of a roll is read where a set is applied to a region solid's point (`solid(S)`); a \
            drawn point is carried to one roll, `t == τ`", p.root.text)));
    };
    let Some(face) = cx.res.entity(&cx.sk, x).filter(|e| e.kind == EntKind::Face) else {
        return Err((None, format!("`{}` is no face: a set over an interval of a roll is of a \
            face's patch, `some t in (a, b): p in sec at(under: m) t`", x.root.text)));
    };
    let roll = |t: &(String, Span)| -> Option<f64> {
        let arg = Arg::Dim { text: t.0.clone(), span: t.1 };
        to_arg(&cx.sk, &cx.res, SpecKind::Angle, &arg).ok().as_ref()
            .and_then(|a| super::regions::settled_number(a, &cx.sk))
    };
    let (Some(a), Some(b)) = (roll(lo), roll(hi)) else {
        return Err((None, format!("`({}, {})` is no interval of angles stated: a roll's ends are \
                                   numbers no unknown reads", lo.0, hi.0)));
    };
    // one that turns from its face is a sweep of the evaluator's, held to the same (`revolve`)
    if a > b {
        return Err((None, super::solids::runs_back(&lo.0, &hi.0)));
    }
    // over the declared parameter where the interval's roll is that one, and not where it is the
    // set's own (`some r in (a, b)`), which moves nothing of the drawing
    let sole = super::motions::sole(&cx.sk, &cx.map, st)
        .filter(|o| o.rsplit('.').next() == Some(key.text.as_str()));
    // the set's solid may stand in a moving frame's block, which sees the face swept (#398 E)
    let seen = match (seen, cx.probes.seen.get(&point.i())) {
        (_, Some(Err(why))) => return Err((Some(x.span), why.clone())),
        (None, Some(Ok(block))) => Seen { by: Some(block), block: true },
        _ => Seen::from(seen.as_ref()),
    };
    let m = super::motions::reading(&mut cx.sk, &cx.res, under, seen, sole.as_deref())
        .map_err(|message| (Some(under.span), message))?;
    let shape = crate::model::RegionShape::Swept { motion: m as u32, roll: [a, b],
                                                   face: face.i() as u32 };
    Ok((point.i(), held(shape)))
}

/// **A region's point against a face** (#183 F1), where an edge ends (F7), against a drawn face
/// (#737 P1), what a face occupies over an interval of a roll or outside a set (#737): a term of
/// the region, read off the body — whether the relation was one, taken or refused.
fn face_or_ends(cx: &mut Elab<'_>, r: &Relation, st: &Stmt, shape: &Shape) -> bool {
    let Some(w) = r.form.written() else { return false };
    let probes = &cx.probes;
    let term = match shape {
        Shape::Swept(s) => swept_term(cx, s, st),
        Shape::Outside { point, of } => {
            let Some(t) = outside_term(probes, *point, *of) else { return false };
            Ok(t)
        }
        Shape::Face { point, face } => face_term(&cx.sk, &cx.res, w, *point, face, probes)
            .map_err(|m| (None, m)),
        Shape::Ends { point, edge, reach } => ends_term(w, *point, *edge, *reach, probes).map_err(|m| (None, m)),
        // a point `some` binds on a face ([0.212]): within its loops, on its plane
        Shape::Section { point, face } if w.word.text == "coincident" && w.args.is_empty()
            && probes.binders.contains_key(&point.i()) => {
            use crate::model::{RegionShape, RegionTerm, TermNumber};
            use crate::vocab::Cmp;
            let nothing = TermNumber::stated(0.0);
            let within = RegionTerm::new(RegionShape::Section { face: face.i() as u32 }, Cmp::Le,
                                         nothing.clone());
            let plane = RegionShape::Plane { along: *face, from: u32::MAX, sign: 1.0 };
            let on = RegionTerm { hi: Some(0.0), ..RegionTerm::new(plane, Cmp::In, nothing) };
            cx.probes.terms.get_mut(&point.i()).expect("a probe's terms").extend([within, on]);
            return true;
        }
        Shape::Section { point, face } => {
            super::regions::section_term(&cx.sk, &cx.res, w, *point, *face, probes)
                .map_err(|m| (None, m))
        }
        Shape::PlaneSide | Shape::Other => return false,
    };
    // a solid its sweep is refused for says nothing of its own (`solids::build::region`)
    if let (Shape::Swept(s), Err(_)) = (shape, &term) {
        cx.probes.refused.extend(cx.res.entity(&cx.sk, &s.point).map(|p| p.i()));
    }
    match term {
        Ok((probe, t)) => cx.probes.terms.get_mut(&probe).expect("a probe's terms").push(t),
        Err((None, message)) => cx.diags.push(Diag::on(Code::E040, st, message)),
        Err((Some(at), message)) => cx.diags.push(Diag::within(Code::E040, at, st.id, message)),
    }
    true
}

/// **A word that relates two solids is a claim, judged and never solved** (§9.8).  Picked up by
/// the solids phase: nothing here has a kernel, and saying so twice would report one statement
/// twice.  And `outside` anywhere but a plane's side is refused.  Whether it was either.
fn solid_word(cx: &mut Elab<'_>, r: &Relation, st: &Stmt) -> bool {
    let Some(w) = r.form.written() else { return false };
    if w.word.text == "outside" {
        let m = "a point not in a set is `p not in S`; before a plane's normal, `p distance(>= \
                 0mm, along: n) P`";
        let message = m.to_string();
        cx.diags.push(Diag::on(Code::E040, st, message));
        return true;
    }
    crate::constraints::solid_word(&w.word.text).is_some() || faces_touch(&cx.sk, &cx.res, w)
}

/// **Whether `w` says two faces of solids touch** (#1895), or was meant to: `touches` with a face,
/// or a solid, to either side.  Between a free curve and a line it is that curve's constraint.
pub(super) fn faces_touch(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written) -> bool {
    w.word.text == "touches" && w.ops.len() == 2 && w.ops.iter().any(|o| match res.operand(sk, o) {
        Ok(Operand::Face(_)) => true,
        Ok(Operand::Ent(e) | Operand::Body(e)) => e.kind == EntKind::Solid,
        _ => false,
    })
}

/// What a set's use may be: a set's points are points — `coincident` puts one on it, `inside` and
/// `outside` one in it or out of it, and nothing else (§6.21) — and only a plane touches a set,
/// at a point the word names (#145), each said once at the use, in its words, and none of its
/// rows stated (`None`). Else whether the use is a plane's touch: what it states besides the
/// tangency — the apex and the point on the plane — is stated only where the drawing does not
/// draw them there.
fn set_words(
    cx: &mut Elab<'_>, r: &Relation, st: &Stmt, word: &Option<super::WordUse>,
) -> Option<bool> {
    let point_word = |w: &&crate::syntax::Worded| {
        matches!(w.word.as_str(), "coincident" | "inside" | "outside" | "in" | "not in")
    };
    if let (Some(w), Some(found)) = (r.word.as_ref().filter(point_word), word) {
        if let (Some(&op), Some((_, set))) = (found.ops.first(), w.sets.first()) {
            if op.kind != EntKind::Point && w.laid.is_none() {
                let at = w.span;
                let m = format!("`{set}` is a set of points, and `{}` puts a point on it, not {}",
                    w.word, op.kind.a());
                say_once(&mut cx.diags, at, st.id, m);
                return None;
            }
        }
    }
    let touching = r.word.as_ref().filter(|w| w.word == "tangent" && w.sets.len() == 1);
    if let (Some(w), Some(found)) = (touching, word) {
        let set = &w.sets[0].1;
        let wrong = match (found.ops.first().map(|e| e.kind), w.args.is_empty()) {
            (Some(EntKind::Frame), true) => Some(format!(
                "a plane touches a set at a point, which the word names: `P tangent(at: m) {set}`"
            )),
            (Some(kind), false) if kind != EntKind::Frame => Some(format!(
                "a set is touched at a point by a plane, `P tangent({}) {set}`, not by {}",
                w.args,
                kind.a()
            )),
            _ => None,
        };
        if let Some(m) = wrong {
            say_once(&mut cx.diags, w.span, st.id, m);
            return None;
        }
    }
    Some(touching.is_some_and(|w| !w.args.is_empty()))
}

/// A gauge applied (`apply_gauge`) — but a claim on one refused, as any unclaimable kind is.
fn gauge(cx: &mut Elab<'_>, r: &ResolvedRelation<'_>, st: &Stmt) {
    if r.claim {
        cx.diags.push(Diag::on(
            Code::E040,
            st,
            format!(
                "`{}` is judged by nothing a claim can weigh: it holds a number or picks a \
                 root, and adds no row for the diagnosis to rank",
                crate::syntax::snake(r.kind.name())
            ),
        ));
        return;
    }
    apply_gauge(cx, r, st);
}

/// An end of the interval of a contact's place along a spline or a curve (#109), read as a pin of
/// it is: a number in the curve's own parameter, an angle's in degrees and a length's in the
/// document's units.
fn place_number(sk: &Sketch, text: &str, on: EntRef) -> Result<CArg, (Code, String)> {
    let parsed = expr::parse_in(text, sk.units).map_err(|e| (Code::E040, e.to_string()))?;
    let read = expr::eval(&parsed.body, &Default::default()).ok();
    let value = match read.filter(|a| a.free.is_none()) {
        Some(a) => {
            let along = crate::constraints::along_dim(sk, on);
            Some(a.taken(along, "t").map_err(|e| (Code::E103, e))?.c)
        }
        None => None,
    };
    value.map(CArg::Num).ok_or_else(|| (Code::E040, format!("`{text}` reads an unknown, and the \
        interval of a place along a curve is between numbers")))
}

/// Every slot of the kind's spec converted (`to_arg`), with which the source left out — or the
/// first refused, said at its argument.
fn arguments(
    cx: &mut Elab<'_>, r: &ResolvedRelation<'_>, st: &Stmt,
) -> Option<(Vec<CArg>, Vec<bool>)> {
    let (sk, res) = (&cx.sk, &cx.res);
    let ckind = r.kind;
    let spec = ckind.spec();
    let mut args: Vec<CArg> = Vec::with_capacity(spec.len());
    let mut left_out = vec![false; spec.len()];
    for (i, (name, kind)) in spec.iter().enumerate() {
        let given = r.args.get(i).and_then(|a| a.as_ref());
        let Some(a) = given else {
            left_out[i] = true;
            args.push(written_end(sk, ckind, i, &args, ckind.default_arg(i)));
            continue;
        };
        // a selector's value has no span of its own, so a complaint about one is shown at the key
        let where_ = |a: &Arg| {
            arg_span(a).or_else(|| r.written.and_then(|w| w.key_span(name))).unwrap_or(st.span)
        };
        // an ordinate's second operand may be the plane it is measured from (`p distance(d,
        // along: u) P`), which `ordinate_operands` reads as that plane's origin below
        let kind = match (ckind.word_slot(), i, a) {
            (Some(_), 1, Arg::Ref(r))
                if res.entity(sk, r)
                    .is_some_and(|e| e.kind == EntKind::Frame) => &SpecKind::Plane,
            // a carried point's roll, stated, is an angle (#366)
            (_, _, Arg::Dim { .. }) if ckind.roll_slot() == Some(i) => &SpecKind::Angle,
            _ => kind,
        };
        // a pin that is a length along what it is on, in the unit of the file it is written in
        let mut said = std::borrow::Cow::Borrowed(a);
        if let Arg::Seed { value, pinned, dim, whose } = a {
            // a traced curve's `u` may be written `t`, as a spline's is
            let t = r.written.and_then(|w| w.key_span("t")).filter(|_| *name == "u");
            let want = crate::constraints::place_dim(sk, ckind, i, &args);
            let what = if t.is_some() { "t" } else { name };
            let read = expr::Aff::kept(*value, *dim, whose.clone());
            match want.map(|w| read.taken(w, what)) {
                Some(Err(m)) => {
                    let at = t.unwrap_or_else(|| where_(a));
                    cx.diags.push(Diag::within(Code::E103, at, st.id, m));
                    return None;
                }
                Some(Ok(v)) => said = std::borrow::Cow::Owned(Arg::seed(v.c, *pinned)),
                None => {}
            }
        }
        let a = &*said;
        let read = match (ckind, a) {
            (CKind::CurvePlace, Arg::Dim { text, .. }) => place_number(sk, text, args[1].ent()),
            _ => to_arg(sk, res, *kind, a),
        };
        match read.map(|v| written_end(sk, ckind, i, &args, v)) {
            Ok(v) => {
                // the word is one of the kind's own, or it is a typo: unchecked, anything that
                // was not `start` silently meant `end` (issue #48, item 4)
                if let (Some(words), CArg::Str(w)) = (ckind.words(i), &v) {
                    // the empty word is the slot's own default and says nothing — a selector
                    // nobody wrote (issue #48, item 4), which the printers leave out again
                    if !w.is_empty() && !words.contains(&w.as_str()) {
                        cx.diags.push(Diag::within(
                            Code::E040,
                            where_(a),
                            st.id,
                            format!(
                                "`{name}` is {}, not `{w}`",
                                crate::syntax::one_of(words)
                            ),
                        ));
                        return None;
                    }
                }
                // a carried point's roll, stated, keeps its text, a number written too: what
                // says it is stated and not the seed of an unknown (`Constraint::stated_roll`)
                let v = match (v, a) {
                    (CArg::Num(n), Arg::Dim { text, .. }) if ckind.roll_slot() == Some(i) => {
                        CArg::Expr(expr::Expr::new(expr::bare(text), n))
                    }
                    (v, _) => v,
                };
                args.push(v)
            }
            // a point a tangent is at that names nothing may be an end's word misspelt (#251):
            // `at: banana` once silently meant `end`, and is said as both it could have been
            Err((Code::E101, _)) if *name == "at" && ckind.is_tangency() && kind.takes_ref() => {
                let what = match a {
                    Arg::Ref(r) => crate::syntax::ref_text(r),
                    other => crate::syntax::sel_text(other),
                };
                let arc = |x: &Arg| {
                    matches!(x, Arg::Ref(o) if res.entity(sk, o).is_some_and(|e| e.kind == EntKind::Arc))
                };
                let ends = match r.args.first().and_then(|a| a.as_ref()).is_some_and(arc) {
                    true => format!("{}, or ", crate::syntax::one_of(&["start", "end"])),
                    false => String::new(),
                };
                let message =
                    format!("`at` is {ends}a point on what is touched, and `{what}` names nothing");
                cx.diags.push(Diag::within(Code::E040, where_(a), st.id, message));
                return None;
            }
            // a direction that names nothing is a word misspelt, more likely than an entity
            Err((Code::E101, _)) if ckind.word_slot().is_some() && i == 2 => {
                let what = match a {
                    Arg::Ref(r) => crate::syntax::ref_text(r),
                    other => crate::syntax::sel_text(other),
                };
                let message = no_direction(&what, r.written);
                // a retired word is said at the key, as every word the slot will not take is
                // (#268); `level(x)` has none, and is said at the word
                let at = match crate::constraints::retired_word(&what) {
                    Some(_) => r.written.and_then(|w| w.key_span("along")),
                    None => None,
                };
                let at = at.unwrap_or_else(|| where_(a));
                cx.diags.push(Diag::within(Code::E040, at, st.id, message));
                return None;
            }
            Err((code, msg)) => {
                cx.diags.push(Diag::within(
                    code,
                    where_(a),
                    st.id,
                    format!("{}: {msg}", name),
                ));
                return None;
            }
        }
    }
    Some((args, left_out))
}

/// **Two lines joined at an end lie on one line when the other end of the second does** (#904 B5):
/// the end they share is on both, its row identically zero, so the statement is that of the far
/// end alone.
fn joined(sk: &Sketch, ckind: CKind, args: &mut [CArg]) -> CKind {
    let (CKind::LineOnLine, [CArg::Ent(a), CArg::Ent(b)]) = (ckind, &*args) else { return ckind };
    let ends = |l: &EntRef| [sk.lines[l.i()].p1, sk.lines[l.i()].p2];
    let on = ends(a);
    let far = match ends(b).map(|p| on.contains(&p)) {
        [true, _] => ends(b)[1],
        [_, true] => ends(b)[0],
        _ => return ckind,
    };
    let (far, a) = (EntRef::point(far as usize), *a);
    args[0] = CArg::Ent(far);
    args[1] = CArg::Ent(a);
    CKind::PointOnLine
}

/// **Across views, a word means the relation in space**: the planes its operands' points are
/// drawn in (`reading`) decide it, and the statement is the kind in space from here on — or
/// refused, where the word has no meaning there or a selector says nothing there. A point drawn
/// in several planes is read in the one its reader is drawn in first (§6.7) — but a projection
/// relates two planes by definition, each operand read in its own.
#[allow(clippy::type_complexity)]
fn across_views(
    cx: &mut Elab<'_>,
    r: &ResolvedRelation<'_>,
    st: &Stmt,
    (ckind, spec): (CKind, &'static [(&'static str, SpecKind)]),
    mut args: Vec<CArg>,
    left_out: Vec<bool>,
    reader: super::reading::Reader,
) -> Option<(CKind, &'static [(&'static str, SpecKind)], Vec<CArg>, Vec<bool>)> {
    let was = ckind;
    let ckind = joined(&cx.sk, ckind, &mut args);
    let spec = if ckind == was { spec } else { ckind.spec() };
    if ckind != CKind::Project {
        super::reading::read_twins(&cx.sk, &mut args);
    }
    let said = |i: usize| left_out.get(i) != Some(&true);
    // at a chain's joint a line and an arc run on, which is one root of the tangency's two (0.273)
    let joint = if cx.doc.stmt(st.id).is_some_and(|s| s.chained.threads()) {
        at_joint(&cx.sk, ckind, &args)
    } else {
        None
    };
    let runs_on = |cx: &Elab<'_>, k: CKind| {
        joint.clone().filter(|a| {
            crate::constraints::Constraint::new(k, a.clone()).runs_along(&cx.sk).is_some()
        }).map(|a| (k, k.spec(), a, vec![false; 3]))
    };
    match super::reading::in_space(&cx.sk, ckind, &args, said, reader) {
        Ok(None) => runs_on(cx, CKind::RunsOn).or(Some((ckind, spec, args, left_out))),
        Ok(Some((k, a, l))) => runs_on(cx, CKind::RunsOn3).or(Some((k, k.spec(), a, l))),
        Err((key, message)) => {
            // a selector that says nothing there is said at its key, a word with no meaning there
            // at the statement
            let at = key.and_then(|k| r.written.and_then(|w| w.key_span(k)));
            // a direction of the view at hand, over an origin that is another's
            let ents: Vec<EntRef> = args.iter()
                .filter_map(|a| match a { CArg::Ent(e) => Some(*e), _ => None }).collect();
            let named = |e: EntRef| cx.map.name_of(e).map(|n| crate::vocab::public_path(n))
                // a frame's own datum, bound under no name its body says
                .or_else(|| cx.map.keys().filter(|(_, x)| *x == e)
                    .find_map(|(k, _)| Some(format!("std.{}", crate::flatten::frame_datum(k)?.1))));
            let meant = match key {
                Some(_) => None,
                None => super::reading::origin_of_another(&cx.sk, &ents, &named),
            };
            let message = message + &meant.unwrap_or_default();
            cx.diags.push(Diag::within(
                if key.is_some() { Code::E040 } else { Code::E062 },
                at.unwrap_or(st.span),
                st.id,
                message,
            ));
            None
        }
    }
}

/// Two arcs tangent at the end a chain's joint names (`TangentCirclesAt`) as the joint states it, the
/// walk running on through it (`TangentArcsAt`, 0.273); anything else as it is, the same words
/// written of two arcs among them, which hold where they double back too.
fn arcs_run_on<'a>(cx: &Elab<'_>, mut r: ResolvedRelation<'a>, st: &Stmt) -> ResolvedRelation<'a> {
    let end = r.written.and_then(|w| w.args.iter().find_map(|a| match a {
        crate::syntax::OpArg::Named(n, v @ Arg::Word(_)) if n.text == "at" => Some(v.clone()),
        _ => None,
    }));
    let arc = |a: &Option<Arg>| matches!(a, Some(Arg::Ref(o))
        if cx.res.entity(&cx.sk, o).is_some_and(|e| e.kind == EntKind::Arc));
    if let (CKind::TangentCirclesAt, Some(end), [a, b, _]) = (r.kind, end, &r.args[..]) {
        if arc(a) && arc(b) && cx.doc.stmt(st.id).is_some_and(|s| s.chained.threads()) {
            (r.kind, r.args) = (CKind::TangentArcsAt, vec![a.clone(), b.clone(), Some(end)]);
        }
    }
    r
}

/// A line and an arc tangent at an end of one, as `RunsOn` states it: the line, the arc and which
/// end of the line they share.  `None` for any other kind, or a point that is no end of the line.
fn at_joint(sk: &Sketch, kind: CKind, args: &[CArg]) -> Option<Vec<CArg>> {
    let (k, l) = match kind {
        CKind::TangentArcLine => (0, 1),
        CKind::TangentLineCircleAt => (1, 0),
        _ => return None,
    };
    let at = crate::constraints::Constraint::new(kind, args.to_vec()).contact_point(sk)?;
    let line = &sk.lines[args[l].ent().i()];
    // an arc in space is drawn over points of its own, each tied to the one it is written with
    let ties = sk.arcs.get(args[k].ent().i()).filter(|_| args[k].ent().kind == EntKind::Arc)
        .and_then(|a| a.round.as_ref()).map_or(&[][..], |r| &r.ties);
    let at = ties.iter().find(|t| t[0] as usize == at).map_or(at, |t| t[1] as usize);
    let end = match [line.p1, line.p2].map(|p| sk.twinned(p as usize, at)) {
        [true, false] => "p1",
        [false, true] => "p2",
        _ => return None,
    };
    Some(vec![args[l].clone(), args[k].clone(), CArg::Str(end.into())])
}

/// The numbers a kind refuses by value, each said where written: whether one was.
fn refused_value(
    cx: &mut Elab<'_>,
    r: &ResolvedRelation<'_>,
    st: &Stmt,
    ckind: CKind,
    spec: &[(&'static str, SpecKind)],
    args: &[CArg],
) -> bool {
    let sk = &cx.sk;
    // a magnitude stated negative: the kernel would square the sign away and the drawing show
    // the positive, so the document and the drawing would disagree about what the thing is
    // **A number that says which way is a word** (§9.2, issue #48 item 4).  Where the sign was a
    // *convention about a side* — a distance measured from a line, which the kernel cannot tell
    // one side of from the other — it is now `side: left`, and the number is a magnitude whose
    // negative is refused below, whatever it was arrived at: a component handed `v: -hw` is
    // caught at the call rather than quietly placed on the other side.  Where the sign is
    // *arithmetic* — the run and the rise, measured from the first point to the second, and the
    // directed angle — the number is signed and no word says it again (#76), because there a
    // component computes it: `dy` is a coordinate and `alphaL` is a bank leaning the other way.
    // two directions in space turn neither way: the cosine their angle is read by is even, and a
    // sign would go nowhere (#76)
    if ckind == CKind::Angle3 && written_number(&args[2], sk).unwrap_or(args[2].num()) < 0.0 {
        let at = r.args.get(2).and_then(|a| a.as_ref()).and_then(arg_span)
            .filter(|s| s.lo < s.hi).unwrap_or(st.span);
        cx.diags.push(Diag::within(Code::E040, at, st.id, "the angle between two directions in space \
            is unsigned, and cannot be negative: with an axis to read the turn about it has a \
            sign, `angle(-30deg, about: a)`".to_string()));
        return true;
    }
    if ckind.magnitude() {
        if let Some(i) = spec.iter().position(|(_, k)| *k == SpecKind::Length) {
            let v = written_number(&args[i], sk).unwrap_or(args[i].num());
            if v < 0.0 {
                // where the type has a side to name, the minus was *saying* which side, and the
                // word is where that belongs (issue #48, item 4) — so the message names it
                // rather than leaving a reader to guess what a positive would have meant
                let fix = match ckind.side_words() {
                    // the word that means what the minus meant — the one the table gives −1 — and
                    // the key it is written under
                    Some((slot, table)) => format!(
                        ", and which way is a word: write `{}({}, {}: {})`",
                        ckind.operator().map(|(w, _)| w).unwrap_or("distance"),
                        crate::syntax::num(-v),
                        spec[slot].0,
                        table.iter().find(|(_, s)| *s < 0.0).map(|(n, _)| *n).unwrap_or("")
                    ),
                    None => String::new(),
                };
                cx.diags.push(Diag::within(
                    Code::E040,
                    r
                        .args
                        .get(i)
                        .and_then(|a| a.as_ref())
                        .and_then(arg_span)
                        .unwrap_or(st.span),
                    st.id,
                    format!(
                        "{} is a magnitude and cannot be negative{fix}",
                        crate::model::article(&crate::syntax::snake(ckind.name()))
                    ),
                ));
                return true;
            }
        }
    }
    // **an angle in space at 0 or half a turn** is parallel said by a cosine, which does not move
    // there: the row is a double root, and the regular statement is `parallel`, its sense the
    // seed's.  Refused by value as a negative magnitude is — a stated number; one an unknown
    // moves is read where it is, never here
    if ckind == CKind::Angle3 {
        if let Some(i) = spec.iter().position(|(_, k)| *k == SpecKind::Angle) {
            let cos = match &args[i] {
                // the text as written, in the document's degrees
                CArg::Expr(_) => written_number(&args[i], sk).map(|deg| deg.to_radians().dcos()),
                // a number already in the kernels' radians
                a => Some(a.num().dcos()),
            };
            if cos.is_some_and(|c| c.abs() > 1.0 - 1e-12) {
                cx.diags.push(Diag::within(
                    Code::E040,
                    r.args.get(i).and_then(|a| a.as_ref()).and_then(arg_span).unwrap_or(st.span),
                    st.id,
                    "an angle in space of 0 or 180 degrees says the two are parallel, and \
                     is read by a cosine that does not move there: write `parallel`, \
                     and the seed says which way"
                        .to_string(),
                ));
                return true;
            }
        }
    }
    // `distance` between two circles is the radial gap between *concentric* ones — a kernel
    // that reads two radii and neither centre (`AnnularDistance`).  Written over two circles
    // centred apart, it says nothing about the gap a person meant and then duplicates the two
    // radii it does read (#43.21), so it is refused with the reading it has.
    if ckind == CKind::AnnularDistance {
        let centre = |e: EntRef| sk.children(e).first().copied();
        if centre(args[0].ent()) != centre(args[1].ent()) {
            cx.diags.push(Diag::on(
                Code::E040,
                st,
                "`distance` between two circles is the radial gap between concentric \
                 ones, and these are centred on different points — dimension the \
                 centres, or make the circles concentric"
                    .to_string(),
            ));
            return true;
        }
    }
    // a claim is judged, never solved for, so it may own no unknown — `CKind::claimable` is the
    // rule, shared with the document readers; elaboration's job is only to give it a span
    if r.claim && !ckind.claimable() {
        cx.diags.push(Diag::on(
            Code::E040,
            st,
            format!(
                "`{}` carries an unknown of its own, and a claim may add none",
                crate::syntax::snake(ckind.name())
            ),
        ));
        return true;
    }
    false
}

/// The inferred slots the source left out — read off the geometry, the one place that rule
/// lives, shared with the document reader and the bindings' constraint records — and what the
/// model refuses once they are in, in its own words, given this statement's span; then the bound
/// its number is (`bound_of`).  `None` where refused.
#[allow(clippy::type_complexity)]
fn inferred(
    cx: &mut Elab<'_>,
    r: &ResolvedRelation<'_>,
    st: &Stmt,
    ckind: CKind,
    args: &mut [CArg],
    left_out: &[bool],
) -> Option<Option<(crate::constraints::Bound, Option<Span>)>> {
    let (sk, map) = (&cx.sk, &cx.map);
    let name = |e: EntRef| map.name_of(e).cloned().unwrap_or_else(|| entity_name(e));
    if let Err(message) = crate::constraints::on_the_arc(ckind, args, &name) {
        cx.diags.push(Diag::on(Code::E040, st, message));
        return None;
    }
    if let Err(message) = seed_omitted_named(sk, ckind, args, |i| left_out[i], &name) {
        // a curve laid on a face it is drawn in the plane of, or a plane beside: nothing to state,
        // or nothing that can be (#1394)
        let laid = match &st.kind {
            crate::ir::Operation::Relation(r) => r.word.as_ref().filter(|w| w.laid.is_some()),
            _ => None,
        };
        if let (Some(w), Some(off)) = (laid, crate::constraints::drawn_off(sk, ckind, args)) {
            if off.abs() > 1e-9 {
                let (curve, face) = (crate::syntax::ref_text(&w.ops[0]), &w.sets[0].1);
                let view = sk.plane_of(args[0].ent().i()).map_or_else(String::new, |v| sk.plane_name(v));
                let off = crate::expr::reading(crate::constraints::SpecKind::Length, off.abs());
                say_once(&mut cx.diags, w.span, st.id, format!(
                    "`{curve}` is drawn in {view}, and `{face}` lies {off} {} off it: draw it in a \
                     view on that face, or in one free to move there", sk.units.name()));
            }
            return None;
        }
        // asked only of a statement refused for that: another's arguments may be no geometry
        let run = message.ends_with(&crate::constraints::no_run_text(""))
            .then(|| crate::constraints::no_run(sk, &Constraint::new(ckind, args.to_vec())));
        match run.flatten() {
            Some(l) => {
                let said = super::no_run::said(sk, map, cx.doc, l, (st.span, Some(st.id)));
                super::no_run::once(&mut cx.diags, said);
            }
            _ => cx.diags.push(Diag::on(Code::E061, st, message)),
        }
        return None;
    }
    match bound_of(sk, &cx.res, r, ckind, args) {
        Ok(b) => Some(b),
        Err((code, span, message)) => {
            cx.diags.push(Diag::within(code, span.unwrap_or(st.span), st.id, message));
            None
        }
    }
}

/// A set's body row stated as its derivative at a tangency's point (§6.21): one derivative per
/// use, the geometry the use made, under its prefix, moving with it. `None` where the row is
/// stated not at all — it reads nothing the use moves, or is refused, said once at `used`.
fn derivative(
    cx: &mut Elab<'_>,
    st: &Stmt,
    c: &mut Constraint,
    found: (Option<EntRef>, Option<Result<Toward, EntKind>>, &crate::syntax::Along),
    used: Span,
) -> Option<()> {
    let diags = &mut cx.diags;
    let mut say = |m: String| say_once(diags, used, st.id, m);
    let (Some(p), Some(toward), a) = found else { return None };
    let toward = match toward {
        Ok(t) => t,
        Err(kind) => {
            say(format!("a set is touched by a line, not {}", kind.a()));
            return None;
        }
    };
    let (sk, map) = (&mut cx.sk, &cx.map);
    let d = *cx.duals.entry(a.key.clone()).or_insert_with(|| {
        let made = a.made.iter().flat_map(|m| map.ents_under(m));
        sk.add_dual(p.i(), toward, made.filter(|&e| e != p).collect())
    });
    match c.differentiable(sk, d) {
        Ok(true) => c.along = Some(d),
        // a row that reads nothing the use moves holds still as it moves: no derivative
        Ok(false) => return None,
        Err(m) => {
            say(m);
            return None;
        }
    }
    Some(())
}

/// **A ball or a cylinder an unknown shrinks is still there** (#1920) for the point `c` puts at a distance
/// from it, once offset again: the point is as far from its centre as the offsets after each amount to, a
/// bound beside the row, which the solution is held to.  `through` is `OpArg::Through`, read.
fn still_there(cx: &mut Elab<'_>, r: &ResolvedRelation<'_>, c: &Constraint,
               through: &[crate::model::TermNumber]) -> Result<(), String> {
    let slot = c.kind.dimension_slot().expect("a distance is a number");
    let Some((w, (last, span))) = r.written.and_then(|w| Some((w, w.dim()?))) else { return Ok(()) };
    let end = term_number(&c.args[slot], &cx.sk, SpecKind::Length);
    // (its own radius, the first, is the set as written)
    for ((text, _), n) in w.through().iter().zip(through).skip(1) {
        let mut held = c.clone();
        held.args[slot] = match &end {
            // the unknown alike in both, what is left is a number stated
            Some(e) if e.free == n.free => CArg::Num(e.c - n.c),
            _ => {
                let arg = Arg::Dim { text: format!("({last}) - ({text})"), span };
                to_arg(&cx.sk, &cx.res, SpecKind::Length, &arg).map_err(|_| format!("`{text}` may \
                    shrink a set to nothing, which is not known before it is offset again"))?
            }
        };
        held.bound = Some(crate::constraints::Bound { cmp: crate::vocab::Cmp::Ge, hi: None });
        cx.sk.add_quiet(held);
    }
    Ok(())
}

/// The constraint added, its id returned — but a bound a set put on a region solid's probe is a
/// term of the solid, never a row (§6.21), and an offset a set put on its number (F4) one too.
fn region_or_row(
    cx: &mut Elab<'_>, r: &ResolvedRelation<'_>, st: &Stmt, mut c: Constraint, term_name: String,
    sets: &[String],
) -> Option<u32> {
    if let Err(message) = super::ranging::range(cx, &mut c) {
        cx.diags.push(Diag::on(Code::E040, st, message));
        return None;
    }
    // what a set's body says of its point is no row, whose number the solve's reading checks
    let of_a_set = super::envelopes::probe_reader(&cx.sk, &c).is_some()
        || super::regions::bound_by(&cx.sk, &c, &cx.probes).is_some()
        || probe_of(&cx.sk, &c, &cx.probes).is_some();
    if let (true, Some(i)) = (of_a_set, c.kind.dimension_slot()) {
        let kind = c.kind.dimension_kind();
        if let Err(message) = super::regions::of_slot(&c.args[i], &cx.sk, kind, c.spec()[i].0) {
            cx.diags.push(Diag::on(Code::E103, st, message));
            return None;
        }
    }
    let grow = match r.written.and_then(|w| w.grow()) {
        None => None,
        Some((text, span)) => {
            let arg = crate::syntax::Arg::Dim { text: text.clone(), span: *span };
            let read = to_arg(&cx.sk, &cx.res, SpecKind::Length, &arg).ok();
            match read.as_ref().and_then(|a| term_number(a, &cx.sk, SpecKind::Length)) {
                Some(g) => Some(g),
                None => {
                    let message = "an offset is stated or reads one unknown of the drawing";
                    cx.diags.push(Diag::on(Code::E040, st, message.into()));
                    return None;
                }
            }
        }
    };
    // what the number came to after each offset but the last, of a set offset more than once (#1920)
    let mut through = Vec::new();
    for (text, span) in r.written.map_or(&[][..], |w| w.through()) {
        match super::regions::length_term(&cx.sk, &cx.res, text, *span) {
            Ok(n) => through.push(n),
            Err(_) => {
                let message = "an offset is stated or reads one unknown of the drawing";
                cx.diags.push(Diag::on(Code::E040, st, message.into()));
                return None;
            }
        }
    }
    // what a set's body states at its envelope's hidden point is the surface the envelope reads
    // (#283), never a row
    if let Some(e) = super::envelopes::probe_reader(&cx.sk, &c) {
        let one = super::regions::one_offset(&cx.sk, &c, &through, &term_name);
        let read = match grow {
            _ if one != Ok(true) => Err(one.err().unwrap_or_else(||
                crate::solid::region::offsets::not_one(&term_name))),
            Some(_) => Err("an envelope's set is a surface, not one grown from another".into()),
            None => super::envelopes::set_shape(&mut cx.sk, &c, e),
        };
        if let Err(message) = read {
            cx.diags.push(Diag::on(Code::E040, st, message));
        }
        return None;
    }
    // what a quantifier's relation states at the set's point and the points it binds ([0.212]):
    // read together once every one is stated (`regions::settle_bound`)
    if let Some(read) = super::regions::bound_by(&cx.sk, &c, &cx.probes) {
        match read {
            Ok(_) if grow.is_some() => cx.diags.push(Diag::on(Code::E040, st, "an offset is of \
                a cone's surface or a plane's, not of what some points of sets put a point in"
                .into())),
            Ok(g) => {
                let b = &mut cx.probes.bound[g];
                b.at.get_or_insert_with(|| (st.clone(), term_name));
                b.stated.push(c);
            }
            Err(message) => cx.diags.push(Diag::on(Code::E040, st, message)),
        }
        return None;
    }
    if let Some(probe) = probe_of(&cx.sk, &c, &cx.probes) {
        // a point `some` binds on a line (a segment's), its distance from it at nothing: the set
        // it ranges over may be no solid's ([0.212])
        let on_line = matches!(c.kind, CKind::PointOnLine3 | CKind::PointOnLine)
            && c.bound.is_none();
        let term = match on_line && cx.probes.binders.contains_key(&probe) {
            true => {
                let shape = crate::model::RegionShape::Cylinder { about: c.args[1].ent() };
                let at = crate::model::TermNumber::stated(0.0);
                Ok(crate::model::RegionTerm { name: term_name,
                    ..crate::model::RegionTerm::new(shape, crate::vocab::Cmp::Le, at) })
            }
            false if c.bound.is_none() =>
                Err(super::regions::surface_refused(c.kind, &cx.probes, probe, sets)),
            false => region_term(&cx.sk, &c, probe, grow, term_name)
                .map(|t| crate::solid::region::offsets::taken(t, through)),
        };
        match term {
            Ok(t) => cx.probes.terms.get_mut(&probe).expect("a probe's terms").push(t),
            Err(message) => {
                // said once: with no term left its solid is not refused again for want of one, nor a
                // set that states two surfaces for the second (#1954)
                cx.probes.refused.insert(probe);
                let second = c.bound.is_none() && sets.last()
                    .is_some_and(|s| !cx.probes.told.insert((probe, s.clone())));
                let diag = Diag::on(Code::E040, st, message);
                // (nor the same sentence of the same line for a second copy of a component)
                if !second && !cx.diags.iter().any(|d| d.span == diag.span && d.message == diag.message) {
                    cx.diags.push(diag);
                }
            }
        }
        return None;
    }
    if grow.is_some() {
        let message = "an offset of a cone is a region solid's: a point is put at a distance from \
                       one by its foot on it"
            .to_string();
        cx.diags.push(Diag::on(Code::E040, st, message));
        return None;
    }
    // a set shrunk away to nothing has no distance from it, however it is grown after (#1920)
    match super::regions::one_offset(&cx.sk, &c, &through, &term_name) {
        Ok(true) => {}
        Ok(false) => {
            if let Err(message) = still_there(cx, r, &c, &through) {
                cx.diags.push(Diag::on(Code::E040, st, message));
                return None;
            }
        }
        Err(message) => {
            cx.diags.push(Diag::on(Code::E040, st, message));
            return None;
        }
    }
    Some(cx.sk.add_quiet(c))
}

/// **An entity given where a kind is asked for is of that kind**, refused at the argument once
/// the elaborator knows what the name it was given is: a `path` formal's (#251), a line, an arc,
/// a circle, a spline or a curve, what a point runs along — or a curve traced in space, a body
/// over one formal (#363 S1), never a surface; an interface's entity member's (§8.1 [0.84]), the
/// kind it declares.
pub(super) fn kinds(sk: &Sketch, map: &SourceMap, given: &[crate::flatten::KindAsked],
                    diags: &mut Vec<Diag>) {
    for k in given {
        let Some(e) = map.ent_named(&k.target) else { continue };
        let fits = match k.ty {
            // (a curve drawn in space is a curve: a free one, or a point traced over one formal)
            crate::syntax::Ty::Ent(EntKind::Curve) => e.kind == EntKind::Curve || traced_curve(sk, e),
            // (and a point traced over two is a surface)
            crate::syntax::Ty::Ent(EntKind::Surface) => e.kind == EntKind::Surface
                || e.kind == EntKind::Traced && !traced_curve(sk, e),
            crate::syntax::Ty::Ent(want) => e.kind == want,
            _ => e.kind.runs_along() || traced_curve(sk, e),
        };
        if fits {
            continue;
        }
        let message = match &k.asked {
            None => format!(
                "`{}` is a path — a line, an arc, a circle, a spline, a curve or a curve traced \
                 in space — not {}",
                k.what, said_kind(e)
            ),
            Some(wanted) => {
                let is = match k.ty {
                    crate::syntax::Ty::Ent(_) if traced_curve(sk, e) => EntKind::Curve.a(),
                    crate::syntax::Ty::Ent(_) if e.kind != EntKind::Traced => e.kind.a(),
                    _ => said_kind(e),
                };
                format!("`{}` is {is}, {wanted}", k.what)
            }
        };
        // (what a component gives is said at its definition, however many instances it has)
        if diags.iter().any(|d| d.span == k.span && d.message == message) {
            continue;
        }
        diags.push(Diag::new(Code::E103, k.span, None, message));
    }
}

/// What `e` is, with its article, where it was refused as a path: a body traced in space refused
/// there runs over two formals, a surface.
pub(super) fn said_kind(e: EntRef) -> String {
    match e.kind {
        EntKind::Traced => "a surface traced in space".to_string(),
        k => k.a(),
    }
}

/// Whether `e` is a curve traced in space: a body running over one formal (#326), which a point
/// runs along as it runs along a spline (#363 S1).
pub(super) fn traced_curve(sk: &Sketch, e: EntRef) -> bool {
    e.kind == EntKind::Traced && sk.traced.get(e.i()).is_some_and(|t| t.formals() == 1)
}

/// **A tangent at a point reads the place of the contact holding the point** (#251): `g
/// tangent(at: m) l` over a spline or a curve says which way the line runs where `m` is on `g`,
/// and that is a contact's to say. One with none is refused, naming the statement it wants.
pub(super) fn tangents_at(sk: &Sketch, map: &SourceMap, diags: &mut Vec<Diag>) {
    for c in &sk.constraints {
        let Some((slots, at, on)) = c.tangent_at() else { continue };
        let place: Vec<Option<u32>> = slots.iter().map(|&t| match c.args[t] {
            CArg::Param(p) => Some(p),
            _ => None,
        }).collect();
        // a rate shares the first of its contact's unknowns, the slot it runs over (#365)
        let reads = |h: Vec<u32>| {
            let h = c.reads_place(&h);
            h.len() >= place.len() && h.iter().zip(&place).all(|(&a, &b)| Some(a) == b)
        };
        // a place bounded is any one contact's of them, the one it is stated beside (#109)
        let held = match c.kind {
            CKind::CurvePlace => sk.places_holding(at, on).any(reads),
            _ => sk.holding(at, on).is_some_and(reads),
        };
        // a free curve's own ends are on it with no contact to say so
        let held = held || sk.free_curve_end(on, at).is_some();
        let Some(site) = map.site_of_constraint(c.id).filter(|_| !held) else { continue };
        let name = |e: EntRef| {
            let written = |n: &String| format!("`{}`", super::source_map::public_path(n));
            map.name_of(e).map_or_else(|| e.kind.a(), written)
        };
        let (m, g) = (name(EntRef::point(at)), name(on));
        // what is taken there: an envelope's normal or its section's curvature, else the tangent
        let what = match c.kind {
            CKind::Rate | CKind::RateDistance => {
                use crate::contact_rate::Word;
                let meshing = c.rate_source() == Some(crate::constraints::RateSource::Meshing);
                match c.rate_word() {
                    Word::Normal if meshing => "common normal",
                    Word::Normal => "normal",
                    Word::Curvature | Word::Centre => "curvature",
                    Word::Plane | Word::InPlane => "tangent plane",
                    Word::Holds => "tangent",
                    Word::Parallel if meshing => "path of contact",
                    _ if matches!(&c.args[5], CArg::Str(w) if w == "tangent") => "tangent",
                    _ => "rate",
                }
            }
            _ => "tangent",
        };
        diags.push(Diag::within(
            Code::E040,
            site.span,
            site.stmt,
            format!(
                "the {what} at {m} is taken where a contact holds {m} on {g}, and none does: \
                 state `{} in {}`",
                m.trim_matches('`'),
                g.trim_matches('`')
            ),
        ));
    }
}

/// **What a written relation is, by what its operands resolve to** (#188): the one reading
/// `constrain` and the claims about solids ask, so neither detects the shapes again.
pub(in crate::program) enum Shape {
    /// A point against a solid's faces (#183 F1): `p inside F`, `p outside F`, `p distance(…)
    /// F`, `p coincident F.surface`.
    Face { point: EntRef, face: crate::model::FaceRef },
    /// A point `inside` (or `outside`) where the edge a set is ends (#183 F7): `p inside S.ends`.
    /// (or how far that edge's faces reach beside it, `reach`, #1931)
    Ends { point: EntRef, edge: EntRef, reach: bool },
    /// A point `inside` or `outside` a plane (§9.6): a bound.
    PlaneSide,
    /// A point against a drawn face (#737 P1): `p inside sec`, `p distance(<= d, along: n) sec`.
    Section { point: EntRef, face: EntRef },
    /// What a face occupies under a motion over an interval of its roll (#737): `p
    /// coincident(under: m, over t in (a, b)) sec`, whatever its operands — what they are is the
    /// term's to say (`swept_term`), each refused there by what it is.
    Swept(Swept),
    /// A point outside the point of a set (#737 P3), `p outside q`: a region's term where both
    /// are a region solid's points (`sets::complement`), else read as written.
    Outside { point: EntRef, of: EntRef },
    Other,
}

/// What a face swept over an interval of a roll was written with (`Shape::Swept`): its two
/// operands, what it is under and seen from, and the interval as written.
pub(in crate::program) struct Swept {
    point: Ref,
    face: Ref,
    under: Ref,
    seen: Option<Ref>,
    key: crate::syntax::Name,
    ends: Option<[(String, Span); 2]>,
    /// the face's patch itself (`coincident`), or what is `inside` its operand
    patch: bool,
}

impl Swept {
    /// `w` as a face swept over an interval of a roll, where it names one and what it is under.
    fn of(w: &crate::syntax::Written) -> Option<Swept> {
        use crate::syntax::OpArg;
        let [point, face] = w.ops.as_slice() else { return None };
        let named = |k: &str| w.args.iter().find_map(|a| match a {
            OpArg::Named(n, Arg::Ref(r)) if n.text == k => Some(r.clone()),
            _ => None,
        });
        let (key, ends) = w.args.iter().find_map(|a| match a {
            OpArg::Over { key, ends } => Some((key.clone(), ends.clone())),
            _ => None,
        })?;
        Some(Swept { point: point.clone(), face: face.clone(), under: named("under")?,
                     seen: named("seen_from"), key, ends, patch: w.word.text == "coincident" })
    }
}

/// What `w` is (`Shape`): a face swept over an interval of a roll, whatever its operands; else a
/// point first, then a solid's faces, where an edge ends, a plane or another point.
pub(in crate::program) fn shape(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written) -> Shape {
    if let Some(s) = Swept::of(w) {
        return Shape::Swept(s);
    }
    let [p, f] = w.ops.as_slice() else { return Shape::Other };
    let Some(point) = res.entity(sk, p).filter(|e| e.kind == EntKind::Point) else {
        return Shape::Other;
    };
    let Ok(of) = res.operand(sk, f) else { return Shape::Other };
    if let Operand::Ent(q) = &of {
        if w.word.text == "outside" && w.args.is_empty() && q.kind == EntKind::Point {
            return Shape::Outside { point, of: *q };
        }
    }
    // a side as written or as a set's body carries it (`Written::side`, #192)
    let side = w.side().is_some();
    // the words a region's point is read against a face by
    let reads = matches!(w.word.text.as_str(), "inside" | "outside" | "distance" | "coincident");
    match of {
        Operand::Ends(edge) if side => Shape::Ends { point, edge, reach: false },
        Operand::Reach(edge) if side => Shape::Ends { point, edge, reach: true },
        Operand::Ent(e) if side && e.kind == EntKind::Frame => Shape::PlaneSide,
        Operand::Ent(e) if reads && e.kind == EntKind::Face => Shape::Section { point, face: e },
        _ if reads => of.faces().map_or(Shape::Other, |face| Shape::Face { point, face }),
        _ => Shape::Other,
    }
}

/// `p inside P` / `p outside P` between a point and a plane (`Shape::PlaneSide`), as what it says
/// (§9.6): the point's ordinate along `P`'s normal from `P.origin`, at most zero (behind the
/// normal) or at least zero.
fn side_of_plane(r: &Relation, w: &crate::syntax::Written) -> Relation {
    use crate::syntax::{Arg as A, Name, OpArg, RelationForm, Written};
    // as written or as a set's body carries it (`Written::side`, #192); grown by a distance
    // (§6.21, F4): `side: outside` at most `d` before it, `side: inside` at most `d` behind it
    let (cmp, level) = w.side().expect("a side");
    let at = w.word.span;
    let name = |t: &str| Name { text: t.to_string(), span: at };
    let level = level.map_or_else(|| "0".to_string(), |(d, _)| d);
    let args = vec![
        OpArg::Bound { cmp, span: at, hi: None, grow: None },
        OpArg::Dim(level, at),
        OpArg::Named(name("along"), A::Word("n".to_string())),
    ];
    let written = Written { word: name("distance"), args, ..w.clone() };
    Relation { form: RelationForm::Written(written), ..r.clone() }
}

/// The bound a relation's number is, where it is one (§9.6), and where it is written, checked: a
/// kind whose number the drawing can be read for (`CKind::boundable`), stated or claimed alike, its
/// interval's high end a number.  The low end is the constraint's own number, read as any dimension
/// is.
fn bound_of(
    sk: &Sketch,
    res: &Resolver,
    r: &ResolvedRelation<'_>,
    ckind: CKind,
    args: &[CArg],
) -> Result<Option<(crate::constraints::Bound, Option<Span>)>, (Code, Option<Span>, String)> {
    let Some((cmp, hi)) = &r.bound else { return Ok(None) };
    let cmp = *cmp;
    let at = r.written.and_then(|w| w.args.iter().find_map(|a| match a {
        crate::syntax::OpArg::Bound { span, .. } => Some(*span),
        _ => None,
    }));
    match ckind {
        // an angle written in a view is signed: bounded, it would be a half-plane, not a cone's
        // wedge, which a set's body says (read in space, §6.21)
        CKind::Angle => {
            let mut m = "an angle in a view is signed, and bounded would be a half-plane: a \
                         region within an angle of a line is a cone's, `std.sets.Cone`, whose \
                         angle is read in space, unsigned".to_string();
            if r.claim {
                m += "; the angle two lines came to is claimed as measured, `claim angle(l1, l2) \
                      <= 20deg`";
            }
            return Err((Code::E040, at, m))
        }
        k if !k.boundable() => {
            return Err((Code::E040, at, format!(
                "a bound is read off a distance, a length, a radius or an ordinate, and `{}` states \
                 a number it holds",
                crate::syntax::snake(k.name())
            )))
        }
        _ => {}
    }
    let hi = match hi {
        None => None,
        // in the number's own kind: an angle's in radians
        Some(a) => {
            let not = || {
                (Code::E040, arg_span(a), format!("`{}` is not a number", crate::syntax::sel_text(a)))
            };
            let v = match (ckind, a) {
                (CKind::CurvePlace, Arg::Dim { text, .. }) => place_number(sk, text, args[1].ent()),
                _ => to_arg(sk, res, ckind.dimension_kind(), a),
            };
            let v = match v {
                Err((Code::E103, m)) => return Err((Code::E103, arg_span(a), m)),
                v => v.ok(),
            }.ok_or_else(not)?;
            // the low end is a row's own number, checked with every row's
            if let (Some(i), false) = (ckind.dimension_slot(), ckind == CKind::CurvePlace) {
                super::regions::of_slot(&v, sk, ckind.dimension_kind(), ckind.spec()[i].0)
                    .map_err(|m| (Code::E103, arg_span(a), m))?;
            }
            // nothing would say how the bound moves with it (#1898)
            if matches!(&v, CArg::Expr(e) if crate::expr::has_limits(&e.text)) {
                return Err((Code::E103, arg_span(a), "an interval's upper end is one number, and \
                    this has limits: write two bounds, `distance(>= a)` and `distance(<= b)`".into()));
            }
            Some(settled_number(&v, sk).ok_or_else(not)?)
        }
    };
    Ok(Some((crate::constraints::Bound { cmp, hi }, at)))
}

/// **An ordinate's operands, read** (`docs/ordinate-plan.md`): a plane's own direction is
/// measured from its origin, so `q distance(d, along: u) P` is the ordinate from `P.origin` to
/// `q` along `P.u` (`P`'s normal for `n`) and the arguments are rewritten so — between two points
/// `u` and `v` are the view's they are both drawn in, the plane at hand (#268); a direction written
/// as a reference is an axis or a line, never a plane (a word of the table that is also the name of
/// a direction where it is written is refused before, `flatten::resolve::shadowed`).  Its number is
/// a dimension whatever it comes to, zero written so as much as one a name or an expression comes to.
fn ordinate_operands(
    sk: &Sketch,
    r: &ResolvedRelation<'_>,
    st: &Stmt,
    args: &mut [CArg],
    left_out: &mut [bool],
) -> Result<(), (Span, String)> {
    use crate::constraints::Toward;
    let ckind = r.kind;
    let level = ckind == CKind::Level;
    let at_key = r.written.and_then(|w| w.key_span("along")).unwrap_or(st.span);
    let word = crate::constraints::ordinate_word(ckind, args).to_string();
    let toward = Toward::of(&word);
    let spell = |d: &str| match level {
        true => format!("level({d})"),
        false => format!("distance(…, along: {d})"),
    };
    // a direction written as a reference is one a line runs along; a plane's is said in its word
    if let CArg::Ent(t) = &args[2] {
        if t.kind == EntKind::Frame {
            return Err((at_key, along_a_plane(&spell("n"))));
        }
    }
    let plane = match &args[1] {
        CArg::Ent(e) if e.kind == EntKind::Frame => Some(e.i()),
        _ => None,
    };
    match (plane, toward) {
        (Some(pl), Some(t)) if t.of_plane() => {
            if level && t == Toward::PlaneN {
                return Err((st.span, "a point level with a plane's origin along its normal is on \
                    the plane: `p in P`".to_string()));
            }
            let Some(p) = sk.frames[pl].chart.as_ref() else {
                return Err((at_key, "a frame with no axes of its own is measured along none: \
                    name `f.u`, `f.v` or `f.origin` where they are placed".to_string()));
            };
            let along = match t {
                Toward::PlaneU => EntRef::axis(p.u as usize),
                Toward::PlaneV => EntRef::axis(p.v as usize),
                _ => EntRef::frame(pl),
            };
            args[1] = args[0].clone();
            args[0] = CArg::Ent(EntRef::point(p.origin as usize));
            args[2] = CArg::Ent(along);
            left_out[2] = false;
        }
        (Some(_), _) => {
            return Err((at_key, format!(
                "against a plane the direction is one of its own: `{}`, `{}` or `{}`",
                spell("u"),
                spell("v"),
                spell("n")
            )));
        }
        // `u` and `v` between two points are the view's they are drawn in (`Toward::in_view`);
        // a normal is a plane's alone
        (None, Some(t)) if t.in_view().is_none() => {
            return Err((at_key, format!(
                "`{word}` is a plane's own direction, measured from its origin: the plane is the \
                 second operand, `p {} P`",
                spell(&word)
            )));
        }
        _ => {}
    }
    Ok(())
}

/// Whether a dimension's text is a zero written as one: `0`, `0mm`, `-0.0` — not a name or an
/// expression that comes to it.
pub(crate) fn written_zero(text: &str, units: crate::units::Units) -> bool {
    let text = &expr::unhomed(text.trim());
    expr::is_literal(text)
        && expr::parse_in(text, units).ok()
            .and_then(|p| expr::eval(&p.body, &Default::default()).ok())
            .and_then(|a| a.number())
            .is_some_and(|v| v == 0.0)
}

/// What `along:` is, refusing what it is not, `w` the statement it was written in.
pub(crate) fn no_direction(what: &str, w: Option<&crate::syntax::Written>) -> String {
    // a retired word is said as what it became: `x` is the view's `u` (#268), `left` that with
    // the number's sign turned (#76)
    if let Some((now, turned)) = crate::constraints::retired_word(what) {
        let way = |t: &str| match turned {
            true => crate::syntax::negated(t),
            false => t.trim().to_string(),
        };
        // (a bound is a bound still, and turned with its number)
        let number = w.and_then(|w| Some((w.dim()?.0, w.bound()))).map(|(t, by)| match by {
            None => way(t),
            Some((_, Some((hi, _)))) if turned => format!("in: ({}, {})", way(hi), way(t)),
            Some((_, Some((hi, _)))) => format!("in: ({}, {})", way(t), way(hi)),
            Some((c, None)) => {
                let c = c.turned().filter(|_| turned).unwrap_or(c);
                format!("{} {}", c.text(), way(t))
            }
        });
        let write = match (w.map(|w| w.word.text.as_str()), number) {
            (Some("level"), _) => format!("`level({now})`"),
            (Some(word), Some(n)) => format!("`{word}({n}, along: {now})`"),
            _ if turned => format!("`{now}`, the number's sign turned"),
            _ => format!("`{now}`"),
        };
        return format!(
            "`{what}` is no longer a direction word: a view's own directions are `u` and `v`, as \
             a plane's are, and which way along one is the number's sign — write {write}"
        );
    }
    let words = crate::syntax::one_of(&crate::constraints::ALONG_WORDS);
    format!("`along` is a direction — {words}, an axis or a line — not `{what}`")
}

/// A dimension's text where a function's call was written out in it (#825) and the source has no
/// one place that says it, in names the source could write (`numbers::shown`).
fn called(args: &[Option<Arg>], spec: &[(&str, SpecKind)]) -> Option<String> {
    spec.iter().zip(args).find_map(|((_, k), a)| match a {
        Some(Arg::Dim { text, .. }) if k.is_dimension() => {
            let shown = crate::numbers::shown(text);
            (shown != *text).then_some(shown)
        }
        _ => None,
    })
}

/// A dimension as it was written, when that differs from the text it reached here as — see
/// `Constraint::written`.  The only thing the flattener writes into a dimension's text is a number
/// a name stood for (a `param`, a formal, a module's or a group's member), so a difference is
/// exactly a name worked out; a named dimension keeps its name already.  Read off the source at
/// the argument's span, so only where that span is the document's own text: a statement of the
/// root, or of a component body written in this file — a module's span indexes a text this is
/// not.  A body's number that is one of its formals alone is the call's, and is drawn as the call
/// writes it (`Ring(o, r: w)` draws `R w`, #143) whatever file the body is in, one left to its
/// default as the number; the formal's name says nothing at the call.  Any other formula in an
/// instance's body is drawn over the formals, true of every instance, so `design.module` reads as
/// itself and not as the 2 one caller passed; no module path is taken
/// off it, since a closed body names no module's number and `design` there is a formal.  A copy
/// of a block keeps its numbers: its copies share a label, and `repeated` would draw one of them.
fn written(
    args: &[Option<Arg>],
    spec: &[(&str, SpecKind)],
    st: &Stmt,
    doc: &crate::syntax::Program,
) -> Option<String> {
    if st.path.iter().any(|s| matches!(s, PathStep::Copy { .. })) {
        return None;
    }
    let (text, span) = spec.iter().zip(args).find_map(|((_, k), a)| match a {
        Some(Arg::Dim { text, span }) if k.is_dimension() => Some((text, *span)),
        _ => None,
    })?;
    let as_called = doc.span_text(span).and_then(|was| doc.calling(&st.path, was));
    if let Some((inst, formal)) = as_called {
        match inst.given(&formal.name.text) {
            Some(at) => {
                let was = doc.span_text(at)?.trim();
                return (was != expr::bare(text)).then(|| unqualified(was, doc));
            }
            None if formal.default.is_some() => return None,
            None => {}
        }
    }
    if !doc.owns(span) {
        return None;
    }
    let was = doc.text().get(span.lo as usize..span.hi as usize)?.trim();
    if was.is_empty() || was == expr::bare(text) {
        return None;
    }
    Some(if st.path.is_empty() { unqualified(was, doc) } else { was.to_string() })
}

/// A dimension's text as a drawing shows it: a used module's path taken off the names it reads,
/// so `engine.dims.D` is drawn `D` — the path says where a number comes from, which is the
/// source's business and not the sheet's.
fn unqualified(text: &str, doc: &crate::syntax::Program) -> String {
    let mut paths: Vec<&str> = doc.uses.iter().map(|u| u.name.as_str()).collect();
    paths.sort_by_key(|p| std::cmp::Reverse(p.len()));
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    'scan: while !rest.is_empty() {
        let starts_word =
            out.chars().last().is_none_or(|c| !(c.is_alphanumeric() || c == '_' || c == '.'));
        if starts_word {
            for p in &paths {
                if let Some(after) = rest.strip_prefix(*p).and_then(|r| r.strip_prefix('.')) {
                    rest = after;
                    continue 'scan;
                }
            }
        }
        let ch = rest.chars().next().unwrap_or_default();
        out.push(ch);
        rest = &rest[ch.len_utf8()..];
    }
    out
}

/// Mark a dimension another copy of the same block already states — see
/// `Constraint::repeated`.  The key is the statement, the path to it with every copy index
/// erased (so two instances of a component are two arrays, and one block's copies are one), and
/// the label it draws: copies stating *different* numbers (`distance(i * 10)`) are each a
/// dimension of their own.  Statement order is copy order, so the first copy is the one drawn.
pub(super) fn repeated(
    sk: &mut Sketch,
    id: u32,
    st: &Stmt,
    seen: &mut BTreeSet<(StmtId, Vec<PathStep>, String)>,
) {
    if !st.path.iter().any(|s| matches!(s, PathStep::Copy { .. })) {
        return;
    }
    let Some(c) = sk.constraint(id) else { return };
    let Some(label) = io::dimension_text(c) else { return };
    let path = st.path.iter().map(|s| match s {
        PathStep::Copy { block, .. } => PathStep::Copy { block: *block, index: 0 },
        s => s.clone(),
    });
    if !seen.insert((st.id, path.collect(), label)) {
        if let Some(c) = sk.constraint_mut(id) {
            c.repeated = true;
        }
    }
}

/// Whether a relation reads a curve of the sheet between an arc and another edge (0.379), refused:
/// its weights are the arc's angle's, and no row takes their derivative.
fn beside_an_arc(cx: &mut Elab<'_>, args: &[Option<Arg>], st: &Stmt) -> bool {
    let read = args.iter().flatten().find_map(|a| {
        let Arg::Ref(o) = a else { return None };
        let e = cx.res.entity(&cx.sk, o)?;
        (e.kind == EntKind::Spline && cx.sk.splines[e.i()].beside.is_some()).then_some(o.span)
    });
    let Some(span) = read else { return false };
    cx.diags.push(Diag::within(Code::E040, span, st.id, "this is a curve of the sheet between an \
        arc and another edge, its weights read off the arc's angle, and no relation reads such a \
        curve yet: state it of the two edges, or of a point on one of the sheet's rails \
        (`q in skin.r0`)".to_string()));
    true
}

/// `v`, the argument in slot `i`, with an arc's end named as the model draws the arc: `at: start`
/// is the point the arc was *written* starting at, as `k.start` is (`resolve::follow`), and an arc
/// in space a named chain walks from its end is drawn from there (`Sketch::walked_back`), so its
/// `start` is the model's `end` (#528).  One said to turn clockwise keeps the word as written, which
/// `Constraint::contact_point` reads.
fn written_end(sk: &Sketch, ckind: CKind, i: usize, args: &[CArg], v: CArg) -> CArg {
    if !matches!(ckind, CKind::TangentArcLine | CKind::TangentArcsAt) || i != 2 {
        return v;
    }
    let CArg::Str(w) = &v else { return v };
    let walked = args.first().is_some_and(|a| sk.arc_turned_back(a.ent().i()));
    match w.as_str() {
        "start" if walked => CArg::Str("end".into()),
        "end" if walked => CArg::Str("start".into()),
        _ => v,
    }
}

pub(super) fn arg_span(a: &Arg) -> Option<Span> {
    match a {
        Arg::Ref(r) => Some(r.span),
        Arg::Dim { span, .. } => Some(*span),
        _ => None,
    }
}

/// The written forms of a plain value argument — an int, a flag, a word, a float.  One table,
/// read by `to_arg` and by `compile_trace`, so an integer in a `Float` slot means the same thing
/// in a component body and in a trace block.
pub(super) fn scalar_arg(kind: SpecKind, a: &Arg) -> Option<CArg> {
    Some(match (kind, a) {
        (SpecKind::Int, Arg::Int(v)) => CArg::Int(*v),
        (SpecKind::Int, Arg::Num(v)) => CArg::Int(*v as i64),
        (SpecKind::Bool, Arg::Bool(b)) => CArg::Bool(*b),
        (SpecKind::Str, Arg::Word(w)) => CArg::Str(w.clone()),
        (SpecKind::Float, Arg::Num(v)) => CArg::Num(*v),
        (SpecKind::Float, Arg::Int(v)) => CArg::Num(*v as f64),
        _ => return None,
    })
}

/// An entity argument, resolved: follow the reference's path and check the kind — one statement
/// of the rule, shared by `to_arg` and `compile_trace`, so the two readers of a spec cannot
/// drift on what an entity slot accepts or how it says no.
pub(super) fn ent_arg(
    sk: &Sketch,
    found: Option<EntRef>,
    kind: SpecKind,
    r: &Ref,
) -> Result<CArg, (Code, String)> {
    let e = found.ok_or_else(|| (Code::E101, format!("no such entity: `{}`", r.root.text)))?;
    let e = follow(sk, e, &r.path).map_err(|m| (Code::E040, m))?;
    let e = match (kind, sk.hung_curve(e)) {
        (SpecKind::Curve, Some(i)) => EntRef::new(EntKind::Curve, i),
        _ => e,
    };
    if !crate::constraints::kind_matches(kind, e.kind) {
        return Err((
            Code::E040,
            wrong_kind(&r.root.text, e.kind, kind),
        ));
    }
    Ok(CArg::Ent(e))
}

pub(super) fn to_arg(sk: &Sketch, res: &Resolver, kind: SpecKind, a: &Arg) -> Result<CArg, (Code, String)> {
    if let Some(v) = scalar_arg(kind, a) {
        return Ok(v);
    }
    Ok(match (kind, a) {
        (k, Arg::Ref(r)) if k.is_entity() => ent_arg(sk, res.lookup(r), k, r)?,
        // a dimension: the text as written, handed to `expr.rs`, which owns that little language
        (k, Arg::Dim { text, .. }) if k.is_dimension() => {
            // a plain number is one of the file it stands in (#61), said here for good
            let text = &crate::own_units::kept(sk, text, k.dim()).map_err(|e| (Code::E103, e))?;
            if text.len() > expr::MAX_TEXT {
                return Err((Code::E040, format!("longer than {} characters", expr::MAX_TEXT)));
            }
            match expr::literal(text) {
                Some(n) => CArg::Num(expr::to_arg_units(k, n)),
                None => {
                    // in the *document's* units: `80mm` is a number here only where the document
                    // said what a number is, and saying so is `unit mm` (spec §3.3).  Valued now
                    // where it reads no unknown, so a reader before `expr::evaluate` (a bound's
                    // interval, a region solid's term) reads the number written
                    let parsed = expr::parse_in(text, sk.units)
                        .map_err(|e| (Code::E040, e.to_string()))?;
                    let value = expr::eval(&parsed.body, &Default::default()).ok()
                        .and_then(|a| a.number()).map_or(0.0, |v| expr::to_arg_units(k, v));
                    CArg::Expr(expr::Expr::new(text.trim().to_string(), value))
                }
            }
        }
        (k, Arg::Num(v)) if k.is_dimension() => CArg::Num(expr::to_arg_units(k, *v)),
        (SpecKind::Param, Arg::Seed { value, pinned, .. }) => {
            CArg::Seed { value: *value, pinned: *pinned }
        }
        // expansion turns one of these into a `Seed`; one that reaches here was written outside
        // any component, where there are no parameters for it to be over
        (SpecKind::Param, Arg::SeedExpr { text, pinned, .. }) => CArg::Seed {
            value: expr::literal(&expr::unhomed(text)).ok_or_else(|| {
                (Code::E040, format!("`{text}` is not a number this contact can start at"))
            })?,
            pinned: *pinned,
        },
        (SpecKind::Param, Arg::Tie { name, seed, m, c, .. }) => {
            CArg::Shared { name: name.clone(), seed: *seed, m: *m, c: *c }
        }
        (k, other) => {
            return Err((Code::E040, format!("{} is wanted here, not {other:?}", k.a())))
        }
    })
}

impl Relation {
    pub(crate) fn resolve(
        &self,
        kind_of: &dyn Fn(&Ref) -> Option<EntKind>,
    ) -> Result<ResolvedRelation<'_>, (Span, String)> {
        let (kind, args) = match &self.form {
            RelationForm::Written(w) => settle(w, kind_of)?,
            RelationForm::Canonical { kind, args, .. } => (*kind, args.clone()),
        };
        Ok(ResolvedRelation {
            kind,
            args,
            written: self.form.written(),
            claim: self.claim,
            class: &self.class,
            bound: self.form.bound(),
            worded: self.word.is_some(),
            over: self.over.as_deref(),
        })
    }
}
