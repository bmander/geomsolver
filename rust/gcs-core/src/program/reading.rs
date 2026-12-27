//! **Which plane a relation is read in** (`docs/planes-plan.md`): a relation whose points are
//! all drawn in one plane is the 2D relation it always was — which, the lift being rigid, is the
//! same statement as the one in space but where the plane's says which way (an angle turns
//! counter-clockwise, a `side:` is a side) — and any other is the relation in space, over the
//! points' places there.  No selector says so; the operands' planes do.  A point in space is in
//! no plane, so a relation naming one is in space.  **A set's body is the relation in space
//! wherever its operands are drawn** (§6.21, `Relation::space`): in one plane it keeps the
//! plane's kind only where that says the same, so a cone about a line drawn in a view is both
//! its generators there.

use std::collections::BTreeSet;
use crate::constraints::{Arg, CKind};
use crate::model::{EntKind, EntRef, Sketch};

/// The drawn points an operand stands on: a point itself, a line's ends, a round thing's centre
/// (and an arc's ends), a spline's control points.  A plane, a curve, an axis and the spatial
/// kinds stand on none a plane reads.
fn operand_points(sk: &Sketch, e: EntRef) -> Vec<usize> {
    match e.kind {
        EntKind::Point => vec![e.i()],
        EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Spline => sk
            .children(e)
            .iter()
            .filter(|c| c.kind == EntKind::Point)
            .map(|c| c.i())
            .collect(),
        _ => Vec::new(),
    }
}

/// **A point is read where its reader is drawn** (§6.7): an operand point drawn in further
/// planes too is taken by its twin in the plane every other operand is drawn in, so `O distance(5)
/// q`, with `q` drawn in `G` and `O` in `P, G`, is `G`'s own distance and not one in space.  A
/// relation whose operands cannot all be read in one plane so is left as it is, for `in_space`.
pub(super) fn read_twins(sk: &Sketch, args: &mut [Arg]) {
    if sk.twins.is_empty() {
        return;
    }
    let ents: Vec<EntRef> = args.iter().filter_map(|a| match a {
        Arg::Ent(e) => Some(*e),
        _ => None,
    }).collect();
    let mut planes: Vec<usize> = ents.iter()
        .flat_map(|&e| operand_points(sk, e))
        .filter_map(|p| sk.plane_of(p))
        .collect();
    planes.sort_unstable();
    planes.dedup();
    if planes.len() < 2 {
        return;
    }
    // the one plane every operand is drawn in, a point by its twin where it has one there
    let reads = |x: usize| ents.iter().all(|&e| match e.kind {
        EntKind::Point => sk.twin_in(e.i(), x).is_some(),
        _ => operand_points(sk, e).iter().all(|&p| sk.plane_of(p) == Some(x)),
    });
    let Some(x) = planes.into_iter().find(|&x| reads(x)) else { return };
    for a in args.iter_mut() {
        if let Arg::Ent(e) = a {
            if e.kind == EntKind::Point {
                *e = EntRef::point(sk.twin_in(e.i(), x).expect("reads in x"));
            }
        }
    }
}

/// The points a relation of this kind reads in a plane, and whether it is a kind whose operands'
/// planes decide what it means.  A radius, two equal radii and a ring's width read only radii,
/// which the lift carries unchanged, and a projection relates two planes by definition; a
/// relation in space is already what it is.
fn view_points(sk: &Sketch, kind: CKind, args: &[Arg]) -> Option<Vec<usize>> {
    if kind.spatial()
        || kind.gauge()
        || matches!(
            kind,
            CKind::Ordinate
                | CKind::Level
                | CKind::Project
                | CKind::Radius
                | CKind::EqualRadius
                | CKind::AnnularDistance
                | CKind::DragTarget
                | CKind::DragSeen
                | CKind::Lift
                | CKind::ChartLift
                | CKind::AxisUnit
                | CKind::AxisFoot
                | CKind::PlaneAxis
                // a rate reads its point where its contact holds it (#365)
                | CKind::Rate
                | CKind::RateDistance
                // a map reads each side in its own plane (`mapped_planes`)
                | CKind::Mapped
                | CKind::MappedSimilar
                | CKind::MappedCircle
        )
    {
        return None;
    }
    let mut pts = Vec::new();
    for a in args {
        if let Arg::Ent(e) = a {
            pts.extend(operand_points(sk, *e));
        }
    }
    Some(pts)
}

/// **A map reads each side in its own plane** (#357): the point carried and the targets in one,
/// the point it is carried from and the source frame in one, which may be another — so a profile
/// drawn in a view is carried into a station's plane.  Either side not drawn in one plane is
/// refused, naming the side: a map between points in space is not said yet.
fn mapped_planes(sk: &Sketch, kind: CKind, args: &[Arg]) -> Result<(), Refusal> {
    let sides = kind.map_sides().expect("a map has sides");
    let side = |of: &[usize]| -> Option<usize> {
        // a point where it is drawn, a circle where its centre is
        let mut planes = of.iter().map(|&i| match &args[i] {
            Arg::Ent(e) if e.kind == EntKind::Point => sk.plane_of(e.i()),
            Arg::Ent(e) => sk.plane_of(sk.round_center(*e)),
            _ => None,
        });
        let v = planes.next()??;
        planes.all(|w| w == Some(v)).then_some(v)
    };
    let say = |what: &str| Err((None, format!(
        "`mapped` reads {what} in one plane, and these are not drawn in one: draw them in one \
         view (`in P {{ … }}`), as a station's corners are drawn in its plane"
    )));
    if side(sides.target).is_none() {
        return say("the point it places and the targets of its pairs");
    }
    if side(sides.source).is_none() {
        return say("the point it carries and the sources of its pairs");
    }
    Ok(())
}

/// Why a relation has no reading: the key of a selector that says nothing there (E040 at it), or
/// `None` for a word with no meaning in space (E062), and the message.
pub(super) type Refusal = (Option<&'static str>, String);

/// **An origin of another view, where this view's was meant** (#1056): of the points a refused
/// relation relates, one that is a view's origin — `std.origin`, which is drawn in `std.front`, or
/// a plane's own — and another drawn in a plane it is not in.  What the refusal adds, naming that
/// plane's origin, the point in the hand of whoever is drawing there; `None` where nothing named
/// is so.  `named` is what the document calls an entity where the relation is written.
pub(crate) fn origin_of_another(sk: &Sketch, ents: &[EntRef], named: &dyn Fn(EntRef) -> Option<String>)
    -> Option<String> {
    let points = || ents.iter().filter(|e| e.kind == EntKind::Point);
    let (origin, name, its) = points().find_map(|&x| {
        let name = named(x)?;
        let its = sk.plane_of(x.i())?;
        (name == "std.origin" || sk.plane_of_origin(x.i()).is_some()).then_some((x, name, its))
    })?;
    points().filter(|&&p| p != origin).find_map(|&p| {
        let here = sk.plane_of(p.i()).filter(|&v| v != its)?;
        let (p, its, here) = (named(p)?, named(EntRef::frame(its))?, named(EntRef::frame(here))?);
        Some(format!("; `{name}` is drawn in `{its}`, and `{p}` in `{here}`, whose origin is `{here}.origin`"))
    })
}

/// What a relation is read as, written or a set's (§6.21).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Reader {
    /// Written: its operands' planes decide.
    Drawn,
    /// A set's body: in space, and in one plane the plane's kind where it says the same.
    Set,
    /// A set's body stated as its derivative along a chart: its point moves in space, out of
    /// any plane, so the relation in space wherever it has one.
    Moved,
}

/// What a settled relation means once its operands' planes are read — and, a set's, once what
/// the plane's kind says beyond the one in space is: `Ok(None)` is the kind as written, in one
/// plane; `Ok(Some((k, args, left_out)))` the relation in space it is otherwise,
/// its arguments in `k`'s spec order with the inferred slots left for
/// `constraints::seed_omitted` — or, a turn about a plane's normal, the plane's own kind
/// (`about_axis`); `Err` a word that has no meaning in space (E062), or a selector that says
/// nothing there (E040, at the key named), with the message.  `said(i)` is whether the
/// statement wrote slot `i`: a side it left out is no side said (a tangency's defaults to `left`
/// in a plane), and in space is read off the drawing.
pub(super) fn in_space(
    sk: &Sketch,
    kind: CKind,
    args: &[Arg],
    said: impl Fn(usize) -> bool,
    reader: Reader,
) -> Result<Option<(CKind, Vec<Arg>, Vec<bool>)>, Refusal> {
    // a sheet's edge is read in its own plane, where its control point is drawn, and the arc it is
    // written beside in that one's: only the arc's angle crosses (0.379)
    if matches!(kind, CKind::ArcPole | CKind::LinePole) {
        let flat = args.iter().filter(|a| matches!(a, Arg::Ent(_))).map(|a| a.ent()).all(|e| {
            let points = if e.kind == EntKind::Point { vec![e] } else { sk.children(e) };
            let planes: BTreeSet<_> = points.iter().map(|p| sk.plane_of(p.i())).collect();
            planes.len() == 1 && points.iter().all(|p| sk.points[p.i()].z.is_none())
        });
        return if flat { Ok(None) } else {
            Err((None, "a sheet between a line and an arc, or two arcs, runs between edges each \
                        drawn in one plane, and one of these is drawn in space".to_string()))
        };
    }
    // an ordinate is one statement in a view and in space — its form says which kernel reads it
    // (`constraints::OrdinateForm`) — but a direction said as a view's own word is an axis of
    // the view both points are drawn in, and across views there is none.  `u` and `v` are the
    // plane at hand's: the plane operand's where one was written (`against_plane`), else the view's
    if kind.word_slot().is_some() {
        let word = crate::constraints::ordinate_word(kind, args);
        let in_view = crate::constraints::Toward::of(word).is_some_and(|t| t.in_view().is_some());
        if in_view && !crate::constraints::against_plane(sk, word, args[0].ent(), &args[2]) {
            let (p, q) = (args[0].ent().i(), args[1].ent().i());
            if crate::constraints::shared_view(sk, p, q).is_none() {
                return Err((None, format!(
                    "a view's own direction (`{word}`) has no meaning in space, and these points \
                     are not drawn in one view: name the direction, an axis such as `std.z` or a \
                     line"
                )));
            }
        }
        return Ok(None);
    }
    if kind.map_sides().is_some() {
        return mapped_planes(sk, kind, args).map(|()| None);
    }
    // a point carried to a stated roll is read in space, or drawn in a plane where that plane
    // sees it: as many rows as it has numbers (#366)
    if kind == CKind::CarriedPoint {
        let stated = matches!(args.get(3), Some(Arg::Expr(_)));
        let drawn = matches!(args.first(), Some(Arg::Ent(p)) if sk.plane_of(p.i()).is_some());
        return Ok((stated && drawn)
            .then(|| (CKind::CarriedPointIn, args.to_vec(), vec![false; args.len()])));
    }
    if matches!(kind, CKind::AngleAbout | CKind::PerpendicularAbout) {
        return about_axis(sk, kind, args, reader);
    }
    // a place on what stands in space is the contact's own number: nothing is read in a plane
    let in_space = |a: &Arg| matches!(a, Arg::Ent(e) if match e.kind {
        EntKind::Traced | EntKind::Envelope | EntKind::Meshing => true,
        // a prism's side generating, met from any view
        EntKind::Curve => sk.curves[e.i()].extrusion,
        _ => false,
    });
    if kind == CKind::CurvePlace && args.get(1).is_some_and(in_space) {
        return Ok(None);
    }
    let Some(pts) = view_points(sk, kind, args) else { return Ok(None) };
    // where each point is read: its plane, or `None` for a point in space (a document gives
    // every point one or the other before a relation is read: `entities::places`)
    let views: Vec<Option<usize>> = pts.iter().map(|&p| sk.plane_of(p)).collect();
    // one plane, the 2D relation
    let one_plane =
        views.first().is_some_and(|v| v.is_some()) && views.iter().all(|v| *v == views[0]);
    let chosen = |i: usize| said(i) && chosen(args, i);
    // the plane's kind says which way where it is an angle or names a side or a sense
    // (`CKind::side_slot`), which a set's body, in space, does not
    let says_which_way = kind == CKind::Angle || kind.side_slot().is_some_and(chosen);
    let in_space = match reader {
        Reader::Drawn => !one_plane,
        Reader::Set => !one_plane || says_which_way,
        Reader::Moved => true,
    };
    if pts.is_empty() || !in_space {
        return Ok(None);
    }
    let word = kind.operator().map(|(w, _)| w).unwrap_or("this");
    // a line touching a round at a point of it, the line out of the round's plane (#363 S4): its
    // direction square to the radius there and in the round's plane — at a chain's joint the
    // point is the arc's end or the line's, named
    if matches!(kind, CKind::TangentCircleAt | CKind::TangentArcLine | CKind::TangentLineCircleAt) {
        let c = crate::constraints::Constraint::new(kind, args.to_vec());
        let at = c.contact_point(sk).ok_or((None, "a tangency at a point names one".to_string()))?;
        let (round, line) = match kind {
            CKind::TangentLineCircleAt => (args[1].clone(), args[0].clone()),
            _ => (args[0].clone(), args[1].clone()),
        };
        let out = vec![round, line, Arg::Ent(EntRef::point(at))];
        return Ok(Some((CKind::TangentCircleAt3, out, vec![false; 3])));
    }
    let k3 = match kind {
        CKind::Coincident => CKind::Coincident3,
        CKind::Distance => CKind::Distance3,
        CKind::PointOnLine => CKind::PointOnLine3,
        CKind::LineOnLine => CKind::LineOnLine3,
        CKind::PointOnCircle => CKind::PointOnCircle3,
        // a point at a fraction of the way along, its place carried over (#248)
        CKind::PointAlongLine => CKind::PointAlongLine3,
        CKind::PointAlongArc => CKind::PointAlongArc3,
        CKind::Perpendicular => {
            if chosen(2) {
                return Err((Some("sense"), "`sense:` is which way a quarter turn goes in a plane, \
                    and two lines in space turn neither way: square is all they can be, unless \
                    the turn is read about an axis, `perpendicular(sense: ccw, about: a)`"
                    .to_string()));
            }
            CKind::Perpendicular3
        }
        CKind::Parallel => CKind::Parallel3,
        // a line touching a round at no point named: in the round's plane, a radius from its
        // centre — the contact the foot of the perpendicular, so no unknown is needed for it
        CKind::TangentLineCircle => CKind::TangentLineCircle3,
        CKind::EqualLength => CKind::EqualLength3,
        // the midpoint and the mirror are as well defined in space as in a plane: the mirror
        // in a line is the half turn about it, which on the line's own plane is the reflection
        CKind::Midpoint => CKind::Midpoint3,
        CKind::Symmetric => CKind::Symmetric3,
        CKind::PointLineDistance | CKind::ParallelDistance => {
            if chosen(3) {
                return Err((Some("side"), "`side:` names a side of a line in its plane, and in \
                    space a line has no sides: the distance is a magnitude".to_string()));
            }
            if kind == CKind::PointLineDistance { CKind::PointLine3 } else { CKind::LineLine3 }
        }
        CKind::Angle => {
            if chosen(3) {
                return Err((Some("sense"), "`sense:` is which way an angle turns in a plane, and \
                    two lines in space turn neither way: the angle is unsigned, unless it is read \
                    about an axis, `angle(θ, about: a)`".to_string()));
            }
            CKind::Angle3
        }
        // a set's row in one plane with no kind in space stays the plane's, for its derivative
        // to refuse (`Constraint::differentiable`)
        _ if one_plane => return Ok(None),
        _ => {
            return Err((None, format!(
                "`{word}` relates its operands in one plane, and these are not drawn in one: it \
                 has no meaning in space"
            )))
        }
    };
    // the entities in order, then the number where both kinds state one; every other slot of
    // the kind in space is inferred (a skew distance's side) or has its default
    let ents: Vec<Arg> = args.iter().filter(|a| matches!(a, Arg::Ent(_))).cloned().collect();
    let dim = kind.spec().iter().position(|(_, s)| s.is_dimension()).map(|i| args[i].clone());
    // and the place a contact owns, where one is written: pinned, shared or seeded
    let place = kind.spec().iter().position(|(_, s)| s.is_param()).map(|i| args[i].clone())
        .filter(|a| matches!(a, Arg::Seed { .. } | Arg::Shared { .. }));
    // and which way a direction runs, the same word in a plane and in space (#535)
    let sense = kind.side_slot().filter(|&i| chosen(i)).map(|i| args[i].clone());
    let mut out = Vec::new();
    let mut left_out = Vec::new();
    let mut ents = ents.into_iter();
    for (i, (_, s)) in k3.spec().iter().enumerate() {
        if let Some(a) = sense.as_ref().filter(|_| k3.side_slot() == Some(i)) {
            out.push(a.clone());
            left_out.push(false);
        } else if s.is_entity() {
            out.push(ents.next().expect("the two kinds name the same operands"));
            left_out.push(false);
        } else if s.is_dimension() {
            out.push(dim.clone().expect("the two kinds state the same number"));
            left_out.push(false);
        } else if let Some(a) = place.as_ref().filter(|_| s.is_param()) {
            out.push(a.clone());
            left_out.push(false);
        } else {
            out.push(k3.default_arg(i));
            left_out.push(true);
        }
    }
    Ok(Some((k3, out, left_out)))
}

/// **A relation the page adds is read where its operands are drawn**, as a written one is: the
/// kind in space where they are not drawn in one plane, its slots the core infers seeded off the
/// drawing — so a button and a statement are one rule.  `said(i)` is whether the page gave slot
/// `i`, as `in_space` reads it.  `Err` is the refusal a statement would have been given.
pub(crate) fn as_drawn(
    sk: &Sketch,
    kind: CKind,
    args: Vec<Arg>,
    said: impl Fn(usize) -> bool,
) -> Result<(CKind, Vec<Arg>), String> {
    // a sketch of the page, built without a document, has points in no view and not in space:
    // its relations are the page's, as they always were
    let on_page = |p: usize| sk.plane_of(p).is_none() && sk.points[p].z.is_none();
    if view_points(sk, kind, &args).is_some_and(|pts| pts.into_iter().any(on_page)) {
        return Ok((kind, args));
    }
    match in_space(sk, kind, &args, said, Reader::Drawn).map_err(|(_, m)| m)? {
        None => Ok((kind, args)),
        Some((k, mut out, left_out)) => {
            crate::constraints::seed_omitted(sk, k, &mut out, |i| left_out[i])?;
            Ok((k, out))
        }
    }
}

/// Whether slot `i` holds a word the statement said: a side, a sense.
fn chosen(args: &[Arg], i: usize) -> bool {
    matches!(args.get(i), Some(Arg::Str(w)) if !w.is_empty())
}

/// **A turn read about an axis** (#558): `angle(θ, about: a)` and `perpendicular(sense:, about:
/// a)`, the turn about `a` from the first direction's shadow square to it to the second's.  In
/// space it is the kind as written.  Two lines drawn in one plane turn about its normal, so there
/// `about:` names that normal or is refused, and names it to no effect: the plane's own `angle`
/// or sided `perpendicular`, which a plane reads the same way round.  A perpendicular says which
/// way, or there is no turn to read about anything.
fn about_axis(
    sk: &Sketch,
    kind: CKind,
    args: &[Arg],
    reader: Reader,
) -> Result<Option<(CKind, Vec<Arg>, Vec<bool>)>, Refusal> {
    if kind == CKind::PerpendicularAbout && !chosen(args, 3) {
        return Err((Some("about"), "`about:` is the axis a quarter turn is read about, and a \
            perpendicular that says no `sense:` turns neither way: say which, \
            `perpendicular(sense: ccw, about: a)`, or leave `about:` out".to_string()));
    }
    if reader != Reader::Drawn {
        return Ok(None);
    }
    let lines: Vec<EntRef> = args[..2].iter()
        .filter_map(|a| match a {
            Arg::Ent(e) if e.kind == EntKind::Line => Some(*e),
            _ => None,
        })
        .collect();
    let planes: Vec<Option<usize>> =
        lines.iter().flat_map(|&l| operand_points(sk, l)).map(|p| sk.plane_of(p)).collect();
    let Some(&Some(v)) = planes.first().filter(|_| lines.len() == 2) else { return Ok(None) };
    if planes.iter().any(|&w| w != Some(v)) {
        return Ok(None);
    }
    let normal = sk.frames[v].normal.map(|n| EntRef::axis(n as usize));
    if !matches!(&args[2], Arg::Ent(e) if Some(*e) == normal) {
        return Err((Some("about"), "two lines drawn in one plane turn about its normal, and \
            `about:` may name that and nothing else (`P.normal`): a plane's sense is its \
            normal's".to_string()));
    }
    // the plane's kind is the same slots with the axis taken out
    let plane = if kind == CKind::AngleAbout { CKind::Angle } else { CKind::Perpendicular };
    let mut out = args.to_vec();
    out.remove(2);
    let n = out.len();
    Ok(Some((plane, out, vec![false; n])))
}
