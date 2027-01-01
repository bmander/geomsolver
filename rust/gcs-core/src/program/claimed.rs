//! **Claims over measurements of the solved drawing** (#940), judged after the solve:
//! `claim length(post) <= 96"`, `claim distance(a, b) <= 8ft`, `claim angle(rafter, joist) >=
//! 20deg`.  The flattener worked out the numbers each reads where it stands
//! (`flatten::MeasuredClaim`); what it measures is read here, where the solve put the geometry,
//! in the document's units — a length in its unit, an angle in degrees, as every number a claim
//! compares is.

use crate::fmath::Det;
use super::{Code, Diag, SourceMap};
use crate::expr::limits::{self, Verdict};
use crate::expr::{self, Aff, Measure};
use crate::flatten::{MeasuredClaim, Valued};
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::Span;
use crate::diagnose::linear;
use crate::space;
use crate::units::Dim;

/// A claim over measurements, judged at the solved pose.
#[derive(Clone, Debug)]
pub struct MeasuredJudged {
    pub text: String,
    pub span: Span,
    /// Whether it holds where the drawing solved to (within rounding, as a claim over values is
    /// judged), or why it has no answer there.
    pub holds: Result<bool, String>,
    /// Each measurement it makes, as written (`length(post)`), then each number it reads by
    /// absolute name, with what it came to.
    pub reads: Vec<(String, Valued)>,
    /// Where it was judged over a sweep (#74): `reads` is what it read there.
    pub swept: Option<Swept>,
    /// What is found of it over every size within the drawing's limits (#1898), which is then what
    /// `holds` says; `None` where no number with limits reaches anything it reads.
    pub within: Option<Within>,
    /// Whether it was judged at the drawing alone, which has numbers with limits: over a sweep.
    pub drawn_only: bool,
}

/// **A claim judged over every size within the limits** (#1898).
#[derive(Clone, Debug)]
pub struct Within {
    pub verdict: Verdict,
    /// Whether it holds as drawn, which `reads` is of.
    pub drawn: Result<bool, String>,
    /// Each measurement that varies, as written, and what it comes to at the sizes nearest to
    /// failing: none where those are not one choice.
    pub at: Vec<(String, Valued)>,
    /// The numbers with limits it reads, by name.
    pub limits: std::collections::BTreeSet<String>,
}

/// **The place a swept claim over measurements is reported at** (#74): the one it fails by most
/// at, or where it holds at every one read the one with the least room — or, where the drawing was
/// not had at one of them and none refutes it, the first of those.
#[derive(Clone, Debug)]
pub struct Swept {
    /// What runs, by name, and its value there.
    pub over: String,
    pub at: Valued,
    /// How many places it was read at before closing in between them.
    pub samples: usize,
    /// What each other parameter of the drawing was held at (#1548).
    pub held: Vec<crate::follow::Held>,
}

/// A place a swept claim was read at, and what it read there: its verdict and the room each of its
/// comparisons leaves, or why the drawing is not there.
type Read = (f64, Result<(MeasuredJudged, Vec<f64>), String>);

/// **Judge a claim over measurements** at the drawing `sk` solved to, its names read by `map` —
/// or along the sweep it stands in (#74), its worst place reported: read at each sample, then
/// closed in on about each that has less room than those beside it (`closer`).
pub fn judge_measured(sk: &Sketch, map: &SourceMap, c: &MeasuredClaim) -> MeasuredJudged {
    let Some(over) = &c.over else { return within(sk, map, c, judged_at(sk, map, c).0) };
    let mut along = crate::diagnose::Along::new(sk, over);
    let mut poses: Vec<Read> = along.samples().into_iter()
        .map(|t| (t, along.at(t, |s| judged_at(s, map, c)))).collect();
    let samples = poses.len();
    // each comparison's room over the most it has or lacks at any sample, so that a claim of a
    // length and an angle has one worst place
    let mut most: Vec<f64> = Vec::new();
    for (_, p) in &poses {
        let Ok((_, rooms)) = p else { continue };
        most.resize(most.len().max(rooms.len()), 0.0);
        for (m, r) in most.iter_mut().zip(rooms) {
            *m = m.max(r.abs());
        }
    }
    let room = |rooms: &[f64]| expr::room(&c.cond, &mut rooms.iter().zip(&most)
        .map(|(r, m)| if *m > 0.0 { r / m } else { 0.0 }));
    let closer = closer(&poses, &room, |t| along.at(t, |s| judged_at(s, map, c)));
    poses.extend(closer);
    // refuted before unanswered before held, then the least room, the first of equals
    let rank = |p: &Result<(MeasuredJudged, Vec<f64>), String>| match p {
        Ok((j, rooms)) => match j.holds {
            Ok(false) => (0, room(rooms)),
            Err(_) => (1, 0.0),
            Ok(true) => (2, room(rooms)),
        },
        Err(_) => (1, 0.0),
    };
    let (at, worst) = poses.into_iter().min_by(|(_, p), (_, q)| {
        let ((a, x), (b, y)) = (rank(p), rank(q));
        a.cmp(&b).then(x.total_cmp(&y))
    }).expect("a sweep has its two ends");
    let mut j = match worst {
        Ok((j, _)) => j,
        Err(why) => MeasuredJudged { text: c.text.clone(), span: c.span, holds: Err(why),
                                     reads: Vec::new(), swept: None, within: None,
                                     drawn_only: false },
    };
    j.swept = Some(Swept { over: over.name().to_string(),
                           at: Valued { value: at, dim: over.dimension() }, samples,
                           held: crate::follow::held_beside(sk, over.name()) });
    // no size but the one drawn was swept
    j.drawn_only = !sk.limits.is_empty();
    j
}

/// `drawn`, what is found of `c` as the drawing stands, judged over every size within the limits
/// where a number with limits reaches it (#1898).
fn within(sk: &Sketch, map: &SourceMap, c: &MeasuredClaim, drawn: MeasuredJudged) -> MeasuredJudged {
    if sk.limits.is_empty() {
        return drawn;
    }
    let varying = std::cell::RefCell::new(Vec::<(String, Aff)>::new());
    let measure = |m: Measure, args: &[String]| -> Result<Aff, String> {
        let (value, dim) = solved_measure(sk, map, &c.prefixes, m, args)?;
        let at = Aff::of_dim(value, dim);
        let a = match varies(sk, map, &c.prefixes, m, args, value) {
            Ok(l) => at.varying(l.of, l.err),
            Err(why) => at.unsaid(why),
        };
        let said = said(sk, map, &c.prefixes, m, args);
        let mut seen = varying.borrow_mut();
        if a.varies().is_some_and(|v| v.why().is_some() || !v.of().is_empty())
            && !seen.iter().any(|(t, _)| *t == said) {
            seen.push((said, a.clone()));
        }
        Ok(a)
    };
    let found = limits::judge_within(&c.cond, &c.env, Some(&measure), sk.extent());
    let varying = varying.into_inner();
    // what no size within the limits moves is judged as drawn, however its own rounding is said
    let read = !varying.is_empty() || c.env.values().any(|a| a.varies().is_some());
    let (verdict, limits) = match (found, counted_by(sk, map)) {
        (Err(e), _) => (Verdict::Unsettled(e.message), Default::default()),
        (Ok(_), _) if !read => return drawn,
        (Ok(None), _) => return drawn,
        (Ok(Some((_, names))), Some(why)) => (Verdict::Unsettled(why), names),
        (Ok(Some(v)), None) => v,
    };
    let at = match &verdict {
        Verdict::Holds(s) | Verdict::Fails(s) if !s.is_empty() => varying.iter()
            .map(|(t, a)| (t.clone(), Valued { value: limits::value_at(a, s), dim: a.dim })).collect(),
        _ => Vec::new(),
    };
    let holds = match &verdict {
        Verdict::Holds(_) => Ok(true),
        Verdict::Fails(_) => Ok(false),
        Verdict::Unsettled(why) => Err(why.clone()),
    };
    let within = Some(Within { verdict, drawn: drawn.holds.clone(), at, limits });
    MeasuredJudged { holds, within, ..drawn }
}

/// Why no claim is judged over the limits where a block is made or not, or so many times, by what a
/// size within them moves: the parts would not all be the one drawing.
fn counted_by(sk: &Sketch, map: &SourceMap) -> Option<String> {
    let moved = |c: &crate::flatten::Counted| {
        let (at, reads) = match &c.head {
            crate::flatten::Head::Count(a) => (a.measures(), !a.limits().is_empty()),
            crate::flatten::Head::When(w) => (w.measures(), false),
        };
        reads || c.env.values().any(|a| a.varies().is_some()) || at.iter().any(|(m, args)| {
            varies(sk, map, &c.prefixes, *m, args, f64::NAN).map_or(true, |l| !l.of.is_empty())
        })
    };
    map.counted.iter().find(|c| moved(c)).map(|c| format!(
        "`{}` is read off the drawing, and may come to another number within the limits", c.text.trim()))
}

/// The parameters `e` stands by: its own, and those of the plane each point of it is drawn in.
fn stands_by(sk: &Sketch, e: EntRef) -> Vec<u32> {
    let mut out = sk.entity_params(e);
    let mut points = match e.kind { EntKind::Point => vec![e], _ => sk.children(e) };
    points.retain(|p| p.kind == EntKind::Point);
    for f in points.iter().filter_map(|p| sk.plane_of(p.i())) {
        let f = EntRef::new(EntKind::Frame, f);
        out.extend(sk.entity_params(f));
        out.extend(sk.children(f).into_iter().flat_map(|c| sk.entity_params(c)));
    }
    out
}

/// **How a measurement varies with the drawing's limits** (`diagnose::linear`): a signed distance's
/// and a radius's, `value` what it is as drawn; why nothing says so of any other a size within the
/// limits may move.
fn varies(sk: &Sketch, map: &SourceMap, prefixes: &[String], m: Measure, args: &[String], value: f64)
    -> Result<linear::Linear, String>
{
    use crate::constraints::Constraint;
    let ents = args.iter().map(|a| Ok(named(sk, map, prefixes, a.trim())?.0))
        .collect::<Result<Vec<_>, String>>()?;
    let row = match (m, ents.as_slice()) {
        (Measure::Distance, [a, b, t]) => match directed(sk, map, prefixes, args[2].trim())?.2 {
            true => Constraint::ordinate(*b, *a, *t, 0.0),
            false => Constraint::ordinate(*a, *b, *t, 0.0),
        },
        (Measure::Radius, [e]) => Constraint::radius(*e, 0.0),
        _ => {
            let by: Vec<u32> = ents.iter().flat_map(|e| stands_by(sk, *e)).collect();
            if linear::still(sk, &by) {
                return Ok(linear::Linear::default());
            }
            let instead = if m == Measure::Distance && ents.iter().all(|e| e.kind == EntKind::Point) {
                ": say which way it is measured, `distance(a, b, along: std.front.u)`"
            } else { "" };
            return Err(format!("`{}` is no linear measurement, and only a linear one is judged over \
                limits yet{instead}", said(sk, map, prefixes, m, args)));
        }
    };
    // read as the relation would be: an ordinate's form is settled where it is added, and a claim
    // adds no row
    let mut with = sk.clone();
    let id = with.add_quiet(Constraint { claim: true, ..row });
    let row = with.constraint(id).expect("just added");
    let l = linear::linear(&with, row).map_err(|b| bent_text(sk, map, b))?;
    let x: Vec<f64> = row.params(&with).iter().map(|&p| with.params[p as usize].value).collect();
    let drawn = row.residual(&with, &x)[0];
    // and the row is what is measured
    if value.is_finite() && !((drawn - value).abs() <= 1e-9 * sk.extent().max(value.abs())) {
        return Err(format!("its equation comes to {drawn} where it measures {value}"));
    }
    Ok(l)
}

/// Why a measurement has no answer over the limits, as a person reads it.
fn bent_text(sk: &Sketch, map: &SourceMap, why: linear::Bent) -> String {
    use linear::Bent;
    let the = |id: u32| sk.constraint(id).map_or_else(String::new, |c| {
        let plain = crate::constraints::Constraint { args: c.args.iter().map(|a| match a {
            crate::constraints::Arg::Expr(e) => crate::constraints::Arg::Num(e.value),
            a => a.clone(),
        }).collect(), ..c.clone() };
        format!("`{}`", crate::io::describe_with(&plain, None, &|e| map.said(e)))
    });
    match why {
        Bent::Curved(Some(id)) => format!("a size within the limits moves {}, which is not a linear \
            equation, and only linear ones are judged over limits yet", the(id)),
        Bent::Curved(None) => "a size within the limits moves an equation that is not linear, such as \
            an arc's, and only linear ones are judged over limits yet".into(),
        Bent::Loop(id) => format!("the sizes are stated round a loop{}, so that not every choice of \
            them within the limits can be drawn", id.map_or_else(String::new, |id| {
                format!(", which {} closes", the(id))
            })),
        Bent::Bounded(id) => format!("a size within the limits moves what {} bounds", the(id)),
        Bent::Free => "what it measures is not held: a freedom of the drawing moves it".into(),
        Bent::Negative(id) => format!("a size within the limits of {} is less than nothing", the(id)),
        Bent::Other(why) => why,
    }
}

/// How much less room, of the most the claim has, is less and not the solve's rounding.
const LESS: f64 = 1e-9;

/// **The places between samples a claim has less room at than at any sample beside them** (#74):
/// about each sample with no more room than its neighbours, the least between those, by Brent's
/// method.  No bound: a turn both begun and ended between two samples is not seen.
fn closer(poses: &[Read], room: &dyn Fn(&[f64]) -> f64,
          read: impl FnMut(f64) -> Result<(MeasuredJudged, Vec<f64>), String>) -> Vec<Read> {
    let read = std::cell::RefCell::new(read);
    // no reading there is no least room
    let at = |t: f64| (read.borrow_mut())(t).map_or(f64::INFINITY, |(_, r)| room(&r));
    let rooms: Vec<Option<f64>> = poses.iter()
        .map(|(_, p)| p.as_ref().ok().map(|(_, r)| room(r))).collect();
    let mut out = Vec::new();
    for (i, here) in rooms.iter().enumerate() {
        let Some(here) = *here else { continue };
        let beside = |k: Option<usize>| k.and_then(|k| Some((poses[k].0, (*rooms.get(k)?)?)));
        let sides = [beside(i.checked_sub(1)), beside((i + 1 < poses.len()).then_some(i + 1))];
        // the first of equals, and none where the room is one number along here
        let least = sides[0].is_none_or(|(_, r)| here < r) && sides[1].is_none_or(|(_, r)| here <= r);
        if !least || !sides.iter().flatten().any(|(_, r)| r - here > LESS) { continue }
        let (lo, hi) = (sides[0].map_or(poses[i].0, |s| s.0), sides[1].map_or(poses[i].0, |s| s.0));
        let found = crate::roots::brent(&at, lo, hi, 1e-9 * (hi - lo), 60, |_, s| s <= LESS);
        if found.value < here - LESS {
            let there = (read.borrow_mut())(found.at);
            out.push((found.at, there));
        }
    }
    out
}

/// `c` judged at the pose `sk` stands in, and the room each of its comparisons leaves there.
fn judged_at(sk: &Sketch, map: &SourceMap, c: &MeasuredClaim) -> (MeasuredJudged, Vec<f64>) {
    let measured = std::cell::RefCell::new(Vec::<(String, Valued)>::new());
    let measure = |m: Measure, args: &[String]| -> Result<Aff, String> {
        let (value, dim) = solved_measure(sk, map, &c.prefixes, m, args)?;
        let said = said(sk, map, &c.prefixes, m, args);
        let mut seen = measured.borrow_mut();
        if !seen.iter().any(|(t, _)| *t == said) {
            seen.push((said, Valued { value, dim }));
        }
        Ok(Aff::of_dim(value, dim))
    };
    let holds = expr::judge_measured(&c.cond, &c.env, &measure).map_err(|e| e.message);
    let rooms = expr::rooms(&c.cond, &c.env, &measure).unwrap_or_default();
    let mut reads = measured.into_inner();
    // and each number it reads, by absolute name
    reads.extend(c.env.iter().map(|(name, a)| {
        (super::public_path(&format!("{}{name}", c.prefix)), Valued { value: a.c, dim: a.dim })
    }));
    (MeasuredJudged { text: c.text.clone(), span: c.span, holds, reads, swept: None, within: None,
                      drawn_only: false }, rooms)
}

/// A measurement by the names a reader writes from the document's top, an instance's included.
fn said(sk: &Sketch, map: &SourceMap, prefixes: &[String], m: Measure, args: &[String]) -> String {
    let named: Vec<String> = args.iter().map(|a| {
        let key = named(sk, map, prefixes, a.trim()).map(|(_, key)| key);
        super::public_path(&key.unwrap_or_else(|_| a.trim().to_string()))
    }).collect();
    m.text(&named)
}

/// What each claim over measurements asks of names that are not there, or of geometry that has
/// no such measure — a line's radius, the angle of two points — said where it stands, before the
/// solve: the names and the kinds are the document's, wherever the solve puts them.
pub(super) fn checked(sk: &Sketch, map: &SourceMap, claims: &[MeasuredClaim]) -> Vec<Diag> {
    let mut out = Vec::new();
    for c in claims {
        for (m, args) in c.cond.measures() {
            if let Err(why) = measure_of(sk, map, &c.prefixes, m, &args) {
                out.push(Diag::new(Code::E101, c.span, None, format!("`{}`: {why}", c.text)));
                break;
            }
        }
    }
    out
}

/// The geometry `name` names in the first of `prefixes` that has it: by its key (a component's
/// claim reads its own private members, which `entity_path` keeps from a reader outside), else by
/// the path a reader writes, else through a name that is another's — a formal, what the call gave
/// it (`SourceMap::read_through`).  With its absolute name there.
fn named(sk: &Sketch, map: &SourceMap, prefixes: &[String], name: &str)
    -> Result<(EntRef, String), String>
{
    directed(sk, map, prefixes, name).map(|(e, key, _)| (e, key))
}

/// `named`, and whether the name is one given to the axis or the line turned round (`aft := -std.x`,
/// #1897), which only what has a sign reads.
fn directed(sk: &Sketch, map: &SourceMap, prefixes: &[String], name: &str)
    -> Result<(EntRef, String, bool), String>
{
    let reads = |key: &str| map.ent_named(key)
        .or_else(|| map.entity_path(sk, key))
        .or_else(|| map.entity_path(sk, &super::public_path(key)));
    prefixes.iter().find_map(|prefix| {
        let key = format!("{prefix}{name}");
        reads(&key).map(|e| (e, false)).or_else(|| map.read_through(&key).into_iter()
            .filter(|(shown, _)| *shown == key).find_map(|(_, to)| {
                let (mut of, mut turned) = (to.as_str(), false);
                while let Some(o) = of.strip_suffix(crate::flatten::OPPOSITE) {
                    (of, turned) = (o.trim_end_matches('.'), !turned);
                }
                reads(of).map(|e| (e, turned))
            }))
            .map(|(e, turned)| (e, key, turned))
    }).ok_or_else(|| no_geometry(name))
}

/// That `name` is no geometry of the drawing.
pub(super) fn no_geometry(name: &str) -> String {
    format!("`{name}` names no geometry here")
}

/// A line's two ends in space.
fn ends(sk: &Sketch, e: EntRef) -> [[f64; 3]; 2] {
    sk.line_ends(e.i()).map(|p| sk.world_point(p))
}

/// **How long a line, an arc, a circle or a curve is**, in space (a curve along its polyline):
/// what `length(l)` measures and `--where` reports beside a line's numbers; `None` for anything
/// else.
pub fn length(sk: &Sketch, e: EntRef) -> Option<f64> {
    match e.kind {
        EntKind::Line => {
            let [a, b] = ends(sk, e);
            Some(space::distance(a, b))
        }
        EntKind::Arc => Some(sk.arc_length(e.i())),
        EntKind::Circle => Some(std::f64::consts::TAU * sk.radius_value(e)),
        EntKind::Curve => Some(sk.curve_polyline(e.i()).windows(2)
            .map(|w| (w[1].0 - w[0].0).dhypot(w[1].1 - w[0].1)).sum()),
        _ => None,
    }
}

/// `measure_of` on a solved drawing, where a curve is measured only if it is all there
/// (`Sketch::curve_short`, #1636): the length of as much of it as its body reached is no length of it.
pub(super) fn solved_measure(sk: &Sketch, map: &SourceMap, prefixes: &[String], m: Measure,
                             args: &[String]) -> Result<(f64, Dim), String>
{
    for a in args {
        let e = named(sk, map, prefixes, a.trim())?.0;
        if let Some(why) = (e.kind == EntKind::Curve).then(|| sk.curve_short(e.i())).flatten() {
            return Err(format!("`{}` is not all there to measure: {why}", a.trim()));
        }
    }
    measure_of(sk, map, prefixes, m, args)
}

/// **What a measurement comes to** on `sk` (`expr::Measure`): its value in the document's units
/// — a length (`length`) in space; a circle's or an arc's radius; the distance between two
/// points, or from a point to a line produced or an axis; the angle between two lines' directions,
/// 0° to 180° — beside its dimension (`Measure::dim`).  Each name is read in the first of `prefixes`
/// that has it.
pub fn measure_of(sk: &Sketch, map: &SourceMap, prefixes: &[String], m: Measure, args: &[String])
    -> Result<(f64, Dim), String>
{
    let along = m == Measure::Distance && args.len() == 3;
    if args.len() != m.arity() && !along {
        return Err(format!("`{}` measures {} named in it", m.name(),
            if m.arity() == 1 { "one thing" } else { "two things" }));
    }
    let ents = args.iter().enumerate().map(|(k, a)| match named(sk, map, prefixes, a.trim()) {
        Ok((e, _)) => Ok(e),
        // a claim stands in no plane, so its direction says whose it is
        Err(_) if k == 2 && matches!(a.trim(), "u" | "v" | "n") => Err(format!(
            "`along: {0}` is of no plane here: write the plane's, `along: std.front.{0}`", a.trim())),
        Err(why) => Err(why),
    }).collect::<Result<Vec<_>, String>>()?;
    let what = |k: usize| format!("`{}` is {}", args[k].trim(), ents[k].kind.a());
    let value = match (m, ents.as_slice()) {
        (Measure::Length, [e]) => length(sk, *e).ok_or_else(|| format!("{}, and a length is a \
            line's, an arc's, a circle's or a curve's", what(0)))?,
        (Measure::Radius, [e]) => match e.kind {
            EntKind::Circle | EntKind::Arc => sk.radius_value(*e),
            _ => return Err(format!("{}, and a radius is a circle's or an arc's", what(0))),
        },
        // how far the second is from the first along a direction, signed
        (Measure::Distance, [a, b, t]) => {
            if let Some(k) = [a, b].iter().position(|e| e.kind != EntKind::Point) {
                return Err(format!("{}, and a distance along a direction is between two points",
                                   what(k)));
            }
            let d = match t.kind {
                EntKind::Axis => sk.axes[t.i()].d.map(|q| sk.params[q as usize].value),
                EntKind::Line => {
                    let [p, q] = ends(sk, *t);
                    space::sub(q, p)
                }
                _ => return Err(format!("{}, and a distance is measured along an axis or a line",
                                        what(2))),
            };
            let len = space::norm(d);
            if len == 0.0 { return Err("a line of no length has no direction".into()) }
            let far = space::dot(space::sub(sk.world_point(b.i()), sk.world_point(a.i())), d) / len;
            if directed(sk, map, prefixes, args[2].trim())?.2 { -far } else { far }
        }
        (Measure::Distance, [a, b]) => {
            // from a line produced, or an axis's line
            let from_line = |p: EntRef, l: EntRef| {
                let (x, d) = if l.kind == EntKind::Axis {
                    let r = &sk.axes[l.i()];
                    let read = |k: [u32; 3]| k.map(|q| sk.params[q as usize].value);
                    (read(r.a), read(r.d))
                } else {
                    let [x, y] = ends(sk, l);
                    (x, space::sub(y, x))
                };
                let len = space::norm(d);
                let q = space::sub(sk.world_point(p.i()), x);
                if len == 0.0 { space::norm(q) } else { space::norm(space::cross(d, q)) / len }
            };
            match (a.kind, b.kind) {
                (EntKind::Point, EntKind::Point) => {
                    space::distance(sk.world_point(a.i()), sk.world_point(b.i()))
                }
                (EntKind::Point, EntKind::Line | EntKind::Axis) => from_line(*a, *b),
                (EntKind::Line | EntKind::Axis, EntKind::Point) => from_line(*b, *a),
                _ => return Err(format!("{} and {}: a distance is between two points, or from \
                                         a point to a line or an axis", what(0), what(1))),
            }
        }
        (Measure::Angle, [a, b]) => {
            if let Some(k) = [a, b].iter().position(|e| e.kind != EntKind::Line) {
                return Err(format!("{}, and an angle is between two lines", what(k)));
            }
            let ([p, q], [r, s]) = (ends(sk, *a), ends(sk, *b));
            let (u, v) = (space::sub(q, p), space::sub(s, r));
            let n = space::norm(u) * space::norm(v);
            if n == 0.0 { return Err("a line of no length has no direction".into()) }
            (space::dot(u, v) / n).clamp(-1.0, 1.0).dacos().to_degrees()
        }
        _ => unreachable!("the arity is checked above"),
    };
    Ok((value, m.dim()))
}
