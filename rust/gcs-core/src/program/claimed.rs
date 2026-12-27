//! **Claims over measurements of the solved drawing** (#940), judged after the solve:
//! `claim length(post) <= 96"`, `claim distance(a, b) <= 8ft`, `claim angle(rafter, joist) >=
//! 20deg`.  The flattener worked out the numbers each reads where it stands
//! (`flatten::MeasuredClaim`); what it measures is read here, where the solve put the geometry,
//! in the document's units — a length in its unit, an angle in degrees, as every number a claim
//! compares is.

use super::{Code, Diag, SourceMap};
use crate::expr::{self, Aff, Measure};
use crate::flatten::{MeasuredClaim, Valued};
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::Span;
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
    let Some(over) = &c.over else { return judged_at(sk, map, c).0 };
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
                                     reads: Vec::new(), swept: None },
    };
    j.swept = Some(Swept { over: over.name().to_string(),
                           at: Valued { value: at, dim: over.dimension() }, samples,
                           held: crate::follow::held_beside(sk, over.name()) });
    j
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
        // said by the names a reader writes from the document's top, an instance's included
        let named: Vec<String> = args.iter()
            .map(|a| {
                let key = named(sk, map, &c.prefixes, a.trim()).map(|(_, key)| key);
                super::public_path(&key.unwrap_or_else(|_| a.trim().to_string()))
            }).collect();
        let said = m.text(&named);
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
    (MeasuredJudged { text: c.text.clone(), span: c.span, holds, reads, swept: None }, rooms)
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
    let reads = |key: &str| map.ent_named(key)
        .or_else(|| map.entity_path(sk, key))
        .or_else(|| map.entity_path(sk, &super::public_path(key)));
    prefixes.iter().find_map(|prefix| {
        let key = format!("{prefix}{name}");
        reads(&key).or_else(|| map.read_through(&key).into_iter()
            .filter(|(shown, _)| *shown == key).find_map(|(_, to)| reads(&to)))
            .map(|e| (e, key))
    }).ok_or_else(|| format!("`{name}` names no geometry here"))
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
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum()),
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
    if args.len() != m.arity() {
        return Err(format!("`{}` measures {} named in it", m.name(),
            if m.arity() == 1 { "one thing" } else { "two things" }));
    }
    let ents = args.iter().map(|a| Ok(named(sk, map, prefixes, a.trim())?.0))
        .collect::<Result<Vec<_>, String>>()?;
    let what = |k: usize| format!("`{}` is {}", args[k].trim(), ents[k].kind.a());
    let value = match (m, ents.as_slice()) {
        (Measure::Length, [e]) => length(sk, *e).ok_or_else(|| format!("{}, and a length is a \
            line's, an arc's, a circle's or a curve's", what(0)))?,
        (Measure::Radius, [e]) => match e.kind {
            EntKind::Circle | EntKind::Arc => sk.radius_value(*e),
            _ => return Err(format!("{}, and a radius is a circle's or an arc's", what(0))),
        },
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
            (space::dot(u, v) / n).clamp(-1.0, 1.0).acos().to_degrees()
        }
        _ => unreachable!("the arity is checked above"),
    };
    Ok((value, m.dim()))
}
