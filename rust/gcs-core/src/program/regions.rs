//! Region terms (§6.21): what a bound on a region solid's probe bounds, read off the constraint
//! or the written relation, and the sets its terms measure from.

use super::relations::to_arg;
use super::resolve::Resolver;
use super::{Code, Diag};
use crate::constraints::{Arg as CArg, CKind, Constraint, SpecKind};
use crate::flatten::surfaces::Told;
use crate::ir::Statement as Stmt;
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::{Arg, Ref, Span};
use crate::vocab::Cmp;
use std::collections::{BTreeMap, BTreeSet};
use crate::expr;


/// The hidden points region solids' bodies are applied to (`solid(R)`, §6.21), each with the
/// bounds stated on it: gathered as relations are stated, taken by each solid as it is built
/// (`SolidDef::Region`).  Never a row: a probe's bound describes material and chooses no root.
#[derive(Default)]
pub(super) struct Probes {
    pub terms: BTreeMap<usize, Vec<crate::model::RegionTerm>>,
    /// Per probe, the sets a bound of it measured from with nothing (a chamfer of no leg): read by
    /// no term, so held when its solid is built, as `fill_sets` holds a set it reads.
    pub idle: BTreeMap<usize, Vec<usize>>,
    /// **Some points of sets** ([0.212]): each point a `some` binds (a probe), and the quantifier
    /// binding it, by index into `bound`.
    pub binders: BTreeMap<usize, usize>,
    /// Each quantifier: what its relation states at the set's point and the points it binds.
    pub bound: Vec<Bound>,
    /// The set points a quantifier's relation was refused at, said once: no solid of them is
    /// refused again for want of a term.
    pub refused: std::collections::BTreeSet<usize>,
    /// The surface each set states at a probe, as the document wrote it (`Expansion::surfaces`).
    pub surfaces: BTreeMap<(usize, String), Told>,
    /// The sets refused at a probe as the surface they state.
    pub told: BTreeSet<(usize, String)>,
    /// Per probe whose solid stands in the block of a frame that moves, that frame, which sees
    /// what a motion sweeps there (`motions::seen`) — or why it cannot.
    pub seen: BTreeMap<usize, Result<crate::syntax::Ref, String>>,
}

impl Probes {
    /// Whether point `p` is one a set is read at: a probe, or a point a `some` binds.
    pub(super) fn holds(&self, p: usize) -> bool {
        self.terms.contains_key(&p) || self.binders.contains_key(&p)
    }
}

/// One quantifier's relation, as it was stated ([0.212]): the set's point it is read at, each
/// bound its relation put on that point with the points the quantifier binds — a term of the
/// set's point once it is read (`settle_bound`), never a row — and the statement it was written
/// in, with its term's name.
pub(super) struct Bound {
    pub owner: usize,
    pub stated: Vec<Constraint>,
    pub at: Option<(crate::ir::Statement, String)>,
}

/// Whether a region's bound measures the distance from an entity of kind `k`.
pub(crate) fn measured_from(k: EntKind) -> bool {
    matches!(k, EntKind::Point | EntKind::Line | EntKind::Axis | EntKind::Frame | EntKind::Face)
}

/// Why a region's bound measures no distance from an entity of kind `k`.
pub(crate) fn not_measured_from(k: EntKind) -> String {
    format!("a region's bound measures the distance from a point, a line, an axis, a plane, a face \
             or a set, not {}", k.a())
}

/// The quantifier a constraint reads points of: `None` where it reads no point a `some` binds,
/// or one alone (a binder's membership of its own set, a term of that point as any probe's).
/// Refused where it reads anything beside one quantifier's set's point and what that binds.
pub(super) fn bound_by(sk: &Sketch, c: &Constraint, probes: &Probes)
    -> Option<Result<usize, String>> {
    if probes.binders.is_empty() || !points_read(sk, c).any(|p| probes.binders.contains_key(&p)) {
        return None;
    }
    let read: BTreeSet<usize> = points_read(sk, c).filter(|p| probes.terms.contains_key(p))
        .collect();
    if read.len() == 1 {
        return None;
    }
    let groups: BTreeSet<usize> = read.iter().filter_map(|p| probes.binders.get(p).copied())
        .collect();
    // the quantifier whose set's point it reads, and nothing but that and what it binds — where
    // sets nest, the set's point is another quantifier's binder
    let mine = groups.into_iter().find(|&g| {
        let owner = probes.bound[g].owner;
        read.contains(&owner)
            && read.iter().all(|p| *p == owner || probes.binders.get(p) == Some(&g))
    });
    Some(mine.ok_or_else(|| "what some points of sets put in a set is where the set's point is: \
        one quantifier binds every point its relation reads, beside that one".to_string()))
}

/// **What some points of sets put a set's point in** ([0.212]), read off what the quantifier's
/// relation states there — by the constraints' kinds, never the set's name — and made a term of
/// the set's point: the segment between two points is **the join** of what they range over
/// (`joined`), a ball about one bound point the distance from its set (`grown`).  Anything else is
/// refused by name: a point read only by searching every point the quantifier binds is not read
/// yet.  A set point refused is said once (`Probes::refused`).
pub(super) fn settle_bound(sk: &Sketch, probes: &mut Probes, diags: &mut Vec<Diag>) {
    for (g, b) in probes.bound.iter().enumerate() {
        let Some((st, name)) = &b.at else { continue };
        let binders: Vec<usize> = probes.binders.iter().filter(|(_, &h)| h == g).map(|(&p, _)| p)
            .collect();
        let term = joined(sk, b, &binders, name).or_else(|| grown(sk, b, &binders, name));
        match term {
            Some(t) => probes.terms.entry(b.owner).or_default().push(t),
            None => {
                probes.refused.insert(b.owner);
                diags.push(Diag::on(Code::E040, st, "what some points of sets put the set's \
                    point in is read where it is the segment between them, their join (`some q in \
                    A, r in B: p in Segment(q, r)`), or a ball about one, the set grown (`some q \
                    in A: p distance(<= d) q`): any other is not read yet".to_string()));
            }
        }
    }
}

/// What a quantifier's point names, read as an operand of what it says: a binder its set, any
/// other point itself.
fn operand(p: usize, binders: &[usize]) -> crate::model::Target {
    match binders.contains(&p) {
        true => crate::model::Target::Set { probe: p as u32, terms: Vec::new() },
        false => crate::model::Target::Ent(EntRef::point(p)),
    }
}

/// **The join** (`settle_bound`): the set's point on the line through two points, its ordinate
/// along it from the first at least nothing and from the second at most nothing — the segment
/// between them — each a point of the drawing or one bound, at least one bound.
fn joined(sk: &Sketch, b: &Bound, binders: &[usize], name: &str)
    -> Option<crate::model::RegionTerm> {
    use crate::model::{RegionShape, RegionTerm, TermNumber};
    let at_nothing = |c: &Constraint, cmp: Cmp| c.bound.as_ref().is_some_and(|x| {
        let held = x.cmp == cmp || (x.cmp == Cmp::In && x.hi == Some(0.0));
        held && c.kind.dimension_slot().and_then(|s| settled_number(&c.args[s], sk)) == Some(0.0)
    });
    if b.stated.len() != 3 {
        return None;
    }
    let l = b.stated.iter().find_map(|c| {
        let on = matches!(c.kind, CKind::PointOnLine3 | CKind::PointOnLine | CKind::PointLine3
            | CKind::PointLineDistance) && (c.bound.is_none() || at_nothing(c, Cmp::Le));
        on.then(|| c.args[1].ent()).filter(|l| l.kind == EntKind::Line)
    })?;
    let (a, z) = (sk.lines[l.i()].p1 as usize, sk.lines[l.i()].p2 as usize);
    let along = |from: usize, cmp| b.stated.iter().any(|c| c.kind == CKind::Ordinate
        && c.args[0].ent() == EntRef::point(from) && c.args[1].ent() == EntRef::point(b.owner)
        && c.args[2].ent() == l && at_nothing(c, cmp));
    let segment = along(a, Cmp::Ge) && along(z, Cmp::Le) && a != z
        && [a, z].iter().any(|p| binders.contains(p));
    segment.then(|| {
        let shape = RegionShape::Join { of: vec![operand(a, binders), operand(z, binders)] };
        let at = TermNumber::stated(0.0);
        RegionTerm { name: name.to_string(), ..RegionTerm::new(shape, Cmp::Le, at) }
    })
}

/// **The set grown** (`settle_bound`): the set's point within a distance of the one point bound,
/// the distance from its set.
fn grown(sk: &Sketch, b: &Bound, binders: &[usize], name: &str)
    -> Option<crate::model::RegionTerm> {
    let ([c], [q]) = (&b.stated[..], binders) else { return None };
    let ball = matches!(c.kind, CKind::Distance | CKind::Distance3)
        && [c.args[0].ent(), c.args[1].ent()].contains(&EntRef::point(*q))
        && c.bound.as_ref().is_some_and(|x| x.cmp == Cmp::Le && x.hi.is_none());
    if !ball {
        return None;
    }
    let shape = crate::model::RegionShape::Measured { of: vec![(operand(*q, binders), 1.0)] };
    region_term(sk, c, b.owner, None, name.to_string()).ok()
        .map(|t| crate::model::RegionTerm { shape, ..t })
}

/// The region solid's probe a constraint reads, where it reads one: an operand, or a line's end.
pub(super) fn probe_of(sk: &Sketch, c: &Constraint, probes: &Probes) -> Option<usize> {
    if probes.terms.is_empty() {
        return None;
    }
    points_read(sk, c).find(|p| probes.terms.contains_key(p))
}

/// The points a constraint reads, as a probe is read: each operand a point, and each edge's ends.
pub(super) fn points_read<'a>(sk: &'a Sketch, c: &Constraint) -> impl Iterator<Item = usize> + 'a {
    c.entities().into_iter().flat_map(|e| match e.kind {
        EntKind::Point => vec![e.i()],
        _ => crate::model::edge_ends(sk, e)
            .map_or(Vec::new(), |(a, b)| vec![a as usize, b as usize]),
    })
}

/// The axis of the cone an `Angle3` at a probe states: the angle from a line seen from its start,
/// the probe on the other line, which begins where the axis does.
pub(super) fn cone_axis(sk: &Sketch, c: &Constraint, probe: usize) -> Result<EntRef, String> {
    let ends = |l: EntRef| [sk.lines[l.i()].p1 as usize, sk.lines[l.i()].p2 as usize];
    let (a, g) = (c.args[0].ent(), c.args[1].ent());
    let (axis, seen) = if ends(g).contains(&probe) { (a, g) } else { (g, a) };
    // the apex one point, though the axis drawn in a view takes its twin there (§6.7)
    let apex = ends(seen).into_iter().find(|&p| p != probe);
    if !apex.is_some_and(|p| sk.twinned(p, ends(axis)[0])) {
        return Err("a cone's angle is seen from its axis's start: the line to the point begins \
                    where the axis does"
            .to_string());
    }
    Ok(axis)
}

/// **Why a surface or a curve is no solid's set** (#1935, #1954), said of `name`, the set that states
/// it: no number is read as a bound unasked, so `q in std.sets.Sphere(c, r)` is on the sphere, and what
/// is on one has no inside — said with the set that has, of what the document gave its own (`told`).
fn bounds_nothing(kind: CKind, name: &str, told: Option<&Told>) -> String {
    let (from, along, number) = match told {
        Some(Told::Measured { from, along, number }) => (Some(from), along.as_ref(), Some(number)),
        _ => (None, None, None),
    };
    // a set of `std.sets` by what is given it, or by its formals
    let of = |set: &str, formals: &str| match (from, number) {
        (Some(from), Some(n)) if along.is_none() => format!("`std.sets.{set}: {n})`").replacen("{}", from, 1),
        _ => format!("`std.sets.{formals}`"),
    };
    let (what, within) = match kind {
        CKind::Distance | CKind::Distance3 => ("a sphere, the points at one distance from a point",
            format!("the ball within it is {}", of("Ball({}, r", "Ball(c, r)"))),
        CKind::PointLineDistance | CKind::PointLine3 | CKind::PointAxisDistance =>
            ("a cylinder's surface, the points at one distance from a line",
             format!("the points within it are {}", of("Cylinder({}, r", "Cylinder(about, r)"))),
        CKind::Angle3 => ("a cone's surface, the points at one angle from a line",
             format!("the points within it are {}", of("Cone({}, half", "Cone(about, half)"))),
        CKind::Ordinate => ("a plane, the points at one ordinate", match (from, along, number) {
            (Some(o), Some(k), Some(n)) => format!("the points behind it are `std.sets.HalfSpace({o}, {k}, d: {n})`"),
            _ => "the points behind it are `std.sets.HalfSpace(o, along, d)`".to_string(),
        }),
        _ => ("a curve or a surface", "state a bound, `distance(<= d)`".to_string()),
    };
    let within = match told {
        Some(Told::Within(of)) => format!("the points within it are `{of}`"),
        _ => within,
    };
    let of = if name.is_empty() || name.contains('#') { "a solid's set".to_string() } else { format!("`{name}`") };
    format!("{of} states {what}, which bounds nothing, and a solid is the inside of a set: {within}")
}

/// A statement at a probe that bounds no number, refused (`bounds_nothing`): said of the innermost of
/// `sets`, those it came through, which is the one that states it.
pub(super) fn surface_refused(kind: CKind, probes: &Probes, probe: usize, sets: &[String]) -> String {
    let name = sets.last().cloned().unwrap_or_default();
    let told = probes.surfaces.get(&(probe, name.clone()));
    bounds_nothing(kind, &name, told)
}

/// What a bound on a region solid's probe bounds (§6.21), read off the constraint's **kind** and
/// never the set it came from: a distance from a point is a ball, from a line or an axis a cylinder, the
/// angle from a line seen from its start a cone, an ordinate along a plane's normal a half-space.
pub(super) fn region_term(sk: &Sketch, c: &Constraint, probe: usize, grow: Option<crate::model::TermNumber>,
    name: String) -> Result<crate::model::RegionTerm, String> {
    use crate::model::{RegionShape, RegionTerm};
    let kind = crate::syntax::snake(c.kind.name());
    // a set measured from holds its point's equalities as bounds too, `in: (d, d)`: the
    // flattener says so (#192), so one rule reads every probe
    let Some(b) = c.bound else {
        return Err(bounds_nothing(c.kind, &name, None));
    };
    let at = c.kind.dimension_slot().expect("a bound is on a number");
    let lo = term_number(&c.args[at], sk, c.kind.dimension_kind())
        .ok_or("a region's number is stated or reads one unknown of the drawing")?;
    let ent = |i: usize| c.args[i].ent();
    let other =
        |a: EntRef, b: EntRef| if a.i() == probe && a.kind == EntKind::Point { b } else { a };
    let shape = match c.kind {
        CKind::Distance | CKind::Distance3 => {
            RegionShape::Ball { center: other(ent(0), ent(1)).i() as u32 }
        }
        CKind::PointLineDistance | CKind::PointLine3 | CKind::PointAxisDistance => {
            RegionShape::Cylinder { about: ent(1) }
        }
        CKind::Angle3 => RegionShape::Cone { axis: cone_axis(sk, c, probe)?.i() as u32 },
        CKind::Ordinate => {
            // the point the ordinate is measured from is the one that is not the set's own, on
            // whichever side of the word it stands (#310): `p distance(>= a, along: k) o` read the
            // set's point where it was seeded
            let from = other(ent(0), ent(1));
            let normal = matches!(&c.args[4], CArg::Str(w) if w == "n");
            // along a plane's normal from its origin (`inside`/`outside` the plane), or along a
            // line or an axis from any point (`std.sets.HalfSpace`)
            let along = match c.args[2] {
                CArg::Ent(t) if matches!(t.kind, EntKind::Line | EntKind::Axis) => Some(t),
                _ => sk.plane_of_origin(from.i()).filter(|_| normal).map(EntRef::frame),
            };
            let Some(along) = along else {
                return Err("a region's ordinate is along a plane's normal (`along: n`), a \
                            line or an axis"
                    .to_string());
            };
            RegionShape::Plane {
                along,
                from: from.i() as u32,
                sign: if ent(1).i() == probe { 1.0 } else { -1.0 },
            }
        }
        _ => {
            return Err(format!("a region solid bounds distances, angles and planes, not `{kind}`"))
        }
    };
    if grow.is_some() && (b.hi.is_some() || !matches!(shape, RegionShape::Cone { .. } | RegionShape::Plane { .. })) {
        return Err("an offset is of a cone's surface or a plane's, on one side of it".to_string());
    }
    Ok(RegionTerm { shape, cmp: b.cmp, lo, hi: b.hi, grow, through: Vec::new(), name })
}

/// Whether a drawn point's row, its number taken `through` the offsets before its last, is of one offset
/// (#1920): `Ok(false)` where an unknown among them decides it, and `Err` where it is not — a ball or a
/// cylinder shrunk away to nothing, or any other set offset one way and then back.
pub(super) fn one_offset(sk: &Sketch, c: &Constraint, through: &[crate::model::TermNumber], name: &str)
    -> Result<bool, String> {
    use crate::solid::region::offsets::{moves, not_one, Bulk};
    let slot = c.kind.dimension_slot().filter(|_| !through.is_empty() && c.kind != CKind::Ordinate);
    let Some(slot) = slot else { return Ok(true) };
    let last = term_number(&c.args[slot], sk, c.kind.dimension_kind());
    let mut totals: Vec<Option<f64>> = through.iter().map(|n| n.free.is_none().then_some(n.c)).collect();
    totals.push(last.filter(|n| n.free.is_none()).map(|n| n.c));
    let round = matches!(c.kind, CKind::Distance | CKind::Distance3 | CKind::PointLineDistance
        | CKind::PointLine3 | CKind::PointAxisDistance);
    let stated: Vec<f64> = totals.iter().copied().flatten().collect();
    if round && stated.iter().any(|t| *t <= 0.0) {
        let of = if name.is_empty() { "a set".to_string() } else { format!("`{name}`") };
        return Err(format!("{of} is shrunk to nothing before it is offset again, and nothing has no \
            distance from it"));
    }
    match (stated.len() == totals.len(), round) {
        (true, true) => Ok(true),
        (true, false) if moves(&stated, Bulk::Neither).len() <= 1 => Ok(true),
        (false, true) => Ok(false),
        _ => Err(not_one(name)),
    }
}

/// The name of a region's term (#212): the set the region's body used, where it used one (`tip`
/// for `p inside tip` in `region`'s body), else the region's own — the second of the sets an
/// application went through, else the first.
pub(super) fn term_name(through: &[String]) -> String {
    through.get(1).or(through.first()).cloned().unwrap_or_default()
}

/// A region term's number affine in an unknown, in the kernels' units (an angle in radians);
/// stated where it reads none, or reads it times nothing.
fn term_of(a: expr::Aff, kind: SpecKind) -> crate::model::TermNumber {
    crate::model::TermNumber {
        c: expr::to_arg_units(kind, a.c),
        free: a.free.filter(|_| a.m != 0.0).map(|name| (name, expr::to_arg_units(kind, a.m))),
    }
}

/// A region term's number (§6.21): a literal or a text reading no unknown as it stands, else one
/// affine in an unknown of the drawing, read once it is solved (`TermNumber::value`).  `None` for
/// a text that is neither.
pub(super) fn term_number(a: &CArg, sk: &Sketch, kind: SpecKind) -> Option<crate::model::TermNumber> {
    use crate::model::TermNumber;
    let e = match a {
        CArg::Num(v) => return Some(TermNumber::stated(*v)),
        CArg::Expr(e) => e,
        _ => return None,
    };
    let read = written_aff(a, sk)?;
    Some(if read.free.is_none() { TermNumber::stated(e.value) } else { term_of(read, kind) })
}

/// Whether the number `a` is one a slot `what` of `kind` takes: an area is no distance, whether a
/// row states it or a set's body does, and a length and an angle added are nothing.
pub(super) fn of_slot(a: &CArg, sk: &Sketch, kind: SpecKind, what: &str) -> Result<(), String> {
    let CArg::Expr(e) = a else { return Ok(()) };
    let Ok(parsed) = expr::parse_in(&e.text, sk.units) else { return Ok(()) };
    match expr::eval_declared(&parsed.body, &sk.declared) {
        Ok(read) => read.dim.require(kind.dim(), what),
        // (a length and an angle that do not add, #1970: any other fault is the reader's to say)
        Err(e) if e.fault == expr::Fault::Dimension => Err(e.message),
        Err(_) => Ok(()),
    }.map_err(|m| format!("`{}`: {m}", expr::unhomed(&e.text)))
}

/// A number as the kernels read it (an angle in radians) where it is one before `expr::evaluate`:
/// a literal, or a text reading no unknown (`to_arg` values it).  `None` where it reads one.
pub(super) fn settled_number(a: &CArg, sk: &Sketch) -> Option<f64> {
    match a {
        CArg::Num(v) => Some(*v),
        CArg::Expr(e) => written_number(a, sk).map(|_| e.value),
        _ => None,
    }
}

/// What a dimension's text comes to as written, in the document's units (degrees for an angle):
/// `None` for a number with no text, or a text that reads an unknown.
pub(super) fn written_number(a: &CArg, sk: &Sketch) -> Option<f64> {
    written_aff(a, sk).and_then(|a| a.stated())
}

/// A dimension's text worked out over no scope, in the document's units: a number, or affine in
/// the one unknown it reads.  `None` for a number with no text, or a text that is neither.  A
/// declared unknown is what its declaration says (`param m: Length`), so `0.05 * m + 0.3mm` adds
/// two lengths.
fn written_aff(a: &CArg, sk: &Sketch) -> Option<expr::Aff> {
    let CArg::Expr(e) = a else { return None };
    let parsed = expr::parse_in(&e.text, sk.units).ok()?;
    expr::eval_declared(&parsed.body, &sk.declared).ok()
}

/// A sum of measurements and a number: `Σ cᵢ mᵢ + c`, each `mᵢ` a measurement as written, and
/// `c` stated or affine in one unknown of the drawing (a radius reading the solved module).
type Linear<'m> = (Vec<(&'m crate::syntax::Measurement, f64)>, expr::Aff);

/// What a side of a bound on measurements comes to as a sum of them times numbers (#183 F3), or
/// why it is not one: a product or a quotient of two measurements, or one read through a function.
fn linear<'m>(m: &'m crate::syntax::Measuring, sk: &Sketch) -> Result<Linear<'m>, String> {
    use crate::syntax::Measuring;
    use expr::{Aff, Op};
    let scaled = |(terms, c): Linear<'m>, k: f64| -> Linear<'m> {
        (terms.into_iter().map(|(m, x)| (m, x * k)).collect(), c.times(k))
    };
    // a measurement's coefficient is a plain number: an unknown times a measurement is no bound
    // on measurements a region can read
    let number = |a: &'m Measuring| -> Option<f64> {
        a.measures().is_empty().then(|| linear(a, sk).ok().and_then(|(_, c)| c.number())).flatten()
    };
    Ok(match m {
        // a declared unknown is what it was declared, as in every other number (`with_declared`)
        Measuring::Number { text, .. } => {
            let v = expr::eval_declared(&expr::parse_in(text, sk.units)?.body, &sk.declared)
                .map_err(|e| e.message)?;
            (Vec::new(), v)
        }
        Measuring::Measure(x) => (vec![(x, 1.0)], Aff::num(0.0)),
        Measuring::Neg(a) => scaled(linear(a, sk)?, -1.0),
        Measuring::Bin(op @ (Op::Add | Op::Sub), a, b) => {
            let (mut terms, c) = linear(a, sk)?;
            let k = if *op == Op::Add { 1.0 } else { -1.0 };
            let (more, d) = linear(b, sk)?;
            terms.extend(more.into_iter().map(|(m, x)| (m, x * k)));
            (terms, one_unknown(&c, &d, k)?)
        }
        Measuring::Bin(Op::Mul, a, b) => match (number(a), number(b)) {
            (Some(k), _) => scaled(linear(b, sk)?, k),
            (_, Some(k)) => scaled(linear(a, sk)?, k),
            _ => return Err("a bound on measurements is a sum of them, each times a number: \
                             two measured are not multiplied".to_string()),
        },
        Measuring::Bin(Op::Div, a, b) => match number(b) {
            Some(k) if k != 0.0 => scaled(linear(a, sk)?, 1.0 / k),
            _ => return Err("a bound on measurements is a sum of them, each times a number: \
                             a measurement divides nothing".to_string()),
        },
        _ => return Err("a bound on measurements is a sum of them, each times a number: none is \
                         read through a function or a power".to_string()),
    })
}

/// `a + k·b` of a bound on measurements' numbers, which read one unknown between them.
fn one_unknown(a: &expr::Aff, b: &expr::Aff, k: f64) -> Result<expr::Aff, String> {
    a.plus(b, k).map_err(|_| {
        let (x, y) = (a.free.clone().unwrap_or_default(), b.free.clone().unwrap_or_default());
        format!("a bound on measurements reads one unknown, and `{x}` and `{y}` are two")
    })
}

/// How bound `m` on one measurement is written of the drawing, to be held or claimed: the relation
/// of what it measures, `a distance(<= 40mm) b`.  Nothing for any other.
fn of_the_drawing(m: &crate::syntax::Measured) -> String {
    use crate::syntax::{ref_text, Measuring};
    let (x, cmp, n) = match (&m.lhs, m.cmp, &m.rhs) {
        (Measuring::Measure(x), Some(cmp), Measuring::Number { text, .. }) => (x, cmp.text(), text),
        _ => return String::new(),
    };
    let said = match (x.measure, x.args.as_slice()) {
        (expr::Measure::Distance, [a, b]) => {
            format!("{} distance({cmp} {}) {}", ref_text(a), n.trim(), ref_text(b))
        }
        (expr::Measure::Length | expr::Measure::Radius, [a]) => {
            format!("{}({cmp} {}) {}", x.measure.name(), n.trim(), ref_text(a))
        }
        _ => return String::new(),
    };
    format!("; of the drawing it is `{said}`, and `claim {said}` where it is judged")
}

/// `distance(p, f1) + distance(p, f2) <= 10mm` (#183 F3): a term of the region solid whose probe
/// it measures — each measurement a distance between the probe and what else it names, the
/// bound on their sum — or refused (E040): read only of a region solid's point.  What each
/// measurement names is a reference the flattener has made absolute (#190).
pub(super) fn measured_term(
    sk: &Sketch,
    res: &Resolver,
    m: &crate::syntax::Measured,
    st: &Stmt,
    probes: &mut Probes,
    diags: &mut Vec<Diag>,
) {
    let Err((code, at, message)) = measured(sk, res, m, st.span, probes) else { return };
    // the set read at the point refused bounds nothing, and has said why
    let points = m.refs().into_iter().filter_map(|r| res.entity(sk, r))
        .filter(|e| e.kind == EntKind::Point && probes.terms.contains_key(&e.i()));
    probes.refused.extend(points.map(|e| e.i()).collect::<Vec<_>>());
    // each said once at its statement, however many times a set's body is read
    if !diags.iter().any(|d| d.code == code && d.span == at && d.message == message) {
        diags.push(Diag::within(code, at, st.id, message));
    }
}

/// `measured_term`'s term put on its probe, or what refuses it, and where.
fn measured(sk: &Sketch, res: &Resolver, m: &crate::syntax::Measured, span: Span,
            probes: &mut Probes) -> Result<(), (Code, Span, String)> {
    let refuse = |message: String| Err((Code::E040, span, message));
    // its two sides one dimension, as the set's own text was held to where it is written
    // (`Says::measured`)
    let agree = || m.dimension(&|text| {
        let parsed = expr::parse_in(text, sk.units).ok()?;
        expr::eval_declared(&parsed.body, &sk.declared).ok().map(|a| a.dim)
    }).map_err(|(at, why)| (Code::E103, at, expr::unhomed(&why).to_string()));
    // an integral is a statement of the drawing, never a set's bound (§6.25)
    let Some(cmp) = m.cmp.filter(|_| !m.integrates()) else {
        return refuse("a set's body bounds measurements at its point, `<=` or `>=`; an integral \
                       is a statement of the drawing".into());
    };
    let (lhs, rhs) = match (linear(&m.lhs, sk), linear(&m.rhs, sk)) {
        (Ok(l), Ok(r)) => (l, r),
        (Err(e), _) | (_, Err(e)) => return refuse(e),
    };
    // `Σ cᵢ mᵢ cmp k`, every measurement on the left
    let mut terms = lhs.0;
    terms.extend(rhs.0.into_iter().map(|(m, c)| (m, -c)));
    // the number the sum is bounded by, stated or affine in the one unknown either side reads
    let bound = match one_unknown(&rhs.1, &lhs.1, -1.0) {
        Ok(n) => n,
        Err(e) => return refuse(e),
    };
    let (k, free) = (bound.c, bound.free.as_ref().filter(|_| bound.m != 0.0));
    use crate::model::Target;
    let target = |r: &Ref| -> Option<Target> {
        let of = res.operand(sk, r).ok()?;
        of.faces().map(Target::Face).or_else(|| of.ent().map(Target::Ent))
    };
    let probe_at = |t: &Option<Target>| match t {
        Some(Target::Ent(e)) if e.kind == EntKind::Point && probes.terms.contains_key(&e.i()) => Some(e.i()),
        _ => None,
    };
    // the material's angle where two faces meet, at the point of their edge nearest the region's
    // point (#183 F9): a bound of its own
    if let [(x, c)] = terms.as_slice() {
        if x.measure == expr::Measure::Angle {
            let face = |r: &Ref| match target(r) {
                Some(Target::Face(f)) if !f.surface => Some(f),
                _ => None,
            };
            let read = match (x.args.as_slice(), &x.at) {
                ([a, b], Some(at)) => face(a).zip(face(b)).zip(probe_at(&target(at))),
                _ => None,
            };
            let Some(((fa, fb), p)) = read else {
                return refuse("a region's angle is between two faces, read `at:` its point: \
                               `angle(a, b, at: p)`".to_string());
            };
            // the material's angle at an edge, two faces of one body meeting (#961)
            if fa.solid != fb.solid {
                let [a, b] = [&x.args[0], &x.args[1]].map(crate::syntax::ref_text);
                let message = format!("`{a}` and `{b}` are faces of two solids, and the \
                                       material's angle is at an edge, where two faces of one body \
                                       meet");
                return refuse(message);
            }
            if free.is_some() {
                return refuse("a region's angle is bounded by a number stated".to_string());
            }
            agree()?;
            let cmp = if *c > 0.0 { cmp } else { cmp.turned().expect("one-sided") };
            let lo = expr::to_arg_units(SpecKind::Angle, k / c);
            let term = crate::model::RegionTerm::new(
                crate::model::RegionShape::Angle { a: fa, b: fb },
                cmp,
                crate::model::TermNumber::stated(lo),
            );
            probes.terms.get_mut(&p).expect("a probe's terms").push(term);
            return Ok(());
        }
    }
    let mut probe = None;
    let mut of: Vec<(Target, f64)> = Vec::new();
    for (x, c) in terms {
        if x.measure != expr::Measure::Distance || x.at.is_some() {
            return refuse(format!(
                "a region's bound measures distances from its point; `{}` is not read yet{}",
                x.text(), of_the_drawing(m)
            ));
        }
        let ends: Vec<Option<Target>> = x.args.iter().map(target).collect();
        // the point the set is about is the first operand where both are such points
        let Some(at) = (0..ends.len()).find(|&k| probe_at(&ends[k]).is_some()) else {
            return refuse(format!(
                "`{}` measures nothing of a region solid's point: a bound on measurements is read \
                 where a set is applied to one (`solid(S)`){}",
                x.text(), of_the_drawing(m)
            ));
        };
        let p = probe_at(&ends[at]).expect("found");
        if probe.is_some_and(|q| q != p) {
            return refuse("a bound on measurements reads one point".to_string());
        }
        probe = Some(p);
        let Some(mut to) = ends[1 - at].clone() else {
            return refuse(format!("`{}` names nothing to measure from",
                                  crate::syntax::ref_text(&x.args[1 - at])));
        };
        // a set measured from has a point of its own, whose bounds it is (#183 F2)
        if let Some(q) = probe_at(&ends[1 - at]) {
            to = Target::Set { probe: q as u32, terms: Vec::new() };
        }
        if let Target::Ent(e) = &to {
            // a drawn face measured from is its plane (#737), read once its face is built
            if !measured_from(e.kind) {
                return refuse(not_measured_from(e.kind));
            }
        }
        match of.iter_mut().find(|(e, _)| *e == to) {
            Some((_, x)) => *x += c,
            None => of.push((to, c)),
        }
    }
    let Some(p) = probe else {
        return refuse("a bound on measurements measures its point".to_string());
    };
    // the number is a slot of what the sum comes to, a length where no measurement is weighed by
    // what has a dimension: a plain one is in the unit of its file there ([0.383])
    let bound = match agree()? {
        Some(dim) => match bound.taken(dim, "distance") {
            Ok(b) => b.as_dim(crate::units::Dim::LENGTH),
            Err(e) => return refuse(e),
        },
        None => bound,
    };
    let (k, free) = (bound.c, bound.free.as_ref().filter(|_| bound.m != 0.0));
    for (t, _) in of.iter().filter(|(_, c)| *c == 0.0) {
        if let Target::Set { probe: q, .. } = t {
            probes.idle.entry(p).or_default().push(*q as usize);
        }
    }
    of.retain(|&(_, c)| c != 0.0);
    // every measurement weighed nothing (a chamfer of no leg): `0 cmp k` holds everywhere, so it
    // bounds nothing, or nowhere
    if of.is_empty() {
        use crate::syntax::Cmp;
        if free.is_some() {
            return refuse("a bound on measurements weighing nothing is bounded by a number stated"
                .to_string());
        }
        let holds = match cmp { Cmp::Ge => 0.0 >= k, Cmp::Le => 0.0 <= k, Cmp::In => false };
        if !holds {
            return refuse("a bound on measurements weighed nothing that holds nowhere".to_string());
        }
        return Ok(());
    }
    let shape = crate::model::RegionShape::Measured { of };
    let number = term_of(bound, SpecKind::Length);
    let name = term_name(&m.through);
    let term =
        crate::model::RegionTerm { name, ..crate::model::RegionTerm::new(shape, cmp, number) };
    probes.terms.get_mut(&p).expect("a probe's terms").push(term);
    Ok(())
}

/// A length a region's term states, written `text`: stated, or affine in one unknown.
pub(super) fn length_term(sk: &Sketch, res: &Resolver, text: &str, span: Span)
    -> Result<crate::model::TermNumber, String> {
    let arg = Arg::Dim { text: text.to_string(), span };
    to_arg(sk, res, SpecKind::Length, &arg).ok().as_ref()
        .and_then(|a| term_number(a, sk, SpecKind::Length))
        .ok_or_else(|| format!("`{text}` is no length"))
}

/// What `w`'s number came to after each offset but the last (`OpArg::Through`), signed as `Written::side`
/// reads the last.
fn through_terms(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written)
    -> Result<Vec<crate::model::TermNumber>, String> {
    let inside = w.sel("side").as_deref() == Some("inside");
    w.through().iter().map(|(t, sp)| match inside {
        true => length_term(sk, res, &format!("-({t})"), *sp),
        false => length_term(sk, res, t, *sp),
    }).collect()
}

/// `p inside F`, `p outside F`, `p distance(<= d) F`, `p coincident F.surface` … (`Shape::Face`):
/// the term of the region solid whose point `p` is, or why not.
pub(super) fn face_term(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written, point: EntRef,
             face: &crate::model::FaceRef, probes: &Probes)
    -> Result<(usize, crate::model::RegionTerm), String> {
    use crate::model::{RegionShape, RegionTerm, Target, TermNumber};
    use crate::syntax::{Cmp, OpArg};
    if !probes.terms.contains_key(&point.i()) {
        return Err(format!(
            "`{}` is a drawn point: a point is read against a face where a set is applied to a \
             region solid's point (`solid(S)`)",
            w.ops[0].root.text
        ));
    }
    let probe = point.i();
    let word = w.word.text.as_str();
    // a side as written or as a set's body carries it (`Written::side`, #192)
    let side = w.side();
    let number = |text: &str, span: Span| length_term(sk, res, text, span);
    let dim = w.args.iter().find_map(|a| match a {
        OpArg::Dim(t, sp) => Some((t.clone(), *sp)),
        _ => None,
    });
    let bound = w.bound();
    let term = |shape, cmp, lo, hi| RegionTerm { hi, ..RegionTerm::new(shape, cmp, lo) };
    let made = (|| -> Result<RegionTerm, String> {
        // the signed distance from the face's surface toward its outside, bounded at its level
        if let Some((cmp, level)) = &side {
            // and off a smooth surface, the side of the piece nearest ([0.149])
            if face.surface && !face.smooth {
                return Err("a side is read off a face: name the face, not its surface".to_string());
            }
            let lo = match level {
                Some((t, sp)) => number(t, *sp)?,
                None => TermNumber::stated(0.0),
            };
            return Ok(term(RegionShape::FaceSide { face: face.clone() }, *cmp, lo, None));
        }
        match word {
            "distance" => {
                let Some((t, sp)) = &dim else { return Err("a distance states a number".to_string()) };
                let lo = number(t, *sp)?;
                let of = vec![(Target::Face(face.clone()), 1.0)];
                Ok(match &bound {
                    Some((Cmp::In, Some((hi, sp)))) => {
                        let hi = number(hi, *sp)?;
                        term(RegionShape::Measured { of }, Cmp::In, lo, Some(hi.c))
                    }
                    Some((cmp, _)) => term(RegionShape::Measured { of }, *cmp, lo, None),
                    None => {
                        let at = lo.c;
                        term(RegionShape::Measured { of }, Cmp::In, lo, Some(at))
                    }
                })
            }
            "coincident" => {
                let of = vec![(Target::Face(face.clone()), 1.0)];
                Ok(term(RegionShape::Measured { of }, Cmp::Le, TermNumber::stated(0.0), None))
            }
            _ => Err(format!("a region's point is `in` or `not in` a face's side (`a.side`), in \
                              the face, or at a `distance` from it, not `{word}`")),
        }
    })();
    let through = through_terms(sk, res, w)?;
    made.map(|t| (probe, crate::solid::region::offsets::taken(t, through)))
}

/// **A drawn face read as a set** (#737 P1, `Shape::Section`): `p inside sec`, `p outside sec`,
/// `p distance(<= d, side: outside) sec` — the region of the face's plane within its loops, read
/// at the point's foot on that plane — and `p distance(<= d, along: n) sec`, the point's ordinate
/// along the face's normal from the plane it lies in.  The term of the region solid whose point
/// `p` is, or why not.  An ordinate's plane is the face's, known once its face is built: it is
/// written along the face itself (`RegionShape::Plane { along: face, .. }`) and read so by the
/// solid that takes it (`solids::build`'s `region`).
pub(super) fn section_term(sk: &Sketch, res: &Resolver, w: &crate::syntax::Written, point: EntRef,
             face: EntRef, probes: &Probes)
    -> Result<(usize, crate::model::RegionTerm), String> {
    use crate::model::{RegionShape, RegionTerm, TermNumber};
    use crate::syntax::{Arg as SArg, Cmp, OpArg};
    if !probes.terms.contains_key(&point.i()) {
        return Err(format!(
            "`{}` is a drawn point: a face's region is read where a set is applied to a region \
             solid's point (`solid(S)`); a drawn point is held in a face by the plane it is drawn \
             in and its edges",
            w.ops[0].root.text
        ));
    }
    let probe = point.i();
    let number = |text: &str, span: Span| length_term(sk, res, text, span);
    let term = |shape, cmp, lo, hi| RegionTerm { hi, ..RegionTerm::new(shape, cmp, lo) };
    let section = RegionShape::Section { face: face.i() as u32 };
    // a side as written or as a set's body carries it (`Written::side`, #192): within the loops,
    // or grown by a distance across the plane
    if let Some((cmp, level)) = w.side() {
        let lo = match level {
            Some((t, sp)) => number(&t, sp)?,
            None => TermNumber::stated(0.0),
        };
        let through = through_terms(sk, res, w)?;
        return Ok((probe, crate::solid::region::offsets::taken(term(section, cmp, lo, None), through)));
    }
    let word = w.word.text.as_str();
    let along_n = w.args.iter().any(|a| matches!(a,
        OpArg::Named(n, SArg::Word(d)) if n.text == "along" && d == "n"));
    match word {
        "distance" if along_n => {
            let Some((t, sp)) = w.dim() else { return Err("an ordinate states a number".into()) };
            let lo = number(t, sp)?;
            let plane = RegionShape::Plane { along: face, from: u32::MAX, sign: 1.0 };
            let made = match w.bound() {
                Some((Cmp::In, Some((hi, sp)))) => {
                    let hi = number(hi, *sp)?;
                    term(plane, Cmp::In, lo, Some(hi.c))
                }
                Some((cmp, _)) => term(plane, cmp, lo, None),
                None => {
                    let at = lo.c;
                    term(plane, Cmp::In, lo, Some(at))
                }
            };
            Ok((probe, made))
        }
        // a face family among a set's other statements (#744)
        "coincident" if w.args.iter().any(|a| matches!(a, OpArg::Over { .. })) => {
            Err("what a face sweeps as a parameter runs is a solid of its own here: name it, `s := \
                 solid({ q | some s: q in Station(…).f at s })`, and read it, `p in s`".into())
        }
        "coincident" => Err("a drawn face has no volume: the prism through it is `some h: p in \
                             sec at(along: n) h`, at an ordinate `p distance(0mm, along: n) \
                             sec`".to_string()),
        _ => Err(format!("a region's point is in the prism through a face (`some h: p in sec \
                          at(along: n) h`, or `not some …`), or at an ordinate from it `along: \
                          n`, not `{word}`")),
    }
}

/// `p inside S.ends` (#183 F7, `Shape::Ends`), `S` a set measured from at its own point
/// (`flatten::sets`): `p` on the side the edge `S` is runs on of each face it ends on; and `p inside
/// S.reach` (#1931, `reach`): `p` no farther than the edge's two faces reach beside it.
pub(super) fn ends_term(w: &crate::syntax::Written, point: EntRef, edge: EntRef, reach: bool, probes: &Probes)
    -> Result<(usize, crate::model::RegionTerm), String> {
    use crate::model::{RegionShape, RegionTerm, Target, TermNumber};
    if !probes.terms.contains_key(&point.i()) || !probes.terms.contains_key(&edge.i()) {
        return Err(format!(
            "`{}` is a drawn point: where an edge ends, or how far its faces reach, is read of a region solid's point, where a \
             set is applied to one (`solid(S)`)",
            w.ops[0].root.text
        ));
    }
    let (what, past, word) = if reach { ("how far an edge's faces reach", "past where an edge's faces reach", "reach") }
        else { ("where an edge ends", "past where an edge ends", "ends") };
    let Some((cmp, None)) = w.side() else {
        return Err(format!("{what} is a side of it: `p in S.{word}`"));
    };
    if cmp != crate::syntax::Cmp::Le {
        return Err(format!("{past} is no region: say `p in S.{word}`"));
    }
    let edge = Box::new(Target::Set { probe: edge.i() as u32, terms: Vec::new() });
    let shape = if reach { RegionShape::Reach { edge } } else { RegionShape::Ends { edge } };
    Ok((point.i(), RegionTerm::new(shape, cmp, TermNumber::stated(0.0))))
}

/// How deep a set may be one another leaves out or measures from, `{ q | q not in { r | r in a; r not
/// in b } }` over a set of that kind in turn: a region is worked out through each, on the stack, and
/// none is in terms of itself (`flatten::set_rings`).
const MAX_WITHIN: usize = 64;

/// The terms of the sets a region's terms (those stated of `probe`) measure from (#183 F2, F7),
/// from the points their bodies were applied to, those points held (they stand for no place);
/// `Err` for a set within another more than `MAX_WITHIN` deep, `None` where what is wrong with one
/// was said.
pub(super) fn fill_sets(sk: &mut Sketch, terms: &mut [crate::model::RegionTerm], probes: &Probes,
                        probe: usize, depth: usize) -> Result<(), Option<String>> {
    use crate::model::{RegionShape, Target};
    if depth > MAX_WITHIN {
        return Err(Some(format!("sets are left out of one another, or measured from, more than \
                            {MAX_WITHIN} deep here, each within the last")));
    }
    // a set's point held and its own terms filled, in turn
    type Terms = Vec<crate::model::RegionTerm>;
    let held = |q: usize, sk: &mut Sketch| -> Result<Terms, Option<String>> {
        let mut inner = probes.terms.get(&q).cloned().unwrap_or_default();
        fill_sets(sk, &mut inner, probes, q, depth + 1)?;
        for x in sk.own_params(EntRef::point(q)) {
            sk.params[x as usize].fixed = true;
        }
        Ok(inner)
    };
    let fill = |t: &mut Target, sk: &mut Sketch| -> Result<(), Option<String>> {
        if let Target::Set { probe, terms } = t {
            if probes.terms.get(&(*probe as usize)).is_none_or(|t| t.is_empty()) {
                let said = probes.refused.contains(&(*probe as usize));
                return Err((!said)
                    .then(|| "a set measured from states nothing of its point".to_string()));
            }
            *terms = held(*probe as usize, sk)?;
        }
        Ok(())
    };
    // a set no term reads still has its point held (`Probes::idle`)
    for &q in probes.idle.get(&probe).into_iter().flatten() {
        held(q, sk)?;
    }
    for t in terms.iter_mut() {
        match &mut t.shape {
            RegionShape::Measured { of } => {
                for (target, _) in of.iter_mut() {
                    fill(target, sk)?;
                }
            }
            RegionShape::Ends { edge } | RegionShape::Reach { edge }
            | RegionShape::Outside { set: edge } => fill(edge, sk)?,
            RegionShape::Join { of } => {
                for target in of.iter_mut() {
                    fill(target, sk)?;
                }
            }
            _ => {}
        }
    }
    Ok(())
}
