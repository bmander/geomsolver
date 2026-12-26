//! **The gap between two solids in closed form** (#1372), where the faceting's interval holds the
//! figure asked: a clearance is claimed at the number the drawing gives, and a measurement known to
//! a sagitta either side of it can never say yes.
//!
//! What is read is the exact B-reps the facets were meshed from.  Of every two faces whose facets
//! come near enough to be the nearest, two planes facing or two cylinders about parallel axes give
//! a line they share — the planes' normal, the cylinders' axis — and about it each face near lies
//! between two radii and between two heights (`Seen::radii`, `Seen::heights`), so two faces are no
//! nearer than those ranges stand apart.  The least of that over **every** pair of near faces, each
//! by the best of the lines and of its own facets less their sagittas, bounds the whole solids'
//! distance from below; the pairs not near are farther by their facets alone.  A point of one face
//! whose foot is on the other bounds it from above.  Nothing here is chosen by a tolerance on
//! parallel or coaxial: a tilt or an offset widens the ranges by what it moves the faces, so a pair
//! nearly coaxial is given its own distance or none.

use crate::fmath::Det;
use super::{boundary_pairs, piece_nearest, CONTACT};
use crate::brep::geom::{Curve, Frame, Surface};
use crate::brep::query::{Located, Place};
use crate::brep::topo::{Brep, Edge, EdgeCurve, Face};
use crate::csg::Piece;
use crate::solid::{EvaluatedSolid, Exact, Rigid};
use crate::space::{cross, dot, norm, sub};
use std::collections::{BTreeMap, BTreeSet};

type V = [f64; 3];

/// The most shared lines read: more would only tighten what the first few leave loose.
const LINES: usize = 16;
/// How near parallel two normals or two axes must stand to be asked for a line (the sine between
/// them).  It decides only what is tried: a line that suits a pair badly bounds it loosely.
const ALIKE: f64 = 1e-3;

/// Which way round two solids stand whose boundaries do not meet.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Standing {
    Apart,
    /// The first wholly in the second.
    Within,
}

/// What the closed forms came to: the boundaries' distance between two bounds, and the faces and
/// points (in the first solid's coordinates) the upper one was read at.
pub(super) struct Reading {
    pub lower: f64,
    pub upper: f64,
    pub at: Option<(usize, usize, V, V)>,
}

/// **How far apart the boundaries of `a` and `b` stand**, `b` moved by `pose`, or `None` where a
/// solid is no exact build, no two near faces share a line, the boundaries come within contact of
/// each other, the solids do not stand as `standing` says, or the bounds leave the spacing `asked`
/// between them.  `gap` is the distance of their
/// facets, `pb` being `b`'s in `a`'s coordinates, and `sag` how far each solid's may be off.
#[allow(clippy::too_many_arguments)]
pub(super) fn read(
    a: &EvaluatedSolid,
    b: &EvaluatedSolid,
    pose: Option<crate::envelope::Motion>,
    pb: &[Piece],
    gap: f64,
    sag: [f64; 2],
    size: f64,
    standing: Standing,
    asked: f64,
) -> Option<Reading> {
    let ((xa, of_a), (xb, of_b)) = (a.exact()?, b.exact()?);
    let pa = a.boundary();
    if xa.mm != xb.mm || of_a.len() != pa.len() || of_b.len() != pb.len() {
        return None;
    }
    let (slack, contact) = (sag[0] + sag[1], CONTACT * size);
    let into_a = a.between(b, pose);
    let into_b = into_a.inverse();
    let (sa, sb) = (Seen::new(xa, a, of_a, sag[0]), Seen::new(xb, b, of_b, sag[1]));

    // the faces near enough to be the nearest, by how near their facets come, and the lines the
    // ones alike share; two alike and in contact are not this reading's, and end it at once
    let mut near: BTreeMap<(u32, u32), f64> = BTreeMap::new();
    let mut points: Vec<(u32, u32, V)> = Vec::new();
    let mut lines: Vec<(V, V)> = Vec::new();
    let mut tested: BTreeSet<(u32, u32)> = BTreeSet::new();
    let touching = std::cell::Cell::new(false);
    let reach = || if touching.get() { f64::NEG_INFINITY } else { gap + 2.0 * slack };
    boundary_pairs(pa, pb, reach, |i, k| {
        let pair = (of_a[i], of_b[k]);
        let (d, x, _) = piece_nearest(&pa[i], &pb[k]);
        if d > gap + 2.0 * slack {
            return;
        }
        let first = !near.contains_key(&pair);
        let kind = alike(&sa, pair.0, &sb, pair.1, &into_b);
        let least = near.entry(pair).or_insert(d);
        *least = least.min(d);
        if d <= gap + slack {
            points.push((pair.0, pair.1, x));
        }
        let Some(kind) = kind else { return };
        if d <= slack && tested.insert(pair) {
            touching.set(sa.on(pair.0, x).and_then(|p| {
                let p = into_b.point(p);
                Some(norm(sub(sb.on(pair.1, p)?, p)) <= contact)
            }).unwrap_or(false));
        }
        let Some(at) = frame(&sa.face(pair.0).surface).filter(|_| first) else { return };
        let line = (sa.model(at.o), at.z);
        // two planes read heights alone, which any line that way gives
        let known = |&(o, u): &(V, V)| norm(cross(u, line.1)) <= 1e-12
            && (matches!(kind, Alike::Planes) || radius(o, line) <= 1e-9 * size);
        if lines.len() < LINES && !lines.iter().any(known) {
            lines.push(line);
        }
    });
    if touching.get() || lines.is_empty() {
        return None;
    }

    // every pair that could be the nearest, each by the best that bounds it, the nearest first; one
    // left under the spacing ends it where no two faces alike are there to be nearer than it
    let refutable = points.iter().any(|&(f, g, _)| alike(&sa, f, &sb, g, &into_b).is_some());
    let mut near: Vec<_> = near.into_iter().collect();
    near.sort_by(|p, q| p.1.total_cmp(&q.1));
    let mut lower = gap + slack;
    for ((f, g), d) in near {
        let mut bound = d - slack;
        for &line in &lines {
            bound = bound.max(apart(&sa, f, &sb, g, line, &into_b));
        }
        lower = lower.min(bound);
        if lower <= contact || (lower < asked && !refutable) {
            return None;
        }
    }

    // a point of one face whose foot is on the other: the distance is no more than theirs
    let (mut upper, mut at) = (f64::INFINITY, None);
    for (f, g, x) in points {
        let Some(axes) = alike(&sa, f, &sb, g, &into_b) else { continue };
        for p in tried(&sa, f, &sb, g, axes, x, &into_b) {
            let (Some(p), true) = (sa.on(f, p), upper > lower + contact * 1e-3) else { continue };
            let Some(q) = sb.on(g, into_b.point(p)) else { continue };
            let d = norm(sub(into_b.point(p), q));
            if d < upper {
                (upper, at) = (d, Some((f, g, p, q)));
            }
        }
    }
    let piece = |of: &[u32], f: u32| of.iter().position(|&x| x == f);
    let at = at.and_then(|(f, g, p, q): (u32, u32, V, V)|
        Some((piece(of_a, f)?, piece(of_b, g)?, p, into_a.point(q))));
    // the two are one number where the forms meet, but for the rounding of reading it twice; one
    // over the other by more says a face is not what it was read as, and nothing is said of it
    let decides = lower >= asked || upper < asked;
    if lower > upper + contact * 1e-3 || !decides {
        return None;
    }
    // asked last: a point placed against a swept solid reads its every sheet
    if !stand(&sa, &sb, &into_b, &into_a, standing)? {
        return None;
    }
    Some(Reading { lower: lower.min(upper), upper, at })
}

fn along(p: V, t: f64, d: V) -> V {
    std::array::from_fn(|k| p[k] + t * d[k])
}

/// Two faces of the kinds this reads: planes, or cylinders about axes that run together.
#[derive(Clone, Copy)]
enum Alike {
    Planes,
    Cylinders,
}

fn alike(a: &Seen, f: u32, b: &Seen, g: u32, into_b: &Rigid) -> Option<Alike> {
    let (kind, z, w) = match (&a.face(f).surface, &b.face(g).surface) {
        (Surface::Plane(p), Surface::Plane(q)) => (Alike::Planes, p.z, q.z),
        (Surface::Cylinder(p, _), Surface::Cylinder(q, _)) => (Alike::Cylinders, p.z, q.z),
        _ => return None,
    };
    (norm(cross(into_b.vector(z), w)) <= ALIKE).then_some(kind)
}

/// The points of face `f` to look for a foot on face `g` from: the facets' nearest, and for two
/// cylinders the ones their axes' offset points at, where eccentric ones come nearest.
fn tried(a: &Seen, f: u32, b: &Seen, g: u32, kind: Alike, x: V, into_b: &Rigid) -> Vec<V> {
    let mut out = vec![x];
    if let (Alike::Cylinders, Surface::Cylinder(p, r), Surface::Cylinder(q, _)) =
        (kind, &a.face(f).surface, &b.face(g).surface)
    {
        let on = along(a.model(p.o), dot(sub(x, a.model(p.o)), p.z), p.z);
        let from = sub(into_b.point(on), b.model(q.o));
        let off = sub(from, q.z.map(|z| z * dot(from, q.z)));
        let l = norm(off);
        if l > 0.0 {
            // the offset in the first solid's coordinates: a rigid motion's rows, turned back
            let off: V = std::array::from_fn(|j| (0..3).map(|i| into_b.r[i][j] * off[i]).sum());
            out.extend([1.0, -1.0].map(|s| along(on, s * r / a.x.mm / l, off)));
        }
    }
    out
}

/// The least face `f` of `a` and face `g` of `b` can stand apart, by the radii and the heights
/// each keeps to about `line`: two points at radii `ρ` and `ρ'` and heights `h` and `h'` are no
/// nearer than `√((ρ − ρ')² + (h − h')²)`.
fn apart(a: &Seen, f: u32, b: &Seen, g: u32, line: (V, V), into_b: &Rigid) -> f64 {
    let there = (into_b.point(line.0), into_b.vector(line.1));
    let between = |p: Range, q: Range| (q.lo - p.hi).max(p.lo - q.hi).max(0.0);
    let out = between(a.radii(f, line), b.radii(g, there));
    out.dhypot(between(a.heights(f, line), b.heights(g, there)))
}

/// Whether the solids stand as `standing` says, their boundaries known not to meet: each shell of
/// either then lies wholly on one side of the other's boundary, and one point of it says which.
/// `None` where a point is not read.
fn stand(a: &Seen, b: &Seen, into_b: &Rigid, into_a: &Rigid, standing: Standing) -> Option<bool> {
    let all = |of: &Seen, to: &Seen, by: &Rigid, place: Place| {
        let brep = &of.x.brep;
        for shell in brep.connected_shells() {
            let c = shell.iter().flat_map(|&f| brep.face(f).loops.iter().flatten()).next()?;
            let p = of.model(brep.vertex(brep.edge(c.edge).v[0]).p);
            match to.at.solid_place(to.mm(by.point(p))) {
                Place::On => return None,
                found if found != place => return Some(false),
                _ => {}
            }
        }
        Some(true)
    };
    let first = if standing == Standing::Within { Place::In } else { Place::Out };
    Some(all(a, b, into_b, first)? && all(b, a, into_a, Place::Out)?)
}

/// The values a face keeps to.
#[derive(Clone, Copy, Debug)]
struct Range {
    lo: f64,
    hi: f64,
}

impl Range {
    fn of(values: impl IntoIterator<Item = f64>) -> Range {
        values.into_iter().fold(Range { lo: f64::INFINITY, hi: f64::NEG_INFINITY },
            |r, x| Range { lo: r.lo.min(x), hi: r.hi.max(x) })
    }
    fn hull(self, o: Range) -> Range {
        Range { lo: self.lo.min(o.lo), hi: self.hi.max(o.hi) }
    }
    fn grown(self, by: f64) -> Range {
        Range { lo: self.lo - by, hi: self.hi + by }
    }
}

/// The frame a surface with an axis or a normal stands on.
fn frame(s: &Surface) -> Option<&Frame> {
    match s {
        Surface::Plane(f) | Surface::Cylinder(f, _) | Surface::Cone(f, ..)
        | Surface::Sphere(f, _) | Surface::Torus(f, ..) => Some(f),
        _ => None,
    }
}

/// How far `p` stands from the line through `o` along the unit `u`.
fn radius(p: V, (o, u): (V, V)) -> f64 {
    norm(cross(sub(p, o), u))
}

/// How near the line the segment from `p` to `q` comes.
fn least_radius(p: V, q: V, line: (V, V)) -> f64 {
    let square = |v: V| along(v, -dot(v, line.1), line.1);
    let (w, d) = (square(sub(p, line.0)), square(sub(q, p)));
    let dd = dot(d, d);
    let t = if dd > 0.0 { (-dot(w, d) / dd).clamp(0.0, 1.0) } else { 0.0 };
    norm(along(w, t, d))
}

/// The radii a flat convex facet keeps to: greatest at a corner; least on a side, or nothing where
/// the line goes through it — seen along the line, every side passes it the same way round.
fn flat_radii(pts: &[V], line: (V, V)) -> Range {
    let sides = || pts.iter().zip(pts.iter().cycle().skip(1)).map(|(&p, &q)| (p, q));
    let turns = Range::of(sides().map(|(p, q)| dot(cross(sub(p, line.0), sub(q, line.0)), line.1)));
    let through = turns.lo >= 0.0 || turns.hi <= 0.0;
    let least = if through { 0.0 } else {
        sides().map(|(p, q)| least_radius(p, q, line)).fold(f64::INFINITY, f64::min)
    };
    Range { lo: least, hi: pts.iter().map(|&p| radius(p, line)).fold(0.0, f64::max) }
}

/// A solid's exact B-rep read in the solid's own coordinates (model units), beside its facets.
struct Seen<'a> {
    x: &'a Exact,
    at: Located<'a>,
    /// Its facets, by B-rep face, and how far a face may stand off them.
    facets: BTreeMap<u32, Vec<&'a [V]>>,
    sag: f64,
}

impl<'a> Seen<'a> {
    fn new(x: &'a Exact, e: &'a EvaluatedSolid, of: &[u32], sag: f64) -> Seen<'a> {
        let mut facets: BTreeMap<u32, Vec<&'a [V]>> = BTreeMap::new();
        for (p, &f) in e.boundary().iter().zip(of) {
            facets.entry(f).or_default().push(&p.pts);
        }
        let at = Located::new(&x.brep, 1e-9 * x.brep.size());
        Seen { x, at, facets, sag }
    }

    fn brep(&self) -> &Brep {
        &self.x.brep
    }
    fn face(&self, f: u32) -> &Face {
        &self.brep().faces()[f as usize]
    }
    fn model(&self, p: V) -> V {
        p.map(|x| x / self.x.mm)
    }
    fn mm(&self, p: V) -> V {
        p.map(|x| x * self.x.mm)
    }

    /// The foot of `p` on face `f`, where the face holds it.
    fn on(&self, f: u32, p: V) -> Option<V> {
        let s = &self.face(f).surface;
        let q = s.point(s.inverse(self.mm(p)));
        (q.iter().all(|x| x.is_finite()) && self.at.face_place(f as usize, q) != Place::Out)
            .then(|| self.model(q))
    }

    /// What the facets of face `f` say of the whole face, `read` the range each keeps to of
    /// something that moves no more than the point it is read at.
    fn faceted(&self, f: u32, read: impl Fn(&[V]) -> Range) -> Range {
        match self.facets.get(&f) {
            // a face that meshed to nothing is not known at all
            None => Range { lo: f64::NEG_INFINITY, hi: f64::INFINITY },
            Some(all) => all.iter().fold(Range::of([]), |r, p| r.hull(read(p))).grown(self.sag),
        }
    }

    /// `read` over every edge of face `f`, or `None` where it does not read one.
    fn boundary(&self, f: u32, read: impl Fn(usize, &Edge) -> Option<Range>) -> Option<Range> {
        let mut all = Range::of([]);
        for c in self.face(f).loops.iter().flatten() {
            let e = self.brep().edge(c.edge);
            all = all.hull(read(c.edge.index(), e)?.grown(e.tol() / self.x.mm));
        }
        (all.lo <= all.hi).then_some(all)
    }

    fn ends(&self, e: &Edge) -> [V; 2] {
        e.v.map(|v| self.model(self.brep().vertex(v).p))
    }

    /// The faces edge `e` is of.
    fn faces_of(&self, e: usize) -> impl Iterator<Item = u32> + '_ {
        self.brep().uses()[e].iter().map(|u| u.face.index() as u32)
    }

    /// **The heights face `f` keeps to along `u` from `o`.**  A height is linear, so on a surface
    /// ruled by lines it is greatest and least on the face's edges.
    fn heights(&self, f: u32, (o, u): (V, V)) -> Range {
        let height = |p: V| dot(sub(p, o), u);
        let mut r = self.faceted(f, |p| Range::of(p.iter().map(|&x| height(x))));
        let exact = match &self.face(f).surface {
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) =>
                self.boundary(f, |i, e| self.edge_heights(i, e, (o, u))),
            Surface::Sphere(at, s) => {
                let (h, s) = (height(self.model(at.o)), s / self.x.mm);
                Some(Range { lo: h - s, hi: h + s })
            }
            Surface::Torus(at, ring, tube) => {
                let h = height(self.model(at.o));
                let s = (ring * norm(cross(at.z, u)) + tube) / self.x.mm;
                Some(Range { lo: h - s, hi: h + s })
            }
            _ => None,
        };
        if let Some(e) = exact {
            r = Range { lo: r.lo.max(e.lo), hi: r.hi.min(e.hi) };
        }
        r
    }

    fn edge_heights(&self, i: usize, e: &Edge, (o, u): (V, V)) -> Option<Range> {
        let height = |p: V| dot(sub(p, o), u);
        let ends = Range::of(self.ends(e).map(height));
        match &e.curve {
            EdgeCurve::Degenerate | EdgeCurve::Curve(Curve::Line { .. }) => Some(ends),
            EdgeCurve::Curve(Curve::Circle(at, r)) => {
                // its ends, and the two points it turns at, where the edge reaches them
                let (x, y) = (dot(at.x, u), dot(at.y, u));
                let (h, s) = (height(self.model(at.o)), r * x.dhypot(y) / self.x.mm);
                let turn = y.datan2(x);
                let holds = |t: f64| {
                    let tau = std::f64::consts::TAU;
                    let first = t + ((e.t[0] - t) / tau - 1e-9).ceil() * tau;
                    first <= e.t[1] + 1e-9
                };
                let top = holds(turn).then_some(h + s);
                let foot = holds(turn + std::f64::consts::PI).then_some(h - s);
                Some(ends.hull(Range::of(top.into_iter().chain(foot))))
            }
            // any curve in a plane square to `u` keeps its height, but for the plane's lean
            _ => self.faces_of(i).filter_map(|g| match &self.face(g).surface {
                Surface::Plane(at) => {
                    let lean = norm(cross(at.z, u)) * self.brep().size() / self.x.mm;
                    Some(ends.grown(lean))
                }
                _ => None,
            }).min_by(|p, q| (p.hi - p.lo).total_cmp(&(q.hi - q.lo))),
        }
    }

    /// **The radii face `f` keeps to about the line.**  The distance from a line is convex along
    /// any other, so on a surface ruled by lines it is greatest on the face's edges; it is least
    /// there too on a plane whose crossing with the line the face does not hold, and on a cylinder
    /// whose rulings all run away from the line.
    fn radii(&self, f: u32, line: (V, V)) -> Range {
        let mut r = self.faceted(f, |p| flat_radii(p, line));
        r.lo = r.lo.max(0.0);
        if let Some(t) = self.turned(f, line) {
            r = Range { lo: r.lo.max(t.lo), hi: r.hi.min(t.hi) };
        }
        let least = match &self.face(f).surface {
            Surface::Plane(at) => {
                let (n, down) = (at.z, dot(line.1, at.z));
                let t = dot(sub(self.model(at.o), line.0), n) / down;
                let x = self.mm(along(line.0, t, line.1));
                // (one along the line comes as near it on an edge as anywhere)
                x.iter().any(|c| !c.is_finite())
                    || self.at.face_place(f as usize, x) == Place::Out
            }
            Surface::Cylinder(at, _) => {
                let out = along(at.z, -dot(at.z, line.1), line.1);
                let run = self.faceted(f, |p| {
                    Range::of(p.iter().map(|&x| dot(sub(x, line.0), out)))
                });
                run.lo > 0.0 || run.hi < 0.0
            }
            Surface::Cone(..) => false,
            _ => return r,
        };
        if let Some(e) = self.boundary(f, |i, e| self.edge_radii(i, e, line)) {
            r.hi = r.hi.min(e.hi);
            if least {
                r.lo = r.lo.max(e.lo);
            }
        }
        r
    }

    /// A curved face about an axis of its own, read about the line: a point `ρ` out from its axis
    /// at a place `δ` from the line is `ρ cos φ − δ` to `ρ + δ` from it, `φ` the lean between them.
    fn turned(&self, f: u32, line: (V, V)) -> Option<Range> {
        let s = &self.face(f).surface;
        let at = frame(s)?;
        let own = (self.model(at.o), at.z);
        let mm = self.x.mm;
        let out = match s {
            Surface::Cylinder(_, r) => Range { lo: r / mm, hi: r / mm },
            Surface::Torus(_, ring, tube) =>
                Range { lo: ((ring - tube) / mm).max(0.0), hi: (ring + tube) / mm },
            // straight out from its axis along each ruling, on the one nappe a face keeps to
            Surface::Cone(..) => self.boundary(f, |_, e| self.straight_radii(e, own))?,
            // a ball leans nowhere: its middle's distance, a radius either way
            Surface::Sphere(_, r) => {
                let (d, r) = (radius(own.0, line), r / mm);
                return Some(Range { lo: d - r, hi: d + r });
            }
            _ => return None,
        };
        let span = self.heights(f, own);
        if !(span.lo.is_finite() && span.hi.is_finite()) {
            return None;
        }
        // the axis's distance from the line over the face's stretch of it: convex, so greatest at
        // an end, and no less than either end's less the stretch's lean
        let (p, q) = (along(own.0, span.lo, own.1), along(own.0, span.hi, own.1));
        let (dp, dq) = (radius(p, line), radius(q, line));
        let lean = norm(cross(own.1, line.1));
        let (most, least) = (dp.max(dq), dp.max(dq) - lean * (span.hi - span.lo));
        let level = dot(own.1, line.1).abs().min(1.0);
        Some(Range {
            lo: (out.lo * level - most).max(least - out.hi).max(0.0),
            hi: out.hi + most,
        })
    }

    fn edge_radii(&self, i: usize, e: &Edge, line: (V, V)) -> Option<Range> {
        self.straight_radii(e, line).or_else(|| {
            // any curve on a cylinder keeps to the radii the cylinder does
            self.faces_of(i)
                .filter(|&g| matches!(self.face(g).surface, Surface::Cylinder(..)))
                .filter_map(|g| self.turned(g, line))
                .min_by(|p, q| (p.hi - p.lo).total_cmp(&(q.hi - q.lo)))
        })
    }

    /// A line's radii or a circle's.
    fn straight_radii(&self, e: &Edge, line: (V, V)) -> Option<Range> {
        let [p, q] = self.ends(e);
        let ends = Range::of([radius(p, line), radius(q, line)]);
        match &e.curve {
            EdgeCurve::Degenerate => Some(ends),
            EdgeCurve::Curve(Curve::Line { .. }) => {
                Some(Range { lo: ends.lo.min(least_radius(p, q, line)), hi: ends.hi })
            }
            EdgeCurve::Curve(Curve::Circle(at, r)) => {
                let (d, r) = (radius(self.model(at.o), line), r / self.x.mm);
                let level = dot(at.z, line.1).abs().min(1.0);
                Some(Range { lo: (r * level - d).max(d - r).max(0.0), hi: d + r })
            }
            _ => None,
        }
    }
}
