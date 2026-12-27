//! Regions of the material surfaces that bound the sweep, and their
//! division along level curves.
//!
//! A region is a set of rings of directed trim uses on one generator.
//! A linear level set h = c meets the rings an even number of times.
//! Its segments inside the region pair those crossings, and each child
//! ring follows the boundary to a crossing and takes the segment back.
//! Both children use every segment once, in opposite directions.
use super::source::{second, Source};
use crate::{
    geom::Curve,
    swept::degree::{Generator, Hit, Seam, SeamKind},
    topo::{Brep, EdgeCurve},
    util::space::*,
    V,
};
use std::sync::atomic::AtomicUsize;

/// A directed run of stations of one arc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Use {
    pub arc: usize,
    pub side: usize,
    pub reversed: bool,
    pub lo: usize,
    pub hi: usize,
}
pub type Ring = Vec<Use>;

#[derive(Clone)]
pub struct Piece {
    pub generator: Generator,
    pub rings: Vec<Ring>,
}

/// Traced arcs, then the cuts of one generator.
pub struct Arcs<'a> {
    pub traced: &'a [Vec<Seam>],
    pub cuts: Vec<Vec<Seam>>,
}
impl Arcs<'_> {
    pub fn get(&self, i: usize) -> &[Seam] {
        if i < self.traced.len() {
            &self.traced[i]
        } else {
            &self.cuts[i - self.traced.len()]
        }
    }
}

/// One station of a flattened ring. The last station of each use is
/// left to the next, except where a point stands still between them: the
/// sheet is at that one point at all the times from one to the other.
#[derive(Clone, Copy, Debug)]
pub struct At {
    pub used: usize,
    pub station: usize,
    pub args: V,
    pub world: V,
    pub normal: V,
    /// It is the last station of its use, and the next is at the same point
    /// at another time.
    pub still: bool,
}

/// The moving generator in its three material coordinates.
pub struct Material<'a> {
    pub src: &'a Source<'a>,
    pub generator: Generator,
    pub period: [Option<f64>; 2],
    /// Sign of the outward normal against the ordered partials, for a
    /// generator with a global plane chart.
    pub side: f64,
    /// Divisions its region has been given so far.
    pub divisions: AtomicUsize,
}

impl<'a> Material<'a> {
    pub fn new(src: &'a Source<'a>, generator: Generator) -> Self {
        let period = match generator {
            Generator::Knot(..) => unreachable!("a knot line bounds no region"),
            Generator::Slid(i) => src.kept[i].periods(),
            Generator::Edge(i) => [edge_curve(src.tool, i).period(), None],
            Generator::Face(i) | Generator::Start(i) | Generator::End(i) => src.periods[i],
        };
        Self { src, generator, period, side: 1., divisions: AtomicUsize::new(0) }
    }
    /// World point, its partials, the constraint and its gradient.
    /// The constraint vanishes on the bounding material.
    pub fn jet(&self, x: V) -> Option<(V, [V; 3], f64, V)> {
        match self.generator {
            Generator::Knot(..) => None,
            Generator::Slid(i) => {
                let (p, a, b) = self.src.kept[i].d1([x[0], x[1]]);
                Some((p, [a, b, [0.; 3]], x[2], [0., 0., 1.]))
            }
            Generator::Face(i) => self.src.jet(i, x).map(|j| (j.world, j.tangents, j.g, j.grad)),
            Generator::Edge(i) => {
                let (m, w) = self.src.beat(x[2])?;
                let (p, d) = edge_curve(self.src.tool, i).d1(x[0]);
                let v = w.velocity(p);
                Some((m.point(p), [m.vector(d), [0.; 3], m.vector(v)], x[1], [0., 1., 0.]))
            }
            Generator::Start(i) | Generator::End(i) => {
                let t = f64::from(u8::from(matches!(self.generator, Generator::End(_))));
                let m = self.src.path.at(t).ok()?;
                let [p, a, b, ..] = second(&self.src.tool.faces()[i].surface, self.src.periods[i], [x[0], x[1]])?;
                Some((m.point(p), [m.vector(a), m.vector(b), [0.; 3]], x[2] - t, [0., 0., 1.]))
            }
        }
    }
    /// Stations with periods unwrapped along the ring.
    pub fn flatten(&self, arcs: &Arcs, ring: &Ring) -> Vec<At> {
        let mut out: Vec<At> = vec![];
        // The time and the place at either end of a use.
        let end = |u: &Use, last: bool| {
            let z = &arcs.get(u.arc)[if u.reversed == last { u.lo } else { u.hi }];
            (z.sides[u.side].args[2], z.point)
        };
        for (k, u) in ring.iter().enumerate() {
            let line = arcs.get(u.arc);
            let n = u.hi - u.lo;
            let (here, there) = (end(u, true), end(&ring[(k + 1) % ring.len()], false));
            let still = (here.0 - there.0).abs() > 1e-6 && distance(here.1, there.1) < 1e-9;
            for i in 0..n + usize::from(still) {
                let station = if u.reversed { u.hi - i } else { u.lo + i };
                let hit = &line[station].sides[u.side];
                let mut args = hit.args;
                if let Some(q) = out.last() {
                    self.near(&mut args, q.args);
                }
                let mut normal = hit.normal;
                if self.plane().is_some() {
                    if let Some((_, d, ..)) = self.jet(args) {
                        normal = self.outward(&d);
                    }
                }
                let world = line[station].point;
                out.push(At { used: k, station, args, world, normal, still: i == n });
            }
        }
        out
    }
    /// The same for all the rings of a region, on one sheet of its periods: a
    /// hole may be written whole periods away from the ring it is in.
    pub fn flats(&self, arcs: &Arcs, rings: &[Ring]) -> Vec<Vec<At>> {
        let mut out: Vec<Vec<At>> = rings.iter().map(|r| self.flatten(arcs, r)).collect();
        let loops: Vec<Vec<V>> = out.iter().map(|f| f.iter().map(|a| a.args).collect()).collect();
        for (f, s) in out.iter_mut().zip(shifts(self, &loops)) {
            f.iter_mut().for_each(|a| a.args = sub(a.args, s));
        }
        out
    }
    /// The arguments of each use of a ring, both ends included and
    /// periods unwrapped along the ring.
    pub fn runs(&self, arcs: &Arcs, ring: &Ring) -> Vec<Vec<V>> {
        let mut last: Option<V> = None;
        let mut out = vec![];
        for u in ring {
            let line = arcs.get(u.arc);
            let mut run = vec![];
            for i in 0..=u.hi - u.lo {
                let mut x = line[if u.reversed { u.hi - i } else { u.lo + i }].sides[u.side].args;
                if let Some(q) = last {
                    self.near(&mut x, q);
                }
                last = Some(x);
                run.push(x);
            }
            out.push(run);
        }
        out
    }
    /// The two free coordinates of a generator with a plane chart.
    pub fn plane(&self) -> Option<[usize; 2]> {
        match self.generator {
            Generator::Edge(_) => Some([0, 2]),
            Generator::Start(_) | Generator::End(_) | Generator::Slid(_) => Some([0, 1]),
            _ => None,
        }
    }
    pub fn outward(&self, d: &[V; 3]) -> V {
        match self.generator {
            Generator::Face(i) => scale(cross(d[0], d[1]), if self.src.tool.faces()[i].reversed { -1. } else { 1. }),
            _ => {
                let [p, q] = self.plane().unwrap();
                scale(cross(d[p], d[q]), self.side)
            }
        }
    }
    pub fn near(&self, x: &mut V, to: V) {
        for k in 0..2 {
            if let Some(p) = self.period[k] {
                x[k] -= p * ((x[k] - to[k]) / p).round();
            }
        }
    }
    /// Mean physical length of a unit step in each coordinate.
    pub fn size(&self, x: &[V]) -> V {
        let mut s = [0.; 3];
        let mut n = 0.;
        for &x in x {
            if let Some((_, d, ..)) = self.jet(x) {
                for k in 0..3 {
                    s[k] += dot(d[k], d[k]);
                }
                n += 1.;
            }
        }
        s.map(|s: f64| if s > 1e-24 { (s / n).sqrt() } else { 1. })
    }
}

pub fn edge_curve(tool: &Brep, i: usize) -> &Curve {
    match &tool.edges()[i].curve {
        EdgeCurve::Curve(c) => c,
        EdgeCurve::Degenerate => unreachable!("a degenerate edge sweeps no surface"),
    }
}

/// The whole periods between the middle of each ring and that of the first.
///
/// Two rings that go round a sheet which closes the other way too bound one
/// band of it or the other, and the nearer is as likely wrong. The one is to the
/// right of the first ring, and the rest are ahead of that by less than a turn.
pub fn shifts(m: &Material, loops: &[Vec<V>]) -> Vec<V> {
    let mid = |l: &[V], k: usize| l.iter().map(|x| x[k]).sum::<f64>() / l.len() as f64;
    let band = || {
        let [p, q] = m.plane()?;
        let (first, last) = (loops[0][0], loops[0][loops[0].len() - 1]);
        // (time, that an edge's sheet has for its second axis, has no period)
        let period = |k: usize| m.period.get(k).copied().flatten();
        let round = |k: usize| Some(((last[k] - first[k]) / period(k)?).round()).filter(|t| *t != 0.);
        let (axis, turns) = round(p).map(|t| (p, t)).or_else(|| round(q).map(|t| (q, t)))?;
        // Ahead along the first the greater second is to the left.
        let greater = (turns > 0.) ^ (axis == p) ^ (m.side < 0.);
        let other = if axis == p { q } else { p };
        Some((axis, other, period(other)?, greater))
    };
    let band = band();
    let one = |l: &Vec<V>| {
        let turns = |k: usize| m.period[k].map_or(0., |p| p * ((mid(l, k) - mid(&loops[0], k)) / p).round());
        let mut out = [turns(0), turns(1), 0.];
        if let Some((axis, other, p, greater)) = band.filter(|_| !std::ptr::eq(l, &loops[0])) {
            // How far one place of it is from the first where that passes it.
            let width = m.period[axis].unwrap();
            let gap = |y: &V| {
                let a = l[0][axis] - y[axis];
                (a - width * (a / width).round()).abs()
            };
            let beside = loops[0].iter().min_by(|x, y| gap(x).total_cmp(&gap(y))).unwrap();
            let off = (l[0][other] - beside[other]) / p;
            out[other] = p * if greater { off.floor() } else { off.ceil() };
        }
        out
    };
    loops.iter().map(one).collect()
}

/// The coordinate a ring winds, with its signed period.
pub fn winds(m: &Material, flat: &[At]) -> Option<(usize, f64)> {
    let (a, z) = (flat[0].args, flat[flat.len() - 1].args);
    (0..2).find_map(|k| {
        let p = m.period[k]?;
        let turns = ((z[k] - a[k]) / p).round();
        (turns != 0.).then_some((k, turns * p))
    })
}

/// A linear height in scaled coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Plane {
    n: V,
    c: f64,
}

struct Tracer<'a> {
    material: &'a Material<'a>,
    size: V,
    /// Largest step.
    step: f64,
    /// Box of the rings. A path that leaves it has left the region.
    lo: V,
    hi: V,
}

impl<'a> Tracer<'a> {
    fn about(material: &'a Material<'a>, size: V, args: impl Iterator<Item = V>) -> Self {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for p in args {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k] * size[k]);
                hi[k] = hi[k].max(p[k] * size[k]);
            }
        }
        Self { material, size, step: norm(sub(hi, lo)) / 400., lo, hi }
    }
    fn scaled(&self, x: V) -> V {
        [0, 1, 2].map(|k| x[k] * self.size[k])
    }
    fn args(&self, y: V) -> V {
        [0, 1, 2].map(|k| y[k] / self.size[k])
    }
    fn gradient(&self, y: V) -> Option<(f64, V)> {
        let (_, _, g, d) = self.material.jet(self.args(y))?;
        Some((g, [0, 1, 2].map(|k| d[k] / self.size[k])))
    }
    /// Nearest point of the constraint and the plane.
    fn settle(&self, mut y: V, p: Plane) -> Option<V> {
        for _ in 0..12 {
            let (g, d) = self.gradient(y)?;
            let h = dot(p.n, y) - p.c;
            // Least change that solves both linear equations.
            let (aa, ab, bb) = (dot(d, d), dot(d, p.n), dot(p.n, p.n));
            let det = aa * bb - ab * ab;
            if !(det > 1e-9 * aa * bb) {
                return None;
            }
            let (l, m) = ((-g * bb + h * ab) / det, (-h * aa + g * ab) / det);
            let move_ = add(scale(d, l), scale(p.n, m));
            y = add(y, move_);
            if norm(move_) < 1e-9 {
                return Some(y);
            }
        }
        None
    }
    /// Follow the plane from 'y' until one target is reached.
    fn follow(&self, from: V, inward: impl Fn(V) -> bool, p: Plane, targets: &[V]) -> Option<(usize, Vec<V>)> {
        let mut path = vec![];
        self.walk(from, inward, p, targets, &mut path).map(|k| (k, path))
    }
    /// The same with the way that was gone, whether or not it came to one.
    fn walk(&self, from: V, inward: impl Fn(V) -> bool, p: Plane, targets: &[V], path: &mut Vec<V>) -> Option<usize> {
        let mut y = from;
        path.push(y);
        let mut last: Option<V> = None;
        let mut h = self.step * 0.25;
        for _ in 0..20000 {
            let pad = 40. * self.step;
            if (0..3).any(|k| y[k] < self.lo[k] - pad || y[k] > self.hi[k] + pad) {
                return None;
            }
            let (_, g) = self.gradient(y)?;
            let mut d = normalised(cross(g, p.n))?;
            match last {
                Some(l) => {
                    if dot(l, d) < 0. {
                        d = scale(d, -1.);
                    }
                }
                None => {
                    if !inward(d) {
                        d = scale(d, -1.);
                    }
                }
            }
            // Slow down near a target.
            let nearest = targets.iter().map(|&b| norm(sub(b, y))).fold(f64::MAX, f64::min);
            h = h.min((0.4 * nearest).max(1e-3 * self.step));
            let reach = targets.iter().enumerate().filter_map(|(k, &b)| {
                let w = sub(b, y);
                let s = dot(w, d);
                (s > 1e-9 && s <= (3. * h).min(1.3 * self.step) && norm(sub(w, scale(d, s))) < 0.1 * s).then_some((s, k))
            });
            if let Some((_, k)) = reach.min_by(|a, b| a.0.total_cmp(&b.0)) {
                path.push(targets[k]);
                return Some(k);
            }
            let next = self.settle(add(y, scale(d, h)), p);
            let turned = next.and_then(|z| {
                let (_, g) = self.gradient(z)?;
                let e = normalised(cross(g, p.n))?;
                // A turn that no shorter step takes is a crease.
                let crease = h < 1e-2 * self.step;
                let (turn, far) = if crease { (0.05, 4.) } else { (0.995, 1.2) };
                (dot(d, e).abs() > turn && norm(sub(z, y)) < far * h).then_some(z)
            });
            match turned {
                Some(z) => {
                    y = z;
                    path.push(z);
                    last = Some(d);
                    h = (1.5 * h).min(self.step);
                }
                None => {
                    h *= 0.4;
                    if h < 1e-5 * self.step {
                        return None;
                    }
                }
            }
        }
        None
    }
    /// The whole turns of its periods that a ring may lie off by, with the
    /// box let out to them.
    fn turned(&mut self) -> Vec<V> {
        let (m, size) = (self.material, self.size);
        let turns = |k: usize| m.period[k].map_or(vec![0.], |p| [0., 1., -1., 2., -2.].map(|i| i * p * size[k]).to_vec());
        let turns: Vec<V> = turns(0).iter().flat_map(|&a| turns(1).into_iter().map(move |b| [a, b, 0.])).collect();
        for k in 0..2 {
            let far = turns.iter().map(|t| t[k]).fold(0., f64::max);
            (self.lo[k], self.hi[k]) = (self.lo[k] - far, self.hi[k] + far);
        }
        turns
    }
    /// Where rings pass a plane, with the ring and the station of each, but
    /// for those beside the one station 'i' of ring 'h'.
    fn passed(&self, flat: &[Vec<At>], turns: &[V], p: Plane, [h, i]: [usize; 2]) -> (Vec<V>, Vec<(usize, usize)>) {
        let (mut targets, mut whose) = (vec![], vec![]);
        for (j, q) in flat.iter().enumerate() {
            for e in 0..q.len() {
                let (p0, p1) = (self.scaled(q[e].args), self.scaled(q[(e + 1) % q.len()].args));
                for (turn, t) in turns.iter().enumerate() {
                    if j == h && turn == 0 && (e + 2 + q.len() - i) % q.len() < 4 {
                        continue;
                    }
                    let (h0, h1) = (dot(p.n, add(p0, *t)) - p.c, dot(p.n, add(p1, *t)) - p.c);
                    if (h0 > 0.) != (h1 > 0.) {
                        targets.push(add(*t, add(p0, scale(sub(p1, p0), h0 / (h0 - h1)))));
                        whose.push((j, e));
                    }
                }
            }
        }
        (targets, whose)
    }
    /// Whether a direction at a ring station enters the region. The
    /// tracer's rings keep the region on the right of the outward normal.
    fn enters(&self, at: &At, ahead: V, d: V) -> bool {
        let Some((_, t, ..)) = self.material.jet(at.args) else { return false };
        let mut w = [0.; 3];
        for k in 0..3 {
            w = add(w, scale(t[k], d[k] / self.size[k]));
        }
        dot(w, cross(ahead, at.normal)) > 0.
    }
}

/// Where a ring crosses a level: the station chosen as the vertex, and the
/// arguments there. Where a point stands still they are the level's own, and
/// the station is the first after it.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    ring: usize,
    at: usize,
    args: V,
}

fn ahead(r: &[At], i: usize) -> V {
    let n = r.len();
    sub(r[(i + 1) % n].world, r[(i + n - 1) % n].world)
}

impl Piece {
    /// Divide along h = c for one material coordinate direction 'n' (in
    /// scaled coordinates). New cuts are appended to 'arcs'.
    /// A region whose rings wind a period is cut at two levels of that
    /// coordinate, half a period apart.
    pub fn divide(&self, m: &Material, arcs: &mut Arcs, size: V, n: V, c: f64) -> Option<Vec<Ring>> {
        let flat = m.flats(arcs, &self.rings);
        let wound = flat.iter().find_map(|f| winds(m, f)).map(|(k, p)| (k, p.abs() * size[k]));
        let mut tr = Tracer::about(m, size, flat.iter().flatten().map(|p| p.args));
        // A ring that goes round a sheet closed the other way too may lie a
        // whole turn of that off from where a curve comes to it.
        let turns: Vec<V> = match wound.map(|(k, _)| (1 - k, m.period[1 - k])) {
            Some((k, Some(p))) => [0., -1., 1.].map(|f| std::array::from_fn(|i| if i == k { f * p * size[k] } else { 0. })).to_vec(),
            _ => vec![[0.; 3]],
        };
        for k in 0..3 {
            let far = turns.iter().fold(0., |a: f64, t| a.max(t[k]));
            (tr.lo[k], tr.hi[k]) = (tr.lo[k] - far, tr.hi[k] + far);
        }
        let height = |p: &At| dot(n, tr.scaled(p.args));
        let mut crossings: Vec<Crossing> = vec![];
        for (ring, r) in flat.iter().enumerate() {
            let len = r.len();
            let start = crossings.len();
            let turn = winds(m, r).map_or(0., |(k, p)| p * size[k] * n[k]);
            for i in 0..len {
                let (mut x, mut y) = (height(&r[i]) - c, height(&r[(i + 1) % len]) - c);
                if i + 1 == len {
                    y += turn;
                }
                if let Some((_, p)) = wound {
                    // Heights from the middle of the nearest level.
                    let s = 0.5 * p * ((x / (0.5 * p)).round());
                    let z = 0.5 * p * ((y / (0.5 * p)).round());
                    let base = if (x - s).abs() < (y - z).abs() { s } else { z };
                    (x, y) = (x - base, y - base);
                }
                if (x > 0.) != (y > 0.) {
                    let j = (i + 1) % len;
                    let near = if x.abs() < y.abs() { i } else { j };
                    crossings.push(if r[i].still {
                        let (p, mut q) = (r[i].args, r[j].args);
                        m.near(&mut q, p);
                        Crossing { ring, at: j, args: add(p, scale(sub(q, p), x / (x - y))) }
                    } else {
                        // (no use starts at its own last station)
                        let at = if r[near].still { i } else { near };
                        Crossing { ring, at, args: r[at].args }
                    });
                }
            }
            let mine = &crossings[start..];
            for (k, a) in mine.iter().enumerate() {
                let b = &mine[(k + 1) % mine.len()];
                if mine.len() > 1 && (b.at + len - a.at) % len < 2 {
                    return None;
                }
            }
        }
        if crossings.is_empty() {
            return None;
        }
        let point = |x: &Crossing| tr.scaled(x.args);
        let mut partner = vec![usize::MAX; crossings.len()];
        let mut link: Vec<Option<(usize, bool)>> = vec![None; crossings.len()];
        let mut added = vec![];
        // The closest stations first: their plane is nearest to the level.
        let mut order: Vec<usize> = (0..crossings.len()).collect();
        let off = |i: usize| {
            let x = dot(n, point(&crossings[i])) - c;
            match wound {
                Some((_, p)) => (x - 0.5 * p * (x / (0.5 * p)).round()).abs(),
                None => x.abs(),
            }
        };
        order.sort_by(|&a, &b| off(a).total_cmp(&off(b)));
        for i in order {
            if partner[i] != usize::MAX {
                continue;
            }
            let x = crossings[i];
            let r = &flat[x.ring];
            let a = point(&x);
            let level = Plane { n, c: dot(n, a) };
            // The other crossings of the plane through this station.
            let mut targets = vec![];
            let mut whose = vec![];
            for (j, y) in crossings.iter().enumerate() {
                if j == i || partner[j] != usize::MAX {
                    continue;
                }
                let q = &flat[y.ring];
                let l = q.len();
                for s in 0..24.min(l) {
                    let e = (y.at + l + s - 24.min(l) / 2) % l;
                    let (mut p0, mut p1) = (tr.scaled(q[e].args), tr.scaled(q[(e + 1) % l].args));
                    if let Some((k, p)) = wound {
                        p0[k] -= p * ((p0[k] - a[k]) / p).round();
                        p1[k] -= p * ((p1[k] - p0[k]) / p).round();
                    }
                    for t in &turns {
                        let (p0, p1) = (add(p0, *t), add(p1, *t));
                        let (h0, h1) = (dot(n, p0) - level.c, dot(n, p1) - level.c);
                        if (h0 > 0.) != (h1 > 0.) {
                            targets.push(add(p0, scale(sub(p1, p0), h0 / (h0 - h1))));
                            whose.push((j, *t));
                        }
                    }
                }
            }
            let go = ahead(r, x.at);
            let inward = |d: V| tr.enters(&At { args: x.args, ..r[x.at] }, go, d);
            // Where the level leaves along the ring, its side is unsure.
            let back = |d: V| !inward(d);
            let Some((k, first)) =
                tr.follow(a, inward, level, &targets).or_else(|| tr.follow(a, back, level, &targets))
            else {
                return None;
            };
            let (j, turn) = whose[k];
            // Tilt the plane through both chosen stations.
            let mut b = add(point(&crossings[j]), turn);
            if let Some((k, p)) = wound {
                b[k] -= p * ((b[k] - a[k]) / p).round();
            }
            let w = sub(b, a);
            let tilted = sub(n, scale(w, dot(n, w) / dot(w, w)));
            let tilted = normalised(tilted)?;
            let level = Plane { n: tilted, c: dot(tilted, a) };
            let Some((_, path)) = tr.follow(a, |d| dot(d, sub(if norm(sub(b, a)) < 2. * tr.step { b } else { first[1] }, a)) > 0., level, &[b]) else {
                return None;
            };
            partner[i] = j;
            partner[j] = i;
            let id = arcs.traced.len() + arcs.cuts.len() + added.len();
            link[i] = Some((id, false));
            link[j] = Some((id, true));
            let ends = [flat[x.ring][x.at].world, flat[crossings[j].ring][crossings[j].at].world];
            added.push(super::refine::arc(m.src, &self.seams(m, &tr, &path, ends)?, 1e-4, 0));
        }
        arcs.cuts.append(&mut added);
        // Boundary intervals leave one crossing and end at the next.
        let mut done = vec![false; crossings.len()];
        let next: Vec<usize> = (0..crossings.len())
            .map(|i| {
                let same: Vec<usize> = (0..crossings.len()).filter(|&j| crossings[j].ring == crossings[i].ring).collect();
                let k = same.iter().position(|&j| j == i).unwrap();
                same[(k + 1) % same.len()]
            })
            .collect();
        let mut rings: Vec<Ring> = vec![];
        for first in 0..crossings.len() {
            if done[first] {
                continue;
            }
            let mut ring = vec![];
            let mut i = first;
            while !done[i] {
                done[i] = true;
                let j = next[i];
                let x = crossings[i];
                interval(&self.rings[x.ring], &flat[x.ring], x.at, crossings[j].at, &mut ring);
                let (arc, reversed) = link[j]?;
                let last = arcs.get(arc).len() - 1;
                ring.push(Use { arc, side: usize::from(reversed), reversed, lo: 0, hi: last });
                i = partner[j];
            }
            if i != first {
                return None;
            }
            rings.push(ring);
        }
        for (k, r) in self.rings.iter().enumerate() {
            if crossings.iter().all(|x| x.ring != k) {
                rings.push(r.clone());
            }
        }
        Some(rings)
    }

    fn seams(&self, m: &Material, tr: &Tracer, path: &[V], ends: [V; 2]) -> Option<Vec<Seam>> {
        let mut out = vec![];
        for (i, &y) in path.iter().enumerate() {
            let args = tr.args(y);
            let (mut point, d, ..) = m.jet(args)?;
            if i == 0 {
                point = ends[0];
            } else if i + 1 == path.len() {
                point = ends[1];
            }
            let normal = normalised(m.outward(&d))?;
            let hit = Hit { generator: self.generator, args, normal, point, distance: 0. };
            let (p, q) = (path[i.max(1) - 1], path[(i + 1).min(path.len() - 1)]);
            let mut w = [0.; 3];
            for k in 0..3 {
                w = add(w, scale(d[k], (q[k] - p[k]) / tr.size[k]));
            }
            let tangent = normalised(w).unwrap_or_default();
            out.push(Seam { kind: SeamKind::Smooth, sides: [hit, hit], point, tangent });
        }
        Some(out)
    }
}

/// Uses of a flattened ring between two of its stations.
fn interval(ring: &Ring, flat: &[At], from: usize, to: usize, out: &mut Ring) {
    let n = flat.len();
    let len = (to + n - from - 1) % n + 1;
    let mut k = 0;
    while k < len {
        let i = (from + k) % n;
        let (u, start) = (flat[i].used, flat[i].station);
        let mut m = k + 1;
        while m < len && (from + m) % n != 0 && flat[(from + m) % n].used == u {
            m += 1;
        }
        let r = ring[u];
        let stop = (from + m) % n;
        let end = if stop != 0 && flat[stop].used == u {
            flat[stop].station
        } else if r.reversed {
            r.lo
        } else {
            r.hi
        };
        let (lo, hi) = if r.reversed { (end, start) } else { (start, end) };
        out.push(Use { lo, hi, ..r });
        k = m;
    }
}

/// A station of a ring, or where it is the first of its use one amid that: a
/// corner has no one side.
fn off_corner(r: &[At], i: usize) -> usize {
    if r[i].used == r[(i + r.len() - 1) % r.len()].used {
        i
    } else {
        i + r[i..].iter().take_while(|a| a.used == r[i].used).count() / 2
    }
}

/// Ways along a generator's sheet from its rings, to either side, as far as
/// the next ring or the end of the sheet: the arguments along each.
pub fn ways(m: &Material, arcs: &Arcs, rings: &[Ring]) -> Vec<Vec<V>> {
    const FROM: usize = 24;
    let flat = m.flats(arcs, rings);
    let pts: Vec<V> = flat.iter().flatten().map(|a| a.args).collect();
    let mut tr = Tracer::about(m, m.size(&pts), pts.iter().copied());
    let turns = tr.turned();
    if !matches!(m.generator, Generator::Start(_) | Generator::End(_) | Generator::Slid(_)) {
        (tr.lo[2], tr.hi[2]) = (0., tr.size[2]);
    }
    let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let starts: Vec<[usize; 3]> =
        (0..flat.len()).flat_map(|h| (0..FROM).flat_map(move |k| (0..6).map(move |w| [h, k, w]))).collect();
    crate::util::par::indices(starts.len(), |s| {
        let [h, k, w] = starts[s];
        let r = &flat[h];
        let i = off_corner(r, r.len() * k / FROM);
        let (a, n) = (tr.scaled(r[i].args), axes[w / 2]);
        let p = Plane { n, c: dot(n, a) };
        let (targets, _) = tr.passed(&flat, &turns, p, [h, i]);
        let go = ahead(r, i);
        let mut path = vec![];
        tr.walk(a, |d| tr.enters(&r[i], go, d) == (w % 2 == 0), p, &targets, &mut path);
        path.into_iter().map(|y| tr.args(y)).collect()
    })
}

/// Follow level curves from ring 'h' into its region, or out of it, to the
/// first ring they meet that is 'wanted'. Also tells whether they come to
/// that ring from inside its own region. The parts on either side of a cut
/// both have it in their rings, and a curve that ends there meets both. A ring
/// may lie whole turns of a period off from where a curve comes to it.
pub fn meets(m: &Material, flat: &[Vec<At>], h: usize, inward: bool, wanted: impl Fn(usize, bool) -> bool) -> Option<(usize, bool)> {
    let pts: Vec<V> = flat.iter().flatten().map(|a| a.args).collect();
    let size = m.size(&pts);
    let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [0.6, 0., 0.8], [0.6, 0.8, 0.], [0., 0.6, 0.8]];
    let mut tr = Tracer::about(m, size, pts.iter().copied());
    let turns = tr.turned();
    let r = &flat[h];
    for n in axes {
        for part in 0..5 {
            let i = off_corner(r, r.len() * part / 5);
            let a = tr.scaled(r[i].args);
            let p = Plane { n, c: dot(n, a) };
            let (targets, whose) = tr.passed(flat, &turns, p, [h, i]);
            let go = ahead(r, i);
            if let Some((k, path)) = tr.follow(a, |d| tr.enters(&r[i], go, d) == inward, p, &targets) {
                let back = sub(path[path.len() - 2], path[path.len() - 1]);
                let here = (0..targets.len()).filter(|&i| i == k || norm(sub(targets[i], targets[k])) < 1e-9);
                let met = here
                    .map(|i| whose[i])
                    .filter(|w| w.0 != h)
                    .map(|(j, e)| (j, tr.enters(&flat[j][e], ahead(&flat[j], e), back)))
                    .find(|&(j, inside)| wanted(j, inside));
                if met.is_some() {
                    return met;
                }
            }
        }
    }
    None
}

/// Collect rings into connected regions. A level curve inside a region
/// joins the rings at its ends, and every region has one boundary.
pub fn group(m: &Material, arcs: &Arcs, rings: Vec<Ring>, holes: &[bool]) -> Option<Vec<Piece>> {
    let mut parent: Vec<usize> = (0..rings.len()).collect();
    let flat: Vec<Vec<At>> = rings.iter().map(|r| m.flatten(arcs, r)).collect();
    for h in (0..rings.len()).filter(|&h| holes[h]) {
        loop {
            let own = parent[h];
            if (0..rings.len()).any(|j| parent[j] == own && !holes[j]) {
                break;
            }
            let other = parent[meets(m, &flat, h, true, |j, inside| inside && parent[j] != own)?.0];
            parent.iter_mut().filter(|p| **p == own).for_each(|p| *p = other);
        }
    }
    // The boundary stands for its region.
    for j in (0..rings.len()).filter(|&j| !holes[j]) {
        let own = parent[j];
        parent.iter_mut().filter(|p| **p == own).for_each(|p| *p = j);
    }
    // Rings that wind a period bound one region together. Of more than two
    // each goes with those its region reaches, till they wind it back.
    let turns: Vec<f64> = flat.iter().map(|f| winds(m, f).map_or(0., |w| w.1.signum())).collect();
    let wound: Vec<usize> = (0..rings.len()).filter(|&i| turns[i] != 0.).collect();
    if wound.len() > 2 {
        for &a in &wound {
            loop {
                let own = parent[a];
                let of: Vec<usize> = (0..rings.len()).filter(|&j| parent[j] == own).collect();
                if of.iter().map(|&j| turns[j]).sum::<f64>() == 0. {
                    break;
                }
                let next = of.iter().find_map(|&k| meets(m, &flat, k, true, |j, inside| inside && parent[j] != own))?;
                let other = parent[next.0];
                parent.iter_mut().filter(|p| **p == own).for_each(|p| *p = other);
            }
        }
    }
    if let [a, b] = wound[..] {
        let (own, other) = (parent[b], parent[a]);
        parent.iter_mut().filter(|p| **p == own).for_each(|p| *p = other);
    }
    let root = |mut i: usize| {
        for _ in 0..rings.len() {
            if parent[i] == i {
                break;
            }
            i = parent[i];
        }
        i
    };
    let mut out: Vec<(usize, Piece)> = vec![];
    for (i, r) in rings.iter().enumerate() {
        let k = root(i);
        if let Some((_, p)) = out.iter_mut().find(|p| p.0 == k) {
            if i == k {
                p.rings.insert(0, r.clone());
            } else {
                p.rings.push(r.clone());
            }
        } else {
            out.push((k, Piece { generator: m.generator, rings: vec![r.clone()] }));
        }
    }
    Some(out.into_iter().map(|p| p.1).collect())
}

/// Signed area of a ring in the plane chart.
pub fn area(x: &[[f64; 2]]) -> f64 {
    let n = x.len();
    0.5 * (0..n).map(|i| x[i][0] * x[(i + 1) % n][1] - x[i][1] * x[(i + 1) % n][0]).sum::<f64>()
}

pub fn within(p: [f64; 2], ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    let mut odd = false;
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) {
            odd = !odd;
        }
    }
    odd
}

/// Group rings by containment in the generator's plane chart. A ring
/// that winds a period bounds one region with its like. A hole goes the
/// other way round than what it is in: whether each does, as a sliver beside
/// another ring can seem to be in it and goes the same way.
pub fn nested(m: &Material, arcs: &Arcs, rings: Vec<Ring>) -> (Vec<Piece>, bool) {
    let axes = m.plane().unwrap();
    let mut wound = vec![];
    let flat: Vec<Vec<[f64; 2]>> = rings
        .iter()
        .enumerate()
        .map(|(k, r)| {
            let f = m.flatten(arcs, r);
            if winds(m, &f).is_some() {
                wound.push(k);
            }
            f.iter().map(|x| axes.map(|k| x.args[k])).collect()
        })
        .collect();
    let boxes: Vec<[[f64; 2]; 2]> = flat
        .iter()
        .map(|f| [0, 1].map(|k| f.iter().fold([f64::MAX, f64::MIN], |[a, b], p| [a.min(p[k]), b.max(p[k])])))
        .collect();
    let mut inside: Vec<Vec<usize>> = vec![vec![]; rings.len()];
    for i in 0..rings.len() {
        for j in 0..rings.len() {
            if i == j || wound.contains(&i) || wound.contains(&j) {
                continue;
            }
            let shifts = |k: usize| match (k < 2).then(|| m.period[k]).flatten() {
                Some(p) => vec![-2. * p, -p, 0., p, 2. * p],
                None => vec![0.],
            };
            // Most stations decide, as rings may share a vertex.
            let hit = shifts(axes[0]).iter().any(|&a| {
                shifts(axes[1]).iter().any(|&b| {
                    let sees = |p: [f64; 2]| (0..2).all(|k| p[k] >= boxes[j][k][0] && p[k] <= boxes[j][k][1]) && within(p, &flat[j]);
                    let n = flat[i].iter().filter(|p| sees([p[0] + a, p[1] + b])).count();
                    2 * n > flat[i].len()
                })
            });
            if hit {
                inside[i].push(j);
            }
        }
    }
    let sense: Vec<bool> = flat.iter().map(|f| area(f) > 0.).collect();
    let clear = (0..rings.len()).all(|i| {
        let mut hosts = inside[i].iter().filter(|&&j| inside[j].len() + 1 == inside[i].len());
        hosts.all(|&j| sense[j] != sense[i])
    });
    let mut out = vec![];
    for i in 0..rings.len() {
        if inside[i].len() % 2 == 1 || wound.contains(&i) {
            continue;
        }
        let mut piece = Piece { generator: m.generator, rings: vec![rings[i].clone()] };
        for j in 0..rings.len() {
            if inside[j].len() == inside[i].len() + 1 && inside[j].contains(&i) {
                piece.rings.push(rings[j].clone());
            }
        }
        out.push(piece);
    }
    if !wound.is_empty() {
        out.push(Piece { generator: m.generator, rings: wound.iter().map(|&i| rings[i].clone()).collect() });
    }
    (out, clear)
}

/// The outward side of a plane chart, from the direction of its rings.
pub fn side(m: &Material, arcs: &Arcs, piece: &Piece) -> f64 {
    let Some(axes) = m.plane() else { return 1. };
    let ring = m.flatten(arcs, &piece.rings[0]);
    if matches!(m.generator, Generator::Slid(_)) || winds(m, &ring).is_some() {
        // What bounds a kept surface knows which way the solid is of it. And a
        // ring that goes round its sheet has no area to tell it by.
        let u = &piece.rings[0][0];
        let h = &arcs.get(u.arc)[u.lo].sides[u.side];
        return m.jet(h.args).map_or(1., |j| dot(cross(j.1[0], j.1[1]), h.normal).signum());
    }
    let x: Vec<[f64; 2]> = ring.iter().map(|x| axes.map(|k| x.args[k])).collect();
    -area(&x).signum()
}

