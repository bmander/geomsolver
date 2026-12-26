//! A boundary graph on the original features and the moving contacts.
//! A source seam is a curve of one parameter. Clipping it against
//! competing poses gives endpoints for two-pose intersection arcs.
//!
//! A cut is indexed by its two generators, with one time per use.
//! Continue from the source seams, rims and original endpoint edges.
//! Resolve cusp ends, simultaneous seam changes and triple meetings.
//! Ambiguous incidence or a failed exposure check declines the trial.
//! Discovery and global visibility checks are numerical. The support
//! charts and implicit edge equations are independent of fit spacing.
mod clearance;
pub(in crate::swept::arranged::rounded) mod hull;
mod solve;
use crate::util::fmath::Det;
use solve::{delta, len, solve};
mod sew;
mod support;
use super::events::{coefficients, seam_flags, section, signs, AXES};
use super::*;
use crate::geom::{Curve, Rigid, Surface};
use crate::topo::EdgeCurve;
use crate::trajectory::Screw;
use std::collections::BTreeMap;
type Span = [f64; 2];

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
// Source index and role. Zero denotes a moving contact, the other
// two values (-1, 1) denote the earlier and later poses.
struct Face(usize, i8);
#[derive(Clone, Copy, Debug, PartialEq)]
struct Feature {
    frame: Frame,
    anchor: V,
    sign: V,
    cap: i8,
}
type Pair = [Face; 2];
#[derive(Clone, Copy, Debug, PartialEq)]
struct State {
    x: V,
    t: Span,
}
#[derive(Clone, Copy, Debug, PartialEq)]
struct Law {
    f: Frame,
    h: V,
    r: f64,
    screws: [Screw; 2],
    roll: Span,
}
impl Law {
    fn pose(&self, t: f64) -> Motion {
        let [a, b] = self.screws;
        a.at(t).unwrap().then(b.at(t).unwrap().inverse())
    }
    fn twist(&self, t: f64) -> Twist {
        let w = Twist::body(self.pose(t));
        Twist { omega: self.f.dir_local(w.omega), v0: self.f.dir_local(w.velocity(self.f.o)) }
    }
}
#[derive(Clone, Debug, PartialEq)]
enum Boundary {
    // A chord provides a transverse plane and initial estimate.
    // The point is the corrected root in that plane.
    Cut([Feature; 2], Vec<(f64, State)>),
    Seam([V; 2], [V; 2]),
    Rim([V; 2], [V; 2], f64),
    Original(Curve, f64),
}
impl Boundary {
    fn at(&self, law: &Law, u: f64) -> Option<State> {
        let (x, t) = match self {
            Self::Cut(pair, guide) => {
                let i = guide.partition_point(|(s, _)| *s < u).clamp(1, guide.len() - 1);
                let (l, a) = guide[i - 1];
                let (h, b) = guide[i];
                if u <= l {
                    return Some(a);
                }
                if u >= h {
                    return Some(b);
                }
                let plane = delta(b.vec(), a.vec()).map(|x| x / (h - l));
                let (end, offset) = if u - l < h - u { (a, u - l) } else { (b, u - h) };
                if offset.abs() < 1e-4 && (end.t[0] == end.t[1] || (offset < 0. && i + 1 == guide.len())) {
                    if let Some(p) = law.departure(*pair, end, plane, offset) {
                        return Some(p);
                    }
                }
                let v = a.vec();
                return law.correct(*pair, std::array::from_fn(|i| v[i] + plane[i] * (u - l)), plane);
            }
            Self::Seam(c, n) => {
                let (c, n) = section(law.twist(u), *c, *n)?;
                (law.pose(u).point(law.f.at(add(c, scale(unit(n), law.r)))), u)
            }
            Self::Rim([a, b], [c, d], t) => {
                (law.pose(*t).point(law.f.at(add(mix(*a, *b, u), scale(unit(mix(*c, *d, u)), law.r)))), *t)
            }
            Self::Original(c, t) => (c.point(u), *t),
        };
        Some(State { x, t: [t; 2] })
    }
    // Differentiate the source curve in its own coordinate. In particular,
    // never evaluate a short seam outside its incidence interval for Newton.
    fn tangent(&self, law: &Law, u: f64) -> Option<V> {
        let offset = |[a, b]: [V; 2], [x, y]: [V; 2], s| {
            let d = mix(x, y, s);
            let n = unit(d);
            let v = sub(y, x);
            let dn = scale(sub(v, scale(n, dot(n, v))), law.r / norm(d));
            law.f.dir(add(sub(b, a), dn))
        };
        match *self {
            Self::Original(ref curve, _) => Some(curve.tangent(u)),
            Self::Rim(c, n, t) => Some(law.pose(t).vector(offset(c, n, u))),
            Self::Seam(c, n) => {
                // Half-angle numerator centred at u. The derivative of
                // tan(rate * dt / 2) at zero is rate / 2.
                let at = coefficients(law.f, law.screws, u);
                let [[a, da], [b, db]] = [0, 1].map(|i| {
                    let v = at(law.f.at(c[i]));
                    [0, 1].map(|j| dot(n[i], v.map(|r| r[j])))
                });
                let s = a / (a - b);
                let ds = 0.5 * law.screws[0].ratio * (a * db - b * da) / (a - b).dpowi(2);
                let (p, d) = section(law.twist(u), c, n)?;
                let pose = law.pose(u);
                let v = pose.velocity(law.f.at(add(p, scale(unit(d), law.r))));
                Some(add(v, pose.vector(scale(offset(c, n, s), ds))))
            }
            Self::Cut(..) => None,
        }
    }
}
trait Geometry: Convex {
    fn clearance(&self, _law: Law) -> bool {
        false
    }
    fn feature(&self, k: Face) -> Feature;
    // Any direction strictly inside the normal cone of this feature.
    fn interior_normal(&self, k: Face) -> V;
    fn cap(&self, tool: &Brep, k: Face) -> Option<Surface>;
    fn support(
        &self,
        law: Law,
        k: Face,
        boundary: impl Iterator<Item = Option<(V, f64)>>,
    ) -> Option<support::Support>;
}
impl Core {
    fn sign(&self, face: Face) -> V {
        signs(self.faces.iter().position(|&x| x == face.0).unwrap())
    }
}
impl Geometry for Core {
    fn interior_normal(&self, k: Face) -> V {
        self.frame.dir(self.sign(k))
    }
    fn feature(&self, k: Face) -> Feature {
        let sign = self.sign(k);
        Feature { frame: self.frame, sign, anchor: [0, 1, 2].map(|i| self.half[i] * sign[i]), cap: k.1 }
    }
    fn cap(&self, tool: &Brep, k: Face) -> Option<Surface> {
        let back = scale(self.frame.dir(self.sign(k)), -1.);
        Some(match tool.faces()[k.0].surface {
            Surface::Cylinder(f, r) => Surface::Cylinder(Frame::new(f.o, f.z, back), r),
            Surface::Sphere(f, r) => Surface::Sphere(Frame::new(f.o, cross(back, self.frame.x), back), r),
            Surface::Plane(f) => Surface::Plane(f),
            _ => return None,
        })
    }
    fn support(
        &self,
        law: Law,
        k: Face,
        _: impl Iterator<Item = Option<(V, f64)>>,
    ) -> Option<support::Support> {
        self.box_support(law, k)
    }
}
struct Graph<'a, C: Geometry> {
    field: &'a Field<C>,
    points: Vec<V>,
    edges: Vec<Edge>,
    saddles: BTreeMap<usize, [V; 2]>,
    crossings: BTreeMap<usize, Vec<(Pair, Face, State)>>,
    ports: BTreeMap<Pair, Vec<(usize, State)>>,
    law: Law,
}
impl<'a, C: Geometry> Graph<'a, C> {
    fn new(field: &'a Field<C>, h: V) -> Self {
        let law =
            Law { f: field.core.frame(), h, r: field.core.radius(), screws: field.screws, roll: field.roll };
        Self {
            field,
            law,
            saddles: BTreeMap::new(),
            crossings: BTreeMap::new(),
            ports: BTreeMap::new(),
            points: vec![],
            edges: vec![],
        }
    }
    fn gap(&self, x: V) -> Option<f64> {
        self.field.at(x, self.law.r).map(|p| p.0)
    }
}
impl Graph<'_, Core> {
    fn source(&mut self, env: &RoundedEnvelope, tool: &Brep) -> Option<()> {
        let [lo, hi] = self.law.roll;
        let panels = env.panels()?;
        let mut rails = BTreeMap::<Pair, Vec<Span>>::new();
        for p in &panels {
            for &j in &p.neighbors {
                if p.face < j {
                    rails.entry([Face(p.face, 0), Face(j, 0)]).or_default().push(p.time)
                }
            }
        }
        for (pair, spans) in rails {
            let mut intervals: Vec<Span> = Vec::new();
            for span in spans {
                if let Some(prev) = intervals.last_mut() {
                    if prev[1] == span[0] {
                        prev[1] = span[1];
                        continue;
                    }
                }
                intervals.push(span)
            }
            let [a, b] = pair.map(|k| env.core.sign(k));
            for range in intervals {
                let (c, n) = seam_flags(a, b, self.law.h)?;
                self.clip(pair, Boundary::Seam(c, n), range)?
            }
        }
        for (end, t) in [(-1, lo), (1, hi)] {
            let pose = env.path.pose(t).ok()?;
            let m = Rigid { r: pose.r, t: pose.p };
            let mut ends = BTreeMap::new();
            for p in &panels {
                if !p.time.contains(&t) {
                    continue;
                }
                let s = env.panel_section(p, t)?;
                for i in 0..2 {
                    let mut pair = [p.face, p.neighbors[i]];
                    pair.sort();
                    ends.insert(pair, s.at([i as f64, 0.])?.point);
                }
                let Domain::Segment(c, n) = s.domain else { return None };
                self.clip([Face(p.face, 0), Face(p.face, end)], Boundary::Rim(c, n, t), [0., 1.])?;
            }
            self.original(tool, end, t, m, &ends, None)?;
        }
        Some(())
    }
}
impl<C: Geometry> Graph<'_, C> {
    fn original(
        &mut self,
        tool: &Brep,
        end: i8,
        t: f64,
        m: Rigid,
        ends: &BTreeMap<[usize; 2], V>,
        seams: Option<&[[usize; 2]]>,
    ) -> Option<()> {
        let v = self.law.twist(t);
        for id in tool.edge_ids() {
            let edge = &tool[id];
            let EdgeCurve::Curve(c) = &edge.curve else { return None };
            let labels = if let Some(pairs) = seams {
                let mut pair = pairs[id.index()];
                pair.sort();
                pair
            } else {
                let mut incident =
                    tool.face_ids().filter(|&k| tool[k].loops.iter().flatten().any(|x| x.edge == id));
                [incident.next()?.index(), incident.next()?.index()]
            };
            let cv = c.moved(&m);
            let [a, b] = edge.t;
            let mut cuts = vec![a, b];
            if let Some(&x) = ends.get(&labels) {
                let mut s = cv.inverse(x);
                if matches!(cv, Curve::Circle(..)) {
                    s += std::f64::consts::TAU * ((0.5 * (a + b) - s) / std::f64::consts::TAU).round()
                }
                if !(a < s && s < b) {
                    return None;
                }
                cuts.insert(1, s);
            }
            for span in cuts.windows(2) {
                let p = self.law.f.local(c.point(0.5 * (span[0] + span[1])));
                let g = dot(self.field.core.project(p).0, v.velocity(p));
                if g * (end as f64) > 0. {
                    self.clip(
                        labels.map(|i| Face(i, end)),
                        Boundary::Original(cv.clone(), t),
                        [span[0], span[1]],
                    )?;
                }
            }
        }
        Some(())
    }
    fn feature(&self, k: Face) -> Feature {
        self.field.core.feature(k)
    }
    fn port(&mut self, mut pair: Pair, id: usize, mut p: State) {
        if pair[0] > pair[1] || pair[0] == pair[1] && p.t[0] > p.t[1] {
            pair.reverse();
            p.t.reverse()
        }
        self.ports.entry(pair).or_default().push((id, p))
    }
    fn node(&mut self, x: V) -> usize {
        if let Some(i) = self.points.iter().position(|p| norm(sub(*p, x)) < self.field.error) {
            return i;
        }
        self.points.push(x);
        self.points.len() - 1
    }
    fn clip(&mut self, pair: Pair, b: Boundary, [l, h]: Span) -> Option<()> {
        let field = self.field;
        let law = self.law;
        let error = self.field.error;
        // For a stationary contact the first nonzero term of squared
        // distance can be quadratic. At a seam use the lower rank
        // support, active on one side of the pose. The other side
        // adds a squared coordinate (RoundedTrim.projectedSquare).
        let local_feature = match b {
            Boundary::Rim(..) => Some(self.feature(pair[0])),
            Boundary::Seam(..) => pair
                .into_iter()
                .map(|k| self.feature(k))
                .min_by_key(|k| k.sign.iter().filter(|&&x| x != 0.).count()),
            _ => None,
        };
        let folded = |p: State, f| law.rows::<4>(p.x, p.t[0], 3, f).1[1][3] < 0.;
        // Near a fold a competing minimum on the rim or the adjacent
        // seam can be only cubically deep in the time separation. Use
        // rim accuracy for the adjoining probe interval on each seam.
        // Elsewhere keep the working tolerance so rounding noise at
        // a stationary pose cannot create a spurious visibility cut.
        const STEPS: usize = 80;
        let span = STEPS as f64 + 0.4;
        let pitch = (h - l) / span;
        let hidden = |u| {
            let state = b.at(&law, u)?;
            if local_feature.is_some_and(|f| folded(state, f)) {
                return Some((true, None));
            }
            let near_rim = matches!(b, Boundary::Seam(..))
                && (u - law.roll[0]).min(law.roll[1] - u) < pitch;
            let tol = if matches!(b, Boundary::Rim(..)) || near_rim { error * 1e-3 } else { error };
            let (d, _, t) = field.witness_at(state.x, law.r, tol)?;
            Some((d < -tol, Some(t)))
        };
        let mut cuts = vec![l];
        let mut last = l;
        // Probe strictly inside each incidence interval. Its endpoints
        // can be higher-order contacts and are checked after sewing.
        let mut visible = false;
        let mut first = 0;
        let mut probes = (0..=STEPS).map(|k| l + (h - l) * ((k as f64 + 0.2) / span)).collect::<Vec<_>>();
        // Do not lose a crossing just inside a seam end. A missing
        // short segment can mimic a three-face event at the vertex.
        probes.insert(0, l + (h - l) * 1e-8);
        probes.push(h - (h - l) * 1e-8);
        if let Some(f) = local_feature {
            // A local fold and a competing pose can hide opposite
            // ends of a single probe interval. Isolate the fold first
            // and test the exposed side even if both ends are hidden.
            let sign = |u| Some(folded(b.at(&law, u)?, f));
            let mut a = l;
            let mut left = sign(a)?;
            let mut extra = vec![];
            for z in probes.iter().copied().chain([h]) {
                let right = sign(z)?;
                if left != right {
                    let (mut yes, mut no) = if left { (z, a) } else { (a, z) };
                    for _ in 0..52 {
                        let m = (yes + no) * 0.5;
                        if m == yes || m == no {
                            break;
                        }
                        if sign(m)? {
                            no = m;
                        } else {
                            yes = m;
                        }
                    }
                    extra.extend([yes, no]);
                }
                a = z;
                left = right;
            }
            probes.extend(extra.into_iter().filter(|&u| l < u && u < h));
            probes.sort_by(f64::total_cmp);
            probes.dedup();
        }
        for (k, u) in probes.into_iter().enumerate() {
            let (hide, _) = hidden(u)?;
            if k == 0 {
                visible = !hide;
                first = usize::from(hide)
            }
            if hide == visible {
                let (mut yes, mut no) = if hide { (last, u) } else { (u, last) };
                for _ in 0..22 {
                    let z = (yes + no) * 0.5;
                    if z == yes || z == no {
                        break;
                    }
                    if hidden(z)?.0 {
                        no = z
                    } else {
                        yes = z
                    }
                }
                let mut z = no;
                // The negative quadratic term identifies a local
                // fold even when the competing pose is closer than
                // the distance tolerance resolves. At a genuine
                // two-pose crossing the witness time is distinct.
                let witness = if let Some(mut t) = hidden(no)?.1 {
                    for _ in 0..12 {
                        let p = b.at(&law, z)?;
                        let q = field.foot(p.x, t, f64::INFINITY)?;
                        t = q.time;
                        let v = b.tangent(&law, z)?;
                        let step = dot(sub(p.x, q.point), q.normal) / dot(v, q.normal);
                        z -= step;
                        if !(l < z && z < h) {
                            return None;
                        }
                        if step.abs() < 1e-12 {
                            break;
                        }
                    }
                    Some(t)
                } else {
                    // The two flanking probes already isolate
                    // this local zero to floating-point precision.
                    z = (yes + no) * 0.5;
                    None
                };
                let p = b.at(&law, z)?;
                if z <= *cuts.last()? {
                    return None;
                }
                let id = self.node(p.x);
                if let Some(t) = witness {
                    let q = field.foot(p.x, t, f64::INFINITY)?;
                    if norm(sub(p.x, q.point)) > error {
                        return None;
                    }
                    let tag = if q.time == law.roll[1] {
                        1
                    } else if q.time == law.roll[0] {
                        -1
                    } else {
                        0
                    };
                    let state = State { x: p.x, t: [p.t[0], q.time] };
                    self.crossings.entry(id).or_default().push((pair, Face(q.face, tag), state));
                } else {
                    self.port(pair, id, p);
                }
                cuts.push(z);
                visible = !visible;
            }
            last = u;
        }
        cuts.push(h);

        for a in cuts[first..].chunks_exact(2) {
            let ends = [self.node(b.at(&self.law, a[0])?.x), self.node(b.at(&self.law, a[1])?.x)];
            self.edges.push(Edge { pair, ends, b: b.clone(), range: [a[0], a[1]] });
        }
        Some(())
    }
}
struct Edge {
    pair: Pair,
    ends: [usize; 2],
    b: Boundary,
    range: Span,
}
pub(in crate::swept::arranged::rounded) fn build(
    env: &RoundedEnvelope,
    tool: &Brep,
    eps: f64,
) -> Option<Brep> {
    let mut g = Graph::new(env.field()?, env.core.half);
    g.source(env, tool)?;
    finish(g, tool, eps)
}
fn finish<C: Geometry>(mut g: Graph<'_, C>, tool: &Brep, eps: f64) -> Option<Brep> {
    g.crossings()?;
    // An empty list of seam crossings cannot exclude a trim loop
    // wholly inside a panel. Require independent clearance in that case.
    if g.ports.is_empty() {
        if !g.field.core.clearance(g.law) {
            return None;
        }
    } else {
        g.events()?;
        g.connect()?;
    }
    g.sew(tool, eps)
}
impl<C: Geometry> Graph<'_, C> {
    // RoundedTrim.crossingSide. Order the two faces at a seam by the direction of travel
    // along the spatial intersection (-tangent, +tangent).
    fn sides(&self, pair: Pair, x: V, t: f64, tangent: V) -> Option<Pair> {
        let rate = |k| {
            let (_, [_, row]) = self.law.rows::<4>(x, t, 3, self.feature(k));
            let dx = dot([row[0], row[1], row[2]], tangent);
            (row[3] > 0.).then_some(-dx / row[3])
        };
        let (mut order, speed) = if pair[0].0 == pair[1].0 {
            // Rim. Increasing time points into the sweep at the
            // first cap and out of the sweep at the last cap.
            let [moving, cap] = pair;
            ([cap, moving], -f64::from(cap.1) * rate(moving)?)
        } else {
            // Adjacent nested features. The higher rank adds one
            // squared coordinate to the lower rank distance.
            let (i, axis) =
                (0..2).find_map(|i| Some((i, self.feature(pair[i]).added(self.feature(pair[1 - i]))?)))?;
            let [low, high] = [pair[i], pair[1 - i]];
            let back = self.law.pose(t).inverse();
            let dq = add(back.vector(tangent), scale(back.velocity(x), rate(low)?));
            let sign = dot(axis, self.field.core.interior_normal(high));
            ([low, high], sign * dot(axis, dq))
        };
        if !speed.is_finite() || speed.abs() <= 1e-12 {
            return None;
        }
        if speed < 0. {
            order.reverse()
        }
        Some(order)
    }
    fn crossings(&mut self) -> Option<()> {
        for (id, cuts) in std::mem::take(&mut self.crossings) {
            match cuts.as_slice() {
                &[(pair, witness, p)] => {
                    for face in pair {
                        self.port([face, witness], id, p)
                    }
                }
                &[(a, _, p), (b, _, q)] => {
                    // Both poses change feature at the same vertex.
                    // Their common normal cross product orients both
                    // seams. There is one outgoing pair on each side.
                    if (p.t[0] - q.t[1]).abs().max((p.t[1] - q.t[0]).abs()) > 1e-8 {
                        return None;
                    }
                    let x = self.points[id];
                    let normal = |k, t| {
                        let (_, [n, _]) = self.law.rows::<4>(x, t, 3, self.feature(k));
                        [n[0], n[1], n[2]]
                    };
                    let tangent = unit(cross(normal(a[0], p.t[0]), normal(b[0], q.t[0])));
                    let left = self.sides(a, x, p.t[0], tangent)?;
                    let right = self.sides(b, x, q.t[0], tangent)?;
                    for i in 0..2 {
                        self.port([left[i], right[i]], id, State { x, t: [p.t[0], q.t[0]] })
                    }
                }
                _ => return None,
            }
        }
        Some(())
    }
    // At a source vertex, an odd incidence leaves one open end
    // of that face. At an ordinary cut, both incident faces need
    // to meet the winning feature from the other pose.
    fn events(&mut self) -> Option<()> {
        for i in 0..self.points.len() {
            if self.ports.values().flatten().any(|x| x.0 == i) {
                continue;
            }
            let mut inc = BTreeMap::new();
            for e in &self.edges {
                for k in 0..2 {
                    if e.ends[k] == i {
                        for f in e.pair {
                            if inc.remove(&f).is_none() {
                                inc.insert(f, e.b.at(&self.law, e.range[k])?.t[0]);
                            }
                        }
                    }
                }
            }
            if inc.len() == 2 {
                let mut it = inc.into_iter();
                let (a, t) = it.next()?;
                let (b, u) = it.next()?;
                self.port([a, b], i, State { x: self.points[i], t: [t, u] });
            } else if !inc.is_empty() {
                return None;
            }
        }

        // Use the symmetric time series up to a half-separation of
        // 0.5 radians. Validate against the original pose equations.
        let cusps: Vec<_> = self
            .ports
            .iter()
            .filter(|(pair, pts)| pair[0] == pair[1] && pts.len() == 1)
            .map(|(&pair, pts)| (pair, pts[0].1))
            .collect();
        for (pair, p) in cusps {
            if pair[0].1 != 0
                || (p.t[1] - p.t[0]).abs() * self.law.screws.iter().map(|s| s.ratio.abs()).sum::<f64>() > 1.
            {
                return None;
            }
            let mut v = p.vec();
            v[3] = (v[3] + v[4]) * 0.5;
            v[4] = v[3];
            let q = self.law.correct(pair.map(|a| self.feature(a)), v, [0., 0., 0., -1., 1.])?;
            let i = self.node(q.x);
            if !self.clear(q, pair.map(|k| self.feature(k))) {
                return None;
            }
            self.port(pair, i, q);
        }
        // Discover the third pose on the exposed branch. Each triple
        // toggles AB, BC, CA. Two odd sides suffice to reduce the
        // unmatched count (RoundedTrim.tripleParity). The third can
        // be an internal arc between consecutive meetings.
        loop {
            let odd: Vec<_> = self.ports.iter().filter(|(_, v)| v.len() % 2 == 1).collect();
            if odd.is_empty() {
                return Some(());
            }
            let mut starts: Vec<_> = odd
                .iter()
                .flat_map(|&(&pair, pts)| pts.iter().map(move |&(id, p)| (pair, id, p)))
                .filter(|(_, _, p)| p.t[0] != p.t[1])
                .collect();
            starts.sort_by(|a, b| (b.2.t[1] - b.2.t[0]).abs().total_cmp(&(a.2.t[1] - a.2.t[0]).abs()));
            let (labels, x, times) = starts.into_iter().find_map(|(pair, id, p)| {
                let dir = self.inward(pair, id, p)?;
                let (labels, x, times) = self.triple(pair, p, dir)?;
                let other = labels[2];
                let incident =
                    odd.iter().any(|(ab, _)| ab.contains(&other) && ab.iter().any(|k| pair.contains(k)));
                incident.then_some((labels, x, times))
            })?;
            let id = self.node(x);
            for (i, j) in [(0, 1), (0, 2), (1, 2)] {
                self.port([labels[i], labels[j]], id, State { x, t: [times[i], times[j]] });
            }
        }
    }
    fn triple(&self, pair: Pair, mut p: State, mut dir: solve::Five) -> Option<([Face; 3], V, [f64; 3])> {
        let features = pair.map(|k| self.feature(k));
        let tol = self.field.error * 1e-3;
        for _ in 0..200 {
            let (mut next, d, mut time) = (0..14).find_map(|n| {
                let step = self.law.step(features, p, dir, 0.02 * 0.5f64.dpowi(n))?;
                let (d, _, t) = self.field.witness_at(step.0.x, self.law.r, tol)?;
                (d < -tol || self.clear(step.0, features)).then_some((step, d, t))
            })?;
            if d < -tol {
                // Approach the first hidden sample from the exposed
                // side before identifying the third active support.
                let mut lo = p;
                for _ in 0..14 {
                    let a = lo.vec();
                    let step = delta(next.0.vec(), a);
                    let m =
                        self.law.correct(features, std::array::from_fn(|i| a[i] + 0.5 * step[i]), step)?;
                    let (g, _, t) = self.field.witness_at(m.x, self.law.r, tol)?;
                    if g < -tol {
                        next.0 = m;
                        time = t;
                    } else {
                        lo = m;
                    }
                }
                let p = next.0;
                let q = self.field.foot(p.x, time, f64::INFINITY)?;
                let tag = if q.time == self.law.roll[0] {
                    -1
                } else if q.time == self.law.roll[1] {
                    1
                } else {
                    0
                };
                let third = Face(q.face, tag);
                if pair.contains(&third) {
                    return None;
                }
                let labels = [pair[0], pair[1], third];
                let (x, times) = self.refine(labels, p.x, [p.t[0], p.t[1], q.time])?;
                return Some((labels, x, times));
            }
            (p, dir) = next;
        }
        None
    }
    fn refine(&self, labels: [Face; 3], mut x: V, mut times: [f64; 3]) -> Option<(V, [f64; 3])> {
        for _ in 0..25 {
            let mut m = [[0.; 6]; 6];
            let mut r = [0.; 6];
            for i in 0..3 {
                let (a, b) = self.law.rows(x, times[i], 3 + i, self.feature(labels[i]));
                r[2 * i..2 * i + 2].copy_from_slice(&a);
                m[2 * i..2 * i + 2].copy_from_slice(&b);
            }
            let d = solve(m, r)?;
            for i in 0..3 {
                x[i] -= d[i];
                times[i] -= d[3 + i];
                if !(self.law.roll[0]..=self.law.roll[1]).contains(&times[i]) {
                    return None;
                }
            }
            if d.iter().all(|z| z.abs() < 1e-11) {
                break;
            }
        }
        for i in 0..3 {
            let j = (i + 1) % 3;
            let p = State { x, t: [times[i], times[j]] };
            if !self.clear(p, [self.feature(labels[i]), self.feature(labels[j])]) {
                return None;
            }
        }
        Some((x, times))
    }
    // RoundedTrim.tubeSectors. Cylinder caps and moving corners are tubes about a line or
    // a curve. If their spines cross, the two offset sheets touch at
    // radius r along the common perpendicular. The two intersection
    // branches cross here. A regular continuation would run through
    // the vertex and join opposite exposed sectors on each sheet.
    fn saddle(&self, pair: Pair, pts: &[(usize, State)]) -> Option<(State, [V; 2])> {
        let features = pair.map(|k| self.feature(k));
        let mut u = [0.; 2];
        let mut t = pts[0].1.t;
        for i in 0..2 {
            let f = features[i];
            let rank = f.sign.iter().filter(|&&s| s != 0.).count();
            if f.cap == 0 && rank == 3 {
                u[i] = pts.iter().map(|p| p.1.t[i]).sum::<f64>() / pts.len() as f64;
            } else if f.cap == 0 || rank != 2 {
                return None;
            }
        }
        for _ in 0..16 {
            if (0..2).any(|i| features[i].cap == 0 && !(self.law.roll[0]..=self.law.roll[1]).contains(&u[i]))
            {
                return None;
            }
            let [(a, v), (b, w)] = [0, 1].map(|i| {
                let f = features[i];
                let c = f.frame.at(f.anchor);
                if f.cap == 0 {
                    t[i] = u[i];
                    let pose = self.law.pose(t[i]);
                    (pose.point(c), pose.velocity(c))
                } else {
                    let pose = self.law.pose(t[i]);
                    let axis = f.frame.dir(f.sign.map(|x| if x == 0. { 1. } else { 0. }));
                    (pose.point(add(c, scale(axis, u[i]))), pose.vector(axis))
                }
            });
            let r = sub(b, a);
            if norm(r) < 1e-12 * self.law.r {
                let normal = cross(v, w);
                if !(norm(normal) > 1e-10 * norm(v) * norm(w)) {
                    return None;
                }
                let n = unit(normal);
                let mut found = None;
                for sign in [-1., 1.] {
                    let p = State { x: add(a, scale(n, sign * self.law.r)), t };
                    if self.clear(p, features)
                        && (0..2).all(|i| {
                            features[i].cap != 0 || self.law.rows::<4>(p.x, t[i], 3, features[i]).1[1][3] > 0.
                        })
                    {
                        if found.is_some() {
                            return None;
                        }
                        found = Some((p, [v, w]));
                    }
                }
                return found;
            }
            let delta = solve([[dot(v, v), -dot(v, w)], [-dot(w, v), dot(w, w)]], [dot(v, r), -dot(w, r)])?;
            for i in 0..2 {
                u[i] += delta[i];
            }
        }
        None
    }
    // A pair can have several exposed arcs. Use the active side
    // of a source seam to orient the spatial tangent into the arc.
    fn inward(&self, pair: Pair, id: usize, p: State) -> Option<solve::Five> {
        let [a, b] = [0, 1].map(|i| {
            let (_, [n, _]) = self.law.rows::<4>(p.x, p.t[i], 3, self.feature(pair[i]));
            [n[0], n[1], n[2]]
        });
        let v = unit(cross(a, b));
        for edge in &self.edges {
            if matches!(edge.b, Boundary::Cut(..)) {
                continue;
            }
            if let Some(j) = edge.ends.iter().position(|&n| n == id) {
                let t = edge.b.at(&self.law, edge.range[j])?.t[0];
                if let Some(i) = (0..2).find(|&i| edge.pair.contains(&pair[i]) && (p.t[i] - t).abs() < 1e-8) {
                    let sides = self.sides(edge.pair, p.x, t, v)?;
                    let [x, y, z] = if sides[1] == pair[i] { v } else { scale(v, -1.) };
                    return self.law.tangent(pair.map(|k| self.feature(k)), p, [x, y, z, 0., 0.]);
                }
            }
        }
        None
    }
    // Start at a regular end. A pose time can reverse on an arc,
    // so step along the intersection in (x,y,z,t1,t2) instead.
    fn connect(&mut self) -> Option<()> {
        for (pair, mut pts) in std::mem::take(&mut self.ports) {
            if pts.len() % 2 != 0 {
                return None;
            }

            let features = pair.map(|f| self.feature(f));
            let saddle = if pts.len() == 4 {
                if let Some((p, axes)) = self.saddle(pair, &pts) {
                    let id = self.points.len();
                    if self.node(p.x) != id {
                        return None;
                    }
                    self.saddles.insert(id, axes);
                    Some((id, p))
                } else {
                    None
                }
            } else {
                None
            };
            while !pts.is_empty() {
                let multiple = pts.len() > 2 || saddle.is_some();
                let start = pts.iter().position(|(_, p)| p.t[0] != p.t[1]).unwrap_or(pts.len() - 1);
                let (i, a) = pts.remove(start);
                if pair[0] == pair[1]
                    && (multiple
                        || pair[0].1 != 0
                        || (a.t[1] - a.t[0]).abs()
                            * self.law.screws.iter().map(|s| s.ratio.abs()).sum::<f64>()
                            > 1.)
                {
                    return None;
                }
                let mut guide = vec![(0., a)];
                let mut dir =
                    if multiple { self.inward(pair, i, a)? } else { delta(pts[0].1.vec(), a.vec()) };
                let mut p = a;
                let mut distance = 0.;
                let mut target = None;
                for k in 0..512 {
                    // Limit each step by the nearest remaining end. Only
                    // consume an end approached along its incoming branch.
                    let gap = |b: State| len(delta(b.vec(), p.vec()));
                    let ends = saddle.as_slice();
                    let options = if saddle.is_some() { ends } else { &pts[..] };
                    let (index, &(j, b)) = options
                        .iter()
                        .enumerate()
                        .min_by(|(_, (_, a)), (_, (_, b))| gap(*a).total_cmp(&gap(*b)))?;
                    let end = gap(b);
                    let aligned = |d: solve::Five| {
                        let v = delta(b.vec(), p.vec());
                        v.iter().zip(d).map(|(x, y)| x * y).sum::<f64>()
                    };
                    let close = if end >= 0.004 {
                        false
                    } else if saddle.is_some() {
                        aligned(dir) > 0.8 * end
                    } else if multiple {
                        aligned(dir) > 0.
                            && self.inward(pair, j, b).map_or_else(
                                || {
                                    self.law
                                        .tangent(features, b, dir)
                                        .is_some_and(|d| aligned(d) >= 0.8 * end)
                                },
                                |d| aligned(d) <= -0.8 * end,
                            )
                    } else {
                        b.t[0] == b.t[1]
                            || self
                                .law
                                .tangent(features, b, delta(b.vec(), a.vec()))
                                .is_none_or(|d| aligned(d).abs() >= 0.8 * end)
                    };
                    let q = if close || pair[0] == pair[1] {
                        target = Some(index);
                        b
                    } else {
                        let (q, d) = [1., -1.]
                            .into_iter()
                            .take(if k == 0 && !multiple { 2 } else { 1 })
                            .find_map(|s| {
                                (0..10).find_map(|n| {
                                    let h = 0.65 * end.min(0.035) * 0.5f64.dpowi(n);
                                    let (q, d) = self.law.step(features, p, dir.map(|v| s * v), h)?;
                                    self.clear(q, features).then_some((q, d))
                                })
                            })?;
                        dir = d;
                        q
                    };
                    distance += len(delta(p.vec(), q.vec()));
                    guide.push((distance, q));
                    if target.is_some() {
                        break;
                    }
                    p = q;
                }
                let index = target?;
                let (j, _) = saddle.unwrap_or_else(|| pts.remove(index));
                if !(distance > 0.) {
                    return None;
                }
                let b = Boundary::Cut(features, guide);
                self.edges.push(Edge { pair, ends: [i, j], b, range: [0., distance] });
            }
        }
        Some(())
    }
    fn clear(&self, p: State, pair: [Feature; 2]) -> bool {
        let law = self.law;
        for (t, k) in p.t.into_iter().zip(pair) {
            if t < law.roll[0] - 1e-9 || t > law.roll[1] + 1e-9 {
                return false;
            }
            let back = law.pose(t).inverse();
            let q = law.f.local(back.point(p.x));
            let v = law.f.dir_local(back.velocity(p.x));
            let d = self.field.core.project(q).0;
            let slope = dot(d, v);
            let tol = self.field.error * (1. + norm(v));
            if (k.cap == 0 && slope.abs() > tol) || slope * (k.cap as f64) > tol {
                return false;
            }
            let local = k.frame.local(back.point(p.x));
            let expected = law.f.dir_local(k.frame.dir(k.mask(sub(local, k.anchor))));
            if norm(sub(d, expected)) > self.field.error || (norm(d) - law.r).abs() > self.field.error {
                return false;
            }
        }
        self.gap(p.x).is_some_and(|g| g.abs() < 2. * self.field.error)
    }
}
