//! A boundary graph on the original features and the moving contacts.
//! A source seam is a curve of one parameter. Clipping it against
//! competing poses gives endpoints for two-pose intersection arcs.
//!
//! A cut is indexed by its two generators, with one time per use.
//! Continue from the source seams, rims and original endpoint edges.
//! Resolve isolated cusp ends and independent triple meetings.
//! Ambiguous incidence or a failed exposure check declines the trial.
//! Discovery and global visibility checks are numerical. The support
//! charts and implicit edge equations are independent of fit spacing.
mod clearance;
pub(in crate::swept::arranged::rounded) mod hull;
mod solve;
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
                if offset.abs() < 1e-4 && end.t[0] == end.t[1] {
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
                let ds = 0.5 * law.screws[0].ratio * (a * db - b * da) / (a - b).powi(2);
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
    fn cap(&self, tool: &Brep, k: Face) -> Option<Surface>;
    fn support(&self, law: Law, k: Face) -> Option<support::Support>;
}
impl Core {
    fn sign(&self, face: Face) -> V {
        signs(self.faces.iter().position(|&x| x == face.0).unwrap())
    }
}
impl Geometry for Core {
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
    fn support(&self, law: Law, k: Face) -> Option<support::Support> {
        self.box_support(law, k)
    }
}
struct Graph<'a, C: Geometry> {
    field: &'a Field<C>,
    points: Vec<V>,
    edges: Vec<Edge>,
    ports: BTreeMap<Pair, Vec<(usize, State)>>,
    law: Law,
}
impl<'a, C: Geometry> Graph<'a, C> {
    fn new(field: &'a Field<C>, h: V) -> Self {
        let law =
            Law { f: field.core.frame(), h, r: field.core.radius(), screws: field.screws, roll: field.roll };
        Self { field, law, ports: BTreeMap::new(), points: vec![], edges: vec![] }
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
        // Near a fold the competing minimum on a rim can be only
        // cubically deep in the time separation. Reserve three more
        // decimal places for that search. Keep the sewing tolerance.
        let tol = if matches!(b, Boundary::Rim(..)) { error * 1e-3 } else { error };
        let hidden = |u| {
            let state = b.at(&law, u)?;
            if local_feature.is_some_and(|f| folded(state, f)) {
                return Some((true, None));
            }
            let (d, _, t) = field.witness_at(state.x, law.r, tol)?;
            Some((d < -tol, Some(t)))
        };
        let mut cuts = vec![l];
        let mut last = l;
        // Probe strictly inside each incidence interval. Its endpoints
        // can be higher-order contacts and are checked after sewing.
        let mut visible = false;
        let mut first = 0;
        let mut probes = (0..=80)
            .map(|k| l + (h - l) * ((k as f64 + 0.2) / 80.4))
            .collect::<Vec<_>>();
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
                    for face in pair {
                        self.port([face, Face(q.face, tag)], id, State { x: p.x, t: [p.t[0], q.time] })
                    }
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
        let mut singles = vec![];
        for (&pair, pts) in self.ports.clone().iter() {
            if pts.len() != 1 {
                continue;
            }
            let p = pts[0].1;
            if pair[0] == pair[1] {
                if pair[0].1 != 0
                    || (p.t[1] - p.t[0]).abs() * self.law.screws.iter().map(|s| s.ratio.abs()).sum::<f64>()
                        > 0.5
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
            } else {
                singles.push((pair, p))
            }
        }
        // Disconnected components of the unmatched feature graph are
        // independent. A triangle with degree two at each label is
        // forced. Never guess a matching for an ambiguous component.
        while let Some(first) = singles.pop() {
            let mut group = vec![first];
            for label in first.0 {
                let i = singles.iter().position(|(pair, _)| pair.contains(&label))?;
                group.push(singles.swap_remove(i));
            }
            let third = *group[1].0.iter().find(|x| !first.0.contains(x))?;
            if !group[2].0.contains(&third)
                || singles.iter().any(|(p, _)| p.iter().any(|f| first.0.contains(f) || *f == third))
            {
                return None;
            }
            group.sort_by_key(|entry| entry.0);
            self.triple(group)?;
        }
        Some(())
    }
    fn triple(&mut self, singles: Vec<(Pair, State)>) -> Option<()> {
        // Three single ends AB, BC, AC can meet away from any
        // seam. March from the best separated pair until the
        // third pose wins, then solve all six equations jointly.
        let mut faces = BTreeMap::new();
        for (pair, p) in &singles {
            for j in 0..2 {
                faces.entry(pair[j]).or_insert(vec![]).push(p.t[j])
            }
        }
        if faces.len() != 3 || singles.len() != 3 {
            return None;
        }
        if faces.values().any(|q| q.len() != 2) {
            return None;
        }
        let mut times = [0.; 3];
        let labels: Vec<_> = faces.keys().copied().collect();
        for i in 0..3 {
            times[i] = faces[&labels[i]].iter().sum::<f64>() * 0.5
        }
        let mut x = scale(singles.iter().fold([0.; 3], |a, p| add(a, p.1.x)), 1. / 3.);
        let &(pair, mut p) = singles.iter().max_by(|a, b| {
            let dt = |q: State| (q.t[0] - q.t[1]).abs();
            dt(a.1).total_cmp(&dt(b.1))
        })?;
        let mut dir =
            delta(State { x, t: pair.map(|k| times[labels.binary_search(&k).unwrap()]) }.vec(), p.vec());
        let mut seeded = false;
        let initial = p;
        for step in 0..200 {
            (p, dir) = (0..10)
                .find_map(|n| self.law.step(pair.map(|k| self.feature(k)), p, dir, 0.02 * 0.5f64.powi(n)))?;

            let (d, _, t) = self.field.witness(p.x, self.law.r)?;
            if d < -self.field.error {
                if step == 0 {
                    p = initial;
                    dir = dir.map(|v| -v);
                    continue;
                }
                let q = self.field.foot(p.x, t, f64::INFINITY)?;
                seeded = true;
                x = p.x;
                for i in 0..3 {
                    times[i] = pair.iter().position(|&k| k == labels[i]).map_or(q.time, |j| p.t[j])
                }
                break;
            }
        }
        if !seeded {
            return None;
        }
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
        let i = self.node(x);
        for (pair, _) in singles {
            let p = State { x, t: pair.map(|f| times[labels.binary_search(&f).unwrap()]) };
            if !self.clear(p, pair.map(|k| self.feature(k))) {
                return None;
            }
            self.port(pair, i, p);
        }
        Some(())
    }
    // Start at a regular end. A pose time can reverse on an arc,
    // so step along the intersection in (x,y,z,t1,t2) instead.
    fn connect(&mut self) -> Option<()> {
        for (&pair, pts) in &self.ports {
            let [(i, a), (j, b)] = pts[..] else { return None };
            let features = pair.map(|f| self.feature(f));
            let (i, a, j, b) = if a.t[0] == a.t[1] { (j, b, i, a) } else { (i, a, j, b) };
            if pair[0] == pair[1]
                && (pair[0].1 != 0
                    || (a.t[1] - a.t[0]).abs() * self.law.screws.iter().map(|s| s.ratio.abs()).sum::<f64>()
                        > 0.5)
            {
                return None;
            }
            // Even a very short arc can turn through the transverse
            // plane near its last seam. Compare the chord against the
            // terminal tangent before using a single guide interval.
            let terminal = if b.t[0] != b.t[1] && pair[0] != pair[1] {
                self.law.tangent(features, b, delta(b.vec(), a.vec()))
            } else {
                None
            };
            let mut guide = vec![(0., a)];
            let mut dir = delta(b.vec(), a.vec());
            let mut p = a;
            let mut distance = 0.;
            for k in 0..512 {
                let end = len(delta(b.vec(), p.vec()));
                let aligned = terminal.is_none_or(|d| {
                    let v = delta(b.vec(), p.vec());
                    let projection: f64 = v.iter().zip(d).map(|(x, y)| x * y).sum();
                    projection.abs() >= 0.8 * end
                });
                let q = if (end < 0.004 && aligned) || pair[0] == pair[1] {
                    b
                } else {
                    let (q, d) = [1., -1.].into_iter().take(if k == 0 { 2 } else { 1 }).find_map(|s| {
                        (0..10).find_map(|n| {
                            let h = 0.65 * end.min(0.035) * 0.5f64.powi(n);
                            let (q, d) = self.law.step(features, p, dir.map(|v| s * v), h)?;
                            self.clear(q, features).then_some((q, d))
                        })
                    })?;
                    dir = d;
                    q
                };
                distance += len(delta(p.vec(), q.vec()));
                guide.push((distance, q));
                if q == b {
                    break;
                }
                p = q;
            }
            if !(distance > 0.) || guide.last()?.1 != b {
                return None;
            }
            let b = Boundary::Cut(features, guide);
            self.edges.push(Edge { pair, ends: [i, j], b, range: [0., distance] });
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
