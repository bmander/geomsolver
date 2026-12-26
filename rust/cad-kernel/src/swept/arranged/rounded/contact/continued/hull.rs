//! Project onto the inset hull before continuing a two-pose trim.
//! The support plane with largest positive excess either contains the
//! foot in its facet or the foot lies on an edge or vertex. In the
//! latter case clamp the station on each finite edge.
use crate::util::fmath::Det;
use super::super::super::polytope::Polytope;
use super::super::events::{coefficients, roots};
use super::*;
struct Facet {
    face: usize,
    n: V,
    p: V,
    sides: Vec<(V, V)>,
}
struct Segment {
    a: V,
    d: V,
    square: f64,
    face: usize,
    ends: [usize; 2],
}
pub(super) struct Hull {
    pub(super) poly: Polytope,
    facets: Vec<Facet>,
    segments: Vec<Segment>,
    features: Vec<Feature>,
    pub(super) flags: Vec<Vec<usize>>,
}
impl Hull {
    fn read(tool: &Brep, eps: f64) -> Option<Self> {
        if !tool
            .faces()
            .iter()
            .any(|f| matches!(f.surface, Surface::Sphere(..)))
        {
            return None;
        }
        let poly = Polytope::read(tool, eps)?;
        let mut facets = vec![];
        let mut segments = vec![];
        let mut flags = vec![];
        let mut features = vec![];
        let mut corner = vec![usize::MAX; poly.flags.len()];
        for (id, face) in tool.faces().iter().enumerate() {
            let ids: Vec<_> = face.loops[0]
                .iter()
                .map(|c| tool[c.edge].v[usize::from(c.reversed)].index())
                .collect();
            if matches!(face.surface, Surface::Sphere(..)) {
                for &i in &ids {
                    corner[i] = id;
                }
            }
            flags.push(ids);
        }
        for (i, s) in poly.surfaces.iter().enumerate() {
            let ids = &flags[i];
            let mut anchor = [0.; 3];
            let (frame, sign) = match *s {
                Surface::Plane(f) => {
                    let n = poly.flags[*ids.first()?].n;
                    let p = poly.flags[ids[0]].c;
                    let mut sides = vec![];
                    for (&a, &b) in ids.iter().zip(ids.iter().cycle().skip(1)) {
                        let a = poly.flags[a].c;
                        let d = sub(poly.flags[b].c, a);
                        sides.push((a, cross(d, n)));
                    }
                    facets.push(Facet { face: i, n, p, sides });
                    anchor[2] = -poly.radius * dot(n, f.z);
                    (f, [0., 0., 1.])
                }
                Surface::Cylinder(f, _) => {
                    let i0 = ids[0];
                    let i1 = *ids.iter().find(|&&j| corner[i0] != corner[j])?;
                    let a = poly.flags[i0].c;
                    let d = sub(poly.flags[i1].c, a);
                    let square = dot(d, d);
                    if !(square > eps * eps) {
                        return None;
                    }
                    segments.push(Segment {
                        a,
                        d,
                        square,
                        face: i,
                        ends: [corner[i0], corner[i1]],
                    });
                    (f, [1., 1., 0.])
                }
                Surface::Sphere(f, _) => (f, [1.; 3]),
                _ => return None,
            };
            features.push(Feature {
                frame,
                sign,
                anchor,
                cap: 0,
            });
        }
        Some(Self {
            poly,
            facets,
            segments,
            features,
            flags,
        })
    }
}
impl Convex for Hull {
    fn radius(&self) -> f64 {
        self.poly.radius
    }
    fn frame(&self) -> Frame {
        Frame::WORLD
    }
    fn project(&self, q: V) -> (V, usize) {
        let mut plane = None;
        let mut max = 0.;
        for f in &self.facets {
            let h = dot(sub(q, f.p), f.n);
            if h > max {
                max = h;
                plane = Some(f);
            }
        }
        let Some(f) = plane else {
            return ([0.; 3], usize::MAX);
        };
        if f.sides.iter().all(|&(a, n)| dot(sub(q, a), n) <= 0.) {
            return (scale(f.n, max), f.face);
        }
        let mut nearest = (f64::INFINITY, [0.; 3], usize::MAX);
        for e in &self.segments {
            let p = sub(q, e.a);
            let t = dot(p, e.d) / e.square;
            let d = sub(p, scale(e.d, t.clamp(0., 1.)));
            let v = dot(d, d);
            if v < nearest.0 {
                nearest = (
                    v,
                    d,
                    if t <= 0. {
                        e.ends[0]
                    } else if t >= 1. {
                        e.ends[1]
                    } else {
                        e.face
                    },
                );
            }
        }
        (nearest.1, nearest.2)
    }
    fn active(&self, i: usize, _: V, v: V) -> V {
        let f = self.features[i];
        f.frame.dir(f.mask(f.frame.dir_local(v)))
    }
}
impl Geometry for Hull {
    fn interior_normal(&self, k: Face) -> V {
        self.flags[k.0].iter().fold([0.; 3], |v, &i| add(v, self.poly.flags[i].n))
    }
    fn clearance(&self, law: Law) -> bool {
        self.excludes_competitors(law)
    }
    fn feature(&self, k: Face) -> Feature {
        Feature { cap: k.1, ..self.features[k.0] }
    }
    fn cap(&self, _: &Brep, k: Face) -> Option<Surface> {
        Some(self.poly.surfaces[k.0].clone())
    }
    fn support(
        &self,
        law: Law,
        k: Face,
        boundary: impl Iterator<Item = Option<(V, f64)>>,
    ) -> Option<support::Support> {
        self.poly_support(law, k, boundary)
    }
}

// A seam can change incidence only at a zero of one of its endpoint
// velocities. Use a half-angle chart centred in the roll.
fn times(law: &Law, c: V, n: V) -> Option<Vec<f64>> {
    let [l, h] = law.roll;
    let mid = (l + h) * 0.5;
    let rate = law.screws[0].ratio;
    if (h - l) * rate.abs() >= std::f64::consts::TAU {
        return None;
    }
    let v = coefficients(Frame::WORLD, law.screws, mid)(c);
    let q = [0, 1, 2].map(|i| dot(n, v.map(|x| x[i])));
    if q.iter().all(|x| x.abs() < 1e-14) {
        return None;
    }
    if rate == 0. {
        return Some(vec![]);
    }
    let limit = ((h - l) * rate.abs() * 0.25).dtan();
    Some(
        roots(&q, limit)
            .into_iter()
            .map(|u| mid + 2. * u.datan() / rate)
            .filter(|&t| t > l && t < h)
            .collect(),
    )
}
impl Graph<'_, Hull> {
    fn poly_source(&mut self, tool: &Brep, path: &Trajectory) -> Option<()> {
        let poly = &self.field.core.poly;
        let law = self.law;
        let [l, h] = law.roll;
        let cuts = poly
            .flags
            .iter()
            .map(|s| times(&law, s.c, s.n))
            .collect::<Option<Vec<_>>>()?;
        let mut rims = [BTreeMap::new(), BTreeMap::new()];
        let mut ends = [BTreeMap::new(), BTreeMap::new()];
        for (edge, &labels) in tool.edges().iter().zip(&poly.seams) {
            let ids = edge.v.map(|v| v.index());
            let c = ids.map(|i| poly.flags[i].c);
            let n = ids.map(|i| poly.flags[i].n);
            let mut span = vec![l, h];
            for i in ids {
                span.extend(&cuts[i]);
            }
            span.sort_by(f64::total_cmp);
            span.dedup_by(|a, b| (*a - *b).abs() < 1e-13);
            for ab in span.windows(2) {
                let [a, b] = [ab[0], ab[1]];
                let v = law.twist((a + b) * 0.5);
                let [x, y] = [0, 1].map(|i| dot(n[i], v.velocity(c[i])));
                if x * y >= 0. {
                    continue;
                }
                self.clip(labels.map(|i| Face(i, 0)), Boundary::Seam(c, n), [a, b])?;
                for (end, t) in [l, h].into_iter().enumerate() {
                    if t != a && t != b {
                        continue;
                    }
                    let (p, d) = section(law.twist(t), c, n)?;
                    let x = law.pose(t).point(add(p, scale(unit(d), law.r)));
                    let mut key = labels;
                    key.sort();
                    if ends[end].insert(key, x).is_some() {
                        return None;
                    }
                    for i in labels {
                        rims[end].entry(i).or_insert(vec![]).push((p, d));
                    }
                }
            }
        }
        for (i, t) in [l, h].into_iter().enumerate() {
            let end = if i == 0 { -1 } else { 1 };
            for (&face, pts) in &rims[i] {
                // On a cylinder the signed perpendicular to transverse
                // velocity is affine in station. Each sign intersects the
                // normal sector in one interval (RoundedTrim.rimSector).
                // Four ends give two arcs. Keep the magnitude so that
                // interpolating the normals preserves tangency throughout.
                let mut branches = [Vec::new(), Vec::new()];
                if let Surface::Cylinder(f, _) = poly.surfaces[face] {
                    let v = law.twist(t);
                    let speed = pts.iter().map(|&(p, _)| norm(v.velocity(p))).fold(0., f64::max);
                    for &(p, d) in pts {
                        let u = cross(f.z, v.velocity(p));
                        let h = dot(u, d);
                        if !(h.abs() > 1e-13 * norm(d) * speed) {
                            return None;
                        }
                        branches[usize::from(h > 0.)].push((p, scale(u, h.signum())));
                    }
                } else {
                    branches[0].extend_from_slice(pts);
                }
                for branch in &branches {
                    if branch.is_empty() {
                        continue;
                    }
                    let &[(a, x), (b, y)] = branch.as_slice() else {
                        return None;
                    };
                    self.clip(
                        [Face(face, 0), Face(face, end)],
                        Boundary::Rim([a, b], [x, y], t),
                        [0., 1.],
                    )?;
                }
            }
            let pose = path.pose(t).ok()?;
            self.original(
                tool,
                end,
                t,
                Rigid { r: pose.r, t: pose.p },
                &ends[i],
                Some(&poly.seams),
            )?;
        }
        Some(())
    }
}
pub(in crate::swept::arranged::rounded) fn build(
    tool: &Brep,
    path: &Trajectory,
    roll: Span,
    eps: f64,
) -> Option<Brep> {
    let hull = Hull::read(tool, eps)?;
    let field = Field::new(hull, path, roll, eps)?;
    let mut g = Graph::new(&field, [tool.size(); 3]);
    g.poly_source(tool, path)?;
    finish(g, tool, eps)
}
