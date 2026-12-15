//! Every edge owns one spatial law. Its two uses pull back the
//! corresponding pose separately, even on a self-intersecting sheet.
use super::support::Support;
use super::*;
use crate::enclose::Patch;
use crate::geom::{Box3, CurveDefinition, Defined, DefinedSurface};
use crate::topo::{self, Coedge, Editor, Pcurve};
use crate::util::interval::Iv;
use crate::KernelError;
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
struct Trace {
    law: Law,
    edge: Arc<Boundary>,
    span: Span,
    uv: Option<(Arc<Support>, usize)>,
    placement: Rigid,
    rate: f64,
}
impl Trace {
    fn read(&self, t: f64) -> Option<V> {
        let p = self.edge.at(&self.law, t.clamp(self.span[0], self.span[1]))?;
        let x = if let Some((s, i)) = &self.uv {
            let [a, b] = s.uv(p.x, p.t[*i]);
            [a, b, 0.]
        } else {
            p.x
        };
        Some(self.placement.point(x))
    }
    fn curve(mut self) -> Option<Curve> {
        let [l, h] = self.span;
        let mut last = self.read(l)?;
        for k in 1..=32 {
            let p = self.read(l + (h - l) * (k as f64 / 32.))?;
            self.rate = self.rate.max(32. * norm(sub(p, last)) / (h - l));
            last = p;
        }
        Some(Curve::Defined(Defined::new(self)))
    }
}
impl CurveDefinition for Trace {
    fn kind(&self) -> &'static str {
        "rounded contact boundary"
    }
    fn whose(&self) -> &'static str {
        "rounded sweep"
    }
    fn point(&self, t: f64) -> V {
        self.read(t).unwrap_or([f64::NAN; 3])
    }
    // Derivatives are measured on a single smooth interval. At
    // a continuation knot use a one-sided stencil.
    fn d2(&self, t: f64) -> (V, V, V) {
        let [mut l, mut h] = self.span;
        if let Boundary::Cut(_, g) = self.edge.as_ref() {
            let i = g.partition_point(|(s, _)| *s < t).clamp(1, g.len() - 1);
            l = g[i - 1].0;
            h = g[i].0;
        }
        let dt = ((self.span[1] - self.span[0]) * 3e-5).min((h - l) * 0.25);
        let t = t.clamp(l, h);
        let p = self.point(t);
        let u = t.clamp(l + dt, h - dt);
        let [a, b, c] = [u - dt, u, u + dt].map(|x| self.point(x));
        let acc = scale(add(sub(a, b), sub(c, b)), 1. / (dt * dt));
        (p, add(scale(sub(c, a), 0.5 / dt), scale(acc, t - u)), acc)
    }
    fn domain(&self) -> Option<Span> {
        Some(self.span)
    }
    fn period(&self) -> Option<f64> {
        None
    }
    fn breaks(&self, [a, b]: Span) -> Vec<f64> {
        match self.edge.as_ref() {
            Boundary::Cut(_, g) => g.iter().map(|k| k.0).filter(|&t| a < t && t < b).collect(),
            _ => vec![],
        }
    }
    fn speed(&self) -> f64 {
        2. * self.rate
    }
    fn size(&self) -> f64 {
        self.rate * (self.span[1] - self.span[0])
    }
    fn bounds(&self, span: Span) -> Box3 {
        let [a, b] = span;
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let r = self.speed() * (b - a) / 32.;
        for i in 0..16 {
            let x = self.point(a + (b - a) * (i as f64 + 0.5) / 16.);
            for j in 0..3 {
                lo[j] = lo[j].min(x[j] - r);
                hi[j] = hi[j].max(x[j] + r);
            }
        }
        (lo, hi)
    }
    // Speed is measured on the curve. Never advertise this box as
    // a certified interval enclosure.
    fn enclose(&self, [l, h]: Span) -> Patch<1> {
        let r = self.speed();
        let d = r * (h - l) * 0.5;
        let at = self.point((l + h) * 0.5).map(|x| Iv::new(x - d, x + d));
        Patch {
            at,
            d: [[Iv::new(-r, r); 3]],
            proved: false,
        }
    }
    fn inverse(&self, p: V) -> f64 {
        let [l, h] = self.span;
        let d = |t| norm(sub(self.point(t), p));
        let mut t = (0..=16)
            .map(|i| l + (h - l) * i as f64 / 16.)
            .min_by(|&a, &b| d(a).total_cmp(&d(b)))
            .unwrap();
        for _ in 0..16 {
            let (x, v, _) = self.d2(t);
            let next = (t + dot(sub(p, x), v) / dot(v, v)).clamp(l, h);
            if !next.is_finite() || d(next) >= d(t) {
                break;
            }
            t = next;
        }
        t
    }
    fn moved(&self, m: &Rigid) -> Curve {
        Curve::Defined(Defined::new(Self {
            placement: self.placement.then(m),
            ..self.clone()
        }))
    }
    fn reflected(&self, m: &Rigid) -> Result<Curve, KernelError> {
        Ok(self.moved(m))
    }
}

impl Graph<'_> {
    fn cap(&self, tool: &Brep, k: Face) -> Option<Surface> {
        let back = scale(self.law.f.dir(self.sign(k)), -1.);
        let t = self.law.roll[usize::from(k.1 > 0)];
        let pose = self.env.path.pose(t).ok()?;
        let placement = Rigid { r: pose.r, t: pose.p };
        let s = match tool.faces()[k.0].surface {
            Surface::Cylinder(f, r) => Surface::Cylinder(Frame::new(f.o, f.z, back), r),
            Surface::Sphere(f, r) => Surface::Sphere(Frame::new(f.o, cross(back, self.law.f.x), back), r),
            Surface::Plane(f) => Surface::Plane(f),
            _ => return None,
        };
        Some(s.moved(&placement))
    }
    // A posteriori exposure check, including the interiors of the
    // primitive caps. Chords in UV locate probes only. Never use
    // this polygon to define or evaluate a trimming curve.
    fn interior(&self, polygon: &[Span], surface: &Surface) -> Option<()> {
        let lo = polygon.iter().map(|v| v[1]).fold(f64::INFINITY, f64::min);
        let hi = polygon.iter().map(|v| v[1]).fold(f64::NEG_INFINITY, f64::max);
        let mut count = 0;
        for k in 0..7 {
            let t = lo + (hi - lo) * (k as f64 + 0.5) / 7.;
            let mut cuts = Vec::new();
            for segment in polygon.windows(2) {
                let [[x, a], [y, b]] = [segment[0], segment[1]];
                if (t < a) != (t < b) {
                    cuts.push(x + (t - a) * (y - x) / (b - a))
                }
            }
            cuts.sort_by(f64::total_cmp);
            if cuts.len() % 2 != 0 {
                return None;
            }
            for pair in cuts.chunks_exact(2) {
                for u in [0.25, 0.5, 0.75] {
                    let p = surface.point([pair[0] + (pair[1] - pair[0]) * u, t]);
                    if !(self.env.gap(p)?.abs() <= 2. * self.env.error) {
                        return None;
                    }
                    count += 1;
                }
            }
        }
        (count > 0).then_some(())
    }
    pub(super) fn sew(&self, tool: &Brep, eps: f64) -> Option<Brep> {
        let mut out = Editor::new();
        let law = self.law;
        let vertices: Vec<_> = self.points.iter().map(|&x| out.vertex(x)).collect();
        let mut uses = BTreeMap::new();
        let mut edges = vec![];
        for (id, e) in self.edges.iter().enumerate() {
            let trace = Trace {
                law,
                edge: Arc::new(e.b.clone()),
                span: e.range,
                uv: None,
                placement: Rigid::identity(),
                rate: 0.,
            };
            let curve = if let Boundary::Original(c, _) = &e.b {
                c.clone()
            } else {
                trace.clone().curve()?
            };
            let eid = out.edge(EdgeCurve::Curve(curve), e.range, e.ends.map(|i| vertices[i]));
            edges.push((eid, trace));
            for j in 0..2 {
                let [a, b] = e.range;
                let times = [e.b.at(&law, a)?.t[j], e.b.at(&law, b)?.t[j]];
                uses.entry(e.pair[j])
                    .or_insert(vec![])
                    .push((id, j, [0, 1].map(|m| (e.ends[m], times[m]))));
            }
        }
        for (face, mut list) in uses {
            let (surface, support) = if face.1 == 0 {
                let s = self.support(face)?;
                let (i, j, _) = list[0];
                let e = &self.edges[i];
                let p = e.b.at(&law, (e.range[0] + e.range[1]) * 0.5)?;
                let pose = law.pose(p.t[j]);
                let n = pose.vector(
                    law.f
                        .dir(self.env.core.displacement(law.f.local(pose.inverse().point(p.x)))),
                );
                (
                    Surface::Defined(Frame::about(p.x, n), DefinedSurface::new(s.clone())),
                    Some(Arc::new(s)),
                )
            } else {
                (self.cap(tool, face)?, None)
            };
            while let Some(mut item) = list.pop() {
                let mut cycle = vec![];
                let mut area = 0.;
                let mut polygon = Vec::new();
                let mut orientation: f64 = 0.;
                let start = item.2[0];
                let mut rev = false;
                loop {
                    let (id, j, ends) = item;
                    let (edge, trace) = &edges[id];
                    let e = &self.edges[id];
                    let uv = |p: State| match &support {
                        None => surface.inverse(p.x),
                        Some(s) => s.uv(p.x, p.t[j]),
                    };
                    let mut prev: Option<Span> = None;
                    let begin = polygon.len();
                    for k in 0..=12 {
                        let u = e.range[0] + (e.range[1] - e.range[0]) * (k as f64 / 12.);
                        let p = e.b.at(&law, u.clamp(e.range[0], e.range[1]))?;
                        let [a, b] = uv(p);
                        let (x, du, dv) = surface.d1([a, b]);
                        if !(norm(sub(p.x, x)) < eps) {
                            return None;
                        }
                        if j == 0 && !self.clear(p, e.pair.map(|k| self.feature(k))) {
                            return None;
                        }
                        polygon.push([a, b]);
                        let pose = law.pose(p.t[j]);
                        let n = pose.vector(
                            law.f
                                .dir(self.env.core.displacement(law.f.local(pose.inverse().point(x)))),
                        );
                        let sign = dot(n, cross(du, dv));
                        if sign.abs() > orientation.abs() {
                            orientation = sign
                        }
                        if let Some([c, d]) = prev {
                            area += if rev { a * d - b * c } else { b * c - a * d }
                        }
                        prev = Some([a, b]);
                    }
                    if rev {
                        polygon[begin..].reverse()
                    }
                    let pcurve = if let Some(s) = &support {
                        let mut tr = trace.clone();
                        tr.uv = Some((s.clone(), j));
                        Pcurve::Curve(Arc::new(tr.curve()?))
                    } else {
                        let [a, b] = e.ends.map(|i| surface.inverse(self.points[i]));
                        Pcurve::Inverse { a, b }
                    };
                    cycle.push(Coedge {
                        edge: *edge,
                        reversed: rev,
                        pcurve,
                    });
                    let next = ends[usize::from(!rev)];
                    let matches = |(i, t): (usize, f64)| i == next.0 && (t - next.1).abs() < 1e-8;
                    if matches(start) {
                        break;
                    }
                    let mut found = None;
                    for (i, (_, _, pair)) in list.iter().enumerate() {
                        for (j, &v) in pair.iter().enumerate() {
                            if matches(v) {
                                if found.is_some() {
                                    return None;
                                }
                                found = Some((i, j == 1));
                            }
                        }
                    }
                    let (i, r) = found?;
                    item = list.swap_remove(i);
                    rev = r;
                }
                if !(area.abs() > 0. && orientation.abs() > 0.) {
                    return None;
                }
                self.interior(&polygon, &surface)?;
                if orientation * area < 0. {
                    cycle = topo::reverse_loop(cycle)
                }
                out.face(topo::Face {
                    surface: surface.clone(),
                    loops: vec![cycle],
                    reversed: orientation < 0.,
                    name: Default::default(),
                });
            }
        }
        out.certify_single_shell().ok()?;
        let body = out.finish();
        body.check(eps).ok()?;
        Some(body)
    }
}
