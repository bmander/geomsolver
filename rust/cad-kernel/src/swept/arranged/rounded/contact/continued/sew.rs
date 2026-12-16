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
        Patch { at, d: [[Iv::new(-r, r); 3]], proved: false }
    }
    fn inverse(&self, p: V) -> f64 {
        let [l, h] = self.span;
        let d = |t| norm(sub(self.point(t), p));
        let mut t =
            (0..=16).map(|i| l + (h - l) * i as f64 / 16.).min_by(|&a, &b| d(a).total_cmp(&d(b))).unwrap();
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
        Curve::Defined(Defined::new(Self { placement: self.placement.then(m), ..self.clone() }))
    }
    fn reflected(&self, m: &Rigid) -> Result<Curve, KernelError> {
        Ok(self.moved(m))
    }
}

#[derive(Clone, Copy)]
struct Probe {
    uv: Span,
    edge: usize,
    side: usize,
    parameter: f64,
}

struct Cycle {
    edges: Vec<Coedge>,
    polygon: Vec<Probe>,
    area: f64,
    reversed: bool,
}

impl Cycle {
    // Distinct loops on a regular chart are either disjoint or nested.
    // Test points on the loop itself, since its centroid may lie in
    // a hole or outside a concave trim.
    fn contains(&self, other: &Self) -> bool {
        other.polygon.iter().all(|p| {
            let [x, y] = p.uv;
            self.polygon.windows(2).fold(false, |inside, edge| {
                let [a, b] = edge[0].uv;
                let [c, d] = edge[1].uv;
                inside ^ ((b > y) != (d > y) && x < a + (c - a) * (y - b) / (d - b))
            })
        })
    }
}

impl<C: Geometry> Graph<'_, C> {
    fn cap(&self, tool: &Brep, k: Face) -> Option<Surface> {
        let pose = self.law.pose(self.law.roll[usize::from(k.1 > 0)]);
        let placement =
            Rigid { r: [0, 1, 2].map(|i| AXES.map(|e| pose.vector(e)[i])), t: pose.point([0.; 3]) };
        let s = self.field.core.cap(tool, k)?;
        Some(s.moved(&placement))
    }
    // A posteriori exposure check, including the interiors of the
    // primitive caps. Chords in UV locate probes only. Never use
    // this polygon to define or evaluate a trimming curve.
    fn interior(&self, polygons: &[&[Probe]], surface: &Surface, support: Option<&Support>) -> Option<()> {
        // Scan each loop's height range so even a small hole is
        // probed on both sides. Pair crossings across all loops.
        let heights = polygons.iter().flat_map(|polygon| {
            let lo = polygon.iter().map(|v| v.uv[1]).fold(f64::INFINITY, f64::min);
            let hi = polygon.iter().map(|v| v.uv[1]).fold(f64::NEG_INFINITY, f64::max);
            (0..7).map(move |k| lo + (hi - lo) * (k as f64 + 0.5) / 7.)
        });
        let mut count = 0;
        for t in heights {
            let mut cuts = Vec::new();
            for segment in polygons.iter().flat_map(|p| p.windows(2)) {
                let [[x, a], [y, b]] = [segment[0].uv, segment[1].uv];
                if (t < a) != (t < b) {
                    cuts.push((x + (t - a) * (y - x) / (b - a), [segment[0], segment[1]]))
                }
            }
            cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
            if cuts.len() % 2 != 0 {
                return None;
            }
            // A chord can put a probe across a sharply turning trim.
            // In that case locate both crossings on the original
            // curves. A failed probe still inside the interval vetoes
            // the face, as does a failure on the corrected interval.
            let crossing = |[a, b]: [Probe; 2]| {
                if a.edge != b.edge || a.side != b.side {
                    return None;
                }
                let (mut l, mut h) = (a.parameter, b.parameter);
                let edge = &self.edges[a.edge];
                for _ in 0..42 {
                    let u = 0.5 * (l + h);
                    let p = edge.b.at(&self.law, u)?;
                    let [x, y] = match support {
                        Some(s) => s.uv(p.x, p.t[a.side]),
                        None => surface.inverse(p.x),
                    };
                    if (y - t).abs() < 1e-12 * (1. + t.abs()) {
                        return Some(x);
                    }
                    if (y > t) == (a.uv[1] > t) {
                        l = u;
                    } else {
                        h = u;
                    }
                }
                None
            };
            let exposed = |x| Some(self.gap(surface.point([x, t]))?.abs() <= 2. * self.field.error);
            for pair in cuts.chunks_exact(2) {
                let [(l, i), (h, j)] = [pair[0], pair[1]];
                let mut refined = None;
                for u in [0.25, 0.5, 0.75] {
                    let x = l + (h - l) * u;
                    if !exposed(x)? {
                        let [a, b] = match refined {
                            Some(ab) => ab,
                            None => [crossing(i)?, crossing(j)?],
                        };
                        if !(a < b) || (a..=b).contains(&x) {
                            return None;
                        }
                        refined = Some([a, b]);
                    }
                }
                if let Some([a, b]) = refined {
                    for u in [0.25, 0.5, 0.75] {
                        if !exposed(a + (b - a) * u)? {
                            return None;
                        }
                    }
                }
                count += 1;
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
            let curve =
                if let Boundary::Original(c, _) = &e.b { c.clone() } else { trace.clone().curve()? };
            let eid = out.edge(EdgeCurve::Curve(curve), e.range, e.ends.map(|i| vertices[i]));
            edges.push((eid, trace));
            for j in 0..2 {
                let [a, b] = e.range;
                let times = [e.b.at(&law, a)?.t[j], e.b.at(&law, b)?.t[j]];
                // At a tube saddle, two sectors on each face have the
                // same vertex and time. Pair arms by the sign along
                // this face's spine (RoundedTrim.tubeSectors).
                let mut sector = 0;
                if let Some(axes) = self.saddles.get(&e.ends[1]) {
                    let Boundary::Cut(_, guide) = &e.b else {
                        return None;
                    };
                    let v = sub(guide[guide.len() - 2].1.x, self.points[e.ends[1]]);
                    let d = dot(axes[j], v);
                    if !(d.abs() > 1e-12) {
                        return None;
                    }
                    sector = if d > 0. { 1 } else { -1 };
                }
                uses.entry(e.pair[j]).or_insert(vec![]).push((
                    id,
                    j,
                    [(e.ends[0], times[0], 0), (e.ends[1], times[1], sector)],
                ));
            }
        }
        for (face, mut list) in uses {
            let (surface, support) = if face.1 == 0 {
                let boundary = list.iter().flat_map(|&(id, j, _)| {
                    let e = &self.edges[id];
                    (0..=12).map(move |k| {
                        let t = e.range[0] + (e.range[1] - e.range[0]) * (k as f64 / 12.);
                        let p = e.b.at(&law, t.clamp(e.range[0], e.range[1]))?;
                        Some((p.x, p.t[j]))
                    })
                });
                let s = self.field.core.support(law, face, boundary)?;
                let (i, j, _) = list[0];
                let e = &self.edges[i];
                let p = e.b.at(&law, (e.range[0] + e.range[1]) * 0.5)?;
                let pose = law.pose(p.t[j]);
                let n =
                    pose.vector(law.f.dir(self.field.core.project(law.f.local(pose.inverse().point(p.x))).0));
                (Surface::Defined(Frame::about(p.x, n), DefinedSurface::new(s.clone())), Some(Arc::new(s)))
            } else {
                (self.cap(tool, face)?, None)
            };
            let mut cycles = Vec::new();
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
                        polygon.push(Probe {
                            uv: [a, b],
                            edge: id,
                            side: j,
                            parameter: u.clamp(e.range[0], e.range[1]),
                        });
                        let pose = law.pose(p.t[j]);
                        let n = pose.vector(
                            law.f.dir(self.field.core.project(law.f.local(pose.inverse().point(x))).0),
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
                    cycle.push(Coedge { edge: *edge, reversed: rev, pcurve });
                    let next = ends[usize::from(!rev)];
                    let matches = |(i, t, side): (usize, f64, i32)| {
                        i == next.0 && side == next.2 && (t - next.1).abs() < 1e-8
                    };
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

                if orientation * area < 0. {
                    cycle = topo::reverse_loop(cycle)
                }
                cycles.push(Cycle { edges: cycle, polygon, area: area.abs(), reversed: orientation < 0. });
            }
            // The smallest enclosing cycle is the immediate parent.
            // Even depths bound separate faces. Attach only direct
            // children as holes, reversing their coedge traversal.
            cycles.sort_by(|a, b| b.area.total_cmp(&a.area));
            let mut depth = Vec::new();
            let mut parents = Vec::new();
            for (i, cycle) in cycles.iter().enumerate() {
                let parent = (0..i).rev().find(|&j| cycles[j].contains(cycle));
                depth.push(parent.map_or(0_usize, |j| depth[j] + 1));
                parents.push(parent);
            }
            for i in 0..cycles.len() {
                if depth[i] % 2 != 0 {
                    continue;
                }
                let mut loops = vec![std::mem::take(&mut cycles[i].edges)];
                let mut region = vec![i];
                for j in i + 1..cycles.len() {
                    if parents[j] == Some(i) {
                        if cycles[j].reversed != cycles[i].reversed {
                            return None;
                        }
                        loops.push(topo::reverse_loop(std::mem::take(&mut cycles[j].edges)));
                        region.push(j);
                    }
                }
                let polygons = region.iter().map(|&j| cycles[j].polygon.as_slice()).collect::<Vec<_>>();
                self.interior(&polygons, &surface, support.as_deref())?;
                out.face(topo::Face {
                    surface: surface.clone(),
                    loops,
                    reversed: cycles[i].reversed,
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
