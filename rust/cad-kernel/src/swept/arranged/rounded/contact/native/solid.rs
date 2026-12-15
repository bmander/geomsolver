//! Direct construction when all three velocity components keep a
//! strict sign, with enough clearance to preclude secondary contacts.
//! Clip each posed source edge once. The source edge index identifies
//! a seam vertex, the two adjacent faces identify its moving rail.
use super::*;
use crate::topo::{Coedge, EdgeCurve, EdgeId, Editor, Face, Pcurve, VertexId};
use std::collections::BTreeMap;

fn regular(core: &Core, path: &Trajectory, [l, h]: Span) -> Option<()> {
    let Trajectory::Relative { source, observer } = path else { return None };
    let a = source.screw().filter(Screw::is_turn)?;
    let b = observer.screw().filter(Screw::is_turn)?;
    let f = core.frame;
    let twist = Twist::body(path.at((l + h) * 0.5).ok()?);
    let center = f.dir_local(twist.velocity(f.o));
    let mut min = f64::INFINITY;
    let mut reach = 0_f64;
    for k in 0..8 {
        let p = f.at([0, 1, 2].map(|i| (core.half[i] + core.radius) * if k & (1 << i) == 0 { -1. } else { 1. }));
        let v = f.dir_local(twist.velocity(p));
        reach = reach.max(norm(sub(p, a.origin)));
        for i in 0..3 {
            min = min.min(v[i] * center[i].signum())
        }
    }
    let offset = norm(sub(a.origin, b.origin));
    let span = h - l;
    let spin = a.ratio.abs() + b.ratio.abs();
    // Only R_a^-1 varies in the body twist. Both relative rates
    // contribute to the acceleration of a fixed spatial point.
    let change = (a.ratio * b.ratio).abs() * (reach + offset) * span / 2.;
    let acc = spin * spin * (reach + offset) + a.ratio.powi(2) * offset;
    // At a tangent or outward cap one active coordinate moves
    // outward in inverse time toward the competing pose. Its squared
    // displacement pays the entire adverse Taylor term (RoundedTrim.clear).
    let speed = min - change - acc * span / 2.;
    (speed > 0. && speed * speed > core.radius * acc * (1. + 1e-10)).then_some(())
}

type Pair = [usize; 2];
fn key(a: usize, b: usize) -> Pair {
    [a.min(b), a.max(b)]
}
#[derive(Default)]
struct End {
    cuts: BTreeMap<Pair, VertexId>,
    rims: BTreeMap<usize, EdgeId>,
}

impl RoundedEnvelope {
    fn cap(&self, tool: &Brep, panels: &[RoundedPanel], end: usize, out: &mut Editor) -> Option<End> {
        let t = self.roll[end];
        let pose = self.path.pose(t).ok()?;
        let placement = Rigid { r: pose.r, t: pose.p };
        let twist = Twist::body(self.path.at(t).ok()?);
        let core = &self.core;
        let f = core.frame;
        let mut cap = End::default();
        let mut vertices = BTreeMap::new();
        for id in tool.vertex_ids() {
            let p = tool[id].p;
            let w = core.displacement(f.local(p));
            let rate = dot(f.dir(w), twist.velocity(p));
            if rate == 0. {
                return None;
            }
            if (rate > 0.) == (end == 1) {
                vertices.insert(id, out.vertex(placement.point(p)));
            }
        }
        let mut clipped = BTreeMap::new();
        for id in tool.edge_ids() {
            let edge = &tool[id];
            let EdgeCurve::Curve(curve) = &edge.curve else { return None };
            let cv = curve.moved(&placement);
            let mut span = edge.t;
            let mut v = edge.v.map(|i| vertices.get(&i).copied());
            if v == [None, None] {
                continue;
            }
            if let Some(k) = v.iter().position(Option::is_none) {
                let mut incident = tool.face_ids().filter(|&i| tool[i].loops.iter().flatten().any(|c| c.edge == id));
                let (i, j) = (incident.next()?.index(), incident.next()?.index());
                let p = panels.iter().find(|p| p.face == i && p.neighbors.contains(&j))?;
                let u = usize::from(p.neighbors[1] == j) as f64;
                let x = self.panel_section(p, t)?.at([u, 0.])?.point;
                span[k] = cv.inverse(x);
                if matches!(cv, Curve::Circle(..)) {
                    span[k] += std::f64::consts::TAU * ((edge.t[0] - span[k]) / std::f64::consts::TAU).round();
                }
                if !(edge.t[0] < span[k] && span[k] < edge.t[1]) {
                    return None;
                }
                let vertex = out.vertex(x);
                if cap.cuts.insert(key(i, j), vertex).is_some() {
                    return None;
                }
                v[k] = Some(vertex);
            }
            clipped.insert(id, out.edge(EdgeCurve::Curve(cv), span, [v[0]?, v[1]?]));
        }
        for p in panels {
            let [a, b] = p.neighbors.map(|i| cap.cuts.get(&key(i, p.face)).copied());
            let rim = self.sheet(p)?.edge(1, t)?;
            cap.rims.insert(p.face, out.edge(EdgeCurve::Curve(rim), [0., 1.], [a?, b?]));
        }
        for id in tool.face_ids() {
            let src = &tool[id];
            let [boundary] = src.loops.as_slice() else { return None };
            // Put the longitude cut behind this octant, and both
            // poles outside the complete source sphere patch.
            let sign = signs(core.faces.iter().position(|&i| i == id.index())?);
            let back = scale(f.dir(sign), -1.);
            let surface = match src.surface {
                Surface::Cylinder(frame, r) => Surface::Cylinder(Frame::new(frame.o, frame.z, back), r),
                Surface::Sphere(frame, r) => Surface::Sphere(Frame::new(frame.o, cross(back, f.x), back), r),
                Surface::Plane(frame) => Surface::Plane(frame),
                _ => return None,
            }
            .moved(&placement);
            let mut list =
                boundary.iter().filter_map(|c| clipped.get(&c.edge).map(|&e| (e, c.reversed))).collect::<Vec<_>>();
            if list.is_empty() {
                continue;
            }
            if let Some(&rim) = cap.rims.get(&id.index()) {
                let mut gap = None;
                for k in 0..list.len() {
                    let (a, r) = list[k];
                    let (b, s) = list[(k + 1) % list.len()];
                    let v = out[a].v[usize::from(!r)];
                    if v != out[b].v[usize::from(s)] {
                        if gap.is_some() {
                            return None;
                        }
                        gap = Some((k + 1, v));
                    }
                }
                let (i, v) = gap?;
                list.insert(i, (rim, out[rim].v[1] == v));
            }
            let cycle = list
                .into_iter()
                .map(|(edge, reversed)| {
                    let [a, b] = out[edge].v.map(|i| surface.inverse(out[i].p));
                    Coedge { edge, reversed, pcurve: Pcurve::Inverse { a, b } }
                })
                .collect();
            out.face(Face { surface, loops: vec![cycle], reversed: src.reversed, name: Default::default() });
        }
        Some(cap)
    }

    fn assemble(&self, tool: &Brep, eps: f64) -> Option<Brep> {
        let panels = self.panels()?;
        if panels.is_empty() || panels.iter().any(|p| p.time != self.roll) {
            return None;
        }
        let mut out = Editor::new();
        let caps = [self.cap(tool, &panels, 0, &mut out)?, self.cap(tool, &panels, 1, &mut out)?];
        let mut rails = BTreeMap::new();
        let [l, h] = self.roll;
        for p in &panels {
            let s = self.sheet(p)?;
            let surface = self.native(p)?;
            let mut line = |k: usize| -> Option<EdgeId> {
                let pair = key(p.face, p.neighbors[k]);
                if let Some(&edge) = rails.get(&pair) {
                    return Some(edge);
                }
                let edge = out.edge(
                    EdgeCurve::Curve(s.edge(0, k as f64)?),
                    [l, h],
                    [*caps[0].cuts.get(&pair)?, *caps[1].cuts.get(&pair)?],
                );
                rails.insert(pair, edge);
                Some(edge)
            };
            let mut cycle = vec![];
            for (edge, a, b, reversed) in [
                (caps[0].rims[&p.face], [0., l], [1., l], false),
                (line(1)?, [1., l], [1., h], false),
                (caps[1].rims[&p.face], [0., h], [1., h], true),
                (line(0)?, [0., l], [0., h], true),
            ] {
                cycle.push(Coedge { edge, reversed, pcurve: Pcurve::Line { a, b } })
            }
            let t = (l + h) * 0.5;
            let (_, du, dv) = surface.d1([0.5, t]);
            let n = self.panel_section(p, t)?.at([0.5, 0.])?.normal;
            let reversed = dot(n, cross(du, dv)) < 0.;
            if reversed {
                cycle = crate::topo::reverse_loop(cycle)
            }
            out.face(Face { surface, loops: vec![cycle], reversed, name: Default::default() });
        }
        out.certify_single_shell().ok()?;
        let body = out.finish();
        body.check(eps).ok()?;
        Some(body)
    }
}

pub(in crate::swept::arranged::rounded) fn build(
    core: Core,
    tool: &Brep,
    path: &Trajectory,
    roll: Span,
    eps: f64,
) -> Option<Brep> {
    regular(&core, path, roll)?;
    let envelope = RoundedEnvelope { core, path: path.clone(), roll, error: eps, field: Default::default() };
    envelope.assemble(tool, eps)
}
