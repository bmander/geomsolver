//! Clearance-certified sweep of any convex polyhedral ball offset.
//! Clip every posed source edge once and sew the moving rails by the
//! pair of incident face identities. The same charts work at arbitrary
//! dihedral angles and for corners of any valence.
use super::super::super::polytope::{Polytope, Support};
use super::super::events::coefficients;
use super::*;
use crate::topo::{Coedge, EdgeCurve, EdgeId, Editor, Face, Pcurve, VertexId};
use std::collections::BTreeMap;

struct Strip {
    face: usize,
    neighbors: Pair,
    sheet: Sheet,
}

struct Sweep<'a> {
    path: &'a Trajectory,
    roll: Span,
    solid: Polytope,
    positive: Vec<bool>,
    panels: Vec<Strip>,
}

impl<'a> Sweep<'a> {
    fn regular(tool: &Brep, path: &'a Trajectory, roll: Span, eps: f64) -> Option<Self> {
        let [l, h] = roll;
        if !(l < h) {
            return None;
        }
        let Trajectory::Relative { source, observer } = path else {
            return None;
        };
        let a = source.screw().filter(Screw::is_turn)?;
        let b = observer.screw().filter(Screw::is_turn)?;
        if [a, b].iter().any(|s| (norm(s.axis) - 1.).abs() > 1e-12) {
            return None;
        }
        let solid = Polytope::read(tool, eps)?;
        let twist = Twist::body(path.at((l + h) * 0.5).ok()?);
        let reach = solid
            .flags
            .iter()
            .map(|s| norm(sub(s.c, a.origin)))
            .fold(0., f64::max)
            + solid.radius;
        let offset = norm(sub(a.origin, b.origin));
        let span = h - l;
        let spin = a.ratio.abs() + b.ratio.abs();
        let change = (a.ratio * b.ratio).abs() * (reach + offset) * span / 2.;
        // Bound the inverse acceleration at the middle pose first.
        // Differentiating A^-1 B twice retains the cancellation between
        // the centripetal and mixed terms. Its spatial derivative has
        // norm at most spin². At the fixed centre image p, the third
        // derivative is bounded by the binomial expansion of the turns.
        let mid = (l + h) * 0.5;
        let c = solid.center;
        let p = path.at(mid).ok()?.point(c);
        let wa = scale(a.axis, a.ratio);
        let wb = scale(b.axis, b.ratio);
        let back = a.at(mid).ok()?.inverse();
        let y = b.at(mid).ok()?.vector(sub(p, b.origin));
        let v = cross(wb, y);
        let accel = add(
            cross(wa, cross(wa, sub(c, a.origin))),
            sub(back.vector(cross(wb, v)), scale(cross(wa, back.vector(v)), 2.)),
        );
        let jerk = spin.powi(3) * norm(sub(p, b.origin)) + a.ratio.abs().powi(3) * offset;
        let extent = solid.flags.iter().map(|s| norm(sub(s.c, c))).fold(0., f64::max) + solid.radius;
        let drift = (norm(twist.velocity(c)) + change) * span / 2.;
        let acc = norm(accel) + jerk * span / 2. + spin * spin * (extent + drift);
        // Normal speed is affine on each facet. Require a single strict
        // sign there over the whole roll. For an exposed normal in a
        // corner or edge cone, at least one generating support moves
        // outward in inverse time. Its projection pays the whole Taylor
        // loss, independent of angles between supports (RoundedTrim).
        let mut positive = Vec::with_capacity(solid.flags.len());
        for s in &solid.flags {
            let rate = dot(s.n, twist.velocity(s.c));
            // A support direction need not be parallel to the offset
            // normal. Pay for the rotation of the radius vector as well.
            let speed = rate.abs() - spin * solid.radius - change - acc * span / 2.;
            if !(speed > 0. && speed * speed > solid.radius * acc * (1. + 1e-10)) {
                return None;
            }
            positive.push(rate > 0.);
        }
        let mut panels = vec![];
        let size = tool.size();
        // Each side of a strip interpolates two incident normal flags.
        // On a sharp tool they meet at a vertex, on a ball offset they
        // delimit a source arc between the two supporting planes.
        let mut cuts;
        if solid.radius == 0. {
            let mut signs = positive.into_iter();
            positive = vec![];
            for f in tool.faces() {
                let first = signs.next()?;
                if !(1..f.loops[0].len()).all(|_| signs.next() == Some(first)) {
                    return None;
                }
                positive.push(first);
            }
            cuts = vec![vec![]; tool.edges().len()];
            for (i, (e, &pair)) in tool.edges().iter().zip(&solid.seams).enumerate() {
                if positive[pair[0]] == positive[pair[1]] {
                    continue;
                }
                for v in e.v {
                    let flags = pair.map(|face| {
                        let f = &tool.faces()[face];
                        let Surface::Plane(frame) = f.surface else {
                            unreachable!()
                        };
                        Support {
                            c: tool[v].p,
                            n: if f.reversed { scale(frame.z, -1.) } else { frame.z },
                        }
                    });
                    cuts[i].push((v.index(), flags));
                }
            }
        } else {
            cuts = vec![vec![]; solid.surfaces.len()];
            for (e, &[i, j]) in tool.edges().iter().zip(&solid.seams) {
                let [x, y] = e.v.map(|v| v.index());
                if positive[x] == positive[y] {
                    continue;
                }
                if !matches!(solid.surfaces[i], Surface::Sphere(..)) {
                    return None;
                }
                let flags = [solid.flags[x], solid.flags[y]];
                cuts[i].push((j, flags));
                cuts[j].push((i, flags));
            }
        }
        for (face, ends) in cuts.iter().enumerate() {
            if ends.is_empty() {
                continue;
            }
            let [first, last] = ends.as_slice() else {
                return None;
            };
            let (frame, axis) = if solid.radius == 0. {
                (Frame::WORLD, None)
            } else {
                match solid.surfaces[face] {
                    Surface::Cylinder(f, _) => (f, Some(2)),
                    Surface::Sphere(f, _) => (f, None),
                    _ => return None,
                }
            };
            let velocity = coefficients(frame, [a, b], 0.);
            let flags = [first, last].map(|&(_, ids)| {
                ids.map(|Support { c, n }| {
                    let velocity = velocity(c);
                    let n = frame.dir_local(n);
                    let rate = [0, 1, 2].map(|j| dot(n, velocity.map(|v| v[j])));
                    Flag {
                        c: frame.local(c),
                        n,
                        rate,
                        velocity,
                    }
                })
            });
            let [x, y] = first.1;
            let orientation = dot(cross(frame.z, twist.velocity(x.c)), add(x.n, y.n)).signum();
            let sheet = Sheet {
                screws: [a, b],
                frame,
                radius: solid.radius,
                time: roll,
                flags,
                axis,
                orientation,
                placement: Rigid::identity(),
                size,
            };
            panels.push(Strip {
                face,
                neighbors: [first.0, last.0],
                sheet,
            });
        }
        if panels.is_empty() {
            return None;
        }
        // Preserve the public box panel ordering and parameter directions.
        if let Some(env) = RoundedEnvelope::new(tool, path, roll, eps) {
            let order = env.panels()?;
            if order.len() != panels.len() {
                return None;
            }
            panels.sort_by_key(|p| order.iter().position(|q| q.face == p.face));
            for (p, q) in panels.iter_mut().zip(order) {
                if p.neighbors != q.neighbors {
                    p.neighbors.reverse();
                    p.sheet.flags.reverse();
                }
                if p.face != q.face || p.neighbors != q.neighbors || q.time != roll {
                    return None;
                }
            }
        }
        Some(Self {
            path,
            roll,
            solid,
            positive,
            panels,
        })
    }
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

impl Sweep<'_> {
    // At radius zero no splitting is required. Keep each source facet
    // at the outward end and use its silhouette edges as exact rims.
    fn sharp_cap(&self, tool: &Brep, end: usize, out: &mut Editor) -> Option<End> {
        let m = self.path.at(self.roll[end]).ok()?;
        let mut cap = End::default();
        for (i, f) in tool.faces().iter().enumerate() {
            if self.positive[i] != (end == 1) {
                continue;
            }
            let Surface::Plane(frame) = f.surface else {
                return None;
            };
            let surface = Surface::Plane(Frame::new(m.point(frame.o), m.vector(frame.z), m.vector(frame.x)));
            let mut cycle = vec![];
            for co in &f.loops[0] {
                let e = &tool[co.edge];
                let [a, b] = e.v.map(|v| m.point(tool[v].p));
                let edge = *cap.rims.entry(co.edge.index()).or_insert_with(|| {
                    let vs = e.v.map(|v| {
                        *cap.cuts
                            .entry([v.index(); 2])
                            .or_insert_with(|| out.vertex(m.point(tool[v].p)))
                    });
                    out.edge(EdgeCurve::Curve(Curve::Line { p: a, d: sub(b, a) }), [0., 1.], vs)
                });
                let [a, b] = [a, b].map(|p| surface.inverse(p));
                cycle.push(Coedge {
                    edge,
                    reversed: co.reversed,
                    pcurve: Pcurve::Line { a, b },
                });
            }
            out.face(Face {
                surface,
                reversed: f.reversed,
                loops: vec![cycle],
                name: Default::default(),
            });
        }
        Some(cap)
    }

    fn cap(&self, tool: &Brep, end: usize, out: &mut Editor) -> Option<End> {
        if self.solid.radius == 0. {
            return self.sharp_cap(tool, end, out);
        }
        let mut strips = vec![None; tool.faces().len()];
        for p in &self.panels {
            strips[p.face] = Some(p);
        }
        let t = self.roll[end];
        let pose = self.path.pose(t).ok()?;
        let placement = Rigid { r: pose.r, t: pose.p };
        let mut cap = End::default();
        let mut vertices = BTreeMap::new();
        for id in tool.vertex_ids() {
            let p = tool[id].p;
            if self.positive[id.index()] == (end == 1) {
                vertices.insert(id, out.vertex(placement.point(p)));
            }
        }
        let mut clipped = BTreeMap::new();
        for id in tool.edge_ids() {
            let edge = &tool[id];
            let EdgeCurve::Curve(curve) = &edge.curve else {
                return None;
            };
            let cv = curve.moved(&placement);
            let mut span = edge.t;
            let mut v = edge.v.map(|i| vertices.get(&i).copied());
            if v == [None, None] {
                continue;
            }
            if let Some(k) = v.iter().position(Option::is_none) {
                let [i, j] = self.solid.seams[id.index()];
                let p = strips[i]?;
                let u = usize::from(p.neighbors[1] == j) as f64;
                let x = p.sheet.eval([u, t]).0;
                span[k] = cv.inverse(x);
                if matches!(cv, Curve::Circle(..)) {
                    span[k] +=
                        std::f64::consts::TAU * ((edge.t[0] - span[k]) / std::f64::consts::TAU).round();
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
        for p in &self.panels {
            let [a, b] = p.neighbors.map(|i| cap.cuts.get(&key(i, p.face)).copied());
            let rim = p.sheet.edge(1, t)?;
            cap.rims
                .insert(p.face, out.edge(EdgeCurve::Curve(rim), [0., 1.], [a?, b?]));
        }
        for id in tool.face_ids() {
            let src = &tool[id];
            let [boundary] = src.loops.as_slice() else {
                return None;
            };
            let surface = self.solid.surfaces[id.index()].moved(&placement);
            let mut list = boundary
                .iter()
                .filter_map(|c| clipped.get(&c.edge).map(|&e| (e, c.reversed)))
                .collect::<Vec<_>>();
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
                    Coedge {
                        edge,
                        reversed,
                        pcurve: Pcurve::Inverse { a, b },
                    }
                })
                .collect();
            out.face(Face {
                surface,
                loops: vec![cycle],
                reversed: src.reversed,
                name: Default::default(),
            });
        }
        Some(cap)
    }

    fn assemble(&self, tool: &Brep, eps: f64) -> Option<Brep> {
        let mut out = Editor::new();
        let caps = [self.cap(tool, 0, &mut out)?, self.cap(tool, 1, &mut out)?];
        let mut rails = BTreeMap::new();
        let [l, h] = self.roll;
        for p in &self.panels {
            let s = &p.sheet;
            if !s.enclose(s.domain()).bounded() {
                return None;
            }
            let t = (l + h) * 0.5;
            let (x, du, dv) = s.eval([0.5, t]);
            let m = self.path.at(t).ok()?;
            let mut radial = s.frame.local(m.inverse().point(x));
            if s.axis.is_some() {
                radial[2] = 0.;
            }
            let n = if s.radius == 0. {
                // The two incident normals bracket the true outward
                // normal, so their bisector selects its orientation.
                let [a, b] = s.flags[0].map(|f| f.n);
                let v = unit(cross(du, dv));
                scale(v, dot(m.vector(add(a, b)), v).signum())
            } else {
                m.vector(s.frame.dir(unit(radial)))
            };
            let surface = Surface::Defined(Frame::about(x, n), DefinedSurface::new(s.clone()));
            let mut line = |k: usize| -> Option<EdgeId> {
                let pair = if s.radius == 0. {
                    [p.neighbors[k]; 2]
                } else {
                    key(p.face, p.neighbors[k])
                };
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
                cycle.push(Coedge {
                    edge,
                    reversed,
                    pcurve: Pcurve::Line { a, b },
                })
            }
            let reversed = dot(n, cross(du, dv)) < 0.;
            if reversed {
                cycle = crate::topo::reverse_loop(cycle)
            }
            out.face(Face {
                surface,
                loops: vec![cycle],
                reversed,
                name: Default::default(),
            });
        }
        out.certify_single_shell().ok()?;
        let body = out.finish();
        body.check(eps).ok()?;
        Some(body)
    }
}

pub(in crate::swept::arranged::rounded) fn build(
    tool: &Brep,
    path: &Trajectory,
    roll: Span,
    eps: f64,
) -> Option<Brep> {
    Sweep::regular(tool, path, roll, eps)?.assemble(tool, eps)
}
