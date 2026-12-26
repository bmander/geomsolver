//! A strip of a face across one of its corners.
//!
//! A face touches its envelope along a line that moves over it. Where that
//! line comes over a corner from outside the face and goes back, it cuts the
//! corner off for a while: the path of the vertex goes from the sheet of the
//! one edge there to the other's and back, and between the two sheets is a
//! strip of the face with a contact on either side of it.
//!
//! The strip can be a fiftieth of a millimetre wide and stand a few nanometres
//! over the sheets beside it, less than that near its ends. No section finds
//! it, and neither contact can be seen from the corner it leaves. But both
//! corners are known from the arcs that do end there, so each contact is
//! solved from the one to the other, and seen in the middle.
//!
//! Where the face is covered along that line there is no strip, and the two
//! edges' sheets cross. Their instants are one at either corner and part
//! between them. The path of the vertex is on both sheets too, so that no
//! station of it leads to the crossing: it is started from what the motion of
//! the vertex says to second order.
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Crossing, Tangent};

/// How long a step between two stations may be, in mm, and how often a strip
/// is halved at the least and at the most.
const STEP: f64 = 0.1;
const HALVED: [usize; 2] = [3, 8];
/// How far in from an end of an edge a contact is looked for, of its half.
const INWARD: [f64; 4] = [0., 1e-4, 1e-3, 1e-2];
/// How wide a strip is taken to be where it is looked at, in mm.
const WIDTHS: [f64; 5] = [f64::INFINITY, 1e-3, 1e-4, 1e-5, 1e-6];

/// The stations of a crossing between two corners.
const STATIONS: usize = 16;

/// A corner whose arcs go from the one edge of the face to the other, and that
/// is short of the two contacts between them.
struct Cut {
    fan: Vec<EndUse>,
    face: usize,
    /// Each edge with its parameter at the vertex, the lesser first.
    edges: [(usize, f64); 2],
    joint: Junction,
}

impl Cut {
    /// The contact with the edge `i` at this corner.
    fn contact(&self, i: usize) -> [Hit; 2] {
        let s = &self.joint.sectors;
        let n = self.fan.len();
        let edge = if s[n].generator == Edge(i) { s[n] } else { s[0] };
        [edge, s[n + 1]]
    }

    fn time(&self) -> f64 {
        self.joint.sectors[0].args[2]
    }

    /// Whether the two are the one vertex over the one face.
    fn matches(&self, other: &Cut) -> bool {
        let same = |a: (usize, f64), b: (usize, f64)| a.0 == b.0 && (a.1 - b.1).abs() < 1e-6;
        self.face == other.face && (0..2).all(|k| same(self.edges[k], other.edges[k]))
    }
}

impl Envelope<'_> {
    pub(super) fn corner_strips(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let mut cuts = self.loose_fans(paths, &net, reach, |fan| self.cuts(paths, fan, reach));
        cuts.sort_by(|p, q| p.time().total_cmp(&q.time()));
        for i in 0..cuts.len() {
            let p = &cuts[i];
            // The next at the same vertex, where the line goes back over it.
            let Some(q) = cuts[i + 1..].iter().find(|q| q.matches(p)) else { continue };
            if !p.fan.iter().chain(&q.fan).all(|&u| net.is_open(u)) {
                continue;
            }
            let side = |k: usize| {
                let e = p.edges[k].0;
                self.strip_side(p.contact(e), q.contact(e))
            };
            let n = paths.len();
            // Which of the two edges the fan of a corner ends at.
            let first = |x: &Cut| usize::from(x.joint.sectors[x.fan.len()].generator != Edge(x.edges[0].0));
            if let (Some(a), Some(b)) = (side(0), side(1)) {
                let corner = |x: &Cut, end: usize| {
                    let mut fan = x.fan.clone();
                    // In by the one contact to the face, and out by the other.
                    let uses = [(first(x), 0), (1 - first(x), 1)];
                    fan.extend(uses.map(|(k, side)| EndUse::at(2 * (n + k) + end, side)));
                    (x.joint.clone(), fan)
                };
                let corners = [corner(p, 0), corner(q, 1)];
                net.graft(paths, corners, [a, b], []);
            } else if let Some(arc) = self.strip_crossing(p, q) {
                let corner = |x: &Cut, end: usize| {
                    let (mut joint, mut fan) = (x.joint.clone(), x.fan.clone());
                    joint.sectors.truncate(fan.len() + 1);
                    fan.push(EndUse::at(2 * n + end, first(x)));
                    (joint, fan)
                };
                let corners = [corner(p, 0), corner(q, 1)];
                net.graft(paths, corners, [arc], []);
            }
        }
        net
    }

    /// The faces the two edges `fan` ends between have in common, each that
    /// completes a corner with it.
    fn cuts(&self, paths: &[Vec<Seam>], fan: &[EndUse], reach: f64) -> Vec<Cut> {
        let mut seams = fan.iter().map(|&u| end_seam(paths, u)).collect::<Vec<_>>();
        let n = seams.len();
        let (a, b) = (seams[0], seams[n - 1]);
        let [l, h] = [b.sides[1], a.sides[0]];
        let [Edge(i), Edge(k)] = [l, h].map(|h| h.generator) else { return vec![] };
        let point = scale(add(a.point, b.point), 0.5);
        let t = mean(l.args[2], h.args[2]);
        let Some(m) = self.pose(t).filter(|_| i != k) else { return vec![] };
        let faces = |i: usize| self.tool.edge_uses(self.edges[i]).iter().map(|c| c.face.index());
        let mut found = vec![];
        for face in faces(i).filter(|&j| faces(k).any(|f| f == j)) {
            let f = &self.tool.faces()[face];
            let [u, v] = f.surface.inverse(m.inverse().point(point));
            let Some(normal) = f.surface.normal([u, v]).and_then(normalised) else { continue };
            let normal = m.vector(scale(normal, if f.reversed { -1. } else { 1. }));
            let hit = Hit { generator: Face(face), args: [u, v, t], point, normal, distance: 0. };
            let contact = |sides| Seam { kind: Tangent, sides, point, tangent: [0.; 3] };
            seams.truncate(n);
            seams.extend([contact([l, hit]), contact([hit, h])]);
            let Some(joint) = self.junction(&seams, reach) else { continue };
            let mut edges = [(i, joint.sectors[n].args[0]), (k, joint.sectors[0].args[0])];
            edges.sort_by_key(|e| e.0);
            found.push(Cut { fan: fan.to_vec(), face, edges, joint });
        }
        found
    }

    /// The contact of a face with one of its edges, from where it leaves a
    /// corner to where it comes back to it.
    fn strip_side(&self, from: [Hit; 2], to: [Hit; 2]) -> Option<Vec<Seam>> {
        let [Edge(i), Face(j)] = from.map(|h| h.generator) else { return None };
        let end = |sides: [Hit; 2]| Seam { kind: Tangent, point: sides[0].point, sides, tangent: [0.; 3] };
        let mut path = vec![end(from), end(to)];
        let length = norm(sub(path[1].point, path[0].point));
        if length < 16. * self.source_threshold() {
            return None;
        }
        let ends = self.tool.edge(self.edges[i]).t;
        let middle = 0.5 * (ends[0] + ends[1]);
        let [least, most] = HALVED;
        let halved = (length / STEP).log2().ceil().max(least as f64) as usize;
        for _ in 0..halved.min(most) {
            let mut next = vec![path[0]];
            for w in path.windows(2) {
                let step = sub(w[1].point, w[0].point);
                let p = scale(add(w[0].point, w[1].point), 0.5);
                let [a, b] = [0, 1].map(|k| w[k].sides[0].args);
                let (u, t, axis) = (0.5 * (a[0] + b[0]), mean(a[2], b[2]), normalised(step)?);
                // From the end of the edge a step may go off it.
                let mut s = INWARD.into_iter().find_map(|f| {
                    let u = u + f * (middle - u);
                    self.section_contact(i, [u, t], j, None, Some(p), Some(axis)).ok()?
                })?;
                if dot(s.tangent, step) < 0. {
                    s.tangent = scale(s.tangent, -1.);
                }
                let on = dot(s.tangent, step) > 0.8 * norm(step);
                if !on || norm(sub(s.point, p)) > 0.25 * norm(step) {
                    return None;
                }
                next.extend([s, w[1]]);
            }
            path = next;
        }
        let n = path.len();
        let seen = |w: &f64| matches!(self.visible_join_in(path[n / 2], *w), Ok(Some(_)));
        WIDTHS.iter().find(|w| seen(w))?;
        path[0].tangent = path[1].tangent;
        path[n - 1].tangent = path[n - 2].tangent;
        Some(path)
    }
    /// The crossing of the two edges' sheets between two corners.
    fn strip_crossing(&self, p: &Cut, q: &Cut) -> Option<Vec<Seam>> {
        let [(i, at), (k, over)] = p.edges;
        let held = [i, k].map(|i| self.tool.edge(self.edges[i]));
        let [EdgeCurve::Curve(first), EdgeCurve::Curve(second)] = held.map(|e| &e.curve) else { return None };
        let f = &self.tool.faces()[p.face];
        let (vertex, a) = first.d1(at);
        let b = second.d1(over).1;
        let n = normalised(f.surface.normal(f.surface.inverse(vertex))?)?;
        let wide = dot(cross(a, b), n);
        let corner = |x: &Cut| {
            let sides = p.edges.map(|e| x.contact(e.0)[0]);
            Seam { kind: Crossing, sides, point: x.joint.point, tangent: [0.; 3] }
        };
        let [from, to] = [p.time(), q.time()];
        let h = 1e-4 * (self.span[1] - self.span[0]);
        let mut arc = vec![corner(p)];
        for c in 1..STATIONS {
            let t = from + lag(to, from) * c as f64 / STATIONS as f64;
            let m = self.pose(t)?;
            let back = |t: f64| Some(m.inverse().point(self.pose(t)?.point(vertex)));
            let body = Twist::body(m);
            let v = body.velocity(vertex);
            // How the vertex, and a point along the second edge, rise off the
            // plane of the face.
            let turn = dot(n, sub(body.velocity(add(vertex, b)), v));
            let bend = dot(n, sub(add(back(t + h)?, back(t - h)?), scale(vertex, 2.))) / (h * h);
            // The first edge now is where the second is `r` later, `u` and
            // `w` along them.
            let [by_u, by_w] = [b, a].map(|d| dot(cross(v, d), n) / wide);
            let r = -dot(n, v) / (turn * by_w + 0.5 * bend);
            let mut x = [at + by_u * r, over + by_w * r, t + r];
            for _ in 0..16 {
                let other = self.pose(x[2])?;
                let ((y, dy), (z, dz)) = (first.d1(x[0]), second.d1(x[1]));
                let off = sub(m.point(y), other.point(z));
                let by = [m.vector(dy), scale(other.vector(dz), -1.), scale(other.velocity(z), -1.)];
                let det = dot(by[0], cross(by[1], by[2]));
                let step = [
                    dot(off, cross(by[1], by[2])) / det,
                    dot(by[0], cross(off, by[2])) / det,
                    dot(by[0], cross(by[1], off)) / det,
                ];
                if !step.iter().all(|s| s.is_finite()) {
                    return None;
                }
                x = sub(x, step);
                if norm(step) < 1e-12 {
                    break;
                }
            }
            let other = self.pose(x[2])?;
            let (y, z) = (first.d1(x[0]).0, second.d1(x[1]).0);
            let off = norm(sub(m.point(y), other.point(z)));
            // Not the vertex itself, which is on both.
            let apart = (x[0] - at).abs() > 1e-9 && (x[1] - over).abs() > 1e-9;
            let on = held.iter().zip(x).all(|(e, u)| (e.t[0]..=e.t[1]).contains(&u));
            if !(apart && on && off < self.tol) {
                return None;
            }
            let sides = [self.rim_witness(i, x[0], t, m, y)?, self.rim_witness(k, x[1], x[2], other, z)?];
            arc.push(Seam { kind: Crossing, point: m.point(y), sides, tangent: [0.; 3] });
        }
        arc.push(corner(q));
        let middle = &arc[STATIONS / 2];
        let hidden = crate::swept::member::Depth::default().cover(
            self.located(),
            self.path,
            self.span,
            middle.point,
            8. * self.source_threshold(),
            middle.sides[0].args[2],
        );
        if !matches!(hidden, Ok(None)) {
            return None;
        }
        order::direct(&mut arc)?;
        Some(arc)
    }
}
