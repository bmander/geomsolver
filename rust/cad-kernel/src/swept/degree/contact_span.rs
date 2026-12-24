//! Missing tangent trims between vertex fans or ending at an independent cut.
//! Search by material coedge, independently of the chord length.
//! See lean/ContactSpan.lean and lean/VertexSpan.lean.
use super::*;
use std::collections::{BTreeMap, BTreeSet};
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Smooth, Tangent};

struct Corner {
    joint: Junction,
    fan: Vec<EndUse>,
}

struct Span {
    partial: bool,
    ends: [Corner; 2],
    arc: Vec<Seam>,
    extensions: Vec<(EndUse, Vec<Seam>)>,
}

// The oriented opposite speed selects which normal of the swept
// wall faces out. This excludes both a concave return and rank loss.
fn outward_wall(speed: f64, projection: f64) -> bool {
    speed * projection > 0. && projection.abs() > 0.999999
}

fn exits_cut(projection: f64, gt: f64, du: f64) -> bool {
    projection * gt * du > 0. && projection.abs() > 1e-6
}

impl Envelope<'_> {
    // A material contact can run out on a different visit of a
    // third sheet. The two independent crossings must meet the same
    // point on that sheet. The wall and face are tied to one time.
    fn span_cut(
        &self,
        paths: &[Vec<Seam>],
        fan: [EndUse; 2],
        vertex: Seam,
        reach: f64,
    ) -> Option<(Seam, Corner)> {
        let [a, b] = fan.map(|u| end_seam(paths, u));
        let [Edge(i), Face(j)] = vertex.sides.map(|h| h.generator) else {
            return None;
        };
        if norm(sub(a.point, b.point)) > 2. * reach {
            return None;
        }
        let close = Seam {
            kind: Tangent,
            sides: [b.sides[1], a.sides[0]],
            ..a
        };
        let joint = self.junction(&[a, b, close], reach)?;
        let [wall, other, face] = joint.sectors[..] else {
            return None;
        };
        let [u, _, t] = wall.args;
        let e = self.tool.edge(self.edges[i]);
        let u0 = vertex.sides[0].args[0];
        if u <= e.t[0]
            || u >= e.t[1]
            || u == u0
            || (other.args[2] - t).abs() <= 1e-10 * (self.span[1] - self.span[0])
        {
            return None;
        }
        let q = self.coedge_contact(i, u, t, j, None, None).ok()??;
        let tol = crate::geom::tolerance(self.size);
        if joint.gap > tol
            || norm(sub(q.point, joint.point)) > tol
            || norm(sub(q.sides[1].point, face.point)) > tol
            || dot(q.sides[1].normal, wall.normal) < 0.999999
        {
            return None;
        }
        // The tangent returned by coedge_contact is parallel to
        // X_u g_t - X_t g_u. Orient it back toward the vertex and
        // require transverse departure into the cutter's exterior.
        let h = q.sides[1];
        let (_, _, _, _, grad) = self.contact(j, h.args, self.pose(h.args[2])?)?;
        if !exits_cut(dot(q.tangent, other.normal), grad[2], u0 - u) {
            return None;
        }
        Some((
            q,
            Corner {
                joint,
                fan: fan.to_vec(),
            },
        ))
    }

    // Both restrictions describe the same material curve. When
    // motion is almost parallel to it, differentiating an approximate
    // 3D spline can give a badly conditioned wall normal. Recover the
    // tangent from the transverse source normals instead.
    fn span_normals(&self, i: usize, u: f64) -> Option<[V; 2]> {
        let id = self.edges[i];
        let edge = self.tool.edge(id);
        let p = edge.point(u, self.tool.vertices());
        let mut out = [[0.; 3]; 2];
        for side in self.tool.edge_uses(id) {
            let f = self.tool.face(side.face);
            let co = &f.loops[side.lp][side.at];
            let uv = co.pcurve.at(u, edge, &f.surface, self.tool.vertices());
            if norm(sub(f.surface.point(uv), p)) > crate::geom::tolerance(self.size) {
                return None;
            }
            out[usize::from(co.reversed)] =
                scale(f.surface.normal(uv)?, if f.reversed { -1. } else { 1. });
        }
        Some(out)
    }

    // The normal of a tangent wall need not point inward on the
    // other incident face. Find an interior witness at the actual
    // generating pose and check exterior clearance over all times.
    pub(super) fn span_clear(&self, q: Seam) -> Option<bool> {
        let mut inward = [0.; 3];
        for h in q.sides {
            if let Edge(i) = h.generator {
                let [a, b] = self.span_normals(i, h.args[0])?;
                inward = sub(inward, add(a, b));
            }
            if let Face(_) = h.generator {
                if self.contact_theta(h)? <= 0. {
                    return None;
                }
            }
        }
        let t = q.sides[0].args[2];
        let m = self.pose(t)?;
        let e = self.source_threshold();
        let source = self
            .theta_source
            .get_or_init(|| crate::query::Located::new(self.tool, e * 0.001));
        let inner = add(
            m.inverse().point(q.point),
            scale(normalised(inward)?, 4. * e),
        );
        if source.signed_near(inner, 8. * e)? >= -e
            || source.solid_place(inner) != crate::query::Place::In
        {
            return None;
        }
        let n = normalised(add(q.sides[0].normal, q.sides[1].normal))?;
        let outer = add(q.point, scale(n, 4. * e));
        Some(
            crate::swept::member::Depth::default()
                .clears(source, self.path, self.span, outer, e, t),
        )
    }

    // Start on the wall, then follow the unique chain of free ends
    // arriving at the predicted source vertex. Its missing incidence
    // must run from the face back to the wall.
    fn span_corner(
        &self,
        paths: &[Vec<Seam>],
        free: &[EndUse],
        first: EndUse,
        contact: Seam,
        reach: f64,
    ) -> Option<Corner> {
        let [wall, face] = contact.sides;
        let mut fan = vec![];
        let mut seams = vec![];
        let mut g = wall.generator;
        let mut seen = BTreeSet::new();
        while g != face.generator {
            if !seen.insert(g) || fan.len() >= 31 {
                return None;
            }
            let mut choices = free.iter().copied().filter(|&u| {
                let s = end_seam(paths, u);
                let d = sub(contact.point, s.point);
                s.sides[0].generator == g
                    && !seen.contains(&s.sides[1].generator)
                    && norm(d) < reach
                    && dot(d, s.tangent) * (if u.last { 1. } else { -1. }) > 0.98 * norm(d)
            });
            let u = choices.next()?;
            if choices.next().is_some() || fan.is_empty() && u != first {
                return None;
            }
            let s = end_seam(paths, u);
            g = s.sides[1].generator;
            seams.push(s);
            fan.push(u);
        }
        if fan.len() < 2 {
            return None;
        }
        seams.push(Seam {
            sides: [face, wall],
            ..contact
        });
        let joint = self.junction(&seams, reach)?;
        let tol = self.source_threshold();
        if norm(sub(joint.point, contact.point)) > tol {
            return None;
        }
        // Reject a different inverse visit even if it has the same
        // position. Check all incident charts at the material time.
        for h in &joint.sectors {
            let m = self.pose(h.args[2])?;
            let v = m.inverse().point(h.point);
            if (h.args[2] - wall.args[2]).abs() * norm(m.velocity(v)) > tol
                || norm(sub(self.pose(wall.args[2])?.point(v), contact.point)) > tol
            {
                return None;
            }
        }
        Some(Corner { joint, fan })
    }

    // Parameterize by the edge. At fixed u only the scalar normal
    // speed must vanish. Retain the same simple root throughout.
    fn span_curve(&self, i: usize, j: usize, ends: [Seam; 2], partial: bool) -> Option<Vec<Seam>> {
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(curve) = &e.curve else {
            return None;
        };
        let co = self.material_coedge(id, j)?;
        let chord = sub(ends[1].point, ends[0].point);
        let axis = normalised(chord)?;
        let len = norm(chord);
        let n = ((len / (0.001 * self.size)).ceil() as usize).max(16);
        if n > 64 || len < 16. * self.source_threshold() {
            return None;
        }
        let [ua, ub] = ends.map(|s| s.sides[0].args[0]);
        let [ta, tb] = ends.map(|s| s.sides[0].args[2]);
        let mut arc = Vec::with_capacity(n + 1);
        let mut slope = 0.;
        for k in 0..=n {
            let f = k as f64 / n as f64;
            let u = ua + (ub - ua) * f;
            let mut q = if k == 0 {
                ends[0]
            } else if k == n {
                ends[1]
            } else {
                self.coedge_contact(i, u, ta + (tb - ta) * f, j, None, None)
                    .ok()??
            };
            let [edge, h] = q.sides;
            let [u, _, t] = edge.args;
            let m = self.pose(t)?;
            let (p, d) = curve.d1(u);
            let vel = m.velocity(p);
            let d = if partial {
                let [nl, nr] = self.span_normals(i, u)?;
                let axis = cross(nl, nr);
                if norm(axis) < 1e-6 {
                    return None;
                }
                let axis = normalised(axis)?;
                if dot(axis, unit(d)) < 0.999999 {
                    return None;
                }
                axis
            } else {
                d
            };
            let normal = normalised(m.vector(cross(d, Twist::body(m).velocity(p))))?;
            let [l, r] = self.edge_flow(i, u, Twist::body(m), p)?;
            let speed = if co.reversed { l } else { -r };
            let (_, a, b, _, grad) = self.contact(j, h.args, m)?;
            let dt = grad[2] / norm(cross(a, b));
            if !outward_wall(speed, dot(normal, h.normal))
                || speed.abs() < 1e-8 * norm(vel)
                || self.contact_theta(h)? <= 0.
                || dt.abs() * (self.span[1] - self.span[0]) < 1e-8 * norm(vel)
                || (k > 0 && slope * dt <= 0.)
                || norm(sub(edge.point, h.point)) > self.source_threshold()
            {
                return None;
            }
            slope = dt;
            let rate = dot(axis, q.tangent);
            if rate.abs() < 0.98 {
                return None;
            }
            q.tangent = scale(q.tangent, rate.signum());
            arc.push(q);
        }
        for w in arc.windows(2) {
            let d = sub(w[1].point, w[0].point);
            if !(0.5..1.5).contains(&(dot(axis, d) * n as f64 / len))
                || dot(axis, d) < 0.98 * norm(d)
                || dot(w[0].sides[0].normal, w[1].sides[0].normal) < 0.999
            {
                return None;
            }
        }
        Some(arc)
    }

    fn complete_span(
        &self,
        paths: &[Vec<Seam>],
        i: usize,
        j: usize,
        roots: [(Seam, Corner); 2],
        reach: f64,
    ) -> Option<Span> {
        let [(a, left), (b, right)] = roots;
        if left
            .fan
            .iter()
            .any(|u| right.fan.iter().any(|v| v.arc == u.arc))
        {
            return None;
        }
        let partial = [a, b].map(|q| q.sides[0].args[0]) != self.tool.edge(self.edges[i]).t;
        let arc = self.span_curve(i, j, [a, b], partial)?;
        if partial {
            // A change of the other normal speed requires an actual
            // second trace through the rank loss for split_contacts.
            let speed = |q: Seam| {
                let [u, _, t] = q.sides[0].args;
                let m = self.pose(t)?;
                let [l, r] = self.edge_flow(i, u, Twist::body(m), m.inverse().point(q.point))?;
                Some(l - r)
            };
            for pair in arc.windows(2) {
                if speed(pair[0])? * speed(pair[1])? >= 0. {
                    continue;
                }
                let mut cuts = paths
                    .iter()
                    .filter(|p| p[0].kind == Tangent && p[0].sides[0].generator == Edge(i))
                    .filter_map(|p| self.contact_crossing(pair, p));
                let [(_, root), (_, opposite)] = cuts.next()?;
                if cuts.next().is_some()
                    || self.contact_theta(opposite.sides[1])? <= 0.
                    || !self.span_clear(root)?
                    || !self.span_clear(opposite)?
                {
                    return None;
                }
            }
        }
        let ends = [left, right];
        let mut extensions = vec![];
        for c in &ends {
            for (k, &u) in c.fan.iter().enumerate() {
                let s = end_seam(paths, u);
                let last = Seam {
                    point: c.joint.point,
                    sides: [c.joint.sectors[k], c.joint.sectors[k + 1]],
                    ..s
                };
                extensions.push((u, self.wall_extension(s, u, last, reach)?));
            }
        }
        Some(Span {
            partial,
            ends,
            arc,
            extensions,
        })
    }

    pub(super) fn contact_spans(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        let mut known = BTreeSet::new();
        for (i, ends) in net.ends.iter().enumerate() {
            let s = paths[i][0];
            if s.kind == Tangent {
                let mut g = s.sides.map(|h| h.generator);
                g.sort();
                known.insert(g);
            }
            if !matches!(s.kind, Boundary | Crossing | Tangent | Smooth) {
                continue;
            }
            for (k, v) in ends.iter().enumerate() {
                if v.is_none() {
                    free.extend([0, 1].map(|side| EndUse::at(2 * i + k, side)));
                }
            }
        }
        // Index directed free crossings once. An interior cut must
        // complete the chain wall -> cutter -> incident face.
        let mut crossings = BTreeMap::new();
        for &u in &free {
            let q = end_seam(paths, u);
            if q.kind == Crossing {
                crossings
                    .entry(q.sides[0].generator)
                    .or_insert_with(Vec::new)
                    .push((q.sides[1].generator, u));
            }
        }
        let mut candidates = BTreeMap::<_, [Vec<_>; 2]>::new();
        for &first in &free {
            let hit = end_seam(paths, first).sides[0];
            let Edge(i) = hit.generator else { continue };
            let id = self.edges[i];
            let e = self.tool.edge(id);
            if e.closed() {
                continue;
            }
            let Some(m) = self.pose(hit.args[2]) else {
                continue;
            };
            for (k, &v) in e.v.iter().enumerate() {
                if norm(sub(m.point(self.tool.vertex(v).p), hit.point)) > reach {
                    continue;
                }
                for side in self.tool.edge_uses(id) {
                    let j = side.face.index();
                    if known.contains(&[Edge(i), Face(j)]) {
                        continue;
                    }
                    let Ok(Some(q)) = self.coedge_contact(i, e.t[k], hit.args[2], j, None, None)
                    else {
                        continue;
                    };
                    if let Some(root) = self.span_corner(paths, &free, first, q, reach) {
                        candidates.entry((i, j)).or_default()[k].push((q, root));
                    }
                }
            }
        }
        let mut count = vec![0; paths.len() * 2];
        let mut proposals = vec![];
        for ((i, j), [mut l, mut r]) in candidates {
            if matches!((l.len(), r.len()), (0, 1) | (1, 0)) {
                let (vertex, missing) = if l.is_empty() {
                    (r[0].0, &mut l)
                } else {
                    (l[0].0, &mut r)
                };
                for &(other, a) in crossings.get(&Edge(i)).into_iter().flatten() {
                    for &(face, b) in crossings.get(&other).into_iter().flatten() {
                        if a.arc == b.arc || face != Face(j) {
                            continue;
                        }
                        if let Some(c) = self.span_cut(paths, [a, b], vertex, reach) {
                            missing.push(c);
                        }
                    }
                }
            }
            if l.len() != 1 || r.len() != 1 {
                continue;
            }
            if let Some(p) =
                self.complete_span(paths, i, j, [l.pop().unwrap(), r.pop().unwrap()], reach)
            {
                for (u, _) in &p.extensions {
                    count[u.end()] += 1;
                }
                proposals.push(p);
            }
        }
        for p in proposals {
            if p.extensions.iter().any(|(u, _)| count[u.end()] != 1) {
                continue;
            }
            let samples = p.arc[1..p.arc.len() - 1]
                .iter()
                .chain(p.extensions.iter().flat_map(|(_, a)| &a[..a.len() - 1]))
                .copied()
                .collect::<Vec<_>>();
            let visible = crate::util::par::map_in_order(&samples, |&q| {
                if p.partial && matches!(q.kind, Tangent | Boundary) {
                    self.span_clear(q) == Some(true)
                } else if q.kind == Smooth {
                    q.sides
                        .iter()
                        .all(|h| self.contact_theta(*h).is_some_and(|v| v > 0.))
                        && self.transition_clear(q)
                } else {
                    self.wall_exposed(q)
                }
            });
            if !visible.into_iter().all(|v| v) {
                continue;
            }
            let mut vertices = net.vertices.clone();
            for (k, mut c) in p.ends.into_iter().enumerate() {
                c.fan.push(EndUse::at(2 * paths.len() + k, 1));
                vertices.push((c.joint, c.fan));
            }
            paths.push(p.arc);
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, mut part) in p.extensions {
                    interior::extend_path(paths, u, &mut part);
                }
                net = next;
            } else {
                paths.pop();
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_contact_is_a_line_for_both_directions_of_travel() {
        // x(t)=t-t² attains its maximum at 1/2. On the two vertical
        // edges with y=1 the x=1 side is exposed, x=0 is a return.
        let tool = crate::build::block([0.; 3], [1., 1., 0.01]).unwrap();
        for reverse in [false, true] {
            let mut control = [
                [0., 0., 0.],
                [1. / 3., 1. / 3., 0.],
                [1. / 3., 2. / 3., 0.],
                [0., 1., 0.],
            ];
            if reverse {
                control.reverse();
            }
            let path = Trajectory::bezier_tumble([0.; 3], control, [0.; 3]).unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            for x in [0., 1.] {
                let i = tool
                    .edges()
                    .iter()
                    .position(|e| {
                        e.v.iter().all(|v| {
                            let [a, b, _] = tool.vertex(*v).point();
                            a == x && b == 1.
                        })
                    })
                    .unwrap();
                let p = [x, 0.5, 0.005];
                let j = tool
                    .faces()
                    .iter()
                    .position(|face| {
                        let s = &face.surface;
                        norm(sub(s.d1(s.inverse(p)).0, p)) < 1e-10
                    })
                    .unwrap();
                let ends = tool.edges()[i].t.map(|u| {
                    env.coedge_contact(i, u, 0.44, j, None, None)
                        .unwrap()
                        .unwrap()
                });
                let arc = env.span_curve(i, j, ends, false);
                if x == 0. {
                    assert!(arc.is_none());
                    continue;
                }
                let arc = arc.unwrap();
                assert!((norm(sub(arc[0].point, arc.last().unwrap().point)) - 0.01).abs() < 1e-10);
                // A cutter can clip either end of the same line. Verify
                // all interior stations use the restricted interval.
                let cut = arc[5];
                for pair in [[ends[0], cut], [cut, ends[1]]] {
                    let part = env.span_curve(i, j, pair, true).unwrap();
                    for (k, q) in part.iter().enumerate() {
                        let f = k as f64 / (part.len() - 1) as f64;
                        let z = pair[0].point[2] * (1. - f) + pair[1].point[2] * f;
                        assert!((q.point[2] - z).abs() < 1e-10);
                    }
                    assert_eq!(env.span_clear(part[part.len() / 2]), Some(true));
                }
                for q in arc {
                    assert_eq!(q.kind, Tangent);
                    assert!((q.point[0] - 1.25).abs() < 1e-10);
                    assert!((q.point[1] - 1.5).abs() < 1e-10);
                    assert!((q.sides[0].args[2] - 0.5).abs() < 1e-10);
                }
            }
        }
    }

    #[test]
    fn cut_side_tracks_parameter_and_equation_reversal() {
        for sign in [-1., 1.] {
            assert!(exits_cut(0.2 * sign, 2. * sign, 0.5));
            assert!(!exits_cut(0.2 * sign, 2. * sign, -0.5));
            assert!(exits_cut(-0.2 * sign, 2. * sign, -0.5));
            assert!(!exits_cut(0., sign, 0.5));
            assert!(!exits_cut(0.2, 0., sign));
        }
    }

    #[test]
    fn wall_sign_needs_regular_aligned_contact() {
        assert!(outward_wall(2., 1.) && outward_wall(-2., -1.));
        assert!(!outward_wall(-2., 1.) && !outward_wall(2., -1.));
        assert!(!outward_wall(0., 1.) && !outward_wall(2., 0.1));
    }
}
