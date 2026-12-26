//! Refine ambiguous two-sector junctions before constructing face loops.
//! See lean/BranchOrder.lean. The separation of visits is a local
//! parameter even where chord length turns around or becomes stationary.
use super::*;
use crate::util::linalg::lu_solve;
use Generator::{Edge, End, Face, Start};
use SeamKind::{Boundary, Crossing, Tangent};

type Star = (Junction, Vec<EndUse>);
/// Strictly between, whichever of the two is the greater.
pub(super) fn between(x: f64, a: f64, b: f64) -> bool {
    x > a.min(b) && x < a.max(b)
}

fn inward(paths: &[Vec<Seam>], u: EndUse) -> Seam {
    let p = &paths[u.arc];
    let mut s = p[if u.last { p.len() - 2 } else { 1 }];
    if u.side == 1 {
        s.sides.swap(0, 1)
    }
    s
}

pub(super) fn direct(p: &mut [Seam]) -> Option<()> {
    for i in 0..p.len() {
        let a = p[i.saturating_sub(1)].point;
        let b = p[(i + 1).min(p.len() - 1)].point;
        p[i].tangent = normalised(sub(b, a))?;
    }
    Some(())
}

// The first side of both ends must be the edge. Reorient complete
// coedges together with the ordering of the corresponding sectors.
fn edge_side(paths: &[Vec<Seam>], u: EndUse) -> EndUse {
    if matches!(end_seam(paths, u).sides[0].generator, Edge(_)) {
        u
    } else {
        u.other()
    }
}

impl Envelope<'_> {
    /// Resolve hidden return arcs at coincident edge/face visits.
    /// Pass clipped paths with their original network. Rebuild local
    /// fans only for bracketed returns and solved pinches. Unresolved
    /// ends may remain. Removing retraced arcs may renumber arcs and vertices.
    /// This does not test completeness or distant
    /// occlusion. Validate the resulting trimmed panels and solid.
    pub fn resolve_branch_order(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        if paths.iter().any(|p| p.len() < 2) {
            return Err(KernelError::failed("short trim branch"));
        }
        if paths
            .iter()
            .flatten()
            .flat_map(|s| s.sides)
            .any(|h| match h.generator {
                Edge(i) => i >= self.edges.len(),
                Face(i) | Start(i) | End(i) => i >= self.domains.len(),
                _ => false,
            })
        {
            return Err(KernelError::failed("unknown trim generator"));
        }
        net.check_tracing(paths)?;
        net = Network::assemble(paths, net.vertices)?;
        for k in 0..net.vertices.len() {
            let [a, b] = net.vertices[k].1.as_slice() else {
                continue;
            };
            let (a, b) = if paths[a.arc][0].kind == Crossing {
                (*a, *b)
            } else {
                (*b, *a)
            };
            if a.arc == b.arc || paths[a.arc][0].kind != Crossing {
                continue;
            }
            let a = edge_side(paths, a);
            let b = edge_side(paths, b);
            let x = end_seam(paths, a);
            let y = end_seam(paths, b);
            if x.sides.map(|h| h.generator) != y.sides.map(|h| h.generator) {
                continue;
            }
            let [ed, other] = x.sides;
            let Edge(i) = ed.generator else { continue };
            if (ed.args[2] - other.args[2]).abs() > 1e-7 * (self.span[1] - self.span[0]) {
                continue;
            }
            let change = match (y.kind, other.generator) {
                (Tangent, Face(j)) => self.order_contact(paths, &net, k, [a, b], i, j),
                (Boundary, Start(j) | End(j)) => self.order_cap(paths, &net, Some(k), [a, b], i, j),
                _ => None,
            };
            if let Some((p, n)) = change {
                *paths = p;
                net = n;
            }
        }
        while let Some((p, n)) = net
            .wires
            .iter()
            .find_map(|w| self.open_return(paths, &net, w))
        {
            *paths = p;
            net = n;
        }
        net = self.finish_pinches(paths, net);
        if net.ends.iter().flatten().any(Option::is_none) {
            net = timed("refine", || self.refine(paths, net))?;
            net = timed("terminal_crossings", || self.terminal_crossings(paths, net));
            // A crossing just cut off at one end may shrink away at the other.
            net = self.finish_pinches(paths, net);
        }
        Ok(net)
    }

    pub(super) fn finish_pinches(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        for idx in 0..paths.len() * 2 {
            if let Some((p, n)) = self.finish_pinch(paths, &net, EndUse::at(idx, 0)) {
                *paths = p;
                net = n;
            }
        }
        net
    }

    // A short, already sewn trace may be closer to its own first
    // vertex than the junction search radius. Once that vertex is
    // committed it cannot consume the other end. Confirm the forward
    // limit of the two visits from two independent stations.
    fn finish_pinch(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        a: EndUse,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        if !net.is_open(a) || net.ends[a.arc][!a.last as usize].is_none() {
            return None;
        }
        // Fix the order of the inverse visits before taking Newton
        // steps near rank loss. Swapping trace sides must not change
        // the pivot sequence or which small residual passes first.
        let times = end_seam(paths, a).sides.map(|h| h.args[2]);
        let visit = if times[0] < times[1] { a.other() } else { a };
        let s = end_seam(paths, visit);
        let own = s.sides[0].generator;
        if s.kind != Crossing || s.sides[1].generator != own || !matches!(own, Face(_) | Edge(_)) {
            return None;
        }
        let prev = inward(paths, visit);
        let d = |x: Seam| x.sides[0].args[2] - x.sides[1].args[2];
        if !between(d(s), 0., d(prev)) {
            return None;
        }
        let delta = sub(s.point, prev.point);
        let mut tail = match own {
            Face(i) => match self.face_limit(i, s, prev) {
                Some(tail) => tail,
                // The visits merge from opposite sides of a C2 knot, where
                // no third derivative is common to both. Each side has its
                // own limit. Walk the section to the one they agree on.
                None => self.visit_tail(s, normalised(delta)?, self.size * 1e-4)?.0,
            },
            _ => self.edge_limit(s, prev)?,
        };
        let end = Junction {
            point: tail.last()?.point,
            sectors: vec![tail.last()?.sides[0]],
            gap: 0.,
        };
        if visit.side != a.side {
            for q in &mut tail {
                q.sides.swap(0, 1);
            }
        }
        let mut out = paths.to_vec();
        let path = &mut out[a.arc];
        if !a.last {
            path.reverse()
        }
        // A limit the tip has all but reached takes its place.
        if matches!(own, Edge(_)) && tail.len() == 2 {
            path.pop();
        }
        path.extend_from_slice(&tail[1..]);
        if !a.last {
            path.reverse()
        }
        direct(path)?;
        let mut vertices = net.vertices.clone();
        vertices.push((end, vec![a]));
        let next = Network::assemble(&out, vertices).ok()?;
        let out = next.clipped(&out).ok()?;
        Some((out, next))
    }

    // A moving edge's crossing with itself has one regular equation for
    // its pinch. Both stations have to find it, ahead of the tip.
    fn edge_limit(&self, s: Seam, prev: Seam) -> Option<Vec<Seam>> {
        let delta = sub(s.point, prev.point);
        let end = self.pinch(s, norm(delta))?;
        let other = self.pinch(prev, 2. * norm(delta))?;
        let ahead = sub(end.point, s.point);
        // Below this, `trace_pinch` has no room for a station.
        let reached = norm(ahead) < crate::geom::tolerance(self.size) * 64.;
        let along = if reached { 0. } else { 0.98 };
        if norm(sub(end.point, other.point)) > self.source_threshold()
            || dot(ahead, delta) < along * norm(ahead) * norm(delta)
        {
            return None;
        }
        let last = Seam { point: end.point, sides: [end.sectors[0]; 2], ..s };
        self.trace_pinch(s.sides, s.point, norm(delta)).map(|(path, _)| path).or_else(|| {
            reached.then(|| vec![s, last])
        })
    }

    // Solve the forward limit from two stations of one inverse branch
    // and trace the rest of the way to it.
    fn face_limit(&self, i: usize, s: Seam, prev: Seam) -> Option<Vec<Seam>> {
        let delta = sub(s.point, prev.point);
        let d = |x: Seam| x.sides[0].args[2] - x.sides[1].args[2];
        let (end, other, knot) = self
            .pinch(s, norm(delta))
            .zip(self.pinch(prev, 2. * norm(delta)))
            .map(|(a, b)| (a, b, false))
            .or_else(|| {
                // A broader stencil reduces cancellation in the derivative
                // of the fold. Check a second seed on the same inverse branch.
                let first = self.face_pinch(s, i, norm(delta), true)?;
                let axis = normalised(cross(s.sides[0].normal, s.sides[1].normal))?;
                let mid =
                    self.untrimmed_crossing(s.sides, scale(add(s.point, first.point), 0.5), axis)?;
                if !between(d(mid), 0., d(s)) {
                    return None;
                }
                let second = self.face_pinch(mid, i, norm(delta), true)?;

                Some((first, second, false))
            })
            .or_else(|| {
                // At a C1 break there need not be a common third derivative.
                let first = self.knot_pinch(i, s, 4. * norm(delta))?;
                let second = self.knot_pinch(i, prev, 5. * norm(delta))?;

                Some((first, second, true))
            })?;
        if dot(sub(end.point, s.point), delta) <= 0.
            || norm(sub(other.point, end.point)) > crate::geom::tolerance(self.size)
        {
            return None;
        }
        if knot {
            let axis = normalised(cross(s.sides[0].normal, s.sides[1].normal))?;
            let delta = sub(end.point, s.point);
            if dot(axis, unit(delta)).abs() < 0.99 || norm(delta) > self.size * 1e-4 {
                return None;
            }
            let mut path = vec![s];
            for t in [0.125, 0.25, 0.5] {
                let q = self.untrimmed_crossing(
                    path.last()?.sides,
                    add(s.point, scale(delta, t)),
                    axis,
                )?;
                if !between(d(q), 0., d(*path.last()?))
                    || norm(sub(q.point, add(s.point, scale(delta, t)))) > self.source_threshold()
                {
                    return None;
                }
                path.push(q);
            }
            path.push(Seam {
                point: end.point,
                sides: [end.sectors[0]; 2],
                ..s
            });
            Some(path)
        } else {
            self.follow_face(i, s, &end)
        }
    }

    // On an open edge wire a cap return may have stopped at the rim
    // before its extrapolated zero-speed limit. Use that limit only
    // to bracket the contact. Only the solved double visit can close the fan.
    fn open_return(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        wire: &Wire,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let Edge(i) = wire.generator else { return None };
        if wire.closed || wire.uses.len() < 3 {
            return None;
        }
        let mut a = *wire.uses.first()?;
        let mut b = wire.uses.last()?.opposite();
        if paths[a.arc][0].kind != Crossing {
            std::mem::swap(&mut a, &mut b)
        }
        let x = end_seam(paths, a);
        let y = end_seam(paths, b);
        if x.kind != Crossing
            || y.kind != Boundary
            || x.sides.map(|h| h.generator) != y.sides.map(|h| h.generator)
        {
            return None;
        }
        let cap = x.sides[1];
        let (Start(j) | End(j)) = cap.generator else {
            return None;
        };
        self.order_cap(paths, net, None, [a, b], i, j)
    }

    // For a prescribed nonzero difference of visit times solve for
    // (face u, face v, face time, edge u). The time column includes
    // BOTH moving points. Never allow Newton to settle on the diagonal.
    fn separate(&self, i: usize, j: usize, seed: Seam, d: f64) -> Option<Seam> {
        let [mut edge, mut face] = seed.sides;
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let mut u = edge.args[0];
        let [mut a, mut b, mut t] = face.args;
        for _ in 0..18 {
            if !(self.span[0]..=self.span[1]).contains(&t)
                || !(self.span[0]..=self.span[1]).contains(&(t - d))
                || !(e.t[0]..=e.t[1]).contains(&u)
            {
                return None;
            }
            let m = self.path.at(t).ok()?;
            let n = self.path.at(t - d).ok()?;
            let (p, x, y, w, g) = self.contact(j, [a, b, t], m)?;
            let (q, v) = c.d1(u);
            let vel = Twist::body(n).velocity(q);
            let r = sub(m.point(p), n.point(q));
            let normal = cross(x, y);
            let f = dot(w, normal);
            let cols = [
                m.vector(x),
                m.vector(y),
                sub(m.vector(w), n.vector(vel)),
                scale(n.vector(v), -1.),
            ];
            let mut mat: [[f64; 4]; 4] = std::array::from_fn(|r| {
                std::array::from_fn(|k| {
                    if r == 3 {
                        [g[0], g[1], g[2], 0.][k]
                    } else {
                        cols[k][r]
                    }
                })
            });
            let mut step = [r[0], r[1], r[2], f];
            if !lu_solve(4, mat.as_flattened_mut(), &mut step) {
                return None;
            }
            let moved = step[0].abs() * norm(x) + step[1].abs() * norm(y) + step[2].abs() * norm(w);
            if norm(r) < self.tol && self.at_rest(f, normal, w, moved) {
                if !self.domains[j].contains(self.tool, j, [a, b]) {
                    return None;
                }
                let en = normalised(n.vector(cross(v, vel)))?;
                edge.normal = scale(en, dot(en, edge.normal).signum());
                edge.args = [u, 0., t - d];
                edge.point = n.point(q);
                face.normal = scale(
                    normalised(m.vector(normal))?,
                    if self.tool.faces()[j].reversed {
                        -1.
                    } else {
                        1.
                    },
                );
                face.args = [a, b, t];
                face.point = m.point(p);
                let tangent = normalised(cross(edge.normal, face.normal))?;
                return Some(Seam {
                    point: edge.point,
                    sides: [edge, face],
                    tangent,
                    kind: Crossing,
                });
            }
            a -= step[0];
            b -= step[1];
            t -= step[2];
            u -= step[3];
        }
        None
    }

    fn order_contact(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        k: usize,
        [a, b]: [EndUse; 2],
        i: usize,
        j: usize,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let seed = inward(paths, a);
        let d = seed.sides[1].args[2] - seed.sides[0].args[2];
        let span = self.span[1] - self.span[0];
        if !(1e-7..0.02).contains(&(d.abs() / span)) {
            return None;
        }
        let order = |s: Seam| {
            let [u, _, t] = s.sides[0].args;
            let q = self.coedge_contact(i, u, t, j, None, None).ok()??;
            Some((t - q.sides[0].args[2], q))
        };
        let sign = order(seed)?.0;
        let mut high = seed;
        let mut lo = 0.5;
        let mut hi = 1.;
        let half = order(self.separate(i, j, seed, lo * d)?)?.0;
        if sign * half >= 0. || sign.abs().min(half.abs()) < 1e-10 * span {
            return None;
        }
        // Bracket a second contact strictly BEFORE the coincident
        // return. It must also lie inside the terminal tangent span.
        for _ in 0..38 {
            let mid = (lo + hi) * 0.5;
            let next = self.separate(i, j, high, mid * d)?;
            if order(next)?.0 * sign > 0. {
                hi = mid;
                high = next
            } else {
                lo = mid
            }
        }
        let (_, touch) = order(high)?;
        let [edge, remote] = high.sides;
        let local = touch.sides[1];
        let gap = norm(sub(edge.point, local.point)).max(norm(sub(edge.point, remote.point)));
        if gap > crate::geom::tolerance(self.size)
            || !between(
                edge.args[0],
                end_seam(paths, b).sides[0].args[0],
                inward(paths, b).sides[0].args[0],
            )
            || dot(edge.normal, local.normal) < 0.999
        {
            return None;
        }
        let ff = Seam {
            kind: Crossing,
            sides: [remote, local],
            ..high
        };
        let reach = norm(sub(seed.point, high.point));
        let end = self.pinch(ff, reach)?;
        let link = self.follow_face(j, ff, &end)?;
        let id = paths.len();
        let mut vertices = net.vertices.clone();
        vertices[k] = (
            Junction {
                sectors: vec![edge, remote, local],
                point: edge.point,
                gap,
            },
            vec![
                a,
                EndUse {
                    arc: id,
                    side: 0,
                    last: false,
                },
                b.other(),
            ],
        );
        vertices.push((
            end,
            vec![EndUse {
                arc: id,
                side: 0,
                last: true,
            }],
        ));
        let mut out = paths.to_vec();
        let path = &mut out[a.arc];
        if !a.last {
            path.reverse()
        }
        path.pop();
        let mut prev = seed;
        for step in 1..=16 {
            let mut s = if step == 16 {
                high
            } else {
                self.separate(i, j, prev, d * (1. - (1. - hi) * step as f64 / 16.))?
            };
            if dot(sub(s.point, prev.point), sub(high.point, seed.point)) <= 0. {
                return None;
            }
            prev = s;
            if a.side == 1 {
                s.sides.swap(0, 1)
            }
            path.push(s);
        }
        if !a.last {
            path.reverse()
        }
        direct(path)?;
        out.push(link);
        publish(out, vertices, net, 0, 0)
    }

    // March the two smooth contacts to their independently solved
    // pinch in decreasing time separation. A chord predictor can jump
    // between visits here. Extrapolate both parameter triples instead.
    fn follow_face(&self, j: usize, seed: Seam, end: &Junction) -> Option<Vec<Seam>> {
        self.face_tail(j, seed, end, 1)
    }

    // The independent endpoint supplies the last station. On very short
    // returns its nearest interior section can be ill-conditioned.
    pub(super) fn face_tail(
        &self,
        j: usize,
        seed: Seam,
        end: &Junction,
        stop: usize,
    ) -> Option<Vec<Seam>> {
        let mut path = vec![seed];
        let [mut a, mut b] = seed.sides;
        let dt = a.args[2] - b.args[2];
        let axis = sub(end.point, seed.point);
        if norm(axis) < 64. * self.source_threshold() {
            return None;
        }
        for step in (stop..16).rev() {
            if path.len() > 1 {
                let last = path[path.len() - 2].sides;
                a.args = add(a.args, sub(a.args, last[0].args));
                b.args = add(b.args, sub(b.args, last[1].args));
            }
            a.args[2] = b.args[2] + dt * step as f64 / 16.;
            // As in coedge_contact, speed is not a distance. Only use
            // an angular residual after a spatially negligible Newton step.
            let mut solved = false;
            let mut stable = false;
            for _ in 0..48 {
                if [a, b]
                    .iter()
                    .any(|q| !(self.span[0]..=self.span[1]).contains(&q.args[2]))
                {
                    return None;
                }
                let m = self.path.at(a.args[2]).ok()?;
                let n = self.path.at(b.args[2]).ok()?;
                let (p, x, y, w, g) = self.contact(j, a.args, m)?;
                let (q, l, r, v, h) = self.contact(j, b.args, n)?;
                a.point = m.point(p);
                b.point = n.point(q);
                let z = sub(a.point, b.point);
                let f = dot(w, cross(x, y));
                let e = dot(v, cross(l, r));
                if norm(z) < self.tol
                    && f.abs()
                        < (if stable {
                            self.tol.max(1e-11 * norm(w))
                        } else {
                            self.tol
                        }) * norm(cross(x, y))
                    && e.abs()
                        < (if stable {
                            self.tol.max(1e-11 * norm(v))
                        } else {
                            self.tol
                        }) * norm(cross(l, r))
                {
                    let sign = if self.tool.faces()[j].reversed {
                        -1.
                    } else {
                        1.
                    };
                    a.normal = scale(normalised(m.vector(cross(x, y)))?, sign);
                    b.normal = scale(normalised(n.vector(cross(l, r)))?, sign);
                    solved = true;
                    break;
                }
                let cols = [
                    m.vector(x),
                    m.vector(y),
                    scale(n.vector(l), -1.),
                    scale(n.vector(r), -1.),
                    sub(m.vector(w), n.vector(v)),
                ];
                let mut mat: [[f64; 5]; 5] = std::array::from_fn(|i| {
                    std::array::from_fn(|j| match i {
                        3 => [g[0], g[1], 0., 0., g[2]][j],
                        4 => [0., 0., h[0], h[1], h[2]][j],
                        _ => cols[j][i],
                    })
                });
                let mut d = [z[0], z[1], z[2], f, e];
                if !lu_solve(5, mat.as_flattened_mut(), &mut d) {
                    return None;
                }
                stable = d
                    .into_iter()
                    .zip([x, y, l, r, if norm(w) > norm(v) { w } else { v }])
                    .map(|(a, b)| a.abs() * norm(b))
                    .sum::<f64>()
                    < crate::geom::tolerance(self.size) * 0.01;
                a.args = sub(a.args, [d[0], d[1], d[4]]);
                b.args = sub(b.args, [d[2], d[3], d[4]]);
            }

            if !solved
                || [a, b]
                    .iter()
                    .any(|q| !self.domains[j].contains(self.tool, j, [q.args[0], q.args[1]]))
                || dot(sub(a.point, path.last()?.point), axis) <= 0.
                || dot(sub(end.point, a.point), axis) <= 0.
                || dot(a.normal, b.normal) < 0.98
            {
                return None;
            }
            path.push(Seam {
                sides: [a, b],
                point: a.point,
                ..seed
            });
        }
        path.push(Seam {
            sides: [end.sectors[0]; 2],
            point: end.point,
            ..seed
        });
        direct(&mut path)?;
        Some(path)
    }

    // On the edge chart, find a contact segment crossing the terminal
    // return segment. Require an actual rank reversal on the contact.
    fn order_cap(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        k: Option<usize>,
        [a, b]: [EndUse; 2],
        i: usize,
        j: usize,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let tip = end_seam(paths, a);
        let cap = tip.sides[1];
        let (x, y) = if k.is_some() {
            (tip, inward(paths, a))
        } else {
            let (point, u) = self.speed_zero(cap, tip.sides[0], 0.01)?;
            let mut limit = tip;
            limit.point = point;
            limit.sides[0].args = [u, 0., cap.args[2]];
            (limit, tip)
        };
        let z = inward(paths, b);
        let wire = net.wires.iter().find(|w| {
            w.closed == k.is_some()
                && w.generator == Edge(i)
                && w.uses.iter().any(|u| u.arc == a.arc && u.side == a.side)
        })?;
        let mut found = None;
        for u in &wire.uses {
            let p = &paths[u.arc];
            let Face(f) = p[0].sides[1 - u.side].generator else {
                continue;
            };
            if p[0].kind != Tangent || f == j {
                continue;
            }
            for (idx, pair) in p.windows(2).enumerate() {
                let [l, r] = [pair[0], pair[1]].map(|s| s.sides[u.side]);
                if !crosses([x.sides[0], y.sides[0]], [l, r]) {
                    continue;
                }
                if found.replace((*u, idx, f, l, r)).is_some() {
                    return None;
                }
            }
        }
        let (cut, idx, f, l, r) = found?;
        let id = self.edges[i];
        let edge = self.tool.edge(id);
        let EdgeCurve::Curve(curve) = &edge.curve else {
            return None;
        };
        let eval = |u: f64, t: f64| {
            if !(edge.t[0]..=edge.t[1]).contains(&u) || !(self.span[0]..=self.span[1]).contains(&t)
            {
                return None;
            }
            let m = self.path.at(t).ok()?;
            let (p, v) = curve.d1(u);
            Some((
                m.point(p),
                m.vector(v),
                m.vector(Twist::body(m).velocity(p)),
            ))
        };
        let rank = |s: Hit| {
            let (_, x, y) = eval(s.args[0], s.args[2])?;
            Some(dot(s.normal, cross(x, y)))
        };
        let sign = rank(l)?;
        if sign * rank(r)? >= 0. {
            return None;
        }
        let mut left = l;
        let mut right = r;
        for _ in 0..48 {
            let [u, _, t] = scale(add(left.args, right.args), 0.5);
            let h = self.coedge_contact(i, u, t, f, None, None).ok()??.sides[0];
            if rank(h)? * sign > 0. {
                left = h
            } else {
                right = h
            }
        }
        let [u, _, tc] = left.args;
        let mut cusp = self.coedge_contact(i, u, tc, f, None, None).ok()??;
        let (_, xu, yv) = eval(u, tc)?;
        if norm(cross(xu, yv)) > 1e-8 * norm(xu) * norm(yv) {
            return None;
        }
        let rate = dot(xu, yv) / dot(xu, xu);
        let mut dt = 2. * (cap.args[2] - tc);
        if !between(tc, cap.args[2], y.sides[0].args[2]) {
            return None;
        }
        let mut ua = u - rate * dt * 0.5;
        let mut ub = u + rate * dt * 0.5;
        let mut t = cap.args[2] - dt;
        let mut link = vec![];
        // Solve the cap station first with one time fixed. Each
        // following station holds the visit separation fixed instead.
        for step in (1..=8).rev() {
            let mut station = None;
            let mut time = cap.args[2];
            let mut settling = solve::Settling::default();
            for _ in 0..18 {
                if step != 8 {
                    time = t + dt * step as f64 / 8.
                }
                let (p, along, velocity) = eval(ua, time)?;
                let (q, v, w) = eval(ub, t)?;
                let delta = sub(q, p);
                if settling.done(norm(delta), [self.tol * 0.01, self.tol]) {
                    let mut first = l;
                    first.point = p;
                    first.args = [ua, 0., time];
                    let mut second = l;
                    second.point = q;
                    second.args = [ub, 0., t];
                    let n = normalised(cross(along, velocity))?;
                    let m = normalised(cross(v, w))?;
                    first.normal = scale(n, dot(n, z.sides[0].normal).signum());
                    second.normal = scale(m, dot(m, y.sides[0].normal).signum());
                    station = Some(Seam {
                        point: p,
                        sides: [first, second],
                        ..x
                    });
                    break;
                }
                let col = if step == 8 { w } else { sub(w, velocity) };
                let det = dot(along, cross(v, col));
                if !det.is_finite() || det.abs() < 1e-14 * norm(along) * norm(v) * norm(col) {
                    return None;
                }
                ua += dot(delta, cross(v, col)) / det;
                ub -= dot(along, cross(delta, col)) / det;
                t -= dot(along, cross(v, delta)) / det;
            }
            if step == 8 {
                dt = cap.args[2] - t;
            }
            let s = station?;
            if !between(tc, time, t)
                || !between(u, ua, ub)
                || dot(s.sides[0].normal, s.sides[1].normal) < 0.98
            {
                return None;
            }
            link.push(s);
        }
        let [h1, h2] = link[0].sides;
        if !between(h1.args[0], x.sides[0].args[0], z.sides[0].args[0])
            || !between(h2.args[2], cap.args[2], y.sides[0].args[2])
        {
            return None;
        }
        let fold = self.pinch(
            link[0],
            norm(sub(z.point, y.point)) + norm(sub(y.point, x.point)),
        )?;
        if norm(sub(fold.point, cusp.point)) > self.source_threshold() {
            return None;
        }
        let axis = sub(cusp.point, h1.point);
        if norm(axis) < 8. * self.source_threshold() {
            return None;
        }
        link.push(Seam {
            sides: [cusp.sides[0]; 2],
            point: cusp.point,
            ..x
        });
        if link
            .windows(2)
            .any(|q| dot(sub(q[1].point, q[0].point), axis) <= 0.)
        {
            return None;
        }
        direct(&mut link)?;
        let face = &self.tool.faces()[j];
        let pc = &self.material_coedge(id, j)?.pcurve;
        let [s, v] = pc.at(h1.args[0], edge, &face.surface, self.tool.vertices());
        let m = self.path.at(cap.args[2]).ok()?;
        let (p, du, dv) = face.surface.d1([s, v]);
        let c = Hit {
            point: m.point(p),
            normal: scale(
                normalised(m.vector(cross(du, dv)))?,
                if face.reversed { -1. } else { 1. },
            ),
            args: [s, v, cap.args[2]],
            ..cap
        };
        let gap = norm(sub(c.point, h1.point)).max(norm(sub(h1.point, h2.point)));
        if gap > self.source_threshold() {
            return None;
        }
        let new = paths.len();
        let mut vertices = net.vertices.clone();
        let star = (
            Junction {
                point: h1.point,
                sectors: vec![c, h1, h2],
                gap,
            },
            vec![
                b.other(),
                EndUse {
                    arc: new,
                    side: 0,
                    last: false,
                },
                a,
            ],
        );
        if let Some(k) = k {
            vertices[k] = star;
        } else {
            // Only advance two free ends within their last continuation
            // spans. The speed-zero prediction is not a sewn vertex.
            for end in [a, b] {
                let q = end_seam(paths, end);
                let delta = sub(star.0.point, q.point);
                let last = sub(q.point, inward(paths, end).point);
                let p = &paths[end.arc];
                let steps = 3.min(p.len() - 1);
                let near = if end.last { p.len() - 1 - steps } else { steps };
                if norm(delta) > norm(sub(q.point, p[near].point))
                    || dot(delta, last) < 0.98 * norm(delta) * norm(last)
                {
                    return None;
                }
            }
            vertices.push(star);
        }
        let far = net.ends[cut.arc][1]?;
        let port = vertices[far]
            .1
            .iter_mut()
            .find(|x| x.arc == cut.arc && x.last)?;
        port.arc = new + 1;
        // Connect each side of the new self-intersection to the
        // contact half on the same side of the singular parameter.
        let left_first = (h1.args[0] - u) * (l.args[0] - u) > 0.;
        let fan = vec![
            EndUse {
                arc: cut.arc,
                last: true,
                side: cut.side,
            },
            EndUse {
                arc: new + 1,
                last: false,
                side: 1 - cut.side,
            },
            EndUse {
                arc: new,
                last: true,
                side: usize::from(left_first),
            },
        ];
        let [edge, face] = cusp.sides;
        vertices.push((
            Junction {
                point: cusp.point,
                gap: norm(sub(edge.point, face.point)),
                sectors: vec![edge, face, edge],
            },
            fan,
        ));
        let mut out = paths.to_vec();
        if k.is_none() {
            // Keep the last independent crossing station and append
            // its short continuation to the solved cap intersection.
            let p = &mut out[a.arc];
            let mut join = Seam {
                point: h1.point,
                sides: [h2, c],
                ..tip
            };
            if a.side == 1 {
                join.sides.swap(0, 1)
            }
            if a.last {
                p.push(join)
            } else {
                p.insert(0, join)
            }
        }
        let mut right = out[cut.arc].split_off(idx + 1);
        if cut.side == 1 {
            cusp.sides.swap(0, 1)
        }
        out[cut.arc].push(cusp);
        right.insert(0, cusp);
        direct(&mut right)?;
        direct(&mut out[cut.arc])?;
        out.push(link);
        out.push(right);
        publish(out, vertices, net, 1, if k.is_none() { 2 } else { 0 })
    }
}

fn crosses([a, b]: [Hit; 2], [c, d]: [Hit; 2]) -> bool {
    let side = |p: Hit, q: Hit, x: Hit| {
        let v = sub(q.args, p.args);
        let w = sub(x.args, p.args);
        v[0] * w[2] - v[2] * w[0]
    };
    side(a, b, c) * side(a, b, d) < 0. && side(c, d, a) * side(c, d, b) < 0.
}

fn publish(
    paths: Vec<Vec<Seam>>,
    stars: Vec<Star>,
    old: &Network,
    extra: usize,
    joined: usize,
) -> Option<(Vec<Vec<Seam>>, Network)> {
    let net = Network::assemble(&paths, stars).ok()?;
    if net.wires.len() != old.wires.len() + extra
        || net.wires.iter().filter(|w| !w.closed).count() + joined
            != old.wires.iter().filter(|w| !w.closed).count()
    {
        return None;
    }
    let paths = net.clipped(&paths).ok()?;
    Some((paths, net))
}
