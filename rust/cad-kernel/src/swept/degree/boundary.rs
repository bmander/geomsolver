//! One-dimensional source boundaries. Retain both parameter witnesses
//! from the same material vertex or coedge.
use super::*;
use crate::{
    geom::Curve,
    query::Place,
    topo::{Coedge, EdgeId},
};
use Generator::*;

// Adjacent source faces may share a chain of coedges of very
// different lengths. A midpoint cannot identify the active member.
// Compare projections on the bounded curves, retaining both endpoints
// as candidates at periodic cuts.
pub(super) fn nearest(e: &crate::topo::Edge, p: V) -> Option<(f64, f64)> {
    let EdgeCurve::Curve(c) = &e.curve else {
        return None;
    };
    let [a, b] = e.t;
    let cost = |t| norm(sub(c.point(t), p));
    // From each sample nearer than those next to it. The two ends of a closed
    // curve are one point, and the way on from it is open from one of them.
    let count = match c {
        Curve::BSpline(n) => (2 * n.poles.len()).clamp(12, 48),
        _ => 12,
    };
    let at = |i: usize| a + (b - a) * (i as f64 / count as f64);
    let costs = (0..=count).map(|i| cost(at(i))).collect::<Vec<_>>();
    let least = |i: usize| (i == 0 || costs[i] <= costs[i - 1]) && (i == count || costs[i] <= costs[i + 1]);
    let refined = |i: usize| {
        let (mut u, mut d) = (at(i), costs[i]);
        for _ in 0..10 {
            let (q, v) = c.d1(u);
            let t = (u + dot(sub(p, q), v) / dot(v, v)).clamp(a, b);
            if !t.is_finite() || t == u {
                break;
            }
            let next = cost(t);
            if next >= d {
                break;
            }
            (u, d) = (t, next);
        }
        (u, d)
    };
    (0..=count).filter(|&i| least(i)).map(refined).min_by(|x, y| x.1.total_cmp(&y.1))
}

/// The cosine of the most an edge's sheet is taken to turn between the path
/// of its vertex and a line beside it at the least offset.
const TURNED: f64 = 0.9;

impl Envelope<'_> {
    /// Places on the closed edges of the tool at its first and last poses,
    /// each between the two faces there. Where a wall is steep no two lines
    /// come to both of them, and a rim that is a whole circle leaves no end
    /// loose to say that it was not found.
    pub(super) fn closed_rims(&self) -> Vec<[Hit; 2]> {
        const PLACES: usize = 8;
        let mut out = vec![];
        if self.turns() {
            return out;
        }
        for &id in &self.edges {
            let e = self.tool.edge(id);
            let [a, b] = self.tool.edge_uses(id) else { continue };
            if e.v[0] != e.v[1] || a.face == b.face {
                continue;
            }
            for (end, cap) in [(0, Start as fn(usize) -> Generator), (1, End)] {
                let t = self.span[end];
                let Ok(m) = self.path.at(t) else { continue };
                for k in 0..PLACES {
                    let u = e.t[0] + (e.t[1] - e.t[0]) * (k as f64 + 0.5) / PLACES as f64;
                    let hit = |side: &crate::topo::EdgeUse| {
                        let f = self.tool.face(side.face);
                        let c = &f.loops[side.lp][side.at];
                        let uv = c.pcurve.at(u, e, &f.surface, self.tool.vertices());
                        let p = f.surface.point(uv);
                        let n = scale(f.surface.normal(uv)?, if f.reversed { -1. } else { 1. });
                        let generator = cap(side.face.index());
                        // A pose shows the faces that leave it.
                        let speed = dot(n, Twist::body(m).velocity(p));
                        let shows = !self.lies(generator) && (speed < 0.) == (end == 0);
                        shows.then(|| Hit {
                            generator,
                            args: [uv[0], uv[1], t],
                            point: m.point(p),
                            normal: m.vector(n),
                            distance: 0.,
                        })
                    };
                    out.extend(hit(a).zip(hit(b)).map(|(a, b)| [a, b]));
                }
            }
        }
        out
    }

    /// Project a nearby point to a shared vertex trajectory or to a
    /// shared edge at the beginning or end of the motion.
    pub fn boundary(&self, sides: [Hit; 2], p: V) -> Result<Option<Seam>, KernelError> {
        self.boundary_in(sides, p, f64::INFINITY)
    }

    pub(super) fn boundary_in(
        &self,
        sides: [Hit; 2],
        p: V,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        let Some(s) = self.untrimmed_boundary(sides, p)? else {
            return Ok(None);
        };
        self.visible_join_in(s, width)
    }
    pub(super) fn untrimmed_boundary(
        &self,
        sides: [Hit; 2],
        p: V,
    ) -> Result<Option<Seam>, KernelError> {
        self.boundary_across(sides, p, None)
    }
    /// The same in the plane through `p` across `axis`, or across the trim
    /// itself where the sides are.
    pub(super) fn boundary_across(
        &self,
        mut sides: [Hit; 2],
        p: V,
        mut axis: Option<V>,
    ) -> Result<Option<Seam>, KernelError> {
        let [a, b] = sides.map(|s| s.generator);
        if a == b || self.lies(a) || self.lies(b) {
            return Ok(None);
        }
        let mut room = self.source_threshold().max(self.allowed_of(&sides));
        let (point, tangent) = match (a, b) {
            (Edge(i), Edge(j)) => {
                let Some(&l) = self.edges.get(i) else {
                    return Ok(None);
                };
                let Some(&r) = self.edges.get(j) else {
                    return Ok(None);
                };
                let l = self.tool.edge(l);
                let r = self.tool.edge(r);
                let mut t = mean(sides[0].args[2], sides[1].args[2]);
                let Some(&v) = l.v.iter().filter(|v| r.v.contains(v)).min_by(|&&u, &&v| {
                    let m = self.path.at(t).ok();
                    let distance = |v| {
                        m.map_or(f64::INFINITY, |m| {
                            norm(sub(m.point(self.tool.vertex(v).p), p))
                        })
                    };
                    distance(u).total_cmp(&distance(v))
                }) else {
                    return Ok(None);
                };
                let q = self.tool.vertex(v).p;
                let mut solution = None;
                for _ in 0..12 {
                    if !self.during(t) {
                        return Ok(None);
                    }
                    let m = self.path.at(t)?;
                    let x = m.point(q);
                    let dx = m.vector(Twist::body(m).velocity(q));
                    let Some(tangent) = normalised(dx) else {
                        return Ok(None);
                    };
                    let d = *axis.get_or_insert(tangent);
                    let h = dot(d, sub(x, p));
                    if h.abs() < self.tol {
                        for (s, e) in sides.iter_mut().zip([l, r]) {
                            let EdgeCurve::Curve(c) = &e.curve else {
                                return Ok(None);
                            };
                            let u = e.t[usize::from(e.v[0] != v)];
                            let (point, du) = c.d1(u);
                            let Some(n) = normalised(cross(m.vector(du), dx)) else {
                                return Ok(None);
                            };
                            s.normal = if dot(n, s.normal) > 0. {
                                n
                            } else {
                                scale(n, -1.)
                            };
                            s.point = m.point(point);
                            s.distance = 0.;
                            s.args = [u, 0., t];
                        }
                        solution = Some((x, tangent));
                        break;
                    }
                    t -= h / dot(dx, d);
                }
                let Some(sol) = solution else { return Ok(None) };
                sol
            }
            _ => {
                let cap = |g| match g {
                    Start(_) => Some(self.span[0]),
                    End(_) => Some(self.span[1]),
                    _ => None,
                };
                let Some(t) = cap(a).or_else(|| cap(b)) else {
                    return Ok(None);
                };
                let m = self.path.at(t)?;
                let projection = match (a, b) {
                    (Edge(i), _) | (_, Edge(i)) => self.edges.get(i).copied().and_then(|id| {
                        let u = sides.iter().find(|s| matches!(s.generator, Edge(_)))?.args[0];
                        Some((id, u))
                    }),
                    (Start(i), Start(j)) | (End(i), End(j)) => {
                        let Some(f) = self.tool.faces().get(i) else {
                            return Ok(None);
                        };
                        let q = m.inverse().point(p);
                        f.loops
                            .iter()
                            .flatten()
                            .filter_map(|c| {
                                if self.material_coedge(c.edge, j).is_none() {
                                    return None;
                                }
                                let (u, d) = nearest(self.tool.edge(c.edge), q)?;
                                Some((c.edge, u, d))
                            })
                            .min_by(|l, r| l.2.total_cmp(&r.2))
                            .map(|(id, u, _)| (id, u))
                    }
                    _ => None,
                };
                let Some((id, mut u)) = projection else {
                    return Ok(None);
                };
                room = room.max(self.allowed(id));
                let e = self.tool.edge(id);
                let EdgeCurve::Curve(c) = &e.curve else {
                    return Ok(None);
                };
                let mut solution = None;
                for _ in 0..12 {
                    if !(e.t[0]..=e.t[1]).contains(&u) {
                        return Ok(None);
                    }
                    let (q, du) = c.d1(u);
                    let x = m.point(q);
                    let dx = m.vector(du);
                    let Some(tangent) = normalised(dx) else {
                        return Ok(None);
                    };
                    let d = *axis.get_or_insert(tangent);
                    let h = dot(d, sub(x, p));
                    if h.abs() < self.tol {
                        for s in &mut sides {
                            s.distance = 0.;
                            match s.generator {
                                Start(i) | End(i) => {
                                    let Some(coedge) = self.material_coedge(id, i) else {
                                        return Ok(None);
                                    };
                                    let f = &self.tool.faces()[i];
                                    let uv =
                                        coedge.pcurve.at(u, e, &f.surface, self.tool.vertices());
                                    let Some(n) = f.surface.normal(uv) else {
                                        return Ok(None);
                                    };
                                    s.point = m.point(f.surface.point(uv));
                                    s.args = [uv[0], uv[1], t];
                                    s.normal =
                                        scale(m.vector(n), if f.reversed { -1. } else { 1. });
                                }
                                Edge(_) => {
                                    let Some(n) =
                                        normalised(cross(dx, m.vector(Twist::body(m).velocity(q))))
                                    else {
                                        return Ok(None);
                                    };
                                    s.normal = if dot(n, s.normal) > 0. {
                                        n
                                    } else {
                                        scale(n, -1.)
                                    };
                                    s.point = x;
                                    s.args = [u, 0., t];
                                }
                                _ => return Ok(None),
                            }
                        }
                        solution = Some((x, tangent));
                        break;
                    }
                    u = solve::unwrap_edge(e, u - h / dot(d, dx));
                }
                let Some(sol) = solution else { return Ok(None) };
                sol
            }
        };
        let gap = norm(sub(sides[0].point, sides[1].point));
        if gap > room {
            return Ok(None);
        }
        Ok(Some(Seam {
            kind: SeamKind::Boundary,
            sides,
            point,
            tangent,
        }))
    }

    // A material boundary can only separate two active charts. At
    // contact the sign test is inconclusive, so keep the full probe.
    pub(super) fn inactive_boundary(&self, seam: &Seam) -> bool {
        seam.sides.iter().any(|h| {
            let Some(m) = self.pose(h.args[2]) else {
                return false;
            };
            match h.generator {
                Edge(i) => {
                    let e = self.tool.edge(self.edges[i]);
                    if self.twins[i].is_some() {
                        return false;
                    }
                    let p = e.point(h.args[0], self.tool.vertices());
                    let eps = norm(m.velocity(p)) * 1e-10;
                    self.edge_flow(i, h.args[0], Twist::body(m), p)
                        .is_some_and(|[a, b]| (a > eps && b > eps) || (a < -eps && b < -eps))
                }
                Start(_) | End(_) => {
                    let velocity = m.velocity(m.inverse().point(h.point));
                    let sign = if matches!(h.generator, Start(_)) {
                        1.
                    } else {
                        -1.
                    };
                    sign * dot(velocity, h.normal) > norm(velocity) * 1e-10
                }
                _ => false,
            }
        })
    }

    // The common trim can be excluded from both open charts. Check
    // the two branch identities on opposite sides of the trim.
    pub(super) fn visible_join(&self, seam: Seam) -> Result<Option<Seam>, KernelError> {
        self.visible_join_in(seam, f64::INFINITY)
    }

    pub(super) fn visible_join_in(
        &self,
        seam: Seam,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        self.told(seam, self.shown_join(seam, width))
    }

    pub(super) fn shown_join(
        &self,
        seam: Seam,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        if seam.kind == SeamKind::Boundary && self.inactive_boundary(&seam) {
            return Ok(None);
        }
        if self.locally_buried(&seam) || self.held_within(seam.point) {
            return Ok(None);
        }
        let Seam {
            sides,
            point,
            tangent,
            ..
        } = seam;
        let gap = norm(sub(sides[0].point, sides[1].point));
        let Some(d) = normalised(add(sides[0].normal, sides[1].normal)) else {
            return Ok(None);
        };
        // The normal of a moving edge can turn arbitrarily fast
        // near a rank loss. Reduce the transverse offset if the right
        // generator is present but the witness has rotated too far.
        // A large offset on a thin sheet can also miss it altogether.
        let floor = (self.tol * 5000.).min(width * 0.3).max(gap * 6.);
        let initial = (self.tol * 2e6).max(gap * 16.).min(width.max(floor));
        // For a narrow wedge the bisector ray is almost tangent
        // to both sides. Measure the offset in a tangent plane.
        // Moving across by eps*cos(half angle) makes the predicted
        // depth at most eps, even for nearly opposite normals.
        let cosine = dot(d, sides[0].normal).min(dot(d, sides[1].normal));
        if cosine <= 0. {
            return Ok(None);
        }
        let vertex = sides
            .iter()
            .all(|h| matches!(h.generator, Generator::Edge(_)));
        let mut eps = initial;
        // At a grazing wedge a normal satisfying the .999 orientation
        // test can still reverse the sign of a ray crossing.
        let mut forward = [Forward::default(), Forward::default()];
        if cosine > 0.05
            && eps > 0.
            && 10. * eps < self.tol * 1e9
            && self.exterior_pair(
                &seam,
                d,
                scale(cross(d, tangent), eps * cosine),
                10. * eps,
                &mut forward,
            )
        {
            return Ok(Some(seam));
        }
        // What is ahead can already hold everything the probes would see.
        if self.within(point, d, 10. * eps, &forward) {
            return Ok(None);
        }
        for _ in 0..3 {
            let across = scale(cross(d, tangent), eps * cosine);
            let mut masks = [0u8; 2];
            let mut heights = [f64::MIN; 2];
            let mut turn = false;
            // At the least offset a sheet beside a vertex is told by where it
            // is: next to where the edge moves along itself it still turns.
            let same = if vertex && eps <= floor { TURNED } else { 0.999 };
            for (k, x) in [sub(point, across), add(point, across)]
                .into_iter()
                .enumerate()
            {
                let cut = if seam.kind != SeamKind::Tangent {
                    self.probe_from(x, d, tangent, &sides, Some(&forward[k]))?
                } else if eps == initial {
                    // The face alone is asked about first, below.
                    self.balanced_probe(x, d, tangent, &sides, Some(&forward[k]))?.0.unwrap_or_default()
                } else {
                    self.probe_from(x, d, tangent, &sides, Some(&forward[k])).unwrap_or_default()
                };
                for hit in &cut {
                    for (i, side) in sides.iter().enumerate() {
                        if hit.generator != side.generator || hit.distance.abs() >= 10. * eps {
                            continue;
                        }
                        if dot(hit.normal, side.normal) > same
                            && lag(hit.args[2], side.args[2]).abs()
                                < (self.span[1] - self.span[0]) * 1e-3
                        {
                            masks[k] |= 1 << i;
                            heights[k] = heights[k].max(hit.distance);
                        } else if dot(hit.normal, side.normal) > 0. {
                            turn = true;
                        }
                    }
                }
                // Repeated visits to a moving edge can be much closer
                // than the spacing between indexed Newton seeds.
                if vertex && masks[k] == 0 {
                    let inside = buried(&cut, d, 10. * eps);
                    for (i, side) in sides.iter().enumerate() {
                        if (eps <= floor
                            || cut.iter().any(|q| {
                                q.generator == side.generator
                                    && q.distance.abs() < self.tol * 1e9
                                    && lag(q.args[2], side.args[2]).abs()
                                        > 1e-3 * (self.span[1] - self.span[0])
                            }))
                            && self.exterior_visit_in(x, d, tangent, *side, eps, inside)?
                        {
                            masks[k] |= 1 << i;
                        }
                    }
                }
            }
            if matches!(masks, [1, 2] | [2, 1]) {
                return Ok(Some(seam));
            }
            // A crossing of the two faces beside their join can stand over it
            // by less than its place is known to. It hides nothing that is.
            if seam.kind == SeamKind::Smooth && matches!(masks, [1, 1] | [2, 2]) {
                let other = sides[2 - masks[0] as usize];
                let beside = [sub(point, across), add(point, across)];
                if (0..2).any(|k| self.hardly_under(beside[k], d, other, heights[k])) {
                    return Ok(Some(seam));
                }
            }
            // Next to where an edge moves along itself its sheet is a round
            // thinner than any offset, and a line may show none of it. The
            // boundary has no border: what is seen of the face right up to
            // its trim goes on across, and only the edge is there to do so.
            if seam.kind == SeamKind::Tangent && eps == initial {
                let across = scale(cross(d, tangent), floor * cosine);
                for &face in sides.iter().filter(|h| matches!(h.generator, Generator::Face(_))) {
                    for x in [sub(point, across), add(point, across)] {
                        if self.uncovered(x, d, tangent, &sides, face, floor)? {
                            return Ok(Some(seam));
                        }
                    }
                }
            }
            // A transverse section can already have passed the next
            // crease. A missing witness on one side needs the same
            // refinement as a matched witness with a rotated normal.
            let thin = masks.contains(&0) && masks != [0, 0];
            if eps <= floor || !(turn || thin || vertex) {
                if vertex && masks.contains(&0) {
                    let mut seen = masks;
                    for (k, x) in [sub(point, across), add(point, across)].into_iter().enumerate() {
                        if masks[k] == 0 {
                            seen[k] = self.unshown(x, d, tangent, &sides, eps, &forward[k])?;
                        }
                    }
                    for (k, way) in [scale(across, -1.), across].into_iter().enumerate() {
                        for i in 0..2 {
                            if seen[k] == 0 && seen[1 - k] == 2 >> i && self.strip_shows(&seam, i, way, initial)? {
                                seen[k] = 1 << i;
                            }
                        }
                    }
                    if matches!(seen, [1, 2] | [2, 1]) {
                        return Ok(Some(seam));
                    }
                }
                break;
            }
            eps = (eps * 0.04).max(floor);
        }
        Ok(None)
    }

    /// Whether the sheet of an edge shows between the path of its vertex and
    /// its contact with a face, `way` across from the path and less than
    /// `width` off. Where the contact comes to the vertex the strip between is
    /// thinner than any offset, and a line beside the path is on the face. The
    /// strip has nothing else in it, so it shows where the contact does.
    fn strip_shows(&self, seam: &Seam, side: usize, way: V, width: f64) -> Result<bool, KernelError> {
        let h = seam.sides[side];
        let Edge(i) = h.generator else { return Ok(false) };
        if seam.kind != SeamKind::Boundary {
            return Ok(false);
        }
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else { return Ok(false) };
        let [u, _, t] = h.args;
        let inward = if u - e.t[0] < e.t[1] - u { 1. } else { -1. };
        if dot(self.path.at(t)?.vector(c.d1(u).1), way) * inward <= 0. {
            return Ok(false);
        }
        for f in self.tool.edge_uses(self.edges[i]) {
            let place = (Some(seam.point), Some(seam.tangent));
            let Some(q) = self.section_contact(i, [u, t], f.face.index(), None, place.0, place.1)? else { continue };
            let near = norm(sub(q.point, seam.point)) < width
                && lag(q.sides[0].args[2], t).abs() < 1e-3 * (self.span[1] - self.span[0]);
            if near && self.visible_join(q)?.is_some() {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether a side of a joint is on a line, and no further under what the
    /// line shows at `height` than its place is known to.
    fn hardly_under(&self, p: V, d: V, side: Hit, height: f64) -> bool {
        let Some(line) = Line::new(p, d) else { return false };
        let Some(seed) = index::Seed::local(self, side.generator) else { return false };
        self.solve(&seed, line, side.args).is_some_and(|q| {
            lag(q.args[2], side.args[2]).abs() < 1e-3 * (self.span[1] - self.span[0])
                && dot(q.normal, side.normal) > 0.999
                && (0. ..=self.source_threshold()).contains(&(height - q.distance))
        })
    }

    /// Which of two sides is outermost on a line beside their joint, where
    /// the line was found to show neither. It has to pass one of them, so it
    /// is not whole and is finished from what is known of them.
    fn unshown(
        &self,
        p: V,
        d: V,
        tangent: V,
        sides: &[Hit; 2],
        eps: f64,
        forward: &Forward,
    ) -> Result<u8, KernelError> {
        let near = |h: &Hit, i: usize| {
            h.generator == sides[i].generator
                && h.distance.abs() < 10. * eps
                && dot(h.normal, sides[i].normal) > TURNED
                && lag(h.args[2], sides[i].args[2]).abs() < 1e-3 * (self.span[1] - self.span[0])
        };
        let shown = |hits: &[Hit]| hits.iter().any(|h| near(h, 0) || near(h, 1));
        if shown(&self.midpoints(p, d, Some(forward))?.hits) {
            return Ok(0);
        }
        let read = |hits: &[Hit], dir| {
            let cut = self.trim(hits, dir).filter(|_| shown(hits))?;
            let on = |i| cut.iter().any(|h| near(h, i) && dot(h.normal, dir) > 0.);
            Some(on(0) as u8 | (on(1) as u8) << 1)
        };
        // What one line shows cheaply is not searched for on another.
        let mut left = vec![];
        for k in [0., 0.27, -0.49] {
            let dir = add(d, scale(tangent, k));
            let pass = self.through(p, dir, sides, 10. * eps)?;
            if let Some(mask) = read(&pass.hits, dir) {
                return Ok(mask);
            }
            left.push((pass, dir));
        }
        for (pass, dir) in left {
            if let Some(mask) = read(&self.exhaust(pass, dir, sides), dir) {
                return Ok(mask);
            }
        }
        Ok(0)
    }

    // Each ray must end at a different regular material witness.
    // Anything tied, buried or missing still needs the full probe with
    // restarts, tilts and offset refinement. See TraceVisibility.lean.
    fn exterior_pair(
        &self,
        seam: &Seam,
        d: V,
        across: V,
        radius: f64,
        forward: &mut [Forward; 2],
    ) -> bool {
        let mut mask = 0;
        for (x, cache) in [sub(seam.point, across), add(seam.point, across)]
            .into_iter()
            .zip(forward)
        {
            let Ok(mut hits) = self.forward_events(x, d, cache) else {
                return false;
            };
            let Some((h, prior)) = hits.split_last() else {
                return false;
            };
            if h.distance.abs() >= radius
                || dot(h.normal, d) <= 0.
                || prior.last().is_some_and(|q| q.distance >= -radius)
            {
                return false;
            }
            let Some(k) = self.witness(seam, h, 1e-3) else {
                return false;
            };
            // The witness must come from the index itself. A local
            // restart revealing another nearby branch is ambiguous.
            let count = hits.len();
            if self.restart_nearby(x, d, &seam.sides, &mut hits).is_err() || hits.len() != count {
                return false;
            }
            mask |= 1 << k;
        }
        mask == 3
    }

    /// Whether nothing lies over a face near a point of its trim. A line all
    /// of whose crossings are found, so that they balance, settles it. Two
    /// that are clear beyond the face do where none of them balances.
    fn uncovered(
        &self,
        p: V,
        d: V,
        tangent: V,
        near: &[Hit],
        side: Hit,
        eps: f64,
    ) -> Result<bool, KernelError> {
        const TILTS: [[f64; 2]; 6] =
            [[0.27, 0.], [-0.49, 0.], [0.13, 0.24], [-0.21, -0.37], [0.44, -0.18], [-0.32, 0.51]];
        let Some(seed) = index::Seed::local(self, side.generator) else {
            return Ok(false);
        };
        let across = cross(d, tangent);
        // What one line settles cheaply is not searched for on another.
        let mut left = vec![];
        for [a, b] in TILTS {
            let dir = add(d, add(scale(tangent, a), scale(across, b)));
            let line = Line::new(p, dir).ok_or_else(|| KernelError::failed("invalid trim probe"))?;
            let Some(q) = self.solve(&seed, line, side.args) else { continue };
            if q.distance.abs() >= 10. * eps
                || dot(q.normal, side.normal) <= 0.999
                || dot(q.normal, dir) <= 0.
                || lag(q.args[2], side.args[2]).abs() >= 1e-3 * (self.span[1] - self.span[0])
            {
                continue;
            }
            let mut pass = self.midpoints(p, dir, None)?;
            self.restart_events(&mut pass, dir);
            if reuse::balanced(&pass.hits, dir) {
                if let Some(over) = suffix(&pass.hits, q, dir, self.tol * 10000.) {
                    return Ok(over == 0);
                }
            }
            left.push((pass, q, dir));
        }
        let mut clear = 0;
        for (pass, q, dir) in left {
            let hits = self.exhaust(pass, dir, near);
            let over = suffix(&hits, q, dir, self.tol * 10000.);
            if reuse::balanced(&hits, dir) && over.is_some() {
                return Ok(over == Some(0));
            }
            clear += (over == Some(0)) as usize;
        }
        Ok(clear > 1)
    }

    // Solve from the material witness. Count back from the positive
    // exterior to that hit, bypassing any unresolved events behind
    // it. Require two independently tilted sections (exteriorSuffix).
    pub(super) fn exterior_visit(
        &self,
        p: V,
        d: V,
        tangent: V,
        side: Hit,
        eps: f64,
    ) -> Result<bool, KernelError> {
        self.exterior_visit_in(p, d, tangent, side, eps, false)
    }

    // The same where a whole section may have shown p `inside` the sweep.
    // A second line that covers the witness then settles it, with no
    // restarts to look for what would uncover it.
    fn exterior_visit_in(
        &self,
        p: V,
        d: V,
        tangent: V,
        side: Hit,
        eps: f64,
        inside: bool,
    ) -> Result<bool, KernelError> {
        let Some(seed) = index::Seed::local(self, side.generator) else {
            return Ok(false);
        };
        for k in [0.27, -0.49] {
            let dir = add(d, scale(tangent, k));
            let line =
                Line::new(p, dir).ok_or_else(|| KernelError::failed("invalid trim probe"))?;
            let Some(q) = self.solve(&seed, line, side.args) else {
                return Ok(false);
            };
            if q.distance.abs() >= 10. * eps
                || dot(q.normal, side.normal) <= 0.999
                || dot(q.normal, dir) <= 0.
                || lag(q.args[2], side.args[2]).abs() >= 1e-3 * (self.span[1] - self.span[0])
            {
                return Ok(false);
            }
            let room = self.tol * 10000.;
            let pass = self.midpoints(p, dir, None)?;
            if inside && suffix(&pass.hits, q, dir, room).is_some_and(|depth| depth > 0) {
                return Ok(false);
            }
            if !clear_suffix(&self.events_from(p, dir, Some(pass))?, q, dir, room) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn restart_nearby(
        &self,
        p: V,
        dir: V,
        sides: &[Hit],
        hits: &mut Vec<Hit>,
    ) -> Result<(), KernelError> {
        // A section through a narrow cap near its own coedge can
        // miss the cap when started at the center of a spline span.
        // Retry the known local branch before tilting the whole cut.
        let line = Line::new(p, dir).ok_or_else(|| KernelError::failed("invalid trim probe"))?;
        let band = self.tol * 1e9;
        for side in sides {
            if hits
                .iter()
                .any(|h| h.generator == side.generator && h.distance.abs() < band)
            {
                continue;
            }
            let Some(seed) = index::Seed::local(self, side.generator) else {
                continue;
            };
            if let Some(h) = self.solve(&seed, line, side.args) {
                if h.distance.abs() < band {
                    let i = hits.partition_point(|q| q.distance < h.distance);
                    hits.insert(i, h)
                }
            }
        }
        Ok(())
    }

    // A remote degeneracy can invalidate a section. Tilting it along
    // the seam preserves the projected side and both normal signs.
    pub(super) fn probe(&self, p: V, d: V, tangent: V) -> Result<Vec<Hit>, KernelError> {
        self.probe_from(p, d, tangent, &[], None)
    }
    pub(super) fn probe_from(
        &self,
        p: V,
        d: V,
        tangent: V,
        sides: &[Hit],
        forward: Option<&Forward>,
    ) -> Result<Vec<Hit>, KernelError> {
        match self.balanced_probe(p, d, tangent, sides, forward)? {
            (Some(cut), _) => Ok(cut),
            (None, first) => self.section_from(p, d, first),
        }
    }

    /// Whether a section leaves out a point that the tool holds at an instant
    /// known: one just under a side of what the line passes. Crossings can be
    /// missed two at a time, and what is left still balances.
    fn leaves_out(&self, cut: &[Hit], p: V, dir: V, sides: &[Hit]) -> bool {
        let eps = self.source_threshold();
        sides.iter().any(|h| {
            let depth = 64. * eps + 4. * norm(sub(p, h.point));
            if cut.iter().take_while(|q| q.distance < -depth).count() % 2 == 1 {
                return false;
            }
            let Some(m) = self.pose(h.args[2]) else { return false };
            let y = m.inverse().point(sub(p, scale(unit(dir), depth)));
            let source = self.located();
            source.signed_near(y, 4. * depth).is_some_and(|d| d < -8. * eps)
                && source.solid_place(y) == Place::In
        })
    }

    /// The section along the first of three tilted lines that balances. If
    /// none does, what the straight one met.
    fn balanced_probe(
        &self,
        p: V,
        d: V,
        tangent: V,
        sides: &[Hit],
        forward: Option<&Forward>,
    ) -> Result<(Option<Vec<Hit>>, Option<Midpoints>), KernelError> {
        let mut first = None;
        for k in [0., 0.27, -0.49] {
            let dir = add(d, scale(tangent, k));
            let pass = self.midpoints(p, dir, if k == 0. { forward } else { None })?;
            // Restarts are local to this probe. A subsequent independent
            // section must begin with the pristine indexed events.
            let mut local;
            let hits = if sides.is_empty() {
                &pass.hits
            } else {
                local = pass.hits.clone();
                self.restart_nearby(p, dir, sides, &mut local)?;
                &local
            };
            let whole = |c: &Vec<Hit>| !self.leaves_out(c, p, dir, sides);
            if let Some(cut) = self.trim(hits, dir).filter(whole) {
                return Ok((Some(cut), None));
            }
            if !sides.is_empty() {
                let mut hits = hits.clone();
                self.followed(pass.line, sides, &mut hits);
                if let Some(cut) = self.trim(&hits, dir).filter(whole) {
                    return Ok((Some(cut), None));
                }
            }
            if k == 0. {
                first = Some(pass);
            }
        }
        Ok((None, first))
    }
}

impl Envelope<'_> {
    /// Find exposed endpoint seams on thin cusps. A nearby pair
    /// of section samples need never see both sheets of the wedge.
    /// Use opposite source normals to select candidate edges, and
    /// recover each witness from its own material coedge. These are
    /// starts only. A trim still needs continuation and solved ends.
    fn cusp_caps(&self) -> Vec<Seam> {
        if self.turns() {
            return vec![];
        }
        crate::util::par::indices(self.edges.len(), |i| {
            let mut seeds = Vec::new();
            let id = self.edges[i];
            let e = self.tool.edge(id);
            let EdgeCurve::Curve(c) = &e.curve else {
                return seeds;
            };
            let sides = self.tool.edge_uses(id);
            if sides.len() != 2 {
                return seeds;
            }
            for fraction in [0.5, 0.1, 0.9, 0.01, 0.99] {
                let u = e.t[0] + fraction * (e.t[1] - e.t[0]);
                let (p, du) = c.d1(u);
                let witness = |k: usize| {
                    let s = &sides[k];
                    let f = self.tool.face(s.face);
                    let coedge = &f.loops[s.lp][s.at];
                    let uv = coedge.pcurve.at(u, e, &f.surface, self.tool.vertices());
                    let n = f.surface.normal(uv)?;
                    Some((
                        scale(n, if f.reversed { -1. } else { 1. }),
                        uv,
                        coedge.reversed,
                    ))
                };
                let (Some(l), Some(r)) = (witness(0), witness(1)) else {
                    continue;
                };
                if dot(l.0, r.0) > -0.99 {
                    continue;
                }
                for (end, t) in self.span.into_iter().enumerate() {
                    let Ok(m) = self.path.at(t) else { continue };
                    let w = Twist::body(m).velocity(p);
                    let Some(n) = normalised(cross(du, w)) else {
                        continue;
                    };
                    let positive = dot(l.0, w) > 0.;
                    if positive == (dot(r.0, w) > 0.) {
                        continue;
                    }
                    let normal = m.vector(scale(n, if positive != l.2 { 1. } else { -1. }));
                    let edge = Hit {
                        generator: Edge(i),
                        args: [u, 0., t],
                        normal,
                        point: m.point(p),
                        distance: 0.,
                    };
                    let k = usize::from(positive != (end == 1));
                    let j = sides[k].face.index();
                    let (n, [a, b], _) = [l, r][k];
                    let cap = Hit {
                        generator: if end == 1 { End(j) } else { Start(j) },
                        normal: m.vector(n),
                        args: [a, b, t],
                        ..edge
                    };
                    if let Ok(Some(s)) = self.boundary([edge, cap], edge.point) {
                        seeds.push(s)
                    }
                }
            }
            seeds
        })
        .into_iter()
        .flatten()
        .collect()
    }
}

// A non-manifold source can split one line into several uses with
// distinct edge ids. Require identical endpoint ids and parameters
// and identical affine maps. Equal endpoints alone would identify
// opposite semicircles. Do not modify the source or weld by distance.
fn same_line(a: &crate::topo::Edge, b: &crate::topo::Edge) -> bool {
    let line = |e: &crate::topo::Edge| match e.curve {
        EdgeCurve::Curve(Curve::Line { p, d }) => Some((p, d)),
        _ => None,
    };
    a.v == b.v && a.t == b.t && line(a).is_some_and(|l| line(b) == Some(l))
}

impl Envelope<'_> {
    pub(super) fn material_coedge(&self, id: EdgeId, face: usize) -> Option<&Coedge> {
        let f = self.tool.faces().get(face)?;
        if let Some(s) = self
            .tool
            .edge_uses(id)
            .iter()
            .find(|s| s.face.index() == face)
        {
            return Some(&f.loops[s.lp][s.at]);
        }
        let e = self.tool.edge(id);
        if !matches!(e.curve, EdgeCurve::Curve(Curve::Line { .. })) {
            return None;
        }
        f.loops
            .iter()
            .flatten()
            .find(|c| same_line(e, self.tool.edge(c.edge)))
    }

    pub(super) fn rim_witness(&self, i: usize, u: f64, t: f64, m: Motion, p: V) -> Option<Hit> {
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let [l, r] = self.edge_flow(i, u, Twist::body(m), p)?;
        if !((l < 0. && r > 0.) || (l > 0. && r < 0.)) {
            return None;
        }
        let (_, d) = c.d1(u);
        let n = normalised(cross(m.vector(d), m.velocity(p)))?;
        Some(Hit {
            generator: Edge(i),
            normal: scale(n, l.signum()),
            point: m.point(p),
            args: [u, 0., t],
            distance: 0.,
        })
    }

    /// A cap may include an entire small face unseen in the initial
    /// sections. Try its material boundaries directly. Only emit starts
    /// for missing pairs of faces with two exposed sides.
    pub fn cap_seeds(&self, paths: &[Vec<Seam>]) -> Vec<Seam> {
        if self.turns() {
            return vec![];
        }
        use std::collections::{BTreeMap, BTreeSet};
        let pair = |mut p: [Generator; 2]| {
            p.sort();
            p
        };
        let known = paths
            .iter()
            .filter_map(|p| p.first())
            .map(|s| pair(s.sides.map(|h| h.generator)))
            .collect::<BTreeSet<_>>();
        let mut lines = BTreeMap::new();
        for &id in &self.edges {
            let e = self.tool.edge(id);
            if matches!(e.curve, EdgeCurve::Curve(Curve::Line { .. })) {
                lines.entry(e.v).or_insert_with(Vec::new).push(id);
            }
        }
        let mut out = self.cusp_caps();
        let seeds = crate::util::par::indices(self.edges.len(), |i| {
            let id = self.edges[i];
            let e = self.tool.edge(id);
            if matches!(e.curve, EdgeCurve::Degenerate) {
                return Vec::new();
            }
            let mut uses = self.tool.edge_uses(id).to_vec();
            for &other in lines.get(&e.v).into_iter().flatten() {
                if id != other && same_line(e, self.tool.edge(other)) {
                    if other < id {
                        return Vec::new();
                    }
                    uses.extend_from_slice(self.tool.edge_uses(other));
                }
            }
            let mut seeds = vec![];
            let u = 0.5 * (e.t[0] + e.t[1]);
            let p = e.point(u, self.tool.vertices());
            for (k, t) in self.span.into_iter().enumerate() {
                let Ok(m) = self.path.at(t) else { continue };
                let mut caps = vec![];
                for s in &uses {
                    let f = self.tool.face(s.face);
                    let uv = f.loops[s.lp][s.at]
                        .pcurve
                        .at(u, e, &f.surface, self.tool.vertices());
                    let Some(n) = f.surface.normal(uv) else {
                        continue;
                    };
                    let normal = scale(m.vector(n), if f.reversed { -1. } else { 1. });
                    if (dot(normal, m.velocity(p)) > 0.) != (k == 1) {
                        continue;
                    }
                    let j = s.face.index();
                    caps.push(Hit {
                        generator: if k == 0 { Start(j) } else { End(j) },
                        normal,
                        point: m.point(p),
                        args: [uv[0], uv[1], t],
                        distance: 0.,
                    });
                }
                // One retained incident cap leaves an unmatched coedge.
                // Its other side is the moving edge, with the orientation
                // fixed by the two one-sided speeds (CapSwitch.capBalance).
                // Keep the same source and visibility checks as a traced rim.
                if let [a] = caps.as_slice() {
                    if uses.len() == 2
                        && self.twins[i].is_none()
                        && !known.contains(&pair([a.generator, Edge(i)]))
                    {
                        if let Some(edge) = self.rim_witness(i, u, t, m, p) {
                            if let Ok(Some(s)) = self.boundary([edge, *a], a.point) {
                                seeds.push(s);
                            }
                        }
                    }
                }
                for (i, &a) in caps.iter().enumerate() {
                    for &b in &caps[..i] {
                        if known.contains(&pair([a.generator, b.generator])) {
                            continue;
                        }
                        if let Ok(Some(s)) = self.boundary([a, b], a.point) {
                            seeds.push(s)
                        }
                    }
                }
            }
            seeds
        });
        out.extend(seeds.into_iter().flatten());
        out
    }
}

// On a transverse line, each outward crossing adds one layer
// when traversed backwards. Refuse ambiguous simultaneous hits.
fn clear_suffix(hits: &[Hit], q: Hit, dir: V, tolerance: f64) -> bool {
    suffix(hits, q, dir, tolerance) == Some(0)
}

// How many layers are left over q by what lies beyond it.
fn suffix(hits: &[Hit], q: Hit, dir: V, tolerance: f64) -> Option<i32> {
    let mut depth = 0;
    for h in hits.iter().rev() {
        let delta = h.distance - q.distance;
        if delta < -tolerance {
            break;
        }
        if delta.abs() <= tolerance {
            if h.generator == q.generator
                && lag(q.args[2], h.args[2]).abs() < 1e-7
                && dot(q.normal, h.normal) > 0.
            {
                continue;
            }
            return None;
        }
        depth += if dot(h.normal, dir) > 0. { 1 } else { -1 };
        if depth < 0 {
            return None;
        }
    }
    Some(depth)
}

// Whether a section, as the pairs where it enters and leaves the sweep,
// passes its origin inside one with nothing nearer than `radius`.
fn buried(cut: &[Hit], d: V, radius: f64) -> bool {
    let next = cut.partition_point(|h| h.distance <= -radius);
    next > 0
        && dot(cut[next - 1].normal, d) < 0.
        && cut
            .get(next)
            .is_some_and(|h| h.distance >= radius && dot(h.normal, d) > 0.)
}

#[test]
fn positive_ray_distinguishes_repeated_visits() {
    let d = [1., 0., 0.];
    let visit = |distance: f64, time, sign| Hit {
        generator: Generator::Edge(0),
        point: scale(d, distance),
        normal: scale(d, sign),
        args: [0., 0., time],
        distance,
    };
    let q = visit(0., 0.2, 1.);
    let behind = visit(-0.003, 0.21, 1.);
    let enter = visit(0.002, 0.3, -1.);
    let leave = visit(0.004, 0.4, 1.);
    let clear = |hits: &[Hit]| clear_suffix(hits, q, d, 1e-7);
    assert!(clear(&[behind, q, enter, leave]));
    assert!(clear(&[behind, enter, leave]));
    assert!(!clear(&[behind, q, leave]));
    assert!(!clear(&[behind, q, enter]));
    assert!(!clear(&[q, visit(1e-9, 0.21, 1.)]));
    assert_eq!(suffix(&[behind, q, leave], q, d, 1e-7), Some(1));
    assert_eq!(suffix(&[behind, q, enter], q, d, 1e-7), None);
}

#[test]
fn a_section_is_buried_only_well_inside_the_sweep() {
    let d = [1., 0., 0.];
    let deep = |x: &[(f64, f64)]| {
        let cut = x.iter().map(|&(distance, sign)| Hit {
            generator: Generator::Edge(0),
            point: scale(d, distance),
            normal: scale(d, sign),
            args: [0.; 3],
            distance,
        });
        buried(&cut.collect::<Vec<_>>(), d, 0.1)
    };
    assert!(deep(&[(-3., -1.), (-2., 1.), (-1., -1.), (1., 1.)]));
    assert!(!deep(&[(-1., -1.), (0.05, 1.)]));
    assert!(!deep(&[(-0.05, -1.), (1., 1.)]));
    assert!(!deep(&[(-2., -1.), (-1., 1.), (1., -1.), (2., 1.)]));
    assert!(!deep(&[(1., -1.), (2., 1.)]));
    assert!(!deep(&[]));
}

// Split nonmanifold lines have independent edge records but the same
// material parameter. Keep separate incidences. At a given visit their
// degree contributions may cancel. Leave higher multiplicity alone.
pub(super) fn twin_lines(tool: &Brep, edges: &[EdgeId]) -> Vec<Option<usize>> {
    let mut lines = std::collections::BTreeMap::new();
    let mut twins = vec![None; edges.len()];
    for (i, &id) in edges.iter().enumerate() {
        let e = tool.edge(id);
        if matches!(e.curve, EdgeCurve::Curve(Curve::Line { .. })) {
            lines.entry(e.v).or_insert_with(Vec::new).push(i);
        }
    }
    for group in lines.values() {
        if let &[i, j] = group.as_slice() {
            if same_line(tool.edge(edges[i]), tool.edge(edges[j])) {
                twins[i] = Some(j);
                twins[j] = Some(i);
            }
        }
    }
    twins
}
