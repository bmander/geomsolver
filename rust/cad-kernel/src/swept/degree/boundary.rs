//! One-dimensional source boundaries. Retain both parameter witnesses
//! from the same material vertex or coedge.
use super::*;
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
    let mut u = (0..=12)
        .map(|i| a + (b - a) * (i as f64 / 12.))
        .min_by(|x, y| cost(*x).total_cmp(&cost(*y)))?;
    let mut d = cost(u);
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
    Some((u, d))
}

impl Envelope<'_> {
    /// Project a nearby point to a shared vertex trajectory or to a
    /// shared edge at the beginning or end of the motion.
    pub fn boundary(&self, mut sides: [Hit; 2], p: V) -> Result<Option<Seam>, KernelError> {
        let [a, b] = sides.map(|s| s.generator);
        if a == b {
            return Ok(None);
        }
        let mut axis = None;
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
                let mut t = 0.5 * (sides[0].args[2] + sides[1].args[2]);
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
                    if !(self.span[0]..=self.span[1]).contains(&t) {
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
                                if !self
                                    .tool
                                    .edge_uses(c.edge)
                                    .iter()
                                    .any(|s| s.face.index() == j)
                                {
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
                                    let Some(side) = self
                                        .tool
                                        .edge_uses(id)
                                        .iter()
                                        .find(|s| s.face.index() == i)
                                    else {
                                        return Ok(None);
                                    };
                                    let f = self.tool.face(side.face);
                                    let uv = f.loops[side.lp][side.at].pcurve.at(
                                        u,
                                        e,
                                        &f.surface,
                                        self.tool.vertices(),
                                    );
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
        if gap > crate::geom::tolerance(self.size) {
            return Ok(None);
        }
        self.visible_join(Seam {
            kind: SeamKind::Boundary,
            sides,
            point,
            tangent,
        })
    }

    // The common trim can be excluded from both open charts. Check
    // the two branch identities on opposite sides of the trim.
    pub(super) fn visible_join(&self, seam: Seam) -> Result<Option<Seam>, KernelError> {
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
        let floor = (self.tol * 5000.).max(gap * 6.);
        let initial = (self.tol * 2e6).max(gap * 16.);
        let mut eps = initial;
        for _ in 0..3 {
            let across = scale(cross(d, tangent), eps);
            let mut masks = [0u8; 2];
            let mut turn = false;
            for (k, x) in [sub(point, across), add(point, across)]
                .into_iter()
                .enumerate()
            {
                for hit in self.probe_from(x, d, tangent, &sides)? {
                    for (i, side) in sides.iter().enumerate() {
                        if hit.generator != side.generator || hit.distance.abs() >= 10. * eps {
                            continue;
                        }
                        if dot(hit.normal, side.normal) > 0.999
                            && (hit.args[2] - side.args[2]).abs()
                                < (self.span[1] - self.span[0]) * 1e-3
                        {
                            masks[k] |= 1 << i;
                        } else if dot(hit.normal, side.normal) > 0. {
                            turn = true;
                        }
                    }
                }
            }
            if matches!(masks, [1, 2] | [2, 1]) {
                return Ok(Some(seam));
            }
            // A transverse section can already have passed the next
            // crease. A missing witness on one side needs the same
            // refinement as a matched witness with a rotated normal.
            let thin = masks.contains(&0) && masks != [0, 0];
            if eps <= floor || !(turn || thin) {
                break;
            }
            eps = (eps * 0.04).max(floor);
        }
        Ok(None)
    }

    // A remote degeneracy can invalidate a section. Tilting it along
    // the seam preserves the projected side and both normal signs.
    pub(super) fn probe(&self, p: V, d: V, tangent: V) -> Result<Vec<Hit>, KernelError> {
        self.probe_from(p, d, tangent, &[])
    }
    fn probe_from(&self, p: V, d: V, tangent: V, sides: &[Hit]) -> Result<Vec<Hit>, KernelError> {
        for k in [0., 0.27, -0.49] {
            let dir = add(d, scale(tangent, k));
            let mut hits = self.search(p, dir, 1)?;
            // A section through a narrow cap near its own coedge can
            // miss the cap when started at the center of a spline span.
            // Retry the known local branch before tilting the whole cut.
            let line =
                Line::new(p, dir).ok_or_else(|| KernelError::failed("invalid trim probe"))?;
            // Limit Newton restarts to a local search band. Acceptance
            // still requires both independent visibility masks.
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
            if let Some(cut) = self.trim(&hits, dir) {
                return Ok(cut);
            }
        }
        self.section(p, d)
    }
}
