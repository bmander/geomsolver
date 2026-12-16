//! At a change from an edge sweep to smooth contact on one of its
//! incident faces the two normals coincide. Use the source coedge,
//! restricting g to (edge parameter, time), to get a regular system.
use super::*;

impl Envelope<'_> {
    /// The visible tangent join of an edge sheet and an incident smooth
    /// contact sheet. The first witness is always the edge's.
    pub fn join(&self, edge: Hit, face: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        self.join_in(edge, face, through, f64::INFINITY)
    }

    pub(super) fn join_in(
        &self,
        edge: Hit,
        face: Hit,
        through: V,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        let (Generator::Edge(i), Generator::Face(j)) = (edge.generator, face.generator) else {
            return Ok(None);
        };
        let Some(s) = self.restrict_contact(
            i,
            edge.args[0],
            0.5 * (edge.args[2] + face.args[2]),
            j,
            None,
            through,
        )?
        else {
            return Ok(None);
        };
        self.visible_join_in(s, width)
    }

    /// Continue smooth contact across the coedge of two adjacent faces.
    /// The contact equation restricted to that edge is regular even
    /// when the two incident normal fields coincide along the join.
    pub fn smooth(&self, [a, b]: [Hit; 2], through: V) -> Result<Option<Seam>, KernelError> {
        let (Generator::Face(j), Generator::Face(k)) = (a.generator, b.generator) else {
            return Ok(None);
        };
        let Some(f) = self.tool.faces().get(j) else {
            return Ok(None);
        };
        if j == k {
            return Ok(None);
        }
        let t = 0.5 * (a.args[2] + b.args[2]);
        let mut best = None;
        let mut distance = f64::INFINITY;
        for c in f.loops.iter().flatten() {
            let e = self.tool.edge(c.edge);
            if !self
                .tool
                .edge_uses(c.edge)
                .iter()
                .any(|s| s.face.index() == k)
            {
                continue;
            }

            let q = self.path.at(t)?.inverse().point(through);
            let Some((u, _)) = boundary::nearest(e, q) else {
                continue;
            };
            if let Some(s) = self.restrict_contact(c.edge.index(), u, t, j, Some(k), through)? {
                let Some(s) = self.visible_join(s)? else {
                    continue;
                };
                let d = norm(sub(s.point, through));
                if d < distance {
                    best = Some(s);
                    distance = d
                }
            }
        }
        Ok(best)
    }

    pub(super) fn restrict_contact(
        &self,
        i: usize,
        mut u: f64,
        mut t: f64,
        j: usize,
        other: Option<usize>,
        through: V,
    ) -> Result<Option<Seam>, KernelError> {
        let Some(&id) = self.edges.get(i) else {
            return Ok(None);
        };
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return Ok(None);
        };
        let Some(side) = self.tool.edge_uses(id).iter().find(|s| s.face.index() == j) else {
            return Ok(None);
        };
        let f = self.tool.face(side.face);
        let pc = &f.loops[side.lp][side.at].pcurve;

        let mut axis = None;
        for _ in 0..16 {
            if !(e.t[0]..=e.t[1]).contains(&u) || !(self.span[0]..=self.span[1]).contains(&t) {
                return Ok(None);
            }
            let m = self.path.at(t)?;
            let [a, b] = pc.at(u, e, &f.surface, self.tool.vertices());
            let [da, db] = pc.derivative(u, e, &f.surface, self.tool.vertices());
            let Some((p, fu, fv, w, [ga, gb, gt])) = self.contact(j, [a, b, t], m) else {
                return Ok(None);
            };
            let n = cross(fu, fv);
            let g = dot(n, w);
            let gu = ga * da + gb * db;
            let (q, qu) = c.d1(u);
            let x = m.point(q);
            let xu = m.vector(qu);
            let xt = m.vector(Twist::body(m).velocity(q));
            let Some(tangent) = normalised(sub(scale(xu, gt), scale(xt, gu))) else {
                return Ok(None);
            };
            let d = *axis.get_or_insert(tangent);
            let h = dot(sub(x, through), d);
            let hu = dot(xu, d);
            let ht = dot(xt, d);
            let det = hu * gt - ht * gu;
            if !det.is_finite() || det == 0. {
                return Ok(None);
            }
            let du = (h * gt - g * ht) / det;
            let dt = (g * hu - h * gu) / det;
            // g/|n| is speed, not distance. Near short spline spans
            // its last digits can oscillate even after convergence.
            // Bound both contributions to the spatial Newton step
            // separately and require an independent angular check.
            let small_step = other.is_some()
                && g.abs() < 1e-10 * norm(n) * norm(w)
                && du.abs() * norm(xu) + dt.abs() * norm(xt)
                    < crate::geom::tolerance(self.size) * 0.01;
            if h.abs() < self.tol && (g.abs() < self.tol * norm(n) || small_step) {
                let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
                let gap = norm(sub(p, q));
                if gap > e.tol().max(self.source_threshold()) {
                    return Ok(None);
                }
                let mut sides = [
                    Hit {
                        generator: Generator::Edge(i),
                        args: [u, 0., t],
                        normal,
                        point: x,
                        distance: 0.,
                    },
                    Hit {
                        generator: Generator::Face(j),
                        args: [a, b, t],
                        normal,
                        point: m.point(p),
                        distance: 0.,
                    },
                ];
                let kind = if let Some(k) = other {
                    let Some(side) = self.tool.edge_uses(id).iter().find(|s| s.face.index() == k)
                    else {
                        return Ok(None);
                    };
                    let f = self.tool.face(side.face);
                    let [l, r] =
                        f.loops[side.lp][side.at]
                            .pcurve
                            .at(u, e, &f.surface, self.tool.vertices());
                    let (p, du, dv) = f.surface.d1([l, r]);
                    let Some(n) = normalised(cross(du, dv)) else {
                        return Ok(None);
                    };
                    let w = Twist::body(m).velocity(p);
                    let second = scale(m.vector(n), if f.reversed { -1. } else { 1. });
                    if norm(sub(second, normal)) > 1e-6
                        || dot(n, w).abs() > 1e-6 * norm(w)
                        || norm(sub(p, q)) > e.tol().max(self.source_threshold())
                    {
                        return Ok(None);
                    }
                    sides[0] = sides[1];
                    sides[1] = Hit {
                        generator: Generator::Face(k),
                        args: [l, r, t],
                        normal: second,
                        point: m.point(p),
                        distance: 0.,
                    };
                    SeamKind::Smooth
                } else {
                    SeamKind::Tangent
                };
                return Ok(Some(Seam {
                    kind,
                    sides,
                    point: x,
                    tangent,
                }));
            }
            u = solve::unwrap_edge(e, u - du);
            t -= dt;
        }
        Ok(None)
    }

    /// Smooth contact at the start or end of a sweep. Fix time and
    /// continue the zero of the contact function in the source face.
    pub fn cap_contact(&self, cap: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        let (j, t) = match cap.generator {
            Generator::Start(i) => (i, self.span[0]),
            Generator::End(i) => (i, self.span[1]),
            _ => return Ok(None),
        };
        let Some(f) = self.tool.faces().get(j) else {
            return Ok(None);
        };
        let m = self.path.at(t)?;
        let [mut u, mut v, _] = cap.args;
        let mut axis = None;
        for _ in 0..16 {
            let dom = &self.domains[j];
            if !(dom.lo[0]..=dom.hi[0]).contains(&u) || !(dom.lo[1]..=dom.hi[1]).contains(&v) {
                return Ok(None);
            }
            let Some((p, fu, fv, w, [gu, gv, _])) = self.contact(j, [u, v, t], m) else {
                return Ok(None);
            };
            let n = cross(fu, fv);
            let g = dot(n, w);
            let x = m.point(p);
            let Some(tangent) = normalised(m.vector(sub(scale(fu, gv), scale(fv, gu)))) else {
                return Ok(None);
            };
            let d = *axis.get_or_insert(tangent);
            let h = dot(sub(x, through), d);
            let hu = dot(m.vector(fu), d);
            let hv = dot(m.vector(fv), d);
            let det = hu * gv - hv * gu;
            if !det.is_finite() || det == 0. {
                return Ok(None);
            }
            if h.abs() < self.tol && g.abs() < self.tol * norm(n) {
                if !dom.contains(self.tool, j, [u, v]) {
                    return Ok(None);
                }
                let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
                let a = Hit {
                    generator: cap.generator,
                    normal,
                    args: [u, v, t],
                    point: x,
                    distance: 0.,
                };
                let b = Hit {
                    generator: Generator::Face(j),
                    ..a
                };
                return self.visible_join(Seam {
                    kind: SeamKind::Cap,
                    sides: [a, b],
                    point: x,
                    tangent,
                });
            }
            u -= (h * gv - g * hv) / det;
            v -= (g * hu - h * gu) / det;
            let mut args = [u, v, t];
            self.unwrap_face(j, &mut args);
            [u, v, _] = args;
        }
        Ok(None)
    }
}

impl Envelope<'_> {
    /// First completed circuit of a regular contact on a closed
    /// source edge. A winding brackets a return. Correct in the
    /// section through the start and verify both source visits.
    /// Keep path[..n] and append path[0] for a single closed trace.
    pub fn circuit_end(&self, path: &[Seam]) -> Option<usize> {
        let &first = path.first()?;
        let Generator::Edge(i) = first.sides[0].generator else {
            return None;
        };
        let e = self.tool.edge(*self.edges.get(i)?);
        if first.kind != SeamKind::Tangent || !e.closed() {
            return None;
        }
        let period = e.t[1] - e.t[0];
        let mut winding = 0.;
        for (k, pair) in path.windows(2).enumerate() {
            let (a, b) = (pair[0], pair[1]);
            if b.kind != first.kind
                || b.sides.map(|h| h.generator) != first.sides.map(|h| h.generator)
            {
                return None;
            }
            let step = (b.sides[0].args[0] - a.sides[0].args[0]) / period;
            let d = step - step.round();
            if d.abs() > 0.25 || winding * d < 0. {
                return None;
            }
            winding += d;
            if winding.abs() < 1. - 1e-12 {
                continue;
            }
            let seed = if norm(sub(a.point, first.point)) < norm(sub(b.point, first.point)) {
                a
            } else {
                b
            };
            let back = self
                .join(seed.sides[0], seed.sides[1], first.point)
                .ok()??;
            if norm(sub(back.point, first.point)) > self.tol * 20.
                || dot(back.tangent, first.tangent) < 0.999999
                || back.sides.iter().zip(first.sides).any(|(h, q)| {
                    (h.args[2] - q.args[2]).abs() > 1e-9 * (self.span[1] - self.span[0])
                        || norm(sub(h.point, q.point)) > self.tol * 20.
                })
            {
                return None;
            }
            let drop = usize::from(norm(sub(a.point, first.point)) <= self.tol * 20.);
            return Some(k + 1 - drop);
        }
        None
    }
}
