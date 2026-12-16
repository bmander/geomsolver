//! At a change from an edge sweep to smooth contact on one of its
//! incident faces the two normals coincide. Use the source coedge,
//! restricting g to (edge parameter, time), to get a regular system.
use super::*;

impl Envelope<'_> {
    /// The visible tangent join of an edge sheet and an incident smooth
    /// contact sheet. The first witness is always the edge's.
    pub fn join(&self, edge: Hit, face: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        let (Generator::Edge(i), Generator::Face(j)) = (edge.generator, face.generator) else {
            return Ok(None);
        };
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
        let mut u = edge.args[0];
        let mut t = 0.5 * (edge.args[2] + face.args[2]);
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
            if h.abs() < self.tol && g.abs() < self.tol * norm(n) {
                let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
                let gap = norm(sub(p, q));
                if gap > e.tol().max(crate::geom::tolerance(self.size)) {
                    return Ok(None);
                }
                let sides = [
                    Hit {
                        generator: edge.generator,
                        args: [u, 0., t],
                        normal,
                        point: x,
                        distance: 0.,
                    },
                    Hit {
                        generator: face.generator,
                        args: [a, b, t],
                        normal,
                        point: m.point(p),
                        distance: 0.,
                    },
                ];
                return self.visible_join(Seam {
                    kind: SeamKind::Tangent,
                    sides,
                    point: x,
                    tangent,
                });
            }
            u -= (h * gt - g * ht) / det;
            t -= (g * hu - h * gu) / det;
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
        }
        Ok(None)
    }
}
