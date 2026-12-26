use crate::util::fmath::Det;
use super::*;
impl Envelope<'_> {
    // For a rim moving at constant in-plane velocity v, its leading
    // and trailing points visit the centre at t - r/|v| and t + r/|v|.
    // Fix the leading source angle. Correct the other angle and both
    // times using the actual motion, then verify visibility.
    fn circle_return(&self, cycle: &[Seam]) -> Option<Seam> {
        let Generator::Edge(i) = cycle[0].sides[0].generator else {
            return None;
        };
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let crate::geom::Curve::Circle(f, r) = c else {
            return None;
        };
        let t = cycle.iter().map(|s| s.sides[0].args[2]).sum::<f64>() / cycle.len() as f64;
        let m = self.path.at(t).ok()?;
        let w = Twist::body(m).velocity(f.o);
        let v = sub(w, scale(f.z, dot(f.z, w)));
        if norm(v) <= 1e-10 * norm(w) {
            return None;
        }
        let a = solve::unwrap_edge(e, dot(v, f.y).datan2(dot(v, f.x)));
        let dt = r / norm(v);
        let mut b = a + std::f64::consts::PI;
        let mut t0 = t - dt;
        let mut t1 = t + dt;
        for _ in 0..12 {
            let at = |u, t| {
                if !(self.span[0]..=self.span[1]).contains(&t) {
                    return None;
                }
                let m = self.path.at(t).ok()?;
                let (x, d) = c.d1(u);
                Some((
                    m.point(x),
                    m.vector(d),
                    m.vector(Twist::body(m).velocity(x)),
                ))
            };
            let (p, du, x) = at(a, t0)?;
            let (q, dv, y) = at(b, t1)?;
            let h = sub(p, q);
            let det = dot(x, cross(y, dv));
            if !(t1 > t0 && det.abs() > 1e-10 * norm(x) * norm(y) * norm(dv)) {
                return None;
            }
            if norm(h) < self.tol {
                let hit = |u, t, p, d, v| {
                    let u = solve::unwrap_edge(e, u);
                    let m = self.path.at(t).ok()?;
                    let [l, r] = self.edge_flow(i, u, Twist::body(m), c.point(u))?;

                    if l * r >= 0. {
                        return None;
                    }
                    Some(Hit {
                        generator: Generator::Edge(i),
                        args: [u, 0., t],
                        point: p,
                        normal: scale(normalised(cross(d, v))?, l.signum()),
                        distance: 0.,
                    })
                };
                let sides = [hit(a, t0, p, du, x)?, hit(b, t1, q, dv, y)?];
                return self.intersect(sides, p).ok()?;
            }
            t0 -= dot(h, cross(y, dv)) / det;
            t1 += dot(h, cross(dv, x)) / det;
            b += dot(h, cross(x, y)) / det;
        }
        None
    }
}

impl Envelope<'_> {
    /// Recover an exposed double visit inside a closed circular contact.
    /// The two ends must refine to distinct pinches on this very contact
    /// circuit and partition it into complementary intervals.
    pub fn complete_circles(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        if paths.len() != net.ends.len() {
            return Err(KernelError::failed("incompatible trim network"));
        }
        for arc in 0..paths.len() {
            let [Some(v), Some(w)] = net.ends[arc] else {
                continue;
            };
            if v != w
                || net.vertices[v].1.len() != 2
                || !net.vertices[v].1.iter().all(|u| u.arc == arc)
            {
                continue;
            }
            let ring = &paths[arc];
            if ring.len() < 3
                || ring[0].kind != SeamKind::Tangent
                || self.circuit_end(ring) != Some(ring.len() - 1)
            {
                continue;
            }
            let Some(seed) = self.circle_return(ring) else {
                continue;
            };
            let generator = seed.sides[0].generator;
            if paths.iter().any(|p| {
                p[0].sides.iter().all(|h| h.generator == generator)
                    && p.iter()
                        .any(|s| norm(sub(s.point, seed.point)) < self.size * 0.005)
            }) {
                continue;
            }
            let Generator::Edge(i) = generator else {
                continue;
            };
            let EdgeCurve::Curve(crate::geom::Curve::Circle(_, radius)) =
                &self.tool.edge(self.edges[i]).curve
            else {
                continue;
            };
            let Some(visit) = self.trace_return(seed, *radius) else {
                continue;
            };
            let mut local = vec![ring.clone(), visit];
            let Some(part) = self
                .sew(&local, radius * 0.01)
                .ok()
                .and_then(|n| self.split_circuits(&mut local, n).ok())
            else {
                continue;
            };
            if local.len() != 3
                || part.vertices.len() != 2
                || part.vertices.iter().any(|(_, fan)| fan.len() != 3)
                || part.wires.len() != 3
                || !part.wires.iter().all(|w| w.closed && w.uses.len() == 2)
            {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.swap_remove(v);
            let ids = [arc, paths.len(), paths.len() + 1];
            for (j, mut fan) in part.vertices {
                for u in &mut fan {
                    u.arc = ids[u.arc]
                }
                vertices.push((j, fan))
            }
            let mut parts = local.into_iter();
            let old = std::mem::replace(&mut paths[arc], parts.next().unwrap());
            paths.extend(parts);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next;
            } else {
                paths.truncate(ids[1]);
                paths[arc] = old;
            }
        }
        Ok(net)
    }

    fn trace_return(&self, seed: Seam, r: f64) -> Option<Vec<Seam>> {
        let mut path = vec![seed];
        for sign in [-1., 1.] {
            let mut s = seed;
            let mut step = r * 0.1;
            for _ in 0..256 {
                match self.advance(s, sign * step) {
                    Ok(Some(next)) => {
                        s = next;
                        path.push(s);
                    }
                    _ if step > r * 1e-4 => step *= 0.5,
                    _ => break,
                }
            }
            self.pinch(s, r * 0.01)?;
            if sign < 0. {
                path.reverse()
            }
        }
        Some(path)
    }
}
