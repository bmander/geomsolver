use super::*;
use index::Seed;
use Generator::*;

fn derivatives(s: &Surface, [u, v]: Uv) -> Option<[V; 6]> {
    if let Surface::BSpline(_, net) = s {
        return Some(net.d2(u, v));
    }
    let (p, a, b) = s.d1([u, v]);
    let zero = [0.; 3];
    let z = s.frame().z;
    let (aa, ab, bb) = match s {
        Surface::Plane(_) => (zero, zero, zero),
        Surface::Cylinder(..) => (cross(z, a), zero, zero),
        Surface::Cone(..) => (cross(z, a), cross(z, b), zero),
        Surface::Extrusion(_, c) => (c.d2(u).2, zero, zero),
        Surface::Sphere(f, _) => (cross(z, a), cross(z, b), sub(f.o, p)),
        Surface::Torus(f, r, _) => (
            cross(z, a),
            cross(z, b),
            sub(
                add(
                    f.o,
                    scale(add(scale(f.x, u.cos()), scale(f.y, u.sin())), *r),
                ),
                p,
            ),
        ),
        _ => return None,
    };
    Some([p, a, b, aa, ab, bb])
}

impl Envelope<'_> {
    pub(super) fn edge_flow(&self, i: usize, u: f64, w: Twist, p: V) -> Option<[f64; 2]> {
        let id = self.edges[i];
        let mut speed = [0.; 2];
        let vel = w.velocity(p);
        for side in self.tool.edge_uses(id) {
            let f = self.tool.face(side.face);
            let c = &f.loops[side.lp][side.at];
            let uv = c
                .pcurve
                .at(u, self.tool.edge(id), &f.surface, self.tool.vertices());
            speed[usize::from(c.reversed)] =
                dot(f.surface.normal(uv)?, vel) * if f.reversed { -1. } else { 1. };
        }
        Some(speed)
    }

    pub(super) fn contact(&self, i: usize, params: V, m: Motion) -> Option<(V, V, V, V, V)> {
        let [u, v, t] = params;
        let f = &self.tool.faces()[i];
        let [p, a, b, aa, ab, bb] = derivatives(&f.surface, [u, v])?;
        let w = Twist::body(m);
        let vel = w.velocity(p);
        let n = cross(a, b);
        let du = dot(add(cross(aa, b), cross(a, ab)), vel) + dot(n, cross(w.omega, a));
        let dv = dot(add(cross(ab, b), cross(a, bb)), vel) + dot(n, cross(w.omega, b));
        let dt = dot(n, self.path.body_velocity_rate(t, p)?);
        Some((p, a, b, vel, [du, dv, dt]))
    }

    pub(super) fn solve(&self, seed: &Seed, line: Line, mut x: V) -> Option<Hit> {
        let size = sub(seed.hi, seed.lo);
        for _ in 0..22 {
            let [u, v, t] = x;
            let m = self.path.at(t).ok()?;
            let edge = matches!(seed.g, Edge(_) | Knot(..));
            let (p, a, b, w, grad) = match seed.g {
                Face(i) => self.contact(i, x, m)?,
                Knot(i, k, bits) => {
                    let c = f64::from_bits(bits);
                    let uv = if k == 0 { [c, u] } else { [u, c] };
                    let (p, a, b) = self.tool.faces()[i].surface.d1(uv);
                    (
                        p,
                        if k == 0 { b } else { a },
                        Twist::body(m).velocity(p),
                        [0.; 3],
                        [0.; 3],
                    )
                }
                Edge(i) => {
                    let e = self.tool.edge(self.edges[i]);
                    let EdgeCurve::Curve(c) = &e.curve else {
                        return None;
                    };
                    let (p, a) = c.d1(u);
                    (p, a, Twist::body(m).velocity(p), [0.; 3], [0.; 3])
                }
                Start(i) | End(i) => {
                    let (p, a, b) = self.tool.faces()[i].surface.d1([u, v]);
                    (p, a, b, [0.; 3], [0.; 3])
                }
            };
            let point = m.point(p);
            let diff = sub(point, line.origin);
            let n = cross(a, b);
            let residual = [dot(line.x, diff), dot(line.y, diff), dot(n, w)];
            let row = |d| {
                [
                    dot(d, m.vector(a)),
                    dot(d, m.vector(b)),
                    dot(d, m.vector(w)),
                ]
            };
            let mat = [
                row(line.x),
                row(line.y),
                if matches!(seed.g, Face(_)) {
                    grad
                } else {
                    [0., 0., 1.]
                },
            ];
            let det = dot(mat[0], cross(mat[1], mat[2]));
            if det == 0. || !det.is_finite() {
                return None;
            }
            let change = scale(
                add(
                    add(
                        scale(cross(mat[1], mat[2]), residual[0]),
                        scale(cross(mat[2], mat[0]), residual[1]),
                    ),
                    scale(cross(mat[0], mat[1]), residual[2]),
                ),
                1. / det,
            );
            if residual[0].abs() + residual[1].abs() < self.tol
                && residual[2].abs() < self.tol * norm(n)
            {
                let normal = match seed.g {
                    Edge(i) => {
                        let [l, r] = self.edge_flow(i, u, Twist::body(m), p)?;
                        if (l > 0.) == (r > 0.) {
                            return None;
                        }
                        scale(n, if l > 0. { 1. } else { -1. })
                    }
                    Knot(i, k, bits) => {
                        let f = &self.tool.faces()[i];
                        let c = f64::from_bits(bits);
                        let uv = |z| if k == 0 { [z, u] } else { [u, z] };
                        if !self.domains[i].contains(self.tool, i, uv(c)) {
                            return None;
                        }
                        let left = dot(f.surface.normal(uv(c.next_down()))?, b);
                        let right = dot(f.surface.normal(uv(c.next_up()))?, b);
                        if (left > 0.) == (right > 0.) {
                            return None;
                        }
                        scale(n, if (left > 0.) == (k == 0) { 1. } else { -1. })
                    }
                    Face(i) | Start(i) | End(i) => {
                        let f = &self.tool.faces()[i];
                        let out = if f.reversed { -1. } else { 1. };
                        let normal = scale(n, out);
                        if let Surface::BSpline(_, net) = &f.surface {
                            let [[l, r], [a, b]] = net.domain();
                            if !(l <= u && u <= r && a <= v && v <= b) {
                                return None;
                            }
                        }
                        if !self.domains[i].contains(self.tool, i, [u, v]) {
                            return None;
                        }
                        if matches!(seed.g, Face(_)) {
                            let jac = dot(n, n);
                            let alpha = dot(cross(w, b), n) / jac;
                            let beta = dot(cross(a, w), n) / jac;
                            let fold = out * (alpha * grad[0] + beta * grad[1] - grad[2]);
                            if fold == 0. {
                                return None;
                            }
                            scale(normal, fold.signum())
                        } else {
                            let speed = dot(normal, Twist::body(m).velocity(p));
                            if matches!(seed.g, Start(_)) == (speed > 0.) {
                                return None;
                            }
                            normal
                        }
                    }
                };
                return Some(Hit {
                    generator: seed.g,
                    point,
                    args: x,
                    distance: dot(diff, line.dir),
                    normal: normalised(m.vector(normal))?,
                });
            }
            let delta = if edge {
                [change[0], 0., change[1]]
            } else {
                change
            };
            let prior = x;
            for k in 0..3 {
                if size[k] == 0. {
                    continue;
                }
                x[k] -= delta[k];
                if !x[k].is_finite()
                    || x[k] < seed.lo[k] - size[k] * 0.75
                    || x[k] > seed.hi[k] + size[k] * 0.75
                {
                    return None;
                }
            }
            x[2] = x[2].clamp(self.span[0], self.span[1]);
            if let Edge(i) = seed.g {
                let [lo, hi] = self.tool.edge(self.edges[i]).t;
                x[0] = x[0].clamp(lo, hi);
            }
            if x == prior {
                return None;
            }
        }
        None
    }
}
