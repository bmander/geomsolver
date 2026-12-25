//! Angular chart of a regular traced edge. The stored edge parameter
//! labels the march and is never differentiated. See TraceDerivatives.lean.
use super::*;
use crate::{
    enclose::{frame_at, frame_dir, frame_dir_local},
    geom::{Frame, Traced},
    jets::{Coef, S, S3},
};

enum CutBy<'a> {
    Cylinder(&'a Frame, f64, bool),
    Sheet(&'a Surface, Arc<TraceCover>),
}

pub(in super::super) struct Trace<'a> {
    frame: &'a Frame,
    radius: f64,
    cut: CutBy<'a>,
    pub(in super::super) sign: f64,
    pub(in super::super) cylinder: usize,
    pub(in super::super) span: Span,
}

struct Jet {
    p: I3,
    d: I3,
    dd: I3,
}

fn strict(x: Iv) -> Option<bool> {
    (!x.has_zero()).then(|| x.lo() > 0.)
}

// A nonzero radial slope makes the angle on the first cylinder
// a local coordinate. On a connected regular arc its direction
// cannot change. Check every piece, never a measured trace bound.
fn branch(tr: &Traced, span: Span, f: &Frame, g: &Frame) -> Option<bool> {
    let [a, b, _] = frame_dir_local(g, c3(f.z));
    let mut sign = None;
    let mut todo = vec![(span, 0)];
    while let Some((r, depth)) = todo.pop() {
        let q = tr.enclose([r]);
        let [x, y, _] = frame_local(g, q.at);
        if let Some(s) = strict(x * a + y * b).filter(|_| q.proved) {
            if sign.is_some_and(|prev| prev != s) {
                return None;
            }
            sign = Some(s);
        } else {
            let m = iv(r).mid();
            if depth >= 9 || !(r[0] < m && m < r[1]) {
                return None;
            }
            todo.extend([([r[0], m], depth + 1), ([m, r[1]], depth + 1)]);
        }
    }
    sign
}

impl<'e, 'a> SectionIndex<'e, 'a> {
    pub(in super::super) fn angular_trace(&self, side: &Coedge) -> Option<Trace<'a>> {
        if !matches!(side.pcurve, Pcurve::Inverse { .. }) {
            return None;
        }
        let tool = self.env.tool;
        let edge = tool.edge(side.edge);
        let EdgeCurve::Curve(Curve::Traced(tr)) = &edge.curve else {
            return None;
        };
        // Prefer the cylinder with the larger lifted angular extent.
        let mut options = Vec::new();
        for usage in tool.edge_uses(side.edge) {
            let face = tool.face(usage.face);
            let Surface::Cylinder(f, r) = &face.surface else {
                continue;
            };
            let c = &face.loops[usage.lp][usage.at];
            let Pcurve::Inverse { a, b } = c.pcurve else {
                continue;
            };
            let other = if tr.a == face.surface {
                &tr.b
            } else if tr.b == face.surface {
                &tr.a
            } else {
                continue;
            };
            if *r > 0. {
                options.push((
                    (b[0] - a[0]).abs(),
                    usage.face.index(),
                    c,
                    f,
                    *r,
                    other,
                    a[0],
                    b[0],
                ));
            }
        }
        options.sort_by(|a, b| b.0.total_cmp(&a.0));
        options
            .into_iter()
            .find_map(|(_, i, c, f, r, other, a, b)| {
                let endpoint = |k: usize, reference: f64| {
                    let v = tool.vertex(edge.v[k]);
                    let tol =
                        Iv::point(self.env.source_threshold().max(edge.tol())) + Iv::point(v.tol());
                    let [x, y, _] =
                        frame_local(f, c3(v.p).map(|q| q + Iv::new(-tol.hi(), tol.hi())));
                    angle(x, y, Iv::point(reference))
                };
                let start = endpoint(0, a)?;
                let end = endpoint(1, b)?;
                let forward = strict(end - start)?;
                let cut = match other {
                    Surface::Cylinder(g, rho) if *rho > 0. => {
                        CutBy::Cylinder(g, *rho, branch(tr, edge.t, f, g)?)
                    }
                    Surface::BSpline(..) if one_turn(self.anchor(edge, f), a, b)? == forward => {
                        CutBy::Sheet(other, self.trace_cover(i, c)?)
                    }
                    _ => return None,
                };
                let sign = if forward { 1. } else { -1. };
                let span = start.hull(end).times(sign).bounds()?;
                Some(Trace {
                    frame: f,
                    cylinder: i,
                    radius: r,
                    cut,
                    sign,
                    span,
                })
            })
    }

    pub(in super::super) fn trace_range(
        &self,
        trace: &Trace,
        i: usize,
        side: &Coedge,
        r: Span,
    ) -> Option<(UvBox, I3, I3)> {
        let q = trace.jet(iv(r), false)?;
        let edge = self.env.tool.edge(side.edge);
        let face = &self.env.tool.faces()[i].surface;
        let uv = match face {
            Surface::Cylinder(f, _) => {
                let [x, y, z] = frame_local(f, q.p);
                let Pcurve::Inverse { a, b } = side.pcurve else {
                    return None;
                };
                let u = if i == trace.cylinder {
                    iv(r).times(trace.sign)
                } else {
                    angle(x, y, Iv::new(a[0], b[0]))?
                };
                [u, z]
            }
            Surface::BSpline(..) => {
                let tol = self.env.source_threshold().max(edge.tol());
                self.sheet(i)?
                    .inverse(face, q.p.map(|x| x + Iv::new(-tol, tol)))?
            }
            _ => return None,
        };
        Some((uv, q.p, q.d))
    }
}

impl Trace<'_> {
    fn jet(&self, r: Iv, bend: bool) -> Option<Jet> {
        let (s, c) = r.times(self.sign).sin_cos();
        let x = c.times(self.radius);
        let y = s.times(self.radius);
        let dx = (-y).times(self.sign);
        let dy = x.times(self.sign);
        let f = self.frame;
        let z = Iv::point(0.);
        let base = frame_at(f, [x, y, z]);
        let tangent = frame_dir(f, [dx, dy, z]);
        let acc = frame_dir(f, [-x, -y, z]);
        let axis = c3(f.z);
        let (h, dh, ddh) = match &self.cut {
            CutBy::Cylinder(g, rho, positive) => {
                let [a, b, _] = frame_dir_local(g, axis);
                let [u, v, _] = frame_local(g, base);
                let aa = a.square() + b.square();
                let bb = a * u + b * v;
                let cc = u.square() + v.square() - Iv::point(*rho).square();
                let disc = bb.square() - aa * cc;
                if aa.lo() <= 0. || disc.lo() <= 0. {
                    return None;
                }
                let pivot = if *positive { disc.sqrt() } else { -disc.sqrt() };
                let h = (pivot - bb) / aa;
                let (x, y) = (u + a * h, v + b * h);
                let [du, dv, _] = frame_dir_local(g, tangent);
                let [pu, pv, _] = frame_dir_local(g, acc);
                let d = -(x * du + y * dv) / pivot;
                let dd = -(x * pu + y * pv + (du + a * d).square() + (dv + b * d).square()) / pivot;
                (h, d, dd)
            }
            CutBy::Sheet(sheet, cover) => {
                // A full turn gives existence at each azimuth. Enclose
                // every foot before checking radial injectivity on the hull.
                let mut hull: Option<UvBox> = None;
                for &(uv, p) in &cover.0 {
                    if [x, y]
                        .iter()
                        .enumerate()
                        .any(|(k, w)| w.hi() < p[k].lo() || p[k].hi() < w.lo())
                    {
                        continue;
                    }
                    hull = Some(hull.map_or(uv, |old| [0, 1].map(|k| old[k].hull(uv[k]))));
                }
                let uv = projected_uv(sheet, f, hull?, [x, y])?;
                let inverse = RadialInverse::over(sheet, f, uv)?;
                let [u, v] = uv.map(|w| [w.lo(), w.hi()]);
                let p = sheet.enclose([u, v]);
                if !p.proved {
                    return None;
                }
                let [du, dv] = inverse.offset([dx, dy]);
                let along = |a, b| add3(scale3(p.d[0], a), scale3(p.d[1], b));
                let zz = |w| dot3(axis, w);
                let dd = if bend {
                    if !sheet.breaks(0, u).is_empty() || !sheet.breaks(1, v).is_empty() {
                        return None;
                    }
                    let [uu, uv, vv] = second(sheet, [u, v, [0.; 2]], &p)?;
                    let h = add3(
                        add3(scale3(uu, du.square()), scale3(uv, (du * dv).times(2.))),
                        scale3(vv, dv.square()),
                    );
                    let [hx, hy, _] = frame_dir_local(f, h);
                    let [a, b] = inverse.offset([-x - hx, -y - hy]);
                    zz(add3(h, along(a, b)))
                } else {
                    Iv::ANY
                };
                (zz(sub3(p.at, c3(f.o))), zz(along(du, dv)), dd)
            }
        };
        let at = |p, h| add3(p, scale3(axis, h));
        let q = Jet {
            p: at(base, h),
            d: at(tangent, dh),
            dd: at(acc, ddh),
        };
        (h.0.is_some() && dh.0.is_some() && (!bend || ddh.0.is_some())).then_some(q)
    }

    // Only the second order is used by the inverse foot equations.
    pub(in super::super) fn curve<C: Coef>(&self, r: C) -> Option<S3<C>> {
        let jet = self.jet(r.iv(), true)?;
        Some([0, 1, 2].map(|i| {
            let mut value = S::constant(C::from_iv(jet.p[i]));
            value.c[3] = C::from_iv(jet.d[i]);
            value.c[9] = C::from_iv(jet.dd[i].times(0.5));
            value
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::Net;

    fn contains(x: Iv, v: f64) {
        assert!(
            x.0.is_some() && x.lo() <= v && x.hi() >= v,
            "{x:?} misses {v}"
        );
    }

    #[test]
    fn transverse_cylinders_both_branches_and_fold() {
        // x²+y²=1 and y²+z²=4. The two branches at r=0 have
        // z=±2 and z''=∓1/2. At equal radii the pivot vanishes at π/2.
        let g = Frame::new([0.; 3], [1., 0., 0.], [0., 1., 0.]);
        for (positive, sgn) in [(true, 1.), (false, -1.)] {
            let mut trace = Trace {
                frame: &Frame::WORLD,
                cylinder: 0,
                radius: 1.,
                cut: CutBy::Cylinder(&g, 2., positive),
                sign: -1.,
                span: [-2., 2.],
            };
            let j = trace.curve(Iv::new(-0.001, 0.001)).unwrap();
            contains(j[2].value(), sgn * 2.);
            contains(j[1].d(2), -1.);
            contains(j[2].partial(2).d(2), -sgn * 0.5);
            trace.cut = CutBy::Cylinder(&g, 1., positive);
            assert!(trace.curve(Iv::new(1.5, 1.6)).is_none());
        }
    }

    #[test]
    fn spline_quadratic_bend_and_reversal() {
        // S=(u,v,u²+v) restricted to (cos r, ±sin r).
        let poles = [[-2., 4.], [0., -4.], [2., 4.]]
            .map(|[u, z]| [-2., 2.].map(|v| [u, v, z + v]).to_vec())
            .to_vec();
        let net = Net::of(
            2,
            1,
            vec![-2., -2., -2., 2., 2., 2.],
            vec![-2., -2., 2., 2.],
            poles,
            None,
        );
        let sheet = Surface::BSpline(Frame::WORLD, net.into());
        let all = Iv::new(-2., 2.);
        let cover = Arc::new(TraceCover(vec![([all; 2], [all, all, Iv::ANY])]));
        for sign in [1., -1.] {
            let trace = Trace {
                frame: &Frame::WORLD,
                cylinder: 0,
                radius: 1.,
                cut: CutBy::Sheet(&sheet, cover.clone()),
                sign,
                span: [-1., 1.],
            };
            let x = trace.curve(Iv::new(-0.001, 0.001)).unwrap()[2];
            contains(x.value(), 1.);
            contains(x.d(2), sign);
            contains(x.partial(2).d(2), -2.);
            assert!(x.partial(2).d(2).hi() < -1.9);
        }
    }
}
