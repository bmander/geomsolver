//! Outer bounds for inverse pcurves. The source contract requires a
//! continuous lift on the face with mismatch bounded by the source
//! allowance. Never choose one of several spline feet by proximity.
//! The algebra is in lean/InverseTrim.lean.
use super::*;
use crate::{
    enclose::frame_local,
    topo::{Coedge, Pcurve},
};
use std::{
    collections::HashMap,
    sync::{Mutex, OnceLock},
};

type UvBox = [Iv; 2];

// Every regular source edge has exactly two oppositely directed
// uses. A use and its exact parameter interval identify the pcurve
// bound independently of the ray and the time of the visit.
type Key = (usize, usize, bool, [u64; 2]);
pub(super) struct InverseCache {
    sheets: Vec<OnceLock<Option<Sheet>>>,
    arcs: Mutex<HashMap<Key, Option<UvBox>>>,
}
impl InverseCache {
    pub(super) fn new(n: usize) -> Self {
        Self {
            sheets: (0..n).map(|_| OnceLock::new()).collect(),
            arcs: Mutex::default(),
        }
    }
}

// On the forward half-plane the relative angle is bounded in absolute
// value by |tan(angle)|. atan2 proposes a center only. Check the cone
// and the nearest lift using outward arithmetic, even at the seam.
fn angle(x: Iv, y: Iv, reference: Iv) -> Option<Iv> {
    use crate::util::fmath::Det;
    use std::f64::consts::{PI, TAU};
    let seed = y.mid().datan2(x.mid());
    let center = Iv::point(seed + TAU * ((reference.mid() - seed) / TAU).round());
    let (s, c) = center.sin_cos();
    let forward = c * x + s * y;
    if forward.lo() <= 0. {
        return None;
    }
    let width = ((c * y - s * x) / forward).mag();
    let bound = center + Iv::new(-width, width);
    ((bound - reference).mag() < PI.next_down()).then_some(bound)
}

// A cone can use either half of the meridian. Compare the
// squared distances without subtracting nearly equal quantities.
fn cone(x: Iv, y: Iv, z: Iv, reference: Iv, r: f64, a: f64) -> Option<UvBox> {
    let (s, c) = Iv::point(a).sin_cos();
    let r = Iv::point(r);
    let sign = c * (r * c + z * s);
    if sign.has_zero() {
        return None;
    }
    let rho = (x.square() + y.square()).sqrt();
    let (x, y, rho) = if sign.lo() > 0. {
        (x, y, rho)
    } else {
        (-x, -y, -rho)
    };
    Some([angle(x, y, reference)?, (rho - r) * s + z * c])
}

struct Chart {
    uv: UvBox,
    image: I3,
    center: I3,
    dual: [I3; 2],
    error: [[Iv; 2]; 2],
}

impl Chart {
    fn build(s: &Surface, domain: [Span; 2]) -> Option<Self> {
        let uv = domain.map(iv);
        let middle = uv.map(|x| [x.mid(); 2]);
        let wide = s.enclose(domain);
        let at = s.enclose(middle);
        if !wide.proved || !at.proved || wide.at.iter().any(|x| x.0.is_none()) {
            return None;
        }
        // Any finite rows work. A bad inverse merely weakens contraction.
        let [a, b] = at.d.map(|d| d.map(Iv::mid));
        let n = cross(a, b);
        let inv = 1. / dot(n, n);
        let dual = [cross(b, n), cross(n, a)].map(|r| {
            let v = scale(r, inv);
            if v.iter().all(|x| x.is_finite()) {
                c3(v)
            } else {
                zero()
            }
        });
        let error = [0, 1].map(|i| {
            [0, 1].map(|j| Iv::point(if i == j { 1. } else { 0. }) - dot3(dual[i], wide.d[j]))
        });
        Some(Self {
            uv,
            image: wide.at,
            center: at.at,
            dual,
            error,
        })
    }

    // If S(q) is in target, apply the mean-value identity row by
    // row, intersecting each necessary box with its predecessor.
    fn contract(&self, target: I3) -> Option<UvBox> {
        let mid = self.uv.map(|x| Iv::point(x.mid()));
        let delta = sub3(target, self.center);
        let base = [0, 1].map(|i| mid[i] + dot3(self.dual[i], delta));
        let mut q = self.uv;
        for _ in 0..8 {
            let old = q;
            for i in 0..2 {
                let [a, b] = self.error[i];
                let w = base[i] + a * (q[0] - mid[0]) + b * (q[1] - mid[1]);
                if w.hi() < q[i].lo() || w.lo() > q[i].hi() {
                    return None;
                }
                q[i] = q[i].meet(w);
            }
            if (0..2).all(|i| q[i].hi() - q[i].lo() >= 0.99 * (old[i].hi() - old[i].lo())) {
                break;
            }
        }
        Some(q)
    }

    fn accumulate(&self, s: &Surface, target: I3, result: &mut Option<UvBox>) {
        let Some(mut q) = self.contract(target) else {
            return;
        };
        // A small query can have a much better-conditioned
        // inverse than its parent chart. Recenter on the surviving
        // rectangle, preserving all branches on every iteration.
        for _ in 0..3 {
            if !(0..2).any(|k| q[k].hi() - q[k].lo() > 1e-4 * (self.uv[k].hi() - self.uv[k].lo())) {
                break;
            }
            let Some(local) = Chart::build(s, q.map(|x| [x.lo(), x.hi()])) else {
                break;
            };
            let Some(next) = local.contract(target) else {
                return;
            };
            let old = q;
            q = next;
            if (0..2).all(|k| q[k].hi() - q[k].lo() >= 0.75 * (old[k].hi() - old[k].lo())) {
                break;
            }
        }
        *result = Some(match *result {
            Some(b) => [0, 1].map(|k| b[k].hull(q[k])),
            None => q,
        });
    }
}

fn bounds(p: I3) -> Bounds<3> {
    Bounds {
        lo: p.map(Iv::lo),
        hi: p.map(Iv::hi),
    }
}

fn continuous(knots: &[f64], degree: usize, [lo, hi]: Span) -> bool {
    !knots
        .windows(degree + 1)
        .any(|w| lo < w[0] && w[0] < hi && w[0] == w[degree])
}

// S(u,v) = C(u) + v z. Eliminate the unbounded coordinate before
// constructing finite charts. The union must cover every knot span,
// including any whose tangent is parallel to the extrusion direction.
fn extrusion(s: &Surface, target: I3) -> Option<UvBox> {
    let Surface::Extrusion(f, c) = s else {
        return None;
    };
    let Curve::BSpline(b) = c.as_ref() else {
        return None;
    };
    let z = c3(f.z);
    let denom = dot3(z, z);
    if b.periodic || denom.lo() <= 0. || !continuous(&b.knots, b.degree, b.domain()) {
        return None;
    }
    let [lo, hi] = b.domain();
    let mut result = None;
    let mut pending = Vec::new();
    for k in b.knots.windows(2) {
        if lo <= k[0] && k[0] < k[1] && k[1] <= hi {
            pending.push(([k[0], k[1]], 0));
        }
    }
    while let Some((u, depth)) = pending.pop() {
        let base = c.enclose([u]);
        if !base.proved {
            return None;
        }
        let v = (dot3(z, sub3(target, base.at)) / denom).bounds()?;
        let chart = Chart::build(s, [u, v])?;
        if !bounds(target).overlaps(bounds(chart.image)) {
            continue;
        }
        let mid = iv(u).mid();
        if depth < 6 && u[0] < mid && mid < u[1] && chart.error[0][0].mag() > 0.45 {
            pending.push(([u[0], mid], depth + 1));
            pending.push(([mid, u[1]], depth + 1));
        } else {
            chart.accumulate(s, target, &mut result);
        }
    }
    result
}

struct Sheet {
    tree: Bvh<3>,
    charts: Vec<Chart>,
}

impl Sheet {
    fn build(s: &Surface) -> Option<Self> {
        let Surface::BSpline(_, net) = s else {
            return None;
        };
        // A jump at a full-multiplicity interior knot invalidates
        // the mean-value enclosure. C0 joins are safe with one-sided
        // derivative bounds on all the spans the box meets.
        for (k, (knots, d)) in [(&net.uknots, net.du), (&net.vknots, net.dv)]
            .into_iter()
            .enumerate()
        {
            if !continuous(knots, d, net.domain()[k]) {
                return None;
            }
        }
        let mut pending = vec![(net.domain(), 0)];
        let mut charts = Vec::new();
        while let Some((mut domain, depth)) = pending.pop() {
            // Keep all boxes at the depth limit, including singular
            // charts. Subdivision quality affects tightness only.
            if depth >= 6 {
                let chart = Chart::build(s, domain)?;
                if depth >= 11 || chart.error.iter().all(|[a, b]| a.mag() + b.mag() < 0.45) {
                    charts.push(chart);
                    continue;
                }
            }
            let k = depth % 2;
            let mid = iv(domain[k]).mid();
            if !(domain[k][0] < mid && mid < domain[k][1]) {
                return None;
            }
            let mut right = domain;
            right[k][0] = mid;
            domain[k][1] = mid;
            pending.push((right, depth + 1));
            pending.push((domain, depth + 1));
        }
        let tree = Bvh::new(charts.iter().map(|c| bounds(c.image)));
        Some(Self { tree, charts })
    }

    fn inverse(&self, s: &Surface, target: I3) -> Option<UvBox> {
        let mut result: Option<UvBox> = None;
        let area = bounds(target);
        self.tree.query_box(area, |i| {
            let c = &self.charts[i];
            if !area.overlaps(bounds(c.image)) {
                return;
            }
            c.accumulate(s, target, &mut result);
        });
        result
    }
}

impl SectionIndex<'_, '_> {
    fn sheet(&self, i: usize) -> Option<&Sheet> {
        self.inverse.sheets[i]
            .get_or_init(|| Sheet::build(&self.env.tool.faces()[i].surface))
            .as_ref()
    }

    // A closed trace can have only measured 3D parameter bounds.
    // For a complete UV loop on a spline, enclose the entire zero
    // set of its cylinder instead. If all possible preimages are on
    // one side of the query box, the loop contributes even parity.
    pub(super) fn outside_loop(&self, i: usize, side: &Coedge, uv: UvBox) -> bool {
        let e = self.env.tool.edge(side.edge);
        let EdgeCurve::Curve(Curve::Traced(tr)) = &e.curve else {
            return false;
        };
        if !e.closed() || !tr.closed || !matches!(side.pcurve, Pcurve::Inverse { .. }) {
            return false;
        }
        let (frame, radius) = match (&tr.a, &tr.b) {
            (Surface::Cylinder(f, r), Surface::BSpline(..))
            | (Surface::BSpline(..), Surface::Cylinder(f, r)) => (f, *r),
            _ => return false,
        };
        let Some(sheet) = self.sheet(i) else {
            return false;
        };
        let tol = self.env.source_threshold().max(e.tol());
        let mut hull: Option<UvBox> = None;
        for c in &sheet.charts {
            let p = c.image.map(|x| x + Iv::new(-tol, tol));
            let [x, y, _] = frame_local(frame, p);
            if !(x.square() + y.square() - Iv::point(radius).square()).has_zero() {
                continue;
            }
            hull = Some(match hull {
                None => c.uv,
                Some(old) => [0, 1].map(|k| old[k].hull(c.uv[k])),
            });
        }
        hull.is_some_and(|b| (0..2).any(|k| uv[k].hi() < b[k].lo() || uv[k].lo() > b[k].hi()))
    }

    pub(super) fn inverse_range(&self, i: usize, side: &Coedge, span: Span) -> Option<UvBox> {
        let key = (i, side.edge.index(), side.reversed, span.map(f64::to_bits));
        let cache = &self.inverse.arcs;
        if let Some(q) = cache.lock().ok().and_then(|m| m.get(&key).copied()) {
            return q;
        }
        let result = self.inverse_uncached(i, side, span);
        if let Ok(mut map) = cache.lock() {
            if map.len() < 65536 {
                map.insert(key, result);
            }
        }
        result
    }

    fn inverse_uncached(&self, i: usize, side: &Coedge, span: Span) -> Option<UvBox> {
        let Pcurve::Inverse { a, b } = side.pcurve else {
            return None;
        };
        let e = self.env.tool.edge(side.edge);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let q = c.enclose([span]);
        let at = if q.proved && q.at.iter().all(|x| x.0.is_some()) {
            q.at
        } else {
            // A trace may have a certificate on every whole segment
            // but fail to recertify an arbitrarily short end fragment.
            // Restrict the proved parent by the mean-value bound.
            if !(e.t[0] <= span[0] && span[1] <= e.t[1]) {
                return None;
            }
            let whole = c.enclose([e.t]);
            if !whole.proved {
                return None;
            }
            let mid = iv(span).mid();
            if !(span[0]..=span[1]).contains(&mid) {
                return None;
            }
            let center = c.enclose([[mid, mid]]);
            if !center.proved {
                return None;
            }
            let delta = iv(span) - Iv::point(mid);
            [0, 1, 2].map(|k| whole.at[k].meet(center.at[k] + delta * whole.d[0][k]))
        };
        let s = &self.env.tool.faces()[i].surface;
        match s {
            Surface::Plane(f) => {
                let [x, y, _] = frame_local(f, at);
                Some([x, y])
            }
            Surface::Cylinder(f, _) | Surface::Cone(f, _, _) => {
                let [x, y, z] = frame_local(f, at);
                let [lo, hi] = e.t.map(Iv::point);
                let t = (iv(span) - lo) / (hi - lo);
                let reference = Iv::point(a[0]) + t * (Iv::point(b[0]) - Iv::point(a[0]));
                if let Surface::Cone(_, r, a) = s {
                    cone(x, y, z, reference, *r, *a)
                } else {
                    Some([angle(x, y, reference)?, z])
                }
            }
            Surface::BSpline(..) | Surface::Extrusion(..) => {
                let tol = self.env.source_threshold().max(e.tol());
                let target = at.map(|x| x + Iv::new(-tol, tol));
                if matches!(s, Surface::Extrusion(..)) {
                    extrusion(s, target)
                } else {
                    self.sheet(i)?.inverse(s, target)
                }
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geom::Frame, nurbs::Net};

    #[test]
    fn cylinder_seam_and_ambiguous_lift() {
        use std::f64::consts::{PI, TAU};
        let x = Iv::new(0.99, 1.01);
        let y = Iv::new(-0.1, 0.1);
        for n in [-2., 0., 1., 3.] {
            let q = angle(x, y, Iv::point(n * TAU)).unwrap();
            assert!(q.lo() > n * TAU - 0.11 && q.hi() < n * TAU + 0.11);
            for i in -10..=10 {
                let t = n * TAU + (i as f64 * 0.01).atan2(0.99);
                assert!(q.lo() <= t && t <= q.hi());
            }
        }
        assert!(angle(x, y, Iv::point(PI)).is_none());
        assert!(angle(Iv::new(-1., 1.), y, Iv::point(0.)).is_none());
    }

    #[test]
    fn cone_selects_the_near_meridian_and_defers_at_the_axis() {
        let t = 0.31_f64;
        let a = 0.37_f64;
        for v in [2., -9.] {
            let r = 1. + v * a.sin();
            let q = cone(
                Iv::point(r * t.cos()),
                Iv::point(r * t.sin()),
                Iv::point(v * a.cos()),
                Iv::point(t),
                1.,
                a,
            )
            .unwrap();
            assert!(q[0].lo() <= t && t <= q[0].hi());
            assert!(q[1].lo() <= v && v <= q[1].hi());
        }
        let p = Iv::point(0.);
        assert!(cone(p, p, p, p, 1., a).is_none());
    }

    #[test]
    fn extrusion_bounds_both_directions_across_knot_spans() {
        let b = crate::nurbs::BSpline::new(
            2,
            vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
            vec![
                [0., 0., 0.],
                [0.25, 0.5, 0.2],
                [0.5, 0., 0.4],
                [0.75, -0.5, 0.1],
                [1., 0., 0.],
            ],
        )
        .unwrap();
        let s = Surface::Extrusion(
            Frame::about([1., 2., 3.], [0., 1., 3.]),
            Curve::BSpline(b.into()).into(),
        );
        for u in [0., 0.17, 0.5, 0.8, 1.] {
            for v in [-5., 2.] {
                let p = s.point([u, v]);
                let q = extrusion(&s, c3(p).map(|x| x + Iv::new(-1e-8, 1e-8))).unwrap();
                for (r, t) in q.into_iter().zip([u, v]) {
                    assert!(
                        r.lo() <= t && t <= r.hi() && r.hi() - r.lo() < 1e-5,
                        "{r:?} at {u}, {v}"
                    );
                }
            }
        }
    }

    #[test]
    fn folded_spline_retains_both_preimages_and_source_allowance() {
        // S(u,v)=((2u-1)^2,v,0) covers both sides of the fold.
        let net = Net::of(
            2,
            1,
            vec![0., 0., 0., 1., 1., 1.],
            vec![0., 0., 1., 1.],
            [1., -1., 1.]
                .map(|x| vec![[x, 0., 0.], [x, 1., 0.]])
                .to_vec(),
            None,
        );
        let s = Surface::BSpline(Frame::about([0.; 3], [0., 0., 1.]), net.into());
        let sheet = Sheet::build(&s).unwrap();
        let p = c3([0.25, 0.37, 0.0001]);
        assert!(sheet.inverse(&s, p).is_none());
        let [u, v] = sheet
            .inverse(&s, p.map(|x| x + Iv::new(-0.0002, 0.0002)))
            .unwrap();
        assert!(u.lo() <= 0.25 && u.hi() >= 0.75 && u.lo() > 0.2 && u.hi() < 0.8);
        assert!(v.lo() <= 0.37 && v.hi() >= 0.37 && v.hi() - v.lo() < 0.001);
        let [singular, _] = sheet.inverse(&s, c3([0., 0.37, 0.])).unwrap();
        assert!(singular.lo() <= 0.5 && singular.hi() >= 0.5);
    }
}
