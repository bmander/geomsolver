//! Whole-cone clearance for contact graphs without exposed trim endpoints.
//! For an inset point c and generating normal n, pull c + r n from
//! time t back to a competitor t + sign*h. Write the displacement of c
//! as h v + h² b. At contacts and outward caps n·v >= 0. Any common
//! multiplier m <= 1/h gives n·(v/h + b) >= n·(m v + b).
//! The latter is affine in c and linear in the generators of the cone.
use super::*;
use hull::Hull;

// speed and upper bound the signed speed along one supporting ray.
// turn is the normalized change (R-I)u/h in that ray at the centre.
#[derive(Clone, Copy)]
struct Bound {
    point: V,
    tip: V,
    error: f64,
    speed: f64,
    upper: f64,
    quadratic: f64,
    turn: [f64; 3],
}

// Bounds for a rectangle of generating times and time separations.
struct Window {
    r: f64,
    span: Span,
    spin: f64,
    drift: f64,
    cap: bool,
}

impl Bound {
    fn middle(self, other: Self) -> Self {
        Self {
            speed: (self.speed + other.speed) * 0.5,
            upper: (self.upper + other.upper) * 0.5,
            quadratic: (self.quadratic + other.quadratic) * 0.5,
            ..self
        }
    }
}
impl Window {
    // Normal speed and the Taylor remainder are affine along a
    // cylinder generator. Bisect the station if one multiplier
    // cannot cover the whole edge. Each row has a fixed normal.
    fn cylinder(&self, normals: [V; 2], rows: [[Bound; 2]; 2], depth: u8) -> bool {
        let [[a, b], [c, d]] = rows;
        let flags = [(normals[0], a), (normals[0], b), (normals[1], c), (normals[1], d)];
        if self.certify(&flags, 2) {
            return true;
        }
        if depth == 0 {
            return false;
        }
        let (e, f) = (a.middle(b), c.middle(d));
        self.cylinder(normals, [[a, e], [c, f]], depth - 1)
            && self.cylinder(normals, [[e, b], [f, d]], depth - 1)
    }

    // A chunk contains all stations of one generator. Take the
    // least outward travel over that entire generator before tilting.
    fn certify(&self, flags: &[(V, Bound)], step: usize) -> bool {
        if flags.iter().all(|(_, b)| b.upper < 0.) || (!self.cap && flags.iter().all(|(_, b)| b.speed > 0.)) {
            return true;
        }
        let [lo, hi] = self.span;
        let r = self.r;
        let axis = unit(flags.iter().fold([0.; 3], |s, &(n, _)| add(s, n)));
        // Intersect the cone of coefficients with the halfspace
        // upper·weights >= 0. Its rays are surviving axes and the
        // intersections of opposite-sign pairs with the cut plane.
        let aperture = |axis: V| {
            if step == flags.len() {
                return dot(axis, flags[0].0);
            }
            let mut min = 1_f64;
            for &(u, a) in flags {
                if a.upper < 0. {
                    continue;
                }
                min = min.min(dot(axis, u));
                for &(v, b) in flags {
                    if b.upper >= 0. {
                        continue;
                    }
                    let n = sub(scale(v, a.upper), scale(u, b.upper));
                    min = min.min(dot(axis, unit(n)));
                }
            }
            min
        };
        // Complete the square with the supporting vector
        // p = r (n + h g ray) / (1 + h k). Only a successful
        // inequality matters. The trial tilts need not be exhaustive.
        let test = |ray: V, outward: f64, axis: V, cos: f64, k: f64| {
            let alpha = r / (1. + lo * k);
            let g = outward / r + k;
            let required = 0.5 * r * self.spin * self.spin + 0.5 * alpha * (g * g + k * k) - g * outward;
            let mut left = f64::NEG_INFINITY;
            let mut right = if self.cap { 1. / hi } else { f64::INFINITY };
            for &(n, b) in flags {
                let threshold = if required <= 0. {
                    required * dot(n, axis)
                } else if cos > 0. {
                    required * dot(n, axis) / cos
                } else {
                    required
                };
                let slack = b.quadratic + g * (r * (dot(ray, b.turn) - self.drift) + k * alpha * dot(ray, n))
                    - threshold;
                // The multiplier can be negative. Check both ends
                // of the speed interval before intersecting the bounds.
                for v in [b.speed, b.upper] {
                    if v > 0. {
                        left = left.max(-slack / v);
                    } else if v < 0. {
                        right = right.min(-slack / v);
                    } else if !(slack > 0.) {
                        return false;
                    }
                }
            }
            left < right
        };
        let cos = aperture(axis);
        if test(axis, 0., axis, cos, 0.) {
            return true;
        }
        let speed = |b: Bound| b.speed + (lo * b.quadratic).min(hi * b.quadratic);

        flags.chunks_exact(step).any(|row| {
            let ray = row[0].0;
            let outward = row.iter().map(|&(_, b)| speed(b)).fold(f64::INFINITY, f64::min);
            if outward <= 0. {
                return false;
            }
            let angle = aperture(ray);
            [0., 0.5, 1., 2., 4., 8., 16., 32.]
                .iter()
                .any(|&k| test(ray, outward, ray, angle, k) || test(ray, outward, axis, cos, k))
        })
    }
}

impl Hull {
    fn separates(&self, bounds: &[Bound], window: Window) -> bool {
        let r = self.poly.radius;
        let mut flags = Vec::new();
        for (ids, surface) in self.flags.iter().zip(&self.poly.surfaces) {
            let at = |i: usize| self.poly.flags[i];
            flags.clear();
            flags.extend(ids.iter().map(|&i| (at(i).n, bounds[i])));
            match surface {
                Surface::Cylinder(..) => {
                    let [i, j, k, l] = ids[..] else { return false };
                    // A cyclic sequence alternates arcs and straight edges.
                    let (j, l) = if at(i).n == at(j).n { (j, l) } else { (l, j) };
                    if at(i).n != at(j).n || at(l).n != at(k).n || at(i).c != at(l).c || at(j).c != at(k).c {
                        return false;
                    }
                    if window.cylinder(
                        [at(i).n, at(k).n],
                        [[bounds[i], bounds[j]], [bounds[l], bounds[k]]],
                        4,
                    ) {
                        continue;
                    }
                }
                Surface::Sphere(..) => {
                    if window.certify(&flags, 1) {
                        continue;
                    }
                }
                Surface::Plane(..) => {
                    if window.certify(&flags, flags.len()) {
                        continue;
                    }
                }
                _ => return false,
            }
            // A distant competitor can be excluded by another facet.
            // On a planar patch try n + x w as well. The norm is at
            // most 1 + x n·w + x²/2, so each corner gives an open
            // interval of nonnegative tilts x.
            if window.span[0] > 0.
                && self.flags.iter().zip(&self.poly.surfaces).any(|(face, s)| {
                    if !matches!(s, Surface::Plane(..)) {
                        return false;
                    }
                    let w = at(face[0]);
                    if ids
                        .iter()
                        .all(|&i| dot(w.n, sub(bounds[i].point, w.c)) > 2. * r + bounds[i].error)
                    {
                        return true;
                    }
                    if !matches!(surface, Surface::Plane(..)) {
                        return false;
                    }
                    let n = at(ids[0]);
                    let mut lower = 0_f64;
                    let mut upper = f64::INFINITY;
                    for &i in ids {
                        let b = bounds[i];
                        let a = dot(n.n, sub(b.tip, n.c)) - r - b.error;
                        let v = dot(w.n, sub(b.tip, w.c)) - r * dot(n.n, w.n) - b.error;
                        let disc = v * v + 2. * r * a;
                        if !(disc > 0.) {
                            return false;
                        }
                        lower = lower.max((v - disc.sqrt()) / r);
                        upper = upper.min((v + disc.sqrt()) / r);
                    }
                    lower < upper
                })
            {
                continue;
            }
            return false;
        }
        true
    }
    pub(super) fn excludes_competitors(&self, law: Law) -> bool {
        let [a, b] = law.screws;
        let (sa, sb) = (a.ratio.abs(), b.ratio.abs());
        let spin = sa + sb;
        let offset = norm(sub(a.origin, b.origin));
        let span = law.roll[1] - law.roll[0];
        let mut bounds = Vec::with_capacity(self.poly.flags.len());
        for sign in [-1., 1.] {
            let mut stack = vec![(law.roll, [0., span], 0)];
            while let Some(([l, u], [lo, hi], depth)) = stack.pop() {
                if crate::util::meter::go_on().is_err() {
                    return false;
                }
                let remaining = if sign > 0. {
                    law.roll[1] - l
                } else {
                    u - law.roll[0]
                };
                if remaining < lo {
                    continue;
                }
                let t = l + 0.5 * (u - l);
                let h = (lo + hi) * 0.5;
                if !(h > 0.) {
                    return false;
                }
                let pose = law.pose(t);
                let twist = law.twist(t);
                let undo = law.pose(t + sign * h).inverse();
                bounds.clear();
                for flag in &self.poly.flags {
                    let c = flag.c;
                    let reach = norm(sub(c, a.origin));
                    let v = -sign * dot(flag.n, twist.velocity(c));
                    let point = undo.point(pose.point(c));
                    let d = dot(flag.n, sub(point, c));
                    let jerk = spin.powi(3) * (reach + offset) + sa.powi(3) * offset;
                    // b is the integral of (1-s) q''(s*h) over s in
                    // [0,1]. Its h derivative costs at most jerk/6.
                    // Varying t rotates the source and the inverse frame.
                    let change = sa * (spin * spin * (2. * reach + offset) + sa * sa * offset);
                    let pad = 1e-12 * (1. + reach + offset + norm(a.origin) + norm(b.origin));
                    let variation = sa * sb * (reach + offset) * (u - l) / 2. + pad;
                    if !(v.is_finite() && d.is_finite() && variation.is_finite()) {
                        return false;
                    }
                    bounds.push(Bound {
                        tip: undo.point(pose.point(add(c, scale(flag.n, self.poly.radius)))),
                        point,
                        error: pad
                            + sa * (reach + self.poly.radius + offset) * (u - l)
                            + (spin * (reach + self.poly.radius + offset) + sa * offset) * (hi - lo) / 2.,
                        turn: scale(sub(undo.vector(pose.vector(flag.n)), flag.n), 1. / h),
                        speed: v - variation,
                        upper: v + variation,
                        quadratic: (d - h * v - pad) / (h * h)
                            - jerk * (hi - lo) / 12.
                            - change * (u - l) / 4.,
                    });
                }
                let cap = if sign > 0. {
                    l == law.roll[0]
                } else {
                    u == law.roll[1]
                };
                // The angular speed of two fixed turns is constant.
                // The normalized rotation chord has generating-time
                // derivative bounded by 2*sa*sb and h derivative by
                // spin²/2 (differentiate the conjugated rotation).
                let drift = sa * sb * (u - l) + spin * spin * (hi - lo) / 4. + 1e-12 / h;
                let window = Window {
                    r: self.poly.radius,
                    span: [lo, hi],
                    cap,
                    spin: norm(twist.omega),
                    drift,
                };
                if self.separates(&bounds, window) {
                    continue;
                }
                if depth >= 16 {
                    return false;
                }
                if u - l > hi - lo {
                    stack.push(([t, u], [lo, hi], depth + 1));
                    stack.push(([l, t], [lo, hi], depth + 1));
                } else {
                    stack.push(([l, u], [h, hi], depth + 1));
                    stack.push(([l, u], [lo, h], depth + 1));
                }
            }
        }
        true
    }
}
