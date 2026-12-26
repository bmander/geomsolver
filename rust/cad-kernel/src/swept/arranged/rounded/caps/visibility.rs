use crate::util::fmath::Det;
use super::*;
// Test an endpoint feature in coordinates fixed to the tool. Each point
// is c + r n, where c is on the inset box and n is a unit normal in
// the positive cone spanned by the supplied directions. In the inverse
// pose (R,t) it stays outside the offset if
//
//   n · (R c + t - c) >= r (1 - n · R n).
//
// The left side is affine in c. The right side is at most
// r |omega|² dt² / 2. Nonnegative combinations giving a unit normal
// have coefficient sum >= 1, so it suffices to check the generators.
// Use capInterval on each chord, or separate the whole patch by distance.
struct Visibility<'a> {
    p: &'a Profile,
    back: Vec<Motion>,
    loss: f64,
    bend: f64,
    forward_bend: f64,
    normal: V,
}

impl<'a> Visibility<'a> {
    fn new(a: &Atlas, p: &'a Profile, sign: f64) -> Option<Self> {
        let Trajectory::Relative { source, observer } = a.path else {
            return None;
        };
        let (s, b) = (source.screw()?, observer.screw()?);
        let [lo, hi] = a.roll;
        let t = if sign < 0. { lo } else { hi };
        let steps = 256;
        let dt = (hi - lo) / steps as f64;
        let end = a.path.at(t).ok()?;
        let f = p.frame;
        let local = Motion::of_parts([f.x, f.y, f.z], [[0.; 3]; 3], f.local([0.; 3]), [0.; 3]);
        let start = local.inverse().then(end);
        let back = (0..=steps)
            .map(|i| Some(start.then(a.path.at(t - sign * dt * i as f64).ok()?.inverse()).then(local)))
            .collect::<Option<_>>()?;
        let spin = ((s.ratio.abs() + b.ratio.abs()) * dt).dpowi(2);
        let span = norm(sub(s.origin, b.origin));
        let bend =
            spin * (norm(sub(end.point(f.o), b.origin)) + norm(p.half) + p.radius) + (s.ratio * dt).dpowi(2) * span;
        let forward_bend = spin * (norm(sub(f.o, s.origin)) + norm(p.half)) + (b.ratio * dt).dpowi(2) * span;
        Some(Self { p, back, loss: 0.5 * p.radius * spin, bend, forward_bend, normal: scale(Z, sign) })
    }

    fn clear(&self, centers: &[V], normals: &[V]) -> bool {
        let p = self.p;
        let mut prev = 0.;
        let mut front = 0.;
        let mut last = self.back[0];
        for (i, &m) in self.back.iter().enumerate().skip(1) {
            let margin = centers
                .iter()
                .map(|&c| {
                    let delta = sub(m.point(c), c);
                    normals.iter().map(|&n| dot(delta, n)).fold(f64::INFINITY, f64::min)
                })
                .fold(f64::INFINITY, f64::min)
                - self.loss * (i * i) as f64;
            let mut safe = prev >= 0. && margin >= 0. && prev + margin >= 0.5 * self.bend;
            // The dual test projects the entire moving core on the
            // endpoint normals. Every generator supports at centers[0],
            // so the spherical offsets cancel. This also works for a
            // strip of a cylinder whose adjacent flat uses this test.
            let next = normals
                .iter()
                .map(|&n| {
                    let v = m.vector(n);
                    dot(m.point(centers[0]), v) - dot(v.map(f64::abs), p.half)
                })
                .fold(f64::INFINITY, f64::min);
            safe |= front >= 0. && next >= 0. && front + next >= 0.5 * self.forward_bend;
            front = next;
            if !safe {
                // Enclose the core points at both ends of this time
                // interval. For a narrow normal arc include the offset
                // towards its first generator and bound its spread.
                let offset = scale(normals[0], p.radius);
                let spread = normals.iter().map(|&n| norm(sub(n, normals[0]))).fold(0., f64::max);
                let mut low = [f64::INFINITY; 3];
                let mut high = [f64::NEG_INFINITY; 3];
                for &c in centers {
                    for u in [last, m] {
                        let x = u.point(add(c, offset));
                        for k in 0..3 {
                            low[k] = low[k].min(x[k]);
                            high[k] = high[k].max(x[k]);
                        }
                    }
                }
                let gap = [0, 1, 2].map(|k| (low[k].max(-high[k]) - p.half[k]).max(0.));
                if norm(gap) <= p.radius * (1. + spread) + self.bend / 8. {
                    return false;
                }
            }
            prev = margin;
            last = m;
        }
        true
    }

    // Keep the greatest tested strip of the flat that stays exposed.
    // For a shorter extension the enclosing rectangle is nested.
    fn reach(&self, i: usize) -> f64 {
        let p = self.p;
        let top = scale(self.normal, p.half[2]);
        let [a, b] = [(i + 3) % 4, i].map(|k| add(p.corner(k), top));
        let n = SIDE[i];
        if !self.clear(&[a, b], &[n, self.normal]) {
            return 0.;
        }
        for fraction in [1., 0.75, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625] {
            let depth = 2. * p.half[2] * fraction;
            let d = scale(self.normal, depth);
            if self.clear(&[a, b, sub(a, d), sub(b, d)], &[n]) {
                return depth;
            }
        }
        0.
    }

    fn joins(&self, depth: [f64; 4]) -> bool {
        let p = self.p;
        let (s, c) = crate::util::fmath::sin_cos(p.angle);
        for i in 0..4 {
            let k = (i + 1) % 4;
            if depth[i] == 0. && depth[k] == 0. {
                continue;
            }
            let top = add(p.corner(i), scale(self.normal, p.half[2]));
            let [a, b] =
                [i, k].map(|j| if depth[j] > 0. { SIDE[j] } else { add(scale(self.normal, c), scale(SIDE[j], s)) });
            if !self.clear(&[top], &[self.normal, a, b]) {
                return false;
            }
            if depth[i] > 0. && depth[k] > 0. {
                // The oblique cylinder trim reaches furthest at the
                // deeper flat. Enclose each angular strip by its two
                // extreme normals and the greater of its end depths.
                let (x, y) = if depth[i] >= depth[k] { (i, k) } else { (k, i) };
                let mut u = SIDE[x];
                let mut d = depth[x];
                for j in 1..=16 {
                    let (sin, cos) = crate::util::fmath::sin_cos(FRAC_PI_2 * j as f64 / 16.);
                    let v = add(scale(SIDE[x], cos), scale(SIDE[y], sin));
                    if !self.clear(&[top, sub(top, scale(self.normal, d))], &[u, v]) {
                        return false;
                    }
                    u = v;
                    d = depth[x] + (depth[y] - depth[x]) * sin;
                }
            }
        }
        true
    }
}

// Matched rims at the two ends give the side charts the same incidence.
// The two flats can have different exposed lengths at either end.
pub(super) fn extensions(a: &Atlas, p: &Profile) -> Option<[[f64; 4]; 2]> {
    let tests = [Visibility::new(a, p, -1.)?, Visibility::new(a, p, 1.)?];
    let mut reach = tests.each_ref().map(|v| [0, 1, 2, 3].map(|i| v.reach(i)));

    for i in 0..4 {
        if reach[0][i] == 0. || reach[1][i] == 0. {
            reach[0][i] = 0.;
            reach[1][i] = 0.;
        }
    }
    if !reach[0].iter().any(|&d| d > 0.) {
        return None;
    }
    if tests.iter().zip(reach).all(|(v, d)| v.joins(d)) {
        Some(reach)
    } else {
        None
    }
}
