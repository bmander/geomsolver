//! A seam is shared by a cylinder and either a flat or a sphere.
//! At a regular time its contact point is unique. Compute the two
//! incident face identities before evaluating any points in space.
use super::*;
use std::f64::consts::PI;

pub(super) const AXES: [V; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
pub(super) fn signs(i: usize) -> V {
    [1, 3, 9].map(|k| ((i / k) % 3) as f64 - 1.)
}

// Each flag (corner, signed axis) carries one normal speed. In the
// tool frame V(p)=wa × (p-A) - (R^-1 wb) × (p-A) - R^-1(wb × (A-B)).
// For fixed p only the source angle appears, and only to first order
// in sine and cosine. Sample the three coefficients on a local chart.
type Quadratic = [f64; 3];
pub(super) fn rates(core: &Core, screws: [crate::trajectory::Screw; 2], mid: f64) -> [[Quadratic; 3]; 8] {
    let f = core.frame;
    let velocity = coefficients(f, screws, mid);
    std::array::from_fn(|k| {
        velocity(f.at([0, 1, 2].map(|i| {
            if k & (1 << i) == 0 {
                -core.half[i]
            } else {
                core.half[i]
            }
        })))
    })
}

// In any orthonormal chart, including a non-axial edge of a polyhedron.
pub(super) fn coefficients(
    f: Frame,
    [a, b]: [crate::trajectory::Screw; 2],
    mid: f64,
) -> impl Fn(V) -> [Quadratic; 3] {
    let wa = scale(a.axis, a.ratio);
    let wb = scale(b.axis, b.ratio);
    let rot = |p: V| {
        let z = scale(a.axis, dot(a.axis, p));
        let (s, c) = (mid * a.ratio).sin_cos();
        let x = add(scale(sub(p, z), c), scale(cross(a.axis, p), -s));
        // Multiply by 1+h², h=tan((angle-mid_angle)/2).
        [add(z, x), scale(cross(a.axis, x), -2.), sub(z, x)]
    };
    let w = rot(wb);
    let v = rot(cross(wb, sub(a.origin, b.origin)));
    move |p| {
        let d = sub(p, a.origin);
        let vs =
            [0, 1, 2].map(|j| f.dir_local(sub(cross(sub(if j == 1 { [0.; 3] } else { wa }, w[j]), d), v[j])));
        [0, 1, 2].map(|i| vs.map(|x| x[i]))
    }
}

// Monotone intervals between derivative roots. Include critical points
// with a small residual, so an even root also separates the charts.
pub(super) fn roots(p: &[f64], limit: f64) -> Vec<f64> {
    let size = p.iter().map(|x| x.abs()).sum::<f64>();
    if p.len() < 2 || size == 0. {
        return vec![];
    }
    let d = p.iter().enumerate().skip(1).map(|(i, x)| i as f64 * x).collect::<Vec<_>>();
    let val = |x: f64| p.iter().rev().fold(0., |a, &b| a * x + b);
    let mut cuts = vec![-limit];
    cuts.extend(roots(&d, limit));
    cuts.push(limit);
    let mut out = Vec::new();
    for ab in cuts.windows(2) {
        let (mut l, mut r) = (ab[0], ab[1]);
        let (a, b) = (val(l), val(r));
        if a.abs() <= 128. * f64::EPSILON * size {
            out.push(l)
        }
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            for _ in 0..60 {
                let m = (l + r) * 0.5;
                if (val(m) < 0.) == (a < 0.) {
                    l = m
                } else {
                    r = m
                }
            }
            out.push((l + r) * 0.5);
        }
    }
    out
}

impl RoundedEnvelope {
    // A contour endpoint moves from one seam to the next only at a
    // zero flag. A round can also swap branches inside its rectangle
    // when both rates vanish at the same station (RoundedTrim.saddle).
    fn cuts(&self) -> Option<Vec<f64>> {
        let [lo, hi] = self.roll;
        let screws = self.field()?.screws;
        let rate = screws[0].ratio;
        let mut times = vec![lo, hi];
        if rate == 0. {
            return Some(times);
        }
        let n = (((hi - lo) * rate.abs() / PI).ceil() as usize).max(1);
        let dt = (hi - lo) / n as f64;
        let limit = (dt * rate.abs() / 4.).tan();
        for j in 0..n {
            let mid = lo + dt * (j as f64 + 0.5);
            let p = rates(&self.core, screws, mid);
            let mut event = |poly: &[f64]| {
                for h in roots(poly, limit) {
                    let t = mid + 2. * h.atan() / rate;
                    if lo < t && t < hi {
                        times.push(t)
                    }
                }
            };
            for k in 0..8 {
                for i in 0..3 {
                    event(&p[k][i]);
                    let other = k ^ (1 << i);
                    if other < k {
                        continue;
                    }
                    let [x, y] = [(i + 1) % 3, (i + 2) % 3];
                    let mut det = [0.; 5];
                    for a in 0..3 {
                        for b in 0..3 {
                            det[a + b] += p[k][x][a] * p[other][y][b] - p[k][y][a] * p[other][x][b];
                        }
                    }
                    event(&det);
                }
            }
        }
        times.sort_by(f64::total_cmp);
        let eps = 512. * f64::EPSILON * (1. + lo.abs() + hi.abs());
        times.dedup_by(|a, b| (*a - *b).abs() < eps);
        *times.last_mut()? = hi;
        (times.len() >= 2).then_some(times)
    }
}

/// A regular strip of analytic contact between source seams. The two
/// neighboring generators are input face indices in order of increasing
/// section parameter. A contact strip can still be buried by another pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundedPanel {
    /// Generating input face.
    pub face: usize,
    /// Neighbor at section parameters zero and one.
    pub neighbors: [usize; 2],
    /// Time span. The end sections can be singular.
    pub time: [f64; 2],
}

// A node of the instantaneous contour is keyed by its two incident
// source faces. Every round has two normal components affine in
// station. Clip their opposite-sign intervals and label the limiting
// constraint, without comparing positions or welding endpoints.
fn incidence(core: &Core, vel: Twist) -> Option<Vec<(usize, [usize; 2])>> {
    let mut pairs = Vec::new();
    let mut others = [[usize::MAX; 2]; 27];
    for key in 0..27 {
        let sign = signs(key);
        if sign.iter().filter(|&&x| x == 0.).count() != 1 {
            continue;
        }
        let i = sign.iter().position(|&x| x == 0.)?;
        let axes = [(i + 1) % 3, (i + 2) % 3];
        let mut caps = [sign; 2];
        caps[0][i] = -1.;
        caps[1][i] = 1.;
        let rates = caps.map(|s| {
            let v = vel.velocity([0, 1, 2].map(|j| s[j] * core.half[j]));
            axes.map(|j| s[j] * v[j])
        });
        let flat = axes.map(|j| Core::key(scale(AXES[j], sign[j])));
        for side in [1., -1.] {
            let mut ends = caps.map(Core::key);
            let (mut l, mut h) = (0_f64, 1_f64);
            for k in 0..2 {
                let [a, b] = rates.map(|v| v[k] * if k == 0 { side } else { -side });
                if a == 0. || b == 0. {
                    return None;
                }
                if a < 0. && b < 0. {
                    h = -1.;
                    break;
                }
                let u = a / (a - b);
                if a < 0. && u > l {
                    l = u;
                    ends[0] = flat[k]
                }
                if b < 0. && u < h {
                    h = u;
                    ends[1] = flat[k]
                }
            }
            if l >= h {
                continue;
            }
            for j in ends {
                *others[j].iter_mut().find(|x| **x == usize::MAX)? = key;
            }
            pairs.push((key, ends));
        }
    }
    for (k, ends) in others.into_iter().enumerate() {
        if ends[0] != usize::MAX {
            if ends[1] == usize::MAX {
                return None;
            }
            pairs.push((k, ends))
        }
    }
    Some(pairs)
}

impl RoundedEnvelope {
    pub(super) fn body_velocity(&self, time: f64) -> Option<(Motion, Twist)> {
        let m = self.path.at(time).ok()?;
        let f = self.core.frame;
        let twist = Twist::body(m);
        Some((m, Twist { omega: f.dir_local(twist.omega), v0: f.dir_local(twist.velocity(f.o)) }))
    }

    /// Moving contact strips and their analytic source trims for two
    /// relative turns. Omit cuts unrelated to a strip. Returns None
    /// on a persistent zero flag or an ambiguous incidence.
    pub fn panels(&self) -> Option<Vec<RoundedPanel>> {
        let mut panels = Vec::<RoundedPanel>::new();
        let face = |i: usize| self.core.faces[i];
        for ab in self.cuts()?.windows(2) {
            let (_, v) = self.body_velocity((ab[0] + ab[1]) * 0.5)?;
            for (key, ends) in incidence(&self.core, v)? {
                let (face, neighbors) = (face(key), ends.map(face));
                if let Some(last) =
                    panels.iter_mut().rev().find(|p| p.face == face && p.neighbors == neighbors && p.time[1] == ab[0])
                {
                    last.time[1] = ab[1]
                } else {
                    panels.push(RoundedPanel { face, neighbors, time: [ab[0], ab[1]] })
                }
            }
        }
        Some(panels)
    }
}

// Recover the unique contact of a regular seam from its two labels.
// One face is always a round. The other fixes either the station
// (sphere) or the normal (flat). Use this same equation on both sides.
pub(super) fn seam(a: V, b: V, half: V, v: Twist) -> Option<(V, V)> {
    let dim = |s: V| s.iter().filter(|&&x| x != 0.).count();
    let (round, other) = if dim(a) == 2 { (a, b) } else { (b, a) };
    let i = round.iter().position(|&x| x == 0.)?;
    let mut c = [0, 1, 2].map(|j| round[j] * half[j]);
    match dim(other) {
        1 => {
            let d = scale(AXES[i], half[i]);
            let [l, h] = [sub(c, d), add(c, d)].map(|p| dot(v.velocity(p), other));
            let u = l / (l - h);
            if !(-1e-10..=1. + 1e-10).contains(&u) {
                return None;
            }
            c[i] = half[i] * (2. * u.clamp(0., 1.) - 1.);
            Some((c, other))
        }
        3 => {
            c[i] = half[i] * other[i];
            let [x, y] = [(i + 1) % 3, (i + 2) % 3].map(|j| scale(AXES[j], round[j]));
            let [l, h] = [x, y].map(|n| dot(v.velocity(c), n));
            let u = l / (l - h);
            if !(-1e-10..=1. + 1e-10).contains(&u) {
                return None;
            }
            Some((c, mix(x, y, u.clamp(0., 1.))))
        }
        _ => None,
    }
}
impl RoundedEnvelope {
    /// Evaluate a panel by its two bounding seams. At a singular
    /// endpoint use sections(time) to include any additional contacts.
    pub fn panel_section(&self, panel: &RoundedPanel, time: f64) -> Option<RoundedSection> {
        if !(panel.time[0]..=panel.time[1]).contains(&time) || !(self.roll[0]..=self.roll[1]).contains(&time) {
            return None;
        }
        let (pose, v) = self.body_velocity(time)?;
        let core = &self.core;
        let key = |face| core.faces.iter().position(|&x| x == face && x != usize::MAX).map(signs);
        let s = key(panel.face)?;
        for id in panel.neighbors {
            let b = key(id)?;
            let diff = (0..3).filter(|&i| s[i] != b[i]).collect::<Vec<_>>();
            if diff.len() != 1 || s[diff[0]] * b[diff[0]] != 0. {
                return None;
            }
        }
        if panel.neighbors[0] == panel.neighbors[1] {
            return None;
        }
        let [a, b] = panel.neighbors.map(|i| seam(s, key(i)?, core.half, v));
        let ((c0, n0), (c1, n1)) = (a?, b?);
        let mut ns = [n0, n1];
        if s.iter().filter(|&&x| x == 0.).count() == 1 {
            // Keep the common affine scale of the perpendicular.
            let lengths = [c0, c1].map(|c| {
                let w = v.velocity(c);
                norm([0, 1, 2].map(|i| w[i] * s[i]))
            });
            for k in 0..2 {
                ns[k] = scale(unit(ns[k]), lengths[k])
            }
            if lengths[0] == 0. || lengths[1] == 0. {
                return None;
            }
        }
        Some(RoundedSection {
            face: panel.face,
            time,
            pose,
            frame: core.frame,
            radius: core.radius,
            domain: Domain::Segment([c0, c1], ns),
        })
    }
}
