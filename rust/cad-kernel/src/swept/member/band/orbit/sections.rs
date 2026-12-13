//! Radial half planes through a line inside the bore. Use a continuous
//! lift of polar angle to distinguish neighbouring turns of the thread.
use super::*;
use crate::analytical::{RadialSection, RadialSolid};
use std::cell::Cell;

struct Turns<'a> {
    s: &'a BandSweep,
    centre: f64,
    corners: [[f64; 3]; 16],
}

impl Turns<'_> {
    // Map the unit four-cube (axial, radial, flank, roll) into
    // (unwrapped angle around the bore, axial, transverse distance).
    fn source(&self, q: [f64; 4]) -> V {
        let s = self.s;
        let mix = |[a, b]: Span, t: f64| a + (b - a) * t;
        let x = mix(s.band.ends, q[0]);
        let r = mix([0, 1].map(|i| s.band.walls[i].radius(x)), q[1]);
        let t = mix(s.roll, q[3]);
        let g = mix([2, 3].map(|i| s.band.walls[i].angle(r, x)), q[2]) + t - s.alpha;
        let (sn, cs) = g.dsin_cos();
        let (x, y, z) = (x + s.origin[0], s.origin[1] + r * cs, r * sn);
        let (b, a) = (s.ratio * t).dsin_cos();
        let v = a * y - b * x - self.centre;
        let angle = z.datan2(v);
        [angle + TAU * ((g - angle) / TAU).round(), a * x + b * y, v.dhypot(z)]
    }

    fn new(s: &BandSweep) -> Result<Turns<'_>, KernelError> {
        let [x0, d, _] = s.origin;
        // This chart assumes the swept tool remains in the first
        // quadrant and a common line remains strictly inside its bore.
        let [a, b] = s.roll.map(|t| t * s.ratio);
        let turn = a.abs().max(b.abs());
        let [sn, cs] = [turn.dsin(), turn.dcos()];
        let [x_min, x_max] = s.band.ends.map(|x| x + x0);
        if turn >= FRAC_PI_2 || cs * x_min <= sn * (d + s.reach) || cs * (d - s.reach) <= sn * x_max {
            return Err(KernelError::refused("the spiral crosses an observer coordinate plane"));
        }
        let mut lo = d;
        let mut hi = d;
        for x in s.band.ends {
            for t in s.roll {
                let (sn, cs) = (t * s.ratio).dsin_cos();
                let y = cs * d - sn * (x + x0);
                lo = lo.min(y);
                hi = hi.max(y);
            }
        }
        let centre = 0.5 * (lo + hi);
        if (hi - lo) * 0.5 >= cs * s.band.walls[0].radius(s.band.ends[0]) {
            return Err(KernelError::refused("no common axis inside the spiral bore"));
        }
        let mut m = Turns { s, centre, corners: [[0.; 3]; 16] };
        for i in 0..16 {
            m.corners[i] = m.source(bits(i))
        }
        Ok(m)
    }

    // Intersect coordinate lines through the corners and midpoints
    // of the four-cube with the section. Bias its box centre towards
    // the crest to see past the concave root. Check membership below.
    fn seed(&self, h: f64) -> Result<V, KernelError> {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut n = 0;
        let mut crest = [0.; 3];
        for i in 0..81 {
            for j in 0..4 {
                let mut q = [1, 3, 9, 27].map(|l| ((i / l) % 3) as f64 * 0.5);
                if q[j] != 0. {
                    continue;
                }
                let a = self.source(q)[0] - h;
                q[j] = 1.;
                let b = self.source(q)[0] - h;
                if a * b > 0. {
                    continue;
                }
                let eval = |t| {
                    let mut q = q;
                    q[j] = t;
                    self.source(q)
                };
                let u = if a == 0. {
                    0.
                } else if b == 0. {
                    1.
                } else {
                    bracketed_root(|u| Some(eval(u)[0] - h), 0., a, 1., b, 1e-12)
                };
                let p = eval(u);
                if p[2] > crest[2] {
                    crest = p;
                }
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
                n += 1;
            }
        }
        if n == 0 {
            return Err(fail());
        }
        Ok(add(scale(add(lo, hi), 0.375), scale(crest, 0.25)))
    }

    // Some means the point is inside. Its payload is a spin estimate
    // used only for starting Newton on the next ray.
    // Only the lift on this half plane. As Y increases, the polar
    // angle before undoing the observer stays in the same half circle
    // (the height has fixed sign).
    fn spin(&self, h: f64, [x, y, z]: V) -> Result<Option<f64>, KernelError> {
        let s = self.s;
        let rho = x.dhypot(y);
        let cut = Cut { s, rho, z };
        if !cut.in_range() || x <= 0. || y <= 0. {
            return Ok(None);
        }
        let phi = y.datan2(x);
        let y_at = |t: f64| rho * (phi + s.ratio * t).clamp(0., FRAC_PI_2).dsin();
        let [l, r] = s.roll.map(y_at);
        for [a, b] in cut.supports_in([l.min(r), l.max(r)]) {
            let g = z.datan2(0.5 * (a + b) - s.origin[1]);
            let j = ((h - g) / TAU).round();
            let side = |y: f64| {
                let x = cut.x(y);
                let t = (y.datan2(x) - phi) / s.ratio;
                let r = cut.r(y);
                let g = s.alpha + z.datan2(y - s.origin[1]);
                let time = |i: usize| g - s.band.walls[i].angle(r, x - s.origin[0]) + TAU * j;
                let wall = if time(3) > t { Some(3) } else if time(2) < t { Some(2) } else { None };
                (wall, t)
            };
            let (wall, t) = side(a);
            let Some(wall) = wall else { return Ok(Some(t)) };
            // The angular limits are strictly ordered. Opposite failures
            // imply a feasible spin in between by continuity. We need
            // only a starting guess for continuation in that case.
            let (other, t) = side(b);
            if other != Some(wall) {
                return Ok(Some(t));
            }
            // Both endpoints violate the same inequality. Only an
            // extremum of that flank minus the observer spin can help.
            let mut cuts = Vec::new();
            cut.critical_levels([a, b], s.band.walls[wall], &[1. / s.ratio], &mut cuts)?;
            for y in cuts {
                let (other, t) = side(y);
                if other != Some(wall) {
                    return Ok(Some(t));
                }
            }
        }
        Ok(None)
    }
}
fn bits(i: usize) -> [f64; 4] {
    [0, 1, 2, 3].map(|k| ((i >> k) & 1) as f64)
}

// On a regular swept edge or a pose boundary, two constraints vanish
// together. Continue that intersection to the next ray as a hint only.
#[derive(Clone, Copy)]
struct Hit {
    d: f64,
    t: f64,
    walls: [usize; 2],
}

struct Ray<'a> {
    s: &'a BandSweep,
    h: f64,
    origin: V,
    dir: V,
}

impl Ray<'_> {
    // Constraint value and partials with respect to distance and spin.
    // Rows 0..6 follow Generator numbering. The last two fix the pose
    // at either end of the roll. Orientation is immaterial for zeros.
    fn equations(&self, d: f64, t: f64) -> [V; 8] {
        let s = self.s;
        let [x, y, z] = add(self.origin, scale(self.dir, d));
        let [u, v, w] = self.dir;
        let (sn, cs) = (s.ratio * t).dsin_cos();
        let (x, y) = (x * cs - y * sn, x * sn + y * cs);
        let (dx, dy) = (u * cs - v * sn, u * sn + v * cs);
        let (tx, ty) = (-s.ratio * y, s.ratio * x);
        let (x, y) = (x - s.origin[0], y - s.origin[1]);
        let r = y.dhypot(z);
        let g = z.datan2(y);
        let angle = s.alpha + g + TAU * ((self.h - g) / TAU).round() - t;
        let (dr, tr) = ((y * dy + z * w) / r, y * ty / r);
        let (dg, tg) = ((y * w - z * dy) / (r * r), -z * ty / (r * r) - 1.);
        let mut eq = [[0.; 3]; 8];
        for (i, p) in s.band.walls.iter().enumerate() {
            eq[i] = [
                p.at(r, x, angle),
                p.a * dr + p.b * dx + p.c * dg,
                p.a * tr + p.b * tx + p.c * tg,
            ];
        }
        for i in 0..2 {
            eq[4 + i] = [x - s.band.ends[i], dx, tx];
            eq[6 + i] = [t - s.roll[i], 0., 1.];
        }
        eq
    }

    fn hit(&self, d: f64, t: f64) -> Hit {
        let eq = self.equations(d, t);
        // Compare residuals in length units, including at the roll limits.
        let speed = self.s.ratio.abs() * self.s.radial[1];
        let mut best = [f64::INFINITY; 2];
        let mut walls = [0, 1];
        for (i, row) in eq.iter().enumerate() {
            let v = row[0].abs() * if i >= 6 { speed } else { 1. };
            if v < best[0] {
                best = [v, best[0]];
                walls = [i, walls[0]];
            } else if v < best[1] {
                best[1] = v;
                walls[1] = i;
            }
        }
        let i = walls[0];
        // A small normal speed suggests a smooth envelope instead.
        // This relative threshold only selects which equation to try.
        if i < 4 && eq[i][2].abs() < 0.005 * (speed + self.s.band.walls[i].c.abs()) {
            walls[1] = i;
        }
        Hit { d, t, walls }
    }

    fn predict(&self, hit: Hit, accuracy: f64) -> Option<f64> {
        let Hit { mut d, mut t, walls: [i, j] } = hit;
        for _ in 0..6 {
            let f = self.equations(d, t);
            let [a, b, c] = f[i];
            let [e, g, h] = if i == j {
                // At a smooth contact the second equation is zero
                // normal velocity. Differentiate it for the hint only.
                let delta = 1e-6 / self.s.ratio.abs().max(1.);
                let ft = self.equations(d, t + delta)[i];
                [c, (ft[1] - b) / delta, (ft[2] - c) / delta]
            } else {
                f[j]
            };
            let det = b * h - c * g;
            if det == 0. {
                return None;
            }
            let step = (c * e - a * h) / det;
            t += (a * g - b * e) / det;
            d += step;
            if !(d > 0. && d <= 2. * self.s.radial[1] && t.is_finite()) {
                return None;
            }
            if step.abs() < accuracy * 0.001 {
                // On the concave root, a ray grazing an axial end can
                // cross the boundary more than once. Use the original
                // search if the end is active or the seed is outside
                // the axial slab at this spin. Axial position is affine
                // along the ray at fixed spin.
                if i == 0 || j == 0 {
                    let (sn, cs) = (self.s.ratio * t).dsin_cos();
                    let x = cs * self.origin[0] - sn * self.origin[1] - self.s.origin[0];
                    let end = x + d * (cs * self.dir[0] - sn * self.dir[1]);
                    let [a, b] = self.s.band.ends;
                    if [i, j].iter().any(|&k| matches!(k, 4 | 5))
                        || !(a < x && x < b && a < end && end < b)
                    {
                        return None;
                    }
                }
                return Some(d);
            }
        }
        None
    }
}

impl RadialSolid for Turns<'_> {
    fn section(&self, h: f64) -> Result<RadialSection<'_>, KernelError> {
        let [_, x, r] = self.seed(h)?;
        let (sn, cs) = h.dsin_cos();
        let local = move |x: f64, r: f64| [x, self.centre + r * cs, r * sn];
        if self.spin(h, local(x, r))?.is_none() {
            return Err(KernelError::new(Kind::Unproved, format!("no interior section seed at {h}")));
        }
        let s = self.s;
        let reach = s.radial[1] * 2.;
        let last = Cell::new(None);
        Ok(RadialSection {
            origin: s.frame.at(local(x, r)),
            axes: [s.frame.x, s.frame.dir([0., cs, sn])],
            radius: Box::new(move |[u, v], accuracy| {
                let hi = if v < 0. { reach.min(-r / v) } else { reach };
                let point = |d| local(x + u * d, r + v * d);
                let ray = Ray { s, h, origin: local(x, r), dir: [u, v * cs, v * sn] };
                let guess = last.get().and_then(|hit| ray.predict(hit, accuracy));
                let (d, t) = exit::locate(hi, accuracy, guess, |d| self.spin(h, point(d)))?;
                last.set(t.map(|t| ray.hit(d, t)));
                Ok(d)
            }),
        })
    }
}

impl BandSweep {
    /// Compile a spiral with star-shaped transverse sections to a spline solid.
    ///
    /// Requires one continuous thread with a common bore axis, both
    /// tips at parameter-box corners and no overlapping turns. These
    /// are preconditions. The sampled checks of [crate::compile_sections]
    /// apply. The original analytical solid is unchanged.
    pub fn brep(&self, deflection: f64) -> Result<Brep, KernelError> {
        let m = Turns::new(self)?;
        let mut cuts = m.corners.map(|p| p[0]).to_vec();
        ordered(&mut cuts);
        let poles = [cuts[0], cuts[cuts.len() - 1]].map(|h| {
            let [_, x, r] = m.corners.iter().find(|p| p[0] == h).copied().unwrap();
            let (sn, cs) = h.dsin_cos();
            self.frame.at([x, m.centre + r * cs, r * sn])
        });
        // Include every box-corner event and seed each turn with
        // at least 16 sectors before adaptive station refinement.
        let mut stations = Vec::new();
        for w in cuts.windows(2) {
            let n = ((w[1] - w[0]) / (TAU / 16.)).ceil() as usize;
            if n > 4095 - stations.len() {
                return Err(fail());
            }
            for i in 0..n {
                stations.push(w[0] + (w[1] - w[0]) * i as f64 / n as f64)
            }
        }
        stations.push(*cuts.last().unwrap());
        crate::analytical::compile_sections(&m, &stations, poles, deflection)
    }
}
