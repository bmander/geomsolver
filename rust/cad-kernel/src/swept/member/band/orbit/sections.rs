//! Radial half planes through a line inside the bore. Use a continuous
//! lift of polar angle to distinguish neighbouring turns of the thread.
use super::*;
use crate::analytical::{RadialSection, RadialSolid};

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

    // Only the lift on this half plane. As Y increases, the polar
    // angle before undoing the observer stays in the same half circle
    // (the height has fixed sign).
    fn inside(&self, h: f64, [x, y, z]: V) -> Result<bool, KernelError> {
        let s = self.s;
        let rho = x.dhypot(y);
        let cut = Cut { s, rho, z };
        if !cut.in_range() || x <= 0. || y <= 0. {
            return Ok(false);
        }
        let phi = y.datan2(x);
        let y_at = |t: f64| rho * (phi + s.ratio * t).clamp(0., FRAC_PI_2).dsin();
        let [l, r] = s.roll.map(y_at);
        for [a, b] in cut.supports() {
            let (a, b) = (a.max(l.min(r)), b.min(l.max(r)));
            if a > b {
                continue;
            }
            let g = z.datan2(0.5 * (a + b) - s.origin[1]);
            let j = ((h - g) / TAU).round();
            let value = |i: usize, y: f64| {
                let t = (y.datan2(cut.x(y)) - phi) / s.ratio;
                cut.time(y, s.band.walls[i]) + TAU * j - t
            };
            let fits = |y| value(3, y) <= 0. && value(2, y) >= 0.;
            if fits(a) || fits(b) {
                return Ok(true);
            }
            // The two flank tests are strictly ordered. A continuous
            // interval has a feasible point iff each holds somewhere.
            let mut cuts = vec![a, b];
            for i in [2, 3] {
                cut.critical([a, b], s.band.walls[i], &mut cuts)?
            }
            if cuts.iter().any(|&y| value(3, y) <= 0.) && cuts.iter().any(|&y| value(2, y) >= 0.) {
                return Ok(true);
            }
        }
        Ok(false)
    }
}
fn bits(i: usize) -> [f64; 4] {
    [0, 1, 2, 3].map(|k| ((i >> k) & 1) as f64)
}

impl RadialSolid for Turns<'_> {
    fn section(&self, h: f64) -> Result<RadialSection<'_>, KernelError> {
        let [_, x, r] = self.seed(h)?;
        let (sn, cs) = h.dsin_cos();
        let local = move |x: f64, r: f64| [x, self.centre + r * cs, r * sn];
        if !self.inside(h, local(x, r))? {
            return Err(KernelError::new(Kind::Unproved, format!("no interior section seed at {h}")));
        }
        let s = self.s;
        let reach = s.radial[1] * 2.;
        Ok(RadialSection {
            origin: s.frame.at(local(x, r)),
            axes: [s.frame.x, s.frame.dir([0., cs, sn])],
            radius: Box::new(move |[u, v], accuracy| {
                let mut lo = 0.;
                let mut hi = reach;
                if v < 0. {
                    hi = hi.min(-r / v)
                }
                for _ in 0..54 {
                    if hi - lo <= accuracy {
                        break;
                    }
                    let m = 0.5 * (lo + hi);
                    if self.inside(h, local(x + u * m, r + v * m))? {
                        lo = m
                    } else {
                        hi = m
                    }
                }
                Ok(0.5 * (lo + hi))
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
