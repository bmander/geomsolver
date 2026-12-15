//! A crossing witness for two parts of the same ruled fan.
//!
//! The split planner needs one off-rim point, never the entire curve.
//! Within one quintic piece use m ± h as the station parameters and
//! r ± h w as the two fractions. See RuledBranch.splitHorner,
//! splitRuling and dividedFold. Keep h fixed and bracket just m.

use crate::enclose::{add3, cross3, dot3, scale3, sub3, I3};
use crate::family::{Run, Sheet};
use crate::util::interval::Iv;

struct Pair {
    p: I3,
    q: I3,
    d: I3,
    e: I3,
}

impl Pair {
    // The two origins are p ± h q, their directions d ± h e.
    fn at(coeff: &[[Iv; 6]], m: Iv, z: Iv) -> Self {
        let split = |i: usize| {
            let mut a = coeff[i][5];
            let mut b = Iv::point(0.);
            for &c in coeff[i][..5].iter().rev() {
                (a, b) = (c + m * a + z * b, a + m * b);
            }
            (a, b)
        };
        let ends = [0, 3].map(|i| {
            let xyz: [_; 3] = std::array::from_fn(|k| split(i + k));
            (xyz.map(|v| v.0), xyz.map(|v| v.1))
        });
        let [(p, q), (a, b)] = ends;
        Self {
            p,
            q,
            d: sub3(a, p),
            e: sub3(b, q),
        }
    }

    fn gap(&self) -> Iv {
        dot3(self.q, cross3(self.d, self.e))
    }

    // At a root q + r e + w d = 0. Bound the reconstructed
    // fractions on the entire bracket, and the common point's
    // distance from the infinite line through the shared rim.
    fn inside(&self, h: Iv, rim: &Self, clearance: f64) -> bool {
        let n = cross3(self.d, self.e);
        let nn = dot3(n, n);
        if !(nn.lo() > 0.) {
            return false;
        }
        let r = dot3(cross3(self.q, self.d), n) / nn;
        let w = dot3(cross3(self.e, self.q), n) / nn;
        if ![r - h * w, r + h * w]
            .iter()
            .all(|u| u.lo() > 0. && u.hi() < 1.)
        {
            return false;
        }
        let x = add3(add3(self.p, scale3(self.d, r)), scale3(self.e, h * h * w));
        let off = cross3(sub3(x, rim.p), rim.d);
        dot3(rim.d, rim.d).lo() > 0.
            && dot3(off, off).lo() > (Iv::point(clearance).square() * dot3(rim.d, rim.d)).hi()
    }
}

/// Whether a pair of interior points on opposite sides of `at`
/// provably coincide farther than `clearance` from the shared rim.
/// A strict sign change gives existence by continuity. Failure to
/// bracket or to separate from the rim leaves the old search intact.
pub fn crosses(sheet: &Sheet, [lo, at, hi]: [f64; 3], clearance: f64) -> bool {
    if !matches!(sheet.run, Run::Line)
        || sheet.is_ring()
        || sheet.closed
        || !(lo < at && at < hi && clearance.is_finite() && clearance >= 0.)
    {
        return false;
    }
    let spans = &sheet.stations.spans;
    let j = spans.partition_point(|s| s[1] < at);
    let Some(&[a, b]) = spans.get(j) else {
        return false;
    };
    let reach = (at - lo.max(a)).min(hi.min(b) - at);
    if !(reach > 0.) {
        return false;
    }
    let coeff = sheet.coefficients(j);
    let half = (Iv::point(b) - Iv::point(a)).times(0.5);
    let local = |s: Iv| (s - (Iv::point(a) + Iv::point(b)).times(0.5)) / half;
    let rim = Pair::at(coeff, local(Iv::point(at)), Iv::point(0.));
    // Trials only. All decisions that establish a crossing use
    // outward intervals, including enclosure of the two times.
    for fraction in [0.5, 0.125, 0.03125] {
        let step = reach * fraction;
        let (mut l, mut u) = (at - 0.5 * step, at + 0.5 * step);
        let times = Iv::new(l, u);
        let left = times - Iv::point(step);
        let right = times + Iv::point(step);
        if !(left.lo() > lo.max(a) && left.hi() < at && right.lo() > at && right.hi() < hi.min(b)) {
            continue;
        }
        let h = Iv::point(step) / half;
        let pair = |t| Pair::at(coeff, local(t), h.square());
        let sign = |t| {
            let x = pair(Iv::point(t)).gap();
            if x.lo() > 0. {
                1
            } else if x.hi() < 0. {
                -1
            } else {
                0
            }
        };
        let side = sign(l);
        if side == 0 || sign(u) != -side {
            continue;
        }
        for _ in 0..36 {
            let mid = 0.5 * (l + u);
            match sign(mid) {
                // The root can be exactly at the midpoint. Keep
                // bracketing it instead of assigning it a sign.
                0 => {
                    let (a, b) = (0.5 * (l + mid), 0.5 * (u + mid));
                    if sign(a) != side || sign(b) != -side {
                        break;
                    }
                    (l, u) = (a, b);
                }
                s if s == side => l = mid,
                _ => u = mid,
            }
        }
        if pair(Iv::new(l, u)).inside(h, &rim, clearance) {
            return true;
        }
    }
    false
}
