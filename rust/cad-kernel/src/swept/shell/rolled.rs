//! A motion read once for all that is asked of it.
//!
//! A sheet is read where it is at millions of times, and a motion that is
//! only a rule for evaluating it is most of what that costs. It is smooth,
//! so over a short enough stretch of it a polynomial is the motion itself to
//! rounding. A stretch where none is, because the motion turns a corner
//! there or is not told so closely, is left to be read from the motion.
use crate::{
    trajectory::{Pose, Trajectory, Twist},
    util::{par, space::*},
    V,
};
use std::f64::consts::PI;

/// The terms of a polynomial, and the numbers it gives: the pose, the twist
/// on the body, and that twist's rate.
const N: usize = 16;
const M: usize = 24;
type Read = [f64; M];
/// Stretches to begin with, and how often one is halved.
const STRETCHES: usize = 16;
const HALVED: usize = 8;
/// How far past its ends a motion is asked for: a net goes on past its trims.
const PAST: f64 = 0.05;

struct Stretch {
    from: f64,
    to: f64,
    /// Of Chebyshev's polynomials over it.
    terms: [Read; N],
}

/// Where a tool is, how it moves there, and the rate of that.
#[derive(Clone, Copy)]
pub struct Beat {
    pub pose: Pose,
    pub twist: Twist,
    pub rate: Twist,
}

pub struct Rolled {
    stretches: Vec<Stretch>,
    /// What it starts and stops with is asked for by itself, all along a cap.
    ends: [Option<Beat>; 2],
}

impl Beat {
    fn of(f: &Read) -> Beat {
        let v = |k: usize| [f[3 * k], f[3 * k + 1], f[3 * k + 2]];
        let r = [0, 1, 2].map(|i| [f[i], f[3 + i], f[6 + i]]);
        Beat {
            pose: Pose { r, p: v(3) },
            twist: Twist { omega: v(4), v0: v(5) },
            rate: Twist { omega: v(6), v0: v(7) },
        }
    }
}

fn read(path: &Trajectory, t: f64) -> Option<Read> {
    let m = path.at(t).ok()?;
    let w = Twist::body(m);
    let at = |p: V| path.body_velocity_rate(t, p);
    let v0 = at([0.; 3])?;
    // The velocity is w x p + v, so its rate is the same of theirs.
    let (x, y) = (sub(at([1., 0., 0.])?, v0), sub(at([0., 1., 0.])?, v0));
    let origin = m.point([0.; 3]);
    let turned = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| m.vector(e));
    let all = [turned[0], turned[1], turned[2], origin, w.omega, w.v0, [y[2], -x[2], x[1]], v0];
    let all: Read = std::array::from_fn(|i| all[i / 3][i % 3]);
    all.iter().all(|x| x.is_finite()).then_some(all)
}

impl Stretch {
    fn of(path: &Trajectory, [from, to]: [f64; 2], size: f64) -> Option<Stretch> {
        let at = |x: f64| read(path, from + (to - from) * 0.5 * (1. + x));
        let angle = |j: usize| PI * (j as f64 + 0.5) / N as f64;
        let mut seen = [[0.; M]; N];
        for (j, s) in seen.iter_mut().enumerate() {
            *s = at(angle(j).cos())?;
        }
        let mut s = Stretch { from, to, terms: [[0.; M]; N] };
        for (k, c) in s.terms.iter_mut().enumerate() {
            for (j, f) in seen.iter().enumerate() {
                let w = (k as f64 * angle(j)).cos() * if k == 0 { 1. } else { 2. } / N as f64;
                (0..M).for_each(|i| c[i] += w * f[i]);
            }
        }
        // Each three numbers against the most the tool's own points would
        // see of them.
        let most = |k: usize| seen.iter().fold(0f64, |m, f| m.max(norm([f[3 * k], f[3 * k + 1], f[3 * k + 2]])));
        let of = |turn: usize, along: usize, close: f64| {
            let all = close * (size * most(turn) + most(along));
            (all / size, all)
        };
        let ((w, v), (dw, dv)) = (of(4, 5, 1e-12), of(6, 7, 1e-10));
        let close = [1e-13, 1e-13, 1e-13, 1e-13 * (size + most(3)), w, v, dw, dv];
        // Between where it was read, and at both ends.
        for j in 0..=N {
            let x = (PI * j as f64 / N as f64).cos();
            let (f, g) = (at(x)?, s.eval(x));
            if (0..M).any(|i| (f[i] - g[i]).abs() > close[i / 3]) {
                return None;
            }
        }
        Some(s)
    }
    /// Clenshaw's sum at `x` of [-1, 1].
    fn eval(&self, x: f64) -> Read {
        let (mut b, mut c) = ([0.; M], [0.; M]);
        for k in (1..N).rev() {
            let a: Read = std::array::from_fn(|i| self.terms[k][i] + 2. * x * b[i] - c[i]);
            c = b;
            b = a;
        }
        std::array::from_fn(|i| self.terms[0][i] + x * b[i] - c[i])
    }
}

impl Rolled {
    /// `path` over [0, 1] and a little past it, for a tool of that size.
    pub fn new(path: &Trajectory, size: f64) -> Rolled {
        fn part(path: &Trajectory, over: [f64; 2], size: f64, left: usize, out: &mut Vec<Stretch>) {
            if let Some(s) = Stretch::of(path, over, size) {
                out.push(s);
            } else if left > 0 {
                let middle = 0.5 * (over[0] + over[1]);
                part(path, [over[0], middle], size, left - 1, out);
                part(path, [middle, over[1]], size, left - 1, out);
            }
        }
        // It may turn a corner at its own ends, so no stretch runs over one.
        let at = |i: usize| match i {
            0 => -PAST,
            i if i > STRETCHES + 1 => 1. + PAST,
            i => (i - 1) as f64 / STRETCHES as f64,
        };
        let parts = par::indices(STRETCHES + 2, |i| {
            let mut out = vec![];
            part(path, [at(i), at(i + 1)], size, HALVED, &mut out);
            out
        });
        let ends = [0., 1.].map(|t| read(path, t).as_ref().map(Beat::of));
        Rolled { stretches: parts.into_iter().flatten().collect(), ends }
    }
    /// The motion at `t`, where it is held.
    pub fn at(&self, t: f64) -> Option<Beat> {
        if t == 0. || t == 1. {
            return self.ends[usize::from(t == 1.)];
        }
        let s = &self.stretches[self.stretches.partition_point(|s| s.from <= t).checked_sub(1)?];
        if !(t <= s.to) {
            return None;
        }
        Some(Beat::of(&s.eval(2. * (t - s.from) / (s.to - s.from) - 1.)))
    }
}

// A motion with a corner in its rate, as one eased in pieces has.
#[test]
fn a_motion_is_read_to_rounding_or_not_at_all() {
    use crate::{trajectory::{Motion, Path}, KernelError};
    #[derive(Debug)]
    struct Screw;
    impl Path for Screw {
        fn at(&self, t: f64) -> Result<Motion, KernelError> {
            let (s, c) = (3. * t).sin_cos();
            let bent = (t - 0.4).max(0.);
            Ok(Motion::of_parts(
                [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]],
                [[-3. * s, -3. * c, 0.], [3. * c, -3. * s, 0.], [0.; 3]],
                [bent * bent, 0., (5. * t).sin()],
                [2. * bent, 0., 5. * (5. * t).cos()],
            ))
        }
        fn body_velocity_rate(&self, t: f64, _: V) -> Option<V> {
            let (s, c) = (3. * t).sin_cos();
            let v = 2. * (t - 0.4).max(0.);
            let a = if t > 0.4 { 2. } else { 0. };
            // Of the turn back by 3 t of the centre's velocity.
            Some([c * a - 3. * s * v, -s * a - 3. * c * v, -25. * (5. * t).sin()])
        }
    }
    let path = Trajectory::General(std::sync::Arc::new(Screw));
    let rolled = Rolled::new(&path, 2.);
    let mut held = 0;
    for i in -200..=5200 {
        let t = i as f64 / 5000.;
        let Some(b) = rolled.at(t) else {
            assert!((t - 0.4).abs() < 2. / (STRETCHES << HALVED) as f64, "{t}");
            continue;
        };
        held += 1;
        let p = [0.3, -0.7, 0.5];
        let m = path.at(t).unwrap();
        assert!(distance(b.pose.point(p), m.point(p)) < 1e-12, "{t}");
        assert!(distance(b.twist.velocity(p), Twist::body(m).velocity(p)) < 1e-10, "{t}");
        assert!(distance(b.rate.velocity(p), path.body_velocity_rate(t, p).unwrap()) < 1e-7, "{t}");
    }
    assert!(held > 5380);
}
