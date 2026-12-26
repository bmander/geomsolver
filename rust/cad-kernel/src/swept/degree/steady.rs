//! A path taken without rests, before anything is swept along it.
//!
//! What a tool sweeps is the set of its poses, and not when it is in them.
//! Where a path comes to rest every point has no velocity, and the contact
//! equation holds all over the tool. Here such a path is given another time,
//! in which it goes on at a speed that is not nought: if it rests at `r` like
//! `(t - r)^m`, the time `x` with `dx/dt` in proportion to `|t - r|^m`.
//!
//! A path that turns back at a rest runs through poses it has been in. The
//! stretch that holds the other is kept.
use crate::{
    trajectory::{Motion, Path, Pose, Trajectory, Twist},
    util::space::*,
    KernelError, V,
};
use std::sync::Arc;

/// Nearer a rest than this, in parts of the path, rates are averages of their
/// own rates and not quotients of what vanishes.
const CLOSE: f64 = 0.02;

/// A path over `span`, in the time its rests ask for.
#[derive(Debug)]
struct Steady {
    path: Trajectory,
    span: [f64; 2],
    /// Where it rests, and to what order.
    rests: Vec<(f64, i32)>,
    /// `x` at the ends of even cells of `t`, up to the whole.
    table: Vec<f64>,
}
const CELLS: usize = 64;
/// Gauss's points and weights on [0, 1].
const GAUSS: [(f64, f64); 4] = [
    (0.06943184420297371, 0.17392742256872692),
    (0.33000947820757187, 0.32607257743127307),
    (0.6699905217924281, 0.32607257743127307),
    (0.9305681557970262, 0.17392742256872692),
];

impl Steady {
    fn new(path: Trajectory, span: [f64; 2], rests: Vec<(f64, i32)>) -> Self {
        let mut s = Self { path, span, rests, table: vec![0.] };
        for k in 0..CELLS {
            let x = s.table[k] + s.over(s.cell(k), s.cell(k + 1));
            s.table.push(x);
        }
        s
    }
    fn cell(&self, k: usize) -> f64 {
        self.span[0] + (self.span[1] - self.span[0]) * k as f64 / CELLS as f64
    }
    /// How fast the new time goes, but for its scale. A polynomial.
    fn rate(&self, t: f64) -> f64 {
        self.rests.iter().map(|&(r, m)| (t - r).abs().powi(m)).product()
    }
    fn over(&self, a: f64, b: f64) -> f64 {
        GAUSS.iter().map(|(x, w)| w * self.rate(a + (b - a) * x)).sum::<f64>() * (b - a)
    }
    /// The path's own time at `x` of [0, 1], and the scale of the new one.
    fn time(&self, x: f64) -> (f64, f64) {
        let whole = self.table[CELLS];
        let want = x.clamp(0., 1.) * whole;
        let k = self.table.partition_point(|&y| y <= want).clamp(1, CELLS) - 1;
        let (from, mut lo, mut hi) = (self.cell(k), self.cell(k), self.cell(k + 1));
        if x <= 0. || x >= 1. {
            return (self.span[(x >= 1.) as usize], whole);
        }
        let want = want - self.table[k];
        let mut t = self.guess(want, k);
        let mut last = f64::INFINITY;
        for _ in 0..60 {
            let off = self.over(from, t) - want;
            // As near as it can be told: another step would only bisect away.
            if (off / self.rate(t)).abs() <= 1e-16 {
                break;
            }
            if off > 0. { hi = t } else { lo = t }
            let next = t - off / self.rate(t);
            let next = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
            // Steps that no longer shrink are the rounding's.
            let step = (next - t).abs();
            t = next;
            if step <= 1e-15 || (step < 1e-11 && step >= 0.5 * last) {
                break;
            }
            last = step;
        }
        (t, whole)
    }
    /// About where the time has gone on by `y` past the start of cell `k`:
    /// the cubic of its ends and of its rates there, where there is no rest.
    fn guess(&self, y: f64, k: usize) -> f64 {
        let (a, b) = (self.cell(k), self.cell(k + 1));
        let whole = self.table[k + 1] - self.table[k];
        let f = y / whole;
        let [l, r] = [a, b].map(|t| whole / (self.rate(t) * (b - a)));
        let t = f + f * (1. - f) * ((l - 1.) * (1. - f) - (r - 1.) * f);
        if l < 3. && r < 3. { a + (b - a) * t.clamp(0., 1.) } else { 0.5 * (a + b) }
    }
    /// The rest `t` is close to.
    fn rest(&self, t: f64) -> Option<(f64, i32)> {
        let near = CLOSE * (self.span[1] - self.span[0]);
        self.rests.iter().copied().find(|(r, _)| (t - r).abs() < near)
    }
    /// The twist on the body per unit of the new time.
    fn twist(&self, t: f64, whole: f64) -> Result<Twist, KernelError> {
        let twist = |t: f64| self.path.at(t).map(Twist::body);
        let Some((r, m)) = self.rest(t) else {
            let w = twist(t)?;
            let k = whole / self.rate(t);
            return Ok(Twist { omega: scale(w.omega, k), v0: scale(w.v0, k) });
        };
        let others: f64 = self.rests.iter().filter(|o| o.0 != r).map(|&(o, m)| (t - o).abs().powi(m)).product();
        let away = if r <= self.span[0] || t > r { 1. } else { -1. };
        let k = whole / others;
        if m == 1 {
            // The twist over the time since the rest is its rate's mean.
            let mut sum = Twist { omega: [0.; 3], v0: [0.; 3] };
            for (x, w) in GAUSS {
                let d = rate(&self.path, r + (t - r) * x)?;
                sum.omega = add(sum.omega, scale(d.omega, w));
                sum.v0 = add(sum.v0, scale(d.v0, w));
            }
            return Ok(Twist { omega: scale(sum.omega, k * away), v0: scale(sum.v0, k * away) });
        }
        // So near the rest the path has gone nowhere, and goes as it will.
        let least = 1e-4 * (self.span[1] - self.span[0]);
        let far = if (t - r).abs() < least { r + away * least } else { t };
        let w = twist(far)?;
        let k = k / (far - r).abs().powi(m);
        Ok(Twist { omega: scale(w.omega, k), v0: scale(w.v0, k) })
    }
}

/// The rate of a path's twist on the body.
fn rate(path: &Trajectory, t: f64) -> Result<Twist, KernelError> {
    let at = |p: V| path.body_velocity_rate(t, p).ok_or_else(|| KernelError::failed("need an analytic body velocity derivative"));
    let v0 = at([0.; 3])?;
    let [x, y] = [at([1., 0., 0.])?, at([0., 1., 0.])?].map(|v| sub(v, v0));
    // The velocity is w x p + v, so its rate is the same of theirs.
    Ok(Twist { omega: [y[2], -x[2], x[1]], v0 })
}

impl Path for Steady {
    fn at(&self, x: f64) -> Result<Motion, KernelError> {
        let (t, whole) = self.time(x);
        if self.rest(t).is_none() {
            return Ok(self.path.at(t)?.paced(whole / self.rate(t)));
        }
        let Pose { r, p } = self.path.pose(t)?;
        let w = self.twist(t, whole)?;
        let turned = |v: V| [0, 1, 2].map(|i| dot(r[i], v));
        // The body's velocities of the origin and of each axis, in the world.
        let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| turned(cross(w.omega, e)));
        let dr = [0, 1, 2].map(|i| [0, 1, 2].map(|j| axes[j][i]));
        Ok(Motion::of_parts(r, dr, p, turned(w.v0)))
    }
    fn pose(&self, x: f64) -> Result<Pose, KernelError> {
        self.path.pose(self.time(x).0)
    }
    fn body_velocity_rate(&self, x: f64, p: V) -> Option<V> {
        let (t, whole) = self.time(x);
        // With k = dt/dx the velocity is k v, and dk/dt = -k sum m / (t - r).
        let read = |t: f64| -> Option<V> {
            let k = whole / self.rate(t);
            let v = Twist::body(self.path.at(t).ok()?).velocity(p);
            let slows: f64 = self.rests.iter().map(|&(r, m)| m as f64 / (t - r)).sum();
            Some(scale(sub(self.path.body_velocity_rate(t, p)?, scale(v, slows)), k * k))
        };
        // The two terms take each other away as a rest is come to. From just
        // out of it the rate is carried in, by the new time.
        let out = 1e-3 * (self.span[1] - self.span[0]);
        let Some(&(r, m)) = self.rests.iter().find(|(r, _)| (t - r).abs() < out) else {
            return read(t);
        };
        let away = if r <= self.span[0] || t > r && r < self.span[1] { out } else { -out };
        let (a, b) = (read(r + away)?, read(r + 2. * away)?);
        let gone = |f: f64| f.powi(m + 1);
        let f = (gone((t - r).abs() / out) - 1.) / (gone(2.) - 1.);
        Some(add(a, scale(sub(b, a), f)))
    }
}

/// `path` without rests, and without what it goes over again. `center` and
/// `radius` are a ball about the tool.
pub fn steady(path: &Trajectory, center: V, radius: f64) -> Result<Trajectory, KernelError> {
    const N: usize = 1024;
    let speed = |t: f64| -> Result<f64, KernelError> {
        let w = Twist::body(path.at(t)?);
        Ok(norm(w.velocity(center)).hypot(radius * norm(w.omega)))
    };
    let at = |i: usize| i as f64 / N as f64;
    let speeds = (0..=N).map(|i| speed(at(i))).collect::<Result<Vec<_>, _>>()?;
    let most = speeds.iter().fold(0f64, |a, b| a.max(*b));
    if !(most > 0.) {
        return Err(KernelError::failed("the tool does not move"));
    }
    let mut rests: Vec<(f64, i32)> = vec![];
    for i in 0..=N {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(N));
        if speeds[i] > speeds[a] || speeds[i] > speeds[b] || speeds[i] > 0.05 * most {
            continue;
        }
        let g = 0.5 * (5f64.sqrt() - 1.);
        let (mut l, mut h) = (at(a), at(b));
        while h - l > 1e-14 {
            let (x, y) = (h - g * (h - l), l + g * (h - l));
            if speed(x)? < speed(y)? { h = y } else { l = x }
        }
        let mut t = 0.5 * (l + h);
        for end in [0., 1.] {
            if (t - end).abs() < 1e-9 { t = end }
        }
        if speed(t)? > 1e-9 * most || rests.iter().any(|r| (r.0 - t).abs() < 1e-6) {
            continue;
        }
        // Its order, from how the speed goes at two distances.
        let away = if t > 0.5 { -1. } else { 1. };
        let order = (speed(t + away * 2e-3)? / speed(t + away * 1e-3)?).log2().round().clamp(1., 8.);
        rests.push((t, order as i32));
    }
    if rests.is_empty() {
        return Ok(path.clone());
    }
    let twist = |t: f64| path.at(t).map(Twist::body);
    // Where it turns back it ends, and starts again.
    let mut legs: Vec<[f64; 2]> = vec![[0., 1.]];
    for &(r, _) in &rests {
        if r <= 0. || r >= 1. {
            continue;
        }
        let (a, b) = (twist(r - 1e-4)?, twist(r + 1e-4)?);
        let along = dot(a.velocity(center), b.velocity(center)) + radius * radius * dot(a.omega, b.omega);
        if along < 0. {
            let last = legs.last_mut().unwrap();
            let end = last[1];
            last[1] = r;
            legs.push([r, end]);
        }
    }
    let mut kept = legs[0];
    for &leg in &legs[1..] {
        kept = longer(path, kept, leg, center, radius)?;
    }
    let inside = rests.into_iter().filter(|r| r.0 >= kept[0] && r.0 <= kept[1]).collect();
    Ok(Trajectory::General(Arc::new(Steady::new(path.clone(), kept, inside))))
}

/// Of two legs that meet where the path turns back, the one that holds the
/// poses of the other.
fn longer(path: &Trajectory, a: [f64; 2], b: [f64; 2], center: V, radius: f64) -> Result<[f64; 2], KernelError> {
    let apart = |s: &Pose, t: &Pose| -> f64 {
        let turn: f64 = s.r.iter().flatten().zip(t.r.iter().flatten()).map(|(x, y)| (x - y).powi(2)).sum();
        distance(s.point(center), t.point(center)).hypot(radius * turn.sqrt())
    };
    // The pose nearest one of `of`'s, among a leg's.
    let nearest = |p: &Pose, leg: [f64; 2]| -> Result<f64, KernelError> {
        let at = |i: f64| leg[0] + (leg[1] - leg[0]) * i / 256.;
        let read = |t: f64| path.pose(t).map(|q| apart(p, &q));
        let all = (0..=256).map(|i| read(at(i as f64))).collect::<Result<Vec<_>, _>>()?;
        let k = (0..=256).min_by(|&i, &j| all[i].total_cmp(&all[j])).unwrap() as f64;
        let (mut l, mut h) = (at((k - 1.).max(0.)), at((k + 1.).min(256.)));
        let g = 0.5 * (5f64.sqrt() - 1.);
        while h - l > 1e-13 {
            let (x, y) = (h - g * (h - l), l + g * (h - l));
            if read(x)? < read(y)? { h = y } else { l = x }
        }
        read(0.5 * (l + h))
    };
    let within = |leg: [f64; 2], of: [f64; 2]| -> Result<bool, KernelError> {
        for i in 0..=12 {
            let t = leg[0] + (leg[1] - leg[0]) * i as f64 / 12.;
            if nearest(&path.pose(t)?, of)? > 1e-7 * radius {
                return Ok(false);
            }
        }
        Ok(true)
    };
    if within(b, a)? {
        Ok(a)
    } else if within(a, b)? {
        Ok(b)
    } else {
        Err(KernelError::failed("the path turns back at a cusp, and not along itself"))
    }
}

#[test]
fn a_path_that_rests_goes_on_in_its_own_time() {
    // Out, at rest at both ends, by a cubic whose middle controls are its ends.
    let ends = [[0.; 3], [30., 6., -9.]];
    let eased = Trajectory::bezier_tumble([0.; 3], [ends[0], ends[0], ends[1], ends[1]], [0.; 3]).unwrap();
    let path = steady(&eased, [0.; 3], 5.).unwrap();
    let speed = |x: f64| norm(Twist::body(path.at(x).unwrap()).v0);
    let whole = norm(ends[1]);
    for i in 0..=1000 {
        let x = i as f64 / 1000.;
        assert!((speed(x) - whole).abs() < 1e-9 * whole, "{x}: {}", speed(x));
        let p = path.pose(x).unwrap().p;
        assert!(distance(p, scale(ends[1], x)) < 1e-9 * whole, "{x}: {p:?}");
    }
    // One that never rests is the one it was given.
    let even = Trajectory::bezier_tumble([0.; 3], [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 1., 0.]], [0.; 3]).unwrap();
    assert!(!format!("{:?}", steady(&even, [0.; 3], 5.).unwrap()).contains("Steady"));
}

#[test]
fn a_path_that_turns_back_is_the_way_out() {
    // Along x by 3 t (1 - t) 40 / 3: out to 10 at the middle and home.
    let at = |x: f64| [x, 0., 0.];
    let back = Trajectory::bezier_tumble([0.; 3], [at(0.), at(40. / 3.), at(40. / 3.), at(0.)], [0.; 3]).unwrap();
    let path = steady(&back, [0.; 3], 5.).unwrap();
    let ends = [0., 1.].map(|x| path.pose(x).unwrap().p[0]);
    assert!(ends[0].abs() < 1e-9 && (ends[1] - 10.).abs() < 1e-9, "{ends:?}");
}

#[test]
fn the_rate_of_a_velocity_is_what_its_differences_come_to() {
    let at = [[0.; 3], [0.; 3], [20., 4., 1.], [30., 6., -9.]];
    let eased = Trajectory::bezier_tumble([0.; 3], at, [0.; 3]).unwrap();
    let path = steady(&eased, [0.; 3], 5.).unwrap();
    let p = [3., -1., 2.];
    let v = |x: f64| Twist::body(path.at(x).unwrap()).velocity(p);
    for i in 1..40 {
        let (x, h) = (i as f64 / 40., 1e-5);
        let near = scale(sub(v(x + h), v(x - h)), 0.5 / h);
        let got = path.body_velocity_rate(x, p).unwrap();
        assert!(distance(got, near) < 1e-5 * (1. + norm(near)), "{x}: {got:?} against {near:?}");
    }
}
