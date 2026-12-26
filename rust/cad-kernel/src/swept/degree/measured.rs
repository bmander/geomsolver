//! Rates measured of a motion that states none.
//!
//! What stands clear of a sweep is shown by how fast the tool is carried,
//! and a motion given only by its poses bounds that nowhere. Each entry of
//! its pose is fitted over short stretches in Chebyshev polynomials, whose
//! coefficients bound every derivative there. That is a measure and not a
//! proof: it holds for a motion that is smooth between the fit's stations.
//! Where the coefficients do not fall away it is not, and there is no bound.
use super::*;
use crate::util::interval::{Error as IntervalError, Interval};
use crate::trajectory::{Path, Pose, Extremes, Stretch};
use std::f64::consts::PI;
use std::sync::Arc;

const STRETCHES: usize = 64;
const TERMS: usize = 10;
/// Over what is measured.
const ROOM: f64 = 1.25;

/// Over one stretch: where the path is at its middle, and the most of the
/// first four derivatives of the turn and of the path.
#[derive(Debug)]
struct Rates {
    middle: V,
    turn: [f64; 4],
    path: [f64; 4],
}

#[derive(Debug)]
struct Measured {
    path: Trajectory,
    rates: Vec<Option<Rates>>,
}

/// The Chebyshev coefficients of the polynomial through `f` at the nodes.
fn coefficients(f: &[f64; TERMS]) -> [f64; TERMS] {
    std::array::from_fn(|k| {
        let sum: f64 = (0..TERMS).map(|i| f[i] * (PI * k as f64 * (i as f64 + 0.5) / TERMS as f64).cos()).sum();
        sum * if k == 0 { 1. } else { 2. } / TERMS as f64
    })
}

/// The coefficients of the derivative.
fn derived(c: &[f64; TERMS]) -> [f64; TERMS] {
    let mut d = [0.; TERMS];
    for k in (1..TERMS).rev() {
        d[k - 1] = d.get(k + 1).copied().unwrap_or(0.) + 2. * k as f64 * c[k];
    }
    d[0] *= 0.5;
    d
}

impl Rates {
    fn over(path: &Trajectory, [a, b]: [f64; 2]) -> Result<Option<Self>, KernelError> {
        let half = 0.5 * (b - a);
        let node = |i: usize| (PI * (i as f64 + 0.5) / TERMS as f64).cos();
        let mut read = [[0.; TERMS]; 12];
        for i in 0..TERMS {
            let pose = path.pose(a + half * (1. + node(i)))?;
            for (k, x) in pose.r.into_iter().flatten().chain(pose.p).enumerate() {
                read[k][i] = x;
            }
        }
        let mut most = [[0.; 4]; 2];
        for (k, f) in read.iter().enumerate() {
            let mut c = coefficients(f);
            let size = |c: &[f64]| c.iter().map(|x| x.abs()).sum::<f64>();
            let scale = f.iter().fold(0f64, |m, x| m.max(x.abs()));
            if size(&c[TERMS - 2..]) > 1e-3 * size(&c[1..]) + 1e-9 * scale.max(1.) {
                return Ok(None);
            }
            for j in 0..4 {
                c = derived(&c).map(|x| x / half);
                most[k / 9][j] += size(&c).powi(2);
            }
        }
        let [turn, along] = most.map(|m| m.map(|x| ROOM * x.sqrt()));
        Ok(Some(Self { middle: path.pose(a + half)?.p, turn, path: along }))
    }

    /// The most of the first four derivatives of a point no further than
    /// `far` from the origin of what is turned, itself drawn off at `apart`.
    fn point(&self, far: f64, apart: [f64; 4]) -> [f64; 4] {
        const CHOOSE: [[f64; 5]; 4] =
            [[1., 1., 0., 0., 0.], [1., 2., 1., 0., 0.], [1., 3., 3., 1., 0.], [1., 4., 6., 4., 1.]];
        std::array::from_fn(|k| {
            (0..=k + 1)
                .map(|j| {
                    let turn = if j == 0 { 1. } else { self.turn[j - 1] };
                    let rest = if j == k + 1 { far } else { apart[k - j] };
                    CHOOSE[k][j] * turn * rest
                })
                .sum()
        })
    }
}

impl Measured {
    /// The stretches `[a, b]` reaches into, where each of them has a bound.
    fn over(&self, [a, b]: [f64; 2]) -> Option<impl Iterator<Item = &Rates>> {
        let stretch = |t: f64| ((t * STRETCHES as f64) as usize).min(STRETCHES - 1);
        let over = (a >= 0. && b <= 1.).then(|| &self.rates[stretch(a)..=stretch(b)])?;
        over.iter().all(Option::is_some).then(|| over.iter().flatten())
    }
}

impl Path for Measured {
    fn stretch(&self, a: f64, b: f64) -> Option<Stretch> {
        let most = |read: fn(&Rates) -> f64| Some(self.over([a, b])?.map(read).fold(0., f64::max));
        let (turn, along) = (most(|r| r.turn[0])?, most(|r| r.path[0])?);
        let half = 0.5 * (b - a);
        let middle = self.path.pose(a + half).ok()?;
        let mut held = Extremes::default();
        held.point(middle.p);
        held.turn(&middle.r);
        held.enclosed(along * half, turn * half, along, turn, [0.; 3])
    }
    fn at(&self, t: f64) -> Result<Motion, KernelError> {
        self.path.at(t)
    }
    fn pose(&self, t: f64) -> Result<Pose, KernelError> {
        self.path.pose(t)
    }
    fn body_velocity_rate(&self, t: f64, p: V) -> Option<V> {
        self.path.body_velocity_rate(t, p).or_else(|| {
            // Of use to a search, and not to what it finds.
            let h = 1e-5;
            let (a, b) = ((t - h).max(0.), (t + h).min(1.));
            let v = |t: f64| self.path.at(t).ok().map(|m| Twist::body(m).velocity(p));
            Some(scale(sub(v(b)?, v(a)?), 1. / (b - a)))
        })
    }
    fn point_rates(&self, p: [Interval; 3], over: Interval, forward: bool) -> Result<[Interval; 4], IntervalError> {
        let reach = |from: V| {
            norm(std::array::from_fn(|k| {
                let [l, h] = p[k].bounds();
                (l - from[k]).abs().max((h - from[k]).abs())
            }))
        };
        let mut most = [0f64; 4];
        for r in self.over(over.bounds()).ok_or(IntervalError::InvalidBounds)? {
            let found = if forward {
                let far = reach([0.; 3]);
                std::array::from_fn(|k| r.turn[k] * far + r.path[k])
            } else {
                r.point(reach(r.middle) + 0.5 * r.path[0] / STRETCHES as f64, r.path)
            };
            most = std::array::from_fn(|k| most[k].max(found[k]));
        }
        let [x, y, z, w] = most.map(|m| Interval::new(0., m));
        Ok([x?, y?, z?, w?])
    }
}

/// `path` with bounds on its rates over `[0, 1]`: its own where it has any.
pub fn measured(path: Trajectory) -> Result<Trajectory, KernelError> {
    let whole = Interval::new(0., 1.).map_err(|_| KernelError::failed("no span"))?;
    if path.inverse_point_rates([0.; 3], whole).is_ok() {
        return Ok(path);
    }
    let at = |i: usize| i as f64 / STRETCHES as f64;
    let rates = crate::util::par::indices(STRETCHES, |i| Rates::over(&path, [at(i), at(i + 1)]))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    Ok(Trajectory::General(Arc::new(Measured { path, rates })))
}
