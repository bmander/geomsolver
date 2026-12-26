//! A motion that is one twist, whatever its pace.
//!
//! A tool that turns about a fixed axis, slides along a line, or does both in
//! a fixed proportion takes the poses `exp(f(t) S)` of one twist `S`. What it
//! sweeps is what the even twist sweeps from the least of `f` to its most,
//! however it goes between them. An arm that rocks out and back is in every
//! pose twice, and each of its contacts would lie on itself. A turn of a
//! whole circle or more is one whole turn.
use crate::{
    trajectory::{Screw, Trajectory, Twist},
    util::space::*,
    KernelError, V,
};
use std::f64::consts::TAU;

const CELLS: usize = 256;
/// Gauss's points and weights on [0, 1].
const GAUSS: [(f64, f64); 3] =
    [(0.1127016653792583, 5. / 18.), (0.5, 8. / 18.), (0.8872983346207417, 5. / 18.)];
/// How far a pose may be off the twist's, as a part of the tool's size: what
/// the poses themselves are read to, and nothing a motion is bent by.
const OFF: f64 = 1e-10;

/// `path` over [0, 1] as an even twist, if it is one twist at any pace.
/// `center` and `radius` are a ball about the tool.
pub fn twisted(
    path: &Trajectory,
    center: V,
    radius: f64,
) -> Result<Option<Trajectory>, KernelError> {
    // The twist on the body, about the tool's middle and in lengths.
    let read = |t: f64| -> Result<[V; 2], KernelError> {
        let w = Twist::body(path.at(t)?);
        Ok([scale(w.omega, radius), w.velocity(center)])
    };
    let along = |a: &[V; 2], b: &[V; 2]| dot(a[0], b[0]) + dot(a[1], b[1]);
    let at = |i: usize| i as f64 / CELLS as f64;
    let all = (0..=CELLS).map(|i| read(at(i))).collect::<Result<Vec<_>, _>>()?;
    let Some(most) = all.iter().max_by(|a, b| along(a, a).total_cmp(&along(b, b))) else {
        return Ok(None);
    };
    let fast = along(most, most).sqrt();
    if !(fast > 0.) {
        return Ok(None);
    }
    let one = most.map(|v| scale(v, 1. / fast));
    let pace = |w: &[V; 2]| {
        let f = along(w, &one);
        let off = [0, 1].map(|k| sub(w[k], scale(one[k], f)));
        (along(&off, &off).sqrt() < 1e-9 * fast).then_some(f)
    };
    let Some(paces) = all.iter().map(pace).collect::<Option<Vec<f64>>>() else { return Ok(None) };
    // How far it has gone at each station, and where it turns back.
    let far = |a: f64, b: f64| -> Result<Option<f64>, KernelError> {
        let mut sum = 0.;
        for (x, w) in GAUSS {
            let Some(f) = pace(&read(a + (b - a) * x)?) else { return Ok(None) };
            sum += w * f * (b - a);
        }
        Ok(Some(sum))
    };
    let mut gone = vec![(0., 0.)];
    for i in 0..CELLS {
        let (mut a, mut b) = (at(i), at(i + 1));
        let mut stops = vec![b];
        if paces[i] * paces[i + 1] < 0. {
            while b - a > 1e-15 {
                let mid = 0.5 * (a + b);
                if mid <= a || mid >= b {
                    break;
                }
                let Some(f) = pace(&read(mid)?) else { return Ok(None) };
                if (f < 0.) == (paces[i] < 0.) {
                    a = mid
                } else {
                    b = mid
                }
            }
            stops.insert(0, 0.5 * (a + b));
        }
        for t in stops {
            let (from, sum) = gone[gone.len() - 1];
            let Some(more) = far(from, t)? else { return Ok(None) };
            gone.push((t, sum + more));
        }
    }
    let by = |a: &&(f64, f64), b: &&(f64, f64)| a.1.total_cmp(&b.1);
    let (Some(&(start, least)), Some(&(_, end))) = (gone.iter().min_by(by), gone.iter().max_by(by))
    else {
        return Ok(None);
    };
    let whole = end - least;
    // The same twist in the world, from the pose it is least at.
    let first = path.pose(start)?;
    let omega = first.vector(scale(one[0], whole / radius));
    let middle = first.point(center);
    let v = first.vector(scale(one[1], whole));
    let angle = norm(omega);
    let twist = if angle * radius < OFF * norm(v) {
        Screw { origin: [0.; 3], axis: unit(v), ratio: 0., advance: TAU * norm(v) }
    } else {
        let axis = scale(omega, 1. / angle);
        let origin = add(middle, scale(cross(axis, v), 1. / angle));
        let rise = dot(axis, v);
        if rise.abs() < OFF * radius.max(norm(v)) {
            let round = if angle > TAU - OFF { TAU } else { angle };
            Screw { origin, axis, ratio: round, advance: 0. }
        } else {
            Screw { origin, axis, ratio: angle, advance: TAU * rise }
        }
    };
    let even = Trajectory::Placed { twist, at: first };
    // Every pose is the twist's own, or it is none.
    let corners =
        [[0.; 3], [radius, 0., 0.], [0., radius, 0.], [0., 0., radius]].map(|x| add(center, x));
    let room = norm(sub(middle, twist.origin)).max(radius).max(norm(v));
    for &(t, f) in &gone {
        let turns = if twist.is_turn() { angle / twist.ratio } else { 1. };
        let (p, q) = (path.pose(t)?, even.pose((f - least) / whole * turns)?);
        if corners.iter().any(|&x| distance(p.point(x), q.point(x)) > OFF * room) {
            return Ok(None);
        }
    }
    Ok(Some(even))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trajectory::{Motion, Path};
    use std::sync::Arc;

    /// A screw taken at a pace of its own.
    #[derive(Debug)]
    struct Gone(Screw, fn(f64) -> [f64; 2]);
    impl Path for Gone {
        fn at(&self, t: f64) -> Result<Motion, KernelError> {
            let [s, rate] = (self.1)(t);
            self.0.at_rate(s, rate).map_err(|e| KernelError::failed(format!("{e:?}")))
        }
    }

    fn even(s: Screw, pace: fn(f64) -> [f64; 2]) -> Option<Trajectory> {
        twisted(&Trajectory::General(Arc::new(Gone(s, pace))), [1., 2., 3.], 5.).unwrap()
    }

    #[test]
    fn a_twist_at_any_pace_is_taken_evenly_and_once() {
        let axis = unit([0.3, -0.5, 0.8]);
        // Out by 0.7, back past where it began to -0.7, and home.
        let rocks = |t: f64| [0.7 * (TAU * t).sin(), 0.7 * TAU * (TAU * t).cos()];
        for (ratio, advance) in [(1., 0.), (0., 9.), (1.3, 9.)] {
            let s = Screw { origin: [4., 1., -2.], axis, ratio, advance };
            let Some(path) = even(s, rocks) else { panic!("{ratio} {advance}") };
            for x in [[0.; 3], [6., 2., 3.]] {
                let ends = [0., 0.5, 1.].map(|t| path.pose(t).unwrap().point(x));
                let mut own = [-0.7, 0., 0.7].map(|f| s.pose(f).point(x));
                if distance(ends[0], own[0]) > 1e-6 {
                    own.reverse();
                }
                for (a, b) in ends.iter().zip(own) {
                    assert!(distance(*a, b) < 1e-9, "{ends:?} {own:?}");
                }
            }
        }
    }

    #[test]
    fn more_than_once_round_is_once_round() {
        let s = Screw { origin: [4., 1., -2.], axis: [0., 0., 1.], ratio: 1., advance: 0. };
        let Some(Trajectory::Placed { twist, .. }) = even(s, |t| [9. * t, 9.]) else { panic!() };
        assert_eq!(twist.ratio, TAU);
        // A screw comes to no pose again.
        let s = Screw { advance: 1., ..s };
        let Some(Trajectory::Placed { twist, .. }) = even(s, |t| [9. * t, 9.]) else { panic!() };
        assert!((twist.ratio - 9.).abs() < 1e-9);
    }

    #[test]
    fn a_motion_nearly_one_twist_is_left_as_it_is() {
        let bent = |t: f64| {
            Trajectory::bezier_tumble(
                [0.; 3],
                [[0.; 3], [1., 0., 0.], [2., t, 0.], [3., 0., 0.]],
                [0.; 3],
            )
            .unwrap()
        };
        assert!(twisted(&bent(1e-6), [0.; 3], 5.).unwrap().is_none());
        assert!(twisted(&bent(0.), [0.; 3], 5.).unwrap().is_some());
    }
}
