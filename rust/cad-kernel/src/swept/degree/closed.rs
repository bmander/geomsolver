//! Motions that end where they began.
//!
//! The time of a closed motion is a circle, and a point is covered in a
//! number of stretches of it. That number changes at contacts alone: the
//! first pose is the last, and neither is a boundary of anything. So a closed
//! motion has no caps, and is traced with no instant told from another.
//!
//! Its times are negative, over `TURN`, which is how a time says that it lies
//! on a circle: `lag` is the way round from one to another. A trace runs on
//! from one turn into the next.
//!
//! Every sheet is then `cut` once at one instant, so that what is made of
//! them has its times in [0, 1]. The cut runs along the contacts there, with
//! the end of a sheet on one side of it and its beginning on the other.
use super::*;
use crate::trajectory::{Extremes, Path, Pose, Stretch};
use crate::util::interval::{Error as IntervalError, Interval};
use std::sync::Arc;

/// The turn of a closed motion that is searched.
pub(super) const TURN: [f64; 2] = [-3., -2.];
/// How far a trace may run on from it, to either side.
pub(super) const REACH: [f64; 2] = [-5.4, -0.6];

fn round(t: f64) -> bool {
    t < -0.5
}

/// How long after `b` the instant `a` is, the short way round a closed motion.
pub(super) fn lag(a: f64, b: f64) -> f64 {
    let d = a - b;
    if round(a) && round(b) { d - d.round() } else { d }
}

impl Envelope<'_> {
    /// How far the tool carries a point from one visit of it to another, as a
    /// part of the tool. Next to what it turns about the instants of one visit
    /// run far apart within a micron.
    pub(super) fn parted(&self, a: &Hit, b: &Hit) -> f64 {
        const STEPS: usize = 8;
        let late = lag(b.args[2], a.args[2]);
        let speed = |k: usize| {
            let m = self.pose(a.args[2] + late * (k as f64 + 0.5) / STEPS as f64);
            m.map_or(f64::INFINITY, |m| norm(Twist::spatial(m).velocity(a.point)))
        };
        (0..STEPS).map(speed).sum::<f64>() / STEPS as f64 * late.abs() / self.size
    }
}

/// The instant `t` on the turn of it that is nearest `to`.
pub(super) fn beside(t: f64, to: f64) -> f64 {
    if round(t) && round(to) { t + (to - t).round() } else { t }
}

/// State a station's instants on the turn that is searched. Visits that come
/// together are then a small number apart, but where the turn begins.
pub(super) fn on_turn(h: &mut Hit) {
    if round(h.args[2]) {
        h.args[2] -= (h.args[2] - TURN[0]).floor();
    }
}

/// The instant in the middle of two.
pub(super) fn mean(a: f64, b: f64) -> f64 {
    if round(a) && round(b) { b + 0.5 * lag(a, b) } else { 0.5 * (a + b) }
}

impl Envelope<'_> {
    /// Whether time is a circle.
    pub(super) fn turns(&self) -> bool {
        round(self.span[0])
    }

    /// Whether the motion has an instant `t`.
    pub(super) fn during(&self, t: f64) -> bool {
        let [a, b] = if self.turns() { REACH } else { self.span };
        (a..=b).contains(&t)
    }

    /// The instant of the motion nearest `t`.
    pub(super) fn held(&self, t: f64) -> f64 {
        if self.turns() { t } else { t.clamp(self.span[0], self.span[1]) }
    }

    /// Whether a point is in the tool at every instant of a closed motion,
    /// asked of one that is in it always or never. It has no stretches of
    /// time either way, and one pose tells the two apart.
    pub(super) fn never_left(&self, p: V) -> bool {
        if !self.turns() {
            return false;
        }
        let Some(source) = self.meshed() else { return false };
        for k in 0..12 {
            let i = (k * 5 % 12) * (self.poses.len() - 2) / 12;
            let (d, inside) = source.signed_near(self.poses[i].1.inverse().point(p));
            if d > source.sag + self.source_threshold() {
                return inside;
            }
        }
        false
    }

    /// Whether the tool holds a point at some instant of a closed motion, as
    /// it does where a contact bounds only what it never leaves.
    pub(super) fn held_within(&self, p: V) -> bool {
        self.turns() && self.meshed().is_some_and(|source| {
            let n = self.poses.len() - 2;
            let there = |k: usize| self.poses[k * n / 12].1.inverse().point(p);
            (0..12).any(|k| source.holds(there(k), 1e-4 * self.size))
        })
    }

    /// The seams of a fan with its times on one turn, wherever two of them
    /// are of one visit.
    pub(super) fn on_one_turn(&self, fan: &[Seam]) -> Vec<Seam> {
        let mut out = fan.to_vec();
        let mut known: Vec<f64> = vec![];
        for h in out.iter_mut().flat_map(|s| s.sides.iter_mut()) {
            let t = h.args[2];
            let far = |k: &f64| lag(t, *k).abs();
            let near = known.iter().copied().min_by(|a, b| far(a).total_cmp(&far(b)));
            match near.filter(|k| lag(t, *k).abs() < 0.05) {
                Some(k) => h.args[2] = t + (k + lag(t, k) - t).round(),
                None => known.push(t),
            }
        }
        out
    }
}

/// A path taken from `from`, round and round.
#[derive(Debug)]
struct Round {
    path: Trajectory,
    from: f64,
}

impl Round {
    fn time(&self, t: f64) -> f64 {
        let t = t + self.from;
        t - t.floor()
    }
    /// An interval of the path's own time that holds one of this.
    fn over(&self, domain: Interval) -> Interval {
        let [a, b] = domain.bounds();
        let turn = (a + self.from).floor();
        let [a, b] = [a, b].map(|t| t + self.from - turn);
        let whole = || Interval::new(0., 1.).expect("a turn");
        if b <= 1. { Interval::new(a, b).unwrap_or_else(|_| whole()) } else { whole() }
    }
}

impl Path for Round {
    fn stretch(&self, a: f64, b: f64) -> Option<Stretch> {
        let over = self.over(Interval::new(a, b).ok()?);
        let [a, b] = over.bounds();
        if let Trajectory::General(p) = &self.path {
            return p.stretch(a, b);
        }
        let spin = self.path.spin_bound().ok()?;
        let origin = [Interval::ZERO; 3];
        let speed = self.path.point_jet_bound_over(origin, over, true).ok()?[0];
        let half = 0.5 * (b - a);
        let middle = self.path.pose(a + half).ok()?;
        let mut held = Extremes::default();
        held.point(middle.p);
        held.turn(&middle.r);
        held.enclosed(speed * half, spin * half, speed, spin, [0.; 3])
    }
    fn at(&self, t: f64) -> Result<Motion, KernelError> {
        self.path.at(self.time(t))
    }
    fn pose(&self, t: f64) -> Result<Pose, KernelError> {
        self.path.pose(self.time(t))
    }
    fn body_velocity_rate(&self, t: f64, p: V) -> Option<V> {
        self.path.body_velocity_rate(self.time(t), p)
    }
    fn point_rates(
        &self,
        p: [Interval; 3],
        domain: Interval,
        forward: bool,
    ) -> Result<[Interval; 4], IntervalError> {
        let [a, b, c, d] = self.path.point_jet_bound_over(p, self.over(domain), forward)?;
        let norm = |most: f64| Interval::new(0., most);
        Ok([norm(a)?, norm(b)?, norm(c)?, norm(d)?])
    }
}

/// `path`, which `closes`, from the instant `from` of it and round.
pub fn round_from(path: &Trajectory, from: f64) -> Trajectory {
    Trajectory::General(Arc::new(Round { path: path.clone(), from }))
}

/// Where to cut the turn of a path over [0, 1], best first, if it ends at the
/// pose it begins at, for a tool within `radius` of `center`. One that comes
/// to it another way than it left has a corner there, and is refused.
pub fn closes(path: &Trajectory, center: V, radius: f64) -> Result<Option<[f64; 2]>, KernelError> {
    // Not a fraction that a motion of some symmetry is likely to have an
    // event at.
    const CUTS: [f64; 2] = [0.137, 0.683];
    let [a, b] = [path.at(0.)?, path.at(1.)?];
    let axes = [[0.; 3], [radius, 0., 0.], [0., radius, 0.], [0., 0., radius]];
    let axes = axes.map(|x| add(center, x));
    let apart = |f: &dyn Fn(V) -> V| axes.iter().fold(0f64, |m, &p| m.max(norm(f(p))));
    if apart(&|p| sub(a.point(p), b.point(p))) > crate::geom::tolerance(2. * radius) {
        return Ok(None);
    }
    let velocity = |m: Motion, p: V| m.vector(Twist::body(m).velocity(p));
    let [u, v] = [a, b].map(|m| apart(&|p| velocity(m, p)));
    if !(u > 0. && v > 0.) {
        return Ok(None);
    }
    if apart(&|p| sub(scale(velocity(a, p), 1. / u), scale(velocity(b, p), 1. / v))) > 1e-6 {
        return Err(KernelError::failed(
            "the motion closes with a corner: it leaves its first pose another way than it comes in",
        ));
    }
    // Where its pace is not the same the sheets are smooth, but not in time.
    let rate = |t: f64, p: V| path.body_velocity_rate(t, p).unwrap_or([0.; 3]);
    let smooth = (u - v).abs() <= 1e-6 * u && apart(&|p| sub(rate(0., p), rate(1., p))) <= 1e-4 * u;
    Ok(Some(if smooth { CUTS } else { [0., CUTS[0]] }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{query::Located, swept::member::Depth, trajectory::Screw};

    #[test]
    fn a_closed_motion_leaves_a_point_beside_it_clear() {
        let turn = Trajectory::Twist(Screw { origin: [0.; 3], axis: [0., 0., 1.], ratio: std::f64::consts::TAU, advance: 0. });
        let tool = crate::build::sphere([5., 0., 0.], [0., 0., 1.], 1.).unwrap();
        let source = Located::new(&tool, 1e-9);
        let clear = |path: &Trajectory, x: f64| Depth::default().clears(&source, path, TURN, [0., x, 0.], 1e-4, -2.4);
        for path in [turn.clone(), Trajectory::General(Arc::new(Round { path: turn, from: 0. }))] {
            let path = round_from(&path, 0.137);
            assert!(clear(&path, 6.001) && clear(&path, 3.999));
            assert!(!clear(&path, 6.00001) && !clear(&path, 5.));
        }
    }

    #[test]
    fn a_closed_motions_times_differ_the_short_way_round() {
        assert_eq!(lag(0.9, 0.1), 0.9 - 0.1);
        assert!((lag(-2.05, -2.95) + 0.1).abs() < 1e-12);
        assert!((lag(-3.2, -2.2)).abs() < 1e-12);
        assert!((mean(-2.05, -2.95) + 3.).abs() < 1e-12);
    }
}
