//! What a line meets of one face, followed through time.
//!
//! Where a pose's face stands on a line is a function of its instant. The
//! line leaves the sweep of the face where that is greatest and enters where
//! it is least, and the poses at the two ends of the motion close the count.
//! An entry and an exit a hair apart in space can be far apart in time, where
//! no start in space tells them from one another. Followed from one of them
//! in time alone, the other is the next place that the face turns back.
use super::*;
use Generator::{End, Face, Start};

/// The first step in time, and the longest, in parts of the motion.
const FIRST: f64 = 1e-6;
const MOST: f64 = 1. / 96.;
/// The least speed whose sign is trusted, in sizes of the tool a motion.
const PLAIN: f64 = 1e-11;

impl Envelope<'_> {
    /// Where a line meets face `j` at an instant, and how fast the face goes
    /// by there along its own normal.
    fn on_line(&self, j: usize, line: Line, mut uv: Uv, t: f64) -> Option<(Uv, f64)> {
        let m = self.pose(t)?;
        let surface = &self.tool.faces()[j].surface;
        for _ in 0..12 {
            let (p, a, b) = surface.d1(uv);
            let off = sub(m.point(p), line.origin);
            let [x, y] = [dot(line.x, off), dot(line.y, off)];
            let [a, b] = [m.vector(a), m.vector(b)];
            let [ax, ay, bx, by] = [dot(line.x, a), dot(line.y, a), dot(line.x, b), dot(line.y, b)];
            let det = ax * by - bx * ay;
            // Beside a line that grazes there is no one place to follow.
            if !(det.abs() > 1e-3 * norm(cross(a, b))) {
                return None;
            }
            if x.abs() + y.abs() < self.tol {
                // What stands still has no way it goes, but for rounding.
                let speed = dot(normalised(cross(a, b))?, m.velocity(p));
                let least = PLAIN * self.size / (self.span[1] - self.span[0]);
                return Some((uv, if speed.abs() > least { speed } else { 0. }));
            }
            uv = [uv[0] - (by * x - bx * y) / det, uv[1] - (ax * y - ay * x) / det];
            if !uv.iter().all(|x| x.is_finite()) {
                return None;
            }
        }
        None
    }

    /// The crossings of a line with one face at the instants about that of
    /// `from`, as far as the face stays on the line, added to those known.
    pub(super) fn follow_instants(&self, line: Line, from: &Hit, hits: &mut Vec<Hit>) {
        let (Face(j) | Start(j) | End(j)) = from.generator else { return };
        let Some(seed) = index::Seed::local(self, Face(j)) else { return };
        let [u, v, t] = from.args;
        let Some(first) = self.on_line(j, line, [u, v], t) else { return };
        let [a, b] = self.span;
        for way in [-1., 1.] {
            let (mut at, mut uv) = (t, first.0);
            // Where the face was last seen to go by, and which way.
            let mut last = (t, first.0, first.1);
            let mut step = FIRST * (b - a);
            let end = if self.turns() { t + way } else if way < 0. { a } else { b };
            while (end - at) * way > 0. {
                let next = if (end - at) * way <= step { end } else { at + way * step };
                let Some((there, fast)) = self.on_line(j, line, uv, next) else { break };
                if last.2 * fast < 0. {
                    let f = last.2 / (last.2 - fast);
                    let start = [0, 1].map(|k| last.1[k] + f * (there[k] - last.1[k]));
                    let args = [start[0], start[1], last.0 + f * (next - last.0)];
                    // (within the step, not where the solve went from there)
                    let on = |h: &Hit| (h.args[2] - args[2]).abs() <= (next - last.0).abs();
                    if let Some(h) = self.solve(&seed, line, args).filter(on) {
                        self.push_event(hits, h);
                    }
                }
                (at, uv) = (next, there);
                if fast != 0. {
                    last = (next, there, fast);
                }
                step = (1.5 * step).min(MOST * (b - a));
            }
            if at == end && !self.turns() {
                let g = if way < 0. { Start(j) } else { End(j) };
                let cap = index::Seed::local(self, g);
                if let Some(h) = cap.and_then(|s| self.solve(&s, line, [uv[0], uv[1], end])) {
                    self.push_event(hits, h);
                }
            }
        }
    }

    /// `follow_instants` from each of `from`, the crossings left in order.
    pub(super) fn followed(&self, line: Line, from: &[Hit], hits: &mut Vec<Hit>) {
        for h in from {
            self.follow_instants(line, h, hits);
        }
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // A ball on a line at x(t) = 6t - 15t² + 10t³ turns back at t = (1 ± √(1/5))/2.
    // The front of it that a line along x meets does so with it.
    #[test]
    fn a_face_that_turns_back_twice_on_a_line_is_met_at_both() {
        let tool = crate::build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let ways = [[0.; 3], [2., 0., 0.], [-1., 0., 0.], [1., 0., 0.]];
        let path = Trajectory::bezier_tumble([0.; 3], ways, [0.; 3]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let line = Line::new([0., 0.1, 0.2], [1., 0., 0.]).unwrap();
        let front = [0.95_f64.sqrt(), 0.1, 0.2];
        let [u, v] = tool.faces()[0].surface.inverse(front);
        let args = [u, v, 0.];
        let from = Hit { generator: Start(0), args, normal: front, point: front, distance: front[0] };
        let mut hits = vec![];
        env.follow_instants(line, &from, &mut hits);
        let turns = |sign: f64| {
            let way = |h: &Hit| dot(h.normal, line.dir) * sign;
            let of = |h: &&Hit| matches!(h.generator, Face(_)) && way(h) > 0.;
            hits.iter().filter(of).map(|h| h.args[2]).collect::<Vec<_>>()
        };
        let root = 0.2_f64.sqrt();
        assert!(matches!(turns(1.)[..], [t] if (t - 0.5 * (1. - root)).abs() < 1e-9), "{hits:?}");
        assert!(matches!(turns(-1.)[..], [t] if (t - 0.5 * (1. + root)).abs() < 1e-9), "{hits:?}");
        assert!(hits.iter().any(|h| h.generator == End(0)));
    }
}
