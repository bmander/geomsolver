//! Reuse deterministic Newton attempts, preserving the order of event
//! insertion even when two converged roots are nearly coincident.
//! See lean/TraceReuse.lean.
use super::{index::Seed, solve::Spurious, *};
use std::{collections::BTreeMap, sync::Mutex};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Ray([u64; 3], [u64; 3]);
impl Ray {
    fn new(p: V, d: V) -> Self {
        Self(p.map(f64::to_bits), d.map(f64::to_bits))
    }
}

#[derive(Default)]
pub(super) struct Forward {
    ray: Option<Ray>,
    // Include misses. An absent ordinal, unlike a miss, needs a solve.
    attempts: Vec<(usize, Option<Hit>)>,
}

pub(super) struct Midpoints {
    ray: Ray,
    pub(super) line: Line,
    pub(super) hits: Vec<Hit>,
    /// What restarting the cells once converged on that is no root.
    restarted: Option<Vec<(Generator, V)>>,
}

// Keep exact queries only for this envelope. Membership of a fan and
// its rank in the current network are deliberately not cached.
type Bits = [u64; 3];
type Witness = (Generator, Bits, Bits, Bits, u64);
fn witness(h: Hit) -> Witness {
    (
        h.generator,
        h.args.map(f64::to_bits),
        h.normal.map(f64::to_bits),
        h.point.map(f64::to_bits),
        h.distance.to_bits(),
    )
}
type Approach = ([Witness; 2], Bits, [Witness; 2], Bits);
type Departure = ([Witness; 2], Bits, u8, u64);

#[derive(Default)]
pub(super) struct Retries {
    events: Bounded<Ray, Vec<Hit>>,
    approaches: Bounded<Approach, bool>,
    departures: Bounded<Departure, Option<Seam>>,
}

// Eviction and a racing miss can only trigger a new calculation. Never
// hold the lock through a solve (a continuation can query events itself).
struct Bounded<K, V>(Mutex<BTreeMap<K, V>>);
impl<K, V> Default for Bounded<K, V> {
    fn default() -> Self {
        Self(Mutex::new(BTreeMap::new()))
    }
}
impl<K: Ord, V: Clone> Bounded<K, V> {
    fn get(&self, k: &K) -> Option<V> {
        self.0.lock().unwrap().get(k).cloned()
    }
    fn insert(&self, k: K, v: V) {
        let mut map = self.0.lock().unwrap();
        if map.len() >= 4096 {
            map.clear();
        }
        map.insert(k, v);
    }
    fn get_or_compute(&self, k: K, f: impl FnOnce() -> V) -> V {
        if let Some(v) = self.get(&k) {
            return v;
        }
        let v = f();
        self.insert(k, v.clone());
        v
    }
}

impl Retries {
    // Called for Crossing only. The approach walk uses the starting
    // point and sides, and recomputes the tangent at each station.
    pub(super) fn approach(
        &self,
        s: Seam,
        target: [Hit; 2],
        point: V,
        f: impl FnOnce() -> bool,
    ) -> bool {
        let key = (
            s.sides.map(witness),
            s.point.map(f64::to_bits),
            target.map(witness),
            point.map(f64::to_bits),
        );
        self.approaches.get_or_compute(key, f)
    }
    pub(super) fn depart(
        &self,
        sides: [Hit; 2],
        p: V,
        kind: SeamKind,
        reach: f64,
        f: impl FnOnce() -> Option<Seam>,
    ) -> Option<Seam> {
        let key = (
            sides.map(witness),
            p.map(f64::to_bits),
            kind as u8,
            reach.to_bits(),
        );
        self.departures.get_or_compute(key, f)
    }
}

fn midpoint(s: &Seed) -> V {
    scale(add(s.lo, s.hi), 0.5)
}

pub(super) fn balanced(hits: &[Hit], dir: V) -> bool {
    let mut degree = 0;
    hits.iter().all(|h| {
        degree += if dot(h.normal, dir) < 0. { 1 } else { -1 };
        degree >= 0
    }) && degree == 0
}

impl Envelope<'_> {
    pub(super) fn forward_events(
        &self,
        p: V,
        d: V,
        forward: &mut Forward,
    ) -> Result<Vec<Hit>, KernelError> {
        let line = Line::new(p, d).ok_or_else(|| KernelError::failed("zero line direction"))?;
        crate::util::meter::tick(crate::util::meter::Stage::Ray);
        forward.ray = Some(Ray::new(p, d));
        forward.attempts.clear();
        let mut hits = Vec::new();
        let spurious = Spurious::default();
        // The cutoff applies to boxes only. A root can converge outside
        // the box, so the forward hits cannot simply be appended later.
        self.index.visit(line, -self.tol * 1e9, |id, s| {
            let result = self.solve_from(s, line, midpoint(s), None, (&hits, &spurious));
            forward.attempts.push((id, result));
            if let Some(h) = result {
                self.push_event(&mut hits, h);
            }
        });
        self.slid_events(line, &mut hits);
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        Ok(hits)
    }

    /// Whether the source holds a whole ball about p at the pose of one of
    /// the crossings found ahead of it, and so covers whatever is there.
    /// Its mesh is asked, which stands off it by no more than its sag. See
    /// `held` in lean/TraceVisibility.lean.
    pub(super) fn within(&self, p: V, dir: V, radius: f64, forward: &[Forward]) -> bool {
        let Some(source) = self.meshed() else { return false };
        let radius = radius.max(8. * self.source_threshold());
        // A pose that holds p is left ahead of it.
        let ahead = forward.iter().flat_map(|f| &f.attempts).filter_map(|(_, h)| *h);
        ahead.filter(|h| h.distance > radius && dot(h.normal, dir) > 0.).any(|h| {
            self.pose(h.args[2]).is_some_and(|m| source.holds(m.inverse().point(p), radius))
        })
    }

    pub(super) fn meshed(&self) -> Option<&crate::swept::member::Solid> {
        let mesh = || crate::swept::member::Solid::new(self.tool, 0.02, 1.).ok();
        self.meshed.get_or_init(mesh).as_ref()
    }

    pub(super) fn midpoints(
        &self,
        p: V,
        d: V,
        forward: Option<&Forward>,
    ) -> Result<Midpoints, KernelError> {
        let ray = Ray::new(p, d);
        let line = Line::new(p, d).ok_or_else(|| KernelError::failed("zero line direction"))?;
        let mut saved = forward
            .filter(|f| f.ray == Some(ray))
            .map_or(&[][..], |f| f.attempts.as_slice());
        let mut hits = Vec::new();
        let spurious = Spurious::default();
        self.index.visit(line, f64::NEG_INFINITY, |id, s| {
            // Both traversals visit leaves in index order. Only consume
            // an exact match, and rerun the usual proximity filter.
            let result = match saved.split_first() {
                Some((&(i, result), rest)) if i == id => {
                    saved = rest;
                    result
                }
                _ => self.solve_from(s, line, midpoint(s), None, (&hits, &spurious)),
            };
            if let Some(h) = result {
                self.push_event(&mut hits, h);
            }
        });
        self.slid_events(line, &mut hits);
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        Ok(Midpoints { ray, line, hits, restarted: None })
    }

    /// The crossings with edges' sheets that only turn up in a part of a
    /// cell, added to those found. An edge moving nearly along itself turns
    /// its sheet over within a small part of one, where no even spread of
    /// starts is sure to converge.
    /// The sheets that pass by are looked at first, and the search ends once
    /// the line balances.
    pub(super) fn divided_events(&self, line: Line, near: &[Hit], hits: &mut Vec<Hit>) {
        let mut cells = self.index.crossed(line);
        cells.sort_by_key(|s| !near.iter().any(|h| h.generator == s.g));
        for s in cells {
            let known = hits.len();
            self.divide_edge(s, line, hits);
            if hits.len() > known {
                hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                if balanced(hits, line.dir) {
                    return;
                }
            }
        }
    }

    fn divide_edge(&self, s: &Seed, line: Line, hits: &mut Vec<Hit>) {
        const PARTS: i32 = 6;
        let Generator::Edge(i) = s.g else { return };
        let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else { return };
        let off = |p: V| {
            let d = sub(p, line.origin);
            dot(d, line.x).hypot(dot(d, line.y))
        };
        let normal = |m: Motion, u: f64| {
            let (p, a) = c.d1(u);
            normalised(cross(m.vector(a), m.velocity(p)))
        };
        let spurious = Spurious::default();
        let mut stack = vec![([s.lo[0], s.hi[0]], [s.lo[2], s.hi[2]], 0)];
        while let Some((u, t, depth)) = stack.pop() {
            let mid = [0.5 * (u[0] + u[1]), 0.5 * (t[0] + t[1])];
            let at = |t: f64| self.path.at(t).ok();
            let (Some(m), Some(m0), Some(m1)) = (at(mid[1]), at(t[0]), at(t[1])) else { return };
            let (p, a) = c.d1(mid[0]);
            // What the line can reach, with room for the sheet's bend.
            let speed = [m0, m, m1].map(|m| norm(m.velocity(p))).into_iter().fold(0., f64::max);
            let reach = 0.5 * (u[1] - u[0]) * norm(a) + 0.5 * (t[1] - t[0]) * speed;
            if off(m.point(p)) > 1.5 * reach {
                continue;
            }
            // Where the sheet hardly turns one start will do, and a whole
            // cell of that kind has had them.
            let flat = normal(m, mid[0]).is_some_and(|n| {
                [(m0, u[0]), (m0, u[1]), (m1, u[0]), (m1, u[1])]
                    .into_iter()
                    .all(|(m, u)| normal(m, u).is_some_and(|k| dot(n, k) > 0.9))
            });
            if flat && depth == 0 {
                return;
            }
            if flat || depth == PARTS {
                let start = [mid[0], 0., mid[1]];
                if let Some(h) = self.solve_from(s, line, start, None, (hits, &spurious)) {
                    self.push_event(hits, h);
                }
                continue;
            }
            for v in [[u[0], mid[0]], [mid[0], u[1]]] {
                for w in [[t[0], mid[1]], [mid[1], t[1]]] {
                    stack.push((v, w, depth + 1));
                }
            }
        }
    }

    pub(super) fn events_from(
        &self,
        p: V,
        dir: V,
        first: Option<Midpoints>,
    ) -> Result<Vec<Hit>, KernelError> {
        let ray = Ray::new(p, dir);
        if let Some(hits) = self.retries.events.get(&ray) {
            return Ok(hits);
        }
        let pass = match first {
            Some(pass) if pass.ray == ray => pass,
            _ => self.midpoints(p, dir, None)?,
        };
        if balanced(&pass.hits, dir) {
            return Ok(pass.hits);
        }
        let hits = self.finish_events(pass, dir);
        if hits.len() <= 64 {
            self.retries.events.insert(ray, hits.clone());
        }
        Ok(hits)
    }

    /// A line through sheets it is known to pass within `reach` of its
    /// origin, its cells restarted once. A line that balances only without
    /// these sheets is not whole, so they are put in before its crossings
    /// are counted.
    pub(super) fn through(
        &self,
        p: V,
        dir: V,
        sides: &[Hit],
        reach: f64,
    ) -> Result<Midpoints, KernelError> {
        let mut pass = self.midpoints(p, dir, None)?;
        for side in sides {
            let Some(seed) = Seed::local(self, side.generator) else { continue };
            let Some(h) = self.solve(&seed, pass.line, side.args) else { continue };
            if h.distance.abs() < reach {
                self.push_event(&mut pass.hits, h);
            }
        }
        self.followed(pass.line, sides, &mut pass.hits);
        self.restart_events(&mut pass, dir);
        Ok(pass)
    }

    /// All that can be done to find what a line is still missing.
    pub(super) fn exhaust(&self, pass: Midpoints, dir: V, sides: &[Hit]) -> Vec<Hit> {
        let line = pass.line;
        let mut hits = self.finish_events(pass, dir);
        if !balanced(&hits, dir) {
            self.divided_events(line, sides, &mut hits);
        }
        hits
    }

    /// The cells of a line in the order a missing crossing is looked for in
    /// them. An edge's sheet turns over where the edge moves along itself, and
    /// is the likelier to be missed.
    fn cells(&self, line: Line) -> Vec<&Seed> {
        let mut cells = self.index.crossed(line);
        cells.sort_by_key(|s| !matches!(s.g, Generator::Edge(_)));
        cells
    }

    /// Restart every cell of a line from a few places, unless its crossings
    /// balance. All of them are asked, for one more root can balance a line
    /// that still misses two.
    pub(super) fn restart_events(&self, pass: &mut Midpoints, dir: V) {
        let Midpoints { line, hits, restarted, .. } = pass;
        if restarted.is_some() || balanced(hits, dir) {
            return;
        }
        let spurious = Spurious::default();
        for s in self.index.crossed(*line) {
            self.restart(s, *line, 2, (hits, &spurious), |hits, h| self.push_event(hits, h));
        }
        // What the starts in space missed of the faces they found.
        let known = hits.clone();
        self.followed(*line, &known, hits);
        *restarted = Some(spurious.into_inner());
    }

    /// Restart what a line meets until its crossings balance.
    fn finish_events(&self, mut pass: Midpoints, dir: V) -> Vec<Hit> {
        self.restart_events(&mut pass, dir);
        let Midpoints { line, mut hits, restarted, .. } = pass;
        if balanced(&hits, dir) {
            return hits;
        }
        // Independent starts, taken in order until the line balances. When
        // several branches are traced at once one thread is left here, and
        // only the cells needed are asked.
        let (cells, first) = (self.cells(line), hits.clone());
        let known = restarted.unwrap_or_default();
        let restart = |s: &&Seed| {
            let mut found = first.clone();
            let spurious = Spurious::new(known.clone());
            self.restart(s, line, 4, (&mut found, &spurious), Vec::push);
            found.split_off(first.len())
        };
        let threads = crate::util::par::threads();
        let chunk = if threads > 1 { 4 * threads } else { 1 };
        for cells in cells.chunks(chunk) {
            for found in crate::util::par::map(cells, restart) {
                let known = hits.len();
                for h in found {
                    self.push_event(&mut hits, h);
                }
                if hits.len() > known {
                    hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                    if balanced(&hits, dir) {
                        return hits;
                    }
                }
            }
        }
        self.recover_returns(line, dir, &mut hits);
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        hits
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_a_pose_holds_is_inside_the_sweep() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 1., 2.], [3., 1., 2.]],
            [1., -0.7, 0.4],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 32).unwrap();
        let (mut held, mut clear) = (0, 0);
        for i in 0..64 {
            let p = [(i % 4) as f64 - 0.8, (i / 4 % 4) as f64 * 0.8 - 1.1, (i / 16) as f64 - 0.7];
            let d = unit([0.18, 1., -0.12]);
            let mut forward = Forward::default();
            env.forward_events(p, d, &mut forward).unwrap();
            let inside = env.contains(p).unwrap();
            if env.within(p, d, 1e-3, &[forward]) {
                assert!(inside, "{p:?} is held and not inside");
                held += 1;
            }
            clear += !inside as usize;
        }
        assert!(held > 4 && clear > 4, "{held} held, {clear} clear");
    }

    #[test]
    fn forward_replay_matches_full_traversal() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 1., 2.], [3., 1., 2.]],
            [1., -0.7, 0.4],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 32).unwrap();
        let mut successes = 0;
        let mut misses = 0;
        let mut behind = 0;
        let mut forward = Forward::default();
        for p in [[0.2, 0.4, 0.3], [1.2, 0.6, 1.1], [2.7, 0.8, 1.9]] {
            for d in [[0.18, 1., -0.12], [1., 0., 0.], [-0.6, 0.3, 1.]] {
                env.forward_events(p, d, &mut forward).unwrap();
                for (_, h) in &forward.attempts {
                    if h.is_some() {
                        successes += 1;
                    } else {
                        misses += 1;
                    }
                }
                for dir in [d, scale(d, -1.)] {
                    let cold = env.midpoints(p, dir, None).unwrap();
                    let hot = env.midpoints(p, dir, Some(&forward)).unwrap();
                    if dir == d {
                        let line = Line::new(p, d).unwrap();
                        let count = |low| {
                            let mut n = 0;
                            env.index.visit(line, low, |_, _| n += 1);
                            n
                        };
                        behind += count(f64::NEG_INFINITY) - count(-env.tol * 1e9);
                    }
                    let bits = |hits: &[Hit]| hits.iter().copied().map(witness).collect::<Vec<_>>();
                    assert_eq!(bits(&cold.hits), bits(&hot.hits));
                    let resumed = env.events_from(p, dir, Some(hot)).unwrap();
                    env.retries.events.0.lock().unwrap().clear();
                    assert_eq!(bits(&resumed), bits(&env.events(p, dir).unwrap()));
                }
            }
        }
        assert!(successes > 0 && misses > 0 && behind > 0);
        assert_ne!(
            Ray::new([0.; 3], [0., 1., 0.]).0,
            Ray::new([-0., 0., 0.], [0., 1., 0.]).0
        );
        assert!(env.events([0.; 3], [0.; 3]).is_err());
    }

    #[test]
    fn exact_continuation_inputs_include_negative_results() {
        let r = Retries::default();
        let point = [0.; 3];
        let h = Hit {
            generator: Generator::Face(0),
            args: [0.5; 3],
            normal: [1., 0., 0.],
            point,
            distance: 0.,
        };
        let mut s = Seam {
            kind: SeamKind::Crossing,
            point,
            sides: [h; 2],
            tangent: [0., 0., 1.],
        };
        let target = s.sides;
        assert!(!r.approach(s, target, point, || false));
        assert!(!r.approach(s, target, point, || panic!("repeated walk")));
        s.sides[0].args[2] = f64::from_bits(0.5_f64.to_bits() + 1);
        assert!(r.approach(s, target, point, || true));
        assert!(r.depart(target, point, s.kind, 0.1, || None).is_none());
        assert!(r
            .depart(target, point, s.kind, 0.1, || panic!("repeated departure"))
            .is_none());
        assert!(r.depart(target, point, s.kind, 0.2, || Some(s)).is_some());
        assert!(r
            .depart(target, point, SeamKind::Tangent, 0.1, || Some(s))
            .is_some());
    }
}
