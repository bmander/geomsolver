//! What the source covers at one pose of its motion.
use super::*;

/// The depth of the source on a lattice, and the poses it is asked at.
///
/// The lattice only spares a search: the depth of a point is the depth of
/// the centre of its cell to within its distance from that centre.
pub(super) struct Held {
    low: V,
    cell: f64,
    size: [usize; 3],
    deep: Vec<f32>,
    times: Vec<f64>,
    back: Vec<Motion>,
}

/// Cells of the lattice along the source's size.
const CELLS: f64 = 160.;

/// Poses asked in each cell of time the index has.
const POSES: usize = 4;

/// How deep a point is buried at least, of the source's size.
const CLEAR: f64 = 1e-6;

impl Held {
    fn new(env: &Envelope) -> Option<Self> {
        let source = env.meshed()?;
        let (low, high) = env.tool.bounds();
        let cell = env.size / CELLS;
        let size = [0, 1, 2].map(|k| ((high[k] - low[k]) / cell).ceil().max(1.) as usize);
        let layer = |z: usize| {
            let at = |i: usize| {
                let p = [i % size[0], i / size[0], z];
                depth(source, [0, 1, 2].map(|k| low[k] + (p[k] as f64 + 0.5) * cell)) as f32
            };
            (0..size[0] * size[1]).map(at).collect::<Vec<_>>()
        };
        let deep = crate::util::par::indices(size[2], layer).concat();
        let n = POSES * env.slabs.len();
        let times = (0..=n).map(|k| env.span[0] + (env.span[1] - env.span[0]) * k as f64 / n as f64);
        let times = times.collect::<Vec<_>>();
        let back = times.iter().map(|&t| Some(env.pose(t)?.inverse())).collect::<Option<_>>()?;
        Some(Self { low, cell, size, deep, times, back })
    }

    /// The least and the greatest depth a point can have, from its cell.
    fn about(&self, q: V) -> Option<[f64; 2]> {
        let (mut i, mut off) = ([0; 3], 0.);
        for k in 0..3 {
            let x = (q[k] - self.low[k]) / self.cell;
            if !(0. ..self.size[k] as f64).contains(&x) {
                return None;
            }
            i[k] = x as usize;
            off += (x - i[k] as f64 - 0.5).powi(2);
        }
        let deep = f64::from(self.deep[i[0] + self.size[0] * (i[1] + self.size[1] * i[2])]);
        // A little for what rounding to single precision takes off.
        let off = (off.sqrt() + 1e-5) * self.cell;
        Some([deep - off, deep + off])
    }
}

/// How far inside the meshed source a point is.
fn depth(source: &crate::swept::member::Solid, q: V) -> f64 {
    let (d, inside) = source.signed_near(q);
    if inside { d } else { -d }
}

/// Where in a span of time f is greatest, by golden sections, and how great.
fn greatest(f: impl Fn(f64) -> f64, [mut a, mut b]: [f64; 2], steps: usize) -> (f64, f64) {
    const GOLDEN: f64 = 0.618_033_988_749_894_9;
    let (mut x, mut y) = (b - GOLDEN * (b - a), a + GOLDEN * (b - a));
    let (mut u, mut v) = (f(x), f(y));
    for _ in 0..steps {
        if u > v {
            (b, y, v) = (y, x, u);
            x = b - GOLDEN * (b - a);
            u = f(x);
        } else {
            (a, x, u) = (x, y, v);
            y = a + GOLDEN * (b - a);
            v = f(y);
        }
    }
    if u > v { (x, u) } else { (y, v) }
}

impl Envelope<'_> {
    pub(super) fn held(&self) -> Option<&Held> {
        self.held.get_or_init(|| Held::new(self)).as_ref()
    }

    /// Whether the source holds the whole ball of radius r about p at one of
    /// the poses, and so the sweep does. `last` is the pose that held a ball
    /// beside it, asked first, and becomes the one that holds this.
    pub(super) fn holds(&self, p: V, r: f64, last: &mut usize) -> bool {
        let (Some(held), Some(source)) = (self.held(), self.meshed()) else { return false };
        let clear = r + source.sag;
        let at = |m: &Motion| {
            let q = m.point(p);
            held.about(q).is_some_and(|[low, high]| low > clear || (high > clear && source.holds(q, r)))
        };
        if at(&held.back[*last]) {
            return true;
        }
        let found = held.back.iter().position(at);
        if let Some(k) = found {
            *last = k;
        }
        found.is_some()
    }

    /// Whether p is inside the source at some pose by more than what its
    /// faces and edges disagree by. The poses that come near to holding it
    /// are found on the mesh, and what they hold is read on the source.
    pub(super) fn engulfed(&self, p: V) -> bool {
        self.covers(p, 1).is_some()
    }

    /// `engulfed` for one of many points near each other. What covers one often
    /// covers the next, and is asked first: `last` holds when that was.
    pub(super) fn engulfed_by(&self, p: V, last: &mut Vec<f64>) -> bool {
        const KEPT: usize = 8;
        let source = self.located();
        let clear = self.clearance();
        let covered = |&t: &f64| {
            let q = self.path.at(t).map(|m| m.inverse().point(p));
            q.is_ok_and(|q| source.signed_near(q, 64. * clear).is_some_and(|d| d < -clear) || self.meshed().is_some_and(|s| depth(s, q) > 2. * s.sag))
        };
        if let Some(k) = last.iter().position(covered) {
            last[..=k].rotate_right(1);
            return true;
        }
        let Some(t) = self.covers(p, 1) else { return false };
        last.insert(0, t);
        last.truncate(KEPT);
        true
    }

    /// How far inside a point has to be to count.
    fn clearance(&self) -> f64 {
        (CLEAR * self.size).max(4. * self.source_threshold())
    }

    /// `engulfed` for the end of a trim, where two sheets can go over a point
    /// one just after the other, and the first hides the second from a look at
    /// the whole. Each time a pose comes near is looked at in parts.
    pub(super) fn over(&self, p: V) -> bool {
        self.covers(p, 6).is_some()
    }

    // When a pose holds p.
    fn covers(&self, p: V, parts: usize) -> Option<f64> {
        let mut last = 0;
        let (Some(held), Some(source)) = (self.held(), self.meshed()) else { return None };
        if self.holds(p, 0., &mut last) {
            return Some(held.times[last]);
        }
        let at = |t: f64| self.path.at(t).map_or(f64::NEG_INFINITY, |m| depth(source, m.inverse().point(p)));
        // What the mesh is off by moves the deepest time, so that the last
        // look is on the source itself.
        let reach = 4. * source.sag + self.size * CLEAR * 8.;
        let exact = |t: f64| {
            let foot = self.path.at(t).ok().and_then(|m| source.nearest(m.inverse().point(p), reach));
            foot.map_or(f64::NEG_INFINITY, |n| -n.signed)
        };
        let q = held.back.iter().map(|m| m.point(p)).collect::<Vec<_>>();
        // Between two poses the point goes no further inside than it moves.
        let moved = |k: usize| q.get(k + 1).map_or(0., |b| norm(sub(*b, q[k])));
        let near = |k: usize| {
            let room = moved(k).max(k.checked_sub(1).map_or(0., moved)) + 2. * source.sag;
            let high = held.about(q[k]).map_or(-held.cell, |[_, high]| high);
            if high < -room { f64::NEG_INFINITY } else { depth(source, q[k]) }
        };
        let depths = (0..q.len()).map(near).collect::<Vec<_>>();
        let beside = |k: Option<usize>| k.and_then(|k| depths.get(k)).copied().unwrap_or(f64::NEG_INFINITY);
        let clear = self.clearance();
        (0..q.len()).find_map(|k| {
            let d = depths[k];
            if d == f64::NEG_INFINITY || d < beside(k.checked_sub(1)) || d <= beside(Some(k + 1)) {
                return None;
            }
            let span = [held.times[k.saturating_sub(1)], held.times[(k + 1).min(q.len() - 1)]];
            if parts == 1 {
                let (t, d) = greatest(at, span, 14);
                return (d >= -source.sag && exact(t) > clear).then_some(t);
            }
            let time = |i: usize| span[0] + (span[1] - span[0]) * i as f64 / parts as f64;
            let scan = (0..=parts).map(|i| at(time(i))).collect::<Vec<_>>();
            (0..=parts).find_map(|i| {
                let (before, after) = (i.saturating_sub(1), (i + 1).min(parts));
                if scan[i] < -2. * source.sag || scan[i] < scan[before] || scan[i] < scan[after] {
                    return None;
                }
                let (t, d) = greatest(exact, [time(before), time(after)], 12);
                (d > clear).then_some(t)
            })
        })
    }
}
