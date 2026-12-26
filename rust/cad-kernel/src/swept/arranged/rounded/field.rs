//! Distance to the moving convex core. Rigid transforms preserve a ball,
//! so the union of its radius-r offsets is the radius-r offset of the
//! union. No meshing of the tool and no time-step inflation are needed.
use crate::util::fmath::Det;
use crate::geom::{Frame, Surface};
use crate::space::{cross, dot, norm, scale, sub};
use crate::topo::Brep;
use crate::trajectory::{Motion, Screw, Trajectory};
use crate::V;

#[derive(Clone, Copy)]
pub(super) struct Core {
    pub frame: Frame,
    pub half: V,
    pub radius: f64,
    // Balanced ternary support signs, with zero for free coordinates.
    pub faces: [usize; 27],
}

impl Core {
    pub fn key(sign: V) -> usize {
        (13. + sign[0] + 3. * sign[1] + 9. * sign[2]) as usize
    }

    pub fn displacement(&self, q: V) -> V {
        [0, 1, 2].map(|i| q[i] - q[i].clamp(-self.half[i], self.half[i]))
    }
}

// Both the interval search and Newton correction must use the same
// Euclidean projection. The second derivative uses the linear part
// of the residual on the winning feature.
pub(super) trait Convex {
    fn frame(&self) -> Frame;
    fn radius(&self) -> f64;
    fn project(&self, q: V) -> (V, usize);
    fn active(&self, face: usize, d: V, v: V) -> V;
}
impl Convex for Core {
    fn frame(&self) -> Frame {
        self.frame
    }
    fn radius(&self) -> f64 {
        self.radius
    }
    fn project(&self, q: V) -> (V, usize) {
        let d = self.displacement(q);
        let sign = d.map(|x| if x == 0. { 0. } else { x.signum() });
        (d, self.faces[Self::key(sign)])
    }
    fn active(&self, _: usize, d: V, v: V) -> V {
        [0, 1, 2].map(|i| if d[i] == 0. { 0. } else { v[i] })
    }
}

// Midpoints of a binary subdivision. Share inverse transforms (and
// their derivatives) across queries, but bound the *whole* interval.
pub(super) struct Field<C = Core> {
    pub core: C,
    pub screws: [Screw; 2],
    pub roll: [f64; 2],
    nodes: Vec<Motion>,
    span: f64,
    pivot: V,
    spin2: f64,
    offset: f64,
    pub error: f64,
}

impl<C: Convex> Field<C> {
    pub(super) const INTERVALS: usize = 1 << 13;

    pub fn new(core: C, path: &Trajectory, [lo, hi]: [f64; 2], error: f64) -> Option<Self> {
        let Trajectory::Relative { source, observer } = path else { return None };
        let a = source.screw().filter(|s| s.is_turn())?;
        let b = observer.screw().filter(|s| s.is_turn())?;
        if [a, b]
            .iter()
            .any(|s| !s.origin.iter().all(|x| x.is_finite()) || !((norm(s.axis) - 1.).abs() < 1e-12))
        {
            return None;
        }
        // q(t) = Ra^-1 (Rb (p-B) + B-A) + A in the tool frame.
        // Twice differentiating the product costs (|a|+|b|)^2 on
        // p-B, and only |a|^2 on the fixed displacement B-A.
        let spin2 = (a.ratio.abs() + b.ratio.abs()).dpowi(2);
        let offset = a.ratio.dpowi(2) * norm(sub(b.origin, a.origin));
        let f = core.frame();
        let local = Motion::of_parts([f.x, f.y, f.z], [[0.; 3]; 3], f.local([0.; 3]), [0.; 3]);
        let span = hi - lo;
        if !(span > 0. && span * spin2.sqrt() < 10.) {
            return None;
        }
        let n = Self::INTERVALS;
        let nodes = (0..=n)
            .map(|i| {
                let t = lo + span * (i as f64 / n as f64);
                Some(path.at(t).ok()?.inverse().then(local))
            })
            .collect::<Option<_>>()?;
        Some(Self {
            core,
            screws: [a, b],
            roll: [lo, hi],
            nodes,
            span,
            pivot: b.origin,
            spin2,
            offset,
            error,
        })
    }

    // Return a witnessed distance and the winning pose. A witness
    // strictly inside suffices for bracketing. Otherwise all competing
    // intervals must be excluded to error, or the query declines.
    pub fn at(&self, p: V, inside: f64) -> Option<(f64, V)> {
        self.witness(p, inside).map(|(gap, w, _)| (gap, w))
    }

    pub fn witness(&self, p: V, inside: f64) -> Option<(f64, V, f64)> {
        self.witness_at(p, inside, self.error)
    }
    pub(super) fn witness_at(&self, p: V, inside: f64, error: f64) -> Option<(f64, V, f64)> {
        // Reuse the cached binary tree. For tight distance queries
        // evaluate only the surviving subintervals below its leaves.
        let extra = if inside != self.core.radius() { 0 } else if error < self.error { 14 } else { 12 };
        let cached = self.nodes.len() - 1;
        let n = cached << extra;
        let r = self.core.radius();
        let acc = self.spin2 * norm(sub(p, self.pivot)) + self.offset;
        if !acc.is_finite() {
            return None;
        }
        // The ray search can stop at a strictly interior witness. The
        // public gap query must also resolve distances deep inside, where
        // a fixed squared-distance tolerance proportional to r is too big.
        let threshold = |d: f64| {
            if inside == r {
                (d.sqrt() - error).max(0.).dpowi(2)
            } else {
                d - error * r
            }
        };
        let mut best = (f64::INFINITY, 0, [0.; 3], self.nodes[0]);
        let mut stack = [(0usize, 0usize); 28];
        stack[0] = (n / 2, n / 2);
        let mut len = 1;
        let mut visits = 0;
        let mut unresolved = f64::INFINITY;
        for i in [0, cached] {
            let w = self.core.project(self.nodes[i].point(p)).0;
            let d = dot(w, w);
            if d < best.0 {
                best = (d, i << extra, w, self.nodes[i]);
            }
        }
        while len > 0 && best.0 > (r - inside).max(0.).dpowi(2) {
            visits += 1;
            len -= 1;
            let (i, k) = stack[len];
            let m = if k >= 1 << extra {
                self.nodes[i >> extra]
            } else {
                if visits > 65536 {
                    return None;
                }
                let t = self.roll[0] + self.span * (i as f64 / n as f64);
                let [a, b] = self.screws;
                let f = self.core.frame();
                let local = Motion::of_parts([f.x, f.y, f.z], [[0.; 3]; 3], f.local([0.; 3]), [0.; 3]);
                b.at(t).ok()?.then(a.at(t).ok()?.inverse()).then(local)
            };
            let w = self.core.project(m.point(p)).0;
            let d = dot(w, w);
            if d < best.0 {
                best = (d, i, w, m);
            }
            let v = 2. * dot(w, m.velocity(p));
            let h = self.span * (k as f64 / n as f64);
            // The supporting plane at the projection foot and
            // RoundedSweep.prune: the projected quadratic remainder
            // is at worst -|w| acc h². Visit the downhill half first.
            let lower = d - (v.abs() + d.sqrt() * acc * h) * h;
            if lower.max(0.) >= threshold(best.0) {
                continue;
            }
            if k == 1 {
                unresolved = unresolved.min(lower);
                continue;
            }
            let (left, right) = ((i - k / 2, k / 2), (i + k / 2, k / 2));
            [stack[len], stack[len + 1]] = if v > 0. { [right, left] } else { [left, right] };
            len += 2;
        }
        use crate::util::meter::{self, Stage};
        if !meter::charge(Stage::Membership, visits, || (p, "closest convex offset pose".into())) {
            return None;
        }
        let (d, i, w, pose) = best;
        if !d.is_finite() || (d > (r - inside).max(0.).dpowi(2) && unresolved.max(0.) < threshold(d)) {
            return None;
        }
        let t = if i == n { self.roll[1] } else { self.roll[0] + self.span * (i as f64 / n as f64) };
        Some((d.sqrt() - r, pose.inverse().vector(w), t))
    }
}

impl Core {
    // Recover the frame from the six oriented supports. Require every
    // signed support, edge axis and corner centre exactly once. In
    // particular neither partial rounds nor unequal radii qualify.
    pub fn read(b: &Brep, eps: f64) -> Option<Self> {
        if b.faces().len() != 26 || !b.closed() {
            return None;
        }
        let mut planes = Vec::new();
        let mut balls = Vec::new();
        let mut rounds = Vec::new();
        for (index, face) in b.faces().iter().enumerate() {
            match face.surface {
                Surface::Plane(f) => {
                    planes.push((index, f.o, scale(f.z, if face.reversed { -1. } else { 1. })))
                }
                Surface::Sphere(f, r) if !face.reversed => balls.push((index, f.o, r)),
                Surface::Cylinder(f, r) if !face.reversed => rounds.push((index, f, r)),
                _ => return None,
            }
        }
        if (planes.len(), balls.len(), rounds.len()) != (6, 8, 12) {
            return None;
        }
        let radius = balls[0].2;
        let z = planes[0].2;
        let x = planes.iter().find(|(_, _, v)| dot(*v, z).abs() < 0.5)?.2;
        let mut frame = Frame::new(planes[0].1, z, x);
        let axes = [frame.x, frame.y, frame.z];
        let axis = |n: V| axes.iter().position(|&v| norm(cross(n, v)) < 1e-9);
        let mut supports = [[f64::NAN; 2]; 3];
        let mut faces = [usize::MAX; 27];
        for (index, o, n) in planes {
            let i = axis(n)?;
            let mut sign = [0.; 3];
            sign[i] = dot(n, axes[i]).signum();
            faces[Self::key(sign)] = index;
            supports[i][usize::from(sign[i] > 0.)] = frame.local(o)[i];
        }
        frame.o = frame.at(supports.map(|[l, h]| (l + h) / 2.));
        let half = supports.map(|[l, h]| (h - l) / 2. - radius);
        if !(radius > eps && half.iter().all(|&h| h > eps)) {
            return None;
        }
        let mut check = |index: usize, p: V, r: f64, along: Option<usize>| {
            let q = frame.local(p);
            let mut sign = [0.; 3];
            for i in 0..3 {
                if Some(i) == along {
                    continue;
                }
                if (q[i].abs() - half[i]).abs() > eps {
                    return false;
                }
                sign[i] = q[i].signum();
            }
            (r - radius).abs() <= eps && std::mem::replace(&mut faces[Self::key(sign)], index) == usize::MAX
        };
        for (index, p, r) in balls {
            if !check(index, p, r, None) {
                return None;
            }
        }
        for (index, f, r) in rounds {
            if !check(index, f.o, r, Some(axis(f.z)?)) {
                return None;
            }
        }
        let core = Self { frame, half, radius, faces };
        for v in b.vertices() {
            if (norm(core.displacement(frame.local(v.p))) - radius).abs() > eps {
                return None;
            }
        }
        Some(core)
    }
}
