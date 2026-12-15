//! Distance to the moving inner box. Rigid transforms preserve a ball,
//! so the union of its radius-r offsets is the radius-r offset of the
//! union. No meshing of the tool and no time-step inflation are needed.
use crate::geom::{Frame, Surface};
use crate::space::{cross, dot, norm, scale, sub};
use crate::topo::Brep;
use crate::trajectory::{Motion, Trajectory};
use crate::V;

pub(super) struct Core {
    pub frame: Frame,
    pub half: V,
    pub radius: f64,
}

impl Core {
    fn displacement(&self, q: V) -> V {
        [0, 1, 2].map(|i| q[i] - q[i].clamp(-self.half[i], self.half[i]))
    }
}

// Midpoints of a binary subdivision. Share inverse transforms (and
// their derivatives) across queries, but bound the *whole* interval.
pub(super) struct Field {
    pub core: Core,
    nodes: Vec<Motion>,
    span: f64,
    pivot: V,
    spin2: f64,
    offset: f64,
    error: f64,
}

impl Field {
    pub fn new(core: Core, path: &Trajectory, [lo, hi]: [f64; 2], error: f64) -> Option<Self> {
        let Trajectory::Relative { source, observer } = path else { return None };
        let a = source.screw().filter(|s| s.is_turn())?;
        let b = observer.screw().filter(|s| s.is_turn())?;
        // q(t) = Ra^-1 (Rb (p-B) + B-A) + A in the tool frame.
        // Twice differentiating the product costs (|a|+|b|)^2 on
        // p-B, and only |a|^2 on the fixed displacement B-A.
        let spin2 = (a.ratio.abs() + b.ratio.abs()).powi(2);
        let offset = a.ratio.powi(2) * norm(sub(b.origin, a.origin));
        let f = core.frame;
        let local = Motion::of_parts([f.x, f.y, f.z], [[0.; 3]; 3], f.local([0.; 3]), [0.; 3]);
        let span = hi - lo;
        if !(span > 0. && span * spin2.sqrt() < 10.) {
            return None;
        }
        let n = 1 << 13;
        let nodes = (0..=n)
            .map(|i| {
                let t = lo + span * (i as f64 / n as f64);
                Some(path.at(t).ok()?.inverse().then(local))
            })
            .collect::<Option<_>>()?;
        Some(Self { core, nodes, span, pivot: b.origin, spin2, offset, error })
    }

    // Return a witnessed distance and the winning pose. A witness
    // strictly inside suffices for bracketing. Otherwise all competing
    // intervals must be excluded to error, or the query declines.
    pub fn at(&self, p: V, inside: f64) -> Option<(f64, V)> {
        let n = self.nodes.len() - 1;
        let r = self.core.radius;
        let acc = self.spin2 * norm(sub(p, self.pivot)) + self.offset;
        let mut best = (f64::INFINITY, 0, [0.; 3]);
        let mut stack = [(0usize, 0usize); 16];
        stack[0] = (n / 2, n / 2);
        let mut len = 1;
        let mut visits = 0;
        let mut unresolved = f64::INFINITY;
        for i in [0, n] {
            let w = self.core.displacement(self.nodes[i].point(p));
            let d = dot(w, w);
            if d < best.0 {
                best = (d, i, w);
            }
        }
        while len > 0 && best.0 > (r - inside).max(0.).powi(2) {
            visits += 1;
            len -= 1;
            let (i, k) = stack[len];
            let m = self.nodes[i];
            let w = self.core.displacement(m.point(p));
            let d = dot(w, w);
            if d < best.0 {
                best = (d, i, w);
            }
            let v = 2. * dot(w, m.velocity(p));
            let h = self.span * (k as f64 / n as f64);
            // RoundedSweep.support summed over the three axes and
            // RoundedSweep.prune: the projected quadratic remainder
            // is at worst -|w| acc h². Visit the downhill half first.
            let lower = d - (v.abs() + d.sqrt() * acc * h) * h;
            if lower >= best.0 - self.error * r {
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
        if !meter::charge(Stage::Membership, visits, || (p, "closest rounded box pose".into())) {
            return None;
        }
        let (d, i, w) = best;
        if d > (r - inside).max(0.).powi(2) && unresolved < d - self.error * r {
            return None;
        }
        Some((d.sqrt() - r, self.nodes[i].inverse().vector(w)))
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
        for face in b.faces() {
            match face.surface {
                Surface::Plane(f) => planes.push((f.o, scale(f.z, if face.reversed { -1. } else { 1. }))),
                Surface::Sphere(f, r) if !face.reversed => balls.push((f.o, r)),
                Surface::Cylinder(f, r) if !face.reversed => rounds.push((f, r)),
                _ => return None,
            }
        }
        if (planes.len(), balls.len(), rounds.len()) != (6, 8, 12) {
            return None;
        }
        let radius = balls[0].1;
        let z = planes[0].1;
        let x = planes.iter().find(|(_, v)| dot(*v, z).abs() < 0.5)?.1;
        let mut frame = Frame::new(planes[0].0, z, x);
        let axes = [frame.x, frame.y, frame.z];
        let axis = |n: V| axes.iter().position(|&v| norm(cross(n, v)) < 1e-9);
        let mut supports = [[f64::NAN; 2]; 3];
        for (o, n) in planes {
            let i = axis(n)?;
            supports[i][usize::from(dot(n, axes[i]) > 0.)] = frame.local(o)[i];
        }
        frame.o = frame.at(supports.map(|[l, h]| (l + h) / 2.));
        let half = supports.map(|[l, h]| (h - l) / 2. - radius);
        if !(radius > eps && half.iter().all(|&h| h > eps)) {
            return None;
        }
        let mut seen = [false; 20];
        let mut check = |p: V, r: f64, along: Option<usize>| {
            let q = frame.local(p);
            let mut key = along.map_or(0, |i| 8 + 4 * i);
            let mut bit = 1;
            for i in 0..3 {
                if Some(i) == along {
                    continue;
                }
                if (q[i].abs() - half[i]).abs() > eps {
                    return false;
                }
                if q[i] > 0. {
                    key += bit
                }
                bit *= 2;
            }
            (r - radius).abs() <= eps && !std::mem::replace(&mut seen[key], true)
        };
        for (p, r) in balls {
            if !check(p, r, None) {
                return None;
            }
        }
        for (f, r) in rounds {
            if !check(f.o, r, Some(axis(f.z)?)) {
                return None;
            }
        }
        let core = Self { frame, half, radius };
        for v in b.vertices() {
            if (norm(core.displacement(frame.local(v.p))) - radius).abs() > eps {
                return None;
            }
        }
        Some(core)
    }
}
