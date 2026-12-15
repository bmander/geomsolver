//! Analytic contact of a ball offset of a box (lean/RoundedContact.lean).
//! Write the tool point as c + r n, with c on the inset box and n in
//! its outward normal cone. For the body velocity V, n · V(c+r n) =
//! n · V(c). A flat therefore needs one line clip, an edge needs a
//! perpendicular in the transverse plane, and a corner needs a plane
//! slice of the triangle of normal rays. No root search in source UV.
mod events;
mod continued;
pub(super) use continued::build as trimmed;
pub(crate) use continued::rounded_step;
pub(super) mod native;
pub(crate) use native::rounded_net;
mod visibility;
use super::field::{Core, Field};
use crate::space::{add, cross, dot, norm, scale, sub, unit};
use crate::{Brep, Frame, Motion, Trajectory, Twist, V};
pub use events::RoundedPanel;
pub use visibility::{RoundedCrossing, RoundedProfile, RoundedTrim};

/// Contact sheets of a uniformly rounded box in rigid motion. Time and
/// the coordinate along a section parameterise each regular sheet.
/// Sections include locally folded and buried
/// contacts. The global distance query is separate from their definition.
pub struct RoundedEnvelope {
    core: Core,
    path: Trajectory,
    roll: [f64; 2],
    error: f64,
    field: std::sync::OnceLock<Option<Field>>,
}

/// An evaluated point with its generating face in the original B-rep.
#[derive(Clone, Copy, Debug)]
pub struct RoundedPoint {
    /// Index into the input body's faces. Adjacent faces can share a point.
    pub face: usize,
    /// Motion parameter of the generating pose.
    pub time: f64,
    /// Point in the untransformed input body's coordinates.
    pub source: V,
    /// Carried point.
    pub point: V,
    /// Carried outward unit normal, including at a fold.
    pub normal: V,
}

#[derive(Clone, Copy, Debug)]
enum Domain {
    // Interpolate BOTH unnormalised directions and core points before
    // normalising. On an edge the direction is affine in station.
    Segment([V; 2], [V; 2]),
    Flat(V, V, V, V),
    Round([V; 2], [V; 2]),
    Corner(V, [V; 3]),
}

/// One connected contact branch at a pose. A source face can give
/// multiple branches. Branches meet on their inclusive source seams.
#[derive(Clone, Copy, Debug)]
pub struct RoundedSection {
    face: usize,
    time: f64,
    pose: Motion,
    frame: Frame,
    radius: f64,
    domain: Domain,
}

fn mix(a: V, b: V, u: f64) -> V {
    add(scale(a, 1. - u), scale(b, u))
}

fn sample(face: usize, time: f64, pose: Motion, frame: Frame, r: f64, c: V, n: V) -> RoundedPoint {
    let source = frame.at(add(c, scale(n, r)));
    RoundedPoint { face, time, source, point: pose.point(source), normal: pose.vector(frame.dir(n)) }
}

impl RoundedSection {
    /// Index into the original body's faces.
    pub fn face(&self) -> usize {
        self.face
    }

    /// True when every point on this source face is in contact at
    /// this instant. Such a section needs a second parameter.
    pub fn whole_face(&self) -> bool {
        !matches!(self.domain, Domain::Segment(..))
    }

    /// Evaluate on the unit interval. The second coordinate is used
    /// only for a whole face. A singleton section is constant.
    pub fn at(&self, [u, v]: [f64; 2]) -> Option<RoundedPoint> {
        if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) {
            return None;
        }
        let (c, n) = match self.domain {
            Domain::Segment([a, b], [s, t]) => (mix(a, b, u), mix(s, t, u)),
            Domain::Flat(o, x, y, n) => (add(o, add(scale(x, u), scale(y, v))), n),
            Domain::Round([a, b], [s, t]) => (mix(a, b, u), mix(s, t, v)),
            Domain::Corner(c, [x, y, z]) => (c, mix(x, mix(y, z, v), u)),
        };
        Some(sample(self.face, self.time, self.pose, self.frame, self.radius, c, unit(n)))
    }
}

impl RoundedEnvelope {
    /// Recognise the 26 uncut faces of a box with a common round radius.
    /// Sections use only the pose and velocity at the requested time.
    /// Only gap and inverse queries require two relative turns with a
    /// combined span under ten radians. Their distance error must be
    /// positive and smaller than the fillet radius.
    pub fn new(tool: &Brep, path: &Trajectory, roll: [f64; 2], error: f64) -> Option<Self> {
        if !roll.iter().all(|x| x.is_finite()) || roll[0] == roll[1] || !error.is_finite() || error <= 0. {
            return None;
        }
        let core = Core::read(tool, crate::geom::tolerance(tool.size()))?;
        if error >= core.radius {
            return None;
        }
        let roll = [roll[0].min(roll[1]), roll[0].max(roll[1])];
        Some(Self { core, path: path.clone(), roll, error, field: Default::default() })
    }

    fn field(&self) -> Option<&Field> {
        self.field.get_or_init(|| Field::new(self.core, &self.path, self.roll, self.error)).as_ref()
    }

    /// All instantaneous tangent contacts, before trimming. This does
    /// not include those parts of an endpoint pose with nonzero normal
    /// velocity. Returns None outside the sweep interval.
    pub fn sections(&self, time: f64) -> Option<Vec<RoundedSection>> {
        let [lo, hi] = self.roll;
        if !(lo..=hi).contains(&time) {
            return None;
        }
        let (m, vel) = self.body_velocity(time)?;
        let core = &self.core;
        let f = core.frame;
        let mut out = Vec::new();
        for (key, &face) in core.faces.iter().enumerate() {
            if face == usize::MAX {
                continue;
            }
            let sign = [1, 3, 9].map(|i| ((key / i) % 3) as f64 - 1.);
            section(core.half, sign, vel, |domain| {
                out.push(RoundedSection { face, time, pose: m, frame: f, radius: core.radius, domain })
            });
        }
        Some(out)
    }

    /// Minimum distance to the moving inset box minus the fillet radius,
    /// to the requested distance error. A strictly negative result beyond
    /// that error witnesses burial. None if the bound could not be met.
    pub fn gap(&self, point: V) -> Option<f64> {
        self.field()?.at(point, self.core.radius).map(|x| x.0)
    }

    /// Resolve a nearby point to a generating contact or endpoint pose.
    /// Time is solved numerically from the winning distance interval.
    /// Returns None for an unresolved foot or a competing pose that
    /// buries it by more than the distance error. Ties are not unique.
    pub fn contact_near(&self, point: V) -> Option<RoundedPoint> {
        let (gap, _, time) = self.field()?.witness(point, self.core.radius)?;
        let q = self.field()?.foot(point, time, gap)?;
        (self.gap(q.point)?.abs() <= self.error).then_some(q)
    }
}

// Slice a convex polygon by the zero of an affine functional. Include
// the vertices on the line once, including the two ends of a zero edge.
fn slice<const N: usize>(p: [V; N], g: [f64; N]) -> Option<[V; 2]> {
    let mut ends = None;
    for i in 0..N {
        let j = (i + 1) % N;
        let q = if g[i] == 0. {
            p[i]
        } else if (g[i] < 0. && g[j] > 0.) || (g[i] > 0. && g[j] < 0.) {
            mix(p[i], p[j], g[i] / (g[i] - g[j]))
        } else {
            continue;
        };
        ends.get_or_insert([q; 2])[1] = q;
    }
    ends
}

fn section(h: V, sign: V, vel: Twist, mut emit: impl FnMut(Domain)) {
    let c = [0, 1, 2].map(|i| sign[i] * h[i]);
    let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let normals = [0, 1, 2].map(|i| scale(axes[i], sign[i]));
    let zero = 64. * f64::EPSILON * (norm(vel.v0) + norm(vel.omega) * norm(h));
    let rate = |p, n| {
        let k = dot(vel.velocity(p), n);
        if k.abs() <= zero {
            0.
        } else {
            k
        }
    };
    match sign.iter().filter(|&&s| s != 0.).count() {
        1 => {
            let i = sign.iter().position(|&s| s != 0.).unwrap();
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let (x, y) = (scale(axes[j], h[j]), scale(axes[k], h[k]));
            let p = [sub(sub(c, x), y), sub(add(c, x), y), add(add(c, x), y), add(sub(c, x), y)];
            let g = p.map(|q| rate(q, sign));
            if g == [0.; 4] {
                emit(Domain::Flat(p[0], scale(x, 2.), scale(y, 2.), sign))
            } else if let Some(edge) = slice(p, g) {
                emit(Domain::Segment(edge, [sign; 2]))
            }
        }
        2 => {
            let i = sign.iter().position(|&s| s == 0.).unwrap();
            let (x, y) = (normals[(i + 1) % 3], normals[(i + 2) % 3]);
            let d = scale(axes[i], h[i]);
            let [l, r] = [sub(c, d), add(c, d)];
            let [a, b] = [l, r].map(|q| [rate(q, x), rate(q, y)]);
            if a == [0.; 2] && b == [0.; 2] {
                emit(Domain::Round([l, r], [x, y]));
                return;
            }
            // If the transverse velocity vanishes, the entire quarter
            // circle there is tangent, including directions not obtained
            // as limits of the regular branches.
            let k = usize::from((b[1] - a[1]).abs() > (b[0] - a[0]).abs());
            if a[k] != b[k] {
                let t = a[k] / (a[k] - b[k]);
                let j = 1 - k;
                if (0.0..=1.0).contains(&t) && ((1. - t) * a[j] + t * b[j]).abs() <= zero {
                    emit(Domain::Segment([mix(l, r, t); 2], [x, y]));
                }
            }
            // Intersect the station interval with the two nonnegative
            // components of each oriented perpendicular.
            for side in [-1., 1.] {
                let (mut lo, mut hi) = (0_f64, 1_f64);
                for (u, v) in [(-side * a[1], -side * b[1]), (side * a[0], side * b[0])] {
                    if u < 0. && v < 0. {
                        hi = -1.;
                        break;
                    }
                    if u < 0. {
                        lo = lo.max(u / (u - v))
                    }
                    if v < 0. {
                        hi = hi.min(u / (u - v))
                    }
                }
                if lo > hi {
                    continue;
                }
                let mut ns = [lo, hi].map(|t| {
                    let [u, v] = [0, 1].map(|j| side * ((1. - t) * a[j] + t * b[j]));
                    add(scale(x, (-v).max(0.)), scale(y, u.max(0.)))
                });
                if norm(ns[0]) <= zero {
                    ns[0] = ns[1]
                }
                if norm(ns[1]) <= zero {
                    ns[1] = ns[0]
                }
                if norm(ns[0]) > zero {
                    emit(Domain::Segment([mix(l, r, lo), mix(l, r, hi)], ns))
                }
            }
        }
        3 => {
            let g = normals.map(|n| rate(c, n));
            if g == [0.; 3] {
                emit(Domain::Corner(c, normals))
            } else if let Some(arc) = slice(normals, g) {
                emit(Domain::Segment([c; 2], arc))
            }
        }
        _ => unreachable!(),
    }
}

impl Field {
    // Refine only the winning pose. Let q be the inverse point and
    // d=q-clamp(q). On a fixed feature, the derivatives of |d|²/2
    // are d·q' and |active(q')|²+d·q''. Recompute the active set on
    // each step. At convergence c+r d/|d| is a tangent contact by
    // RoundedContact.foot and offset, or an endpoint with one-sided sign.
    pub(super) fn foot(&self, point: V, mut time: f64, gap: f64) -> Option<RoundedPoint> {
        let [a, b] = self.screws;
        let [lo, hi] = self.roll;
        let f = self.core.frame;
        let r = self.core.radius;
        let wa = scale(a.axis, a.ratio);
        let wb = scale(b.axis, b.ratio);
        // A witness may still lie across a feature transition from
        // the minimum. Bound the Newton step by a downhill search
        // window, expanding until the derivative changes sign.
        let (mut left, mut right) = (lo, hi);
        let mut reach = (hi - lo) / Self::INTERVALS as f64;
        for _ in 0..48 {
            let source = a.at(time).ok()?;
            let observer = b.at(time).ok()?;
            let back = observer.then(source.inverse());
            let x = back.point(point);
            let q = f.local(x);
            let d = self.core.displacement(q);
            let length = norm(d);
            if !(length > 0.) {
                return None;
            }
            let speed = back.velocity(point);
            let v = f.dir_local(speed);
            let slope = dot(d, v);
            let scale_v = norm(wa) * norm(sub(x, a.origin)) + norm(wb) * norm(sub(point, b.origin));
            if slope.abs() <= 128. * f64::EPSILON * length * scale_v
                || (time == lo && slope >= 0.)
                || (time == hi && slope <= 0.)
            {
                if length - r > gap + self.error {
                    return None;
                }
                let sign = d.map(|x| if x == 0. { 0. } else { x.signum() });
                let face = self.core.faces[Core::key(sign)];
                return Some(sample(face, time, back.inverse(), f, r, sub(q, d), unit(d)));
            }
            // q' = R_a^-1 V_b - V_a(q). Both angular velocities
            // are constant in their respective rotation frames.
            let acceleration = sub(
                source.inverse().vector(cross(wb, observer.velocity(point))),
                cross(wa, add(scale(speed, 2.), a.velocity(x))),
            );
            let active = [0, 1, 2].map(|i| if d[i] == 0. { 0. } else { v[i] });
            let curvature = dot(active, active) + dot(d, f.dir_local(acceleration));
            if slope < 0. {
                left = time;
            } else {
                right = time;
            }
            let trial = time - slope / curvature;
            let next = if curvature > 0. && left < trial && trial < right && (trial - time).abs() <= reach {
                trial
            } else if left > lo && right < hi {
                left + (right - left) / 2.
            } else {
                (time - slope.signum() * reach).clamp(left, right)
            };
            reach *= 2.;
            if next == time {
                return None;
            }
            time = next;
        }
        None
    }
}
