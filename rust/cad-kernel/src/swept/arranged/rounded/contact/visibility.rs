//! Global trimming in the parameter of a section, with the contact at
//! its own pose kept symbolic. Never infer exposure between samples.
use crate::util::fmath::Det;
use super::*;
use crate::swept::envelope::Visibility;

/// A closed interval of a regular section. The intervals cover the
/// whole section. An unresolved interval can contain a trim, a fold,
/// or a tangency. Its endpoints are bounds, not inferred intersections.
#[derive(Clone, Copy, Debug)]
pub struct RoundedTrim {
    /// Parameter range in the first coordinate of RoundedSection::at.
    pub range: [f64; 2],
    /// Decision for the entire range over the complete motion.
    pub visibility: Visibility,
}

struct Arc {
    ends: [V; 2],
    center: V,
    radius: f64,
    sag: f64,
}
impl Arc {
    // The inset position is linear. The normal follows a minor
    // great-circle arc with nonuniform speed. The difference from
    // linear interpolation consists of a radial and a station error.
    fn new(section: &RoundedSection, range: [f64; 2]) -> Option<Self> {
        let Domain::Segment(_, [x, y]) = section.domain else { return None };
        let [a, b] = range.map(|u| section.at([u, 0.]).unwrap());
        let [l, h] = range.map(|u| norm(mix(x, y, u)));
        let chord = norm(sub(a.normal, b.normal));
        let sag = section.radius * (0.25 * chord * chord + 0.25 * chord * (l - h).abs() / l.min(h));
        let radius = 0.5 * norm(sub(a.point, b.point)) + sag;
        Some(Self { ends: [a.point, b.point], center: mix(a.point, b.point, 0.5), radius, sag })
    }
}

struct Search<'a> {
    field: &'a Field,
    time: f64,
    spin: f64,
    size: f64,
    margin: f64,
}
impl Search<'_> {
    fn motion(&self, t: f64) -> Option<Motion> {
        let [a, b] = self.field.screws;
        Some(b.at(t).ok()?.then(a.at(t).ok()?.inverse()))
    }

    // A lower bound on half the second derivative of squared distance
    // to the inset, throughout a time neighborhood of the contact.
    // The first derivative there is zero. Clamp is C0, squared
    // distance is C1, and the bound need only hold almost everywhere.
    fn local(&self, arc: &Arc, m: Motion, dt: f64) -> bool {
        let [a, b] = self.field.screws;
        let core = &self.field.core;
        let f = core.frame;
        let p = arc.center;
        let x = m.point(p);
        let q = f.local(x);
        let w = core.displacement(q);
        let v = m.velocity(p);
        let wa = scale(a.axis, a.ratio);
        let wb = scale(b.axis, b.ratio);
        let acc = sub(m.vector(cross(wb, cross(wb, sub(p, b.origin)))), cross(wa, add(scale(v, 2.), a.velocity(x))));
        let speed = self.spin * norm(sub(p, b.origin)) + a.ratio.abs() * norm(sub(b.origin, a.origin));
        let dq = arc.radius + speed * dt + self.margin;
        let dv = self.spin * dq;
        let da = self.spin * dv;
        let mut lower = dot(w, f.dir_local(acc)) - norm(acc) * dq - (norm(w) + dq) * da;
        let vel = f.dir_local(v);
        for i in 0..3 {
            if w[i].abs() > dq {
                lower += (vel[i].abs() - dv).max(0.).dpowi(2)
            }
        }
        lower > self.margin * self.size * self.spin.dpowi(2)
    }

    fn classify(&self, s: &RoundedSection, range: [f64; 2]) -> Option<Visibility> {
        let arc = Arc::new(s, range)?;
        let core = &self.field.core;
        let f = core.frame;
        let r = core.radius;
        let [lo, hi] = self.field.roll;
        let t = self.time;
        let m = self.motion(t)?;
        let local = self.local(&arc, m, 0.);
        let mut dt = hi - lo;
        if local {
            for _ in 0..40 {
                if self.local(&arc, m, dt) {
                    break;
                }
                dt *= 0.5;
            }
        }
        let local = local && self.local(&arc, m, dt);
        let [a, b] = self.field.screws;
        let acc = self.spin.dpowi(2) * (norm(sub(arc.center, b.origin)) + arc.radius)
            + a.ratio.dpowi(2) * norm(sub(a.origin, b.origin));
        let mut queue = vec![];
        if !local {
            // A single interior witness can settle the whole subarc
            // even where the test for positive curvature fails.
            if let Some((gap, _, u)) = self.field.witness(arc.center, arc.radius + self.margin) {
                if gap < -arc.radius - self.margin {
                    return Some(Visibility::Buried { at: u });
                }
            }
        }
        if local {
            if t - dt > lo {
                queue.push((lo, t - dt))
            }
            if t + dt < hi {
                queue.push((t + dt, hi))
            }
        } else {
            queue.push((lo, hi))
        }
        let mut visits = 0;
        let mut uncertain = !local;
        while let Some((l, h)) = queue.pop() {
            visits += 1;
            if visits > 256 {
                return Some(Visibility::Unresolved);
            }
            let u = l + (h - l) * 0.5;
            let pose = self.motion(u)?;
            let q = f.local(pose.point(arc.center));
            let d = core.displacement(q);
            let ends = arc.ends.map(|p| f.local(pose.point(p)));
            // Convexity of distance to the inset and the chord error.
            if ends.iter().all(|&x| norm(core.displacement(x)) + arc.sag + self.margin < r) {
                return Some(Visibility::Buried { at: u });
            }
            let len = norm(d);
            let half = (h - l) * 0.5;
            // Project onto a single supporting plane of the inset.
            // The chord's extremum is at an endpoint. Taylor bound
            // each endpoint in time and pay the sag just once.
            let mut lower = f64::INFINITY;
            for i in 0..2 {
                let rate = dot(d, f.dir_local(pose.velocity(arc.ends[i]))).abs();
                lower = lower.min(dot(d, add(d, sub(ends[i], q))) - rate * half);
            }
            if lower > len * (r + arc.sag + self.margin + 0.5 * acc * half * half) {
                continue;
            }
            if u == l || u == h || half * self.spin * self.size < self.margin {
                return Some(Visibility::Unresolved);
            }
            if len <= r + arc.radius + self.margin && half * self.spin * self.size <= arc.radius {
                uncertain = true;
                continue;
            }
            queue.push((l, u));
            queue.push((u, h));
        }
        Some(if uncertain { Visibility::Unresolved } else { Visibility::Exposed })
    }
}

impl RoundedEnvelope {
    /// Partition each regular contact section at this pose by global
    /// visibility. max_cells bounds leaves per section. Preserve all
    /// unresolved intervals. Subdivision stops at parameter width 1e-8.
    /// A whole-face contact needs a second
    /// parameter and returns None. The distance fit tolerance is not
    /// used to displace the boundary.
    pub fn trim_sections(&self, time: f64, max_cells: usize) -> Option<Vec<RoundedProfile>> {
        if max_cells == 0 {
            return None;
        }
        let field = self.field()?;
        let [a, b] = field.screws;
        let spin = a.ratio.abs() + b.ratio.abs();
        let size = norm(self.core.half)
            + self.core.radius
            + norm(sub(self.core.frame.o, a.origin))
            + norm(sub(b.origin, a.origin));
        let margin = 256. * f64::EPSILON * (size + norm(self.core.frame.o));
        let search = Search { field, time, spin, size, margin };
        self.sections(time)?
            .into_iter()
            .map(|s| {
                let mut queue = std::collections::VecDeque::from([[0., 1.]]);
                let mut out = Vec::new();
                while let Some([l, h]) = queue.pop_front() {
                    let visibility = search.classify(&s, [l, h])?;
                    let m = (l + h) * 0.5;
                    if visibility == Visibility::Unresolved
                        && queue.len() + out.len() + 1 < max_cells
                        && h - l > 1e-8
                        && l < m
                        && m < h
                    {
                        queue.push_back([l, m]);
                        queue.push_back([m, h]);
                    } else {
                        out.push(RoundedTrim { range: [l, h], visibility })
                    }
                }
                out.sort_by(|a, b| a.range[0].total_cmp(&b.range[0]));
                let crossings = search.crossings(&s, &out);
                Some(RoundedProfile { section: s, intervals: out, crossings })
            })
            .collect()
    }
}

/// A transverse self-trim at a fixed section time. Both generators
/// give the same point. The second can be an endpoint pose.
#[derive(Clone, Copy, Debug)]
pub struct RoundedCrossing {
    /// Parameter of the cut on the first section.
    pub parameter: f64,
    /// Source identities, poses and normals, in section then competitor order.
    pub contacts: [RoundedPoint; 2],
}

/// The complete partition at one instant, plus any isolated transverse
/// cuts recovered inside the unresolved intervals.
#[derive(Clone, Debug)]
pub struct RoundedProfile {
    /// The uncut analytic section.
    pub section: RoundedSection,
    /// Ordered cover including any unresolved cells.
    pub intervals: Vec<RoundedTrim>,
    /// Refined transverse cuts. A missing cut is not a proof of visibility.
    pub crossings: Vec<RoundedCrossing>,
}

impl RoundedSection {
    // Differentiate the normalized linear interpolation.
    fn tangent(&self, u: f64) -> Option<V> {
        let Domain::Segment([a, b], [x, y]) = self.domain else { return None };
        let n = mix(x, y, u);
        let e = unit(n);
        let w = sub(y, x);
        let dn = scale(sub(w, scale(e, dot(w, e))), self.radius / norm(n));
        Some(self.pose.vector(self.frame.dir(add(sub(b, a), dn))))
    }
}

impl Search<'_> {
    // Solve D(u,tau)=0, D_tau=0, where D is signed radial distance
    // to the other pose. Eliminate tau with the normal foot solve.
    // Its derivative drops out by stationarity, or tau is an endpoint.
    fn cut(&self, s: &RoundedSection, mut inside: f64, mut outside: f64, mut witness: f64) -> Option<RoundedCrossing> {
        let mut u = inside;
        for _ in 0..36 {
            let q = s.at([u, 0.])?;
            let other = self.field.foot(q.point, witness, f64::INFINITY)?;
            if (other.time - q.time).abs() * self.spin < 1e-8 {
                return None;
            }
            witness = other.time;
            let residual = dot(sub(q.point, other.point), other.normal);
            let derivative = dot(s.tangent(u)?, other.normal);
            if norm(sub(q.point, other.point)) <= 4. * self.margin {
                if derivative.abs() < self.margin
                    || self.field.at(q.point, self.field.core.radius)?.0 < -self.field.error
                {
                    return None;
                }
                return Some(RoundedCrossing { parameter: u, contacts: [q, other] });
            }
            if residual < 0. {
                inside = u
            } else {
                outside = u
            }
            let next = u - residual / derivative;
            u = if next > inside.min(outside) && next < inside.max(outside) { next } else { (inside + outside) * 0.5 };
        }
        None
    }

    fn crossings(&self, s: &RoundedSection, cells: &[RoundedTrim]) -> Vec<RoundedCrossing> {
        let mut last: Option<&RoundedTrim> = None;
        let mut cuts = Vec::new();
        for c in cells {
            use Visibility::{Buried, Exposed, Unresolved};
            if c.visibility == Unresolved {
                continue;
            }
            if let Some(prev) = last {
                let (l, r) = (prev.range[1], c.range[0]);
                let candidate = match (prev.visibility, c.visibility) {
                    (Buried { at }, Exposed) => self.cut(s, l, r, at),
                    (Exposed, Buried { at }) => self.cut(s, r, l, at),
                    _ => None,
                };
                if let Some(x) = candidate {
                    cuts.push(x)
                }
            }
            last = Some(c);
        }
        cuts
    }
}
