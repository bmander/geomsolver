//! Critical values of *time* on the source contact set (Machchhar
//! 2026, §6). Independent of viewing direction and of global visibility.
//! Sampled discovery, then local interval checks. See CriticalTime.lean.
use super::*;
use crate::{
    jets::{self, Coef, S, S3},
    topo::{Coedge, Pcurve},
    util::taylor::{cross_to, dot_to},
};

#[path = "critical/isolate_time.rs"]
mod isolate_time;
pub use isolate_time::{CriticalCover, CriticalRegion, CriticalStop};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CriticalKind {
    Minimum,
    Maximum,
    Saddle,
    Concave,
    Convex,
}

type Box4 = [Span; 4];

#[derive(Debug, Clone)]
pub struct CriticalEvent {
    pub face: usize,
    /// Loop and coedge within this face. None for a face stationary point.
    pub side: Option<(usize, usize)>,
    /// When present, (cylinder face, sign). r is sign times its lifted angle
    /// (in radians), increasing along the original edge.
    pub trace_angle: Option<(usize, f64)>,
    /// Local uniqueness box and root enclosure in (u,v,r,t).
    /// The edge parameter r is fixed by r = 0 for a face.
    pub unique: Box4,
    pub within: Box4,
    pub kind: CriticalKind,
    /// Negative outward theta on a smooth face. Never discard a visit
    /// based on this flag alone. A trim supplies only a one-sided jet.
    pub negative_theta: Option<bool>,
}

#[derive(Debug, Default)]
pub struct CriticalReport {
    pub events: Vec<CriticalEvent>,
    pub starts: usize,
    /// Failed starts, including false positives of the sign filter.
    pub unresolved: usize,
    pub outside_trim: usize,
    pub unsupported_sides: usize,
}

struct Chart<'e, 'a> {
    env: &'e Envelope<'a>,
    trace: Option<inverse::Trace<'a>>,
    i: usize,
    side: Option<(usize, usize)>,
}

struct SystemJet<C> {
    value: [C; 4],
    jac: [[C; 4]; 4],
    area2: C,
    // Positive UV pivot and determinant for the inverse foot.
    pivot: C,
    det: C,
    // Hessian determinant or the oriented boundary test.
    test: C,
}

fn positive(x: Iv) -> Option<bool> {
    if x.lo() > 0. {
        Some(true)
    } else if x.hi() < 0. {
        Some(false)
    } else {
        None
    }
}

impl SystemJet<Iv> {
    fn classify(&self, boundary: bool, reversed: bool) -> Option<(CriticalKind, Option<bool>)> {
        use CriticalKind::*;
        if !(self.area2.lo() > 0. && self.pivot.lo() > 0. && self.det.lo() > 0.) {
            return None;
        }
        let increasing = positive(self.jac[0][3])?;
        let pos = positive(self.test)?;
        if boundary {
            return Some((if pos { Concave } else { Convex }, None));
        }
        // det(Hess T) = det(Hess f)/ft². When positive the sign
        // of Tuu = -fuu/ft distinguishes a birth from a death.
        let kind = if !pos {
            Saddle
        } else if positive(self.jac[1][0])? == increasing {
            Maximum
        } else {
            Minimum
        };
        Some((kind, Some(increasing != reversed)))
    }
}

fn grad<C: Coef>(f: S<C>) -> S3<C> {
    [0, 1, 2].map(|k| f.partial(k))
}

impl Chart<'_, '_> {
    fn edge(&self) -> Option<&Coedge> {
        self.side
            .map(|(l, j)| &self.env.tool.faces()[self.i].loops[l][j])
    }

    fn fixed(&self, k: usize) -> Option<f64> {
        match &self.edge()?.pcurve {
            Pcurve::Line { a, b } if a[k] == b[k] => Some(a[k]),
            _ => None,
        }
    }

    // The three Taylor variables are u,v,r. Keep t derivatives in a
    // separate column so only the motion's second jet is required.
    fn read<C: Coef>(&self, [u, v, r, t]: [C; 4]) -> Option<SystemJet<C>> {
        let Trajectory::General(path) = self.env.path else {
            return None;
        };
        let pose = Pose::from(path.motion_jet(t.iv().0?)?);
        let face = &self.env.tool.faces()[self.i];
        let [u, v, r] = [S::var(0, u), S::var(1, v), S::var(2, r)];
        // Eliminate fixed coordinates on isoparametric lines. At a
        // spline domain end we may only evaluate the one-sided jet.
        // Keep the corresponding identity equation in the 4x4 system.
        let uv = [0, 1].map(|i| self.fixed(i).map_or([u, v][i], |x| S::var(i, C::of(x))));
        let p = jets::surface(&face.surface, uv[0], uv[1])?;
        let [a, b] = [0, 1].map(|k| p.map(|q| q.partial(k)));
        let n = cross_to(a, b, 2);
        let c = |x| S::constant(C::from_iv(x));
        let arm = [0, 1, 2].map(|i| p[i] - c(pose.origin[i]));
        let apply = |m: [I3; 3], v: S3<C>| m.map(|row| dot_to(row.map(c), v, 2));
        let nw = apply(pose.r, n);
        let dn = apply(pose.dr, n);
        let speed = apply(pose.dr, arm);
        let acc = apply(pose.ddr, arm);
        let w = [0, 1, 2].map(|i| speed[i] + c(pose.dc[i]));
        let dw = [0, 1, 2].map(|i| acc[i] + c(pose.ddc[i]));
        let f = dot_to(nw, w, 2);
        let ft = dot_to(dn, w, 1) + dot_to(nw, dw, 1);
        let one = C::of(1.);
        let zero = S::of(0.);
        let (rows, time, pivot, det, test) = if let Some(side) = self.edge() {
            let e = self.env.tool.edge(side.edge);
            // A stored pcurve gives explicit constraints. For an inverse
            // trim solve both foot equations, retaining the actual gap.
            let [g, h] = match &side.pcurve {
                Pcurve::Inverse { .. } => {
                    let EdgeCurve::Curve(curve) = &e.curve else {
                        return None;
                    };
                    let q = match &self.trace {
                        Some(trace) => trace.curve(r.value())?,
                        None => jets::curve(curve, r)?,
                    };
                    let gap = [0, 1, 2].map(|i| p[i] - q[i]);
                    [dot_to(a, gap, 2), dot_to(b, gap, 2)]
                }
                Pcurve::Curve(curve) => {
                    let q = match &self.trace {
                        Some(trace) => trace.curve(r.value())?,
                        None => jets::curve(curve, r)?,
                    };
                    [u - q[0], v - q[1]]
                }
                Pcurve::Line { a, b } => {
                    let s = (r - S::of(e.t[0])) / (S::of(e.t[1]) - S::of(e.t[0]));
                    [0, 1].map(|i| [u, v][i] - S::of(a[i]) - s * (S::of(b[i]) - S::of(a[i])))
                }
            };
            // D = k d/dr on the lifted trim. At stationarity D(Df)
            // equals k² Frr. Requiring k>0 preserves edge orientation.
            let d = cross_to(grad(g), grad(h), 1);
            let along = dot_to(d, grad(f), 1);
            let second = dot_to(d, grad(along), 0).value();
            let left = if side.reversed != face.reversed {
                -one
            } else {
                one
            };
            let hsign = left * (f.d(0) * d[1].value() - f.d(1) * d[0].value());
            (
                [f, g, h, along],
                [ft, zero, zero, dot_to(d, grad(ft), 0)],
                g.d(0),
                d[2].value(),
                second * hsign,
            )
        } else {
            let [fu, fv, _] = grad(f);
            (
                [f, fu, fv, r],
                [ft, ft.partial(0), ft.partial(1), zero],
                one,
                one,
                fu.d(0) * fv.d(1) - fu.d(1) * fv.d(0),
            )
        };
        let mut jac =
            [0, 1, 2, 3].map(|i| [rows[i].d(0), rows[i].d(1), rows[i].d(2), time[i].value()]);
        for i in 0..2 {
            if self.fixed(i).is_some() {
                jac[0][i] = C::of(0.);
                jac[3][i] = C::of(0.);
            }
        }
        Some(SystemJet {
            value: rows.map(|q| q.value()),
            jac,
            area2: dot_to(n, n, 0).value(),
            pivot,
            det,
            test,
        })
    }
}

fn includes(a: Box4, b: Box4) -> bool {
    (0..4).all(|i| a[i][0] <= b[i][0] && b[i][1] <= a[i][1])
}

impl CriticalEvent {
    /// Compare two searches of the same source and motion. A failed
    /// containment check does not prove the events distinct.
    pub fn same_root(&self, other: &Self) -> bool {
        self.face == other.face
            && self.side == other.side
            && self.trace_angle == other.trace_angle
            && (includes(self.unique, other.within) || includes(other.unique, self.within))
    }
}

impl Chart<'_, '_> {
    fn lift(&self, r: f64) -> (Uv, Uv) {
        let side = self.edge().unwrap();
        let b = self.env.tool;
        side.pcurve.at_and_derivative(
            r,
            b.edge(side.edge),
            &b.faces()[self.i].surface,
            b.vertices(),
        )
    }

    fn check(&self, mut x: [f64; 4], span: Box4) -> Option<CriticalEvent> {
        let width = span.map(|[a, b]| b - a);
        let face = &self.env.tool.faces()[self.i];
        // A Newton iterate for a curved edge can overshoot the trim
        // bounds in UV even when r is interior (a disk at grazing).
        // The surface evaluator enforces its own parameter domain.
        let first = if self.side.is_some() { 2 } else { 0 };
        let inside = |x: [f64; 4]| {
            x.iter().all(|q| q.is_finite())
                && (first..4).all(|i| x[i] >= span[i][0] && x[i] <= span[i][1])
        };
        for _ in 0..14 {
            if !inside(x) {
                return None;
            }
            let SystemJet {
                value: mut step,
                mut jac,
                ..
            } = self.read(x)?;
            if !crate::util::linalg::lu_solve(4, jac.as_flattened_mut(), &mut step) {
                return None;
            }
            x = [0, 1, 2, 3].map(|i| x[i] - step[i]);
            if (0..4).all(|i| step[i].abs() < 1e-10 * width[i]) {
                break;
            }
        }
        if !inside(x) {
            return None;
        }
        // The implicit foot equation may also describe a different
        // branch. Check the numerical lift, including periodic sheet.
        // Angular proposals use a different coordinate and are checked
        // against the interval lift in probe instead.
        if self.side.is_some() && self.trace.is_none() {
            let (uv, _) = self.lift(x[2]);
            if !(0..2).all(|i| (uv[i] - x[i]).abs() <= 1e-7 * width[i]) {
                return None;
            }
        }
        let unique = [0, 1, 2, 3].map(|i| [x[i] - width[i] * 1e-8, x[i] + width[i] * 1e-8]);
        if !self.smooth(unique) {
            return None;
        }
        let over = self.read(unique.map(iv))?;
        let (kind, negative_theta) = over.classify(self.side.is_some(), face.reversed)?;
        let (mid, rad) = isolate::about(&unique);
        let fm = self.read(mid.map(Iv::point))?.value;
        let (_, k) = isolate::image(mid, rad, fm, over.jac).ok()?;
        if !(0..4).all(|i| k[i].lo() > unique[i][0] && k[i].hi() < unique[i][1]) {
            return None;
        }
        Some(CriticalEvent {
            face: self.i,
            side: self.side,
            trace_angle: self.trace.as_ref().map(|t| (t.cylinder, t.sign)),
            unique,
            within: k.map(|q| [q.lo(), q.hi()]),
            kind,
            negative_theta,
        })
    }

    fn start(&self, out: &mut CriticalReport, x: [f64; 4]) {
        out.starts += 1;
        let domain = &self.env.domains[self.i];
        let [u, v] = [0, 1].map(|k| [domain.lo[k], domain.hi[k]]);
        let r = self
            .edge()
            .map_or([-1., 1.], |s| self.env.tool.edge(s.edge).t);
        let r = self.trace.as_ref().map_or(r, |t| t.span);
        let Some(hit) = self.check(x, [u, v, r, self.env.span]) else {
            out.unresolved += 1;
            return;
        };
        let [u, v, ..] = hit.within.map(|[a, b]| (a + b) * 0.5);
        if self.side.is_none() && !domain.contains(self.env.tool, self.i, [u, v]) {
            out.outside_trim += 1;
            return;
        }
        // Duplicate only when one proved root lies in the other's
        // uniqueness box on the very same incident side.
        if !out
            .events
            .iter()
            .rev()
            .take_while(|e| e.face == self.i && e.side == self.side)
            .any(|e| e.same_root(&hit))
        {
            out.events.push(hit)
        }
    }
}

// Discovery only. Hoist the source jet out of the time loop. The
// bracket test can miss even numbers of zeros or small closed loops.
struct Sample {
    p: V,
    n: V,
    rows: [(V, V); 2],
}

impl Sample {
    fn new(s: &Surface, uv: Uv, tangent: Option<Uv>) -> Option<Self> {
        let [p, a, b, aa, ab, bb] = solve::derivatives(s, uv)?;
        let n = cross(a, b);
        let nu = add(cross(aa, b), cross(a, ab));
        let nv = add(cross(ab, b), cross(a, bb));
        let rows = if let Some([x, y]) = tangent {
            [
                (
                    add(scale(a, x), scale(b, y)),
                    add(scale(nu, x), scale(nv, y)),
                ),
                ([0.; 3], [0.; 3]),
            ]
        } else {
            [(a, nu), (b, nv)]
        };
        Some(Self { p, n, rows })
    }

    fn signs(&self, w: Twist) -> (u8, u8) {
        let vel = w.velocity(self.p);
        let mut lo = 0;
        let mut hi = 0;
        let mut put = |bit, x| {
            if x <= 0. {
                lo |= bit
            }
            if x >= 0. {
                hi |= bit
            }
        };
        put(1, dot(self.n, vel));
        for (i, (q, dn)) in self.rows.iter().enumerate() {
            put(2 << i, dot(*dn, vel) + dot(self.n, cross(w.omega, *q)));
        }
        (lo, hi)
    }
}

fn scan<const N: usize>(samples: [&Sample; N], times: &[(f64, Twist)], mut start: impl FnMut(f64)) {
    let mut prev = (0, 0);
    for (j, &(t, w)) in times.iter().enumerate() {
        let now = samples
            .iter()
            .map(|s| s.signs(w))
            .fold((0, 0), |(a, b), (c, d)| (a | c, b | d));
        if j > 0 && (prev.0 | now.0) & (prev.1 | now.1) == 7 {
            start((times[j - 1].0 + t) * 0.5)
        }
        prev = now;
    }
}

fn nodes([a, b]: Span, mut knots: Vec<f64>, n: usize) -> Vec<f64> {
    knots.extend((0..n).map(|i| a + (b - a) * (i as f64 / n as f64)));
    knots.push(b);
    knots.sort_by(f64::total_cmp);
    knots.dedup();
    knots
}

impl Envelope<'_> {
    /// Search smooth face and coedge interiors. Resolution supplies
    /// spatial samples per parameter axis in addition to spline knots.
    /// Only local roots are checked. Trim membership and inverse branch
    /// selection are numerical, and a blank report is not an exclusion.
    pub fn critical_times(
        &self,
        resolution: usize,
        bins: usize,
    ) -> Result<CriticalReport, KernelError> {
        if !(1..=256).contains(&resolution) || !(1..=16384).contains(&bins) {
            return Err(KernelError::failed("invalid critical time grid"));
        }
        let Trajectory::General(path) = self.path else {
            return Err(KernelError::failed("need interval motion jet"));
        };
        if path.motion_jet(iv(self.span).0.unwrap()).is_none() {
            return Err(KernelError::failed("need interval motion jet"));
        }
        let times = nodes(self.span, vec![], bins)
            .into_iter()
            .map(|t| self.path.at(t).map(|m| (t, Twist::body(m))))
            .collect::<Result<Vec<_>, _>>()?;
        let mut out = CriticalReport::default();
        for (i, face) in self.tool.faces().iter().enumerate() {
            let s = &face.surface;
            let d = &self.domains[i];
            // On a planar patch f is affine in UV. There cannot be
            // a Morse point there, nor on a straight planar trim.
            let plane = matches!(s, Surface::Plane(_));
            if !plane {
                let chart = Chart {
                    env: self,
                    trace: None,
                    i,
                    side: None,
                };
                let [us, vs] = [0, 1].map(|k| {
                    let span = [d.lo[k], d.hi[k]];
                    nodes(span, s.breaks(k, span), resolution)
                });
                let mut prev = Vec::new();
                for (j, &u) in us.iter().enumerate() {
                    let row: Vec<_> = vs.iter().map(|&v| Sample::new(s, [u, v], None)).collect();
                    if j > 0 {
                        for k in 1..vs.len() {
                            let [Some(a), Some(b), Some(c), Some(e)] =
                                [&prev[k - 1], &prev[k], &row[k - 1], &row[k]]
                            else {
                                continue;
                            };
                            scan([a, b, c, e], &times, |t| {
                                chart.start(
                                    &mut out,
                                    [(us[j - 1] + u) * 0.5, (vs[k - 1] + vs[k]) * 0.5, 0., t],
                                )
                            });
                        }
                    }
                    prev = row;
                }
            }
            for (l, wire) in face.loops.iter().enumerate() {
                for (j, side) in wire.iter().enumerate() {
                    let e = self.tool.edge(side.edge);
                    // Along a cylinder or extrusion ruling the normal
                    // is constant and rigid velocity is affine as well.
                    let ruling = matches!(s, Surface::Cylinder(..) | Surface::Extrusion(..))
                        && matches!(side.pcurve,Pcurve::Line{a,b} if a[0]==b[0]);
                    if ruling || (plane && side.pcurve.straight(e, s)) {
                        continue;
                    }
                    let chart = Chart {
                        env: self,
                        trace: None,
                        i,
                        side: Some((l, j)),
                    };
                    let knots = match &side.pcurve {
                        Pcurve::Inverse { .. } => match &e.curve {
                            EdgeCurve::Curve(Curve::Traced(_)) | EdgeCurve::Degenerate => {
                                out.unsupported_sides += 1;
                                continue;
                            }
                            EdgeCurve::Curve(c) => c.breaks(e.t),
                        },
                        Pcurve::Curve(c) => c.breaks(e.t),
                        Pcurve::Line { .. } => vec![],
                    };
                    let mut prev = None;
                    for r in nodes(e.t, knots, resolution) {
                        let (uv, dq) = chart.lift(r);
                        let cur = Sample::new(s, uv, Some(dq));
                        if let (Some((before, a)), Some(b)) = (&prev, &cur) {
                            scan([a, b], &times, |t| {
                                let mid = (before + r) * 0.5;
                                let ([u, v], _) = chart.lift(mid);
                                chart.start(&mut out, [u, v, mid, t]);
                            });
                        }
                        prev = cur.map(|q| (r, q));
                    }
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;
    use CriticalKind::*;

    fn cylinder() -> Brep {
        build::prism(&build::disc([0.; 3], [0., 0., 1.], 1.), -1., 1.).unwrap()
    }

    #[test]
    fn spinning_cylinder_saddles() {
        // Rotation about Y and translation along Y. On the wall
        // f = z cos u + (6t-3) sin u. The two saddles have opposite ft.
        let b = cylinder();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0.75, -0.25, -0.25, 0.75].map(|y| [0., y, 0.]),
            [0., 1., 0.],
        )
        .unwrap();
        let env = Envelope::new(&b, &path, [0., 1.], 16).unwrap();
        let out = env.critical_times(15, 31).unwrap();
        let faces: Vec<_> = out.events.iter().filter(|e| e.side.is_none()).collect();
        assert_eq!(faces.len(), 2, "{out:?}");
        for e in &faces {
            assert_eq!(e.kind, Saddle);
            assert!(e.within[3][0] <= 0.5 && 0.5 <= e.within[3][1]);
        }
        assert_ne!(faces[0].negative_theta, faces[1].negative_theta);
        let index = env.section_index(1).unwrap();
        let empty = index.isolate_critical_times(16, 0).unwrap();
        assert_eq!(empty.tested, 0);
        assert!(empty.events.is_empty());
        // Local isolation does not imply a root-free remainder.
        let partial = index.isolate_critical_times(16, 400).unwrap();
        assert!(partial.local > 0, "{partial:?}");
        assert!(partial.pending.iter().any(|r| r.side.is_none()));
        for event in partial.events.iter().filter(|e| e.side.is_none()) {
            assert!(faces.iter().any(|root| root.same_root(event)));
        }
        assert_eq!(empty.windows(0, None), vec![[0., 1.]]);
        let cover = index.isolate_critical_times(16, 12000).unwrap();
        let isolated: Vec<_> = cover.events.iter().filter(|e| e.side.is_none()).collect();
        assert_eq!(isolated.len(), 2, "pending {}", cover.pending.len());
        for root in faces {
            assert!(isolated
                .iter()
                .any(|e| e.same_root(root) && e.kind == Saddle));
        }
        assert!(!cover.pending.iter().any(|r| r.side.is_none()));
    }

    #[test]
    fn opposite_cap_orientations_at_grazing() {
        // On either plane f = ±(y + 2t cos t). At y = -1
        // the segment shrinks to a point. Both uses must be convex.
        let b = cylinder();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 0., 1. / 3., 1.].map(|z| [0., 0., z]),
            [1., 0., 0.],
        )
        .unwrap();
        let env = Envelope::new(&b, &path, [0., 1.], 16).unwrap();
        let out = env.critical_times(19, 31).unwrap();
        let caps: Vec<_> = out
            .events
            .iter()
            .filter(|e| matches!(b.faces()[e.face].surface, Surface::Plane(_)))
            .collect();
        assert_eq!(caps.len(), 2, "{out:?}");
        let cover = env
            .section_index(1)
            .unwrap()
            .isolate_critical_times(16, 8000)
            .unwrap();
        for e in &caps {
            assert!(cover
                .events
                .iter()
                .any(|q| q.same_root(e) && q.kind == Convex));
            assert!(!cover.pending.iter().any(|r| r.face == e.face));
        }
        for e in caps {
            let t = e.within[3][0];
            assert!((2. * t * t.cos() - 1.).abs() < 1e-8);
            assert_eq!((e.kind, e.negative_theta), (Convex, None));
        }
    }

    #[test]
    fn angular_rims_recover_cap_grazing() {
        // Same solid as above. Replace each planar cap by a bilinear
        // sheet and each analytic rim by the intersection of its supports.
        use crate::{geom::Traced, nurbs::Net};
        let solid = cylinder();
        let mut edit = solid.clone().edit();
        for id in solid.face_ids() {
            let face = solid.face(id);
            let Surface::Plane(f) = face.surface else {
                continue;
            };
            let knots = vec![-2., -2., 2., 2.];
            let poles = [-2., 2.]
                .map(|u| [-2., 2.].map(|v| f.at([u, v, 0.])).to_vec())
                .to_vec();
            let sheet =
                Surface::BSpline(f, Net::of(1, 1, knots.clone(), knots, poles, None).into());
            edit.set_face_surface(id, sheet.clone());
            let rim = face.loops[0][0].edge;
            let edge = solid.edge(rim);
            let mut wall = None;
            for u in solid.edge_uses(rim) {
                let owner = solid.face(u.face);
                let mut side = owner.loops[u.lp][u.at].clone();
                let [a, b] = edge
                    .t
                    .map(|t| side.pcurve.at(t, edge, &owner.surface, solid.vertices()));
                side.pcurve = Pcurve::Inverse { a, b };
                edit.replace_coedge(u.face, u.lp, u.at, side);
                if u.face != id {
                    wall = Some(owner.surface.clone())
                }
            }
            let points = (0..=32)
                .map(|i| {
                    edge.point(
                        edge.t[0] + (edge.t[1] - edge.t[0]) * (i as f64 / 32.),
                        solid.vertices(),
                    )
                })
                .collect();
            let curve = Traced::new(sheet, wall.unwrap(), points, true);
            edit.set_edge_curve(rim, EdgeCurve::Curve(Curve::Traced(curve.into())));
            edit.set_edge_span(rim, [0., 32.]);
        }
        let tool = edit.finish();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 0., 1. / 3., 1.].map(|z| [0., 0., z]),
            [1., 0., 0.],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let index = env.section_index(1).unwrap();
        let cover = index.isolate_critical_times(16, 12000).unwrap();
        assert_eq!(cover.traced, 4);
        let caps: Vec<_> = cover
            .events
            .iter()
            .filter(|e| {
                e.trace_angle.is_some()
                    && matches!(tool.faces()[e.face].surface, Surface::BSpline(..))
            })
            .collect();
        assert_eq!(caps.len(), 2, "{caps:?}");
        for e in caps {
            let t = iv(e.within[3]);
            assert!((t.times(2.) * t.sin_cos().1 - Iv::point(1.)).has_zero());
            assert_eq!(e.kind, Convex);
        }
        let stopped = index.isolate_critical_times(16, 0).unwrap();
        assert_eq!(
            stopped
                .pending
                .iter()
                .filter(|p| p.trace_angle.is_some() && p.time == [0., 1.])
                .count(),
            4
        );
    }

    #[test]
    fn spline_loop_birth_death_and_four_trim_tangencies() {
        // x=u-1/2, y=v-1/2. The top graph z=x³/3+xy² has
        // f=±(2t-1)-x²-y². Depress only the inner poles of the
        // second graph to close the solid with the same four edges.
        let poles = (0..4)
            .map(|i| {
                let x = i as f64 / 3. - 0.5;
                let cube = [-1., 1., -1., 1.][i] / 24.;
                (0..3)
                    .map(|j| [x, j as f64 / 2. - 0.5, cube + x * [0.25, -0.25, 0.25][j]])
                    .collect()
            })
            .collect();
        let mut net = crate::nurbs::Net::of(
            3,
            2,
            vec![0., 0., 0., 0., 1., 1., 1., 1.],
            vec![0., 0., 0., 1., 1., 1.],
            poles,
            None,
        );
        let top = build::sheet(net.clone()).unwrap();
        net.poles[1][1][2] -= 1.;
        net.poles[2][1][2] -= 1.;
        let mut bottom = top.faces()[0].clone();
        bottom.surface = Surface::BSpline(*bottom.surface.frame(), net.into());
        bottom.reversed = true;
        bottom.loops = bottom
            .loops
            .into_iter()
            .map(crate::topo::reverse_loop)
            .collect();
        let mut editor = top.edit();
        editor.face(bottom);
        let b = editor.finish();
        for (s, kind) in [(1., Minimum), (-1., Maximum)] {
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [
                    [0.; 3],
                    [1. / 3., 0., -s / 3.],
                    [2. / 3., 0., -s / 3.],
                    [1., 0., 0.],
                ],
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&b, &path, [0., 1.], 16).unwrap();
            let out = env.critical_times(11, 31).unwrap();
            let mut count = 0;
            for e in out.events.iter().filter(|e| e.face == 0) {
                let (expected, t) = if e.side.is_none() {
                    (kind, 0.5)
                } else {
                    (Concave, 0.5 + s / 8.)
                };
                assert_eq!(e.kind, expected);
                assert!(e.within[3][0] <= t && t <= e.within[3][1]);
                count += 1;
            }
            assert_eq!(count, 5, "{out:?}");
            let cover = env
                .section_index(1)
                .unwrap()
                .isolate_critical_times(16, 12000)
                .unwrap();
            let roots: Vec<_> = cover.events.iter().filter(|e| e.face == 0).collect();
            assert_eq!(
                roots.len(),
                5,
                "roots {roots:?}, pending {}",
                cover.pending.len()
            );
            for event in out.events.iter().filter(|e| e.face == 0) {
                assert!(roots
                    .iter()
                    .any(|q| q.same_root(event) && q.kind == event.kind));
            }
            assert!(!cover.pending.iter().any(|r| r.face == 0));
        }
    }

    #[test]
    fn signs_require_strict_pivots() {
        let z = Iv::point(0.);
        let p = Iv::point(1.);
        let mut j = SystemJet {
            value: [z; 4],
            jac: [[z; 4]; 4],
            area2: p,
            pivot: p,
            det: p,
            test: p,
        };
        j.jac[0][3] = p;
        j.jac[1][0] = -p;
        assert_eq!(j.classify(false, false), Some((Minimum, Some(true))));
        j.jac[0][3] = -p;
        assert_eq!(j.classify(false, false), Some((Maximum, Some(false))));
        assert_eq!(j.classify(true, false), Some((Concave, None)));
        j.test = Iv::new(-1., 1.);
        assert_eq!(j.classify(false, false), None);
        assert_eq!(j.classify(true, false), None);
        j.test = -p;
        j.det = -p;
        assert_eq!(j.classify(true, false), None);
        j.det = p;
        j.jac[0][3] = z;
        assert_eq!(j.classify(false, false), None);
    }
}
