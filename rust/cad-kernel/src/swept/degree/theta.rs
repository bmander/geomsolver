//! Local self-intersection on a regular face (Adsul, Machchhar &
//! Sohoni, arXiv:1305.7351, Thm. 39 and Prop. 42). See ContactTheta.lean.
//! The invariant proposes a time, never a visibility verdict.

use super::*;
use crate::query::{Located, Place};

/// At contact w = α a + β b. We differentiate the unnormalized
/// normal speed, so the result is θ times the positive area density.
/// Use this same expression for signed crossings, including inward ones.
pub(super) fn scaled_theta(a: V, b: V, n: V, w: V, grad: V, out: f64) -> f64 {
    let jac = dot(n, n);
    let alpha = dot(cross(w, b), n) / jac;
    let beta = dot(cross(a, w), n) / jac;
    out * (alpha * grad[0] + beta * grad[1] - grad[2])
}

impl Envelope<'_> {
    // In model units per squared unit of trajectory time. A coedge
    // gives only a one-sided jet. Its extension may leave the tool.
    pub(super) fn contact_theta(&self, h: Hit) -> Option<f64> {
        let Generator::Face(i) = h.generator else {
            return None;
        };
        let out = if self.tool.faces().get(i)?.reversed {
            -1.
        } else {
            1.
        };
        let m = self.pose(h.args[2])?;
        let (_, a, b, w, grad) = self.contact(i, h.args, m)?;
        let n = cross(a, b);
        let q = scaled_theta(a, b, n, w, grad, out) / norm(n);
        q.is_finite().then_some(q)
    }

    // Try only on the common-time contacts. A transverse crossing
    // already uses oriented lifts on both branches. No cost there.
    pub(super) fn locally_buried(&self, seam: &Seam) -> bool {
        if !matches!(
            seam.kind,
            SeamKind::Cap | SeamKind::Smooth | SeamKind::Tangent
        ) {
            return false;
        }
        // A smooth join can be G1 without matching curvature. A fold
        // on just one face can mark a transition to a returning trim.
        // Keep that continuation seed for the global branch ordering.
        let mut trial = None;
        for &h in &seam.sides {
            if matches!(h.generator, Generator::Face(_)) {
                let Some(q) = self.contact_theta(h) else {
                    return false;
                };
                if q >= 0. {
                    return false;
                }
                trial.get_or_insert((h.args[2], q));
            }
        }
        let Some((t, q)) = trial else { return false };
        let eps = self.source_threshold();
        let radius = seam
            .sides
            .iter()
            .map(|s| norm(sub(s.point, seam.point)))
            .fold(0., f64::max);
        // λ(t+h) ≈ θ h² / 2. Aim eight tolerances inside and cap
        // the trial for nearly flat contacts. A clipped or inaccurate
        // predictor is harmless: require a finite interior pose on the
        // original trimmed B-rep, with the same two checks as Depth::cover.
        let h = (-16. * eps / q)
            .sqrt()
            .min(0.001 * (self.span[1] - self.span[0]));
        let source = self
            .theta_source
            .get_or_init(|| Located::new(self.tool, eps * 0.001));
        [t + h, t - h].into_iter().any(|at| {
            if at == t || !(self.span[0]..=self.span[1]).contains(&at) {
                return false;
            }
            let Some(m) = self.pose(at) else { return false };
            let y = m.inverse().point(seam.point);
            source
                .signed_near(y, 32. * eps)
                .is_some_and(|d| d.is_finite() && d < -(eps + radius))
                && source.solid_place(y) == Place::In
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, trajectory::Path};
    use std::sync::Arc;

    // The unit sphere of §5.3, carried on a circle of radius 1/2.
    // Assert domain checks so a cap can use only the admissible side.
    #[derive(Debug)]
    struct Orbit(f64);

    impl Path for Orbit {
        fn at(&self, t: f64) -> Result<Motion, KernelError> {
            assert!((0.0..=1.0).contains(&t));
            let (s, c) = (2. * self.0 * t).sin_cos();
            Ok(Motion::translation([c / 2., s / 2., 0.], scale([-s, c, 0.], self.0)).unwrap())
        }

        fn body_velocity_rate(&self, t: f64, _: V) -> Option<V> {
            let (s, c) = (2. * self.0 * t).sin_cos();
            Some(scale([c, s, 0.], -2. * self.0 * self.0))
        }
    }

    fn orbit_contact(env: &Envelope, t: f64, c: f64) -> Hit {
        let m = env.path.at(t).unwrap();
        let [x, y, _] = m.point([0.; 3]);
        let p = [-2. * c * x, -2. * c * y, (1. - c * c).sqrt()];
        let [u, v] = env.tool.faces()[0].surface.inverse(p);
        Hit {
            generator: Generator::Face(0),
            args: [u, v, t],
            point: m.point(p),
            normal: p,
            distance: 0.,
        }
    }

    fn cap(h: Hit) -> Seam {
        let end = if h.args[2] == 0. {
            Generator::Start(0)
        } else {
            Generator::End(0)
        };
        Seam {
            kind: SeamKind::Cap,
            sides: [
                Hit {
                    generator: end,
                    ..h
                },
                h,
            ],
            point: h.point,
            tangent: unit(cross(h.normal, [0., 0., 1.])),
        }
    }

    #[test]
    fn orbit_sign_matches_inverse_distance_and_time_scaling() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        for speed in [1., -2.] {
            let path = Trajectory::General(Arc::new(Orbit(speed)));
            let env = Envelope::new(&b, &path, [0., 1.], 16).unwrap();
            for t in [0., 0.4, 1.] {
                for c in [-1., 0.25, 0.5, 0.75, 1.] {
                    let h = orbit_contact(&env, t, c);
                    let theta = env.contact_theta(h).unwrap();
                    assert!((theta - speed * speed * (1. - 2. * c)).abs() < 1e-11);
                    let dt = if t == 1. { -0.03 } else { 0.03 };
                    let y = path.at(t + dt).unwrap().inverse().point(h.point);
                    assert!(
                        (dot(y, y) - 1. - (1. - 2. * c) * (speed * dt).sin().powi(2)).abs() < 1e-13
                    );
                    if t != 0.4 {
                        assert_eq!(env.locally_buried(&cap(h)), c > 0.5);
                    }
                }
            }
        }
    }

    #[test]
    fn a_mixed_fold_keeps_the_smooth_continuation_seed() {
        use crate::{
            build::{Profile, ProfileEdge::*},
            geom::Frame,
        };
        use std::f64::consts::{FRAC_PI_2, TAU};

        // A hemispherical nose on a cylinder. At the join the orbit
        // moves along the cylinder axis. Its acceleration gives -2
        // on the barrel and the nose adds 1/r. Both normals are -X.
        for r in [0.25, 1.] {
            let y = [0., 1., 0.];
            let n = [0., 0., -1.];
            let profile = Profile {
                origin: [0.; 3],
                normal: n,
                names: vec![],
                loops: vec![vec![
                    Arc {
                        frame: Frame::new([0.; 3], n, y),
                        r,
                        span: Some([0., FRAC_PI_2]),
                    },
                    Line {
                        a: [r, 0., 0.],
                        b: [r, -1., 0.],
                    },
                    Line {
                        a: [r, -1., 0.],
                        b: [0., -1., 0.],
                    },
                    Line {
                        a: [0., -1., 0.],
                        b: [0., r, 0.],
                    },
                ]],
            };
            let b = build::revolve(&profile, [0.; 3], y, TAU).unwrap();
            let path = Trajectory::General(std::sync::Arc::new(Orbit(1.)));
            let env = Envelope::new(&b, &path, [0., 1.], 16).unwrap();
            let point = [0.5 - r, 0., 0.];
            let barrel = b
                .faces()
                .iter()
                .position(|f| matches!(f.surface, Surface::Cylinder(..)))
                .unwrap();
            let nose = b
                .faces()
                .iter()
                .position(|f| matches!(f.surface, Surface::Sphere(..)))
                .unwrap();
            let sides = [barrel, nose].map(|i| {
                let [u, v] = b.faces()[i].surface.inverse([-r, 0., 0.]);
                Hit {
                    generator: Generator::Face(i),
                    args: [u, v, 0.],
                    point,
                    normal: [-1., 0., 0.],
                    distance: 0.,
                }
            });
            let rates = sides.map(|h| env.contact_theta(h).unwrap());
            assert!(
                (rates[0] + 2.).abs() < 1e-10 && (rates[1] + 2. - 1. / r).abs() < 1e-10,
                "{rates:?}"
            );
            let mut seam = Seam {
                kind: SeamKind::Smooth,
                sides,
                point,
                tangent: n,
            };
            for _ in 0..2 {
                assert_eq!(env.locally_buried(&seam), r > 0.5);
                seam.sides.swap(0, 1);
            }
        }
    }

    #[test]
    fn negative_jet_alone_cannot_remove_a_contact() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = Trajectory::General(Arc::new(Orbit(1.)));
        let env = Envelope::new(&b, &path, [0., 1.], 16)
            .unwrap()
            .with_source_uncertainty(5e-7)
            .unwrap();
        // The small allowed probe cannot resolve this near-fold penetration.
        let h = orbit_contact(&env, 0., 0.5001);
        assert!(env.contact_theta(h).unwrap() < 0.);
        assert!(!env.locally_buried(&cap(h)));
        let mut displaced = cap(orbit_contact(&env, 0., 1.));
        displaced.point[2] += 0.01;
        assert!(!env.locally_buried(&displaced));
    }
}
