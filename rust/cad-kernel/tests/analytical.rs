use cad_kernel::{compile_sections, exchange, volume, KernelError, RadialSection, RadialSolid, Surface};
use std::f64::consts::{FRAC_PI_2, PI};

struct Ellipsoid;

impl RadialSolid for Ellipsoid {
    fn section(&self, t: f64) -> Result<RadialSection<'_>, KernelError> {
        Ok(RadialSection {
            origin: [0., 0., 3. * t.sin()],
            axes: [[1., 0., 0.], [0., 1., 0.]],
            radius: Box::new(move |[x, y], _| Ok(t.cos() / (x * 0.5).hypot(y))),
        })
    }
}

const TIPS: [[f64; 3]; 2] = [[0., 0., -3.], [0., 0., 3.]];

#[test]
fn ellipsoid_from_radial_sections() {
    let shape = compile_sections(&Ellipsoid, &[-FRAC_PI_2, 0., FRAC_PI_2], TIPS, 0.002).unwrap();
    shape.check(1e-7).unwrap();
    assert_eq!(shape.shells().len(), 1);
    assert!((volume(&shape) - 8. * PI).abs() < 0.04);
    let text = exchange::write(&shape, "Ellipsoid", 1e-7, exchange::Fit::Exact).unwrap();
    let solids = exchange::read(&text).unwrap();
    assert_eq!(solids.len(), 1);
    let b = &solids[0].brep;
    b.check(1e-7).unwrap();
    assert!((volume(&shape) - volume(b)).abs() < 1e-7);
    for f in b.faces() {
        assert!(matches!(f.surface, Surface::BSpline(..)));
        for i in 0..17 {
            for j in 0..11 {
                let [x, y, z] = f.surface.point([(i as f64 + 0.3) / 17., (j as f64 + 0.7) / 11.]);
                assert!((x * 0.5).hypot(y).hypot(z / 3.).is_finite());
                assert!(((x * 0.5).hypot(y).hypot(z / 3.) - 1.).abs() < 0.002);
            }
        }
    }
}

#[test]
fn invalid_stations_and_unresolved_rays_are_refused() {
    for cuts in [&[][..], &[0.], &[1., 0.], &[0., 0.], &[0., f64::NAN]] {
        assert!(compile_sections(&Ellipsoid, cuts, TIPS, 0.01).is_err());
    }
    for tol in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(compile_sections(&Ellipsoid, &[-1., 1.], TIPS, tol).is_err());
    }
    struct Bad;
    impl RadialSolid for Bad {
        fn section(&self, t: f64) -> Result<RadialSection<'_>, KernelError> {
            let mut plane = Ellipsoid.section(t)?;
            plane.radius = Box::new(|_, _| Ok(f64::NAN));
            Ok(plane)
        }
    }
    assert!(compile_sections(&Bad, &[-1., 1.], TIPS, 0.01).is_err());
}

#[test]
fn refinement_only_requests_representable_interior_sections() {
    struct Scaled(f64, f64);
    impl RadialSolid for Scaled {
        fn section(&self, t: f64) -> Result<RadialSection<'_>, KernelError> {
            assert!(self.0 < t && t < self.1, "station {t} outside the open span");
            Ellipsoid.section(PI * ((t - self.0) / (self.1 - self.0) - 0.5))
        }
    }
    // The first span has no midpoint, the second has no quarter points.
    for hi in [1. + f64::EPSILON, 1. + 2. * f64::EPSILON] {
        let err = compile_sections(&Scaled(1., hi), &[1., hi], TIPS, 0.01).unwrap_err();
        assert_eq!(err.kind, cad_kernel::Kind::Unproved);
    }
    let (a, b) = (1e308, 1.5e308);
    let shape = compile_sections(&Scaled(a, b), &[a, b], TIPS, 0.01).unwrap();
    assert!((volume(&shape) - 8. * PI).abs() < 0.2);
}
