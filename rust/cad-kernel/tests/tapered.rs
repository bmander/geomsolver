//! **A thread on a cone** (`build::tapered`): a section of lines in a half-plane through an axis,
//! carried round it while it rises along it and slides out from it, each corner a conical helix
//! read exactly (`trochoid::Trochoid` lifted), each side a cone or a screw's sheet of its own rise.
use crate::swept_rings::polygon;
use cad_kernel::build::{kept,tapered};
use cad_kernel::geom::{Curve,Frame};
use cad_kernel::topo::{Brep,EdgeCurve};
use cad_kernel::trochoid::{Term,Trochoid};
use cad_kernel::util::space::{distance,norm};
use std::f64::consts::{FRAC_PI_2,PI};

/// brep-bench's spiroid worm (`swept/spiroid-face-gear-hobbed-by-its-worm`): its axis through
/// (0, 30, 6) along x, its pitch cone of radius 6 + x tan 5°, its thread a rack's trapezoid π wide
/// at the pitch cone, 2.5 either side of it, its flanks 20° from square to the axis, a lead of 2π —
/// the section at the turn `s0` carried to `s1`, its ends then cut off at x = 0 and 52 where `cut`.
pub(crate) fn spiroid_worm(s0: f64,s1: f64,cut: bool) -> Brep {
    let (t5,t20) = (5f64.to_radians().tan(),20f64.to_radians().tan());
    let corner = |r0: f64,x: f64| { let (x,r) = (x+s0,r0+(x+s0)*t5); [x,30.+r*s0.cos(),6.+r*s0.sin()] };
    let (xa,xb) = (FRAC_PI_2+2.5*t20,FRAC_PI_2-2.5*t20);
    let section = polygon(&[corner(3.5,-xa),corner(8.5,-xb),corner(8.5,xb),corner(3.5,xa)]);
    let thread = tapered(&section,[0.,30.,6.],[1.,0.,0.],s1-s0,s1-s0,5f64.to_radians()).unwrap();
    if !cut { return thread }
    let thread = kept(&thread,[0.;3],[1.,0.,0.],0.).unwrap();
    kept(&thread,[52.,0.,0.],[-1.,0.,0.],0.).unwrap()
}

/// **A lifted trochoid is a conical helix, read exactly**: `(ρ₀ + g t) e^{it}` raised `h₀ + k t`
/// along its frame's normal, its point and both derivatives the closed form's, its box holding
/// every point of a stretch, a point's foot its own parameter.
#[test]
fn a_lifted_trochoid_is_a_conical_helix_read_exactly() {
    let frame = Frame::new([1.,-2.,3.],[0.3,0.4,0.866],[1.,0.,0.]);
    let (r0,g,h0,k) = (4.,0.25,-1.5,0.7);
    let helix = Trochoid {frame,terms:vec![Term {a:[r0,0.],b:[g,0.],w:1.}],span:[-2.,9.],lift:[h0,k]};
    assert!(!helix.planar());
    let curve = Curve::Trochoid(std::sync::Arc::new(helix.clone()));
    for i in 0..=40 {
        let t = -2.+11.*i as f64/40.;
        let (s,c) = t.sin_cos();
        let r = r0+g*t;
        let exact = frame.at([r*c,r*s,h0+k*t]);
        let d1 = frame.dir([g*c-r*s,g*s+r*c,k]);
        let d2 = frame.dir([-2.*g*s-r*c,2.*g*c-r*s,0.]);
        let (p,dp,ddp) = curve.d2(t);
        assert!(distance(p,exact) <= 1e-13*(1.+norm(exact)),"its point at {t}");
        assert!(distance(dp,d1) <= 1e-13*(1.+norm(d1)) && distance(ddp,d2) <= 1e-13*(1.+norm(d2)),"its derivatives at {t}");
        assert!((curve.inverse(p)-t).abs() <= 1e-9,"its foot at {t}");
    }
    let (lo,hi) = helix.bounds([1.,3.5]);
    for i in 0..=100 {
        let p = helix.point(1.+2.5*i as f64/100.);
        assert!((0..3).all(|j| p[j] >= lo[j] && p[j] <= hi[j]),"{p:?} outside its box");
    }
}

/// **A thread on a cone is built exactly**: the spiroid's worm over 59 radians of turn, nineteen
/// half turns of its four sides and its two ends, a sound B-rep whose volume is its section's area
/// times the length its centroid runs square to it — `A ∫ (ρ_c + ψ tan 5°) dψ`, its centroid
/// carried out along the cone as it turns — within 1e-13; cut off at x = 0 and 52, the thread the
/// case defines, `∫∫ 2 (π/2 − (r − R) tan 20°) r dr dx`, within 1e-13. Every corner a conical
/// helix, every side a cone (the crest and the root) or a screw's sheet.
#[test]
fn a_thread_on_a_cone_is_built_exactly() {
    let (t5,t20) = (5f64.to_radians().tan(),20f64.to_radians().tan());
    let (s0,s1) = (-3.5,55.5);
    let thread = spiroid_worm(s0,s1,false);
    let tol = cad_kernel::geom::tolerance(thread.size());
    thread.check(tol).unwrap();
    assert_eq!(thread.faces().len(),19*4+2);
    let (xa,xb) = (FRAC_PI_2+2.5*t20,FRAC_PI_2-2.5*t20);
    let section = [(3.5-xa*t5,-xa),(8.5-xb*t5,-xb),(8.5+xb*t5,xb),(3.5+xa*t5,xa)];
    let (mut a,mut moment) = (0.,0.);
    for i in 0..4 {
        let (p,q) = (section[i],section[(i+1)%4]);
        let c = p.0*q.1-q.0*p.1;
        a += 0.5*c;
        moment += (p.0+q.0)*c/6.;
    }
    let centroid = moment/a;
    let exact = a*(centroid*(s1-s0)+t5*(s1*s1-s0*s0)/2.);
    let v = cad_kernel::props::volume(&thread);
    assert!((v/exact-1.).abs() <= 1e-13,"the thread's volume {v} against {exact}");
    for e in thread.edges() {
        let EdgeCurve::Curve(c) = &e.curve else { panic!("a degenerate edge") };
        assert!(matches!(c,Curve::Line {..} | Curve::Trochoid(_)),"an edge a {}",c.kind());
    }
    let kinds: Vec<&str> = thread.faces().iter().map(|f| f.surface.kind()).collect();
    assert_eq!(kinds.iter().filter(|&&k| k == "cone").count(),38,"{kinds:?}");
    assert_eq!(kinds.iter().filter(|&&k| k == "blend").count(),38,"{kinds:?}");
    let cut = spiroid_worm(s0,s1,true);
    cut.check(tol).unwrap();
    let pitch = 6.*52.+t5*52.*52./2.;
    let exact = 5.*PI*pitch-52.*2.*t20*2.*2.5f64.powi(3)/3.;
    let v = cad_kernel::props::volume(&cut);
    assert!((v/exact-1.).abs() <= 1e-13,"the cut thread's volume {v} against {exact}");
}

/// **A side parallel to the axis of a section that tapers is refused**: it would sweep the
/// cylinder over an Archimedean spiral, which no face of the builder's is; without a taper the same
/// section is a screw's.
#[test]
fn a_side_parallel_to_the_axis_of_a_tapering_section_is_refused() {
    let square = polygon(&[[0.,5.,0.],[1.,5.,0.],[1.,6.,0.],[0.,6.,0.]]);
    let refused = tapered(&square,[0.;3],[1.,0.,0.],3.*PI,6.,5f64.to_radians());
    assert!(refused.is_err(),"a side along the axis tapered");
    let screwed = tapered(&square,[0.;3],[1.,0.,0.],3.*PI,6.,0.).unwrap();
    screwed.check(cad_kernel::geom::tolerance(screwed.size())).unwrap();
    let v = cad_kernel::props::volume(&screwed);
    let exact = 3.*PI*5.5;
    assert!((v/exact-1.).abs() <= 1e-13,"the screwed square's volume {v} against {exact}");
}
