//! A curve running within the tolerance of a surface over a stretch, and leaving it at a tangent
//! either side: the stretch one meeting, the rest read by the search (#1161). Two solids drawn
//! apart from the same lines — a model and the reference it is checked against — lie within a few
//! billionths of one another along whole edges, and where such an edge leaves the other's face its
//! search, every box beside the stretch neither parted nor excluded, ran out of boxes.
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::nurbs::{interpolate,BSpline};
use cad_kernel::query::{curve_surface,Meets};
use std::sync::Arc;

type V = [f64;3];

fn add(a: V,b: V) -> V { [a[0]+b[0],a[1]+b[1],a[2]+b[2]] }
fn scale(a: V,k: f64) -> V { [a[0]*k,a[1]*k,a[2]*k] }
fn norm(a: V) -> f64 { (a[0]*a[0]+a[1]*a[1]+a[2]*a[2]).sqrt() }
fn unit(a: V) -> V { scale(a,1./norm(a)) }

/// A wall: a quarter of the circle of radius 10 about the z axis, interpolated by a cubic through
/// thirteen of its points, swept along z.
fn wall() -> (BSpline,Surface) {
    let pts: Vec<V> = (0..=12).map(|i| { let a = std::f64::consts::FRAC_PI_2*i as f64/12.; [10.*a.cos(),10.*a.sin(),0.] }).collect();
    let t: Vec<f64> = (0..=12).map(|i| i as f64/12.).collect();
    let profile = interpolate(&pts,&t,3).unwrap();
    let frame = Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]);
    (profile.clone(),Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(profile)))))
}

/// A cubic through points of the wall over the middle of its way, climbing it, and lifted off it
/// along its outward normal by `before` and `after` times the cube of the way past the middle at
/// either end: within a fit's hair of the wall over the middle, it leaves the wall at a tangent at
/// either end of the middle.
fn hugging(profile: &BSpline,before: f64,after: f64) -> Curve {
    let p = Curve::BSpline(Arc::new(profile.clone()));
    let n = 60;
    let at = |s: f64| {
        let u = 0.15+0.7*s;
        let (q,d) = p.d1(u);
        let out = unit([d[1],-d[0],0.]);
        let out = if out[0]*q[0]+out[1]*q[1] < 0. { scale(out,-1.) } else { out };
        let h = if s < 0.3 { before*((0.3-s)/0.3).powi(3) } else if s > 0.7 { after*((s-0.7)/0.3).powi(3) } else { 0. };
        add(add(q,[0.,0.,4.*s]),scale(out,h))
    };
    let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
    let pts: Vec<V> = t.iter().map(|&s| at(s)).collect();
    Curve::BSpline(Arc::new(interpolate(&pts,&t,3).unwrap()))
}

/// Over the middle of its way within a fit's hair of the wall, and off it by the cube of the way
/// past the middle either side: one meeting inside the middle, a crossing where its ends stand on
/// opposite sides of the wall and a touch where they stand on one, at the tolerance of a Boolean's
/// floor and at a hundredth of it. Each stretch searched alone ran out of boxes.
#[test]
fn a_curve_hugging_a_wall_and_leaving_it_at_a_tangent_is_met_once() {
    let (profile,wall) = wall();
    for (before,after) in [(1.,-1.),(1.,1.),(-0.5,2.),(-1.,-1.)] {
        let curve = hugging(&profile,before,after);
        // apart from the kernel: within a fit's ripple of the wall at every step over its middle
        assert!((30..=70).all(|i| wall.implicit(curve.point(i as f64/100.)).abs() < 5e-8));
        for tol in [1e-5,1e-7] {
            let found = curve_surface(&curve,[0.,1.],&wall,tol);
            let Meets::At(found) = found else { panic!("{before} {after} at {tol}: {found:?}") };
            assert_eq!(found.len(),1,"{before} {after} at {tol}: {found:?}");
            let (t,touch) = found[0];
            assert_eq!(touch,before*after > 0.,"{before} {after} at {tol}: {found:?}");
            assert!((0.29..=0.71).contains(&t),"{before} {after} at {tol}: met at {t}");
        }
    }
}

/// A torus of 30 and 6 about the z axis, and a cubic along a circle of its tube, a third of the way
/// round it as it climbs round the axis, lifted off the torus by `off(s)` at `s` of its way.
fn along_torus(off: impl Fn(f64) -> f64) -> (Curve,Surface) {
    let torus = Surface::Torus(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),30.,6.);
    let n = 120;
    let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
    let pts: Vec<V> = t.iter().map(|&s| {
        let (v,u) = (0.3+2.*s,0.2*s);
        let (tube,big) = (6.+off(s),30.);
        let out = big+tube*v.cos();
        [out*u.cos(),out*u.sin(),tube*v.sin()]
    }).collect();
    (Curve::BSpline(Arc::new(interpolate(&pts,&t,3).unwrap())),torus)
}

/// A bump of height one about `at`, a twentieth of the way wide.
fn bump(s: f64,at: f64) -> f64 { (-((s-at)/0.05).powi(2)).exp() }

/// **A curve that strays past the tolerance and never clears it lies along the surface** (#1872):
/// the seam two rounds are cut at lies on both to their fits, and stood 1.05 tolerances off one over
/// a hundredth of its way, too far for the samples' reading and never far enough for the search to
/// part it from the surface: refused, "its search read more boxes than any search may". One that
/// leaves the reach an edge lies on a surface at (eight tolerances) does not lie along it: it is met
/// where it is met, at its ends and, passing from one side to the other, between.
#[test]
fn a_curve_straying_a_hair_past_the_tolerance_lies_along_the_surface() {
    for tol in [1e-5,1e-6] {
        for (both,stray) in [(false,1.05),(false,1.3),(false,2.5),(true,1.05),(true,2.5),(false,9.),(false,100.),(true,9.),(true,100.)] {
            let other = if both { 1. } else { 0. };
            let (curve,torus) = along_torus(|s| stray*tol*(bump(s,0.3)-other*bump(s,0.7)));
            // apart from the kernel: how far it stands off the torus, in tolerances
            let off = |t: f64| { let p = curve.point(t); ((p[0].hypot(p[1])-30.).hypot(p[2])-6.)/tol };
            let far = (0..=1000).map(|i| off(i as f64/1000.).abs()).fold(0.,f64::max);
            assert!((far-stray).abs() < 0.05*stray,"{far} for {stray}");
            let found = curve_surface(&curve,[0.,1.],&torus,tol);
            if stray < 8. { assert!(matches!(found,Meets::Along),"{both} {stray} at {tol}: {found:?}"); continue }
            let Meets::At(found) = found else { panic!("{both} {stray} at {tol}: {found:?}") };
            assert_eq!(found.len(),if both { 3 } else { 2 },"{both} {stray} at {tol}: {found:?}");
            for (t,_) in found { assert!(off(t).abs() <= 1.01,"{both} {stray} at {tol}: met at {t}, {} off",off(t)); }
        }
    }
}
