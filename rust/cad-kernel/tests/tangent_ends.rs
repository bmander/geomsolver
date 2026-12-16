//! A curve ending on a surface it touches there: read past its end's stretch within the tolerance,
//! its end the touch (#1154). The seam two pieces of a round mitred at a crease meet along ends
//! on the wall the round rolls on, tangent to it, and marched and fitted by a cubic its end was a
//! singular root no search could isolate.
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

/// A cubic from outside the wall down to touching it at the profile's point at `u`, tangent to
/// it there: `P + T L (s − 1) + N h (s − 1)² + z m (s − 1)` over `s` in [0, 1], `T` the profile's
/// way and `N` its outward normal at `P` — a parabola (bowing away from the wall faster than the
/// wall's own curvature, `h > κ L² / 2`) rising along the wall's way, written as a cubic.
fn touching(profile: &BSpline,u: f64) -> Curve {
    let p = profile.point(u);
    let way = unit(Curve::BSpline(Arc::new(profile.clone())).d1(u).1);
    let n = unit([way[1],-way[0],0.]);
    let n = if n[0]*p[0]+n[1]*p[1] < 0. { scale(n,-1.) } else { n };
    let (l,h,m) = (3.,1.,2.);
    let rate = add(scale(way,l),[0.,0.,m]);
    let b0 = add(add(p,scale(rate,-1.)),scale(n,h));
    let b1 = add(p,scale(rate,-0.5));
    let poles = vec![b0,scale(add(b0,scale(b1,2.)),1./3.),scale(add(scale(b1,2.),p),1./3.),p];
    Curve::BSpline(Arc::new(BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles).unwrap()))
}

#[test]
fn a_curve_ending_tangent_on_a_spline_wall_touches_it_at_its_end() {
    let (profile,wall) = wall();
    for u in [0.3,0.5,0.71] {
        let curve = touching(&profile,u);
        // apart from the kernel: its end on the wall, every other point a parabola's height off it
        assert!(wall.implicit(curve.point(1.)).abs() < 1e-12);
        let Meets::At(found) = curve_surface(&curve,[0.,1.],&wall,1e-7) else { panic!("at {u}: not met at points") };
        assert_eq!(found.len(),1,"at {u}: {found:?}");
        assert!((found[0].0-1.).abs() < 1e-9,"at {u}: met at {:?}",found[0]);
        // and read over its whole stretch, the end's touch the only root: none placed short of it
        let Meets::At(within) = curve_surface(&curve,[0.,0.99],&wall,1e-7) else { panic!("short of its end, not met at points") };
        assert!(within.is_empty(),"at {u}: {within:?}");
    }
}
