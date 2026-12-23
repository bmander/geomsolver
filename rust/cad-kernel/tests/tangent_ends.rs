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

/// **A line leaning off a circle's plane by a rounding is in the plane** (`query::curve_curve`): over
/// the circle's own reach it stands within the tolerance of the plane, so it crosses the circle
/// where a line in the plane does. Read by where it pierces the plane — anywhere along it, the lean
/// being nothing — a chord's two crossings were none, and a tangent's touch stood wherever the
/// piercing fell on the circle to the tolerance (7e-5 along Benchy's well's ball from the vertex it
/// leaves tangent, two cut planes 2e-11 apart, and the sliver between was no cell's).
#[test]
fn a_line_leaning_a_rounding_off_a_circles_plane_crosses_it_as_one_in_the_plane() {
    use cad_kernel::query::crossings_in;
    let plane = Surface::Plane(Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]));
    let circle = Curve::Circle(Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]),1.);
    let round = [0.,2.*std::f64::consts::PI];
    let tol = 7e-8;
    for lean in [0.,2e-11,-2e-11,3e-9] {
        // (each line pierces the plane at x = 7e-5, on the tangent, and on the chord at y = 0.6)
        for (y,want) in [(-1.,vec![0.]),(0.6,vec![-0.8,0.8])] {
            let line = Curve::Line {p:[0.,y,-7e-5*lean],d:unit([1.,0.,lean])};
            for (a,ta,b,tb) in [(&circle,round,&line,[-2.,2.]),(&line,[-2.,2.],&circle,round)] {
                let mut found: Vec<V> = crossings_in(&plane,a,ta,b,tb,tol).expect("read").expect("a line and a circle").iter().map(|x| x.1).collect();
                found.sort_by(|p,q| p[0].total_cmp(&q[0]));
                assert_eq!(found.len(),want.len(),"leaning {lean:e} at {y}: {found:?}");
                for (p,x) in found.iter().zip(&want) { assert!((p[0]-x).abs() <= tol && (p[1]-y).abs() <= tol,"leaning {lean:e} at {y}: {found:?}"); }
            }
        }
    }
    // and a circle leaning so, crossing it and touching it
    for lean in [0.,2e-11,-2e-11,3e-9] {
        for (x,r,want) in [(1.,1.,vec![[0.5,-0.75f64.sqrt()],[0.5,0.75f64.sqrt()]]),(1.5,0.5,vec![[1.,0.]])] {
            let other = Curve::Circle(Frame::new([x,0.,7e-5*lean],unit([lean,0.,1.]),[1.,0.,0.]),r);
            for (a,b) in [(&circle,&other),(&other,&circle)] {
                let mut found: Vec<V> = crossings_in(&plane,a,round,b,round,tol).expect("read").expect("two circles").iter().map(|x| x.1).collect();
                found.sort_by(|p,q| p[1].total_cmp(&q[1]));
                assert_eq!(found.len(),want.len(),"a circle leaning {lean:e}: {found:?}");
                for (p,w) in found.iter().zip(&want) { assert!((p[0]-w[0]).hypot(p[1]-w[1]) <= tol,"a circle leaning {lean:e}: {found:?}"); }
            }
        }
    }
}
