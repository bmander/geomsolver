//! **The convex hull of two circles, as a solid** (`build::hull_of_circles`, contract/topology.md):
//! the oloid its closed forms — its volume `(2/3)(2E(3/4) + K(3/4)) r³` and the area of a ball of
//! its radius — and two circles of other radii linked aslant the hull of their points in the
//! limit, closed, its volume above every hull of points on them by no more than those points'
//! chords allow; circles whose discs would be faces refused.
use cad_kernel::build::{hull,hull_of_circles};
use cad_kernel::geom::{tolerance,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,scale,unit};
use crate::brep::total_area;
use std::f64::consts::{PI,TAU};

/// `K(m)` and `E(m)`, the complete elliptic integrals in the parameter `m`, by the
/// arithmetic–geometric mean.
fn elliptic(m: f64) -> (f64,f64) {
    let (mut a,mut b,mut c) = (1f64,(1.-m).sqrt(),m.sqrt());
    let (mut sum,mut power) = (c*c/2.,0.5);
    while c.abs() > 1e-17 {
        (a,b,c) = ((a+b)/2.,(a*b).sqrt(),(a-b)/2.);
        power *= 2.;
        sum += power*c*c;
    }
    let k = PI/(2.*a);
    (k,k*(1.-sum))
}

/// What every hull of two circles holds: a valid closed solid, `V − E + F = 2`, each face a
/// B-spline ruled between the circles.
fn holds(b: &Brep) {
    b.check(tolerance(b.size())).unwrap();
    assert_eq!(b.vertices().len() as i64-b.edges().len() as i64+b.faces().len() as i64,2,"V − E + F");
    for f in b.faces() {
        let Surface::BSpline(_,net) = &f.surface else { panic!("a face on a {}",f.surface.kind()) };
        assert_eq!(net.dv,1,"a face linear along its rulings");
    }
}

fn close(what: &str,a: f64,b: f64,within: f64) {
    assert!((a-b).abs() <= within*b.abs(),"{what}: {a} against {b} ({:e})",(a-b)/b);
}

/// **The oloid is its closed forms**: two circles of radius 10 at right angles, each through the
/// other's centre — four faces between six corners, its folds the two arcs of 240°.
#[test]
fn the_oloid_is_its_closed_forms() {
    let r = 10.;
    let b = hull_of_circles(([0.;3],[0.,0.,1.],r),([r,0.,0.],[0.,1.,0.],r)).unwrap();
    holds(&b);
    let (v,a) = (volume(&b),total_area(&b));
    let (k,e) = elliptic(0.75);
    close("volume",v,2./3.*(2.*e+k)*r*r*r,1e-9);
    close("area",a,4.*PI*r*r,1e-9);
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(4,8,6),"faces, edges and corners");
    // the folds: four arcs of 120°, two on each circle
    let arcs: Vec<f64> = b.edges().iter().filter(|e| e.curve.kind() == "circle").map(|e| e.t[1]-e.t[0]).collect();
    assert_eq!(arcs.len(),4);
    for t in arcs { close("an arc's turn",t,TAU/3.,1e-9); }
}

/// The points of a circle about `o` square to `n` of radius `r`, `k` of them evenly round it.
fn points(o: V,n: V,r: f64,k: usize) -> Vec<V> {
    let n = unit(n);
    let x = unit(cross(n,if n[0].abs() < 0.9 { [1.,0.,0.] } else { [0.,1.,0.] }));
    let y = cross(n,x);
    (0..k).map(|i| { let t = TAU*i as f64/k as f64; add(o,add(scale(x,r*t.cos()),scale(y,r*t.sin()))) }).collect()
}

/// **Two circles of other radii, linked aslant, are the hull of their points in the limit**:
/// above every hull of points on them in volume, by no more than its area times the chords' sag
/// (the hull of the points' area under its own, and nearly it).
#[test]
fn two_circles_linked_aslant_are_the_hull_of_their_points_in_the_limit() {
    let (a,b) = (([0.;3],[0.,0.1,1.],8.),([6.,1.,0.5],[0.2,1.,0.3],5.));
    let solid = hull_of_circles(a,b).unwrap();
    holds(&solid);
    let v = volume(&solid);
    for k in [100,300] {
        let mut cloud = points(a.0,a.1,a.2,k);
        cloud.extend(points(b.0,b.1,b.2,k));
        let polyhedron = hull(&cloud).unwrap();
        let (vk,sk) = (volume(&polyhedron),total_area(&polyhedron));
        let sag = a.2.max(b.2)*(1.-(PI/k as f64).cos());
        assert!(vk <= v && v-vk <= sk*(1.+4.*sag)*sag,"{k} points a circle: volume {vk} against {v}, sag {sag:e}");
    }
}

/// **Circles whose hull has a disc for a face are refused**: one wholly to one side of the
/// other's plane, and two in parallel planes.
#[test]
fn circles_one_beside_the_others_plane_are_refused() {
    for (a,b) in [
        (([0.;3],[0.,0.,1.],5.),([0.,0.,3.],[1.,0.,0.],2.)),
        (([0.;3],[0.,0.,1.],5.),([1.,0.,4.],[0.,0.,1.],5.)),
    ] {
        let e = hull_of_circles(a,b).unwrap_err();
        assert!(e.to_string().contains("does not cross the other's plane"),"{e}");
    }
}
