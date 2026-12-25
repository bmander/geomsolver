//! The nearest point of a curve or a surface proved by its enclosure (`nearest`, #699), from a foot
//! that is not the nearest, against the closed form or a scan.
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::nearest::nearest;
use cad_kernel::util::space::distance;
use std::f64::consts::{PI,TAU};

/// **An ellipse's nearest point is found from the farthest**, and proved: at points about it, the
/// answer no farther than any of 20,000 along it, from a start on its far side.
#[test]
fn an_ellipses_nearest_point_is_found_from_its_farthest() {
    let c = Curve::Ellipse(Frame::about([1.,2.,3.],[0.3,-0.2,1.]),5.,1.);
    let cuts = [vec![0.,TAU]];
    for i in 0..40 {
        let a = 2.399963*i as f64;
        let p = std::array::from_fn(|k| [1.,2.,3.][k]+[4.*a.cos(),4.*a.sin(),3.*(0.7*a).sin()][k]);
        let scan = |far: bool| (0..20_000).map(|j| TAU*j as f64/20_000.).map(|t| (distance(c.point(t),p),t))
            .min_by(|x,y| if far { y.0.total_cmp(&x.0) } else { x.0.total_cmp(&y.0) }).unwrap();
        let (far,near) = (scan(true),scan(false));
        let f = nearest(&c,&cuts,p,([far.1],far.0),1e-10,&|[t]| distance(c.point(t),p),&|[t]| [t]);
        assert!(f.proved,"{i}");
        assert!(f.d <= near.0+1e-10,"{i}: {} against {}",f.d,near.0);
        assert!((distance(c.point(f.at[0]),p)-f.d).abs() < 1e-12);
    }
}

/// **A torus's nearest point is found from the far side of its tube**, its closed form's distance to
/// the slack, off its axis and its spine; **on the spine, where a whole circle is as near**, the
/// search stops, its foot as near and said not to be proved.
#[test]
fn a_toruss_nearest_point_is_its_closed_forms() {
    let f = Frame::about([0.;3],[0.,0.,1.]);
    let s = Surface::Torus(f,5.,2.);
    let cuts = [vec![-PI,PI],vec![-PI,PI]];
    let far = [0.5,0.];
    let ask = |p| nearest(&s,&cuts,p,(far,distance(s.point(far),p)),1e-9,&|uv| distance(s.point(uv),p),&|uv| uv);
    for i in 0..30 {
        let (a,b,r) = (2.399963*i as f64,0.7*i as f64,0.4+0.13*i as f64);
        let rho = 5.+r*b.cos();
        if rho < 0.3 || (r-2.).abs() < 1e-3 { continue }
        let f = ask([rho*a.cos(),rho*a.sin(),r*b.sin()]);
        assert!(f.proved,"{i}");
        assert!((f.d-(r-2.).abs()).abs() <= 1e-9,"{i}: {} against {}",f.d,(r-2.).abs());
    }
    let on = ask([5.,0.,0.]);
    assert!(!on.proved && (on.d-2.).abs() < 1e-6,"{on:?}");
}
