//! **A loft face whose rails are splines is written on the rails' own poles** (`step::blend_net`):
//! its net along `u` the rails' knots and poles exactly, along `v` a line's carry exactly and a
//! screw's interpolated by itself on uniform knots of degree nine, the least within `step::EXACT`,
//! the bar the file's curves are held to. Each net is held to the face's own surface (`Blend::d1`)
//! on a grid far finer than its knots, within the miss it reports; a screwed one stands either
//! side of the face, not off it to one side.
use cad_kernel::geom::{Blend,Carry,Curve};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::step::{blend_net,EXACT,FIT};
use cad_kernel::util::space::{cross,distance,dot,norm,scale,sub};
use std::sync::Arc;

/// brep-bench's spline bar's section (`swept/spline-bar-screwed-through-rod`): the closed uniform
/// cubic B-spline on seven poles in `y = 0`, its first three repeated after the last, over `[3, 10]`.
fn bar_section() -> BSpline {
    const CONTROL: [[f64;2];7] = [[3.5,0.],[4.5,-1.5],[8.,-1.5],[12.,-1.],[12.,1.],[8.,1.5],[4.5,1.5]];
    let poles: Vec<_> = (0..10).map(|k| { let [x,z] = CONTROL[k%7]; [x,0.,z] }).collect();
    BSpline::new(3,(0..14).map(|k| k as f64).collect(),poles).unwrap()
}

/// How far `net` stands off `b` at most over a grid of `nu` × `nv` points, and its mean distance
/// along the face's normal, weighed by area.
fn misses(net: &Net,b: &Blend,nu: usize,nv: usize) -> (f64,f64) {
    let (mut most,mut along,mut area) = (0f64,0.,0.);
    for i in 0..nu { for j in 0..nv {
        let (u,v) = ((i as f64+0.5)/nu as f64,(j as f64+0.5)/nv as f64);
        let (p,su,sv) = b.d1([u,v]);
        let n = cross(su,sv);
        let d = sub(net.point(u,v),p);
        most = most.max(norm(d));
        along += dot(d,n);
        area += norm(n);
    } }
    (most,along/area)
}

/// The bar's section screwed four turns about `z`, rising 24 (`swept/spline-bar-screwed-through-rod`'s
/// contact face, its rail the section itself for the test's sake): written on the section's ten
/// poles along `u` and some fifty rows of degree nine along `v`, where resampled it was a net of
/// 257 × 513 within `FIT`; within `EXACT` of the face, its mean off it a hundredth of that — the
/// interpolant's bow to one side between its sites scaled out.
#[test]
fn a_spline_screwed_is_written_on_its_own_poles() {
    let section = Curve::BSpline(Arc::new(bar_section()));
    let screw = Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:8.*std::f64::consts::PI,advance:24.};
    let b = Blend {a:section.clone(),ta:[3.,10.],b:section,tb:[3.,10.],carry:screw,closed:true};
    let (net,miss) = blend_net(&b).unwrap();
    assert!(miss <= EXACT,"the screwed section reports {miss:e} off");
    assert_eq!((net.du,net.dv),(3,9),"cubic along the section, of degree nine along the screw");
    let rail = bar_section().segment([3.,10.]);
    assert_eq!(net.poles.len(),rail.poles.len(),"the section's own poles along u");
    assert_eq!(net.uknots,rail.knots.iter().map(|k| (k-3.)/7.).collect::<Vec<_>>(),"the section's own knots along u");
    let rows = net.poles[0].len();
    assert!(rows <= 64,"{rows} rows along the screw");
    let (most,mean) = misses(&net,&b,40,40*rows);
    assert!(most <= miss*1.001,"the net stands {most:e} off, past the {miss:e} it reports");
    assert!(mean.abs() <= EXACT/100.,"the net stands {mean:e} off on the mean, to one side");
}

/// Two rails of two degrees on two knot vectors — a cubic over part of its domain, reversed, and a
/// quadratic — screwed two and a half turns about an axis aslant through a point off the origin:
/// made one degree and one knot vector (each elevated and each knot of either put into the other),
/// so the face is the net's along `u` exactly, and its miss, with the rails' blend along `v`
/// screwed (`v cos θv`, `v sin θv`), within `EXACT`.
#[test]
fn two_splines_screwed_are_written_on_their_merged_knots() {
    let cubic = BSpline::new(3,vec![0.,0.,0.,0.,0.3,0.55,1.,1.,1.,1.],
        vec![[2.,0.,0.],[3.,1.,0.5],[4.,0.5,1.],[5.,-0.5,1.],[5.5,0.,2.],[6.,1.,2.5]]).unwrap();
    let quadratic = BSpline::new(2,vec![0.,0.,0.,0.25,0.5,0.8,1.,1.,1.],
        vec![[2.,0.3,-1.],[3.,1.,-0.5],[4.2,0.5,0.],[5.,-0.2,0.5],[5.5,0.4,1.],[6.5,1.,1.5]]).unwrap();
    let axis = { let a = [0.1,0.2,1.]; scale(a,1./norm(a)) };
    let screw = Carry::Screw {center:[0.5,-0.3,0.2],axis,angle:5.*std::f64::consts::PI,advance:7.};
    let b = Blend {a:Curve::BSpline(Arc::new(cubic)),ta:[0.9,0.1],b:Curve::BSpline(Arc::new(quadratic)),tb:[0.,1.],
        carry:screw,closed:false};
    let (net,miss) = blend_net(&b).unwrap();
    assert!(miss <= EXACT,"the screwed rails report {miss:e} off");
    assert_eq!((net.du,net.dv),(3,9));
    // each rail's inner knots at its own fraction of its stretch: the cubic's read from 0.9 down
    for k in [0.3,0.55].map(|k| (k-0.9)/(0.1-0.9)).into_iter().chain([0.25,0.5,0.8]) {
        assert!(net.uknots.iter().any(|&x| (x-k).abs() < 1e-12),"no knot at {k} along u: {:?}",net.uknots);
    }
    let rows = net.poles[0].len();
    let (most,mean) = misses(&net,&b,400,40*rows);
    assert!(most <= miss*1.001,"the net stands {most:e} off, past the {miss:e} it reports");
    assert!(mean.abs() <= EXACT/100.,"the net stands {mean:e} off on the mean, to one side");
}

/// A spline and a line carried along a line, a ruled face slid: linear along `v`, so its net is two
/// rows on the rails' poles, exact.
#[test]
fn a_spline_slid_is_written_exactly() {
    let line = Curve::Line {p:[0.,-1.,0.],d:[0.,0.,1.]};
    let b = Blend {a:Curve::BSpline(Arc::new(bar_section())),ta:[4.,9.5],b:line,tb:[2.,-1.],
        carry:Carry::Line {delta:[0.,3.,0.5]},closed:false};
    let (net,miss) = blend_net(&b).unwrap();
    assert_eq!(miss,0.,"a slid face's net is exact");
    assert_eq!((net.du,net.dv,net.poles[0].len()),(3,1,2),"two rows of the cubic's poles");
    let (most,_) = misses(&net,&b,400,40);
    let size = net.poles.iter().flatten().map(|&p| distance(p,net.poles[0][0])).fold(0.,f64::max);
    assert!(most <= 1e-14*size,"the net stands {most:e} off");
}
