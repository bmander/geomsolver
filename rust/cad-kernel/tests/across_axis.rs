//! The nearest point of a cone's or a torus's face trimmed away from the nearest point of its
//! surface (#699).
use cad_kernel::build::{revolve,Profile,ProfileEdge};
use cad_kernel::geom::Frame;
use cad_kernel::query::Located;
use std::f64::consts::TAU;

/// **A cone's or a torus's face trimmed away from the nearest point of its surface is read at the
/// foot across the axis**: a lemon, half a spindle torus turned about its chord, whose surface comes
/// nearest a point beside it on the apple it is trimmed from.
#[test]
fn a_lemon_is_read_past_the_apple_it_is_trimmed_from() {
    // (a circle 5 in radius whose centre stands 3 past the axis: tips 4 off the middle, 2 its waist)
    let half = (4f64/3.).atan();
    let arc = ProfileEdge::Arc {frame:Frame::new([3.,0.,0.],[0.,-1.,0.],[-1.,0.,0.]),r:5.,span:Some([-half,half])};
    let section = Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![ProfileEdge::Line {a:[0.,0.,-4.],b:[0.,0.,4.]},arc]],names:Vec::new()};
    let b = revolve(&section,[0.;3],[0.,0.,1.],TAU).unwrap();
    let at = Located::new(&b,1e-7);
    let mut worst = 0f64;
    for i in 0..24 { for j in 0..24 {
        let (u,z,rho) = (0.1+TAU*i as f64/24.,-3.+6.*j as f64/23.,2.5+j as f64/3.);
        let p = [rho*u.cos(),rho*u.sin(),z];
        // the arc's nearest point to (ρ, z), or a tip past it
        let q = [rho+3.,z];
        let foot = [5.*q[0]/q[0].hypot(q[1])-3.,5.*q[1]/q[0].hypot(q[1])];
        let want = if foot[0] >= 0. { q[0].hypot(q[1])-5. } else { rho.hypot(z.abs()-4.) };
        worst = worst.max((at.nearest_feature(p,f64::INFINITY).unwrap().signed.abs()-want).abs());
    } }
    assert!(worst < 1e-9,"{worst}");
}

/// **A cone's face on one side of its apex is read there, a point beneath the apex nearer the other
/// sheet**: a frustum opening upward from 1 to 5 in radius over a height of 4, its apex 1 beneath
/// it, against the segments that turn.
#[test]
fn a_frustum_is_read_from_beneath_its_apex() {
    let line = |a,b| ProfileEdge::Line {a,b};
    let (a,b,c,d) = ([0.,0.,0.],[1.,0.,0.],[5.,0.,4.],[0.,0.,4.]);
    let section = Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![line(a,b),line(b,c),line(c,d),line(d,a)]],names:Vec::new()};
    let solid = revolve(&section,[0.;3],[0.,0.,1.],TAU).unwrap();
    let at = Located::new(&solid,1e-7);
    let to = |p: [f64;2],a: [f64;2],b: [f64;2]| {
        let (d,w) = ([b[0]-a[0],b[1]-a[1]],[p[0]-a[0],p[1]-a[1]]);
        let t = ((d[0]*w[0]+d[1]*w[1])/(d[0]*d[0]+d[1]*d[1])).clamp(0.,1.);
        (w[0]-t*d[0]).hypot(w[1]-t*d[1])
    };
    let mut worst = 0f64;
    for i in 0..12 { for j in 0..30 { for k in 0..12 {
        let (u,z,rho) = (0.1+TAU*i as f64/12.,-9.+0.6*j as f64,0.03+0.65*k as f64);
        let half = [[0.,0.],[1.,0.],[5.,4.],[0.,4.]];
        let want = (0..3).map(|e| to([rho,z],half[e],half[e+1])).fold(f64::INFINITY,f64::min);
        let p = [rho*u.cos(),rho*u.sin(),z];
        worst = worst.max((at.nearest_feature(p,f64::INFINITY).unwrap().signed.abs()-want).abs());
    } } }
    assert!(worst < 1e-9,"{worst}");
}
