//! **A pipe about a plane curve** (`Surface::Tube`, #1076): `C(u) + r (cos v n(u) + sin v z)`, the
//! surface a ball of radius `r` sweeps with its centre on a plane curve, `n` the curve's normal in
//! its plane. About a circle it is the torus over the same parameters; about an ellipse it is what
//! a drafted boss's rounded foot rolls round its rounded upright on (`rounds_together`). Each test
//! states the property: every point `r` off the curve square to it, the partials the point's
//! rates, the foot the parameters, the signed distance a distance, the offset a tube grown.
use gcs_core::brep::geom::{Curve,Frame,Rigid,Surface};
use gcs_core::space::{add,cross,distance,dot,norm,scale,sub};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

type V = [f64;3];

fn unit(v: V) -> V { gcs_core::space::normalised(v).unwrap() }

/// A frame off every axis, its plane leaning.
fn leaning() -> Frame {
    let z = unit([0.3,-0.4,0.86]);
    Frame::new([2.,-1.,3.5],z,unit(cross(z,[0.,1.,0.])))
}

/// The parameters over a grid: every `u` round the curve, every `v` round the tube.
fn grid() -> impl Iterator<Item=[f64;2]> {
    (0..24).flat_map(|i| (0..12).map(move |j| [TAU*(i as f64+0.3)/24.,TAU*(j as f64+0.1)/12.]))
}

/// **About a circle the tube is the torus**: `Surface::tube` makes it one, and the tube itself, over
/// the same parameters, has the torus's points, partials, feet and signed distance to rounding.
#[test]
fn a_tube_about_a_circle_is_its_torus() {
    let f = leaning();
    let (big,r) = (4.,1.5);
    assert_eq!(Surface::tube(f,Curve::Circle(f,big),r),Surface::Torus(f,big,r));
    let tube = Surface::Tube(f,Arc::new(Curve::Circle(f,big)),r);
    let torus = Surface::Torus(f,big,r);
    for uv in grid() {
        let ((p,pu,pv),(q,qu,qv)) = (tube.d1(uv),torus.d1(uv));
        for (a,b) in [(p,q),(pu,qu),(pv,qv)] { assert!(distance(a,b) <= 1e-13*big,"{uv:?}: {a:?} against {b:?}"); }
        let off = add(p,scale(sub(p,torus.point([uv[0],PI])),0.1));
        let [a,b] = [tube.inverse(off),torus.inverse(off)];
        assert!((a[0]-b[0]).abs() <= 1e-12 && (a[1]-b[1]).abs() <= 1e-12,"{uv:?}: {a:?} against {b:?}");
        assert!((tube.implicit(off)-torus.implicit(off)).abs() <= 1e-13*big);
        assert!(distance(tube.gradient(off),torus.gradient(off)) <= 1e-12);
    }
}

/// **About an ellipse every point stands `r` off the curve, square to it, and is its own foot**: the
/// tube's point `S(u, v)` is `r` from the ellipse's point `C(u)`, along a direction square to
/// `C'(u)`, so it is a point of the ball about `C(u)` on the circle where the ball touches the
/// tube; `S_u` and `S_v` are the point's rates (central differences); the foot of `S(u, v)` moved
/// along the normal is `(u, v)`, while it stays nearer the ellipse than where its normals focus;
/// the signed distance there is how far it was moved, and its gradient
/// the unit normal `S_u × S_v`, pointing away from the curve.
#[test]
fn a_tube_about_an_ellipse_is_the_balls_envelope() {
    let f = leaning();
    let (a,b,r) = (5.,3.,1.2);
    let c = Curve::Ellipse(f,a,b);
    let tube = Surface::tube(f,c.clone(),r);
    assert_eq!(tube.kind(),"tube");
    assert_eq!(tube.periods(),[Some(TAU),Some(TAU)]);
    for uv in grid() {
        let (p,su,sv) = tube.d1(uv);
        let (x,d) = c.d1(uv[0]);
        let w = sub(p,x);
        assert!((norm(w)-r).abs() <= 1e-14*a,"{uv:?}: {} off the ellipse",norm(w));
        assert!(dot(w,d).abs() <= 1e-13*a*r,"{uv:?}: not square to the curve");
        let h = 1e-6;
        let rate = |k: usize| { let (mut lo,mut hi) = (uv,uv); lo[k] -= h; hi[k] += h; scale(sub(tube.point(hi),tube.point(lo)),0.5/h) };
        assert!(distance(rate(0),su) <= 1e-7*a && distance(rate(1),sv) <= 1e-7*a,"{uv:?}: partials");
        let n = unit(cross(su,sv));
        assert!(dot(n,w) > 0.,"{uv:?}: the normal points into the curve");
        // (within the ellipse's evolute, `b² / a = 1.8` round its tightest, the foot is the one
        // nearest: moved farther in, a point's nearest point of the ellipse is elsewhere)
        let far = if dot(w,f.z) >= 0. && dot(n,sub(x,f.o)) >= 0. { 3.*r } else { 0.4*r };
        for t in [-0.4*r,0.,0.4*r,far] {
            let q = add(p,scale(n,t));
            let back = tube.inverse(q);
            assert!((back[0]-uv[0]).abs() <= 1e-11 && (back[1]-uv[1]).abs() <= 1e-11,"{uv:?} moved {t}: read {back:?}");
            assert!((tube.implicit(q)-t).abs() <= 1e-12*a,"{uv:?} moved {t}: {}",tube.implicit(q));
            if t != 0. { assert!(distance(tube.gradient(q),n) <= 1e-11); }
        }
    }
}

/// **A tube grown is the tube of the grown radius**, over the same parameters, and moved along its
/// normal its own (`normal_moved`); shrunk to nothing it closes onto its curve.
#[test]
fn a_tubes_offset_is_a_tube() {
    use gcs_core::brep::geom::Offset;
    let f = leaning();
    let c = Curve::Ellipse(f,5.,3.);
    let tube = Surface::tube(f,c.clone(),1.2);
    let Some(Offset::Surface(grown)) = tube.offset(0.5,1e-9) else { panic!("no offset") };
    assert_eq!(grown,Surface::Tube(f,Arc::new(c.clone()),1.7));
    let moved = tube.normal_moved(-0.3).unwrap();
    for uv in grid() {
        let n = tube.normal(uv).unwrap();
        assert!(distance(moved.point(uv),add(tube.point(uv),scale(n,-0.3))) <= 1e-13*5.);
    }
    assert!(matches!(tube.offset(-1.2,1e-9),Some(Offset::Curve(Curve::Ellipse(..)))));
    assert!(tube.offset(-2.,1e-9).is_none());
}

/// **A tube moved, scaled and reflected**: moved, each point moved; scaled about the origin, each
/// point scaled at the same parameters; reflected, the reflection's point at `(u, v)` is the
/// tube's at `(−u, v)`, as `Brep::reflected`'s pcurves read it (`u` negated where it says so).
#[test]
fn a_tube_moved_scaled_and_reflected_carries_its_points() {
    let f = leaning();
    let tube = Surface::tube(f,Curve::Ellipse(f,5.,3.),1.2);
    let turn = Rigid::turn([1.,2.,-1.],unit([0.2,1.,0.4]),0.9);
    let moved = tube.moved(&turn);
    let mirror = Rigid {r:[[1.,0.,0.],[0.,-1.,0.],[0.,0.,1.]],t:[0.,3.,0.]}.then(&turn);
    let (reflected,flip) = tube.reflected(&mirror).unwrap();
    assert!(flip);
    let scaled = gcs_core::brep::affine::Affine {m:[[2.5,0.,0.],[0.,2.5,0.],[0.,0.,2.5]],t:[0.;3]};
    let (big,map) = tube.mapped(&scaled);
    assert_eq!(big.kind(),"tube");
    for uv in grid() {
        let p = tube.point(uv);
        assert!(distance(moved.point(uv),turn.point(p)) <= 1e-12*10.);
        assert!(distance(reflected.point([-uv[0],uv[1]]),mirror.point(p)) <= 1e-12*10.,"{uv:?}");
        assert!(distance(big.point(map.apply(uv)),scale(p,2.5)) <= 1e-12*25.,"{uv:?}");
    }
}

/// **A tube's face is written within the file's fit**: no pipe about a curve is a standard
/// surface, and an ellipse's is no rational one, so the face's stretch of it is written as a net
/// over the tube's own parameters, each sample of the tube within `FIT` of the net there.
#[test]
fn a_tubes_face_is_written_as_its_net_within_the_fit() {
    use gcs_core::brep::step::{tube_net,FIT};
    let f = leaning();
    let tube = Surface::tube(f,Curve::Ellipse(f,5.,3.),1.2);
    let at = [[0.4,2.1],[2.,4.4]];
    let (net,fit) = tube_net(&tube,Some(at)).unwrap();
    assert!(fit <= FIT);
    for i in 0..=20 {
        for j in 0..=20 {
            let [u,v] = [at[0][0]+(at[0][1]-at[0][0])*i as f64/20.,at[1][0]+(at[1][1]-at[1][0])*j as f64/20.];
            assert!(distance(net.point(u,v),tube.point([u,v])) <= 2.*FIT,"({u}, {v})");
        }
    }
}
