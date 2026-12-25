//! **A profile turned about a line off its plane** (`build::carried`, a turn; #49 item 8): built
//! exactly through part of a turn and through a whole one, held to the volume the turn sweeps.
//!
//! The section's points move at `ω × (q − a)`, whose part across its plane is `sin β` times how far
//! the point stands from the plane through the axis square to the section's (`β` the angle between
//! the axis and the section's normal).  So a section of area `A` whose centroid stands `m` out
//! sweeps `θ sin β A m`: Pappus's, where the axis lies in the plane.
use cad_kernel::build::{carried,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Carry,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,dot,scale,sub,unit};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

/// The section's frame: its plane through (0, 5, 0) with the normal `n`.
fn plane(n: V) -> Frame { Frame::new([0.,5.,0.],n,[1.,0.,0.]) }

fn walk(f: &Frame,pts: &[[f64;2]]) -> Vec<ProfileEdge> {
    let p: Vec<V> = pts.iter().map(|&[x,y]| f.at([x,y,0.])).collect();
    (0..p.len()).map(|k| ProfileEdge::Line {a:p[k],b:p[(k+1)%p.len()]}).collect()
}

fn section(f: &Frame,loops: Vec<Vec<ProfileEdge>>) -> Profile {
    let names = loops.iter().enumerate().map(|(l,x)| (0..x.len()).map(|k| format!("{l}.{k}")).collect()).collect();
    Profile {origin:f.o,normal:f.z,loops,names}
}

fn swept(p: &Profile,axis: V,angle: f64) -> Result<Brep,cad_kernel::KernelError> {
    carried(p,Carry::Screw {center:[0.;3],axis,angle,advance:0.})
}

/// The solid is one, closed, of the volume `θ sin β A m`, and holds the section's point `q`
/// where the turn carries it, never past the ends of a part turn.
fn holds(what: &str,p: &Profile,axis: V,angle: f64,area: f64,centroid: V,q: V) -> Brep {
    let b = swept(p,axis,angle).unwrap_or_else(|e| panic!("{what}: {}",e.msg));
    let tol = tolerance(b.size());
    b.check(tol).unwrap_or_else(|e| panic!("{what}: {}",e.msg));
    let (shells,lumps) = cad_kernel::query::classify_shells(&b).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    // one solid, a hole turned whole a void in it
    let voids = if angle.abs() < TAU { 0 } else { p.loops.len()-1 };
    assert_eq!((shells.len(),lumps.len()),(1+voids,1),"{what} by {angle}");
    let z = unit(axis);
    let want = angle.abs().min(TAU)*dot(cross(p.normal,z),centroid).abs()*area;
    let got = volume(&b);
    assert!((got-want).abs() <= 1e-7*want,"{what}: {got} against {want}");
    let turned = |x: V,t: f64| {
        let along = scale(z,dot(x,z));
        let r = sub(x,along);
        add(along,add(scale(r,t.cos()),scale(cross(z,r),t.sin())))
    };
    let at = Located::new(&b,tol);
    for k in 1..8 { assert!(at.solid_place(turned(q,angle*k as f64/8.)) == Place::In,"{what}: at {k} eighths") }
    if angle.abs() < TAU {
        for s in [-0.02,1.02] { assert!(at.solid_place(turned(q,angle*s)) == Place::Out,"{what}: past an end") }
    }
    b
}

/// A square, a lozenge and a disc, their plane 5 off an axis it runs along, and leaning to one: a
/// quarter turn, back three quarters, and all the way round.
#[test]
fn a_section_turned_about_a_line_off_its_plane_sweeps_its_volume() {
    for (lean,n) in [("along the axis",[0.,-1.,0.]),("leaning on it",unit([0.,-1.,0.45]))] {
        let f = plane(n);
        let c = f.at([12.,3.,0.]);
        let disc = ProfileEdge::Arc {frame:Frame::new(c,f.z,f.x),r:1.5,span:None};
        let halves = [[0.,PI],[PI,TAU]].map(|s| ProfileEdge::Arc {frame:Frame::new(c,f.z,f.x),r:1.5,span:Some(s)});
        for (shape,edges,area) in [
            ("a square",walk(&f,&[[10.,2.],[14.,2.],[14.,4.],[10.,4.]]),8.),
            ("a lozenge",walk(&f,&[[10.,3.],[12.,1.],[14.,3.],[12.,5.]]),8.),
            ("a disc",vec![disc],PI*2.25),
            ("a disc in two",halves.to_vec(),PI*2.25),
        ] {
            for angle in [FRAC_PI_2,-1.5*PI,TAU,-TAU] {
                let b = holds(&format!("{shape} {lean} by {angle}"),&section(&f,vec![edges.clone()]),[0.,0.,1.],angle,area,c,c);
                let caps = if angle.abs() < TAU { 2 } else { 0 };
                assert_eq!(b.faces().len(),edges.len()+caps,"{shape} {lean} by {angle}");
            }
        }
    }
}

/// A square with a hole, its near side the other side of the axis.
#[test]
fn a_section_with_a_hole_on_the_other_side_is_turned_too() {
    let f = plane([0.,-1.,0.]);
    let loops = || vec![walk(&f,&[[-14.,2.],[-10.,2.],[-10.,6.],[-14.,6.]]),walk(&f,&[[-13.,3.],[-12.,3.],[-12.,5.],[-13.,5.]])];
    let area = 16.-2.;
    let c = f.at([(16.*-12.-2.*-12.5)/area,(16.*4.-2.*4.)/area,0.]);
    for angle in [1.,TAU] { holds("a square with a hole",&section(&f,loops()),[0.,0.,1.],angle,area,c,f.at([-11.,4.,0.])); }
}

/// The plane through the axis square to the section's divides what is built from what is refused,
/// on either side of the axis: a square and a disc a thousandth clear of it are built to their
/// volume, and touching it or a thousandth past it are refused.
#[test]
fn a_section_is_built_clear_of_the_plane_across_and_refused_from_where_it_touches() {
    let f = plane([0.,-1.,0.]);
    for side in [1.,-1.] {
        for gap in [1e-3,0.,-1e-3] {
            let m = side*(2.+gap);
            let c = f.at([m,3.,0.]);
            let square = walk(&f,&[[m-2.,2.],[m+2.,2.],[m+2.,4.],[m-2.,4.]]);
            let disc = vec![ProfileEdge::Arc {frame:Frame::new(c,f.z,f.x),r:2.,span:None}];
            for (what,edges,area) in [("square",square,8.),("disc",disc,4.*PI)] {
                for angle in [1.,TAU] {
                    let p = section(&f,vec![edges.clone()]);
                    if gap > 0. { holds(&format!("a {what} {m} out"),&p,[0.,0.,1.],angle,area,c,c); continue }
                    let e = swept(&p,[0.,0.,1.],angle).unwrap_err();
                    assert!(e.msg.contains("stands clear"),"a {what} {m} out: {}",e.msg);
                }
            }
        }
    }
}

/// A spline is read where it runs and not where its poles do: a cubic whose poles stand 1 past the
/// plane and which comes no nearer it than 0.5 is turned, and one that comes to it is refused.
#[test]
fn a_splines_poles_past_the_plane_refuse_nothing() {
    let f = plane([0.,-1.,0.]);
    // its ends at `a` out and its middle at `a/4 + 3b/4`, `x = a + 3 (b − a) t (1 − t)`
    let bent = |a: f64,b: f64| {
        let poles = [[a,0.],[b,1.],[b,2.],[a,3.]].map(|[x,y]| f.at([x,y,0.])).to_vec();
        let s = cad_kernel::nurbs::BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles).unwrap();
        let q = [[a,3.],[8.,3.],[8.,0.],[a,0.]].map(|[x,y]| f.at([x,y,0.]));
        section(&f,vec![vec![ProfileEdge::Spline(std::sync::Arc::new(s)),ProfileEdge::Line {a:q[0],b:q[1]},
            ProfileEdge::Line {a:q[1],b:q[2]},ProfileEdge::Line {a:q[2],b:q[3]}]])
    };
    // clear by a/4 + 3b/4: the area right of the spline and its moment, by Gauss's rule in `t`
    let (a,b) = (5.,-1.);
    let mut sums = [0.;2];
    for (x,w) in [(-0.906179845938664,0.236926885056189),(-0.538469310105683,0.478628670499366),(0.,0.568888888888889),
        (0.538469310105683,0.478628670499366),(0.906179845938664,0.236926885056189)] {
        let t = 0.5*(1.+x);
        let at = a+3.*(b-a)*t*(1.-t);
        // `y = 3t`
        sums[0] += 0.5*w*3.*(8.-at);
        sums[1] += 0.5*w*3.*0.5*(64.-at*at);
    }
    let b1 = swept(&bent(a,b),[0.,0.,1.],1.).unwrap_or_else(|e| panic!("{}",e.msg));
    assert!((volume(&b1)-sums[1]).abs() <= 1e-7*sums[1],"{} against {}",volume(&b1),sums[1]);
    let e = swept(&bent(3.,-1.),[0.,0.,1.],1.).unwrap_err();
    assert!(e.msg.contains("stands clear"),"{}",e.msg);
}

/// What turns into itself is refused: a section across the plane through the axis square to its
/// own, whose two sides sweep one place, and one square to the axis, which sweeps no volume.
#[test]
fn a_section_whose_sweep_meets_itself_is_refused() {
    let f = plane([0.,-1.,0.]);
    for x in [-1.,0.] {
        let e = swept(&section(&f,vec![walk(&f,&[[x,2.],[4.,2.],[4.,4.],[x,4.]])]),[0.,0.,1.],1.).unwrap_err();
        assert!(e.msg.contains("stands clear"),"{}",e.msg);
    }
    let flat = plane([0.,0.,1.]);
    let e = swept(&section(&flat,vec![walk(&flat,&[[10.,2.],[14.,2.],[14.,4.],[10.,4.]])]),[0.,0.,1.],1.).unwrap_err();
    assert!(e.msg.contains("no volume"),"{}",e.msg);
}

/// A conic edge reaches along a direction as far as it runs, and not as far as its control triangle
/// does: against 2000 of its points, a parabola, an ellipse's arc and a hyperbola's.
#[test]
fn a_conics_reach_is_its_own() {
    use cad_kernel::plane2::Edge;
    for w in [1.,0.5f64.sqrt(),0.3,2.5] {
        let e = Edge::Conic {a:[1.,1.],m:[-0.4,-1.],b:[-1.,1.5],w};
        for k in 0..24 {
            let n = [(0.27*k as f64).cos(),(0.27*k as f64).sin()];
            let [lo,hi] = e.bounds_along(n);
            let (l,h) = (0..=2000).map(|i| { let p = e.at(i as f64/2000.); n[0]*p[0]+n[1]*p[1] })
                .fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),x| (l.min(x),h.max(x)));
            assert!(lo <= l+1e-12 && hi >= h-1e-12 && l-lo < 1e-5 && hi-h < 1e-5,"{w} {n:?}: [{lo}, {hi}] against [{l}, {h}]");
        }
    }
}
