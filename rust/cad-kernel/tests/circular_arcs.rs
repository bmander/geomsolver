//! A rational spline that is a circle's arc is read as that arc by whatever sweeps its profile
//! (#718, `BSpline::circular_arc`): the surface a cylinder, a cone, a ball or a torus, its meetings
//! in closed form, and a spline only near a circle a spline still.
use std::f64::consts::PI;
use std::sync::Arc;
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{drafted,face,prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{Frame,Rigid,V};
use cad_kernel::nurbs::{arc,BSpline};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;

/// The rational quadratic with ends and apex `p`, its middle weight `w`.
fn conic(p: [V;3],w: f64) -> BSpline { BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],p.to_vec(),vec![1.,w,1.]).unwrap() }

/// A profile's one loop: `edge`, closed by the lines through `corners` from its end to its start.
fn closed(edge: BSpline,corners: &[V],normal: V) -> Profile {
    let [a,b] = edge.domain();
    let mut walk = vec![edge.point(b)];
    walk.extend(corners);
    walk.push(edge.point(a));
    let mut l = vec![ProfileEdge::Spline(Arc::new(edge))];
    l.extend(walk.windows(2).map(|w| ProfileEdge::Line {a:w[0],b:w[1]}));
    Profile {origin:walk[0],normal,loops:vec![l],names:Vec::new()}
}

/// How many of a solid's faces are of a kind.
fn count(b: &Brep,kind: &str) -> usize { b.faces().iter().filter(|f| f.surface.kind() == kind).count() }

fn close(got: f64,want: f64) { assert!((got-want).abs() <= 1e-12*want.abs(),"{got} against {want}"); }

fn whole(b: &Brep) -> f64 { b.faces().iter().map(|f| area(b,f)).sum() }

/// The groin vault's barrel (`brep::a_groin_vault_is_four_vaults_meeting_at_the_crown`), its arch
/// the arc of radius 15 as a quadratic, or raised `by` degrees.
fn barrel(by: usize,turned: bool) -> Brep {
    let at = |y: f64,z: f64| [-12.,y,z];
    let arch = conic([at(-12.,10.),at(0.,26.),at(12.,10.)],0.6);
    let arch = if by > 0 { arch.elevated(by).unwrap() } else { arch };
    let b = prism(&closed(arch,&[at(12.,0.),at(-12.,0.)],[1.,0.,0.]),0.,24.).unwrap();
    if turned { b.moved(&Rigid::turn([0.;3],[0.,0.,1.],PI/2.)) } else { b }
}

/// **The groin vault in closed form**: its two vaults cylinders, their meeting ellipses crossing at
/// the crown, its volume and area to rounding; traced they came to a part in 1e9.
#[test]
fn a_groin_vault_of_rational_arcs_is_two_cylinders() {
    for by in [0,1] {
        let r = combined(&barrel(by,false),&barrel(by,true),Op::Common,0.).unwrap();
        r.check(1e-10).unwrap();
        assert_eq!((r.faces().len(),r.edges().len(),r.vertices().len()),(9,16,9));
        assert_eq!(count(&r,"cylinder"),4);
        close(volume(&r),7632.);
        close(whole(&r),2256.);
    }
}

/// **Turned, an arc is a ball's, a torus's**; swept with its sides leaning, a cone's: each the
/// closed form's volume.
#[test]
fn an_arc_turned_or_drafted_is_the_ball_the_torus_or_the_cone() {
    let up = [0.,0.,1.];
    // a quarter disc of radius 3 beside the axis, and one standing 5 off it
    let quarter = |x: f64,by: usize| {
        let q = conic([[x+3.,0.,0.],[x+3.,0.,3.],[x,0.,3.]],0.5f64.sqrt());
        closed(if by > 0 { q.elevated(by).unwrap() } else { q },&[[x,0.,0.]],[0.,-1.,0.])
    };
    for by in [0,1] {
        let dome = revolve(&quarter(0.,by),[0.;3],up,2.*PI).unwrap();
        assert_eq!(count(&dome,"sphere"),1);
        close(volume(&dome),18.*PI);
        let ring = revolve(&quarter(5.,by),[0.;3],up,2.*PI).unwrap();
        assert_eq!(count(&ring,"torus"),1);
        // Pappus: the quarter disc's area about its centroid, 4 r / 3 π off its corner
        close(volume(&ring),2.*PI*(5.+4./PI)*9.*PI/4.);
        // a drafted side of a spline is refused; this one is a cone
        let tapered = drafted(&quarter(5.,by),0.,1.,0.1).unwrap();
        tapered.check(1e-10).unwrap();
        assert_eq!(count(&tapered,"cone"),1);
    }
}

/// **A whole circle written as a spline**, its spans' knots its loop's (`nurbs::arc`): a cylinder
/// standing on one edge at either end, whichever way it is written.
#[test]
fn a_spline_round_a_circle_is_the_whole_circle() {
    let c = arc(&Frame::new([4.,1.,0.],[0.,0.,1.],[0.6,0.8,0.]),2.,[0.,2.*PI]);
    for spline in [c.clone(),c.reversed()] {
        let p = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(Arc::new(spline))]],names:Vec::new()};
        let b = prism(&p,0.,7.).unwrap();
        b.check(1e-10).unwrap();
        assert_eq!((b.faces().len(),count(&b,"cylinder")),(3,1));
        close(volume(&b),28.*PI);
        close(whole(&face(&p).unwrap()),4.*PI);
    }
}

/// **An arc of more than a half turn, and one of several spans**, is turned through whole.
#[test]
fn an_arc_past_a_half_turn_is_turned_through_whole() {
    let f = Frame::new([1.,2.,0.],[0.,0.,1.],[1.,0.,0.]);
    for turn in [0.3,2.,3.5,6.] {
        let a = arc(&f,2.,[0.4,0.4+turn]);
        let b = prism(&closed(a,&[f.o],[0.,0.,1.]),0.,1.).unwrap();
        assert_eq!(count(&b,"cylinder"),1);
        close(volume(&b),2.*turn);
    }
}

/// **A spline only near a circle stays a spline**: its middle weight 1e-9 off, a pole 1e-9 out, the
/// same poles unweighted, an ellipse's arc, and a quartic on the circle (not read: one may turn back
/// on it), which the tracer has still.
#[test]
fn a_spline_near_a_circle_is_a_spline() {
    let q = |y: f64,w: f64| conic([[3.,0.,0.],[3.,y,0.],[0.,3.,0.]],w);
    let round = 0.5f64.sqrt();
    let read = |s: BSpline| {
        let b = prism(&closed(s,&[[0.;3]],[0.,0.,1.]),0.,1.).unwrap();
        (count(&b,"cylinder"),count(&b,"extrusion"))
    };
    assert_eq!(read(q(3.,round)),(1,0));
    let plain = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[3.,0.,0.],[3.,3.,0.],[0.,3.,0.]]).unwrap();
    let flat = conic([[3.,0.,0.],[3.,2.,0.],[0.,2.,0.]],round);
    let quartic = q(3.,round).elevated(2).unwrap();
    for s in [q(3.,round+1e-9),q(3.+1e-9,round),plain,quartic] { assert_eq!(read(s),(0,1)); }
    let b = prism(&closed(flat,&[[0.;3]],[0.,0.,1.]),0.,1.).unwrap();
    assert_eq!((count(&b,"cylinder"),count(&b,"extrusion")),(0,1));
}
