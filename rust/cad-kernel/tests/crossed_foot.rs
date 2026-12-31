//! **A round whose run goes round from one side of what crosses it to the other** (#1871): a boss's
//! foot on a drum, a rib across it. The run ends on the rib's two sides, which face each other, and
//! goes across the surface of each again on its way round: each cuts it off about its own end alone.
//!
//! Joining is commutative, so the solid is the one with the boss's foot rounded first, all the way
//! round, and the rib joined after.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

/// The drum's radius and half its length, about y, and the ball's radius.
const DRUM: f64 = 60.;
const HALF: f64 = 50.;
const BALL: f64 = 6.;

fn named(mut s: Brep) -> Brep { s.rename_faces(|i,n| *n = format!("face {i}").into()); s }
fn join(a: &Brep,b: &Brep) -> Brep { combined(a,b,Op::Union,0.).unwrap() }

/// The drum, its two rims rounded by `rim`, with a boss of radius `boss` out of it along x.
fn drum(rim: f64,boss: f64) -> Brep {
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]};
    let (x,y) = (DRUM-rim,HALF-rim);
    let arc = |y: f64,from: f64| ProfileEdge::Arc {frame:Frame::new([x,y,0.],[0.,0.,1.],[1.,0.,0.]),r:rim,span:Some([from,from+PI/2.])};
    let half = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![line([0.,-HALF],[x,-HALF]),arc(-y,-PI/2.),
        line([DRUM,-y],[DRUM,y]),arc(y,0.),line([x,HALF],[0.,HALF]),line([0.,HALF],[0.,-HALF])]]};
    join(&revolve(&half,[0.;3],[0.,1.,0.],2.*PI).unwrap(),&prism(&disc([0.;3],[1.,0.,0.],boss),0.,120.).unwrap())
}

/// A gusset from the drum up over the boss, from `y0` to `y1` across.
fn rib(y0: f64,y1: f64) -> Brep {
    let p = [[40.,0.,10.],[110.,0.,10.],[40.,0.,55.]];
    let sides = (0..3).map(|i| ProfileEdge::Line {a:p[i],b:p[(i+1)%3]}).collect();
    prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![sides]},-y1,-y0).unwrap()
}

/// The foot rolled on the body the rib is joined to already, and the rib joined to the foot rounded
/// whole: one solid, with the round its one face more than the body's own, and no sliver.
fn crossed(rim: f64,boss: f64,[y0,y1]: [f64;2]) {
    let at = [(DRUM*DRUM-boss*boss).sqrt(),0.,-boss];
    let roll = |s: &Brep| cad_kernel::roll(s,at,BALL,tolerance(s.size())).unwrap_or_else(|e| panic!("{rim} {boss} {y0}: {e}")).piece;
    let (plain,rib) = (named(drum(rim,boss)),rib(y0,y1));
    let want = volume(&join(&join(&plain,&roll(&plain)),&rib));
    let body = named(join(&plain,&rib));
    let round = roll(&body);
    let rounded = join(&body,&round);
    rounded.check(1e-6).unwrap();
    assert_eq!(rounded.connected_shells().len(),1);
    assert_eq!(rounded.faces().len(),body.faces().len()+1);
    assert!(volume(&rounded)-volume(&body) > 100.,"{rim} {boss} {y0}: nothing is filled");
    assert!((volume(&rounded)-want).abs() < 1e-9*want,"{rim} {boss} {y0}: {}, rounded first {want}",volume(&rounded));
}

/// The boss reaching over the drum's rounded rims: the ball goes on across their seams, one canal
/// along the whole smooth crease, cut within cubes about its ends that hold each other's.
#[test]
fn a_foot_crossed_by_a_rib_is_rolled_across_the_drums_seams_to_its_sides() {
    for (rim,y) in [(25.,[-4.,4.]),(22.,[-4.,4.]),(25.,[10.,18.]),(25.,[-1.,1.])] { crossed(rim,30.,y) }
}

/// The boss on the barrel alone, its foot one run between two faces: its ends' planes run on without
/// end left nothing of it, and nothing was said.
#[test]
fn a_foot_crossed_by_a_rib_on_the_barrel_alone_is_rolled_to_its_sides() {
    for y in [[-4.,4.],[-2.,10.]] { crossed(15.,20.,y) }
}

/// A rib the ball rolls on through past either side of it, thin or met aslant, is refused, never
/// rounded to nothing.
#[test]
fn a_foot_crossed_by_a_rib_the_ball_rolls_on_through_is_refused() {
    for (rim,boss,[y0,y1]) in [(25.,30.,[-0.3,0.3]),(15.,20.,[-0.3,0.3]),(15.,20.,[8.,14.])] {
        let body = named(join(&drum(rim,boss),&rib(y0,y1)));
        let at = [(DRUM*DRUM-boss*boss).sqrt(),0.,-boss];
        assert!(cad_kernel::roll(&body,at,BALL,tolerance(body.size())).is_err());
    }
}
