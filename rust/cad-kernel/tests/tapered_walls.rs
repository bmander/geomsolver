//! **A flat wall that narrows to a point has no pole** (`build::family`): a wall of a face family
//! whose edge vanishes at an end closes there in a degenerate edge, the run its sheet's parameters
//! collapse.  Put on a plane it is a triangle, whose corner is a point of the plane as any other, and
//! the edge was kept: a Boolean walked it alone and refused the face ("a plane has a hole of no
//! curve"), or split the face about it.  A pyramid and a square run to a triangle are held here to what they are.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::geom::{tolerance,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve};
use std::f64::consts::PI;
use std::sync::Arc;

type V = [f64;3];

/// The family of straight-sided sections running from the corners `from` to the corners `to`.
fn lofted(from: &[V],to: &[V]) -> Brep {
    let stations = Arc::new(Stations::new(vec![[0.,1.]],vec![NODES.map(|t| (t+1.)/2.)]).unwrap());
    let at = |k: usize,s: f64| -> V { std::array::from_fn(|i| from[k][i]+(to[k][i]-from[k][i])*s) };
    let walls = (0..from.len()).map(|k| {
        let nodes = stations.at[0].iter().map(|&s| [at(k,s),at((k+1)%from.len(),s)].concat()).collect();
        Wall {sheet:Arc::new(Sheet::new(Run::Line,stations.clone(),nodes,false).unwrap()),name:format!("side {k}")}
    }).collect();
    cad_kernel::family(&[walls],1e-9,None).unwrap()
}

/// A square of 20 about the origin at height `z`.
fn square(z: f64) -> [V;4] { [[-10.,-10.,z],[10.,-10.,z],[10.,10.,z],[-10.,10.,z]] }

const APEX: V = [3.,2.,30.];

fn pyramid() -> Brep { lofted(&square(0.),&[APEX;4]) }

/// The square run to a triangle at 12, one of its sides to a corner: that wall flat, the two beside
/// it twisted.
fn wedge() -> Brep { lofted(&square(0.),&[[-4.,-4.,12.],[4.,-4.,12.],[0.,6.,12.],[0.,6.,12.]]) }

fn near(got: f64,want: f64,what: &str) { assert!((got-want).abs() <= 1e-8*want,"{what}: {got} for {want}") }

/// The solids, their volumes, and a point in the middle of a wall of each that narrows to a point: a side
/// of the pyramid, and the wedge's one.  (The wedge's sections are 400, 180 and 40 at its ends and its
/// middle, and quadratic between.)
fn solids() -> [(&'static str,Brep,f64,V);2] {
    [("the pyramid",pyramid(),4000.,[1.,-6.,10.]),("the wedge",wedge(),2320.,[0.,26./3.,4.])]
}

/// **A flat wall narrowing to a point closes in no edge there**, and its solid is whole.
#[test]
fn a_flat_wall_narrowing_to_a_point_has_no_edge_there() {
    for (what,b,v,_) in solids() {
        assert!(b.edges().iter().all(|e| matches!(e.curve,EdgeCurve::Curve(_))),"{what}: an edge of no length");
        assert!(b.faces().iter().any(|f| matches!(f.surface,Surface::Plane(_)) && f.loops[0].len() == 3),"{what}: no triangle");
        b.check(tolerance(b.size())).unwrap();
        near(volume(&b),v,what);
    }
}

/// **A ball on a wall narrowing to a point is cut from its solid**: its centre in the wall and
/// clear of every edge, half of it is inside.
#[test]
fn a_ball_on_a_wall_narrowing_to_a_point_leaves_its_half() {
    let r = 1.5;
    let half = 2.*PI*r*r*r/3.;
    for (what,b,v,at) in solids() {
        let ball = cad_kernel::sphere(at,[0.,0.,1.],r).unwrap();
        near(volume(&combined(&b,&ball,Op::Common,0.).unwrap()),half,&format!("{what} and the ball"));
        near(volume(&combined(&b,&ball,Op::Cut,0.).unwrap()),v-half,&format!("{what} less the ball"));
        near(volume(&combined(&b,&ball,Op::Union,0.).unwrap()),v+half,&format!("{what} or the ball"));
    }
}

/// **The point itself cut off**: a slab over the pyramid from half its height takes an eighth.
#[test]
fn a_pyramid_is_cut_across_below_its_apex() {
    let above = cad_kernel::block([-30.,-30.,15.],[30.,30.,40.]).unwrap();
    near(volume(&combined(&pyramid(),&above,Op::Cut,0.).unwrap()),3500.,"below the cut");
    near(volume(&combined(&pyramid(),&above,Op::Common,0.).unwrap()),500.,"above it");
}
