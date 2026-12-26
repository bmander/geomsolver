//! **A ball-end mill's moves cut one after another** (#931): where one slide ends and the next begins
//! the ball of the one touches the half cylinder of the other all round a circle, the two of one
//! radius, and the solid left between them is cut again on the pass beside.
use cad_kernel::build::{prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::sweeps::cut_from;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Piece,Pose,Screw,Trajectory};
use cad_kernel::util::space::{norm,sub};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

/// The stock, 100 by 80 by 20, its top at nought.
fn stock() -> Brep {
    let q: [V;4] = [[0.,0.,-20.],[100.,0.,-20.],[100.,80.,-20.],[0.,80.,-20.]];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:q[k],b:q[(k+1)%4]}).collect();
    prism(&Profile {names:vec![],origin:q[0],normal:[0.,0.,1.],loops:vec![edges]},0.,20.).unwrap()
}

/// A ball-end mill of radius 3, 30 long, its tip at `tip`.
fn mill(tip: V) -> Brep {
    let at = |x: f64,z: f64| [tip[0]+x,tip[1],tip[2]+z];
    let line = |a,b| ProfileEdge::Line {a,b};
    let edges = vec![ProfileEdge::Arc {frame:Frame::new(at(0.,3.),[0.,-1.,0.],[1.,0.,0.]),r:3.,span:Some([-FRAC_PI_2,0.])},
        line(at(3.,3.),at(3.,30.)),line(at(3.,30.),at(0.,30.)),line(at(0.,30.),at(0.,0.))];
    revolve(&Profile {origin:tip,normal:[0.,1.,0.],loops:vec![edges],names:vec![]},tip,[0.,0.,1.],TAU).unwrap()
}

/// `blank` cut by the mill run through `tips`, its moves one path.
fn run(blank: &Brep,tips: &[V],tol: f64) -> Brep {
    let (mut pose,mut roll,mut pieces) = (Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]},0.,vec![]);
    for w in tips.windows(2) {
        let d = sub(w[1],w[0]);
        let l = norm(d);
        let twist = Screw {origin:[0.;3],axis:d.map(|x| x/l),ratio:0.,advance:TAU};
        pieces.push(Piece {over:[roll,roll+l],path:Trajectory::Placed {twist,at:pose.then(twist.pose(-roll))}});
        (roll,pose) = (roll+l,pose.then(twist.pose(l)));
    }
    let path = Trajectory::pieces(pieces,1e-9,100.).unwrap();
    cut_from(blank,&mill(tips[0]),&path,[0.,roll],0.03,tol).unwrap_or_else(|e| panic!("{tips:?}: {e:?}"))
}

/// **Two passes of two slides each, move by move, are the part the one path leaves.** The path is
/// built a pass at a time (`swept::raster`), its slides sewn and never met in a Boolean; here each
/// move is cut from what the one before left. Along the second pass's joint the ball of the earlier
/// cut and the next slide's half cylinder leave an edge side by side, less than the tolerance apart
/// and no way apart, and were taken in the wrong order round it.
#[test]
fn two_passes_cut_move_by_move_are_the_path_cut_at_once() {
    let z = |x: f64,y: f64| -5.+4.*(PI*x/50.).sin()*(PI*y/40.).sin();
    let at = |x: f64,y: f64| [x,y,z(x,y)];
    let tips = [[75.,8.,5.],at(75.,8.),at(80.,8.),at(85.,8.),at(85.,10.),at(80.,10.),at(75.,10.),[75.,10.,5.]];
    let blank = stock();
    let tol = tolerance(blank.size());
    let whole = run(&blank,&tips,tol);
    let mut left = blank;
    for w in tips.windows(2) { left = run(&left,w,tol); }
    left.check(tol).unwrap();
    let (v,want) = (volume(&left),volume(&whole));
    assert!((v-want).abs() <= 1e-9*want,"{v} move by move, {want} at once");
}

/// **And so where a pass crosses the last one's within the tolerance of the circle two of its own
/// moves touch along** (#931). The ball a move ends in and the next one's half cylinder touch in a
/// circle; the ball the pass beside left crosses both a hair from it, less than the tolerance apart,
/// and the two crossings are one edge, on the one surface and 2e-7 off the other. The two leave it
/// 6e-6 of a radian apart by that offset alone, and in the wrong order: refused, "two of its cells
/// joined round an edge" (moves 141, 143 and 153 of a raster of nine passes), and the two passes as
/// one path with them.
#[test]
fn a_pass_crossing_the_last_beside_a_joint_is_cut_move_by_move() {
    let z = |x: f64,y: f64| -5.+4.*(PI*x/50.).sin()*(PI*y/40.).sin();
    for (x,y) in [([65.,70.,75.],10.),([75.,80.,85.],10.),([80.,75.,70.],12.)] {
        let at = |x: f64,y: f64| [x,y,z(x,y)];
        let mut tips = vec![[x[2],y,5.]];
        tips.extend([2,1,0].map(|k| at(x[k],y)));
        tips.extend([0,1,2].map(|k| at(x[k],y+2.)));
        tips.push([x[2],y+2.,5.]);
        let blank = stock();
        let tol = tolerance(blank.size());
        let whole = run(&blank,&tips,tol);
        let mut left = blank;
        for w in tips.windows(2) { left = run(&left,w,tol); }
        left.check(tol).unwrap();
        let (v,want) = (volume(&left),volume(&whole));
        assert!((v-want).abs() <= 1e-9*want,"{x:?}, {y}: {v} move by move, {want} at once");
    }
}

/// **And where a slide crosses the last one's wall a micrometre from its corner in the stock's top**
/// (#711). Two slides of one pass, their half cylinders of one radius a degree apart, cross in an
/// ellipse through the joint; where the tool stands less than its radius deep, that ellipse passes
/// the top 1e-3 from where the first slide's wall leaves the ball there, and that corner stands
/// 7e-7 off the second. The corner was taken for the crossing, the ellipse passed it by and ran on
/// past the top, and the wall it should have parted kept a slit: refused (moves 187, 194, 279 and
/// 286 of the raster of 944, and their like in its other half).
#[test]
fn a_slide_crossing_the_last_ones_wall_beside_its_corner_is_cut() {
    let z = |x: f64,y: f64| -5.+4.*(PI*x/50.).sin()*(PI*y/40.).sin();
    for (from,y) in [(1,16.),(8,16.),(1,24.)] {
        let at = |k: usize| { let x = 100.*k as f64/22.; [x,y,z(x,y)] };
        let mut tips: Vec<V> = (from..from+3).map(at).collect();
        tips.insert(0,[tips[0][0],y,5.]);
        tips.push([tips[3][0],y,5.]);
        let blank = stock();
        let tol = tolerance(blank.size());
        let whole = run(&blank,&tips,tol);
        let mut left = blank;
        for w in tips.windows(2) { left = run(&left,w,tol); }
        left.check(tol).unwrap();
        let (v,want) = (volume(&left),volume(&whole));
        assert!((v-want).abs() <= 1e-9*want,"{from}, {y}: {v} move by move, {want} at once");
    }
}
