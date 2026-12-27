//! **A smooth toolpath that comes back over itself** (#931, `swept::pieces`): a run of slides and
//! turns that join smoothly is sewn as one sweep, its sides between half the tool at either end, and
//! where the run came back over its own way those faces crossed one another and the cut was refused
//! as wrong. The run is parted there. Upright mills of radius 3, flat, bull-nosed and ball-ended, in
//! a block 100 by 80 by 20, its top at nought.
use cad_kernel::build::{prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::sweeps::cut_from;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Piece,Pose,Screw,Trajectory};
use cad_kernel::util::space::{norm,sub};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

const R: f64 = 3.;
const DEEP: f64 = 4.;

fn block() -> Brep {
    let q: [V;4] = [[0.,0.,-20.],[100.,0.,-20.],[100.,80.,-20.],[0.,80.,-20.]];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:q[k],b:q[(k+1)%4]}).collect();
    prism(&Profile {names:vec![],origin:q[0],normal:[0.,0.,1.],loops:vec![edges]},0.,20.).unwrap()
}

/// The mill of radius `R`, 30 long, its corner rounded to `c`, its tip at `tip`.
fn mill(tip: V,c: f64) -> Brep {
    let at = |x: f64,z: f64| [tip[0]+x,tip[1],tip[2]+z];
    let line = |a,b| ProfileEdge::Line {a,b};
    let mut edges = Vec::new();
    if c < R { edges.push(line(at(0.,0.),at(R-c,0.))) }
    if c > 0. { edges.push(ProfileEdge::Arc {frame:Frame::new(at(R-c,c),[0.,-1.,0.],[1.,0.,0.]),r:c,span:Some([-FRAC_PI_2,0.])}) }
    edges.extend([line(at(R,c),at(R,30.)),line(at(R,30.),at(0.,30.)),line(at(0.,30.),at(0.,0.))]);
    revolve(&Profile {origin:tip,normal:[0.,1.,0.],loops:vec![edges],names:vec![]},tip,[0.,0.,1.],TAU).unwrap()
}

/// A move of the tip: straight to a point, or round the upright line through a point by an angle.
#[derive(Clone,Copy)]
enum Move { To(V),Round([f64;2],f64) }
use Move::{Round,To};

/// `blank` cut by the mill of corner `c` run from `tip` through `moves` as one path, and where it ends.
fn run(blank: &Brep,c: f64,tip: V,moves: &[Move]) -> (Brep,V) {
    let (mut pose,mut roll,mut pieces,mut p) = (Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]},0.,vec![],tip);
    for mv in moves {
        let (twist,l,q) = match *mv {
            To(q) => {
                let d = sub(q,p);
                let l = norm(d);
                (Screw {origin:[0.;3],axis:d.map(|x| x/l),ratio:0.,advance:TAU},l,q)
            }
            Round([x,y],angle) => {
                let twist = Screw {origin:[x,y,0.],axis:[0.,0.,angle.signum()],ratio:1.,advance:0.};
                (twist,angle.abs(),twist.pose(angle.abs()).point(p))
            }
        };
        pieces.push(Piece {over:[roll,roll+l],path:Trajectory::Placed {twist,at:pose.then(twist.pose(-roll))}});
        (roll,pose,p) = (roll+l,pose.then(twist.pose(l)),q);
    }
    let path = Trajectory::pieces(pieces,1e-9,100.).unwrap();
    let cut = cut_from(blank,&mill(tip,c),&path,[0.,roll],0.03,tolerance(blank.size())).unwrap_or_else(|e| panic!("corner {c}: {e:?}"));
    (cut,p)
}

/// **An arc of any turn, its ends clear of one another or not**: at the radius `s` about its centre
/// a flat mill's arc of radius `ρ` by `θ` covers `θ + 2 acos((s² + ρ² − R²) / 2sρ)` of the turn, half
/// the tool past either end, and no more than the whole.
#[test]
fn an_arc_whose_end_comes_back_over_its_start_cuts_what_it_passes_over() {
    let blank = block();
    for (rho,deg) in [(3.1_f64,250_f64),(4.,262.),(4.,270.),(4.,350.),(8.,310.),(8.,320.)] {
        let turn = deg.to_radians();
        let covered = |s: f64| (turn+2.*((s*s+rho*rho-R*R)/(2.*s*rho)).clamp(-1.,1.).acos()).min(TAU);
        // (over `s = ρ − R cos φ`, smooth at both ends)
        let n = 200_000;
        let area = (0..n).map(|k| {
            let phi = PI*(k as f64+0.5)/n as f64;
            let s = rho-R*phi.cos();
            s*covered(s)*R*phi.sin()
        }).sum::<f64>()*PI/n as f64;
        let want = 160000.-DEEP*area;
        let start = [20.,20.,5.];
        let (down,mid) = run(&blank,0.,start,&[To([20.,20.,-DEEP])]);
        let (_,end) = run(&down,0.,mid,&[Round([20.,20.+rho],turn)]);
        let (cut,_) = run(&blank,0.,start,&[To(mid),Round([20.,20.+rho],turn),To([end[0],end[1],5.])]);
        cut.check(tolerance(blank.size())).unwrap();
        let v = volume(&cut);
        assert!((v-want).abs() <= 1e-8*want,"radius {rho} by {deg}°: {v} against {want}");
    }
}

/// **A path run on over its start, and one crossing its own way in, are the moves cut one at a
/// time**, whatever the mill's corner: a rounded loop run 3 past where it began, and a teardrop.
#[test]
fn a_smooth_path_over_itself_is_its_moves_cut_one_at_a_time() {
    let z = -DEEP;
    let lap = vec![To([30.,20.,z]),To([50.,20.,z]),Round([50.,25.],FRAC_PI_2),To([55.,35.,z]),Round([50.,35.],FRAC_PI_2),To([30.,40.,z]),
        Round([30.,35.],FRAC_PI_2),To([25.,25.,z]),Round([30.,25.],FRAC_PI_2),To([33.,20.,z]),To([33.,20.,5.])];
    let tear = vec![To([20.,20.,z]),To([50.,20.,z]),Round([50.,30.],1.5*PI),To([40.,10.,z]),To([40.,10.,5.])];
    let blank = block();
    let tol = tolerance(blank.size());
    for c in [0.,1.,R] {
        for (what,start,moves) in [("a loop",[30.,20.,5.],&lap),("a teardrop",[20.,20.,5.],&tear)] {
            let (whole,_) = run(&blank,c,start,moves);
            whole.check(tol).unwrap();
            let (mut left,mut tip) = (blank.clone(),start);
            for m in moves { (left,tip) = run(&left,c,tip,&[*m]); }
            let (v,want) = (volume(&whole),volume(&left));
            assert!((v-want).abs() <= 1e-9*want,"{what}, corner {c}: {v} at once, {want} move by move");
        }
    }
}
