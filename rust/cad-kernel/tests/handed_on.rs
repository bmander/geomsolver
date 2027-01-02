//! **Straight runs glued to the whole smooth creases they go on along, where the ball leaves each
//! run's own faces** (#1980): an arm whose underside is flat and then rolls down a cylinder, its two
//! walls leaning in plan; each wall's lower edge is a line, then an ellipse, then a line.  A ball
//! rolled along the straight edge makes an exact prism, and along the rest a fitted canal tangent to
//! it — one circle both pieces end in, known before either is built.  Found again by a union of the
//! two, it was found or refused by where the arm stood.
//!
//! The closed form is apart from the kernel: a straight edge, square between its faces, hands on
//! where the ball's contact with the floor comes to the floor's seam, `r tan φ` short of the vertex
//! where the seam leans back over the run and at the vertex where it leans away; and the run takes
//! `(1 − π/4) r²` along its length.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::hands_on;
use cad_kernel::geom::{tolerance,Frame,Rigid};
use cad_kernel::props::volume;
use cad_kernel::recipe::{node,Body,Lowered,Node,Rolled,Run,Whole};
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

type V = [f64;3];

/// The ball, the cylinder the floor rolls down, how far round it goes, how long the floor is
/// behind the seam and how far the walls stand apart there.
const BALL: f64 = 4.;
const R: f64 = 25.;
const ROUND: f64 = 55.8875;
const LONG: f64 = 34.5;
const WIDE: f64 = 40.5487;

fn along(p: V,d: V,s: f64) -> V { std::array::from_fn(|i| p[i]+s*d[i]) }
fn gap(a: V,b: V) -> f64 { (0..3).map(|i| (a[i]-b[i]).powi(2)).sum::<f64>().sqrt() }
fn cross(a: V,b: V) -> V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }

/// A wall of the arm: where it crosses the floor's seam, the slope of its foot in plan, which way
/// the arm lies from it, and how long a run is rounded along its foot behind the seam.
#[derive(Clone,Copy)]
struct Wall { at: f64,slope: f64,inward: f64,long: f64 }

/// The two walls of an arm, by their slopes.
fn walls([a,b]: [f64;2]) -> [Wall;2] { [Wall {at:0.,slope:a,inward:1.,long:4.03},Wall {at:WIDE,slope:b,inward:-1.,long:23.21}] }

/// The arm between `walls`, its floor flat behind the seam `x = 0` and rolling down ahead of it.
fn arm(walls: [Wall;2]) -> Brep {
    let a = ROUND.to_radians();
    let on = |t: f64| [R*t.sin(),0.,R*t.cos()-R];
    let top = along(on(a),[a.cos(),0.,-a.sin()],60.);
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    // (about y the angle from straight up runs down the round, +x then −z)
    let arc = ProfileEdge::Arc {frame:Frame::new([0.,0.,-R],[0.,1.,0.],[0.,0.,1.]),r:R,span:Some([0.,a])};
    let (roof,back) = ([top[0],0.,20.],[-46.,0.,20.]);
    let profile = vec![line([-46.,0.,0.],[0.;3]),arc,line(on(a),top),line(top,roof),line(roof,back),line(back,[-46.,0.,0.])];
    let swept = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![profile]},-150.,150.).unwrap();
    let foot = |w: Wall,x: f64| [x,w.at+w.slope*x,0.];
    let plan = [foot(walls[0],-LONG),foot(walls[0],120.),foot(walls[1],120.),foot(walls[1],-LONG)];
    let loop_ = (0..4).map(|i| line(plan[i],plan[(i+1)%4])).collect();
    let cut = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![loop_]},-120.,60.).unwrap();
    let mut b = combined(&swept,&cut,Op::Common,0.).unwrap();
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The run's prism from `from` to `to`: the corner between the floor and the wall less the ball, `u`
/// the way into the floor and `z` the way up the wall.
fn corner(from: V,to: V,u: V,z: V) -> Brep {
    let (floor,wall) = (along(from,u,BALL),along(from,z,BALL));
    let down = z.map(|x| -x);
    let axis = cross(down,u.map(|x| -x));
    let edges = vec![ProfileEdge::Line {a:from,b:floor},
        ProfileEdge::Arc {frame:Frame::new(along(floor,z,BALL),axis,down),r:BALL,span:Some([0.,PI/2.])},
        ProfileEdge::Line {a:wall,b:from}];
    let normal = axis.map(|x| -x);
    let far = (0..3).map(|i| (to[i]-from[i])*normal[i]).sum::<f64>();
    prism(&Profile {names:vec![],origin:from,normal,loops:vec![edges]},far.min(0.),far.max(0.)).unwrap()
}

/// A wall's rounds as the recipe has them: where its straight run hands on to its crease, the run's
/// prism to there and how long it is, and the crease's stretch from there to where the floor goes on
/// straight again.  Read off the arm `body`, stood by `m`.
fn rounds(body: &Brep,w: Wall,m: &Rigid) -> (Brep,f64,Rolled) {
    let l = (1.+w.slope*w.slope).sqrt();
    let [e,u,z] = [[1./l,w.slope/l,0.],[-w.inward*w.slope/l,w.inward/l,0.],[0.,0.,1.]].map(|v| m.vector(v));
    let p = m.point([0.,w.at,0.]);
    let v = (0..body.vertices().len()).find(|&i| gap(body.vertices()[i].p,p) < 1e-7).expect("the edge's end") as u32;
    let hand = hands_on(body,along(p,e,-0.5*w.long),v,BALL,tolerance(body.size())).expect("a straight run hands on");
    // `r tan φ` back from the vertex where the floor's seam leans over the run
    let want = along(p,e,-(-w.inward*BALL*w.slope).max(0.));
    assert!(gap(hand,want) < 1e-7,"handed on at {hand:?}, not {want:?}");
    let a = ROUND.to_radians();
    let on = |t: f64| m.point([R*t.sin(),w.at+w.slope*R*t.sin(),R*t.cos()-R]);
    let back = { let d = [-a.cos(),-a.cos()*w.slope,a.sin()]; let l = gap(d,[0.;3]); m.vector(d.map(|x| x/l)) };
    let points: Vec<V> = (0..=16).map(|k| on(a*k as f64/16.)).chain([hand]).collect();
    let within = [f64::min as fn(f64,f64) -> f64,f64::max].map(|f| std::array::from_fn(|i| points.iter().map(|p| p[i]).reduce(f).unwrap()));
    let stretch = Rolled {at:on(0.5*a),radius:BALL,flat:None,cuts:vec![],kept:vec![],wedge:vec![],beside:false,
        whole:Some(Whole {within,cuts:vec![(hand,e,300.),(on(a),back,300.)]})};
    let start = along(p,e,-w.long);
    (corner(start,hand,u,z),gap(start,hand),stretch)
}

/// The places an arm is stood: where it is drawn, and turned and carried off every axis.
fn places(n: usize) -> Vec<Rigid> {
    let mut out = vec![Rigid::identity()];
    for k in 1..n {
        let x = k as f64-1.;
        let axis = { let a = [(1.3*x+0.4).sin(),(2.1*x+1.1).cos(),(0.7*x+0.2).sin()]; let l = gap(a,[0.;3]); a.map(|v| v/l) };
        out.push(Rigid::turn([0.;3],axis,0.37+0.91*x).then(&Rigid {t:[17.3*x-41.,-9.7*x+3.,23.1-6.1*x],..Rigid::identity()}));
    }
    out
}

/// The rounds of an arm's two walls as one lowered region over it: the two runs, the two stretches,
/// each run glued to its own; or (`runs` false) the stretches alone.
fn region(body: &Brep,parts: &[(Brep,f64,Rolled);2],runs: bool) -> Result<Brep,cad_kernel::KernelError> {
    let built = [(0,body.clone()),(1,parts[0].0.clone()),(2,parts[1].0.clone())].into_iter().collect();
    let joins = if runs { vec![[0,2],[1,3]] } else { vec![] };
    node(&Node::Lowered(Lowered {gaps:vec![0.;joins.len()],joins,corners:vec![],beyond:vec![],
        pieces:(1..3).filter(|_| runs).map(|k| Run {node:Node::unmoved(k),within:vec![],kept:vec![]}).collect(),
        rolled:parts.iter().map(|p| p.2.clone()).collect(),stratum:Some(Body {stock:0,..Body::default()})}),&built)
}

/// Each wall's straight run and the stretch of its crease beyond it, glued where the one hands on to
/// the other: two closed solids, the runs' closed form more than the stretches alone, taken from the arm
/// and of one volume wherever it stands.  The slopes are #1980's limb's, and the same leaning the other
/// way: cut at the seam's vertex and unioned, the limb's two stood as drawn were refused, "a cylinder and
/// a bspline touch ... to a higher order than the second", and turned or carried off were built.
#[test]
fn a_straight_run_is_glued_to_the_crease_it_hands_on_to() {
    for slopes in [[0.15094,0.0062266],[-0.15094,-0.0062266]] {
        let mut volumes = Vec::new();
        for m in places(6) {
            let body = arm(walls(slopes)).moved(&m);
            let parts = walls(slopes).map(|w| rounds(&body,w,&m));
            let whole = region(&body,&parts,true).unwrap_or_else(|why| panic!("{slopes:?} {m:?}: {why}"));
            whole.check(tolerance(whole.size())).unwrap();
            assert_eq!(whole.connected_shells().len(),2);
            let (size,runs) = (volume(&whole),parts.iter().map(|p| (1.-PI/4.)*BALL*BALL*p.1).sum::<f64>());
            let alone = volume(&region(&body,&parts,false).unwrap());
            assert!((size-alone-runs).abs() < 1e-6*runs,"{size} is not {alone} and the runs' {runs}");
            let cut = combined(&body,&whole,Op::Cut,0.).unwrap_or_else(|why| panic!("{slopes:?} {m:?}: {why}"));
            cut.check(tolerance(cut.size())).unwrap();
            assert!((volume(&body)-volume(&cut)-size).abs() < 1e-9*volume(&body));
            volumes.push(size);
        }
        assert!(volumes.iter().all(|v| (v-volumes[0]).abs() < 1e-6*volumes[0]),"{slopes:?}: the volumes {volumes:?}");
    }
}

/// An edge that is no line hands on nowhere, nor one whose ball is off its own faces all along it
/// (`r tan φ` longer than the edge is).
#[test]
fn what_is_no_straight_run_hands_on_nowhere() {
    let w = walls([-0.35,0.])[0];
    let body = arm(walls([-0.35,0.]));
    let tol = tolerance(body.size());
    let v = (0..body.vertices().len()).find(|&i| gap(body.vertices()[i].p,[0.;3]) < 1e-7).unwrap() as u32;
    let t = 0.5*ROUND.to_radians();
    assert_eq!(hands_on(&body,[R*t.sin(),w.slope*R*t.sin(),R*t.cos()-R],v,BALL,tol),None);
    let run = [-0.5*LONG,-0.5*LONG*w.slope,0.];
    assert!(hands_on(&body,run,v,BALL,tol).is_some());
    assert_eq!(hands_on(&body,run,v,5.*LONG,tol),None);
}
