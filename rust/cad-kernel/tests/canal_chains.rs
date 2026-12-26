//! **A ball along a path of pieces** (#880 K1, `canal::tube`'s `Spine::Chain`,
//! `build::canal_along`): slides, turns and screws one after another, each heading off as the last
//! arrives, sweep a tube whose walls are exactly the pieces' own — a cylinder along a slide, a torus
//! along a turn, a screwed sheet along a helix — sewn in the circles they share. Each is held to
//! the tube's measures (Weyl: `π r² L` and `2π r L`, `L` the path's length from its closed form,
//! with a ball's at its two ends), to its faces' kinds and to the STEP file it is read back from.
use cad_kernel::canal::{self,Row,Why};
use cad_kernel::props::volume;
use cad_kernel::recipe::{self,Node,Spine};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Piece,Pose,Screw,Trajectory};
use std::f64::consts::{PI,TAU};

const STILL: Pose = Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]};

/// The slide by `by`.
fn slide(by: [f64;3]) -> Screw {
    use cad_kernel::util::space::{norm,unit};
    Screw {origin:[0.;3],axis:unit(by),ratio:0.,advance:TAU*norm(by)}
}

/// The turn by `angle` about the line through `origin` along `axis`, risen `rise` along it.
fn turn(origin: [f64;3],axis: [f64;3],angle: f64,rise: f64) -> Screw {
    Screw {origin,axis,ratio:angle,advance:TAU*rise}
}

/// The path that runs `screws` one after another, each over one of its number.
fn chain(screws: &[Screw]) -> Trajectory {
    let mut stands = STILL;
    let pieces = screws.iter().enumerate().map(|(k,s)| {
        let k = k as f64;
        let at = stands.then(s.pose(-k));
        stands = at.then(s.pose(k+1.));
        Piece {over:[k,k+1.],path:Trajectory::Placed {twist:*s,at}}
    }).collect();
    Trajectory::pieces(pieces,1e-9,100.).unwrap()
}

/// The tube of the ball of radius `r` about `c` along `path` over `roll`, its walls exact, held to
/// the measures of a tube `length` long and read back from its STEP file.
fn held(path: &Trajectory,c: [f64;3],r: f64,roll: [f64;2],length: f64) -> Brep {
    let tube = canal::tube(path,c,r,"wall",roll).unwrap().unwrap();
    assert!(matches!(tube.spine,Spine::Chain(_)),"fitted: {:?}",tube.spine);
    let node = Node::Canal {centre:tube.centre,radius:r,spine:tube.spine,face:"wall".into()};
    let b = recipe::node(&node,&Default::default()).unwrap();
    b.check(1e-8).unwrap();
    let (v,a) = (PI*r*r*length+4./3.*PI*r*r*r,TAU*r*length+4.*PI*r*r);
    let (got_v,got_a) = (volume(&b),crate::brep::total_area(&b));
    assert!((got_v-v).abs() <= 1e-9*v,"the volume {got_v}, a tube's {v}");
    assert!((got_a-a).abs() <= 1e-9*a,"the area {got_a}, a tube's {a}");
    let text = cad_kernel::step::write(&b,"tube",1e-6,cad_kernel::step::Fit::Exact).unwrap();
    let back = cad_kernel::step_read::read(&text).unwrap();
    let read: f64 = back.iter().map(|s| volume(&s.brep)).sum();
    // (a screwed wall is written as a spline fitted within the micrometre's thousandth asked)
    let fit = if kinds(&b).contains_key("blend") { 1e-6*a } else { 0. };
    assert!((read-v).abs() <= 1e-9*v+fit,"read back {read}, a tube's {v}");
    b
}

/// How many of `b`'s faces are of each kind, by name.
fn kinds(b: &Brep) -> std::collections::BTreeMap<&'static str,usize> {
    let mut n = std::collections::BTreeMap::new();
    for f in b.faces() { *n.entry(f.surface.kind()).or_insert(0) += 1; }
    n
}

/// A line, a quarter turn and a line, then a quarter turn out of their plane and a line up.
fn road() -> Vec<Screw> {
    vec![slide([20.,0.,0.]),turn([20.,15.,0.],[0.,0.,1.],PI/2.,0.),slide([0.,10.,0.]),
        turn([35.,25.,8.],[1.,0.,0.],PI/2.,0.),slide([0.,0.,12.])]
}

/// **A line, a bend and a line, and a bend out of their plane, are cylinders and tori**: over the
/// whole path, and from partway along one piece to partway along another.
#[test]
fn a_ball_along_lines_and_bends_sweeps_cylinders_and_tori() {
    let path = chain(&road());
    let b = held(&path,[0.;3],3.,[0.,5.],20.+7.5*PI+10.+4.*PI+12.);
    assert_eq!(kinds(&b),[("cylinder",3),("sphere",2),("torus",2)].into(),"over the whole path");
    let b = held(&path,[0.;3],3.,[0.4,3.5],12.+7.5*PI+10.+2.*PI);
    assert_eq!(kinds(&b),[("cylinder",2),("sphere",2),("torus",2)].into(),"over part of it");
}

/// **A screw among the pieces**: a line that runs onto a helix of radius 10 rising 6 in a turn and a
/// half and off it along its tangent, its middle wall the helix's own sheet.
#[test]
fn a_ball_along_a_line_a_helix_and_a_line_is_one_tube() {
    let (radius,angle,rise) = (10.,3.*PI,9.);
    let rate = |a: f64| [-radius*angle*a.sin()/10.,radius*angle*a.cos()/10.,rise/10.];
    let on = [radius,0.,0.];
    let (first,last) = (rate(0.),rate(angle));
    let path = chain(&[slide(first),turn([0.;3],[0.,0.,1.],angle,rise),slide(last)]);
    let start = [on[0]-first[0],on[1]-first[1],on[2]-first[2]];
    let run = (radius*angle).hypot(rise);
    let b = held(&path,start,1.,[0.,3.],1.2*run);
    let kinds = kinds(&b);
    assert_eq!((kinds["cylinder"],kinds["sphere"],b.faces().len()),(2,2,5),"{kinds:?}");
}

/// **What a chain's tube cannot be is refused by its row**, as a fitted tube is: a bend tighter than
/// the ball, read in closed form (a hairpin of radius 4 run three times as slowly as the line into
/// it takes a ball of 3: read off sampled speeds it was refused, at the jump), and a path that comes back within the ball's diameter of itself. And where two pieces
/// meet at an angle the tube is no chain of walls.
#[test]
fn a_chain_that_folds_returns_or_turns_a_corner_is_no_chain_of_walls() {
    let row = |screws: &[Screw],r: f64| match canal::tube(&chain(screws),[0.;3],r,"wall",[0.,screws.len() as f64]) {
        Err(Why::Refused(refusal)) => refusal.row,
        other => panic!("{other:?}"),
    };
    assert_eq!(row(&road(),9.),Row::Curvature,"the second bend turns on 8");
    let hairpin = [slide([40.,0.,0.]),turn([40.,4.,0.],[0.,0.,1.],PI,0.),slide([-40.,0.,0.])];
    held(&chain(&hairpin),[0.;3],3.,[0.,3.],80.+4.*PI);
    let closing = [slide([40.,0.,0.]),turn([40.,4.,0.],[0.,0.,1.],PI*1.2,0.),slide([-60.*(PI*0.2).cos(),-60.*(PI*0.2).sin(),0.])];
    assert_eq!(row(&closing,3.),Row::Return,"the last line crosses the first");
    let corner = chain(&[slide([20.,0.,0.]),slide([0.,20.,0.])]);
    match canal::tube(&corner,[0.;3],3.,"wall",[0.,2.]) {
        Ok(Some(tube)) => panic!("a corner built as {:?}",tube.spine),
        Ok(None) => panic!("a corner said to be a screw"),
        Err(_) => {}
    }
}
