//! **One reading a surface, its corners partway along it** (#721 F1d): the faces a Boolean cuts
//! from one surface of revolution are read once, over the span of its meridian they reach
//! (`read::once_a_surface`), and a face over part of a turn beside a face of revolution about the
//! same axis is read about it, whatever its loop (`Tool::read`): a part-cylinder's kind is no
//! longer its loop's. The walk reads a corner partway along a face's meridian where the face goes no
//! further at the walk's point, and crosses it there (`constant_twist`'s partway corners). Held
//! here in the kernel alone: a drum with a window ground down through its side by a quarter-turn
//! groove, turned about a line square to its axis, its characteristic run up its side, across the
//! window's floor and up its back wall; and partial revolutions, their sides read about their axes
//! with their rounds, walked as the whole revolutions are.
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::build::{revolve,Profile,ProfileEdge};
use cad_kernel::swept::admission::{check_screw,Generating,Sampling};
use cad_kernel::swept::constant_twist::Characteristic;
use cad_kernel::swept::tool::{Tool,ToolSurface};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::segment_distance;
use std::f64::consts::{PI,TAU};

use crate::common::near;

type V = [f64;3];

/// The rectangle from radius `r0` to `r1` and height `z0` to `z1` in the half-plane `angle` radians
/// round z from +x, turned about z through `sweep`.
fn turned(r0: f64,r1: f64,z0: f64,z1: f64,angle: f64,sweep: f64) -> Brep {
    let (s,c) = angle.sin_cos();
    let at = |r: f64,z: f64| -> V { [r*c,r*s,z] };
    let corners = [at(r0,z0),at(r1,z0),at(r1,z1),at(r0,z1)];
    let profile = Profile {origin:at(r0,z0),normal:[-s,c,0.],
        loops:vec![(0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect()],names:Vec::new()};
    revolve(&profile,[0.;3],[0.,0.,1.],sweep).unwrap()
}

/// A drum of radius 2 standing 8 high on z, a window ground down through its side and its top to
/// height 3, a quarter of a turn about +x, down to radius 1.5.
fn windowed() -> Brep {
    let drum = turned(0.,2.,0.,8.,0.,std::f64::consts::TAU);
    let groove = turned(1.5,3.,3.,9.,-std::f64::consts::FRAC_PI_4,std::f64::consts::FRAC_PI_2);
    boolean(&drum,&groove,Op::Cut,1e-9).unwrap()
}

/// The turn about the line along x through (0, 0, 28), above the drum, a radian a unit of the roll.
/// (Its axis meets the drum's, so a ring whose normals pass through where they meet is in contact
/// all round, #684 X: none lies on the faces and corners the blank is reached by.)
fn turn() -> Screw { Screw {origin:[0.,0.,28.],axis:[1.,0.,0.],ratio:1.,advance:0.} }

/// The blank: x 0.5 to 3, and from 21 to 27 below the turn's axis, 0.1 to 0.4 radians round it
/// ahead of the drum, which the turn carries the drum's side at +x through between heights 1 and 7.
fn inside(p: V) -> bool {
    let (y,z) = (p[1],28.-p[2]);
    let (r,psi) = (y.hypot(z),y.atan2(z));
    p[0] > 0.5 && p[0] < 3. && r > 21. && r < 27. && psi > 0.1 && psi < 0.4
}

/// The characteristic the turn's normals make on the drum where it reaches the blank: in the
/// half-plane y = 0 at +x, up the side to the window, across its floor and up its back wall: the
/// distance from `p` to that path.
fn off(p: V) -> f64 {
    let path: [V;4] = [[2.,0.,0.],[2.,0.,3.],[1.5,0.,3.],[1.5,0.,8.]];
    path.windows(2).map(|w| segment_distance(p,w[0],w[1])).fold(f64::INFINITY,f64::min)
}

/// **The drum's side is read once, its window's floor and back wall about its axis**: one face of
/// revolution the side, whole round over its height; the window's floor a flat and its back wall a
/// part-cylinder, each read as a revolution about z although its loop is a strip's; the corner
/// where the floor meets the side partway along the side's meridian, at height 3, and where the
/// back wall meets the top partway along the top's.
#[test]
fn a_windowed_drum_is_read_a_surface_at_a_time() {
    let tool = Tool::read(&windowed(),1.).unwrap();
    let revolved: Vec<_> = tool.faces.iter().filter_map(|f| match f { ToolSurface::Revolved(s) => Some(s),_ => None }).collect();
    let sides: Vec<_> = revolved.iter().filter(|s| s.at(0.5,0.).is_ok_and(|p| (p.position[0].hypot(p.position[1])-2.).abs() < 1e-9)
        && s.flat().is_none()).collect();
    assert_eq!(sides.len(),1,"the drum's side read once: {:?}",tool.faces.iter().map(|f| f.name()).collect::<Vec<_>>());
    let back = revolved.iter().filter(|s| s.at(0.5,0.).is_ok_and(|p| (p.position[0].hypot(p.position[1])-1.5).abs() < 1e-9)).count();
    assert_eq!(back,1,"the window's back wall a revolution about z");
    // each corner partway along a face, where on that face it lies
    let partway: Vec<V> = tool.edges.iter().flat_map(|e| (0..2).filter(|&s| e.ends[s] > 0. && e.ends[s] < 1.)
        .filter_map(|s| tool.faces[e.patches[s]].at(e.ends[s],0.).ok()).map(|p| p.position).collect::<Vec<_>>()).collect();
    eprintln!("corners partway: {partway:?}");
    let ring = |p: V| [p[0].hypot(p[1]),p[2]];
    assert!(partway.iter().any(|&p| (ring(p)[0]-2.).abs() < 1e-9 && (ring(p)[1]-3.).abs() < 1e-9),"the floor's corner: {partway:?}");
    assert!(partway.iter().any(|&p| (ring(p)[0]-1.5).abs() < 1e-9 && (ring(p)[1]-8.).abs() < 1e-9),"the back wall's top: {partway:?}");
}

/// **The walk crosses a corner partway along a face**: the windowed drum turned through the blank,
/// its characteristic walked up its side to the window's floor, where the side goes no further at
/// the walk's point (`Walker::partway`), across the floor and up the back wall out of the blank:
/// every node on that path, and the path walked through the window.
#[test]
fn the_walk_crosses_a_corner_partway_along_a_face() {
    let tool = Tool::read(&windowed(),1.).unwrap();
    let path = Trajectory::Twist(turn());
    let sweep = Generating {tool:&tool,path:&path,roll:[0.,0.5],whole:false,mm:1.};
    let walked: Characteristic = check_screw(&sweep,&inside,&|_,_| None,None,&Sampling::default(),None)
        .unwrap_or_else(|e| panic!("the walk: {e:?}")).0;
    let worst = walked.nodes.iter().map(|n| off(n.position)).fold(0.,f64::max);
    let lowest = walked.nodes.iter().map(|n| n.position[2]).fold(f64::INFINITY,f64::min);
    let highest = walked.nodes.iter().map(|n| n.position[2]).fold(f64::NEG_INFINITY,f64::max);
    let back = walked.nodes.iter().filter(|n| (n.position[0]-1.5).abs() < 1e-9 && n.position[2] > 3.5 && n.position[2] < 6.5).count();
    eprintln!("{} nodes from height {lowest:.3} to {highest:.3}, {worst:.2e} off the path, {back} up the back wall",walked.nodes.len());
    assert!(worst <= 1e-9,"a node {worst:.2e} off the characteristic's path");
    assert!(lowest < 1. && highest > 7.,"walked through the blank's heights: {lowest} to {highest}");
    assert!(back > 0,"walked up the window's back wall");
}

/// **A partial revolution is read a surface of revolution at a time, and its ends hold no
/// contact**: the bull-nosed drum (`swept_charts::drum`) turned three quarters of a turn, the
/// quarter it leaves out about +z, pushed up through the plate. Its rounds can be read only as
/// revolutions, and its side, which shares their rings, is read about the same axis with them
/// (`Tool::read`): no strip meets a face of revolution at a ring. Its ends are planes through its
/// axis that pass through the plate, but the push's normals never lie in them, so they hold no
/// characteristic and are no refusal (T1, #721 F1d). Its characteristic is
/// the whole drum's: the push's silhouette lies in what the three quarters keep.
#[test]
fn a_partial_revolution_is_walked_as_its_whole_turn() {
    use crate::swept_charts::{alike,drum,drum_turned,push,Plate};
    use cad_kernel::swept::dispatch::Blank;
    let quarters = Tool::read(&drum_turned(std::f64::consts::FRAC_PI_4,1.5*std::f64::consts::PI),1.).unwrap();
    let kinds: Vec<&str> = quarters.faces.iter().map(|f| match f { ToolSurface::Revolved(_) => "revolved",ToolSurface::Extruded(_) => "strip",
        ToolSurface::Cap(_) => "cap" }).collect();
    eprintln!("three quarters read as {kinds:?}");
    assert!(!kinds.contains(&"strip") && kinds.contains(&"cap"),"its side a revolution, its ends caps");
    // the push up through the plate, walked
    let path = push();
    let screw = path.screw().expect("the push is a slide");
    let walk = |tool: &Tool| {
        let sweep = Generating {tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        let extent = Plate.extent().map(|(lo,hi)| screw.extent(lo,hi,cad_kernel::trajectory::Motion::identity()));
        check_screw(&sweep,&|p| Plate.inside(p),&|_,_| None,extent,&Sampling::default(),None).unwrap_or_else(|e| panic!("the walk: {e:?}")).0
    };
    alike("three quarters",&walk(&Tool::read(&drum(0.),1.).unwrap()),&walk(&quarters));
}

/// A barrel along x of radius 2 about (0, 0, −6), its side from 7 to 13, its ends balls of radius
/// √8 about x = 9 and 11 meeting its side at a sharp corner, its profile laid in the half-plane `angle`
/// radians round x from +z and turned through `sweep`.
fn barrel(angle: f64,sweep: f64) -> Brep {
    let (s,c) = angle.sin_cos();
    let d = [0.,-s,c];
    let at = |a: f64,r: f64| -> V { [a,r*d[1],-6.+r*d[2]] };
    let normal = [0.,-d[2],d[1]];
    let big = 8f64.sqrt();
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    // a ball's meridian about (x, 0) from the axis to the side, `out` the way along x it bulges
    let ball = |x: f64,out: f64| { let tip = (2./big).asin(); ProfileEdge::Arc {frame:cad_kernel::geom::Frame::new(at(x,0.),normal,
        [out,0.,0.]),r:big,span:Some(if out > 0. { [0.,tip] } else { [-tip,0.] })} };
    let profile = Profile {origin:at(10.,0.),normal,loops:vec![vec![line(at(9.-big,0.),at(11.+big,0.)),ball(11.,1.),
        line(at(13.,2.),at(7.,2.)),ball(9.,-1.)]],names:Vec::new()};
    revolve(&profile,[0.,0.,-6.],[1.,0.,0.],sweep).unwrap()
}

/// **A corner where the faces' points part is walked round its fan, on a partial revolution too**:
/// the barrel slid up and a little along x, so on its side the characteristic lies along y and on
/// its ball where `n·v` turns it below, the two parting at the sharp corner between them, which
/// the walk runs round on the corner's fan (`Piece::Corner`). Turned three quarters of a turn, the
/// quarter it leaves out about +z, the side and the balls are read as revolutions about its axis
/// (before, the side was a strip meeting the balls' rings, and the walk ended there); the blank,
/// reached by the side's +y half toward the right ball, lies in what the three quarters keep, so
/// the walk is the whole barrel's.
#[test]
fn a_corner_where_the_points_part_is_walked_round_on_a_partial_revolution() {
    use crate::swept_charts::alike;
    let a = 0.3_f64;
    let k = 1./(1.+a*a).sqrt();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[a*k,0.,k],ratio:0.,advance:16.});
    let blank = |p: V| p[0] > 16. && p[0] < 30. && p[1] > 0.5 && p[1] < 5. && p[2] > 0. && p[2] < 4.;
    let walk = |tool: &Brep| {
        let tool = Tool::read(tool,1.).unwrap();
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        check_screw(&sweep,&blank,&|_,_| None,None,&Sampling::default(),None).unwrap_or_else(|e| panic!("the walk: {e:?}")).0
    };
    let whole = walk(&barrel(0.,std::f64::consts::TAU));
    eprintln!("the whole barrel's fans {:?}",whole.fans());
    assert!(!whole.fans().is_empty(),"the walk runs round a corner's fan");
    alike("three quarters",&whole,&walk(&barrel(std::f64::consts::FRAC_PI_4,1.5*std::f64::consts::PI)));
}

/// **The bull-nose mill swung partway into the ring, its meridian turned from beside its foot**
/// (#942 F3's gate; brep-bench's `swept/bull-nose-swung-partway-into-ring-sector`):
/// `stopped_bullnose.sv`'s mill and turn, built as the bench builds it — its meridian in the
/// half-plane `y = 0` turned once about its own axis.
/// - The round meets the flat bottom tangentially, so the round touches the bottom's plane all along
///   the circle they share, and every curve on the round reaching that circle touches the plane
///   there.
/// - The round's meeting with itself at the other pose is such a curve, ending on that circle where
///   the sector's three surfaces meet. Read against the circle's plane, it is a double root no
///   search proves ("where a traced … meets a plane was not proved").
/// - It was read against the circle's cylinder instead, which crosses the round square; it is now
///   read as the circle against the trace's two tori, in closed form (`query::crossings_in`): the
///   circle lies in the one and touches the other, a run the closed form's Taylor model proves —
///   on the plane, beside the tori's tangency, the search read some sixty thousand boxes a trace.
///
/// The ring loses the closed form of `the_bull_nose_turned_partway_stops_inside_the_ring`, to 1e-9.
#[test]
fn the_bull_nose_swung_partway_its_meridian_beside_its_foot_stops_inside_the_ring() {
    use cad_kernel::build::{revolve,Profile,ProfileEdge};
    use cad_kernel::geom::Frame;
    use cad_kernel::trajectory::{Screw,Trajectory};
    let up = [0.,0.,1.];
    let section = Profile {origin:[8.,0.,-1.],normal:[0.,1.,0.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a:[8.,0.,-1.],b:[12.,0.,-1.]},ProfileEdge::Line {a:[12.,0.,-1.],b:[12.,0.,1.]},
        ProfileEdge::Line {a:[12.,0.,1.],b:[8.,0.,1.]},ProfileEdge::Line {a:[8.,0.,1.],b:[8.,0.,-1.]}]]};
    let ring = revolve(&section,[0.;3],up,PI/3.).unwrap();
    let foot = [10.,0.,-0.5];
    let at = |x: f64,z: f64| [foot[0]+x,0.,foot[2]+z];
    let corner = Frame::new(at(0.7,0.3),[0.,-1.,0.],[1.,0.,0.]);
    let meridian = Profile {origin:foot,normal:[0.,1.,0.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a:at(0.,0.),b:at(0.7,0.)},ProfileEdge::Arc {frame:corner,r:0.3,span:Some([-PI/2.,0.])},
        ProfileEdge::Line {a:at(1.,0.3),b:at(1.,1.)},ProfileEdge::Line {a:at(1.,1.),b:at(0.,1.)},ProfileEdge::Line {a:at(0.,1.),b:at(0.,0.)}]]};
    let mill = revolve(&meridian,foot,up,TAU).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:up,ratio:1.,advance:0.});
    let tol = cad_kernel::geom::tolerance(ring.size().max(mill.size()));
    let cut = cad_kernel::graph::cut_from(&ring,&mill,&path,[-140f64.to_radians(),30f64.to_radians()],0.002,tol)
        .unwrap_or_else(|why| panic!("the mill's sweep not built: {why:?}"));
    let (d,big,c,h) = (10.,1.,0.3,1.);
    let rz = (big-c)*c+PI*c*c/4.+big*(h-c);
    let r2z = (big-c)*(big-c)*c+(big-c)*PI*c*c/2.+2.*c*c*c/3.+big*big*(h-c);
    near(cad_kernel::props::volume(&cut),PI/3.*80.-(PI*d/3.*rz+PI/2.*r2z),1e-9);
}

/// **S3 is read at a node from the face it stands on, not from the nodes beside it** (#1119,
/// `Piece::edgewise`): a unit ball screwed past, its contact the great circle square to its centre's
/// velocity, so the angle between that circle and each of its points' velocity is known; the least
/// of it over the reach is the walk's `least_factor` to the rounding, however far apart its rings —
/// off a tangent taken across two nodes it was right to the square of their spacing only.
#[test]
fn a_nodes_angle_to_the_motion_is_its_faces_own() {
    use cad_kernel::util::space::{cross,dot,norm,unit};
    let ball = cad_kernel::build::sphere([0.;3],[0.,0.,1.],1.).unwrap();
    let tool = Tool::read(&ball,1.).unwrap();
    // a turn about the line x = −4, rising 3 a radian: the centre's velocity (0, 4, 3)
    let screw = Screw {origin:[-4.,0.,0.],axis:[0.,0.,1.],ratio:1.,advance:3.*TAU};
    let path = Trajectory::Twist(screw);
    // the blank past radius 4.75 from the axis, where the circle's one side reaches
    let inside = |p: V| { let r = (p[0]+4.).hypot(p[1]); r > 4.75 && r < 6. && p[2] > 4. && p[2] < 5. };
    for rows in [30,100] {
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,PI],whole:false,mm:1.};
        let options = Sampling {rows,..Sampling::default()};
        let walked: Characteristic = check_screw(&sweep,&inside,&|_,_| None,None,&options,None).unwrap_or_else(|e| panic!("the walk: {e:?}")).0;
        let way = unit(screw.velocity([0.;3]));
        let [first,last] = walked.reach;
        let nodes = &walked.nodes[first.max(1)..=last.min(walked.nodes.len()-2)];
        let least = nodes.iter().map(|n| {
            assert!(dot(n.position,way).abs() < 1e-9 && (norm(n.position)-1.).abs() < 1e-9,"a node off the circle: {:?}",n.position);
            let (t,v) = (cross(way,n.position),screw.velocity(n.position));
            norm(cross(t,v))/(norm(t)*norm(v))
        }).fold(f64::INFINITY,f64::min);
        eprintln!("{rows} rows: {} nodes, {} against {least}",nodes.len(),walked.least_factor);
        assert!((walked.least_factor-least).abs() <= 1e-12,"{rows} rows: {} against {least}",walked.least_factor);
    }
}
