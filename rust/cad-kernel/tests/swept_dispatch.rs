//! **A sweep's method is chosen by the kernel** (#721 F1c, `brep::swept::dispatch::sweep`): one
//! `sweep` reads the tool from its B-rep and the trajectory by its structure, asks the classes in
//! order and admits by the first that takes it. Built here in the kernel alone, with no drawing:
//! a sweep depends on the set, not on how it was written, so a drum built as a disc's prism and as
//! a rectangle's revolution is one tool to the dispatch, and a ball built as a sphere is the
//! canal's whatever carries it.
use cad_kernel::build::{disc,prism,revolve,sphere,Profile,ProfileEdge};
use cad_kernel::swept::admission::Sampling;
use cad_kernel::swept::cutter::Cutter;
use cad_kernel::swept::dispatch::{self,Admitted,Ask,Blank,Class,Refused,Sweep};
use cad_kernel::swept::subtraction::Names;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Motion,Screw,Trajectory};

type V = [f64;3];

/// A box blank (model units, a millimetre each), its least and greatest corner.
struct Boxed(V,V);

impl Blank for Boxed {
    fn inside(&self,p: V) -> bool { (0..3).all(|k| p[k] > self.0[k] && p[k] < self.1[k]) }
    fn extent(&self) -> Option<(V,V)> { Some((self.0,self.1)) }
    fn boxed(&self) -> Option<(V,V)> { Some((self.0,self.1)) }
}

/// The block x 8 to 12, y −3 to 3, z −1 to 1, which a tool 10 from z turned ±60° about it passes
/// wholly through.
const BLOCK: Boxed = Boxed([8.,-3.,-1.],[12.,3.,1.]);

/// The turn about z, a radian a unit of the roll.
fn turn() -> Trajectory { Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.}) }

/// The sweep of `tool` along `path` over ±60°, cut from `BLOCK` where it stands.
fn swept(tool: &Brep,path: &Trajectory) -> Result<Admitted,Refused> {
    let names = Names {sweep:"groove".into(),tool:"tool".into(),motion:"turn".into()};
    let s = Sweep {tool:Ok(tool),path,roll:[-60f64.to_radians(),60f64.to_radians()],mm:1.,names:&names,pocketed:false};
    dispatch::sweep(&s,&BLOCK,&Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6})
}

/// The region a planar subtraction's one slab sweeps: its loops' areas.
fn areas(a: &Admitted) -> Vec<f64> {
    let Class::Subtraction(found) = &a.class else { panic!("the planar subtraction class: {:?}",a.class) };
    found.slabs.iter().flat_map(|s| s.stations.iter().flat_map(|(_,r)| r.loops.iter().map(|l| l.area))).collect()
}

/// **A slab ends where the tool's section changes how it goes, cap or none** (#880): a mill 10 from
/// z of radius 1, chamfered at its foot from 0.5 over the half millimetre from z −0.6, swings
/// through the block. Its chamfer runs into its side with no cap between, so the block is split at
/// −0.6 and −0.1, the chamfer's slab drafted, and the region at each station is what a drum of the
/// mill's radius there sweeps.
#[test]
fn a_chamfered_mills_slabs_end_where_its_chamfer_does() {
    let mill = |outline: &[[f64;2]]| {
        let at = |[r,z]: [f64;2]| [10.+r,0.,z];
        let n = outline.len();
        let half = Profile {origin:[10.,0.,0.],normal:[0.,1.,0.],
            loops:vec![(0..n).map(|k| ProfileEdge::Line {a:at(outline[k]),b:at(outline[(k+1)%n])}).collect()],names:Vec::new()};
        swept(&revolve(&half,[10.,0.,0.],[0.,0.,1.],std::f64::consts::TAU).unwrap(),&turn()).unwrap()
    };
    let chamfered = mill(&[[0.,-0.6],[0.5,-0.6],[1.,-0.1],[1.,1.5],[0.,1.5]]);
    let Class::Subtraction(found) = &chamfered.class else { panic!("{:?}",chamfered.class) };
    let heights: Vec<[f64;2]> = found.slabs.iter().map(|s| s.heights).collect();
    assert_eq!(heights.len(),2,"{heights:?}");
    for (got,want) in heights.iter().flatten().zip([-0.6,-0.1,-0.1,1.]) { assert!((got-want).abs() < 1e-9,"{heights:?}"); }
    for (z,region) in found.slabs.iter().flat_map(|s| &s.stations) {
        let r = if *z < -0.1 { 0.5+(z+0.6) } else { 1. };
        let drum = areas(&mill(&[[0.,-2.],[r,-2.],[r,2.],[0.,2.]]));
        let got: Vec<f64> = region.loops.iter().map(|l| l.area).collect();
        assert_eq!(got.len(),drum.len(),"at {z}: {got:?} against {drum:?}");
        for (a,b) in got.iter().zip(&drum) { assert!((a-b).abs() <= 1e-5*b.abs(),"at {z}: {got:?} against {drum:?}"); }
    }
}

/// **`Brep::check` passes an edge standing off its face** (#993): a plate less the two cutters of a
/// mill with a chamfered foot, each cutter fitted on its own as the build does. Edges of the result
/// stand some 3e-5 off faces they bound while they state no tolerance: the cutters' two curves for the
/// rim they share at z −0.1 agree only at the places both were fitted through.
#[test]
fn check_reads_an_edge_between_the_places_it_was_fitted_through() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::geom::tolerance;
    use cad_kernel::swept::region::{lofted,profiles};
    use cad_kernel::topo::EdgeCurve;
    let plate = Boxed([-15.,-15.,-1.],[15.,15.,1.]);
    let names = Names {sweep:"groove".into(),tool:"tool".into(),motion:"turn".into()};
    let pi = std::f64::consts::PI;
    let at = |[r,z]: [f64;2]| [10.+r,0.,z];
    let outline = [[0.,-0.6],[0.5,-0.6],[1.,-0.1],[1.,1.5],[0.,1.5]];
    let half = Profile {origin:[10.,0.,0.],normal:[0.,1.,0.],
        loops:vec![(0..5).map(|k| ProfileEdge::Line {a:at(outline[k]),b:at(outline[(k+1)%5])}).collect()],names:Vec::new()};
    let mill = revolve(&half,[10.,0.,0.],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let s = Sweep {tool:Ok(&mill),path:&turn(),roll:[-pi,pi],mm:1.,names:&names,pocketed:false};
    let admitted = dispatch::sweep(&s,&plate,&Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6}).unwrap();
    let Class::Subtraction(found) = &admitted.class else { panic!("{:?}",admitted.class) };
    let mut left = prism(&disc([0.;3],[0.,0.,1.],15.),-1.,1.).unwrap();
    for slab in &found.slabs {
        let cutters = match slab.stations.as_slice() {
            [(_,region)] => profiles(region,1.,1e-4,"groove").unwrap().iter().map(|p| prism(p,slab.reach[0],slab.reach[1]).unwrap()).collect(),
            stations => lofted(stations,1.,1e-4,"groove").unwrap(),
        };
        for c in &cutters { left = combined(&left,c,Op::Cut,0.).unwrap(); }
    }
    let tol = tolerance(left.size());
    let mut off = Vec::new();
    for (i,f) in left.faces().iter().enumerate() { for u in f.loops.iter().flatten() {
        let e = &left[u.edge];
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let far = (0..=1000).map(|k| {
            let p = c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/1000.);
            cad_kernel::space::distance(f.surface.point(f.surface.inverse(p)),p)
        }).fold(0.,f64::max);
        if far > 8.*tol.max(e.tol()) { off.push(format!("{:?} states {:e}, stands {far:e} off face {i}, a {}",u.edge,e.tol(),f.surface.kind())); }
    } }
    let check = left.check(tol);
    eprintln!("tolerance {tol:e}, check {check:?}, off: {off:#?}");
    assert!(off.is_empty() || check.is_err(),"check passes, though {off:#?}");
}

/// **A drum is its set, however it was built**: radius 1 and 1 high, standing 10 from z, built as a
/// disc's prism and as a rectangle's revolution about its axis. Read from its B-rep each stands
/// along z, which the turn keeps every plane square to, so the planar subtraction class (asked
/// before the constant twist's rows) reads both, the region its disc sweeps through the block the
/// same to rounding.
#[test]
fn a_drum_drawn_two_ways_is_one_tool_to_the_dispatch() {
    let prismed = prism(&disc([10.,0.,-0.5],[0.,0.,1.],1.),0.,1.).unwrap();
    let corners = [[10.,0.,-0.5],[11.,0.,-0.5],[11.,0.,0.5],[10.,0.,0.5]];
    let rectangle = Profile {origin:[10.,0.,0.],normal:[0.,1.,0.],
        loops:vec![(0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect()],names:Vec::new()};
    let revolved = revolve(&rectangle,[10.,0.,0.],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let (a,b) = (swept(&prismed,&turn()).unwrap(),swept(&revolved,&turn()).unwrap());
    let (a,b) = (areas(&a),areas(&b));
    eprintln!("the prism's region {a:?}, the revolution's {b:?}");
    assert!(!a.is_empty() && a.len() == b.len(),"{a:?} against {b:?}");
    for (x,y) in a.iter().zip(&b) { assert!((x-y).abs() <= 1e-9*x.abs().max(1.),"{x} against {y}") }
}

/// **A ball is the canal's**: built as a sphere, carried by the turn, it sweeps its tube whatever
/// drew it; slid along z instead, its tube too.
#[test]
fn a_ball_is_the_canals_whatever_carries_it() {
    let ball = sphere([10.,0.,0.],[0.,0.,1.],0.5).unwrap();
    assert!(matches!(swept(&ball,&turn()).unwrap().class,Class::Canal(_)),"turned");
    let slide = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:std::f64::consts::TAU});
    assert!(matches!(swept(&ball,&slide).unwrap().class,Class::Canal(_)),"slid");
}

/// **What no class reads is refused by a typed row**: a tool the drawing has no B-rep of is refused
/// at T1 in the words the drawing gives, by the class its motion asks.
#[test]
fn a_tool_with_no_boundary_is_refused_at_t1() {
    let names = Names::default();
    let s = Sweep {tool:Err("`tool` builds no boundary to read"),path:&turn(),roll:[0.,1.],mm:1.,names:&names,pocketed:false};
    let r = dispatch::sweep(&s,&BLOCK,&Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6}).unwrap_err();
    assert_eq!((r.row,r.asked),(dispatch::Row::Tool,dispatch::Asked::ConstantTwist));
    assert!(matches!(&r.seen,dispatch::Seen::Words(m) if m.contains("no boundary")),"{:?}",r.seen);
}

/// **A prism with a hole is one prism** (#721 F1d, G9): a square bar 4 across with a square hole 2
/// across through it, read from its B-rep, is one prism standing alone to `Lone::read`, its cutter's
/// profile both loops — what its sides' sheets are sectioned by, and across its profile, where a
/// hole parts a section into chords (`Lone::sectioned_across`).
#[test]
fn a_prism_with_a_hole_is_one_prism() {
    use cad_kernel::swept::admission::Lone;
    use cad_kernel::swept::tool::Tool;
    let square = |h: f64| -> Vec<ProfileEdge> {
        let c = [[10.-h,-h,0.],[10.+h,-h,0.],[10.+h,h,0.],[10.-h,h,0.]];
        (0..4).map(|k| ProfileEdge::Line {a:c[k],b:c[(k+1)%4]}).collect()
    };
    let profile = Profile {origin:[10.,0.,0.],normal:[0.,0.,1.],loops:vec![square(2.),square(1.)],names:Vec::new()};
    let bar = prism(&profile,-1.,1.).unwrap();
    let tool = Tool::read(&bar,1.).unwrap();
    let lone = Lone::read(&bar,&tool,1.).expect("one prism");
    let (walks,extent,drafted) = lone.cutter().prism_walks().expect("a prism");
    assert_eq!((walks.len(),drafted),(2,false),"its outer loop and its hole, undrafted");
    assert!((extent[1]-extent[0]-2.).abs() < 1e-12,"{extent:?}");
    assert!(lone.sectioned_across());
}

/// A prism seen from a second turn has neither a constant twist
/// nor a meridian. The closed builder still has its ruled sheets.
/// Exercise the same admission used for drawings before construction.
#[test]
fn relative_turns_admit_a_polyhedron_to_the_closed_builder() {
    let tool = crate::brep::block([2.4,-0.6,1.4],[3.6,0.6,2.6]);
    let own = Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.25,advance:0.});
    let frame = Trajectory::Twist(Screw {origin:[0.,0.5,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let path = Trajectory::Relative {source:Box::new(own.clone()),observer:Box::new(frame)};
    let blank = Boxed([-6.;3],[6.;3]);
    let ask = Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6};
    let roll = [-5_f64.to_radians(),5_f64.to_radians()];
    let read = |path: &Trajectory| {
        let s = Sweep {tool:Ok(&tool),path,roll,mm:1.,names:&Names::default(),pocketed:false};
        dispatch::sweep(&s,&blank,&ask)
    };
    let Class::Closed(c) = read(&path).unwrap().class else { panic!("expected closed sweep") };
    let tol = cad_kernel::geom::tolerance(c.tool.size());
    let built = cad_kernel::sweeps::sweep(&c.tool,&c.path,c.roll,tol).unwrap().built().unwrap();
    built.check(tol).unwrap();
    crate::swept_closed::agrees_over(&built,&tool,&path,roll);

    // The blank contains the entire motion, including the end poses.
    // Its volume loss must equal the independently built whole sweep.
    let stock = cad_kernel::build::block(blank.0,blank.1).unwrap();
    let cut = cad_kernel::sweeps::cut_from(&stock,&c.tool,&c.path,c.roll,c.tool.size(),tol).unwrap();
    cut.check(tol).unwrap();
    let removed = cad_kernel::props::volume(&stock)-cad_kernel::props::volume(&cut);
    assert!((removed-cad_kernel::props::volume(&built)).abs() < 1e-6);

    // Two identical turns leave each face in its plane for the
    // entire interval. The new admission must not swallow this refusal.
    let still = Trajectory::Relative {source:Box::new(own.clone()),observer:Box::new(own)};
    assert!(read(&still).is_err());
}

/// The worm wheel's blank (brep-bench's): the disc of radius 32 about z from z = −6 to 6.
struct Disc;

impl Blank for Disc {
    fn inside(&self,p: V) -> bool { p[0].hypot(p[1]) < 32. && p[2].abs() < 6. }
    fn extent(&self) -> Option<(V,V)> { self.boxed() }
    fn boxed(&self) -> Option<(V,V)> { Some(([-32.,-32.,-6.],[32.,32.,6.])) }
}

/// **A thread under the motion a rack's to it is the closed class's, by its structure**
/// (`closed::reads_general`, `generated::admits`): brep-bench's worm, its faces a screw's sheets no
/// row reads (T1), turning about its own axis seen from its wheel's turn over thirty turns — a
/// roll after which both stand as they began — is admitted, nothing sampled, as the build takes it
/// first (`k2`'s rack's road). Over a roll that is no whole turn of the wheel the motion is no
/// rack's endless one, and the refusal of the class asked first stands: T1, the generating class's.
#[test]
fn a_thread_hobbing_its_wheel_is_admitted_by_its_structure() {
    let at = [0.,40.,0.];
    let (thread,path) = (crate::swept_generated::worm_thread(at,-20.,20.),crate::swept_generated::in_mesh(at));
    let names = Names {sweep:"hob".into(),tool:"thread".into(),motion:"mesh".into()};
    let read = |roll: [f64;2]| {
        let s = Sweep {tool:Ok(&thread),path:&path,roll,mm:1.,names:&names,pocketed:false};
        dispatch::sweep(&s,&Disc,&Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6})
    };
    let turns = |n: f64| [0.,n*std::f64::consts::TAU];
    let Class::Closed(c) = read(turns(30.)).unwrap().class else { panic!("the closed class") };
    assert!(c.path.screw().is_none() && c.first.is_none());
    assert_eq!(c.roll,turns(30.));
    let r = read(turns(25.)).unwrap_err();
    assert_eq!((r.row,r.asked),(dispatch::Row::Tool,dispatch::Asked::Generating));
    assert!(matches!(&r.seen,dispatch::Seen::Words(m) if m.contains("`thread` is read by its boundary")),"{:?}",r.seen);
}

/// **A round's end is no concave corner** (#904): a rack's tooth with its tip's corners rounded,
/// the rounds tangent to the tip and to the flanks, reads at each smooth joint as a convex corner
/// whose fan is empty, so a planar cut's sheet carries straight on over it; the sharp corners at
/// its root are convex, and a notch's are not.  Read as concave, a rounded rack cut nothing.
#[test]
fn a_smooth_joint_of_a_profile_is_a_convex_corner_with_no_fan() {
    use cad_kernel::geom::Frame;
    use cad_kernel::swept::admission::Lone;
    use cad_kernel::swept::tool::Tool;
    use std::f64::consts::PI;
    let convex = |edges: Vec<ProfileEdge>| {
        let origin = match edges[0] { ProfileEdge::Line {a,..} => a,_ => unreachable!() };
        let bar = prism(&Profile {origin,normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()},-1.,1.).unwrap();
        let tool = Tool::read(&bar,1.).unwrap();
        let lone = Lone::read(&bar,&tool,1.).expect("one prism");
        let loops = lone.cutter().profile(0.).unwrap();
        assert_eq!(loops.len(),1);
        loops[0].convex()
    };
    // the tooth: 4 wide at the root, its flanks at 30° to its middle, the tip's corners rounded 0.2
    let (r,lean) = (0.2,30f64.to_radians());
    let half = |x: f64| 2.-(x-10.)*lean.tan();
    // each round's centre stands `r` in from the tip and from the flank
    let (cx,cy) = (11.-r,half(11.-r)-r/lean.cos());
    let (on_flank,on_tip) = ([cx+r*lean.sin(),cy+r*lean.cos(),0.],[11.,cy,0.]);
    let down = |p: V| [p[0],-p[1],p[2]];
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    // (the arc about `c` a sixth of a turn on from the bearing `from`, the flank's normal to the tip's)
    let arc = |c: V,from: f64| ProfileEdge::Arc {frame:Frame::new(c,[0.,0.,1.],[from.cos(),from.sin(),0.]),r,span:Some([0.,PI/3.])};
    let (root,centre) = ([10.,2.,0.],[cx,cy,0.]);
    let tooth = convex(vec![line(root,down(root)),line(down(root),down(on_flank)),arc(down(centre),-PI/3.),
        line(down(on_tip),on_tip),arc(centre,0.),line(on_flank,root)]);
    assert_eq!(tooth,vec![true;6]);
    // a step cut in a square: one corner of its six turns the other way
    let step = [[10.,0.,0.],[12.,0.,0.],[12.,1.,0.],[11.,1.,0.],[11.,2.,0.],[10.,2.,0.]];
    let stepped = convex((0..6).map(|k| line(step[k],step[(k+1)%6])).collect());
    assert_eq!(stepped.iter().filter(|&&c| !c).count(),1,"{stepped:?}");
}

/// **A cut is one cut wherever it stands** (#668): a rack's tooth, module 1.5 at 20°, rolled past a
/// twenty-tooth blank, its flank's envelope turning back a hair past the root it undercuts, sweeps
/// the same region with the blank's centre at the world's origin, 40 from it either way along each
/// axis, and 2 000 out. The region's tolerances were taken from how far the tool stands from the
/// world's origin, so at 40 the turn back was kept, and the gear refused as folding on itself.
#[test]
fn a_racks_region_is_the_same_wherever_the_gear_stands() {
    use cad_kernel::swept::subtraction::Subtraction;
    let (r,m) = (15.,1.5);
    let lean = 20f64.to_radians().tan();
    let hw = std::f64::consts::PI*m/4.;
    let reach = f64::sqrt((r+m)*(r+m)-(r-1.25*m)*(r-1.25*m))+hw+1.5*m*lean;
    let region = |c: [f64;2]| -> Result<f64,String> {
        let tooth = [[-hw+1.25*m*lean,r-1.25*m],[hw-1.25*m*lean,r-1.25*m],[hw+1.5*m*lean,r+1.5*m],[-hw-1.5*m*lean,r+1.5*m]]
            .map(|p| [c[0]+p[0],c[1]+p[1],-1.]);
        let tool = prism(&Profile {origin:tooth[0],normal:[0.,0.,1.],loops:vec![crate::brep::poly(&tooth)],names:Vec::new()},0.,8.).unwrap();
        let o = [c[0],c[1],0.];
        let rack = Trajectory::Twist(Screw {origin:[c[0],c[1]+r,0.],axis:[-1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU*r});
        let blank = Trajectory::Twist(Screw {origin:o,axis:[0.,0.,1.],ratio:1.,advance:0.});
        let path = Trajectory::Relative {source:Box::new(rack),observer:Box::new(blank)};
        let names = Names {sweep:"space".into(),tool:"tooth".into(),motion:"rack".into()};
        let inside = |p: V| (p[0]-c[0]).hypot(p[1]-c[1]) < r+m && p[2] > 0. && p[2] < 6.;
        let found = Subtraction::read(&tool,&path,[-reach/r,reach/r],1.,names).map_err(|e| e.1)?
            .check(&[Motion::identity()],&inside,Some(([c[0]-r-m,c[1]-r-m,0.],[c[0]+r+m,c[1]+r+m,6.]))).map_err(|e| e.1)?;
        Ok(found.slabs.iter().flat_map(|s| s.stations.iter().flat_map(|(_,r)| r.loops.iter().map(|l| l.area))).sum())
    };
    let home = region([0.;2]).unwrap();
    assert!(home > 1.,"{home}");
    for c in [[40.,0.],[-40.,0.],[0.,40.],[0.,-40.],[15.,0.],[2000.,-700.]] {
        let there = region(c).unwrap_or_else(|e| panic!("at {c:?}: {e}"));
        assert!((there-home).abs() < 1e-6*home,"at {c:?}: {there} against {home}");
    }
}

/// **A face's piece read alone is the section's** (#699): the search for a second patch reads a
/// crossing between two stations on the one face it is on, the rest of the section unread
/// (`Cutter::sample_alone`), and it is the whole section's there to the last bit. A ring, a cone and a
/// cylinder end to end outside it, grooved by a cylinder about a line beside theirs: each half-plane through
/// the groove cuts it its own way, and the faces it leaves are met short, split in two or not at all.
#[test]
fn a_face_read_alone_is_its_piece_of_the_whole_section() {
    use cad_kernel::boolean::{combined,Op};
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let (p,q,r,s,t) = ([3.,0.,0.],[8.,0.,0.],[10.,0.,4.],[10.,0.,9.],[3.,0.,9.]);
    let edges = vec![line(p,q),line(q,r),line(r,s),line(s,t),line(t,p)];
    let body = revolve(&Profile {origin:p,normal:[0.,-1.,0.],loops:vec![edges],names:Vec::new()},[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let groove = prism(&disc([9.,0.,-1.],[0.,0.,1.],2.5),0.,7.).unwrap();
    let tool = combined(&body,&groove,Op::Cut,0.).unwrap();
    let cutter = Cutter::of_boundary(&tool).unwrap();
    let (n,mut alone,mut whole) = (90,0,0);
    let station = |k: f64| cutter.profile(k*std::f64::consts::TAU/n as f64).unwrap();
    for k in 0..n {
        let (before,after) = (station(k as f64+0.21),station(k as f64+1.21));
        let at = k as f64+0.58;
        let between = station(at);
        for (_,tag) in before.iter().flat_map(|l| l.starts()) { for f in [0.,0.3,1.] {
            let read = cutter.sample_alone(at*std::f64::consts::TAU/n as f64,tag,f,[&before,&after]);
            let Some(a) = read else { whole += 1; continue };
            let b = cutter.sample_of(&between,tag,f).expect("the whole section has the face");
            assert_eq!((a.position,a.normal),(b.position,b.normal),"station {at} face {tag} at {f}");
            alone += 1;
        } }
    }
    // (a corner's fan is read whole, and a face not at both stations)
    assert!(alone > 3*n*4 && whole > 0,"{alone} alone, {whole} whole");
}

/// **A path of slides and turns is taken as the build takes it** (#880): a pin standing square to
/// its path — along a line, round a quarter turn and along a line again — touches all along itself
/// at every instant, which the general motion's reading of its contact refuses, and each piece's
/// own reading takes in closed form. The slot it cuts 4 deep is the strip as wide as the pin along
/// the path, with half a disc at each end.
#[test]
fn a_pin_along_a_path_of_pieces_is_admitted_to_the_closed_builder() {
    use cad_kernel::trajectory::{Piece,Pose};
    use std::f64::consts::{FRAC_PI_2,PI,TAU};
    let pin = prism(&disc([0.,0.,-4.],[0.,0.,1.],3.),0.,6.).unwrap();
    let slide = |axis: V,far: f64| Screw {origin:[0.;3],axis,ratio:0.,advance:far*TAU};
    let turn = Screw {origin:[20.,15.,0.],axis:[0.,0.,1.],ratio:FRAC_PI_2,advance:0.};
    // each link's twist by the path's number, taken up where the one before it leaves the pin
    let first = slide([1.,0.,0.],20.);
    let second = first.pose(1.).then(turn.pose(-1.));
    let up = slide([0.,1.,0.],15.);
    let third = second.then(turn.pose(2.)).then(up.pose(-2.));
    let still = Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]};
    let pieces = [(first,still),(turn,second),(up,third)].into_iter().enumerate().map(|(k,(twist,at))|
        Piece {over:[k as f64,k as f64+1.],path:Trajectory::Placed {twist,at}}).collect();
    let path = Trajectory::pieces(pieces,1e-9,50.).unwrap();
    let blank = Boxed([-6.,-6.,-8.],[42.,36.,0.]);
    let ask = Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6};
    let s = Sweep {tool:Ok(&pin),path:&path,roll:[0.,3.],mm:1.,names:&Names::default(),pocketed:false};
    let Class::Closed(c) = dispatch::sweep(&s,&blank,&ask).unwrap().class else { panic!("the closed class") };
    let stock = cad_kernel::build::block(blank.0,blank.1).unwrap();
    let tol = cad_kernel::geom::tolerance(stock.size());
    let cut = cad_kernel::sweeps::cut_from(&stock,&c.tool,&c.path,c.roll,2e-3,tol).unwrap();
    cut.check(tol).unwrap();
    let removed = cad_kernel::props::volume(&stock)-cad_kernel::props::volume(&cut);
    let want = 4.*(6.*(35.+7.5*PI)+9.*PI);
    assert!((removed-want).abs() < 1e-9*want,"{removed} against {want}");
}

/// A frame along the cubic with the poles `control`, in the plane z = 0, over its own number.
fn along(control: [[f64;2];4]) -> (cad_kernel::nurbs::BSpline,Trajectory) {
    let poles = control.iter().map(|p| [p[0],p[1],0.]).collect();
    let curve = cad_kernel::nurbs::BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles).unwrap();
    let path = Trajectory::General(std::sync::Arc::new(cad_kernel::trajectory::Along::new(curve.clone()).unwrap()));
    (curve,path)
}

/// A spline nowhere tighter than the tools here, turning one way and then the other.
const GENTLE: [[f64;2];4] = [[0.,0.],[14.,10.],[24.,6.],[35.,30.]];
/// One turning back on itself tighter than they are.
const TIGHT: [[f64;2];4] = [[0.,0.],[26.,2.],[26.,6.],[0.,10.]];
/// One crossing itself.
const LOOPED: [[f64;2];4] = [[0.,0.],[60.,30.],[-20.,30.],[35.,0.]];

/// What `tool`, standing 4 deep in a block about the path and through its top, takes from it: asked
/// of the dispatch as a drawing asks, admitted to the closed class, built and cut.
fn removed(tool: &Brep,path: &Trajectory) -> f64 {
    let blank = Boxed([-12.,-12.,-8.],[48.,42.,0.]);
    let ask = Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6};
    let s = Sweep {tool:Ok(tool),path,roll:[0.,1.],mm:1.,names:&Names::default(),pocketed:false};
    let admitted = dispatch::sweep(&s,&blank,&ask).unwrap_or_else(|r| panic!("{r:?}"));
    let Class::Closed(c) = admitted.class else { panic!("the closed class") };
    let stock = cad_kernel::build::block(blank.0,blank.1).unwrap();
    let tol = cad_kernel::geom::tolerance(stock.size());
    let cut = cad_kernel::sweeps::cut_from(&stock,&c.tool,&c.path,c.roll,2e-3,tol).unwrap();
    cut.check(tol).unwrap();
    cad_kernel::props::volume(&stock)-cad_kernel::props::volume(&cut)
}

/// The area within `r` of `curve`, read line by line apart from the kernel: on each line the union
/// of the chords of the discs about `poses` points of it.
fn strip_by_lines(curve: &cad_kernel::nurbs::BSpline,r: f64,poses: usize,[y0,y1]: [f64;2],lines: usize) -> f64 {
    let at: Vec<V> = (0..=poses).map(|k| curve.point(k as f64/poses as f64)).collect();
    let ys: Vec<f64> = (0..lines).map(|k| y0+(y1-y0)*(k as f64+0.5)/lines as f64).collect();
    cad_kernel::util::par::map(&ys,|&y| {
        let mut spans: Vec<[f64;2]> = at.iter().filter(|p| (p[1]-y).abs() < r).map(|p| {
            let w = (r*r-(p[1]-y)*(p[1]-y)).sqrt();
            [p[0]-w,p[0]+w]
        }).collect();
        spans.sort_by(|a,b| a[0].total_cmp(&b[0]));
        let (mut total,mut end) = (0.,f64::NEG_INFINITY);
        for [a,b] in spans { if b > end { total += b-a.max(end); end = b } }
        total
    }).iter().sum::<f64>()*(y1-y0)/lines as f64
}

/// How long `curve` is, by Simpson's rule on its speed.
fn length_of(curve: &cad_kernel::nurbs::BSpline) -> f64 {
    let n = 4000;
    (0..=n).map(|k| {
        let d = curve.d1(k as f64/n as f64).1;
        d[0].hypot(d[1])*if k == 0 || k == n { 1. } else if k%2 == 1 { 4. } else { 2. }
    }).sum::<f64>()/(3*n) as f64
}

/// **A pin standing in the block at both ends of a spline is swept closed** (#880 T6): the planar
/// subtraction, which bounds nothing by an end pose, refuses it (Q3), and the closed class takes it
/// by the plane its frame keeps. Held to the strip as wide as the pin with half a disc at each end
/// where the spline is gentle; and there, where the pin's track folds over itself and where the path
/// crosses itself, to the area read line by line.
#[test]
fn a_pin_along_a_spline_is_admitted_to_the_closed_builder() {
    use std::f64::consts::PI;
    let pin = prism(&disc([0.,0.,-4.],[0.,0.,1.],3.),0.,6.).unwrap();
    for (name,control) in [("gentle",GENTLE),("tight",TIGHT),("looped",LOOPED)] {
        let (curve,path) = along(control);
        let v = removed(&pin,&path);
        let read = 4.*strip_by_lines(&curve,3.,20000,[-4.,34.],20000);
        eprintln!("{name}: {v:.9}, read line by line {read:.9}");
        assert!((v/read-1.).abs() < 2e-6,"{name}: {v} against {read}");
        if name == "gentle" {
            let want = 4.*(6.*length_of(&curve)+9.*PI);
            assert!((v/want-1.).abs() < 1e-8,"{name}: {v} against {want}");
        }
    }
}

/// **A square bar along a spline is swept closed too**, its sides along the path and askew to it.
/// Where the gentle spline turns from one way to the other the bar moves without turning for an
/// instant, an edge lying along its motion: the hairs of that edge and the next kept at the corner
/// between them once joined into a loop of no length, which refused the region.
#[test]
fn a_bar_along_a_spline_is_admitted_to_the_closed_builder() {
    let paths = [("gentle",GENTLE,0.),("gentle, askew",GENTLE,0.4),("tight",TIGHT,0.),("looped",LOOPED,0.)];
    for (name,control,askew) in paths {
        // (the frame carries the bar from where it is drawn, at the path's start)
        let (sn,cs) = f64::sin_cos(askew-(control[1][1]-control[0][1]).atan2(control[1][0]-control[0][0]));
        let corners = [[-2.,-3.],[2.,-3.],[2.,3.],[-2.,3.]].map(|[x,y]: [f64;2]| [cs*x+sn*y,cs*y-sn*x]);
        let bar = prism(&Profile {origin:[0.,0.,-4.],normal:[0.,0.,1.],names:Vec::new(),
            loops:vec![crate::brep::poly(&corners.map(|[x,y]| [x,y,-4.]))]},0.,6.).unwrap();
        let (curve,path) = along(control);
        let v = removed(&bar,&path);
        let heading = |t: f64| { let d = curve.d1(t).1; d[1].atan2(d[0]) };
        let pose = |t: f64| {
            let (x,(s,c)) = (curve.point(t),(heading(t)-heading(0.)).sin_cos());
            ([[c,-s],[s,c]],[x[0],x[1]])
        };
        let read = 4.*crate::swept_planar_solid::area_by_lines(&corners,&pose,[0.,1.],4000,[-6.,36.],8000);
        eprintln!("{name}: {v:.9}, read line by line {read:.9}");
        assert!((v/read-1.).abs() < 5e-6,"{name}: {v} against {read}");
    }
}

/// **A turned cutter standing up from the plane its frame keeps** is taken as a pin is, whatever its
/// side: a cone's, and a bull nose's, which the generating class refuses for its motion (M1) before
/// it asks anything of the tool. Each height's strip is the path's with the radius there.
#[test]
fn a_turned_cutter_along_a_spline_is_admitted_to_the_closed_builder() {
    use std::f64::consts::{FRAC_PI_2,PI};
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let cutter = |edges: Vec<ProfileEdge>| revolve(&Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![edges],names:Vec::new()},
        [0.;3],[0.,0.,1.],2.*PI).unwrap();
    let (foot,top) = ([0.,0.,-4.],[0.,0.,2.]);
    let cone = cutter(vec![line(foot,[2.,0.,-4.]),line([2.,0.,-4.],[3.,0.,2.]),line([3.,0.,2.],top),line(top,foot)]);
    // (a quarter of a circle of radius 1 about (2, −3), from its foot round to its side)
    let round = cad_kernel::geom::Frame {o:[2.,0.,-3.],x:[0.,0.,-1.],y:[1.,0.,0.],z:[0.,-1.,0.]};
    let bull = cutter(vec![line(foot,[2.,0.,-4.]),ProfileEdge::Arc {frame:round,r:1.,span:Some([0.,FRAC_PI_2])},
        line([3.,0.,-3.],[3.,0.,2.]),line([3.,0.,2.],top),line(top,foot)]);
    let (curve,path) = along(GENTLE);
    let l = length_of(&curve);
    // ∫ 2ρl + πρ² over the depth: the cone's radius 2 + h/6 for 4; the nose's 2 + √(1 − (1 − h)²)
    // for 1, and 3 for the 3 above it
    let cone_cut = 2.*l*(8.+8./6.)+PI*(16.+4.*8./6.+64./108.);
    let nose = 2.*l*(2.+PI/4.)+PI*(4.+PI+2./3.);
    for (name,tool,want) in [("cone",cone,cone_cut),("bull nose",bull,nose+3.*(6.*l+9.*PI))] {
        let v = removed(&tool,&path);
        eprintln!("{name}: {v:.9} against {want:.9}");
        assert!((v/want-1.).abs() < 1e-7,"{name}: {v} against {want}");
    }
}

/// **A path all but coming to a stop is refused by name**: this spline doubles back so sharply that
/// its frame turns faster than the region's keeping test can bound a point's way under, and the pin's
/// sweep, admitted, is refused saying where, never built short.
#[test]
fn a_pin_along_a_spline_all_but_cusped_is_refused_by_name() {
    let pin = prism(&disc([0.,0.,-4.],[0.,0.,1.],2.),0.,6.).unwrap();
    let (_,path) = along([[0.,0.],[28.,12.],[17.,0.5],[3.,12.]]);
    let e = cad_kernel::swept::closed::closed(&pin,&path,[0.,1.],2e-3,1e-6).unwrap_err();
    assert!(format!("{e:?}").contains("reaches past the box held about every pose of it"),"{e:?}");
}
