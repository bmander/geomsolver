//! **A sweep does not depend on where a chart starts** (#721 F1d): a face of revolution's chart
//! starts somewhere round its turn, and nothing the sweep reads may depend on where. A tool is read
//! from its B-rep (`Tool::read`) with each revolution's chart starting where its own surface's
//! frame does, not in a half-plane shared by every face about its axis; its corners are probed
//! with the second face at the first's half-plane (`Tool::corner`), faces of one surface are told
//! by their meridians about one axis (`read::once_a_surface`), and the walk crosses from face to
//! face by position. Held here in the kernel alone: one tool drawn with its profile in two
//! half-planes, so its B-rep's charts start in each, and its characteristic walked by the dispatch
//! held to one curve; and the reading's charts started further round again
//! (`RevolvedSurface::started`), the walk the same.
use cad_kernel::build::{revolve,Profile,ProfileEdge};
use cad_kernel::geom::Frame;
use cad_kernel::swept::admission::{check_screw,Generating,Sampling};
use cad_kernel::swept::constant_twist::Characteristic;
use cad_kernel::swept::dispatch::{self,Ask,Blank,Class};
use cad_kernel::swept::subtraction::Names;
use cad_kernel::swept::tool::{Tool,ToolSurface};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Motion,Screw,Trajectory};

type V = [f64;3];

/// The least a one-Lipschitz field may be on a segment, by its ends alone.
fn over(field: &dyn Fn(V) -> f64,p: V,q: V) -> f64 { 0.5*(field(p)+field(q)-(0..3).map(|k| (p[k]-q[k]).powi(2)).sum::<f64>().sqrt()) }

/// The plate x −10 to 10, y −5 to 5, z 0 to 4.
pub(crate) struct Plate;

impl Blank for Plate {
    fn inside(&self,p: V) -> bool { p[0].abs() < 10. && p[1].abs() < 5. && p[2] > 0. && p[2] < 4. }
    fn extent(&self) -> Option<(V,V)> { Some(([-10.,-5.,0.],[10.,5.,4.])) }
    fn boxed(&self) -> Option<(V,V)> { self.extent() }
}

/// A drum of radius 2 lying along x, 8 long about (0, 0, −6), its flat ends rounded into its side
/// by quarter rounds of radius 0.5 (`closed_characteristics::bull_nosed_punch`'s), its profile laid
/// in the half-plane `angle` radians round x from +z.
pub(crate) fn drum(angle: f64) -> Brep { drum_turned(angle,std::f64::consts::TAU) }

/// `drum`'s profile laid `angle` round, turned through `sweep` from there.
pub(crate) fn drum_turned(angle: f64,sweep: f64) -> Brep {
    let (s,c) = angle.sin_cos();
    let d = [0.,-s,c];
    let at = |a: f64,r: f64| -> V { [a,r*d[1],-6.+r*d[2]] };
    let normal = [0.,-d[2],d[1]];
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    // a quarter round about (a, 1.5) from the flat end's to the side's, `x` out along the axis
    let round = |a: f64,out: f64| ProfileEdge::Arc {frame:Frame::new(at(a,1.5),normal,[out,0.,0.]),r:0.5,
        span:Some(if out > 0. { [0.,std::f64::consts::FRAC_PI_2] } else { [-std::f64::consts::FRAC_PI_2,0.] })};
    let profile = Profile {origin:at(0.,0.),normal,loops:vec![vec![line(at(-4.,0.),at(-4.,1.5)),round(-3.5,-1.),
        line(at(-3.5,2.),at(3.5,2.)),round(3.5,1.),line(at(4.,1.5),at(4.,0.)),line(at(4.,0.),at(-4.,0.))]],names:Vec::new()};
    revolve(&profile,[0.,0.,-6.],[1.,0.,0.],sweep).unwrap()
}

/// The push up along z, 16 over a turn of the roll.
pub(crate) fn push() -> Trajectory { Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:16.}) }

/// The drum's characteristic as the dispatch walks it, pushed through the plate.
fn dispatched(tool: &Brep) -> Characteristic {
    let names = Names {sweep:"slot".into(),tool:"drum".into(),motion:"push".into()};
    let path = push();
    let s = dispatch::Sweep {tool:Ok(tool),path:&path,roll:[0.,std::f64::consts::TAU],mm:1.,names:&names,pocketed:false};
    let a = dispatch::sweep(&s,&Plate,&Ask {poses:&[Motion::identity()],revolved:None,sampling:Sampling::default(),margin:1e-6})
        .unwrap_or_else(|r| panic!("{:?}: {:?}",r.row,r.seen));
    let Class::ConstantTwist(found) = a.class else { panic!("the constant twist's class: {:?}",a.class) };
    *found
}

/// The distance from `p` to the polyline through `nodes`.
fn off(p: V,nodes: &[V]) -> f64 {
    nodes.windows(2).map(|w| {
        let d: V = std::array::from_fn(|k| w[1][k]-w[0][k]);
        let q: V = std::array::from_fn(|k| p[k]-w[0][k]);
        let dd: f64 = d.iter().map(|x| x*x).sum();
        let t = if dd > 0. { (q.iter().zip(&d).map(|(a,b)| a*b).sum::<f64>()/dd).clamp(0.,1.) } else { 0. };
        (0..3).map(|k| (q[k]-t*d[k]).powi(2)).sum::<f64>().sqrt()
    }).fold(f64::INFINITY,f64::min)
}

/// The greatest distance from a node of either walk to the other's polyline, and the longest step
/// between two nodes of either.
fn apart(a: &Characteristic,b: &Characteristic) -> (f64,f64) {
    let all = |c: &Characteristic| -> Vec<V> { c.nodes.iter().map(|n| n.position).collect() };
    let gap = all(a).iter().map(|&p| off(p,&all(b))).chain(all(b).iter().map(|&p| off(p,&all(a)))).fold(0.,f64::max);
    let step = [a,b].iter().flat_map(|c| c.nodes.windows(2).map(|w| {
        (0..3).map(|k| (w[1].position[k]-w[0].position[k]).powi(2)).sum::<f64>().sqrt()
    })).fold(0.,f64::max);
    (gap,step)
}

/// Two walks of one tool's characteristic held to one curve: each closed, creased alike, and each
/// node within a millionth of a step of the other's polyline.
pub(crate) fn alike(what: &str,a: &Characteristic,b: &Characteristic) {
    let (gap,step) = apart(a,b);
    eprintln!("{what}: {} nodes against {}, {gap:.3e} apart, steps up to {step:.3e}",b.nodes.len(),a.nodes.len());
    assert_eq!((a.closed,a.sharp().len()),(b.closed,b.sharp().len()),"{what}: closed, and its creases");
    assert!(gap <= 1e-6*step.max(1.),"{what}: the walks lie {gap:.3e} apart, steps up to {step:.3e}");
}

/// **The walk is the same curve wherever a chart starts**: the bull-nosed drum pushed edge first
/// through the plate, its characteristic closed on itself through it (#684 W) and creased at four
/// corners, walked by the dispatch with its profile drawn in three half-planes, so its B-rep's
/// charts start in each; then the first reading walked again with each face of revolution's chart
/// started a different way round. Every walk is one curve.
#[test]
fn a_walk_is_the_same_curve_wherever_its_charts_start() {
    let first = drum(0.);
    let base = dispatched(&first);
    assert!(base.closed,"the characteristic closes on itself through the plate");
    for angle in [1.1,-2.4] { alike(&format!("drawn {angle} round"),&base,&dispatched(&drum(angle))) }
    let tool = Tool::read(&first,1.).unwrap();
    let revolutions = tool.faces.iter().filter(|f| matches!(f,ToolSurface::Revolved(_))).count();
    assert!(revolutions >= 5,"the drum's flats, rounds and side: {revolutions} faces of revolution");
    let path = push();
    let walk = |tool: &Tool| {
        let sweep = Generating {tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        let extent = Some(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:16.}.extent([-10.,-5.,0.],[10.,5.,4.],Motion::identity()));
        check_screw(&sweep,&|p| Plate.inside(p),&|_,_| None,extent,&Sampling::default(),None).unwrap_or_else(|e| panic!("the walk: {e:?}")).0
    };
    alike("read again",&base,&walk(&tool));
    for phase in [0.7,2.9] {
        let mut turned = tool.clone();
        for (k,f) in turned.faces.iter_mut().enumerate() {
            if let ToolSurface::Revolved(s) = f { *s = s.started(phase+1.9*k as f64) }
        }
        alike(&format!("started {phase} round"),&base,&walk(&turned));
    }
}

/// **A path is proven clear of the blank between its reads** (#699): the drum slid across itself
/// over a block 200 long that it dips into, a wall standing over the block higher up the drum. The
/// drum's characteristic reaches as far through a wall 0.2 thick as through one 5 thick, wherever
/// it stands. A path read at 360 steps alone, 0.56 apart here, passed the thin one, and the walk
/// was of the block's stretch only.
#[test]
fn a_wall_thinner_than_a_paths_steps_is_reached() {
    let tool = Tool::read(&drum(0.),1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:400.});
    // the slide begins clear of the block, which runs from 100 to 300 along it
    let boxed = |p: V,lo: V,hi: V| (0..3).map(|k| (lo[k]-p[k]).max(p[k]-hi[k])).fold(f64::NEG_INFINITY,f64::max);
    let walked = |wall: [f64;2]| {
        let field = move |p: V| boxed(p,[-10.,100.,-20.],[10.,300.,-7.6]).min(boxed(p,[-10.,wall[0],-7.],[10.,wall[1],-5.]));
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        let extent = Some(([100.,300.],25.));
        check_screw(&sweep,&move |p| field(p) < 0.,&move |p,q| Some(over(&field,p,q)),extent,&Sampling::default(),None).map(|(found,..)| {
            let [a,b] = found.reach;
            found.nodes[a..=b].iter().map(|n| n.position[2]).fold(f64::NEG_INFINITY,f64::max)
        }).map_err(|(row,why,_)| format!("{row:?}: {why}"))
    };
    let (block,thick) = (walked([190.,190.]),walked([190.,195.]));
    assert_ne!(block,thick,"the thick wall is reached above the block");
    for at in [190.1,190.33,190.7] { assert_eq!(walked([at,at+0.2]),thick,"a wall at {at}") }
}

/// **The characteristic is proven clear of the blank between its rings** (#699): the drum of the
/// test above, slid over the block and under a lid that stands over it higher up the drum. Each
/// face is read at 101 rings first, and a lid thinner than their spacing that stood clear of the
/// block's stretch by the walk's margin was passed by, the walk of the block's stretch alone. Every
/// lid is met now, however thin, and so refused as the thick one is: a second stretch.
#[test]
fn a_lid_thinner_than_the_rings_spacing_is_met() {
    let tool = Tool::read(&drum(0.),1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:400.});
    let boxed = |p: V,lo: V,hi: V| (0..3).map(|k| (lo[k]-p[k]).max(p[k]-hi[k])).fold(f64::NEG_INFINITY,f64::max);
    let walked = |lid: [f64;2]| {
        let field = move |p: V| boxed(p,[-10.,100.,-20.],[10.,300.,-7.6]).min(boxed(p,[-10.,190.,lid[0]],[10.,195.,lid[1]]));
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        check_screw(&sweep,&move |p| field(p) < 0.,&move |p,q| Some(over(&field,p,q)),Some(([100.,300.],25.)),&Sampling::default(),None)
            .map(|_| ()).map_err(|(row,why,_)| format!("{row:?}: {why}"))
    };
    let thick = walked([-6.,-5.]);
    assert!(thick.as_ref().is_err_and(|e| e.contains("more than one stretch")),"{thick:?}");
    let passed: Vec<f64> = (0..40).map(|k| -6.+0.0237*k as f64).filter(|&z| walked([z,z+0.005]).is_ok()).collect();
    assert!(passed.is_empty(),"lids passed by at {passed:?}");
}

/// **What the reads run out on is refused by name** (#699): the drum cuts one side of a
/// stepped block and runs a hair over the step, which takes more reads to prove clear than the walk
/// has. Left there, a part of the blank thinner than the patches it came to was missed unsaid. A
/// step that stands farther off is proven clear, and the drum walked as it was.
#[test]
fn a_tool_too_close_along_the_blank_to_be_proven_clear_is_refused() {
    let tool = Tool::read(&drum(0.),1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:400.});
    let boxed = |p: V,lo: V,hi: V| (0..3).map(|k| (lo[k]-p[k]).max(p[k]-hi[k])).fold(f64::NEG_INFINITY,f64::max);
    let walked = |gap: f64| {
        let field = move |p: V| boxed(p,[-10.,100.,-20.],[0.,300.,-7.6]).min(boxed(p,[0.,100.,-20.],[10.,300.,-8.-gap]));
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        check_screw(&sweep,&move |p| field(p) < 0.,&move |p,q| Some(over(&field,p,q)),Some(([100.,300.],25.)),&Sampling::default(),None)
            .map(|_| ()).map_err(|(row,why,_)| format!("{row:?}: {why}"))
    };
    for gap in [1.,0.5] { assert_eq!(walked(gap),Ok(()),"{gap} off") }
    for gap in [1e-3,1e-4] {
        let e = walked(gap).expect_err("too close to be proven clear");
        assert!(e.starts_with("Once") && e.contains("is not ruled out"),"{gap} off: {e}");
    }
}

/// **A tool carried along a wall is proven clear of it all the way at once** (#699): the drum over
/// the stepped block of the test above, the blank read over a segment by its planes, exactly. The
/// drum's path runs level with the step, so its least distance over the whole slide is what it is
/// anywhere, and however near the step stands the walk is the one it is 1 off, in fewer reads than
/// a path read point by point takes.
#[test]
fn a_tool_a_hair_off_a_wall_is_proven_clear_along_its_whole_path() {
    use std::sync::atomic::{AtomicUsize,Ordering::Relaxed};
    let tool = Tool::read(&drum(0.),1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:400.});
    // a box is within its six planes, each one's distance straight along a segment
    let boxed = |p: V,q: V,lo: V,hi: V| (0..3).map(|k| (lo[k]-p[k]).min(lo[k]-q[k]).max((p[k]-hi[k]).min(q[k]-hi[k])))
        .fold(f64::NEG_INFINITY,f64::max);
    let walked = |gap: f64| {
        let over = move |p: V,q: V| boxed(p,q,[-10.,100.,-20.],[0.,300.,-7.6]).min(boxed(p,q,[0.,100.,-20.],[10.,300.,-8.-gap]));
        let reads = AtomicUsize::new(0);
        let sweep = Generating {tool:&tool,path:&path,roll:[0.,std::f64::consts::TAU],whole:false,mm:1.};
        let (found,..) = check_screw(&sweep,&|p| over(p,p) < 0.,&|p,q| { reads.fetch_add(1,Relaxed); Some(over(p,q)) },Some(([100.,300.],25.)),
            &Sampling::default(),None).unwrap_or_else(|(row,why,_)| panic!("{gap} off: {row:?}: {why}"));
        (found.nodes.iter().map(|n| n.position).collect::<Vec<V>>(),reads.into_inner())
    };
    let (far,_) = walked(1.);
    for gap in [0.1,0.01,1e-3,1e-4] {
        let (near,reads) = walked(gap);
        assert_eq!(near,far,"{gap} off");
        assert!(reads < 100_000,"{gap} off, {reads} reads");
    }
}
