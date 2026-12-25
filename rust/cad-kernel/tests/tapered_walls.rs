//! **A flat wall that narrows to a point has no pole** (`build::family`): a wall of a face family
//! whose edge vanishes at an end closes there in a degenerate edge, the run its sheet's parameters
//! collapse.  Put on a plane it is a triangle, whose corner is a point of the plane as any other, and
//! the edge was kept: a Boolean walked it alone and refused the face ("a plane has a hole of no
//! curve"), or split the face about it.  A pyramid and a square run to a triangle are held here to what they are.
//!
//! **A section may close on itself too** (`closing`): a roof's, along its ridge, where two of its
//! sides are one edge and the cap between them had no area.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::geom::{tolerance,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve};
use std::f64::consts::PI;
use std::sync::Arc;

type V = [f64;3];

/// The family of straight-sided sections running from the corners `from` to the corners `to`.
fn lofted(from: &[V],to: &[V]) -> Brep { loft(from,to).unwrap() }

fn loft(from: &[V],to: &[V]) -> Result<Brep,cad_kernel::KernelError> {
    let stations = Arc::new(Stations::new(vec![[0.,1.]],vec![NODES.map(|t| (t+1.)/2.)]).unwrap());
    let at = |k: usize,s: f64| -> V { std::array::from_fn(|i| from[k][i]+(to[k][i]-from[k][i])*s) };
    let walls = (0..from.len()).map(|k| {
        let nodes = stations.at[0].iter().map(|&s| [at(k,s),at((k+1)%from.len(),s)].concat()).collect();
        Wall {sheet:Arc::new(Sheet::new(Run::Line,stations.clone(),nodes,false).unwrap()),name:format!("side {k}")}
    }).collect();
    cad_kernel::family(&[walls],1e-9,None)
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

/// The square run to a line of 8 along x at 12: a hipped roof, its ridge two sides of its section in one.
/// (20 − 12s by 20(1 − s) at `s`: 1920.)
fn roof() -> Brep { lofted(&square(0.),&[[-4.,0.,12.],[4.,0.,12.],[4.,0.,12.],[-4.,0.,12.]]) }

/// **A section that closes on a line ends in one edge there**, of the two walls and of no cap: four
/// sloping faces and the base, and nothing of no area.
#[test]
fn a_roof_ends_in_its_ridge() {
    let b = roof();
    b.check(tolerance(b.size())).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(5,9,6));
    near(volume(&b),1920.,"the roof");
    // a gable's ends stand upright
    let g = lofted(&square(0.),&[[-10.,0.,12.],[10.,0.,12.],[10.,0.,12.],[-10.,0.,12.]]);
    g.check(tolerance(g.size())).unwrap();
    assert_eq!(g.faces().len(),5);
    near(volume(&g),2400.,"the gable");
    // and a section may open from a line as it closes in one
    let o = lofted(&[[-4.,0.,-12.],[4.,0.,-12.],[4.,0.,-12.],[-4.,0.,-12.]],&square(0.));
    o.check(tolerance(o.size())).unwrap();
    near(volume(&o),1920.,"the roof upside down");
}

/// **A ridge is cut as any edge**: a ball centred on it is in the roof by the angle between its slopes,
/// and a slab from half the height takes the ridge off.
#[test]
fn a_roof_is_cut_at_its_ridge() {
    let r = 1.5;
    let ball = cad_kernel::sphere([0.,0.,12.],[0.,0.,1.],r).unwrap();
    let part = 4.*PI*r*r*r/3.*(2.*(10f64/12.).atan())/(2.*PI);
    near(volume(&combined(&roof(),&ball,Op::Common,0.).unwrap()),part,"the roof and the ball");
    near(volume(&combined(&roof(),&ball,Op::Cut,0.).unwrap()),1920.-part,"the roof less the ball");
    // from s = 1/2: 12 ∫ (20 − 12s)·20(1 − s) = 240·(20/8 − 12/12) = 360
    let above = cad_kernel::block([-30.,-30.,6.],[30.,30.,40.]).unwrap();
    near(volume(&combined(&roof(),&above,Op::Common,0.).unwrap()),360.,"the ridge");
    near(volume(&combined(&roof(),&above,Op::Cut,0.).unwrap()),1560.,"below it");
}

/// **Only a part of a section may close**: a fin on the square's side, thinned to nothing at 12, ends in
/// an edge of its two walls, and the cap is what is left. (400 + 10w at the half width `w`, 5 to 0.)
#[test]
fn a_fin_thins_to_an_edge_beside_its_cap() {
    let at = |w: f64,z: f64| [[-10.,-10.,z],[10.,-10.,z],[10.,-w,z],[20.,0.,z],[10.,w,z],[10.,10.,z],[-10.,10.,z]];
    let b = lofted(&at(5.,0.),&at(0.,12.));
    b.check(tolerance(b.size())).unwrap();
    near(volume(&b),5100.,"the finned block");
}

/// **What closes otherwise is refused by name**: sides that lie along each other over part of their
/// length, and a section closed between two parts still open.
#[test]
fn a_section_closed_otherwise_is_refused() {
    let split = loft(&[[-10.,-10.,0.],[0.,-10.,0.],[10.,-10.,0.],[10.,10.,0.],[-10.,10.,0.]],
        &[[-4.,0.,12.],[0.,0.,12.],[4.,0.,12.],[4.,0.,12.],[-4.,0.,12.]]).unwrap_err().to_string();
    assert!(split.contains("`side 0`") && split.contains("`side 3`") && split.contains("over part of their length"),"{split}");
    let waist = |w: f64,z: f64| [[-20.,-8.,z],[-5.,-8.,z],[-5.,-w,z],[5.,-w,z],[5.,-8.,z],[20.,-8.,z],
        [20.,8.,z],[5.,8.,z],[5.,w,z],[-5.,w,z],[-5.,8.,z],[-20.,8.,z]];
    let apart = loft(&waist(4.,0.),&waist(0.,12.)).unwrap_err().to_string();
    assert!(apart.contains("into parts apart from each other"),"{apart}");
}

/// **Curved sides that close on each other are refused by name**: a quarter ring thinned to nothing at
/// 12, its inner arc run out to its outer one.
#[test]
fn a_ring_thinned_to_an_arc_is_refused() {
    let stations = Arc::new(Stations::new(vec![[0.,1.]],vec![NODES.map(|t| (t+1.)/2.)]).unwrap());
    let build = |thin: f64| {
        // the numbers of each side at `s`, the inner radius running from 6 to `thin`
        let side = |k: usize,s: f64| -> Vec<f64> {
            let (z,out,inner) = (12.*s,10.,6.+(thin-6.)*s);
            match k {
                0 => vec![0.,0.,z,out,0.,0.,0.,out,0.,PI/2.],
                1 => vec![0.,out,z,0.,inner,z],
                2 => vec![0.,0.,z,0.,inner,0.,inner,0.,0.,PI/2.],
                _ => vec![inner,0.,z,out,0.,z],
            }
        };
        let walls = ["outer","up","inner","down"].iter().enumerate().map(|(k,name)| {
            let run = if k%2 == 0 { Run::Round } else { Run::Line };
            let nodes = stations.at[0].iter().map(|&s| side(k,s)).collect();
            Wall {sheet:Arc::new(Sheet::new(run,stations.clone(),nodes,false).unwrap()),name:name.to_string()}
        }).collect();
        cad_kernel::family(&[walls],1e-9,None)
    };
    // left a millimetre wide it is built: π/4 · 12 (100 − (36 + 54 + 81)/3)
    let open = build(9.).unwrap();
    open.check(tolerance(open.size())).unwrap();
    near(volume(&open),PI/4.*12.*(100.-57.),"the ring left open");
    let said = build(10.).unwrap_err().to_string();
    assert!(said.contains("`outer`") && said.contains("`inner`") && said.contains("curved: only straight sides close in one edge"),"{said}");
}
