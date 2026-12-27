//! **A face family turned about its own side** (`build::family::Hinge`): an edge of the section that
//! stays on one line sweeps no wall, and the caps and the walls beside it meet along that line, cut
//! at every place the edge's ends come to — a hem closed flat, square or tapered.  Each solid is held
//! to its integral `θ/2 ∫ ρ²` over the turn, its boundary checked and its mesh closed.
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::KernelError;
use std::f64::consts::PI;
use std::sync::Arc;

type V = [f64;3];

/// The solid the polygon `section(s)` — its corners along the line turned about and out from it —
/// sweeps as it is turned through `turn · s`, `s` over 0 to 1 in `pieces`, each edge named by its
/// place.
fn turned(turn: f64,pieces: usize,section: &dyn Fn(f64) -> Vec<[f64;2]>) -> Result<Brep,KernelError> {
    let h = 1./pieces as f64;
    let spans: Vec<[f64;2]> = (0..pieces).map(|j| [j as f64*h,(j+1) as f64*h]).collect();
    let at: Vec<[f64;6]> = spans.iter().map(|s| NODES.map(|t| 0.5*(s[0]+s[1])+0.5*t*(s[1]-s[0]))).collect();
    let place = |s: f64| -> Vec<V> {
        let (y,z) = (turn*s).sin_cos();
        section(s).into_iter().map(|[x,r]| [x,r*y,r*z]).collect()
    };
    let nodes: Vec<Vec<V>> = at.iter().flatten().map(|&s| place(s)).collect();
    let stations = Arc::new(Stations::new(spans,at)?);
    let m = nodes[0].len();
    let walls = (0..m).map(|k| Ok(Wall {
        sheet:Arc::new(Sheet::new(Run::Line,stations.clone(),nodes.iter().map(|p| [p[k],p[(k+1)%m]].concat()).collect(),false)?),
        name:format!("e{k}"),
    })).collect::<Result<Vec<_>,KernelError>>()?;
    cad_kernel::family(&[walls],1e-6,None)
}

/// `b` a sound solid of `faces` faces and the volume `want`, its mesh closed.
fn holds(b: &Brep,faces: usize,want: f64,what: &str) {
    b.check(1e-9*b.size()).unwrap_or_else(|e| panic!("{what}: {}",e.msg));
    assert_eq!(b.faces().len(),faces,"{what}");
    assert!((volume(b)/want-1.).abs() < 1e-9,"{what}: {} against {want}",volume(b));
    // each edge of two faces, once each way
    let mut uses = vec![[0;2];b.edges().len()];
    for c in b.faces().iter().flat_map(|f| f.loops.iter().flatten()) { uses[c.edge.index()][usize::from(c.reversed)] += 1; }
    for (e,n) in b.edges().iter().zip(uses) {
        if !matches!(e.curve,cad_kernel::topo::EdgeCurve::Degenerate) { assert_eq!(n,[1,1],"{what}") }
    }
}

const QUARTER: f64 = PI/2.;

/// A strip 20 wide and 2 thick turned about its own side is a sector of a disc, at any angle up to a
/// whole turn: its side stands still, one edge between the two caps.
#[test]
fn a_strip_turned_about_its_own_side_is_a_sector() {
    for (turn,pieces) in [(QUARTER,4),(-QUARTER,4),(PI,8),(1.5*PI,12)] {
        let b = turned(turn,pieces,&|_| vec![[0.,0.],[20.,0.],[20.,2.],[0.,2.]]).unwrap();
        holds(&b,5,20.*2.*turn.abs(),&format!("turned {turn}"));
        assert!(b.faces().iter().all(|f| f.name.joined() != "e0"));
        assert_eq!(b.faces().iter().filter(|f| f.surface.kind() == "plane").count(),4);
    }
}

/// One that narrows or grows as it turns: its side's ends slide along the line, at one end or both,
/// evenly or not, apart or past each other, down to a point; the volume is the mean width's.
#[test]
fn a_strip_that_narrows_as_it_turns_is_its_integral() {
    type Ends = fn(f64) -> [f64;2];
    let cases: [(&str,Ends,f64);8] = [
        ("one end in",|s| [0.,20.-5.*s],17.5),
        ("one end out",|s| [0.,20.+5.*s],22.5),
        ("both in",|s| [2.*s,20.-5.*s],16.5),
        ("the same way",|s| [2.*s,20.+5.*s],21.5),
        ("the same way, clear of where it was",|s| [30.*s,20.+30.*s],20.),
        ("unevenly",|s| [0.,20.-5.*s*s],20.-5./3.),
        ("to a point",|s| [0.,20.-20.*s],10.),
        ("to a point inside",|s| [8.*s,20.-12.*s],10.),
    ];
    for (what,ends,mean) in cases {
        for turn in [QUARTER,PI] {
            let b = turned(turn,8,&|s| { let [a,z] = ends(s); vec![[a,0.],[z,0.],[z,2.],[a,2.]] }).unwrap_or_else(|e| panic!("{what}: {}",e.msg));
            holds(&b,if what.contains("point") { 4 } else { 5 },mean*2.*turn,&format!("{what}, turned {turn}"));
        }
    }
}

/// A side drawn as two edges is one hinge; and a corner alone on the line, the section reaching out
/// from it, is one point of the solid.
#[test]
fn a_divided_side_and_a_corner_alone() {
    let b = turned(QUARTER,4,&|_| vec![[0.,0.],[7.,0.],[20.,0.],[20.,2.],[0.,2.]]).unwrap();
    holds(&b,5,40.*QUARTER,"a side in two");
    // (a triangle: its area by its centroid's way round)
    let b = turned(QUARTER,16,&|_| vec![[0.,0.],[3.,3.],[-3.,3.]]).unwrap();
    holds(&b,5,9.*2.*QUARTER,"a corner");
}

/// An end that slides out and comes back turns where a band ends, and the wall beside it meets
/// itself along the line; or inside one, where it is refused by its edge's name.
#[test]
fn an_end_that_slides_back() {
    let strip = |back: f64| turned(QUARTER,8,&move |s| {
        let z = 20.+8.*s*(1.-s)+back*s;
        vec![[0.,0.],[z,0.],[z,2.],[0.,2.]]
    });
    holds(&strip(0.).unwrap(),7,(20.+8./6.)*2.*QUARTER,"at a joint");
    let why = strip(3.).err().map(|e| e.msg).unwrap_or_default();
    assert!(why.contains("`e0` slides back"),"{why}");
}

/// A whole turn comes back to its first section and has no caps, and what stood on the line — a side,
/// one in two, one whose end slides out and in again, a corner alone — is no edge between any: a
/// cylinder's axis is none of its edges.  It is in two bands, and no more for the rates on the line,
/// which are roundoff (`build::family::STILL`): 18 faces, where their ways were read.
#[test]
fn a_whole_turn_about_its_own_side_has_no_caps() {
    use std::f64::consts::TAU;
    type Section = fn(f64) -> Vec<[f64;2]>;
    let cases: [(&str,Section,f64);4] = [
        ("a side",|_| vec![[0.,0.],[20.,0.],[20.,2.],[0.,2.]],40.*TAU),
        ("a side in two",|_| vec![[0.,0.],[7.,0.],[20.,0.],[20.,2.],[0.,2.]],40.*TAU),
        ("an end out and in",|s| { let z = 20.+8.*s*(1.-s); vec![[0.,0.],[z,0.],[z,2.],[0.,2.]] },(20.+8./6.)*2.*TAU),
        ("a corner",|_| vec![[0.,0.],[3.,3.],[-3.,3.]],9.*2.*TAU),
    ];
    for (what,section,want) in cases {
        for turn in [TAU,-TAU] {
            let b = turned(turn,16,&section).unwrap_or_else(|e| panic!("{what}: {}",e.msg));
            assert!(b.faces().iter().all(|f| !["start","end"].contains(&&*f.name.joined())),"{what}");
            holds(&b,6,want,what);
        }
    }
}
