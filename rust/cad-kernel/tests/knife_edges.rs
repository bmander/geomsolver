//! **Knife edges rounded and chamfered** (brep-bench's fillet/ and chamfer/half-round-groove-knife-
//! edges): a block from the origin to (10, 10, 30) grooved along y by the cylinder of radius 5 about
//! the line x = 5, z = 30, as wide as the block, so the groove takes the whole top and meets each
//! side wall tangent along its top edge — two knife edges, where the wall thins to nothing.
use crate::brep::{poly,total_area};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,Profile};
use cad_kernel::corners::{chamfer,round,Leg};
use cad_kernel::geom::tolerance;
use cad_kernel::planar::{Region,Seg,Step};
use cad_kernel::props::volume;
use cad_kernel::recipe::region_profile;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

fn close(what: &str,a: f64,b: f64,rel: f64) { assert!((a-b).abs() <= rel*b.abs(),"{what}: {a} against {b} ({:e})",(a-b)/b); }

/// The grooved block, its sides named (a round reads faces of one name as pieces of one face).
fn grooved() -> Brep {
    let floor = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,10.,0.],[0.,10.,0.]])],
        names:vec![["front","right","back","left"].map(String::from).to_vec()]};
    let stock = prism(&floor,0.,30.).unwrap();
    let cutter = prism(&disc([5.,-1.,30.],[0.,1.,0.],5.),0.,12.).unwrap();
    combined(&stock,&cutter,Op::Cut,0.).unwrap()
}

/// The rounded block's volume and area: at each knife edge the round of radius 3 takes `4√60 − 8
/// acos(1/4) − 9π/2` of the section, its circle centred `(3, 30 − 2√15)`, 8 from the groove's axis.
fn rounded_measures() -> (f64,f64) {
    let (s15,a) = (15f64.sqrt(),0.25f64.acos());
    (3000.-160.*s15+160.*a-35.*PI,1300.-72.*s15-128.*a+103.*PI)
}

/// **A ball rolls into a knife edge** (`fillet::roll`): the faces meet tangent, their normals
/// opposed, and part only as the groove curves away from the wall; the ball's centre stands where
/// they are `2r` apart, on the offsets' meeting. Between a plane and a cylinder along the run the
/// round is the prism on its section, the groove's leg an arc: exact, its volume and area the
/// closed forms to 1e-13, and no fitted face.
#[test]
fn a_ball_rolls_into_a_knife_edge() {
    let mut part = grooved();
    for x in [0.,10.] {
        let round = cad_kernel::fillet::roll(&part,[x,5.,30.],3.,tolerance(part.size())).unwrap();
        assert!(!round.concave,"a knife edge holding material is convex");
        part = combined(&part,&round.piece,Op::Cut,0.).unwrap();
    }
    part.check(1e-9).unwrap();
    let (v,a) = rounded_measures();
    close("volume",volume(&part),v,1e-13);
    close("area",total_area(&part),a,1e-13);
    assert!(part.faces().iter().all(|f| matches!(f.surface,cad_kernel::geom::Surface::Plane(_) | cad_kernel::geom::Surface::Cylinder(..))),
        "planes and cylinders only");
}

// the section's faces, by tag
const BOTTOM: u32 = 1;
const WALL: u32 = 2;
const GROOVE: u32 = 3;
const CUT: u32 = 4;

/// The grooved block's section in the plane of x and z, counter-clockwise: the bottom, the wall at
/// x = 10, the groove back over to x = 0, and the wall there.
fn section() -> Region {
    let step = |seg,tag| Step {seg,chart:None,tag};
    Region::new(vec![vec![
        step(Seg::Line {a:[0.,0.],b:[10.,0.]},BOTTOM),
        step(Seg::Line {a:[10.,0.],b:[10.,30.]},WALL),
        step(Seg::Arc {c:[5.,30.],r:5.,a0:0.,sweep:-PI},GROOVE),
        step(Seg::Line {a:[0.,30.],b:[0.,0.]},WALL),
    ]])
}

/// The section carried 10 along y.
fn carried(r: &Region) -> Brep {
    let name = |t: u32| ["","bottom","wall","groove","cut"][t as usize].to_string();
    let p = region_profile(r,[0.;3],[1.,0.,0.],[0.,0.,1.],&name);
    let b = prism(&p,0.,10.).unwrap();
    b.check(1e-9).unwrap();
    b
}

/// **A cusp's corner turns the way its faces bend apart** (`corners::corners`): at a knife edge
/// the steps' tangents are opposed and their cross product, which says which way a corner turns,
/// is nothing; the groove bends away from the wall into the material's side, so the corner is
/// convex and is cut where the material is. Rounded 3 it is the solid `fillet::roll` makes; a
/// chamfer 3 from the edge along each face (`Leg::FromEdge`, a straight chord on the groove) takes
/// `27/20 + (3/4)√91 − 25 asin(3/10)` of the section at each.
#[test]
fn a_cusps_corner_is_cut_on_the_side_its_faces_part_to() {
    let rounded = carried(&round(&section(),&[WALL],&[GROOVE],3.,CUT).unwrap());
    let (v,a) = rounded_measures();
    close("rounded volume",volume(&rounded).abs(),v,1e-13);
    close("rounded area",total_area(&rounded),a,1e-13);
    let flat = carried(&chamfer(&section(),&[WALL],&[GROOVE],[Leg::FromEdge(3.),Leg::FromEdge(3.)],CUT).unwrap());
    let (s91,a) = (91f64.sqrt(),0.3f64.asin());
    close("chamfered volume",volume(&flat).abs(),2973.-15.*s91+500.*a-125.*PI,1e-13);
    close("chamfered area",total_area(&flat),1234.6-3.*s91-100.*a+25.*PI+20.*(18.-1.8*s91).sqrt(),1e-13);
    // a cusp whose steps bend alike folds back on itself, and is refused
    let step = |seg,tag| Step {seg,chart:None,tag};
    let folded = Region::new(vec![vec![
        step(Seg::Line {a:[0.,0.],b:[10.,0.]},WALL),
        step(Seg::Line {a:[10.,0.],b:[0.,0.]},GROOVE),
    ]]);
    assert!(round(&folded,&[WALL],&[GROOVE],1.,CUT).is_err());
}


/// **A knife edge whose faces part gently is read where they stand clear of the tolerance**: a wall
/// going on tangent into a cylinder of radius 500 along the top of a block 30 high parts by a
/// millionth a thousandth of the block in, too little to read, and is read further in; the ball of
/// radius 1/100 stands `r` off the wall and `R + r` from the cylinder's axis, at z = 30 − 2√(Rr).
#[test]
fn a_knife_edge_parting_gently_is_rounded() {
    let (big,r) = (500.,0.01);
    let floor = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,10.,0.],[0.,10.,0.]])],
        names:vec![["front","right","back","left"].map(String::from).to_vec()]};
    let stock = prism(&floor,0.,30.).unwrap();
    let cutter = prism(&disc([big,-1.,30.],[0.,1.,0.],big),0.,12.).unwrap();
    let sliver = combined(&stock,&cutter,Op::Cut,0.).unwrap();
    let round = cad_kernel::fillet::roll(&sliver,[0.,5.,30.],r,tolerance(sliver.size())).unwrap();
    assert!(!round.concave);
    let c = round.spine.point(0.5);
    close("the ball's centre off the wall",c[0],r,1e-12);
    close("the ball's centre's height",c[2],30.-2.*(big*r).sqrt(),1e-12);
    let out = combined(&sliver,&round.piece,Op::Cut,0.).unwrap();
    out.check(1e-9).unwrap();
    assert!(volume(&out) < volume(&sliver));
}

/// A flat along a knife edge is refused, saying so (its section's cusp is chamfered in the plane).
#[test]
fn a_flat_along_a_knife_edge_is_refused() {
    let part = grooved();
    let e = cad_kernel::fillet::flat_along(&part,[0.,5.,30.],[3.,3.],None,tolerance(part.size())).unwrap_err();
    assert!(e.msg.contains("knife edge"),"{e}");
}
