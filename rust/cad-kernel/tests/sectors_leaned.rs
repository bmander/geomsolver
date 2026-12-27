//! **A sector that leans across its blank's own seam is patterned** (`pattern::pattern`): a tube's walls
//! start along a line, and a sector of the tube screwed far enough about its axis crosses it, its near
//! side at one height and its far side at another. Each crossing cut a side in two where the other stood
//! whole, "a vertex of the far side is 6.89 from every near one turned", and the body was refused; a seam
//! that fell inside the sector and crossed neither side was left in every copy, its walls in as many pieces.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,screwed,Profile,ProfileEdge};
use cad_kernel::geom::V;
use cad_kernel::pattern::pattern;
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};

const HEIGHT: f64 = 6.;
const RADII: [f64;2] = [6.,22.];

/// The tube on the z axis, `HEIGHT` tall, and the sector of it a twentieth of a turn wide, from the angle
/// `from` at its foot and screwed by `lean` over its height.
fn sector(from: f64,lean: f64) -> Brep {
    let round = |r: f64,z: f64,h: f64| prism(&disc([0.,0.,z],[0.,0.,1.],r),0.,h).unwrap();
    let tube = combined(&round(RADII[1],0.,HEIGHT),&round(RADII[0],-1.,HEIGHT+2.),Op::Cut,0.).unwrap();
    let from = from-lean/HEIGHT;
    let at = |r: f64,a: f64| -> V { [r*a.cos(),r*a.sin(),-1.] };
    let corners = [at(2.,from),at(30.,from),at(30.,from+TAU/20.),at(2.,from+TAU/20.)];
    let wedge = Profile {names:vec![],origin:corners[0],normal:[0.,0.,1.],loops:vec![
        (0..4).map(|i| ProfileEdge::Line {a:corners[i],b:corners[(i+1)%4]}).collect()]};
    let wedge = if lean == 0. { prism(&wedge,0.,HEIGHT+2.) } else { screwed(&wedge,[0.;3],[0.,0.,1.],lean*(HEIGHT+2.)/HEIGHT,HEIGHT+2.) }.unwrap();
    combined(&tube,&wedge,Op::Common,0.).unwrap()
}

/// Twenty copies are the tube: one wall to each radius whatever the seam did, its volume the tube's, its
/// mesh closed about as much, and every point on the side of it its radius says.
#[test]
fn a_sector_that_leans_across_its_blanks_seam_is_patterned() {
    let whole = PI*(RADII[1]*RADII[1]-RADII[0]*RADII[0])*HEIGHT;
    // (a seam inside the sector, crossing no side; one its two sides cross; and more than a turn of lean)
    for (from,lean) in [(-0.1,0.),(0.3,1.3),(0.3,5.),(0.3,-5.),(0.3,6.4),(0.3,7.),(0.3,-7.),(0.3,13.)] {
        let what = format!("from {from}, leaned {lean}");
        let built = pattern(&sector(from,lean),[0.;3],[0.,0.,1.],20,1e-6).unwrap_or_else(|e| panic!("{what}: {e}"));
        let b = &built.solid;
        b.check(1e-6).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert!((volume(b)-whole).abs() < 1e-8*whole,"{what}: {} for {whole}",volume(b));
        let walls = b.faces().iter().filter(|f| f.surface.kind() == "cylinder").count();
        assert_eq!((walls,b.faces().len()),(2,4),"{what}: a wall each radius, a cap each end");
        let m = built.mesh(1e-2,0.3).unwrap();
        let meshed: f64 = m.tris.iter().map(|t| { let [p,q,r] = t.map(|i| m.pts[i as usize]);
            (p[0]*(q[1]*r[2]-q[2]*r[1])+p[1]*(q[2]*r[0]-q[0]*r[2])+p[2]*(q[0]*r[1]-q[1]*r[0]))/6. }).sum();
        assert!((meshed-whole).abs() < 2e-3*whole,"{what}: meshed {meshed} for {whole}");
        let at = Located::new(b,1e-7);
        let mut wrong = 0;
        for i in 0..180 { for k in 0..7 {
            let (a,z) = ((i as f64+0.31)*PI/90.,(k as f64+0.43)*HEIGHT/7.);
            for (r,place) in [(RADII[0]-1.,Place::Out),(RADII[0]+1.,Place::In),(RADII[1]-1.,Place::In),(RADII[1]+1.,Place::Out)] {
                if at.solid_place([r*a.cos(),r*a.sin(),z]) != place { wrong += 1 }
            }
        } }
        assert_eq!(wrong,0,"{what}: points read on the wrong side");
        // and it is cut as the tube is
        let rod = prism(&disc([15.,3.,-1.],[0.,0.,1.],1.),0.,HEIGHT+2.).unwrap();
        let c = combined(b,&rod,Op::Cut,0.).unwrap_or_else(|e| panic!("{what}, drilled: {e}"));
        assert!((volume(&c)-whole+PI*HEIGHT).abs() < 1e-8*whole,"{what}, drilled: {}",volume(&c));
    }
}
