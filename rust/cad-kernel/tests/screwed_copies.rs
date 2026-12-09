//! **Copies of one screwed closed sweep, each cut at the cost of one** (#847): a 1 mm slab of a
//! 2 mm square, 10 mm off the axis, carried up a 50 mm-lead screw through a tube 12/9.5 × 10 mm
//! (`some t: p in slab at(under: screw) t`, the roll left to the body it cuts), cut once and turned
//! about the axis and cut again. Each cut had been rebuilt against the whole blank so far, its
//! earlier sheets met and split by every candidate, so each took about twice the one before (23,
//! 42 and 76 s); the tube kept 2 446 edges on 26 faces and 30 shorter than 10 µm. Now a cut splits
//! the blank only within the box holding its sweep (`boolean::arrangement_reached`), two meetings
//! lying along one helix are no crossing of each other (`boolean::along_one_another`), a sheet's
//! piece is boxed by what it reaches of the sheet, and the edges a healed meeting cut are one again
//! (`boolean::rejoined`): the copies remove exactly what the first does each, and the tube's edges
//! are its slots' corners alone.
use cad_kernel::boolean::along_one_another;
use cad_kernel::geom::{include,Curve,Frame,Surface,EMPTY};
use cad_kernel::ssi::{intersect,Ssi};
use cad_kernel::util::space::distance;

use crate::meeting::screwed_sheet;

/// **Two meetings lying along one helix are read as one curve** (#847, `boolean::along_one_another`,
/// which `boolean`'s triple points do not search for crossings): a level line's sheet touches the
/// cylinder its foot runs on along the foot's helix, and meets the sheet of the radial line through
/// a point of that helix higher up along the same helix — on the first sheet, two meetings that are
/// one curve, each of whose chords stood within reach of the other's, so that the search cut both at
/// every one (hundreds of vertices along one helix of the issue's slot). A parallel helix on the
/// sheet, and a ruling crossing the helix, are not that curve.
#[test]
fn two_meetings_lying_along_one_helix_are_read_as_one_curve() {
    let (angle,advance,tol) = (1.5,1.2,1e-6);
    let reach = 128.*tol;
    // the line x = 2 at z = 0, its foot (2, 0, 0); and the radial line through that foot screwed
    // three tenths of the way on
    let touching = screwed_sheet([2.,0.,0.],[0.,1.,0.],6.,angle,advance,0.5);
    let (s,c) = (0.3*angle).sin_cos();
    let radial = screwed_sheet([2.*c,2.*s,0.3*advance],[c,s,0.],6.,angle,advance,0.8);
    let cylinder = |r: f64| Surface::Cylinder(Frame::about([0.;3],[0.,0.,1.]),r);
    let curves = |a: &Surface,b: &Surface| match intersect(a,b,tol) { Ssi::Curves(c) => c,other => panic!("{other:?}") };
    let [foot] = &curves(&touching,&cylinder(2.))[..] else { panic!("the foot's helix, once") };
    let [same] = &curves(&touching,&radial)[..] else { panic!("the two sheets' helix, once") };
    let farther = curves(&touching,&cylinder(3.));
    let level = Surface::Plane(Frame::about([0.,0.,0.1],[0.,0.,1.]));
    let [ruling] = &curves(&touching,&level)[..] else { panic!("a level plane's ruling") };
    // where the two sheets' helix lies on the foot's, over the stretch of each within both patches
    let within = |c: &Curve| -> [f64;2] {
        let ts: Vec<f64> = (0..=64).map(|k| k as f64/64.).filter(|&t| { let p = c.point(t); p[2].abs() <= 0.35 }).collect();
        [ts[0],ts[ts.len()-1]]
    };
    let (tf,ts) = (within(foot),within(same));
    assert!(along_one_another(same,ts,foot,tf,reach) && along_one_another(foot,tf,same,ts,reach),"one helix");
    for other in &farther { assert!(!along_one_another(other,within(other),foot,tf,reach),"a parallel helix") }
    assert!(!along_one_another(ruling,[-4.,4.],foot,tf,reach),"a ruling crossing the helix");
}

/// **A piece of a screwed sheet is boxed by what it reaches** (#847, `Surface::bounds_over` of a
/// blend over a face's parameters): a sliver of a cell beside a screwed slot had been boxed as the
/// whole sheet turned a full revolution, a hundred millimetres across, and its interior sought over
/// all of that. Every point of the piece lies in its box, and the box is the piece's own size, not
/// the ring's; so too a helix on the sheet, and a plane's cut of it, over a stretch.
#[test]
fn a_piece_of_a_screwed_sheet_is_boxed_by_what_it_reaches() {
    let s = screwed_sheet([10.,0.,0.],[0.,1.,0.],20.,6.,5.,0.5);
    let Some(blend) = s.defined_shared::<cad_kernel::blend::Blend>() else { panic!("a blend") };
    let size = |(lo,hi): ([f64;3],[f64;3])| distance(lo,hi);
    let holds = |b: ([f64;3],[f64;3]),p: [f64;3]| (0..3).all(|k| p[k] >= b.0[k]-1e-12 && p[k] <= b.1[k]+1e-12);
    let ring = s.bounds_over(|| [[0.,1.],[0.,1.]]);
    let range = [[0.45,0.55],[0.3,0.4]];
    let piece = s.bounds_over(|| range);
    let mut hull = EMPTY;
    for i in 0..=16 { for j in 0..=16 {
        let p = s.point([range[0][0]+(range[0][1]-range[0][0])*i as f64/16.,range[1][0]+(range[1][1]-range[1][0])*j as f64/16.]);
        assert!(holds(piece,p),"{p:?} outside {piece:?}");
        include(&mut hull,p);
    } }
    eprintln!("the ring {:.3}, the piece {:.3}, its points {:.3}",size(ring),size(piece),size(hull));
    assert!(size(piece) <= 1.5*size(hull),"the piece's box {:.3} against its points' {:.3}",size(piece),size(hull));
    assert!(size(piece) < 0.2*size(ring),"the piece's box {:.3} against the ring's {:.3}",size(piece),size(ring));
    // the helix of the line's foot, and the cut of the plane along the axis holding its ruling there
    let Ssi::Curves(cut) = intersect(&Surface::Plane(Frame::about([10.,0.,0.],[1.,0.,0.])),&s,1e-9) else { panic!("a closed form") };
    let Some(cut) = cut.into_iter().find(|c| c.defined::<cad_kernel::blend::SheetCut>().is_some()) else { panic!("a sheet cut") };
    for c in [cad_kernel::blend::Iso::curve(blend.clone(),0.5),cut] {
        let t = [0.3,0.4];
        let bx = c.bounds(t);
        for k in 0..=32 { let p = c.point(t[0]+(t[1]-t[0])*k as f64/32.); assert!(holds(bx,p),"{}: {p:?} outside {bx:?}",c.kind()) }
        assert!(size(bx) < 0.2*size(ring),"{}'s box {:.3} against the ring's {:.3}",c.kind(),size(bx),size(ring));
    }
}
