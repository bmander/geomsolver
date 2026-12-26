//! **A face whose seam runs aslant holds every point of itself** (#699): a tube cut into twenty
//! alike sectors by a radial sheet screwed about its axis, one of them patterned back into the
//! whole (`pattern::pattern`, as a helical gear is built), has walls whose seam is a helix. Drawn in the wall's
//! parameters such a face is a parallelogram, one turn wide at every height and more than a turn
//! across all of them, so the branch of a point's angle nearest the box's middle is not everywhere
//! the one the loops are drawn on: in the box's two corners the point was read a turn off them, and
//! out of its own face. A ray crossing the wall there missed it, and a point in the tube's hole was
//! read inside the solid, one in its wall outside; a Boolean reads which side of a solid another
//! stands by such points.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,screwed,Profile,ProfileEdge};
use cad_kernel::pattern::pattern;
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use cad_kernel::geom::V;
use std::f64::consts::{PI,TAU};

const COUNT: usize = 20;
const HEIGHT: f64 = 6.;
const RADII: [f64;2] = [6.,22.];

/// The tube on the z axis, `HEIGHT` tall, its seams upright.
fn tube() -> Brep {
    let round = |r: f64,z: f64,h: f64| prism(&disc([0.,0.,z],[0.,0.,1.],r),0.,h).unwrap();
    combined(&round(RADII[1],0.,HEIGHT),&round(RADII[0],-1.,HEIGHT+2.),Op::Cut,0.).unwrap()
}

/// `tube`, patterned from the sector of it a wedge screwed by `lean` over its height cuts.
fn aslant(lean: f64) -> Brep {
    let at = |r: f64,a: f64| -> V { [r*a.cos(),r*a.sin(),-1.] };
    let pitch = TAU/COUNT as f64;
    let corners = [at(2.,0.3),at(30.,0.3),at(30.,0.3+pitch),at(2.,0.3+pitch)];
    let wedge = Profile {names:vec![],origin:corners[0],normal:[0.,0.,1.],loops:vec![
        (0..4).map(|i| ProfileEdge::Line {a:corners[i],b:corners[(i+1)%4]}).collect()]};
    let turn = lean*(HEIGHT+2.)/HEIGHT;
    let wedge = screwed(&wedge,[0.;3],[0.,0.,1.],turn,HEIGHT+2.).unwrap();
    let sector = combined(&tube(),&wedge,Op::Common,0.).unwrap();
    pattern(&sector,[0.;3],[0.,0.,1.],COUNT,1e-6).unwrap_or_else(|e| panic!("leaned {lean}: {e}")).solid
}

/// Every point of the walls is in a wall, and points of the tube, its hole and past its rim are
/// read as their radius says, with the seam leaned either way, and leaned over four of its sectors.
#[test]
fn a_wall_with_a_leaned_seam_holds_every_point_of_itself() {
    for lean in [0.08,-0.08,0.3,1.3] {
        let b = aslant(lean);
        b.check(1e-6).unwrap();
        let at = Located::new(&b,1e-7);
        let walls: Vec<usize> = (0..b.faces().len()).filter(|&f| b.faces()[f].surface.kind() == "cylinder").collect();
        assert_eq!(walls.len(),2,"leaned {lean}: a wall each radius");
        let (mut off,mut wrong,mut read) = (0,0,0);
        for i in 0..720 { for k in 0..12 {
            let (a,z) = ((i as f64+0.31)*PI/360.,(k as f64+0.43)*HEIGHT/12.);
            let p = |r: f64| -> V { [r*a.cos(),r*a.sin(),z] };
            for r in RADII { if !walls.iter().any(|&f| at.face_place(f,p(r)) == Place::In) { off += 1 } }
            for (r,place) in [(RADII[0]-1.,Place::Out),(RADII[0]+1.,Place::In),(RADII[1]-1.,Place::In)] {
                read += 1;
                if at.solid_place(p(r)) != place { wrong += 1 }
            }
        } }
        assert_eq!((off,wrong),(0,0),"leaned {lean}: points of the walls read off them, and points read on the wrong side, of {read}");
    }
}

/// **A solid that stands wholly in such a wall is in it**: small rods clear of every face, whose
/// rays cross the inner wall by its seam's corners, and others round the tube. Cut from the tube each
/// leaves its void, what they share is the rod, and their union is the tube. Those by the corners
/// were read outside: cut they left the tube whole, shared nothing and united stood in it twice,
/// with nothing said, or were refused as kept by one ray and dropped by another.
#[test]
fn a_rod_wholly_in_a_wall_with_a_leaned_seam_is_in_it() {
    let b = aslant(0.3);
    let whole = volume(&b);
    let mut at: Vec<V> = vec![[17.95045981,11.63572152,3.79161413],[18.62803485,11.30763163,4.62831914],
        [15.26718229,14.02951768,3.57193878],[17.75051073,12.49538936,4.41870489],[17.61543913,11.84856440,4.07729427]];
    at.extend((0..36).map(|i| { let a = (i as f64+0.37)*TAU/36.; let r = 7.+(i%5) as f64*3.; [r*a.cos(),r*a.sin(),0.4+(i%6) as f64] }));
    let mut wrong = Vec::new();
    for c in at {
        for h in [0.02,0.1] {
            let rod = prism(&disc([c[0],c[1],c[2]-h],[0.,0.,1.],h),0.,2.*h).unwrap();
            let own = volume(&rod);
            for (op,want) in [(Op::Cut,whole-own),(Op::Common,own),(Op::Union,whole)] {
                match combined(&b,&rod,op,0.) {
                    Ok(out) if (volume(&out)-want).abs() < 1e-6 => {}
                    Ok(out) => wrong.push(format!("{op:?} of {h} at {c:?}: {} for {want}",volume(&out))),
                    Err(m) => wrong.push(format!("{op:?} of {h} at {c:?}: {m}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{} wrong: {:?}",wrong.len(),&wrong[..wrong.len().min(4)]);
}
