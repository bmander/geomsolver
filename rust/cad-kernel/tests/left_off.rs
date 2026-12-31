//! Which contacts a fitted sheet does not run through (`swept::sheet::left_off`).
use cad_kernel::build;
use cad_kernel::nurbs::Net;
use cad_kernel::swept::sheet::{feet_near,left_off,Fitted,Sheet,UNNAMED};

type V = [f64;3];

/// How far the second wall of the V leans from the first (degrees), and its rows' parameter at the
/// corner: a hair under a quarter, so of the five rows the sheet is read at the second stands on the
/// second wall a hair past the corner.
const LEAN: f64 = 76.;
const CORNER: f64 = 0.249;

/// A V of two flat walls a millimetre long and a millimetre wide, its corner along `y` at the origin:
/// the first wall back along `-x`, the second turned back over it by `180° - LEAN`.
fn pinched() -> Fitted {
    let (s,c) = LEAN.to_radians().sin_cos();
    let row = |x: f64,z: f64| vec![[x,0.,z],[x,1.,z]];
    let net = Net::of(1,1,vec![0.,0.,CORNER,1.,1.],vec![0.,0.,1.,1.],vec![row(-1.,0.),row(0.,0.),row(-c,s)],None);
    let face = build::sheet(net).unwrap();
    let sheet = Sheet {bands:vec![(0,UNNAMED)],points:Vec::new(),normals:Vec::new(),times:Vec::new(),rows:2,columns:2,
        withheld:Vec::new(),withheld_normals:Vec::new(),sites:Vec::new(),creases:Vec::new()};
    Fitted {faces:face.clone(),face,sheet,error:0.0025,parted:Vec::new(),patches:Vec::new()}
}

/// **A contact on one side of a pinch in its sheet is on the sheet** (#1864). A hypoid pinion's sheet all
/// but folds beside its flank's root, and the search for a contact's foot, begun at the nearest node of
/// a grid, settled on the pinch's far side: 9.5 µm off and turned 76 degrees, within the 11.8 µm a
/// local foot was trusted to and the 10 µm bar, but not its normal's. Twelve contacts of 166,159 were
/// called another patch of the envelope, no sheet could be laid over them, and the pinion was refused.
/// Here the same on a V: the contact on its first wall, 9.5 µm from the second, the grid's nearest node
/// on the second. One that is truly off, by its distance or its normal, is still said to be.
#[test]
fn a_contact_beside_a_pinch_is_on_its_own_side_of_it() {
    let fitted = pinched();
    // four times the sheet's error is the bar, 0.01; the local search is trusted to 0.012
    let unit = 2.4;
    let up: V = [0.,0.,1.];
    let beside = 0.0095/LEAN.to_radians().sin();
    let contact = [-beside,0.5,0.];
    // the foot a search from that node settles on: near enough to be trusted, and on the wrong wall
    let (n,gap) = feet_near(&fitted.face,&[contact],&[[0.25,0.5]],0.005*unit)[0].unwrap();
    assert!((gap-0.0095).abs() < 1e-9 && n[2].abs() < 0.25,"{gap} off, normal {n:?}");
    assert_eq!(left_off(&fitted,&[(contact,up)],unit,None),Vec::<usize>::new());
    let contacts = [([-0.5,0.5,0.],up),([-0.5,0.5,-0.02],up),([-0.5,0.5,0.],[1.,0.,0.]),([-beside,0.5,-0.02],up),([-beside,0.5,-0.005],up)];
    assert_eq!(left_off(&fitted,&contacts,unit,None),[1,2,3]);
}
