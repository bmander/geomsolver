//! **A fill's flat stands on the faces it lies along** (#1915): past the edge a face ends at, nothing
//! beyond, the flat would stand in the air, so it is refused by that face and how low it ends; one
//! that stops short of the edge all along is built, whatever the faces are — traced, turned, planes.
//! A convex edge's flat takes material off, and is asked nothing.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::flat_along;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::{About,KernelError};
use crate::common::close;
use crate::brep::{block,rod};

/// A barrel of radius 40 along x, and on it a rib 8 thick whose end leans, from (80, 0) up to its top
/// at (100, `high`): `high − 40` over the barrel in its middle, and more at its corners, the barrel
/// falling away from it there.
fn leaning(high: f64) -> Brep {
    let circle = ProfileEdge::Arc {frame:Frame::new([0.;3],[1.,0.,0.],[0.,0.,-1.]),r:40.,span:None};
    let mut nose = prism(&Profile {origin:[0.;3],normal:[1.,0.,0.],loops:vec![vec![circle]],names:vec![]},0.,140.).unwrap();
    nose.rename_faces(|_,n| *n = "nose".into());
    let p = [[40.,0.,0.],[80.,0.,0.],[100.,0.,high],[40.,0.,80.]];
    let sides = (0..4).map(|i| ProfileEdge::Line {a:p[i],b:p[(i+1)%4]}).collect();
    let mut rib = prism(&Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![sides],
        names:vec![["foot","end","top","back"].map(String::from).to_vec()]},-4.,4.).unwrap();
    rib.rename_faces(|_,n| *n = format!("rib {n}").into());
    combined(&nose,&rib,Op::Union,0.).unwrap()
}

/// The fill of `legs` along the edge of `b` nearest `at`, and `b` with it put on.
fn filled(b: &Brep,at: V,leg: f64) -> Result<Brep,KernelError> {
    let piece = flat_along(b,at,[leg;2],None,tolerance(b.size()))?;
    piece.check(1e-6).unwrap();
    let whole = combined(b,&piece,Op::Union,0.).unwrap();
    whole.check(1e-6).unwrap();
    assert!(volume(&whole) > volume(b));
    Ok(whole)
}

/// Refused by `short`, the face the flat would stand past, naming the edge's height `reaches`.
fn refused(b: &Brep,at: V,leg: f64,short: &str,reaches: &str) {
    let e = filled(b,at,leg).err().unwrap_or_else(|| panic!("{leg}: built"));
    assert!(e.msg.contains("is wider than") && e.msg.contains("stand in the air"),"{leg}: {e}");
    assert!(e.msg.contains(reaches),"{leg}: {e}");
    let [About::Face(f)] = e.about[..] else { panic!("{leg}: about {:?}",e.about) };
    assert_eq!(b.faces()[f].name.to_string(),short,"{leg}");
}

/// Along a crease no line carries, the rib's end lowest in its middle: its corners stand higher than
/// the flat meets it, and it is refused all the same.
#[test]
fn a_flat_past_a_leaning_end_lower_in_its_middle_than_at_its_corners_is_refused() {
    let b = leaning(40.5);
    let foot = [80.+20.*40./40.5,0.,40.];
    filled(&b,foot,0.4).unwrap();
    for leg in [0.55,0.6,0.7,2.] { refused(&b,foot,leg,"rib end","0.5 off `nose`"); }
    filled(&leaning(43.),[80.+20.*40./43.,0.,40.],2.).unwrap();
}

/// Round a boss on a disc, whose floor about it is 0.5 wide: the flat turned about their axis.
#[test]
fn a_flat_round_a_boss_past_its_floors_rim_is_refused() {
    let mut disc = rod([0.;3],5.5,[0.,2.]);
    disc.rename_faces(|_,n| *n = format!("disc {n}").into());
    let mut boss = rod([0.;3],5.,[1.,8.]);
    boss.rename_faces(|_,n| *n = format!("boss {n}").into());
    let b = combined(&disc,&boss,Op::Union,0.).unwrap();
    filled(&b,[5.,0.,2.],0.4).unwrap();
    let floor = b.faces().iter().find(|f| f.name.to_string().starts_with("disc")
        && f.loops.len() == 2 && f.surface.implicit([5.2,0.,2.]).abs() < 1e-9).unwrap().name.to_string();
    refused(&b,[5.,0.,2.],0.6,&floor,"0.5 off");
}

/// Between two planes, a ledge 0.5 wide under a wall. And the wall's own top edge, convex, over a wall
/// 0.5 thick: nothing asked, its flat taking off what is there.
#[test]
fn a_flat_past_a_ledge_is_refused_and_a_convex_one_is_not_asked() {
    let ledge = |wide: f64| {
        let mut b = combined(&block([0.;3],[10.,10.,2.]),&block([0.,0.,1.],[10.-wide,10.,8.]),Op::Union,0.).unwrap();
        b.rename_faces(|i,n| *n = format!("face {i}").into()); b
    };
    let b = ledge(0.5);
    let floor = b.faces().iter().find(|f| f.surface.implicit([9.7,5.,2.]).abs() < 1e-9).unwrap().name.to_string();
    let whole = filled(&b,[9.5,5.,2.],0.4).unwrap();
    close(volume(&whole),volume(&b)+0.5*0.4*0.4*10.);
    refused(&b,[9.5,5.,2.],0.6,&floor,"0.5 off");
    let edge = flat_along(&b,[9.5,5.,8.],[1.;2],None,tolerance(b.size())).unwrap();
    close(volume(&combined(&b,&edge,Op::Cut,0.).unwrap()),volume(&b)-0.5*10.);
}
