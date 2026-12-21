//! **A ball rolled on across seams to where a face cuts its crease off, or round a loop that
//! closes** (#1154 item 2): a block slanted along a leaning axis — a rounded rectangle in the plane
//! square to the axis swept along it, cut by two level planes — so each straight wall goes on
//! tangent into a corner whose axis leans, and the ball's contact with the wall crosses the seam in
//! another section than the crease's vertex. Its top rim (or, as a pocket, its floor's crease)
//! runs round across eight such seams and closes; its half on one side of a plane of its symmetry
//! runs from that plane across four of them back to it, rolled on past both ends and cut off there
//! by the plane. Each is one canal.
//!
//! The closed form is Steiner's, apart from the kernel: the block is convex and its sides smooth,
//! so rounding its top rim takes away what opening it by the ball takes there, half of what opening
//! it takes in all (its bottom rim the same by its central symmetry), and its half's a quarter (by
//! its mirror). The opening is its inner parallel body grown, `V + S r + M r² + 4πr³/3`, the inner
//! body the block of the profile shrunk by `r` between planes `r` closer: `M` its sides' mean
//! curvature (the corners' cylinders') and half its rims' exterior angles along them, the corners'
//! angles integrated round their ellipses (periodic, by the trapezoid rule to rounding).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

/// The profile's half widths along the lean and across it, its corners' radius, the lean, the
/// block's half height and the ball's radius.
const A: f64 = 30.;
const B: f64 = 20.;
const R: f64 = 10.;
const LEAN: f64 = 10.;
const H: f64 = 15.;
const BALL: f64 = 3.;

fn named(mut s: Brep) -> Brep { s.rename_faces(|i,n| *n = format!("face {i}").into()); s }

/// The rounded rectangle swept along the axis leaning `LEAN` degrees in x, far past both planes.
fn slanted() -> Brep {
    let beta = LEAN.to_radians();
    let axis = [beta.sin(),0.,beta.cos()];
    let e1 = [beta.cos(),0.,-beta.sin()];
    let at = |u: f64,v: f64| [u*e1[0],v,u*e1[2]];
    let arc = |c: [f64;3],from: f64| ProfileEdge::Arc {frame:Frame::new(c,axis,e1),r:R,span:Some([from,from+PI/2.])};
    let line = |p: [f64;3],q: [f64;3]| ProfileEdge::Line {a:p,b:q};
    let loop_ = vec![
        line(at(-A+R,-B),at(A-R,-B)),arc(at(A-R,-B+R),-PI/2.),
        line(at(A,-B+R),at(A,B-R)),arc(at(A-R,B-R),0.),
        line(at(A-R,B),at(-A+R,B)),arc(at(-A+R,B-R),PI/2.),
        line(at(-A,B-R),at(-A,-B+R)),arc(at(-A+R,-B+R),PI)];
    prism(&Profile {names:vec![],origin:[0.;3],normal:axis,loops:vec![loop_]},-40.,40.).unwrap()
}

/// What rounding the top rim of the block's half takes away, by Steiner's formula (the whole
/// rim's twice that).
fn steiners() -> f64 {
    let (cb,sb) = (LEAN.to_radians().cos(),LEAN.to_radians().sin());
    let area = |a: f64,b: f64,r: f64| 4.*a*b-(4.-PI)*r*r;
    let perimeter = |a: f64,b: f64,r: f64| 4.*a+4.*b-(8.-2.*PI)*r;
    let whole = area(A,B,R)/cb*2.*H;
    // the inner parallel body: the profile shrunk by the ball, between planes the ball closer
    let (a,b,r,h) = (A-BALL,B-BALL,R-BALL,H-BALL);
    let slant = 2.*h/cb;
    let v = area(a,b,r)/cb*2.*h;
    let s = 2.*area(a,b,r)/cb+perimeter(a,b,r)*slant;
    // a corner's rim: the ellipse `(r cos t / cos β, r sin t)`, its exterior angle `acos(−cos t sin β)`
    let n = 4096;
    let corners: f64 = (0..n).map(|i| {
        let t = 2.*PI*i as f64/n as f64;
        (-t.cos()*sb).acos()*r*((t.sin()/cb).powi(2)+t.cos().powi(2)).sqrt()
    }).sum::<f64>()*2.*PI/n as f64;
    // the corners' cylinders, `π` along the slant; the walls' rims, square (across the lean) and
    // `π/2 ± β` (along it, either side summing to `π`); both rims
    let m = PI*slant+PI*2.*(a-r)/cb+PI*2.*(b-r)+corners;
    let opened = v+s*BALL+m*BALL*BALL+4./3.*PI*BALL.powi(3);
    (whole-opened)/4.
}

/// The block's half on the side of y = 0 its rim is rolled along, rounded: as much taken away as
/// Steiner's formula says, the result sound.
#[test]
fn a_rim_rolled_on_across_leaning_corners_and_cut_off_by_a_plane_is_steiners() {
    let h = H;
    let whole = combined(&slanted(),&block([-100.,-100.,-h],[100.,100.,h]).unwrap(),Op::Common,0.).unwrap();
    let half = named(combined(&whole,&block([-100.,0.,-h],[100.,100.,h]).unwrap(),Op::Common,0.).unwrap());
    let at = [H*LEAN.to_radians().tan(),B,H];
    let rolled = cad_kernel::roll(&half,at,BALL,tolerance(half.size())).unwrap();
    assert_eq!(rolled.trims.len(),2);
    let rounded = combined(&half,&rolled.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    let (got,want) = (volume(&half)-volume(&rounded),steiners());
    assert!(((got-want)/want).abs() < 1e-7,"took {got}, Steiner's {want}");
}

/// A pocket of the slanted block's shape in a plate, its floor's crease rolled from y = 0 round to
/// y = 0: as much filled as the block's rim took (its floor is the block's bottom rim).
#[test]
fn a_pocket_floor_rolled_on_across_leaning_corners_and_cut_off_by_a_plane_is_steiners() {
    let h = H;
    let cutter = combined(&slanted(),&block([-100.,-100.,-h],[100.,100.,h+5.]).unwrap(),Op::Common,0.).unwrap();
    let pocket = named(combined(&block([-60.,0.,-h-10.],[60.,40.,h]).unwrap(),&cutter,Op::Cut,0.).unwrap());
    let at = [-H*LEAN.to_radians().tan(),B,-H];
    let rolled = cad_kernel::roll(&pocket,at,BALL,tolerance(pocket.size())).unwrap();
    assert!(rolled.concave);
    let filled = combined(&pocket,&rolled.piece,Op::Union,0.).unwrap();
    filled.check(1e-7).unwrap();
    let (got,want) = (volume(&filled)-volume(&pocket),steiners());
    assert!(((got-want)/want).abs() < 1e-7,"filled {got}, Steiner's {want}");
}

/// The block cut by its two level planes, its faces named.
fn whole(above: f64) -> Brep {
    named(combined(&slanted(),&block([-100.,-100.,-H],[100.,100.,H+above]).unwrap(),Op::Common,0.).unwrap())
}

/// The whole block's top rim, rolled from the middle of a wall and from the middle of a corner:
/// one canal round, closing on itself, as much taken away either way as Steiner's formula says.
#[test]
fn a_rim_rolled_on_across_leaning_corners_round_a_loop_is_steiners() {
    let block = whole(0.);
    let tol = tolerance(block.size());
    let (beta,c) = (LEAN.to_radians(),std::f64::consts::FRAC_1_SQRT_2);
    // a wall's middle, and the north-east corner's (its ellipse at the top, `R / cos β` along x)
    let corner = [(A-R)/beta.cos()+H*beta.tan()+R*c/beta.cos(),B-R+R*c,H];
    let mut took = Vec::new();
    for at in [[H*beta.tan(),B,H],corner] {
        let rolled = cad_kernel::roll(&block,at,BALL,tol).unwrap();
        assert!(rolled.trims.is_empty());
        let rounded = combined(&block,&rolled.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        took.push(volume(&block)-volume(&rounded));
    }
    let want = 2.*steiners();
    for got in &took { assert!(((got-want)/want).abs() < 1e-8,"took {got}, Steiner's {want}"); }
    assert!((took[0]-took[1]).abs() <= 1e-9*want,"{took:?}: one canal whichever run is asked");
}

/// A pocket of the slanted block's shape in a plate, its floor's crease rolled round: as much
/// filled as the block's rim took.
#[test]
fn a_pocket_floor_rolled_on_across_leaning_corners_round_a_loop_is_steiners() {
    let pocket = named(combined(&block([-60.,-40.,-H-10.],[60.,40.,H]).unwrap(),&whole(5.),Op::Cut,0.).unwrap());
    let at = [-H*LEAN.to_radians().tan(),B,-H];
    let rolled = cad_kernel::roll(&pocket,at,BALL,tolerance(pocket.size())).unwrap();
    assert!(rolled.concave);
    let filled = combined(&pocket,&rolled.piece,Op::Union,0.).unwrap();
    filled.check(1e-7).unwrap();
    let (got,want) = (volume(&filled)-volume(&pocket),2.*steiners());
    assert!(((got-want)/want).abs() < 1e-8,"filled {got}, Steiner's {want}");
}

/// The slanted block's shape with its corners sharp: its profile's rectangle swept along the axis
/// leaning `LEAN` degrees in x, far past both planes.
fn sharp() -> Brep {
    let beta = LEAN.to_radians();
    let axis = [beta.sin(),0.,beta.cos()];
    let e1 = [beta.cos(),0.,-beta.sin()];
    let at = |u: f64,v: f64| [u*e1[0],v,u*e1[2]];
    let line = |p: [f64;3],q: [f64;3]| ProfileEdge::Line {a:p,b:q};
    let loop_ = vec![line(at(-A,-B),at(A,-B)),line(at(A,-B),at(A,B)),line(at(A,B),at(-A,B)),line(at(-A,B),at(-A,-B))];
    prism(&Profile {names:vec![],origin:[0.;3],normal:axis,loops:vec![loop_]},-40.,40.).unwrap()
}

/// **A side split into pieces of one surface rolls as the side whole** (#1161): a pocket cut with
/// sharp corners in a plate and each corner filled again by what lies between the sharp corner and
/// the round one — as a concave round's piece fills a corner, its cap on the face its run was cut
/// off by — is the pocket of the slanted block's shape, but the plate's top is split at each
/// corner along the sharp corner's rim, which runs on from the wall's rim tangent to it at the seam
/// into the corner. The top rim rolled round the loop takes as much as it takes from the pocket cut
/// whole; read as a seam the ball crosses, the split was refused as running along the crease.
#[test]
fn a_pocket_rim_whose_top_is_split_at_its_corners_rolls_as_the_top_whole() {
    let plate = || block([-60.,-40.,-H-10.],[60.,40.,H]).unwrap();
    let level = |s: &Brep| combined(s,&block([-100.,-100.,-H],[100.,100.,H+5.]).unwrap(),Op::Common,0.).unwrap();
    let whole_cut = named(combined(&plate(),&whole(5.),Op::Cut,0.).unwrap());
    let corners = combined(&level(&sharp()),&level(&slanted()),Op::Cut,0.).unwrap();
    let corners = combined(&corners,&plate(),Op::Common,0.).unwrap();
    let split = combined(&combined(&plate(),&level(&sharp()),Op::Cut,0.).unwrap(),&corners,Op::Union,0.).unwrap();
    let split = named(split);
    assert!((volume(&split)-volume(&whole_cut)).abs() < 1e-9*volume(&whole_cut));
    // apart from the kernel: the plate's top is more than one face, all on its plane
    let tops = split.faces().iter().filter(|f| matches!(f.surface,cad_kernel::geom::Surface::Plane(fr)
        if (fr.o[2]-H).abs() < 1e-9 && fr.z[2].abs() > 1.-1e-12)).count();
    assert!(tops > 1,"the top is {tops} face");
    let at = [H*LEAN.to_radians().tan(),B,H];
    let took = |s: &Brep| {
        let rolled = cad_kernel::roll(s,at,BALL,tolerance(s.size())).unwrap();
        assert!(!rolled.concave && rolled.trims.is_empty());
        let rounded = combined(s,&rolled.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        volume(s)-volume(&rounded)
    };
    let (got,want) = (took(&split),took(&whole_cut));
    assert!(want > 0. && ((got-want)/want).abs() < 1e-9,"took {got} from the split top, {want} from the whole");
}

/// A rounded rectangle's prism standing upright (the profile's half widths `A` and `B`, its corners
/// `R`), its top a bump swept along y: an arc of radius 60 over the middle, 24° of it, going on
/// tangent into a plane down either way — so its top rim crosses the bump's two seams on each of
/// its long sides, and the ball's contact with the top crosses each in another section than the
/// crease's vertex (the plan's corners there too, the top sloping along the rim).
fn bumped() -> Brep {
    let (rt,half) = (60.,12f64.to_radians());
    let centre = [0.,0.,H-rt];
    let arc_at = |phi: f64| [rt*phi.cos(),0.,centre[2]+rt*phi.sin()];
    let (right,left) = (arc_at(PI/2.-half),arc_at(PI/2.+half));
    // down the tangent from each end of the arc to x = ±50
    let slope = half.tan();
    let down = |p: [f64;3],x: f64| [x,0.,p[2]-slope*(x.abs()-p[0].abs())];
    let (far_r,far_l) = (down(right,50.),down(left,-50.));
    let line = |p: [f64;3],q: [f64;3]| ProfileEdge::Line {a:p,b:q};
    let top = vec![
        line(far_l,left),
        ProfileEdge::Arc {frame:Frame::new(centre,[0.,-1.,0.],[1.,0.,0.]),r:rt,span:Some([PI/2.-half,PI/2.+half])},
        line(right,far_r),line(far_r,[50.,0.,-20.]),line([50.,0.,-20.],[-50.,0.,-20.]),line([-50.,0.,-20.],far_l)];
    let top = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,1.,0.],loops:vec![top]},-60.,60.).unwrap();
    let (z,x) = ([0.,0.,1.],[1.,0.,0.]);
    let at = |u: f64,v: f64| [u,v,0.];
    let arc = |c: [f64;3],from: f64| ProfileEdge::Arc {frame:Frame::new(c,z,x),r:R,span:Some([from,from+PI/2.])};
    let plan = vec![
        line(at(-A+R,-B),at(A-R,-B)),arc(at(A-R,-B+R),-PI/2.),
        line(at(A,-B+R),at(A,B-R)),arc(at(A-R,B-R),0.),
        line(at(A-R,B),at(-A+R,B)),arc(at(-A+R,B-R),PI/2.),
        line(at(-A,B-R),at(-A,-B+R)),arc(at(-A+R,-B+R),PI)];
    let plan = prism(&Profile {names:vec![],origin:[0.;3],normal:z,loops:vec![plan]},-10.,40.).unwrap();
    named(combined(&plan,&top,Op::Common,0.).unwrap())
}

/// **A side the crease comes back onto is a strip of its own each time** (#1154 item 2): the
/// bumped block's top rim runs round across the plan's corners and the bump's seams, its top side
/// on the bump's arc, its plane down to the right, the arc again, the plane down to the left — the
/// arc a side twice, once along each long wall. Rolled round from a run whose ball crosses a
/// corner's seam aslant, it is one canal, and takes as much as
/// rounding the block's halves either side of its mirror plane y = 0 takes (each a crease cut off
/// by the plane, its top side crossing each face once); refused before as going on back onto a
/// face it left.
#[test]
fn a_rim_whose_top_side_comes_back_onto_a_face_rolls_round_as_its_halves() {
    let block = bumped();
    // (on the long side, on the plane down to the right, between the bump's seam and the plan's
    // corner: a run whose ball's contact crosses the corner's seam aslant)
    let (rt,half) = (60.,12f64.to_radians());
    let at = [16.,B,H-rt+rt*half.cos()-half.tan()*(16.-rt*half.sin())];
    let took = |s: &Brep,trims: usize| {
        let rolled = cad_kernel::roll(s,at,2.,tolerance(s.size())).unwrap();
        assert_eq!(rolled.trims.len(),trims);
        let rounded = combined(s,&rolled.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        volume(s)-volume(&rounded)
    };
    let whole = took(&block,0);
    let half = named(combined(&block,&cad_kernel::build::block([-100.,0.,-50.],[100.,100.,50.]).unwrap(),Op::Common,0.).unwrap());
    let halves = 2.*took(&half,2);
    assert!(whole > 0. && ((whole-halves)/whole).abs() < 1e-7,"took {whole} round, {halves} as its halves");
}

/// **What cuts a crease off at an end is cut about that end alone**: the slanted block's half,
/// kept within a cylinder about an upright axis at (10, 80) of radius 78.5 or wherever x < 0 — so
/// the cylinder cuts its top rim off on the far wall, at y ≈ 5, and bounds nothing on the near
/// side, where the rim passes outside it, down to the mirror plane — rolled from the mirror plane
/// round to the cylinder. On the near side it is the half's own round, which the cylinder leaves
/// whole: what lies there of the two agrees. Cut by the cylinder's whole solid, the near side's
/// canal was cut away where it passes outside (Benchy's band, its stern outside a carrier's
/// cylinder and within the aft block).
#[test]
fn a_crease_cut_off_by_a_face_bounding_the_body_about_its_end_alone_is_cut_there_alone() {
    let half = named(combined(&whole(0.),&block([-100.,0.,-H],[100.,100.,H]).unwrap(),Op::Common,0.).unwrap());
    let ring = |from: f64| ProfileEdge::Arc {frame:Frame::new([10.,80.,-50.],[0.,0.,1.],[1.,0.,0.]),r:78.5,span:Some([from,from+PI])};
    let cylinder = prism(&Profile {names:vec![],origin:[0.,0.,-50.],normal:[0.,0.,1.],loops:vec![vec![ring(0.),ring(PI)]]},0.,100.).unwrap();
    let within = combined(&cylinder,&block([-150.,-150.,-60.],[0.,250.,60.]).unwrap(),Op::Union,0.).unwrap();
    let cut = named(combined(&half,&within,Op::Common,0.).unwrap());
    assert!(volume(&cut) < volume(&half)-1.,"the cylinder cuts the half");
    let at = [H*LEAN.to_radians().tan(),B,H];
    let rounded = |s: &Brep,trims: usize| {
        let rolled = cad_kernel::roll(s,at,BALL,tolerance(s.size())).unwrap();
        assert_eq!(rolled.trims.len(),trims);
        let rounded = combined(s,&rolled.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        rounded
    };
    // (the near side, x < −5, of each)
    let near = |s: &Brep| volume(&combined(s,&block([-100.,-100.,-50.],[-5.,100.,50.]).unwrap(),Op::Common,0.).unwrap());
    let (got,want) = (near(&rounded(&cut,2)),near(&rounded(&half,2)));
    assert!(((got-want)/want).abs() < 1e-9,"the near side {got}, the half's {want}");
}
