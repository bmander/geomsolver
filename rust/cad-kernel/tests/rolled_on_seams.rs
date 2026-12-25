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

/// What a bore of radius `bore` square into the wall, its axis at `deep`, takes of the rim's round: its
/// width by the round's depth into the wall, from where the ball touches the wall up to the bore's
/// top, by the angle round the bore.
fn bores(bore: f64,deep: f64) -> f64 {
    let from = ((H-BALL-deep)/bore).asin();
    let (n,w) = (4000,(PI/2.-from)/4000.);
    (0..n).map(|i| {
        let a = from+(i as f64+0.5)*w;
        let up = deep+bore*a.sin()-(H-BALL);
        2.*(bore*a.cos()).powi(2)*(BALL-(BALL*BALL-up*up).sqrt())*w
    }).sum()
}

/// **An open convex rim rolled on across seams over a hole in its side is the rim rounded and then
/// bored** (#948): the half block's wall is bored to a millimetre under its rim, past where the ball
/// touches the wall. What the round takes is Steiner's less what the bore had taken of it, by
/// quadrature, and the body is the one bored after. A plain block's one straight edge over the same
/// hole is refused: rolled between its two faces alone, the ball is held to the wall.
#[test]
fn an_open_convex_rim_rolled_over_a_hole_in_its_side_is_the_rim_rounded_and_then_bored() {
    use cad_kernel::build::disc;
    let (bore,deep,x) = (3.,H-4.,H*LEAN.to_radians().tan());
    let hole = prism(&disc([x,B-10.,deep],[0.,1.,0.],bore),0.,20.).unwrap();
    let cut = |s: &Brep,by: &Brep| combined(s,by,Op::Cut,0.).unwrap();
    let half = named(combined(&whole(0.),&block([-100.,0.,-H],[100.,100.,H]).unwrap(),Op::Common,0.).unwrap());
    let bored = named(cut(&half,&hole));
    let rolled = |s: &Brep| cad_kernel::roll(s,[x+8.,B,H],BALL,tolerance(s.size()));
    let rounded = cut(&bored,&rolled(&bored).unwrap().piece);
    rounded.check(1e-6).unwrap();
    let missing = bores(bore,deep);
    assert!(missing > 0.1,"{missing}");
    let (got,want) = (volume(&bored)-volume(&rounded),steiners()-missing);
    assert!((got-want).abs() < 1e-3*missing,"took {got}, Steiner's less the bore's {want}, the bore's {missing}");
    let after = cut(&cut(&half,&rolled(&half).unwrap().piece),&hole);
    assert!((volume(&after)-volume(&rounded)).abs() < 1e-3*missing,"bored after {}, before {}",volume(&after),volume(&rounded));
    let plain = block([-40.,0.,-H],[40.,B,H]).unwrap();
    rolled(&named(plain.clone())).unwrap();
    let refused = rolled(&named(cut(&plain,&hole))).err().expect("refused over the hole").to_string();
    assert!(refused.contains("can hold"),"{refused}");
}

/// **A convex rim closed round a loop, over a hole in its side, is the rim rounded and then bored**
/// (#948): the whole block's, over the bore of the gate above, held to twice Steiner's less what the
/// bore had taken. A hole is told from a wall that is not there: refused are a slot of the bore's
/// width cut on down through the block's foot, where the wall ends; a boss on the wall where the
/// ball touches it; a post standing in the bore, out past the wall; and the bore with its lip
/// rounded, which is not the rim rounded and then bored.
#[test]
fn a_closed_convex_rim_rolled_over_a_hole_in_its_side_is_the_rim_rounded_and_then_bored() {
    use cad_kernel::build::disc;
    let x = H*LEAN.to_radians().tan();
    let rod = |r: f64,from: f64,to: f64| prism(&disc([x,from,H-4.],[0.,1.,0.],r),0.,to-from).unwrap();
    let block_ = whole(0.);
    let rolled = |s: &Brep| cad_kernel::roll(s,[x+8.,B,H],BALL,tolerance(s.size()));
    let cut = |s: &Brep,by: &Brep| combined(s,by,Op::Cut,0.).unwrap();
    let bored = named(cut(&block_,&rod(3.,B-10.,B+10.)));
    let rounded = cut(&bored,&rolled(&bored).unwrap().piece);
    rounded.check(1e-6).unwrap();
    let (got,want) = (volume(&bored)-volume(&rounded),2.*steiners()-bores(3.,H-4.));
    assert!((got-want).abs() < 1e-6*want,"took {got}, Steiner's less the bore's {want}");
    let slot = block([x-3.,B-10.,-H-5.],[x+3.,B+10.,H-1.]).unwrap();
    let joined = |s: &Brep,by: &Brep| combined(s,by,Op::Union,0.).unwrap();
    let lip = cad_kernel::roll(&bored,[x,B,H-7.],0.4,tolerance(bored.size())).unwrap();
    let lipped = cut(&bored,&lip.piece);
    for (what,body) in [("slot",cut(&block_,&slot)),("boss",joined(&block_,&rod(3.,B-5.,B+5.))),
        ("post",joined(&bored,&rod(2.,B-12.,B+5.))),("lip",lipped)] {
        let refused = rolled(&named(body)).err().unwrap_or_else(|| panic!("the {what} is rolled over")).to_string();
        assert!(refused.contains("crosses their seam"),"{what}: {refused}");
    }
}

/// **So is one between two faces alone, crossing no seam** (#948): a drum's rim over a bore through its
/// top, a blind one and a slot, each short of the rim and under the ball, once refused for want of the
/// top there. And with a post standing in the bore clear of the ball, what the round takes is the same.
/// Refused: a boss where the ball touches the top, the bore with its lip rounded, and a bore in the
/// drum's side, whose wall goes round.
#[test]
fn a_drums_rim_rolled_over_a_hole_in_its_top_is_the_rim_rounded_and_then_bored() {
    use cad_kernel::build::disc;
    let rod = |x: f64,r: f64,from: f64,to: f64| prism(&disc([x,0.,from],[0.,0.,1.],r),0.,to-from).unwrap();
    let cut = |s: &Brep,by: &Brep| combined(s,by,Op::Cut,0.).unwrap();
    let joined = |s: &Brep,by: &Brep| combined(s,by,Op::Union,0.).unwrap();
    let rolled = |s: &Brep| cad_kernel::roll(s,[-30.,0.,20.],3.,tolerance(s.size()));
    let drum = named(rod(0.,30.,0.,20.));
    let round = cut(&drum,&rolled(&drum).unwrap().piece);
    let bore = rod(24.5,4.,-1.,21.);
    for (what,hole) in [("bore",bore.clone()),("blind",rod(24.5,4.,12.,21.)),("slot",block([22.,-4.,10.],[28.5,4.,21.]).unwrap())] {
        let bored = named(cut(&drum,&hole));
        let rounded = cut(&bored,&rolled(&bored).unwrap_or_else(|e| panic!("{what}: {e}")).piece);
        rounded.check(1e-6).unwrap();
        let (got,want) = (volume(&rounded),volume(&cut(&round,&hole)));
        assert!((got-want).abs() < 1e-9*want,"{what}: rounded over it {got}, bored after {want}");
    }
    let bored = named(cut(&drum,&bore));
    let took = |s: &Brep| volume(s)-volume(&cut(s,&rolled(s).unwrap().piece));
    let posted = named(joined(&bored,&rod(24.5,2.,0.,25.)));
    assert!((took(&posted)-took(&bored)).abs() < 1e-6*took(&bored));
    let lip = cad_kernel::roll(&bored,[20.5,0.,20.],0.4,tolerance(bored.size())).unwrap();
    let side = prism(&disc([0.,0.,15.],[1.,0.,0.],3.),0.,40.).unwrap();
    for (what,body) in [("boss",joined(&drum,&rod(24.5,4.,10.,25.))),("lip",cut(&bored,&lip.piece)),("side",cut(&drum,&side))] {
        let refused = rolled(&named(body)).err().unwrap_or_else(|| panic!("the {what} is rolled over")).to_string();
        assert!(refused.contains("can hold"),"{what}: {refused}");
    }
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

/// **Past a cut end, the ball rolls on against the faces its contact goes on into** (#1154 item
/// 2c): a convex profile in x–z — a foot at 80° rounded 4 into a ramp at 50°, the ramp rounded 3
/// into a bow at 15° — swept along y and cut by a plane leaning 10° off y = 5 about z, whose crease
/// with the foot, its round and the ramp is one smooth crease, aslant to their seams; a plane
/// meeting that crease at 4°, and leaning off both its faces by about half the turn between them,
/// cuts it off 1.2 short of the ramp's seam into its round (Benchy's band, its ramp cut off by a
/// carrier's cylinder short of the knuckle into its bow).  The ball rolled on past the cut stands
/// against the round and then the bow as its contact crosses into them, not against the ramp's
/// plane run on into the air: beyond the cut, as before it, a point is taken away just where it
/// stands more than the ball's radius from every centre within both sides — `C`, where the profile
/// is at least the radius deep and the leaning plane at least the radius off, read here by its two
/// faces and the spine they meet in.  Checked over points about the crease's end and on past it as
/// far as the cut leaves anything to take, clear of every boundary.
#[test]
fn past_a_cut_end_the_ball_rolls_on_against_the_faces_its_contact_goes_on_into() {
    rolled_past_a_cut(Past {ramp:12.,cut:10.8,bow_to:40.,on:14.8,untouched:None,stretch:false});
}

/// **Past a cut end, the ball rolls on until its whole section lies beyond the cut, and no farther**:
/// the profile of `past_a_cut_end_the_ball_rolls_on_against_the_faces_its_contact_goes_on_into`
/// with a ramp 40 long, cut at 4° 30 short of its knuckle — far enough that the cut leaves nothing
/// of the corner by the knuckle — and the crease, turned 35° there, crossing back into the cut's
/// side 5 into the bow, a run of its own from there.  `4 r` over the sine of 4° is 57 past the cut,
/// well into that run: rolled that far, the ramp's piece took the bow's round off with it, to a cap
/// 20 into the bow.  Rolled until its section lies past the cut, 23 on, it takes what the field
/// takes of the ramp's run and nothing of the bow's: over points from the crease's end to 50 past
/// it, a point before the knuckle is taken just where it stands more than the ball's radius from
/// every centre, and one past it not at all.
#[test]
fn past_a_cut_end_the_ball_rolls_on_until_its_section_lies_past_the_cut() {
    rolled_past_a_cut(Past {ramp:40.,cut:10.,bow_to:100.,on:50.,untouched:Some(30.),stretch:false});
}

/// **A run that ends where a face cuts a smooth crease off keeps the canal rolled on past it** (a
/// recipe's rolled run along a whole crease, `Whole`): the run's stretch of the one canal is what
/// lies within the box its edges stand in, grown by the piece's reach — and at the crease's cut
/// end the box takes in the canal on past the vertex to its cap.  The body of
/// `past_a_cut_end_the_ball_rolls_on_until_its_section_lies_past_the_cut`, its run the crease's
/// last millimetre before the cut at 4°: its stretch, built by the recipe, is the canal cut at
/// the run's other end, to 1e-7 — the round standing within the cut 23 on is the run's (13% of
/// it left out before, the box keeping 3.5 on: Benchy's band, its knuckle's run a few hundredths
/// long before a carrier's cylinder cuts it off, the field reading the sliver past it).
#[test]
fn a_run_cut_off_by_a_face_keeps_the_canal_rolled_on_past_its_end() {
    rolled_past_a_cut(Past {ramp:40.,cut:10.,bow_to:100.,on:50.,untouched:Some(30.),stretch:true});
}

/// The body of the gates above: a ramp `ramp` long, cut `cut` along it, a bow to `x = bow_to`;
/// points checked from 2 short of the cut to `on` past it, and from `untouched` past it none taken;
/// or (`stretch`) the recipe's stretch of the canal for the crease's last millimetre.
struct Past { ramp: f64,cut: f64,bow_to: f64,on: f64,untouched: Option<f64>,stretch: bool }

fn rolled_past_a_cut(Past {ramp: ramp_length,cut: cut_at,bow_to,on: span,untouched,stretch}: Past) {
    use cad_kernel::{Located,Place};
    type V = [f64;3];
    const BALL: f64 = 1.;
    let deg = |a: f64| a.to_radians();
    let dir = |a: f64| [deg(a).cos(),deg(a).sin()];
    let right = |a: f64| [deg(a).sin(),-deg(a).cos()];
    let on = |c: [f64;2],r: f64,phi: f64| [c[0]+r*deg(phi).cos(),c[1]+r*deg(phi).sin()];
    let ahead = |p: [f64;2],a: f64,l: f64| [p[0]+l*dir(a)[0],p[1]+l*dir(a)[1]];
    let dot = |a: V,b: V| a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    let cross = |a: V,b: V| [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
    let unit = |a: V| { let l = dot(a,a).sqrt(); a.map(|x| x/l) };
    let gap = |a: V,b: V| { let d = [a[0]-b[0],a[1]-b[1],a[2]-b[2]]; dot(d,d).sqrt() };
    // the profile's top, from the foot's base up
    let foot = [[0.,0.],ahead([0.,0.],80.,10.)];
    let c0 = [foot[1][0]+4.*right(80.)[0],foot[1][1]+4.*right(80.)[1]];
    let ramp = [on(c0,4.,140.),ahead(on(c0,4.,140.),50.,ramp_length)];
    let c1 = [ramp[1][0]+3.*right(50.)[0],ramp[1][1]+3.*right(50.)[1]];
    let bow = [on(c1,3.,105.),[bow_to,on(c1,3.,105.)[1]+(bow_to-on(c1,3.,105.)[0])*deg(15.).tan()]];
    let xz = |p: [f64;2]| [p[0],0.,p[1]];
    let bow_length = gap(xz(bow[0]),xz(bow[1]));
    let line = |p: [f64;2],q: [f64;2]| ProfileEdge::Line {a:xz(p),b:xz(q)};
    // (an arc's angle about +y runs clockwise in x–z: the span of `phi` is turned)
    let arc = |c: [f64;2],r: f64,phi: [f64;2]| ProfileEdge::Arc {frame:Frame::new(xz(c),[0.,1.,0.],[1.,0.,0.]),r,
        span:Some([-deg(phi[1]),-deg(phi[0])])};
    let profile = vec![line([0.,0.],[bow_to,0.]),line([bow_to,0.],bow[1]),line(bow[1],bow[0]),arc(c1,3.,[105.,140.]),
        line(ramp[1],ramp[0]),arc(c0,4.,[140.,170.]),line(foot[1],foot[0])];
    let swept = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,1.,0.],loops:vec![profile]},-20.,20.).unwrap();
    // a half-space by its plane through `o` square to `n`, the material on the side short of it
    let half = |o: V,n: V| {
        let e1 = unit(cross(n,if n[2].abs() < 0.9 { [0.,0.,1.] } else { [1.,0.,0.] }));
        let e2 = cross(n,e1);
        let corner = |a: f64,b: f64| std::array::from_fn(|i| o[i]+200.*(a*e1[i]+b*e2[i]));
        let square = [(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.)].map(|(a,b)| corner(a,b));
        let edges = (0..4).map(|i| ProfileEdge::Line {a:square[i],b:square[(i+1)%4]}).collect();
        prism(&Profile {names:vec![],origin:o,normal:n,loops:vec![edges]},-200.,0.).unwrap()
    };
    // the leaning plane `n_b · p = 5`, and its crease with the ramp `cut_at` along the ramp
    let n_b = [deg(10.).sin(),deg(10.).cos(),0.];
    let lean = |p: [f64;2],h: f64| [p[0],(5.+h-n_b[0]*p[0])/n_b[1],p[1]];
    let at_cut = lean(ahead(ramp[0],50.,cut_at),0.);
    let crease_way = unit(cross([-deg(50.).sin(),0.,deg(50.).cos()],n_b));
    let crease_way = if crease_way[0] < 0. { crease_way.map(|x| -x) } else { crease_way };
    let up = [-deg(50.).sin(),0.,deg(50.).cos()];
    let n: V = { let w = unit([n_b[0]+up[0],n_b[1]+up[1],n_b[2]+up[2]]);
        std::array::from_fn(|i| deg(4.).cos()*w[i]+deg(4.).sin()*crease_way[i]) };
    let body = named(combined(&combined(&swept,&half(lean([0.,0.],0.),n_b),Op::Common,0.).unwrap(),&half(at_cut,n),Op::Common,0.)
        .unwrap());
    let crease = lean(ahead(ramp[0],50.,5.),0.);
    let rolled = cad_kernel::roll(&body,crease,BALL,tolerance(body.size())).unwrap();
    assert_eq!(rolled.trims.len(),2);
    if stretch {
        use cad_kernel::recipe::plan::{Mode,Plan};
        use cad_kernel::recipe::{Body,Lowered,Named,Node,Recipe,Rolled,Whole};
        // the run: the crease from a millimetre short of the cut to it, cut at its start
        let (start,middle) = (lean(ahead(ramp[0],50.,cut_at-1.),0.),lean(ahead(ramp[0],50.,cut_at-0.5),0.));
        let within = [std::array::from_fn(|i| start[i].min(at_cut[i])),std::array::from_fn(|i| start[i].max(at_cut[i]))];
        let cuts = vec![(start,crease_way,200.)];
        let run = Rolled {at:middle,radius:BALL,flat:None,cuts:Vec::new(),kept:Vec::new(),wedge:Vec::new(),beside:false,
            whole:Some(Whole {within,cuts:cuts.clone()})};
        let lowered = Lowered {pieces:Vec::new(),corners:Vec::new(),rolled:vec![run],joins:Vec::new(),gaps:Vec::new(),
            stratum:Some(Body {stock:0,..Body::default()}),beyond:Vec::new()};
        let recipe = Recipe {root:1,nodes:vec![
            Named {id:0,name:"body".into(),said:None,node:Node::Given(cad_kernel::recipe::Given::of(std::sync::Arc::new(body.clone())))},
            Named {id:1,name:"round".into(),said:None,node:Node::Lowered(lowered)}]};
        let built = Plan::new(&recipe,Mode::Plain).unnamed().built().unwrap_or_else(|e| panic!("{e}"));
        let want = cad_kernel::cut_before(&rolled.piece,start,crease_way,200.,0.).unwrap();
        let (got,want) = (volume(&built),volume(&want));
        assert!(((got-want)/want).abs() < 1e-7,"the run's stretch {got}, the canal past its start {want}");
        return;
    }
    let rounded = combined(&body,&rolled.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    // the profile's top by its length from the foot's base: its point and the way into the
    // material there; and a point's depth within the profile, by the piece of the top it stands
    // over, with that way
    let lengths = [10.,4.*deg(30.),ramp_length,3.*deg(35.)];
    let top = |s: f64| -> ([f64;2],[f64;2]) {
        let arced = |c: [f64;2],r: f64,from: f64,s: f64| {
            let phi = from-s/r*180./PI;
            (on(c,r,phi),[-deg(phi).cos(),-deg(phi).sin()])
        };
        let mut s = s;
        if s < lengths[0] { return (ahead(foot[0],80.,s),right(80.)) }
        s -= lengths[0];
        if s < lengths[1] { return arced(c0,4.,170.,s) }
        s -= lengths[1];
        if s < lengths[2] { return (ahead(ramp[0],50.,s),right(50.)) }
        s -= lengths[2];
        if s < lengths[3] { return arced(c1,3.,140.,s) }
        (ahead(bow[0],15.,s-lengths[3]),right(15.))
    };
    // (the depth of `q` within the profile, near the top: the least over the top's pieces whose foot
    // lies on the piece, to rounding — a foot at a tangent seam lies on both)
    let depth = |q: [f64;2]| -> (f64,[f64;2]) {
        let seg = |a: [f64;2],th: f64,l: f64| {
            let (u,inward) = (dir(th),right(th));
            let t = (q[0]-a[0])*u[0]+(q[1]-a[1])*u[1];
            (t >= -1e-6 && t <= l+1e-6).then(|| ((q[0]-a[0])*inward[0]+(q[1]-a[1])*inward[1],inward))
        };
        let round = |c: [f64;2],r: f64,phi: [f64;2]| {
            let (dx,dz) = (q[0]-c[0],q[1]-c[1]);
            let a = dz.atan2(dx).to_degrees();
            let l = dx.hypot(dz);
            (a >= phi[0]-1e-6 && a <= phi[1]+1e-6 && l > 0.).then(|| (r-l,[-dx/l,-dz/l]))
        };
        [seg(foot[0],80.,10.),round(c0,4.,[140.,170.]),seg(ramp[0],50.,ramp_length),round(c1,3.,[105.,140.]),
            seg(bow[0],15.,bow_length)]
            .into_iter().flatten().min_by(|a,b| a.0.total_cmp(&b.0)).unwrap_or_else(|| panic!("{q:?} over no piece of the top"))
    };
    let h = |p: V| dot(n_b,p)-5.;
    let s_cut = lengths[0]+lengths[1]+cut_at;
    // the centres' set `C`: the profile at least `BALL` deep, the leaning plane at least `BALL` off;
    // its spine the curve of both
    let spine = |s: f64| { let (q,inward) = top(s); lean([q[0]+BALL*inward[0],q[1]+BALL*inward[1]],-BALL) };
    let from_centres = |p: V,s: f64| -> f64 {
        let (d,inward) = depth([p[0],p[2]]);
        let (hp,dp) = (h(p),d);
        if dp >= BALL && hp <= -BALL { return 0. }
        // (to the plane's face, its foot as deep as the ball; to the profile's, its foot as far off
        // the plane; to the spine, the least over a stretch of it either side)
        let mut best = f64::INFINITY;
        if hp > -BALL {
            let f: V = std::array::from_fn(|i| p[i]-(hp+BALL)*n_b[i]);
            if depth([f[0],f[2]]).0 >= BALL { best = best.min(hp+BALL) }
        }
        if dp < BALL {
            let f = [p[0]+(BALL-dp)*inward[0],p[1],p[2]+(BALL-dp)*inward[1]];
            if h(f) <= -BALL { best = best.min(BALL-dp) }
        }
        let (mut lo,mut hi) = (s-3.*BALL,s+3.*BALL);
        let n = 120;
        let k = (0..=n).map(|i| lo+(hi-lo)*i as f64/n as f64)
            .min_by(|a,b| gap(p,spine(*a)).total_cmp(&gap(p,spine(*b)))).unwrap();
        (lo,hi) = (k-(hi-lo)/n as f64,k+(hi-lo)/n as f64);
        for _ in 0..60 {
            let (a,b) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.);
            if gap(p,spine(a)) < gap(p,spine(b)) { hi = b } else { lo = a }
        }
        best.min(gap(p,spine(0.5*(lo+hi))))
    };
    let at = Located::new(&rounded,1e-9);
    let (mut checked,mut wrong) = (0,Vec::new());
    for i in 0..=48 {
        let s = s_cut-2.+(span+2.)*i as f64/48.;
        let (q,inward) = top(s);
        for (jd,jw) in (0..=5).flat_map(|a| (0..=5).map(move |b| (a,b))) {
            let (d,w) = (0.24*jd as f64+0.013,0.24*jw as f64+0.017);
            let p = lean([q[0]+d*inward[0],q[1]+d*inward[1]],-w);
            let cut = dot(n,[p[0]-at_cut[0],p[1]-at_cut[1],p[2]-at_cut[2]]);
            let off = from_centres(p,s)-BALL;
            if cut.abs() < 1e-3 || off.abs() < 1e-3 { continue }
            let want = cut < 0. && (off <= 0. || untouched.is_some_and(|u| s-s_cut > u));
            let got = at.solid_place(p);
            if got == Place::On { continue }
            checked += 1;
            if (got == Place::In) != want { wrong.push((p,s-s_cut,d,w,want)); }
        }
    }
    assert!(checked > 1200,"{checked} points checked");
    assert!(wrong.is_empty(),"{} of {checked} points read otherwise than the ball's centres say, the first {:?}",wrong.len(),
        &wrong[..wrong.len().min(8)]);
}

/// **A crease that comes to nothing where its sides' rounds turn tangent is rolled its whole length**
/// (`smooth::carried`): a block's two bottom edges rounded 1, and the upright edge between them 0.6,
/// on down between the two rounds to the point where both lie in the bottom, asked for between the
/// rounds.  The seams of the two stand at one height, so the ball's contacts cross them in the
/// vertex's own section; the run was taken for one with no smooth crease to roll along, and
/// refused at the point it comes to.  What the ball takes is what opening the block by it takes, apart from the
/// kernel: every point farther than 0.6 from the block's inner body, which is convex, integrated on
/// a grid.
#[test]
fn a_crease_coming_to_nothing_between_two_rounds_is_rolled_its_whole_length() {
    let (big,r) = (1.,0.6);
    let mut b = named(block([0.;3],[20.,20.,10.]).unwrap());
    let sharp = b.clone();
    for at in [[10.,0.,0.],[0.,10.,0.]] {
        let piece = cad_kernel::fillet::roll(&sharp,at,big,tolerance(sharp.size())).unwrap().piece;
        b = combined(&b,&piece,Op::Cut,0.).unwrap();
    }
    let want_upright = (1.-PI/4.)*r*r*(10.-big);
    // how far a wall stands in at a height above the bottom, the block's own and its inner body's
    let own = |z: f64| big-(big*big-(big-z).powi(2)).max(0.).sqrt();
    let inner = |z: f64| big-((big-r).powi(2)-(big-z).max(0.).powi(2)).max(0.).sqrt();
    let away = |p: [f64;3]| {
        let far = |z: f64| { let w = inner(z); ((w-p[0]).max(0.).powi(2)+(w-p[1]).max(0.).powi(2)+(z-p[2]).powi(2)).sqrt() };
        let (mut lo,mut hi) = (r,big+r);
        for _ in 0..40 { let (a,b) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.); if far(a) < far(b) { hi = b } else { lo = a } }
        far(0.5*(lo+hi))
    };
    let n = 96;
    let h = 1./n as f64;
    let at = |k: usize| (k as f64+0.5)*h;
    let mut curved = 0.;
    for k in 0..n {
        let w = own(at(k));
        for i in 0..n { for j in 0..n {
            // (a cell of the slice, from the corner in to where neither contact reaches)
            let side = r;
            let p = [w+side*at(i),w+side*at(j),at(k)];
            if away(p) > r { curved += side*side*h*h*h }
        } }
    }
    let piece = cad_kernel::fillet::roll(&b,[own(0.3),own(0.3),0.3],r,tolerance(b.size())).unwrap().piece;
    let took = volume(&piece);
    assert!((took-want_upright-curved).abs() < 0.01*curved,"it takes {took}, the opening {}",want_upright+curved);
    let rounded = combined(&b,&piece,Op::Cut,0.).unwrap();
    rounded.check(1e-6).unwrap();
    assert!((volume(&b)-volume(&rounded)-took).abs() < 1e-9*volume(&b));
}
