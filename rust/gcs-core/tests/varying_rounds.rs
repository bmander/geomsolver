//! **A ball whose radius varies along the edge** (`brep::fillet::roll_varying`): at each point of
//! the edge, the ball of the radius there touching both faces with its centre in the plane square
//! to the edge, its arc between the contacts the round's section. Each round is held to its closed
//! forms, the area of its curved face integrated here from the section alone — a pocket's floor
//! round eased through its corners, its sides creased and run into the corners' standing balls,
//! among them.
use crate::brep::{block,total_area};
use crate::common::rounds::{composite,gauss_legendre};
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{disc,kept,prism};
use gcs_core::brep::boolean::glued;
use gcs_core::brep::build::{Profile,ProfileEdge};
use gcs_core::brep::fillet::{roll,roll_varying,roll_varying_creased};
use gcs_core::brep::geom::Frame;
use gcs_core::brep::geom::tolerance;
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;
use std::f64::consts::{FRAC_1_SQRT_2,FRAC_PI_2,PI};

fn close(what: &str,got: f64,want: f64,within: f64) {
    assert!((got-want).abs() <= within*want.abs(),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

fn rounded(b: &Brep,at: [f64;3],radius: &dyn Fn([f64;3]) -> f64) -> Brep {
    let round = roll_varying(b,at,radius,tolerance(b.size())).unwrap();
    let out = combined(b,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap();
    out.check(1e-7).unwrap();
    out
}

/// **A cube's edge rounded with a radius growing along it** (brep-bench's
/// fillet/variable-radius-edge): `r = 1 + z/10` between the faces x = 10 and y = 10, each section
/// at height z the quarter disc's corner `(1 − π/4) r²` taken off — `1000 − (70/3)(1 − π/4)` — and
/// the round's own area `∫ r dz · ∫ √(1 + r′²(1 − sin θ − cos θ)²) dθ`, its sections' arcs leaning
/// as the radius grows.
#[test]
fn a_cubes_edge_rounded_by_a_growing_radius_is_its_sections() {
    let cube = block([0.;3],[10.;3]);
    let out = rounded(&cube,[10.,10.,5.],&|p| 1.+p[2]/10.);
    let corner = 1.-PI/4.;
    close("the volume",volume(&out),1000.-70./3.*corner,1e-9);
    let rule = gauss_legendre(20);
    let lean = composite(&rule,0.,PI/2.,4,&|t: f64| (1.+(1.-t.sin()-t.cos()).powi(2)/100.).sqrt());
    close("the area",total_area(&out),570.-5.*corner+15.*lean,1e-9);
}

/// **A half cylinder's rim rounded with a radius growing round it** (brep-bench's
/// fillet/variable-radius-semicircular-rim): `r = 3/2 + φ/π` round the half circle where the side of
/// radius 5 meets the top at z = 6, the run cut off square where it meets the flat face x = 0. Each
/// section the quarter circle of radius `r` about the point `5 − r` from the axis and `r` under the
/// top: the volume by Pappus, section by section, and the round's area integrated from its
/// parameterisation.
#[test]
fn a_half_cylinders_rim_rounded_by_a_radius_growing_round_it_is_its_sections() {
    let half = kept(&prism(&disc([0.;3],[0.,0.,1.],5.),0.,6.).unwrap(),[0.;3],[1.,0.,0.],0.).unwrap();
    let out = rounded(&half,[5.*0.3f64.cos(),5.*0.3f64.sin(),6.],&|[x,y,_]| 1.5+y.atan2(x)/PI);
    let r = |phi: f64| 1.5+phi/PI;
    let corner = 1.-PI/4.;
    // each section's corner, `(1 − π/4) r²`, turned about the axis at its centroid's distance
    let moment = 5./6.-PI/4.;
    close("the volume",volume(&out),75.*PI-35.*PI/3.*corner+15.*PI/4.*moment,1e-9);
    let rule = gauss_legendre(20);
    let round = composite(&rule,-PI/2.,PI/2.,8,&|phi| composite(&rule,0.,PI/2.,4,&|th| {
        let (rr,dr) = (r(phi),1./PI);
        let rho = 5.-rr+rr*th.cos();
        // S(φ, θ) = (ρ cos φ, ρ sin φ, 6 − r + r sin θ)
        let drho = -dr+dr*th.cos();
        let sp = [drho*phi.cos()-rho*phi.sin(),drho*phi.sin()+rho*phi.cos(),-dr+dr*th.sin()];
        let st = [-rr*th.sin()*phi.cos(),-rr*th.sin()*phi.sin(),rr*th.cos()];
        let n = [sp[1]*st[2]-sp[2]*st[1],sp[2]*st[0]-sp[0]*st[2],sp[0]*st[1]-sp[1]*st[0]];
        (n[0]*n[0]+n[1]*n[1]+n[2]*n[2]).sqrt()
    }));
    let top = 0.5*composite(&rule,-PI/2.,PI/2.,8,&|phi| (5.-r(phi)).powi(2));
    let side = composite(&rule,-PI/2.,PI/2.,8,&|phi| 5.*(6.-r(phi)));
    close("the area",total_area(&out),60.-5.*corner+top+side+25.*PI/2.+round,1e-9);
}

/// **A radius of no size, a run that closes and a crease off the run** are refused by name: no ball
/// rolls where its radius is not positive, a closed rim has no end for the radius to start from,
/// and a crease the edge does not pass through is none of its round's.
#[test]
fn a_radius_of_no_size_a_closed_rim_and_a_crease_off_the_run_are_refused() {
    let cube = block([0.;3],[10.;3]);
    let e = roll_varying(&cube,[10.,10.,5.],&|p| p[2]/10.,tolerance(cube.size())).unwrap_err();
    assert!(e.contains("radius of no size"),"{e}");
    let rod = prism(&disc([0.;3],[0.,0.,1.],5.),0.,6.).unwrap();
    let e = roll_varying(&rod,[0.,5.,6.],&|_| 1.,tolerance(rod.size())).unwrap_err();
    assert!(e.contains("closes on itself"),"{e}");
    let e = roll_varying_creased(&cube,[10.,10.,5.],&|_| 1.,&[[10.,9.,5.]],tolerance(cube.size())).unwrap_err();
    assert!(e.contains("off its run"),"{e}");
}

/// **A pocket's floor round eased through corners tighter than it** (#1065's item 3, brep-bench's
/// fillet/pocket-floor-round-eased-through-tighter-corners): the square pocket 50 across with
/// corners of 4, cut 10 deep into a block 80 × 80 × 16, its floor's rim rounded 6 at the middle of
/// each side and eased linearly to the corners' 4 at each end, and 4 round each corner. Each side
/// is rolled with its radius creasing at its middle and cut off in the ball's section over each
/// seam with a corner's arc, where `roll` stands its ball of 4 still; the eight pieces are glued
/// at those sections into one ring, filled in at once. Its volume: each half side's sections
/// `(1 − π/4) r²` and each corner's eighth of the ball, `82296 − 3608π/3`; its area, the round's
/// sections leaning as the radius runs, `17920 + 64π + 840 I`.
#[test]
fn a_pocket_floor_round_eased_through_tighter_corners_is_its_closed_forms() {
    let (half,corner,floor) = (25.,4.,6.);
    let straight = half-corner;
    // the pocket's outline: each corner's quarter circle, then the side on to the next
    let centres = [([straight,-straight],-FRAC_PI_2),([straight,straight],0.),([-straight,straight],FRAC_PI_2),
        ([-straight,-straight],PI)];
    let mut edges = Vec::new();
    for k in 0..4 {
        let ([x,y],a) = centres[k];
        let frame = Frame::new([x,y,floor],[0.,0.,1.],[1.,0.,0.]);
        edges.push(ProfileEdge::Arc {frame,r:corner,span:Some([a,a+FRAC_PI_2])});
        let ([nx,ny],na) = centres[(k+1)%4];
        edges.push(ProfileEdge::Line {a:[x+corner*(a+FRAC_PI_2).cos(),y+corner*(a+FRAC_PI_2).sin(),floor],
            b:[nx+corner*na.cos(),ny+corner*na.sin(),floor]});
    }
    let outline = Profile {origin:[0.,0.,floor],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()};
    let pocket = prism(&outline,0.,11.).unwrap();
    let mut part = combined(&block([-40.,-40.,0.],[40.,40.,16.]),&pocket,Op::Cut,0.).unwrap();
    // (a roll reads faces of one name as pieces of one face)
    for (i,f) in part.faces.iter_mut().enumerate() { f.name = format!("face {i}"); }
    let tol = tolerance(part.size());
    // t from a side's nearer end, read square to it
    let radius = |p: [f64;3]| corner+2.*(straight-p[0].abs().min(p[1].abs()).min(straight))/straight;
    let sides = [[0.,-half,floor],[half,0.,floor],[0.,half,floor],[-half,0.,floor]];
    let c = straight+corner*FRAC_1_SQRT_2;
    let corners = [[c,-c,floor],[c,c,floor],[-c,c,floor],[-c,-c,floor]];
    // side, corner, side, … round the rim, each rolled against the part as it stands
    let mut pieces = Vec::new();
    for k in 0..4 {
        pieces.push(roll_varying_creased(&part,sides[k],&radius,&[sides[k]],tol).unwrap().piece);
        pieces.push(roll(&part,corners[k],corner,tol).unwrap().piece);
    }
    let bar = (2e-7*part.size()).max(8.*tol);
    let mut ring = pieces[0].clone();
    for p in &pieces[1..] { ring = glued(&ring,p,bar).unwrap(); }
    ring.measure_tolerances();
    let out = combined(&part,&ring,Op::Union,0.).unwrap();
    out.check(1e-7).unwrap();
    close("the volume",volume(&out),82296.-3608.*PI/3.,1e-10);
    let rule = gauss_legendre(20);
    let lean = composite(&rule,0.,PI/2.,4,&|t: f64| (1.+4./441.*(1.-t.sin()-t.cos()).powi(2)).sqrt());
    close("the area",total_area(&out),17920.+64.*PI+840.*lean,1e-10);
}
