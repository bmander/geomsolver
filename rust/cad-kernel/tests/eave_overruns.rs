//! **A ball whose contact runs off its face across a tangent seam the whole of its run** (#1161
//! item 4, brep-bench's benchy, its roof's underside rim at the back): a slab over a house whose
//! wall stands nearer the slab's side than the eaves' round and the rim's ball together reach.
//! The rim's ball touches the eaves' round from one end of its run to the other, where the run
//! goes on tangent round the slab's corners: the round is a prism on a section of closed form.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,Rigid,Surface};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

/// The rim's ball, the eaves' and the corners round the slab's side.
const R: f64 = 0.5;
const E: f64 = 1.;
const CORNER: f64 = 3.;
/// The house's wall under the slab's side `x = 0`, straight past the slab's side's stretch
/// `|y| ≤ Y` where the eaves' ball touches it (its corners rounded to 0.5 from `|y| = 4.2`, the
/// house leaning `LEAN` about the `x` axis): the underside between the slab's side and the eaves'
/// round `W − E` wide, less than the ball's touch `R` off the side, and as narrow round the corners.
const W: f64 = 1.2;
const Y: f64 = 4.;
const LEAN: f64 = 10.*PI/180.;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The rectangle `[x0, x1] × [y0, y1]` in `z = 0`, its corners rounded to `c`, its side `x = x0`
/// in two at `y = 0` where `split`, carried from `z0` to `z1`.
fn rounded(x: [f64;2],y: [f64;2],c: f64,z: [f64;2],split: bool) -> Brep {
    let ([x0,x1],[y0,y1]) = (x,y);
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]};
    let arc = |o: [f64;2],from: f64| ProfileEdge::Arc {frame:Frame::new([o[0],o[1],0.],[0.,0.,1.],[from.cos(),from.sin(),0.]),r:c,
        span:Some([0.,PI/2.])};
    let mut edges = vec![arc([x0+c,y0+c],PI),line([x0+c,y0],[x1-c,y0]),arc([x1-c,y0+c],-PI/2.),line([x1,y0+c],[x1,y1-c]),
        arc([x1-c,y1-c],0.),line([x1-c,y1],[x0+c,y1]),arc([x0+c,y1-c],PI/2.)];
    // (the split side's half to `y = 0` first: the house's edges, and so the eaves' closed crease,
    // start there)
    if split { edges.insert(0,line([x0,0.],[x0,y0+c])); edges.insert(0,line([x0,y1-c],[x0,0.])) }
    else { edges.insert(0,line([x0,y1-c],[x0,y0+c])) }
    prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},z[0],z[1]).unwrap()
}

/// The slab `0 ≤ z ≤ 4` over the house, its walls rounded into the slab's underside by `E` round
/// the house: one closed crease, smooth across the house's corners, whose lean puts their seams in
/// other sections than the crease's vertices.
fn eaved() -> Brep { eaved_to(4.2) }

/// `eaved`, the house's wall straight to `|y| = straight` before it leans.
fn eaved_to(straight: f64) -> Brep {
    let slab = rounded([0.,12.],[-Y-CORNER,Y+CORNER],CORNER,[0.,4.],false);
    let house = rounded([W,10.],[-straight-0.5,straight+0.5],0.5,[-5.,2.5],true).moved(&Rigid::turn([0.;3],[1.,0.,0.],LEAN));
    let body = named(combined(&slab,&house,Op::Union,0.).unwrap());
    let tol = tolerance(body.size());
    let eaves = roll(&body,[W,1.,0.],E,tol).unwrap();
    assert!(eaves.concave);
    named(combined(&body,&eaves.piece,Op::Union,0.).unwrap())
}

/// The ball's centre in the section `(x, z)`: `R` off the side, `R + E` off the eaves' axis
/// `(W − E, −E)`.
fn centre() -> [f64;2] { [R,-E+((R+E).powi(2)-(R-(W-E)).powi(2)).sqrt()] }

/// **What the rim takes off a section**: the region from the ball's touch on the side down to the
/// corner, along the underside to the eaves' seam, round the eaves to the ball's touch there and
/// back round the ball — by Green's theorem, `½∮ x dz − z dx`, each arc's share
/// `½ (r² Δθ + cₓ r Δsin θ − c_z r Δcos θ)`.
fn section() -> f64 {
    let arc = |c: [f64;2],r: f64,t0: f64,t1: f64| 0.5*(r*r*(t1-t0)+c[0]*r*(t1.sin()-t0.sin())-c[1]*r*(t1.cos()-t0.cos()));
    let c = centre();
    let q = [W-E,-E];
    let to_q = (q[1]-c[1]).atan2(q[0]-c[0]);
    let to_c = (c[1]-q[1]).atan2(c[0]-q[0]);
    arc(q,E,PI/2.,to_c)+arc(c,R,to_q.rem_euclid(2.*PI),PI)
}

/// **The ball rolls on the eaves' round the whole run**: the underside between the slab's side and
/// the eaves `W − E` wide, narrower than its touch, it touches the side and the eaves' round from
/// one end of the run to the other, each end a tangent seam with a corner's cylinder, past which
/// the next run takes on. Its spine is the closed form's centre to 1e-7; its face on the eaves'
/// round is in two where that round's sheet, closed round the house and not periodic, joins at
/// the wall's vertex `y = 0`; and it takes off the section of closed form over `|y| ≤ Y` to 1e-8
/// of the slab.
#[test]
fn a_rim_whose_ball_touches_the_eaves_the_whole_run_rolls_on_them_end_to_end() {
    let body = eaved();
    let tol = tolerance(body.size());
    let rim = roll(&body,[0.,1.,0.],R,tol).unwrap();
    assert!(!rim.concave);
    let after = combined(&body,&rim.piece,Op::Cut,0.).unwrap();
    after.check(10.*tol).unwrap();
    let c = centre();
    let [a,z] = rim.spine.domain();
    for i in 0..=200 {
        let p = rim.spine.point(a+(z-a)*i as f64/200.);
        if p[1].abs() > Y { continue }
        let off = (p[0]-c[0]).hypot(p[2]-c[1]);
        assert!(off <= 1e-7,"the spine at y = {} stands {off:e} off the ball's centre",p[1]);
    }
    let on_eaves = rim.piece.faces().iter().filter(|f| matches!(f.surface,Surface::BSpline(..)) && f.name.joined() != "round").count();
    assert_eq!(on_eaves,2,"the piece's faces on the eaves' round");
    let want = 2.*Y*section();
    let got = volume(&body)-volume(&after);
    assert!((got-want).abs() <= 1e-8*body.size(),"the rim takes off {got}, not {want} ({:e})",got-want);
}

/// **Two runs whose ball stands on the eaves where one hands over to the other end on one arc**:
/// the house's wall straight only to `|y| = 3.7`, the eaves already round its corner where the
/// slab's side goes on tangent round the slab's corner at `|y| = 4`, the strip of underside there
/// still narrower than the ball's touch. The side's run and the corner's each end in the section
/// of the ball on the eaves there — one ball, its arc's plane leaning off the plane of the ball the
/// underside would hold, which cuts the two canals, parting beyond it, along two curves — so cut
/// both from the slab they meet along one arc: no face of the result smaller than a thousandth of
/// a square millimetre (before, a lens between the two curves).
#[test]
fn a_rims_runs_handing_over_on_the_eaves_end_on_one_arc() {
    let body = eaved_to(3.7);
    let tol = tolerance(body.size());
    let at = [[0.,1.,0.],[CORNER*(1.-0.5f64.sqrt()),Y+CORNER*0.5f64.sqrt(),0.]];
    let runs: Vec<_> = at.iter().map(|&p| roll(&body,p,R,tol).unwrap()).collect();
    let mut after = body.clone();
    for run in &runs {
        assert!(!run.concave);
        after = combined(&after,&run.piece,Op::Cut,0.).unwrap();
    }
    after.check(10.*tol).unwrap();
    let least = after.faces().iter().map(|f| area(&after,f)).fold(f64::INFINITY,f64::min);
    assert!(least > 1e-3,"a face of {least:e} mm² is left where the runs meet");
}
