//! **A run along a sheet whose knots are doubled** (brep-bench's benchy, its well's nets): a slab's front is a cubic
//! sheet, a knot along it doubled, so that it is tangent across that knot but its curvature jumps.
//! The ball rolled along the top front rim turns a corner there that no cubic follows: the canal is
//! fitted in pieces broken where its contacts cross that knot line.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::tolerance;
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

const H: f64 = 5.;
/// The front's poles over `x, y`, bending ever more to the left, the slab's side.
const POLES: [[f64;2];7] = [[-2.,0.],[0.,0.],[2.,0.],[4.,0.5],[5.,2.],[6.,5.],[6.5,8.]];
/// The front's knots along its run: the knot 1 doubled.
const KNOTS: [f64;11] = [0.,0.,0.,0.,1.,1.,2.,3.,3.,3.,3.];
/// Where along the front the slab starts and ends.
const ENDS: [f64;2] = [0.5,2.5];

/// The front: the cubic over `POLES`, affine in `z` from −1 to `H + 2`.
fn front() -> Net {
    let poles = POLES.iter().map(|p| vec![[p[0],p[1],-1.],[p[0],p[1],H+2.]]).collect();
    Net::of(3,1,KNOTS.to_vec(),vec![0.,0.,1.,1.],poles,None)
}

/// The front's point and unit direction at `t` along it.
fn along(t: f64) -> ([f64;3],[f64;3]) {
    let (p,d,_) = front().d1(t,0.);
    let l = d[0].hypot(d[1]);
    (p,[d[0]/l,d[1]/l,0.])
}

/// The plane `z = H` as a bilinear sheet reaching well past the slab.
fn top() -> Net {
    let poles = [-10.,30.].iter().map(|&x| [-10.,30.].iter().map(|&y| [x,y,H]).collect()).collect();
    Net::of(1,1,vec![0.,0.,1.,1.],vec![0.,0.,1.,1.],poles,None)
}

/// The larger of the two parts `net` cuts `body` into.
fn cut(body: &Brep,net: Net) -> Brep {
    let cells = cad_kernel::split(body,&cad_kernel::sheet(net).unwrap(),tolerance(body.size())).unwrap();
    cells.into_iter().max_by(|a,b| volume(a).total_cmp(&volume(b))).unwrap()
}

/// The slab: between planes square to the front at `ENDS`, below the top `z = H` and on the left
/// of the front.
fn slab() -> Brep {
    let at = |t: f64,s: f64| { let (p,d) = along(t); [p[0]-s*d[1],p[1]+s*d[0],0.] };
    let corners = [at(ENDS[0],-2.),at(ENDS[1],-2.),at(ENDS[1],3.),at(ENDS[0],3.)];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect();
    let block = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,H+1.).unwrap();
    let mut body = cut(&cut(&block,top()),front());
    // (each face its own name: faces of one name are read as pieces of one face)
    body.rename_faces(|i,n| *n = format!("face {i}").into());
    body
}

/// **The rim along a front tangent across a doubled knot, its curvature jumping there,** is
/// rounded, the round taking off the corner's section `S = (1 − π/4) r²` swept along the front:
/// `∫ S (1 − κ ȳ) ds = S (L − ȳ Θ)`, `L` the front's length between the slab's ends, `Θ` the angle
/// it turns through and `ȳ = r (10 − 3π) / (3 (4 − π))` the section's centroid's depth behind it.
#[test]
fn a_rim_along_a_sheet_creased_at_its_knots_is_its_closed_form() {
    let r = 0.5;
    let body = slab();
    let tol = tolerance(body.size());
    let (seed,_) = along(1.5);
    let round = cad_kernel::fillet::roll(&body,[seed[0],seed[1],H],r,tol).unwrap();
    // the contact on the front broken where it crosses the knot: a knot of the contact's degree's
    // multiplicity there, the front's point at its knot
    let (knot,_) = along(1.);
    let contact = round.contacts.iter().min_by(|a,b| {
        let off = |c: &cad_kernel::nurbs::BSpline| c.point(0.5*(c.domain()[0]+c.domain()[1]))[2];
        (off(a)-H).abs().total_cmp(&(off(b)-H).abs()).reverse()
    }).unwrap();
    let broken = contact.knots.iter().any(|&t| {
        let full = contact.knots.iter().filter(|&&k| k == t).count() >= contact.degree;
        let p = contact.point(t);
        full && (p[0]-knot[0]).hypot(p[1]-knot[1]) <= 1e-9
    });
    assert!(broken,"no break in the contact where it crosses the front's knot at {knot:?}: {:?}",contact.knots);
    let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    // the length by Gauss–Legendre on each span between the knots (the speed polynomial there)
    let gauss = [(-0.906179845938664,0.236926885056189),(-0.538469310105683,0.478628670499366),
                 (0.,0.568888888888889),(0.538469310105683,0.478628670499366),(0.906179845938664,0.236926885056189)];
    let speed = |t: f64| { let (_,d,_) = front().d1(t,0.); d[0].hypot(d[1]) };
    let pieces = [ENDS[0],1.,2.,ENDS[1]];
    let length: f64 = pieces.windows(2).map(|w| {
        let (m,h) = (0.5*(w[0]+w[1]),0.5*(w[1]-w[0]));
        (0..64).map(|i| {
            let (a,b) = (m-h+2.*h*i as f64/64.,m-h+2.*h*(i+1) as f64/64.);
            gauss.iter().map(|&(x,w)| w*0.5*(b-a)*speed(0.5*(a+b)+0.5*(b-a)*x)).sum::<f64>()
        }).sum::<f64>()
    }).sum();
    let heading = |t: f64| { let (_,d) = along(t); d[1].atan2(d[0]) };
    let turn = heading(ENDS[1])-heading(ENDS[0]);
    let s = (1.-PI/4.)*r*r;
    let depth = r*(10.-3.*PI)/(3.*(4.-PI));
    let removed = s*(length-depth*turn);
    let (before,after) = (volume(&body),volume(&rounded));
    assert!(((before-after)-removed).abs() <= 1e-9*before,"removed {} against {removed}",before-after);
}

