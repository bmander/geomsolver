//! **A run that ends on a face no closed form bounds** (#1154 item 1): a slab whose right end is a
//! spline wall, its top front rim rounded to where the wall cuts it off, against its closed form;
//! an inside edge ending on the same wall, whose piece is added and so is cut off by the wall
//! itself (#1161 item 3); and the rim and the inside edge rounded to a wall that is a sheet curved
//! both ways.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline,V};
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use std::f64::consts::PI;
use std::sync::Arc;
use crate::common::rounds::gauss_legendre;

const L: f64 = 20.;
const W: f64 = 8.;
const H: f64 = 5.;

/// The wall's curve in plan: a cubic from `(L, 0)` to `(L + 2, W)`, leaning out of square to the
/// front and bending back.
fn wall() -> BSpline {
    let poles = vec![[L,0.,0.],[L+3.,W/3.,0.],[L-1.,2.*W/3.,0.],[L+2.,W,0.]];
    BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles).unwrap()
}

/// The wall's `x` where it stands `y` behind the front (its `y` rises along it).
fn wall_x(y: f64) -> f64 {
    let c = wall();
    let (mut lo,mut hi) = (0.,1.);
    for _ in 0..200 { let m = 0.5*(lo+hi); if c.point(m)[1] < y { lo = m } else { hi = m } }
    c.point(0.5*(lo+hi))[0]
}

/// The slab under `z = H`, from `x = 0` to the wall, `y` from 0 to `W`.
fn slab() -> cad_kernel::topo::Brep {
    let o = [0.,0.,0.];
    let edges = vec![ProfileEdge::Line {a:o,b:[L,0.,0.]},ProfileEdge::Spline(Arc::new(wall())),
                     ProfileEdge::Line {a:[L+2.,W,0.],b:[0.,W,0.]},ProfileEdge::Line {a:[0.,W,0.],b:o}];
    let mut b = prism(&Profile {origin:o,normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,H).unwrap();
    // (each face its own name: faces of one name are read as pieces of one face)
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// **A convex run cut off by a spline wall it ends on**: the round of the top front rim, radius
/// `r`, removes the corner its section leaves — `r − √(2ry − y²)` high at `y` behind the front —
/// from `x = 0` to the wall at each `y`: `∫₀ʳ (r − √(2ry − y²)) X(y) dy`, read at `y = r(1 − cos φ)`
/// where it is smooth.
#[test]
fn a_rim_rounded_to_a_spline_wall_is_its_closed_form() {
    let r = 1.;
    let body = slab();
    let tol = tolerance(body.size());
    let round = cad_kernel::fillet::roll(&body,[L/2.,0.,H],r,tol).unwrap();
    assert!(!round.concave);
    let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    let removed: f64 = gauss_legendre(48).iter().map(|&(x,w)| {
        let phi = PI/4.*(x+1.);
        let y = r*(1.-phi.cos());
        w*PI/4.*r*(1.-phi.sin())*wall_x(y)*r*phi.sin()
    }).sum();
    let (before,after) = (volume(&body),volume(&rounded));
    assert!(((before-after)-removed).abs() <= 1e-9*before,"removed {} against {removed}",before-after);
}

/// The L's inside edge along `x` at `y = z = 2`: the L (its foot `0 ≤ z ≤ 2` the slab's width, its
/// upright `0 ≤ y ≤ 2` the slab's height), from `x = −1` on, in common with `bounded`.
fn ell(bounded: &cad_kernel::topo::Brep) -> cad_kernel::topo::Brep {
    let o = [0.,0.,0.];
    let corners: [V;6] = [o,[0.,W,0.],[0.,W,2.],[0.,2.,2.],[0.,2.,H],[0.,0.,H]];
    let edges = (0..6).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%6]}).collect();
    let l = prism(&Profile {origin:o,normal:[1.,0.,0.],loops:vec![edges],names:vec![]},-1.,L+5.).unwrap();
    let mut body = combined(&l,bounded,Op::Common,0.).unwrap();
    body.rename_faces(|i,n| *n = format!("face {i}").into());
    body
}

/// **A concave run cut off by a spline wall it ends on, by the wall itself** (#1161 item 3): the
/// L's inside edge, ending on the slab's spline wall with nothing of the body past it, rounded to
/// `r`; its piece is added, so it runs to the wall and no further. The corner the round fills, at
/// `(y, z)`, runs from `x = 0` to the wall at `y`: `∫₀ʳ (r − √(2rs − s²)) X(2 + s) ds`, read at
/// `s = r(1 − cos φ)` where it is smooth.
#[test]
fn an_inside_edge_ending_on_a_spline_wall_is_its_closed_form() {
    let r = 0.5;
    let body = ell(&slab());
    let tol = tolerance(body.size());
    let round = cad_kernel::fillet::roll(&body,[L/2.,2.,2.],r,tol).unwrap();
    assert!(round.concave);
    let filled = combined(&body,&round.piece,Op::Union,0.).unwrap();
    filled.check(1e-7).unwrap();
    let added: f64 = gauss_legendre(48).iter().map(|&(x,w)| {
        let phi = PI/4.*(x+1.);
        let s = r*(1.-phi.cos());
        w*PI/4.*r*(1.-phi.sin())*wall_x(2.+s)*r*phi.sin()
    }).sum();
    let (before,after) = (volume(&body),volume(&filled));
    assert!(((after-before)-added).abs() <= 1e-9*before,"added {} against {added}",after-before);
}

/// The sheet across the slab's right end: a bicubic over `y` from −1 to `W + 1` and `z` from −1 to
/// `H + 1`, its poles evenly spaced in both (so `y` and `z` are affine in its parameters), `x` about
/// `L` bent both ways.
fn bent() -> Net {
    let bump = [[0.,1.,-0.5,0.5],[0.8,-0.6,1.2,0.],[-0.4,1.,0.2,0.9],[0.3,-0.2,0.6,-0.7]];
    let poles = (0..4).map(|i| (0..4).map(|j| [L+bump[i][j],-1.+(W+2.)*i as f64/3.,-1.+(H+2.)*j as f64/3.]).collect()).collect();
    let k = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    Net::of(3,3,k.clone(),k,poles,None)
}

/// **A convex run cut off by a sheet it ends on**: the box short of the sheet, its top front rim
/// rounded; the corner the round's section leaves, at `(y, z)`, runs from `x = 0` to the sheet's
/// `x` there: `∫₀ʳ ∫ X(y, z) dz dy` over the corner.
#[test]
fn a_rim_rounded_to_a_sheet_is_its_closed_form() {
    let r = 1.;
    let net = bent();
    let block = cad_kernel::block([0.,0.,0.],[L+5.,W,H]).unwrap();
    let tol = tolerance(block.size());
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(net.clone()).unwrap(),tol).unwrap();
    // (the cell on the side of `x = 0`)
    let mut body = cells.into_iter().find(|c| c.bounds().0[0] < 1.).unwrap();
    body.rename_faces(|i,n| *n = format!("face {i}").into());
    let round = cad_kernel::fillet::roll(&body,[L/2.,0.,H],r,tol).unwrap();
    let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    let x = |y: f64,z: f64| net.point((y+1.)/(W+2.),(z+1.)/(H+2.))[0];
    let g = gauss_legendre(32);
    let removed: f64 = g.iter().map(|&(s,w)| {
        let phi = PI/4.*(s+1.);
        let y = r*(1.-phi.cos());
        let h = r*(1.-phi.sin());
        let across: f64 = g.iter().map(|&(t,v)| v*0.5*h*x(y,H-0.5*h*(1.-t))).sum();
        w*PI/4.*across*r*phi.sin()
    }).sum();
    let (before,after) = (volume(&body),volume(&rounded));
    assert!(((before-after)-removed).abs() <= 1e-9*before,"removed {} against {removed}",before-after);
}

/// **A concave run cut off by a sheet it ends on, by the sheet itself** (#1161 item 3): the L's
/// inside edge, the L cut off at the sheet bent both ways, rounded to `r`; the corner the round
/// fills, at `(y, z)`, runs from `x = 0` to the sheet's `x` there: `∫∫ X(y, z)` over the corner.
#[test]
fn an_inside_edge_ending_on_a_sheet_is_its_closed_form() {
    let r = 0.5;
    let net = bent();
    let block = cad_kernel::block([0.,0.,0.],[L+5.,W,H]).unwrap();
    let tol = tolerance(block.size());
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(net.clone()).unwrap(),tol).unwrap();
    let short = cells.into_iter().find(|c| c.bounds().0[0] < 1.).unwrap();
    let body = ell(&short);
    let round = cad_kernel::fillet::roll(&body,[L/2.,2.,2.],r,tol).unwrap();
    assert!(round.concave);
    let filled = combined(&body,&round.piece,Op::Union,0.).unwrap();
    filled.check(1e-7).unwrap();
    let x = |y: f64,z: f64| net.point((y+1.)/(W+2.),(z+1.)/(H+2.))[0];
    let g = gauss_legendre(32);
    // (at `y = 2 + s`, the corner from `z = 2` up to `2 + h`, `h = r − √(2rs − s²)`)
    let added: f64 = g.iter().map(|&(t,w)| {
        let phi = PI/4.*(t+1.);
        let s = r*(1.-phi.cos());
        let h = r*(1.-phi.sin());
        let up: f64 = g.iter().map(|&(u,v)| v*0.5*h*x(2.+s,2.+0.5*h*(1.+u))).sum();
        w*PI/4.*up*r*phi.sin()
    }).sum();
    let (before,after) = (volume(&body),volume(&filled));
    assert!(((after-before)-added).abs() <= 1e-9*before,"added {} against {added}",after-before);
}

/// **A lowered region's chain that comes back across itself is a union there, not glued twice over**
/// (`recipe`'s `crosses`): seven square bars end to end, each glued to the last at their shared
/// section, round three corners, the last of them running through the first — a boat's well, its rims
/// crossing at the stem with no corner's ball between them.  The first and the last overlap in one
/// cube, held once.
#[test]
fn a_chain_of_runs_crossing_itself_is_their_union() {
    use cad_kernel::build::block;
    use cad_kernel::recipe::{node,Lowered,Node,Run};
    let spans = [([0.,0.],[10.,1.]),([10.,0.],[11.,1.]),([10.,1.],[11.,10.]),([10.,10.],[11.,11.]),
                 ([4.,10.],[10.,11.]),([3.,10.],[4.,11.]),([3.,-5.],[4.,10.])];
    let built = spans.iter().enumerate()
        .map(|(i,(a,b))| (i as i64,block([a[0],a[1],0.],[b[0],b[1],1.]).unwrap())).collect();
    let chain = |n: usize| {
        let pieces = (0..n as i64).map(|i| Run {node:Node::unmoved(i),within:Vec::new(),kept:Vec::new()}).collect();
        let joins: Vec<[usize;2]> = (1..n).map(|i| [i-1,i]).collect();
        let gaps = vec![0.;joins.len()];
        let solid = node(&Node::Lowered(Lowered {pieces,corners:Vec::new(),rolled:Vec::new(),joins,gaps,stratum:None,
            beyond:Vec::new()}),&built).unwrap();
        solid.check(tolerance(solid.size())).unwrap();
        volume(&solid)
    };
    // short of the crossing, the bars end to end; and round to it, less the one cube two hold
    assert!((chain(6)-28.).abs() < 1e-9,"{}",chain(6));
    assert!((chain(7)-42.).abs() < 1e-9,"{}",chain(7));
}

/// **Two runs glued to one between them are read against each other** (#952): a run too short to
/// keep apart the two mitred to its ends (`crosses`, whose runs of one ball's corner are exempt and
/// these are not).  A trapezoid 10 and 6 long, 1 high, and on each slanted end a bar carried
/// `(∓6, 10)`, leaning in over it so the two cross: held once where they do, a kite between the
/// lines `y = 6 ± 5/3 s` and `25/3 ∓ 5/3 s` about the middle.
#[test]
fn two_runs_either_side_of_a_short_one_are_unioned_where_they_cross() {
    use cad_kernel::recipe::{node,Lowered,Node,Run};
    let solid = |p: [[f64;2];4]| {
        let at = |k: usize| [p[k%4][0],p[k%4][1],0.];
        let edges = (0..4).map(|k| ProfileEdge::Line {a:at(k),b:at(k+1)}).collect();
        prism(&Profile {origin:at(0),normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()},0.,1.).unwrap()
    };
    let built = [solid([[2.,1.],[8.,11.],[6.,10.],[0.,0.]]),
                 solid([[0.,0.],[10.,0.],[8.,1.],[2.,1.]]),
                 solid([[10.,0.],[4.,10.],[2.,11.],[8.,1.]])];
    let built = built.into_iter().enumerate().map(|(i,b)| (i as i64,b)).collect();
    let pieces = (0..3).map(|i| Run {node:Node::unmoved(i),within:Vec::new(),kept:Vec::new()}).collect();
    let whole = node(&Node::Lowered(Lowered {pieces,corners:Vec::new(),rolled:Vec::new(),joins:vec![[0,1],[1,2]],
        gaps:vec![0.;2],stratum:None,beyond:Vec::new()}),&built).unwrap();
    whole.check(tolerance(whole.size())).unwrap();
    let kite = (7f64/3.).powi(2)/(10./3.);
    assert!((volume(&whole)-(8.+2.*14.-kite)).abs() < 1e-9,"{}",volume(&whole));
}
