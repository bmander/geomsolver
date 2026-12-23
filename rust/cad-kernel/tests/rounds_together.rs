//! **Edges rounded together** (`brep::rounds::rounded`): a set of a solid's edges rounded in one
//! call, the kernel placing each round and each corner's ball. Each solid is held to its closed
//! forms: a convex polyhedron whose every edge is rounded to `r` is the polyhedron its faces moved
//! in by `r` bound, grown by the ball, so by Steiner's formula its volume is `V′ + S′ r + M r² +
//! 4πr³/3` and its area `S′ + 2 M r + 4πr²`, with `M = Σ l (π − θ) / 2` over the inner one's
//! edges (`θ` the angle between the faces there).
use crate::brep::{block,poly,simpson,total_area};
use crate::common::rounds::{composite,gauss_legendre,kinds,mitred,root_ring,square_run};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{drafted,hull,prism,Profile};
use cad_kernel::geom::{tolerance,Rigid,V};
use cad_kernel::util::space::{add,dot,scale,sub};
use cad_kernel::props::volume;
use cad_kernel::rounds::rounded;
use cad_kernel::topo::Brep;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// The edges of `b` whose middles `pick` takes.
fn edges_where(b: &Brep,pick: impl Fn(V) -> bool) -> Vec<usize> {
    (0..b.edges().len()).filter(|&e| { let ed = &b.edges()[e]; pick(ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices())) }).collect()
}

fn all(b: &Brep) -> Vec<usize> { (0..b.edges().len()).collect() }

fn close(what: &str,got: f64,want: f64) {
    assert!((got-want).abs() <= 1e-12*want.abs().max(1.),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

/// A box `a × b × c` with every edge rounded to `r`: its volume and area by Steiner's formula.
pub(crate) fn rounded_box(a: f64,b: f64,c: f64,r: f64) -> (f64,f64) {
    let [x,y,z] = [a-2.*r,b-2.*r,c-2.*r];
    let s = 2.*(x*y+y*z+z*x);
    let m = PI*(x+y+z);
    (x*y*z+s*r+m*r*r+4.*PI*r*r*r/3.,s+2.*m*r+4.*PI*r*r)
}

/// **A box rounded all over** (brep-bench's fillet/box-all-edges): twelve cylinders, the six faces
/// shrunk to the contacts and eight spheres closing the corners, all exact — its volume and area
/// Steiner's to rounding, and so wherever the box stands, turned off the axes.
#[test]
fn a_box_rounded_on_every_edge_is_planes_cylinders_and_spheres() {
    let cube = block([0.;3],[10.;3]);
    let round = rounded(&cube,&all(&cube),1.,tolerance(cube.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",12),("plane",6),("sphere",8)]));
    let (v,a) = rounded_box(10.,10.,10.,1.);
    close("the cube's volume",volume(&round),v);
    close("the cube's area",total_area(&round),a);
    // a box of three sides, turned and moved off the axes
    let turned = block([0.;3],[12.,7.,4.]).moved(&Rigid::turn([3.,-1.,2.],[0.3,-0.5,0.8],0.9));
    let round = rounded(&turned,&all(&turned),1.5,tolerance(turned.size())).unwrap();
    round.check(1e-9).unwrap();
    let (v,a) = rounded_box(12.,7.,4.,1.5);
    close("the turned box's volume",volume(&round),v);
    close("the turned box's area",total_area(&round),a);
}

/// **A triangular prism rounded all over**: faces meeting at the triangle's angles along its
/// vertical edges and square along the rest, each corner's ball touching three faces none square
/// to the others. The faces moved in by `r` bound the triangle shrunk about its incentre by `(ρ −
/// r) / ρ` (`ρ` its inradius) between planes `2r` nearer: `M = π (h − 2r) + π k P / 2`, the
/// triangle's angles turning a whole turn round its vertical edges.
#[test]
fn a_triangular_prism_rounded_on_every_edge_is_its_steiner_body() {
    let pts = [[0.,0.],[12.,0.],[3.,8.]];
    let (h,r) = (7.,1.);
    let section = Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![poly(&pts.map(|q| [q[0],q[1],0.]))]};
    let p = prism(&section,0.,h).unwrap();
    let round = rounded(&p,&all(&p),r,tolerance(p.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",9),("plane",5),("sphere",6)]));
    let side = |i: usize| { let (a,b) = (pts[i],pts[(i+1)%3]); ((a[0]-b[0]).powi(2)+(a[1]-b[1]).powi(2)).sqrt() };
    let perimeter = side(0)+side(1)+side(2);
    let t = 0.5*((pts[1][0]-pts[0][0])*(pts[2][1]-pts[0][1])-(pts[2][0]-pts[0][0])*(pts[1][1]-pts[0][1])).abs();
    let rho = 2.*t/perimeter;
    let k = (rho-r)/rho;
    let hh = h-2.*r;
    let (v0,s0) = (k*k*t*hh,2.*k*k*t+k*perimeter*hh);
    let m = PI*hh+PI*k*perimeter/2.;
    close("the prism's volume",volume(&round),v0+s0*r+m*r*r+4.*PI*r.powi(3)/3.);
    close("the prism's area",total_area(&round),s0+2.*m*r+4.*PI*r*r);
}

/// **A cavity's edges filled** (every round concave): a block of 20 with a cube of 10 hollowed out
/// of it, the cavity's twelve edges and eight corners filled to radius 2 — the cavity a box
/// rounded all over, the cylinders and spheres facing into it.
#[test]
fn a_cavitys_edges_rounded_fill_it_into_a_rounded_box() {
    let hollow = combined(&block([-5.;3],[15.;3]),&block([0.;3],[10.;3]),Op::Cut,0.).unwrap();
    let inside = |q: V| q.iter().all(|&x| (-1e-9..=10.+1e-9).contains(&x));
    let edges = edges_where(&hollow,inside);
    assert_eq!(edges.len(),12);
    let round = rounded(&hollow,&edges,2.,tolerance(hollow.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",12),("plane",12),("sphere",8)]));
    assert!(round.faces().iter().filter(|f| f.surface.kind() != "plane").all(|f| f.reversed));
    let (v,a) = rounded_box(10.,10.,10.,2.);
    close("the hollow block's volume",volume(&round),8000.-v);
    close("the hollow block's area",total_area(&round),2400.+a);
}

/// **Rounds that meet no other** are rolled each in turn (`fillet::roll`): one edge of a cube, its
/// piece cut off — brep-bench's fillet/box-one-edge, `1000 − (4 − π) 10` — and two edges across
/// the cube from each other.
#[test]
fn rounds_that_meet_no_other_are_rolled_in_turn() {
    let cube = block([0.;3],[10.;3]);
    let tol = tolerance(cube.size());
    let one = rounded(&cube,&edges_where(&cube,|q| q[0] == 10. && q[1] == 10.),2.,tol).unwrap();
    assert!((volume(&one)-(1000.-(4.-PI)*10.)).abs() <= 1e-9*1000.,"{}",volume(&one));
    let two = rounded(&cube,&edges_where(&cube,|q| (q[0] == 10. && q[1] == 10.) || (q[0] == 0. && q[1] == 0.)),2.,tol).unwrap();
    assert!((volume(&two)-(1000.-2.*(4.-PI)*10.)).abs() <= 1e-9*1000.,"{}",volume(&two));
}

/// What the surgery cannot close is refused by name: two rounds meeting beside a face they share
/// at different angles to it, whose third edge stays sharp (they meet in no plane), and a round
/// wider than the faces beside it can hold.
#[test]
fn rounds_it_cannot_close_are_refused_by_name() {
    let cube = block([0.;3],[10.;3]);
    let why = rounded(&cube,&all(&cube),5.5,tolerance(cube.size())).unwrap_err();
    assert!(why.msg.contains("larger than the face"),"{why}");
}

/// The stack's mitre's area: a convex polygon's prism, its cap's rim rounded alone to `r` and its
/// sides `height` high, keeps its cap shrunk to the contacts (`cap`), its other cap whole
/// (`base`) and its sides `r` lower, and gains the cylinders, each arc point `w = r(1 − cos φ)` in
/// from its side shortening the run by `2 w cot(θ/2)` at each corner: `r (π/2) P − 2 r² (π/2 − 1)
/// Σ cot(θ/2)`.
fn mitred_area(cap: f64,base: f64,perimeter: f64,height: f64,cots: f64,r: f64) -> f64 {
    cap+base+perimeter*(height-r)+r*PI/2.*perimeter-2.*r*r*(PI/2.-1.)*cots
}

/// **A box's top rim rounded alone** (brep-bench's fillet/box-top-rim, issue #1065's item 7):
/// each corner's third edge stays sharp, so its two rounds run on past it and meet in the plane
/// bisecting it, along the ellipse their cylinders cross in — a mitre. The box loses the section
/// `(1 − π/4) r²` along its perimeter less the moment `(5/6 − π/4) r³` it would have swept past
/// each side's corners (`mitred`), wherever the box stands.
#[test]
fn a_boxs_top_rim_rounded_alone_is_mitred() {
    let (a,b,c,r) = (20.,12.,10.,2.);
    for m in [Rigid::identity(),Rigid::turn([3.,-1.,2.],[0.3,-0.5,0.8],0.9)] {
        let bx = block([0.;3],[a,b,c]).moved(&m);
        let top = edges_where(&bx,|q| (dot(sub(q,m.point([0.;3])),m.vector([0.,0.,1.]))-c).abs() < 1e-9);
        assert_eq!(top.len(),4);
        let round = rounded(&bx,&top,r,tolerance(bx.size())).unwrap();
        round.check(1e-9).unwrap();
        assert_eq!(kinds(&round),BTreeMap::from([("cylinder",4),("plane",6)]));
        close("the box's volume",volume(&round),a*b*c-mitred(2.*(a+b),4.,r));
        close("the box's area",total_area(&round),mitred_area((a-2.*r)*(b-2.*r),a*b,2.*(a+b),c,4.,r));
    }
}

/// **Three edges of a box's top rim rounded**: mitred at the two corners between them, and run out
/// at the two on the fourth side, each round ending on that side's plane square to it — the arc
/// its section's, the side keeping all but its two corners' sections. The box loses the section
/// along the three edges less the mitre's moment at its two corners.
#[test]
fn rounds_running_out_on_a_face_end_on_its_plane() {
    let (a,b,c,r) = (20.,12.,10.,2.);
    let bx = block([0.;3],[a,b,c]);
    let rim = edges_where(&bx,|q| q[2] == c && q[0] > 0.);
    assert_eq!(rim.len(),3);
    let round = rounded(&bx,&rim,r,tolerance(bx.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",3),("plane",6)]));
    let section = square_run(r);
    close("the box's volume",volume(&round),a*b*c-mitred(2.*a+b,2.,r));
    let cap = (a-r)*(b-2.*r);
    let sides = (2.*a+b)*(c-r)+b*c-2.*section;
    let rounds = r*PI/2.*(2.*a+b)-4.*r*r*(PI/2.-1.);
    close("the box's area",total_area(&round),cap+a*b+sides+rounds);
    // a triangular prism's two top edges meeting at its apex, mitred there and run out on its
    // front aslant: where a run ends on a face at the angle `α` the prism's section makes there, a
    // point `w` in from the side stops `w cot α` short, so the section's moment is taken `cot α`
    // times there and `2 cot(θ/2)` times at the mitre
    let pts: [[f64;2];3] = [[0.,0.],[12.,0.],[3.,8.]];
    let angle = |i: usize| {
        let (p,q,o) = (pts[(i+1)%3],pts[(i+2)%3],pts[i]);
        let (u,v) = ([p[0]-o[0],p[1]-o[1]],[q[0]-o[0],q[1]-o[1]]);
        (u[0]*v[1]-u[1]*v[0]).abs().atan2(u[0]*v[0]+u[1]*v[1])
    };
    let length = |i: usize,j: usize| (pts[i][0]-pts[j][0]).hypot(pts[i][1]-pts[j][1]);
    let profile = Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![poly(&pts.map(|q| [q[0],q[1],0.]))]};
    let p = prism(&profile,0.,7.).unwrap();
    let two = edges_where(&p,|q| q[2] == 7. && q[1] > 1e-9);
    assert_eq!(two.len(),2);
    let r = 1.;
    let round = rounded(&p,&two,r,tolerance(p.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",2),("plane",5)]));
    let cot = |a: f64| a.cos()/a.sin();
    let moment = (5./6.-PI/4.)*r.powi(3);
    let lost = square_run(r)*(length(1,2)+length(2,0))-moment*(cot(angle(0))+cot(angle(1))+2.*cot(angle(2)/2.));
    let t = 0.5*12.*8.;
    close("the prism's volume",volume(&round),t*7.-lost);
}

/// **A hexagonal boss's foot rounded** (issue #1065's item 7, CTC-01's hex boss): six concave
/// edges, each corner's upright edge convex and sharp, so the fills run on round it and meet in a
/// mitre. The boss gains the section along its perimeter and, past each corner, the moment it would
/// have swept out there: `(1 − π/4) r² P + (5/3 − π/2) r³ Σ cot(θ/2)`, `θ = 120°`.
#[test]
fn a_hexagonal_bosss_foot_rounded_is_mitred_round_its_corners() {
    let (big,h,r) = (8.,10.,2.);
    let hex: Vec<V> = (0..6).map(|k| { let a = k as f64*PI/3.; [big*a.cos(),big*a.sin(),0.] }).collect();
    let boss = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![poly(&hex)]},5.,5.+h).unwrap();
    let plated = combined(&block([-20.,-20.,0.],[20.,20.,5.]),&boss,Op::Union,0.).unwrap();
    let foot = edges_where(&plated,|q| (q[2]-5.).abs() < 1e-9 && q[0].hypot(q[1]) < big);
    assert_eq!(foot.len(),6);
    let round = rounded(&plated,&foot,r,tolerance(plated.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("cylinder"),Some(&6));
    let area = 1.5*3f64.sqrt()*big*big;
    let fill = square_run(r)*6.*big+(5./3.-PI/2.)*r.powi(3)*6./3f64.sqrt();
    close("the plated boss's volume",volume(&round),40.*40.*5.+area*h+fill);
}

/// **A pocket's floor rounded, its corners sharp**: four concave rounds, each corner's upright edge
/// concave too, mitred into the corner — the fill the pocket loses is the box's top rim's mitre,
/// the same section run along the same rectangle.
#[test]
fn a_pockets_floor_rounded_with_its_corners_sharp_is_mitred() {
    let (a,b,r) = (16.,10.,2.);
    let pocket = combined(&block([-5.,-5.,0.],[a+5.,b+5.,10.]),&block([0.,0.,4.],[a,b,12.]),Op::Cut,0.).unwrap();
    let floor = edges_where(&pocket,|q| (q[2]-4.).abs() < 1e-9);
    assert_eq!(floor.len(),4);
    let round = rounded(&pocket,&floor,r,tolerance(pocket.size())).unwrap();
    round.check(1e-9).unwrap();
    assert!(round.faces().iter().filter(|f| f.surface.kind() == "cylinder").all(|f| f.reversed));
    close("the pocketed block's volume",volume(&round),(a+10.)*(b+10.)*10.-a*b*6.+mitred(2.*(a+b),4.,r));
}

/// The fill a ball of radius `r` leaves along a path of `straight` length and round a whole turn
/// of corners about axes a round of radius `r` stands on: its section `(1 − π/4) r²` along the
/// straight runs, and turned round the corners by Pappus, its centroid `r` beyond the corner
/// round's axis and its moment `(5/6 − π/4) r³` further.
fn run_round(straight: f64,r: f64) -> f64 {
    square_run(r)*straight+root_ring(r,r)
}

/// **A square boss's uprights and foot rounded together** (issue #1065's item 9): at each corner of
/// its foot a convex round meets two concave ones. The foot's ball rolls round the upright round on
/// a torus about its axis — radii `2r` and `r` — the upright round ending level with the foot's
/// spines, and running out on the top it leaves sharp. The plate gains the boss with its corners
/// rounded and the fill round its foot, straight along the sides and turned round the corners.
#[test]
fn a_bosss_rounded_uprights_and_foot_meet_on_tori() {
    let (a,h,r) = (12.,8.,2.);
    let boss = block([-a/2.,-a/2.,5.],[a/2.,a/2.,5.+h]);
    let plated = combined(&block([-20.,-20.,0.],[20.,20.,5.]),&boss,Op::Union,0.).unwrap();
    let edges = edges_where(&plated,|q| (q[0].abs()-a/2.).abs() < 1e-9 && (q[1].abs()-a/2.).abs() < 1e-9
        || (q[2]-5.).abs() < 1e-9 && q[0].abs() < a/2.+1e-9 && q[1].abs() < a/2.+1e-9);
    assert_eq!(edges.len(),8);
    let round = rounded(&plated,&edges,r,tolerance(plated.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("torus"),Some(&4));
    let want = 40.*40.*5.+h*(a*a-(4.-PI)*r*r)+run_round(4.*(a-2.*r),r);
    close("the plated boss's volume",volume(&round),want);
}

/// **A pocket's uprights and rim rounded together**: at each corner of its rim a concave upright
/// round meets two convex ones, the rim's ball rolling round it on a torus, the upright rounds
/// running out on the floor. The block loses the pocket with its corners filled, and the rim's
/// round, straight along its sides and turned round its corners.
#[test]
fn a_pockets_rounded_uprights_and_rim_meet_on_tori() {
    let (a,b,d,r) = (16.,10.,6.,2.);
    let pocket = combined(&block([-5.,-5.,0.],[a+5.,b+5.,10.]),&block([0.,0.,10.-d],[a,b,12.]),Op::Cut,0.).unwrap();
    let edges = edges_where(&pocket,|q| (q[0].abs() < 1e-9 || (q[0]-a).abs() < 1e-9) && (q[1].abs() < 1e-9 || (q[1]-b).abs() < 1e-9)
        || (q[2]-10.).abs() < 1e-9 && q[0] > -1e-9 && q[0] < a+1e-9 && q[1] > -1e-9 && q[1] < b+1e-9);
    assert_eq!(edges.len(),8);
    let round = rounded(&pocket,&edges,r,tolerance(pocket.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("torus"),Some(&4));
    let want = (a+10.)*(b+10.)*10.-d*(a*b-(4.-PI)*r*r)-run_round(2.*(a-2.*r)+2.*(b-2.*r),r);
    close("the pocketed block's volume",volume(&round),want);
}

/// **The ball's fill integrated, a drafted boss's** (#1076): the volume a boss adds to the plane it
/// stands on, `w × l` there and `H` high, its sides drafted `δ` in, its uprights rounded `r` and its
/// foot rounded `r` — read off the rolling ball's own definition, nothing the kernel builds. The
/// foot's balls rest on the plane against the boss, their centres at `z = r` round the closed
/// convex curve `L`: each side's plane moved `r` out (a line), and round each corner the points `2r`
/// from the upright round's axis — the ellipse of semi-axes `2r` and `2r / cos ψ`, `ψ` the axis's
/// lean — between where the lines touch it. Below `z = r` the solid's section is what no ball
/// reaches, the inside of `L`'s inner parallel at the ball's half-width there `w = √(r² − (r −
/// z)²)`, of area `A_L − P_L w + π w²` (Steiner's, `L` convex and bending no tighter than `w`);
/// so that slab is `r A_L − (π r²/4) P_L + 2π r³/3`. Above it the section is the boss's, its
/// rectangle less a corner the upright round leaves at each corner — `L`'s corner halved about the
/// axis, a quarter of its area. Each corner is the polygon from the ellipse's centre to its two
/// touches and the lines' corner, less the ellipse's sector between the touches; the ellipse's arc
/// is read by a rule (Simpson's, 4096 panels).
///
/// Steiner's section is the solid's only where the ball's foot runs below the boss's contact:
/// where the side leans, the ball touches it `r sin δ` below its centre, and between there and the
/// centre's height the gap between the ball and the side is open, not fill. That gap is taken off,
/// in each plane square to `L` through its point `C`: the points `ρ > r` from `C` at a depression
/// `φ` from level inward, under the contact's, out to where the ray meets the rounded boss, swept
/// along `L` with the volume element `ρ (1 − κ ρ cos φ) dρ dφ ds` (`κ` `L`'s bend). Along a side it
/// is `(r²/2)(tan δ − δ)` per length; round a corner it is integrated (Simpson's again), the ray
/// meeting the boss where it comes within `r` of the wedge the planes `r` in from both sides bound.
fn drafted_boss_fill(w: f64,l: f64,h: f64,draft: f64,r: f64) -> f64 {
    let (t,s) = (draft.tan(),1./draft.cos());
    let (hx,hy) = (w/2.,l/2.);
    // `L`'s lines, and its corner's ellipse: its centre the axis at `z = r`, the planes `r` in from
    // both sides meeting there; its semi-axes along the diagonal (the axis leans along it) and
    // across it, and the parameters where it touches each line
    let (xs,ys) = (hx+r*s-r*t,hy+r*s-r*t);
    let c = [hx-r*s-r*t,hy-r*s-r*t];
    let (a1,a2) = (2.*r*(1.+2.*t*t).sqrt(),2.*r);
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let e = |th: f64| [c[0]+(a1*th.cos()+a2*th.sin())*k,c[1]+(a1*th.cos()-a2*th.sin())*k];
    let (tx,ty) = (a2.atan2(a1),-a2.atan2(a1));
    let (qx,qy) = (e(tx),e(ty));
    assert!((qx[0]-xs).abs() <= 1e-12*xs && (qy[1]-ys).abs() <= 1e-12*ys,"the ellipse touches `L`'s lines");
    let polygon = [c,qy,[xs,ys],qx];
    let shoelace: f64 = (0..4).map(|i| { let (p,q) = (polygon[i],polygon[(i+1)%4]); p[0]*q[1]-p[1]*q[0] }).sum::<f64>()/2.;
    let corner = shoelace.abs()-a1*a2/2.*(tx-ty);
    let n = 4096;
    let speed = |th: f64| (a1*a1*th.sin().powi(2)+a2*a2*th.cos().powi(2)).sqrt();
    let arc = simpson(ty,tx,n,speed);
    let area = 4.*xs*ys-4.*corner;
    let perimeter = 4.*qx[1]+4.*qy[0]+4.*arc;
    let slab = r*area-PI*r*r/4.*perimeter+2.*PI*r*r*r/3.;
    let gap = if draft == 0. { 0. } else {
        4.*(qx[1]+qy[0])*r*r/2.*(t-draft)+4.*corner_gap(hx,hy,draft,r,c,[a1,a2],[ty,tx])
    };
    // the boss over `z = r`: `4 ∫ (hx − z t)(hy − z t) dz`, less its four corners
    let rect = |z: f64| 4.*(hx*hy*z-(hx+hy)*t*z*z/2.+t*t*z*z*z/3.);
    slab-gap+rect(h)-rect(r)-(h-r)*corner
}

/// The gap between the foot's ball and the upright round above where they touch, round one corner
/// (`drafted_boss_fill`): over `L`'s ellipse from `θ0` to `θ1`, in each plane square to it, the
/// points beyond the ball and inward of it at a depression under the contact's, out to the rounded
/// boss.
fn corner_gap(hx: f64,hy: f64,draft: f64,r: f64,c: [f64;2],[a1,a2]: [f64;2],[t0,t1]: [f64;2]) -> f64 {
    let (cd,sd) = (draft.cos(),draft.sin());
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let (m,w) = ([k,k,0.],[k,-k,0.]);
    // the wedge the planes `r` in from the two sides bound, and the axis they meet along
    let planes = [([cd,0.,sd],hx*cd-r),([0.,cd,sd],hy*cd-r)];
    let at = [c[0],c[1],r];
    let t = draft.tan();
    let d = { let n = (1.+2.*t*t).sqrt(); [-t/n,-t/n,1./n] };
    let wedge = |q: V| -> f64 {
        let s = planes.map(|(a,b)| dot(a,q)-b);
        if s[0] <= 0. && s[1] <= 0. { return 0. }
        for i in 0..2 {
            let (a,_) = planes[i];
            let p = sub(q,scale(a,s[i]));
            let (o,b) = planes[1-i];
            if s[i] > 0. && dot(o,p)-b <= 0. { return s[i] }
        }
        let e = sub(q,at);
        let along = dot(e,d);
        (dot(e,e)-along*along).sqrt()
    };
    let across = |th: f64| -> f64 {
        let (cs,sn) = (th.cos(),th.sin());
        let p = add(at,add(scale(m,a1*cs),scale(w,a2*sn)));
        let speed = (a1*a1*sn*sn+a2*a2*cs*cs).sqrt();
        let bend = a1*a2/speed.powi(3);
        let out = scale(add(scale(m,a2*cs),scale(w,a1*sn)),1./speed);
        // the contact: square from the centre toward the upright round's axis
        let e = sub(at,p);
        let foot = sub(e,scale(d,dot(e,d)));
        let contact = (-foot[2]).atan2(-dot(foot,out));
        let ray = |phi: f64| -> f64 {
            let dir = [-out[0]*phi.cos(),-out[1]*phi.cos(),-phi.sin()];
            let (mut lo,mut hi) = (r,2.*r);
            for _ in 0..64 { let mid = 0.5*(lo+hi); if wedge(add(p,scale(dir,mid))) > r { lo = mid } else { hi = mid } }
            let rho = 0.5*(lo+hi);
            let cut = |x: f64| x*x/2.-bend*phi.cos()*x*x*x/3.;
            cut(rho)-cut(r)
        };
        speed*simpson(0.,contact,64,ray)
    };
    simpson(t0,t1,64,across)
}

/// Each tube's face as built: every point of each of its edges is the tube's at that use's
/// parameters (`Pcurve::at`, its ends inverted), and its face across that edge is tangent to it
/// there — the plane its foot stands on, the cylinders its pair and its lone round end on.
fn tubes_meet_smoothly(b: &Brep) -> usize {
    let uses = b.uses();
    let bar = 1e-12*b.size();
    let mut tubes = 0;
    for (fi,f) in b.faces().iter().enumerate().filter(|(_,f)| f.surface.kind() == "tube") {
        tubes += 1;
        for c in f.loops.iter().flatten() {
            let ed = &b.edges()[c.edge.index()];
            let other = uses[c.edge.index()].iter().map(|u| u.face).find(|&g| g.index() != fi).expect("an edge between two faces");
            for k in 0..=8 {
                let t = ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/8.;
                let p = ed.point(t,b.vertices());
                let uv = c.pcurve.at(t,ed,&f.surface,b.vertices());
                let off = cad_kernel::util::space::distance(f.surface.point(uv),p);
                assert!(off <= bar,"the tube's point at its use's parameters stands {off:e} off its edge");
                let (n,m) = (f.surface.gradient(p),b[other].surface.gradient(p));
                let kink = cad_kernel::util::space::norm(cad_kernel::util::space::cross(n,m));
                assert!(kink <= 1e-9,"the tube meets `{}` at {kink:e} rad",b[other].name);
            }
        }
    }
    tubes
}

/// A square boss `a` across at its foot and `h` high, its sides drafted `draft` in, on a plate 5
/// thick and `2 half` square, and its four uprights and four foot edges.
fn plated_drafted_boss(a: f64,h: f64,draft: f64,half: f64) -> (Brep,Vec<usize>) {
    let square = Profile {names:vec![],origin:[0.,0.,5.],normal:[0.,0.,1.],
        loops:vec![poly(&[[-a/2.,-a/2.,5.],[a/2.,-a/2.,5.],[a/2.,a/2.,5.],[-a/2.,a/2.,5.]])]};
    let boss = drafted(&square,0.,h,draft).unwrap();
    let plated = combined(&block([-half,-half,0.],[half,half,5.]),&boss,Op::Union,0.).unwrap();
    let edges = edges_where(&plated,|q| q[2] > 5.+1e-9 && q[2] < 5.+h-1e-9 && q[0].abs() < half-1.
        || (q[2]-5.).abs() < 1e-9 && q[0].abs() < a/2.+1e-9 && q[1].abs() < a/2.+1e-9);
    assert_eq!(edges.len(),8);
    (plated,edges)
}

/// **A drafted boss's rounded uprights and foot meet on tubes** (issue #1076): the boss's sides lean
/// 3°, so each upright round's axis leans, and the foot's ball, `r` off the plate and `2r` from that
/// axis, runs round it on an ellipse — the corner the tube of radius `r` about it, meeting the plate,
/// the foot's rounds and the upright's round tangent along each of its four edges, each of them its
/// own at its use's parameters. The volume is the plate's and the ball's fill integrated
/// (`drafted_boss_fill`); and at no draft the same call builds the tori of the square boss.
#[test]
fn a_drafted_bosss_rounded_uprights_and_foot_meet_on_tubes() {
    let (a,h,r,draft) = (12.,8.,2.,3f64.to_radians());
    let (plated,edges) = plated_drafted_boss(a,h,draft,20.);
    let round = rounded(&plated,&edges,r,tolerance(plated.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("tube"),Some(&4));
    assert_eq!(kinds(&round).get("torus"),None);
    assert_eq!(tubes_meet_smoothly(&round),4);
    let want = 40.*40.*5.+drafted_boss_fill(a,a,h,draft,r);
    assert!((volume(&round)-want).abs() <= 1e-9*want,"the drafted boss's volume {} against {want} ({:e})",volume(&round),
        (volume(&round)-want)/want);
    // the reference, at no draft, the square boss's closed form
    let square = h*(a*a-(4.-PI)*r*r)+run_round(4.*(a-2.*r),r);
    close("the fill integrated at no draft",drafted_boss_fill(a,a,h,0.,r),square);
}

/// **A drafted pocket's rounded uprights and rim meet on tubes**: the pocket's walls lean 3° out
/// toward its rim, each concave upright round's axis with them, and the rim's ball runs round it on
/// an ellipse. The block loses the pocket's void as it stands rounded: the void is the drafted
/// boss of the opening, standing down from the top, its uprights rounded convex and its foot (the
/// rim) concave (`drafted_boss_fill`).
#[test]
fn a_drafted_pockets_rounded_uprights_and_rim_meet_on_tubes() {
    let (hx,hy,d,r,draft) = (8.,5.,6.,2.,3f64.to_radians());
    let (gx,gy) = (hx+2.*draft.tan(),hy+2.*draft.tan());
    let opening = Profile {names:vec![],origin:[0.,0.,12.],normal:[0.,0.,-1.],
        loops:vec![poly(&[[-gx,-gy,12.],[-gx,gy,12.],[gx,gy,12.],[gx,-gy,12.]])]};
    let cutter = drafted(&opening,0.,2.+d,draft).unwrap();
    let pocket = combined(&block([-15.,-12.,0.],[15.,12.,10.]),&cutter,Op::Cut,0.).unwrap();
    let edges = edges_where(&pocket,|q| q[2] > 10.-d+1e-9 && q[2] < 10.-1e-9 && q[0].abs() < 14.
        || (q[2]-10.).abs() < 1e-9 && q[0].abs() < hx+1e-9 && q[1].abs() < hy+1e-9);
    assert_eq!(edges.len(),8);
    let round = rounded(&pocket,&edges,r,tolerance(pocket.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("tube"),Some(&4));
    assert_eq!(tubes_meet_smoothly(&round),4);
    let want = 30.*24.*10.-drafted_boss_fill(2.*hx,2.*hy,d,draft,r);
    assert!((volume(&round)-want).abs() <= 1e-9*want,"the drafted pocket's volume {} against {want} ({:e})",volume(&round),
        (volume(&round)-want)/want);
}

/// **What a tube cannot close is still refused by name**: an upright leaning 60° or more from the
/// face its foot stands on, about which the ball's ellipse bends tighter than the ball (the tube
/// would fold on itself).
#[test]
fn a_corner_whose_tube_would_fold_is_refused() {
    let (a,h,r,draft) = (40.,4.,1.,52f64.to_radians());
    let (plated,edges) = plated_drafted_boss(a,h,draft,30.);
    let why = rounded(&plated,&edges,r,tolerance(plated.size())).unwrap_err();
    assert!(why.msg.contains("folding on itself"),"{why}");
}

/// **NIST CTC-02's shell rounded in one call** (#1076; brep-bench's integration/nist-ctc-02): its plan
/// at the top the union of a wide hexagon and a narrow rectangle, the rectangle's sides meeting the
/// hexagon's slanted sides at `y = 530`, its walls leaning 2° in down to the floor 360 below, every
/// edge rounded to 25. Where the rectangle's side meets the hexagon's the upright edge is concave,
/// and at its top and its foot it meets two convex rounds: their ball rolls round it on a tube about
/// an ellipse, the four corners built with the rest, every tube meeting its faces tangent
/// (brep-bench rounded each piece apart and filled those corners by rolling a ball, which stopped
/// short of the floor's round).
#[test]
fn nist_ctc_02s_drafted_shell_is_rounded_in_one_call() {
    use cad_kernel::build::offset;
    let (above,floor,draft) = (30.,330.,2f64.to_radians());
    // the plan anticlockwise from above at z = 0, walked clockwise (facing down), moved up to the
    // top and grown there as the draft has it
    let plan = [[-250.,0.],[250.,0.],[250.,400.],[175.,530.],[175.,780.],[-175.,780.],[-175.,530.],
        [-250.,400.]];
    let mut p: Vec<V> = plan.iter().map(|q| [q[0],q[1],above]).collect();
    p.reverse();
    let top = Profile {names:vec![],origin:[0.,0.,above],normal:[0.,0.,-1.],loops:vec![poly(&p)]};
    let shell = drafted(&offset(&top,-above*draft.tan()).unwrap(),0.,above+floor,draft).unwrap();
    let round = rounded(&shell,&all(&shell),25.,tolerance(shell.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round).get("tube"),Some(&4));
    assert_eq!(tubes_meet_smoothly(&round),4);
}

/// **A plate rounded to half its thickness** (brep-bench's fillet/plate-full-round): each side's top
/// and bottom rounds meet on its middle, so the side is gone and the two are one half cylinder; each
/// corner's two balls are one, so the upright edges keep no round. The plate made 3 smaller on
/// every side is the rectangle 34 × 24 at mid-height, and the solid that rectangle swelled by 3:
/// `4896 + 558π` and `1632 + 384π`. Rounded to half its side a cube would be rounded away to
/// nothing, a face with no loop left: refused by name.
#[test]
fn a_plate_rounded_to_half_its_thickness_loses_its_sides() {
    let plate = block([0.;3],[40.,30.,6.]);
    let round = rounded(&plate,&all(&plate),3.,tolerance(plate.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",8),("plane",2),("sphere",8)]));
    close("the plate's volume",volume(&round),4896.+558.*PI);
    close("the plate's area",total_area(&round),1632.+384.*PI);
    let cube = block([0.;3],[10.;3]);
    let e = rounded(&cube,&all(&cube),5.,tolerance(cube.size())).unwrap_err();
    assert!(e.msg.contains("rounded away to nothing"),"{e}");
}

/// **A round swallowing a flat thinner than its ball** (brep-bench's
/// fillet/round-swallowing-a-tiny-face): a block's upright edge broken by a flat 0.0001 back along
/// each side, the flat's two edges rounded 1 together. No ball of radius 1 touches so narrow a flat:
/// the round runs from side to side, a quarter cylinder about x = y = 9, and the flat is gone —
/// `5(100 − (1 − π/4))` and `2(100 − (1 − π/4)) + 5(38 + π/2)`. A flat wide enough to hold the ball
/// keeps its two rounds and itself.
#[test]
fn a_flat_thinner_than_the_ball_is_swallowed_by_its_round() {
    let broken = |flat: f64| {
        let mut floor = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],
            loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,10.-flat,0.],[10.-flat,10.,0.],[0.,10.,0.]])]};
        floor.names = vec![["front","right","flat","back","left"].map(String::from).to_vec()];
        let b = prism(&floor,0.,5.).unwrap();
        let edges = edges_where(&b,|p| (p[2]-2.5).abs() < 1e-9 && p[0] > 1. && p[1] > 1.);
        assert_eq!(edges.len(),2);
        rounded(&b,&edges,1.,tolerance(b.size())).unwrap()
    };
    let corner = square_run(1.);
    let swallowed = broken(1e-4);
    swallowed.check(1e-9).unwrap();
    assert!(swallowed.faces().iter().all(|f| f.name != "flat"));
    close("the block's volume",volume(&swallowed),5.*(100.-corner));
    close("the block's area",total_area(&swallowed),2.*(100.-corner)+5.*(38.+PI/2.));
    let kept = broken(3.);
    assert!(kept.faces().iter().any(|f| f.name == "flat"));
    assert_eq!(kinds(&kept).get("cylinder"),Some(&2));
}

/// The box from the origin to (20, 14, 10), its corner at the origin cut off by the plane
/// `x/6 + y/4 + z/2 = 1`: its corners, the cut's three first.
pub(crate) const CUT: [V;10] = [[6.,0.,0.],[0.,4.,0.],[0.,0.,2.],[20.,0.,0.],[0.,14.,0.],[0.,0.,10.],[20.,14.,0.],[20.,0.,10.],[0.,14.,10.],
    [20.,14.,10.]];

/// **A corner's cut the ball does not reach is swallowed** (brep-bench's
/// fillet/corner-cut-block-every-edge-rounded-past-its-cut and -to-its-cut): a box's corner cut off
/// aslant, all fifteen edges rounded to `r`. Shrunk by `r` the cut's triangle is `1 − r/3` of its
/// size: at 2 it is there still, a plane among seven; at 3 a point, the corner's ball touching the
/// cut there; past 3 nowhere. From 3 on the solid is the box rounded all over, each edge the cut
/// had shortened whole again.
#[test]
fn a_corners_cut_the_ball_does_not_reach_is_swallowed() {
    let b = hull(&CUT).unwrap();
    let kept = rounded(&b,&all(&b),2.,tolerance(b.size())).unwrap();
    assert_eq!(kinds(&kept).get("plane"),Some(&7));
    for r in [3.,3.5,4.,4.9] {
        let out = rounded(&b,&all(&b),r,tolerance(b.size())).unwrap_or_else(|e| panic!("{r}: {e}"));
        out.check(1e-9).unwrap();
        assert_eq!(kinds(&out),BTreeMap::from([("cylinder",12),("plane",6),("sphere",8)]),"{r}");
        let (v,a) = rounded_box(20.,14.,10.,r);
        close("the block's volume",volume(&out),v);
        close("the block's area",total_area(&out),a);
    }
}

/// **An edge left sharp stays sharp where a face beside it is swallowed**: of the same block only
/// the cut's three edges are rounded, past what the cut holds. With the cut gone nothing is left to
/// round but the box's own edges, run on to their corner, which were not asked for: refused.
#[test]
fn an_edge_left_sharp_is_not_rounded_where_a_face_is_swallowed() {
    let b = hull(&CUT).unwrap();
    let cut = edges_where(&b,|p| (p[0]/6.+p[1]/4.+p[2]/2.-1.).abs() < 1e-9);
    assert_eq!(cut.len(),3);
    let why = rounded(&b,&cut,4.,tolerance(b.size())).unwrap_err().to_string();
    assert!(why.contains("do not meet once it is deleted"),"{why}");
}

/// **A taper's top narrower than the ball is swallowed, its sides' rounds meeting along a ridge**
/// (brep-bench's fillet/tapered-block-every-edge-rounded-past-its-top): the block on the rectangle
/// 24 × 16, 20 tall, its sides leaning in 15°, all twelve edges rounded to 4. No ball of 4 inside
/// touches the top: shrunk, the block is a hip roof with a ridge 8 long, an edge it does not have
/// itself. By Steiner's formula over that roof.
#[test]
fn a_tapers_top_narrower_than_the_ball_is_swallowed() {
    let (r,tilt) = (4f64,15f64.to_radians());
    let k = 20.*tilt.tan();
    let corners: Vec<V> = [(0.,12.,8.),(20.,12.-k,8.-k)].iter().flat_map(|&(z,a,b)| [[-a,-b,z],[a,-b,z],[a,b,z],[-a,b,z]]).collect();
    let b = hull(&corners).unwrap();
    let out = rounded(&b,&all(&b),r,tolerance(b.size())).unwrap();
    out.check(1e-9).unwrap();
    // the base, four sides, a base edge and a hip for each and the ridge, and six corners
    assert_eq!(kinds(&out),BTreeMap::from([("cylinder",9),("plane",5),("sphere",6)]));
    let t = tilt.tan();
    let (p,q) = (12.-r/tilt.cos(),8.-r/tilt.cos());
    let (at,top) = ([p-r*t,q-r*t],q/t);
    let solid = |z: f64| 4.*(p*q*z-(p+q)*t*z*z/2.+t*t*z*z*z/3.);
    let side = |z: f64| (p+q)*z-t*z*z;
    let v = solid(top)-solid(r);
    let s = 4.*at[0]*at[1]+4./tilt.cos()*(side(top)-side(r));
    let m = 0.5*(7.*PI/12.*4.*(at[0]+at[1])+4.*at[1]*(2.+1./(t*t)).sqrt()*tilt.sin().powi(2).acos()+5.*PI/6.*8.);
    close("the block's volume",volume(&out),v+s*r+m*r*r+4.*PI*r*r*r/3.);
    close("the block's area",total_area(&out),s+2.*m*r+4.*PI*r*r);
}

/// A half cylinder of radius `big` about x, `length` long, lying on its flat (`z = 0`): its two
/// ends planes, its flat a plane, its side a cylinder, each straight edge where the flat meets the
/// side one of the side's rulings.
fn half_cylinder(big: f64,length: f64) -> Brep {
    use cad_kernel::build::ProfileEdge;
    use cad_kernel::geom::Frame;
    let frame = Frame::new([0.;3],[1.,0.,0.],[0.,1.,0.]);
    let loop_ = vec![ProfileEdge::Line {a:[0.,-big,0.],b:[0.,big,0.]},ProfileEdge::Arc {frame,r:big,span:Some([0.,PI])}];
    prism(&Profile {origin:[0.;3],normal:[1.,0.,0.],names:vec![],loops:vec![loop_]},0.,length).unwrap()
}

/// What a half cylinder's rounds take (`half_cylinder`, radius `big`), each round's section
/// integrated along the length it runs, by Gauss–Legendre: no B-rep read.
///
/// The round along the flat's edge with the side (`y = big`) is the ball of radius `r` between the
/// plane `z = 0` and the cylinder, its centre at `(y_c, r)`, `y_c = √((big − r)² − r²)`: its section
/// lies over `z` in `[0, z_t]` (`z_t = r big / (big − r)`, where it touches the side) between the
/// ball's arc `y = y_c + √(r² − (z − r)²)` and the side `y = √(big² − z²)`. The round along an end's
/// edge with the flat is the square corner's, `x ≤ r − √(r² − (r − z)²)` over `z` in `[0, r]`.
///
/// Where they meet at the corner `(0, big, 0)`, the mitre bisects their axes, through the crossing
/// of their spines `(r, y_c, r)`: the side's round keeps `x ≥ r − (y − y_c)`, the end's `y ≤ y_c + r −
/// x` — the first's arc turns further than the second's, past the mitre out onto the end, where
/// `y > y_c + r` reaches `x = 0` before the mitre. A round run on to an end plane square to it keeps
/// what lies short of that plane; one run out on the side keeps what lies within the cylinder.
/// Here the union of the two rounds' prisms run on (the wedge's rule, below) is each prism cut at
/// the mitre and at the faces it runs out on, which is what is integrated.
///
/// `(side, end)`: the side round's section integrated against `length` less what the mitre takes
/// at `mitres` of its ends (`∫∫ max(0, r − (y − y_c))`); the end round's, run between the mitre at
/// `y = big` and, at `y = −big`, a mitre (`mirrored`) or a run out on the side.
fn half_cylinder_rounds(big: f64,length: f64,r: f64,mitres: f64,mirrored: bool) -> (f64,f64) {
    let rule = gauss_legendre(12);
    let yc = ((big-r).powi(2)-r*r).sqrt();
    let zt = r*big/(big-r);
    // the side round: across, between the ball's arc and the side; the mitre's bite where the
    // section reaches within `r` of the spine's crossing
    let across = |z: f64| -> f64 {
        let (lo,hi) = (yc+(r*r-(z-r).powi(2)).max(0.).sqrt(),(big*big-z*z).sqrt());
        let bite = 0.5*(yc+r-lo).max(0.).powi(2)-0.5*(yc+r-hi).max(0.).powi(2);
        length*(hi-lo)-mitres*bite
    };
    // `z = a + (b − a) u²` takes the arc's square root at `z = 0` smooth; the bite turns at `z_k`,
    // where the side stands `r` past the spines' crossing
    let zk = (big*big-(yc+r).powi(2)).max(0.).sqrt().min(zt);
    let side = composite(&rule,0.,1.,64,&|u| across(zk*u*u)*2.*zk*u)+composite(&rule,zk,zt,64,&across);
    // the end round: `z = r (1 − cos φ)`, its corner's edge `x = r − r sin φ` wide
    let wide = |phi: f64| r-r*phi.sin();
    let reach = |x: f64,z: f64| (big*big-z*z).sqrt().min(yc+r-x);
    let end = composite(&rule,0.,PI/2.,64,&|phi| {
        let (z,w) = (r*(1.-phi.cos()),wide(phi));
        // along y, from the far end to the mitre: its length integrated across `x` in `[0, w]`
        let far = |x: f64| if mirrored { reach(x,z) } else { (big*big-z*z).sqrt() };
        composite(&rule,0.,w,4,&|x| reach(x,z)+far(x))*r*phi.sin()
    });
    (side,end)
}

/// A half cylinder of radius 10 and length 30 with the straight edges of its flat that `pick` takes
/// (`want` of them) rounded to 1: checked, its faces of each kind `faces`, and its volume the half
/// cylinder's less what its rounds take (`half_cylinder_rounds`: `rounds` side rounds and as many
/// end rounds, each side round mitred at `mitres` of its ends, each end round `mirrored`), within
/// `bar`.
fn half_cylinder_rounded(pick: impl Fn(V) -> bool,want: usize,faces: [(&str,usize);2],(rounds,mitres,mirrored): (f64,f64,bool),
    bar: f64) {
    let (big,length,r) = (10.,30.,1.);
    let solid = half_cylinder(big,length);
    let edges = edges_where(&solid,pick);
    assert_eq!(edges.len(),want);
    let round = rounded(&solid,&edges,r,tolerance(solid.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from(faces));
    let (side,end) = half_cylinder_rounds(big,length,r,mitres,mirrored);
    let want = PI*big*big/2.*length-rounds*(side+end);
    assert!((volume(&round)-want).abs() <= bar*want,"the bar's volume: {} against {want}",volume(&round));
}

/// **A half cylinder's flat rounded where it meets the side and the ends** (#1075): four straight
/// rounds, those along the side's rulings beside the cylinder, each corner's third edge — where an
/// end meets the side, a half circle — left sharp. At each corner the two rounds meet mitred in the
/// plane bisecting their axes; the side's round, whose arc turns further than the end's, runs on
/// past the mitre's ellipse out onto the end plane, to where its contact meets the half circle. Its
/// volume is the half cylinder's less what each round's section takes along its run, integrated
/// (`half_cylinder_rounds`).
#[test]
fn a_half_cylinders_rounds_meet_mitred_beside_its_side() {
    let flat = |q: V| q[2].abs() < 1e-9 && (q[1].abs() < 10.-1e-9 || q[0] > 1e-9 && q[0] < 30.-1e-9);
    half_cylinder_rounded(flat,4,[("cylinder",5),("plane",3)],(2.,2.,true),1e-10);
}

/// **A chain of two rounds over a cylinder, mitred at one corner and run out at both others**
/// (#1075): a half cylinder's flat rounded along one of its edges with the side and one of its edges
/// with an end. They meet mitred at the corner they share; the side's round runs out on the far end
/// (a plane square to it: its end a circle), and the end's runs out on the side — its end where its
/// cylinder crosses the half cylinder's, traced on both. Its volume is the half cylinder's less each
/// round's section along its run (`half_cylinder_rounds`).
#[test]
fn a_chain_of_rounds_over_a_cylinder_is_mitred_and_runs_out_on_it() {
    let two = |q: V| q[2].abs() < 1e-9 && (q[1] > 10.-1e-9 || q[0].abs() < 1e-9 && q[1].abs() < 10.-1e-9);
    half_cylinder_rounded(two,2,[("cylinder",3),("plane",3)],(1.,1.,false),1e-9);
}

/// **Rounds meeting a face they share at different angles, mitred** (#1075): a prism along y on a
/// trapezoid, its top's edges with the slanted side (at 116.6°) and with the end `y = 0` (square)
/// rounded. Their arcs turn through 63.4° and 90°, so the mitre's ellipse, in the plane bisecting
/// their axes, ends where the slanted side's round touches the slanted side, and the end's round
/// runs on past it, out on the slanted side, to where its contact meets the edge the side and the
/// end keep sharp. Each round runs out square at its other end. Run on until they meet, the two
/// rounds take the union of their prisms — each round's section carried along its whole run within
/// the prism: the slanted side's `8 s_A`, the end's from the slanted side `x = z / 2` to `x = 10`
/// — less what both take, at each height the product of the two sections' widths there (no B-rep
/// read). Past the mitre the end's round takes more than the plane would leave it: its prism there
/// stands beyond the slanted side's round's, which a cut at the mitre would miss (1e-4).
#[test]
fn rounds_meeting_their_face_at_different_angles_are_mitred() {
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,0.,6.],[3.,0.,6.]])]};
    let wedge = prism(&section,0.,8.).unwrap();
    let top = |q: V| (q[2]-6.).abs() < 1e-9 && (q[1].abs() < 1e-9 || (q[0]-3.).abs() < 1e-9);
    let edges = edges_where(&wedge,top);
    assert_eq!(edges.len(),2);
    let r = 1.;
    let round = rounded(&wedge,&edges,r,tolerance(wedge.size())).unwrap();
    round.check(1e-9).unwrap();
    assert_eq!(kinds(&round),BTreeMap::from([("cylinder",2),("plane",6)]));
    // the slanted side `x = z / 2` meets the top at `α`; the ball beside both stands at `x_A`
    let alpha = PI-2f64.atan();
    let xa = 3.+r/(alpha/2.).tan();
    let zc = 6.-r;
    let rule = gauss_legendre(12);
    let slanted = r*r*(1./(alpha/2.).tan()-(PI-alpha)/2.);
    // the end's round: `v = 6 − z = r (1 − cos φ)` down from the top, `r − r sin φ` wide, run from
    // the slanted side to `x = 10`
    let end_round = composite(&rule,0.,PI/2.,64,&|phi| {
        let v = r*(1.-phi.cos());
        (r-r*phi.sin())*(10.-(3.-v/2.))*r*phi.sin()
    });
    // both: over `z = z_c + r cos φ` from the top to the slanted side's touch (`cos φ = 1 / √5`),
    // the slanted side's round `x_A − r sin φ − z / 2` wide and the end's `r − √(r² − (r − v)²)`
    let both = composite(&rule,0.,(1./5f64.sqrt()).acos(),64,&|phi| {
        let z = zc+r*phi.cos();
        let v = 6.-z;
        (xa-r*phi.sin()-z/2.)*(r-(r*r-(r-v).powi(2)).max(0.).sqrt())*r*phi.sin()
    });
    let want = 0.5*(10.+7.)*6.*8.-(8.*slanted+end_round-both);
    assert!((volume(&round)-want).abs() <= 1e-12*want,"the wedge's volume: {} against {want}",volume(&round));
}
