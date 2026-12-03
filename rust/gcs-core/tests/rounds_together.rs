//! **Edges rounded together** (`brep::rounds::rounded`): a set of a solid's edges rounded in one
//! call, the kernel placing each round and each corner's ball. Each solid is held to its closed
//! forms: a convex polyhedron whose every edge is rounded to `r` is the polyhedron its faces moved
//! in by `r` bound, grown by the ball, so by Steiner's formula its volume is `V′ + S′ r + M r² +
//! 4πr³/3` and its area `S′ + 2 M r + 4πr²`, with `M = Σ l (π − θ) / 2` over the inner one's
//! edges (`θ` the angle between the faces there).
use crate::brep::{block,poly,total_area};
use crate::common::rounds::{kinds,mitred,root_ring,square_run};
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{drafted,prism,Profile};
use gcs_core::brep::geom::{tolerance,Rigid,V};
use gcs_core::space::{dot,sub};
use gcs_core::brep::props::volume;
use gcs_core::brep::rounds::rounded;
use gcs_core::brep::topo::Brep;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// The edges of `b` whose middles `pick` takes.
fn edges_where(b: &Brep,pick: impl Fn(V) -> bool) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| { let ed = &b.edges[e]; pick(ed.point(0.5*(ed.t[0]+ed.t[1]),&b.vertices)) }).collect()
}

fn all(b: &Brep) -> Vec<usize> { (0..b.edges.len()).collect() }

fn close(what: &str,got: f64,want: f64) {
    assert!((got-want).abs() <= 1e-12*want.abs().max(1.),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

/// A box `a × b × c` with every edge rounded to `r`: its volume and area by Steiner's formula.
fn rounded_box(a: f64,b: f64,c: f64,r: f64) -> (f64,f64) {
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
    assert!(round.faces.iter().filter(|f| f.surface.kind() != "plane").all(|f| f.reversed));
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
    // a prism along y on a trapezoid: its top meets the slanted side and the end square to it
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,0.,6.],[3.,0.,6.]])]};
    let wedge = prism(&section,0.,8.).unwrap();
    let tol = tolerance(wedge.size());
    let top = |q: V| (q[2]-6.).abs() < 1e-9 && (q[1].abs() < 1e-9 || (q[0]-3.).abs() < 1e-9);
    let edges = edges_where(&wedge,top);
    assert_eq!(edges.len(),2);
    let why = rounded(&wedge,&edges,1.,tol).unwrap_err();
    assert!(why.contains("no mitre"),"{why}");
    let cube = block([0.;3],[10.;3]);
    let why = rounded(&cube,&all(&cube),5.5,tolerance(cube.size())).unwrap_err();
    assert!(why.contains("larger than the face"),"{why}");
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
    assert!(round.faces.iter().filter(|f| f.surface.kind() == "cylinder").all(|f| f.reversed));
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
    let arc = (tx-ty)/(3.*n as f64)*(0..=n).map(|i| {
        let wt = if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. };
        wt*speed(ty+(tx-ty)*i as f64/n as f64)
    }).sum::<f64>();
    let area = 4.*xs*ys-4.*corner;
    let perimeter = 4.*qx[1]+4.*qy[0]+4.*arc;
    let slab = r*area-PI*r*r/4.*perimeter+2.*PI*r*r*r/3.;
    let gap = 4.*(qx[1]+qy[0])*r*r/2.*(t-draft)+4.*corner_gap(hx,hy,draft,r,c,[a1,a2],[ty,tx]);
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
            let p = [q[0]-s[i]*a[0],q[1]-s[i]*a[1],q[2]-s[i]*a[2]];
            let (o,b) = planes[1-i];
            if s[i] > 0. && dot(o,p)-b <= 0. { return s[i] }
        }
        let e = sub(q,at);
        let along = dot(e,d);
        (dot(e,e)-along*along).sqrt()
    };
    let simpson = |n: usize,f: &dyn Fn(f64) -> f64| -> f64 {
        (0..=n).map(|i| (if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. })*f(i as f64/n as f64))
            .sum::<f64>()/(3.*n as f64)
    };
    let across = |th: f64| -> f64 {
        let (cs,sn) = (th.cos(),th.sin());
        let p = [at[0]+(a1*cs*m[0]+a2*sn*w[0]),at[1]+(a1*cs*m[1]+a2*sn*w[1]),r];
        let speed = (a1*a1*sn*sn+a2*a2*cs*cs).sqrt();
        let bend = a1*a2/speed.powi(3);
        let out = [(a2*cs*m[0]+a1*sn*w[0])/speed,(a2*cs*m[1]+a1*sn*w[1])/speed,0.];
        // the contact: square from the centre toward the upright round's axis
        let e = sub(at,p);
        let foot = sub(e,[d[0]*dot(e,d),d[1]*dot(e,d),d[2]*dot(e,d)]);
        let contact = (-foot[2]).atan2(-dot(foot,out));
        let ray = |phi: f64| -> f64 {
            let dir = [-out[0]*phi.cos(),-out[1]*phi.cos(),-phi.sin()];
            let q = |rho: f64| [p[0]+rho*dir[0],p[1]+rho*dir[1],p[2]+rho*dir[2]];
            let (mut lo,mut hi) = (r,2.*r);
            for _ in 0..80 { let mid = 0.5*(lo+hi); if wedge(q(mid)) > r { lo = mid } else { hi = mid } }
            let rho = 0.5*(lo+hi);
            let cut = |x: f64| x*x/2.-bend*phi.cos()*x*x*x/3.;
            cut(rho)-cut(r)
        };
        speed*contact*simpson(64,&|s| ray(contact*s))
    };
    (t1-t0)*simpson(64,&|s| across(t0+(t1-t0)*s))
}

/// Each tube's face as built: every point of each of its edges is the tube's at that use's
/// parameters (`Pcurve::at`, its ends inverted), and its face across that edge is tangent to it
/// there — the plane its foot stands on, the cylinders its pair and its lone round end on.
fn tubes_meet_smoothly(b: &Brep) -> usize {
    let uses = b.uses();
    let bar = 1e-12*b.size();
    let mut tubes = 0;
    for (fi,f) in b.faces.iter().enumerate().filter(|(_,f)| f.surface.kind() == "tube") {
        tubes += 1;
        for c in f.loops.iter().flatten() {
            let ed = &b.edges[c.edge as usize];
            let other = uses[c.edge as usize].iter().map(|u| u.0).find(|&g| g != fi).expect("an edge between two faces");
            for k in 0..=8 {
                let t = ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/8.;
                let p = ed.point(t,&b.vertices);
                let uv = c.pcurve.at(t,ed,&f.surface,&b.vertices);
                let off = gcs_core::space::distance(f.surface.point(uv),p);
                assert!(off <= bar,"the tube's point at its use's parameters stands {off:e} off its edge");
                let (n,m) = (f.surface.gradient(p),b.faces[other].surface.gradient(p));
                let kink = gcs_core::space::norm(gcs_core::space::cross(n,m));
                assert!(kink <= 1e-9,"the tube meets `{}` at {kink:e} rad",b.faces[other].name);
            }
        }
    }
    tubes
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
    let square = Profile {names:vec![],origin:[0.,0.,5.],normal:[0.,0.,1.],
        loops:vec![poly(&[[-a/2.,-a/2.,5.],[a/2.,-a/2.,5.],[a/2.,a/2.,5.],[-a/2.,a/2.,5.]])]};
    let boss = drafted(&square,0.,h,draft).unwrap();
    let plated = combined(&block([-20.,-20.,0.],[20.,20.,5.]),&boss,Op::Union,0.).unwrap();
    let edges = edges_where(&plated,|q| q[2] > 5.+1e-9 && q[2] < 5.+h-1e-9 && q[0].abs() < 19.
        || (q[2]-5.).abs() < 1e-9 && q[0].abs() < a/2.+1e-9 && q[1].abs() < a/2.+1e-9);
    assert_eq!(edges.len(),8);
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
    let square = Profile {names:vec![],origin:[0.,0.,5.],normal:[0.,0.,1.],
        loops:vec![poly(&[[-a/2.,-a/2.,5.],[a/2.,-a/2.,5.],[a/2.,a/2.,5.],[-a/2.,a/2.,5.]])]};
    let boss = drafted(&square,0.,h,draft).unwrap();
    let plated = combined(&block([-30.,-30.,0.],[30.,30.,5.]),&boss,Op::Union,0.).unwrap();
    let edges = edges_where(&plated,|q| q[2] > 5.+1e-9 && q[2] < 5.+h-1e-9 && q[0].abs() < 29.
        || (q[2]-5.).abs() < 1e-9 && q[0].abs() < a/2.+1e-9 && q[1].abs() < a/2.+1e-9);
    assert_eq!(edges.len(),8);
    let why = rounded(&plated,&edges,r,tolerance(plated.size())).unwrap_err();
    assert!(why.contains("folding on itself"),"{why}");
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
    use gcs_core::brep::build::offset;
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
    assert!(e.contains("rounded away to nothing"),"{e}");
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
    assert!(swallowed.faces.iter().all(|f| f.name != "flat"));
    close("the block's volume",volume(&swallowed),5.*(100.-corner));
    close("the block's area",total_area(&swallowed),2.*(100.-corner)+5.*(38.+PI/2.));
    let kept = broken(3.);
    assert!(kept.faces.iter().any(|f| f.name == "flat"));
    assert_eq!(kinds(&kept).get("cylinder"),Some(&2));
}
