//! **Two cylinders whose axes cross, or pass a hair apart, at radii equal or nearly** (#994,
//! fixture 146: a Ø12 groove whose axis lies in a pocket's floor through the pocket end's axis,
//! refused with "a shell of the arrangement is kept on one side of a plane" or "a cylinder's
//! pieces do not close"). Their meeting is the Steinmetz pair of ellipses crossing at two necks,
//! or two loops that come within `2 √(2 r δ)` of each other there, `δ` the radii's difference.
//! `ssi::crossed_cylinders` reads the ellipses for `δ` and the axes' gap within the tolerance, and
//! past it, where the lesser goes right through the other, the two loops as graphs over the
//! lesser's angle, every point on both surfaces and sampled so that no projection between two
//! crosses a neck to the other loop. Every Boolean of the two rods, either way round, is held to
//! the closed form of what they share: at the height `t` along the axes' common normal the rods'
//! sections are strips `2 √(r² − t²)` and `2 √(s² − (t − e)²)` wide crossing at the lean `θ`, a
//! parallelogram of their product over `sin θ`, integrated over `t` by composite Gauss–Legendre
//! after `t = c + h sin φ` (`common::rounds::rods_shared`, smooth at both ends).
use cad_kernel::boolean::{boolean,combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

use crate::common::rounds::{composite,gauss_legendre,rods_shared};
use crate::cylinders_touching::TOL;

/// A rod of radius `r` about the line through `c` along `d` (unit), `half` either side.
fn rod(c: V,d: V,r: f64,half: f64) -> Brep {
    let x = if d[2].abs() < 0.9 { [d[1],-d[0],0.] } else { [1.,0.,0.] };
    let n = (x[0]*x[0]+x[1]*x[1]+x[2]*x[2]).sqrt();
    let circle = ProfileEdge::Arc {frame:Frame::new(c,d,[x[0]/n,x[1]/n,x[2]/n]),r,span:None};
    prism(&Profile {names:vec![],origin:c,normal:d,loops:vec![vec![circle]]},-half,half).unwrap()
}

/// The rods: radius 6 along x, and `6 + dr` turned `theta` from it about z, lifted `e`.
fn pair(dr: f64,theta: f64,e: f64) -> (Brep,Brep,f64) {
    // (what they share reaches `6 (1 + cos θ) / sin θ` along each)
    let half = 30.+6.*(1.+theta.cos())/theta.sin();
    let a = rod([0.;3],[1.,0.,0.],6.,half);
    let b = rod([0.,0.,e],[theta.cos(),theta.sin(),0.],6.+dr,half);
    (a,b,rods_shared(6.,6.+dr,theta,e))
}

/// Every Boolean of the rods either way round: closed, and their volumes the closed form's.
fn held(dr: f64,deg: f64,e: f64) {
    let (a,b,common) = pair(dr,deg.to_radians(),e);
    let what = format!("radii 6 and 6{dr:+e} at {deg}°, {e:e} apart");
    // the rods' own volumes and the closed form's measured alike, to the bar of the traced loops
    every_boolean(&a,&b,common,1e-7,&what,|x,y,op| boolean(x,y,op,TOL));
}

/// Every Boolean of `a` and `b` either way round, made by `combine`: closed, and their volumes those
/// of the rods' own and `common` between them, to `bar` of `common`.
fn every_boolean(a: &Brep,b: &Brep,common: f64,bar: f64,what: &str,
    combine: impl Fn(&Brep,&Brep,Op) -> Result<Brep,cad_kernel::KernelError>) {
    let (va,vb) = (volume(a),volume(b));
    for (x,y,vx,vy) in [(a,b,va,vb),(b,a,vb,va)] {
        for (op,want) in [(Op::Union,vx+vy-common),(Op::Cut,vx-common),(Op::Common,common)] {
            let out = combine(x,y,op).unwrap_or_else(|m| panic!("{what}, {op:?}: {m}"));
            out.check(1e-8).unwrap_or_else(|m| panic!("{what}, {op:?}: {m}"));
            let v = volume(&out);
            assert!((v-want).abs() <= bar*common,"{what}, {op:?}: {v} against {want} ({:.1e})",(v-want)/common);
        }
    }
}

const DR: [f64;17] = [0.,1e-8,-1e-8,1.5e-7,-1.5e-7,5e-7,-5e-7,1e-6,-1e-6,5e-6,-5e-6,1e-5,-1e-5,1e-4,-1e-4,1e-2,-1e-2];

#[test]
fn rods_crossing_square_at_radii_nearly_equal() { for dr in DR { held(dr,90.,0.) } }

#[test]
fn rods_crossing_at_60_at_radii_nearly_equal() { for dr in DR { held(dr,60.,0.) } }

#[test]
fn rods_crossing_at_30_at_radii_nearly_equal() { for dr in DR { held(dr,30.,0.) } }

/// **Of one radius with axes that cross, the two ellipses at a lean of any size** (#931): under
/// `SHALLOW` (1.003°) as over it, down to a twentieth of a degree, the ellipses 27,500 long.
#[test]
fn rods_of_one_radius_crossing_at_a_small_lean() { for deg in [1.01,1.,0.5,0.2177,0.1,0.05] { held(0.,deg,0.) } }

/// Two rods of `r` leaning `h` either side of x, `e` apart in height, each cut by the planes 10 either
/// side of their crossing, square to x.
fn short_pair(r: [f64;2],h: f64,e: f64) -> (Brep,Brep) {
    let q = [[-10.,-20.],[10.,-20.],[10.,20.],[-10.,20.]].map(|[x,y]| [x,y,-20.]);
    let edges = (0..4).map(|i| ProfileEdge::Line {a:q[i],b:q[(i+1)%4]}).collect();
    let slab = prism(&Profile {names:vec![],origin:q[0],normal:[0.,0.,1.],loops:vec![edges]},0.,40.).unwrap();
    let cut = |r: f64,s: f64,z: f64| combined(&rod([0.,0.,z],[h.cos(),s*h.sin(),0.],r,20.),&slab,Op::Common,0.).unwrap();
    (cut(r[0],1.,0.),cut(r[1],-1.,e))
}

/// Simpson's rule over `[a, b]`.
fn simpson(a: f64,b: f64,n: usize,f: impl Fn(f64) -> f64) -> f64 {
    (0..=n).map(|i| (if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. })*f(a+(b-a)*i as f64/n as f64)).sum::<f64>()*(b-a)/(3*n) as f64
}

/// The same crossing where the rods end well short of the ellipses' ends, as two moves of a ball-end
/// mill leave them. At `x` along the line midway between them their sections are two ellipses `6 /
/// cos h` by 6, `h` half the lean, their centres `2 x tan h` apart: circles of 6 stretched, sharing
/// a lens.
#[test]
fn rods_of_one_radius_crossing_within_their_ends() {
    for deg in [1.01_f64,1.,0.5,0.2177,0.1] {
        let h = 0.5*deg.to_radians();
        let (a,b) = short_pair([6.;2],h,0.);
        let lens = |x: f64| { let c = x*h.sin()/6.; 36.*(2.*c.acos()-2.*c*(1.-c*c).sqrt())/h.cos() };
        let common = 2.*simpson(0.,10.,2000,lens);
        every_boolean(&a,&b,common,1e-7,&format!("rods of 6 at {deg}°, 20 long"),|x,y,op| boolean(x,y,op,TOL));
    }
}

/// Past it, on the other side of the exception, nothing is built as if the axes crossed: radii or
/// axes apart by more than the tolerance times the lean are cut right, or refused by name. (What they
/// share by its strips: at `x` and the height `z`, two chords `2 √(r² − z²) / cos h` long about
/// centres `2 x tan h` apart.)
#[test]
fn rods_nearly_of_one_radius_at_a_small_lean_are_cut_right_or_refused() {
    // (each traced, a few seconds: one Boolean of the one pair and of the other)
    for (dr,e) in [(1e-6,0.),(0.,1e-5)] {
        let h = 0.5*0.2177_f64.to_radians();
        let (a,b) = short_pair([6.,6.+dr],h,e);
        let chord = |r: f64,z: f64| (r*r-z*z).max(0.).sqrt()/h.cos();
        let strip = |x: f64,z: f64| {
            let (p,q,d) = (chord(6.,z),chord(6.+dr,z-e),2.*x*h.tan());
            (p.min(d+q)-(-p).max(d-q)).max(0.)
        };
        let common = 2.*simpson(0.,10.,200,|x| simpson(-0.5*PI,0.5*PI,400,|u| strip(x,6.*u.sin())*6.*u.cos()));
        let Ok(out) = boolean(&a,&b,Op::Cut,TOL) else { continue };
        let (v,want) = (volume(&out),volume(&a)-common);
        assert!((v-want).abs() <= 1e-5*common,"radii {dr:e} apart, axes {e:e}: {v} against {want}");
    }
}

/// Axes passing a hair apart, the radii further apart than that: the lesser still goes right
/// through the other, two loops. (Of one radius, the axes' gap opens one neck and closes the other
/// into a turn: one loop — `rods_of_one_radius_passing_a_hair_apart` below for the bench's rods, and
/// see `contract/intersection.md` for the rest.)
#[test]
fn rods_passing_a_hair_apart() {
    for e in [1e-7,1e-6,1e-4] {
        for deg in [90.,60.,30.] {
            for dr in [1e-2,-1e-2,1e-3,-1e-3] { held(dr,deg,e) }
        }
    }
}

/// **Two rods of one radius crossed square, their axes a hair apart, are combined** (brep-bench's
/// `tangent/equal-cylinders-crossing-a-hair-apart`, from brep-conformance's
/// `equal-cylinders-just-missing`): rods of radius 3.5 and length 14, along x and along y, the
/// second's axis lifted `e`. Their walls meet in one loop through the ellipses' two necks, at well
/// under a degree beside them (0.64° at `e = 2e-4`), so the march along `∇a × ∇b` is refused there
/// as shallow and the loop is marched in both surfaces' parameters (`meeting::parametric`). Its
/// cubic is refined while each round still halves its worst stray from the meeting: held to three
/// rounds, the loop, 54 long and met at under a degree, stood 1.2e-8 off where its fit asks a
/// quarter of the tolerance, its polyline asked more points than it allows, and the meeting was
/// refused ("a cylinder and a cylinder meet at 0.64° … nearly touching"). Every Boolean either way
/// round is closed and holds the closed form (`rods_shared`: each rod reaches past the other's
/// side, so what they share is the infinite rods').
#[test]
fn rods_of_one_radius_passing_a_hair_apart() {
    let (r,half) = (3.5,7.);
    for e in [2e-4,1e-3] {
        let a = rod([0.;3],[1.,0.,0.],r,half);
        let b = rod([0.,0.,e],[0.,1.,0.],r,half);
        let what = format!("rods of radius {r}, {e:e} apart");
        every_boolean(&a,&b,rods_shared(r,r,PI/2.,e),1e-9,&what,|x,y,op| combined(x,y,op,0.));
    }
}

/// **Fixture 146's shape**: a block 100 × 60 × 20; an obround pocket from x 24 to 66 across
/// `y = 30`, its ends half cylinders of 6 about upright axes at x 30 and 60, clipped flat at the
/// floor `z = 10`; a groove of radius `rho` along x whose axis lies in that floor, `dy` beside the
/// ends' axes — cut in each of three orders. What is left is the block less the pocket and the
/// groove, plus what they share: the groove's upper half within the pocket's outline, at each `y`
/// the obround's length `30 + 2 √(36 − (y − 30)²)` times the half disc's height there.
#[test]
fn a_groove_in_a_pockets_floor_through_its_ends_axes() {
    let xy: V = [0.,0.,1.];
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let arc = |c: [f64;2],a0: f64,a1: f64| ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],xy,[1.,0.,0.]),r:6.,span:Some([a0,a1])};
    let block = {
        let p = Profile {names:vec![],origin:[0.;3],normal:xy,loops:vec![vec![line([0.,0.,0.],[100.,0.,0.]),line([100.,0.,0.],[100.,60.,0.]),
            line([100.,60.,0.],[0.,60.,0.]),line([0.,60.,0.],[0.,0.,0.])]]};
        prism(&p,0.,20.).unwrap()
    };
    let pocket = {
        let e = vec![line([30.,24.,0.],[60.,24.,0.]),arc([60.,30.],-PI/2.,PI/2.),line([60.,36.,0.],[30.,36.,0.]),arc([30.,30.],PI/2.,1.5*PI)];
        prism(&Profile {names:vec![],origin:[0.;3],normal:xy,loops:vec![e]},10.,21.).unwrap()
    };
    // (radii 1.5e-7 to 5e-7 apart, a tolerance to four, are still refused: the groove then stands
    // that far through, or short of, the pocket's sides and its ends' floor edges, a sliver of the
    // side between lines `2 √(2 r δ)` apart no deeper than the tolerance, which `crossed_cylinders`
    // does not read; see `contract/intersection.md`)
    for (rho,dy) in [(6.,0.),(6.+1e-6,0.),(6.-1e-6,0.),(6.+5e-6,0.),(6.-5e-6,0.),(6.+1e-4,0.),(6.-1e-4,0.),(6.,0.1),(6.,-0.1),
        (6.1,0.),(5.9,0.)] {
        let groove = {
            let circle = ProfileEdge::Arc {frame:Frame::new([0.,30.+dy,10.],[1.,0.,0.],[0.,1.,0.]),r:rho,span:None};
            prism(&Profile {names:vec![],origin:[0.;3],normal:[1.,0.,0.],loops:vec![vec![circle]]},-1.,101.).unwrap()
        };
        let (lo,hi) = (24f64.max(30.+dy-rho),36f64.min(30.+dy+rho));
        let shared = composite(&gauss_legendre(8),-PI/2.,PI/2.,400,&|phi| {
            // y over the stretch where both are, by y = m + h sin φ
            let (m,h) = (0.5*(lo+hi),0.5*(hi-lo));
            let y = m+h*phi.sin();
            let length = 30.+2.*(36.-(y-30.)*(y-30.)).max(0.).sqrt();
            let height = (rho*rho-(y-30.-dy)*(y-30.-dy)).max(0.).sqrt();
            length*height*h*phi.cos()
        });
        let want = 120000.-(360.+36.*PI)*10.-100.*PI*rho*rho+shared;
        let what = format!("a groove of {rho} {dy} beside the ends' axes");
        let orders: [(&str,Box<dyn Fn() -> Result<Brep,cad_kernel::KernelError>>);3] = [
            ("the pocket first",Box::new(|| combined(&combined(&block,&pocket,Op::Cut,0.)?,&groove,Op::Cut,0.))),
            ("the groove first",Box::new(|| combined(&combined(&block,&groove,Op::Cut,0.)?,&pocket,Op::Cut,0.))),
            ("both at once",Box::new(|| combined(&block,&combined(&pocket,&groove,Op::Union,0.)?,Op::Cut,0.))),
        ];
        for (order,build) in orders {
            let out = build().unwrap_or_else(|m| panic!("{what}, {order}: {m}"));
            let v = volume(&out);
            assert!((v-want).abs() <= 1e-10*want,"{what}, {order}: {v} against {want}");
        }
    }
}
