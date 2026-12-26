//! **A saddle cut level through its saddle point** (brep-bench's
//! singular/saddle-drum-cut-level-through-its-saddle: refused with "a shell of the arrangement is
//! kept on one side of a bspline and dropped on another"). The plane `z = 10` is tangent to the
//! bilinear patch `z = 10 + xy/8` at its saddle point and meets it in two lines crossing there: a
//! touch with four branches (`ssi::touch`), two marched in to it and two traced out from it. A
//! trace's fit gave up an end to a seed a quarter of a step inside it, meant for a march that
//! landed a hair past a patch's edge; a grid seed 0.013 from the saddle took the saddle's place, two
//! branches ended there short of it, and the face's cut through the touch did not close. An end now
//! gives way only to a seed at its own place (`ssi::fitted`). What is kept of the drum of radius
//! `R` under the saddle, at and below the plane, is `10 π R² − R⁴/32`: the plane's disc less, over
//! the two quarters where `xy < 0`, the saddle's fall `∫ xy/8` (each quarter's `∫ xy dA` is
//! `R⁴/8`).
//!
//! An end a quarter of a step or sixteen tolerances from a grid seed still gave way to it, so a block
//! under `z = 0` met the saddle `z = x y + c x²` at a tolerance of `1e-4` in a branch stopped `1.3e-3`
//! short of the touch (#1279). A seed a search laid inside a face is no vertex: no end gives way to it.
use cad_kernel::boolean::{boolean,combined,Op};
use cad_kernel::build::{block,disc,face,kept,lofted,prism,sheet,torus,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,Surface,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;
use std::sync::Arc;

const HALF: f64 = 10.;

/// The saddle's height over (x, y).
fn saddle(x: f64,y: f64) -> f64 { 10.+x*y/8. }

/// A face of the block under the patch, bilinear between two rows of poles.
fn net(a: [[f64;3];2],b: [[f64;3];2]) -> Net {
    let linear = vec![0.,0.,1.,1.];
    Net::of(1,1,linear.clone(),linear,vec![a.to_vec(),b.to_vec()],None)
}

/// The block under the whole saddle patch over `−10 ≤ x, y ≤ 10`, from `z = −5`, kept at and below
/// the plane `z = level`.
fn under(level: f64) -> Brep {
    let floor = |y: f64| [[-HALF,y,-5.],[HALF,y,-5.]];
    let top = |y: f64| [[-HALF,y,saddle(-HALF,y)],[HALF,y,saddle(HALF,y)]];
    let nets = vec![net(floor(-HALF),floor(HALF)),net(floor(HALF),top(HALF)),net(top(HALF),top(-HALF)),net(top(-HALF),floor(-HALF))];
    let block = lofted([0.;3],[1.,0.,0.],[-HALF,HALF],vec![nets]).unwrap();
    kept(&block,[0.,0.,level],[0.,0.,-1.],0.).unwrap()
}

/// The drum of radius `r` from the floor `z = 0` up past the saddle, in common with what is kept
/// under the saddle at and below its saddle point's level, either way round: `10 π r² − r⁴/32`.
#[test]
fn a_saddle_drum_cut_level_through_its_saddle() {
    let block = under(10.);
    for r in [8.,6.,9.5,3.] {
        let drum = prism(&disc([0.;3],[0.,0.,1.],r),0.,30.).unwrap();
        let want = 10.*PI*r*r-r.powi(4)/32.;
        for (x,y) in [(&block,&drum),(&drum,&block)] {
            let out = combined(x,y,Op::Common,0.).unwrap_or_else(|m| panic!("radius {r}: {m}"));
            out.check(1e-8).unwrap_or_else(|m| panic!("radius {r}: {m}"));
            let v = volume(&out);
            assert!((v-want).abs() <= 1e-9*want,"radius {r}: {v} against {want} ({:.1e})",(v-want)/want);
        }
    }
}

/// The solid over `[-1, 1]²`, slid by `d` in plan, from `z = −3` up to the saddle `z = x y + c x²`,
/// its top one biquadratic B-spline sheet.
fn under_saddle(c: f64,d: [f64;2]) -> Brep {
    let knots = vec![0.,0.,0.,1.,1.,1.];
    // (the poles of `x²` over [-1, 1] are 1, −1, 1; those of `x y` are the products of the poles')
    let poles: Vec<Vec<V>> = [(-1.,1.),(0.,-1.),(1.,1.)]
        .map(|(x,xx)| [-1.,0.,1.].map(|y| [x+d[0],y+d[1],x*y+c*xx]).to_vec()).to_vec();
    let top = Net::of(2,2,knots.clone(),knots.clone(),poles.clone(),None);
    let floor = |p: V| [p[0],p[1],-3.];
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let wall = |row: Vec<V>,normal: V| {
        let (p,q) = (row[0],row[2]);
        let top = ProfileEdge::Spline(Arc::new(BSpline::new(2,knots.clone(),row).unwrap()));
        face(&Profile {names:vec![],origin:floor(p),normal,loops:vec![vec![line(floor(p),floor(q)),line(floor(q),q),top,line(p,floor(p))]]}).unwrap()
    };
    let along = |j: usize| poles.iter().map(|r| r[j]).collect::<Vec<V>>();
    let c = [poles[0][0],poles[0][2],poles[2][2],poles[2][0]].map(floor);
    let faces = [sheet(top).unwrap(),wall(along(0),[0.,-1.,0.]),wall(along(2),[0.,1.,0.]),
        wall(poles[0].clone(),[-1.,0.,0.]),wall(poles[2].clone(),[1.,0.,0.]),
        face(&Profile {names:vec![],origin:c[0],normal:[0.,0.,-1.],loops:vec![(0..4).map(|i| line(c[i],c[(i+1)%4])).collect()]}).unwrap()];
    sewn(&faces,tolerance(4.)).unwrap()
}

/// **A block whose top touches a saddle at its pass combines with the solid under it** (#1279): the
/// plane `z = 0` meets `z = x (y + c x)` in the two lines `x = 0` and `y = −c x`, crossing where the
/// two surfaces are tangent. In common they hold `8 + ∫ min(x (y + c x), 0) =
/// 8 − ∫₀¹ x (1 − c x)² dx = 8 − (1/2 − 2c/3 + c²/4)`, for `c ≤ 1`: at every tolerance, wherever it stands.
#[test]
fn a_block_touching_a_saddle_at_its_pass_combines_with_it() {
    let level = block([-1.5,-1.5,-2.],[1.6,1.7,0.]).unwrap();
    for c in [0.,0.1,0.3,1.] {
        let common = 8.-(0.5-2.*c/3.+c*c/4.);
        for d in [[0.,0.],[0.1,0.],[0.,0.3],[0.37,0.21]] {
            let saddle = under_saddle(c,d);
            // (`∫ 3 + x y + c x² = 12 + 4c/3` under the saddle)
            let (a,b) = (volume(&level),volume(&saddle));
            assert!((b-12.-4.*c/3.).abs() < 1e-9,"the solid under the saddle: {b}");
            for tol in [1e-6,1e-5,5e-5,1e-4,2e-4,1e-3] {
                for (op,want) in [(Op::Common,common),(Op::Union,a+b-common)] {
                    let of = format!("{op:?}, c {c}, slid {d:?}, at {tol:e}");
                    let r = combined(&level,&saddle,op,tol).unwrap_or_else(|e| panic!("{of}: {e}"));
                    r.check(tol).unwrap_or_else(|e| panic!("{of}: {e}"));
                    let v = volume(&r);
                    assert!((v-want).abs() < 1e-7,"{of}: {v}, not {want}");
                }
            }
        }
    }
}

/// The part of the cube `|x|, |y|, |z| ≤ 5` in the torus of radii 7 and `r` about its top's centre:
/// `∫ ρ h α dρ` over the torus's half height `h = √(r² − (ρ − 7)²)` and the angle `α` of the circle of
/// radius `ρ` inside the square, whole to 5 and `2π − 8 acos(5/ρ)` past it. Over `ρ = 7 − r cos u`,
/// `u = s²` from where the torus begins or the square's side does, whose roots that takes away.
fn cube_in_torus(r: f64) -> f64 {
    use crate::common::rounds::{composite,gauss_legendre};
    let rule = gauss_legendre(8);
    let of = |u: f64| {
        let rho = 7.-r*u.cos();
        rho*(r*u.sin()).powi(2)*(2.*PI-if rho > 5. { 8.*(5./rho).acos() } else { 0. })
    };
    let u0 = (2./r).min(1.).acos();
    let corner = ((7.-50f64.sqrt())/r).acos();
    composite(&rule,0.,u0,20,&of)+composite(&rule,0.,(corner-u0).sqrt(),4000,&|s| 2.*s*of(u0+s*s))
}

/// **A saddle twenty and a hundred tolerances off tangent** (#711). The torus's inner equator stands
/// `d` past the middle of the cube's sides or short of them, and each side cuts it in two branches
/// that turn away from each other within `√(10 |d|)` of there, 1e-4 to 1e-3: above and below where
/// the torus is past the side, left and right where it is short. A march in both surfaces'
/// parameters stepped over that, from one branch onto the other, and the union was refused
/// ("a plane's pieces do not close").
#[test]
fn a_torus_a_hair_off_a_cubes_sides_is_cut_past_its_saddles() {
    let cube = block([-5.;3],[5.;3]).unwrap();
    let tol = 1e-9;
    for k in [20.,-20.,100.,-100.] {
        let r = 2.+k*tol;
        let ring = torus([0.,0.,5.],[0.,0.,1.],7.,r).unwrap();
        let shared = cube_in_torus(r);
        let whole = 2.*PI*PI*7.*r*r;
        for (op,want) in [(Op::Union,1000.+whole-shared),(Op::Cut,1000.-shared),(Op::Common,shared)] {
            let out = boolean(&cube,&ring,op,tol).unwrap_or_else(|e| panic!("{k} {op:?}: {e}"));
            out.check(tol).unwrap_or_else(|e| panic!("{k} {op:?}: {e}"));
            let v = volume(&out);
            assert!((v-want).abs() <= 1e-7,"{k} tolerances, {op:?}: {v} against {want}");
        }
    }
}

/// **And the two surfaces met by themselves** (`meeting::meet`): no branch crosses the saddle's level
/// where the torus is past the plane, nor its middle where it is short.
#[test]
fn a_plane_a_hair_off_a_torus_saddle_meets_it_in_branches_that_turn_away() {
    use cad_kernel::meeting::meet;
    let tol = 1e-9;
    for k in [20.,-20.,100.,-100.] {
        let ring = Surface::Torus(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),7.,2.+k*tol);
        let plane = Surface::Plane(Frame::new([5.,0.,0.],[1.,0.,0.],[0.,1.,0.]));
        let met = meet(&plane,[[-1.5,1.5],[-1.5,1.5]],&ring,[[-0.5,0.5],[PI-1.2,PI+1.2]],tol).unwrap_or_else(|e| panic!("{k}: {e}"));
        assert_eq!(met.branches.len(),2,"{k}");
        for br in &met.branches {
            let Some([t0,t1]) = cad_kernel::geom::curve_domain(&br.curve) else { panic!("{k}: a branch of no ends") };
            // (z is the plane's level at the saddle, y its middle)
            let across: Vec<f64> = (0..=2000).map(|i| br.curve.point(t0+(t1-t0)*i as f64/2000.)[if k > 0. { 2 } else { 1 }]).collect();
            assert!(across.iter().all(|x| x.signum() == across[0].signum()),"{k}: a branch crosses the saddle");
        }
    }
}
