//! **A traced meeting through a touch, beyond the right-angled groin vault** (#716): two blocks
//! under vaults whose crowns stand at one height touch at a crown, where the traced meeting's
//! branches cross. `ssi::trace_beside` ends a march stepping across such a touch by how `∇a × ∇b`
//! turns, which nothing of the vault decides: held here for unequal vaults, crossed aslant, a
//! vault that is a sheet, every place a step may fall about the touch, and two touches on one
//! meeting. Each solid is the common of the two blocks, which keeps the lower vault over every
//! point, to its closed form.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{face,prism,sheet,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Curve,Rigid,Surface,V};
use cad_kernel::nurbs::{fit_curve,BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::distance;
use std::sync::Arc;

/// The height every crown stands at.
const CROWN: f64 = 16.;

/// The circular arch of radius `r` over |y| ≤ `w`, its crown at `CROWN`, in the plane x = `x`:
/// one rational quadratic span, its middle pole where the ends' tangents meet, weighing the cosine
/// of half its angle, raised to a quartic: the same curve, and not read as its circle (#718), so the
/// vault under it is a sheet and its meetings are traced.
fn round_arch(r: f64,w: f64,x: f64) -> BSpline {
    let c = (r*r-w*w).sqrt();
    let foot = CROWN-r+c;
    BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[x,-w,foot],[x,0.,foot+w*w/c],[x,w,foot]],vec![1.,c/r,1.]).unwrap()
        .elevated(2).unwrap()
}

/// The arch's section, from the floor up to its ends.
fn section(arch: &BSpline) -> Profile {
    let [t0,t1] = arch.domain();
    let (p,q) = (arch.point(t0),arch.point(t1));
    let (a,b) = ([p[0],p[1],0.],[q[0],q[1],0.]);
    Profile {origin:a,normal:[1.,0.,0.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a,b},ProfileEdge::Line {a:b,b:q},
        ProfileEdge::Spline(Arc::new(arch.clone())),ProfileEdge::Line {a:p,b:a}]]}
}

/// A block under `arch` (in the plane x = −`l`), swept along x to `l` and turned by `turn` about z.
fn vault(arch: &BSpline,l: f64,turn: f64) -> Brep {
    prism(&section(arch),0.,2.*l).unwrap().moved(&Rigid::turn([0.;3],[0.,0.,1.],turn))
}

/// The surface of the one face of `b` that is curved.
fn curved(b: &Brep) -> Surface {
    let mut faces = b.faces().iter().filter(|f| f.surface.kind() != "plane");
    assert!(b.faces().iter().all(|f| f.surface.kind() != "cylinder"),"the vault is traced as a sheet");
    let s = faces.next().unwrap().surface.clone();
    assert!(faces.next().is_none());
    s
}

/// The common of two vaults checked: its faces, edges and vertices, a vertex at each touch, and its
/// volume to `bar` of it.
fn common(a: &Brep,b: &Brep,counts: [usize;3],touches: &[V],want: f64,bar: f64) -> Brep {
    let r = combined(a,b,Op::Common,0.).unwrap();
    r.check(1e-8).unwrap();
    assert_eq!([r.faces().len(),r.edges().len(),r.vertices().len()],counts);
    for &t in touches {
        let off = r.vertices().iter().map(|v| distance(v.p,t)).fold(f64::INFINITY,f64::min);
        assert!(off <= 1e-7,"the nearest vertex to the touch {t:?} is {off:e} from it");
    }
    assert!((volume(&r)-want).abs() <= bar*want,"volume {} against {want}",volume(&r));
    r
}

/// The common's volume over the square |x|, |y| ≤ `w`, of vaults of radii `r` < `s`: `CROWN` less
/// the deeper of the two sags over it. A sag no deeper than `h` is had over |x| ≤ `√(h(2r − h))`
/// and |y| ≤ `√(h(2s − h))`, each no wider than `w`, so what the sag takes is `4 ∫ (w² − that) dh`
/// down to the deeper springing, the wider vault's reached first.
fn unequal(r: f64,s: f64,w: f64) -> f64 {
    let (hs,hr) = (s-(s*s-w*w).sqrt(),r-(r*r-w*w).sqrt());
    // ∫ h √((2r − h)(2s − h)) dh, about the middle m of the two: h = m + u, (u² − d²) the product
    let (m,d) = (r+s,s-r);
    let both = |h: f64| {
        let u = h-m;
        let q = (u*u-d*d).max(0.).sqrt();
        q*q*q/3.+0.5*m*(u*q-d*d*(u+q).abs().ln())
    };
    // ∫ √(h(2r − h)) dh, a circle's segment
    let one = |h: f64| { let u = h-r; 0.5*(u*(r*r-u*u).max(0.).sqrt()+r*r*(u/r).asin()) };
    let kept = both(hs)-both(0.)+w*(one(hr)-one(hs));
    4.*(w*w*CROWN-(w*w*hr-kept))
}

/// **Unequal radii, one crown height**: `Q` is diag(1/r, −1/s), and the branches leave the crown at
/// other than right angles, and out through the wider vault's springing line, not at a corner. The
/// crown a vertex, four pieces of vault.
#[test]
fn vaults_of_unequal_radii_meet_at_their_crown() {
    for (r,s) in [(15.,20.),(13.,40.)] {
        let w = 12.;
        let (a,b) = (vault(&round_arch(r,w,-w),w,0.),vault(&round_arch(s,w,-w),w,std::f64::consts::FRAC_PI_2));
        common(&a,&b,[9,20,13],&[[0.,0.,CROWN]],unequal(r,s,w),1e-9);
    }
}

/// **An oblique crossing**: the second block turned 60° and 35° rather than 90°, over a rhombus.
/// Over the two distances across the vaults the plan is the square, its area over `sin φ`: so the
/// volume is.
#[test]
fn vaults_crossed_aslant_meet_at_their_crown() {
    let w = 12.;
    for degrees in [60_f64,35.] {
        let phi = degrees.to_radians();
        let l = 1.25*w*(1.+phi.cos())/phi.sin();
        let vault = |r: f64,turn: f64| vault(&round_arch(r,w,-l),l,turn);
        common(&vault(15.,0.),&vault(15.,phi),[9,16,9],&[[0.,0.,CROWN]],7632./phi.sin(),1e-9);
        common(&vault(15.,0.),&vault(20.,phi),[9,20,13],&[[0.,0.,CROWN]],unequal(15.,20.,w)/phi.sin(),1e-9);
    }
}

/// **A fitted sheet**: one vault's top a `Surface::BSpline` sheet, a cubic fitted to the arch and
/// carried along it, so the touch is found by a sheet's numerical foot.
#[test]
fn a_fitted_sheet_and_a_vault_meet_at_their_crown() {
    let (w,r) = (12.,15.);
    let exact = round_arch(r,w,-w);
    let (arch,_) = fit_curve(&|t| exact.point(t),3,16,1e-10).unwrap();
    let far: Vec<V> = arch.poles.iter().map(|p| [w,p[1],p[2]]).collect();
    let top = Net::of(1,3,vec![0.,0.,1.,1.],arch.knots.clone(),vec![arch.poles.clone(),far],None);
    let [t0,t1] = arch.domain();
    let (p,q) = (arch.point(t0),arch.point(t1));
    let flat = |pts: [V;4],normal: V| face(&Profile {names:vec![],origin:pts[0],normal,
        loops:vec![(0..4).map(|i| ProfileEdge::Line {a:pts[i],b:pts[(i+1)%4]}).collect()]}).unwrap();
    let end = |x: f64| {
        let at = BSpline::new(3,arch.knots.clone(),arch.poles.iter().map(|p| [x,p[1],p[2]]).collect()).unwrap();
        face(&section(&at)).unwrap()
    };
    let a = sewn(&[sheet(top).unwrap(),end(-w),end(w),
        flat([[-w,p[1],0.],[w,p[1],0.],[w,p[1],p[2]],[-w,p[1],p[2]]],[0.,-1.,0.]),
        flat([[-w,q[1],0.],[-w,q[1],q[2]],[w,q[1],q[2]],[w,q[1],0.]],[0.,1.,0.]),
        flat([[-w,p[1],0.],[-w,q[1],0.],[w,q[1],0.],[w,p[1],0.]],[0.,0.,-1.])],tolerance(30.)).unwrap();
    assert_eq!(curved(&a).kind(),"bspline");
    for (s,counts,want) in [(r,[9,16,9],7632.),(20.,[9,20,13],unequal(r,20.,w))] {
        let b = vault(&round_arch(s,w,-w),w,std::f64::consts::FRAC_PI_2);
        common(&a,&b,counts,&[[0.,0.,CROWN]],want,1e-9);
    }
}

/// A traced curve's parameter span: a fit's domain, or a trace's steps.
fn span(c: &Curve) -> [f64;2] {
    match c { Curve::BSpline(s) => s.domain(),Curve::Traced(t) => [0.,(t.pts.len()-1) as f64],c => panic!("a {}",c.kind()) }
}

/// Every curve of a trace, each ending at `at` once: how many, and its other ends.
fn ends_at(curves: &[Curve],at: V) -> Vec<V> {
    curves.iter().map(|c| {
        let [t0,t1] = span(c);
        let ends = [c.point(t0),c.point(t1)];
        let near: Vec<bool> = ends.iter().map(|&p| distance(p,at) <= 1e-8).collect();
        assert_eq!(near.iter().filter(|&&n| n).count(),1,"{ends:?} against the touch {at:?}");
        if near[0] { ends[1] } else { ends[0] }
    }).collect()
}

/// **Wherever a step falls about the touch**: a march from one seed alone, on each of the four
/// half-branches and at places along it through more than the march's whole step, so that some
/// marches step clean across the crown and some land beside it. Each ends there, and the other three
/// are traced from it: four curves, one out each way.
#[test]
fn a_march_ends_at_the_touch_wherever_its_steps_fall() {
    let w = 12.;
    let (a,b) = (curved(&vault(&round_arch(15.,w,-w),w,0.)),curved(&vault(&round_arch(15.,w,-w),w,std::f64::consts::FRAC_PI_2)));
    for (sx,sy) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
        for k in 0..12 {
            let x = 6.+0.17*k as f64;
            let seed = [sx*x,sy*x,CROWN-15.+(225.-x*x).sqrt()];
            let curves = cad_kernel::ssi::trace(&a,&b,&[seed],[-w;3],[w,w,17.],1e-9).unwrap();
            assert_eq!(curves.len(),4,"seeded at {seed:?}");
            let ends = ends_at(&curves,[0.,0.,CROWN]);
            for (sx,sy) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
                assert!(ends.iter().any(|p| sx*p[0] > 6. && sy*p[1] > 6.),"none out ({sx}, {sy}): {ends:?}");
            }
        }
    }
}

/// **Two touches on one meeting**: a vault with two ribs, `z = CROWN − k (y² − a²)²`, under one
/// `z = CROWN − m x²`, touch at each rib's crown, `(0, ±a)`, and meet in the two parabolas
/// `x = ±√(k/m) (y² − a²)` crossing at both. Each touch a vertex; the lower over the rectangle
/// |x| ≤ `w`, |y| ≤ `l`: `CROWN` less `m max(x², q²)`, `q = √(k/m) |y² − a²|`.
#[test]
fn two_touches_on_one_meeting_are_each_found() {
    let (a,k,m) = (6_f64,0.004_f64,0.05_f64);
    let (w,l) = (12.,8.5);
    // the polynomial arch over |y| ≤ `y1` as one Bézier span: its monomials in t over [0, 1]
    // turned to Bernstein's, `b_i = Σ_j C(i, j) / C(n, j) c_j`
    let arch = |c: [f64;5],n: usize,y1: f64,x: f64| {
        // z = Σ c_j y^j at y = −y1 + 2 y1 t
        let choose = |n: usize,k: usize| (0..k).fold(1.,|r,i| r*(n-i) as f64/(i+1) as f64);
        let mut t = [0.;5];
        for j in 0..=n { for i in 0..=j { t[i] += c[j]*choose(j,i)*(-y1).powi((j-i) as i32)*(2.*y1).powi(i as i32) } }
        let poles = (0..=n).map(|i| [x,-y1+2.*y1*i as f64/n as f64,(0..=i).map(|j| choose(i,j)/choose(n,j)*t[j]).sum()]).collect();
        BSpline::new(n,[vec![0.;n+1],vec![1.;n+1]].concat(),poles).unwrap()
    };
    let ribbed = vault(&arch([CROWN-k*a.powi(4),0.,2.*k*a*a,0.,-k],4,l,-w),w,0.);
    let plain = vault(&arch([CROWN,0.,-m,0.,0.],2,w,-l),l,std::f64::consts::FRAC_PI_2);
    // traced from one corner alone, each touch met on the way is left along its other branches: the
    // two curves between the touches and one out at each corner
    let q = (k/m).sqrt()*(l*l-a*a);
    let curves = cad_kernel::ssi::trace(&curved(&ribbed),&curved(&plain),&[[q,l,CROWN-m*q*q]],[-w,-l,0.],[w,l,17.],1e-9).unwrap();
    assert_eq!(curves.len(),6);
    let ends: Vec<[V;2]> = curves.iter().map(|c| { let [t0,t1] = span(c); [c.point(t0),c.point(t1)] }).collect();
    for y in [a,-a] { assert_eq!(ends.iter().flatten().filter(|p| distance(**p,[0.,y,CROWN]) <= 1e-8).count(),4,"{ends:?}") }
    // ∫ over |x| ≤ w of max(x², q²) = 2 (w³ + 2 q³)/3, and ∫₀ˡ |y² − a²|³ dy
    let cube = |y: f64| y.powi(7)/7.-0.6*a*a*y.powi(5)+a.powi(4)*y.powi(3)-a.powi(6)*y;
    let cubed = cube(l)-2.*cube(a);
    let sag = 4.*m/3.*(w.powi(3)*l+2.*(k/m).powf(1.5)*cubed);
    common(&ribbed,&plain,[10,22,14],&[[0.,a,CROWN],[0.,-a,CROWN]],4.*w*l*CROWN-sag,1e-9);
}

/// **A march that comes to a sheet's fold ends at the vertex an edge crosses the other surface at
/// there** (#1041): the sheet `(v, u², u³)`, folded back on itself along the line `u = 0`, met by a
/// plane its fold crosses at `[0.1, 0, 0]`. The meeting is `(0.1 − 0.3 u², u², u³)`, its half `u > 0`
/// traced from a seed on it and ended at that crossing, a seed too, from wherever the march set out:
/// ended at its last point before the fold, up to a step short of the vertex its edge ends at, it
/// left the vertex to a stub of its own (the hypoid gear's trim refused, its fan's wall open along
/// the blank's cylinder).
#[test]
fn a_march_to_a_sheets_fold_ends_at_the_vertex_on_it() {
    // the cubic net's poles, each the blossom of `(u², u³)` at three knots running
    let knots = [vec![-1.;4],(1..17).map(|i| -1.+i as f64*2./17.).collect(),vec![1.;4]].concat();
    let row = |x: f64| knots[1..knots.len()-1].windows(3).map(|k| [x,(k[0]*k[1]+k[1]*k[2]+k[2]*k[0])/3.,k[0]*k[1]*k[2]]).collect();
    let net = Net::of(1,3,vec![0.,0.,1.,1.],knots.clone(),vec![row(-1.),row(1.)],None);
    let wall = sheet(net).unwrap().faces()[0].surface.clone();
    let n = 1.09f64.sqrt();
    let plane = Surface::Plane(cad_kernel::geom::Frame::about([0.1,0.,0.],[1./n,0.3/n,0.]));
    let at = |u: f64| [0.1-0.3*u*u,u*u,u*u*u];
    let tol = 1e-8;
    for k in 0..12 {
        let seed = at(0.4+0.03*k as f64);
        let curves = cad_kernel::ssi::trace(&wall,&plane,&[seed,at(0.)],[-2.;3],[2.;3],tol).unwrap();
        let ends: Vec<[V;2]> = curves.iter().map(|c| cad_kernel::geom::curve_domain(c).unwrap().map(|t| c.point(t))).collect();
        assert_eq!(curves.len(),1,"from {seed:?}: {ends:?}");
        // (the sheet's own edge, no vertex given there, to a sheet's numerical foot)
        for (p,q,within) in [(at(0.),"the fold's crossing",tol),(at(1.),"the sheet's edge",32.*tol)] {
            let off = ends[0].iter().map(|&e| distance(e,p)).fold(f64::INFINITY,f64::min);
            assert!(off <= within,"from {seed:?}: an end {off:e} off {q}, of {ends:?}");
        }
        let [t0,t1] = cad_kernel::geom::curve_domain(&curves[0]).unwrap();
        for i in 0..=200 {
            let p = curves[0].point(t0+(t1-t0)*i as f64/200.);
            let off = distance(p,at(p[1].max(0.).sqrt()));
            assert!(off <= 100.*tol,"from {seed:?}: {p:?} is {off:e} off the meeting's near half");
        }
    }
}
