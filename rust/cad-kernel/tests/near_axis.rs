//! **Two cylinders, two cones and two toruses a hair off one axis** (#1973): leaning, moved, of radii or
//! angles a hair apart. They meet in curves that run along one another's walls, and share a film each
//! side; each is met at every offset down to where the two are one surface, in the time its neighbours
//! take. Every solid here is held to a volume integrated of the two surfaces alone.
use cad_kernel::boolean::{combined,combined_written,common,Op,SHARED};
use cad_kernel::build::{block,cone,torus};
use cad_kernel::geom::{tolerance,Frame,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::tolerant::ON_CURVE;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,dot,scale,sub,unit};
use std::f64::consts::{PI,TAU};

/// A wall's radius, a torus's own, and half the height a rod is read over.
const R: f64 = 8.;
const BIG: f64 = 20.;
const H: f64 = 10.;
const Z: V = [0.,0.,1.];

/// A rod about `c` along `d`, `half` each way: of radius `r` at `c`, and growing by `slope` a length.
fn rod(c: V,d: V,r: f64,slope: f64,half: f64) -> Brep {
    cone(sub(c,scale(d,half)),d,r-slope*half,r+slope*half,2.*half).unwrap()
}

/// A wall: its surface, and the body it bounds (a rod twice as long as the part).
type Wall = (Surface,Brep);
fn cylinder(c: V,d: V,r: f64) -> Wall { (Surface::Cylinder(Frame::about(c,d),r),rod(c,d,r,0.,2.*H)) }
fn coned(c: V,d: V,slope: f64) -> Wall { (Surface::Cone(Frame::about(c,d),R,slope.atan()),rod(c,d,R,slope,2.*H)) }
fn ring(c: V,d: V,big: f64,r: f64) -> Wall { (Surface::Torus(Frame::about(c,d),big,r),torus(c,d,big,r).unwrap()) }

/// How far along the way `w` from `o` the wall `s` is, near `R`.
fn radius(s: &Surface,o: V,w: V) -> f64 {
    (0..8).fold(R,|r,_| { let p = add(o,scale(w,r)); r-s.implicit(p)/dot(s.gradient(p),w) })
}

/// The volume of what `b` leaves of `a` and `a` of `b`, over the part's height (a torus's lower half, or
/// all of it), and the wall's area there.
fn films(a: &Surface,b: &Surface,half: bool) -> ([f64;2],f64) {
    let tor = matches!(a,Surface::Torus(..));
    let (n,m) = (240,160);
    let (lo,hi) = if !tor { (-H,H) } else if half { (PI,TAU) } else { (0.,TAU) };
    let (mut out,mut area) = ([0.;2],0.);
    for i in 0..n { let (su,cu) = (TAU*(i as f64+0.5)/n as f64).sin_cos(); for j in 0..m {
        let v = lo+(hi-lo)*(j as f64+0.5)/m as f64;
        let (o,w) = if tor { ([BIG*cu,BIG*su,0.],[v.cos()*cu,v.cos()*su,v.sin()]) } else { ([0.,0.,v],[cu,su,0.]) };
        let (p,q) = (radius(a,o,w),radius(b,o,w));
        let at = 0.5*(p+q);
        // (the volume of a hair of radius, its middle's ring by it)
        let da = at*if tor { BIG+at*v.cos() } else { 1. }*TAU/n as f64*(hi-lo)/m as f64;
        out[usize::from(q > p)] += (q-p).abs()*da;
        area += da;
    } }
    (out,area)
}

/// `a` and `b` a hair apart, `b` in a seat of `a`'s shape and with `a` itself, by every operation: each
/// built, closed, and of the volume the two surfaces give.
/// Under the reach two are one surface within, a film is no more than that deep.
/// Each refused is said in `refused`, and each built wrong in `wrong`.
fn held(what: &str,a: &Wall,b: &Wall,refused: &mut Vec<String>,wrong: &mut Vec<String>) {
    let tor = matches!(a.0,Surface::Torus(..));
    let w = if tor { 35. } else { 15. };
    let seat = combined(&block([-w,-w,-H],[w,w,if tor { 0. } else { H }]).unwrap(),&a.1,Op::Cut,0.).unwrap();
    let short = match a.0 {
        Surface::Cylinder(..) => rod([0.;3],Z,R,0.,H),
        Surface::Cone(_,_,angle) => rod([0.;3],Z,R,angle.tan(),H),
        _ => a.1.clone(),
    };
    for (scene,solid) in [("in its seat",&seat),("with its like",&short)] {
        let (film,area) = films(&a.0,&b.0,tor && scene == "in its seat");
        let (va,vb) = (volume(solid),volume(&b.1));
        let shared = if scene == "in its seat" { film[1] } else { va-film[0] };
        let t = tolerance(solid.size().max(b.1.size()));
        let written = |x: &Brep,y: &Brep,op| combined_written(x,None,y,op,0.).map(|r| r.0);
        for (op,got,want) in [("common",common(solid,&b.1),shared),("cut",written(solid,&b.1,Op::Cut),va-shared),
            ("cut from",written(&b.1,solid,Op::Cut),vb-shared),("union",written(solid,&b.1,Op::Union),va+vb-shared)] {
            let got = match got { Ok(g) => g,Err(e) => { refused.push(format!("{what}, {op} {scene}: {e}")); continue } };
            if let Err(e) = got.check(1e-6) { wrong.push(format!("{what}, {op} {scene}: {e}")); }
            let off = if got.faces().is_empty() { -want } else { volume(&got)-want };
            // (met, to a part of the tolerance over the wall and what the sum is good to; one surface,
            // the whole film left out, and no more of it than two of one surface hold)
            let met = 0.25*t*area+2e-3*(film[0]+film[1]);
            if off.abs() > met && !(off.abs() <= 1.02*(film[0]+film[1]) && off.abs() <= ON_CURVE*t*area) {
                wrong.push(format!("{what}, {op} {scene}: {off:.2e} off, {:.1} tolerances deep",off/t/area));
            }
        }
    }
}

/// The offsets read, in tolerances of a part 50 across: from the tolerance, through the reach two surfaces
/// are one within and twice it, to a hundredth of a millimetre.
const OFF: [f64;13] = [1.,2.5,5.,7.5,8.2,9.1,10.,11.5,SHARED,60.,2e3,3e4,2e5];

/// `b`, given how far off in millimetres, against `a` at every offset of `OFF`: met, or one surface.
fn swept(a: &Wall,b: &dyn Fn(f64) -> Wall) {
    let (mut refused,mut wrong) = (vec![],vec![]);
    for k in OFF { held(&format!("{k} tolerances"),a,&b(k*tolerance(50.)),&mut refused,&mut wrong) }
    assert!(wrong.is_empty() && refused.is_empty(),"{refused:#?} {wrong:#?}");
}

/// The axis leaning by `d` over the half height `l`, the more one way than the other.
fn leaning(d: f64,l: f64) -> V { unit([d/l,-0.3*d/l,1.]) }

/// **Cylinders leaning by a hair, and moved, and of two radii, are met at every offset.**
#[test]
fn leaning_cylinders_are_met_at_every_offset() {
    let a = cylinder([0.;3],Z,R);
    swept(&a,&|d| cylinder([0.,d,0.],unit([d/H,0.,1.]),R));
    swept(&a,&|d| cylinder([0.;3],unit([d/H,0.,1.]),R+0.5*d));
    swept(&a,&|d| cylinder([0.,0.3*d,0.],unit([d/H,0.5*d/H,1.]),R-0.5*d));
}

/// **Cones moved, leaning and of two angles are met at every offset.** All at once their apexes stand so much
/// farther apart than their walls that the two were neither one surface nor two (`near_axis::within`).
#[test]
fn cones_a_hair_apart_are_met_at_every_offset() {
    let s = 0.3;
    let a = coned([0.;3],Z,s);
    swept(&a,&|d| coned([d,0.,0.],Z,s));
    swept(&a,&|d| coned([0.;3],unit([d/H,0.,1.]),s));
    swept(&a,&|d| coned([0.;3],Z,s+d/H));
    swept(&a,&|d| coned([0.3*d,0.5*d,0.1*d],leaning(d,H),s+0.2*d/H));
}

/// **A torus moved across its axis is met at every offset.**
#[test]
fn a_torus_moved_by_a_hair_is_met_at_every_offset() {
    swept(&ring([0.;3],Z,BIG,R),&|d| ring([d,0.,0.],Z,BIG,R));
}

/// **And one moved, leaning and of other radii at once**, whose equator crosses its seat's rim where the
/// meeting lies along it: united with the seat it was closed and wrong, left whole there.
#[test]
fn toruses_a_hair_apart_are_met_at_every_offset() {
    swept(&ring([0.;3],Z,BIG,R),&|d| ring([0.3*d,0.5*d,-0.4*d],leaning(d,BIG),BIG+0.1*d,R+0.2*d));
}

/// **A torus leaning about its own centre is met too**, its equator carried along itself and its seam's end
/// 1e-11 off the other: but for a stretch beside the reach two are one surface within, where it leans by
/// 2.5e-8 and the rounding of its frame moves the meeting by farther than a vertex's reach. What is not met
/// there is refused, and nothing is built wrong.
#[test]
fn a_torus_leaning_about_its_own_centre_is_met() {
    let (mut refused,mut wrong) = (vec![],vec![]);
    for k in OFF {
        let (b,before) = (ring([0.;3],unit([k*tolerance(50.)/BIG,0.,1.]),BIG,R),refused.len());
        held(&format!("{k} tolerances"),&ring([0.;3],Z,BIG,R),&b,&mut refused,&mut wrong);
        if (9.5..11.).contains(&k) { refused.truncate(before) }
    }
    assert!(wrong.is_empty() && refused.is_empty(),"{refused:#?} {wrong:#?}");
}
