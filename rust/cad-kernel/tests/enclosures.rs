//! **Enclosures, the tests behind the boundary** (#814): every kind of curve and surface is held by
//! its own enclosure over random boxes — B-splines at every knot multiplicity, rational ones,
//! degenerate blends — every sample of its point and its derivatives inside; the two tests a
//! certified search can read a box by find the same roots; a certified root that cannot be settled
//! is refused, never returned; and the general reading every pair has is held to each closed form
//! (`curve_surface_searched` against `curve_surface`), and both to the roots' own points.
use cad_kernel::enclose::{Enclosed,Patch};
use cad_kernel::family::{Run,Sheet,Stations,NODES};
use cad_kernel::geom::{Carry,Curve,Frame,Surface,Traced};
use cad_kernel::blend::{Blend,SheetCut};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::query::{curve_surface,curve_surface_by,curve_surface_searched,Meets,Reader,Uncertified};
use cad_kernel::util::interval::Iv;
use cad_kernel::util::rng::Rng;
use std::sync::Arc;

type V = [f64;3];

/// Whether `x` (a float reading, rounded) lies in `iv`, a rounding's slack either side.
fn holds(iv: Iv,x: f64) -> bool {
    let slack = 1e-9*(1.+x.abs());
    iv.lo()-slack <= x && x <= iv.hi()+slack
}

/// Whether the enclosure holds a point and its derivatives.
fn held<const P: usize>(e: &Patch<P>,at: V,d: [V;P]) -> bool {
    (0..3).all(|k| holds(e.at[k],at[k])) && (0..P).all(|j| (0..3).all(|k| holds(e.d[j][k],d[j][k])))
}

/// A random stretch within `[a, b]`: often narrow, sometimes the whole, sometimes a point.
fn stretch(rng: &mut Rng,[a,b]: [f64;2]) -> [f64;2] {
    let x = rng.uniform(a,b);
    match rng.uniform(0.,1.) {
        r if r < 0.1 => [a,b],
        r if r < 0.2 => [x,x],
        _ => { let w = (b-a)*rng.uniform(0.,1.).powi(3); [x,(x+w).min(b)] }
    }
}

fn unit(v: V) -> V { cad_kernel::util::space::normalised(v).unwrap() }

/// The curves of every kind, each with the stretch it is read over.
fn curves() -> Vec<(&'static str,Curve,[f64;2])> {
    use std::f64::consts::TAU;
    let tilted = Frame::new([1.,-2.,0.5],unit([0.3,0.4,0.85]),unit([1.,0.,-0.3/0.85*0.]));
    let tilted = Frame::new(tilted.o,tilted.z,unit(cad_kernel::util::space::cross(tilted.z,[0.,1.,0.])));
    let cubic = |knots: Vec<f64>| {
        let n = knots.len()-4;
        let poles: Vec<V> = (0..n).map(|i| { let s = i as f64; [s,(1.3*s).sin()*2.,0.4*s*s-s] }).collect();
        Curve::BSpline(Arc::new(BSpline::new(3,knots,poles).unwrap()))
    };
    // a quarter circle as a rational quadratic, and a rational cubic with uneven weights
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[1.,0.,0.],[1.,1.,0.],[0.,1.,0.]],vec![1.,w,1.]).unwrap();
    let wavy = BSpline::rational(3,vec![0.,0.,0.,0.,0.5,0.5,1.,1.,1.,1.],
        vec![[0.,0.,0.],[1.,2.,0.],[2.,-1.,1.],[3.,1.,0.],[4.,0.,2.],[5.,1.,1.]],vec![1.,0.3,2.,1.,4.,0.7]).unwrap();
    let screw = Carry::Screw {center:[0.,0.,0.],axis:[0.,0.,1.],angle:2.5,advance:3.};
    let line = Curve::Line {p:[2.,0.,0.],d:unit([0.2,1.,0.3])};
    let screwed = Arc::new(Blend::of(line.clone(),[0.,1.5],line.clone(),[0.,1.5],screw,false));
    let cut = SheetCut::new(screwed.clone(),unit([0.1,0.2,1.]),1.4,Vec::new()).expect("a screwed line's sheet");
    let map = cad_kernel::affine::Affine::new([[2.,0.3,0.],[0.,0.7,0.1],[0.2,0.,1.4]],[0.5,1.,-1.]).unwrap();
    let mapped = cad_kernel::affine::MappedCurve::new(map,Curve::Circle(tilted,1.5),[1.,0.]);
    let contact = cad_kernel::turned::Contact {o:[4.,-1.5,0.3],a:unit([0.42,-0.1,0.9]),r:1.3,sa:-(0.2f64.sin()),ca:0.2f64.cos(),side:1.};
    let turned = cad_kernel::turned::Turned::meridian(Frame::WORLD,contact,[-1.,1.]);
    let slid = cad_kernel::slid::halves(Frame::WORLD,3.,1.,unit([1.,0.,0.3]),1.,true)[0];
    let ring: Vec<V> = (0..=48).map(|k| { let a = TAU*k as f64/48.; [2.*a.cos(),2.*a.sin(),0.] }).collect();
    let traced = Traced::new(Surface::Plane(Frame::WORLD),Surface::Cylinder(Frame::WORLD,2.),ring,true);
    let wall = Arc::new(family());
    vec![
        ("a line",Curve::Line {p:[1.,2.,3.],d:unit([0.3,-0.5,0.8])},[-5.,7.]),
        ("a circle",Curve::Circle(tilted,2.5),[0.,TAU]),
        ("a circle past a turn",Curve::Circle(tilted,2.5),[-9.,14.]),
        ("an ellipse",Curve::Ellipse(tilted,3.,1.2),[0.,TAU]),
        ("a cubic, simple knots",cubic(vec![0.,0.,0.,0.,1.,2.,3.,4.,4.,4.,4.]),[0.,4.]),
        ("a cubic, a double knot",cubic(vec![0.,0.,0.,0.,1.,2.,2.,4.,4.,4.,4.]),[0.,4.]),
        ("a cubic, a kink",cubic(vec![0.,0.,0.,0.,1.,2.,2.,2.,4.,4.,4.,4.]),[0.,4.]),
        ("a cubic, a break",cubic(vec![0.,0.,0.,0.,1.,2.,2.,2.,2.,4.,4.,4.,4.]),[0.,4.]),
        ("a rational arc",Curve::BSpline(Arc::new(arc)),[0.,1.]),
        ("a rational cubic",Curve::BSpline(Arc::new(wavy)),[0.,1.]),
        ("a screwed line's rail",cad_kernel::blend::Iso::curve(screwed.clone(),0.6),[0.,1.]),
        ("a plane's cut of a screwed sheet",cut.curve(),[0.05,0.95]),
        ("a family's rail",cad_kernel::family::Rail::curve(wall.clone(),0.3),wall.span()),
        ("a family's rim",cad_kernel::family::Rim::curve(wall.clone(),0.4),[0.,1.]),
        ("an affine image",Curve::Affine(Arc::new(mapped)),[0.,TAU]),
        ("a turned contact",turned.curve(),[-1.,1.]),
        ("a slid contour",slid.curve(),[-1.,1.]),
        ("a trace",Curve::Traced(Arc::new(traced)),[0.,48.]),
    ]
}

/// A face family's wall: a line's ends running over one piece of `[0, 1]`.
fn family() -> Sheet {
    let at: [f64;6] = NODES.map(|t| 0.5+0.5*t);
    let stations = Arc::new(Stations::new(vec![[0.,1.]],vec![at]).unwrap());
    let nodes: Vec<Vec<f64>> = at.iter().map(|&s| vec![s,0.,s*s,1.+0.3*s,1.,(2.*s).sin()]).collect();
    Sheet::new(Run::Line,stations,nodes,false).unwrap()
}

/// **Every kind of curve is held by its enclosure** (#814 P2): over random stretches — narrow,
/// whole, a point — its point and derivative at samples across each lie in the enclosure. A
/// trace's is proved too (#1034), by the meeting's tangent turning within a cone over the ball its
/// arc stays in.
#[test]
fn every_kind_of_curve_is_held_by_its_enclosure() {
    let mut rng = Rng::new(814);
    for (what,c,span) in curves() {
        for _ in 0..60 {
            let [a,b] = stretch(&mut rng,span);
            let e = c.enclose([[a,b]]);
            assert!(e.bounded(),"{what} over [{a}, {b}]: no enclosure {e:?}");
            assert!(e.proved,"{what}: proved");
            for k in 0..=16 {
                let t = a+(b-a)*k as f64/16.;
                let (p,d) = c.d1(t);
                assert!(held(&e,p,[d]),"{what} over [{a}, {b}] at {t}: {p:?} {d:?} outside {e:?}");
            }
        }
    }
}

/// **A plane's cut of a screwed sheet beside its pole is read on its patch** (#880, brep-bench's
/// frustum screwed across a ring sector): the inner contact ruling of that case's frustum —
/// radius 0.4 at −0.6 widening to 1 at 1.4 about the upright line through (10, 0), touching where
/// it is turned `ψ = asin(κ tan α / d)` off the plane through both axes — screwed 280° rising 2 a
/// turn, cut by a plane through the screw's axis. The ruling runs nearly radial, so where it
/// crosses the plane it is nearly parallel to it: the cut's pole, where `β` vanishes, is beside
/// its stretch on the patch, which is a ten-thousandth of the sheet's `v` wide, and no sixty-fourth
/// of `v` lands on it. Its speed is the greatest over that stretch, found by halving `v` with `u`
/// enclosed (`SheetCut::on_patch`), not nought, as it read from even samples (and the Boolean
/// then dropped the walls' cut by the sector's end as shorter than the tolerance); held here to a
/// brute reading of a million samples, and the stretch to the one they find.
#[test]
fn a_planes_cut_beside_its_pole_is_read_on_its_patch() {
    use std::f64::consts::PI;
    let psi = (1./PI*0.3/10f64).asin();
    let (bottom,top) = ([10.-0.4*psi.cos(),-0.4*psi.sin(),-0.6],[10.-psi.cos(),-psi.sin(),1.4]);
    let run = cad_kernel::util::space::sub(top,bottom);
    let line = Curve::Line {p:bottom,d:unit(run)};
    let length = cad_kernel::util::space::norm(run);
    let angle = 280f64.to_radians();
    let sheet = Arc::new(Blend::of(line.clone(),[0.,length],line,[0.,length],Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle,advance:2.*angle/(2.*PI)},false));
    // the plane through the axis at 0.37 of the turn, facing round it
    let phi = 0.37*angle;
    let cut = SheetCut::new(sheet,[-phi.sin(),phi.cos(),0.],0.,Vec::new()).expect("a screwed line's sheet");
    let on = |v: f64| (0.0..=1.).contains(&cut.u(v).0);
    assert!(!(0..=64).any(|j| on(j as f64/64.)),"the premise: no sixty-fourth of v stands on the patch");
    let n = 1_000_000;
    let (mut first,mut last,mut most) = (f64::INFINITY,f64::NEG_INFINITY,0f64);
    let curve = cut.clone().curve();
    for j in 0..=n {
        let v = j as f64/n as f64;
        // (its speed read where `u` is within `[−1, 2]`, as `Curve::speed` reads it)
        if (-1.0..=2.).contains(&cut.u(v).0) { most = most.max(cad_kernel::util::space::norm(curve.d1(v).1)) }
        if on(v) { (first,last) = (first.min(v),last.max(v)) }
    }
    assert!(last > first && last-first < 1e-3,"the stretch on the patch [{first}, {last}]");
    let stretches = cut.on_patch([0.,1.]);
    assert!(stretches.iter().any(|&[a,b]| a <= first && last <= b),"[{first}, {last}] in none of {stretches:?}");
    // (read at samples, as every curve's speed is: within a twentieth of the greatest, which on
    // this stretch is at its end, where `u` reaches the patch's reach)
    assert!(curve.speed() >= 0.95*most,"speed {} against {most} read a millionth apart",curve.speed());
    assert!(curve.speed() <= most*(1.+1e-3),"speed {} against {most}",curve.speed());
}

/// **A plane's cut beside a double root of `β` is read off its patch at once** (brep-bench's
/// swept/tetrahedron-screwed, whose edges' sheets meet its faces' planes so: 41 s, one plane's cut
/// nine): a line rising as far as it runs out from the axis, screwed a turn and a half, cut by a
/// plane its rulings turn parallel to and back at `v₀` — `β = (1 − cos(θ − θ₀))/√2`, nought to
/// second order there, where `α` is far from nought. The natural enclosure of `β` held nought over
/// a stretch as wide as the square root of its own width, and within rounding of `v₀` over every
/// stretch, so `on_patch` halved twice as many stretches every second level down to its finest:
/// read now by `β`'s Taylor form, and past the patch by `|α|` over the most `|β|` however near
/// nought `β` comes, it keeps no stretch beside `v₀`, finds the one the cut stands on the patch
/// over (`α` nought half a turn on) as a million samples do, and in a fraction of a second.
#[test]
fn a_planes_cut_beside_a_double_pole_is_read_off_its_patch_at_once() {
    use std::f64::consts::PI;
    let angle = 3.*PI;
    let line = Curve::Line {p:[4.,0.,0.],d:unit([1.,0.,1.])};
    let sheet = Arc::new(Blend::of(line.clone(),[0.,2f64.sqrt()],line,[0.,2f64.sqrt()],Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle,advance:7.5},false));
    let v0 = 0.4;
    let theta = v0*angle;
    // (half a turn past `v₀` the ruling stands from the axis by 4 + 1 across, risen 7.5 (v₀ + 1/3))
    let h = (4.+7.5*(v0+1./3.))/2f64.sqrt();
    let cut = SheetCut::new(sheet,unit([-theta.cos(),-theta.sin(),1.]),h,Vec::new()).expect("a screwed line's sheet");
    // the premise: a double root, `u` running off the same way either side of `v₀`
    for d in [1e-4,1e-3] {
        let (below,above) = (cut.u(v0-d).0,cut.u(v0+d).0);
        assert!(below.abs() > 1e5 && above.abs() > 1e5 && below.signum() == above.signum(),"u {below} and {above} at {d} either side");
    }
    let clock = std::time::Instant::now();
    let stretches = cut.on_patch([-1.,2.]);
    let took = clock.elapsed();
    assert!(took.as_secs_f64() < 0.5,"read in {took:?}");
    assert!(stretches.iter().all(|&[a,b]| b < v0-1e-3 || a > v0+1e-3),"a stretch beside v₀ = {v0}: {stretches:?}");
    let n = 1_000_000;
    let on: Vec<f64> = (0..=n).map(|j| j as f64/n as f64).filter(|&v| (-1.0..=2.).contains(&cut.u(v).0)).collect();
    assert!(!on.is_empty(),"the premise: the cut stands on its patch somewhere");
    assert!(on.iter().all(|&v| stretches.iter().any(|&[a,b]| a <= v && v <= b)),"{} samples on the patch, stretches {stretches:?}",on.len());
}

/// **A plane's cut is enclosed as finely as its stretch is short beside a ruling the plane holds**
/// (`SheetCut::u_held`, #699): a bar's edge screwed four turns and cut by the plane a side of the bar
/// lies in, touched along that ruling, where `α` and `β` both vanish. `−α/β` read in intervals
/// divides their rounding by the way from the ruling, so a cut 1e-8 along from it was enclosed no
/// tighter than 1e-8 however short the stretch, and the foot of a point as near as that was never
/// proved: a million parts read and seven seconds for each, where a few settle it.
#[test]
fn a_planes_cut_beside_a_ruling_it_holds_is_enclosed_as_finely_as_it_is_read() {
    use cad_kernel::util::space::{add,cross,distance,dot,norm,scale};
    let (angle,at) = (8.8*std::f64::consts::PI,0.3f64);
    let turned = |v: V| { let (s,c) = (angle*at).sin_cos(); [v[0]*c-v[1]*s,v[0]*s+v[1]*c,v[2]] };
    let (p,run) = ([-6.5,7.,-3.7],[5.4,-16.7,0.]);
    let line = Curve::Line {p,d:unit(run)};
    let sheet = Arc::new(Blend::of(line.clone(),[0.,norm(run)],line,[0.,norm(run)],Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle,advance:26.4},false));
    let n = unit(cross([0.,0.,1.],turned(run)));
    let cut = SheetCut::new(sheet,n,dot(n,turned(p)),vec![at]).expect("a screwed line's sheet");
    let curve = cut.clone().curve();
    let (mut rng,mut wrong) = (Rng::new(1825),Vec::new());
    for off in [0f64,1e-10,1e-9,1e-8,1e-7,1e-6,1e-5,1e-4,1e-3,3.5e-3,4e-3] {
        for way in [-1.,1.] {
            // a stretch as long as it is far from the ruling, and shorter ones
            for wide in [off.min(1e-4),1e-3*off,1e-12] {
                let a = at+way*off;
                let b = a+wide;
                let e = Enclosed::enclose(&cut,[[a,b]]);
                for v in [a,b,rng.uniform(a,b)] {
                    let (x,d) = curve.d1(v);
                    // (its rate by a quotient, rounded by a part in 1e8 a ten-millionth from the ruling)
                    let about = |iv: Iv,x: f64| iv.lo()-1e-8*norm(d) <= x && x <= iv.hi()+1e-8*norm(d);
                    if !(0..3).all(|k| holds(e.at[k],x[k]) && about(e.d[0][k],d[k])) { wrong.push(format!("{v} of [{a}, {b}], {off} off: {x:?}, {d:?} not in {e:?}")) }
                }
                let speed = norm(curve.d1(a).1);
                let box_ = e.at.iter().map(|x| x.hi()-x.lo()).fold(0.,f64::max);
                // (some times the way it runs, its runs along the ruling and round the screw being told
                // apart, and the rounding of the sheet's own size)
                if !(box_ <= 8.*speed*wide+1e-11) { wrong.push(format!("[{a}, {b}], {off} off, is enclosed {box_} wide")) }
            }
            // the foot of a point square to the cut there, a thousandth or a tenth as far off it
            for by in [1e-9,3e-9,1e-8,3e-8] {
                let (x,d) = curve.d1(at+way*off);
                let p = add(x,scale(unit(cross(d,[0.3,0.5,0.8])),by));
                let far = distance(curve.point(curve.inverse(p)),p);
                if !(far <= by+1e-10*(norm(run)+26.4)) { wrong.push(format!("{by} off the cut at {off} from the ruling, its foot {far}")) }
            }
        }
    }
    assert!(wrong.is_empty(),"{} wrong: {:?}",wrong.len(),&wrong[..wrong.len().min(6)]);
}

/// The surfaces of every kind, each with the parameters it is read over.
pub(crate) fn surfaces() -> Vec<(&'static str,Surface,[[f64;2];2])> {
    use std::f64::consts::{FRAC_PI_2,TAU};
    let f = Frame::new([0.5,-1.,2.],unit([0.2,-0.3,1.]),unit([1.,0.,-0.2]));
    let meridian = Curve::BSpline(Arc::new(BSpline::new(2,vec![0.,0.,0.,0.5,1.,1.,1.],vec![[1.,0.,-1.],[2.5,0.,0.],[0.5,0.,1.],[1.5,0.,2.]]).unwrap()));
    let profile = Curve::BSpline(Arc::new(BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,2.,2.,2.,2.],
        vec![[0.,0.,0.],[1.,2.,0.],[2.,-1.,0.],[3.,1.,0.],[4.,0.,0.],[5.,1.,0.]]).unwrap()));
    let contact = cad_kernel::turned::Contact {o:[5.,1.2,-0.5],a:unit([0.42,-0.1,0.9]),r:1.,sa:0.,ca:1.,side:1.};
    let turned = cad_kernel::turned::Turned::meridian(Frame::WORLD,contact,[-1.,1.]).curve();
    let circle = Curve::Circle(Frame::about([3.,0.,0.],[0.,1.,0.]),0.8);
    let pipe = Blend::of(circle.clone(),[0.,TAU],circle,[0.,TAU],Carry::Screw {center:[0.,0.,0.],axis:[0.,0.,1.],angle:4.,advance:2.},true);
    let drafted = Blend::of(Curve::Line {p:[0.,0.,0.],d:[1.,0.,0.]},[0.,3.],Curve::Circle(Frame::about([1.,0.,0.],[0.,0.,1.]),2.),[0.,1.],Carry::Line {delta:[0.2,0.1,3.]},false);
    // a cubic net with a kink one way (a knot of the degree's multiplicity) and a double knot the
    // other, and a rational biquadratic (a quarter of a torus's tube, its weights uneven)
    let grid = |nu: usize,nv: usize| -> Vec<Vec<V>> { (0..nu).map(|i| (0..nv).map(|j| { let (x,y) = (i as f64,j as f64); [x,y,(0.7*x).sin()+0.2*x*y-0.1*y*y] }).collect()).collect() };
    let kinked = Net::of(3,3,vec![0.,0.,0.,0.,0.7,0.7,0.7,2.,2.,2.,2.],vec![0.,0.,0.,0.,0.4,0.4,1.,1.,1.,1.],grid(7,6),None);
    // a quintic by quartic net over several spans each way, a knot doubled, as a ring's tube is fitted
    let quintic = Net::of(5,4,vec![0.,0.,0.,0.,0.,0.,0.3,0.6,0.6,1.,1.,1.,1.,1.,1.],vec![0.,0.,0.,0.,0.,0.5,1.,1.,1.,1.,1.],grid(9,6),None);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rational = Net::of(2,2,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,0.,1.,1.,1.],vec![vec![[3.,0.,0.],[3.,0.,1.],[2.,0.,1.]],vec![[3.,3.,0.],[3.,3.,1.],[2.,2.,1.]],vec![[0.,3.,0.],[0.,3.,1.],[0.,2.,1.]]],Some(vec![vec![1.,w,1.],vec![w,0.5,w],vec![1.,w,1.]]));
    let map = cad_kernel::affine::Affine::new([[2.,0.3,0.],[0.,0.7,0.1],[0.2,0.,1.4]],[0.5,1.,-1.]).unwrap();
    let ellipsoid = cad_kernel::affine::Mapped::new(map,Surface::Torus(f,3.,1.));
    let wall = family();
    let ws = wall.span();
    vec![
        ("a plane",Surface::Plane(f),[[-5.,5.],[-3.,4.]]),
        ("a cylinder",Surface::Cylinder(f,2.),[[0.,TAU],[-3.,3.]]),
        ("a cone",Surface::Cone(f,1.5,0.4),[[0.,TAU],[-2.,3.]]),
        ("a ball",Surface::Sphere(f,2.),[[0.,TAU],[-FRAC_PI_2,FRAC_PI_2]]),
        ("a torus",Surface::Torus(f,3.,1.),[[0.,TAU],[0.,TAU]]),
        ("a tube about an ellipse",Surface::Tube(f,Arc::new(Curve::Ellipse(f,4.,2.5)),1.),[[0.,TAU],[0.,TAU]]),
        ("an extrusion",Surface::Extrusion(Frame::WORLD,Arc::new(profile)),[[0.,2.],[-1.,2.]]),
        ("a revolution",Surface::Revolution(Frame::WORLD,Arc::new(meridian)),[[0.,TAU],[0.,1.]]),
        ("a turned contact's revolution",Surface::Revolution(Frame::WORLD,Arc::new(turned)),[[0.,TAU],[-1.,1.]]),
        ("a pipe",Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(pipe)),[[0.,1.],[0.,1.]]),
        ("a drafted blend",Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(drafted)),[[0.,1.],[0.,1.]]),
        ("a kinked net",Surface::BSpline(Frame::WORLD,Arc::new(kinked)),[[0.,2.],[0.,1.]]),
        ("a quintic net",Surface::BSpline(Frame::WORLD,Arc::new(quintic)),[[0.,1.],[0.,1.]]),
        ("a rational net",Surface::BSpline(Frame::WORLD,Arc::new(rational)),[[0.,1.],[0.,1.]]),
        ("a family's wall",Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(wall)),[[0.,1.],ws]),
        ("an affine image",Surface::Affine(Arc::new(ellipsoid)),[[0.,TAU],[0.,TAU]]),
    ]
}

/// **A long curve's whole spans' forms, kept for it, enclose as blossoming each span does**: a
/// cubic and a quintic of 64 spans, a knot off the even spacing, read over random stretches — many
/// covering spans whole, read off the forms `Curve::BSpline` keeps for it — and over stretches a
/// rounding past its domain, each to the bit the curve read alone (`BSpline`'s own, no forms) gives,
/// and every sample within.
#[test]
fn a_long_curves_kept_span_forms_enclose_as_its_spans_blossomed() {
    let mut rng = Rng::new(0x5a2f);
    for degree in [3,5] {
        let n = 64+degree;
        let poles: Vec<V> = (0..n).map(|i| { let t = i as f64*0.37; [t.cos()*(4.+t.sin()),t.sin()*3.,0.2*t+rng.uniform(-0.5,0.5)] }).collect();
        let mut knots: Vec<f64> = (0..=degree).map(|_| 0.).collect();
        knots.extend((1..n-degree).map(|k| if k == 20 { 19.5 } else { k as f64 }));
        knots.extend((0..=degree).map(|_| (n-degree) as f64));
        let spline = Arc::new(BSpline::new(degree,knots,poles).unwrap());
        let curve = Curve::BSpline(spline.clone());
        let [lo,hi] = spline.domain();
        let ulp = |x: f64| x.abs()*f64::EPSILON+f64::MIN_POSITIVE;
        let stretches = (0..400).map(|_| stretch(&mut rng,[lo,hi])).chain([[lo-ulp(lo),hi+ulp(hi)],[lo,hi],[lo+0.5,hi-0.25]]);
        for t in stretches {
            let (kept,alone) = (curve.enclose([t]),spline.enclose([t]));
            assert_eq!(kept,alone,"degree {degree} over {t:?}");
            for k in 0..=16 {
                let x = (t[0]+(t[1]-t[0])*k as f64/16.).clamp(lo,hi);
                let (at,d) = spline.d1(x);
                assert!(held(&kept,at,[d]) || t[0] < lo || t[1] > hi,"degree {degree} over {t:?}: {at:?} at {x}");
            }
        }
    }
}

/// A non-rational sheet with strictly positive x and y rates along u and v respectively.
/// Clamping must add zero to just the corresponding derivative, even though it leaves
/// the pole rectangle unchanged.
fn wide_net(n: usize) -> Net {
    let knots = || (0..n+2).map(|i| i.clamp(1,n) as f64-1.).collect();
    let poles = (0..n).map(|i| (0..n).map(|j| {
        let (x,y) = (i as f64,j as f64);
        [x,y,x*y+x*x]
    }).collect()).collect();
    Net::of(1,1,knots(),knots(),poles,None)
}

#[test]
fn wide_hulls_distinguish_clamping_and_follow_net_edits() {
    for n in [32,192] {
        let mut net = wide_net(n);
        net.check().unwrap();
        let end = (n-1) as f64;
        let whole = net.enclose(net.domain());
        for (u,v) in [(true,false),(false,true),(true,true),(false,false)] {
            let bx = [[if u { -1. } else { 0.25 },end-0.25],[if v { end+1. } else { end },0.5]];
            let patch = net.enclose(bx);
            assert_eq!(patch.at,whole.at);
            assert_eq!(patch.d[0][0].lo() == 0.,u);
            assert_eq!(patch.d[1][1].lo() == 0.,v);
            assert_eq!(patch,net.clone().enclose(bx));
        }
        let mut other = net.clone();
        other.poles[0][0][0] = -5.;
        assert_eq!(other.enclose(other.domain()).at[0].lo(),-5.);
        assert_eq!(net.enclose(net.domain()),whole);
        net.poles[0][0][0] = -10.;
        net.forget();
        assert_eq!(net.enclose(net.domain()).at[0].lo(),-10.);
    }
}

/// **A box across a repeated knot closes on the net's point as it narrows** (#1633): a quintic wall
/// of four patches, its knots each five times over (a face family's), read over boxes a rounding
/// wide on one and beside it. Counted by its knots, the box reached five "spans" and was held by
/// the hull of both patches, tens across however narrow the box, so a search that halved a box on
/// the knot could neither prove a meeting there nor that there was none.
#[test]
fn a_box_across_a_repeated_knot_closes_on_the_nets_point() {
    let knots: Vec<f64> = (0..5).flat_map(|k| vec![k as f64;if k%4 == 0 { 6 } else { 5 }]).collect();
    let n = knots.len()-6;
    let along: Vec<f64> = (0..n).map(|i| knots[i+1..=i+5].iter().sum::<f64>()/5.).collect();
    let poles = along.iter().map(|&x| along.iter().map(|&y| [20.*x,20.*y,x*x*y+3.*y*y]).collect()).collect();
    let net = Net::of(5,5,knots.clone(),knots,poles,None);
    net.check().unwrap();
    for at in [[1.,0.4],[0.4,2.],[1.,2.],[3.,3.]] {
        for w in [1e-2,1e-5,1e-8,1e-12] {
            let e = net.enclose(at.map(|x: f64| [x-0.3*w,x+0.7*w]));
            let (p,du,dv) = net.d1(at[0],at[1]);
            assert!(held(&e,p,[du,dv]),"at {at:?} over {w}: {e:?}");
            for k in 0..3 {
                let wide = e.at[k].hi()-e.at[k].lo();
                assert!(wide <= 400.*w+1e-10,"at {at:?} a box {w} wide is held {wide} wide along {k}");
            }
        }
    }
}

/// Many more distinct rectangles than slots, with both repeated and competing reads.
/// Compare every answer with a first scan of a fresh net.
#[test]
fn shared_wide_hulls_match_fresh_scans_across_evictions() {
    let net = wide_net(96);
    // Vary each of the four limits independently.
    let cases: Vec<_> = (0..81).map(|i| {
        let [a,b,c,d] = [1,3,9,27].map(|k| ((i/k)%3) as f64);
        let bx = [[a+0.2,90.-b],[c+0.7,80.-d]];
        (bx,net.clone().enclose(bx))
    }).collect();
    std::thread::scope(|scope| {
        for offset in [0,0,17,43] {
            let (net,cases) = (&net,&cases);
            scope.spawn(move || {
                for i in 0..2*cases.len() {
                    let (bx,expected) = cases[(i+offset)%cases.len()];
                    assert_eq!(net.enclose(bx),expected);
                    assert_eq!(net.enclose(bx),expected);
                }
            });
        }
    });
}

/// **Every kind of surface is held by its enclosure** (#814 P2): over random boxes, its point and
/// both partial derivatives at a grid of samples each lie in the enclosure — nets with a kink, a
/// double knot and uneven weights, blends carried along a line and by a screw.
#[test]
fn every_kind_of_surface_is_held_by_its_enclosure() {
    let mut rng = Rng::new(812);
    for (what,s,[du,dv]) in surfaces() {
        for _ in 0..40 {
            let (u,v) = (stretch(&mut rng,du),stretch(&mut rng,dv));
            let e = s.enclose([u,v]);
            assert!(e.bounded(),"{what} over {u:?} × {v:?}: no enclosure {e:?}");
            for i in 0..=6 { for j in 0..=6 {
                let uv = [u[0]+(u[1]-u[0])*i as f64/6.,v[0]+(v[1]-v[0])*j as f64/6.];
                let (p,su,sv) = s.d1(uv);
                assert!(held(&e,p,[su,sv]),"{what} over {u:?} × {v:?} at {uv:?}: {p:?} {su:?} {sv:?} outside {e:?}");
            } }
        }
    }
}

/// **A sheet's offset is held by its enclosure, to its poles** (`Surface::Offset`,
/// `enclose::offset_enclosed`): an ellipsoid's exact net (`fit::face_net`), its ends a row
/// collapsed to each pole, moved 1 out and 1 in along its normal. Over random boxes every sample of
/// `S + d N` lies in the enclosure; over boxes touching a pole, where `S_u × S_v` is nought and
/// holds nought over the box, the normal is read off the net divided by its collapse
/// (`enclose::pole_normal`), so the enclosure is a small box about the offset's pole — under a
/// tenth of the `2|d|` across of the sheet's point grown by the distance, over a box a thousandth
/// of the domain wide (whose points themselves span some 0.04).  Away from the poles its partials
/// are enclosed too, Weingarten's from the net's second partials (`Net::second_partials`), and
/// hold every sample of the offset's own.
#[test]
fn a_sheets_offset_is_held_by_its_enclosure_to_its_poles() {
    use cad_kernel::build::ellipsoid;
    let body = ellipsoid([0.3,-0.2,0.1],[0.2,0.1,1.],[1.,0.,0.],[6.,4.,3.]).unwrap();
    let net = cad_kernel::step::face_net(&body,0).expect("an image's face is written as a net").unwrap().net;
    let [du,dv] = net.domain();
    let mut rng = Rng::new(1060);
    for d in [1.,-1.] {
        let s = Surface::Offset(Frame::WORLD,net.clone(),d);
        let sampled = |u: [f64;2],v: [f64;2]| {
            let e = s.enclose([u,v]);
            for i in 0..=6 { for j in 0..=6 {
                let uv = [u[0]+(u[1]-u[0])*i as f64/6.,v[0]+(v[1]-v[0])*j as f64/6.];
                let (p,pu,pv) = s.d1(uv);
                assert!((0..3).all(|k| holds(e.at[k],p[k])),"the offset by {d} over {u:?} × {v:?} at {uv:?}: {p:?} outside {:?}",e.at);
                if e.bounded() { assert!(held(&e,p,[pu,pv]),"the offset by {d} over {u:?} × {v:?} at {uv:?}: {pu:?} {pv:?} outside {e:?}"); }
            } }
            e
        };
        for _ in 0..60 { sampled(stretch(&mut rng,du),stretch(&mut rng,dv)); }
        // away from the poles its partials are enclosed too (Weingarten's, from the net's second),
        // over a box as narrow as a search's (over a wide one its normal may hold nought)
        for _ in 0..40 {
            let (u,v) = (rng.uniform(du[0],du[1]-0.05),rng.uniform(dv[0]+0.2,dv[1]-0.25));
            let (u,v) = ([u,u+rng.uniform(0.,0.05)],[v,v+rng.uniform(0.,0.05)]);
            assert!(sampled(u,v).bounded(),"the offset by {d} over {u:?} × {v:?}: its partials unread");
        }
        for _ in 0..20 {
            let w = 1e-3*(du[1]-du[0]);
            let u = rng.uniform(du[0],du[1]-w);
            for v in [[dv[0],dv[0]+w],[dv[1]-w,dv[1]]] {
                let e = sampled([u,u+w],v);
                let wide = e.at.iter().map(|x| x.hi()-x.lo()).fold(0.,f64::max);
                assert!(wide < 0.2*d.abs(),"the offset by {d} beside a pole over {:?} × {v:?} is {wide} wide",[u,u+w]);
            }
        }
    }
}

/// **The two tests a box is read by find the same roots** (#814 P1): random systems `x² + y² − r²`
/// and a line through them, each root found by the Krawczyk operator (its Jacobian enclosed) and by
/// Kantorovich's theorem (from its true second derivatives), alike, each on the system to
/// rounding.
#[test]
fn the_tests_behind_the_boundary_find_the_same_roots() {
    use cad_kernel::util::isolate::{solve,solve_by,Closures,Kantorovich};
    let mut rng = Rng::new(796);
    for _ in 0..40 {
        let (cx,cy,r) = (rng.uniform(-0.3,0.3),rng.uniform(-0.3,0.3),rng.uniform(0.2,0.9));
        let (a,b,c) = (rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-0.3,0.3));
        let at = |x: [f64;2]| ([(x[0]-cx).powi(2)+(x[1]-cy).powi(2)-r*r,a*x[0]+b*x[1]-c],[[2.*(x[0]-cx),2.*(x[1]-cy)],[a,b]]);
        let over = |bx: &[[f64;2];2]| {
            let (x,y) = (Iv::new(bx[0][0],bx[0][1]),Iv::new(bx[1][0],bx[1][1]));
            let (dx,dy) = (x-Iv::point(cx),y-Iv::point(cy));
            ([dx*dx+dy*dy-Iv::point(r*r),Iv::point(a)*x+Iv::point(b)*y-Iv::point(c)],
             [[dx.times(2.),dy.times(2.)],[Iv::point(a),Iv::point(b)]])
        };
        let sys = Closures {at:&at,over:&over};
        let near = |x: [f64;2]| at(x).0.iter().all(|v| v.abs() <= 1e-10);
        let domain = [[-1.5,1.5],[-1.5,1.5]];
        let k = solve(&sys,domain,1e-12,&near).expect("Krawczyk's search stops");
        let second = |_: &[[f64;2];2]| [4.,0.];
        let t = solve_by(&Kantorovich(&second),&sys,domain,1e-12,&near).expect("Kantorovich's search stops");
        let mut k: Vec<[f64;2]> = k.iter().filter(|p| !p.touch).map(|p| p.at).collect();
        let mut t: Vec<[f64;2]> = t.iter().filter(|p| !p.touch).map(|p| p.at).collect();
        k.sort_by(|x,y| x[0].total_cmp(&y[0]));
        t.sort_by(|x,y| x[0].total_cmp(&y[0]));
        assert_eq!(k.len(),t.len(),"{k:?} against {t:?}");
        for (x,y) in k.iter().zip(&t) {
            assert!((x[0]-y[0]).abs() <= 1e-9 && (x[1]-y[1]).abs() <= 1e-9,"{k:?} against {t:?}");
            assert!(at(*x).0.iter().all(|v| v.abs() <= 1e-12),"{x:?} off the system");
        }
    }
}

/// **A root that cannot be settled is refused, never returned** (#814 P0, #812): Kantorovich's
/// theorem handed a bound of nought on the second derivatives of `sin 20x − ½` (as `second_bounds`
/// read nought across a kink) certifies balls its Newton steps leave. Whatever it returns is a
/// root; what it cannot settle it gives up on, with the box — never the last iterate presented as
/// one. The Krawczyk operator, which needs no such bound, finds all seven.
#[test]
fn a_root_that_cannot_be_settled_is_refused_never_returned() {
    use cad_kernel::util::isolate::{solve,solve_by,Closures,GaveUp,Kantorovich};
    let at = |x: [f64;1]| ([(20.*x[0]).sin()-0.5],[[20.*(20.*x[0]).cos()]]);
    let over = |b: &[[f64;2];1]| { let (s,c) = Iv::new(b[0][0],b[0][1]).times(20.).sin_cos_iv(); ([s-Iv::point(0.5)],[[c.times(20.)]]) };
    let sys = Closures {at:&at,over:&over};
    let near = |x: [f64;1]| at(x).0[0].abs() <= 1e-9;
    let lying = |_: &[[f64;2];1]| [0.];
    match solve_by(&Kantorovich(&lying),&sys,[[0.,1.]],1e-12,&near) {
        Ok(found) => for p in found { assert!(at(p.at).0[0].abs() <= 1e-9,"returned off the function: {p:?}") },
        Err(e) => assert!(matches!(e,GaveUp::Unsettled {..}),"{e:?}"),
    }
    let found = solve(&sys,[[0.,1.]],1e-12,&near).expect("Krawczyk's search stops");
    let want: Vec<f64> = (0..4).flat_map(|k| { let base = std::f64::consts::PI*2.*k as f64; [(base+std::f64::consts::FRAC_PI_6)/20.,(base+5.*std::f64::consts::FRAC_PI_6)/20.] })
        .filter(|&x| x <= 1.).collect();
    assert_eq!(found.len(),want.len(),"{found:?}");
    for (p,x) in found.iter().zip(&want) { assert!(!p.touch && (p.at[0]-x).abs() <= 1e-12,"{found:?} against {want:?}") }
}

/// Sine and cosine enclosed, for the tests' systems.
trait SinCos { fn sin_cos_iv(self) -> (Iv,Iv); }
impl SinCos for Iv { fn sin_cos_iv(self) -> (Iv,Iv) { use cad_kernel::util::interval::Num; self.sin_cos() } }

/// **The general reading holds every closed form** (#814 P4): random lines, circles and splines
/// against a plane, a cylinder, a cone, a ball, a torus, a level circle's screwed sheet and two
/// straight edges' (a leaning edge screwed, and a sheet between two edges carried by a screw), and
/// lines against a conic's and a turned contact's revolutions and a slid contour's cylinder, read by
/// the closed forms where the pair has one (`curve_surface`) and by the general reading alone
/// (`curve_surface_searched`), find the same meetings, each on both curve and surface.
#[test]
fn the_general_reading_holds_every_closed_form() {
    use std::f64::consts::TAU;
    let f = Frame::new([0.2,-0.1,0.3],unit([0.1,-0.2,1.]),unit([1.,0.,-0.1]));
    let rim = Curve::Circle(Frame::about([0.,0.,0.],[0.,0.,1.]),1.5);
    let sheet = Blend::of(rim.clone(),[0.,TAU],rim,[0.,TAU],Carry::Screw {center:[0.3,0.,0.],axis:[0.,0.,1.],angle:3.,advance:4.},true);
    // a conic meridian (a rational quadratic) and a turned contact's, turned; a slid contour's
    // cylinder
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let conic = Curve::BSpline(Arc::new(BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[2.,0.,-1.],[1.,0.,0.],[2.,0.,1.]],vec![1.,w,1.]).unwrap()));
    let contact = cad_kernel::turned::Contact {o:[5.,1.2,-0.5],a:unit([0.42,-0.1,0.9]),r:1.,sa:0.,ca:1.,side:1.};
    let turned = cad_kernel::turned::Turned::meridian(Frame::WORLD,contact,[-1.,1.]).curve();
    let slide = unit([1.,0.,0.3]);
    let slid = (cad_kernel::slid::halves(Frame::WORLD,3.,1.,slide,1.,true)[0]).curve();
    // a leaning edge screwed two radians about an axis off the origin, and a sheet between two
    // edges carried by a screw (`query::line_screwed_line`)
    let leaning = Curve::Line {p:[1.5,-1.,-0.5],d:unit([0.3,1.,0.8])};
    let screwed = Blend::of(leaning.clone(),[0.,2.5],leaning,[0.,2.5],Carry::Screw {center:[0.2,0.1,0.],axis:[0.,0.,1.],angle:2.,advance:1.5},false);
    let between = Blend::of(Curve::Line {p:[2.,0.,-1.],d:unit([0.,1.,0.6])},[-1.,2.],Curve::Line {p:[1.,0.5,0.5],d:unit([0.2,1.,-0.3])},[0.,2.],Carry::Screw {center:[0.;3],axis:unit([0.1,0.,1.]),angle:-1.2,advance:2.},false);
    let surfaces = [Surface::Plane(f),Surface::Cylinder(f,2.),Surface::Cone(f,1.5,0.4),Surface::Sphere(f,2.),Surface::Torus(f,3.,1.),
        Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(sheet)),Surface::Revolution(Frame::WORLD,Arc::new(conic)),Surface::Revolution(Frame::WORLD,Arc::new(turned)),
        Surface::Extrusion(Frame::about([0.;3],slide),Arc::new(slid)),Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(screwed)),
        Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::new(between))];
    let mut rng = Rng::new(4);
    let (mut met,mut read) = (0,0);
    for s in &surfaces {
        for k in 0..30 {
            let p = [rng.uniform(-4.,4.),rng.uniform(-4.,4.),rng.uniform(-2.,4.)];
            // (lines and circles against a conic turned, lines alone against a turned contact and a
            // slid contour: the closed forms there read those)
            let conic_turned = matches!(s,Surface::Revolution(_,c) if matches!(**c,Curve::BSpline(..)));
            let k = if conic_turned { k%2 } else if matches!(s,Surface::Revolution(..) | Surface::Extrusion(..)) { 0 } else { k };
            let curve = match k%3 {
                0 => Curve::Line {p,d:unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)])},
                1 => Curve::Circle(Frame::about(p,unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)])),rng.uniform(0.5,4.)),
                _ => Curve::BSpline(Arc::new(BSpline::new(3,vec![0.,0.,0.,0.,1.,2.,2.,2.,2.],
                    (0..5).map(|_| [rng.uniform(-4.,4.),rng.uniform(-4.,4.),rng.uniform(-2.,4.)]).collect()).unwrap())),
            };
            let span = match &curve { Curve::Line {..} => [-6.,6.],Curve::Circle(..) => [0.,TAU],_ => [0.,2.] };
            let (one,two) = (curve_surface(&curve,span,s,1e-9),curve_surface_searched(&curve,span,s,1e-9));
            let (Meets::At(one),Meets::At(two)) = (&one,&two) else { panic!("{} × {}: {one:?} against {two:?}",curve.kind(),s.kind()) };
            read += 1;
            let crossings = |r: &[(f64,bool)]| r.iter().filter(|x| !x.1).map(|x| x.0).collect::<Vec<f64>>();
            let (x,y) = (crossings(one),crossings(two));
            assert_eq!(x.len(),y.len(),"{} × {}: {one:?} against {two:?}",curve.kind(),s.kind());
            for (a,b) in x.iter().zip(&y) {
                assert!((a-b).abs() <= 1e-7,"{} × {}: {one:?} against {two:?}",curve.kind(),s.kind());
                assert!(s.implicit(curve.point(*b)).abs() <= 1e-7,"{} × {}: {b} off the surface",curve.kind(),s.kind());
            }
            met += x.len();
        }
    }
    assert!(read == 330 && met > 110,"{read} read, {met} met");
}

/// **A reading that proves nothing is refused, with its witness** (#814 P3), whatever reads it:
/// a reader swapped in behind the boundary (`Reader`) that cannot prove its roots makes the
/// reading `Refused`, its witness the curve, the surface and the box, said in words.
#[test]
fn a_reading_that_proves_nothing_is_refused_with_its_witness() {
    struct Unsure;
    impl Reader for Unsure {
        fn read(&self,_: &Curve,_: [f64;2],_: &Surface,_: cad_kernel::tolerant::Tol) -> Result<(Meets,bool),Uncertified> {
            Err(Uncertified::Gave(cad_kernel::util::isolate::GaveUp::Unsettled {at:vec![[0.25,0.5],[0.,1.],[0.5,0.75]]}))
        }
    }
    let line = Curve::Line {p:[0.,0.,-5.],d:[0.,0.,1.]};
    let Meets::Refused(r) = curve_surface_by(&Unsure,&line,[0.,10.],&Surface::Plane(Frame::WORLD),1e-9) else { panic!("read") };
    assert_eq!((r.curve,r.surface,r.stretch,r.at.len()),("line","plane",[0.,10.],3),"{r:?}");
    let said = r.to_string();
    assert!(said.contains("line") && said.contains("plane") && said.contains("[0.25, 0.5]"),"{said}");
}

/// **A curve lying along a surface for a while is one run, proved — not refused, not sampled**
/// (#814): a polyline lying in a flat net over its middle stretch and leaving it either side, and
/// the same against the plane read by the general reading alone. No box can part the run's roots nor exclude
/// them; the search proves the run — the curve held within the tolerance of the surface along a
/// path of its parameters, piece by piece in intervals — reads its ends, and the reading settles
/// it as one meeting within the run's stretch.
#[test]
fn a_curve_lying_along_a_surface_for_a_while_is_one_run_proved() {
    let flat = Net::of(1,1,vec![0.,0.,1.,1.],vec![0.,0.,1.,1.],vec![vec![[0.,0.,0.],[0.,1.,0.]],vec![[1.,0.,0.],[1.,1.,0.]]],None);
    let sheet = Surface::BSpline(Frame::WORLD,Arc::new(flat));
    let line = Curve::BSpline(Arc::new(BSpline::new(1,vec![0.,0.,1.,2.,3.,3.],vec![[-1.,0.5,1.],[0.,0.5,0.],[1.,0.5,0.],[2.,0.5,1.]]).unwrap()));
    let m = curve_surface(&line,[0.,3.],&sheet,1e-9);
    let Meets::At(roots) = &m else { panic!("{m:?}") };
    assert!(!roots.is_empty() && roots.iter().all(|r| r.0 >= 1.-1e-9 && r.0 <= 2.+1e-9),"{m:?}");
    let bent = Curve::BSpline(Arc::new(BSpline::new(1,vec![0.,0.,1.,2.,3.,3.],vec![[-1.,0.,1.],[0.,0.,0.],[1.,0.,0.],[2.,0.,1.]]).unwrap()));
    let m = curve_surface_searched(&bent,[0.,3.],&Surface::Plane(Frame::WORLD),1e-9);
    let Meets::At(roots) = &m else { panic!("{m:?}") };
    assert!(!roots.is_empty() && roots.iter().all(|r| r.0 >= 1.-1e-9 && r.0 <= 2.+1e-9),"{m:?}");
}

/// **A spline edge hugging a fine fitted net is found where it crosses it** (#814): a cubic net of
/// 240 × 66 poles — a height field, its poles standing at their knots' Greville abscissae so `x = u`
/// and `y = v` exactly, its heights a wave with a fitting's noise on it — against a cubic edge
/// hugging it within microns over a few dozen spans, crossing it shallowly, as the hypoid pinion's
/// side hugs its cut's sheet (`brep_export::the_pinion_as_written_is_built_by_sectors`). Each
/// crossing is found once, against the heights' difference along the edge bisected apart from the
/// kernel (`z(t) − S(x(t), y(t))`), each on both.
#[test]
fn a_spline_edge_hugging_a_fine_net_is_found_where_it_crosses() {
    let mut rng = Rng::new(9);
    let (nu,nv,deg) = (240,66,3);
    let knots = |n: usize| -> Vec<f64> {
        let inner = n-deg;
        (0..n+deg+1).map(|i| i.saturating_sub(deg).min(inner) as f64).collect()
    };
    let (uk,vk) = (knots(nu),knots(nv));
    let greville = |k: &[f64],i: usize| (1..=deg).map(|j| k[i+j]).sum::<f64>()/deg as f64;
    let poles: Vec<Vec<V>> = (0..nu).map(|i| (0..nv).map(|j| {
        let (x,y) = (greville(&uk,i),greville(&vk,j));
        [x,y,0.4*(0.37*x).sin()*(0.21*y).cos()+rng.uniform(-0.03,0.03)]
    }).collect()).collect();
    let net = Net::of(deg,deg,uk,vk,poles,None);
    net.check().unwrap();
    let sheet = Surface::BSpline(Frame::WORLD,Arc::new(net.clone()));
    // the edge: a cubic through points on the sheet along a diagonal a few dozen spans long, each
    // lifted or sunk a few microns, so it hugs the sheet and crosses it shallowly between
    let n: usize = 30;
    let edge_poles: Vec<V> = (0..n).map(|i| {
        let s = i as f64/(n-1) as f64;
        let (x,y) = (60.+40.*s,20.+12.*s);
        [x,y,net.point(x,y)[2]+if i%2 == 0 { 4e-3 } else { -4e-3 }]
    }).collect();
    let inner = n-3;
    let edge_knots: Vec<f64> = (0..n+4).map(|i| i.saturating_sub(3).min(inner) as f64/inner as f64).collect();
    let edge = Curve::BSpline(Arc::new(BSpline::new(3,edge_knots,edge_poles).unwrap()));
    let tol = 1e-6;
    // the heights' difference along the edge, bisected wherever it changes sign
    let gap = |t: f64| { let q = edge.point(t); q[2]-net.point(q[0],q[1])[2] };
    let steps = 40_000;
    let bisected: Vec<f64> = (0..steps).filter_map(|i| {
        let (mut a,mut b) = (i as f64/steps as f64,(i+1) as f64/steps as f64);
        if gap(a)*gap(b) > 0. { return None }
        for _ in 0..80 { let c = 0.5*(a+b); if (gap(c) < 0.) == (gap(a) < 0.) { a = c } else { b = c } }
        Some(0.5*(a+b))
    }).collect();
    assert!(bisected.len() >= 10,"{bisected:?}");
    let m = curve_surface(&edge,[0.,1.],&sheet,tol);
    let Meets::At(found) = &m else { panic!("{m:?}") };
    assert_eq!(found.len(),bisected.len(),"{found:?} against {bisected:?}");
    for (&(t,touch),&s) in found.iter().zip(&bisected) {
        assert!(!touch,"{found:?}");
        let q = edge.point(t);
        assert!(cad_kernel::util::space::distance(q,edge.point(s)) <= 1e-5,"at {t}, {q:?}, against {s}");
        assert!(gap(t).abs() <= 1e-5,"at {t}, {q:?} off the sheet by {}",gap(t));
    }
}

/// A rigid motion drawn at random: a uniform turn (a unit quaternion's) and a shift within 80.
fn rigid(rng: &mut Rng) -> cad_kernel::geom::Rigid {
    let q = loop {
        let q: [f64;4] = std::array::from_fn(|_| rng.normal(0.,1.));
        let n = q.iter().map(|x| x*x).sum::<f64>().sqrt();
        if n > 1e-3 { break q.map(|x| x/n) }
    };
    let [a,b,c,d] = q;
    let r = [[a*a+b*b-c*c-d*d,2.*(b*c-a*d),2.*(b*d+a*c)],
             [2.*(b*c+a*d),a*a-b*b+c*c-d*d,2.*(c*d-a*b)],
             [2.*(b*d-a*c),2.*(c*d+a*b),a*a-b*b-c*c+d*d]];
    cad_kernel::geom::Rigid {r,t:std::array::from_fn(|_| rng.uniform(-80.,80.))}
}

/// **A circle touching a torus is read alike at every attitude** (#904 A4): the circle of a gear
/// member's tool that lies in the plane tangent to a round's tube (`spiral_bevel/hypoid.sv`'s
/// gear space at a 1.25 mm module, its neighbour's floor against its own round), crossing the
/// tube's top circle at five degrees, touches the torus twice. Read in the torus's own frame, at
/// the attitude the pair stood at in a turned frame (the frames as that build read them), and at
/// sixty attitudes drawn at random, it is the same two touches every time. Beside each touch the
/// form along the circle is within its rounding of nought, and the run there was proved only by
/// the form read over the circle's box in the world's axes, a hair wide; at that attitude, and at
/// five of the sixty, the search read past its boxes and was refused, and the gear's tool with it.
#[test]
fn a_circle_touching_a_torus_is_read_alike_at_every_attitude() {
    let (big,r,radius) = (45.322065756741964,0.3398654201387436,48.644626106265164);
    let tol = 2.3731259303869316e-7;
    let tau = std::f64::consts::TAU;
    // as the turned build read them
    let circle = Curve::Circle(Frame {o:[-1.2803239594869638,-26.849594237931058,-44.32932290527235],
        x:[-0.0452664556130041,-0.09305858537837534,0.994631111359187],
        y:[0.899255191985413,-0.4374243931095727,-1.3877787807814457e-17],
        z:[0.43507591025419223,0.8944271909999705,0.1034840679350616]},radius);
    let torus = Surface::Torus(Frame {o:[-6.135431735790421,-24.95767298012664,-43.55346242346488],
        x:[0.06008808762735902,-0.14351833113384932,0.9878218009103876],
        y:[-0.8983865393257918,0.42355930945790515,0.11618578798532093],
        z:[-0.4350759102541926,-0.8944271909999704,-0.10348406793506168]},big,r);
    // the same in the torus's own frame: the circle in its tube's tangent plane, its centre 5.257
    // off the axis
    let own = Curve::Circle(Frame::new([-0.20315237533471897,-5.253248296156846,-r],[0.,0.,-1.],[1.,0.,0.]),radius);
    let at_home = Surface::Torus(Frame::WORLD,big,r);
    let touches = |c: &Curve,s: &Surface,label: &str| -> Vec<f64> {
        let m = curve_surface(c,[0.,tau],s,tol);
        let Meets::At(roots) = &m else { panic!("{label}: {m:?}") };
        assert!(roots.len() == 2 && roots.iter().all(|r| r.1),"{label}: {m:?}");
        for &(t,_) in roots { assert!(s.implicit(c.point(t)).abs() <= tol,"{label}: {t} off the torus") }
        roots.iter().map(|r| r.0).collect()
    };
    touches(&circle,&torus,"as the turned build read them");
    let home = touches(&own,&at_home,"in the torus's frame");
    let mut rng = Rng::new(904);
    for k in 0..60 {
        let m = rigid(&mut rng);
        let label = format!("attitude {k}");
        let moved = own.moved(&m);
        let found = touches(&moved,&at_home.moved(&m),&label);
        // (a touch is a double root, placed to the square root of the tolerance)
        for (&x,&y) in found.iter().zip(&home) {
            let off = cad_kernel::util::space::distance(moved.point(x),moved.point(y));
            assert!(off <= 2.*tol.sqrt(),"{label}: {found:?} against {home:?}, {off} apart");
        }
    }
}

/// A small flat target for the grid tests.
fn seed_target([x,y,z]: V) -> Net {
    let knots = vec![0.,0.,1.,1.];
    let poles = [x-0.01,x+0.01].map(|u| vec![[u,y-0.01,z],[u,y+0.01,z]]);
    Net::of(1,1,knots.clone(),knots,poles.into(),None)
}

/// A target crossing a single grid segment strictly between ticks. No grid point
/// is in the target. A knot exactly on a tick keeps the segments on both sides.
#[test]
fn seed_segments_keep_closed_brackets_and_respect_clearance() {
    use cad_kernel::boolean::seed_segments;
    let mut a = wide_net(97);
    for p in a.poles.iter_mut().flatten() { p[2] = 0. }
    let ticks = [std::array::from_fn(|i| (4*i) as f64);2];
    let shared = ([0.;3],[96.;3]);
    let b = seed_target([41.5,48.,0.125]);
    let edges = seed_segments(&a,&b,&ticks,shared,0.125);
    assert!(edges[10][12][0]);
    assert_eq!(edges.iter().flatten().flatten().filter(|&&e| e).count(),1);
    assert!(!seed_segments(&a,&b,&ticks,shared,0.12)[10][12][0]);
    assert!(!seed_segments(&a,&b,&ticks,([0.;3],[20.;3]),0.125)[10][12][0]);
    let at = seed_target([40.,48.,0.]);
    let edges = seed_segments(&a,&at,&ticks,shared,0.);
    assert!(edges[9][12][0] && edges[10][12][0]);
    assert!(edges[10][11][1] && edges[10][12][1]);
    let mut outside = ticks;
    outside[0][0] = -1.;
    let rim = seed_target([0.,41.5,0.]);
    assert!(seed_segments(&a,&rim,&outside,shared,0.)[0][10][1]);
    outside[0].swap(1,2);
    assert!(seed_segments(&a,&b,&outside,shared,0.).iter().flatten().flatten().all(|e| *e));
}

/// The segment's chord can miss the target entirely. Sample known contacts
/// on curved rational and polynomial nets, including both grid boundaries.
#[test]
fn seed_segments_cover_curved_contacts_in_both_directions() {
    use cad_kernel::boolean::seed_segments;
    let ticks = [std::array::from_fn(|i| i as f64);2];
    let knots: Vec<_> = (0usize..29).map(|i| i.saturating_sub(2).min(24) as f64).collect();
    for rational in [false,true] {
        let poles = (0..26).map(|i| (0..26).map(|j| [i as f64,j as f64,((3*i+5*j)%7) as f64]).collect()).collect();
        let weights = rational.then(|| (0..26).map(|i| (0..26).map(|j| 1.+((i+j)%3) as f64).collect()).collect());
        let a = Net::of(2,2,knots.clone(),knots.clone(),poles,weights);
        a.check().unwrap();
        for i in 0..24 { for j in [0,7,13,24] { for t in [0.,0.37,1.] {
            let (x,y) = (i as f64+t,j as f64);
            for (u,v,r,c,k) in [(x,y,i,j,0),(y,x,j,i,1)] {
                let p = a.point(u,v);
                assert!(seed_segments(&a,&seed_target(p),&ticks,(p,p),0.)[r][c][k],"{u}, {v} on axis {k}");
            }
        } } }
    }
}

/// Two station pieces sharing a knot. Allow a deliberate jump for
/// testing that an ordering on each piece alone does not suffice.
fn ruled_pieces(numbers: impl Fn(f64,usize) -> [f64;6]) -> Arc<Sheet> {
    let spans = [[0.,0.5],[0.5,1.]];
    let at = spans.map(|[a,b]| NODES.map(|t| 0.5*(a+b+(b-a)*t)));
    let stations = Arc::new(Stations::new(spans.to_vec(),at.to_vec()).unwrap());
    let nodes = at.iter().enumerate().flat_map(|(j,piece)| {
        piece.map(|s| numbers(s,j).to_vec())
    }).collect();
    Arc::new(Sheet::new(Run::Line,stations,nodes,false).unwrap())
}

#[test]
fn projected_rail_motion_excludes_only_ordered_fans() {
    use cad_kernel::swept::general::ordered_fan;
    let ordered = |s: Arc<Sheet>| ordered_fan(&s,1e-8);
    assert!(ordered(ruled_pieces(|s,_| [0.,0.,0.,1.,s,0.])));
    assert!(ordered(ruled_pieces(|s,_| [1.,s,0.,0.,0.,0.])));
    assert!(ordered(ruled_pieces(|s,_| [0.,s,0.,1.,s,0.])));
    // Fold, interior crossing, and a backwards jump between pieces.
    assert!(!ordered(ruled_pieces(|s,_| [0.,0.,0.,1.,s*(1.-s),0.])));
    assert!(!ordered(ruled_pieces(|s,_| [0.,s,0.,1.,1.-s,0.])));
    assert!(!ordered(ruled_pieces(|s,j| [0.,0.,0.,1.,s-0.25*j as f64,0.])));
}

#[test]
fn a_rim_and_a_rail_cross_both_pieces_of_a_ruled_sheet() {
    use cad_kernel::family::{Rim,Rail};
    let wall = ruled_pieces(|s,_| {
        let z = (s-0.5)*(s-0.5);
        [0.,s,z,1.,s,z]
    });
    let surface = Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::of_shared(wall));
    let other = ruled_pieces(|s,_| [0.4,s,0.04,0.4+s,1.+s,0.04]);
    for curve in [Rim::curve(other.clone(),0.),Rail::curve(other,0.)] {
        assert!(!cad_kernel::query::ruled::separated(&curve,[0.,1.],&surface,1e-8));
        let met = curve_surface_searched(&curve,[0.,1.],&surface,1e-8);
        let Meets::At(mut roots) = met else { panic!("{met:?}") };
        roots.sort_by(|a,b| a.0.total_cmp(&b.0));
        assert_eq!(roots.len(),2);
        for ((t,touch),want) in roots.into_iter().zip([0.3,0.7]) {
            assert!(!touch && (t-want).abs() < 1e-8,"{t} vs {want}");
        }
    }
}

/// A Whitney umbrella with two points on each crossing, parameterized
/// by (u - c, (u - c) t, t²). At ±h the points coincide exactly
/// for u=c, away from the rim at t=0. Moving c outside the ruling
/// leaves the scalar root but removes the intersection on the sheet.
#[test]
fn a_divided_fold_witness_is_interior_and_off_the_rim() {
    use cad_kernel::swept::fold_witness::crosses;
    let fan = |c: f64, height: f64| {
        let stations = Arc::new(Stations::new(vec![[-1.,1.]],vec![NODES]).unwrap());
        let nodes = NODES.map(|t| {
            let z = height*t*t;
            vec![-c,-c*t,z,1.-c,(1.-c)*t,z]
        });
        Sheet::new(Run::Line,stations,nodes.to_vec(),false).unwrap()
    };
    for sign in [-1.,1.] {
        let sheet = fan(0.3,sign);
        assert!(crosses(&sheet,[-0.2,0.,0.4],1e-9));
        assert!(crosses(&sheet,[-0.01,0.,0.01],1e-9));
        assert!(!crosses(&sheet,[-1e-6,0.,1e-6],1e-9));
        assert!(!crosses(&fan(1.2,sign),[-0.2,0.,0.4],1e-9));
    }
    assert!(!crosses(&fan(0.3,0.),[-0.2,0.,0.4],1e-9));
    let translation = ruled_pieces(|s,_| [0.,s,0.,1.,s,0.]);
    assert!(!crosses(&translation,[0.,0.3,0.5],1e-9));
    assert!(!crosses(&translation,[0.,0.5,1.],1e-9));
}

fn fold_sheet(rails: impl Fn(f64) -> [f64;6]) -> Sheet {
    let stations = Arc::new(Stations::new(vec![[-1.,1.]],vec![NODES]).unwrap());
    let nodes = NODES.map(|t| rails(t).to_vec());
    Sheet::new(Run::Line,stations,nodes.to_vec(),false).unwrap()
}

#[test]
fn a_fold_cubic_encloses_a_moving_midpoint_and_a_rational_fraction() {
    use cad_kernel::swept::fold_curve::certified;
    use cad_kernel::util::space::distance;
    // S = (u-c, (u-c)t + u t³, t²+g t³). Equality of heights at m±√z
    // gives 2m + g(3m²+z) = 0. Equality of y then fixes u uniquely.
    let (c,g) = (0.3,0.25);
    let rails = |t:f64| {
        let z = t*t*(1.+g*t);
        [-c,-c*t,z,1.-c,(1.-c)*t+t*t*t,z]
    };
    let sheet = fold_sheet(rails);
    let mid = |z:f64| -g*z/(1.+(1.-3.*g*g*z).sqrt());
    let exact = |z:f64| {
        let m = mid(z);
        let t = m+z.sqrt();
        let u = c/(1.+3.*m*m+z);
        [u-c,(u-c)*t+u*t*t*t,t*t*(1.+g*t)]
    };
    let m = mid(0.25);
    let pins = [exact(0.),exact(0.25)];
    let fit = |tol| certified(&sheet,[c,0.],[m-0.5,m+0.5],pins,tol).unwrap();
    let (coarse,_) = fit(1e-3);
    let (b,bound) = fit(1e-7);
    assert!(coarse.poles.len() < b.poles.len());
    assert_eq!(b.poles[0],pins[0]);
    assert_eq!(*b.poles.last().unwrap(),pins[1]);
    assert!(bound <= 0.5e-7);
    for i in 0..=1024 {
        let z = i as f64/4096.;
        assert!(distance(b.point(z),exact(z)) <= bound);
    }
}

#[test]
fn a_fold_cubic_accounts_for_the_corner_and_checks_the_whole_domain() {
    use cad_kernel::swept::fold_curve::certified;
    let fan = |k:f64,height:f64| fold_sheet(|t| {
        let y = -t*(0.3+k*t*t*(0.25-t*t));
        let z = height*t*t;
        [-0.3,y,z,0.7,y+t,z]
    });
    let fit = |s:&Sheet,offset:f64| certified(s,[0.3,0.],[-0.5,0.5],
        [[offset,0.,0.],[0.,0.,0.25]],1e-7);
    let sheet = fan(0.,1.);
    let (b,bound) = fit(&sheet,3e-7).unwrap();
    assert_eq!(b.poles.len(),4);
    assert_eq!(b.poles[0],[3e-7,0.,0.]);
    assert!((3e-7..=8e-7).contains(&bound));
    assert!(fit(&sheet,1e-5).is_none());
    // Both endpoints have u = 0.3, but u = 1.3 at z = 1/8.
    assert!(fit(&fan(64.,1.),0.).is_none());
    assert!(fit(&fan(0.,0.),0.).is_none());
    // The same linear crossing continues through the station at 0.5.
    let two = ruled_pieces(|s,_| {
        let t = s-0.45;
        [-0.3,-0.3*t,t*t,0.7,0.7*t,t*t]
    });
    let (b,bound) = certified(&two,[0.3,0.45],[0.35,0.55],[[0.;3],[0.,0.,0.01]],1e-7).unwrap();
    assert_eq!(b.poles.len(),7);
    assert!(bound <= 0.5e-7);
    assert!((b.knots[4]-0.04).abs() < 1e-10);
    // A large gap at the join must not be hidden by pinning the end.
    let jump = ruled_pieces(|s,piece| {
        let t = s-0.45;
        let y = -0.3*t + 0.001*piece as f64;
        [-0.3,y,t*t,0.7,y+t,t*t]
    });
    assert!(certified(&jump,[0.3,0.45],[0.35,0.55],
        [[0.;3],[-0.005,0.0005,0.01]],1e-7).is_none());
}

#[test]
fn a_fold_cubic_crosses_both_station_boundaries_and_tracks_each_kink() {
    use cad_kernel::swept::fold_curve::certified;
    use cad_kernel::util::space::distance;
    // X = (u-c, t*(u-c-f(t)), t²). The first crossing changes the
    // forward rail's polynomial, the next changes the backward one.
    // Reflect time to exercise the opposite order.
    for sign in [-1.,1.] {
        let (a,b) = if sign > 0. {(-0.6,0.4)} else {(-0.4,0.6)};
        let spans = [[-1.,a],[a,b],[b,1.]];
        let times = spans.map(|[a,b]| NODES.map(|x| (a+b+(b-a)*x)*0.5));
        let stations = Arc::new(Stations::new(spans.to_vec(),times.to_vec()).unwrap());
        let f = |t:f64| 0.02*(sign*t-0.4).max(0.)-0.03*(-sign*t-0.6).max(0.);
        let nodes = times.into_iter().flatten().map(|t| {
            let y = t*(-0.3-f(t));
            vec![-0.3,y,t*t,0.7,y+t,t*t]
        }).collect();
        let sheet = Sheet::new(Run::Line,stations,nodes,false).unwrap();
        let exact = |h:f64| [0.5*(f(h)+f(-h)),0.5*h*(f(-h)-f(h)),h*h];
        let pins = [exact(0.),exact(0.75)];
        let (curve,bound) = certified(&sheet,[0.3,0.],[-0.75,0.75],pins,1e-6).unwrap();
        assert!(bound <= 0.5e-6);
        for h in [0.4,0.6] {
            assert!(curve.knots.iter().any(|k| (k-4.*h*h).abs() < 1e-9));
        }
        for i in 0..=1024 {
            let h = 0.75*i as f64/1024.;
            assert!(distance(curve.point(4.*h*h),exact(h)) <= bound);
        }
    }
}

#[test]
fn oblique_ruled_separation_respects_the_contact_tolerance() {
    use cad_kernel::family::{Rim,Rail};
    use cad_kernel::query::ruled::separated;
    // The coordinate boxes overlap. The wall lies on z=x+y.
    let wall = ruled_pieces(|s,_| [0.,s,s,1.,s,1.+s]);
    let surface = Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::of_shared(wall));
    for offset in [-0.05,0.,0.05] {
        let ends = ruled_pieces(|_,_| [0.1,0.1,0.2+offset,0.9,0.9,1.8+offset]);
        let moving = ruled_pieces(|s,_| [s,s,2.*s+offset,1.+s,s,1.+2.*s+offset]);
        let rail = Rail::curve(moving,0.3);
        assert!(!separated(&rail,[-0.1,1.],&surface,0.001));
        for curve in [Rim::curve(ends,0.5),rail] {
            assert_eq!(separated(&curve,[0.,1.],&surface,0.001),offset != 0.);
            // Coordinate-wise padding adds three contributions in this direction.
            assert!(!separated(&curve,[0.,1.],&surface,0.02));
            assert!(!separated(&curve,[0.,1.],&surface,f64::NAN));
        }
    }
}

#[test]
fn ruled_separation_keeps_interior_tangencies_and_both_sides_of_a_knot() {
    use cad_kernel::family::Rail;
    use cad_kernel::query::ruled::separated;
    let wall = ruled_pieces(|s,_| [0.,s,0.,1.,s,0.]);
    let surface = Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::of_shared(wall));
    let rail = |height: fn(f64,usize)->f64| Rail::curve(ruled_pieces(|s,j| {
        let z = height(s,j);
        [0.,s,z-1.,1.,s,z+1.]
    }),0.5);
    let tangent = rail(|s,_| (s-0.37).powi(2)*(1.+s.powi(3)));
    assert!(!separated(&tangent,[0.,1.],&surface,1e-8));
    assert!(separated(&tangent,[0.55,1.],&surface,1e-8));
    let jump = rail(|s,j| 0.5-s+j as f64);
    assert!(!separated(&jump,[0.5,1.],&surface,1e-8));
    assert!(separated(&jump,[0.51,1.],&surface,1e-8));
}

#[test]
fn ruled_separation_covers_the_rounded_station_coordinates() {
    use cad_kernel::family::Rail;
    use cad_kernel::query::ruled::separated;
    // Here the nearest midpoint is 1/8 below the true midpoint, so
    // the station evaluator reaches a normalized x greater than one.
    let a = 2_f64.powi(50);
    let b = a+5.25;
    let at = [a,a+1.,a+2.,a+3.,a+4.,b];
    let st = Stations::new(vec![[a,b]],vec![at]).unwrap();
    let nodes = at.map(|s| vec![0.,0.5,b-s,1.,0.5,b-s]).to_vec();
    let moving = Sheet::new(Run::Line,Arc::new(st),nodes,false).unwrap();
    let curve = Rail::curve(Arc::new(moving),0.5);
    let wall = ruled_pieces(|s,_| [0.,s,0.,1.,s,0.]);
    let surface = Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::of_shared(wall));
    assert!(curve.point(b)[2].abs() < 1e-8);
    assert!(!separated(&curve,[a,b],&surface,1e-8));
}

#[test]
fn ruled_separation_keeps_contacts_on_quintic_walls() {
    use cad_kernel::family::{Rim,Rail};
    use cad_kernel::query::ruled::separated;
    // Place an independent rim and rail through known points on
    // a twisted, curved wall, including both boundaries and the joint.
    let wall = ruled_pieces(|s,_| {
        [s*s,0.,s.powi(5),1.-s,s.powi(3),2.*s-s.powi(4)]
    });
    let surface = Surface::Defined(Frame::WORLD,cad_kernel::geom::DefinedSurface::of_shared(wall));
    for i in 0..=12 {
        for j in 0..=20 {
            let [x,y,z] = surface.point([i as f64/12.,j as f64/20.]);
            let path = ruled_pieces(|s,_| [x-0.5,y+s-0.25,z, x+0.5,y+s-0.25,z]);
            for curve in [Rim::curve(path.clone(),0.25),Rail::curve(path,0.5)] {
                assert!(!separated(&curve,[0.,1.],&surface,1e-8),"{i} {j}");
            }
        }
    }
}

/// **An edge whose shadow on an extrusion's profile plane stands still until it turns at its end
/// is found where it crosses** (#1161, `isolate::solve_by`'s halving): read against an extrusion,
/// an edge is two unknowns, its own parameter and the profile's, and a box is halved across the
/// side it smears farthest along, read from its unknown's Jacobian column. An edge running along
/// the extrusion's way stands still in the profile's plane, so its column is nothing there; where
/// it ran so over all of a box but its end — #3DBenchy's gunwale's inner round's contact along the
/// top behind the transom, turning the corner into its crossing with the transom's inside — the
/// column read at the side's middle and quarters was nothing, the profile's side was halved to
/// rounding beside the root while the edge's stayed whole, and the search gave up after 65536
/// boxes. Read at the side's ends as well, the edge's side is halved, and the one crossing found:
/// a parabola `x = z² / 10` swept along `y`, an edge 0.135 behind it along `y` for nine tenths of
/// its spans, turning out across it and dropping a little in its last.
#[test]
fn an_edge_standing_still_on_a_profiles_plane_until_its_end_is_found_where_it_crosses() {
    let profile = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[0.4,0.,-2.],[-0.4,0.,0.],[0.4,0.,2.]]).unwrap();
    let frame = Frame::new([0.;3],[0.,1.,0.],[1.,0.,0.]);
    let wall = Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(profile))));
    let (x0,z0) = (0.1*0.3*0.3-0.135,0.3);
    let mut poles: Vec<V> = (0..40).map(|i| [x0,9.*i as f64/39.,z0]).collect();
    poles.extend([[x0+0.05,9.4,z0-0.01],[0.6,9.7,z0-0.025],[2.,9.8,z0-0.04]]);
    let n = poles.len();
    let knots: Vec<f64> = (0..n+4).map(|i| i.saturating_sub(3).min(n-3) as f64/(n-3) as f64).collect();
    let edge = Curve::BSpline(Arc::new(BSpline::new(3,knots,poles).unwrap()));
    // (the profile's own `x = z² / 10`: the edge 0.135 behind it until it turns)
    let gap = |t: f64| { let q = edge.point(t); q[0]-0.1*q[2]*q[2] };
    assert!((gap(0.5)+0.135).abs() <= 1e-12 && gap(1.) > 1.,"{} {}",gap(0.5),gap(1.));
    let (mut a,mut b) = (0.5,1.);
    for _ in 0..80 { let c = 0.5*(a+b); if gap(c) < 0. { a = c } else { b = c } }
    let m = curve_surface(&edge,[0.,1.],&wall,1e-6);
    let Meets::At(found) = &m else { panic!("{m:?}") };
    assert_eq!(found.len(),1,"{found:?}");
    let (t,touch) = found[0];
    assert!(!touch && (t-a).abs() <= 1e-6,"found at {t}, crossing at {a}");
}

/// **A trace's stretch cut a rounding from one of its own points is proved**: the sliver between is
/// shorter than a chord's direction can be read, and the stretch was said measured for it, however
/// finely it was cut. Each holds the trace sampled over it.
#[test]
fn a_trace_cut_a_rounding_from_its_own_point_is_proved() {
    // a pin of radius 1 across one of radius 2
    let ring: Vec<V> = (0..=48).map(|k| { let t = std::f64::consts::TAU*k as f64/48.; [(4.-t.cos()*t.cos()).sqrt(),t.cos(),t.sin()] }).collect();
    let tr = Traced::new(Surface::Cylinder(Frame::WORLD,2.),Surface::Cylinder(Frame::about([0.;3],[1.,0.,0.]),1.),ring,true);
    let at: Vec<f64> = (1..48).map(|j| tr.parameter_of(j)).collect();
    let c = Curve::Traced(Arc::new(tr));
    for j in at { for off in [1e-15,1e-14,2e-13,1e-12,1e-9] { for w in [[j-0.1,j+off],[j-off,j+0.1],[j-off,j+off],[j-0.1,j-off]] {
        let e = c.enclose([w]);
        assert!(e.proved,"{w:?}");
        for i in 0..=8 {
            let (p,d) = { let t = w[0]+(w[1]-w[0])*i as f64/8.; (c.point(t),c.tangent(t)) };
            for k in 0..3 {
                assert!(e.at[k].lo() <= p[k] && p[k] <= e.at[k].hi(),"{w:?}: {p:?} in {:?}",e.at);
                assert!(e.d[0][k].lo() <= d[k] && d[k] <= e.d[0][k].hi(),"{w:?}: {d:?} in {:?}",e.d[0]);
            }
        }
    } } }
}

/// **A rational spline smooth across a knot is enclosed as closely there as beside it**: an
/// ellipse's four quarters meet at knots as many times over as its degree, where its homogeneous
/// rates step and its own does not. A stretch across one is read quarter by quarter, its rate no
/// wider than twice the same stretch's within a quarter — it was as wide over a millionth as over a
/// tenth — as a curve and as the side of a cone's net on it.
#[test]
fn a_rational_splines_smooth_knot_is_enclosed_as_beside_it() {
    use cad_kernel::enclose::Enclosed;
    let c = crate::brep::ellipse_spline(3.,2.);
    let poles = c.poles.iter().map(|&[x,y,_]| vec![[x,y,0.],[1.5*x,1.5*y,4.]]).collect();
    let weights = c.weights.as_ref().unwrap().iter().map(|&w| vec![w,w]).collect();
    let net = cad_kernel::nurbs::Net::of(2,1,c.knots.clone(),vec![0.,0.,1.,1.],poles,Some(weights));
    let wide = |d: [cad_kernel::util::interval::Iv;3]| d.iter().map(|x| x.hi()-x.lo()).fold(0.,f64::max);
    for h in [1e-2,1e-4,1e-6] {
        for knot in [0.25,0.5,0.75] {
            let curve = |t: f64| wide(c.enclose([[t-h,t+h]]).d[0]);
            let side = |t: f64| wide(net.enclose([[t-h,t+h],[0.3,0.3+h]]).d[0]);
            for (what,at,beside) in [("curve",curve(knot),curve(knot-3.*h)),("net",side(knot),side(knot-3.*h))] {
                assert!(at < 2.*beside+1e-9,"{what} at {knot} ± {h}: {at:e} across, {beside:e} beside");
            }
        }
    }
}

/// **A point carried back over a stretch of a carry is boxed**, and closely (`enclose::carried_back`,
/// what a swept section's nearest point is sought by): every place of the stretch is in the box, a
/// slide's and a screw's, over a sliver and over several turns, and over a short stretch no side of
/// it runs farther past them than its bow, the square of its turn.
#[test]
fn a_point_carried_back_over_a_stretch_is_boxed() {
    use cad_kernel::enclose::{carried_back,middle_turn};
    let mut rng = Rng::new(1699);
    let mut any = |r: f64| -> V { std::array::from_fn(|_| rng.uniform(-r,r)) };
    for i in 0..400 {
        let (p,center,axis,delta) = (any(20.),any(5.),unit(any(1.)),any(8.));
        let [x,y,w] = any(1.);
        let (angle,advance) = (20.*x,6.*y);
        let v = { let a = 0.5*(w+1.); [a,a+if i%2 == 0 { 1e-3 } else { 1.-a }] };
        for carry in [Carry::Line {delta},Carry::Screw {center,axis,angle,advance}] {
            let bx = carried_back(&carry,v,middle_turn(&carry,v),p);
            let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
            for j in 0..=200 {
                let at = v[0]+(v[1]-v[0])*j as f64/200.;
                let q = match carry {
                    Carry::Line {delta} => std::array::from_fn(|k| p[k]-delta[k]*at),
                    Carry::Screw {center,axis,angle,advance} => Carry::Screw {center,axis,angle:-angle*at,advance:-advance*at}.at(p,1.),
                };
                for k in 0..3 {
                    assert!(bx[k][0] <= q[k] && q[k] <= bx[k][1],"{carry:?} over {v:?}: {q:?} out of {bx:?}");
                    (lo[k],hi[k]) = (lo[k].min(q[k]),hi[k].max(q[k]));
                }
            }
            if i%2 == 0 {
                let bow = 1e-9+100.*(1e-3*angle).powi(2);
                for k in 0..3 { assert!(lo[k]-bx[k][0] <= bow && bx[k][1]-hi[k] <= bow,"{carry:?} over {v:?}: {bx:?} about {lo:?} to {hi:?}") }
            }
        }
    }
}
