//! **A sweep of a sweep** (#1548): the tool of a sweep may itself be swept material, so what a pin
//! moved along one way and then another takes away, or what the forearm of a two-jointed arm ever
//! stands in, is written as the one sweep over the other. The field reads the inner sweep whole —
//! its least over its own roll at every point asked, its interval search over every box — and a
//! reading knows the contact time of each.
use gcs_core::brep::export;
use gcs_core::fmath::Det;
use gcs_core::interval::{minimum::Options,Interval as I};
use gcs_core::solid::{FieldMesher,MaterialField,Query};
use gcs_core::{par,program,solve};
use std::f64::consts::PI;

fn read(source: &str) -> program::Elaborated {
    let (mut p,errors) = crate::common::parse(source);
    assert!(errors.is_empty(),"{errors:?}");
    assert!(gcs_core::modules::link(&mut p,&mut gcs_core::library::resolve).is_empty());
    let mut e = program::elaborate(&p);
    assert!(e.ok(),"{:?}",e.diags);
    assert!(solve::solve(&mut e.sketch,Default::default()).success);
    e
}

fn field(e: &program::Elaborated,name: &str) -> MaterialField {
    MaterialField::read(&e.sketch,e.map.ent_named(name).unwrap().i(),1e-10).unwrap()
}

/// A pin of radius 3 and 4 deep moved 40 along `x`, and that 20 along `y`.
const POCKET: &str = "\
unit mm
use std
use std.solids
use std.motion (slides)
in std.top {
  c := fix((0, 0)) point
  k := circle(center: c)
  radius(3) k
}
pin := solid(std.solids.Prism(face(k), from: 0mm, to: 4mm))
fx := frame
fix(origin == (0, 0, 0)) fx
fix(dir == (1, 0, 0)) fx.u
fix(dir == (0, 1, 0)) fx.v
fy := frame
fix(origin == (0, 0, 0)) fy
fix(dir == (1, 0, 0)) fy.u
fix(dir == (0, 1, 0)) fy.v
fx slides(360mm) std.x
fy slides(360mm) std.y
row := solid({ p | some t in (0deg, 40deg): p in pin at(under: fx) t })
pocket := solid({ p | some t in (0deg, 20deg): p in row at(under: fy) t })
";

/// The distance to the rectangle 40 by 20 less 3, and to the two caps: what the pocket's field is.
fn pocket(p: [f64;3]) -> f64 {
    let out = |x: f64,l: f64| (-x).max(x-l).max(0.);
    let side = out(p[0],40.).dhypot(out(p[1],20.))-3.;
    side.max(-p[2]).max(p[2]-4.)
}

const PLATE: &str = "\
use std.solids (cut, union)
in std.top {
  q0 := fix((-10, -10)) point
  q1 := fix((50, -10)) point
  q2 := fix((50, 30)) point
  q3 := fix((-10, 30)) point
  b0 := fix((10, -8)) point
  b1 := fix((14, -8)) point
  b2 := fix((14, 8)) point
  b3 := fix((10, 8)) point
}
part := solid(std.solids.Prism(face(q0, q1, q2, q3, -> close), from: -2mm, to: 4mm))
pocket cut part
tee := solid(row)
bar := solid(std.solids.Prism(face(b0, b1, b2, b3, -> close), from: 0mm, to: 4mm))
bar union tee
wide := solid({ p | some t in (0deg, 20deg): p in tee at(under: fy) t })
";

/// How far a point is inside a box, or outside it by a number no more than the distance.
fn inside(p: [f64;3],lo: [f64;3],hi: [f64;3]) -> f64 { (0..3).map(|k| (lo[k]-p[k]).max(p[k]-hi[k])).fold(f64::NEG_INFINITY,f64::max) }

fn somewhere(rng: &mut gcs_core::rng::Rng) -> [f64;3] { [rng.uniform(-14.,54.),rng.uniform(-14.,34.),rng.uniform(-4.,7.)] }

#[test]
fn a_pocket_cleared_along_two_axes_is_its_rounded_slab() {
    let e = read(POCKET);
    let f = field(&e,"pocket");
    let mut rng = gcs_core::rng::Rng::new(3);
    for _ in 0..1000 {
        let p = somewhere(&mut rng);
        let (r,want) = (f.query(p,&mut Query::at(p)),pocket(p));
        assert!((r.value-want).abs() <= 1e-9+1e-3*want.abs(),"{} for {want} at {p:?}",r.value);
        // a reading is of one operand, at a contact time in the outer roll
        assert!(r.time().is_some_and(|t| (-1e-12..=PI/9.+1e-12).contains(&t)),"{r:?}");
        assert_eq!(f.query(p,&mut Query::sign()).value < 0.,want < 0.,"{p:?}");
    }
}

/// **The inner sweep is a tool as any body is**: cut from a plate by the sweep of it, and one term
/// of a body itself swept.
#[test]
fn a_sweep_of_a_sweep_cuts_and_a_body_with_a_sweep_in_it_is_swept() {
    let e = read(&format!("{POCKET}{PLATE}"));
    let (part,wide) = (field(&e,"part"),field(&e,"wide"));
    let mut rng = gcs_core::rng::Rng::new(7);
    for _ in 0..1000 {
        let p = somewhere(&mut rng);
        let left = inside(p,[-10.,-10.,-2.],[50.,30.,4.]).max(-pocket(p));
        assert_eq!(part.query(p,&mut Query::sign()).value < 0.,left < 0.,"{p:?}");
        let tee = pocket(p).min(inside(p,[10.,-8.,0.],[14.,28.,4.]));
        assert_eq!(wide.query(p,&mut Query::sign()).value < 0.,tee < 0.,"{p:?}");
    }
}

/// **Over a box, both sweeps are enclosed and neither sampled**: the field at every point of the box
/// is within what is said, however soon the search is made to stop.
#[test]
fn a_box_is_enclosed_through_both_sweeps() {
    let e = read(POCKET);
    let f = field(&e,"pocket");
    let mut v = f.evaluator(256);
    let mut rng = gcs_core::rng::Rng::new(5);
    for budget in [8,64,512] {
        for _ in 0..12 {
            let (lo,w) = (somewhere(&mut rng),rng.uniform(0.,1.));
            let b = v.bounds(lo.map(|x| I::new(x,x+w).unwrap()),Options {value_tolerance:1e-2+w,max_evaluations:budget})
                .unwrap().value.bounds();
            for _ in 0..50 {
                let x = pocket(lo.map(|x| x+rng.uniform(0.,w)));
                assert!(b[0] <= x && x <= b[1],"{b:?} {x} at {budget}");
            }
            assert!(budget < 512 || b[1]-b[0] < 4.*w+0.1,"{b:?} over {w}");
        }
    }
}

/// An arm of two joints: a forearm 50 by 10 turned 60 either way about its elbow, 60 from the
/// shoulder it is carried a quarter turn about.
const ARM: &str = "\
unit mm
use std
use std.solids
use std.motion (turns)
// an arm of two joints: the forearm swept over the elbow, and that over the shoulder
in std.top {
  o := fix((0, 0)) point
  k := fix((60, 0)) point
}
sh := frame
fix(origin == (0, 0, 0)) sh
fix(dir == (1, 0, 0)) sh.u
fix(dir == (0, 1, 0)) sh.v
el := frame
fix(origin == (60, 0, 0)) el
fix(dir == (1, 0, 0)) el.u
fix(dir == (0, 1, 0)) el.v
in std.top {
  p0 := fix((55, -5)) point
  p1 := fix((105, -5)) point
  p2 := fix((105, 5)) point
  p3 := fix((55, 5)) point
  sec := face(p0, p1, p2, p3, -> close)
}
sh turns(1) std.z
ax := axis hint(dir: (0, 0, 1))
ax parallel(sense: same) std.z
k coincident ax
el turns(1) ax
fore := solid(std.solids.Prism(sec, from: 0mm, to: 4mm))
inner := solid({ p | some t in (-60deg, 60deg): p in fore at(under: el) t })
both := solid({ p | some t in (0deg, 90deg): p in inner at(under: sh) t })
";


/// The forearm as the greatest of its six half-spaces, where the shoulder stands at `t` and the elbow at `u`.
fn forearm(p: [f64;3],t: f64,u: f64) -> f64 {
    let turned = |x: f64,y: f64,a: f64| (a.dcos()*x+a.dsin()*y,a.dcos()*y-a.dsin()*x);
    let (x,y) = turned(p[0],p[1],t);
    let (x,y) = turned(x-60.,y,u);
    let (dx,dy) = ((-5.-x).max(x-45.),y.abs()-5.);
    dx.max(dy).max(-p[2]).max(p[2]-4.)
}

/// The least of `f` over `[a, b]`: read at `n` steps, and the lowest few of the dips closed in on.
fn least(f: &dyn Fn(f64) -> f64,a: f64,b: f64,n: usize) -> f64 {
    let at = |k: usize| a+(b-a)*k as f64/n as f64;
    let read: Vec<f64> = (0..=n).map(|k| f(at(k))).collect();
    let mut dips: Vec<usize> = (0..=n).filter(|&k| (k == 0 || read[k-1] >= read[k]) && (k == n || read[k+1] >= read[k])).collect();
    dips.sort_by(|&i,&j| read[i].total_cmp(&read[j]));
    dips.iter().take(4).map(|&k| {
        let (mut lo,mut hi) = (at(k.saturating_sub(1)),at((k+1).min(n)));
        let mut best = read[k];
        for _ in 0..50 {
            let (x,y) = (lo+(hi-lo)*0.382,lo+(hi-lo)*0.618);
            let (fx,fy) = (f(x),f(y));
            best = best.min(fx).min(fy);
            if fx < fy { hi = y } else { lo = x }
        }
        best
    }).fold(f64::INFINITY,f64::min)
}

/// The least of `forearm` over both rolls, sharing no code with the field.
fn reached(p: [f64;3]) -> f64 {
    least(&|t| least(&|u| forearm(p,t,u),-PI/3.,PI/3.,120),0.,PI/2.,90)
}

/// **What a two-jointed arm reaches is what its poses do**: nothing a pose stands in is outside the
/// solid, and nothing of the solid is out of every pose's reach.
#[test]
fn an_arms_reach_is_its_poses_both_ways() {
    let e = read(ARM);
    let f = field(&e,"both");
    let mut rng = gcs_core::rng::Rng::new(11);
    // a point of the forearm at a pose
    for _ in 0..1500 {
        let (t,u) = (rng.uniform(0.,PI/2.),rng.uniform(-PI/3.,PI/3.));
        let (x,y) = (rng.uniform(-5.,45.),rng.uniform(-5.,5.));
        let (x,y) = (60.+u.dcos()*x-u.dsin()*y,u.dsin()*x+u.dcos()*y);
        let p = [t.dcos()*x-t.dsin()*y,t.dsin()*x+t.dcos()*y,rng.uniform(0.,4.)];
        let v = f.query(p,&mut Query::at(p)).value;
        assert!(v <= forearm(p,t,u)+1e-9,"{v} at {p:?}, posed {t} {u}");
    }
    // and any point, in the solid or out of it
    let points: Vec<[f64;3]> = (0..600).map(|_| [rng.uniform(-50.,112.),rng.uniform(-50.,112.),rng.uniform(0.5,3.5)]).collect();
    let wrong: Vec<String> = par::map(&points,|&p| {
        let (v,want) = (f.query(p,&mut Query::at(p)).value,reached(p));
        ((v-want).abs() > 1e-6+2e-3*want.abs()).then(|| format!("{v} for {want} at {p:?}"))
    }).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{} of 600: {wrong:#?}",wrong.len());
}

/// The solid as the field mesher draws it, whole: its volume.
fn drawn(e: &program::Elaborated,name: &str,fineness: f64) -> f64 {
    let s = FieldMesher::with_fineness(&e.sketch,e.map.ent_named(name).unwrap().i(),fineness).unwrap().finish().unwrap();
    let mut sides = std::collections::BTreeMap::new();
    for t in &s.triangles { for k in 0..3 { *sides.entry((t[k],t[(k+1)%3])).or_insert(0) += 1; } }
    let open = sides.iter().filter(|(&(a,b),&n)| n != 1 || sides.get(&(b,a)) != Some(&1)).count();
    assert!(!s.provisional && open == 0,"{open} open");
    s.triangles.iter().map(|t| {
        let [a,b,c] = t.map(|i| s.vertices[i as usize]);
        (a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6.
    }).sum()
}

/// 4 deep, 40 by 20, a radius of 3 round it.
fn pocket_volume() -> f64 { 4.*(40.*20.+2.*3.*(40.+20.)+PI*9.) }

/// **Its rims are found**, each reading naming a face at both contact times: were they not, the
/// corners would be cut off and the volume short by far more.
#[test]
fn a_pocket_is_drawn_coarsely_to_its_closed_form() {
    let (v,exact) = (drawn(&read(POCKET),"pocket",0.25),pocket_volume());
    assert!((v-exact).abs() < 5e-3*exact,"{v} for {exact}");
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a sweep of a sweep drawn finely")]
fn a_pocket_is_drawn_to_its_closed_form() {
    let (v,exact) = (drawn(&read(POCKET),"pocket",1.),pocket_volume());
    assert!((v-exact).abs() < 1e-3*exact,"{v} for {exact}");
}

/// **An inner sweep is searched for its value alone** (`RollSearch::tool`), and what that settles
/// sooner moves no reading of a sweep that is no other's tool: these are the bits read before it did.
/// A nested one is within its accuracy, and the point's alone, whatever was read before it.
#[test]
fn a_tools_search_moves_no_lone_sweep() {
    let e = read(POCKET);
    let (row,nested) = (field(&e,"row"),field(&e,"pocket"));
    let points: Vec<[f64;3]> = (0..40).map(|k| {
        let k = k as f64;
        [-5.+(k*17.3)%50.,-5.+(k*7.7)%30.,-1.+(k*1.37)%6.]
    }).collect();
    // (over `reading`'s value and gradient, FNV)
    const LONE: u64 = 0xf7f2_80ba_7c14_8b21;
    let bits = points.iter().map(|&p| row.reading(p)).fold(0xcbf29ce484222325u64,|h,r| {
        [r.value,r.gradient[0],r.gradient[1],r.gradient[2]].iter().fold(h,|h,x| (h^x.to_bits()).wrapping_mul(0x100000001b3))
    });
    assert_eq!(bits,LONE,"{bits:#x}");
    // `Query::at`: a ten-billionth of the point's size, or a thousandth of the value
    let before: Vec<u64> = points.iter().map(|&p| {
        let (value,want) = (nested.reading(p).value,pocket(p));
        assert!((value-want).abs() <= 1e-9+1e-3*want.abs().max(value.abs()),"{value} for {want} at {p:?}");
        value.to_bits()
    }).collect();
    let fresh = field(&e,"pocket");
    let after: Vec<u64> = points.iter().rev().map(|&p| fresh.reading(p).value.to_bits()).collect();
    assert!(before.iter().eq(after.iter().rev()));
}

/// **A number resting on a search not proven says so**: the outer roll of a sweep of a sweep is, and
/// the inner alone, a prism's, is proven.
#[test]
fn a_volume_off_a_search_not_proven_says_so() {
    let e = read(&format!("{POCKET}{PLATE}"));
    let of = |name: &str| gcs_core::solid::unproven_sweep(&e.sketch,e.map.ent_named(name).unwrap().i())
        .map(|i| e.sketch.solid_name(i).to_string());
    assert_eq!((of("row"),of("tee")),(None,None));
    assert_eq!((of("pocket").as_deref(),of("part").as_deref()),(Some("pocket"),Some("pocket")));
}

/// Solid `name` built exactly, its boundary checked: its faces and volume.
fn built(e: &program::Elaborated,name: &str) -> (usize,f64) {
    let i = e.map.ent_named(name).unwrap().i();
    let b = crate::common::saying(|say| export::exact(&e.sketch,i,None,None,say)).0.unwrap_or_else(|r| panic!("`{name}`: {}",r.message));
    b.solid.check(1e-8*b.solid.size()).unwrap_or_else(|k| panic!("`{name}`: {}",k.msg));
    (b.solid.faces().len(),gcs_core::brep::props::volume(&b.solid))
}

/// **A sweep of a sweep is built exactly**, its tool the inner sweep's own solid: the pocket to its
/// closed form, and the plate it is cut from, 60 by 40 by 6, less it.
#[test]
fn a_sweep_of_a_sweep_is_built_to_its_closed_form() {
    let e = read(&format!("{POCKET}{PLATE}"));
    let near = |got: f64,want: f64| assert!((got-want).abs() < 1e-9*want,"{got} against {want}");
    near(built(&e,"pocket").1,pocket_volume());
    near(built(&e,"part").1,60.*40.*6.-pocket_volume());
}

/// **What the arm reaches, built exactly**, is its poses' reach: on each circle about the shoulder
/// the stretches the inner sweep stands on, each run on by the shoulder's quarter turn, summed over
/// the circles with no code of the kernel's (the forearm's poses are read off `forearm`, at the
/// elbow's angle nearest the point's own, or either end).
#[test]
fn an_arms_reach_is_built_exactly() {
    let e = read(ARM);
    let (faces,volume) = built(&e,"both");
    assert_eq!(faces,20);
    // within the bar turned `t` about the elbow: `p` turned back is within 55..105 by -5..5
    let inner = |x: f64,y: f64| {
        let (u,rho,phi) = (x-60.,(x-60.).dhypot(y),y.datan2(x-60.));
        let at = |t: f64| { let (s,c) = t.dsin_cos(); let (a,b) = (c*u+s*y,c*y-s*u); a >= -5. && a <= 45. && b.abs() <= 5. };
        // the turns that lay the point on the bar's middle, on a side or on an end, and the ends
        let side = (5./rho.max(5.)).dasin();
        let end = |d: f64| if rho > d { (d/rho).dacos() } else { 0. };
        let most = PI/3.;
        [0.,side,-side,end(45.),-end(45.),PI-end(5.),end(5.)-PI,PI-side,side-PI].iter().flat_map(|a| [phi-a,phi-a-2.*PI,phi-a+2.*PI])
            .map(|t| t*(1.-1e-12)).chain([most,-most]).any(|t| t.abs() <= most && at(t))
    };
    let (rings,steps) = (1000,20000);
    let area: f64 = par::indices(rings,|k| {
        let (r,w) = ((k as f64+0.5)*106./rings as f64,2.*PI/steps as f64);
        let on: Vec<bool> = (0..steps).map(|j| { let (s,c) = ((j as f64+0.5)*w).dsin_cos(); inner(r*c,r*s) }).collect();
        // a step is held where one no more than a quarter turn behind it is on
        let mut since = steps;
        let mut held = 0;
        for j in 0..2*steps {
            since = if on[j%steps] { 0 } else { since+1 };
            if j >= steps && since <= steps/4 { held += 1 }
        }
        r*held as f64*w*106./rings as f64
    }).into_iter().sum();
    assert!((volume-4.*area).abs() < 1e-3*volume,"{volume} against {}",4.*area);
}

/// A body with a sweep among its terms is no tool the exact kernel sweeps yet, and is refused by name.
#[test]
fn an_exact_sweep_of_a_body_with_a_sweep_in_it_is_refused_by_name() {
    let e = read(&format!("{POCKET}{PLATE}"));
    let i = e.map.ent_named("wide").unwrap().i();
    let said = match crate::common::saying(|say| export::exact(&e.sketch,i,None,None,say)).0 {
        Ok(_) => panic!("`wide` built"),
        Err(e) => e.message,
    };
    assert!(said.contains("`wide` sweeps `tee`, a body with a sweep in it"),"{said}");
}
