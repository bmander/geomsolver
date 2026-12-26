//! **A sweep's field finds every pass of its tool over a point** (`solid::field`, #585): a stretch
//! of roll is dropped only where the tool is proven not to reach the point over it, by the point's
//! chord (`SpatialField::along`).  It was searched about the lowest reading of each run of
//! stretches, and a corner that crossed the point between two readings, beside a shallower approach
//! in the same run, was missed: the field read material where the tool had cut.
use gcs_core::interval::Interval as I;
use gcs_core::motion::Family;
use gcs_core::solid::{MaterialField,SpatialField};
use gcs_core::{program,solve};

fn read(source: &str) -> program::Elaborated {
    let (mut p,errors) = crate::common::parse(source);
    assert!(errors.is_empty(),"{errors:?}");
    assert!(gcs_core::modules::link(&mut p,&mut gcs_core::library::resolve).is_empty());
    let mut e = program::elaborate(&p);
    assert!(e.ok(),"{:?}",e.diags);
    assert!(solve::solve(&mut e.sketch,Default::default()).success);
    e
}

/// #585's four-armed star, its arms 30 by 8, rolling through a blank of radius 40 over a whole
/// period of the pair.
fn star() -> program::Elaborated { star_of("Prism(plus, from: -10mm, to: 0mm)") }

/// `star`, its solid the word of `std.solids` given.
fn star_of(solid: &str) -> program::Elaborated {
    read(&"\
unit mm
use std
use std.place (vertical, coords)
use std.motion (turns)
use std.solids (cut)
use std.solids
in std.front {
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-50, 0))
  std.origin distance(-50mm, along: u) wc
  construction spindle := vertical line(wc, hint((-50, 10)))
  length(10mm) spindle
}
in std.top {
  repeat 4 as k {
    a := point hint((30 * cos(90deg * k) - 4 * sin(90deg * k), 30 * sin(90deg * k) + 4 * cos(90deg * k)))
    b := point hint((30 * cos(90deg * k) + 4 * sin(90deg * k), 30 * sin(90deg * k) - 4 * cos(90deg * k)))
    c := point hint((4 * cos(90deg * k + 45deg) * sqrt(2), 4 * sin(90deg * k + 45deg) * sqrt(2)))
    a coords(du: 30mm * cos(90deg * k) - 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) + 4mm * cos(90deg * k)) std.top
    b coords(du: 30mm * cos(90deg * k) + 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) - 4mm * cos(90deg * k)) std.top
    c coords(du: 4mm * sqrt(2) * cos(90deg * k - 45deg), dv: 4mm * sqrt(2) * sin(90deg * k - 45deg)) std.top
  }
  plus := face(c[0], b[0], a[0], c[1], b[1], a[1], c[2], b[2], a[2], c[3], b[3], a[3], -> close)
  wo := point
  wo coincident wc
  rim := circle(center: wo) hint(r: 40)
  radius(40mm) rim
}
star := solid(std.solids.STAR)
tool_turn := frame
tool_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
blank := solid(std.solids.Prism(face(rim), from: -8mm, to: -2mm))
space := solid({ p | some t in (0deg, 540deg): p in star at(under: tool_turn, seen_from: wheel_turn) t })
wheel := solid(blank)
space cut wheel
".replace("STAR",solid))
}

fn wheel(e: &program::Elaborated) -> MaterialField {
    MaterialField::read(&e.sketch,e.map.ent_named("wheel").unwrap().i(),1e-10).unwrap()
}

/// Where the point `(x, y)` of the wheel stands in the star, the roll at `t`.
fn in_star(x: f64,y: f64,t: f64) -> [f64;2] {
    let turned = |x: f64,y: f64,a: f64| { let (s,c) = a.sin_cos(); [c*x-s*y,s*x+c*y] };
    let w = turned(x+50.,y,-t*2./3.);
    turned(w[0]-50.,w[1],-t)
}

/// How deep in the star's section a point is, negative outside it: a plus of two bars.
fn depth([x,y]: [f64;2]) -> f64 {
    let bar = |a: f64,b: f64| (30.-a.abs()).min(4.-b.abs());
    bar(x,y).max(bar(y,x))
}

/// **A corner's brief pass is found**: each point is in the star at the roll given, by hand, and the
/// field read material there, up to 0.6 mm of it.
#[test]
fn a_corners_brief_pass_over_a_point_is_found() {
    let e = star();
    let f = wheel(&e);
    for (x,y,t,deep) in [(-40.29227892052535,32.68120702595601,55.710,0.0108),
        (-73.29563236382276,25.039978468617573,145.316,0.1660),(-56.81041692181098,-19.019297966850083,361.291,0.0106)] {
        let d = depth(in_star(x,y,f64::to_radians(t)));
        assert!((d-deep).abs() < 2e-4,"({x}, {y}) is {d} deep");
        let p = [x,y,-5.];
        // a value is proven to the hundred-thousandth of the tool's diagonal, 62 mm (`PROVEN`)
        assert!(f.side(p) > 0. && f.reading(p).value >= d-6.2e-4,"({x}, {y}): side {}, reading {}",f.side(p),f.reading(p).value);
    }
}

/// **The field and a count agree**: over points spread through the blank, none a pose of the star
/// holds is material, and none the star stays clear of by the count's own step is cut.
#[test]
fn no_point_the_star_holds_is_material() {
    let e = star();
    let f = wheel(&e);
    let (step,g) = (0.1f64.to_radians(),1.324717957244746f64);
    let points: Vec<[f64;2]> = (0..12000).map(|k| {
        let c = |m: i32| (0.5+k as f64/g.powi(m)).fract();
        let (r,a) = (39.99*c(1).sqrt(),std::f64::consts::TAU*c(2));
        [r*a.cos()-50.,r*a.sin()]
    }).collect();
    // the deepest the star holds each point, at poses `step` apart
    let held: Vec<f64> = gcs_core::par::map(&points,|&[x,y]| (0..=5400).map(|j| depth(in_star(x,y,j as f64*step))).fold(f64::NEG_INFINITY,f64::max));
    // a point moves through the star at no more than its distance from each axis by that turn
    let speed = |x: f64,y: f64| (x+50.).hypot(y)*2./3.+((x+50.).hypot(y)+50.);
    for (&[x,y],&d) in points.iter().zip(&held) {
        let s = f.side([x,y,-5.]);
        assert!(!(d > 1e-9 && s < 0.),"({x}, {y}): {d} mm inside the star, and material by {s}");
        assert!(!(d < -0.5*step*speed(x,y) && s > 0.),"({x}, {y}): clear of the star by {}, and cut",-d);
    }
}

/// The star drafted 8°, its section `z` down its arms `|z| tan 8°` narrower all round.
fn drafted_star() -> program::Elaborated { star_of("Drafted(plus, from: -10mm, to: 0mm, draft: 8deg)") }

/// How deep in the drafted star's section at `z` a point is, negative outside it.
fn drafted_depth([x,y]: [f64;2],z: f64) -> f64 {
    let d = z.abs()*8f64.to_radians().tan();
    let bar = |a: f64,b: f64| (30.-d-a.abs()).min(4.-d-b.abs());
    bar(x,y).max(bar(y,x))
}

/// **A drafted tool's brief pass is found too**: read by its sections, it was left at one search a
/// run of the roll, and the field read material, by up to a millimetre, where the star had cut. No
/// point a pose of it holds is material, at three depths, and none clear of it by the count's own
/// step is cut; and four points it was wrong at, by name.
#[test]
fn no_point_the_drafted_star_holds_is_material() {
    let e = drafted_star();
    let f = wheel(&e);
    let (step,g) = (0.1f64.to_radians(),1.324717957244746f64);
    let named = [[-27.9020,-25.8657,-5.2512],[-72.2028,25.6309,-4.9278],[-60.3506,-31.6413,-5.575],[-83.1746,-6.6453,-5.832]];
    let points: Vec<[f64;3]> = named.into_iter().chain((0..12000).map(|k| {
        let c = |m: i32| (0.5+k as f64/g.powi(m)).fract();
        let (r,a) = (39.99*c(1).sqrt(),std::f64::consts::TAU*c(2));
        [r*a.cos()-50.,r*a.sin(),[-3.,-5.,-7.][k%3]]
    })).collect();
    let held: Vec<f64> = gcs_core::par::map(&points,|&[x,y,z]| (0..=5400)
        .map(|j| drafted_depth(in_star(x,y,j as f64*step),z)).fold(f64::NEG_INFINITY,f64::max));
    let speed = |x: f64,y: f64| (x+50.).hypot(y)*2./3.+((x+50.).hypot(y)+50.);
    let mut wrong = Vec::new();
    for (k,(&p,&d)) in points.iter().zip(&held).enumerate() {
        let (s,v) = (f.side(p),f.reading(p).value);
        assert!(k >= named.len() || d > 1e-3,"{p:?} is {d} deep");
        // (a pass is found to the hundred-thousandth of the tool's diagonal: `PROVEN`)
        if d > 6.2e-4 && (s < 0. || v < 0.) { wrong.push((p,d,s,v)) }
        assert!(!(d < -0.5*step*speed(p[0],p[1]) && s > 0.),"{p:?}: clear of the star by {}, and cut",-d);
    }
    assert!(wrong.is_empty(),"{} points the star holds read material: {wrong:.4?}",wrong.len());
}

/// Draws in `[0, 1)`, xorshift's.
fn draws(mut x: u64) -> impl FnMut() -> f64 {
    move || { x ^= x << 13; x ^= x >> 7; x ^= x << 17; (x >> 11) as f64/(1u64 << 53) as f64 }
}

/// **What a tool is over a segment holds it there** (`SpatialField::along`): over random segments,
/// long and short, and between whole numbers, where the solids' axes and walls stand, no reading between the ends is outside the range; and a segment beside a wall is
/// cleared by its distance less the square of its length, not its length: the star's prism, a
/// drafted one, a pierced and grooved turning with arcs in its meridian, and their Booleans.
#[test]
fn a_tools_range_over_a_segment_holds_its_readings() {
    let e = read("\
unit mm
use std
use std.solids
in std.front {
  a := point
  b := point
  c := point
  d := point
  e := point
  g := point
  fix((0, -10)) a
  fix((8, -10)) b
  fix((12, -6)) c
  fix((12, 4)) d
  fix((5, 10)) e
  fix((0, 10)) g
  o := point
  fix((8, -6)) o
  q := point
  fix((12, 10)) q
  k1 := arc(center: o, start: b, end: c)
  l1 := line(a, b)
  l2 := line(c, d)
  l3 := line(d, e)
  l4 := line(e, g)
  ax := line(g, a)
}
turned := solid(std.solids.Revolution(face(l1, k1, l2, l3, l4, ax), about: ax))
in std.top {
  p0 := point
  p1 := point
  p2 := point
  p3 := point
  p4 := point
  p5 := point
  fix((-9, -7)) p0
  fix((9, -7)) p1
  fix((9, 2)) p2
  fix((1, 2)) p3
  fix((1, 8)) p4
  fix((-9, 8)) p5
  ell := face(p0, p1, p2, p3, p4, p5, -> close)
  s0 := point
  s1 := point
  s2 := point
  s3 := point
  sa := point
  sb := point
  fix((-5, -3)) s0
  fix((5, -3)) s1
  fix((5, 3)) s2
  fix((-5, 3)) s3
  fix((5, 0)) sa
  fix((-5, 0)) sb
  t0 := line(s0, s1)
  t1 := arc(center: sa, start: s1, end: s2)
  t2 := line(s2, s3)
  t3 := arc(center: sb, start: s3, end: s0)
  slot := face(t0, t1, t2, t3)
  d0 := point
  d1 := point
  dh := point
  dl := point
  fix((5, 0)) d0
  fix((-5, 0)) d1
  fix((0, 2)) dh
  fix((0, -2)) dl
  base := line(d1, d0)
  above := arc(center: dh, start: d0, end: d1)
  below := arc(center: dl, start: d0, end: d1)
  much := face(above, base)
  little := face(below, base)
  hc := point
  fix((-3, -1)) hc
  hole := circle(center: hc) hint(r: 3)
  radius(3) hole
}
bent := solid(std.solids.Prism(ell, from: -6mm, to: 5mm))
leant := solid(std.solids.Drafted(face(hole), from: 0mm, to: 9mm, draft: 6deg))
notched := solid(std.solids.Drafted(ell, from: 0mm, to: 9mm, draft: 6deg))
flared := solid(std.solids.Drafted(slot, from: -4mm, to: 9mm, draft: -5deg))
most := solid(std.solids.Drafted(much, from: -9mm, to: 9mm, draft: 7deg))
dome := solid(std.solids.Drafted(little, from: 0mm, to: 9mm, draft: 7deg))
pin := solid(std.solids.Prism(face(hole), from: -20mm, to: 20mm))
less := solid({ p | p in bent; p not in pin })
both := solid({ p | p in turned; p in bent })
either := solid({ p | p in turned or p in bent })
");
    let mut r = draws(7);
    for name in ["turned","bent","leant","notched","flared","most","dome","less","both","either"] {
        let f = SpatialField::read(&e.sketch,e.map.ent_named(name).unwrap().i(),1e-10).unwrap();
        let (mut worst,mut near) = (0f64,0);
        for k in 0..6000 {
            let a: [f64;3] = std::array::from_fn(|_| 30.*r()-15.);
            let long = 10f64.powf(-4.*r()+1.);
            let b: [f64;3] = std::array::from_fn(|i| a[i]+long*(2.*r()-1.));
            // every third one between whole numbers: through an axis, along a wall, into a corner
            let (a,b) = if k%3 == 0 { (a.map(f64::round),std::array::from_fn(|i| a[i].round()+(6.*r()-3.).round())) } else { (a,b) };
            // and every sixth through the turnings' axis, give or take the rounding
            let u = r();
            let (a,b) = if k%6 == 1 { let a = if k%4 == 1 { [a[0],0.,a[2]] } else { a }; (a,[-u*a[0],-u*a[1],b[2]]) } else { (a,b) };
            // a corner where an arc meets a side aslant moves along a curve as the depth changes, and is
            // bounded by how far it goes: such a tool is held to the square of the length at one depth
            let b = if k%2 == 0 && ["most","dome"].contains(&name) { [b[0],b[1],a[2]] } else { b };
            let level = a[2] == b[2] || !["most","dome"].contains(&name);
            let [lo,hi] = f.along(a,b);
            let read: Vec<f64> = (0..=40).map(|j| { let t = j as f64/40.; f.value(std::array::from_fn(|i| a[i]+t*(b[i]-a[i]))) }).collect();
            for &v in &read { assert!(lo-1e-9 <= v && v <= hi+1e-9,"{name} {k}: {v} outside [{lo}, {hi}] from {a:?} to {b:?}"); }
            // what the range gives up, against the square of the length it is over
            let least = read.iter().copied().fold(f64::INFINITY,f64::min);
            let l = gcs_core::space::distance(a,b);
            if least > 0.5 && l < 0.1 && level { near += 1; worst = worst.max((least-lo)/(l*l)); }
        }
        assert!(near > 200 && worst < 20.,"{name}: {near} short segments, {worst} of their length squared given up");
    }
}

/// **The motion's bound holds the point's path to its chord**: over stretches of the star's roll a
/// point stands off the chord of its path by no more than the bound's eighth by the width squared.
#[test]
fn a_points_path_keeps_to_its_chord() {
    let e = star();
    let i = e.map.ent_named("space").unwrap().i();
    let gcs_core::model::SolidDef::Swept {motion,..} = &e.sketch.solids[i].def else { panic!("space is a sweep") };
    let m = Family::read(&e.sketch,*motion as usize).unwrap();
    let whole = I::new(0.,3.*std::f64::consts::PI).unwrap();
    let mut r = draws(11);
    for _ in 0..400 {
        let p = [-90.+80.*r(),-40.+80.*r(),-5.];
        let bend = m.inverse_point_acceleration_bound(p,whole).unwrap();
        let h = 0.3*r();
        let t = r()*(3.*std::f64::consts::PI-h);
        let at = |t: f64| m.pose_at(t).unwrap().inverse().point(p);
        let (a,b) = (at(t),at(t+h));
        for j in 1..8 {
            let s = j as f64/8.;
            let off = gcs_core::space::distance(at(t+s*h),std::array::from_fn(|i| a[i]+s*(b[i]-a[i])));
            assert!(off <= 0.125*bend*h*h*(1.+1e-9)+1e-12,"{off} over {h}, the bound {bend}");
        }
    }
}

/// **A drum's slot is cut through on the plane of its axis** (`punch.sv`): the drum is pushed square
/// to its axis, so a point of that plane passes through the axis, where its radius folds and a
/// chord says nothing of it.  Read as though it bent no more there than its rounding, the slot was
/// solid along its middle.  It is a box, 8 by 4 through a plate 20 by 10 by 4.
#[test]
fn a_drums_slot_is_cut_through_on_the_plane_of_its_axis() {
    let e = read(include_str!("../../examples/solid_sweeps/punch.sv"));
    let f = MaterialField::read(&e.sketch,e.map.ent_named("plate").unwrap().i(),1e-10).unwrap();
    for i in 0..60 { for j in 0..15 { for k in 0..12 {
        let p = [0.17+i as f64*0.33,if j == 7 { 0. } else { -4.83+j as f64*0.69 },0.13+k as f64*0.34];
        let deep = (4.-(p[0]-10.).abs()).min(2.-p[1].abs());
        assert_eq!(f.side(p) > 0.,deep > 0.,"{p:?}, {deep} mm into the slot, reads {}",f.side(p));
        if deep > 0. { assert!(f.reading(p).value > 0.,"{p:?} reads {}",f.reading(p).value); }
    } } }
}
