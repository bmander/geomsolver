//! **A motion read off a followed drawing** (#398 F): a frame with no joint of its own, placed on
//! geometry the drawing moves as a declared parameter runs — a four-bar's coupler, `std.Turned(b,
//! c)` — is read over that parameter as a motion (`MotionDef::Followed`, `motion::Track`): the
//! frame where the march stands it, fitted between stations.  So a sweep, a placement and an
//! envelope read it as they read a joint.  The gate: a ball on the coupler swept along the coupler
//! curve against the closed form, the envelope of a circle the coupler carries against its own,
//! and a spatial linkage's trace against its closed form.

use gcs_core::interval::minimum::{Options, Status};
use gcs_core::interval::Interval as I;
use gcs_core::model::{EntKind, SolidDef};
use gcs_core::motion::Family;
use gcs_core::program::Elaborated;
use gcs_core::solid::MaterialField;

use crate::common::text::solved;

/// The four-bar of `mechanisms/four_bar.sv`: ground `a`–`d`, crank `a`–`b` driven by `t`,
/// coupler `b`–`c`, rocker `d`–`c`.
const G: f64 = 40.0;
const R: f64 = 10.0;
const L: f64 = 35.0;
const K: f64 = 25.0;

/// The four-bar with a frame on its coupler, `coupler.axes` (its origin at `b`, `u` toward `c`),
/// and a unit ball centred on the coupler's midpoint `m`; `extra` adds statements.
fn four_bar(extra: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (vertical)\nuse std.solids (cut)\nparam t: Angle over (0deg, 360deg)\n\
        in std.front {{\n\
        \x20 a := point\n  d := point\n  b := point hint(({R}, 0))\n  c := point hint(({G}, {K}))\n\
        \x20 fix((0, 0)) a\n  fix(({G}, 0)) d\n\
        \x20 ground := line(a, d)\n  crank := line(a, b)\n  coupler_bar := line(b, c)\n\
        \x20 rocker := line(d, c)\n\
        \x20 length({R}) crank\n  length({L}) coupler_bar\n  length({K}) rocker\n\
        \x20 ground angle(t) crank\n\
        \x20 m := point\n  m midpoint coupler_bar\n\
        \x20 bottom := point hint((22, 11))\n  top := point hint((22, 13))\n\
        \x20 diameter := line(bottom, top)\n  vertical diameter\n\
        \x20 m midpoint diameter\n\
        \x20 meridian := arc(center: m, start: bottom, end: top)\n  radius(1mm) meridian\n\
        }}\n\
        coupler := std.Turned(b, c) in std.front\n\
        ball := solid(std.solids.Revolution(face(meridian, diameter), about: diameter))\n{extra}")
}

/// The crank pin and the rocker pin at the crank's angle `t` (degrees), the coupler above the
/// ground (the branch the seed of `c` picks).
fn pins(t: f64) -> ([f64; 2], [f64; 2]) {
    let (b, c) = (|| {
        let (s, co) = t.to_radians().sin_cos();
        let b = (R * co, R * s);
        let c = crate::continuation::closed_c(G, R, L, K, t, 1.0)?;
        Some((b, c))
    })().expect("a crank-rocker closes everywhere");
    ([b.0, b.1], [c.0, c.1])
}

/// The coupler's midpoint at `t`, in the world (the front view's `u` is `x`, its `v` is `z`).
fn midpoint(t: f64) -> [f64; 3] {
    let (b, c) = pins(t);
    [(b[0] + c[0]) / 2.0, 0.0, (b[1] + c[1]) / 2.0]
}

/// The motion the solid `name` is swept under.
fn swept(e: &Elaborated, name: &str) -> Family {
    let i = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i();
    let SolidDef::Swept { motion, .. } = e.sketch.solids[i].def else { panic!("not swept") };
    Family::read(&e.sketch, motion as usize).expect("the coupler's motion reads")
}

fn point(e: &Elaborated, n: &str) -> [f64; 3] {
    let p = e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`"));
    assert_eq!(p.kind, EntKind::Point);
    e.sketch.world_point(p.i())
}

#[test]
fn a_frame_on_a_coupler_is_carried_where_the_coupler_goes() {
    let e = solved(&four_bar("groove := solid({ p | some t: p in ball at(under: coupler.axes) t })\n"));
    let family = swept(&e, "groove");
    // the midpoint where it is drawn, at `t = 0`, carried to where the coupler puts it
    let m0 = point(&e, "m");
    let want0 = midpoint(0.0);
    assert!((0..3).all(|k| (m0[k] - want0[k]).abs() < 1e-9), "{m0:?} against {want0:?}");
    let mut worst = 0.0_f64;
    let mut worst_rate = 0.0_f64;
    for j in 0..=720 {
        let t = 0.5 * j as f64;
        let m = family.at(t.to_radians()).unwrap();
        let p = m.point(m0);
        let want = midpoint(t);
        worst = worst.max((0..3).map(|k| (p[k] - want[k]).abs()).fold(0.0, f64::max));
        // its rate a radian of the crank, against a difference of the closed form
        let h = 1e-4_f64;
        let (fwd, back) = (midpoint(t + h.to_degrees()), midpoint(t - h.to_degrees()));
        let v = m.velocity(m0);
        worst_rate = worst_rate.max((0..3).map(|k| (v[k] - (fwd[k] - back[k]) / (2.0 * h)).abs())
            .fold(0.0, f64::max));
        // the pose alone agrees with the pose and its rate
        let q = family.pose_at(t.to_radians()).unwrap().point(m0);
        assert!((0..3).all(|k| (q[k] - p[k]).abs() < 1e-12), "at {t}: {q:?} against {p:?}");
        // and the coupler's direction turns as the coupler does
        let (b, c) = pins(t);
        let (b0, c0) = pins(0.0);
        let dir = |b: [f64; 2], c: [f64; 2]| {
            let (x, z) = (c[0] - b[0], c[1] - b[1]);
            let n = x.hypot(z);
            [x / n, 0.0, z / n]
        };
        let turned = m.vector(dir(b0, c0));
        let want = dir(b, c);
        assert!((0..3).all(|k| (turned[k] - want[k]).abs() < 1e-8), "at {t}: {turned:?}");
    }
    assert!(worst < 1e-8, "{worst}");
    assert!(worst_rate < 1e-5, "{worst_rate}");
    // a frame the drawing moves is no constant twist
    assert!(family.screw().is_none() && family.turning().is_none());
    assert!(family.instantaneous().is_err());
}

#[test]
fn a_coupler_frames_bounds_enclose_its_poses_and_its_speed() {
    let e = solved(&four_bar("groove := solid({ p | some t: p in ball at(under: coupler.axes) t })\n"));
    let family = swept(&e, "groove");
    let m0 = point(&e, "m");
    let boxed = m0.map(|v| I::point(v).unwrap());
    for k in 0..24 {
        let [a, b] = [k, k + 1].map(|j| (15.0 * j as f64).to_radians());
        let span = I::new(a, b).unwrap();
        let bounds = family.bounds(span).unwrap();
        let enclosed = bounds.point(boxed).unwrap();
        let speed = family.inverse_point_speed_bound_over(boxed, span).unwrap();
        for j in 0..=40 {
            let theta = a + (b - a) * j as f64 / 40.0;
            let p = family.at(theta).unwrap().point(m0);
            assert!((0..3).all(|i| enclosed[i].contains(p[i])), "{p:?} outside {enclosed:?}");
            let inverse = |th: f64| family.at(th).unwrap().inverse().point(m0);
            let h = 1e-6;
            let (p1, p0) = (inverse((theta + h).min(b)), inverse((theta - h).max(a)));
            let dt = (theta + h).min(b) - (theta - h).max(a);
            let v = ((0..3).map(|i| (p1[i] - p0[i]).powi(2)).sum::<f64>()).sqrt() / dt;
            assert!(v <= speed * (1.0 + 1e-6), "speed {v} past the bound {speed}");
        }
    }
    // past what the march reached, nothing is claimed
    assert!(family.at(361f64.to_radians()).is_err());
}

/// The bounds a swept field's distance from solid `name`'s material at `p` is found within.
fn material(e: &Elaborated, name: &str, p: [f64; 3]) -> [f64; 2] {
    let i = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i();
    let mut query = MaterialField::read(&e.sketch, i, 1e-10).unwrap().evaluator(256);
    let answer = query.bounds(p.map(|v| I::point(v).unwrap()),
        Options { value_tolerance: 1e-6, max_evaluations: 200_000 }).unwrap();
    assert!(answer.sweeps.iter().all(|s| s.minimum.status == Status::Converged));
    answer.value.bounds()
}

/// How far `p` stands from the coupler curve `midpoint` runs on: the nearest of a fine grid of
/// the closed form, refined by halving steps either side.
fn from_coupler_curve(p: [f64; 3]) -> f64 {
    let d = |t: f64| {
        let c = midpoint(t);
        (0..3).map(|k| (p[k] - c[k]).powi(2)).sum::<f64>().sqrt()
    };
    let mut t = (0..36000).map(|k| k as f64 / 100.0).min_by(|a, b| d(*a).total_cmp(&d(*b)))
        .unwrap();
    let mut h = 0.01;
    while h > 1e-9 {
        for s in [t - h, t + h] {
            if d(s) < d(t) {
                t = s;
            }
        }
        h *= 0.5;
    }
    d(t)
}

#[test]
fn a_ball_on_a_coupler_sweeps_the_tube_about_its_coupler_curve() {
    // a plate in the front view, the groove the ball sweeps cut from it
    let blank = "in std.front {\n  p1 := point\n  p2 := point\n  p3 := point\n  p4 := point\n  \
        fix((-20, -20)) p1\n  fix((60, -20)) p2\n  fix((60, 50)) p3\n  fix((-20, 50)) p4\n  \
        rim := line(p1, p2) -> line(p2, p3) -> line(p3, p4) -> line(p4, p1) -> close\n}\n\
        plate := solid(std.solids.Prism(face(rim), from: -3mm, to: 3mm))\n\
        groove := solid({ p | some t: p in ball at(under: coupler.axes) t })\n\
        groove cut plate\n";
    let e = solved(&four_bar(blank));
    // in the front view's (u, v), off it by `y`: on the curve, beside it, inside and outside it
    let near: Vec<[f64; 3]> = [0.0, 100.0, 200.0, 300.0].iter().flat_map(|&t| {
        let c = midpoint(t);
        [[c[0], 0.0, c[2]], [c[0] + 0.6, 0.3, c[2] - 0.2], [c[0] - 1.5, 0.0, c[2] + 0.4]]
    }).collect();
    let far = [[20.0, 0.0, 0.0], [5.0, 0.4, 30.0], [45.0, -0.5, 40.0]];
    for &p in near.iter().chain(&far) {
        let [lo, hi] = material(&e, "groove", p);
        let want = from_coupler_curve(p) - 1.0;
        assert!(lo - 1e-6 <= want && want <= hi + 1e-6, "at {p:?}: [{lo}, {hi}] against {want}");
        // the plate keeps what the groove does not reach, and loses what it does
        let [lo, hi] = material(&e, "plate", p);
        if want < -1e-3 {
            assert!(lo > 0.0, "at {p:?} the groove cuts: [{lo}, {hi}]");
        } else if want > 1e-3 {
            assert!(hi < 0.0, "at {p:?} the plate stands: [{lo}, {hi}]");
        }
    }
}

/// **`mechanisms/coupler_mill.sv`**: a ball of 1.5 on the same coupler, its middle on the plate's
/// face, mills the coupler curve round the turn.  At a point of the plate the groove takes what
/// stands within the ball's radius of the closed form's curve and the plate keeps the rest; and the
/// curve runs clear of the plate's edges, so the groove is whole.
#[test]
fn a_ball_on_a_coupler_mills_its_curve_into_a_plate() {
    let e = solved(include_str!("../../examples/mechanisms/coupler_mill.sv"));
    let r = 1.5;
    // the plate stands behind the page: the front view's normal is the world's `-y`
    for t in [0.0, 70.0, 140.0, 210.0, 280.0] {
        let c = midpoint(t);
        assert!(c[0] - r > 0.0 && c[0] + r < 40.0 && c[2] - r > -10.0 && c[2] + r < 30.0, "{c:?}");
        for (depth, off) in [(0.2, 0.0), (1.4, 0.0), (1.6, 0.0), (0.5, 1.0), (3.9, 0.0)] {
            let p = [c[0] + off, depth, c[2]];
            let want = from_coupler_curve(p) - r;
            let [lo, hi] = material(&e, "plate", p);
            match want < 0.0 {
                true => assert!(lo > 0.0, "at {p:?} the groove cuts: [{lo}, {hi}]"),
                false => assert!(hi < 0.0, "at {p:?} the plate stands: [{lo}, {hi}]"),
            }
        }
    }
    let [lo, _] = material(&e, "plate", [20.0, -0.5, -5.0]);
    assert!(lo > 0.0, "the plate stands proud of the page");
}

/// **The groove a crank's whole turn mills is a ring, built exactly** (#1752): the coupler's curve
/// ends where it began, so the ball's tube along it closes on itself with no end, and the plate it
/// is cut from is written as STEP and STL and agrees with its field. The curve lies in the plate's
/// face, so the plate loses half the tube: `π r² L / 2`, `L` the curve's length integrated here off
/// the linkage's closed form. Over less than the turn the groove has its two ends again.
#[test]
fn a_coupler_curves_groove_closes_on_itself() {
    let text = include_str!("../../examples/mechanisms/coupler_mill.sv");
    // the chords' length of n of them, its error in 1/n² taken off by the half as many
    let length = |turn: f64| {
        let chords = |n: usize| (0..n).map(|i| {
            let (a, b) = (midpoint(turn * i as f64 / n as f64), midpoint(turn * (i + 1) as f64 / n as f64));
            (0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt()
        }).sum::<f64>();
        let (coarse, fine) = (chords(20_000), chords(40_000));
        fine + (fine - coarse) / 3.0
    };
    let (r, plate) = (1.5_f64, 40.0 * 40.0 * 4.0);
    let half = |l: f64| std::f64::consts::PI * r * r * l / 2.0;
    let (volume, kinds) = crate::ball_paths::held(&solved(text), "plate");
    assert!(!kinds.contains(&"sphere"), "a ring has no ends: {kinds:?}");
    crate::turns_and_slides::near(volume, plate - half(length(360.0)), 1e-9);
    let (volume, kinds) = crate::ball_paths::held(&solved(&text.replace("over (0deg, 360deg)", "over (0deg, 200deg)")), "plate");
    assert!(kinds.contains(&"sphere"), "less than the turn has two ends: {kinds:?}");
    crate::turns_and_slides::near(volume, plate - half(length(200.0)) - 2.0 / 3.0 * std::f64::consts::PI * r.powi(3), 1e-9);
}

/// The coupler's instant centre at `t`: where the crank's line meets the rocker's.
fn instant_centre(t: f64) -> [f64; 2] {
    let (b, c) = pins(t);
    // a + s b = d + r (c − d)
    let (ux, uy) = (b[0], b[1]);
    let (vx, vy) = (c[0] - G, c[1]);
    let den = ux * vy - uy * vx;
    let s = (G * vy) / den;
    [s * ux, s * uy]
}

#[test]
fn the_envelope_of_a_circle_a_coupler_carries_is_its_closed_form() {
    let r = 3.0;
    let e = solved(&four_bar(&format!("in std.front {{\n  roller := circle(center: m)\n  \
        radius({r}mm) roller\n}}\nprofile := envelope(roller over t, under: coupler.axes)\n")));
    assert!(e.ok(), "{:?}", e.diags);
    let i = e.map.ent_named("profile").expect("the envelope is a curve").i();
    let (mut worst, mut worst_side) = (0.0_f64, 0.0_f64);
    for j in 0..=720 {
        let t = 0.5 * j as f64;
        let (x, z) = e.sketch.curve_point(i, t);
        // the roller cuts where it touches the curve its centre runs on: `r` from the centre,
        // square to the centre's velocity
        let m = midpoint(t);
        let h = 1e-4_f64;
        let (fwd, back) = (midpoint(t + h.to_degrees()), midpoint(t - h.to_degrees()));
        let v = [fwd[0] - back[0], fwd[2] - back[2]];
        let (m, off) = ([m[0], m[2]], [x - m[0], z - m[2]]);
        let along = (off[0] * v[0] + off[1] * v[1]) / v[0].hypot(v[1]);
        worst = worst.max((off[0].hypot(off[1]) - r).abs()).max(along.abs());
        // and on the near side of the instant centre, wherever that is a place
        let ic = instant_centre(t);
        let toward = [ic[0] - m[0], ic[1] - m[1]];
        let n = toward[0].hypot(toward[1]);
        if n < 1e3 {
            let want = [m[0] + r * toward[0] / n, m[1] + r * toward[1] / n];
            worst_side = worst_side.max((x - want[0]).hypot(z - want[1]));
        }
    }
    assert!(worst_side < 1e-6, "{worst_side}");
    assert!(worst < 1e-6, "{worst}");
    // drawn as a polyline round the whole turn
    let poly = e.sketch.curve_polyline(i);
    assert!(poly.len() > 100, "{}", poly.len());
}

#[test]
fn a_frame_the_drawing_moves_refuses_what_it_cannot_mean() {
    let said = |extra: &str| crate::common::lenient::read(&four_bar(extra)).1;
    // the solve holds no relation to a profile read off the march
    let s = said("in std.front {\n  roller := circle(center: m)\n  radius(3mm) roller\n}\n\
        profile := envelope(roller over t, under: coupler.axes)\n\
        in std.front {\n  p := point hint((30, 20))\n  p coincident profile\n}\n");
    assert!(s.len() == 1 && s[0].contains("reads no march"), "{s:?}");
    // a reading over an interval of the roll that names no parameter finds the frame at rest
    let s = said("q := solid({ p | some r in (0deg, 90deg): p in ball at(under: coupler.axes) r })\n");
    assert!(s.len() == 1 && s[0].contains("does not move") && s[0].contains("over t"), "{s:?}");
    // each motion of a path through several is read at the one instant, which is stated: neither
    // left to the relation nor an unknown
    let seen = "under: coupler.axes, seen_from: rocking.axes";
    for tail in [format!("X coincident({seen}) m\n"),
                 format!("param h: Angle hint(85deg)\nX coincident m at({seen}) h\n")] {
        let s = said(&format!("rocking := std.Turned(d, c) in std.front\nX := point\n{tail}"));
        assert!(s.first().is_some_and(|s| s.starts_with("E080") && s.contains("state its number")),
                "{s:?}");
    }
    // past the interval nothing is followed, and an instant is an angle
    let s = said("X := m at(under: coupler.axes) 400deg\n");
    assert!(s.len() == 1 && s[0].starts_with("E080") && s[0].contains("400 is past it"), "{s:?}");
    let s = said("X := m at(under: coupler.axes) 5mm\n");
    assert!(s.len() == 1 && s[0].starts_with("E103") && s[0].contains("`t` is Angle"), "{s:?}");
    // the roll is an angle
    let s = said("param s: Scalar over (0, 1)\nq := solid({ p | some s: p in ball at(under: coupler.axes) s })\n");
    assert!(s.len() == 1 && s[0].starts_with("E103") && s[0].contains("no angle"), "{s:?}");
}

#[test]
fn a_tool_placed_under_a_coupler_stands_where_the_coupler_puts_it() {
    // at an instant, the one parameter the document declares
    let e = solved(&four_bar("placed := ball at(under: coupler.axes) 90deg\n"));
    let c = midpoint(90.0);
    assert!(material(&e, "placed", c)[1] < -0.999);
    assert!(material(&e, "placed", midpoint(0.0))[0] > 0.5);
    // which a part drawn beside it over a number of its own leaves the only one
    let e = solved(&four_bar("component Cup() {\n  param v: Scalar over (0, 1)\n  in std.top { p := \
        fix((0, 0)) point }\n}\ncup := Cup()\nplaced := ball at(under: coupler.axes) 90deg\n"));
    assert!(e.sketch.parameters.contains_key("cup.v"));
    assert!(material(&e, "placed", c)[1] < -0.999);
}

/// An RSSR linkage — a spatial four-bar: the crank `a`–`b` turns about `z` in the top view, driven
/// by `t`; the rocker `d`–`c` turns about an axis along `x` through `(X0, 0, H)`, in a plane square
/// to it; and the coupler between `b` and `c`, ball-jointed at both, keeps its length in space.
/// `m` is the coupler's midpoint, in space, traced as `t` runs.
const R1: f64 = 10.0;
const X0: f64 = 30.0;
const H: f64 = 30.0;
const R2: f64 = 35.0;
const L2: f64 = 55.0;

fn rssr() -> String {
    format!("unit mm\nuse std\nuse std.solids (cut)\nparam t: Angle over (0deg, 360deg)\n\
        in std.top {{\n  a := point\n  e := point\n  b := point hint(({R1}, 0))\n  \
        fix((0, 0)) a\n  fix((1, 0)) e\n  ground := line(a, e)\n  crank := line(a, b)\n  \
        length({R1}) crank\n  ground angle(t) crank\n}}\n\
        swing := plane\nfix(origin == ({X0}, 0, {H})) swing\nfix(dir == (0, 1, 0)) swing.u\n\
        fix(dir == (0, 0, 1)) swing.v\n\
        in swing {{\n  d := point\n  fix((0, 0)) d\n  c := point hint({c0:?})\n  \
        rocker := line(d, c)\n  length({R2}) rocker\n}}\n\
        b distance({L2}) c\n\
        m := point hint({m0:?})\nm midpoint line(b, c)\n\
        path := trace(m over t)\n",
        c0 = { let p = rocker_at(0.0, None).0; (p[1], p[2] - H) },
        m0 = { let m = coupler_mid(0.0, None).0; (m[0], m[1], m[2]) })
}

/// The rocker pin at the crank's angle `t` (degrees): `|b − c| = L2` is `A cos φ + B sin φ = C`
/// in the rocker's angle `φ` from `y`, its root nearer `near` (or the one with `z` above the
/// rocker's axis at the start).
fn rocker_at(t: f64, near: Option<f64>) -> ([f64; 3], f64) {
    let (s, c) = t.to_radians().sin_cos();
    let b = [R1 * c, R1 * s, 0.0];
    let (a_, b_) = (-2.0 * b[1] * R2, 2.0 * H * R2);
    let cc = L2 * L2 - (b[0] - X0).powi(2) - b[1] * b[1] - H * H - R2 * R2;
    let base = b_.atan2(a_);
    let spread = (cc / a_.hypot(b_)).acos();
    let roots = [base + spread, base - spread];
    let pin = |phi: f64| [X0, R2 * phi.cos(), H + R2 * phi.sin()];
    let phi = match near {
        Some(n) => *roots.iter().min_by(|x, y| {
            let d = |r: f64| (r - n).sin().abs() + (1.0 - (r - n).cos());
            d(**x).total_cmp(&d(**y))
        }).unwrap(),
        None => *roots.iter().max_by(|x, y| x.sin().total_cmp(&y.sin())).unwrap(),
    };
    (pin(phi), phi)
}

/// The coupler's midpoint at `t`, and the rocker's angle there, carried from `near`.
fn coupler_mid(t: f64, near: Option<f64>) -> ([f64; 3], f64) {
    let (s, c) = t.to_radians().sin_cos();
    let (pin, phi) = rocker_at(t, near);
    ([(R1 * c + pin[0]) / 2.0, (R1 * s + pin[1]) / 2.0, pin[2] / 2.0], phi)
}

#[test]
fn a_spatial_linkages_trace_is_its_closed_form() {
    let e = solved(&rssr());
    assert!(e.ok(), "{:?}", e.diags);
    let i = e.map.ent_named("path").expect("a trace in space").i();
    // in space and in no view: nothing on a sheet, its points in the world
    assert!(e.sketch.curve_polyline(i).is_empty());
    let pts = e.sketch.followed_world(i);
    assert_eq!(pts.len(), gcs_core::model::CURVE_STEPS + 1);
    let mut phi = coupler_mid(0.0, None).1;
    let mut worst = 0.0_f64;
    for (k, p) in pts.iter().enumerate() {
        let t = 360.0 * k as f64 / gcs_core::model::CURVE_STEPS as f64;
        // the rocker carried by continuity from the branch the seed picks
        let (want, next) = coupler_mid(t, Some(phi));
        phi = next;
        worst = worst.max((0..3).map(|j| (p[j] - want[j]).abs()).fold(0.0, f64::max));
    }
    assert!(worst < 1e-8, "{worst}");
    // it leaves every plane: a curve in space
    let z: Vec<f64> = pts.iter().map(|p| p[2]).collect();
    let y: Vec<f64> = pts.iter().map(|p| p[1]).collect();
    let spread = |v: &[f64]| v.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
        - v.iter().cloned().fold(f64::INFINITY, f64::min);
    assert!(spread(&z) > 1.0 && spread(&y) > 1.0);
    // and the scene in space draws it, where it stands
    let scene = gcs_core::overview::scene3d(&e.sketch, 1.0);
    assert!(scene.iter().any(|it| it.of.is_some_and(|o| o.kind == EntKind::Curve && o.i() == i)
        && it.pts.len() == pts.len()));
}

/// **A rebuild carries the motion of a frame the drawing moves** (`graft`), and the solids made
/// under it.  It carried neither, so a copy of a plate with a groove milled in it was the plate
/// uncut, and nothing said so.  The parameter the motion runs over is the source's alone, so a
/// copy says which it lacks until the document it lands in is elaborated, as a followed curve's
/// does.
#[test]
fn a_rebuilt_drawing_keeps_the_motion_of_a_frame_it_moves() {
    let e = solved(&four_bar("construction groove := solid({ p | some t: p in ball at(under: \
        coupler.axes) t })\nin std.front {\n  middle := point\n  fix((20, 10)) middle\n  \
        outline := std.shapes.CenteredRectangle(middle, w: 40mm, h: 40mm)\n}\n\
        plate := solid(std.solids.Prism(face(outline.loop), from: -4mm, to: 0mm))\n\
        groove cut plate\n").replace("use std\n", "use std\nuse std.shapes\n"));
    let named = |sk: &gcs_core::model::Sketch| -> Vec<String> {
        sk.solids.iter().map(|s| format!("{}: {:?}", s.name, s.def)).collect()
    };
    let copy = gcs_core::graft::rebuild(&e.sketch, &|_| true, &[]).0;
    assert_eq!(named(&copy), named(&e.sketch));
    assert_eq!(copy.motions.len(), e.sketch.motions.len());
    let plate = e.map.ent_named("plate").expect("a solid").i();
    let why = MaterialField::read(&copy, plate, 1e-8).err().expect("nothing runs in a copy");
    assert!(why.contains("`t` is no parameter the drawing declares"), "{why}");
}

/// The traced body the point of `rssr` is held to through.
fn body(e: &Elaborated) -> usize {
    e.map.ent_named("path").filter(|p| p.kind == EntKind::Traced).expect("lowered").i()
}

/// **The trace the solve holds to is the closed form's at every instant**, read from the drawing's
/// pose at home and carried: 1e-8 round the whole turn, its rate the closed form's to a
/// difference.  A point held on it at 200° stands there, and stays as the drawing is followed.
#[test]
fn a_point_held_to_a_trace_in_space_is_the_closed_forms() {
    use gcs_core::traced::{reading, Need};
    let e = solved(&(rssr() + "y := point hint((10, 10, 20))\ny coincident(t == 200deg) path\n"));
    let i = body(&e);
    let mut near = None;
    let mut at200 = [0.0; 3];
    for t in 0..=360 {
        let (want, phi) = coupler_mid(t as f64, near);
        near = Some(phi);
        let got = reading(&e.sketch, i, [t as f64, 0.0], Need::Tangent).expect("read");
        assert!(gcs_core::space::distance(got.position, want) < 1e-8, "at {t}: {got:?} {want:?}");
        let h = 1e-4;
        let (a, b) = (coupler_mid(t as f64 - h, near).0, coupler_mid(t as f64 + h, near).0);
        for k in 0..3 {
            assert!((got.d[0][k] - (b[k] - a[k]) / (2.0 * h)).abs() < 1e-6, "rate at {t}");
        }
        if t == 200 {
            at200 = want;
        }
    }
    let y = e.map.ent_named("y").unwrap().i();
    assert!(gcs_core::space::distance(e.sketch.lifted(y), at200) < 1e-8);
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let f = gcs_core::follow::followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
    let mut sk = e.sketch.clone();
    for s in f.stations.iter().step_by(9) {
        sk.set_x(&s.x);
        assert!(gcs_core::space::distance(sk.lifted(y), at200) < 1e-7, "at {}", s.at);
    }
    // drawn once, as the trace: the curve it was written as is not drawn beside it
    let drawn = gcs_core::overview::scene3d(&e.sketch, 1.0).iter()
        .filter(|it| it.of.is_some_and(|x| x.kind == EntKind::Curve
            || x == gcs_core::model::EntRef::new(EntKind::Traced, i))).count();
    assert_eq!(drawn, 1);
}

/// **A number of the linkage solves through its trace in space**: the coupler's length, left
/// unknown, so the midpoint passes the place the linkage of 55 passes at 90°, on one coordinate.
#[test]
fn a_coupler_solves_through_a_trace_in_space() {
    let want = coupler_at_90();
    let src = rssr().replace("param t: Angle", "param l: Length hint(54)\nparam t: Angle")
        .replace(&format!("b distance({L2}) c"), "b distance(l) c");
    let src = src + &format!("y := point hint(({}, {}, {}))\ny coincident(t == 90deg) path\n\
                              fix(z == {}) y\n", want[0], want[1], want[2], want[2]);
    let mut e = solved(&src);
    let l = e.sketch.params[e.sketch.free_vars["l"] as usize].value;
    assert!((l - L2).abs() < 1e-7, "the coupler solved to {l}");
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.dof, 0);
}

fn coupler_at_90() -> [f64; 3] {
    let mut near = None;
    let mut at = [0.0; 3];
    for t in 0..=90 {
        let (p, phi) = coupler_mid(t as f64, near);
        (at, near) = (p, Some(phi));
    }
    at
}

/// **Where a trace in space crosses a plane is solved**: a point drawn in the plane and held on
/// the trace, the instant its own.
#[test]
fn a_trace_in_space_crosses_a_plane() {
    let at = coupler_at_90();
    let e = solved(&(rssr() + &format!(
        "level := plane\nfix(origin == (0, 0, {})) level\nfix(dir == (1, 0, 0)) level.u\n\
         fix(dir == (0, 1, 0)) level.v\nin level {{\n  z := point hint(({}, {}))\n}}\n\
         z coincident path\n", at[2], at[0] + 1.0, at[1] + 1.0)));
    let z = e.map.ent_named("z").unwrap().i();
    assert!(gcs_core::space::distance(e.sketch.lifted(z), at) < 1e-7, "{:?}", e.sketch.lifted(z));
}

/// A line tangent to the trace where a point is held on it runs along the closed form's rate.
#[test]
fn a_line_is_tangent_to_a_trace_in_space() {
    let e = solved(&(rssr() + "y := point hint((10, 10, 20))\ny coincident(t == 90deg) path\n\
        z := point hint((12, 12, 22))\nw := line(y, z)\nlength(5) w\npath tangent(at: y) w\n"));
    let at = |n: &str| e.sketch.lifted(e.map.ent_named(n).unwrap().i());
    let along = gcs_core::space::sub(at("z"), at("y"));
    let (_, phi) = coupler_mid(90.0, None);
    let near = (0..=90).fold(None, |n, t| Some(coupler_mid(t as f64, n).1)).unwrap_or(phi);
    let h = 1e-4;
    let (a, b) = (coupler_mid(90.0 - h, Some(near)).0, coupler_mid(90.0 + h, Some(near)).0);
    let rate = gcs_core::space::sub(b, a);
    let (nl, nr) = (gcs_core::space::norm(along), gcs_core::space::norm(rate));
    let off = gcs_core::space::norm(gcs_core::space::cross(along, rate)) / (nl * nr);
    assert!((nl - 5.0).abs() < 1e-8 && off < 1e-7, "{off}");
    crate::common::fd_jacobian(&e.sketch, 1e-5);
}

/// A trace in space says its refusals too: the traced point left free by what moves.
#[test]
fn a_trace_in_space_that_leaves_its_point_free_is_refused() {
    let src = rssr().replace(&format!("b distance({L2}) c\n"), "")
        + "y := point hint((10, 10, 20))\ny coincident(t == 90deg) path\n";
    let (_, said) = crate::common::lenient::read(&src);
    assert!(said.iter().any(|m| m.starts_with("E061") && m.contains("free")), "{said:?}");
}

/// Where the coupler has carried, at `t`, what stood at `x` in the front view when it was drawn, at
/// `0`: the turn of `b` toward `c`, and `b`'s place.
fn borne(x: [f64; 2], t: f64) -> [f64; 3] {
    let (b0, c0) = pins(0.0);
    let (b, c) = pins(t);
    let turn = |b: [f64; 2], c: [f64; 2]| (c[1] - b[1]).atan2(c[0] - b[0]);
    let (s, co) = (turn(b, c) - turn(b0, c0)).sin_cos();
    let d = [x[0] - b0[0], x[1] - b0[1]];
    [b[0] + co * d[0] - s * d[1], 0.0, b[1] + s * d[0] + co * d[1]]
}

fn place(e: &Elaborated, n: &str) -> [f64; 3] {
    e.sketch.world_point(e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`")).i())
}

/// **A point carried by a frame the drawing moves** (#398 F) stands where the closed form's pose
/// puts it, round the whole turn, its Jacobian held to differences; and nothing it is written over is
/// drawn or declared.  Followed, one the coupler holds is set aside (`follow::Still`): the same to
/// the bit at every station, which marches the linkage at none.
#[test]
fn a_point_a_coupler_carries_is_where_its_pose_puts_it() {
    let at = [0, 40, 90, 200, 330, 360];
    let src: String = at.iter()
        .map(|t| format!("m{t} := m at(under: coupler.axes) {t}deg\n")).collect();
    let mut e = solved(&four_bar(&src));
    for t in at {
        let (got, want) = (place(&e, &format!("m{t}")), midpoint(t as f64));
        assert!(gcs_core::space::distance(got, want) < 1e-8, "at {t}: {got:?} {want:?}");
    }
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    // one trace a point carried, however many instants it is read at
    assert_eq!(e.sketch.traced.len(), 1);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.dof, 0);
    // none of it is drawn
    let owned = e.sketch.carried_owned();
    assert_eq!(owned.len(), 3 + at.len());
    let drawn = gcs_core::overview::scene3d(&e.sketch, 1.0);
    assert!(!drawn.iter().any(|it| it.of.is_some_and(|x| owned.contains(&x)
        || x.kind == EntKind::Traced)));
    let f = gcs_core::follow::followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
    let m90 = e.map.ent_named("m90").unwrap().i();
    let mut sk = e.sketch.clone();
    for s in &f.stations {
        sk.set_x(&s.x);
        assert_eq!(sk.lifted(m90), e.sketch.lifted(m90), "at {}", s.at);
    }
}

/// **A point the frame does not hold is carried from where the drawing stands**: the ground's `d`,
/// taken with the coupler from there, stands elsewhere at each station, so its contact reads the
/// parameter (`Still::strayed`) and is solved with the march.
#[test]
fn a_ground_point_a_coupler_carries_goes_from_where_the_drawing_stands() {
    let e = solved(&four_bar("n := d at(under: coupler.axes) 90deg\n"));
    let n = e.map.ent_named("n").unwrap().i();
    let want = borne([G, 0.0], 90.0);
    assert!(gcs_core::space::distance(e.sketch.lifted(n), want) < 1e-8);
    let f = gcs_core::follow::followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
    // standing at the instant itself, it is carried nowhere
    let mut sk = e.sketch.clone();
    f.put(&mut sk, 90.0).unwrap();
    let there = sk.lifted(n);
    assert!(gcs_core::space::distance(there, [G, 0.0, 0.0]) < 1e-7, "{there:?}");
}

/// **In the view it is drawn in, a carried point is its two numbers there**, as one a joint
/// carries is, so nothing is said twice; and a plane read at an instant is carried whole.
#[test]
fn a_point_in_a_view_and_a_plane_are_carried_by_a_coupler() {
    let e = solved(&four_bar("in std.front {\n  y := point hint((14, 15))\n}\n\
        y coincident m at(under: coupler.axes) 90deg\n\
        n := std.front at(under: coupler.axes) 90deg\n"));
    let want = midpoint(90.0);
    assert!(gcs_core::space::distance(place(&e, "y"), want) < 1e-8);
    let y = e.map.ent_named("y").unwrap();
    let rows: usize = e.sketch.constraints.iter()
        .filter(|c| c.args.iter().any(|a| matches!(a, gcs_core::constraints::Arg::Ent(x) if *x == y))
            && c.origin == gcs_core::model::Origin::Stated)
        .map(|c| c.rows_in(&e.sketch)).sum();
    assert_eq!(rows, 2);
    let n = e.sketch.basis(e.map.ent_named("n").unwrap().i());
    let (o, u) = (borne([0.0, 0.0], 90.0), borne([1.0, 0.0], 90.0));
    assert!(gcs_core::space::distance(n.o, o) < 1e-8, "{:?} {o:?}", n.o);
    assert!(gcs_core::space::distance(n.u, gcs_core::space::sub(u, o)) < 1e-8, "{:?}", n.u);
}

/// **What the drawing leaves free solves through a carried point**: the coupler's length, by the
/// height its midpoint reaches at 90°; and an instant, by where the point is put, stated over an
/// unknown or left to the relation.
#[test]
fn a_length_and_an_instant_solve_through_a_carried_point() {
    let want = midpoint(90.0);
    let src = four_bar(&format!("y := m at(under: coupler.axes) 90deg\nfix(z == {}) y\n", want[2]))
        .replace("param t: Angle", "param l: Length hint(34)\nparam t: Angle")
        .replace(&format!("length({L}) coupler_bar"), "length(l) coupler_bar");
    let e = solved(&src);
    let l = e.sketch.params[e.sketch.free_vars["l"] as usize].value;
    assert!((l - L).abs() < 1e-7, "the coupler solved to {l}");
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let src = four_bar(&format!("y := m at(under: coupler.axes) 2 * h + 10deg\nfix(x == {}) y\n",
                                want[0]))
        .replace("param t: Angle", "param h: Angle hint(38deg)\nparam t: Angle");
    let e = solved(&src);
    let h = e.sketch.params[e.sketch.free_vars["h"] as usize].value;
    assert!((h - 40.0).abs() < 1e-7, "the instant solved to {h}");
    let e = solved(&four_bar(&format!("y := point hint(({}, 0, {}))\n\
        y coincident(under: coupler.axes) m\nfix(x == {}) y\n",
        want[0] + 0.5, want[2] + 0.5, want[0])));
    assert!(gcs_core::space::distance(place(&e, "y"), want) < 1e-7, "{:?}", place(&e, "y"));
}

/// **A trace is held to over what its point stands on, and none of what hangs on it**: `m` carries
/// a ball's outline, which says something twice, and the coupler a frame, more numbers than a
/// curve reads; the crank and the coupler alone place `m`.
#[test]
fn what_hangs_on_a_traced_point_is_no_part_of_its_trace() {
    let e = solved(&four_bar("path := trace(m over t)\nin std.front {\n  y := point hint((14, 15))\n\
        }\ny coincident(t == 90deg) path\n"));
    assert!(gcs_core::space::distance(place(&e, "y"), midpoint(90.0)) < 1e-8);
    crate::common::fd_jacobian(&e.sketch, 1e-5);
}

/// **A gesture beside a carried point writes the gesture alone**, nothing the point is written
/// over being the document's.
#[test]
fn a_gesture_beside_a_carried_point_writes_itself_alone() {
    use gcs_core::edit;
    let src = four_bar("y := m at(under: coupler.axes) 90deg\n");
    let mut e = solved(&src);
    let sk = e.sketch.clone();
    let still = edit::reconcile(&mut e, &sk);
    assert!(still.kind != edit::Kind::Structural && !still.text.contains('#'), "{}", still.text);
    let mut sk = e.sketch.clone();
    sk.point3([5.0, 0.0, 5.0], false, "");
    let drawn = edit::reconcile(&mut e, &sk);
    assert_eq!(drawn.names, vec!["p0"]);
    assert!(!drawn.text.contains('#'), "{}", drawn.text);
}

/// **Made in the block of a frame the drawing moves** (#398 E): what the coupler's block makes is
/// not read as the coupler sees it yet, and says so, naming what does (`seen_from:`).  In the block of a frame no parameter moves, it is read as before.
#[test]
fn what_is_made_in_the_couplers_block_says_it_is_not_seen_from_it() {
    let disc = "in std.front {\n  k := point\n  fix((0, 30)) k\n  r := circle(center: k)\n  radius(3) r\n}\n\
                turn := frame\nturn spins(1) a\n";
    let reading = "p := envelope(r over t, under: turn)";
    let with_motion = |s: &str| s.replacen("use std\n", "use std\nuse std.motion (spins)\n", 1);
    let said = |frame: &str| {
        let e = solved(&with_motion(&four_bar(&format!("{disc}still := std.Turned(a, d) in std.front\n\
                                           in {frame} {{\n  {reading}\n}}\n"))));
        gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program).iter()
            .map(|d| d.message.clone()).filter(|m| m.contains("made in the block")).collect::<Vec<_>>()
    };
    let refused = said("coupler.axes");
    assert!(refused.len() == 1 && refused[0].contains("seen_from: coupler.axes"), "{refused:?}");
    assert!(said("still.axes").is_empty(), "{:?}", said("still.axes"));
    // written as it says, it is read
    let named = with_motion(&four_bar(&format!("{disc}in coupler.axes {{\n  p := envelope(r over t, \
                                                under: turn, seen_from: coupler.axes)\n}}\n")));
    let e = solved(&named);
    let left = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(left.is_empty(), "{:?}", left.iter().map(|d| &d.message).collect::<Vec<_>>());
}

/// `extra` beside the four-bar, `turns` and `spins` in hand, a wheel riding on its coupler: turned
/// about the crank pin, a degree a degree, as the coupler goes.
fn wheeled(extra: &str) -> String {
    four_bar(&format!("in coupler.axes {{\n  wheel := frame\n  wheel turns(1) coupler.axes.normal\n\
                       }}\n{extra}"))
        .replacen("use std\n", "use std\nuse std.motion (turns, spins)\n", 1)
}

/// `x` in the front view turned by `t` degrees about `o`, `x` toward `z`.
fn turned(x: [f64; 2], o: [f64; 2], t: f64) -> [f64; 2] {
    let ((s, c), d) = (t.to_radians().sin_cos(), [x[0] - o[0], x[1] - o[1]]);
    [o[0] + c * d[0] - s * d[1], o[1] + s * d[0] + c * d[1]]
}

/// Where the wheel has carried, at `t`, what stood at `x` when it was drawn: turned about the crank
/// pin where that was drawn, and then where the coupler has carried it.
fn wheel_borne(x: [f64; 2], t: f64) -> [f64; 3] {
    borne(turned(x, pins(0.0).0, t), t)
}

/// What stands at `x` in the world at `t`, as the rocker's frame sees it from where it was drawn.
fn as_the_rocker_sees(x: [f64; 3], t: f64) -> [f64; 3] {
    let d = [G, 0.0];
    let angle = |t: f64| {
        let c = pins(t).1;
        (c[1] - d[1]).atan2(c[0] - d[0]).to_degrees()
    };
    let y = turned([x[0], x[2]], d, angle(0.0) - angle(t));
    [y[0], 0.0, y[1]]
}

/// **A frame riding on a frame the drawing moves** ([0.348], #398 F) is carried by both: a joint
/// about an axis of the coupler turns about it where the coupler has gone.  A point, a solid placed
/// and a solid swept under it, against the closed form.
#[test]
fn a_frame_riding_on_a_coupler_turns_as_the_coupler_goes() {
    let at = [0, 40, 90, 200, 330];
    let points: String = at.iter().map(|t| format!("c{t} := c at(under: wheel) {t}deg\n")).collect();
    let e = solved(&wheeled(&format!("{points}placed := ball at(under: wheel) 90deg\n\
        groove := solid({{ p | some t: p in ball at(under: wheel) t }})\n")));
    let c0 = pins(0.0).1;
    for t in at {
        let (got, want) = (place(&e, &format!("c{t}")), wheel_borne(c0, t as f64));
        assert!(gcs_core::space::distance(got, want) < 1e-8, "at {t}: {got:?} {want:?}");
    }
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let m0 = midpoint(0.0);
    let there = wheel_borne([m0[0], m0[2]], 90.0);
    assert!(material(&e, "placed", there)[1] < -0.999);
    assert!(material(&e, "placed", midpoint(90.0))[0] > 0.5);
    let family = swept(&e, "groove");
    for t in (0..=360).step_by(5) {
        let t = t as f64;
        let m = family.at(t.to_radians()).unwrap();
        let (got, want) = (m.point(m0), wheel_borne([m0[0], m0[2]], t));
        assert!(gcs_core::space::distance(got, want) < 1e-8, "at {t}: {got:?} {want:?}");
    }
    // nothing it is written over is drawn, and nothing of it left free
    let mut sk = e.sketch.clone();
    assert_eq!(gcs_core::diagnose::diagnose(&mut sk, Default::default()).dof, 0);
    let named: std::collections::BTreeSet<_> = at.iter()
        .map(|t| e.map.ent_named(&format!("c{t}")).unwrap()).collect();
    assert!(e.sketch.carried_owned().is_disjoint(&named));
    let left = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(left.is_empty(), "{:?}", left.iter().map(|d| &d.message).collect::<Vec<_>>());
}

/// **What rides is carried whatever it is**: a frame with no axes in the coupler's block goes as the
/// coupler does, and a point drawn in the wheel's block is read across frames, its `under:` left
/// out.
#[test]
fn what_a_couplers_block_holds_rides_on_the_coupler() {
    let e = solved(&wheeled("in coupler.axes {\n  grip := frame\n}\n\
        held := c at(under: grip) 90deg\n\
        in wheel {\n  p := point\n  fix((5, 7, 0)) p\n}\n\
        X := point\nX coincident(t == 90deg) p\n\
        groove := solid({ p | some t: p in ball at(under: grip) t })\n"));
    let (_, c90) = pins(90.0);
    assert!(gcs_core::space::distance(place(&e, "held"), [c90[0], 0.0, c90[1]]) < 1e-8);
    let p = place(&e, "p");
    let want = wheel_borne([p[0], p[2]], 90.0);
    let want = [want[0], p[1], want[2]];
    assert!(gcs_core::space::distance(place(&e, "X"), want) < 1e-8, "{:?} {want:?}", place(&e, "X"));
    let m = swept(&e, "groove").at(90f64.to_radians()).unwrap().point(midpoint(0.0));
    assert!(gcs_core::space::distance(m, midpoint(90.0)) < 1e-8);
}

/// **A carried point seen from another frame that moves** ([0.348], #398 F): from one the drawing
/// moves too, from a joint, and from one while a joint carries it; in space, in a view by its two
/// numbers there, and as a claim.
#[test]
fn a_carried_point_is_seen_from_another_moving_frame() {
    let src = |tail: &str| wheeled(&format!("rocking := std.Turned(d, c) in std.front\n\
        drum := frame\ndrum spins(1) d\n{tail}"));
    let at = [0, 40, 90, 200, 330];
    let points: String = at.iter()
        .map(|t| format!("m{t} := m at(under: coupler.axes, seen_from: rocking.axes) {t}deg\n"))
        .collect();
    let e = solved(&src(&format!("{points}\
        in std.front {{\n  y := point hint((14, 15))\n}}\n\
        y coincident m at(under: coupler.axes, seen_from: rocking.axes) 90deg\n\
        spun := m at(under: coupler.axes, seen_from: drum) 90deg\n\
        both := c at(under: wheel, seen_from: rocking.axes) 90deg\n\
        world := m at(under: drum, seen_from: rocking.axes) 90deg\n\
        claim y coincident m at(under: coupler.axes, seen_from: rocking.axes) 90deg\n")));
    let near = |n: &str, want: [f64; 3]| {
        let got = place(&e, n);
        assert!(gcs_core::space::distance(got, want) < 1e-7, "{n}: {got:?} {want:?}");
    };
    for t in at {
        near(&format!("m{t}"), as_the_rocker_sees(midpoint(t as f64), t as f64));
    }
    near("y", as_the_rocker_sees(midpoint(90.0), 90.0));
    let m = midpoint(90.0);
    let back = turned([m[0], m[2]], [G, 0.0], -90.0);
    near("spun", [back[0], 0.0, back[1]]);
    near("both", as_the_rocker_sees(wheel_borne(pins(0.0).1, 90.0), 90.0));
    let m = midpoint(0.0);
    let out = turned([m[0], m[2]], [G, 0.0], 90.0);
    near("world", as_the_rocker_sees([out[0], 0.0, out[1]], 90.0));
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let mut sk = e.sketch.clone();
    let d = gcs_core::diagnose::diagnose(&mut sk, Default::default());
    assert_eq!(d.dof, 0);
    // followed, each is where it is at every station
    let f = gcs_core::follow::followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
}

/// **What two paths share is no part of how one sees the other**: the wheel seen from the coupler it
/// rides on is its joint, a turn at a constant rate, and reads no march.  And a frame on what the
/// parameter does not move is its joint alone, as if no parameter were declared.
#[test]
fn a_wheel_seen_from_what_carries_it_is_its_joint() {
    let e = solved(&wheeled("x := c at(under: wheel, seen_from: coupler.axes) 90deg\n\
        groove := solid({ p | some t: p in ball at(under: wheel, seen_from: coupler.axes) t })\n"));
    let (b, c) = pins(0.0);
    let want = turned(c, b, 90.0);
    assert!(gcs_core::space::distance(place(&e, "x"), [want[0], 0.0, want[1]]) < 1e-9);
    assert!(e.sketch.traced.is_empty());
    let family = swept(&e, "groove");
    let m0 = midpoint(0.0);
    let (got, want) = (family.at(90f64.to_radians()).unwrap().point(m0), turned([m0[0], m0[2]], b, 90.0));
    assert!(gcs_core::space::distance(got, [want[0], 0.0, want[1]]) < 1e-12, "{got:?} {want:?}");
    assert!(family.instantaneous().is_ok());

    let e = solved(&wheeled("still := std.Turned(a, d) in std.front\n\
        in still.axes {\n  idler := frame\n  idler turns(1) still.axes.normal\n}\n\
        x := c at(under: idler) 90deg\n\
        groove := solid({ p | some t: p in ball at(under: idler) t })\n"));
    let want = turned(c, [0.0, 0.0], 90.0);
    assert!(gcs_core::space::distance(place(&e, "x"), [want[0], 0.0, want[1]]) < 1e-9);
    assert!(e.sketch.traced.is_empty());
    assert!(swept(&e, "groove").instantaneous().is_ok());
}

/// **A profile in the plane under a frame riding on the coupler** is cut under both: a roller about
/// `c` on a wheel spinning about the crank pin, its envelope a radius from where the roller goes.
#[test]
fn a_profile_is_generated_under_a_wheel_on_a_coupler() {
    let extra = |under: &str| format!("in coupler.axes {{\n  spinner := frame\n  spinner spins(1) b\n}}\n\
        in std.front {{\n  roller := circle(center: m)\n  radius(3mm) roller\n}}\n\
        profile := envelope(roller over t, under: {under})\n");
    let e = solved(&wheeled(&extra("spinner")));
    let i = e.map.ent_named("profile").unwrap().i();
    let m0 = midpoint(0.0);
    let centre = |t: f64| wheel_borne([m0[0], m0[2]], t);
    for j in 0..=360 {
        let t = j as f64;
        let (x, z) = e.sketch.curve_point(i, t);
        let (m, h) = (centre(t), 1e-3);
        let (fwd, back) = (centre(t + h), centre(t - h));
        let v = [fwd[0] - back[0], fwd[2] - back[2]];
        let off = [x - m[0], z - m[2]];
        let along = (off[0] * v[0] + off[1] * v[1]) / v[0].hypot(v[1]);
        assert!((off[0].hypot(off[1]) - 3.0).abs() < 1e-6 && along.abs() < 1e-5, "at {t}: {off:?}");
    }
    // which the solve holds nothing to
    let said = crate::common::lenient::read(&wheeled(&format!("{}in std.front {{\n  p := point \
        hint((30, 20))\n  p coincident profile\n}}\n", extra("spinner")))).1;
    assert!(said.len() == 1 && said[0].contains("reads no march"), "{said:?}");
}

/// **What the solve holds reads no march** under a frame riding on the coupler, as under the
/// coupler: a point on an envelope in space and a meshing are refused naming the coupler, where they
/// were read as if it stood still.
#[test]
fn what_the_solve_holds_under_a_wheel_on_a_coupler_is_refused() {
    let said = |tail: &str| crate::common::lenient::read(&wheeled(&format!(
        "wall := surface(ball, meridian)\n{tail}"))).1;
    let s = said("skin := envelope(wall over t, under: wheel)\nP := point hint((30, 3, 20))\n\
        P coincident skin\n");
    assert!(s.len() == 1 && s[0].starts_with("E080") && s[0].contains("`coupler.axes`")
        && s[0].contains("reads no march"), "{s:?}");
    let s = said("contact := meshing(wall, wall over t, under: wheel)\n");
    assert!(s.len() == 1 && s[0].starts_with("E080") && s[0].contains("`coupler.axes`")
        && s[0].contains("reads no march"), "{s:?}");
}

/// **A roll of a set's own is not the drawing's parameter**: a face swept over `r` under a frame
/// riding on the coupler is what the wheel's turn alone sweeps, the coupler where it stands, a
/// revolution; swept over `t`, it is carried by both.  And on a frame the parameter does not move it
/// is that revolution over `t` too.
#[test]
fn a_face_swept_over_its_own_roll_leaves_the_coupler_standing() {
    use gcs_core::model::RegionShape;
    let arm = |roll: &str, at: &str, under: &str| {
        let e = solved(&wheeled(&format!("still := std.Turned(a, d) in std.front\n\
            in still.axes {{\n  idler := frame\n  idler turns(1) still.axes.normal\n}}\n\
            in std.top {{\n  \
            q0 := point\n  q1 := point\n  q2 := point\n  \
            fix((20, 0)) q0\n  fix((22, 0)) q1\n  fix((22, 2)) q2\n  \
            edge := line(q0, q1) -> line(q1, q2) -> line(q2, q0) -> close\n  \
            sec := face(edge)\n}}\n\
            arm := solid({{ p | some {roll}: p in sec at(under: {under}) {at} }})\n")));
        let i = e.map.ent_named("arm").unwrap().i();
        (e.sketch.solids[i].def.clone(), e)
    };
    assert!(matches!(arm("r in (0deg, 90deg)", "r", "wheel").0, SolidDef::Revolve { .. }));
    assert!(matches!(arm("t in (0deg, 90deg)", "t", "idler").0, SolidDef::Revolve { .. }));
    let (def, e) = arm("t in (0deg, 90deg)", "t", "wheel");
    let SolidDef::Region { terms, .. } = def else { panic!("{def:?}") };
    let m = terms.iter().find_map(|t| match t.shape {
        RegionShape::Swept { motion, .. } => Some(motion),
        _ => None,
    }).expect("a swept face");
    let got = Family::read(&e.sketch, m as usize).unwrap().at(1.0).unwrap().point([20.0, 0.0, 0.0]);
    let want = wheel_borne([20.0, 0.0], 1f64.to_degrees());
    assert!(gcs_core::space::distance(got, want) < 1e-8, "{got:?} {want:?}");
}

/// **A place past where a motion in space stops is said** (#1636), as in the plane: the midpoint of
/// a point off the plane and a four-bar's pin, whose crank stops at 87.6359°.
#[test]
fn a_place_past_where_a_motion_in_space_stops_is_said() {
    let doc = |at: f64| format!("unit mm\nuse std\nparam t: Angle over (0deg, 360deg)\n\
        in std.front {{\n  a := point\n  d := point\n  b := point hint((30, 0))\n  \
        c := point hint((30, 24))\n  fix((0, 0)) a\n  fix((40, 0)) d\n  a distance(30) b\n  \
        b distance(25) c\n  c distance(24) d\n  ground := line(a, d)\n  crank := line(a, b)\n  \
        ground angle(t) crank\n}}\n\
        e := point hint((40, 20, 0))\nfix((40, 20, 0)) e\n\
        m := point hint((35, 10, 12))\nm midpoint line(c, e)\npath := trace(m over t)\n\
        y := point hint((35, 10, 12))\ny coincident(t == {at}deg) path\n");
    solved(&doc(87.62));
    let mut e = crate::common::read(&doc(87.65));
    let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
    assert!(!r.settled() && r.status == gcs_core::solve::UNREACHED, "{} {}", r.status, r.message);
    // the linkage is drawn, and the motion followed as it is with nothing held to its trace
    assert!(r.max_residual < 1e-9, "{}", r.max_residual);
    let over = gcs_core::follow::follow(&e.sketch, "t").expect("followed");
    assert!((over.reached() - 87.6359).abs() < 1e-3, "{}", over.reached());
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    let why: Vec<&str> = d.out_of_reach.iter().map(|(_, w)| w.as_str()).collect();
    assert_eq!(why, vec!["it asks for the place at t = 87.65deg, and the motion does not come there: \
        singular at t = 87.6359deg: no drawing stands past it, the motion turns back"]);
}
