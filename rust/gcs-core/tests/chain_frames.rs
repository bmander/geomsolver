//! **A frame along a chain** (#880, `flatten::on_chain`, `motion::guide::Chained`): a named chain of
//! lines and arcs handed to `std.stations.Along` is a path, its number running from 0 to how many
//! links it has, link `k` while it is in `(k, k + 1)`; what the frame carries slides along the
//! lines and turns about the arcs' axes.  And the path's own number for a solid: `param s: Scalar
//! over (a, b)` under a frame along a path, as a face family runs over one.
//!
//! Gated by grooves a flat-ended pin cuts, against the volume of a strip along the path with a half
//! disc at each end; by the pieces a sweep is carried along against the motion's own poses; by its
//! bounds holding every pose sampled; and by the refusals.
use gcs_core::brep::trajectory::Trajectory;
use gcs_core::interval::Interval as I;
use gcs_core::motion::Family;
use gcs_core::program::{solid_diagnostics, Elaborated};
use gcs_core::space::{norm, sub};
use std::f64::consts::PI;

const LEAD: &str = "unit mm\nuse std\nuse std.place (horizontal, vertical)\n\
    use std.solids (cut)\nuse std.stations\nuse std.motion (spins)\n";

/// The points of a line, a quarter turn and a line, each named by what stands there.
const POINTS: &str = "  a0 := point\n  a1 := point\n  a2 := point\n  b1 := point\n  c := point\n  \
    q := point\n  fix((0mm, 0mm)) a0\n  fix((20mm, 0mm)) a1\n  fix((20mm, 15mm)) c\n  \
    fix((35mm, 15mm)) a2\n  fix((35mm, 30mm)) b1\n";

/// How long that path is.
const LENGTH: f64 = 20.0 + 7.5 * PI + 15.0;

/// A block and a pin of radius 3 standing at `pin`, 4 deep in it, carried along `path` — drawn in
/// the block's top face by `drawn` — over what `runs` binds `s` in.
fn grooved(drawn: &str, along: &str, pin: &str, runs: &str) -> String {
    let (param, ends) = runs.split_once('|').unwrap_or((runs, ""));
    format!("{LEAD}in std.top {{\n{POINTS}{drawn}  fix({pin}) q\n  rim := circle(center: q) \
        hint(r: 3)\n  radius(3mm) rim\n  b := point\n  c0 := point\n  c1 := point\n  c2 := point\n  \
        fix((-6mm, -6mm)) b\n  fix((42mm, -6mm)) c0\n  fix((42mm, 36mm)) c1\n  \
        fix((-6mm, 36mm)) c2\n  s0 := line(b, c0)\n  s1 := line(c0, c1)\n  s2 := line(c1, c2)\n  \
        s3 := line(c2, b)\n}}\nal := {along}\n\
        construction pin := solid(std.solids.Prism(face(rim), from: -4mm, to: 2mm))\n\
        block := solid(std.solids.Prism(face(s0, s1, s2, s3), from: -8mm, to: 0mm))\n{param}\n\
        construction groove := solid({{ p | some s{ends}: p in pin at(under: al.f) s }})\n\
        groove cut block\n")
}

/// The chain drawn forward, each link written the way it is run.
const FORWARD: &str = "  k1 := line(a0, a1)\n  bend := arc(center: c, start: a1, end: a2) \
    hint(r: 15)\n  k2 := line(a2, b1)\n  route := k1 -> bend -> k2\n";

/// The same chain, its bend's centre and both its ends the solver's to find.
const SOLVED: &str = "  p := point hint(x: 21, y: 1)\n  r := point hint(x: 36, y: 14)\n  \
    o := point hint(x: 20, y: 14)\n  route := (k1 := line(a0, p)) -> tangent \
    (bend := arc(center: o, start: p, end: r) hint(r: 14)) -> tangent (k2 := line(r, b1))\n  \
    horizontal k1\n  radius(15mm) bend\n  vertical k2\n";

const ALONG: &str = "std.stations.Along(route, up: std.z)";
const WHOLE: &str = "param s: Scalar over (0, 3)";

/// What the block is left with once a pin is run `length` along its top.
fn left(length: f64) -> f64 {
    48.0 * 42.0 * 8.0 - 4.0 * (6.0 * length + 9.0 * PI)
}

fn solved(src: &str) -> Elaborated {
    let e = crate::common::lenient::solved(src);
    let said = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(said.is_empty(), "{said:?}\n{src}");
    e
}

/// The block cut exactly, sound, and written to STEP and read back the same.
fn cut(src: &str, length: f64, what: &str) -> Elaborated {
    use gcs_core::brep::{props, step};
    let e = solved(src);
    let i = e.sketch.solids.iter().position(|s| s.name == "block").unwrap();
    let x = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("{what}: {m}"));
    x.brep.check(1e-9 * x.brep.size()).unwrap_or_else(|k| panic!("{what}: {}", k.msg));
    let (v, want) = (props::volume(&x.brep), left(length));
    assert!((v - want).abs() < 1e-9 * want, "{what}: {v} against {want}");
    let text = step::write(&x.brep, "block", 1e-6, step::Fit::Exact)
        .unwrap_or_else(|m| panic!("{what}: {m}"));
    let back = gcs_core::brep::step_read::read(&text).unwrap_or_else(|m| panic!("{what}: {m:?}"));
    let read: f64 = back.iter().map(|s| props::volume(&s.brep)).sum();
    assert!((read - want).abs() < 1e-9 * want, "{what}: read back {read} against {want}");
    e
}

fn motion(e: &Elaborated) -> Family {
    let i = e.sketch.motions.iter().position(|m| m.name == "al.f").unwrap();
    Family::read(&e.sketch, i).unwrap()
}

/// **A groove along a line, an arc and a line is exact**, wherever along the chain the frame is
/// homed: the pin drawn at the home.
#[test]
fn a_pin_carried_along_a_chain_cuts_exactly() {
    let s = 0.5f64.sqrt() * 15.0;
    let midway = format!("({}mm, {}mm)", 20.0 + s, 15.0 - s);
    for (home, pin) in [("0", "(0mm, 0mm)"), ("1", "(20mm, 0mm)"), ("1.5", midway.as_str()),
                        ("2.2", "(35mm, 18mm)"), ("3", "(35mm, 30mm)")] {
        let along = format!("std.stations.Along(route, up: std.z, home: {home})");
        cut(&grooved(FORWARD, &along, pin, WHOLE), LENGTH, &format!("homed {home}"));
    }
    // over a part of it: half the first line, the bend and a fifth of the last; and one link alone
    let part = "param s: Scalar over (0.5, 2.2)";
    cut(&grooved(FORWARD, ALONG, "(0mm, 0mm)", part), 10.0 + 7.5 * PI + 3.0, "a part");
    let bend = "param s: Scalar over (1, 2)";
    cut(&grooved(FORWARD, ALONG, "(0mm, 0mm)", bend), 7.5 * PI, "the bend alone");
}

/// **A ball along the chain cuts a cylinder and a torus's stretch** (#880 K1), where its tube was
/// fitted with one spline sheet over all three links: the groove half the tube, over the whole chain
/// and from partway along the first line to partway along the last, whether the chain is drawn on
/// fixed points or its joints are the solver's.
#[test]
fn a_ball_carried_along_a_chain_cuts_cylinders_and_a_torus() {
    let drawn = |src: String| src.replace("construction pin := solid(std.solids.Prism(face(rim), from: -4mm, to: 2mm))",
        "construction pin := solid({ p | p distance(<= 3mm) q })");
    let part = "param s: Scalar over (0.4, 2.2)";
    for (route, runs, length, what) in [(FORWARD, WHOLE, LENGTH, "whole"), (FORWARD, part, 12.0 + 7.5 * PI + 3.0, "part"),
                                        (SOLVED, WHOLE, LENGTH, "solved")] {
        let e = solved(&drawn(grooved(route, ALONG, "(0mm, 0mm)", runs)));
        let (v, kinds) = crate::ball_paths::held(&e, "block");
        let want = 48.0 * 42.0 * 8.0 - crate::canal::tube(3.0, length) / 2.0;
        assert!((v - want).abs() < 1e-9 * want, "{what}: {v} against {want}");
        assert!(["cylinder", "torus", "sphere"].iter().all(|k| kinds.contains(k)), "{what}: {kinds:?}");
        assert!(kinds.iter().all(|k| ["plane", "cylinder", "torus", "sphere"].contains(k)), "{what}: {kinds:?}");
    }
}

/// **A chain is run its own way**: from its other end, its arc walked from its end, wherever it is
/// homed; and as the parser threads one written in a line, `bend -> tangent line(k1, k2)`.
#[test]
fn a_chain_is_run_its_own_way() {
    let back = "  k2 := line(b1, a2)\n  bend := arc(center: c, start: a1, end: a2) hint(r: 15)\n  \
                k1 := line(a1, a0)\n  route := k2 -> bend -> k1\n";
    for (home, pin) in [("0", "(35mm, 30mm)"), ("0.4", "(35mm, 24mm)"), ("2.75", "(5mm, 0mm)")] {
        let along = format!("std.stations.Along(route, up: std.z, home: {home})");
        let e = cut(&grooved(back, &along, pin, WHOLE), LENGTH, "from its other end");
        if home == "0" {
            let end = motion(&e).at(3.0).unwrap().point([35.0, 30.0, 0.0]);
            assert!(norm(end) < 1e-9, "{end:?}");
        }
    }
    let written = "  route := (bend := arc(center: c, start: a1, end: a2) hint(r: 15)) -> \
                   tangent line(a2, b1)\n";
    cut(&grooved(written, ALONG, "(20mm, 0mm)", "param s: Scalar over (0, 2)"), 7.5 * PI + 15.0,
        "bend -> tangent line");
}

/// **A chain whose joints the solver makes tangent is ridden** as one drawn on fixed points is: the
/// bend's centre and both its ends are the solver's to find.
#[test]
fn a_chain_the_solver_closes_is_run_along() {
    cut(&grooved(SOLVED, ALONG, "(0mm, 0mm)", WHOLE), LENGTH, "solved");
}

/// The chain drawn inside a component, which hands it down to one that rides it (`rides`), and that
/// to another (`under`); and one riding it there, where it is drawn (`here`).
const TRACK: &str = "component Ride(g: path, home: Scalar) gives (way: group) {
  way := std.stations.Along(g, up: std.z, home: home)
}
component Under(g: path, home: Scalar) gives (low: group) {
  low := Ride(g, home: home)
}
component Track(home: Scalar) gives (route: path, here: group, rides: group, under: group) {
  in std.top {
    a0 := fix((0mm, 0mm)) point
    a1 := fix((20mm, 0mm)) point
    c := fix((20mm, 15mm)) point
    a2 := point hint((35mm, 15mm))
    b1 := point hint((35mm, 30mm))
    k1 := line(a0, a1)
    bend := arc(center: c, start: a1, end: a2) hint(r: 15)
    c level(v) a2
    k2 := line(a2, b1)
    vertical k2
    length(15mm) k2
    route := k1 -> bend -> k2
  }
  here := std.stations.Along(route, up: std.z, home: home)
  rides := Ride(route, home: home)
  under := Under(route, home: home)
}
component Whole(home: Scalar) gives (track: group) {
  track := Track(home: home)
}
";

/// **A chain drawn in a component is ridden as one in the file is**: where it is drawn, handed to a
/// component and through it to another, and read from outside, through one instance and two.  (Its
/// links are named inside the instance, `run.k1`, and each was looked for as a part of an entity
/// `run`: "no such entity: `run`".)
#[test]
fn a_chain_drawn_in_a_component_is_run_along() {
    let ride = |run: &str, under: &str, home: &str, pin: &str| {
        let src = grooved("", &format!("std.stations.Along({run}.route, up: std.z, home: {home})"),
                          pin, WHOLE)
            .replacen("in std.top {", &format!("{TRACK}run := Track(home: {home})\n\
                all := Whole(home: {home})\nin std.top {{"), 1)
            .replace("under: al.f", &format!("under: {under}"));
        cut(&src, LENGTH, &format!("{under}, homed {home}"));
    };
    for (home, pin) in [("0", "(0mm, 0mm)"), ("2.2", "(35mm, 18mm)")] {
        for under in ["al.f", "run.here.f", "run.rides.way.f", "run.under.low.way.f"] {
            ride("run", under, home, pin);
        }
    }
    ride("all.track", "al.f", "0", "(0mm, 0mm)");
    ride("all.track", "all.track.under.low.way.f", "1", "(20mm, 0mm)");
}

/// **The pieces a sweep is carried along are the motion**: at every number of the chain, and undone,
/// the same pose, and off the joints the same rate; the frame stands on the chain, square to it.
/// `Family::bounds` and the speed bound hold every pose and speed of a stretch.
#[test]
fn a_chain_is_carried_along_as_its_slides_and_turns() {
    let along = "std.stations.Along(route, up: std.z, home: 1.5)";
    let s = 0.5f64.sqrt() * 15.0;
    let home = [20.0 + s, 15.0 - s, 0.0];
    let e = solved(&grooved(FORWARD, along, &format!("({}mm, {}mm)", home[0], home[1]), WHOLE));
    let m = motion(&e);
    let (path, roll) = m.swept_over([0.0, 3.0]).unwrap();
    assert!(matches!(path, Trajectory::Pieces(_)) && roll == [0.0, 3.0], "{path:?}");
    // the point the frame's origin is at: on the line, round the arc, up the line
    let stands = |u: f64| if u <= 1.0 { [20.0 * u, 0.0, 0.0] } else if u >= 2.0 {
        [35.0, 15.0 + 15.0 * (u - 2.0), 0.0]
    } else {
        let a = (u - 1.0) * PI / 2.0;
        [20.0 + 15.0 * a.sin(), 15.0 - 15.0 * a.cos(), 0.0]
    };
    for u in [0.0, 0.3, 1.0, 1.25, 1.5, 1.9, 2.0, 2.7, 3.0] {
        let (a, b) = (path.at(u).unwrap(), m.at(u).unwrap());
        assert!(norm(sub(b.point(home), stands(u))) < 1e-11, "at {u}");
        for x in [[0.0, 0.0, 0.0], [20.0, -7.0, 3.0]] {
            assert!(norm(sub(a.point(x), b.point(x))) < 1e-11, "at {u}");
            assert!(norm(sub(a.velocity(x), b.velocity(x))) < 1e-10, "at {u}");
        }
        // upright all the way, turned as the tangent is
        assert!(norm(sub(b.vector([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0])) < 1e-14, "at {u}");
        let turned = (u.clamp(1.0, 2.0) - 1.5) * PI / 2.0;
        assert!(norm(sub(b.vector([1.0, 0.0, 0.0]), [turned.cos(), turned.sin(), 0.0])) < 1e-13);
    }
    // one link alone is the twist it is
    for part in [[1.0, 2.0], [1.2, 1.9]] {
        assert!(matches!(m.swept_over(part).unwrap().0, Trajectory::Twist(_)));
    }
    // and past its ends the frame stands nowhere
    assert!(m.at(3.1).is_err() && m.at(-0.1).is_err());
    assert!(matches!(m.swept_over([0.0, 3.5]).unwrap().0, Trajectory::General(_)));
    for (a, b) in [(0.0, 0.4), (0.8, 1.3), (1.2, 1.4), (0.5, 2.5), (0.0, 3.0)] {
        let bounds = m.bounds(I::new(a, b).unwrap()).unwrap();
        for p in [[0.0, 0.0, 0.0], [31.0, -4.0, 2.0]] {
            let ip = p.map(|x| I::point(x).unwrap());
            let (there, back) = (bounds.point(ip).unwrap(), bounds.inverse_point(ip).unwrap());
            let speed = m.inverse_point_speed_bound(p, I::new(a, b).unwrap()).unwrap();
            for j in 0..=40 {
                let at = m.at(a + (b - a) * j as f64 / 40.0).unwrap();
                let (x, y) = (at.point(p), at.inverse().point(p));
                assert!((0..3).all(|i| there[i].contains(x[i]) && back[i].contains(y[i])));
                assert!(norm(at.inverse().velocity(p)) <= speed);
            }
        }
    }
}

/// **A path's own number is a solid's** (0.352): under a frame along an arc, `s` a `Scalar` over
/// (0, 1) sweeps what the same interval in radians does; along a line, which a turn's axis is too,
/// the frame runs along it as along any path; and under a turn a `Scalar` is no roll.
#[test]
fn a_solid_runs_over_the_paths_own_number() {
    let arc = "  route := arc(center: c, start: a1, end: a2) hint(r: 15)\n";
    for runs in ["param s: Scalar over (0, 1)", "param s: Angle over (0rad, 1rad)",
                 "| in (0rad, 1rad)"] {
        cut(&grooved(arc, ALONG, "(20mm, 0mm)", runs), 7.5 * PI, runs);
    }
    let line = "  route := line(a0, a1)\n";
    for (home, pin) in [("0", "(0mm, 0mm)"), ("0.6", "(12mm, 0mm)")] {
        let along = format!("std.stations.Along(route, up: std.z, home: {home})");
        let e = cut(&grooved(line, &along, pin, "param s: Scalar over (0, 1)"), 20.0, "a line");
        assert!(matches!(motion(&e).swept_over([0.0, 1.0]).unwrap().0, Trajectory::Twist(_)));
    }
    let turn = grooved(arc, ALONG, "(20mm, 0mm)", "param s: Scalar over (0, 1)")
        .replace("at(under: al.f)", "at(under: turn)")
        + "turn := frame\nturn spins(1) std.z\n";
    let said = crate::common::lenient::read(&turn).1;
    assert!(said.iter().any(|m| m.starts_with("E103") && m.contains("`s` is no angle")), "{said:?}");
}

/// **A face drawn in the frame is swept along the chain too**, a tube round the bend.
#[test]
fn a_face_drawn_in_a_frame_along_a_chain_is_swept() {
    let e = solved(&format!("{LEAD}in std.top {{\n{POINTS}{FORWARD}  fix((0mm, 0mm)) q\n}}\n\
        al := {ALONG}\nin al.f {{\n  k := circle(center: al.f.origin)\n  radius(2mm) k\n}}\n\
        sec := face(k)\n{WHOLE}\ntube := solid({{ p | some s: p in sec at s }})\n"));
    let i = e.sketch.solids.iter().position(|s| s.name == "tube").unwrap();
    let x = e.sketch.exact_solid(i).unwrap();
    let (v, want) = (gcs_core::brep::props::volume(&x.brep), 4.0 * PI * LENGTH);
    assert!((v - want).abs() < 1e-6 * want, "{v} against {want}");
}

/// **What a frame along a chain cannot mean is said**, by the frame's name or the chain's and where:
/// two links meeting at an angle, a home past its ends, a closed chain, the path's own frame.
#[test]
fn a_frame_along_a_chain_refuses_what_it_cannot_mean() {
    let after = |src: &str| {
        let e = crate::common::lenient::solved(src);
        solid_diagnostics(&e.sketch, &e.map, &e.program).iter()
            .map(|d| format!("{:?} {}", d.code, d.message)).collect::<Vec<_>>()
    };
    let bent = "  k1 := line(a0, a1)\n  k2 := line(a1, b1)\n  route := k1 -> k2\n";
    let said = after(&grooved(bent, ALONG, "(0mm, 0mm)", "param s: Scalar over (0, 2)"));
    assert!(said.iter().any(|m| m.starts_with("E080") && m.contains("`al.f`")
        && m.contains("links 1 and 2 meet at an angle, at (20, 0, 0)")), "{said:?}");
    let read = |src: &str| crate::common::lenient::read(src).1;
    let past = "std.stations.Along(route, up: std.z, home: 3.5)";
    let said = read(&grooved(FORWARD, past, "(0mm, 0mm)", WHOLE));
    assert!(said.iter().any(|m| m.starts_with("E080")
        && m.contains("`route` has 3 links") && m.contains("3.5 is past it")), "{said:?}");
    let own = "std.stations.AlongFrenet(route, home: 1.5)";
    let s = 0.5f64.sqrt() * 15.0;
    let pin = format!("({}mm, {}mm)", 20.0 + s, 15.0 - s);
    let said = read(&grooved(FORWARD, own, &pin, WHOLE));
    assert!(said.iter().any(|m| m.starts_with("E080")
        && m.contains("`route` is a chain of lines and arcs")), "{said:?}");
    let closed = "  k1 := line(a0, a1)\n  k2 := line(a1, a2)\n  k3 := line(a2, a0)\n  \
                  route := k1 -> k2 -> k3 -> close\n";
    let said = after(&grooved(closed, ALONG, "(0mm, 0mm)", WHOLE));
    assert!(said.iter().any(|m| m.contains("`al.f` rides along a closed chain")), "{said:?}");
}

/// **A pin along a spline is cut as one along a chain is** (#880 T6): it stands in the block at both
/// ends, which the planar subtraction refuses (Q3), and the closed builder takes the plane its frame
/// keeps.
#[test]
fn a_pin_carried_along_a_spline_cuts_exactly() {
    let route = "  route := spline(a0, a1, a2, b1)\n";
    // the cubic's speed by Simpson's rule: its poles are the four points
    let p = [[0.0, 0.0], [20.0, 0.0], [35.0, 15.0], [35.0, 30.0]];
    let speed = |t: f64| {
        let u = 1.0 - t;
        let w = [3.0 * u * u, 6.0 * u * t, 3.0 * t * t];
        let d = |k: usize| (0..3).map(|i| w[i] * (p[i + 1][k] - p[i][k])).sum::<f64>();
        f64::hypot(d(0), d(1))
    };
    let n = 2000;
    let length = (0..=n).map(|k| speed(k as f64 / n as f64)
        * if k == 0 || k == n { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>()
        / (3 * n) as f64;
    cut(&grooved(route, ALONG, "(0mm, 0mm)", "param s: Scalar over (0, 1)"), length, "a spline");
}
