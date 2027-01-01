//! A set drawn from a point on it (§6.21, #106): the curve is found from the predicate and held to
//! it, and nothing recognises a shape.  Each case is measured against what the set is known to be.

use crate::common::{ent, read_solved};
use gcs_core::program::Elaborated;
use gcs_core::model::Sketch;
use gcs_core::report::set_texts;
use gcs_core::set_trace::{elsewhere, pieces, sheets, traced, Ends, Piece, Sheet, Stop, Why, HELD};
use gcs_core::space::{cross, distance, dot, norm, scale, sub};

/// The one piece a drawing shows, or why there is none.
fn only(src: &str) -> (Elaborated, Sketch, Result<Piece, Why>) {
    let (e, sk) = read_solved(src);
    let p = pieces(&sk);
    assert_eq!(p.len(), 1, "one set drawn: {:?}", said(&e, &sk));
    let piece = p[0].1.as_ref().clone();
    (e, sk, piece)
}

fn curve(src: &str) -> (Elaborated, Sketch, Piece) {
    let (e, sk, p) = only(src);
    (e, sk, p.expect("a curve"))
}

fn said(e: &Elaborated, sk: &Sketch) -> Vec<String> {
    set_texts(sk, &|r| e.map.name_of(r).cloned())
}

/// `f` holds at every place of the piece, to the tolerance the trace promises.
fn held(sk: &Sketch, p: &Piece, f: impl Fn([f64; 3]) -> f64) {
    for &w in &p.pts {
        assert!(f(w).abs() <= 4.0 * HELD * sk.extent(), "{w:?} is off the set by {}", f(w));
    }
}

fn close_to(got: f64, want: f64, tol: f64) {
    assert!((got - want).abs() <= tol, "{got} for {want}");
}

const FRONT: &str = "use std\na := point in std.front\nb := point in std.front\n";

/// The points of an ellipse, by its construction from the director circle: `h` its foci's distance
/// apart halved, `s` its long axis.
fn ellipse(h: f64, s: f64, seed: &str) -> String {
    format!("{FRONT}fix((-{h}, 0)) a\nfix(({h}, 0)) b\nS := {{ p |\n  m := point\n  \
             c := circle(center: a)\n  radius({s}mm) c\n  m coincident c\n  i := line(a, m)\n  \
             p coincident i\n  j := line(p, m)\n  k := line(p, b)\n  j equal k\n}}\n\
             q := point in std.front hint({seed})\nq in S\n")
}

const BALL: &str = "use std\nc := point\nfix((5, 5, 20)) c\nS := { p | p distance(30mm) c }\n\
                    P := plane(u: std.x, v: std.y)\nq := point in P hint((25, 5))\nq in S\n";

/// No part of the tracer knows an ellipse: the points it makes of its own move with the point.
#[test]
fn a_set_with_points_of_its_own_is_traced_and_closes() {
    let (_, sk, p) = curve(&ellipse(30.0, 100.0, "(0, 45)"));
    assert_eq!(p.ends, Ends::Closed);
    assert_eq!(p.pts.first(), p.pts.last());
    let (a, b) = ([-30.0, 0.0, 0.0], [30.0, 0.0, 0.0]);
    held(&sk, &p, |w| distance(w, a) + distance(w, b) - 100.0);
    // semi-axes 50 and 40
    close_to(p.length(), 283.61668, 1e-2);
}

#[test]
fn a_sphere_met_by_a_view_is_the_circle_it_cuts() {
    let (_, sk, p) = curve(BALL);
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, |w| distance(w, [5.0, 5.0, 20.0]) - 30.0);
    held(&sk, &p, |w| w[2]);
    close_to(p.length(), std::f64::consts::TAU * 500f64.sqrt(), 1e-2);
}

#[test]
fn two_spheres_meet_in_a_curve_in_space_drawn_once_for_two_points() {
    let src = "c := point\nd := point\nfix((0, 0, 0)) c\nfix((20, 0, 0)) d\n\
               S := { p | p distance(30mm) c; p distance(30mm) d }\n\
               q := point hint((10, 20, 1))\nr := point hint((10, -20, 5))\nq in S\nr in S\n";
    let (e, sk, p) = curve(src);
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, |w| distance(w, [0.0; 3]) - 30.0);
    held(&sk, &p, |w| w[0] - 10.0);
    assert!(p.passes(sk.world_point(ent(&e, "r").i())));
    // from the point, the way the two statements' gradients turn, in the order written
    let (q, on) = (p.pts[0], sub(p.pts[1], p.pts[0]));
    let grads = cross(q, sub(q, [20.0, 0.0, 0.0]));
    assert!(dot(grads, on) > 0.9 * norm(grads) * norm(on));
}

/// The parameter starts at the point, and a disc's edge runs counter-clockwise from it.
#[test]
fn the_parameter_is_length_from_the_point_the_way_the_statements_give() {
    let (e, sk, p) = curve(BALL);
    let q = sk.world_point(ent(&e, "q").i());
    assert!(distance(p.pts[0], q) < 1e-9 && p.at[0] == 0.0);
    assert!(p.at.windows(2).all(|w| w[1] > w[0]));
    let o = [5.0, 5.0, 0.0];
    let turned: f64 = p.pts.windows(2).map(|w| cross(sub(w[0], o), sub(w[1], o))[2]).sum();
    assert!(turned > 0.0);
}

/// Nothing is chosen by a comparison: over a sweep of a dimension the start and the direction it
/// runs in move by little at every step, and the place a fixed length along does.
#[test]
fn a_small_change_moves_the_parameter_little() {
    let mut was: Option<[[f64; 3]; 2]> = None;
    for k in 0..40 {
        let s = 96.0 + 0.25 * k as f64;
        let (_, _, p) = curve(&ellipse(30.0, s, "(0, 45)"));
        let d = sub(p.pts[1], p.pts[0]);
        let now = [p.pts[0], d.map(|x| x / norm(d))];
        if let Some(was) = was {
            assert!(distance(was[0], now[0]) < 1.0, "the start jumped at {s}");
            assert!(distance(was[1], now[1]) < 0.1, "the direction jumped at {s}");
        }
        was = Some(now);
    }
}

#[test]
fn a_turn_ends_an_arc_where_it_says() {
    let src = format!("{FRONT}c := point in std.front\nfix((0, 0)) c\nfix((30, 0)) a\nfix((0, 30)) b\n\
                       S := {{ p | p distance(30mm) c; ccw(a, b, p) }}\n\
                       q := point in std.front hint((-20, -20))\nq in S\n");
    let (e, sk, p) = curve(&src);
    assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
    let (a, b) = (sk.world_point(ent(&e, "a").i()), sk.world_point(ent(&e, "b").i()));
    assert!(distance(p.pts[0], b) < 1e-6 && distance(p.pts[p.pts.len() - 1], a) < 1e-6);
    close_to(p.length(), 45.0 * std::f64::consts::PI, 1e-2);
    // behind the point is negative, on from it positive
    assert!(p.at[0] < 0.0 && *p.at.last().unwrap() > 0.0 && p.at.contains(&0.0));
}

/// A body stating an equality beside a bound is stated as written ([0.205], [0.287]): a curve, and
/// where on it, whether the bound is its own or another set's.
#[test]
fn a_bound_beside_an_equality_ends_a_curve() {
    for near in ["p distance(<= 30mm) b", "p in near"] {
        let src = format!("{FRONT}fix((0, 0)) a\nfix((30, 0)) b\n\
                           near := {{ p | p distance(<= 30mm) b }}\n\
                           S := {{ p | p distance(30mm) a; {near} }}\n\
                           q := point in std.front hint((20, 5))\nq in S\n");
        let (e, sk, p) = curve(&src);
        let q = sk.world_point(ent(&e, "q").i());
        assert!((norm(q) - 30.0).abs() < 1e-6, "{near}: the equality holds, {q:?}");
        assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
        // sixty degrees each side of `b`
        close_to(p.length(), 20.0 * std::f64::consts::PI, 1e-2);
    }
}

/// What a set's body says through another set, or through a word, is said of the set's own point:
/// the circle two spheres meet in, its second sphere by either.
#[test]
fn a_set_through_a_set_or_a_word_is_the_same_set() {
    for (made, said) in [
        ("T := { p | p distance(30mm) d }\n", "p in T"),
        ("p off(r) o := { p distance(r) o }\n", "p off(r: 30mm) d"),
    ] {
        let src = format!("c := point\nd := point\nfix((0, 0, 0)) c\nfix((20, 0, 0)) d\n{made}\
                           S := {{ p | p distance(30mm) c; {said} }}\n\
                           q := point hint((10, 20, 1))\nq in S\n");
        let (_, sk, p) = curve(&src);
        assert_eq!(sk.set_uses[0].rows.len(), 2, "{said}");
        assert_eq!((sk.set_uses[0].set.as_str(), p.ends), ("S", Ends::Closed), "{said}");
        close_to(p.length(), std::f64::consts::TAU * 800f64.sqrt(), 1e-2);
    }
}

/// Two lines beside one: the piece the point is on runs on, and the other is found and said.
#[test]
fn another_piece_is_said_and_not_drawn() {
    let src = format!("{FRONT}fix((0, 0)) a\nfix((40, 0)) b\nl := line(a, b)\n\
                       S := {{ p | p distance(10mm) l }}\nq := point in std.front hint((5, 15))\n\
                       q in S\n");
    let (e, sk, p) = curve(&src);
    assert_eq!(p.ends, Ends::Open { back: Stop::Past, on: Stop::Past });
    held(&sk, &p, |w| w[2] - 10.0);
    let other = elsewhere(&sk, 0, &p).expect("the line below");
    close_to(other[2], -10.0, 1e-6);
    let lines = said(&e, &sk);
    assert!(lines[0].contains("runs on both ways, drawn from `q`"), "{lines:?}");
    assert!(lines[0].contains("a point put on it there draws that piece"), "{lines:?}");
    // a point on each draws both
    let both = src + "r := point in std.front hint((5, -15))\nr in S\n";
    let (_, sk) = read_solved(&both);
    assert_eq!(pieces(&sk).len(), 2);
}

/// As far from one line as from another square to it: two lines, crossing.
#[test]
fn a_crossing_is_refused_with_its_place() {
    let src = format!("{FRONT}d := point in std.front\nfix((0, 0)) a\nfix((40, 0)) b\nfix((0, 40)) d\n\
        S := {{ p |\n  f := point\n  g := point\n  l := line(a, b)\n  m := line(a, d)\n  \
        f coincident l\n  g coincident m\n  i := line(p, f)\n  j := line(p, g)\n  \
        i perpendicular l\n  j perpendicular m\n  i equal j\n}}\n\
        q := point in std.front hint((10, 12))\nq in S\n");
    let (e, sk, p) = only(&src);
    let Err(Why::Crossing(w)) = p else { panic!("{p:?}") };
    assert!(norm(w) < 1e-4, "{w:?}");
    assert!(said(&e, &sk)[0].contains("at (0mm, 0mm) nothing says which way it goes on"));
}

#[test]
fn a_surface_and_a_lone_place_are_no_curves() {
    let (e, sk, p) = only("c := point\nfix((0, 0, 0)) c\nS := { p | p distance(30mm) c }\n\
                           q := point hint((10, 20, 0))\nq in S\n");
    assert_eq!(p, Err(Why::Surface));
    assert_eq!(said(&e, &sk), ["set S: a closed surface, drawn from `q`"]);
    // and one whose body makes a point of its own: a cylinder by its foot on the axis
    let (_, _, p) = only("a := point\nb := point\nfix((0, 0, 0)) a\nfix((10, 0, 30)) b\n\
                          ax := line(a, b)\nS := { p |\n  f := point\n  f coincident ax\n  \
                          g := line(p, f)\n  g perpendicular ax\n  p distance(12mm) f\n}\n\
                          q := point hint((14, 3, 9))\nq in S\n");
    assert_eq!(p, Err(Why::Surface));
    // and one measured from a set whose number is no distance, which is read by a foot on it
    let (_, _, p) = only("a := point\nb := point\nfix((0, 0, 0)) a\nfix((0, 0, 30)) b\n\
                          ax := line(a, b)\nC := { p |\n  g := line(a, p)\n  ax angle(<= 30deg) g\n}\n\
                          S := { p | p distance(2mm) C }\n\
                          q := point hint((14, 3, 19))\nq in S\n");
    assert_eq!(p, Err(Why::Surface));
    let (_, _, p) = only("c := point\nd := point\nfix((0, 0, 0)) c\nfix((10, 0, 0)) d\n\
                          S := { p | p distance(20mm) c; p distance(10mm) d }\n\
                          q := point hint((20, 0, 0))\nq in S\n");
    assert_eq!(p, Err(Why::Alone));
}

/// **A line the body makes turns as the point goes round**, and what says a point is on it, or
/// another line parallel to it, is read across it as it stands there: a quarter turn on from where
/// the drawing stands, neither says less than it did.
#[test]
fn a_line_that_turns_with_the_point_holds_it_all_the_way_round() {
    let n = [3.0, 5.0, 30.0];
    for says in ["p coincident l", "k := line(c, p)\n  k parallel l"] {
        let (_, sk, p) = curve(&format!("c := point\nd := point\nfix((0, 0, 0)) c\nfix((3, 5, 30)) d\n\
            ax := line(c, d)\nS := {{ p |\n  m := point hint((10, 1, 0))\n  l := line(c, m)\n  \
            c distance(10mm) m\n  l perpendicular ax\n  {says}\n  p distance(20mm) c\n}}\n\
            q := point hint((19, 3, 0))\nq in S\n"));
        assert_eq!(p.ends, Ends::Closed);
        held(&sk, &p, |w| norm(w) - 20.0);
        held(&sk, &p, |w| dot(w, n) / norm(n));
        close_to(p.length(), std::f64::consts::TAU * 20.0, 1e-2);
    }
}

/// **An arc the body draws** goes with the point, its ends held to its circle by rows no statement
/// wrote: the point on an arc about a fixed centre goes round it, and the centre of one that touches
/// a line and ends at a point runs along the parabola they give.
#[test]
fn an_arc_the_body_draws_goes_with_the_point() {
    let (_, sk, p) = curve("use std\nuse std.place (horizontal)\no := point in std.front\nfix((0, 0)) o\nS := { p |\n  \
        s := point in std.front hint((20, 0))\n  a := arc(o, s, p)\n  l := line(o, s)\n  \
        horizontal l\n  radius(30mm) a\n}\nq := point in std.front hint((3, 29))\nq in S\n");
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, |w| norm(w) - 30.0);
    close_to(p.length(), std::f64::consts::TAU * 30.0, 1e-2);

    let (_, sk, p) = curve(&format!("{FRONT}f := point in std.front\nfix((-50, 0)) a\n\
        fix((50, 0)) b\nfix((0, 20)) f\nl := line(a, b)\nS := {{ p |\n  \
        t := point in std.front hint((5, 0))\n  k := arc(p, t, f)\n  t coincident l\n  \
        l tangent(at: t) k\n}}\nq := point in std.front hint((3, 10))\nq in S\n"));
    assert_eq!(p.ends, Ends::Open { back: Stop::Past, on: Stop::Past });
    // the front stands on x and z
    held(&sk, &p, |w| distance(w, [0.0, 0.0, 20.0]) - w[2]);
}

/// **An axis the body makes** is of unit length and stands in one place on it, by rows no statement
/// wrote, and turns or goes with the point whichever way round it was seeded.
#[test]
fn an_axis_the_body_makes_turns_with_the_point() {
    let from = "use std\nc := point\nd := point\nfix((0, 0, 0)) c\nfix((3, 5, 30)) d\nl := line(c, d)\n";
    let n = scale([3.0, 5.0, 30.0], 1.0 / norm([3.0, 5.0, 30.0]));
    for dir in ["(1, 0.1, 0)", "(-1, -0.1, 0)"] {
        let (_, sk, p) = curve(&format!("{from}S := {{ p |\n  n := axis hint(dir: {dir})\n  \
            n perpendicular l\n  c coincident n\n  p coincident n\n  p distance(20mm) c\n}}\n\
            q := point hint((19, 3, 0))\nq in S\n"));
        assert_eq!(p.ends, Ends::Closed);
        held(&sk, &p, |w| norm(w) - 20.0);
        held(&sk, &p, |w| dot(w, n));
        close_to(p.length(), std::f64::consts::TAU * 20.0, 1e-2);
    }
    // a cylinder by an axis along it, met by a level plane, and as a surface
    let round = "S := { p |\n  n := axis hint(dir: (0, 0.1, 1))\n  n parallel l\n  p coincident n\n  \
                 h := point hint((11, 0, 0))\n  h coincident n\n  g := line(c, h)\n  \
                 g perpendicular n\n  c distance(12mm) h\n}\n";
    let off = |w: [f64; 3]| norm(sub(w, scale(n, dot(w, n)))) - 12.0;
    let (_, sk, p) = curve(&format!("{from}{round}P := plane(u: std.x, v: std.y)\n\
                                     q := point in P hint((12, 1))\nq in S\n"));
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, off);
    let (_, sk, p) = only(&format!("{from}{round}q := point hint((12, 1, 3))\nq in S\n"));
    assert_eq!(p, Err(Why::Surface));
    let found = sheets(&sk);
    let s = found[0].1.as_ref().as_ref().expect("a surface");
    assert!(s.pts.len() > 100 && s.pts.iter().all(|&w| off(w).abs() <= 4.0 * HELD * sk.extent()));
}

/// An arc over points in space is drawn in a plane through them, which turns as the point goes.
#[test]
fn a_body_that_draws_in_a_plane_of_its_own_is_refused_by_name() {
    let (_, _, p) = only("c := point\nd := point\nfix((0, 0, 0)) c\nfix((3, 5, 30)) d\nS := { p |\n  \
        s := point hint((20, 0, 1))\n  a := arc(c, s, p)\n  radius(25mm) a\n  d distance(25mm) p\n  \
        d distance(28mm) s\n}\nq := point hint((3, 20, 14))\nq in S\n");
    let Err(Why::Unread(said)) = p else { panic!("{p:?}") };
    assert_eq!(said, "its body draws in a plane of its own, which turns as the point goes");
}

/// The cone of a half-angle of 30 degrees about the line from `apex` to the middle of the drawing,
/// and a set 2mm from it, read in the plane `z = 0`.
fn off_a_cone(apex: &str, from: &str, seed: (f64, f64)) -> String {
    format!("use std\nuse std.place (vertical)\na := point\nb := point\nfix({apex}) a\nfix((0, 0, 0)) b\nax := line(a, b)\n\
             C := {{ p |\n  g := line(a, p)\n  ax angle(<= 30deg) g\n}}\n\
             S := {{ p | p distance(2mm) {from} }}\nP := plane(u: std.x, v: std.y)\n\
             q := point in P hint({seed:?})\nq in S\n")
}

/// Twice the area a closed curve in `z = 0` runs round, positive counter-clockwise.
fn area(p: &Piece) -> f64 {
    p.pts.windows(2).map(|w| cross(w[0], w[1])[2]).sum()
}

/// **A distance from a set whose number is no distance** is read by a foot on it, square to it along
/// two directions there: the foot and both directions go round with the point, wherever the plane
/// they span turns, and the way round is one whichever axis the drawing gauged them by.
#[test]
fn a_set_offset_by_a_foot_is_traced_all_the_way_round() {
    let (cos, tan) = (30f64.to_radians().cos(), 30f64.to_radians().tan());
    for (from, r) in [("C", 30.0 * tan + 2.0 / cos), ("{ r | r not in C }", 30.0 * tan - 2.0 / cos)] {
        let mut ways = Vec::new();
        for k in 0..8 {
            let t = std::f64::consts::TAU * (k as f64 + 0.3) / 8.0;
            let seed = (r * t.cos(), r * t.sin());
            let (_, sk, p) = curve(&off_a_cone("(0, 0, -30)", from, seed));
            assert_eq!(p.ends, Ends::Closed);
            held(&sk, &p, |w| norm(w) - r);
            close_to(p.length(), std::f64::consts::TAU * r, 1e-2);
            ways.push(area(&p) > 0.0);
        }
        ways.dedup();
        assert_eq!(ways.len(), 1, "{from}: the way round is one, wherever it is started");
    }
    // leaning, no circle: the distance itself, read off the axis
    let (_, sk, p) = curve(&off_a_cone("(0, 12, -30)", "C", (14.0, 13.0)));
    let l = (12f64 * 12.0 + 900.0).sqrt();
    held(&sk, &p, |w| {
        let v = sub(w, [0.0, 12.0, -30.0]);
        let z = dot(v, [0.0, -12.0 / l, 30.0 / l]);
        (dot(v, v) - z * z).sqrt() * cos - z * 0.5 - 2.0
    });
    close_to(p.length(), 142.71316, 1e-2);
}

/// Where the foot comes to the cone's apex there is no plane for it to be square to.
#[test]
fn an_offset_set_is_refused_where_its_foot_has_no_way() {
    let src = off_a_cone("(0, 0, -30)", "C", (14.0, 0.0)).replace("point in P", "point in std.front");
    let (_, _, p) = only(&src);
    let Err(Why::Crossing(at)) = p else { panic!("{p:?}") };
    // 2mm square from the apex to the generator
    assert!(distance(at, [3f64.sqrt(), 0.0, -31.0]) < 0.1, "{at:?}");
}

/// A set of places on a drawn curve, or of a point the body puts on one: from end to end of it, over
/// every span of a spline, and round a curve that closes.
#[test]
fn a_place_on_a_curve_runs_to_the_curves_ends() {
    let spline = "use std\nuse std.place (vertical)\nin std.front {\n  a := point\n  b := point\n  c := point\n  d := point\n  \
                  e := point\n  f := point\n  g := point\n}\nfix((0, 0)) a\nfix((20, 30)) b\n\
                  fix((40, -30)) c\nfix((60, 30)) d\nfix((80, -20)) e\nfix((100, 40)) f\n\
                  fix((120, 0)) g\ns := spline(a, b, c, d, e, f, g)\n";
    let up = "S := { p |\n  h := point in std.front hint((40, 0))\n  h coincident s\n  k := line(h, p)\n  \
              vertical k\n  p distance(5mm) h\n}\nq := point in std.front hint((60, 5))\nq in S\n";
    let on = "S := { p | p coincident s }\nq := point in std.front hint((40, 0))\nq in S\n";
    let mut lengths = Vec::new();
    for (body, rise) in [(on, 0.0), (up, 5.0)] {
        let (_, _, p) = curve(&format!("{spline}{body}"));
        assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
        let mut ends = [p.pts[0], *p.pts.last().unwrap()];
        ends.sort_by(|a, b| a[0].total_cmp(&b[0]));
        for (at, x) in ends.iter().zip([0.0, 120.0]) {
            // the front stands on x and z
            assert!(distance(*at, [x, 0.0, rise]) < 1e-5, "{at:?}");
        }
        lengths.push(p.length());
    }
    close_to(lengths[0], lengths[1], 1e-2);

    let lobe = "use std\ncomponent Lobe(o: point, a: Length, b: Length, u: Angle) {\n  \
                p := point(x: o.x + (a + b*cos(3*u))*cos(u), y: o.y + (a + b*cos(3*u))*sin(u))\n}\n\
                o := point in std.front\nfix((0, 0)) o\n\
                lobe := trace(Lobe(o, a: 30mm, b: 5mm).p over u in (0, 360))\n\
                S := { p | p coincident lobe }\nq := point in std.front hint((-25, -3))\nq in S\n";
    let (_, _, p) = curve(lobe);
    assert_eq!(p.ends, Ends::Closed);
    close_to(p.length(), 199.84482, 1e-2);
}

/// Points on one curve of places draw it once, wherever along it each stands.
#[test]
fn two_places_on_one_curve_draw_it_once() {
    let (_, sk) = read_solved(&format!("{FRONT}c := point in std.front\nd := point in std.front\n\
        fix((0, 0)) a\nfix((30, 40)) b\nfix((60, -40)) c\nfix((90, 0)) d\ns := spline(a, b, c, d)\n\
        S := {{ p | p coincident s }}\nq := point in std.front hint((10, 9))\nq in S\n\
        r := point in std.front hint((80, -9))\nr in S\n"));
    assert_eq!((sk.set_uses.len(), pieces(&sk).len()), (2, 1));
}

/// A point drawn in a frame with axes of its own is read along them, where the frame stands.
#[test]
fn a_point_in_a_frame_is_read_along_its_axes() {
    let src = "use std\nf := frame\nfix(dir == (0, 1, 0)) f.u\nfix(dir == (0, 0, 1)) f.v\n\
               fix(origin == (10, 20, 30)) f\nc := point\nd := point\nfix((10, 20, 30)) c\n\
               fix((30, 20, 30)) d\nS := { p | p distance(30mm) c; p distance(30mm) d }\n\
               q := point in f hint((20, 20, 10))\nq in S\n";
    let (e, sk, p) = curve(src);
    assert!(sk.points[ent(&e, "q").i()].chart.is_some(), "along the frame's axes");
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, |w| w[0] - 20.0);
    close_to(p.length(), std::f64::consts::TAU * 800f64.sqrt(), 1e-2);
    assert!(distance(p.pts[0], sk.world_point(ent(&e, "q").i())) < 1e-6);
}

/// A tangency's contact is a point on the set; where it stands on its line is none of the set's.
#[test]
fn a_tangency_reads_the_set_at_its_contact() {
    let (_, _, p) = only("use std\nc := point\nfix((0, 0, 0)) c\nS := { p | p distance(20mm) c }\n\
                          P := plane(u: std.x, v: std.y)\na := point in P hint((-30, 22))\n\
                          b := point in P hint((30, 25))\nl := line(a, b)\nl tangent S\n");
    assert_eq!(p, Err(Why::Surface));
}

#[test]
fn a_side_or_a_claim_puts_no_point_on_a_set() {
    let src = BALL.replace("q in S", "q in { p | p distance(<= 40mm) c }\nq in S\nclaim q in S");
    let (_, sk) = read_solved(&src);
    let drawn: Vec<&str> = pieces(&sk).iter().map(|(i, _)| sk.set_uses[*i].set.as_str()).collect();
    assert_eq!(drawn, ["S"]);
}

/// The drawing carries it: the scenes, the sheet, a document saved and read, and a copy.
#[test]
fn a_traced_set_is_drawn_saved_and_copied() {
    use gcs_core::overview::{scene3d_of, scene_with, Layer, Part};
    let (e, sk) = read_solved(BALL);
    let piece = traced(&sk, 0);
    let pts = piece.as_ref().as_ref().unwrap().pts.clone();
    let of = |sk: &Sketch| -> Vec<Vec<[f64; 3]>> {
        let items = scene3d_of(sk, 0.0, Layer::Datums);
        items.into_iter().filter(|i| i.what == Part::Set).map(|i| i.pts).collect()
    };
    assert_eq!(of(&sk), vec![pts.clone()]);
    assert!(scene_with(&sk, 1.0, 0.4, 0.3, false).items.iter().any(|i| i.what == Part::Set));
    assert!(gcs_core::svg::render(&sk, 400.0).matches("<polyline").count() >= 1);
    let back = gcs_core::io::from_json(&gcs_core::io::to_json(&sk)).unwrap();
    assert_eq!(back.set_uses.len(), 1);
    assert_eq!(of(&back).len(), 1);
    let (copy, _) = gcs_core::graft::rebuild(&sk, &|_| true, &[]);
    assert_eq!(of(&copy), vec![pts]);
    // short of a statement it is of a larger set, so it goes
    // and one read by a foot and the directions it is square to
    let (_, cone) = read_solved(&off_a_cone("(0, 0, -30)", "C", (14.0, 13.0)));
    let was = traced(&cone, 0).as_ref().clone().unwrap().length();
    let read = gcs_core::io::from_json(&gcs_core::io::to_json(&cone)).unwrap();
    let (kept, _) = gcs_core::graft::rebuild(&cone, &|_| true, &[]);
    for sk in [&read, &kept] {
        close_to(traced(sk, 0).as_ref().clone().unwrap().length(), was, 1e-6);
    }
    let (less, _) = gcs_core::graft::rebuild(&sk, &|_| true, &[sk.set_uses[0].rows[0]]);
    assert!(less.set_uses.is_empty());
    // and with its point out of sight, it is
    let mut hidden = sk.clone();
    hidden.set_hidden([ent(&e, "q")], []);
    assert!(of(&hidden).is_empty());
}

/// The one surface a drawing shows.
fn surface(src: &str) -> (Elaborated, Sketch, Sheet) {
    let (e, sk) = read_solved(src);
    let found = sheets(&sk);
    assert_eq!(found.len(), 1, "one surface drawn: {:?}", said(&e, &sk));
    let sheet = found[0].1.as_ref().clone().expect("a surface");
    (e, sk, sheet)
}

/// Its area, each corner having been held to `f` and each triangle to face the way its corners say;
/// and how many of its edges one triangle has, none having more than two.
fn covered(sk: &Sketch, s: &Sheet, f: impl Fn([f64; 3]) -> f64) -> (f64, usize) {
    for &w in &s.pts {
        assert!(f(w).abs() <= 4.0 * HELD * sk.extent().max(30.0), "{w:?} is off by {}", f(w));
    }
    let mut edges = std::collections::BTreeMap::new();
    let mut area = 0.0;
    for t in &s.tris {
        let p = t.map(|i| s.pts[i as usize]);
        let face = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        assert!(t.iter().all(|&i| dot(face, s.normals[i as usize]) > 0.0));
        area += 0.5 * norm(face);
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    assert!(edges.values().all(|&n| n <= 2));
    (area, edges.values().filter(|&&n| n == 1).count())
}

const TAU: f64 = std::f64::consts::TAU;
const AXIS: &str = "a := point\nb := point\nfix((0, 0, -30)) a\nfix((0, 0, 0)) b\nax := line(a, b)\n";

#[test]
fn a_surface_that_closes_is_meshed_whole_and_shut() {
    // larger than the drawing: a closed one is drawn whole, as a closed curve is
    let (_, sk, s) = surface("c := point\nfix((0, 0, 0)) c\nS := { p | p distance(30mm) c }\n\
                              q := point hint((10, 20, 0))\nq in S\n");
    let (area, open) = covered(&sk, &s, |w| norm(w) - 30.0);
    assert!(s.closed() && open == 0);
    close_to(area, 2.0 * TAU * 900.0, 25.0);
    // the way the distance grows: outward
    assert!(s.pts.iter().zip(&s.normals).all(|(&p, &n)| dot(p, n) > 29.9));
}

/// The drawing's size is measured where it stands: this one is a line on the page.
#[test]
fn a_bound_ends_a_surface_where_it_says() {
    let (e, sk, s) = surface("c := point\nd := point\nfix((0, 0, 0)) c\nfix((0, 0, 20)) d\n\
                              N := { p | p distance(<= 30mm) d }\n\
                              S := { p | p distance(30mm) c; p in N }\n\
                              q := point hint((0, 1, 30))\nq in S\n");
    let (area, open) = covered(&sk, &s, |w| norm(w) - 30.0);
    // a cap 20mm high
    close_to(area, TAU * 30.0 * 20.0, 10.0);
    assert!(s.bound && !s.past && s.lost.is_empty() && open > 0);
    assert!(s.pts.iter().all(|&w| distance(w, [0.0, 0.0, 20.0]) <= 30.0 + 1e-6));
    assert_eq!(said(&e, &sk), ["set S: a surface with an edge, drawn from `q`"]);
}

/// What a body makes goes with each corner: a cylinder by its foot on the axis, cut at the
/// drawing's reach of the point.
#[test]
fn a_surface_whose_body_makes_points_is_meshed() {
    let (e, sk, s) = surface(&format!(
        "{AXIS}S := {{ p |\n  f := point\n  f coincident ax\n  g := line(p, f)\n  \
         g perpendicular ax\n  p distance(12mm) f\n}}\nq := point hint((14, 3, -9))\nq in S\n"));
    let (_, open) = covered(&sk, &s, |w| w[0].hypot(w[1]) - 12.0);
    assert!(s.past && !s.bound && s.lost.is_empty() && open > 0);
    // both sides of it, though the point is on one
    let q = sk.world_point(ent(&e, "q").i());
    assert!(s.passes([-q[0], -q[1], q[2]]));
    assert_eq!(said(&e, &sk), ["set S: a surface that runs on, drawn from `q`"]);
}

/// Where the set comes to a point nothing is drawn across it, and the place is said.
#[test]
fn a_cones_apex_is_left_open_and_said() {
    let (e, sk, s) = surface(&format!(
        "{AXIS}S := {{ p | g := line(a, p); ax angle(30deg) g; p distance(<= 20mm) a }}\n\
         q := point hint((6, 1, -20))\nq in S\n"));
    let (area, _) = covered(&sk, &s, |w| w[0].hypot(w[1]) - (w[2] + 30.0) / 3f64.sqrt());
    assert!(s.bound && !s.past && !s.lost.is_empty());
    assert!(s.lost.iter().all(|&w| distance(w, [0.0, 0.0, -30.0]) < 10.0));
    let whole = TAU / 2.0 * 400.0 * 0.5;
    assert!(area < whole && area > 0.9 * whole, "{area} of {whole}");
    assert!(said(&e, &sk)[0].contains("left open near"), "{:?}", said(&e, &sk));
}

/// A second point on one surface draws it once; one on a part of it far off is said to be another.
#[test]
fn a_surface_is_drawn_once_however_many_points_stand_on_it() {
    let two = |r: &str| format!("c := point\nfix((0, 0, 0)) c\nS := {{ p | p distance(30mm) c }}\n\
                                 q := point hint((10, 20, 0))\nq in S\n{r}");
    let (e, sk, _) = surface(&two("r := point hint((-10, -20, 5))\nr in S\n"));
    assert_eq!(said(&e, &sk).len(), 1);
}

/// The scene carries it as triangles with a normal at each corner, while its point is shown.
#[test]
fn a_surface_is_in_the_scene_as_triangles() {
    use gcs_core::overview::{scene3d_of, scene_with, Layer, Part};
    let (e, mut sk, s) = surface("c := point\nfix((0, 0, 0)) c\nS := { p | p distance(30mm) c }\n\
                                  q := point hint((10, 20, 0))\nq in S\n");
    let drawn = |sk: &Sketch| -> Vec<_> {
        scene3d_of(sk, 0.0, Layer::Datums).into_iter().filter(|i| i.what == Part::Surface).collect()
    };
    let it = &drawn(&sk)[0];
    assert_eq!((&it.pts, it.mesh.as_ref()), (&s.pts, Some(&(s.normals.clone(), s.tris.clone()))));
    let flat = scene_with(&sk, 1.0, 0.4, 0.3, true);
    assert_eq!(flat.items.iter().filter(|i| i.what == Part::Surface).count(), s.tris.len());
    sk.set_hidden([ent(&e, "q")], []);
    assert!(drawn(&sk).is_empty());
}

/// A line of length `len` from `from`, drawn at the angle `th` and stated tangent to the ellipse of
/// semi-axes 50 and 40: whether it solves, and where it comes to stand.
fn touching(from: (f64, f64), len: f64, th: f64) -> Option<f64> {
    let (x, y) = from;
    let set = ellipse(30.0, 100.0, "(0, 45)").replace("q := point in std.front hint((0, 45))\nq in S\n", "");
    let e = crate::common::read(&format!(
        "{set}u := point in std.front\nfix(({x}, {y})) u\n\
         v := point in std.front hint(({}, {}))\nu distance({len}mm) v\nl := line(u, v)\nl tangent S\n",
        x + len * th.cos(), y + len * th.sin()));
    let mut sk = e.sketch.clone();
    if !gcs_core::solve::solve(&mut sk, Default::default()).success {
        return None;
    }
    let v = sk.world_point(ent(&e, "v").i());
    Some((v[2] - y).atan2(v[0] - x))
}

/// The angle between two lines' ways, either way along.
fn between(a: f64, b: f64) -> f64 {
    let half = TAU / 4.0;
    ((a - b + half).rem_euclid(TAU / 2.0) - half).abs()
}

/// **A line stated tangent to a set turns to a tangent near it as drawn**: the contact starts where the
/// traced curve runs along the line, and what the body makes with it.  From the line's middle, 103 of
/// these 288 did not solve and 64 turned to the farther tangent of the two there are.
#[test]
fn a_tangent_line_starts_where_the_set_runs_along_it() {
    let (mut unsolved, mut farther) = (Vec::new(), 0);
    for from in [(-80.0, 0.0), (-80.0, 60.0), (0.0, 90.0), (-60.0, -70.0)] {
        // the two ways out of it that touch the ellipse: its support's distance is the line's
        let (x, y): (f64, f64) = from;
        let off = |t: f64| (x * t.sin() - y * t.cos()).powi(2)
            - (50.0 * t.sin()).powi(2) - (40.0 * t.cos()).powi(2);
        let step = TAU / 2.0 / 7200.0;
        let ways: Vec<f64> = (0..7200).map(|k| (k as f64 + 0.5) * step)
            .filter(|t| off(t - 0.5 * step) * off(t + 0.5 * step) < 0.0).collect();
        assert_eq!(ways.len(), 2);
        for len in [60.0, 160.0, 400.0] {
            for k in 0..24 {
                let th = TAU * k as f64 / 24.0 + 0.05;
                let Some(to) = touching(from, len, th) else {
                    unsolved.push((from, len, k));
                    continue;
                };
                let near = |t: f64| ways.iter().map(|&w| between(w, t)).fold(f64::INFINITY, f64::min);
                assert!(near(to) < 1e-3, "not a tangent: {from:?} {len} {k}");
                farther += usize::from(between(to, th) > near(th) + 2e-3);
            }
        }
    }
    assert!(unsolved.is_empty(), "{unsolved:?}");
    assert!(farther <= 17, "{farther} turned to the farther tangent");
}

// -- sets of an envelope's points -------------------------------------------------------------------

/// A cylinder carried round an axis it is parallel to, 30 from it: its envelope's outer sheet stands
/// 35 from the axis and is met, at the roll `t`, on the bearing `t`.
const CARRIED: &str = "use std
use std.sets
use std.motion (spins, turns)
o := point hint((0, 0, 0))
z := point hint((0, 0, 10))
fix((0, 0, 0)) o
fix((0, 0, 10)) z
ax := line(o, z)
c1 := point hint((30, 0, -5))
c2 := point hint((30, 0, 5))
fix((30, 0, -5)) c1
fix((30, 0, 5)) c2
cax := line(c1, c2)
cyl := std.sets.Cylinder(cax, r: 5mm)
turn := frame
turn turns(1) ax
flank := envelope(boundary(cyl) over t in (-30deg, 30deg), under: turn)
";

/// A rack's flat flank, 20 degrees from square, rolled on a circle of 20: the envelope is the
/// involute of the circle of `20 cos 20`.
const INVOLUTE: &str = "use std
use std.sets
use std.motion (slides, turns)
o := point
z := point hint((0, 0, 10))
fix((0, 0, 0)) o
fix((0, 0, 10)) z
ax := line(o, z)
g := point hint((0, 20, 0))
fix((0, 20, 0)) g
g2 := point hint((10, 20, 0))
fix((10, 20, 0)) g2
way := line(g, g2)
n := point hint((9.4, 23.4, 0))
fix((9.396926207859084, 23.420201433256687, 0)) n
norm := line(g, n)
rack := std.sets.HalfSpace(g, norm, d: 0mm)
turn := frame
turn turns(-1) ax
slide := frame
slide slides(2 * pi * 20mm) way
flank := envelope(boundary(rack) over t in (-30deg, 30deg), under: slide, seen_from: turn)
";

/// The section of an envelope by a view, whole: it is not held to the roll `over` states, and an
/// interval of the contact's own roll ends it.
#[test]
fn an_envelopes_section_runs_past_its_roll_until_an_interval_ends_it() {
    let sec = |how: &str| curve(&format!("{CARRIED}S := {{ q | q coincident{how} flank }}\nq := \
        point in std.top hint((34, 9))\nfix(y == 10) q\nq in S\n"));
    let on = |w: [f64; 3]| w[0].hypot(w[1]) - 35.0;
    let (_, sk, p) = sec("");
    assert_eq!(p.ends, Ends::Closed);
    held(&sk, &p, on);
    close_to(p.length(), TAU * 35.0, 1e-2);
    let (_, sk, p) = sec("(t in (-30deg, 30deg))");
    assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
    held(&sk, &p, on);
    close_to(p.length(), TAU * 35.0 / 6.0, 1e-3);
    let mut ends = [p.pts[0], p.pts[p.pts.len() - 1]].map(|w| w[1].atan2(w[0]).to_degrees());
    ends.sort_by(f64::total_cmp);
    close_to(ends[0], -30.0, 1e-5);
    close_to(ends[1], 30.0, 1e-5);
}

/// In space the same set is the sheet itself, over the interval.
#[test]
fn an_envelopes_sheet_is_drawn_over_an_interval_of_its_roll() {
    let (_, sk, s) = surface(&format!("{CARRIED}S := {{ q | q coincident(t in (-30deg, 30deg)) \
        flank }}\nq := point hint((34, 9, 2))\nfix(y == 10, z == 2) q\nq in S\n"));
    assert!(s.bound && s.pts.len() > 50);
    for &w in &s.pts {
        assert!((w[0].hypot(w[1]) - 35.0).abs() <= 4.0 * HELD * sk.extent().max(35.0), "{w:?}");
        assert!(w[1].atan2(w[0]).to_degrees().abs() <= 30.0 + 1e-4, "{w:?}");
    }
}

/// Every place on a rack's flank is on the one involute.  It comes to a point on its base circle,
/// which is refused by name with the place, and an interval that stops short of it draws it.
#[test]
fn an_envelopes_section_is_the_involute_and_stops_at_its_cusp() {
    let sec = |how: &str| only(&format!("{INVOLUTE}q := point in std.top hint((0.5, 21))\no \
        distance(21mm) q\nS := {{ q | q coincident{how} flank }}\nq in S\n"));
    let base = 20.0 * (TAU / 18.0).cos();
    let (_, sk, p) = sec("(t in (0deg, 30deg))");
    let p = p.expect("a curve");
    assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
    // the bearing its string leaves the base circle at is the string's length over the radius
    let start = |w: [f64; 3]| {
        let s = (w[0] * w[0] + w[1] * w[1] - base * base).sqrt() / base;
        (-w[0]).atan2(w[1]) - (s - s.atan())
    };
    let at = start([0.0, 20.0, 0.0]);
    held(&sk, &p, |w| base * (start(w) - at));
    let r = p.pts.iter().map(|w| w[0].hypot(w[1])).fold(f64::INFINITY, f64::min);
    close_to(r, 20.0, 1e-6);
    for how in ["", "(t in (-30deg, 30deg))"] {
        let (_, _, p) = sec(how);
        let Err(Why::Crossing(w)) = p else { panic!("{p:?}") };
        close_to(w[0].hypot(w[1]), base, 1e-3);
    }
}

/// The points two surfaces meet at as they turn are a curve in space: the path of contact, as long
/// as the meshing says it is.
#[test]
fn a_meshings_points_are_its_path_of_contact() {
    let (_, _, p) = only_of(&crate::bounded_places::meshed("Path := { q | q coincident(t in \
        (-20deg, 20deg)) contact }\nQ in Path\nfix(x == 0) Q\n"), "Path");
    assert_eq!(p.ends, Ends::Open { back: Stop::Bound, on: Stop::Bound });
    close_to(p.length(), 16.7772, 1e-3);
}

/// The section of a set by name, where a drawing has others.
fn only_of(src: &str, name: &str) -> (Elaborated, Sketch, Piece) {
    let (e, sk) = read_solved(src);
    let i = sk.set_uses.iter().position(|u| u.set == name).expect("the set");
    let p = traced(&sk, i).as_ref().clone().expect("a curve");
    (e, sk, p)
}
