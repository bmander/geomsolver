//! A set drawn from a point on it (§6.21, #106): the curve is found from the predicate and held to
//! it, and nothing recognises a shape.  Each case is measured against what the set is known to be.

use crate::common::{ent, read_solved};
use gcs_core::program::Elaborated;
use gcs_core::model::Sketch;
use gcs_core::report::set_texts;
use gcs_core::set_trace::{elsewhere, pieces, traced, Ends, Piece, Stop, Why, HELD};
use gcs_core::space::{cross, distance, dot, norm, sub};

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
fn a_surface_and_a_lone_place_are_refused_by_name() {
    let (e, sk, p) = only("c := point\nfix((0, 0, 0)) c\nS := { p | p distance(30mm) c }\n\
                           q := point hint((10, 20, 0))\nq in S\n");
    assert_eq!(p, Err(Why::Surface));
    assert!(said(&e, &sk)[0].starts_with("set S: not drawn: it is no curve"));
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
    assert!(matches!(&p, Err(Why::Unread(m)) if m.contains("which way another set runs")), "{p:?}");
    let (_, _, p) = only("c := point\nd := point\nfix((0, 0, 0)) c\nfix((10, 0, 0)) d\n\
                          S := { p | p distance(20mm) c; p distance(10mm) d }\n\
                          q := point hint((20, 0, 0))\nq in S\n");
    assert_eq!(p, Err(Why::Alone));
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
    let (less, _) = gcs_core::graft::rebuild(&sk, &|_| true, &[sk.set_uses[0].rows[0]]);
    assert!(less.set_uses.is_empty());
    // and with its point out of sight, it is
    let mut hidden = sk.clone();
    hidden.set_hidden([ent(&e, "q")], []);
    assert!(of(&hidden).is_empty());
}
