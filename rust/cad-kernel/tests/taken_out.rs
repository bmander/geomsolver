//! **Rounds taken out** (`taken_out::taken_out`, contract/offsets.md): the rounds of a solid left out
//! and the hole closed by the faces round it alone. Each solid is rounded by the kernel, its rounds
//! taken out, and held to the one it was before: its volume, its faces, its corners; and what does
//! not close is refused, saying so.
use cad_kernel::boolean::{combined, Op};
use cad_kernel::build::{block, prism, sphere, Profile, ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance, BSpline, Surface, V};
use cad_kernel::props::volume;
use cad_kernel::rounds::rounded;
use cad_kernel::taken_out::taken_out;
use cad_kernel::topo::Brep;
use std::sync::Arc;

use crate::brep::rod;
use crate::brep_offset::faces_through as through;

/// The edges of `b` whose middle passes `at`.
fn edges(b: &Brep, at: &dyn Fn(V) -> bool) -> Vec<usize> {
    (0..b.edges().len()).filter(|&e| { let e = &b.edges()[e]; at(e.point(0.5 * (e.t[0] + e.t[1]), b.vertices())) }).collect()
}

/// The faces of `b` its rounding made, by their names: a filling piece's flat ends too.
fn new_faces(b: &Brep) -> Vec<usize> { (0..b.faces().len()).filter(|&f| !b.faces()[f].name.to_string().starts_with("wall")).collect() }

/// `b` with its rounds taken out again, as `round` rounds it, is `b`.
fn comes_back(what: &str, b: &Brep, rounds: usize, round: &dyn Fn(&Brep, f64) -> Brep) {
    let mut b = b.clone();
    b.rename_faces(|i, n| *n = format!("wall {i}").into());
    let tol = tolerance(b.size());
    let round = round(&b, tol);
    let gone = new_faces(&round);
    assert_eq!(gone.len(), rounds, "{what}: {:?}", round.faces().iter().map(|f| f.name.to_string()).collect::<Vec<_>>());
    let out = taken_out(&round, &gone, tol).unwrap_or_else(|e| panic!("{what}: {e}"));
    out.check(tol).unwrap_or_else(|e| panic!("{what}: {e}"));
    let (v, w) = (volume(&out), volume(&b));
    assert!((v - w).abs() <= 1e-8 * w, "{what}: {v} against {w}, rounded {}", volume(&round));
    assert_eq!((out.faces().len(), out.vertices().len()), (b.faces().len(), b.vertices().len()), "{what}: {:?}",
        out.faces().iter().map(|f| f.name.to_string()).collect::<Vec<_>>());
}

/// The straight edges `at` of a solid, rounded to `r` together.
fn straight(at: impl Fn(V) -> bool, r: f64) -> impl Fn(&Brep, f64) -> Brep {
    move |b, tol| rounded(b, &edges(b, &at), r, tol).unwrap_or_else(|e| panic!("rounded: {e}"))
}

/// The edge through `on` of a solid, rounded to `r` by the ball rolled along it.
fn rolled(on: V, r: f64) -> impl Fn(&Brep, f64) -> Brep {
    move |b, tol| {
        let round = roll(b, on, r, tol).unwrap_or_else(|e| panic!("rolled: {e}"));
        combined(b, &round.piece, if round.concave { Op::Union } else { Op::Cut }, 0.).unwrap()
    }
}

/// A box's edge, the three edges of a corner with their ball, and all four of its top's, mitred.
#[test]
fn a_boxs_rounds_come_out() {
    let b = block([0.; 3], [20., 14., 10.]).unwrap();
    let sides = |p: V| (0..3).filter(|&k| p[k] < 1e-9).count();
    comes_back("an edge", &b, 1, &straight(|p| p[1] < 1e-9 && p[2] > 10. - 1e-9, 2.));
    comes_back("a corner", &b, 4, &straight(move |p| sides(p) == 2, 2.));
    comes_back("the top's", &b, 4, &straight(|p| p[2] > 10. - 1e-9, 2.));
}

/// A round in a concave edge, and one right round a boss, whose hole is a band with two boundaries.
#[test]
fn a_concave_round_and_a_boss_foots_come_out() {
    let line = |a: [f64; 2], b: [f64; 2]| ProfileEdge::Line { a: [a[0], 0., a[1]], b: [b[0], 0., b[1]] };
    let l = [[0., 0.], [20., 0.], [20., 4.], [8., 4.], [8., 12.], [0., 12.]];
    let step = prism(&Profile { names: vec![], origin: [0.; 3], normal: [0., -1., 0.], loops: vec![(0..6).map(|k| line(l[k], l[(k + 1) % 6])).collect()] }, 0., 10.).unwrap();
    comes_back("a step", &step, 3, &rolled([8., -5., 4.], 1.5));
    let boss = combined(&rod([0.; 3], 8., [-4., 0.]), &rod([0.; 3], 3., [0., 8.]), Op::Union, 0.).unwrap();
    comes_back("a boss", &boss, 1, &rolled([3., 0., 0.], 1.));
}

/// Where a pipe meets a pipe, whose meeting is a curve of neither: traced, and the volume what it was.
#[test]
fn a_round_between_two_pipes_comes_out() {
    let up = rod([0.; 3], 5., [-12., 12.]);
    let across = prism(&Profile { names: vec![], origin: [0.; 3], normal: [1., 0., 0.], loops: vec![vec![ProfileEdge::Arc {
        frame: cad_kernel::geom::Frame::new([0.; 3], [1., 0., 0.], [0., 1., 0.]), r: 3., span: None }]] }, 0., 14.).unwrap();
    let b = combined(&up, &across, Op::Union, 0.).unwrap();
    comes_back("a tee", &b, 1, &rolled([4., 3., 0.], 0.6));
}

/// A wall that is a net, run on past its edge: a bar with a bent side, its top edge there rounded.
#[test]
fn a_nets_round_comes_out() {
    let bent = BSpline::new(3, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![[0., 0., 0.], [6., 3., 0.], [14., 3., 0.], [20., 0., 0.]]).unwrap();
    let line = |a: V, b: V| ProfileEdge::Line { a, b };
    let p = Profile { names: vec![], origin: [0.; 3], normal: [0., 0., 1.], loops: vec![vec![ProfileEdge::Spline(Arc::new(bent)),
        line([20., 0., 0.], [20., -8., 0.]), line([20., -8., 0.], [0., -8., 0.]), line([0., -8., 0.], [0.; 3])]] };
    let b = prism(&p, 0., 6.).unwrap();
    comes_back("a bent bar", &b, 1, &rolled([10., 2.25, 6.], 1.));
}

/// **What does not close is refused by name**: a box's top (its sides never meet), a ball's one face,
/// a face that is not there.
#[test]
fn what_does_not_close_is_refused() {
    let b = block([0.; 3], [10., 10., 10.]).unwrap();
    let e = taken_out(&b, &through(&b, &[[5., 5., 10.]]), tolerance(b.size())).unwrap_err();
    assert!(e.msg.contains("cannot be taken out") && e.msg.contains("do not close"), "{e}");
    assert!(taken_out(&b, &[6], tolerance(b.size())).unwrap_err().msg.contains("there is no face 6"));
    let ball = sphere([0.; 3], [0., 0., 1.], 3.).unwrap();
    assert!(taken_out(&ball, &[0], tolerance(ball.size())).is_err());
}

/// **A solid in the way is refused**: a lug over the edge a round leaves, clear of the round, so that
/// the top and the side, run on, meet inside the lug on part of their way and in the open on the rest.
#[test]
fn a_round_with_something_standing_over_it_is_refused() {
    let b = block([0.; 3], [20., 10., 10.]).unwrap();
    let tol = tolerance(b.size());
    let round = rounded(&b, &edges(&b, &|p| p[1] < 1e-9 && p[2] > 10. - 1e-9), 3., tol).unwrap();
    // held off the top by a post behind the round, its foot short of the round's middle
    let post = block([8., 4., 9.], [12., 6., 12.]).unwrap();
    let lug = combined(&post, &block([8., -1., 9.7], [12., 5., 12.]).unwrap(), Op::Union, 0.).unwrap();
    let clear = combined(&lug, &block([7., 0.5, 9.], [13., 3.9, 10.5]).unwrap(), Op::Cut, 0.).unwrap();
    let b = combined(&round, &clear, Op::Union, 0.).unwrap();
    let gone: Vec<usize> = (0..b.faces().len()).filter(|&f| matches!(&b.faces()[f].surface, Surface::Cylinder(_, r) if (r - 3.).abs() < 1e-9)).collect();
    assert_eq!(gone.len(), 1);
    let e = taken_out(&b, &gone, tol).unwrap_err();
    assert!(e.msg.contains("partly in the solid"), "{e}");
}
