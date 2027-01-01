//! **What two solids share, read where their boundaries meet** (#1887, `csg::common_boundary`):
//! held to the same term evaluated whole (`Term::Inter` through `csg::boundary`), a tree over every
//! facet of both, on solids apart, touching, crossing, one in the other, and touching in one place
//! while they cross in another; and held to costing two in contact what the two standing just clear
//! cost, by a count of work and no clock.
use crate::common::lenient::solved;
use gcs_core::clear::{interference, Interference};
use gcs_core::csg::{self, common_boundary, Common};
use gcs_core::mesh::{area, volume};
use gcs_core::overview::shown_objects;
use gcs_core::rng::Rng;
use gcs_core::solid::{ApproximationPolicy::Report, Box3, Csg, Facet, Prim, Term};
use std::f64::consts::TAU;

type V = [f64; 3];

fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// A solid of one primitive with the facets `outlines`, each wound counter-clockwise seen from
/// outside, carried by `to`.
fn made(outlines: Vec<Vec<V>>, to: &dyn Fn(V) -> V) -> Csg {
    let facets: Vec<Facet> = outlines.into_iter().map(|pts| {
        let pts: Vec<V> = pts.into_iter().map(to).collect();
        let e = |i: usize| -> V { std::array::from_fn(|k| pts[i][k] - pts[0][k]) };
        let n = cross(e(1), e(2));
        let l = n.iter().map(|x| x * x).sum::<f64>().sqrt();
        Facet { pts: pts.into(), n: n.map(|x| x / l), face: 0, smooth: false }
    }).collect();
    let bbox = Box3::of(facets.iter().flat_map(|f| f.pts.iter().copied()));
    let prim = Prim { facets, bbox, faces: vec!["side".into()], of: "s".into(), exact: false };
    Csg { prims: vec![prim], term: Term::Prim(0) }
}

fn still(p: V) -> V { p }

/// The prism over the convex outline `at`, from `lo` to `hi`.
fn prism(at: &[[f64; 2]], lo: f64, hi: f64, to: &dyn Fn(V) -> V) -> Csg {
    let up = |z: f64| at.iter().map(|p| [p[0], p[1], z]).collect::<Vec<V>>();
    let mut faces = vec![up(hi), up(lo).into_iter().rev().collect()];
    for i in 0..at.len() {
        let (a, b) = (at[i], at[(i + 1) % at.len()]);
        faces.push(vec![[a[0], a[1], lo], [b[0], b[1], lo], [b[0], b[1], hi], [a[0], a[1], hi]]);
    }
    made(faces, to)
}

fn block(lo: V, hi: V, to: &dyn Fn(V) -> V) -> Csg {
    prism(&[[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]], lo[2], hi[2], to)
}

/// A round bar of `n` flats and radius `r` about the vertical through `at`.
fn bar(at: [f64; 2], r: f64, n: usize, lo: f64, hi: f64) -> Csg {
    let ring: Vec<[f64; 2]> = (0..n).map(|i| {
        let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
        [at[0] + r * c, at[1] + r * s]
    }).collect();
    prism(&ring, lo, hi, &still)
}

/// The two of them in one term, `b`'s primitives after `a`'s.
fn joined(a: &Csg, b: &Csg, of: fn(Box<Term>, Box<Term>) -> Term) -> Csg {
    fn shifted(t: &Term, by: usize) -> Term {
        let two = |a: &Term, b: &Term| (Box::new(shifted(a, by)), Box::new(shifted(b, by)));
        match t {
            Term::Prim(i) => Term::Prim(i + by),
            Term::Union(a, b) => { let (a, b) = two(a, b); Term::Union(a, b) }
            Term::Diff(a, b) => { let (a, b) = two(a, b); Term::Diff(a, b) }
            Term::Inter(a, b) => { let (a, b) = two(a, b); Term::Inter(a, b) }
            Term::Empty => Term::Empty,
        }
    }
    let term = of(Box::new(a.term.clone()), Box::new(shifted(&b.term, a.prims.len())));
    Csg { prims: a.prims.iter().chain(&b.prims).cloned().collect(), term }
}

fn union(a: &Csg, b: &Csg) -> Csg { joined(a, b, Term::Union) }
fn less(a: &Csg, b: &Csg) -> Csg { joined(a, b, Term::Diff) }

/// How large what a pair is measured by may come out apart: the tolerance its cuts are judged at,
/// over all the cuts there are.
fn near(x: f64, y: f64, scale: f64) -> bool { (x - y).abs() <= 1e-6 * scale }

/// What `a` and `b` share, held to the whole term's own boundary, either way round.
fn agrees(what: &str, a: &Csg, b: &Csg) -> f64 {
    let eps = a.epsilon().min(b.epsilon());
    let whole = csg::boundary(&joined(a, b, Term::Inter), eps);
    let (pa, pb) = (csg::boundary(a, eps), csg::boundary(b, eps));
    for (p, q) in [(&pa, &pb), (&pb, &pa)] {
        let local = common_boundary(p, q, eps).pieces;
        let (v, w) = (volume(&local), volume(&whole));
        assert!(near(v, w, volume(p).min(volume(q))), "{what}: volume {v} against {w}");
        let (s, t) = (area(&local), area(&whole));
        assert!(near(s, t, area(p).min(area(q))), "{what}: area {s} against {t}");
    }
    volume(&whole)
}

/// A block turned about a slanted axis and carried to `at`.
fn turned(angle: [f64; 2], at: V) -> impl Fn(V) -> V {
    move |[x, y, z]| {
        let ((s, c), (t, d)) = (angle[0].sin_cos(), angle[1].sin_cos());
        let (x, y) = (c * x - s * y, s * x + c * y);
        let (y, z) = (d * y - t * z, t * y + d * z);
        [x + at[0], y + at[1], z + at[2]]
    }
}

#[test]
fn solids_square_to_each_other_share_what_the_whole_term_says() {
    let unit = block([0., 0., 0.], [10., 10., 10.], &still);
    let cases: [(&str, V, V, f64); 14] = [
        ("apart", [20., 0., 0.], [30., 10., 10.], 0.),
        ("boxes a hair apart", [10.001, 0., 0.], [20., 10., 10.], 0.),
        ("face to face", [10., 0., 0.], [20., 10., 10.], 0.),
        ("part of a face", [10., 3., 3.], [20., 6., 15.], 0.),
        ("along an edge", [10., 10., 0.], [20., 20., 10.], 0.),
        ("at a corner", [10., 10., 10.], [20., 20., 20.], 0.),
        ("one corner in", [8., 8., 8.], [20., 20., 20.], 8.),
        ("through", [3., 3., -5.], [6., 6., 15.], 90.),
        ("inside", [3., 3., 3.], [6., 6., 6.], 27.),
        ("inside on a face", [3., 3., 0.], [6., 6., 6.], 54.),
        ("inside in a corner", [0., 0., 0.], [6., 6., 6.], 216.),
        ("itself", [0., 0., 0.], [10., 10., 10.], 1000.),
        ("three faces level", [-5., 0., 0.], [5., 10., 10.], 500.),
        ("a film", [9.999, 0., 0.], [20., 10., 10.], 0.1),
    ];
    for (what, lo, hi, want) in cases {
        let v = agrees(what, &unit, &block(lo, hi, &still));
        assert!((v - want).abs() < 1e-6, "{what}: {v} against {want}");
    }
}

#[test]
fn solids_turned_at_random_share_what_the_whole_term_says() {
    let mut rng = Rng::new(1887);
    let (mut met, mut missed) = (0, 0);
    for k in 0..200 {
        let mut some = || {
            let half: V = std::array::from_fn(|_| rng.uniform(1., 6.));
            let turn = [rng.uniform(0., TAU), rng.uniform(0., TAU)];
            let at: V = std::array::from_fn(|_| rng.uniform(-5., 5.));
            block(half.map(|h| -h), half, &turned(turn, at))
        };
        let v = agrees(&format!("pair {k}"), &some(), &some());
        if v > 1e-9 { met += 1 } else { missed += 1 }
    }
    assert!(met > 50 && missed > 20, "{met} met, {missed} did not");
}

/// Bodies of whole blocks, their faces, edges and corners in line everywhere, held to a count of
/// the unit cubes both hold.
#[test]
fn bodies_of_whole_blocks_share_the_cubes_both_hold() {
    let mut rng = Rng::new(18870);
    let mut touching = 0;
    for k in 0..150 {
        // two blocks joined, less a third
        let mut some = || {
            let mut next = || -> [[usize; 2]; 3] {
                std::array::from_fn(|_| {
                    let lo = rng.int(4);
                    [lo, lo + 1 + rng.int(5 - lo)]
                })
            };
            let ranges = [next(), next(), next()];
            let [p, q, r] = ranges.map(|r| {
                block(r.map(|x| x[0] as f64), r.map(|x| x[1] as f64), &still)
            });
            let holds = move |c: [usize; 3]| {
                let [p, q, r] = ranges.map(|r| (0..3).all(|i| r[i][0] <= c[i] && c[i] < r[i][1]));
                (p || q) && !r
            };
            (less(&union(&p, &q), &r), holds)
        };
        let ((a, in_a), (b, in_b)) = (some(), some());
        let cubes = (0..125).map(|i| [i / 25, i / 5 % 5, i % 5]);
        let want = cubes.filter(|&c| in_a(c) && in_b(c)).count() as f64;
        let eps = a.epsilon().min(b.epsilon());
        let (pa, pb) = (csg::boundary(&a, eps), csg::boundary(&b, eps));
        for (p, q) in [(&pa, &pb), (&pb, &pa)] {
            let v = volume(&common_boundary(p, q, eps).pieces);
            assert!((v - want).abs() < 1e-6, "pair {k}: {v} against {want}");
        }
        touching += (want == 0. && !pa.is_empty() && !pb.is_empty()) as usize;
    }
    assert!(touching > 5, "{touching}");
}

#[test]
fn hollow_and_joined_solids_share_what_the_whole_term_says() {
    let collar = less(&bar([0., 0.], 20., 96, 0., 10.), &bar([0., 0.], 8., 72, -1., 11.));
    let r = |r: f64| bar([0., 0.], r, 72, -5., 15.);
    let ring = |r: f64| 36. * r * r * (TAU / 72.).sin();
    assert!(agrees("in its bore, clear", &collar, &r(7.9)).abs() < 1e-9);
    // every flat of the one on a flat of the other, and nothing shared
    assert!(agrees("filling its bore", &collar, &r(8.)).abs() < 1e-9);
    let v = agrees("pressed", &collar, &r(8.01));
    assert!((v - 10. * (ring(8.01) - ring(8.))).abs() < 1e-6, "{v}");
    agrees("its flats across the bore's corners", &collar, &bar([0., 0.], 8., 60, -5., 15.));
    agrees("against the bore on one side", &collar, &bar([0.5, 0.], 7.5, 72, -5., 15.));
    agrees("across the wall", &collar, &bar([14., 3.], 9., 40, 2., 8.));

    // a face level with where two blocks of one body meet, which is no face of the body
    let stack = union(&block([0., 0., 0.], [10., 10., 5.], &still),
                      &block([0., 0., 5.], [10., 10., 10.], &still));
    let v = agrees("level with a joint inside", &stack, &block([2., 2., 5.], [4., 4., 7.], &still));
    assert!((v - 8.).abs() < 1e-9, "{v}");

    // a block closed up in a void of the other shares nothing with it, and one filling the void
    let hollow = less(&block([0., 0., 0.], [10., 10., 10.], &still),
                      &block([2., 2., 2.], [8., 8., 8.], &still));
    assert_eq!(agrees("in a void", &hollow, &block([3., 3., 3.], [7., 7., 7.], &still)), 0.);
    let v = agrees("filling a void", &hollow, &block([2., 2., 2.], [8., 8., 8.], &still));
    assert!(v.abs() < 1e-9, "{v}");
    let v = agrees("about the void", &hollow, &block([1., 1., 1.], [9., 9., 9.], &still));
    assert!((v - (512. - 216.)).abs() < 1e-6, "{v}");
}

#[test]
fn a_crossing_far_from_where_they_touch_is_found() {
    // a long bar lies along the block's top, touching all along it, and a tooth of it a fiftieth
    // square stands into the block at the far end, fifty from most of the contact
    let base = block([0., 0., 0.], [100., 10., 10.], &still);
    let rail = block([0., 2., 10.], [100., 8., 12.], &still);
    let tooth = block([98., 4., 9.98], [98.02, 4.02, 11.], &still);
    let v = agrees("a tooth", &base, &union(&rail, &tooth));
    assert!((v - 8e-6).abs() < 1e-10, "{v}");
    // the same of two lumps, one touching and the other wholly inside
    let lump = block([50., 4., 4.], [51., 5., 5.], &still);
    let v = agrees("a lump", &base, &union(&rail, &lump));
    assert!((v - 1.).abs() < 1e-9, "{v}");
    // and round bars: one resting on the other's side, and across it farther along
    let shaft = bar([0., 0.], 5., 64, 0., 100.);
    let rider = union(&bar([10., 0.], 5., 64, 0., 60.), &bar([9.5, 0.], 5., 64, 80., 81.));
    assert!(agrees("a rider", &shaft, &rider) > 0.1);
}

/// #1887's bearing, its rollers' sides from `small` to `big` in the section their axes lie in.
fn bearing(rollers: usize, small: [f64; 2], big: [f64; 2]) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\n
in std.front {{
  cup_ := step(u: 18.652306326200mm, v: 40mm) (back := line) ->
    step(u: 23.315382907750mm, v: 50mm) (race := line) -> step(u: 30mm) (front := line) ->
    step(v: 40mm) (outside := line) -> close
  roll_ := step(u: {}mm, v: {}mm) (small := line) -> step(u: {}mm, v: {}mm) (rolls := line) ->
    step(u: 16.416966879632mm, v: 45.105245797724mm) (big := line) ->
    step(u: 14.364846019678mm, v: 39.467090073008mm) (axis_ := line) -> close
}}
cup := solid(std.solids.Revolution(face(cup_), about: std.z))
construction roller := solid(std.solids.Revolution(face(roll_), about: axis_))
roller.rolls round(r: 0.5mm) roller.small
roller.rolls round(r: 0.5mm) roller.big
rollers := solid()
repeat {rollers} as i {{
  construction one := roller at(under: std.z) i * 360deg / {rollers}
  one union rollers
}}
", small[0], small[1], big[0], big[1])
}

const AXIS: [[f64; 2]; 2] = [[14.364846019678, 39.467090073008], [16.416966879632, 45.105245797724]];
const SIDE: [[f64; 2]; 2] = [[17.817768983423, 38.210328892991], [20.363164552483, 43.668947306275]];

/// Rollers on their cup, their radii `part` of those that touch it all along.
fn sized(rollers: usize, part: f64) -> String {
    let at = |k: usize| std::array::from_fn(|i| AXIS[k][i] + part * (SIDE[k][i] - AXIS[k][i]));
    bearing(rollers, at(0), at(1))
}

fn checked(src: &str) -> Interference {
    let sk = solved(src).sketch;
    interference(&sk, &shown_objects(&sk))
}

/// What the cup and the rollers share, and how many facets the two have.
fn read(src: &str) -> (Common, usize) {
    let sk = solved(src).sketch;
    let shown = shown_objects(&sk);
    let [a, b] = [shown[0], shown[1]].map(|i| sk.evaluated_solid(i, Report).expect("a solid"));
    let (eps, a, b) = (a.epsilon().min(b.epsilon()), a.world_boundary(), b.world_boundary());
    (common_boundary(&a, &b, eps), a.len() + b.len())
}

#[test]
fn two_in_contact_cost_what_two_just_clear_do() {
    let (touching, facets) = read(&sized(2, 1.));
    let (clear, _) = read(&sized(2, 0.98));
    assert!(clear.pieces.is_empty());
    // a point for each solid's connected parts where they stand clear, and where they touch the few
    // facets along each line of contact: of a hundred and twenty thousand, a hundred
    assert!(facets > 50_000 && clear.work <= 4, "{} of {facets}", clear.work);
    assert!(touching.work <= clear.work + 100 * 4, "{} against {}", touching.work, clear.work);
}

#[test]
fn eight_rounded_rollers_touch_their_cup_and_share_nothing_with_it() {
    let found = checked(&sized(8, 1.));
    assert_eq!((found.solids.len(), found.near), (2, 1));
    assert!(found.clear(), "{found:?}");
}

#[test]
fn rollers_a_little_too_large_are_found_in_their_cup() {
    let found = checked(&sized(2, 1.01));
    assert_eq!(found.overlapping.len(), 1, "{found:?}");
}
