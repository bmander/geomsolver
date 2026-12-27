//! **A stated orientation chooses the root** (§9.6, #157): `ccw(a, b, c)` written
//! in a document adds no row, and a document's solve holds the drawing to it as it holds it to a
//! bound — the seeds' side chosen at elaboration, the solution checked and steered by carrying a
//! point of the triangle across the line through the other two, and a solve no root of which
//! keeps it failing (`ORIENTATION_BROKEN`).  What the document states is recorded apart from what
//! the plan records (`Sketch::orientations` beside `Sketch::branches`), and only it is enforced.
use gcs_core::decompose::{branch_record, PlanSolver};
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::newton::Method;
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts, ORIENTATION_BROKEN};

use crate::common::{ent, read};

/// The two-root point of #448's review: `x` five from `a` and from `b`, six apart, a root above
/// the line through them and one below, seeded at `seed`, the orientation `turn` stated of it
/// (or none).
fn apex(seed: (f64, f64), turn: &str) -> String {
    format!("\
unit mm
use std
in std.front {{
  a := point
  b := point
  fix((0, 0)) a
  fix((6, 0)) b
  x := point hint(({}, {}))
  x distance(5mm) a
  x distance(5mm) b
  {turn}
}}
", seed.0, seed.1)
}

/// Three panels of one height stacked in a door leaf 40 by 100, 5 apart and 5 in from its edges,
/// the middle one seeded upside down, with `said` stated of it (#1056, friction 2).
fn stacked(said: &str) -> String {
    let mut src = String::from("\
unit mm
use std
in std.front {
  A := point
  B := point
  D := point
  fix((0, 0)) A
  fix((40, 0)) B
  fix((0, 100)) D
");
    for (i, (lo, hi)) in [(5, 30), (60, 35), (65, 95)].into_iter().enumerate() {
        src += &format!("  \
  a{i} := point hint((5, {lo}))
  b{i} := point hint((35, {lo}))
  c{i} := point hint((35, {hi}))
  d{i} := point hint((5, {hi}))
  s{i} := line(a{i}, d{i})
  a{i} level(up) b{i}
  d{i} level(up) c{i}
  a{i} level(right) d{i}
  b{i} level(right) c{i}
  A distance(5, along: right) a{i}
  b{i} distance(5, along: right) B
");
    }
    src + &format!("  \
  A distance(5, along: up) a0
  d0 distance(5, along: up) a1
  d1 distance(5, along: up) a2
  d2 distance(5, along: up) D
  s0 equal s1
  s1 equal s2
  {said}
}}
")
}

/// Where `x` stands in its plane.
fn x_at(e: &Elaborated) -> (f64, f64) {
    e.sketch.point_xy(ent(e, "x").i())
}

fn close(at: (f64, f64), want: (f64, f64)) -> bool {
    (at.0 - want.0).abs() < 1e-9 && (at.1 - want.1).abs() < 1e-9
}

/// `src` read and solved by the document's solve, which must succeed.
fn solved(src: &str) -> Elaborated {
    let mut e = read(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}\n{src}");
    e
}

/// The case the issue was opened on: from a seed below the line, or one nearer the root below,
/// `ccw(a, b, x)` comes to the root above, and `cw` to the one below from seeds above.
#[test]
fn a_stated_orientation_chooses_the_root_the_seed_did_not() {
    for seed in [(3.0, -4.0), (1.0, -1.0)] {
        let plain = solved(&apex(seed, ""));
        assert!(close(x_at(&plain), (3.0, -4.0)), "unstated, the seed chooses: {:?}", x_at(&plain));
        let e = solved(&apex(seed, "ccw(a, b, x)"));
        assert!(close(x_at(&e), (3.0, 4.0)), "ccw from {seed:?}: {:?}", x_at(&e));
        // the same triangle named the other way round is the same choice
        let e = solved(&apex(seed, "ccw(b, x, a)"));
        assert!(close(x_at(&e), (3.0, 4.0)), "ccw(b, x, a) from {seed:?}: {:?}", x_at(&e));
        let e = solved(&apex(seed, "ccw(b, a, x)"));
        assert!(close(x_at(&e), (3.0, -4.0)), "cw from {seed:?}: {:?}", x_at(&e));
    }
    for seed in [(3.0, 4.0), (1.0, 1.0)] {
        let e = solved(&apex(seed, "ccw(b, a, x)"));
        assert!(close(x_at(&e), (3.0, -4.0)), "cw from {seed:?}: {:?}", x_at(&e));
    }
}

/// It is read on the seeds first, as a bound is: a point seeded on the other side is carried
/// across the line through the other two before anything is solved, and a seed read from it
/// follows.
#[test]
fn a_stated_orientation_chooses_the_seeds_side() {
    let e = read(&apex((1.0, -1.0), "ccw(a, b, x)"));
    assert!(close(x_at(&e), (1.0, 1.0)), "carried to the mirror of its seed: {:?}", x_at(&e));
    let src = apex((1.0, -1.0), "ccw(a, b, x)\n  q := point hint(at: x)\n  q distance(1mm) x");
    let e = read(&src);
    let q = e.sketch.point_xy(ent(&e, "q").i());
    assert!(close(q, (1.0, 1.0)), "and what is seeded from it with it: {q:?}");
}

/// And on the solution: a pose put on the other side after the seeds were read is steered back,
/// reflected and solved again — and a drag, which keeps the branch it is on, is not.
#[test]
fn a_solve_is_steered_where_the_seeds_were_not() {
    let below = |e: &mut Elaborated| {
        let own = e.sketch.own_params(ent(e, "x"));
        e.sketch.params[own[1] as usize].value = -2.0;
    };
    let mut e = read(&apex((3.0, 4.0), "ccw(a, b, x)"));
    below(&mut e);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success && close(x_at(&e), (3.0, 4.0)), "{r:?} {:?}", x_at(&e));
    let mut e = read(&apex((3.0, 4.0), "ccw(a, b, x)"));
    below(&mut e);
    let r = solve(&mut e.sketch, SolveOpts { retry: false, ..SolveOpts::default() });
    assert!(r.success && close(x_at(&e), (3.0, -4.0)), "{r:?} {:?}", x_at(&e));
}

/// **The rest of a figure follows the corner a choice carries** (#1056): `c1` is level with `d1`,
/// and it is `d1`'s height the equal sides choose, so carrying `c1` across alone was undone by the
/// solve.  Said of either corner, as an orientation or a bound, the middle panel stands up.
#[test]
fn a_figure_follows_the_corner_a_choice_carries() {
    let upright = |said: &str| {
        let e = solved(&stacked(said));
        let v = |n: &str| e.sketch.point_xy(ent(&e, n).i()).1;
        (v("c1") - v("b1"), v("d1") - v("a1"))
    };
    let (right, left) = upright("");
    assert!(right < -1. && left < -1., "seeded upside down, and nothing said: {right} {left}");
    for said in ["ccw(a1, b1, c1)", "ccw(a1, b1, d1)", "ccw(b1, c1, a1)",
                 "b1 distance(>= 1, along: up) c1"] {
        let (right, left) = upright(said);
        assert!(right > 1. && (right - left).abs() < 1e-6, "{said}: {right} {left}");
    }
}

/// An orientation adds no row, and one the drawing keeps changes nothing: the same bits as the
/// drawing that does not state it.
#[test]
fn an_orientation_kept_solves_to_the_same_bits() {
    let plain = solved(&apex((3.0, 4.0), ""));
    let stated = solved(&apex((3.0, 4.0), "ccw(a, b, x)"));
    let bits = |e: &Elaborated| e.sketch.params.iter().map(|p| p.value.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&plain), bits(&stated));
    assert!(plain.sketch.orientations.is_empty());
    assert_eq!(stated.sketch.orientations.len(), 1);
    let (mut a, mut b) = (plain, stated);
    assert_eq!(diagnose(&mut a.sketch, DiagnoseOptions::default()).dof,
               diagnose(&mut b.sketch, DiagnoseOptions::default()).dof);
}

/// No root on the stated side: the drawing puts `x` on the line through `a` and `b`, where the
/// triangle turns neither way.  The solve does not say solved, and the diagnosis names the
/// orientation, in the document's words.
#[test]
fn an_orientation_no_root_keeps_fails_the_solve() {
    let src = "\
unit mm
use std
in std.front {
  a := point
  b := point
  fix((0, 0)) a
  fix((6, 0)) b
  l := line(a, b)
  x := point hint((2, -1))
  x coincident l
  x distance(2mm) a
  ccw(a, b, x)
}
";
    let mut e = read(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == ORIENTATION_BROKEN, "{r:?}");
    assert_eq!(r.message, "a stated orientation does not hold");
    assert!(r.max_residual < 1e-9, "every row holds: {r:?}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.orientations_violated.len(), 1, "{d:?}");
    let name = |r| e.map.name_of(r).cloned();
    let said = gcs_core::report::orientation_text(&e.sketch, &d.orientations_violated[0], &name);
    assert_eq!(said.as_deref(), Some("ccw(a, b, x)"));
    // stated the way the drawing allows, nothing is broken
    let mut e = read(&src.replace("x coincident l\n", ""));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}");
    assert!(diagnose(&mut e.sketch, DiagnoseOptions::default()).orientations_violated.is_empty());
}

/// **A recorded choice is not enforced.**  `Sketch::branches` is also the plan's cache, where a
/// replay writes the turn its seeds had: the document's solve never reads it, so a drawing
/// whose cache says otherwise solves where its seeds lead, as it always did.
#[test]
fn a_recorded_choice_is_not_enforced() {
    let mut e = read(&apex((3.0, -4.0), ""));
    let pts = ["a", "b", "x"].map(|n| ent(&e, n).i());
    let (key, v) = branch_record(pts, true);
    e.sketch.branches.insert(key, v);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success && close(x_at(&e), (3.0, -4.0)), "{r:?} {:?}", x_at(&e));
}

/// The plan replays a stated choice as stated, whatever its cache says and whatever turn its
/// seeds had, and writes the stated one back to the cache.
#[test]
fn the_plan_replays_what_is_stated() {
    for sticky in [false, true] {
        let mut e = read(&apex((3.0, 4.0), "ccw(a, b, x)"));
        let own = e.sketch.own_params(ent(&e, "x"));
        e.sketch.params[own[1] as usize].value = -4.0;
        let pts = ["a", "b", "x"].map(|n| ent(&e, n).i());
        let (key, v) = branch_record(pts, true);
        e.sketch.branches.insert(key.clone(), -v);
        let mut ps = PlanSolver::new(&e.sketch, sticky);
        let r = ps.solve(&mut e.sketch, 1e-9, true, Method::DogLeg);
        assert!(r.success && close(x_at(&e), (3.0, 4.0)), "sticky {sticky}: {r:?} {:?}", x_at(&e));
        assert_eq!(e.sketch.branches.get(&key), Some(&v), "sticky {sticky}");
    }
}

/// What the document states travels with it: saved and read back, and copied with its points.
#[test]
fn a_stated_orientation_is_saved_and_grafted() {
    let e = read(&apex((3.0, 4.0), "ccw(a, b, x)"));
    let back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).expect("reads back");
    assert_eq!(back.orientations, e.sketch.orientations);
    let all = e.sketch.primitives();
    let copied = gcs_core::graft::copy(&e.sketch, &all);
    assert_eq!(copied.orientations.len(), 1, "{:?}", copied.orientations);
    let mut sk = copied;
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{r:?}");
    assert!(gcs_core::solve::orientations_hold(&sk));
}

/// **A traced body is as it was** (§6.5.1): its `ccw`s are enforced at its anchor by the locus
/// (reflect and solve again) and recorded of its drawn instance, which stands where they hold —
/// so the linkages that state them solve to the same bits whether the sheet holds them or not.
#[test]
fn a_traced_bodys_drawing_is_unchanged() {
    for (name, mut sk) in [("jansen", gcs_core::examples::jansen()),
                           ("peaucellier", gcs_core::examples::peaucellier(100.0, 60.0, 40.0))] {
        assert!(!sk.orientations.is_empty(), "{name} states its orientations");
        let mut free = sk.clone();
        free.orientations.clear();
        let r = solve(&mut sk, SolveOpts::default());
        let f = solve(&mut free, SolveOpts::default());
        assert!(r.success && f.success, "{name}: {r:?} {f:?}");
        assert!(gcs_core::solve::orientations_hold(&sk), "{name}");
        let bits = |sk: &gcs_core::model::Sketch| {
            sk.params.iter().map(|p| p.value.to_bits()).collect::<Vec<_>>()
        };
        assert_eq!(bits(&sk), bits(&free), "{name}");
    }
}

/// **`cw(a, b, c)` is `ccw(b, a, c)`, and only the second is written** (#76): the first is refused
/// at the word with the line that says it, in its own three points, wherever a statement stands —
/// and that line is the choice it was.
#[test]
fn a_clockwise_call_is_refused_with_the_line_that_says_it() {
    let refused = |src: &str, now: &str| {
        let (_, errs) = gcs_core::syntax::parse(src);
        assert_eq!(errs.len(), 1, "{src}\n{errs:?}");
        assert_eq!(errs[0].message, format!("`cw` is retired (#76): write {now}"), "{src}");
        assert_eq!(&src[errs[0].span.lo as usize..errs[0].span.hi as usize], "cw", "{src}");
    };
    refused(&apex((3.0, 4.0), "cw(a, b, x)"), "`ccw(b, a, x)`");
    refused("component C(k: circle) {\n  when true {\n    cw(f.u.p1, d[2].q, k.center)\n  }\n}\n",
            "`ccw(d[2].q, f.u.p1, k.center)`");
    refused("s := { p | p coincident c; cw(from, to, p) }\n", "`ccw(to, from, p)`");
    refused("claim cw(a, b, c)\n", "`ccw(b, a, c)`");
    refused("cw(a, b)\n", "`ccw(b, a, c)` for `cw(a, b, c)`");
    // nothing offers it any more, and `sense:` keeps its word
    assert!(gcs_core::lexicon::entry(None, "ccw").is_some());
    assert!(gcs_core::lexicon::entry(None, "cw").is_none());
}

/// **A clockwise record is written back as the `ccw` it is** (#76): stated broken it is said so,
/// and lifted it is a line that reads back as the same record.
#[test]
fn a_clockwise_record_is_written_as_a_ccw() {
    let e = read(&apex((3.0, 4.0), "ccw(b, a, x)"));
    let (key, v) = e.sketch.orientations.iter().next().expect("one is stated");
    assert_eq!(*v, -1, "{key}: the record runs in the points' own order");
    let name = |r| e.map.name_of(r).cloned();
    let said = gcs_core::report::orientation_text(&e.sketch, key, &name);
    assert_eq!(said.as_deref(), Some("ccw(b, a, x)"));
    let mut p = gcs_core::program::to_program(&e.sketch);
    let text = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(text.contains("ccw(p1, p0, p2)"), "{text}");
    let again = read(&text);
    assert!(!again.sketch.branches.is_empty(), "{text}");
    assert_eq!(again.sketch.branches, e.sketch.branches, "{text}");
}

/// **An orientation word may be a name** (#616): `cw := Disc(…)` is a definition like any, and
/// the word with no `(` after it is that name wherever it stands — opening a claim, a relation or
/// a chain, or after a joint.  The orientation words are calls and nothing else, so `ccw(a, b, c)`
/// is still the predicate.
#[test]
fn an_orientation_word_defined_as_a_name_is_read_as_that_name() {
    let disc = "unit mm\nuse std\nuse std.solids\ncomponent Disc(r: Length) {\n  in std.top {\n    \
                rim := radius(r) circle(center: std.top.origin)\n  }\n  \
                body := solid(std.solids.Prism(face(rim), from: 0mm, to: 2mm))\n}\n\
                cw := Disc(r: 5mm)\nccw := Disc(r: 3mm)\n";
    // the issue's claim: about the two discs, not `cw(…)`, retired, missing its brackets
    let e = read(&format!("{disc}claim cw.body clear(1mm) ccw.body\n"));
    assert_eq!(e.sketch.solid_claims.len(), 1);
    for line in [
        "cw.rim.center coincident ccw.rim.center",
        "ccw.rim.center coincident cw.rim.center",
        "in std.top {\n  hub := point\n}\nhub coincident cw.rim.center",
    ] {
        solved(&format!("{disc}{line}\n"));
    }
    // the colouring reads it as the name it is, not as a relation
    use gcs_core::syntax::{highlight, Tint};
    let src = format!("{disc}cw.rim.center coincident ccw.rim.center\n");
    let at = src.rfind("cw.rim.center coincident").unwrap();
    let tint = highlight(&src).into_iter().find(|(_, s)| s.lo as usize == at).map(|(t, _)| t);
    assert_ne!(tint, Some(Tint::Relation));
    // and the predicate is still written as a call
    let e = solved(&apex((3.0, 4.0), "ccw(b, a, x)"));
    assert!(close(x_at(&e), (3.0, -4.0)), "ccw(b, a, x): {:?}", x_at(&e));
}

/// A crank's outline, its outer tangents chosen by four stated orientations about its line of
/// centres from `std.origin` to `c`, a point nothing seeds: `c` stands where its creation order
/// scattered it (#904 A13).
const CRANK: &str = "\
component Crank(throw: Length) {
  in std.front {
    c := point
    c right_of(d: throw) std.origin
    a := point hint((0mm, 17mm))
    b := point hint((0mm, -17mm))
    d := point hint((throw, 10mm))
    e := point hint((throw, -10mm))
    lower := line(b, e)
    small := arc(center: c, start: e, end: d)
    upper := line(d, a)
    big := arc(center: std.origin, start: a, end: b)
    radius(17mm) big
    radius(10mm) small
    ccw(std.origin, c, a)
    ccw(std.origin, c, d)
    ccw(c, std.origin, b)
    ccw(c, std.origin, e)
    lower tangent(at: p1) big
    lower tangent(at: p2) small
    upper tangent(at: p1) small
    upper tangent(at: p2) big
  }
}
";

/// **A stated orientation is read on seeds the drawing gave, and the root searched for where
/// crossing one point cannot reach it** (#904 A13): the crank, drawn once and twice — the second
/// seated turned over, its front on the world's — keeps its four orientations however many
/// points the document declares before it.  Its line of centres runs to `c`, which nothing
/// seeds: its scatter depends on how many points came first, and the seeds' sides read against
/// it were noise that carried the hinted tangent points to wherever it pointed, so some counts
/// solved to the crossed tangents, steering unable to turn the figure over one point at a time.
#[test]
fn a_seated_crank_keeps_its_orientations_whatever_comes_before_it() {
    let seated = "\
right_end := point
right_end coincident std.y
std.origin distance(-30mm, along: std.y) right_end
down := axis
down parallel(sense: opposite) std.z
std.origin coincident down
right_crank := Crank(throw: 170mm)
right_crank seats(turn: 0deg, up: std.z, east: std.x) right_end
left_crank := Crank(throw: 170mm)
left_crank seats(turn: 180deg, up: down, east: std.x) std.origin
";
    for (body, what) in [(seated, "seated twice"), ("crank := Crank(throw: 170mm)\n", "alone")] {
        for extra in 0..9 {
            let pad: String = (0..extra).map(|i| format!("z{i} := point in std.front\n")).collect();
            let src =
                format!("unit mm\nuse std\nuse std.place (seats, right_of)\n{pad}{body}{CRANK}");
            let mut e = read(&src);
            let r = solve(&mut e.sketch, SolveOpts::default());
            let broken = gcs_core::solve::orientations_broken(&e.sketch);
            assert!(r.success && broken.is_empty(),
                    "{what}, {extra} points before: {r:?}, broken {broken:?}");
            // the outer tangents: every tangent point on its stated side of the line of centres
            let prefixes: &[&str] = if body == seated { &["right_crank.", "left_crank."] } else {
                &["crank."]
            };
            for pre in prefixes {
                let y = |n: &str| e.sketch.point_xy(ent(&e, &format!("{pre}{n}")).i()).1;
                assert!(y("a") > 16.0 && y("d") > 9.0 && y("b") < -16.0 && y("e") < -9.0,
                        "{what}, {extra} points before, {pre}: crossed tangents");
            }
        }
    }
}
