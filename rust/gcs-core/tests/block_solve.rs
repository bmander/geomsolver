//! The block-triangular solve (`solve::BlockMode`): each strongly connected block of the equations
//! minimised on its own in order, then one whole-system DogLeg from there.  As a rescue — the
//! default — it runs only after a whole-system DogLeg that did not settle (a failure, or a stop on
//! the iteration limit) and is kept only if it solves, so a document the DogLeg settles, and one
//! that cannot be solved, come out as they did; `First` runs it before the DogLeg, which is how a
//! document with over- and under-determined parts is seen through the polish here.  The
//! spiral-bevel layout from rough seeds is `hypoid_layout.rs`'s gate.
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::examples;
use gcs_core::solve::{solve, BlockMode, SolveOpts};

use crate::common::{apart, bits, build, ent, with_blocks};

/// A chain of triangles off a grounded point, the first side stated twice (an over-determined
/// part), a point on nothing (under-determined columns) and a point on a circle about the last
/// corner (an under-determined row).
const PARTS: &str = "\
use std
use std.place (horizontal)
in std.front {
a := point
b := point hint((10, 1))
c := point hint((5, 9))
d := point hint((15, 8))
e := point hint((20, 1))
f := point hint((30, 30))
g := point hint((26, 2))
fix((0, 0)) a
a distance(10) b
a horizontal b
a distance(10) b
a distance(10) c
b distance(10) c
b distance(10) d
c distance(10) d
c distance(10) e
d distance(10) e
e distance(5) g
}
";

#[test]
fn the_polish_settles_the_over_and_under_determined_parts() {
    let e = build(PARTS);
    let mut start = e.sketch.clone();
    start.perturb(1.5, 11);
    let mut sk = start.clone();
    let res = solve(&mut sk, with_blocks(BlockMode::First));
    assert!(res.success && res.method == "blocks", "{res:?}");
    // the free point is on no row: the minimum-norm polish leaves it where it was
    let f = sk.entity_params(ent(&e, "f"));
    for &p in &f {
        assert_eq!(sk.params[p as usize].value, start.params[p as usize].value);
    }
    // every row holds, the repeated one and the one with a freedom left in it included
    let mut sys = gcs_core::system::System::new(&sk);
    let z = sys.z0(&sk);
    assert!(sys.max_relative_residual(&z) < 1e-6);
    let order = sys.block_order();
    assert_eq!((order.blocks.len(), order.over_rows.len(), order.under_rows.len()), (3, 3, 1));
    // and the same start, solved whole and rescued, comes to a solution too
    let mut sk = start.clone();
    assert!(solve(&mut sk, with_blocks(BlockMode::Rescue)).success);
}

/// A genuine conflict is not rescued: the block pass cannot solve it either, so the pose the
/// diagnosis reads is the whole-system solve's, to the bit, and the conflict set is the one the
/// three impossible lengths make.
#[test]
fn a_conflict_is_diagnosed_as_before() {
    let src = PARTS.replace("c distance(10) e", "c distance(30) e").replace("d distance(10) e",
        "d distance(5) e");
    let e = build(&src);
    let (mut off, mut rescue) = (e.sketch.clone(), e.sketch.clone());
    let a = solve(&mut off, with_blocks(BlockMode::Off));
    let b = solve(&mut rescue, with_blocks(BlockMode::Rescue));
    assert!(!a.success && !b.success);
    assert_eq!(a.method, b.method);
    assert_eq!(bits(&off), bits(&rescue));
    let d = diagnose(&mut rescue, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict);
    let (c, dd, ee) = (ent(&e, "c"), ent(&e, "d"), ent(&e, "e"));
    let between = |p, q, v: f64| e.sketch.constraints.iter().find(|k| k.kind == CKind::Distance
        && ((k.args[0].ent(), k.args[1].ent()) == (p, q)) && (k.args[2].num() - v).abs() < 1e-9)
        .unwrap().id;
    let mut want = vec![between(c, dd, 10.0), between(c, ee, 30.0), between(dd, ee, 5.0)];
    want.sort_unstable();
    let mut got = d.conflicts.clone().expect("a conflict set");
    got.sort_unstable();
    assert_eq!(got, want);
}

/// Where the whole-system DogLeg settles, the rescue never runs: the library's cases — the
/// conflicting, redundant and under-constrained ones among them — come out to the same bits.  A
/// case the whole solve cannot settle may be rescued, and then it solves.
#[test]
fn a_document_the_whole_solve_settles_is_not_touched() {
    for name in ["rect_fillets", "rect_fillets_conflict", "rect_fillets_under", "truss",
        "truss_redundant", "truss_conflict", "truss_floating", "impossible_triangle",
        "polygon_chain", "k33", "altitudes", "pythagoras", "spline_follower", "peaucellier", "jansen", "bracket"]
    {
        let sk = examples::example(name).unwrap();
        for jitter in [0.0, 2.0] {
            let (mut off, mut rescue) = (sk.clone(), sk.clone());
            off.perturb(jitter, 3);
            rescue.perturb(jitter, 3);
            let a = solve(&mut off, with_blocks(BlockMode::Off));
            let b = solve(&mut rescue, with_blocks(BlockMode::Rescue));
            if a.success || b.method != "blocks" {
                assert_eq!(bits(&off), bits(&rescue), "{name} jittered {jitter}");
                assert_eq!((a.success, &a.method), (b.success, &b.method), "{name}");
            } else {
                assert!(b.success, "{name} jittered {jitter}: a rescue is kept only if it solves");
            }
        }
    }
}

/// A chain of `n` triangles off a grounded, levelled base: `2n + 1` two-row blocks in a line.
fn chain(n: usize) -> String {
    let mut s = String::from("\
use std
use std.place (horizontal)
in std.front {
p0 := point
p1 := point hint((10, 0))
fix((0, 0)) p0
p0 horizontal p1
p0 distance(10) p1
}
");
    for k in 2..n + 2 {
        s += &format!("use std\nin std.front {{\np{k} := point hint(({}, {}))\n}}\n", 5 * k, if k % 2 == 0 { 8 } else { 0 });
        s += &format!("p{} distance(10) p{k}\np{} distance(10) p{k}\n", k - 2, k - 1);
    }
    s
}

/// **A solve that stops on its iteration limit is finished where it stopped**
/// (docs/iteration-limit-rescue-plan.md).  A chain of twelve triangles seeded far off, given nine
/// DogLeg iterations where it needs ten: the ninth leaves it under the interactive acceptance
/// and short of the solution — a success on status 4, which is all a solve did before the rescue
/// (`BlockMode::Off`).  By default that stop is not settled, and the block pass *from the stop*
/// settles it on the solution the whole-system DogLeg was making for: the one it reaches given
/// its hundred iterations.  The pass from the start — what the rescue after a failure runs — does
/// not: each triangle solved alone from those seeds finds its other orientation.  (Eight was the
/// budget until rows were judged at their own sizes, #492: the eighth stops 1.6e-6 of the extent
/// off, and its rows read 3.9e-6 of their own size, which is no success.)
#[test]
fn a_stop_on_the_iteration_limit_is_finished_where_it_stopped() {
    let e = build(&chain(12));
    let mut start = e.sketch.clone();
    start.perturb(6.0, 7);
    let mut full = start.clone();
    assert!(solve(&mut full, SolveOpts::default()).settled());
    let plain =
        SolveOpts { max_iter: 8, retry: false, blocks: BlockMode::Off, ..SolveOpts::default() };
    let eighth = solve(&mut start.clone(), plain);
    assert!(!eighth.success && eighth.status == 4, "{eighth:?}");
    let short = SolveOpts { max_iter: 9, ..SolveOpts::default() };
    let mut stop = start.clone();
    let a = solve(&mut stop, SolveOpts { blocks: BlockMode::Off, ..short });
    assert!(a.success && a.status == 4 && a.method == "dogleg", "{a:?}");
    let mut sk = start.clone();
    let b = solve(&mut sk, short);
    assert!(b.settled() && b.method == "blocks", "{b:?}");
    assert!(apart(&sk, &full) < 1e-12, "{:e} from the full solve", apart(&sk, &full));
    assert!(apart(&sk, &full) < apart(&stop, &full) / 10.0,
            "{:e} from the full solve, the stop {:e}", apart(&sk, &full), apart(&stop, &full));
    let mut from_start = start.clone();
    solve(&mut from_start, SolveOpts { retry: false, blocks: BlockMode::First, ..short });
    assert!(apart(&from_start, &full) > 0.1, "{:e}", apart(&from_start, &full));
}

/// **A stop the rescue cannot settle keeps its pose** (docs/iteration-limit-rescue-plan.md): the
/// belt over its pulleys (`belt_tangency.sv`) seeded off by a unit and given four iterations stops
/// its DogLeg on that limit under the interactive acceptance, a success.  (Five until rows were
/// judged at their own sizes, #492: a stop on the fifth is mostly no success now, and every one
/// among the first 64 seeds the rescue settles; on the fourth one is kept.)  At every such stop the
/// default solve either settles — by the block pass, or a bound steered after it — or returns the
/// stop; and at some the block pass under the limit settles it from neither the stop nor the
/// start, so the default solve returns the stop exactly as a solve without the rescue does — the
/// same bits, status, success, residual, counts and method.  The spiral bevel's layout gave this
/// case until its crown became regions (#214), and the traced gear (`gear.sv`) until a block's root
/// was searched for (#217), after which the block pass settles every such stop of both.  The start
/// is looked for, not recorded, as `hypoid_layout`'s are.
#[test]
fn a_stop_the_rescue_cannot_settle_keeps_its_pose() {
    let e = build(include_str!("../../examples/belt_tangency.sv"));
    assert!(gcs_core::system::System::new(&e.sketch).block_order().blocks.len() >= 2, "the rescue runs");
    let limited = SolveOpts { max_iter: 4, ..SolveOpts::default() };
    let kept = (0..64).find(|&seed| {
        let mut start = e.sketch.clone();
        start.perturb(1.0, seed);
        let (mut off, mut on) = (start.clone(), start);
        let a = solve(&mut off, SolveOpts { blocks: BlockMode::Off, ..limited });
        if !(a.success && a.status == 4 && a.method == "dogleg") { return false; }
        let b = solve(&mut on, limited);
        let same = bits(&off) == bits(&on);
        assert!(same || b.settled(), "seed {seed}: {b:?}");
        same && (a.success, a.status, a.max_residual.to_bits(), a.nfev, a.iterations, &a.method)
            == (b.success, b.status, b.max_residual.to_bits(), b.nfev, b.iterations, &b.method)
    });
    assert!(kept.is_some(), "no stop among the first 64 seeds the rescue keeps: widen the search");
}



/// **A part added to a drawing does not stop it solving** (`System::parts_then_polish`): four arms
/// of nine links off one hub, folded far from their links' lengths.  Each comes to its lengths
/// alone.  Drawn together they share a trust region, and the whole-system DogLeg runs out of
/// iterations; and they swing freely, so no block of theirs is square and the block pass has
/// nothing to take in order.  The rescue holds the hub, which stands from the start and is all that
/// ties one arm to another, and solves each arm as alone.
#[test]
fn parts_tied_by_what_the_seeds_settle_are_solved_as_each_is_alone() {
    const LINKS: usize = 9;
    let drawn = |arms: usize| {
        let mut s = String::from("use std\nuse std.place (horizontal)\nin std.front {\no := fix((0, 0)) point\n\
                                  hub := point hint((10, 0))\no distance(10) hub\no horizontal hub\n");
        for a in 0..arms {
            let mut last = String::from("hub");
            for k in 1..=LINKS {
                s += &format!("a{a}p{k} := point hint(({}, {}))\n{last} distance(10) a{a}p{k}\n", 10 + 10 * k, 5 * a);
                last = format!("a{a}p{k}");
            }
        }
        build(&(s + "}\n"))
    };
    let (all, alone) = (drawn(4), drawn(1));
    let opts = |blocks| SolveOpts { max_iter: 30, blocks, ..SolveOpts::default() };
    // each arm's joints moved off by its own draw, the hub left where it is
    let folded = |e: &gcs_core::program::Elaborated, seeds: &[u32]| {
        let mut sk = e.sketch.clone();
        for (a, &seed) in seeds.iter().enumerate() {
            let mut rng = gcs_core::rng::Rng::new(seed);
            for k in 1..=LINKS {
                for p in sk.entity_params(ent(e, &format!("a{a}p{k}"))) {
                    sk.params[p as usize].value += rng.normal(0.0, 60.0);
                }
            }
        }
        sk
    };
    // (the start is looked for: one the whole solve does not come through, each arm does)
    let seeds = (0..40).map(|s| [s, s + 100, s + 200, s + 300]).find(|seeds| {
        !solve(&mut folded(&all, seeds), opts(BlockMode::Off)).success
            && seeds.iter().all(|&s| solve(&mut folded(&alone, &[s]), opts(BlockMode::Off)).settled())
    }).expect("no such start among the first 40: widen the search");
    let start = folded(&all, &seeds);
    let first = solve(&mut start.clone(), SolveOpts { retry: false, ..opts(BlockMode::First) });
    assert!(!first.success, "the block pass alone: {first:?}");
    let mut sk = start.clone();
    let r = solve(&mut sk, opts(BlockMode::Rescue));
    assert!(r.settled() && r.method == "parts", "{r:?}");
    let mut sys = gcs_core::system::System::new(&sk);
    let z = sys.z0(&sk);
    assert!(sys.max_relative_residual(&z) < 1e-9);
}

/// **A part solved by itself keeps each point on the side it is drawn** (`System::in_order`): a
/// point over each edge of an icosahedron, on the ray from its centre through the edge's midpoint,
/// hinted beside where it stands.  The midpoint is hinted by nothing, so minimised together the two
/// turn over, the point coming to the far end of the ray: a golf ball's dimples were cut so, five
/// of them twice over and five not at all.
#[test]
fn a_point_drawn_on_a_ray_to_a_midpoint_stays_at_its_end_of_the_ray() {
    let phi = (1.0 + 5f64.sqrt()) / 2.0;
    let mut corners: Vec<[f64; 3]> = Vec::new();
    for turn in 0..3 {
        for (a, b) in [(1.0, phi), (1.0, -phi), (-1.0, phi), (-1.0, -phi)] {
            let mut v = [0.0; 3];
            (v[(turn + 1) % 3], v[(turn + 2) % 3]) = (a, b);
            corners.push(v);
        }
    }
    let at = |v: [f64; 3]| format!("({}, {}, {})", v[0], v[1], v[2]);
    let mut s = String::from("use std\no := point\nfix((0, 0, 0)) o\n");
    let mut drawn: Vec<[f64; 3]> = Vec::new();
    for (i, &a) in corners.iter().enumerate() {
        for &b in &corners[i + 1..] {
            if ((0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt() - 2.0).abs() > 1e-9 {
                continue;
            }
            let (n, over) = (drawn.len(), [0, 1, 2].map(|k| 5.5 * (a[k] + b[k]) / 2.0));
            s += &format!("a{n} := point\nfix({}) a{n}\nb{n} := point\nfix({}) b{n}\n\
                           m{n} := point\nm{n} midpoint line(a{n}, b{n})\n\
                           construction r{n} := line(o, m{n})\nc{n} := point hint({})\n\
                           c{n} coincident r{n}\no distance(10.6) c{n}\n", at(a), at(b), at(over));
            drawn.push(over);
        }
    }
    assert_eq!(drawn.len(), 30);
    let e = build(&s);
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.settled() && r.method == "parts", "{r:?}");
    for (n, over) in drawn.iter().enumerate() {
        let c = sk.entity_params(ent(&e, &format!("c{n}")));
        let far = c.iter().zip(over).map(|(&p, h)| (sk.params[p as usize].value - h).powi(2))
            .sum::<f64>().sqrt();
        assert!(far < 2.0, "c{n} stands {far} from where it is drawn");
    }
}
