//! **The least of a number** (§9.13 [0.370], #74): `least L` is met where no freedom of the drawing
//! makes `L` smaller, near where it is drawn, and refused by name where there is no such place.

use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, Diagnosis};
use gcs_core::least::Verdict;
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::newton::Method;
use gcs_core::program;
use gcs_core::solve::{solve, Drag, SolveOpts, NOT_LEAST};

use crate::common::read;

/// `body` drawn on the front page, with `L` declared and its least stated.
fn doc(params: &str, body: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nparam L: Length hint(30)\nleast L\n{params}\nin std.front {{\n{body}\n}}\n")
}

fn drawn(text: &str) -> Sketch {
    read(text).sketch
}

/// `text` elaborated whatever is wrong with it, and what its parse said.
fn asked(text: &str) -> (program::Elaborated, Vec<String>) {
    let (p, errs, _) = gcs_core::library::parse_linked(text);
    (program::elaborate(&p), errs.into_iter().map(|e| e.message).collect())
}

fn solved(text: &str) -> (Sketch, Diagnosis) {
    let mut sk = drawn(text);
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}: {:?}\n{text}", r.message, sk.leasts);
    let d = diagnose(&mut sk, Default::default());
    (sk, d)
}

/// The verdict of a drawing that has no least, left where its other rows put it.
fn refused(text: &str) -> (Verdict, String) {
    let mut sk = drawn(text);
    let r = solve(&mut sk, SolveOpts::default());
    assert!(!r.success, "met: {:?}\n{text}", sk.leasts);
    assert_eq!(r.status, NOT_LEAST);
    let d = diagnose(&mut sk, Default::default());
    assert_eq!(d.leasts.len(), 1, "{:?}", d.leasts);
    let said = gcs_core::report::least_text(&sk, &d.leasts[0], &|_| None);
    (d.leasts[0].verdict.clone(), said)
}

fn of(sk: &Sketch, name: &str) -> f64 {
    sk.params[sk.free_vars[name] as usize].value
}

const LADDER: &str = include_str!("../../examples/shortest_ladder.sv");

/// The ladder over a wall 1.2 m out and 2.4 m high: `(a^(2/3) + b^(2/3))^(3/2)`.
#[test]
fn the_shortest_ladder() {
    let (sk, d) = solved(LADDER);
    let closed = (1.2f64.cbrt().powi(2) + 2.4f64.cbrt().powi(2)).powf(1.5);
    assert!((of(&sk, "L") - closed).abs() < 1e-9, "{} for {closed}", of(&sk, "L"));
    assert_eq!(d.dof, 0, "the least takes the ladder's one freedom");
    assert_eq!(d.leasts[0].verdict, Verdict::Least);
    // the least is no surplus of the other rows, and the claim that reads it is met by it
    assert!(d.claims_violated.is_empty() && d.over.is_empty(), "{:?}", d.over);
}

/// Wherever it is drawn short of the walls, one least is found: it has one.
#[test]
fn the_ladder_from_far_seeds() {
    for (foot, top) in [("(1.5, 0)", "(0, 5.9)"), ("(4.9, 0)", "(0, 3.3)"), ("(2, 0)", "(0, 5.5)")] {
        let text = LADDER.replace("foot := point hint((3.6, 0))", &format!("foot := point hint({foot})"))
            .replace("top := point hint((0, 3.6))", &format!("top := point hint({top})"));
        assert!((of(&solved(&text).0, "L") - 4.994325821929754).abs() < 1e-9, "{foot}");
    }
}

/// A drawing stood exactly where `L` is greatest is a root of the first order, and no least.
#[test]
fn a_greatest_value_is_no_least() {
    let (sk, d) = solved(&doc("", "
        c := point
        k := circle(center: c)
        radius(20) k
        fix((0, 0)) c
        q := point
        fix((-30, 0)) q
        p := point hint((20, 0))
        p coincident k
        l := line(q, p)
        length(L) l"));
    assert!((of(&sk, "L") - 10.0).abs() < 1e-9);
    assert_eq!(d.leasts[0].verdict, Verdict::Least);
}

/// Of two leasts, the one it is drawn near.
#[test]
fn the_least_near_where_it_is_drawn() {
    // a point on an upright ellipse-like pair of places: two circles' near sides
    let at = |x: f64| of(&solved(&doc("", &format!("
        a := point
        fix((-30, 0)) a
        b := point
        fix((30, 0)) b
        o := point
        fix((0, 0)) o
        p := point hint(({x}, 14))
        u := line(a, p)
        v := line(p, b)
        length(M) u
        length(80 - M) v
        w := line(o, p)
        length(L) w")).replace("least L", "least L\nparam M: Length hint(40)").replace("80 -", "80mm -"))
        .0, "L");
    // an ellipse of half axes 40 and √(40² − 30²): least at the ends of its short axis
    for x in [-5.0, 5.0] {
        assert!((at(x) - 700f64.sqrt()).abs() < 1e-9, "{x}: {}", at(x));
    }
}

#[test]
fn where_nothing_moves_it() {
    let (_, d) = solved(&doc("", "
        a := point
        b := point hint((40, 1))
        l := line(a, b)
        fix((0, 0)) a
        horizontal l
        length(40) l
        length(L) l"));
    assert_eq!(d.leasts[0].verdict, Verdict::Unmoved);
    assert_eq!(d.dof, 0);
    assert!(d.over.is_empty(), "it takes nothing, so it is no surplus");
}

/// It takes the freedoms `L` depends on and no other.
#[test]
fn a_freedom_it_does_not_read_stays_one() {
    let (sk, d) = solved(&doc("", "
        a := point
        b := point hint((40, 3))
        l := line(a, b)
        fix((0, 0)) a
        length(>= 30) l
        length(L) l
        z := point hint((90, 90))"));
    assert!((of(&sk, "L") - 30.0).abs() < 1e-9);
    assert_eq!(d.dof, 3, "the line still turns, and the loose point is loose");
    let bound = sk.constraints.iter().find(|c| c.bound.is_some()).expect("the bound").id;
    assert_eq!(d.leasts[0].held_by, vec![bound]);
}

/// A bound still only rules out: it is `least` that moves, and the bound is where it stops.
#[test]
fn a_bound_is_where_it_stops() {
    let (sk, d) = solved(&doc("", "
        a := point
        fix((0, 0)) a
        b := point hint((40, 30))
        l := line(a, b)
        a distance(>= 12, along: u) b
        a distance(>= 5, along: v) b
        length(L) l"));
    assert!((of(&sk, "L") - 13.0).abs() < 1e-9);
    assert_eq!((d.dof, d.leasts[0].held_by.len()), (0, 2));
    // one it does not come to governs nothing
    let (sk, d) = solved(&LADDER.replace("length(L) ladder", "length(L) ladder\n  corner distance(>= 2m) foot"));
    assert!((of(&sk, "L") - 4.994325821929754).abs() < 1e-9);
    assert!(d.leasts[0].held_by.is_empty());
}

/// A bound met on the way that is not what holds `L` up in the end is let go.
#[test]
fn a_bound_it_only_passes_is_let_go() {
    let (sk, d) = solved(&doc("", "
        c := point
        fix((0, 0)) c
        r := point
        fix((22, 9)) r
        p := point hint((40, 6))
        r distance(>= 8) p
        w := line(c, p)
        length(L) w
        length(>= 5) w"));
    assert!((of(&sk, "L") - 5.0).abs() < 1e-7, "{}", of(&sk, "L"));
    assert_eq!(d.leasts[0].held_by.len(), 1);
}

/// A bound may read `L`: the least number no less than each of several is their largest, least.
#[test]
fn a_bound_may_read_it() {
    let body = "
        a := point
        fix((0, 0)) a
        c := point
        fix((30, 10)) c
        k := line(a, c)
        b := point hint((20, 4))
        b coincident k
        a distance(<= L) b
        b distance(<= L) c";
    let half = 1000f64.sqrt() / 2.0;
    for hint in ["30", "3"] {
        let (sk, d) = solved(&doc("", body).replace("hint(30)", &format!("hint({hint})")));
        assert!((of(&sk, "L") - half).abs() < 1e-9, "{}", of(&sk, "L"));
        assert_eq!((d.dof, d.leasts[0].held_by.len()), (0, 2));
    }
    // and only there: with no least it is a number nothing settles
    let (e, errs) = asked(&doc("", body).replace("least L\n", ""));
    assert!(e.diags.iter().any(|d| d.code == program::Code::E040
        && d.message.contains("a bound may not bind an unknown")), "{errs:?} {:?}", e.diags);
}

#[test]
fn where_there_is_none() {
    let line = "
        a := point
        b := point hint((40, 1))
        l := line(a, b)
        fix((0, 0)) a\n";
    // a length that shrinks to nothing, its line with it
    let (v, said) = refused(&doc("", &format!("{line} length(L) l")));
    assert_eq!(v, Verdict::Vanishes);
    assert!(said.contains("nothing holds L up, it shrinks to nothing"), "{said}");
    // one that comes to exactly nothing, everything else met there
    let (v, said) = refused(&doc("", "
        g0 := point
        g1 := point hint((50, 0))
        fix((0, 0)) g0
        g := line(g0, g1)
        horizontal g
        length(50) g
        b := point hint((20, 9))
        b distance(L) g"));
    assert_eq!(v, Verdict::Nothing);
    assert!(said.contains("exactly nothing: state it 0"), "{said}");
    // one that falls without end
    let (v, said) = refused(&doc("", &format!("{line} horizontal l\n length(100mm - L) l")));
    assert!(matches!(v, Verdict::Falls(Some(_))), "{v:?}");
    assert!(said.contains("falls without end"), "{said}");
    // one that falls until another length is used up
    let (v, _) = refused(&doc("", &format!("{line} horizontal l\n length(L + 5mm) l")));
    assert!(matches!(v, Verdict::Spent(_)), "{v:?}");
    // and one that falls until a stated orientation would turn over
    let (v, _) = refused(&doc("", "
        a := point
        b := point
        fix((0, 0)) a
        fix((50, 0)) b
        p := point hint((20, 30))
        ccw(a, b, p)
        o := point
        fix((20, -100)) o
        m := line(o, p)
        vertical m
        length(L) m"));
    assert_eq!(v, Verdict::Turns);
}

/// A signed measure's least may be below nothing.
#[test]
fn a_signed_number_goes_on_below_nothing() {
    let (sk, _) = solved(&doc("", "
        c := point
        k := circle(center: c)
        radius(20) k
        fix((0, 10)) c
        o := point
        fix((0, 0)) o
        p := point hint((3, 28))
        p coincident k
        o distance(L, along: v) p"));
    assert!((of(&sk, "L") + 10.0).abs() < 1e-9, "{}", of(&sk, "L"));
}

const TWO: &str = "
        a := point
        fix((0, 20)) a
        b := point
        fix((50, 20)) b
        g0 := point
        g1 := point hint((60, 0))
        fix((0, 0)) g0
        g := line(g0, g1)
        horizontal g
        length(60) g
        p := point hint((30, 0))
        p coincident g
        l := line(a, p)
        length(L) l";

#[test]
fn two_share_no_freedom() {
    let second = "param M: Length hint(30)\nleast M";
    let (v, said) =
        refused(&doc(second, &format!("{TWO}\n m := line(p, b)\n length(M) m")));
    assert!(matches!(v, Verdict::Shared(_)), "{v:?}");
    assert!(said.contains("least L") && said.contains("least M"), "{said}");
    // two that share none are each met
    let (sk, d) = solved(&doc(second, &format!(
        "{TWO}\n q := point hint((40, 0))\n q coincident g\n m := line(q, b)\n length(M) m")));
    assert!((of(&sk, "L") - 20.0).abs() < 1e-9 && (of(&sk, "M") - 20.0).abs() < 1e-9);
    assert_eq!(d.dof, 0);
}

/// Dragged, a drawing keeps its least: what is held by it does not follow the pointer, and what is
/// free moves with `L` least again at each place.
#[test]
fn a_drag_keeps_it() {
    let text = doc("", "
        g0 := point
        g1 := point hint((60, 0))
        fix((0, 0)) g0
        fix((60, 0)) g1
        g := line(g0, g1)
        p := point hint((30, 0))
        p coincident g
        a := point hint((10, 20))
        a distance(>= 15) g
        l := line(a, p)
        length(L) l
        a distance(20) g");
    let (mut sk, d) = solved(&text);
    assert_eq!(d.dof, 1, "the pair slides along");
    let a = (0..sk.points.len()).find(|&i| (sk.point_xy(i).1.abs() - 20.0).abs() < 1e-6).expect("a");
    let (x, y) = sk.point_xy(a);
    let mut drag = Drag::new(&mut sk, a, x, y, Method::DogLeg, 1.0, Vec::new(), 0.05);
    for to in [15.0, 22.0, 41.0] {
        assert!(drag.move_to(&mut sk, to, y).success);
        assert!((sk.point_xy(a).0 - to).abs() < 1e-6, "{:?}", sk.point_xy(a));
        assert!((of(&sk, "L") - 20.0).abs() < 1e-9, "{}", of(&sk, "L"));
    }
    drag.end(&mut sk);
    let d = diagnose(&mut sk, Default::default());
    assert_eq!((d.dof, &d.leasts[0].verdict), (1, &Verdict::Least));

    // the ladder has no freedom left: a pull at its foot moves nothing
    let (mut sk, _) = solved(LADDER);
    let foot = (0..sk.points.len()).find(|&i| (sk.point_xy(i).0 - 3.104881262361839).abs() < 1e-7
        && sk.point_xy(i).1.abs() < 1e-7).expect("foot");
    let mut drag = Drag::new(&mut sk, foot, 3.1, 0.0, Method::DogLeg, 1.0, Vec::new(), 0.05);
    drag.move_to(&mut sk, 4.5, 0.0);
    drag.end(&mut sk);
    assert!((of(&sk, "L") - 4.994325821929754).abs() < 1e-8, "{}", of(&sk, "L"));
    assert!((sk.point_xy(foot).0 - 3.104881262361839).abs() < 1e-5);
}

/// A drawing loaded where its least is met reads as held by it, and one moved off it does not.
#[test]
fn a_diagnosis_reads_it_where_the_drawing_stands() {
    let (sk, _) = solved(LADDER);
    let json = gcs_core::io::to_json(&sk);
    let mut again = gcs_core::io::from_json(&json).expect("it loads");
    let d = diagnose(&mut again, Default::default());
    assert_eq!((d.dof, d.leasts.len()), (0, 1));
    // stood off its least, its rows met, it is held by nothing: the freedom is there to see
    again.leasts.clear();
    let p = again.free_vars["L"];
    again.params[p as usize].value = 5.2;
    again.params[p as usize].fixed = true;
    assert!(solve(&mut again, SolveOpts { retry: false, ..Default::default() }).success);
    again.params[p as usize].fixed = false;
    let d = diagnose(&mut again, Default::default());
    assert_eq!((d.dof, d.leasts.len()), (1, 0), "{:?}", d.leasts);
}

#[test]
fn where_it_may_stand() {
    let said = |text: &str, code: &str, words: &str| {
        let (e, errs) = asked(text);
        let met = e.diags.iter().any(|d| d.code.as_str() == code && d.message.contains(words))
            || code == "E001" && errs.iter().any(|m| m.contains(words));
        assert!(met, "{errs:?} {:?}\n{text}", e.diags);
    };
    let page = "in std.front { a := point\n fix((0, 0)) a }\n";
    said(&format!("unit mm\nuse std\nK := 5\nleast K\n{page}"), "E040", "declare `param K: Length`");
    said(&format!("unit mm\nuse std\nleast K\n{page}"), "E040", "declare `param K: Length`");
    said(&format!("unit mm\nuse std\nparam t: Angle over (0, 90)\nleast t\n{page}"), "E040", "`t` runs");
    said(&format!("unit mm\nuse std\nparam L: Length\nleast L\nclaim least L\n{page}"), "E001", "no claim");
    said(&format!("unit mm\nuse std\nparam L: Length\nleast L\nleast L\n{page}"), "E040", "already");
}

/// Its statement prints as it is written, and a drawing may still call something `least`.
#[test]
fn it_reads_back() {
    let text = "unit mm\nuse std\nparam L: Length hint(30)\nleast L\nin std.front {\n  least := point\n  \
                fix((0, 0)) least\n}\n";
    let e = read(text);
    assert_eq!(e.sketch.constraints.iter().filter(|c| c.kind == CKind::Least).count(), 1);
    // a sketch written back as source states it too
    let mut lifted = program::to_program(&e.sketch);
    let again = gcs_core::syntax::render_flat(&mut lifted).expect("it prints").to_string();
    assert!(again.contains("param L: Length") && again.contains("least L\n"), "{again}");
    let (mut p, _) = gcs_core::syntax::parse(text);
    assert!(gcs_core::syntax::render_flat(&mut p).expect("it prints").contains("least L\n"));
}

/// Two circles that cross: the least way from a point of one to a point of the other is nothing,
/// for they meet, and is said to be.  On its way there the length passes some thousandths of a millimetre, where
/// its curvature, one over it, turns within the step a difference is taken over: read by one step
/// the two readings of a second derivative stood too far apart, and `L` was refused for how a
/// circle's own statement curves.
#[test]
fn a_length_about_to_vanish_is_read_surely() {
    for (x, y) in [(60, 30), (55, 34), (20, 20), (80, 20), (50, -35)] {
        let (v, said) = refused(&doc("", &format!("
            o := fix((0, 0)) point
            c := fix((50, 0)) point
            a := point hint((20, 5))
            b := point hint(({x}, {y}))
            a distance(20) o
            b distance(35) c
            a distance(L) b")));
        assert_eq!(v, Verdict::Nothing, "from ({x}, {y}): {said}");
    }
}

/// The shortest way between two lines in space is square to both.
#[test]
fn in_space() {
    let (sk, d) = solved("unit mm\nuse std\nparam L: Length hint(60)\nleast L\n\
        a := fix((0, 0, 0)) point\nb := fix((50, 0, 0)) point\n\
        c := fix((0, 30, 40)) point\nd := fix((50, 30, 10)) point\n\
        l := line(a, b)\nm := line(c, d)\n\
        p := point hint((20, 5, 5))\nq := point hint((25, 25, 25))\n\
        p coincident l\nq coincident m\nr := line(p, q)\nlength(L) r\n");
    assert!((of(&sk, "L") - 30.0).abs() < 1e-9, "{}", of(&sk, "L"));
    assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least));
}

/// Seen from the centre of its curvature a vertex of an ellipse is nearest only to fourth order:
/// the second order says nothing there, and the report says that and claims no more.
#[test]
fn a_least_its_second_order_does_not_show_is_said_so() {
    let (sk, d) = solved(&doc("param M: Length hint(65)", "
        a := fix((-30, 0)) point
        b := fix((30, 0)) point
        o := fix((22.5, 0)) point
        p := point hint((39, 5))
        u := line(a, p)
        v := line(p, b)
        length(M) u
        length(80mm - M) v
        w := line(o, p)
        length(L) w"));
    assert!((of(&sk, "L") - 17.5).abs() < 1e-6, "{}", of(&sk, "L"));
    assert_eq!(d.leasts[0].verdict, Verdict::Degenerate);
    assert!(!d.leasts[0].verdict.told(), "a reader is shown what is said of it");
    assert_eq!(d.dof, 1, "a freedom not surely taken is not counted taken");
}

/// A drawing free to swing whole keeps that freedom, and is no less surely at its least for it.
#[test]
fn a_drawing_that_swings_whole() {
    let (sk, d) = solved(&doc("", "
        a := fix((0, 0)) point
        b := point hint((14, 14))
        p := point hint((50, 10))
        u := line(a, b)
        v := line(a, p)
        w := line(b, p)
        length(20) u
        length(50) v
        length(L) w"));
    assert!((of(&sk, "L") - 30.0).abs() < 1e-9, "{}", of(&sk, "L"));
    assert_eq!((d.dof, &d.leasts[0].verdict), (1, &Verdict::Least));
}

/// **Against a search that shares nothing with it**: random four-bars, the least distance from a
/// place to the coupler's middle, and every least of that distance found by walking the crank round
/// on both of its branches.
#[test]
fn agrees_with_an_independent_search() {
    let mut rng = gcs_core::rng::Rng::new(74);
    let mut met = 0;
    for _ in 0..30 {
        let (r, s, c) = (rng.uniform(8.0, 14.0), rng.uniform(22.0, 34.0), rng.uniform(34.0, 46.0));
        let (x, y) = (rng.uniform(-10.0, 45.0), rng.uniform(-35.0, 35.0));
        let ground = 40.0;
        // the coupler's middle with the crank at `t`, on the branch `up`
        let middle = |t: f64, up: f64| -> Option<(f64, f64)> {
            let (px, py) = (r * t.cos(), r * t.sin());
            let (dx, dy) = (ground - px, -py);
            let d = dx.hypot(dy);
            let a = (c * c - s * s + d * d) / (2.0 * d);
            let h = c * c - a * a;
            (h >= 0.0).then(|| {
                let h = up * h.sqrt();
                let (qx, qy) = (px + (a * dx - h * dy) / d, py + (a * dy + h * dx) / d);
                ((px + qx) / 2.0, (py + qy) / 2.0)
            })
        };
        let far = |t: f64, up: f64| middle(t, up).map(|(a, b)| (a - x).hypot(b - y));
        let n = 4000;
        let step = std::f64::consts::TAU / n as f64;
        let mut leasts = Vec::new();
        for up in [1.0, -1.0] {
            for i in 0..n {
                let t = i as f64 * step;
                let (Some(a), Some(b), Some(c)) = (far(t - step, up), far(t, up), far(t + step, up))
                    else { continue };
                if b <= a && b <= c {
                    let (mut lo, mut hi) = (t - step, t + step);
                    for _ in 0..100 {
                        let (u, v) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                        if far(u, up) < far(v, up) { hi = v } else { lo = u }
                    }
                    leasts.extend(far(lo, up));
                }
            }
        }
        let t = rng.uniform(0.0, std::f64::consts::TAU);
        let Some((mx, my)) = middle(t, 1.0) else { continue };
        let (px, py) = (r * t.cos(), r * t.sin());
        let mut sk = drawn(&doc("", &format!("
            a := fix((0, 0)) point
            b := fix(({ground}, 0)) point
            o := fix(({x}, {y})) point
            p := point hint(({px}, {py}))
            q := point hint(({}, {}))
            m := point hint(({mx}, {my}))
            crank := line(a, p)
            rod := line(p, q)
            rocker := line(q, b)
            length({r}) crank
            length({c}) rod
            length({s}) rocker
            m midpoint rod
            w := line(o, m)
            length(L) w", 2.0 * mx - px, 2.0 * my - py)));
        let res = solve(&mut sk, SolveOpts::default());
        assert!(res.success, "{:?}", sk.leasts);
        let l = of(&sk, "L");
        assert!(leasts.iter().any(|m| (m - l).abs() < 1e-7), "{l} is none of {leasts:?}");
        assert!(l <= (mx - x).hypot(my - y) + 1e-9, "never above where it is drawn");
        met += 1;
    }
    assert!(met >= 20, "{met} drawn");
}

/// A radius the drawing finds passes nothing on the way down and comes out a length, 5 and no -5
/// (`System::positive`): the centre goes from one side of the point its circle is through to the
/// other, under `far`.
#[test]
fn a_radius_passed_through_nothing_is_no_negative_one() {
    let (sk, _) = solved(&doc("", "
        o := fix((0, 0)) point
        p := fix((10, 0)) point
        far := fix((15, 5)) point
        c := point hint((5, 0))
        c distance(0, along: v) o
        k := circle(center: c) hint(r: 5)
        p coincident k
        c distance(L) far"));
    assert!((of(&sk, "L") - 5.0).abs() < 1e-9);
    let r = sk.params[sk.circles[0].radius as usize].value;
    assert!((r - 5.0).abs() < 1e-6, "{r}");
}

/// And one that comes to nothing where the figure turns over is where the lowering ends: `big`
/// touches `small` from outside, and past no radius of it `L` would fall on with `small` round it.
#[test]
fn a_radius_is_not_taken_past_nothing() {
    let (v, said) = refused(&doc("", "
        a := fix((0, 0)) point
        b := fix((30, 0)) point
        big := circle(center: a) hint(r: 8)
        small := circle(center: b) hint(r: 22)
        big tangent(external: true) small
        w := point hint((40, 12))
        w coincident small
        far := fix((31, 40)) point
        w distance(L) far"));
    assert!(matches!(v, Verdict::Shrinks(_)), "{v:?}");
    assert!(said.contains("shrunk to nothing"), "{said}");
}

/* -- a bound along a curve (#74) ----------------------------------------------------------------- */

/// The line nearest an arc throughout: half its sagitta from it at both ends and at the crown.
#[test]
fn the_line_nearest_an_arc() {
    let (sk, d) = solved(&doc("", "
        o := fix((0, 0)) point
        a := fix((-30, 40)) point
        b := fix((30, 40)) point
        k := arc(center: o, start: b, end: a)
        c := point hint((-30, 30))
        e := point hint((30, 52))
        fix(x == -30) c
        fix(x == 30) e
        g := line(c, e)
        every q in k: q distance(<= L) g"));
    assert!((of(&sk, "L") - 5.0).abs() < 1e-6, "{}", of(&sk, "L"));
    assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least));
    assert_eq!(d.leasts[0].held_by.len(), 1);
}

/// A round on an arm, from a fixed place: its farthest point is nearest, or its nearest, where the
/// arm points at the place.
#[test]
fn a_round_on_an_arm() {
    for (word, least) in [("every", 15.0), ("some", 5.0)] {
        let (sk, d) = solved(&doc("", &format!("
            o := fix((0, 0)) point
            c := point hint((60, 20))
            arm := line(o, c)
            length(60) arm
            k := circle(center: c)
            radius(5) k
            p := fix((30, 40)) point
            {word} q in k: p distance(<= L) q")));
        assert!((of(&sk, "L") - least).abs() < 1e-6, "{word}: {}", of(&sk, "L"));
        assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least), "{word}");
    }
}

/// A line that can lie on the other is no distance from it: the least is nothing, and said so.
#[test]
fn a_band_that_closes_is_exactly_nothing() {
    let (v, said) = refused(&doc("", "
        a := fix((-30, 40)) point
        b := fix((30, 45)) point
        k := line(a, b)
        c := point hint((-30, 30))
        e := point hint((30, 52))
        fix(x == -30) c
        fix(x == 30) e
        g := line(c, e)
        every q in k: q distance(<= L) g"));
    assert_eq!(v, Verdict::Nothing);
    assert!(said.contains("exactly nothing"), "{said}");
}

/// The toe of a Jansen leg with the crank at `t` (`posed`).
fn toe(rods: &[f64; 12], t: f64) -> Option<(f64, f64)> {
    posed(rods, t).map(|p| p.0)
}

/// How near two of its rods come to lying in line there, as the height of the triangle they close.
fn least_height(rods: &[f64; 12], t: f64) -> f64 {
    posed(rods, t).map_or(0.0, |p| p.1)
}

/// A Jansen leg read here, from its rods alone: the toe with the crank at `t`, by where circles
/// meet, and the least height of the triangles so closed.  `rods` are `a, l, b, c, d, e, f, g, h, i,
/// j, k`.
fn posed(rods: &[f64; 12], t: f64) -> Option<((f64, f64), f64)> {
    let [a, l, b, c, d, e, f, g, h, i, j, k] = *rods;
    type P = (f64, f64);
    // where the circles about `p` and `q` meet, on the left of `p → q` or the right of it
    let mut least = f64::MAX;
    let mut meet = |p: P, r: f64, q: P, s: f64, left: f64| -> Option<P> {
        let (dx, dy) = (q.0 - p.0, q.1 - p.1);
        let w = dx.hypot(dy);
        let x = (r * r - s * s + w * w) / (2.0 * w);
        let y = r * r - x * x;
        (y >= 0.0).then(|| {
            least = least.min(y.sqrt());
            let y = left * y.sqrt();
            (p.0 + (x * dx - y * dy) / w, p.1 + (x * dy + y * dx) / w)
        })
    };
    let pivot = (-a, -l);
    let t = t.to_radians() + l.atan2(a);
    let pin = (15.0 * t.cos(), 15.0 * t.sin());
    let top = meet(pivot, b, pin, j, 1.0)?;
    let knee = meet(pivot, c, pin, k, -1.0)?;
    let back = meet(pivot, d, top, e, 1.0)?;
    let heel = meet(back, f, knee, g, -1.0)?;
    let toe = meet(knee, i, heel, h, 1.0)?;
    Some((toe, least))
}

/// What the leg's path comes to over the stance, `-70deg` to `50deg`, and over a whole turn: the
/// band over the lowest place of the whole path, the stride and the step.
fn stride(rods: &[f64; 12]) -> Option<[f64; 3]> {
    let at = |from: f64, to: f64, n: usize| -> Option<Vec<(f64, f64)>> {
        (0..=n).map(|k| toe(rods, from + (to - from) * k as f64 / n as f64)).collect()
    };
    let span = |p: &[(f64, f64)]| p.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.1), h.max(p.1)));
    let (stance, turn) = (at(-70.0, 50.0, 1200)?, at(0.0, 360.0, 3600)?);
    let ((lo, hi), (low, high)) = (span(&stance), span(&turn));
    Some([hi - lo.min(low), stance[1200].0 - stance[0].0, high - low])
}

const JANSEN: [f64; 12] =
    [38.0, 7.8, 41.5, 39.3, 40.1, 55.8, 39.4, 36.7, 65.7, 49.0, 50.0, 61.9];

/// **The flattest stance three rods give** (#74): the band is the least there is, five places of the
/// path on its edges in turn, and a drawing followed round the stance keeps it.
#[test]
fn the_flattest_stance_of_three_rods() {
    let src = include_str!("../../examples/generation/level_stride.sv");
    let src = src.replace("band := 0.25mm ", "param L: Length hint(0.25)\nleast L ")
        .replace("every q in path: ground distance(in: (0mm, band), along: std.z) q",
                 "every q in path: ground distance(>= 0mm, along: std.z) q\n\
                  every q in path: ground distance(<= L, along: std.z) q");
    let (sk, d) = solved(&src);
    assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least));
    assert_eq!(d.leasts[0].held_by.len(), 2);
    let mut rods = JANSEN;
    for (i, n) in [(7, "leg.g"), (8, "leg.h"), (9, "leg.i")] {
        rods[i] = of(&sk, n);
    }
    let ys: Vec<f64> = (0..=1200).map(|k| toe(&rods, -70.0 + 0.1 * f64::from(k)).unwrap().1).collect();
    let (lo, hi) = ys.iter().fold((f64::MAX, f64::MIN), |(l, h), y| (l.min(*y), h.max(*y)));
    assert!((hi - lo - of(&sk, "L")).abs() < 1e-5 && (hi - lo - 0.20621).abs() < 1e-5, "{}", hi - lo);
    // Chebyshev's: on one edge and the other in turn, once more than the numbers it is least over
    let mut turns = Vec::new();
    for y in &ys {
        let edge = if hi - y < 1e-5 { 1 } else if y - lo < 1e-5 { -1 } else { continue };
        if turns.last() != Some(&edge) {
            turns.push(edge);
        }
    }
    assert_eq!(turns.len(), 5, "{turns:?}");
    let f = gcs_core::follow::follow(&sk, "t").expect("followed");
    assert!(f.singular.is_none());
    let l = sk.free_vars["L"] as usize;
    assert!(f.stations.iter().all(|s| (s.x[l] - of(&sk, "L")).abs() < 1e-9));
}

/// **A least at the limit of the motion says so** (#1799): with the crank pin 70 mm from the knee
/// the foot's band goes on narrowing as the rod `g` shortens, up to where the heel's two rods come
/// into one line, past which the leg cannot be turned through the stance.  By circles, apart from
/// the solver, the back stands farthest from the knee with the crank straight out from the pivot,
/// `theta` nothing.
#[test]
fn a_least_at_the_limit_of_the_motion_says_what_comes_into_line() {
    let src = include_str!("../../examples/generation/flattest_stride.sv");
    let src = src.replace("k := 61.9 ", "k := 70 ");
    let e = crate::common::linked::build(&src);
    assert!(e.ok(), "{:?}", e.diags);
    let mut sk = e.sketch.clone();
    assert_eq!(solve(&mut sk, SolveOpts::default()).status, NOT_LEAST);
    let d = diagnose(&mut sk, Default::default());
    let Verdict::Halts { on, at, bars: Some(bars) } = d.leasts[0].verdict.clone() else {
        panic!("{:?}", d.leasts)
    };
    assert_eq!(at.kind, gcs_core::follow::Kind::Limit);
    assert!(at.at.abs() < 0.5, "stops at {}", at.at);
    let line = |i: u32| e.map.said(EntRef::new(EntKind::Line, i as usize));
    let mut bars = bars.map(|b| line(b).expect("named"));
    bars.sort();
    assert_eq!(bars, ["leg.lg", "leg.rod_f"]);
    assert_eq!(e.map.said(EntRef::new(EntKind::Curve, on as usize)).as_deref(), Some("stance"));
    let said = gcs_core::report::least_text(&sk, &d.leasts[0], &|r| e.map.said(r));
    for word in ["no least eps", "`stance`", "leg.lg", "leg.rod_f", "in one line"] {
        assert!(said.contains(word), "{word}: {said}");
    }
}

/// The least of `f` a simplex comes to from `at` (Nelder and Mead), begun again where it stops.
fn simplex(f: impl Fn(&[f64; 12]) -> f64, mut at: [f64; 12]) -> f64 {
    let mut found = f(&at);
    for _ in 0..12 {
        let mut s: Vec<([f64; 12], f64)> = (0..=12).map(|k| {
            let mut x = at;
            if k > 0 {
                x[k - 1] += 0.5;
            }
            (x, f(&x))
        }).collect();
        for _ in 0..1500 {
            s.sort_by(|a, b| a.1.total_cmp(&b.1));
            let mid: [f64; 12] =
                std::array::from_fn(|i| s[..12].iter().map(|x| x.0[i]).sum::<f64>() / 12.0);
            let worst = s[12];
            let try_at = |t: f64| {
                let x: [f64; 12] = std::array::from_fn(|i| mid[i] + t * (worst.0[i] - mid[i]));
                (x, f(&x))
            };
            let over = try_at(-1.0);
            let next = if over.1 < s[0].1 {
                let far = try_at(-2.0);
                if far.1 < over.1 { far } else { over }
            } else if over.1 < s[11].1 {
                over
            } else {
                try_at(if over.1 < worst.1 { -0.5 } else { 0.5 })
            };
            if next.1 < worst.1 {
                s[12] = next;
            } else {
                let best = s[0].0;
                for x in &mut s[1..] {
                    x.0 = std::array::from_fn(|i| 0.5 * (x.0[i] + best[i]));
                    x.1 = f(&x.0);
                }
            }
        }
        s.sort_by(|a, b| a.1.total_cmp(&b.1));
        (at, found) = s[0];
    }
    found
}

/// **#74's own test.**  All twelve proportions free and only what is wanted of the walk stated: the
/// stride Jansen's leg makes over the stance, a step of 22, and never below the ground.  The band is
/// read here off the rods alone, and is no wider than a crude optimiser that shares nothing with the
/// solver comes to on the same leg.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 40 s: twelve rods and a search beside")]
fn a_leg_from_what_is_wanted_of_its_walk() {
    let (sk, d) = solved(include_str!("fixtures/walking_leg.sv"));
    // where it is left it still falls: met, said, and never passed for the least or for a drawing
    // that is wholly stated
    let least = d.leasts[0].verdict.clone();
    assert!(least.met() && (least.told() || d.dof > 0), "{least:?}, {} free", d.dof);
    let mut rods = [of(&sk, "a"), of(&sk, "l"), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    for (i, n) in ["b", "c", "d", "e", "f", "g", "h", "i", "j", "k"].iter().enumerate() {
        rods[i + 2] = of(&sk, &format!("leg.{n}"));
    }
    let [band, length, step] = stride(&rods).expect("it turns whole");
    assert!((band - of(&sk, "eps")).abs() < 1e-3, "{band} read here, {} solved", of(&sk, "eps"));
    assert!((length - 46.18).abs() < 1e-3 && step > 22.0 - 1e-3, "{length}, {step}");
    // a leg somebody could build, and one assembly all the way round: no rod out of all proportion,
    // no pair of rods come into line, where the leg could fold the other way, and no leap of the toe
    assert!(rods[2..].iter().all(|r| (15.0..90.0).contains(r)), "{rods:?}");
    let closest = (0..7200).map(|k| least_height(&rods, 0.05 * f64::from(k))).fold(f64::MAX, f64::min);
    assert!(closest > 1.0, "{closest} mm from folding: {rods:?}");
    let track: Vec<(f64, f64)> =
        (0..=7200).map(|k| toe(&rods, 0.05 * f64::from(k)).expect("it turns whole")).collect();
    let leap = track.windows(2).map(|p| (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1)).fold(0.0, f64::max);
    assert!(leap < 0.5, "{leap} mm in a twentieth of a degree");
    // what is asked, as a price
    let priced = |x: &[f64; 12]| stride(x).map_or(1e6, |[band, length, step]| {
        band + 10.0 * (length - 46.18).abs() + 10.0 * (22.0 - step).max(0.0)
    });
    let other = simplex(priced, JANSEN);
    assert!(band <= other && band < 0.17, "{band} to the search's {other}");
}

/* -- a limit along a parameter (#74) ------------------------------------------------------------- */

const CRANK: &str = "o := fix((0, 0)) point
        o2 := fix((100, 0)) point
        base := line(o, o2)
        pin := point hint((20, 0))
        arm := line(o, pin)
        length(20) arm
        base angle(t) arm";

/// The guard over a crank's rod as low as the whole turn lets it stand: 3 over the middle of the rod
/// where the pin is up, `(20 + 5) / 2` high.
#[test]
fn the_least_a_whole_turn_lets_a_guard_stand() {
    let (sk, d) = solved(&format!("{}over t {{ mid distance(>= 3mm, along: std.z) guard }}\n", doc(
        "param t: Angle over (0deg, 360deg)", &format!("{CRANK}
        slide := point hint((80, 0))
        fix(y == 5) slide
        rod := line(pin, slide)
        length(60) rod
        mid := point hint((50, 5))
        mid midpoint rod
        guard := point hint(y: 60)
        fix(x == 0) guard
        o distance(L, along: v) guard"))));
    assert!((of(&sk, "L") - 15.5).abs() < 1e-6, "{}", of(&sk, "L"));
    assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least));
    assert_eq!(d.leasts[0].held_by.len(), 1);
}

/// The place nearest a pin wherever it is on its turn: its axle.
#[test]
fn the_place_nearest_a_whole_turn() {
    let (sk, d) = solved(&format!("{}over t {{ c distance(<= L) pin }}\n", doc(
        "param t: Angle over (0deg, 360deg)", &format!("{CRANK}\n        c := point hint((3, 9))"))));
    assert!((of(&sk, "L") - 20.0).abs() < 1e-6, "{}", of(&sk, "L"));
    assert_eq!((d.dof, &d.leasts[0].verdict), (0, &Verdict::Least));
}

/// **The two ways to say it come to one leg**: the band read along the toe's path, and over the
/// motion that draws it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, the leg followed at each step")]
fn a_stance_said_of_the_motion_is_the_stance_said_of_the_path() {
    let src = include_str!("../../examples/generation/level_stride.sv");
    let src = src.replace("band := 0.25mm ", "param L: Length hint(0.25)\nleast L ")
        .replace("every q in path: ground distance(in: (0mm, band), along: std.z) q",
                 "over t {\n  ground distance(>= 0mm, along: std.z) leg.toe\n  \
                  ground distance(<= L, along: std.z) leg.toe\n}");
    let (sk, d) = solved(&src);
    assert!((of(&sk, "L") - 0.20621).abs() < 1e-5, "{}", of(&sk, "L"));
    assert!(d.leasts[0].verdict.met());
}

/// **The smallest round over several**: against each circle read at 720 places and a search over
/// the centre that shares nothing with the solver.
#[test]
fn a_least_over_curves_agrees_with_an_independent_search() {
    let mut rng = gcs_core::rng::Rng::new(7401);
    for case in 0..20 {
        let rounds: Vec<[f64; 3]> = (0..4).map(|_| {
            [80.0 * rng.next() - 40.0, 80.0 * rng.next() - 40.0, 3.0 + 12.0 * rng.next()]
        }).collect();
        let body: String = rounds.iter().enumerate().map(|(i, [x, y, r])| format!(
            "o{i} := fix(({x:.6}, {y:.6})) point\n k{i} := circle(center: o{i})\n radius({r:.6}) k{i}\n\
             every q in k{i}: c distance(<= L) q\n")).collect();
        let (sk, _) = solved(&doc("", &format!("c := point hint((1, 2))\n{body}")));
        let places: Vec<(f64, f64)> = rounds.iter().flat_map(|&[x, y, r]| (0..720).map(move |k| {
            let t = f64::from(k).to_radians() / 2.0;
            (x + r * t.cos(), y + r * t.sin())
        })).collect();
        let far = |x: f64, y: f64| {
            places.iter().map(|p| (p.0 - x).hypot(p.1 - y)).fold(0.0, f64::max)
        };
        // the farthest distance is convex in the centre: thirds of one coordinate, and of the other
        let least = |f: &dyn Fn(f64) -> f64| {
            let (mut a, mut b) = (-80.0, 80.0);
            for _ in 0..60 {
                let (p, q) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                if f(p) < f(q) { b = q } else { a = p }
            }
            f(0.5 * (a + b))
        };
        let found = least(&|x| least(&|y| far(x, y)));
        // the places miss the farthest point of a round by at most this
        let missed = 15.0 * (1.0 - (std::f64::consts::PI / 720.0).cos());
        let l = of(&sk, "L");
        assert!(l < found + missed + 1e-5 && l > found - 1e-5, "case {case}: {l} to {found}");
        // and it is what the drawing's own centre comes to
        let e = asked(&doc("", &format!("c := point hint((1, 2))\n{body}"))).0;
        let (x, y) = sk.point_xy(e.map.ent_named("c").expect("`c`").i());
        assert!((far(x, y) - l).abs() < missed + 1e-5, "case {case}: {} at its centre", far(x, y));
    }
}

/// Where `least` may not stand, or is of no declared number, the refusal says what to write.
#[test]
fn a_least_misplaced_says_what_to_write() {
    let said = |body: &str| asked(&doc("", &format!("a := fix((0, 0)) point\n{body}"))).1.join("; ");
    let m = said("b := point hint((9, 0))\nl := line(a, b)\nlength(L) l\nleast L");
    assert!(m.contains("the document's top") && m.contains("`param L: Length`"), "{m}");
    let m = asked("unit mm\nuse std\nin std.front {\na := point\nb := point hint((1, 0))\n\
                   l := line(a, b)\n}\nleast length(l)\n").1;
    let m = m.join("; ");
    assert!(m.contains("a declared number") && m.contains("`least L`"), "{m}");
}

/// Two points whose distances read `s`, which nothing holds, drawn far out.
const CARRIED: &str = "\
  o := point hint((0, 0))
  fix((0, 0)) o
  p := point hint((95, 30))
  q := point hint((-95, -30))
  o distance(s) p
  o distance(<= 20mm) p
  o distance(s + 1mm) q
  o distance(<= 21mm) q
  q distance(>= 4) p
  o distance(>= 5) p
  p distance(<= L) q";

/// **Numbers the rows leave free are held at their hints where the rows alone lead to no start**
/// (#904 A2): `s` is read by both distances and held by neither, so the points, drawn far out, carry
/// it from its hint of 10 mm to where the bounds on them break.  Held first, the rows bring the points
/// in, and `L` is lowered from there to the 4 mm the two may come within.
#[test]
fn a_number_carried_off_its_hint_is_held_and_l_lowered_from_there() {
    let (sk, _) = solved(&doc("param s: Length hint(10mm)", CARRIED));
    assert!((of(&sk, "L") - 4.0).abs() < 1e-6, "{}", of(&sk, "L"));
    assert!((5.0 - 1e-6..=20.0).contains(&of(&sk, "s")), "{}", of(&sk, "s"));
}

/// **A step meets a row whatever the size of what it states** (#904 A2): a chain of seventy links, one
/// in six of them 0.0125 mm long, in a drawing a metre across.  The sparse step, which squares its
/// rows, closes on those by a part at a time, and no step of the lowering was met.
#[test]
fn a_stated_hundredth_of_a_millimetre_stops_no_step() {
    let mut body = String::from("\
  o := point hint((0, 0))
  fix((0, 0)) o
  a := point hint((90, 40))
  o distance(100) a
  o distance(<= L, along: u) a
  o distance(>= 20, along: u) a
  far := point hint((1000, 0))
  o distance(1000) far
  o distance(0, along: v) far
");
    let mut last = String::from("a");
    for i in 0..70 {
        let long = if i % 6 == 3 { 0.0125 } else { 3.0 };
        body += &format!("  p{i} := point hint(({}, 40))\n  {last} distance({long}) p{i}\n  \
                          {last} distance({}, along: v) p{i}\n", 90 + 3 * i, 0.6 * long);
        last = format!("p{i}");
    }
    let (sk, _) = solved(&doc("", &body));
    assert!((of(&sk, "L") - 20.0).abs() < 1e-6, "{}", of(&sk, "L"));
}

/// `n` points drawn 400 mm out whose distances from one middle all read `s`, hinted 10 mm, and the
/// `least L` two of them come within, or where `all`, each two that follow.
fn a_ring_far_out(n: usize, all: bool) -> Sketch {
    let mut body = String::from("\
  o := point hint((0, 0))
  fix((0, 0)) o
");
    for i in 0..n {
        let turn = std::f64::consts::TAU * i as f64 / n as f64 + 0.3;
        body += &format!("  p{i} := point hint(({:.3}, {:.3}))\n  o distance(s + {:.2}mm) p{i}\n",
                         400.0 * turn.cos(), 400.0 * turn.sin(), 0.01 * i as f64);
    }
    body += "  l0 := line(o, p0)\n  length(<= 20mm) l0\n  p1 distance(>= 4) p0\n  \
             o distance(>= 5) p0\n";
    for i in 0..if all { n - 1 } else { 1 } {
        body += &format!("  p{i} distance(<= L) p{}\n", i + 1);
    }
    drawn(&doc("param s: Length hint(10mm)", &body)
        .replace("L: Length hint(30)", "L: Length hint(5)"))
}

/// **`L` is lowered over what its bounds depend on, however much stands beside it** (#1783): of
/// three hundred and twenty points only `s` and two say what `L` is, and it is lowered as it is
/// among forty, every other point brought to where its own row puts it.
#[test]
fn what_stands_on_the_part_is_not_read() {
    for n in [40, 320] {
        let mut sk = a_ring_far_out(n, false);
        let r = solve(&mut sk, SolveOpts::default());
        assert!(r.success, "{n}: {}", r.message);
        assert!((of(&sk, "L") - 4.0).abs() < 1e-6, "{n}: {}", of(&sk, "L"));
        for i in 0..n {
            let ((x, y), (a, b)) = (sk.point_xy(i + 1), sk.point_xy(0));
            let far = of(&sk, "s") + 0.01 * i as f64;
            assert!(((x - a).hypot(y - b) - far).abs() < 1e-6, "{n}: point {i}");
        }
    }
}

/// **A bound on what stands on the part is one `L` stops at** (#1783): `r` hangs from `q` and says
/// nothing of `L`, but may come no nearer `o` than 15, so `q` stops 5 from it and not at the 3 its
/// own bound allows.
#[test]
fn a_bound_on_what_stands_on_the_part_holds() {
    let body = "\
  o := point hint((0, 0))
  fix((0, 0)) o
  q := point hint((12, 1))
  o distance(<= L) q
  o distance(>= 3) q
  r := point hint((22, 1))
  q distance(10, along: u) r
  q distance(0, along: v) r
  o distance(>= 15) r";
    let (sk, _) = solved(&doc("", body));
    assert!((of(&sk, "L") - 5.0).abs() < 1e-6, "{}", of(&sk, "L"));
    // no nearer than 15 where no `q` puts it: every row is met, and the bound is what is said
    let mut sk = drawn(&doc("", &body.replace("(>= 3) q", "(>= 3) q\n  o distance(<= 4) q")));
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.status == gcs_core::solve::BOUND_BROKEN && r.max_residual < 1e-9, "{}", r.message);
    let d = diagnose(&mut sk, Default::default());
    assert!(d.conflicts.is_none() && d.bounds_violated.len() == 1);
    assert_eq!(sk.leasts[0].verdict, Verdict::Lost);
}

/// **A distance is read as no negative number, whatever its bound states** (#1783): `L` far above
/// what it bounds is lowered in growing steps, and one that takes it past nothing breaks the bound:
/// 12 mm was read as -12 there, under -8.5, and no least was found.
#[test]
fn a_slack_hint_is_not_lowered_past_nothing() {
    for hint in [13, 30, 300] {
        let text = doc("", "\
  o := point hint((0, 0))
  fix((0, 0)) o
  q := point hint((12, 1))
  o distance(<= L) q
  o distance(>= 3) q
  r := point hint((22, 1))
  q distance(10, along: u) r
  q distance(0, along: v) r").replace("L: Length hint(30)", &format!("L: Length hint({hint})"));
        let (sk, _) = solved(&text);
        assert!((of(&sk, "L") - 3.0).abs() < 1e-6, "{hint}: {}", of(&sk, "L"));
    }
}

/// **A drawing too wide to be tried again answers as before** (#904 A2, #1783, `DENSE_BACK`): where
/// `L` depends on every one of three hundred and twenty points, more unknowns than a step may read
/// densely, it ends where the first solve does, the bound broken and no least found.
#[test]
fn a_part_too_wide_is_not_held_at_its_hints() {
    let mut sk = a_ring_far_out(320, true);
    let r = solve(&mut sk, SolveOpts::default());
    assert!(!r.success);
    assert_eq!(r.status, gcs_core::solve::BOUND_BROKEN);
}
