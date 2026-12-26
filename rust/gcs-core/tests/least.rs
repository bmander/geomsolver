//! **The least of a number** (§9.13 [0.370], #74): `least L` is met where no freedom of the drawing
//! makes `L` smaller, near where it is drawn, and refused by name where there is no such place.

use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, Diagnosis};
use gcs_core::least::Verdict;
use gcs_core::model::Sketch;
use gcs_core::newton::Method;
use gcs_core::program;
use gcs_core::solve::{solve, Drag, SolveOpts, NOT_LEAST};

use crate::common::read;

/// `body` drawn on the front page, with `L` declared and its least stated.
fn doc(params: &str, body: &str) -> String {
    format!("unit mm\nuse std\nparam L: Length hint(30)\nleast L\n{params}\nin std.front {{\n{body}\n}}\n")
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
        c distance(0, along: up) o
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
    let (said, _) = refused(&doc("", "
        a := fix((0, 0)) point
        b := fix((30, 0)) point
        big := circle(center: a) hint(r: 8)
        small := circle(center: b) hint(r: 22)
        big tangent(external: true) small
        w := point hint((40, 12))
        w coincident small
        far := fix((31, 40)) point
        w distance(L) far"));
    assert_eq!(said, Verdict::Lost);
}
