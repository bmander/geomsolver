//! **Relations over a parameter** (#391 stage 4): a relation reading a declared parameter
//! (`param t: Angle over (a, b)`) holds for every value of it, and the drawing is followed along
//! it by continuation (`follow::follow`) from the interval's start, where it is drawn — one branch
//! carried, a singular instant reported where the march stops.  The gate: a four-bar's coupler
//! curve against its closed form, a slider-crank's slider against its own, a branch held through a
//! near-singular instant, and singular instants reported where the closed forms put them.

use gcs_core::follow::{follow, Kind};
use gcs_core::model::{EntKind, Sketch};

use crate::common::text::solved;

/// A four-bar: ground `a`–`d` of length `g`, crank `a`–`b` of `r` driven by `t`, coupler `b`–`c`
/// of `l`, rocker `c`–`d` of `k`; `m` the coupler's midpoint, `extra` more statements.
fn four_bar(g: f64, r: f64, l: f64, k: f64, over: &str, extra: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over {over}\nin std.front {{\n  a := point\n  \
        d := point\n  b := point hint(({r}, 0))\n  c := point hint(({g}, {k}))\n  m := point\n  \
        fix((0, 0)) a\n  fix(({g}, 0)) d\n  a distance({r}) b\n  b distance({l}) c\n  \
        c distance({k}) d\n  bc := line(b, c)\n  m midpoint bc\n  ground := line(a, d)\n  \
        crank := line(a, b)\n  ground angle(t) crank\n{extra}}}\n")
}

/// Where a point named `n` stands in `sk`.
fn at(sk: &Sketch, e: &gcs_core::program::Elaborated, n: &str) -> (f64, f64) {
    let p = e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`"));
    assert_eq!(p.kind, EntKind::Point);
    sk.point_xy(p.i())
}

/// The four-bar's rocker pin at crank angle `t` (degrees), on the branch where `c` stands to the
/// left of `b → d` (`side` 1) or to the right (`-1`): the two circles about `b` and `d` met.
pub(crate) fn closed_c(g: f64, r: f64, l: f64, k: f64, t: f64, side: f64) -> Option<(f64, f64)> {
    let (s, co) = t.to_radians().sin_cos();
    let b = (r * co, r * s);
    let (dx, dy) = (g - b.0, -b.1);
    let e = dx.hypot(dy);
    let along = (l * l - k * k + e * e) / (2.0 * e);
    let h2 = l * l - along * along;
    if h2 < 0.0 {
        return None;
    }
    let h = h2.sqrt() * side;
    let (ux, uy) = (dx / e, dy / e);
    Some((b.0 + along * ux - h * uy, b.1 + along * uy + h * ux))
}

#[test]
fn a_four_bars_coupler_curve_is_its_closed_form() {
    let (g, r, l, k) = (40.0, 10.0, 35.0, 25.0);
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let f = follow(&e.sketch, "t").expect("followed");
    assert!(f.singular.is_none(), "{:?}", f.singular);
    assert_eq!(f.reached(), 360.0);
    assert!(f.stations.len() > 100, "{}", f.stations.len());
    let mut sk = e.sketch.clone();
    let mut worst = 0.0f64;
    for s in &f.stations {
        sk.set_x(&s.x);
        let want = closed_c(g, r, l, k, s.at, 1.0).expect("a crank-rocker closes everywhere");
        let got = at(&sk, &e, "c");
        worst = worst.max((got.0 - want.0).hypot(got.1 - want.1));
        let (b, m) = (at(&sk, &e, "b"), at(&sk, &e, "m"));
        let mid = ((b.0 + want.0) / 2.0, (b.1 + want.1) / 2.0);
        worst = worst.max((m.0 - mid.0).hypot(m.1 - mid.1));
    }
    assert!(worst < 1e-8, "{worst}");
}

/// Every station of `src`'s march over `t` against the four-bar's closed form on `side`: the
/// largest distance of `c` from it, and the parameter the march reached.
fn worst_c(src: &str, (g, r, l, k): (f64, f64, f64, f64), side: f64) -> (f64, f64) {
    let e = solved(src);
    let f = follow(&e.sketch, "t").expect("followed");
    let mut sk = e.sketch.clone();
    let mut worst = 0.0f64;
    for s in &f.stations {
        sk.set_x(&s.x);
        let want = closed_c(g, r, l, k, s.at, side)
            .unwrap_or_else(|| panic!("the four-bar does not close at {}", s.at));
        let got = at(&sk, &e, "c");
        worst = worst.max((got.0 - want.0).hypot(got.1 - want.1));
    }
    (worst, f.reached())
}

#[test]
fn a_slider_cranks_slider_is_its_closed_form() {
    let (r, l) = (10.0, 30.0);
    let src = format!("unit mm\nuse std\nparam t: Angle over (-90deg, 270deg)\n\
        in std.front {{\n  a := point\n  e := point\n  b := point hint((0, -{r}))\n  \
        s := point hint(({l}, 0))\n  fix((0, 0)) a\n  fix((100, 0)) e\n  rail := line(a, e)\n  \
        a distance({r}) b\n  b distance({l}) s\n  s coincident rail\n  \
        rail angle(t) line(a, b)\n}}\n");
    let e = solved(&src);
    let f = follow(&e.sketch, "t").expect("followed");
    assert!(f.singular.is_none(), "{:?}", f.singular);
    let mut sk = e.sketch.clone();
    let mut worst = 0.0f64;
    for st in &f.stations {
        sk.set_x(&st.x);
        let (sn, cs) = st.at.to_radians().sin_cos();
        let want = r * cs + (l * l - r * r * sn * sn).sqrt();
        let got = at(&sk, &e, "s");
        worst = worst.max((got.0 - want).abs()).max(got.1.abs());
    }
    assert!(worst < 1e-8, "{worst}");
    // through both dead centres, where the slider stands still, the motion is regular
    assert_eq!(f.reached(), 270.0);
}

#[test]
fn a_branch_is_held_through_a_near_singular_instant() {
    // a Grashof four-bar a ten-thousandth of a millimetre from its change point: at `t = 180deg`
    // it is all but folded, its two assembly modes 0.05mm apart, and the march stays on its own
    let bar = (40.0, 10.0, 30.0, 20.0001);
    let (g, r, l, k) = bar;
    let (worst, reached) = worst_c(&four_bar(g, r, l, k, "(0deg, 360deg)", ""), bar, 1.0);
    assert_eq!(reached, 360.0);
    assert!(worst < 1e-6, "{worst}");
}

#[test]
fn a_singular_instant_is_reported_where_the_motion_turns_back() {
    // a non-Grashof four-bar whose crank cannot turn round: its limit is where the coupler and the
    // rocker stand in line, `|bd| = l + k`
    let (g, r, l, k): (f64, f64, f64, f64) = (40.0, 20.0, 25.0, 30.0);
    let limit = ((r * r + g * g - (l + k) * (l + k)) / (2.0 * r * g)).acos().to_degrees();
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let f = follow(&e.sketch, "t").expect("followed");
    let s = f.singular.expect("the crank stops");
    assert_eq!(s.kind, Kind::Limit);
    assert!((s.at - limit).abs() < 1e-3, "{} against {limit}", s.at);
    // said to the six figures a reading is
    let said = format!("singular at t = {limit:.3}deg: no drawing stands past it, the motion turns \
                        back");
    assert_eq!(s.text(&f.over, e.sketch.units), said);
    assert_eq!(gcs_core::report::parameter_text(&e.sketch, "t"),
               format!("t: followed from 0deg to {limit:.3}deg, {said}"));
    // the stations up to it are the branch it started on
    let (worst, _) = worst_c(&four_bar(g, r, l, k, "(0deg, 360deg)", ""), (g, r, l, k), 1.0);
    assert!(worst < 1e-6, "{worst}");
}

#[test]
fn a_singular_instant_is_reported_where_two_branches_cross() {
    // a four-bar at its change point, `r + g = l + k`: at `t = 180deg` it folds flat, and its two
    // assembly modes cross there
    let (g, r, l, k) = (40.0, 10.0, 30.0, 20.0);
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let f = follow(&e.sketch, "t").expect("followed");
    let s = f.singular.expect("the four-bar folds");
    assert!((s.at - 180.0).abs() < 1e-2, "{s:?}");
    assert_eq!(s.kind, Kind::Branch, "{s:?}");
}

/// `n` points that do not move, each where two distances from the ground's pivots put it: two
/// unknowns and two rows apiece, a block of their own in the drawing's block-triangular order.
fn standing_by(n: usize, g: f64) -> String {
    (0..n).map(|i| {
        let (x, y) = (i as f64 * 0.5, -60.0);
        let (da, dd) = (x.hypot(y), (x - g).hypot(y));
        format!("  q{i} := point hint(({x}, {y}))\n  q{i} distance({da}) a\n  \
                 q{i} distance({dd}) d\n")
    }).collect()
}

/// **A drawing of many unknowns is read a block at a time** (#398 L): the four-bars above, beside
/// three hundred points that do not move — more unknowns than one dense factorisation is asked
/// of — still followed to their singular instants, the fold a crossing and the limit a turn.
#[test]
fn a_large_drawings_singular_instants_are_read_by_its_blocks() {
    let (g, r, l, k) = (40.0, 10.0, 30.0, 20.0);
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)", &standing_by(300, g)));
    assert!(e.sketch.free_indices().len() > 600);
    let f = follow(&e.sketch, "t").expect("followed");
    let s = f.singular.expect("the four-bar folds");
    assert!((s.at - 180.0).abs() < 1e-2, "{s:?}");
    assert_eq!(s.kind, Kind::Branch, "{s:?}");

    let (g, r, l, k): (f64, f64, f64, f64) = (40.0, 20.0, 25.0, 30.0);
    let limit = ((r * r + g * g - (l + k) * (l + k)) / (2.0 * r * g)).acos().to_degrees();
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)", &standing_by(300, g)));
    let f = follow(&e.sketch, "t").expect("followed");
    let s = f.singular.expect("the crank stops");
    assert_eq!(s.kind, Kind::Limit);
    assert!((s.at - limit).abs() < 1e-3, "{} against {limit}", s.at);
}

/// Three points along a horizontal, each pair said to be horizontal: the third saying is what the
/// first two imply (a relation-only dependency), a row with no unknown of its own.
const IMPLIED: &str = "  p := point\n  fix((0, -80)) p\n  q := point hint((10, -80))\n  \
    r := point hint((20, -80))\n  p distance(10) q\n  q distance(10) r\n  \
    horizontal line(p, q)\n  horizontal line(q, r)\n  horizontal line(p, r)\n";

/// A four-bar beside `n` points that do not move, and `extra`.
fn four_bar_by(n: usize, extra: &str) -> String {
    let (g, r, l, k) = (40.0, 10.0, 35.0, 25.0);
    four_bar(g, r, l, k, "(0deg, 360deg)", &format!("{}{extra}", standing_by(n, g)))
}

/// **A statement the others imply is left out of the march** (#591): carried, it left the
/// drawing's order not square, so every station read the whole drawing's rank and set nothing
/// aside — a hundred times slower on a few hundred unknowns.  Left out and judged where each
/// station ends, the march is the one the drawing without it makes, station for station, and
/// what the crank does not reach stands where it stood at home to the bit (#498).
#[test]
fn a_statement_the_others_imply_is_left_out_of_the_march() {
    let without = solved(&four_bar_by(100, &IMPLIED.replace("  horizontal line(p, r)\n", "")));
    let e = solved(&four_bar_by(100, IMPLIED));
    let (was, f) = (follow(&without.sketch, "t").expect("followed"),
                    follow(&e.sketch, "t").expect("followed"));
    assert_eq!(f.singular, was.singular);
    assert_eq!(f.stations.iter().map(|s| s.at).collect::<Vec<_>>(),
               was.stations.iter().map(|s| s.at).collect::<Vec<_>>());
    let mut sk = e.sketch.clone();
    gcs_core::follow::stand(&mut sk, "t", 90.0).expect("stood");
    let still: Vec<usize> = (0..sk.params.len())
        .filter(|&i| ["p.", "q", "r."].iter().any(|n| sk.params[i].name.starts_with(n)))
        .collect();
    assert!(still.len() > 200, "{}", still.len());
    for i in still {
        let (was, now) = (e.sketch.params[i].value, sk.params[i].value);
        assert!(was.to_bits() == now.to_bits(), "`{}`: {was} != {now}", sk.params[i].name);
    }
    assert!(at(&sk, &e, "b").1 > 9.9, "the crank stands at 90deg");
}

/// A point held on two axes that meet at a held point, the axes held through it: four statements
/// of two rows over the point's three numbers and the axes' places, each needed and one row past
/// them (#850).
const TWICE: &str = "x0 := point\nfix((0, 0, 50)) x0\nax := axis hint(dir: (1, 0, 0))\n\
    ax parallel std.x\nx0 coincident ax\nay := axis hint(dir: (0, 1, 0))\nay parallel std.y\n\
    x0 coincident ay\no := point hint((1, 1, 50))\no coincident ax\no coincident ay\n";

/// **A row said twice across statements none of which can go is named, and left where it stands
/// by the march** (#850).  No statement of `TWICE` is implied whole, so none is left out (#591)
/// and the count, one equation past the structural rank, was all the report said; carried, the
/// order was not square, every station read the whole drawing's rank and set nothing aside, and
/// the march was four hundred times slower.  The four statements are named, with how many rows
/// they say twice, and the over part they make — which the crank does not reach — is set aside
/// as a still block is: the march is the drawing's without it, station for station, and the
/// point stands where it stood to the bit.
#[test]
fn a_row_said_twice_is_named_and_set_aside_by_the_march() {
    let without = solved(&four_bar_by(100, ""));
    let mut e = solved(&format!("{}{TWICE}", four_bar_by(100, "")));
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!((d.n_equations, d.structural_rank, d.n_params),
               (d.n_params + 1, d.n_params, d.n_params));
    assert!(d.over.is_empty() && d.implied.is_empty(), "{:?} {:?}", d.over, d.implied);
    let said: Vec<String> = d.said_twice.iter()
        .map(|&c| gcs_core::io::describe_with(e.sketch.constraint(c).unwrap(), e.map.word_of(c),
                                              &|r| e.map.name_of(r).cloned()))
        .collect();
    assert_eq!(d.n_said_twice, 1);
    for s in ["x0 coincident ax", "x0 coincident ay", "o coincident ax", "o coincident ay"] {
        assert!(said.iter().any(|t| t == s), "{s} in {said:?}");
    }
    assert!(gcs_core::diagnose::summary(&d).contains("1 equation(s) said twice across"),
            "{}", gcs_core::diagnose::summary(&d));
    let (was, f) = (follow(&without.sketch, "t").expect("followed"),
                    follow(&e.sketch, "t").expect("followed"));
    assert_eq!(f.singular, was.singular);
    assert_eq!(f.stations.iter().map(|s| s.at).collect::<Vec<_>>(),
               was.stations.iter().map(|s| s.at).collect::<Vec<_>>());
    let mut sk = e.sketch.clone();
    gcs_core::follow::stand(&mut sk, "t", 90.0).expect("stood");
    let o = e.map.ent_named("o").expect("o").i();
    for q in sk.point_all_params(o) {
        let (was, now) = (e.sketch.params[q as usize].value, sk.params[q as usize].value);
        assert!(was.to_bits() == now.to_bits(), "{was} != {now}");
    }
    assert!(at(&sk, &e, "b").1 > 9.9, "the crank stands at 90deg");
}

/// A statement implied where the drawing starts and nowhere else — the rocker's pin held as far
/// from the crank's pivot as it stands at home — is left out of each station's solve as well,
/// and a station where it does not hold does not stand: the march stops where it starts.
#[test]
fn a_statement_implied_only_where_the_drawing_starts_stops_the_march() {
    let (g, r, l, k) = (40.0, 10.0, 35.0, 25.0);
    let (x, y) = closed_c(g, r, l, k, 0.0, 1.0).expect("assembled");
    let e = solved(&four_bar(g, r, l, k, "(0deg, 360deg)",
                             &format!("  a distance({}) c\n", x.hypot(y))));
    let f = follow(&e.sketch, "t").expect("followed");
    let s = f.singular.expect("stopped");
    assert!(s.kind == Kind::Limit && s.at < 1e-3, "{s:?}");
}

#[test]
fn a_drawing_not_held_is_not_followed() {
    // no rocker: the coupler swings free at every instant, a free function of `t`
    let src = "unit mm\nuse std\nparam t: Angle over (0deg, 90deg)\nin std.front {\n  \
        a := point\n  d := point\n  b := point hint((10, 0))\n  c := point hint((40, 20))\n  \
        fix((0, 0)) a\n  fix((40, 0)) d\n  a distance(10) b\n  b distance(35) c\n  \
        line(a, d) angle(t) line(a, b)\n}\n";
    let e = solved(src);
    let why = follow(&e.sketch, "t").expect_err("not held");
    assert!(why.contains("not held at t = 0deg: 1 degree of freedom, and it is a free function \
                          of `t`"), "{why}");
    // a parameter nothing reads is not followed either
    let e = solved(&four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", "")
        .replace("ground angle(t) crank", "ground angle(30deg) crank"));
    assert!(follow(&e.sketch, "t").is_err_and(|w| w.contains("nothing the drawing states reads")));
}

/// **A double root is no freedom to the march** (#1723): a bar turned by `t` about the middle of
/// two bars laid straight.  The middle is rigid, blocked at second order, and the diagnosis counts
/// no freedom; the march cannot read past it either, and says that rather than a freedom.
#[test]
fn a_double_root_is_no_freedom_to_the_march() {
    let mut e = solved("unit mm\nuse std\nparam t: Angle over (0deg, 90deg)\nin std.front {\n  \
                        a := point\n  b := point hint((20, 0))\n  m := point hint((10, 0))\n  \
                        fix((0mm, 0mm)) a\n  fix((20mm, 0mm)) b\n  a distance(10mm) m\n  \
                        b distance(10mm) m\n  c := point hint((15, 0))\n  c distance(5mm) m\n  \
                        mc := line(m, c)\n  ab := line(a, b)\n  ab angle(t) mc\n}\n");
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!((d.dof, d.shaky), (0, 1), "{}", gcs_core::diagnose::summary(&d));
    let why = follow(&e.sketch, "t").unwrap_err();
    assert!(why.contains("stands at a double root at t = 0deg") && !why.contains("of freedom"), "{why}");
}

/// The curve named `n` in `e`.
fn curve(e: &gcs_core::program::Elaborated, n: &str) -> usize {
    let c = e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`"));
    assert_eq!(c.kind, EntKind::Curve);
    c.i()
}

/// **A curve is drawn on the chords another reading of the drawing traced at the same pose**
/// (#1761, a drag's worker), and on its own once it stands anywhere else.
#[test]
fn chords_traced_elsewhere_are_drawn_where_they_were_traced_and_nowhere_else() {
    let src = format!("{}coupler := trace(m over t)\n",
                      four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", ""));
    let (theirs, ours) = (solved(&src), solved(&src));
    let i = curve(&theirs, "coupler");
    let poly = theirs.sketch.curve_polyline(i);
    // told apart from this drawing's own by a place no trace puts them
    let marked: Vec<_> = poly.iter().map(|p| (p.0, p.1 + 1.0)).collect();
    ours.sketch.take_curve_polyline(i, marked.clone());
    assert_eq!(ours.sketch.curve_polyline(i), marked);
    let mut moved = ours.sketch.clone();
    moved.take_curve_polyline(i, marked.clone());
    let mut x = moved.get_x();
    let p = moved.points[0].x as usize;
    x[p] += 1e-9;
    moved.set_x(&x);
    assert_ne!(moved.curve_polyline(i), marked, "another pose is traced again");
}

#[test]
fn a_point_traced_over_a_parameter_is_the_curve_it_runs_on() {
    // the epic's four-bar: `trace(m over t)`, the coupler's midpoint as the crank turns round
    let (g, r, l, k) = (40.0, 10.0, 35.0, 25.0);
    let src = format!("{}coupler := trace(m over t)\n", four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let e = solved(&src);
    let i = curve(&e, "coupler");
    let sk = &e.sketch;
    assert_eq!(sk.curve_domain(i), (0.0, 360.0));
    // every sample where the closed form puts the midpoint, and the curve closes on itself
    let poly = sk.curve_polyline(i);
    assert!(poly.len() > 100, "{}", poly.len());
    let n = poly.len() - 1;
    let worst = poly.iter().enumerate().map(|(j, p)| {
        let t = 360.0 * j as f64 / n as f64;
        let c = closed_c(g, r, l, k, t, 1.0).expect("closes");
        let (s, co) = t.to_radians().sin_cos();
        let mid = ((r * co + c.0) / 2.0, (r * s + c.1) / 2.0);
        (p.0 - mid.0).hypot(p.1 - mid.1)
    }).fold(0.0, f64::max);
    assert!(worst < 1e-8, "{worst}");
    assert!(sk.curve_closed(i));
    let at = sk.curve_point(i, 90.0);
    let c = closed_c(g, r, l, k, 90.0, 1.0).expect("closes");
    assert!((at.0 - c.0 / 2.0).hypot(at.1 - (r + c.1) / 2.0) < 1e-8, "{at:?}");

    // a stretch of the interval, written in place
    let src = format!("{}coupler := trace(m over t in (30deg, 90deg))\n",
                      four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let e = solved(&src);
    let i = curve(&e, "coupler");
    assert_eq!(e.sketch.curve_domain(i), (30.0, 90.0));
    assert!(!e.sketch.curve_closed(i));
}

#[test]
fn a_trace_stops_where_its_drawing_does() {
    // the crank that cannot turn round: its coupler's curve ends at the limit
    let (g, r, l, k): (f64, f64, f64, f64) = (40.0, 20.0, 25.0, 30.0);
    let limit = ((r * r + g * g - (l + k) * (l + k)) / (2.0 * r * g)).acos().to_degrees();
    let src = format!("{}path := trace(c over t)\n", four_bar(g, r, l, k, "(0deg, 360deg)", ""));
    let e = solved(&src);
    let i = curve(&e, "path");
    let end = *e.sketch.curve_polyline(i).last().expect("drawn");
    let want = closed_c(g, r, l, k, limit, 1.0).expect("closes at its limit");
    assert!((end.0 - want.0).hypot(end.1 - want.1) < 1e-2, "{end:?} against {want:?}");
    assert!(!e.sketch.curve_closed(i));
}

#[test]
fn a_trace_over_a_parameter_prints_back_and_refuses_what_it_cannot_mean() {
    use crate::common::lenient::read;
    let bar = four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", "");
    let src = format!("{bar}coupler := trace(m over t)\n");
    let (mut prog, errs) = crate::common::parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    assert!(printed.contains("coupler := trace(m over t)"), "{printed}");
    let back = solved(&printed);
    let i = curve(&back, "coupler");
    assert_eq!(back.sketch.curve_polyline(i), solved(&src).sketch.curve_polyline(i));

    let refused = |text: &str, want: &str| {
        let (_, said) = read(text);
        assert!(said.iter().any(|m| m.contains(want)), "{text}\n{said:?}");
    };
    // held to, where what moves with `t` leaves a number free: the ground's far end, no longer
    // fixed, but only at its distance (#398 A)
    let loose = bar.replace("fix((40, 0)) d", "a distance(40) d");
    refused(&format!("{loose}coupler := trace(m over t)\nin std.front {{\n  q := point\n  \
        q coincident coupler\n}}\n"),
        "is traced as `t` runs, and the solve cannot hold to it: the rows that move with `t` \
         leave 1 of the numbers they place free");
    // a name no parameter, with no interval of its own
    refused(&format!("{bar}coupler := trace(m over u)\n"), "E103: `u` is no parameter declared \
        here");
    // a stretch outside the parameter's interval
    refused(&format!("{bar}coupler := trace(m over t in (-10deg, 90deg))\n"),
            "runs over an increasing stretch of its interval, `(0, 360)`");
    // held to, a point in space that is only at its distance from what moves: traced in space, a
    // curve only where what moves places it (#398 F)
    refused(&format!("{bar}s := point hint((1, 2, 3))\ns distance(3) m\nk := trace(s over t)\n\
        q := point hint((1, 2, 3))\nq coincident k\n"),
            "is traced as `t` runs, and the solve cannot hold to it: the rows that move with `t` \
             leave 2 of the numbers they place free");
}

/// The diagnosis of `src`, read and solved.
fn diagnosis(src: &str) -> (gcs_core::program::Elaborated, gcs_core::diagnose::Diagnosis) {
    let mut e = solved(src);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    (e, d)
}

#[test]
fn the_ledger_counts_the_freedom_each_parameter_drives() {
    // a four-bar: one freedom, its crank's, driven by `t` — and nothing left free
    let (e, d) = diagnosis(&four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", ""));
    assert_eq!(d.dof, 0);
    let [p] = d.parameters.as_slice() else { panic!("{:?}", d.parameters) };
    assert_eq!((p.name.as_str(), p.dof), ("t", Some(1)));
    let driver = e.sketch.constraints.iter().find(|c| c.kind == gcs_core::constraints::CKind::Angle)
        .expect("the driver").id;
    assert_eq!(p.readers, vec![driver]);
    let said = gcs_core::diagnose::summary(&d);
    assert!(said.contains("DOF 0; 1 DOF over t;"), "{said}");
    assert!(!said.contains("free function"), "{said}");

    // a five-bar, both cranks driven by the one parameter: two freedoms over it, beside a
    // triangle that reads none
    let five = "unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 90deg)\nin std.front {\n  \
        a := point\n  e := point\n  b := point hint((10, 0))\n  d := point hint((50, 10))\n  \
        c := point hint((25, 30))\n  fix((0, 0)) a\n  fix((40, 0)) e\n  ground := line(a, e)\n  \
        a distance(10) b\n  e distance(10) d\n  b distance(30) c\n  c distance(30) d\n  \
        ground angle(t) line(a, b)\n  ground angle(90deg + 2 * t) line(e, d)\n  \
        p := point\n  q := point hint((5, -20))\n  fix((0, -20)) p\n  p distance(5) q\n  \
        horizontal line(p, q)\n}\n";
    let (_, d) = diagnosis(five);
    assert_eq!(d.dof, 0);
    assert_eq!((d.parameters[0].readers.len(), d.parameters[0].dof), (2, Some(2)));
    assert!(gcs_core::diagnose::summary(&d).contains("2 DOF over t"));

    // the freedom left beside a parameter is a free function of it
    let (_, d) = diagnosis(&four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", "")
        .replace("  c distance(25) d\n", ""));
    assert_eq!((d.dof, d.parameters[0].dof), (1, Some(1)));
    let said = gcs_core::diagnose::summary(&d);
    assert!(said.contains("DOF 1; 1 DOF over t; each DOF left a free function of t"), "{said}");

    // a parameter nothing reads drives nothing, and the summary says nothing of it
    let (_, d) = diagnosis(&four_bar(40.0, 10.0, 35.0, 25.0, "(0deg, 360deg)", "")
        .replace("ground angle(t) crank", "ground angle(30deg) crank"));
    assert_eq!(d.parameters[0].readers, Vec::<u32>::new());
    assert!(!gcs_core::diagnose::summary(&d).contains(" over t"));
}

/// **A parameter passed down through parts** (the engine's cams, `engine/head.sv`): a part's
/// formal bound to `t`, a value of the part over it that is not affine in it (a cam's reach,
/// `max(…)` of a cosine), and that value given on to another part whose hint and whose relation
/// word (`std.place.offset`) read it.  The hint is a seed, read where the drawing stands (the
/// interval's start), and the word's body reads `t` as the use's statement would: so the drawing
/// is driven by `t`, followed over the whole of it, and the follower stands at the reach's closed
/// form at every instant.
#[test]
fn a_parameter_passed_down_through_parts_drives_what_they_draw() {
    let src = "unit mm\nuse std\nuse std.place (offset)\n\
        component Follower(o: point, lift: Length) {\n  f := point hint((o.x + 5mm, o.y + lift))\n  \
        f offset(dx: 5mm, dy: lift) o\n}\n\
        component Cam(o: point, phase: Angle) {\n  reach := max(17mm, 20mm * cos(phase / 2) + 7mm)\n  \
        follower := Follower(o, lift: reach)\n}\n\
        param t: Angle over (0deg, 720deg)\n\
        in std.front {\n  o := point\n  fix((0, 0)) o\n  cam := Cam(o, phase: t)\n}\n";
    let e = solved(src);
    let f = follow(&e.sketch, "t").expect("followed");
    assert_eq!((f.reached(), f.singular.is_none()), (720.0, true));
    let mut sk = e.sketch.clone();
    for step in 0..=16 {
        let t = step as f64 * 45.0;
        gcs_core::follow::stand(&mut sk, "t", t).expect("reached");
        let reach = (20.0 * (t / 2.0).to_radians().cos() + 7.0).max(17.0);
        let (x, y) = at(&sk, &e, "cam.follower.f");
        assert!((x - 5.0).abs() < 1e-9 && (y - reach).abs() < 1e-9, "at {t}: ({x}, {y}) against {reach}");
    }
}

/// Two cranks of 30, 60 apart, their pins joined by two rods of 45 at `c`: a five-bar whose first
/// crank `t` turns, its second at `turned` — with what is claimed, limited and checked over `t`.
fn five_bar(declared: &str, turned: &str) -> String {
    format!("unit mm
use std
use std.place (horizontal)
use std.solids
param t: Angle over (90deg, 150deg)
{declared}
in std.top {{
  a := fix((0, 0)) point
  e := fix((60, 0)) point
  b := point hint((0, 30))
  d := point hint((60, 30))
  c := point hint((30, 65))
  base := line(a, e)
  l1 := line(a, b)
  l2 := line(b, c)
  l3 := line(d, c)
  l4 := line(e, d)
  length(30mm) l1
  length(45mm) l2
  length(45mm) l3
  length(30mm) l4
  base angle(t) l1
  base angle({turned}) l4
  k1 := circle(center: b)
  radius(4mm) k1
  k2 := circle(center: d)
  radius(4mm) k2
}}
p1 := solid(std.solids.Prism(face(k1), from: 0mm, to: 5mm))
p2 := solid(std.solids.Prism(face(k2), from: 0mm, to: 5mm))
claim over t {{ p1 clear(1mm) p2 }}
claim over t {{ distance(b, d) >= 20mm }}
over t {{ b distance(>= 10mm) d }}
")
}

/// Everything a report says of the drawing over `t`: each line, and each record.
fn said_over_t(e: &mut gcs_core::program::Elaborated)
    -> (Vec<String>, Vec<gcs_core::json::Json>) {
    use gcs_core::report;
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    let sk = &e.sketch;
    let solid = gcs_core::diagnose::judge_solids(sk).swap_remove(0);
    let measured = [gcs_core::program::judge_measured(sk, &e.map, &e.measured_claims[0])];
    let shown: Vec<usize> = (0..sk.solids.len()).collect();
    let found = gcs_core::clear::interference_over(sk, &sk.parameters["t"], &shown, &mut |_| ())
        .expect("checked");
    let mut lines = vec![
        report::parameter_text(sk, "t"),
        report::solid_claim_text(&solid),
        report::measured_claim_text(sk.units, &measured[0]),
        report::interference_over_text(sk, &found, &|_| None).swap_remove(0),
    ];
    let limits = report::limits_text(sk, &d, &|_| "the pins".into());
    assert_eq!(limits.len(), 1, "{limits:?}");
    lines.extend(limits);
    let diagnosed = report::diagnosis_json(sk, &d);
    let first = |key: &str| diagnosed.get(key).expect("a list").arr()[0].clone();
    let records = vec![
        report::parameter_json(sk, "t"),
        report::solid_claim_json(&solid),
        report::measured_claims_json(sk.units, &measured).arr()[0].clone(),
        report::interference_over_json(sk, &found),
        first("limits"),
        first("parameters"),
    ];
    (lines, records)
}

/// **What is said over one parameter says where the others were held** (#1548).  The five-bar is
/// followed to the end of `t` and to the end of `w`, each with the other at its start, and stands
/// at neither's end together: the pins are 112 mm apart there and the rods reach 90.  Each line is
/// true alone, so each names the other and where it stood, in words and as `held`.  A drawing of
/// one parameter has nothing beside it, and nothing more is said of it.
#[test]
fn what_is_said_over_one_parameter_says_where_the_others_were_held() {
    let pin = |x: f64, t: f64| (x + 30.0 * t.to_radians().cos(), 30.0 * t.to_radians().sin());
    let (b, d) = (pin(0.0, 150.0), pin(60.0, 30.0));
    assert!((b.0 - d.0).hypot(b.1 - d.1) > 110.0, "no two rods of 45 span it");

    let mut both = solved(&five_bar("param w: Angle over (-90deg, -30deg)", "-w"));
    let text = |n| gcs_core::report::parameter_text(&both.sketch, n);
    assert_eq!(text("t"), "t: followed from 90deg to 150deg with w held at -90deg");
    assert_eq!(text("w"), "w: followed from -90deg to -30deg with t held at 90deg");
    let (lines, records) = said_over_t(&mut both);
    for l in &lines {
        assert_eq!(l.matches(" with w held at -90deg").count(), 1, "{l}");
    }
    for r in &records {
        let held = r.get("held").unwrap_or_else(|| panic!("nothing held in {r:?}")).arr();
        assert_eq!(held.len(), 1);
        assert_eq!(held[0].get("name").unwrap().as_str(), "w");
        assert_eq!(held[0].get("at").unwrap().as_f64(), -90.0);
        assert_eq!(held[0].get("text").unwrap().as_str(), "-90deg");
    }
    // stood at an instant of the other, the drawing is still sent home from it to be followed
    gcs_core::follow::stand(&mut both.sketch, "w", -60.0).expect("reached");
    assert_eq!(gcs_core::report::parameter_text(&both.sketch, "t"), lines[0]);

    let (lines, records) = said_over_t(&mut solved(&five_bar("", "90deg")));
    assert_eq!(lines[0], "t: followed from 90deg to 150deg");
    assert!(lines.iter().all(|l| !l.contains("held at")), "{lines:?}");
    assert!(records.iter().all(|r| r.get("held").is_none()), "{records:?}");
}

/// **A parameter a body runs over is said to be** (#1548): the threads take the whole of `s`, so a
/// claim over `t` does not say `s` was held without that they are the exception.
#[test]
fn a_parameter_a_body_runs_over_is_not_said_to_be_held_for_it() {
    let thread = include_str!("../../examples/lofts/thread.sv");
    let e = solved(&format!("{thread}
param t: Angle over (0deg, 90deg)
in std.front {{
  a := fix((0, 0)) point
  q := fix((50, 0)) point
  b := point hint((30, 0))
  length(30mm) (crank := line(a, b))
  line(a, q) angle(t) crank
}}
"));
    assert_eq!(gcs_core::report::parameter_text(&e.sketch, "t"),
               "t: followed from 0deg to 90deg with s held at 0 except in a body run over it");
}
