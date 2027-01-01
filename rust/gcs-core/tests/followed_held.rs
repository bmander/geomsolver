//! **Relations held to a followed trace** (#398 A): `trace(m over t)`, a point of the drawing
//! followed along a declared parameter, is a curve the solve works through — a point held on it
//! at an instant, a line tangent to it, a circle osculating it — and a number of the drawing that
//! does not run with `t` solves through it (`followed::lower`).  The gate beside this file is the
//! corpus rewritten onto `param t`: `jansen.rs`, `generation_examples.rs` and `examples_sv.rs`
//! hold `stride.sv`, `osculating_stride.sv`, `dwell.sv`, `peaucellier.sv` and `jansen.sv` to the
//! numbers their traced components gave.  Here: a rod solved so the coupler curve passes a stated
//! point, against the closed form; the contacts' Jacobians against differences of their residuals;
//! the march holding the relation at every station; printing; and the refusals.

use gcs_core::follow::followed;
use gcs_core::program::Elaborated;

use crate::common::text::solved;
use crate::continuation::closed_c;

/// A four-bar whose rocker's length is a number the document declares unknown, `k`: ground `a`–`d`
/// of 40, crank `a`–`b` of 10 driven by `t`, coupler `b`–`c` of 35, `m` the coupler's midpoint
/// traced as `coupler`; `extra` more statements.
fn four_bar(extra: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 360deg)\nparam k: Length hint(24)\n\
        in std.front {{\n  a := point\n  d := point\n  b := point hint((10, 0))\n  \
        c := point hint((40, 25))\n  m := point\n  fix((0, 0)) a\n  fix((40, 0)) d\n  \
        a distance(10) b\n  b distance(35) c\n  c distance(k) d\n  bc := line(b, c)\n  \
        m midpoint bc\n  ground := line(a, d)\n  crank := line(a, b)\n  ground angle(t) crank\n}}\n\
        coupler := trace(m over t)\n{extra}")
}

/// The coupler's midpoint of the closed form at crank angle `t`, the rocker `k` long.
fn midpoint(k: f64, t: f64) -> (f64, f64) {
    let c = closed_c(40.0, 10.0, 35.0, k, t, 1.0).expect("the four-bar closes");
    let (s, co) = t.to_radians().sin_cos();
    ((10.0 * co + c.0) / 2.0, (10.0 * s + c.1) / 2.0)
}

fn unknown(e: &Elaborated, name: &str) -> f64 {
    e.sketch.params[e.sketch.free_vars[name] as usize].value
}

/// Where the coupler's midpoint stands at 90° when the rocker is 25, as a statement: a point
/// fixed there and held on the trace at that instant.
fn passing() -> String {
    let (x, y) = midpoint(25.0, 90.0);
    four_bar(&format!("in std.front {{\n  q := point\n  fix(({x}, {y})) q\n  \
        q coincident(t == 90) coupler\n}}\n"))
}

/// **A rod solves so the coupler curve passes a stated point.**  The rocker's length is no number
/// the march moves, so it is a column of the trace, and the point held on the curve at 90° fixes
/// it: to the length the closed form passes there.  The drawing is DOF 0, its one freedom the
/// crank `t` drives.
#[test]
fn a_rod_solves_so_the_coupler_curve_passes_a_point() {
    let mut e = solved(&passing());
    assert!((unknown(&e, "k") - 25.0).abs() < 1e-8, "the rocker solved to {}", unknown(&e, "k"));
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.dof, 0);
    assert_eq!(d.parameters.iter().map(|p| p.dof).collect::<Vec<_>>(), vec![Some(1)]);
    // the drawing stands at the start, the rocker's pin where the closed form puts it
    let c = e.sketch.point_xy(e.map.ent_named("c").unwrap().i());
    let want = closed_c(40.0, 10.0, 35.0, 25.0, 0.0, 1.0).unwrap();
    assert!((c.0 - want.0).hypot(c.1 - want.1) < 1e-8, "{c:?} against {want:?}");
}

/// **The march holds it at every station.**  Followed round the turn, the point stays on the
/// curve's instant and the rod where it was solved; the midpoint is the closed form's.
#[test]
fn the_march_holds_the_relation_at_every_station() {
    let e = solved(&passing());
    let k = unknown(&e, "k");
    let f = followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
    let m = e.map.ent_named("m").unwrap().i();
    let mut sk = e.sketch.clone();
    for s in f.stations.iter().step_by(7) {
        sk.set_x(&s.x);
        assert!((sk.params[sk.free_vars["k"] as usize].value - k).abs() < 1e-8, "at {}", s.at);
        let (got, want) = (sk.point_xy(m), midpoint(25.0, s.at));
        assert!((got.0 - want.0).hypot(got.1 - want.1) < 1e-8, "at {}: {got:?} against {want:?}",
                s.at);
    }
}

/// The four-bar with its rocker `rock` long and its ground `g` unknown, solved so the rocker stands
/// at 100° from the ground when the crank is at 90°: a point `y` on the rocker pin's trace there,
/// and the line to it from the rocker's fixed pin.
fn swung(extra: &str) -> String {
    format!("unit mm\nuse std\nparam t: Angle over (0deg, 360deg)\nparam g: Length hint(38)\n\
        in std.front {{\n  a := point\n  d := point hint((38, 0))\n  b := point hint((10, 0))\n  \
        c := point hint((40, 25))\n  fix((0, 0)) a\n  a level(v) d\n  a distance(g) d\n  \
        a distance(10) b\n  b distance(35) c\n  c distance(25) d\n  ground := line(a, d)\n  \
        crank := line(a, b)\n  ground angle(t) crank\n}}\npath := trace(c over t)\n\
        in std.front {{\n  y := point hint((35, 24))\n  y coincident(t == 90deg) path\n  \
        s := line(d, y)\n  ground angle(100deg) s\n{extra}}}\n")
}

/// **A relation at an instant is stated of a point on the trace there.**  The point is tied to the
/// mechanism through the rocker's fixed pin, which joins its rows to the ones that move, and they
/// leave it free: only the trace places it.  The ground solves to the closed form's length, at
/// home and at every station of the march, and each column agrees with a difference.
#[test]
fn a_ground_solves_so_the_rocker_stands_at_an_angle_at_an_instant() {
    // the rocker's pin at (g + 25 cos 100°, 25 sin 100°), 35 from the crank's at (0, 10)
    let (sin, cos) = 100f64.to_radians().sin_cos();
    let want = (35f64.powi(2) - (25.0 * sin - 10.0).powi(2)).sqrt() - 25.0 * cos;
    let mut e = solved(&swung(""));
    assert!((unknown(&e, "g") - want).abs() < 1e-8, "{} against {want}", unknown(&e, "g"));
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.dof, 0);
    let f = followed(&e.sketch, "t");
    let f = f.as_ref().as_ref().expect("followed");
    assert!(f.singular.is_none() && f.reached() == 360.0);
    let c = e.map.ent_named("c").unwrap().i();
    let mut sk = e.sketch.clone();
    for s in f.stations.iter().step_by(7) {
        sk.set_x(&s.x);
        let (got, want_c) = (sk.point_xy(c), closed_c(want, 10.0, 35.0, 25.0, s.at, 1.0).unwrap());
        assert!((got.0 - want_c.0).hypot(got.1 - want_c.1) < 1e-7, "at {}: {got:?}", s.at);
    }
}

/// A chain hung off the mechanism is set aside whole, and what it ties to is still the trace's:
/// a second point, square to the first line at the trace's point, changes nothing.
#[test]
fn a_chain_tied_to_the_trace_is_no_part_of_the_motion() {
    let e = solved(&swung(""));
    let more = solved(&swung("  z := point hint((30, 34))\n  w := line(y, z)\n  w perpendicular s\n  \
        length(8) w\n"));
    assert!((unknown(&e, "g") - unknown(&more, "g")).abs() < 1e-8);
}

/// **The contacts' Jacobians are their derivatives**: a point held on the curve, a line tangent to
/// it and a circle osculating it, each column against a central difference of the residuals —
/// the place, the rod, and what the contact holds.
#[test]
fn a_followed_contacts_jacobian_is_its_derivative() {
    let e = solved(&passing());
    crate::common::fd_jacobian(&e.sketch, 1e-5);
    let src = four_bar("in std.front {\n  g0 := point hint((0, 30))\n  \
        g1 := point hint((10, 30))\n  \
        top := horizontal line(g0, g1)\n  fix(x == 0) g0\n  g0 distance(10, along: u) g1\n  \
        coupler tangent top hint(t: 100)\n  o := point hint((20, 0))\n  \
        osc := circle(center: o) hint(r: 20)\n  coupler curvature(t == 200) osc\n}\n");
    let src = src.replace("param k: Length hint(24)\n", "k := 25\n");
    let e = solved(&src);
    crate::common::fd_jacobian(&e.sketch, 1e-4);
    // the circle's centre is the curve's centre of curvature at 200°
    let (o, r) = (e.map.ent_named("o").unwrap().i(), e.map.ent_named("osc").unwrap());
    let o = e.sketch.point_xy(o);
    let p = midpoint(25.0, 200.0);
    let rr = crate::common::radius_by_differences(|t| midpoint(25.0, t), 200.0, 1e-2);
    assert!(((o.0 - p.0).hypot(o.1 - p.1) - rr).abs() < 1e-5, "the centre is off the curve's");
    assert!((e.sketch.radius_value(r).abs() - rr).abs() < 1e-5);
}

/// A relation held to a followed trace prints back as written and solves to the same numbers.
#[test]
fn a_relation_held_to_a_followed_trace_prints_back() {
    let src = passing();
    let (mut prog, errs) = crate::common::parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    assert!(printed.contains("coincident(t == 90) coupler"), "{printed}");
    assert_eq!(unknown(&solved(&printed), "k"), unknown(&solved(&src), "k"));
}

/// **What cannot be lowered is refused, naming why** (E061): what moves with `t` must place every
/// number it moves — a coordinate it leaves free is no number solved through the trace, which is
/// a free value — and something must read the parameter for the drawing to move at all.
#[test]
fn a_trace_that_cannot_be_lowered_is_refused_naming_why() {
    use crate::common::lenient::read;
    let refused = |text: &str, want: &str| {
        let (_, said) = read(text);
        assert!(said.iter().any(|m| m.starts_with("E061") && m.contains(want)), "{text}\n{said:?}");
    };
    // the ground's far end free along a circle: one number the rows leave free
    refused(&passing().replace("fix((40, 0)) d", "a distance(40) d"),
            "leave 1 of the numbers they place free: a number solved through the trace is a free \
             value");
    // nothing reads `t`: the drawing does not move with it
    refused(&passing().replace("ground angle(t) crank", "ground angle(30deg) crank"),
            "nothing the drawing states reads `t`");
}

/// **A round no plane holds is refused and stops nothing**: `peaucellier.sv` with its `use std`
/// deleted stands in no plane, its orbit E060, and the row putting the crank pin on that orbit is
/// read for no numbers — the document's faults are listed, where the march once panicked on it.
#[test]
fn a_circle_no_plane_holds_is_read_by_no_march() {
    let src = include_str!("../../examples/peaucellier.sv");
    let without = src.replacen("use std\n", "", 1);
    assert_ne!(src, without);
    let e = gcs_core::program::elaborate(&crate::common::parsed::prog_of(&without));
    let codes: Vec<&str> = e.errors().map(|d| d.code.as_str()).collect();
    assert!(codes.contains(&"E101") && codes.contains(&"E060"), "{:?}", e.diags);
}

/// **A place on a spline runs past the span it starts on** (#1576): the contact is read over every
/// control point as `t` runs, not over the four of the span the drawing stands on.
#[test]
fn a_trace_runs_past_the_span_it_starts_on() {
    let e = solved("unit mm\nuse std\nparam t: Scalar over (0, 3)\nin std.front {\n  \
        p0 := fix((0mm, 0mm)) point\n  p1 := fix((10mm, 15mm)) point\n  \
        p2 := fix((20mm, -5mm)) point\n  p3 := fix((30mm, 10mm)) point\n  \
        p4 := fix((40mm, 0mm)) point\n  p5 := fix((50mm, 20mm)) point\n  \
        g := spline(p0, p1, p2, p3, p4, p5)\n  m := point\n  c := point hint((0mm, 5mm))\n  \
        y := point hint((40mm, 11mm))\n}\nm coincident(t == t) g\n\
        m distance(5mm, along: v) c\nm distance(0mm, along: u) c\nk := trace(c over t)\n\
        y coincident(t == 2.6) k\n");
    let y = e.sketch.point_xy(e.map.ent_named("y").expect("drawn").i());
    let g = e.map.ent_named("g").expect("drawn").i();
    let p = gcs_core::curve::point_at(&e.sketch, g, 2.6);
    assert!((y.0 - p.0).abs() < 1e-9 && (y.1 - p.1 - 5.0).abs() < 1e-9, "{y:?} above {p:?}");
}

/// **A contact pinned at the parameter moves with it** (`m coincident(t == t) g`), though no
/// number's text reads it: the point `c` hung on `m` is traced from the ledge and not from where
/// `m` stood at the start, with another number of `t` beside the pin and with the pin alone.
#[test]
fn a_place_pinned_at_the_parameter_runs_with_it() {
    for (rise, at) in [("5mm + 10mm * t", [30.0, 10.0]), ("5mm", [30.0, 5.0])] {
        let e = solved(&format!("unit mm\nuse std\nparam t: Scalar over (0, 1)\nin std.front {{\n  \
            a := fix((0mm, 0mm)) point\n  b := fix((40mm, 0mm)) point\n  g := line(a, b)\n  \
            m := point\n  c := point hint((10mm, 5mm))\n  y := point hint((25mm, 5mm))\n}}\n\
            m coincident(t == t) g\nm distance({rise}, along: v) c\n\
            m distance(10mm, along: u) c\nk := trace(c over t)\ny coincident(t == 0.5) k\n"));
        let y = e.sketch.point_xy(e.map.ent_named("y").expect("drawn").i());
        assert!((y.0 - at[0]).abs() < 1e-9 && (y.1 - at[1]).abs() < 1e-9, "{rise}: {y:?}");
        let march = followed(&e.sketch, "t");
        let f = march.as_ref().as_ref().expect("followed");
        assert!(f.singular.is_none() && f.over.to == 1.0);
    }
}

/// **A relation held to a trace holds on the assembly drawn** (#1636).  Peaucellier's cell with its
/// kite's side named by an orientation, which with 90 mm arms names the *folded* cell at 60°: the
/// pin is past the kite's flat place already.  The pen is then drawn on the crank pin and traces the
/// pin's circle, so that is where the two points held on the trace come to, and the straight line
/// is refuted.  They came to the open cell's line, which the hints lead to and nothing drawn traces;
/// and with the trace read from the drawing alone, to a line the solve called *solved* and the
/// diagnosis did not, the drawing having folded after the trace was read.
#[test]
fn a_trace_is_held_to_on_the_assembly_drawn() {
    let src = include_str!("../../examples/peaucellier.sv");
    let open = "  across := line(c, d)               // and pen where it is a rhombus\n  \
                spine := line(b, pen)\n  mid midpoint across\n  mid midpoint spine\n";
    assert!(src.contains(open));
    let src = src.replace(open, "  pen distance(side) c\n  pen distance(side) d\n  ccw(c, d, pen)\n")
        .replace("  mid := point hint((65.2, 50.0))\n", "")
        .replace("arm := 100", "arm := 90");
    // folded, the crank stops where the kite is flat, at 66.03°, and the open cell's branch crosses
    let far = unreached(&src);
    assert!(far[0].contains("at t = 110deg") && far[0].contains("two of its branches cross there"),
            "{far:?}");
    let src = src.replace("t == 110", "t == 62");
    let mut e = solved(&src);
    let at = |e: &Elaborated, n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i());
    let (b, pen) = (at(&e, "cell.b"), at(&e, "cell.pen"));
    assert!((pen.0 - b.0).hypot(pen.1 - b.1) < 1e-6, "folded: {pen:?} on {b:?}");
    for (g, t) in [("g1", 65f64), ("g2", 62.0)] {
        let (s, c) = t.to_radians().sin_cos();
        let (x, y) = at(&e, g);
        assert!((x - 40.0 * (1.0 + c)).hypot(y - 40.0 * s) < 1e-6, "{g} at ({x}, {y})");
    }
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert!(d.violated.is_empty(), "solved, and every row holds: {:?}", d.violated);
    assert_eq!((d.claims_violated.len(), d.claims_theorem.len()), (1, 0), "the rail leans");
}

/// **What is held to a trace stands still while its parameter runs** (#1636): the trace is one curve
/// from whichever instant it is read, so the point held on it and the rod that solves through it are
/// set aside at every station of the march, to the bit, and the linkage is not marched anew for them.
#[test]
fn what_a_trace_holds_is_set_aside_as_its_parameter_runs() {
    let e = solved(&passing());
    let sk = &e.sketch;
    let f = followed(sk, "t");
    let f = f.as_ref().as_ref().unwrap_or_else(|m| panic!("{m}"));
    assert!(f.singular.is_none() && f.stations.len() > 20);
    let q = sk.point_params(e.map.ent_named("q").unwrap().i());
    let own = sk.constraints.iter().filter(|c| c.kind == gcs_core::constraints::CKind::PointOnCurve)
        .flat_map(|c| c.params(sk));
    for p in own.chain(q).chain([sk.free_vars["k"]]) {
        for s in &f.stations {
            assert_eq!(s.x[p as usize].to_bits(), sk.params[p as usize].value.to_bits(),
                       "`{}` at {}", sk.params[p as usize].name, s.at);
        }
    }
}

/// The crank 30 long over a ground of 40, the coupler and the rocker `l` long, `t` driving, and `q`
/// held on the coupler midpoint's trace at `at` degrees.  The crank turns until coupler and rocker
/// are in line, at `limit`.
fn stopping(l: [f64; 2], at: f64) -> String {
    let c = closed_c(40.0, 30.0, l[0], l[1], 0.0, 1.0).expect("closes at the start");
    format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 360deg)\n\
        in std.front {{\n  a := point\n  d := point\n  b := point hint((30, 0))\n  \
        c := point hint({c:?})\n  m := point\n  fix((0, 0)) a\n  fix((40, 0)) d\n  \
        a distance(30) b\n  b distance({}) c\n  c distance({}) d\n  bc := line(b, c)\n  \
        m midpoint bc\n  ground := line(a, d)\n  crank := line(a, b)\n  ground angle(t) crank\n}}\n\
        path := trace(m over t)\n\
        in std.front {{\n  q := point\n  q coincident(t == {at:?}) path\n}}\n", l[0], l[1])
}

/// Where that crank stops, in degrees: the far pins as far apart as coupler and rocker reach.
fn limit(l: [f64; 2]) -> f64 {
    ((900.0 + 1600.0 - (l[0] + l[1]).powi(2)) / 2400.0).acos().to_degrees()
}

/// What the diagnosis says out of reach of a drawing that does not solve.
fn unreached(src: &str) -> Vec<String> {
    let mut e = crate::common::read(src);
    // the plan solver, the page's, takes it for no answer either
    let mut sk = e.sketch.clone();
    let mut plan = gcs_core::decompose::PlanSolver::new(&sk, false);
    let r = plan.solve(&mut sk, 1e-10, true, gcs_core::newton::Method::DogLeg);
    assert!(!r.success, "{r:?}");
    let res = gcs_core::solve::solve(&mut e.sketch, Default::default());
    assert!(!res.settled(), "solved");
    assert_eq!(res.status, gcs_core::solve::UNREACHED, "{}", res.message);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.out_of_reach.len(), 1, "{:?}", d.out_of_reach);
    assert_eq!((&d.violated, &d.conflicts), (&vec![d.out_of_reach[0].0], &Some(d.violated.clone())));
    // the linkage it traces is assembled, and follows its parameter to where it stops
    assert!(followed(&e.sketch, "t").as_ref().as_ref().is_ok_and(|f| f.singular.is_some()));
    let on = e.sketch.constraint(d.out_of_reach[0].0).unwrap();
    assert_eq!(on.kind, gcs_core::constraints::CKind::PointOnCurve);
    d.out_of_reach.into_iter().map(|(_, why)| why).collect()
}

/// **A place past where the motion stops is held by nothing, and said** (#1636): the crank stops at
/// 87.6359°, coupler and rocker in line.  Just short of it the point is on the closed form; just past
/// it, and far past, the drawing does not solve, and the relation is named with the place it asks
/// for, where the motion stops and why.
#[test]
fn a_place_past_where_the_motion_stops_is_not_held_and_said() {
    let l = [25.0, 24.0];
    let stop = limit(l);
    let short = stop - 0.01;
    let e = solved(&stopping(l, short));
    let q = e.sketch.point_xy(e.map.ent_named("q").unwrap().i());
    let c = closed_c(40.0, 30.0, l[0], l[1], short, 1.0).unwrap();
    let (s, co) = short.to_radians().sin_cos();
    let want = ((30.0 * co + c.0) / 2.0, (30.0 * s + c.1) / 2.0);
    assert!((q.0 - want.0).hypot(q.1 - want.1) < 1e-6, "{q:?} against {want:?}");
    for (at, read) in [(stop + 0.01, "87.6459deg"), (120.0, "120deg"), (300.0, "300deg")] {
        assert_eq!(unreached(&stopping(l, at)), vec![format!(
            "it asks for the place at t = {read}, and the motion does not come there: singular at \
             t = 87.6359deg: no drawing stands past it, the motion turns back")]);
    }
}

/// **A trace passes over no gap in its motion** (#1636): the crank stops 0.4° to 14° short of the far
/// side, where the linkage closes again, in a narrower stretch than a march's step.  A place on the
/// far side is not come to.
#[test]
fn a_trace_passes_over_no_gap_in_its_motion() {
    for rocker in [32.5, 32.9, 32.99, 32.999, 32.9999] {
        let l = [37.0, rocker];
        solved(&stopping(l, limit(l) - 1.0));
        let why = unreached(&stopping(l, 270.0));
        let at = gcs_core::expr::reading(gcs_core::constraints::SpecKind::Scalar, limit(l));
        assert!(why[0].contains(&format!("singular at t = {at}deg")), "{at}: {why:?}");
    }
}
