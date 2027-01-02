//! **The planar subtraction class** (#606, #607, #590): a sweep of prisms under a motion that turns
//! their plane in itself, cut from a blank as the blank less the region the tool's section sweeps
//! (`envelope::swept_region`), slab by slab.  The case is the radiator bot's wheel: a valve's
//! plus-shaped star handle (arms 30 mm long, 8 mm wide) turning about `stem`, seen from a wheel 50 mm
//! away turning about the parallel `spindle` at 4:6, so that over 540° of the handle the wheel turns
//! once and the handle stands where it began.  The generating class refuses every spelling of it
//! (E1 over a whole period, E2 for one arm, T1 for a union or a draft); this class cuts each.
//!
//! What is removed is held to arithmetic made apart from the core (`kept_area`: the plus's signed
//! distance and the two turns, read ray by ray from the wheel's centre), to the long form's bites
//! (#589: the handle stood at a run of rolls and each copy cut, which keeps a scallop more), and to
//! the field, whose agreement gates every export.
use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::program::{self, Code, Elaborated};
use gcs_core::solid::admission::{admit_body, Class, Condition, Error, Options};
use gcs_core::solid::export::Tolerance;
use gcs_core::solve::{solve, SolveOpts};
use std::f64::consts::PI;

/// The #585 document: the stem, the spindle 50 mm off it, the plus on `std.top`, the wheel's rim
/// 40 mm about the spindle; `tool` declares `star`, and `space` sweeps it and cuts `wheel`.
fn wheel(tool: &str, space: &str) -> String {
    format!("\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical, coords)
use std.motion (turns)

in std.front {{
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-50, 0))
  std.origin distance(-50mm, along: u) wc
  construction spindle := vertical line(wc, hint((-50, 10)))
  length(10mm) spindle
}}
in std.top {{
  repeat 4 as k {{
    a := point hint((30 * cos(90deg * k) - 4 * sin(90deg * k), 30 * sin(90deg * k) + 4 * cos(90deg * k)))
    b := point hint((30 * cos(90deg * k) + 4 * sin(90deg * k), 30 * sin(90deg * k) - 4 * cos(90deg * k)))
    c := point hint((4 * cos(90deg * k + 45deg) * sqrt(2), 4 * sin(90deg * k + 45deg) * sqrt(2)))
    a coords(du: 30mm * cos(90deg * k) - 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) + 4mm * cos(90deg * k)) std.top
    b coords(du: 30mm * cos(90deg * k) + 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) - 4mm * cos(90deg * k)) std.top
    c coords(du: 4mm * sqrt(2) * cos(90deg * k - 45deg), dv: 4mm * sqrt(2) * sin(90deg * k - 45deg)) std.top
  }}
  plus := face(c[0], b[0], a[0], c[1], b[1], a[1], c[2], b[2], a[2], c[3], b[3], a[3], -> close)
  wo := point
  wo coincident wc
  rim := circle(center: wo) hint(r: 40)
  radius(40mm) rim
}}
{tool}
tool_turn := frame
tool_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
blank := solid(std.solids.Prism(face(rim), from: -8mm, to: -2mm))
wheel := solid(blank)
{space}
")
}

const STAR: &str = "star := solid(std.solids.Prism(plus, from: -10mm, to: 0mm))";
const DRAFTED: &str = "star := solid(std.solids.Drafted(plus, from: -10mm, to: 0mm, draft: 8deg))";
const PERIOD: &str = "space := solid({ p | some t in (0deg, 540deg): p in star at(under: tool_turn, seen_from: wheel_turn) t })\nspace cut wheel";

fn solved(src: &str) -> (Elaborated, usize) { solved_body(src, "wheel") }

/// `solved`, with the body named `body`.
fn solved_body(src: &str, body: &str) -> (Elaborated, usize) {
    let mut e = crate::common::build(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let id = e.map.ent_named(body).unwrap().i();
    (e, id)
}

fn say() -> Say<'static> { Say { stage: &|_: &str| {}, mark: &|_| {} } }

/// The wheel built exactly, its STL written within `held` and agreeing with the field: its volume.
fn cut(src: &str, held: Option<Tolerance>) -> f64 { cut_body(src, "wheel", held) }

/// `cut`, of the body named `body`.
fn cut_body(src: &str, body: &str, held: Option<Tolerance>) -> f64 { cut_faces(src, body, held).0 }

/// `cut_body`, and how many faces it is left with.
fn cut_faces(src: &str, body: &str, held: Option<Tolerance>) -> (f64, usize) {
    let (e, wheel) = solved_body(src, body);
    let exact = export::exact(&e.sketch, wheel, None, held, &say())
        .unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    exact.solid.check(1e-6).unwrap();
    export::stl(&e.sketch, wheel, &exact, held, &say())
        .unwrap_or_else(|r| panic!("the STL refused at {:?}: {}", r.stage, r.message));
    (props::volume(&exact.solid), exact.solid.faces().len())
}

/// The plus's signed distance: two bars, 60 by 8, crossing at the origin.
fn plus(q: [f64; 2]) -> f64 {
    let (x, y) = (q[0].abs(), q[1].abs());
    let bar = |w: f64, h: f64| {
        let (dx, dy) = (x - w, y - h);
        dx.max(0.).hypot(dy.max(0.)) + dx.max(dy).min(0.)
    };
    bar(30., 4.).min(bar(4., 30.))
}

/// A point of the wheel (about its centre, in its own frame) carried into the handle's at roll `t`:
/// the wheel turns `−2t/3` about its centre at (−50, 0), the handle `t` about the origin.
fn in_handle(p: [f64; 2], t: f64) -> [f64; 2] {
    let (s, c) = (-2. * t / 3.).sin_cos();
    let w = [-50. + c * p[0] - s * p[1], s * p[0] + c * p[1]];
    let (s, c) = (-t).sin_cos();
    [c * w[0] - s * w[1], s * w[0] + c * w[1]]
}

/// The least of the plus's distance along a point's path over the period: a grid of the roll, then
/// a golden-section search about its least.
fn least(p: [f64; 2]) -> f64 {
    let n = 8640;
    let at = |k: usize| 3. * PI * k as f64 / n as f64;
    let (k, v) = (0..n).map(|k| (k, plus(in_handle(p, at(k))))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    let (mut lo, mut hi) = (at(k) - 3. * PI / n as f64, at(k) + 3. * PI / n as f64);
    for _ in 0..80 {
        let (a, b) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
        if plus(in_handle(p, a)) < plus(in_handle(p, b)) { hi = b } else { lo = a }
    }
    v.min(plus(in_handle(p, 0.5 * (lo + hi))))
}

/// **What the period leaves of the rim's disc, apart from the core**: along each ray from the
/// wheel's centre, every change between kept and cut found (a grid of radii, then bisection),
/// `∫ r dr` over what is kept, integrated over the ray's angle across a twelfth of the turn (the
/// wheel is six pockets, each mirrored about its middle).
pub(crate) fn kept_area(rays: usize) -> f64 {
    let ray = |alpha: f64| {
        let u = [alpha.cos(), alpha.sin()];
        let kept = |r: f64| least([r * u[0], r * u[1]]) >= 0.;
        let n = 200;
        let rs: Vec<f64> = (0..=n).map(|k| 40. * k as f64 / n as f64).collect();
        let marks: Vec<bool> = rs.iter().map(|&r| kept(r)).collect();
        let (mut area, mut last, mut inside) = (0., 0., marks[0]);
        for k in 0..n {
            if marks[k] == marks[k + 1] { continue }
            let (mut lo, mut hi) = (rs[k], rs[k + 1]);
            for _ in 0..40 {
                let m = 0.5 * (lo + hi);
                if kept(m) == marks[k] { lo = m } else { hi = m }
            }
            let e = 0.5 * (lo + hi);
            if inside { area += 0.5 * (e * e - last * last) }
            (inside, last) = (!inside, e);
        }
        if inside { area += 0.5 * (40. * 40. - last * last) }
        area
    };
    let alphas: Vec<f64> = (0..=rays).map(|k| PI / 6. * k as f64 / rays as f64).collect();
    let f: Vec<f64> = gcs_core::par::map(&alphas, |&a| ray(a));
    12. * (0..rays).map(|k| 0.5 * (f[k] + f[k + 1]) * (alphas[k + 1] - alphas[k])).sum::<f64>()
}

/// **The star cuts its wheel over a whole period** (#585): no roll of 540° is clear of the blank,
/// and none need be — the period's region closes, so nothing is capped.  Admitted to this class (the
/// generating class refuses it at E1), one slab, and built: the region's two loops within the
/// blank's box, its wheel's teeth and an overhang either side of each pocket's mouth that the arms
/// leave as they swing out.  Its volume is the disc's kept area times the 6 mm slab.
#[test]
fn the_star_cuts_its_wheel_over_a_whole_period() {
    let src = wheel(STAR, PERIOD);
    let (e, w) = solved(&src);
    let admitted = admit_body(&e.sketch, w, &Options::default()).unwrap_or_else(|f| panic!("{f}"));
    let [sweep] = admitted.sweeps() else { panic!("one sweep") };
    let Class::Subtraction(found) = &sweep.class else { panic!("{:?}", sweep.class) };
    assert_eq!(found.slabs.len(), 1);
    let v = cut(&src, None);
    let want = 6. * kept_area(90);
    assert!((v - want).abs() < 2e-4 * want, "{v:.4} mm³ against {want:.4}");
}

/// **The long form keeps a scallop more** (#589): the star stood every 6° and each copy cut keeps
/// what lies between its bites; the continuous cut is below it, by less than the material a 6°
/// step leaves between bites.
#[test]
fn the_long_form_keeps_a_scallop_more() {
    let bites = "wheel_cut := solid(blank)\nrepeat 90 as j {\n  bite := star at(under: tool_turn, seen_from: wheel_turn) (j * 6deg)\n  bite cut wheel_cut\n}";
    let (e, _) = solved(&wheel(STAR, bites));
    let long = e.map.ent_named("wheel_cut").unwrap().i();
    let built = export::exact(&e.sketch, long, None, None, &say()).unwrap_or_else(|r| panic!("{}", r.message));
    let long = props::volume(&built.solid);
    let v = cut(&wheel(STAR, PERIOD), None);
    assert!(v < long && long - v < 0.06 * v, "the continuous cut {v:.3} mm³, the long form's {long:.3}");
}

/// **A union of bands cuts as one** (#586): two bands of the same plus, stacked, are the one band
/// slab for slab; the slabs either side of the plane they meet at hold the same section and are read
/// as one, and the wheel is the one band's to the last digit.
#[test]
fn two_bands_of_the_star_cut_as_the_one() {
    let bands = "upper := solid(std.solids.Prism(plus, from: -5mm, to: 0mm))\nlower := solid(std.solids.Prism(plus, from: -10mm, to: -5mm))\nstar := solid(upper)\nlower union star";
    let (one, two) = (cut(&wheel(STAR, PERIOD), None), cut(&wheel(bands, PERIOD), None));
    assert!((one - two).abs() <= 1e-9 * one, "{one} against {two}");
}

/// **A stepped tool cuts each slab by its own section**: the plus above the plane at −5 and a hub
/// of radius 12 below it.  Below, the hub's region is a ring 38 to 62 from the wheel's centre, so
/// the wheel there is a disc of 38; above, half the star's cut.
#[test]
fn a_stepped_tool_cuts_each_slab_by_its_own_section() {
    let stepped = "upper := solid(std.solids.Prism(plus, from: -5mm, to: 0mm))\nin std.top {\n  hub := circle(center: std.top.origin) hint(r: 12)\n  \
        radius(12mm) hub\n}\nlower := solid(std.solids.Prism(face(hub), from: -10mm, to: -5mm))\nstar := solid(upper)\nlower union star";
    let v = cut(&wheel(stepped, PERIOD), None);
    let want = PI * 38. * 38. * 3. + cut(&wheel(STAR, PERIOD), None) / 2.;
    assert!((v - want).abs() < 1e-4 * want, "{v:.4} mm³ against {want:.4}");
}

/// **One arm rolled through the wheel** (#587): the star within a wedge about the arm that points
/// at the wheel, its roll found through the wheel's material.  A point of the arm's side touches
/// the blank twice in its passage (E2); the region keeps only the contact that bounds it.
#[test]
fn one_arm_rolled_through_the_wheel_cuts_its_pocket() {
    let arm = format!("{STAR}
in std.top {{
  wk := point
  wk coincident std.top.origin
  wa := point hint((-60, 60))
  wb := point hint((-60, -60))
  wa coords(du: -60mm, dv: 60mm) std.top
  wb coords(du: -60mm, dv: -60mm) std.top
  wedge_f := face(wk, wa, wb, -> close)
}}
wedge := solid(std.solids.Prism(wedge_f, from: -20mm, to: 10mm))
arm := solid(star)
wedge common arm");
    let src = wheel(&arm, "space := solid({ p | some t: p in arm at(under: tool_turn, seen_from: wheel_turn) t })\nspace cut wheel");
    let (e, w) = solved(&src);
    let admitted = admit_body(&e.sketch, w, &Options::default()).unwrap_or_else(|f| panic!("{f}"));
    assert!(matches!(admitted.sweeps()[0].class, Class::Subtraction(_)));
    let removed = PI * 40. * 40. * 6. - cut(&src, Some(Tolerance { millimetres: 0.01 }));
    // one pocket of the six the whole period cuts, give or take what one passage leaves at its rim
    let pocket = (PI * 40. * 40. * 6. - cut(&wheel(STAR, PERIOD), None)) / 6.;
    assert!((removed - pocket).abs() < 0.02 * pocket, "one arm removes {removed:.3} mm³, a pocket being {pocket:.3}");
}

/// **A roll short of a period is refused naming the period** (Q3): over 270° the handle ends
/// in the blank, and what the region would cap there is no face this class builds.
#[test]
fn a_roll_short_of_a_period_names_the_period() {
    let (e, w) = solved(&wheel(STAR, &PERIOD.replace("540deg", "270deg")));
    match admit_body(&e.sketch, w, &Options::default()) {
        Err(Error::Refused(r)) => {
            assert_eq!(r.condition, Condition::Closes, "{r}");
            assert!(r.to_string().contains("roll it a whole period, `some t in (0deg, 540deg)`"), "{r}");
        }
        other => panic!("{other:?}"),
    }
}

/// **A roll found through a wheel always in mesh says what to roll** (#585): the tool is never
/// clear of the wheel, so `through:` finds no roll, and says the period.
#[test]
fn a_tool_always_in_mesh_names_its_period() {
    let mut e = crate::common::build(&wheel(STAR, "space := solid({ p | some t: p in star at(under: tool_turn, seen_from: wheel_turn) t })\nspace cut wheel"));
    solve(&mut e.sketch, SolveOpts::default());
    let diags = program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(diags.iter().any(|d| d.code == Code::E080 && d.message.contains("always in mesh")
        && d.message.contains("`some t in (0deg, 540deg)`")), "{diags:#?}");
}

/// **The drafted star cuts its wheel** (#607, #590): the handle's arms lean 8°, so each height of
/// the slab has its own section — the plus moved into itself `|h| tan 8°` — and its own region;
/// the slab is lofted through its stations and held to the ones between.  Narrower arms keep more of
/// the wheel than the square ones, and the 4° long form keeps a scallop more still.
#[test]
fn the_drafted_star_cuts_its_wheel() {
    let v = cut(&wheel(DRAFTED, PERIOD), Some(Tolerance { millimetres: 0.01 }));
    let square = cut(&wheel(STAR, PERIOD), None);
    assert!(v > square && v < square * 1.15, "{v} against the square arms' {square}");
}

/// The radiator valve's star handle as measured (#612): four arms with straight sides, tips of
/// 3.25 mm and fillets of 4 mm between them, `span` across the tips and `waist` across opposite
/// fillets, on a plane 1.1 mm under the top; a wheel of 46.1 mm 60 mm off the stem, 15 mm thick.
/// `tool` declares `star` from `StarOutline`s.
fn handle(tool: &str) -> String {
    format!("\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical)
use std.motion (turns)

interface StarSizes {{
  span: Length, waist: Length, tip_r: Length, fillet_r: Length
}}
component StarOutline(top: plane, s: StarSizes) gives (outline: face) {{
  in top {{
    hub := point
    hub coincident top.origin
    ring 4 about hub {{
      tip_c := point hint((s.span / 2 - s.tip_r, 0))
      fillet_c := point hint(((s.waist / 2 + s.fillet_r) / sqrt(2), (s.waist / 2 + s.fillet_r) / sqrt(2)))
      apex := point hint((s.span / 2, 0))
      hub distance(s.waist / 2 + s.fillet_r) fillet_c
      line(fillet_c, tip_c) equal line(fillet_c, next.tip_c)
      ccw(hub, tip_c, fillet_c)
      apex in(t == s.span / (s.span - 2 * s.tip_r)) line(hub, tip_c)
      p1 := point hint((tip_c.x, s.tip_r))
      p2 := point hint((fillet_c.x - 0.2 * s.fillet_r, fillet_c.y - 0.98 * s.fillet_r))
      p3 := point hint((fillet_c.x - 0.98 * s.fillet_r, fillet_c.y - 0.2 * s.fillet_r))
      p4 := point hint((s.tip_r, tip_c.x))
      tip_half := arc(center: tip_c, start: apex, end: p1)
      side := line(p1, p2)
      fillet := arc(center: fillet_c, start: p3, end: p2)
      next_side := line(p3, p4)
      next_tip_half := arc(center: next.tip_c, start: p4, end: next.apex)
      radius(s.fillet_r) fillet
      side tangent(at: p1) tip_half
      side tangent(at: p2) fillet
      next_side tangent(at: p1) fillet
      next_side tangent(at: p2) next_tip_half
      ccw(p1, p2, tip_c)
      ccw(p2, p1, fillet_c)
      ccw(p3, p4, next.tip_c)
      ccw(p4, p3, fillet_c)
    }}
    hub distance(s.span / 2 - s.tip_r, along: u) tip_c[0]
    hub level(v) tip_c[0]
    outline := face(tip_half[0], side[0], fillet[0], next_side[0], next_tip_half[0],
                    tip_half[1], side[1], fillet[1], next_side[1], next_tip_half[1],
                    tip_half[2], side[2], fillet[2], next_side[2], next_tip_half[2],
                    tip_half[3], side[3], fillet[3], next_side[3], next_tip_half[3])
  }}
}}

in std.front {{
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-60, 0))
  std.origin distance(-60mm, along: u) wc
  construction spindle := vertical line(wc, hint((-60, 10)))
  length(10mm) spindle
}}
top := plane
fix(origin == (0mm, 0mm, -1.1mm)) top
fix(dir == (1, 0, 0)) top.u
fix(dir == (0, 1, 0)) top.v
{tool}
in std.top {{
  wo := point
  wo coincident wc
  rim := radius(46.1mm) circle(center: wo)
}}
handle_turn := frame
handle_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
space := solid({{ p | some t in (0deg, 540deg): p in star at(under: handle_turn, seen_from: wheel_turn) t }})
wheel := solid(std.solids.Prism(face(rim), from: -15.6mm, to: -0.6mm))
space cut wheel
")
}

/// The handle's outline moved `d` into itself, as an 8° draft moves it at depth `d / tan 8°`:
/// the tips' radius less `d`, the fillets' more, their centres where they were.
fn outline(name: &str, d: f64) -> String {
    format!("{name} := StarOutline(top, s: {{span: {}mm, waist: {}mm, tip_r: {}mm, fillet_r: {}mm}})",
        74.2 - 2. * d, 25.8 - 2. * d, 3.25 - d, 4. + d)
}

/// **The drafted handle cuts its wheel** (#612): the arms narrow 8° through the 14.5 mm the wheel
/// spans, and the ring the hub sweeps narrows with them, so its inner edge crosses the sides of
/// the box the region is read within, 48 mm about the wheel's centre: two loops below, a hole in
/// the box above, and no change at all within the blank.  The slab's box is grown until
/// its stations are alike, and one slab is lofted.  The drafted star removes the least: its wheel
/// keeps more than the square arms' and than six bands stepped down it, each its widest section
/// over its band.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 22 s: the handle cut from its wheel")]
fn the_drafted_handle_cuts_its_wheel() {
    let drafted = format!("{}\nstar := solid(std.solids.Drafted(plan.outline, from: -16mm, to: 0mm, draft: 8deg))", outline("plan", 0.));
    let src = handle(&drafted);
    let (e, w) = solved(&src);
    let admitted = admit_body(&e.sketch, w, &Options::default()).unwrap_or_else(|f| panic!("{f}"));
    let [sweep] = admitted.sweeps() else { panic!("one sweep") };
    let Class::Subtraction(found) = &sweep.class else { panic!("{:?}", sweep.class) };
    let [slab] = found.slabs.as_slice() else { panic!("{} slabs", found.slabs.len()) };
    let (_, base) = &slab.stations[0];
    for (z, r) in &slab.stations {
        assert!(r.matching(base).is_some() && r.loops.len() == 2, "at {z}: {} loops", r.loops.len());
    }
    let v = cut(&src, Some(Tolerance { millimetres: 0.01 }));
    let square = cut(&handle(&format!("{}\nstar := solid(std.solids.Prism(plan.outline, from: -16mm, to: 0mm))", outline("plan", 0.))), None);
    // six bands through the 14.5 mm the star spans in the wheel, the last on to its foot
    let (band, tan) = (14.5 / 6., 8f64.to_radians().tan());
    let mut stepped = String::new();
    for k in 0..6 {
        let from = if k == 5 { -16. } else { -band * (k + 1) as f64 };
        stepped += &format!("{}\nband{k} := solid(std.solids.Prism(plan{k}.outline, from: {from}mm, to: {}mm))\n", outline(&format!("plan{k}"), band * k as f64 * tan),
            -band * k as f64);
    }
    stepped += "star := solid(band0)\n";
    for k in 1..6 { stepped += &format!("band{k} union star\n") }
    let stepped = cut(&handle(&stepped), None);
    assert!(v > stepped && stepped > square, "drafted {v:.3} mm³, stepped {stepped:.3}, square {square:.3}");
}

/// **A drafted tool whose region changes within the blank is refused where it does** (#612): a
/// disc of 3 mm 25 mm off the stem, drafted 12°, traces a path with three loops in the wheel, and
/// the thinner the disc the more of each loop's island it leaves.  Where an island's edge changes
/// is the blank's own, so no box makes the stations alike; the refusal says the depth of the disc
/// to step it at, between the two stations that differ.
#[test]
fn a_drafted_tool_whose_islands_change_is_refused_at_their_depth() {
    let disc = "in std.top {\n  dc := point\n  dc coords(du: 25mm, dv: 1mm) std.top\n  disc := circle(center: dc) hint(r: 3)\n  radius(3mm) disc\n}\n\
        star := solid(std.solids.Drafted(face(disc), from: -10mm, to: 0mm, draft: 12deg))";
    let (e, w) = solved(&wheel(disc, &PERIOD.replace("540deg", "1080deg")));
    match admit_body(&e.sketch, w, &Options::default()) {
        Err(Error::Refused(r)) => {
            assert_eq!(r.condition, Condition::Slabs, "{r}");
            let m = r.to_string();
            let at = m.split("step the tool at about ").nth(1).and_then(|t| t.split(' ').next()).and_then(|t| t.parse::<f64>().ok());
            assert!(at.is_some_and(|z| (-8. ..-2.).contains(&z)) && m.contains("of `star`"), "{m}");
        }
        other => panic!("{other:?}"),
    }
}

/// **The field reads a drafted prism of any loop** (#607, #588): the plus is not convex, so its
/// drafted prism is read as the signed distance to its section at each height — at depth `w` an
/// arm's side stands `|w| tan 8°` inside where it is drawn.
#[test]
fn the_field_reads_a_drafted_plus() {
    let (e, _) = solved(&wheel(DRAFTED, PERIOD));
    let star = e.map.ent_named("star").unwrap().i();
    let field = gcs_core::solid::SpatialField::read(&e.sketch, star, 1e-9).unwrap_or_else(|m| panic!("{m}"));
    for w in [-1_f64, -5., -9.] {
        let side = 4. - w.abs() * 8f64.to_radians().tan();
        // across the arm along +u at 15 mm, on `std.top` (its normal the world's z)
        let at = |y: f64| field.value([15., y, w]);
        assert!(at(side - 1e-6) < 0. && at(side + 1e-6) > 0., "at depth {w}: {} {}", at(side - 1e-6), at(side + 1e-6));
    }
}

/// **A sweep the field cannot read is said at its statement** (#588): a solved document whose
/// swept tool holds sweeps as deep as the field reads them (three, #1548) says so where the sweep is.
/// A loft is a tool the field reads, whether every wall is a plane (a pyramid) or fitted (a square
/// twisted as it rises, #243), and so is a sweep, and a sweep of one.
#[test]
fn a_sweep_the_field_cannot_read_is_said_at_its_statement() {
    let flat = "\
unit mm
use std
use std.place (vertical)
use std.stations
use std.motion (turns)
in std.front {
  a0 := point
  a1 := point
  a2 := point
  a3 := point
  fix((-10, -10)) a0
  fix((10, -10)) a1
  fix((10, 10)) a2
  fix((-10, 10)) a3
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
}
tip := point
fix((0, 30, 2)) tip
base := face(a0, a1, a2, a3, -> close)
param s: Scalar over (0, 1)
pyramid := solid({ p | some s: p in std.stations.Apex(base, tip).f at s })
turn := frame
turn turns(1) stem
space := solid({ p | some t in (0deg, 90deg): p in pyramid at(under: turn) t })
component Twisting(g: line, sec: face, o: point, x: point, s: Scalar) gives (f: face) {
  st := std.stations.On(g, up: std.y, s: s)
  tw := std.stations.Twisted(st.n, twist: 90deg, reach: 10mm * sqrt(2), s: s)
  f := sec mapped(o -> st.n.origin, x -> tw.t) in st.n
}
";
    let read = |src: &str| {
        let mut e = crate::common::build(src);
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let diags = program::solid_diagnostics(&e.sketch, &e.map, &e.program);
        (e, diags)
    };
    let (_, diags) = read(flat);
    assert!(diags.is_empty(), "{diags:#?}");
    let twisted = flat.replace("std.stations.Apex(base, tip).f", "Twisting(stem, base, std.origin, a1).f");
    assert_ne!(twisted, flat);
    let (_, diags) = read(&twisted);
    assert!(diags.is_empty(), "{diags:#?}");
    let again = |solid: &str,of: &str| format!("{solid} := solid({{ p | some t in (0deg, 40deg): p in {of} at(under: turn) t }})\n");
    let thrice = format!("{flat}{}{}",again("second","space"),again("third","second"));
    let (_, diags) = read(&thrice);
    assert!(diags.is_empty(), "{diags:#?}");
    let (e, diags) = read(&format!("{thrice}{}",again("fourth","third")));
    let [d] = &diags[..] else { panic!("{diags:#?}") };
    assert_eq!((d.code, d.at(e.text()).0), (Code::E080, (thrice.lines().count() + 1) as _), "{d:?}");
    assert!(d.message.contains("3 deep at most, and this is 4"), "{d:?}");
}

/// #613's pinion: 12 teeth of module 0.8, its tooth spaces cut by one tooth of the basic rack (its
/// pitch line shifted +0.3 m) rolled across the blank on the pitch circle, from clear of the tip to
/// clear of it; `cuts` cuts `space` (or its copies about the spindle) from `gear`.
fn pinion(cuts: &str) -> String {
    rolled_pinion("0.8mm", " in (-window, window)", cuts)
}

/// `pinion`, of module `m`, its `space` the tooth swept as
/// `solid({ p | some t{over}: p in tooth at(under: rack, seen_from: blank_turn) t })` — `over` the roll's
/// interval, ` in (a, b)`, or nothing for the roll through the body it is cut from.
fn rolled_pinion(m: &str, over: &str, cuts: &str) -> String {
    format!("\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical, coords, on_v)
use std.motion (turns, slides)

m := {m}
N := 12
phi := 20deg
R := m * N / 2
Rp := R + 0.3 * m
Rt := Rp + m
hw := pi * m / 4
reach := sqrt(Rt ^ 2 - (Rp - 1.25 * m) ^ 2) + hw + 1.5 * m * tan(phi)
window := reach / R * 1rad

in std.front {{
  construction spindle := vertical line(std.origin, hint((0, 10)))
  length(10mm) spindle
}}
in std.top {{
  construction rack_line := line(hint((10, Rp)), hint((0, Rp)))
  rack_line.p1 coords(du: 10mm, dv: Rp) std.top
  rack_line.p2 on_v(d: Rp) std.top
  a := point hint((-hw - 1.5 * m * tan(phi), Rp + 1.5 * m))
  b := point hint((-hw + 1.25 * m * tan(phi), Rp - 1.25 * m))
  c := point hint((hw - 1.25 * m * tan(phi), Rp - 1.25 * m))
  d := point hint((hw + 1.5 * m * tan(phi), Rp + 1.5 * m))
  a coords(du: -hw - 1.5 * m * tan(phi), dv: Rp + 1.5 * m) std.top
  b coords(du: -hw + 1.25 * m * tan(phi), dv: Rp - 1.25 * m) std.top
  c coords(du: hw - 1.25 * m * tan(phi), dv: Rp - 1.25 * m) std.top
  d coords(du: hw + 1.5 * m * tan(phi), dv: Rp + 1.5 * m) std.top
  rack_tooth := face(a, b, c, d, -> close)
  tip := circle(center: std.top.origin) hint(r: Rt)
  radius(Rt) tip
  hole := circle(center: std.top.origin) hint(r: 1)
  radius(1mm) hole
}}
tooth := solid(std.solids.Prism(rack_tooth, from: -1mm, to: 6mm))
blank_turn := frame
blank_turn turns(1) spindle
rack := frame
rack slides(2 * pi * R) rack_line
index := frame
index turns(1) spindle
space := solid({{ p | some t{over}: p in tooth at(under: rack, seen_from: blank_turn) t }})
gear := solid(std.solids.Prism(face(tip, holes: hole), from: 0mm, to: 5mm))
{cuts}
")
}

/// **A tooth space cut at a copy turned 30° is the space turned** (#613): the blank's box at a
/// placement no quarter turn reaches past the rack tooth's tip at each end pose, where the held top
/// edge, the corner's path and a hair of the flank the keeping test's tolerance keeps all meet.  The
/// boundary takes the corner's path (the rightmost turn) and the hair is dropped, so the copy alone
/// removes what the space removes, and a whole pinion — eleven copies — builds, agrees with the field
/// and removes twelve spaces.
#[test]
fn a_tooth_space_cut_at_a_turned_copy_is_the_space_turned() {
    // the tip circle's radius is 4.8 + 0.24 + 0.8 mm, the hole's 1 mm, the blank 5 mm thick
    let blank = PI * (5.84 * 5.84 - 1.) * 5.;
    let one = blank - cut_body(&pinion("space cut gear"), "gear", None);
    let turned = blank - cut_body(&pinion("turned := space at(under: index) 30deg\nturned cut gear"), "gear", None);
    assert!(one > 10. && (turned - one).abs() < 1e-3 * one, "the copy removes {turned:.5} mm³, the space {one:.5}");
    let copies: String = (1..12).map(|k| format!("t{k} := space at(under: index) {}deg\nt{k} cut gear\n", 30 * k)).collect();
    let whole = blank - cut_body(&pinion(&format!("space cut gear\n{copies}")), "gear", None);
    // the spaces are apart: twelve remove twelve times one
    assert!((whole - 12. * one).abs() < 1e-4 * whole, "twelve spaces remove {whole:.5} mm³, one {one:.5}");
}

/// **A roll that ends as the flank grazes its held edge closes** (the radiator bot's pinion): at
/// the end pose the flank's contact lies on the flank held there, tangent to it, so the keeping
/// test finds where the held flank starts to be kept only to `√(2 tol ρ)`, `ρ` the involute's
/// radius there.  At module 1.5 a roll of 56° (a copy turned 30°, its box reaching past the end
/// pose) left it 16 µm off the contact, past the joins' reach, and the boundary did not close.
/// The contact is the held flank's end however far the test finds it.  Over 60° the contact reaches
/// the tooth's back corner 0.06° before the roll ends, and the held flank is kept from that corner
/// a hair as long, 13.6 µm, joined to nothing: a spur, however far the test keeps it.  A cut over
/// 56°, over 60°, and over the roll found through the blank remove what the generous stated
/// window does.
#[test]
fn a_roll_ending_where_the_flank_grazes_its_held_edge_closes() {
    let turned = "turned := space at(under: index) 30deg\nturned cut gear";
    // the tip circle's radius is 9 + 0.45 + 1.5 mm, the hole's 1 mm, the blank 5 mm thick
    let blank = PI * (10.95 * 10.95 - 1.) * 5.;
    let removed =
        |over: &str| blank - cut_body(&rolled_pinion("1.5mm", over, turned), "gear", None);
    let generous = removed(" in (-window, window)");
    assert!(generous > 10., "the space removes {generous:.5} mm³");
    for over in [" in (-56deg, 56deg)", " in (-60deg, 60deg)", ""] {
        let r = removed(over);
        assert!((r - generous).abs() < 1e-4 * generous,
                "`{over}` removes {r:.6} mm³, the stated window {generous:.6}");
    }
}

/// The wheel stood by a frame turned with it, `degrees` of the handle (`x in f`), and a body made
/// from that copy (#619).
fn stood(degrees: f64) -> String {
    format!("{}held := frame\nheld turns spindle\nfix(value == -4 / 6 * {degrees}deg) held\nshown := wheel at held\ncopy := solid(shown)\n",
        wheel(STAR, PERIOD))
}

/// **A wheel a frame stands is the wheel moved** (#619): built once and its boundary carried by the
/// frame's turn, so `shown` and a body made from it export with the wheel's volume, and at 30° of
/// the handle every vertex is the wheel's turned 20° back about the spindle.  The page's build by
/// stages moves it as the export does, and the report reads all three from one B-rep, moved.
#[test]
fn a_wheel_a_frame_stands_is_the_wheel_moved() {
    for degrees in [0., 30.] {
        let src = stood(degrees);
        let (e, w) = solved(&src);
        let solid = |name: &str| e.map.ent_named(name).unwrap().i();
        let built = |i: usize| {
            let exact = export::exact(&e.sketch, i, None, None, &say())
                .unwrap_or_else(|r| panic!("{degrees}°: refused at {:?}: {}", r.stage, r.message));
            export::stl(&e.sketch, i, &exact, None, &say())
                .unwrap_or_else(|r| panic!("{degrees}°: the STL refused at {:?}: {}", r.stage, r.message));
            exact.solid
        };
        let (wheel, shown) = (built(w), built(solid("shown")));
        let v = props::volume(&wheel);
        for (name, moved) in [("shown", props::volume(&shown)), ("copy", props::volume(&built(solid("copy"))))] {
            assert!((moved - v).abs() <= 1e-9 * v, "{degrees}°: `{name}` {moved} mm³ against {v}");
        }
        // the handle's 30° is the wheel's −20°, about the spindle through (−50, 0) along z
        let (s, c) = (-2. * degrees.to_radians() / 3.).sin_cos();
        for (a, b) in wheel.vertices().iter().zip(shown.vertices()) {
            let (x, y) = (a.p[0] + 50., a.p[1]);
            let want = [c * x - s * y - 50., s * x + c * y, a.p[2]];
            assert!((0..3).all(|k| (b.p[k] - want[k]).abs() < 1e-9), "{degrees}°: {:?} against {want:?}", b.p);
        }
        let display = |i: usize| {
            let mut builder = export::Builder::new(&e.sketch, i).unwrap_or_else(|r| panic!("{}", r.message));
            while !builder.step().unwrap_or_else(|r| panic!("{degrees}°: {}", r.message)) {}
            builder.display().unwrap().faces.volume
        };
        let shown_at = display(solid("shown"));
        for name in ["wheel", "copy"] {
            let volume = display(solid(name));
            assert!((volume - shown_at).abs() <= 1e-9 * volume, "{degrees}°: `{name}`'s display {volume} against {shown_at}");
        }
        let names = ["wheel", "shown", "copy"];
        gcs_core::brep::export::supply_exact_where(&e.sketch, &|i| names.contains(&e.sketch.solids[i].name.as_str()));
        let report = gcs_core::report::positions_where(&e.sketch, &e.map, &|n| names.contains(&n));
        let read = |name: &str| report.iter().find(|(k, _)| *k == format!("{name}.volume")).map(|r| r.1).unwrap();
        for name in ["shown", "copy"] {
            assert!((read(name) - read("wheel")).abs() <= 1e-6 * v, "{degrees}°: `{name}` reads {} against {}", read(name), read("wheel"));
        }
    }
}

/// **The field check reads a wall all the way up** (#880): the wheel cut by a hub of radius 12
/// chamfered to 11 at its top is a cylinder of 38, a frustum and one of 39. The 38 cylinder all the
/// way up, 362 mm³ short, is what the class once cut, and its wall's triangles run its whole height,
/// so their centroids stand at two heights only, where it is right. Probed beside those, it was
/// written; probed over the wall, it disagrees, and the right wheel meshed as coarsely agrees.
#[test]
fn a_wall_wrong_between_its_triangles_centroids_is_refused() {
    use gcs_core::solid::{agreement, MaterialField};
    let corners = [[0., -10.], [12., -10.], [12., -4.], [11., -3.], [11., 0.], [0., 0.]];
    let n = corners.len();
    let mut star = String::from("in std.front {\n");
    for (i, [r, z]) in corners.iter().enumerate() {
        star += &format!("  h{i} := point hint(({r}, {z}))\n  h{i} coords(du: {r}mm, dv: {z}mm) std.front\n");
    }
    for i in 0..n { star += &format!("  j{i} := line(h{i}, h{})\n", (i + 1) % n); }
    let sides: Vec<String> = (0..n).map(|i| format!("j{i}")).collect();
    star += &format!("}}\nstar := solid(std.solids.Revolution(face({}), about: j{}))", sides.join(", "), n - 1);
    let (e, w) = solved(&wheel(&star, PERIOD));
    let field = MaterialField::read(&e.sketch, w, 1e-10).unwrap();
    // a solid of revolution about the spindle from its outline (radius, height), foot to top, a band
    // to each side of the outline and `AROUND` pairs of triangles to a band, wound outward
    const AROUND: u32 = 180;
    let turned = |outline: &[[f64; 2]]| {
        let (mut v, mut t): (Vec<[f64; 3]>, Vec<[u32; 3]>) = (Vec::new(), Vec::new());
        for &[r, z] in outline {
            for k in 0..AROUND {
                let a = 2. * PI * k as f64 / AROUND as f64;
                v.push([-50. + r * a.cos(), r * a.sin(), z]);
            }
        }
        let bands = outline.len() as u32 - 1;
        for b in 0..bands {
            for k in 0..AROUND {
                let (p, q) = (b * AROUND + k, b * AROUND + (k + 1) % AROUND);
                t.extend([[p, q, q + AROUND], [p, q + AROUND, p + AROUND]]);
            }
        }
        let foot = v.len() as u32;
        v.extend([[-50., 0., outline[0][1]], [-50., 0., outline[bands as usize][1]]]);
        for k in 0..AROUND {
            let q = (k + 1) % AROUND;
            t.extend([[foot, q, k], [foot + 1, bands * AROUND + k, bands * AROUND + q]]);
        }
        (v, t)
    };
    let read = |outline: &[[f64; 2]]| {
        let (v, t) = turned(outline);
        agreement::of_triangles_parallel(&v, &t, &field, 1, &agreement::Options::default()).unwrap()
    };
    let right = read(&[[38., -8.], [38., -4.], [39., -3.], [39., -2.]]);
    assert!(right.agrees() && right.places == 1000, "{:?}", right.disagreements.first());
    let wrong = read(&[[38., -8.], [38., -2.]]);
    assert!(!wrong.agrees(), "{} probes", wrong.probes);
    // wrong only above the chamfer's foot, and found there
    assert!(wrong.disagreements.iter().all(|d| d.point[2] > -4.2 && !d.inside_mesh));
}

/// **A wheel placed is supplied as the wheel moved** (#619): asked for the placement alone, the
/// wheel is built as itself and its placement given that B-rep moved, never a build of its own —
/// a claim along a roll places the wheel at each pose, and the radiator bot's thirteen poses were
/// thirteen builds of it.
#[test]
fn a_placed_wheel_is_supplied_as_the_wheel_moved() {
    let (e, w) = solved(&stood(30.));
    let shown = e.map.ent_named("shown").unwrap().i();
    gcs_core::brep::export::supply_exact_where(&e.sketch, &|i| i == shown);
    let wheel = e.sketch.supplied_exact_solid(w).expect("the wheel, supplied as itself");
    let placed = e.sketch.supplied_exact_solid(shown).expect("its placement");
    assert_eq!(wheel.brep.vertices().len(), placed.brep.vertices().len());
    // the handle's 30° is the wheel's −20°, about the spindle through (−50, 0) along z
    let (s, c) = (-20f64.to_radians()).sin_cos();
    for (a, b) in wheel.brep.vertices().iter().zip(placed.brep.vertices()) {
        let (x, y) = (a.p[0] + 50., a.p[1]);
        let want = [c * x - s * y - 50., s * x + c * y, a.p[2]];
        assert!((0..3).all(|k| (b.p[k] - want[k]).abs() < 1e-9), "{:?} against {want:?}", b.p);
    }
}

/// What `solventc --where` reads of solid `name`: its exact B-rep supplied where a sweep builds
/// one, then the report's positions under the name.
fn read(e: &Elaborated, name: &str) -> Vec<(String, f64)> {
    let asked = |n: &str| n == name || n.starts_with(&format!("{name}."));
    export::supply_exact_where(&e.sketch, &|i| asked(&e.sketch.solids[i].name));
    gcs_core::report::positions_where(&e.sketch, &e.map, &asked).into_iter()
        .filter(|(n, _)| asked(n)).collect()
}

/// **A Boolean of the cut wheel that leaves no material is empty, and its volume is 0** (#618):
/// the star the wheel was cut by shares nothing with it, so the common of the two is built with no
/// faces — a body with no material, read as a static one's empty Boolean is, and not a solid that
/// failed to build, whose name would read nothing.
#[test]
fn a_swept_bodys_empty_boolean_reads_volume_zero() {
    let space = format!("{PERIOD}\noverlap := solid(wheel)\nstar common overlap");
    let (e, _) = solved(&wheel(STAR, &space));
    let said = read(&e, "overlap");
    let at = |n: &str| said.iter().find(|(k, _)| k == n).map(|r| r.1);
    assert_eq!((at("overlap.volume"), at("overlap.area")), (Some(0.0), Some(0.0)), "{said:?}");
    assert!(!said.iter().any(|(n, _)| n.starts_with("overlap.bounds")), "{said:?}");
}

/// **A claim about a cut wheel is judged from its exact build** (#615): the radiator bot's star
/// handle swept through its wheel, a document where nothing runs, and a field the mesher cannot
/// protect the feature curves of.  The claim reads the B-rep the drawing reads, and the star at
/// the drawing's pose sits in the pocket it cut: no gap, so `clear(0.1mm)` is refuted, measured
/// within its uncertainty of nothing.
#[test]
fn a_claim_about_a_cut_wheel_reads_its_exact_build() {
    let (e, wheel) = solved(include_str!("fixtures/star_wheel.sv"));
    let [v] = &gcs_core::diagnose::judge_solids(&e.sketch)[..] else { panic!("one claim") };
    assert!(e.sketch.supplied_exact_solid(wheel).is_some(), "the wheel is read from its B-rep");
    assert_eq!(v.outcome(), gcs_core::diagnose::SolidOutcome::Refuted, "{v:?}");
    let i = v.measurement().and_then(|m| m.interval()).unwrap_or_else(|| panic!("{v:?}"));
    assert!(i.lower() <= 0.0 && 0.0 <= i.upper() && i.upper() < 0.1, "{i:?}");
    let text = gcs_core::report::solid_claim_text(v);
    assert!(text.starts_with("claim wheel clear(0.1mm) star — refuted, measured "), "{text}");
    assert!(!text.contains("poses") && !text.contains("unresolved"), "{text}");
}

/// **So is one over a declared parameter, at every instant it stands the drawing** (#904 A11): the
/// claim above swept over a parameter only an idle frame's value and a copy of the star drawn in it
/// read, every sample the drawing's pose, and each read from the wheel's exact build as the claim at rest is — where the field
/// meshed at each sample took minutes a pose on a gear and cannot protect this wheel's feature
/// curves.
#[test]
fn a_claim_over_a_parameter_reads_the_cut_wheels_exact_build_at_every_sample() {
    let src = include_str!("fixtures/star_wheel.sv").replace("claim wheel clear(0.1mm) star",
        "param phase: Angle over (0deg, 10deg)\nidle := frame\nidle turns(1) stem\n\
         fix(value == phase) idle\nconstruction idled := star at idle\n\
         claim every phase: wheel clear(0.1mm) star");
    let (e, _) = solved(&src);
    let [v] = &gcs_core::diagnose::judge_solids(&e.sketch)[..] else { panic!("one claim") };
    assert_eq!(v.outcome(), gcs_core::diagnose::SolidOutcome::Refuted, "{v:?}");
    assert_eq!(v.valid_samples().count(), 37, "{v:?}");
    for p in v.poses() {
        let i = p.evaluation().ok().and_then(|e| e.measurement().interval()).unwrap();
        assert!(i.lower() <= 0.0 && 0.0 <= i.upper() && i.upper() < 0.1, "{i:?}");
    }
}

/// #644's pinion, the radiator bot's `ShapedSpur` written out: 16 teeth of module 0.8, its rack
/// shifted +0.3 m and drawn 0.15 mm thick, the blank's edges at its faces chamfered 0.4 mm at 45°
/// by two cones about the spindle, and one tooth space cut.  The rack tooth's corner loops back
/// across its flank's cut there (the generating rows' fold), so the space is the planar subtraction
/// class's: a prism of the swept region, its flanks splines extruded along the spindle.
fn chamfered() -> String {
    "\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical, coords, on_v, raised)
use std.sets
use std.motion (turns, slides)

m := 0.8mm
N := 16
phi := 20deg
R := m * N / 2
Rp := R + 0.3 * m
Rt := Rp + m
hw := pi * m / 4 + 0.075mm
reach := sqrt(Rt ^ 2 - (Rp - 1.25 * m) ^ 2) + hw + 1.5 * m * tan(phi)
window := reach / R * 1rad

in std.front {
  construction spindle := vertical line(std.origin, hint((0, 10)))
  length(10mm) spindle
}
in std.top {
  construction rack_line := line(hint((10, Rp)), hint((0, Rp)))
  rack_line.p1 coords(du: 10mm, dv: Rp) std.top
  rack_line.p2 on_v(d: Rp) std.top
  a := point hint((-hw - 1.5 * m * tan(phi), Rp + 1.5 * m))
  b := point hint((-hw + 1.25 * m * tan(phi), Rp - 1.25 * m))
  c := point hint((hw - 1.25 * m * tan(phi), Rp - 1.25 * m))
  d := point hint((hw + 1.5 * m * tan(phi), Rp + 1.5 * m))
  a coords(du: -hw - 1.5 * m * tan(phi), dv: Rp + 1.5 * m) std.top
  b coords(du: -hw + 1.25 * m * tan(phi), dv: Rp - 1.25 * m) std.top
  c coords(du: hw - 1.25 * m * tan(phi), dv: Rp - 1.25 * m) std.top
  d coords(du: hw + 1.5 * m * tan(phi), dv: Rp + 1.5 * m) std.top
  rack_tooth := face(a, b, c, d, -> close)
  tip := circle(center: std.top.origin) hint(r: Rt)
  radius(Rt) tip
  hole := circle(center: std.top.origin) hint(r: 4)
  radius(4.125mm) hole
  top_at := point hint((0, Rt - 0.4mm))
  top_at on_v(d: Rt - 0.4mm) std.top
  bottom_at := point hint((0, Rt + 5.35mm))
  bottom_at on_v(d: Rt + 5.35mm) std.top
}
tooth := solid(std.solids.Prism(rack_tooth, from: -1mm, to: 6.75mm))
blank_turn := frame
blank_turn turns(1) spindle
rack := frame
rack slides(2 * pi * R) rack_line
gear := solid(std.solids.Prism(face(tip, holes: hole), from: 0mm, to: 5.75mm))
top_q := point
top_q raised(d: 5.75mm, along: std.z) top_at
bottom_q := point
bottom_q raised(d: 5.75mm, along: std.z) bottom_at
top_cone := std.sets.ConeThrough(spindle, top_q, lean: -45deg)
bottom_cone := std.sets.ConeThrough(spindle, bottom_q, lean: 45deg)
bicone := { p | p in top_cone; p in bottom_cone }
chamfers := solid(bicone)
chamfers common gear
space := solid({ p | some t in (-window, window): p in tooth at(under: rack, seen_from: blank_turn) t })
space cut gear
".into()
}

/// **A flank's prism meets the tip and the chamfers in closed form** (#644): where the space's
/// extruded flanks meet the tip cylinder are lines along the spindle, and where they meet the
/// chamfers' cones each flank's spline carried onto the cone, a quintic of a few dozen poles.
/// Traced, each line took the flank's sharpest turn anywhere for its step — eight thousand steps,
/// fitted through a thousand — and the whole pinion's STEP grew sixfold.  The cut builds, checks,
/// and its mesh agrees with the field; no curve the file writes has more than 40 poles.
#[test]
fn a_flanks_prism_meets_the_tip_and_the_chamfers_in_closed_form() {
    use gcs_core::brep::geom::{Curve, Surface};
    use gcs_core::brep::topo::EdgeCurve;
    let (e, gear) = solved_body(&chamfered(), "gear");
    let admitted = admit_body(&e.sketch, gear, &Options::default()).unwrap_or_else(|f| panic!("{f}"));
    assert!(matches!(admitted.sweeps()[0].class, Class::Subtraction(_)), "{:?}", admitted.sweeps()[0].class);
    let exact = export::exact(&e.sketch, gear, None, None, &say())
        .unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    let solid = &exact.solid;
    solid.check(1e-6).unwrap();
    // each edge's two faces' surfaces
    let faces = |ei: usize| -> Vec<&Surface> {
        solid.faces().iter().filter(|f| f.loops.iter().flatten().any(|c| c.edge.index() == ei)).map(|f| &f.surface).collect()
    };
    // the tip's radius, and the root's: the rack tooth's own tip, level as it slides, sweeps a
    // circle's arc, laid as the cylinder it is (#880)
    let (tip, root) = (0.8 * 9.3, 0.8 * 7.05);
    let (mut lines, mut lifted) = ([0, 0], 0);
    for (ei, edge) in solid.edges().iter().enumerate() {
        let EdgeCurve::Curve(curve) = &edge.curve else { continue };
        let [a, b] = faces(ei)[..] else { continue };
        let mut kinds = [a.kind(), b.kind()];
        kinds.sort();
        if kinds == ["cylinder", "extrusion"] {
            assert!(matches!(curve, Curve::Line { .. }), "a flank meets the tip in {curve:?}");
            let Some(r) = [a, b].iter().find_map(|s| if let Surface::Cylinder(_, r) = s { Some(*r) } else { None }) else { unreachable!() };
            let which = [tip, root].iter().position(|x| (x - r).abs() < 1e-7).unwrap_or_else(|| panic!("a cylinder of radius {r}"));
            lines[which] += 1;
        }
        if kinds == ["cone", "extrusion"] {
            let Curve::BSpline(s) = curve else { panic!("a flank meets a chamfer in {curve:?}") };
            assert!(s.poles.len() <= 40, "{} poles", s.poles.len());
            for k in 0..=16 {
                let p = curve.point(edge.t[0] + (edge.t[1] - edge.t[0]) * k as f64 / 16.);
                assert!(a.implicit(p).abs() < 1e-7 && b.implicit(p).abs() < 1e-7, "{p:?}: {} {}", a.implicit(p), b.implicit(p));
            }
            lifted += 1;
        }
    }
    // a flank either side of the space, under the tip, at the root and under each chamfer
    assert_eq!((lines, lifted), ([2, 2], 4));
    let step = export::step(&exact, "gear", None, &say()).unwrap_or_else(|r| panic!("{}", r.message));
    let most = step.split("B_SPLINE_CURVE_WITH_KNOTS('',").skip(1)
        .map(|s| s.split_once(",(").unwrap().1.split_once(')').unwrap().0.split(',').count()).max().unwrap();
    assert!(most <= 40, "a curve of {most} poles");
    export::stl(&e.sketch, gear, &exact, None, &say()).unwrap_or_else(|r| panic!("the STL refused at {:?}: {}", r.stage, r.message));
}

/// A turned hub on the stem, its outline's corners (radius, height) given up the stem from its foot
/// to its top at 0, rolled a whole period and cut from the wheel.
fn hubbed(corners: &[[f64; 2]]) -> String {
    let n = corners.len();
    let mut s = String::from("in std.front {\n");
    for (i, [r, z]) in corners.iter().enumerate() {
        s += &format!("  h{i} := point hint(({r}, {z}))\n  h{i} coords(du: {r}mm, dv: {z}mm) std.front\n");
    }
    for i in 0..n { s += &format!("  j{i} := line(h{i}, h{})\n", (i + 1) % n); }
    s += "}\n";
    let sides: Vec<String> = (0..n).map(|i| format!("j{i}")).collect();
    s += &format!("star := solid(std.solids.Revolution(face({}), about: j{}))", sides.join(", "), n - 1);
    wheel(&s, PERIOD)
}

/// **A chamfer is cut as it leans, whatever it runs into** (#880): a hub of radius 12 on the stem,
/// chamfered at its foot or its top, its chamfer running into its straight side with no cap between
/// them. Over the period it leaves the wheel, at each height, the disc its own radius there clears,
/// so the wheel is discs and frusta. Split at the tool's caps alone, the slab had its section read
/// once, at its middle: the hub chamfered at its top was cut straight, 362 mm³ too much.
#[test]
fn a_chamfer_that_runs_into_a_straight_side_is_cut_as_it_leans() {
    let disc = |r: f64, h: f64| PI * r * r * h;
    let frustum = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    let foot = vec![[0., -7.], [11., -7.], [12., -5.], [12., 0.], [0., 0.]];
    let top = vec![[0., -10.], [12., -10.], [12., -4.], [11., -3.], [11., 0.], [0., 0.]];
    for (what, corners, want) in [("foot", foot, disc(40., 1.) + frustum(39., 38., 2.) + disc(38., 3.)),
                                  ("top", top, disc(38., 4.) + frustum(38., 39., 1.) + disc(39., 1.))] {
        let v = cut(&hubbed(&corners), None);
        assert!((v - want).abs() < 1e-6 * want, "chamfered at its {what}: {v} against {want}");
    }
}

/// **A hub that sweeps along the wheel's rim keeps the rim** (#880): the hub's foot, of radius 10
/// at the wheel's far face, reaches 40 from the wheel's axis, which is its rim.  Fitted, that circle
/// crossed the rim it runs along all round, and the wheel came out in 69 faces, or was refused.
/// Each slab's side is laid as the cone or cylinder it is: under one chamfer, under two, and with
/// none, the whole hub running along the rim.  That last rim is two bands of one cylinder, parted at the
/// hub's foot, for above it the wheel's side and the cutter's are flush.
#[test]
fn a_foot_that_sweeps_along_the_rim_keeps_it() {
    let disc = |r: f64, h: f64| PI * r * r * h;
    let frustum = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    // the wheel's two ends, its rim, and what else its side is made of
    let one = vec![[0., -7.], [10., -7.], [12., -5.], [12., 0.], [0., 0.]];
    let two = vec![[0., -7.], [10., -7.], [11.5, -6.5], [12., -5.5], [12., 0.], [0., 0.]];
    let none = vec![[0., -7.], [10., -7.], [10., 0.], [0., 0.]];
    for (what, corners, want, sides) in [
        ("one chamfer", one, disc(40., 1.) + frustum(40., 38., 2.) + disc(38., 3.), 3),
        ("two chamfers", two, disc(40., 1.) + frustum(40., 38.5, 0.5) + frustum(38.5, 38., 1.) + disc(38., 3.5), 4),
        ("no chamfer", none, disc(40., 6.), 2),
    ] {
        let (v, faces) = cut_faces(&hubbed(&corners), "wheel", None);
        assert!((v - want).abs() < 1e-9 * want, "{what}: {v} against {want}");
        assert_eq!(faces, 2 + sides, "{what}");
    }
}

/// `hubbed`, the wheel a 120 degree sector of itself, away from the stem at the start, cut over `roll`.
fn sectored(corners: &[[f64; 2]], roll: &str) -> String {
    let src = hubbed(corners);
    let drawn = "\
  sa := point hint((-70, 34.6))
  sa coords(du: -70mm, dv: 40mm * sin(60deg)) std.top
  sb := point hint((-70, -34.6))
  sb coords(du: -70mm, dv: -40mm * sin(60deg)) std.top
  l1 := line(wo, sa)
  ar := arc(center: wo, start: sa, end: sb) hint(r: 40)
  l2 := line(sb, wo)
  sect := face(l1, ar, l2)
";
    let rim = "  radius(40mm) rim\n";
    for held in ["(0deg, 540deg)", rim, "face(rim)"] { assert_eq!(src.matches(held).count(), 1, "{held}"); }
    src.replace("(0deg, 540deg)", roll).replace(rim, &format!("{rim}{drawn}")).replace("face(rim)", "sect")
}

/// **A leaning foot along a rim the blank trims keeps it** (#880): the hub of
/// `a_foot_that_sweeps_along_the_rim_keeps_it` clear of a sector of the wheel at both ends of its
/// roll.  The box about the blank cuts the foot's arcs at another angle at each height; each runs on
/// past the box to one angle, and the slab is the cone it is.  Fitted from cut to cut, it crossed the
/// rim it runs along and was refused.  The sector is a third of the wheel, and so is what is left.
#[test]
fn a_leaning_foot_along_a_trimmed_rim_keeps_it() {
    let disc = |r: f64, h: f64| PI * r * r * h;
    let frustum = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    let none: &[[f64; 2]] = &[[0., -7.], [10., -7.], [10., 0.], [0., 0.]];
    let one: &[[f64; 2]] = &[[0., -7.], [10., -7.], [12., -5.], [12., 0.], [0., 0.]];
    let two: &[[f64; 2]] = &[[0., -7.], [10., -7.], [11.5, -6.5], [12., -5.5], [12., 0.], [0., 0.]];
    // the faces: the top and the foot, the sector's two flat sides, the blank's rim, and the foot's sides
    for (what, corners, want, faces) in [
        ("no chamfer", none, disc(40., 6.), 6),
        ("one chamfer", one, disc(40., 1.) + frustum(40., 38., 2.) + disc(38., 3.), 7),
        ("two chamfers", two, disc(40., 1.) + frustum(40., 38.5, 0.5) + frustum(38.5, 38., 1.) + disc(38., 3.5), 8),
    ] {
        let (v, n) = cut_faces(&sectored(corners, "(90deg, 450deg)"), "wheel", None);
        assert!((v - want / 3.).abs() < 1e-9 * want, "{what}: {v} against {}", want / 3.);
        assert_eq!(n, faces, "{what}");
    }
}

/// **Two slabs the tool's side runs on through meet in one curve** (#880): a chamfer running twice as
/// far out as it rises, or further, was refused ("a plane's pieces do not close"), whatever its
/// size.  The cutters of the chamfer's slab and of the straight side's had each fitted the circle
/// they share, the two crossing all round within a few µm.  A chamfer into a chamfer shares one too.
/// (No foot here reaches the wheel's own rim, where a fitted circle crosses the true one.)
#[test]
fn a_shallow_chamfer_that_runs_into_a_side_is_cut() {
    let disc = |r: f64, h: f64| PI * r * r * h;
    let frustum = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
    // how far in the foot starts, and how far up the chamfer ends
    for [out, up] in [[1., 0.5], [0.5, 0.2], [1., 0.1], [0.1, 0.05], [1., 0.05]] {
        let v = cut(&hubbed(&[[0., -7.], [12. - out, -7.], [12., -7. + up], [12., 0.], [0., 0.]]), None);
        let want = disc(40., 1.) + frustum(38. + out, 38., up) + disc(38., 5. - up);
        assert!((v - want).abs() < 1e-6 * want, "{out} out over {up} up: {v} against {want}");
    }
    let v = cut(&hubbed(&[[0., -7.], [10.5, -7.], [11.5, -6.5], [12., -5.5], [12., 0.], [0., 0.]]), None);
    let want = disc(40., 1.) + frustum(39.5, 38.5, 0.5) + frustum(38.5, 38., 1.) + disc(38., 3.5);
    assert!((v - want).abs() < 1e-6 * want, "a chamfer into a chamfer: {v} against {want}");
}

/// **A point ending in the wheel reaches it** (#880): the tip is no cap, and the slab from the
/// wheel's face past it had its section read below the tip, where there is none, and the sweep
/// refused as reaching the blank nowhere (E0). Its region begins partway up the point, so it is the
/// drafted slab's shape that is refused.
#[test]
fn a_point_ending_in_the_wheel_is_refused_for_its_shape_not_its_reach() {
    let (e, w) = solved(&hubbed(&[[0., -5.], [12., -3.], [12., 0.], [0., 0.]]));
    match admit_body(&e.sketch, w, &Options::default()) {
        Err(Error::Refused(r)) => assert_eq!(r.condition, Condition::Slabs, "{r}"),
        other => panic!("{other:?}"),
    }
}

/// **A point under a cap is not lost** (#880): a hub whose point ends in the wheel, its tip at −5,
/// widens to 14 at the cap it steps in from at −3. The slab from the wheel's far face to that cap
/// had its section read below the tip, where there is none, and was left out: the hub was cut as if
/// it had no point, 278 mm³ too little. Its region begins partway up the point, so it is refused.
#[test]
fn a_point_under_a_cap_is_not_left_out() {
    let (e, w) = solved(&hubbed(&[[0., -5.], [14., -3.], [11., -3.], [11., 0.], [0., 0.]]));
    match admit_body(&e.sketch, w, &Options::default()) {
        Err(Error::Refused(r)) => assert_eq!(r.condition, Condition::Slabs, "{r}"),
        other => panic!("{other:?}"),
    }
}
