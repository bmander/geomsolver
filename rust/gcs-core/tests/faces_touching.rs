//! **Two faces of two solids claimed to touch** (#1895, §9.8): `claim ring.back touches
//! shaft.shoulder` holds where the two lie on one surface, face opposite ways and share area, says
//! how much, and is refuted anywhere else, saying how the two stand, how far apart and where.
//! Read off the exact faces as the bodies are finished, it is undecided where they cannot be.
//! (The kernel's reading of what two faces share, by itself, is its own suite's `bearing`.)

use crate::common::{read, read_solved as solved, refused};
use gcs_core::diagnose::{self, DiagnoseOptions, TouchVerdict};
use gcs_core::json::Json;
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;
use gcs_core::report;
use gcs_core::solid::touching::{How, Touch};
use std::f64::consts::{PI, TAU};

const USES: &str = "unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round)
";

/// The shaft and the ring of the issue, the ring's bore drawn from `v` up the axis.
fn seated(v: &str) -> String {
    format!("{USES}
in std.front {{
  shaft_ := step(u: 0mm, v: 0mm) (axis_ := line) -> step(u: 20mm) (end := line) ->
    step(v: 10mm) (flange := line) -> step(u: 12mm) (shoulder := line) ->
    step(v: 40mm) (journal := line) -> step(u: 0mm) (nose := line) -> close
  ring_ := step(u: 12.01mm, v: {v}) (bore := line) -> step(u: 25mm) (back := line) ->
    step(v: 20mm) (rim := line) -> step(u: 12.01mm) (front := line) -> close
}}
shaft := solid(std.solids.Revolution(face(shaft_), about: std.z))
ring := solid(std.solids.Revolution(face(ring_), about: std.z))
claim ring.back touches shaft.shoulder
")
}

/// A block `name` over `[u0, u1] × [v0, v1]` between two levels: `far` its bottom, `near` its top,
/// and its side at `u0` `{name}_l`.
fn slab(name: &str, [u0, v0]: [f64; 2], [u1, v1]: [f64; 2], [z0, z1]: [f64; 2]) -> String {
    format!("
in std.top {{
  {name}_ := step(u: {u0}mm, v: {v0}mm) ({name}_l := line) -> step(u: {u1}mm) ({name}_f := line) ->
    step(v: {v1}mm) ({name}_r := line) -> step(u: {u0}mm) ({name}_b := line) -> close
}}
{name} := solid(std.solids.Prism(face({name}_), from: {z0}mm, to: {z1}mm))
")
}

/// A block 40 × 30, its top at nought.
fn base() -> String { slab("base", [0., 0.], [40., 30.], [-10., 0.]) }

/// A band turned about the axis, between two radii and two levels: `{name}_bore` and
/// `{name}_wall` its rounds.
fn turned(name: &str, [r0, r1]: [f64; 2], [z0, z1]: [f64; 2]) -> String {
    format!("
in std.front {{
  {name}_ := step(u: {r0}mm, v: {z0}mm) ({name}_bore := line) ->
    step(u: {r1}mm) ({name}_low := line) ->
    step(v: {z1}mm) ({name}_wall := line) -> step(u: {r0}mm) ({name}_high := line) -> close
}}
{name} := solid(std.solids.Revolution(face({name}_), about: std.z))
")
}

fn verdicts(sk: &mut Sketch) -> Vec<TouchVerdict> {
    let solid_claims = true;
    let d = diagnose::diagnose(sk, DiagnoseOptions { solid_claims, ..Default::default() });
    d.face_touches
}

fn judged(doc: &str) -> (Elaborated, Sketch, Vec<TouchVerdict>) {
    let (e, mut sk) = solved(doc);
    let v = verdicts(&mut sk);
    (e, sk, v)
}

fn one(doc: &str) -> TouchVerdict {
    let (.., mut v) = judged(doc);
    assert_eq!(v.len(), 1);
    v.remove(0)
}

/// `claim {what}` said of `parts`.
fn claimed(parts: &[String], what: &str) -> TouchVerdict {
    one(&format!("{USES}{}claim {what}\n", parts.concat()))
}

fn line(v: &TouchVerdict) -> String { report::touch_text(gcs_core::units::Units::default(), v) }

#[track_caller]
fn over(v: &TouchVerdict, want: f64) {
    let Ok(Touch::Over { area, within, whole: true }) = v.read else { panic!("{}", line(v)) };
    assert_eq!(v.holds(), Some(true));
    assert!((area - want).abs() <= within && within < 1e-6 * want, "{area} ± {within}, not {want}");
}

#[track_caller]
fn off(v: &TouchVerdict, how: How, by: f64) -> [[f64; 3]; 2] {
    let Ok(Touch::Off { how: h, gap, at }) = v.read else { panic!("{}", line(v)) };
    assert_eq!(v.holds(), Some(false));
    assert!(h == how && (gap - by).abs() < 1e-6, "{}", line(v));
    at
}

#[track_caller]
fn undecided(v: &TouchVerdict, needle: &str) {
    assert!(v.holds().is_none() && line(v).contains(" — undecided: ") && line(v).contains(needle),
            "{}", line(v));
}

/// **The issue's two documents**: the ring seated on the shoulder touches it over the annulus from
/// its bore to the shoulder's edge, and the ring a millimetre off it does not.
#[test]
fn a_seated_ring_touches_its_shoulder_and_one_a_millimetre_off_does_not() {
    let v = one(&seated("10mm"));
    over(&v, PI * (400.0 - 12.01 * 12.01));
    assert_eq!(line(&v), "claim ring.back touches shaft.shoulder — holds: over 803.493 mm^2, \
                          to within 1.4e-05 mm^2");
    let v = one(&seated("11mm"));
    let [p, q] = off(&v, How::Apart, 1.0);
    assert!((p[2] - 11.0).abs() < 1e-9 && (q[2] - 10.0).abs() < 1e-9, "{p:?} {q:?}");
    assert!(line(&v).contains(" — refuted: they stand 1 mm apart, nearest between ring.back at ")
            && line(&v).contains(" and shaft.shoulder at "), "{}", line(&v));
    // and sunk half a millimetre into it, which no clearance between the two alone tells of a face
    let v = one(&seated("9.5mm"));
    off(&v, How::Sunk, 0.5);
    assert!(line(&v).contains("sunk 0.5 mm past each other"), "{}", line(&v));
}

#[test]
fn faces_on_one_plane_that_share_no_area_are_refuted_and_said_so() {
    let at = |a, b| slab("top", a, b, [0., 10.]);
    let read = |top: String| claimed(&[base(), top], "base.near touches top.far");
    over(&read(at([5., 5.], [15., 15.])), 100.0);
    over(&read(at([30., 20.], [50., 50.])), 100.0);
    for (top, how, by, said) in [
        (at([43., 0.], [50., 30.]), How::Beside, 3.0, "on one surface side by side, 3 mm apart"),
        (at([40., 5.], [50., 35.]), How::Edge, 0.0, "share an edge and no area"),
        (at([40., 30.], [50., 35.]), How::Point, 0.0,
         "meet at a point and share no area, at (40, 30, 0)"),
    ] {
        let v = read(top);
        off(&v, how, by);
        assert!(line(&v).contains(said), "{}", line(&v));
    }
    // two tops on one plane, one part within the other: the same way out
    let v = claimed(&[base(), slab("pad", [5., 5.], [15., 15.], [-5., 0.])],
                    "base.near touches pad.near");
    off(&v, How::SameWay, 0.0);
    assert!(line(&v).contains("face the same way"), "{}", line(&v));
}

/// The faces are read as the bodies are finished: what a cut or a round took of one is not touched.
#[test]
fn a_face_is_read_past_what_is_cut_from_it_and_rounded_off_it() {
    let top = slab("top", [5., 5.], [15., 15.], [0., 10.]);
    let drill = "
in std.top {
  o := point
  fix((10, 10)) o
  rim := circle(o)
  radius(3mm) rim
}
drill := solid(std.solids.Through(face(rim)))
";
    let on = "base.near touches top.far";
    over(&claimed(&[base(), top.clone(), format!("{drill}drill cut base\n")], on),
         100.0 - 9.0 * PI);
    // of the body made of it, by its path there; and the block itself is whole
    let part = format!("{drill}part := solid(base)\ndrill cut part\n");
    over(&claimed(&[base(), top.clone(), part.clone()], "part.base.near touches top.far"),
         100.0 - 9.0 * PI);
    // in two pieces, a slot across it, by its name and by the set of its faces that face that way
    let slot = slab("slot", [8., -1.], [12., 31.], [-3., 1.]) + "slot cut base\n";
    over(&claimed(&[base(), top.clone(), slot.clone()], on), 60.0);
    let set = "ups := { a | a in base.faces; a perpendicular std.z }\n".to_string();
    over(&claimed(&[base(), top.clone(), slot, set], "ups touches top.far"), 60.0);
    // rounded along an edge the other stands over
    let over_edge = slab("top", [-5., 5.], [10., 15.], [0., 10.]);
    let round = "base.near round(r: 2mm) base.base_l\n".to_string();
    over(&claimed(&[base(), over_edge.clone()], on), 100.0);
    over(&claimed(&[base(), over_edge, round], on), 80.0);
    // and one a cut left nothing of
    let all = slab("all", [-5., -5.], [45., 35.], [-3., 1.]) + "all cut base\n";
    undecided(&claimed(&[base(), top, all], on), "there is no `base.near` left");
}

/// **The claim is of the two faces and of nothing else**: the parts may share material elsewhere,
/// which `clear` says and this does not.
#[test]
fn parts_that_overlap_elsewhere_still_touch_where_they_do() {
    let leg = slab("leg", [8., 8.], [10., 10.], [-5., 1.]) + "leg union top\n";
    let parts = [base(), slab("top", [5., 5.], [15., 15.], [0., 10.]), leg];
    over(&claimed(&parts, "base.near touches top.far"), 96.0);
    let (_, mut sk) = solved(&format!("{USES}{}claim base clear(0mm) top\n", parts.concat()));
    let solid_claims = true;
    let d = diagnose::diagnose(&mut sk, DiagnoseOptions { solid_claims, ..Default::default() });
    assert_eq!(d.solid_claims[0].holds(), Some(false));
}

const BLOCK: &str = "
component Block(w: Length) gives (body: solid, on: group) {
  in std.top {
    s := step(u: 0mm, v: 0mm) (left := line) -> step(u: w) (front := line) ->
      step(v: 20mm) (right := line) -> step(u: 0mm) (back := line) -> close
  }
  body := solid(std.solids.Prism(face(s), from: 0mm, to: 10mm))
  on := {near: body.near, far: body.far, left: body.left, right: body.right}
}
";

/// `name`, a block `w` wide in a frame of its own at `at`, its x along `x`.
fn stood(name: &str, w: f64, at: [f64; 3], x: [i32; 3], mirrored: &str) -> String {
    let ([a, b, c], [i, j, k]) = (at, x);
    format!("in ({name}f := frame) {{ {name} := Block(w: {w}mm){mirrored} }}
fix(dir == ({i}, {j}, {k})) {name}f.u
fix(dir == (0, 1, 0)) {name}f.v
fix(origin == ({a}, {b}, {c})) {name}f
")
}

#[test]
fn a_placed_and_a_mirrored_copy_are_read_where_they_stand() {
    let p = stood("p", 30.0, [0.0; 3], [1, 0, 0], "");
    let q = |at, x, m| [BLOCK.to_string(), p.clone(), stood("q", 30.0, at, x, m)];
    let on = "p.on.near touches q.on.far";
    over(&claimed(&q([10., 5., 10.], [1, 0, 0], ""), on), 300.0);
    // the mirrored one stands over x from −20 to 10
    over(&claimed(&q([10., 5., 10.], [1, 0, 0], " mirrored(side)"), on), 150.0);
    // turned over, its top is down
    over(&claimed(&q([20., 5., 20.], [-1, 0, 0], ""), "p.on.near touches q.on.near"), 300.0);
    // side to side, and as far off as they are placed
    over(&claimed(&q([30., 5., 2.], [1, 0, 0], ""), "p.on.right touches q.on.left"), 120.0);
    off(&claimed(&q([30.5, 5., 2.], [1, 0, 0], ""), "p.on.right touches q.on.left"),
        How::Apart, 0.5);
    // a copy read at an instant of a turn
    let arm = slab("arm", [5., 0.], [40., 10.], [0., 10.]);
    let turn = "turned := arm at(under: std.z) 90deg\n".to_string();
    let v = claimed(&[arm, turn], "arm.arm_l touches turned.arm_f");
    assert_eq!(v.holds(), Some(false), "{}", line(&v));
    let arm = slab("arm", [0., 0.], [40., 10.], [0., 10.]);
    let turn = "turned := arm at(under: std.z) 90deg\n".to_string();
    over(&claimed(&[arm, turn], "arm.arm_l touches turned.arm_f"), 100.0);
}

#[test]
fn a_pin_in_its_bore_a_cone_in_its_seat_and_a_ball_on_its_washer() {
    let pin = turned("pin", [0., 12.], [10., 50.]);
    let bush = |r: f64, z: f64| turned("bush", [r, 20.], [0., z]);
    let on = "pin.pin_wall touches bush.bush_bore";
    over(&claimed(&[pin.clone(), bush(12.0, 30.)], on), TAU * 12.0 * 20.0);
    off(&claimed(&[pin.clone(), bush(12.01, 30.)], on), How::Apart, 0.01);
    off(&claimed(&[pin.clone(), bush(11.99, 30.)], on), How::Sunk, 0.01);
    off(&claimed(&[pin.clone(), bush(12.0, 10.)], on), How::Edge, 0.0);
    off(&claimed(&[pin, bush(12.0, 7.)], on), How::Beside, 3.0);
    // a head of a right angle in a countersink of one, lifted, and one of another taper
    let sunk = |u: f64, up: f64| format!("
in std.front {{
  plate_ := step(u: 4mm, v: 0mm) (hole := line) -> step(u: 30mm) (under := line) ->
    step(v: 10mm) (rim := line) -> step(u: 12mm) (over := line) ->
    step(u: 4mm, v: 2mm) (sink := line) -> close
  head_ := step(u: 0mm, v: {}mm) (mid := line) -> step(u: 6mm) (tip := line) ->
    step(u: {u}mm, v: {}mm) (taper := line) -> step(u: 0mm) (cap := line) -> close
}}
plate := solid(std.solids.Revolution(face(plate_), about: std.z))
head := solid(std.solids.Revolution(face(head_), about: std.z))
", 4.0 + up, 8.0 + up);
    let on = "head.taper touches plate.sink";
    over(&claimed(&[sunk(10.0, 0.0)], on), PI * 64.0 * 2f64.sqrt());
    off(&claimed(&[sunk(10.0, 1.0)], on), How::Apart, 0.5f64.sqrt());
    let v = claimed(&[sunk(9.0, 0.0)], on);
    assert!(line(&v).contains("lie on two surfaces, 8.13° between them there"), "{}", line(&v));
    // a ball of ten in a seat of it from 4 to 7 out
    let ball = "
in std.front {
  c := point
  s := point
  n := point
  fix((0, 20)) c
  fix((0, 10)) s
  fix((0, 30)) n
  (rim := arc(center: c, start: s, end: n)) -> (ax := line(n, s)) -> close
}
ball := solid(std.solids.Revolution(face(rim, ax), about: std.z))
".to_string();
    let seat = turned("washer", [4., 7.], [5., 25.]) + "ball cut washer\n";
    over(&claimed(&[ball, seat], "ball.rim touches washer.ball.rim"),
         TAU * 10.0 * (84f64.sqrt() - 51f64.sqrt()));
}

/// Two surfaces are one to what a solve leaves between two faces, as the interference of an
/// assembly reads contact — a part of the parts' size, whatever they measure — and no further.
#[test]
fn two_surfaces_are_one_to_the_film_that_is_contact() {
    for k in [0.01, 1.0, 100.0] {
        let size = k * 2600f64.sqrt();
        let read = |film: f64| claimed(&[
            slab("base", [0., 0.], [40. * k, 30. * k], [-10. * k, 0.]),
            slab("top", [5. * k, 5. * k], [15. * k, 15. * k], [film * size, 5. * k]),
        ], "base.near touches top.far");
        for film in [0.0, 1e-10, 5e-7, -5e-7] {
            let v = read(film);
            let Ok(Touch::Over { area, within, .. }) = v.read else {
                panic!("{k} {film} {}", line(&v))
            };
            assert!((area - 100.0 * k * k).abs() <= within, "{k} {film}: {area} ± {within}");
        }
        for film in [2e-6, -2e-6, 1e-4] {
            assert_eq!(read(film).holds(), Some(false), "{k} {film}");
        }
    }
}

/// The band of a spline over `x` from 0 to 20 and the line past it at `far`, swept between two levels:
/// `{name}_w` its wall, a spline of one middle pole `by` off.
fn waved(name: &str, far: f64, by: f64, [z0, z1]: [f64; 2]) -> String {
    let n = name;
    let pts = [("p", 0.0, 0.0), ("q", 6.0, 3.0), ("r", 14.0, by - 2.0), ("s", 20.0, 0.0), ("t", 20.0, far), ("v", 0.0, far)];
    let mut doc = "in std.top {\n".to_string();
    for (k, x, y) in pts {
        doc += &format!("  {n}{k} := point\n  fix(({x:?}, {y:?})) {n}{k}\n");
    }
    doc + &format!("  {n}_w := spline({n}p, {n}q, {n}r, {n}s)\n  {n}_e := line({n}s, {n}t)\n  \
        {n}_f := line({n}t, {n}v)\n  {n}_g := line({n}v, {n}p)\n}}\n\
        {n} := solid(std.solids.Prism(face({n}_w, {n}_e, {n}_f, {n}_g), from: {z0:?}mm, to: {z1:?}mm))\n")
}

/// The length of `waved`'s wall, by its rate.
fn wall(by: f64) -> f64 {
    let rate = |t: f64, [a, b, c, d]: [f64; 4]| {
        3.0 * ((1.0 - t).powi(2) * (b - a) + 2.0 * t * (1.0 - t) * (c - b) + t * t * (d - c))
    };
    let n = 20000;
    (0..n).map(|k| {
        let t = (f64::from(k) + 0.5) / f64::from(n);
        rate(t, [0.0, 6.0, 14.0, 20.0]).hypot(rate(t, [0.0, 3.0, by - 2.0, 0.0]))
    }).sum::<f64>() / f64::from(n)
}

/// **A ring bears in its groove, and a spline's wall on another of it** (#1956), over the area they
/// share; neither was measured.  A wall of another curve is not one it touches, and one a hair off it
/// is said to be neither.
#[test]
fn rings_and_swept_walls_touch_over_what_they_share() {
    let hoop = |z: f64| format!("
in std.front {{
  c := point
  fix((20, {z:?})) c
  round_ := circle(c)
  radius(5mm) round_
}}
hoop := solid(std.solids.Revolution(face(round_), about: std.z))
");
    let on = "hoop.round_ touches bed.hoop.round_";
    let groove = turned("bed", [10., 30.], [-10., 0.]) + &hoop(0.0) + "hoop cut bed\n";
    over(&claimed(&[groove], on), 2.0 * PI * PI * 20.0 * 5.0);
    let on = "low.low_w touches high.high_w";
    let low = || waved("low", -8.0, 0.0, [-12.0, 12.0]);
    over(&claimed(&[low(), waved("high", 8.0, 0.0, [-6.0, 5.0])], on), 11.0 * wall(0.0));
    let apart = claimed(&[low(), waved("high", 8.0, 0.0, [14.0, 20.0])], on);
    assert_eq!(apart.holds(), Some(false), "{}", line(&apart));
    undecided(&claimed(&[low(), waved("high", 8.0, 1e-4, [-6.0, 5.0])], on),
              "neither known to be one surface");
}

#[test]
fn what_cannot_be_read_is_undecided() {
    // a drawing standing at no solution of it
    let (_, mut sk) = solved(&seated("10mm"));
    sk.params.iter_mut().find(|p| !p.fixed).expect("a free parameter").value += 1.0;
    undecided(&verdicts(&mut sk)[0], "current pose");
}

#[test]
fn what_touches_nothing_is_refused_at_the_operand() {
    let doc = |more: &str| format!("{USES}{}{}{more}\n", base(),
                                   slab("top", [5., 5.], [15., 15.], [0., 10.]));
    for (said, needle, at) in [
        ("claim base touches top.far", "`base` is a solid: name the face of it", "base"),
        ("claim base.near touches top", "`top` is a solid", "top"),
        ("claim base.near touches top.lid", "`top.lid` names no face", "top.lid"),
        ("claim base.near touches base.far", "are faces of one solid",
         "claim base.near touches base.far"),
        ("claim base.near touches base_f", "`base_f` is a line", "base_f"),
        ("claim base.near touches(2mm) top.far", "takes nothing in parentheses",
         "claim base.near touches(2mm) top.far"),
    ] {
        refused(&doc(said), "E040", needle, at);
    }
    refused(&doc("param t: Angle over (0deg, 90deg)\n\
                  claim every t in (0deg, 90deg): base.near touches top.far"),
            "E040", "one face touching another is neither", "base.near touches top.far");
}

/// A claim whether or not it says so, which moves nothing and is judged with the others: in the
/// report, in its JSON, and by a page's judge, a step to each.
#[test]
fn it_is_judged_and_reported_with_the_claims_about_solids() {
    let plain = seated("11mm").replace("claim ring", "ring");
    let (_, mut sk) = solved(&plain);
    let free = |doc: &str| read(doc).sketch.constraints.len();
    assert_eq!(free(&plain), free(&plain.replace("ring.back touches shaft.shoulder\n", "")));
    let units = sk.units;
    let v = verdicts(&mut sk);
    let j = report::touch_json(units, &v[0]);
    let Some(Json::Str(verdict)) = j.get("verdict") else { panic!("{j:?}") };
    assert_eq!(verdict, "refuted");
    assert!(matches!(j.get("measured"), Some(Json::Num(x)) if (x - 1.0).abs() < 1e-9), "{j:?}");
    let (e, sk) = solved(&(seated("10mm") + "claim ring clear(1mm) shaft\n"));
    let mut judge = gcs_core::program::ClaimsJudge::new(sk.clone(), e.map.clone(), Vec::new());
    let mut steps = 1;
    while !judge.step() { steps += 1; }
    assert_eq!((steps, judge.progress().claims), (2, 2));
    let Json::Arr(said) = judge.verdicts_json() else { panic!() };
    assert!(said.iter().any(|v| matches!(v.get("line"), Some(Json::Str(l)) if l.contains("touches")
        && l.contains(" — holds: over "))), "{said:?}");
    assert_eq!(report::solid_claims_unjudged_texts(&sk).len(), 1);
    assert!(report::solid_claims_unjudged_texts(&sk)[0].starts_with("2 claims about solids"));
}
