//! **Generation by motion, in the plane** (issue #61, proposal 2): a profile *cut* by a tool as
//! the tool and the blank move together is the envelope of the tool, and in the plane the
//! envelope condition `n · v = 0` is a statement about geometry, not a derivative.  Every
//! relative velocity of two bodies in the plane is a turn about their instant centre, so the
//! tool's normal at the point it is cutting passes through that centre (the law of gearing,
//! Willis): the cut point is where the normal from the instant centre meets the tool.
//!
//! So a generated profile is a **trace** — a component whose statements place the tool at roll
//! `u` and the cut point on it with its normal through the instant centre — and every contact
//! a trace takes, a generated profile takes: a point on it, a line tangent to it, a circle
//! osculating it (its curvature is the block's own `C''`, `locus::higher_orders`).  Nothing here
//! is a new construct; the gear's frame is the one the trace is written in.
//!
//! The rack and pinion: in the gear's frame the rack's pitch line rolls without slipping on the
//! pitch circle, and the instant centre is the pitch point where they touch.  A straight rack
//! flank inclined at the pressure angle `α` cuts the involute of the base circle `rp·cos α` —
//! checked here against that closed form, which the document never states.

use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts};

use crate::common::build;

/// The rack's flank, carried round the pitch circle `pitch` by the roll `u` (a bearing from the
/// datum, in degrees): `P` is the pitch point, the instant centre; `tl` the rack's pitch line,
/// tangent there; `T` the flank's foot on the pitch line, `s0` along it at no roll and rolled
/// back by the arc `rp·u`; `fl` the flank, at the pressure angle from the radius; and `p`, the
/// cut point, the foot of the normal from `P` on the flank.  The normal is a line of its own
/// length (`P` to `N`) so the block stays regular where the flank passes through `P`.
pub const RACK: &str = "\
use std
use std.solids
use std.motion (slides, spins, turns)
component RackFlank(pitch: circle, datum: line, alpha: Angle, s0: Length, u: Angle) \
    gives (p: point) {
  P := point hint((pitch.center.x + pitch.r * cos(u), pitch.center.y + pitch.r * sin(u)))
  Q := point hint((pitch.center.x + pitch.r * cos(u) - 10mm * sin(u), pitch.center.y + pitch.r * sin(u) + 10mm * cos(u)))
  T := point hint((pitch.center.x + pitch.r * cos(u) - (s0 - pitch.r * u / 1rad) * sin(u), pitch.center.y + pitch.r * sin(u) + (s0 - pitch.r * u / 1rad) * cos(u)))
  q := point hint((pitch.center.x + pitch.r * cos(u) - (s0 - pitch.r * u / 1rad) * sin(u) + 10mm * cos(u + alpha), pitch.center.y + pitch.r * sin(u) + (s0 - pitch.r * u / 1rad) * cos(u) + 10mm * sin(u + alpha)))
  N := point hint((pitch.center.x + pitch.r * cos(u) - 10mm * sin(u + alpha), pitch.center.y + pitch.r * sin(u) + 10mm * cos(u + alpha)))
  p := point hint((pitch.center.x + pitch.r * cos(u), pitch.center.y + pitch.r * sin(u)))
  rad := line(pitch.center, P)
  tl := line(P, Q)
  fl := line(T, q)
  nl := line(P, N)
  P in pitch                                  // the pitch point, on the pitch circle...
  datum angle(u) rad                          // ...at the roll
  P distance(10) Q
  rad perpendicular tl                        // the rack's pitch line, tangent there
  T in tl
  T distance(s0 - pitch.r * u / 1rad) rad // rolled without slipping
  T distance(10) q
  rad angle(alpha) fl                         // the flank, at the pressure angle
  P distance(10) N
  nl perpendicular fl                         // the normal from the instant centre...
  p in nl
  p in fl                                     // ...meets the flank where it cuts
}
in std.front {
o := point
x := point
datum := line(o, x)
pitch := circle(center: o) hint(r: 30)
radius(30) pitch
fix((0, 0)) o
fix((1, 0)) x
}
";

fn flank(src_tail: &str) -> Elaborated {
    build(&format!("{RACK}flank := trace(RackFlank(pitch, datum, alpha: 20, s0: 5).p over u in (-25, 25))\n{src_tail}"))
}

/// **A straight rack cuts an involute.**  At every roll the line from the instant centre to the
/// cut point is tangent to the base circle `rp·cos α` — which is what an involute's normal is —
/// and the cut point's tangent is square to that line.
#[test]
fn a_rack_cuts_the_involute_of_its_base_circle() {
    let e = flank("");
    let rb = 30.0 * 20f64.to_radians().cos();
    for k in 0..=10 {
        let u = -25.0 + 5.0 * k as f64;
        let (px, py) = e.sketch.curve_point(0, u);
        let (cx, cy) = (30.0 * u.to_radians().cos(), 30.0 * u.to_radians().sin());
        // the normal through the pitch point, its distance from the centre
        let (nx, ny) = (px - cx, py - cy);
        let len = nx.hypot(ny);
        if len < 1e-6 {
            continue; // the cut point is the pitch point: the normal has no direction here
        }
        let off = (cx * ny - cy * nx).abs() / len;
        assert!((off - rb).abs() < 1e-9, "at roll {u}: the line of action is {off} from the centre, not {rb}");
        // and the profile there runs square to it
        let (tx, ty) = tangent(&e, 0, u);
        assert!((tx * nx + ty * ny).abs() < 1e-6 * len * tx.hypot(ty), "at roll {u}: tangent not square");
    }
}

/// **A generated profile takes every contact a trace takes.**  A circle osculating the cut
/// flank solves onto the involute's centre of curvature — the point where the line of action
/// touches the base circle — and its radius is the length of that line: the base-circle
/// construction, which nothing in the document states.
#[test]
fn a_circle_osculates_the_cut_flank() {
    let mut e = flank(
        "\
in std.front {
k := point hint((25, 5))
osc := circle(center: k) hint(r: 8)
flank curvature osc hint(t: 10)
o distance(26, along: u) k
}
",
    );
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let rb = 30.0 * 20f64.to_radians().cos();
    let k = e.sketch.point_xy(e.map.ent_named("k").unwrap().i());
    let osc = e.map.ent_named("osc").unwrap();
    let rho = e.sketch.params[e.sketch.circles[osc.i()].radius as usize].value;
    // the centre of curvature is on the base circle...
    assert!((k.0.hypot(k.1) - rb).abs() < 1e-6, "centre {k:?} is {} from o, not {rb}", k.0.hypot(k.1));
    // ...and the radius is the involute's: the distance along the tangent from where the
    // curve point's normal touches the base circle, `sqrt(|p|² − rb²)`
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let u = e.sketch.params[c.aux_params()[0] as usize].value;
    let (px, py) = e.sketch.curve_point(0, u);
    let want = (px * px + py * py - rb * rb).sqrt();
    assert!((rho - want).abs() < 1e-6, "radius {rho}, the involute's {want}");
}

/// The rack's tip round, carried round the pitch circle as the flank is: `C` its centre, `ht`
/// below the pitch line (toward the gear's centre) and `st` along it, rolled back by `rp·u`; and
/// `p` the cut point — on the round where the normal from the instant centre `P` meets it, which
/// for a circle is the line from `P` through its centre.  The fillet this cuts is the envelope of
/// the tip round, the trochoid's offset, which has no closed form worth writing.
pub const TIP: &str = "\
component RackTip(pitch: circle, datum: line, st: Length, ht: Length, rf: Length, u: Angle) \
    gives (p: point) {
  P := point hint((pitch.center.x + pitch.r * cos(u), pitch.center.y + pitch.r * sin(u)))
  Q := point hint(x: pitch.center.x + pitch.r * cos(u) - 10mm * sin(u), \
                  y: pitch.center.y + pitch.r * sin(u) + 10mm * cos(u))
  C := point hint(x: pitch.center.x + (pitch.r - ht) * cos(u) - (st - pitch.r * u / 1rad) * sin(u), \
                  y: pitch.center.y + (pitch.r - ht) * sin(u) + (st - pitch.r * u / 1rad) * cos(u))
  p := point hint(x: pitch.center.x + (pitch.r - ht - rf) * cos(u) - (st - pitch.r * u / 1rad) * sin(u), \
                  y: pitch.center.y + (pitch.r - ht - rf) * sin(u) + (st - pitch.r * u / 1rad) * cos(u))
  rad := line(pitch.center, P)
  tl := line(P, Q)
  round := circle(center: C) hint(r: rf)
  cut := line(P, C)
  P in pitch
  datum angle(u) rad
  P distance(10) Q
  rad perpendicular tl
  C distance(st - pitch.r * u / 1rad) rad // along the pitch line, rolled without slipping
  C distance(ht) tl                           // and below it: the left of P to Q is the centre
  radius(rf) round
  p in round
  p in cut                                    // the normal from the instant centre
}
";

/// **The tip round cuts the fillet, and the fillet is its envelope.**  At every roll the cut
/// curve touches the tool where they meet: it runs square to the round's radius there.  That is
/// what an envelope is, and the block states only that the normal passes through the instant
/// centre — the law of gearing is the theorem connecting the two.
#[test]
fn the_tip_round_cuts_a_fillet_tangent_to_it() {
    let e = build(&format!(
        "{RACK}{TIP}fillet := trace(RackTip(pitch, datum, st: 9, ht: 7.5, rf: 1.5).p over u in (-30, 30))\n"
    ));
    let i = e.sketch.curves.len() - 1;
    for k in 0..=12 {
        let u = -30.0 + 5.0 * k as f64;
        let ur = u.to_radians();
        // the round's centre at this roll, worked out here from the rack's own numbers
        let (along, depth) = (9.0 - 30.0 * ur, 30.0 - 7.5);
        let c = (depth * ur.cos() - along * ur.sin(), depth * ur.sin() + along * ur.cos());
        let p = e.sketch.curve_point(i, u);
        let (rx, ry) = (p.0 - c.0, p.1 - c.1);
        assert!((rx.hypot(ry) - 1.5).abs() < 1e-9, "at roll {u}: the cut point is off the round");
        let (tx, ty) = tangent(&e, i, u);
        assert!(
            (tx * rx + ty * ry).abs() < 1e-6 * tx.hypot(ty) * 1.5,
            "at roll {u}: the fillet crosses the round instead of touching it"
        );
    }
}

/* -- the construct: `envelope(tool, under: motion)` in the plane (§6.15.1) ------------------- */

/// A rack and a blank as frames (over `RACK`'s `o`): the blank turns about `o`, the rack slides
/// along a line through the pitch point at the pitch circle's speed (`2π·30` a turn), and the rack
/// as the blank sees it is read `under: rack, seen_from: blank`.  The flank is drawn where it
/// stands at roll 0: through `(30, 5)` on the pitch line, at 20° from the radius.
const RACK_MOTION: &str = "\
in std.front {
rk0 := point hint((30, 0))
rk1 := point hint((30, 10))
fix((30, 0)) rk0
fix((30, 10)) rk1
slide := line(rk0, rk1)
}
blank := frame
blank spins(1) o
rack := frame
rack slides(2 * pi * 30) slide
in std.front {
f0 := point hint((30, 5))
f1 := point hint((40, 8))
flank := line(f0, f1)
fix((30, 5)) f0
fix((39.396926207859084, 8.420201433256687)) f1
}
";

/// **The construct is the trace.**  `envelope(flank over t in (a, b), under: rack, seen_from:
/// blank)` — a straight flank carried by the rack seen from the blank — is the curve `RackFlank`
/// states by hand: point for point, at the roll the blank has turned by, the same cut.  (The
/// trace's roll is the pitch point's bearing in the blank, which runs the other way: `u = −t`.)
#[test]
fn an_envelope_of_a_rack_flank_is_the_traced_cut() {
    let src = format!(
        "{RACK}{RACK_MOTION}cut := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)\n\
         traced := trace(RackFlank(pitch, datum, alpha: 20, s0: 5).p over u in (-25, 25))\n"
    );
    let e = build(&src);
    let cut = e.map.ent_named("cut").unwrap();
    let traced = e.map.ent_named("traced").unwrap();
    assert_eq!(cut.kind, gcs_core::model::EntKind::Curve);
    for k in 0..=10 {
        let t = -25.0 + 5.0 * k as f64;
        let a = e.sketch.curve_point(cut.i(), t);
        let b = e.sketch.curve_point(traced.i(), -t);
        assert!((a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9, "at roll {t}: {a:?} against {b:?}");
    }
}

/// **An envelope takes every contact a curve takes**, exact in its residual: a circle solves onto
/// the cut flank's osculating circle — centre on the base circle, radius the involute's — with
/// the Jacobian (gradients along the columns by difference) good enough to reach it.
#[test]
fn a_circle_osculates_an_envelope() {
    let mut e = build(&format!(
        "{RACK}{RACK_MOTION}cut := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)\n\
         in std.front {{\nk := point hint((25, -5))\nosc := circle(center: k) hint(r: 8)\n}}\n\
         cut curvature osc hint(t: -10)\no distance(26, along: u) k\n"
    ));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let rb = 30.0 * 20f64.to_radians().cos();
    let k = e.sketch.point_xy(e.map.ent_named("k").unwrap().i());
    let osc = e.map.ent_named("osc").unwrap();
    let rho = e.sketch.params[e.sketch.circles[osc.i()].radius as usize].value;
    assert!((k.0.hypot(k.1) - rb).abs() < 1e-6, "centre {k:?} is {} from o, not {rb}", k.0.hypot(k.1));
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let t = e.sketch.params[c.aux_params()[0] as usize].value;
    let cut = e.map.ent_named("cut").unwrap();
    let (px, py) = e.sketch.curve_point(cut.i(), t);
    let want = (px * px + py * py - rb * rb).sqrt();
    assert!((rho - want).abs() < 1e-6, "radius {rho}, the involute's {want}");
}

/// **The tool is a column of what it cuts.**  The flank's angle is left to the solve — its far
/// end free to swing round its foot — and a point the cut must pass through decides it: the
/// flank solves to the pressure angle whose involute reaches that point, and the line of action
/// is then tangent to that angle's base circle.
#[test]
fn a_contact_on_the_cut_solves_the_tool() {
    let src = format!("{RACK}{RACK_MOTION}")
        .replace("fix((39.396926207859084, 8.420201433256687)) f1\n", "f0 distance(10) f1\n")
        + "\
cut := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)
in std.front {
g := point hint((31, -3))
fix((31.5, -3)) g
g in cut hint(t: 5)
}
";
    let mut e = build(&src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let at = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i());
    let (f0, f1) = (at("f0"), at("f1"));
    let alpha = (f1.1 - f0.1).atan2(f1.0 - f0.0);
    // the cut point at the contact: its normal through the pitch point touches rp·cos α
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let t = e.sketch.params[c.aux_params()[0] as usize].value;
    let (px, py) = e.sketch.curve_point(e.map.ent_named("cut").unwrap().i(), t);
    assert!((px - 31.5).abs() < 1e-6 && (py + 3.0).abs() < 1e-6);
    let tr = (-t).to_radians();
    let (cx, cy) = (30.0 * tr.cos(), 30.0 * tr.sin());
    let (nx, ny) = (px - cx, py - cy);
    let off = (cx * ny - cy * nx).abs() / nx.hypot(ny);
    // the flank is a line: which way its far end swung does not matter, only its slope
    assert!((off - 30.0 * alpha.cos().abs()).abs() < 1e-6, "line of action {off}, rp·cos α {}", 30.0 * alpha.cos());
    assert!((alpha.cos().abs() - 20f64.to_radians().cos()).abs() > 1e-3, "the flank moved off 20°");
}

/// **A roller cuts its cam.**  A roller of radius 4 on a follower sliding out along a line
/// through the cam's centre at 20 a turn, the cam turning under it: in the cam's frame the
/// roller's centre runs on an Archimedean spiral, and the cam profile — the envelope of the
/// roller, its near side — stays exactly the roller's radius from that spiral, touching the
/// roller at every roll.
#[test]
fn a_roller_cuts_its_cam() {
    let src = "\
use std
use std.solids
use std.motion (slides, spins, turns)
in std.front {
o := point
fix((0, 0)) o
s0 := point hint((0, 0))
s1 := point hint((10, 0))
fix((0, 0)) s0
fix((10, 0)) s1
path := line(s0, s1)
}
cam := frame
cam spins(1) o
follower := frame
follower slides(20) path
in std.front {
rc := point hint((30, 0))
fix((30, 0)) rc
roller := circle(center: rc) hint(r: 4)
radius(4) roller
}
pitch := envelope(rc over t in (0deg, 270deg), under: follower, seen_from: cam)
profile := envelope(roller over t in (0deg, 270deg), under: follower, seen_from: cam, side: near)
";
    let e = build(src);
    let (pitch, profile) = (e.map.ent_named("pitch").unwrap(), e.map.ent_named("profile").unwrap());
    for k in 0..=9 {
        let t = 30.0 * k as f64;
        // the roller's centre, worked out here: out 30 + 20·t/360 along the path, turned back by t
        let rho = 30.0 + 20.0 * t / 360.0;
        let tr = (-t).to_radians();
        let c = (rho * tr.cos(), rho * tr.sin());
        let q = e.sketch.curve_point(pitch.i(), t);
        assert!((q.0 - c.0).abs() < 1e-9 && (q.1 - c.1).abs() < 1e-9, "pitch at {t}: {q:?} against {c:?}");
        let p = e.sketch.curve_point(profile.i(), t);
        let (rx, ry) = (p.0 - c.0, p.1 - c.1);
        assert!((rx.hypot(ry) - 4.0).abs() < 1e-9, "at {t}: the profile is {} from the roller", rx.hypot(ry));
        let (tx, ty) = tangent(&e, profile.i(), t);
        assert!((tx * rx + ty * ry).abs() < 1e-6 * tx.hypot(ty) * 4.0, "at {t}: not touching the roller");
        // the near side faces the cam's centre more than the roller's centre does
        assert!(p.0.hypot(p.1) < c.0.hypot(c.1), "at {t}: the far side");
    }
}

/// **A tooth cuts its conjugate.**  An involute flank of the pinion's base circle (a formula
/// curve) turning about `o1` meshes a gear turning about `o2` at the ratio of their pitch
/// radii: the envelope of the pinion's flank in the gear's frame is the involute of the gear's
/// base circle, so its normal at every roll is tangent to that circle.  The conjugate is
/// generated, not stated: no formula for the gear's tooth is in the document.
#[test]
fn a_tooth_cuts_its_conjugate() {
    // pitch radii 20 and 40, 20° pressure angle: base radii 20 cos 20° and 40 cos 20°
    let src = "\
use std
use std.solids
use std.motion (slides, spins, turns)
component Involute(c: circle, phase: Angle, u: Angle) gives (p: point) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u / 1rad * sin(u + phase)), y: c.center.y + c.r * (sin(u + phase) - u / 1rad * cos(u + phase)))
}
in std.front {
o1 := point hint((0, 0))
o2 := point hint((60, 0))
fix((0, 0)) o1
fix((60, 0)) o2
base1 := circle(center: o1) hint(r: 18.79385241571817)
radius(18.79385241571817) base1
}
flank := trace(Involute(base1, phase: -20).p over u in (0, 60))
pinion := frame
pinion spins(-2) o1
gear := frame
gear spins(1) o2
conj := envelope(flank over t in (-12deg, 12deg), under: pinion, seen_from: gear)
";
    let e = build(src);
    let conj = e.map.ent_named("conj").unwrap();
    let rb2 = 40.0 * 20f64.to_radians().cos();
    let mut checked = 0;
    for k in 0..=12 {
        let t = -12.0 + 2.0 * k as f64;
        let p = e.sketch.curve_point(conj.i(), t);
        if !(p.0.is_finite() && p.1.is_finite()) {
            continue;
        }
        let (tx, ty) = tangent(&e, conj.i(), t);
        // the normal through p, its distance from the gear's centre
        let (nx, ny) = (-ty, tx);
        let (wx, wy) = (60.0 - p.0, 0.0 - p.1);
        let off = (wx * ny - wy * nx).abs() / nx.hypot(ny);
        assert!((off - rb2).abs() < 1e-6, "at roll {t}: the conjugate's normal is {off} from o2, not {rb2}");
        checked += 1;
    }
    assert!(checked >= 10, "only {checked} rolls cut");
}

/// A planar envelope says what is wrong with it: a side that is neither word, a spatial rotation carrying a tool of the sheet.
#[test]
fn a_planar_envelope_refuses_what_it_cannot_cut() {
    let base = format!("{RACK}{RACK_MOTION}");
    for (tail, want) in [
        ("cut := envelope(flank over t in (0deg, 10deg), under: rack, seen_from: blank, side: left)",
         "`near` or `far`"),
        ("spin := frame\nspin turns(1) slide\n\
          cut := envelope(flank over t in (0deg, 10deg), under: spin)",
         "turns about a line in space"),
        ("cut := envelope(flank over t in (10deg, 0deg), under: rack, seen_from: blank)",
         "increasing"),
    ] {
        let (prog, errs) = crate::common::parse(&format!("{base}{tail}\n"));
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        let said: Vec<&String> = e.errors().map(|d| &d.message).collect();
        assert!(said.iter().any(|m| m.contains(want)), "{tail}: {said:?}");
    }
}

/// A line tangent to an envelope: the rack's cut flank.  A line pinned at a point on the
/// involute's tangent at roll −15 (read off the curve itself, then fixed) and free to swing
/// solves onto that tangent — square to the line of action.  The involute's cusp on the base
/// circle is the other answer, where `C' = 0` and every line through it is "tangent": the
/// contact must not end there.
#[test]
fn a_line_is_tangent_to_an_envelope() {
    let base = format!("{RACK}{RACK_MOTION}cut := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)\n");
    let probe = build(&base);
    let ci = probe.map.ent_named("cut").unwrap().i();
    let (p0, h) = (probe.sketch.curve_point(ci, -15.0), 1e-5);
    let (lo, hi) = (probe.sketch.curve_point(ci, -15.0 - h), probe.sketch.curve_point(ci, -15.0 + h));
    let (tx, ty) = (hi.0 - lo.0, hi.1 - lo.1);
    let n = tx.hypot(ty);
    let a = (p0.0 + 12.0 * tx / n, p0.1 + 12.0 * ty / n);
    let mut e = build(&format!(
        "{base}in std.front {{\na := point hint(({}, {}))\nb := point hint(({}, {}))\nl := line(a, b)\n\
         fix(({}, {})) a\na distance(30) b\ncut tangent l hint(t: -13)\n}}\n",
        a.0, a.1, a.0 - 25.0 * tx / n + 3.0, a.1 - 25.0 * ty / n - 3.0, a.0, a.1
    ));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let t = e.sketch.params[c.aux_params()[0] as usize].value;
    assert!((t + 15.0).abs() < 1e-6, "the contact is at roll {t}, not −15");
    let (px, py) = e.sketch.curve_point(e.map.ent_named("cut").unwrap().i(), t);
    let at = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i());
    let (a, b) = (at("a"), at("b"));
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    // on the line, and square to the normal through the pitch point
    assert!(((px - a.0) * dy - (py - a.1) * dx).abs() < 1e-6 * dx.hypot(dy));
    let tr = (-t).to_radians();
    let (nx, ny) = (px - 30.0 * tr.cos(), py - 30.0 * tr.sin());
    assert!((nx * dx + ny * dy).abs() < 1e-6 * dx.hypot(dy) * nx.hypot(ny));
}

/* -- step 4: what prior art cannot say in one sketch ------------------------------------- */

/// A pinion of pitch radius 20 cut by a rack, and the gear of pitch radius 30 it meshes with at
/// centre distance 50: the rack rolls on the pinion's pitch circle (`under: rack, seen_from:
/// pinion`), and the gear
/// turns the other way at 2/3 the pinion's rate.  `tooth` is the pinion's flank, generated; `mate`
/// is the gear's, generated *by the tooth* — the tooth is the tool.
const SPUR: &str = "\
use std
use std.solids
use std.motion (slides, spins, turns)
in std.front {
o1 := point
o2 := point hint((50, 0))
fix((0, 0)) o1
fix((50, 0)) o2
r0 := point hint((20, 0))
r1 := point hint((20, 10))
fix((20, 0)) r0
fix((20, 10)) r1
pitch_line := line(r0, r1)
}
pinion := frame
pinion spins(1) o1
gear := frame
gear spins(-2 / 3) o2
rack := frame
rack slides(2 * pi * 20) pitch_line
in std.front {
f0 := point hint((20, 2))
f1 := point hint((29, 5))
flank := line(f0, f1)
fix((20, 2)) f0
fix((29.396926207859083, 5.420201433256687)) f1
}
tooth := envelope(flank over t in (-40deg, 40deg), under: rack, seen_from: pinion)
mate := envelope(tooth over t in (-15deg, 15deg), under: pinion, seen_from: gear)
";

/// The radius of curvature of curve `i` at `t`, by differences of its points.
fn radius_of(e: &gcs_core::program::Elaborated, i: usize, t: f64) -> f64 {
    crate::common::radius_by_differences(|t| e.sketch.curve_point(i, t), t, 1e-3)
}

/// Curve `i`'s tangent at `t`, a central difference of its points: what a test measures a
/// cut's direction by, worked out here and never asked of the core.
fn tangent(e: &gcs_core::program::Elaborated, i: usize, t: f64) -> (f64, f64) {
    let h = 1e-4;
    let (a, b) = (e.sketch.curve_point(i, t - h), e.sketch.curve_point(i, t + h));
    (b.0 - a.0, b.1 - a.1)
}

/// **A rack-cut tooth cuts its mate.**  The mate is generated by the pinion's own generated
/// flank — no rack, no formula for it — and comes out the involute of the gear's base circle
/// (its normal tangent to `30 cos 20°` at every roll).  At roll 0 the two are drawn in mesh and
/// touch; there the radii of curvature of tooth and mate add up to the line of action between
/// the base circles, `(r₁ + r₂) sin α` — Euler–Savary for involutes, which the document never
/// states.
#[test]
fn a_rack_cut_tooth_cuts_its_mate() {
    let e = build(SPUR);
    let (tooth, mate) = (e.map.ent_named("tooth").unwrap().i(), e.map.ent_named("mate").unwrap().i());
    let rb2 = 30.0 * 20f64.to_radians().cos();
    for k in 0..=10 {
        let t = -15.0 + 3.0 * k as f64;
        let p = e.sketch.curve_point(mate, t);
        let (tx, ty) = tangent(&e, mate, t);
        let (nx, ny) = (-ty, tx);
        let (wx, wy) = (50.0 - p.0, -p.1);
        let off = (wx * ny - wy * nx).abs() / nx.hypot(ny);
        assert!((off - rb2).abs() < 1e-6, "at roll {t}: the mate's normal is {off} from o2, not {rb2}");
    }
    // in mesh at roll 0: the mate's point is on the tooth, and the tooth's tangent there is the mate's
    let c = e.sketch.curve_point(mate, 0.0);
    let s = (0..=4000)
        .map(|k| -40.0 + 80.0 * k as f64 / 4000.0)
        .min_by(|&a, &b| {
            let (p, q) = (e.sketch.curve_point(tooth, a), e.sketch.curve_point(tooth, b));
            (p.0 - c.0).hypot(p.1 - c.1).total_cmp(&(q.0 - c.0).hypot(q.1 - c.1))
        })
        .unwrap();
    let (mut lo, mut hi) = (s - 0.02, s + 0.02);
    for _ in 0..80 {
        let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        let d = |u: f64| { let p = e.sketch.curve_point(tooth, u); (p.0 - c.0).hypot(p.1 - c.1) };
        if d(m1) < d(m2) { hi = m2 } else { lo = m1 }
    }
    let s = (lo + hi) / 2.0;
    let p = e.sketch.curve_point(tooth, s);
    assert!((p.0 - c.0).hypot(p.1 - c.1) < 1e-7, "the tooth and its mate do not touch at roll 0");
    let sum = radius_of(&e, tooth, s) + radius_of(&e, mate, 0.0);
    let line_of_action = 50.0 * 20f64.to_radians().sin();
    assert!((sum - line_of_action).abs() < 1e-4, "ρ tooth + ρ mate = {sum}, the line of action {line_of_action}");
}

/// **A conjugate cam pair.**  Cam `a` — a lobe, an ellipse about its own off-centre point, as a
/// formula curve — turns about `o1`; cam `b` turns the other way about `o2` at the same rate, and
/// is generated by `a`.  At every roll the two, each turned by its own motion, touch: the same
/// point, the same tangent, and the common normal through the pitch point midway between the
/// centres (the law of gearing for a 1:1 pair).
#[test]
fn a_cam_cuts_its_conjugate_cam() {
    let src = "\
use std
use std.solids
use std.motion (slides, spins, turns)
component Lobe(c: point, a: Length, b: Length, u: Angle) gives (p: point) {
  p := point(x: c.x + a * cos(u), y: c.y + b * sin(u))
}
in std.front {
o1 := point
o2 := point hint((40, 0))
fix((0, 0)) o1
fix((40, 0)) o2
lc := point hint((3, 0))
fix((3, 0)) lc
}
lobe := trace(Lobe(lc, a: 14, b: 9).p over u in (0, 360))
cam_a := frame
cam_a spins(1) o1
cam_b := frame
cam_b spins(-1) o2
conj := envelope(lobe over t in (0deg, 360deg), under: cam_a, seen_from: cam_b)
";
    let e = build(src);
    let (lobe, conj) = (e.map.ent_named("lobe").unwrap().i(), e.map.ent_named("conj").unwrap().i());
    let turn = |(x, y): (f64, f64), (cx, cy): (f64, f64), a: f64| {
        let (s, c) = a.to_radians().sin_cos();
        (cx + c * (x - cx) - s * (y - cy), cy + s * (x - cx) + c * (y - cy))
    };
    for k in 0..12 {
        let t = 30.0 * k as f64 + 7.0;
        // b's point at roll t, turned by b's own motion into the fixed frame
        let q = turn(e.sketch.curve_point(conj, t), (40.0, 0.0), -t);
        let h = 1e-4;
        let (qa, qb) = (turn(e.sketch.curve_point(conj, t - h), (40.0, 0.0), -t),
                        turn(e.sketch.curve_point(conj, t + h), (40.0, 0.0), -t));
        // a turned by its motion: the nearest of its points to q
        let near = |u: f64| { let p = turn(e.sketch.curve_point(lobe, u), (0.0, 0.0), t); (p.0 - q.0).hypot(p.1 - q.1) };
        let mut best = (0..3600).map(|i| i as f64 / 10.0).min_by(|&a, &b| near(a).total_cmp(&near(b))).unwrap();
        let (mut lo, mut hi) = (best - 0.2, best + 0.2);
        for _ in 0..80 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if near(m1) < near(m2) { hi = m2 } else { lo = m1 }
        }
        best = (lo + hi) / 2.0;
        assert!(near(best) < 1e-7, "at roll {t}: the cams are {} apart", near(best));
        let (pa, pb) = (turn(e.sketch.curve_point(lobe, best - h), (0.0, 0.0), t),
                        turn(e.sketch.curve_point(lobe, best + h), (0.0, 0.0), t));
        let (ta, tb) = ((pb.0 - pa.0, pb.1 - pa.1), (qb.0 - qa.0, qb.1 - qa.1));
        // b's own sense of travel is its roll's, so the tangent may point either way: parallel
        let cross = (ta.0 * tb.1 - ta.1 * tb.0) / (ta.0.hypot(ta.1) * tb.0.hypot(tb.1));
        assert!(cross.abs() < 1e-5, "at roll {t}: the cams cross at {cross}");
        // the common normal through the pitch point (20, 0)
        let (nx, ny) = (-ta.1, ta.0);
        let off = ((20.0 - q.0) * ny - (0.0 - q.1) * nx).abs() / nx.hypot(ny);
        assert!(off < 1e-5, "at roll {t}: the normal misses the pitch point by {off}");
    }
}

/// **A curvature against a profile generated by a generated tool** is exact: the mate's `C''`
/// composes the tooth's own Taylor series (exact to the third, the tooth being cut by a line).
/// A circle osculating the mate solves onto the involute's centre of curvature — on the gear's
/// base circle, its radius the length along the line of action — and its radius agrees with
/// the mate's differences.
#[test]
fn a_circle_osculates_the_mate() {
    let mut e = build(&format!(
        "{SPUR}in std.front {{\nk := point hint((25, 8))\nosc := circle(center: k) hint(r: 10)\n}}\n\
         mate curvature(t == 2) osc\n"
    ));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let rb2 = 30.0 * 20f64.to_radians().cos();
    let k = e.sketch.point_xy(e.map.ent_named("k").unwrap().i());
    assert!(((k.0 - 50.0).hypot(k.1) - rb2).abs() < 1e-6, "centre {k:?} off the gear's base circle");
    let osc = e.map.ent_named("osc").unwrap();
    let rho = e.sketch.params[e.sketch.circles[osc.i()].radius as usize].value;
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let t = e.sketch.params[c.aux_params()[0] as usize].value;
    let mate = e.map.ent_named("mate").unwrap().i();
    let p = e.sketch.curve_point(mate, t);
    let want = ((p.0 - 50.0).powi(2) + p.1 * p.1 - rb2 * rb2).sqrt();
    assert!((rho - want).abs() < 1e-6, "radius {rho}, the involute's {want}");
    assert!((rho - radius_of(&e, mate, t)).abs() < 1e-4);
}

/// **`generation/spur_mesh.sv`**: the rack cuts the tooth, the tooth cuts its mate, the flank's foot is
/// the one freedom — and the claim that the mate's centre of curvature at the mesh lies on the
/// gear's base circle is judged a theorem.  Moved to another tooth thickness it still is.
#[test]
fn the_generated_spur_example_proves_its_claim() {
    let src = include_str!("../../examples/generation/spur_mesh.sv");
    for tail in ["", "fix(y == 1.5) f0\n"] {
        let mut e = build(&format!("{src}in std.front {{\n{tail}\n}}\n"));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{tail}: {}", r.message);
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, gcs_core::diagnose::DiagnoseOptions::default());
        assert_eq!(d.dof, if tail.is_empty() { 1 } else { 0 }, "{tail}");
        assert_eq!((d.claims_theorem.len(), d.claims_violated.len()), (1, 0), "{tail}: {:?}", d.claims_consuming);
    }
}

/// **One motion cuts the solid and generates the profile.**  The rack's tooth — a trapezoid
/// whose upper side is `flank` — is a prism, and `removal` is everything it sweeps through
/// under the same reading, the rack seen from the blank, that generates `cut` (§6.9's swept
/// solid, read as a material field).
/// Across the involute stretch of `cut` the field changes sign: the 2D envelope is the boundary
/// of the 3D sweep, so a spur gear drawn and constrained in the plane is the one the motion cuts.
#[test]
fn the_planar_envelope_is_the_swept_solids_boundary() {
    let src = format!(
        "{RACK}{RACK_MOTION}cut := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)\n\
         in std.front {{\nt0 := point hint((26.25, 1.6525))\nt1 := point hint((26.25, 3.6351))\n\
         t2 := point hint((36, 7.1838))\nt3 := point hint((36, -1.8962))\n\
         fix((26.25, 1.6525446)) t0\nfix((26.25, 3.6351146)) t1\n\
         fix((36, 7.1838203)) t2\nfix((36, -1.8962057)) t3\n}}\n\
         tooth := face(t0, t1, t2, t3, -> close)\n\
         construction rack_tooth := solid(std.solids.Prism(tooth, from: -4, to: 0))\n\
         construction removal := solid({{ p | some t in (-60deg, 60deg): p in rack_tooth at(under: rack, seen_from: blank) t }})\n"
    );
    let mut e = build(&src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let removal = e.map.ent_named("removal").unwrap().i();
    let field = gcs_core::solid::MaterialField::read(&e.sketch, removal, 1e-10).unwrap();
    let page = gcs_core::plane::Basis::page();
    let n = page.normal();
    // which way the prism stands off the page: the tooth's middle is material at roll 0
    let depth = [2.0, -2.0]
        .into_iter()
        .find(|&d| {
            let p = page.lift(31.0, 2.6);
            field.side([p[0] + d * n[0], p[1] + d * n[1], p[2] + d * n[2]]) < 0.0
        })
        .expect("the tooth's middle is inside the sweep");
    let at = |x: f64, y: f64| {
        let p = page.lift(x, y);
        field.side([p[0] + depth * n[0], p[1] + depth * n[1], p[2] + depth * n[2]])
    };
    let cut = e.map.ent_named("cut").unwrap().i();
    let mut checked = 0;
    for k in 0..=20 {
        let t = -25.0 + 2.5 * k as f64;
        let p = e.sketch.curve_point(cut, t);
        let radius = p.0.hypot(p.1);
        if !(29.0..32.0).contains(&radius) {
            continue; // the involute stretch the tooth's flank cuts, above the base circle
        }
        let (tx, ty) = tangent(&e, cut, t);
        let l = tx.hypot(ty);
        let (nx, ny) = (-ty / l, tx / l);
        let off = 1e-3;
        let (s1, s2) = (at(p.0 + off * nx, p.1 + off * ny), at(p.0 - off * nx, p.1 - off * ny));
        assert!(s1 * s2 < 0.0, "at roll {t}: the sweep's field is {s1} and {s2} either side of the cut");
        checked += 1;
    }
    assert!(checked >= 4, "only {checked} rolls in the involute stretch");
}

/// **The kernel's planar cut is the generated profile's** (#721 F2c, `brep::swept::planar_cut`):
/// a point, a line and a circle on each side, carried by turns, slides and relatives of them
/// (seeded), cut at the same point with the same derivative along the roll and at the same
/// parameter as the generated profile reads them in Taylor arithmetic (`generate::cut_at`), to
/// rounding. The closed form is what an extruded cutter's sheet is built from. Sampled.
#[test]
fn the_kernels_planar_cut_is_the_generated_profiles() {
    use gcs_core::brep::swept::planar_cut::{cut_at,Cutting,PlanarStep};
    use gcs_core::generate::{self,Tool};
    let mut rng = gcs_core::rng::Rng::new(70);
    let mut u = |lo: f64,hi: f64| rng.uniform(lo,hi);
    let (mut compared,mut agreed) = (0,0);
    for round in 0..40 {
        let turn = |u: &mut dyn FnMut(f64,f64) -> f64| PlanarStep::Turn {centre:[u(-5.,5.),u(-5.,5.)],ratio:u(0.3,2.)*if u(0.,1.) < 0.5 { -1. } else { 1. }};
        let slide = |u: &mut dyn FnMut(f64,f64) -> f64| { let a = u(0.,std::f64::consts::TAU); PlanarStep::Slide {direction:[a.cos(),a.sin()],advance:u(2.,20.)} };
        let program: Vec<PlanarStep> = match round%4 {
            0 => vec![turn(&mut u)],
            1 => vec![slide(&mut u),turn(&mut u),PlanarStep::Relative],
            2 => vec![turn(&mut u),turn(&mut u),PlanarStep::Relative],
            _ => vec![turn(&mut u),slide(&mut u),PlanarStep::Relative],
        };
        let (p,a,b,c,r) = ([u(-3.,3.),u(-3.,3.)],[u(-3.,3.),u(-3.,3.)],[u(-3.,3.),u(-3.,3.)],[u(-3.,3.),u(-3.,3.)],u(0.5,2.));
        let tools = [(Tool::Point,vec![p[0],p[1]],1.,Cutting::Point(p)),
            (Tool::Line,vec![a[0],a[1],b[0],b[1]],1.,Cutting::Line {a,b}),
            (Tool::Arc,vec![c[0],c[1],0.,0.,0.,0.,r],1.,Cutting::Circle {centre:c,radius:r,side:1.}),
            (Tool::Arc,vec![c[0],c[1],0.,0.,0.,0.,r],-1.,Cutting::Circle {centre:c,radius:r,side:-1.})];
        for (tool,columns,side,cutting) in tools {
            let (generated,outer) = generate::planar(tool,&columns,side,&program);
            for k in 0..12 {
                let t = -60.+10.*k as f64;
                let mut outer = outer.clone();
                outer[0] = t;
                let theirs = generate::cut_at(&generated.flat,&outer,t);
                let ours = cut_at(cutting,&program,t);
                compared += 1;
                let (Some(theirs),Some(ours)) = (theirs,ours) else {
                    assert_eq!(theirs.is_some(),ours.is_some(),"round {round}, {tool:?} at {t}: one cut and the other not");
                    continue
                };
                let size = 1.+theirs.c[0].hypot(theirs.c[1]);
                for k in 0..2 {
                    assert!((ours.c[k]-theirs.c[k]).abs() <= 1e-11*size,"round {round}, {tool:?} at {t}: {:?} against {:?}",ours.c,theirs.c);
                    assert!((ours.dc[k]-theirs.dc[k]).abs() <= 1e-9*(1.+theirs.dc[0].hypot(theirs.dc[1])),
                        "round {round}, {tool:?} at {t}: C′ {:?} against {:?}",ours.dc,theirs.dc);
                }
                if tool != Tool::Point {
                    let ds = (ours.s-theirs.s).abs();
                    let ds = if tool == Tool::Arc { ds.min((ds-std::f64::consts::TAU).abs()) } else { ds };
                    assert!(ds <= 1e-9*(1.+theirs.s.abs()),"round {round}, {tool:?} at {t}: s {} against {}",ours.s,theirs.s);
                }
                agreed += 1;
            }
        }
    }
    assert!(agreed > compared*3/4,"{agreed} of {compared} cuts read");
}

/// **An ellipse cuts in closed form as a circle does** (#904 A6, `planar_cut::Cutting::Ellipse`):
/// a helical rack's tip round, sectioned square to the blank's axis, is an ellipse.  Of a circle
/// written as an ellipse its cut is the circle's; of any other its point is the moved ellipse's
/// point at the root's parameter, the moved tangent there runs along the material point's velocity
/// (`F = 0`), the outward normal faces the instant centre on the nearer side and away from it on
/// the other, and `C′` is the cut's derivative along the roll.  Seeded programs, sampled.
#[test]
fn an_ellipse_cuts_as_its_circle_does() {
    use gcs_core::brep::swept::planar_cut::{cut_at,Cutting,PlanarStep};
    let mut rng = gcs_core::rng::Rng::new(904);
    let mut u = |lo: f64,hi: f64| rng.uniform(lo,hi);
    let cross = |a: [f64;2],b: [f64;2]| a[0]*b[1]-a[1]*b[0];
    let (mut compared,mut read) = (0,0);
    for round in 0..40 {
        let turn = |u: &mut dyn FnMut(f64,f64) -> f64| PlanarStep::Turn {centre:[u(-5.,5.),u(-5.,5.)],ratio:u(0.3,2.)*if u(0.,1.) < 0.5 { -1. } else { 1. }};
        let slide = |u: &mut dyn FnMut(f64,f64) -> f64| { let a = u(0.,std::f64::consts::TAU); PlanarStep::Slide {direction:[a.cos(),a.sin()],advance:u(2.,20.)} };
        let program: Vec<PlanarStep> = match round%3 {
            0 => vec![turn(&mut u)],
            1 => vec![slide(&mut u),turn(&mut u),PlanarStep::Relative],
            _ => vec![turn(&mut u),turn(&mut u),PlanarStep::Relative],
        };
        let (c,r) = ([u(-3.,3.),u(-3.,3.)],u(0.3,1.));
        // a stretched, turned circle: conjugate semi-diameters, not its axes
        let (a,w,b) = (u(0.,std::f64::consts::TAU),u(0.2,1.2),u(0.6,2.5));
        let (ue,ve) = ([r*a.cos(),r*a.sin()],[w*(a+b).cos(),w*(a+b).sin()]);
        let moved = |p: [f64;2],t: f64| cut_at(Cutting::Point(p),&program,t).map(|x| (x.c,x.dc));
        for k in 0..12 {
            let t = -60.+10.*k as f64;
            for side in [1.,-1.] {
                let circle = cut_at(Cutting::Circle {centre:c,radius:r,side},&program,t);
                let written = cut_at(Cutting::Ellipse {centre:c,u:[r,0.],v:[0.,r],side},&program,t);
                assert_eq!(circle.is_some(),written.is_some(),"round {round} at {t}: a circle written as an ellipse");
                if let (Some(p),Some(q)) = (circle,written) {
                    for k in 0..2 {
                        assert!((p.c[k]-q.c[k]).abs() <= 1e-12*(1.+p.c[0].hypot(p.c[1])) && (p.dc[k]-q.dc[k]).abs() <= 1e-10*(1.+p.dc[0].hypot(p.dc[1])),
                            "round {round} at {t}: the circle's cut {:?} {:?} against {:?} {:?}",p.c,p.dc,q.c,q.dc);
                    }
                }
                compared += 1;
                let Some(cut) = cut_at(Cutting::Ellipse {centre:c,u:ue,v:ve,side},&program,t) else { continue };
                read += 1;
                let (sn,cs) = cut.s.sin_cos();
                let at = |s: f64| [c[0]+ue[0]*s.cos()+ve[0]*s.sin(),c[1]+ue[1]*s.cos()+ve[1]*s.sin()];
                let tangent = [-sn*ue[0]+cs*ve[0],-sn*ue[1]+cs*ve[1]];
                let (x,velocity) = moved(at(cut.s),t).expect("a motion");
                let size = 1.+x[0].hypot(x[1]);
                assert!((x[0]-cut.c[0]).hypot(x[1]-cut.c[1]) <= 1e-12*size,"round {round} at {t}: the cut is off the ellipse");
                // the tangent moved: the motion's linear part, read off two points it carries
                let ahead = moved([at(cut.s)[0]+tangent[0],at(cut.s)[1]+tangent[1]],t).unwrap().0;
                let along = [ahead[0]-x[0],ahead[1]-x[1]];
                let speed = velocity[0].hypot(velocity[1]);
                assert!(cross(along,velocity).abs() <= 1e-10*(1.+speed)*along[0].hypot(along[1]),
                    "round {round} at {t}: the tangent crosses the velocity, F = {:.3e}",cross(along,velocity));
                // its derivative along the roll, by central differences
                let h = 1e-4;
                let (ahead,behind) = (cut_at(Cutting::Ellipse {centre:c,u:ue,v:ve,side},&program,t+h),
                    cut_at(Cutting::Ellipse {centre:c,u:ue,v:ve,side},&program,t-h));
                if let (Some(p),Some(q)) = (ahead,behind) {
                    for k in 0..2 {
                        let fd = (p.c[k]-q.c[k])/(2.*h);
                        assert!((fd-cut.dc[k]).abs() <= 1e-6*(1.+cut.dc[0].hypot(cut.dc[1])),
                            "round {round} at {t}: C′ {:?} against {fd} by differences",cut.dc);
                    }
                }
                // the outward normal faces the instant centre, as seen from the ellipse's centre, on
                // the nearer side, and away from it on the other: the centre found from two material
                // points' velocities, `v_q − v_p = ω J (q − p)`, and `IC = C + J X_t / ω`
                let sense = cross(ue,ve).signum();
                let p0 = moved(at(cut.s),t).unwrap();
                let p1 = moved(c,t).unwrap();
                let (dq,dv) = ([p1.0[0]-p0.0[0],p1.0[1]-p0.0[1]],[p1.1[0]-p0.1[0],p1.1[1]-p0.1[1]]);
                let omega = cross(dq,dv)/(dq[0]*dq[0]+dq[1]*dq[1]);
                if omega.abs() < 1e-9 { continue }
                let ic = [x[0]-velocity[1]/omega,x[1]+velocity[0]/omega];
                let outward = [along[1]*sense,-along[0]*sense];
                let facing = outward[0]*(ic[0]-p1.0[0])+outward[1]*(ic[1]-p1.0[1]);
                assert!(facing*side > 0.,"round {round} at {t}: side {side}'s cut faces the instant centre {}",
                    if facing > 0. { "toward" } else { "away" });
                // and outside the ellipse the nearer side's cut is the nearer of the two
                if side > 0. {
                    let other = cut_at(Cutting::Ellipse {centre:c,u:ue,v:ve,side:-1.},&program,t);
                    let distance = |p: [f64;2]| (p[0]-ic[0]).hypot(p[1]-ic[1]);
                    // the instant centre in the ellipse's own coordinates (`u`, `v` its basis)
                    let (moved_u,moved_v) = (moved([c[0]+ue[0],c[1]+ue[1]],t).unwrap().0,moved([c[0]+ve[0],c[1]+ve[1]],t).unwrap().0);
                    let (mu,mv) = ([moved_u[0]-p1.0[0],moved_u[1]-p1.0[1]],[moved_v[0]-p1.0[0],moved_v[1]-p1.0[1]]);
                    let r = [ic[0]-p1.0[0],ic[1]-p1.0[1]];
                    let (a,b) = (cross(r,mv)/cross(mu,mv),cross(mu,r)/cross(mu,mv));
                    if let Some(other) = other.filter(|_| a*a+b*b > 1.) {
                        assert!(distance(cut.c) < distance(other.c),"round {round} at {t}: the nearer side's cut is the farther");
                    }
                }
            }
        }
    }
    assert!(read > compared*3/4,"{read} of {compared} ellipse cuts read");
}

/* -- a spline cuts (#70) --------------------------------------------------------------------- */

/// A pair of cams turning at one rate, `a` drawn as `shape` and `b` cut by it: what
/// `a_cam_cuts_its_conjugate_cam` draws, with cam `a` left to the test.
fn cam_pair(shape: &str) -> String {
    format!("\
use std
use std.solids
use std.motion (slides, spins, turns)
component Lobe(c: point, a: Length, b: Length, u: Angle) gives (p: point) {{
  p := point(x: c.x + a * cos(u), y: c.y + b * sin(u))
}}
in std.front {{
o1 := point
o2 := point hint((40, 0))
fix((0, 0)) o1
fix((40, 0)) o2
lc := point hint((3, 0))
fix((3, 0)) lc
}}
cam_a := frame
cam_a spins(1) o1
cam_b := frame
cam_b spins(-1) o2
{shape}conj := envelope(lobe over t in (0deg, 360deg), under: cam_a, seen_from: cam_b)
")
}

/// The lobe as a closed spline of `n` spans, twice continuous all the way round (its last three
/// control points its first three again): the points `free` are left to the solve, the rest fixed.
fn spline_lobe(n: usize, free: &[usize]) -> String {
    // a uniform cubic whose control points stand on an ellipse a little out meets the lobe between
    // them: at a knot (P₋ + 4P + P₊)/6 is the point P drawn in by (2 + cos(2π/n))/3
    let out = 3.0 / (2.0 + (2.0 * std::f64::consts::PI / n as f64).cos());
    let mut s = String::from("in std.front {\n");
    for k in 0..n {
        let u = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        let at = format!("({:.12}, {:.12})", 3.0 + 14.0 * out * u.cos(), 9.0 * out * u.sin());
        s += &format!("c{k} := point hint({at})\n");
        if !free.contains(&k) {
            s += &format!("fix({at}) c{k}\n");
        }
    }
    let names: Vec<String> = (0..n + 3).map(|k| format!("c{}", k % n)).collect();
    let knots: Vec<String> = (0..n + 7).map(|k| k.to_string()).collect();
    s + &format!("lobe := spline({}) knots [{}]\n}}\n", names.join(", "), knots.join(", "))
}

/// **A spline cam cuts its conjugate** (#70), past the sixteen numbers a tape reads: a closed cam of
/// 36 spans, 78 of them, cuts what the formula it follows cuts, and touches its own spline at every
/// roll. Where along the profile a roll cuts is read off the spline's direction, true to the third
/// power of its spans, so what is between the two falls eightfold as the spans halve.
#[test]
fn a_spline_cam_cuts_its_conjugate() {
    let formula = build(&cam_pair("lobe := trace(Lobe(lc, a: 14, b: 9).p over u in (0, 360))\n"));
    let want = formula.map.ent_named("conj").unwrap().i();
    let rolls: Vec<f64> = (0..=36).map(|k| 10.0 * k as f64).collect();
    let mut off = Vec::new();
    for n in [18, 36] {
        let e = build(&cam_pair(&spline_lobe(n, &[])));
        let (lobe, conj) = (e.map.ent_named("lobe").unwrap().i(), e.map.ent_named("conj").unwrap().i());
        let mut worst = 0.0f64;
        for &t in &rolls {
            let (p, q) = (e.sketch.curve_point(conj, t), formula.sketch.curve_point(want, t));
            worst = worst.max((p.0 - q.0).hypot(p.1 - q.1));
            // the cut, carried back into the cam's own drawing, is on its spline
            let turn = |(x, y): (f64, f64), cx: f64, a: f64| {
                let (s, c) = a.to_radians().sin_cos();
                (cx + c * (x - cx) - s * y, s * (x - cx) + c * y)
            };
            let on = turn(turn(p, 40.0, -t), 0.0, -t);
            let d = gcs_core::curve::distance_to(&e.sketch, lobe, on.0, on.1);
            assert!(d < 1e-9, "at roll {t}: the cut is {d} off the cam");
        }
        off.push(worst);
    }
    assert!(off[1] < 3e-4, "the conjugate is {} from the formula's", off[1]);
    assert!((7.0..10.0).contains(&(off[0] / off[1])), "{off:?}: not a cubic's convergence");
}

/// **A spline drawn straight cuts what its line cuts**: the rack's flank as four control points on a
/// line, the involute to rounding — a spline tool against the line tool, which shares none of it.
#[test]
fn a_straight_spline_cuts_as_its_line() {
    let e = build(&format!("{RACK}{RACK_MOTION}in std.front {{\n\
        s0 := point hint((21, 1.7242677))\ns1 := point hint((27, 3.9080896))\n\
        s2 := point hint((33, 6.0919104))\ns3 := point hint((39, 8.2757323))\n\
        fix((20.603073792140916, 1.5797985667433127)) s0\nfix((26.867691264046972, 3.8599328555811044)) s1\n\
        fix((33.13230873595303, 6.140067144418896)) s2\nfix((39.396926207859084, 8.420201433256687)) s3\n\
        bent := spline(s0, s1, s2, s3)\n}}\n\
        cut := envelope(flank over t in (-15deg, 15deg), under: rack, seen_from: blank)\n\
        same := envelope(bent over t in (-15deg, 15deg), under: rack, seen_from: blank)\n"));
    let (cut, same) = (e.map.ent_named("cut").unwrap().i(), e.map.ent_named("same").unwrap().i());
    for k in 0..=10 {
        let t = -15.0 + 3.0 * k as f64;
        let (a, b) = (e.sketch.curve_point(cut, t), e.sketch.curve_point(same, t));
        assert!((a.0 - b.0).hypot(a.1 - b.1) < 1e-9, "at roll {t}: {a:?} against {b:?}");
    }
}

/// **Every contact a profile takes, a spline cam's takes** (#70), its control points columns of it: a
/// point the cut must pass through moves the one control point left free, and a line touches the
/// profile and a circle osculates it, each Jacobian the differences of its rows.
#[test]
fn a_contact_on_a_spline_cams_cut_solves_its_control_point() {
    let made = build(&cam_pair(&spline_lobe(24, &[])));
    let q = made.sketch.curve_point(made.map.ent_named("conj").unwrap().i(), 0.0);
    // the point the cut is to pass through: half a millimetre nearer the other cam than it was
    let g = (q.0 - 0.5, q.1);
    let src = cam_pair(&spline_lobe(24, &[0])) + &format!("\
in std.front {{
o1 distance(0, along: v) c0
g := point hint(({0}, {1}))
fix(({0}, {1})) g
g in conj hint(t: 0)
m := point hint(({0}, {1}))
n := point hint(({0}, 5))
m distance(5) n
touch := line(m, n)
o1 distance(1, along: v) m
touch tangent conj hint(t: 5)
k := point hint((30, 1))
osc := circle(center: k) hint(r: 8)
conj curvature osc hint(t: 10)
o1 distance(0.5, along: v) k
}}
", g.0, g.1);
    let mut e = build(&src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    crate::common::fd_jacobian(&e.sketch, 1e-3);
    let conj = e.map.ent_named("conj").unwrap().i();
    let c0 = e.sketch.point_xy(e.map.ent_named("c0").unwrap().i());
    let was = made.sketch.point_xy(made.map.ent_named("c0").unwrap().i());
    assert!((c0.0 - was.0).abs() > 0.1, "the control point did not move: {c0:?} from {was:?}");
    let near = (0..=2000).map(|k| e.sketch.curve_point(conj, -5.0 + 0.005 * k as f64))
        .map(|p| (p.0 - g.0).hypot(p.1 - g.1)).fold(f64::INFINITY, f64::min);
    assert!(near < 1e-3, "the cut is {near} from the point it is to pass through");
}

/// **What a spline cannot cut is said** (#70): one with a corner in it, one of more control points
/// than a profile reads; and past an open spline's end there is no tool, so no cut.
#[test]
fn a_spline_that_cannot_cut_is_refused() {
    let refused = |src: &str, want: &str| {
        let (prog, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        let said: Vec<&String> = e.errors().map(|d| &d.message).collect();
        assert!(said.iter().any(|m| m.contains(want)), "{said:?}");
    };
    let corner = "in std.front {\np0 := point hint((0, 0))\np1 := point hint((3, 1))\np2 := point hint((6, 1))\n\
        p3 := point hint((9, 0))\np4 := point hint((9, 3))\np5 := point hint((9, 6))\np6 := point hint((12, 9))\n\
        lobe := spline(p0, p1, p2, p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2]\n}\n";
    refused(&cam_pair(corner), "a corner at its knot 1");
    refused(&cam_pair(&spline_lobe(70, &[])), "at most 127 coordinates");
    // the flank a third as long runs out before the rolls do
    let e = build(&format!("{RACK}{RACK_MOTION}in std.front {{\n\
        s0 := point hint((28, 4.27))\ns1 := point hint((29, 4.64))\ns2 := point hint((31, 5.36))\ns3 := point hint((32, 5.73))\n\
        fix((28, 4.27205953)) s0\nfix((29, 4.63602977)) s1\nfix((31, 5.36397023)) s2\nfix((32, 5.72794047)) s3\n\
        bent := spline(s0, s1, s2, s3)\n}}\n\
        cut := envelope(bent over t in (0deg, 25deg), under: rack, seen_from: blank)\n"));
    let cut = e.map.ent_named("cut").unwrap().i();
    let there: Vec<bool> = (0..=25).map(|k| e.sketch.curve_point(cut, k as f64).0.is_finite()).collect();
    // from the first roll, where it cuts, to where the cut runs off its end, and never again
    let runs = there.iter().take_while(|&&y| y).count();
    assert!(runs > 0 && runs < there.len() && !there[runs..].contains(&true), "{there:?}");
}

/// **A profile keeps the spline it was built over** (#70): copied whole it is the same curve; copied
/// without one of the spline's control points it stays behind; and no control point is put into the
/// spline under it, though one is where nothing is cut.
#[test]
fn a_profile_keeps_the_spline_it_was_built_over() {
    use gcs_core::model::{EntKind, EntRef, Sketch};
    let mut e = build(&cam_pair(&spline_lobe(12, &[])));
    let conj = e.map.ent_named("conj").unwrap().i();
    let copied = |without: Option<EntRef>| {
        let mut to = Sketch::new();
        let mut from = e.sketch.clone();
        if let Some(p) = without {
            let kept: Vec<EntRef> = from.primitives().into_iter().filter(|&q| q != p).collect();
            from = gcs_core::graft::copy(&from, &kept);
        }
        gcs_core::graft::graft_onto(&mut to, &from, (0.0, 0.0));
        to
    };
    let whole = copied(None);
    assert_eq!(whole.curves.len(), 1);
    for t in [0.0, 100.0, 250.0] {
        assert_eq!(whole.curve_point(0, t), e.sketch.curve_point(conj, t));
    }
    let c4 = e.map.ent_named("c4").unwrap();
    assert_eq!(c4.kind, EntKind::Point);
    let less = copied(Some(c4));
    assert!(less.curves.is_empty(), "a profile over a spline it was not built over");
    let lobe = e.map.ent_named("lobe").unwrap().i();
    let ctrl = e.sketch.splines[lobe].ctrl.len();
    assert_eq!(gcs_core::curve::insert_control(&mut e.sketch, lobe, 5.5), None);
    assert_eq!(e.sketch.splines[lobe].ctrl.len(), ctrl);
    e.sketch.curves.clear();
    assert!(gcs_core::curve::insert_control(&mut e.sketch, lobe, 5.5).is_some());
}

/* -- a traced curve cuts (#70) ---------------------------------------------------------------- */

/// A four-bar with a point `m` on its coupler: crank 10 about `o`, coupler 34 to a rocker 26 about
/// `q`, `m` at `reach` from the crank pin and 33 from the rocker's.  Its path goes once round `o`.
const FOUR_BAR: &str = "\
component FourBar(o: point, q: point, reach: Length, u: Angle) gives (m: point) {
  datum := line(o, q)
  a := point hint((o.x + 10mm * cos(u), o.y + 10mm * sin(u)))
  b := point hint((o.x + 32mm, o.y + 24mm))
  m := point hint((o.x + 14mm * cos(u), o.y + 14mm * sin(u) + 3mm))
  crank := line(o, a)
  length(10) crank
  datum angle(u) crank
  a distance(34) b
  q distance(26) b
  a distance(reach) m
  b distance(33) m
  ccw(a, q, b)
  ccw(a, b, m)
}
";

/// Where `FOUR_BAR`'s `m` stands at the crank angle `u` (degrees), its two assemblies chosen as the
/// component's `ccw`s choose them: two circles met twice, and nothing of the solver.
fn four_bar(reach: f64, u: f64) -> [f64; 2] {
    // where circles about `p` and `q` meet, on the left of `p → q`
    let meet = |p: [f64; 2], r: f64, q: [f64; 2], s: f64| {
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let d = dx.hypot(dy);
        let along = (d * d + r * r - s * s) / (2.0 * d);
        let up = (r * r - along * along).sqrt();
        [p[0] + (along * dx - up * dy) / d, p[1] + (along * dy + up * dx) / d]
    };
    let a = [10.0 * u.to_radians().cos(), 10.0 * u.to_radians().sin()];
    let b = meet(a, 34.0, [30.0, 0.0], 26.0);
    meet(a, reach, b, 33.0)
}

/// What a curve `c(u)` turning about the origin cuts on a blank turning the other way about
/// `(40, 0)`, at the roll `t`, on the side nearer the instant centre: where along `c` the distance
/// from the instant centre, `(20, 0)` turned back into the curve's drawing, is stationary — found by
/// golden section on `c` alone — carried into the blank.
fn conjugate(c: &dyn Fn(f64) -> [f64; 2], t: f64) -> [f64; 2] {
    let turn = |p: [f64; 2], cx: f64, a: f64| {
        let (s, k) = a.to_radians().sin_cos();
        [cx + k * (p[0] - cx) - s * p[1], s * (p[0] - cx) + k * p[1]]
    };
    let centre = turn([20.0, 0.0], 0.0, -t);
    let far = |u: f64| {
        let p = c(u);
        (p[0] - centre[0]).hypot(p[1] - centre[1])
    };
    let slope = |u: f64| (far(u + 1e-3) - far(u - 1e-3)) / 2e-3;
    let k = (0..720).min_by(|&a, &b| far(0.5 * a as f64).total_cmp(&far(0.5 * b as f64))).unwrap();
    let (mut lo, mut hi) = (0.5 * k as f64 - 0.5, 0.5 * k as f64 + 0.5);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if slope(mid) > 0.0 { hi = mid } else { lo = mid }
    }
    turn(turn(c(0.5 * (lo + hi)), 0.0, t), 40.0, t)
}

/// How far `conj` is from `conjugate`'s, at worst over the turn.
fn off_conjugate(sk: &gcs_core::model::Sketch, conj: usize, reach: f64) -> f64 {
    (0..36).map(|k| 10.0 * k as f64).map(|t| {
        let (p, q) = (sk.curve_point(conj, t), conjugate(&|u| four_bar(reach, u), t));
        (p.0 - q[0]).hypot(p.1 - q[1])
    }).fold(0.0, f64::max)
}

/// **A traced coupler curve cuts a conjugate** (#70): the path of a four-bar's coupler point, which
/// no formula in the document says, cuts the blank it turns against as the linkage solved by hand
/// does, wherever it is asked — one roll alone, or the whole turn as it is drawn.
#[test]
fn a_traced_coupler_curve_cuts_its_conjugate() {
    let lobe = "in std.front {\nq := point hint((30, 0))\nfix((30, 0)) q\n}\n\
        lobe := trace(FourBar(o1, q, reach: 5).m over u in (0deg, 360deg))\n";
    let e = build(&cam_pair(lobe).replace("in std.front {\no1", &format!("{FOUR_BAR}in std.front {{\no1")));
    let conj = e.map.ent_named("conj").unwrap().i();
    let off = off_conjugate(&e.sketch, conj, 5.0);
    assert!(off < 1e-7, "the conjugate is {off} from the linkage's");
    let line = e.sketch.curve_polyline(conj);
    let n = line.len() - 1;
    for (k, p) in line.iter().enumerate().step_by(7) {
        let q = e.sketch.curve_point(conj, 360.0 * k as f64 / n as f64);
        assert!((p.0 - q.0).hypot(p.1 - q.1) < 1e-9, "drawn at {p:?}, asked at {q:?}");
    }
}

/// `cam_pair` over the four-bar's coupler curve, `m` at `reach` from the crank pin (a number, or left
/// to the solve), with `more` after it.
fn coupler_pair(reach: &str, more: &str) -> String {
    let lobe = format!("in std.front {{\nq := point hint((30, 0))\nfix((30, 0)) q\n}}\n\
        lobe := trace(FourBar(o1, q, reach: {reach}).m over u in (0deg, 360deg))\n");
    cam_pair(&lobe).replace("in std.front {\no1", &format!("{FOUR_BAR}in std.front {{\no1")) + more
}

/// **A traced line cuts as the line** (#70): a point carried along the rack's flank by constraints
/// alone cuts, under the rack's motion, the involute the flank itself does.
#[test]
fn a_traced_line_cuts_as_its_line() {
    let e = build(&format!("{RACK}component Along(a: point, b: point, s: Length) \
        gives (p: point) {{\n  l := line(a, b)\n  \
        p := point hint((a.x + s, a.y + 0.4 * s))\n  p in l\n  a distance(s, along: u) p\n  }}\n\
        {RACK_MOTION}path := trace(Along(f0, f1).p over s in (-60mm, 60mm))\n\
        cut := envelope(path over t in (-25deg, 25deg), under: rack, seen_from: blank)\n\
        same := envelope(flank over t in (-25deg, 25deg), under: rack, seen_from: blank)\n"));
    let (cut, same) = (e.map.ent_named("cut").unwrap().i(), e.map.ent_named("same").unwrap().i());
    for k in 0..=10 {
        let t = -25.0 + 5.0 * k as f64;
        let (a, b) = (e.sketch.curve_point(cut, t), e.sketch.curve_point(same, t));
        assert!((a.0 - b.0).hypot(a.1 - b.1) < 1e-8, "at roll {t}: {a:?} against {b:?}");
    }
}

/// The contacts a cam's cut takes, on `conj`: `g` held on it at `(x, y)`, a line touching it and a
/// circle osculating it.
fn contacts(g: (f64, f64)) -> String {
    format!("\
in std.front {{
g := point hint(({0}, {1}))
fix(({0}, {1})) g
g in(t == 0) conj
m1 := point hint(({0}, {1}))
n1 := point hint(({0}, 5))
m1 distance(5) n1
touch := line(m1, n1)
o1 distance(1, along: v) m1
touch tangent conj hint(t: 5)
k1 := point hint((30, 1))
osc := circle(center: k1) hint(r: 8)
conj curvature(t == 10) osc
}}
", g.0, g.1)
}

/// **A link solves so that its coupler curve cuts where it is asked to** (#70): the reach left to the
/// solve is a column of the coupler's path, so of what that cuts, and the point the conjugate must
/// pass through finds it — for a component's path and for a point of the drawing followed along a
/// parameter — each contact's Jacobian the differences of its rows.
#[test]
fn a_contact_on_a_coupler_curves_cut_solves_its_link() {
    let g = conjugate(&|u| four_bar(6.0, u), 0.0);
    // an instance drawn with its reach left to the solve, its crank at rest
    let traced = coupler_pair("5", &contacts((g[0], g[1]))).replace("lobe := trace(FourBar(o1, q, reach: 5).m over",
        "leg := FourBar(o1, q, u: 0deg) in std.front\nlobe := trace(leg.m over");
    for (src, name) in [(traced, "leg.reach"), (followed_pair("reach", &contacts((g[0], g[1]))), "reach")] {
        let mut e = build(&src);
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let reach = e.sketch.params[e.sketch.free_vars[name] as usize].value;
        assert!((reach - 6.0).abs() < 1e-7, "the reach solved to {reach}");
        crate::common::fd_jacobian(&e.sketch, 1e-3);
        let off = off_conjugate(&e.sketch, e.map.ent_named("conj").unwrap().i(), 6.0);
        assert!(off < 1e-6, "the conjugate is {off} from the linkage's");
    }
}

/// The same pair, its four-bar drawn on the sheet and `m` followed as its crank turns.
fn followed_pair(reach: &str, more: &str) -> String {
    let declared = if reach == "reach" { "param reach: Length hint(5)\n" } else { "" };
    cam_pair(&format!("param u: Angle over (0deg, 360deg)\n{declared}in std.front {{
q := point hint((30, 0))
fix((30, 0)) q
ground := line(o1, q)
a := point hint((10, 0))
b := point hint((32, 24))
m := point hint((7, 4))
crank := line(o1, a)
a distance(10) o1
ground angle(u) crank
a distance(34) b
q distance(26) b
a distance({reach}) m
b distance(33) m
}}
lobe := trace(m over u)
")) + more
}

/// **A point of the drawing followed as its crank turns cuts as its component's does** (#70), the
/// linkage drawn once, on the sheet, and the profile where it is asked and where it is drawn.
#[test]
fn a_followed_coupler_curve_cuts_its_conjugate() {
    let mut e = build(&followed_pair("5", ""));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let conj = e.map.ent_named("conj").unwrap().i();
    let off = off_conjugate(&e.sketch, conj, 5.0);
    assert!(off < 1e-7, "the conjugate is {off} from the linkage's");
    let line = e.sketch.curve_polyline(conj);
    assert!(line.iter().all(|p| p.0.is_finite() && p.1.is_finite()));
}

/// **A curve traced from a rate cuts** (#70): the circle whose tangent turns steadily, integrated from
/// its start, cuts as the circle.
#[test]
fn a_curve_traced_from_a_rate_cuts_as_what_it_is() {
    let e = build(&cam_pair("component Round(c: point, start: point, s: Length) \
        gives (p: point) {\n  p := point\n  q := point\n  \
        arm := line(c, p)\n  tl := line(p, q)\n  length(10mm) tl\n  arm angle(90deg) tl\n  \
        rate(p over s) parallel tl\n  rate(p over s) distance(1, along: tl)\n  \
        initially {\n    p coincident start\n  }\n}\n\
        in std.front {\nstart := point hint((12, 0))\nfix((12, 0)) start\nround := circle(center: lc) hint(r: 9)\n\
        radius(9) round\n}\n\
        lobe := trace(Round(lc, start).p over s in (0mm, 18mm * pi))\n\
        same := envelope(round over t in (0deg, 360deg), under: cam_a, seen_from: cam_b)\n"));
    let (cut, same) = (e.map.ent_named("conj").unwrap().i(), e.map.ent_named("same").unwrap().i());
    for k in 0..24 {
        let t = 15.0 * k as f64;
        let (a, b) = (e.sketch.curve_point(cut, t), e.sketch.curve_point(same, t));
        assert!((a.0 - b.0).hypot(a.1 - b.1) < 1e-7, "at roll {t}: {a:?} against {b:?}");
    }
}
/// **Where the linkage is drawn is no part of what it cuts** (#70): an instance drawn with its crank at
/// 200° anchors its coupler's path there, and the cut is the one its component's makes; a drawing
/// copied keeps it, and one cut by a followed point, whose lowering is the whole drawing's, stays
/// behind.
#[test]
fn a_coupler_curves_cut_is_one_wherever_its_linkage_stands() {
    let mut e = build(&coupler_pair("5", "").replace("lobe := trace(FourBar(o1, q, reach: 5).m over",
        "leg := FourBar(o1, q, reach: 5, u: 200deg) in std.front\nlobe := trace(leg.m over"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let conj = e.map.ent_named("conj").unwrap().i();
    let off = off_conjugate(&e.sketch, conj, 5.0);
    assert!(off < 1e-7, "the conjugate is {off} from the linkage's");
    let copied = |from: &gcs_core::model::Sketch| {
        let mut to = gcs_core::model::Sketch::new();
        gcs_core::graft::graft_onto(&mut to, from, (0.0, 0.0));
        to
    };
    let whole = copied(&e.sketch);
    assert_eq!(whole.curves.len(), 2);
    let at = (0..2).find(|&i| whole.curves[i].args[0].kind == gcs_core::model::EntKind::Curve).unwrap();
    let off = off_conjugate(&whole, at, 5.0);
    assert!(off < 1e-7, "the copy's conjugate is {off} from the linkage's");
    let followed = build(&followed_pair("5", ""));
    assert_eq!(copied(&followed.sketch).curves.len(), 1);
}

/// **A followed point that cannot cut is refused** (#70), naming why at the profile, and nothing more is
/// said of what is held to it.
#[test]
fn a_followed_point_that_does_not_move_cuts_nothing() {
    let src = followed_pair("5", "in std.front {\ng := point hint((20, 0))\ng in conj\n}\n")
        .replace("lobe := trace(m over u)", "lobe := trace(q over u)");
    let (prog, errs) = crate::common::parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    let said: Vec<_> = e.errors().map(|d| (d.code.as_str(), d.message.clone())).collect();
    assert!(said.len() == 1 && said[0].0 == "E080" && said[0].1.contains("does not move with `u`"), "{said:?}");
}

/// **A followed point no plane holds cuts nothing** (#70, #398 F): a relation may hold to its trace, a
/// curve in space, and no plane's profile is cut by one.
#[test]
fn a_point_followed_in_space_cuts_nothing_in_the_plane() {
    let src = followed_pair("5", "out := point hint((7, 4, 3))\nout distance(3mm) m\n\
                                 out distance(33.2mm) b\nout distance(6mm) a\n")
        .replace("lobe := trace(m over u)", "lobe := trace(out over u)");
    let (prog, errs) = crate::common::parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    let said: Vec<_> = e.errors().map(|d| (d.code.as_str(), d.message.clone())).collect();
    assert!(said.len() == 1 && said[0].0 == "E080" && said[0].1.contains("no plane holds it"), "{said:?}");
}

/// **The conjugate is made** (#70): the cam cut by the coupler curve, extruded, is the B-rep whose
/// volume is the hand-solved outline's area through its depth, from either spelling of the path.
#[test]
fn a_coupler_curves_cut_bounds_a_solid() {
    let outline: Vec<[f64; 2]> = (0..7200).map(|k| 0.05 * k as f64)
        .map(|t| conjugate(&|u| four_bar(5.0, u), t)).collect();
    let area = 0.5 * outline.iter().zip(outline.iter().cycle().skip(1))
        .map(|(p, q)| p[0] * q[1] - q[0] * p[1]).sum::<f64>().abs();
    let cam = "cam := solid(std.solids.Prism(face(conj), from: 0, to: 6mm))\n";
    for src in [coupler_pair("5", cam), followed_pair("5", cam)] {
        let mut e = build(&src);
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let got = crate::common::rounds::volume(&e, "cam");
        assert!((got - 6.0 * area).abs() < 1e-3 * area, "{got} against {}", 6.0 * area);
    }
}

/// **A followed point's cut that does not close bounds nothing** (#70): over half a turn it is told at
/// the face, and over a whole one that comes back elsewhere, once the drawing is solved.
#[test]
fn a_followed_cut_left_open_is_no_face() {
    let cam = followed_pair("5", "cam := solid(std.solids.Prism(face(conj), from: 0, to: 6mm))\n");
    let elaborated = |src: &str| {
        let (prog, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        gcs_core::program::elaborate(&prog)
    };
    let half = elaborated(&cam.replace("(0deg, 360deg), under: cam_a", "(0deg, 180deg), under: cam_a"));
    assert!(half.errors().any(|d| d.message.contains("name the stretch")));
    let mut slow = elaborated(&cam.replace("cam_b spins(-1)", "cam_b spins(-0.7)"));
    assert_eq!(slow.errors().count(), 0);
    let r = solve(&mut slow.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    assert!(gcs_core::solid::validate(&slow.sketch, 0).is_err());
}
