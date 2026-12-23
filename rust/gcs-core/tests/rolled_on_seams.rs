//! **A rim rounded on across seams to where a face cuts its crease off, or round a loop that
//! closes** (#1154 item 2), written in Solvent: a block slanted along an axis leaning 10° — a
//! rounded rectangle in the plane square to the axis swept along it, kept between two level planes
//! — its top rim rounded by `std.rounds`.  Each wall goes on tangent into a corner whose axis
//! leans, so the ball's contact crosses each seam in another section than the crease's vertex, and
//! the round is one canal round the rim (`brep::fillet::rolls_on`'s whole crease): each region the
//! statement makes, a face of the block with its top, is that canal's stretch along its edge.
//!
//! The closed form is Steiner's, apart from the solver and the kernel, as the kernel's own
//! `rolled_on_seams` reads it: the block is convex and its sides smooth, so rounding its top rim
//! takes away half of what opening it by the ball takes, and its half's a quarter.

use crate::common::{read_solved, solid_named};
use std::f64::consts::PI;

/// The profile's half widths along the lean and across it, its corners' radius, the lean, the
/// block's half height and the ball's radius, as the document states them.
const A: f64 = 30.;
const B: f64 = 20.;
const R: f64 = 10.;
const LEAN: f64 = 10.;
const H: f64 = 15.;
const BALL: f64 = 3.;

/// The slanted block, its top rim rounded; `y0` where the level slab it is kept within starts
/// across y (−100 for the whole block, 0 for its half).
fn block(y0: &str) -> String {
    format!("unit mm
use std
use std.rounds (round)
use std.solids (common)

tilt := plane(u: hint(dir: (0.985, 0, -0.174)), v: hint(dir: (0, 1, 0)))
fix(origin == (0mm, 0mm, 0mm)) tilt
tilt.v parallel(sense: same) std.y
tilt.u perpendicular std.y
std.x angle(10deg, about: std.y) tilt.u
in tilt {{
  c0 := point
  c1 := point
  c2 := point
  c3 := point
  fix((-30mm, -20mm)) c0
  fix((30mm, -20mm)) c1
  fix((30mm, 20mm)) c2
  fix((-30mm, 20mm)) c3
  sec := (s0 := line(c0, c1)) -> round(r: 10mm) (s1 := line(c1, c2)) -> round(r: 10mm)
    (s2 := line(c2, c3)) -> round(r: 10mm) (s3 := line(c3, c0)) -> round(r: 10mm) close
}}
slab := solid(std.solids.Prism(sec, from: -40mm, to: 40mm))
in std.top {{
  b0 := point
  b1 := point
  b2 := point
  b3 := point
  fix((-100mm, {y0}mm)) b0
  fix((100mm, {y0}mm)) b1
  fix((100mm, 100mm)) b2
  fix((-100mm, 100mm)) b3
  sq := face(b0, b1, b2, b3, -> close)
}}
level := solid(std.solids.Prism(sq, from: -15mm, to: 15mm))
part := solid(slab)
level common part
part.slab round(r: 3mm) part.level.near
")
}

/// What rounding the top rim of the block's half takes away, by Steiner's formula (the whole rim's
/// twice that): the opening is the inner parallel body grown, `V + S r + M r² + 4πr³/3`.
fn steiners() -> f64 {
    let (cb, sb) = (LEAN.to_radians().cos(), LEAN.to_radians().sin());
    let area = |a: f64, b: f64, r: f64| 4. * a * b - (4. - PI) * r * r;
    let perimeter = |a: f64, b: f64, r: f64| 4. * a + 4. * b - (8. - 2. * PI) * r;
    let whole = area(A, B, R) / cb * 2. * H;
    // the inner parallel body: the profile shrunk by the ball, between planes the ball closer
    let (a, b, r, h) = (A - BALL, B - BALL, R - BALL, H - BALL);
    let slant = 2. * h / cb;
    let v = area(a, b, r) / cb * 2. * h;
    let s = 2. * area(a, b, r) / cb + perimeter(a, b, r) * slant;
    // a corner's rim: the ellipse `(r cos t / cos β, r sin t)`, its exterior angle `acos(−cos t sin β)`
    let n = 4096;
    let corners: f64 = (0..n).map(|i| {
        let t = 2. * PI * i as f64 / n as f64;
        (-t.cos() * sb).acos() * r * ((t.sin() / cb).powi(2) + t.cos().powi(2)).sqrt()
    }).sum::<f64>() * 2. * PI / n as f64;
    let m = PI * slant + PI * 2. * (a - r) / cb + PI * 2. * (b - r) + corners;
    let opened = v + s * BALL + m * BALL * BALL + 4. / 3. * PI * BALL.powi(3);
    (whole - opened) / 4.
}

/// The part's exact volume and what the round took from the block it rounds (the slanted block's
/// volume between the planes, over the share of it `of` keeps), in cubic millimetres.
fn took(y0: &str, of: f64) -> (f64, f64) {
    let (e, sk) = read_solved(&block(y0));
    let part = sk.exact_solid(solid_named(&e, "part")).unwrap_or_else(|e| panic!("{e}"));
    part.brep.check(1e-7 * part.brep.size()).unwrap();
    let got = gcs_core::brep::props::volume(&part.brep) / part.mm.powi(3);
    let area = 4. * A * B - (4. - PI) * R * R;
    let whole = area / LEAN.to_radians().cos() * 2. * H * of;
    (got, whole - got)
}

/// **The rim rounded round its loop is Steiner's**: every region of the statement — a wall or a
/// corner with the top — is a stretch of one canal rolled round the rim, so the part is built
/// exactly (refused before, each run's ball reaching across its seams), and takes away twice what
/// a half rim takes, to 1e-7.
#[test]
fn a_slanted_blocks_rim_rounded_round_its_loop_is_steiners() {
    let (got, took) = took("-100", 1.);
    let want = 2. * steiners();
    assert!(((took - want) / want).abs() < 1e-7, "the part {got} took {took}, Steiner's {want}");
}

/// **The half rim, cut off by the plane its half is kept within, is Steiner's**: the crease runs
/// from the plane round to it, the ball rolled on past both ends and cut off there, its regions
/// the canal's stretches, to 1e-7.
#[test]
fn a_slanted_blocks_half_rim_rounded_to_its_cut_is_steiners() {
    let (got, took) = took("0", 0.5);
    let want = steiners();
    assert!(((took - want) / want).abs() < 1e-7, "the half {got} took {took}, Steiner's {want}");
}
