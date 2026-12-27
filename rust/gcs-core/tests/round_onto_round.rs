//! **A round onto a face that is itself a round** (#962's fifth item): a frame whose inside edge
//! is already filled `R`, a boss standing across it, and the boss rounded `R` into the frame.
//! Against the fill's concave face a ball of its own radius has its centre on the fill's axis
//! alone: the ball rolling along the floor beside the boss stops where its centre meets that axis,
//! stands still there against the boss and the fill (`fillet::dome`), and rolls on up the wall from
//! there — one fill all round the boss's foot.  Each pair of faces is a region of its own, and
//! each region is the part of that fill between the sections square to its crease at the crease's
//! ends: where the floor's run stops short of its crease's end (the boss's axis farther from the
//! wall than the fill's), the standing ball's piece past that end is the floor's region's
//! (`fillet::roll_beside`, `piece::stops_short`); where it runs on past the fill's seam before the
//! ball stands (nearer the wall), its canal from there to the standing ball is the fill's region's
//! (`fillet::dome`'s `dome_short`).  Each volume is the closed form's to 1e-9: the L, the fill, the
//! boss outside them, the floor's run turned round the boss (Pappus) less what of it lies in the
//! fill, the standing ball's piece each side, and the wall's runs; the integrals by tanh–sinh.
use std::f64::consts::PI;

use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::space::{add, closest_on_triangle, distance as dist, scale};

use crate::common::{close, ent, text::solved};
use crate::common::rounds::{exported, kinds, root_ring, square_run};

/// A frame, an L 60 long and 40 tall, 10 thick each way, 40 deep along y (y from −40 to 0): its
/// inside edge, where the floor's top `z = 10` meets the wall's face `x = 10`, filled `big`; and a
/// boss, `boss` drawn in the top plane (its `foot`), from z = 5 to 25 — across the floor, the
/// fill and the wall — unioned with it and treated by `word` (`round(r: 2mm)`) into the frame.
fn framed(boss: &str, big: f64, word: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round, chamfer)\n\
        in std.front {{\n  p0 := point\n  p1 := point\n  p2 := point\n  p3 := point\n  p4 := point\n  \
        p5 := point\n  fix((0, 0)) p0\n  fix((60, 0)) p1\n  fix((60, 10)) p2\n  fix((10, 10)) p3\n  \
        fix((10, 40)) p4\n  fix((0, 40)) p5\n  (base := line(p0, p1)) -> (end := line(p1, p2)) -> \
        (floor := line(p2, p3)) -> (wall := line(p3, p4)) -> (cap := line(p4, p5)) -> (back := line(p5, p0)) \
        -> close\n  section := face(base, end, floor, wall, cap, back)\n}}\n\
        in std.top {{\n{boss}}}\n\
        frame := solid(std.solids.Prism(section, from: 0mm, to: 40mm))\n\
        filled := frame.floor round(r: {big}mm) frame.wall\n\
        part := solid(frame)\n\
        boss := solid(std.solids.Prism(foot, from: 5mm, to: 25mm))\n\
        boss union part\n\
        part.boss {word} part.frame\n")
}

/// A round boss of radius `rb` about `(x, y)`.
fn round_boss(x: f64, y: f64, rb: f64) -> String {
    format!("  o := point\n  fix(({x}, {y})) o\n  rim := circle(center: o) hint(r: {rb})\n  radius({rb}mm) rim\n  \
        foot := face(rim)\n")
}

/// A boss whose foot is the quadrilateral `qs` (counter-clockwise).
fn quad_boss(qs: [[f64; 2]; 4]) -> String {
    let mut s = String::new();
    for (k, [x, y]) in qs.iter().enumerate() {
        s += &format!("  q{k} := point\n  fix(({x}, {y})) q{k}\n");
    }
    s + "  (b0 := line(q0, q1)) -> (b1 := line(q1, q2)) -> (b2 := line(q2, q3)) -> (b3 := line(q3, q0)) -> close\n  \
        foot := face(b0, b1, b2, b3)\n"
}

/// A plane section's area by Green's theorem, its boundary in turn: a segment to the next point,
/// or an arc about a centre through a turn (`Arc(centre, radius, from, to)`, radians).
enum Step { To([f64; 2]), Arc([f64; 2], f64, f64, f64) }

fn area(start: [f64; 2], steps: &[Step]) -> f64 {
    let mut at = start;
    let mut twice = 0.0;
    for s in steps {
        match *s {
            Step::To(q) => {
                twice += at[0] * q[1] - at[1] * q[0];
                at = q;
            }
            Step::Arc([a, b], rho, t0, t1) => {
                twice += rho * rho * (t1 - t0) + rho * a * (t1.sin() - t0.sin()) - rho * b * (t1.cos() - t0.cos());
                at = [a + rho * t1.cos(), b + rho * t1.sin()];
            }
        }
    }
    (0.5 * twice).abs()
}

/// `∫ₐᵇ f` by tanh–sinh quadrature (steady to the last figures where `f` is smooth inside and
/// only its ends are singular, a square root's at a circle's end).
fn de(f: &dyn Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    if b <= a {
        return 0.0;
    }
    let (c, d, h) = (0.5 * (a + b), 0.5 * (b - a), 1.0 / 32.0);
    let mut s = 0.0;
    for k in -110..=110 {
        let t = k as f64 * h;
        let u = 0.5 * PI * t.sinh();
        let (x, w) = (u.tanh(), 0.5 * PI * t.cosh() / (u.cosh() * u.cosh()));
        let p = c + d * x;
        if w > 1e-300 && p > a && p < b {
            s += w * f(p);
        }
    }
    s * h * d
}

/// What one round boss of radius `rb`, its axis `c` from the wall's face, adds standing across the
/// fill of radius `r` and rounded `r` into the frame, its own `h` beyond the wall's face and over
/// the floor and its top at `top` (the floor at 10): in the boss's frame (the wall's face `y = 0`,
/// the floor `z = 0`, the fill's axis `y = z = r`, the boss's axis `(0, c)`):
/// - the boss beyond the wall: its disc less the segment behind the wall, times `h`;
/// - the floor's run turned round the boss from one standing ball to the other (Pappus), less
///   what of it lies in the fill, nearer the wall than the boss's axis is (`c < r`);
/// - at each standing ball (on the fill's axis, `rb + r` from the boss's), the cell of the floor,
///   the wall and the boss less the ball and the fill: over its plan — the wall, the ball's
///   section across the fill's axis, the meridian through the ball, the boss — the column of air
///   up to `r` less the ball's sector;
/// - the wall's run each side from the fill's seam to the top, its section between the wall, the
///   boss and the ball;
/// - the fill under the boss less, the run along its top against the wall plus — one integral.
fn boss_terms(rb: f64, c: f64, r: f64, h: f64, top: f64) -> f64 {
    let xc = ((rb + r) * (rb + r) - (c - r) * (c - r)).sqrt();
    let xq = (rb * rb - c * c).sqrt();
    let zf = |y: f64| r - (r * r - (r - y) * (r - y)).max(0.0).sqrt();
    // the cell's plan: from the wall's corner with the boss along the wall to the ball's section,
    // up it to the ball, back along the meridian to the boss, round the boss
    let w = [rb * xc / (rb + r), c + rb * (r - c) / (rb + r)];
    let plan = area([xq, 0.0], &[Step::To([xc, 0.0]), Step::To([xc, r]), Step::To(w),
        Step::Arc([0.0, c], rb, (w[1] - c).atan2(w[0]), (-c).atan2(xq))]);
    let width = |y: f64| {
        let along = if c < r { xc * (y - c) / (r - c) } else { f64::NEG_INFINITY };
        xc - (rb * rb - (y - c) * (y - c)).sqrt().max(along)
    };
    let split = if c < r && w[1] > 0.0 && w[1] < r { vec![0.0, w[1], r] } else { vec![0.0, r] };
    let under: f64 = split.windows(2).map(|s| de(&|y| zf(y) * width(y), s[0], s[1])).sum();
    let sector = (-0.5 * PI - (c - r).atan2(-xc)).rem_euclid(2.0 * PI);
    let cell = r * plan - under - sector * r * r * r / 3.0;
    // the floor's run, and what of it lies in the fill where it passes over it
    let turn = PI + 2.0 * ((c - r) / (rb + r)).asin();
    let over = if c >= r { 0.0 } else {
        let ball = |q: f64| r - (r * r - (rb + r - q) * (rb + r - q)).max(0.0).sqrt();
        let inner = |t: f64| {
            let reach = ((r - c) / t.sin()).min(rb + r);
            de(&|q: f64| { let y = c + q * t.sin(); if y < r { q * ball(q).min(zf(y)).max(0.0) } else { 0.0 } }, rb, reach)
        };
        de(&inner, ((r - c) / (rb + r)).asin(), ((r - c) / rb).asin())
    };
    // the wall's run's section
    let below = (c - r).atan2(-xc);
    let wall = area([xq, 0.0], &[Step::To([xc, 0.0]),
        Step::Arc([xc, r], r, -0.5 * PI, if below > -0.5 * PI { below - 2.0 * PI } else { below }),
        Step::Arc([0.0, c], rb, (r - c).atan2(xc), (-c).atan2(xq))]);
    let behind = rb * rb * (c / rb).acos() - c * xq;
    h * (PI * rb * rb - behind) + root_ring(rb, r) * turn / (2.0 * PI) - 2.0 * over + 2.0 * cell
        + 2.0 * (top - 10.0 - r) * wall
}

/// `framed`'s volume with a round boss of radius `rb` about `(x, …)`, filled and rounded `r`.
fn framed_volume(rb: f64, x: f64, r: f64) -> f64 {
    36000.0 + 40.0 * square_run(r) + boss_terms(rb, x - 10.0, r, 15.0, 25.0)
}

/// A block 60 × 10 (x, z), 40 deep, its top's far edge (`top` with `end`, at x = 60) rounded
/// convex `big` (`taken`), and a round boss of radius `rb` about `(x, −20)` from z = 2 to 20 across
/// it, treated by `word` into the block.
fn convex(x: f64, rb: f64, big: f64, word: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round, chamfer)\n\
        in std.front {{\n  p0 := point\n  p1 := point\n  p2 := point\n  p3 := point\n  fix((0, 0)) p0\n  \
        fix((60, 0)) p1\n  fix((60, 10)) p2\n  fix((0, 10)) p3\n  (base := line(p0, p1)) -> (end := line(p1, p2)) -> \
        (top := line(p2, p3)) -> (back := line(p3, p0)) -> close\n  section := face(base, end, top, back)\n}}\n\
        in std.top {{\n{}}}\n\
        frame := solid(std.solids.Prism(section, from: 0mm, to: 40mm))\n\
        taken := frame.top round(r: {big}mm) frame.end\n\
        part := solid(frame)\n\
        boss := solid(std.solids.Prism(foot, from: 2mm, to: 20mm))\n\
        boss union part\n\
        part.boss {word} part.frame\n", round_boss(x, -20.0, rb))
}

/// Solid `part` refused, and why.
fn refused(src: &str) -> String {
    let e = solved(src);
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    export::exact(&e.sketch, ent(&e, "part").i(), None, None, &say).err().expect("refused").message
}

/// **A round boss standing across a filled edge, wherever it stands**: rounded to the fill's own
/// radius, the ball along the floor stops where its centre meets the fill's axis and stands still
/// there, a sphere's patch each side, glued to the floor's ring and the wall's runs.  On the fill's
/// axis (the boss's axis `r` from the wall) the crease's ends are the ball's sections; farther off
/// the floor's run stops short and the standing ball's piece past its crease's end is the floor's
/// region's (a sphere's patch in two); nearer, and on the wall's line itself, the floor's ball
/// rolls on over the fill to the standing ball, a torus's stretch the fill's region's.  Bosses of
/// 3 to 10, rounds of 0.5 to 2, one moved along the frame; the closed form to 1e-9.
#[test]
fn a_round_boss_across_a_filled_edge_stands_a_ball_wherever_it_stands() {
    // (the boss's radius, its axis's x — the wall's face at 10 — and y, the fill's and round's radius)
    for (rb, x, y, r) in [(6.0, 12.0, -20.0, 2.0), (6.0, 14.0, -20.0, 2.0), (6.0, 13.0, -20.0, 2.0), (4.0, 13.0, -10.0, 2.0),
        (10.0, 16.0, -20.0, 2.0), (6.0, 11.0, -20.0, 2.0), (6.0, 10.0, -20.0, 2.0), (3.0, 11.0, -20.0, 0.5),
        (3.0, 10.2, -20.0, 0.5), (4.0, 12.5, -20.0, 1.5)] {
        let src = framed(&round_boss(x, y, rb), r, &format!("round(r: {r}mm)"));
        let b = exported(&solved(&src), "part");
        close(props::volume(&b), framed_volume(rb, x, r));
        // the ball's patch each side, in two where the floor's region holds part of it
        let spheres = if x - 10.0 > r + 1e-9 { 4 } else { 2 };
        assert_eq!(kinds(&b).get("sphere"), Some(&spheres), "{rb} {x} {r}: {:?}", kinds(&b));
    }
}

/// How far, at worst, the ball at each point of `b`'s rolled sheets stands off its two walls: a
/// frame filled `big` (`framed`) and a boss of 6 about `(x, −20)`, rounded `r`.  At every point of
/// a sheet's mesh the ball's centre is `r` out along its normal, `r` from the frame — the floor,
/// the wall and the fill's hollow, nearest first — and `6 + r` from the boss's axis.
fn off_both(b: &gcs_core::brep::topo::Brep, x: f64, big: f64, r: f64) -> f64 {
    let m = gcs_core::brep::mesh::mesh_faces(b, 0.01, 0.2, &|f| b.faces()[f].surface.kind() == "bspline").unwrap();
    let axis = 10.0 + big;
    let mut worst: f64 = 0.0;
    let mut read = 0;
    for (tri, &of) in m.tris.iter().zip(&m.of) {
        for &k in tri {
            let q = m.pts[k as usize];
            let Some(n) = b.faces()[of as usize].outward(q) else { continue };
            let c = add(q, scale(n, r));
            let frame = if c[0] < axis && c[2] < axis {
                big - (c[0] - axis).hypot(c[2] - axis)
            } else {
                (c[0] - 10.0).min(c[2] - 10.0)
            };
            worst = worst.max((frame - r).abs()).max(((c[0] - x).hypot(c[1] + 20.0) - 6.0 - r).abs());
            read += 1;
        }
    }
    assert!(read > 100, "{read} points read");
    worst
}

/// **A ball smaller than the fill rolls on over it**: the boss leaves the fill in two pieces, one
/// each side of it, and the floor goes on into both, so the ball on one side is read off the
/// surface in both pieces together, carried on past its seams (`BodyFaces::patch_rim`).  Read off
/// the farther piece alone, past its crease with the boss, the fill's cylinder went on over the
/// floor and the round was refused as `no ball of that radius stands there`.  The boss on the
/// fill's axis and either side of it: the ball stands its radius off both walls at every point,
/// and the field draws the same round.
#[test]
fn a_ball_smaller_than_the_fill_rolls_on_over_it() {
    for (x, big, r) in [(12.0, 2.0, 1.0), (14.0, 2.0, 1.0), (11.0, 2.0, 1.0), (12.5, 2.5, 1.5), (12.0, 2.5, 2.0),
        (14.0, 2.0, 0.3)] {
        let e = solved(&framed(&round_boss(x, -20.0, 6.0), big, &format!("round(r: {r}mm)")));
        let b = exported(&e, "part");
        let off = off_both(&b, x, big, r);
        assert!(off < 1e-5, "{x} {big} {r}: {off:e} off its walls");
        crate::common::rounds::field_is_the_kernels(&e, "part", [9.0, -29.0, 9.0], [x + 9.0, -11.0, 22.0], 0.05, 2000);
    }
}

/// Which statement comes first says nothing: `part` names the frame its fill made.  Off the fill's
/// axis each way, written the other way round.
#[test]
fn a_boss_rounded_onto_a_filled_edge_reads_alike_written_either_way() {
    for x in [14.0, 11.0] {
        let src = framed(&round_boss(x, -20.0, 6.0), 2.0, "round(r: 2mm)");
        let (round, rest) = src.rsplit_once("part.boss").unwrap();
        let turned = round.replace("filled :=", &format!("part.boss{rest}filled :="));
        close(props::volume(&exported(&solved(&turned), "part")), framed_volume(6.0, x, 2.0));
    }
}

/// **A square boss across a filled edge** (the twin the lowering builds as a ring, `tight_corners`'
/// pocket corner): its sides square to the fill's axis cross it on circles about it, so each round
/// there is the ring's stretch turned a quarter about the axis and closed into a quarter ball.  The
/// boss runs out to the frame's end: the L, its fill, the boss beyond them, the floor's runs along
/// each side (48), the wall's up each (13) and a quarter ball each side, `π r³ / 12`; the fill
/// under the boss and the run along its top against the wall cancel.
#[test]
fn a_square_boss_across_a_filled_edge_is_a_quarter_ball_each_side() {
    let src = framed(&quad_boss([[5.0, -25.0], [60.0, -25.0], [60.0, -15.0], [5.0, -15.0]]), 2.0, "round(r: 2mm)");
    let b = exported(&solved(&src), "part");
    let a = square_run(2.0);
    close(props::volume(&b), 36000.0 + 40.0 * a + 7500.0 + 2.0 * 48.0 * a + 2.0 * 13.0 * a + 2.0 * PI * 8.0 / 12.0);
    assert_eq!(kinds(&b).get("sphere"), Some(&2), "{:?}", kinds(&b));
}

/// **A flat-sided boss skewed 20° across the fill**: its sides run along the floor at a slant to
/// the fill's axis, so one side's floor run stops short of its crease's end (the standing ball's
/// patch in two) and the other's rolls on over the fill (a cylinder's stretch, its canal along the
/// side's line).  Built and exported; the field draws the kernel's boundary round the boss's foot,
/// point by point, up to below its top (where the run along its top against the wall ends on the
/// slanted sides, which is no round onto a round).
#[test]
fn a_flat_boss_skewed_across_a_filled_edge_is_the_fields() {
    let t = 20f64.to_radians().tan();
    let src = framed(&quad_boss([[5.0, -25.0], [20.0, -25.0 + 15.0 * t], [20.0, -15.0 + 15.0 * t], [5.0, -15.0]]), 2.0,
        "round(r: 2mm)");
    let e = solved(&src);
    let b = exported(&e, "part");
    assert_eq!(kinds(&b).get("sphere"), Some(&3), "{:?}", kinds(&b));
    crate::common::rounds::field_is_the_kernels(&e, "part", [9.0, -27.0, 9.0], [22.0, -8.0, 20.0], 0.05, 3000);
}

/// **A ball wider than the fill** never touches its face (no point stands its radius inside the
/// fill's concave side), and what none reaches runs along the fill without end, as round a pocket's
/// corner (`tight_corners`): refused, saying the ball's radius and the face's.  A millionth over,
/// and a tenth.
#[test]
fn a_ball_wider_than_the_fill_is_refused_saying_both_radii() {
    for r in ["2.000001", "2.1"] {
        let why = refused(&framed(&round_boss(12.0, -20.0, 6.0), 2.0, &format!("round(r: {r}mm)")));
        assert!(why.contains(&format!("of radius {r}, is larger than `")) && why.contains("curved round it to a radius \
            of 2: no ball of that radius touches it"), "{why}");
        // shown not to be there, so said to be no shape there is (#961)
        let e = solved(&framed(&round_boss(12.0, -20.0, 6.0), 2.0, &format!("round(r: {r}mm)")));
        assert!(e.sketch.field_meshed_ahead(crate::common::ent(&e, "part").i()).expect("not built").impossible, "{why}");
    }
}

/// **What is not built yet is refused, saying why**: a ball a hair under the fill's radius, rolled
/// round a spindle so short no section is carried past where the seams cut it off, on the fill's
/// axis and off it; the chamfer, whose flat closes the boss's side to a point over a stretch; and a
/// boss standing over the frame's end, the fill's meeting with it ending on the end's face, which
/// cuts across it, while the floor's run at its other end stops short of the ball's section (#994:
/// the dome cut across is built only where that end's vertex stands in its section).
#[test]
fn a_round_onto_a_round_not_built_yet_is_refused_saying_why() {
    let why = refused(&framed(&round_boss(12.0, -20.0, 6.0), 2.0, "round(r: 1.999mm)"));
    assert!(why.contains("cannot roll on past where `frame.floor` and `frame.wall` cut it off"), "{why}");
    let why = refused(&framed(&round_boss(14.0, -20.0, 6.0), 2.0, "round(r: 1.9mm)"));
    assert!(why.contains("its contact crosses their seam in another section than its edge does"), "{why}");
    let why = refused(&framed(&round_boss(12.0, -20.0, 6.0), 2.0, "chamfer(d: 2mm)"));
    assert!(why.contains("no stretch of a flat closing to a point is cut off yet"), "{why}");
    let why = refused(&framed(&round_boss(13.0, 5.5, 6.0), 2.0, "round(r: 2mm)"));
    assert!(why.contains("cuts across it: the run going on along `frame.floor` at its other end ends apart from its \
        section there: not built yet"), "{why}");
    // the boss's axis past the fill's seam: the ball leaves the floor for the fill short of the
    // floor's edge's end, which the fill, wider than the ball, lets it do
    let why = refused(&framed(&round_boss(15.0, -20.0, 6.0), 3.0, "round(r: 2.7mm)"));
    assert!(why.contains("hollow there to a radius of 3mm, it takes the ball over short of the edge's end, and a \
        round handed on so is not built yet") && !why.contains("no ball"), "{why}");
    // a canal that does not meet the floor's run in one section: the round said first, by its
    // radius and where it is
    let why = refused(&framed(&round_boss(14.0, -20.0, 6.0), 2.0, "round(r: 1.8mm)"));
    assert!(why.starts_with("the round of radius 1.8 mm near (") && why.contains("not built yet: two pieces joined at a \
        section share no face there"), "{why}");
}

/// **The convex twin**: a boss across an edge rounded convex (`taken`), whose face's offset away
/// from the material never closes — an ordinary ball rolled against a cylinder, its canal fitted,
/// glued to the ring on the top and the runs down the end.  Built where the boss's axis meets the
/// round's, each ball's contact on the seams at the stretch's ends; off it, where a rolled run's
/// contact crosses a seam in another section, the root is its whole crease's, the ball rolled on
/// from the boss's foot round to it again in one piece (#1154 item 2), the field's point by point.
#[test]
fn a_round_boss_across_a_convex_round_is_rolled() {
    let b = exported(&solved(&convex(58.0, 6.0, 2.0, "round(r: 2mm)")), "part");
    assert_eq!(kinds(&b).get("bspline"), Some(&2), "{:?}", kinds(&b));
    let e = solved(&convex(60.0, 6.0, 2.0, "round(r: 2mm)"));
    assert_eq!(kinds(&exported(&e, "part")).get("bspline"), Some(&2));
    crate::common::rounds::field_is_the_kernels(&e, "part", [51.0, -29.0, 0.0], [69.0, -11.0, 14.0], 0.05, 2000);
}

/// `rounds/onto_round.sv`, the case in the library: the issue's 2 against a boss of 6; and its
/// comment's edits, the boss moved off the fill's axis either way, and refused over 2.
#[test]
fn the_onto_round_example_is_its_closed_form() {
    let src = include_str!("../../examples/rounds/onto_round.sv");
    close(props::volume(&exported(&solved(src), "part")), framed_volume(6.0, 12.0, 2.0));
    for x in [14.0, 11.0] {
        let moved = src.replace("fix((12, -20)) o", &format!("fix(({x}, -20)) o"));
        close(props::volume(&exported(&solved(&moved), "part")), framed_volume(6.0, x, 2.0));
    }
    let why = refused(&src.replace("\nr := 2mm", "\nr := 2.5mm"));
    assert!(why.contains("of radius 2.5, is larger than"), "{why}");
}

/// A plate 120 × 80 × 20 with a pocket 100 × 60 cut 10 deep, its plan corners drawn round to 5 and
/// its floor filled `big` all round (`filled`: four runs and four stretches of torus), a round boss
/// `boss9` of radius 3 about `at` standing from z = 5 to 18, unioned, and rounded `big` into the
/// plate (`part.boss9 round(r: …) part.plate`, the issue's words).
fn tray(at: [f64; 2], big: f64) -> String {
    format!("unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds (round)\n\
        in std.top {{\n  a := point\n  b := point\n  c := point\n  d := point\n  fix((-60, -40)) a\n  \
        fix((60, -40)) b\n  fix((60, 40)) c\n  fix((-60, 40)) d\n  outline := face(a, b, c, d, -> close)\n  \
        p := point\n  q := point\n  s := point\n  t := point\n  fix((-50, -30)) p\n  fix((50, -30)) q\n  \
        fix((50, 30)) s\n  fix((-50, 30)) t\n  (south := line(p, q)) -> (se := round(r: 5mm)) (east := line(q, s)) -> \
        (ne := round(r: 5mm)) (north := line(s, t)) -> (nw := round(r: 5mm)) (west := line(t, p)) -> \
        (sw := round(r: 5mm)) close\n  mouth := face(south, se, east, ne, north, nw, west, sw)\n  \
        o := point\n  fix(({}, {})) o\n  b9 := circle(center: o) hint(r: 3)\n  radius(3mm) b9\n}}\n\
        plate := solid(std.solids.Prism(outline, from: 0mm, to: 20mm))\n\
        pocket := solid(std.solids.Prism(mouth, from: 10mm, to: 21mm))\n\
        pocket cut plate\n\
        filled := plate.pocket.far round(r: {big}mm) plate.pocket\n\
        part := solid(plate)\n\
        boss9 := solid(std.solids.Prism(face(b9), from: 5mm, to: 18mm))\n\
        boss9 union part\n\
        part.boss9 round(r: {big}mm) part.plate\n", at[0], at[1])
}

/// `tray`'s volume, the boss's axis `c` from the south wall: the plate less the pocket with its
/// corners, the floor's fill along each wall and turned round each corner (Pappus), and the boss's
/// own (`boss_terms`: 8 tall beyond the wall, its top at 18).
fn tray_volume(c: f64, r: f64) -> f64 {
    let big = 5.0;
    let a = big - r;
    let corner = 0.5 * PI * (r * (big * big - a * a) / 2.0 - a * PI * r * r / 4.0 - r * r * r / 3.0);
    let walls = 2.0 * (100.0 - 2.0 * big) + 2.0 * (60.0 - 2.0 * big);
    192000.0 - 10.0 * (6000.0 - 4.0 * big * big * (1.0 - PI / 4.0)) + 4.0 * corner + square_run(r) * walls
        + boss_terms(3.0, c, r, 8.0, 18.0)
}

/// **The issue's own shape**: a tray whose pocket's floor is filled all round, its plan corners
/// arcs — so the fill's smooth chain is runs and stretches of torus, which the field reads face by
/// face as it does a pocket's walls (`BodyFaces::bulging`) — and a boss standing anywhere across
/// its south wall, rounded into it, at the issue's 0.5 and at 2: on the fill's axis, farther from
/// the wall and nearer it; the closed form to 1e-9.
#[test]
fn a_boss_across_a_trays_filled_wall_is_its_closed_form() {
    for (c, r) in [(0.5, 0.5), (1.5, 0.5), (0.2, 0.5), (2.0, 2.0), (2.8, 2.0), (1.0, 2.0)] {
        let b = exported(&solved(&tray([7.0, -30.0 + c], r)), "part");
        close(props::volume(&b), tray_volume(c, r));
    }
}

/// Two drafted bars rounded `8` all over and crossed, `part`'s inside corners to be rounded `8`
/// (`last`, the statement that does; the cross without it, cut at `last`).
const CROSS: &str = "unit mm\nuse std\nuse std.solids\nuse std.solids (union)\nuse std.rounds (round)\n\
    in std.top {\n  long_foot := step(u: 60mm, v: -20mm) (ls := line) -> step(v: 20mm) (le := line) -> \
    step(u: -60mm) (ln := line) -> step(v: -20mm) (lw := line) -> close\n  \
    wide_foot := step(u: 20mm, v: -60mm) (ws := line) -> step(v: 60mm) (we := line) -> \
    step(u: -20mm) (wn := line) -> step(v: -60mm) (ww := line) -> close\n}\n\
    long := solid(std.solids.Drafted(long_foot, from: 0mm, to: 40mm, draft: 2deg))\n\
    wide := solid(std.solids.Drafted(wide_foot, from: 0mm, to: 40mm, draft: 2deg))\n\
    round(r: 8mm) long\nround(r: 8mm) wide\npart := solid(long)\nwide union part\n\
    part.wide round(r: 8mm) part.long\n";

/// A bar of `CROSS` less its rounds: drafted `2°` up from its foot `2a × 2b` at `z = 0` to `40`,
/// every face moved in `r`.  Rounded `r` all over, a convex bar is this core grown by a ball of `r`,
/// so a point outside is its distance from the core less `r` from the bar.  Its eight corners.
fn core(a: f64, b: f64, r: f64) -> [[f64; 3]; 8] {
    let (s, c) = 2f64.to_radians().sin_cos();
    // a wall `x cos + z sin = a cos` moved in `r`, at height `z`
    let at = |h: f64, z: f64| (h * c - r - z * s) / c;
    let mut out = [[0.0; 3]; 8];
    for (k, z) in [r, 40.0 - r].into_iter().enumerate() {
        let (x, y) = (at(a, z), at(b, z));
        for (j, [sx, sy]) in [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].into_iter().enumerate() {
            out[4 * k + j] = [sx * x, sy * y, z];
        }
    }
    out
}

/// A point's distance from a convex hexahedron given by its corners (`core`'s order).
fn from_core(p: [f64; 3], v: &[[f64; 3]; 8]) -> f64 {
    let quads = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
    quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
        .map(|[i, j, k]| dist(p, closest_on_triangle(p, v[i], v[j], v[k]).0)).fold(f64::INFINITY, f64::min)
}

/// The worst of how far each canal of `faces` stands off the fill of a cross whose bars' cores are
/// `cores` (`core`), rounded `r`: every point `r` along its normal from a centre `r` from the cross
/// — `2r` from the nearer core — on the fill's open side.  Over each net, inside its ends, where it
/// closes on a point and has no normal.
fn off_the_fill(faces: &[&gcs_core::brep::topo::Face], cores: &[[[f64; 3]; 8]], r: f64) -> f64 {
    let from_cores = |c: [f64; 3]| cores.iter().map(|v| from_core(c, v)).fold(f64::INFINITY, f64::min);
    let mut worst: f64 = 0.0;
    for f in faces {
        let [[u0, u1], [v0, v1]] = gcs_core::brep::query::domain(&f.surface).expect("a net's domain");
        for i in 1..40 {
            for j in 0..=12 {
                let uv = [u0 + (u1 - u0) * i as f64 / 40.0, v0 + (v1 - v0) * j as f64 / 12.0];
                let (q, n) = (f.surface.point(uv), f.surface.normal(uv).expect("a normal"));
                let off = [-1.0, 1.0].map(|s| (from_cores(add(q, scale(n, s * r))) - 2.0 * r).abs());
                worst = worst.max(off[0].min(off[1]));
            }
        }
    }
    worst
}

/// A bar of `CROSS` in the kernel: its foot `2a × 2b`, drafted and rounded `8` all over.
fn kernel_bar(a: f64, b: f64) -> gcs_core::brep::topo::Brep {
    use gcs_core::brep::build::{drafted, Profile, ProfileEdge};
    let p = [[-a, -b, 0.0], [a, -b, 0.0], [a, b, 0.0], [-a, b, 0.0]];
    let edges = (0..4).map(|k| ProfileEdge::Line { a: p[k], b: p[(k + 1) % 4] }).collect();
    let foot = Profile { origin: p[0], normal: [0.0, 0.0, 1.0], loops: vec![edges], names: Vec::new() };
    let sharp = drafted(&foot, 0.0, 40.0, 2f64.to_radians()).unwrap();
    let all: Vec<usize> = (0..sharp.edges().len()).collect();
    gcs_core::brep::rounds::rounded(&sharp, &all, 8.0, gcs_core::brep::geom::tolerance(sharp.size())).unwrap()
}

/// **A ball rolled on across the rounds of both its faces** (#1065's second item), in the kernel: a
/// drafted cross, both bars rounded 8 all over, a ball of 8 rolled along each inside crease from
/// the middle of its walls (`fillet::roll`).  The crease runs up into the crease between the bars'
/// top rounds and down into their bottom rounds', and comes to nothing at both ends, where the
/// rounds turn tangent to one another; the ball crosses onto each round where its contact crosses
/// the wall's seam, in another section than the crease's vertex (`fillet::rolls_on`), so each
/// corner is one canal over the whole crease, its knots at those crossings.  What a fill is,
/// independently of how it was built: every point of the canal `r` along its normal from a centre
/// `r` from the cross (`off_the_fill`).  The four corners alike, unioned into one valid solid, each
/// as much as the closing integrated on a grid apart from the kernel (459.4 to 459.7).
#[test]
fn a_ball_between_drafted_walls_rolls_on_into_their_rounds() {
    use gcs_core::brep::boolean::{combined, Op};
    use gcs_core::brep::geom::tolerance;
    let r = 8.0;
    let cross = combined(&kernel_bar(60.0, 20.0), &kernel_bar(20.0, 60.0), Op::Union, 0.0).unwrap();
    let tol = tolerance(cross.size());
    let c = 20.0 - 20.0 * 2f64.to_radians().tan();
    let cores = [core(60.0, 20.0, r), core(20.0, 60.0, r)];
    let mut filled = cross.clone();
    let mut fills = Vec::new();
    for (sx, sy) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let piece = gcs_core::brep::fillet::roll(&cross, [sx * c, sy * c, 20.0], r, tol).unwrap().piece;
        let canals: Vec<_> = piece.faces().iter().filter(|f| f.surface.kind() == "bspline").collect();
        assert_eq!(canals.len(), 1, "{:?}", kinds(&piece));
        let off = off_the_fill(&canals, &cores, r);
        assert!(off < 1e-7, "the canal stands {off:.2e} off the fill");
        fills.push(props::volume(&piece));
        filled = combined(&filled, &piece, Op::Union, 0.0).unwrap();
    }
    assert!(filled.check(tol).is_ok(), "{:?}", filled.check(tol));
    assert!((459.4..459.7).contains(&fills[0]), "a corner's fill {}", fills[0]);
    for f in &fills {
        close(*f, fills[0]);
    }
    close(props::volume(&filled), props::volume(&cross) + fills.iter().sum::<f64>());
}

/// **The same, written as a document** (brep-bench's fillet/drafted-cross-inside-corners-run-into-
/// its-rounds): `std.rounds` makes a region of each pair of faces along each crease — the walls',
/// the top rounds', the bottom rounds' — each its run's piece of the one canal, cut square to the
/// run where its crease goes on, so the regions meet on one surface (`roll_on` walks every run of a
/// crease from the same end).  Twelve canal faces, each off the fill by no more than the kernel's;
/// the part the kernel's cross filled.  Slow: the walls' region holds four corners' pieces and its
/// gate probes each.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a drafted cross's inside corners written as a document")]
fn a_drafted_crosss_inside_corners_run_on_into_its_rounds() {
    let r = 8.0;
    let part = exported(&solved(CROSS), "part");
    let canals: Vec<_> = part.faces().iter().filter(|f| f.surface.kind() == "bspline").collect();
    assert_eq!(canals.len(), 12, "{:?}", kinds(&part));
    let off = off_the_fill(&canals, &[core(60.0, 20.0, r), core(20.0, 60.0, r)], r);
    assert!(off < 1e-7, "a canal stands {off:.2e} off the fill");
    let (cut, _) = CROSS.rsplit_once("part.wide round").unwrap();
    let fill = (props::volume(&part) - props::volume(&exported(&solved(cut), "part"))) / 4.0;
    assert!((459.4..459.7).contains(&fill), "each corner's fill {fill}");
}

/// A block 40 × 20 × 10, its `near` face's edges with two sides rounded 1, each a round of its own
/// name, and the upright edge between those sides rounded 0.6, on between the two rounds.
const CORNERED: &str = "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.top {\n  p0 := point\n  \
    p1 := point\n  p2 := point\n  p3 := point\n  fix((0, 0)) p0\n  fix((40, 0)) p1\n  fix((40, 20)) p2\n  \
    fix((0, 20)) p3\n  s := line(p0, p1)\n  e := line(p1, p2)\n  n := line(p2, p3)\n  w := line(p3, p0)\n  \
    foot := face(s, e, n, w)\n}\n\
    block := solid(std.solids.Prism(foot, from: 0mm, to: 10mm))\n\
    aft := block.near round(r: 1mm) block.w\nrims := block.near round(r: 1mm) block.s\n\
    part := solid(block)\n\
    part.block.s round(r: 0.6mm) part.block.w\npart.block.aft round(r: 0.6mm) part.block.rims\n";

/// **Two rounds are rounded into one another by their names** (`foot round(r) rims`): an upright edge's
/// round goes on along the crease between the rounds of a block's top edges to the point where
/// both turn tangent into the top, the 3DBenchy's well at its transom's corners.  Out of the
/// block: the two rounds of 1, `(1 − π/4)(40 + 20)` less what both take at their corner,
/// `∫ (1 − √(1 − h²))² = 5/3 − π/2`, and what the ball of 0.6 takes, which the kernel's own test
/// holds to the opening (`rolled_on_seams`).
#[test]
fn a_round_goes_on_down_between_two_rounds_to_a_point() {
    use gcs_core::brep::{fillet::roll, geom::tolerance};
    let e = solved(CORNERED);
    let part = |name: &str| e.sketch.exact_solid(ent(&e, name).i()).unwrap();
    let (block, whole) = (part("block"), part("part"));
    whole.brep.check(1e-6).unwrap();
    let rounds = (1.0 - PI / 4.0) * 60.0 - (5.0 / 3.0 - PI / 2.0);
    close(props::volume(&block.brep), 8000.0 - rounds);
    // (asked for between the two rounds, where both stand `1 − √(1 − 0.7²)` in, 0.3 below the top)
    let own = 1.0 - (1.0f64 - 0.49).sqrt();
    let at = std::array::from_fn(|k| [own, own, 9.7][k] - block.origin[k]);
    let ball = roll(&block.brep, at, 0.6, tolerance(block.brep.size())).unwrap().piece;
    let left = props::volume(&whole.brep);
    let want = 8000.0 - rounds - props::volume(&ball);
    assert!((left - want).abs() < 1e-6, "{left} against {want}");
}

/// Two walls leaning `a` in x and `b` in y over 20, meeting over a base at the origin: the base's
/// edges with both rounded 1, each a round of its own name, and those two rounded into one another
/// 0.6.  Its base steps down 25 along, the reflex corner filled 2, so the smooth chain of the base,
/// its rounds and the walls bulges no one way (`BodyFaces::bulging`), as a boat's well's does.
fn leaning(a: f64, b: f64) -> String {
    let outline = |plane: &str, n: &str, points: &[[f64; 2]], names: &[&str]| {
        let mut s = format!("in std.{plane} {{\n");
        for (k, [x, y]) in points.iter().enumerate() {
            s += &format!("  {n}{k} := point\n  fix(({x}, {y})) {n}{k}\n");
        }
        let lines: Vec<String> = names.iter().enumerate()
            .map(|(k, name)| format!("({name} := line({n}{k}, {n}{}))", (k + 1) % names.len())).collect();
        s + &format!("  {} -> close\n  {n}_section := face({})\n}}\n", lines.join(" -> "), names.join(", "))
    };
    let along = outline("front", "p", &[[0.0, 0.0], [25.0, 0.0], [25.0, -10.0], [40.0, -10.0], [40.0, 20.0], [a, 20.0]],
        &["base", "step", "low", "end", "top", "aft"]);
    let across = outline("side", "q", &[[-b / 2.0, -10.0], [40.0, -10.0], [40.0, 20.0], [b, 20.0]],
        &["under", "far_side", "over", "side"]);
    format!("unit mm\nuse std\nuse std.solids (common)\nuse std.rounds (round)\n{along}{across}\
        long := solid(std.solids.Prism(p_section, from: -40mm, to: 40mm))\nblock := solid(long)\n\
        across := solid(std.solids.Prism(q_section, from: -50mm, to: 50mm))\nacross common block\n\
        foot := block.long.base round(r: 1mm) block.long.aft\nrims := block.long.base round(r: 1mm) block.across.side\n\
        block.long.base round(r: 2mm) block.long.step\n\
        part := solid(block)\npart.block.foot round(r: 0.6mm) part.block.rims\n")
}

/// **The field finds the ball's nearest centre where the steps to it swing** (`conditions::nearest`):
/// between two rounds of 1 a ball of 0.6 has its centre on offsets of radius 0.4, and from a point
/// farther than that from it each step onto their tangent planes swings past the centre as far as
/// the last, two points in turn for good; the nearest kept was then farther off, and the round read
/// where the ball reaches — a fifth of these points, by up to 0.38 mm, and the 3DBenchy's well
/// refused.  Where the ball just reaches a point the region says no less than 0.6 less the distance
/// to its nearest centre, found apart from the solver: the centres are common to two convex sets,
/// each a wedge of two planes 1 in, grown 0.4, and the nearest is Dykstra's projections in turn.
#[test]
fn the_field_reads_the_nearest_centre_between_two_rounds() {
    use gcs_core::space::{dot, sub, unit};
    type P = [f64; 3];
    let (big, r) = (1.0, 0.6);
    // onto the wedge of the planes through the origin of normals `m` and `n`, `big` in, grown `big − r`
    let onto = |c: P, m: P, n: P| -> P {
        let (s, t, g) = (dot(m, c) + big, dot(n, c) + big, dot(m, n));
        let (x, y) = ((s - g * t) / (1.0 - g * g), (t - g * s) / (1.0 - g * g));
        let (x, y) = if x > 0.0 && y > 0.0 { (x, y) } else if s > t { (s.max(0.0), 0.0) } else { (0.0, t.max(0.0)) };
        let q = sub(c, add(scale(m, x), scale(n, y)));
        let d = dist(q, c);
        if d <= big - r { c } else { add(q, scale(sub(c, q), (big - r) / d)) }
    };
    for (a, b) in [(-5.0, -3.0), (5.0, -5.0), (-5.0, 3.0)] {
        let e = solved(&leaning(a, b));
        let region = e.sketch.solids.iter().rposition(|s| s.name.ends_with(".taken")).unwrap();
        let field = gcs_core::solid::MaterialField::read(&e.sketch, region, 1e-10).unwrap();
        let (base, aft, side) = ([0.0, 0.0, -1.0], unit([-20.0, 0.0, a]), unit([0.0, -20.0, b]));
        let nearest = |p: P| {
            let (mut x, mut u, mut v) = (p, [0.0; 3], [0.0; 3]);
            for _ in 0..4000 {
                let from = add(x, u);
                let y = onto(from, base, aft);
                u = sub(from, y);
                let from = add(y, v);
                x = onto(from, base, side);
                v = sub(from, x);
            }
            dist(x, p)
        };
        let mut read = 0;
        for k in 0..512 {
            let at = |m: usize| 0.15 * (k / 8usize.pow(m as u32) % 8) as f64;
            let p = scale(add(scale(aft, at(0)), add(scale(side, at(1)), scale(base, at(2)))), -1.0);
            let far = nearest(p);
            if (0.42..0.595).contains(&far) {
                let says = field.side(p);
                assert!(says > r - far - 1e-6, "leaning {a}, {b} at {p:?}: {says}, the nearest centre {far} off");
                read += 1;
            }
        }
        assert!(read > 50, "{read} points read");
    }
}

/// **A crease and the rest of its meeting, both near** (#699): the boss's side `y = −15 + (x − 5)
/// tan 20°` meets the fill, the cylinder of radius 2 about `(12, 12)`, in an ellipse; the crease is
/// the quarter of it below `z = 12` and left of `x = 12`.  A point a hair above `z = 12`, by the
/// cylinder's axis, has a nearest point on the crease, 1.9620 off, and a nearer one on the ellipse
/// past the crease's end, 1.9503 off: it is not of the crease's fill (`distance(p, crease) <=
/// distance(p, meeting)`), and the field reads it outside; as far below `z = 12` the crease is the
/// nearer, and it reads it inside.
#[test]
fn a_point_nearer_the_meeting_past_the_creases_end_is_not_the_creases() {
    let t = 20f64.to_radians().tan();
    let src = framed(&quad_boss([[5.0, -25.0], [20.0, -25.0 + 15.0 * t], [20.0, -15.0 + 15.0 * t], [5.0, -15.0]]), 2.0,
        "round(r: 2mm)");
    let e = solved(&src);
    // the boss's third side with the fill's face, `filled[2][0]` of the last round (its solid's name
    // is `….2.….0.filled`)
    let fill = e.sketch.solids.iter().rposition(|s| {
        let at: Vec<&str> = s.name.rsplit('.').collect();
        at.len() > 3 && [at[0], at[1], at[3]] == ["filled", "0", "2"]
    }).unwrap();
    let field = gcs_core::solid::MaterialField::read(&e.sketch, fill, 1e-10).unwrap();
    let at = |a: f64| { let x = 12.0 + 2.0 * a.cos(); [x, -15.0 + (x - 5.0) * t, 12.0 + 2.0 * a.sin()] };
    let least = |p: [f64; 3], from: f64, to: f64| {
        (0..=20000).map(|i| dist(p, at(from + (to - from) * i as f64 / 20000.0))).fold(f64::INFINITY, f64::min)
    };
    let p = [11.771365070879133, -12.317406679877946, 12.007775866199498];
    let (crease, past) = (least(p, PI, 1.5 * PI), least(p, 0.5 * PI, PI));
    assert!((crease - 1.96203).abs() < 1e-5 && (past - 1.95035).abs() < 1e-5, "{crease}, {past}");
    assert!(field.side(p) > 0.0, "{}", field.side(p));
    let q = [p[0], p[1], 24.0 - p[2]];
    assert!(least(q, PI, 1.5 * PI) < least(q, 0.5 * PI, PI));
    assert!(field.side(q) < 0.0, "{}", field.side(q));
}
