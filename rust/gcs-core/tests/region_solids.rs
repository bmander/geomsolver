//! **A region is a solid** (§6.9, §6.21; #145 F2/F3): `solid(R)` is the points inside the set
//! `R` — its body applied to a hidden probe, each bound it puts there a term — built as one
//! revolution of its meridian region: exactly, as a field, and as facets.  Held to closed forms.
use gcs_core::mesh;
use gcs_core::program::Elaborated;
use gcs_core::solid::MaterialField;
use std::f64::consts::PI;

use crate::common::{ent, refused, text::solved};

/// The three readings of the solid the document calls `name`: its exact volume, its faceted
/// volume, and its field's sign at each of `points` (negative inside).
fn readings(e: &Elaborated, name: &str, points: &[[f64; 3]]) -> (f64, f64, Vec<f64>) {
    let s = ent(e, name).i();
    let x = e.sketch.exact_solid(s).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    let exact = gcs_core::brep::props::volume(&x.brep);
    let faceted = mesh::volume(&e.sketch.solid_boundary(s, 0.0));
    let field =
        MaterialField::read(&e.sketch, s, 1e-10).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    (exact, faceted, points.iter().map(|&p| field.side(p)).collect())
}

/// Held to `want` exactly, to its facets' sagitta, and in and out where `inside` and `outside`
/// say.
fn holds(e: &Elaborated, name: &str, want: f64, inside: &[[f64; 3]], outside: &[[f64; 3]]) {
    let points: Vec<[f64; 3]> = inside.iter().chain(outside).copied().collect();
    let (exact, faceted, sides) = readings(e, name, &points);
    assert!((exact - want).abs() <= 1e-9 * want, "`{name}` exactly: {exact} against {want}");
    assert!((faceted - want).abs() <= 2e-2 * want, "`{name}` faceted: {faceted} against {want}");
    for (k, (p, side)) in points.iter().zip(sides).enumerate() {
        assert_eq!(side < 0.0, k < inside.len(), "`{name}` at {p:?}: {side}");
    }
}

/// A point held at the origin, the axis up from it, and a plane at height 10 square to it.
const FRAME: &str = "unit mm\nuse std\nuse std.solids (cut)\nuse std.sets\nc := point hint((0, 0, 0))\nfix((0, 0, 0)) c\n\
                     t := point hint((0, 0, 1))\nfix((0, 0, 1)) t\nup := line(c, t)\n\
                     lu := axis hint(dir: (1, 0, 0))\nlv := axis hint(dir: (0, 1, 0))\n\
                     fix(dir == (1, 0, 0), origin == (0, 0, 10)) lu\n\
                     fix(dir == (0, 1, 0), origin == (0, 0, 10)) lv\nlid := plane(u: lu, v: lv)\n";

#[test]
fn a_ball_and_a_shell() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 5)\nsmall := std.sets.Ball(c, r: 3)\n\
                             ball := solid(big)\nskin := {{ p | p in big; p not in small }}\n\
                             shell := solid(skin)\n"));
    let ball = 4.0 / 3.0 * PI * 125.0;
    holds(&e, "ball", ball, &[[0.0, 0.0, 0.0], [4.0, 0.0, 0.0]], &[[6.0, 0.0, 0.0]]);
    holds(&e, "shell", 4.0 / 3.0 * PI * (125.0 - 27.0), &[[0.0, 4.0, 0.0]],
          &[[0.0, 0.0, 0.0], [0.0, 0.0, 6.0]]);
}

/// A cylinder between two planes, and a cone under one: their closed forms.
#[test]
fn a_capped_cylinder_and_a_cone() {
    let e = solved(&format!("{FRAME}tube := std.sets.Cylinder(up, r: 2)\n\
                             funnel := std.sets.Cone(up, half: 30deg)\n\
                             can := {{ p | p in tube; p distance(>= 0mm, along: n) std.top; p distance(<= 0mm, along: n) lid }}\n\
                             cup := {{ p | p in funnel; p distance(<= 0mm, along: n) lid }}\n\
                             tin := solid(can)\ncone := solid(cup)\n"));
    let outside = [[3.0, 0.0, 5.0], [0.0, 0.0, 11.0], [0.0, 0.0, -1.0]];
    holds(&e, "tin", PI * 4.0 * 10.0, &[[1.0, 0.0, 5.0]], &outside);
    let r = 10.0 * (30f64).to_radians().tan();
    let outside = [[4.0, 0.0, 5.0], [0.0, 0.0, -1.0]];
    holds(&e, "cone", PI * r * r * 10.0 / 3.0, &[[0.0, 0.0, 5.0]], &outside);
}

/// A cone met with a ball about its apex: a spherical sector, `2/3 π r³ (1 - cos h)`.
#[test]
fn a_spherical_sector() {
    let e = solved(&format!("{FRAME}funnel := std.sets.Cone(up, half: 30deg)\n\
                             big := std.sets.Ball(c, r: 5)\n\
                             sector := {{ p | p in funnel; p in big }}\n\
                             piece := solid(sector)\n"));
    let want = 2.0 / 3.0 * PI * 125.0 * (1.0 - (30f64).to_radians().cos());
    holds(&e, "piece", want, &[[0.0, 0.0, 3.0]], &[[0.5, 0.0, 6.0], [3.0, 0.0, 1.0]]);
}

/// A region solid is a solid like any: a body over it takes cuts.
#[test]
fn a_region_solid_is_material() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 5)\nsmall := std.sets.Ball(c, r: 3)\n\
                             ball := solid(big)\ncore := solid(small)\nbody := solid(ball)\n\
                             core cut body\n"));
    holds(&e, "body", 4.0 / 3.0 * PI * (125.0 - 27.0), &[[4.0, 0.0, 0.0]], &[[0.0, 0.0, 0.0]]);
}

/// What a region solid may be made of: judged where it is evaluated, on the solved drawing — a
/// cylinder without ends is refused; a ball off the axis is read in general position, point by
/// point (`region_general.rs`), no longer folded into a meridian.
#[test]
fn a_region_solid_is_bounded_on_one_axis() {
    let refused_as = |src: String, name: &str, why: &str| {
        let e = solved(&src);
        let m = gcs_core::solid::validate(&e.sketch, ent(&e, name).i()).expect_err(name);
        assert!(m.contains(why), "{m}");
    };
    let rod = format!("{FRAME}tube := std.sets.Cylinder(up, r: 2)\nrod := solid(tube)\n");
    refused_as(rod, "rod", "no end");
    let e = solved(&format!("{FRAME}d := point hint((1, 0, 0))\nfix((1, 0, 0)) d\n\
                             tube := std.sets.Cylinder(up, r: 2)\naway := std.sets.Ball(d, r: 1)\n\
                             odd := {{ p | p in tube; p in away }}\nbad := solid(odd)\n"));
    let bad = ent(&e, "bad").i();
    assert!(gcs_core::solid::region::meridian(&e.sketch, bad).is_err_and(|m| m.contains("off the region's axis")));
    assert!(gcs_core::solid::region::in_general(&e.sketch, bad));
    gcs_core::solid::validate(&e.sketch, bad).unwrap();
    let rail = format!("{FRAME}rail := {{ p | p in up; p distance(5) c }}\n\
                        r := solid(rail)\n");
    refused(&rail, "E040", "bounds nothing", "r := solid(rail)");
}

/// Two sets with declarations of their own in one body (two cones, each drawing the line from its
/// apex to the point): each use is applied under a prefix of its own, or the second cone's line
/// is named as the first's and never built.
#[test]
fn two_cones_in_one_region() {
    let e = solved(&format!("{FRAME}wide := std.sets.Cone(up, half: 30deg)\n\
                             narrow := std.sets.Cone(up, half: 15deg)\n\
                             shade := {{ p | p in wide; p not in narrow; p distance(<= 0mm, along: n) lid }}\n\
                             lamp := solid(shade)\n"));
    let (t30, t15) = ((30f64).to_radians().tan(), (15f64).to_radians().tan());
    let want = PI * 1000.0 * (t30 * t30 - t15 * t15) / 3.0;
    holds(&e, "lamp", want, &[[4.0, 0.0, 9.0]], &[[0.5, 0.0, 9.0], [7.0, 0.0, 9.0]]);
}

/// A region's number may be an unknown of the drawing, read once it is solved: a sphere whose
/// radius the point stated on it sets — and refused where nothing sets it.
#[test]
fn a_region_reads_an_unknown_the_drawing_solves() {
    let e = solved(&format!("{FRAME}q := point hint((4, 0, 3))\nfix((4, 0, 3)) q\n\
                             big := std.sets.Ball(c, r: hint(2mm))\nq in boundary(big)\n\
                             ball := solid(big)\n"));
    holds(&e, "ball", 4.0 / 3.0 * PI * 125.0, &[[4.5, 0.0, 0.0]], &[[5.5, 0.0, 0.0]]);
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: hint(2mm))\nball := solid(big)\n"));
    let m = gcs_core::solid::validate(&e.sketch, ent(&e, "ball").i()).expect_err("ball");
    assert!(m.contains("nothing determines"), "{m}");
}

/// A cone's half left to the drawing reads within the half turn its angle row spans, however far
/// past it the solve carries it: seeded at 400deg, the cone through a point 30deg off its axis is
/// the 30deg cone, as an unknown of the drawing and as a solid.
#[test]
fn a_cones_unknown_half_reads_within_a_half_turn() {
    let x = 10.0 * (30f64).to_radians().tan();
    let e = solved(&format!("{FRAME}q := point hint(({x:.17}, 0, 10))\nfix(({x:.17}, 0, 10)) q\n\
                             funnel := std.sets.Cone(up, half: hint(400deg))\nq in boundary(funnel)\n\
                             cup := {{ p | p in funnel; p distance(<= 0mm, along: n) lid }}\ncone := solid(cup)\n"));
    let half = e.sketch.params[e.sketch.free_vars["funnel.half"] as usize].value;
    assert!((half - 30.0).abs() < 1e-9, "{half}");
    holds(&e, "cone", PI * x * x * 10.0 / 3.0, &[[0.0, 0.0, 5.0]], &[[4.0, 0.0, 5.0]]);
}

/// **A body kept within a half-space moves no solid declared after it** (#953, D1 of #993's
/// review): `upper`, the ball kept above a plane, is made the body over `big` kept in common with
/// the half-space's region (`defined::trimmed`) — that region pushed past every solid the document
/// declares, never between `upper` and the next, so `ball`, declared after it, is still what
/// `cap`'s terms read: the cap of a ball of 10 above 5 (`πh²(3r − h)/3`), and the whole ball, not
/// `upper`'s half-space within a box.
#[test]
fn a_body_kept_within_a_half_space_moves_no_later_solid() {
    let head = "unit mm\nuse std\nuse std.sets\n\
                big := solid(std.sets.Ball(std.origin, r: 20mm))\n\
                part := solid(big)\n\
                upper := solid({ p | p in part; p distance(>= 10mm, along: n) std.top })\n\
                ball := solid(std.sets.Ball(std.origin, r: 10mm))\n";
    let e = solved(&format!("{head}cap := solid({{ p | p in ball; p distance(>= 5mm, along: n) \
                             std.top }})\n"));
    holds(&e, "upper", PI * 100.0 * 50.0 / 3.0, &[[0.0, 0.0, 15.0]], &[[0.0, 0.0, 5.0]]);
    holds(&e, "cap", PI * 25.0 * 25.0 / 3.0, &[[0.0, 0.0, 7.0]], &[[0.0, 0.0, 3.0], [0.0, 0.0, 12.0]]);
    let e = solved(&format!("{head}whole := solid({{ p | p in ball }})\n"));
    holds(&e, "whole", 4.0 / 3.0 * PI * 1000.0, &[[0.0, 0.0, -7.0]], &[[0.0, 0.0, 12.0]]);
}

/// The outline of a block 40 by 40, `x` and `y` from nothing, `r` and `b` meeting at (40, 0), and `lines`.
fn block_with(lines: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (cut, union)\nuse std.sets\nuse std.rounds (round, chamfer)\n\
             in std.top {{\n  loop := step(u: 40mm, v: 0mm) (r := line) -> step(v: 40mm) (b := line) ->\n    \
             step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n}}\n{lines}")
}

const BLOCK: &str = "block := solid(std.solids.Prism(face(loop), from: 0mm, to: 20mm))\n";
const HALF: &str = "half := solid({ q | q in block; std.origin distance(>= 15mm, along: std.x) q })\n";

/// **A rounded or chamfered body kept within a half-space is built** (#1869): the convex edge's fill
/// is lowered to nothing and written nowhere, and the half-space's node named it among the material
/// it is bounded by.  25 by 40 by 20 is left of the block, less the edge's own: `(1 − π/4) r²` a
/// length for a round, `d²/2` for a chamfer.  The round before the trim, on the body beneath the
/// one trimmed, within a slab, and on the trimmed body itself; and the far side, which holds none
/// of the round.
#[test]
fn a_rounded_body_is_kept_within_a_half_space() {
    let round = 20.0 * 25.0 * (1.0 - PI / 4.0);
    let left = 25.0 * 40.0 * 20.0;
    let slab = HALF.replace(">= 15mm", "in: (15mm, 100mm)");
    let (inside, outside) = ([[16.0, 1.0, 10.0], [36.0, 4.0, 10.0]], [[14.0, 1.0, 10.0], [39.8, 0.2, 10.0]]);
    for (lines, want) in [
        (format!("{BLOCK}block.r round(r: 5mm) block.b\n{HALF}"), left - round),
        (format!("{BLOCK}block.r chamfer(d: 5mm) block.b\n{HALF}"), left - 20.0 * 12.5),
        (format!("{BLOCK}block.r round(r: 5mm) block.b\n{slab}"), left - round),
        (format!("{}raw.r round(r: 5mm) raw.b\nblock := solid(raw)\n{HALF}", BLOCK.replace("block", "raw")),
         left - round),
        (format!("{BLOCK}{HALF}half.block.r round(r: 5mm) half.block.b\n"), left - round),
    ] {
        let e = solved(&block_with(&lines));
        holds(&e, "half", want, &inside, &outside);
    }
    let low = HALF.replace(">= 15mm", "<= 15mm");
    let e = solved(&block_with(&format!("{BLOCK}block.r round(r: 5mm) block.b\n{low}")));
    holds(&e, "half", 15.0 * 40.0 * 20.0, &[[14.0, 1.0, 10.0]], &[[16.0, 1.0, 10.0]]);
}

/// **A body whose rounds are balls rolled is kept within a half-space** (#1869): two bosses leaning
/// out of the block, each foot's fill rolled along an ellipse.  The two are built as one, which the
/// second is no node beside; and rounded once trimmed, the fills go on after the half-space and are
/// none of the material it is bounded by.  Nothing of a boss reaches the plane, so what is left is
/// the whole less the 15 by 40 by 20 beyond it, and either order says one solid.
#[test]
fn rolled_rounds_are_kept_within_a_half_space() {
    let boss = |name: &str, y: f64| format!(
        "{name}a := point hint((20, {y}, 10))\n{name}b := point hint((26, {y}, 30))\n\
         fix((20, {y}, 10)) {name}a\nfix((26, {y}, 30)) {name}b\n{name}x := line({name}a, {name}b)\n\
         {name} := solid({{ q | q in std.sets.Cylinder({name}x, r: 4mm); \
         {name}a distance(in: (0mm, 40mm), along: {name}x) q }})\n");
    let base = BLOCK.replace("block", "base");
    let drawn = format!("{base}{}{}block := solid(base)\nboss union block\nknob union block\n",
                        boss("boss", 10.0), boss("knob", 30.0));
    let rounds = "block.boss round(r: 1mm) block.base.near\nblock.knob round(r: 1mm) block.base.near\n";
    let volume = |lines: &str, name: &str| {
        let e = solved(&block_with(&format!("{drawn}{lines}")));
        let x = e.sketch.exact_solid(ent(&e, name).i()).unwrap_or_else(|m| panic!("`{name}`: {m}\n{lines}"));
        gcs_core::brep::props::volume(&x.brep)
    };
    let sharp = volume("", "block");
    let whole = volume(rounds, "block");
    assert!(whole > sharp + 5.0, "the fills are there: {whole} over {sharp}");
    let want = whole - 15.0 * 40.0 * 20.0;
    let before = volume(&format!("{rounds}{HALF}"), "half");
    let after = volume(&format!("{HALF}{}", rounds.replace("block", "half.block")), "half");
    assert!((before - want).abs() < 1e-6 * want, "rounded, then trimmed: {before} against {want}");
    assert!((after - want).abs() < 1e-6 * want, "trimmed, then rounded: {after} against {want}");
}

/// **A rounded or chamfered body is kept with a cylinder too** (#1869 and #1870 together): the set
/// ended by the body's material reads it as a half-space does, a convex edge's fill no part of it.
/// The cylinder stands on the block's corner, a quarter of it within; and the rolled feet of two
/// bosses, rounded before the cut and after it.
#[test]
fn a_rounded_body_is_kept_with_a_cylinder() {
    let part = |set: &str| format!("part := solid({{ q | q in block; q {set} std.sets.Cylinder(std.z, r: 20mm) }})\n");
    let (whole, quarter) = (40.0 * 40.0 * 20.0, PI * 400.0 / 4.0 * 20.0);
    let (round, flat) = (20.0 * 25.0 * (1.0 - PI / 4.0), 20.0 * 12.5);
    let (near, far) = ([[5.0, 5.0, 10.0]], [[30.0, 30.0, 10.0], [36.0, 4.0, 10.0]]);
    for (word, less) in [("round(r: 5mm)", round), ("chamfer(d: 5mm)", flat)] {
        let e = solved(&block_with(&format!("{BLOCK}block.r {word} block.b\n{}", part("not in"))));
        holds(&e, "part", whole - quarter - less, &far, &near);
        let e = solved(&block_with(&format!("{BLOCK}block.r {word} block.b\n{}", part("in"))));
        holds(&e, "part", quarter, &near, &far);
        let e = solved(&block_with(&format!("{BLOCK}{}part.block.r {word} part.block.b\n", part("not in"))));
        holds(&e, "part", whole - quarter - less, &far, &near);
    }
    let boss = |name: &str, y: f64| format!(
        "{name}a := point hint((20, {y}, 10))\n{name}b := point hint((26, {y}, 30))\n\
         fix((20, {y}, 10)) {name}a\nfix((26, {y}, 30)) {name}b\n{name}x := line({name}a, {name}b)\n\
         {name} := solid({{ q | q in std.sets.Cylinder({name}x, r: 4mm); \
         {name}a distance(in: (0mm, 40mm), along: {name}x) q }})\n");
    let drawn = format!("{}{}{}block := solid(base)\nboss union block\nknob union block\n",
                        BLOCK.replace("block", "base"), boss("boss", 10.0), boss("knob", 30.0));
    let rounds = "block.boss round(r: 1mm) block.base.near\nblock.knob round(r: 1mm) block.base.near\n";
    let cut = part("not in").replace("20mm", "12mm");
    let volume = |lines: &str, name: &str| {
        let e = solved(&block_with(&format!("{drawn}{lines}")));
        let x = e.sketch.exact_solid(ent(&e, name).i()).unwrap_or_else(|m| panic!("`{name}`: {m}\n{lines}"));
        gcs_core::brep::props::volume(&x.brep)
    };
    let want = volume(rounds, "block") - PI * 144.0 / 4.0 * 20.0;
    let before = volume(&format!("{rounds}{cut}"), "part");
    let after = volume(&format!("{cut}{}", rounds.replace("block", "part.block")), "part");
    assert!((before - want).abs() < 1e-6 * want, "rounded, then cut: {before} against {want}");
    assert!((after - want).abs() < 1e-6 * want, "cut, then rounded: {after} against {want}");
}

/// **A half-space's node refused is said by its solid** (#1869): no document reaches it, so a
/// body is made of what a convex edge's fill is lowered to, nothing, and asked for: its half-space,
/// asked for alone, has no end and is refused as that (#1966).  The name is what its statement is
/// found by (`program::refusal_site`).
#[test]
fn a_half_space_with_no_material_is_said_by_its_solid() {
    use gcs_core::model::SolidDef;
    let mut e = solved(&block_with(&format!("{BLOCK}block.r round(r: 5mm) block.b\n{HALF}")));
    let (block, half) = (ent(&e, "block").i(), ent(&e, "half").i());
    let SolidDef::Body { on, .. } = &e.sketch.solids[block].def else { panic!("`block` is a body") };
    let fill = on[0];
    let SolidDef::Body { stock, bound, .. } = &mut e.sketch.solids[half].def else { panic!("`half` is a body") };
    *stock = fill;
    let region = bound[0] as usize;
    let why = e.sketch.exact_solid(half).err().expect("bounded by nothing");
    assert!(why.starts_with("`half`: ") && why.contains("no material"), "{why}");
    let why = e.sketch.exact_solid(region).err().expect("a half-space alone");
    assert!(why.starts_with("`half` has no end"), "{why}");
}

/// A ring of bore 10 and rim 40, and a square block 60 across, both 20 high from the page's
/// ground up, with a line up the z from the origin and one down it.
const KEPT: &str = "unit mm\nuse std\nuse std.solids\nuse std.sets\nin std.front {\n  \
    sec := step(u: 40mm, v: 0mm) (under := line) -> step(v: 20mm) (rim := line) ->\n    \
    step(u: 10mm) (top := line) -> step(v: 0mm) (bore := line) -> close\n  \
    o := point\n  t := point\n  b := point\n}\nfix((0, 0)) o\nfix((0, 30)) t\nfix((0, -30)) b\n\
    up := line(o, t)\ndown := line(o, b)\n\
    in std.top {\n  sq := step(u: -30mm, v: -30mm) (l1 := line) -> step(u: 30mm) (l2 := line) ->\n    \
    step(v: 30mm) (l3 := line) -> step(u: -30mm) (l4 := line) -> close\n}\n\
    ring := solid(std.solids.Revolution(face(sec), about: std.z))\n\
    block := solid(std.solids.Prism(face(sq), from: 0mm, to: 20mm))\n\
    shaft := std.sets.Cylinder(std.z, r: 20mm)\ndrill := std.sets.Cylinder(std.x, r: 8mm)\n\
    ball := std.sets.Ball(std.origin, r: 30mm)\nsmall := std.sets.Ball(std.origin, r: 15mm)\n\
    sink := std.sets.Cone(up, half: 60deg)\npit := std.sets.Cone(up, half: 45deg)\n\
    wide := std.sets.Cone(down, half: 120deg)\n\
    low := std.sets.HalfSpace(std.origin, std.z, d: 5mm)\n";

/// `KEPT` and `part`, `body`'s points where `terms` hold: held to `want`, its material's side of
/// each of the two points said.
fn kept(body: &str, terms: &str, want: f64, inside: [f64; 3], outside: [f64; 3]) {
    let e = solved(&format!("{KEPT}part := solid({{ q | q in {body}; {terms} }})\n"));
    holds(&e, "part", want, &[inside], &[outside]);
}

/// **A body less a cylinder, a ball or a cone, or in common with one, is ended by its own
/// material** (#1870, `defined::kept_endless`): a set with no end of its own kept with a ring or
/// a block, each against its volume by hand.  Refused through 0.400: "has no end".
#[test]
fn a_body_kept_with_a_set_of_no_end_is_ended_by_its_own_material() {
    let ring = PI * (1600.0 - 100.0) * 20.0;
    // a cylinder on the ring's axis: one wall of it each way
    kept("ring", "q not in shaft", PI * 1200.0 * 20.0, [30.0, 0.0, 10.0], [15.0, 0.0, 10.0]);
    kept("ring", "q in shaft", PI * 300.0 * 20.0, [15.0, 0.0, 10.0], [30.0, 0.0, 10.0]);
    // the ball of 30 over the ring: `∫ π(900 − z² − 100) dz` from 0 to 20
    let ball = PI * (800.0 * 20.0 - 8000.0 / 3.0);
    kept("ring", "q in ball", ball, [20.0, 0.0, 5.0], [35.0, 0.0, 5.0]);
    kept("ring", "q not in ball", ring - ball, [35.0, 0.0, 5.0], [20.0, 0.0, 5.0]);
    // the cone `r ≤ √3 z`, past the bore from `z₀ = 10/√3`: `∫ π(3z² − 100) dz` to 20
    let z0 = 10.0 / 3f64.sqrt();
    let cone = PI * (8000.0 - z0.powi(3) - 100.0 * (20.0 - z0));
    kept("ring", "q in sink", cone, [15.0, 0.0, 15.0], [30.0, 0.0, 5.0]);
    kept("ring", "q not in sink", ring - cone, [30.0, 0.0, 5.0], [15.0, 0.0, 15.0]);
    // a cone wider than square is all but the one the other way
    kept("ring", "q in wide", ring - cone, [30.0, 0.0, 5.0], [15.0, 0.0, 15.0]);
    kept("ring", "q not in wide", cone, [15.0, 0.0, 15.0], [30.0, 0.0, 5.0]);
}

/// The same across the ring's axis, and of a prism.
#[test]
fn a_set_of_no_end_across_the_axis_or_of_a_prism_is_ended_too() {
    // half the drill lies over the ground: at `y = 8 sin t` it is `8 cos t` high and as long as
    // the ring is there, both sides of the bore (Simpson's rule, smooth in `t`)
    let at = |t: f64| {
        let (y, c) = (8.0 * t.sin(), 8.0 * t.cos());
        c * c * 2.0 * ((1600.0 - y * y).sqrt() - (100.0 - y * y).sqrt())
    };
    let (n, h) = (2000, PI / 2000.0);
    let drill: f64 = (0..=n).map(|k| {
        let w = if k == 0 || k == n { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 };
        w * at(-PI / 2.0 + k as f64 * h)
    }).sum::<f64>() * h / 3.0;
    kept("ring", "q in drill", drill, [25.0, 0.0, 4.0], [25.0, 0.0, 12.0]);
    kept("ring", "q not in drill", PI * 1500.0 * 20.0 - drill, [25.0, 0.0, 12.0], [25.0, 0.0, 4.0]);
    let block = 60.0 * 60.0 * 20.0;
    let shaft = PI * 400.0 * 20.0;
    kept("block", "q in shaft", shaft, [0.0, 0.0, 10.0], [25.0, 0.0, 10.0]);
    kept("block", "q not in shaft", block - shaft, [25.0, 0.0, 10.0], [0.0, 0.0, 10.0]);
    let drill = PI * 32.0 * 60.0;
    kept("block", "q in drill", drill, [25.0, 0.0, 4.0], [25.0, 0.0, 12.0]);
    kept("block", "q not in drill", block - drill, [25.0, 0.0, 12.0], [25.0, 0.0, 4.0]);
    let dome = 2.0 / 3.0 * PI * 3375.0;
    kept("block", "q not in small", block - dome, [25.0, 0.0, 4.0], [5.0, 0.0, 4.0]);
    let pit = PI * 8000.0 / 3.0;
    kept("block", "q in pit", pit, [0.0, 0.0, 10.0], [25.0, 0.0, 10.0]);
    kept("block", "q not in pit", block - pit, [25.0, 0.0, 10.0], [0.0, 0.0, 10.0]);
}

/// Several such sets together, half-spaces among them; and one that holds all of the body, or
/// clears it, takes nothing.
#[test]
fn sets_of_no_end_are_kept_together() {
    kept("ring", "q not in shaft; q in low", PI * 1200.0 * 5.0, [30.0, 0.0, 3.0], [30.0, 0.0, 10.0]);
    kept("ring", "q in shaft; q in low", PI * 300.0 * 5.0, [15.0, 0.0, 3.0], [30.0, 0.0, 3.0]);
    kept("ring", "q in shaft; q not in low", PI * 300.0 * 15.0, [15.0, 0.0, 10.0], [15.0, 0.0, 3.0]);
    kept("ring", "q distance(>= 15mm) std.z; q distance(<= 25mm) std.z", PI * 400.0 * 20.0,
         [20.0, 0.0, 10.0], [30.0, 0.0, 10.0]);
    let ring = PI * 1500.0 * 20.0;
    kept("ring", "q in std.sets.Cylinder(std.z, r: 60mm)", ring, [30.0, 0.0, 10.0], [5.0, 0.0, 10.0]);
    kept("ring", "q not in std.sets.Cylinder(std.z, r: 5mm)", ring, [30.0, 0.0, 10.0], [5.0, 0.0, 10.0]);
    // terms that close a region of their own are that region, as they were
    kept("ring", "q not in shaft; q in std.sets.Cylinder(std.z, r: 60mm); q in low; \
                  q distance(>= -5mm, along: n) std.top", PI * 1200.0 * 5.0,
         [30.0, 0.0, 3.0], [15.0, 0.0, 3.0]);
}

/// A set that holds none of the body leaves nothing, as a half-space clear of it does (`solventc`
/// refuses to write it: "leaves no material"); and one kept with no body is still refused for
/// having no end.
#[test]
fn a_set_of_no_end_holding_nothing_is_empty_and_with_no_body_is_refused() {
    for terms in ["q in std.sets.Cylinder(std.z, r: 5mm)", "q not in std.sets.Cylinder(std.z, r: 60mm)"] {
        let e = solved(&format!("{KEPT}part := solid({{ q | q in ring; {terms} }})\n"));
        let x = e.sketch.exact_solid(ent(&e, "part").i()).unwrap();
        assert!(x.brep.faces().is_empty(), "{terms}: {} faces", x.brep.faces().len());
    }
    for set in ["q not in shaft", "q in shaft", "q not in ball", "q in sink", "q in ring or q in shaft",
                // outside a body too (#1968)
                "q not in ring; q not in shaft", "q not in ring"] {
        let e = solved(&format!("{KEPT}part := solid({{ q | {set} }})\n"));
        let m = gcs_core::solid::validate(&e.sketch, ent(&e, "part").i()).expect_err(set);
        assert!(m.contains("no end"), "{set}: {m}");
    }
}

/// How far `(rho, z)`, off and along the axis from the apex, lies from the cone of half angle `half`
/// (less than square) about it: below nothing within, its distance from the generator either way.
/// Measured to the generator, a ray, and never read of the surfaces a grown cone is built on.
fn from_cone(half: f64, rho: f64, z: f64) -> f64 {
    let (s, c) = half.sin_cos();
    let along = (rho * s + z * c).max(0.0);
    let off = (rho - along * s).hypot(z - along * c);
    if rho * c < z * s { -off } else { off }
}

/// What the ring from `bore` to `rim`, from the ground 20 up, holds of the points at most `g` outside
/// the cone of half angle `half` with its apex `apex` up the axis, opening up or (`up` false) down.
/// Each level's radius is found by halving on `from_cone`; the disc's area is quadratic in the height
/// between the levels where it changes its rule, so Simpson's rule over each such stretch is exact.
fn ring_within(apex: f64, up: bool, half: f64, g: f64, bore: f64, rim: f64) -> f64 {
    // heights along the axis the cone opens, from its apex
    let (lo, hi) = if up { (-apex, 20.0 - apex) } else { (apex - 20.0, apex) };
    let halved = |mut within: f64, mut out: f64, f: &dyn Fn(f64) -> bool| {
        for _ in 0..200 {
            let m = 0.5 * (within + out);
            if f(m) { within = m } else { out = m }
        }
        0.5 * (within + out)
    };
    let radius = |z: f64| {
        if from_cone(half, 0.0, z) > g { return 0.0 }
        halved(0.0, 1e6, &|r| from_cone(half, r, z) <= g)
    };
    // where the set begins on the axis, where the ball leaves off, where it crosses either wall
    let pole = if g > 0.0 { -g } else { -g / half.sin() };
    let mut levels = vec![lo, hi, pole, -g.max(0.0) * half.sin()];
    levels.extend([bore, rim].map(|wall| halved(1e7, pole, &|z| radius(z) >= wall)));
    levels.retain(|z| (lo..=hi).contains(z));
    levels.sort_by(f64::total_cmp);
    let area = |z: f64| PI * (radius(z).clamp(bore, rim).powi(2) - bore * bore);
    levels.windows(2).map(|w| {
        (w[1] - w[0]) / 6.0 * (area(w[0]) + 4.0 * area(0.5 * (w[0] + w[1])) + area(w[1]))
    }).sum()
}

/// The ring about the z from `bore` to `rim`, 20 high, and a cone with its apex `apex` up the z.
fn ringed(apex: f64, up: bool, half: f64, bore: f64, rim: f64) -> String {
    let to = if up { apex + 10.0 } else { apex - 10.0 };
    format!("unit mm\nuse std\nuse std.solids\nuse std.sets\nin std.front {{\n  \
        sec := step(u: {rim}mm, v: 0mm) (under := line) -> step(v: 20mm) (wall := line) ->\n    \
        step(u: {bore}mm) (top := line) -> step(v: 0mm) (bore := line) -> close\n  \
        tip := fix((0mm, {apex}mm)) point\n  to := fix((0mm, {to}mm)) point\n  \
        ax := line(tip, to)\n}}\nring := solid(std.solids.Revolution(face(sec), about: std.z))\n\
        pitch := std.sets.Cone(ax, half: {half}deg)\n")
}

/// `name` of `e` held to `want`, and at points all through the ring its field's sign to that of
/// `within`, a distance off the axis and up it, below nothing in the solid.
fn ring_holds(e: &Elaborated, name: &str, want: f64, bore: f64, rim: f64,
              within: &dyn Fn(f64, f64) -> f64) {
    let (mut inside, mut outside) = (Vec::new(), Vec::new());
    for i in 0..9 {
        for j in 0..9 {
            let (r, z) = (bore + (rim - bore) * (i as f64 + 0.5) / 9.0, 20.0 * (j as f64 + 0.5) / 9.0);
            let (turn, d) = (0.7 * (i * 9 + j) as f64, within(r, z));
            let p = [r * turn.cos(), r * turn.sin(), z];
            if d < -1e-6 { inside.push(p) } else if d > 1e-6 { outside.push(p) }
        }
    }
    holds(e, name, want, &inside, &outside);
}

/// **A body kept with a cone grown is ended by its own material** (#1896): the cone grown, a cone
/// further back rounded by a ball about its apex, and its outside grown, all but the cone further
/// along, each kept within and outside — the apex above the ring, as #1896 draws it, and in the
/// body, under it and on its face; the growth nothing, little and past the body's size; the cone
/// narrow, square and wider.  Refused through 0.401: "has no end".
#[test]
fn a_body_kept_with_a_cone_grown_is_ended_by_its_own_material() {
    for (apex, up, half, g, bore, rim) in [
        (30.0, false, 80.0, 3.0, 40.0, 90.0),   // #1896
        (8.0, true, 45.0, 3.0, 0.0, 40.0),      // the apex in the body
        (8.0, false, 45.0, 3.0, 0.0, 40.0),
        (0.0, true, 60.0, 4.0, 0.0, 40.0),      // on its face
        (20.0, true, 60.0, 4.0, 0.0, 40.0),     // on the far one: only the ball reaches in
        (-2.0, true, 30.0, 3.0, 0.0, 40.0),     // under it, the ball showing
        (23.0, true, 50.0, 5.0, 2.0, 30.0),     // over it, opening away
        (-9.0, true, 30.0, 5.0, 5.0, 30.0),     // under it, the cone alone
        (8.0, true, 45.0, 0.0, 0.0, 40.0),      // by nothing
        (8.0, true, 45.0, 0.001, 0.0, 40.0),    // by a little
        (110.0, true, 45.0, 100.0, 0.0, 20.0),  // past the body's size
        (8.0, true, 120.0, 3.0, 0.0, 40.0),     // wider than square
        (12.0, false, 100.0, 4.0, 5.0, 40.0),
        (8.0, true, 90.0, 3.0, 0.0, 40.0),      // square, a half-space
    ] {
        let part = |name: &str, set: &str| format!("{name} := solid({{ q | q in ring; q {set} }})\n");
        let e = solved(&format!("{}grown := {{ q | q distance(<= {g}mm) pitch }}\n\
            thin := {{ q | q distance(<= {g}mm) {{ r | r not in pitch }} }}\n{}{}{}{}",
            ringed(apex, up, half, bore, rim), part("a", "in grown"), part("b", "not in grown"),
            part("c", "in thin"), part("d", "not in thin")));
        let whole = PI * (rim * rim - bore * bore) * 20.0;
        // how far a point is from the cone, one wider than square all but the one the other way
        let s = if up { 1.0 } else { -1.0 };
        let half = half.to_radians();
        let square = (half - PI / 2.0).abs() < 1e-9;
        let from = |r: f64, z: f64| {
            let z = s * (z - apex);
            if square {
                -z
            } else if half < PI / 2.0 {
                from_cone(half, r, z)
            } else {
                -from_cone(PI - half, r, -z)
            }
        };
        let most = |g: f64| {
            if square {
                let reached = if up { 20.0 - (apex - g) } else { apex + g };
                whole * reached.clamp(0.0, 20.0) / 20.0
            } else if half < PI / 2.0 {
                ring_within(apex, up, half, g, bore, rim)
            } else {
                whole - ring_within(apex, !up, PI - half, -g, bore, rim)
            }
        };
        let hold = |name: &str, want: f64, within: &dyn Fn(f64, f64) -> f64|
            ring_holds(&e, name, want, bore, rim, within);
        hold("a", most(g), &|r, z| from(r, z) - g);
        hold("b", whole - most(g), &|r, z| g - from(r, z));
        hold("c", whole - most(-g), &|r, z| -g - from(r, z));
        hold("d", most(-g), &|r, z| from(r, z) + g);
    }
}

/// The grown cone used twice, by two solids and by two terms of one, and beside a half-space and a
/// cylinder; a set of no end over a cone grown that nothing keeps is refused in the words it was, and
/// a cone cut by a plane, which is no cone grown, has no surface a distance is measured from.
#[test]
fn a_cone_grown_is_kept_with_other_sets_and_alone_has_no_end() {
    let drawn = format!("{}grown := {{ q | q distance(<= 3mm) pitch }}\n\
        less := {{ q | q distance(<= 2mm) {{ r | r not in pitch }} }}\n\
        low := std.sets.HalfSpace(std.origin, std.z, d: 15mm)\n\
        shaft := std.sets.Cylinder(std.z, r: 60mm)\n", ringed(30.0, false, 80.0, 40.0, 90.0));
    let most = |g: f64, bore: f64, rim: f64| ring_within(30.0, false, 80f64.to_radians(), g, bore, rim);
    let from = |r: f64, z: f64| from_cone(80f64.to_radians(), r, 30.0 - z);
    // a skin 3 out of the cone and 2 into it; the same twice over; outside a shaft
    let e = solved(&format!("{drawn}skin := solid({{ q | q in ring; q in grown; q in less }})\n\
        twice := solid({{ q | q in ring; q in grown; q in less; q in grown }})\n\
        out := solid({{ q | q in ring; q in grown; q not in shaft }})\n\
        cap := solid({{ q | q in ring; q not in grown; q not in low }})\n"));
    let skin = most(3.0, 40.0, 90.0) - most(-2.0, 40.0, 90.0);
    for name in ["skin", "twice"] {
        ring_holds(&e, name, skin, 40.0, 90.0, &|r, z| (from(r, z) - 3.0).max(-2.0 - from(r, z)));
    }
    ring_holds(&e, "out", most(3.0, 60.0, 90.0), 40.0, 90.0, &|r, z| (from(r, z) - 3.0).max(60.0 - r));
    // what is beyond the cone grown is over the 15 already: its surface comes down to 17.2 at the rim
    ring_holds(&e, "cap", PI * 6500.0 * 20.0 - most(3.0, 40.0, 90.0), 40.0, 90.0,
               &|r, z| (3.0 - from(r, z)).max(15.0 - z));
    for set in ["q in grown", "q not in grown", "q in less", "q not in less", "q in grown; q in less"] {
        let e = solved(&format!("{drawn}part := solid({{ q | {set} }})\n"));
        let m = gcs_core::solid::validate(&e.sketch, ent(&e, "part").i()).expect_err(set);
        assert!(m.contains("`part` has no end: bound it all round (a ball, two planes, …)"), "{set}: {m}");
    }
    refused(&format!("{drawn}cut := {{ q | q in pitch; q in low }}\n\
                      part := solid({{ q | q in ring; q distance(<= 3mm) cut }})\n"),
            "E040", "is a region, with no surface to measure from",
            "{ q | q in ring; q distance(<= 3mm) cut }");
}

/// The same aslant in a block, which shares no axis with it: the block's upright lines each cut
/// where the distance from the cone is the growth, 200 by 200 of them.  The cone opens up and away
/// from an apex in the block, and the points its ball reaches lie behind it.
#[test]
fn a_block_kept_with_a_cone_grown_aslant() {
    let (apex, d, half, g) = ([10.0, 0.0, 8.0], [-0.8, 0.0, 0.6], 40f64.to_radians(), 5.0);
    let from = |p: [f64; 3]| {
        let q = [p[0] - apex[0], p[1] - apex[1], p[2] - apex[2]];
        let along: f64 = (0..3).map(|k| q[k] * d[k]).sum();
        from_cone(half, (0..3).map(|k| (q[k] - along * d[k]).powi(2)).sum::<f64>().sqrt(), along)
    };
    // the length of the upright at `(x, y)` within `g`: the set is convex, so its least parts the two
    let chord = |x: f64, y: f64, g: f64| {
        let f = |z: f64| from([x, y, z]) - g;
        let (mut a, mut b) = (0.0, 20.0);
        for _ in 0..60 {
            let (p, q) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
            if f(p) < f(q) { b = q } else { a = p }
        }
        let least = 0.5 * (a + b);
        if f(least) >= 0.0 { return 0.0 }
        let end = |mut out: f64| {
            let mut within = least;
            if f(out) <= 0.0 { return out }
            for _ in 0..50 {
                let m = 0.5 * (out + within);
                if f(m) > 0.0 { out = m } else { within = m }
            }
            within
        };
        end(20.0) - end(0.0)
    };
    let n = 200;
    let at = |k: usize| -30.0 + 60.0 * (k as f64 + 0.5) / n as f64;
    let cell = (60.0 / n as f64).powi(2);
    let held = |g: f64| (0..n * n).map(|k| chord(at(k / n), at(k % n), g)).sum::<f64>() * cell;
    let e = solved(&format!("{KEPT}in std.front {{\n  tip := fix((10mm, 8mm)) point\n  \
        to := fix((-6mm, 20mm)) point\n  ax := line(tip, to)\n}}\npitch := std.sets.Cone(ax, half: 40deg)\n\
        grown := {{ q | q distance(<= 5mm) pitch }}\n\
        thin := {{ q | q distance(<= 5mm) {{ r | r not in pitch }} }}\n\
        most := solid({{ q | q in block; q in grown }})\n\
        rest := solid({{ q | q in block; q not in grown }})\n\
        least := solid({{ q | q in block; q not in thin }})\n\
        other := solid({{ q | q in block; q in thin }})\n"));
    let whole = 60.0 * 60.0 * 20.0;
    let points: Vec<[f64; 3]> = (0..7 * 7 * 5).map(|k| {
        [-27.0 + 9.0 * (k % 7) as f64, -27.0 + 9.0 * (k / 7 % 7) as f64, 2.0 + 4.0 * (k / 49) as f64]
    }).collect();
    let (most, least) = (held(g), held(-g));
    for (name, want, g, s) in [("most", most, g, 1.0), ("rest", whole - most, g, -1.0),
                               ("least", least, -g, 1.0), ("other", whole - least, -g, -1.0)] {
        let (exact, faceted, sides) = readings(&e, name, &points);
        assert!((exact - want).abs() <= 1e-3 * want, "`{name}` exactly: {exact} against {want}");
        assert!((faceted - want).abs() <= 2e-2 * want, "`{name}` faceted: {faceted} against {want}");
        for (p, side) in points.iter().zip(sides) {
            let d = s * (from(*p) - g);
            assert!(d.abs() > 1e-6, "{p:?} is on the surface");
            assert_eq!(side < 0.0, d < 0.0, "`{name}` at {p:?}: {side}, {d} by the distance");
        }
    }
}

/// **A turn in a solid's set is refused, never dropped** (#109): `ccw(a, b, p)` of a set's point
/// chose a root of the hidden probe, so `solid(…)` of a ball and a turn was the whole ball — or,
/// turned the other way, a solve that failed.  It is said where it is written, straight, through
/// a set the solid's uses and in what it leaves out, and the ordinate it names builds the half.
#[test]
fn a_turn_in_a_solids_set_is_refused_and_never_dropped() {
    const DRAWN: &str = "unit mm\nuse std\nuse std.sets\nin std.front {\n  a := point\n  \
                         b := point\n}\nfix((0, 0)) a\nfix((10, 0)) b\n\
                         ball := std.sets.Ball(a, r: 5mm)\n";
    for body in [
        "half := solid({ p | p in ball; ccw(a, b, p) })",
        "half := solid({ p | p in ball; ccw(b, a, p) })",
        "H := { p | p in ball; ccw(a, b, p) }\nhalf := solid({ p | p in H; p in ball })",
        "H := { p | p in ball; ccw(a, b, p) }\nhalf := solid({ p | p in ball; p not in H })",
        "H := { p | p in ball; ccw(a, b, p) }\n\
         half := solid({ p | p in H or p in std.sets.Ball(b, r: 9mm) })",
    ] {
        refused(&format!("{DRAWN}{body}\n"), "E040", "cw` bounds no solid yet", "p");
    }
    let e = solved(&format!("{DRAWN}half := solid({{ p | p in ball; \
                             a distance(>= 0, along: std.z) p }})\n"));
    holds(&e, "half", 2.0 / 3.0 * PI * 125.0, &[[0.0, 0.0, 2.0]], &[[0.0, 0.0, -2.0]]);
}

/// **Every set of `std.sets` with an inside is kept with a body, and kept out of one, named, in place,
/// beside another and handed to a component** (#1935), against its volume by hand.
#[test]
fn every_set_of_the_library_is_kept_with_a_body_however_it_is_written() {
    let tan = |d: f64| d.to_radians().tan();
    // of a radius `a + k z` about z, from 0 to `h`
    let cone = |a: f64, k: f64, h: f64| PI * (a * a * h + a * k * h * h + k * k * h.powi(3) / 3.0);
    let sets: [(&str, &dyn Fn(f64) -> f64); 6] = [
        ("std.sets.Ball(std.origin, r: 8mm)", &|h| PI * (64.0 * h - h.powi(3) / 3.0)),
        ("std.sets.Cylinder(std.z, r: 6mm)", &|h| PI * 36.0 * h),
        ("std.sets.Cone(up, half: 40deg)", &|h| cone(0.0, tan(40.0), h)),
        ("std.sets.ConeThrough(up, sq, lean: 20deg)", &|h| cone(6.0, tan(20.0), h)),
        ("std.sets.HalfSpace(std.origin, std.z, d: 3mm)", &|h| 400.0 * h.min(3.0)),
        ("std.sets.Rod(up, r: 6mm)", &|h| PI * 36.0 * h),
    ];
    for (set, within) in sets {
        let (v, low) = (within(5.0), within(2.0));
        for (rest, want) in [
            (format!("k := {set}\nbody := solid({{ q | q in plate; q in k }})\n"), v),
            (format!("k := {set}\nbody := solid({{ q | q in k; q in plate }})\n"), v),
            (format!("body := solid({{ q | q in plate; q in {set} }})\n"), v),
            (format!("k := {set}\nbody := solid({{ q | q in plate; q not in k }})\n"), 2000.0 - v),
            (format!("body := solid({{ q | q not in {set}; q in plate }})\n"), 2000.0 - v),
            (format!("k := {set}\nl := std.sets.HalfSpace(std.origin, std.z, d: 2mm)\n\
                body := solid({{ q | q in k; q in plate; q in l }})\n"), low),
            (format!("component Keep(b: solid, s: set) {{\n  body := solid({{ q | q in b; q in s }})\n}}\n\
                k := {set}\nx := Keep(plate, k)\n"), v),
            (format!("component Keep(b: solid, s: set) {{\n  body := solid({{ q | q in b; q in s }})\n}}\n\
                x := Keep(plate, {set})\n"), v),
        ] {
            let text = format!("{PLATED}{rest}");
            let got = crate::through_rounds::built(&solved(&text), if rest.contains("Keep") { "x.body" } else { "body" });
            assert!((got - want).abs() < 1e-6 * want, "{got} against {want}\n{text}");
        }
    }
}

/// A plate 20 square and 5 high, a line up from the origin and a point 6 out.
const PLATED: &str = "unit mm\nuse std\nuse std.solids\nuse std.sets\nin std.top {\n\
    p := step(u: -10mm, v: -10mm) (c := line) -> step(u: 10mm) (d := line) ->\n\
    step(v: 10mm) (e := line) -> step(u: -10mm) (f := line) -> close\n}\n\
    so := point hint((0, 0, 0))\nst := point hint((0, 0, 10))\nsq := point hint((6, 0, 0))\n\
    fix((0, 0, 0)) so\nfix((0, 0, 10)) st\nfix((6, 0, 0)) sq\nup := line(so, st)\n\
    plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n";

/// **A set with no inside is no solid's** (#1935, #1954): a point in `std.sets.Sphere(c, r)` is on the
/// sphere, no number of it read as a bound, so a solid of one is refused — the set itself as the set of
/// its points is, alone, beside another, out of one, in an `or`, as a tool and through a component — once,
/// by the set as it is written there and by the set that has an inside, of the document's own arguments.
#[test]
fn a_surface_is_no_solids_set_however_it_is_written() {
    let defs = "component Keep(b: solid, s: set) {\n  body := solid({ q | q in b; q in s })\n}\n\
        component Whole(s: set) {\n  body := solid(s)\n}\n\
        component Round(o: point, r: Length) := { p | p distance(r) o }\n\
        component Wall(o: line, r: Length) := { p | p distance(r) o }\n";
    let cone = "{ p |\n  private construction g := line(so, p)\n  up angle(40deg) g\n}";
    let ball = "`std.sets.Ball(std.origin, r: 4mm)`";
    for (set, fix) in [
        ("std.sets.Sphere(std.origin, r: 4mm)", ball),
        ("std.sets.Sphere(r: 4mm, center: std.origin)", ball),
        ("Round(std.origin, r: 4mm)", ball),
        ("{ p | p distance(4mm) so }", "`std.sets.Ball(so, r: 4mm)`"),
        ("{ p | p distance(6mm) up }", "`std.sets.Cylinder(up, r: 6mm)`"),
        ("{ p | p distance(6mm) std.z }", "`std.sets.Cylinder(std.z, r: 6mm)`"),
        ("Wall(up, r: 6mm)", "`std.sets.Cylinder(up, r: 6mm)`"),
        (cone, "`std.sets.Cone(up, half: 40deg)`"),
        ("{ p | so distance(3mm, along: up) p }", "`std.sets.HalfSpace(so, up, d: 3mm)`"),
        ("std.sets.Segment(so, st)", "`distance(<= d)`"),
        // an equality beside a bound is an equality still, and two of them are one surface's refusal
        ("{ p | p distance(4mm) so; so distance(>= 0mm, along: up) p }", "`std.sets.Ball(so, r: 4mm)`"),
        ("{ p | p distance(4mm) so; p in std.sets.HalfSpace(so, up, d: 2mm) }", "`std.sets.Ball(so, r: 4mm)`"),
        ("{ p | p distance(6mm) so; p distance(6mm) st }", "`std.sets.Ball(c, r)`"),
    ] {
        let here = format!("`{}`", set.split_whitespace().collect::<Vec<_>>().join(" "));
        for (rest, name) in [
            (format!("k := {set}\nbody := solid(k)\n"), "`k`"),
            (format!("body := solid({set})\n"), here.as_str()),
            (format!("k := {set}\nbody := solid({{ q | q in k }})\n"), "`k`"),
            (format!("body := solid({{ q | q in {set} }})\n"), here.as_str()),
            (format!("k := {set}\nbody := solid({{ q | q in k; q in plate }})\n"), "`k`"),
            (format!("k := {set}\nbody := solid({{ q | q in plate; q not in k }})\n"), "`k`"),
            (format!("body := solid({{ q | q in plate; q not in {set} }})\n"), here.as_str()),
            (format!("body := solid({{ q | q in plate or q in {set} }})\n"), here.as_str()),
            (format!("k := {set}\ntool := solid(k)\nbody := solid(plate)\ntool cut body\n"), "`k`"),
            (format!("tool := solid({set})\nbody := solid(plate)\ntool union body\n"), here.as_str()),
            (format!("x := Keep(plate, {set})\n"), "`s`"),
            (format!("x := Whole({set})\n"), "`s`"),
            (format!("k := {set}\nx := Whole(k)\ny := Whole(k)\n"), "`s`"),
        ] {
            let text = format!("{}{defs}{rest}", PLATED.replace("use std.solids\n", "use std.solids (cut, union)\n"));
            let m = one_refusal(&text);
            assert!(m.starts_with(&format!("E040 {name} states ")) && m.contains(fix), "{m}\n{text}");
        }
    }
}

/// What a document elaborates to where it is refused once, in words of its own: no kind's name, and no
/// key a set is held under.
fn one_refusal(text: &str) -> String {
    let (p, errs, linked) = gcs_core::library::parse_linked(text);
    assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}\n{text}");
    let e = gcs_core::program::elaborate(&p);
    let said: Vec<String> = e.errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    let [one] = &said[..] else { panic!("{said:?}\n{text}") };
    assert!(!one.contains('#'), "{one}\n{text}");
    assert!(!["distance3", "line3", "point_", "angle3"].iter().any(|w| one.contains(w)), "{one}\n{text}");
    one.clone()
}

/// **What the refusal says to write is the solid** (#1954): `std.sets.Ball` of a sphere's own arguments,
/// a radius left to the drawing among them, and a boundary's own set.
#[test]
fn the_set_a_surfaces_refusal_gives_is_the_solid() {
    let ball = 4.0 / 3.0 * PI * 64.0;
    for (rest, fix) in [
        ("s := std.sets.Sphere(so, r: 2 * 2mm)\nbody := solid(s)\n", "std.sets.Ball(so, r: 2 * 2mm)"),
        ("s := std.sets.Sphere(so, r: hint(3mm))\nq := point hint((4, 0, 0))\nfix((4, 0, 0)) q\n\
          q in s\nbody := solid(s)\n", "std.sets.Ball(so, r: hint(3mm))"),
        ("b := std.sets.Ball(so, r: 4mm)\nbody := solid(boundary(b))\nover := solid(body)\n", "b"),
        ("body := solid(boundary(std.sets.Ball(so, r: 4mm)))\n", "std.sets.Ball(so, r: 4mm)"),
        ("b := std.sets.Ball(so, r: 4mm)\nbody := solid({ q | q in boundary(b) })\n", "b"),
    ] {
        let text = format!("{PLATED}{rest}");
        let m = one_refusal(&text);
        assert!(m.starts_with("E040 ") && m.ends_with(&format!("`{fix}`")), "{m}\n{text}");
        let from = text.find("body := ").unwrap();
        let to = from + text[from..].find('\n').unwrap();
        // a radius the drawing finds is found from the point on the ball's boundary
        let set = if fix.contains("hint") { "s".to_string() } else { fix.to_string() };
        let fixed = format!("{}body := solid({set}){}", &text[..from], &text[to..])
            .replace("s := std.sets.Sphere(so, r: hint(3mm))", &format!("s := {fix}"))
            .replace("q in s\n", "q in boundary(s)\n");
        holds(&solved(&fixed), "body", ball, &[[0.0, 0.0, 3.9]], &[[0.0, 0.0, 4.1]]);
    }
}
