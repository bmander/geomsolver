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
    let e = solved(&format!("{FRAME}big := std.sets.Sphere(c, r: 5)\nsmall := std.sets.Sphere(c, r: 3)\n\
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
    let rail = format!("{FRAME}rail := {{ p | p coincident up; p distance(5) c }}\n\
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
    let e = solved(&format!("{FRAME}big := std.sets.Sphere(c, r: hint(2mm))\nball := solid(big)\n"));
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
