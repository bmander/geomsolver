//! **A set offset more than once** (§6.21, #1920): two offsets of a set are one, by their sum, only where
//! that is the same set (`solid::region::offsets`), and a cone shrunk and then grown is rounded at its
//! apex, never the sharp cone of the difference.  Held to closed forms worked out here of the set itself.
use gcs_core::model::{RegionShape, SolidDef};
use gcs_core::program::Elaborated;
use gcs_core::solid::region::offsets::{moves, Bulk};
use gcs_core::solid::MaterialField;
use std::f64::consts::PI;

use crate::common::{ent, refused, text::solved};

const HEAD: &str = "unit mm\nuse std\nuse std.sets\nuse std.solids\nin std.front {\n  \
    tip := fix((0mm, 0mm)) point\n  high := fix((0mm, 10mm)) point\n  ax := line(tip, high)\n}\n\
    o := fix((0mm, 0mm, 0mm)) point\nunder := std.sets.HalfSpace(std.origin, std.z, d: 40mm)\n\
    over := { q | q distance(>= -30mm, along: n) std.top }\n\
    shaft := std.sets.Cylinder(std.z, r: 20mm)\n";

/// `base` offset by each of `by` in turn, outward where it is more than nothing, as the set `open`: each
/// part under a name of its own, or (`whole`) all of it written in place.
fn offset(base: &str, by: &[f64], whole: bool) -> String {
    let (mut out, mut at) = (String::new(), base.to_string());
    for (k, d) in by.iter().enumerate() {
        let m = d.abs();
        let set = if *d > 0.0 {
            format!("{{ q{k} | q{k} distance(<= {m}mm) {at} }}")
        } else if whole {
            format!("{{ q{k} | q{k} not in {{ r{k} | r{k} distance(<= {m}mm) {{ s{k} | s{k} not in {at} }} }} }}")
        } else {
            out += &format!("thin{k} := {{ r | r distance(<= {m}mm) {{ s | s not in {at} }} }}\n");
            format!("{{ q | q not in thin{k} }}")
        };
        if whole {
            at = set;
        } else {
            out += &format!("part{k} := {set}\n");
            at = format!("part{k}");
        }
    }
    out + &format!("open := {{ q | q in {at} }}\n")
}

/// What a cone of half angle `half` (narrower than square) with its apex at `apex` up its axis, grown by
/// `g`, holds within `rim` of the axis and below `end`: the cap of the ball about the apex, the frustum
/// from where it leaves off to the rim, and the cylinder past that.
fn within(half: f64, apex: f64, g: f64, rim: f64, end: f64) -> f64 {
    let (sin, cos) = half.sin_cos();
    let cap = g * (1.0 - sin);
    let (from, r) = (apex - g * sin, g * cos);
    let crosses = from + (rim - r) / half.tan();
    let to = crosses.min(end);
    let wide = r + (to - from) * half.tan();
    PI * cap * cap * (3.0 * g - cap) / 3.0 + PI * (to - from) / 3.0 * (r * r + r * wide + wide * wide)
        + PI * rim * rim * (end - to)
}

fn volume(e: &Elaborated, name: &str) -> (f64, usize) {
    let x = e.sketch.exact_solid(ent(e, name).i()).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    (gcs_core::brep::props::volume(&x.brep), x.brep.faces().len())
}

/// `body` held to `want`: exactly, by its facets, and by its field's sign.
fn holds(e: &Elaborated, what: &str, want: f64, inside: &[[f64; 3]], outside: &[[f64; 3]]) {
    let s = ent(e, "body").i();
    let (exact, _) = volume(e, "body");
    assert!((exact - want).abs() <= 1e-9 * want, "{what} exactly: {exact} against {want}");
    let faceted = gcs_core::mesh::volume(&e.sketch.solid_boundary(s, 0.0));
    assert!((faceted - want).abs() <= 2e-2 * want, "{what} faceted: {faceted} against {want}");
    let field = MaterialField::read(&e.sketch, s, 1e-10).unwrap_or_else(|m| panic!("{what}: {m}"));
    for p in inside {
        assert!(field.side(*p) < 0.0, "{what} holds {p:?}: {}", field.side(*p));
    }
    for p in outside {
        assert!(field.side(*p) > 0.0, "{what} leaves {p:?} out: {}", field.side(*p));
    }
}

/// The document of #1920: a cone shrunk by 3 and grown by 1 ends in the ball of 1 about its moved apex,
/// `3 / sin 10° = 17.276` up, and not in the apex of the cone shrunk by 2, at 11.518.
#[test]
fn a_cone_shrunk_and_then_grown_is_rounded_at_its_apex() {
    let ten = 10f64.to_radians();
    let apex = 3.0 / ten.sin();
    let want = within(ten, apex, 1.0, 1e9, 40.0);
    assert!((want - 748.195_046).abs() < 1e-6, "{want}");
    for whole in [false, true] {
        let e = solved(&format!("{HEAD}cone := std.sets.Cone(ax, half: 10deg)\n{}\
            body := solid({{ q | q in open; q in under }})\n", offset("cone", &[-3.0, 1.0], whole)));
        assert_eq!(volume(&e, "body").1, 3, "ball, cone and lid");
        // the ball's own side: a point the sharp cone's sum would hold, and one just within the ball
        holds(&e, "shrunk and grown", want, &[[0.0, 0.0, apex - 0.999], [0.0, 0.0, 39.0]],
              &[[0.0, 0.0, apex - 1.001], [0.0, 0.0, 12.0], [0.9, 0.0, apex - 0.9]]);
    }
}

/// Every order of two and three offsets of a cone narrower than square, whose sums are the same set only
/// where it is grown first, and of one wider, whose are only where it is shrunk first — alike with every
/// part named and written in place.
#[test]
fn a_cone_offset_in_any_order_is_the_set_it_says() {
    let ways: [&[f64]; 12] = [&[1.0, 2.0], &[3.0, -1.0], &[1.0, -3.0], &[-3.0, 1.0], &[-1.0, 3.0], &[-3.0, 3.0],
        &[3.0, -3.0], &[1.0, 1.0, -1.0], &[-3.0, 1.0, 1.0], &[-3.0, 1.0, -1.0], &[3.0, -1.0, 1.0], &[-2.0, 3.0, -2.0]];
    // the convex cone's apex and how far it is grown, after offsets of it
    let after = |half: f64, by: &mut dyn Iterator<Item = f64>| {
        by.fold((0.0, 0.0f64), |(apex, g), d| match d + g {
            left if left >= 0.0 => (apex, left),
            left => (apex - left / half.sin(), 0.0),
        })
    };
    for by in ways {
        for whole in [false, true] {
            let ten = 10f64.to_radians();
            let (apex, g) = after(ten, &mut by.iter().copied());
            let e = solved(&format!("{HEAD}cone := std.sets.Cone(ax, half: 10deg)\n{}\
                body := solid({{ q | q in open; q in under }})\n", offset("cone", by, whole)));
            holds(&e, &format!("narrow {by:?}"), within(ten, apex, g, 1e9, 40.0),
                  &[[0.0, 0.0, apex - g + 1e-3]], &[[0.0, 0.0, apex - g - 1e-3]]);
            // the wide one is all but the narrow one the other way, which goes the other way each time
            let sixty = 60f64.to_radians();
            let (apex, g) = after(sixty, &mut by.iter().map(|d| -d));
            let e = solved(&format!("{HEAD}cone := std.sets.Cone(ax, half: 120deg)\n{}\
                body := solid({{ q | q in open; q in shaft; q in under; q in over }})\n", offset("cone", by, whole)));
            let want = PI * 400.0 * 70.0 - within(sixty, apex, g, 20.0, 30.0);
            holds(&e, &format!("wide {by:?}"), want, &[[0.0, 0.0, g - apex + 1e-3]], &[[0.0, 0.0, g - apex - 1e-3]]);
        }
    }
}

/// The same cone where a body ends it (#1896): what the body keeps of it, and what it loses to it.
#[test]
fn a_body_is_kept_with_a_cone_shrunk_and_then_grown() {
    let ten = 10f64.to_radians();
    let apex = 3.0 / ten.sin();
    let cut = within(ten, apex, 1.0, 1e9, 40.0);
    for (word, want, side) in [("in", cut, -1.0), ("not in", 64_000.0 - cut, 1.0)] {
        let e = solved(&format!("{HEAD}in std.top {{\n  \
            sec := step(u: -20mm, v: -20mm) (d := line) -> step(u: 20mm, v: -20mm) (a := line) -> \
            step(v: 20mm) (b := line) -> step(u: -20mm) (c := line) -> close\n}}\n\
            block := solid(std.solids.Prism(face(sec), from: 0mm, to: 40mm))\n\
            cone := std.sets.Cone(ax, half: 10deg)\n{}body := solid({{ q | q in block; q {word} open }})\n",
            offset("cone", &[-3.0, 1.0], false)));
        let (exact, _) = volume(&e, "body");
        assert!((exact - want).abs() <= 1e-9 * want, "{word}: {exact} against {want}");
        let field = MaterialField::read(&e.sketch, ent(&e, "body").i(), 1e-10).unwrap();
        for (z, within) in [(apex - 0.99, 1.0), (apex - 1.01, -1.0)] {
            assert!(field.side([0.0, 0.0, z]) * side * within > 0.0, "{word} at {z}");
        }
    }
}

/// A ball's, a cylinder's and a half-space's add in every order, but for a ball or a cylinder shrunk to
/// nothing, which is nothing however it is grown again.
#[test]
fn a_ball_shrunk_away_stays_away() {
    let body = |set: &str, by: &[f64]| format!("{HEAD}base := {set}\n{}\
        body := solid({{ q | q in open; q in under; q in over; q in shaft }})\n", offset("base", by, false));
    let of = [("std.sets.Ball(o, r: 5mm)", (|r: f64| 4.0 / 3.0 * PI * r.powi(3)) as fn(f64) -> f64),
              ("std.sets.Cylinder(std.z, r: 5mm)", |r| PI * r * r * 70.0),
              ("std.sets.HalfSpace(std.origin, std.z, d: 5mm)", |d| PI * 400.0 * (30.0 + d))];
    for (set, volume) in of {
        for by in [[3.0, -1.0], [1.0, -3.0], [-3.0, 1.0], [-3.0, 3.0]] {
            let r = 5.0 + by.iter().sum::<f64>();
            let e = solved(&body(set, &by));
            holds(&e, &format!("{set} {by:?}"), volume(r), &[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 41.0]]);
        }
    }
    // (a half-space is never nothing)
    let e = solved(&body(of[2].0, &[-7.0, 3.0]));
    holds(&e, "half-space", PI * 400.0 * 31.0, &[[0.0, 0.0, 0.9]], &[[0.0, 0.0, 1.1]]);
    for (set, _) in &of[..2] {
        let e = solved(&body(set, &[-7.0, 3.0]));
        let m = e.sketch.exact_solid(ent(&e, "body").i()).unwrap_err();
        assert!(m.contains("leaves no material"), "{set}: {m}");
    }
}

/// An offset by a named number, by an unknown the solve answers for, and by one that cancels it.
#[test]
fn an_offset_by_an_unknown_is_read_as_it_is_solved() {
    let ten = 10f64.to_radians();
    let measured = "l1 := fix((30mm, 0mm, 0mm)) point\nl2 := point hint((32mm, 0mm, 0mm))\n\
        param m: Length\nl1 distance(m) l2\nl1 distance(3mm) l2\ncone := std.sets.Cone(ax, half: 10deg)\n";
    let body = "body := solid({ q | q in open; q in under })\n";
    let shrunk = |by: &str| format!("thin := {{ r | r distance(<= {by}) {{ s | s not in cone }} }}\n\
        slim := {{ q | q not in thin }}\n");
    let grown = |by: &str| format!("open := {{ q | q distance(<= {by}) slim }}\n");
    for (first, then, g) in [("m", "1mm", 1.0), ("3mm", "m", 3.0), ("m", "m", 3.0), ("m", "m - 2mm", 1.0)] {
        let e = solved(&format!("{HEAD}{measured}{}{}{body}", shrunk(first), grown(then)));
        let apex = 3.0 / ten.sin();
        holds(&e, &format!("{first} then {then}"), within(ten, apex, g, 1e9, 40.0),
              &[[0.0, 0.0, apex - g + 1e-3]], &[[0.0, 0.0, apex - g - 1e-3]]);
    }
    let e = solved(&format!("{HEAD}a := 3mm\nb := 1mm\ncone := std.sets.Cone(ax, half: 10deg)\n{}{}{body}",
                            shrunk("a"), grown("b")));
    assert!((volume(&e, "body").0 - 748.195_046).abs() < 1e-5);
    // a ball an unknown shrinks to nothing
    let e = solved(&format!("{HEAD}{}{}{}{body}", measured.replace("3mm) l2", "7mm) l2")
        .replace("Cone(ax, half: 10deg)", "Ball(o, r: 5mm)"), shrunk("m"), grown("3mm")));
    assert!(e.sketch.exact_solid(ent(&e, "body").i()).unwrap_err().contains("leaves no material"));
}

/// A drawn point at a distance from a set offset already is put there by a foot on the set, moved by one
/// distance: refused where the offsets are not one, and solved where they are.
#[test]
fn a_point_is_at_a_distance_from_a_set_offset_already() {
    let at = |of: &str, by: f64, d: &str, z: &str| format!("{HEAD}base := std.sets.{of}\n{}\
        p := point hint((9mm, 1mm, {z}))\np distance({d}) part0\np distance(0mm, along: n) std.front\n\
        p distance({z}, along: n) std.top\n", offset("base", &[by], false));
    let e = solved(&at("Cone(ax, half: 10deg)", 3.0, "1mm", "20mm"));
    let p = e.sketch.world_point(ent(&e, "p").i());
    let ten = 10f64.to_radians();
    assert!((p[0].abs() - (20.0 * ten.tan() + 4.0 / ten.cos())).abs() < 1e-6, "{p:?}");
    refused(&at("Cone(ax, half: 10deg)", -3.0, "1mm", "20mm"), "E040", "one way and then back", "distance(1mm)");
    refused(&at("Ball(o, r: 5mm)", -7.0, "9mm", "1mm"), "E040", "shrunk to nothing", "p distance(9mm) part0");
    solved(&at("Ball(o, r: 5mm)", -3.0, "1mm", "1mm"));
}

/// A set grown from a body and then shrunk: one offset of a convex body, and refused of one with a hollow
/// corner, which a ball rolled round it fills.
#[test]
fn a_body_grown_and_then_shrunk_is_one_offset_where_it_is_convex() {
    let doc = |corner: &str| format!("{HEAD}in std.top {{\n  sec := step(u: 20mm, v: 0mm) (a := line) -> \
        step(v: 20mm) (b := line) -> {corner}step(u: 0mm) (c := line) -> step(v: 0mm) (d := line) -> close\n}}\n\
        block := solid(std.solids.Prism(face(sec), from: 0mm, to: 10mm))\n{}\
        ball := std.sets.Ball(o, r: 60mm)\nbody := solid({{ q | q in open; q in ball }})\n",
        offset("block", &[3.0, -1.0], false));
    let e = solved(&doc(""));
    let field = MaterialField::read(&e.sketch, ent(&e, "body").i(), 1e-10).unwrap();
    assert!(field.side([-1.9, 10.0, 5.0]) < 0.0 && field.side([-2.1, 10.0, 5.0]) > 0.0);
    // within 2 of the edge and not of a face
    assert!(field.side([-1.3, -1.3, 5.0]) < 0.0 && field.side([-1.6, -1.6, 5.0]) > 0.0);
    let e = solved(&doc("step(u: 10mm) (e := line) -> step(v: 10mm) (f := line) -> "));
    let m = MaterialField::read(&e.sketch, ent(&e, "body").i(), 1e-10).err().expect("refused");
    assert!(m.contains("one way and then back"), "{m}");
}

/// A set or a call of one written in place after a distance is the set a name for it is.
#[test]
fn a_distance_is_from_a_set_written_in_place() {
    let doc = |open: &str| format!("{HEAD}cone := std.sets.Cone(ax, half: 10deg)\nopen := {open}\n\
        body := solid({{ q | q in open; q in under }})\n");
    let want = within(10f64.to_radians(), 0.0, 2.0, 1e9, 40.0);
    for open in ["{ q | q distance(<= 2mm) std.sets.Cone(ax, half: 10deg) }",
                 "{ q | q distance(<= 2mm) { r | r in cone } }",
                 "{ q | q distance(<= 1mm) { r | r distance(<= 1mm) cone } }",
                 "{ q | q distance(<= 1mm) { q | q distance(<= 1mm) std.sets.Cone(ax, half: 10deg) } }"] {
        let v = volume(&solved(&doc(open)), "body").0;
        assert!((v - want).abs() < 1e-9 * want, "{open}: {v} against {want}");
    }
    // the call made where the set about it is measured from, and one naming the point about it is none
    let slim = "{ q | q distance(<= 1mm) { r | r not in { s | s distance(<= 3mm) { t | t not in \
        std.sets.Cone(ax, half: 10deg) } } } }";
    assert!((volume(&solved(&doc(slim)), "body").0 - 748.195_046).abs() < 1e-5);
}

/// The rule itself, and the solid's terms: one offset keeps no history of it, and two do.
#[test]
fn offsets_are_added_only_where_the_sum_is_the_same_set() {
    use Bulk::{Convex, Flat, Hollow, Neither};
    for (totals, convex, hollow, neither) in [
        (&[1.0, 3.0][..], &[3.0][..], &[3.0][..], &[3.0][..]),
        (&[-1.0, -3.0], &[-3.0], &[-3.0], &[-3.0]),
        (&[3.0, 2.0], &[2.0], &[3.0, -1.0], &[3.0, -1.0]),
        (&[1.0, -2.0], &[-2.0], &[1.0, -3.0], &[1.0, -3.0]),
        (&[-3.0, -2.0], &[-3.0, 1.0], &[-2.0], &[-3.0, 1.0]),
        (&[-3.0, 0.0], &[-3.0, 3.0], &[], &[-3.0, 3.0]),
        (&[3.0, 0.0], &[], &[3.0, -3.0], &[3.0, -3.0]),
        (&[-2.0, 1.0, -1.0], &[-2.0, 1.0], &[1.0, -2.0], &[-2.0, 3.0, -2.0]),
        // there and back again, no further than it went
        (&[3.0, 1.0, 4.0], &[4.0], &[4.0], &[4.0]),
        (&[-3.0, -1.0, -4.0], &[-4.0], &[-4.0], &[-4.0]),
    ] {
        assert_eq!(moves(totals, Convex), convex, "{totals:?}, convex");
        assert_eq!(moves(totals, Hollow), hollow, "{totals:?}, hollow");
        assert_eq!(moves(totals, Neither), neither, "{totals:?}, neither");
        assert!(moves(totals, Flat).len() <= 1, "{totals:?}, a half-space");
    }
    for (by, kept) in [([3.0, -1.0], 0), ([-3.0, 1.0], 1)] {
        let e = solved(&format!("{HEAD}cone := std.sets.Cone(ax, half: 10deg)\n{}\
            body := solid({{ q | q in open; q in under }})\n", offset("cone", &by, false)));
        let SolidDef::Region { terms, .. } = &e.sketch.solids[ent(&e, "body").i()].def else { panic!("a region") };
        let cone = terms.iter().find(|t| matches!(t.shape, RegionShape::Cone { .. })).unwrap();
        assert_eq!(cone.through.len(), kept, "{by:?}");
    }
}
