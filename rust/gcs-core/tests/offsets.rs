//! **A point's distance from a set, and offsets** (§6.21, #145 F4): `p distance(d, side:
//! outside) S` is the signed distance from `S`'s surface, `std.sets.Offset(S, d)` the set `d`
//! outside it, `p distance(<= d, side: outside) S` that side of it grown by `d` (`inside(d)` is
//! retired, #266).  A distance's set moves
//! its number, a region solid's cone is its exact offset — a cone, its apex rounded by a ball
//! where it grows — and a drawn point stands at its foot on the set.  Held to closed forms.
use gcs_core::program::Elaborated;
use gcs_core::solid::MaterialField;
use std::f64::consts::PI;

use crate::common::{ent, refused, text::solved};

/// A point held at the origin, the axis up from it, a plane at height 10 square to it, a cone
/// of half 30° opening up from the origin and a cylinder of radius 6 about the axis.
const FRAME: &str = "unit mm\nuse std\nuse std.sets\nc := point hint((0, 0, 0))\nfix((0, 0, 0)) c\n\
                     t := point hint((0, 0, 1))\nfix((0, 0, 1)) t\nup := line(c, t)\n\
                     lu := axis hint(dir: (1, 0, 0))\nlv := axis hint(dir: (0, 1, 0))\n\
                     fix(dir == (1, 0, 0), origin == (0, 0, 10)) lu\n\
                     fix(dir == (0, 1, 0), origin == (0, 0, 10)) lv\nlid := plane(u: lu, v: lv)\n\
                     funnel := std.sets.Cone(up, half: 30deg)\ntube := std.sets.Cylinder(up, r: 6)\n";

/// `name`'s exact volume against `want`, and its field's sign at `inside` and `outside`.
fn holds(e: &Elaborated, name: &str, want: f64, inside: &[[f64; 3]], outside: &[[f64; 3]]) {
    let s = ent(e, name).i();
    let x = e.sketch.exact_solid(s).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    let exact = gcs_core::brep::props::volume(&x.brep);
    assert!((exact - want).abs() <= 1e-9 * want, "`{name}` exactly: {exact} against {want}");
    let field =
        MaterialField::read(&e.sketch, s, 1e-10).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    for p in inside {
        assert!(field.side(*p) < 0.0, "`{name}` at {p:?}: {}", field.side(*p));
    }
    for p in outside {
        assert!(field.side(*p) > 0.0, "`{name}` at {p:?}: {}", field.side(*p));
    }
}

fn tan30() -> f64 {
    (30f64).to_radians().tan()
}

/// A cone grown by 1 stands 1 / sin 30° = 2 further back: between the planes through its apex
/// and the lid, the frustum of the cone from -2.
#[test]
fn a_cone_grown_is_the_cone_further_back() {
    let e = solved(&format!("{FRAME}cup := {{ p | p distance(<= 1) funnel; \
                             p distance(>= 0mm, along: n) std.top; p distance(<= 0mm, along: n) lid }}\nglass := solid(cup)\n"));
    let want = PI * tan30() * tan30() / 3.0 * (12f64.powi(3) - 2f64.powi(3));
    // at height 5 the surface is 5 tan 30° out, and the offset 1 / cos 30° further
    let edge = 5.0 * tan30() + 1.0 / (30f64).to_radians().cos();
    holds(&e, "glass", want, &[[edge - 0.05, 0.0, 5.0], [0.5, 0.0, 0.5]],
          &[[edge + 0.05, 0.0, 5.0], [0.5, 0.0, -0.5]]);
}

/// Grown, the apex is rounded: within 1 of the apex is within 1 of the cone, so the ball of
/// radius 1 about it is inside, whole; below it, where the nearest point is the apex, the
/// grown cone is that ball's.
#[test]
fn a_grown_cone_is_rounded_at_its_apex() {
    let e = solved(&format!("{FRAME}small := std.sets.Ball(c, r: 1)\n\
                             bead := {{ p | p distance(<= 1) funnel; \
                             p in small }}\n\
                             glow := {{ p | p distance(<= 1) funnel; \
                             p distance(<= 0mm, along: n) lid }}\n\
                             b := solid(bead)\ng := solid(glow)\n"));
    holds(&e, "b", 4.0 / 3.0 * PI, &[[0.3, 0.0, -0.8]], &[[0.3, 0.0, -1.1]]);
    let field = MaterialField::read(&e.sketch, ent(&e, "g").i(), 1e-10).unwrap();
    // nearest the apex, below the generator's square: in within 1 of it, out beyond (and off
    // the axis, where a revolution's field reads no further than to it)
    for (p, inside) in [([0.2, 0.0, -0.95], true), ([0.2, 0.0, -1.05], false),
                        ([0.6, 0.0, -0.7], true), ([0.7, 0.0, -0.8], false)] {
        assert_eq!(field.side(p) < 0.0, inside, "{p:?}: {}", field.side(p));
    }
}

/// At most 1 inside is within the cone's outside grown by 1: outside the cone shrunk by 1, whose
/// apex stands 2 further along — so a cylinder less it is the cylinder less that cone.
#[test]
fn a_cone_shrunk_is_the_cone_further_along() {
    let e = solved(&format!("{FRAME}sleeve := {{ p | p in tube; p distance(>= 0mm, along: n) std.top; \
                             p distance(<= 0mm, along: n) lid; p distance(<= 1) {{ q | q not in funnel }} }}\n\
                             s := solid(sleeve)\n"));
    let want = PI * 36.0 * 10.0 - PI * tan30() * tan30() / 3.0 * 8f64.powi(3);
    holds(&e, "s", want, &[[0.3, 0.0, 1.5], [3.0, 0.0, 5.0]], &[[0.1, 0.0, 2.5], [1.0, 0.0, 9.0]]);
}

/// A cone wider than square is all but the cone the other way: grown, that one shrinks.
#[test]
fn a_wide_cone_grown() {
    let e = solved(&format!("{FRAME}wide := std.sets.Cone(up, half: 120deg)\n\
                             big := std.sets.Ball(c, r: 5)\n\
                             cap := {{ p | p distance(<= 1) wide; p in big }}\n\
                             w := solid(cap)\n"));
    let field = MaterialField::read(&e.sketch, ent(&e, "w").i(), 1e-10).unwrap();
    // the other way's apex 1 / sin 60° below
    let apex = -1.0 / (60f64).to_radians().sin();
    for (p, inside) in [([0.1, 0.0, apex + 0.05], true), ([0.1, 0.0, apex - 0.3], false),
                        ([0.5, 0.0, 4.0], true), ([3.0, 0.0, -1.0], true)] {
        assert_eq!(field.side(p) < 0.0, inside, "{p:?}: {}", field.side(p));
    }
}

/// The set offset is a set (`std.sets.Offset`): inside it is at most `d` outside, and its number
/// may be an unknown the drawing solves.
#[test]
fn an_offset_is_a_set() {
    let e = solved(&format!("{FRAME}tip := {{ q | q distance(<= 1) funnel }}\n\
                             cup := {{ p | p in tip; p distance(>= 0mm, along: n) std.top; p distance(<= 0mm, along: n) lid }}\n\
                             glass := solid(cup)\n"));
    let want = PI * tan30() * tan30() / 3.0 * (12f64.powi(3) - 2f64.powi(3));
    holds(&e, "glass", want, &[[0.5, 0.0, 0.5]], &[[0.5, 0.0, -0.5]]);
    // grown by an unknown a held point sets: 2, so the cone from -4
    let e = solved(&format!("{FRAME}param g: Length hint(1mm)\nq := point hint((0, 0, -2))\n\
                             fix((0, 0, -2)) q\nq distance(g) c\n\
                             cup := {{ p | p distance(<= g) funnel; \
                             p distance(>= 0mm, along: n) std.top; p distance(<= 0mm, along: n) lid }}\n\
                             glass := solid(cup)\n"));
    let want = PI * tan30() * tan30() / 3.0 * (14f64.powi(3) - 4f64.powi(3));
    holds(&e, "glass", want, &[[0.5, 0.0, 0.5]], &[[5.0, 0.0, 1.0]]);
}

/// A distance's set moves its number: a ball and a cylinder grown, a plane's side moved.
#[test]
fn a_distance_set_moves_its_number() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 3)\nsmall := std.sets.Ball(c, r: 2)\n\
                             grown := {{ p | p distance(<= 2) big }}\n\
                             skin := {{ p | p in big; p distance(<= 1) {{ q | q not in small }} }}\n\
                             can := {{ p | p distance(<= 1) tube; \
                             p distance(>= -2, along: n) std.top; \
                             p distance(<= 2, along: n) lid }}\n\
                             g := solid(grown)\nk := solid(skin)\ntin := solid(can)\n"));
    holds(&e, "g", 4.0 / 3.0 * PI * 125.0, &[[4.9, 0.0, 0.0]], &[[5.1, 0.0, 0.0]]);
    holds(&e, "k", 4.0 / 3.0 * PI * (27.0 - 1.0), &[[1.5, 0.0, 0.0]], &[[0.9, 0.0, 0.0]]);
    holds(&e, "tin", PI * 49.0 * 14.0, &[[6.9, 0.0, -1.9], [1.0, 0.0, 11.9]],
          &[[7.1, 0.0, 5.0], [1.0, 0.0, -2.1], [1.0, 0.0, 12.1]]);
}

/// A bound on the distance inside is the other way on the distance outside: within 1 of a ball's
/// surface on its inside is outside the ball 1 smaller — and in a region, a shell.
#[test]
fn a_bound_inside_turns_round() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 3)\n\
                             rind := {{ p | p in big; p distance(<= 1) {{ q | q not in big }} }}\n\
                             r := solid(rind)\n"));
    holds(&e, "r", 4.0 / 3.0 * PI * (27.0 - 8.0), &[[2.5, 0.0, 0.0]], &[[1.5, 0.0, 0.0]]);
}

/// A plane's side grown by a distance chooses a drawn point's root as its side does: the axis
/// meets a ball of radius 1 at heights 1 and -1, and within `std.top`'s side grown by 2 both
/// stand, so the seed's is kept — where the side alone carries it across.
#[test]
fn a_planes_side_grown_chooses_a_root() {
    for (said, seed, want) in [
        ("p distance(<= 2, along: n) std.top", 0.8, 1.0),
        ("p distance(>= -2, along: n) std.top", -0.8, -1.0),
        ("p distance(<= 0mm, along: n) std.top", 0.8, -1.0),
        ("p distance(>= 0mm, along: n) std.top", -0.8, 1.0),
    ] {
        let e = solved(&format!("{FRAME}ball := std.sets.Ball(c, r: 1)\n\
                                 p := point hint((0, 0, {seed}))\nfix(x == 0, y == 0) p\n\
                                 p in boundary(ball)\n{said}\n"));
        let z = e.sketch.world_point(ent(&e, "p").i())[2];
        assert!((z - want).abs() <= 1e-9, "{said}: {z}");
    }
}

/// A point at a distance from a ball, and from what is not in it: its centre's distance moved.
#[test]
fn a_point_at_a_distance_from_a_ball() {
    for (side, want) in [("ball", 15.0), ("{ q | q not in ball }", 5.0)] {
        let e = solved(&format!("{FRAME}ball := std.sets.Ball(c, r: 10)\np := point hint((12, 0, 0))\n\
                                 fix(y == 0, z == 0) p\np distance(5) {side}\n"));
        let x = e.sketch.world_point(ent(&e, "p").i())[0];
        assert!((x - want).abs() <= 1e-9, "{side}: {x}");
    }
}

/// A point at a distance from a cone, by its foot on it: at height 5 the surface stands 5 tan
/// 30° out, and a point 1 from it 1 / cos 30° further, or nearer — standing in space, drawn in
/// a view, or put on the cone's offset.
#[test]
fn a_point_at_a_distance_from_a_cone() {
    let surface = 5.0 * tan30();
    let off = 1.0 / (30f64).to_radians().cos();
    let point = [
        "p := point hint((4, 0, 5))\nfix(y == 0, z == 5) p\n",
        "in std.front {\n  p := point hint((4, 5))\n}\nfix(y == 5) p\n",
    ];
    for p in point {
        for (said, want) in [
            ("p distance(1) funnel", surface + off),
            ("p distance(1) { q | q not in funnel }", surface - off),
            ("tip := { q | q distance(<= 1) funnel }\np in boundary(tip)", surface + off),
        ] {
            let src = format!("{FRAME}{p}{said}\n");
            let mut e = solved(&src);
            let x = e.sketch.world_point(ent(&e, "p").i());
            assert!((x[0] - want).abs() <= 1e-9 && x[2] == 5.0, "{said}: {x:?}\n{src}");
            let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
            assert_eq!(d.dof, 0, "{said}: {}", gcs_core::diagnose::summary(&d));
        }
    }
}

/// A cone whose half is an unknown a held point on it sets: the side the point at a distance
/// stands on is a bound read against the half as solved (§9.6), and the half is left unseeded so
/// its row seeds it from the pose.
#[test]
fn a_point_at_a_distance_from_a_cone_its_point_sizes() {
    let q = format!("q := point hint((5, 0, 10))\nfix(({}, 0, 10)) q\n", 10.0 * tan30());
    for (side, want) in [("k", 1.0), ("{ r | r not in k }", -1.0)] {
        let src = format!("{FRAME}{q}k := std.sets.Cone(up)\nq in boundary(k)\n\
                           p := point hint((4, 0, 5))\nfix(y == 0, z == 5) p\n\
                           p distance(1) {side}\n");
        let e = solved(&src);
        let x = e.sketch.world_point(ent(&e, "p").i())[0];
        let at = 5.0 * tan30() + want / (30f64).to_radians().cos();
        assert!((x - at).abs() <= 1e-9, "{side}: {x} against {at}");
    }
}

/// What a distance from a set cannot say, each refused at its word.
#[test]
fn what_a_distance_from_a_set_refuses() {
    let point = "p := point hint((4, 0, 5))\nfix(y == 0, z == 5) p\n";
    // each refused at its word, with its parentheses as the parser spans them
    for (said, why, at) in [
        ("p distance(0) funnel", "is on its boundary", "distance(0)"),
        ("p distance(<= 1) funnel", "chooses among roots", "distance(<= 1)"),
        ("p distance(in: (1, 2)) funnel", "one side of a number", "distance(in: (1, 2))"),
        ("claim p distance(1) funnel", "claim cannot add", "distance"),
        ("r := { q | q in funnel; q distance(<= 0mm, along: n) lid }\np distance(1) r",
         "is a region", "distance(1)"),
        ("ring := { q | q coincident lid; q distance(3) c }\np distance(1) ring",
         "root either side", "distance(1)"),
        ("tip := { q | q distance(<= 1) funnel }\nq := point hint((1, 0, 1))\nl := line(q, p)\n\
          l tangent boundary(tip)", "derivative cannot move", "tangent"),
        ("p distance(1, side: outside) funnel", "`side: outside` is retired", "side"),
    ] {
        refused(&format!("{FRAME}{point}{said}\n"), "E040", why, at);
    }
    let region = "r := { q | q in funnel; q distance(<= 0mm, along: n) lid }\n\
                  bad := { q | q distance(<= 1) r }\n\
                  b := solid(bad)\n";
    refused(&format!("{FRAME}{region}"), "E040", "is a region", "bad");
}

/// **A side turned round** (#192): a side of another set is a bound on the signed distance from
/// its surface, so the outside of a set of one side is that side turned round — outside `S`
/// grown by 1 is beyond 1 outside `S`, and outside `S`'s outside grown by 1 is deeper than 1
/// inside it.
#[test]
fn the_outside_of_a_grown_set_is_its_side_turned_round() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 2)\nhuge := std.sets.Ball(c, r: 5)\n\
                             fat := {{ q | q distance(<= 1) big }}\n\
                             thin := {{ q | q distance(<= 1) {{ r | r not in big }} }}\n\
                             peel := {{ p | p in huge; p not in fat }}\n\
                             core := {{ p | p in huge; p not in thin }}\n\
                             a := solid(peel)\nb := solid(core)\n"));
    let shell = 4.0 / 3.0 * PI * (125.0 - 27.0);
    holds(&e, "a", shell, &[[3.1, 0.0, 0.0]], &[[2.9, 0.0, 0.0]]);
    holds(&e, "b", 4.0 / 3.0 * PI, &[[0.9, 0.0, 0.0]], &[[1.1, 0.0, 0.0]]);
}

/// **One spelling for a side grown** (#266, #783): `inside(d)` and `outside(d)` are refused where
/// they are written, the words themselves retired, naming what says a point in a set.
#[test]
fn a_side_grown_is_a_distance() {
    for said in ["inside", "outside"] {
        let src = format!("{FRAME}bad := {{ q | q {said}(1) funnel }}\n");
        let (_, errs) = crate::common::parse(&src);
        assert!(errs.iter().any(|e| e.message.contains(&format!("`{said}` is retired"))),
                "{said}(1) not refused: {errs:?}");
    }
}

/// The outside of an interval is either side of it, and of a conjunction any one failing: a
/// union each, which no one bound says — read at a region solid's point as the complement of
/// what holds there (#737 P3).  Within a ball of 4, outside the shell from 1 to 2 about its
/// centre is the ball of 1 and the shell from 2 to 4; outside the lens two balls of 1.5 make,
/// whichever of them a point is not in.
#[test]
fn the_outside_of_an_interval_or_a_conjunction_is_its_complement() {
    let e = solved(&format!("{FRAME}ball := std.sets.Ball(c, r: 4)\n\
                             band := {{ q | q distance(in: (1, 2)) c }}\n\
                             lens := {{ q | q distance(<= 1.5) c; q distance(<= 1.5) t }}\n\
                             banded := {{ p | p in ball; p not in band }}\n\
                             lensed := {{ p | p in ball; p not in lens }}\n\
                             b := solid(banded)\nl := solid(lensed)\n"));
    for (name, at) in [("b", [(0.5, true), (1.5, false), (3.0, true), (4.5, false)]),
                       ("l", [(0.5, false), (-1.0, true), (2.0, true), (4.5, false)])] {
        let field = MaterialField::read(&e.sketch, ent(&e, name).i(), 1e-10)
            .unwrap_or_else(|m| panic!("`{name}`: {m}"));
        for (z, inside) in at {
            let side = field.side([0.0, 0.0, z]);
            assert_eq!(side < 0.0, inside, "`{name}` at z = {z}: {side}");
        }
    }
}

/// **However a set says its conditions, outside it is where any one fails** (#109): sides of other
/// sets and bounds of the set's own, in either order, two of each, nested, joined by `or` and beside
/// a `some`, each solid held at drawn points to the conditions as written and its volume to the
/// closed form.  One bound of its own beside a side had the bound turned round and the side kept,
/// so what was left was a piece of the set and was said to be solved.
#[test]
fn outside_sides_and_bounds_is_where_any_one_fails() {
    use std::f64::consts::PI;
    type Held = fn(f64, [f64; 3]) -> bool;
    let ball = |r: f64| 4.0 / 3.0 * PI * r * r * r;
    let (v3, v5, v6, v8) = (ball(3.0), ball(5.0), ball(6.0), ball(8.0));
    // what is taken from a ball of 8 about the origin, `r` how far a point stands from there
    let cases: [(&str, Held, f64); 17] = [
        ("p not in { q | q in hx; q distance(<= 5mm) a }", |r, p| !(p[0] >= 0.0 && r <= 5.0),
         v8 - v5 / 2.0),
        ("p not in { q | q distance(<= 5mm) a; q in hx }", |r, p| !(p[0] >= 0.0 && r <= 5.0),
         v8 - v5 / 2.0),
        ("p not in named", |r, p| !(p[0] >= 0.0 && r <= 5.0), v8 - v5 / 2.0),
        ("p not in { q | q not in hx; q distance(<= 5mm) a }", |r, p| !(p[0] < 0.0 && r <= 5.0),
         v8 - v5 / 2.0),
        ("p not in { q | q in hx; q distance(>= 5mm) a }", |r, p| !(p[0] >= 0.0 && r >= 5.0),
         (v8 + v5) / 2.0),
        ("p not in { q | q in hx; q distance(in: (3mm, 5mm)) a }",
         |r, p| !(p[0] >= 0.0 && (3.0..=5.0).contains(&r)), v8 - (v5 - v3) / 2.0),
        ("p not in { q | q in hx; q in hy; q distance(<= 5mm) a }",
         |r, p| !(p[0] >= 0.0 && p[1] >= 0.0 && r <= 5.0), v8 - v5 / 4.0),
        ("p not in { q | q in hx; a distance(>= 0mm, along: std.z) q; q distance(<= 5mm) a }",
         |r, p| !(p[0] >= 0.0 && p[2] >= 0.0 && r <= 5.0), v8 - v5 / 4.0),
        ("p not in { q | a distance(>= 0mm, along: std.z) q; q in hx; q distance(<= 5mm) a; q in hy }",
         |r, p| !(p.iter().all(|&c| c >= 0.0) && r <= 5.0), v8 - v5 / 8.0),
        ("p not in { q | q in named; a distance(>= 0mm, along: std.y) q }",
         |r, p| !(p[0] >= 0.0 && p[1] >= 0.0 && r <= 5.0), v8 - v5 / 4.0),
        ("p not in { q | q not in { r | r in hx; r distance(<= 5mm) a }; q distance(<= 6mm) a }",
         |r, p| r > 6.0 || p[0] >= 0.0 && r <= 5.0, v8 - v6 + v5 / 2.0),
        ("p in { q | q not in { r | r in hx; r distance(<= 5mm) a } }",
         |r, p| !(p[0] >= 0.0 && r <= 5.0), v8 - v5 / 2.0),
        ("p not in { q | q in hx or q in hy; q distance(<= 5mm) a }",
         |r, p| !((p[0] >= 0.0 || p[1] >= 0.0) && r <= 5.0), v8 - 0.75 * v5),
        ("p in { q | q distance(<= 3mm) a; q in hx } or p in { q | q not in hx; q distance(<= 5mm) a }",
         |r, p| r <= if p[0] >= 0.0 { 3.0 } else { 5.0 }, (v5 + v3) / 2.0),
        ("p in hy or p not in { q | q in hx; q distance(<= 5mm) a }",
         |r, p| p[1] >= 0.0 || !(p[0] >= 0.0 && r <= 5.0), v8 - v5 / 4.0),
        ("p not in { q | some r in three: q distance(<= 2mm) r; q in hx }",
         |r, p| !(p[0] >= 0.0 && r <= 5.0), f64::NAN),
        ("p not in { q | a distance(>= 0mm, along: std.x) q; some r in three: q distance(<= 2mm) r }",
         |r, p| !(p[0] >= 0.0 && r <= 5.0), f64::NAN),
    ];
    for (said, held, want) in cases {
        let e = solved(&format!("unit mm\nuse std\na := point\nfix((0, 0, 0)) a\n\
            hx := {{ p | a distance(>= 0mm, along: std.x) p }}\n\
            hy := {{ p | a distance(>= 0mm, along: std.y) p }}\n\
            three := {{ p | p distance(<= 3mm) a }}\n\
            named := {{ q | q in hx; q distance(<= 5mm) a }}\n\
            s := solid({{ p | p distance(<= 8mm) a; {said} }})\n"));
        let s = ent(&e, "s").i();
        let field = MaterialField::read(&e.sketch, s, 1e-10).unwrap_or_else(|m| panic!("`{said}`: {m}"));
        let mut rng = gcs_core::rng::Rng::new(109);
        for _ in 0..400 {
            let p = [(); 3].map(|_| rng.uniform(-9.0, 9.0));
            let r = p.iter().map(|c| c * c).sum::<f64>().sqrt();
            assert_eq!(field.side(p) < 0.0, r <= 8.0 && held(r, p), "`{said}` at {p:?}");
        }
        // what `some` reads is built of its field, and has no exact boundary to measure
        if want.is_finite() {
            let built = e.sketch.exact_solid(s).unwrap_or_else(|m| panic!("`{said}`: {m}"));
            let got = gcs_core::brep::props::volume(&built.brep);
            assert!((got - want).abs() < 1e-3 * want, "`{said}`: {got} against {want}");
        }
    }
}

/// **A grown set's surface** (#192): the side's bound made the equality, the surface the offset
/// stands at — so within ½ of the surface of a ball of 2 grown by 1 is within ½ of the sphere
/// of 3, as a measurement from a set reads it (#183 F2).
#[test]
fn a_grown_sets_surface_is_the_offset_surface() {
    let e = solved(&format!("{FRAME}big := std.sets.Ball(c, r: 2)\nthree := std.sets.Sphere(c, r: 3)\n\
                             fat := {{ q | q distance(<= 1) big }}\n\
                             skin := {{ p | distance(p, boundary(fat)) <= 0.5mm }}\n\
                             same := {{ p | distance(p, boundary(three)) <= 0.5mm }}\n\
                             grown := solid(skin)\nplain := solid(same)\n"));
    for name in ["grown", "plain"] {
        let field = MaterialField::read(&e.sketch, ent(&e, name).i(), 1e-10).unwrap();
        for (x, inside) in [(2.4, false), (2.6, true), (3.4, true), (3.6, false)] {
            let p = [0.0, x * 0.6, x * 0.8];
            assert_eq!(field.side(p) < 0.0, inside, "{name} at {x}: {}", field.side(p));
        }
    }
}
