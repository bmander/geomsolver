//! **A bounded set** (§6.21, §9.6; #109): a condition in a set's body that adds no row bounds
//! where on the set its point is — `{ p | p coincident c; ccw(b, a, p) }` is the arc of `c` on one
//! side of its chord.  A point or a tangency's contact on it takes the root the condition keeps,
//! and where none does the solve says so: the condition is never dropped.
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts, ORIENTATION_BROKEN};

use crate::common::{ent, read, refused, text::solved};

/// A circle of 10 about `o` in `view`, `a` and `b` a quarter apart on it, and `arc` the short way
/// between them: the side of the chord away from `o`.
fn quarter(view: &str) -> String {
    format!("unit mm\nuse std\nuse std.sets\nin {view} {{\n  o := point\n  a := point\n  \
             b := point\n  c := circle(center: o)\n}}\nfix((0, 0)) o\nfix((10, 0)) a\n\
             fix((0, 10)) b\nradius(10mm) c\narc := {{ p | p coincident c; ccw(b, a, p) }}\n")
}

fn at(e: &Elaborated, name: &str) -> (f64, f64) {
    e.sketch.point_xy(ent(e, name).i())
}

/// A point is put on the arc from seeds on either side of its chord, and on the rest of the
/// circle by the turn said the other way.
#[test]
fn a_point_on_an_arc_is_on_its_side_of_the_chord() {
    for seed in ["(6, 9)", "(-6, -9)", "(9, -6)"] {
        for (turn, short) in [("ccw(b, a, p)", true), ("ccw(a, b, p)", false)] {
            let src = quarter("std.front").replace("ccw(b, a, p)", turn);
            let e = solved(&format!("{src}q := point in std.front hint({seed})\nq in arc\n"));
            let (x, y) = at(&e, "q");
            assert!((x.hypot(y) - 10.0).abs() < 1e-9, "{seed} {turn}: off the circle, {x}, {y}");
            assert_eq!(x + y > 10.0, short, "{seed} {turn}: ({x}, {y})");
        }
    }
}

/// A point held off the arc, on its circle: every equation holds and the bound does not, which
/// fails the solve.
#[test]
fn a_point_held_off_the_arc_fails() {
    let mut e = read(&format!("{}q := point in std.front\nfix((-10, 0)) q\nq in arc\n",
                              quarter("std.front")));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == ORIENTATION_BROKEN, "{r:?}");
}

/// **A tangency's contact is bounded** in every view: of the two tangents from a point, the one
/// touching the arc, though the line is seeded along the other.  The contact stands in space, so
/// its turn was read off its world coordinates and held in the top view alone.
#[test]
fn a_tangent_touches_the_arc_and_not_the_rest_of_its_circle() {
    for view in ["std.top", "std.front", "std.side"] {
        for seed in ["(6, 12)", "(6, -12)"] {
            let src = format!("{}r := point in {view}\ns := point in {view} hint({seed})\n\
                               fix((20, 0)) r\nr distance(12mm) s\nm := line(r, s)\n\
                               m tangent arc\n", quarter(view));
            let e = solved(&src);
            // the tangent touching at 60 degrees falls at 30 through (20, 0), whichever way along
            // it the line is drawn; the other, touching off the arc, climbs
            let (x, y) = at(&e, "s");
            assert!((y / (x - 20.0) + (1.0f64 / 3.0).sqrt()).abs() < 1e-6,
                    "{view} from {seed}: ({x}, {y})");
        }
    }
}

/// A line touching the circle only off the arc is no tangent of it: the bound is said broken.
#[test]
fn a_tangent_off_the_arc_fails() {
    let mut e = read(&format!("{}r := point in std.front\ns := point in std.front hint((6, -9))\n\
                               fix((0, -10)) r\nr distance(12mm) s\nm := line(r, s)\nm tangent arc\n",
                              quarter("std.front")));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == ORIENTATION_BROKEN, "{r:?}");
}

/// A family of arcs, each instance bounded by its own points.
#[test]
fn a_family_of_arcs() {
    let src = quarter("std.front");
    let src = src.split("arc :=").next().unwrap();
    let e = solved(&format!("{src}component Arc(c: circle, from: point, to: point) := \
                             {{ p | p coincident c; ccw(to, from, p) }}\n\
                             short := Arc(c, from: a, to: b)\nlong := Arc(c, from: b, to: a)\n\
                             q := point in std.front hint((3, 3))\nq in short\n\
                             w := point in std.front hint((3, 3))\nw in long\n"));
    let sum = |(x, y): (f64, f64)| x + y;
    assert!(sum(at(&e, "q")) > 10.0 && sum(at(&e, "w")) < 10.0, "{:?} {:?}", at(&e, "q"), at(&e, "w"));
}

/// A turn is read in the plane its points are drawn in, a point in space at its foot there; with
/// no such plane, or two, nothing says which way is round.
#[test]
fn a_turn_is_read_in_the_plane_its_points_are_drawn_in() {
    let head = "unit mm\nuse std\nin std.front {\n  a := point\n  b := point\n}\n\
                fix((0, 0)) a\nfix((10, 0)) b\n";
    for (turn, sign) in [("a, b, p", 1.0), ("b, a, p", -1.0)] {
        let e = solved(&format!("{head}p := point hint((5, 1, 1))\np distance(10mm) a\n\
                                 p distance(10mm) b\np coincident std.front\nccw({turn})\n"));
        let z = e.sketch.world_point(ent(&e, "p").i())[2];
        assert!((z - sign * 75f64.sqrt()).abs() < 1e-9, "{turn}: {z}");
    }
    let space = "unit mm\nuse std\na := point hint((0, 0, 0))\nb := point hint((9, 0, 0))\n\
                 p := point hint((5, 1, 9))\nccw(a, b, p)\n";
    refused(space, "E040", "each of these stands in space", "ccw(a, b, p)");
    let apart = format!("{head}p := point in std.side hint((5, 9))\nccw(a, b, p)\n");
    refused(&apart, "E040", "drawn in planes apart", "ccw(a, b, p)");
}

/// Outside a disc cut by a chord is off the disc or over the chord: a choice of root, refused as
/// any conjunction's outside is.  The turn was kept as written, so half the outside was lost.
#[test]
fn outside_a_cut_disc_is_no_one_root() {
    let src = quarter("std.front").replace("p coincident c;", "p distance(<= 10mm) o;");
    let src = format!("{src}q := point in std.front hint((-20, -20))\nq not in arc\n");
    refused(&src, "E040", "where any one fails", "not in");
}

/// Outside a side of another set and a bound of its own is a choice of root too, for a point as for
/// two sides: the bound alone was turned round, so a point already outside both was drawn into the
/// one and the document failed.
#[test]
fn outside_a_side_and_a_bound_is_no_one_root() {
    for set in ["{ p | p in one; p distance(<= 5mm) b }", "{ p | p not in one; p distance(<= 5mm) b }"] {
        let src = format!("unit mm\nuse std\nin std.front {{\n  a := point\n  b := point\n  \
            q := point hint((30, 30))\n}}\nfix((0, 0)) a\nfix((2, 0)) b\n\
            one := {{ p | p distance(<= 5mm) a }}\nlens := {set}\nq not in lens\n");
        refused(&src, "E040", "`lens` is where several things hold", "not in");
    }
}
