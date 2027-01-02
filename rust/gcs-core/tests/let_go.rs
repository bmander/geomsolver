//! What the release of a gesture says of what the source cannot record (`edit::let_go`): which
//! statement, and why.  The law over the library is `guarantees.rs`'s.

use gcs_core::decompose::PlanDrag;
use gcs_core::edit;
use gcs_core::program::elaborate;
use gcs_core::solve::solve;
use crate::common::parsed::prog_of;

/// `text`'s point `name` dragged by (`dx`, `dy`) and let go: what is said, and the source.
fn dragged(text: &str, name: &str, (dx, dy): (f64, f64)) -> (Option<String>, String) {
    let e = elaborate(&prog_of(text));
    assert!(e.errors().next().is_none(), "{:?}", e.diags);
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, Default::default()).success);
    let was: Vec<f64> = sk.params.iter().map(|p| p.value).collect();
    let (r, _) = e.map.said_each().into_iter().find(|(_, n)| n == name).expect("no such point");
    let (x, y) = sk.point_xy(r.i());
    let mut drag = PlanDrag::new(&sk, r.i(), x, y, None, 0.05);
    for k in 1..=4 {
        let t = k as f64 / 4.0;
        assert!(drag.move_to(&mut sk, None, x + t * dx, y + t * dy).success);
    }
    drag.end();
    let out = edit::let_go(&e, &sk, &was);
    (out.unkept, out.text)
}

fn said(text: &str, name: &str) -> Option<String> {
    dragged(text, name, (3.0, 2.0)).0
}

const ARM: &str = "use std
component Arm(at: Point, heading: Angle) gives (tip: point) {
  tip := point hint((10 * cos(heading), 10 * sin(heading)))
  at distance(10) tip
  std.x angle(heading, about: std.front.normal) line(at, tip)
}
";

#[test]
fn a_point_one_place_draws_is_kept_and_nothing_is_said() {
    let (said, text) = dragged("use std\nin std.front {\n  a := point hint((1, 2))\n}\n", "a",
                               (3.0, 2.0));
    assert_eq!(said, None);
    assert!(text.contains("hint((4, 4))"), "{text}");
}

/// Two instances of one statement, each turned by a number its own call seeds: kept there.
#[test]
fn instances_turned_by_numbers_their_calls_seed_are_kept() {
    let two = arms("Arm(o, heading: hint(20deg))");
    let (said, text) = dragged(&two, "two.tip", (-1.0, 2.0));
    assert_eq!(said, None, "{text}");
    assert_eq!(text.matches("hint(20deg)").count(), 1, "{text}");
}

fn arms(call: &str) -> String {
    format!("{ARM}in std.front {{\n  o := point\n  fix((0, 0)) o\n  one := {call}\n  \
             two := {call}\n}}\n")
}

#[test]
fn a_point_of_two_instances_is_said_not_to_be_kept() {
    // (each call leaves its heading open and gives it no start, so nothing it writes says where)
    assert_eq!(said(&arms("Arm(o)"), "two.tip").as_deref(),
               Some("`tip` is one statement of 2 instances: where it was dragged is not kept"));
}

#[test]
fn a_point_of_a_blocks_copies_is_said_not_to_be_kept() {
    let loose = "use std
in std.front {
  repeat 3 as i {
    p := point hint((10 * i, 0))
  }
}
";
    assert_eq!(said(loose, "p[1]").as_deref(),
               Some("`p` is one statement of 3 copies: where it was dragged is not kept"));
}

/// The one sentence for a drag that carries points of several statements.
#[test]
fn several_statements_moved_are_said_once() {
    let bars = "use std
use std.place (horizontal)
in std.front {
  repeat 2 as i {
    p := point hint((30 * i, 0))
    q := point hint((30 * i + 10, 0))
    r := point hint((30 * i + 20, 0))
    p distance(10) q
    q distance(10) r
    horizontal line(p, q)
    horizontal line(q, r)
  }
}
";
    let said = said(bars, "q[0]").expect("nothing said");
    assert!(said.ends_with("of 2 copies: where it was dragged is not kept, nor where 2 other \
                            statements' were"), "{said}");
}

/// Copies held to a point the source does record come back with it, and nothing is said.
#[test]
fn a_copy_that_follows_what_is_written_is_kept() {
    let held = "use std
use std.place (horizontal)
in std.front {
  a := point hint((1, 1))
  repeat 3 as i {
    p := point hint((10 * i + 10, 1))
    a distance(10 * i + 10) p
    horizontal line(a, p)
  }
}
";
    assert_eq!(said(held, "a"), None);
}

#[test]
fn a_seed_that_is_an_expression_is_said_not_to_be_kept() {
    let worked = "use std
param w := 10
in std.front {
  a := point hint((w / 2, 0))
}
";
    let (said, text) = dragged(worked, "a", (3.0, 0.0));
    assert_eq!(said.as_deref(),
               Some("`a` starts where an expression puts it: where it was dragged is not kept"));
    assert!(text.contains("hint((w / 2, 0))"), "{text}");
}

/// A curve touched in more places than one: read again, a contact starts at the nearest.
#[test]
fn a_contact_read_again_in_another_place_is_said() {
    let text = include_str!("../../examples/spline_follower.sv");
    let extent = 0.03 * 120.0;
    let (said, _) = dragged(text, "k2", (extent, 0.6 * extent));
    assert_eq!(said.as_deref(), Some("`cam tangent flat` holds in more places than one, \
        and the source does not say which: where it was dragged is not kept"));
}

/// Nothing was taken hold of, so nothing is said to have been dragged.
#[test]
fn a_solve_alone_says_nothing() {
    let e = elaborate(&prog_of(&arms("Arm(o)")));
    let mut sk = e.sketch.clone();
    solve(&mut sk, Default::default());
    assert_eq!(edit::let_go(&e, &sk, &[]).unkept, None);
}
