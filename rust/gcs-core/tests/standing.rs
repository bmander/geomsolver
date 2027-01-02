//! **An instance nothing places stands where it stands alone** (#1983), whatever reads it: a
//! skeleton whose planes a part is seated on is fixed by itself, as it is before the part is there,
//! whether its planes are drawn in its own body or by a component in it, and read by its port, its
//! `std` or a hint.  One a statement places is placed by it still, whichever side it is written on,
//! and one that what is put on it holds elsewhere moves.
use crate::common::at;
use crate::common::linked::{build, solved};
use gcs_core::diagnose::{diagnose, view_freedoms, DiagnoseOptions};
use gcs_core::program::{Code, Elaborated};

/// A skeleton whose plane a component inside it draws, and a part with a point 30 along its x.
const PARTS: &str = "\
unit mm
use std
use std.place (seats, raised)
component Datum(y: Length, u: axis, v: axis) {
  at := fix(origin == (0mm, y, 0mm)) plane
  at.u parallel(sense: same) u
  at.v parallel(sense: same) v
}
component Skeleton() {
  far_ := Datum(y: 100mm, u: std.x, v: std.z)
  far := {at: far_.at}
}
component Post() {
  in std.front { r := fix((30mm, 0mm)) point }
}
";

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-7)
}

fn with(body: &str) -> String {
    format!("{PARTS}{body}")
}

fn freedoms(e: &mut Elaborated) -> (usize, Vec<String>) {
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    (d.dof as usize, view_freedoms(&e.sketch, &d))
}

/// `src` solved, which has no freedom left.
fn whole(src: &str) -> Elaborated {
    let mut e = solved(src);
    assert_eq!(freedoms(&mut e), (0, Vec::new()), "{src}");
    e
}

/// The W126 `e` was given, by what each says.
fn forks(e: &Elaborated) -> Vec<String> {
    e.diags.iter().filter(|d| d.code == Code::W126).map(|d| d.message.clone()).collect()
}

/// The issue's document, its plane drawn by `Datum` inside the skeleton or in the skeleton's own
/// body, with the pin seated on it or not.
fn reported(own: bool, pin: bool) -> String {
    let drawn = if own {
        "component Skeleton() {\n  at := fix(origin == (0mm, 100mm, 0mm)) plane\n  \
         at.u parallel(sense: same) std.x\n  at.v parallel(sense: same) std.z\n  \
         far := {at: at}\n}\n"
    } else {
        "component Datum(y: Length, u: axis, v: axis) {\n  \
         at := fix(origin == (0mm, y, 0mm)) plane\n  \
         at.u parallel(sense: same) u\n  at.v parallel(sense: same) v\n}\n\
         component Skeleton() {\n  far_ := Datum(y: 100mm, u: std.x, v: std.z)\n  \
         far := {at: far_.at}\n}\n"
    };
    let pinned = if pin {
        "component Pin() {\n  body := solid(std.solids.Tube(std.z, at: std.origin, r: 5mm, \
         from: 0mm, to: 20mm))\n}\npin := Pin()\n\
         pin seats(turn: 0deg, up: std.y, east: std.x) skeleton.far.at.origin\n"
    } else {
        ""
    };
    format!("unit mm\nuse std\nuse std.solids\nuse std.place (seats)\n{drawn}\
             skeleton := Skeleton()\n{pinned}")
}

#[test]
fn a_skeleton_drawn_by_a_part_inside_it_stands_with_a_part_seated_on_it() {
    let e = whole(&reported(false, true));
    assert!(near(at(&e, "skeleton.far_.at.origin"), [0.0, 100.0, 0.0]));
    // it stands in the world, as it does alone: no frame is made for it
    assert!(e.map.ent_named("skeleton#frame").is_none());
    let pin = e.sketch.basis(crate::common::ent(&e, "pin#frame").i());
    assert!(near(pin.normal(), [0.0, 1.0, 0.0]) && near(pin.u, [1.0, 0.0, 0.0]), "{pin:?}");
}

#[test]
fn a_skeleton_drawn_by_a_part_inside_it_stands_alone() {
    let e = whole(&reported(false, false));
    assert!(near(at(&e, "skeleton.far_.at.origin"), [0.0, 100.0, 0.0]));
}

#[test]
fn a_skeleton_that_draws_its_own_plane_stands_with_a_part_seated_on_it() {
    let e = whole(&reported(true, true));
    assert!(near(at(&e, "skeleton.at.origin"), [0.0, 100.0, 0.0]));
}

#[test]
fn what_reads_an_instance_does_not_place_it() {
    for (reads, r) in [
        // its own datums, and a mate written out along two of its axes, a row more than it takes
        ("p seats(turn: 0deg, up: s.std.y, east: s.std.x) s.std.origin\n", [30.0, 0.0, 0.0]),
        ("p.std.origin coincident s.far.at.origin\np.std.x parallel s.std.x\n\
          p.std.y parallel s.std.y\n", [30.0, 100.0, 0.0]),
        // through a point placed from it
        ("q := point\nq raised(d: 12mm, along: std.z) s.far.at.origin\n\
          p seats(turn: 0deg, up: std.z, east: std.x) q\n", [30.0, 100.0, 12.0]),
    ] {
        // whichever is written first
        for decls in ["s := Skeleton()\np := Post()\n", "p := Post()\ns := Skeleton()\n"] {
            let e = whole(&with(&format!("{decls}{reads}")));
            assert!(near(at(&e, "p.r"), r), "{reads}: {:?}", at(&e, "p.r"));
            assert!(near(at(&e, "s.far_.at.origin"), [0.0, 100.0, 0.0]), "{reads}");
        }
    }
}

#[test]
fn an_instance_nothing_places_stands_in_the_frame_around_its_call() {
    // in the body of a placed instance, and in an `in` block's frame: carried by it
    let car = "component Car() {\n  s := Skeleton()\n  p := Post()\n  \
               p seats(turn: 0deg, up: std.z, east: std.x) s.far.at.origin\n}\n\
               o := fix((10mm, 20mm, 30mm)) point\nc := Car()\n\
               c seats(turn: 90deg, up: std.z, east: std.x) o\n";
    let e = whole(&with(car));
    assert!(near(at(&e, "c.s.far_.at.origin"), [-90.0, 20.0, 30.0]));
    assert!(near(at(&e, "c.p.r"), [-90.0, 50.0, 30.0]));
    let arm = "o := fix((10mm, 20mm, 30mm)) point\nin (arm := frame) {\n  s := Skeleton()\n}\n\
               arm.origin coincident o\narm.u parallel(sense: same) std.y\n\
               arm.v parallel(sense: same) std.z\np := Post()\n\
               p seats(turn: 0deg, up: std.z, east: std.x) s.far.at.origin\n";
    let e = whole(&with(arm));
    assert!(near(at(&e, "s.far_.at.origin"), [10.0, 20.0, 130.0]));
    assert!(near(at(&e, "p.r"), [40.0, 20.0, 130.0]));
}

#[test]
fn an_instance_a_statement_places_is_placed_by_it() {
    // put on a thing held, and a thing held put on it
    for mate in ["s.std.origin coincident o\ns.std.x parallel(sense: same) std.y\n\
                  s.std.z parallel(sense: same) std.z\n",
                 "o coincident s.std.origin\nstd.y parallel(sense: same) s.std.x\n\
                  std.z parallel(sense: same) s.std.z\n"] {
        let e = whole(&with(&format!(
            "o := fix((10mm, 20mm, 30mm)) point\ns := Skeleton()\n{mate}")));
        assert!(near(at(&e, "s.far_.at.origin"), [-90.0, 20.0, 30.0]), "{mate}");
    }
    // a part held elsewhere put on it: it goes to the part
    let e = whole(&with("o := fix((10mm, 20mm, 30mm)) point\ns := Skeleton()\np := Post()\n\
        p seats(turn: 0deg, up: std.z, east: std.x) o\np.r coincident s.far.at.origin\n\
        p.std.x parallel(sense: same) s.std.x\np.std.z parallel(sense: same) s.std.z\n"));
    assert!(near(at(&e, "s.far_.at.origin"), [40.0, 20.0, 30.0]));
}

#[test]
fn a_mate_left_unfinished_reports_what_it_leaves() {
    // its turn, and where the point it is put on stands
    for (mate, dof) in [("s.std.origin coincident std.origin\n", 3),
                        ("std.origin coincident s.std.origin\n", 3),
                        ("q := point\ns.std.origin coincident q\n", 6)] {
        let (n, free) = freedoms(&mut solved(&with(&format!("s := Skeleton()\n{mate}"))));
        assert_eq!(n, dof, "{mate}");
        assert!(free.contains(&"s.attitude".to_string()), "{mate}: {free:?}");
    }
    // a part that may only turn about its own z, square to it: what it is put on is not free
    let (n, free) = freedoms(&mut solved(&with("s := Skeleton()\np := Post()\n\
        p.std.origin coincident std.origin\np.std.z parallel std.y\n\
        p.std.z perpendicular s.std.x\np.std.z perpendicular s.std.z\n")));
    assert_eq!(n, 5);
    assert!(free.contains(&"s.attitude".to_string()), "{free:?}");
}

#[test]
fn two_that_nothing_places_and_cannot_both_stand_are_said() {
    let mates = "p seats(turn: 0deg, up: std.z, east: std.x) s.far.at.origin\n\
                 p.r coincident t.far.at.origin\n";
    for decls in ["s := Skeleton()\nt := Skeleton()\n", "t := Skeleton()\ns := Skeleton()\n"] {
        let mut e = solved(&with(&format!("{decls}p := Post()\n{mates}")));
        let said = forks(&e);
        assert!(said.len() == 1 && said[0].starts_with("`s` and `t` are each placed by nothing"),
                "{said:?}");
        assert!(freedoms(&mut e).1.contains(&"s.origin".to_string()));
        // one of them seated, as it says, the other comes to it
        let e = whole(&with(&format!("{decls}p := Post()\n{mates}\
            s seats(turn: 0deg, up: std.z, east: std.x) std.origin\n\
            t.std.x parallel(sense: same) std.x\nt.std.z parallel(sense: same) std.z\n")));
        assert!(forks(&e).is_empty());
        assert!(near(at(&e, "t.far_.at.origin"), [30.0, 100.0, 0.0]));
    }
    // and two that no one thing is put on both stand
    let e = whole(&with("s := Skeleton()\nt := Skeleton()\np := Post()\nq := Post()\n\
        p seats(turn: 0deg, up: std.z, east: std.x) s.far.at.origin\n\
        q seats(turn: 0deg, up: std.y, east: std.x) t.far.at.origin\n"));
    assert!(forks(&e).is_empty());
}

#[test]
fn a_mirrored_instance_nothing_places_stands() {
    let e = whole(&with("component Wing() {\n  in std.front { q := fix((10mm, 30mm)) point }\n}\n\
        s := Wing() mirrored(side)\np := Post()\np seats(turn: 0deg, up: std.z, east: std.x) s.q\n\
        k := Post()\nk.std.origin coincident s.std.origin\n\
        k.std.z parallel(sense: same) s.std.z\nk.std.x parallel(sense: same) s.std.x\n"));
    assert!(near(at(&e, "p.r"), [20.0, 0.0, 30.0]));
    assert!(near(at(&e, "k.r"), [-30.0, 0.0, 0.0]));
}

#[test]
fn a_body_that_mirrors_in_the_worlds_planes_may_be_read() {
    // refused (E112) where a frame is made for it, which nothing places
    let two = "component Two() {\n  a := Post()\n  b := a mirrored(side)\n  \
               far := {at: std.front}\n}\n\
               s := Two()\np := Post()\n";
    let e = whole(&with(&format!(
        "{two}p seats(turn: 0deg, up: std.z, east: std.x) s.far.at.origin\n")));
    assert!(near(at(&e, "p.r"), [30.0, 0.0, 0.0]));
    let e = build(&with(&format!(
        "{two}s seats(turn: 0deg, up: std.z, east: std.x) p.std.origin\n")));
    assert!(e.diags.iter().any(|d| d.code == Code::E112), "{:?}", e.diags);
}

#[test]
fn two_a_point_is_placed_from_stand_only_where_it_reaches_both() {
    // where the drawing solves the two have come together, and there either may move every way: it
    // is asked where they stand, 100 apart, which 95 does not reach and 105 does
    let near_both = |far: u32| with(&format!("a := Post()\nb := Skeleton()\nst := point\n\
        o := Post()\nst distance({far}mm) a.std.origin\nst distance(75mm) b.far.at.origin\n\
        o.std.origin coincident st\n"));
    let e = solved(&near_both(20));
    assert!(forks(&e).len() == 1, "{:?}", e.diags);
    let e = solved(&near_both(30));
    assert!(forks(&e).is_empty(), "{:?}", e.diags);
    assert!(near(at(&e, "b.far_.at.origin"), [0.0, 100.0, 0.0]));
    // and so of one called in a frame of its own, which stands where the frame does
    for (x, said) in [(0, 0), (80, 1)] {
        let e = solved(&with(&format!("in (g := frame) {{\n  a := Post()\n}}\n\
            fix(dir == (1, 0, 0)) g.u\nfix(dir == (0, 1, 0)) g.v\n\
            fix(origin == ({x}, 0, 0)) g\nb := Skeleton()\nst := point\n\
            st distance(30mm) a.std.origin\nst distance(75mm) b.far.at.origin\n")));
        assert_eq!(forks(&e).len(), said, "{:?}", e.diags);
    }
    // one alone, and the other fixed, nothing reading its frame: it moves where it must, and
    // stands where it need not
    for (far, dof) in [(20, 7), (33, 1)] {
        let mut e = solved(&with(&format!("a := Post()\nb := Post()\nst := point\n\
            st distance({far}mm) a.std.origin\nst distance(5mm) b.r\n")));
        assert!(forks(&e).is_empty(), "{:?}", e.diags);
        assert_eq!(freedoms(&mut e).0, dof, "{far}");
    }
}
