//! Counts that measure the solved drawing (#1056): `repeat ceil(length(rafter) / 7in) as i { … }`,
//! read where the drawing solves, and the block made with that many.

use crate::common::parsed::{determined, read};
use gcs_core::model::{EntKind, EntRef};
use gcs_core::program::Elaborated;

/// A wall 96in long the seeds draw at 70in, and `body` beside it.
fn wall(body: &str) -> String {
    format!("unit in\nuse std\nin std.front {{\n  a := point hint((0, 0))\n  \
        a coincident std.origin\n  b := point hint((70, 9))\n  a level(up) b\n  \
        a distance(96in, along: right) b\n  wall := line(a, b)\n{body}}}\n")
}

/// A block of `head`, a point every 16in along the wall.
fn studs(head: &str) -> String {
    wall(&format!("  {head} as i {{\n    c := point hint((16 * i, 1))\n    c coincident wall\n    \
        a distance(16in * i, along: right) c\n  }}\n"))
}

/// `n` lines up the page from the wall's corner, `len` apart, each a count of `of`.
fn rows(name: &str, of: &str) -> String {
    format!("  repeat ceil(length({of}) / 10in) as j {{\n    {name} := point hint((1, 10 * j))\n    \
        a level(right) {name}\n    a distance(10in * j, along: up) {name}\n  }}\n")
}

/// How many copies of `name` the document made.
fn copies(src: &str, name: &str) -> usize {
    made(&determined(src), name)
}

/// How many of `e`'s points stand under `name` in a copy of a block, each under its own key.
fn made(e: &Elaborated, name: &str) -> usize {
    (0..e.sketch.count(EntKind::Point)).filter_map(|p| e.map.name_of(EntRef::point(p)))
        .filter(|k| k.contains('#') && k.rsplit('.').next() == Some(name)).count()
}

/// The code and words of each error in `src`.
fn refused(src: &str) -> Vec<String> {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    gcs_core::program::elaborate(&prog).errors()
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
}

/// **The count follows the geometry**: siding courses up a slope only its run and rise are stated
/// for, more of them on a steeper one.
#[test]
fn courses_follow_a_slope() {
    let slope = |rise: &str| format!("unit in\nuse std\nrun := 144in\nrise := {rise}\n\
        in std.front {{\n  eave := point\n  eave coincident std.origin\n  \
        foot := point hint((run, 0in))\n  eave distance(run, along: right) foot\n  \
        foot level(up) eave\n  ridge := point hint((run, rise))\n  \
        foot distance(rise, along: up) ridge\n  ridge level(right) foot\n  \
        rafter := line(eave, ridge)\n  repeat ceil(length(rafter) / 7in) as i {{\n    \
        c := point hint((i * 6in, i * 3in))\n    c coincident rafter\n    \
        eave distance(i * 7in, along: rafter) c\n  }}\n}}\n");
    assert_eq!(copies(&slope("72in"), "c"), 23);
    assert_eq!(copies(&slope("108in"), "c"), 26);
}

/// **A whole number of spacings is one**, whatever the solve left in the last bits, read where the
/// drawing solves and never where it is seeded; a count that is no whole number is refused.
#[test]
fn a_whole_number_of_spacings_is_counted_whole() {
    for head in ["repeat ceil(length(wall) / 16in)", "repeat floor(length(wall) / 16in)",
                 "repeat length(wall) / 16in"] {
        assert_eq!(copies(&studs(head), "c"), 6, "{head}");
    }
    assert_eq!(copies(&studs("repeat floor(length(wall) / 16in) + 1"), "c"), 7);
    // through a function of numbers, which is the expression it stands for
    let pieces = format!("{}component pieces(l: Length, s: Length) := ceil(l / s)\n",
        studs("repeat pieces(length(wall), 16in)"));
    assert_eq!(copies(&pieces, "c"), 6);
    use gcs_core::expr::whole;
    assert_eq!([whole(6.0 + 1e-8), whole(6.0 - 1e-8), whole(5.94)], [Some(6.0), Some(6.0), None]);
}

/// A copy is named from outside the block as any other's is, though no pass had it at first.
#[test]
fn a_counted_copy_is_named_outside() {
    let src = |k: u32| wall(&format!("{}  d := point hint((3, 3))\n  d coincident c[{k}]\n",
        "  repeat ceil(length(wall) / 16in) as i {\n    c := point hint((16 * i, 1))\n    \
         c coincident wall\n    a distance(16in * i, along: right) c\n  }\n"));
    determined(&src(5));
    assert!(refused(&src(6)).iter().any(|m| m.contains("no such entity: `c[6]`")));
}

/// **A count may wait on another's**: one that measures what another block makes, and one that
/// measures a length another's copies state, are each read once those copies are made.
#[test]
fn counts_are_read_in_the_order_they_wait() {
    let studs = "  repeat ceil(length(wall) / 16in) as i {\n    c := point hint((16 * i, 1))\n    \
        c coincident wall\n    a distance(16in * i, along: right) c\n  }\n";
    // measuring a line between two copies, which the first pass has not
    let between = wall(&format!("{studs}  last := line(c[0], c[5])\n{}", rows("e", "last")));
    assert_eq!((copies(&between, "c"), copies(&between, "e")), (6, 8));
    // a length the second block's copies state, 50in where it is seeded
    let stated = wall(&format!("  p := point hint((1, 50))\n  a level(right) p\n  \
        top := line(a, p)\n{}  repeat ceil(length(wall) / 90in) as i {{\n    \
        when i == 0 {{ a distance(80in, along: up) p }}\n  }}\n", rows("e", "top")));
    assert_eq!(copies(&stated, "e"), 8);
}

/// **A count its own copies change is refused**, naming what it came to without them and with.
#[test]
fn a_count_that_depends_on_its_copies_is_refused() {
    let src = wall("  p := point hint((1, 50))\n  a level(right) p\n  top := line(a, p)\n  \
        repeat ceil(length(top) / 10in) as j { a distance(80in, along: up) p }\n");
    let said = refused(&src);
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].starts_with("E107 `ceil(length(top) / 10in)` is 5 where the drawing solves \
        without its copies and 8 with them"), "{said:?}");
}

/// A `ring`'s count and a `cycle`'s are read the same way.
#[test]
fn a_ring_and_a_cycle_are_counted_too() {
    let ring = "unit mm\nuse std\nin std.front {\n  o := point\n  o coincident std.origin\n  \
        rim := radius(50mm) circle(center: o)\n  ring floor(length(rim) / 40mm) about o as i {\n    \
        h := point hint((40, 0))\n    o distance(40mm) h\n    o level(right) h\n  }\n}\n";
    assert_eq!(made(&read(ring), "h"), 7, "314mm round, 40mm apart");
    let cycle = wall("  cycle length(wall) / 32in as i {\n    k := point hint((i, i))\n  }\n");
    assert_eq!(made(&read(&cycle), "k"), 3);
}

/// **A measurement's names are the statement's**: a formal is what the call gave, a name outside
/// the block is read from inside it, and each copy of a chain's walk measures its own link — in a
/// count and in a claim.
#[test]
fn a_measurement_reads_formals_and_the_scopes_around_it() {
    let src = format!("{}\ncomponent Studs(rail: line, pitch: Length) {{\n  in std.front {{\n    \
        claim length(rail) <= 96in\n    repeat 2 as n {{ claim length(rail) >= 96in }}\n    \
        repeat ceil(length(rail) / pitch) as i {{\n      c := point hint((16 * i, 1))\n      \
        c coincident rail\n      rail.p1 distance(pitch * i, along: right) c\n    }}\n  }}\n}}\n\
        s := Studs(rail: wall, pitch: 16in)\n", wall("  repeat 2 as n { claim length(wall) == 96in }\n"));
    let e = determined(&src);
    assert_eq!(made(&e, "c"), 6);
    let said: Vec<_> = e.measured_claims.iter()
        .map(|c| gcs_core::program::judge_measured(&e.sketch, &e.map, c))
        .map(|j| (j.holds.unwrap(), j.reads[0].0.clone())).collect();
    let on = |name: &str| (true, format!("length({name})"));
    assert_eq!(said, [on("wall"), on("wall"), on("s.rail"), on("s.rail"), on("s.rail")]);
    let walked = wall("  q := point hint((96, 40))\n  b level(right) q\n  \
        b distance(32in, along: up) q\n  far := line(b, q)\n  repeat e in [wall, far] as k {\n    \
        repeat ceil(length(e) / 16in) as i {\n      g := point hint((1, i))\n      \
        a level(right) g\n      a distance(1in * (i + 10 * k), along: up) g\n    }\n  }\n");
    assert_eq!(copies(&walked, "g"), 6 + 2);
}

/// What is no count is said at the block, once: a length, a number below nothing or between two
/// whole ones, a name for nothing, and geometry with no such measure.
#[test]
fn what_is_no_count_is_refused() {
    for (count, code, words) in [
        ("length(wall)", "E103", "a count is a plain number, and this is"),
        ("floor(-length(wall) / 16in)", "E103", "is -6, which is not a count"),
        ("length(wall) / 17in", "E103", "which is not a count"),
        ("ceil(length(wal) / 16in)", "E101", "`wal` names no geometry here"),
        ("ceil(length(a) / 16in)", "E101", "`a` is a point, and a length is"),
        ("ceil(length(wall) / pitch)", "E101", "`pitch` is not a number here"),
    ] {
        let said = refused(&studs(&format!("repeat {count}")));
        assert!(said.len() == 1 && said[0].starts_with(code) && said[0].contains(words),
            "{count}: {said:?}");
    }
}

/// A point `brace` made in a `when COND` beside the wall.
fn braced(cond: &str) -> String {
    wall(&format!("  when {cond} {{\n    brace := point hint((40, 30))\n    \
        a level(right) brace\n    a distance(30in, along: up) brace\n  }}\n"))
}

/// **A `when` may measure the drawing too**: decided where it solves and not where it is seeded,
/// a length within the solve's tolerance of the number it is held against being that number.
#[test]
fn a_when_is_decided_where_the_drawing_solves() {
    for (cond, made) in [
        ("length(wall) > 80in", true), // 70in where it is seeded
        ("length(wall) < 80in", false),
        ("length(wall) > 96in", false),
        ("length(wall) >= 96in", true),
        ("length(wall) == 96in", true),
        ("not length(wall) == 96in", false),
        ("length(wall) > 80in and 1 == 2", false),
        ("length(wall) / 16in > 5.5 or 1 == 2", true),
    ] {
        let e = determined(&braced(cond));
        assert_eq!(e.map.ent_named("brace").is_some(), made, "{cond}");
    }
}

/// A `when` its own block turns is refused, naming how it came out; what it cannot compare or
/// name is said at the block, once.
#[test]
fn a_when_its_own_block_turns_is_refused() {
    let src = wall("  p := point hint((1, 50))\n  a level(right) p\n  top := line(a, p)\n  \
        when length(top) < 60in { a distance(80in, along: up) p }\n");
    let said = refused(&src);
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].starts_with("E107 `length(top) < 60in` holds where the drawing solves without \
        its block and does not hold with it"), "{said:?}");
    for (cond, code, words) in [
        ("length(wall) > 96", "E103", "cannot be compared"),
        ("length(wal) > 96in", "E101", "`wal` names no geometry here"),
        ("length(wall) > long", "E101", "`long` is not a number here"),
    ] {
        let said = refused(&braced(cond));
        assert!(said.len() == 1 && said[0].starts_with(code) && said[0].contains(words),
            "{cond}: {said:?}");
    }
}

/// A `when` in a repeated copy measures what stands around it, and one may hold a count.
#[test]
fn a_when_and_a_count_stand_in_each_other() {
    let src = wall("  when length(wall) > 80in {\n    repeat ceil(length(wall) / 16in) as i {\n      \
        when length(wall) - 16in * i > 40in {\n        g := point hint((1, i))\n        \
        a level(right) g\n        a distance(1in * i, along: up) g\n      }\n    }\n  }\n");
    assert_eq!(copies(&src, "g"), 4, "at 96, 80, 64 and 48in left");
}
