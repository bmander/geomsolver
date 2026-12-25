//! A union drawn over its body's own faces is joined after the cuts (rounds.md), so it fills what
//! one of them takes where the two meet, and the statement that wrote it is told so (#993, W124).
//! The body is as the rule makes it.  One drawn over the faces of what the body is made of is cut
//! too; one that reads the cut's own faces fills it by what it says, and a round's fill is the
//! edge's: neither is said, nor one clear of every cut.
use gcs_core::program::{self, Code};
use gcs_core::solve::{solve, SolveOpts};
use std::f64::consts::PI;

const BLOCK: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds (round)\n\
    in std.top {\n  a := point\n  b := point hint((40, 0))\n  c := point hint((40, 30))\n  \
    d := point hint((0, 30))\n  fix((0, 0)) a\n  fix((40, 0)) b\n  fix((40, 30)) c\n  fix((0, 30)) d\n  \
    (south := line(a, b)) -> (east := line(b, c)) -> (north := line(c, d)) -> (west := line(d, a)) -> close\n  \
    m := point\n  fix((20, 15)) m\n  hole := circle(center: m) hint(r: 4)\n  radius(4mm) hole\n}\n\
    low := solid(std.solids.Prism(face(south, east, north, west), from: 0mm, to: 10mm))\n\
    drill := solid(std.solids.Prism(face(hole), from: 0mm, to: 30mm))\npart := solid(low)\n";

/// What W124 says of the document, and `part`'s volume.
fn said(tail: &str) -> (Vec<String>, f64) {
    let mut e = crate::common::build(&format!("{BLOCK}{tail}"));
    solve(&mut e.sketch, SolveOpts::default());
    let of = program::solid_diagnostics(&e.sketch, &e.map, &e.program).into_iter()
        .filter(|d| d.code == Code::W124).map(|d| d.message).collect();
    let part = e.sketch.solid_called("part").expect("a part");
    let x = e.sketch.exact_solid(part).unwrap_or_else(|m| panic!("the part builds: {m}"));
    (of, gcs_core::brep::props::volume(&x.brep))
}

/// Six more millimetres over the top face of `of`, over the whole of it or, `within`, by it alone.
fn raised(of: &str, whole: bool) -> String {
    let low = if whole { format!("p in {of}.far.side") } else { format!("p not in {of}.near.side") };
    format!("raised := solid({{ p | p distance(<= 6mm, side: outside) {of}.near\n  {low}\n  \
        p in {of}.south.side\n  p in {of}.east.side\n  p in {of}.north.side\n  p in {of}.west.side }})\n\
        raised union part\ndrill cut part\n")
}

fn close(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want, "{what}: {got} against {want}");
}

#[test]
fn a_union_over_the_bodys_own_faces_filling_a_cut_is_said() {
    let want = "`raised` is drawn over `part`'s own faces, so it is joined after `drill` is cut, and \
        fills some of what it takes: draw it over the faces of a solid `part` is made of, and it is \
        cut too";
    let hole = 16.0 * PI;
    for (what, tail, volume) in [
        ("the hole filled", raised("part.low", true), 19200.0),
        ("the hole covered", raised("part.low", false), 19200.0 - 10.0 * hole),
    ] {
        let (of, v) = said(&tail);
        assert_eq!(of, [want], "{what}");
        close(what, v, volume);
    }
    let (of, v) = said(&raised("low", true));
    assert_eq!(of, Vec::<String>::new());
    close("cut too", v, 16.0 * (1200.0 - hole));
}

#[test]
fn a_fill_that_means_it_or_meets_no_cut_is_not_said() {
    for (what, tail) in [
        ("the hole taken out", "plug := solid({ p | p not in part.drill.hole.side; p in part.low.near.side; \
            p in part.low.far.side })\nplug union part\ndrill cut part\n".to_string()),
        ("a pad beside the hole", "pad := solid({ p | p not in part.low.near.side; \
            p distance(<= 6mm, side: outside) part.low.near\n  p in part.low.west.side; \
            p distance(<= 5mm, side: inside) part.low.west; p in part.low.south.side; \
            p in part.low.north.side })\npad union part\ndrill cut part\n".to_string()),
        ("a round", "drill cut part\npart.low.near round(r: 1mm) part\n".to_string()),
    ] {
        assert_eq!(said(&tail).0, Vec::<String>::new(), "{what}");
    }
}

/// A drawing's own objects are built past every warning (`solid_errors`): what only one would come of
/// is not asked there, nor is it an error.
#[test]
fn no_warning_is_said_where_only_errors_are_asked() {
    let mut e = crate::common::build(&format!("{BLOCK}{}", raised("part.low", true)));
    solve(&mut e.sketch, SolveOpts::default());
    let all = program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(all.iter().any(|d| d.code == Code::W124));
    // the same warning alone, as a page's worker asks it, and the cheap question before it
    let alone = program::solved_warnings(&e.sketch, &e.map, &e.program);
    let texts = |ds: &[program::Diag]| ds.iter().filter(|d| d.code == Code::W124).map(|d| (d.span.lo, d.message.clone())).collect::<Vec<_>>();
    assert_eq!((alone.len(), texts(&alone)), (1, texts(&all)));
    assert!(program::may_warn(&e.sketch));
    let plain = crate::common::build(BLOCK);
    assert!(!program::may_warn(&plain.sketch));
    let codes: Vec<&str> = program::solid_errors(&e.sketch, &e.map, &e.program).iter().map(|d| d.code.as_str()).collect();
    assert_eq!(codes, Vec::<&str>::new());
}
