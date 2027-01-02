//! **A call in a valued frame's block is carried whole** (#1866): what an instance draws stands
//! where the frames' values put it however the plane it draws in reaches it — handed by position,
//! by label, in a group or by the call around it, a standard plane, one the document makes or one
//! an instance does, or a standard datum its own body names.  Only a plane the block itself drew
//! something in was carried before, and the instance stood at rest, nothing said.
//!
//! Every case is a peg drawn at rest in the block of frames valued 30° and 7° about `o`, and is
//! held to the same peg drawn directly in a plane turned 37°, its points and its exact B-rep's
//! corners, to `EXACT`; and to 90° with all of it on one frame or the other.
use gcs_core::program::{Elaborated, Severity};
use gcs_core::space::{norm, sub};

use crate::common::parsed::determined;

const EXACT: f64 = 1e-9;

/// The definitions the cases call, and the point every frame turns about.
const DEFS: &str = "unit mm
use std
use std.solids
use std.place (coords)
use std.motion (spins)
component Peg(pl: plane) gives (rim: circle) {
  in pl {
    c := point
    c coords(du: 20mm, dv: 3mm) pl
    rim := circle(center: c)
    radius(5mm) rim
  }
  body := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
}
component Own(du: Length) {
  in std.front {
    c := point
    c coords(du: du, dv: 3mm) std.front
    rim := circle(center: c)
    radius(5mm) rim
  }
  body := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
}
component Slid() {
  a := std.origin at(along: std.x) 20mm
  c := a at(along: std.z) 3mm
}
component Along(d: axis, from: point) {
  a := from at(along: d) 20mm
  c := a at(along: std.z) 3mm
}
component Hands(pl: plane) { inner := Peg(pl) }
component Calls(du: Length) { inner := Own(du: du) }
component Two(a: plane, b: plane) {
  pa := Peg(a)
  pb := Peg(pl: b)
}
component Grouped(g: group) { inner := Peg(g.pl) }
component Square() gives (at: plane) { at := plane(u: std.y, v: std.z) }
component On(pl: plane) gives (at: plane) { at := plane(u: pl.u, v: pl.v) }
in std.top {
  o := point
  o coords(du: 0mm, dv: 0mm) std.top
}
";

/// Frames `f` and `g` in it, `body` in `g`'s block, valued `turns`, and `pre` before them.
fn nested(pre: &str, body: &str, turns: [f64; 2]) -> String {
    format!("{DEFS}{pre}\nin (f := frame) {{\n  in (g := frame) {{\n{body}\n  }}\n}}\n\
             f spins(1) o\nfix(value == {}deg) f\ng spins(1) o\nfix(value == {}deg) g\n",
            turns[0], turns[1])
}

/// Frame `f` alone, `body` in its block.
fn single(body: &str, turn: f64) -> String {
    format!("{DEFS}in (f := frame) {{\n{body}\n}}\nf spins(1) o\nfix(value == {turn}deg) f\n")
}

/// What `name` names, `u[1].c` the `c` of a block's copy 1 of `u`.
fn index(e: &Elaborated, name: &str) -> usize {
    e.map.entity_path(&e.sketch, name).unwrap_or_else(|| panic!("no `{name}`")).i()
}

fn at(e: &Elaborated, name: &str) -> [f64; 3] {
    e.sketch.world_point(index(e, name))
}

/// The corners of solid `name`'s exact B-rep where they stand in the world.
fn corners(e: &Elaborated, name: &str) -> Vec<[f64; 3]> {
    let x = e.sketch.exact_solid(index(e, name)).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    x.brep.check(1e-9 * x.brep.size()).unwrap_or_else(|k| panic!("`{name}`: {}", k.msg));
    x.brep.vertices().iter()
        .map(|v| [0, 1, 2].map(|k| x.origin[k] + v.p[k] / x.mm)).collect()
}

/// A peg drawn directly where `turn` puts the one drawn on the front plane, or the side.
fn direct(plane: &str, turn: f64) -> Elaborated {
    // the axis the peg's plane runs along at rest, turned
    let along = turn + if plane == "side" { 90.0 } else { 0.0 };
    let (s, c) = along.to_radians().sin_cos();
    determined(&format!("{DEFS}ax := axis\nfix(dir == ({c:.17}, {s:.17}, 0), \
        origin == (0, 0, 0)) ax\nturned := plane(u: ax, v: std.z)\np := Peg(turned)\n"))
}

/// `src`'s peg `name` stands where the peg drawn directly does, point and solid.
fn stands(src: &str, name: &str, plane: &str, turn: f64) {
    let (e, d) = (determined(src), direct(plane, turn));
    let (got, want) = (at(&e, &format!("{name}.c")), at(&d, "p.c"));
    assert!(norm(sub(got, want)) < EXACT, "{name}.c at {got:?}, not {want:?}, in\n{src}");
    let (got, want) = (corners(&e, &format!("{name}.body")), corners(&d, "p.body"));
    assert!(!got.is_empty() && got.len() == want.len(), "{got:?} against {want:?}");
    for p in &got {
        let found = want.iter().any(|q| norm(sub(*p, *q)) < EXACT);
        assert!(found, "{name}: corner {p:?}, of {want:?}");
    }
}

/// `body`'s pegs, each with the plane it is drawn on, at every way of sharing the turn.
fn carried(pre: &str, body: &str, pegs: &[(&str, &str)]) {
    for turns in [[30.0, 7.0], [90.0, 0.0], [0.0, 90.0]] {
        let src = nested(pre, body, turns);
        for (name, plane) in pegs {
            stands(&src, name, plane, turns[0] + turns[1]);
        }
    }
}

/// **The issue's document**: `upright`, handed a plane the block draws nothing in, stands where the
/// frames' values put it, as `flat` does.
#[test]
fn an_instance_handed_a_plane_the_block_draws_nothing_in_is_carried() {
    let drawn = "in std.top {\n d := point\n d coords(du: 12mm, dv: 0mm) std.top\n }\n";
    carried("", &format!("{drawn}flat := Peg(std.top)\nupright := Peg(std.front)"),
            &[("upright", "front")]);
    // by label, another plane, two of them, and nothing else drawn in the block
    carried("", "u := Peg(pl: std.side)", &[("u", "side")]);
    carried("", "u := Two(std.front, b: std.side)", &[("u.pa", "front"), ("u.pb", "side")]);
}

/// **However the plane is handed**: one the document makes, one an instance makes, in the block or
/// outside it, handed on by the call around, and in a group, written there, defined in the block or
/// in the document.
#[test]
fn a_plane_is_carried_however_it_is_handed() {
    carried("made := plane(u: std.y, v: std.z)", "u := Peg(made)", &[("u", "side")]);
    carried("st := On(std.side)", "u := Peg(st.at)", &[("u", "side")]);
    carried("", "st := On(std.side)\nu := Peg(st.at)", &[("u", "side")]);
    // one over its body's own axes, the normal of what carries them among them, which meet
    carried("", "st := Square()\nu := Peg(st.at)", &[("u", "side")]);
    carried("", "u := Hands(std.front)", &[("u.inner", "front")]);
    carried("", "u := Grouped({pl: std.front})", &[("u.inner", "front")]);
    carried("gg := {pl: std.front, n: 3}", "u := Grouped(gg)", &[("u.inner", "front")]);
    carried("gg := {pl: std.front, n: 3}", "u := Peg(gg.pl)", &[("u", "front")]);
}

/// **A plane carried already is carried once**: drawn in where an instance of the block makes it,
/// whether or not the block draws in the plane that instance was handed.
#[test]
fn a_plane_an_instance_of_the_block_makes_is_carried_once() {
    let peg = "in st.at {\n c := point\n c coords(du: 20mm, dv: 3mm) st.at\n }";
    let also = "in std.side {\n d := point\n d coords(du: 1mm, dv: 0mm) std.side\n }";
    for beside in ["", also] {
        let body = format!("st := On(std.side)\n{beside}\n{peg}");
        let e = determined(&nested("", &body, [30.0, 7.0]));
        let (got, want) = (at(&e, "c"), at(&direct("side", 37.0), "p.c"));
        assert!(norm(sub(got, want)) < EXACT, "{got:?}, not {want:?}");
    }
}

/// **A definition that names its datums itself** reads the world as the frames carry it: its
/// planes, its axes and its origin, in the body called or one that body calls.
#[test]
fn a_body_reads_the_datums_as_the_frames_carry_them() {
    carried("", "u := Own(du: 20mm)", &[("u", "front")]);
    carried("", "u := Calls(du: 20mm)", &[("u.inner", "front")]);
    for (body, plane) in [("u := Slid()", "front"), ("u := Along(std.x, std.origin)", "front"),
                          ("u := Along(std.y, from: std.origin)", "side")] {
        let e = determined(&nested("", body, [30.0, 7.0]));
        let (got, want) = (at(&e, "u.c"), at(&direct(plane, 37.0), "p.c"));
        assert!(norm(sub(got, want)) < EXACT, "{body}: {got:?}, not {want:?}");
    }
}

/// **In a definition's own valued frames**, a plane it was handed, its instance standing in the
/// world or in a frame placed elsewhere.
#[test]
fn a_definitions_valued_frames_carry_what_it_was_handed() {
    let host = "component Host(pl: plane, g0: group) {
  in std.top {
    o := point
    o coords(du: 0mm, dv: 0mm) std.top
  }
  in (f := frame) {
    in (g := frame) {
      u := Peg(pl)
      w := Grouped({pl: g0.pl})
      v := Own(du: 20mm)
    }
  }
  f spins(1) o
  fix(value == 30deg) f
  g spins(1) o
  fix(value == 7deg) g
}
";
    let src = format!("{DEFS}{host}hh := Host(std.front, {{pl: std.side}})\n");
    stands(&src, "hh.u", "front", 37.0);
    stands(&src, "hh.w.inner", "side", 37.0);
    stands(&src, "hh.v", "front", 37.0);
}

/// **In a block's copies and a `when`**, with what the block draws beside it.
#[test]
fn a_call_in_a_repeat_or_a_when_is_carried() {
    carried("", "repeat 2 as k {\n u := Peg(std.front)\n }",
            &[("u[0]", "front"), ("u[1]", "front")]);
    carried("", "when 1 == 1 {\n u := Peg(std.front)\n v := Own(du: 20mm)\n }",
            &[("u", "front"), ("v", "front")]);
}

/// **Three frames deep**, and in a plane of a single frame's block, where the plane the call is
/// drawn in is not the one it is handed.
#[test]
fn every_depth_of_frames_carries_what_it_calls() {
    let src = format!("{DEFS}in (f := frame) {{\n in (g := frame) {{\n in (h := frame) {{\n\
        u := Peg(std.front)\nv := Own(du: 20mm)\n }}\n }}\n}}\nf spins(1) o\ng spins(1) o\n\
        h spins(1) o\nfix(value == 30deg) f\nfix(value == 7deg) g\nfix(value == -80deg) h\n");
    stands(&src, "u", "front", -43.0);
    stands(&src, "v", "front", -43.0);
    for turn in [37.0, 90.0] {
        let src = single("in std.top {\n u := Peg(std.front)\n v := Own(du: 20mm)\n }", turn);
        stands(&src, "u", "front", turn);
        stands(&src, "v", "front", turn);
    }
}

/// **What is made of such an instance stands with it**: a solid over its face, in the block or
/// past it.
#[test]
fn a_solid_over_what_a_carried_instance_draws_stands_with_it() {
    let b = "b := solid(std.solids.Prism(face(u.rim), from: 0mm, to: 3mm))";
    let want = corners(&direct("front", 37.0), "p.body");
    for src in [nested("", &format!("u := Peg(std.front)\n{b}"), [30.0, 7.0]),
                format!("{}{b}\n", nested("", "u := Peg(std.front)", [30.0, 7.0]))] {
        let got = corners(&determined(&src), "b");
        assert!(got.len() == want.len());
        for p in &got {
            assert!(want.iter().any(|q| norm(sub(*p, *q)) < EXACT), "{p:?}, of {want:?}");
        }
    }
}

/// **A group whose plane the walk cannot carry is refused**, by the statement that hands it: a
/// group a definition was given, handed on whole.
#[test]
fn a_group_handed_on_whole_with_a_plane_in_it_is_refused() {
    let src = format!("{DEFS}component Host(gg: group) {{
  o := std.origin at(along: std.z) 0mm
  in (f := frame) {{
    in (g := frame) {{
      u := Grouped(gg)
    }}
  }}
  f turns(1) std.z
  fix(value == 30deg) f
  g turns(1) std.z
  fix(value == 7deg) g
}}
hh := Host({{pl: std.front}})
").replace("(spins)", "(spins, turns)");
    let (e, all) = crate::common::lenient::read(&src);
    let said: Vec<_> = e.diags.iter().filter(|d| d.code.as_str() == "E080").collect();
    assert!(said.len() == 1 && said[0].message.starts_with("`u` is handed `gg` whole, \
        whose `gg.pl` is a plane"), "{all:?}");
    assert_eq!(&src[said[0].span.lo as usize..said[0].span.hi as usize], "u := Grouped(gg)");
    // one with no plane in it is handed on as it is
    let src = src.replace("{pl: std.front}", "{p: std.origin, r: 5mm}")
        .replace("Grouped(g: group) { inner := Peg(g.pl) }",
                 "Grouped(g: group) { q := g.p at(along: std.z) 3mm }");
    let e = determined(&src);
    assert!(norm(sub(at(&e, "hh.u.q"), [0.0, 0.0, 3.0])) < EXACT);
}

/// The diagnostics `src` is refused with, each its code, its text's place in `src` and its words.
fn refused(src: &str) -> Vec<(String, String, String)> {
    let (e, _) = crate::common::lenient::read(src);
    e.diags.iter().filter(|d| d.severity() == Severity::Error).map(|d| {
        let at = &src[d.span.lo as usize..d.span.hi as usize];
        (d.code.as_str().to_string(), at.to_string(), d.message.clone())
    }).collect()
}

/// **Frames about axes that are not one**: the inner frame's turn, then the outer's.
#[test]
fn frames_about_two_axes_carry_a_call_inner_turn_first() {
    let src = format!("{DEFS}in (f := frame) {{\n in std.side {{\n q := point\n\
        q coords(du: 0mm, dv: 0mm) std.side\n }}\n in (g := frame) {{\n\
        u := Peg(std.front)\nv := Own(du: 20mm)\n }}\n}}\nf spins(1) o\n\
        fix(value == 30deg) f\ng spins(1) q\nfix(value == 7deg) g\n");
    // about `x` by 7, then about `z` by 30
    let (s, c) = 30f64.to_radians().sin_cos();
    let (t, k) = 7f64.to_radians().sin_cos();
    let d = determined(&format!("{DEFS}ax := axis\nfix(dir == ({c:.17}, {s:.17}, 0), \
        origin == (0, 0, 0)) ax\nup := axis\nfix(dir == ({:.17}, {:.17}, {k:.17}), \
        origin == (0, 0, 0)) up\nturned := plane(u: ax, v: up)\np := Peg(turned)\n",
        s * t, -c * t));
    let (e, want) = (determined(&src), corners(&d, "p.body"));
    for name in ["u", "v"] {
        let (got, at_) = (at(&e, &format!("{name}.c")), at(&d, "p.c"));
        assert!(norm(sub(got, at_)) < EXACT, "{name}.c at {got:?}, not {at_:?}");
        for p in corners(&e, &format!("{name}.body")) {
            assert!(want.iter().any(|q| norm(sub(p, *q)) < EXACT), "{name}: {p:?}, of {want:?}");
        }
    }
}

/// **A call placed by mates**, held to the world's datums in the block, is held to them as the
/// frames carry them.
#[test]
fn a_call_mated_to_the_datums_in_the_block_is_carried() {
    let body = "u := Own(du: 20mm)\nu.std.origin coincident std.origin\n\
                u.std.z parallel std.z\nu.std.x parallel std.x";
    carried("", body, &[("u", "front")]);
}

/// **A ring in the block** turns about a point as the frames carry it, and about an axis is
/// refused: a ring's axis is held where it stands.  What it cannot read is said as written.
#[test]
fn a_ring_in_the_block_turns_about_a_carried_point_and_no_axis() {
    let ring = |about: &str, body: &str| format!("in std.top {{\n d := point\n\
        d coords(du: 12mm, dv: 0mm) std.top\n ring 3 about {about} {{\n u := {body}\n }}\n }}");
    // (20, 0) at rest, a third of a turn on about (12, 0) or the origin, then 37 degrees
    for (about, x0) in [("d", 12.0), ("std.top.origin", 0.0)] {
        let e = determined(&nested("", &ring(about, "Slid()"), [30.0, 7.0]));
        let turn = |x: f64, y: f64, deg: f64| {
            let (s, c) = deg.to_radians().sin_cos();
            (x * c - y * s, x * s + y * c)
        };
        let (x, y) = turn(20.0 - x0, 0.0, 120.0);
        let (x, y) = turn(x + x0, y, 37.0);
        let got = at(&e, "u[1].a");
        assert!(norm(sub(got, [x, y, 0.0])) < EXACT, "about {about}: {got:?}, not {:?}", (x, y));
    }
    let said = refused(&nested("", "ring 3 about std.y {\n u := Slid()\n }", [30.0, 7.0]));
    assert!(matches!(&said[..], [(code, at, m)] if code == "E080" && at == "std.y"
        && m.starts_with("this `ring` turns its copies about `std.y`, in the block of `g`")),
        "{said:?}");
    let said = refused(&nested("", &ring("d", "Peg(std.front)"), [30.0, 7.0]));
    assert!(said.iter().any(|(code, at, m)| code == "E021" && at == "std.front"
        && m.starts_with("`std.front` is outside the `ring`")), "{said:?}");
}

/// **In no plane of a single valued frame's block** a call is refused still, inside a `when` as
/// outside one.
#[test]
fn a_call_in_no_plane_of_a_single_valued_frame_is_refused() {
    for body in ["u := Peg(std.front)", "when 1 == 1 {\n u := Along(std.y, std.origin)\n }"] {
        let said = refused(&single(body, 30.0));
        assert!(said.iter().any(|(code, _, m)| code == "E080" && m.starts_with("`u` is drawn in \
            `f`, which has a value, and in no plane of it")), "{body}: {said:?}");
    }
}
