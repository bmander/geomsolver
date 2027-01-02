//! **A solid whose material has no end cuts a body, and what it cuts is the exact body** (#1968): a
//! half-space by its name, as a set or written in the set it is kept out of, on a slant, two and three
//! of them in one tool, all that is outside a ball, a block or a cylinder, an `or` of such.  Each is
//! held to its closed form, and to the same tool kept within a block written by hand, far past the
//! body: the volume, the faces and their names, the mesh the page draws and the corners the STEP file
//! writes are the same, so nothing of how far the tool is run shows.  What is left with no end is refused
//! once, by its name.
use std::f64::consts::PI;

use gcs_core::brep::step;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::solid::ApproximationPolicy::{Mesh, Report};
use gcs_core::solve::{solve, SolveOpts};

use crate::common::{ent, text::solved};
use crate::through_first::{close, orders, set};
use crate::through_rounds::built;

/// A plate 20 square from 0 to 5, a taller one beside it, a block 600 wide about both, two slanted
/// lines through the origin and the sets the tools are made of.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round, chamfer)\nuse std.motion (turns)\nin std.top {\n\
    p := step(u: -10mm, v: -10mm) (pa := line) -> step(u: 10mm) (pb := line) ->\n\
    step(v: 10mm) (pc := line) -> step(u: -10mm) (pd := line) -> close\n\
    w := step(u: -300mm, v: -300mm) (wa := line) -> step(u: 300mm) (wb := line) ->\n\
    step(v: 300mm) (wc := line) -> step(u: -300mm) (wd := line) -> close\n}\n\
    construction plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n\
    construction tall := solid(std.solids.Prism(face(p), from: -40mm, to: 30mm))\n\
    construction inner := solid(std.solids.Prism(face(p), from: -2mm, to: 3mm))\n\
    construction wide := solid(std.solids.Prism(face(w), from: -300mm, to: 300mm))\n\
    ta := point hint((3, 0, 4))\nfix((3, 0, 4)) ta\nla := line(std.origin, ta)\n\
    tb := point hint((0, -3, 4))\nfix((0, -3, 4)) tb\nlb := line(std.origin, tb)\n\
    m := frame\nm turns(1) std.x\n\
    low := std.sets.HalfSpace(std.origin, std.z, d: 2mm)\n\
    left := std.sets.HalfSpace(std.origin, la, d: 2mm)\n\
    near := std.sets.HalfSpace(std.origin, lb, d: 2mm)\n\
    ball := std.sets.Ball(std.origin, r: 4mm)\nrod := std.sets.Cylinder(std.z, r: 3mm)\n";

const SOLID: &str = "body := solid(plate)\n";
const CUT: &str = "tool cut body\n";

/// `tool`, the points in every one of `terms`, and as much of it as the wide block holds.
fn tools(terms: &str) -> [String; 2] {
    ["", "q in wide; "].map(|within| format!("construction tool := solid({{ q | {within}{terms} }})\n"))
}

/// The names of `name`'s faces, each once, sorted.
fn faces(e: &Elaborated, name: &str) -> Vec<String> {
    let m = e.sketch.evaluated_solid(ent(e, name).i(), Report).unwrap();
    let mut f: Vec<String> = m.surviving_faces().iter().map(|f| {
        // (a round's own is numbered by where its solid stands, which the block's is before)
        let f = f.to_string();
        if f.starts_with('#') { f.split_once('.').unwrap().1.to_string() } else { f }
    }).collect();
    f.sort();
    f.dedup();
    f
}

/// `rest` with the tool of `terms`, and with the one the wide block ends, whichever of the tool and
/// `rest` is first: every solid of `names` the same of both, and `want` of the first where it is known.
fn as_ended(terms: &str, rest: &str, names: &[&str], want: Option<f64>) -> Elaborated {
    let [free, ended] = tools(terms);
    let hand = solved(&format!("{DRAWN}{ended}{rest}"));
    let mut read = None;
    for text in [format!("{DRAWN}{free}{rest}"), format!("{DRAWN}{rest}{free}")] {
        let e = solved(&text);
        for (k, name) in names.iter().enumerate() {
            let (v, of) = (built(&e, name), built(&hand, name));
            close(v, of, &text);
            if let (0, Some(want)) = (k, want) { close(v, want, &text); }
            for policy in [Report, Mesh] {
                close(e.sketch.evaluated_solid(ent(&e, name).i(), policy).unwrap().volume(), of, &text);
            }
            assert_eq!(faces(&e, name), faces(&hand, name), "{text}");
        }
        read = read.or(Some(e));
    }
    read.unwrap()
}

/// What of the plate lies under the slanted plane `3a + 4z = 10`, `a` across it: a wedge.
fn under_slant() -> f64 {
    let n = 200_000;
    (0..n).map(|k| {
        let a = -10.0 + 20.0 * (k as f64 + 0.5) / n as f64;
        ((10.0 - 3.0 * a) / 4.0).clamp(0.0, 5.0)
    }).sum::<f64>() * 20.0 / n as f64 * 20.0
}

/// The issue's document: the half-space a solid, a set written out, and written in the body's own set,
/// plain or by the solid's name, cut from the plate; and kept in common with it.  In every order.
#[test]
fn a_half_space_cuts_a_body() {
    let slab = "construction slab := solid(low)\n";
    let out = "construction slab := solid({ q | q in std.sets.HalfSpace(std.origin, std.z, d: 2mm) })\n";
    for (lines, want) in [
        (vec![slab, SOLID, "slab cut body\n"], 1200.0),
        (vec![out, SOLID, "slab cut body\n"], 1200.0),
        (vec![slab, SOLID, "slab common body\n"], 800.0),
        (vec![slab, "body := solid({ q | q in plate; q not in slab })\n"], 1200.0),
        (vec![slab, "body := solid({ q | q not in slab; q in plate })\n"], 1200.0),
        (vec![slab, "body := solid({ q | q in slab; q in plate })\n"], 800.0),
        (vec!["body := solid({ q | q not in low; q in plate })\n"], 1200.0),
    ] {
        for of in orders(&lines) {
            let text = format!("{DRAWN}{}", of.concat());
            let e = solved(&text);
            close(built(&e, "body"), want, &text);
            close(e.sketch.evaluated_solid(ent(&e, "body").i(), Mesh).unwrap().volume(), want, &text);
            assert_eq!(faces(&e, "body").len(), 6, "{text}");
        }
    }
}

/// On a slant; two and three half-spaces in one tool, a slab between two, a cylinder's inside; and
/// each kept in common with the body, and kept in or out of by a set that names it.
#[test]
fn half_spaces_on_a_slant_and_several_in_one_tool_cut_a_body() {
    let wedge = under_slant();
    for (terms, held) in [
        ("q in low", Some(800.0)),
        ("q in left", Some(wedge)),
        ("q in low; q in left", None),
        ("q in low; q in left; q in near", None),
        ("q in low; q not in { q | std.origin distance(<= 1mm, along: std.z) q }", Some(400.0)),
        ("q in rod", Some(45.0 * PI)),
        ("q in rod; q in left", None),
    ] {
        let less = held.map(|v| 2000.0 - v);
        // (the wedge is summed, to a part in 1e9 of it)
        as_ended(terms, &format!("{SOLID}{CUT}"), &["body"], less);
        as_ended(terms, &format!("{SOLID}tool common body\n"), &["body"], held);
        as_ended(terms, &set(&["q not in tool", "q in plate"]), &["body"], less);
        as_ended(terms, &set(&["q in tool", "q in plate"]), &["body"], held);
    }
}

/// All that is outside a ball, as a plain set and as a solid, a cylinder or a block, alone and with a
/// half-space; and an `or` of two sets with no end, or of one and a body: each leaves of the plate
/// what it does not hold.
#[test]
fn all_that_is_outside_a_set_cuts_a_body() {
    let dome = PI * 64.0 * 2.0 / 3.0;
    let named = "construction orb := solid(ball)\nconstruction slab := solid(low)\n";
    for (terms, left) in [
        ("q not in ball", Some(dome)),
        ("q not in orb", Some(dome)),
        ("q not in rod", Some(45.0 * PI)),
        ("q not in inner", Some(1200.0)),
        ("q not in low", Some(800.0)),
        ("q not in slab", Some(800.0)),
        ("q not in ball; q in low", Some(1200.0 + PI * (16.0 * 2.0 - 8.0 / 3.0))),
        ("q not in inner; q in left", None),
        ("q in low or q in left", None),
        ("q in left or q in orb", None),
        ("q not in ball or q in left", None),
        ("q in slab or q in inner", Some(800.0)),
    ] {
        as_ended(terms, &format!("{named}{SOLID}{CUT}"), &["body"], left);
        as_ended(terms, &format!("{named}{}", set(&["q not in tool", "q in plate"])), &["body"], left);
        as_ended(terms, &format!("{named}{SOLID}tool common body\n"), &["body"], left.map(|v| 2000.0 - v));
    }
}

/// Such a set no solid is declared of, named or written where it cuts (#1923).
#[test]
fn a_set_outside_a_solid_cuts_a_body_by_its_own_name() {
    for (rest, want) in [
        ("away := { q | q not in inner }\naway cut body\n", 1200.0),
        ("{ q | q not in inner } cut body\n", 1200.0),
        ("away := { q | q not in inner }\naway common body\n", 800.0),
        ("away := { q | q in low or q in inner }\naway cut body\n", 800.0),
        ("away := { q | q not in inner; q in low }\naway cut body\n", 2000.0),
    ] {
        let text = format!("{DRAWN}{SOLID}{rest}");
        let e = solved(&text);
        close(built(&e, "body"), want, &text);
        close(e.sketch.evaluated_solid(ent(&e, "body").i(), Mesh).unwrap().volume(), want, &text);
    }
}

/// One tool cuts two bodies of two sizes, a body and a copy of it a motion carries, and one that
/// stands five metres off; and a copy of the tool cuts.
#[test]
fn one_half_space_cuts_bodies_of_different_sizes() {
    let two = "body := solid(plate)\nother := solid(tall)\ntool cut body\ntool cut other\n";
    let e = as_ended("q in low", two, &["body", "other"], Some(1200.0));
    close(built(&e, "other"), 400.0 * 28.0, "the taller");
    as_ended("q in left", two, &["body", "other"], Some(2000.0 - under_slant()));
    let far = "in std.top {\nf := step(u: 5000mm, v: 0mm) (fa := line) -> step(u: 5010mm) (fb := line) ->\n\
        step(v: 10mm) (fc := line) -> step(u: 5000mm) (fd := line) -> close\n}\n\
        other := solid(std.solids.Prism(face(f), from: 0mm, to: 5mm))\ntool cut other\n";
    let e = solved(&format!("{DRAWN}{}{SOLID}{CUT}{far}", tools("q in low")[0]));
    close(built(&e, "body"), 1200.0, "beside one far off");
    close(built(&e, "other"), 300.0, "far off");
    // turned about x, its plane stands 2 from the axis, square to the plate and then leaning
    for (turn, want) in [(90, Some(800.0)), (-90, Some(800.0)), (45, None)] {
        let copy = format!("construction moved := tool at(under: m) {turn}deg\n{SOLID}moved cut body\n");
        as_ended("q in low", &copy, &["body"], want);
    }
}

/// A round and a chamfer of the edge the cut makes, by the half-space's name, and of an edge the cut
/// crosses, written before the cut and after it; a pad put on the cut body; a second tool; and the body
/// grown.
#[test]
fn what_is_made_of_a_body_a_half_space_cuts_is_as_of_any_cut() {
    let off = 1.0 - PI / 4.0;
    for (round, want) in [
        ("body.plate.pa round(r: 1mm) body.tool.low\n", Some(1200.0 - 20.0 * off)),
        ("body.plate.pa chamfer(d: 1mm) body.tool.low\n", Some(1200.0 - 10.0)),
        ("body.plate.pa round(r: 1mm) body.plate.pb\n", Some(1200.0 - 3.0 * off)),
        // (a union is of the body, which is cut after, #1929)
        ("inner union body\n", Some(1200.0)),
    ] {
        as_ended("q in low", &format!("{SOLID}{round}{CUT}"), &["body"], want);
        as_ended("q in low", &format!("{SOLID}{CUT}{round}"), &["body"], want);
    }
    let big = format!("{SOLID}{CUT}big := std.rounds.Grown(body, d: 1mm)\n");
    as_ended("q in low", &big, &["big.body"], Some(1200.0 + 2.0 * 400.0 + 4.0 * 60.0 + PI * 43.0 + 4.0 * PI / 3.0));
    as_ended("q in left", &format!("{SOLID}{CUT}body.plate.far round(r: 0.5mm) body.tool.left\n"), &["body"], None);
}

/// The corners of `name`'s exact boundary where the drawing stands, in order, and the greatest coordinate
/// its STEP file writes of a point.
fn corners(e: &Elaborated, name: &str) -> (Vec<[f64; 3]>, f64) {
    let x = e.sketch.exact_solid(ent(e, name).i()).unwrap();
    let mut of: Vec<[f64; 3]> =
        x.brep.vertices().iter().map(|v| [0, 1, 2].map(|k| x.origin[k] + v.p[k] / x.mm)).collect();
    let grid = |p: &[f64; 3]| p.map(|c| (c * 1e6).round() as i64);
    of.sort_by_key(grid);
    let text = step::write(&x.brep, "body", 1e-6, step::Fit::Exact).unwrap();
    let far = text.lines().filter(|l| l.contains("CARTESIAN_POINT"))
        .flat_map(|l| l.rsplit_once('(').unwrap().1.split([',', ')']))
        .filter_map(|n| n.parse::<f64>().ok()).fold(0.0, |a: f64, n| a.max(n.abs()));
    (of, far)
}

/// **How far the tool is run is not in the files**: the exact body's corners are those of the one cut by
/// the tool the wide block ends, and no point its STEP file writes stands further off than the plate is
/// across twice; and where the tool cuts the wide block as well, and so is run past that, the body's
/// corners and the triangles the page draws are as they were.
#[test]
fn the_files_of_a_cut_body_say_nothing_of_the_tools_reach() {
    for terms in ["q in low", "q in left", "q in low; q in left; q in near", "q not in ball", "q not in inner", "q in rod"] {
        let [free, ended] = tools(terms).map(|t| format!("{DRAWN}{t}{SOLID}{CUT}"));
        let [free, far, ended] =
            [free.clone(), format!("{free}other := solid(wide)\ntool cut other\n"), ended].map(|t| solved(&t));
        let (a, off) = corners(&free, "body");
        assert!(off < 40.0, "{terms}: a point {off} off");
        for of in [&far, &ended] {
            let (b, _) = corners(of, "body");
            assert_eq!(a.len(), b.len(), "{terms}");
            for (p, q) in a.iter().zip(&b) {
                assert!((0..3).all(|k| (p[k] - q[k]).abs() < 1e-9), "{terms}: {p:?} against {q:?}");
            }
        }
        let [x, y] = [&free, &far].map(|e| {
            let i = ent(e, "body").i();
            assert_eq!(&gcs_core::gltf::checked_glb(&e.sketch, &[i], Mesh).unwrap()[..4], b"glTF");
            e.sketch.evaluated_solid(i, Mesh).unwrap().mesh().positions.len()
        });
        assert_eq!(x, y, "{terms}");
    }
}

/// The tool follows the body: its reading asked for first, of a small body, and then of the same
/// drawing with the body made larger, which is cut all the way across.
#[test]
fn a_tool_is_read_again_where_its_body_grows() {
    let text = format!("{DRAWN}in std.top {{\nc := point hint((0, 0))\nfix((0, 0)) c\nk := circle(c)\nradius(4mm) k\n}}\n{}\
        body := solid(std.solids.Prism(face(k), from: 0mm, to: 5mm))\n{CUT}", tools("q in low")[0]);
    let mut e = solved(&text);
    close(built(&e, "body"), 16.0 * 3.0 * PI, &text);
    // (the tool as it was run for the body it had, and itself no solid, #1966)
    let tool = ent(&e, "tool").i();
    gcs_core::solid::resolve(&e.sketch, tool, gcs_core::solid::REPORT_UNIT);
    assert!(e.sketch.exact_solid(tool).is_err());
    let r = e.sketch.circles[ent(&e, "k").i()].radius;
    e.sketch.params[r as usize].value = 900.0;
    close(built(&e, "body"), 810_000.0 * 3.0 * PI, &text);
    close(e.sketch.evaluated_solid(ent(&e, "body").i(), Mesh).unwrap().volume(), 810_000.0 * 3.0 * PI, &text);
}

/// The cut body drawn in a component, its instance and the mirror image of one.
#[test]
fn an_instance_and_its_mirror_image_are_cut() {
    let drawn = DRAWN.replace("m := frame\nm turns(1) std.x\n", "");
    let inside = drawn.split_once("in std.top").unwrap();
    for (terms, want) in [("q in low", Some(1200.0)), ("q in left", Some(2000.0 - under_slant())), ("q not in ball", None)] {
        let [free, ended] = tools(terms).map(|t| {
            let text = format!("{}component Part() {{\nin std.top{}{t}{SOLID}{CUT}}}\n\
                one := Part()\ntwo := Part() mirrored(side)\n", inside.0, inside.1);
            let e = solved(&text);
            ["one.body", "two.body"].map(|n| built(&e, n))
        });
        for (v, of) in free.iter().zip(&ended) {
            close(*v, *of, terms);
            close(*v, want.unwrap_or(ended[0]), terms);
        }
    }
}

/// **What is left with no end is refused once, by its name, and nothing said beside it**: a half-space
/// joined to a body, by a statement and by a set; one alone; one cut by a body, or by another; the two
/// of one set; all that is outside a body, alone and made of a solid.
#[test]
fn what_a_half_space_leaves_with_no_end_is_refused_once() {
    let slab = "construction slab := solid(low)\n";
    let also = "construction also := solid(left)\n";
    for (lines, none) in [
        (vec![slab, SOLID, "slab union body\n"], "slab"),
        (vec![slab, "body := solid({ q | q in plate or q in slab })\n"], "slab"),
        (vec!["slab := solid(low)\n"], "slab"),
        (vec![slab, "body := solid({ q | q in slab; q not in plate })\n"], "slab"),
        (vec!["body := solid(low)\n", "plate cut body\n"], "body"),
        (vec!["body := solid({ q | q in low or q in left })\n"], "body"),
        (vec!["body := solid({ q | q not in plate })\n"], "body"),
        (vec!["body := solid({ q | q not in plate; q in low })\n"], "body"),
        (vec!["body := solid({ q | q not in ball })\n"], "body"),
        (vec![slab, also, "slab cut also\n", SOLID, "also union body\n"], "also"),
        // what a tool cuts ends no body it is joined to, nor one a copy of it is (#1923)
        (vec![slab, SOLID, "slab union body\n", "other := solid(tall)\nslab cut other\n"], "slab"),
        (vec![slab, "construction moved := slab at(under: m) 90deg\n", SOLID, "moved union body\n",
              "other := solid(tall)\nslab cut other\n"], "slab"),
    ] {
        for of in orders(&lines) {
            let text = format!("{DRAWN}{}", of.concat());
            let (p, errs, linked) = gcs_core::library::parse_linked(&text);
            assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}\n{text}");
            let mut e = gcs_core::program::elaborate(&p);
            assert_eq!(e.errors().count(), 0, "{text}");
            assert!(solve(&mut e.sketch, SolveOpts::default()).success, "{text}");
            let said: Vec<String> = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &p).iter()
                .filter(|d| d.code.as_str().starts_with('E'))
                .map(|d| d.message.clone()).collect();
            assert_eq!(said.len(), 1, "{said:?}\n{text}");
            assert!(said[0].contains(&format!("`{none}` has no end")), "{said:?}\n{text}");
            let warned = diagnose(&mut e.sketch, DiagnoseOptions::default()).warnings;
            assert_eq!(warned.iter().filter(|w| w.contains("has no end")).count(), 1, "{warned:?}\n{text}");
        }
    }
}
