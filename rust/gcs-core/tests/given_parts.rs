//! **A file of several solids** (#1610): `use gearbox`, where `gearbox.step` holds an assembly, or
//! loose solids, gives the set of them all by the module's own name and each of them by a name
//! within it, where the file stands it.

use crate::common::linked::{linked_with, solving};
use crate::common::solid_named;
use gcs_core::brep::geom::Frame;
use gcs_core::brep::step::{write_assembly, Assembly, Fit, Product, Usage};
use gcs_core::brep::{props, step_read, topo::Brep};
use gcs_core::modules::spelt;
use gcs_core::program::{elaborate, Code, Diag, Elaborated};
use gcs_core::report;

const NESTED: &str = include_str!("../../cad-kernel/tests/step_file/nested_ap214.step");
const PAIR: &str = include_str!("../../cad-kernel/tests/step_file/assembly_ap214.step");
const PLACED: &str = include_str!("../../cad-kernel/tests/step_file/placed_ap214.step");
const TWO: &str = include_str!("../../cad-kernel/tests/step_file/two_solids_ap214.step");
const DRILLED: &str = include_str!("../../cad-kernel/tests/step_file/drilled_ap214.step");

/// The one solid of `DRILLED`, a block with its corner at the origin.
fn block() -> Brep {
    step_read::read(DRILLED).unwrap().swap_remove(0).brep
}

/// An assembly of that block over and over: each use the name it has and how far along x it stands.
fn blocks(uses: &[(&str, f64)]) -> String {
    let product = |name: &str, solid| Product { name: name.into(), solid, colour: None, marks: vec![] };
    let a = Assembly {
        products: vec![product("all", None), product("block", Some(block()))],
        uses: uses.iter().map(|(name, x)| Usage { parent: 0, child: 1, name: (*name).into(),
            placement: Frame { o: [*x, 0.0, 0.0], ..Frame::WORLD } }).collect(),
    };
    write_assembly(&a, "all", 1e-7, Fit::Exact).unwrap()
}

/// The primer's assembly (`primer.rs`): a housing, two bolts and an input shaft, itself a shaft, a
/// gear and a key, each a block.
pub fn gearbox() -> String {
    let product = |name: &str, solid| Product { name: name.into(), solid, colour: None, marks: vec![] };
    let a = Assembly {
        products: vec![product("gearbox", None), product("input", None),
                       product("block", Some(block()))],
        uses: [(0, 2, "housing"), (0, 2, "bolt"), (0, 2, "bolt"), (0, 1, "input"),
               (1, 2, "shaft"), (1, 2, "gear"), (1, 2, "key")].iter().enumerate()
            .map(|(k, &(parent, child, name))| Usage { parent, child, name: name.into(),
                placement: Frame { o: [100.0 * k as f64, 0.0, 0.0], ..Frame::WORLD } }).collect(),
    };
    write_assembly(&a, "gearbox", 1e-7, Fit::Exact).unwrap()
}

fn read(src: &str, text: &str) -> (Elaborated, Vec<Diag>) {
    let (prog, mut diags) = linked_with(src, &|name| (name == "box").then(|| text.to_string()));
    let e = elaborate(&prog);
    diags.extend(e.diags.iter().cloned());
    (e, diags)
}

fn solved(src: &str, text: &str) -> Elaborated {
    let (e, diags) = read(src, text);
    assert!(diags.is_empty(), "{diags:?}\n{src}");
    solving(e)
}

fn brep(e: &Elaborated, name: &str) -> Brep {
    let x = e.sketch.exact_solid(solid_named(e, name)).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    Brep::clone(&x.brep)
}

fn volume(e: &Elaborated, name: &str) -> f64 { props::volume(&brep(e, name)) }

/// The least and greatest x of the body `name`'s vertices.
fn along(e: &Elaborated, name: &str) -> [f64; 2] {
    brep(e, name).vertices().iter().map(|v| v.point()[0])
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], x| [a.min(x), b.max(x)])
}

fn near(a: f64, b: f64) -> bool { (a - b).abs() <= 1e-9 * b.abs().max(1.0) }

fn names(src: &str, text: &str) -> Vec<String> {
    let (e, diags) = read(src, text);
    assert!(diags.is_empty(), "{diags:?}");
    report::given_parts(&e.program, e.sketch.units, &|_| true).into_iter().map(|p| p.name).collect()
}

/// **Each part of an assembly is read by its name, where the file stands it**: every component the
/// kernel reads, at its own volume and place, through an assembly within the assembly.
#[test]
fn every_part_is_a_name_where_the_file_stands_it() {
    let named = names("unit mm\nuse box\n", NESTED);
    assert_eq!(named, ["box.trestle[0].rail", "box.trestle[0].peg[0]", "box.trestle[0].peg[1]",
                       "box.trestle[1].rail", "box.trestle[1].peg[0]", "box.trestle[1].peg[1]",
                       "box.peg"]);
    let src: String = named.iter().enumerate().map(|(k, n)| format!("s{k} := solid({n})\n")).collect();
    let e = solved(&format!("unit mm\nuse box\n{src}"), NESTED);
    let a = step_read::assembly(NESTED).unwrap();
    assert_eq!(a.components.len(), named.len());
    for (k, c) in a.components.iter().enumerate() {
        let (got, want) = (brep(&e, &format!("s{k}")), a.parts[c.part].brep.moved(&c.motion));
        assert!(near(props::volume(&got), props::volume(&want)), "{}", named[k]);
        for (a, b) in got.vertices().iter().zip(want.vertices()) {
            assert!((0..3).all(|i| (a.point()[i] - b.point()[i]).abs() < 1e-9), "{}", named[k]);
        }
    }
    // what is not read is not there
    let e = solved("unit mm\nuse box\none := solid(box.peg)\n", NESTED);
    assert_eq!(e.sketch.solids.len(), 2, "{:?}", e.sketch.solids);
}

/// **A name over several is the set of them**: the file's own of them all, an assembly's of what is
/// in it, a repeated one's of each.
#[test]
fn a_name_over_several_parts_is_the_set_of_them() {
    let e = solved("unit mm\nuse box\nall := solid(box)\nblocks := solid(box.block)\n\
                    first := solid(box.block[0])\nend := solid(box.end)\n\
                    set := solid({ p | p in box.block })\n",
                   &blocks(&[("block", 0.0), ("end", 200.0), ("block", 100.0)]));
    let one = props::volume(&block());
    for (name, n, x) in [("all", 3.0, [0.0, 240.0]), ("blocks", 2.0, [0.0, 140.0]),
                         ("first", 1.0, [0.0, 40.0]), ("end", 1.0, [200.0, 240.0]),
                         ("set", 2.0, [0.0, 140.0])] {
        assert!(near(volume(&e, name), n * one), "{name}: {}", volume(&e, name));
        let at = along(&e, name);
        assert!(near(at[0], x[0]) && near(at[1], x[1]), "{name}: {at:?}");
    }
    // a claim of one part, an index the document works out, and a formal given one
    let e = solved("unit mm\nuse box\nk := 1\npart := solid(box.block[k])\n\
                    claim every q in part: q in box.block[1]\n\
                    component Of(b: solid) {\n  s := solid(b)\n}\nof := Of(box.block[1])\n",
                   &blocks(&[("block", 0.0), ("block", 100.0)]));
    assert!(near(along(&e, "part")[0], 100.0));
    assert!(near(along(&e, "of.s")[0], 100.0));
}

/// **A part stands where it is read**, as a file's one body does: an assembly read in a frame is
/// moved whole, its parts as the file stands them.
#[test]
fn parts_move_together_with_the_frame_they_are_read_in() {
    let e = solved("unit mm\nuse box\nuse std\nin std.top {\n  c := point\n  fix((1000, 0)) c\n}\n\
                    in (f := frame) {\n  a := solid(box.left)\n  b := solid(box.right)\n}\n\
                    f.origin coincident c\nf.u parallel(sense: same) std.x\n\
                    f.v parallel(sense: same) std.y\nf.u perpendicular f.v\n",
                   &blocks(&[("left", 0.0), ("right", 100.0)]));
    for (name, x) in [("a", 1000.0), ("b", 1100.0)] {
        let s = e.sketch.evaluated_solid(solid_named(&e, name), gcs_core::solid::ApproximationPolicy::Report)
            .unwrap_or_else(|m| panic!("{name}: {m}"));
        assert!((s.world_bounds().lo[0] - x).abs() < 1e-6, "{name}: {:?}", s.world_bounds().lo);
    }
}

/// **Loose solids are parts as well**, by their places in the file where nothing names them apart,
/// and a file of one part placed is that part.
#[test]
fn loose_solids_are_parts_by_their_order() {
    let solids = step_read::read(TWO).unwrap();
    let e = solved("unit mm\nuse box\na := solid(box[0])\nb := solid(box[1])\n", TWO);
    for (name, g) in ["a", "b"].iter().zip(&solids) {
        assert!(near(volume(&e, name), props::volume(&g.brep)), "{name}");
    }
    let e = solved("unit mm\nuse box\na := solid(box)\nb := solid(box.moved)\n", PLACED);
    let want = props::volume(&step_read::assembly(PLACED).unwrap().parts[0].brep);
    assert!(near(volume(&e, "a"), want) && near(volume(&e, "b"), want));
    // a file of one solid is its one body, and has no parts
    assert!(names("unit mm\nuse box\n", DRILLED).is_empty());
}

/// **A file's name is made one a document can write**: a character no name holds is `_`, one that
/// is a word of the language's or a solid's member has `_` after it, two that come out alike are
/// copies, and one that is a path already is that path.
#[test]
fn a_files_names_are_made_ones_a_document_can_write() {
    for (written, want) in [("M6 x 20", "M6_x_20"), ("6mm bolt", "_6mm_bolt"), ("volume", "volume_"),
                            ("point", "point_"), ("solid", "solid_"), ("Gehäuse", "Geh_use"), ("", "_"),
                            ("housing", "housing")] {
        assert_eq!(spelt(written), want, "{written}");
        assert!(gcs_core::syntax::is_name(&spelt(written)), "{written}");
    }
    let text = blocks(&[("M6 x 20", 0.0), ("M6-x-20", 100.0), ("area", 200.0), ("pin[1]", 300.0),
                        ("pin[0]", 400.0), ("row[0].stud", 500.0), ("Part1.1", 600.0)]);
    assert_eq!(names("unit mm\nuse box\n", &text),
               ["box.M6_x_20[0]", "box.M6_x_20[1]", "box.area_", "box.pin[1]", "box.pin[0]",
                "box.row[0].stud", "box.Part1_1"]);
    let e = solved("unit mm\nuse box\na := solid(box.M6_x_20[1])\nb := solid(box.area_)\n\
                    c := solid(box.pin[0])\nd := solid(box.row[0].stud)\npins := solid(box.pin)\n", &text);
    for (name, x) in [("a", 100.0), ("b", 200.0), ("c", 400.0), ("d", 500.0), ("pins", 300.0)] {
        assert!(near(along(&e, name)[0], x), "{name}: {:?}", along(&e, name));
    }
}

/// **The report lists each part**, by the name a document reads it by, the file's own, how much of
/// it there is and where: what tells one bolt from the next.
#[test]
fn the_report_lists_each_part_with_its_place_and_both_names() {
    let text = blocks(&[("M6 x 20", 0.0), ("M6 x 20", 100.0)]);
    let (e, _) = read("unit cm\nuse box\n", &text);
    let parts = report::given_parts(&e.program, e.sketch.units, &|n| n == "box.M6_x_20[1]");
    let [p] = &parts[..] else { panic!("{parts:?}") };
    assert_eq!(p.written, "M6 x 20");
    assert!(near(p.volume, props::volume(&block()) / 1e3), "{p:?}");
    assert!((p.about[0] - 12.0).abs() < 1e-9 && (p.about[2] - 1.0).abs() < 1e-9, "{p:?}");
    let said = report::part_text(p);
    assert!(said.starts_with("box.M6_x_20[1], \"M6 x 20\" in the file; volume 21.7"), "{said}");
    // a centre at the origin is said to be there, and not a rounding off it
    let (e, _) = read("unit cm\nuse box\n", &blocks(&[("a", -20.0), ("b", 100.0)]));
    let parts = report::given_parts(&e.program, e.sketch.units, &|n| n == "box.a");
    assert_eq!(parts[0].about[0], 0.0);
    // two cubes nobody named are called by their product, not by the label written for each
    assert_eq!(names("unit mm\nuse box\n", PAIR), ["box.cube[0]", "box.cube[1]"]);
}

/// **A part the file does not have is no entity**, said where it is written with the names there
/// are, and nothing is united to say it.
#[test]
fn a_part_the_file_lacks_is_said_where_it_is_written() {
    for (wrong, has) in [("box.hosing", "`box` is of `peg`, `trestle`"),
                         ("box.peg[4]", "`box` is of `peg`, `trestle`"),
                         ("box.trestle[7].peg", "`box.trestle` is of `box.trestle[0]`, `box.trestle[1]`"),
                         ("box.trestle[0].hub", "`box.trestle[0]` is of `peg`, `rail`")] {
        let src = format!("unit mm\nuse box\na := solid({wrong})\n");
        let (e, diags) = read(&src, NESTED);
        assert_eq!((diags[0].code, diags[0].span.lo as usize), (Code::E101, src.find(wrong).unwrap()),
                   "{diags:?}");
        assert!(diags.iter().all(|d| d.code == Code::E101), "{diags:?}");
        assert_eq!(diags[0].message, format!("no such entity: `{wrong}`: {has}"));
        let k = e.program.module_named("box").unwrap();
        assert!(e.program.modules[k].given.as_ref().unwrap().known().is_none(), "{wrong}");
    }
}

/// **A set of parts that make no one body is said where it is read** (E072), and each part is read
/// by its own name all the same.
#[test]
fn a_set_that_makes_no_one_body_is_said_where_it_is_read() {
    // a cube over itself, turned a hundred-millionth of a radian: what the kernel does not unite
    // (where it learns to, another pair it refuses stands here)
    let text = PAIR.replace("#20 = CARTESIAN_POINT('',(25.,0.,0.))", "#20 = CARTESIAN_POINT('',(0.,0.,0.))")
        .replace("#22 = DIRECTION('',(1.,0.,-0.))", "#22 = DIRECTION('',(1.,1E-8,0.))");
    let src = "unit mm\nuse box\nfine := solid(box.cube[1])\nall := solid(box)\nmore := solid(all)\n";
    let (e, diags) = read(src, &text);
    let [d] = &diags[..] else { panic!("{diags:?}") };
    assert_eq!((d.code, d.span.lo as usize), (Code::E072, src.rfind("box").unwrap()));
    assert!(d.message.starts_with("`box`: its parts do not make one body, at `cube[1]`: "), "{d:?}");
    assert!(e.sketch.solids.iter().any(|s| s.name == "fine"));
}
