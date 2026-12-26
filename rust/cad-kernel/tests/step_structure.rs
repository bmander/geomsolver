//! **An assembly read from STEP** (`step_read::assembly`, #1056): each part once and each component
//! where the product structure stands it.  Held by the property: what `step::write_assembly` writes
//! reads back as the same parts under the same names at the same placements; an assembly another
//! kernel wrote stands where its placements say; and a structure that does not say where a solid
//! stands is refused naming the entity.
use cad_kernel::build::{disc, prism, square};
use cad_kernel::geom::{Frame, Rigid};
use cad_kernel::props;
use cad_kernel::step::{write_assembly, Assembly, Fit, Product, Usage};
use cad_kernel::step_read::{self, Refusal, Why};

/// Two cubes of ten by XCAF, the second a use of the first's part, and one cube placed.
const PAIR: &str = include_str!("step_file/assembly_ap214.step");
const PLACED: &str = include_str!("step_file/placed_ap214.step");

const UP: [f64; 3] = [0., 0., 1.];

fn near(a: &Rigid, b: &Rigid) -> bool {
    (0..3).all(|i| (a.t[i] - b.t[i]).abs() <= 1e-9 && (0..3).all(|j| (a.r[i][j] - b.r[i][j]).abs() <= 1e-12))
}

fn refused(text: &str) -> Refusal { step_read::assembly(text).err().expect("the file should be refused") }

/// A frame at `o`, its `x` turned `a` about an axis leaning off the world's.
fn leaning(o: [f64; 3], a: f64) -> Frame {
    let m = Rigid::turn(o, [0.6, 0., 0.8], a);
    Frame { o, x: m.vector([1., 0., 0.]), y: m.vector([0., 1., 0.]), z: m.vector(UP) }
}

/// A bench of two trestles, each a rail and two pegs, and a peg of its own beside them.
fn bench() -> Assembly {
    let rail = prism(&square([0.; 3], UP, 5.), 0., 40.).unwrap();
    let peg = prism(&disc([0.; 3], UP, 2.), 0., 12.).unwrap();
    let product = |name: &str, solid| Product { name: name.into(), solid, colour: None, marks: vec![] };
    let used = |parent, child, name: &str, placement| Usage { parent, child, name: name.into(), placement };
    Assembly {
        products: vec![product("bench", None), product("trestle", None), product("rail", Some(rail)),
                       product("peg", Some(peg))],
        uses: vec![used(0, 1, "left", leaning([100., 0., 0.], 0.3)), used(0, 1, "right", leaning([-40., 7., 2.], 2.)),
                   used(0, 3, "spare", leaning([0., 0., 90.], -1.)), used(1, 2, "rail", Frame::WORLD),
                   used(1, 3, "peg[0]", leaning([3., 0., 40.], 0.7)), used(1, 3, "peg[1]", leaning([-3., 0., 40.], 0.))],
    }
}

#[test]
fn a_written_assembly_reads_back_where_it_stands() {
    let a = bench();
    let text = write_assembly(&a, "bench", 1e-7, Fit::Exact).unwrap();
    let read = step_read::assembly(&text).unwrap();
    assert_eq!(read.parts.len(), 2);
    for p in &read.parts {
        let was = a.products.iter().find(|w| w.name == p.name).unwrap_or_else(|| panic!("no `{}`", p.name));
        let want = props::volume(was.solid.as_ref().unwrap());
        assert!((props::volume(&p.brep) - want).abs() <= 1e-9 * want, "{}", p.name);
    }
    let place = |k: usize| a.uses[k].placement.placing();
    let want = [("left.rail", "rail", place(0)), ("left.peg[0]", "peg", place(4).then(&place(0))),
                ("left.peg[1]", "peg", place(5).then(&place(0))), ("right.rail", "rail", place(1)),
                ("right.peg[0]", "peg", place(4).then(&place(1))), ("right.peg[1]", "peg", place(5).then(&place(1))),
                ("spare", "peg", place(2))];
    assert_eq!(read.components.len(), want.len());
    for (name, part, motion) in want {
        let c = read.components.iter().find(|c| c.name == name).unwrap_or_else(|| panic!("no `{name}`"));
        assert_eq!(read.parts[c.part].name, part, "{name}");
        assert!(near(&c.motion, &motion), "{name}: {:?} for {motion:?}", c.motion);
    }
}

#[test]
fn another_kernels_assembly_reads_where_it_is_placed() {
    let pair = step_read::assembly(PAIR).unwrap();
    assert_eq!(pair.parts.len(), 1);
    assert_eq!(pair.parts[0].name, "cube");
    assert_eq!(pair.components.len(), 2);
    assert!(pair.components.iter().all(|c| c.part == 0));
    // its placements are #15 and #19 of its own axes #11, and stand it at two places
    assert!(!near(&pair.components[0].motion, &pair.components[1].motion));
    let one = step_read::assembly(PLACED).unwrap();
    assert_eq!((one.parts.len(), one.components.len()), (1, 1));
    // a file of one product is an assembly of its own solid, where `read` stands it
    let alone = cad_kernel::step::write(&prism(&square([0.; 3], UP, 5.), 1., 3.).unwrap(), "block", 1e-7, Fit::Exact).unwrap();
    let read = step_read::assembly(&alone).unwrap();
    assert_eq!((read.components.len(), read.components[0].name.as_str()), (1, "block"));
    assert!(near(&read.components[0].motion, &Rigid::identity()));
}

#[test]
fn a_structure_that_does_not_say_where_a_solid_stands_is_refused() {
    let edit = |from: &str, to: &str| {
        assert!(PAIR.contains(from), "{from}");
        PAIR.replace(from, to)
    };
    // the first component's placement taken away
    let r = refused(&edit("#372 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#373,#375);", ""));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(376)), "{r}");
    // relating the assembly's shape to itself
    let r = refused(&edit("#373 = ( REPRESENTATION_RELATIONSHIP('','',#36,#10)", "#373 = ( REPRESENTATION_RELATIONSHIP('','',#10,#10)"));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(373)), "{r}");
    // so many of a part, their places not said
    let r = refused(&edit("#382 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','=>[0:1:1:2]','',#5,#31,$);",
        "#382 = ( ASSEMBLY_COMPONENT_USAGE($) NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','x','',#5,#31,$) QUANTIFIED_ASSEMBLY_COMPONENT_USAGE(#1) );"));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(382)), "{r}");
    // an assembly used in itself has no root, so its solid stands nowhere
    let r = refused(&edit("'=>[0:1:1:2]','',#5,#31,$)", "'x','',#31,#31,$)"));
    assert_eq!(r.why, Why::Unsupported, "{r}");
    // a placement of one use moved inside its assembly's use
    let r = refused(&edit("#382 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','=>[0:1:1:2]','',#5,#31,$);",
        "#382 = SPECIFIED_HIGHER_USAGE_OCCURRENCE('2','x','',#5,#31,$,#376,#376);"));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(382)), "{r}");
    // two products nothing uses together: the bench's rail, its one use taken away
    let text = write_assembly(&bench(), "bench", 1e-7, Fit::Exact).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let id = |l: &str| l.split('=').next().unwrap().trim().to_string();
    let find = |s: String| lines.iter().position(|l| l.contains(&s)).unwrap_or_else(|| panic!("no {s}"));
    let used = find("NEXT_ASSEMBLY_USAGE_OCCURRENCE('rail'".into());
    let shape = find(format!("PRODUCT_DEFINITION_SHAPE('','',{})", id(lines[used])));
    let placed = lines.iter().position(|l| l.contains("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION")
        && l.contains(&format!(",{})", id(lines[shape])))).unwrap();
    let kept: Vec<&str> = lines.iter().enumerate().filter(|(k, _)| ![used, shape, placed].contains(k)).map(|(_, l)| *l).collect();
    let r = refused(&kept.join("\n"));
    assert_eq!(r.why, Why::Unsupported, "{r}");
    assert!(r.msg.contains("nothing uses together"), "{r}");
}

/// Bench, trestle, rail and peg by XCAF: two trestles of a rail and two pegs, and a peg beside them;
/// and a component that is a sheet and no solid.
const NESTED: &str = include_str!("step_file/nested_ap214.step");

/// `text` with `from`, held once, made `to`.
fn edited(text: &str, from: &str, to: &str) -> String {
    assert_eq!(text.matches(from).count(), 1, "{from}");
    text.replace(from, to)
}

/// Whether two readings stand the same components, by name, at the same places.
fn alike(a: &step_read::Assembly, b: &step_read::Assembly) -> bool {
    a.parts.len() == b.parts.len() && a.components.len() == b.components.len()
        && a.components.iter().zip(&b.components).all(|(x, y)| x.part == y.part && near(&x.motion, &y.motion))
}

/// The second cube's placement in `PAIR`, its relationship and its transformation.
const REL: &str = "#379 = ( REPRESENTATION_RELATIONSHIP('','',#36,#10)";
const ITEMS: &str = "#380 = ITEM_DEFINED_TRANSFORMATION('','',#11,#19);";

/// **A placement's axes are read in the shape that holds each**: `#19` is an item of the assembly's
/// shape alone, so written first or second, and the relationship written from the part or from the
/// assembly, it is where the part's origin goes.  Four ways to write one place.
#[test]
fn an_axis_is_read_in_the_shape_that_holds_it() {
    let pair = step_read::assembly(PAIR).unwrap();
    assert!((pair.components[1].motion.t[0] - 25.).abs() < 1e-12);
    let swapped = "#380 = ITEM_DEFINED_TRANSFORMATION('','',#19,#11);";
    let back = "#379 = ( REPRESENTATION_RELATIONSHIP('','',#10,#36)";
    for text in [edited(PAIR, ITEMS, swapped), edited(PAIR, REL, back), edited(&edited(PAIR, REL, back), ITEMS, swapped)] {
        let read = step_read::assembly(&text).unwrap();
        assert!(alike(&read, &pair), "{:?}", read.components);
    }
    // two axes of the assembly's shape and none of the part's: which is the part's is not said
    let r = refused(&edited(PAIR, ITEMS, "#380 = ITEM_DEFINED_TRANSFORMATION('','',#15,#19);"));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(380)), "{r}");
}

/// **A component placed by a relationship of no transformation stands where its assembly does,
/// once**: the relationship says the two shapes share a space, and not that the part is the
/// assembly's own shape besides.
#[test]
fn a_component_in_its_assemblys_space_stands_once() {
    let whole = "#373 = ( REPRESENTATION_RELATIONSHIP('','',#36,#10) \nREPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#374) \nSHAPE_REPRESENTATION_RELATIONSHIP() );";
    for one in ["#36,#10", "#10,#36"] {
        let text = edited(PAIR, whole, &format!("#373 = SHAPE_REPRESENTATION_RELATIONSHIP('','',{one});"));
        let read = step_read::assembly(&text).unwrap();
        assert!(alike(&read, &step_read::assembly(PAIR).unwrap()), "{:?}", read.components);
    }
}

/// **A component is a solid read, said beside them, or refused**: a sheet's is said by its usage, one
/// of a product with nothing in it is refused naming the usage, and so is one of a stated number of
/// parts whose places are not each given.
#[test]
fn no_component_is_dropped_unsaid() {
    let read = step_read::assembly(NESTED).unwrap();
    assert_eq!(read.components.len(), 7);
    let said: Vec<&str> = read.beside.iter().filter(|b| b.kind == "NEXT_ASSEMBLY_USAGE_OCCURRENCE").map(|b| b.what).collect();
    assert_eq!(said.len(), 1, "{:?}", read.beside);
    // the sheet's shape holding nothing
    let r = refused(&edited(NESTED, "(#11,#557),#631)", "(#11),#631)"));
    assert_eq!(r.why, Why::Unsupported, "{r}");
    assert!(r.msg.contains("sheet"), "{r}");
}

/// **A solid a product's shape holds twice by mapped items stands twice**, though no product uses
/// another: the shape itself says where.
#[test]
fn a_shape_mapped_twice_stands_twice() {
    // the two cubes with no usage and no product but the pair's: its shape maps the cube's twice
    let gone = ["#29 =", "#372 =", "#373 =", "#374 =", "#375 =", "#376 =", "#378 =", "#379 =", "#380 =", "#381 =", "#382 ="];
    let kept: String = PAIR.split_inclusive(";\n").filter(|e| !gone.iter().any(|g| e.starts_with(g))).collect();
    let text = edited(&kept, "(#11,#15,#19),#23)", "(#901,#902),#23)").replace("ENDSEC;\nEND-ISO",
        "#900 = REPRESENTATION_MAP(#11,#36);\n#901 = MAPPED_ITEM('',#900,#15);\n#902 = MAPPED_ITEM('',#900,#19);\nENDSEC;\nEND-ISO");
    let read = step_read::assembly(&text).unwrap();
    assert!(alike(&read, &step_read::assembly(PAIR).unwrap()), "{:?}", read.components);
    assert!(read.components.iter().all(|c| c.name == "pair"));
    // a body a document uses is still one, standing once
    assert_eq!(step_read::read(&text).unwrap_err().why, Why::Unsupported);
}

/// **Each component's uses are given one by one**, from the root down, so two of one name are told
/// apart; and one its writer left unnamed is called by its product, not by its place in a tree.
#[test]
fn a_component_is_told_by_its_uses() {
    let read = step_read::assembly(NESTED).unwrap();
    let said: Vec<Vec<&str>> = read.components.iter()
        .map(|c| c.uses.iter().map(|u| u.name.as_str()).collect()).collect();
    let trestle = [vec!["trestle", "rail"], vec!["trestle", "peg"], vec!["trestle", "peg"]];
    assert_eq!(said, [&trestle[..], &trestle[..], &[vec!["peg"]]].concat());
    for (k, a) in read.components.iter().enumerate() {
        for b in &read.components[..k] {
            let ids = |c: &step_read::Component| c.uses.iter().map(|u| u.entity).collect::<Vec<_>>();
            assert_ne!(ids(a), ids(b), "{} and {}", a.name, b.name);
        }
    }
    // a name already saying the uses it is within is its own past them
    let text = write_assembly(&bench(), "bench", 1e-7, Fit::Exact).unwrap();
    let read = step_read::assembly(&text).unwrap();
    let c = read.components.iter().find(|c| c.name == "left.peg[1]").unwrap();
    assert_eq!(c.uses.iter().map(|u| u.name.as_str()).collect::<Vec<_>>(), ["left", "peg[1]"]);
    assert!(step_read::assembly(PAIR).unwrap().components.iter().all(|c| c.name == "cube"));
}
