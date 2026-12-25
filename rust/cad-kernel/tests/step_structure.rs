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
    let product = |name: &str, solid| Product { name: name.into(), solid, colour: None, marks: Vec::new() };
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
    // said from the assembly's shape into the part's, the other way about
    let r = refused(&edit("REPRESENTATION_RELATIONSHIP('','',#36,#10)", "REPRESENTATION_RELATIONSHIP('','',#10,#36)"));
    assert_eq!((r.why, r.entity), (Why::Unsupported, Some(373)), "{r}");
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
