//! **One solid graph, built by what its root needs** (#1068, `brep::recipe::plan`, `brep::graph`):
//! a sweep a node of the recipe (`Node::Swept`, G1), built whole by its own road (the door) where
//! it is asked whole, and where a body cuts it only where the body reaches, by the first rule whose
//! precondition holds (G2). Each rule held to the plan with no rule applied (`Mode::Plain`: every
//! sweep built whole, then the Boolean) as sets — volume, area and membership at sampled points —
//! on a case that reaches it; the plan deterministic; a refusal the value of the node it stopped
//! at, with its witness. The Rust frontend's handles write the same graph (G3), and a drawing's
//! sweeps are `Swept` nodes of its own recipe (G4), built by its plan: each class `dispatch::sweep`
//! admits a sweep to the drawing's rule it is built by, the closed class's left to the kernel's.
use gcs_core::brep::geom::{tolerance,V};
use gcs_core::brep::props::volume;
use gcs_core::brep::query::{Located,Place};
use gcs_core::brep::recipe::Node;
use gcs_core::brep::recipe::plan::{self,Mode,Rule};
use gcs_core::brep::topo::Brep;

use crate::brep::total_area as area;


/// **A drawing's sweeps are nodes of its recipe** (G4): `punch.sv`'s drum pushed aslant through
/// its plate, lowered, is one graph — the body's root cutting a `Swept` node over the drum's tool
/// node, its stock the plate as its other terms make it (`cad::static_id`) — and the static
/// remainder a host that builds sweeps another way reads is that stock's own graph, numbered as
/// the body, holding no sweep, with the cut it leaves listed as the drawing places it.
#[test]
fn a_drawings_sweeps_are_nodes_of_its_recipe() {
    use gcs_core::solid::cad;
    let e = fixtures::read(&aslant_punch());
    let (sk,part) = (&e.sketch,fixtures::solid(&e,"part"));
    let lowered = cad::recipe_static(sk,part).unwrap();
    let graph = lowered.graph.as_ref().unwrap();
    assert_eq!(graph.root,part as i64);
    let Some(Node::Body(root)) = graph.nodes.last().map(|n| &n.node) else { panic!("the root a body") };
    assert_eq!(root.stock,cad::static_id(part),"its stock the plate as its other terms make it");
    let [cut] = root.cut[..] else { panic!("one cut: {:?}",root.cut) };
    let at = |id: i64| graph.nodes.iter().find(|n| n.id == id).unwrap_or_else(|| panic!("node {id}"));
    // the cut a chain of placements ending in a sweep, over its tool's node, all written before it
    let mut sweep = at(cut);
    while let Node::Placed {source,..} = &sweep.node { sweep = at(*source) }
    let Node::Swept(s) = &sweep.node else { panic!("a sweep: {:?}",sweep.node) };
    assert_eq!(sweep.id as usize,lowered.sweeps[0].swept);
    let place = |id: i64| graph.nodes.iter().position(|n| n.id == id).unwrap();
    assert!(place(s.tool) < place(sweep.id) && place(sweep.id) <= place(cut),"each node after what it reads");
    // the static remainder: the stock's nodes, numbered as the body, no sweep among them
    assert_eq!(lowered.recipe.root,part as i64);
    assert!(lowered.recipe.nodes.iter().all(|n| !matches!(n.node,Node::Swept(_))));
    let stock = at(cad::static_id(part));
    assert_eq!(format!("{:?}",lowered.recipe.nodes.last().unwrap().node),format!("{:?}",stock.node));
    assert_eq!(lowered.sweeps.len(),1);
}

/// `punch.sv`'s drum pushed aslant: its rise leaning the drum 0.3 off upright.
fn aslant_punch() -> String {
    let rise = 0.9539392014169457;
    crate::closed_characteristics::punch().replace("fix(dir == (0, 0, 1)) up",&format!("fix(dir == (0.3, 0, {rise})) up"))
}

/// **A drawing's closed sweep is built by its graph's plan** (G4): the aslant drum is the closed
/// class's, which no rule of the drawing takes (`sweep::rule`), so the kernel's rule cuts it from
/// the plate as the drawing builds it, and the export says which; the plate loses the drum's
/// shadow, as `closed_class` holds it. The plan with no rule applied — the plate built from its
/// nodes, the drum's sweep by the door, then the Boolean — is the same set.
#[test]
fn a_drawings_closed_sweep_is_built_by_its_graphs_plan() {
    let e = fixtures::read(&aslant_punch());
    let class = crate::solid_sweeps_examples::class(&e,"part");
    assert!(matches!(class,gcs_core::solid::admission::Class::Closed(_)),"the closed class");
    assert_eq!(gcs_core::brep::sweep::rule(&class),None,"the kernel's rules");
    let (exact,said) = crate::turns_and_slides::built(&e,"part",None);
    assert!(said.contains("by the kernel's rules, a node of its graph"),"{said}");
    assert!(said.contains("built as its graph by its plan (`slot` by Arrangement)"),"{said}");
    crate::turns_and_slides::near(volume(&exact.solid),800.-crate::closed_class::drum_plunged_away(16.),1e-9);
    let (plain,said) = plan::in_mode(Mode::Plain,|| crate::turns_and_slides::built(&e,"part",None));
    assert!(said.contains("by its own road"),"{said}");
    same_set(&exact.solid,&plain.solid,1e-9,"the punch planned and plain");
}

/// **The generated gears stay on their rule** (G4): `rack.sv`'s gear is the generating class's, so
/// the drawing's sheet rule takes its cut as the plan builds its graph — inside the blank one clean
/// sheet — and the kernel's rules are never asked of it; what the sheet built, its sector
/// patterned, is the body.
#[test]
fn a_generated_gear_stays_on_the_sheets_rule() {
    let e = fixtures::read(&crate::solid_sweeps_examples::text("rack.sv"));
    let class = crate::solid_sweeps_examples::class(&e,"gear");
    assert!(matches!(class,gcs_core::solid::admission::Class::Generating),"the generating class");
    assert_eq!(gcs_core::brep::sweep::rule(&class),Some(Rule::Sheet));
    let (exact,said) = crate::turns_and_slides::built(&e,"gear",None);
    assert!(said.contains("by Sheet") && !said.contains("by Arrangement") && !said.contains("own road"),"{said}");
    assert!(exact.solid.faces().len() > 0);
}

/// **Two solids are one set**: their volumes and areas agree to `rel`, and of 2000 points drawn in
/// the box both stand in (a fixed sequence), none on either boundary is read in one and out of
/// the other.
fn same_set(a: &Brep,b: &Brep,rel: f64,what: &str) {
    let (va,vb) = (volume(a),volume(b));
    assert!((va-vb).abs() <= rel*vb.abs().max(1.),"{what}: volume {va} against {vb}");
    let (aa,ab) = (area(a),area(b));
    assert!((aa-ab).abs() <= rel*ab.abs().max(1.),"{what}: area {aa} against {ab}");
    let ((l1,h1),(l2,h2)) = (a.bounds(),b.bounds());
    let (lo,hi): (V,V) = (std::array::from_fn(|k| l1[k].min(l2[k])),std::array::from_fn(|k| h1[k].max(h2[k])));
    let tol = tolerance(a.size().max(b.size()));
    let (la,lb) = (Located::new(a,tol),Located::new(b,tol));
    let mut rng = gcs_core::rng::Rng::new(1068);
    let (mut read,mut inside) = (0,0);
    for _ in 0..2000 {
        let p: V = std::array::from_fn(|k| rng.uniform(lo[k],hi[k]));
        let (x,y) = (la.solid_place(p),lb.solid_place(p));
        if x == Place::On || y == Place::On { continue }
        assert_eq!(x,y,"{what}: {p:?} read {x:?} in one and {y:?} in the other");
        read += 1;
        if x == Place::In { inside += 1 }
    }
    assert!(read > 1500 && inside > 0,"{what}: {read} points read, {inside} inside");
}
