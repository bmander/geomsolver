//! **One solid graph, built by what its root needs** (#1068, `brep::recipe::plan`, `brep::graph`):
//! a sweep a node of the recipe (`Node::Swept`, G1), built whole by its own road (the door) where
//! it is asked whole, and where a body cuts it only where the body reaches, by the first rule whose
//! precondition holds (G2). Each rule held to the plan with no rule applied (`Mode::Plain`: every
//! sweep built whole, then the Boolean) as sets — volume, area and membership at sampled points —
//! on a case that reaches it; the plan deterministic; a refusal the value of the node it stopped
//! at, with its witness. The Rust frontend's handles write the same graph (G3), and a drawing's
//! closed sweeps are `Swept` nodes of its body's graph (G4), each class `dispatch::sweep` admits a
//! sweep to the rule it is built by.
use gcs_core::brep::props::volume;


/// **A drawing's closed sweeps are nodes of its body's graph** (G4): `punch.sv`'s drum pushed aslant
/// through its plate is the closed class's, so its body's cut is a `Swept` node of the graph
/// `brep::sweep::closed::graph` writes, and the export says it took the graph's rule and how each
/// sweep was answered; the plate loses the drum's shadow, as `closed_class` holds it.
#[test]
fn a_drawings_closed_sweep_is_a_node_of_its_bodys_graph() {
    use gcs_core::solid::admission::Class;
    let rise = 0.9539392014169457;
    let text = crate::closed_characteristics::punch().replace("fix(dir == (0, 0, 1)) up",&format!("fix(dir == (0.3, 0, {rise})) up"));
    let e = fixtures::read(&text);
    let class = crate::solid_sweeps_examples::class(&e,"part");
    assert!(matches!(class,Class::Closed(_)),"the closed class");
    assert_eq!(gcs_core::brep::sweep::Rule::of(&class),gcs_core::brep::sweep::Rule::Graph);
    let (exact,said) = crate::turns_and_slides::built(&e,"part",None);
    assert!(said.contains("by the Graph rule"),"{said}");
    assert!(said.contains("closed cuts made as one graph"),"{said}");
    crate::turns_and_slides::near(volume(&exact.solid),800.-crate::closed_class::drum_plunged_away(16.),1e-9);
}

/// **The generated gears stay on their rule** (G4): `rack.sv`'s gear is the generating class's, so
/// it is built by its sheet — inside the blank one clean sheet — and never asked of the graph.
#[test]
fn a_generated_gear_stays_on_the_sheets_rule() {
    let e = fixtures::read(&crate::solid_sweeps_examples::text("rack.sv"));
    let class = crate::solid_sweeps_examples::class(&e,"gear");
    assert!(matches!(class,gcs_core::solid::admission::Class::Generating),"the generating class");
    assert_eq!(gcs_core::brep::sweep::Rule::of(&class),gcs_core::brep::sweep::Rule::Sheet);
}
