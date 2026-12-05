//! **Copies of one screwed closed sweep, each cut at the cost of one** (#847): a 1 mm slab of a
//! 2 mm square, 10 mm off the axis, carried up a 50 mm-lead screw through a tube 12/9.5 × 10 mm
//! (`some t: p in slab at(under: screw) t`, the roll left to the body it cuts), cut once and turned
//! about the axis and cut again. Each cut had been rebuilt against the whole blank so far, its
//! earlier sheets met and split by every candidate, so each took about twice the one before (23,
//! 42 and 76 s); the tube kept 2 446 edges on 26 faces and 30 shorter than 10 µm. Now a cut splits
//! the blank only within the box holding its sweep (`boolean::arrangement_reached`), two meetings
//! lying along one helix are no crossing of each other (`boolean::along_one_another`), a sheet's
//! piece is boxed by what it reaches of the sheet, and the edges a healed meeting cut are one again
//! (`boolean::rejoined`): the copies remove exactly what the first does each, and the tube's edges
//! are its slots' corners alone.
use gcs_core::brep::props::volume;
use gcs_core::brep::sliver::slivers;
use gcs_core::brep::topo::{Brep,Edge,EdgeCurve,VertexId};
use gcs_core::solid::admission::Class;
use crate::solid_sweeps_examples::class;
use crate::turns_and_slides::exported_within;

type V = [f64;3];

/// The issue's tube and slab, the slab's sweep cut where it stands and at each of `angles` (degrees)
/// turned about the tube's axis.
fn tube(angles: &[f64]) -> String {
    let copies: String = angles.iter().enumerate().map(|(k,a)| format!("turned{k} := space at(under: index) {a}deg\nturned{k} cut part\n")).collect();
    format!("unit mm
use std
use std.shapes
use std.solids (cut)
use std.place (vertical, coords)
use std.motion (screws, turns)

in std.front {{
  construction spindle := vertical line(std.origin, hint((0, 10)))
  length(10mm) spindle
}}
in std.top {{
  a := point hint((10, 0))
  a coords(du: 10mm, dv: 0mm) std.top
  sq := std.shapes.CenteredRectangle(a, w: 2mm, h: 2mm)
  rim := radius(12mm) circle(center: std.top.origin)
  bore := radius(9.5mm) circle(center: std.top.origin)
}}
part := solid(std.solids.Prism(face(rim, holes: bore), from: 0mm, to: 10mm))
slab := solid(std.solids.Prism(face(sq.loop), from: -0.5mm, to: 0.5mm))
screw := frame
screw screws(50mm) spindle
index := frame
index turns(1) spindle
space := solid({{ p | some t: p in slab at(under: screw) t }})
space cut part
{copies}")
}

/// The tube with its slots, built exactly.
fn slotted(angles: &[f64]) -> Brep {
    let e = fixtures::read(&tube(angles));
    let Class::Closed(found) = class(&e,"part") else { panic!("the closed class") };
    assert!(found.screw().is_some_and(|s| !s.is_slide() && !s.is_turn()),"a screw");
    exported_within(&e,"part",None).solid
}

/// Every vertex where two edges alone meet: two pieces of one curve end to end there, which
/// `rejoined` makes one.
fn split_curves(b: &Brep) -> Vec<V> {
    (0..b.vertices().len()).filter_map(|v| {
        let at: Vec<&Edge> = b.edges().iter().filter(|e| e.v.contains(&VertexId::new(v))).collect();
        let [x,y] = at[..] else { return None };
        let (EdgeCurve::Curve(cx),EdgeCurve::Curve(cy)) = (&x.curve,&y.curve) else { return None };
        (cx == cy && x.v[0] != x.v[1]).then_some(b.vertices()[v].p)
    }).collect()
}

/// **One placement's slot leaves the tube's edges whole** (#847): the slot cut once, its faces those
/// of the slab's sweep and the tube's four — the edges the slot's corners alone, no piece of one
/// curve beside another where a healed meeting cut it, and none under the export's 10 µm (two
/// rulings had been cut 7 µm from their corners, the sheets' touch helix into 400 pieces).
#[test]
fn one_screwed_slot_leaves_the_tubes_edges_whole() {
    let solid = slotted(&[]);
    assert_eq!(solid.faces().len(),12,"the tube's four faces and the slot's eight");
    assert!(slivers(&solid,0.01).is_empty(),"slivers under 10 µm: {:?}",slivers(&solid,0.01));
    assert_eq!(split_curves(&solid),Vec::<V>::new(),"pieces of one curve left end to end");
    assert!(solid.edges().len() <= 40,"{} edges",solid.edges().len());
}

/// **A turned copy is cut as the first was, whatever the first left** (#847): the slot cut where it
/// stands and turned half a turn, the tube symmetric about its axis, so the two remove exactly twice
/// what one does, and the second adds its own slot's edges and no more — it splits the tube only
/// within the box holding its sweep, the first slot's faces and edges left whole.
#[test]
fn a_turned_copy_of_a_screwed_slot_is_cut_as_the_first() {
    let whole = std::f64::consts::PI*(144.-90.25)*10.;
    let (one,two) = (slotted(&[]),slotted(&[180.]));
    let (v1,v2) = (volume(&one),volume(&two));
    eprintln!("one slot: {} faces, {} edges; two: {} faces, {} edges",one.faces().len(),one.edges().len(),two.faces().len(),two.edges().len());
    assert!(((whole-v2)-2.*(whole-v1)).abs() <= 1e-9*whole,"two slots remove {} against twice {}",whole-v2,whole-v1);
    assert!(two.faces().len() <= 2*one.faces().len()-4,"{} faces against {} for one",two.faces().len(),one.faces().len());
    assert!(two.edges().len() <= 2*one.edges().len(),"{} edges against {} for one",two.edges().len(),one.edges().len());
    assert_eq!(split_curves(&two),Vec::<V>::new(),"pieces of one curve left end to end");
}
