//! **An apex on the tool's axis** (#721 G5): a face of revolution meeting its own axis at an angle,
//! a cone to a point (an engraving bit, a countersink) or an arc to one (an ogive), is walked down
//! one root of its rings to the apex and back up the other (`Junction::Apex`). Every normal of the
//! cone round the apex is the tool's there, and the walk turns at it from one root's normal to the
//! other's: the sweep has a sharp edge along the apex's path, the sheet creased there
//! (`Crease::Apex`, `Characteristic::apexes`). Held here in the kernel alone, under every constant
//! twist and for either end of a meridian: each node of the walk a point of the tool, in contact
//! (`n·v = 0`), its normal the tool's outward there, and the apex among them, once, the walk passing
//! through the blank on both of its sides.
use gcs_core::brep::swept::constant_twist::Characteristic;
use gcs_core::brep::swept::tool::Tool;
use gcs_core::brep::trajectory::Screw;
use gcs_core::space::{add,dot,norm,scale};

type V = [f64;3];

use std::f64::consts::PI;

/// Every node of `walked` a point of `tool`'s boundary in contact under `screw`, its normal the
/// tool's outward one: how far the worst node is off contact (as `n·v` over `|v|`).
pub(crate) fn off_contact(walked: &Characteristic,material: &Tool,screw: &Screw) -> f64 {
    let mut worst = 0_f64;
    for n in &walked.nodes {
        let v = screw.velocity(n.position);
        worst = worst.max(dot(n.normal,v).abs()/norm(v));
        assert!(material.on(n.position),"a node off the tool: {:?}",n.position);
        // the material lies behind the normal
        let probe = |k: f64| material.material().value(add(n.position,scale(n.normal,k*1e-4)));
        assert!(probe(1.) > probe(-1.),"a node's normal not outward at {:?}: {:?} {} {}",n.position,n.normal,probe(1.),probe(-1.));
    }
    worst
}

/// The ring sector of `turn.sv` (`prism_twists::BLOCK`'s): radii 8 and 12, heights ±1, 60° round
/// from x.
pub(crate) fn sector(p: V) -> bool {
    let (r,a) = (p[0].hypot(p[1]),p[1].atan2(p[0]));
    r > 8. && r < 12. && p[2].abs() < 1. && a > 0. && a < PI/3.
}

/// **The drawing's field reads behind an ogive's point as outside** (`profile::convex`): a convex
/// meridian's arc bounds only its angular sector, and where it reaches the axis about a centre off it
/// nothing bounded the wedge between its radius at the tip and the axis, which is no wall: the field
/// read material behind the tip, which a sweep carried through a rod's core. The arc's tangent there
/// bounds it, a supporting line of the convex loop that moves no boundary (#721 G5).
#[test]
fn the_drawings_field_reads_behind_an_ogives_point_as_outside() {
    use gcs_core::solid::MaterialField;
    let text = crate::solid_sweeps_examples::text("chased_point.sv").replace("  private cone := line(tip, lip)",
        "  private c := point\n  c coords(du: shank - 34mm / 6, dv: 5mm) bench\n  private cone := arc(center: c, start: tip, end: lip) hint(r: 5.6667)")
        .replace("lip coords(du: shank, dv: shank / tan(half)) bench","lip coords(du: shank, dv: 5mm) bench")
        .replace("reach + shank / tan(half)","reach + 5mm");
    let e = fixtures::read(&text);
    let mut m = MaterialField::read(&e.sketch,fixtures::solid(&e,"vbit"),1e-10).unwrap().evaluator(4096);
    let read = |m: &mut gcs_core::solid::MaterialEvaluator,p: V| m.bounds(p.map(|x| gcs_core::interval::Interval::point(x).unwrap()),
        gcs_core::interval::minimum::Options {value_tolerance:1e-9,max_evaluations:50000}).unwrap().value.bounds();
    // within, a tenth in front of the tip: as far from the arc as the tangent there leans
    let [lo,hi] = read(&mut m,[4.1,0.,0.]);
    assert!(hi < 0.,"in front of the tip, within: [{lo}, {hi}]");
    for k in [0.1,0.5,1.,3.] {
        let [lo,_] = read(&mut m,[4.-k,0.,0.]);
        assert!(lo > 0.,"{k} behind the tip, outside: {lo}");
        let [lo,_] = read(&mut m,[4.-k,0.3*k,0.]);
        assert!(lo > 0.,"{k} behind the tip and aside, outside: {lo}");
    }
}
