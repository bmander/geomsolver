//! A car's rear axle (`rear_axle/`): the differential and the five units that join it, each drawn
//! by itself on the ports of one skeleton.  What is held here is that the shared contract stands by
//! itself, that each unit's table holds, and, in the slow tier, that each unit drawn on the
//! skeleton solves to DOF 0 and keeps every claim it makes, and that all six in one document do
//! and stand where the skeleton had them.
use gcs_core::diagnose::{diagnose, judge_solids, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::solid::touching::{self, Touch};
use gcs_core::solve;
use std::path::PathBuf;

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../examples/rear_axle")
}

/// `text` elaborated as a document of the axle's own directory is, and solved: as `solventc` solves
/// it, and from there to the accuracy every fixture is read at.  (Asked for that at once, the
/// propeller shaft is refused: the block pass stops at 5e-10, and its answer is dropped for the
/// whole solve's, which ran off.  From where it stopped, the rows come to 1e-15.)
fn read(text: &str) -> Elaborated {
    let mut e = fixtures::unsolved(text,
        &mut |m| fixtures::module_beside(&dir(), "rear_axle/read.sv", m));
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    for opts in [solve::SolveOpts::default(), fixtures::accurate()] {
        let r = solve::solve(&mut e.sketch, opts);
        assert!(r.success, "{r:?}");
    }
    e
}

fn document(name: &str) -> String { std::fs::read_to_string(dir().join(name)).unwrap() }

/// The freedoms `e` leaves.
fn free(e: &Elaborated) -> usize {
    let options = DiagnoseOptions { solid_claims: false, ..Default::default() };
    diagnose(&mut e.sketch.clone(), options).dof as usize
}

/// **The skeleton stands still when its ports are read**: a component that hands out a plane an
/// instance in its body declares stands in a frame of its own, and the skeleton drawn so solved to
/// DOF 0 alone and was free by six as soon as a unit took a port.  A ring of bolts reaches the
/// formal it is handed to with its numbers.
#[test]
fn the_skeleton_stands_still_when_its_ports_are_read() {
    let e = read("unit mm\nuse std\nuse rear_axle.ports (Flange, SquareFace)\n\
        use rear_axle.skeleton (Skeleton)\n\
        component Takes(a: Flange, b: SquareFace) {\n\
          p := fix((a.r + a.bolts.r, 0mm, 0mm)) point\n}\n\
        skeleton := Skeleton()\n\
        shaft := Takes(a: skeleton.input, b: skeleton.left_hub)\n\
        half := Takes(a: skeleton.left, b: skeleton.right_hub)\n");
    assert_eq!(free(&e), 0);
}

/// **Every unit's design table keeps its own claims**: the sizes worked by hand, of bolts,
/// bearings, shafts and tubes.
#[test]
fn every_units_table_holds() {
    for (name, least) in [("propshaft", 10), ("halfshaft", 10), ("wheel_end", 10), ("subframe", 5),
                          ("mounts", 5)] {
        let e = read(&document(&format!("{name}/dims.sv")));
        assert!(e.value_claims.len() >= least, "{name}: {} claims", e.value_claims.len());
        for c in &e.value_claims {
            assert!(c.holds, "{name}: {c:?}");
        }
    }
}

/// The unit `name`, drawn on the skeleton by its own document, solves with nothing free and keeps
/// every claim it makes of its solids and its seats.
fn a_unit_stands(name: &str) {
    let e = read(&document(&format!("{name}/{name}.sv")));
    assert_eq!(free(&e), 0, "{name}");
    assert!(e.value_claims.iter().all(|c| c.holds), "{name}");
    for v in &judge_solids(&e.sketch) {
        assert_eq!(v.holds(), Some(true), "{}", gcs_core::report::solid_claim_text(v));
    }
    for v in &touching::judge(&e.sketch) {
        let said = gcs_core::report::touch_text(e.sketch.units, v);
        assert!(matches!(v.read, Ok(Touch::Over { .. })), "{said}");
    }
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: 91 bodies and their claims")]
fn the_propeller_shaft_stands() { a_unit_stands("propshaft"); }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: both half shafts and their claims")]
fn the_half_shafts_stand() { a_unit_stands("halfshaft"); }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: 51 bodies and their claims")]
fn the_wheel_end_stands() { a_unit_stands("wheel_end"); }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: one welded frame and its room")]
fn the_subframe_stands() { a_unit_stands("subframe"); }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: 48 bodies and their claims")]
fn the_mounts_stand() { a_unit_stands("mounts"); }

/// **The units joined are the units as drawn**: with the differential's own ports in place of the
/// skeleton's and every unit in one document, nothing is left free and every claim not about a
/// solid holds, the differential's ports standing where the skeleton had them among these.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half an hour: six units in one document")]
fn the_whole_axle_solves_with_nothing_left_free() {
    let e = read(&document("rear_axle.sv"));
    assert!(e.value_claims.iter().all(|c| c.holds));
    let options = DiagnoseOptions { solid_claims: false, ..Default::default() };
    let d = diagnose(&mut e.sketch.clone(), options);
    assert_eq!(d.dof, 0);
    assert_eq!((d.claims_violated, d.claims_consuming, d.violated), (vec![], vec![], vec![]));
}
