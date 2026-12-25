//! The kernel's whole suite as one test binary.  Cargo would make each file in this directory a
//! binary of its own, each linking the kernel again and running after the last had finished;
//! `autotests = false` in Cargo.toml turns that off and names this file instead.  A file is the
//! module of the same name, and a test is filtered as `cargo test -p cad-kernel meeting::`.  A file
//! added here must be listed here too, or it is not run: `every_file_is_a_module` fails the suite
//! when one is forgotten.
//!
//! Nothing here names the solver or Solvent, nor could: this crate depends on neither.  What
//! elaborates a document to reach the kernel is the solver's, in `rust/gcs-core/tests`.

mod burial;
mod cuts;
mod common;

mod affine;
mod analytical;
mod apex_touches;
mod arrangement;
mod blend_sides;
mod bored_block_grown;
mod brep;
mod brep_coincident;
mod brep_draft;
mod brep_flush;
mod brep_hull;
mod circles_hull;
mod circular_arcs;
mod brep_lobes;
mod brep_offset;
mod chained_curves;
mod coil_through_rod;
mod crease_corners;
mod creased_sheets;
mod complex;
mod cone_points;
mod contact_trace;
mod corner_patches;
mod context;
mod contract;
mod coons;
mod countersunk_thread;
mod crossed_cylinders;
mod ctc_booleans;
mod cubic;
mod cylinders_touching;
mod defeature;
mod defined_curves;
mod defined_surfaces;
mod degenerate_touches;
mod drilled_plate;
mod draft_corners;
mod drafted_curves;
mod drafted_rounds;
mod ellipsoid;
mod enclosures;
mod exact_runs;
mod apart;
mod facets;
mod family_nets;
mod family_rounds;
mod far_from_origin;
mod fillet_definition;
mod fits_between;
mod fmath;
mod grazed_walls;
mod interval;
mod json_escapes;
mod knife_edges;
mod kernel_error;
mod layers;
mod linalg;
mod meeting;
mod mesh_sides;
mod discovery;
mod net_inverse;
mod net_pieces;
mod par;
mod patch_layers;
mod pinch_points;
mod placed_images;
mod planar;
mod raster_moves;
mod rational;
mod resting_touches;
mod rim_rounds;
mod rolled_on_seams;
mod roots;
mod rounds_meeting;
mod rounds_together;
mod run_ends;
mod shallow_edges;
mod shallow_ends;
mod tangent_ends;
mod tangent_rounded;
mod flat_stretches;
mod net_ends;
mod knot_seams;
mod lip_overruns;
mod measured_gaps;
mod measured_past_the_border;
mod seam_overruns;
mod seams_apart;
mod eave_overruns;
mod post_foot;
mod saddle_level;
mod same_surface;
mod screwed_copies;
mod series;
mod seam_returns;
mod sheet_reads;
mod sheet_rounds;
mod sheets_on_surfaces;
mod signed_near;
mod smoke;
mod solid_graph;
mod space;
mod spline_bands;
mod spline_walls;
mod step_corpus;
mod step_curves;
mod step_file;
mod step_kinds;
mod step_lofts;
mod step_marks;
mod step_mutants;
mod step_parameters;
mod step_read;
mod step_rewrite;
mod step_roundtrip;
mod step_folds;
mod step_shared_nets;
mod step_sound;
mod step_structure;
mod surface_contact;
mod swept_apex;
mod swept_candidates;
mod swept_charts;
mod swept_closed;
mod swept_topology;
mod swept_contacts;
mod swept_coverage;
mod swept_degree;
mod swept_depth;
mod swept_dispatch;
mod swept_door;
mod swept_envelope;
mod swept_fitted;
mod swept_folds;
mod swept_general;
mod swept_generated;
mod swept_helical_rack;
mod swept_helicon;
mod swept_smooth;
mod swept_instant;
mod swept_loci;
mod swept_member;
mod swept_membership;
mod swept_named;
mod swept_partway;
mod swept_patches;
mod swept_planar_solid;
mod swept_reach;
mod swept_rings;
mod swept_sector;
mod swept_shadow;
mod swept_shell;
mod swept_slid;
mod swept_speed;
mod swept_through;
mod swept_trim;
mod swept_trims;
mod swept_tube;
mod swept_tumbles;
mod swept_turned;
mod swept_upright;
mod swept_rack;
mod swept_vertex;
mod tapered;
mod tapered_walls;
mod tolerance;
mod topo_invariants;
mod touch_branches;
mod touch_curves;
mod touch_lunes;
mod touched_crossings;
mod traced_meeting;
mod traced_touches;
mod trajectories;
mod tubes;
mod turned_off_plane;
mod varying_rounds;
mod zero_set;

/// Every `tests/*.rs` beside this file is declared above: with `autotests = false` a file
/// nobody lists is a test nobody runs, silently.
#[test]
fn every_file_is_a_module() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let listed = include_str!("main.rs");
    let mut missing = Vec::new();
    for entry in std::fs::read_dir(&dir).unwrap() {
        let name = entry.unwrap().file_name().into_string().unwrap();
        let Some(stem) = name.strip_suffix(".rs") else { continue };
        if stem != "main" && !listed.contains(&format!("\nmod {stem};\n")) {
            missing.push(name);
        }
    }
    assert!(missing.is_empty(), "tests/main.rs does not declare {missing:?}");
}
