//! Issue #51: frozen inputs plus geometric and output-contract checks independent of the bash runner.
use gcs_core::{
    clear, constraints::SolidWord, diagnose, gltf, hidden, json::Json, mesh, program, solid, solve,
};
use crate::common::pictures::{dimensions, section, view};

fn source(name: &str) -> String {
    std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/solid_issue51")
            .join(format!("{name}.sv")),
    )
    .unwrap()
}
fn read(src: &str) -> program::Elaborated {
    let (p, errors) = crate::common::parse(src);
    assert!(errors.is_empty(), "{errors:?}");
    let mut e = program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(solve::solve(&mut e.sketch, solve::SolveOpts::default()).success);
    e
}
fn case(name: &str) -> program::Elaborated {
    read(&source(name))
}
fn si(e: &program::Elaborated, name: &str) -> usize {
    e.map.ent_named(name).unwrap().i()
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= b.abs().max(1e-30) * 1e-7, "{a} != {b}");
}
fn claim(e: &program::Elaborated, word: SolidWord, gap: f64) -> clear::Verdict {
    clear::judge(&e.sketch, word, si(e, "result"), si(e, "other"), gap, solid::REPORT_UNIT)
}

#[test]
fn crossing_bars_are_material_interference_even_without_contained_vertices() {
    let e = case("cross_clear");
    let v = claim(&e, SolidWord::Clear, 0.1);
    assert_eq!(v.holds(), Some(false));
    close(v.measured().unwrap(), -1.0);
    close(v.tolerance().unwrap(), 0.0);
    // The answer is symmetric and ignores an unrelated point.
    let reversed = clear::judge(
        &e.sketch,
        SolidWord::Clear,
        si(&e, "other"),
        si(&e, "result"),
        0.1,
        solid::REPORT_UNIT,
    );
    close(reversed.measured().unwrap(), v.measured().unwrap());
    let unrelated = read(
        &(source("cross_clear") + "use std\nuse std.solids (union)\nin std.front {\nremote := point\nfix((1000000000, 1000000000)) remote\n}\n"),
    );
    close(claim(&unrelated, SolidWord::Clear, 0.1).measured().unwrap(), -1.0);
    close(claim(&case("cross_clear_control"), SolidWord::Clear, 0.1).measured().unwrap(), 2.0);
}

#[test]
fn penetration_is_a_geometric_thickness_with_a_reported_error_bound() {
    let e = case("penetration_10");
    let v = claim(&e, SolidWord::Clear, 0.0);
    close(v.measured().unwrap(), -5.0);
    close(v.tolerance().unwrap(), 0.0);
    assert_eq!(v.holds(), Some(false));
    let equal =
        read(&source("penetration_10").replace("fix((5, ", "fix((0, ").replace("fix((15, ", "fix((10, "));
    close(claim(&equal, SolidWord::Clear, 0.0).measured().unwrap(), -10.0);
}

#[test]
fn unrelated_points_do_not_change_boolean_boundaries_or_containment() {
    for name in ["boolean_extent_0", "boolean_extent_1000000000.0"] {
        let e = case(name);
        close(mesh::volume(&e.sketch.solid_boundary(si(&e, "result"), solid::REPORT_UNIT)), 928.0);
    }
    for name in ["containment_extent_0", "containment_extent_1000000000"] {
        assert_eq!(claim(&case(name), SolidWord::Inside, 0.0).holds(), Some(false));
    }
    // Also exercise a cache miss after unrelated geometry changes.
    let mut e = case("boolean_extent_0");
    let i = si(&e, "result");
    let before = e.sketch.solid_boundary(i, solid::REPORT_UNIT);
    e.sketch.point(1e12, 1e12, true, "remote");
    e.sketch.caches.solid.borrow_mut().clear();
    let after = e.sketch.solid_boundary(i, solid::REPORT_UNIT);
    close(mesh::volume(&before), mesh::volume(&after));
}

#[test]
fn a_negative_gap_overrides_no_containment_and_is_the_depth_a_clearance_allows() {
    let e = case("negative_fits_outside");
    assert_eq!(claim(&e, SolidWord::Fits, -2.0).holds(), Some(false));
    let e = case("penetration_10");
    // the signed form of what `clear` says ([0.299]): the two are 5 deep in each other
    assert_eq!(claim(&e, SolidWord::Clear, -5.1).holds(), Some(true));
    assert_eq!(claim(&e, SolidWord::Clear, -4.9).holds(), Some(false));
    assert_eq!(claim(&e, SolidWord::Clear, 0.0).holds(), Some(false));
}

#[test]
fn solid_claim_arguments_are_checked_instead_of_discarded() {
    // `inside` is retired, and refused once, its parentheses with it (#266, #783)
    let (_, errors) = crate::common::parse(&source("arguments_inside(1mm)"));
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(errors[0].message.contains("`claim every q in a: q in b`"), "{errors:?}");
    for src in [
        source("arguments_clear(1mm,2mm)"),
        source("arguments_clear(1mm,2mm)").replace("clear(1mm,2mm)", "fits(1mm,2mm)"),
    ] {
        let (p, errors) = crate::common::parse(&src);
        assert!(errors.is_empty());
        let e = program::elaborate(&p);
        assert!(e.errors().any(|d| d.code == program::Code::E040));
    }
    assert_eq!(
        diagnose::judge_solids(&case("claim_no_arguments_control").sketch)[0].holds(),
        Some(true)
    );
}

#[test]
fn failed_sweep_poses_are_disclosed_and_cannot_certify_clearance() {
    let e = case("sweep_impossible");
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert_eq!(v.samples(), 37);
    assert_eq!(v.failed_samples().len(), 37);
    assert_eq!(v.holds(), None);
    assert!(v.measured().is_none());
    assert_eq!(v.worst(), None);
    let e = read(&source("sweep_impossible").replace("(2mm,3mm)", "(0.1mm,2mm)"));
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert!(!v.failed_samples().is_empty() && v.failed_samples().len() < 37);
    assert_eq!(v.holds(), None);
    assert!(v.measured().unwrap().is_finite());
}

#[test]
fn sweep_bounds_use_the_inferred_variable_dimension_and_user_units() {
    let (p, _) = crate::common::parse(&source("sweep_dimensional_error"));
    assert!(program::elaborate(&p).errors().any(|d| d.code == program::Code::E103));
    let src = source("sweep_possible")
        .replace("c := circle(center:o)", "q := point\nfix((1, 0)) q\nc := circle(center:o)")
        .replace(
            "o distance(reach,along:u) p",
            "datum := line(o,q)\nradial := line(o,p)\ndatum angle(reach) radial",
        )
        .replace("param reach: Length", "param reach: Angle")
        .replace("(0.1mm,0.9mm)", "(10deg,30deg)");
    let e = read(&src);
    let sweep = e.sketch.solid_claims[0].over().unwrap();
    close(sweep.from(), 10.0);
    close(sweep.to(), 30.0);
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert!(v.failed_samples().is_empty());
    assert_eq!(v.holds(), Some(true));
}

#[test]
fn sampling_method_and_actual_attempt_count_are_serialized() {
    let mut e = case("sampling_disclosure");
    let d = diagnose::diagnose(&mut e.sketch, Default::default());
    let j = gcs_core::report::diagnosis_json(&e.sketch, &d);
    let c = &j.get("solidClaims").unwrap().arr()[0];
    assert_eq!(c.get("method").unwrap().as_str(), "sampling");
    assert_eq!(c.get("samples").unwrap().as_i64(), 37);
    assert!(c.get("failedSamples").unwrap().arr().is_empty());
    let e = case("single_pose_control");
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert_eq!(v.samples(), 0);
}

#[test]
fn input_edge_names_cannot_steal_sweep_cap_names() {
    for name in ["near", "far"] {
        let e = read(&source("cap_collision").replace("near", name));
        let errors = program::solid_diagnostics(&e.sketch, &e.map, &e.program);
        assert!(errors.iter().any(|d| d.message.contains("collides")), "{errors:?}");
    }
    let e = case("cap_collision_control");
    assert!(program::solid_diagnostics(&e.sketch, &e.map, &e.program).is_empty());
    let src=source("cap_collision_control").replace("bottom","start")
        .replace("result := solid(std.solids.Prism(f, from: -2mm, to: 0))","in std.front {\nax0 := point\nfix((-1, 0)) ax0\nax1 := point\nfix((-1, 5)) ax1\nax := line(ax0,ax1)\n}\nresult := solid(std.solids.Revolution(f, about: ax, to: 90deg))");
    let e = read(&src);
    assert!(!program::solid_diagnostics(&e.sketch, &e.map, &e.program).is_empty());
}

#[test]
fn tiny_revolutions_keep_relative_angular_accuracy() {
    let e = case("small_revolve_1e-06");
    let got = mesh::volume(&e.sketch.solid_boundary(si(&e, "result"), solid::REPORT_UNIT));
    let expected = std::f64::consts::TAU * 12.0 * 24.0 * 1e-18;
    assert!((got / expected - 1.0).abs() < 0.002, "{got} versus {expected}");
    let m = e.sketch.solid_mesh(si(&e, "result"), solid::REPORT_UNIT);
    assert!(m.positions.len() / 9 > 100);
}

#[test]
fn a_thin_occluder_hides_the_same_edges_as_a_thick_one() {
    for name in ["hidden_thin_0.1", "hidden_thin_1"] {
        let mut e = case(name);
        view(&mut e, "result", "back");
        let strokes = hidden::layout(&e.sketch, solid::REPORT_UNIT);
        let boss: Vec<_> = strokes.iter().filter(|s| s.path.starts_with("boss.")).collect();
        assert_eq!(boss.len(), 4);
        assert!(boss.iter().all(|s| s.hidden));
    }
}

#[test]
fn a_section_removes_geometry_in_front_and_keeps_geometry_behind() {
    for (name, expected) in [("section_0.5", 0), ("section_3", 4)] {
        let mut e = case(name);
        section(&mut e, "result", "slice", "std.front");
        let strokes = hidden::layout(&e.sketch, solid::REPORT_UNIT);
        assert_eq!(strokes.iter().filter(|s| s.path.starts_with("boss.")).count(), expected);
        assert_eq!(strokes.iter().filter(|s| s.path.starts_with("stock.")).count(), 4);
    }
}

#[test]
fn derived_strokes_are_invariant_under_sheet_translation() {
    let mut a = case("view_layout_0");
    let mut b = case("view_layout_100000000.0");
    view(&mut a, "result", "front");
    view(&mut b, "result", "front");
    let a = hidden::layout(&a.sketch, solid::REPORT_UNIT);
    let b = hidden::layout(&b.sketch, solid::REPORT_UNIT);
    assert_eq!(a.len(), 4);
    assert_eq!(b.len(), 4);
    for (a, b) in a.iter().zip(&b) {
        assert_eq!(a.hidden, b.hidden);
        assert_eq!(a.pts.len(), b.pts.len());
        // in the view's own coordinates: the plane stood off by 1e8 draws the same picture
        for (a, b) in a.pts.iter().zip(&b.pts) {
            assert!((b.0 - a.0).abs() < 1e-6);
            assert!((b.1 - a.1).abs() < 1e-6);
        }
    }
}

#[test]
fn dimensions_only_describe_surviving_round_features() {
    for name in ["ghost_dimension_through", "ghost_dimension_none"] {
        let mut e = case(name);
        dimensions(&mut e, "result", "std.front");
        let dims = hidden::generated(&e.sketch, solid::REPORT_UNIT);
        assert_eq!(dims.len(), 2);
        assert!(dims.iter().all(|(_, d)| !d.round));
    }
    let src = source("ghost_dimension_through")
        .replace("fix((20, 20)) fp", "fix((5, 5)) fp");
    let mut e = read(&src);
    dimensions(&mut e, "result", "std.front");
    let dims = hidden::generated(&e.sketch, solid::REPORT_UNIT);
    assert_eq!(dims.iter().filter(|(_, d)| d.round && d.value == 4.0).count(), 1);
}

#[test]
fn glb_preserves_local_triangles_and_world_placement_at_large_coordinates() {
    for name in ["glb_collapse", "glb_control"] {
        let e = case(name);
        let i = si(&e, "result");
        let m = e.sketch.solid_mesh(i, solid::REPORT_UNIT);
        let (doc, bytes) = gltf::build(&[("result".into(), m.clone())], 0.001, Some("mm"));
        let translation = doc.get("nodes").unwrap().arr()[0].get("translation").unwrap().arr();
        let translation =
            [translation[0].as_f64(), translation[1].as_f64(), translation[2].as_f64()];
        let mut points = Vec::new();
        for i in 0..m.positions.len() / 3 {
            let p = std::array::from_fn::<_, 3, _>(|k| {
                f32::from_le_bytes(bytes[(i * 3 + k) * 4..(i * 3 + k + 1) * 4].try_into().unwrap())
                    as f64
            });
            for k in 0..3 {
                assert!((p[k] + translation[k] - m.positions[i * 3 + k] * 0.001).abs() < 1e-9);
            }
            points.push(p);
        }
        for t in points.chunks_exact(3) {
            let a = std::array::from_fn::<_, 3, _>(|k| t[1][k] - t[0][k]);
            let b = std::array::from_fn::<_, 3, _>(|k| t[2][k] - t[0][k]);
            let cross =
                [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            assert!(cross.iter().any(|&x| x != 0.0));
        }
        for a in doc.get("accessors").unwrap().arr().iter().step_by(2) {
            let off = a.get("byteOffset").unwrap().as_i64() as usize;
            let count = a.get("count").unwrap().as_i64() as usize;
            for k in 0..3 {
                let vals = (0..count).map(|i| {
                    f32::from_le_bytes(
                        bytes[off + i * 12 + k * 4..off + i * 12 + k * 4 + 4].try_into().unwrap(),
                    ) as f64
                });
                let min = vals.clone().fold(f64::INFINITY, f64::min);
                let max = vals.fold(f64::NEG_INFINITY, f64::max);
                assert_eq!(a.get("min").unwrap().arr()[k], Json::Num(min));
                assert_eq!(a.get("max").unwrap().arr()[k], Json::Num(max));
            }
        }
    }
}

fn box_source(name: &str, x: f64, y: f64, w: f64, h: f64, lo: f64, hi: f64) -> String {
    // its corners drawn in the front, which a document using it says `use std` for
    let mut src = "in std.front {\n".to_string();
    for (i, (x, y)) in [(x, y), (x + w, y), (x + w, y + h), (x, y + h)].into_iter().enumerate() {
        src += &format!("{name}p{i} := point\nfix(({x}, {y})) {name}p{i}\n");
    }
    src += "}\n";
    src += &format!(
        "{name} := solid(std.solids.Prism(face({name}p0,{name}p1,{name}p2,{name}p3,-> close), from: {lo}mm, to: {hi}mm))\n"
    );
    src
}

#[test]
fn interference_checks_respect_voids_and_disconnected_material() {
    let src = source("boolean_extent_0") + &box_source("other", 3.0, 3.0, 1.0, 1.0, -5.5, -4.5);
    let e = read(&src);
    let v = claim(&e, SolidWord::Clear, 0.1);
    assert_eq!(v.holds(), Some(true));
    close(v.measured().unwrap(), 0.5);
    let src = "unit mm\nuse std\nuse std.solids (union)\n".to_string()
        + &box_source("left", 0.0, 0.0, 1.0, 1.0, -1.0, 0.0)
        + &box_source("right", 8.0, 0.0, 1.0, 1.0, -1.0, 0.0)
        + "result := solid(left)\nright union result\nother := solid(result)\n";
    let e = read(&src);
    let v = claim(&e, SolidWord::Clear, 0.0);
    assert_eq!(v.holds(), Some(false));
    assert!((-v.measured().unwrap() - 1.0).abs() <= v.tolerance().unwrap() + 1e-7);
    assert!(v.tolerance().unwrap() < 0.001, "{:?}", v);
}

#[test]
fn a_section_clips_crossing_edges_and_removes_occlusion_by_discarded_material() {
    // A cut through the plate still has a square section. The boss ahead of it must not
    // occlude any retained edge, and a cut behind the whole part is empty.
    for (cut, count) in [(-0.5, 4), (-2.0, 0)] {
        // the cut stands `cut` along the front's normal, which is -y
        let mut e = read(&source("section_0.5").replace("-0.5mm", &format!("{}mm", -cut)));
        section(&mut e, "result", "slice", "std.front");
        let strokes = hidden::layout(&e.sketch, solid::REPORT_UNIT);
        assert_eq!(strokes.len(), count, "cut {cut}: {strokes:?}");
        assert!(strokes.iter().all(|s| !s.hidden));
    }
}

#[test]
fn round_surfaces_in_contact_are_clear_by_nothing_and_to_a_depth_exactly() {
    let e = read(
        "\
unit mm
use std
use std.solids (union)
in std.front {
a := point
fix((0, 0)) a
ac := circle(center:a)
radius(1mm) ac
b := point
fix((2, 0)) b
bc := circle(center:b)
radius(1mm) bc
}
af := face(ac)
bf := face(bc)
result := solid(std.solids.Prism(af, from: -1mm, to: 0))
other := solid(std.solids.Prism(bf, from: -1mm, to: 0))
",
    );
    let v = claim(&e, SolidWord::Clear, 0.0);
    assert!(v.measured().unwrap().abs() <= v.tolerance().unwrap(), "{v:?}");
    // no faceting establishes disjointness at tangency: the exact solids do, which share nothing
    // (#1936), and a clearance below none is read from them too ([0.299])
    assert_eq!(v.holds(), Some(true), "{v:?}");
    assert_eq!(claim(&e, SolidWord::Clear, -1.0).holds(), Some(true));
    assert_eq!(claim(&e, SolidWord::Clear, 1.0).holds(), Some(false));
    let mut separated = e;
    let b = separated.map.ent_named("b").unwrap().i();
    let x = separated.sketch.points[b].x as usize;
    separated.sketch.params[x].value = 3.0;
    assert_eq!(claim(&separated, SolidWord::Clear, -1.0).holds(), Some(true));
}

#[test]
fn named_profiles_preserve_sweep_cap_collision_diagnostics() {
    let src = source("cap_collision")
        .replace("near := line(a,b)\nright := line(b,c)\ntop := line(c,d)\nleft := line(d,a)\nf := face(near,right,top,left)",
            "use std\nuse std.solids (union)\nin std.front {\nf := (near := line(a,b)) -> (right := line(b,c)) -> (top := line(c,d)) -> (left := line(d,a)) -> close\n}\n");
    let e = read(&src);
    assert!(program::solid_diagnostics(&e.sketch, &e.map, &e.program)
        .iter()
        .any(|d| d.message.contains("collides")));
    let e = read(&src.replace("near", "bottom"));
    assert!(program::solid_diagnostics(&e.sketch, &e.map, &e.program).is_empty());
    close(mesh::volume(&e.sketch.solid_boundary(si(&e, "result"), solid::REPORT_UNIT)), 100.0);
}

#[test]
fn finite_sweep_endpoints_produce_finite_sample_values() {
    let e = read(&source("sweep_impossible").replace("(2mm,3mm)", &format!("({}mm,{}mm)", -f64::MAX, f64::MAX)));
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert_eq!(v.samples(), 37);
    assert!(!v.failed_samples().is_empty());
    assert!(v.failed_samples().iter().all(|x| x.is_finite()), "{:?}", v.failed_samples());
    assert_eq!(v.failed_samples().first(), Some(&-f64::MAX));
    assert_eq!(v.failed_samples().last(), Some(&f64::MAX));
}
