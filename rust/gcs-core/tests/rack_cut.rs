//! **A rack cuts a spur gear, natively** (issue #61): the generating-sweep class widened to a
//! prism tool under a translation seen from a rotation — the rack rolling on the blank's pitch
//! circle.  The fixture is one tooth space of a 20-tooth, module-2 gear at a 20° pressure angle:
//! no undercut, so the class's fold and crossing rows hold.  `gear` indexes it round a bored blank
//! into the whole gear, built as one sector patterned.
//!
//! Every number is in the page: the blank a disc extruded 6 mm along the page's normal (`depth:`
//! runs from −6 to 0), the rack tooth a trapezoid extruded past both of its faces, −8 to 2 (its
//! caps clear of the blank), the blank turning about the page's normal through `o`
//! (`o coincident turn.axis; turn.axis parallel(sense: same) std.front.normal; fix(ratio == 1, advance == 0mm) turn`).  What is removed is checked against
//! arithmetic (`space_area`), not a second kernel.

use gcs_core::solid::admission::{admit_body, Error, Options};

use crate::common::build;
use std::f64::consts::{PI, TAU};

/// Pitch radius 20, module 2: addendum circle 22, the rack's tip `m` below the pitch line (the
/// root circle 18), its tooth `π m / 2` thick at the pitch line, flanks 20° from the radius.
/// The tip stays inside the line of action, which ends `r sin² α` = 2.34 below the pitch line:
/// a flank reaching deeper generates the involute's folded branch below the base circle, which the
/// tip's corners trim away (`a_pinion_a_full_depth_rack_undercuts_is_cut_with_its_fillets`).  The
/// rack rolls on the pitch circle: `2π · 20` mm of slide a turn of the blank.
pub const SPACE: &str = "\
unit mm
use std
use std.solids (cut, union)
in std.front {
o := point
fix((0, 0)) o
c := circle(center: o) hint(r: 22)
radius(22mm) c
disc := face(c)
blank := solid(std.solids.Prism(disc, from: -6mm, to: 0))

s0 := point hint((20, 0))
s1 := point hint((20, 10))
fix((20, 0)) s0
fix((20, 10)) s1
slide := line(s0, s1)

t0 := point hint((18, -0.84))
t1 := point hint((18, 0.84))
t2 := point hint((24, 3.03))
t3 := point hint((24, -3.03))
fix((18, -0.842856)) t0
fix((18, 0.842856)) t1
fix((24, 3.026666)) t2
fix((24, -3.026666)) t3
}
tooth := face(t0, t1, t2, t3, -> close)
construction rack_tooth := solid(std.solids.Prism(tooth, from: -8mm, to: 2mm))

turn := frame
o coincident turn.axis; turn.axis parallel(sense: same) std.front.normal; fix(ratio == 1, advance == 0mm) turn
rack := frame
slide coincident(sense: same) rack.axis; fix(ratio == 0, advance == 2 * pi * 20mm) rack
construction space := solid({ p | some t in (-60deg, 60deg): p in rack_tooth at(under: rack, seen_from: turn) t })
gear := solid(blank)
space cut gear
";

fn admit(src: &str) -> Result<gcs_core::solid::admission::Admission, Error> {
    let mut e = build(src);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    admit_body(&e.sketch, gear, &Options::default())
}

/// What the document `src`'s `gear` loses to its cut: the blank's disc less the exact solid's volume.
fn removed(src: &str) -> f64 {
    use gcs_core::brep::{export, sweep::Say};
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let mut e = build(src);
    gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    let gear = e.map.ent_named("gear").unwrap().i();
    let exact = export::exact(&e.sketch, gear, None, None, &say).unwrap_or_else(|r| panic!("{}", r.message));
    PI * 22. * 22. * 6. - gcs_core::brep::props::volume(&exact.solid)
}

/// **The rack's sweep is in the class.**  A prism tool (its sides extruded lines), a translation
/// seen from a rotation, clear of the blank at both ends of the roll, each tool point touching
/// once, no fold, no crossing: admitted, with contacts in the blank.
#[test]
fn a_racks_sweep_is_admitted() {
    let admission = match admit(SPACE) {
        Ok(a) => a,
        Err(e) => panic!("refused: {e}"),
    };
    let sweep = &admission.sweeps()[0];
    assert!(sweep.contacts > 100, "only {} contacts in the blank", sweep.contacts);
    assert!(sweep.least_area_factor > 1e-3);
}

/// A rack tooth no longer than the blank is thick has a cap in it, and the generating class cuts
/// with a prism's sides only (T1); the planar subtraction class (#606) splits the blank at the cap
/// instead (Q2) — the slab the tooth misses keeps all of the blank, the one it spans is cut by the
/// same space — so the gear is the space taken out of 5 mm of the blank's 6.
#[test]
fn a_rack_with_a_cap_in_the_blank_cuts_the_slab_it_spans() {
    use gcs_core::brep::{export, sweep::Say};
    let src = SPACE.replace("solid(std.solids.Prism(tooth, from: -8mm, to: 2mm))", "solid(std.solids.Prism(tooth, from: -5mm, to: 2mm))");
    let admission = admit(&src).unwrap_or_else(|e| panic!("{e}"));
    let [sweep] = admission.sweeps() else { panic!("one sweep") };
    let gcs_core::solid::admission::Class::Subtraction(found) = &sweep.class else { panic!("{:?}", sweep.class) };
    assert_eq!(found.slabs.len(), 1, "the slab the tooth misses has no region");
    let mut e = build(&src);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let exact = export::exact(&e.sketch, gear, None, None, &say).unwrap_or_else(|r| panic!("{}", r.message));
    let removed = PI * 22. * 22. * 6. - gcs_core::brep::props::volume(&exact.solid);
    let want = 5. * space_area(&TOOTH, 400, 4000);
    assert!((removed - want).abs() < 0.03, "removed {removed:.5} mm³, the space being {want:.5}");
    export::stl(&e.sketch, gear, &exact, None, &say).unwrap_or_else(|r| panic!("the STL refused at {:?}: {}", r.stage, r.message));
}

/// The rack's tooth, clockwise: its tip a module below the pitch line, its flanks 20° from the radius.
pub(crate) const TOOTH: [(f64, f64); 4] = [(18., -0.842856), (18., 0.842856), (24., 3.026666), (24., -3.026666)];

/// The tooth space's area by arithmetic (`rack_space`), cut by `tooth` rolled over ±60° on the
/// pitch circle of 20, between the root and addendum circles.
pub(crate) fn space_area(tooth: &[(f64, f64)], radii: usize, rolls: usize) -> f64 {
    rack_space(tooth, 20., [18., 22.], [-PI / 3., PI / 3.], radii, rolls)
}

/// The area a rack tooth (a convex polygon, clockwise in the rack's plane, the blank's centre on the
/// plane's `x` axis) removes from the annulus `[inner, outer]` about the blank's centre as it rolls
/// over `roll` on a pitch circle of `pitch`, by arithmetic: at each radius the circle meets the
/// moved tooth in one arc at each roll (each edge's half-plane holds an arc of the circle, in closed
/// form, and they meet in one), and the space at that radius runs from the least start to the
/// greatest end over the roll, each extreme read again finely about the roll that gave it, so the
/// roll's sampling errs at second order. Integrated over the radius by midpoints.
pub(crate) fn rack_space(tooth: &[(f64, f64)], pitch: f64, [inner, outer]: [f64; 2], [t0, t1]: [f64; 2], radii: usize,
    rolls: usize) -> f64 {
    let n = tooth.len() as f64;
    let (gx, gy) = (tooth.iter().map(|p| p.0).sum::<f64>() / n, tooth.iter().map(|p| p.1).sum::<f64>() / n);
    let wrap = |a: f64| (a + PI).rem_euclid(TAU) - PI;
    // at a roll, what of each edge does not depend on the radius: its half-plane's distance from the
    // blank's centre and its normal's angle, about the tooth's direction from the centre
    let roll = |t: f64| -> (f64, f64, Vec<(f64, f64)>) {
        let t = t.clamp(t0, t1);
        let (cx, cy) = (0., -pitch * t);
        let reference = (gy - cy).atan2(gx - cx);
        let edges = (0..tooth.len()).map(|i| {
            let ((ax, ay), (bx, by)) = (tooth[i], tooth[(i + 1) % tooth.len()]);
            let (nx, ny) = (-(by - ay), bx - ax);
            ((nx * (ax - cx) + ny * (ay - cy)) / nx.hypot(ny), wrap(ny.atan2(nx) + PI - reference))
        }).collect();
        (t, reference, edges)
    };
    // the arc of circle `r` about the blank's centre inside the tooth at a roll, in the blank's angles
    let arc = |r: f64, (t, reference, edges): &(f64, f64, Vec<(f64, f64)>)| -> Option<(f64, f64)> {
        let (mut lo, mut hi) = (-PI, PI);
        for &(d, c) in edges {
            let k = d / r;
            if k >= 1. { continue }
            if k <= -1. { return None }
            let w = PI - k.acos();
            (lo, hi) = (lo.max(c - w), hi.min(c + w));
            if lo >= hi { return None }
        }
        Some((reference + lo - t, reference + hi - t))
    };
    let step = (t1 - t0) / rolls as f64;
    let at: Vec<(f64, f64, Vec<(f64, f64)>)> = (0..=rolls).map(|j| roll(t0 + step * j as f64)).collect();
    (0..radii).map(|i| {
        let r = inner + (outer - inner) * (i as f64 + 0.5) / radii as f64;
        let coarse: Vec<Option<(f64, f64)>> = at.iter().map(|x| arc(r, x)).collect();
        // the greatest of `key` over the roll: the coarse samples' best, read again finely beside it
        let best = |key: &dyn Fn((f64, f64)) -> f64| -> Option<f64> {
            let j = (0..=rolls).filter(|&j| coarse[j].is_some())
                .max_by(|&a, &b| key(coarse[a].unwrap()).total_cmp(&key(coarse[b].unwrap())))?;
            let t = t0 + step * j as f64;
            (0..=400).filter_map(|k| arc(r, &roll(t - step + 2. * step * k as f64 / 400.))).map(key).max_by(f64::total_cmp)
        };
        match (best(&|(a, _)| -a), best(&|(_, b)| b)) {
            (Some(lo), Some(hi)) if hi > -lo => (hi + lo) * r * (outer - inner) / radii as f64,
            _ => 0.,
        }
    }).sum()
}

/// The same gear drawn in each of the frame's planes, its blank turned about the world's y, z and
/// x (#527): the sweep's road asks the blank its meridian towards x, which about a line along x
/// names no half-plane, and the one read is the line's own. A line a
/// solve leaves off x by its noise is the kernel's own test
/// (`planar::a_meridian_towards_its_own_line_is_read_in_the_lines_half_plane`).
#[test]
fn a_blank_turned_about_any_axis_is_cut() {
    let turned = |plane: &str, section: &str, [a, b]: [(f64, f64); 2], corners: [(f64, f64); 4]| {
        let points: String = corners.iter().enumerate()
            .map(|(k, (u, v))| format!("b{k} := point hint(({u}, {v}))\nfix(({u}, {v})) b{k}\n")).collect();
        let blank = format!("in {section} {{\n{points}x0 := point hint(({}, {}))\nx1 := point hint(({}, {}))\nfix(({}, {})) x0\n\
            fix(({}, {})) x1\nabout := line(x0, x1)\nsec := face(b0, b1, b2, b3, -> close)\n}}\n\
            blank := solid(std.solids.Revolution(sec, about: about))\n", a.0, a.1, b.0, b.1, a.0, a.1, b.0, b.1);
        let src = SPACE.replace("std.front", plane)
            .replace("blank := solid(std.solids.Prism(disc, from: -6mm, to: 0))\n", "")
            .replace("tooth := face", &format!("{blank}tooth := face"));
        assert!(src.contains("Revolution") && !src.contains("disc, from"));
        removed(&src)
    };
    let along_u = |lo: f64, hi: f64| [(lo, 0.), (hi, 0.), (hi, 22.), (lo, 22.)];
    let want = 6. * space_area(&TOOTH, 400, 4000);
    for (axis, got) in [
        ("x", turned("std.side", "std.top", [(-6., 0.), (0., 0.)], along_u(-6., 0.))),
        ("y", turned("std.front", "std.side", [(6., 0.), (0., 0.)], along_u(0., 6.))),
        ("z", turned("std.top", "std.front", [(0., -6.), (0., 0.)], [(0., -6.), (22., -6.), (22., 0.), (0., 0.)])),
    ] {
        assert!((got - want).abs() < 0.03, "about {axis}: removed {got:.5} mm³, the space being {want:.5}");
    }
}

/// **The rack's tooth space is built exactly** by this kernel: the prism sectioned along its
/// extrusion (each station the profile itself), the sheet traced and fitted, the blank split by
/// it.  One sweep, so the body is built whole.  What it removes is the space's area by
/// arithmetic times the blank's thickness, within what the gross fit allows; and its STL is
/// written only where the material field agrees with it.
#[test]
fn a_racks_tooth_space_is_built() {
    use gcs_core::brep::{export, sweep::Say};
    let mut e = build(SPACE);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|l: &str| eprintln!("{l}"), mark: &|_| {} };
    let exact = match export::exact(&e.sketch, gear, None, None, &say) {
        Ok(x) => x,
        Err(r) => panic!("refused at {:?}: {}", r.stage, r.message),
    };
    assert!(exact.swept && exact.pattern.is_none());
    let removed = PI * 22. * 22. * 6. - gcs_core::brep::props::volume(&exact.solid);
    let want = 6. * space_area(&TOOTH, 400, 4000);
    assert!((removed - want).abs() < 0.03, "removed {removed:.5} mm³, the space being {want:.5}");
    if let Err(r) = export::stl(&e.sketch, gear, &exact, None, &say) {
        panic!("the STL refused at {:?}: {}", r.stage, r.message);
    }
}

/// A fixture written in centimetres: `unit cm`, every bare coordinate and seed a tenth of the
/// millimetre one (a number naming its unit, `6mm`, stands as written; the bore's seed only where
/// there is a bore).
fn in_centimetres(src: &str) -> String {
    [("unit mm","unit cm"),("hint(r: 22)","hint(r: 2.2)"),
        ("fix((20, 0))","fix((2, 0))"),("hint((20, 0))","hint((2, 0))"),
        ("fix((20, 10))","fix((2, 1))"),("hint((20, 10))","hint((2, 1))"),
        ("hint((18, -0.84))","hint((1.8, -0.084))"),("hint((18, 0.84))","hint((1.8, 0.084))"),
        ("hint((24, 3.03))","hint((2.4, 0.303))"),("hint((24, -3.03))","hint((2.4, -0.303))"),
        ("fix((18, -0.842856))","fix((1.8, -0.0842856))"),("fix((18, 0.842856))","fix((1.8, 0.0842856))"),
        ("fix((24, 3.026666))","fix((2.4, 0.3026666))"),("fix((24, -3.026666))","fix((2.4, -0.3026666))")]
        .iter().fold(src.to_string(),|s,(mm,cm)| { assert!(s.contains(mm),"{mm}"); s.replace(mm,cm) })
        .replace("hint(r: 6)","hint(r: 0.6)")
}

/// **A drawing in centimetres cuts the same space and the same gear**: the kernel builds in
/// millimetres while the material field reads the document's units, so every cell it judges, and
/// the sector's side, is asked of the field through `solid::Millimetres` — read in millimetres
/// unconverted, each sample stood ten times farther out than the cell it judges, and the space was
/// refused. One space is built whole (`sector::whole`), twenty as a sector (`premises`,
/// `construct`); the exact solid is in millimetres whatever the document's unit.
#[test]
fn a_rack_cut_in_centimetres_is_built() {
    use gcs_core::brep::{export, sweep::Say};
    let say = Say { stage: &|l: &str| eprintln!("{l}"), mark: &|_| {} };
    for (src,teeth,blank) in [(SPACE.to_string(),1.,PI*22.*22.*6.),(gear(20),20.,PI*(22.*22.-6.*6.)*6.)] {
        let mut e = build(&in_centimetres(&src));
        let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let gear = e.map.ent_named("gear").unwrap().i();
        let exact = match export::exact(&e.sketch, gear, None, None, &say) {
            Ok(x) => x,
            Err(r) => panic!("{teeth} spaces refused at {:?}: {}", r.stage, r.message),
        };
        assert_eq!(exact.pattern.is_some(), teeth > 1., "a sector for the gear, whole for one space");
        let removed = blank - gcs_core::brep::props::volume(&exact.solid);
        let want = teeth * 6. * space_area(&TOOTH, 400, 4000);
        assert!((removed - want).abs() < 0.03 * teeth, "removed {removed:.5} mm³, the spaces being {want:.5}");
    }
}

/// **The rack's sheet is its profile's planar envelope extruded** (issue #70, part 1): the prism
/// under a motion keeping its profile's plane meets every station in the same curve, so the sheet
/// is the planar envelope of the tooth's flanks, tip and tip corners (`generate`, exact) extruded
/// along the prism, not traced.  It agrees with the traced sheet: every contact the trace found in
/// the blank lies on it, with its normal; and the traced fit lies within its gross bar of it.
#[test]
fn the_racks_sheet_is_its_planar_envelope_extruded() {
    use gcs_core::brep::sweep::{self, sheet::feet_near, Say};
    let mut e = build(SPACE);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let admission = admit_body(&e.sketch, gear, &Options::default()).unwrap_or_else(|e| panic!("refused: {e}"));
    let recipe = gcs_core::solid::cad::recipe_static(&e.sketch, gear).unwrap();
    let lines = std::sync::Mutex::new(Vec::<String>::new());
    let say = Say { stage: &|l: &str| { eprintln!("{l}"); lines.lock().unwrap().push(l.to_string()) }, mark: &|_| {} };
    let refused = |r: gcs_core::solid::export::ExportRefusal| -> ! { panic!("refused at {:?}: {}", r.stage, r.message) };
    let prepared = sweep::prepare(&e.sketch, gear, &recipe, &admission, &say).unwrap_or_else(|r| refused(r));
    let built = sweep::sheet(&prepared, 0, None, &say).unwrap_or_else(|r| refused(r));
    assert!(lines.lock().unwrap().iter().any(|l| l.contains("extruded from the envelope")), "the sheet was traced");
    let traced = sweep::traced(&prepared, 0, None, &say).unwrap_or_else(|r| refused(r));
    // the blank in the export's millimetres, the page's normal turned to -y: radius 22 about y, from
    // 0 to 6 along it
    let inside = |p: &[f64; 3]| p[0].hypot(p[2]) < 22. && p[1] > 0. && p[1] < 6.;
    let angle = |a: [f64; 3], b: [f64; 3]| {
        let d = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).abs().min(1.);
        d.acos().to_degrees()
    };
    let (points, normals): (Vec<[f64; 3]>, Vec<[f64; 3]>) = traced.sheet.points.iter().zip(&traced.sheet.normals)
        .chain(traced.sheet.withheld.iter().zip(&traced.sheet.withheld_normals))
        .filter(|(p, _)| inside(p)).map(|(p, n)| (*p, *n)).unzip();
    assert!(points.len() > 500, "only {} traced contacts in the blank", points.len());
    let feet = feet_near(&built.face, &points, &vec![[f64::NAN; 2]; points.len()], 0.);
    let (mut gap, mut turn) = (0f64, 0f64);
    for (foot, n) in feet.iter().zip(&normals) {
        let (m, d) = foot.expect("a foot on the sheet");
        (gap, turn) = (gap.max(d), turn.max(angle(m, *n)));
    }
    eprintln!("{} traced contacts within {gap:.2e} mm of the envelope's sheet, normals within {turn:.2e} degrees", points.len());
    // within the sheet's own interpolation of its curve, which is all that stands between them
    assert!(built.error < 1e-4, "the envelope's sheet is {:.2e} mm off its curve", built.error);
    assert!(gap <= built.error + 1e-7 && turn < 1e-2,
            "the traced contacts lie {gap:.2e} mm and {turn:.2e} degrees off the envelope's sheet");
    // the envelope's sheet's nodes in the blank against the traced fit
    let nodes: Vec<[f64; 3]> = built.sheet.points.iter().copied().filter(|p| inside(p)).collect();
    let back = feet_near(&traced.face, &nodes, &vec![[f64::NAN; 2]; nodes.len()], 0.);
    let off = back.iter().map(|f| f.expect("a foot on the traced sheet").1).fold(0., f64::max);
    eprintln!("the envelope's sheet's {} nodes in the blank within {off:.2e} mm of the traced fit (its error {:.2e})", nodes.len(),
        traced.error);
    // held only to the gross bar without a tolerance (0.25 mm): between its withheld contacts the
    // traced fit wanders further than at them
    assert!(off < 0.25, "the traced fit leaves the envelope's sheet by {off:.2e} mm");
}

/// The whole gear: a bore of radius 6 through the blank (a sector's sides meet on the axis, so a
/// blank reaching it is built whole), and the tooth space indexed round the axis `teeth` times.
pub fn gear(teeth: usize) -> String {
    SPACE.replace("space cut gear\n", &format!("\
use std
use std.solids
in std.front {{
bore_c := circle(center: o) hint(r: 6)
radius(6mm) bore_c
construction bore := solid(std.solids.Prism(face(bore_c), from: -8mm, to: 2mm))
bore cut gear
repeat {teeth} as i {{
  construction indexed := space at(under: turn) i * 360deg / {teeth}
  indexed cut gear
}}
}}
"))
}

/// **A rack cuts the whole gear**: the space indexed round the axis, built as one sector and
/// patterned.  Twenty spaces remove twenty times what one does, and the mesh agrees with the
/// field.
#[test]
fn a_rack_cuts_a_whole_gear() {
    use gcs_core::brep::{export, sweep::Say};
    let mut e = build(&gear(20));
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|l: &str| eprintln!("{l}"), mark: &|_| {} };
    let exact = match export::exact(&e.sketch, gear, None, None, &say) {
        Ok(x) => x,
        Err(r) => panic!("refused at {:?}: {}", r.stage, r.message),
    };
    assert!(exact.pattern.is_some(), "built whole");
    let removed = PI * (22. * 22. - 6. * 6.) * 6. - gcs_core::brep::props::volume(&exact.solid);
    let want = 20. * 6. * space_area(&TOOTH, 400, 4000);
    eprintln!("removed {removed:.5} mm³, the spaces being {want:.5}");
    assert!((removed - want).abs() < 0.6, "removed {removed:.5} mm³, the spaces being {want:.5}");
    if let Err(r) = export::step(&exact, "gear", None, &say) {
        panic!("the STEP refused at {:?}: {}", r.stage, r.message);
    }
    if let Err(r) = export::stl(&e.sketch, gear, &exact, None, &say) {
        panic!("the STL refused at {:?}: {}", r.stage, r.message);
    }
}


/// Held to 10 µm the sheet is refined until its fit passes within half of it of every withheld
/// contact, and the gear is built and agrees with the field the same way.
#[test]
fn a_rack_cut_gear_is_held_to_a_tolerance() {
    use gcs_core::brep::{export, sweep::Say};
    use gcs_core::solid::export::Tolerance;
    let mut e = build(&gear(20));
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let held = Some(Tolerance { millimetres: 0.01 });
    let exact = export::exact(&e.sketch, gear, None, held, &say)
        .unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    assert!(exact.pattern.is_some(), "built whole");
    let removed = PI * (22. * 22. - 6. * 6.) * 6. - gcs_core::brep::props::volume(&exact.solid);
    let want = 20. * 6. * space_area(&TOOTH, 400, 4000);
    assert!((removed - want).abs() < 0.6, "removed {removed:.5} mm³, the spaces being {want:.5}");
    export::stl(&e.sketch, gear, &exact, held, &say)
        .unwrap_or_else(|r| panic!("the STL refused at {:?}: {}", r.stage, r.message));
}

/// **`generation/rack_cut_gear.sv`**: the same gear written from its teeth, module and pressure angle, the
/// rack's tooth placed by dimensions from the blank's centre: it solves to the fixture's numbers
/// (written there to six places) and is admitted, one sweep placed twenty times; the involute it
/// draws in the plane from the same motion is the base circle's.
#[test]
fn the_rack_cut_gear_example_is_admitted() {
    let src = include_str!("../../examples/generation/rack_cut_gear.sv");
    let mut e = build(src);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let at = |name: &str| {
        let (x, y) = e.sketch.point_xy(e.map.ent_named(name).unwrap().i());
        [x, y]
    };
    let tan = 20f64.to_radians().tan();
    for (name, want) in [("t0", [18., -(PI / 2. - 2. * tan)]), ("t2", [24., PI / 2. + 4. * tan])] {
        let got = at(name);
        assert!((got[0] - want[0]).abs() < 1e-6 && (got[1] - want[1]).abs() < 1e-6, "{name} at {got:?}");
    }
    let gear = e.map.ent_named("gear").unwrap().i();
    let admission = admit_body(&e.sketch, gear, &Options::default()).unwrap_or_else(|e| panic!("refused: {e}"));
    assert_eq!(admission.sweeps().len(), 1);
    // the planar envelope of the rack's flank, drawn beside the solid, is the base circle's
    // involute: its normal at every roll is tangent to that circle
    let (involute, rb) = (e.map.ent_named("involute").unwrap().i(), 20. * 20f64.to_radians().cos());
    for k in 0..=8 {
        let t = -20. + 5. * k as f64;
        let (p, (a, b)) = (e.sketch.curve_point(involute, t),
                           (e.sketch.curve_point(involute, t - 1e-4), e.sketch.curve_point(involute, t + 1e-4)));
        let (tx, ty) = (b.0 - a.0, b.1 - a.1);
        let off = (p.0 * tx + p.1 * ty).abs() / tx.hypot(ty);
        assert!((off - rb).abs() < 1e-6, "at roll {t} the involute's normal is {off} from the centre, not {rb}");
    }
}


/// **One tool, however it is written** (#606, #721 F1b): the tooth united with itself is the tooth.
/// Read from its B-rep, it is the one prism the tooth alone is, and the generating class cuts both
/// by their sheets (once T1 refused the union, and the planar subtraction class cut it as the
/// region its section sweeps).  What the two remove agrees to the fits'.
#[test]
fn the_tooth_united_with_itself_cuts_as_the_tooth_does() {
    let space = "construction space := solid({ p | some t in (-60deg, 60deg): p in rack_tooth \
                 at(under: rack, seen_from: turn) t })";
    assert!(SPACE.contains(space));
    let twin = SPACE.replace(space, "construction twin := solid(rack_tooth)\n\
        construction both := solid(rack_tooth)\ntwin union both\n\
        construction space := solid({ p | some t in (-60deg, 60deg): p in both \
        at(under: rack, seen_from: turn) t })");
    let (sheet, region) = (removed(SPACE), removed(&twin));
    assert!((sheet - region).abs() < 1e-5 * sheet, "the sheet removes {sheet:.6} mm³, the region {region:.6}");
}

/// **A placed tooth is cut as the tooth is** (#684 AC): the tooth placed a quarter turn of the roll
/// along the rack and rolled a quarter turn earlier cuts the same space turned a quarter turn round
/// the blank. Its cutter is the tooth's profile carried by the placement (`Cutter::prism` follows
/// the recipe's `placed` node to the prism), so the generating class's sheet is its planar envelope
/// extruded as the tooth's is, and what the two remove agrees to the fits'.
#[test]
fn a_placed_tooth_cuts_as_the_tooth_does() {
    let placed = SPACE.replace("construction space := solid({ p | some t in (-60deg, 60deg): p in \
                                rack_tooth at(under: rack, seen_from: turn) t })",
        "construction next := rack_tooth at(under: rack) 90deg\n\
         construction space := solid({ p | some t in (-150deg, -30deg): p in next \
         at(under: rack, seen_from: turn) t })");
    assert!(placed.contains("p in next at("), "the placed tooth is swept");
    let a = admit(&placed).unwrap_or_else(|r| panic!("{r}"));
    assert!(matches!(a.sweeps()[0].class, gcs_core::solid::admission::Class::Generating), "the generating class");
    let (tooth, next) = (removed(SPACE), removed(&placed));
    assert!((tooth - next).abs() < 1e-5 * tooth, "the tooth removes {tooth:.6} mm³, the placed tooth {next:.6}");
}

/// One tooth space of a helical pinion of `n` teeth, module 0.8 in the normal section, 20° there,
/// cut by its basic rack unshifted (#822): the rack's tooth drawn in its normal section, a plane
/// leaned 25° about the radius, and extruded square to it, along the tooth; the blank a disc 5 mm
/// thick about z, the rack's pitch line along x at the transverse pitch radius `m n / (2 cos β)`.
/// Its tip is the dedendum, 1.25 m inside its pitch line, past the interference depth
/// `R sin² αₜ` at 14 teeth (0.858 mm) and within it at 17 (1.042 mm).
fn helical(n: usize) -> String {
    let beta = 25f64.to_radians();
    format!("\
unit mm
use std
use std.solids (cut)
use std.place (vertical, coords, on_v)
use std.motion (turns, slides)

m := 0.8mm
N := {n}
phi := 20deg
R := m * N / (2 * {cos})
hw := pi * m / 4

in std.front {{
  construction spindle := vertical line(std.origin, hint((0, 10)))
  length(10mm) spindle
}}
across := axis
fix(dir == ({cos}, 0, {sin}), origin == (0, 0, 0)) across
section := plane(u: across, v: std.y)
fix(origin == (0, 0, 0)) section
in section {{
  a := point hint((-1.07mm, R + 1.2mm))
  b := point hint((-0.27mm, R - 1mm))
  c := point hint((0.27mm, R - 1mm))
  d := point hint((1.07mm, R + 1.2mm))
  a coords(du: -hw - 1.5 * m * tan(phi), dv: R + 1.5 * m) section
  b coords(du: -hw + 1.25 * m * tan(phi), dv: R - 1.25 * m) section
  c coords(du: hw - 1.25 * m * tan(phi), dv: R - 1.25 * m) section
  d coords(du: hw + 1.5 * m * tan(phi), dv: R + 1.5 * m) section
  rack_tooth := face(a, b, c, d, -> close)
}}
in std.top {{
  construction rack_line := line(hint((10, R)), hint((0, R)))
  rack_line.p1 coords(du: 10mm, dv: R) std.top
  rack_line.p2 on_v(d: R) std.top
  tip := circle(center: std.top.origin) hint(r: R + m)
  radius(R + m) tip
}}
tooth := solid(std.solids.Prism(rack_tooth, from: -4mm, to: 10mm))
blank_turn := frame
blank_turn turns(1) spindle
rack := frame
rack slides(2 * pi * R) rack_line
gear := solid(std.solids.Prism(face(tip), from: 0mm, to: 5mm))
space := solid({{ p | some t in (-90deg, 90deg): p in tooth at(under: rack, seen_from: blank_turn) t }})
space cut gear
",cos=beta.cos(),sin=-beta.sin())
}

/// **A helical rack's flank reaching past the line of action is said to undercut** (#822): the
/// 14-tooth pinion's flank reaches 1.25 m = 1 mm past the rack's pitch line, past `R sin² αₜ`, and
/// its generated flank folds at the base circle.  E3 refuses it as what it is: which flank, the
/// base circle `R cos αₜ`, how far the flank reaches and how far it may, and how far to shift the
/// rack or how many more teeth to take.  At 17 teeth the same rack is admitted.
#[test]
fn a_helical_racks_undercut_is_said_with_its_numbers() {
    use gcs_core::solid::admission::Condition;
    let (beta, phi, m) = (25f64.to_radians(), 20f64.to_radians(), 0.8);
    let at = (phi.tan() / beta.cos()).atan();
    let pitch = m * 14. / (2. * beta.cos());
    let (base, depth) = (pitch * at.cos(), pitch * at.sin().powi(2));
    let Err(Error::Refused(r)) = admit(&helical(14)) else { panic!("the 14-tooth pinion is refused") };
    assert_eq!(r.condition, Condition::Fold, "{r}");
    let said = format!("undercuts the gear below its base circle (r = {base:.3} mm): it reaches 1.000 mm past the \
        rack's pitch line, where {depth:.3} mm is the most");
    assert!(r.message.contains(&said), "{r}");
    assert!(r.message.contains(&format!("({:.2}° across the gear's axis)", at.to_degrees())), "{r}");
    assert!(r.message.contains(&format!("Shift the rack out {:.3} mm or more, take {:.3} times as many teeth", 1. - depth,
        1. / depth)), "{r}");
    assert!(r.message.contains("the flank `tooth.close"), "{r}");
    assert!(r.message.ends_with("of the pitch line. Its generated flank folds"), "{r}");
    // the witness on the base circle
    let w = r.witness.expect("a witness");
    assert!((w[0].hypot(w[1]) - base).abs() < 0.02, "{w:?} at radius {}, the base circle {base}", w[0].hypot(w[1]));
    // 17 teeth reach no deeper than the line of action's end
    admit(&helical(17)).unwrap_or_else(|r| panic!("the 17-tooth pinion: {r}"));
}

/// **A pinion the rack undercuts is cut as the rack cuts it** (#70, item 5): `rack_cut_gear.sv` with
/// ten teeth and a full-depth rack, its tip 1.25 modules inside the pitch line where the line of
/// action ends 0.58 modules inside it (`rp sin² α`), so the flank's envelope folds and the rack's tip
/// corners cut into the involute above its base circle. What the ten spaces remove is their area by
/// arithmetic (`rack_space`) times the width; and the fillet each leaves is the tip corner's trochoid:
/// a hundredth of a millimetre either side of it, wherever it bounds the material, the solid and the
/// material field agree. It is undercut: the trochoid's widest place, where the tooth is thinnest,
/// is met below the base circle and is wider than the space is at the base circle's radius.
#[test]
fn a_pinion_a_full_depth_rack_undercuts_is_cut_with_its_fillets() {
    use gcs_core::brep::{export, query::{Located, Place}, sweep::Say};
    let src = include_str!("../../examples/generation/rack_cut_gear.sv")
        .replace("N := 20 ", "N := 10 ").replace("distance(rp - m, along: u)", "distance(rp - 1.25 * m, along: u)")
        .replace("hw - m * tan(alpha)", "hw - 1.25 * m * tan(alpha)");
    assert_eq!(src.matches("1.25 * m").count(), 4, "both tip corners at full depth");
    let mut e = build(&src);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|l: &str| eprintln!("{l}"), mark: &|_| {} };
    let exact = export::exact(&e.sketch, gear, None, None, &say).unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    let tan = 20f64.to_radians().tan();
    let (tip, half) = (10. - 2.5, PI / 2. - 2.5 * tan);
    let tooth = [(tip, -half), (tip, half), (14., PI / 2. + 4. * tan), (14., -(PI / 2. + 4. * tan))];
    let removed = PI * (12. * 12. - 6. * 6.) * 6. - gcs_core::brep::props::volume(&exact.solid);
    let want = 10. * 6. * rack_space(&tooth, 10., [tip, 12.], [-PI / 2., PI / 2.], 400, 4000);
    assert!((removed - want).abs() < 0.3, "removed {removed:.5} mm³, the spaces being {want:.5}");

    // the tip corner's path seen from the blank, and the way square to it (the front view is the
    // world's x and z, the blank from 0 to 6 along y)
    let corner = |t: f64| { let (s, c) = t.sin_cos(); let y = half + 10. * t; [tip * c + y * s, y * c - tip * s] };
    let field = gcs_core::solid::MaterialField::read(&e.sketch, gear, 1e-10).unwrap();
    let solid = Located::new(&exact.solid, 1e-7);
    let (mut bounding, mut widest) = (0, (0_f64, 0_f64));
    for k in -400..=400 {
        let t = k as f64 * 0.002;
        let (p, a, b) = (corner(t), corner(t - 1e-5), corner(t + 1e-5));
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let n = [-dy / dx.hypot(dy), dx / dx.hypot(dy)];
        let beside = [-0.01, 0.01].map(|d| [p[0] + d * n[0], 3., p[1] + d * n[1]]);
        let inside = beside.map(|q| field.side(q) < 0.);
        if inside[0] == inside[1] { continue }
        bounding += 1;
        for (q, held) in beside.into_iter().zip(inside) {
            assert_eq!(solid.solid_place(q) == Place::In, held, "at {q:?}, the field says {held}");
        }
        let (r, angle) = (p[0].hypot(p[1]), p[1].atan2(p[0]).abs());
        if angle > widest.1 { widest = (r, angle); }
    }
    let base = 10. * 20f64.to_radians().cos();
    assert!(bounding > 40, "the trochoid bounds the material at {bounding} of its places");
    let at_base = (0..4000).map(|k| k as f64 * 1e-4).find(|a| field.side([base * a.cos(), 3., base * a.sin()]) < 0.).unwrap();
    assert!(widest.0 < base && widest.1 > at_base + 1e-3, "undercut: {:.4} rad at {:.3}, {at_base:.4} at the base circle", widest.1, widest.0);
}

/// The rack-cut space with a disc of radius 20 and a flank of two lines, 20° to radius 21 and 5°
/// beyond, so that only the outer line reaches what of the blank stands past 21.4; `thin` draws a
/// solid 0.2 mm thick there, `rim`, between two of the nine heights the blank was once asked at.
fn thin_rimmed(thin: &str) -> String {
    let flank = "t2 := point hint((21, 1.93))
t3 := point hint((24, 2.2))
t4 := point hint((24, -2.2))
t5 := point hint((21, -1.93))
fix((18, -0.842856)) t0
fix((18, 0.842856)) t1
fix((21, 1.934766)) t2
fix((24, 2.197232)) t3
fix((24, -2.197232)) t4
fix((21, -1.934766)) t5
}
tooth := face(t0, t1, t2, t3, t4, t5, -> close)";
    let between = |from: &str, to: &str| {
        let a = SPACE.find(from).unwrap();
        SPACE[a..a + SPACE[a..].find(to).unwrap() + to.len()].to_string()
    };
    SPACE.replace("radius(22mm) c\n", "radius(20mm) c\n")
        .replace(&between("blank := solid(", "to: 0))\n"), &format!("body := solid(std.solids.Prism(disc, from: -6mm, to: 0))
c2 := circle(center: o) hint(r: 21.6)
radius(21.6mm) c2
outer := face(c2)
rim := solid(std.solids.Prism(outer, from: -2.25mm, to: -2.05mm))
{thin}blank := solid({{ p | p in body or p in rim }})
"))
        .replace(&between("t2 := point", "tooth := face(t0, t1, t2, t3, -> close)"), flank)
}

/// `src`'s `gear`, exact, or why not, beside the field it is judged by.
fn exact_and_field(src: &str) -> (Result<gcs_core::brep::Brep, String>, gcs_core::solid::MaterialField) {
    use gcs_core::brep::{export, sweep::Say};
    let mut e = build(src);
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let gear = e.map.ent_named("gear").unwrap().i();
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    (export::exact(&e.sketch, gear, None, None, &say).map(|x| x.solid).map_err(|r| r.message),
        gcs_core::solid::MaterialField::read(&e.sketch, gear, 1e-10).unwrap())
}

/// **A flange thinner than any spacing of heights is cut with the disc it stands on** (#699): its
/// solid is the field's all round the rim, where the sheet once ended inside the flange and the cut
/// was refused.
#[test]
fn a_flange_thinner_than_the_heights_a_flank_was_asked_at_is_cut() {
    use gcs_core::brep::query::{Located, Place};
    let (exact, field) = exact_and_field(&thin_rimmed(""));
    let exact = exact.unwrap_or_else(|why| panic!("{why}"));
    let solid = Located::new(&exact, 1e-7);
    let (mut held, mut cut) = (0, 0);
    for k in -200..=200 {
        let a = k as f64 * 0.02 / 21.5;
        // (the front view is the world's x and z, its normal against y)
        let q = [21.5 * a.cos(), 2.15, 21.5 * a.sin()];
        let value = field.side(q);
        if value.abs() < 1e-3 { continue }
        assert_eq!(solid.solid_place(q) == Place::In, value < 0., "{a:.4} rad round the flange the field reads {value:.4}");
        if value < 0. { held += 1 } else { cut += 1 }
    }
    assert!(held > 100 && cut > 100, "{held} places of the flange kept and {cut} cut");
}

/// **A thin hoop standing clear of the disc is not left whole without a word** (#699).  On one
/// spoke across from the cut, it came out whole, written to STEP with nothing said, where the rack
/// takes a gap from it.  The sheet parts it now, and the space is two pieces, the disc's and the
/// hoop's, which the split's contract refuses by name (one removed cell a placement).
#[test]
fn a_hoop_thinner_than_the_heights_a_flank_was_asked_at_is_not_left_whole() {
    let (exact, field) = exact_and_field(&thin_rimmed("c4 := circle(center: o) hint(r: 21.4)
radius(21.4mm) c4
inner := face(c4)
hole := solid(std.solids.Prism(inner, from: -3mm, to: -1mm))
hole cut rim
q0 := point
q1 := point
q2 := point
q3 := point
fix((-21.45mm, -1mm)) q0
fix((-19mm, -1mm)) q1
fix((-19mm, 1mm)) q2
fix((-21.45mm, 1mm)) q3
arm := face(q0, q1, q2, q3, -> close)
spoke := solid(std.solids.Prism(arm, from: -2.25mm, to: -2.05mm))
").replace("p in body or p in rim", "p in body or p in spoke or p in rim"));
    // the hoop is cut at the space's middle and stands a radian round from it
    assert!(field.side([21.5, 2.15, 0.]) > 0.1 && field.side([21.5 * 1f64.cos(), 2.15, 21.5 * 1f64.sin()]) < 0.);
    let why = exact.err().expect("two removed cells are refused");
    assert!(why.contains("removed 2 cells for 1 placements"), "{why}");
}
