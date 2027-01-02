//! **A solid that has only moved is the solid it was** (#412): each moving part of the V-twin is
//! drawn in its own frame and is rigid in it, so stood at another crank angle it is the same
//! evaluation under a new placement — never built again — and that placement stands it exactly
//! where a fresh evaluation would.
use std::rc::Rc;

use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;
use gcs_core::solid::{ApproximationPolicy, EvaluatedSolid, LocalPoint};
use gcs_core::{examples, follow, overview, solve};

/// The V-twin as written, and solved.
fn vtwin() -> (Elaborated, Sketch) {
    let e = crate::common::read(examples::source("vtwin").unwrap());
    let mut sk = e.sketch.clone();
    let r = solve::solve(&mut sk, Default::default());
    assert!(r.success, "{}", r.message);
    (e, sk)
}

/// The index of what the V-twin calls `name`.
fn named(e: &Elaborated, name: &str) -> usize {
    e.map.ent_named(name).unwrap_or_else(|| panic!("{name}")).i()
}

/// Each object's evaluation, as the box asks for it.
fn evaluated(sk: &Sketch) -> Vec<(usize, Rc<EvaluatedSolid>)> {
    overview::objects(sk).into_iter().map(|i| {
        let s = sk.evaluated_solid(i, ApproximationPolicy::Mesh)
            .unwrap_or_else(|e| panic!("{}: {e}", sk.solid_name(i)));
        (i, s)
    }).collect()
}

/// Solid `i` evaluated afresh where `sk` stands, nothing remembered.
fn fresh(sk: &Sketch, i: usize) -> Rc<EvaluatedSolid> {
    let copy = sk.clone();
    copy.caches.clear();
    copy.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|k| a[k] - b[k])
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// How far `p` is from the triangle `t` (Ericson's closest point, by regions).
fn to_triangle(p: [f64; 3], t: [[f64; 3]; 3]) -> f64 {
    let [a, b, c] = t;
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    let at = |s: f64, u: f64| -> f64 {
        norm(sub(p, std::array::from_fn(|k| a[k] + s * ab[k] + u * ac[k])))
    };
    if d1 <= 0.0 && d2 <= 0.0 { return norm(ap); }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 { return norm(bp); }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { return at(d1 / (d1 - d3), 0.0); }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 { return norm(cp); }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { return at(0.0, d2 / (d2 - d6)); }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return norm(sub(p, std::array::from_fn(|k| b[k] + w * (c[k] - b[k]))));
    }
    let den = 1.0 / (va + vb + vc);
    at(vb * den, vc * den)
}

/// The moved solid is the fresh one: the same volume, faces, bounds and round features, and its
/// boundary on the fresh one's, each within the two meshes' sag.
fn agrees(name: &str, moved: &EvaluatedSolid, fresh: &EvaluatedSolid) {
    let sag = moved.sagitta() + fresh.sagitta();
    let (vm, vf) = (moved.volume(), fresh.volume());
    assert!((vm - vf).abs() <= 1e-6 * vf.abs(), "{name}: volume {vm} != {vf}");
    assert_eq!(moved.surviving_faces(), fresh.surviving_faces(), "{name}");
    let (bm, bf) = (moved.world_bounds(), fresh.world_bounds());
    for k in 0..3 {
        let off = (bm.lo[k] - bf.lo[k]).abs().max((bm.hi[k] - bf.hi[k]).abs());
        assert!(off <= sag + 1e-9, "{name}: bounds {bm:?} != {bf:?}");
    }
    let (rm, rf) = (moved.round_features(), fresh.round_features());
    assert_eq!(rm.len(), rf.len(), "{name}");
    for (a, b) in rm.iter().zip(rf) {
        let (ca, cb) = (moved.to_world(a.center).0, fresh.to_world(b.center).0);
        assert!(norm(sub(ca, cb)) < 1e-9, "{name}: round feature at {ca:?} != {cb:?}");
        let (na, nb) = (moved.vector_to_world(a.normal), fresh.vector_to_world(b.normal));
        assert!(dot(na, nb) > 1.0 - 1e-12, "{name}: round feature along {na:?} != {nb:?}");
        assert_eq!((a.of.as_str(), a.radius), (b.of.as_str(), b.radius), "{name}");
    }
    let tris: Vec<[[f64; 3]; 3]> = fresh.world_boundary().iter()
        .flat_map(|p| (1..p.pts.len() - 1).map(move |k| [p.pts[0], p.pts[k], p.pts[k + 1]]))
        .collect();
    let pts: Vec<[f64; 3]> = moved.world_boundary().iter().flat_map(|p| p.pts.to_vec()).collect();
    let step = (pts.len() / 150).max(1);
    for &p in pts.iter().step_by(step) {
        let d = tris.iter().map(|&t| to_triangle(p, t)).fold(f64::INFINITY, f64::min);
        assert!(d <= sag + 1e-9, "{name}: a moved boundary point {p:?} is {d} off the fresh one");
    }
}

/// **The gate** (#412): stood at successive crank angles, the disc's, the cylinders' and the
/// pistons' evaluations are the ones built at home, moved — and each moved one is a fresh
/// evaluation where it now stands.  The plate stands still and is the very solid it was.
#[test]
fn the_vtwin_moves_its_parts_rather_than_building_them_again() {
    let (_, home) = vtwin();
    let first = evaluated(&home);
    let name = |i: usize| home.solid_name(i);
    let moving = |i: usize| ["disc", "cyl", "pis"].iter().any(|p| name(i).contains(p));
    assert!(first.iter().filter(|(i, _)| moving(*i)).count() >= 5,
            "{:?}", first.iter().map(|(i, _)| name(*i)).collect::<Vec<_>>());
    assert!(first.iter().any(|(i, _)| name(*i).starts_with("plate")));
    let mut sk = home.clone();
    for t in [40.0, 115.0, 200.0, 290.0] {
        follow::stand(&mut sk, "t", t).expect("stood");
        for (i, was) in &first {
            let now = sk.evaluated_solid(*i, ApproximationPolicy::Mesh).unwrap();
            assert!(now.same_shape(was), "`{}` at {t}: built again", name(*i));
            if moving(*i) {
                assert!(!Rc::ptr_eq(&now, was), "`{}` at {t}: did not move", name(*i));
                agrees(&format!("`{}` at {t}", name(*i)), &now, &fresh(&sk, *i));
            } else {
                assert!(Rc::ptr_eq(&now, was), "`{}` at {t}: the plate stands still", name(*i));
            }
            // asked again where it stands, it is the one answer
            assert!(Rc::ptr_eq(&now, &sk.evaluated_solid(*i, ApproximationPolicy::Mesh).unwrap()));
        }
    }
    // and home again is where it was built
    follow::home(&mut sk);
    for (i, was) in &first {
        assert!(Rc::ptr_eq(&sk.evaluated_solid(*i, ApproximationPolicy::Mesh).unwrap(), was));
    }
}

/// A moved solid's world outputs apply its turn: its mesh in the world is its own mesh placed by
/// its matrix, and an STL of it is where a fresh one's is.
#[test]
fn a_moved_solid_hands_out_the_world_through_its_placement() {
    let (e, home) = vtwin();
    let disc = named(&e, "crank.disc.body");
    let was = home.evaluated_solid(disc, ApproximationPolicy::Mesh).unwrap();
    let mut sk = home.clone();
    follow::stand(&mut sk, "t", 90.0).unwrap();
    let now = sk.evaluated_solid(disc, ApproximationPolicy::Mesh).unwrap();
    assert!(now.same_shape(&was) && !Rc::ptr_eq(&now, &was));
    let r = now.rotation();
    assert!((r[0][0] - 1.0).abs() > 0.5, "a quarter turn: {r:?}");
    let m = now.matrix();
    let world = now.world_mesh();
    let own = now.mesh();
    for (p, w) in own.positions.chunks_exact(3).zip(world.positions.chunks_exact(3)) {
        let placed: [f64; 3] =
            std::array::from_fn(|k| m[k] * p[0] + m[4 + k] * p[1] + m[8 + k] * p[2] + m[12 + k]);
        assert!(norm(sub(placed, [w[0], w[1], w[2]])) < 1e-9);
        let back = now.to_local(now.to_world(LocalPoint([p[0], p[1], p[2]])));
        assert!(norm(sub(back.0, [p[0], p[1], p[2]])) < 1e-9);
    }
    let stl = |s: &EvaluatedSolid| {
        let b = s.stl().unwrap();
        let mut lo = [f64::INFINITY; 3];
        for t in b[84..].chunks_exact(50) {
            for v in 0..3 {
                for k in 0..3 {
                    let at = 12 + 12 * v + 4 * k;
                    lo[k] = lo[k].min(f32::from_le_bytes(t[at..at + 4].try_into().unwrap()) as f64);
                }
            }
        }
        lo
    };
    let (a, b) = (stl(&now), stl(&fresh(&sk, disc)));
    assert!(norm(sub(a, b)) <= 2.0 * now.sagitta() + 1e-4, "{a:?} != {b:?}");
}

/// A solid whose shape changes is built again: the disc's rim made larger is a new evaluation,
/// where the same rim turned with the crank was not.
#[test]
fn a_solid_whose_shape_changes_is_built_again() {
    let (e, mut sk) = vtwin();
    let disc = named(&e, "crank.disc.body");
    let was = sk.evaluated_solid(disc, ApproximationPolicy::Mesh).unwrap();
    let rim = named(&e, "crank.disc.rim");
    sk.params[sk.circles[rim].radius as usize].value += 1.0;
    let now = sk.evaluated_solid(disc, ApproximationPolicy::Mesh).unwrap();
    assert!(!now.same_shape(&was), "a larger rim is a new shape");
    assert!(now.volume() > was.volume());
}

/// **A stand solves only what the parameter reaches** (#498): stood round its crank, the V-twin's
/// plate and the pistons' own numbers, drawn in their frames, are where they stood at home to the
/// bit — not settled again to the solve's precision — so the shape keys the gate reads compare
/// them exactly.
#[test]
fn a_stand_leaves_what_the_crank_does_not_reach_to_the_bit() {
    let (_, home) = vtwin();
    let still = |i: &usize| {
        ["plate.", "bankL.pis.", "bankR.pis."].iter().any(|p| home.params[*i].name.starts_with(p))
    };
    let held: Vec<usize> = (0..home.params.len()).filter(still).collect();
    assert!(held.len() > 400, "{}", held.len());
    let mut sk = home.clone();
    for t in [40.0, 115.0, 200.0, 290.0] {
        follow::stand(&mut sk, "t", t).expect("stood");
        for &i in &held {
            let (was, now) = (home.params[i].value, sk.params[i].value);
            let name = &home.params[i].name;
            assert!(was.to_bits() == now.to_bits(), "`{name}` at {t}: {was} != {now}");
        }
        // and what the crank does reach has moved
        assert!(home.get_x().iter().zip(sk.get_x()).any(|(a, b)| (a - b).abs() > 1.0), "at {t}");
    }
}

/// A part with a dimension that reads the parameter is built again where it is stood: the disc
/// whose radius is `r` is a new shape at each instant, and the peg beside it, which reads nothing
/// that runs, is the very evaluation it was (#498).
#[test]
fn a_solid_whose_dimension_reads_the_parameter_is_built_again_where_stood() {
    let e = crate::common::read("unit mm\nuse std\nuse std.solids\nparam r: Length over (10mm, 20mm)\n\
        in std.front {\n  o := point\n  fix((0, 0)) o\n  \
        rim := circle(center: o) hint(r: 10)\n  radius(r) rim\n  \
        p := point\n  fix((40, 0)) p\n  side := circle(center: p) hint(r: 5)\n  \
        radius(5mm) side\n}\ndisc := solid(std.solids.Prism(face(rim), from: -5mm, to: 0))\n\
        peg := solid(std.solids.Prism(face(side), from: -5mm, to: 0))\n");
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    let (disc, peg) = (named(&e, "disc"), named(&e, "peg"));
    let at = |sk: &Sketch, i: usize| sk.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap();
    let (mut was, pegged) = (at(&sk, disc), at(&sk, peg));
    for r in [10.5, 15.0, 20.0] {
        follow::stand(&mut sk, "r", r).expect("stood");
        let now = at(&sk, disc);
        assert!(!now.same_shape(&was), "the disc at {r} is a new shape");
        let area = std::f64::consts::PI * r * r * 5.0;
        assert!((now.volume() - area).abs() < 0.02 * area, "{} at {r}", now.volume());
        assert!(Rc::ptr_eq(&at(&sk, peg), &pegged), "the peg at {r} stands still");
        was = now;
    }
}

/// A cam — a cylinder about an axis off the centre, a region with no face of its own, whose terms
/// stand in the world — drawn as it is and placed in a frame the parameter `t` turns about the
/// centre, and a peg beside it that stands still.
const CAM: &str = "unit mm\nuse std\nuse std.sets\nuse std.motion (spins)\n\
    param t: Angle over (0deg, 90deg)\n\
    a := point\nfix((10mm, 0mm, 0mm)) a\nb := point\nfix((10mm, 0mm, 10mm)) b\n\
    construction ax := line(a, b)\n\
    cam := solid({q | q in std.sets.Cylinder(ax, r: 5mm)\n  a distance(in: (0mm, 10mm), along: ax) q})\n\
    c := point\nfix((30mm, 0mm, 0mm)) c\nd := point\nfix((30mm, 0mm, 10mm)) d\n\
    construction bx := line(c, d)\n\
    peg := solid({q | q in std.sets.Cylinder(bx, r: 5mm)\n  c distance(in: (0mm, 10mm), along: bx) q})\n\
    turn := frame\nturn spins(1) std.top.origin\nfix(value == t) turn\n\
    cam_at := cam at turn\n\
    claim every t: {\n  cam_at clear(1mm) peg\n}\n";

/// **A placement is its source moved, whatever the source reads** (#412): a solid placed in a
/// frame its parameter turns is keyed by its source as it is stated and the pose it is placed at
/// relative to its reference — the page carried by the placement, for a source with no face — so
/// a source that stands in the world of its own (a region's terms, a sweep's motion) is built once
/// and moved at each instant, where it was built again at every one: the shaft drive's bevel pair,
/// stood at a claim's 37 samples, built each member 37 times, half an hour where it takes seconds.
#[test]
fn a_placed_solid_whose_source_stands_in_the_world_is_moved_where_stood() {
    let e = crate::common::read(CAM);
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    let (cam, peg) = (named(&e, "cam_at"), named(&e, "peg"));
    let at = |sk: &Sketch, i: usize| sk.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap();
    let (was, pegged) = (at(&sk, cam), at(&sk, peg));
    for t in [15.0, 45.0, 90.0] {
        follow::stand(&mut sk, "t", t).expect("stood");
        let now = at(&sk, cam);
        assert!(now.same_shape(&was), "the cam at {t}: built again");
        assert!(!Rc::ptr_eq(&now, &was), "the cam at {t}: did not move");
        agrees(&format!("the cam at {t}"), &now, &fresh(&sk, cam));
        assert!(Rc::ptr_eq(&at(&sk, peg), &pegged), "the peg at {t} stands still");
    }
}

/// **A claim about solids has a window past the start of a whole turn** (#74): the cam comes
/// nearest the peg, 10 apart, where the turn starts, and a window about there reads it.  Turned
/// half as fast it stands on the far side a turn of the parameter on, so past the end of the turn
/// the claim is not judged, and says why.
#[test]
fn a_claims_window_about_the_start_of_a_turn_reads_the_solids_placed_there() {
    let judged = |value: &str| {
        let e = crate::common::read(&CAM.replace("90deg)", "360deg)").replace("value == t", value)
            .replace("every t: {", "every t in (300deg, 420deg): {"));
        let mut sk = e.sketch.clone();
        assert!(solve::solve(&mut sk, Default::default()).success);
        gcs_core::diagnose::judge_solids(&sk).remove(0)
    };
    let v = judged("value == t");
    assert_eq!(v.holds(), Some(true));
    assert!((v.worst().unwrap() - 360.0).abs() < 1e-9, "{:?}", v.worst());
    assert!((v.measured().unwrap() - 10.0).abs() < 0.01, "{:?}", v.measured());
    let half = judged("value == t / 2");
    assert_eq!(half.holds(), None);
    assert_eq!(half.failures().count(), 18, "the samples past 360deg");
    let why = half.failures().next().unwrap().evaluation().unwrap_err();
    assert!(why.contains("does not come round"), "{why}");
}

/// A claim over the parameter reads the cam moved at each sample, and what it measures there is
/// the gap between the two cylinders: the centres' distance less their radii, the cam's centre
/// ten from the axis it turns about and the peg's thirty.
#[test]
fn a_claim_over_a_parameter_measures_the_placed_solid_where_each_sample_stands_it() {
    let e = crate::common::read(CAM);
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    let verdicts = gcs_core::diagnose::judge_solids(&sk);
    assert_eq!(verdicts.len(), 1);
    let v = &verdicts[0];
    assert_eq!(v.samples(), 37);
    for pose in v.poses() {
        let t = pose.parameter().unwrap().to_radians();
        let gap = (10.0 * t.cos() - 30.0).hypot(10.0 * t.sin()) - 10.0;
        let evidence = pose.evaluation().unwrap();
        let interval = evidence.measurement().interval().unwrap();
        assert!(interval.lower() <= gap + 1e-9 && gap - 1e-9 <= interval.upper(),
                "at {t}: {gap} outside {interval:?}");
    }
    assert_eq!(v.worst(), Some(0.0), "nearest where the cam faces the peg");
}

/// A part in a frame that `t` turns and carries along, made of regions: a ball and a cylinder
/// about its own points and line, a half-space's cut, a drawn face between two ordinates and a
/// face carried up a screw — `keep` with no face of its own, and `post` with one, its edges
/// rounded — beside `odd`, whose ball stays where it stands while its cylinder turns.
const REGIONS: &str = "unit mm\nuse std\nuse std.sets\nuse std.solids (cut, union)\n\
    use std.motion (screws)\nuse std.place (coords, seats)\nuse std.shapes\n\
    param t: Angle over (0deg, 90deg)\n\
    component Part() \
        gives (a: point) {\n  in std.top {\n    a := point hint((3, 1))\n    a coords(du: 3mm, dv: 1mm) std.top\n    \
    b := point hint((9, 1))\n    b coords(du: 9mm, dv: 1mm) std.top\n    \
    construction ab := line(a, b)\n    \
    m := std.shapes.CenteredRectangle(std.top.origin, w: 8mm, h: 6mm)\n  }\n  \
    bead := solid({q | q distance(<= 2mm) a})\n  \
    rod := solid({q | q in std.sets.Cylinder(ab, r: 1mm)\n    a distance(in: (0mm, 6mm), along: ab) q})\n  \
    post := solid(std.solids.Prism(face(m.loop), from: -4mm, to: 0mm))\n  \
    rod union post\n}\n\
    in std.top {\n  hub := point\n  hub coincident std.top.origin\n  d := point hint((10, 0))\n  \
    east := line(hub, d)\n  length(10mm) east\n  east angle(t) std.x\n  \
    s := point hint((20, 0))\n  s coords(du: 20mm, dv: 0mm) std.top\n}\n\
    part := Part()\npart seats(turn: 0deg, up: std.z, east: east) d\n\
    odd := solid({q | q distance(<= 12mm) s\n  q distance(<= 12mm) d})\n";

/// **A region is read relative to the solid's own plane** (#1371): what its terms measure from —
/// points, lines, planes, faces — turned and carried together is one shape moved, whether the
/// solid has a face of its own or not, and where a fresh evaluation stands it; one whose terms
/// move apart is another shape, built again.
#[test]
fn a_solid_of_regions_drawn_in_a_moving_frame_is_moved_and_not_built_again() {
    let e = crate::common::read(REGIONS);
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    let at = |sk: &Sketch, i: usize| sk.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap();
    let parts = ["part.bead", "part.rod", "part.post"].map(|n| (n, named(&e, n)));
    let home = parts.map(|(_, i)| at(&sk, i));
    let odd = named(&e, "odd");
    let mut was = at(&sk, odd);
    for t in [20.0, 55.0, 90.0] {
        follow::stand(&mut sk, "t", t).expect("stood");
        for ((name, i), home) in parts.iter().zip(&home) {
            let now = at(&sk, *i);
            assert!(now.same_shape(home), "`{name}` at {t}: built again");
            agrees(&format!("`{name}` at {t}"), &now, &fresh(&sk, *i));
        }
        let now = at(&sk, odd);
        assert!(!now.same_shape(&was), "the lens at {t} is a new shape");
        assert!((now.volume() - fresh(&sk, odd).volume()).abs() <= 1e-9 * now.volume());
        was = now;
    }
}

/// A gear blank cut by a rack rolling on it, and a ring turned about an axis of its frame, which
/// its profile's plane holds and no line of the drawing is, in a frame that `t` turns and carries
/// along (`rack_cut.rs`'s space, one of them).
const TURNED: &str = "\
unit mm
use std
use std.solids (cut)
use std.place (coords, seats)
param t: Angle over (0deg, 90deg)
component Gear() {
  in std.top {
    o := point
    o coincident std.top.origin
    c := radius(22mm) circle(center: o)
    s0 := point hint((20, 0))
    s0 coords(du: 20mm, dv: 0mm) std.top
    s1 := point hint((20, 10))
    s1 coords(du: 20mm, dv: 10mm) std.top
    slide := line(s0, s1)
    t0 := point hint((18, -0.84))
    t0 coords(du: 18mm, dv: -0.842856mm) std.top
    t1 := point hint((18, 0.84))
    t1 coords(du: 18mm, dv: 0.842856mm) std.top
    t2 := point hint((24, 3.03))
    t2 coords(du: 24mm, dv: 3.026666mm) std.top
    t3 := point hint((24, -3.03))
    t3 coords(du: 24mm, dv: -3.026666mm) std.top
    a := point hint((2, 3))
    a coords(du: 2mm, dv: 3mm) std.top
    b := point hint((6, 3))
    b coords(du: 6mm, dv: 3mm) std.top
    d := point hint((6, 5))
    d coords(du: 6mm, dv: 5mm) std.top
  }
  tooth := face(t0, t1, t2, t3, -> close)
  construction rack_tooth := solid(std.solids.Prism(tooth, from: -8mm, to: 2mm))
  turn := frame
  o in turn.axis; turn.axis parallel(sense: same) std.top.normal; fix(ratio == 1, advance == 0mm) turn
  rack := frame
  slide coincident(sense: same) rack.axis; fix(ratio == 0, advance == 2 * pi * 20mm) rack
  construction space := solid({ p | some t in (-60deg, 60deg): p in rack_tooth at(under: rack, seen_from: turn) t })
  body := solid(std.solids.Prism(face(c), from: -6mm, to: 0mm))
  space cut body
  ring := solid(std.solids.Revolution(face(a, b, d, -> close), about: std.x))
}
in std.top {
  hub := point
  hub coincident std.top.origin
  e := point hint((10, 0))
  east := line(hub, e)
  length(10mm) east
  east angle(t) std.x
}
gear := Gear()
gear seats(turn: 0deg, up: std.z, east: east) e
";

/// **A sweep's motion and a revolution's axis are read relative to the solid's plane too** (#1371):
/// a body cut by a generating sweep drawn with it, and one turned about an axis in space, carried
/// together are moved — and so is the exact B-rep of each, which stands where a fresh build does.
#[test]
fn a_swept_cut_and_a_revolution_drawn_in_a_moving_frame_are_moved_and_not_built_again() {
    let e = crate::common::read(TURNED);
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    let parts = ["gear.body", "gear.ring"].map(|n| (n, named(&e, n)));
    let exact = |sk: &Sketch, i: usize| {
        gcs_core::brep::export::supply_exact_of(sk, i);
        sk.supplied_exact_solid(i).map_or_else(|| sk.exact_solid(i), Ok)
            .unwrap_or_else(|why| panic!("{}: {why}", sk.solid_name(i)))
    };
    let home = parts.map(|(_, i)| {
        exact(&sk, i);
        sk.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap()
    });
    for t in [35.0, 90.0] {
        follow::stand(&mut sk, "t", t).expect("stood");
        for ((name, i), home) in parts.iter().zip(&home) {
            let now = sk.evaluated_solid(*i, ApproximationPolicy::Mesh).unwrap();
            assert!(now.same_shape(home), "`{name}` at {t}: built again");
            let anew = sk.clone();
            anew.caches.clear();
            let (x, y) = (exact(&sk, *i), exact(&anew, *i));
            agrees(&format!("`{name}` at {t}"), &now,
                   &anew.evaluated_solid(*i, ApproximationPolicy::Mesh).unwrap());
            // each B-rep's points where the other's are, in the world
            let stands = |x: &gcs_core::solid::Exact| {
                let (lo, hi) = x.brep.vertices().iter().fold(([f64::INFINITY; 3], [-f64::INFINITY; 3]),
                    |(lo, hi), v| (std::array::from_fn(|k| lo[k].min(v.p[k] + x.origin[k] * x.mm)),
                                   std::array::from_fn(|k| hi[k].max(v.p[k] + x.origin[k] * x.mm))));
                [lo, hi]
            };
            for (p, q) in stands(&x).iter().zip(stands(&y)) {
                assert!(norm(sub(*p, q)) < 1e-6, "`{name}` at {t}: {p:?} != {q:?}");
            }
            let (v, w) = (gcs_core::brep::props::volume(&x.brep), gcs_core::brep::props::volume(&y.brep));
            assert!((v - w).abs() < 1e-6 * w, "`{name}` at {t}: {v} != {w}");
        }
    }
}
