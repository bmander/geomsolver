//! **A mirrored placement** (#578): `left := Cover(…) mirrored(front)` is the instance's binding
//! reflected in its own `front` plane.  Its body is solved where it stands unmirrored — its rows,
//! its freedoms and its diagnosis those of the same instance unmirrored — and what it publishes
//! is the image: every entity its body made, the same numbers (some negated) in the image of what
//! it is drawn in, and every solid its evaluation reflected.  Held here by the properties, not
//! only by counts: each image vertex is its preimage's reflection, the volume is equal, the
//! reflected B-rep is a valid one, an image's planar numbers are its preimage's, a left and a
//! right of one binding build once, a mirrored instance placed by mates is held wholly, and what
//! a reflection cannot be made of is refused.

use crate::common::{read, read_solved as solved, refused, solid_named as solid};
use gcs_core::brep::props;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::EntRef;
use gcs_core::solid::ApproximationPolicy as Policy;

/// A plate in the front plane, off its frame's origin and not square to it, so a reflection in
/// any plane moves it: `x` from 1 to `w`, `z` from 2 to `d` with a slanted top, `h` deep.
const PLATE: &str = "
component Plate(w: Length, d: Length, h: Length) gives (c: point, body: solid) {
  in std.front {
    a := point hint((1, 2))
    b := point hint((w, 2))
    c := point hint((w, d))
    e := point hint((1, d + 3mm))
    a offset(dx: 1mm, dy: 2mm) std.origin
    b offset(dx: w, dy: 2mm) std.origin
    c offset(dx: w, dy: d) std.origin
    e offset(dx: 1mm, dy: d + 3mm) std.origin
    ab := line(a, b)
    bc := line(b, c)
    ce := line(c, e)
    ea := line(e, a)
    rim := circle(center: a) hint(r: 0.5mm)
    radius(0.5mm) rim
    body := solid(std.solids.Prism(face(ab, bc, ce, ea), from: 0mm, to: h))
  }
}
";

/// A turned part in the side plane: a profile with slants (cones), a step (planes and a
/// cylinder) and a rounded corner, a quarter of a circle about `k` (a torus), turned about the
/// side plane's `u` — the world's `y` — off the mid-plane, so a mirror in the front moves it.
const TURNED: &str = "
component Turned(s0: Length) {
  in std.side {
    construction ax := line(std.side.origin, hint((10, 0)))
    horizontal ax
    length(10mm) ax
    p1 := point hint((s0, 2))
    p2 := point hint((s0 + 6mm, 2))
    p3 := point hint((s0 + 6mm, 5))
    p4 := point hint((s0 + 4mm, 6))
    k := point hint((s0 + 3mm, 6))
    p5 := point hint((s0 + 3mm, 7))
    p6 := point hint((s0, 9))
    p1 offset(dx: s0, dy: 2mm) std.side.origin
    p2 offset(dx: s0 + 6mm, dy: 2mm) std.side.origin
    p3 offset(dx: s0 + 6mm, dy: 5mm) std.side.origin
    p4 offset(dx: s0 + 4mm, dy: 6mm) std.side.origin
    k offset(dx: s0 + 3mm, dy: 6mm) std.side.origin
    p5 distance(s0 + 3mm, along: u) std.side
    p6 offset(dx: s0, dy: 9mm) std.side.origin
    profile := (l1 := line(p1, p2)) -> (l2 := line(p2, p3)) -> (l3 := line(p3, p4)) ->
               (round := arc(center: k, start: p4, end: p5)) -> (l5 := line(p5, p6)) ->
               (l6 := line(p6, p1)) -> close
    body := solid(std.solids.Revolution(profile, about: ax))
  }
}
";

fn doc(defs: &str, body: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.place (horizontal, vertical, offset)\n{defs}\n{body}")
}

/// The solids built while `work` runs, by index.
fn builds<T>(work: impl FnOnce() -> T) -> (T, Vec<usize>) {
    let (out, heard) = crate::common::counted(work);
    (out, heard.into_iter().filter(|(k, _)| *k == gcs_core::progress::Kind::Build).map(|(_, i)| i)
        .collect())
}

/// An exact solid's vertices in the world, in the drawing's units, each rounded to a nanometre.
fn corners(x: &gcs_core::solid::Exact) -> Vec<[i64; 3]> {
    let mut c: Vec<[i64; 3]> = x.brep.vertices().iter()
        .map(|v| std::array::from_fn(|k| ((x.origin[k] + v.p[k] / x.mm) * 1e6).round() as i64))
        .collect();
    c.sort();
    c
}

/// `corners`, each reflected by negating coordinate `k`.
fn reflected(mut c: Vec<[i64; 3]>, k: usize) -> Vec<[i64; 3]> {
    for p in &mut c {
        p[k] = -p[k];
    }
    c.sort();
    c
}

/// The image of what the source names `name` in a mirrored instance: what a reference from
/// outside it reads.
fn image(e: &gcs_core::program::Elaborated, name: &str) -> EntRef {
    e.map.ent_named(&format!("{name}#image")).unwrap_or_else(|| panic!("no image of `{name}`"))
}

#[test]
fn every_image_vertex_is_its_preimages_reflection_and_the_volume_is_equal() {
    for (word, k) in [("side", 0), ("front", 1), ("top", 2)] {
        let src = doc(PLATE, &format!("right := Plate(w: 30mm, d: 20mm, h: 5mm)\n\
            left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored({word})\n"));
        let (e, sk) = solved(&src);
        let (r, l) = (solid(&e, "right.body"), solid(&e, "left.body"));
        assert_eq!(sk.solids[l].binding.as_ref().unwrap().mirror, Some(k as u8));
        let (right, left) = (sk.exact_solid(r).unwrap(), sk.exact_solid(l).unwrap());
        assert_eq!(corners(&left), reflected(corners(&right), k), "mirrored({word})");
        let (vr, vl) = (props::volume(&right.brep), props::volume(&left.brep));
        assert!(vl > 0.0 && (vl - vr).abs() <= 1e-9 * vr, "mirrored({word}): {vl} against {vr}");
        left.brep.check(1e-9 * left.brep.size()).unwrap();
        // the faceted evaluation likewise: the same volume, its world mesh the reflection, each
        // triangle wound outward (the mesh's own signed volume is the solid's)
        let (fr, fl) = (sk.evaluated_solid(r, Policy::Report).unwrap(),
                        sk.evaluated_solid(l, Policy::Report).unwrap());
        assert!(fl.improper() && !fr.improper());
        assert!((fl.volume() - fr.volume()).abs() <= 1e-9 * fr.volume());
        let signed = |m: &gcs_core::mesh::Mesh| m.positions.chunks(9).map(|t| {
            let (a, b, c) = ([t[0], t[1], t[2]], [t[3], t[4], t[5]], [t[6], t[7], t[8]]);
            (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
        }).sum::<f64>();
        let (mr, ml) = (signed(&fr.world_mesh()), signed(&fl.world_mesh()));
        assert!((ml - mr).abs() <= 1e-6 * mr.abs() && ml > 0.0,
                "mirrored({word}): {ml} against {mr}");
        // its faces go by the image's names, which are the preimage's
        assert!(left.brep.faces().iter().all(|f| f.name.joined().starts_with("left.")));
    }
}

#[test]
fn a_reflected_brep_holds_over_planes_cylinders_cones_and_a_torus() {
    let src = doc(TURNED, "right := Turned(s0: 4mm)\nleft := Turned(s0: 4mm) mirrored(front)\n");
    let (e, sk) = solved(&src);
    let (r, l) = (solid(&e, "right.body"), solid(&e, "left.body"));
    let (right, left) = (sk.exact_solid(r).unwrap(), sk.exact_solid(l).unwrap());
    let kinds = |b: &gcs_core::brep::topo::Brep| {
        let mut k: Vec<&str> = b.faces().iter().map(|f| f.surface.kind()).collect();
        k.sort();
        k.dedup();
        k
    };
    assert_eq!(kinds(&left.brep), ["cone", "cylinder", "plane", "torus"]);
    assert_eq!(kinds(&left.brep), kinds(&right.brep));
    left.brep.check(1e-9 * left.brep.size()).unwrap();
    // every placement right-handed again
    for f in left.brep.faces() {
        let frame = f.surface.frame();
        assert!(gcs_core::space::dot(gcs_core::space::cross(frame.x, frame.y), frame.z) > 0.0);
    }
    assert_eq!(corners(&left), reflected(corners(&right), 1));
    let (vr, vl) = (props::volume(&right.brep), props::volume(&left.brep));
    assert!(vl > 0.0 && (vl - vr).abs() <= 1e-9 * vr, "{vl} against {vr}");
    // and a point on each image face is its preimage face's reflected
    for (a, b) in right.brep.faces().iter().zip(left.brep.faces()) {
        assert_eq!(a.name.joined().replacen("right.", "left.", 1), b.name.joined());
    }
}

/// Every face of `b` reflected as `rb` by the reflection in the plane `y = 0`, held to what a
/// reflection does: a point of the face is a point of its image reflected, the material normal
/// there the original's reflected, each use's pcurve still on its edge, and each loop walked the
/// way its face's sense says (counter-clockwise in its parameters for an unreversed face's outer
/// loop) — read off the loops alone, as `props` reads a volume.
fn reflected_faces_hold(b: &gcs_core::brep::topo::Brep, rb: &gcs_core::brep::topo::Brep) {
    use gcs_core::space::{dot, norm};
    let flip = |p: [f64; 3]| [p[0], -p[1], p[2]];
    let material = |f: &gcs_core::brep::topo::Face, uv| {
        let n = f.surface.normal(uv).unwrap();
        if f.reversed { n.map(|x| -x) } else { n }
    };
    // a loop's signed area in its face's parameters, its pcurves sampled
    use gcs_core::brep::topo::{Brep, Coedge, Face};
    let area = |b: &Brep, f: &Face, l: &[Coedge]| {
        let mut pts = Vec::new();
        for c in l {
            let e = &b.edges()[c.edge.index()];
            let mut ts: Vec<f64> =
                (0..16).map(|k| e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 16.0).collect();
            if c.reversed {
                ts = ts.into_iter().map(|t| e.t[0] + e.t[1] - t).collect();
            }
            pts.extend(ts.into_iter().map(|t| c.pcurve.at(t, e, &f.surface, b.vertices())));
        }
        (0..pts.len()).map(|k| {
            let (a, c) = (pts[k], pts[(k + 1) % pts.len()]);
            a[0] * c[1] - c[0] * a[1]
        }).sum::<f64>() / 2.0
    };
    assert_eq!(b.faces().len(), rb.faces().len());
    for (f, g) in b.faces().iter().zip(rb.faces()) {
        let c = &f.loops[0][0];
        let e = &b.edges()[c.edge.index()];
        let uv = c.pcurve.at(0.5 * (e.t[0] + e.t[1]), e, &f.surface, b.vertices());
        // a step inside the face from its edge, along its material side
        let p = f.surface.point(uv);
        let q = flip(p);
        let image = g.surface.inverse(q);
        assert!(gcs_core::space::distance(g.surface.point(image), q) < 1e-9,
                "{}: off its image", f.name);
        let (n, m) = (flip(material(f, uv)), material(g, image));
        assert!(dot(n, m) > 1.0 - 1e-9 * norm(n) * norm(m),
                "{}: material normal {m:?} is not {n:?}", f.name);
        for (lf, lg) in f.loops.iter().zip(&g.loops) {
            let (a, ag) = (area(b, f, lf), area(rb, g, lg));
            assert_eq!((a > 0.0) != f.reversed, (ag > 0.0) != g.reversed,
                       "{}: the loop is walked against its sense", f.name);
            for cg in lg {
                let e = &rb.edges()[cg.edge.index()];
                for t in [0.1, 0.5, 0.9] {
                    let x = e.t[0] + (e.t[1] - e.t[0]) * t;
                    let at = g.surface.point(cg.pcurve.at(x, e, &g.surface, rb.vertices()));
                    assert!(gcs_core::space::distance(at, e.point(x, rb.vertices())) < 1e-9,
                            "{}: a pcurve off its edge", g.name);
                }
            }
        }
    }
}

#[test]
fn a_reflected_faces_material_side_pcurves_and_loops_follow() {
    use gcs_core::brep::geom::Rigid;
    let mirror = Rigid { r: [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };
    // a B-spline sheet, a saddle
    let pts: Vec<[f64; 3]> = (0..7).flat_map(|i| (0..6).map(move |j| {
        let (x, y) = (i as f64 * 1.5, 1.0 + j as f64 * 1.2);
        [x, y, 0.05 * (x * x - y * y)]
    })).collect();
    use gcs_core::brep::nurbs::{interpolate_net, Parametrization};
    let net = interpolate_net(&pts, 7, 6, Parametrization::ChordLength).unwrap();
    let sheet = gcs_core::brep::build::sheet(net).unwrap();
    reflected_faces_hold(&sheet, &sheet.reflected(&mirror).unwrap());
    // and every face of a turned part, its revolutions' `u` run the other way
    let src = doc(TURNED, "part := Turned(s0: 4mm)\n");
    let (e, sk) = solved(&src);
    let x = sk.exact_solid(solid(&e, "part.body")).unwrap();
    reflected_faces_hold(&x.brep, &x.brep.reflected(&mirror).unwrap());
}

#[test]
fn a_left_and_a_right_of_one_binding_build_once() {
    let src = doc(PLATE, "right := Plate(w: 30mm, d: 20mm, h: 5mm)\n\
                          left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(front)\n");
    let (e, sk) = solved(&src);
    let (r, l) = (solid(&e, "right.body"), solid(&e, "left.body"));
    let (a, b) = (sk.solids[r].binding.clone().unwrap(), sk.solids[l].binding.clone().unwrap());
    assert_eq!(a.key, b.key);
    assert_eq!((a.mirror, b.mirror), (None, Some(1)));
    let (_, built) = builds(|| {
        sk.evaluated_solid(r, Policy::Report).unwrap();
        sk.evaluated_solid(l, Policy::Report).unwrap();
        sk.exact_solid(l).unwrap();
    });
    assert_eq!(built, vec![r], "{built:?}");
    // the mirrored one first: still one build, its own preimage's
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(front)\n\
                          right := Plate(w: 30mm, d: 20mm, h: 5mm)\n");
    let (e, sk) = solved(&src);
    let (r, l) = (solid(&e, "right.body"), solid(&e, "left.body"));
    let ((right, left), built) =
        builds(|| (sk.exact_solid(r).unwrap(), sk.exact_solid(l).unwrap()));
    assert_eq!(built, vec![l], "{built:?}");
    assert_eq!(corners(&left), reflected(corners(&right), 1));
}

#[test]
fn an_images_planar_entities_hold_its_preimages_numbers() {
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(side)\n");
    let (e, sk) = solved(&src);
    for name in ["left.a", "left.b", "left.c", "left.e"] {
        let (q, p) = (crate::common::at_path(&e, name), image(&e, name));
        // the same two numbers, in the image of the plane
        assert_eq!(sk.point_xy(p.i()), sk.point_xy(q.i()), "{name}");
        let (wq, wp) = (sk.world_point(q.i()), sk.world_point(p.i()));
        assert!((wp[0] + wq[0]).abs() < 1e-12 && (wp[1] - wq[1]).abs() < 1e-12
                && (wp[2] - wq[2]).abs() < 1e-12, "{name}: {wp:?} is not {wq:?} reflected");
        // the image goes by its preimage's name, and is what is drawn
        assert_eq!(e.map.name_of(p), e.map.name_of(q));
        assert!(sk.drawn().contains(&p) && !sk.drawn().contains(&q));
    }
    let (rim, img) = (crate::common::at_path(&e, "left.rim"), image(&e, "left.rim"));
    assert_eq!(sk.params[sk.circles[img.i()].radius as usize].value,
               sk.params[sk.circles[rim.i()].radius as usize].value);
    // the image adds no freedom: the body's rows hold it, as they hold the preimage
    let mut sk = sk.clone();
    let mut plain = solved(&doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm)\n")).1;
    assert_eq!(diagnose(&mut sk, DiagnoseOptions::default()).dof,
               diagnose(&mut plain, DiagnoseOptions::default()).dof);
    assert_eq!(crate::common::dof(&mut sk), 0);
}

#[test]
fn a_relation_outside_reads_the_image() {
    // a point of the parent's held to a corner of the mirrored plate stands at the corner's image
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(side)\n\
                          in std.front {\n  q := point hint((-20, 5))\n  q coincident left.c\n}\n");
    let (e, sk) = solved(&src);
    let q = crate::common::at_path(&e, "q");
    let c = crate::common::at_path(&e, "left.c");
    let (wq, wc) = (sk.world_point(q.i()), sk.world_point(c.i()));
    assert!((wq[0] + wc[0]).abs() < 1e-9 && (wq[2] - wc[2]).abs() < 1e-9, "{wq:?} against {wc:?}");
    assert!(wq[0] < 0.0);
}

#[test]
fn a_mirrored_instance_placed_by_mates_is_held_wholly() {
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(front)\n\
        seat := point\nfix((10, 20, 30)) seat\n\
        bore := axis\nfix(dir == (1, 0, 0), origin == (0, 20, 30)) bore\n\
        left.std.origin coincident seat\nleft.std.x parallel bore\nleft.std.y parallel std.y\n");
    let (e, mut sk) = solved(&src);
    assert_eq!(diagnose(&mut sk, DiagnoseOptions::default()).dof, 0);
    // the image's x runs along the bore and its y up or down: `left.std.x × left.std.y =
    // −left.std.z` says it is mirrored, the frame it stands in right-handed still
    let axis = |name: &str| {
        let a = e.map.ent_named(&format!("left.#std.{name}")).unwrap();
        crate::common::unit(crate::common::dir(&sk, a.i()))
    };
    let (x, y, z) = (axis("x"), axis("y"), axis("z"));
    let xy = gcs_core::space::cross(x, y);
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| crate::common::near(a[k], b[k]));
    assert!(near(x, [1.0, 0.0, 0.0]) && near(y, [0.0, -1.0, 0.0]), "{x:?} {y:?}");
    assert!(near(xy, z.map(|c| -c)), "{xy:?} against {z:?}");
    // and its solid is the plate the mate put there, reflected in the frame's front: drawn there
    // it is swept along the front's normal, from y = 20 to 15, and its image from 20 to 25
    let l = solid(&e, "left.body");
    let x = sk.exact_solid(l).unwrap();
    let (lo, hi) = x.brep.bounds();
    let (y0, y1) = (lo[1] / x.mm + x.origin[1], hi[1] / x.mm + x.origin[1]);
    assert!((y0 - 20.0).abs() < 1e-6 && (y1 - 25.0).abs() < 1e-6, "{y0} … {y1}");
    assert!((lo[0] / x.mm + x.origin[0] - 11.0).abs() < 1e-6, "{lo:?}");
}

/// A body built of a mirrored instance's solid reads it as it is published, reflected — in the
/// core's exact B-rep and in the native export alike.
#[test]
fn a_body_built_of_a_mirrored_solid_reads_it_reflected() {
    let src = doc(PLATE, "right := Plate(w: 30mm, d: 20mm, h: 5mm)\n\
        left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(side)\n\
        both := solid(left.body)\nright.body union both\n");
    let (e, sk) = solved(&src);
    let both = solid(&e, "both");
    let core = sk.exact_solid(both).unwrap();
    let say = gcs_core::brep::sweep::Say { stage: &|_| {}, mark: &|_| {} };
    let exported = gcs_core::brep::export::exact(&sk, both, None, None, &say).unwrap();
    // both plates: x from −30 to 30, in millimetres in the world
    let (lo, hi) = exported.solid.bounds();
    assert!((lo[0] + 30.0).abs() < 1e-6 && (hi[0] - 30.0).abs() < 1e-6, "{lo:?} … {hi:?}");
    let (vc, ve) = (props::volume(&core.brep), props::volume(&exported.solid));
    assert!((vc - ve).abs() <= 1e-9 * vc, "{vc} against {ve}");
}

/// Half a channel bent from sheet 2 thick and 30 deep: half its web, 20 long, a quarter turn of 3
/// inside, and a flange 15 high.  The bend is a face family, its section carried round an arc.
const BENT: &str = "component Section(c: point, w: Length, h: Length) gives (profile: face) {
  cut := std.shapes.CenteredRectangle(c, w: w, h: h)
  profile := face(cut.loop)
}
component Station(g: arc, up: axis, s: Scalar) gives (sec: group) {
  st := std.stations.OnArc(g, up: up, s: s)
  sec := Section(st.n.origin, w: 2mm, h: 30mm) in st.n
}
component Half() gives (body: solid) {
  in std.top {
    c := point
    c offset(dx: 20mm, dy: 3mm) std.top.origin
    entry := point hint((20, -1))
    exit := point hint((24, 3))
    construction inlet := line(c, entry)
    construction outlet := line(c, exit)
    vertical inlet
    horizontal outlet
    construction guide := arc(center: c, start: entry, end: exit)
    radius(4mm) guide
    m := point
    m offset(dx: 10mm, dy: -1mm) std.top.origin
    web := std.shapes.CenteredRectangle(m, w: 20mm, h: 2mm)
    n := point
    n offset(dx: 24mm, dy: 10.5mm) std.top.origin
    flange := std.shapes.CenteredRectangle(n, w: 2mm, h: 15mm)
  }
  param s: Scalar over (0, 1)
  bow := solid({ p | some s: p in Station(guide, std.z, s: s).sec.profile at s })
  up := solid(std.solids.Prism(face(flange.loop), from: -15mm, to: 15mm))
  body := solid(std.solids.Prism(face(web.loop), from: -15mm, to: 15mm))
  bow union body
  up union body
}
";

/// A body holding a face family is mirrored as any other: the bent half reflected keeps its volume,
/// and with the half it is the whole channel, `2 (20·2 + ½π·4·2 + 15·2)·30`.
#[test]
fn a_bent_half_and_its_image_are_the_whole_bend() {
    let src = doc(&format!("use std.shapes\nuse std.stations\n{BENT}"),
                  "right := Half()\nleft := Half() mirrored(side)\nwhole := solid(right.body)\nleft.body union whole\n");
    let (e, sk) = solved(&src);
    let half = (20.0 * 2.0 + std::f64::consts::FRAC_PI_2 * 4.0 * 2.0 + 15.0 * 2.0) * 30.0;
    for (name, want) in [("right.body", half), ("left.body", half), ("whole", 2.0 * half)] {
        let x = sk.exact_solid(solid(&e, name)).unwrap();
        x.brep.check(1e-7).unwrap();
        let v = props::volume(&x.brep);
        assert!((v - want).abs() <= 1e-8 * want, "{name}: {v} against {want}");
    }
    let x = sk.exact_solid(solid(&e, "whole")).unwrap();
    let (lo, hi) = x.brep.bounds();
    assert!((lo[0] + hi[0]).abs() * x.mm < 1e-6, "{lo:?} … {hi:?}");
}

/// A body of nothing but calls is mirrored as any other (#1056): it emits no statement of its
/// own, and was once left unbound, its `mirrored` dropped without a word, so a solid made in an
/// instance it calls was published where its preimage stands.
#[test]
fn a_body_of_nothing_but_calls_is_mirrored_wholly() {
    let outer = format!("{PLATE}component Outer() {{\n  n := Plate(w: 30mm, d: 20mm, h: 5mm)\n}}\n");
    let src = doc(&outer, "right := Plate(w: 30mm, d: 20mm, h: 5mm)\n\
                           left := Outer() mirrored(side)\n");
    let (e, sk) = solved(&src);
    let (r, l) = (solid(&e, "right.body"), solid(&e, "left.n.body"));
    let binding = sk.solids[l].binding.as_ref().unwrap();
    assert_eq!((binding.mirror, binding.at.as_str()), (Some(0), "left."));
    let (right, left) = (sk.exact_solid(r).unwrap(), sk.exact_solid(l).unwrap());
    assert_eq!(corners(&left), reflected(corners(&right), 0));
    // and what it draws, read from outside, is the image
    let (q, p) = (crate::common::at_path(&e, "left.n.a"), image(&e, "left.n.a"));
    let (wq, wp) = (sk.world_point(q.i()), sk.world_point(p.i()));
    assert!((wp[0] + wq[0]).abs() < 1e-12 && (wp[1] - wq[1]).abs() < 1e-12
            && (wp[2] - wq[2]).abs() < 1e-12, "{wp:?} is not {wq:?} reflected");
    // one given an entity is refused, as a body with statements of its own is
    refused(&doc("component Lug(o: point) {\n  in std.front {\n    a := point\n    \
        a offset(dx: 1mm, dy: 1mm) o\n  }\n}\ncomponent Pair(o: point) {\n  m := Lug(o)\n}\n",
        "in std.front {\n  p := point\n  fix((0, 0)) p\n}\nleft := Pair(p) mirrored(front)\n"),
        "E112", "a closed one", "p");
}

/// A mirrored body's dimension is laid out in its image's view: the view its image's points are
/// drawn in, not the preimage's.
#[test]
fn a_mirrored_bodys_dimension_is_laid_out_in_its_images_view() {
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(side)\n");
    let (e, sk) = solved(&src);
    let views = gcs_core::overview::workspace::Views::new(&sk);
    let rim = crate::common::at_path(&e, "left.rim");
    let radius = sk.constraints.iter()
        .find(|c| c.kind == gcs_core::constraints::CKind::Radius && c.entities().contains(&rim))
        .unwrap();
    let image = sk.points[sk.circles[image(&e, "left.rim").i()].center as usize].plane;
    assert_eq!(views.constraint_view(&sk, radius), Ok(image.map(|p| p as usize)));
    assert_ne!(image, sk.points[sk.circles[rim.i()].center as usize].plane);
    // and every dimension of the body is laid out in one view where the same body's is
    // unmirrored, the datums it reads imaged with it: its ordinates' origin, and their axis, the
    // image's `x` reversed (an axis is read as on the page, which a mirror in the side turns over,
    // so those are compared by what they read)
    let plain = crate::common::read_solved(&doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm)\n")).1;
    let unmirrored = gcs_core::overview::workspace::Views::new(&plain);
    assert_eq!(plain.constraints.len(), sk.constraints.len());
    let images = sk.images();
    let std_x = crate::common::at_path(&e, "std.x");
    let axis = |k: &gcs_core::model::EntRef| k.kind == gcs_core::model::EntKind::Axis;
    for (c, d) in sk.constraints.iter().zip(&plain.constraints).filter(|(c, _)| !c.is_intrinsic()) {
        let drawn = sk.drawn_constraint(c, &images);
        if c.entities().iter().any(axis) {
            let drawn = drawn.expect("the body's ordinate is drawn on its image");
            assert!(!drawn.entities().contains(&std_x), "{:?} reads `std.x`, not its image", c.kind);
            continue;
        }
        assert_eq!(views.constraint_view(&sk, c).is_ok(), unmirrored.constraint_view(&plain, d).is_ok(),
                   "{:?}", c.kind);
    }
    let origin = crate::common::at_path(&e, "std.origin");
    assert!(images.datums.contains_key(&origin));
    let theirs = gcs_core::constraints::Constraint::two_line(gcs_core::constraints::CKind::Coincident,
        origin, origin);
    assert!(sk.drawn_constraint(&theirs, &images).is_none());
}

#[test]
fn what_a_reflection_cannot_be_made_of_is_refused() {
    // an entity it is given: reflected, it would no longer touch the body
    refused(&doc("component Lug(o: point) {\n  in std.front {\n    a := point\n    \
        a offset(dx: 1mm, dy: 1mm) o\n  }\n}\n", "in std.front {\n  p := point\n  \
        fix((0, 0)) p\n}\nleft := Lug(p) mirrored(front)\n"), "E112", "a closed one", "p");
    // in a ring, whose turn an image is not composed with yet
    refused(&doc(PLATE, "in std.front {\n  o := point\n  fix((50, 0)) o\n  ring 3 about o {\n    \
        m := Plate(w: 3mm, d: 2mm, h: 1mm) mirrored(front)\n  }\n}\n"), "E112", "in a `ring`",
        "mirrored(front)");
    // a body declaring an axis where it stands in a frame of its own: its numbers are the world's
    refused(&doc("component Tab() {\n  ax := axis\n  fix(dir == (1, 0, 0)) ax\n  \
                  in std.front { a := fix((1, 2)) point }\n}\n",
                 "left := Tab() mirrored(side)\nseat := point\nfix((10, 20, 30)) seat\n\
                  left.std.origin coincident seat\nleft.std.x parallel std.x\n\
                  left.std.y parallel std.y\n"),
            "E112", "stands in a frame", "ax := axis");
    // a plane the mirror is not one of the body's datums by
    let (_, errs, _) = gcs_core::library::parse_linked(
        &doc(PLATE, "left := Plate(w: 3mm, d: 2mm, h: 1mm) mirrored(back)\n"));
    assert!(errs.iter().any(|d| d.message.contains("`mirrored(front)`, `mirrored(top)`")),
            "{errs:?}");
}

#[test]
fn a_document_that_says_mirrored_prints_it_back() {
    let src = doc(PLATE, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(front)\n");
    let e = read(&src);
    let st = e.program.root().body.iter().find(|s| matches!(&s.kind,
        gcs_core::syntax::StmtKind::Instance(i) if i.name.text == "left")).unwrap();
    let mut printed = String::new();
    gcs_core::syntax::write_stmt_to(&mut printed, &st.kind).unwrap();
    assert_eq!(printed, "left := Plate(w: 30mm, d: 20mm, h: 5mm) mirrored(front)");
}

/// A boss on a plane of its own, at a heading and a lean, and a sheet over two curves in space.
const BOSS: &str = "
use std.place (faces)
component Boss(head: Angle, lean: Angle) gives (body: solid) {
  lift := fix(origin == (5mm, 12mm, 4mm)) plane
  lift faces(turn: head, lean: lean) std.top
  in lift {
    o := fix((1mm, 2mm)) point
    rim := radius(2mm) circle(center: o)
    f := face(rim)
  }
  body := solid(std.solids.Prism(f, from: 0mm, to: 3mm))
}
";

#[test]
fn a_mirrored_component_may_declare_a_plane_of_its_own() {
    for (word, k) in [("side", 0), ("front", 1), ("top", 2)] {
        let e = read(&format!("unit mm\nuse std\nuse std.solids\n{BOSS}
a := Boss(head: 30deg, lean: 20deg)
b := Boss(head: 30deg, lean: 20deg) mirrored({word})\n"));
        let sk = crate::common::solved(&e);
        // what is drawn in the plane is its preimage's reflection, the numbers its own
        let (p, q) = (e.map.ent_named("a.o").unwrap(), image(&e, "b.o"));
        let (mut w, v) = (sk.world_point(p.i()), sk.world_point(q.i()));
        w[k] = -w[k];
        assert!((0..3).all(|i| (w[i] - v[i]).abs() < 1e-9), "{word}: {w:?} against {v:?}");
        let xy = |p: EntRef| sk.point_params(p.i()).map(|x| sk.params[x as usize].value);
        assert_eq!(xy(p), xy(q));
        // and so is its solid, a valid one
        let (x, y) = (sk.exact_solid(solid(&e, "a.body")).unwrap(),
                      sk.exact_solid(solid(&e, "b.body")).unwrap());
        assert_eq!(reflected(corners(&x), k), corners(&y), "{word}");
        y.brep.check(1e-9 * y.brep.size()).unwrap();
        assert!(props::volume(&y.brep) > 0.0);
    }
}

/// **A named thing's image** ([0.238]): a point in space, a point and a line drawn in a plane
/// square to the mirror, and one in a plane that leans on it, each where its reflection is.
#[test]
fn a_point_and_a_line_are_mirrored_by_name() {
    let (e, sk) = solved("unit mm
use std
use std.place (faces)
p := fix((1mm, 2mm, 3mm)) point
p_ := p mirrored(front)
on := fix((1mm, 0mm, 3mm)) point
on_ := on mirrored(front)
read := line(on_, p)
in std.top {
  a := fix((4mm, 5mm)) point
  b := fix((9mm, 0mm)) point
  l := line(a, b)
}
l_ := l mirrored(front)
lean := fix(origin == (5mm, 12mm, 4mm)) plane
lean faces(turn: 30deg, lean: 20deg) std.top
in lean { c := fix((1mm, 2mm)) point }
c_ := c mirrored(front)
");
    let w = |n: &str| sk.world_point(crate::common::at_path(&e, n).i());
    for n in ["p", "c"] {
        let (a, b) = (w(n), w(&format!("{n}_")));
        assert!((a[0] - b[0]).abs() < 1e-9 && (a[1] + b[1]).abs() < 1e-9
                    && (a[2] - b[2]).abs() < 1e-9, "{n}: {a:?} against {b:?}");
    }
    let line = |n: &str| sk.lines[e.map.ent_named(n).unwrap().i()].clone();
    // a point held on the mirror is its own image: the two names are one point
    assert_eq!(line("read").p1, e.map.ent_named("on").unwrap().idx);
    let (l, m) = (line("l"), line("l_"));
    assert_eq!(l.p2, m.p2, "the end on the mirror is shared");
    let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(m.p1 as usize));
    assert!((a[1] + b[1]).abs() < 1e-9 && (a[0] - b[0]).abs() < 1e-9, "{a:?} against {b:?}");
    // an image has no unknowns of its own
    assert_eq!(crate::common::dof(&mut sk.clone()), 0);
}

/// An image follows what it is of: drag the point, and its reflection goes with it.
#[test]
fn an_image_takes_no_freedom_and_adds_none() {
    let free = read("unit mm\nuse std\nin std.front { p := point hint((3, 4)) }\n");
    let both = read("unit mm\nuse std\nin std.front { p := point hint((3, 4)) }\n\
                     q := p mirrored(side)\n");
    assert_eq!(crate::common::freedoms(&free.sketch), crate::common::freedoms(&both.sketch));
    assert_eq!(both.sketch.world_point(both.map.ent_named("q").unwrap().i()), [-3.0, 0.0, 4.0]);
}

#[test]
fn what_is_not_mirrored_by_name_is_refused() {
    let doc = |body: &str| format!("unit mm\nuse std\nin std.front {{\n  o := fix((3mm, 4mm)) \
        point\n  c := radius(2mm) circle(center: o)\n  f := face(c)\n}}\n{body}\n");
    refused(&doc("d := f mirrored(side)"), "E112", "is a face", "f");
    refused(&doc("d := nope mirrored(side)"), "E101", "nope", "nope");
}

#[test]
fn a_named_image_prints_back() {
    let e = read("unit mm\nuse std\nin std.front { p := fix((3mm, 4mm)) point }\n\
                  q := p mirrored(side)\n");
    let st = e.program.root().body.last().unwrap();
    let mut printed = String::new();
    gcs_core::syntax::write_stmt_to(&mut printed, &st.kind).unwrap();
    assert_eq!(printed, "q := p mirrored(side)");
    // a picture read back holds the image as it was
    let back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).unwrap();
    assert_eq!(back.mirrors, e.sketch.mirrors);
}

/// **A round where a body meets a mirrored solid is rolled at its image**: the box kept within a
/// wall and within its mirror reaches as far each way, and an upright corner rounds the same
/// against either.
#[test]
fn a_round_meets_a_mirrored_solid_where_its_image_is() {
    let src = |rounds: &str| format!("unit mm\nuse std\nuse std.solids (common)\n\
        use std.rounds (round)
component Wall() gives (within: solid) {{
  in std.top {{
    repeat q in [(-40mm, -8mm), (40mm, -8mm), (40mm, 40mm), (-40mm, 40mm)] {{
      p := fix(q) point
    }}
    f := face(p, -> close)
  }}
  within := solid(std.solids.Prism(f, from: -40mm, to: 40mm))
}}
s := Wall()
m := Wall() mirrored(front)
in std.front {{
  repeat q in [(-10mm, -5mm), (10mm, -5mm), (10mm, 5mm), (-10mm, 5mm)] {{ c := fix(q) point }}
  l := line(c[0], c[3])
  h := face(c[0], c[1], c[2], l)
}}
box := solid(std.solids.Prism(h, from: -20mm, to: 20mm))
s.within common box
m.within common box
{rounds}");
    let volume = |rounds: &str| {
        let (e, sk) = solved(&src(rounds));
        assert!(!e.diags.iter().any(|d| d.code.as_str() == "W120"), "{:?}", e.diags);
        let x = sk.exact_solid(solid(&e, "box")).unwrap();
        x.brep.check(1e-9 * x.brep.size()).unwrap();
        let (lo, hi) = x.brep.bounds();
        assert!((lo[1] / x.mm + x.origin[1] + 8.0).abs() < 1e-9
                    && (hi[1] / x.mm + x.origin[1] - 8.0).abs() < 1e-9, "{lo:?} {hi:?}");
        props::volume(&x.brep) / x.mm.powi(3)
    };
    let (square, one, other) = (volume(""), volume("box.l round(r: 2mm) box.s.within\n"),
                                volume("box.l round(r: 2mm) box.m.within\n"));
    // a corner of 2 off an edge 10 long
    let corner = (4.0 - std::f64::consts::PI) * 10.0;
    assert!((square - 3200.0).abs() < 1e-6, "{square}");
    assert!((square - one - corner).abs() < 1e-6 && (one - other).abs() < 1e-9, "{one} {other}");
}

/// **What a component drew over what it was given**: a panel hung between two points of the
/// drawing, its outline a face with an arc in it, a hole cut from it, and three points of a block.
const PANEL: &str = "unit mm
use std
use std.solids (cut, Prism)
use std.place (vertical)
in std.top {
  sill := fix((20mm, 0mm)) point
  head := fix((20mm, 60mm)) point
}
component Panel(from: Point, to: Point) gives (b: point, s: point, k: point, round: arc, p: point) {
  in std.top {
    b := fix((45mm, 0mm)) point
    s := fix((45mm, 30mm)) point
    k := fix((35mm, 30mm)) point
    e := point hint((35, 40))
    construction up := line(k, e)
    vertical up
    edge := line(from, to)
    top := line(to, e)
    round := arc(center: k, start: s, end: e)
    outer := line(b, s)
    foot := line(from, b)
    f := face(foot, outer, round, top, edge)
    h := fix((30mm, 20mm)) point
    hole := radius(3mm) circle(center: h)
    repeat(3) as i { p := fix((25mm + 5mm * i, 10mm)) point }
  }
  drill := solid(Prism(face(hole), from: -1mm, to: 9mm))
  body := solid(Prism(f, from: 0mm, to: 8mm))
  drill cut body
}
left := Panel(sill, head)
";

/// The names of `sk`'s objects, in order.
fn objects(e: &gcs_core::program::Elaborated, sk: &gcs_core::model::Sketch) -> Vec<String> {
    let mut out: Vec<String> = gcs_core::model::objects(sk).into_iter()
        .map(|i| e.map.name_of(EntRef::solid(i)).unwrap().to_string()).collect();
    out.sort();
    out
}

/// **An instance mirrored by name is the image of what it drew** ([0.310], #1056), what it was
/// given included, so one given points — which a mirrored call cannot be — has its other hand: each
/// point, arc and circle where its reflection is, no unknown and no row beside the source's own,
/// and its solid the source's reflected, valid and of its volume, the source's cut in it.
#[test]
fn an_instance_is_mirrored_by_name() {
    let one = read(PANEL);
    for (word, k) in [("side", 0), ("front", 1), ("top", 2)] {
        let (e, sk) = solved(&format!("{PANEL}starboard := left mirrored({word})\n\
            across := line(left.b, starboard.b)\nstep := line(left.p[1], starboard.p[1])\n"));
        assert_eq!(crate::common::freedoms(&one.sketch), crate::common::freedoms(&sk), "{word}");
        let at = |n: &str| sk.world_point(crate::common::at_path(&e, n).i());
        for n in ["edge.p1", "edge.p2", "b", "e", "h", "p[0]", "p[2]", "round.start", "hole.center"] {
            let mut a = at(&format!("left.{n}"));
            // one on the mirror is its own image, by a second name
            let b = match e.map.entity_path(&sk, &format!("starboard.{n}")) {
                Some(p) => sk.world_point(p.i()),
                None => a,
            };
            a[k] = -a[k];
            assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-9), "{word} {n}: {a:?} against {b:?}");
        }
        // read by a statement, a block's copy by its index too
        let step = &sk.lines[crate::common::at_path(&e, "step").i()];
        let (mut p, q) = (sk.world_point(step.p1 as usize), sk.world_point(step.p2 as usize));
        p[k] = -p[k];
        assert!((0..3).all(|i| (p[i] - q[i]).abs() < 1e-9), "{word}: {p:?} against {q:?}");
        let (l, r) = (solid(&e, "left.body"), solid(&e, "starboard.body"));
        let (left, right) = (sk.exact_solid(l).unwrap(), sk.exact_solid(r).unwrap());
        assert_eq!(corners(&right), reflected(corners(&left), k), "{word}");
        right.brep.check(1e-9 * right.brep.size()).unwrap();
        let (vl, vr) = (props::volume(&left.brep), props::volume(&right.brep));
        assert!(vr > 0.0 && (vl - vr).abs() <= 1e-9 * vl, "{word}: {vr} against {vl}");
        let (fl, fr) = (sk.evaluated_solid(l, Policy::Report).unwrap(),
                        sk.evaluated_solid(r, Policy::Report).unwrap());
        assert!((fl.volume() - fr.volume()).abs() <= 1e-9 * fl.volume(), "{word}");
        // the cutter's image is no part, as the cutter is none
        assert_eq!(objects(&e, &sk), ["left.body", "starboard.body"], "{word}");
    }
}

/// An image's arc runs its source's way round: over the same part of the circle, its middle the
/// source's middle reflected, in each of the three planes.
#[test]
fn an_arc_mirrored_by_name_runs_over_its_reflection() {
    for (word, k) in [("side", 0), ("front", 1), ("top", 2)] {
        let (e, sk) = solved(&format!("{PANEL}other := left.round mirrored({word})\n"));
        let points = |n: &str| {
            let a = sk.arcs[crate::common::at_path(&e, n).i()].clone();
            [a.center, a.start, a.end].map(|p| sk.world_point(p as usize))
        };
        let length = |n: &str| gcs_core::report::positions(&sk, &e.map).into_iter()
            .find(|(m, _)| *m == format!("{n}.length")).unwrap().1;
        let (a, b) = (points("left.round"), points("other"));
        let flat = |mut p: [f64; 3]| { p[k] = -p[k]; p };
        let near = |p: [f64; 3], q: [f64; 3]| (0..3).all(|i| (p[i] - q[i]).abs() < 1e-9);
        // the ends may be told either way round, the arc running counter-clockwise in its plane
        let ends = [flat(a[1]), flat(a[2])];
        assert!(near(flat(a[0]), b[0]), "{word}");
        assert!((near(ends[0], b[1]) && near(ends[1], b[2]))
                || (near(ends[0], b[2]) && near(ends[1], b[1])), "{word}: {ends:?} against {b:?}");
        let quarter = 5.0 * std::f64::consts::PI;
        assert!((length("left.round") - quarter).abs() < 1e-9);
        assert!((length("other") - quarter).abs() < 1e-9, "{word}: {}", length("other"));
    }
}

/// **A solid is mirrored by name**, and an image of an image is the solid turned: whatever a
/// statement after it does to the source is in the image, and a body may be cut by one.
#[test]
fn a_solid_is_mirrored_by_name() {
    let (e, sk) = solved("unit mm
use std
use std.solids (cut, union, Prism)
in std.top {
  a := fix((5mm, 1mm)) point
  b := fix((15mm, 2mm)) point
  c := fix((7mm, 9mm)) point
  slab := face(a, b, c, -> close)
  o := fix((8mm, 4mm)) point
  round := radius(1mm) circle(center: o)
  bore := face(round)
  w0 := fix((-20mm, -20mm)) point
  w1 := fix((20mm, -20mm)) point
  w2 := fix((20mm, 20mm)) point
  w3 := fix((-20mm, 20mm)) point
  wide := face(w0, w1, w2, w3, -> close)
}
wedge := solid(Prism(slab, from: 0mm, to: 4mm))
other := wedge mirrored(side)
turned := other mirrored(front)
plate := solid(Prism(wide, from: -2mm, to: 2mm))
other cut plate
drill := solid(Prism(bore, from: -1mm, to: 5mm))
drill cut wedge
");
    let made = ["wedge", "other", "turned"].map(|n| sk.exact_solid(solid(&e, n)).unwrap());
    let volume = |x: &gcs_core::solid::Exact| props::volume(&x.brep);
    let want = 4.0 * (39.0 - std::f64::consts::PI);
    let within = |x: f64, w: f64| assert!((x - w).abs() <= 1e-9 * w, "{x} against {w}");
    made.iter().for_each(|x| {
        x.brep.check(1e-9 * x.brep.size()).unwrap();
        within(volume(x), want);
    });
    assert_eq!(corners(&made[1]), reflected(corners(&made[0]), 0));
    assert_eq!(corners(&made[2]), reflected(corners(&made[1]), 1));
    let plate = sk.exact_solid(solid(&e, "plate")).unwrap();
    within(volume(&plate), 4.0 * 1600.0 - want / 2.0);
}

/// An instance standing in a frame that leans, drawn in the frame's own datums, and a point of the
/// frame itself: each image is the reflection in the world's plane.
#[test]
fn what_stands_in_a_frame_is_mirrored_by_name() {
    let (e, sk) = solved("unit mm
use std
use std.solids (Prism)
use std.place (faces)
component Tab(h: Length) {
  in std.top {
    a := fix((0mm, 0mm)) point
    b := fix((10mm, 0mm)) point
    c := fix((4mm, 6mm)) point
    f := face(a, b, c, -> close)
  }
  body := solid(Prism(f, from: 0mm, to: h))
}
in (g := frame) {
  tab := Tab(h: 3mm)
  loose := fix((1mm, 2mm, 3mm)) point
}
g faces(turn: 30deg, lean: 20deg) std.top
fix(origin == (30mm, 12mm, 4mm)) g
star := tab mirrored(side)
stray := loose mirrored(side)
");
    let at = |n: &str| sk.world_point(crate::common::at_path(&e, n).i());
    for (a, b) in [("tab.b", "star.b"), ("tab.c", "star.c"), ("loose", "stray")] {
        let (a, b) = (at(a), at(b));
        assert!((a[0] + b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9
                    && (a[2] - b[2]).abs() < 1e-9, "{a:?} against {b:?}");
    }
    let x = ["tab.body", "star.body"].map(|n| sk.exact_solid(solid(&e, n)).unwrap());
    assert_eq!(corners(&x[1]), reflected(corners(&x[0]), 0));
}

/// **A call given what a reflection would part it from is refused, and told the form that works**
/// (E112, [0.310]): mirror what the instance drew.
#[test]
fn a_mirrored_call_given_a_point_names_the_form_that_works() {
    let e = |b: &str| PANEL.replace("left := Panel(sill, head)\n", b);
    refused(&e("right := Panel(sill, head) mirrored(side)\n"), "E112",
            "`drawn := C(…)`, then `right := drawn mirrored(side)`", "sill");
}

/// An instance mirrored by name prints as it is written.
#[test]
fn an_instances_image_prints_back() {
    let e = read(&format!("{PANEL}starboard := left mirrored(side)\n"));
    let st = e.program.root().body.last().unwrap();
    let mut printed = String::new();
    gcs_core::syntax::write_stmt_to(&mut printed, &st.kind).unwrap();
    assert_eq!(printed, "starboard := left mirrored(side)");
    // and takes no hint from a solve that moved what it is of: it has no number of its own
    let free = PANEL.replace("b := fix((45mm, 0mm)) point", "b := point hint((45, 0))");
    let (prog, _, _) = gcs_core::library::parse_linked(
        &format!("{free}starboard := left mirrored(side)\n"));
    let e = gcs_core::program::elaborate(&prog);
    let mut sk = e.sketch.clone();
    let b = crate::common::at_path(&e, "left.b").i();
    let x = sk.point_params(b)[0] as usize;
    sk.params[x].value += 3.0;
    let edit = gcs_core::edit::commit_seeds(&e, &sk, &prog);
    let text = &edit.text;
    assert!(text.contains("point hint((48") && text.ends_with("starboard := left mirrored(side)\n"),
            "{text}");
}

/// **An image is a part of its own in an assembly's file**, written by the export's own recipe with
/// its source's volume.
#[test]
fn a_named_image_is_a_part_of_an_assembly() {
    let e = read(&format!("{PANEL}starboard := left mirrored(side)\n"));
    let (a, _) = crate::common::built(&e, "left.body");
    let (b, _) = crate::common::built(&e, "starboard.body");
    let (va, vb) = (props::volume(&a.solid), props::volume(&b.solid));
    assert!(vb > 0.0 && (va - vb).abs() <= 1e-9 * va, "{vb} against {va}");
    b.solid.check(1e-9 * b.solid.size()).unwrap();
}

/// **A swept body's image is its exact build reflected**: a rod with a groove a wheel fed along it
/// leaves, off the mirror's own symmetry, and the image's volume the body's.
#[test]
fn a_swept_bodys_image_is_its_build_reflected() {
    let slide = include_str!("../../examples/solid_sweeps/slide.sv");
    let mut e = read(&format!("{slide}\nim := rod mirrored(side)\n"));
    e.sketch = crate::common::solved(&e);
    let ((a, _), (b, said)) = (crate::common::built(&e, "rod"), crate::common::built(&e, "im"));
    assert!(said.contains("`im` is `rod` reflected"), "{said}");
    b.solid.check(1e-9 * b.solid.size()).unwrap();
    let (va, vb) = (props::volume(&a.solid), props::volume(&b.solid));
    assert!(va < 1500.0 && (va - vb).abs() <= 1e-9 * va, "{vb} against {va}");
    let at = |x: &gcs_core::brep::topo::Brep, s: f64| {
        let mut c: Vec<[i64; 3]> = x.vertices().iter()
            .map(|v| [s * v.p[0], v.p[1], v.p[2]].map(|x| (x * 1e6).round() as i64)).collect();
        c.sort();
        c
    };
    assert_eq!(at(&a.solid, -1.0), at(&b.solid, 1.0));
}

/// **An image and a reading at an instant are each of the other, however deep**: a point and a
/// solid read at a roll, mirrored, and read again, by name and as members of an instance's image.
#[test]
fn an_image_is_of_a_reading_and_a_reading_of_an_image() {
    let (e, sk) = solved("unit mm\nuse std\nuse std.solids (Prism)\n\
        component C(x: Point, b: Solid) {\n  y := x at(under: std.z) 90deg\n  \
        t := b at(under: std.z) 90deg\n}\nx := fix((4mm, 5mm, 6mm)) point\n\
        in std.top {\n  c := fix((4mm, 5mm)) point\n  disc := radius(2mm) circle(center: c)\n}\n\
        brick := solid(Prism(face(disc), from: 0mm, to: 2mm))\n\
        y := x at(under: std.z) 90deg\nz := y mirrored(side)\nw := z at(under: std.z) 90deg\n\
        v := w mirrored(side)\nturned := brick at(under: std.z) 90deg\n\
        other := turned mirrored(side)\nagain := other at(under: std.z) 90deg\n\
        l := C(x, brick)\nr := l mirrored(side)\nq := r.y at(under: std.z) 90deg\n\
        s := r.t at(under: std.z) 90deg\n");
    for (name, want) in [("z", [5.0, 4.0, 6.0]), ("w", [-4.0, 5.0, 6.0]), ("v", [4.0, 5.0, 6.0]),
                         ("q", [-4.0, 5.0, 6.0])] {
        let p = sk.world_point(e.map.ent_named(name).expect(name).i());
        assert!((0..3).all(|k| (p[k] - want[k]).abs() < 1e-8), "{name}: {p:?} for {want:?}");
    }
    for name in ["again", "s"] {
        let b = sk.evaluated_solid(solid(&e, name), Policy::Report).unwrap().world_bounds();
        let (want, got) = ([-6.0, 3.0, 0.0, -2.0, 7.0, 2.0], b.lo.into_iter().chain(b.hi));
        assert!(got.zip(want).all(|(a, w)| (a - w).abs() < 1e-8), "{name}: {:?} {:?}", b.lo, b.hi);
    }
}

/// A square lofted to `end`, drawn in a plane 30 on about its own centre, in a component.
fn duct(end: &str, round: &str) -> String {
    format!("component Duct() {{
  e := plane
  fix(origin == (0mm, 30mm, 0mm)) e
  fix(dir == (1, 0, 0)) e.u
  fix(dir == (0, 0, 1)) e.v
  in std.front {{
    a0 := fix((-10, -10)) point
    a1 := fix((10, -10)) point
    a2 := fix((14, 10)) point
    a3 := fix((-10, 10)) point
  }}
  in e {{
{end}  }}
  a := face(a0, a1, a2, a3, -> close)
  b := face({round})
  param s: Scalar over (0, 1)
  body := solid({{ p | some s: p in std.stations.Ruled(a, b).f at s }})
}}
")
}

/// **A loft's mirror image is its loft reflected** (#1689): its walls, their edges and its caps,
/// where the rails join lines and where they join a line to an arc over the arc's weights; and
/// its STEP file is read back to the volume.
#[test]
fn a_mirrored_loft_is_its_reflection() {
    use gcs_core::brep::{step, step_check, step_read};
    let lines = "    b0 := fix((-5, -6)) point\n    b1 := fix((5, -6)) point\n    \
        b2 := fix((5, 6)) point\n    b3 := fix((-5, 6)) point\n";
    // two half turns and two lines, the arcs' far ends found by the solve
    let slot = "    q := fix((5, 0)) point\n    o := fix((-5, 0)) point\n    \
        b0 := fix((-5, -6)) point\n    b1 := fix((5, -6)) point\n    b2 := point hint((5, 6))\n    \
        b3 := point hint((-5, 6))\n    k0 := line(b0, b1)\n    k1 := arc(q, b1, b2)\n    \
        k2 := line(b2, b3)\n    k3 := arc(o, b3, b0)\n    construction v1 := line(b1, b2)\n    \
        vertical v1\n    construction v3 := line(b3, b0)\n    vertical v3\n";
    for (what, end, round) in [("lines", lines, "b0, b1, b2, b3, -> close"),
                               ("arcs", slot, "k0, k1, k2, k3")] {
        let src = format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.stations\n{}right := Duct()\n\
                           left := Duct() mirrored(front)\n", duct(end, round));
        let (e, sk) = solved(&src);
        let [right, left] = ["right.body", "left.body"].map(|n|
            sk.exact_solid(solid(&e, n)).unwrap_or_else(|m| panic!("{what}, {n}: {m}")));
        left.brep.check(1e-9 * left.brep.size()).unwrap_or_else(|k| panic!("{what}: {}", k.msg));
        assert_eq!(corners(&left), reflected(corners(&right), 1), "{what}");
        let (vr, vl) = (props::volume(&right.brep), props::volume(&left.brep));
        assert!(vl > 0.0 && (vl - vr).abs() <= 1e-9 * vr, "{what}: {vl} against {vr}");
        reflected_faces_hold(&right.brep, &left.brep);
        let text = step::write(&left.brep, "left", 1e-4, step::Fit::Exact).unwrap();
        step_check::verify(&text, &step_check::Solid::of(&left.brep)).unwrap();
        let read = step_read::read(&text).unwrap_or_else(|e| panic!("{what}: {e:?}"));
        let v = props::volume(&read[0].brep);
        assert!((v - vl).abs() <= 1e-6 * vl, "{what}: read back {v} against {vl}");
    }
}

/// A foot off every plane of its own, drawn once: `body` an L of a base and a post, in a component.
const LEG: &str = "component Leg() gives (body: solid) {
  in std.top {
    a0 := fix((1mm, 2mm)) point
    a1 := fix((7mm, 2mm)) point
    a2 := fix((7mm, 3mm)) point
    a3 := fix((2mm, 3mm)) point
    a4 := fix((2mm, 6mm)) point
    a5 := fix((1mm, 6mm)) point
    a := face(a0, a1, a2, a3, a4, a5, -> close)
    q0 := fix((1mm, 2mm)) point
    q1 := fix((2mm, 2mm)) point
    q2 := fix((2mm, 3mm)) point
    q3 := fix((1mm, 3mm)) point
    q := face(q0, q1, q2, q3, -> close)
  }
  body := solid(std.solids.Prism(a, from: -20mm, to: -18mm))
  post := solid(std.solids.Prism(q, from: -20mm, to: -15mm))
  post union body
}
";

/// A block the leg `tool` is fed up through by `feed`, whose motion is `way`'s.
fn fed(defs: &str, tool: &str, feed: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, union)\nuse std.motion (slides, screws)\n{LEG}{defs}\
in std.top {{
  w0 := fix((-20mm, -10mm)) point
  w1 := fix((0mm, -10mm)) point
  w2 := fix((0mm, 10mm)) point
  w3 := fix((-20mm, 10mm)) point
  wide := face(w0, w1, w2, w3, -> close)
}}
way := axis
fix(dir == (0, 0, 1)) way
fix(origin == (0, 0, 0)) way
feed := frame
{feed}
block := solid(std.solids.Prism(wide, from: 0mm, to: 10mm))
construction groove := solid({{ p | some t in (0deg, 360deg): p in {tool} at(under: feed) t }})
groove cut block
")
}

/// The volume of `block` as the export builds it, and the box of the vertices its groove leaves:
/// those off the block's own corners.
fn grooved(src: &str) -> (f64, [f64; 6]) {
    let mut e = read(src);
    e.sketch = crate::common::solved(&e);
    let (x, _) = crate::common::built(&e, "block");
    x.solid.check(1e-9 * x.solid.size()).unwrap();
    let mut b = [f64::MAX, f64::MAX, f64::MAX, f64::MIN, f64::MIN, f64::MIN];
    for v in x.solid.vertices() {
        let corner = |x: f64, a: f64, b: f64| (x - a).abs() < 1e-9 || (x - b).abs() < 1e-9;
        if corner(v.p[0], -20.0, 0.0) && corner(v.p[1], -10.0, 10.0) { continue }
        for k in 0..3 {
            b[k] = b[k].min(v.p[k]);
            b[k + 3] = b[k + 3].max(v.p[k]);
        }
    }
    (props::volume(&x.solid), b)
}

/// **A mirrored instance's solid cuts, swept, where its image is** (#1835): read as a tool by a
/// sweep outside the instance it is the image, whichever way the mirror is written, fed along a line
/// and along a screw, handed on as a solid of its own, and mirrored back.
#[test]
fn a_mirrored_tool_cuts_where_its_image_is() {
    let by_name = "right := Leg()\ntool := right.body mirrored(side)\n";
    let instance = "tool := Leg() mirrored(side)\n";
    let same = |a: (f64, [f64; 6]), b: (f64, [f64; 6]), what: &str| {
        assert!((a.0 - b.0).abs() < 1e-6, "{what}: {} against {}", a.0, b.0);
        assert!(a.1.iter().zip(b.1).all(|(x, y)| (x - y).abs() < 1e-6), "{what}: {:?} against {:?}", a.1, b.1);
    };
    let slide = "feed slides(40mm) way";
    let want = (3910.0, [-7.0, 2.0, 0.0, -1.0, 6.0, 10.0]);
    same(grooved(&fed(by_name, "tool", slide)), want, "by name");
    same(grooved(&fed(instance, "tool.body", slide)), want, "the instance's");
    let given = format!("{instance}copy := solid(tool.body)\n");
    same(grooved(&fed(&given, "copy", slide)), want, "a solid of it");
    let screw = "feed screws(400mm) way";
    same(grooved(&fed(instance, "tool.body", screw)), grooved(&fed(by_name, "tool", screw)), "a screw");
}

/// **What the page draws and what a file is measured against read the image too** (#1835).
#[test]
fn a_field_and_a_meter_read_a_mirrored_tool_where_its_image_is() {
    use gcs_core::solid::{accuracy::{Meter, Options}, MaterialField};
    let src = fed("tool := Leg() mirrored(side)\n", "tool.body", "feed slides(40mm) way");
    let mut e = read(&src);
    e.sketch = crate::common::solved(&e);
    let field = MaterialField::read(&e.sketch, solid(&e, "block"), 1e-9).unwrap();
    assert!(field.value([-5.0, 2.5, 5.0]) > 0.4, "the groove is cut where the image went");
    assert!(field.value([-10.0, 0.0, 5.0]) < -1.0);
    // the instance's own solid, whole: a point of its image is in it, of its preimage not
    let meter = Meter::read(&e.sketch, solid(&e, "tool.body"), Options::in_units(1.0)).unwrap();
    assert!(meter.field([-5.0, 2.5, -19.0]) < -0.4 && meter.field([5.0, 2.5, -19.0]) > 1.0);
    let near = meter.nearest([-7.5, 2.5, -19.0]).unwrap();
    assert!((near.distance.abs() - 0.5).abs() < 1e-9 && (near.foot[0] + 7.0).abs() < 1e-9
        && (near.normal[0] + 1.0).abs() < 1e-9, "{near:?}");
}

/// **The page's build of a mirrored solid stands where the drawing's does** (#1835): the surface a
/// host builds (`export::Builder`) and supplies is drawn where the solid is published — a mirrored
/// instance's own, one a sweep cuts, and a block cut by a mirrored tool.  A body outside the
/// instance that reads its swept solid is refused by name, in the page and the export alike.
#[test]
fn a_supplied_build_of_a_mirrored_solid_stands_where_its_image_is() {
    use gcs_core::brep::export::{Builder, Display};
    let swept = "unit mm\nuse std\nuse std.solids (cut)\ncomponent Cut() gives (body: solid) {\n  in std.top {
    c := fix((8mm, 0mm)) point\n    k := radius(2mm) circle(center: c)
    w0 := fix((1mm, 1mm)) point\n    w1 := fix((20mm, 1mm)) point
    w2 := fix((20mm, 9mm)) point\n    w3 := fix((1mm, 9mm)) point
    wide := face(w0, w1, w2, w3, -> close)\n  }
  tool := solid(std.solids.Prism(face(k), from: -1mm, to: 11mm))
  body := solid(std.solids.Prism(wide, from: 0mm, to: 10mm))
  construction groove := solid({ p | some t in (0deg, 60deg): p in tool at(under: std.z) t })
  groove cut body\n}\nm := Cut() mirrored(side)\n";
    let still = format!("{}\nleft := Plate(w: 11mm, d: 6mm, h: 4mm) mirrored(side)\n", doc(PLATE, ""));
    let tooled = fed("tool := Leg() mirrored(side)\n", "tool.body", "feed slides(40mm) way");
    let paged = |src: &str, name: &str| {
        let mut e = read(src);
        e.sketch = crate::common::solved(&e);
        let (sk, i) = (&e.sketch, solid(&e, name));
        sk.supply_objects(true);
        assert!(!sk.object_jobs().is_empty());
        let mut b = Builder::new(sk, sk.job_of(i)).map_err(|r| r.message)?;
        while !b.step().map_err(|r| r.message)? {}
        sk.supply_object(sk.job_of(i), Display::read(&b.display().unwrap().bytes()).unwrap()).unwrap();
        let b = sk.evaluated_solid(i, Policy::Mesh)?.world_bounds();
        Ok::<_, String>([b.lo[0], b.hi[0]])
    };
    for (src, name, want) in [(still.as_str(), "left.body", [-11.0, -1.0]), (swept, "m.body", [-20.0, -1.0]),
                              (&tooled, "block", [-20.0, 0.0])] {
        let got = paged(src, name).unwrap();
        assert!((0..2).all(|k| (got[k] - want[k]).abs() < 1e-9), "{name}: {got:?} for {want:?}");
    }
    let outside = format!("{swept}out := solid(m.body)\n");
    let mut e = read(&outside);
    e.sketch = crate::common::solved(&e);
    let (r, _) = crate::common::saying(|say| gcs_core::brep::export::exact(&e.sketch, solid(&e, "out"), None, None, say));
    for why in [paged(&outside, "out").unwrap_err(), r.err().unwrap().message] {
        assert!(why.contains("`m.body` is a mirrored instance's solid with a sweep in it"), "{why}");
    }
}
