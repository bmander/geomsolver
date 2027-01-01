//! **The kernel: a solid is a term, and every answer is a classification against it.**
//!
//! The numbers here are arithmetic a reader can do — a block is `w · h · d`, a block less a bore
//! is that less the faceted circle's own area times the depth — because a kernel checked against
//! another kernel is two implementations agreeing and a kernel checked against arithmetic is one
//! that is right.  The faceted area is *exact*: a tessellated circle is a polygon, and its area
//! is a closed form, so the comparison has no tolerance to argue about beyond the solve's.

use gcs_core::mesh;
use gcs_core::model::{EntRef, Extent, Sense, Sketch, SolidDef};
use gcs_core::solid;

const UNIT: f64 = solid::REPORT_UNIT;

/// A closed loop of lines through the given page points, as a face.
fn poly_face(sk: &mut Sketch, pts: &[(f64, f64)], name: &str) -> usize {
    let ids: Vec<usize> = pts.iter().map(|&(x, y)| sk.point(x, y, false, "")).collect();
    let mut edges = Vec::new();
    let mut names = Vec::new();
    for i in 0..ids.len() {
        let j = (i + 1) % ids.len();
        edges.push(EntRef::line(sk.line(ids[i], ids[j])));
        names.push(format!("e{i}"));
    }
    sk.face(edges, names, name)
}

fn rect_face(sk: &mut Sketch, x0: f64, y0: f64, x1: f64, y1: f64, name: &str) -> usize {
    poly_face(sk, &[(x0, y0), (x1, y0), (x1, y1), (x0, y1)], name)
}

fn circle_face(sk: &mut Sketch, c: (f64, f64), r: f64, name: &str) -> usize {
    let ctr = sk.point(c.0, c.1, false, "");
    let ci = sk.circle(ctr, r, "");
    sk.face(vec![EntRef::circle(ci)], vec!["rim".into()], name)
}

fn prism(sk: &mut Sketch, face: usize, from: f64, to: f64, name: &str) -> usize {
    sk.solid(
        SolidDef::Prism { face: face as u32, from: Extent::at(from), to: Extent::at(to), draft: None },
        name,
    )
}

fn volume(sk: &Sketch, si: usize) -> f64 {
    mesh::volume(&sk.solid_boundary(si, UNIT))
}

/// The area of the polygon a circle of radius `r` is tessellated into at `unit` — the exact
/// number a faceted bore removes, so the test compares one closed form against another.
fn facet_area(r: f64, unit: f64) -> f64 {
    let tol = gcs_core::curve::flatness(unit);
    let step = if r > tol { 2.0 * (1.0 - tol / r).acos() } else { std::f64::consts::TAU };
    let n = ((std::f64::consts::TAU / step).ceil() as usize).clamp(2, 4096) as f64;
    0.5 * n * r * r * (std::f64::consts::TAU / n).sin()
}

#[test]
fn a_block_is_its_own_arithmetic() {
    let mut sk = Sketch::new();
    let f = rect_face(&mut sk, 0.0, 0.0, 60.0, 40.0, "sec");
    let b = prism(&mut sk, f, -30.0, 0.0, "block");
    assert!(
        (volume(&sk, b) - 60.0 * 40.0 * 30.0).abs() < 1e-9,
        "a 60 × 40 face swept 30 is 72000, and got {}",
        volume(&sk, b)
    );
    let bb = mesh::bounds(&sk.solid_boundary(b, UNIT));
    // the page is the front view: u = x, v = z, n = −y, so a prism runs along −n = +y
    assert!((bb.hi[0] - 60.0).abs() < 1e-9 && (bb.hi[2] - 40.0).abs() < 1e-9);
    assert!((bb.hi[1] - bb.lo[1] - 30.0).abs() < 1e-9, "thirty deep");
}

#[test]
fn a_bore_takes_exactly_the_polygon_it_is_faceted_into() {
    let mut sk = Sketch::new();
    let f = rect_face(&mut sk, 0.0, 0.0, 60.0, 40.0, "sec");
    let block = prism(&mut sk, f, -30.0, 0.0, "block");
    let bf = circle_face(&mut sk, (30.0, 20.0), 5.0, "bore_f");
    let bore = prism(&mut sk, bf, -30.0, 0.0, "bore");
    let body = sk.solid(
        SolidDef::Body { stock: block as u32, on: vec![], through: vec![bore as u32], bound: vec![] },
        "body",
    );
    let want = (60.0 * 40.0 - facet_area(5.0, UNIT)) * 30.0;
    // the facet term's, which a solid's evaluation takes where the exact B-rep is not built
    let csg = solid::resolve(&sk, body, UNIT);
    let got = mesh::volume(&gcs_core::csg::boundary(&csg, csg.epsilon()));
    assert!((got - want).abs() < 1e-6 * want.abs(), "block less a through bore: want {want}, got {got}");
    assert!(facet_area(5.0, UNIT) <= std::f64::consts::PI * 25.0, "a facet is inside the circle");
}

#[test]
fn a_pattern_on_two_rings_is_put_together_once() {
    // issue #313: two rings lying apart and a block bridging them in each of 24 places, each
    // block 0.5 into each ring — a winding's end turns and its coil sides.  Written as a run of
    // unions, the kernel built the rings' tree once a union and handed them back in the pieces
    // that tree had cut them into, so each union started from more: 3,616 facets became 280,000
    // pieces, and fifty-one unions took a minute.
    let mut sk = Sketch::new();
    let outer = circle_face(&mut sk, (0.0, 0.0), 60.0, "outer");
    let inner = circle_face(&mut sk, (0.0, 0.0), 40.0, "inner");
    let ring = |sk: &mut Sketch, from: f64, to: f64, name: &str| {
        let o = prism(sk, outer, from, to, &format!("{name}_o"));
        let i = prism(sk, inner, from - 1.0, to + 1.0, &format!("{name}_i"));
        sk.solid(SolidDef::Body { stock: o as u32, on: vec![], through: vec![i as u32], bound: vec![] }, name)
    };
    let (near, far) = (ring(&mut sk, -16.0, -10.0, "near"), ring(&mut sk, 10.0, 16.0, "far"));
    let (n, s) = (24, 6.0);
    let blocks: Vec<u32> = (0..n)
        .map(|k| {
            let t = std::f64::consts::TAU * k as f64 / n as f64;
            let at = |du: f64, dv: f64| {
                let (u, v) = (50.0 + du, dv);
                (u * t.cos() - v * t.sin(), u * t.sin() + v * t.cos())
            };
            let h = s / 2.0;
            let f = poly_face(&mut sk, &[at(-h, -h), at(h, -h), at(h, h), at(-h, h)], &format!("b{k}_f"));
            prism(&mut sk, f, -10.5, 10.5, &format!("b{k}")) as u32
        })
        .collect();
    let ring_v = (facet_area(60.0, UNIT) - facet_area(40.0, UNIT)) * 6.0;
    let want = 2.0 * ring_v + n as f64 * s * s * (21.0 - 2.0 * 0.5);
    let pieces = |sk: &Sketch, body: usize| {
        let csg = solid::resolve(sk, body, UNIT);
        gcs_core::csg::boundary(&csg, csg.epsilon())
    };
    let rings = sk.solid(SolidDef::Body { stock: near as u32, on: vec![far as u32], through: vec![], bound: vec![] }, "r");
    let rings = pieces(&sk, rings).len();
    // the rings first and the blocks after, and the blocks first: a union is one set
    let mut on: Vec<u32> = std::iter::once(far as u32).chain(blocks.iter().copied()).collect();
    let rings_first = sk.solid(SolidDef::Body { stock: near as u32, on: on.clone(), through: vec![], bound: vec![] }, "w");
    on.reverse();
    let blocks_first = sk.solid(SolidDef::Body { stock: near as u32, on, through: vec![], bound: vec![] }, "v");
    for body in [rings_first, blocks_first] {
        let got = pieces(&sk, body);
        let v = mesh::volume(&got);
        assert!((v - want).abs() < 1e-9 * want, "two rings and the blocks: want {want}, got {v}");
        // what no block reaches comes through whole: the blocks add pieces in proportion to their
        // own six faces, and nothing to the rings' (each 66,000 pieces, its caps' fans clipped by
        // its bore; 192,634 in all before)
        let added = got.len() - rings;
        assert!(added < 10 * 6 * n, "{added} pieces more than the rings' {rings}");
    }
}

#[test]
fn a_flush_bore_and_one_drilled_past_are_the_same_solid() {
    // the coplanar case, and the one a tolerant kernel gets wrong: the bore's cap lands exactly
    // on the block's own face, so a sliver either survives as a face or eats one
    let make = |depth: f64| {
        let mut sk = Sketch::new();
        let f = rect_face(&mut sk, 0.0, 0.0, 60.0, 40.0, "sec");
        let block = prism(&mut sk, f, -30.0, 0.0, "block");
        let bf = circle_face(&mut sk, (30.0, 20.0), 5.0, "bore_f");
        let bore = prism(&mut sk, bf, -depth, 0.0, "bore");
        let body = sk.solid(
            SolidDef::Body { stock: block as u32, on: vec![], through: vec![bore as u32], bound: vec![] },
            "body",
        );
        let b = sk.solid_boundary(body, UNIT);
        (mesh::volume(&b), b.len())
    };
    let flush = make(30.0);
    let past = make(32.0);
    let hair = make(30.0 + 1e-10);
    assert!((flush.0 - past.0).abs() < 1e-6, "flush {} vs drilled past {}", flush.0, past.0);
    assert_eq!(flush.1, past.1, "and the same faces, not a sliver more");
    // a hair's difference in the input is a hair's difference in the answer and *no new face*:
    // the sliver a tolerant kernel leaves at a coincidence is what this is watching for
    assert_eq!(flush.1, hair.1, "a cap a hair past the face makes no extra face");
    assert!((flush.0 - hair.0).abs() < 1e-6, "and no measurable difference in volume");
}

#[test]
fn a_boss_adds_and_the_shared_face_is_counted_once() {
    let mut sk = Sketch::new();
    let f = rect_face(&mut sk, 0.0, 0.0, 60.0, 40.0, "sec");
    let block = prism(&mut sk, f, -30.0, 0.0, "block");
    let bf = rect_face(&mut sk, 20.0, 10.0, 40.0, 30.0, "boss_f");
    let boss = prism(&mut sk, bf, 0.0, 10.0, "boss");
    let body = sk.solid(
        SolidDef::Body { stock: block as u32, on: vec![boss as u32], through: vec![], bound: vec![] },
        "body",
    );
    let want = 60.0 * 40.0 * 30.0 + 20.0 * 20.0 * 10.0;
    let got = volume(&sk, body);
    assert!((got - want).abs() < 1e-6, "a boss on a block adds: want {want}, got {got}");
    // the block's own near face is drawn once, and where the boss stands on it, not at all
    let b = sk.solid_boundary(body, UNIT);
    let near: f64 = b.iter().filter(|p| &*p.path == "block.near").map(|p| p.area()).sum();
    assert!(
        (near - (60.0 * 40.0 - 20.0 * 20.0)).abs() < 1e-6,
        "the near face less the boss's footprint, and got {near}"
    );
    assert!(!b.iter().any(|p| &*p.path == "boss.far"), "the boss's own base is inside the block");
}

#[test]
fn a_revolution_is_pappus() {
    // a rectangle turned about a line beside it is a ring: 2πR·A, to the faceting
    let mut sk = Sketch::new();
    let f = rect_face(&mut sk, 10.0, 0.0, 14.0, 6.0, "sec");
    let a = sk.point(0.0, 0.0, false, "");
    let b = sk.point(0.0, 10.0, false, "");
    let ax = sk.line(a, b);
    let full = sk.solid(
        SolidDef::Revolve {
            face: f as u32,
            axis: EntRef::line(ax),
            sweep: Extent::at(std::f64::consts::TAU),
            sense: Sense::Ccw,
        },
        "ring",
    );
    let want = std::f64::consts::TAU * 12.0 * (4.0 * 6.0);
    let got = volume(&sk, full);
    assert!((got - want).abs() < 2e-3 * want, "Pappus: want ≈ {want}, got {got}");
    assert!(got <= want + 1e-9, "a faceted turn is inside the true one");

    let quarter = sk.solid(
        SolidDef::Revolve {
            face: f as u32,
            axis: EntRef::line(ax),
            sweep: Extent::at(std::f64::consts::FRAC_PI_2),
            sense: Sense::Ccw,
        },
        "quarter",
    );
    let q = volume(&sk, quarter);
    assert!((q - got / 4.0).abs() < 2e-3 * want, "a quarter turn is a quarter of it: {q}");
}

#[test]
fn partial_revolutions_keep_both_caps_on_either_side_of_the_axis() {
    // Issue #50.1: the negative-x meridian was clockwise, so ear clipping emitted no caps.
    // A translation exposes their missing volume contribution; a concave section also checks
    // that clipping tests points inside ears with the correct orientation.
    let rectangle = [(10.0, 0.0), (14.0, 0.0), (14.0, 6.0), (10.0, 6.0)];
    let concave = [(10.0, 0.0), (14.0, 0.0), (14.0, 2.0), (12.0, 2.0), (12.0, 6.0), (10.0, 6.0)];
    for (profile, area, radial_moment) in
        [(&rectangle[..], 24.0, 288.0), (&concave[..], 16.0, 184.0)]
    {
        for side in [-1.0, 1.0] {
            for (dx, dy) in [(0.0, 1.0), (0.0, -1.0), (1.0, 0.0), (-1.0, 0.0)] {
                for sense in [Sense::Ccw, Sense::Cw] {
                    for degrees in [90.0_f64, 270.0] {
                        let mut origin_volume: Option<f64> = None;
                        for shift in [0.0, 100.0] {
                            let context = format!(
                                "area={area}, side={side}, ax=({dx},{dy}), sense={sense:?}, sweep={degrees}, shift={shift}"
                            );
                            let mut sk = Sketch::new();
                            let pts: Vec<_> = profile.iter()
                                .map(|&(r, z)| {
                                    (shift + side * r * dy + z * dx, shift - side * r * dx + z * dy)
                                })
                                .collect();
                            let f = poly_face(&mut sk, &pts, "sec");
                            let a = sk.point(shift, shift, true, "a");
                            let b = sk.point(shift + 10.0 * dx, shift + 10.0 * dy, true, "b");
                            let ax = sk.line(a, b);
                            let sweep = degrees.to_radians();
                            let si = sk.solid(
                                SolidDef::Revolve {
                                    face: f as u32,
                                    axis: EntRef::line(ax),
                                    sweep: Extent::at(sweep),
                                    sense,
                                },
                                "result",
                            );
                            let boundary = sk.solid_boundary(si, UNIT);
                            for cap in ["result.start", "result.end"] {
                                let got: f64 = boundary.iter()
                                    .filter(|p| *p.path == *cap).map(|p| p.area()).sum();
                                assert!(
                                    (got - area).abs() < 1e-8,
                                    "{context}: {cap} area {got}, expected {area}"
                                );
                            }
                            let got = mesh::volume(&boundary);
                            let want = sweep * radial_moment;
                            assert!(
                                (got - want).abs() < want * 1e-4,
                                "{context}: volume {got}, expected approximately {want}"
                            );
                            if let Some(before) = origin_volume {
                                assert!(
                                    (got - before).abs() < 1e-8,
                                    "{context}: translation changed volume from {before} to {got}"
                                );
                            } else {
                                origin_volume = Some(got);
                            }
                            assert_eq!(unpaired(&sk.solid_mesh(si, 0.0)), 0, "{context}: mesh closes");
                            assert_stl_closed(
                                &mesh::stl(&sk.solid_boundary(si, 0.0), "result"), &context,
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Check the actual float32 export, including edge multiplicities, without rounding vertices.
fn assert_stl_closed(bytes: &[u8], context: &str) {
    let mut edges = std::collections::BTreeMap::new();
    for triangle in bytes[84..].chunks_exact(50) {
        let mut vertices = [[0u32; 3]; 3];
        for (i, vertex) in vertices.iter_mut().enumerate() {
            for (k, coordinate) in vertex.iter_mut().enumerate() {
                let offset = 12 + i * 12 + k * 4;
                let value = f32::from_le_bytes(triangle[offset..offset + 4].try_into().unwrap());
                *coordinate = if value == 0.0 { 0 } else { value.to_bits() };
            }
        }
        for i in 0..3 {
            *edges.entry((vertices[i], vertices[(i + 1) % 3])).or_insert(0) += 1;
        }
    }
    assert!(!edges.is_empty(), "{context}: nonempty STL");
    for ((p, q), count) in &edges {
        assert_eq!(edges.get(&(*q, *p)), Some(count), "{context}: STL edge has a matching reverse");
    }
}

#[test]
fn the_answer_does_not_depend_on_the_order_the_features_were_written() {
    // P2, checked in the kernel: both groups of the body rule are sets
    let build = |swap: bool| {
        let mut sk = Sketch::new();
        let f = rect_face(&mut sk, 0.0, 0.0, 60.0, 40.0, "sec");
        let block = prism(&mut sk, f, -30.0, 0.0, "block");
        let h1 = circle_face(&mut sk, (15.0, 20.0), 4.0, "h1");
        let b1 = prism(&mut sk, h1, -30.0, 0.0, "b1");
        let h2 = circle_face(&mut sk, (45.0, 20.0), 4.0, "h2");
        let b2 = prism(&mut sk, h2, -30.0, 0.0, "b2");
        let through =
            if swap { vec![b2 as u32, b1 as u32] } else { vec![b1 as u32, b2 as u32] };
        let body =
            sk.solid(SolidDef::Body { stock: block as u32, on: vec![], through, bound: vec![] }, "body");
        sk.solid_boundary(body, UNIT)
    };
    // the same *solid* either way round — the two groups of the body rule are sets, so the
    // volume and the face count cannot depend on the order the statements were written in.
    // The triangulation may: `a − b1 − b2` and `a − b2 − b1` cut the same surface along
    // different seams, which is a fact about the mesh and not about the object
    let a = build(false);
    let b = build(true);
    assert!(
        (gcs_core::mesh::volume(&a) - gcs_core::mesh::volume(&b)).abs() < 1e-6,
        "one solid, however the features were written down"
    );
    assert_eq!(a.len(), b.len(), "and the same number of faces");
    // and the *same* document twice is bit-identical, which is what determinism means
    let again = build(false);
    assert_eq!(
        gcs_core::mesh::triangles(&a),
        gcs_core::mesh::triangles(&again),
        "the same document gives the same mesh, bit for bit"
    );
}

#[test]
fn a_cylinder_shows_two_silhouettes_and_no_facet_seam() {
    // the draughtsman's rule: a cylinder is two lines and two rims, at every zoom.  Every seam
    // around its wall is a tessellation joint and is `smooth`, so a view draws none of them.
    for unit in [2.0, 0.5, 0.05] {
        let mut sk = Sketch::new();
        let f = circle_face(&mut sk, (0.0, 0.0), 10.0, "rim");
        let cyl = prism(&mut sk, f, -25.0, 0.0, "cyl");
        let es = sk.solid_edges(cyl, unit);
        assert!(!es.is_empty(), "a cylinder has edges at unit {unit}");
        assert!(
            es.iter().filter(|e| !e.smooth).count() > 0,
            "its two rims are corners of the design"
        );
        let creases: Vec<_> = es.iter().filter(|e| !e.smooth).collect();
        // every hard edge is a rim: it lies at one of the two ends
        for e in &creases {
            // the page's normal is −y, so a prism swept from −25 to 0 stands in y ∈ [0, 25]
            let at_end = |p: [f64; 3]| p[1].abs() < 1e-6 || (p[1] - 25.0).abs() < 1e-6;
            assert!(at_end(e.a) && at_end(e.b), "a hard edge of a cylinder is a rim, at {unit}");
        }
    }
}

/// **How far an arc goes is the arc's own fact; which way is the walk's.**
///
/// A face is a loop and a loop is walked in order, so an arc in one is entered by whichever end
/// the walk arrives at — and entered by its `end` it must be walked *backwards over the same
/// stretch of circle*, never forwards over the rest of it.  Normalising `a0 - a1` did the
/// second, so the complement came out: a channel between two concentric arcs — the V-twin
/// plate's plenum, and the shape any annular duct is — closed as a bowtie of twelve times its
/// area and meshed with seventy-six unpaired edges.
///
/// Checked as an area against the closed form, since that is what a bowtie cannot fake, and in
/// **both** orders: an annular sector has one arc walked each way whichever end you start from,
/// so a loop that read correctly one way round would still have been half wrong.
#[test]
fn an_arc_in_a_face_is_walked_the_way_the_arc_goes() {
    let (ri, ro, half) = (20.0, 26.0, 3.0);
    let (t0, t1) = (0.3_f64, 0.3 + std::f64::consts::FRAC_PI_2);
    // the quarter-annulus's own area and volume, which no faceting changes by much
    let want_area = (t1 - t0) / 2.0 * (ro * ro - ri * ri);

    for reversed in [false, true] {
        let mut sk = Sketch::new();
        let o = sk.point(0.0, 0.0, false, "o");
        let at = |sk: &mut Sketch, r: f64, t: f64| sk.point(r * t.cos(), r * t.sin(), false, "");
        let (i0, i1) = (at(&mut sk, ri, t0), at(&mut sk, ri, t1));
        let (o0, o1) = (at(&mut sk, ro, t0), at(&mut sk, ro, t1));
        let a_in = sk.arc(o, i0, i1, "ch_in");
        let a_out = sk.arc(o, o0, o1, "ch_out");
        // `Sketch::arc` takes its radius off the start point, so both are already right
        let c0 = sk.line(i0, o0);
        let c1 = sk.line(o1, i1);
        // the same loop from two starting points, so each arc is entered by each of its ends
        let edges = if reversed {
            vec![EntRef::arc(a_out), EntRef::line(c1), EntRef::arc(a_in), EntRef::line(c0)]
        } else {
            vec![EntRef::arc(a_in), EntRef::line(c0), EntRef::arc(a_out), EntRef::line(c1)]
        };
        let names = vec!["a".into(), "b".into(), "c".into(), "d".into()];
        let f = sk.face(edges, names, "sec");
        let s = prism(&mut sk, f, -half, half, "duct");

        let poly = solid::face_poly(&sk, f, UNIT).expect("the loop closes");
        let n = poly.pts.len();
        let area: f64 = (0..n)
            .map(|k| {
                let (x0, y0) = poly.pts[k];
                let (x1, y1) = poly.pts[(k + 1) % n];
                x0 * y1 - x1 * y0
            })
            .sum::<f64>()
            / 2.0;
        assert!(
            (area.abs() - want_area).abs() < want_area * 1e-3,
            "reversed={reversed}: the sector's area is {area}, not {want_area}",
        );
        // and the solid it sweeps is that area times its depth, and closes
        let v = volume(&sk, s);
        assert!(
            (v - want_area * 2.0 * half).abs() < want_area * 2.0 * half * 2e-3,
            "reversed={reversed}: volume {v}",
        );
        assert_eq!(unpaired(&sk.solid_mesh(s, 0.0)), 0, "reversed={reversed}: the mesh closes");
    }
}

/// **A loop is simple where no two of its sides meet but at a shared corner**, however the reader
/// finds the pairs (#534): stars of random radii, simple, and the same with two corners exchanged,
/// each judged as every pair of sides judges it.
#[test]
fn a_loop_is_simple_as_every_pair_of_its_sides_says() {
    let mut rng = gcs_core::rng::Rng::new(534);
    let (mut simple, mut crossed) = (0, 0);
    for round in 0..200 {
        let n = 5 + round % 40;
        let mut pts: Vec<(f64, f64)> = (0..n).map(|k| {
            let (r, t) = (rng.uniform(5.0, 20.0), std::f64::consts::TAU * k as f64 / n as f64);
            (r * t.cos(), r * t.sin())
        }).collect();
        if round % 2 == 1 {
            let k = rng.uniform(0.0, n as f64 - 2.0) as usize;
            pts.swap(k, k + 2);
        }
        let turn = |a: (f64, f64), b: (f64, f64), c: (f64, f64)|
            (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
        let meet = |i: usize, j: usize| {
            let (a, b, c, d) = (pts[i], pts[(i + 1) % n], pts[j], pts[(j + 1) % n]);
            turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0
        };
        let want = !(0..n).any(|i| (i + 2..n).any(|j| (j + 1) % n != i && meet(i, j)));

        let mut sk = Sketch::new();
        let at: Vec<_> = pts.iter().map(|p| sk.point(p.0, p.1, false, "")).collect();
        let edges = (0..n).map(|i| EntRef::line(sk.line(at[i], at[(i + 1) % n]))).collect();
        let f = sk.face(edges, (0..n).map(|i| format!("e{i}")).collect(), "loop");
        assert_eq!(solid::face_poly(&sk, f, UNIT).is_some(), want, "round {round}: {pts:?}");
        if want { simple += 1 } else { crossed += 1 }
    }
    assert!(simple > 60 && crossed > 60, "{simple} simple, {crossed} crossed");
}

/// Directed edges with no partner — a mesh a printer's validator refuses.
pub(super) fn unpaired(m: &mesh::Mesh) -> usize {
    let mut edges = std::collections::BTreeMap::new();
    let key = |p: &[f64]| (0..3).map(|k| (p[k] * 1e6).round() as i64).collect::<Vec<_>>();
    for t in 0..m.positions.len() / 9 {
        let v: Vec<Vec<i64>> = (0..3).map(|j| key(&m.positions[(t * 3 + j) * 3..])).collect();
        for j in 0..3 {
            *edges.entry((v[j].clone(), v[(j + 1) % 3].clone())).or_insert(0) += 1;
        }
    }
    edges.keys().filter(|(p, q)| !edges.contains_key(&(q.clone(), p.clone()))).count()
}

#[test]
fn revolution_collapses_axis_roundoff_without_leaving_a_microscopic_tube() {
    for error in [-1e-12, 0.0, 1e-12] {
        let mut sk = Sketch::new();
        let face = rect_face(&mut sk, error, 0.0, 5.0, 10.0, "profile");
        let a = sk.point(0.0, 0.0, true, "a");
        let b = sk.point(0.0, 10.0, true, "b");
        let axis = sk.line(a, b);
        let i = sk.solid(SolidDef::Revolve { face: face as u32, axis: EntRef::line(axis),
            sweep: Extent::at(std::f64::consts::TAU), sense: Sense::Ccw }, "turned");
        let solid = sk.evaluated_solid(i, solid::ApproximationPolicy::View { unit: 0.02 }).unwrap();
        assert!(solid.contains_world(solid::WorldPoint([0.0, 0.0, 5.0])), "ax error={error}");
        assert!(!solid.surviving_faces().contains("turned.e3"), "the axial edge sweeps no surface");
        assert_eq!(unpaired(solid.mesh()), 0, "ax error={error}");
    }
}
