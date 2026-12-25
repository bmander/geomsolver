//! **What Open CASCADE's route to a swept cut, now retired, was tested on, built by this kernel** (#699 F): each
//! fixture of `gcs-cli`'s generating harness and of that route's own tests is built here, its boundary lying on
//! an independent reading of the cut, or refused by name at the stage named here.  The bevel pair's
//! tooth spaces are held to the volumes recorded of that route by
//! `gear_crowns::the_regions_cut_the_recorded_tooth_spaces`, and its whole members here.
use crate::common::{built, saying, text::solved};
use fixtures::{gear, motions::{cradle_roll, Observer}, tools::{indexed_ring, lens, post, ring_lens, sphere, torus}};
use gcs_core::brep::{export, mesh, props};
use gcs_core::program::Elaborated;
use gcs_core::solid::export::Stage;
use gcs_core::space::{cross, dot, norm, sub};

type V = [f64; 3];

/// `blank` less `tool` swept over a roll of `roll` degrees either way under `motion`.
fn cut(tool: String, motion: String, roll: f64, blank: String) -> String {
    format!("{tool}{motion}construction removal := solid({{ p | some t in (-{roll}deg, {roll}deg): \
             p in tool at(under: spin, seen_from: observer) t }})\n{blank}")
}

fn turned(p: V, a: f64, axes: [usize; 2], about: [f64; 2]) -> V {
    let (s, c) = a.sin_cos();
    let (x, y) = (p[axes[0]] - about[0], p[axes[1]] - about[1]);
    let mut q = p;
    q[axes[0]] = about[0] + c * x - s * y;
    q[axes[1]] = about[1] + s * x + c * y;
    q
}

/// How far `p` stands outside the post, and how far inside the tool's sweep, read by the tool standing
/// at every step of the roll: nothing of either kernel is in it.  The cut is where neither is positive.
fn outside(p: V, tool: fn(V) -> f64, observer: Observer, roll: f64, post: [f64; 4]) -> [f64; 2] {
    let half = roll.to_radians();
    let n = (2. * half / 2e-4).ceil() as usize;
    let near = (0..=n).map(|k| {
        let t = -half + 2. * half * k as f64 / n as f64;
        let seen = match observer {
            Observer::Parallel => turned(p, t, [0, 1], [0., 0.]),
            Observer::Crossed => turned(p, t, [1, 2], [0., 0.]),
            Observer::Skew => turned(p, t, [1, 2], [0.5, 0.5]),
        };
        tool(turned(seen, -0.25 * t, [0, 1], [2., 0.]))
    }).fold(f64::INFINITY, f64::min);
    let [x, r, low, high] = post;
    [((p[0] - x).hypot(p[1]) - r).max(low - p[2]).max(p[2] - high), -near]
}

/// **Each fixture the native route exported is built on the cut's own boundary**: every facet's middle
/// lies on it to the mesh's sag, material behind it and none before.
#[test]
fn the_native_fixtures_are_built_on_their_cuts() {
    fn torus_at(q: V) -> f64 { ((q[0] - 3.).hypot(q[1]) - 1.).hypot(q[2] - 2.) - 0.5 }
    fn sphere_at(q: V) -> f64 { (q[0] - 3.).hypot(q[1]).hypot(q[2] - 2.) - 1. }
    fn ball_at_none(q: V) -> f64 { (q[0] - 3.).hypot(q[1]).hypot(q[2]) - 1. }
    fn ring_lens_at(q: V) -> f64 {
        let r = (q[0] - 3.).hypot(q[1]) - 1.;
        (r.hypot(q[2] - 1.8) - 0.5).max(r.hypot(q[2] - 2.2) - 0.5)
    }
    let cases: [(&str, String, fn(V) -> f64, Observer, f64, [f64; 4]); 5] = [
        ("a torus through a post", torus(2.), torus_at, Observer::Skew, 75., [4., 0.4, 0.5, 2.]),
        ("a sphere through a post", sphere(2.), sphere_at, Observer::Skew, 90., [3.5, 0.4, 1., 2.]),
        ("a ring lens through a post", ring_lens(2.), ring_lens_at, Observer::Skew, 75., [4., 0.4, 0.5, 2.]),
        // these two the native route refused, for the points of the ball in contact at every time
        ("a sphere, the axes meeting", sphere(2.), sphere_at, Observer::Crossed, 60., [3., 0.5, -2., 2.]),
        ("a sphere, the axes parallel", sphere(0.), ball_at_none, Observer::Parallel, 60., [3., 0.4, -2., 2.]),
    ];
    for (name, tool, at, observer, roll, p) in cases {
        let e = solved(&cut(tool, cradle_roll(0.25, observer), roll, post(p[0], p[1], p[2], p[3])));
        let (exact, _) = built(&e, "part");
        let m = mesh::mesh(&exact.solid, 1e-3, 0.2).unwrap();
        let flat = m.triangles();
        let facets: Vec<[V; 3]> = flat.chunks_exact(9)
            .map(|t| std::array::from_fn(|i| std::array::from_fn(|k| t[3 * i + k]))).collect();
        let (mut worst, mut sided) = (0f64, 0);
        for [a, b, c] in facets.iter().step_by(facets.len().div_ceil(400)) {
            let n = cross(sub(*b, *a), sub(*c, *a));
            if norm(n) < 1e-9 { continue }
            let mid = |d: f64| -> V { std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3. + d * n[k] / norm(n)) };
            let read = |d: f64| { let [o, i] = outside(mid(d), at, observer, roll, p); o.max(i) };
            worst = worst.max(read(0.).abs());
            // at an edge of the cut a step behind a facet may leave by the other face
            if outside(mid(0.), at, observer, roll, p).iter().all(|&x| x > -0.02) { continue }
            sided += 1;
            assert!(read(-4e-3) < 0. && read(4e-3) > 0., "{name}: the facet at {:?} is on the wrong side", mid(0.));
        }
        eprintln!("{name}: {:.6} mm³, {} faces, {} facets within {worst:.2e} mm, {sided} read either side", props::volume(&exact.solid),
                  exact.solid.faces().len(), facets.len());
        assert!(worst < 2e-3 && sided > 100, "{name}: {worst}, {sided} read either side");
    }
}

/// Solid `body` refused, at this stage and in these words.
fn refused(name: &str, e: &Elaborated, body: &str, stage: Stage, words: &str) {
    let (made, _) = saying(|say| export::exact(&e.sketch, fixtures::solid(e, body), None, None, say));
    let r = made.err().unwrap_or_else(|| panic!("{name}: built"));
    eprintln!("{name}: {:?}: {}", r.stage, r.message);
    assert!(r.stage == stage && r.message.contains(words), "{name}: {r:?}");
}

/// **What this kernel does not build of them it refuses by name**, at the stage that met it.
#[test]
fn the_native_refusals_are_refused_by_name() {
    let roll = |ratio, o| cradle_roll(ratio, o);
    let skew = || roll(0.25, Observer::Skew);
    let part = |name: &str, src: String, stage, words: &str| refused(name, &solved(&src), "part", stage, words);
    part("a torus grazing the post's top", cut(torus(2.), skew(), 75., post(4., 0.4, 0.5, 2.5)), Stage::Admission, "E3");
    part("a torus coming back past its roll", cut(torus(2.), skew(), 75., post(4., 0.4, -2., 2.)), Stage::Sheet, "past the declared roll");
    part("a lens with its poles", cut(lens(2., 0.4, false), skew(), 60., post(3.5, 0.4, 1., 2.5)), Stage::Sheet, "station");
    part("a lens about two axes", cut(lens(2., 0., true), skew(), 60., post(3.5, 0.4, 1., 2.5)), Stage::Sheet, "station");
    part("a torus, the axes meeting", cut(torus(2.), roll(0.25, Observer::Crossed), 60., post(4., 0.4, -2., 2.)), Stage::Admission, "M2");
    let ring = cut(sphere(2.), roll(2.5, Observer::Parallel), 35., indexed_ring(6, 3.5, 4.2, 1.7, 2.3));
    part("a ball whose path turns inside its radius", ring, Stage::Admission, "B1");
    let pinion = |offset| gear::read(&gear::one_space(&gear::design(&gear::source(), offset, 0., 35.)));
    refused("a pinion 17.5 mm off", &pinion(17.5), "pair.pinion.body", Stage::Admission, "E3");
    refused("a pinion 30 mm off", &pinion(30.), "pair.pinion.body", Stage::Admission, "E2");
    let long = gear::read(&gear::roll(&gear::bevel(&gear::source()), "gear", 35.));
    refused("a gear rolled past its blank", &long, "pair.gear.body", Stage::Admission, "E1");
}

/// **The bevel pair whole measures what the native route's did**, 9141.979353 and 20284.109756 mm³
/// (recorded of it before it was retired), and the hypoid 25 mm off is built with it.  With no tolerance
/// stated the sheets are held to the gross bars alone, and it is these figures that are off, the native
/// route's nearer: `the_spaces_converge_on_the_fields_own_measure`.
#[test]
fn the_members_whole_measure_what_the_native_route_built() {
    let bevel = gear::read(&gear::bevel(&gear::source()));
    for (member, want) in [("pinion", 9141.979353), ("gear", 20284.109756)] {
        let (exact, _) = built(&bevel, &format!("pair.{member}.body"));
        let v = props::volume(&exact.solid);
        eprintln!("{member}: {v:.6} mm³ in {} faces, the native route's {want}", exact.solid.faces().len());
        assert!((v - want).abs() < 2e-4 * want, "{member}: {v} against {want}");
    }
    let hypoid = gear::read(&gear::one_space(&gear::design(&gear::source(), 25., 12.5, 25.)));
    for member in ["pinion", "gear"] { built(&hypoid, &format!("pair.{member}.body")); }
}

/// **Held to a tolerance the bevel pair's tooth spaces converge on the cut's own measure**, read by neither
/// kernel: a plain mesh's volume, each facet put right by how far the drawing's material field says the
/// boundary stands from it.  That is 120.7105 and 117.1378 mm³, read to the mesh's own square; the native
/// route's were 120.708817 and 117.137321, and with no tolerance this kernel's are 120.674805 and
/// 117.132026, held to the gross bars alone.
#[test]
fn the_spaces_converge_on_the_fields_own_measure() {
    use gcs_core::solid::{accuracy, export::Tolerance};
    let e = gear::read(&gear::one_space(&gear::bevel(&gear::source())));
    assert_eq!(gcs_core::solid::cad::millimetres(&e.sketch), 1.);
    for member in ["pinion", "gear"] {
        let body = fixtures::solid(&e, &format!("pair.{member}.body"));
        let blank = e.sketch.exact_solid(fixtures::solid(&e, &format!("pair.{member}_blank.material"))).unwrap();
        let whole = props::volume(&blank.brep) / blank.mm.powi(3);
        let meter = accuracy::Meter::read(&e.sketch, body, accuracy::Options::in_units(1.)).unwrap();
        // the space `solid` leaves, and the same by the field from a mesh of it
        let read = |tolerance: Option<f64>| {
            let tolerance = tolerance.map(|t| Tolerance::new(t).unwrap());
            let (made, _) = saying(|say| export::exact(&e.sketch, body, None, tolerance, say));
            let solid = made.unwrap().solid;
            let flat = mesh::mesh(&solid, 2e-3, 0.1).unwrap().triangles();
            let facets: Vec<[V; 3]> = flat.chunks_exact(9)
                .map(|t| std::array::from_fn(|i| std::array::from_fn(|k| t[3 * i + k]))).collect();
            let o = facets[0][0];
            let part = gcs_core::par::map(&facets, |[a, b, c]| {
                let n = cross(sub(*b, *a), sub(*c, *a));
                let off: f64 = [[4., 1., 1.], [1., 4., 1.], [1., 1., 4.]].iter()
                    .map(|w| meter.field(std::array::from_fn(|k| (w[0] * a[k] + w[1] * b[k] + w[2] * c[k]) / 6.))).sum();
                dot(sub(*a, o), n) / 6. - norm(n) * off / 6.
            });
            [whole - props::volume(&solid), whole - part.iter().sum::<f64>()]
        };
        let ([gross, by_gross], [fine, by_fine]) = (read(None), read(Some(1e-4)));
        eprintln!("{member}: {gross:.6} mm³, the field's {by_gross:.6}; at 0.1 µm {fine:.6}, the field's {by_fine:.6}");
        // the field's measure is the drawing's, whichever solid's mesh it is read from
        assert!((by_gross - by_fine).abs() < 5e-4, "{member}: {by_gross} against {by_fine}");
        assert!((fine - by_fine).abs() < 1e-3, "{member}: {fine} against {by_fine}");
        assert!((gross - by_fine).abs() < 0.05, "{member}: {gross} against {by_fine}");
    }
}

/// **What a file is held to where no tolerance is stated** (#699, `export::held_to`): 10 µm for a body with
/// swept cuts, whose sheets are fitted, and nothing for a static one, whose surfaces are exact; a stated one
/// wins, finer or coarser.  What is built to be written says what it was held to, and what is built to be
/// read is held to nothing.
#[test]
fn a_file_of_a_swept_body_is_held_to_ten_micrometres_unasked() {
    use gcs_core::{brep::sweep::Say, solid::export::Tolerance};
    let e = fixtures::read(&cut(torus(2.), cradle_roll(0.25, Observer::Skew), 75., post(4.3, 0.15, 0.5, 2.)));
    let body = |name: &str| fixtures::solid(&e, name);
    let mm = |t: Option<Tolerance>| t.map(|t| t.millimetres);
    assert_eq!(mm(export::held_to(&e.sketch, body("part"), None)), Some(0.01));
    assert_eq!(mm(export::held_to(&e.sketch, body("tool"), None)), None);
    for stated in [1e-4, 0.05] {
        let t = Some(Tolerance::new(stated).unwrap());
        assert_eq!(mm(export::held_to(&e.sketch, body("part"), t)), Some(stated));
    }
    let say = Say { stage: &|_| {}, mark: &|_| {} };
    assert_eq!(mm(export::exported(&e.sketch, body("part"), None, None, &say).unwrap().held), Some(0.01));
    assert_eq!(mm(export::exact(&e.sketch, body("part"), None, None, &say).unwrap().held), None);
}

/// **The bevel pinion written with no tolerance stated is within 10 µm of its exact surface** (#699): its
/// STL's points measured against the faces its blank and its sweep make, by the accuracy meter.  At the gross
/// bars, which such a file was written at, the crown's inner round stood 16.9 µm off.
#[test]
fn the_pinion_written_unasked_is_within_ten_micrometres() {
    use gcs_core::solid::{accuracy::{self, Meter, Options}, agreement};
    let e = gear::read_as_configured();
    let body = fixtures::solid(&e, "pair.pinion.body");
    let (stl, _) = saying(|say| {
        let exact = export::exported(&e.sketch, body, None, None, say).unwrap();
        export::stl(&e.sketch, body, &exact, None, say).unwrap()
    });
    let meter = Meter::read(&e.sketch, body, Options::in_units(1.)).unwrap();
    let (vertices, triangles) = agreement::stl_triangles(&stl, 1.).unwrap();
    let samples = accuracy::mesh_samples(&vertices, &triangles, 2000);
    let measurements = gcs_core::par::map(&samples, |s| meter.measure(s.position));
    let (ok, line) = accuracy::within(&meter, &samples, &measurements, 0.01, 1.);
    assert!(ok, "{line}");
}
