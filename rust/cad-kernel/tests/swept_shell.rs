//! The boundary of a sweep built from its own trims.
use cad_kernel::{build, props, swept::shell::sweep, topo::Brep, trajectory::Trajectory, V};

fn tumbled(tool: &Brep, end: V, turns: V) -> Brep {
    let step = |k: f64| end.map(|x| x * k / 3.);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], step(1.), step(2.), end], turns).unwrap();
    sweep(tool, &path, 0.).unwrap()
}

/// What the exposed sections of the exact sweep along x fill, by a square
/// grid of `n` a side over y and z from `lo`.
fn by_sections(tool: &Brep, path: &Trajectory, lo: [f64; 2], pitch: f64, n: usize) -> f64 {
    let env = cad_kernel::swept::degree::Envelope::new(tool, path, [0., 1.], 192).unwrap();
    let mut volume = 0.;
    for i in 0..n {
        for j in 0..n {
            let at = [-30., lo[0] + (i as f64 + 0.41) * pitch, lo[1] + (j as f64 + 0.63) * pitch];
            volume += env.section(at, [1., 0., 0.]).unwrap().chunks(2).map(|p| p[1].distance - p[0].distance).sum::<f64>();
        }
    }
    volume * pitch * pitch
}

#[test]
fn a_tumbling_box_is_closed_and_fills_what_its_sections_say() {
    let tool = build::block([-15., -10., -5.], [15., 10., 5.]).unwrap();
    let (end, turns) = ([60., 15., 21.], [0.9, 0.7, 0.5]);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], [20., 5., 7.], [40., 10., 14.], end], turns).unwrap();
    let b = tumbled(&tool, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    let volume = by_sections(&tool, &path, [-27.5, -27.5], 0.25, 280);
    let got = props::volume(&b);
    assert!((got - volume).abs() < 2e-3 * volume, "{got} against {volume}");
}

/// The rims of a washer's top are rounded, and at the end of its tumble the
/// flat face and the two rounds are caps. The rim between the flat and the
/// inner round goes once about the round's torus: in the parameters of the
/// round it is a line with no area, and in those of the flat it is a hole.
#[test]
fn a_cap_is_bounded_by_a_rim_that_goes_round_it() {
    use cad_kernel::{boolean::{combined, Op}, rounds, topo::EdgeCurve};
    let disc = |r, a, b| build::prism(&build::disc([0.; 3], [0., 0., 1.], r), a, b).unwrap();
    let washer = combined(&disc(2., -1., 1.), &disc(1., -2., 2.), Op::Cut, 0.).unwrap();
    let tool = [2., 1.].into_iter().fold(washer, |b, r| {
        let on = |p: V| (p[2] - 1.).abs() < 1e-9 && (p[0].hypot(p[1]) - r).abs() < 1e-9;
        let rims = b.edge_ids().filter(|&i| {
            let e = b.edge(i);
            matches!(e.curve, EdgeCurve::Curve(_)) && on(e.point(0.3 * e.t[0] + 0.7 * e.t[1], b.vertices()))
        });
        rounds::rounded(&b, &rims.map(|i| i.index()).collect::<Vec<_>>(), 0.2, 1e-7).unwrap()
    });
    let (end, turns) = ([1., 1., 8.], [0.2, 0.1, 0.3]);
    let step = |k: f64| end.map(|x| x * k / 3.);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], step(1.), step(2.), end], turns).unwrap();
    let b = tumbled(&tool, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    let volume = by_sections(&tool, &path, [-3., -3.], 0.1, 135);
    let got = props::volume(&b);
    assert!((got - volume).abs() < 2e-3 * volume, "{got} against {volume}");
}

/// An edge of this bar runs along itself for an instant. What it sweeps is
/// two regions that touch there. With no contact parted between them they
/// are one region with a neck, and it takes 29 faces to cut that up. A
/// closed shell can still have loops that cross, so it is meshed and read
/// back. One face more than those regions need is where an edge crosses its
/// own path within ten micrometres of the start, and leaves a notch.
#[test]
fn a_tumbling_bar_whose_edge_pinches_can_be_meshed_and_read_back() {
    use cad_kernel::{mesh, step, step_read};
    let tool = build::block([-12., -1., -1.], [12., 1., 1.]).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [10., 0., 0.], [20., 5., 40.], [30., 5., 40.]],
        [0.9, 0.7, 0.5],
    )
    .unwrap();
    let b = sweep(&tool, &path, 0.).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), 26);
    assert!(mesh::mesh(&b, 0.02, 0.1).is_ok());
    let (text, ..) = step::write_stating(&b, "bar", 1e-3, step::Fit::Exact).unwrap();
    assert_eq!(step_read::read(&text).unwrap().len(), 1);
}

/// A box whose side at x = 1 lies on a sheet that runs on past the edge of
/// its face and bends away there: a full crease on the edge itself.
fn creased() -> (Brep, usize) {
    use cad_kernel::{geom::Surface, nurbs::Net};
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let mut faces = tool.faces().to_vec();
    let i = faces.iter().position(|f| f.surface.frame().z[0].abs() > 0.99 && f.surface.frame().o[0] > 0.5).unwrap();
    let Surface::Plane(frame) = faces[i].surface else { panic!() };
    let ends = |k: usize| {
        let at = faces[i].loops.iter().flatten().map(|c| {
            let e = tool.edge(c.edge);
            c.pcurve.at(e.t[0], e, &faces[i].surface, tool.vertices())[k]
        });
        at.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], x| [a.min(x), b.max(x)])
    };
    let ([a, b], [c, d]) = (ends(0), ends(1));
    let past = |v: f64| std::array::from_fn(|k| faces[i].surface.point([b, v])[k] + frame.z[k] + frame.x[k]);
    let poles = vec![
        [c, d].map(|v| faces[i].surface.point([a, v])).to_vec(),
        [c, d].map(|v| faces[i].surface.point([b, v])).to_vec(),
        [c, d].map(past).to_vec(),
    ];
    let net = Net::of(1, 1, vec![a, a, b, b + 1., b + 1.], vec![c, c, d, d], poles, None);
    faces[i].surface = Surface::BSpline(frame, std::sync::Arc::new(net));
    let mut edit = tool.edit();
    edit.replace_faces(faces);
    (edit.finish(), i)
}

#[test]
fn a_sheet_ends_at_the_crease_its_face_ends_at() {
    use cad_kernel::{geom::Surface, swept::degree::end_at_creases};
    let (tool, i) = creased();
    let whole = tool.faces()[i].surface.clone();
    let Surface::BSpline(_, net) = &whole else { panic!() };
    let [[a, z], [c, d]] = net.domain();
    let cut = end_at_creases(tool);
    let sheet = &cut.faces()[i].surface;
    let Surface::BSpline(_, net) = sheet else { panic!() };
    assert_eq!(net.domain(), [[a, z - 1.], [c, d]]);
    let edge = z - 1.;
    for k in 0..=8 {
        let uv = [a + (edge - a) * k as f64 / 8., c + (d - c) * 0.3];
        assert_eq!(sheet.point(uv), whole.point(uv));
    }
    // A rounding past the edge the whole sheet has turned; the cut one has not.
    let beside = [edge * (1. + 1e-15) + 1e-15, 0.5 * (c + d)];
    let inside = whole.normal([0.5 * (a + edge), beside[1]]).unwrap();
    let off = |s: &Surface| cad_kernel::util::space::dot(s.normal(beside).unwrap(), inside);
    assert!(off(&whole) < 0.9 && off(sheet) > 1. - 1e-12);
    // A second time there is nothing left to cut.
    assert_eq!(end_at_creases(cut.clone()).faces()[i].surface, cut.faces()[i].surface);
}

#[test]
fn what_a_sheet_does_past_its_face_changes_no_sweep() {
    let (end, turns) = ([6., 1.5, 2.1], [0.9, 0.7, 0.5]);
    let plain = tumbled(&build::block([-1.; 3], [1.; 3]).unwrap(), end, turns);
    let b = tumbled(&creased().0, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), plain.faces().len());
    let (got, want) = (props::volume(&b), props::volume(&plain));
    assert!((got - want).abs() < 1e-6 * want, "{got} against {want}");
}

/// A disc of radius 2 and height 2, with a hole of radius 1 or none, and
/// rims at the heights and radii given rounded by 0.2, all k times as large.
fn disc(hole: bool, rims: &[(f64, f64)], k: f64) -> Brep {
    use cad_kernel::{
        boolean::{combined, Op},
        rounds,
        topo::EdgeCurve,
    };
    let of = |r: f64, a: f64, b: f64| build::prism(&build::disc([0.; 3], [0., 0., 1.], r * k), a * k, b * k).unwrap();
    let whole = of(2., -1., 1.);
    let start = if hole { combined(&whole, &of(1., -2., 2.), Op::Cut, 0.).unwrap() } else { whole };
    rims.iter().fold(start, |b, &(z, r)| {
        let on = |p: [f64; 3]| (p[2] - z * k).abs() < 1e-9 && (p[0].hypot(p[1]) - r * k).abs() < 1e-9;
        let rim = b.edge_ids().filter(|&i| {
            let e = b.edge(i);
            matches!(e.curve, EdgeCurve::Curve(_)) && on(e.point(0.3 * e.t[0] + 0.7 * e.t[1], b.vertices()))
        });
        let rim = rim.map(|i| i.index()).collect::<Vec<_>>();
        rounds::rounded(&b, &rim, 0.2 * k, 1e-7).unwrap()
    })
}

fn tumble(end: [f64; 3], turns: [f64; 3], k: f64) -> Trajectory {
    let at = |q: f64| end.map(|x| x * k * q);
    Trajectory::bezier_tumble([0.; 3], [[0.; 3], at(1. / 3.), at(2. / 3.), at(1.)], turns).unwrap()
}

/// The hole of a washer leaves a pocket at either end of its way that joins
/// no other trim. Starts a millimetre apart missed those of a small washer,
/// and it was filled in with nothing said: 110.01. By sections across the
/// sweep, which know nothing of trims, it is 108.0 at every size.
#[test]
fn a_pocket_is_found_whatever_its_size() {
    for k in [0.3, 1., 10.] {
        let b = sweep(&disc(true, &[(1., 2.), (1., 1.)], k), &tumble([6., 1., 3.], [0.2, 0.1, 0.3], k), 0.).unwrap();
        assert_eq!(b.check(1e-3), Ok(()));
        assert_eq!(b.faces().len(), 17, "at {k}");
        let v = props::volume(&b) / k.powi(3);
        assert!((v - 108.04).abs() < 0.02, "{v} at {k}");
    }
}

/// The rim round what is left of a flat end between two rounds meets no
/// other trim, and nothing else may be loose when it is looked for.
#[test]
fn a_rim_that_meets_nothing_else_bounds_the_end_of_a_sweep() {
    let tool = disc(false, &[(1., 2.), (-1., 2.)], 1.);
    let b = sweep(&tool, &tumble([6., 1., 3.], [0.; 3], 1.), 0.).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), 14);
}

/// A short way goes through much of its time from one station of a trim to
/// the next. A trim must know its own stations by how it runs and not by a
/// fixed difference in time, or each crossing on it is followed once more.
#[test]
fn a_short_way_is_swept() {
    let b = sweep(&disc(false, &[(1., 2.)], 1.), &tumble([1., 1., -8.], [0.2, 0.1, 0.3], 1.), 0.).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), 11);
}
