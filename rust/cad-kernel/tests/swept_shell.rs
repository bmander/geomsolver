//! The boundary of a sweep built from its own trims.
use cad_kernel::{build, props, swept::shell::sweep, topo::Brep, trajectory::Trajectory, V};

fn tumbled(tool: &Brep, end: V, turns: V) -> Brep {
    let step = |k: f64| end.map(|x| x * k / 3.);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], step(1.), step(2.), end], turns).unwrap();
    sweep(tool, &path, 0.).unwrap()
}

/// Exposed sections of the exact sweep, integrated along a grid.
#[test]
fn a_tumbling_box_is_closed_and_fills_what_its_sections_say() {
    use cad_kernel::swept::degree::Envelope;
    let tool = build::block([-15., -10., -5.], [15., 10., 5.]).unwrap();
    let (end, turns) = ([60., 15., 21.], [0.9, 0.7, 0.5]);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], [20., 5., 7.], [40., 10., 14.], end], turns).unwrap();
    let b = tumbled(&tool, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    let env = Envelope::new(&tool, &path, [0., 1.], 192).unwrap();
    let pitch = 0.25;
    let mut volume = 0.;
    for i in 0..280 {
        for j in 0..280 {
            let at = [-30., -27.5 + (i as f64 + 0.41) * pitch, -27.5 + (j as f64 + 0.63) * pitch];
            volume += env.section(at, [1., 0., 0.]).unwrap().chunks(2).map(|p| p[1].distance - p[0].distance).sum::<f64>();
        }
    }
    volume *= pitch * pitch;
    let got = props::volume(&b);
    assert!((got - volume).abs() < 2e-3 * volume, "{got} against {volume}");
}

/// An edge of this bar runs along itself for an instant. What it sweeps is
/// two regions that touch there. With no contact parted between them they
/// are one region with a neck, and it takes 29 faces to cut that up. A
/// closed shell can still have loops that cross, so it is meshed and read
/// back.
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
    assert_eq!(b.faces().len(), 25);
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
