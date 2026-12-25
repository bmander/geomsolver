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
