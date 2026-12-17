//! Compare against solids with known answers. In particular, two
//! disjoint poses miss the entire middle of a long translation.
use cad_kernel::{
    build, geom, props, step,
    swept::coverage::{sweep, Resolution},
    trajectory::Trajectory,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn resolution(intervals: usize) -> Resolution {
    Resolution {
        sag: 0.002,
        intervals,
        pitch: 0.05,
        stride: 4,
    }
}

#[test]
fn translation_covers_the_space_between_disjoint_poses() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [2., 0., 0.], [4., 0., 0.], [6., 0., 0.]],
        [0.; 3],
    )
    .unwrap();
    let b = sweep(&tool, &path, [0., 1.], resolution(1)).unwrap();
    b.check(geom::tolerance(b.size())).unwrap();
    assert_eq!(b.connected_shells().len(), 1);
    let v = props::volume(&b);
    assert!((v / 32. - 1.).abs() < 0.006, "{v}");
}

#[test]
fn returning_through_the_same_capsule_keeps_it_once() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    // The cubic moves to x = 3 at t = 1/2 and then retraces its path.
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [4., 0., 0.], [4., 0., 0.], [0.; 3]],
        [0.; 3],
    )
    .unwrap();
    let b = sweep(&tool, &path, [1., 0.], resolution(8)).unwrap();
    let v = props::volume(&b);
    assert!((v / (PI * (4. / 3. + 3.)) - 1.).abs() < 0.006, "{v}");
    assert_eq!(b.connected_shells().len(), 1);
}

#[test]
fn a_tumbling_curved_tool_exports() {
    let tool = build::ellipsoid([0.; 3], [0., 0., 1.], [1., 0., 0.], [1., 0.8, 0.6]).unwrap();
    let pivot = [0., 0., 0.5];
    let path = Trajectory::bezier_tumble(
        pivot,
        [pivot, [2., 0., 0.5], [3., 2., 2.], [5., 2., 2.]],
        [TAU, PI, FRAC_PI_2],
    )
    .unwrap();
    let b = sweep(&tool, &path, [0., 1.], resolution(60)).unwrap();
    assert!(props::volume(&b) > props::volume(&tool));
    let written = step::write(
        &b,
        "tumbling ellipsoid",
        geom::tolerance(b.size()),
        step::Fit::Exact,
    )
    .unwrap();
    assert!(written.contains("CLOSED_SHELL"));
}

#[test]
fn reject_invalid_sampling_parameters() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3]; 4], [0.; 3]).unwrap();
    for r in [
        resolution(0),
        Resolution {
            pitch: f64::NAN,
            ..resolution(1)
        },
        Resolution {
            stride: 0,
            ..resolution(1)
        },
        Resolution {
            pitch: 1e-10,
            ..resolution(1)
        },
    ] {
        assert!(sweep(&tool, &path, [0., 1.], r).is_err());
    }
}
