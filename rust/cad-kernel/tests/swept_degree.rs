use cad_kernel::{
    build,
    swept::degree::{Envelope, Generator},
    trajectory::{Trajectory, Twist},
    util::space::{dot, norm, scale, sub},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn slide() -> Trajectory {
    Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [2., 0., 0.], [4., 0., 0.], [6., 0., 0.]],
        [0.; 3],
    )
    .unwrap()
}

#[test]
fn analytic_velocity_derivative() {
    let path = Trajectory::bezier_tumble(
        [0., 0., 15.],
        [
            [0., 0., 15.],
            [80., 0., 15.],
            [120., 80., 75.],
            [200., 80., 75.],
        ],
        [TAU, PI, FRAC_PI_2],
    )
    .unwrap();
    let p = [-7., 3., 23.];
    let velocity = |t| Twist::body(path.at(t).unwrap()).velocity(p);
    let h = 1e-6;
    for i in 0..=40 {
        let t = i as f64 / 40.;
        let fd = scale(sub(velocity(t + h), velocity(t - h)), 0.5 / h);
        assert!(norm(sub(fd, path.body_velocity_rate(t, p).unwrap())) < 2e-6);
    }
}

#[test]
fn caps_and_edges() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let v = env.section([-5., 0.12, 0.32], [3., 0., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    assert!(matches!(v[0].generator, Generator::Start(_)));
    assert!(matches!(v[1].generator, Generator::End(_)));
    assert!((v[0].distance - 4.).abs() < 1e-10 && (v[1].distance - 12.).abs() < 1e-10);
    let v = env.section([3.4, 0., 0.37], [0., 1., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    for h in v {
        assert!(matches!(h.generator, Generator::Edge(_)));
        assert!((h.distance.abs() - 1.).abs() < 1e-10);
        assert!(env.patch(h).eval([0.08, -0.02]).unwrap().is_some());
    }
    assert!(env.section([0.; 3], [0.; 3]).is_err());
}

#[test]
fn contact_sheet_and_derivatives() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 13).unwrap();
    let v = env.section([3.2, 0., 0.2], [0., 1., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    for h in v {
        assert!(matches!(h.generator, Generator::Face(_)));
        assert!((h.args[2] - 3.2 / 6.).abs() < 1e-11);
        assert!((h.distance.abs() - 0.96f64.sqrt()).abs() < 1e-11);
        let patch = env.patch(h);
        let s = patch.eval([0.11, 0.23]).unwrap().unwrap();
        assert!(dot(s.du, s.hit.normal).abs() < 1e-12 && dot(s.dv, s.hit.normal).abs() < 1e-12);
        let d = 1e-5;
        let at = |u| patch.eval([u, 0.23]).unwrap().unwrap().hit.point;
        assert!(norm(sub(s.du, scale(sub(at(0.11 + d), at(0.11 - d)), 0.5 / d))) < 1e-8);
    }
}

#[test]
fn shared_seam_on_overlapping_sweeps() {
    let ball = |p| build::sphere(p, [0., 0., 1.], 1.).unwrap();
    // The balls are disjoint. Their swept cylinders meet along two
    // lines at y=0, z=±0.8 in the overlap of the two time intervals.
    let tool = ball([0., -0.6, 0.]).joined(&ball([3., 0.6, 0.]));
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 17).unwrap();
    let top = |y| {
        *env.section([4., y, 0.], [0., 0., 1.])
            .unwrap()
            .last()
            .unwrap()
    };
    let a = top(-0.1);
    let b = top(0.1);
    assert_ne!(a.generator, b.generator);
    let mut s = env.intersect([a, b], [4., 0., 0.84]).unwrap().unwrap();
    for _ in 0..8 {
        assert!(norm(sub(s.sides[0].point, s.sides[1].point)) < 1e-9);
        assert!(s.point[1].abs() < 1e-10 && (s.point[2] - 0.8).abs() < 1e-10);
        assert!((s.sides[0].args[2] - s.sides[1].args[2] - 0.5).abs() < 1e-10);
        s = env.advance(s, 0.1).unwrap().unwrap();
    }
    assert!(((s.point[0] - 4.).abs() - 0.8).abs() < 1e-10);
}

#[test]
fn tangent_join_of_tilted_cylinder_sweep() {
    let tool = build::prism(&build::disc([0.; 3], [0., 0., 1.], 1.), -1., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [2., 0., 1.], [4., 0., 2.], [6., 0., 3.]],
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 20).unwrap();
    let top = |z| {
        *env.section([3., 0., z], [0., 1., 0.])
            .unwrap()
            .last()
            .unwrap()
    };
    let (edge, face) = (top(2.55), top(2.45));
    assert!(matches!(edge.generator, Generator::Edge(_)));
    assert!(matches!(face.generator, Generator::Face(_)));
    let s = env.join(edge, face, [3., 1., 2.5]).unwrap().unwrap();
    assert!(norm(sub(s.point, [3., 1., 2.5])) < 1e-9);
    let q = env.advance(s, 0.1).unwrap().unwrap();
    assert!((norm(sub(q.point, s.point)) - 0.1).abs() < 1e-10);
    assert!((q.point[2] - q.point[0] * 0.5 - 1.).abs() < 1e-10);
}

#[test]
fn original_vertex_and_cap_trim() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let top = |x| {
        *env.section([x, 0.9, 0.], [0., 0., 1.])
            .unwrap()
            .last()
            .unwrap()
    };
    let side = *env
        .section([3.1, 0., 0.9], [0., 1., 0.])
        .unwrap()
        .last()
        .unwrap();
    let end = *env
        .section([0., 0.9, 0.9], [1., 0., 0.])
        .unwrap()
        .last()
        .unwrap();
    let vertex = env
        .boundary([top(3.1), side], [3.1, 1., 1.])
        .unwrap()
        .unwrap();
    let s = env.advance(vertex, 0.2).unwrap().unwrap();
    assert!(norm(sub(s.point, [3.3, 1., 1.])) < 1e-10);
    let cap = env
        .boundary([top(6.9), end], [7., 0.9, 1.])
        .unwrap()
        .unwrap();
    assert!(norm(sub(cap.point, [7., 0.9, 1.])) < 1e-10);
}

#[test]
fn hidden_contact_cannot_be_lifted_as_boundary() {
    let sphere = |p| build::sphere(p, [0., 0., 1.], 1.).unwrap();
    let tool = sphere([0., -0.6, 0.]).joined(&sphere([3., 0.6, 0.]));
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let p = [4., 0.11, 0.1];
    let d = [0., 0., 1.];
    assert!(env.contains(p).unwrap());
    assert!(!env.contains([4., 0.11, 2.]).unwrap());
    let events = env.events(p, d).unwrap();
    assert_eq!(events.len(), 4);
    assert_eq!(env.section(p, d).unwrap().len(), 2);
    for &event in &events[1..3] {
        assert!(env.patch(event).eval([0.; 2]).unwrap().is_none());
    }
}

#[test]
fn smooth_cap_trim() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let cap = env.section([-0.1, 0., 0.], [0., 1., 0.]).unwrap()[1];
    let seam = env.cap_contact(cap, [0., 1., 0.]).unwrap().unwrap();
    assert!(norm(sub(seam.point, [0., 1., 0.])) < 1e-9);
    let s = env.advance(seam, 0.1).unwrap().unwrap();
    assert!(s.point[0].abs() < 1e-9 && (norm(s.point) - 1.).abs() < 1e-9);
}
