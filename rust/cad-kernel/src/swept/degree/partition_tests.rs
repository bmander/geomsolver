use super::*;
use crate::{util::fmath::Det, volume, Curve, Face as NativeFace, Frame};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

// A genuine cell complex. The two sides of either periodic seam
// have distinct parameter values but share physical edge IDs. A
// sphere's collapsed sides have one distinct degenerate edge per tile.
fn grid(z: f64, ring: bool, split: bool) -> Brep {
    let u = if split {
        vec![0., 1.1, 4.3, TAU]
    } else {
        vec![0., TAU]
    };
    let mut v = if ring {
        vec![0., 1.7, 4., TAU]
    } else {
        vec![-FRAC_PI_2, -0.24, 0.63, FRAC_PI_2]
    };
    if !split {
        v.drain(1..3);
    }
    let (n, m) = (u.len() - 1, v.len() - 1);
    let f = Frame {
        o: [0., 0., z],
        ..Frame::WORLD
    };
    let major = if ring { 2. } else { 0. };
    let surface = if ring {
        Surface::Torus(f, major, 1.)
    } else {
        Surface::Sphere(f, 1.)
    };
    let mut b = Brep::editor();
    let pole = |j: usize| !ring && (j == 0 || j == m);
    let mut points = Vec::new();
    for (j, &y) in v.iter().enumerate().take(if ring { m } else { m + 1 }) {
        let row = if pole(j) {
            vec![b.vertex([0., 0., z + y.signum()]); n]
        } else {
            (0..n).map(|i| b.vertex(surface.point([u[i], y]))).collect()
        };
        points.push(row);
    }
    let at = |i: usize, j: usize| points[j % points.len()][i % n];
    let mut latitude = Vec::new();
    for (j, &y) in v.iter().enumerate().take(points.len()) {
        let (s, c) = y.dsin_cos();
        let curve = if pole(j) {
            EdgeCurve::Degenerate
        } else {
            EdgeCurve::Curve(Curve::Circle(
                Frame {
                    o: [0., 0., z + s],
                    ..f
                },
                major + c,
            ))
        };
        latitude.push(
            (0..n)
                .map(|i| b.edge(curve.clone(), [u[i], u[i + 1]], [at(i, j), at(i + 1, j)]))
                .collect::<Vec<_>>(),
        );
    }
    let mut meridian = Vec::new();
    for (i, &x) in u.iter().take(n).enumerate() {
        let (s, c) = x.dsin_cos();
        let arc = Curve::Circle(
            Frame {
                o: [c * major, s * major, z],
                x: [c, s, 0.],
                y: f.z,
                z: [s, -c, 0.],
            },
            1.,
        );
        meridian.push(
            (0..m)
                .map(|j| {
                    b.edge(
                        EdgeCurve::Curve(arc.clone()),
                        [v[j], v[j + 1]],
                        [at(i, j), at(i, j + 1)],
                    )
                })
                .collect::<Vec<_>>(),
        );
    }
    for j in 0..m {
        for i in 0..n {
            let line = |edge, reversed, a, b| Coedge {
                edge,
                reversed,
                pcurve: Pcurve::Line { a, b },
            };
            let (a, d, c, e) = (
                [u[i], v[j]],
                [u[i + 1], v[j]],
                [u[i + 1], v[j + 1]],
                [u[i], v[j + 1]],
            );
            let mut wire = vec![
                line(latitude[j][i], false, a, d),
                line(meridian[(i + 1) % n][j], false, d, c),
                line(latitude[(j + 1) % points.len()][i], true, e, c),
                line(meridian[i][j], true, a, e),
            ];
            wire.rotate_left((i + j) % 4);
            b.face(NativeFace {
                surface: surface.clone(),
                reversed: false,
                loops: vec![wire],
                name: Default::default(),
            });
        }
    }
    b.finish_checked(1e-8).unwrap()
}

fn path(l: f64) -> Trajectory {
    Trajectory::bezier_tumble(
        [0.; 3],
        [0., 1., 2., 3.].map(|s| [0., 0., s * l / 3.]),
        [0.; 3],
    )
    .unwrap()
}

fn run(tool: &Brep, ring: bool, l: f64) -> NativeBoundary {
    let t = path(l);
    let env = Envelope::new(tool, &t, [0., 1.], 3).unwrap();
    let bands = if ring {
        vec![[-0.15, 0.15], [3., 3.28]]
    } else {
        vec![[-0.15, 0.15]]
    };
    env.native_periodic_boundary(&vec![bands; tool.faces().len()], 1e-5, 150000, 1e-8)
        .unwrap()
}

#[test]
fn tiled_reference_and_ring_preserve_the_entire_native_output() {
    for (ring, l) in [(false, 3.), (false, 5.), (true, 3.)] {
        let tool = |split| {
            if ring {
                grid(0., true, split)
            } else {
                grid(0., false, split).joined(&grid(4., false, split))
            }
        };
        let original = run(&tool(false), ring, l);
        let split = tool(true);
        let report = run(&split, ring, l);
        let map = report.source.unwrap();
        assert_eq!(map.patches.len(), if ring { 1 } else { 2 });
        assert!(map.pinches.is_empty());
        assert_eq!(
            map.edges.len() + map.patches.len() * 12,
            split.edges().len()
        );
        for (i, p) in map.patches.iter().enumerate() {
            assert_eq!((p.faces.len(), p.cuts.len()), (9, 12));
            for f in &p.faces {
                assert_eq!(
                    map.project(Generator::Face(f.index())),
                    Some(Generator::Face(i))
                );
            }
            for e in &p.cuts {
                assert_eq!(map.project(Generator::Edge(e.index())), None)
            }
        }
        assert_eq!(report.translation.is_some(), l == 5.);
        let (a, b) = (original.native.unwrap(), report.native.unwrap());
        assert_eq!(a.error, b.error);
        assert_eq!(
            crate::swept::dump::write(&a.solid).unwrap(),
            crate::swept::dump::write(&b.solid).unwrap()
        );
        let expected = if ring {
            4. * PI * PI + 24. * PI
        } else if l == 5. {
            31. * PI / 3.
        } else {
            8.25 * PI
        };
        assert!((volume(&b.solid) - expected).abs() < 1e-9);
    }
}

#[test]
fn a_missing_or_misoriented_tile_never_completes_the_parent() {
    let b = grid(0., false, true);
    let missing = b.sub(
        &b.face_ids()
            .filter(|id| id.index() != 4)
            .collect::<Vec<_>>(),
    );
    assert!(SourceCover::new(&missing, 1e-8).is_err());
    let mut editor = b.clone().edit();
    editor.flip_face(FaceId::new(4));
    assert!(SourceCover::new(&editor.finish(), 1e-8).is_err());
    let t = path(3.);
    let env = Envelope::new(&b, &t, [0., 1.], 3).unwrap();
    let mut bands = vec![vec![[-0.15, 0.15]]; 9];
    bands[6][0][1] = 0.16;
    assert!(env
        .native_periodic_boundary(&bands, 1e-5, 150000, 1e-8)
        .is_err());
}

#[test]
fn cancellation_requires_the_whole_pcurve_in_the_same_lift() {
    let a = [0., 0.];
    let b = [0., 1.];
    let line = Pcurve::Line { a, b };
    assert!(same(&line, &line));
    assert!(!same(
        &line,
        &Pcurve::Line {
            a,
            b: [0., 1f64.next_up()]
        }
    ));
    assert!(!same(&line, &Pcurve::Inverse { a, b }));
    assert!(!same(
        &line,
        &Pcurve::Line {
            a: [TAU, 0.],
            b: [TAU, 1.]
        }
    ));
}
