//! Closed-component discovery independent of the sampling grid.
use cad_kernel::geom::{Frame, Surface};
use cad_kernel::meeting::continuation::discovery::interior;
use cad_kernel::nurbs::Net;
use std::sync::Arc;

fn quadratic(x: f64, y: f64, r: f64, bend: f64) -> Surface {
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let square = |c: f64| [c * c, c * c - c, (1. - c) * (1. - c)];
    let poles = (0..3)
        .map(|i| {
            (0..3)
                .map(|j| {
                    [
                        i as f64 / 2.,
                        j as f64 / 2.,
                        bend * (square(x)[i] + square(y)[j] - r * r),
                    ]
                })
                .collect()
        })
        .collect();
    Surface::BSpline(
        Frame::WORLD,
        Arc::new(Net::of(2, 2, knots.clone(), knots, poles, None)),
    )
}

const BOX: ([f64; 3], [f64; 3]) = ([-1.; 3], [1.; 3]);

#[test]
fn enclosed_between_grid_lines() {
    let plane = quadratic(0., 0., 0., 0.);
    for (x, y, r) in [
        (0.31, 0.31, 0.005),
        (0.729, 0.315, 0.001),
        (0.3125, 0.6875, 0.01),
    ] {
        let bowl = quadratic(x, y, r, 100.);
        for i in 0..=24 {
            let t = i as f64 / 24.;
            assert!((t - x).abs() > r && (t - y).abs() > r);
        }
        let flat = Surface::Plane(Frame::WORLD);
        for (a, b) in [
            (&plane, &bowl),
            (&bowl, &plane),
            (&flat, &bowl),
            (&bowl, &flat),
        ] {
            let seeds = interior(a, b, BOX, 1e-8).expect("regular loop");
            assert!(!seeds.is_empty());
            for &[u, v, z] in &seeds {
                assert!(z.abs() < 1e-8 && ((u - x).hypot(v - y) - r).abs() < 1e-8);
            }
            let traces = cad_kernel::ssi::trace(a, b, &seeds, BOX.0, BOX.1, 1e-8).unwrap();
            assert_eq!(traces.len(), 1);
        }
    }
}

#[test]
fn unresolved_is_distinct_from_empty() {
    let plane = quadratic(0., 0., 0., 0.);
    let bowl = quadratic(0.5, 0.5, 0., 1.);
    assert!(interior(&bowl, &plane, BOX, 1e-8).is_none());
    assert_eq!(
        interior(&bowl, &plane, ([0.; 3], [0.2; 3]), 1e-8),
        Some(vec![])
    );
    assert!(interior(&plane, &plane, BOX, 1e-8).is_none());
}

#[test]
fn cap_wholly_inside_one_grid_cell() {
    use cad_kernel::{
        boolean::split,
        build::{block, sheet},
        props::volume,
    };
    let radius = 0.015;
    let bend = 8.;
    for dome in [
        quadratic(0.3125, 0.3125, radius, -bend),
        refined(96, [0.3125; 2], radius, -bend),
    ] {
        let Surface::BSpline(_, net) = dome else {
            unreachable!()
        };
        let dome = sheet((*net).clone()).unwrap();
        let cube = block([0.; 3], [1.; 3]).unwrap();
        let pieces = split(&cube, &dome, 1e-8).unwrap();
        assert_eq!(pieces.len(), 2);
        for s in &pieces {
            s.check(1e-8).unwrap();
        }
        let cap = pieces.iter().map(volume).fold(f64::INFINITY, f64::min);
        let expected = std::f64::consts::PI * bend * radius.powi(4) / 2.;
        assert!(
            (cap / expected - 1.).abs() < 1e-5,
            "cap volume {cap}, expected {expected}"
        );
    }
}

#[test]
fn both_disconnected_components_get_seeds() {
    // The quartic (u-a)^2 (u-b)^2 in Bernstein form, plus
    // (b-a)^2 ((v-a)^2 - r^2). Each oval fits between grid lines.
    let (a, b, r) = (0.3125, 0.6875, 0.01);
    let sq = |c: f64| [c * c, c * c - c, (1. - c) * (1. - c)];
    let (p, q) = (sq(a), sq(b));
    let w = [1., 2., 1.];
    let poles = (0..5)
        .map(|i| {
            let mut z = 0.;
            for k in 0..3 {
                for l in 0..3 {
                    if k + l == i {
                        z += w[k] * w[l] * p[k] * q[l];
                    }
                }
            }
            z /= [1., 4., 6., 4., 1.][i];
            (0..3)
                .map(|j| {
                    [
                        i as f64 / 4.,
                        j as f64 / 2.,
                        200. * (z + (b - a) * (b - a) * (p[j] - r * r)),
                    ]
                })
                .collect()
        })
        .collect();
    let knots = |n| [vec![0.; n], vec![1.; n]].concat();
    let bowls = Surface::BSpline(
        Frame::WORLD,
        Arc::new(Net::of(4, 2, knots(5), knots(3), poles, None)),
    );
    let flat = Surface::Plane(Frame::WORLD);
    let seeds = interior(&bowls, &flat, BOX, 1e-8).unwrap();
    for c in [a, b] {
        assert!(seeds.iter().any(|p| (p[0] - c).abs() < 2. * r));
    }
    assert_eq!(
        cad_kernel::ssi::trace(&bowls, &flat, &seeds, BOX.0, BOX.1, 1e-8)
            .unwrap()
            .len(),
        2
    );
}

#[test]
fn tilted_plane_and_bowl() {
    let (x, y, radius) = (0.52, 0.31, 0.005);
    let frame = Frame::new([2., -3., 4.], [2., 1., 3.], [1., 1., 0.]);
    let Surface::BSpline(_, net) = quadratic(x, y, radius, 20.) else {
        unreachable!()
    };
    let poles = net
        .poles
        .iter()
        .map(|row| row.iter().map(|&p| frame.at(p)).collect())
        .collect();
    let tilted = Surface::BSpline(Frame::WORLD, Arc::new((*net).clone().with_poles(poles)));
    let plane = Surface::Plane(frame);
    let seeds = interior(&tilted, &plane, ([-5.; 3], [5.; 3]), 1e-8).unwrap();
    assert!(!seeds.is_empty());
    for seed in seeds {
        let [u, v] = plane.inverse(seed);
        assert!(((u - x).hypot(v - y) - radius).abs() < 1e-8);
        assert!(plane.implicit(seed).abs() < 1e-8);
    }
}

#[test]
fn non_smooth_knot_requests_fallback() {
    let knots = vec![0., 0., 0.5, 1., 1.];
    let poles = [0., 0.5, 1.]
        .into_iter()
        .map(|x| vec![[x, 0., x], [x, 1., x]])
        .collect();
    let folded = Surface::BSpline(
        Frame::WORLD,
        Arc::new(Net::of(1, 1, knots, vec![0., 0., 1., 1.], poles, None)),
    );
    assert!(interior(&folded, &Surface::Plane(Frame::WORLD), BOX, 1e-8).is_none());
}

#[test]
fn edge_crossings_still_split_an_open_section() {
    use cad_kernel::{
        boolean::split,
        build::{block, sheet},
        props::volume,
    };
    // z = y/2 + 1/4 has no closed intersection with any side of the cube.
    // All four sections need their endpoint seeds from the arrangement.
    let knots = vec![0., 0., 1., 1.];
    let poles = [-1., 2.]
        .into_iter()
        .map(|x| vec![[x, -1., -0.25], [x, 2., 1.25]])
        .collect();
    let cutter = sheet(Net::of(1, 1, knots.clone(), knots, poles, None)).unwrap();
    let cube = block([0.; 3], [1.; 3]).unwrap();
    let pieces = split(&cube, &cutter, 1e-8).unwrap();
    assert_eq!(pieces.len(), 2);
    for piece in &pieces {
        piece.check(1e-8).unwrap();
        assert!((volume(piece) - 0.5).abs() < 1e-8);
    }
}

// Exact quadratic blossom in each direction. Knot insertion changes
// the number and spacing of poles without changing the paraboloid.
fn refined(spans: usize, c: [f64; 2], radius: f64, bend: f64) -> Surface {
    let knots = |graded: bool| {
        let mut knots = vec![0.; 2];
        knots.extend((0..=spans).map(|i| {
            let x = i as f64 / spans as f64;
            if graded {
                x * x
            } else {
                x
            }
        }));
        knots.extend([1.; 2]);
        knots
    };
    let (u, v) = (knots(false), knots(true));
    let poles = u[1..u.len() - 1]
        .windows(2)
        .map(|a| {
            v[1..v.len() - 1]
                .windows(2)
                .map(|b| {
                    let square = |x: &[f64], t: f64| (x[0] - t) * (x[1] - t);
                    [
                        (a[0] + a[1]) * 0.5,
                        (b[0] + b[1]) * 0.5,
                        bend * (square(a, c[0]) + square(b, c[1]) - radius * radius),
                    ]
                })
                .collect()
        })
        .collect();
    Surface::BSpline(Frame::WORLD, Arc::new(Net::of(2, 2, u, v, poles, None)))
}

#[test]
fn an_enclosed_loop_survives_dense_knot_refinement() {
    let center = [0.3125, 0.3125];
    let radius = 0.005;
    let plane = Surface::Plane(Frame::WORLD);
    let flat = refined(96, center, radius, 0.);
    for spans in [16, 64, 256] {
        let bowl = refined(spans, center, radius, 20.);
        for (a, b) in [(&bowl, &plane), (&bowl, &flat), (&flat, &bowl)] {
            let seeds = interior(a, b, BOX, 1e-8).expect("regular dense pair");
            assert!(!seeds.is_empty());
            for [x, y, z] in seeds {
                assert!(
                    z.abs() < 1e-8 && ((x - center[0]).hypot(y - center[1]) - radius).abs() < 1e-8
                );
            }
        }
    }
}

#[test]
fn dense_singular_search_never_claims_an_empty_cover() {
    let c = [0.5, 0.25];
    let plane = Surface::Plane(Frame::WORLD);
    let bowl = refined(128, c, 0., 8.);
    assert!(interior(&bowl, &plane, BOX, 1e-8).is_none());
    assert_eq!(
        interior(&bowl, &plane, ([0.; 3], [0.1; 3]), 1e-8),
        Some(vec![])
    );
    let sheet = refined(64, c, 0., 0.);
    assert!(interior(&sheet, &sheet, BOX, 1e-8).is_none());
}

#[test]
fn dense_extrema_on_knots_survive_a_reused_hierarchy() {
    // Both extrema of the first parameter are on intersections of
    // knot lines and on subdivision boundaries, exactly in binary64.
    let center = [0.5, 0.25];
    let radius = 1. / 128.;
    let plane = Surface::Plane(Frame::WORLD);
    let bowl = refined(128, center, radius, 16.);
    let find = |bounds| interior(&bowl, &plane, bounds, 1e-8).unwrap();
    let seeds = find(BOX);
    assert!(!seeds.is_empty());
    assert!(find(([0.; 3], [0.125; 3])).is_empty());
    assert_eq!(seeds, find(BOX));
    for [x, y, z] in seeds {
        assert!(z.abs() < 1e-8 && ((x - center[0]).hypot(y - center[1]) - radius).abs() < 1e-8);
    }
}

#[test]
fn dense_small_loops_on_tilted_planes() {
    // Independent plane subdivision spent the whole graph budget
    // on these narrow tilted intersections. Pose must not hide them.
    for normal in [[1., 2., 3.], [3., -2., 1.]] {
        let frame = Frame::new([2., -1., 3.], normal, [1., 1., 0.]);
        let plane = Surface::Plane(frame);
        let center = [7.5 / 24., 16.5 / 24.];
        for r in [0.003, 0.008] {
            let Surface::BSpline(_, net) = refined(128, center, r, 20.) else {
                unreachable!()
            };
            let poles = net
                .poles
                .iter()
                .map(|row| row.iter().map(|&p| frame.at(p)).collect())
                .collect();
            let bowl = Surface::BSpline(Frame::WORLD, Arc::new((*net).clone().with_poles(poles)));
            let seeds = interior(&plane, &bowl, ([-6.; 3], [6.; 3]), 1e-8).unwrap();
            assert!(!seeds.is_empty());
            for p in seeds {
                let [u, v] = plane.inverse(p);
                assert!(
                    ((u - center[0]).hypot(v - center[1]) - r).hypot(plane.implicit(p)) <= 1e-8
                );
            }
        }
    }
}
