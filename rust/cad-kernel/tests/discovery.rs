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
    let Surface::BSpline(_, net) = quadratic(0.3125, 0.3125, radius, -bend) else {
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
