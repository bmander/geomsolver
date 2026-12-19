//! **A sheet's distance at a crease is the point's from the crease** (contract/geometry.md,
//! `Surface::implicit`, `Surface::Offset`; brep-bench's benchy, whose well wall's sheet has a knot
//! of multiplicity three followed by its pole row given again, the sheet only G0 there): a point
//! in the fan between the two sides' normals has its foot on the crease, and the distance read
//! along either side's normal there falls short of the point's by `1 − cos` of its angle off that
//! normal — which side Newton's method stopped on being its start's, a warm start read a ball's
//! centre on the round's offset as 8.4e-5 off it and the round's canal missed its fit by 0.24.
//! Held on two walls creased by `TURN` (the crease plain, and stilled: its pole given again), read
//! along a sweep round the crease and back, so each point's foot is sought from either side's.
use cad_kernel::geom::{Frame, Surface, V};
use cad_kernel::nurbs::Net;
use cad_kernel::util::space::{norm, sub};
use std::sync::Arc;

/// The angle the wall turns through at its crease.
const TURN: f64 = 0.05;

/// The crease's knot.
const K: f64 = 0.977861293688;

/// A wall straight up from a path along `x` to `(15, 0)` and on from there turned by `TURN`
/// toward `+y`, the crease a knot of multiplicity three — with the crease's pole given again past
/// it when `stilled` (benchy's), its rate there nothing.
pub(crate) fn wall(stilled: bool) -> Net {
    let (c, s) = (TURN.cos(), TURN.sin());
    let on = |l: f64| [15. + l * c, l * s];
    let path: Vec<[f64; 2]> = if stilled {
        vec![[0., 0.], [5., 0.], [10., 0.], [15., 0.], [15., 0.], on(5.), on(10.)]
    } else {
        vec![[0., 0.], [5., 0.], [10., 0.], [15., 0.], on(5. / 3.), on(10. / 3.), on(5.)]
    };
    Net::of(3, 1, vec![0., 0., 0., 0., K, K, K, 2., 2., 2., 2.], vec![0., 0., 1., 1.],
        path.iter().map(|p| vec![[p[0], p[1], -1.], [p[0], p[1], 6.]]).collect(), None)
}

/// A point at `rho` from the crease at height 2, at `phi` from the first side's normal `−y`
/// toward the second's, and its distance from the wall on the normals' side: along the first
/// side's normal before the fan, along the second's past it, and from the crease within it.
fn round_the_crease(rho: f64, phi: f64) -> (V, f64) {
    let p = [15. + rho * phi.sin(), -rho * phi.cos(), 2.];
    let d = if phi < 0. { rho * phi.cos() } else if phi > TURN { rho * (phi - TURN).cos() } else { rho };
    (p, d)
}

#[test]
fn a_sheets_distance_in_a_creases_fan_is_the_points_from_the_crease() {
    for stilled in [false, true] {
        let net = Arc::new(wall(stilled));
        for (s, off) in [(Surface::BSpline(Frame::WORLD, net.clone()), 0.), (Surface::Offset(Frame::WORLD, net.clone(), 0.3), 0.3)] {
            let mut worst: f64 = 0.;
            for rho in [0.5, 1.3, 2.] {
                // round the crease and back, by steps a march would take
                let sweep: Vec<f64> = (0..=40).chain((0..40).rev()).map(|i| -2. * TURN + 5. * TURN * i as f64 / 40.).collect();
                for phi in sweep {
                    let (p, d) = round_the_crease(rho, phi);
                    let (value, g) = s.side(p);
                    worst = worst.max((value - (d - off)).abs());
                    // the gradient a unit, and within the fan the way from the crease
                    assert!((norm(g) - 1.).abs() < 1e-12, "stilled {stilled}: gradient {g:?}");
                    if 0. < phi && phi < TURN {
                        let from = sub(p, [15., 0., 2.]);
                        let way = [from[0] / rho, from[1] / rho, 0.];
                        assert!(norm(sub(g, way)) < 1e-9, "stilled {stilled}, phi {phi}: gradient {g:?}, want {way:?}");
                    }
                    assert!((s.implicit(p) - value).abs() < 1e-12, "implicit and side read alike");
                }
            }
            assert!(worst < 1e-10, "stilled {stilled}, offset {off}: the distance {worst:e} off the point's");
        }
    }
}

