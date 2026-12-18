//! **A touch's half-branches traced only where the faces are** (#1161): two rounds of one radius
//! on one floor, a pocket's side round and its end round, each a rational B-spline sheet run on
//! into the floor past its foot, touch where their feet cross and meet in the corner along the
//! Steinmetz diagonal. The touch has four half-branches; one runs up into the corner, the others
//! into the run-on, where the two are one plane or a round on its own foot. Traced, the meeting is
//! the corner's one curve: no refusal for the run-on, and the curve ends at the vertex a face's
//! edge gives it, whatever place the touch itself is read at.
use cad_kernel::geom::{Curve,Frame,Surface,V};
use cad_kernel::nurbs::Net;
use cad_kernel::util::space::distance;
use std::sync::Arc;

/// A quarter cylinder of radius 1 as a rational quadratic sheet, from its foot `foot` on the floor
/// z = 0 round to the wall: its arc across from the foot (`out`, the way it rises toward the wall)
/// and along its axis `along` for `run`.
fn round(foot: V,out: V,along: V,run: f64) -> Surface {
    let at = |p: V,k: f64| [p[0]+k*along[0],p[1]+k*along[1],p[2]+k*along[2]];
    let arc = [foot,[foot[0]+out[0],foot[1]+out[1],0.],[foot[0]+out[0],foot[1]+out[1],1.]];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let clamped = |d: usize| [vec![0.;d+1],vec![1.;d+1]].concat();
    let poles = arc.iter().map(|&p| vec![at(p,0.),at(p,run)]).collect();
    let net = Net::of(2,1,clamped(2),clamped(1),poles,Some(vec![vec![1.,1.],vec![w,w],vec![1.,1.]]));
    net.check().unwrap();
    Surface::BSpline(Frame::WORLD,Arc::new(net))
}

/// The pocket's corner: its side wall y = 1 and its end wall x = −1, each round's foot one in from
/// its wall, so the feet cross at the origin and the corner's meeting runs from there to
/// (−1, 1, 1). The side round runs along x from the end wall, the end round along y from y = −3 to
/// the side wall.
fn corner() -> (Surface,Surface) {
    let side = round([-1.,0.,0.],[0.,1.,0.],[1.,0.,0.],4.);
    let end = round([0.,-3.,0.],[-1.,0.,0.],[0.,1.,0.],4.);
    (side,end)
}

/// The corner's one curve: through every point of the diagonal from the touch at the origin up to
/// (−1, 1, 1), on both rounds' cylinders.
fn the_corner(curves: &[Curve]) {
    assert_eq!(curves.len(),1,"the corner's one curve");
    let c = &curves[0];
    for k in 0..=32 {
        let s = k as f64/32.;
        let p = [-s,s,1.-(1.-s*s).sqrt()];
        let q = c.point(c.inverse(p));
        assert!(distance(p,q) < 1e-6,"the corner's meeting at {p:?} is {:e} off the curve",distance(p,q));
    }
}

/// The half-branches into the run-on stay where the two touch however far they are stepped out:
/// within the box (a box wide enough to hold the sixty-four steps the step-out ran to) or out of it,
/// each leaves the patches and traces nothing, and the meeting is not refused as shallow.
#[test]
fn a_touchs_half_branches_into_a_sheets_run_on_trace_nothing() {
    let (side,end) = corner();
    for (lo,hi) in [([-1.5,-0.5,-0.5],[0.5,1.5,1.5]),([-20.;3],[20.;3])] {
        let curves = cad_kernel::ssi::trace(&side,&end,&[[0.;3],[-1.,1.,1.]],lo,hi,1e-8)
            .unwrap_or_else(|e| panic!("refused within {lo:?}..{hi:?}: {e}"));
        the_corner(&curves);
    }
}

/// A vertex seeded a hair along the side round's foot from where the two touch — where that edge
/// crosses the end round, on both within the tolerance, the two standing too near parallel there
/// for the hair to be told from the touch — is where the curve ends: the touch is held there, not
/// at the place `touch_near` reads it at; and the half-branches from it, on both patches for that
/// hair, are no curves of their own.
#[test]
fn a_touch_is_held_at_a_vertex_it_cannot_be_told_from() {
    let (side,end) = corner();
    let vertex = [-1e-5,0.,0.];
    let curves = cad_kernel::ssi::trace(&side,&end,&[vertex],[-1.5,-0.5,-0.5],[0.5,1.5,1.5],1e-8).unwrap();
    assert_eq!(curves.len(),1);
    let c = &curves[0];
    let near = distance(c.point(c.inverse(vertex)),vertex);
    assert!(near < 1e-9,"the curve passes {near:e} from its vertex");
}
