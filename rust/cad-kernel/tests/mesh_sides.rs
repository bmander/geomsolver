//! **Every side a mesh splits is split for both its triangles** (#904, `mesh::split_shared_diagonals`).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::{build,mesh};

/// **A lens thinner than the bar closes**: its two caps, a ball's each, are both triangulated
/// through the samples of the one circle they share, so they draw the same diagonals, several of
/// them sides of one triangle.  Splitting the first handed another side to the triangle's new half,
/// and that side, still listed on the old one, was then split for its other triangle alone: 34 to
/// 206 sides of these lenses stood open, and 20 of the crossed tori's cut beside one vertex, on
/// B-reps that `check`.
#[test]
fn a_lens_thinner_than_the_bar_is_meshed_closed() {
    for h in [5e-5,1e-3] {
        let ball = |z: f64| build::sphere([0.,0.,z],[1.,0.,0.],1.).unwrap();
        let lens = combined(&ball(0.),&ball(2.-2.*h),Op::Common,1e-7).unwrap();
        lens.check(1e-7).unwrap();
        for angular in [0.05,0.1,0.3] {
            let m = mesh::mesh(&lens,1.1*h,angular).unwrap();
            let open = crate::brep::open_sides(&m);
            assert!(open == 0,"{h:e} thick each way, at {angular}: {open} sides of {} triangles not used once each way",m.tris.len());
        }
    }
}
