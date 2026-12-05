//! The ellipsoid as the affine image of a sphere (`geom::Surface::Affine` of a `Sphere`): the
//! sphere's parameters, its foot found exactly (`affine::ellipsoid_foot`), a plane's meeting with
//! it an ellipse in closed form (the image of a circle), its solid one face (`build::ellipsoid`, a
//! ball stretched), and written to STEP as its exact rational net (`fit::face_net`) —
//! brep-bench's geometry/ellipsoid and geometry/ellipsoid-half, both with semi-axes 6, 4 and 3,
//! held to their closed forms.
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{ellipsoid,prism,square};
use gcs_core::brep::props::volume;
use crate::brep::total_area as whole_area;
use std::f64::consts::PI;

fn close(a: f64,b: f64,tol: f64) { assert!((a-b).abs() <= tol*b.abs().max(1.),"{a} against {b} ({:e})",(a-b)/b.abs().max(1.)); }

/// brep-bench's: `x²/36 + y²/16 + z²/9 ≤ 1`.
const SEMI: [f64;3] = [6.,4.,3.];
/// Its area by Legendre's closed form (the case's own number).
const AREA: f64 = 231.24821501597344;

/// brep-bench's geometry/ellipsoid-half: the ellipsoid less everything below `z = 0`, cut by a box
/// reaching past it everywhere but there: the dome and its floor, half the volume, half the area
/// and the floor's `π a b`, meshed closed.
#[test]
fn an_ellipsoid_cut_at_its_equator_is_its_half() {
    let b = ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],SEMI).unwrap();
    let above = prism(&square([0.;3],[0.,0.,1.],20.),0.,10.).unwrap();
    let half = combined(&b,&above,Op::Common,0.).unwrap();
    half.check(1e-9).unwrap();
    assert_eq!(half.faces().len(),2);
    close(volume(&half),48.*PI,1e-10);
    close(whole_area(&half),AREA/2.+24.*PI,1e-9);
    let m = gcs_core::brep::mesh::mesh(&half,1e-3,0.1).unwrap();
    gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),"half")).unwrap();
}
