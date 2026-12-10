//! **A point's signed distance to a solid's boundary, read off the B-rep** (`Located::signed_near`):
//! negative inside, the nearest of each face's foot it holds and of each edge's nearest point, and
//! none where nothing of the boundary is within the reach asked.
use cad_kernel::build::block;
use cad_kernel::query::Located;

fn close(a: f64,b: f64) { assert!((a-b).abs() <= 1e-12,"{a} against {b}"); }

#[test]
fn a_box_reads_its_distance_signed_by_its_faces_edges_and_corners() {
    let b = block([0.;3],[2.,3.,4.]).unwrap();
    let at = Located::new(&b,1e-9);
    // beside a face, inside and outside
    close(at.signed_near([1.,1.5,0.25],1.).unwrap(),-0.25);
    close(at.signed_near([1.,1.5,-0.25],1.).unwrap(),0.25);
    close(at.signed_near([1.9,1.5,2.],1.).unwrap(),-0.1);
    // outside beside an edge, and beside a corner: the distance to them, not to a face's plane
    close(at.signed_near([2.3,1.5,-0.4],1.).unwrap(),0.5);
    close(at.signed_near([2.2,3.3,4.6],1.).unwrap(),(0.04f64+0.09+0.36).sqrt());
    // inside, nearer one face than another: the nearer
    close(at.signed_near([0.05,0.2,2.],1.).unwrap(),-0.05);
    // nothing within reach
    assert!(at.signed_near([1.,1.5,2.],0.5).is_none());
    assert!(at.signed_near([1.,1.5,-3.],1.).is_none());
}
