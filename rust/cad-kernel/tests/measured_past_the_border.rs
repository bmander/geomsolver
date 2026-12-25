//! **An edge starting off a sheet's border is measured along the border, then along its foot**
//! (contract/topology.md, `props::fluxes`): a file's edge may stand a hair outside the sheet it
//! bounds, and its foot there is held at the sheet's border. An edge cut across that gap starts
//! outside the sheet, its foot still until the curve comes over it and moving past; the rule read
//! the foot as moving from the start, and the loop did not close. The two parts of a file's body
//! read 2.26 mm³ over the whole (CADGenBench 211, a gap of 1.4e-3 mm at the cut).
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::props::area;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};

/// The area read of the face on a flat sheet over `[0, 10]²` whose outline runs through `corners`.
fn read(corners: &[[f64;2]]) -> f64 {
    let points: Vec<[f64;3]> = (0..6).flat_map(|i| (0..6).map(move |j| [2.*i as f64,2.*j as f64,0.])).collect();
    let net = cad_kernel::nurbs::interpolate_net(&points,6,6,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let surface = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),std::sync::Arc::new(net));
    let n = corners.len();
    let mut ed = Brep::editor();
    let vs: Vec<_> = corners.iter().map(|p| ed.vertex([p[0],p[1],0.])).collect();
    let round = (0..n).map(|i| {
        let (p,q) = (corners[i],corners[(i+1)%n]);
        let (dx,dy) = (q[0]-p[0],q[1]-p[1]);
        let l = dx.hypot(dy);
        let e = ed.edge(EdgeCurve::Curve(Curve::Line {p:[p[0],p[1],0.],d:[dx/l,dy/l,0.]}),[0.,l],[vs[i],vs[(i+1)%n]]);
        Coedge {edge:e,reversed:false,pcurve:Pcurve::Inverse {a:surface.inverse([p[0],p[1],0.]),b:surface.inverse([q[0],q[1],0.])}}
    }).collect();
    let f = ed.face(Face {surface,reversed:false,loops:vec![round],name:"sheet".into()});
    let b = ed.finish();
    area(&b,b.face(f))
}

#[test]
fn the_pieces_of_a_face_cut_across_a_gap_at_its_border_add_up_to_it() {
    for gap in [1e-2,1e-3,1e-4] {
        // its near side bowed off the sheet by the gap, and the face cut in two there
        let whole = read(&[[0.,0.],[3.,-gap],[10.,0.],[10.,10.],[0.,10.]]);
        let left = read(&[[0.,0.],[3.,-gap],[3.,10.],[0.,10.]]);
        let right = read(&[[3.,-gap],[10.,0.],[10.,10.],[3.,10.]]);
        for (what,is,should) in [("whole",whole,100.),("left",left,30.),("right",right,70.)] {
            assert!((is-should).abs() < 1e-9,"{what} at a gap of {gap}: {is}, not {should}");
        }
    }
}
