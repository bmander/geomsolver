//! **Where a file's loose edges come together** (#993, contract/booleans.md): a face's side passing a
//! vertex on its other side within its own gap, and a side ending short of the point its face narrows
//! to, each refused wherever the tool crossed the face (CADGenBench 207 and 242); and a loose edge
//! beside such a point measured short of what `check` reads.
use super::side_by_side::{body,bowed,cuts,cuts_to,V};
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::topo::EdgeCurve;
use std::sync::Arc;

#[test]
fn a_loose_side_passing_a_vertex_of_the_faces_other_side_is_walked_round_it() {
    // a block whose edge along `y = 0, z = 1` is a sliver of a face, its straight side in two at a
    // vertex near one end, the front's two faces meeting there a little off it, its other side loose
    let loops: [(&str,&[(usize,usize)]);8] = [("foot",&[(3,0),(2,0),(1,0),(9,0),(0,0)]),("top",&[(4,1),(5,0),(6,0),(7,0)]),
        ("front",&[(0,0),(9,0),(8,0),(4,0)]),("front, on",&[(9,0),(1,0),(5,0),(8,0)]),("right",&[(1,0),(2,0),(6,0),(5,0)]),
        ("back",&[(2,0),(3,0),(7,0),(6,0)]),("left",&[(3,0),(0,0),(4,0),(7,0)]),("sliver",&[(4,0),(8,0),(5,1)])];
    let r = 0.5f64.sqrt();
    let tilted = Surface::Plane(Frame {o:[0.,0.,1.],x:[1.,0.,0.],y:[0.,r,r],z:[0.,-r,r]});
    for off in [1e-2,3e-3] {
        let points = [[0.,0.,0.],[10.,0.,0.],[10.,10.,0.],[0.,10.,0.],[0.,0.,1.],[10.,0.,1.],[10.,10.,1.],[0.,10.,1.],[0.1,0.,1.+0.05*off],[0.1,0.,0.]];
        let side = bowed(points[4],points[5],[0.,0.1*off,off]);
        let b = body(&points,&loops,&[((4,5,1),side)],&[("sliver",tilted.clone())]);
        cuts(&format!("{off} off"),&b,&[([5.,-1.,-1.],[11.,11.,2.]),([-1.,4.,-1.],[11.,11.,2.])]);
    }
}

/// A leaf's sheet, from its tip, a row collapsed to the origin, to its end 2 across, bowed up across
/// itself, and that end's edge.
fn leaf() -> (Surface,Curve) {
    let net: Vec<V> = (0..6).flat_map(|i| (0..6).map(move |j| {
        let (x,t) = (2.*i as f64,j as f64/5.);
        [x,0.2*x*(t-0.5),0.1*x*t*(1.-t)]
    })).collect();
    let net = cad_kernel::nurbs::interpolate_net(&net,6,6,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let leaf = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(net));
    let ts: Vec<f64> = (0..=8).map(|k| k as f64/8.).collect();
    let across: Vec<V> = ts.iter().map(|&v| leaf.point([1.,v])).collect();
    let arch = Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&across,&ts,3).unwrap()));
    (leaf,arch)
}

#[test]
fn a_side_ending_short_of_its_faces_point_is_joined_to_its_own_end_of_it() {
    // a leaf from its tip to its end 2 across, bowed up across itself, over a flat foot: one side ends
    // at the tip, the other `short` of it, and the tip's edge between them is walked before the second
    let points = [[0.;3],[10.,-1.,0.],[10.,1.,0.]];
    let (leaf,arch) = leaf();
    let loops: [(&str,&[(usize,usize)]);3] = [("leaf",&[(1,1),(2,0),(0,0)]),("foot",&[(0,0),(2,0),(1,0)]),("end",&[(1,0),(2,1)])];
    let end = Surface::Plane(Frame::about([10.,0.,0.],[1.,0.,0.]));
    for short in [1e-2,1e-3] {
        let sides = [((0,1,0),bowed([short,-0.1*short,0.],points[1],[0.;3])),((1,2,1),arch.clone())];
        let b = body(&points,&loops,&sides,&[("leaf",leaf.clone()),("end",end.clone())]);
        let pole = b.edges().iter().filter(|e| matches!(e.curve,EdgeCurve::Degenerate)).count();
        assert_eq!(pole,1,"{short} short");
        cuts(&format!("{short} short"),&b,&[([5.,-3.,-1.],[12.,3.,3.]),([-1.,-3.,-1.],[1.,3.,3.]),([4.,-3.,-1.],[6.,0.,3.])]);
    }
}

#[test]
fn a_loose_edge_says_the_gap_check_reads() {
    // the leaf's tip a few micrometres off the point its sheet narrows to, its sides loose too: the gap
    // was measured before the pole's closing seated the sides' ends anew, and from other seeds than
    // `check` seeks its feet from, and read 7e-12 past it
    let (leaf,arch) = leaf();
    let end = Surface::Plane(Frame::about([10.,0.,0.],[1.,0.,0.]));
    let loops: [(&str,&[(usize,usize)]);3] = [("leaf",&[(0,0),(1,1),(2,0)]),("foot",&[(0,0),(2,0),(1,0)]),("end",&[(1,0),(2,1)])];
    let tips = [[0.00171,-0.00202,0.00361],[0.00368,-0.00112,0.00459],[0.00429,0.00214,0.00491],
        [-0.00096,-0.00086,0.00102],[-0.00187,-0.00079,0.00096]];
    for tip in tips {
        let points = [tip,[10.,-1.,0.],[10.,1.,0.]];
        let up = [0.,0.,3e-3];
        let sides = [((0,1,0),bowed(tip,points[1],up)),((0,2,0),bowed(tip,points[2],up)),((1,2,1),arch.clone())];
        let b = body(&points,&loops,&sides,&[("leaf",leaf.clone()),("end",end.clone())]);
        // the parts add up but for what is open at the tip: a side's end there keeps a place across the
        // leaf its curve's own foot leaps from, and the triangle between, as high as the gap and as
        // wide as the leaf a gap from its point (0.2 of it), is read about each body's middle, 10 apart
        // at most: half the triangle for each side, a third of its flow. A sliver lost along a side, a gap
        // square and 1 long at least, is half as much again
        let gap = b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
        let bar = gap*(0.2*gap)*10./3.;
        cuts_to(&format!("its tip at {tip:?}"),&b,&[([5.,-3.,-1.],[12.,3.,3.]),([-1.,-3.,-1.],[1.,3.,3.])],bar);
    }
}
