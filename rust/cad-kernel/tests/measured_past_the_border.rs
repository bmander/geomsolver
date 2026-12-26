//! **An edge starting off a sheet's border is measured along the border, then along its foot**
//! (contract/topology.md, `props::fluxes`): a file's edge may stand a hair outside the sheet it
//! bounds, and its foot there is held at the sheet's border. An edge cut across that gap starts
//! outside the sheet, its foot still until the curve comes over it and moving past; the rule read
//! the foot as moving from the start, and the loop did not close. The two parts of a file's body
//! read 2.26 mm³ over the whole (CADGenBench 211, a gap of 1.4e-3 mm at the cut). And a corner on
//! a row the sheet collapses to a point is measured across that row.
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

/// A sheet's row collapsed to a point, and a face's corner there, both its edges given one place on the
/// row: their feet leap along it, close in, and the area is read across the row, where a leap weighs
/// nothing. A row collapsed *whole* went unseen, and the leaps were counted by whichever node fell on
/// them (CADGenBench 242's faces #58706 and two more read 1.8% off, and 91.9 mm² for 7.14 once an
/// edge was cut where its foot leaves the border).
#[test]
fn a_face_with_a_corner_on_a_sheets_collapsed_row_is_measured_across_it() {
    // a leaf from its tip at the origin to its end 2 across at x = 10, bowed up across itself
    let points: Vec<[f64;3]> = (0..6).flat_map(|i| (0..6).map(move |j| {
        let (x,t) = (2.*i as f64,j as f64/5.);
        [x,0.2*x*(t-0.5),0.1*x*t*(1.-t)]
    })).collect();
    let net = cad_kernel::nurbs::interpolate_net(&points,6,6,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let surface = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),std::sync::Arc::new(net));
    let read = |tip: [f64;3]| {
        let mut ed = Brep::editor();
        let corners = [tip,[10.,-1.,0.],[10.,1.,0.]];
        let vs = corners.map(|p| ed.vertex(p));
        let ts: Vec<f64> = (0..=8).map(|k| k as f64/8.).collect();
        let across: Vec<[f64;3]> = ts.iter().map(|&v| surface.point([1.,v])).collect();
        // (both edges at the tip given the one place on its row, as the file's are: nothing to close)
        let at = |i: usize| if i == 0 { [0.,1.] } else { surface.inverse(corners[i]) };
        let bow = Curve::BSpline(std::sync::Arc::new(cad_kernel::nurbs::interpolate(&across,&ts,3).unwrap()));
        let line = |p: [f64;3],q: [f64;3]| {
            let d: [f64;3] = std::array::from_fn(|k| q[k]-p[k]);
            let l = d.iter().map(|x| x*x).sum::<f64>().sqrt();
            (Curve::Line {p,d:d.map(|x| x/l)},[0.,l])
        };
        let round = [line(corners[0],corners[1]),(bow,[0.,1.]),line(corners[2],corners[0])].into_iter().enumerate().map(|(i,(c,t))| {
            let j = (i+1)%3;
            let e = ed.edge(EdgeCurve::Curve(c),t,[vs[i],vs[j]]);
            Coedge {edge:e,reversed:false,pcurve:Pcurve::Inverse {a:at(i),b:at(j)}}
        }).collect();
        let f = ed.face(Face {surface:surface.clone(),reversed:false,loops:vec![round],name:"leaf".into()});
        let b = ed.finish();
        area(&b,b.face(f))
    };
    // the sheet's own area, summed over it
    let n = 400;
    let whole = (0..n*n).map(|k| {
        let (_,su,sv) = surface.d1([((k/n) as f64+0.5)/n as f64,((k%n) as f64+0.5)/n as f64]);
        let c = [su[1]*sv[2]-su[2]*sv[1],su[2]*sv[0]-su[0]*sv[2],su[0]*sv[1]-su[1]*sv[0]];
        c.iter().map(|x| x*x).sum::<f64>().sqrt()/(n*n) as f64
    }).sum::<f64>();
    let on = read([0.;3]);
    assert!((on-whole).abs() < 1e-5*whole,"{on} with its tip on the sheet's, not {whole}");
    for gap in [1e-3,1e-4,1e-5] { for way in [[-1.,0.,0.],[-1.,0.3,0.],[-1.,0.,1.],[-1.,-0.5,-0.7],[-0.2,1.,0.3]] {
        let is = read(way.map(|x| gap*x));
        assert!((is-whole).abs() < 10.*gap,"{is} with its tip {gap} off along {way:?}, not {whole}");
    } }
}
