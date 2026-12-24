//! Rational B-splines in the B-rep kernel (`brep::nurbs`), held to closed forms: a weighted
//! quadratic is a circle exactly, a tensor of two a sphere or a torus, their derivatives what their
//! points' differences say, a net cut or a curve's knot put in the same surface; and solids bounded
//! by them — swept and turned from an exact arc, or read with a rational side — are their volumes,
//! meshed closed, and written to STEP as the file the checker reads back.
use gcs_core::brep::build::{prism,revolve,Profile,ProfileEdge};
use gcs_core::brep::geom::{Frame,V};
use gcs_core::brep::nurbs::{arc,BSpline};
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;
use std::f64::consts::{FRAC_PI_2,PI,TAU};
use std::sync::Arc;
fn close(a: f64,b: f64,tol: f64) { assert!((a-b).abs() <= tol*b.abs().max(1.),"{a} against {b} ({:e})",(a-b)/b.abs().max(1.)); }

const XY: V = [0.,0.,1.];
const XZ: V = [0.,1.,0.];

fn mesh_volume(m: &gcs_core::brep::mesh::Mesh) -> f64 {
    m.tris.iter().map(|t| {
        let [a,b,c] = t.map(|i| m.pts[i as usize]);
        (a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6.
    }).sum()
}

/// A solid with rational faces or edges: valid, its volume `whole`, meshed closed within its bar,
/// and written as the STEP file the checker reads back face for face.
fn holds(what: &str,b: &Brep,whole: f64) {
    b.check(1e-9).unwrap_or_else(|e| panic!("{what}: {e}"));
    close(volume(b),whole,1e-11);
    for bar in [0.01,0.001] {
        let m = gcs_core::brep::mesh::mesh(b,bar,0.2).unwrap_or_else(|e| panic!("{what}: {e}"));
        gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),what)).unwrap_or_else(|e| panic!("{what} at {bar}: {e}"));
        assert!(m.sag <= bar,"{what}: sags {} against {bar}",m.sag);
        assert_eq!(m.turned,0,"{what}: triangles facing against their surfaces");
        let v = mesh_volume(&m);
        assert!((v-whole).abs() <= 24.*bar*whole.abs().powf(2./3.),"{what} at {bar}: {v} against {whole}");
    }
    let text = gcs_core::brep::step::write(b,what,1e-4,gcs_core::brep::step::Fit::Exact).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert!(text.contains("RATIONAL_B_SPLINE"),"{what}: nothing rational written");
    gcs_core::brep::step_check::verify(&text,&gcs_core::brep::step_check::Solid::of(b)).unwrap_or_else(|e| panic!("{what}: {e}"));
}

#[test]
fn solids_swept_and_turned_from_exact_arcs_are_their_closed_forms() {
    // (raised to quartics, the same curves: a quadratic or a cubic is read as the circle it is, #718,
    // and these are held to be swept rational)
    let spline = |c: BSpline| ProfileEdge::Spline(Arc::new(c.elevated(2).unwrap()));
    // a cylinder: a whole circle swept
    let (r,h) = (2.,5.);
    let circle = arc(&Frame::new([1.,2.,0.],XY,[1.,0.,0.]),r,[0.,TAU]);
    let rod = prism(&Profile {names:vec![],origin:[1.,2.,0.],normal:XY,loops:vec![vec![spline(circle)]]},0.,h).unwrap();
    holds("rod",&rod,PI*r*r*h);
    // a ball: a half-circle and its diameter turned
    let half = arc(&Frame::new([0.;3],XZ,[1.,0.,0.]),r,[-FRAC_PI_2,FRAC_PI_2]);
    let ball = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![spline(half),
        ProfileEdge::Line {a:[0.,0.,-r],b:[0.,0.,r]}]]},[0.;3],[0.,0.,1.],TAU).unwrap();
    holds("ball",&ball,4./3.*PI*r*r*r);
    // a torus: a whole circle turned, Pappus's
    let tube = arc(&Frame::new([3.,0.,1.],XZ,[1.,0.,0.]),1.,[0.,TAU]);
    let ring = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![spline(tube)]]},[0.;3],[0.,0.,1.],TAU).unwrap();
    holds("ring",&ring,TAU*3.*PI);
}

/// A cylinder as another kernel hands one over: its side a degree 2 × 1 rational net, its rims that
/// net's circles, its caps planes whose pcurves are those circles in the plane's coordinates.
fn cylinder_json(r: f64,h: f64) -> String {
    let c = arc(&Frame::new([0.;3],XY,[1.,0.,0.]),r,[0.,TAU]);
    let w = c.weights.as_ref().unwrap();
    let list = |x: &[f64]| format!("[{}]",x.iter().map(|v| format!("{v:?}")).collect::<Vec<_>>().join(","));
    let v3 = |p: V| list(&p);
    let rim = |z: f64| format!("{{\"kind\":\"bspline\",\"degree\":2,\"knots\":{},\"poles\":[{}],\"weights\":{}}}",
        list(&c.knots),c.poles.iter().map(|p| v3([p[0],p[1],z])).collect::<Vec<_>>().join(","),list(w));
    let side = format!("{{\"kind\":\"bspline\",\"du\":2,\"dv\":1,\"uknots\":{},\"vknots\":[0,0,{h:?},{h:?}],\"poles\":[{}],\"weights\":[{}]}}",
        list(&c.knots),c.poles.iter().map(|p| format!("[{},{}]",v3([p[0],p[1],0.]),v3([p[0],p[1],h]))).collect::<Vec<_>>().join(","),
        w.iter().map(|&x| list(&[x,x])).collect::<Vec<_>>().join(","));
    let line = |p: [f64;2],d: [f64;2]| format!("{{\"kind\":\"line\",\"p\":[{:?},{:?},0],\"d\":[{:?},{:?},0]}}",p[0],p[1],d[0],d[1]);
    let plane = |z: f64| format!("{{\"kind\":\"plane\",\"frame\":{{\"o\":[0,0,{z:?}],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]}}}}");
    let used = |e: usize,reversed: bool,pcurve: String| format!("{{\"edge\":{e},\"reversed\":{reversed},\"pcurve\":{pcurve}}}");
    format!("{{\"vertices\":[{{\"p\":{},\"tol\":0}},{{\"p\":{},\"tol\":0}}],\"edges\":[\
        {{\"v\":[0,0],\"t\":[0,{TAU:?}],\"tol\":0,\"curve\":{}}},\
        {{\"v\":[1,1],\"t\":[0,{TAU:?}],\"tol\":0,\"curve\":{}}},\
        {{\"v\":[0,1],\"t\":[0,{h:?}],\"tol\":0,\"curve\":{{\"kind\":\"line\",\"p\":{},\"d\":[0,0,1]}}}}],\"faces\":[\
        {{\"reversed\":false,\"surface\":{side},\"loops\":[{{\"outer\":true,\"uses\":[{},{},{},{}]}}]}},\
        {{\"reversed\":true,\"surface\":{},\"loops\":[{{\"outer\":true,\"uses\":[{}]}}]}},\
        {{\"reversed\":false,\"surface\":{},\"loops\":[{{\"outer\":true,\"uses\":[{}]}}]}}]}}",
        v3([r,0.,0.]),v3([r,0.,h]),rim(0.),rim(h),v3([r,0.,0.]),
        used(0,false,line([0.,0.],[1.,0.])),used(2,false,line([TAU,0.],[0.,1.])),
        used(1,true,line([0.,h],[1.,0.])),used(2,true,line([0.,0.],[0.,1.])),
        plane(0.),used(0,false,rim(0.)),plane(h),used(1,false,rim(0.)))
}

#[test]
fn a_cylinder_read_with_a_rational_side_is_its_closed_form() {
    let (r,h) = (1.5,4.);
    let b = gcs_core::brep::json::read(&cylinder_json(r,h)).unwrap();
    assert!(b.faces().iter().any(|f| matches!(&f.surface,gcs_core::brep::geom::Surface::BSpline(_,n) if n.is_rational())));
    assert!(b.edges().iter().all(|e| e.tol() < 1e-12),"{:?}",b.edges().iter().map(|e| e.tol()).collect::<Vec<_>>());
    holds("cylinder",&b,PI*r*r*h);
    // a weight of zero is refused where it is read
    let bad = cylinder_json(r,h).replacen("\"weights\":[1.0,","\"weights\":[0.0,",1);
    assert!(bad != cylinder_json(r,h));
    assert!(gcs_core::brep::json::read(&bad).is_err());
}
