//! Rational B-splines in the B-rep kernel (`brep::nurbs`), held to closed forms: a weighted
//! quadratic is a circle exactly, a tensor of two a sphere or a torus, their derivatives what their
//! points' differences say, a net cut or a curve's knot put in the same surface; and solids bounded
//! by them — swept and turned from an exact arc, or read with a rational side — are their volumes,
//! meshed closed, and written to STEP as the file the checker reads back.
use cad_kernel::build::sheet;
use cad_kernel::geom::{Frame,V};
use cad_kernel::nurbs::{arc,BSpline,Net};
use std::f64::consts::{FRAC_PI_2,PI,TAU};
use std::sync::Arc;

fn dist(a: V,b: V) -> f64 { ((a[0]-b[0]).powi(2)+(a[1]-b[1]).powi(2)+(a[2]-b[2]).powi(2)).sqrt() }
fn close(a: f64,b: f64,tol: f64) { assert!((a-b).abs() <= tol*b.abs().max(1.),"{a} against {b} ({:e})",(a-b)/b.abs().max(1.)); }
/// `a` within `tol` of `b`, relative to `scale`.
fn near(a: V,b: V,tol: f64,what: &str) { assert!(dist(a,b) <= tol,"{what}: {a:?} against {b:?} ({:e})",dist(a,b)); }

const XY: V = [0.,0.,1.];

/// The unit circle in the plane of x and y, a turn from angle 0.
fn unit_circle() -> BSpline { arc(&Frame::new([0.;3],XY,[1.,0.,0.]),1.,[0.,TAU]) }

#[test]
fn an_arc_is_its_circle_exactly() {
    let f = Frame::new([1.,-2.,3.],[1.,1.,1.],[1.,-1.,0.]);
    let r = 2.5;
    for span in [[0.,TAU],[0.3,1.2],[-1.,2.5],[0.,FRAC_PI_2],[0.,PI]] {
        let c = arc(&f,r,span);
        assert!(c.is_rational() && c.degree == 2);
        assert_eq!(c.domain(),span);
        // every point on the circle, and at each knot the point at that angle
        let [a,z] = span;
        for k in 0..=200 {
            let p = c.point(a+(z-a)*k as f64/200.);
            close(dist(p,f.o),r,2e-15);
            let l = f.local(p);
            assert!(l[2].abs() <= 1e-14,"off its plane by {}",l[2]);
        }
        for &t in &c.knots {
            near(c.point(t),[0,1,2].map(|k| f.o[k]+r*(t.cos()*f.x[k]+t.sin()*f.y[k])),1e-14,"a knot");
        }
        // its derivatives are its points' differences: the tangent along the circle, C'' too
        let h = 1e-5;
        for k in 1..40 {
            let t = a+(z-a)*k as f64/40.;
            if c.knots.iter().any(|&kn| (kn-t).abs() < 2.*h) { continue }
            let (p,d,dd) = c.d2(t);
            let (p0,p1) = (c.point(t-h),c.point(t+h));
            near(d,[0,1,2].map(|k| (p1[k]-p0[k])/(2.*h)),1e-8,"C'");
            let (d0,d1) = (c.d2(t-h).1,c.d2(t+h).1);
            near(dd,[0,1,2].map(|k| (d1[k]-d0[k])/(2.*h)),1e-7,"C''");
            // square to the radius, which a circle's tangent is
            let q = [0,1,2].map(|k| p[k]-f.o[k]);
            assert!((q[0]*d[0]+q[1]*d[1]+q[2]*d[2]).abs() <= 1e-12*r*(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt());
        }
        // within its poles' hull: each span's box holds its points
        let (lo,hi) = cad_kernel::geom::Curve::BSpline(Arc::new(c.clone())).bounds(span);
        for k in 0..=50 {
            let p = c.point(a+(z-a)*k as f64/50.);
            assert!((0..3).all(|i| p[i] >= lo[i]-1e-12 && p[i] <= hi[i]+1e-12));
        }
    }
}

#[test]
fn weights_of_one_are_the_polynomial_spline() {
    let knots = vec![0.,0.,0.,0.,0.4,1.,1.,1.,1.];
    let poles: Vec<V> = (0..5).map(|i| { let x = i as f64; [x,(x*1.3).sin(),0.2*x*x] }).collect();
    let plain = BSpline::new(3,knots.clone(),poles.clone()).unwrap();
    let ones = BSpline::rational(3,knots,poles,vec![1.;5]).unwrap();
    for k in 0..=20 {
        let t = k as f64/20.;
        let (a,b) = (plain.d2(t),ones.d2(t));
        for (p,q) in [(a.0,b.0),(a.1,b.1),(a.2,b.2)] { near(p,q,1e-13,"weights of one"); }
    }
}

#[test]
fn weights_that_are_not_finite_and_positive_are_refused() {
    let c = unit_circle();
    for bad in [vec![1.;8],vec![1.,0.,1.,1.,1.,1.,1.,1.,1.],vec![1.,-0.5,1.,1.,1.,1.,1.,1.,1.],vec![1.,f64::NAN,1.,1.,1.,1.,1.,1.,1.],
        vec![1.,f64::INFINITY,1.,1.,1.,1.,1.,1.,1.]] {
        assert!(BSpline::rational(2,c.knots.clone(),c.poles.clone(),bad.clone()).is_err(),"{bad:?}");
    }
    let mut net = sphere(1.);
    assert!(net.check().is_ok());
    net.weights.as_mut().unwrap()[2][1] = 0.;
    assert!(net.check().is_err());
    net.weights.as_mut().unwrap()[2].pop();
    assert!(net.check().is_err());
}

/// The surface of revolution of the meridian `m` (its poles `(ρ, 0, z)`) about z, a whole turn: the
/// tensor of the unit circle and `m`, each pole the circle's scaled by the meridian's `ρ` and lifted
/// to its `z`, weighed by both (Piegl and Tiller A8.1).
fn turned(m: &BSpline) -> Net {
    let c = unit_circle();
    let (cw,mw) = (c.weights.as_ref().unwrap(),m.weights.as_ref().unwrap());
    let poles = c.poles.iter().map(|q| m.poles.iter().map(|p| [q[0]*p[0],q[1]*p[0],p[2]]).collect()).collect();
    let weights = cw.iter().map(|&a| mw.iter().map(|&b| a*b).collect()).collect();
    Net::of(2,2,c.knots.clone(),m.knots.clone(),poles,Some(weights))
}
/// The sphere of radius `r` about the origin: its meridian a half-circle from the south pole up.
fn sphere(r: f64) -> Net { turned(&arc(&Frame::new([0.;3],[0.,-1.,0.],[1.,0.,0.]),r,[-FRAC_PI_2,FRAC_PI_2])) }
/// The torus about z through the origin, its tube of radius `r` about the circle of radius `big`.
fn torus(big: f64,r: f64) -> Net { turned(&arc(&Frame::new([big,0.,0.],[0.,-1.,0.],[1.,0.,0.]),r,[0.,TAU])) }

/// Each derivative of a net against its points' (or its first derivatives') differences.
fn derivatives_are_differences(n: &Net,what: &str) {
    let [[u0,u1],[v0,v1]] = n.domain();
    let h = 1e-5;
    let interior = |t: f64,k: &[f64]| k.iter().all(|&x| (x-t).abs() > 2.*h);
    for i in 1..12 { for j in 1..12 {
        let (u,v) = (u0+(u1-u0)*i as f64/12.+1e-3,v0+(v1-v0)*j as f64/12.+1e-3);
        if !interior(u,&n.uknots) || !interior(v,&n.vknots) { continue }
        let [s,su,sv,suu,suv,svv] = n.d2(u,v);
        let (s1,su1,sv1) = n.d1(u,v);
        near(s,s1,1e-14,what); near(su,su1,1e-12,what); near(sv,sv1,1e-12,what);
        let diff = |f: &dyn Fn(f64,f64) -> V,du: f64,dv: f64| -> V {
            let (a,b) = (f(u-du,v-dv),f(u+du,v+dv));
            [0,1,2].map(|k| (b[k]-a[k])/(2.*h))
        };
        near(su,diff(&|u,v| n.point(u,v),h,0.),1e-8,what);
        near(sv,diff(&|u,v| n.point(u,v),0.,h),1e-8,what);
        near(suu,diff(&|u,v| n.d1(u,v).1,h,0.),1e-7,what);
        near(suv,diff(&|u,v| n.d1(u,v).1,0.,h),1e-7,what);
        near(suv,diff(&|u,v| n.d1(u,v).2,h,0.),1e-7,what);
        near(svv,diff(&|u,v| n.d1(u,v).2,0.,h),1e-7,what);
    } }
}

#[test]
fn tensors_of_arcs_are_spheres_and_tori() {
    let (r,big,tube) = (3.,4.,1.25);
    let (s,t) = (sphere(r),torus(big,tube));
    for k in 0..=40 { for j in 0..=40 {
        let (u,v) = (TAU*k as f64/40.,-FRAC_PI_2+PI*j as f64/40.);
        close(dist(s.point(u,v),[0.;3]),r,2e-15);
        let p = t.point(u,TAU*j as f64/40.);
        close(((p[0].hypot(p[1])-big).powi(2)+p[2]*p[2]).sqrt(),tube,1e-14);
    } }
    derivatives_are_differences(&s,"the sphere");
    derivatives_are_differences(&t,"the torus");
}

#[test]
fn a_rational_net_cut_is_the_same_surface() {
    let t = torus(4.,1.25);
    for (bu,bv) in [([0.4,2.],[0.3,4.]),([0.,FRAC_PI_2],[PI,TAU]),([1.,1.3],[2.,2.2])] {
        let cut = t.segment(bu,bv);
        assert!(cut.is_rational());
        assert!(cut.check().is_ok());
        assert_eq!(cut.domain(),[bu,bv]);
        for i in 0..=6 { for j in 0..=6 {
            let (u,v) = (bu[0]+(bu[1]-bu[0])*i as f64/6.,bv[0]+(bv[1]-bv[0])*j as f64/6.);
            let (a,b) = (t.d1(u,v),cut.d1(u,v));
            for (p,q) in [(a.0,b.0),(a.1,b.1),(a.2,b.2)] { near(p,q,1e-11,"a cut torus"); }
        } }
        // its sheet's edges lie on it, weighed as it is
        let b = sheet(cut).unwrap();
        let f = &b.faces()[0];
        for c in &f.loops[0] {
            let e = &b.edges()[c.edge.index()];
            for k in 0..=10 {
                let x = e.t[0]+(e.t[1]-e.t[0])*k as f64/10.;
                near(f.surface.point(c.pcurve.at(x,e,&f.surface,b.vertices())),e.point(x,b.vertices()),1e-12,"a sheet's edge");
            }
        }
    }
}

/// A band of a cylinder of radius `r` and height `h` round `turn` radians, its side a net of two
/// rational quadratic arcs (each half the turn), alone: four edges, its rims that net's arcs.
fn band_json(r: f64,h: f64,turn: f64) -> String {
    let half = turn/2.;
    let w = (half/2.).cos();
    let at = |a: f64,s: f64| [s*r*a.cos(),s*r*a.sin()];
    let poles = [at(0.,1.),at(half/2.,1./w),at(half,1.),at(1.5*half,1./w),at(turn,1.)];
    let weights = [1.,w,1.,w,1.];
    let list = |x: &[f64]| format!("[{}]",x.iter().map(|v| format!("{v:?}")).collect::<Vec<_>>().join(","));
    let knots = "[0,0,0,0.5,0.5,1,1,1]";
    let rim = |z: f64| format!("{{\"kind\":\"bspline\",\"degree\":2,\"knots\":{knots},\"poles\":[{}],\"weights\":{}}}",
        poles.iter().map(|p| list(&[p[0],p[1],z])).collect::<Vec<_>>().join(","),list(&weights));
    let side = format!("{{\"kind\":\"bspline\",\"du\":2,\"dv\":1,\"uknots\":{knots},\"vknots\":[0,0,{h:?},{h:?}],\"poles\":[{}],\"weights\":[{}]}}",
        poles.iter().map(|p| format!("[{},{}]",list(&[p[0],p[1],0.]),list(&[p[0],p[1],h]))).collect::<Vec<_>>().join(","),
        weights.iter().map(|&x| list(&[x,x])).collect::<Vec<_>>().join(","));
    let line = |p: [f64;2],d: [f64;2]| format!("{{\"kind\":\"line\",\"p\":[{:?},{:?},0],\"d\":[{:?},{:?},0]}}",p[0],p[1],d[0],d[1]);
    let used = |e: usize,reversed: bool,pcurve: String| format!("{{\"edge\":{e},\"reversed\":{reversed},\"pcurve\":{pcurve}}}");
    let [a,z] = [poles[0],poles[4]];
    format!("{{\"vertices\":[{{\"p\":{},\"tol\":0}},{{\"p\":{},\"tol\":0}},{{\"p\":{},\"tol\":0}},{{\"p\":{},\"tol\":0}}],\"edges\":[\
        {{\"v\":[0,1],\"t\":[0,1],\"tol\":0,\"curve\":{}}},\
        {{\"v\":[2,3],\"t\":[0,1],\"tol\":0,\"curve\":{}}},\
        {{\"v\":[0,2],\"t\":[0,{h:?}],\"tol\":0,\"curve\":{{\"kind\":\"line\",\"p\":{},\"d\":[0,0,1]}}}},\
        {{\"v\":[1,3],\"t\":[0,{h:?}],\"tol\":0,\"curve\":{{\"kind\":\"line\",\"p\":{},\"d\":[0,0,1]}}}}],\"faces\":[\
        {{\"reversed\":false,\"surface\":{side},\"loops\":[{{\"outer\":true,\"uses\":[{},{},{},{}]}}]}}]}}",
        list(&[a[0],a[1],0.]),list(&[z[0],z[1],0.]),list(&[a[0],a[1],h]),list(&[z[0],z[1],h]),rim(0.),rim(h),
        list(&[a[0],a[1],0.]),list(&[z[0],z[1],0.]),
        used(0,false,line([0.,0.],[1.,0.])),used(3,false,line([1.,0.],[0.,1.])),
        used(1,true,line([0.,h],[1.,0.])),used(2,true,line([0.,0.],[0.,1.])))
}
/// **A stretch of a use is read by ten nodes only where they read it** (`props`'s `checked`): a
/// band of a cylinder round 340°, its side a net of two rational arcs of 170° each and its rims those
/// arcs, has each rim's stretch between its knots read by ten Gauss nodes, which read 1e-8 of the
/// band's area off unchecked; checked by their Kronrod extension, the band is `r θ h` to rounding,
/// and a quarter's ten-node reading, already exact, is kept.
#[test]
fn a_rational_arcs_stretch_is_read_to_its_closed_form() {
    for deg in [90.,160.,300.,340.] {
        let (r,h,turn) = (2.,0.5,deg*PI/180.);
        let b = cad_kernel::json::read(&band_json(r,h,turn)).unwrap_or_else(|e| panic!("{deg}°: {e}"));
        close(cad_kernel::props::area(&b,&b.faces()[0]),r*turn*h,1e-14);
    }
}

/// **A surface of revolution is read as its meridian turned** (#63): its pcurves run in the angle
/// turned through, wherever round the turn the face stands. A band of a cone, its meridian a spline
/// from radius 2 to 3 over a height of 1, turned `θ` from each of several angles, has the area
/// `θ √2 · 5/2`. (Handed over as a rational net, whose own parameter is no angle, the same face
/// read a different area at each.)
#[test]
fn a_surface_of_revolution_is_read_by_the_angle_it_is_turned() {
    let turn = 0.4;
    for from in [0.,0.3,1.1,2.9] {
        let to = from+turn;
        let at = |r: f64,z: f64,a: f64| format!("[{:?},{:?},{z:?}]",r*f64::cos(a),r*f64::sin(a));
        let frame = |z: f64| format!("\"frame\":{{\"o\":[0,0,{z:?}],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]}}");
        let spline = |a: f64| format!("{{\"kind\":\"bspline\",\"degree\":1,\"knots\":[0,0,1,1],\"poles\":[{},{}]}}",at(2.,0.,a),at(3.,1.,a));
        let circle = |r: f64,z: f64| format!("{{\"kind\":\"circle\",{},\"r\":{r:?}}}",frame(z));
        let line = |p: [f64;2],d: [f64;2]| format!("{{\"kind\":\"line\",\"p\":[{:?},{:?},0],\"d\":[{:?},{:?},0]}}",p[0],p[1],d[0],d[1]);
        let used = |e: usize,reversed: bool,p: String| format!("{{\"edge\":{e},\"reversed\":{reversed},\"pcurve\":{p}}}");
        let vertices: Vec<String> = [at(2.,0.,from),at(2.,0.,to),at(3.,1.,from),at(3.,1.,to)].iter().map(|p| format!("{{\"p\":{p},\"tol\":0}}")).collect();
        let edge = |v: [usize;2],t: [f64;2],c: String| format!("{{\"v\":[{},{}],\"t\":[{:?},{:?}],\"tol\":0,\"curve\":{c}}}",v[0],v[1],t[0],t[1]);
        let edges = [edge([0,1],[from,to],circle(2.,0.)),edge([2,3],[from,to],circle(3.,1.)),
            edge([0,2],[0.,1.],spline(from)),edge([1,3],[0.,1.],spline(to))];
        let uses = [used(0,false,line([0.,0.],[1.,0.])),used(3,false,line([to,0.],[0.,1.])),
            used(1,true,line([0.,1.],[1.,0.])),used(2,true,line([from,0.],[0.,1.]))];
        let text = format!("{{\"vertices\":[{}],\"edges\":[{}],\"faces\":[{{\"reversed\":false,\"surface\":{{\"kind\":\"revolution\",{},\"meridian\":{}}},\
            \"loops\":[{{\"outer\":true,\"uses\":[{}]}}]}}]}}",vertices.join(","),edges.join(","),frame(0.),spline(0.),uses.join(","));
        let b = cad_kernel::json::read(&text).unwrap_or_else(|e| panic!("from {from}: {e}"));
        assert_eq!(b.faces()[0].surface.kind(),"revolution");
        assert!(b.edges().iter().all(|e| e.tol() < 1e-12),"from {from}: every edge on its pcurves' images");
        close(cad_kernel::props::area(&b,&b.faces()[0]),turn*2f64.sqrt()*2.5,1e-13);
    }
}

/// **A curve swept straight is read as its section** (#63), its `u` the section's own parameter: a
/// quarter of a tube over a rational arc, its rims the arc moved, has area `r π/2 h`.
#[test]
fn a_surface_of_extrusion_is_read_as_its_section() {
    let (r,h,c) = (2.,1.5,std::f64::consts::FRAC_1_SQRT_2);
    let arc = |z: f64| format!("{{\"kind\":\"bspline\",\"degree\":2,\"knots\":[0,0,0,1,1,1],\"poles\":[[{r:?},0,{z:?}],[{r:?},{r:?},{z:?}],[0,{r:?},{z:?}]],\"weights\":[1,{c:?},1]}}");
    let line = |p: [f64;3],d: [f64;3]| format!("{{\"kind\":\"line\",\"p\":[{:?},{:?},{:?}],\"d\":[{:?},{:?},{:?}]}}",p[0],p[1],p[2],d[0],d[1],d[2]);
    let used = |e: usize,reversed: bool,p: [f64;2],d: [f64;2]| format!("{{\"edge\":{e},\"reversed\":{reversed},\"pcurve\":{}}}",line([p[0],p[1],0.],[d[0],d[1],0.]));
    let edge = |v: [usize;2],end: f64,c: String| format!("{{\"v\":[{},{}],\"t\":[0,{end:?}],\"tol\":0,\"curve\":{c}}}",v[0],v[1]);
    let edges = [edge([0,1],1.,arc(0.)),edge([2,3],1.,arc(h)),edge([0,2],h,line([r,0.,0.],[0.,0.,1.])),edge([1,3],h,line([0.,r,0.],[0.,0.,1.]))].join(",");
    let uses = [used(0,false,[0.,0.],[1.,0.]),used(3,false,[1.,0.],[0.,1.]),used(1,true,[0.,h],[1.,0.]),used(2,true,[0.,0.],[0.,1.])].join(",");
    let text = format!("{{\"vertices\":[{{\"p\":[{r:?},0,0],\"tol\":0}},{{\"p\":[0,{r:?},0],\"tol\":0}},{{\"p\":[{r:?},0,{h:?}],\"tol\":0}},{{\"p\":[0,{r:?},{h:?}],\"tol\":0}}],\
        \"edges\":[{edges}],\"faces\":[{{\"reversed\":false,\"surface\":{{\"kind\":\"extrusion\",\
        \"frame\":{{\"o\":[{r:?},0,0],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]}},\"section\":{}}},\"loops\":[{{\"outer\":true,\"uses\":[{uses}]}}]}}]}}",arc(0.));
    let b = cad_kernel::json::read(&text).unwrap();
    assert!(b.edges().iter().all(|e| e.tol() < 1e-12));
    close(cad_kernel::props::area(&b,&b.faces()[0]),r*FRAC_PI_2*h,1e-13);
}

/// **A pole's degenerate edge is read as the line it is in the face's parameters** (#63): a ball
/// handed over as one face, its meridian from pole to pole and a degenerate edge at each, encloses
/// `4/3 π r³` and has area `4 π r²`. (Kept as a curve of its own, the edge weighed nothing in the
/// face's boundary, and the ball measured nought.)
#[test]
fn a_ball_handed_over_encloses_its_volume() {
    let (r,q) = (2.,FRAC_PI_2);
    let frame = "\"frame\":{\"o\":[0,0,0],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]}";
    let line = |p: [f64;2],d: [f64;2]| format!("{{\"kind\":\"line\",\"p\":[{:?},{:?},0],\"d\":[{:?},{:?},0]}}",p[0],p[1],d[0],d[1]);
    let used = |e: usize,reversed: bool,p: String| format!("{{\"edge\":{e},\"reversed\":{reversed},\"pcurve\":{p}}}");
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let meridian = format!("{{\"kind\":\"bspline\",\"degree\":2,\"knots\":[{:?},{:?},{:?},0,0,{q:?},{q:?},{q:?}],\
        \"poles\":[[0,0,-{r:?}],[{r:?},0,-{r:?}],[{r:?},0,0],[{r:?},0,{r:?}],[0,0,{r:?}]],\"weights\":[1,{c:?},1,{c:?},1]}}",-q,-q,-q);
    let edges = format!("{{\"v\":[0,0],\"t\":[0,{TAU:?}],\"tol\":0,\"degenerate\":true}},\
        {{\"v\":[0,1],\"t\":[{:?},{q:?}],\"tol\":0,\"curve\":{meridian}}},\
        {{\"v\":[1,1],\"t\":[0,{TAU:?}],\"tol\":0,\"degenerate\":true}}",-q);
    let uses = [used(0,false,line([0.,-q],[1.,0.])),used(1,false,line([TAU,0.],[0.,1.])),
        used(2,true,line([0.,q],[1.,0.])),used(1,true,line([0.,0.],[0.,1.]))].join(",");
    for (kind,surface) in [("sphere",format!("{{\"kind\":\"sphere\",{frame},\"r\":{r:?}}}")),
            ("revolution",format!("{{\"kind\":\"revolution\",{frame},\"meridian\":{meridian}}}"))] {
        // a sphere's `v` is its latitude, which the rational meridian's parameter is only at its ends
        // and its middle: its seam is a circle there
        let edges = if kind == "revolution" { edges.clone() } else {
            edges.replace(&meridian,&format!("{{\"kind\":\"circle\",\"frame\":{{\"o\":[0,0,0],\"x\":[1,0,0],\"y\":[0,0,1],\"z\":[0,-1,0]}},\"r\":{r:?}}}"))
        };
        let text = format!("{{\"vertices\":[{{\"p\":[0,0,-{r:?}],\"tol\":0}},{{\"p\":[0,0,{r:?}],\"tol\":0}}],\"edges\":[{edges}],\
            \"faces\":[{{\"reversed\":false,\"surface\":{surface},\"loops\":[{{\"outer\":true,\"uses\":[{uses}]}}]}}]}}");
        let b = cad_kernel::json::read(&text).unwrap_or_else(|e| panic!("{kind}: {e}"));
        b.check(1e-9).unwrap_or_else(|e| panic!("{kind}: {e}"));
        close(cad_kernel::props::volume(&b),4./3.*PI*r*r*r,1e-12);
        close(cad_kernel::props::area(&b,&b.faces()[0]),4.*PI*r*r,1e-12);
    }
}

#[test]
fn ray_crosses_a_long_weighted_quarter_cylinder_in_its_own_span() {
    use cad_kernel::{geom::{Curve,Surface},query::{curve_surface,Meets}};
    // The weights are essential. Narrowing over unweighted Bernstein
    // poles would put an oblique ray in the wrong part of the quarter.
    let q = arc(&Frame::WORLD,2.,[0.,FRAC_PI_2]);
    let z: Vec<_> = (0..=128).map(|i| i as f64/128.).collect();
    let v = std::iter::once(0.).chain(z.iter().copied()).chain([1.]).collect();
    let poles = q.poles.iter().map(|p| z.iter().map(|&h| [p[0],p[1],h]).collect()).collect();
    let weights = q.weights.unwrap().into_iter().map(|w| vec![w;z.len()]).collect();
    let net = Net::of(2,1,q.knots,v,poles,Some(weights));
    net.check().unwrap();
    let s = Surface::BSpline(Frame::WORLD,Arc::new(net));
    for (a,z) in [(0.18_f64,0.237),(0.785,0.5),(1.41,0.903)] {
        let (y,x) = a.sin_cos();
        let line = Curve::Line {p:[0.,0.,z],d:[x,y,0.]};
        let Meets::At(hits) = curve_surface(&line,[0.,3.],&s,1e-8) else { panic!("no ray result") };
        assert_eq!(hits.len(),1);
        assert!(!hits[0].1);
        close(hits[0].0,2.,1e-8);
    }
}

#[test]
fn two_polynomial_spans_at_a_repeated_knot() {
    // Each span traces (s,s²) translated by its index (a line for p=1).
    // The two parameter speeds differ. At the join take the right derivative.
    for p in 1..=25 {
        let d = p as f64;
        let mut knots = vec![-1.;p+1];
        knots.extend(vec![0.25;p]);
        knots.extend(vec![2.25;p+1]);
        let mut poles = Vec::new();
        for i in 0..2 {
            for j in i..=p {
                let k = j as f64;
                let y = if p == 1 { k } else { k*(k-1.)/(d*(d-1.)) };
                poles.push([i as f64+k/d,i as f64+y,0.]);
            }
        }
        let curve = BSpline::new(p,knots,poles).unwrap();
        for t in [-1.,-0.7,0.25_f64.next_down(),0.25,0.25_f64.next_up(),1.6,2.25] {
            let (i,a,h) = if t < 0.25 { (0.,-1.,1.25) } else { (1.,0.25,2.) };
            let s = (t-a)/h;
            let (y,dy,ddy) = if p == 1 { (s,1.,0.) } else { (s*s,2.*s,2.) };
            let (q,v,w) = curve.d2(t);
            near(q,[i+s,i+y,0.],1e-12,"position");
            near(v,[1./h,dy/h,0.],1e-11,"velocity");
            near(w,[0.,ddy/(h*h),0.],1e-10,"acceleration");
        }
    }
}
