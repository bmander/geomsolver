//! **One edge held by two solids as two fits of it, where its two faces cross at a shallow lean**
//! (#1350, benchy's `band`): each fit stands on both faces, and off the other along them by many
//! times that.
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve,Face,Pcurve};
use cad_kernel::util::space::distance;

/// A prism 10 long in y of the polygon `p` in x and z.
fn lifted(p: &[[f64;2]]) -> Brep {
    let q: Vec<V> = p.iter().map(|p| [p[0],0.,p[1]]).collect();
    let edges = (0..q.len()).map(|i| ProfileEdge::Line {a:q[i],b:q[(i+1)%q.len()]}).collect();
    prism(&Profile {names:vec![],origin:q[0],normal:[0.,1.,0.],loops:vec![edges]},0.,10.).unwrap()
}

/// A block's lower half, its top bent along a ridge at the origin by `lean`; and the upper half that
/// fills it, its own ridge bowed along the flat half of the bend by `bow` at its middle.
fn halves(lean: f64,bow: f64) -> (Brep,Brep) {
    let drop = -10.*lean.tan();
    let lower = lifted(&[[-10.,-5.],[-10.,0.],[0.,0.],[10.,drop],[10.,-5.]]);
    let upper = lifted(&[[-10.,0.],[-10.,5.],[10.,5.],[10.,drop],[0.,0.]]);
    let ridge = upper.edge_ids().find(|&e| {
        let e = upper.edge(e);
        let EdgeCurve::Curve(c) = &e.curve else { return false };
        distance(c.point(0.5*(e.t[0]+e.t[1])),[0.,5.,0.]) < 1e-9
    }).unwrap();
    let ends = upper.edge(ridge).v.map(|v| upper.vertices()[v.index()].p);
    let middle = [-2.*bow,5.,0.];
    let bowed = Curve::BSpline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![ends[0],middle,ends[1]]).unwrap()));
    let mut ed = upper.edit();
    let v = ed.edges()[ridge.index()].v;
    ed.replace_edge(ridge,EdgeCurve::Curve(bowed),[0.,1.],v);
    ed.map_coedges(|_,_,_,c| if c.edge == ridge {
        if let Pcurve::Line {a,b} = c.pcurve { c.pcurve = Pcurve::Inverse {a,b}; }
    });
    (lower,ed.finish())
}

/// **The two are one edge as far as either stands off its two faces**, whatever that is along them: nine
/// tolerances along one face, at 5° under one off the other. (Compared along them, past eight, the
/// two were laid as two edges between the same two vertices, a sliver no wider than its faces are
/// known between them, and the faces' pieces did not close.)
#[test]
fn a_shared_ridge_of_a_shallow_bend_is_one_edge_where_its_faces_cannot_tell() {
    for deg in [5_f64,3.] { for by in [2.,7.,9.,11.,-9.] {
        let tol = tolerance(halves(deg.to_radians(),0.).0.size());
        let (lower,upper) = halves(deg.to_radians(),by*tol);
        lower.check(tol).unwrap();
        upper.check(tol).unwrap_or_else(|e| panic!("{deg}°, bowed {by}: {e}"));
        for (a,b) in [(&lower,&upper),(&upper,&lower)] {
            let whole = boolean(a,b,Op::Union,tol).unwrap_or_else(|e| panic!("{deg}°, bowed {by} tolerances: {e}"));
            whole.check(tol).unwrap_or_else(|e| panic!("{deg}°, bowed {by} tolerances: {e}"));
            assert!((volume(&whole)-2000.).abs() < 1e-4,"{deg}°, bowed {by}: {}",volume(&whole));
        }
    } }
}

/// The upper half again, its leaning face following its ridge, bowed `bow` over the lower half's leaning
/// face, and lifted off that by `up` in the middle of its far edge: a sheet from the one to the other.
/// Between the two halves is a gap open at the far end, narrowing to `bow sin lean` at the ridge.
fn parted(lean: f64,bow: f64,up: f64) -> (Brep,Brep) {
    let (lower,upper) = halves(lean,-bow);
    let drop = -10.*lean.tan();
    let quadratic = |p: [V;3]| Curve::BSpline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],p.to_vec()).unwrap()));
    let (near,far) = ([[0.;3],[2.*bow,5.,0.],[0.,10.,0.]],[[10.,0.,drop],[10.,5.,drop+2.*up],[10.,10.,drop]]);
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(Net::of(2,1,
        vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],(0..3).map(|k| vec![near[k],far[k]]).collect(),None)));
    let at = (0..upper.faces().len()).find(|&f| matches!(&upper.faces()[f].surface,Surface::Plane(p) if p.z[0].abs() > 1e-3 && p.z[0].abs() < 0.5)).unwrap();
    let rim = upper.edge_ids().find(|&e| {
        let v = upper.edge(e).v.map(|v| upper.vertices()[v.index()].p);
        v.iter().all(|p| distance(*p,far[0]) < 1e-9 || distance(*p,far[2]) < 1e-9)
    }).unwrap();
    let v = upper.edge(rim).v;
    let turned = distance(upper.vertices()[v[0].index()].p,far[2]) < 1e-9;
    let mut ed = upper.edit();
    ed.replace_edge(rim,EdgeCurve::Curve(quadratic(if turned { [far[2],far[1],far[0]] } else { far })),[0.,1.],v);
    // (each use's ends read again on the sheet, and the far edge's on the end it bounds)
    let faces: Vec<Face> = ed.faces().iter().enumerate().map(|(i,f)| {
        let mut f = f.clone();
        if i == at { f.surface = sheet.clone(); }
        for c in f.loops.iter_mut().flatten().filter(|c| i == at || c.edge == rim) {
            let e = &ed.edges()[c.edge.index()];
            let EdgeCurve::Curve(k) = &e.curve else { panic!() };
            let [a,b] = e.t.map(|t| f.surface.inverse(k.point(t)));
            c.pcurve = Pcurve::Inverse {a,b};
        }
        f
    }).collect();
    ed.replace_faces(faces);
    (lower,ed.finish())
}

/// **Two edges the faces can tell apart are not made one** (the other side of the rule): the upper half's
/// ridge stands off the lower half's leaning face by three and more tolerances, its own face lifted
/// away from there. United, the gap between is kept, both its edges with it, or refused by name, and
/// never closed over: what is built holds the block less the gap, `2/3 · 10 · 10 up / 2`.
#[test]
fn a_gap_its_faces_can_tell_is_not_closed_over() {
    let lean = 5_f64.to_radians();
    let tol = tolerance(halves(lean,0.).0.size());
    let up = 0.01;
    for off in [1.5,3.,5.,20.,1000.] {
        let bow = off*tol/lean.sin();
        let (lower,upper) = parted(lean,bow,up);
        upper.check(tol).unwrap_or_else(|e| panic!("{off} off: {e}"));
        let along = |b: &Brep| b.edges().iter().filter(|e| {
            let v = e.v.map(|v| b.vertices()[v.index()].p);
            v.iter().all(|p| p[0].abs() < 1e-3 && p[2].abs() < 1e-3) && distance(v[0],v[1]) > 1.
        }).count();
        match boolean(&lower,&upper,Op::Union,tol) {
            Err(e) => println!("{off} tolerances off: refused: {e}"),
            Ok(whole) => {
                whole.check(tol).unwrap();
                println!("{off} tolerances off: {} edges along the ridge, {} faces, {} short",along(&whole),whole.faces().len(),2000.-volume(&whole));
                assert!(along(&whole) >= 2,"{off} tolerances off, the gap closed over");
                assert!((2000.-volume(&whole)-100./3.*up).abs() < 1e-3,"{off}: {}",volume(&whole));
            }
        }
    }
}
