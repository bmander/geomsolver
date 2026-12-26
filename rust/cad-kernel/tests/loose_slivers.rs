//! **Two edges bounding one face are its two sides, however loosely each was written** (#993): a
//! file's face between tangent rounds is a lune of two edges between the same two vertices
//! (CADGenBench 246's, 0.26 mm long, its edges up to 0.0176 mm off their faces and nearer than that
//! to one another). Merged as pieces of one curve they left the lune's own two sides one edge, and
//! any cut of the body was refused, a tool that touched nothing too.
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve};
use std::sync::Arc;

/// How far the lune's edges stand off their faces at their middles, and from one another.
const OFF: f64 = 0.015;
const APART: f64 = 0.007;

/// A block 10 by 10 by 1 whose edge along `y = 0, z = 1` is a lune of two edges bowed from one
/// corner to the other: the top's stands `OFF` above it, and the front's half as far aside.
pub(crate) fn block_with_a_lune() -> Brep {
    let b = cad_kernel::block([0.;3],[10.,10.,1.]).unwrap();
    let at = |v: cad_kernel::VertexId| b.vertices()[v.index()].p;
    let e = (0..b.edges().len()).find(|&i| b.edges()[i].v.iter().all(|&v| at(v)[1] == 0. && at(v)[2] == 1.)).unwrap();
    let edge = b.edges()[e].clone();
    let (p,q) = (at(edge.v[0]),at(edge.v[1]));
    let bowed = |dy: f64,dz: f64| {
        let ts = [0.,0.25,0.5,0.75,1.];
        let pts = ts.map(|t| [p[0]+t*(q[0]-p[0]),4.*t*(1.-t)*dy,1.+4.*t*(1.-t)*dz]);
        EdgeCurve::Curve(Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap())))
    };
    let mut ed = b.clone().edit();
    ed.replace_edge(EdgeId::new(e),bowed(0.5*APART,OFF),[0.,1.],edge.v);
    let other = ed.edge(bowed(-0.5*APART,OFF),[0.,1.],edge.v);
    let mut lune = Vec::new();
    for (i,f) in b.faces().iter().enumerate() {
        let mut f = f.clone();
        for c in f.loops.iter_mut().flatten().filter(|c| c.edge.index() == e) {
            let ends = edge.v.map(|v| f.surface.inverse(at(v)));
            c.pcurve = Pcurve::Inverse {a:ends[0],b:ends[1]};
            if matches!(f.surface,Surface::Plane(g) if g.z[1].abs() > 0.5) { c.edge = other; }
            lune.push((c.edge,!c.reversed));
        }
        ed.set_face(cad_kernel::FaceId::new(i),f);
    }
    let r = 0.5f64.sqrt();
    let surface = Surface::Plane(Frame {o:[0.,0.,1.],x:[1.,0.,0.],y:[0.,r,r],z:[0.,-r,r]});
    let ends = [surface.inverse(p),surface.inverse(q)];
    let sides = lune.into_iter().map(|(edge,reversed)| Coedge {edge,reversed,pcurve:Pcurve::Inverse {a:ends[0],b:ends[1]}}).collect();
    ed.face(Face {surface,reversed:false,loops:vec![sides],name:"lune".into()});
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_body_with_a_loose_lune_is_cut_away_from_it() {
    let b = block_with_a_lune();
    let tol = tolerance(b.size());
    b.check(tol).unwrap();
    let loosest = b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
    assert!(loosest > APART,"{loosest}");
    // (a tool clear of the body, one of its far corner, and one biting its foot)
    for (lo,hi,cut) in [([20.;3],[21.;3],0.),([8.,8.,-1.],[11.,11.,2.],4.),([4.,4.,-1.],[6.,6.,0.5],2.)] {
        let c = boolean(&b,&cad_kernel::block(lo,hi).unwrap(),Op::Cut,tol).unwrap_or_else(|e| panic!("{lo:?}: {e}"));
        c.check(tol).unwrap();
        assert!((volume(&b)-volume(&c)-cut).abs() < 1e-9,"{lo:?}: {} taken, not {cut}",volume(&b)-volume(&c));
        assert_eq!(c.faces().iter().filter(|f| f.name.to_string() == "lune").count(),1);
    }
}
