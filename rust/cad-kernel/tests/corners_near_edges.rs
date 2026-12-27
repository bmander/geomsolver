//! **An operand's own corner cuts its own edge only where it stands on it, however loosely a file
//! measured it** (#993, contract/booleans.md): the operand has the one off the other. CADGenBench
//! 242's corner of two slivers, measured 1.8e-5 off, stood nearer than that to a rim passing it: any
//! cut split the rim there, the body then touched itself along a line and its file was refused.
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve,EdgeId};
use std::sync::Arc;

/// How far the notch's foot stands off the edge under it, and how far its own edge strays.
const CLEAR: f64 = 0.007;
const OFF: f64 = 0.015;

/// A plate 10 by 5 by 1 notched from its far side to `CLEAR` of its near one, the edge at the notch's
/// foot bowed `OFF` off its faces.
fn notched() -> Brep {
    let outline = [[0.,0.],[10.,0.],[10.,5.],[5.5,5.],[5.,CLEAR],[4.5,5.],[0.,5.]];
    let n = outline.len();
    let points: Vec<[f64;3]> = [0.,1.].iter().flat_map(|&z| outline.map(|[x,y]| [x,y,z])).collect();
    let mut loops: Vec<Vec<(usize,usize)>> = vec![(0..n).rev().map(|i| (i,0)).collect(),(n..2*n).map(|i| (i,0)).collect()];
    for i in 0..n { let j = (i+1)%n; loops.push([i,j,j+n,i+n].map(|v| (v,0)).to_vec()); }
    let loops: Vec<(&str,&[(usize,usize)])> = loops.iter().map(|l| ("",&l[..])).collect();
    let b = crate::side_by_side::body(&points,&loops,&[],&[]);
    let foot = |v: cad_kernel::VertexId| b.vertices()[v.index()].p[1] == CLEAR;
    let e = (0..b.edges().len()).find(|&i| b.edges()[i].v.iter().all(|&v| foot(v))).unwrap();
    let [p,q] = b.edges()[e].v.map(|v| b.vertices()[v.index()].p);
    let ts = [0.,0.25,0.5,0.75,1.];
    let pts = ts.map(|t| [p[0]+4.*t*(1.-t)*OFF,p[1],p[2]+t*(q[2]-p[2])]);
    let mut ed = b.clone().edit();
    ed.replace_edge(EdgeId::new(e),EdgeCurve::Curve(Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()))),[0.,1.],b.edges()[e].v);
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_loose_corner_leaves_its_own_bodys_edge_whole() {
    let b = notched();
    let tol = tolerance(b.size());
    b.check(tol).unwrap();
    let loosest = b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
    assert!(loosest > CLEAR && CLEAR > 100.*tol,"{loosest}");
    // (a tool clear of the plate, and one of its far corner, which adds six edges to them)
    for (lo,hi,cut,more) in [([20.;3],[21.;3],0.,0),([9.,4.,-1.],[11.,6.,2.],1.,6)] {
        let c = boolean(&b,&cad_kernel::block(lo,hi).unwrap(),Op::Cut,tol).unwrap_or_else(|e| panic!("{lo:?}: {e}"));
        c.check(tol).unwrap();
        assert!((volume(&b)-volume(&c)-cut).abs() < 1e-9,"{lo:?}: {} taken, not {cut}",volume(&b)-volume(&c));
        assert_eq!(c.edges().len(),b.edges().len()+more,"{lo:?}: an edge was split");
        assert!(c.pinches().is_empty() && c.self_touching(1e-9).is_empty());
    }
}
