//! **Two edges of one body side by side between the same two vertices are two** (#993,
//! contract/booleans.md), though each stands no farther from the other than it was measured off its own
//! faces. Merged, a cut came out short of the body by the sliver between them, a tool that touched
//! nothing taking it too, and passed `Brep::check` (0.43.0 and 0.44.0; CADGenBench 242).
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve};
use std::collections::BTreeMap;
use std::sync::Arc;

pub(crate) type V = [f64;3];
fn sub(a: V,b: V) -> V { std::array::from_fn(|k| a[k]-b[k]) }
fn cross(a: V,b: V) -> V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }

/// The body of the faces `loops` go round, each its corners among `points` with the edge from each to
/// the next said by its number, a pair of corners having as many edges as numbers: straight, or as
/// `curves` give one from its lower corner to its higher. Each face lies on its corners' plane, or
/// on the surface `on` gives it.
pub(crate) fn body(points: &[V],loops: &[(&str,&[(usize,usize)])],curves: &[((usize,usize,usize),Curve)],on: &[(&str,Surface)]) -> Brep {
    let mut ed = Brep::editor();
    let vs: Vec<_> = points.iter().map(|&p| ed.vertex(p)).collect();
    let mut edges: BTreeMap<(usize,usize,usize),EdgeId> = BTreeMap::new();
    for (name,round) in loops {
        let ps: Vec<V> = round.iter().map(|r| points[r.0]).collect();
        let surface = on.iter().find(|o| o.0 == *name).map(|o| o.1.clone()).unwrap_or_else(|| {
            let mut n = [0.;3];
            for i in 0..ps.len() { let c = cross(ps[i],ps[(i+1)%ps.len()]); for k in 0..3 { n[k] += c[k] } }
            Surface::Plane(Frame::about(ps[0],n))
        });
        let uses = (0..round.len()).map(|i| {
            let ((a,copy),(z,_)) = (round[i],round[(i+1)%round.len()]);
            let key = (a.min(z),a.max(z),copy);
            let (p,q) = (points[key.0],points[key.1]);
            let edge = *edges.entry(key).or_insert_with(|| {
                let l = sub(q,p).iter().map(|x| x*x).sum::<f64>().sqrt();
                match curves.iter().find(|c| c.0 == key) {
                    Some((_,c)) => ed.edge(EdgeCurve::Curve(c.clone()),[0.,1.],[vs[key.0],vs[key.1]]),
                    None => ed.edge(EdgeCurve::Curve(Curve::Line {p,d:sub(q,p).map(|x| x/l)}),[0.,l],[vs[key.0],vs[key.1]]),
                }
            });
            Coedge {edge,reversed:a > z,pcurve:Pcurve::Inverse {a:surface.inverse(p),b:surface.inverse(q)}}
        }).collect();
        ed.face(Face {surface,reversed:false,loops:vec![uses],name:(*name).into()});
    }
    ed.measure_tolerances();
    ed.close_poles();
    ed.measure_tolerances();
    ed.finish()
}

/// The curve from `p` to `q` bowed by `by` at its middle.
pub(crate) fn bowed(p: V,q: V,by: V) -> Curve {
    let ts = [0.,0.25,0.5,0.75,1.];
    let pts = ts.map(|t| std::array::from_fn(|k| p[k]+t*(q[k]-p[k])+4.*t*(1.-t)*by[k]));
    Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()))
}

/// `b` cut by a tool clear of it, and split by each of `tools`: every part checks and the two add up.
pub(crate) fn cuts(what: &str,b: &Brep,tools: &[(V,V)]) { cuts_to(what,b,tools,10.*tolerance(b.size())) }

/// `cuts`, the two parts adding up to the body within `bar`.
pub(crate) fn cuts_to(what: &str,b: &Brep,tools: &[(V,V)],bar: f64) {
    let tol = tolerance(b.size());
    b.check(tol).unwrap_or_else(|e| panic!("{what}: {e}"));
    let part = |lo: V,hi: V,op| {
        let c = boolean(b,&cad_kernel::block(lo,hi).unwrap(),op,tol).unwrap_or_else(|e| panic!("{what} by {lo:?}, {op:?}: {e}"));
        c.check(tol).unwrap_or_else(|e| panic!("{what} by {lo:?}, {op:?}: {e}"));
        c
    };
    let clear = part([90.;3],[91.;3],Op::Cut);
    assert_eq!(clear.faces().len(),b.faces().len(),"{what}, a tool clear of it");
    assert!((volume(&clear)-volume(b)).abs() < 10.*tol,"{what}, a tool clear of it: {} of {}",volume(&clear),volume(b));
    for &(lo,hi) in tools {
        let (common,cut) = (volume(&part(lo,hi,Op::Common)),volume(&part(lo,hi,Op::Cut)));
        assert!((common+cut-volume(b)).abs() < bar,"{what} by {lo:?}: {common} and {cut} of {}",volume(b));
    }
}

#[test]
fn two_edges_of_a_body_side_by_side_are_two() {
    // two unit blocks touching along a line, each with its own edge there between the two vertices
    // they share, one bowed off its faces by no more than it was measured to stand off them: merged, the
    // cut is short of the sliver between
    let ring = [[0.,0.],[1.,0.],[1.,1.],[0.,1.],[2.,1.],[2.,2.],[1.,2.]];
    let points: Vec<V> = [0.,1.].iter().flat_map(|&z| ring.map(|p| [p[0],p[1],z])).collect();
    let blocks = [([0,1,2,3],0),([2,4,5,6],1)];
    let faces: Vec<(String,Vec<(usize,usize)>)> = blocks.iter().flat_map(|&(c,k)| {
        let on = move |i: usize| if c[i%4] == 2 { k } else { 0 };
        let mut f: Vec<(String,Vec<(usize,usize)>)> = (0..4).map(|i| {
            let (a,b) = (c[i],c[(i+1)%4]);
            (format!("side {k}{i}"),vec![(a,0),(b,on(i+1)),(b+7,0),(a+7,on(i))])
        }).collect();
        f.push((format!("foot {k}"),c.iter().rev().map(|&a| (a,0)).collect()));
        f.push((format!("head {k}"),c.iter().map(|&a| (a+7,0)).collect()));
        f
    }).collect();
    let loops: Vec<(&str,&[(usize,usize)])> = faces.iter().map(|f| (f.0.as_str(),&f.1[..])).collect();
    for (dx,dy) in [(0.2,0.),(1e-2,0.),(0.,1e-2),(1e-3,0.),(0.,3e-4)] {
        let b = body(&points,&loops,&[((2,9,1),bowed([1.,1.,0.],[1.,1.,1.],[dx,dy,0.]))],&[]);
        cuts(&format!("off by {dx}, {dy}"),&b,&[([-1.,-1.,-1.],[0.5,3.,2.]),([1.5,0.,-1.],[3.,3.,2.])]);
    }
}
