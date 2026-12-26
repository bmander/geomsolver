//! **Where a file's loose edges come together** (#993, contract/booleans.md): two edges of one body
//! side by side between the same two vertices, a face's side passing a vertex on its other side within
//! its own gap, and a side ending short of the point its face narrows to. Each refused the cut, or
//! built one short of the body, wherever the tool crossed the face (CADGenBench 207 and 242).
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve};
use std::collections::BTreeMap;
use std::sync::Arc;

type V = [f64;3];
fn sub(a: V,b: V) -> V { std::array::from_fn(|k| a[k]-b[k]) }
fn cross(a: V,b: V) -> V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }

/// The body of the faces `loops` go round, each its corners among `points` with the edge from each to
/// the next said by its number, a pair of corners having as many edges as numbers: straight, or as
/// `curves` give one from its lower corner to its higher. Each face lies on its corners' plane, or
/// on the surface `on` gives it.
fn body(points: &[V],loops: &[(&str,&[(usize,usize)])],curves: &[((usize,usize,usize),Curve)],on: &[(&str,Surface)]) -> Brep {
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
fn bowed(p: V,q: V,by: V) -> Curve {
    let ts = [0.,0.25,0.5,0.75,1.];
    let pts = ts.map(|t| std::array::from_fn(|k| p[k]+t*(q[k]-p[k])+4.*t*(1.-t)*by[k]));
    Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()))
}

/// `b` cut by a tool clear of it, and split by each of `tools`: every part checks and the two add up.
fn cuts(what: &str,b: &Brep,tools: &[(V,V)]) {
    let tol = tolerance(b.size());
    b.check(tol).unwrap_or_else(|e| panic!("{what}: {e}"));
    let part = |lo: V,hi: V,op| {
        let c = boolean(b,&cad_kernel::block(lo,hi).unwrap(),op,tol).unwrap_or_else(|e| panic!("{what} by {lo:?}, {op:?}: {e}"));
        c.check(tol).unwrap_or_else(|e| panic!("{what} by {lo:?}, {op:?}: {e}"));
        c
    };
    let clear = part([90.;3],[91.;3],Op::Cut);
    assert_eq!(clear.faces().len(),b.faces().len(),"{what}, a tool clear of it");
    for &(lo,hi) in tools {
        let (common,cut) = (volume(&part(lo,hi,Op::Common)),volume(&part(lo,hi,Op::Cut)));
        assert!((common+cut-volume(b)).abs() < 10.*tol,"{what} by {lo:?}: {common} and {cut} of {}",volume(b));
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
    for (dx,dy) in [(1e-2,0.),(0.,1e-2),(1e-3,0.),(0.,3e-4)] {
        let b = body(&points,&loops,&[((2,9,1),bowed([1.,1.,0.],[1.,1.,1.],[dx,dy,0.]))],&[]);
        cuts(&format!("off by {dx}, {dy}"),&b,&[([-1.,-1.,-1.],[0.5,3.,2.]),([1.5,0.,-1.],[3.,3.,2.])]);
    }
}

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

#[test]
fn a_side_ending_short_of_its_faces_point_is_joined_to_its_own_end_of_it() {
    // a leaf from its tip to its end 2 across, bowed up across itself, over a flat foot: one side ends
    // at the tip, the other `short` of it, and the tip's edge between them is walked before the second
    let points = [[0.;3],[10.,-1.,0.],[10.,1.,0.]];
    let net: Vec<V> = (0..6).flat_map(|i| (0..6).map(move |j| {
        let (x,t) = (2.*i as f64,j as f64/5.);
        [x,0.2*x*(t-0.5),0.1*x*t*(1.-t)]
    })).collect();
    let net = cad_kernel::nurbs::interpolate_net(&net,6,6,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let leaf = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(net));
    let ts: Vec<f64> = (0..=8).map(|k| k as f64/8.).collect();
    let across: Vec<V> = ts.iter().map(|&v| leaf.point([1.,v])).collect();
    let arch = Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&across,&ts,3).unwrap()));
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
