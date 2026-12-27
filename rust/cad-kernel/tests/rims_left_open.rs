//! **An edge a few tolerances long is not the long edge between its two vertices** (#993,
//! contract/booleans.md): a file may leave a rim open by a hair and close it with an edge that
//! long (CADGenBench 217's, 43 mm round and 1.6 nm open). The hair's middle is by the rim's end, and
//! read there alone the two were one edge used four times: every cut of the body was refused, a tool
//! that touched nothing too.
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,FaceId,Pcurve};
use std::f64::consts::{PI,TAU};

fn cylinder(o: [f64;3],r: f64,h: f64) -> Brep { cad_kernel::build::cone(o,[0.,0.,1.],r,r,h).unwrap() }

/// A cylinder of radius 5 and height 10 whose top rim stops `open` short of closing, a straight edge
/// from its end to its start: a spline, as a file writes it, nearest any point past its end at that end.
fn left_open(open: f64) -> Brep {
    let b = cylinder([0.;3],5.,10.);
    let e = (0..b.edges().len()).find(|&i| matches!(b.edges()[i].curve,EdgeCurve::Curve(Curve::Circle(f,_)) if f.o[2] == 10.)).unwrap();
    let edge = b.edges()[e].clone();
    let EdgeCurve::Curve(circle) = edge.curve.clone() else { unreachable!() };
    let t = [edge.t[0],edge.t[0]+TAU-open/5.];
    let (p,q) = (circle.point(t[0]),circle.point(t[1]));
    let mut ed = b.clone().edit();
    let end = ed.vertex(q);
    let ts: Vec<f64> = (0..=400).map(|k| t[0]+(t[1]-t[0])*k as f64/400.).collect();
    let pts: Vec<[f64;3]> = ts.iter().map(|&t| circle.point(t)).collect();
    let rim = Curve::BSpline(std::sync::Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()));
    ed.replace_edge(EdgeId::new(e),EdgeCurve::Curve(rim),t,[edge.v[0],end]);
    let d: [f64;3] = std::array::from_fn(|k| p[k]-q[k]);
    let l = d.iter().map(|x| x*x).sum::<f64>().sqrt();
    let stub = ed.edge(EdgeCurve::Curve(Curve::Line {p:q,d:d.map(|x| x/l)}),[0.,l],[end,edge.v[0]]);
    for (i,f) in b.faces().iter().enumerate() {
        let mut f = f.clone();
        for round in f.loops.iter_mut() {
            let Some(at) = round.iter().position(|c| c.edge.index() == e) else { continue };
            let reversed = round[at].reversed;
            let on = |p,near: [f64;2]| {
                let [u,v] = f.surface.inverse(p);
                // (the wall's parameter turns with the rim, a whole turn along it)
                [if matches!(f.surface,Surface::Cylinder(..)) { u+TAU*((near[0]-u)/TAU).round() } else { u },v]
            };
            let was = round[at].pcurve.clone();
            let (Pcurve::Inverse {a,b} | Pcurve::Line {a,b}) = was else { panic!("{was:?}") };
            let (a,b) = (on(p,a),b);
            let near = on(q,b);
            round[at].pcurve = Pcurve::Inverse {a,b:near};
            let piece = Coedge {edge:stub,reversed,pcurve:Pcurve::Inverse {a:near,b:on(p,b)}};
            round.insert(if reversed { at } else { at+1 },piece);
        }
        ed.set_face(FaceId::new(i),f);
    }
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_body_whose_rim_a_hair_closes_is_cut() {
    for open in [2.,10.,1e3] {
        let tol = tolerance(cylinder([0.;3],5.,10.).size());
        let b = left_open(open*tol);
        b.check(tol).unwrap();
        // (a tool clear of the body, one out of its foot, and one down its middle)
        for (o,r,h,cut) in [([20.,0.,0.],1.,1.,0.),([0.,0.,-1.],2.,3.,8.*PI),([0.,0.,-1.],1.,12.,10.*PI)] {
            let c = boolean(&b,&cylinder(o,r,h),Op::Cut,tol).unwrap_or_else(|e| panic!("{open} open, {o:?}: {e}"));
            c.check(tol).unwrap();
            assert!((volume(&b)-volume(&c)-cut).abs() < 1e-8,"{open} open, {o:?}: {} taken, not {cut}",volume(&b)-volume(&c));
        }
    }
}
