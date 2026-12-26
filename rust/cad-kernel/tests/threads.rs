//! **A thread cut by a plane through its axis** (#993, contract/booleans.md): the plane crosses each of
//! its edges twice a turn, at even steps along it, and an edge read at even places was taken to lie in
//! the plane where it ran as many turns, or as many from its end to a crossing (CADGenBench 238, cut in
//! its middle plane). It lies there where each of its pieces does (`Curve::places`).
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::nurbs::BSpline;
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
use std::f64::consts::{FRAC_1_SQRT_2,FRAC_PI_4,PI,TAU};
use std::sync::Arc;

/// The helix of radius 1 and pitch 1 from the angle `from`, `turns` round, as files write one: a rational
/// quadratic of a span to a quarter turn.
fn helix(turns: usize,from: f64) -> Curve {
    let n = 8*turns;
    let (mut poles,mut weights,mut knots) = (Vec::new(),Vec::new(),vec![0.;3]);
    for k in 0..=n {
        let (a,w) = (from+FRAC_PI_4*k as f64,if k%2 == 1 { FRAC_1_SQRT_2 } else { 1. });
        poles.push([a.cos()/w,a.sin()/w,k as f64/8.]);
        weights.push(w);
        if k%2 == 0 && k > 0 && k < n { knots.extend([k as f64/n as f64;2]); }
    }
    knots.extend([1.;3]);
    Curve::BSpline(Arc::new(BSpline::of(2,knots,poles,Some(weights),false)))
}

/// A cylinder of radius 1, `turns` high, its wall two strips that climb it `turns` times, one from the
/// angle `from` and the other from across it.
fn threaded(turns: usize,from: f64) -> Brep {
    let h = turns as f64;
    let (c,s) = (from.cos(),from.sin());
    let corner = |k: usize| { let x = if k%2 == 0 { 1. } else { -1. }; [x*c,x*s,if k < 2 { 0. } else { h }] };
    let about = |z: f64| Frame {o:[0.,0.,z],x:[c,s,0.],y:[-s,c,0.],z:[0.,0.,1.]};
    let mut ed = Brep::editor();
    let v = [0,1,2,3].map(|k| ed.vertex(corner(k)));
    let [foot,head] = [0,2].map(|k| [0,1].map(|i|
        ed.edge(EdgeCurve::Curve(Curve::Circle(about(corner(k)[2]),1.)),[PI*i as f64,PI*(i+1) as f64],[v[k+i],v[k+1-i]])));
    let sides = [0,1].map(|i| ed.edge(EdgeCurve::Curve(helix(turns,from+PI*i as f64)),[0.,1.],[v[i],v[2+i]]));
    let on = |edge,reversed,a: [f64;2],b: [f64;2]| Coedge {edge,reversed,pcurve:Pcurve::Inverse {a,b}};
    for i in 0..2 {
        let (a,t) = (PI*i as f64,TAU*h);
        ed.face(Face {surface:Surface::Cylinder(about(0.),1.),reversed:false,name:"strip".into(),loops:vec![vec![
            on(foot[i],false,[a,0.],[a+PI,0.]),on(sides[1-i],false,[a+PI,0.],[a+PI+t,h]),
            on(head[i],true,[a+t,h],[a+PI+t,h]),on(sides[i],true,[a,0.],[a+t,h])]]});
    }
    for (arcs,k) in [(foot,0),(head,2)] {
        let surface = Surface::Plane(about(corner(k)[2]));
        let (p,q) = (surface.inverse(corner(k)),surface.inverse(corner(k+1)));
        let round = if k == 0 { vec![on(arcs[1],true,q,p),on(arcs[0],true,p,q)] } else { vec![on(arcs[0],false,p,q),on(arcs[1],false,q,p)] };
        ed.face(Face {surface,reversed:k == 0,name:"end".into(),loops:vec![round]});
    }
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_thread_is_cut_through_its_axis_however_many_turns_it_has() {
    // from the plane, and off it
    for from in [0.,0.7] { for turns in [1,8,15,16,17,24,32,33,48,64] {
        let b = threaded(turns,from);
        let tol = tolerance(b.size());
        b.check(tol).unwrap();
        let h = turns as f64;
        let half = cad_kernel::block([-3.,-3.,-1.],[3.,0.,h+1.]).unwrap();
        for op in [Op::Common,Op::Cut] {
            let c = boolean(&b,&half,op,tol).unwrap_or_else(|e| panic!("{turns} turns from {from}, {op:?}: {e}"));
            c.check(tol).unwrap_or_else(|e| panic!("{turns} turns from {from}, {op:?}: {e}"));
            assert!((volume(&c)-0.5*PI*h).abs() < 1e-9*h,"{turns} turns from {from}, {op:?}: {}",volume(&c));
        }
    } }
}
