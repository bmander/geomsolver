//! **The nearest point of an edge is the nearest of its stretch, not the whole curve's nearest held
//! to it** (contract/topology.md, `topo::nearest_on`; #699): half an ellipse, a spline a cut
//! shortened and a rail of a groove screwed round a rod, each against a walk along the edge.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{canal,disc,ellipsoid,prism,square,Profile,ProfileEdge};
use cad_kernel::geom::{Curve,V};
use cad_kernel::nurbs::BSpline;
use cad_kernel::query::Located;
use cad_kernel::topo::{Brep,EdgeCurve};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::distance;
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// Every edge of `b` on a curve `read` names, asked for its place nearest seeded points about the
/// solid, against the nearest of a walk along it: how many edges were asked, and at how many points
/// the whole curve's own nearest lay past the edge's ends with the edge's inside them.
fn walked(b: &Brep,read: impl Fn(&Curve) -> bool,points: usize) -> (usize,usize) {
    let at = Located::new(b,1e-6);
    let (lo,hi) = b.bounds();
    let mut rng = Rng::new(699);
    let (mut edges,mut inside) = (0,0);
    for (i,e) in b.edges().iter().enumerate() {
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        if !read(c) { continue }
        edges += 1;
        let [t0,t1] = e.t;
        let walk: Vec<V> = (0..=2000).map(|k| c.point(t0+(t1-t0)*k as f64/2000.)).collect();
        for _ in 0..points {
            let p: V = std::array::from_fn(|k| rng.uniform(1.5*lo[k]-0.5*hi[k],1.5*hi[k]-0.5*lo[k]));
            let (t,d) = at.nearest(i as u32,p);
            assert!(t >= t0 && t <= t1,"edge {i}: {t} off [{t0}, {t1}]");
            assert!((distance(p,c.point(t))-d).abs() <= 1e-12*(1.+d),"edge {i}: {t} is not {d} from {p:?}");
            let near = walk.iter().map(|&q| distance(p,q)).fold(f64::INFINITY,f64::min);
            assert!(d <= near+1e-8*(1.+near),"edge {i} ({}): {d} at {t}, and {near} along it, from {p:?}",c.kind());
            let past = c.inverse(p);
            let past = c.period().map_or(past,|per| past+((0.5*(t0+t1)-past)/per).round()*per);
            if (past < t0 || past > t1) && t > t0 && t < t1 { inside += 1 }
        }
    }
    (edges,inside)
}

/// The ellipsoid's seam is half an ellipse, from one end of its longer axis to the other: a point
/// 0.1 past the centre, nearest the half that is no edge, read an end of this one 6.0008 off, where
/// it passes at 3.1.
#[test]
fn half_an_ellipse_is_read_inside_its_ends() {
    let b = ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],[3.,4.,6.]).unwrap();
    let i = b.edges().iter().position(|e| matches!(&e.curve,EdgeCurve::Curve(Curve::Ellipse(..)))).unwrap();
    let e = &b.edges()[i];
    assert!((e.t[1]-e.t[0]-PI).abs() < 1e-12);
    let p = [-0.1,0.,0.];
    let (t,d) = Located::new(&b,1e-6).nearest(i as u32,p);
    assert!((d-3.1).abs() < 1e-12 && distance(e.point(t,b.vertices()),[3.,0.,0.]) < 1e-6,"{t} at {d}");
    let (edges,inside) = walked(&b,|c| matches!(c,Curve::Ellipse(..)),300);
    assert!(edges == 1 && inside > 5,"{edges} edges, {inside} feet inside");
}

/// A slab whose top is a wave, cut across: the spline it leaves runs on past the cut, and a point
/// nearest the part cut away has its foot on what is left.
#[test]
fn a_spline_cut_short_is_read_inside_its_ends() {
    let poles = vec![[0.,4.,0.],[3.,12.,0.],[6.,-4.,0.],[9.,12.,0.],[12.,-4.,0.],[15.,4.,0.]];
    let wave = BSpline::new(3,vec![0.,0.,0.,0.,1.,2.,3.,3.,3.,3.],poles).unwrap();
    let [a,z] = [wave.poles[0],wave.poles[5]];
    let line = |a,b| ProfileEdge::Line {a,b};
    let (l,r) = ([0.,-10.,0.],[15.,-10.,0.]);
    let slab = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],names:Vec::new(),
        loops:vec![vec![ProfileEdge::Spline(Arc::new(wave)),line(z,r),line(r,l),line(l,a)]]},0.,2.).unwrap();
    let kept = combined(&slab,&prism(&square([28.,0.,-1.],[0.,0.,1.],20.),0.,4.).unwrap(),Op::Cut,0.).unwrap();
    kept.check(1e-6).unwrap();
    let (edges,inside) = walked(&kept,|c| matches!(c,Curve::BSpline(_)),200);
    assert!(edges >= 2 && inside > 5,"{edges} edges, {inside} feet inside");
}

/// The groove a ball mills round a rod: its meetings with the rod and its rails.
#[test]
fn a_groove_screwed_round_a_rod_is_read_along_its_edges() {
    let up = [0.,0.,1.];
    let rod = prism(&disc([0.;3],up,5.),0.,8.).unwrap();
    let groove = canal([5.,0.,-2.],1.,[0.;3],up,1.5*TAU,12.,"groove").unwrap();
    let cut = combined(&rod,&groove,Op::Cut,0.).unwrap();
    cut.check(1e-6).unwrap();
    let (edges,inside) = walked(&cut,|c| !matches!(c,Curve::Line {..}),60);
    assert!(edges > 4 && inside > 5,"{edges} edges, {inside} feet inside");
}
