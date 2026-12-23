//! A face family's wall over a line or a whole spline is written on its own net: the
//! edge's knots and poles along `u`, each piece's quintic in Bernstein form along `s` — exact,
//! where a net fitted across a spline rail's knots stood 3e-6 mm off a hull lofted through its
//! waterlines.
use cad_kernel::family::{Run,Sheet,Stations,NODES};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::step::family_net;
use cad_kernel::util::space::distance;
use cad_kernel::SurfaceDefinition;
use std::sync::Arc;

/// The edge's knots: a cubic of two spans.
const UKNOTS: [f64;9] = [0.,0.,0.,0.,0.4,1.,1.,1.,1.];

/// A tensor-product net of five poles along the edge and five along `s`, a cubic each way with an
/// interior knot along `s` at 0.6: each pole of the edge runs along `s` on a rail of its own.
fn rails() -> Vec<BSpline> {
    (0..5).map(|i| {
        let x = 5.*i as f64;
        let poles = (0..5).map(|j| {
            let z = 3.*j as f64;
            [x+0.4*(i*j) as f64-z*0.2,(1.5*i as f64).sin()*2.+0.3*j as f64*(i%2) as f64,z]
        }).collect();
        BSpline::new(3,vec![0.,0.,0.,0.,0.6,1.,1.,1.,1.],poles).unwrap()
    }).collect()
}

/// The tensor product's point at `(u, s)`: the edge's cubic on the rails' points at `s`.
fn product(u: f64,s: f64,reversed: bool) -> [f64;3] {
    let poles = rails().iter().map(|r| r.point(s)).collect();
    let t = if reversed { 1.-u } else { u };
    BSpline::new(3,UKNOTS.to_vec(),poles).unwrap().point(t)
}

/// The wall over `spans`, its edge walked from its first pole to its last or the other way round:
/// its numbers at each piece's nodes are the rails' points there, then the span of the edge's
/// parameter.
fn wall(spans: &[[f64;2]],reversed: bool) -> Sheet {
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let nodes = at.iter().flatten().map(|&s| {
        let mut n: Vec<f64> = rails().iter().flat_map(|r| r.point(s)).collect();
        n.extend(if reversed { [1.,0.] } else { [0.,1.] });
        n
    }).collect();
    let run = Run::Spline {degree:3,knots:UKNOTS.to_vec(),weights:None};
    Sheet::new(run,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap()
}

/// How far the net stands from `want` on a grid of 41 × 41, and the net's size.
fn miss(net: &Net,want: &dyn Fn(f64,f64) -> [f64;3]) -> (f64,f64) {
    let size = net.poles.iter().flatten().map(|&p| distance(p,net.poles[0][0])).fold(0.,f64::max);
    let mut most = 0f64;
    for a in 0..=40 {
        for b in 0..=40 {
            let (u,s) = (a as f64/40.,b as f64/40.);
            most = most.max(distance(net.point(u,s),want(u,s)));
        }
    }
    (most,size)
}

/// Pieces that break where the rails do are the rails' own polynomials, so the net written on the
/// wall's own knots and poles is the tensor product itself: written with no fit, along `u` the
/// edge's knots, along `s` quintic pieces.
#[test]
fn a_wall_over_spline_rails_is_written_as_their_tensor_product() {
    for reversed in [false,true] {
        let w = wall(&[[0.,0.3],[0.3,0.6],[0.6,1.]],reversed);
        let (net,fit) = family_net(&w).unwrap();
        assert_eq!(fit,0.,"a spline wall's net is its own");
        assert_eq!((net.du,net.dv,net.poles.len(),net.poles[0].len()),(3,5,5,16),"the edge's five poles, three quintic pieces");
        let knots: Vec<f64> = if reversed { UKNOTS.iter().rev().map(|k| 1.-k).collect() } else { UKNOTS.to_vec() };
        assert_eq!(net.uknots,knots,"along the edge, its own knots in the way it is walked");
        let (most,size) = miss(&net,&|u,s| product(u,s,reversed));
        assert!(most <= 1e-13*size,"the net stands {most:e} off the tensor product (reversed: {reversed})");
        let (own,_) = miss(&net,&|u,s| w.d1([u,s]).0);
        assert!(own <= 1e-13*size,"the net stands {own:e} off the wall");
    }
}

/// A piece across a rail's knot is no longer the rails' polynomial, but the net is still the wall
/// the kernel reads, exactly: what is written is what was built.
#[test]
fn a_wall_is_written_as_it_is_read_wherever_its_pieces_break() {
    let w = wall(&[[0.,0.5],[0.5,1.]],false);
    let (net,fit) = family_net(&w).unwrap();
    assert_eq!(fit,0.);
    let (own,size) = miss(&net,&|u,s| w.d1([u,s]).0);
    assert!(own <= 1e-13*size,"the net stands {own:e} off the wall");
}

/// A line's wall is a net of two rows along `u`, each end's path along `s`.
#[test]
fn a_line_wall_is_written_on_its_ends() {
    let spans = [[0.,0.6],[0.6,1.]];
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let r = rails();
    let nodes = at.iter().flatten().map(|&s| [r[0].point(s),r[4].point(s)].concat()).collect();
    let w = Sheet::new(Run::Line,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap();
    let (net,fit) = family_net(&w).unwrap();
    assert_eq!((fit,net.du,net.poles.len()),(0.,1,2));
    let (most,size) = miss(&net,&|u,s| {
        let (a,b) = (r[0].point(s),r[4].point(s));
        std::array::from_fn(|k| a[k]+u*(b[k]-a[k]))
    });
    assert!(most <= 1e-13*size,"the net stands {most:e} off the ruled wall");
}
