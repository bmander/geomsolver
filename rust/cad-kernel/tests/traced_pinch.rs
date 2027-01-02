//! What a face is measured as along a traced edge whose image on it turns where the edge itself does
//! not (`props::along_trace`).
use cad_kernel::build;
use cad_kernel::geom::{Curve,Frame,Surface,Traced};
use cad_kernel::nurbs::Net;
use cad_kernel::props;
use cad_kernel::topo::{Brep,EdgeCurve,EdgeId,FaceId,Pcurve};
use std::sync::Arc;

type V = [f64;3];

/// How nearly the sheet is pinched at its end `x = 1`, and how fast it opens away from it.
const PINCH: f64 = 0.004;
const OPENS: f64 = 0.4;

/// `∂y/∂v` at the sheet's middle, `v = 0`.
fn opening(x: f64) -> f64 { PINCH+OPENS*(1.-x) }

/// A flat sheet `(u, v³ + k(u)·v, 0)`, `v` from -1 to 1, ruled along `u`, `k` the opening: where that is
/// small its columns crowd at the middle, and a curve crossing them evenly in space runs through most of
/// its change of `v` there.
fn pinched() -> Net {
    let row = |x: f64| { let k = opening(x); vec![[x,-1.-k,0.],[x,1.-k/3.,0.],[x,-1.+k/3.,0.],[x,1.+k,0.]] };
    Net::of(1,3,vec![0.,0.,1.,1.],vec![-1.,-1.,-1.,-1.,1.,1.,1.,1.],vec![row(0.),row(1.)],None)
}

/// The sheet cut along the straight line between its two long edges at `x[0]` and `x[1]`, the line its
/// meeting with an upright plane traced through `chords` even stretches; and its area, a quadrilateral's.
fn cut(x: [f64;2],chords: usize) -> (Brep,f64) {
    let at = |x: f64,v: f64| -> V { [x,v*(1.+opening(x)),0.] };
    let (p,q) = (at(x[0],-1.),at(x[1],1.));
    let run: V = std::array::from_fn(|k| q[k]-p[k]);
    let along = run.map(|c| c/run[0].hypot(run[1]));
    let upright = Surface::Plane(Frame {o:p,x:along,y:[0.,0.,1.],z:[along[1],-along[0],0.]});
    let points: Vec<V> = (0..=chords).map(|i| std::array::from_fn(|k| p[k]+run[k]*i as f64/chords as f64)).collect();
    let b = build::sheet(pinched()).unwrap();
    let traced = Traced::new(b.faces()[0].surface.clone(),upright,points,false);
    let mut face = b.faces()[0].clone();
    // the loop runs v = -1 out, x = 1 up, v = 1 back, x = 0 down: the long edges end where the line does
    face.loops[0][0].pcurve = Pcurve::Line {a:[0.,-1.],b:[x[0],-1.]};
    face.loops[0][1].pcurve = Pcurve::Inverse {a:[x[0],-1.],b:[x[1],1.]};
    face.loops[0][2].pcurve = Pcurve::Line {a:[0.,1.],b:[x[1],1.]};
    let line = |a: V,b: V| Curve::BSpline(Arc::new(cad_kernel::nurbs::BSpline::of(1,vec![0.,0.,1.,1.],vec![a,b],None,false)));
    let ids: Vec<_> = b.edges().iter().map(|e| e.v).collect();
    let mut ed = b.edit();
    let (low,high) = (ed.vertex(p),ed.vertex(q));
    ed.replace_edge(EdgeId(0),EdgeCurve::Curve(line(at(0.,-1.),p)),[0.,1.],[ids[0][0],low]);
    ed.replace_edge(EdgeId(1),EdgeCurve::Curve(Curve::Traced(Arc::new(traced))),[0.,chords as f64],[low,high]);
    ed.replace_edge(EdgeId(2),EdgeCurve::Curve(line(at(0.,1.),q)),[0.,1.],[ids[2][0],high]);
    ed.set_face(FaceId(0),face);
    let corners = [at(0.,-1.),p,q,at(0.,1.)];
    let area = 0.5*(0..4).map(|i| { let (a,b) = (corners[i],corners[(i+1)%4]); a[0]*b[1]-b[0]*a[1] }).sum::<f64>();
    (ed.finish(),area)
}

/// **A traced edge is measured by what its image on the face does, however few points it was traced
/// through** (#1864). Eleven tooth spaces of a hypoid pinion, one cut turned, were read as three kinds,
/// 1.1 mm³ of 3575 apart: each cut's sheet all but folds beside the flank's root, an edge crossing it
/// there turns sharply on the sheet between two points it was traced through, and one rule a stretch
/// read the face 0.21 of 101 mm² off. Here a line across a pinched flat sheet, whose area is a
/// quadrilateral's: one rule a stretch reads it up to 6e-2 of itself off.
#[test]
fn a_traced_edge_over_a_pinch_is_measured_by_its_turn_on_the_face() {
    for x in [[0.99,0.99],[0.995,0.985],[0.9,0.98]] {
        for chords in [3,8,17,64] {
            let (b,want) = cut(x,chords);
            let read = props::area(&b,&b.faces()[0]);
            assert!((read/want-1.).abs() <= 1e-9,"{x:?} over {chords} chords: {read}, a quadrilateral of {want}");
        }
    }
}

/// **A traced edge is read only as near as a face's area is asked** (`props::area_to`): a face cut at a
/// loose edge has its pieces added up against it, each to a thousandth of what their outlines may differ
/// by, and a traced edge beside them was halved on to a measure's last digits for it: two rounds of a
/// boat's rims put on in 15 s for 2, and the same boat made. What is asked for is had, and no more read.
#[test]
fn a_traced_edge_is_read_no_nearer_than_an_area_is_asked() {
    let mut sooner = 0;
    for x in [[0.99,0.99],[0.995,0.985],[0.9,0.98]] {
        for chords in [3,8,17,64] {
            let (b,want) = cut(x,chords);
            let (f,whole) = (&b.faces()[0],props::area(&b,&b.faces()[0]));
            for near in [1e-8,1e-7,1e-6] {
                let read = props::area_to(&b,f,near*want);
                assert!((read-want).abs() <= near*want,"{x:?} over {chords} chords: {read} to {near:e}, a quadrilateral of {want}");
                sooner += usize::from(read != whole);
            }
        }
    }
    assert!(sooner > 0,"every area read as a measure is, however near it was asked");
}
