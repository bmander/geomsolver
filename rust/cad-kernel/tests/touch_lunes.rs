//! **Two surfaces touching along an edge and crossing beside it past a lune cross of their own**
//! (contract/intersection.md, `meeting::parted`): a slab on a block, its spline floor along the
//! block's top at its near edge, tangent to it there, dipping under it and crossing it a
//! millimetre or two in at a sine under a hundredth, so the crossing is refused as shallow and read
//! past from the ridges. The lune between is five to fifty tolerances deep: no point of the
//! crossing is the touch, and no vertex of the touch is on the crossing.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,face,sheet,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use std::sync::Arc;

/// The slab over `x` in `[2, 8]` and `y` in `[3, 3.02]`, its top at 4.5 and its floor the cubic
/// `z = 4 + k y'²(y' − a)` in `y' = y − 3`: tangent to the block's top along `y' = 0`, under it
/// to `a` and over it beyond.
fn slab(k: f64,a: f64) -> Brep {
    let (x0,x1,y0,l,top) = (2.,8.,3.,0.02,4.5);
    let (c2,c3) = (-k*l*l*a,k*l*l*l);
    let z = [4.,4.,4.+c2/3.,4.+c2+c3];
    let row = |x: f64| (0..4).map(|i| [x,y0+l*i as f64/3.,z[i]]).collect::<Vec<V>>();
    let knots = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    let plane = |pts: &[V],normal: V| Profile {names:vec![],origin:pts[0],normal,
        loops:vec![(0..pts.len()).map(|i| ProfileEdge::Line {a:pts[i],b:pts[(i+1)%pts.len()]}).collect()]};
    let side = |x: f64| {
        let c = BSpline::new(3,knots.clone(),row(x)).unwrap();
        let (p,q) = ([x,y0+l,z[3]],[x,y0,z[0]]);
        Profile {names:vec![],origin:q,normal:[1.,0.,0.],loops:vec![vec![ProfileEdge::Spline(Arc::new(c)),
            ProfileEdge::Line {a:p,b:[x,y0+l,top]},ProfileEdge::Line {a:[x,y0+l,top],b:[x,y0,top]},ProfileEdge::Line {a:[x,y0,top],b:q}]]}
    };
    let faces = vec![
        sheet(Net::of(1,3,vec![0.,0.,1.,1.],knots.clone(),vec![row(x0),row(x1)],None)).unwrap(),
        face(&side(x0)).unwrap(),face(&side(x1)).unwrap(),
        face(&plane(&[[x0,y0,z[0]],[x1,y0,z[0]],[x1,y0,top],[x0,y0,top]],[0.,-1.,0.])).unwrap(),
        face(&plane(&[[x0,y0+l,z[3]],[x0,y0+l,top],[x1,y0+l,top],[x1,y0+l,z[3]]],[0.,1.,0.])).unwrap(),
        face(&plane(&[[x0,y0,top],[x1,y0,top],[x1,y0+l,top],[x0,y0+l,top]],[0.,0.,1.])).unwrap(),
    ];
    sewn(&faces,tolerance(30.)).unwrap()
}

/// United and cut, each in closed form: the slab is `6 ∫ (0.5 − k y'²(y' − a))` over `[0, l]`,
/// and what of it lies in the block, the lune, `6 k a⁴ / 12`. A lune 1.5e-6 deep and a millimetre
/// wide (the touch's end vertices were taken onto the crossing at the touch's sine), 1.2e-6 deep
/// and two wide, 4e-6 deep and three wide (the crossing's seeds were the touch, and the ridge's
/// search beside the floor's side read the side's nought until it gave up, at every one of the
/// ridge's 1537 points, for 13 s).
#[test]
fn a_crossing_beside_a_touch_past_a_lune_is_its_own() {
    let a_ = block([0.,0.,0.],[10.,10.,4.]).unwrap();
    for (k,a) in [(1e4,1e-3),(1e3,2e-3),(1e3,3e-3)] {
        let l: f64 = 0.02;
        let slab_v = 6.*(0.5*l-k*(l.powi(4)/4.-a*l.powi(3)/3.));
        let lune = 6.*k*a.powi(4)/12.;
        let b = slab(k,a);
        for (op,want) in [(Op::Union,400.+slab_v-lune),(Op::Cut,400.-lune)] {
            let out = combined(&a_,&b,op,0.).unwrap_or_else(|e| panic!("k {k} a {a} {op:?}: {e}"));
            out.check(1e-8).unwrap();
            assert!((volume(&out)-want).abs() <= 1e-9,"k {k} a {a} {op:?}: {} against {want}",volume(&out));
        }
    }
}
