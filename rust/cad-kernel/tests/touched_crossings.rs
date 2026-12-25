//! **A branch the ridges read as a crossing that lies along a stretch two faces touch along is that
//! touch** (contract/booleans.md, `boolean`'s `traced_meeting_with`; brep-bench's benchy, its
//! gunwale's inner rim's canal read 1.8e-5 beside its contact on the well's wall at a sine under
//! 9e-5, and refused as a piece touching that wall "along no face of either"). A slab on a block,
//! its spline bottom along the block's top at its end edge, dipping a hair under it and crossing it
//! again shallowly, so that crossing is refused as shallow and the pair read from its ridges.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,face,sheet,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use std::sync::Arc;

/// The slab is over `x` in `[2, 8]` and `y` in `[3, 7]`, its top at 5 and its bottom the cubic
/// `z = 4 + K y'(y' − A1)(y' − A2)` in `y' = y − 3`: along the block's top at `y' = 0`, under it by
/// a billionth to `A1`, and crossing it at `A2` at a sine of 8e-3.
const K: f64 = 0.002;
const A1: f64 = 1e-5;
const A2: f64 = 2.;

/// The slab.
fn slab() -> Brep {
    let (x0,x1,y0,l) = (2.,8.,3.,4.);
    let (c1,c2,c3) = (K*l*A1*A2,-K*l*l*(A1+A2),K*l*l*l);
    let z = [4.,4.+c1/3.,4.+2.*c1/3.+c2/3.,4.+c1+c2+c3];
    let row = |x: f64| (0..4).map(|i| [x,y0+l*i as f64/3.,z[i]]).collect::<Vec<V>>();
    let knots = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    let plane = |pts: &[V],normal: V| Profile {names:vec![],origin:pts[0],normal,
        loops:vec![(0..pts.len()).map(|i| ProfileEdge::Line {a:pts[i],b:pts[(i+1)%pts.len()]}).collect()]};
    let side = |x: f64| {
        let c = BSpline::new(3,knots.clone(),row(x)).unwrap();
        let (p,q) = ([x,y0+l,z[3]],[x,y0,z[0]]);
        Profile {names:vec![],origin:q,normal:[1.,0.,0.],loops:vec![vec![ProfileEdge::Spline(Arc::new(c)),
            ProfileEdge::Line {a:p,b:[x,y0+l,5.]},ProfileEdge::Line {a:[x,y0+l,5.],b:[x,y0,5.]},ProfileEdge::Line {a:[x,y0,5.],b:q}]]}
    };
    let faces = vec![
        sheet(Net::of(1,3,vec![0.,0.,1.,1.],knots.clone(),vec![row(x0),row(x1)],None)).unwrap(),
        face(&side(x0)).unwrap(),face(&side(x1)).unwrap(),
        face(&plane(&[[x0,y0,z[0]],[x1,y0,z[0]],[x1,y0,5.],[x0,y0,5.]],[0.,-1.,0.])).unwrap(),
        face(&plane(&[[x0,y0+l,z[3]],[x0,y0+l,5.],[x1,y0+l,5.],[x1,y0+l,z[3]]],[0.,1.,0.])).unwrap(),
        face(&plane(&[[x0,y0,5.],[x1,y0,5.],[x1,y0+l,5.],[x0,y0+l,5.]],[0.,0.,1.])).unwrap(),
    ];
    sewn(&faces,tolerance(30.)).unwrap()
}

/// The slab on the block united: the block and what of the slab stands above it, `400 + 6 ∫ (1 −
/// max(0, f))` over `y'` in `[0, 4]`, `f` the bottom's height over the top — the meeting along the
/// stretch read from the ridges as the touch it is.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 150 s: the shallow crossing read from its ridges")]
fn a_crossing_read_along_a_touch_is_the_touch() {
    let out = combined(&block([0.,0.,0.],[10.,10.,4.]).unwrap(),&slab(),Op::Union,0.).unwrap();
    out.check(1e-8).unwrap();
    // ∫ f over [A2, 4] and over [0, A1], where it is above the top: f = K (y³ − (A1+A2) y² + A1 A2 y)
    let prim = |y: f64| K*(y.powi(4)/4.-(A1+A2)*y.powi(3)/3.+A1*A2*y*y/2.);
    let above = (prim(4.)-prim(A2))+(prim(A1)-prim(0.));
    let want = 400.+6.*(4.-above);
    assert!((volume(&out)-want).abs() <= 1e-9*want,"{} against {want}",volume(&out));
}

/// **A corner of a face past the line a cylinder leaves it along is one with what it cuts off the
/// cylinder there** (contract/booleans.md, `boolean`'s `twins`; brep-bench's benchy with its deck
/// raised half a millimetre, the round of its rail's rim lapping the one it runs on into). A block
/// whose top runs on into a quarter round of radius 1.5, and a wedge standing on that top whose foot
/// runs `w` past the line the round begins at: over the lap the foot stands up to `w²/3` off the
/// round, well over the tolerance to a millionth of it, and either way about the two united are
/// their volumes together.
#[test]
fn a_foot_lapping_the_line_a_round_leaves_it_along_stands_on_the_round() {
    use cad_kernel::build::prism;
    use std::f64::consts::PI;
    let r = 1.5;
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let side = Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![
        line([-r,0.,-10.],[10.,0.,-10.]),line([10.,0.,-10.],[10.,0.,0.]),line([10.,0.,0.],[0.,0.,0.]),
        ProfileEdge::Arc {frame:Frame::new([0.,0.,-r],[0.,-1.,0.],[1.,0.,0.]),r,span:Some([PI/2.,PI])},
        line([-r,0.,-r],[-r,0.,-10.])]]};
    let base = prism(&side,-10.,0.).unwrap();
    for w in [1e-2,3e-3,1e-3,8e-4,6e-4,5e-4,4e-4,3e-4,2e-4,1e-4,1e-5] {
        let foot = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![
            line([-w,4.,0.],[4.,4.-w,0.]),line([4.,4.-w,0.],[4.,6.,0.]),line([4.,6.,0.],[-w,4.,0.])]]};
        let wedge = prism(&foot,0.,2.).unwrap();
        let want = volume(&base)+volume(&wedge);
        for (a,b) in [(&base,&wedge),(&wedge,&base)] {
            let out = combined(a,b,Op::Union,0.).unwrap_or_else(|e| panic!("{w}: {e}"));
            out.check(1e-7).unwrap();
            assert!((volume(&out)-want).abs() <= 1e-9*want,"{w}: {} against {want}",volume(&out));
        }
    }
}
