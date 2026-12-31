//! **The two pieces of a round that runs from one face onto a spline one beside it** (#1872): a rib
//! over a drum and the fillet joining a nose to it, its foot rolled along the drum and on along the
//! fillet. Each piece is cut at the section where one gives way to the other, so the seam's arc lies
//! on both rounds to their fits: within a tolerance of the other's nearly everywhere, and one to four
//! off it over a hundredth of its length.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,kept,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;

fn drum(axis: V,r: f64,from: f64,to: f64) -> Brep {
    let edge = ProfileEdge::Arc {frame:Frame::new([0.;3],axis,[0.,0.,-1.]),r,span:None};
    prism(&Profile {origin:[0.;3],normal:axis,loops:vec![vec![edge]],names:vec![]},from,to).unwrap()
}

/// **The two pieces are united at every radius, whichever is cut from the other's body**: the ball
/// rolled along the drum alone on one side of the section and along the whole crease on the other,
/// and the other way about. What is united is the two and no more: a closed solid, its volume
/// theirs, the two caps gone from its faces. Refused at each radius, one way or both: "its search read
/// more boxes than any search may".
#[test]
fn a_foot_running_from_a_drum_onto_a_fillet_is_one_piece() {
    let round = |solid: &Brep,at: V,r: f64| roll(solid,at,r,tolerance(solid.size())).unwrap().piece;
    let big = drum([0.,1.,0.],60.,-50.,50.);
    let two = combined(&big,&drum([1.,0.,0.],30.,0.,120.),Op::Union,0.).unwrap();
    let body = combined(&two,&round(&two,[2700_f64.sqrt(),0.,30.],6.),Op::Union,0.).unwrap();
    let rib = block([40.,-4.,10.],[110.,4.,55.]).unwrap();
    let [on,over] = [&big,&body].map(|b| combined(b,&rib,Op::Union,0.).unwrap());
    // the section where the drum gives way to the fillet: the plane through the drum's axis
    let x = 50.41972590628487_f64;
    let n = [(3600.-x*x).sqrt()/60.,0.,-x/60.];
    let at = [(3600.-37_f64*37.).sqrt(),-4.,37.];
    for r in [1.,2.,3.5] {
        let pieces = [&on,&over].map(|b| round(b,at,r));
        for way in [n.map(|a| -a),n] {
            let (a,b) = (kept(&pieces[0],[0.;3],way,0.).unwrap(),kept(&pieces[1],[0.;3],way.map(|a| -a),0.).unwrap());
            let one = combined(&a,&b,Op::Union,0.).unwrap_or_else(|e| panic!("{r}, {way:?}: {e:?}"));
            one.check(1e-7).unwrap();
            let (got,want) = (volume(&one),volume(&a)+volume(&b));
            assert!((got-want).abs() < 1e-7*want,"{r}, {way:?}: {got} for {want}");
            assert_eq!(one.faces().len(),if way == n { 8 } else { 10 },"{r}, {way:?}");
        }
    }
}
