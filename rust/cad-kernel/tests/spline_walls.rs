//! A rolled round whose contact lies on a spline wall, united with a solid cut by that wall
//! (#1154 item 5a): the wall is one surface however the other operand writes it.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline};
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::sync::Arc;

/// The wall's curve: a cubic of two spans that swings either side of its chord.
fn wall() -> BSpline {
    BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[0.,0.,0.],[5.,1.5,0.],[10.,-1.,0.],[15.,1.,0.],[20.,0.,0.]]).unwrap()
}

fn named(mut s: Brep) -> Brep { s.rename_faces(|i,n| *n = format!("face {i}").into()); s }

fn upright(loop_: Vec<ProfileEdge>,hi: f64) -> Brep {
    named(prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![loop_],names:vec![]},0.,hi).unwrap())
}

/// The rail: the band between the wall and its copy 3 above it, 5 high, its rim on the wall rounded 1.
fn rail() -> Brep {
    let a = wall();
    let b = BSpline::new(3,a.knots.clone(),a.poles.iter().rev().map(|p| [p[0],p[1]+3.,0.]).collect()).unwrap();
    let rail = upright(vec![ProfileEdge::Spline(Arc::new(a)),ProfileEdge::Line {a:[20.,0.,0.],b:[20.,3.,0.]},
        ProfileEdge::Spline(Arc::new(b)),ProfileEdge::Line {a:[0.,3.,0.],b:[0.,0.,0.]}],5.);
    let p = wall().point(0.37);
    let round = cad_kernel::fillet::roll(&rail,[p[0],p[1],5.],1.,tolerance(rail.size())).unwrap();
    combined(&rail,&round.piece,Op::Cut,0.).unwrap()
}

/// The hull under the wall, 4.5 high, so the round's contact at 4 lies on its face: drawn on the
/// wall's curve as it is, or with a knot put in at 0.3.
fn hull(knot: bool) -> Brep {
    let a = if knot { wall().with_knot(0.3) } else { wall() };
    upright(vec![ProfileEdge::Spline(Arc::new(a)),ProfileEdge::Line {a:[20.,0.,0.],b:[20.,-8.,0.]},
        ProfileEdge::Line {a:[20.,-8.,0.],b:[0.,-8.,0.]},ProfileEdge::Line {a:[0.,-8.,0.],b:[0.,0.,0.]}],4.5)
}

/// The hull cut from a block by a sheet: the wall's curve run on 5 past its ends, swept straight
/// up as a net of one span.
fn hull_by_sheet() -> Brep {
    let a = wall().run_on(5.);
    let net = Net::of(3,1,a.knots.clone(),vec![0.,0.,1.,1.],
        a.poles.iter().map(|p| vec![[p[0],p[1],-1.],[p[0],p[1],6.]]).collect(),None);
    let block = cad_kernel::block([-2.,-8.,0.],[22.,6.,4.5]).unwrap();
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(net).unwrap(),tolerance(block.size())).unwrap();
    named(cells.into_iter().find(|c| c.bounds().0[1] < -7.).unwrap())
}

#[test]
fn a_round_on_a_spline_wall_unites_with_a_solid_cut_by_that_wall() {
    let rail = rail();
    // the rail is the band less the round's (1 − π/4) section along the rim
    let band = 60.*5.;
    let taken = band-volume(&rail);
    assert!(taken > (1.-std::f64::consts::FRAC_PI_4)*20. && taken < (1.-std::f64::consts::FRAC_PI_4)*21.,
        "the round takes {taken}");
    for (what,hull) in [("the wall's extrusion",hull(false)),("its curve with a knot put in",hull(true)),
        ("a sheet swept up the wall",hull_by_sheet())] {
        let u = combined(&rail,&hull,Op::Union,0.).unwrap_or_else(|e| panic!("{what}: {e}"));
        let (got,want) = (volume(&u),volume(&rail)+volume(&hull));
        assert!((got-want).abs() <= 1e-9*want,"{what}: the union's volume {got}, the two's {want}");
    }
}
