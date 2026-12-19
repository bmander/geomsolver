//! **A gap read twice differs by its feet's rounding** (contract/topology.md, `Brep::check`): an
//! edge's tolerance is its gap to each face as measured (`standing`, each foot on a sheet sought
//! from the one before), and `check` reads the gap again from the line between the pcurve's ends;
//! a foot on a sheet sought from other seeds lands elsewhere by its rounding. Benchy's well floor's
//! ring, a section arc's gap to the canal measured 2.6455313802e-6 and read again 7e-16 more, was
//! refused. Held on bodies whose edges lie on sheets off them by their fits: each, its tolerances
//! measured afresh, checks at no tolerance of its own. (These bodies' readings agree to the bit
//! without the allowance too: benchy's disagreement is not reproduced here.)
use crate::creased_sheets::wall;
use crate::lip_overruns::{bossed,HALF,R};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::fillet::roll;
use cad_kernel::geom::tolerance;
use cad_kernel::topo::Brep;

fn measured(b: Brep) -> Brep {
    let mut ed = b.edit();
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_body_checks_against_its_own_measured_tolerances() {
    // a block's edge rounded, its ball rolling against a boss's lip: the canal fitted
    let body = bossed();
    let tol = tolerance(body.size());
    let round = roll(&body,[0.,HALF-1.,0.],R,tol).unwrap();
    let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
    // a block split by a wall creased where its pole row is given again: its edges traced
    let block = cad_kernel::block([0.5,-8.,-0.5],[22.,8.,5.5]).unwrap();
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(wall(true)).unwrap(),tolerance(block.size())).unwrap();
    for (what,b) in [("the rounded block",rounded)].into_iter().chain(cells.into_iter().map(|c| ("a cell of the split block",c))) {
        let b = measured(b);
        if let Err(e) = b.check(0.) { panic!("{what}, checked at its measured tolerances: {e}") }
    }
}

