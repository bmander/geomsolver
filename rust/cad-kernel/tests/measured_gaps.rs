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


/// **A vertex off its curve by the gap its edge records is so wherever the solid is moved**
/// (`Brep::check`, `vertex_off`): a block with a corner standing 1e-5 off the ends of its three edges,
/// their tolerances that gap as measured, checks where it was built and moved anywhere, though the
/// gap read there differs by the coordinates' rounding; a corner a hair farther off than that rounding
/// is refused still.
#[test]
fn a_vertex_off_its_curve_as_measured_is_so_wherever_the_solid_is_moved() {
    use cad_kernel::geom::Rigid;
    let block = cad_kernel::block([0.5,-8.,-0.5],[22.,8.,5.5]).unwrap();
    let off = [1.1e-5,0.7e-5,-0.3e-5];
    let corner = |by: f64| {
        let mut ed = block.clone().edit();
        let v = cad_kernel::VertexId::new(0);
        let p = block.vertices()[0].p;
        ed.move_vertex(v,std::array::from_fn(|k| p[k]+by*off[k]));
        ed
    };
    let mut ed = corner(1.);
    ed.measure_tolerances();
    let b = ed.finish();
    let tol = tolerance(b.size());
    b.check(tol).unwrap();
    // (a part in a million farther off, 1.3e-11, the tolerances as they were)
    let mut farther = b.clone().edit();
    farther.move_vertex(cad_kernel::VertexId::new(0),corner(1.+1e-6).vertices()[0].p);
    assert!(farther.check(tol).unwrap_err().msg.contains("off its curve"));
    for k in 0..200 {
        let a = k as f64;
        let turn = Rigid::turn([3.,-2.,1.],[0.3+0.01*a,1.,-0.4],0.37*a);
        let m = Rigid {t:std::array::from_fn(|j| turn.t[j]+[40.,-17.,11.][j]*(0.21*a).sin()),..turn};
        if let Err(e) = b.moved(&m).check(tol) { panic!("moved, {k}: {e}") }
    }
}

/// A cone (r 6, 10 high) whose apex vertex stands 1e-5 off the point its surface closes at, its gaps
/// measured, and the edge of no length there.
fn blunt() -> (Brep,usize) {
    use cad_kernel::topo::EdgeCurve;
    let cone = cad_kernel::build::cone([0.;3],[0.,0.,1.],0.,6.,10.).unwrap();
    let pole = cone.edges().iter().position(|e| matches!(e.curve,EdgeCurve::Degenerate)).unwrap();
    let v = cone.edges()[pole].v[0];
    let p = cone.vertices()[v.index()].p;
    let mut ed = cone.edit();
    ed.move_vertex(v,[p[0]+0.6e-5,p[1]-0.8e-5,p[2]]);
    ed.measure_tolerances();
    (ed.finish(),pole)
}

/// **A pole's edge stands off its vertex as measured** (`Brep::standing`): a cone whose apex vertex is
/// 1e-5 off the point its surface closes at, as a file's sheet collapsed only to its own tolerance
/// leaves one, records that gap on the pole's edge and checks at it; it was given none, and `check`,
/// which reads it, refused the solid as read ("off it, at 1/8 of its degenerate", CADGenBench 206).
#[test]
fn a_poles_edge_stands_off_its_vertex_as_measured() {
    let (b,pole) = blunt();
    let gap = b.edges()[pole].tol();
    assert!((gap-1e-5).abs() <= 1e-12,"{gap:e}");
    b.check(tolerance(b.size())).unwrap();
}

/// **A pole's gap in a file is held to the uncertainty the file states** (`step_read::sound`): 1e-5 is
/// taken of a file that states as much, and refused, naming it, of one that states less or none.
#[test]
fn a_poles_gap_is_held_to_the_uncertainty_its_file_states() {
    use cad_kernel::step_read::{context::Context,sound::sound};
    let (b,_) = blunt();
    let read = |uncertainty| sound(&b,&Context {entity:1,length:1.,angle:1.,uncertainty}).err().map(|u| u.msg);
    assert_eq!(read(Some(1e-2)),None);
    assert_eq!(read(Some(1.1e-5)),None);
    for finer in [Some(1e-7),None] {
        let why = read(finer).unwrap_or_else(|| panic!("{finer:?}: taken"));
        assert!(why.contains("pole stands off its vertex by"),"{finer:?}: {why}");
    }
}

/// **A pole's edge laid after the measuring is measured too** (`Brep::close_poles`, which a Boolean
/// closes its pieces with): that cone's taken out and laid again holds the gap it held, and the solid
/// checks; laid, it was given none (CADGenBench 229: "off it, at 8/8 of its degenerate").
#[test]
fn a_poles_edge_laid_again_is_measured() {
    use cad_kernel::topo::EdgeCurve;
    let (b,pole) = blunt();
    let want = b.edges()[pole].tol();
    let mut ed = b.edit();
    ed.retain_coedges(|_,_,_,c| c.edge.index() != pole);
    ed.close_poles();
    ed.compacted();
    let laid = ed.finish();
    let poles: Vec<f64> = laid.edges().iter().filter(|e| matches!(e.curve,EdgeCurve::Degenerate)).map(|e| e.tol()).collect();
    assert_eq!(poles.len(),1);
    assert!((poles[0]-want).abs() <= 1e-12,"{poles:?} against {want:e}");
    laid.check(tolerance(laid.size())).unwrap();
}
