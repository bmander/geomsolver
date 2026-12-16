//! A band of spline extrusions shrunk (#1154 item 6): the common of a sheer's section swept along
//! its length and a hull's plan swept up through it, every face of it a spline extrusion or a
//! plane, eroded by a ball. Erosion is the meet of erosions — `shrunk(A ∩ B) = shrunk(A) ∩
//! shrunk(B)` exactly — so the band shrunk is held to its two operands shrunk and then met.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::BSpline;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::{shrunk,Join};
use std::sync::Arc;

/// How far the band is shrunk.
const D: f64 = 0.2;

fn spline(pts: Vec<[f64;3]>) -> Arc<BSpline> {
    let n = pts.len()-1;
    let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
    Arc::new(cad_kernel::nurbs::interpolate(&pts,&t,3).unwrap())
}

/// The section in xz, a sheer rising toward the bow over an underside 1.7 below, swept along y.
fn section() -> Brep {
    let top: Vec<[f64;3]> = (0..=12).map(|i| { let x = -30.+5.*i as f64; [x,0.,24.+0.002*(x+30.).powi(2)] }).collect();
    let under: Vec<[f64;3]> = top.iter().rev().map(|p| [p[0],0.,p[2]-1.7]).collect();
    let loop_ = vec![ProfileEdge::Spline(spline(top.clone())),ProfileEdge::Line {a:top[12],b:under[0]},
        ProfileEdge::Spline(spline(under.clone())),ProfileEdge::Line {a:under[12],b:top[0]}];
    prism(&Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![loop_],names:vec![]},-20.,20.).unwrap()
}

/// The plan in xy, a hull's outline closed round its bow, swept up from 8 to 32: interpolated
/// through its points, so it closes at a corner (where a face's seam would be a crease, the build
/// halves it into two faces meeting at an edge), or `smooth`, a periodic cubic over them as poles.
fn within(smooth: bool) -> Brep {
    let m = 16;
    let plan: Vec<[f64;3]> = (0..=m).map(|i| {
        let a = std::f64::consts::TAU*i as f64/m as f64;
        [3.+25.*a.cos()-2.*(2.*a).cos(),12.*a.sin(),8.]
    }).collect();
    let plan = if smooth {
        let mut poles: Vec<[f64;3]> = plan[..m].to_vec();
        poles.extend_from_slice(&plan[..3]);
        let knots: Vec<f64> = (0..poles.len()+4).map(|k| k as f64).collect();
        Arc::new(BSpline::new(3,knots,poles).unwrap().looped().unwrap())
    } else { spline(plan) };
    prism(&Profile {origin:[0.,0.,8.],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(plan)]],names:vec![]},0.,24.).unwrap()
}

/// The band shrunk, sound and of the volume its operands shrunk and met have.
fn held(smooth: bool) {
    let (section,within) = (section(),within(smooth));
    let band = combined(&section,&within,Op::Common,0.).unwrap();
    let s = shrunk(&band,D,Join::Round).unwrap();
    s.check(1e-7).unwrap();
    let met = combined(&shrunk(&within,D,Join::Round).unwrap(),&shrunk(&section,D,Join::Round).unwrap(),Op::Common,0.).unwrap();
    let (got,want) = (volume(&s),volume(&met));
    assert!(((got-want)/want).abs() < 1e-8,"shrunk {got}, its operands shrunk and met {want}");
    assert!(got < volume(&band));
}

/// The plan closed at a corner: two faces round, meeting at the bow and the stern.
#[test]
fn a_band_shrunk_is_its_operands_shrunk_and_met() { held(false) }

/// The plan a periodic cubic: one face round, its seam smooth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, a periodic band shrunk takes about 20 s")]
fn a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met() { held(true) }
