//! **A saddle cut level through its saddle point** (brep-bench's
//! singular/saddle-drum-cut-level-through-its-saddle: refused with "a shell of the arrangement is
//! kept on one side of a bspline and dropped on another"). The plane `z = 10` is tangent to the
//! bilinear patch `z = 10 + xy/8` at its saddle point and meets it in two lines crossing there: a
//! touch with four branches (`ssi::touch`), two marched in to it and two traced out from it. A
//! trace's fit gave up an end to a seed a quarter of a step inside it, meant for a march that
//! landed a hair past a patch's edge; a grid seed 0.013 from the saddle took the saddle's place, two
//! branches ended there short of it, and the face's cut through the touch did not close. An end now
//! gives way only to a seed at its own place (`ssi::fitted`). What is kept of the drum of radius
//! `R` under the saddle, at and below the plane, is `10 π R² − R⁴/32`: the plane's disc less, over
//! the two quarters where `xy < 0`, the saddle's fall `∫ xy/8` (each quarter's `∫ xy dA` is
//! `R⁴/8`).
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{disc,kept,lofted,prism};
use gcs_core::brep::nurbs::Net;
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;
use std::f64::consts::PI;

const HALF: f64 = 10.;

/// The saddle's height over (x, y).
fn saddle(x: f64,y: f64) -> f64 { 10.+x*y/8. }

/// A face of the block under the patch, bilinear between two rows of poles.
fn net(a: [[f64;3];2],b: [[f64;3];2]) -> Net {
    let linear = vec![0.,0.,1.,1.];
    Net {du:1,dv:1,uknots:linear.clone(),vknots:linear,poles:vec![a.to_vec(),b.to_vec()],weights:None}
}

/// The block under the whole saddle patch over `−10 ≤ x, y ≤ 10`, from `z = −5`, kept at and below
/// the plane `z = level`.
fn under(level: f64) -> Brep {
    let floor = |y: f64| [[-HALF,y,-5.],[HALF,y,-5.]];
    let top = |y: f64| [[-HALF,y,saddle(-HALF,y)],[HALF,y,saddle(HALF,y)]];
    let nets = vec![net(floor(-HALF),floor(HALF)),net(floor(HALF),top(HALF)),net(top(HALF),top(-HALF)),net(top(-HALF),floor(-HALF))];
    let block = lofted([0.;3],[1.,0.,0.],[-HALF,HALF],vec![nets]).unwrap();
    kept(&block,[0.,0.,level],[0.,0.,-1.],0.).unwrap()
}

/// The drum of radius `r` from the floor `z = 0` up past the saddle, in common with what is kept
/// under the saddle at and below its saddle point's level, either way round: `10 π r² − r⁴/32`.
#[test]
fn a_saddle_drum_cut_level_through_its_saddle() {
    let block = under(10.);
    for r in [8.,6.,9.5,3.] {
        let drum = prism(&disc([0.;3],[0.,0.,1.],r),0.,30.).unwrap();
        let want = 10.*PI*r*r-r.powi(4)/32.;
        for (x,y) in [(&block,&drum),(&drum,&block)] {
            let out = combined(x,y,Op::Common,0.).unwrap_or_else(|m| panic!("radius {r}: {m}"));
            out.check(1e-8).unwrap_or_else(|m| panic!("radius {r}: {m}"));
            let v = volume(&out);
            assert!((v-want).abs() <= 1e-9*want,"radius {r}: {v} against {want} ({:.1e})",(v-want)/want);
        }
    }
}
