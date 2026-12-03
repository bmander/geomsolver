//! **K2's patches** (#780 L3, `brep::swept::patches`, docs/swept-solid-design.md step 7): a tool
//! carried by a rigid motion no constant twist takes — a frame along a spline (#398) — built closed
//! on one arrangement from the sheet each instant's contact sweeps, fitted, and the tool where it
//! starts and where it stops, their touches given. Held to what is known apart from the kernel: a
//! ball's sweep is the tube about its centre's path, which the canal class fits to it on its own
//! road (#684 D) and whose volume is `π r² L + 4/3 π r³`; a tool slid at a lean is the constant
//! twist's sweep, `V + |D| A`; and a sweep each of whose points the tool enters once and leaves
//! once grows at the rate its faces advance outward, `∫ (n · v)⁺ dA`. Each build agrees with
//! membership and with a Monte Carlo of the sweep's definition, read over the roll directly.
use cad_kernel::swept::closed::{Unbuilt,closed};
use cad_kernel::trajectory::{Screw,Trajectory};
use std::f64::consts::TAU;


type V = [f64;3];

/// `path` read as a motion no constant twist takes: seen from a frame standing still (`Relative`),
/// so the kernel reads it instant by instant.
fn as_any(path: Trajectory) -> Trajectory {
    let still = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:0.};
    Trajectory::Relative {source:Box::new(path),observer:Box::new(Trajectory::Twist(still))}
}

/// **A sheet that folds or comes back onto itself under any motion is refused by name**, never left
/// to the judge: a ball turned beside the axis nearer it than its radius (its great circle sweeping
/// a spindle torus, its sheet still where the circle crosses the axis) is `Folded`; a ball screwed
/// a turn and a half at a lead short of its diameter (its tube coming back within reach of itself)
/// is `Returns`, at a point between its centre's passes.
#[test]
fn a_sheet_folding_or_coming_back_under_any_motion_is_refused_by_name() {
    let ball = |c: V,r: f64| cad_kernel::build::sphere(c,[0.,0.,1.],r).unwrap();
    let folded = closed(&ball([0.4,0.,0.],0.5),&as_any(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.})),[0.,1.],0.002,1e-6);
    assert!(matches!(folded,Err(Unbuilt::Folded {..})),"{folded:?}");
    let back = closed(&ball([2.,0.,0.],0.5),&as_any(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.6})),[0.,1.5*TAU],0.002,1e-6);
    let Err(Unbuilt::Returns {at}) = back else { panic!("{back:?}") };
    assert!((at[0].hypot(at[1])-2.).abs() <= 0.1,"between the centre's passes: {at:?}");
}
