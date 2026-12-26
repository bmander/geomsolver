//! A solid read where a face of it runs more than a turn about its axis (#699).
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::build::{block,disc,prism};
use cad_kernel::graph::cut_from;
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use std::f64::consts::{PI,TAU};

const LEAD: f64 = 6.;

/// A rod 5 in radius, 18 long, left by a square bar whose inner side is 4 off its axis, screwed four
/// turns past it.
fn screwed() -> Brep {
    let rod = prism(&disc([0.;3],[0.,0.,1.],5.),0.,18.).unwrap();
    let bar = block([4.,-8.,-1.],[12.,8.,1.]).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:LEAD});
    cut_from(&rod,&bar,&path,[-0.25*TAU,3.75*TAU],rod.size(),1e-7).unwrap()
}

/// Whether a point is left of the rod, by the bar's sweep itself: no turn that carries the bar past
/// the point's height carries its inner side past the point.
fn left([x,y,z]: [f64;3]) -> bool {
    let rho = x.hypot(y);
    if rho > 5. || !(0.0..=18.).contains(&z) { return false }
    let (from,to) = (((z-1.)/LEAD).max(-0.25)*TAU,((z+1.)/LEAD).min(3.75)*TAU);
    if rho < 4. || from > to { return true }
    let ahead = (y.atan2(x)-from).rem_euclid(TAU);
    let reach = (4./rho).acos();
    !(ahead <= to-from+reach || ahead >= TAU-reach)
}

/// **A wall running more than a turn about its axis is read on every branch of its period**: what
/// the bar leaves of the rod's side runs three turns and more round it in its parameters, and only
/// the branch nearest its middle was read, so a point of the rod inside the solid stood outside it.
#[test]
fn a_wall_of_more_than_a_turn_is_read_all_the_way_round() {
    let b = screwed();
    let at = Located::new(&b,1e-7);
    let turns = (0..b.faces().len()).filter(|&f| b.faces()[f].surface.kind() == "cylinder")
        .map(|f| at.parameter_box(f)).map(|x| (x[1][0]-x[0][0])/TAU).fold(0.,f64::max);
    let (mut inside,mut wrong) = (0,[0;5]);
    for i in 0..40 { for j in 0..40 {
        let (u,z) = (TAU*(i as f64+0.37)/40.,18.*(j as f64+0.41)/40.);
        let about = |r: f64| [r*u.cos(),r*u.sin(),z];
        // a side of the solid is there where the solid is just inside the rod's side
        let held = (0..b.faces().len()).any(|f| b.faces()[f].surface.implicit(about(5.)).abs() < 1e-9
            && at.face_place(f,about(5.)) == Place::In);
        let within = at.solid_place(about(4.99)) == Place::In;
        inside += within as usize;
        wrong[4] += (within != left(about(4.99))) as usize;
        wrong[0] += (held != within) as usize;
        wrong[1] += (at.solid_place(about(5.01)) != Place::Out) as usize;
        let near = at.nearest_feature(about(4.99),f64::INFINITY).unwrap();
        // (0.01 off the rod's side, and inside: the signed distance negative there)
        wrong[2] += (within && (near.signed.abs()-0.01).abs() > 1e-9) as usize;
        wrong[3] += (within != (near.signed < 0.)) as usize;
    } }
    assert!(turns > 1.);
    assert_eq!(inside,760);
    assert_eq!(wrong,[0;5]);
}

/// **A slab cut from it, and a pocket sunk where the solid is, by a later Boolean**: the slab was
/// refused, and the pocket's place read outside the rod, which was handed back whole. Between the
/// bar's ends every section across the axis is the disc less a segment 4 off its middle and the ring
/// the bar's third of a turn sweeps past it.
#[test]
fn a_boolean_on_a_wall_of_more_than_a_turn_is_its_closed_form() {
    let b = screwed();
    let section = 25.*PI-(25.*0.8f64.acos()-12.)-0.5*TAU/3.*(25.-16.);
    assert!((volume(&b)-18.*section).abs() < 1e-6,"{}",volume(&b));
    for (name,tool,within) in [
        ("a slab",block([-9.,-9.,5.],[9.,9.,13.]).unwrap(),8.*section),
        ("a pocket",block([-4.6,-0.3,12.],[-4.2,0.3,12.3]).unwrap(),0.072),
    ] {
        let (whole,of) = (18.*section,volume(&tool));
        for (op,want) in [(Op::Common,within),(Op::Cut,whole-within),(Op::Union,whole+of-within)] {
            let v = volume(&boolean(&b,&tool,op,1e-7).unwrap_or_else(|e| panic!("{name}, {op:?}: {e}")));
            assert!((v-want).abs() < 1e-6,"{name}, {op:?}: {v} for {want}");
        }
    }
}
