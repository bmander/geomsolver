//! Orbit decisions against the original full-roll reader and closed forms.
use cad_kernel::build::{block,hull};
use cad_kernel::swept::member::{Solid,Swept,Unsettled};
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::meter::{self,Budget,Meter,Stage};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::unit;
use std::f64::consts::TAU;

/// The same twist after identity placement takes the independent
/// distance search. Compare both signs of the screw and reversed rolls,
/// including a tool scaled into motion units and an inclined tetrahedron.
#[test]
fn orbit_membership_agrees_with_inverse_motion() {
    let mut rng = Rng::new(11049);
    for body in [block([-1.,-0.5,-1.],[2.,1.,0.7]).unwrap(),
        hull(&[[-1.,-1.,-1.],[2.,0.,0.],[0.,1.,0.],[0.,0.,1.5]]).unwrap()] {
        for scale in [1.,2.] {
            let solid = Solid::new(&body,0.002,scale).unwrap();
            for (ratio,advance) in [(0.,-2.),(1.3,0.),(-1.1,1.),(0.6,-2.)] {
                let twist = Screw {origin:[-0.3,0.2,0.6],axis:unit([1.,2.,3.]),ratio,advance};
                let path = Trajectory::Twist(twist);
                let placed = Trajectory::Placed {twist,at:twist.pose(0.)};
                let fast = Swept::new(&solid,&path,[5.2,-1.7]);
                let reference = Swept::new(&solid,&placed,[-1.7,5.2]);
                let mut counts = [0,0];
                for _ in 0..128 {
                    let x = std::array::from_fn(|_| rng.uniform(-1.7,1.7)/scale);
                    let expected = reference.member(x).unwrap();
                    assert_eq!(fast.member(x).unwrap(),expected,"{twist:?}, scale {scale}, point {x:?}");
                    counts[usize::from(expected)] += 1;
                }
                assert!(counts.iter().all(|n| *n > 0));
            }
        }
    }
}

/// A rod at x in [2,3] with y in [-0.5,0.5] fills exactly the
/// annulus of radii 2 through sqrt(9.25) at mid-height throughout
/// this sweep. The meter must not depend on the number of turns.
#[test]
fn a_hundred_thousand_turns_cost_one_phase_circle() {
    let body = block([2.,-0.5,-1.],[3.,0.5,1.]).unwrap();
    let solid = Solid::new(&body,0.002,1.).unwrap();
    for turns in [1.,21.,100_000.] {
        let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:-TAU,advance:1./turns});
        let swept = Swept::new(&solid,&path,[turns,0.]);
        let m = Meter::new(Budget::UNLIMITED.with(Stage::Membership,256));
        meter::within(&m,|| {
            for i in 0..256 {
                let r = 1.701+i as f64*0.006;
                let inside = r > 2. && r*r < 9.25;
                assert_eq!(swept.member([0.,r,0.5]).unwrap(),inside,"{turns} turns at r={r}");
            }
        });
        assert_eq!(m.count(Stage::Membership),256);
        let m = Meter::new(Budget::UNLIMITED.with(Stage::Membership,0));
        assert!(matches!(meter::within(&m,|| swept.member([0.,2.5,0.5])),Err(Unsettled::Stopped)));
    }
}

/// Axial and angular occupancy separately do not imply membership.
/// The z slab fixes the only possible turn to a narrow phase range.
#[test]
fn every_plane_must_accept_the_same_turn() {
    let body = block([2.,-0.05,-0.01],[3.,0.05,0.01]).unwrap();
    let solid = Solid::new(&body,0.002,1.).unwrap();
    for advance in [-1.,1.] {
        let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:TAU,advance});
        let swept = Swept::new(&solid,&path,[-100.,100.]);
        for q in [-99.75,-0.25,0.,62.5,99.25] {
            let p = path.pose(q).unwrap().point([2.5,0.,0.]);
            assert!(swept.member(p).unwrap());
            assert!(!swept.member([p[0],p[1],p[2]+0.5]).unwrap());
        }
    }
}
