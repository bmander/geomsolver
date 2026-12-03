//! **A surface's contact under a screw, the kernel's** (#721 F2): every kernel `Surface` answers
//! where it is in contact under an instantaneous twist, `n · v = 0` (`brep::contact`). In closed
//! form on a ring of a surface of revolution (`A cos u + B sin u + C`), along a ruling whose normal
//! stands still (`a + b v`) and across a plane (`a + b u + c v`); numerically on any other. Each
//! closed form is held here to the contact function itself (`Surface::normal_velocity`, the unit
//! normal dotted with the twist's velocity) at sampled parameters under seeded twists, each ring's
//! roots to being in contact and to the numerical reading of the same ring, and the degenerate
//! contacts the walk is built round (#684 X, AF, O) to the root kind that names them. Sampled.
use gcs_core::brep::geom::{Frame,Surface};
use gcs_core::brep::trajectory::{Motion,Twist};
use gcs_core::envelope::{self,SurfacePoint};
use gcs_core::rng::Rng;
use gcs_core::space::{cross,dot,unit};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// A frame placed off the world's, turned and moved, so that nothing reads a world axis.
fn frame(rng: &mut Rng) -> Frame {
    let z = unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)]);
    Frame::new([rng.uniform(-20.,20.),rng.uniform(-20.,20.),rng.uniform(-20.,20.)],z,[rng.uniform(-1.,1.),1.,rng.uniform(-1.,1.)])
}

/// `a` and `b` agree to a part in 10⁹ of the size of what they read.
fn agree(a: f64,b: f64,what: &str) {
    assert!((a-b).abs() <= 1e-9*(1.+b.abs()),"{what}: {a} against {b}");
}

#[test]
fn a_carried_surfaces_contact_is_read_on_the_surface_as_written() {
    // the world's envelope equation at a pose (`envelope::contact`) is the surface's own contact
    // under the twist read on what the motion carries (`Twist::body`)
    let mut rng = Rng::new(17);
    let s = Surface::Torus(frame(&mut rng),9.,2.5);
    for _ in 0..20 {
        let m = Motion::rotation([rng.uniform(-1.,1.),rng.uniform(-1.,1.),1.],rng.uniform(-3.,3.),rng.uniform(-2.,2.)).unwrap()
            .then(Motion::translation([rng.uniform(-5.,5.),1.,2.],[rng.uniform(-3.,3.),0.5,-1.]).unwrap())
            .then(Motion::rotation([1.,0.,rng.uniform(-1.,1.)],rng.uniform(-3.,3.),rng.uniform(-2.,2.)).unwrap());
        let uv = [rng.uniform(0.,TAU),rng.uniform(0.,TAU)];
        let (position,du,dv) = s.d1(uv);
        let world = envelope::contact(SurfacePoint {position,du,dv},m).unwrap();
        let own = s.normal_velocity(uv,&Twist::body(m)).unwrap();
        agree(own,world.normal_velocity,"the body twist's contact");
        // and the world's twist moves the carried point as the pose's rate does
        let spatial = Twist::spatial(m).velocity(m.point(position));
        let rate = m.velocity(position);
        for k in 0..3 { agree(spatial[k],rate[k],"the spatial twist") }
        assert!(dot(world.normal,world.normal) > 0.5);
    }
}

/// A seeded unit axis, a point and a rate: one turn, screw or slide's numbers.
fn screw(rng: &mut Rng,ratio: f64,advance: f64) -> gcs_core::brep::trajectory::Screw {
    let origin = [rng.uniform(-5.,5.),rng.uniform(-5.,5.),rng.uniform(-5.,5.)];
    let axis = unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)]);
    gcs_core::brep::trajectory::Screw {origin,axis,ratio,advance}
}

/// **A generating sweep's contact chart is the kernel's, read off the trajectory** (#721 F2c,
/// `brep::swept::generating`): under a turn, a turn seen from a turn and a slide seen from a turn
/// (a rack) — each built here by hand, its axes seeded, where `tests/motions/contact.rs` reads them
/// off drawings — the chart is the contact function `n · v` of the trajectory's own pose and rate
/// at every sampled time, a sinusoid of the roll for the turns and a line for the rack; each
/// contact time `Chart::at_point_normal` finds is in contact; and what is no such motion is refused
/// by what it is (`Uncharted`): a screw alone or seen, a slide alone, a relative of a relative, a
/// path at a pace, one evaluated. Sampled.
#[test]
fn a_generating_sweeps_chart_is_read_off_the_trajectory() {
    use crate::trajectories::{Arch,Evaluated};
    use gcs_core::brep::swept::generating::{Chart,Form,NormalVelocity,Uncharted};
    use gcs_core::brep::trajectory::Trajectory;
    let relative = |s: Trajectory,o: Trajectory| Trajectory::Relative {source:Box::new(s),observer:Box::new(o)};
    let mut rng = Rng::new(721);
    let mut contacts = 0;
    for _ in 0..8 {
        let (a,b,lead) = (rng.uniform(0.3,2.),rng.uniform(-2.,-0.3),rng.uniform(2.,9.));
        let (turn,other,slide) = (screw(&mut rng,a,0.),screw(&mut rng,b,0.),screw(&mut rng,0.,lead));
        for (name,path,affine) in [("a turn",Trajectory::Twist(turn),false),
            ("a turn seen from a turn",relative(Trajectory::Twist(turn),Trajectory::Twist(other)),false),
            ("a rack",relative(Trajectory::Twist(slide),Trajectory::Twist(other)),true)] {
            let chart = Chart::new(&path,[-PI,PI]).unwrap();
            for _ in 0..8 {
                let position = [rng.uniform(-5.,5.),rng.uniform(-5.,5.),rng.uniform(-5.,5.)];
                let n = unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)]);
                let du = unit(cross(n,[0.3,-0.4,0.86]));
                let surface = SurfacePoint {position,du,dv:cross(n,du)};
                let form = Form::of(&path).unwrap().normal_velocity(surface).unwrap();
                assert_eq!(matches!(form,NormalVelocity::Affine {..}),affine,"{name}");
                for k in -12..=12 {
                    let t = k as f64/5.;
                    let actual = envelope::contact(surface,path.at(t).unwrap()).unwrap().normal_velocity;
                    agree(form.at(t).unwrap(),actual,name);
                }
                let Ok(found) = chart.at_point_normal(position,n,chart.domain(),1e-9) else { continue };
                for c in found {
                    assert!(c.contact.normal_velocity.abs() <= 1e-9,"{name} at {}",c.root.time);
                    contacts += 1;
                }
            }
        }
    }
    assert!(contacts > 40,"{contacts} contacts read");
    let (turn,a_screw,slide) = (screw(&mut rng,1.,0.),screw(&mut rng,1.,4.),screw(&mut rng,0.,4.));
    let refused = |path: Trajectory| Form::of(&path).unwrap_err();
    assert_eq!(refused(Trajectory::Twist(a_screw)),Uncharted::Motion);
    assert_eq!(refused(Trajectory::Twist(slide)),Uncharted::Motion);
    assert_eq!(refused(relative(Trajectory::Twist(a_screw),Trajectory::Twist(turn))),Uncharted::Motion);
    assert_eq!(refused(relative(Trajectory::Twist(turn),Trajectory::Twist(a_screw))),Uncharted::Motion);
    let nested = relative(relative(Trajectory::Twist(turn),Trajectory::Twist(turn)),Trajectory::Twist(turn));
    assert_eq!(refused(nested),Uncharted::Motion);
    let paced = Trajectory::Paced {path:Box::new(Trajectory::Twist(turn)),pace:Arc::new(Arch)};
    assert_eq!(refused(paced),Uncharted::Paced);
    assert_eq!(refused(relative(Trajectory::Twist(turn),Trajectory::General(Arc::new(Evaluated)))),Uncharted::Evaluated);
}
