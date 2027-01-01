//! **Two spheres nearly one** (#1956): of one radius or nearly, their centres a hair apart. They meet in
//! a circle square to the line of their centres however near those are, in closed form, until they are one
//! surface; and what a ball and its seat share is a film each side of it.
use cad_kernel::boolean::{combined,common,Op,SHARED};
use cad_kernel::build::{block,sphere};
use cad_kernel::geom::{tolerance,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{dot,unit};

const Z: V = [0.,0.,1.];
const R: f64 = 8.;

/// A block's top hollowed by half the ball about the origin.
fn seat() -> Brep {
    combined(&block([-20.,-20.,-20.],[20.,20.,0.]).unwrap(),&sphere([0.;3],Z,R).unwrap(),Op::Cut,0.).unwrap()
}

/// How deep a ball moved by `d` and grown by `dr` is in the seat.
fn deep(d: V,dr: f64) -> f64 {
    // the farthest it goes past the ball it was, over the lower half of directions
    let low = d[0].hypot(d[1]);
    dr+if d[2] <= 0. { dot(d,d).sqrt() } else { low }
}

/// **Two of one centre and two radii are two surfaces that meet nowhere**, known at once: they were
/// searched for a meeting to the search's limit, and refused.
#[test]
fn two_spheres_of_one_centre_do_not_meet() {
    let (ball,t) = (sphere([0.;3],Z,R).unwrap(),tolerance(2.*R));
    for dr in [20.,100.,1e4] {
        let inner = sphere([0.;3],[1.,2.,3.],R-dr*t).unwrap();
        let c = combined(&ball,&inner,Op::Common,0.).unwrap();
        let want = 4./3.*std::f64::consts::PI*(R-dr*t).powi(3);
        assert!((volume(&c)-want).abs() < 1e-9*want,"{dr}: {} not {want}",volume(&c));
        let shell = combined(&ball,&inner,Op::Cut,0.).unwrap();
        assert_eq!(shell.faces().len(),2,"{dr}");
    }
}

/// **A ball a hair into its seat shares a film with it, and one within reach of it nothing**: from the
/// kernel's tolerance under to a hundredth over, along the ball's axis, square to it, across it, through
/// its seam, and the radii one or as little apart. No offset between the one reading and the other is
/// left without an answer.
#[test]
fn a_ball_a_hair_into_its_seat_is_read_at_every_offset() {
    let (seat,t) = (seat(),tolerance(seat().size()));
    let ways: [(V,V);8] = [([0.,0.,-1.],Z),([0.,0.,1.],Z),([1.,0.,0.],Z),([0.,-1.,0.],[1.,2.,3.]),([0.,0.,-1.],[1.,0.,0.]),
        ([1.,0.,-1.],[1.,2.,3.]),([0.48,0.64,-0.6],Z),([0.3,-0.9,0.2],Z)];
    let mut wrong = vec![];
    for (way,axis) in ways {
        for dr in [0.,-2.,2.] {
            for k in [0.,0.5,1.,2.,4.,6.3,8.,10.,12.,13.,15.8,25.,100.,1e3,1e4,1e5] {
                let d = unit(way).map(|x| x*k*t);
                let ball = sphere(d,axis,R+dr*t).unwrap();
                let deep = deep(d,dr*t)/t;
                match common(&seat,&ball) {
                    Ok(c) if c.faces().is_empty() && deep > SHARED => wrong.push(format!("{way:?} {k} {dr}: {deep} deep and nothing shared")),
                    Ok(c) if !c.faces().is_empty() && deep <= 1. => wrong.push(format!("{way:?} {k} {dr}: {deep} deep and {} faces",c.faces().len())),
                    Ok(_) => {}
                    Err(e) => wrong.push(format!("{way:?} {k} {dr}: {e}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{} {wrong:#?}",wrong.len());
}

/// The film is the one the two spheres leave: of one radius `d` apart along the axis, `π R² d` in the
/// half ball under the top.
#[test]
fn the_film_a_sunk_ball_shares_is_its_depth_by_the_seats_shadow() {
    let (seat,t) = (seat(),tolerance(seat().size()));
    for k in [16.,40.,100.,1e3,1e4] {
        let c = combined(&seat,&sphere([0.,0.,-k*t],Z,R).unwrap(),Op::Common,0.).unwrap();
        let want = std::f64::consts::PI*R*R*k*t;
        assert!((volume(&c)-want).abs() < 1e-3*want+2.*t,"{k}: {} not {want}",volume(&c));
    }
}

/// **A plane a few tolerances beside a ball's pole cuts it in two**: the circle it leaves is taken onto
/// the pole, and ends there.
#[test]
fn a_plane_beside_a_balls_pole_cuts_it() {
    let ball = sphere([0.;3],Z,R).unwrap();
    for k in [0.,0.5,1.,2.,3.,4.,6.,10.,30.] {
        let x = k*tolerance(40.);
        let half = block([x,-20.,-20.],[20.,20.,20.]).unwrap();
        for op in [Op::Common,Op::Cut] {
            combined(&ball,&half,op,0.).unwrap_or_else(|e| panic!("{k} {op:?}: {e}"));
        }
    }
}
