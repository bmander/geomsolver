//! **A surface's contact under a screw, the kernel's** (#721 F2): every kernel `Surface` answers
//! where it is in contact under an instantaneous twist, `n · v = 0` (`brep::contact`). In closed
//! form on a ring of a surface of revolution (`A cos u + B sin u + C`), along a ruling whose normal
//! stands still (`a + b v`) and across a plane (`a + b u + c v`); numerically on any other. Each
//! closed form is held here to the contact function itself (`Surface::normal_velocity`, the unit
//! normal dotted with the twist's velocity) at sampled parameters under seeded twists, each ring's
//! roots to being in contact and to the numerical reading of the same ring, and the degenerate
//! contacts the walk is built round (#684 X, AF, O) to the root kind that names them. Sampled.
use cad_kernel::contact::{Form,RingRoots,RulingRoot};
use cad_kernel::geom::{Carry,Curve,Frame,Surface};
use cad_kernel::blend::Blend;
use cad_kernel::trajectory::Twist;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{cross,dot,unit};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// A frame placed off the world's, turned and moved, so that nothing reads a world axis.
fn frame(rng: &mut Rng) -> Frame {
    let z = unit([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)]);
    Frame::new([rng.uniform(-20.,20.),rng.uniform(-20.,20.),rng.uniform(-20.,20.)],z,[rng.uniform(-1.,1.),1.,rng.uniform(-1.,1.)])
}

fn twist(rng: &mut Rng) -> Twist {
    Twist {omega:[rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)],
        v0:[rng.uniform(-10.,10.),rng.uniform(-10.,10.),rng.uniform(-10.,10.)]}
}

/// One of each surface the closed forms read, placed by `f`, and the stretch of `v` it is read over.
fn surfaces(f: Frame) -> Vec<(&'static str,Surface,[f64;2])> {
    let arm = f.at([12.,0.,3.]);
    vec![
        ("plane",Surface::Plane(f),[-5.,5.]),
        ("cylinder",Surface::Cylinder(f,4.),[-5.,5.]),
        ("cone",Surface::Cone(f,4.,0.4),[-3.,5.]),
        ("sphere",Surface::Sphere(f,6.),[-1.4,1.4]),
        ("torus",Surface::Torus(f,9.,2.5),[0.,TAU]),
        ("extruded circle",Surface::Extrusion(f,Arc::new(Curve::Circle(Frame {o:f.at([3.,1.,0.]),..f},5.))),[-5.,5.]),
        ("extruded line",Surface::Extrusion(f,Arc::new(Curve::Line {p:f.o,d:unit(f.dir([1.,2.,0.]))})),[-5.,5.]),
        ("revolved line",Surface::Revolution(f,Arc::new(Curve::Line {p:arm,d:unit(f.dir([0.5,0.,1.]))})),[-4.,4.]),
        ("revolved circle",Surface::Revolution(f,Arc::new(Curve::Circle(Frame::new(arm,f.y,f.x),2.))),[0.,TAU]),
    ]
}

/// `a` and `b` agree to a part in 10⁹ of the size of what they read.
fn agree(a: f64,b: f64,what: &str) {
    assert!((a-b).abs() <= 1e-9*(1.+b.abs()),"{what}: {a} against {b}");
}

#[test]
fn each_closed_form_is_the_contact_function() {
    let mut rng = Rng::new(721);
    let mut read = [0usize;3];
    for _ in 0..6 {
        let f = frame(&mut rng);
        for (name,s,[v0,v1]) in surfaces(f) {
            let w = twist(&mut rng);
            for i in 0..9 {
                let u = TAU*(i as f64+0.3)/9.;
                for j in 0..7 {
                    let v = v0+(v1-v0)*(j as f64+0.4)/7.;
                    let Some(g) = s.normal_velocity([u,v],&w) else { continue };
                    if let Some(ring) = s.ring_contact(v,&w) { agree(ring.at(u),g,&format!("{name}'s ring at {v}")); read[0] += 1 }
                    if let Some(ruling) = s.ruling_contact(u,&w) {
                        // the ruling's normal is the surface's up to its sign, which turns past an apex
                        let own = s.normal([u,0.]).or_else(|| s.normal([u,1.])).unwrap();
                        agree(dot(own,s.normal([u,v]).unwrap()).signum()*ruling.at(v),g,&format!("{name}'s ruling at {u}"));
                        read[1] += 1
                    }
                    if let Some([a,b,c]) = s.plane_contact(&w) { agree(a+b*u+c*v,g,&format!("{name} at ({u}, {v})")); read[2] += 1 }
                }
            }
            match s.contact_form() {
                Form::Linear => assert!(s.plane_contact(&w).is_some() && s.ruling_contact(0.,&w).is_some(),"{name}"),
                Form::Rings {rulings} => assert!(s.ring_contact(0.5*(v0+v1),&w).is_some() && s.ruling_contact(0.,&w).is_some() == rulings,"{name}"),
                Form::Rulings => assert!(s.ruling_contact(0.,&w).is_some() && s.ring_contact(0.,&w).is_none(),"{name}"),
                Form::Numeric => panic!("{name} has a closed form"),
            }
        }
    }
    eprintln!("rings {}, rulings {}, planes {}",read[0],read[1],read[2]);
    assert!(read.iter().all(|&n| n > 50),"{read:?}");
}

#[test]
fn a_rings_roots_are_in_contact_and_found_numerically_too() {
    let mut rng = Rng::new(7210);
    let mut two = 0;
    for _ in 0..6 {
        let f = frame(&mut rng);
        for (name,s,[v0,v1]) in surfaces(f) {
            let w = twist(&mut rng);
            for j in 0..5 {
                let v = v0+(v1-v0)*(j as f64+0.5)/5.;
                let Some(ring) = s.ring_contact(v,&w) else { continue };
                let numeric = s.contact_along([0.,v],[TAU,v],&w,720,1e-14);
                match ring.roots(1e-12) {
                    RingRoots::Two(us) => {
                        two += 1;
                        for u in us { assert!(s.normal_velocity([u,v],&w).unwrap().abs() <= 1e-9*(1.+ring.c.abs()),"{name} at {u}") }
                        assert_eq!(numeric.len(),2,"{name}: {us:?} against {numeric:?}");
                        let mut closed = us.map(|u| u/TAU);
                        closed.sort_by(f64::total_cmp);
                        for k in 0..2 { assert!((closed[k]-numeric[k]).abs() <= 1e-9,"{name}: {closed:?} against {numeric:?}") }
                    }
                    RingRoots::None => assert!(numeric.is_empty(),"{name}: none against {numeric:?}"),
                    r => panic!("{name}: a seeded twist met a degenerate ring, {r:?}"),
                }
            }
        }
    }
    assert!(two > 40,"{two}");
}

#[test]
fn a_rulings_root_is_in_contact() {
    let mut rng = Rng::new(72100);
    let mut one = 0;
    for _ in 0..6 {
        let f = frame(&mut rng);
        for (name,s,_) in surfaces(f) {
            let w = twist(&mut rng);
            for i in 0..8 {
                let u = TAU*(i as f64+0.2)/8.;
                let Some(ruling) = s.ruling_contact(u,&w) else { continue };
                let RulingRoot::One(v) = ruling.root(1e-12) else { panic!("{name}: a seeded twist met a degenerate ruling") };
                if let Some(g) = s.normal_velocity([u,v],&w) { assert!(g.abs() <= 1e-9*(1.+ruling.a.abs()),"{name} at ({u}, {v}): {g}"); one += 1 }
            }
        }
    }
    assert!(one > 100,"{one}");
}

#[test]
fn the_degenerate_contacts_are_read_as_what_they_are() {
    let f = Frame::new([1.,2.,3.],[0.,0.,1.],[1.,0.,0.]);
    let along_z = Twist {omega:[0.;3],v0:[0.,0.,2.]};
    let about_z = Twist {omega:[0.,0.,0.7],v0:cross([1.,2.,3.],[0.,0.,0.7])};
    let across = Twist {omega:[0.;3],v0:[3.,0.,0.]};
    let tol = 1e-12;
    // a cylinder slid along its axis, or turned about it: every ring in contact all round (#684 X)
    let cylinder = Surface::Cylinder(f,4.);
    assert_eq!(cylinder.ring_contact(1.,&along_z).unwrap().roots(tol),RingRoots::All);
    assert_eq!(cylinder.ring_contact(1.,&about_z).unwrap().roots(tol),RingRoots::All);
    // slid square to its axis: its silhouette at a quarter turn either side of the slide, each of
    // those rulings in contact all along it and every other nowhere (#684 AF)
    let RingRoots::Two(us) = cylinder.ring_contact(1.,&across).unwrap().roots(tol) else { panic!() };
    for u in us { assert!((u-PI/2.).abs() < 1e-12 || (u-3.*PI/2.).abs() < 1e-12,"{us:?}") }
    assert_eq!(cylinder.ruling_contact(PI/2.,&across).unwrap().root(tol),RulingRoot::All);
    assert_eq!(cylinder.ruling_contact(0.3,&across).unwrap().root(tol),RulingRoot::None);
    // a sphere turned about a line through its centre: in contact all round every ring
    let sphere = Surface::Sphere(f,6.);
    let through = Twist {omega:[0.3,-0.2,0.5],v0:cross([1.,2.,3.],[0.3,-0.2,0.5])};
    for v in [-1.,0.,0.7] { assert_eq!(sphere.ring_contact(v,&through).unwrap().roots(tol),RingRoots::All) }
    // a plane slid in itself: all of it in contact (#684 O); slid along its normal, none of it
    let plane = Surface::Plane(f);
    assert_eq!(plane.plane_contact(&across).unwrap(),[0.;3]);
    assert!(plane.plane_contact(&along_z).unwrap()[0] > 0.);
    // a torus slid along its axis: its equators in contact all round, every other ring nowhere,
    // the characteristic the ring of greatest radius alone (#684 X)
    let torus = Surface::Torus(f,9.,2.5);
    for v in [0.,PI] { assert_eq!(torus.ring_contact(v,&along_z).unwrap().roots(1e-9),RingRoots::All) }
    for v in [0.4,2.,4.] { assert_eq!(torus.ring_contact(v,&along_z).unwrap().roots(1e-9),RingRoots::None) }
}

#[test]
fn a_free_form_face_is_read_numerically() {
    let f = Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]);
    // a ruled blend between two circles of unequal radius, carried up a screw: no closed form
    let blend = Blend::of(Curve::Circle(f,5.),[0.,TAU],Curve::Circle(Frame {o:[1.,0.,0.],..f},3.),[0.,TAU],Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:0.6,advance:8.},true);
    let s = Surface::Defined(f,cad_kernel::geom::DefinedSurface::new(blend));
    assert_eq!(s.contact_form(),Form::Numeric);
    let w = Twist {omega:[0.2,0.,0.1],v0:[0.,1.,0.5]};
    assert!(s.ring_contact(0.5,&w).is_none() && s.ruling_contact(0.5,&w).is_none() && s.plane_contact(&w).is_none());
    let mut found = 0;
    for v in [0.1,0.5,0.9] {
        for x in s.contact_along([0.,v],[1.,v],&w,400,1e-14) {
            assert!(s.normal_velocity([x,v],&w).unwrap().abs() <= 1e-8,"at ({x}, {v})");
            found += 1;
        }
    }
    assert!(found >= 6,"{found}");
}

// S=(u,v,uv) at u=0 has normal (-v,0,1). A spin about z and
// translation (a,0,c) give v²-av+c, including contact without crossing.
#[test]
fn twisted_ruling_contacts() {
    use cad_kernel::{Net,sweeps::RulingContacts::*};
    let knots = vec![0.,0.,1.,1.];
    let surface = Surface::BSpline(Frame::WORLD,Arc::new(Net::of(1,1,knots.clone(),knots,
        vec![vec![[0.,0.,0.],[0.,1.,0.]],vec![[1.,0.,0.],[1.,1.,1.]]],None)));
    let w = |a,c| Twist {omega:[0.,0.,1.],v0:[a,0.,c]};
    let solve = |tw| surface.ruling_contacts(0.,[0.,1.],&tw).unwrap();
    let arbitrary = cad_kernel::sweeps::RulingContacts::solve([0.;3],[0.,1.,0.],
        [1.,0.,0.],[0.,0.,1.],[-1.,1.],&w(0.,-0.25));
    assert_eq!(arbitrary,Some(Two([-0.5,0.5])));
    assert_eq!(solve(w(1.,0.1875)),Two([0.25,0.75]));
    assert_eq!(solve(w(1.,0.25)),Double(0.5));
    assert_eq!(solve(w(1.,0.26)),Empty);
    assert_eq!(solve(w(1.,0.)),Two([0.,1.]));
    assert_eq!(solve(w(2.5,1.)),One(0.5));
    assert_eq!(solve(Twist {omega:[0.;3],v0:[0.,1.,0.]}),Whole);
    assert_eq!(solve(Twist {omega:[0.;3],v0:[1.,0.,0.5]}),One(0.5));
    assert_eq!(surface.ruling_contacts(0.,[0.5,1.],&w(1.,0.1875)),Some(One(0.75)));
    let Some(Two([small,large])) = surface.ruling_contacts(0.,[0.,1.],&w(1.,1e-20)) else { panic!() };
    assert_eq!([small,large],[1e-20,1.]);
    assert!(Surface::Cone(Frame::WORLD,0.,0.4).ruling_contacts(0.,[-1.,1.],&w(1.,1.)).is_none());
    assert!(Surface::Sphere(Frame::WORLD,1.).ruling_contacts(0.,[0.,1.],&w(1.,1.)).is_none());
}

#[test]
fn ruled_candidates_agree_with_normal_velocity() {
    use cad_kernel::sweeps::RulingContacts::*;
    let mut rng = Rng::new(342);
    let mut count = 0;
    for _ in 0..100 {
        let f = frame(&mut rng);
        let w = twist(&mut rng);
        for (_,s,span) in surfaces(f) {
            let u = rng.uniform(0.,1.);
            let Some(roots) = s.ruling_contacts(u,span,&w) else { continue };
            let at = |v| s.normal_velocity([u,v],&w).unwrap();
            let hits = match roots {
                One(x) | Double(x) => vec![x],
                Two(pair) => pair.to_vec(),
                Empty => vec![],
                Whole => panic!("unexpected stationary ruling"),
            };
            count += hits.len();
            for &v in &hits {
                assert!(span[0] <= v && v <= span[1] && at(v).abs() < 1e-9);
            }
            for k in 0..32 {
                let t = |i| span[0]+(span[1]-span[0])*i as f64/32.;
                if at(t(k))*at(t(k+1)) < 0. {
                    assert!(hits.iter().any(|&v| t(k) <= v && v <= t(k+1)));
                }
            }
        }
    }
    assert!(count > 10);
}
