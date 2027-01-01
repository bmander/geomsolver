//! **A face bears on a face where the two share area** (contract/intersection.md): on one surface, their
//! materials either side of it, a patch of it both faces'. The patch is measured against its closed
//! form, and faces that bear nowhere are said to stand how far apart, and how.
use cad_kernel::bearing::{bearing,Bearing,How,Off};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,cone,disc,prism,revolve,sphere,torus,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline,Curve,Frame,Rigid,Surface,V};
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::rng::Rng;
use std::f64::consts::{PI,TAU};

const Z: V = [0.,0.,1.];

/// The faces of `b` holding every point of `on` to a hair, looking `out` of the solid at the first.
fn faces(b: &Brep,on: &[V],out: V) -> Vec<usize> {
    let made: Vec<usize> = (0..b.faces().len()).filter(|&i| {
        let f = &b.faces()[i];
        on.iter().all(|&p| f.surface.implicit(p).abs() < 1e-3)
            && f.outward_gradient(on[0]).iter().zip(out).map(|(a,b)| a*b).sum::<f64>() > 0.
    }).collect();
    assert!(!made.is_empty(),"no face at {on:?}");
    made
}
fn level(b: &Brep,z: f64,up: f64) -> Vec<usize> { faces(b,&[[0.,0.,z],[1.,0.,z],[0.,1.,z]],[0.,0.,up]) }

/// Read each way round: what is said of two faces is said of them the other way about.
fn read(a: &Brep,fa: &[usize],b: &Brep,fb: &[usize]) -> Bearing {
    let size = a.size().max(b.size());
    let (one,other) = (bearing(a,fa,b,fb,tolerance(size),1e-6*size),bearing(b,fb,a,fa,tolerance(size),1e-6*size));
    match (&one,&other) {
        (Bearing::Bears {area,within,..},Bearing::Bears {area:x,within:y,..}) => assert!((area-x).abs() <= within+y,"{one:?} {other:?}"),
        (Bearing::Off(p),Bearing::Off(q)) => assert!((p.gap-q.gap).abs() < 1e-6 && std::mem::discriminant(&p.how) == std::mem::discriminant(&q.how),"{one:?} {other:?}"),
        (Bearing::Unread(_),Bearing::Unread(_)) => {}
        _ => panic!("{one:?} {other:?}"),
    }
    one
}
#[track_caller]
fn bears(b: Bearing,want: f64) {
    let Bearing::Bears {area,within,whole} = b else { panic!("{b:?}, not {want}") };
    assert!(whole && (area-want).abs() <= within && within <= 1e-4*want,"{area} ± {within}, not {want}");
}
#[track_caller]
fn off(b: Bearing) -> Off { let Bearing::Off(o) = b else { panic!("{b:?}") }; o }
fn moved(b: &Brep,t: V) -> Brep { b.moved(&Rigid {t,..Rigid::identity()}) }

/// A ring of bore `r0` and outside `r1` between two levels, about `Z`.
fn ring(r0: f64,r1: f64,z0: f64,z1: f64) -> Brep {
    combined(&prism(&disc([0.;3],Z,r1),z0,z1).unwrap(),&prism(&disc([0.;3],Z,r0),z0-1.,z1+1.).unwrap(),Op::Cut,0.).unwrap()
}
fn stepped() -> Brep {
    combined(&prism(&disc([0.;3],Z,20.),0.,10.).unwrap(),&prism(&disc([0.;3],Z,12.),5.,40.).unwrap(),Op::Union,0.).unwrap()
}

#[test]
fn a_ring_on_a_shoulder_bears_on_the_annulus_they_share() {
    let shaft = stepped();
    let on = level(&shaft,10.,1.);
    let r = ring(12.01,25.,10.,20.);
    bears(read(&shaft,&on,&r,&level(&r,10.,-1.)),PI*(400.-12.01*12.01));
    let up = moved(&r,[0.,0.,1.]);
    let o = off(read(&shaft,&on,&up,&level(&up,11.,-1.)));
    assert!(o.how == How::Apart && (o.gap-1.).abs() < 1e-9,"{o:?}");
    assert!((o.at[0][2]-10.).abs() < 1e-9 && (o.at[1][2]-11.).abs() < 1e-9,"{o:?}");
    let sunk = moved(&r,[0.,0.,-0.5]);
    let o = off(read(&shaft,&on,&sunk,&level(&sunk,9.5,-1.)));
    assert!(o.how == How::Sunk && (o.gap-0.5).abs() < 1e-9,"{o:?}");
}

#[test]
fn flat_faces_bear_on_what_their_outlines_share_and_nothing_less_than_area() {
    let base = block([0.,0.,0.],[40.,30.,10.]).unwrap();
    let top = level(&base,10.,1.);
    let on = |lo: V,hi: V| { let b = block(lo,hi).unwrap(); let f = level(&b,lo[2],-1.); read(&base,&top,&b,&f) };
    // over a corner, along an edge within, all over, and within
    bears(on([30.,20.,10.],[60.,60.,20.]),100.);
    bears(on([0.,0.,10.],[40.,5.,20.]),200.);
    bears(on([0.,0.,10.],[40.,30.,20.]),1200.);
    bears(on([5.,5.,10.],[15.,15.,20.]),100.);
    bears(on([-5.,10.,10.],[50.,20.,20.]),400.);
    // side by side, along an edge, at a corner
    let o = off(on([43.,0.,10.],[50.,30.,20.]));
    assert!(o.how == How::Beside && (o.gap-3.).abs() < 1e-9,"{o:?}");
    assert_eq!(off(on([40.,5.,10.],[50.,35.,20.])).how,How::Edge);
    let o = off(on([40.,30.,10.],[50.,35.,20.]));
    assert!(o.how == How::Point && (o.at[0][0]-40.).abs() < 1e-6 && (o.at[0][1]-30.).abs() < 1e-6,"{o:?}");
    // the same way out, on one plane
    let b = block([10.,10.,0.],[20.,20.,10.]).unwrap();
    assert_eq!(off(read(&base,&top,&b,&level(&b,10.,1.))).how,How::SameWay);
    // a disc over an edge: the half of it
    let d = prism(&disc([40.,15.,10.],Z,6.),0.,5.).unwrap();
    bears(read(&base,&top,&d,&level(&d,10.,-1.)),18.*PI);
}

#[test]
fn faces_in_pieces_and_with_holes_are_summed() {
    let base = block([0.,0.,0.],[40.,30.,10.]).unwrap();
    let slot = block([15.,-1.,5.],[20.,31.,11.]).unwrap();
    let base = combined(&base,&slot,Op::Cut,0.).unwrap();
    let top = level(&base,10.,1.);
    assert_eq!(top.len(),2);
    let r = moved(&ring(4.,8.,10.,20.),[17.5,15.,0.]);
    // the ring's area less the band of it over the slot, five across
    let half = |r: f64| 2.*(2.5*(r*r-2.5*2.5f64).sqrt()+r*r*(2.5/r).asin());
    bears(read(&base,&top,&r,&level(&r,10.,-1.)),PI*48.-(half(8.)-half(4.)));
}

#[test]
fn a_leaning_face_meets_and_does_not_bear() {
    let base = block([0.,0.,0.],[40.,30.,10.]).unwrap();
    let top = level(&base,10.,1.);
    let lean = 0.01f64;
    let b = block([0.,0.,10.],[40.,30.,20.]).unwrap().moved(&Rigid::turn([0.,0.,10.],[0.,-1.,0.],lean));
    let f = faces(&b,&[[0.,0.,10.],[0.,30.,10.]],[0.,0.,-1.]);
    let f: Vec<usize> = f.into_iter().filter(|&i| b.faces()[i].outward_gradient([0.,0.,10.])[2] < -0.9).collect();
    let o = off(read(&base,&top,&b,&f));
    assert!(matches!(o.how,How::Meets(a) if (a-lean).abs() < 1e-9) && o.gap < 1e-6,"{o:?}");
    // off by the lean of a solve's own residue, it bears
    let b = block([0.,0.,10.],[40.,30.,20.]).unwrap().moved(&Rigid::turn([0.,0.,10.],[0.,-1.,0.],2e-7));
    let b_f = level(&b,10.,-1.);
    bears(read(&base,&top,&b,&b_f),1200.);
}

#[test]
fn a_film_a_solve_leaves_is_contact_and_a_thicker_one_is_not() {
    let base = block([0.,0.,0.],[40.,30.,10.]).unwrap();
    let top = level(&base,10.,1.);
    let size = base.size();
    for (film,held) in [(1e-10,true),(5e-7,true),(-5e-7,true),(2e-6,false),(-2e-6,false)] {
        let z = 10.+film*size;
        let b = block([10.,10.,z],[20.,20.,15.]).unwrap();
        match read(&base,&top,&b,&level(&b,z,-1.)) {
            Bearing::Bears {area,within,..} => assert!(held && (area-100.).abs() <= within,"{film}"),
            Bearing::Off(o) => assert!(!held && (o.gap-film.abs()*size).abs() < 1e-9,"{film} {o:?}"),
            u => panic!("{u:?}"),
        }
    }
}

#[test]
fn a_shaft_bears_in_a_bore_of_its_radius_over_the_length_they_share() {
    let bush = ring(12.,20.,0.,30.);
    let bore = faces(&bush,&[[12.,0.,3.],[0.,12.,9.],[-12.,0.,3.]],[-1.,0.,0.]);
    let shaft = |r: f64,z0: f64| prism(&disc([0.;3],Z,r),z0,50.).unwrap();
    let wall = |b: &Brep,r: f64| faces(b,&[[r,0.,3.],[0.,r,9.],[-r,0.,3.]],[1.,0.,0.]);
    let s = shaft(12.,10.);
    bears(read(&bush,&bore,&s,&wall(&s,12.)),TAU*12.*20.);
    // a thinner one stands clear of it all round
    let s = shaft(11.9,10.);
    let o = off(read(&bush,&bore,&s,&wall(&s,11.9)));
    assert!(o.how == How::Apart && (o.gap-0.1).abs() < 1e-9,"{o:?}");
    // a thicker one is sunk in it
    let s = shaft(12.5,10.);
    let o = off(read(&bush,&bore,&s,&wall(&s,12.5)));
    assert!(o.how == How::Sunk && (o.gap-0.5).abs() < 1e-9,"{o:?}");
    // past the bore's end, on its cylinder still
    let s = moved(&prism(&disc([0.;3],Z,12.),0.,10.).unwrap(),[0.,0.,33.]);
    let o = off(read(&bush,&bore,&s,&wall(&s,12.)));
    assert!(o.how == How::Beside && (o.gap-3.).abs() < 1e-6,"{o:?}");
    // with a flat cut along it, what the flat takes is not borne
    let flat = combined(&shaft(12.,10.),&block([6.,-20.,0.],[20.,20.,60.]).unwrap(),Op::Cut,0.).unwrap();
    bears(read(&bush,&bore,&flat,&wall(&flat,12.)),12.*(TAU-2.*(0.5f64).acos())*20.);
}

#[test]
fn a_cone_bears_in_its_seat_and_a_ball_on_its_washer() {
    // a countersink of a right angle in a plate, and a head in it
    let plate = combined(&block([-20.,-20.,0.],[20.,20.,10.]).unwrap(),&cone([0.,0.,2.],Z,2.,14.,12.).unwrap(),Op::Cut,0.).unwrap();
    let side = |b: &Brep,cone: bool| -> Vec<usize> { (0..b.faces().len())
        .filter(|&i| if cone { matches!(b.faces()[i].surface,Surface::Cone(..)) } else { matches!(b.faces()[i].surface,Surface::Sphere(..)) }).collect() };
    let head = cone([0.,0.,4.],Z,4.,8.,4.).unwrap();
    bears(read(&plate,&side(&plate,true),&head,&side(&head,true)),PI*(64.-16.)*2f64.sqrt());
    let up = moved(&head,[0.,0.,1.]);
    let o = off(read(&plate,&side(&plate,true),&up,&side(&up,true)));
    assert!(o.how == How::Apart && (o.gap-0.5f64.sqrt()).abs() < 1e-7,"{o:?}");
    // a ball of ten on a washer whose seat is a band of it, 4 to 7 out from the axis
    let ball = sphere([0.,0.,20.],Z,10.).unwrap();
    let washer = combined(&ring(4.,7.,5.,15.),&ball,Op::Cut,0.).unwrap();
    let want = TAU*10.*((100f64-16.).sqrt()-(100f64-49.).sqrt());
    bears(read(&washer,&side(&washer,false),&ball,&side(&ball,false)),want);
    // the ball lying another way round is the same ball
    let turned = ball.moved(&Rigid::turn([0.,0.,20.],[1.,2.,0.5],1.1));
    bears(read(&washer,&side(&washer,false),&turned,&side(&turned,false)),want);
    let up = moved(&ball,[0.,0.,2.]);
    let o = off(read(&washer,&side(&washer,false),&up,&side(&up,false)));
    assert!(o.how == How::Apart && o.gap > 1. && o.gap < 2.,"{o:?}");
    // in a hollow of its own all round, it bears all over
    let shell = combined(&block([-15.,-15.,5.],[15.,15.,35.]).unwrap(),&ball,Op::Cut,0.).unwrap();
    bears(read(&shell,&side(&shell,false),&ball,&side(&ball,false)),400.*PI);
    // resting on a flat it touches it at a point, and does not bear
    let table = block([-15.,-15.,0.],[15.,15.,10.]).unwrap();
    let o = off(read(&table,&level(&table,10.,1.),&ball,&side(&ball,false)));
    assert!(matches!(o.how,How::Meets(a) if a < 1e-3) && o.gap < 1e-9,"{o:?}");
}

fn curved(b: &Brep) -> Vec<usize> { (0..b.faces().len()).filter(|&i| !matches!(b.faces()[i].surface,Surface::Plane(..))).collect() }

/// **A ring bears in its groove over what lies in it** (#1956): half of it, a piece of its length, and the
/// whole of it in a hollow of its own.
#[test]
fn a_ring_bears_in_its_groove() {
    let (big,r) = (20.,5.);
    let hoop = torus([0.;3],Z,big,r).unwrap();
    let bed = |lo: V,hi: V| combined(&block(lo,hi).unwrap(),&hoop,Op::Cut,0.).unwrap();
    let half = bed([-30.,-30.,-10.],[30.,30.,0.]);
    bears(read(&half,&curved(&half),&hoop,&curved(&hoop)),2.*PI*PI*big*r);
    // from the tube's side to its foot, and half of its length of that
    let low = bed([-30.,-30.,-10.],[0.,30.,0.]);
    bears(read(&low,&curved(&low),&hoop,&curved(&hoop)),PI*PI*big*r);
    // the outer half of the tube, whose edges go round it the other way about
    let outer = combined(&prism(&disc([0.;3],Z,30.),-10.,10.).unwrap(),&prism(&disc([0.;3],Z,big),-11.,11.).unwrap(),Op::Cut,0.).unwrap();
    let outer = combined(&outer,&hoop,Op::Cut,0.).unwrap();
    bears(read(&outer,&curved(&outer).into_iter().filter(|&i| matches!(outer.faces()[i].surface,Surface::Torus(..))).collect::<Vec<_>>(),
        &hoop,&curved(&hoop)),TAU*r*(big*PI+2.*r));
    let hollow = bed([-30.,-30.,-10.],[30.,30.,10.]);
    bears(read(&hollow,&curved(&hollow),&hoop,&curved(&hoop)),4.*PI*PI*big*r);
    // the ring turned about its own axis, and so its seams, is the same ring
    let turned = hoop.moved(&Rigid::turn([0.;3],Z,1.1));
    bears(read(&half,&curved(&half),&turned,&curved(&turned)),2.*PI*PI*big*r);
    let up = moved(&hoop,[0.,0.,1.]);
    let o = off(read(&half,&curved(&half),&up,&curved(&up)));
    assert!(o.gap > 0. && o.gap <= 1.,"{o:?}");
}

/// A curve's length, by its rate.
fn long(c: &Curve,[a,b]: [f64;2]) -> f64 {
    let n = 20000;
    (0..n).map(|k| { let d = c.d1(a+(b-a)*(f64::from(k)+0.5)/f64::from(n)).1; d.iter().map(|x| x*x).sum::<f64>().sqrt() }).sum::<f64>()*(b-a)/f64::from(n)
}

/// **A wall swept along a curve bears in one swept along the same** (#1956): an oval pin in its bore.
#[test]
fn a_swept_wall_bears_on_one_of_its_own_curve() {
    let oval = |a: f64,b: f64| Profile {origin:[0.;3],normal:Z,loops:vec![vec![ProfileEdge::Exact(Curve::Ellipse(Frame::about([0.;3],Z),a,b))]],names:Vec::new()};
    let pin = prism(&oval(12.,7.),0.,30.).unwrap();
    let bed = combined(&block([-30.,-30.,0.],[30.,30.,20.]).unwrap(),&pin,Op::Cut,0.).unwrap();
    let round = long(&Curve::Ellipse(Frame::about([0.;3],Z),12.,7.),[0.,TAU]);
    bears(read(&bed,&curved(&bed),&pin,&curved(&pin)),20.*round);
    // a thinner one is shown to stand clear of the bore
    let thin = prism(&oval(11.5,6.5),0.,30.).unwrap();
    let o = off(read(&bed,&curved(&bed),&thin,&curved(&thin)));
    // (half a unit at the ends of its axes, and nearer between them)
    assert!(o.how == How::Apart && (o.gap-0.481404).abs() < 1e-3,"{o:?}");
}

/// The part of a block below a spline's wall or above it, cut by a sheet swept up that wall, its middle
/// pole `by` off: no extrusion of the curve, but a net of it, each part's of its own length.
fn walled(above: bool,by: f64,[lo,hi]: [f64;2]) -> Brep {
    let a = wall(by);
    let net = Net::of(3,1,a.knots.clone(),vec![0.,0.,1.,1.],a.poles.iter().map(|p| vec![[p[0],p[1],lo-1.],[p[0],p[1],hi+1.]]).collect(),None);
    let block = block([0.,-8.,lo],[20.,8.,hi]).unwrap();
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(net).unwrap(),tolerance(block.size())).unwrap();
    cells.into_iter().find(|c| if above { c.bounds().1[1] > 7. } else { c.bounds().0[1] < -7. }).unwrap()
}
fn wall(by: f64) -> BSpline {
    BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[0.,0.,0.],[5.,1.5,0.],[10.,-1.+by,0.],[15.,1.,0.],[20.,0.,0.]]).unwrap().run_on(5.)
}

/// **Two sheets of one spline bear on each other over the length they share** (#1956), however they stand.
#[test]
fn a_splines_sheet_bears_on_one_of_its_own_curve() {
    let want = 11.*long(&Curve::BSpline(std::sync::Arc::new(wall(0.))),{ let w = wall(0.); let t = |x: f64| {
        let (mut a,mut b) = (w.domain()[0],w.domain()[1]);
        for _ in 0..80 { let m = 0.5*(a+b); if w.point(m)[0] < x { a = m } else { b = m } }
        a
    }; [t(0.),t(20.)] });
    for m in [Rigid::identity(),Rigid::turn([3.,-7.,11.],[1.,2.,0.5],0.7)] {
        let (shaft,hub) = (walled(false,0.,[-12.,12.]).moved(&m),walled(true,0.,[-6.,5.]).moved(&m));
        bears(read(&shaft,&curved(&shaft),&hub,&curved(&hub)),want);
    }
    let shaft = walled(false,0.,[-12.,12.]);
    let up = moved(&walled(true,0.,[-6.,5.]),[0.,0.3,0.]);
    let o = off(read(&shaft,&curved(&shaft),&up,&curved(&up)));
    assert!(o.how == How::Apart && o.gap > 0.2 && o.gap <= 0.3,"{o:?}");
    // past the end of it, they share nothing
    let past = moved(&walled(true,0.,[-6.,5.]),[0.,0.,20.]);
    let o = off(read(&shaft,&curved(&shaft),&past,&curved(&past)));
    assert!(o.how == How::Beside && (o.gap-2.).abs() < 1e-6,"{o:?}");
}

/// Two walls a hair apart that no curve of theirs says are one are not said to bear, nor to stand clear.
#[test]
fn what_is_not_read_is_never_said_to_bear() {
    let (shaft,hub) = (walled(false,0.,[-12.,12.]),walled(true,2e-4,[-6.,5.]));
    let Bearing::Unread(why) = read(&shaft,&curved(&shaft),&hub,&curved(&hub)) else { panic!() };
    assert!(why.contains("neither known to be one surface") && why.contains("nor shown to stand apart"),"{why}");
}

#[test]
fn a_turned_ring_reads_as_a_cut_one() {
    let at = |r: f64,z: f64| [r,0.,z];
    let c = [at(12.,10.),at(25.,10.),at(25.,20.),at(12.,20.)];
    let p = Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![(0..4).map(|k| ProfileEdge::Line {a:c[k],b:c[(k+1)%4]}).collect()],names:Vec::new()};
    let r = revolve(&p,[0.;3],Z,TAU).unwrap();
    let shaft = stepped();
    bears(read(&shaft,&level(&shaft,10.,1.),&r,&level(&r,10.,-1.)),PI*(400.-144.));
}

/// Two solids drawn at random, one standing on the other's level: what their faces share is their common's
/// volume over its depth, each then sunk a unit into the other's plane.
#[test]
fn what_flat_faces_share_is_what_the_boolean_of_their_prisms_makes_of_them() {
    let mut rng = Rng::new(1895);
    let mut some = 0;
    for round in 0..60 {
        let mut one = |z: f64| {
            let mut r = |a: f64,b: f64| a+(b-a)*rng.next();
            let (x,y,w,h,by) = (r(-6.,6.),r(-6.,6.),r(2.,12.),r(2.,12.),r(0.,TAU));
            let b = if r(0.,1.) < 0.3 { prism(&disc([0.,0.,z],Z,w/2.),0.,10.).unwrap() } else {
                let b = block([-w/2.,-h/2.,z],[w/2.,h/2.,z+10.]).unwrap();
                if r(0.,1.) < 0.5 { b } else {
                    combined(&b,&prism(&disc([w/4.,0.,z],Z,h/3.),-1.,11.).unwrap(),Op::Cut,0.).unwrap()
                }
            };
            moved(&b.moved(&Rigid::turn([0.;3],Z,by)),[x,y,0.])
        };
        let (low,high) = (one(0.),one(10.));
        let deep = moved(&high,[0.,0.,-5.]);
        let shared = combined(&low,&deep,Op::Common,0.).unwrap();
        let want = if shared.faces().is_empty() { 0. } else { volume(&shared)/5. };
        let tops = |b: &Brep,z: f64,up: f64| level(b,z,up);
        match read(&low,&tops(&low,10.,1.),&high,&tops(&high,10.,-1.)) {
            Bearing::Bears {area,within,whole} => {
                some += 1;
                assert!(whole && (area-want).abs() <= within+1e-9*want,"{round}: {area} ± {within}, not {want}");
            }
            Bearing::Off(o) => assert!(want == 0. && o.how == How::Beside && o.gap > 0.,"{round}: {o:?}, not {want}"),
            u => panic!("{round}: {u:?}"),
        }
    }
    assert!((20..60).contains(&some),"{some}");
}
