//! Direct incidence from angular orbit intervals, with no arrangement
//! or membership budget to recover a missing edge.
use cad_kernel::build::{block,disc,prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,Rigid,Surface};
use cad_kernel::graph::cut_from_within;
use cad_kernel::props::{area,volume};
use cad_kernel::swept::closed::{closed_within,Unbuilt};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::meter::{Budget,Stage};
use cad_kernel::util::space::distance;
use std::f64::consts::{PI,TAU};

const Z: [f64;3] = [0.,0.,1.];

fn direct() -> Budget {
    Budget::UNLIMITED.with(Stage::Arrangement,0).with(Stage::Membership,0)
}

fn check(body: &Brep,faces: usize,v: f64) {
    assert_eq!(body.faces().len(),faces);
    assert_eq!(body.shells().len(),1);
    assert!(body.uses().iter().all(|pair| pair.len() == 2 && pair[0].face != pair[1].face));
    body.check(tolerance(body.size())).unwrap();
    assert!((volume(body)-v).abs() < 1e-9*v,"{} against {v}",volume(body));
}

fn cut(bar: &Brep,length: f64,lead: f64,ratio: f64,m: Rigid) -> Brep {
    let rod = prism(&disc([0.;3],Z,5.),0.,length).unwrap().moved(&m);
    let path = Trajectory::Twist(Screw {origin:m.point([0.;3]),axis:m.vector(Z),ratio,advance:lead*ratio});
    let roll = [length+3.,-3.].map(|h| h*TAU/(lead*ratio));
    cut_from_within(&rod,&bar.moved(&m),&path,roll,0.002,tolerance(rod.size()),direct()).unwrap()
}

/// A wide cutter leaves a crest on the stock, a short one changes
/// generators twice, and a fine pitch leaves one shared sharp edge.
/// These are the independent section integrals from BRepBench.
#[test]
fn the_gap_decides_the_crest_and_the_corner_rails() {
    for (root,w,h,lead,faces,v,a) in [
        (4.,8.,1.,6.,6,1300.5502131828668,821.1671555638915),
        (4.,1.5,1.,6.,8,1326.8635603592684,882.290972524117),
        (4.5,8.,0.45,1.,5,1276.7029992078067,916.120396487611),
    ] {
        let tool = block([root,-w,-h],[12.,w,h]).unwrap();
        let b = cut(&tool,20.,lead,1.,Rigid::identity());
        check(&b,faces,v);
        let actual: f64 = b.faces().iter().map(|f| area(&b,f)).sum();
        assert!((actual-a).abs() < 1e-8*a,"{actual} against {a}");
        assert_eq!(b.faces().iter().filter(|f| matches!(f.surface,Surface::Cylinder(..))).count(),
            if faces == 5 { 1 } else { 2 });
        if faces == 5 {
            // The long root cylinder must stay analytic through STEP.
            let step = cad_kernel::step::write(&b,"thread",tolerance(b.size()),cad_kernel::step::Fit::Exact).unwrap();
            assert_eq!(step.matches("CYLINDRICAL_SURFACE(").count(),1);
            assert!(!cad_kernel::mesh::mesh(&b,0.01,0.25).unwrap().tris.is_empty());
        }
    }
}

/// Unequal shoulders switch generators at different radii. Before
/// closure the removed area is the polygon clipped to the disc plus
/// the angular extension integrated over the annulus.
#[test]
fn tilted_asymmetric_cutter_with_either_hand() {
    let mut m = Rigid::turn([0.;3],[1.,2.,3.],1.2);
    m.t = [6.,-4.,8.];
    let tool = block([4.,-1.,-0.7],[9.,2.,0.5]).unwrap();
    let integral = |y: f64| (y*(25.-y*y).sqrt()+25.*(y/5.).asin())/2.-4.*y;
    for lead in [-6f64,4.5,12.] {
        for ratio in [-2.,0.7] {
            let extension = TAU*1.2/lead.abs();
            let a = 25.*PI-integral(1.)-integral(2.)-extension*4.5;
            let b = cut(&tool,8.7,lead,ratio,m);
            check(&b,8,8.7*a);
            // Volume alone cannot distinguish the wrong hand or phase.
            // Check both shoulder helices halfway up the rotated rod.
            let [u,v] = [4.35-0.5,4.35+0.7].map(|h| TAU*h/lead);
            for (y,t) in [(-1.,u.min(v)),(2.,u.max(v))] {
                let p = m.point(Rigid::turn([0.;3],Z,t).point([4.,y,4.35]));
                assert!(b.edges().iter().any(|e| {
                    let mid = e.point(0.5*(e.t[0]+e.t[1]),b.vertices());
                    distance(mid,p) < 1e-9
                }));
            }
        }
    }
    // Occupied through a full pitch at every radius past the root.
    let body = cut(&tool,8.7,1.,1.,m);
    body.check(tolerance(body.size())).unwrap();
    assert!((volume(&body)-8.7*16.*PI).abs() < 1e-7);
}

/// A non-rectangular prism, with both chains beginning at a vertex.
/// At every radius the occupied arc grows by exactly a quarter turn.
#[test]
fn a_prism_turns_by_its_angular_endpoints() {
    let corners = [[4.,0.,0.],[6.,2.,0.],[8.,0.,0.],[6.,-2.,0.],[4.,0.,0.]];
    let edges = corners.windows(2).map(|p| ProfileEdge::Line {a:p[0],b:p[1]}).collect();
    let p = Profile {origin:[0.;3],normal:Z,loops:vec![edges],names:Vec::new()};
    let tool = prism(&p,0.,3.).unwrap();
    for ratio in [-1.,1.] {
        let path = Trajectory::Twist(Screw {origin:Frame::WORLD.o,axis:Z,ratio,advance:0.});
        let b = closed_within(&tool,&path,[0.2+PI/2.,0.2],0.002,1e-7,direct()).unwrap();
        check(&b,8,3.*(8.+12.*PI));
    }
}

/// After the first shoulder, one endpoint runs on y = -1 while the
/// other still runs on x = 4. In the lower endpoint's frame the latter
/// line has turned by minus the gap. They give exactly one crest rail.
#[test]
fn the_crest_can_follow_a_change_of_generator() {
    let tool = block([4.,-1.,-0.9],[12.,8.,0.9]).unwrap();
    let b = cut(&tool,10.,2.,1.,Rigid::identity());
    let gap = TAU/10.;
    let x = (4.-gap.sin())/gap.cos();
    let p = Rigid::turn([0.;3],Z,PI*(5.-0.9)).point([x,-1.,5.]);
    assert_eq!(b.faces().len(),6);
    let crest = b.edges().iter().filter(|e| {
        distance(e.point(0.5*(e.t[0]+e.t[1]),b.vertices()),p) < 1e-9
    });
    assert_eq!(crest.count(),1);
}

/// The width increases to 2 atan(1/4) then decreases to 2 asin(1/5).
/// A second crossing, or an equality at either event, must reach the
/// general solver. It has no budget here.
#[test]
fn reopening_and_coincident_events_are_not_single_crests() {
    let rod = prism(&disc([0.;3],Z,5.),0.,10.).unwrap();
    let bar = block([4.,-1.,-1.],[12.,1.,1.]).unwrap();
    for gap in [0.45,2.*0.25f64.atan(),2.*0.2f64.asin()] {
        let lead = 2.*TAU/(TAU-gap);
        let path = Trajectory::Twist(Screw {origin:[0.;3],axis:Z,ratio:1.,advance:lead});
        let roll = [-3.,13.].map(|h| h*TAU/lead);
        let result = cut_from_within(&rod,&bar,&path,roll,0.002,tolerance(rod.size()),direct());
        assert!(matches!(result,Err(Unbuilt::Budget {stage:Stage::Membership | Stage::Arrangement,..})));
    }
}
