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
/// An equality at either event must reach the
/// general solver. It has no budget here.
#[test]
fn coincident_events_are_not_single_crests() {
    let rod = prism(&disc([0.;3],Z,5.),0.,10.).unwrap();
    let bar = block([4.,-1.,-1.],[12.,1.,1.]).unwrap();
    for gap in [2.*0.25f64.atan(),2.*0.2f64.asin()] {
        let lead = 2.*TAU/(TAU-gap);
        let path = Trajectory::Twist(Screw {origin:[0.;3],axis:Z,ratio:1.,advance:lead});
        let roll = [-3.,13.].map(|h| h*TAU/lead);
        let result = cut_from_within(&rod,&bar,&path,roll,0.002,tolerance(rod.size()),direct());
        assert!(matches!(result,Err(Unbuilt::Budget {stage:Stage::Membership | Stage::Arrangement,..})));
    }
}

/// Integral of 2 r acos(x/r) from x to r.
fn segment(x: f64,r: f64) -> f64 {
    r*r*(x/r).acos()-x*(r*r-x*x).max(0.).sqrt()
}

#[test]
fn both_sides_of_a_closed_band_survive_as_distinct_lumps() {
    let gap = 0.45f64;
    let bar = block([4.,-1.,-1.],[12.,1.,1.]).unwrap();
    let reopened = cut(&bar,10.,2.*TAU/(TAU-gap),1.,Rigid::identity());
    // From the root to the first crest the half-width is acos(4/r).
    // Past the shoulders it is asin(1/r), decreasing to the stock.
    let a = 4./(gap/2.).cos();
    let b = 1./(gap/2.).sin();
    let core = 16.*PI+gap*(a*a-16.)/2.-segment(4.,a);
    let outer = (gap-PI)*(25.-b*b)/2.+segment(1.,5.)-segment(1.,b);

    // The far edge of a bar *inside* the rod splits one angular arc
    // into two. Its gap opens only after the extra turn is consumed.
    let narrow = block([3.,-8.,-1.],[4.,8.,1.]).unwrap();
    let split = cut(&narrow,10.,-18.,1.,Rigid::identity());
    let turn = TAU/9.;
    let c = 4./(turn/2.).cos();
    let primary = 25.*PI-segment(3.,5.)-8.*turn;
    let island = segment(4.,5.)-segment(4.,c)-turn*(25.-c*c)/2.;
    for (b,area) in [(reopened,core+outer),(split,primary+island)] {
        assert_eq!(b.lumps().len(),2);
        assert_eq!(b.shells().len(),2);
        assert!((volume(&b)-10.*area).abs() < 1e-7);
        b.check(tolerance(b.size())).unwrap();
        assert!(b.uses().iter().all(|pair| pair.len() == 2));
    }
}

fn integrate(a: f64,b: f64,f: impl Fn(f64)->f64) -> f64 {
    let h = (b-a)/4096.;
    h*(0..4096).map(|i| f(a+(i as f64+0.5)*h)).sum::<f64>()
}

#[test]
fn a_turn_that_closes_then_reopens_has_an_inner_loop() {
    let corners = [[4.,0.,0.],[6.,2.,0.],[8.,0.,0.],[6.,-2.,0.],[4.,0.,0.]];
    let edges = corners.windows(2).map(|p| ProfileEdge::Line {a:p[0],b:p[1]}).collect();
    let p = Profile {origin:[0.;3],normal:Z,loops:vec![edges],names:Vec::new()};
    let tool = prism(&p,0.,3.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:Z,ratio:1.,advance:0.});
    let b = closed_within(&tool,&path,[0.,TAU-0.45],0.002,1e-7,direct()).unwrap();
    assert_eq!(b.faces().iter().filter(|f| f.loops.len() == 2).count(),2);
    let a = integrate(4.,8.,|r| {
        let s = 2f64.sqrt()*r;
        let half = if r*r < 40. { (4./s).acos()-PI/4. } else { PI/4.-(8./s).acos() };
        r*(TAU-(0.45-2.*half).max(0.))
    });
    assert!((volume(&b)-3.*a).abs() < 1e-5);
}

/// Independent integration of the removed area. Once the crest
/// moves inside the rim, the whole annulus outside it is gone.
fn remaining(lead: f64,x: f64,y: f64) -> f64 {
    let span = (y-x).min(2.);
    let area = |h: f64| {
        let t = h*TAU/lead.abs();
        let r = if t <= TAU-2.*0.8f64.acos() { 5. } else { 4./((TAU-t)/2.).cos() };
        segment(4.,r)+0.5*t*(r*r-16.)+PI*(25.-r*r)
    };
    let mut breaks = [x-1.,x+1.,y-1.,y+1.].map(|z| z.clamp(0.,20.));
    breaks.sort_by(f64::total_cmp);
    500.*PI-breaks.windows(2).map(|z| integrate(z[0],z[1],|t|
        area(span.min(t-x+1.).min(y+1.-t)))).sum::<f64>()
}

#[test]
fn finite_travel_trims_the_rim_and_the_moving_crest() {
    let bar = block([4.,-8.,-1.],[12.,8.,1.]).unwrap();
    let rod = prism(&disc([0.;3],Z,5.),0.,20.).unwrap();
    let mut tilted = Rigid::turn([0.;3],[2.,-1.,4.],0.92);
    tilted.t = [6.,7.,8.];
    for (lead,x,y,faces,curves) in [
        (6.,-2.,10.,8,0),(-6.,10.,23.,8,0),(6.,-0.4,19.6,8,0),
        (2.25,-2.,10.,8,1),(2.25,4.,10.,11,2),(-2.25,4.,10.,11,2),(2.25,4.,5.9,11,2),
    ] {
        let m = if lead > 0. { Rigid::identity() } else { tilted };
        let path = Trajectory::Twist(Screw {origin:m.point([0.;3]),axis:m.vector(Z),ratio:-2.,advance:-2.*lead});
        let roll = [x,y].map(|h| h*TAU/(-2.*lead));
        let b = cut_from_within(&rod.moved(&m),&bar.moved(&m),&path,roll,0.002,1e-7,direct()).unwrap();
        b.check(1e-7).unwrap();
        assert_eq!(b.faces().len(),faces);
        assert_eq!(b.edges().iter().filter(|e| e.curve.kind() == "sheet cut").count(),curves);
        let v = remaining(lead,x,y);
        assert!((volume(&b)-v).abs() < 1e-5,"{} vs {v}",volume(&b));
        if lead == 6. && x == -2. {
            let a: f64 = b.faces().iter().map(|f| area(&b,f)).sum();
            assert!((a-806.9351761).abs() < 1e-6);
        }
    }
}

fn finite(tool: &Brep,lead: f64,x: f64,y: f64,lumps: usize) -> Brep {
    let mut m = Rigid::identity();
    if lead < 0. {
        m = Rigid::turn([0.;3],[1.,2.,3.],1.2);
        m.t = [6.,-4.,8.];
    }
    let rod = prism(&disc([0.;3],Z,5.),0.,20.).unwrap().moved(&m);
    let path = Trajectory::Twist(Screw {origin:m.point([0.;3]),axis:m.vector(Z),ratio:1.,advance:lead});
    let roll = [y,x].map(|h| h*(TAU/lead));
    let b = cut_from_within(&rod,&tool.moved(&m),&path,roll,0.002,1e-7,direct()).unwrap();
    b.check(1e-7).unwrap();
    assert_eq!(b.connected_shells().len(),lumps,"{lead} over {x} to {y}");
    assert_eq!(b.lumps().len(),lumps);
    assert!(b.uses().iter().all(|pair| pair.len() == 2));
    b
}

/// A near support at x0 and n far supports at distance d. The latter
/// leave n circular segments, each clipped by the available angle.
/// Integrate the independent section areas over the travel ramps.
fn split_volume(x0: f64,d: f64,n: f64,lead: f64,x: f64,y: f64) -> f64 {
    let mut levels = [0.,x-1.,x+1.,y-1.,y+1.,20.].map(|z| z.clamp(0.,20.));
    levels.sort_by(f64::total_cmp);
    levels.windows(2).map(|z| integrate(z[0],z[1],|t| {
        let w = TAU*((t+1.).min(y)-(t-1.).max(x))/lead.abs();
        if w <= 0. { return 25.*PI }
        let r = if w <= TAU-2.*(x0/5.).acos() { 5. } else { x0/((TAU-w)/2.).cos() };
        let core = PI*r*r-segment(x0,r)-w*(r*r-x0*x0)/2.;
        if w >= 2.*(d/5.).acos() { return core }
        let c = d/(w/2.).cos();
        core+n*(segment(d,5.)-segment(d,c)-w*(25.-c*c)/2.)
    })).sum()
}

#[test]
fn a_split_can_rejoin_at_a_stop_or_leave_separate_end_pieces() {
    let bar = block([3.,-8.,-1.],[4.,8.,1.]).unwrap();
    for (lead,x,y,lumps) in [
        (18.,4.,10.,1),(-18.,-2.,10.,1),(18.,-0.4,19.6,2),
        (-6.,-0.08,20.08,3),(6.,-0.8,20.8,1),(TAU,1.,19.,3),
        (2.35,4.,10.,1),(-6.,4.,5.65,1),
    ] {
        let b = finite(&bar,lead,x,y,lumps);
        let expected = split_volume(3.,4.,1.,lead,x,y);
        assert!((volume(&b)-expected).abs() < 1e-5,"{} vs {expected}",volume(&b));
        if lead == 18. && x == 4. {
            assert!(b.edges().iter().any(|e| e.curve.kind() == "sheet cut"));
            cad_kernel::step::write(&b,"split",1e-7,cad_kernel::step::Fit::Exact).unwrap();
            assert!(!cad_kernel::mesh::mesh(&b,0.01,0.25).unwrap().tris.is_empty());
        }
    }
}

#[test]
fn three_simultaneous_splits_share_the_stop_in_angular_order() {
    let d = 4.72;
    let y = |x| (d-x*0.8f64.cos())/0.8f64.sin();
    let corners = [[2.,-y(2.),-1.],[d,-y(d),-1.],[d,y(d),-1.],[2.,y(2.),-1.],[2.,-y(2.),-1.]];
    let edges = corners.windows(2).map(|w| ProfileEdge::Line {a:w[0],b:w[1]}).collect();
    let p = Profile {origin:[0.,0.,-1.],normal:Z,loops:vec![edges],names:Vec::new()};
    let tool = prism(&p,0.,2.).unwrap();
    for (turn,x,y,lumps) in [(0.3,4.,10.,1),(0.3,-0.1,20.1,4),(0.9,-0.1,20.1,7)] {
        let lead = -2.*TAU/turn;
        let b = finite(&tool,lead,x,y,lumps);
        let expected = split_volume(2.,d,3.,lead,x,y);
        assert!((volume(&b)-expected).abs() < 1e-5);
    }
}

/// The crest crosses a polygon corner on each ramp. Two disjoint
/// sections at mid-stroke join up again near each end of the cut.
#[test]
fn a_reopened_band_joins_the_core_through_the_travel_ramps() {
    let bar = block([4.,-1.,-1.],[12.,1.,1.]).unwrap();
    let rate = (TAU-0.45)/2.;
    let b = finite(&bar,TAU/rate,4.,10.,1);
    // Use r² = 16 + t². Integrate the occupied angle first in
    // height over two ramps of length 2 and a plateau of length 4.
    let area = |t: f64| {
        let angle = 2.*(t.min(1.)/(16.+t*t).sqrt()).asin();
        let h = ((TAU-angle)/rate).min(2.);
        t*(2.*(angle*h+rate*h*h/2.+TAU*(2.-h))+4.*(angle+2.*rate).min(TAU))
    };
    let v = 500.*PI-integrate(0.,1.,area)-integrate(1.,3.,area);
    assert!((volume(&b)-v).abs() < 1e-5);
}
