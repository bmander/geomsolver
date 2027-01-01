//! **A foot whose rib ends all but flush with the barrel it stands on** (#1886): the ball rolled on
//! past the rib's end never clears it, going round over the rib's end and back through it, so no
//! section cuts the run off there. The refusal is the end face's, and how far it stands off the
//! barrel; a rib whose end stands clear of the barrel, or is buried in it, is rounded.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::{roll,PAST_END};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::{About,KernelError};

/// A barrel of radius 40 along x, and on it a rib 8 thick, its top from (40, 80) down to `end`, its
/// top's two edges rounded by `rim`.
fn body(end: [f64;2],rim: f64) -> Brep {
    let circle = ProfileEdge::Arc {frame:Frame::new([0.;3],[1.,0.,0.],[0.,0.,-1.]),r:40.,span:None};
    let mut nose = prism(&Profile {origin:[0.;3],normal:[1.,0.,0.],loops:vec![vec![circle]],names:vec![]},0.,140.).unwrap();
    nose.rename_faces(|i,n| *n = format!("nose {i} {n}").into());
    let p = [[40.,0.,0.],[end[0],0.,0.],[end[0],0.,end[1]],[40.,0.,80.]];
    let sides = (0..4).map(|i| ProfileEdge::Line {a:p[i],b:p[(i+1)%4]}).collect();
    let mut rib = prism(&Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![sides],
        names:vec![["foot","end","top","back"].map(String::from).to_vec()]},-4.,4.).unwrap();
    rib.rename_faces(|_,n| *n = format!("rib {n}").into());
    if rim > 0. {
        for y in [-4.,4.] {
            let round = roll(&rib,[0.5*(40.+end[0]),y,0.5*(80.+end[1])],rim,tolerance(rib.size())).unwrap();
            let mut p = round.piece; p.rename_faces(|_,n| *n = format!("rim {y} {n}").into());
            rib = combined(&rib,&p,Op::Cut,0.).unwrap();
        }
    }
    combined(&nose,&rib,Op::Union,0.).unwrap()
}

/// The ball of 2 rolled along the edge of `b` between the barrel and the face `on`, where it is
/// nearest the rib's end.
fn foot(b: &Brep,on: &str) -> Result<(),KernelError> {
    let at: V = b.edges().iter().enumerate().filter(|(i,_)| {
        let of = |s: &str| b.faces().iter().any(|f| f.name.to_string().starts_with(s)
            && f.loops.iter().flatten().any(|c| c.edge.index() == *i));
        of("nose") && of(on)
    }).map(|(_,e)| e.point(0.5*(e.t[0]+e.t[1]),b.vertices())).max_by(|p,q| p[0].total_cmp(&q[0])).unwrap();
    roll(b,at,2.,tolerance(b.size())).map(|_| ())
}

/// The rib's end flush on the barrel: each of the crease's runs, either side, is refused by the end,
/// whose highest edge is the top's, `40 − √(40² − y²)` off the barrel out to its rounds and a hair past.
#[test]
fn a_foot_ending_on_a_flush_face_is_refused_by_that_face() {
    let b = body([100.,40.],2.);
    for on in ["rim -4 round","rim 4 round","rib near","rib far"] {
        let e = foot(&b,on).unwrap_err();
        assert!(e.msg.contains("cannot roll on past where `rib end` cuts its run off"),"{on}: {e}");
        assert!(e.msg.contains("stands no more than 0.05"),"{on}: {e}");
        assert!(!e.msg.contains("section"),"{on}: {e}");
        let [About::Face(f)] = e.about[..] else { panic!("{on}: about {:?}",e.about) };
        assert_eq!(b.faces()[f].name.to_string(),"rib end","{on}");
        assert_eq!(e.phase,Some(PAST_END),"{on}");
    }
}

/// The top's rounds all but meeting (3.9 of its half width of 4), what is left of the end is a hair of a
/// face, and the crease comes to it along it: refused by that face too.
#[test]
fn a_foot_coming_along_a_flush_end_is_refused_by_that_face() {
    let e = foot(&body([100.,40.],3.9),"rim -4 round").unwrap_err();
    assert!(e.msg.contains("its crease comes there along `rib end`"),"{e}");
    assert_eq!(e.phase,Some(PAST_END));
}

/// The end standing 2 proud of the barrel, or 10 inside it, the slope all but kept: rolled.
#[test]
fn a_foot_whose_ribs_end_stands_clear_or_is_buried_is_rolled() {
    for end in [[97.,42.],[115.,30.]] {
        let b = body(end,2.);
        for on in ["rim -4 round","rim 4 round","rib near","rib far"] {
            foot(&b,on).unwrap_or_else(|e| panic!("{end:?} {on}: {e}"));
        }
    }
}

/// Whether the piece rolled along the foot of `b` nearest `at` is one a ball of `r` leaves: something,
/// between the contacts' own faces, on the crease's side of the rib alone, and joined to the body by the
/// Boolean with as much added as it holds. Its error otherwise.
fn right(b: &Brep,at: V,r: f64) -> Result<f64,String> {
    let x = roll(b,at,r,tolerance(b.size())).map_err(|e| { assert!(!e.msg.is_empty()); String::new() })?;
    let p = &x.piece;
    if p.faces().is_empty() { return Err("a piece of nothing".into()) }
    // the rib is symmetric about `y = 0` and no foot along its side reaches over its middle
    let over = p.edges().iter().any(|e| (0..=16).any(|i| e.point(e.t[0]+(e.t[1]-e.t[0])*i as f64/16.,p.vertices())[1]*at[1] < 0.));
    if at[1].abs() > 1. && over { return Err("a piece over the rib's middle".into()) }
    // (nor is any of it cut to less than the crease it runs along)
    let along = |k: usize| { let e = &b.edges()[x.chain[0]]; e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,b.vertices()) };
    let holds = |c: V| (0..p.edges().len()).any(|i| { let e = &p.edges()[i]; (0..=512).any(|k| {
        let q = e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/512.,p.vertices());
        (0..3).map(|j| (q[j]-c[j]).powi(2)).sum::<f64>().sqrt() < 0.5 }) });
    if !(1..8).all(|k| holds(along(k))) { return Err("a piece short of its crease".into()) }
    let u = combined(b,p,Op::Union,0.).map_err(|e| format!("a piece that does not join: {e}"))?;
    let (own,added) = (volume(p),volume(&u)-volume(b));
    if (own-added).abs() > 1e-6*volume(b) { return Err(format!("a piece of {own} that adds {added}")) }
    Ok(own)
}

/// Every edge of `b` between the barrel and the rib but its back's: a point of each.
fn feet(b: &Brep) -> Vec<(String,V)> {
    b.edges().iter().enumerate().filter_map(|(i,e)| {
        let named = |s: &str| b.faces().iter().map(|f| (f.name.to_string(),f)).find(|(n,f)| n.starts_with(s)
            && f.loops.iter().flatten().any(|c| c.edge.index() == i)).map(|(n,_)| n);
        named("nose")?;
        named("ri").filter(|n| n != "rib back").map(|n| (n,e.point(0.5*(e.t[0]+e.t[1]),b.vertices())))
    }).collect()
}

/// **A ball that rolls on over the rib's end and back is refused, never built** (#1906): the end 0.05,
/// 0.2 and 0.25 proud of the barrel under a ball of 2 (over whose nose it was built to past the rib's
/// middle, a piece the union refused, or took), and other balls, slopes and rounds of the top. What is
/// built is right, and what is not is refused; the rib's own end, lower than the ball touches it, whose
/// run its top's rounds cut to nothing or to a wedge of it, is never a piece of nothing, nor of that wedge.
#[test]
fn a_foot_round_a_low_rib_is_right_or_refused() {
    for (end,rim,r) in [([100.,40.],3.5,2.),([100.,40.05],2.,2.),([100.,40.2],2.,2.),([100.,40.25],2.,2.),([100.,40.5],2.,2.),
        ([100.,40.3],3.5,2.),([100.,40.45],3.5,2.),([90.,40.1],1.,1.5),([70.,40.3],2.,2.),([130.,40.15],3.,1.)] {
        let b = body(end,rim);
        for (on,at) in feet(&b) {
            if let Err(why) = right(&b,at,r) { assert!(why.is_empty(),"{end:?}, rounded {rim}, {on} by {r}: {why}") }
        }
    }
}

/// The one refused by its end is told so, whichever run it is asked of (#1906).
#[test]
fn a_ball_come_back_over_a_low_end_is_refused_by_that_end() {
    for z in [40.05,40.2,40.25] {
        let b = body([100.,z],2.);
        for on in ["rim -4 round","rim 4 round","rib near","rib far"] {
            let e = foot(&b,on).unwrap_err();
            assert!(e.msg.contains("it turns back over `rib end`"),"{z} {on}: {e}");
            let [About::Face(f)] = e.about[..] else { panic!("{z} {on}: about {:?}",e.about) };
            assert_eq!(b.faces()[f].name.to_string(),"rib end","{z} {on}");
        }
        let e = foot(&b,"rib end").unwrap_err();
        assert!(e.msg.contains("is larger than") && e.msg.contains("`rib end`") && e.msg.contains("ending there lower than it touches them"),
            "{z}: {e}");
    }
}

/// The end 0.5 proud, its sides' feet are rolled as they were (#1906): the ball clears the end there.
#[test]
fn a_foot_along_a_rib_half_proud_is_rolled_to_its_end() {
    let b = body([100.,40.5],2.);
    for (on,at) in feet(&b).into_iter().filter(|(n,_)| n != "rib end") {
        let v = right(&b,at,2.).unwrap_or_else(|e| panic!("{on}: {e}"));
        assert!((v-36.38621).abs() < 1e-4,"{on}: {v}");
    }
}
