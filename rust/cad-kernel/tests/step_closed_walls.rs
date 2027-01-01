//! **A wall closed round is written over the period its face lies on** (contract/step-written.md):
//! a face stands on any period of its surface, and the net fitted to a loft's or a face family's
//! wall runs over the first. A spring's wire, its seam's foot found a rounding short of the seam and
//! walked on from there, lay on `[1, 2]` of a net the file held to `[0, 1]`: its seam's far side was
//! written at 2, a whole width off the sheet, which a reader takes to be on it only where it knows
//! the net closes round.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism,screwed};
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::offset::{grown,shrunk,Join};
use cad_kernel::props::volume;
use cad_kernel::step::{write,Fit};
use cad_kernel::step_check::{verify,Solid};
use cad_kernel::step_read::read;
use cad_kernel::topo::{Brep,FaceId,Pcurve};
use cad_kernel::util::space::{norm,scale,sub};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// A wire of radius 1.5 wound a turn about `z`, 10 off it and rising 5.
fn coil() -> Brep {
    screwed(&disc([10.,0.,0.],[0.,20.*PI,5.],1.5),[0.;3],[0.,0.,1.],TAU,5.).unwrap()
}

/// A horn: discs of radius `2 + s + s²` at the height `3 s`, `s` from 0 to 1.
fn horn() -> Brep {
    let at = vec![NODES.map(|t| (t+1.)/2.)];
    let nodes = at[0].iter().map(|&s| { let r = 2.+s+s*s; vec![0.,0.,3.*s, r,0.,0., 0.,r,0., TAU] }).collect();
    let sheet = Sheet::new(Run::Round,Arc::new(Stations::new(vec![[0.,1.]],at).unwrap()),nodes,true).unwrap();
    cad_kernel::family(&[vec![Wall {sheet:Arc::new(sheet),name:"horn".into()}]],0.,None).unwrap()
}

/// `b` with each face closed round its surface's `u` read `by` periods on, nothing moved in space.
fn on_period(b: &Brep,by: f64) -> Brep {
    let mut o = b.clone().edit();
    for (fi,f) in b.faces().iter().enumerate() {
        let Some(p) = f.surface.periods()[0] else { continue };
        let mut f = f.clone();
        for c in f.loops.iter_mut().flatten() {
            let (Pcurve::Line {a,b} | Pcurve::Inverse {a,b}) = &mut c.pcurve else { panic!("a curve of its own") };
            for q in [a,b] { q[0] += by*p; }
        }
        o.set_face(FaceId::new(fi),f);
    }
    o.finish()
}

/// Each wall written from its face read on every period near the first, a rounding short of one among
/// them: the file its check's, and read back as the closed form (Pappus's; `3π ∫ (2 + s + s²)² ds`).
#[test]
fn a_wall_closed_round_is_written_on_the_period_its_face_lies_on() {
    for (name,b,kind,want) in [
        ("a coil",coil(),"blend",2.25*PI*(20.*PI).hypot(5.)),
        ("a horn",horn(),"family",25.1*PI),
    ] {
        assert!(b.faces().iter().any(|f| f.surface.kind() == kind),"{name}'s wall is no {kind}");
        // (a rounding short of a period, as a foot found beside the seam starts a face, and whole)
        for by in [0.,1.-1.7e-15,1.,-1.,-3.,1e-9,-1e-9] {
            let who = format!("{name}, {by} periods on");
            let on = on_period(&b,by);
            on.check(1e-7).unwrap_or_else(|e| panic!("{who}: {e}"));
            let text = write(&on,"wall",1e-4,Fit::Exact).unwrap_or_else(|e| panic!("{who}: {e}"));
            verify(&text,&Solid::of(&on)).unwrap_or_else(|e| panic!("{who}: {e}"));
            let v: f64 = read(&text).unwrap_or_else(|e| panic!("{who}: {e}")).iter().map(|r| volume(&r.brep)).sum();
            assert!((v-want).abs() < 1e-5*want,"{who}: read back as {v}, not {want}");
        }
    }
}

/// **An edge along the side a written wall closes on is told its side** (#1933): a horn cut in two
/// down its seam, each half a face from the seam round to the far side, and each half's edge along
/// the seam no seam of the face's — one use, its net's two sides one place. Written with no pcurve,
/// a reader had nothing to say which side it is at.
#[test]
fn an_edge_along_the_side_a_wall_closes_on_is_written_with_its_side() {
    let want = 25.1*PI/2.;
    for side in [[[-5.,0.,-1.],[5.,5.,4.]],[[-5.,-5.,-1.],[5.,0.,4.]]] {
        let half = combined(&horn(),&block(side[0],side[1]).unwrap(),Op::Common,0.).unwrap();
        assert!((volume(&half)-want).abs() < 1e-5*want,"{side:?}: {} built",volume(&half));
        let cut = &half;
        let along: Vec<usize> = cut.faces().iter().filter(|f| f.surface.kind() == "family").flat_map(|f| {
            let p = f.surface.periods()[0].unwrap();
            f.loops.iter().flatten().filter(move |c| {
                let e = &cut.edges()[c.edge.index()];
                let u = c.pcurve.at(0.5*(e.t[0]+e.t[1]),e,&f.surface,cut.vertices())[0]/p;
                (u-u.round()).abs() < 1e-9
            })
        }).map(|c| c.edge.index()).collect();
        assert_eq!(along.len(),1,"{side:?}: the half's edges along the seam");
        for by in [0.,1.,-1.] {
            let on = on_period(&half,by);
            let text = write(&on,"half",1e-4,Fit::Exact).unwrap();
            verify(&text,&Solid::of(&on)).unwrap_or_else(|e| panic!("{side:?}, {by}: {e}"));
            // (a pcurve on the wall, and the same edge's on the cut's plane)
            assert!(text.matches("= PCURVE(").count() >= 2,"{side:?}, {by}: the edge's side is not written");
            let v: f64 = read(&text).unwrap_or_else(|e| panic!("{side:?}, {by}: {e}")).iter().map(|r| volume(&r.brep)).sum();
            assert!((v-want).abs() < 1e-5*want,"{side:?}, {by}: read back as {v}, not {want}");
        }
    }
}

/// **A plate's leaning holes, grown and shrunk, are read back** (#1933): the tube about each rim is a
/// wall closed round, its net ended where a face's edge runs, and the reader walks it on a sheet
/// put end to end with itself, whose joint is the net's own end to the last bit. The holes' axes lean
/// one way and two, drawn up and down; the volume read back is the one built.
#[test]
fn a_plate_with_a_leaning_hole_grown_is_read_back() {
    for (foot,to,d) in [([20.,10.,-10.],[26.,10.,30.],1.),([26.,10.,30.],[20.,10.,-10.],1.),([20.,10.,-10.],[26.,10.,30.],3.),
        ([20.,10.,-10.],[26.,10.,30.],-1.),([20.,14.,-10.],[19.,28.,30.],1.),([20.,18.,-10.],[17.,28.,30.],2.),
        ([20.,19.,-10.],[24.,16.,30.],1.),([20.,19.,-10.],[24.,16.,30.],-0.5)] {
        let who = format!("{foot:?} to {to:?} by {d}");
        let v = sub(to,foot);
        let a = scale(v,1./norm(v));
        let hole = prism(&disc(foot,a,4.),-10.,60.).unwrap();
        let part = combined(&block([0.;3],[40.,40.,20.]).unwrap(),&hole,Op::Cut,0.).unwrap();
        let g = if d > 0. { grown(&part,d,Join::Round) } else { shrunk(&part,-d,Join::Round) }.unwrap_or_else(|e| panic!("{who}: {e}"));
        let built = volume(&g);
        let text = write(&g,"plate",1e-4,Fit::Exact).unwrap_or_else(|e| panic!("{who}: {e}"));
        let back: f64 = read(&text).unwrap_or_else(|e| panic!("{who}: {e}")).iter().map(|r| volume(&r.brep)).sum();
        assert!((back-built).abs() <= 1e-6*built,"{who}: read back as {back}, not {built}");
    }
}
