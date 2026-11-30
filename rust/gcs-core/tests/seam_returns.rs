//! **A meeting that leaves a face's seam and comes back to it from the same side** (brep-bench's
//! `boolean/skew-cylinders-united` and `boolean/plate-cross-drilled-through-its-holes`, refused
//! with "a cylinder has a hole in no piece"). Two rods crossing askew meet in a loop that may cross
//! one's seam twice, its two stretches between the crossings each leaving the seam and coming back
//! to it on one side, one of them two hundred degrees round. An edge's curve is read on a periodic
//! face on the branch nearest the line between its ends' parameters (`Pcurve::Inverse`), which
//! for a stretch whose ends are both at `u = 2π` is the line `u = 2π` itself: past half a period
//! from it the stretch read a period off, and the piece it bounds with the seam turned inside out.
//! So a meeting's stretch is laid as edges each within reach of its chord on both surfaces
//! (`boolean::unstrayed`), cut at its middle where it strays. Each Boolean, either way round and
//! with the second rod turned about the first's axis so that the seam falls across its loop in
//! different places (and in none), is held to the closed form of what the rods share (`common::rounds::rods_shared`).
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{block,disc,prism};
use gcs_core::brep::props::volume;
use gcs_core::space::{cross,dot,unit};
use gcs_core::brep::topo::Brep;
use gcs_core::brep::geom::V;
use std::f64::consts::PI;

use crate::brep::total_area;
use crate::common::rounds::rods_shared;


/// `p` turned by `phi` about the z axis.
fn turned(p: V,phi: f64) -> V { let (s,c) = phi.sin_cos(); [c*p[0]-s*p[1],s*p[0]+c*p[1],p[2]] }

/// brep-bench's skew cylinders, the askew one turned `phi` about the upright one's axis: radius 7.5
/// and 30 long each, the first on the z axis from −15 to 15, the second from `(−10, −8, 5)` along
/// `(6, 3, −1)`, about 2.68 beside the z axis. Neither's ends reach the other, so what they share is
/// what the two infinite rods share.
fn skew(phi: f64) -> (Brep,Brep,f64) {
    let r = 7.5;
    let upright = prism(&disc([0.,0.,-15.],[0.,0.,1.],r),0.,30.).unwrap();
    let (o,d) = (turned([-10.,-8.,5.],phi),unit(turned([6.,3.,-1.],phi)));
    let askew = prism(&disc(o,d,r),0.,30.).unwrap();
    // the lean between the axes and their gap along the common normal
    let n = cross([0.,0.,1.],d);
    let theta = dot([0.,0.,1.],d).abs().acos();
    let e = dot(o,n)/dot(n,n).sqrt();
    (upright,askew,rods_shared(r,r,theta,e))
}

/// Every Boolean of `a` and `b` either way round, valid, its volume `common`'s closed form's.
fn held(a: &Brep,b: &Brep,common: f64,what: &str) {
    let (va,vb) = (volume(a),volume(b));
    for (x,y,vx,vy) in [(a,b,va,vb),(b,a,vb,va)] {
        for (op,want) in [(Op::Union,vx+vy-common),(Op::Cut,vx-common),(Op::Common,common)] {
            let out = combined(x,y,op,0.).unwrap_or_else(|m| panic!("{what}, {op:?}: {m}"));
            out.check(1e-8).unwrap_or_else(|m| panic!("{what}, {op:?}: {m}"));
            let v = volume(&out);
            assert!((v-want).abs() <= 1e-9*want,"{what}, {op:?}: {v} against {want} ({:.1e})",(v-want)/want);
        }
    }
}

/// brep-bench's case itself, its union's volume and area those the bench holds it to (its area
/// by OCCT and springrep, its volume the closed form's).
#[test]
fn skew_cylinders_united() {
    let (a,b,common) = skew(0.);
    let out = combined(&a,&b,Op::Union,0.).unwrap();
    out.check(1e-8).unwrap();
    let v = volume(&out);
    let want = 2.*PI*7.5*7.5*30.-common;
    assert!((v-want).abs() <= 1e-9*want,"{v} against {want}");
    assert!((v-8611.242298419767).abs() <= 1e-9*v,"{v}");
    let s = total_area(&out);
    assert!((s-2677.0046350628654).abs() <= 1e-8*s,"{s}");
}

/// The askew rod turned about the upright one's axis, a twelfth of a turn at a time, and a hair
/// either side of the bench's place: the seam crossing its loop twice wherever it falls, or not at
/// all. Every Boolean either way round.
#[test]
fn skew_cylinders_turned_about_the_seam() {
    let phis: Vec<f64> = (0..12).map(|k| k as f64*PI/6.).chain([1e-3,-1e-3,0.3,-0.3]).collect();
    for phi in phis {
        let (a,b,common) = skew(phi);
        held(&a,&b,common,&format!("turned {phi:.4}"));
    }
}

/// brep-bench's plate cross-drilled through its holes: 14 × 8 × 4, drilled down by two holes of
/// radius 1.25 at `(3.5, 4)` and `(10.5, 4)`, then bored along x by radius 1.4 on `y = 4.5, z = 2`,
/// 0.5 beside the holes' axes. The bore's wall crosses each hole's seam (its `+x` line) and comes
/// back; what it takes from the plate is the plate's less what it shares with each hole, the rods'
/// closed form (the hole runs past the bore's height either side).
#[test]
fn plate_cross_drilled_through_its_holes() {
    let mut plate = block([0.;3],[14.,8.,4.]).unwrap();
    for x in [3.5,10.5] {
        let drill = prism(&disc([x,4.,-1.],[0.,0.,1.],1.25),0.,6.).unwrap();
        plate = combined(&plate,&drill,Op::Cut,0.).unwrap();
    }
    let bore = prism(&disc([-1.,4.5,2.],[1.,0.,0.],1.4),0.,16.).unwrap();
    let out = combined(&plate,&bore,Op::Cut,0.).unwrap();
    out.check(1e-8).unwrap();
    let v = volume(&out);
    let want = 14.*8.*4.-2.*PI*1.25*1.25*4.-PI*1.4*1.4*14.+2.*rods_shared(1.25,1.4,PI/2.,0.5);
    assert!((v-want).abs() <= 1e-9*want,"{v} against {want}");
    assert!((v-343.8423283088112).abs() <= 1e-9*v,"{v}");
    let s = total_area(&out);
    assert!((s-501.599810538018).abs() <= 1e-8*s,"{s}");
}
