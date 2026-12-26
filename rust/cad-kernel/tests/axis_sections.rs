//! A cutter's section where the cutter is solid at its own axis and not a whole turn about it
//! (`section::Sectioned::of_boundary`, #699).

use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,revolve,sphere,Profile,ProfileEdge};
use cad_kernel::geom::Frame;
use cad_kernel::query::{Located,Place};
use cad_kernel::section::Sectioned;
use cad_kernel::swept::cutter::Cutter;
use cad_kernel::topo::Brep;
use std::f64::consts::TAU;

type V = [f64;3];

/// The profile of straight steps through `at` in the half-plane y = `y`, turned about the vertical
/// through `[x, y]`.
fn turned_about([x,y]: [f64;2],at: &[[f64;2]]) -> Brep {
    let p = |k: usize| { let [r,z] = at[k%at.len()]; [x+r,y,z] };
    let edges = (0..at.len()).map(|k| ProfileEdge::Line {a:p(k),b:p(k+1)}).collect();
    revolve(&Profile {origin:[x,y,0.],normal:[0.,-1.,0.],loops:vec![edges],names:Vec::new()},[x,y,0.],[0.,0.,1.],TAU).unwrap()
}
fn turned(at: &[[f64;2]]) -> Brep { turned_about([0.;2],at) }

/// A bar of radius `r` about the vertical through `[x, y]`, from `z` up to `top`.
fn bar([x,y]: [f64;2],r: f64,z: f64,top: f64) -> Brep { prism(&disc([x,y,z],[0.,0.,1.],r),0.,top-z).unwrap() }

/// The cutters read: a cone under a cylinder, solid to their axis, grooved up from below by a bar
/// beside it; the same from a ring, open there; a cylinder a bar cuts at mid-height in two by a slot
/// its axis passes above and below; one bored blind off its axis; one a bar is taken right through,
/// off its axis and across it; and one with a countersink and with a ball's hollow, each beside its axis,
/// then across it. And a ring of wire bored through, whose bore's rims are crooked: read at a few places
/// along each, the bore's wall came short of the ring at half-planes that all but graze it.
fn cutters() -> Vec<(&'static str,Brep)> {
    let cut = |a: &Brep,b: &Brep| combined(a,b,Op::Cut,0.).unwrap();
    let (solid,ring) = (turned(&[[0.,0.],[8.,0.],[10.,4.],[10.,9.],[0.,9.]]),turned(&[[3.,0.],[8.,0.],[10.,4.],[10.,9.],[3.,9.]]));
    let wire = ProfileEdge::Arc {frame:Frame::about([4.,0.,5.],[0.,-1.,0.]),r:2.,span:None};
    let wire = revolve(&Profile {origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![wire]],names:Vec::new()},[0.;3],[0.,0.,1.],TAU).unwrap();
    let drum = turned(&[[0.,0.],[5.,0.],[5.,9.],[0.,9.]]);
    vec![("grooved",cut(&solid,&bar([9.,0.],2.5,-1.,6.))),("ring grooved",cut(&ring,&bar([9.,0.],2.5,-1.,6.))),
        ("hollowed over its axis",cut(&drum,&bar([1.,0.5],2.,3.,6.))),("bored beside its axis",cut(&drum,&bar([2.5,0.],1.,4.,10.))),
        ("a wire ring bored",cut(&wire,&bar([4.,0.],1.2,2.,8.))),
        ("bored through",cut(&drum,&bar([2.5,0.7],1.,-1.,10.))),("bored through its axis",cut(&drum,&bar([0.6,0.3],1.,-1.,10.))),
        ("countersunk beside its axis",cut(&drum,&turned_about([2.2,0.9],&[[0.,5.],[2.,10.],[0.,10.]]))),
        ("countersunk across its axis",cut(&drum,&turned_about([0.8,0.],&[[0.,5.],[2.,10.],[0.,10.]]))),
        ("hollowed by a ball",cut(&drum,&sphere([2.5,0.4,9.],[0.,0.,1.],1.7).unwrap())),
        ("hollowed by a ball across its axis",cut(&drum,&sphere([1.,0.,9.],[0.,0.,1.],1.7).unwrap()))]
}

/// **A cutter solid at its axis is sectioned whole at every half-plane** (#699): the section is closed
/// along the axis wherever its faces' meridians end on it, whether or not every face is a whole turn.
/// Left open, a cutter grooved beside its axis had its section's last face taken to meet its first: a
/// corner there, whose fan has no direction, and a panic where one face alone was left. And a hole
/// beside the axis is met going in and coming out: read coming out alone, its near wall was no part
/// of the section, which was wrong at half of all half-planes. Each section holds what the solid does,
/// its faces outward of it, and the sweep's cutter walks each with no meeting named as another is.
#[test]
fn a_cutter_holed_beside_its_axis_is_sectioned_whole() {
    for (name,tool) in cutters() {
        let (sectioned,cutter) = (Sectioned::of_boundary(&tool).unwrap(),Cutter::of_boundary(&tool).unwrap());
        let at = Located::owned(tool,1e-7);
        // (the half-planes through the bars' axes and seams among them; and those that graze the wire
        // ring's bore, the ball's rim and the countersink's, from nothing to a hundredth in: where a band
        // of a sweep's stations starts)
        let grazing: Vec<f64> = [([4.,0.],1.2),([2.5,0.4],1.7),([2.2,0.9],1.6)].iter().flat_map(|&([x,y],r): &([f64;2],f64)| {
            [0.,1e-12,1e-9,1e-8,1e-7,1e-6,1e-5,1e-4,1e-3,1e-2].iter().flat_map(move |e| {
                let half = ((r-e)/x.hypot(y)).asin();
                [y.atan2(x)-half,y.atan2(x)+half]
            }).collect::<Vec<_>>()
        }).collect();
        for (k,angle) in (0..360).map(|k| k as f64*TAU/360.).chain(grazing).enumerate() {
            let side = [angle.cos(),angle.sin(),0.];
            let region = sectioned.section(side).unwrap_or_else(|e| panic!("{name} at {k}: {e}"));
            for l in &region.loops { for (i,s) in l.iter().enumerate() {
                let (a,b) = (s.end(),l[(i+1)%l.len()].start());
                assert!((a[0]-b[0]).hypot(a[1]-b[1]) < 1e-5,"{name} at {k}: a loop open from {a:?} to {b:?}");
            } }
            // (each step's face outward of the solid)
            for s in region.loops.iter().flatten().filter(|s| s.point(0.5)[0].abs() > 1e-5) {
                let (x,n) = sectioned.at(side,s,0.5);
                let off = |d: f64| at.solid_place(std::array::from_fn(|i| x[i]+d*n[i]));
                assert_eq!([off(1e-4),off(-1e-4)],[Place::Out,Place::In],"{name} at {k}: a face at {x:?} towards {n:?}");
            }
            let (o,up) = (sectioned.origin,sectioned.axis[2]);
            for i in 0..23 { for j in 0..21 {
                let p = [0.013+i as f64*0.47,-0.531+j as f64*0.4973];
                let x: V = [o[0]+side[0]*p[0],o[1]+side[1]*p[0],p[1]];
                let place = at.solid_place(x);
                if place == Place::On { continue }
                assert_eq!(region.contains([p[0],(p[1]-o[2])*up]),place == Place::In,"{name} at {k}: {p:?}");
            } }
            let loops = cutter.profile(angle).unwrap_or_else(|e| panic!("{name} at {k}: {e}"));
            let mut faces: Vec<u32> = loops.iter().flat_map(|l| l.starts()).map(|x| x.1).collect();
            let met = faces.len();
            faces.sort(); faces.dedup();
            assert!(loops.len() >= region.loops.len() && faces.len() == met,"{name} at {k}: {faces:?}");
        }
    }
}
