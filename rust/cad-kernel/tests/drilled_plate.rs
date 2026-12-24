//! **A plate cut by a tool of many drills that meet nowhere** (contract/booleans.md, "A face's
//! pieces among thousands are read only against those near them"): the drills taken together
//! with `Brep::joined`, no Boolean, and cut from the plate in one — each hole round, the plate's
//! volume and area the closed form, and every face of the result where it should be.  A plate past
//! `query::INDEXED` faces, its top and bottom each holding a hole for every drill, so that the
//! paths a plate drilled ten thousand times takes are the paths taken here.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism};
use cad_kernel::geom::{tolerance,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use crate::brep::total_area;
use crate::common::close_as;
use std::f64::consts::PI;

/// The drills of an `n` × `n` grid at a pitch of 4, each of radius 1.5 through a plate 2 thick,
/// joined two by two into one tool.
fn drills(n: usize) -> Brep {
    let mut drills: Vec<Brep> = (0..n*n).map(|k| {
        let (i,j) = ((k/n) as f64,(k%n) as f64);
        prism(&disc([2.+4.*i,2.+4.*j,-1.],[0.,0.,1.],1.5),0.,4.).unwrap()
    }).collect();
    while drills.len() > 1 {
        let mut pairs = drills.into_iter();
        let mut next = Vec::new();
        while let Some(a) = pairs.next() { next.push(match pairs.next() { Some(b) => a.joined(&b),None => a }) }
        drills = next;
    }
    drills.pop().unwrap()
}

#[test]
fn a_plate_cut_by_four_hundred_drills_at_once_is_its_closed_form() { drilled(20); }

/// The plate brep-bench's `scale/plate-drilled-with-ten-thousand-holes` drills: its twenty thousand
/// caps on two planes, each read for its surface a few times and not against every other (#1171).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: a plate of ten thousand holes")]
fn a_plate_cut_by_ten_thousand_drills_at_once_is_its_closed_form() { drilled(100); }

/// A plate drilled by an `n` × `n` grid is its closed form, every face where it should be.
fn drilled(n: usize) {
    let side = 4.*n as f64;
    let plate = block([0.;3],[side,side,2.]).unwrap();
    let cut = combined(&plate,&drills(n),Op::Cut,0.).unwrap();
    cut.check(tolerance(cut.size())).unwrap();
    let (holes,r) = ((n*n) as f64,1.5);
    // the top and bottom, each the plate less its holes; the four sides; and the bores
    let faces = side*side-holes*PI*r*r;
    close_as("volume",volume(&cut),2.*faces);
    close_as("area",total_area(&cut),2.*faces+4.*side*2.+holes*2.*PI*r*2.);
    // the plate's six faces, its top and bottom each with a hole for every drill, and every bore
    let planes: Vec<_> = cut.faces().iter().filter(|f| matches!(f.surface,Surface::Plane(_))).collect();
    assert_eq!(planes.len(),6,"the plate's faces");
    let holed: Vec<usize> = planes.iter().map(|f| f.loops.len()-1).filter(|&h| h > 0).collect();
    assert_eq!(holed,vec![n*n,n*n],"the holes in its top and bottom");
    let bores = cut.faces().iter().filter(|f| matches!(f.surface,Surface::Cylinder(..))).count();
    assert!(bores >= n*n,"{bores} faces round {} holes",n*n);
}

/// A drill standing off the plate is no hole, and one lying across its edge a notch: the plate
/// read against a tool of many, some of which miss it, keeps only what each one cuts.
#[test]
fn drills_off_the_plate_or_across_its_edge_cut_only_what_they_meet() {
    let n = 12;
    // the plate covers the grid's first ten columns and half the eleventh (a notch along x = 42)
    let plate = block([0.;3],[42.,4.*n as f64,2.]).unwrap();
    let cut = combined(&plate,&drills(n),Op::Cut,0.).unwrap();
    cut.check(tolerance(cut.size())).unwrap();
    let r2 = 1.5*1.5;
    let (whole,notched) = ((10*n) as f64,n as f64);
    close_as("volume",volume(&cut),2.*(42.*4.*n as f64-whole*PI*r2-notched*PI*r2/2.));
}
