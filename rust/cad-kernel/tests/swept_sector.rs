//! **A sector's side is read alike wherever its body stands** (#668): cuts whose contacts lie on the
//! borders of the slices the side is read in.
use cad_kernel::swept::sector::{Boundary,Indexing,Slices};
use std::f64::consts::TAU;

/// A helical tooth space's contacts as a sheet carried up its prism has them: `rows` rows evenly up
/// the face, `across` to a row, turning as they rise; `count` spaces, the first row at height `z`.
fn contacts(z: f64,rows: usize,across: usize,count: usize) -> Vec<[f64;3]> {
    (0..rows).flat_map(|i| (0..across).map(move |j| {
        let (up,side) = (1.1296875*i as f64,j as f64/(across-1) as f64-0.5);
        let (r,phi) = (6.+1.5*(2.*side).abs(),0.07*up+0.5*side*TAU/count as f64);
        [r*phi.cos(),r*phi.sin(),z+up]
    })).collect()
}

/// Five rows up a span read in sixteen slices are each four slices from the next, so every row is on
/// a border.  Whatever rounding makes of the borders, the side is the same one: as many slices read,
/// the same clearance, and the whole cut in one sector.
#[test]
fn contacts_on_the_borders_of_slices_are_read_wherever_the_body_stands() {
    let count = 19;
    let read = |z: f64| {
        let cuts = contacts(z,5,19,count);
        let turned = Indexing {origin:[0.;3],axis:[0.,0.,1.],count,indices:Vec::new()};
        let b = Boundary::choose(&turned,&cuts,&[Slices::Planes]).unwrap_or_else(|e| panic!("at {z}: {e}"));
        let mut sectors: Vec<usize> = cuts.iter().map(|&p| b.sector(p)).collect();
        sectors.sort();
        sectors.dedup();
        assert_eq!(sectors.len(),1,"at {z}: the cut lies in sectors {sectors:?}");
        // the side is clear of the cuts by its own reading, on the borders too
        let on: Vec<[f64;3]> = (0..=16).map(|k| {
            let s = b.span[0]+(b.span[1]-b.span[0])*k as f64/16.;
            b.frame.point(Slices::Planes,s,6.5,b.angle_at(s))
        }).collect();
        let clear = b.clearance_of(&on).unwrap_or_else(|e| panic!("at {z}: {e}"));
        assert!(clear.is_finite(),"at {z}: no slice holds the side");
        (b.knots.len(),b.clearance)
    };
    let first = read(0.);
    assert_eq!(first.0,8,"a slice either side of each border within the span, and one at each end");
    for k in 0..400 {
        let z = 0.1*k as f64-7.3;
        let (knots,clearance) = read(z);
        assert_eq!(knots,first.0,"at {z}");
        assert!((clearance-first.1).abs() < 1e-9,"at {z}: {clearance} against {}",first.1);
    }
}
