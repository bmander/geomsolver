//! **Rounds run on over a corner left sharp until they meet** (#1065's item 8): a crowned hub with
//! a flat, its crown's edges with the wall and with the flat each rolled alone and the uprights
//! between them left sharp, as NIST's CTC-05 has them.  Each round is cut off by the face its run
//! ends on, which is where the hub's material ends, so taken from the hub together they meet over
//! the upright: the hub is what the crowned drum rounded all round and the crowned block rounded
//! along its flat have in common, where neither round ends on the other's face at all.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;

/// The drum's radius, how tall it and the block stand before the crown cuts them, and how high
/// the crown's top stands.
const R: f64 = 20.;
const H: f64 = 30.;
const TOP: f64 = 20.;

fn disc(o: V,axis: V,r: f64,from: f64,to: f64) -> Brep {
    // (a crown's seam beneath it, clear of the hub)
    let x = if axis[2] == 0. { [0.,0.,-1.] } else { [1.,0.,0.] };
    let edge = ProfileEdge::Arc {frame:Frame::new(o,axis,x),r,span:None};
    prism(&Profile {origin:o,normal:axis,loops:vec![vec![edge]],names:vec![]},from,to).unwrap()
}

/// `b` under a crown of radius `r` about an axis along `along`, each face named on its own.
fn crowned(b: &Brep,r: f64,along: V) -> Brep {
    let mut b = combined(b,&disc([0.,0.,TOP-r],along,r,-2.*R,2.*R),Op::Common,0.).unwrap();
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// `b` with the edge nearest each point rolled with its radius, each on `b` as it stands.
fn rolled(b: &Brep,at: &[(V,f64)]) -> Brep {
    at.iter().fold(b.clone(),|made,&(p,r)| {
        let round = roll(b,p,r,tolerance(b.size())).unwrap();
        assert!(!round.concave);
        combined(&made,&round.piece,Op::Cut,0.).unwrap()
    })
}

/// The hub with a flat at `x = at` under a crown of radius `crown` about an axis along `along`, the
/// crown's edge with the wall rolled `on_wall` and with the flat `on_flat`, against what the drum
/// and the block, each rounded alone, have in common.
fn meets(at: f64,crown: f64,along: V,on_wall: f64,on_flat: f64) {
    let drum = disc([0.;3],[0.,0.,1.],R,0.,H);
    let slab = block([-1.5*R,-1.5*R,0.],[at,1.5*R,H]).unwrap();
    // (the crown's height over a point of the plane `y = 0`)
    let top = |x: f64| { let across = if along[0] == 0. { x } else { 0. }; [x,0.,TOP-crown+(crown*crown-across*across).sqrt()] };
    let (wall,flat) = ((top(-R),on_wall),(top(at),on_flat));
    let hub = crowned(&combined(&drum,&slab,Op::Common,0.).unwrap(),crown,along);
    let made = rolled(&hub,&[wall,flat]);
    made.check(1e-7).unwrap();
    let what = format!("flat at {at}, crown {crown} along {along:?}, {on_wall} and {on_flat}");
    // the base, the wall, the flat, the crown and the two rounds, the uprights sharp between them
    assert_eq!(made.faces().len(),6,"{what}");
    let (drum,slab) = (rolled(&crowned(&drum,crown,along),&[wall]),rolled(&crowned(&slab,crown,along),&[flat]));
    let (v,want) = (volume(&made),volume(&combined(&drum,&slab,Op::Common,0.).unwrap()));
    assert!((v-want).abs() <= 1e-7*want,"{what}: {v} against {want}");
    // the rounds do meet: together they take less than the two taken apart
    let whole = volume(&hub);
    let alone: f64 = [wall,flat].iter().map(|&e| whole-volume(&rolled(&hub,&[e]))).sum();
    assert!(alone-(whole-v) > 1e-2,"{what}: {alone} alone, {} together",whole-v);
}

#[test]
fn rounds_over_a_crowns_edges_run_on_over_its_sharp_uprights_until_they_meet() {
    let (x,y) = ([1.,0.,0.],[0.,1.,0.]);
    for (at,crown,along,on_wall,on_flat) in [(15.,60.,y,2.,2.),(15.,60.,y,2.,3.),(15.,60.,y,2.,1.),
                                             (15.,25.,y,2.,2.),(-5.,60.,y,2.,2.),(15.,60.,x,2.,2.)] {
        meets(at,crown,along,on_wall,on_flat);
    }
}
