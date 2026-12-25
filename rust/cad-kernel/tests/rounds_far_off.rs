//! **A round is the same wherever the solid stands** (#993). What a run is cut off by is read by a
//! part of the solid (`fillet::on_bar`), never by how far off the origin it stands: a vertex a
//! tenth of a millimetre past the section its ball stands still in was on it ten metres off, and the
//! round refused there.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::add;
use std::f64::consts::PI;

/// A block 40 × 30 and 20 high, one upright corner rounded to 10, `off` from the origin, its top
/// rising by `slope` along x; and a point on its top's rim along one side the corner joins, on the
/// corner's own arc and along the other side.
fn block(off: V,slope: f64) -> (Brep,[V;3]) {
    let at = |x: f64,y: f64,z: f64| add(off,[x,y,z]);
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let foot = vec![line(at(0.,0.,0.),at(30.,0.,0.)),
        ProfileEdge::Arc {frame:Frame::new(at(30.,10.,0.),[0.,0.,1.],[1.,0.,0.]),r:10.,span:Some([-0.5*PI,0.])},
        line(at(40.,10.,0.),at(40.,30.,0.)),line(at(40.,30.,0.),at(0.,30.,0.)),line(at(0.,30.,0.),at(0.,0.,0.))];
    let body = prism(&Profile {origin:off,normal:[0.,0.,1.],loops:vec![foot],names:vec![]},0.,40.).unwrap();
    let top = |x: f64| 20.+slope*x;
    let over = [at(-5.,0.,top(-5.)),at(-5.,0.,60.),at(45.,0.,60.),at(45.,0.,top(45.))];
    let edges = (0..4).map(|i| line(over[i],over[(i+1)%4])).collect();
    let above = prism(&Profile {origin:off,normal:[0.,1.,0.],loops:vec![edges],names:vec![]},-5.,35.).unwrap();
    let body = combined(&body,&above,Op::Cut,0.).unwrap();
    let k = 10.*(1.-0.5f64.sqrt());
    (body,[[15.,0.],[40.-k,k],[40.,20.]].map(|[x,y]| at(x,y,top(x))))
}

/// A refusal's words, and the place it names in them (`[x, y, z]`), if it does, as it stands from `off`.
fn said(e: &str,off: V) -> (String,Option<V>) {
    let Some((before,(place,after))) = e.split_once('[').and_then(|(b,r)| Some((b,r.split_once(']')?))) else { return (e.into(),None) };
    let at: Vec<f64> = place.split(',').map(|x| x.trim().parse().unwrap()).collect();
    (format!("{before}[]{after}"),Some(std::array::from_fn(|k| at[k]-off[k])))
}

/// The ball of the corner's own radius stands still over it while the runs either side roll on, and
/// one of half of it rolls round; on a top so slightly tilted that the crease's vertices stand
/// between a tenth of a micrometre and a millimetre off its sections.  Each run's piece is the one at
/// the origin, or refused in the same words, any place they name moved as the solid is.
#[test]
fn a_rims_balls_are_the_same_a_metre_and_ten_off() {
    for (r,slope) in [(10.,1e-3),(10.,-1e-3),(10.,0.02),(10.,-0.02),(5.,2e-4),(5.,0.02)] {
        let of = |off: V| {
            let (b,rim) = block(off,slope);
            rim.map(|at| {
                let piece = roll(&b,at,r,tolerance(b.size())).map_err(|e| e.to_string())?.piece;
                piece.check(1e-7).unwrap();
                Ok::<_,String>((volume(&piece),piece.faces().len()))
            })
        };
        let here = of([0.;3]);
        for off in [[1e3,0.,0.],[1e4,0.,0.],[-6e3,8e3,0.],[0.,0.,1e4]] {
            for (there,here) in of(off).iter().zip(&here) {
                match (there,here) {
                    (Ok(there),Ok(here)) => {
                        assert_eq!(there.1,here.1,"r {r}, slope {slope}, at {off:?}");
                        assert!((there.0-here.0).abs() <= 1e-7*here.0,"r {r}, slope {slope}, at {off:?}: {} against {}",there.0,here.0);
                    }
                    (Err(there),Err(here)) => {
                        let ((words,at),(words0,at0)) = (said(there,off),said(here,[0.;3]));
                        assert_eq!(words,words0,"r {r}, slope {slope}, at {off:?}");
                        // (a place is said to a tenth of a micrometre)
                        assert!(match (at,at0) { (Some(p),Some(q)) => (0..3).all(|k| (p[k]-q[k]).abs() <= 2e-4),(p,q) => p == q },
                            "r {r}, slope {slope}, at {off:?}: {at:?} against {at0:?}");
                    }
                    (there,here) => panic!("r {r}, slope {slope}, at {off:?}: {there:?} against {here:?}"),
                }
            }
        }
    }
}
