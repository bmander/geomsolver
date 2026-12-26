//! **Two corners of one body are two** (#976, contract/booleans.md), however loosely a file left the edges
//! ending at them. Made one, as two solids' corners on one plane are, a rib came back on two corners for
//! four, passing `Brep::check`, or cuts that had been made were refused.
use super::side_by_side::{body,bowed,V};
use cad_kernel::block;
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::nurbs::interpolate;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::union_find::{joined_apart,UnionFind};
use std::sync::Arc;

/// A block with a low round rib up its side y = 0, `across` between its feet, and the edges beside it at
/// either end left twice that off the plane of that side.
fn ribbed(across: f64) -> Brep {
    let ring = [[-1.,0.],[-0.5*across,0.],[0.5*across,0.],[1.,0.],[1.,1.],[-1.,1.]];
    let n = ring.len();
    let points: Vec<V> = [0.,1.].iter().flat_map(|&z| ring.map(|p| [p[0],p[1],z])).collect();
    let sides: Vec<(String,Vec<(usize,usize)>)> = (0..n).map(|i| {
        let j = (i+1)%n;
        (format!("side {i}"),vec![(i,0),(j,0),(j+n,0),(i+n,0)])
    }).collect();
    let (foot,head): (Vec<_>,Vec<_>) = ((0..n).rev().map(|i| (i,0)).collect(),(0..n).map(|i| (i+n,0)).collect());
    let mut loops: Vec<(&str,&[(usize,usize)])> = sides.iter().map(|f| (f.0.as_str(),&f.1[..])).collect();
    loops.extend([("foot",&foot[..]),("head",&head[..])]);
    let (r,half) = (across,0.5f64.asin());
    let y = r*half.cos();
    let rim = |z: f64| {
        let ts = [0.,0.25,0.5,0.75,1.];
        let pts = ts.map(|t| { let a = half*(2.*t-1.); [r*a.sin(),y-r*a.cos(),z] });
        Curve::BSpline(Arc::new(interpolate(&pts,&ts,3).unwrap()))
    };
    let loose = |a: usize| ((a,a+1,0),bowed(points[a],points[a+1],[0.,0.,2.*across]));
    body(&points,&loops,&[((1,2,0),rim(0.)),((n+1,n+2,0),rim(1.)),loose(0),loose(n)],
        &[("side 1",Surface::Cylinder(Frame::about([0.,y,0.],[0.,0.,1.]),r))])
}

#[test]
fn a_low_rib_keeps_its_two_corners() {
    for across in [0.1,1e-2,1e-3] {
        let b = ribbed(across);
        let tol = tolerance(b.size());
        b.check(tol).unwrap_or_else(|e| panic!("{across}: {e}"));
        // tools flush with the block's ends: along its side, taking the rib from it; and to half its height
        for (lo,hi,corners) in [([-3.,0.,0.],[3.,3.,1.],[4,12]),([-3.,-3.,0.],[3.,0.5,0.5],[16,12])] {
            let tool = block(lo,hi).unwrap();
            let parts = [Op::Cut,Op::Common].map(|op| boolean(&b,&tool,op,tol).unwrap_or_else(|e| panic!("{across}, {op:?}: {e}")));
            for p in &parts { p.check(tol).unwrap_or_else(|e| panic!("{across}: {e}")); }
            assert_eq!([parts[0].vertices().len(),parts[1].vertices().len()],corners,"{across}");
            let held = volume(&parts[0])+volume(&parts[1]);
            assert!((held-volume(&b)).abs() < 10.*tol,"{across}: {held} of {}",volume(&b));
        }
    }
}

/// The groups `near`, taken after `joined`, leaves `n` things in, each named by its first.
fn groups(near: &[(f64,usize,usize)],whose: &[(usize,char)],n: usize,mut joined: Vec<(u32,u32)>) -> Vec<usize> {
    joined_apart(near.to_vec(),whose.iter().copied(),n,&mut joined);
    let mut all = UnionFind::new(n);
    for (v,w) in joined { let (a,b) = (all.find(v as usize),all.find(w as usize)); all.union(a.min(b),a.max(b)); }
    (0..n).map(|v| all.find(v)).collect()
}

#[test]
fn two_ribs_end_to_end_keep_both_their_feet() {
    // the lower bar's rib stands on feet 0 and 1 and the upper's on 2 and 3, left a little inside them: all
    // four within reach of each other, and only a bar's own two not to be paired
    let at = [-0.5f64,0.5,-0.4,0.4];
    let whose = [(0,'a'),(1,'a'),(2,'b'),(3,'b')];
    let near: Vec<_> = [(0,2),(0,3),(1,2),(1,3)].map(|(v,w)| ((at[v]-at[w]).abs(),v,w)).into();
    assert_eq!(groups(&near,&whose,4,vec![]),[0,1,0,1]);
    // given in any order, and through a crossing between the feet, which is neither's
    let mut back = near.clone();
    back.reverse();
    assert_eq!(groups(&back,&whose,4,vec![]),[0,1,0,1]);
    let through = [(0.45,0,4),(0.55,4,1)];
    assert_eq!(groups(&through,&whose,5,vec![]),[0,1,2,3,0]);
    // beside pairs made one before
    assert_eq!(groups(&[(0.1,2,1)],&whose,4,vec![(0,2)]),[0,1,0,3]);
    // and where no group would hold two of one bar's, those of every pair
    let apart = [(0.1,0,2),(0.1,2,4),(0.1,1,3)];
    assert_eq!(groups(&apart,&whose,5,vec![]),[0,1,0,1,0]);
}
