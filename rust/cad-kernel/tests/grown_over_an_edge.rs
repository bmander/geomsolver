//! **A block with a boss leaning across one of its edges, grown** (#1914, `offset::grown`): at the
//! vertex where the boss crosses the edge, the wall its foot's ellipse sweeps has its corner, and
//! comes to the planes beside it at that corner alone. The block (40 × 40 × 20) and the boss (a
//! cylinder of radius 4, its axis 40 long) are both convex, so the distance from the two outside
//! them is the less of two closed forms, and what is grown is held to it point by point.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism};
use cad_kernel::geom::V;
use cad_kernel::offset::{grown,Join};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{dot,norm,scale,sub};
use crate::brep::block;
use std::f64::consts::PI;

const SIZE: V = [40.,40.,20.];
const R: f64 = 4.;
const LONG: f64 = 40.;

/// How far off what each of `x` is a bound of, past a corner of them the corner's distance.
fn off<const N: usize>(x: [f64;N]) -> f64 {
    let out = x.iter().map(|v| v.max(0.).powi(2)).sum::<f64>().sqrt();
    if out > 0. { out } else { x.iter().copied().fold(f64::NEG_INFINITY,f64::max) }
}
fn off_block(p: V) -> f64 { off([0,1,2].map(|k| (-p[k]).max(p[k]-SIZE[k]))) }
fn off_boss(p: V,foot: V,a: V) -> f64 {
    let w = sub(p,foot);
    let s = dot(w,a);
    off([norm(sub(w,scale(a,s)))-R,(-s).max(s-LONG)])
}

/// The block and the boss from `foot` toward `to`, grown by `d`, and the boss's axis.
fn across(foot: V,to: V,d: f64) -> (Brep,V) {
    let v = sub(to,foot);
    let a = scale(v,1./norm(v));
    let boss = prism(&disc(foot,a,R),0.,LONG).unwrap();
    let part = combined(&block([0.;3],SIZE),&boss,Op::Union,0.).unwrap();
    let g = grown(&part,d,Join::Round).unwrap_or_else(|e| panic!("{foot:?} to {to:?} by {d}: {e}"));
    g.check(1e-7).unwrap();
    (g,a)
}

/// The volume within `d` of the block or the boss: along each upright line of a grid over the
/// plane, what the two stretches it is in cover; the grid parted where the block's upright faces,
/// grown, stand, across which the stretch jumps.
fn covered(foot: V,a: V,d: f64) -> f64 {
    const N: usize = 420;
    let ends = [foot,[0,1,2].map(|k| foot[k]+LONG*a[k])];
    let bx = [0,1].map(|k| {
        let (lo,hi) = (ends[0][k].min(ends[1][k])-R-d,ends[0][k].max(ends[1][k])+R+d);
        let mut cuts = vec![lo];
        cuts.extend([-d,SIZE[k]+d].into_iter().filter(|&c| lo < c && c < hi));
        cuts.push(hi);
        cuts.windows(2).flat_map(|w| {
            let n = (N as f64*(w[1]-w[0])/(hi-lo)).ceil().max(1.) as usize;
            // (closing on each part's ends as a cosine does, where a stretch falls off as a root)
            let (mid,half,step) = (0.5*(w[0]+w[1]),0.5*(w[1]-w[0]),PI/n as f64);
            (0..n).map(move |i| { let t = (i as f64+0.5)*step; (mid-half*t.cos(),half*t.sin()*step) })
        }).collect::<Vec<_>>()
    });
    // the part of an upright line within `d` of a convex solid
    let stretch = |u: f64,v: f64,f: &dyn Fn(V) -> f64| -> Option<[f64;2]> {
        let g = |z: f64| f([u,v,z]);
        let (mut lo,mut hi) = (-20.,70.);
        for _ in 0..60 {
            let (x,y) = (lo+0.382*(hi-lo),lo+0.618*(hi-lo));
            if g(x) <= d { (lo,hi) = (x,x); break }
            if g(y) <= d { (lo,hi) = (y,y); break }
            if g(x) < g(y) { hi = y } else { lo = x }
        }
        let mid = 0.5*(lo+hi);
        if g(mid) > d { return None }
        Some([-20.,70.].map(|mut out: f64| {
            let mut within = mid;
            for _ in 0..40 { let m = 0.5*(within+out); if g(m) <= d { within = m } else { out = m } }
            within
        }))
    };
    let mut more = 0.;
    for &(u,du) in &bx[0] { for &(v,dv) in &bx[1] {
        let Some(b) = stretch(u,v,&|p| off_boss(p,foot,a)) else { continue };
        let held = stretch(u,v,&off_block).map_or(0.,|k| (k[1].min(b[1])-k[0].max(b[0])).max(0.));
        more += (b[1]-b[0]-held)*du*dv;
    }}
    let [x,y,z] = SIZE;
    x*y*z+2.*(x*y+y*z+z*x)*d+PI*(x+y+z)*d*d+4.*PI*d.powi(3)/3.+more
}

#[test]
fn a_boss_leaning_across_an_edge_is_grown_to_the_points_within_reach() {
    // along the edge, across it, both ways, its foot off the block, and over the edge past its top
    for (foot,to,d) in [([20.,2.,10.],[26.,2.,30.],1.),([20.,2.,10.],[26.,2.,30.],3.),([20.,2.,10.],[21.,2.,30.],2.),
        ([20.,2.,10.],[26.,5.,30.],2.),([20.,1.,10.],[20.,4.,30.],3.),([20.,-1.,10.],[26.,-1.,30.],2.),([20.,10.,10.],[60.,10.,30.],2.)] {
        let (g,a) = across(foot,to,d);
        let at = Located::new(&g,1e-7);
        let (lo,hi) = g.bounds();
        let mut read = 0;
        const N: usize = 60;
        for i in 0..N { for j in 0..N { for k in 0..N {
            let p: V = [(i,0),(j,1),(k,2)].map(|(n,c)| lo[c]-1.+(hi[c]-lo[c]+2.)*(n as f64+0.37)/N as f64);
            let off = off_block(p).min(off_boss(p,foot,a))-d;
            // beside its boundary, where a square edge would tell
            if off.abs() > 0.6*d.min(1.) || off.abs() < 1e-5 || (i+j+k)%7 != 0 { continue }
            read += 1;
            assert_eq!(at.solid_place(p),if off < 0. { Place::In } else { Place::Out },"{foot:?} to {to:?} by {d}: {p:?}, {off} off");
        }}}
        assert!(read > 500,"{read} points read");
        let (got,want) = (volume(&g),covered(foot,a,d));
        assert!((got-want).abs() <= 1e-6*want,"{foot:?} to {to:?} by {d}: {got} against {want}");
    }
}
