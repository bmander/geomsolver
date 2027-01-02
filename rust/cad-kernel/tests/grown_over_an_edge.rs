//! **A block with a boss leaning across one of its edges, grown** (#1914, `offset::grown`): at the
//! vertex where the boss crosses the edge, the wall its foot's ellipse sweeps has its corner, and
//! comes to the planes beside it at that corner alone. The block (40 × 40 × 20) and the boss (a
//! cylinder of radius 4, its axis 40 long) are both convex, so the distance from the two outside
//! them is the less of two closed forms, and what is grown is held to it point by point.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism};
use cad_kernel::geom::V;
use cad_kernel::offset::{grown,shrunk,Join};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::step::{write,Fit};
use cad_kernel::step_read::read;
use cad_kernel::topo::Brep;
use cad_kernel::util::meter::{within,Budget,Meter,Stage};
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

/// What is grown, held to the distance from the two at points beside its boundary.
fn placed(g: &Brep,foot: V,a: V,d: f64,says: &str) {
    let at = Located::new(&g,1e-7);
    let (lo,hi) = g.bounds();
    let mut asked = 0;
    const N: usize = 60;
    for i in 0..N { for j in 0..N { for k in 0..N {
        let p: V = [(i,0),(j,1),(k,2)].map(|(n,c)| lo[c]-1.+(hi[c]-lo[c]+2.)*(n as f64+0.37)/N as f64);
        let off = off_block(p).min(off_boss(p,foot,a))-d;
        // beside its boundary, where a square edge would tell
        if off.abs() > 0.6*d.min(1.) || off.abs() < 1e-5 || (i+j+k)%7 != 0 { continue }
        asked += 1;
        assert_eq!(at.solid_place(p),if off < 0. { Place::In } else { Place::Out },"{says}: {p:?}, {off} off");
    }}}
    assert!(asked > 500,"{asked} points read");
}

#[test]
fn a_boss_leaning_across_an_edge_is_grown_to_the_points_within_reach() {
    // along the edge, across it, both ways, its foot off the block, and over the edge past its top
    for (foot,to,d) in [([20.,2.,10.],[26.,2.,30.],1.),([20.,2.,10.],[26.,2.,30.],3.),([20.,2.,10.],[21.,2.,30.],2.),
        ([20.,2.,10.],[26.,5.,30.],2.),([20.,1.,10.],[20.,4.,30.],3.),([20.,-1.,10.],[26.,-1.,30.],2.),([20.,10.,10.],[60.,10.,30.],2.)] {
        let (g,a) = across(foot,to,d);
        placed(&g,foot,a,d,&format!("{foot:?} to {to:?} by {d}"));
        let (got,want) = (volume(&g),covered(foot,a,d));
        assert!((got-want).abs() <= 1e-6*want,"{foot:?} to {to:?} by {d}: {got} against {want}");
    }
}

/// **A boss leaning square to the edge it crosses** (#1933): its seam runs up its side, and the wall
/// its foot's ellipse sweeps touches it at the seam's foot, where the meeting's other branch crosses
/// that ellipse at the edge's own end. Each grown to the volume within reach, and written and read.
#[test]
fn a_boss_leaning_square_across_an_edge_is_grown() {
    for (y,to,d) in [(-1.,2.,2.),(-1.,2.,3.),(-1.,2.,0.5),(-1.,5.,2.),(-2.,3.,1.),(0.,3.,2.),(3.,-2.,1.),(1.,4.,3.)] {
        let (foot,to) = ([20.,y,10.],[20.,to,30.]);
        let (g,a) = across(foot,to,d);
        let (got,want) = (volume(&g),covered(foot,a,d));
        assert!((got-want).abs() <= 2e-6*want,"{foot:?} to {to:?} by {d}: {got} against {want}");
        let text = write(&g,"grown",1e-4,Fit::Exact).unwrap_or_else(|e| panic!("{foot:?} to {to:?} by {d}: {e}"));
        let back: f64 = read(&text).unwrap_or_else(|e| panic!("{foot:?} to {to:?} by {d}: {e}")).iter().map(|r| volume(&r.brep)).sum();
        assert!((back-got).abs() <= 1e-6*got,"{foot:?} to {to:?} by {d}: read back as {back}, not {got}");
    }
}

/// **A boss leaning a hair off square to the edge it crosses** (#1950), `off` the amount its second
/// point stands along the edge from square over its foot: grown to the volume and the points within
/// reach.
fn nearly_square(offs: &[f64]) {
    for &x in offs {
        let (foot,to,d) = ([20.,0.8,10.],[20.+x,-1.26,30.],2.);
        let (g,a) = across(foot,to,d);
        placed(&g,foot,a,d,&format!("{x} off square"));
        let (got,want) = (volume(&g),covered(foot,a,d));
        assert!((got-want).abs() <= 2e-6*want,"{x} off square: {got} against {want}");
    }
}

/// The boss and the wall its foot sweeps touch above the seam's foot, and the seam leaves that wall
/// and comes back to it, by 1e-9 to 7.5e-7 between.
#[test]
fn a_boss_leaning_a_hair_short_of_square_is_grown() { nearly_square(&[-0.12,-0.05,-0.003,-3e-4]) }

/// The touch past the wall's own edge, and the wall's meeting with the boss crossing that edge beside
/// its corner: told apart from it (0.05, 0.112), and not (4.5e-4).
#[test]
fn a_boss_leaning_a_hair_past_square_is_grown() { nearly_square(&[4.5e-4,0.05,0.06,0.112]) }

/// **The touch a hair past the wall's own edge** (#1972): sought over the boss, it settles by height
/// alone as far past that edge again, where the wall runs on straight and no second order reads the two.
#[test]
fn a_boss_whose_touch_stands_a_hair_past_the_walls_edge_is_grown() { nearly_square(&[1.855e-4,1.87e-4,1.9e-4]) }

/// **The meeting's end carried off its branch to the wall's corner** (#1972), a thousand tolerances and
/// more: the curve is eased onto it and a cubic fitted to it, and each body is built in the steps its
/// neighbours are. No cubic followed the corner the curve turned there, every crossing with the trace
/// itself was then closed in on by distances from the swept wall, and the build took 24 million of them
/// where the leans beside these take 80 thousand.
#[test]
fn a_boss_whose_meeting_ends_off_its_branch_is_grown_as_fast_as_its_neighbours() {
    let neighbour = Meter::new(Budget::UNLIMITED);
    within(&neighbour,|| nearly_square(&[0.045]));
    let steps = Budget::UNLIMITED.with(Stage::Inverse,2*neighbour.count(Stage::Inverse));
    for x in [0.02,0.03,0.035,0.039] { within(&Meter::new(steps),|| nearly_square(&[x])) }
}

/// The boss's other side, its touch with the wall passing the corner where the block's top ends: a
/// meeting from that touch to the corner, shorter than the reach of a touch, lies along no edge that
/// leaves the corner square to it.
#[test]
fn a_boss_whose_touch_passes_the_corner_of_the_wall_is_grown() { nearly_square(&[-0.1205,-0.121,0.122]) }

/// **A plane that comes to a wall at a corner already cut off the wall's face** (#1950): the boss's
/// end stands in a plane through the corner of the wall its foot sweeps, and the unions before have
/// taken that corner from the wall's face, so the edge's crossing there is off the face and the
/// plane meets the wall at no curve.
#[test]
fn a_boss_whose_plane_passes_a_corner_cut_off_the_wall_is_grown() {
    for (foot,to,d) in [([20.,-2.,10.],[17.,4.,30.],3.),([20.,-2.,10.],[17.,4.,30.],1.5),
        ([20.,-1.22,10.],[14.97,4.72,30.],3.),([20.,-1.22,10.],[14.97,4.72,30.],2.6)] {
        let (g,a) = across(foot,to,d);
        let says = format!("{foot:?} to {to:?} by {d}");
        placed(&g,foot,a,d,&says);
        let (got,want) = (volume(&g),covered(foot,a,d));
        assert!((got-want).abs() <= 2e-6*want,"{says}: {got} against {want}");
    }
}

/// The same bosses shrunk: a point is in what is left where the ball of the radius about it is in
/// the block and the boss, read at points spread over the ball's surface.
#[test]
fn a_boss_leaning_square_across_an_edge_is_shrunk() {
    for (foot,to,d) in [([20.,-1.,10.],[20.,2.,30.],1.),([20.,1.,10.],[20.,5.,30.],0.5),([20.,-1.,10.],[20.,2.,30.],2.)] {
        let v = sub(to,foot);
        let a = scale(v,1./norm(v));
        let part = combined(&block([0.;3],SIZE),&prism(&disc(foot,a,R),0.,LONG).unwrap(),Op::Union,0.).unwrap();
        let g = shrunk(&part,d,Join::Round).unwrap_or_else(|e| panic!("{foot:?} to {to:?} by {d}: {e}"));
        g.check(1e-7).unwrap();
        let at = Located::new(&g,1e-7);
        // the directions of a ball's points, evenly spread (a spiral from pole to pole)
        const N: usize = 4000;
        let ball: Vec<V> = (0..N).map(|k| {
            let z = 1.-(2*k+1) as f64/N as f64;
            let (r,t) = ((1.-z*z).sqrt(),k as f64*PI*(3.-5f64.sqrt()));
            [r*t.cos(),r*t.sin(),z]
        }).collect();
        let within = |p: V,d: f64| ball.iter().all(|&n| {
            let q: V = [0,1,2].map(|c| p[c]+d*n[c]);
            off_block(q).min(off_boss(q,foot,a)) <= 0.
        });
        let (mut asked,(lo,hi)) = (0,part.bounds());
        const M: usize = 22;
        for i in 0..M { for j in 0..M { for k in 0..M {
            let (lo,hi) = ([14.,-6.,lo[2]],[26.,10.,hi[2].min(34.)]);
            let p: V = [(i,0),(j,1),(k,2)].map(|(n,c)| lo[c]+(hi[c]-lo[c])*(n as f64+0.37)/M as f64);
            if off_block(p).min(off_boss(p,foot,a)) > 0. { continue }
            // (read clear of the boundary by more than the ball's points are apart)
            let want = if within(p,d+0.06) { Place::In } else if !within(p,d-0.06) { Place::Out } else { continue };
            asked += 1;
            assert_eq!(at.solid_place(p),want,"{foot:?} to {to:?} by {d}: {p:?}");
        }}}
        assert!(asked > 1000,"{asked} points read");
    }
}
