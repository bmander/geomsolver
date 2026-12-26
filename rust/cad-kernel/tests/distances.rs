//! **How far a point stands from a solid, proved to within a slack** (`Distances`): over walls whose
//! nearest point is no closed form, held to a reading of the same distance that is — on a twisted
//! bar, the nearest of its sections' sides, each a segment, height by height.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism};
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::space::{add,distance,dot,scale,sub};
use cad_kernel::topo::Brep;
use cad_kernel::{Distances,Feature};
use std::sync::Arc;

type V = [f64;3];

/// A bar of square section `2h` across and `l` long, turned `turn` in all as it rises.
#[derive(Clone,Copy)]
struct Bar { h: f64,l: f64,turn: f64 }

impl Bar {
    /// Corner `k` of its section at the fraction `s` of its height.
    fn corner(&self,k: usize,s: f64) -> V {
        let (sin,cos) = (self.turn*s).sin_cos();
        let [x,y] = [[1.,1.],[-1.,1.],[-1.,-1.],[1.,-1.]][k%4].map(|c: f64| c*self.h);
        [x*cos-y*sin,x*sin+y*cos,self.l*s]
    }

    /// Its shell: four twisted walls over `pieces` stretches of its height, and two flat ends.
    fn solid(&self,pieces: usize) -> Brep {
        let spans: Vec<[f64;2]> = (0..pieces).map(|i| [i as f64/pieces as f64,(i+1) as f64/pieces as f64]).collect();
        let at: Vec<[f64;6]> = spans.iter().map(|[a,b]| NODES.map(|t| a+(b-a)*(t+1.)/2.)).collect();
        let stations = Arc::new(Stations::new(spans,at.clone()).unwrap());
        let walls = (0..4).map(|k| {
            let nodes = at.iter().flatten().map(|&s| [self.corner(k,s),self.corner(k+1,s)].concat()).collect();
            Wall {sheet:Arc::new(Sheet::new(Run::Line,stations.clone(),nodes,false).unwrap()),name:format!("side {k}")}
        }).collect();
        cad_kernel::family(&[walls],0.,None).unwrap()
    }

    /// Whether `p` stands within it.
    fn within(&self,p: V) -> bool {
        let s = p[2]/self.l;
        let (sin,cos) = (self.turn*s).sin_cos();
        (0. ..=1.).contains(&s) && (p[0]*cos+p[1]*sin).abs() <= self.h && (p[1]*cos-p[0]*sin).abs() <= self.h
    }

    /// The signed distance of `p`: over each side, from the segment it is at a height, the least of
    /// them bracketed over a thousand heights and closed on from every bracket; and from the ends.
    fn distance(&self,p: V) -> f64 {
        let off = |k: usize,s: f64| segment(p,self.corner(k,s),self.corner(k+1,s));
        let mut best = (0..4).map(|k| least(|s| off(k,s))).fold(f64::INFINITY,f64::min);
        for s in [0.,1.] {
            let q = [p[0],p[1],self.l*s];
            if self.within(q) { best = best.min((p[2]-q[2]).abs()) }
        }
        if self.within(p) { -best } else { best }
    }
}

/// How far `p` stands from the segment `ab`.
fn segment(p: V,a: V,b: V) -> f64 {
    let d = sub(b,a);
    distance(p,add(a,scale(d,(dot(sub(p,a),d)/dot(d,d)).clamp(0.,1.))))
}

/// Points over a box about the origin's axis, spread by the golden ratio's kin.
fn points(n: usize,r: f64,z: [f64;2]) -> impl Iterator<Item=V> {
    (0..n).map(move |i| {
        let [a,b,c] = [0.8191725134,0.6710436067,0.5497004779].map(|g: f64| (0.5+g*i as f64).fract());
        [r*(2.*a-1.),r*(2.*b-1.),z[0]+(z[1]-z[0])*c]
    })
}

/// **A twisted bar's distance is the nearest of all its walls' points**, not a foot Newton finds: a
/// quarter turn, and a turn and three quarters in which a point beside it has several feet on every
/// wall.
#[test]
fn a_twisted_bars_distance_is_its_nearest_points() {
    for (turn,pieces) in [(std::f64::consts::FRAC_PI_2,4),(3.5*std::f64::consts::PI,28)] {
        let bar = Bar {h:10.,l:40.,turn};
        let b = bar.solid(pieces);
        let slack = 1e-8;
        let read = Distances::new(b,1e-8,slack).unwrap();
        let (mut inside,mut edges) = (0,0);
        for p in points(400,24.,[-12.,52.]) {
            let n = read.nearest(p).unwrap();
            let want = bar.distance(p);
            assert!((n.signed-want).abs() <= 2e-7,"{p:?} at a turn of {turn}: {n:?} for {want}");
            assert!((distance(n.at,p)-n.signed.abs()).abs() < 1e-12,"{p:?}: {n:?}");
            inside += usize::from(n.signed < 0.);
            edges += usize::from(matches!(n.feature,Feature::Edge {..}));
        }
        assert!(inside > 30 && edges > 30,"{inside} inside and {edges} at an edge");
        // which side of it a point stands, whatever wall, corner or end it is read at
        for p in points(6000,18.,[-4.,44.]) {
            let n = read.nearest(p).unwrap();
            assert!(n.signed.abs() < 1e-6 || (n.signed < 0.) == bar.within(p),"{p:?} at a turn of {turn}: {n:?}");
        }
        // and a point closed on by a mesher, a hair off a wall or on it, is that hair off
        for (i,off) in [0.,1e-12,1e-9,-1e-9,1e-8,3e-8,-1e-7,1e-6].iter().enumerate() {
            for j in 0..40 {
                let (s,u) = (0.02+0.024*j as f64,(0.17+0.618034*(i+8*j) as f64).fract()*0.9+0.05);
                let (a,b) = (bar.corner(j,s),bar.corner(j+1,s));
                let q = add(a,scale(sub(b,a),u));
                // (its wall's normal: across the side, and leaning as it turns)
                let across = scale(sub(b,a),1./distance(a,b));
                let rate = [-q[1]*turn/bar.l,q[0]*turn/bar.l,1.];
                let n = [across[1]*rate[2],-across[0]*rate[2],across[0]*rate[1]-across[1]*rate[0]];
                let n = scale(n,1./dot(n,n).sqrt());
                let got = read.nearest(add(q,scale(n,*off))).unwrap();
                assert!((got.signed-off).abs() <= 2e-8,"{q:?} and {off:e} at a turn of {turn}: {got:?}");
            }
        }
    }
}

/// The least of `off` over `s` in 0 to 1: bracketed over a thousand places, closed on from each.
fn least(off: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 1000;
    let at: Vec<f64> = (0..=N).map(|i| off(i as f64/N as f64)).collect();
    (0..=N).filter(|&i| !(i > 0 && at[i-1] < at[i] || i < N && at[i+1] < at[i])).map(|i| {
        let (mut a,mut b) = (i.saturating_sub(1) as f64/N as f64,(i+1).min(N) as f64/N as f64);
        for _ in 0..80 {
            let (x,y) = (a+0.382*(b-a),a+0.618*(b-a));
            if off(x) < off(y) { b = y } else { a = x }
        }
        off(0.5*(a+b))
    }).fold(f64::INFINITY,f64::min)
}

/// **A wall of rounds is read as one of lines is**: a tower of level circles whose centre leans two
/// ways as it rises and whose radius swells and shrinks, its wall two arcs that turn about it and
/// trade their lengths, read at the nearest of its circles.
#[test]
fn a_leaning_round_towers_distance_is_its_nearest_circles() {
    const TALL: f64 = 30.;
    let centre = |s: f64| [6.*(2.2*s).sin(),4.*s*s,TALL*s];
    let radius = |s: f64| 8.-3.*s+2.*(3.*s).sin();
    let pieces = 20;
    let spans: Vec<[f64;2]> = (0..pieces).map(|i| [i as f64/pieces as f64,(i+1) as f64/pieces as f64]).collect();
    let at: Vec<[f64;6]> = spans.iter().map(|[a,b]| NODES.map(|t| a+(b-a)*(t+1.)/2.)).collect();
    let stations = Arc::new(Stations::new(spans,at.clone()).unwrap());
    let walls = (0..2).map(|k| {
        let nodes = at.iter().flatten().map(|&s| {
            let (start,first) = (0.8*s,2.4+1.3*s);
            let (from,sweep) = if k == 0 { (start,first) } else { (start+first,std::f64::consts::TAU-first) };
            let (sin,cos) = from.sin_cos();
            let (c,r) = (centre(s),radius(s));
            vec![c[0],c[1],c[2],r*cos,r*sin,0.,-r*sin,r*cos,0.,sweep]
        }).collect();
        Wall {sheet:Arc::new(Sheet::new(Run::Round,stations.clone(),nodes,false).unwrap()),name:format!("arc {k}")}
    }).collect();
    let b = cad_kernel::family(&[walls],0.,None).unwrap();
    let read = Distances::new(b,1e-8,1e-8).unwrap();
    let across = |p: V,s: f64| { let c = centre(s); (p[0]-c[0]).hypot(p[1]-c[1]) };
    let within = |p: V| { let s = p[2]/TALL; (0. ..=1.).contains(&s) && across(p,s) <= radius(s) };
    let mut inside = 0;
    for p in points(400,18.,[-6.,36.]) {
        let mut want = least(|s| (across(p,s)-radius(s)).hypot(p[2]-TALL*s));
        for s in [0.,1.] { if across(p,s) <= radius(s) { want = want.min((p[2]-TALL*s).abs()) } }
        let want = if within(p) { -want } else { want };
        let n = read.nearest(p).unwrap();
        assert!((n.signed-want).abs() <= 2e-7,"{p:?}: {n:?} for {want}");
        inside += usize::from(want < 0.);
    }
    assert!(inside > 30,"{inside} inside");
    for p in points(4000,16.,[-2.,32.]) {
        let n = read.nearest(p).unwrap();
        assert!(n.signed.abs() < 1e-6 || (n.signed < 0.) == within(p),"{p:?}: {n:?}");
    }
}

/// **A wall cut into is read where it is left**: the bar bored across, no point of what is left of
/// its walls, of its ends or of the bore, sampled closely, is nearer than the distance read, and the
/// point it is read at is one of them.
#[test]
fn a_bored_wall_is_read_only_where_it_is_left() {
    let bar = Bar {h:10.,l:40.,turn:std::f64::consts::FRAC_PI_2};
    let r = 4.;
    let bore = prism(&disc([-20.,0.,20.],[1.,0.,0.],r),0.,40.).unwrap();
    let b = combined(&bar.solid(4),&bore,Op::Cut,0.).unwrap();
    let from_axis = |q: V| q[1].hypot(q[2]-20.);
    let mut left: Vec<V> = Vec::new();
    const N: usize = 240;
    for i in 0..=N { for j in 0..=N {
        let (s,u) = (i as f64/N as f64,j as f64/N as f64);
        for k in 0..4 {
            let (a,c) = (bar.corner(k,s),bar.corner(k+1,s));
            left.push(add(a,scale(sub(c,a),u)));
        }
        for z in [0.,bar.l] { left.push([20.*u-10.,20.*s-10.,z]) }
    } }
    left.retain(|&q| from_axis(q) >= r);
    for i in 0..=2*N { for j in 0..=N {
        let (x,a) = (-15.+30.*i as f64/(2*N) as f64,std::f64::consts::TAU*j as f64/N as f64);
        let q = [x,r*a.cos(),20.+r*a.sin()];
        if bar.within(q) { left.push(q) }
    } }
    let read = Distances::new(b,1e-8,1e-8).unwrap();
    let mut bored = 0;
    for p in points(300,18.,[2.,38.]) {
        let n = read.nearest(p).unwrap();
        let sampled = left.iter().map(|&q| distance(p,q)).fold(f64::INFINITY,f64::min);
        assert!(n.signed.abs() <= sampled+2e-8,"{p:?}: {n:?}, a point {sampled} off");
        assert!(sampled-n.signed.abs() < 0.2,"{p:?}: {n:?}, nothing nearer than {sampled}");
        assert!((distance(n.at,p)-n.signed.abs()).abs() < 1e-12,"{p:?}: {n:?}");
        assert!(from_axis(n.at) >= r-1e-6 && bar.distance(n.at) <= 1e-6,"{p:?}: read at {:?}, where nothing is left",n.at);
        assert_eq!(n.signed < 0.,bar.within(p) && from_axis(p) > r,"{p:?}: {n:?}");
        bored += usize::from((from_axis(n.at)-r).abs() < 1e-7);
    }
    assert!(bored > 25,"{bored} at the bore");
}

#[test]
fn a_point_is_read_the_same_whatever_was_read_before() {
    let bar = Bar {h:10.,l:40.,turn:3.5*std::f64::consts::PI};
    let ps: Vec<V> = points(1500,24.,[-12.,52.]).collect();
    let fresh = || Distances::new(bar.solid(28),1e-8,1e-8).unwrap();
    let (there,back) = (fresh(),fresh());
    let one: Vec<_> = ps.iter().map(|&p| there.nearest(p).unwrap()).collect();
    let mut two: Vec<_> = ps.iter().rev().map(|&p| back.nearest(p).unwrap()).collect();
    two.reverse();
    for ((p,a),b) in ps.iter().zip(&one).zip(&two) {
        assert_eq!((a.signed.to_bits(),a.at.map(f64::to_bits)),(b.signed.to_bits(),b.at.map(f64::to_bits)),"{p:?}: {a:?} and {b:?}");
    }
}
