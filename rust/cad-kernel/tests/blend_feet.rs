//! **A swept section's foot is the nearest point there is** (#699, `blend::Blend::inverse`,
//! `nearest`): of a coil of several turns, one whose section runs nearly along its own screw, a
//! section twisted into another, and one carried straight, for points of the patch, beside it and far off,
//! held to a scan of the whole patch each place of which nearly as near is gone down from.
use cad_kernel::blend::Blend;
use cad_kernel::geom::{Carry,Curve,DefinedSurface,Frame,Surface,V};
use cad_kernel::nurbs::interpolate;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{distance,norm,sub};
use std::sync::Arc;

/// What a foot may be off, of the patch's size.
const OFF: f64 = 1e-9;

/// A spline through a wave of `n` places from `a` to `b`, swelling `h` to either side along `side`.
fn wave(a: V,b: V,side: V,h: f64) -> Curve {
    let n = 9;
    let t: Vec<f64> = (0..n).map(|i| i as f64/(n-1) as f64).collect();
    let pts: Vec<V> = t.iter().map(|&t| std::array::from_fn(|k| a[k]+(b[k]-a[k])*t+side[k]*h*(9.*t).sin())).collect();
    Curve::BSpline(Arc::new(interpolate(&pts,&t,3).expect("a spline")))
}

/// The patches: each with how many steps of its `v` a scan is to take.
fn patches() -> Vec<(&'static str,Blend,usize)> {
    let whole = [0.,1.];
    let screw = |angle: f64,advance: f64| Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle,advance};
    let coil = wave([4.,0.,0.],[5.5,0.,0.6],[-0.3,0.,1.],0.15);
    // (a section seven degrees off the way its screw carries it at the radius 4)
    let along = wave([4.,0.,0.],[4.02,0.4,0.39],[1.,0.,0.],0.05);
    let (from,to) = (wave([-1.,0.,0.],[1.,0.2,0.],[0.,1.,0.],0.3),wave([-1.,0.,0.],[1.,0.,0.],[0.,0.,1.],0.4));
    vec![
        ("a coil",Blend::of(coil.clone(),whole,coil,whole,screw(19.,9.),false),400),
        ("a section along its screw",Blend::of(along.clone(),whole,along,whole,screw(9.,30.),false),400),
        ("one section into another",Blend::of(from.clone(),whole,to.clone(),whole,screw(2.,1.),false),60),
        ("carried straight",Blend::of(from,whole,to,whole,Carry::Line {delta:[0.5,1.,2.]},false),40),
    ]
}

/// The least distance from `p` to the patch, by a scan of it gone down from by a compass's search at
/// the nearest places that stand apart.
fn scanned(b: &Blend,grid: &[([f64;2],V)],step: [f64;2],p: V) -> f64 {
    const WAYS: [[f64;2];8] = [[1.,0.],[-1.,0.],[0.,1.],[0.,-1.],[1.,1.],[-1.,-1.],[1.,-1.],[-1.,1.]];
    let mut near: Vec<(f64,[f64;2])> = grid.iter().map(|x| (distance(x.1,p),x.0)).collect();
    near.sort_by(|a,b| a.0.total_cmp(&b.0));
    let mut seeds: Vec<[f64;2]> = Vec::new();
    for (_,x) in near {
        if seeds.len() == 4 { break }
        if seeds.iter().all(|y| (0..2).any(|k| (x[k]-y[k]).abs() > 4.*step[k])) { seeds.push(x) }
    }
    seeds.into_iter().map(|mut x| {
        let (mut d,mut h) = (distance(b.d1(x).0,p),step);
        for _ in 0..40 {
            for _ in 0..60 {
                let mut to = (d,x);
                for w in WAYS {
                    let y = [0,1].map(|k| (x[k]+w[k]*h[k]).clamp(0.,1.));
                    let e = distance(b.d1(y).0,p);
                    if e < to.0 { to = (e,y) }
                }
                if !(to.0 < d) { break }
                (d,x) = to;
            }
            h = h.map(|x| 0.5*x);
        }
        d
    }).fold(f64::INFINITY,f64::min)
}

/// No foot is farther than the scan's nearest, whatever was asked before it, and a point of the patch
/// is its own.
#[test]
fn a_swept_sections_foot_is_its_nearest_point() {
    for (name,b,m) in patches() {
        let n = 40;
        let step = [1./n as f64,1./m as f64];
        let grid: Vec<([f64;2],V)> = (0..=n).flat_map(|i| (0..=m).map(move |j| [i as f64/n as f64,j as f64/m as f64])).map(|uv| (uv,b.d1(uv).0)).collect();
        let (lo,hi) = grid.iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(lo,hi),x| (std::array::from_fn(|k| x.1[k].min(lo[k])),std::array::from_fn(|k| x.1[k].max(hi[k]))));
        let size = norm(sub(hi,lo));
        let s = Surface::Defined(Frame::about([0.;3],[0.,0.,1.]),DefinedSurface::new(b.clone()));
        let mut rng = Rng::new(699);
        for i in 0..60 {
            let uv = [rng.uniform(0.,1.),rng.uniform(0.,1.)];
            let on = b.d1(uv).0;
            assert!(distance(b.d1(s.inverse(on)).0,on) <= OFF*size,"{name}: its own point {on:?}");
            // beside it by a millionth to a tenth of its size, and in a box twice its own
            let r = size*[1e-6,1e-4,1e-2,1e-1][i%4];
            let p: V = if i%2 == 0 { std::array::from_fn(|k| on[k]+r*rng.uniform(-1.,1.)) }
                else { std::array::from_fn(|k| lo[k]+(hi[k]-lo[k])*rng.uniform(-0.5,1.5)) };
            let (d,least) = (distance(b.d1(s.inverse(p)).0,p),scanned(&b,&grid,step,p));
            assert!(d <= least+OFF*size,"{name}: {p:?} stands {least} off and is read {d}");
        }
    }
}

/// **A point between two parts of a patch a thousandth to a millionth of its size apart is read on the
/// nearer**, from a hint on the other: a section doubled back beside itself, carried straight and
/// screwed. A settled foot near its point taken for the nearest, unproved, gives the other arm.
#[test]
fn a_point_between_two_near_arms_is_read_on_the_nearer() {
    for gap in [1e-3,1e-4,1e-5,2e-6] {
        // out along `y = 0`, round a bend, and back along `y = gap`
        let n = 24;
        let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
        let pts: Vec<V> = t.iter().map(|&t| {
            let a = std::f64::consts::PI*t;
            [2.+a.sin(),0.5*gap*(1.-a.cos()),0.]
        }).collect();
        let c = Curve::BSpline(Arc::new(interpolate(&pts,&t,3).expect("a spline")));
        for carry in [Carry::Line {delta:[0.,0.,1.]},Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:0.7,advance:1.}] {
            let b = Blend::of(c.clone(),[0.,1.],c.clone(),[0.,1.],carry,false);
            let s = Surface::Defined(Frame::about([0.;3],[0.,0.,1.]),DefinedSurface::new(b.clone()));
            for (u,other) in [(0.2,0.8),(0.8,0.2),(0.3,0.7),(0.1,0.9)] {
                let (x,y) = (b.d1([u,0.4]).0,b.d1([other,0.4]).0);
                // a quarter of the way to the other arm
                let p: V = std::array::from_fn(|k| x[k]+0.25*(y[k]-x[k]));
                let foot = s.inverse(p);
                assert!((foot[0] < 0.5) == (u < 0.5),"{gap}: a point by {u} read at {foot:?}");
                assert!(distance(b.d1(foot).0,p) <= distance(x,p)+1e-10,"{gap}: {foot:?}");
            }
        }
    }
}

/// The bar 20 square turned seven quarters over a height of 40: its section's corners in order.
const CORNERS: [V;4] = [[10.,10.,0.],[-10.,10.,0.],[-10.,-10.,0.],[10.,-10.,0.]];
const TURN: f64 = 3.5*std::f64::consts::PI;

/// The bar's four walls, wall `k` from corner `k` to the next.
fn bar_walls() -> Vec<Surface> {
    use cad_kernel::build::{screwed,Profile,ProfileEdge};
    let edges = (0..4).map(|k| ProfileEdge::Line {a:CORNERS[k],b:CORNERS[(k+1)%4]}).collect();
    let section = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()};
    let bar = screwed(&section,[0.;3],[0.,0.,1.],TURN,40.).unwrap();
    (0..4).map(|k| {
        let starts = |s: &Surface| s.kind() == "blend" && distance(s.point([0.,0.]),CORNERS[k]) < 1e-9 && distance(s.point([1.,0.]),CORNERS[(k+1)%4]) < 1e-9;
        bar.faces().iter().map(|f| &f.surface).find(|s| starts(s)).expect("a wall from each corner").clone()
    }).collect()
}

/// How far `p` stands from wall `k` of the bar, by none of the kernel's search: each level of the wall is a
/// line of 20, a point's distance from it in closed form, so the least is a search in the height alone.
fn off_wall(k: usize,p: V) -> f64 {
    const LEVELS: usize = 1600;
    let (a,b) = (CORNERS[k],CORNERS[(k+1)%4]);
    let along = [(b[0]-a[0])/20.,(b[1]-a[1])/20.];
    let off = |t: f64| -> f64 {
        // `p` in the section's own frame at the level `t`
        let (sin,cos) = (TURN*t).sin_cos();
        let d = [cos*p[0]+sin*p[1]-a[0],cos*p[1]-sin*p[0]-a[1]];
        let x = (d[0]*along[0]+d[1]*along[1]).clamp(0.,20.);
        norm([d[0]-x*along[0],d[1]-x*along[1],p[2]-40.*t])
    };
    let level = |k: usize| k as f64/LEVELS as f64;
    let at: Vec<f64> = (0..=LEVELS).map(|k| off(level(k))).collect();
    (0..=LEVELS).filter(|&k| (k == 0 || at[k] <= at[k-1]) && (k == LEVELS || at[k] <= at[k+1])).map(|k| {
        let (mut lo,mut hi) = (level(k.saturating_sub(1)),level((k+1).min(LEVELS)));
        for _ in 0..60 {
            let (x,y) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.);
            if off(x) <= off(y) { hi = y } else { lo = x }
        }
        off(0.5*(lo+hi)).min(at[k])
    }).fold(f64::INFINITY,f64::min)
}

/// Every wall's foot is its nearest point: of the first `about` points of an even spread round the bar,
/// and of the first `beside` of each wall, on it and off it to either side by up to a hundredth, a point far
/// off asked before each so that nothing kept from the last is near.
fn bar_read(about: usize,beside: usize) {
    let walls = bar_walls();
    let spread = |i: usize| [0.8191725134,0.6710436067,0.5497004779].map(|g: f64| (0.5+g*i as f64).fract());
    for i in 0..about {
        let [a,b,c] = spread(i);
        let p = [16.*(2.*a-1.),16.*(2.*b-1.),48.*c-4.];
        for (k,s) in walls.iter().enumerate() {
            let (d,least) = (distance(s.point(s.inverse(p)),p),off_wall(k,p));
            assert!((d-least).abs() <= 1e-8,"{p:?} stands {least} off wall {k} and is read {d}");
        }
    }
    for (k,s) in walls.iter().enumerate() {
        for i in 0..beside {
            let [u,v,_] = spread(i);
            let (on,n) = (s.point([u,v]),s.normal([u,v]).expect("a normal"));
            for off in [0.,1e-7,-1e-7,1e-5,-1e-5,1e-3,-1e-3,1e-2,-1e-2] {
                let p: V = std::array::from_fn(|k| on[k]+off*n[k]);
                s.inverse([p[0]+900.,p[1]-700.,p[2]+500.]);
                let d = distance(s.point(s.inverse(p)),p);
                assert!(d <= off.abs()+1e-8,"{p:?}, {off} off wall {k}, is read {d}");
            }
        }
    }
}

/// **The walls of a bar turned seven quarters are read at their nearest points** (#699). About it a third of
/// the points were read on another turn, up to 5.1 too far; on a wall, up to 1.7e-3 off it, and a
/// ten-millionth beside one 5.4e-3.
#[test]
fn a_bar_turned_seven_quarters_is_read_at_its_walls_nearest_points() {
    bar_read(300,30);
    let walls = bar_walls();
    for (p,off) in [([9.098994075982558,-10.604888089919033,16.82116754399999],0.),([9.098994041193016,-10.604888086834583,16.821167637702573],1e-7),
        ([0.29105568968426265,12.265044802674867,37.6658570102529],1e-5),([-9.644736192055085,5.959818594047995,5.4977574781122645],1e-2)] {
        let least = walls.iter().map(|s| { s.inverse([900.,-700.,500.]); distance(s.point(s.inverse(p)),p) }).fold(f64::INFINITY,f64::min);
        assert!((least-off).abs() <= 1e-2*off+1e-8,"{p:?}, {off} off the bar, is read {least}");
    }
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, 56,000 feet on a bar's walls")]
fn every_point_about_a_bar_turned_seven_quarters_is_read_at_its_walls_nearest_points() { bar_read(5000,1000) }
