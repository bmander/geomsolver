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
