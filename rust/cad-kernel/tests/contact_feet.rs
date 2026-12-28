//! **A rounded polyhedron's contact patches are read at their nearest point** (#699): the patches a
//! rolling polyhedron leaves, its edges rounded and sharp, for points on them, beside them and off
//! them, held to a scan of the whole patch each place of which nearly as near is gone down from.
use cad_kernel::geom::{self,DefinedSurface,Surface,V};
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{distance,norm,sub};
use cad_kernel::{build,rounds,sweeps,Brep};
use std::f64::consts::{PI,TAU};

/// What a foot may be off, of the patch's size.
const OFF: f64 = 1e-9;

/// A drafted prism on `sides` corners about `(3, 0)`, its edges rounded by `r` where that is not 0.
fn tool(sides: usize,radius: f64,turn: f64,draft: f64,r: f64) -> Brep {
    let points: Vec<V> = (0..sides).map(|j| { let a = j as f64*TAU/sides as f64+turn; [3.+radius*a.cos(),radius*a.sin(),0.] }).collect();
    let section = build::Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![crate::brep::poly(&points)]};
    let block = build::drafted(&section,1.4,2.6,draft).unwrap();
    if r == 0. { return block }
    let edges: Vec<usize> = (0..block.edges().len()).collect();
    rounds::rounded(&block,&edges,r,geom::tolerance(block.size())).unwrap()
}

/// One turn about the drawing's `z` through `a`, seen from one about its `x` through `b`.
fn path(a: V,b: V,rate: f64) -> Trajectory {
    let spin = |origin,axis,ratio| Box::new(Trajectory::Twist(Screw {origin,axis,ratio,advance:0.}));
    Trajectory::Relative {source:spin(a,[0.,0.,1.],rate),observer:spin(b,[1.,0.,0.],1.)}
}

/// The contact patches of each roll.
pub(crate) fn patches() -> Vec<(&'static str,Vec<DefinedSurface>)> {
    let near = path([2.,0.,0.],[0.,0.5,0.5],0.5);
    let far = path([2.,-80.,0.],[0.,80.,-80.],0.8);
    [("a rounded prism on five",tool(5,0.7,0.15,0.,0.18),&near,150f64.to_radians()/2.),
     ("a rounded box",tool(4,0.6*2f64.sqrt(),PI/4.,0.01,0.18),&near,20f64.to_radians()/2.),
     ("a rounded prism on eight",tool(8,0.6,0.15,0.,0.08),&far,0.002),
     ("a sharp prism on eight",tool(8,0.6,0.15,0.,0.),&far,0.002)].into_iter().map(|(name,t,path,h)| {
        let b = sweeps::sweep(&t,path,[h,-h],geom::tolerance(t.size())).unwrap().built().unwrap();
        let on = b.faces().iter().filter_map(|f| match &f.surface { Surface::Defined(_,d) => Some(d.clone()),_ => None }).collect();
        (name,on)
    }).collect()
}

/// The least distance from `p` to the patch, by the grid's places nearest `p` gone down from by a
/// compass's search.
fn scanned(d: &DefinedSurface,grid: &[([f64;2],V)],step: [f64;2],p: V) -> f64 {
    const WAYS: [[f64;2];8] = [[1.,0.],[-1.,0.],[0.,1.],[0.,-1.],[1.,1.],[-1.,-1.],[1.,-1.],[-1.,1.]];
    let domain = d.domain();
    let mut near: Vec<(f64,[f64;2])> = grid.iter().map(|x| (distance(x.1,p),x.0)).collect();
    near.sort_by(|a,b| a.0.total_cmp(&b.0));
    let mut seeds: Vec<[f64;2]> = Vec::new();
    for (_,x) in near {
        if seeds.len() == 3 { break }
        if seeds.iter().all(|y| (0..2).any(|k| (x[k]-y[k]).abs() > 3.*step[k])) { seeds.push(x) }
    }
    seeds.into_iter().map(|mut x| {
        let (mut least,mut h) = (distance(d.d1(x).0,p),step);
        for _ in 0..36 {
            for _ in 0..40 {
                let mut to = (least,x);
                for w in WAYS {
                    let y: [f64;2] = std::array::from_fn(|k| (x[k]+w[k]*h[k]).clamp(domain[k][0],domain[k][1]));
                    let e = distance(d.d1(y).0,p);
                    if e < to.0 { to = (e,y) }
                }
                if !(to.0 < least) { break }
                (least,x) = to;
            }
            h = h.map(|x| 0.5*x);
        }
        least
    }).fold(f64::INFINITY,f64::min)
}

/// No foot is farther than the scan's nearest, and a point of the patch is its own.
#[test]
fn a_contact_patchs_foot_is_its_nearest_point() {
    let mut kinds = std::collections::BTreeMap::new();
    let mut wrong = Vec::new();
    for (name,patches) in patches() {
        assert!(!patches.is_empty(),"{name}: no contact patch");
        for (k,d) in patches.iter().step_by(patches.len().div_ceil(6)).enumerate() {
            *kinds.entry(d.kind()).or_insert(0) += 1;
            let ([u,t],n) = (d.domain(),16);
            let step = [(u[1]-u[0])/n as f64,(t[1]-t[0])/n as f64];
            let grid: Vec<([f64;2],V)> = (0..=n).flat_map(|i| (0..=n).map(move |j| [u[0]+step[0]*i as f64,t[0]+step[1]*j as f64])).map(|uv| (uv,d.d1(uv).0)).collect();
            let (lo,hi) = grid.iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(lo,hi),x| (std::array::from_fn(|k| x.1[k].min(lo[k])),std::array::from_fn(|k| x.1[k].max(hi[k]))));
            let size = norm(sub(hi,lo));
            let mut rng = Rng::new(699);
            for i in 0..30 {
                let uv = [rng.uniform(u[0],u[1]),rng.uniform(t[0],t[1])];
                let on = d.d1(uv).0;
                assert!(distance(d.d1(d.inverse(on)).0,on) <= OFF*size,"{name} {k}: its own point {on:?}");
                let r = size*[1e-6,1e-3,1e-1][i/2%3];
                let p: V = if i%2 == 0 { std::array::from_fn(|k| on[k]+r*rng.uniform(-1.,1.)) }
                    else { std::array::from_fn(|k| lo[k]+(hi[k]-lo[k])*rng.uniform(-1.,2.)) };
                let (at,least) = (distance(d.d1(d.inverse(p)).0,p),scanned(d,&grid,step,p));
                if at > least+OFF*size { wrong.push(format!("{name} {k} ({}): {p:?} stands {least} off and is read {at}, the patch {size} across",d.kind())) }
            }
        }
    }
    assert!(wrong.is_empty(),"{} feet wrong of the patches {kinds:?}\n{}",wrong.len(),wrong[..wrong.len().min(12)].join("\n"));
    assert_eq!(kinds.keys().copied().collect::<Vec<_>>(),["rounded polyhedron contact","swept edge"]);
}
