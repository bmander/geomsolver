//! **The nearest point of an affine image is the nearest there is** (#699, `affine::Mapped`,
//! `nearest`): of every kind of surface a map wraps — a cone, a torus, a revolution, an extrusion, a
//! canal — and of a canal's edge, under a shear, a stretch, a map reversing space and a stretch of a
//! hundred, for points in the solid, beside it and far off, held to a scan of the whole surface each
//! place of which nearly as near is gone down from. The preimage's foot, gone down from alone, stopped
//! short of the nearest or on another stretch of it in one point in seven.
use crate::affine::{maps,solids};
use cad_kernel::affine::Affine;
use cad_kernel::build::{cone,torus};
use cad_kernel::geom::{curve_domain,Curve,Frame,Surface,V};
use cad_kernel::topo::{Brep,EdgeCurve};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::distance;
use std::f64::consts::TAU;

/// What a foot may be off, of the solid's size.
const OFF: f64 = 1e-9;

/// The least distance from `p` over a box of parameters by a scan, gone down from at the nearest
/// places of it that stand apart: no use of a derivative, nor of what the kernel reads.
pub(crate) struct Scan<'a> { point: &'a dyn Fn([f64;2]) -> V,over: [[f64;2];2],step: [f64;2],at: Vec<([f64;2],V)> }

impl<'a> Scan<'a> {
    pub(crate) fn new(over: [[f64;2];2],n: [usize;2],point: &'a dyn Fn([f64;2]) -> V) -> Scan<'a> {
        let step = [0,1].map(|k| (over[k][1]-over[k][0])/n[k].max(1) as f64);
        let at = (0..=n[0]).flat_map(|i| (0..=n[1]).map(move |j| [i,j]))
            .map(|k| [0,1].map(|w| over[w][0]+step[w]*k[w] as f64)).map(|x| (x,point(x))).collect();
        Scan {point,over,step,at}
    }
    pub(crate) fn nearest(&self,p: V) -> f64 {
        let mut near: Vec<(f64,[f64;2])> = self.at.iter().map(|x| (distance(x.1,p),x.0)).collect();
        near.sort_by(|a,b| a.0.total_cmp(&b.0));
        let mut seeds: Vec<[f64;2]> = Vec::new();
        for (_,x) in near {
            if seeds.len() == 5 { break }
            if seeds.iter().all(|y| (0..2).any(|k| (x[k]-y[k]).abs() > 4.*self.step[k])) { seeds.push(x) }
        }
        seeds.into_iter().map(|x| self.down(p,x)).fold(f64::INFINITY,f64::min)
    }
    /// A compass's search from `x`, its steps halved where none comes nearer.
    fn down(&self,p: V,mut x: [f64;2]) -> f64 {
        const WAYS: [[f64;2];8] = [[1.,0.],[-1.,0.],[0.,1.],[0.,-1.],[1.,1.],[-1.,-1.],[1.,-1.],[-1.,1.]];
        let (mut d,mut h) = (distance((self.point)(x),p),self.step);
        for _ in 0..44 {
            for _ in 0..60 {
                let mut to = (d,x);
                for w in WAYS {
                    let y = [0,1].map(|k| (x[k]+w[k]*h[k]).clamp(self.over[k][0],self.over[k][1]));
                    let e = distance((self.point)(y),p);
                    if e < to.0 { to = (e,y) }
                }
                if !(to.0 < d) { break }
                (d,x) = to;
            }
            h = h.map(|x| 0.5*x);
        }
        d
    }
}

/// The parameters a surface's scan runs over; a ruling's length as far as the solid's size, `l`, asks.
pub(crate) fn over(s: &Surface,l: f64) -> [[f64;2];2] {
    match s {
        Surface::Torus(..) => [[0.,TAU];2],
        Surface::Cone(..) => [[0.,TAU],[-l,l]],
        Surface::Extrusion(_,c) => [curve_domain(c).unwrap(),[-l,l]],
        Surface::Revolution(_,c) => [[0.,TAU],curve_domain(c).unwrap()],
        _ => [[0.,1.];2],
    }
}

/// Points about a solid: half in the box it fills, half in one ten times as wide.
fn about(b: &Brep,n: usize,seed: u32) -> (Vec<V>,f64) {
    let (lo,hi) = b.bounds();
    let mut rng = Rng::new(seed);
    let at = (0..n).map(|k| {
        let w = if k%2 == 0 { 1. } else { 10. };
        std::array::from_fn(|i| 0.5*(lo[i]+hi[i]+w*(hi[i]-lo[i])*(2.*rng.next()-1.)))
    }).collect();
    (at,distance(lo,hi))
}

fn held_to_a_scan(what: &str,m: &Brep,points: usize,grid: usize) -> usize {
    let (at,l) = about(m,points,7);
    let mut read = 0;
    for f in m.faces() {
        let s = &f.surface;
        let Surface::Affine(q) = s else { continue };
        if matches!(q.of,Surface::Sphere(..) | Surface::Cylinder(..)) { continue }
        let point = |uv: [f64;2]| s.point(uv);
        let scan = Scan::new(over(&q.of,20.*l/q.stretch[0].min(1.)),[grid;2],&point);
        for &p in &at {
            let uv = s.inverse(p);
            let (d,want) = (distance(s.point(uv),p),scan.nearest(p));
            assert!(d <= want+OFF*l,"{what}, its {}: {p:?} read {d} off at {uv:?}, {want} off elsewhere ({:e} of its size)",q.of.kind(),(d-want)/l);
            // (and held to the patch, where it ends)
            if matches!(q.of,Surface::Defined(..) | Surface::Revolution(..)) { assert!((-1e-12..=1.+1e-12).contains(&uv[1]),"{what}: a foot off its patch at {uv:?}") }
            // its own point read there again (an extrusion's past its curve's end is on its tangent)
            let on = s.point(uv);
            let end = matches!(q.of,Surface::Extrusion(..)) && !(0.01..=0.99).contains(&uv[0]);
            assert!(end || distance(s.point(s.inverse(on)),on) <= 1e-13*(1.+l),"{what}, its {}: a point of it not read on it",q.of.kind());
        }
        read += 1;
    }
    read
}

#[test]
fn an_images_foot_is_its_nearest_point() {
    let mut read = 0;
    for (name,b) in solids() { for (map,a) in maps() { read += held_to_a_scan(&format!("{name} under the {map}"),&b.mapped(&a),40,60) } }
    assert!(read >= 18,"only {read} images read");
}

/// Under a stretch of a hundred, where the preimage's metric says least of space's.
#[test]
fn a_strongly_stretched_images_foot_is_its_nearest_point() {
    let a = Affine::stretch(&Frame::new([0.5,0.,0.],[0.3,0.4,1.],[1.,-0.2,0.]),[100.,1.,0.1]).unwrap();
    for (name,b) in solids() { held_to_a_scan(&format!("{name} stretched"),&b.mapped(&a),12,200); }
}

/// **Where every place is as near**: a ring and a cone stretched along their own axes, asked on
/// them, in closed form — the ring's section an ellipse, 1 across by `k` along, 3 from the axis.
#[test]
fn a_foot_is_found_where_a_whole_circle_is_as_near() {
    let z = Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]);
    let k = 1.7;
    let a = Affine::stretch(&z,[1.,1.,k]).unwrap();
    let ring = torus([0.;3],[0.,0.,1.],3.,1.).unwrap().mapped(&a);
    let s = &ring.faces()[0].surface;
    let off = |h: f64| (0..200_000).map(|i| { let (s,c) = (TAU*i as f64/200_000.).sin_cos(); (3.+c).hypot(k*s-h) }).fold(f64::INFINITY,f64::min);
    for h in [0.,0.3,5.] {
        let p = [0.,0.,h];
        let d = distance(s.point(s.inverse(p)),p);
        assert!((d-off(h)).abs() <= 1e-8,"{h} up the axis: {d} against {}",off(h));
    }
    let c = cone([0.;3],[0.,0.,1.],1.5,0.,2.).unwrap().mapped(&a);
    let s = &c.faces().iter().find(|f| matches!(f.surface,Surface::Affine(_))).expect("a cone's image").surface;
    // its generator falls 1.5 across in `2k` up to its apex
    for h in [0.,1.,2.] {
        let p = [0.,0.,h];
        let (d,want) = (distance(s.point(s.inverse(p)),p),(2.*k-h)*1.5/(2.*k).hypot(1.5));
        assert!((d-want).abs() <= 1e-12,"{h} up the cone's axis: {d} against {want}");
    }
}

/// **A tie the image does not turn about ends too**: a ring stretched along its spine at a point,
/// its section there a circle still, asked at that circle's centre and a rounding off it, every
/// place of the circle as near: its radius, and the search ended.
#[test]
fn a_foot_is_found_where_one_section_is_as_near() {
    let ring = torus([0.;3],[0.,0.,1.],3.,1.).unwrap();
    let m = ring.mapped(&Affine::stretch(&Frame::new([0.;3],[0.,1.,0.],[1.,0.,0.]),[1.,1.,1.7]).unwrap());
    let s = &m.faces()[0].surface;
    let from = std::time::Instant::now();
    for off in [0.,1e-15,1e-12,1e-9,1e-6] {
        let p = [3.+off,0.,0.];
        let d = distance(s.point(s.inverse(p)),p);
        assert!((d-(1.-off)).abs() <= 1e-9,"{off:e} off the centre: {d}");
    }
    assert!(from.elapsed().as_secs_f64() < 5.,"the ties took {:?}",from.elapsed());
}

#[test]
fn an_images_edge_is_read_at_its_nearest_point() {
    let mut read = 0;
    for (name,b) in solids() { for (map,a) in maps() {
        let m = b.mapped(&a);
        let (at,l) = about(&m,60,11);
        for e in m.edges() {
            let EdgeCurve::Curve(c @ Curve::Affine(_)) = &e.curve else { continue };
            let point = |x: [f64;2]| c.point(x[0]);
            let scan = Scan::new([curve_domain(c).unwrap(),[0.,0.]],[2000,0],&point);
            for &p in &at {
                let (d,want) = (distance(c.point(c.inverse(p)),p),scan.nearest(p));
                assert!(d <= want+OFF*l,"{name} under the {map}: an edge read {d} from {p:?}, {want} elsewhere");
                // (a place on the curve, not past an end of it)
                assert!(d >= want-OFF*l,"{name} under the {map}: an edge read {d} from {p:?}, nearer than any point of it, {want}");
            }
            read += 1;
        }
    } }
    assert!(read > 0,"no edge's image read");
}
