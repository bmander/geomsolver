//! **Every kind of surface whose foot is promised to be the nearest is read there** (#699): one or two
//! of each kind, at points on it, beside it, about it and far off, held to a scan of the whole surface.
//! The census of every solid the suite builds, which this is a small fixed part of, took twelve
//! minutes; the bar is its own.
//!
//! A kind added to `Surface` is placed in `promised` or the suite does not build, and a kind promised
//! has a surface here or the test fails.
use crate::affine_feet::{over,Scan};
use cad_kernel::geom::{DefinedSurface,Frame,Surface,V};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{add,cross,distance,norm,scale};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2,TAU};
use std::sync::Arc;

/// What a foot may be farther than the nearest, of the surface's size.
const BAR: f64 = 1e-9;

/// How many points of each group a surface is read at.
const POINTS: usize = 10;

/// The kinds of surface whose foot is the nearest there is (`Surface::inverse`), by name; none for a
/// kind that promises a foot of the normal alone: a sheet's offset, a pipe about a curve, and what a
/// feature defines where it does not say so (a face family's wall).
fn promised(s: &Surface) -> Option<&'static str> {
    match s {
        Surface::Plane(..) => Some("plane"),
        Surface::Cylinder(..) => Some("cylinder"),
        Surface::Cone(..) => Some("cone"),
        Surface::Sphere(..) => Some("sphere"),
        Surface::Torus(..) => Some("torus"),
        Surface::Extrusion(..) => Some("extrusion"),
        Surface::Revolution(..) => Some("revolution"),
        Surface::BSpline(..) => Some("sheet"),
        Surface::Affine(..) => Some("image"),
        Surface::Defined(_,d) => ["blend","rounded polyhedron contact","swept edge"].into_iter().find(|k| *k == d.kind()),
        Surface::Offset(..) | Surface::Tube(..) => None,
    }
}
const KINDS: [&str;12] = ["blend","cone","cylinder","extrusion","image","plane","revolution","rounded polyhedron contact",
    "sheet","sphere","swept edge","torus"];

/// The surfaces read, each with the box of parameters it is read over and how many steps a scan of it
/// takes along each.
fn surfaces() -> Vec<(String,Surface,[[f64;2];2],[usize;2])> {
    let mut all = Vec::new();
    let shear = crate::affine::maps().swap_remove(0).1;
    for (name,b) in crate::affine::solids() {
        let l = b.size();
        for f in b.faces() {
            let s = &f.surface;
            let bx = match s {
                Surface::Plane(_) => [[-l,l];2],
                Surface::Cylinder(..) => [[0.,TAU],[-l,l]],
                Surface::Sphere(..) => [[0.,TAU],[-FRAC_PI_2,FRAC_PI_2]],
                _ => over(s,l),
            };
            // (one plane is as good as another)
            if matches!(s,Surface::Plane(_)) && name != "box" || all.iter().any(|x: &(String,Surface,_,_)| x.0 == format!("{name}, {}",s.kind())) { continue }
            all.push((format!("{name}, {}",s.kind()),s.clone(),bx,[48,32]));
            all.push((format!("{name}, {}, sheared",s.kind()),s.mapped(&shear).0,bx,[48,32]));
        }
    }
    let world = Frame::about([0.;3],[0.,0.,1.]);
    for (name,rational,shut) in [("a crumpled sheet",false,false),("a rational sheet",true,false),("a sheet shut to a point",true,true)] {
        all.push((name.into(),Surface::BSpline(world,Arc::new(crate::net_inverse::crumpled(3,2.,rational,shut))),[[0.,1.];2],[60,40]));
    }
    for (name,b,m) in crate::blend_feet::patches() {
        all.push((name.into(),Surface::Defined(world,DefinedSurface::new(b)),[[0.,1.];2],[40,m]));
    }
    for (name,patches) in crate::contact_feet::patches() {
        let mid = patches.len()/2;
        let d = patches[mid].clone();
        let bx = d.domain();
        all.push((name.into(),Surface::Defined(world,d),bx,[24,24]));
    }
    all
}

#[test]
fn every_kind_promised_the_nearest_point_is_read_there() {
    let mut read: BTreeMap<&str,usize> = BTreeMap::new();
    let mut wrong = Vec::new();
    for (name,s,bx,n) in surfaces() {
        // (a similar image is of the kind it maps, and a plane's image a plane)
        let kind = promised(&s).unwrap_or_else(|| panic!("{name}: a {} is not promised",s.kind()));
        let point = |uv: [f64;2]| s.point(uv);
        let scan = Scan::new(bx,n,&point);
        let mut rng = Rng::new(699);
        let some: Vec<V> = (0..200).map(|_| point(bx.map(|[a,b]| rng.uniform(a,b)))).collect();
        let (lo,hi) = some.iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(lo,hi),x| (std::array::from_fn(|k| lo[k].min(x[k])),std::array::from_fn(|k| hi[k].max(x[k]))));
        let l = distance(lo,hi);
        for group in ["on","beside","about","far"] {
            for _ in 0..POINTS {
                let uv = bx.map(|[a,b]| rng.uniform(a,b));
                let (x,du,dv) = s.d1(uv);
                let off = l*10f64.powf(rng.uniform(-4.,-1.))*rng.uniform(-1.,1.).signum();
                let w = if group == "about" { 0.75 } else { 10. };
                let p: V = match group {
                    "on" => x,
                    "beside" => { let n = cross(du,dv); add(x,scale(n,off/norm(n))) }
                    _ => std::array::from_fn(|k| 0.5*(lo[k]+hi[k])+w*l*rng.uniform(-1.,1.)),
                };
                let at = distance(s.point(s.inverse(p)),p);
                let least = if group == "on" { 0. } else { scan.nearest(p) };
                *read.entry(kind).or_insert(0) += 1;
                // (nearer than the scan is no fault: a ruling runs on past the box it is scanned over)
                if !(at <= least+BAR*l) { wrong.push(format!("{name}, {group}: {p:?} stands {least:e} off and is read {at:e}, {:.1e} of its size",(at-least)/l)) }
            }
        }
    }
    assert!(wrong.is_empty(),"{} feet wrong of {read:?}\n{}",wrong.len(),wrong.join("\n"));
    assert_eq!(read.keys().copied().collect::<Vec<_>>(),KINDS,"a kind promised is not read, or one read is not listed");
}

/// The least distance from `p` to `at` over `[a, b]`: of `n` even places and a golden section's search
/// about each nearer than those beside it. No more than the true least by its own rounding.
fn scanned(at: &dyn Fn(f64) -> V,[a,b]: [f64;2],p: V,n: usize) -> (f64,f64) {
    let d = |t: f64| { let d = distance(at(t),p); if d.is_finite() { d } else { f64::MAX } };
    let t = |k: usize| a+(b-a)*k as f64/n as f64;
    let read: Vec<f64> = (0..=n).map(|k| d(t(k))).collect();
    let mut best = (f64::MAX,a);
    for k in 0..=n {
        if read[k] < best.0 { best = (read[k],t(k)) }
        if (k > 0 && read[k-1] < read[k]) || (k < n && read[k+1] < read[k]) { continue }
        let (mut lo,mut hi) = (t(k.saturating_sub(1)),t((k+1).min(n)));
        for _ in 0..60 {
            let (x,y) = (hi-0.618*(hi-lo),lo+0.618*(hi-lo));
            if d(x) < d(y) { hi = y } else { lo = x }
        }
        let m = 0.5*(lo+hi);
        if d(m) < best.0 { best = (d(m),m) }
    }
    best
}

/// **A plane's cut of a thread gives the nearest point of its edge, and of the whole cut** (#699): the
/// hobbing worm's flanks cut off by its end planes, read at points about them and at one beside the
/// worm, whose foot on the whole cut Newton's method had put on another turn, 23.8 off, and so on
/// the edge at its end, 12.17 off: the edge passes it at 9.64. The depth read there was a point's
/// 10.8 inside a tool it stands outside. And a square thread's of four turns, cut along its axis: a
/// thirty-second of its cut holds where it runs off to infinity and places beside it, which a search
/// gave up together, 17.8 off where 0.24 is right.
#[test]
fn a_threads_cut_edge_is_read_at_its_nearest_point() {
    use cad_kernel::{geom::Curve,query::Located,topo::EdgeCurve};
    let worm = crate::swept_generated::worm_thread([0.,30.,10.],0.,52.);
    let bar = crate::swept_rings::polygon(&[[4.,0.,-1.],[12.,0.,-1.],[12.,0.,1.],[4.,0.,1.]]);
    let square = cad_kernel::build::screwed(&bar,[0.;3],[0.,0.,1.],4.3*TAU,4.3*6.).unwrap();
    let square = cad_kernel::build::kept(&square,[0.,8.,0.],[0.,1.,0.],0.).unwrap();
    let mut rng = Rng::new(699);
    let (mut read,mut wrong) = (0,Vec::new());
    for thread in [&worm,&square] { let located = Located::new(thread,1e-7); for (i,e) in thread.edges().iter().enumerate() {
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        if !matches!(c,Curve::Defined(d) if d.kind() == "sheet cut") { continue }
        let size = distance(c.point(e.t[0]),c.point(e.t[1])).max(1.);
        let mut points = vec![[-6.848724782222867,23.899896236268503,-4.657252309246722]];
        for k in 0..60 {
            let on = c.point(rng.uniform(e.t[0],e.t[1]));
            let off = size*[0.,0.03,0.3,3.][k%4];
            points.push(add(on,[0;3].map(|_| off*rng.uniform(-1.,1.))));
        }
        for p in points {
            let at = |t: f64| c.point(t);
            for (what,d,[a,b]) in [("the edge",located.nearest(i as u32,p).1,e.t),("the cut",distance(c.point(c.inverse(p)),p),[0.,1.])] {
                let least = scanned(&at,[a,b],p,2000).0;
                read += 1;
                if d > least+BAR*size || what == "the cut" && !passed(c,p,d,size) { wrong.push((i,what,p,d,least)) }
            }
        }
    } }
    assert!(read >= 1000,"feet read: {read}");
    assert!(wrong.is_empty(),"{} of {read} (edge, of what, point, distance given, nearest): {:?}",wrong.len(),&wrong[..wrong.len().min(6)]);
}

/// Whether `c` tells right that it passes within a little more than `d` of `p`, its nearest `d` off, and
/// not within a little less (`Curve::passes`).
fn passed(c: &cad_kernel::geom::Curve,p: V,d: f64,size: f64) -> bool {
    let by = 1e-3*d+BAR*size;
    c.passes(p,d+by) && (d <= by || !c.passes(p,d-by))
}

/// `c`'s feet over `span` at `n` points about it held to a scan of `steps` places: how many were read,
/// and those farther than the nearest, or told wrong of (`passed`; point, distance given, nearest).
fn feet_wrong(c: &cad_kernel::geom::Curve,span: [f64;2],n: usize,steps: usize,rng: &mut Rng) -> Vec<(V,f64,f64)> {
    let ends: Vec<V> = (0..=32).map(|k| c.point(span[0]+(span[1]-span[0])*k as f64/32.)).collect();
    let size = ends.iter().map(|&p| distance(p,ends[0])).fold(0.,f64::max);
    (0..n).filter_map(|k| {
        let on = c.point(rng.uniform(span[0],span[1]));
        let off = size*[0.,0.03,0.3,3.][k%4];
        let p = add(on,[0;3].map(|_| off*rng.uniform(-1.,1.)));
        let d = distance(c.point(c.inverse(p)),p);
        let least = scanned(&|t| c.point(t),span,p,steps).0;
        (d > least+BAR*size || !passed(c,p,d,size)).then_some((p,d,least))
    }).collect()
}

/// **A spline's foot is the nearest there is, a needle of it a thousandth of its length wide among its
/// spans** (#699): cubics through a bell so narrow, plane and in space. Newton's
/// method from the nearest sample, on the needle, stepped off it onto the slack curve beside.
#[test]
fn a_splines_needle_is_read_at_its_nearest_point() {
    use cad_kernel::{geom::Curve,nurbs::interpolate};
    let mut rng = Rng::new(7);
    let mut wrong = Vec::new();
    let wide = 1e-3;
    for lean in [0.,1.] {
        let mut ts: Vec<f64> = (0..=20).map(|k| -1.+0.1*k as f64).collect();
        ts.extend((-12..=12).filter(|k| *k != 0).map(|k| wide*0.5*k as f64));
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a,b| (*a-*b).abs() < 1e-9);
        let pts: Vec<V> = ts.iter().map(|&t| { let y = 0.5/(1.+(t/wide).powi(2)); [t,y,lean*(y*3.).sin()] }).collect();
        let c = Curve::BSpline(interpolate(&pts,&ts,3).unwrap().into());
        wrong.extend(feet_wrong(&c,[-1.,1.],200,4000,&mut rng).into_iter().map(|w| (lean,w)));
    }
    assert!(wrong.is_empty(),"{} (lean, (point, distance given, nearest)): {:?}",wrong.len(),&wrong[..wrong.len().min(6)]);
}

/// **A screwed section's rail is read at its nearest point over many turns** (#699): a point beside the
/// screw's axis stands about as far from every turn, and from the rail's ends.
#[test]
fn a_many_turned_rail_is_read_at_its_nearest_point() {
    use cad_kernel::blend::{Blend,Iso};
    use cad_kernel::geom::{Carry,Curve};
    let mut rng = Rng::new(11);
    let (mut wrong,mut read) = (Vec::new(),0);
    for turns in [1.6,3.3] {
        for advance in [0.3,9.] {
            let line = |p: V,d: V| Curve::Line {p,d};
            let carry = Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:TAU*turns,advance};
            let b = Arc::new(Blend::of(line([3.,0.,0.],[1.,0.,0.]),[0.,1.],line([4.5,0.,0.4],[1.,0.,0.]),[0.,1.],carry,false));
            for u in [0.,1.] {
                read += 1;
                let c = Iso::curve(b.clone(),u);
                wrong.extend(feet_wrong(&c,[0.,1.],40,1000,&mut rng).into_iter().map(|w| (turns,advance,u,w)));
                for _ in 0..400 {
                    let p = [rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-0.3,1.3)*advance];
                    let d = distance(c.point(c.inverse(p)),p);
                    let least = scanned(&|t| c.point(t),[0.,1.],p,400).0;
                    if d > least+BAR*advance.max(3.) || !passed(&c,p,d,advance.max(3.)) { wrong.push((turns,advance,u,(p,d,least))) }
                }
            }
        }
    }
    assert_eq!(read,8);
    assert!(wrong.is_empty(),"{} (turns, advance, u, (point, distance given, nearest)): {:?}",wrong.len(),&wrong[..wrong.len().min(6)]);
}
