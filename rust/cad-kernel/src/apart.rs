//! **How far apart two meshes stand, proved** (#61): a distance no pair of their points is nearer
//! than, and — with each mesh's distance from its solid (`facets`) — one no pair of points of the two
//! solids' faces is nearer than.
//!
//! **The gap between two facets.** For any direction `d`, two points of two triangles are apart by at
//! least `min d·(b − a)/|d|`, over their corners: `d·(b − a)` is linear in both. Any `d` is sound, and
//! the one from the nearest point of one to the nearest of the other gives the distance itself. So the
//! nearest points are read as floats and only the corners' products are intervals: a pair misread is
//! a bound too small, never too great. Facets that meet or cross have no direction that parts them,
//! and are nought apart.
//!
//! **What it does not say**: that the solids are apart. One inside the other's hollow has its faces
//! clear of it; one inside the other's material does too.
use crate::enclose::{c3,dot3,sub3,I3};
use crate::facets::{Stray,Strays};
use crate::geom::V;
use crate::mesh::Mesh;
use crate::util::bvh::{Bounds,Bvh};
use crate::util::interval::{Iv,Num};
use crate::util::space::{closest_on_triangle,distance,dot,sub};

/// **No point of `a` is nearer to one of `b` than this**: nought where they meet, or where one of
/// them has no facet to be read.
pub fn gap(a: &Mesh,b: &Mesh) -> f64 {
    let corners = |m: &Mesh| -> Vec<[V;3]> { m.tris.iter().map(|t| t.map(|i| m.pts[i as usize])).collect() };
    let (a,b) = (corners(a),corners(b));
    if a.is_empty() || b.is_empty() || a.iter().chain(&b).flatten().flatten().any(|x| !x.is_finite()) { return 0. }
    let tree = Bvh::new(b.iter().map(bounds));
    // in runs, each from no bound: a run's answer, and so the whole's, is the same on any number of
    // cores
    const RUN: usize = 512;
    let least = crate::util::par::indices(a.len().div_ceil(RUN),|k| {
        let best = std::cell::Cell::new(f64::INFINITY);
        for t in &a[k*RUN..((k+1)*RUN).min(a.len())] {
            let bx = bounds(t);
            tree.query_nearest(|x| between(bx,x),|| best.get(),|i| if best.get() > 0. { best.set(best.get().min(facets(t,&b[i]))) });
        }
        best.get()
    });
    least.into_iter().fold(f64::INFINITY,f64::min)
}

/// **No point of one solid's faces is nearer to one of the other's than this**: their meshes' gap less
/// how far each solid stands from its own; not more than nought where that proves nothing. Where a
/// face has no bound, its surface's kind, or its edge's.
pub fn faces_gap(a: (&Mesh,&Strays),b: (&Mesh,&Strays)) -> Result<f64,&'static str> {
    let most = |s: &Strays| match s.most() { Stray::Proved(d) => Ok(Iv::point(d)),Stray::Open(kind) => Err(kind) };
    let (x,y) = (most(a.1)?,most(b.1)?);
    Ok((Iv::point(gap(a.0,b.0))-x-y).lo())
}

fn bounds(t: &[V;3]) -> Bounds<3> {
    Bounds {lo:std::array::from_fn(|k| t[0][k].min(t[1][k]).min(t[2][k])),hi:std::array::from_fn(|k| t[0][k].max(t[1][k]).max(t[2][k]))}
}

/// No two points of the boxes are nearer than this.
fn between(a: Bounds<3>,b: Bounds<3>) -> f64 {
    // (`Bounds::gap` is a few roundings from the distance, and each is relative: the differences are
    // one apiece, their squares, sum and root the rest)
    a.gap(b)*(1.-16.*f64::EPSILON)
}

/// No two points of the two triangles are nearer than this.
fn facets(a: &[V;3],b: &[V;3]) -> f64 {
    let (mut p,mut q,mut least) = (a[0],b[0],f64::INFINITY);
    let mut read = |x: V,y: V| { let d = distance(x,y); if d < least { (p,q,least) = (x,y,d) } };
    for &v in a { read(v,closest_on_triangle(v,b[0],b[1],b[2]).0) }
    for &v in b { read(closest_on_triangle(v,a[0],a[1],a[2]).0,v) }
    for i in 0..3 { for j in 0..3 {
        let [x,y] = crate::util::space::closest_of_segments(a[i],a[(i+1)%3],b[j],b[(j+1)%3]);
        read(x,y);
    } }
    let d = sub(q,p);
    let long = dot(d,d).sqrt();
    if !(long > 0.) { return 0. }
    // (of about unit length, so that no product of a small gap is lost)
    let d: I3 = c3(d.map(|x| x/long));
    let mut out = f64::INFINITY;
    for &x in a { for &y in b { out = out.min(dot3(d,sub3(c3(y),c3(x))).lo()) } }
    if !(out > 0.) { return 0. }
    (Iv::point(out)/dot3(d,d).sqrt()).lo().max(0.)
}
