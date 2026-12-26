//! **Why no ball stands along a crease: the wall there is thinner than it.** A ball rounding a convex
//! edge lies in the material against both faces, so along the normal where it touches one the wall is
//! at least its diameter thick. Asked only of a round refused already, for the words: what it reads
//! refuses nothing.
use super::*;
use super::super::super::query::{Located,Place};

/// How many stations are read along each edge of the crease.
const STATIONS: usize = 16;
/// How many depths down a face are read at most, over the body's size.
const DEPTHS: f64 = 64.;
/// Steps through the wall, the ball's radius.
const STEPS: usize = 16;

/// A wall no ball of the radius stands in: the crease's point over it, the face it is read square to
/// and how thick it is there, at the most.
pub(super) struct Thin { pub at: V,pub face: usize,pub thick: f64 }

/// **The thinnest place along the crease `chain` where no ball of radius `r` stands**: where, straight
/// down one of its faces to that face's far edge, the wall behind it is nowhere `2 r` thick. None where
/// every station has room, and none said of a face that goes on tangent past its edge, whose wall
/// was not read to its end.
pub(super) fn wall(b: &Brep,m: &Meeting,chain: &[usize],r: f64,tol: f64) -> Option<Thin> {
    if m.concave { return None }
    let bar = 10.*tol.max(1e-7*b.size());
    let located = Located::new(b,bar);
    let mut least: Option<(Thin,usize,f64)> = None;
    let read = |e: usize,face: usize,t: f64| {
        let EdgeCurve::Curve(curve) = &b.edges()[e].curve else { return None };
        let (at,along) = (curve.point(t),curve.tangent(t));
        Some(Thin {at,face,thick:thickest(b,m,&located,face,at,along,r)?})
    };
    let station = |e: usize| { let t = b.edges()[e].t; (t[0],(t[1]-t[0])/STATIONS as f64) };
    for &e in chain {
        let (from,step) = station(e);
        for i in 0..STATIONS {
            let t = from+step*(i as f64+0.5);
            for &face in &m.by[e] {
                let Some(x) = read(e,face,t) else { continue };
                if least.as_ref().is_none_or(|l| x.thick < l.0.thick) { least = Some((x,e,t)) }
            }
        }
    }
    // (and between the stations beside it, by golden section)
    let (mut best,e,t) = least?;
    let (_,step) = station(e);
    let [t0,t1] = b.edges()[e].t;
    let (mut lo,mut hi) = ((t-step).max(t0),(t+step).min(t1));
    for _ in 0..40 {
        let w = 0.381_966_011_250_105*(hi-lo);
        let [x,y] = [lo+w,hi-w].map(|t| read(e,best.face,t));
        let thick = |x: &Option<Thin>| x.as_ref().map_or(f64::INFINITY,|x| x.thick);
        if thick(&x) < thick(&y) { hi -= w } else { lo += w }
        for x in [x,y].into_iter().flatten() { if x.thick < best.thick { best = x } }
    }
    Some(best)
}

/// The most the wall behind face `f` is, read down it from the crease's point `p` square to the
/// crease (`along`), where that is under `2 r`.
fn thickest(b: &Brep,m: &Meeting,located: &Located,f: usize,p: V,along: V,r: f64) -> Option<f64> {
    let face = &b.faces()[f];
    let onto = |q: V| face.surface.point(face.surface.inverse(q));
    let normal = |q: V| unit(face.outward_gradient(q));
    let first = 0.125*r;
    let down = unit(cross(normal(p),along));
    let mut way = [down,scale(down,-1.)].into_iter()
        .find(|&w| located.face_place(f,onto(add(p,scale(w,first)))) == Place::In)?;
    let step = (0.25*r).max(b.size()/DEPTHS);
    let (mut q,mut most) = (onto(add(p,scale(way,first))),0.0_f64);
    for _ in 0..4*DEPTHS as usize {
        let n = normal(q);
        let thick = behind(located,q,scale(n,-1.),r)?;
        most = most.max(thick);
        let flat = sub(way,scale(n,dot(way,n)));
        if norm(flat) < 1e-3 { return None }
        way = unit(flat);
        let next = onto(add(q,scale(way,step)));
        if located.face_place(f,next) != Place::In {
            // (the edge the face ends at there: past a seam its wall goes on)
            let end = |c: &crate::topo::Coedge| { let e = c.edge.raw(); located.nearest(e,next).1 };
            let last = face.loops.iter().flatten().min_by(|x,y| end(x).total_cmp(&end(y)))?;
            return sharp(b,m,last.edge.index()).then_some(most)
        }
        q = next;
    }
    None
}

/// How far the material goes on from `q`, on a face, along `into` it, where that is under `2 r`.
fn behind(located: &Located,q: V,into: V,r: f64) -> Option<f64> {
    let inside = |s: f64| located.solid_place(add(q,scale(into,s))) == Place::In;
    let h = r/STEPS as f64;
    let out = (1..=2*STEPS).map(|k| k as f64*h).find(|&s| !inside(s))?;
    let (mut lo,mut hi) = (out-h,out);
    for _ in 0..40 { let mid = 0.5*(lo+hi); if inside(mid) { lo = mid } else { hi = mid } }
    // (found out at the diameter itself, a wall as thick as the ball: it holds one)
    (hi < 2.*r*(1.-1e-6)).then_some(hi)
}
