//! **Where a canal crosses a face's surface past the face** (Solvent's benchy, its gunwale's rim
//! rounded along the sheer and up the bow): a crease going on tangent from one face of a side into
//! another takes the ball off the first's surface, and where the second bends away from the ball's
//! side of it — a flat going on into an arc that turns down from it — that surface, carried on past
//! the seam as another body's face on it may be, runs into the ball. The canal crosses it there,
//! along a curve leaving the contact where the ball changes face: a stretch of the two's meeting as
//! much as the contact is, which the piece gives with it (`topo::Given` is the whole of a meeting).
use super::*;

/// Sections of the canal its crossing is read at over a stretch, and points across each.
const ROWS: usize = 256;
const ACROSS: usize = 32;

/// What part of the tolerance a crossing is fitted within: past what the canal's own fit misses its
/// face by (`CANAL_FIT`), which is how far apart the two stand at the seam the crossing starts from.
const WITHIN: f64 = 0.5;

/// The rest of the meeting of the canal `net` with `s`, whose contact with it runs along the canal's
/// side `k` (its first column of poles, or its last) over the stretches `on` of the canal's `u`:
/// where each section off them crosses `s` once, those crossings, one curve a run of sections,
/// from where the ball leaves `s` or the canal's own boundary crosses it to where the run ends so.
/// `None` where a section crosses `s` more than once, or two rows' crossings are not one run's: what
/// is not known whole is not given, and is sought as any meeting is.
pub(super) fn crossed(net: &Net,s: &Surface,k: usize,on: &[[f64;2]],tol: f64) -> Option<Vec<Curve>> {
    let [[u0,u1],[v0,v1]] = net.domain();
    let mut on: Vec<[f64;2]> = on.to_vec();
    on.sort_by(|a,b| a[0].total_cmp(&b[0]));
    let slack = 1e-9*(u1-u0);
    // the side of `s` the ball stands on where it touches it
    let way = on.iter().map(|w| s.implicit(net.point(0.5*(w[0]+w[1]),0.5*(v0+v1)))).find(|x| x.abs() > tol).map_or(1.,f64::signum);
    let off = |u: f64,v: f64| way*s.implicit(net.point(u,v));
    // the stretches off the contact, and whether the ball leaves `s` at either end of each
    let mut rest: Vec<([f64;2],[bool;2])> = Vec::new();
    let mut from = (u0,false);
    for &[a,b] in &on {
        if a > from.0+slack { rest.push(([from.0,a],[from.1,true])) }
        if b > from.0 { from = (b,true) }
    }
    if u1 > from.0+slack { rest.push(([from.0,u1],[from.1,false])) }
    let edge = [v0,v1][k];
    let mut out = Vec::new();
    for ([a,b],leaves) in rest {
        let at = |i: usize| if i == 0 { a } else if i == ROWS { b } else { a+(b-a)*i as f64/ROWS as f64 };
        // (touching `s` all along it still: a face beyond on the same surface)
        if (0..=ROWS).all(|i| off(at(i),edge).abs() <= tol) { continue }
        // each section's crossing, none, or more than one; none at the seam itself, where the ball
        // still touches `s`
        let root = |u: f64| -> Option<Option<f64>> {
            let vs: Vec<f64> = (0..=ACROSS).map(|j| if j == ACROSS { v1 } else { v0+(v1-v0)*j as f64/ACROSS as f64 }).collect();
            let hs: Vec<f64> = vs.iter().map(|&v| off(u,v)).collect();
            let mut found = None;
            for j in 0..ACROSS {
                if (hs[j] < 0.) == (hs[j+1] < 0.) { continue }
                if found.is_some() {
                    if crate::debug() { eprintln!("brep: a canal's section at {u} crosses a {} twice past the face it touches",s.kind()) }
                    return None
                }
                found = Some(crate::util::roots::bracketed_root(|v| Some(off(u,v)),vs[j],hs[j],vs[j+1],hs[j+1],1e-15*(v1-v0)));
            }
            Some(found)
        };
        let rows: Vec<Option<f64>> = (0..=ROWS).map(|i| if (i == 0 && leaves[0]) || (i == ROWS && leaves[1]) { Some(None) } else { root(at(i)) })
            .collect::<Option<_>>()?;
        // where a run of crossings begins between a section with none (`i`) and the next with one
        // (`j`): at the seam the ball leaves `s` at, or where the canal's boundary crosses `s`
        let begins = |i: usize,j: usize| -> Option<(f64,f64)> {
            if (i == 0 && leaves[0]) || (i == ROWS && leaves[1]) { return Some((at(i),edge)) }
            let turned: Vec<f64> = [v0,v1].into_iter().filter(|&v| (off(at(i),v) < 0.) != (off(at(j),v) < 0.)).collect();
            let [v] = turned[..] else {
                if crate::debug() { eprintln!("brep: a canal's crossing of a {} ends nowhere known between {} and {}",s.kind(),at(i),at(j)) }
                return None
            };
            let (x,y) = (at(i),at(j));
            Some((crate::util::roots::bracketed_root(|u| Some(off(u,v)),x,off(x,v),y,off(y,v),1e-15*(u1-u0)),v))
        };
        let mut i = 0;
        while i <= ROWS {
            if rows[i].is_none() { i += 1; continue }
            let first = i;
            while i < ROWS && rows[i+1].is_some() { i += 1 }
            let last = i;
            i += 1;
            let start = if first == 0 { (a,rows[0]?) } else { begins(first-1,first)? };
            let end = if last == ROWS { (b,rows[ROWS]?) } else { begins(last+1,last)? };
            out.extend(fitted(net,s,&|u| root(u).flatten(),start,end,tol)?);
        }
    }
    Some(out)
}

/// The crossing of `net` with `s` from `start` to `end` (each a `u` and its `v`), `cross` its `v`
/// between, as cubics within `WITHIN` of the tolerance of both surfaces: one between each two
/// places the canal is only continuous at, its points doubled until it holds between them. A ball
/// that dives through `s` at the seam leaves the contact as a square root does — no section by the
/// seam near the last's crossing — so the sections crowd to each end as a cosine's do, and the
/// cubic runs by the length along them. Held to the surfaces and not to the crossing's own points:
/// where the two part at a tangent, the canal's own fit, a billionth off, moves the point they
/// cross at by its square root.
fn fitted(net: &Net,s: &Surface,cross: &dyn Fn(f64) -> Option<f64>,start: (f64,f64),end: (f64,f64),tol: f64) -> Option<Vec<Curve>> {
    let [u0,u1] = net.domain()[0];
    // (one a rounding off an end — where the canal breaks, the ball changing face — is that end)
    let slack = 1e-9*(u1-u0);
    let mut breaks: Vec<f64> = net.uknots.windows(net.du).filter(|w| w[0] == w[net.du-1]).map(|w| w[0])
        .filter(|&u| u > start.0+slack && u < end.0-slack).collect();
    breaks.dedup();
    let ends: Vec<f64> = [start.0].into_iter().chain(breaks).chain([end.0]).collect();
    let canal = Surface::BSpline(Frame::WORLD,Arc::new(net.clone()));
    let at = |u: f64| if u == start.0 { Some(start.1) } else if u == end.0 { Some(end.1) } else { cross(u) };
    ends.windows(2).map(|w| {
        let mut n = 16;
        let mut worst = 0f64;
        while n <= 1024 {
            let uvs: Vec<[f64;2]> = (0..=n).map(|i| {
                let u = if i == 0 { w[0] } else if i == n { w[1] } else { w[0]+(w[1]-w[0])*0.5*(1.-crate::util::fmath::cos(std::f64::consts::PI*i as f64/n as f64)) };
                Some([u,at(u)?])
            }).collect::<Option<_>>()?;
            let pts: Vec<V> = uvs.iter().map(|x| net.point(x[0],x[1])).collect();
            let mut ts = vec![0.];
            for p in pts.windows(2) { ts.push(ts[ts.len()-1]+distance(p[0],p[1])) }
            let c = crate::nurbs::interpolate(&pts,&ts,3)?;
            worst = (0..n).map(|i| {
                let p = c.point(0.5*(ts[i]+ts[i+1]));
                let foot = canal.inverse_near(p,[0,1].map(|k| 0.5*(uvs[i][k]+uvs[i+1][k])));
                s.implicit(p).abs().max(distance(canal.point(foot),p))
            }).fold(0.,f64::max);
            if worst <= WITHIN*tol { return Some(Curve::BSpline(Arc::new(c))) }
            n *= 2;
        }
        if crate::debug() { eprintln!("brep: a canal's crossing of a {} over {w:?} misses its fit by {worst:e}, of {tol:e}",s.kind()) }
        None
    }).collect()
}
