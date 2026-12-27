//! **The solid a face family's walls bound** (#243 L2): its surfaces are the family's own
//! (`crate::family`), each wall a `Sheet`; what is built of them is here.
//!
//! **The solid** (`family`): each wall on its sheet, its parameters `(u, s)` over `[0, 1] × [a, b]`
//! (a whole circle's periodic in `u`); its rims the section's edges at the ends, the rails between
//! walls the sheets' `u = 0` lines; the caps `start` and `end` planes through the end sections.
//! An edge whose run has vanished at an end is a degenerate edge there (its rails meet in one
//! vertex), and a section vanished whole is an apex with no cap. Two straight edges closed on each
//! other at an end are one edge there, between their two walls and out of the cap, and a section
//! closed whole is a ridge with no cap (`closing`). A corner in one place over the whole interval
//! is one vertex with no rail; and an edge that stays on one line over it, a section turned about its
//! own side, sweeps no wall: the caps and the walls beside it meet along that line (`Hinge`). Where the walls meet at an angle
//! across the interval (`creases`, #243 L7: a ruled loft's sections) the solid is cut there into
//! bands, each wall a face a band, one name over all, and each band's rims an edge of it. A wall
//! whose sheet is a plane, a
//! cylinder, a cone or a torus (`analytic`) lies on that surface instead — never by its word, by
//! what its numbers do — once its points lie on it and its area agrees with the sheet's; and where
//! the whole section moves rigidly, by one screw or one straight step (`carried`, #243 L6), every
//! other wall lies on the surface its first rim sweeps under that motion (`M(s)·C(u)`, a `Blend`
//! of the rim with itself), held alike. **A chain is cut where its motion changes** (`joints`): a
//! pipe's straight and its bend are a band each, though they meet tangent, so each is exact and
//! only a link no rigid motion carries stays on its sheets.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::geom::{Carry,Curve,Frame,Surface,Uv,V};
use crate::blend::Blend;
use crate::topo::{reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,Pcurve,VertexId};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::sync::Arc;
use crate::family::*;

/// The rim of `sheet` at `s` as an edge's curve and its parameters: a line or a circle where it is
/// one (so the caps and what meets them read it in closed form), else the sheet's own rim.
fn rim_curve(sheet: &Arc<Sheet>,s: f64) -> (Curve,[f64;2]) {
    let n = &sheet.numbers(s);
    match sheet.run {
        Run::Line => {
            let (a,b) = (v3(n,0),v3(n,3));
            (Curve::Line {p:a,d:unit(sub(b,a))},[0.,distance(a,b)])
        }
        Run::Round => match circle(n,1e-12) {
            // its frame turned the way it is walked, so its angle grows along it
            Some((c,z,r)) => (Curve::Circle(Frame::new(c,scale(z,n[9].signum()),v3(n,3)),r),[0.,n[9].abs()]),
            None => (Rim::curve(sheet.clone(),s),[0.,1.]),
        },
        Run::Spline {..} | Run::Carried(_) | Run::Contact(_) => (Rim::curve(sheet.clone(),s),[0.,1.]),
    }
}

/// The length of the rim at `s`, by its polygon of sixty-four chords.
fn rim_length(sheet: &Sheet,s: f64) -> f64 {
    let n = &sheet.numbers(s);
    (0..64).map(|j| distance(sheet.at(n,j as f64/64.).0,sheet.at(n,(j+1) as f64/64.).0)).sum()
}

/// The normal `Σ pᵢ × pᵢ₊₁` of a closed polygon (twice its vector area), which a walk runs
/// counter-clockwise about.
fn newell(pts: &[V]) -> V {
    let mut n = [0.;3];
    for i in 0..pts.len() { n = add(n,cross(pts[i],pts[(i+1)%pts.len()])); }
    n
}

/// A loop's points at station `s`, sixteen an edge.
fn loop_points(walls: &[Wall],s: f64) -> Vec<V> {
    walls.iter().flat_map(|w| { let n = w.sheet.numbers(s); (0..16).map(move |j| w.sheet.at(&n,j as f64/16.).0) })
        .collect()
}

/// **The sides of a section closed on each other at an end** (a roof's, along its ridge): for each
/// wall of a loop, the straight one its own straight edge lies along there, end for end and the other
/// way — the two are one edge of the solid, with nothing of a cap between them. `s` the end,
/// `vanish` how near two points are one. Refused where two sides lie along each other otherwise, over
/// part of their length or curved: they bound nothing between them there, and are no one edge.
fn closing(walls: &[Wall],s: f64,vanish: f64,end: &str) -> Result<Vec<Option<usize>>,KernelError> {
    let m = walls.len();
    let mut met = vec![None;m];
    if m < 3 { return Ok(met) }
    let points: Vec<[V;5]> = walls.iter().map(|w| { let n = w.sheet.numbers(s); std::array::from_fn(|i| w.sheet.at(&n,i as f64/4.).0) }).collect();
    let straight = |k: usize| matches!(walls[k].sheet.run,Run::Line);
    let gone = |k: usize| rim_length(&walls[k].sheet,s) <= vanish;
    let sides: Vec<usize> = (0..m).filter(|&k| !gone(k)).collect();
    for (i,&k) in sides.iter().enumerate() {
        for &j in &sides[i+1..] {
            let (p,q) = (&points[k],&points[j]);
            let whole = (0..5).all(|n| distance(p[n],q[4-n]) <= vanish);
            if whole && straight(k) && straight(j) && met[k].is_none() && met[j].is_none() {
                met[k] = Some(j);
                met[j] = Some(k);
                continue
            }
            // how much of `j`'s line lies along `k`'s, both straight
            let part = straight(k) && straight(j) && {
                let (long,d) = (distance(p[0],p[4]),unit(sub(p[4],p[0])));
                let along = |x: V| dot(sub(x,p[0]),d);
                let off = |x: V| norm(sub(sub(x,p[0]),scale(d,along(x))));
                let (a,b) = (along(q[0]),along(q[4]));
                off(q[0]) <= vanish && off(q[4]) <= vanish && a.max(b).min(long)-a.min(b).max(0.) > vanish
            };
            if whole || part {
                return Err(KernelError::failed(format!("a face family's sides `{}` and `{}` close on each other at its {end}, {}",
                    walls[k].name,walls[j].name,
                    if part { "over part of their length: divide the longer where the shorter ends" } else { "curved: only straight sides close in one edge" })))
            }
        }
    }
    Ok(met)
}

/// How far apart two places on a hinge are one, as a part of the tolerance they were judged at.
const ONE_PLACE: f64 = 10.;

/// Whether the corner wall `w` starts at is in one place over the whole interval, within `tol`: at
/// every node, and so between them, where it is the polynomial through its places there.
fn stands(w: &Wall,tol: f64) -> bool {
    let at = |n: &Vec<f64>| w.sheet.at(n,0.).0;
    !w.sheet.closed && w.sheet.nodes.iter().all(|n| distance(at(n),at(&w.sheet.nodes[0])) <= tol)
}

/// **A run of a loop's edges that stays on one line over the whole interval** (a section turned
/// about its own side: a hem closed flat). It sweeps no wall. Its ends may slide along the line, as
/// the section's side grows or narrows, and what the solid has there is the line between all the
/// places they come to, cut at each: every piece is an edge of two of the caps, where the section's
/// side lies at each end, and of the walls beside, along which its ends slide.
struct Hinge {
    /// The loop's edges it is: the first, and how many.
    first: usize,
    len: usize,
    /// Each end cap's edges on it in walk order, and whether each is walked against its own way.
    caps: [Vec<(EdgeId,bool)>;2],
    /// For the corner it starts at and the one it ends at, band by band, what that corner slides
    /// along, in order of the running number.
    slides: [Vec<Vec<Slide>>;2],
}

/// An edge of a hinge a corner slides along: whether against the way the edge runs, over which of
/// the running number, and whether the running number goes as the edge's own parameter.
#[derive(Clone,Copy)]
struct Slide { edge: EdgeId,back: bool,over: [f64;2],even: bool }

/// What one corner slides over in one band: the places it starts and ends at, whether evenly, and
/// the running number at each place between.
struct Way { from: usize,to: usize,even: bool,when: Vec<f64>,sheet: Arc<Sheet> }
impl Way {
    /// The running number over the stretch from place `g` to the next, rising.
    fn over(&self,g: usize) -> Option<[f64;2]> {
        let i = g.checked_sub(self.from.min(self.to))?;
        let s = self.when.get(i..i+2)?;
        Some([s[0].min(s[1]),s[0].max(s[1])])
    }
    fn up(&self) -> bool { self.from < self.to }
}

/// Where a loop has hinges: the line each run stays on (a point and a direction, the run's own way),
/// its first edge and how many. Told off every node's ends, within `tol`.
fn hinged(walls: &[Wall],tol: f64) -> Vec<(usize,usize,V,V)> {
    let m = walls.len();
    let line = |w: &Wall| -> Option<(V,V)> {
        if !matches!(w.sheet.run,Run::Line) { return None }
        let ends = |n: &Vec<f64>| (v3(n,0),v3(n,3));
        let long = |n: &Vec<f64>| { let (p,q) = ends(n); distance(p,q) };
        let widest = w.sheet.nodes.iter().max_by(|a,b| long(a).total_cmp(&long(b)))?;
        if !(long(widest) > 1e3*tol) { return None }
        let (p,q) = ends(widest);
        let d = unit(sub(q,p));
        let on = |x: V| norm(cross(d,sub(x,p))) <= tol;
        w.sheet.nodes.iter().all(|n| { let (a,b) = ends(n); on(a) && on(b) }).then_some((p,d))
    };
    let lines: Vec<Option<(V,V)>> = walls.iter().map(line).collect();
    let Some(from) = (0..m).find(|&k| lines[k].is_none()) else {
        return lines[0].map(|(p,d)| (0,m,p,d)).into_iter().collect()
    };
    let mut out: Vec<(usize,usize,V,V)> = Vec::new();
    for i in 0..m {
        let k = (from+i)%m;
        let Some((p,d)) = lines[k] else { continue };
        match out.last_mut() {
            Some((first,len,..)) if (*first+*len)%m == k => *len += 1,
            _ => out.push((k,1,p,d)),
        }
    }
    out
}

/// The hinge of `run` (`hinged`) of `walls`, its edges laid in `out`: `cuts` the bands' ends, `ids`
/// each cut's corners, those that come to one place of the line made one vertex.
fn hinge(out: &mut crate::topo::Editor,walls: &[Wall],bands: &[Band],cuts: &[f64],ids: &mut [Vec<VertexId>],
    (first,len,o,d): (usize,usize,V,V),tol: f64) -> Result<Hinge,KernelError> {
    let m = walls.len();
    let corners = [first,(first+len)%m];
    let place = |k: usize,s: f64| dot(sub(walls[k].sheet.rim(0.,s).0,o),d);
    // the places its two ends come to at the cuts, along the line, and each made one vertex
    let mut at: Vec<(f64,usize,usize)> = (0..cuts.len()).flat_map(|e| corners.map(|k| (place(k,cuts[e]),e,k))).collect();
    at.sort_by(|a,b| a.0.total_cmp(&b.0));
    let mut points: Vec<(f64,VertexId)> = Vec::new();
    let mut which = vec![[0usize;2];cuts.len()];
    for (x,e,k) in at {
        let id = ids[e][k];
        match points.last() {
            Some(&(y,v)) if x-y <= ONE_PLACE*tol || v == id => {
                for i in ids.iter_mut().flatten() { if *i == id { *i = v; } }
            }
            _ => points.push((x,id)),
        }
        which[e][usize::from(k != first)] = points.len()-1;
    }
    // each end's way over each band
    let mut ways: Vec<Vec<Way>> = Vec::with_capacity(2);
    for (side,&k) in corners.iter().enumerate() {
        ways.push(bands.iter().enumerate().map(|(b,band)| -> Result<Way,KernelError> {
            let ([lo,hi],[from,to]) = (band.span,[which[b][side],which[b+1][side]]);
            let (x0,x1) = (place(k,lo),place(k,hi));
            // the one way or not at all, and whether as evenly as the running number
            let sheet = &walls[k].sheet;
            let mut places: Vec<(f64,f64)> = sheet.stations.at.iter().flatten().copied()
                .filter(|&s| s >= lo && s <= hi).map(|s| (s,place(k,s))).collect();
            places.extend([(lo,x0),(hi,x1)]);
            places.sort_by(|a,b| a.0.total_cmp(&b.0));
            let near = ONE_PLACE*tol;
            let (up,down) = (places.windows(2).any(|w| w[1].1-w[0].1 > near),places.windows(2).any(|w| w[1].1-w[0].1 < -near));
            if up && down {
                return Err(KernelError::failed(format!("a face family's edge `{}` slides back along the line it turns about",walls[first].name)))
            }
            let even = from == to || places.iter().all(|&(s,x)| (x0+(x1-x0)*(s-lo)/(hi-lo)-x).abs() <= near);
            let when = if from == to { vec![] } else {
                (from.min(to)..=from.max(to)).map(|g| {
                    let x = points[g].0;
                    if g == from { lo } else if g == to { hi }
                    else if even { lo+(hi-lo)*((x-x0)/(x1-x0)).clamp(0.,1.) }
                    else { sheet.rail_inverse(0.,add(o,scale(d,x))).clamp(lo,hi) }
                }).collect()
            };
            Ok(Way {from,to,even,when,sheet:sheet.clone()})
        }).collect::<Result<_,_>>()?);
    }
    // the edges between the places: each a straight line, but where an end slides over it unevenly
    // that end's rail, whose parameter is the running number — which way each runs, and whose it is
    let edges: Vec<(EdgeId,bool,Option<[usize;2]>)> = points.windows(2).enumerate().map(|(g,w)| {
        let uneven = (0..2).flat_map(|side| (0..bands.len()).map(move |b| [side,b]))
            .find(|&[side,b]| { let way = &ways[side][b]; !way.even && way.over(g).is_some() });
        let v = [w[0].1,w[1].1];
        if let Some([side,b]) = uneven {
            let way = &ways[side][b];
            if let Some(span) = way.over(g) {
                let v = if way.up() { v } else { [v[1],v[0]] };
                return (out.edge(EdgeCurve::Curve(Rail::curve(way.sheet.clone(),0.)),span,v),way.up(),uneven)
            }
        }
        (out.edge(EdgeCurve::Curve(Curve::Line {p:add(o,scale(d,w[0].0)),d}),[0.,w[1].0-w[0].0],v),true,None)
    }).collect();
    let caps = [0,cuts.len()-1].map(|e| edges[which[e][0].min(which[e][1])..which[e][1]].iter().map(|x| (x.0,!x.1)).collect());
    let slides = [0,1].map(|side| bands.iter().enumerate().map(|(b,band)| {
        let way = &ways[side][b];
        if way.from == way.to {
            let v = points[way.from].1;
            return vec![Slide {edge:out.edge(EdgeCurve::Degenerate,band.span,[v,v]),back:false,over:band.span,even:true}]
        }
        let stretches = way.from.min(way.to)..way.from.max(way.to);
        let mut l: Vec<Slide> = stretches.filter_map(|g| {
            let (edge,up,whose) = edges[g];
            Some(Slide {edge,back:way.up() != up,over:way.over(g)?,even:whose == Some([side,b]) || way.even && whose.is_none()})
        }).collect();
        if !way.up() { l.reverse(); }
        l
    }).collect());
    Ok(Hinge {first,len,caps,slides})
}

/// A band of a family between its creases: its interval, and each loop's walls' sheets over it.
struct Band {
    span: [f64;2],
    walls: Vec<Vec<Arc<Sheet>>>,
}

/// A wall's rim at a cut: its edge, whether the wall runs along it backward (`closing`'s second),
/// and whether a cap has it, being neither vanished nor closed on another.
#[derive(Clone)]
struct Rimmed {
    edge: EdgeId,
    back: bool,
    capped: bool,
}

/// How far apart the two sides of a joint may turn a wall's run along `s`, as `1 − cos`, before
/// the joint is a crease (about a twentieth of a degree): well above what the pieces' polynomials
/// miss a smooth run by, far below a section a ruled loft meets at an angle.
const CREASE: f64 = 1e-6;

/// How slowly a place of a wall may move along `s`, against the fastest place at a joint, and still
/// have a way it goes: slower is a place that stands still, on the line the section turns about, whose
/// rate is roundoff.
const STILL: f64 = 1e-9;

/// How near another crease or an end a crease may stand, as a part of the interval, and still be
/// one: a kink a law in pieces puts inside a piece is closed in on by pieces a millionth of the
/// interval long, whose joints either side of it are no sections.
const CREASE_GAP: f64 = 1e-3;

/// **Where the walls meet at an angle across the interval** (#243 L7): the joints of the pieces
/// at which some wall's run along `s` turns — a ruled loft's sections, each a link of a chain the
/// family runs in step — as indices of the piece each begins.  A joint the walls run on through,
/// tangent, is none (a pipe's, from a straight to a bend, which `joints` cuts).
fn creases(loops: &[Vec<Wall>]) -> Vec<usize> {
    let Some(first) = loops.first().and_then(|l| l.first()) else { return Vec::new() };
    let st = &first.sheet.stations;
    let [a,b] = st.span();
    let gap = CREASE_GAP*(b-a);
    let turned = |j: usize| {
        let s = st.spans[j][0];
        let rates: Vec<[V;2]> = loops.iter().flatten().flat_map(|w| (0..=4).map(move |i| {
            let uv = [i as f64/4.,s];
            [w.sheet.rate_in(j-1,uv),w.sheet.rate_in(j,uv)]
        })).collect();
        let still = STILL*rates.iter().flatten().map(|&r| norm(r)).fold(0.,f64::max);
        rates.iter().any(|&[l,r]| {
            let (nl,nr) = (norm(l),norm(r));
            nl > still && nr > still && 1.-dot(l,r)/(nl*nr) > CREASE
        })
    };
    let all: Vec<usize> = (1..st.spans.len()).filter(|&j| turned(j)).collect();
    let at = |j: usize| st.spans[j][0];
    all.iter().copied().filter(|&j| {
        let s = at(j);
        s-a > gap && b-s > gap && all.iter().all(|&k| k == j || (at(k)-s).abs() > gap)
    }).collect()
}

/// **Where an end of a hinge turns back** along its line (`hinged`): the joints of the pieces it
/// slides the one way before and the other after, as indices of the piece each begins. Within a band
/// it goes the one way or not at all.
fn turned_back(loops: &[Vec<Wall>],tol: f64) -> Vec<usize> {
    let mut out = Vec::new();
    for walls in loops {
        for (first,len,o,d) in hinged(walls,tol) {
            for k in [first,(first+len)%walls.len()] {
                let sheet = &walls[k].sheet;
                let place = |s: f64| dot(sub(sheet.rim(0.,s).0,o),d);
                let mut way = 0.;
                for (j,&[a,b]) in sheet.stations.spans.iter().enumerate() {
                    let on = place(b)-place(a);
                    if on.abs() <= ONE_PLACE*tol { continue }
                    if on*way < 0. { out.push(j) }
                    way = on;
                }
            }
        }
    }
    out
}

/// How many times `AGREE` a link's motion must miss the piece beside it by for the joint between
/// them to be one: far above what a piece of a path that bends smoothly misses the last piece's
/// motion by where each is short enough to pass for rigid, far below what a bend leaves its
/// tangent by.
const JOINT: f64 = 1e3;

/// **Where the motion that carries the section changes** (a chain's joints, tangent or not): the
/// pieces of the interval gathered into runs, each the longest one rigid motion carries (`carried`:
/// a screw, a turn or a step along a line), and cut where such a run begins or ends, as indices of
/// the piece each begins. Read off the walls and never off the path that carried them. No joint
/// where one motion carries the whole; and none where the next piece strays from the run's motion
/// by a little more than what passes for none (`JOINT`): a path that bends smoothly, read in short
/// pieces, is one band.
fn joints(loops: &[Vec<Wall>],tol: f64) -> Vec<usize> {
    let Some(first) = loops.first().and_then(|l| l.first()) else { return Vec::new() };
    let st = &first.sheet.stations;
    let n = st.spans.len();
    let rigid = |j0: usize,j1: usize,tol: f64| {
        let stations = Arc::new(st.band(j0..j1));
        let band: Vec<Vec<Arc<Sheet>>> = loops.iter()
            .map(|l| l.iter().map(|w| Arc::new(w.sheet.band(stations.clone(),j0..j1))).collect()).collect();
        carried(&band,tol).is_some()
    };
    if n < 2 || rigid(0,n,tol) { return Vec::new() }
    let mut runs: Vec<[usize;2]> = Vec::new();
    let mut j = 0;
    while j < n {
        let mut end = j+1;
        if rigid(j,end,tol) {
            while end < n && rigid(j,end+1,tol) { end += 1 }
            runs.push([j,end]);
        }
        j = end;
    }
    let [a,b] = st.span();
    let gap = CREASE_GAP*(b-a);
    let wide = |r: &[usize;2]| st.spans[r[1]-1][1]-st.spans[r[0]][0] > gap;
    let mut at: Vec<usize> = Vec::new();
    for r in runs.iter().filter(|r| wide(r)) {
        let (before,after) = (r[0] == 0 || !rigid(r[0]-1,r[1],JOINT*tol),r[1] == n || !rigid(r[0],r[1]+1,JOINT*tol));
        if before && after { at.extend([r[0],r[1]].into_iter().filter(|&j| j > 0 && j < n)) }
    }
    at.sort_unstable();
    at.dedup();
    at
}

/// Whether a family's last section is its first, place for place, `tol` how far they may stand
/// apart — refused where it is the first turned round on itself: the two caps would lie on each
/// other, and no wall runs on into itself.
fn comes_back(loops: &[Vec<Wall>],tol: f64) -> Result<bool,KernelError> {
    let [a,b] = loops[0][0].sheet.span();
    let walls = || loops.iter().flatten();
    if walls().all(|w| (0..=4).all(|i| distance(w.sheet.d1([i as f64/4.,a]).0,w.sheet.d1([i as f64/4.,b]).0) <= tol)) { return Ok(true) }
    let first: Vec<V> = walls().map(|w| w.sheet.d1([0.,a]).0).collect();
    let turned = walls().all(|w| {
        if w.sheet.closed {
            let [Some((c,z,r)),Some((d,y,q))] = [a,b].map(|s| circle(&w.sheet.numbers(s),1e-12)) else { return false };
            return distance(c,d) <= tol && (r-q).abs() <= tol && r*norm(cross(unit(z),unit(y))) <= tol
        }
        first.iter().any(|&p| distance(p,w.sheet.d1([0.,b]).0) <= tol)
    });
    if turned { return Err(KernelError::failed("a face family's section comes back to where it started turned round on itself, so its ends do not join side to side")) }
    Ok(false)
}

/// **The solid a face family's walls bound** (see the module): `loops` the section's loops, the
/// outer first, each the walls of its edges in walk order; an edge's run at an end no longer than
/// `vanish` (mm) is vanished there.
pub fn family(loops: &[Vec<Wall>],vanish: f64,stated: Option<Carry>) -> Result<Brep,KernelError> {
    match banded(loops,vanish,stated,true)? {
        Some(b) => Ok(b),
        None => banded(loops,vanish,stated,false)?.ok_or_else(|| KernelError::failed("a face family's bands are not built")),
    }
}

/// `family`, a wall that is one plane, cylinder, cone or torus over every band one face of it where
/// `one` asks (a square pipe's top, one plane whatever its sides turn through), its rails each
/// band's still. `None` where such a wall does not stand on its surface after all.
fn banded(loops: &[Vec<Wall>],vanish: f64,stated: Option<Carry>,one: bool) -> Result<Option<Brep>,KernelError> {
    let first = &loops.first().and_then(|l| l.first()).ok_or_else(|| KernelError::failed("a face family has no walls"))?.sheet;
    let [a,b] = first.span();
    if loops.iter().flatten().any(|w| w.sheet.span() != [a,b]) { return Err(KernelError::failed("a face family's walls run over different intervals")) }
    let mid = (a+b)/2.;
    // the section's normal at the middle, the walls' frames' axis
    let section = unit(newell(&loop_points(&loops[0],mid)));
    let mut out = Brep::editor();
    // the bands between the creases and the joints, each wall's sheet over its pieces alone, and
    // where they begin and end
    let pieces = first.stations.spans.len();
    // (and across to its middle: a round wall that comes back ends where it began)
    let size = loops.iter().flatten().flat_map(|w| [b,mid].map(|s| distance(w.sheet.d1([0.,a]).0,w.sheet.d1([1.,s]).0))).fold(0.,f64::max);
    let tol = AGREE*size.max(f64::MIN_POSITIVE);
    let mut starts = creases(loops);
    starts.extend(turned_back(loops,tol));
    // (a motion the statements say carries the whole leaves no joint to look for)
    if stated.is_none() { starts.extend(joints(loops,tol)) }
    starts.push(0);
    starts.sort_unstable();
    starts.dedup();
    // come back to its first section it has no ends: the first cut is the last, and there is one
    // between, that no face meet itself across its own rim
    let round = comes_back(loops,super::tolerance(size))?;
    if round && starts.len() == 1 {
        // (a side or a corner that stands still is the bands' to build: it sweeps no wall, no rail)
        let stills = |w: &[Wall]| w.iter().any(|w| stands(w,tol)) || !hinged(w,tol).is_empty();
        if let [walls] = loops { if !stills(walls) { return ring(walls).map(Some) } }
        if pieces == 1 { return Err(KernelError::failed("a section that comes back to itself in one piece, hollow or about a place of its own that stands still, is not built yet")) }
        starts.push(pieces/2);
    }
    let bands: Vec<Band> = starts.iter().enumerate().map(|(i,&j0)| {
        let j1 = starts.get(i+1).copied().unwrap_or(pieces);
        if starts.len() == 1 {
            let walls = loops.iter().map(|l| l.iter().map(|w| w.sheet.clone()).collect()).collect();
            return Band {span:[a,b],walls}
        }
        let stations = Arc::new(first.stations.band(j0..j1));
        let walls = loops.iter()
            .map(|l| l.iter().map(|w| Arc::new(w.sheet.band(stations.clone(),j0..j1))).collect())
            .collect();
        Band {span:stations.span(),walls}
    }).collect();
    let cuts: Vec<f64> = bands.iter().map(|b| b.span[0]).chain([b]).collect();
    // per loop, per end, the rims' edges (none where the loop vanished whole, or closed on itself)
    let mut rims: Vec<[Vec<(EdgeId,bool)>;2]> = Vec::new();
    // each band's rails, and the wall each is the start of; and its faces
    let mut all_rails: Vec<Vec<(EdgeId,Arc<Sheet>)>> = vec![Vec::new();bands.len()];
    let mut faces: Vec<Vec<FaceId>> = vec![Vec::new();bands.len()];
    let mut whole: Vec<FaceId> = Vec::new();
    for (li,walls) in loops.iter().enumerate() {
        let m = walls.len();
        let closed = m == 1 && walls[0].sheet.closed;
        if (m == 1) != closed { return Err(KernelError::failed("a face family's loop of one edge must run round")) }
        // the corners in one place over the interval, and the edges on one line
        let still: Vec<bool> = walls.iter().map(|w| stands(w,tol)).collect();
        let runs = hinged(walls,tol);
        if runs.iter().any(|r| r.1 == m) { return Err(KernelError::failed("a face family's section stays on one line: it sweeps no solid")) }
        // each cut's corners — the ends' and each crease's — those an edge vanished between at an
        // end joined in one vertex
        let mut corner_ids: Vec<Vec<VertexId>> = Vec::with_capacity(cuts.len());
        let mut vanished: Vec<Vec<bool>> = Vec::with_capacity(cuts.len());
        // and the side each closed on at an end
        let mut met: Vec<Vec<Option<usize>>> = Vec::with_capacity(cuts.len());
        for (e,&s) in cuts.iter().enumerate() {
            if round && e+1 == cuts.len() {
                corner_ids.push(corner_ids[0].clone());
                vanished.push(vanished[0].clone());
                met.push(met[0].clone());
                continue
            }
            let end = !round && (e == 0 || e+1 == cuts.len());
            vanished.push(walls.iter().map(|w| end && rim_length(&w.sheet,s) <= vanish).collect());
            met.push(if end { closing(walls,s,vanish,if e == 0 { "start" } else { "end" })? } else { vec![None;m] });
            let mut root: Vec<usize> = (0..m).collect();
            let mut join = |a: usize,b: usize| {
                let (x,y) = (root[a%m],root[b%m]);
                for r in &mut root { if *r == y { *r = x; } }
            };
            for k in 0..m {
                if vanished[e][k] && !closed { join(k,k+1); }
                if let Some(j) = met[e][k] { join(k,j+1); }
            }
            let mut ids = vec![VertexId(u32::MAX);m];
            if let Some(first) = corner_ids.first() {
                for k in (0..m).filter(|&k| still[k]) { ids[root[k]] = first[k]; }
            }
            for k in 0..m {
                if ids[root[k]] == VertexId(u32::MAX) {
                    let members: Vec<V> = (0..m).filter(|&j| root[j] == root[k]).map(|j| walls[j].sheet.rim(0.,s).0).collect();
                    let p = scale(members.iter().fold([0.;3],|acc,&q| add(acc,q)),1./members.len() as f64);
                    ids[root[k]] = out.vertex(p);
                }
                ids[k] = ids[root[k]];
            }
            corner_ids.push(ids);
        }
        let hinges: Vec<Hinge> = runs.into_iter().map(|run| hinge(&mut out,walls,&bands,&cuts,&mut corner_ids,run,tol))
            .collect::<Result<_,_>>()?;
        let on_hinge = |k: usize| hinges.iter().find(|h| (k+m-h.first)%m < h.len);
        // the corner `k` a hinge has, and which of its ends
        let sliding = |k: usize| hinges.iter().find_map(|h| {
            if k == h.first { Some((h,0)) } else if k == (h.first+h.len)%m { Some((h,1)) } else { None }
        });
        // each corner's rail, a band at a time
        let rails: Vec<Vec<EdgeId>> = bands.iter().enumerate().map(|(bi,band)| (0..m).map(|k| {
            let v = [corner_ids[bi][k],corner_ids[bi+1][k]];
            if still[k] || on_hinge(k).is_some() || sliding(k).is_some() { return out.edge(EdgeCurve::Degenerate,band.span,[v[0],v[0]]) }
            out.edge(EdgeCurve::Curve(Rail::curve(band.walls[li][k].clone(),0.)),band.span,v)
        }).collect()).collect();
        // (a corner that stands still is a degenerate edge of each of its two walls)
        let ends_still: Vec<Vec<EdgeId>> = bands.iter().enumerate().map(|(bi,band)| (0..m).map(|k| {
            if !still[k] { return rails[bi][k] }
            let v = corner_ids[bi][k];
            out.edge(EdgeCurve::Degenerate,band.span,[v,v])
        }).collect()).collect();
        for ((all,rails),band) in all_rails.iter_mut().zip(&rails).zip(&bands) {
            all.extend((0..m).filter(|&k| !still[k] && on_hinge(k).is_none() && sliding(k).is_none()).map(|k| (rails[k],band.walls[li][k].clone())));
        }
        // each edge's rim where a band begins and where the last ends, vanished only at the ends
        let mut ends: Vec<Vec<Rimmed>> = Vec::with_capacity(cuts.len());
        for (e,&s) in cuts.iter().enumerate() {
            if round && e+1 == cuts.len() { ends.push(ends[0].clone()); continue }
            let band = &bands[e.min(bands.len()-1)];
            let mut rim: Vec<Rimmed> = Vec::with_capacity(m);
            for k in 0..m {
                // (the edge of the side it closed on, laid already, walked the other way)
                if let Some(j) = met[e][k].filter(|&j| j < k) {
                    rim.push(Rimmed {edge:rim[j].edge,back:true,capped:false});
                    continue
                }
                let v = [corner_ids[e][k],corner_ids[e][(k+1)%m]];
                let id = if vanished[e][k] || on_hinge(k).is_some() {
                    out.edge(EdgeCurve::Degenerate,[0.,1.],[v[0],v[0]])
                } else {
                    let (curve,t) = rim_curve(&band.walls[li][k],s);
                    out.edge(EdgeCurve::Curve(curve),t,v)
                };
                rim.push(Rimmed {edge:id,back:false,capped:!round && !vanished[e][k] && met[e][k].is_none()});
            }
            ends.push(rim);
        }
        // the walls that are one surface over every band, each a face
        let ones: Vec<bool> = walls.iter().map(|w| one && !round && bands.len() > 1 && {
            let size = distance(w.sheet.d1([0.,a]).0,w.sheet.d1([1.,b]).0).max(distance(w.sheet.d1([1.,a]).0,w.sheet.d1([0.,b]).0));
            analytic(&w.sheet,AGREE*size.max(f64::MIN_POSITIVE)).is_some()
        }).collect();
        for (bi,band) in bands.iter().enumerate() {
            let [lo,hi] = band.span;
            let middle = (lo+hi)/2.;
            // which way the loop runs about its own plane in this band: the section may have
            // turned round since the family's middle (a U)
            let n_loop = unit(newell(&loop_points(walls,middle)));
            for (k,w) in walls.iter().enumerate() {
                if on_hinge(k).is_some() || ones[k] && bi > 0 { continue }
                // (the bands the face runs over, and its sheet over them)
                let over = if ones[k] { bi..bands.len() } else { bi..bi+1 };
                let sheet = if ones[k] { &w.sheet } else { &band.walls[li][k] };
                let to = over.end;
                // the rail at `u` over band `b`, walked up at `1` and down at `0`: one edge, or what
                // a hinge's corner slides along
                let rail = |b: usize,u: f64| -> Vec<Coedge> {
                    let c = if u == 0. { k } else { (k+1)%m };
                    let Some((h,side)) = sliding(c) else {
                        let [p,q] = bands[b].span;
                        return vec![Coedge {edge:if u == 0. { rails[b][c] } else { ends_still[b][c] },reversed:u == 0.,pcurve:Pcurve::Line {a:[u,p],b:[u,q]}}]
                    };
                    let mut l: Vec<Coedge> = h.slides[side][b].iter().map(|x| {
                        let [p,q] = if x.back { [x.over[1],x.over[0]] } else { x.over };
                        let (a,b) = ([u,p],[u,q]);
                        Coedge {edge:x.edge,reversed:(u == 0.) != x.back,pcurve:if x.even { Pcurve::Line {a,b} } else { Pcurve::Inverse {a,b} }}
                    }).collect();
                    if u == 0. { l.reverse(); }
                    l
                };
                let line = |p: Uv,q: Uv| Pcurve::Line {a:p,b:q};
                // the rim at `s`, walked along `u` or (`against`) against it
                let rim = |r: &Rimmed,s: f64,against: bool| Coedge {edge:r.edge,reversed:against != r.back,
                    pcurve:if r.back { line([1.,s],[0.,s]) } else { line([0.,s],[1.,s]) }};
                let mut l = vec![rim(&ends[bi][k],lo,false)];
                l.extend(over.clone().flat_map(|b| rail(b,1.)));
                l.push(rim(&ends[to][k],bands[to-1].span[1],true));
                l.extend(over.rev().flat_map(|b| rail(b,0.)));
                // outward, in the section's plane: right of the walk about its own loop's normal
                // for the outer loop, left of it for a hole
                let (_,tangent,_) = sheet.d1([0.5,middle]);
                let outward = if li == 0 { cross(tangent,n_loop) } else { cross(n_loop,tangent) };
                let surface = Surface::Defined(Frame::about(w.sheet.rim(0.,a).0,section),crate::geom::DefinedSurface::of_shared(sheet.clone()));
                let reversed = dot(surface.normal_raw([0.5,middle]),outward) < 0.;
                let face = Face {surface,reversed,loops:vec![],name:w.name.clone().into()};
                let ccw = out.loop_area(&face,&l) > 0.;
                if ccw == reversed { l = reverse_loop(l); }
                let id = out.face(Face {loops:vec![l],..face});
                if ones[k] { whole.push(id) } else { faces[bi].push(id) }
            }
        }
        // the caps' rims: the first cut's and the last's
        let last = ends.pop().unwrap_or_default();
        let first = ends.swap_remove(0);
        rims.push([(0,first),(1,last)].map(|(e,rim)| rim.iter().enumerate().flat_map(|(k,x)| match on_hinge(k) {
            // (none on a ring, which has no caps for the line to be an edge of)
            Some(h) if h.first == k && !round => h.caps[e].clone(),
            Some(_) => vec![],
            None => if x.capped { vec![(x.edge,false)] } else { vec![] },
        }).collect()));
    }
    // the caps: the start's material toward where the stations go, the end's behind it
    for (e,s,name) in [(0,a,"start"),(1,b,"end")] {
        if rims[0][e].is_empty() {
            if rims.iter().any(|r| !r[e].is_empty()) { return Err(KernelError::failed(format!("a face family's section vanishes or closes at its {name} but a hole of it does not"))) }
            continue
        }
        let pts = loop_points(&loops[0],s);
        let normal = unit(newell(&pts));
        let centre = scale(pts.iter().fold([0.;3],|acc,&q| add(acc,q)),1./pts.len() as f64);
        // the way the stations go there: their corners' rates, summed
        let rate = loops[0].iter().fold([0.;3],|acc,w| add(acc,w.sheet.d1([0.,s]).2));
        let travel = if dot(normal,rate) > 0. { normal } else { scale(normal,-1.) };
        let outward = if e == 0 { scale(travel,-1.) } else { travel };
        let surface = Surface::Plane(Frame::about(centre,normal));
        let reversed = dot(normal,outward) < 0.;
        let face = Face {surface,reversed,loops:vec![],name:name.into()};
        let mut cap_loops = Vec::new();
        for (li,r) in rims.iter().enumerate() {
            if r[e].is_empty() { continue }
            // (closed on itself between two parts still open, the cap would be a loop for each)
            let ends = |&(edge,back): &(EdgeId,bool)| { let [p,q] = out.edges()[edge.index()].v; if back { [q,p] } else { [p,q] } };
            if r[e].iter().zip(r[e].iter().cycle().skip(1)).any(|(x,y)| ends(x)[1] != ends(y)[0]) {
                return Err(KernelError::failed(format!("a face family's section closes at its {name} into parts apart from each other")))
            }
            let l: Vec<Coedge> = r[e].iter()
                .map(|&(edge,reversed)| Coedge {edge,reversed,pcurve:Pcurve::Inverse {a:[0.;2],b:[0.;2]}}).collect();
            let ccw = out.loop_area(&face,&l) > 0.;
            // the outer loop turns with the face's sense, its holes against it
            cap_loops.push(if (li == 0) != (ccw != reversed) { reverse_loop(l) } else { l });
        }
        out.face(Face {loops:cap_loops,..face});
    }
    // a band carried rigidly, its walls on what its first rim sweeps and its rails on what each
    // corner does — the whole band exact, its every wall held to the general one — else wall by
    // wall. The motion the statements carry the station by, where they say one (#366); else read
    // off the band's stations
    let general = out.clone();
    for ((band,rails),faces) in bands.iter().zip(all_rails).zip(faces) {
        let rigid = if bands.len() == 1 { stated } else { None }.or_else(|| carried(&band.walls,tol));
        if let Some(carry) = rigid {
            let mut exact = out.clone();
            for (k,sheet) in rails {
                let (curve,span) = rail_curve(&sheet,carry);
                exact.set_edge_curve(k,EdgeCurve::Curve(curve));
                exact.set_edge_span(k,span);
            }
            let lowered = lower(exact.as_brep(),general.as_brep(),&faces,Some(carry));
            if lowered.len() == faces.len() {
                for (fi,face) in lowered { exact.set_face(fi,face); }
                out = exact;
                continue
            }
        }
        let lowered = lower(out.as_brep(),general.as_brep(),&faces,None);
        for (fi,face) in lowered { out.set_face(fi,face); }
    }
    let lowered = lower(out.as_brep(),general.as_brep(),&whole,None);
    if lowered.len() != whole.len() { return Ok(None) }
    for (fi,face) in lowered { out.set_face(fi,face); }
    // (without the rims between bands that no wall ends at, and the vanished edges of the walls put
    // on planes, which no face uses now)
    Ok(Some(out.finish().compacted()))
}

/// **A face family whose section comes back to itself** (a ball's tube along a path that closes on
/// itself, `canal::ring`; the sector of one about a closed crease, `offset::sectors`): its
/// one loop of walls, its last station its first, bounds a solid with no cap. Each wall is two
/// faces on its one sheet, each over half its interval, so that no face meets itself across its
/// own rim, and an edge lying along a wall lies along each face's surface whole; the rims where the
/// halves meet are the sections there, the rails between them each wall's first (a round wall
/// alone, its seam); a wall lying on a plane or a surface of revolution is put on it (`lower`).
/// Its walls run in walk order, each from its corner to the next's: one round wall alone running
/// round, or two or more walls, none running round. Refused where the section does not come back
/// to itself.
pub(crate) fn ring(loop_: &[Wall]) -> Result<Brep,KernelError> {
    let m = loop_.len();
    let alone = m == 1 && loop_[0].sheet.closed && matches!(loop_[0].sheet.run,Run::Round);
    if !(alone || m >= 2 && loop_.iter().all(|w| !w.sheet.closed)) {
        return Err(KernelError::failed("a ring of a face family is one round wall, or a loop of walls none of which runs round"))
    }
    let walls: Vec<Wall> = loop_.iter().map(|w| Wall {sheet:Arc::new(Sheet {ring:true,..(*w.sheet).clone()}),name:w.name.clone()}).collect();
    let sheets: Vec<&Arc<Sheet>> = walls.iter().map(|w| &w.sheet).collect();
    let [a,b] = sheets[0].span();
    if sheets.iter().any(|sh| sh.span() != [a,b]) { return Err(KernelError::failed("a face family's walls run over different intervals")) }
    for &sheet in &sheets {
        let size = rim_length(sheet,a);
        if (0..=4).any(|j| distance(sheet.rim(j as f64/4.,a).0,sheet.rim(j as f64/4.,b).0) > AGREE*size) {
            return Err(KernelError::failed("a face family's section does not come back to itself"))
        }
    }
    let m2 = 0.5*(a+b);
    let section = unit(newell(&loop_points(&walls,m2)));
    let mut out = Brep::editor();
    // the corners at each cut (`a`, then the middle): each wall's start; alone, its one point
    let v: Vec<Vec<VertexId>> = [a,m2].iter().map(|&s| sheets.iter().map(|sh| out.vertex(sh.rim(0.,s).0)).collect()).collect();
    let next = |k: usize| (k+1)%m;
    // each wall's rim at each cut, from its corner to the next's
    let rims: Vec<Vec<EdgeId>> = [a,m2].iter().enumerate().map(|(c,&s)| (0..m).map(|k| {
        let (curve,t) = rim_curve(sheets[k],s);
        out.edge(EdgeCurve::Curve(curve),t,[v[c][k],v[c][next(k)]])
    }).collect()).collect();
    let halves = [[a,m2],[m2,b]];
    // each corner's rail over each half, the wall's first
    let rails: Vec<Vec<EdgeId>> = halves.iter().enumerate().map(|(h,&[lo,hi])| (0..m).map(|k| {
        out.edge(EdgeCurve::Curve(Rail::curve(sheets[k].clone(),0.)),[lo,hi],[v[h][k],v[1-h][k]])
    }).collect()).collect();
    for k in 0..m {
        let surface = Surface::Defined(Frame::about(sheets[k].rim(0.,a).0,section),crate::geom::DefinedSurface::of_shared(sheets[k].clone()));
        for (h,&[lo,hi]) in halves.iter().enumerate() {
            let line = |p: Uv,q: Uv| Pcurve::Line {a:p,b:q};
            let mut l = vec![
                Coedge {edge:rims[h][k],reversed:false,pcurve:line([0.,lo],[1.,lo])},
                Coedge {edge:rails[h][next(k)],reversed:false,pcurve:line([1.,lo],[1.,hi])},
                Coedge {edge:rims[1-h][k],reversed:true,pcurve:line([0.,hi],[1.,hi])},
                Coedge {edge:rails[h][k],reversed:true,pcurve:line([0.,lo],[0.,hi])},
            ];
            // outward: right of the walk about the section's own normal there
            let middle = (lo+hi)/2.;
            let (_,tangent,_) = sheets[k].d1([0.5,middle]);
            let outward = cross(tangent,unit(newell(&loop_points(&walls,middle))));
            let reversed = dot(surface.normal_raw([0.5,middle]),outward) < 0.;
            let face = Face {surface:surface.clone(),reversed,loops:vec![],name:walls[k].name.clone().into()};
            let ccw = out.loop_area(&face,&l) > 0.;
            if ccw == reversed { l = reverse_loop(l); }
            out.face(Face {loops:vec![l],..face});
        }
    }
    // a wall lying on a plane or a surface of revolution put on it, as `family` puts it
    let faces: Vec<FaceId> = out.as_brep().face_ids().collect();
    let lowered = lower(out.as_brep(),out.as_brep(),&faces,None);
    for (fi,face) in lowered { out.set_face(fi,face); }
    Ok(out.finish())
}

/// **A section carried rigidly** (#243 L6): the motion every station is the first one moved by,
/// where there is one — a screw (a turn about one axis and a step along it in proportion to the
/// turn, a turn alone included) or a step along one line. Read off the section's points at every
/// node and the ends (four an edge): each station's place against the first by three of them,
/// the turn's axis off the station turned farthest from square, its centre off the one turned
/// nearest a half turn, each station's turn unwound from the last one's; then every point of every
/// station held to the motion within `tol`, the turn and the step running one way together. Never
/// read off what wrote the section: a helix's word, a twisted duct and a coil all say it alike.
fn carried(loops: &[Vec<Arc<Sheet>>],tol: f64) -> Option<Carry> {
    let first = loops.first()?.first()?;
    let [a,b] = first.span();
    let st = &first.stations;
    let mut at: Vec<f64> = st.at.iter().zip(&st.spans).flat_map(|(nodes,sp)| nodes.map(|s| s.clamp(sp[0],sp[1]))).collect();
    at.push(a);
    at.push(b);
    at.sort_by(f64::total_cmp);
    at.dedup();
    let points = |s: f64| -> Vec<V> {
        loops.iter().flatten().flat_map(|w| { let n = w.numbers(s); (0..4).map(move |j| w.at(&n,j as f64/4.).0) }).collect()
    };
    let p0 = points(a);
    // three points of the first station well apart: its first, the farthest from it, and the
    // farthest from the line through those two
    let i1 = (0..p0.len()).max_by(|&i,&j| distance(p0[i],p0[0]).total_cmp(&distance(p0[j],p0[0])))?;
    let d1 = crate::util::space::normalised(sub(p0[i1],p0[0]))?;
    let off = |p: V| norm(cross(d1,sub(p,p0[0])));
    let i2 = (0..p0.len()).max_by(|&i,&j| off(p0[i]).total_cmp(&off(p0[j])))?;
    if !(off(p0[i2]) > 1e3*tol) { return None }
    let frame = |p: &[V]| -> [V;3] {
        let e1 = unit(sub(p[i1],p[0]));
        let w = sub(p[i2],p[0]);
        let e2 = unit(sub(w,scale(e1,dot(w,e1))));
        [e1,e2,cross(e1,e2)]
    };
    let f0 = frame(&p0);
    // each station's turn `R` (taking the first station's frame to its own) and step `t`:
    // x ↦ R x + t
    let turn = |f: &[V;3],x: V| -> V { add(add(scale(f[0],dot(x,f0[0])),scale(f[1],dot(x,f0[1]))),scale(f[2],dot(x,f0[2]))) };
    let mut moves: Vec<([V;3],V,Vec<V>)> = Vec::with_capacity(at.len());
    for &s in &at {
        let p = points(s);
        let f = frame(&p);
        let t = sub(p[0],turn(&f,p0[0]));
        moves.push((f,t,p));
    }
    // sin θ times the axis, and cos θ, of a turn: Σ f0ᵢ × R f0ᵢ = 2 sin θ a, Σ f0ᵢ · R f0ᵢ = 1 + 2 cos θ
    let sine = |f: &[V;3]| scale((0..3).fold([0.;3],|acc,i| add(acc,cross(f0[i],f[i]))),0.5);
    let cosine = |f: &[V;3]| ((0..3).map(|i| dot(f0[i],f[i])).sum::<f64>()-1.)/2.;
    let held = |carry: &Carry,v: &[f64]| moves.iter().zip(v).all(|((_,_,p),&v)| p0.iter().zip(p).all(|(&x,&y)| distance(carry.at(x,v),y) <= tol));
    let widest = (0..moves.len()).max_by(|&i,&j| norm(sine(&moves[i].0)).total_cmp(&norm(sine(&moves[j].0))))?;
    if norm(sine(&moves[widest].0)) <= 1e-12 {
        // no turn: a step along one line
        let delta = moves.last()?.1;
        let len = norm(delta);
        if !(len > 1e3*tol) { return None }
        let v: Vec<f64> = moves.iter().map(|m| dot(m.1,delta)/(len*len)).collect();
        let carry = Carry::Line {delta};
        return (v.windows(2).all(|w| w[1] >= w[0]) && held(&carry,&v)).then_some(carry)
    }
    let axis = unit(sine(&moves[widest].0));
    // each station's turn about `axis`, signed, unwound from the last
    let w0 = crate::util::space::normalised(cross(axis,f0[0])).or_else(|| crate::util::space::normalised(cross(axis,f0[1])))?;
    let mut theta: Vec<f64> = Vec::with_capacity(moves.len());
    for (f,_,_) in &moves {
        let w = turn(f,w0);
        let raw = dot(axis,cross(w0,w)).datan2(dot(w0,w));
        let last = theta.last().copied().unwrap_or(0.);
        theta.push(raw+std::f64::consts::TAU*((last-raw)/std::f64::consts::TAU).round());
    }
    let angle = *theta.last()?;
    if !(angle.abs() > 1e-9) { return None }
    // the centre, off the station turned nearest a half turn: (I − R) c = t − (a·t) a in the
    // plane square to the axis, so c = ½ b + ½ cot(θ/2) a × b there
    let half = (0..moves.len()).max_by(|&i,&j| cosine(&moves[j].0).total_cmp(&cosine(&moves[i].0)))?;
    let t = moves[half].1;
    let bv = sub(t,scale(axis,dot(axis,t)));
    let centre = add(scale(bv,0.5),scale(cross(axis,bv),0.5/(theta[half]/2.).dtan()));
    let advance = dot(axis,moves.last()?.1);
    let v: Vec<f64> = theta.iter().map(|th| th/angle).collect();
    let carry = Carry::Screw {center:centre,axis,angle,advance};
    (v.windows(2).all(|w| w[1] >= w[0]) && held(&carry,&v)).then_some(carry)
}

/// How near a lowered surface must pass every point of the sheet it stands for, as a part of the
/// wall's size, and how near their areas must agree.
const AGREE: f64 = 1e-10;

/// **The analytic fast path**: each wall whose sheet is a plane, a cylinder, a cone or a torus put
/// on that surface — read off what its numbers do, never off what made them: a line edge that
/// stays in one plane; an arc whose plane stays square to one axis through its centre (a cylinder
/// where its radius holds, else a cone where the radius runs with the height); an arc whose plane
/// turns about one axis lying in it (a torus). Failing those, where the section moves rigidly by
/// `carry` (`carried`), the surface its first rim sweeps (`swept`). Held to the sheet before it is
/// kept: the sheet's points at every node on the surface within `AGREE` of the wall's size, and
/// the face's area on it within `AGREE` of the sheet's in `general`. A wall with a vanished edge is
/// lowered only to a plane, and has no edge there. The walls among `faces` of `b` that lower, each
/// as its face on its new surface.
fn lower(b: &Brep,general: &Brep,faces: &[FaceId],carry: Option<Carry>) -> Vec<(FaceId,Face)> {
    let mut out = Vec::new();
    for &fi in faces {
        let Some(sheet) = b[fi].surface.defined_shared::<Sheet>() else { continue };
        let [s0,s1] = sheet.span();
        let size = distance(sheet.d1([0.,s0]).0,sheet.d1([1.,s1]).0).max(distance(sheet.d1([1.,s0]).0,sheet.d1([0.,s1]).0));
        let tol = AGREE*size.max(f64::MIN_POSITIVE);
        let degenerate = b[fi].loops[0].iter().any(|c| matches!(b[c.edge].curve,EdgeCurve::Degenerate));
        let frame = *b[fi].surface.frame();
        let candidates = [analytic(&sheet,tol),carry.map(|c| Surface::Defined(frame,crate::geom::DefinedSurface::of_shared(swept(&sheet,c))))];
        for surface in candidates.into_iter().flatten() {
            if degenerate && !matches!(surface,Surface::Plane(_)) { continue }
            if let Some(face) = lowered(b,general,fi,&sheet,surface,size,tol) { out.push((fi,face)); break }
        }
    }
    out
}

/// The wall `sheet` swept by `carry` from its rim at the family's start: `M(v)·C(u)`, the rim
/// blended with itself (`blend::Blend`); at `u = 0`, its rail.
fn swept(sheet: &Arc<Sheet>,carry: Carry) -> Arc<Blend> {
    let (curve,t) = rim_curve(sheet,sheet.span()[0]);
    Arc::new(Blend::of(curve.clone(),t,curve,t,carry,sheet.closed))
}

/// What `carry` takes the corner `sheet` starts at along, and its stretch: a line of a step, a
/// circle of a turn of less than a whole one, else the swept wall's own rail. (A line or a circle
/// said as one: what reads an edge's kind, a round's or a file's writer, finds it.)
fn rail_curve(sheet: &Arc<Sheet>,carry: Carry) -> (Curve,[f64;2]) {
    let p = sheet.rim(0.,sheet.span()[0]).0;
    match carry {
        Carry::Line {delta} => return (Curve::Line {p,d:unit(delta)},[0.,norm(delta)]),
        Carry::Screw {center,axis,angle,advance} if advance.abs() <= 1e-12*distance(p,center) && angle.abs() < std::f64::consts::TAU => {
            let c = add(center,scale(axis,dot(sub(p,center),axis)));
            let r = distance(p,c);
            // (a corner on the axis itself stands still)
            if r > 1e-9*distance(p,center) { return (Curve::Circle(Frame::new(c,scale(axis,angle.signum()),sub(p,c)),r),[0.,angle.abs()]) }
        }
        _ => {}
    }
    (crate::blend::Iso::curve(swept(sheet,carry),0.),[0.,1.])
}

/// Face `fi` of `b`, whose surface is `sheet`, put on `surface` — or none where the sheet's points
/// at a node stray from it by more than `tol`, or the face's area on it is not the sheet's in
/// `general` (the solid on its sheets, edge for edge) to `AGREE` (`size` the wall's).
fn lowered(b: &Brep,general: &Brep,fi: FaceId,sheet: &Arc<Sheet>,surface: Surface,size: f64,tol: f64) -> Option<Face> {
    let [s0,s1] = sheet.span();
    // every node's points on it
    let on = sheet.stations.at.iter().zip(&sheet.stations.spans).all(|(at,sp)| at.iter().all(|&s| {
        let s = s.clamp(sp[0],sp[1]);
        (0..=8).all(|i| { let p = sheet.d1([i as f64/8.,s]).0; distance(surface.point(surface.inverse(p)),p) <= tol })
    }));
    if !on { return None }
    // the corners' parameters on it, each walked to from the last so a periodic one unwraps
    let chart = |uv: Uv,from: Option<(Uv,Uv)>| -> Uv {
        let Some((from_fs,from_uv)) = from else { return surface.inverse(sheet.d1(uv).0) };
        let mut at = from_uv;
        for j in 1..=32 {
            let f = j as f64/32.;
            let q = [from_fs[0]+(uv[0]-from_fs[0])*f,from_fs[1]+(uv[1]-from_fs[1])*f];
            at = crate::topo::unwrap(surface.inverse(sheet.d1(q).0),at,surface.periods());
        }
        at
    };
    let c00 = chart([0.,s0],None);
    // a point of the rim or a rail: along the wall's first rail, then across it
    let corner = |uv: Uv| -> Uv {
        let on = if uv[1] == s0 { c00 } else { chart([0.,uv[1]],Some(([0.,s0],c00))) };
        if uv[0] == 0. { on } else { chart(uv,Some(([0.,uv[1]],on))) }
    };
    let mut face = b[fi].clone();
    for c in face.loops.iter_mut().flatten() {
        let (Pcurve::Line {a,b: z} | Pcurve::Inverse {a,b: z}) = c.pcurve else { continue };
        let (p,q) = (corner(a),corner(z));
        c.pcurve = Pcurve::Inverse {a:p,b:q};
    }
    // (a vanished edge is the run its sheet's parameters collapse there, and a plane's collapse
    // nowhere: a wall that narrows to a point is a triangle, whose corner is that point, and a
    // Boolean would walk the edge as a loop alone.  Only a plane takes such a wall, `lower`)
    for l in &mut face.loops { l.retain(|c| !matches!(b[c.edge].curve,EdgeCurve::Degenerate)); }
    face.surface = surface;
    // the face's sense: its outward normal as the sheet's
    let sheet_face = &general[fi];
    let mid = [0.5,(s0+s1)/2.];
    let (x,_,_) = sheet.d1(mid);
    let out = scale(sheet_face.surface.normal_raw(mid),if sheet_face.reversed { -1. } else { 1. });
    face.reversed = dot(face.surface.normal_raw(face.surface.inverse(x)),out) < 0.;
    let ccw = b.loop_area(&face,&face.loops[0]) > 0.;
    if ccw == face.reversed { face.loops[0] = reverse_loop(face.loops[0].clone()); }
    let (want,got) = (crate::props::area(general,sheet_face),crate::props::area(b,&face));
    ((want-got).abs() <= AGREE*want.abs().max(size*size*AGREE)).then_some(face)
}

/// The analytic surface a wall's sheet is, where its numbers say it is one (see `lower`): read off
/// its first, middle and last nodes and the axis they give, and held to every node after.
fn analytic(sheet: &Sheet,tol: f64) -> Option<Surface> {
    let nodes = &sheet.nodes;
    match sheet.run {
        Run::Line => {
            // the plane of the first node's line and the farthest other end
            let (a,b) = (v3(&nodes[0],0),v3(&nodes[0],3));
            let d = sub(b,a);
            let far = nodes.iter().flat_map(|n| [v3(n,0),v3(n,3)]).max_by(|p,q| norm(cross(d,sub(*p,a))).total_cmp(&norm(cross(d,sub(*q,a)))))?;
            let normal = crate::util::space::normalised(cross(d,sub(far,a)))?;
            let flat = nodes.iter().all(|n| [v3(n,0),v3(n,3)].iter().all(|&p| dot(sub(p,a),normal).abs() <= tol));
            if flat { return Some(Surface::Plane(Frame::new(a,normal,d))) }
            turned_line(nodes,tol)
        }
        Run::Round => {
            let all: Vec<(V,V,f64)> = nodes.iter().map(|n| circle(n,1e-9)).collect::<Option<_>>()?;
            let (c0,z0,r0) = all[0];
            let (c1,_,_) = all[all.len()-1];
            // (the plane nearest square to the first: a half turn's last is the first's own again)
            let (cq,zq,_) = all.iter().copied().min_by(|a,b| dot(a.1,z0).abs().total_cmp(&dot(b.1,z0).abs()))?;
            if norm(cross(z0,zq)) <= 1e-9 {
                // coaxial: every centre on the axis, every plane square to it
                let axis = crate::util::space::normalised(sub(c1,c0)).filter(|e| norm(cross(*e,z0)) <= 1e-9)?;
                let h = |c: V| dot(sub(c,c0),axis);
                if all.iter().any(|&(c,z,_)| norm(cross(z,axis)) > 1e-9 || norm(sub(sub(c,c0),scale(axis,h(c)))) > tol) { return None }
                let (r1,h1) = (all[all.len()-1].2,h(c1));
                let x = v3(&nodes[0],3);
                if (r1-r0).abs() <= tol {
                    return all.iter().all(|&(_,_,r)| (r-r0).abs() <= tol).then(|| Surface::Cylinder(Frame::new(c0,axis,x),r0))
                }
                // a cone: the radius affine in the height
                let slope = (r1-r0)/h1;
                if all.iter().any(|&(c,_,r)| (r0+slope*h(c)-r).abs() > tol) { return None }
                let half = slope.datan();
                return Some(Surface::Cone(Frame::new(c0,axis,x),r0,half))
            }
            // turned about one axis lying in every arc's plane: the line where the first plane and the
            // one nearest square to it meet, the centres all as far from it
            let along = unit(cross(z0,zq));
            // a point on both planes: solve z0·p = z0·c0, zq·p = zq·cq with p in the plane spanned by z0, zq
            let (d0,d1,k) = (dot(z0,c0),dot(zq,cq),dot(z0,zq));
            let det = 1.-k*k;
            if !(det.abs() > 1e-12) { return None }
            let (g0,g1) = ((d0-k*d1)/det,(d1-k*d0)/det);
            let o = add(scale(z0,g0),scale(zq,g1));
            let o = add(o,scale(along,dot(sub(c0,o),along)));
            let big = distance(c0,o);
            if !(big > r0) { return None }
            let ok = all.iter().all(|&(c,z,r)| (r-r0).abs() <= tol && dot(z,along).abs() <= 1e-9
                && dot(sub(c,o),along).abs() <= tol && (distance(c,o)-big).abs() <= tol && dot(sub(o,c),z).abs() <= tol);
            ok.then(|| Surface::Torus(Frame::new(o,along,sub(c0,o)),big,r0))
        }
        Run::Spline {..} | Run::Carried(_) | Run::Contact(_) => None,
    }
}

/// A line edge turned about one axis — its ends each keeping their distance from the axis and
/// their height along it, the axis the one three of one end's places circle, as far apart as any —
/// as the cylinder or the cone that turn sweeps.
fn turned_line(nodes: &[Vec<f64>],tol: f64) -> Option<Surface> {
    let p0 = v3(&nodes[0],0);
    let farthest = |by: &dyn Fn(V) -> f64| nodes.iter().map(|n| v3(n,0)).max_by(|&p,&q| by(p).total_cmp(&by(q)));
    let p1 = farthest(&|p| distance(p,p0))?;
    let e2 = sub(p1,p0);
    let pm = farthest(&|p| norm(cross(sub(p,p0),e2)))?;
    let e1 = sub(pm,p0);
    let z = cross(e1,e2);
    let zz = dot(z,z);
    if !(zz > 0.) { return None }
    // the centre of the circle through the three
    let centre = add(p0,scale(add(scale(cross(z,e1),dot(e2,e2)),scale(cross(e2,z),dot(e1,e1))),0.5/zz));
    let z = unit(z);
    let meridian = |p: V| { let d = sub(p,centre); let h = dot(d,z); (norm(sub(d,scale(z,h))),h) };
    let ((ra,ha),(rb,hb)) = (meridian(v3(&nodes[0],0)),meridian(v3(&nodes[0],3)));
    let keeps = nodes.iter().all(|n| {
        let ((r1,h1),(r2,h2)) = (meridian(v3(n,0)),meridian(v3(n,3)));
        (r1-ra).abs() <= tol && (h1-ha).abs() <= tol && (r2-rb).abs() <= tol && (h2-hb).abs() <= tol
    });
    if !keeps || (hb-ha).abs() <= tol { return None }
    let a = v3(&nodes[0],0);
    let x = sub(sub(a,centre),scale(z,ha));
    if (rb-ra).abs() <= tol { return Some(Surface::Cylinder(Frame::new(centre,z,x),ra)) }
    // its axis the way the line climbs, so its half-angle is under a right angle
    let (z,h0,dh) = if hb > ha { (z,ha,hb-ha) } else { (scale(z,-1.),-ha,ha-hb) };
    Some(Surface::Cone(Frame::new(add(centre,scale(z,h0)),z,x),ra,(rb-ra).datan2(dh)))
}

/// The path a ball's centre runs (`Node::Canal`): carried by a screw about the line through
/// `origin` along `axis`, turning by `angle` and stepping `advance` (a turn with no step, a slide
/// with no turn), by several one after another, each where the one before it leaves the centre and
/// heading as it does (a line, a bend and a line, #880 K1), or along a path no closed form carries
/// (#684 D), the ball's disc square to it a face family's one round wall, its stations read off the
/// motion (`tube`).
#[derive(Clone,Debug)]
pub enum Spine { Screw { origin: V,axis: V,angle: f64,advance: f64 },Chain(Vec<Link>),Tube(Family) }

/// One link of a chain a ball's centre runs (`Spine::Chain`): the screw about the line through
/// `origin` along `axis` that carries it, turning by `angle` and stepping `advance`.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Link { pub origin: V,pub axis: V,pub angle: f64,pub advance: f64 }

/// A face family as its walls (`brep::family`): the pieces of its interval, the six stations of
/// each, how short an edge's run at an end is to have vanished there (mm), and per loop of its
/// section, per edge in walk order, its wall.
#[derive(Clone,Debug)]
pub struct Family { pub spans: Vec<[f64;2]>,pub at: Vec<[f64;6]>,pub vanish: f64,
    pub loops: Vec<Vec<FamilyWall>>,
    /// The motion that carries the section, where the station's statements say so (#366): every
    /// row reading the running number a point carried by one motion to a roll affine in it.  Over
    /// the family's whole interval, its first rim the start.  `None`, read off the stations.
    pub carry: Option<crate::geom::Carry> }

/// A wall of a `Family`: its name, its edge's kind, whether that edge runs round alone, and its
/// numbers at every station, piece by piece (`brep::family::Run`).
#[derive(Clone,Debug)]
pub struct FamilyWall { pub name: String,pub run: crate::family::Run,pub closed: bool,pub nodes: Vec<Vec<f64>> }

/// A family's walls, each loop's, every sheet over the family's one set of stations.
pub(crate) fn walls(f: &Family) -> Result<Vec<Vec<Wall>>,KernelError> {
    use crate::family::{Sheet,Stations,Wall};
    let stations = std::sync::Arc::new(Stations::new(f.spans.clone(),f.at.clone())?);
    f.loops.iter().map(|l| l.iter().map(|w| Ok(Wall {
        sheet:std::sync::Arc::new(Sheet::new(w.run.clone(),stations.clone(),w.nodes.clone(),w.closed)?),name:w.name.clone()}))
        .collect()).collect()
}

/// The solid a family's walls bound, with its end caps (`family::family`), or, where its section
/// comes back to itself, closed on itself with none (`family::ring`, a ball's tube along a closed
/// path).
pub(crate) fn family_solid(f: &Family,ring: bool) -> Result<Brep,KernelError> {
    let walls = walls(f)?;
    if !ring { return family(&walls,f.vanish,f.carry) }
    let [w] = &walls[..] else { return Err(KernelError::failed("a ring of a face family is one loop")) };
    self::ring(w)
}
