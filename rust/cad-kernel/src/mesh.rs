//! A B-rep meshed within a stated sag: every edge sampled once, in space, so the two faces that
//! share it share its points to the bit; every face triangulated in its own parameters (scaled
//! to lengths, mirrored where the face is reversed, so its triangles turn with its material
//! normal) as the constrained Delaunay triangulation of its loops' samples — each found by walking
//! to it, its cavity replaced, the loops' sides recovered by flips — and refined where a triangle's
//! measured sag — the surface's distance from it at its middle and at the middles of its inner sides
//! — exceeds the bar, its middle put in and the triangulation made Delaunay about it again — and
//! where a facet turns from its surface's outward normal, since a sag says nothing of which way a
//! facet faces. The faces are meshed side by side.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Rigid,Uv,V};
use super::topo::{Brep,EdgeCurve};
use crate::util::expansion::Expansion;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};

/// Triangles over shared points, each turning with the solid's outward normal.
#[derive(Clone,Debug,Default)]
pub struct Mesh { pub pts: Vec<V>,pub tris: Vec<[u32;3]>,
    /// The face of the meshed B-rep each triangle is of (a pattern's: the sector's).
    pub of: Vec<u32>,
    /// The greatest sag measured on any face's triangles.
    pub sag: f64,
    /// Triangles facing against their surface's outward normal at their middle, of those thicker
    /// than a tenth of the bar (none, but where a face's refinement ran out of points).
    pub turned: usize }

impl Mesh {
    /// Nine coordinates a triangle, for STL.
    pub fn triangles(&self) -> Vec<f64> {
        self.tris.iter().flat_map(|t| t.iter().flat_map(|&i| self.pts[i as usize])).collect()
    }
}

/// `(b − a) × (c − a)`'s sign, exactly.
fn orient(a: [f64;2],b: [f64;2],c: [f64;2]) -> i8 {
    let det = (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    let bound = 1e-14*((b[0]-a[0]).abs()*(c[1]-a[1]).abs()+(b[1]-a[1]).abs()*(c[0]-a[0]).abs());
    if det.abs() > bound { return det.signum() as i8 }
    let l = Expansion::diff(b[0],a[0]).mul(&Expansion::diff(c[1],a[1]));
    let r = Expansion::diff(b[1],a[1]).mul(&Expansion::diff(c[0],a[0]));
    l.sub(&r).sign()
}

/// Whether `d` is strictly inside the circle through the counter-clockwise `a`, `b`, `c`, exactly.
fn in_circle_exact(a: [f64;2],b: [f64;2],c: [f64;2],d: [f64;2]) -> bool {
    let e = |x: f64,y: f64| Expansion::diff(x,y);
    let (ax,ay,bx,by,cx,cy) = (e(a[0],d[0]),e(a[1],d[1]),e(b[0],d[0]),e(b[1],d[1]),e(c[0],d[0]),e(c[1],d[1]));
    let sq = |x: &Expansion,y: &Expansion| x.mul(x).add(&y.mul(y));
    let cr = |x1: &Expansion,y1: &Expansion,x2: &Expansion,y2: &Expansion| x1.mul(y2).sub(&x2.mul(y1));
    let det = sq(&ax,&ay).mul(&cr(&bx,&by,&cx,&cy)).sub(&sq(&bx,&by).mul(&cr(&ax,&ay,&cx,&cy))).add(&sq(&cx,&cy).mul(&cr(&ax,&ay,&bx,&by)));
    det.sign() > 0
}

/// Whether `d` is strictly inside the circle through the counter-clockwise `a`, `b`, `c`: a filtered
/// evaluation, exact where it is too near zero to decide.
fn in_circle(a: [f64;2],b: [f64;2],c: [f64;2],d: [f64;2]) -> bool {
    let (ax,ay,bx,by,cx,cy) = (a[0]-d[0],a[1]-d[1],b[0]-d[0],b[1]-d[1],c[0]-d[0],c[1]-d[1]);
    let det = (ax*ax+ay*ay)*(bx*cy-cx*by)-(bx*bx+by*by)*(ax*cy-cx*ay)+(cx*cx+cy*cy)*(ax*by-bx*ay);
    let scale = (ax*ax+ay*ay)*(bx.abs()*cy.abs()+cx.abs()*by.abs())+(bx*bx+by*by)*(ax.abs()*cy.abs()+cx.abs()*ay.abs())
        +(cx*cx+cy*cy)*(ax.abs()*by.abs()+bx.abs()*ay.abs());
    if det.abs() > 1e-12*scale { det > 0. } else { in_circle_exact(a,b,c,d) }
}

/// An edge's parameters, refined until each chord's middle is within `bar` of the curve and no
/// chord turns more than `angular` (a closed edge in at least three pieces).
fn edge_params(b: &Brep,e: usize,bar: f64,angular: f64) -> Vec<f64> {
    let edge = &b.edges()[e];
    let EdgeCurve::Curve(c) = &edge.curve else { return vec![edge.t[0],edge.t[1]] };
    let mut out = vec![edge.t[0]];
    // the first pieces: a closed edge in three; a family's rail at its pieces' joints (one inflection
    // at most between them, which the quarter points below see though a midpoint test is blind to
    // it); a rail screwed about an axis a quarter turn at most a piece: a whole number of turns puts
    // its ends, middle and quarter points in one line along the axis, their tangents alike, and a
    // coil's rail read so was one chord (#243 L6). A B-spline is not cut at its knots, but each
    // chord is held at every mark it spans (`strays`, `Curve::marks`): a fitted curve's hundreds of
    // spans, or a trace's points, are sampled as finely as it bends, not one piece a span at least
    let mut cuts = vec![edge.t[0]];
    let near = 1e-6*(edge.t[1]-edge.t[0]);
    let marks = c.marks(edge.t);
    if c.defined::<super::family::Rail>().is_some() {
        // (a knot is a cut only a bar or more along from the last one and from the end: a fit's
        // knots crowd where it bends, and a cut at each fans slivers there)
        let end = c.point(edge.t[1]);
        for k in c.breaks(edge.t).into_iter().filter(|&k| k-edge.t[0] > near && edge.t[1]-k > near) {
            let p = c.point(k);
            if distance(p,c.point(*cuts.last().unwrap())) >= bar && distance(p,end) >= bar { cuts.push(k); }
        }
    }
    cuts.push(edge.t[1]);
    // (cut in several pieces regardless, a short span fans slivers from the face's nearest point)
    // a blend's curve, by the quarter turns its carry takes over the span
    let carried = if let Some(i) = c.defined::<crate::blend::Iso>() { Some(&i.blend.carry) }
        else { c.defined::<crate::blend::SheetCut>().map(|s| &s.blend.carry) };
    let each = |a: f64,z: f64| match (carried,c) {
        (Some(super::geom::Carry::Screw {angle,..}),_) => ((angle*(z-a)).abs()/std::f64::consts::FRAC_PI_2).ceil().min(1e4).max(1.) as usize,
        (Some(super::geom::Carry::Line {..}),_) | (None,super::geom::Curve::BSpline(_)) => 1,
        _ => if edge.closed() { 3 } else { 1 },
    };
    let mut stack: Vec<(f64,f64,u32)> = cuts.windows(2).flat_map(|w| { let n = each(w[0],w[1]); (0..n).map(move |k| {
        let h = (w[1]-w[0])/n as f64;
        (w[0]+h*k as f64,w[0]+h*(k+1) as f64,0)
    }) }).collect();
    stack.reverse();
    while let Some((a,z,depth)) = stack.pop() {
        let (pa,pz) = (c.point(a),c.point(z));
        let m = (a+z)/2.;
        let pm = c.point(m);
        let chord = sub(pz,pa);
        let l2 = dot(chord,chord);
        let s = if l2 > 0. { (dot(sub(pm,pa),chord)/l2).clamp(0.,1.) } else { 0. };
        let off = distance(pm,add(pa,scale(chord,s)));
        let (ta,tz) = (c.tangent(a),c.tangent(z));
        let turn = (dot(ta,tz)/(norm(ta)*norm(tz)).max(1e-300)).clamp(-1.,1.).dacos();
        // and the quarter points, which a stretch centred on an inflection cannot hide, and every
        // mark it spans, which no wave the curve has hides between
        let spanned = &marks[marks.partition_point(|m| m.0 <= a)..marks.partition_point(|m| m.0 < z)];
        let strays = || [0.25,0.75].iter().map(|&f| c.point(a+(z-a)*f)).chain(spanned.iter().map(|m| m.1)).any(|q| {
            let s = if l2 > 0. { (dot(sub(q,pa),chord)/l2).clamp(0.,1.) } else { 0. };
            distance(q,add(pa,scale(chord,s))) > bar
        });
        // (a traced or fitted curve's chord no longer than the bar turns as it likes: a tight bend of
        // an intersection near tangency, cut by its turning, fans slivers from the face's nearest
        // point; a circle's or an ellipse's tight bend is a small feature, and keeps its turns)
        let conic = matches!(c,super::geom::Curve::Circle(..) | super::geom::Curve::Ellipse(..));
        if depth < 40 && (off > bar || turn > angular && (conic || l2 > bar*bar) || strays()) { stack.push((m,z,depth+1)); stack.push((a,m,depth+1)); }
        else { out.push(z); }
    }
    out
}

const NONE: u32 = u32::MAX;

/// A triangulation of points in the plane, each triangle counter-clockwise with its three
/// neighbours (`nbr[t][k]` across the side from corner `k` to corner `k + 1`), some sides held (a
/// face's boundary), every point found by walking from the last triangle reached, so that each
/// insertion costs the neighbourhood it changes rather than the whole triangulation.
struct Tri2 {
    pts: Vec<[f64;2]>,
    tris: Vec<[u32;3]>,
    nbr: Vec<[u32;3]>,
    /// One triangle about each point.
    about: Vec<u32>,
    held: std::collections::BTreeSet<(u32,u32)>,
    last: usize,
    /// Triangles written since the refinement last looked (theirs to measure again).
    dirty: Vec<bool>,
}

impl Tri2 {
    fn held(&self,a: u32,b: u32) -> bool { self.held.contains(&(a.min(b),a.max(b))) }
    fn p(&self,v: u32) -> [f64;2] { self.pts[v as usize] }
    /// The side of `t` from `a` to `b`.
    fn side(&self,t: usize,a: u32,b: u32) -> Option<usize> { (0..3).find(|&k| self.tris[t][k] == a && self.tris[t][(k+1)%3] == b) }
    /// Writes triangle `t` and points its corners at it.
    fn write(&mut self,t: usize,tri: [u32;3],nbr: [u32;3]) {
        if t == self.tris.len() { self.tris.push(tri); self.nbr.push(nbr); self.dirty.push(true); }
        else { self.tris[t] = tri; self.nbr[t] = nbr; self.dirty[t] = true; }
        for v in tri { self.about[v as usize] = t as u32; }
    }
    /// Points `u`'s side from `b` to `a` at `t` (the far side of `t`'s side from `a` to `b`).
    fn link(&mut self,u: u32,a: u32,b: u32,t: usize) {
        if u == NONE { return }
        let k = self.side(u as usize,b,a).expect("a neighbour shares the side");
        self.nbr[u as usize][k] = t as u32;
    }
    /// The triangle holding `p` (on its sides included), walked to from the last one reached.
    fn locate(&mut self,p: [f64;2]) -> Result<usize,KernelError> {
        let mut t = self.last.min(self.tris.len()-1);
        for step in 0..=self.tris.len() {
            let mut next = None;
            for j in 0..3 {
                // the sides in turn from a changing one, so a walk cannot circle
                let k = (j+step)%3;
                let (a,b) = (self.tris[t][k],self.tris[t][(k+1)%3]);
                if orient(self.p(a),self.p(b),p) < 0 { next = Some(self.nbr[t][k]); break }
            }
            match next {
                None => { self.last = t; return Ok(t) }
                Some(NONE) => return Err(KernelError::failed("a point lies outside its face's triangulation")),
                Some(u) => t = u as usize,
            }
        }
        // a walk that did not arrive: look at every triangle
        (0..self.tris.len()).find(|&t| { let [a,b,c] = self.tris[t].map(|v| self.p(v));
            orient(a,b,p) >= 0 && orient(b,c,p) >= 0 && orient(c,a,p) >= 0 }).ok_or_else(|| KernelError::failed("a point lies outside its face's triangulation"))
    }
    /// Point `v` into the Delaunay triangulation (Bowyer–Watson): every triangle whose circle holds
    /// it, a connected cavity about the one it lies in, replaced by the fan from it to the cavity's
    /// boundary.
    fn insert(&mut self,v: u32,mark: &mut Vec<u32>,stamp: u32) -> Result<(),KernelError> {
        let p = self.p(v);
        let t0 = self.locate(p)?;
        let in_circle_of = |s: &Tri2,t: usize| { let [a,b,c] = s.tris[t].map(|x| s.p(x)); in_circle(a,b,c,p) };
        if !in_circle_of(self,t0) {
            // on a corner of the triangle it lies in: split it, as the triangle about a pole holds
            self.split(t0,v);
            return Ok(())
        }
        mark.resize(self.tris.len(),0);
        let mut cavity = vec![t0];
        mark[t0] = stamp;
        let mut i = 0;
        while i < cavity.len() {
            let t = cavity[i];
            i += 1;
            for k in 0..3 {
                let u = self.nbr[t][k];
                if u != NONE && mark[u as usize] != stamp && in_circle_of(self,u as usize) { mark[u as usize] = stamp; cavity.push(u as usize); }
            }
        }
        let mut rim = Vec::new();
        for &t in &cavity { for k in 0..3 {
            let u = self.nbr[t][k];
            if u == NONE || mark[u as usize] != stamp {
                let (a,b) = (self.tris[t][k],self.tris[t][(k+1)%3]);
                if orient(self.p(a),self.p(b),p) <= 0 { return Err(KernelError::failed("a cavity is not star-shaped about its point")) }
                rim.push((a,b,u));
            }
        } }
        // the cavity's slots, then new ones; the fan's triangles each (a, b, v), linked round
        // a disc of k triangles has k + 2 sides round it
        if rim.len() != cavity.len()+2 { return Err(KernelError::failed("a cavity is not a disc")) }
        let mut slots = cavity;
        slots.extend([self.tris.len(),self.tris.len()+1]);
        for (&(a,b,u),&t) in rim.iter().zip(&slots) {
            self.write(t,[a,b,v],[u,NONE,NONE]);
            self.link(u,a,b,t);
        }
        // each side's next round the rim (the first starting where it ends) and the one before it
        // (the first ending where it starts): looked up in the rim's sides sorted by their ends
        // where the rim is long — a strip's corners put in along it leave cavities of thousands of
        // triangles, and looked for side by side, a forty-turn coil's face took twenty seconds
        let first = |by: &[(u32,usize)],x: u32| { let k = by.partition_point(|e| e.0 < x); (k < by.len() && by[k].0 == x).then(|| by[k].1) };
        let long = rim.len() > 16;
        let sorted = |end: fn(&(u32,u32,u32)) -> u32| -> Vec<(u32,usize)> {
            if !long { return Vec::new() }
            let mut by: Vec<(u32,usize)> = rim.iter().enumerate().map(|(i,r)| (end(r),i)).collect();
            by.sort_unstable();
            by
        };
        let (starts,ends) = (sorted(|r| r.0),sorted(|r| r.1));
        for (i,&(a,b,_)) in rim.iter().enumerate() {
            let (after,before) = if long { (first(&starts,b),first(&ends,a)) }
                else { (rim.iter().position(|r| r.0 == b),rim.iter().position(|r| r.1 == a)) };
            self.nbr[slots[i]][1] = slots[after.unwrap()] as u32;
            self.nbr[slots[i]][2] = slots[before.unwrap()] as u32;
        }
        self.last = slots[0];
        Ok(())
    }
    /// Point `v` inside (or on a side of) triangle `t`, the triangle split three ways.
    fn split(&mut self,t: usize,v: u32) -> [usize;3] {
        let [a,b,c] = self.tris[t];
        let [nab,nbc,nca] = self.nbr[t];
        let (t1,t2) = (self.tris.len(),self.tris.len()+1);
        self.write(t1,[b,c,v],[nbc,t2 as u32,t as u32]);
        self.write(t2,[c,a,v],[nca,t as u32,t1 as u32]);
        self.write(t,[a,b,v],[nab,t1 as u32,t2 as u32]);
        self.link(nbc,b,c,t1);
        self.link(nca,c,a,t2);
        [t,t1,t2]
    }
    /// Flips side `k` of `t` — (a, b), with c opposite and d beyond — to (c, d), where the
    /// quadrilateral is convex; the two triangles then (c, a, d) and (d, b, c), in the same slots.
    fn flip(&mut self,t: usize,k: usize) -> Option<usize> {
        let u = self.nbr[t][k];
        if u == NONE { return None }
        let u = u as usize;
        let (a,b,c) = (self.tris[t][k],self.tris[t][(k+1)%3],self.tris[t][(k+2)%3]);
        let j = self.side(u,b,a)?;
        let d = self.tris[u][(j+2)%3];
        if orient(self.p(c),self.p(a),self.p(d)) <= 0 || orient(self.p(d),self.p(b),self.p(c)) <= 0 { return None }
        let (nbc,nca) = (self.nbr[t][(k+1)%3],self.nbr[t][(k+2)%3]);
        let (nad,ndb) = (self.nbr[u][(j+1)%3],self.nbr[u][(j+2)%3]);
        self.write(t,[c,a,d],[nca,nad,u as u32]);
        self.write(u,[d,b,c],[ndb,nbc,t as u32]);
        self.link(nad,a,d,t);
        self.link(nbc,b,c,u);
        Some(u)
    }
    /// Lawson's flips about a point just put in: each side opposite it that a held side is not and
    /// whose far corner lies in its circle, flipped, and the two sides that then face it looked at.
    fn legalize(&mut self,v: u32,start: &[usize]) {
        let mut stack: Vec<usize> = start.to_vec();
        let mut flips = 0usize;
        while let Some(t) = stack.pop() {
            let Some(i) = (0..3).find(|&i| self.tris[t][i] == v) else { continue };
            // the side opposite v
            let k = (i+1)%3;
            let (a,b) = (self.tris[t][k],self.tris[t][(k+1)%3]);
            let u = self.nbr[t][k];
            if u == NONE || self.held(a,b) { continue }
            let Some(j) = self.side(u as usize,b,a) else { continue };
            let d = self.tris[u as usize][(j+2)%3];
            if !in_circle(self.p(a),self.p(b),self.p(v),self.p(d)) { continue }
            if let Some(u) = self.flip(t,k) { stack.push(t); stack.push(u); flips += 1; }
            if flips > 10_000_000 { break }
        }
    }
    /// The triangles about `v`, in turn. About a point of the hull (a corner of the enclosing
    /// triangle) the turn stops at the hull each way, so it is walked both ways round: from one
    /// way only, a thin face's boundary crossing a side to such a corner finds no triangle to flip.
    fn fan(&self,v: u32) -> Vec<usize> {
        let first = self.about[v as usize] as usize;
        let at = |t: usize| (0..3).find(|&i| self.tris[t][i] == v).unwrap();
        let mut out = vec![first];
        let mut t = first;
        loop {
            let u = self.nbr[t][(at(t)+2)%3];
            if u as usize == first || out.len() > self.tris.len() { return out }
            if u == NONE { break }
            t = u as usize;
            out.push(t);
        }
        let mut back = Vec::new();
        let mut t = first;
        loop {
            let u = self.nbr[t][at(t)];
            if u == NONE || back.len() > self.tris.len() { break }
            t = u as usize;
            back.push(t);
        }
        back.reverse();
        back.extend(out);
        back
    }
    /// Whether the side from `a` to `b` (either way) is in the triangulation.
    fn has(&self,a: u32,b: u32) -> bool { self.fan(a).iter().any(|&t| self.tris[t].contains(&b)) }
    /// Side (a, b) recovered (Sloan): the sides crossing it, walked along it from `a`, each flipped
    /// once its quadrilateral is convex, its new diagonal looked at again while it still crosses.
    fn recover(&mut self,a: u32,b: u32) -> Result<(),KernelError> {
        if self.has(a,b) { return Ok(()) }
        let (pa,pb) = (self.p(a),self.p(b));
        let crosses = |s: &Tri2,u: u32,w: u32| u != a && u != b && w != a && w != b
            && orient(pa,pb,s.p(u))*orient(pa,pb,s.p(w)) < 0 && orient(s.p(u),s.p(w),pa)*orient(s.p(u),s.p(w),pb) < 0;
        // the first side crossed: the side opposite `a` in the triangle about it that `ab` leaves by
        let mut queue: std::collections::VecDeque<(u32,u32)> = std::collections::VecDeque::new();
        let mut t = None;
        for f in self.fan(a) {
            let i = (0..3).find(|&i| self.tris[f][i] == a).unwrap();
            let (u,w) = (self.tris[f][(i+1)%3],self.tris[f][(i+2)%3]);
            if crosses(self,u,w) { t = Some((f,(i+1)%3)); break }
        }
        let Some((mut f,mut k)) = t else { return Err(KernelError::failed("a face's boundary passes through one of its points")) };
        loop {
            let (u,w) = (self.tris[f][k],self.tris[f][(k+1)%3]);
            queue.push_back((u,w));
            let g = self.nbr[f][k];
            if g == NONE { return Err(KernelError::failed("a face's boundary leaves its triangulation")) }
            let g = g as usize;
            let j = self.side(g,w,u).ok_or_else(|| KernelError::failed("a broken neighbour"))?;
            let x = self.tris[g][(j+2)%3];
            if x == b { break }
            // on: the side of g that ab leaves by
            let (s1,s2) = ((j+1)%3,(j+2)%3);
            k = if crosses(self,self.tris[g][s1],self.tris[g][(s1+1)%3]) { s1 } else if crosses(self,self.tris[g][s2],self.tris[g][(s2+1)%3]) { s2 }
                else { return Err(KernelError::failed("a face's boundary passes through one of its points")) };
            f = g;
        }
        let mut guard = 0usize;
        while let Some((u,w)) = queue.pop_front() {
            guard += 1;
            if guard > 1_000_000 { return Err(KernelError::failed("a face's boundary could not be recovered in its triangulation")) }
            let Some(t) = self.fan(u).into_iter().find(|&t| self.side(t,u,w).is_some()) else { continue };
            let k = self.side(t,u,w).unwrap();
            match self.flip(t,k) {
                Some(_) => {
                    // the new diagonal: c (opposite in t) to d
                    let (c,d) = (self.tris[t][0],self.tris[t][2]);
                    if crosses(self,c,d) { queue.push_back((c,d)); }
                }
                None => queue.push_back((u,w)),
            }
        }
        if self.has(a,b) { Ok(()) } else { Err(KernelError::failed("a face's boundary could not be recovered in its triangulation")) }
    }
}

/// The constrained Delaunay triangulation of a face's loops: every corner inserted (Bowyer–Watson,
/// in a triangle about them all), every side of every loop recovered by flipping the sides that
/// cross it, and the triangles inside the loops marked — those left of a loop's side as it runs
/// (the outer loop counter-clockwise, its holes clockwise), and all they reach without crossing one.
fn cdt(pts: &[[f64;2]],loops: &[Vec<usize>]) -> Result<(Tri2,Vec<bool>),KernelError> {
    let n = pts.len();
    let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
    for p in pts { for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); } }
    let size = (hi[0]-lo[0]).max(hi[1]-lo[1]).max(1e-300);
    let mid = [(lo[0]+hi[0])/2.,(lo[1]+hi[1])/2.];
    let mut all = pts.to_vec();
    all.push([mid[0]-20.*size,mid[1]-20.*size]);
    all.push([mid[0]+20.*size,mid[1]-20.*size]);
    all.push([mid[0],mid[1]+20.*size]);
    let (s0,s1,s2) = (n as u32,n as u32+1,n as u32+2);
    let mut t = Tri2 {about:vec![0;all.len()],pts:all,tris:vec![[s0,s1,s2]],nbr:vec![[NONE;3]],
        held:std::collections::BTreeSet::new(),last:0,dirty:vec![true]};
    let mut mark = Vec::new();
    for i in 0..n { t.insert(i as u32,&mut mark,i as u32+1)?; }
    for l in loops { for k in 0..l.len() {
        let (a,b) = (l[k] as u32,l[(k+1)%l.len()] as u32);
        if a == b { continue }
        t.recover(a,b)?;
        t.held.insert((a.min(b),a.max(b)));
    } }
    // inside: left of each loop side as it runs, and what that reaches across sides not held
    let mut inside = vec![false;t.tris.len()];
    let mut stack = Vec::new();
    for l in loops { for k in 0..l.len() {
        let (a,b) = (l[k] as u32,l[(k+1)%l.len()] as u32);
        if a == b { continue }
        if let Some(f) = t.fan(a).into_iter().find(|&f| t.side(f,a,b).is_some()) { if !inside[f] { inside[f] = true; stack.push(f); } }
    } }
    while let Some(f) = stack.pop() {
        for k in 0..3 {
            let (a,b,u) = (t.tris[f][k],t.tris[f][(k+1)%3],t.nbr[f][k]);
            if u == NONE || t.held(a,b) || inside[u as usize] { continue }
            inside[u as usize] = true;
            stack.push(u as usize);
        }
    }
    if (0..t.tris.len()).any(|f| inside[f] && t.tris[f].iter().any(|&v| v >= s0)) {
        return Err(KernelError::failed("a face's loops do not close its triangulation"))
    }
    Ok((t,inside))
}

/// Point `p` into triangle `t` of a face's triangulation, made Delaunay about it again; the new
/// triangles inside the face, their sag yet to be measured.
fn put(t2: &mut Tri2,inside: &mut Vec<bool>,sag: &mut Vec<f64>,t: usize,p: [f64;2]) {
    t2.pts.push(p);
    t2.about.push(t as u32);
    let v = (t2.pts.len()-1) as u32;
    let parts = t2.split(t,v);
    inside.resize(t2.tris.len(),true);
    sag.resize(t2.tris.len(),0.);
    t2.legalize(v,&parts);
}

/// Whether triangle `t` is thin in the scaled parameters: its height over its longest side under a
/// fifth of that side.
fn sliver(t2: &Tri2,t: [u32;3]) -> bool {
    let q = t.map(|v| t2.pts[v as usize]);
    let area2 = ((q[1][0]-q[0][0])*(q[2][1]-q[0][1])-(q[1][1]-q[0][1])*(q[2][0]-q[0][0])).abs();
    let longest = (0..3).map(|k| { let (a,b) = (q[k],q[(k+1)%3]); (b[0]-a[0]).dhypot(b[1]-a[1]) }).fold(0.,f64::max);
    area2 < 0.2*longest*longest
}

/// The distance from `p` to the plane of the triangle `a`, `b`, `c` — or, where the triangle has
/// no plane (its corners in a line, or two of them one point: a triangle across a seam, its corners
/// the seam's samples either side of it), to the nearest of its sides. Never 0 for a triangle that
/// spans nothing, so the surface off it is refined, not left a strip of no area that is dropped.
fn off_at(p: V,a: V,b: V,c: V) -> f64 {
    let n = cross(sub(b,a),sub(c,a));
    let l = norm(n);
    let longest = distance(a,b).max(distance(b,c)).max(distance(c,a));
    if !(l > 1e-12*longest*longest) {
        use crate::util::space::segment_distance;
        return segment_distance(p,a,b).min(segment_distance(p,b,c)).min(segment_distance(p,c,a))
    }
    dot(sub(p,a),n).abs()/l
}

/// The most the quadratic that is nothing at a triangle's corners, and at the middles of its sides
/// (from each corner to the next) what the surface at `m` stands off its plane, comes to at a
/// stationary point inside it; 0 where it has none there, and its most is on a side.
fn bowed(a: V,b: V,c: V,m: [V;3]) -> f64 {
    let n = cross(sub(b,a),sub(c,a));
    let l = norm(n);
    if !(l > 0.) { return 0. }
    let [p,q,r] = m.map(|x| dot(sub(x,a),n)/l);
    // the point's barycentric coordinates, to one factor: inside where they agree in sign
    let at = [q*(r+p-q),r*(p+q-r),p*(q+r-p)];
    if !(at.iter().all(|&x| x > 0.) || at.iter().all(|&x| x < 0.)) { return 0. }
    (4.*p*q*r/(2.*(p*q+q*r+r*p)-p*p-q*q-r*r)).abs()
}

/// The mesh of the whole boundary within `bar` (a length) and `angular` (radians an edge's chords
/// may turn), and the greatest sag measured.
/// Where face `fi`'s loops, as their edges are sampled (`samples`: each edge's parameters first),
/// are no simple polygons in the face's parameters: for each pair of chords that meet anywhere but
/// at the corner they share — that cross, that touch, or that lie along one another from that
/// corner — each one's edge and the parameter at its middle. Two chords between the same two
/// corners are such a pair: they bound nothing (a circle's segment thinner than its arc's chord
/// sags, the arc one chord, the very chord its line is).
fn crossings(b: &Brep,fi: usize,samples: &[(Vec<f64>,Vec<u32>)],weld: f64) -> Vec<(usize,f64)> {
    let f = &b.faces()[fi];
    // every chord: its ends in the face's parameters and their points' ids, its edge and
    // parameters, its loop and place
    struct Chord { uv: [Uv;2],id: [u32;2],e: usize,t: [f64;2],l: usize,place: usize }
    let mut chords: Vec<Chord> = Vec::new();
    // each end where the triangulation puts its corner: a point's id read at one place (within the
    // weld) is one corner, at the place first read — so two edges' chords between the same two
    // corners are the one chord they are there, not two a rounding apart (and so, by a box test,
    // apart); `weld` is `mesh_with`'s, the boundary's size read once for every face
    let gap = |a: Uv,c: Uv| (a[0]-c[0]).dhypot(a[1]-c[1]);
    let mut corners: std::collections::BTreeMap<u32,Vec<Uv>> = std::collections::BTreeMap::new();
    let mut corner = |id: u32,uv: Uv| -> Uv {
        let here = corners.entry(id).or_default();
        if let Some(&q) = here.iter().find(|&&q| gap(q,uv) <= weld) { return q }
        here.push(uv);
        uv
    };
    let mut sizes = Vec::new();
    for (li,l) in f.loops.iter().enumerate() {
        let first = chords.len();
        // where each use starts in the face's parameters: the corner a use arriving there ends at,
        // as the face's mesh lays it (its last sample left for the next use's first), so that two
        // uses whose ends at a vertex stand apart — a file's vertex gathering points its tolerance
        // apart, CADGenBench 248's crescent between two arcs, each one chord, 3e-3 mm apart at
        // one end — are read as the polygon the mesh is given: there, two chords between the same
        // two corners
        let starts: Vec<Uv> = l.iter().map(|c| {
            let (e,ts) = (&b.edges()[c.edge.index()],&samples[c.edge.index()].0);
            c.pcurve.at(if c.reversed { ts[ts.len()-1] } else { ts[0] },e,&f.surface,b.vertices())
        }).collect();
        for (j,c) in l.iter().enumerate() {
            let e = c.edge.index();
            if matches!(b.edges()[e].curve,EdgeCurve::Degenerate) { continue }
            let (ts,ids) = &samples[e];
            let at = |t: f64| c.pcurve.at(t,&b.edges()[e],&f.surface,b.vertices());
            let mut pairs: Vec<usize> = (1..ts.len()).collect();
            if c.reversed { pairs.reverse(); }
            // (the sample the use ends at: its last, or its first walked against)
            let end = if c.reversed { 0 } else { ts.len()-1 };
            let read = |k: usize| if k == end { starts[(j+1)%l.len()] } else { at(ts[k]) };
            for k in pairs {
                let place = chords.len()-first;
                let uv = [corner(ids[k-1],read(k-1)),corner(ids[k],read(k))];
                chords.push(Chord {uv,id:[ids[k-1],ids[k]],e,t:[ts[k-1],ts[k]],l:li,place});
            }
        }
        sizes.push(chords.len()-first);
    }
    // by their least u, each against those whose u reach overlaps it
    let lo = |c: &Chord| c.uv[0][0].min(c.uv[1][0]);
    let hi = |c: &Chord| c.uv[0][0].max(c.uv[1][0]);
    let mut order: Vec<usize> = (0..chords.len()).collect();
    order.sort_by(|&i,&j| lo(&chords[i]).total_cmp(&lo(&chords[j])));
    // whether `c` lies on the segment `a`–`b`, which it is in line with
    let within = |a: Uv,b: Uv,c: Uv| a[0].min(b[0]) <= c[0] && c[0] <= a[0].max(b[0]) && a[1].min(b[1]) <= c[1] && c[1] <= a[1].max(b[1]);
    let mut out = Vec::new();
    for (k,&i) in order.iter().enumerate() {
        for &j in &order[k+1..] {
            if lo(&chords[j]) > hi(&chords[i]) { break }
            let (a,c) = (&chords[i],&chords[j]);
            // an edge the face uses twice, once each side (a seam; on a plane, a slit the face lies
            // either side of), is one chord each way at each of its places: no fault
            if a.e == c.e && a.t == c.t { continue }
            let ([p,q],[r,t]) = (a.uv,c.uv);
            if (p[1].max(q[1]) < r[1].min(t[1])) || (r[1].max(t[1]) < p[1].min(q[1])) { continue }
            let n = sizes[a.l];
            let d = a.place.abs_diff(c.place);
            let neighbours = a.l == c.l && (d <= 1 || d == n-1);
            // the ends of two chords that are one corner: one id at one place (a vertex two loops pass
            // through, #597; one vertex either side of a seam is two places), and, for neighbours along a
            // loop with no such end, the ends nearest each other wherever they stand
            let ends = [(0,0),(0,1),(1,0),(1,1)];
            let one = |&(x,y): &(usize,usize)| a.id[x] == c.id[y] && a.uv[x] == c.uv[y];
            let mut shared = ends.iter().filter(|e| one(e));
            let corner = shared.next().copied().or_else(|| neighbours.then(|| *ends.iter()
                .min_by(|&&(x,y),&&(u,w)| gap(a.uv[x],c.uv[y]).total_cmp(&gap(a.uv[u],c.uv[w]))).unwrap()));
            let meet = match (corner,shared.next()) {
                // two chords between the same two corners
                (Some(_),Some(_)) => true,
                // from their one corner, along one another
                (Some((x,y)),None) => {
                    let (s,u,w) = (a.uv[x],a.uv[1-x],c.uv[1-y]);
                    orient(s,u,w) == 0 && (u[0]-s[0])*(w[0]-s[0])+(u[1]-s[1])*(w[1]-s[1]) > 0.
                }
                // anywhere: across, or one's end on the other
                (None,_) => {
                    let (o1,o2,o3,o4) = (orient(p,q,r),orient(p,q,t),orient(r,t,p),orient(r,t,q));
                    o1*o2 < 0 && o3*o4 < 0 || o1 == 0 && within(p,q,r) || o2 == 0 && within(p,q,t)
                        || o3 == 0 && within(r,t,p) || o4 == 0 && within(r,t,q)
                }
            };
            if meet { for c in [a,c] { out.push((c.e,0.5*(c.t[0]+c.t[1]))); } }
        }
    }
    out
}

/// How many times a mesh's faces are meshed again with the chords their turned triangles stand on
/// halved (`mesh_with`).
const TURNED_ROUNDS: usize = 6;

/// How much a straight parameter's scale is shrunk (`straight`).
const STRAIGHT: f64 = 1e-3;

/// The parameter a surface is straight along, where it is: a swept curve's, a cylinder's or a
/// cone's `v` (its rulings), and a sheet's of one linear span across.
fn straight(s: &super::geom::Surface) -> Option<usize> {
    use super::geom::Surface;
    match s {
        Surface::Extrusion(..) | Surface::Cylinder(..) | Surface::Cone(..) => Some(1),
        Surface::BSpline(_,n) if n.dv == 1 && n.poles[0].len() == 2 => Some(1),
        Surface::BSpline(_,n) if n.du == 1 && n.poles.len() == 2 => Some(0),
        _ => None,
    }
}

/// How many cells each way a face's box is read in, for its speeds and how it bends.
const GRID: usize = 9;
/// The least a face's facets are drawn out along its lesser curvature: ten times as long as across.
const LEAN: f64 = 0.1;
/// The size a face's first points are laid at, of the size at which a facet of three neighbours sags
/// by the whole bar: a facet over the bar is cut in three, so those a little larger than their cell's
/// middle asks, or beside the boundary, are to be within it still.
const SPACING: f64 = 0.85;
/// The nearest a first point is laid to a corner of the triangle it falls in, and to a held side, of
/// the distance between two of them: nearer, it only makes thin facets beside the boundary.
const CLEAR: [f64;2] = [0.6,0.35];
/// The speed, of the face's own, under which a cell of the chart lies at a pole: what is laid evenly
/// in the parameters is a thread of thin facets there, and the refinement is left to it.
const POLE: f64 = 0.3;
/// The speed at one corner of a facet, of another's, under which the chart collapses across it.
const COLLAPSED: f64 = 0.5;
/// The rounds of refinement a turn alone may ask points in. It can walk along a row of thin facets
/// beside a pole a point a round, and a facet past the bar is to have rounds left.
const TURNING: usize = 32;

/// **How a face bends over its box**: its second form `[S_uu·n, S_uv·n, S_vv·n]` in each cell, by the
/// differences of its rates between cells, and its speeds (the root of their mean squares).
struct Bends {of: [[[f64;3];GRID];GRID],speed: [f64;2]}

impl Bends {
    /// From the rates at the cells' middles, `step` apart.
    fn read(rates: &[[[V;2];GRID];GRID],step: [f64;2]) -> Bends {
        let (mut of,mut speed) = ([[[0.;3];GRID];GRID],[0.;2]);
        for i in 0..GRID { for j in 0..GRID {
            let [su,sv] = rates[i][j];
            speed[0] += dot(su,su); speed[1] += dot(sv,sv);
            let n = cross(su,sv);
            let l = norm(n);
            if !(l > 1e-6*norm(su)*norm(sv)) { continue }
            let span = |k: usize| (k.saturating_sub(1),(k+1).min(GRID-1));
            let ((i0,i1),(j0,j1)) = (span(i),span(j));
            let along = |a: V,b: V,h: f64| dot(sub(b,a),n)/(l*h);
            let (hu,hv) = (step[0]*(i1-i0) as f64,step[1]*(j1-j0) as f64);
            of[i][j] = [along(rates[i0][j][0],rates[i1][j][0],hu),
                0.5*(along(rates[i0][j][1],rates[i1][j][1],hu)+along(rates[i][j0][0],rates[i][j1][0],hv)),
                along(rates[i][j0][1],rates[i][j1][1],hv)];
        } }
        Bends {of,speed: speed.map(|x| (x/(GRID*GRID) as f64).sqrt())}
    }
    /// The parameters' scales `k` leaned so that a facet as long as it is wide in them sags alike
    /// both ways: the lesser bent one shrunk, a facet drawn out along it. A sag goes by the square of
    /// a length, so by the root of the curvatures' ratio; no less than `LEAN`, and not at all where
    /// they are near alike (a ball's, whose cells near its poles read otherwise by the chart alone).
    fn leaned(&self,[ku,kv]: [f64;2]) -> (f64,f64) {
        let [su,sv] = self.speed;
        let (mut p,mut q) = (0.,0.);
        for [a,b,c] in self.of.iter().flatten() {
            // the diagonal of the form's size, `√(A²)`: what bends one way and the other does not
            // cancel in it
            let (a,b,c) = (a/(su*su),b/(su*sv),c/(sv*sv));
            let det = (a*c-b*b).abs();
            let t = (a*a+2.*b*b+c*c+2.*det).sqrt();
            if t > 0. { p += (a*a+b*b+det)/t; q += (c*c+b*b+det)/t; }
        }
        if !(p.max(q) > 0. && p.max(q).is_finite()) { return (ku,kv) }
        let k = (p.min(q)/p.max(q)).sqrt().max(LEAN);
        if k > 0.8 { (ku,kv) } else if p < q { (ku*k,kv) } else { (ku,kv*k) }
    }
}

/// `|κ₁| + |κ₂|` at `uv` in the parameters scaled by `k`, by differences of the rates over `h`: a
/// facet whose corners are a circle of radius `R` in them sags `R²/4` of it where the two are alike.
/// 0 where the chart has no normal.
fn bent(s: &super::geom::Surface,uv: Uv,h: [f64;2],[ku,kv]: [f64;2]) -> f64 {
    let (_,su,sv) = s.d1(uv);
    let n = cross(su,sv);
    let l = norm(n);
    if !(l > 1e-6*norm(su)*norm(sv)) { return 0. }
    let (_,uu,uv1) = s.d1([uv[0]+h[0],uv[1]]);
    let (_,vu,vv) = s.d1([uv[0],uv[1]+h[1]]);
    let along = |a: V,b: V,h: f64| dot(sub(b,a),n)/(l*h);
    let (a,b,c) = (along(su,uu,h[0])/(ku*ku),0.5*(along(sv,uv1,h[0])+along(su,vu,h[1]))/(ku*kv),along(sv,vv,h[1])/(kv*kv));
    (a*a+2.*b*b+c*c+2.*(a*c-b*b).abs()).sqrt()
}

/// **A face's first points, before any is measured**: cell by cell of its box, a lattice of
/// equilateral triangles in the scaled parameters of the size its bar allows there, wherever a
/// triangle is larger than that. The refinement puts a point in the middle of a triangle past the
/// bar, which is three where one was: from the boundary's own triangles it stops anywhere from the
/// count the bar needs to three times it, and laid first it has little left to do.
fn lay(f: &super::topo::Face,bends: &Bends,rates: &[[[V;2];GRID];GRID],[lo,hi]: [Uv;2],bar: f64,k: [f64;2],
    t2: &mut Tri2,inside: &mut Vec<bool>,sag: &mut Vec<f64>) {
    let w: Uv = std::array::from_fn(|k| (hi[k]-lo[k])/GRID as f64);
    let square = |a: [f64;2],b: [f64;2]| (a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1]);
    for i in 0..GRID { for j in 0..GRID {
        if (0..2).any(|k| norm(rates[i][j][k]) < POLE*bends.speed[k]) { continue }
        let corner = [lo[0]+w[0]*i as f64,lo[1]+w[1]*j as f64];
        let middle = [corner[0]+0.5*w[0],corner[1]+0.5*w[1]];
        let r2 = SPACING*SPACING*4.*bar/bent(&f.surface,middle,w.map(|x| 0.05*x),k);
        let h = (3.*r2).sqrt();
        let row = h*0.75_f64.sqrt();
        let (x0,x1) = (corner[0]*k[0],(corner[0]+w[0])*k[0]);
        let (y0,y1) = (corner[1]*k[1],(corner[1]+w[1])*k[1]);
        // (flat there, or more points than any face is given)
        if !(h > 0. && h.is_finite()) || (x1-x0)*(y1-y0)/(h*row) > 4e5 { continue }
        // rows from the box's own corner, so that cells of one size carry one lattice on
        let (ox,oy) = (lo[0]*k[0]+0.5*h,lo[1]*k[1]+0.5*row);
        let mut m = ((y0-oy)/row).ceil();
        while oy+m*row < y1 {
            let y = oy+m*row;
            let ox = if m.rem_euclid(2.) == 0. { ox } else { ox+0.5*h };
            let mut n = ((x0-ox)/h).ceil();
            while ox+n*h < x1 && t2.pts.len() < 400_000 {
                let x = ox+n*h;
                n += 1.;
                let p = [if f.reversed { -x } else { x },y];
                let Ok(t) = t2.locate(p) else { continue };
                if !inside[t] { continue }
                let q = t2.tris[t].map(|v| t2.p(v));
                if q.iter().any(|&c| square(c,p) < CLEAR[0]*CLEAR[0]*h*h) { continue }
                // its triangle's circle, `R = abc/4A`
                let area2 = (q[1][0]-q[0][0])*(q[2][1]-q[0][1])-(q[1][1]-q[0][1])*(q[2][0]-q[0][0]);
                if !(square(q[0],q[1])*square(q[1],q[2])*square(q[2],q[0]) > 4.*area2*area2*r2) { continue }
                // strictly inside, as the refinement's points are, and clear of the boundary
                if (0..3).any(|k| {
                    let (a,b) = (q[k],q[(k+1)%3]);
                    let off = (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]);
                    orient(a,b,p) <= 0 || t2.held(t2.tris[t][k],t2.tris[t][(k+1)%3]) && off*off < CLEAR[1]*CLEAR[1]*h*h*square(a,b)
                }) { continue }
                put(t2,inside,sag,t,p);
            }
            m += 1.;
        }
    } }
}

pub fn mesh(b: &Brep,bar: f64,angular: f64) -> Result<Mesh,KernelError> { Ok(mesh_with(b,bar,angular,&|_| true,None)?.0) }

/// **Some of a B-rep's faces meshed**, those `kept` says, by index: `mesh`'s of each, to the same bar,
/// sampling no edge but theirs — what reads a solid finer where it is read closely, and nowhere else.
/// Its `of` is still the B-rep's own face index, and its boundary is open where a face was left out.
pub fn mesh_faces(b: &Brep,bar: f64,angular: f64,kept: &(dyn Fn(usize) -> bool + Sync)) -> Result<Mesh,KernelError> {
    Ok(mesh_with(b,bar,angular,kept,None)?.0)
}

/// One face meshed: its new points, its triangles (a new point's id marked), their corners'
/// parameters where asked, its greatest sag, its turned triangles, and the chords to halve.
#[derive(Default)]
struct Meshed { pts: Vec<V>,tris: Vec<[u32;3]>,uvs: Vec<[Uv;3]>,sag: f64,turned: usize,splits: Vec<(usize,f64)>,chords: Vec<Chord> }

/// A sector's far side sampled as its near side turned (`brep::pattern`): the turn from one copy to
/// the next, each far vertex's near partner, and each far edge's (and whether it runs the same way).
pub(crate) struct Turned<'a> { pub turn: Rigid,pub vertex: &'a [Option<u32>],pub edge: &'a [Option<(u32,bool)>] }

/// The mesh of the faces `kept` says, and — where `turned` gives a far side — for each point, the
/// near side's point it stands for (the next copy's), every far edge's samples being its near
/// partner's turned, so neighbouring copies of a sector's mesh share their seam points by index.
pub(crate) fn mesh_with(b: &Brep,bar: f64,angular: f64,kept: &(dyn Fn(usize) -> bool + Sync),turned: Option<&Turned>)
    -> Result<(Mesh,Vec<Option<u32>>),KernelError> { meshed(b,bar,angular,kept,turned,None) }

/// A triangle of a mesh as its face read it: its corners' parameters, and their points.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Facet { pub face: u32,pub uv: [Uv;3],pub at: [u32;3] }

/// A side of the polygon a face was triangulated in: the use it samples (its loop and its place in
/// it), the stretch of the edge's parameter it stands for, and its ends' parameters and points,
/// each `[0]` first along the edge.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Chord { pub face: u32,pub coedge: [usize;2],pub t: [f64;2],pub uv: [Uv;2],pub at: [u32;2] }

/// A mesh's triangles in their faces' parameters, in the mesh's order, those left out of it, two
/// of whose corners are one point, and the chords of every face's boundary.
#[derive(Default)]
pub(crate) struct Charts { pub of: Vec<[Uv;3]>,pub dropped: Vec<Facet>,pub chords: Vec<Chord> }

/// `mesh`'s, and what `facets` reads it by.
pub(crate) fn charted(b: &Brep,bar: f64,angular: f64) -> Result<(Mesh,Charts),KernelError> {
    let mut charts = Charts::default();
    let (m,_) = meshed(b,bar,angular,&|_| true,None,Some(&mut charts))?;
    Ok((m,charts))
}

fn meshed(b: &Brep,bar: f64,angular: f64,kept: &(dyn Fn(usize) -> bool + Sync),turned: Option<&Turned>,mut charts: Option<&mut Charts>)
    -> Result<(Mesh,Vec<Option<u32>>),KernelError> {
    let asked = charts.is_some();
    let mut m = Mesh::default();
    let mut alias: Vec<Option<u32>> = Vec::new();
    let vid: Vec<u32> = b.vertices().iter().map(|v| { m.pts.push(v.p); alias.push(None); (m.pts.len()-1) as u32 }).collect();
    let far_vertex = |v: usize| turned.and_then(|t| t.vertex[v]);
    for v in 0..b.vertices().len() { if let Some(w) = far_vertex(v) { alias[vid[v] as usize] = Some(vid[w as usize]); } }
    let far_edge = |e: usize| turned.and_then(|t| t.edge[e]);
    // the least a parameter's scale is taken to be, where a surface's derivative vanishes, and
    // the nearest two points of a face are apart: of the boundary's size, read once — it bounds
    // every face's surface over its loops, and read per face it cost a large file more than its
    // whole mesh (#993 stage 2)
    let least = 1e-9*(1.+b.size());
    // every edge's samples, once: parameters and point ids (a far edge's after the rest)
    // — of the edges a kept face uses: no other face's samples are read. (A pattern's are all
    // sampled: a far side's are read off its near partner's, whichever faces are kept)
    let mut samples: Vec<(Vec<f64>,Vec<u32>)> = vec![(Vec::new(),Vec::new());b.edges().len()];
    let mut used = vec![turned.is_some();b.edges().len()];
    for (_,f) in b.faces().iter().enumerate().filter(|(fi,_)| kept(*fi)) {
        for c in f.loops.iter().flatten() { used[c.edge.index()] = true; }
    }
    for e in (0..b.edges().len()).filter(|&e| used[e] && far_edge(e).is_none()) {
        let ts = edge_params(b,e,bar,angular);
        let edge = &b.edges()[e];
        let ids = ts.iter().enumerate().map(|(k,&t)| {
            if k == 0 { vid[edge.v[0].index()] }
            else if k == ts.len()-1 { vid[edge.v[1].index()] }
            else if matches!(edge.curve,EdgeCurve::Degenerate) { vid[edge.v[0].index()] }
            else { m.pts.push(edge.point(t,b.vertices())); alias.push(None); (m.pts.len()-1) as u32 }
        }).collect();
        samples[e] = (ts,ids);
    }
    if let Some(tn) = turned {
        for e in 0..b.edges().len() {
            let Some((near,same)) = far_edge(e) else { continue };
            let edge = &b.edges()[e];
            let EdgeCurve::Curve(curve) = &edge.curve else { return Err(KernelError::failed("a far side's degenerate edge")) };
            let (_,nids) = samples[near as usize].clone();
            let mut order: Vec<u32> = nids;
            if !same { order.reverse(); }
            let last = order.len()-1;
            let (mut ts,mut ids) = (Vec::with_capacity(order.len()),Vec::with_capacity(order.len()));
            for (k,&nid) in order.iter().enumerate() {
                let p = tn.turn.point(m.pts[nid as usize]);
                if k == 0 { ts.push(edge.t[0]); ids.push(vid[edge.v[0].index()]); continue }
                if k == last { ts.push(edge.t[1]); ids.push(vid[edge.v[1].index()]); continue }
                ts.push(curve.inverse(p).clamp(edge.t[0],edge.t[1]));
                m.pts.push(p);
                alias.push(Some(nid));
                ids.push((m.pts.len()-1) as u32);
            }
            if ts.windows(2).any(|w| !(w[1] > w[0])) { return Err(KernelError::failed("a far side's edge, sampled as its near partner turned, does not run along it")) }
            samples[e] = (ts,ids);
        }
    }
    // a face's loops, sampled, must not cross themselves: a face thinner than its edges' chords sag
    // (a crescent between two arcs) would close no triangulation. The stretches that cross are split,
    // each edge's samples shared by its faces, until none do (a far side's are its partner's, and a
    // patterned sector's faces are left as they are)
    if turned.is_none() {
        for _ in 0..16 {
            let found: Vec<(usize,f64)> = crate::util::par::indices(b.faces().len(),|fi| if kept(fi) { crossings(b,fi,&samples,least) } else { Vec::new() })
                .into_iter().flatten().collect();
            if found.is_empty() { break }
            for (e,t) in found {
                let (ts,ids) = &mut samples[e];
                let k = ts.partition_point(|&x| x < t);
                if k == 0 || k >= ts.len() || ts[k] == t { continue }
                m.pts.push(b.edges()[e].point(t,b.vertices())); alias.push(None);
                ts.insert(k,t); ids.insert(k,(m.pts.len()-1) as u32);
            }
        }
    }
    // points of a face nearer than this are one
    let weld = least;
    // each face side by side: its new points, its triangles (a new point's id marked `NEW`, its
    // place among them), its sag
    const NEW: u32 = 1<<31;
    // a face whose triangles beside an edge come out turned against it (a sheet folding along the
    // edge tighter than the edge's chord sags: a round rim screwed a short lead, against the wall its
    // side sweeps), or whose boundary's chord sags past the bar across the face, asks that edge's
    // chords there halved, and every face is meshed again, a few times at most
    let mut rounds = 0;
    let faces = loop {
    let faces = crate::util::par::indices(b.faces().len(),|fi| -> Result<Meshed,KernelError> {
        if !kept(fi) { return Ok(Meshed::default()) }
        let f = &b.faces()[fi];
        // the loops' corners: their places in the face's scaled, oriented parameters and their ids
        let mut pts: Vec<[f64;2]> = Vec::new();
        let mut uvs: Vec<Uv> = Vec::new();
        let mut ids: Vec<u32> = Vec::new();
        let mut loops: Vec<Vec<usize>> = Vec::new();
        let mut raw: Vec<Vec<(Uv,u32)>> = Vec::new();
        // each sample's place on the edges it is on: an edge's and its index along it
        let mut on_edges: std::collections::BTreeMap<u32,Vec<(usize,usize)>> = std::collections::BTreeMap::new();
        for l in &f.loops {
            let mut run = Vec::new();
            for c in l {
                let e = &b.edges()[c.edge.index()];
                let (ts,is) = &samples[c.edge.index()];
                let mut these: Vec<(Uv,u32)> = ts.iter().zip(is).map(|(&t,&i)| (c.pcurve.at(t,e,&f.surface,b.vertices()),i)).collect();
                for (k,&i) in is.iter().enumerate() { on_edges.entry(i).or_default().push((c.edge.index(),k)); }
                if c.reversed { these.reverse(); }
                run.extend_from_slice(&these[..these.len()-1]);
            }
            raw.push(run);
        }
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for p in raw.iter().flatten() { for k in 0..2 { lo[k] = lo[k].min(p.0[k]); hi[k] = hi[k].max(p.0[k]); } }
        // each parameter scaled by the surface's speed along it at the box's middle — unless the
        // chart nearly collapses there (a horn torus's pinch, where every `u` is one point), where
        // that speed would shrink the parameter to nothing everywhere else: then by its mean speed
        // over the face's box, so a stretch of the scaled parameters is about as long in space
        // wherever the face is read
        let mid = [(lo[0]+hi[0])/2.,(lo[1]+hi[1])/2.];
        let (_,su,sv) = f.surface.d1(mid);
        let (mut ku,mut kv) = (norm(su),norm(sv));
        // (a plane's and a cylinder's speeds are the same everywhere: no chart of theirs collapses)
        let mut rates = [[[[0.;3];2];GRID];GRID];
        if !matches!(f.surface,super::geom::Surface::Plane(_) | super::geom::Surface::Cylinder(..)) {
            let at = |k: usize,n: usize| lo[k]+(hi[k]-lo[k])*(n as f64+0.5)/GRID as f64;
            let (mut mu,mut mv) = (0.,0.);
            for i in 0..GRID { for j in 0..GRID {
                let (_,su,sv) = f.surface.d1([at(0,i),at(1,j)]);
                mu += norm(su); mv += norm(sv);
                rates[i][j] = [su,sv];
            } }
            let cells = (GRID*GRID) as f64;
            if ku < 0.25*mu/cells { ku = mu/cells; }
            if kv < 0.25*mv/cells { kv = mv/cells; }
        }
        let (ku,kv) = (ku.max(least),kv.max(least));
        // a surface straight along one parameter sags nothing along it: that parameter's scale
        // shrunk, the triangulation joins neighbouring rulings across the face's whole run of it,
        // where refining it as a plane would cut it as finely along the rulings as across them
        let (ku,kv) = match straight(&f.surface) { Some(0) => (ku*STRAIGHT,kv),Some(_) => (ku,kv*STRAIGHT),None => (ku,kv) };
        // and one that bends both ways is leaned to how much it bends each
        let bends = (straight(&f.surface).is_none() && !matches!(f.surface,super::geom::Surface::Plane(_)))
            .then(|| Bends::read(&rates,std::array::from_fn(|k| (hi[k]-lo[k])/GRID as f64)));
        let (ku,kv) = match &bends { Some(b) => b.leaned([ku,kv]),None => (ku,kv) };
        let place = |uv: Uv| [if f.reversed { -uv[0]*ku } else { uv[0]*ku },uv[1]*kv];
        // a vertex two loops (or one loop twice) pass through at one place — a hole touching the
        // outer loop, a boss tangent to the face's edge (#597) — is one corner: two corners at one
        // place leave the triangulation a triangle of no area across the boundary there. One vertex
        // at two places (either side of a seam) stays two
        let mut corners: std::collections::BTreeMap<u32,Vec<usize>> = std::collections::BTreeMap::new();
        for run in &raw {
            let mut l = Vec::new();
            for &(uv,i) in run {
                let q = place(uv);
                let here = |k: &usize| { let d = [pts[*k][0]-q[0],pts[*k][1]-q[1]]; d[0]*d[0]+d[1]*d[1] <= weld*weld };
                let same = corners.get(&i).and_then(|ks| ks.iter().copied().find(here));
                if let Some(k) = same { l.push(k); continue }
                pts.push(q);
                uvs.push(uv);
                ids.push(i);
                l.push(pts.len()-1);
                corners.entry(i).or_default().push(pts.len()-1);
            }
            loops.push(l);
        }
        let n = pts.len();
        let (mut t2,mut inside) = cdt(&pts,&loops).map_err(|e| {
            if crate::util::context::says(crate::util::context::Say::Mesh) {
                for (li,l) in loops.iter().enumerate() {
                    let area: f64 = (0..l.len()).map(|k| { let (p,q) = (pts[l[k]],pts[l[(k+1)%l.len()]]); p[0]*q[1]-q[0]*p[1] }).sum::<f64>()*0.5;
                    eprintln!("mesh: face {fi} loop {li}: {} points, area {area:e}",l.len());
                    if l.len() <= 40 { for &k in l { eprintln!("mesh:   {k} {:?} uv {:?} vertex {}",pts[k],uvs[k],ids[k]) } }
                }
                let segs: Vec<(usize,usize,usize)> = loops.iter().enumerate().flat_map(|(li,l)| (0..l.len()).map(move |k| (li,l[k],l[(k+1)%l.len()]))).collect();
                let cross = |a: [f64;2],b: [f64;2],c: [f64;2]| (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
                let mut found = 0;
                for i in 0..segs.len() { for j in i+1..segs.len() {
                    let ((_,a,b),(_,c,d)) = (segs[i],segs[j]);
                    if a == c || a == d || b == c || b == d { continue }
                    let (pa,pb,pc,pd) = (pts[a],pts[b],pts[c],pts[d]);
                    if cross(pa,pb,pc)*cross(pa,pb,pd) < 0. && cross(pc,pd,pa)*cross(pc,pd,pb) < 0. && found < 10 {
                        found += 1;
                        eprintln!("mesh: face {fi}: loop {} side {:?}-{:?} crosses loop {} side {:?}-{:?} (uv {:?} {:?})",segs[i].0,pa,pb,segs[j].0,pc,pd,uvs[a],uvs[c]);
                    }
                } }
                if found == 0 { eprintln!("mesh: face {fi}: no two sides cross") }
                for l in &f.loops { for c in l {
                    let e = &b.edges()[c.edge.index()];
                    eprintln!("mesh:   edge {} ({}) reversed {} vertices {:?} over {:?}",c.edge,match &e.curve { super::topo::EdgeCurve::Curve(c) => c.kind(),_ => "degenerate" },c.reversed,e.v,e.t);
                } }
            }
            e.saying(|e| format!("face {fi} ({}): {e}",f.surface.kind()))
        })?;
        // refine where the surface stands off a triangle by more than the bar: its middle put in and
        // the triangulation made Delaunay about it again, looking only at triangles since written
        let unplace = |p: [f64;2]| [if f.reversed { -p[0]/ku } else { p[0]/ku },p[1]/kv];
        let curved = !matches!(f.surface,super::geom::Surface::Plane(_));
        let mut sag = vec![0_f64;t2.tris.len()];
        // points put in for turning alone, at most twice the triangles the loops made
        let (mut turned,budget) = (0usize,2*t2.tris.len()+64);
        if let Some(b) = &bends { lay(f,b,&rates,[lo,hi],bar,[ku,kv],&mut t2,&mut inside,&mut sag); }
        // whether a facet of normal `n` (a cross product of its sides), its longest side `longest`,
        // faces against the surface's normal `m` at its middle: what `Mesh::turned` counts. (A facet
        // thinner than a tenth of the bar is flat within it, and its normal says nothing of the
        // surface's: a sliver a few nanometres off a boundary side, one with two corners at a pole,
        // which is dropped, or one whose inner corner a sheet's chart bends past the straight side
        // its parameters stand beside, 0.35 µm across on the pinion)
        let against = |n: V,longest: f64,m: V| {
            let o = dot(n,m);
            norm(n) > 0.1*bar*longest && if f.reversed { o > 0. } else { o < 0. }
        };
        // the surface at `uv`: its place, its normal `S_u × S_v` and whether that is sound there (not
        // a pole's). A pole's rate along its collapsed row is rounding (or nothing: an offset's
        // closing on a point, `geom::offset_at_pole`), and stands at any angle to the other: a
        // rate below a billionth of the other is a pole's, whatever their sine — read
        // as a normal, it turned a spheroid's cavity's corners at its pole over, and the mesh was
        // refined into the pole until two of its points were welded and it folded there
        // (brep-bench's `shell/oblate-spheroid-hollowed`)
        let lift = |uv: Uv| -> (V,(V,bool),[f64;2]) {
            let (x,su,sv) = f.surface.d1(uv);
            let m = cross(su,sv);
            let (lu,lv) = (norm(su),norm(sv));
            (x,(m,norm(m) > 1e-6*lu*lv && lu.min(lv) > 1e-9*lu.max(lv)),[lu,lv])
        };
        // each point's parameters, place, normal and the chart's speeds, read once whichever triangles it is a corner of,
        // and whichever pass asks
        type Read = (Uv,V,(V,bool),[f64;2]);
        let mut at_point: Vec<Option<Read>> = Vec::new();
        let read = |at_point: &mut Vec<Option<Read>>,t2: &Tri2,v: usize| -> Read {
            if at_point.len() < t2.pts.len() { at_point.resize(t2.pts.len(),None); }
            *at_point[v].get_or_insert_with(|| {
                let uv = if v < n { uvs[v] } else { unplace(t2.pts[v]) };
                let (x,normal,speeds) = lift(uv);
                (uv,x,normal,speeds)
            })
        };
        if curved {
            for round in 0..2*TURNING {
                let mut added = 0;
                for ti in 0..t2.tris.len() {
                    if !inside[ti] || !t2.dirty[ti] { continue }
                    t2.dirty[ti] = false;
                    let t = t2.tris[ti];
                    let read3 = t.map(|v| read(&mut at_point,&t2,v as usize));
                    let corners = read3.map(|r| (r.0,r.1));
                    let [a,b3,c] = corners;
                    let centre = [(a.0[0]+b3.0[0]+c.0[0])/3.,(a.0[1]+b3.0[1]+c.0[1])/3.];
                    let (at_centre,centre_normal,_) = lift(centre);
                    let mut s = off_at(at_centre,a.1,b3.1,c.1);
                    let mut middles = [[0.;3];3];
                    let free = !(0..3).any(|k| t2.held(t[k],t[(k+1)%3]));
                    for (p,q,k) in [(&a,&b3,(0,1)),(&b3,&c,(1,2)),(&c,&a,(2,0))] {
                        if t2.held(t[k.0],t[k.1]) { continue }
                        let (x,(normal,sound),_) = lift([(p.0[0]+q.0[0])/2.,(p.0[1]+q.0[1])/2.]);
                        s = s.max(off_at(x,a.1,b3.1,c.1));
                        middles[k.0] = x;
                        // Near a fold the facet can stand almost edge-on to
                        // a spline sheet. The normal of the facet then hides
                        // the chord's sag. Measure in the sheet normal too,
                        // using the same surface read and the closest point
                        // on the chord so uneven parameter speed costs nothing.
                        if sound && f.surface.sheet() {
                            let y = crate::util::space::closest_on_segment(x,p.1,q.1);
                            s = s.max(dot(sub(x,y),normal).abs()/norm(normal));
                        }
                    }
                    if bends.is_some() {
                        // a facet laid at the bar's own size is as likely to have its most between
                        // the four places read as at one
                        if free { s = s.max(bowed(a.1,b3.1,c.1,middles)); }
                        // where the chart collapses across the facet, beside a pole, its straight
                        // sides in the parameters run well outside it in space: the surface is read
                        // over the facet itself there, at the feet of the same four places, on a
                        // kind whose foot is in closed form
                        let collapses = (0..2).any(|w| {
                            let [x,y,z] = read3.map(|r| r.3[w]);
                            x.min(y).min(z) < COLLAPSED*x.max(y).max(z)
                        });
                        if collapses && f.surface.inversion() < 2 {
                            let mut over = |x: V| { let y = f.surface.point(f.surface.inverse(x)); s = s.max(distance(x,y)); y };
                            over(scale(add(add(a.1,b3.1),c.1),1./3.));
                            for k in 0..3 {
                                if !t2.held(t[k],t[(k+1)%3]) { middles[k] = over(scale(add(corners[k].1,corners[(k+1)%3].1),0.5)); }
                            }
                            if free { s = s.max(bowed(a.1,b3.1,c.1,middles)); }
                        }
                    }
                    sag[ti] = s;
                    // and where the triangle turns from the surface's outward normal by more than
                    // `angular` at a corner, so a facet says which way the surface faces there: where
                    // the chart's metric changes fast across a triangle, one wound the right way in the
                    // scaled parameters can come out turned over in space, near the surface all the same.
                    // Not at a corner whose normal is degenerate (a pole's), and for a turn alone only
                    // while the triangle is longer than twice the bar (a turn finer than the sag is no
                    // shape), unless it is turned right over — and then only while it is longer than a
                    // tenth of the bar: no thicker than that, it is never one `against` counts, and
                    // beside a tight fold each half of it is turned over again, the points crowding
                    // until single precision writes two as one and the written mesh is not closed
                    // (brep-bench's tumbling Benchy, #1846)
                    let n = cross(sub(b3.1,a.1),sub(c.1,a.1));
                    let longest = [distance(a.1,b3.1),distance(b3.1,c.1),distance(c.1,a.1)].into_iter().fold(0.,f64::max);
                    let long = longest > 2.*bar;
                    let out = if f.reversed { -1. } else { 1. };
                    let normals = [read3[0].2,read3[1].2,read3[2].2,centre_normal];
                    let cosines: Vec<f64> = normals.iter().filter_map(|&(m,sound)| {
                        let l = norm(n)*norm(m);
                        (sound && l > 0.).then(|| out*dot(n,m)/l)
                    }).collect();
                    let over = longest > 0.1*bar && cosines.iter().any(|&c| c < 0.);
                    let turns = over || long && cosines.iter().any(|&c| c.min(1.).dacos() > angular);
                    // a facet the export refuses — facing against the surface at its middle, thicker
                    // than a tenth of the bar (`against`) — is refined whatever the budget, as a sag
                    // past the bar is: the budget bounds the refinement for a turn short of that, which
                    // a face's tight bends can spend before the one facet the export counts is reached
                    let refused = centre_normal.1 && against(n,longest,centre_normal.0);
                    if t2.pts.len() >= 400_000 || !(s > bar || refused || turns && turned < budget && round < TURNING) { continue }
                    let middle = |q: [[f64;2];3]| [(q[0][0]+q[1][0]+q[2][0])/3.,(q[0][1]+q[1][1]+q[2][1])/3.];
                    let q = t.map(|v| t2.pts[v as usize]);
                    let (at,p) = if s > bar || !sliver(&t2,t) { (ti,middle(q)) } else {
                        // a sliver (its corners nearly in a line, often three samples of one boundary)
                        // only gets more from its middle: a point off its longest side not on the
                        // boundary, toward the neighbour across it, gives its corners a third to meet
                        let Some(k) = (0..3).filter(|&k| !t2.held(t[k],t[(k+1)%3]))
                            .max_by(|&i,&j| distance(corners[i].1,corners[(i+1)%3].1).total_cmp(&distance(corners[j].1,corners[(j+1)%3].1)))
                            else { continue };
                        let (a2,b2,c2) = (q[k],q[(k+1)%3],q[(k+2)%3]);
                        let (m,d) = ([(a2[0]+b2[0])/2.,(a2[1]+b2[1])/2.],[b2[0]-a2[0],b2[1]-a2[1]]);
                        let side = if (c2[0]-m[0])*(-d[1])+(c2[1]-m[1])*d[0] > 0. { -0.5 } else { 0.5 };
                        let p = [m[0]-d[1]*side,m[1]+d[0]*side];
                        match t2.locate(p).ok().filter(|&tp| inside[tp] && !t2.tris[tp].iter().any(|&w| t2.pts[w as usize] == p)) {
                            Some(tp) => (tp,p),
                            None => {
                                // no room beyond it (the boundary is there): a sliver turned right over
                                // is flipped across that side instead, where the quadrilateral allows
                                if over { t2.flip(ti,k); turned += 1; added += 1; }
                                continue
                            }
                        }
                    };
                    // a point is put only strictly inside its triangle: the middle of a triangle a
                    // few ulps thick rounds onto its side, and split there it leaves a triangle of
                    // no area that the flips about it turn over, the triangulation folded on itself
                    let r = t2.tris[at].map(|v| t2.pts[v as usize]);
                    if (0..3).any(|k| orient(r[k],r[(k+1)%3],p) <= 0) { continue }
                    put(&mut t2,&mut inside,&mut sag,at,p);
                    if s <= bar { turned += 1; }
                    added += 1;
                }
                if added == 0 { break }
            }
        }
        let worst = (0..t2.tris.len()).filter(|&t| inside[t]).map(|t| sag[t]).fold(0.,f64::max);
        let turned_tris: Vec<usize> = (0..t2.tris.len()).filter(|&ti| inside[ti] && {
            let [(ua,pa,..),(ub,pb,..),(uc,pc,..)] = t2.tris[ti].map(|v| read(&mut at_point,&t2,v as usize));
            let (_,su,sv) = f.surface.d1([(ua[0]+ub[0]+uc[0])/3.,(ua[1]+ub[1]+uc[1])/3.]);
            let longest = distance(pa,pb).max(distance(pb,pc)).max(distance(pc,pa));
            against(cross(sub(pb,pa),sub(pc,pa)),longest,cross(su,sv))
        }).collect();
        let turned = turned_tris.len();
        // the chords of the face's edges those triangles stand on, each to be halved
        let mut splits: Vec<(usize,f64)> = Vec::new();
        let halve = |splits: &mut Vec<(usize,f64)>,a: usize,z: usize| {
            if a >= n || z >= n { return }
            let (Some(ea),Some(ez)) = (on_edges.get(&ids[a]),on_edges.get(&ids[z])) else { return };
            for &(e,i) in ea { for &(e2,j) in ez {
                if e != e2 || i.abs_diff(j) != 1 { continue }
                let ts = &samples[e].0;
                let mid = 0.5*(ts[i]+ts[j]);
                if !splits.contains(&(e,mid)) { splits.push((e,mid)) }
            } }
        };
        for &ti in &turned_tris {
            let t = t2.tris[ti];
            for k in 0..3 { halve(&mut splits,t[k] as usize,t[(k+1)%3] as usize) }
        }
        // and each chord of the face's boundary that sags past the bar across it: its side in the
        // face's parameters, lifted at its middle and quarter points (as `edge_params` reads a
        // chord), off the chord in space by more than the bar — the straight side in the
        // parameters running across a stretch of the net the edge does not, beside a fold or a
        // near-pinch just outside the face, where the side's image twists out of every plane
        // through the chord. No point inside mends it: each triangle against the side reads its
        // twist again, thinner each time, until its middle rounds onto the side (the crossed tori's
        // union, #880). So the chord is halved, as a turned triangle's is
        if curved {
            for l in &loops { for k in 0..l.len() {
                let (a,z) = (l[k],l[(k+1)%l.len()]);
                if a == z { continue }
                let ((ua,pa,..),(uz,pz,..)) = (read(&mut at_point,&t2,a),read(&mut at_point,&t2,z));
                let off = |x: f64| crate::util::space::segment_distance(f.surface.point([ua[0]+(uz[0]-ua[0])*x,ua[1]+(uz[1]-ua[1])*x]),pa,pz);
                if [0.25,0.5,0.75].into_iter().any(|x| off(x) > bar) { halve(&mut splits,a,z) }
            } }
        }
        // the new points, and the triangles (the three corners of the triangle about them all come
        // after the face's own, and are never inside)
        let first_new = n+3;
        // a new point within `weld` of one already placed (a stretch of the surface's chart where
        // several parameters are one point) is that point, and the triangles it collapses dropped
        // (filed in cells eight welds wide, so the box a weld about a point meets is its own cell,
        // mostly, and not 27)
        let mut grid = crate::util::space::Grid::new(8.*weld);
        let mut placed: Vec<(V,u32)> = Vec::new();
        let place = |grid: &mut crate::util::space::Grid,placed: &mut Vec<(V,u32)>,p: V,id: u32| {
            grid.insert(p,placed.len() as u32);
            placed.push((p,id));
        };
        let near = |grid: &crate::util::space::Grid,placed: &[(V,u32)],p: V| -> Option<u32> {
            let mut found = None;
            grid.in_box(sub(p,[weld;3]),add(p,[weld;3]),|i| {
                let (q,id) = placed[i as usize];
                if found.is_none() && distance(q,p) <= weld { found = Some(id) }
            });
            found
        };
        for k in 0..n { let p = read(&mut at_point,&t2,k).1; place(&mut grid,&mut placed,p,ids[k]); }
        let mut new_pts: Vec<V> = Vec::new();
        let mut renamed: Vec<u32> = Vec::with_capacity(t2.pts.len().saturating_sub(first_new));
        for v in first_new..t2.pts.len() {
            let p = read(&mut at_point,&t2,v).1;
            let id = near(&grid,&placed,p).unwrap_or_else(|| {
                let id = NEW|new_pts.len() as u32;
                new_pts.push(p);
                place(&mut grid,&mut placed,p,id);
                id
            });
            renamed.push(id);
        }
        let id = |v: u32| if (v as usize) < n { ids[v as usize] } else { renamed[v as usize-first_new] };
        let tris = t2.tris.iter().zip(&inside).filter(|x| *x.1).map(|(t,_)| t.map(id)).collect();
        let tri_uvs = if !asked { Vec::new() } else {
            t2.tris.iter().zip(&inside).filter(|x| *x.1).map(|(t,_)| t.map(|v| read(&mut at_point,&t2,v as usize).0)).collect()
        };
        let mut chords = Vec::new();
        if asked { for (li,(l,run)) in f.loops.iter().zip(&loops).enumerate() {
            let mut k = 0;
            for (ci,c) in l.iter().enumerate() {
                let ts = &samples[c.edge.index()].0;
                for j in 1..ts.len() {
                    // (the loop's sides in its own order, an edge used reversed run from its end)
                    let j = if c.reversed { ts.len()-j } else { j };
                    let (a,z) = (run[k],run[(k+1)%run.len()]);
                    let [a,z] = if c.reversed { [z,a] } else { [a,z] };
                    chords.push(Chord {face:fi as u32,coedge:[li,ci],t:[ts[j-1],ts[j]],uv:[uvs[a],uvs[z]],at:[ids[a],ids[z]]});
                    k += 1;
                }
            }
        } }
        Ok(Meshed {pts:new_pts,tris,uvs:tri_uvs,sag:worst,turned,splits,chords})
    });
    let faces: Vec<Meshed> = faces.into_iter().collect::<Result<_,_>>()?;
    let splits: Vec<(usize,f64)> = faces.iter().flat_map(|f| f.splits.iter().copied()).collect();
    rounds += 1;
    if splits.is_empty() || rounds >= TURNED_ROUNDS { break faces }
    // a chord asked of a sector's far side is its near partner's, halved there, and one of a near
    // side is every far copy's of it too, so the two sides stay each other's turned
    let mut halved: Vec<(usize,f64)> = Vec::new();
    for (e,t) in splits {
        let one = match far_edge(e) {
            None => (e,t),
            Some((near,same)) => {
                let (n,k) = (samples[e].0.len(),samples[e].0.partition_point(|&x| x < t));
                if k == 0 || k >= n { continue }
                let (near,k) = (near as usize,if same { k } else { n-k });
                (near,0.5*(samples[near].0[k-1]+samples[near].0[k]))
            }
        };
        if !halved.contains(&one) { halved.push(one) }
    }
    for (e,t) in halved {
        let (ts,ids) = &mut samples[e];
        let k = ts.partition_point(|&x| x < t);
        if k == 0 || k >= ts.len() || ts[k] == t { continue }
        let (n,nid,p) = (ts.len(),m.pts.len() as u32,b.edges()[e].point(t,b.vertices()));
        m.pts.push(p); alias.push(None);
        ts.insert(k,t); ids.insert(k,nid);
        let Some(tn) = turned else { continue };
        for far in 0..b.edges().len() {
            let Some((near,same)) = far_edge(far) else { continue };
            if near as usize != e { continue }
            let (edge,k,p) = (&b.edges()[far],if same { k } else { n-k },tn.turn.point(p));
            let EdgeCurve::Curve(curve) = &edge.curve else { return Err(KernelError::failed("a far side's degenerate edge")) };
            let t = curve.inverse(p).clamp(edge.t[0],edge.t[1]);
            let (ts,ids) = &mut samples[far];
            if !(ts[k-1] < t && t < ts[k]) { return Err(KernelError::failed("a far side's edge, sampled as its near partner turned, does not run along it")) }
            ts.insert(k,t); ids.insert(k,m.pts.len() as u32);
            m.pts.push(p); alias.push(Some(nid));
        }
    }
    };
    for (fi,face) in faces.into_iter().enumerate() {
        let Meshed {pts,tris,uvs,sag,turned,splits:_,chords} = face;
        if let Some(c) = charts.as_deref_mut() { c.chords.extend(chords) }
        let base = m.pts.len() as u32;
        alias.extend(pts.iter().map(|_| None));
        m.pts.extend(pts);
        m.sag = m.sag.max(sag);
        m.turned += turned;
        for (k,t) in tris.into_iter().enumerate() {
            let tri = t.map(|v| if v & NEW != 0 { base+(v & !NEW) } else { v });
            // a triangle with two corners at one point (a pole) has no area
            let none = tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0];
            if let Some(c) = charts.as_deref_mut() {
                let uv = uvs[k];
                if none { c.dropped.push(Facet {face:fi as u32,uv,at:tri}) } else { c.of.push(uv) }
            }
            if none { continue }
            m.tris.push(tri);
            m.of.push(fi as u32);
        }
    }
    split_shared_diagonals(&mut m,&mut alias,charts.map(|c| &mut c.of));
    Ok((m,alias))
}

/// **No two faces draw one diagonal.**  Each face is triangulated alone, its boundary's samples
/// shared by id with the faces across its edges, so two faces may each join the same two samples
/// by an inner side — two samples of the edge they share, not neighbours along it, cutting off the
/// sample between (a seat tube's bore and its top tube's wall beside the seat stays' ends, #904):
/// a side of the written mesh four triangles meet at, which a strict reader of an STL refuses
/// though the B-rep is sound.  The faces past the one that keeps it — every face drawing it inside
/// where a face has it on its boundary, all but the first otherwise — have their two triangles
/// split at its middle, a point of each face's own on the side it already spanned (so nothing
/// sags further).  A mesh with no such side is left as it was.
fn split_shared_diagonals(m: &mut Mesh,alias: &mut Vec<Option<u32>>,mut charts: Option<&mut Vec<[Uv;3]>>) {
    let mut sides: std::collections::BTreeMap<(u32,u32),Vec<usize>> = std::collections::BTreeMap::new();
    for (ti,t) in m.tris.iter().enumerate() {
        for k in 0..3 { let (a,z) = (t[k],t[(k+1)%3]); sides.entry((a.min(z),a.max(z))).or_default().push(ti); }
    }
    // the sides more than two triangles meet at: only those are split, and a split makes no more
    let shared: Vec<(u32,u32)> = sides.iter().filter(|(_,ts)| ts.len() > 2).map(|(&s,_)| s).collect();
    for (a,z) in shared {
        let tris = sides[&(a,z)].clone();
        // the faces using the side, each with its triangles on it
        let mut faces: Vec<(u32,Vec<usize>)> = Vec::new();
        for &ti in &tris {
            match faces.iter_mut().find(|(f,_)| *f == m.of[ti]) {
                Some((_,ts)) => ts.push(ti),
                None => faces.push((m.of[ti],vec![ti])),
            }
        }
        let bounded = faces.iter().any(|(_,ts)| ts.len() == 1);
        let inside: Vec<&(u32,Vec<usize>)> = faces.iter().filter(|(_,ts)| ts.len() == 2).collect();
        for (_,ts) in inside.into_iter().skip(usize::from(!bounded)) {
            let mid = scale(add(m.pts[a as usize],m.pts[z as usize]),0.5);
            m.pts.push(mid);
            alias.push(None);
            let v = (m.pts.len()-1) as u32;
            for &ti in ts {
                let t = m.tris[ti];
                // the triangle's corners from the side's first end: (p, q, r) with (p, q) the side
                let Some(k) = (0..3).find(|&k| { let (p,q) = (t[k],t[(k+1)%3]); (p.min(q),p.max(q)) == (a,z) }) else { continue };
                let (p,q,r) = (t[k],t[(k+1)%3],t[(k+2)%3]);
                m.tris[ti] = [p,v,r];
                m.tris.push([v,q,r]);
                if let Some(c) = charts.as_deref_mut() {
                    let (p,q,r) = (c[ti][k],c[ti][(k+1)%3],c[ti][(k+2)%3]);
                    let v = [0.5*(p[0]+q[0]),0.5*(p[1]+q[1])];
                    c[ti] = [p,v,r];
                    c.push([v,q,r]);
                }
                let f = m.of[ti];
                m.of.push(f);
                // the side the new half takes with it is that half's: left the old one's, a side the
                // two faces share as well was found on neither, and split on its other triangle alone
                if let Some(ts) = sides.get_mut(&(q.min(r),q.max(r))) {
                    for x in ts.iter_mut() { if *x == ti { *x = m.tris.len()-1 } }
                }
            }
        }
    }
}
