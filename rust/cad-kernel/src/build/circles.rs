//! **The convex hull of two circles, as a solid** (`hull_of_circles`): the least convex set
//! holding both, where each circle crosses the other's plane (so that neither disc is a face of
//! it). Its boundary is a developable surface ruled by segments joining the circles, folded along
//! the arc of each circle the surface reaches; the rest of each circle lies inside.
//!
//! A segment from a point of one circle to a point of the other lies in the boundary where one
//! plane supports the hull at both, so the surface is read on the sphere of outward normals: the
//! support value of a circle of centre `c`, unit normal `n` and radius `r` along a unit `m` is
//! `h(m) = m·c + r |m − (m·n) n|`, its gradient the point the plane touches the circle at, and
//! the rulings are the normals where both circles' support values are one, the curve
//! `Γ: h₁(m) = h₂(m)`. The gradient of `h₁ − h₂` there is the ruling itself, so `Γ` is a smooth
//! curve wherever the circles do not meet, traced on the sphere from where it crosses the great
//! arcs from each circle's normal to the other's (each piece of `Γ` parts a region of normals
//! holding one of `±n₁` from one holding one of `±n₂`, so every piece crosses one of them).
//!
//! Where the point a circle is touched at turns back along it as `m` runs along `Γ`, the fold
//! ends: there the surface is parted into faces, and between two such points both circles'
//! touch points run one way, so `σ = r₁|Δθ₁| + r₂|Δθ₂|` (each circle's angle) is a regular
//! parameter of the rulings across the face. Each face is the B-spline ruled between the two
//! circles' touch points, of degree 7 in `σ` and fitted at its Greville points to an eighth of
//! the tolerance (the developable is not rational: its rulings' ends are tied by an elliptic
//! relation), and linear along the rulings. Its edges are the circles' arcs, exact, and the
//! rulings at its ends; each arc's image in a face is its inverse there. At the end of a fold
//! the ruling runs on from the arc in a straight line, so the face's corner there is a point
//! where `S_σ` vanishes.
use crate::KernelError;
use crate::geom::{tolerance,Curve,Frame,Surface,V};
use crate::nurbs::{interpolate_on,BSpline,Net};
use crate::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve,VertexId};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::collections::BTreeMap;
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// A circle: its frame (centre `o`, normal `z`) and radius.
#[derive(Clone,Copy)]
struct Ring { f: Frame,r: f64 }

impl Ring {
    /// `m` made square to the circle's normal.
    fn flat(&self,m: V) -> V { sub(m,scale(self.f.z,dot(m,self.f.z))) }
    /// The support value along `m`.
    fn h(&self,m: V) -> f64 { dot(m,self.f.o)+self.r*norm(self.flat(m)) }
    /// The point a plane of outward normal `m` touches the circle at: the support value's gradient.
    fn foot(&self,m: V) -> V { add(self.f.o,scale(unit(self.flat(m)),self.r)) }
    /// The angle of that point about the circle, in `(−π, π]`.
    fn angle(&self,m: V) -> f64 { dot(m,self.f.y).atan2(dot(m,self.f.x)) }
    /// The gradient of `angle` in `m`.
    fn d_angle(&self,m: V) -> V {
        let (x,y) = (dot(m,self.f.x),dot(m,self.f.y));
        scale(sub(scale(self.f.y,x),scale(self.f.x,y)),1./(x*x+y*y))
    }
}

/// `a` less `b` taken into `(−π, π]`.
fn turn(a: f64,b: f64) -> f64 { let d = (a-b).rem_euclid(TAU); if d > PI { d-TAU } else { d } }

/// The two circles, and what is read of `Γ` through them.
struct Pair { c: [Ring;2],size: f64 }

impl Pair {
    fn g(&self,m: V) -> f64 { self.c[0].h(m)-self.c[1].h(m) }
    /// The ruling at `m`: from the first circle's touch point to the second's.
    fn ruling(&self,m: V) -> V { sub(self.c[1].foot(m),self.c[0].foot(m)) }
    /// `Γ`'s unit tangent at `m`, one way round along every piece.
    fn tangent(&self,m: V) -> V { unit(cross(m,self.ruling(m))) }
    /// `m` taken onto `Γ` by Newton's method on the sphere (the gradient of `h₁ − h₂` along it is
    /// the ruling reversed); None where it does not settle.
    fn settle(&self,m: V) -> Option<V> {
        let mut m = unit(m);
        for _ in 0..60 {
            let d = self.ruling(m);
            let d = sub(d,scale(m,dot(d,m)));
            let dd = dot(d,d);
            if !(dd > 0.) { return None }
            // ∇(h₁ − h₂) = −d
            let step = scale(d,self.g(m)/dd);
            m = unit(add(m,step));
            if norm(step) <= 1e-16 { break }
        }
        (self.g(m).abs() <= 1e-12*self.size).then_some(m)
    }
    /// The rate the touch point of circle `k` turns at along `Γ`, per its length on the sphere.
    fn rate(&self,k: usize,m: V) -> f64 { dot(self.c[k].d_angle(m),self.tangent(m)) }
}

/// A piece of `Γ` traced: its points in order, closed (the last runs on to the first).
type Trace = Vec<V>;

/// `Γ` traced from `m0` on round to it again; None where it does not close.
fn trace(p: &Pair,m0: V) -> Option<Trace> {
    let mut out = vec![m0];
    let (mut m,mut h,mut gone) = (m0,0.01,0.);
    let t0 = p.tangent(m0);
    for _ in 0..200_000 {
        let t = p.tangent(m);
        let Some(next) = p.settle(add(m,scale(t,h))) else { h /= 2.; if h < 1e-9 { return None } continue };
        let moved = [0,1].map(|k| distance(p.c[k].foot(next),p.c[k].foot(m))/p.c[k].r);
        let bend = norm(sub(p.tangent(next),t));
        if moved.iter().any(|&d| d > 0.02) || bend > 0.02 || distance(next,m) > 2.*h {
            h /= 2.;
            if h < 1e-9 { return None }
            continue
        }
        gone += distance(next,m);
        // round again: past the start along its tangent, near it
        if gone > 0.05 && distance(next,m0) < 0.1 && dot(sub(next,m0),t0) >= 0. && dot(sub(m,m0),t0) < 0. {
            return Some(out)
        }
        out.push(next);
        m = next;
        h = (h*1.5).min(0.02);
    }
    None
}

/// Whether `m`, a point of `Γ`, lies on the piece `trace`.
fn on(p: &Pair,trace: &Trace,m: V) -> bool {
    (0..trace.len()).any(|k| {
        let (a,b) = (trace[k],trace[(k+1)%trace.len()]);
        let chord = sub(b,a);
        let l2 = dot(chord,chord);
        if distance(m,a) > 2.*l2.sqrt()+1e-12 { return false }
        let beta = (dot(sub(m,a),chord)/l2).clamp(0.,1.);
        // the point of Γ nearest m, slid along it from the chord's
        let mut q = p.settle(add(a,scale(chord,beta)));
        for _ in 0..4 {
            q = q.and_then(|q| { let t = p.tangent(q); p.settle(add(q,scale(t,dot(sub(m,q),t)))) });
        }
        q.is_some_and(|q| distance(q,m) <= 1e-9)
    })
}

/// Where `Γ` crosses the great arcs from `±n₁` to `±n₂`: a point on each piece of it.
fn seeds(p: &Pair) -> Vec<V> {
    let mut out = Vec::new();
    for s0 in [1.,-1.] {
        for s1 in [1.,-1.] {
            let (u,w) = (scale(p.c[0].f.z,s0),scale(p.c[1].f.z,s1));
            let at = |b: f64| unit(add(scale(u,1.-b),scale(w,b)));
            const N: usize = 4096;
            for i in 0..N {
                let (mut lo,mut hi) = (i as f64/N as f64,(i+1) as f64/N as f64);
                let (glo,ghi) = (p.g(at(lo)),p.g(at(hi)));
                if (glo > 0.) == (ghi > 0.) { continue }
                for _ in 0..80 {
                    let mid = 0.5*(lo+hi);
                    if (p.g(at(mid)) > 0.) == (glo > 0.) { lo = mid } else { hi = mid }
                }
                if let Some(m) = p.settle(at(0.5*(lo+hi))) { out.push(m) }
            }
        }
    }
    out
}

/// A face's stretch of `Γ`: its points from one end to the other, and each circle's angle at
/// them, unwrapped from the first; `sign` the way each angle runs, and `sigma` the face's
/// parameter at each point.
struct Stretch { m: Vec<V>,angle: Vec<[f64;2]>,sign: [f64;2],sigma: Vec<f64> }

impl Stretch {
    fn new(p: &Pair,m: Vec<V>) -> Stretch {
        let mut angle: Vec<[f64;2]> = vec![[p.c[0].angle(m[0]),p.c[1].angle(m[0])]];
        for k in 1..m.len() {
            let last = angle[k-1];
            angle.push([0,1].map(|c| last[c]+turn(p.c[c].angle(m[k]),last[c])));
        }
        let (first,last) = (angle[0],angle[angle.len()-1]);
        let sign = [0,1].map(|c| if last[c] >= first[c] { 1. } else { -1. });
        let sigma = angle.iter().map(|a| (0..2).map(|c| p.c[c].r*sign[c]*(a[c]-first[c])).sum()).collect();
        Stretch {m,angle,sign,sigma}
    }
    fn length(&self) -> f64 { self.sigma[self.sigma.len()-1] }
    /// The point of `Γ` at `s` along the stretch, and each circle's angle there, unwrapped: from
    /// the points either side, by Newton's method on `h₁ − h₂ = 0` and `σ = s` over the sphere.
    fn at(&self,p: &Pair,s: f64) -> (V,[f64;2]) {
        let k = self.sigma.partition_point(|&x| x <= s).clamp(1,self.sigma.len()-1)-1;
        let (s0,s1) = (self.sigma[k],self.sigma[k+1]);
        let b = if s1 > s0 { ((s-s0)/(s1-s0)).clamp(0.,1.) } else { 0. };
        let mut m = unit(add(scale(self.m[k],1.-b),scale(self.m[k+1],b)));
        let angles = |m: V| [0,1].map(|c| self.angle[k][c]+turn(p.c[c].angle(m),self.angle[k][c]));
        let sigma = |a: [f64;2]| (0..2).map(|c| p.c[c].r*self.sign[c]*(a[c]-self.angle[0][c])).sum::<f64>();
        for _ in 0..40 {
            let e1 = unit(cross(m,if m[0].abs() < 0.9 { [1.,0.,0.] } else { [0.,1.,0.] }));
            let e2 = cross(m,e1);
            let dg = scale(p.ruling(m),-1.);
            let ds = add(scale(p.c[0].d_angle(m),p.c[0].r*self.sign[0]),scale(p.c[1].d_angle(m),p.c[1].r*self.sign[1]));
            let (f1,f2) = (p.g(m),sigma(angles(m))-s);
            let j = [[dot(dg,e1),dot(dg,e2)],[dot(ds,e1),dot(ds,e2)]];
            let det = j[0][0]*j[1][1]-j[0][1]*j[1][0];
            if det == 0. { break }
            let d1 = -(f1*j[1][1]-f2*j[0][1])/det;
            let d2 = -(j[0][0]*f2-j[1][0]*f1)/det;
            m = unit(add(m,add(scale(e1,d1),scale(e2,d2))));
            if d1.hypot(d2) <= 1e-16 { break }
        }
        (m,angles(m))
    }
    /// Where along the stretch circle `c`'s angle is `a` (unwrapped as the stretch reads it).
    fn where_angle(&self,p: &Pair,c: usize,a: f64) -> f64 {
        let (mut lo,mut hi) = (0.,self.length());
        let up = self.sign[c] > 0.;
        for _ in 0..70 {
            let mid = 0.5*(lo+hi);
            if (self.at(p,mid).1[c] < a) == up { lo = mid } else { hi = mid }
        }
        0.5*(lo+hi)
    }
}

/// The degree of a face along its stretch: the touch points are analytic in `σ` but tied by an
/// elliptic relation, so a high degree holds them on few spans — the oloid's to a part in 10¹⁰ on
/// 32 where a cubic needs 256 — and a face read by Green's theorem round loops that cross its
/// knot lines costs what those crossings do.
const DEGREE: usize = 7;

/// The ruled B-spline over a stretch, from circle 0's touch points (`v = 0`) to circle 1's,
/// of `DEGREE` along it on the fewest uniform spans that hold each to `fit`; None where 4096 do
/// not.
fn ruled(p: &Pair,st: &Stretch,fit: f64) -> Option<Net> {
    let l = st.length();
    let mut spans = 1;
    let degree = DEGREE;
    while spans <= 4096 {
        let mut knots = vec![0.;degree+1];
        knots.extend((1..spans).map(|i| l*i as f64/spans as f64));
        knots.extend(vec![l;degree+1]);
        let curves: Vec<BSpline> = (0..2).map(|c| interpolate_on(&|s| p.c[c].foot(st.at(p,s).0),degree,knots.clone()))
            .collect::<Option<_>>()?;
        let held = (0..spans*4).all(|i| {
            let s = l*(i as f64+0.5)/(spans*4) as f64;
            let m = st.at(p,s).0;
            (0..2).all(|c| distance(curves[c].point(s),p.c[c].foot(m)) <= fit)
        });
        if held {
            let poles = (0..curves[0].poles.len()).map(|i| vec![curves[0].poles[i],curves[1].poles[i]]).collect();
            return Some(Net::of(degree,1,knots,vec![0.,0.,1.,1.],poles,None))
        }
        spans *= 2;
    }
    None
}

/// **The convex hull of the circles `a` and `b`**, each given by its centre, its normal and its
/// radius, as a solid (the module's rules). Refused where either circle does not cross the
/// other's plane (a disc of one would be a face), where they meet, or where a face's surface is
/// not held to the tolerance on 4096 spans.
pub fn hull_of_circles(a: (V,V,f64),b: (V,V,f64)) -> Result<Brep,KernelError> {
    let ring = |(o,n,r): (V,V,f64)| -> Result<Ring,KernelError> {
        if !(r > 0.) || !(norm(n) > 0.) || o.iter().chain(&n).any(|x| !x.is_finite()) || !r.is_finite() {
            return Err(KernelError::failed("a circle of a hull needs a finite centre, a normal and a radius over 0"))
        }
        Ok(Ring {f:Frame::about(o,n),r})
    };
    let c = [ring(a)?,ring(b)?];
    let extent = |k: usize| -> [V;2] {
        let z = c[k].f.z;
        let reach: V = std::array::from_fn(|i| c[k].r*(1.-z[i]*z[i]).max(0.).sqrt());
        [sub(c[k].f.o,reach),add(c[k].f.o,reach)]
    };
    let (e0,e1) = (extent(0),extent(1));
    let size = norm(sub(std::array::from_fn(|i| e0[1][i].max(e1[1][i])),std::array::from_fn(|i| e0[0][i].min(e1[0][i]))));
    let tol = tolerance(size);
    let p = Pair {c,size};
    // each circle reaches past the other's plane on both sides
    for k in 0..2 {
        let (n,o) = (c[k].f.z,c[k].f.o);
        if !(c[1-k].h(n) > dot(n,o)+tol && c[1-k].h(scale(n,-1.)) > -dot(n,o)+tol) {
            return Err(KernelError::refused("a hull of two circles one of which does not cross the other's \
                plane (a disc of it a face) is not built yet"))
        }
    }
    // Γ, each piece once
    let mut traces: Vec<Trace> = Vec::new();
    for m in seeds(&p) {
        if traces.iter().any(|t| on(&p,t,m)) { continue }
        let traced = trace(&p,m).ok_or_else(|| KernelError::failed("a hull of two circles: a piece of its \
            rulings' normals does not close"))?;
        traces.push(traced);
    }
    if traces.is_empty() { return Err(KernelError::failed("a hull of two circles with no rulings")) }
    for t in &traces {
        if t.iter().any(|&m| norm(p.ruling(m)) <= tol) {
            return Err(KernelError::refused("a hull of two circles that meet is not built yet"))
        }
    }
    let mut br = Brep::editor();
    let mut vertices: Vec<(V,VertexId)> = Vec::new();
    let mut vertex = |br: &mut crate::topo::Editor,q: V| -> VertexId {
        if let Some(&(_,v)) = vertices.iter().find(|(x,_)| distance(*x,q) <= tol) { return v }
        let v = br.vertex(q);
        vertices.push((q,v));
        v
    };
    // the faces' stretches, each from one end of a fold (or a cut where too few) to the next
    let (mut stretches,mut next): (Vec<Stretch>,Vec<usize>) = (Vec::new(),Vec::new());
    for t in &traces {
        let n = t.len();
        // where a touch point turns back: between two points, found by halving
        let mut cuts: Vec<(f64,V)> = Vec::new();
        for k in 0..n {
            let (m0,m1) = (t[k],t[(k+1)%n]);
            for c in 0..2 {
                let (r0,r1) = (p.rate(c,m0),p.rate(c,m1));
                if (r0 > 0.) == (r1 > 0.) { continue }
                let (mut lo,mut hi) = (0.,1.);
                let at = |b: f64| p.settle(add(scale(m0,1.-b),scale(m1,b)));
                for _ in 0..60 {
                    let mid = 0.5*(lo+hi);
                    match at(mid) { Some(m) if (p.rate(c,m) > 0.) == (r0 > 0.) => lo = mid,_ => hi = mid }
                }
                let b = 0.5*(lo+hi);
                if let Some(m) = at(b) { cuts.push((k as f64+b,m)) }
            }
        }
        // at least two cuts on a piece, so that no face's two ends are one ruling
        let third = n as f64/3.;
        let extra = match cuts.len() { 0 => vec![0.,third,2.*third],1 => vec![cuts[0].0+third,cuts[0].0+2.*third],_ => vec![] };
        for x in extra {
            let x = x.rem_euclid(n as f64);
            let k = x.floor() as usize;
            cuts.push((k as f64,t[k]));
        }
        cuts.sort_by(|a,b| a.0.total_cmp(&b.0));
        cuts.dedup_by(|a,b| distance(a.1,b.1) <= 1e-12);
        let first = stretches.len();
        for i in 0..cuts.len() {
            next.push(first+(i+1)%cuts.len());
            let (from,to) = (cuts[i],cuts[(i+1)%cuts.len()]);
            let mut m = vec![from.1];
            let mut k = from.0.floor() as usize+1;
            let end = if to.0 > from.0 { to.0 } else { to.0+n as f64 };
            while (k as f64) < end { m.push(t[k%n]); k += 1; }
            m.push(to.1);
            stretches.push(Stretch::new(&p,m));
        }
    }
    // each circle's vertices, by angle, and the arcs between them made edges once
    let mut on_ring: [Vec<(f64,VertexId)>;2] = [Vec::new(),Vec::new()];
    let mut rulings: Vec<(EdgeId,V)> = Vec::new();
    for st in &stretches {
        let m = st.m[0];
        let ends = [0,1].map(|k| vertex(&mut br,c[k].foot(m)));
        for k in 0..2 { on_ring[k].push((c[k].angle(m).rem_euclid(TAU),ends[k])) }
        let (q0,q1) = (c[0].foot(m),c[1].foot(m));
        let e = br.edge(EdgeCurve::Curve(Curve::Line {p:q0,d:unit(sub(q1,q0))}),[0.,distance(q0,q1)],ends);
        rulings.push((e,m));
    }
    // a vertex once, at the angle it is first found at (one found at both ends of the angles' range
    // is one vertex)
    for r in &mut on_ring {
        let mut seen = std::collections::BTreeSet::new();
        r.retain(|x| seen.insert(x.1));
        r.sort_by(|a,b| a.0.total_cmp(&b.0));
    }
    let mut arcs: BTreeMap<(usize,usize),EdgeId> = BTreeMap::new();
    let mut faces = Vec::new();
    for (i,st) in stretches.iter().enumerate() {
        let l = st.length();
        let fit = tol/8.;
        let mut net = ruled(&p,st,fit)
            .ok_or_else(|| KernelError::failed("a hull of two circles: a face not held to the tolerance on 4096 spans"))?;
        // outward: the circle at v = 0 swapped onto v = 1 where the parameters' normal points in
        let (_,su,sv) = net.d1(0.5*l,0.5);
        let flip = dot(cross(su,sv),st.at(&p,0.5*l).0) < 0.;
        if flip { for row in &mut net.poles { row.swap(0,1) } net.forget(); }
        let v_of = |k: usize| if (k == 1) != flip { 1. } else { 0. };
        let (left,right) = (rulings[i].0,rulings[next[i]].0);
        // a ruling at s, from its first circle's end (v_of(0)) to its second's, crossed upward or down
        let ruling_use = |e: EdgeId,s: f64,up: bool|
            Coedge {edge:e,reversed:up == (v_of(0) == 1.),pcurve:Pcurve::Line {a:[s,v_of(0)],b:[s,v_of(1)]}};
        // the arcs of circle k along the stretch from s0 to s1, each an edge between two vertices
        let mut side = |br: &mut crate::topo::Editor,k: usize,s0: f64,s1: f64| -> Result<Vec<Coedge>,KernelError> {
            let ring = &on_ring[k];
            let n = ring.len();
            let (a0,a1) = (st.at(&p,s0).1[k],st.at(&p,s1).1[k]);
            let dir = if a1 > a0 { 1. } else { -1. };
            let start = vertex(br,c[k].foot(st.at(&p,s0).0));
            let mut idx = (0..n).find(|&x| ring[x].1 == start)
                .ok_or_else(|| KernelError::failed("a hull of two circles: a face's side starts at no vertex of its circle"))?;
            let target = vertex(br,c[k].foot(st.at(&p,s1).0));
            let (mut s,mut a,mut out) = (s0,a0,Vec::new());
            for _ in 0..=n {
                if ring[idx].1 == target && out.len() > 0 { break }
                let (arc,next) = if dir > 0. { (idx,(idx+1)%n) } else { ((idx+n-1)%n,(idx+n-1)%n) };
                let step = (ring[next].0-ring[idx].0)*dir;
                let a_next = a+dir*step.rem_euclid(TAU).max(if n == 1 { TAU } else { 0. });
                let s_next = if ring[next].1 == target { s1 } else { st.where_angle(&p,k,a_next) };
                let e = *arcs.entry((k,arc)).or_insert_with(|| {
                    let (lo,hi) = (ring[arc].0,ring[(arc+1)%n].0);
                    let hi = if hi > lo { hi } else { hi+TAU };
                    br.edge(EdgeCurve::Curve(Curve::Circle(c[k].f,c[k].r)),[lo,hi],[ring[arc].1,ring[(arc+1)%n].1])
                });
                let v = v_of(k);
                let (ua,ub) = if dir > 0. { ([s,v],[s_next,v]) } else { ([s_next,v],[s,v]) };
                out.push(Coedge {edge:e,reversed:dir < 0.,pcurve:Pcurve::Inverse {a:ua,b:ub}});
                idx = next;
                s = s_next;
                a = a_next;
            }
            if ring[idx].1 != target {
                return Err(KernelError::failed("a hull of two circles: a face's side does not end at its ruling"))
            }
            Ok(out)
        };
        let (low,high) = if flip { (1,0) } else { (0,1) };
        let mut uses = side(&mut br,low,0.,l)?;
        uses.push(ruling_use(right,l,true));
        uses.extend(side(&mut br,high,l,0.)?);
        uses.push(ruling_use(left,0.,false));
        let surface = Surface::BSpline(Frame::WORLD,Arc::new(net));
        faces.push(Face {surface,reversed:false,loops:vec![uses],name:Default::default()});
    }
    for f in faces { br.face(f); }
    br.finish_checked(tol).map_err(|e| e.saying(|e| format!("a hull of two circles not closed: {e}")))
}
