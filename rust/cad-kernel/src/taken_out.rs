//! **Rounds taken out** (#993, `taken_out`): faces taken out of a solid and the hole they leave
//! closed by the faces round it alone, each run on over the hole until it meets the next.
//!
//! `defeature::deleted` closes the same hole by an arrangement of the whole solid with whole sheets
//! run on past it, the deleted faces among them — and a round is tangent to the very faces run on, so
//! each sheet meets the round it is to replace along a touch, which no meeting reads well. Here the
//! faces taken out are left out: nothing is met with them.
//!
//! **The hole is a ring of sides.** Walking round it, each stretch of its boundary is one face's (a
//! **side**), and between two sides an edge runs up to the hole (a **spoke**). Every spoke runs on
//! into the hole along the meeting of its two faces. Where a side's two spokes meet, in the point
//! its face shares with both its neighbours, that side is closed and one spoke, its neighbours'
//! meeting, goes on from there; so on until two sides are left, which meet along what is between
//! their two spokes. A spoke stops at the first face it comes to, so which sides close, and in what
//! order, is read off the faces and never chosen. A hole that is a band (a round right round a boss)
//! has two boundaries, and is cut across between them, at a point where the two faces meet.
use std::collections::{BTreeMap,BTreeSet};

use super::nurbs::Net;
use super::geom::{around,Curve,Surface,Uv,V};
use super::query::{Located,Place};
use super::ssi::{intersect,solve3,Ssi};
use super::tolerant::Tol;
use super::topo::{Brep,Coedge,Edge,EdgeCurve,EdgeId,Editor,FaceId,Pcurve,VertexId};
use super::KernelError;
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};

/// The sine of the angle under which two faces are one smooth sheet, whose meeting is no curve their
/// own points tell.
const SMOOTH: f64 = 0.02;

mod rolled_on;

/// A side of the hole.
#[derive(Clone,Debug)]
struct Side {
    face: usize,
    /// The hole's edges on it, walked its face's way: `(loop, place)`; none where the face reaches the
    /// hole at a point alone.
    run: Vec<(usize,usize)>,
    /// Where in its loop the run stands, where it has none: after this place.
    after: Option<(usize,usize)>,
    /// The edges closing it from its first corner inward and from its last, each with whether it runs
    /// inward.
    paths: [Vec<(EdgeId,bool)>;2],
}

/// An edge running on into the hole, between the side before it and the side after.
#[derive(Clone,Debug)]
struct Spoke {
    id: usize,
    at: VertexId,
    p: V,
    /// The way it runs on, a unit vector.
    way: V,
    faces: [usize;2],
    /// The curve of the edge it runs on from, where that is a line or a circle.
    curve: Option<Curve>,
    /// Whether its two faces run smoothly into each other along it: they do not cross there but
    /// touch, and it goes where they stand level (`Filler::level`).
    smooth: bool,
    /// Whether it runs across a round, along the section where two pieces of one meet: on round that
    /// section's circle, which is its curve and lies on both.
    across: bool,
    /// How far apart its two faces may stand along it: no nearer than the file leaves them where it
    /// sets out.
    slack: f64,
}

/// Where a spoke first comes to a third face: the point, how far along, the spoke's direction there,
/// and the points it came by.
#[derive(Clone,Debug)]
struct Met { p: V,along: f64,way: V,walked: Vec<V> }

/// A surface with the last foot found on it.
#[derive(Clone)]
pub(super) struct Foot<'a> { s: &'a Surface,uv: Option<Uv> }

impl Foot<'_> {
    /// The foot of `p`, its unit normal, and how far `p` stands along it; none where the surface ends
    /// short of it.
    fn of(&mut self,p: V,tol: f64) -> Option<(V,V,f64)> {
        let uv = match self.uv { Some(h) => self.s.foot_from(p,h).unwrap_or_else(|| self.s.inverse(p)),None => self.s.inverse(p) };
        let (q,n) = (self.s.point(uv),self.s.normal(uv)?);
        let d = sub(p,q);
        let h = dot(d,n);
        if norm(sub(d,scale(n,h))) > 1e-3*h.abs()+tol { return None }
        self.uv = Some(uv);
        Some((q,n,h))
    }
}

struct Filler<'a> {
    b: &'a Brep,
    tol: f64,
    /// A length of the hole's own.
    size: f64,
    out: Editor,
    points: BTreeMap<VertexId,V>,
    ids: usize,
    seen: BTreeMap<(usize,usize,bool),Option<Met>>,
    same: BTreeMap<VertexId,VertexId>,
}

fn said(b: &Brep,f: usize) -> String { let f = &b.faces()[f]; format!("the {} face `{}`",f.surface.kind(),f.name) }

impl Filler<'_> {
    fn surface(&self,f: usize) -> &Surface { &self.b.faces()[f].surface }
    fn outward(&self,f: usize,p: V) -> Option<V> { self.b.faces()[f].outward(p) }
    fn is_same(&self,a: usize,b: usize) -> bool { a == b || super::ssi::same(self.surface(a),self.surface(b),self.tol) }

    /// `p` brought onto both faces, and the meeting's direction there (none where the two are one
    /// smooth sheet: the point then between them).
    fn onto(&self,feet: &mut [Foot;2],mut p: V) -> Option<(V,Option<V>)> {
        for turn in 0..40 {
            let (_,n,h) = feet[0].of(p,self.tol)?;
            let (_,m,k) = feet[1].of(p,self.tol)?;
            let c = dot(n,m);
            let s = 1.-c*c;
            if s < SMOOTH*SMOOTH {
                p = sub(p,scale(add(scale(n,h),scale(m,k)),0.5));
                if h.abs().max(k.abs()) <= 0.1*self.tol || turn > 6 { return (h.abs().max(k.abs()) <= 1e3*self.tol).then_some((p,None)) }
                continue
            }
            // the shortest move that puts it on both tangent planes
            let (x,y) = ((h-c*k)/s,(k-c*h)/s);
            p = sub(p,add(scale(n,x),scale(m,y)));
            if h.abs().max(k.abs()) <= 1e-3*self.tol { return Some((p,Some(unit(cross(n,m))))) }
        }
        None
    }

    /// `p` brought onto the line along which the two faces of a smooth spoke running `way` touch: where
    /// they stand level across it. Their points nearest each other say little of where that is, a
    /// touch being flat; their normals, which turn past each other there, say it as well as any
    /// crossing is said. None where they stand off each other.
    fn level(&self,feet: &mut [Foot;2],mut p: V,way: V,slack: f64) -> Option<V> {
        let tilt = |feet: &mut [Foot;2],p: V| -> Option<(f64,V,V,f64)> {
            let (_,n,h) = feet[0].of(p,self.tol)?;
            let (_,m,k) = feet[1].of(p,self.tol)?;
            Some((dot(cross(n,m),way),sub(p,scale(add(scale(n,h),scale(m,k)),0.5)),unit(cross(n,way)),h-k))
        };
        let e = 1e-4*self.size;
        for _ in 0..40 {
            let (f,q,y,apart) = tilt(feet,p)?;
            let g = tilt(&mut feet.clone(),add(q,scale(y,e)))?.0;
            let l = tilt(&mut feet.clone(),sub(q,scale(y,e)))?.0;
            let rate = (g-l)/(2.*e);
            if !(rate.abs() > 1e-6/self.size) { return None }
            let s = (-f/rate).clamp(-0.1*self.size,0.1*self.size);
            p = add(q,scale(y,s));
            if s.abs() <= 1e-2*self.tol { return (apart.abs() <= slack).then_some(p) }
        }
        None
    }
    /// `p` brought onto `spoke`, near where it runs `way`, and its direction there where that is said.
    fn settle(&self,spoke: &Spoke,feet: &mut [Foot;2],p: V,way: V) -> Option<(V,Option<V>)> {
        // (an edge parting a face from itself, or from the same surface: any line over it will do)
        if self.is_same(spoke.faces[0],spoke.faces[1]) { return feet[0].of(p,self.tol).map(|(q,_,_)| (q,None)) }
        if spoke.smooth { self.level(feet,p,way,spoke.slack).map(|p| (p,None)) } else { self.onto(feet,p) }
    }

    /// `spoke` walked on until `stop` says (given each point and the one before it), its points.
    fn walk(&self,spoke: &Spoke,far: f64,stop: &mut dyn FnMut(&[V],V) -> bool) -> Vec<V> {
        let mut pts = vec![spoke.p];
        let mut way = spoke.way;
        let mut gone = 0.;
        let (least,most) = (1e-5*self.size,self.size/12.);
        let mut h = self.size/25.;
        let mut feet = spoke.faces.map(|f| Foot {s:self.surface(f),uv:None});
        let one = self.is_same(spoke.faces[0],spoke.faces[1]);
        while gone < far && pts.len() < 4000 {
            let p = *pts.last().unwrap();
            let next = if let (true,Some(c)) = (one || spoke.across,&spoke.curve) {
                // a seam: its own curve run on, once round at most
                if matches!(c,Curve::Circle(_,r) if gone > 1.9*std::f64::consts::PI*r) { break }
                let t = c.inverse(p);
                let (_,d) = c.d1(t);
                let sense = if dot(d,way) < 0. { -1. } else { 1. };
                let q = c.point(t+sense*h/norm(d));
                // (across a round as long as both its pieces have it)
                let on = one || { let mut tried = feet.clone(); tried.iter_mut().all(|f| f.of(q,self.tol).is_some_and(|x| x.2.abs() <= spoke.slack)) };
                on.then(|| (q,scale(unit(c.d1(c.inverse(q)).1),sense)))
            } else {
                let mut tried = feet.clone();
                self.settle(spoke,&mut tried,add(p,scale(way,h)),way).map(|(q,d)| {
                    // (where the faces do not say: the chord's, turned on as much again as it turned)
                    let d = d.unwrap_or_else(|| { let c = unit(sub(q,p)); unit(sub(scale(c,2.*dot(c,way)),way)) });
                    feet = tried;
                    (q,if dot(d,way) < 0. { scale(d,-1.) } else { d })
                })
            };
            let Some((q,w)) = next.filter(|(q,w)| { let l = distance(*q,p); l > 0.3*h && l < 2.*h && dot(*w,way) > 0.98 && dot(sub(*q,p),way) > 0. })
                else { h *= 0.5; if h < least { break } continue };
            gone += distance(p,q);
            pts.push(q);
            way = w;
            if stop(&pts,way) { break }
            h = (h*1.4).min(most);
        }
        pts
    }

    /// Where `spoke` first goes through face `third`, or (`touching`) first touches it on the way.
    fn met(&mut self,spoke: &Spoke,third: usize,touching: bool) -> Option<Met> {
        if let Some(m) = self.seen.get(&(spoke.id,third,touching)) { return m.clone() }
        let found = self.meeting(spoke,third,touching);
        self.seen.insert((spoke.id,third,touching),found.clone());
        found
    }
    fn meeting(&self,spoke: &Spoke,third: usize,touching: bool) -> Option<Met> {
        if spoke.faces.iter().any(|&f| self.is_same(f,third)) { return None }
        let mut foot = Foot {s:self.surface(third),uv:None};
        let mut before = foot.of(spoke.p,self.tol).map(|x| x.2);
        if before.is_some_and(|h| h.abs() <= 10.*self.tol) { return Some(Met {p:spoke.p,along:0.,way:spoke.way,walked:vec![spoke.p]}) }
        let mut crossed: Option<(f64,f64)> = None;
        let mut touched = None;
        let mut rate: Option<f64> = None;
        let mut last = spoke.way;
        let mut way = spoke.way;
        let mut pts = self.walk(spoke,30.*self.size,&mut |pts,w| {
            last = way; way = w;
            let q = *pts.last().unwrap();
            let here = foot.of(q,self.tol);
            let h = here.map(|x| x.2);
            if let (Some(a),Some(b)) = (before,h) { if a*b <= 0. { if !touching { crossed = Some((a,b)); } return true } }
            before = h;
            // or touches it, coming up to it and away again: where it runs level with it
            let g = here.map(|x| dot(x.1,w));
            if let (Some(a),Some(b),Some(h)) = (rate,g,h) {
                if touching && a*b < 0. && a*h < 0. {
                    if let Some(p) = self.touch(spoke,pts[pts.len()-2],q,a,&foot) { touched = Some(p); return true }
                }
            }
            rate = g;
            false
        });
        if let Some(p) = touched {
            pts.pop();
            if pts.len() > 1 && distance(p,*pts.last().unwrap()) <= self.tol { pts.pop(); }
            pts.push(p);
            return Some(Met {p,along:pts.windows(2).map(|w| distance(w[0],w[1])).sum(),way:unit(add(last,way)),walked:pts})
        }
        let (mut a,mut b) = crossed?;
        // between the last two points, halved and drawn in on the meeting itself
        let (p,q) = (pts[pts.len()-2],pts[pts.len()-1]);
        let one = self.is_same(spoke.faces[0],spoke.faces[1]);
        let mut feet = spoke.faces.map(|f| Foot {s:self.surface(f),uv:None});
        let (mut lo,mut hi) = (0.,1.);
        let mut x = q;
        for i in 0..80 {
            let k = if i%3 == 2 { 0.5*(lo+hi) } else { lo+(hi-lo)*(a/(a-b)) };
            let y = add(p,scale(sub(q,p),k));
            x = if let (true,Some(c)) = (one || spoke.across,&spoke.curve) { c.point(c.inverse(y)) } else { self.settle(spoke,&mut feet,y,unit(sub(q,p)))?.0 };
            let h = foot.of(x,self.tol)?.2;
            if h.abs() <= 1e-2*self.tol { break }
            if (h > 0.) == (a > 0.) { lo = k; a = h } else { hi = k; b = h }
            if hi-lo < 1e-15 { break }
        }
        if foot.of(x,self.tol)?.2.abs() > 10.*self.tol { return None }
        let mut walked = pts[..pts.len()-1].to_vec();
        if distance(x,*walked.last().unwrap()) > self.tol || walked.len() == 1 { walked.push(x) } else { *walked.last_mut().unwrap() = x }
        Some(Met {p:x,along:walked.windows(2).map(|w| distance(w[0],w[1])).sum(),way:unit(add(last,way)),walked})
    }

    /// The point between `p` and `q` on `spoke` where it runs level with the face `foot` is on, its rate
    /// towards it at `p` being `a`; none where it stands off the face there. (The rate is what is
    /// sought: it goes through nothing at a touch, where the height only comes near it.)
    fn touch(&self,spoke: &Spoke,p: V,q: V,a: f64,foot: &Foot) -> Option<V> {
        let mut feet = spoke.faces.map(|f| Foot {s:self.surface(f),uv:None});
        let mut foot = foot.clone();
        let along = unit(sub(q,p));
        let (mut lo,mut hi) = (0.,1.);
        let mut at = None;
        for _ in 0..50 {
            let k = 0.5*(lo+hi);
            let y = add(p,scale(sub(q,p),k));
            let (x,d) = match &spoke.curve {
                Some(c) => { let t = c.inverse(y); (c.point(t),Some(unit(c.d1(t).1))) }
                None => self.settle(spoke,&mut feet,y,along)?,
            };
            let d = d.unwrap_or(along);
            let d = if dot(d,along) < 0. { scale(d,-1.) } else { d };
            let (_,m,h) = foot.of(x,self.tol)?;
            at = Some((x,h));
            if (dot(m,d) > 0.) == (a > 0.) { lo = k } else { hi = k }
        }
        at.filter(|x| x.1.abs() <= spoke.slack).map(|x| x.0)
    }

    /// Where `spoke` comes to `p`, which a neighbour of it found.
    fn passes(&self,spoke: &Spoke,p: V) -> Option<Met> {
        if distance(spoke.p,p) <= 10.*self.tol { return Some(Met {p,along:0.,way:spoke.way,walked:vec![spoke.p]}) }
        let mut at = None;
        let mut w = spoke.way;
        let pts = self.walk(spoke,30.*self.size,&mut |pts,way| {
            let [a,b] = [pts[pts.len()-2],pts[pts.len()-1]];
            let d = sub(b,a);
            let k = dot(sub(p,a),d)/dot(d,d);
            if (-1e-9..=1.).contains(&k) && distance(p,add(a,scale(d,k))) <= 0.05*norm(d)+10.*self.tol { at = Some(()); w = way; return true }
            false
        });
        at?;
        let mut walked = pts[..pts.len()-1].to_vec();
        if walked.len() > 1 && distance(p,*walked.last().unwrap()) <= self.tol { walked.pop(); }
        walked.push(p);
        Some(Met {p,along:walked.windows(2).map(|w| distance(w[0],w[1])).sum(),way:w,walked})
    }

    fn vertex(&mut self,p: V) -> VertexId { let v = self.out.vertex(p); self.points.insert(v,p); v }
    fn root(&self,mut v: VertexId) -> VertexId { while let Some(&w) = self.same.get(&v) { v = w } v }

    /// The edge `spoke` leaves by `walked`, from vertex `v[0]` to `v[1]`; and whether it runs
    /// so. None where it has no length.
    fn edge(&mut self,spoke: &Spoke,walked: &[V],v: [VertexId;2]) -> Result<Option<(EdgeId,bool)>,KernelError> {
        let (faces,along) = (spoke.faces,spoke.curve.as_ref());
        let (p,q) = (walked[0],*walked.last().unwrap());
        let closed = v[0] == v[1];
        if !closed && walked.len() < 3 && distance(p,q) <= 10.*self.tol { self.join(v); return Ok(None) }
        if closed && walked.len() < 3 { return Ok(None) }
        let mid = walked[walked.len()/2];
        let holds = |c: &Curve,bar: f64| walked.iter().all(|&x| distance(c.point(c.inverse(x)),x) <= bar);
        let exact = along.filter(|c| !closed && holds(c,2.*self.tol)).cloned().or_else(|| {
            if self.is_same(faces[0],faces[1]) { return None }
            let Ssi::Curves(cs) = intersect(self.surface(faces[0]),self.surface(faces[1]),self.tol) else { return None };
            cs.into_iter().find(|c| holds(c,2.*self.tol))
        });
        if let Some(c) = exact {
            let on = |t: f64| c.point(t);
            let _ = on;
            let (_,d) = c.d1(c.inverse(p));
            let first = walked[1];
            let fwd = dot(d,sub(if walked.len() > 2 { first } else { q },p)) > 0.;
            let (x,y,w) = if fwd { (p,q,v) } else { (q,p,[v[1],v[0]]) };
            let t0 = c.inverse(x);
            let t1 = match c.period() { Some(per) => { let t = around(c.inverse(y),t0,per); if closed { t0+per } else { t } },None => c.inverse(y) };
            if t1 > t0 { return Ok(Some((self.out.edge(EdgeCurve::Curve(c),[t0,t1],w),fwd))) }
        }
        let feet = || faces.map(|f| Foot {s:self.surface(f),uv:None});
        let chain: Vec<([f64;3],V)> = walked.iter().map(|&p| (p,p)).collect();
        let c = super::meeting::laid_through(chain,&|x| {
            // (its way there the chord's of the walk nearest it)
            let i = (0..walked.len()-1).min_by(|&i,&j| { let d = |i: usize| distance(x,scale(add(walked[i],walked[i+1]),0.5)); d(i).total_cmp(&d(j)) })?;
            self.settle(spoke,&mut feet(),x,unit(sub(walked[i+1],walked[i]))).map(|(p,_)| (p,p))
        },Tol::new(self.tol))
            .or_else(|| (walked.len() == 2 && distance(p,q) > 0.).then(|| Curve::Line {p,d:unit(sub(q,p))}))
            .ok_or_else(|| KernelError::failed(format!("no curve is laid along the meeting of {} and {} by {mid:?}",said(self.b,faces[0]),said(self.b,faces[1]))))?;
        let t = match &c { Curve::Line {..} => [0.,distance(p,q)],_ => super::geom::curve_domain(&c).expect("a bounded curve") };
        Ok(Some((self.out.edge(EdgeCurve::Curve(c),t,v),true)))
    }
    fn join(&mut self,v: [VertexId;2]) {
        let [a,b] = v.map(|v| self.root(v));
        if a != b { let (keep,gone) = if a < b { (a,b) } else { (b,a) }; self.same.insert(gone,keep); }
    }

    /// The hole's `sides` closed, `spokes[k]` between side `k-1` and side `k`; every side as it is left.
    fn close(&mut self,sides: Vec<Side>,mut spokes: Vec<Spoke>) -> Result<Vec<Side>,KernelError> {
        let mut done: Vec<Side> = sides;
        let mut ring: Vec<usize> = (0..done.len()).collect();
        while ring.len() > 2 {
            let n = ring.len();
            let face = |r: &[usize],d: &[Side],i: usize| d[r[i%n]].face;
            // each side whose two spokes meet, neither having come to another face before
            let mut meet: Vec<(f64,usize,Met,Met)> = Vec::new();
            for i in 0..n {
                let (l,r) = (spokes[i].clone(),spokes[(i+1)%n].clone());
                let (before,after) = (face(&ring,&done,i+n-1),face(&ring,&done,i+1));
                // (gone through first; where neither goes through, touched)
                let mut both = None;
                for touching in [false,true] {
                    both = match (self.met(&l,after,touching),self.met(&r,before,touching)) {
                        (Some(a),Some(b)) => (distance(a.p,b.p) <= l.slack.max(r.slack)).then_some((a,b)),
                        (Some(a),None) => self.passes(&r,a.p).map(|b| (a,b)),
                        (None,Some(b)) => self.passes(&l,b.p).map(|a| (a,b)),
                        _ => None,
                    };
                    if both.is_some() { break }
                }
                let Some((ml,mr)) = both else { continue };
                let slack = l.slack.max(r.slack);
                // (one it sets out on is not come to)
                let sooner = |x: Option<Met>,m: &Met| x.is_some_and(|x| x.along > 0. && x.along < m.along-slack);
                if n > 3 && (sooner(self.met(&l,face(&ring,&done,i+n-2),false),&ml) || sooner(self.met(&r,face(&ring,&done,i+2),false),&mr)) { continue }
                let far = ml.along.max(mr.along);
                meet.push((far,i,ml,mr));
            }
            // the nearest first, the next where the two faces then side by side do not meet from there
            meet.sort_by(|a,b| a.0.total_cmp(&b.0));
            let mut flat = None;
            let mut best = None;
            for (_,i,ml,mr) in meet {
                let faces = [face(&ring,&done,i+n-1),face(&ring,&done,i+1)];
                match self.leaves(faces,[&ml,&mr],i,&spokes)? { Some(d) => { best = Some((i,ml,mr,d)); break } None => { flat.get_or_insert(faces); } }
            }
            let Some((i,ml,mr,way)) = best else {
                if let Some(f) = flat { return Err(KernelError::failed(format!("{} and {}, run on, meet too nearly flat",said(self.b,f[0]),said(self.b,f[1])))) }
                return Err(KernelError::failed(format!("the faces round it, run on over it, do not close: {} of them left, no two of whose edges meet ({})",
                    n,ring.iter().map(|&k| said(self.b,done[k].face)).collect::<Vec<_>>().join(", "))))
            };
            let (l,r) = (spokes[i].clone(),spokes[(i+1)%n].clone());
            let (p,s,x) = (ring[(i+n-1)%n],ring[i],ring[(i+1)%n]);
            let at = if ml.along == 0. { l.at } else if mr.along == 0. { r.at } else { self.vertex(ml.p) };
            for (spoke,m,inner,outer) in [(&l,&ml,(s,0),(p,1)),(&r,&mr,(x,0),(s,1))] {
                let e = if self.root(spoke.at) == self.root(at) { None } else { self.edge(spoke,&m.walked,[spoke.at,at])? };
                if m.along == 0. { self.join([spoke.at,at]); }
                if let Some(e) = e { done[inner.0].paths[inner.1].push(e); done[outer.0].paths[outer.1].push(e); }
            }
            // the spoke going on, between the sides either side of the one closed
            let faces = [done[p].face,done[x].face];
            let mut keep = spokes.clone();
            self.ids += 1;
            let next = Spoke {id:self.ids,at,p:ml.p,way:way.0,faces,curve:None,smooth:way.1,across:false,slack:l.slack.max(r.slack)};
            keep[i] = next;
            keep.remove((i+1)%n);
            // (the ring turned with it where the side after was the first)
            if i+1 == n { let last = keep.pop().unwrap(); keep.insert(0,last); ring.remove(i); }
            else { ring.remove(i); }
            spokes = keep;
        }
        if ring.len() == 2 {
            let (a,b) = (spokes[0].clone(),spokes[1].clone());
            let (s,t) = (ring[0],ring[1]);
            let whole = a.at == b.at && a.p == b.p && dot(a.way,b.way) < 0.;
            if !whole && distance(a.p,b.p) <= 10.*self.tol { self.join([a.at,b.at]); return Ok(done) }
            let m = if whole { self.round(&a) } else { self.passes(&a,b.p) }.ok_or_else(|| KernelError::failed(format!(
                "{} and {}, run on, do not meet all along it",said(self.b,done[s].face),said(self.b,done[t].face))))?;
            if let Some(e) = self.edge(&a,&m.walked,[a.at,b.at])? {
                done[s].paths[0].push(e);
                done[t].paths[1].push(e);
            }
        }
        Ok(done)
    }

    /// The way the spoke between `faces` leaves the corner where spokes `i` and the next one meet, `met`
    /// each one's way there: along the faces' meeting, away from the edges just closed. None where they
    /// touch there and do not meet.
    fn leaves(&self,faces: [usize;2],met: [&Met;2],i: usize,spokes: &[Spoke]) -> Result<Option<(V,bool)>,KernelError> {
        let n = spokes.len();
        let t = met[0].p;
        let (Some(a),Some(b)) = (self.outward(faces[0],t),self.outward(faces[1],t)) else {
            return Err(KernelError::failed("a face run on has no normal where it is met"))
        };
        let d = cross(a,b);
        if norm(d) < SMOOTH && !self.is_same(faces[0],faces[1]) { return Ok(self.born(faces,t,a,[met[0].way,met[1].way])) }
        // on from the corner, into each face the way it lies from the edge just closed
        let d = unit(d);
        // (along an edge just closed where it lies in line with it)
        let lies = |across: V,way: V| { let s = dot(d,across); if s.abs() < 1e-3 { dot(d,way) } else { s } };
        let into = [lies(cross(a,scale(met[0].way,-1.)),met[0].way),lies(cross(b,met[1].way),met[1].way)];
        let turn = if into[0]*into[1] > 0. { into[0] }
            else if n == 3 { dot(d,sub(spokes[(i+n-1)%n].p,t)) }
            else { let c = spokes.iter().enumerate().filter(|(k,_)| *k != i && *k != (i+1)%n).fold([0.;3],|c,(_,s)| add(c,sub(s.p,t))); dot(d,c) };
        Ok(Some((if turn < 0. { scale(d,-1.) } else { d },false)))
    }

    /// **The way two faces' meeting leaves a point they are tangent at**, `n` their normal there: of
    /// the ways round the point along which they stand level a short way out, as two pipes' mitre
    /// leaves the flat both touch, the one nearest the middle of the hole,
    /// which lies between the edges run on to it `ways`. None where they part everywhere.
    fn born(&self,faces: [usize;2],p: V,n: V,ways: [V;2]) -> Option<(V,bool)> {
        // the hole's own angle there, from the edge into the first face round to the edge into the second
        // (more than half a turn, or less where the face between has a corner turned in)
        let back = scale(ways[0],-1.);
        let u = unit(sub(back,scale(n,dot(back,n))));
        let v = scale(ways[1],-1.);
        let w = cross(n,u);
        let mut open = dot(v,w).datan2(dot(v,u)).rem_euclid(2.*std::f64::consts::PI);
        if open < 1e-3 { open = 2.*std::f64::consts::PI }
        let x = add(scale(u,(0.5*open).dcos()),scale(w,(0.5*open).dsin()));
        let y = cross(n,x);
        let r = self.size/25.;
        // how far one stands above the other, on the normal through the point `r` out
        let apart = |a: f64| -> Option<f64> {
            let q = add(p,scale(add(scale(x,a.dcos()),scale(y,a.dsin())),r));
            let h = faces.map(|f| { let mut foot = Foot {s:self.surface(f),uv:None}; foot.of(q,self.tol).map(|(_,m,h)| h*dot(m,n).signum()) });
            Some(h[0]?-h[1]?)
        };
        const TURNS: usize = 90;
        let step = 0.5*open.min(std::f64::consts::PI)/TURNS as f64;
        // from the middle outward, either way
        let mut best: Option<f64> = None;
        for sense in [1.,-1.] {
            let mut before = apart(0.);
            for k in 1..=TURNS {
                let a = sense*step*k as f64;
                let now = apart(a);
                if let (Some(u),Some(v)) = (before,now) { if u*v <= 0. && u != v {
                    let (mut lo,mut hi,mut fu) = (a-sense*step,a,u);
                    for _ in 0..50 { let m = 0.5*(lo+hi); let Some(f) = apart(m) else { break }; if f*fu > 0. { lo = m; fu = f } else { hi = m } }
                    let at = 0.5*(lo+hi);
                    if best.is_none_or(|b| at.abs() < b.abs()) { best = Some(at) }
                    break
                } }
                before = now;
            }
        }
        // or lie along each other that way, a wall and the round it runs into: least apart, and no more
        // than the faces are known to
        let smooth = best.is_none();
        if smooth {
            let gap = |a: f64| apart(a).map_or(f64::INFINITY,f64::abs);
            let at = (-(TURNS as i64)..=TURNS as i64).map(|k| step*k as f64).filter(|&a| gap(a) <= gap(a-step) && gap(a) <= gap(a+step));
            best = at.map(|a| {
                let (mut lo,mut hi) = (a-step,a+step);
                for _ in 0..60 { let (u,v) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.); if gap(u) <= gap(v) { hi = v } else { lo = u } }
                0.5*(lo+hi)
            }).filter(|&a| gap(a) <= 1e2*self.tol).min_by(|a,b| a.abs().total_cmp(&b.abs()));
        }
        best.map(|a| (add(scale(x,a.dcos()),scale(y,a.dsin())),smooth))
    }

    /// `spoke` walked until it comes round to where it set out.
    fn round(&self,spoke: &Spoke) -> Option<Met> {
        let mut back = false;
        let mut pts = self.walk(spoke,100.*self.size,&mut |pts,_| {
            let [a,b] = [pts[pts.len()-2],pts[pts.len()-1]];
            let d = sub(b,a);
            let k = dot(sub(spoke.p,a),d)/dot(d,d);
            back = pts.len() > 4 && (0. ..=1.).contains(&k) && distance(spoke.p,add(a,scale(d,k))) <= 0.05*norm(d)+10.*self.tol;
            back
        });
        if !back { return None }
        pts.pop();
        if distance(*pts.last().unwrap(),spoke.p) < 0.2*distance(pts[0],pts[1]) { pts.pop(); }
        pts.push(spoke.p);
        Some(Met {p:spoke.p,along:pts.windows(2).map(|w| distance(w[0],w[1])).sum(),way:spoke.way,walked:pts})
    }
}

/// **`solid` with the rounds `faces` taken out** (the module's account), to `tol`.
pub fn taken_out(solid: &Brep,faces: &[usize],tol: f64) -> Result<Brep,KernelError> {
    let gone: BTreeSet<usize> = faces.iter().copied().collect();
    if let Some(&f) = gone.iter().find(|&&f| f >= solid.faces().len()) {
        return Err(KernelError::failed(format!("there is no face {f} to take out: the solid has {}",solid.faces().len())))
    }
    // each connected lot of them its own hole
    let mut left = gone.clone();
    let mut holes: Vec<BTreeSet<usize>> = Vec::new();
    while let Some(f) = left.pop_first() {
        let mut lot = BTreeSet::from([f]);
        let mut todo = vec![f];
        while let Some(x) = todo.pop() {
            for c in solid.faces()[x].loops.iter().flatten() { for u in solid.edge_uses(c.edge) {
                let g = u.face.index();
                if left.remove(&g) { lot.insert(g); todo.push(g); }
            } }
        }
        holes.push(lot);
    }
    let mut b = solid.clone();
    // (each hole's faces told in the solid as it then is, those before it gone)
    let mut taken: Vec<usize> = Vec::new();
    for lot in &holes {
        let now: BTreeSet<usize> = lot.iter().map(|&f| f-taken.iter().filter(|&&g| g < f).count()).collect();
        b = one_hole(&b,&now,tol)?;
        taken.extend(lot);
    }
    Ok(b)
}

fn one_hole(given: &Brep,gone: &BTreeSet<usize>,tol: f64) -> Result<Brep,KernelError> {
    let rim: Vec<V> = gone.iter().flat_map(|&f| given.faces()[f].loops.iter().flatten()).flat_map(|c| {
        let e = &given.edges()[c.edge.index()];
        (0..=8).map(move |k| e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,given.vertices()))
    }).collect();
    let mut bounds = super::geom::EMPTY;
    for &p in &rim { super::geom::include(&mut bounds,p); }
    let size = distance(bounds.0,bounds.1);
    let named = gone.iter().map(|&f| said(given,f)).collect::<Vec<_>>().join(", ");
    let failed = |e: KernelError| e.saying(|e| format!("{named} cannot be taken out: {e}"));
    // the faces round it that are nets, run on past their edges
    let b = nets_run_on(given,gone,size,tol);
    let b = &b;
    let on_hole = |e: EdgeId| { let u = b.edge_uses(e); u.iter().any(|u| gone.contains(&u.face.index())) && u.iter().any(|u| !gone.contains(&u.face.index())) };
    // the hole's boundary, by the kept faces' uses of it
    let mut unused: BTreeSet<(usize,usize,usize)> = b.faces().iter().enumerate().filter(|(f,_)| !gone.contains(f))
        .flat_map(|(f,face)| face.loops.iter().enumerate().flat_map(move |(l,lp)| (0..lp.len()).map(move |k| (f,l,k))))
        .filter(|&(f,l,k)| on_hole(b.faces()[f].loops[l][k].edge)).collect();
    // the next of a loop's edges, past any of no length (a pole)
    let fan = |f: usize,l: usize,k: usize| {
        let lp = &b.faces()[f].loops[l];
        (1..=lp.len()).map(|i| (k+i)%lp.len()).find(|&i| !matches!(b.edges()[lp[i].edge.index()].curve,EdgeCurve::Degenerate)).unwrap_or(k)
    };
    let mut rings: Vec<(Vec<Side>,Vec<Option<(EdgeId,VertexId)>>)> = Vec::new();
    while let Some(&start) = unused.first() {
        // set out from the start of a stretch, where the edge before is not of the same one
        let (f,l,k) = start;
        let lp = &b.faces()[f].loops[l];
        let mut k0 = k;
        while on_hole(lp[(k0+lp.len()-1)%lp.len()].edge) { k0 = (k0+lp.len()-1)%lp.len(); if k0 == k { break } }
        let first = (f,l,k0);
        let mut at = first;
        let mut sides: Vec<Side> = Vec::new();
        let mut spokes: Vec<Option<(EdgeId,VertexId)>> = Vec::new();
        loop {
            let (f,l,mut k) = at;
            let lp = &b.faces()[f].loops[l];
            let mut run = Vec::new();
            while on_hole(lp[k].edge) && unused.remove(&(f,l,k)) { run.push((l,k)); k = fan(f,l,k); }
            if run.is_empty() { return Err(failed(KernelError::failed("the hole's boundary does not close"))) }
            let whole = run.len() == lp.len();
            sides.push(Side {face:f,run,after:None,paths:Default::default()});
            if whole { spokes.push(None); break }
            // on round the vertex the stretch ends at, face by face, to the next of the hole's edges
            let v = b.ends(&lp[k])[0];
            let (mut cf,mut cl,mut ck) = (f,l,k);
            let mut turns = 0;
            loop {
                let e = b.faces()[cf].loops[cl][ck].edge;
                spokes.push(Some((e,v)));
                let u = b.edge_uses(e).iter().find(|u| !(u.face.index() == cf && u.lp == cl && u.at == ck)).copied()
                    .ok_or_else(|| failed(KernelError::failed("an edge at the hole has one face alone")))?;
                (cf,cl) = (u.face.index(),u.lp);
                let next = fan(cf,cl,u.at);
                if on_hole(b.faces()[cf].loops[cl][next].edge) { ck = next; break }
                sides.push(Side {face:cf,run:Vec::new(),after:Some((cl,u.at)),paths:Default::default()});
                ck = next;
                turns += 1;
                if turns > 64 { return Err(failed(KernelError::failed("the faces round a corner of the hole do not close"))) }
            }
            at = (cf,cl,ck);
            if at == first { break }
        }
        // (`spokes[k]` before side `k`)
        spokes.rotate_right(1);
        rings.push((sides,spokes));
    }
    let mut fill = Filler {b,tol,size,out:b.clone().edit(),points:BTreeMap::new(),ids:0,seen:BTreeMap::new(),same:BTreeMap::new()};
    let spoke = |fill: &mut Filler,k: Option<(EdgeId,VertexId)>,faces: [usize;2]| -> Spoke {
        let (e,v) = k.expect("a side with an edge up to the hole");
        let ed: &Edge = &b.edges()[e.index()];
        let end = usize::from(ed.v[1] == v);
        let EdgeCurve::Curve(c) = &ed.curve else { unreachable!("an edge of no length reaches no hole") };
        let way = scale(unit(c.d1(ed.t[end]).1),if end == 1 { 1. } else { -1. });
        fill.ids += 1;
        let line = matches!(c,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..));
        // smooth all along the part of it nearest the hole
        let smooth = !fill.is_same(faces[0],faces[1]) && [0.,0.2,0.4].iter().all(|k| {
            let p = c.point(ed.t[end]+(ed.t[1-end]-ed.t[end])*k);
            matches!((fill.outward(faces[0],p),fill.outward(faces[1],p)),(Some(n),Some(m)) if norm(cross(n,m)) < SMOOTH)
        });
        let p = b[v].p;
        // what the file leaves between the two there, where that is no more than a file may
        let apart = faces.map(|f| Foot {s:fill.surface(f),uv:None}.of(p,1e-3*size).map_or(0.,|x| x.2.abs()));
        let slack = (4.*apart[0].max(apart[1])).min(super::sound::LOOSE*given.size()).max(1e2*tol);
        let ring = smooth.then(|| section(&|k| c.point(ed.t[end]+(ed.t[1-end]-ed.t[end])*k),slack)).flatten()
            .filter(|c| faces.iter().all(|&f| { let mut foot = Foot {s:fill.surface(f),uv:None};
                let Curve::Circle(_,r) = c else { return false };
                let (t,d) = (c.inverse(p),dot(c.d1(c.inverse(p)).1,way));
                (1..=4).all(|i| foot.of(c.point(t+d.signum()*0.02*i as f64),tol).is_some_and(|x| x.2.abs() <= slack.min(1e-3*r))) }));
        let across = ring.is_some();
        Spoke {id:fill.ids,at:v,p,way,faces,curve:if across { ring } else { line.then(|| c.clone()) },smooth,across,slack}
    };
    let (sides,spokes): (Vec<Side>,Vec<Spoke>) = match rings.len() {
        1 => {
            let (sides,ends) = rings.pop().unwrap();
            let n = sides.len();
            if n < 2 { return Err(failed(KernelError::failed(format!("only {} is round them, and does not close over them",said(b,sides[0].face))))) }
            if ends.iter().any(|e| e.is_none()) { return Err(failed(KernelError::failed("a face round them has no edge up to them"))) }
            let spokes = (0..n).map(|k| spoke(&mut fill,ends[k],[sides[(k+n-1)%n].face,sides[k].face])).collect();
            (sides,spokes)
        }
        2 => cut_across(&mut fill,rings,&spoke).map_err(failed)?,
        n => return Err(failed(KernelError::failed(format!("the hole they leave has {n} boundaries")))),
    };
    let closed = fill.close(sides,spokes).map_err(failed)?;
    finished(given,b,fill,closed,gone).map_err(failed)
}

/// **A band cut across**: from the middle of an edge of one of its boundaries to the nearest point of
/// the other, the point where the two faces there meet in the plane square to the edge, a spoke going
/// each way from it.
fn cut_across(fill: &mut Filler,mut rings: Vec<(Vec<Side>,Vec<Option<(EdgeId,VertexId)>>)>,
    spoke: &dyn Fn(&mut Filler,Option<(EdgeId,VertexId)>,[usize;2]) -> Spoke) -> Result<(Vec<Side>,Vec<Spoke>),KernelError> {
    let b = fill.b;
    let far = rings.pop().unwrap();
    let near = rings.pop().unwrap();
    let edge = |s: &Side,k: usize| { let (l,c) = s.run[k]; &b.faces()[s.face].loops[l][c] };
    let length = |c: &Coedge| { let e = &b.edges()[c.edge.index()]; (0..8).map(|k| distance(e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,b.vertices()),
        e.point(e.t[0]+(e.t[1]-e.t[0])*(k+1) as f64/8.,b.vertices()))).sum::<f64>() };
    // the longest edge's middle, where the round is most itself
    let mut places: Vec<(f64,usize,usize)> = near.0.iter().enumerate().flat_map(|(s,side)| (0..side.run.len()).map(move |k| (s,k)))
        .map(|(s,k)| (length(edge(&near.0[s],k)),s,k)).collect();
    places.sort_by(|a,b| b.0.total_cmp(&a.0).then((a.1,a.2).cmp(&(b.1,b.2))));
    for &(_,s,k) in places.iter().take(4) {
        let c = edge(&near.0[s],k);
        let e = &b.edges()[c.edge.index()];
        let EdgeCurve::Curve(cu) = &e.curve else { continue };
        let (p,d) = cu.d1(0.5*(e.t[0]+e.t[1]));
        let tau = scale(unit(d),if c.reversed { -1. } else { 1. });
        // the nearest point across, in the section
        let mut across: Option<(f64,usize,usize,V)> = None;
        for (i,side) in far.0.iter().enumerate() { for j in 0..side.run.len() {
            let e = &b.edges()[edge(side,j).edge.index()];
            let at = |t: f64| e.point(t,b.vertices());
            let mut best = (f64::INFINITY,e.t[0]);
            for m in 0..=64 { let t = e.t[0]+(e.t[1]-e.t[0])*m as f64/64.; let d = distance(at(t),p); if d < best.0 { best = (d,t) } }
            let mut h = (e.t[1]-e.t[0])/64.;
            for _ in 0..30 { for t in [best.1-h,best.1+h] { if t >= e.t[0] && t <= e.t[1] { let d = distance(at(t),p); if d < best.0 { best = (d,t) } } } h *= 0.6; }
            if across.is_none_or(|a| best.0 < a.0) { across = Some((best.0,i,j,at(best.1))) }
        } }
        let Some((_,i,j,q)) = across else { continue };
        let (fa,fb) = (near.0[s].face,far.0[i].face);
        let (Some(na),Some(nb)) = (fill.outward(fa,p),fill.outward(fb,q)) else { continue };
        if norm(cross(na,nb)) < SMOOTH || norm(cross(cross(na,nb),tau)) > 0.9*norm(cross(na,nb)) { continue }
        let mut x = solve3([na,nb,tau],[dot(na,p),dot(nb,q),dot(tau,p)]);
        let mut feet = [fa,fb].map(|f| Foot {s:fill.surface(f),uv:None});
        let mut settled = false;
        for _ in 0..40 {
            let (Some((_,n,h)),Some((_,m,k))) = (feet[0].of(x,fill.tol),feet[1].of(x,fill.tol)) else { break };
            let dx = solve3([n,m,tau],[-h,-k,dot(tau,sub(p,x))]);
            if !dx.iter().all(|v| v.is_finite()) || norm(dx) > 4.*fill.size { break }
            x = add(x,dx);
            if norm(dx) <= 1e-3*fill.tol { settled = true; break }
        }
        if !settled { continue }
        let Some((_,Some(way))) = fill.onto(&mut feet,x) else { continue };
        let way = if dot(way,tau) < 0. { scale(way,-1.) } else { way };
        // each boundary opened at its cut: the rest of the cut side's run first, its start last
        let opened = |(sides,ends): &(Vec<Side>,Vec<Option<(EdgeId,VertexId)>>),s: usize,k: usize| {
            let n = sides.len();
            let mut out: Vec<Side> = (0..n).map(|i| sides[(s+i)%n].clone()).collect();
            let mut between: Vec<Option<(EdgeId,VertexId)>> = (1..n).map(|i| ends[(s+i)%n]).collect();
            if ends[s].is_some() {
                // (the edge cut goes whole with the first part)
                let run = out[0].run.clone();
                out.push(Side {face:out[0].face,run:run[..=k].to_vec(),after:None,paths:Default::default()});
                out[0].run = run[k+1..].to_vec();
                if out[0].run.is_empty() { out[0].after = Some(run[k]); }
                between.push(ends[s]);
            }
            (out,between)
        };
        let (mut sides,mut between) = opened(&near,s,k);
        let (more,then) = opened(&far,i,j);
        let at = fill.vertex(x);
        let mut spokes = Vec::new();
        let seam = sides.len();
        sides.extend(more);
        between.push(None);
        between.extend(then);
        let n = sides.len();
        for k in 0..n {
            let faces = [sides[(k+n-1)%n].face,sides[k].face];
            if k == 0 || k == seam {
                fill.ids += 1;
                spokes.push(Spoke {id:fill.ids,at,p:x,way:if k == 0 { way } else { scale(way,-1.) },faces,curve:None,smooth:false,across:false,slack:1e2*fill.tol});
            } else { spokes.push(spoke(fill,between[k-1],faces)); }
        }
        return Ok((sides,spokes))
    }
    Err(KernelError::failed("the faces either side of the band they make do not meet over it"))
}

/// The circle an edge read at `at` over `[0, 1]` lies along, within `bar`.
fn section(at: &dyn Fn(f64) -> V,bar: f64) -> Option<Curve> {
    let (p,m,q) = (at(0.),at(0.5),at(1.));
    let (u,v) = (sub(m,p),sub(q,p));
    let n = cross(u,v);
    let l = dot(n,n);
    if !(l > 1e-8*dot(u,u)*dot(v,v)) { return None }
    let c = add(p,scale(add(scale(cross(n,u),dot(v,v)),scale(cross(v,n),dot(u,u))),0.5/l));
    let (z,r) = (unit(n),distance(c,p));
    if !(bar < 1e-2*r) || (0..=16).any(|i| { let d = sub(at(i as f64/16.),c); let h = dot(d,z); h.abs().max((norm(sub(d,scale(z,h)))-r).abs()) > bar }) { return None }
    Some(Curve::Circle(super::geom::Frame::new(c,z,unit(sub(p,c))),r))
}

/// `b` with every net round the faces `gone` run on `by` past each of its edges: a round's past its end
/// as its ball rolls on between the faces it rounds (`rolled_on`), any other straight on.
fn nets_run_on(b: &Brep,gone: &BTreeSet<usize>,by: f64,tol: f64) -> Brep {
    let mut round: BTreeSet<usize> = BTreeSet::new();
    let corners: BTreeSet<VertexId> = gone.iter().flat_map(|&f| b.faces()[f].loops.iter().flatten()).flat_map(|c| b.ends(c)).collect();
    let at_corner = |f: usize,of: &BTreeSet<VertexId>| b.faces()[f].loops.iter().flatten().any(|c| b.ends(c).iter().any(|v| of.contains(v)));
    for f in 0..b.faces().len() { if !gone.contains(&f) && at_corner(f,&corners) { round.insert(f); } }
    let net_of = |f: usize| match &b.faces()[f].surface { Surface::BSpline(_,n) => Some(n.clone()),_ => None };
    // (across a round's sections, on round them)
    let round_on = |net: &mut Net| -> [bool;2] { [0,1].map(|k| rolled_on::round_on(net,k).map(|x| *net = x).is_some()) };
    let straight = |net: &mut Net,k: usize,high: bool,by: f64| {
        if let Some(x) = rolled_on::bent_on(net,k,high,by,tol) { *net = x; return }
        let d = net.domain();
        let rate = (0..=8).map(|i| {
            let mut uv = [0.;2];
            uv[k] = d[k][usize::from(high)];
            uv[1-k] = d[1-k][0]+(d[1-k][1]-d[1-k][0])*i as f64/8.;
            let (_,a,b) = net.d1(uv[0],uv[1]);
            norm(if k == 0 { a } else { b })
        }).fold(f64::INFINITY,f64::min);
        if rate > 1e-9 { if let Some(x) = net.run_past(k,high,by/rate) { *net = x } }
    };
    // the ends at which each is a round's, and the faces it rounds there
    let mut rolls: BTreeMap<usize,Vec<(usize,bool,[usize;2])>> = BTreeMap::new();
    for &f in &round {
        let Some(net) = net_of(f) else { continue };
        let own: BTreeSet<VertexId> = b.faces()[f].loops.iter().flatten().flat_map(|c| b.ends(c)).collect();
        let beside: Vec<usize> = (0..b.faces().len()).filter(|g| *g != f && !gone.contains(g) && at_corner(*g,&own)).collect();
        for k in 0..2 { for high in [false,true] {
            let Some(ends) = rolled_on::ends(&net,k,high) else { continue };
            let wide = distance(ends[0].0,ends[1].0);
            if !(wide > 1e2*tol) { continue }
            let wall = |e: (V,V)| beside.iter().filter_map(|&g| rolled_on::touches(&b.faces()[g].surface,e,wide).map(|d| (!round.contains(&g),d,g)))
                .min_by(|x,y| x.0.cmp(&y.0).then(x.1.total_cmp(&y.1)).then(x.2.cmp(&y.2))).map(|x| x.2);
            let (Some(x),Some(y)) = (wall(ends[0]),wall(ends[1])) else { continue };
            if x != y && rolled_on::Rolling::of(&net,k,high,[&b.faces()[x].surface,&b.faces()[y].surface],tol).is_some() {
                rolls.entry(f).or_default().push((k,high,[x,y]));
            }
        } }
    }
    let mut ed = b.clone().edit();
    // every one straight on; then each round rolled on, once what it rounds is, or as it is where they
    // wait on each other
    for &f in &round {
        let Surface::BSpline(frame,net) = b.faces()[f].surface.clone() else { continue };
        let mut net = (*net).clone();
        let done = round_on(&mut net);
        for k in 0..2 { for high in [false,true] { if !done[k] { straight(&mut net,k,high,by) } } }
        ed.set_face_surface(FaceId::new(f),Surface::BSpline(frame,std::sync::Arc::new(net)));
    }
    let mut todo: Vec<usize> = round.iter().copied().filter(|f| rolls.contains_key(f)).collect();
    while !todo.is_empty() {
        let ready = todo.iter().position(|f| rolls.get(f).is_none_or(|r| r.iter().all(|r| r.2.iter().all(|w| !todo.contains(w))))).unwrap_or(0);
        let f = todo.remove(ready);
        let Surface::BSpline(frame,net) = b.faces()[f].surface.clone() else { continue };
        let mut net = (*net).clone();
        let mut left = [[by;2];2];
        for &(k,high,walls) in rolls.get(&f).into_iter().flatten() {
            let walls = walls.map(|w| &ed.faces()[w].surface);
            if let Some((x,far)) = rolled_on::Rolling::of(&net,k,high,walls,tol).and_then(|r| r.on(&net,k,high,by,tol)) {
                net = x;
                left[k][usize::from(high)] = by-far;
            }
        }
        let done = round_on(&mut net);
        for k in 0..2 { for high in [false,true] { if done[k] { continue } let by = left[k][usize::from(high)]; if by > tol { straight(&mut net,k,high,by) } } }
        ed.set_face_surface(FaceId::new(f),Surface::BSpline(frame,std::sync::Arc::new(net)));
    }
    ed.finish()
}

/// The hole's sides written into their faces' loops, the faces `gone` dropped, and the solid checked.
fn finished(given: &Brep,b: &Brep,fill: Filler,sides: Vec<Side>,gone: &BTreeSet<usize>) -> Result<Brep,KernelError> {
    let (tol,size) = (fill.tol,fill.size);
    let roots: BTreeMap<VertexId,VertexId> = fill.same.keys().map(|&v| (v,fill.root(v))).collect();
    let old = b.edges().len();
    let mut out = fill.out;
    // each stretch of a loop by where it stands, what goes there in its place
    let mut put: BTreeMap<(usize,usize,usize),Vec<(EdgeId,bool)>> = BTreeMap::new();
    let mut dropped: BTreeSet<(usize,usize,usize)> = BTreeSet::new();
    let mut new_edges: BTreeSet<EdgeId> = BTreeSet::new();
    // (a side cut in two at a band's cut: the part up to the cut, which has the edge cut, then the rest)
    for s in sides.iter().filter(|s| s.after.is_none()).chain(sides.iter().filter(|s| s.after.is_some())) {
        let [l,r] = &s.paths;
        let mut way: Vec<(EdgeId,bool)> = l.iter().map(|&(e,fwd)| (e,!fwd)).collect();
        way.extend(r.iter().rev().map(|&(e,fwd)| (e,fwd)));
        new_edges.extend(way.iter().map(|x| x.0));
        for &(l,k) in &s.run { dropped.insert((s.face,l,k)); }
        let (l,k) = s.run.last().copied().or(s.after).expect("a side stands somewhere in its loop");
        put.entry((s.face,l,k)).or_default().extend(way);
    }
    if !roots.is_empty() {
        for e in 0..out.edges().len() {
            let v = out.edges()[e].v;
            let w = v.map(|v| roots.get(&v).copied().unwrap_or(v));
            if w != v { out.set_edge_ends(EdgeId::new(e),w); }
        }
    }
    let faces: BTreeSet<usize> = sides.iter().map(|s| s.face).collect();
    for &f in &faces {
        let face = b.faces()[f].clone();
        let mut loops: Vec<Vec<Coedge>> = Vec::new();
        for (l,lp) in face.loops.iter().enumerate() {
            let mut now: Vec<(EdgeId,bool,Option<Pcurve>)> = Vec::new();
            for (k,c) in lp.iter().enumerate() {
                if !dropped.contains(&(f,l,k)) { now.push((c.edge,c.reversed,Some(c.pcurve.clone()))) }
                if let Some(w) = put.get(&(f,l,k)) { now.extend(w.iter().map(|&(e,r)| (e,r,None))) }
            }
            if now.is_empty() { return Err(KernelError::failed(format!("{} is left no boundary",said(b,f)))) }
            // from an edge it had, each new one's parameters carried on from the end of the last
            if let Some(k) = now.iter().position(|c| c.2.is_some()) { now.rotate_left(k) }
            let mut done: Vec<Coedge> = Vec::new();
            let mut last: Option<Uv> = None;
            for (e,reversed,given) in now {
                let ed = out.edges()[e.index()].clone();
                let s = &face.surface;
                let periods = s.periods();
                // one it had, on the turn of the surface the last one ended on
                let given = given.map(|pc| {
                    let Some(l) = last else { return pc };
                    let from = out.uv_ends(&face,&Coedge {edge:e,reversed,pcurve:pc.clone()})[0];
                    shifted(&pc,std::array::from_fn(|k| periods[k].map_or(0.,|per| per*((l[k]-from[k])/per).round())))
                });
                let pcurve = given.unwrap_or_else(|| {
                    let near = |uv: Uv,to: Uv| -> Uv { std::array::from_fn(|k| periods[k].map_or(uv[k],|per| uv[k]+per*((to[k]-uv[k])/per).round())) };
                    let at = |i: usize| { let k = i as f64/32.; let k = if reversed { 1.-k } else { k }; ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k,out.vertices()) };
                    let mut uv = s.inverse(at(0));
                    if let Some(l) = last { uv = near(uv,l) }
                    let start = uv;
                    for i in 1..=32 { uv = near(s.inverse_near(at(i),uv),uv) }
                    let (a,b) = if reversed { (uv,start) } else { (start,uv) };
                    Pcurve::Inverse {a,b}
                });
                let c = Coedge {edge:e,reversed,pcurve};
                last = Some(out.uv_ends(&face,&c)[1]);
                done.push(c);
            }
            loops.push(done);
        }
        out.set_face_loops(FaceId::new(f),loops);
    }
    for &e in new_edges.iter().filter(|e| e.index() >= old) { out.measure_edge(e); }
    let middle = |e: &Edge,k: f64| e.point(e.t[0]+(e.t[1]-e.t[0])*k,out.vertices());
    let laid: Vec<V> = new_edges.iter().filter(|e| e.index() >= old).flat_map(|e| [0.2,0.5,0.8].map(|k| middle(&out.edges()[e.index()],k))).collect();
    // points of each face between where it ended and where it ends now
    let mut over: Vec<V> = Vec::new();
    for s in &sides {
        let surface = &b.faces()[s.face].surface;
        let feet = |es: Vec<EdgeId>| -> Vec<Uv> { es.iter().flat_map(|e| [0.25,0.75].map(|k| surface.inverse(middle(&out.edges()[e.index()],k)))).collect() };
        let was = feet(s.run.iter().map(|&(l,k)| b.faces()[s.face].loops[l][k].edge).collect());
        let now = feet(s.paths.iter().flatten().map(|e| e.0).collect());
        let periods = surface.periods();
        for a in &was { for c in &now {
            let mid: Uv = std::array::from_fn(|k| { let d = c[k]-a[k]; a[k]+0.5*periods[k].map_or(d,|per| d-per*(d/per).round()) });
            over.push(surface.point(mid));
        } }
    }
    out.retain_faces(|f,_| !gone.contains(&f.index()));
    out.compacted();
    out.measure_tolerances();
    let solid = super::query::certify_shells(super::boolean::rejoined(super::defeature::straightened(out.finish(),tol)));
    solid.check(tol)?;
    // what `check` does not read: no face's boundary crossing itself (one run on round its surface past
    // where it began), none left with no area. What a file's own corners stand apart by is the file's
    super::sound::sound_nesting(&solid,Some(super::sound::LOOSE*given.size()))?;
    let thin = |b: &Brep| b.faces().iter().filter(|f| b.thin(&f.loops[0],2.*tol)).count();
    if thin(&solid) > thin(given) { return Err(KernelError::failed("a face round it, run on, is left no area")) }
    let (was,now) = (Located::new(given,tol),Located::new(&solid,tol));
    // the faces taken out gone: a round's neighbour that is the same round run on puts it back
    let stood = gone.iter().flat_map(|&f| {
        let [lo,hi] = was.parameter_box(f);
        (0..49).map(move |i| [lo[0]+(hi[0]-lo[0])*((i%7) as f64+0.5)/7.,lo[1]+(hi[1]-lo[1])*((i/7) as f64+0.5)/7.]).map(move |uv| (f,uv))
    }).filter(|&(f,uv)| was.holds_parameters(f,uv)).map(|(f,uv)| given.faces()[f].surface.point(uv)).collect::<Vec<_>>();
    if !stood.is_empty() && stood.iter().all(|&p| now.solid_place(p) == Place::On) {
        return Err(KernelError::failed("the faces round it, run on, are the same faces again: the solid is left as it was"))
    }
    // nothing of the solid in the way: the faces, where they now are and were not, all out of the solid
    // it was, or all in it. (A round no more than nearly tangent to them, as a file's is, leaves them a
    // hair the other side along it: one thing in the way is as deep as the other, not a fiftieth)
    let stands: Vec<V> = laid.into_iter().chain(over.into_iter().filter(|&p| now.solid_place(p) == Place::On)).collect();
    let places: Vec<Place> = stands.iter().map(|&p| was.solid_place(p)).collect();
    if [Place::In,Place::Out].iter().all(|x| places.contains(x)) {
        let deep = |x: Place| stands.iter().zip(&places).filter(|q| *q.1 == x).filter_map(|q| was.signed_near(*q.0,size)).fold(1e2*tol,|m,d| m.max(d.abs()));
        let (inward,outward) = (deep(Place::In),deep(Place::Out));
        if inward.min(outward) > 0.02*inward.max(outward) {
            return Err(KernelError::failed("the faces round it, run on, meet partly in the solid and partly out of it"))
        }
    }
    Ok(solid)
}

/// `pc` moved by `by` in the face's parameters.
fn shifted(pc: &Pcurve,by: Uv) -> Pcurve {
    if by == [0.;2] { return pc.clone() }
    let on = |a: &Uv| [a[0]+by[0],a[1]+by[1]];
    match pc {
        Pcurve::Line {a,b} => Pcurve::Line {a:on(a),b:on(b)},
        Pcurve::Inverse {a,b} => Pcurve::Inverse {a:on(a),b:on(b)},
        Pcurve::Curve(c) => Pcurve::Curve(std::sync::Arc::new(c.moved(&super::geom::Rigid {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],t:[by[0],by[1],0.]}))),
    }
}
