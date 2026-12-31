//! **A sheet's foot told the nearest at once** (`told`): what `geom::proved` comes to of most feet a
//! descent settled on, read off bounds kept of the sheet's spans and with no patch of it written.
//!
//! Over a rectangle of its parameters no crease crosses, `f = ½|S − p|²` has one slope across each
//! joint, so where its second rates are positive over every span it is convex over the rectangle; and a
//! foot in it where `f` has no slope is the nearest place there. The rest of the sheet stands off by
//! its boxes or its poles. A foot not told so is proved as any other.
//!
//! What is kept of a span (`Part`) is a ball about its points, one about each of its two rates and one
//! about each of its three second rates: none of it is of the point asked, so one read serves every
//! point beside it. A span that turns too far for them is halved, and its halves kept with it. **The
//! rates are read along one way of the span and the way across it**, `S_u` and `S_v − λ S_u`: a shear of
//! the parameters, by which what is convex stays so. Along a sheet whose two rates lean toward one
//! another (a gear's flank, at a few degrees) their own bounds hide it.
use super::proved::{past,span,Lift};
use super::{crease_knots,Uv,V};
use crate::nurbs::{Net,NetIndex};
use crate::util::kept::{Kept,Room};
use crate::util::space::{add,dot,norm,scale,sub};

/// The vectors within a radius of one.
type Ball = (V,f64);

/// The numbers within a radius of one.
type Near = (f64,f64);

fn plus(a: Ball,b: Ball) -> Ball { (add(a.0,b.0),a.1+b.1) }
fn times(a: Ball,s: Near) -> Ball { (scale(a.0,s.0),norm(a.0)*s.1+a.1*(s.0.abs()+s.1)) }

/// A span, or a part of one: where it runs, its Bézier points about its span's middle `o`, in homogeneous
/// coordinates, and their box.
struct Part {
    uv: [[f64;2];2],o: V,q: Vec<Lift>,lo: V,hi: V,
    /// About `o`, its points; and its rate along `u` and across it, and the three second rates of those,
    /// by parameters that run from 0 to 1 over it, sheared by `lean`. None where no hull holds it.
    held: Option<Held>,
    halves: Kept<[Box<Part>;2]>,
}
struct Held { at: Ball,d: [Ball;2],dd: [Ball;3],lean: f64,turned: usize }

/// How many parts a sheet keeps: past that they are made where they are read, and dropped.
const KEPT: usize = 1 << 15;

/// The most times a span is halved.
const HALVED: usize = 6;

/// The most parts read for one foot.
const READ: usize = 96;

/// What is read of a kept place: what it holds, or, **where the sheet has no room left for it, the same
/// made for this reading alone**. Which thread takes the last of the room is chance, so a foot is told
/// alike with room or without.
enum Got<'a,T> { Kept(&'a T),Made(T) }

impl<T> std::ops::Deref for Got<'_,T> {
    type Target = T;
    fn deref(&self) -> &T { match self { Got::Kept(x) => x,Got::Made(x) => x } }
}

fn got<'a,T>(slot: &'a Kept<T>,room: &Room,parts: usize,make: impl FnOnce() -> T) -> Got<'a,T> {
    if slot.held().is_some() || room.take(parts) { Got::Kept(slot.get(make)) } else { Got::Made(make()) }
}

/// What a sheet keeps of its spans.
#[derive(Debug)]
pub(crate) struct Spans { each: Vec<Kept<Box<Part>>>,room: Room }

impl std::fmt::Debug for Part {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.debug_struct("Part").field("uv",&self.uv).finish()
    }
}

impl Spans {
    pub(crate) fn new(n: usize) -> Spans { Spans {each:(0..n).map(|_| Kept::new()).collect(),room:Room::new(KEPT)} }
    fn get(&self,n: &Net,index: &NetIndex,i: usize) -> Got<'_,Box<Part>> {
        got(&self.each[i],&self.room,1,|| {
            let b = index.boxes[i];
            let o: V = std::array::from_fn(|k| 0.5*(b.lo[k]+b.hi[k]));
            Box::new(Part::new([n.du,n.dv],index.spans[i],o,span(n,index,o,i,&mut Vec::new()).q))
        })
    }
}

/// The least balls told of some Bézier points in homogeneous coordinates: about their middle, the
/// three's and the weight's.
fn balls(q: &[Lift]) -> (Ball,Near) {
    let (mut lo,mut hi) = ([f64::INFINITY;4],[f64::NEG_INFINITY;4]);
    for q in q { for c in 0..4 { lo[c] = lo[c].min(q[c]); hi[c] = hi[c].max(q[c]) } }
    let mid: Lift = std::array::from_fn(|c| 0.5*(lo[c]+hi[c]));
    let far = q.iter().map(|q| norm([q[0]-mid[0],q[1]-mid[1],q[2]-mid[2]])).fold(0.,f64::max);
    (([mid[0],mid[1],mid[2]],far),(mid[3],0.5*(hi[3]-lo[3])))
}

/// The rate of a patch of degrees `d` along its way `k`, its Bézier points raised to those degrees again:
/// so the rates' add up point by point.
fn rate(q: &[Lift],d: [usize;2],k: usize) -> Vec<Lift> {
    let (w,m) = (d[1]+1,d[k]);
    let step = if k == 0 { w } else { 1 };
    (0..q.len()).map(|x| {
        let i = if k == 0 { x/w } else { x%w };
        // (`m (qᵢ₊₁ − qᵢ)` raised: `i` parts of the one before it and `m − i` of its own)
        let (before,after) = (i as f64,(m-i) as f64);
        std::array::from_fn(|c| {
            let a = if i > 0 { before*(q[x][c]-q[x-step][c]) } else { 0. };
            let b = if i < m { after*(q[x+step][c]-q[x][c]) } else { 0. };
            a+b
        })
    }).collect()
}

impl Held {
    fn read(d: [usize;2],o: V,q: &[Lift]) -> Option<Held> {
        if !q.iter().all(|q| q[3] > 0. && q.iter().all(|x| x.is_finite())) { return None }
        let (u,v) = (rate(q,d,0),rate(q,d,1));
        let (uu,uv,vv) = (rate(&u,d,0),rate(&u,d,1),rate(&v,d,1));
        let mean = |q: &[Lift]| balls(q).0.0;
        let (mu,mv) = (mean(&u),mean(&v));
        let lean = if dot(mu,mu) > 0. { dot(mu,mv)/dot(mu,mu) } else { 0. };
        if !lean.is_finite() { return None }
        let less = |a: &[Lift],b: &[Lift],k: f64| -> Vec<Lift> {
            a.iter().zip(b).map(|(a,b)| std::array::from_fn(|c| a[c]-k*b[c])).collect()
        };
        let (w,uw) = (less(&v,&u,lean),less(&uv,&uu,lean));
        let ww = less(&less(&vv,&uv,lean),&uw,lean);
        // (how far the two rates turn along each way, each of its own length)
        let long = |r: &[Lift]| { let (b,_) = balls(r); norm(b.0)+b.1 };
        let (lu,lw) = (norm(mu).max(f64::MIN_POSITIVE),norm(mean(&w)).max(f64::MIN_POSITIVE));
        let turned = usize::from(long(&uv)/lu+long(&less(&vv,&uv,lean))/lw > long(&uu)/lu+long(&uw)/lw);
        let (least,most) = q.iter().fold((f64::INFINITY,0f64),|(l,m),q| (l.min(q[3]),m.max(q[3])));
        let over = (0.5*(1./least+1./most),0.5*(1./least-1./most));
        let flat: Vec<Lift> = q.iter().map(|q| [q[0]/q[3],q[1]/q[3],q[2]/q[3],1.]).collect();
        let at = balls(&flat).0;
        // (what the points are read to, of coordinates their own size)
        let m = (d[0]*d[0]+d[1]*d[1]) as f64;
        let size = o.iter().fold(0f64,|m,x| m.max(x.abs()))+norm(at.0)+at.1;
        let grain = 64.*f64::EPSILON*size*(most/least)*m*(1.+lean.abs())*(1.+lean.abs());
        let wide = |a: Ball| -> Ball { (a.0,a.1*(1.+1e-12)+grain) };
        let at = wide(at);
        let off = |s: Near,k: f64| (-k*s.0,k*s.1);
        let [(au,wu),(av,wv),(auu,wuu),(auv,wuv),(avv,wvv)] = [&u,&w,&uu,&uw,&ww].map(|q| balls(q));
        // (`S w = A`, and each rate of it: `S_u w = A_u − S w_u`, and so on)
        let su = wide(times(plus(au,times(at,off(wu,1.))),over));
        let sv = wide(times(plus(av,times(at,off(wv,1.))),over));
        let suu = wide(times(plus(plus(auu,times(su,off(wu,2.))),times(at,off(wuu,1.))),over));
        let svv = wide(times(plus(plus(avv,times(sv,off(wv,2.))),times(at,off(wvv,1.))),over));
        let mixed = plus(times(su,off(wv,1.)),times(at,off(wuv,1.)));
        let suv = wide(times(plus(plus(auv,times(sv,off(wu,1.))),mixed),over));
        Some(Held {at,d:[su,sv],dd:[suu,suv,svv],lean,turned})
    }
}

impl Part {
    fn new(d: [usize;2],uv: [[f64;2];2],o: V,q: Vec<Lift>) -> Part {
        let held = Held::read(d,o,&q);
        let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        for q in &q { for c in 0..3 { let x = o[c]+q[c]/q[3]; lo[c] = lo[c].min(x); hi[c] = hi[c].max(x) } }
        Part {uv,o,q,lo,hi,held,halves:Kept::new()}
    }

    /// Whether it stands `t` or more from `p`, by its box or by its points, each past the plane `t` out
    /// toward the middle of the box.
    fn off(&self,p: V,t: f64) -> bool {
        if self.held.is_none() { return false }
        if norm(std::array::from_fn(|k| (self.lo[k]-p[k]).max(p[k]-self.hi[k]).max(0.))) >= t { return true }
        let way: V = std::array::from_fn(|k| 0.5*(self.lo[k]+self.hi[k])-p[k]);
        let l = norm(way);
        let e = sub(self.o,p);
        let to = dot(e,way);
        l > 0. && self.q.iter().all(|q| q[0]*way[0]+q[1]*way[1]+q[2]*way[2]+(to-t*l)*q[3] >= 0.)
    }

    /// Where `½|S − p|²` is convex over it: no more than its second rates are along each of the sheet's
    /// own parameters, taken together.
    fn convex(&self,p: V) -> Option<[f64;2]> {
        let h = self.held.as_ref()?;
        let e = sub(add(self.o,h.at.0),p);
        let far = norm(e);
        // `(S − p) · b` for `b` of the ball
        let with = |b: &Ball| -> Near { (dot(e,b.0),far*b.1+h.at.1*(norm(b.0)+b.1)) };
        let [(u,ru),(v,rv)] = h.d;
        let (lu,lv) = (norm(u),norm(v));
        let [uu,uv,vv] = h.dd.each_ref().map(with);
        let least = |l: f64,r: f64,b: Near| (l-r).max(0.)*(l-r)+b.0-b.1-1e-12*(l*l+b.0.abs()+b.1);
        let (a,c) = (least(lu,ru,uu),least(lv,rv,vv));
        if !(a > 0. && c > 0.) { return None }
        let k = ((dot(u,v)+uv.0).abs()+lu*rv+lv*ru+ru*rv+uv.1+1e-12*(lu*lv+uv.0.abs()))/(a*c).sqrt();
        if !(k < 0.999) { return None }
        // (a step `(x, y)` is `x + λ y` along `u` and `y` across: `a (x + λy)² + c y²` is `½ a' x² + ½ c y²`
        // or more, `a'` the lesser of `a` and `c/2λ²`)
        let (a,c) = ((1.-k)*a.min(0.5*c/(h.lean*h.lean)),(1.-k)*c);
        let [wu,wv] = self.uv.map(|x| x[1]-x[0]);
        Some([0.5*a/(wu*wu),0.5*c/(wv*wv)])
    }

    /// Its halves, across the way it turns farther along.
    fn halves(&self,d: [usize;2],room: &Room) -> Option<Got<'_,[Box<Part>;2]>> {
        let k = self.held.as_ref()?.turned;
        let m = 0.5*(self.uv[k][0]+self.uv[k][1]);
        if !(m > self.uv[k][0] && m < self.uv[k][1]) { return None }
        Some(got(&self.halves,room,2,|| {
            let whole = super::proved::Part {uv:self.uv,q:self.q.clone()};
            super::proved::halves(whole,d,Some(k),&mut Vec::new()).map(|h| Box::new(Part::new(d,h.uv,self.o,h.q)))
        }))
    }
}

/// One foot being told: the parts yet allowed it, and the rectangle it is told over.
struct Telling<'a> {
    d: [usize;2],p: V,need: f64,room: &'a Room,left: usize,over: [[f64;2];2],least: [f64;2],
}

impl Telling<'_> {
    /// The rectangle grown to hold what of `part` may come nearer.
    fn grown(&mut self,part: &Part,deep: usize) -> bool {
        if self.left == 0 { return false }
        self.left -= 1;
        if part.off(self.p,self.need) { return true }
        if part.convex(self.p).is_some() {
            for k in 0..2 { self.over[k] = [self.over[k][0].min(part.uv[k][0]),self.over[k][1].max(part.uv[k][1])] }
            return true
        }
        if deep == HALVED { return false }
        let Some(halves) = part.halves(self.d,self.room) else { return false };
        halves.iter().all(|h| self.grown(h,deep+1))
    }
    /// Whether `f` is convex over what of `part` lies in the rectangle.
    fn bowed(&mut self,part: &Part,deep: usize) -> bool {
        if (0..2).any(|k| part.uv[k][1] <= self.over[k][0] || part.uv[k][0] >= self.over[k][1]) { return true }
        if self.left == 0 { return false }
        self.left -= 1;
        if let Some(least) = part.convex(self.p) {
            for k in 0..2 { self.least[k] = self.least[k].min(least[k]) }
            return true
        }
        if deep == HALVED { return false }
        let Some(halves) = part.halves(self.d,self.room) else { return false };
        halves.iter().all(|h| self.bowed(h,deep+1))
    }
}

/// **Whether `found`, a place on `net` and how far it stands from `p`, is told the nearest foot but for
/// `slack`**: as near as it is, to rounding, everywhere the sheet might come nearer by more.
pub(super) fn told(net: &Net,p: V,(d,uv): (f64,Uv),slack: f64) -> bool {
    let rounding = 1e-12*(1.+norm(p)+d);
    let need = d-slack.max(rounding);
    if !(need > 0. && need.is_finite()) || (0..2).any(|k| crease_knots(net,k).contains(&uv[k])) { return false }
    let index = crate::nurbs::net_index(net);
    let [nu,nv] = [0,1].map(|k| index.ways[k].len());
    let way = |k: usize,i: usize| if k == 0 { index.spans[i*nv][0] } else { index.spans[i][1] };
    // the first span along a way that ends no sooner than `x`
    let first = |k: usize,x: f64| {
        let (mut l,mut r) = (0,[nu,nv][k]);
        while l < r { let m = (l+r)/2; if way(k,m)[1] < x { l = m+1 } else { r = m } }
        l
    };
    let home = [first(0,uv[0]),first(1,uv[1])];
    if home[0] == nu || home[1] == nv || (0..2).any(|k| way(k,home[k])[0] > uv[k]) { return false }
    let spans = net.told();
    let (degrees,over) = ([net.du,net.dv],uv.map(|x| [x,x]));
    let mut t = Telling {d:degrees,p,need:need+rounding,room:&spans.room,left:READ,over,least:[f64::INFINITY;2]};
    // (the span the foot stands in first: where that is not told, nothing is)
    let home = home[0]*nv+home[1];
    if !t.grown(&spans.get(net,index,home),0) { return false }
    let held = std::cell::Cell::new(true);
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    index.tree.query_nearest(gap,|| if held.get() { need } else { -1. },|i| {
        if i == home || gap(index.boxes[i]) >= need || past(net,index,p,i,need,rounding) { return }
        if !t.grown(&spans.get(net,index,i),0) { held.set(false) }
    });
    if !held.get() { return false }
    let over = t.over;
    if (0..2).any(|k| crease_knots(net,k).iter().any(|&t| over[k][0] < t && t < over[k][1])) { return false }
    for i in first(0,over[0][0])..nu {
        if way(0,i)[0] >= over[0][1] { break }
        for j in first(1,over[1][0])..nv {
            if way(1,j)[0] >= over[1][1] { break }
            if !t.bowed(&spans.get(net,index,i*nv+j),0) { return false }
        }
    }
    // (`f` falls from the foot by `½ g²/λ` a way at the most; not past an end of the rectangle it falls toward)
    let (x,su,sv) = net.d1(uv[0],uv[1]);
    let e = sub(x,p);
    let fall: f64 = [dot(e,su),dot(e,sv)].into_iter().enumerate().map(|(k,g)| {
        let held = (uv[k] <= over[k][0] && g >= 0.) || (uv[k] >= over[k][1] && g <= 0.);
        if held { 0. } else { 0.5*g*g/t.least[k] }
    }).sum();
    fall <= 0.25*rounding*d
}
