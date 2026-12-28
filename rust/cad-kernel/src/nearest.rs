//! **The nearest point of a smooth piece, proved** (#699): a curve's or a patch's foot of a point
//! as the least of the distance over its whole box of parameters, not the one a descent comes to
//! rest at. What the shape encloses (`enclose`, and its second partials where it has them) discards
//! every part of the box that is no nearer than the foot in hand, and Newton's method, on the whole
//! second derivative of the squared distance, finds a nearer one wherever a part is not discarded.
//!
//! With `f = ½|S − p|²`, a part of a piece is discarded
//!
//! * by its box in space, which stands no nearer;
//! * by its slope: where `f` rises all along a parameter its least is at that side of the part —
//!   another part's, or, at the piece's own edge, on that edge, which is read alone in its place;
//! * by its mean value, `f` at its middle less what its slope can take off over half its widths;
//! * by its second rates: `y` the least Newton's method finds held to the part, `f(x) ≥ f(y) +
//!   ∇f(y)·(x − y) − ½λ|x − y|²`, `−λ` a bound from below on its Hessian's least eigenvalue (0 where
//!   it is convex) — which settles the part about the foot itself, where the others close on it only
//!   as fast as its slope comes to nothing.
//!
//! A part none of them discards is halved. `SLACK` of the shape's size ends the halving, so a tie
//! (a point on an axis, every place as near) ends too.
use crate::util::fmath::Det;
use super::enclose::{c3,dot3,sub3,Patch,I3};
use super::geom::V;
use crate::util::bvh::{Bounds,Bvh};
use crate::util::interval::Iv;
use crate::util::kept::{Kept,Room};
use crate::util::space::{cross,distance,dot,norm,sub};

/// What a foot may be farther than the nearest, as a part of the shape's size.
const SLACK: f64 = 1e-10;

/// The most parts one search reads: past any a kind with an enclosure has been seen to take, so
/// what stops here is one whose enclosure does not close.
const MOST: usize = 1 << 20;

/// How many parts a way a piece that encloses nothing is read in.
const BLIND: f64 = 32.;

/// What a search reads of a shape of `P` parameters.
pub(crate) trait Shape<const P: usize> {
    /// Its point and rates at `x`.
    fn at(&self,x: [f64;P]) -> (V,[V;P]);
    /// Its second partials at `x`, to what a step of Newton's method asks.
    fn second(&self,x: [f64;P]) -> [[V;P];P];
    /// Its point and rates over a box.
    fn over(&self,bx: [[f64;2];P]) -> Patch<P>;
    /// Its second partials over a box within one smooth piece, where it has them enclosed.
    fn bent(&self,_bx: [[f64;2];P]) -> Option<[[I3;P];P]> { None }
    /// How near a box comes to `p` at the nearest, where that is told for less than its enclosure:
    /// never more than it does.
    fn clear(&self,_bx: [[f64;2];P],_p: V) -> f64 { 0. }
    /// Of a box that runs off, to infinity it may be, where nothing encloses it: a box in space and no more than
    /// how far every place of it stands from any point of that box, where that is told.
    fn off(&self,_bx: [[f64;2];P]) -> Option<(I3,f64)> { None }
    /// Whether a part nothing encloses is halved on: one of a shape enclosed everywhere but where it
    /// runs off, however little of a piece, holds beside that place some that is.
    fn halved_on(&self) -> bool { false }
    /// The parts that may come nearer `p` than `need`, the nearest last, where the shape finds them
    /// itself; else its `Tiles` are read.
    fn near<'s>(&'s self,_p: V,_need: f64) -> Option<Vec<Named<'s,P>>> { None }
}

/// A part a shape finds near a point (`Shape::near`): where the shape keeps it, if it does, the piece
/// it is of (`Tiles::of`'s order), and no more than how near it comes.
pub(crate) struct Named<'s,const P: usize> { pub slot: Option<&'s Kept<Box<Part<P>>>>,pub of: usize,pub over: [[f64;2];P],pub gap: f64 }

/// `a x = −b` over the parameters `free`, `a` symmetric and positive definite there; none where it
/// is not.
fn step<const P: usize>(a: [[f64;P];P],b: [f64;P],free: [bool;P]) -> Option<[f64;P]> {
    // (Cholesky's, a parameter not free left where it is)
    let (mut l,mut y) = ([[0.;P];P],[0.;P]);
    for i in (0..P).filter(|&i| free[i]) {
        for j in (0..=i).filter(|&j| free[j]) {
            let s = a[i][j]-(0..j).map(|k| l[i][k]*l[j][k]).sum::<f64>();
            if i == j { if !(s > 1e-14*a[i][i]) { return None } l[i][i] = s.sqrt() } else { l[i][j] = s/l[j][j] }
        }
        y[i] = (-b[i]-(0..i).map(|k| l[i][k]*y[k]).sum::<f64>())/l[i][i];
    }
    for i in (0..P).rev().filter(|&i| free[i]) { y[i] = (y[i]-(i+1..P).map(|k| if free[k] { l[k][i]*y[k] } else { 0. }).sum::<f64>())/l[i][i] }
    y.iter().all(|x| x.is_finite()).then_some(y)
}

/// **Newton's method on `f` from `x`, held to `within`**, never moving farther off: on its whole
/// Hessian where that is positive definite, on its Gauss–Newton part elsewhere, along its slope
/// where that vanishes too. A parameter at an end `f` falls past stays there.
pub(crate) fn newton<const P: usize>(s: &dyn Shape<P>,p: V,x: [f64;P],within: [[f64;2];P]) -> ([f64;P],f64) {
    let held = |x: [f64;P]| -> [f64;P] { std::array::from_fn(|k| x[k].clamp(within[k][0],within[k][1])) };
    let mut x = held(x);
    let mut at = s.at(x);
    let mut d = distance(at.0,p);
    for _ in 0..64 {
        let e = sub(at.0,p);
        let g: [f64;P] = std::array::from_fn(|k| dot(at.1[k],e));
        let free: [bool;P] = std::array::from_fn(|k| !(x[k] <= within[k][0] && g[k] >= 0. || x[k] >= within[k][1] && g[k] <= 0.));
        if d == 0. || !free.contains(&true) { break }
        let gauss: [[f64;P];P] = std::array::from_fn(|i| std::array::from_fn(|j| dot(at.1[i],at.1[j])));
        let whole = { let dd = s.second(x); std::array::from_fn(|i| std::array::from_fn(|j| gauss[i][j]+dot(e,dd[i][j]))) };
        let Some(by) = step(whole,g,free).or_else(|| step(gauss,g,free)).or_else(|| {
            let most = gauss.iter().enumerate().fold(0.,|m: f64,(k,r)| m.max(r[k]));
            (most > 0.).then(|| std::array::from_fn(|k| if free[k] { -g[k]/most } else { 0. }))
        }) else { break };
        let still = (0..P).all(|k| by[k].abs() <= 1e-15*(1.+x[k].abs()));
        // (nearer, or as near to the rounding of where the two stand)
        let room = 4.*f64::EPSILON*(norm(at.0)+norm(p));
        let (mut t,mut next) = (1.,None);
        for _ in 0..40 {
            let to = held(std::array::from_fn(|k| x[k]+t*by[k]));
            if to == x { break }
            let there = s.at(to);
            let far = distance(there.0,p);
            if far < d || (t == 1. && far <= d+room) { next = Some((to,there,far)); break }
            t *= 0.5;
        }
        let Some((to,there,far)) = next else { break };
        let last = still || far >= d;
        (x,at,d) = (to,there,far);
        if last { break }
    }
    (x,d)
}

/// The least eigenvalue, from below, of every symmetric matrix `h` encloses.
fn least<const P: usize>(h: &[[Iv;P];P]) -> f64 {
    if P == 1 { return h[0][0].lo() }
    if P != 2 || h.iter().flatten().any(|x| x.bounds().is_none()) { return f64::NEG_INFINITY }
    let mid = |i: usize,j: usize| 0.5*(h[i][j].lo()+h[i][j].hi());
    let off = |i: usize,j: usize| 0.5*(h[i][j].hi()-h[i][j].lo());
    let (a,b,c) = (mid(0,0),mid(0,1),mid(1,1));
    let l = 0.5*(a+c)-(0.5*(a-c)).dhypot(b);
    let wide = (off(0,0)+off(0,1)).max(off(1,1)+off(0,1));
    l-wide-8.*f64::EPSILON*(a.abs()+b.abs()+c.abs())
}

/// **How far `f` bows down across a valley**: `f`'s Hessian read along one parameter's rate `a` and
/// along the way across it `b − k a`, over a part whose two rates run nearly one way. A step is `α`
/// of the one and `β` of the other, `β` the step of the other parameter alone, and `aa α² + 2 ab αβ +
/// bb β² ≥ (bb − ab²/aa) β²`: that parameter, and the coefficient, 0 where it is not below it. Read
/// along the two parameters, a sheet they cross at a few degrees on is told convex only where its
/// rates turn by less than the square of that angle; read so, by less than the angle.
fn valley<const P: usize>(e: &I3,d: &[I3;P],bent: &[[I3;P];P]) -> Option<(usize,f64)> {
    if P != 2 { return None }
    let m = |v: &I3| v.map(|x| x.mid());
    let less = |x: I3,y: I3,k: Iv| -> I3 { std::array::from_fn(|i| x[i]-y[i]*k) };
    (0..2).filter_map(|i| {
        let j = 1-i;
        let k = dot(m(&d[i]),m(&d[j]))/dot(m(&d[i]),m(&d[i]));
        if !k.is_finite() { return None }
        let k = Iv::point(k);
        let across = less(d[j],d[i],k);
        let (ab,bb) = (less(bent[i][j],bent[i][i],k),less(less(bent[j][j],bent[i][j],k),less(bent[i][j],bent[i][i],k),k));
        let aa = dot3(d[i],d[i])+dot3(*e,bent[i][i]);
        let ab = dot3(d[i],across)+dot3(*e,ab);
        let bb = dot3(across,across)+dot3(*e,bb);
        if !(aa.lo() > 0.) { return None }
        let s = bb.lo()-ab.mag()*ab.mag()/aa.lo()*(1.+8.*f64::EPSILON);
        s.is_finite().then_some((j,s.min(0.)))
    }).max_by(|a,b| (a.1*d[a.0].iter().fold(0.,|m: f64,x| m.max(x.mag())).dpowi(-2)).total_cmp(&(b.1*d[b.0].iter().fold(0.,|m: f64,x| m.max(x.mag())).dpowi(-2))))
}

/// The ways of a patch at a place, each of length one: its first rate's, across it in the patch, and
/// square to both; none of a curve, or where the two rates run one way.
fn ways(d: &[V]) -> Vec<V> {
    let &[p,q] = d else { return Vec::new() };
    let unit = |v: V| { let n = norm(v); v.map(|x| x/n) };
    let along = unit(p);
    let square = unit(cross(p,q));
    let across = cross(square,along);
    if [along,square,across].iter().flatten().all(|x| x.is_finite()) { vec![along,across,square] } else { Vec::new() }
}

/// How near a box comes to `p`.
pub(crate) fn gap(at: &I3,p: V) -> f64 {
    let d: V = std::array::from_fn(|k| (at[k].lo()-p[k]).max(p[k]-at[k].hi()).max(0.));
    norm(d)
}

/// How far the farthest corner of a box stands from `p`.
fn corner(at: &I3,p: V) -> f64 { norm(std::array::from_fn(|k| (p[k]-at[k].lo()).abs().max((at[k].hi()-p[k]).abs()))) }

/// Whether a part's place is enclosed.
fn boxed<const P: usize>(patch: &Patch<P>) -> bool { patch.at.iter().all(|x| x.bounds().is_some()) }

/// **A shape cut into parts to begin a search from**: the pieces it is smooth within, each halved
/// until a point as near a part as the part is across has one foot on it at most, the squared
/// distance convex over it, or it stands off (`Shape::off`) by `AWAY` sizes — or there are `TILES`; a
/// curve's no finer than a sixteenth of its size. Read once of a shape and kept with it, with what each
/// part encloses, and each part a search cuts one into after, while there is `room`: none of it is of
/// the point sought from, so one part enclosed serves every point beside it. Its tree is of the parts
/// that are boxed, named beside it, and then those that are not.
pub(crate) struct Tiles<const P: usize> { pieces: Vec<[[f64;2];P]>,parts: Vec<Part<P>>,tree: Option<(Bvh<3>,Vec<u32>,Vec<u32>)>,room: Room }

/// A part of the piece `of`, and what the shape encloses over it.
pub(crate) struct Part<const P: usize> {
    of: usize,over: [[f64;2];P],patch: Patch<P>,
    /// Where it runs off (`Shape::off`).
    off: Option<(I3,f64)>,
    /// Its middle's point and rates.
    mid: Kept<(V,[V;P])>,
    /// Its second rates, where its rates turn little over it.
    bent: Kept<Option<[[I3;P];P]>>,
    /// Its halves, and its edge along each parameter at either end, a search has read.
    halves: Kept<Option<Box<[Part<P>;2]>>>,edges: [[Kept<Box<Part<P>>>;2];P],
}

impl<const P: usize> Part<P> {
    fn new(s: &dyn Shape<P>,of: usize,over: [[f64;2];P]) -> Part<P> {
        let patch = s.over(over);
        let off = if boxed(&patch) { None } else { s.off(over) };
        Part::read(of,over,patch,off)
    }
    fn read(of: usize,over: [[f64;2];P],patch: Patch<P>,off: Option<(I3,f64)>) -> Part<P> {
        Part {of,over,off,patch,mid:Kept::new(),bent:Kept::new(),halves:Kept::new(),edges:std::array::from_fn(|_| [Kept::new(),Kept::new()])}
    }
    /// No more than how near it comes to `p`.
    fn gap(&self,p: V) -> f64 {
        let boxed = gap(&self.patch.at,p);
        self.off.as_ref().map_or(boxed,|(from,least)| { let far = corner(from,p); boxed.max(least*(1.-1e-12)-far*(1.+1e-12)) })
    }
    fn mid(&self,s: &dyn Shape<P>) -> &(V,[V;P]) { self.mid.get(|| s.at(self.over.map(|x| 0.5*(x[0]+x[1])))) }
    fn bent(&self,s: &dyn Shape<P>) -> Option<&[[I3;P];P]> {
        self.bent.get(|| if mild(self.over,&self.patch) { s.bent(self.over) } else { None }).as_ref()
    }
    /// Its halves; none where it is halved to the last bit.
    fn halved(&self,s: &dyn Shape<P>) -> Option<[Part<P>;2]> { Some(halves(self.over,&self.patch)?.map(|bx| Part::new(s,self.of,bx))) }
    /// Its edge along the parameter `i`, at its low end or its high.
    fn edge(&self,s: &dyn Shape<P>,i: usize,side: usize) -> Part<P> {
        let mut over = self.over;
        over[i] = [over[i][side];2];
        Part::new(s,self.of,over)
    }
}

/// A part a search has yet to read: one named and not looked up, one kept with the shape, or one of
/// its own.
enum Left<'a,const P: usize> { Named(Named<'a,P>),Kept(&'a Part<P>),Own(Box<Part<P>>) }

/// The most parts a shape is cut into before any point is asked of it, beside one a piece.
const TILES: usize = 1024;

/// The most a curve is: finer, and each of some hundred cuts of a sweep took longer to cut into parts
/// than all its points to answer.
const CURVED: usize = 512;

/// How many of a shape's sizes off a part stands that is cut no finer before it is asked for.
const AWAY: f64 = 4.;

/// The most parts kept with a shape beside those, a few megabytes of them.
const KEPT: usize = 1 << 13;

/// The fewest parts found through a tree.
const TREED: usize = 32;

/// How far a box runs in space, corner to corner.
fn across(at: &I3) -> f64 { at.iter().map(|x| (x.hi()-x.lo()).dpowi(2)).sum::<f64>().sqrt() }

impl<const P: usize> Tiles<P> {
    /// The pieces alone, of a shape that finds its parts itself (`Shape::near`).
    pub(crate) fn alone(pieces: Vec<[[f64;2];P]>) -> Tiles<P> { Tiles {pieces,parts:Vec::new(),tree:None,room:Room::new(KEPT)} }
    pub(crate) fn of(s: &dyn Shape<P>,pieces: Vec<[[f64;2];P]>,size: f64) -> Tiles<P> {
        let mut left: std::collections::VecDeque<(usize,[[f64;2];P])> = pieces.iter().copied().enumerate().collect();
        let mut parts = Vec::new();
        while let Some((of,over)) = left.pop_front() {
            let patch = s.over(over);
            let wide = across(&patch.at);
            // (a curve, most of whose points are held to a bar and passed by its boxes, in parts a
            // sixteenth of its size, no finer until a search halves one, and `CURVED` of them)
            let short = P == 1 && wide <= size/16.;
            let bent = if P > 1 && wide <= size/4. && mild(over,&patch) { s.bent(over) } else { None };
            let one = short || bent.is_some_and(|b| {
                let (r,half) = (Iv::new(-wide,wide),over.map(|x| 0.5*(x[1]-x[0])));
                let turned = |i: usize,j: usize| (dot3(patch.d[i],patch.d[j])+dot3([r;3],b[i][j])).times(half[i]*half[j]);
                least::<P>(&std::array::from_fn(|i| std::array::from_fn(|j| turned(i,j)))) > 0.
            });
            // (nor is one cut that stands off by more than any place asked of: a plane's cut of a sheet
            // by its pole was cut a quarter of its size apiece all the way it runs off)
            let off = if wide <= size/4. { None } else { s.off(over) };
            let away = off.as_ref().is_some_and(|x| x.1 >= AWAY*size);
            match (!one && !away && left.len()+parts.len() < if P == 1 { CURVED } else { TILES }).then(|| halves(over,&patch)).flatten() {
                Some([a,b]) => { left.push_back((of,a)); left.push_back((of,b)) }
                None => parts.push(Part::read(of,over,patch,off)),
            }
        }
        let (held,loose): (Vec<u32>,Vec<u32>) = (0..parts.len() as u32).partition(|&i| boxed(&parts[i as usize].patch));
        let tree = (held.len() >= TREED).then(|| (Bvh::new(held.iter().map(|&i| {
            let at = &parts[i as usize].patch.at;
            Bounds {lo:at.map(|x| x.lo()),hi:at.map(|x| x.hi())}
        })),held,loose));
        Tiles {pieces,parts,tree,room:Room::new(KEPT)}
    }
    /// **The parts that may come nearer `p` than `need`**, the nearest last: none that stands farther
    /// than the far corner of another, which holds a place of the shape no farther than that.
    fn near(&self,p: V,need: f64) -> Vec<&Part<P>> {
        let need = std::cell::Cell::new(need);
        let mut near: Vec<(f64,usize)> = Vec::new();
        let mut read = |i: usize| {
            let g = self.parts[i].gap(p);
            if g >= need.get() { return }
            near.push((g,i));
            let far = corner(&self.parts[i].patch.at,p);
            // (a margin its rounding does not pass)
            need.set(need.get().min(far+1e-12*(far+norm(p))));
        };
        match &self.tree {
            Some((tree,held,loose)) => {
                tree.query_nearest(|b| norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))*(1.-1e-12),|| need.get(),|i| read(held[i] as usize));
                loose.iter().for_each(|&i| read(i as usize));
            }
            None => (0..self.parts.len()).for_each(&mut read),
        }
        near.retain(|x| x.0 < need.get());
        near.sort_by(|a,b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        near.into_iter().map(|(_,i)| &self.parts[i]).collect()
    }
}

/// Whether the shape's rates turn little over the part, so its second rates may settle it.
fn mild<const P: usize>(bx: [[f64;2];P],patch: &Patch<P>) -> bool {
    patch.bounded() && (0..P).all(|i| bx[i][0] == bx[i][1] || {
        let (m,w) = patch.d[i].iter().fold((0f64,0f64),|(m,w),x| (m.max(x.mid().abs()),w.max(x.hi()-x.lo())));
        w <= m
    })
}

/// `bx` halved along the parameter its point runs farther by; none where it is halved to the last bit.
fn halves<const P: usize>(bx: [[f64;2];P],patch: &Patch<P>) -> Option<[[[f64;2];P];2]> {
    let run = |i: usize| { let m = patch.d[i].iter().fold(0f64,|m,x| m.max(x.mag())); (bx[i][1]-bx[i][0])*m.min(1e300) };
    let i = (0..P).max_by(|&i,&j| run(i).total_cmp(&run(j)))?;
    let c = 0.5*(bx[i][0]+bx[i][1]);
    if !(c > bx[i][0] && c < bx[i][1]) { return None }
    let (mut a,mut b) = (bx,bx);
    a[i][1] = c;
    b[i][0] = c;
    Some([a,b])
}

/// A foot: where, how far off, and whether every enclosure that passed a part over is proved and no
/// part was left unread.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Foot<const P: usize> { pub at: [f64;P],pub d: f64,proved: bool }

impl<const P: usize> Foot<P> {
    /// It, a foot not proved the nearest said in the build's profile (`Meter::report`).
    fn noted(self) -> Foot<P> {
        if !self.proved { crate::util::meter::analysis("a foot not proved the nearest",1) }
        self
    }
}

/// **The nearest point of `s` to `p`** over its `tiles`, `found` a place on it to begin from and
/// `size` its size: no point of it is nearer by more than `SLACK` of it, as far as its
/// enclosures are proved. A shape that encloses nothing (a tube about a spline) is
/// read by its parts' middles alone, each piece in `BLIND` a way, and its foot counted in the
/// build's profile as not proved.
pub(crate) fn nearest<const P: usize>(s: &dyn Shape<P>,p: V,found: ([f64;P],f64),tiles: &Tiles<P>,size: f64) -> Foot<P> {
    search(s,p,found,tiles,size,None).noted()
}

/// **Whether `s` passes within `reach` of `p`** (#699): any place of it as near says it does, and that
/// it does not is said by parts that stand no nearer than `reach`, most of them by their boxes, where
/// `nearest` proves a far point's own foot. None where the search is no proof. Read as `nearest` is.
pub(crate) fn passes<const P: usize>(s: &dyn Shape<P>,p: V,reach: f64,found: ([f64;P],f64),tiles: &Tiles<P>,size: f64) -> Option<bool> {
    let foot = search(s,p,found,tiles,size,Some(reach));
    if foot.d <= reach { Some(true) } else { foot.proved.then_some(false) }
}

/// The search of `nearest`, or, given a `reach`, of `passes`.
fn search<const P: usize>(s: &dyn Shape<P>,p: V,found: ([f64;P],f64),tiles: &Tiles<P>,size: f64,reach: Option<f64>) -> Foot<P> {
    let (mut best,mut d) = found;
    let slack = SLACK*size+16.*f64::EPSILON*(norm(p)+size);
    // how near a place ends it, and how near a part must come to be read
    let enough = reach.map_or(slack,|r| r.max(slack));
    let sought = |d: f64| reach.map_or(d-slack,|r| r.max(slack).min(d-slack));
    // (a point that is no number has no foot: none is sought)
    if !d.is_finite() { return Foot {at:best,d,proved:false} }
    if d <= enough { return Foot {at:best,d,proved:true} }
    let mut proved = true;
    // the parts that may come nearer, the nearest last, so read first
    let mut left: Vec<Left<P>> = s.near(p,sought(d)).map_or_else(|| {
        tiles.near(p,sought(d)).into_iter().map(Left::Kept).collect()
    },|own| own.into_iter().map(Left::Named).collect());
    let mut read = 0;
    while let Some(next) = left.pop() {
        if d <= enough { break }
        let need = sought(d);
        if matches!(&next,Left::Named(n) if n.gap >= need) { continue }
        read += 1;
        if read > MOST { proved = false; break }
        let own;
        let (part,kept): (&Part<P>,Option<&Part<P>>) = match next {
            Left::Kept(t) => (t,Some(t)),
            Left::Own(t) => { own = t; (&own,None) }
            Left::Named(n) => match n.slot.filter(|slot| slot.held().is_some() || tiles.room.take(1)) {
                Some(slot) => { let t = slot.get(|| Box::new(Part::new(s,n.of,n.over))); (t,Some(t)) }
                None => { own = Box::new(Part::new(s,n.of,n.over)); (&own,None) }
            },
        };
        let (bx,patch,whole) = (part.over,&part.patch,&tiles.pieces[part.of]);
        if part.gap(p) >= need { proved &= patch.proved; continue }
        let e = sub3(patch.at,c3(p));
        let g: [Iv;P] = std::array::from_fn(|i| dot3(e,patch.d[i]));
        // its slope: `f` rising along a parameter
        let (mut passed,mut cut) = (false,None);
        for i in 0..P {
            if bx[i][0] == bx[i][1] { continue }
            let (side,edge) = if g[i].lo() > 0. { (0,whole[i][0]) } else if g[i].hi() < 0. { (1,whole[i][1]) } else { continue };
            if bx[i][side] == edge { cut = Some((i,side)) } else { passed = true }
        }
        if passed { proved &= patch.proved; continue }
        if let Some((i,side)) = cut {
            left.push(match kept {
                Some(t) if t.edges[i][side].held().is_some() || tiles.room.take(1) => Left::Kept(t.edges[i][side].get(|| Box::new(t.edge(s,i,side)))),
                _ => Left::Own(Box::new(part.edge(s,i,side))),
            });
            continue;
        }
        if s.clear(bx,p) >= need { continue }
        let c: [f64;P] = bx.map(|x| 0.5*(x[0]+x[1]));
        let half: [f64;P] = bx.map(|x| 0.5*(x[1]-x[0]));
        let mid = part.mid(s);
        let far = distance(mid.0,p);
        // its place along the shape's own ways: a long thin part slanting by `p`, whose box holds it
        if ways(&mid.1).into_iter().any(|n| {
            let run = (0..P).map(|k| half[k]*dot3(c3(n),patch.d[k]).mag()).sum::<f64>();
            (dot(sub(mid.0,p),n).abs()-run)*(1.-1e-12)-16.*f64::EPSILON*(norm(p)+size) >= need
        }) { proved &= patch.proved; continue }
        if far < d {
            let to = newton(s,p,c,*whole);
            if to.1 < d { (best,d) = to; if d <= enough { break } }
        }
        let want = 0.5*sought(d)*sought(d);
        let slope: f64 = (0..P).map(|i| if half[i] > 0. { g[i].mag()*half[i] } else { 0. }).sum();
        if 0.5*far*far-slope >= want { proved &= patch.proved; continue }
        if let Some(bent) = part.bent(s) {
            let h: [[Iv;P];P] = std::array::from_fn(|i| std::array::from_fn(|j| (dot3(patch.d[i],patch.d[j])+dot3(e,bent[i][j])).times(half[i]*half[j])));
            // (the most the second rates take off, a parameter's most run from `y` given)
            let l = least(&h).min(0.);
            let bow = if l < 0. { valley(&e,&patch.d,bent) } else { None };
            let taken = |run: [f64;P]| {
                let round = if l < 0. { (0..P).filter(|&i| half[i] > 0.).map(|i| -0.5*l*(run[i]/half[i]).dpowi(2)).sum() } else { 0. };
                bow.map_or(round,|(j,s)| f64::min(round,-0.5*s*run[j]*run[j]))
            };
            // (no foot in the part nearer than its middle, by more than which it cannot fall short)
            if 0.5*far*far-taken(half) >= want {
                // (from the foot in hand, where the part holds it)
                let from = if (0..P).all(|i| best[i] >= bx[i][0] && best[i] <= bx[i][1]) { best } else { c };
                let (y,near) = newton(s,p,from,bx);
                if near < d { (best,d) = (y,near); if d <= enough { break } }
                let want = 0.5*sought(d)*sought(d);
                let (x,r) = s.at(y);
                let off = sub(x,p);
                let mut low = 0.5*near*near-taken(std::array::from_fn(|i| (bx[i][1]-y[i]).max(y[i]-bx[i][0])));
                for i in 0..P {
                    let g = dot(off,r[i]);
                    low += (g*(bx[i][0]-y[i])).min(g*(bx[i][1]-y[i]));
                }
                if low >= want { proved &= patch.proved; continue }
            }
        }
        if !patch.bounded() && !s.halved_on() && (0..P).all(|i| (bx[i][1]-bx[i][0])*BLIND <= whole[i][1]-whole[i][0]) { proved = false; continue }
        if let Some(t) = kept.filter(|t| t.halves.held().is_some() || tiles.room.take(2)) {
            match t.halves.get(|| t.halved(s).map(Box::new)) {
                Some(two) => left.extend(two.iter().map(Left::Kept)),
                None => proved = false,
            }
        } else {
            match part.halved(s) {
                Some(two) => left.extend(two.map(|t| Left::Own(Box::new(t)))),
                None => proved = false,
            }
        }
    }
    Foot {at:best,d,proved}
}

/// `over` cut at each of `breaks` strictly inside it.
pub(crate) fn cut(over: [f64;2],breaks: Vec<f64>) -> Vec<[f64;2]> {
    let mut at = vec![over[0],over[1]];
    at.extend(breaks.into_iter().filter(|&x| x > over[0] && x < over[1]));
    at.sort_by(f64::total_cmp);
    at.dedup();
    at.windows(2).map(|w| [w[0],w[1]]).collect()
}
