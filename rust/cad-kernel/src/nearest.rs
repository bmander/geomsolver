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
use super::enclose::{c3,dot3,hull3,sub3,Patch,I3};
use super::geom::V;
use crate::util::interval::Iv;
use crate::util::space::{distance,dot,norm,sub};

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
    /// The parts, each with the piece it is of (`Tiles::of`'s order), that may come nearer `p` than
    /// `need`, the nearest last, where the shape finds them itself; else its `Tiles` are read.
    fn near(&self,_p: V,_need: f64) -> Option<Vec<(usize,[[f64;2];P])>> { None }
}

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
    let l = 0.5*(a+c)-(0.5*(a-c)).hypot(b);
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
    }).max_by(|a,b| (a.1*d[a.0].iter().fold(0.,|m: f64,x| m.max(x.mag())).powi(-2)).total_cmp(&(b.1*d[b.0].iter().fold(0.,|m: f64,x| m.max(x.mag())).powi(-2))))
}

/// How near a box comes to `p`.
pub(crate) fn gap(at: &I3,p: V) -> f64 {
    let d: V = std::array::from_fn(|k| (at[k].lo()-p[k]).max(p[k]-at[k].hi()).max(0.));
    norm(d)
}

/// **A shape cut into parts to begin a search from**: the pieces it is smooth within, each halved
/// until a point as near a part as the part is across has one foot on it at most, the squared
/// distance convex over it — or there are `TILES`. Read once of a shape and kept with it, with what
/// each part encloses, so a point beside the shape is settled by what is kept.
pub(crate) struct Tiles<const P: usize> { pieces: Vec<[[f64;2];P]>,parts: Vec<Part<P>> }

/// A part of the piece `of`, and what the shape encloses over it.
#[derive(Clone,Copy)]
struct Part<const P: usize> { of: usize,over: [[f64;2];P],patch: Patch<P>,bent: Option<[[I3;P];P]> }

/// The most parts a shape is cut into before any point is asked of it, beside one a piece.
const TILES: usize = 1024;

/// How far a box runs in space, corner to corner.
fn across(at: &I3) -> f64 { at.iter().map(|x| (x.hi()-x.lo()).powi(2)).sum::<f64>().sqrt() }

impl<const P: usize> Tiles<P> {
    /// The pieces alone, of a shape that finds its parts itself (`Shape::near`).
    pub(crate) fn alone(pieces: Vec<[[f64;2];P]>) -> Tiles<P> { Tiles {pieces,parts:Vec::new()} }
    /// Its pieces.
    pub(crate) fn pieces(&self) -> &[[[f64;2];P]] { &self.pieces }
    pub(crate) fn of(s: &dyn Shape<P>,pieces: Vec<[[f64;2];P]>,size: f64) -> Tiles<P> {
        let mut left: std::collections::VecDeque<(usize,[[f64;2];P])> = pieces.iter().copied().enumerate().collect();
        let mut parts = Vec::new();
        while let Some((of,over)) = left.pop_front() {
            let patch = s.over(over);
            let wide = across(&patch.at);
            let bent = if wide <= size/4. && mild(over,&patch) { s.bent(over) } else { None };
            let one = bent.is_some_and(|b| {
                let (r,half) = (Iv::new(-wide,wide),over.map(|x| 0.5*(x[1]-x[0])));
                let turned = |i: usize,j: usize| (dot3(patch.d[i],patch.d[j])+dot3([r;3],b[i][j])).times(half[i]*half[j]);
                least::<P>(&std::array::from_fn(|i| std::array::from_fn(|j| turned(i,j)))) > 0.
            });
            match (!one && left.len()+parts.len() < TILES).then(|| halves(over,&patch)).flatten() {
                Some([a,b]) => { left.push_back((of,a)); left.push_back((of,b)) }
                None => parts.push(Part {of,over,patch,bent}),
            }
        }
        Tiles {pieces,parts}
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
    let (mut best,mut d) = found;
    let slack = SLACK*size+16.*f64::EPSILON*(norm(p)+size);
    // (a point that is no number has no foot: none is sought)
    if !d.is_finite() { return Foot {at:best,d,proved:false}.noted() }
    if d <= slack { return Foot {at:best,d,proved:true} }
    let mut proved = true;
    // the parts that may come nearer, the nearest last, so read first
    let own = s.near(p,d-slack);
    let mut left: Vec<(usize,[[f64;2];P],Option<&Part<P>>)> = own.map_or_else(|| {
        let mut near: Vec<(f64,&Part<P>)> = tiles.parts.iter().map(|t| (gap(&t.patch.at,p),t)).filter(|g| g.0 < d-slack).collect();
        near.sort_by(|a,b| b.0.total_cmp(&a.0));
        near.into_iter().map(|(_,t)| (t.of,t.over,Some(t))).collect()
    },|own| own.into_iter().map(|(k,bx)| (k,bx,None)).collect());
    let mut read = 0;
    while let Some((k,mut bx,kept)) = left.pop() {
        if d <= slack { break }
        read += 1;
        if read > MOST { proved = false; break }
        let whole = &tiles.pieces[k];
        let need = d-slack;
        if s.clear(bx,p) >= need { continue }
        let patch = kept.map_or_else(|| s.over(bx),|t| t.patch);
        if gap(&patch.at,p) >= need { proved &= patch.proved; continue }
        let e = sub3(patch.at,c3(p));
        let g: [Iv;P] = std::array::from_fn(|i| dot3(e,patch.d[i]));
        // its slope: `f` rising along a parameter
        let (mut passed,mut cut) = (false,false);
        for i in 0..P {
            if bx[i][0] == bx[i][1] { continue }
            let (side,edge) = if g[i].lo() > 0. { (0,whole[i][0]) } else if g[i].hi() < 0. { (1,whole[i][1]) } else { continue };
            if bx[i][side] == edge { bx[i] = [edge;2]; cut = true } else { passed = true }
        }
        if passed { proved &= patch.proved; continue }
        if cut { left.push((k,bx,None)); continue }
        let c: [f64;P] = bx.map(|x| 0.5*(x[0]+x[1]));
        let half: [f64;P] = bx.map(|x| 0.5*(x[1]-x[0]));
        let far = distance(s.at(c).0,p);
        if far < d {
            let to = newton(s,p,c,*whole);
            if to.1 < d { (best,d) = to; if d <= slack { break } }
        }
        let want = 0.5*(d-slack)*(d-slack);
        let slope: f64 = (0..P).map(|i| if half[i] > 0. { g[i].mag()*half[i] } else { 0. }).sum();
        if 0.5*far*far-slope >= want { proved &= patch.proved; continue }
        // its second rates, once its rates turn little over the part
        let bent = kept.and_then(|t| t.bent).or_else(|| if mild(bx,&patch) { s.bent(bx) } else { None });
        if let Some(bent) = bent {
            let h: [[Iv;P];P] = std::array::from_fn(|i| std::array::from_fn(|j| (dot3(patch.d[i],patch.d[j])+dot3(e,bent[i][j])).times(half[i]*half[j])));
            // (the most the second rates take off, a parameter's most run from `y` given)
            let l = least(&h).min(0.);
            let bow = if l < 0. { valley(&e,&patch.d,&bent) } else { None };
            let taken = |run: [f64;P]| {
                let round = if l < 0. { (0..P).filter(|&i| half[i] > 0.).map(|i| -0.5*l*(run[i]/half[i]).powi(2)).sum() } else { 0. };
                bow.map_or(round,|(j,s)| f64::min(round,-0.5*s*run[j]*run[j]))
            };
            // (no foot in the part nearer than its middle, by more than which it cannot fall short)
            if 0.5*far*far-taken(half) >= want {
                // (from the foot in hand, where the part holds it)
                let from = if (0..P).all(|i| best[i] >= bx[i][0] && best[i] <= bx[i][1]) { best } else { c };
                let (y,near) = newton(s,p,from,bx);
                if near < d { (best,d) = (y,near); if d <= slack { break } }
                let want = 0.5*(d-slack)*(d-slack);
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
        if !patch.bounded() && (0..P).all(|i| (bx[i][1]-bx[i][0])*BLIND <= whole[i][1]-whole[i][0]) { proved = false; continue }
        let Some([a,b]) = halves(bx,&patch) else { proved = false; continue };
        left.push((k,a,None));
        left.push((k,b,None));
    }
    Foot {at:best,d,proved}.noted()
}

/// How far off a patch a point is read by the one foot there is beside it, where that is proved
/// (`one_foot`), as a part of the patch's size.
pub(crate) const BESIDE: f64 = 1e-5;

/// The most pairs of parts `one_foot` reads: those left are left out.
const PAIRS: usize = 1 << 13;

/// A patch as `one_foot` reads it: its `u` cut at its breaks, whether every shift of `v` carries it
/// rigidly along itself, whether its `u` runs round onto its own start, and its size.
pub(crate) struct Whole<'a> { pub of: &'a dyn Shape<2>,pub pieces: &'a [[[f64;2];2]],pub slides: bool,pub closed: bool,pub size: f64 }

/// What `Whole::one_foot` proves: a foot nearer than `r` is the only one, but over the stretches `but`
/// of `u`.
#[derive(Clone,Debug)]
pub(crate) struct Alone { r: f64,but: Vec<[f64;2]> }

impl Alone {
    /// Whether a foot at `u`, `d` off, is proved the only one.
    pub(crate) fn holds(&self,u: f64,d: f64) -> bool { d <= self.r && !self.but.iter().any(|b| b[0] <= u && u <= b[1]) }
}

impl Whole<'_> {
    /// **How far off the patch a settled foot is the only one**, proved once of the patch: a radius
    /// `r` such that every two of its places within `2r` of each other lie in one box of parameters
    /// over which the squared distance from any point within `r` of either is convex. Two feet of a
    /// point, each within `r` of it, are two such places, and over their box there is one least. The
    /// pairs of parts are gone down through from the whole patch with itself: a pair is done with
    /// where its boxes stand `2r` apart, or its hull is such a box (`one_foot`'s `bowl`), and else
    /// the longer is halved. A patch that slides along itself is told by its first section alone
    /// against the rest. The widest pairs are read first, and one that will not close before its
    /// parts are `2r` across or `PAIRS` are read — a fold, two parts that touch — leaves out the
    /// stretches of `u` it is of: a foot there is sought over the whole patch. None, and every foot so
    /// sought, where the patch has a crease.
    pub(crate) fn one_foot(&self) -> Option<Alone> {
        let r = BESIDE*self.size;
        if !self.smooth() { return None }
        let whole = [[0.,1.];2];
        let mut left = std::collections::VecDeque::from([(if self.slides { [[0.,1.],[0.,0.]] } else { whole },whole)]);
        let mut read = 0;
        let mut out: Vec<[f64;2]> = Vec::new();
        while let Some((a,b)) = left.pop_front() {
            read += 1;
            // (left out already, both: nothing more is told by it)
            let known = |u: [f64;2]| out.iter().any(|o| o[0] <= u[0] && u[1] <= o[1]);
            if known(a[0]) && known(b[0]) { continue }
            let (pa,pb) = (self.over(a),self.over(b));
            if apart(&pa.at,&pb.at) > 2.*r && pa.proved && pb.proved || self.bowl(a,b,r) { continue }
            if read > PAIRS || across(&pa.at).max(across(&pb.at)) <= 2.*r {
                for u in [a[0],b[0]] { if !out.iter().any(|o| o[0] <= u[0] && u[1] <= o[1]) { out.push(u) } }
                continue
            }
            // the longer halved; a part with itself, into its halves with themselves and each other
            let long = |x: [[f64;2];2],p: &Patch<2>| (0..2).map(|k| run(x,p,k)).fold(0.,f64::max);
            if a == b {
                let [x,y] = halves(a,&pa)?;
                left.extend([(x,x),(x,y),(y,y)]);
            } else if long(a,&pa) > long(b,&pb) { left.extend(halves(a,&pa)?.map(|x| (x,b))) } else { left.extend(halves(b,&pb)?.map(|x| (a,x))) }
        }
        out.sort_by(|a,b| a[0].total_cmp(&b[0]));
        let mut but: Vec<[f64;2]> = Vec::new();
        for u in out {
            match but.last_mut() { Some(l) if u[0] <= l[1] => l[1] = l[1].max(u[1]),_ => but.push(u) }
        }
        Some(Alone {r,but})
    }
    /// Whether its rates run on through every break of `u`, and round its closing.
    fn smooth(&self) -> bool {
        let step = 1e-12;
        let mut at: Vec<[f64;2]> = self.pieces.windows(2).map(|w| [w[0][0][1]-step,w[1][0][0]+step]).collect();
        if self.closed { at.push([1.,0.]) }
        at.into_iter().all(|[a,b]| [0.,1.].into_iter().all(|v| {
            let ((x,[p,_]),(y,[q,_])) = (self.of.at([a,v]),self.of.at([b,v]));
            distance(x,y) <= 1e-9*self.size && distance(p,q) <= 1e-9*(norm(p)+norm(q))
        }))
    }
    /// What it encloses over a box, piece by piece.
    fn over(&self,[u,v]: [[f64;2];2]) -> Patch<2> {
        self.parts(u).into_iter().map(|u| self.of.over([u,v])).reduce(|a,b| Patch {
            at:hull3(a.at,b.at),d:[hull3(a.d[0],b.d[0]),hull3(a.d[1],b.d[1])],proved:a.proved && b.proved
        }).unwrap_or(Patch::ANY)
    }
    /// `u` cut at the breaks it runs through.
    fn parts(&self,u: [f64;2]) -> Vec<[f64;2]> {
        self.pieces.iter().filter(|p| p[0][0] <= u[1] && p[0][1] >= u[0])
            .map(|p| [u[0].max(p[0][0]),u[1].min(p[0][1])])
            .filter(|x| x[1] > x[0] || u[0] == u[1]).collect()
    }
    /// **Whether the squared distance is a bowl over the box about `a` and `b`** from every point
    /// within `r` of the patch there: with `M` the products of its two rates at the box's middle, its
    /// Hessian at least `M/2` and its rates' products at most `2M` all over it. So from a foot `y` of
    /// slope `g` there is nothing in the box lower than `f(y) − 2 gᵀG⁻¹g`, `G` the rates' products
    /// at `y` (`settled`). Read along one rate and across it, as `valley`.
    fn bowl(&self,a: [[f64;2];2],b: [[f64;2];2],r: f64) -> bool {
        let v = [a[1][0].min(b[1][0]),a[1][1].max(b[1][1])];
        let u = [a[0][0].min(b[0][0]),a[0][1].max(b[0][1])];
        // (round a closed section's seam, where that is the shorter way)
        let between = [a[0][1].min(b[0][1]),a[0][0].max(b[0][0])];
        let (mut us,mid) = if self.closed && between[1]-between[0] > 0.5 {
            let mut us = self.parts([0.,between[0]]);
            us.extend(self.parts([between[1],1.]));
            (us,0.)
        } else { (self.parts(u),0.5*(u[0]+u[1])) };
        us.dedup();
        let patches: Vec<([[f64;2];2],Patch<2>)> = us.into_iter().map(|u| ([u,v],self.of.over([u,v]))).collect();
        let Some(all) = patches.iter().map(|p| p.1.at).reduce(hull3) else { return false };
        let wide = across(&all)+r;
        // (no box a quarter as wide as the patch is a bowl worth reading for)
        if !(wide <= 0.5*self.size) || !patches.iter().all(|p| p.1.bounded() && p.1.proved) { return false }
        let (_,[p,q]) = self.of.at([mid,0.5*(v[0]+v[1])]);
        let k = dot(p,q)/dot(p,p);
        if !k.is_finite() { return false }
        let t = [0,1,2].map(|i| q[i]-k*p[i]);
        let (pp,tt,k) = (Iv::point(dot(p,p)),Iv::point(dot(t,t)),Iv::point(k));
        let less = |x: I3,y: I3| -> I3 { std::array::from_fn(|i| x[i]-y[i]*k) };
        // from a point within `r` of the box's to any of the box's: along its rates, over the box, and
        // `r` — nearly square to the way they turn, so read against them and not as a ball
        let ways = patches.iter().map(|p| p.1.d).reduce(|a,b| [hull3(a[0],b[0]),hull3(a[1],b[1])]).unwrap_or(Patch::<2>::ANY.d);
        let long = [patches.iter().map(|p| p.0[0][1]-p.0[0][0]).sum::<f64>(),v[1]-v[0]];
        let along = |x: I3| -> Iv {
            let far = norm([0,1,2].map(|i| x[i].mag()));
            let m = (long[0]*dot3(ways[0],x).mag()+long[1]*dot3(ways[1],x).mag()+r*far).min(wide*far)*(1.+8.*f64::EPSILON);
            Iv::new(-m,m)
        };
        let positive = |a: Iv,b: Iv,c: Iv| a.lo() > 0. && c.lo() > 0. && a.lo()*c.lo() > b.mag()*b.mag()*(1.+8.*f64::EPSILON);
        patches.into_iter().all(|(bx,patch)| {
            let Some(b) = self.of.bent(bx) else { return false };
            let [p,q] = patch.d;
            let t = less(q,p);
            let (pt,ts) = (less(b[0][1],b[0][0]),less(less(b[1][1],b[0][1]),less(b[0][1],b[0][0])));
            let (gpp,gpt,gtt) = (dot3(p,p),dot3(p,t),dot3(t,t));
            positive(pp.times(2.)-gpp,gpt,tt.times(2.)-gtt)
                && positive(gpp+along(b[0][0])-pp.times(0.5),gpt+along(pt),gtt+along(ts)-tt.times(0.5))
        })
    }
    /// **Whether the foot `x`, within `one_foot` of `p`, is the nearest**, to `nearest`'s own slack:
    /// the slope left there takes off no more (`bowl`).
    pub(crate) fn settled(&self,p: V,x: [f64;2]) -> bool {
        let (at,d) = self.of.at(x);
        let e = sub(at,p);
        let far = norm(e);
        let slack = SLACK*self.size;
        if far <= slack { return true }
        let g: [f64;2] = std::array::from_fn(|k| {
            let g = dot(e,d[k]);
            let held = !(k == 0 && self.closed) && (x[k] <= 0. && g >= 0. || x[k] >= 1. && g <= 0.);
            if held { 0. } else { g }
        });
        let gram: [[f64;2];2] = std::array::from_fn(|i| std::array::from_fn(|j| dot(d[i],d[j])));
        step(gram,g,[true;2]).is_some_and(|s| -2.*(s[0]*g[0]+s[1]*g[1]) <= (far-0.5*slack)*slack)
    }
}

/// How far a box's point runs along its parameter `k`, at the most.
fn run<const P: usize>(bx: [[f64;2];P],patch: &Patch<P>,k: usize) -> f64 {
    let m = patch.d[k].iter().fold(0f64,|m,x| m.max(x.mag()));
    (bx[k][1]-bx[k][0])*m.min(1e300)
}

/// How near two boxes stand.
fn apart(a: &I3,b: &I3) -> f64 { gap(&sub3(*a,*b),[0.;3]) }

/// `over` cut at each of `breaks` strictly inside it.
pub(crate) fn cut(over: [f64;2],breaks: Vec<f64>) -> Vec<[f64;2]> {
    let mut at = vec![over[0],over[1]];
    at.extend(breaks.into_iter().filter(|&x| x > over[0] && x < over[1]));
    at.sort_by(f64::total_cmp);
    at.dedup();
    at.windows(2).map(|w| [w[0],w[1]]).collect()
}
