//! **A sheet's foot proved nearest** (`geom::net_search`): whether any of a B-spline sheet comes
//! nearer a point than the foot in hand, read off its spans' Bézier points.
//!
//! No point of a Bézier patch stands nearer `p` than `t` where every Bernstein coefficient of
//! `|A|² − t² w²` is nought or more, `A = Σ wᵢⱼ (Pᵢⱼ − p) B` its points about `p` in homogeneous
//! coordinates and `w` its weight: on a patch `h` across the coefficients stand within `O(h²)` of
//! the distance squared itself, where the patch's box stands `O(h)` off it. A patch they do not
//! settle is halved across its longer way and each half read; a corner of one nearer than the foot
//! is where Newton's method starts for a nearer one.
//!
//! By the foot itself that takes patches as small as the point is near the sheet: along a sheet
//! whose two rates lean toward one another the coefficient of `uv` is less than nought however flat
//! it is. There the patch is read by **its convexity** (`convex`): where the coefficients of the
//! form's second rates say it is convex, it stands nowhere under its tangent plane at any place of
//! it, and the plane is taken at its least.
//!
//! The foot is held to a slack, so the halving ends by itself and there is no budget to run out
//! of: at a patch small enough the distance squared is within the slack all over it. Each reading
//! is held past the rounding of its own terms (`ROUNDED`), a patch's falling with the patch, so
//! what rounding might hide is halved and not cleared: every answer is proved.
//!
//! `standing` asks the other question, an offset's: of the places a point stands square to, the one
//! it stands nearest a given distance off, by the same halving; and `stands_nowhere` proves that
//! there is none for every point of a ball at once.
use crate::util::fmath::Det;
use super::{net_settle,Stood,Uv,EMPTY,V};
use crate::nurbs::{Net,NetIndex};
use crate::util::space::{cross,distance,dot,norm,normalised,sub};
use std::sync::Arc;

/// A Bézier point about the point asked, times its weight, and the weight.
pub(super) type Lift = [f64;4];

/// A patch of a span: its parameters and its Bézier points, `u` by rows.
pub(super) struct Part { pub(super) uv: [[f64;2];2],pub(super) q: Vec<Lift> }

/// The binomials `C(n, 0), …, C(n, n)`.
fn binomials(n: usize) -> Vec<f64> {
    let mut c = vec![1.;n+1];
    for i in 1..=n { c[i] = c[i-1]*(n+1-i) as f64/i as f64 }
    c
}

/// What a coefficient of `|A|² − t² w²` may stand off by rounding, as a part of the largest square
/// it is summed from: a few dozen terms, each a few roundings.
const ROUNDED: f64 = 64.*f64::EPSILON;

/// The places a convex patch's tangent plane is taken at, the first by the foot.
const LOWERED: usize = 4;

/// **What the patches of a sheet are read by**, of its two degrees: for each two of its Bézier points,
/// the second no earlier than the first, the coefficient of `|A|² − t² w²` their product goes to and how
/// many times over (`pairs`, by the first in turn), what each coefficient is over (`over`), and the
/// parts a form's coefficients are raised by (`Raised`). Worked out once and kept in the sheet
/// (`nurbs::NetKept`): at every foot, a proof of nine patches spent as long on them as on the patches.
#[derive(Clone,Debug,PartialEq)]
pub(crate) struct Tables { pairs: Vec<(u32,f64)>,over: Vec<f64>,raise: [Raised;2] }

/// The patches of a sheet read for one search: its degrees and its tables; and the room it is all
/// worked out in, a patch's poles with the rest (`spare`).
struct Reader<'a> {
    degrees: [usize;2],tables: &'a Tables,
    sum: Vec<f64>,room: Vec<Lift>,rates: [Vec<f64>;4],spare: Vec<Vec<Lift>>,
}

/// The parts the coefficients of a form of degree `m − 1` and of degree `m − 2` go into the `k`th of
/// degree `m` by: each of the lower form's that reaches it, by how many ways of choosing `k` of `m`
/// it has.
#[derive(Clone,Debug,PartialEq)]
struct Raised { once: Vec<[f64;2]>,twice: Vec<[f64;3]> }

impl Raised {
    fn new(m: usize) -> Raised {
        // (a form of no degree is raised from none)
        let (one,whole) = (m.max(1) as f64,if m > 1 { m as f64*(m as f64-1.) } else { 1. });
        Raised {
            once:(0..=m).map(|k| [k as f64/one,(m-k) as f64/one]).collect(),
            twice:(0..=m).map(|k| { let (m,k) = (m as f64,k as f64); [k*(k-1.)/whole,2.*k*(m-k)/whole,(m-k)*(m-k-1.)/whole] }).collect(),
        }
    }
}

impl Tables {
    pub(crate) fn new(du: usize,dv: usize) -> Tables {
        let ([bu,bv],[cu,cv]) = ([du,dv].map(binomials),[2*du,2*dv].map(binomials));
        let (n,w) = ((du+1)*(dv+1),dv+1);
        let pairs = (0..n).flat_map(|x| (x..n).map(move |y| (x,y))).map(|(x,y)| {
            let ((i,j),(k,l)) = ((x/w,x%w),(y/w,y%w));
            (((i+k)*(2*dv+1)+j+l) as u32,if x == y { 1. } else { 2. }*bu[i]*bv[j]*bu[k]*bv[l])
        }).collect();
        Tables {pairs,over:cu.iter().flat_map(|a| cv.iter().map(move |b| a*b)).collect(),
            raise:[Raised::new(2*du),Raised::new(2*dv)]}
    }
}

impl Reader<'_> {
    fn new(net: &Net) -> Reader<'_> {
        let [du,dv] = [net.du,net.dv];
        Reader {degrees:[du,dv],tables:net.proof(),sum:vec![0.;(2*du+1)*(2*dv+1)],room:Vec::new(),
            rates:Default::default(),spare:Vec::new()}
    }

    /// Whether no point of `part` stands nearer the point asked than `t`: past the plane `t` out
    /// toward its middle pole, all of it; or by the coefficients of `|A|² − t² w²`; or by the
    /// plane that touches it at its least, where it is convex (sought from `foot`); or across the way
    /// it runs longest.
    fn clear(&mut self,part: &Part,t: f64,foot: Uv) -> bool {
        let ([du,dv],q) = (self.degrees,&part.q);
        let w = dv+1;
        let m = q[(du/2)*w+dv/2];
        let l = norm([m[0],m[1],m[2]]);
        let (square,mut most) = (t*t,0f64);
        for a in q { most = most.max(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]+square*a[3]*a[3]) }
        let rounded = ROUNDED*most;
        // (`rounded` is of a square: the plane's own reading, a length times `l`, rounds alike)
        let past = |a: &Lift| a[0]*m[0]+a[1]*m[1]+a[2]*m[2]-t*l*a[3] >= rounded;
        if l > 0. && q.iter().all(past) { return true }
        self.sum.fill(0.);
        let mut pairs = &self.tables.pairs[..];
        for (x,a) in q.iter().enumerate() {
            let (by,rest) = pairs.split_at(q.len()-x);
            pairs = rest;
            let a = [a[0],a[1],a[2],square*a[3]];
            for (b,&(to,by)) in q[x..].iter().zip(by) {
                self.sum[to as usize] += by*(a[0]*b[0]+a[1]*b[1]+a[2]*b[2]-a[3]*b[3]);
            }
        }
        for (s,over) in self.sum.iter_mut().zip(&self.tables.over) { *s /= over }
        self.sum.iter().all(|&s| s >= rounded) || self.convex(part,t,foot,rounded) || self.across(q,rounded)
    }

    /// Whether `part` stands `t` or more from the point across the way it runs longest: `T` the longer
    /// of its diagonals, `|A|² − (A · T)² − t² w²` nought or more by its coefficients, `g`'s in `sum`
    /// (taken off them there). True of any `T`, and what settles a sheet along a curve of its
    /// parameters it hardly moves over, its two rates run together: it runs on across that curve, by
    /// a length its coefficients take for a way nearer, and stands as far across all along it. (By
    /// `g` alone such patches had to be as small as the point is near: a rack's wall 0.13 long, its
    /// points 1.4e-7 off it, took 50,000 of them a foot, a tenth of a second.)
    fn across(&mut self,q: &[Lift],rounded: f64) -> bool {
        let ([du,dv],w) = (self.degrees,self.degrees[1]+1);
        let at = |i: usize| -> V { std::array::from_fn(|c| q[i][c]/q[i][3]) };
        let [a,b] = [(0,du*w+dv),(dv,du*w)].map(|(i,j)| sub(at(j),at(i)));
        let Some(way) = normalised(if norm(a) >= norm(b) { a } else { b }) else { return false };
        let along: Vec<f64> = q.iter().map(|a| a[0]*way[0]+a[1]*way[1]+a[2]*way[2]).collect();
        let mut pairs = &self.tables.pairs[..];
        for (x,a) in along.iter().enumerate() {
            let (by,rest) = pairs.split_at(q.len()-x);
            pairs = rest;
            for (b,&(to,by)) in along[x..].iter().zip(by) { self.sum[to as usize] -= by*a*b/self.tables.over[to as usize] }
        }
        self.sum.iter().all(|&s| s >= 2.*rounded)
    }

    /// Whether `g = |A|² − t² w²`, its coefficients in `sum`, is convex over `part` and nought or
    /// more by its tangent plane at its least place, sought from the one nearest `foot`. Its second rates are
    /// written as forms of `g`'s own degrees (`Raised`), so at every place the matrix of the three
    /// is a mean of the matrices of their coefficients, and is positive where each of those is. (The
    /// least and the most of each rate taken apart say so only of patches as small as the square of
    /// the sine the sheet's rates meet at: along a line inside a sheet where the two run together a
    /// foot was proved by thousands of patches, a tenth of a second each.)
    fn convex(&mut self,part: &Part,t: f64,foot: Uv,rounded: f64) -> bool {
        let [du,dv] = self.degrees;
        let (m,n) = (2*du,2*dv);
        let (mu,mv) = (m as f64,n as f64);
        let (ru,rv,ruv) = (4.*mu*(mu-1.)*rounded,4.*mv*(mv-1.)*rounded,4.*mu*mv*rounded);
        // the coefficients of the three second rates, each once: of the rate along the first way twice,
        // of the second twice, and of the two raised already to the degree `n`; two rows or places of
        // nought before them and one after, for a coefficient raised by fewer than its three
        let across = n+4;
        let Reader {sum,rates,tables:Tables {raise,..},..} = self;
        let g = |i: usize,j: usize| sum[i*(n+1)+j];
        for r in rates.iter_mut() { r.clear(); r.resize((m+4)*across,0.) }
        let [uu,vv,uv,bend] = rates;
        for i in 0..=m {
            let row = (i+2)*across+2;
            for j in 0..=n {
                if i+2 <= m { uu[row+j] = mu*(mu-1.)*(g(i,j)-2.*g(i+1,j)+g(i+2,j)) }
                if j+2 <= n { vv[row+j] = mv*(mv-1.)*(g(i,j)-2.*g(i,j+1)+g(i,j+2)) }
                if i < m && j < n { uv[row+j] = mu*mv*(g(i+1,j+1)-g(i+1,j)-g(i,j+1)+g(i,j)) }
            }
            for j in 0..=n { let [a,b] = raise[1].once[j]; bend[row+j] = a*uv[row+j-1]+b*uv[row+j] }
            for j in 0..=n {
                let at = row+j;
                let ([a0,a1,a2],[c0,c1,c2],[b0,b1]) = (raise[0].twice[i],raise[1].twice[j],raise[0].once[i]);
                let a = a0*uu[at-2*across]+a1*uu[at-across]+a2*uu[at]-ru;
                let c = c0*vv[at-2]+c1*vv[at-1]+c2*vv[at]-rv;
                if !(a >= 0. && c >= 0.) { return false }
                let b = (b0*bend[at-across]+b1*bend[at]).abs()+ruv;
                if !(a*c >= b*b) { return false }
            }
        }
        let mut x: Uv = std::array::from_fn(|k| {
            let [a,z] = part.uv[k];
            ((foot[k]-a)/(z-a)).clamp(0.,1.)
        });
        // (a convex form stands over its tangent plane at any place, and highest of them all over the
        // one at its least: a few of Newton's steps from the foot, held to the patch, come to it. A
        // foot a hair past the patch's edge is not over its least where the two rates lean: the
        // plane there fell under nought far off, and the patch was halved down to that hair.)
        for step in 0..LOWERED {
            let (g,[gu,gv]) = self.plane(part,t,x);
            let least = |g: f64,x: f64| (-g*x).min(g*(1.-x));
            if g+least(gu,x[0])+least(gv,x[1]) >= rounded { return true }
            if step+1 == LOWERED { break }
            let g = |i: usize,j: usize| self.sum[i*(n+1)+j];
            let basis = |deg: usize,x: f64| -> Vec<f64> {
                let c = binomials(deg);
                (0..=deg).map(|i| c[i]*x.dpowi(i as i32)*(1.-x).dpowi((deg-i) as i32)).collect()
            };
            let mean = |m: usize,n: usize,of: &dyn Fn(usize,usize) -> f64| -> f64 {
                let bv = basis(n,x[1]);
                basis(m,x[0]).iter().enumerate()
                    .map(|(i,b)| b*bv.iter().enumerate().map(|(j,c)| c*of(i,j)).sum::<f64>()).sum()
            };
            let a = mean(m-2,n,&|i,j| mu*(mu-1.)*(g(i,j)-2.*g(i+1,j)+g(i+2,j)));
            let c = mean(m,n-2,&|i,j| mv*(mv-1.)*(g(i,j)-2.*g(i,j+1)+g(i,j+2)));
            let b = mean(m-1,n-1,&|i,j| mu*mv*(g(i+1,j+1)-g(i+1,j)-g(i,j+1)+g(i,j)));
            // (a parameter at a bound its rate runs down past is held there)
            let held = |g: f64,x: f64| (x == 0. && g >= 0.) || (x == 1. && g <= 0.);
            let to = match (held(gu,x[0]),held(gv,x[1])) {
                (true,true) => break,
                (true,false) => [x[0],x[1]-gv/c],
                (false,true) => [x[0]-gu/a,x[1]],
                (false,false) => {
                    let det = a*c-b*b;
                    [x[0]-(c*gu-b*gv)/det,x[1]-(a*gv-b*gu)/det]
                }
            };
            if !(to[0].is_finite() && to[1].is_finite()) { break }
            x = to.map(|x| x.clamp(0.,1.));
        }
        false
    }

    /// `g = |A|² − t² w²` of `part` at `x`, a part of its way along each parameter, and its rates.
    fn plane(&mut self,part: &Part,t: f64,x: Uv) -> (f64,[f64;2]) {
        let [du,dv] = self.degrees;
        // de Casteljau's steps to the last two each way: the patch's point there and its two rates
        let (q,w) = (&mut self.room,dv+1);
        q.clear();
        q.extend_from_slice(&part.q);
        let lerp = |a: Lift,b: Lift,t: f64| -> Lift { std::array::from_fn(|c| (1.-t)*a[c]+t*b[c]) };
        for i in 0..=du { for l in (2..=dv).rev() { for j in 0..l {
            q[i*w+j] = lerp(q[i*w+j],q[i*w+j+1],x[1]);
        } } }
        for l in (2..=du).rev() { for i in 0..l { for j in 0..2 {
            q[i*w+j] = lerp(q[i*w+j],q[(i+1)*w+j],x[0]);
        } } }
        let (low,high) = (lerp(q[0],q[1],x[1]),lerp(q[w],q[w+1],x[1]));
        let (left,right) = (lerp(q[0],q[w],x[0]),lerp(q[1],q[w+1],x[0]));
        let at = lerp(low,high,x[0]);
        let with = |a: Lift| at[0]*a[0]+at[1]*a[1]+at[2]*a[2]-t*t*at[3]*a[3];
        let rate = |deg: usize,a: Lift,b: Lift| {
            2.*deg as f64*with(std::array::from_fn(|c| b[c]-a[c]))
        };
        (with(at),[rate(du,low,high),rate(dv,left,right)])
    }
}

/// `part` halved across the way `across`, or the one its poles run longer, by de Casteljau's steps: one half in the room it
/// had, the other's from `spare`.
pub(super) fn halves(part: Part,[du,dv]: [usize;2],across: Option<usize>,spare: &mut Vec<Vec<Lift>>) -> [Part;2] {
    let (q,w) = (&part.q,dv+1);
    let apart = |a: Lift,b: Lift| (0..3).map(|c| (a[c]-b[c]).dpowi(2)).sum::<f64>();
    let (mut longu,mut longv) = (0f64,0f64);
    for i in 0..=du { for j in 0..=dv {
        if i < du { longu = longu.max(apart(q[i*w+j],q[(i+1)*w+j])) }
        if j < dv { longv = longv.max(apart(q[i*w+j],q[i*w+j+1])) }
    } }
    let k = across.unwrap_or(if longu*(du*du) as f64 >= longv*(dv*dv) as f64 { 0 } else { 1 });
    let (deg,lines) = if k == 0 { (du,dv) } else { (dv,du) };
    let at = |i: usize,line: usize| if k == 0 { i*w+line } else { line*w+i };
    let mut high = spare.pop().unwrap_or_default();
    high.clear();
    high.extend_from_slice(q);
    let mut low = part.q;
    for line in 0..=lines {
        for r in 1..=deg {
            for i in (r..=deg).rev() {
                let (x,y) = (low[at(i-1,line)],low[at(i,line)]);
                low[at(i,line)] = std::array::from_fn(|c| 0.5*(x[c]+y[c]));
            }
            high[at(deg-r,line)] = low[at(deg,line)];
        }
    }
    let middle = 0.5*(part.uv[k][0]+part.uv[k][1]);
    let (mut a,mut b) = (part.uv,part.uv);
    (a[k][1],b[k][0]) = (middle,middle);
    [Part {uv:a,q:low},Part {uv:b,q:high}]
}

/// Whether the `i`th span of `n` stands `t` or more from `p` by its poles alone: each past the plane
/// `t` out toward the middle of its box, and so the span, a mean of them. Read before the span is
/// written by Bézier points, at a twentieth of the cost: of a net of many spans hundreds have
/// boxes nearer than a far point's foot, and all but the few about the foot are settled here.
pub(super) fn past(n: &Net,index: &NetIndex,p: V,i: usize,t: f64,rounding: f64) -> bool {
    let [us,vs] = &index.ways;
    let (ku,kv) = (us[i/vs.len()].0,vs[i%vs.len()].0);
    let b = index.boxes[i];
    let Some(way) = normalised(std::array::from_fn(|k| 0.5*(b.lo[k]+b.hi[k])-p[k])) else { return false };
    let out = t+rounding;
    n.poles[ku-n.du..=ku].iter().all(|row| row[kv-n.dv..=kv].iter().all(|q| {
        (q[0]-p[0])*way[0]+(q[1]-p[1])*way[1]+(q[2]-p[2])*way[2] >= out
    }))
}

/// The `i`th span of `n` as its Bézier patch about `p`, by the weights its index keeps.
pub(super) fn span(n: &Net,index: &NetIndex,p: V,i: usize,spare: &mut Vec<Vec<Lift>>) -> Part {
    let (du,dv,w) = (n.du,n.dv,n.dv+1);
    let [us,vs] = &index.ways;
    let ((ku,wu),(kv,wv)) = (&us[i/vs.len()],&vs[i%vs.len()]);
    // (each pole taken less `p` first, so a patch by it is read to rounding of its own size)
    let lifted = |i: usize,j: usize| -> Lift {
        let (q,w) = (n.poles[i][j],n.weights.as_ref().map_or(1.,|w| w[i][j]));
        [w*(q[0]-p[0]),w*(q[1]-p[1]),w*(q[2]-p[2]),w]
    };
    let mut room = || { let mut q = spare.pop().unwrap_or_default(); q.clear(); q.resize((du+1)*w,[0.;4]); q };
    let (mut rows,mut q) = (room(),room());
    for i in 0..=du { for m in 0..=dv {
        let l = lifted(ku-du+i,kv-dv+m);
        for j in 0..=dv { for c in 0..4 { rows[i*w+j][c] += wv[j][m]*l[c] } }
    } }
    for i in 0..=du { for m in 0..=du { for j in 0..=dv {
        for c in 0..4 { q[i*w+j][c] += wu[i][m]*rows[m*w+j][c] }
    } } }
    spare.push(rows);
    Part {uv:index.spans[i],q}
}

/// **The foot of `p` on `net` no point of the sheet is nearer than, but for `slack`**: `found`, a
/// place on it and how far it stands, where the spans prove it so, else the nearest foot Newton's
/// method comes to from where they come nearer. The spans are read nearest first by their boxes,
/// and none whose box is no nearer.
pub(super) fn nearest(net: &Arc<Net>,p: V,found: (f64,Uv),slack: f64) -> Uv {
    if !(found.0.is_finite() && norm(p).is_finite()) { return found.1 }
    let n: &Net = net;
    let rounding = 1e-12*(1.+norm(p)+found.0);
    let slack = slack.max(rounding);
    let index = crate::nurbs::net_index(net);
    let (degrees,w) = ([n.du,n.dv],n.dv+1);
    let best = std::cell::Cell::new(found);
    let within = || best.get().0-slack;
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let (mut parts,mut read): (Vec<Part>,u64) = (Vec::new(),0);
    let mut reader = Reader::new(n);
    index.tree.query_nearest(gap,within,|i| {
        let t = within();
        if t <= 0. || past(n,index,p,i,t,rounding) { return }
        parts.push(span(n,index,p,i,&mut reader.spare));
        while let Some(part) = parts.pop() {
            let t = within();
            if t <= 0. { parts.clear(); return }
            read += 1;
            if reader.clear(&part,t,best.get().1) { reader.spare.push(part.q); continue }
            for (a,i) in [(0,0),(0,n.dv),(n.du,0),(n.du,n.dv)].into_iter().enumerate() {
                let c = part.q[i.0*w+i.1];
                if norm([c[0],c[1],c[2]]) >= (best.get().0-rounding)*c[3] { continue }
                let uv = [part.uv[0][a/2],part.uv[1][a%2]];
                let stood = Stood::nowhere();
                stood.at(distance(n.point(uv[0],uv[1]),p),uv);
                if let Some((d,uv)) = net_settle(n,p,uv,&stood) { stood.at(d,uv) }
                if stood.0.get().0 < best.get().0 { best.set(stood.0.get()) }
            }
            parts.extend(halves(part,degrees,None,&mut reader.spare));
        }
    });
    crate::util::context::count(crate::util::context::Count::Patches,read);
    best.get().1
}

/// **What the product of two Bernstein forms of one parameter weighs each pair of coefficients by**:
/// `C(m, i) C(n, k) / C(m+n, i+k)`, `i` by rows.
struct Pairs { across: usize,by: Vec<f64> }

impl Pairs {
    fn new(m: usize,n: usize) -> Pairs {
        let (a,b,c) = (binomials(m),binomials(n),binomials(m+n));
        Pairs {across:n+1,by:(0..=m).flat_map(|i| (0..=n).map(move |k| (i,k))).map(|(i,k)| a[i]*b[k]/c[i+k]).collect()}
    }
    fn row(&self,i: usize) -> &[f64] { &self.by[i*self.across..(i+1)*self.across] }
}

/// Add `by` times the product of two Bernstein forms to `out`, `u` by rows, their pairs weighed each way.
fn add_product(out: &mut [f64],by: f64,a: &[f64],b: &[f64],[u,v]: &[Pairs;2]) {
    let (wa,wb) = (v.by.len()/v.across,v.across);
    let w = wa+wb-1;
    for (i,ra) in a.chunks_exact(wa).enumerate() { for (k,(rb,cu)) in b.chunks_exact(wb).zip(u.row(i)).enumerate() {
        let row = &mut out[(i+k)*w..(i+k+1)*w];
        for (j,x) in ra.iter().enumerate() {
            let x = by*cu*x;
            for ((o,y),cv) in row[j..].iter_mut().zip(rb).zip(v.row(j)) { *o += x*cv*y }
        }
    } }
}

/// The pairs' weights the products of one sheet's forms are read by (`squared`, `slopes`): of a
/// coordinate by itself; and, for each way, of the square's rate by the weight and the square by the
/// weight's rate.
struct Products { degrees: [usize;2],weighted: bool,square: [Pairs;2],rates: [[[Pairs;2];2];2] }

impl Products {
    fn new(d: [usize;2],weighted: bool) -> Products {
        let of = |a: [usize;2],b: [usize;2]| [Pairs::new(a[0],b[0]),Pairs::new(a[1],b[1])];
        let less = |mut e: [usize;2],k: usize| { e[k] -= 1; e };
        let twice = [2*d[0],2*d[1]];
        Products {degrees:d,weighted,square:of(d,d),rates:std::array::from_fn(|k| [of(less(twice,k),d),of(twice,less(d,k))])}
    }
}

/// The rate along way `k` of a Bernstein form of degrees `d`, over its patch taken as one, and the
/// rate's own degrees.
fn rate(a: &[f64],d: [usize;2],k: usize) -> (Vec<f64>,[usize;2]) {
    let w = d[1]+1;
    let mut e = d;
    e[k] -= 1;
    let step = if k == 0 { w } else { 1 };
    let at = |i: usize,j: usize| d[k] as f64*(a[i*w+j+step]-a[i*w+j]);
    ((0..=e[0]).flat_map(|i| (0..=e[1]).map(move |j| (i,j))).map(|(i,j)| at(i,j)).collect(),e)
}

/// The square of the distance of a part's points from the point asked, times that of their weight,
/// and the square of the weight: each a Bernstein form of twice the sheet's degrees.
struct Squared { off: Vec<f64>,weight: Vec<f64>,twice: [usize;2],most: f64 }

fn squared(part: &Part,by: &Products) -> Squared {
    let [du,dv] = by.degrees;
    let (w,across) = (dv+1,2*dv+1);
    let mut off = vec![0.;(2*du+1)*across];
    let mut weight = vec![if by.weighted { 0. } else { part.q[0][3]*part.q[0][3] };off.len()];
    for (x,a) in part.q.iter().enumerate() {
        let (i,j) = (x/w,x%w);
        for (y,b) in part.q.iter().enumerate().skip(x) {
            let (k,l) = (y/w,y%w);
            let c = by.square[0].row(i)[k]*by.square[1].row(j)[l]*if x == y { 1. } else { 2. };
            let at = (i+k)*across+j+l;
            off[at] += c*(a[0]*b[0]+a[1]*b[1]+a[2]*b[2]);
            if by.weighted { weight[at] += c*a[3]*b[3] }
        }
    }
    let most = off.iter().fold(0f64,|m,x| m.max(x.abs()));
    Squared {off,weight,twice:[2*du,2*dv],most}
}

impl Squared {
    /// Whether every point of the part stands nearer than `near`, or every one farther than `far`:
    /// `|A|² − r² w²` of one sign. Of a part of a ball about the point asked, all as far, told at
    /// once, where its box is halved to the width of the gap.
    fn outside(&self,near: f64,far: f64) -> bool {
        let rounded = |r: f64| ROUNDED*(self.most+r*r*self.weight.iter().fold(0f64,|m,w| m.max(*w)));
        let mut each = self.off.iter().zip(&self.weight);
        (near > 0. && { let e = rounded(near); each.clone().all(|(a,w)| a-near*near*w < -e) })
            || { let e = rounded(far); each.all(|(a,w)| a-far*far*w > e) }
    }
}

/// A Bernstein form, its degrees, and what of it rounding may be.
type Slope = (Vec<f64>,[usize;2],f64);

/// The rate along way `k` of the distance of `part`'s points from the point asked, but for a
/// positive factor (`|A|²/w²` has the rate `(|A|²' w − 2 |A|² w') / w³`, and this is `w³` of it).
fn slope(part: &Part,sq: &Squared,by: &Products,k: usize) -> Slope {
    let d = by.degrees;
    let (r,e) = rate(&sq.off,sq.twice,k);
    let (form,e) = if by.weighted {
        let w: Vec<f64> = part.q.iter().map(|a| a[3]).collect();
        let (wr,_) = rate(&w,d,k);
        let e = [e[0]+d[0],e[1]+d[1]];
        let mut form = vec![0.;(e[0]+1)*(e[1]+1)];
        let [square_moves,weight_moves] = &by.rates[k];
        add_product(&mut form,1.,&r,&w,square_moves);
        add_product(&mut form,-2.,&sq.off,&wr,weight_moves);
        (form,e)
    } else { (r,e) };
    let heavy = part.q.iter().fold(0f64,|m,a| m.max(a[3]));
    (form,e,ROUNDED*(2*d[k]) as f64*sq.most*if by.weighted { heavy } else { 1. })
}

/// Whether the distance falls or rises all across a part along the way `slope` is of: no place of it
/// is square to the point.
fn leans(s: &Slope) -> bool { leans_past(s,0.) }

/// `leans`, the slope moved by up to `by` either way.
fn leans_past((form,_,e): &Slope,by: f64) -> bool {
    let e = e+by;
    form.iter().all(|g| *g > e) || form.iter().all(|g| *g < -e)
}

/// **Whether a part holds one place square to the point at most**: the two rates of the distance,
/// taken as a map of the part's rectangle, take no value twice where each rate's own way has a rate
/// of one sign all over it, and so has the determinant, as their product's (Gale and Nikaido).
fn single(slopes: &[Slope;2]) -> bool {
    use crate::util::interval::Iv;
    let of = |k: usize,way: usize| {
        let (form,d,rounded) = &slopes[k];
        if d[way] == 0 { return Iv::new(0.,0.) }
        let (lo,hi) = rate(form,*d,way).0.into_iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),x| (l.min(x),h.max(x)));
        let e = 2.*d[way] as f64*rounded;
        Iv::new(lo-e,hi+e)
    };
    let sign = |i: Iv| if i.lo() > 0. { 1 } else if i.hi() < 0. { -1 } else { 0 };
    let (a,c) = (of(0,0),of(1,1));
    let s = sign(a)*sign(c);
    s != 0 && sign(a*c-of(0,1)*of(1,0)) == s
}

/// Whether the point asked stands on the far side of `part` from `d` all over it, its normal
/// `S_u × S_v`: read by boxes about its places and its rates. And every point within `by` of it.
fn behind(part: &Part,[du,dv]: [usize;2],d: f64,by: f64) -> bool {
    use crate::util::interval::Iv;
    let w = dv+1;
    let about = |it: &mut dyn Iterator<Item=f64>| {
        let (lo,hi) = it.fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),x| (l.min(x),h.max(x)));
        Iv::new(lo,hi)
    };
    let at: [Iv;4] = std::array::from_fn(|c| about(&mut part.q.iter().map(|a| a[c])));
    let along = |k: usize| -> [Iv;4] { std::array::from_fn(|c| about(&mut (0..part.q.len()).filter_map(|x| {
        let (i,j) = (x/w,x%w);
        if k == 0 { (i < du).then(|| part.q[x+w][c]-part.q[x][c]) } else { (j < dv).then(|| part.q[x+1][c]-part.q[x][c]) }
    }))) };
    // (`(A' w − A w') / w²`, its length no matter)
    let turned = |r: [Iv;4]| -> [Iv;3] { std::array::from_fn(|c| r[c]*at[3]-at[c]*r[3]) };
    let (u,v) = (turned(along(0)),turned(along(1)));
    let normal: [Iv;3] = std::array::from_fn(|c| { let (i,j) = ((c+1)%3,(c+2)%3); u[i]*v[j]-u[j]*v[i] });
    // (the point less its place on the sheet, along the normal)
    let side = -(normal[0]*at[0]+normal[1]*at[1]+normal[2]*at[2]);
    let moved = if by > 0. {
        let most = |i: Iv| i.lo().abs().max(i.hi().abs());
        by*norm(normal.map(most))*most(at[3])*(1.+1e-12)
    } else { 0. };
    if d > 0. { side.hi() < -moved } else { side.lo() > moved }
}

/// **The place of `net` the point `p` stands square to, `d` off along its normal** — on the sheet's
/// offset by `d` there — to within `most` of `d`: of all there are the one it stands nearest `d` off,
/// but for `slack`, and by how much; `None` where there is none. Every patch of the sheet is read whose
/// points stand between `|d| − most` and `|d| + most` from `p`, `most` falling to what is found: one
/// across which the distance only falls or only rises holds no such place, nor one the point is on
/// the wrong side of, nor one whose only such place (`single`) is known: `foot`, the one in hand, or
/// one found. The others are halved, and Newton's method started from the middle of each.
pub(crate) fn standing(net: &Arc<Net>,p: V,d: f64,foot: Uv,most: f64,slack: f64) -> Option<(f64,Uv)> {
    if !norm(p).is_finite() { return None }
    let n: &Net = net;
    let slack = slack.max(1e-12*(1.+norm(p)+d.abs()));
    let index = crate::nurbs::net_index(net);
    let degrees = [n.du,n.dv];
    let by = Products::new(degrees,n.weights.is_some());
    let best = std::cell::Cell::new((most,None::<Uv>));
    // (a slack under the best, so the reading ends where a place stands exactly as far)
    let within = || best.get().0-if best.get().1.is_some() { slack } else { 0. };
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let (mut parts,mut spare,mut read): (Vec<Part>,Vec<Vec<Lift>>,u64) = (Vec::new(),Vec::new(),0);
    // (a place square to the point, weighed: how far along its normal the point stands)
    let weigh = |uv: Uv| {
        let [x,xu,xv,..] = n.d2(uv[0],uv[1]);
        let a = dot(sub(p,x),normalised(cross(xu,xv))?);
        let off = (a-d).abs();
        if off < best.get().0 { best.set((off,Some(uv))); }
        Some(a)
    };
    // (the places square to the point known so far, each weighed)
    let mut known: Vec<Uv> = square_to(n,p,foot).into_iter().collect();
    for &uv in &known { weigh(uv); }
    index.tree.query_nearest(gap,|| if within() < 0. { -1. } else { d.abs()+within() },|i| {
        if within() < 0. { return }
        parts.push(span(n,index,p,i,&mut spare));
        while let Some(part) = parts.pop() {
            let b = within();
            if b < 0. { parts.clear(); return }
            read += 1;
            let (mut lo,mut hi) = (EMPTY.0,EMPTY.1);
            let mut far = 0f64;
            for a in &part.q {
                let x: V = std::array::from_fn(|c| a[c]/a[3]);
                far = far.max(norm(x));
                for c in 0..3 { lo[c] = lo[c].min(x[c]); hi[c] = hi[c].max(x[c]) }
            }
            let close = norm(std::array::from_fn(|c| lo[c].max(-hi[c]).max(0.)));
            if far < d.abs()-b || close > d.abs()+b { continue }
            let sq = squared(&part,&by);
            if sq.outside(d.abs()-b,d.abs()+b) { continue }
            let u = slope(&part,&sq,&by,0);
            if leans(&u) { continue }
            let v = slope(&part,&sq,&by,1);
            if leans(&v) { continue }
            let slopes = [u,v];
            let single = single(&slopes);
            let holds = |uv: Uv| (0..2).all(|k| {
                let [a,z] = part.uv[k];
                let hair = 1e-9*(z-a);
                uv[k] >= a-hair && uv[k] <= z+hair
            });
            if single && known.iter().any(|&uv| holds(uv)) { continue }
            let mut wrong = false;
            if let Some(uv) = square_to(n,p,part.uv.map(|[a,b]| 0.5*(a+b))) {
                wrong = weigh(uv).is_some_and(|a| a*d < 0.);
                if !known.contains(&uv) { known.push(uv); }
                if single && holds(uv) { continue }
            }
            if distance(lo,hi) <= slack || wrong && behind(&part,degrees,d,0.) { continue }
            parts.extend(halves(part,degrees,None,&mut spare));
        }
    });
    crate::util::context::count(crate::util::context::Count::Patches,read);
    let (off,uv) = best.get();
    uv.map(|uv| (off,uv))
}

/// Newton's method on the two ways' rates of the distance from `p`, whatever kind of place it stands
/// still at: the place it comes to within the sheet's domain from `uv`, or none.
fn square_to(n: &Net,p: V,mut uv: Uv) -> Option<Uv> {
    let domain = n.domain();
    for _ in 0..24 {
        let [x,xu,xv,xuu,xuv,xvv] = n.d2(uv[0],uv[1]);
        let e = sub(x,p);
        let (gu,gv) = (dot(e,xu),dot(e,xv));
        let gap = norm(e);
        if gu.abs() <= 1e-13*gap*norm(xu) && gv.abs() <= 1e-13*gap*norm(xv) { return Some(uv) }
        let (a,b,c) = (dot(xu,xu)+dot(e,xuu),dot(xu,xv)+dot(e,xuv),dot(xv,xv)+dot(e,xvv));
        let det = a*c-b*b;
        if det == 0. { return None }
        let next = [uv[0]-(c*gu-b*gv)/det,uv[1]-(a*gv-b*gu)/det];
        if !(0..2).all(|k| next[k] >= domain[k][0] && next[k] <= domain[k][1]) { return None }
        let moved = (0..2).map(|k| (next[k]-uv[k]).abs()/(domain[k][1]-domain[k][0])).fold(0.,f64::max);
        uv = next;
        if moved <= 4.*f64::EPSILON { return Some(uv) }
    }
    None
}

/// The product of two Bernstein forms of the degrees given, and its own.
fn product(a: &[f64],da: [usize;2],b: &[f64],db: [usize;2]) -> (Vec<f64>,[usize;2]) {
    let e = [da[0]+db[0],da[1]+db[1]];
    let mut out = vec![0.;(e[0]+1)*(e[1]+1)];
    add_product(&mut out,1.,a,b,&[Pairs::new(da[0],db[0]),Pairs::new(da[1],db[1])]);
    (out,e)
}

/// How much the slopes of `part` (`slope`) move at most as the point asked moves by one: the point
/// moved by `δ`, `A` is `A − δ w` and the slope `k` moves by `2 w δ · (A' w − A w')`, whatever the
/// place `A` is taken about; here the part's middle pole, so it falls with the part.
fn moving(part: &Part,[du,dv]: [usize;2]) -> [f64;2] {
    let w = dv+1;
    let m = part.q[(du/2)*w+dv/2];
    let m: V = std::array::from_fn(|c| m[c]/m[3]);
    let about = |a: &Lift| -> V { std::array::from_fn(|c| a[c]-m[c]*a[3]) };
    let (mut off,mut heavy) = (0f64,0f64);
    for a in &part.q { off = off.max(norm(about(a))); heavy = heavy.max(a[3]) }
    let step = |x: usize,y: usize| -> (V,f64) { (sub(about(&part.q[y]),about(&part.q[x])),part.q[y][3]-part.q[x][3]) };
    let mut most = [(0f64,0f64);2];
    for i in 0..=du { for j in 0..=dv {
        for (k,on,next) in [(0,i < du,w),(1,j < dv,1)] {
            if !on { continue }
            let (r,s) = step(i*w+j,i*w+j+next);
            most[k] = (most[k].0.max(norm(r)),most[k].1.max(s.abs()));
        }
    } }
    std::array::from_fn(|k| {
        let deg = [du,dv][k] as f64;
        2.*heavy*deg*(most[k].0*heavy+off*most[k].1)*(1.+1e-12)
    })
}

/// Whether the distance from every point within `radius` of the one asked rises or falls all across
/// `part` along one of its ways, by boxes alone: its points', `[lo, hi]`, and its rates', read about its
/// middle pole. What it settles needs no form of the distance (`slope`).
fn leans_boxed(part: &Part,[du,dv]: [usize;2],[lo,hi]: [V;2],radius: f64) -> bool {
    use crate::util::interval::Iv;
    let w = dv+1;
    let m = part.q[(du/2)*w+dv/2];
    let m: V = std::array::from_fn(|c| m[c]/m[3]);
    let about = |it: &mut dyn Iterator<Item=f64>| {
        let (lo,hi) = it.fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),x| (l.min(x),h.max(x)));
        Iv::new(lo,hi)
    };
    let q = |x: usize| -> Lift { let a = part.q[x]; std::array::from_fn(|c| if c < 3 { a[c]-m[c]*a[3] } else { a[3] }) };
    let at: [Iv;4] = std::array::from_fn(|c| about(&mut (0..part.q.len()).map(|x| q(x)[c])));
    let e: [Iv;3] = std::array::from_fn(|c| Iv::new(lo[c],hi[c]));
    (0..2).any(|k| {
        let r: [Iv;4] = std::array::from_fn(|c| about(&mut (0..part.q.len()).filter_map(|x| {
            let (i,j) = (x/w,x%w);
            if k == 0 { (i < du).then(|| q(x+w)[c]-q(x)[c]) } else { (j < dv).then(|| q(x+1)[c]-q(x)[c]) }
        })));
        // (`A' w − A w'`, a rate's way, its length no matter)
        let t: [Iv;3] = std::array::from_fn(|c| r[c]*at[3]-at[c]*r[3]);
        let slope = e[0]*t[0]+e[1]*t[1]+e[2]*t[2];
        let by = radius*norm(t.map(|i| i.lo().abs().max(i.hi().abs())))*(1.+1e-9);
        slope.lo() > by || slope.hi() < -by
    })
}

/// How many patches a ball is proved by before it is given up.
const BALL_PATCHES: usize = 160;

/// How many times as wide as its place moves by its rates a ball's rectangle is sought, the widest
/// first: the wider, the fewer patches about it are left to pass over.
const WIDER: [f64;4] = [1024.,128.,16.,4.];

/// The place of the sheet carried on (`Net::d2_continued`) that `p` stands square to, by Newton's
/// method from `uv`, and how far along its normal `p` stands there; none where it goes far or does
/// not settle.
fn rest(n: &Net,p: V,mut uv: Uv) -> Option<(Uv,f64)> {
    let domain = n.domain();
    let wide: Uv = std::array::from_fn(|k| domain[k][1]-domain[k][0]);
    let mut settled = false;
    for _ in 0..16 {
        let [x,xu,xv,xuu,xuv,xvv] = n.d2_continued(uv[0],uv[1]);
        let e = sub(x,p);
        let (gu,gv,gap) = (dot(e,xu),dot(e,xv),norm(e));
        if settled || gu.abs() <= 1e-13*gap*norm(xu) && gv.abs() <= 1e-13*gap*norm(xv) {
            return Some((uv,dot(sub(p,x),normalised(cross(xu,xv))?)))
        }
        let (a,b,c) = (dot(xu,xu)+dot(e,xuu),dot(xu,xv)+dot(e,xuv),dot(xv,xv)+dot(e,xvv));
        let det = a*c-b*b;
        let next = [uv[0]-(c*gu-b*gv)/det,uv[1]-(a*gv-b*gu)/det];
        if !(0..2).all(|k| next[k] >= domain[k][0]-wide[k] && next[k] <= domain[k][1]+wide[k]) { return None }
        settled = (0..2).all(|k| (next[k]-uv[k]).abs() <= 4.*f64::EPSILON*wide[k]);
        uv = next;
    }
    None
}

/// `part`, its parameters taken over `to` instead, inside it or beyond: each new Bézier point its
/// blossom's.
fn over(part: &Part,[du,dv]: [usize;2],to: [[f64;2];2]) -> Part {
    let w = dv+1;
    let mut q = part.q.clone();
    for k in 0..2 {
        let [a,z] = part.uv[k];
        let [s,t] = to[k].map(|x| (x-a)/(z-a));
        let (deg,lines) = if k == 0 { (du,dv) } else { (dv,du) };
        let at = |i: usize,line: usize| if k == 0 { i*w+line } else { line*w+i };
        for line in 0..=lines {
            let row: Vec<Lift> = (0..=deg).map(|i| q[at(i,line)]).collect();
            for r in 0..=deg {
                let mut b = row.clone();
                for step in 0..deg {
                    let x = if step < r { t } else { s };
                    for i in 0..deg-step { b[i] = std::array::from_fn(|c| (1.-x)*b[i][c]+x*b[i+1][c]); }
                }
                q[at(r,line)] = b[0];
            }
        }
    }
    Part {uv:to,q}
}

/// **A rectangle about `uv` that holds one place square to the point at most, of every point within
/// `radius` of `p`**: `times` as wide as the place there moves by its rates. The two slopes, each
/// over its cell's width, are one map over the rectangle, continuous, and any two places' values differ
/// by a mean of its rates over the way between them: by one no such mean of which is singular, their
/// determinant's sign held over all the rates come to, no value is taken twice.
fn lone(n: &Net,index: &NetIndex,p: V,uv: Uv,radius: f64,times: f64) -> Option<[[f64;2];2]> {
    use crate::util::interval::Iv;
    let [x,xu,xv,xuu,xuv,xvv] = n.d2_continued(uv[0],uv[1]);
    let e = sub(x,p);
    let (a,b,c) = (dot(xu,xu)+dot(e,xuu),dot(xu,xv)+dot(e,xuv),dot(xv,xv)+dot(e,xvv));
    let (det,lu,lv) = ((a*c-b*b).abs(),norm(xu),norm(xv));
    let half = [times*radius*(c.abs()*lu+b.abs()*lv)/det,times*radius*(b.abs()*lu+a.abs()*lv)/det];
    if !half.iter().all(|h| h.is_finite() && *h > 0.) { return None }
    let mut f: [[f64;2];2] = std::array::from_fn(|k| [uv[k]-half[k],uv[k]+half[k]]);
    // the spans it lies over, the end ones carried on, and the sheet smooth between them
    let [us,vs] = &index.ways;
    let spans: [Vec<[f64;2]>;2] = [(0..us.len()).map(|i| index.spans[i*vs.len()][0]).collect(),
        (0..vs.len()).map(|j| index.spans[j][1]).collect()];
    let mut cells: [Vec<(usize,[f64;2])>;2] = [Vec::new(),Vec::new()];
    for k in 0..2 {
        let last = spans[k].len()-1;
        // (no farther than the spans beside its own, nor past the edge than those are wide)
        let at = spans[k].iter().rposition(|s| s[0] <= uv[k]).unwrap_or(0);
        let (low,high) = (spans[k][at.saturating_sub(1)],spans[k][(at+1).min(last)]);
        f[k] = [f[k][0].max(if at == 0 { low[0]-(low[1]-low[0]) } else { low[0] }),
            f[k][1].min(if at == last { high[1]+(high[1]-high[0]) } else { high[1] })];
        if !(f[k][0] < uv[k] && uv[k] < f[k][1]) { return None }
        for (i,s) in spans[k].iter().enumerate() {
            let a = if i == 0 { f[k][0] } else { f[k][0].max(s[0]) };
            let z = if i == last { f[k][1] } else { f[k][1].min(s[1]) };
            if a < z { cells[k].push((i,[a,z])); }
        }
        if cells[k].is_empty() { return None }
        let (knots,deg) = if k == 0 { (&n.uknots,n.du) } else { (&n.vknots,n.dv) };
        for c in &cells[k][1..] { if knots.iter().filter(|x| **x == c.1[0]).count()+1 > deg { return None } }
    }
    let d = [n.du,n.dv];
    let weighted = n.weights.is_some();
    let by = Products::new(d,weighted);
    // (the rates of the two slopes: `[k][way]`)
    let mut rates = [[(f64::INFINITY,f64::NEG_INFINITY);2];2];
    for &(i,u) in &cells[0] { for &(j,v) in &cells[1] {
        let part = over(&span(n,index,p,i*vs.len()+j,&mut Vec::new()),d,[u,v]);
        let w: Vec<f64> = part.q.iter().map(|a| a[3]).collect();
        if !w.iter().all(|w| *w > 0.) { return None }
        let wide = [u[1]-u[0],v[1]-v[0]];
        let sq = squared(&part,&by);
        let heavy = w.iter().fold(0f64,|m,w| m.max(*w));
        let m = part.q[(d[0]/2)*(d[1]+1)+d[1]/2];
        // (the parts' places about its middle pole, as `moving`'s)
        let about: [Vec<f64>;3] = std::array::from_fn(|c| part.q.iter().map(|a| a[c]-m[c]/m[3]*a[3]).collect());
        for k in 0..2 {
            if d[k] == 0 { return None }
            let (form,fd,rounded) = slope(&part,&sq,&by,k);
            // the slope's rate by the point asked: `2 w (A' w − A w')`, each coordinate's
            let turned: Vec<(Vec<f64>,[usize;2])> = about.iter().map(|a| {
                let (ra,rd) = rate(a,d,k);
                if !weighted { return (ra,rd) }
                let (rw,_) = rate(&w,d,k);
                let (mut x,xd) = product(&ra,rd,&w,d);
                for (x,y) in x.iter_mut().zip(product(&rw,rd,a,d).0) { *x -= y; }
                product(&x,xd,&w,d)
            }).collect();
            for way in 0..2 {
                let across = wide[k]*wide[way];
                let r = if fd[way] == 0 { vec![0.] } else { rate(&form,fd,way).0 };
                let td = turned[0].1;
                let moved = if td[way] == 0 { 0. } else {
                    let r: [Vec<f64>;3] = std::array::from_fn(|c| rate(&turned[c].0,td,way).0);
                    (0..r[0].len()).map(|i| norm([r[0][i],r[1][i],r[2][i]])).fold(0.,f64::max)
                };
                let e = 2.*fd[way] as f64*rounded+2.*radius*moved*(1.+1e-9)+ROUNDED*radius*heavy;
                let at = &mut rates[k][way];
                for x in r { at.0 = at.0.min((x-e)/across); at.1 = at.1.max((x+e)/across); }
            }
        }
    } }
    let r = rates.map(|r| r.map(|(lo,hi)| Iv::new(lo,hi)));
    let det = r[0][0]*r[1][1]-r[0][1]*r[1][0];
    (det.lo() > 0. || det.hi() < 0.).then_some(f)
}

/// **Every place of `net` a point within `radius` of `p` can stand square to**, `slack` or nearer to
/// `d` off along its normal: rectangles of its parameters, each holding one at most (`lone`), and
/// none anywhere else. The patches are passed over as `standing`'s are, by readings held for every
/// point of the ball: their points no nearer to `|d|` off than by its radius; the distance rising or
/// falling across them by more than the ball's points move it (`moving`); the ball on the far side
/// of them all. `None` where `BALL_PATCHES` do not prove it.
fn ball(net: &Arc<Net>,p: V,d: f64,slack: f64,radius: f64,foot: Uv) -> Option<Vec<([[f64;2];2],Uv)>> {
    let n: &Net = net;
    let index = crate::nurbs::net_index(net);
    let degrees = [n.du,n.dv];
    let by = Products::new(degrees,n.weights.is_some());
    let b = (slack+radius)*(1.+1e-9)+1e-12*(1.+norm(p)+d.abs());
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let mut held: Vec<([[f64;2];2],Uv)> = Vec::new();
    // (first about the foot in hand: a radius with no rectangle there is given up at once)
    let widest = |uv: Uv| WIDER.iter().find_map(|&w| lone(n,index,p,uv,radius,w));
    let (uv,a) = rest(n,p,foot)?;
    if (a-d).abs() <= b { held.push((widest(uv)?,uv)); }
    let (mut parts,mut spare,mut read): (Vec<Part>,Vec<Vec<Lift>>,usize) = (Vec::new(),Vec::new(),0);
    let given_up = std::cell::Cell::new(false);
    index.tree.query_nearest(gap,|| if given_up.get() { -1. } else { d.abs()+b },|i| {
        if given_up.get() { return }
        parts.push(span(n,index,p,i,&mut spare));
        while let Some(part) = parts.pop() {
            let inside = |f: &[[f64;2];2]| (0..2).all(|k| part.uv[k][0] >= f[k][0] && part.uv[k][1] <= f[k][1]);
            if held.iter().any(|(f,_)| inside(f)) { continue }
            read += 1;
            if read > BALL_PATCHES { given_up.set(true); parts.clear(); return }
            let (mut lo,mut hi,mut far) = (EMPTY.0,EMPTY.1,0f64);
            for a in &part.q {
                let x: V = std::array::from_fn(|c| a[c]/a[3]);
                far = far.max(norm(x));
                for c in 0..3 { lo[c] = lo[c].min(x[c]); hi[c] = hi[c].max(x[c]) }
            }
            let close = norm(std::array::from_fn(|c| lo[c].max(-hi[c]).max(0.)));
            if far < d.abs()-b || close > d.abs()+b { continue }
            if leans_boxed(&part,degrees,[lo,hi],radius) { continue }
            let sq = squared(&part,&by);
            if sq.outside(d.abs()-b,d.abs()+b) { continue }
            let moves = moving(&part,degrees);
            if (0..2).any(|k| leans_past(&slope(&part,&sq,&by,k),radius*moves[k])) { continue }
            if behind(&part,degrees,d,radius) { continue }
            // (a part some of which is held is halved down to what is not)
            let touches = held.iter().any(|(f,_)| (0..2).all(|k| part.uv[k][0] < f[k][1] && part.uv[k][1] > f[k][0]));
            if let Some((uv,_)) = if touches { None } else { rest(n,p,part.uv.map(|[a,b]| 0.5*(a+b))) } {
                let known = held.iter().any(|(f,_)| (0..2).all(|k| uv[k] >= f[k][0] && uv[k] <= f[k][1]));
                if !known { if let Some(f) = widest(uv) {
                    held.push((f,uv));
                    if inside(&f) { continue }
                } }
            }
            parts.extend(halves(part,degrees,None,&mut spare));
        }
    });
    crate::util::context::count(crate::util::context::Count::Patches,read as u64);
    (!given_up.get()).then_some(held)
}

/// The widest a ball is proved, and the narrowest, as parts of the sheet's size.
const BALL: [f64;2] = [2e-3,1e-7];

/// **Whether `standing` finds nothing within `slack` of `d` off for `p`, told by a ball proved for a
/// point beside it** (`ball`): one place at most in each of its rectangles and none elsewhere, each
/// is come to from the last point's, and stands farther than the slack from `d` off. Of the points of a
/// march, each a hair off the offset it follows till it is settled, all but the first in a ball are
/// told so. `false` says nothing: then `standing` is asked.
pub(super) fn stands_nowhere(net: &Arc<Net>,p: V,d: f64,foot: Uv,slack: f64,size: f64) -> bool {
    use crate::util::warm::{balls,Ball,Tries};
    if !norm(p).is_finite() { return false }
    let n: &Net = net;
    let slack = slack.max(1e-12*(1.+norm(p)+d.abs()));
    let of = (crate::util::warm::key(&n.kept().own),d.to_bits());
    let empty = |held: &mut Vec<([[f64;2];2],Uv)>| held.iter_mut().all(|(f,at)| {
        let Some((uv,a)) = rest(n,p,*at) else { return false };
        if !(0..2).all(|k| uv[k] >= f[k][0] && uv[k] <= f[k][1]) { return false }
        *at = uv;
        (a-d).abs() > slack*(1.+1e-6)
    });
    balls(|balls,tries| {
        if let Some(i) = balls.iter().position(|b| b.of == of && distance(b.centre,p) <= b.radius) {
            balls[..=i].rotate_right(1);
            return empty(&mut balls[0].held)
        }
        let i = tries.iter().position(|t| t.of == of).unwrap_or_else(|| {
            tries.push(Tries {of,radius:0.5*BALL[0]*size,wait:1});
            tries.len()-1
        });
        tries[..=i].rotate_right(1);
        let t = &mut tries[0];
        if t.wait > 0 { t.wait -= 1; return false }
        match ball(net,p,d,slack,t.radius,foot) {
            Some(mut held) => {
                let none = empty(&mut held);
                balls.insert(0,Ball {of,centre:p,radius:t.radius*(1.-1e-9),held});
                t.radius = (2.*t.radius).min(BALL[0]*size);
                none
            }
            None => {
                t.wait = if t.radius <= BALL[1]*size { 64 } else { 0 };
                t.radius = (0.125*t.radius).max(BALL[1]*size);
                false
            }
        }
    })
}
