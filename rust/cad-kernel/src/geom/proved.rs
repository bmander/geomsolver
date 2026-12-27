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
//! it stands nearest a given distance off, by the same halving.
use super::{net_settle,Stood,Uv,EMPTY,V};
use crate::nurbs::{Net,NetIndex};
use crate::util::space::{cross,distance,dot,norm,normalised,sub};
use std::sync::Arc;

/// A Bézier point about the point asked, times its weight, and the weight.
type Lift = [f64;4];

/// A patch of a span: its parameters and its Bézier points, `u` by rows.
struct Part { uv: [[f64;2];2],q: Vec<Lift> }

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

/// What the patches of one sheet are read by: its degrees; the binomials of each, and of twice
/// each; and the room a patch's coefficients and its de Casteljau's steps are worked out in.
struct Reader {
    degrees: [usize;2],once: [Vec<f64>;2],twice: [Vec<f64>;2],sum: Vec<f64>,room: Vec<Lift>,
}

impl Reader {
    fn new(du: usize,dv: usize) -> Reader {
        Reader {degrees:[du,dv],once:[du,dv].map(binomials),twice:[2*du,2*dv].map(binomials),
            sum:vec![0.;(2*du+1)*(2*dv+1)],room:Vec::new()}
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
        let [bu,bv] = &self.once;
        self.sum.fill(0.);
        for x in 0..q.len() {
            let ((i,j),a) = ((x/w,x%w),q[x]);
            let c = bu[i]*bv[j];
            for y in x..q.len() {
                let ((k,l),b) = ((y/w,y%w),q[y]);
                let term = a[0]*b[0]+a[1]*b[1]+a[2]*b[2]-square*a[3]*b[3];
                self.sum[(i+k)*(2*dv+1)+j+l] += if x == y { 1. } else { 2. }*c*bu[k]*bv[l]*term;
            }
        }
        let [cu,cv] = &self.twice;
        for (row,cu) in self.sum.chunks_mut(2*dv+1).zip(cu) {
            for (s,cv) in row.iter_mut().zip(cv) { *s /= cu*cv }
        }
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
        let ([bu,bv],[cu,cv]) = (&self.once,&self.twice);
        for x in 0..q.len() {
            let ((i,j),c) = ((x/w,x%w),bu[x/w]*bv[x%w]*along[x]);
            for y in x..q.len() {
                let (k,l) = (y/w,y%w);
                self.sum[(i+k)*(2*dv+1)+j+l] -= if x == y { 1. } else { 2. }*c*bu[k]*bv[l]*along[y]/(cu[i+k]*cv[j+l]);
            }
        }
        self.sum.iter().all(|&s| s >= 2.*rounded)
    }

    /// Whether `g = |A|² − t² w²`, its coefficients in `sum`, is convex over `part` and nought or
    /// more by its tangent plane at its least place, sought from the one nearest `foot`. Its second rates are
    /// written as forms of `g`'s own degrees (`raised`), so at every place the matrix of the three
    /// is a mean of the matrices of their coefficients, and is positive where each of those is. (The
    /// least and the most of each rate taken apart say so only of patches as small as the square of
    /// the sine the sheet's rates meet at: along a line inside a sheet where the two run together a
    /// foot was proved by thousands of patches, a tenth of a second each.)
    fn convex(&mut self,part: &Part,t: f64,foot: Uv,rounded: f64) -> bool {
        let [du,dv] = self.degrees;
        let (m,n) = (2*du,2*dv);
        let g = |i: usize,j: usize| self.sum[i*(n+1)+j];
        let (mu,mv) = (m as f64,n as f64);
        let uu = |i: usize,j: usize| mu*(mu-1.)*(g(i,j)-2.*g(i+1,j)+g(i+2,j));
        let vv = |i: usize,j: usize| mv*(mv-1.)*(g(i,j)-2.*g(i,j+1)+g(i,j+2));
        let uv = |i: usize,j: usize| mu*mv*(g(i+1,j+1)-g(i+1,j)-g(i,j+1)+g(i,j));
        let (ru,rv,ruv) = (4.*mu*(mu-1.)*rounded,4.*mv*(mv-1.)*rounded,4.*mu*mv*rounded);
        for i in 0..=m { for j in 0..=n {
            let a = raised(m,2,i,|i| uu(i,j))-ru;
            let c = raised(n,2,j,|j| vv(i,j))-rv;
            if !(a >= 0. && c >= 0.) { return false }
            let b = raised(m,1,i,|i| raised(n,1,j,|j| uv(i,j))).abs()+ruv;
            if !(a*c >= b*b) { return false }
        } }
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
                (0..=deg).map(|i| c[i]*x.powi(i as i32)*(1.-x).powi((deg-i) as i32)).collect()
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

/// The `k`th coefficient, of degree `m`, of the form of degree `m − by` whose coefficients are `of`.
fn raised(m: usize,by: usize,k: usize,of: impl Fn(usize) -> f64) -> f64 {
    let (m,k_) = (m as f64,k as f64);
    // (each of the lower form's that reaches it, by how many ways of choosing `k` of `m` it has)
    if by == 1 {
        (if k > 0 { k_/m*of(k-1) } else { 0. })+if k_ < m { (m-k_)/m*of(k) } else { 0. }
    } else {
        let whole = m*(m-1.);
        (if k > 1 { k_*(k_-1.)/whole*of(k-2) } else { 0. })
            +(if k > 0 && k_ < m { 2.*k_*(m-k_)/whole*of(k-1) } else { 0. })
            +if k_+1. < m { (m-k_)*(m-k_-1.)/whole*of(k) } else { 0. }
    }
}

/// `part` halved across the way its poles run longer, by de Casteljau's steps.
fn halves(part: &Part,[du,dv]: [usize;2]) -> [Part;2] {
    let (q,w) = (&part.q,dv+1);
    let apart = |a: Lift,b: Lift| (0..3).map(|c| (a[c]-b[c]).powi(2)).sum::<f64>();
    let (mut longu,mut longv) = (0f64,0f64);
    for i in 0..=du { for j in 0..=dv {
        if i < du { longu = longu.max(apart(q[i*w+j],q[(i+1)*w+j])) }
        if j < dv { longv = longv.max(apart(q[i*w+j],q[i*w+j+1])) }
    } }
    let k = if longu*(du*du) as f64 >= longv*(dv*dv) as f64 { 0 } else { 1 };
    let (deg,lines) = if k == 0 { (du,dv) } else { (dv,du) };
    let at = |i: usize,line: usize| if k == 0 { i*w+line } else { line*w+i };
    let (mut low,mut high) = (q.clone(),q.clone());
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
fn past(n: &Net,index: &NetIndex,p: V,i: usize,t: f64,rounding: f64) -> bool {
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
fn span(n: &Net,index: &NetIndex,p: V,i: usize) -> Part {
    let (du,dv,w) = (n.du,n.dv,n.dv+1);
    let [us,vs] = &index.ways;
    let ((ku,wu),(kv,wv)) = (&us[i/vs.len()],&vs[i%vs.len()]);
    // (each pole taken less `p` first, so a patch by it is read to rounding of its own size)
    let lifted = |i: usize,j: usize| -> Lift {
        let (q,w) = (n.poles[i][j],n.weights.as_ref().map_or(1.,|w| w[i][j]));
        [w*(q[0]-p[0]),w*(q[1]-p[1]),w*(q[2]-p[2]),w]
    };
    let mut rows = vec![[0.;4];(du+1)*w];
    for i in 0..=du { for m in 0..=dv {
        let l = lifted(ku-du+i,kv-dv+m);
        for j in 0..=dv { for c in 0..4 { rows[i*w+j][c] += wv[j][m]*l[c] } }
    } }
    let mut q = vec![[0.;4];(du+1)*w];
    for i in 0..=du { for m in 0..=du { for j in 0..=dv {
        for c in 0..4 { q[i*w+j][c] += wu[i][m]*rows[m*w+j][c] }
    } } }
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
    let mut reader = Reader::new(n.du,n.dv);
    let best = std::cell::Cell::new(found);
    let within = || best.get().0-slack;
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let (mut parts,mut read): (Vec<Part>,u64) = (Vec::new(),0);
    index.tree.query_nearest(gap,within,|i| {
        let t = within();
        if t <= 0. || past(n,index,p,i,t,rounding) { return }
        parts.push(span(n,index,p,i));
        while let Some(part) = parts.pop() {
            let t = within();
            if t <= 0. { parts.clear(); return }
            read += 1;
            if reader.clear(&part,t,best.get().1) { continue }
            for (a,i) in [(0,0),(0,n.dv),(n.du,0),(n.du,n.dv)].into_iter().enumerate() {
                let c = part.q[i.0*w+i.1];
                if norm([c[0],c[1],c[2]]) >= (best.get().0-rounding)*c[3] { continue }
                let uv = [part.uv[0][a/2],part.uv[1][a%2]];
                let stood = Stood::nowhere();
                stood.at(distance(n.point(uv[0],uv[1]),p),uv);
                if let Some((d,uv)) = net_settle(n,p,uv,&stood) { stood.at(d,uv) }
                if stood.0.get().0 < best.get().0 { best.set(stood.0.get()) }
            }
            parts.extend(halves(&part,degrees));
        }
    });
    crate::util::context::count(crate::util::context::Count::Patches,read);
    best.get().1
}

/// The coefficients of the product of two Bernstein forms of degrees `[m, n]`, `u` by rows.
fn times((a,da): (&[f64],[usize;2]),(b,db): (&[f64],[usize;2])) -> Vec<f64> {
    let d = [da[0]+db[0],da[1]+db[1]];
    let [au,av] = da.map(binomials);
    let [bu,bv] = db.map(binomials);
    let mut out = vec![0.;(d[0]+1)*(d[1]+1)];
    for i in 0..=da[0] { for j in 0..=da[1] { for k in 0..=db[0] { for l in 0..=db[1] {
        out[(i+k)*(d[1]+1)+j+l] += au[i]*av[j]*bu[k]*bv[l]*a[i*(da[1]+1)+j]*b[k*(db[1]+1)+l];
    } } } }
    let [cu,cv] = d.map(binomials);
    for (row,cu) in out.chunks_mut(d[1]+1).zip(cu) { for (x,cv) in row.iter_mut().zip(&cv) { *x /= cu*cv } }
    out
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

fn squared(part: &Part,d: [usize;2],weighted: bool) -> Squared {
    let of = |c: usize| part.q.iter().map(|a| a[c]).collect::<Vec<f64>>();
    let [x,y,z] = [0,1,2].map(|c| { let a = of(c); times((&a,d),(&a,d)) });
    let off: Vec<f64> = x.iter().zip(&y).zip(&z).map(|((x,y),z)| x+y+z).collect();
    let weight = if weighted { let w = of(3); times((&w,d),(&w,d)) } else { vec![part.q[0][3].powi(2);off.len()] };
    let most = off.iter().fold(0f64,|m,x| m.max(x.abs()));
    Squared {off,weight,twice:[2*d[0],2*d[1]],most}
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

/// The rates along each way of the distance of `part`'s points from the point asked, but for a
/// positive factor (`|A|²/w²` has the rate `(|A|²' w − 2 |A|² w') / w³`, and this is `w³` of it).
fn slopes(part: &Part,sq: &Squared,d: [usize;2],weighted: bool) -> [Slope;2] {
    std::array::from_fn(|k| {
        let (r,e) = rate(&sq.off,sq.twice,k);
        let (form,e) = if weighted {
            let w: Vec<f64> = part.q.iter().map(|a| a[3]).collect();
            let (wr,we) = rate(&w,d,k);
            let form = times((&r,e),(&w,d)).into_iter().zip(times((&sq.off,sq.twice),(&wr,we))).map(|(a,b)| a-2.*b).collect();
            (form,[e[0]+d[0],e[1]+d[1]])
        } else { (r,e) };
        let heavy = part.q.iter().fold(0f64,|m,a| m.max(a[3]));
        (form,e,ROUNDED*(2*d[k]) as f64*sq.most*if weighted { heavy } else { 1. })
    })
}

/// Whether the distance falls or rises all across a part one way or the other: no place of it is
/// square to the point.
fn leans(slopes: &[Slope;2]) -> bool {
    slopes.iter().any(|(form,_,e)| form.iter().all(|g| g > e) || form.iter().all(|g| *g < -e))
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
/// `S_u × S_v`: read by boxes about its places and its rates.
fn behind(part: &Part,[du,dv]: [usize;2],d: f64) -> bool {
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
    if d > 0. { side.hi() < 0. } else { side.lo() > 0. }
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
    let (degrees,weighted) = ([n.du,n.dv],n.weights.is_some());
    let best = std::cell::Cell::new((most,None::<Uv>));
    // (a slack under the best, so the reading ends where a place stands exactly as far)
    let within = || best.get().0-if best.get().1.is_some() { slack } else { 0. };
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let mut parts: Vec<Part> = Vec::new();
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
        parts.push(span(n,index,p,i));
        while let Some(part) = parts.pop() {
            let b = within();
            if b < 0. { parts.clear(); return }
            let (mut lo,mut hi) = (EMPTY.0,EMPTY.1);
            let mut far = 0f64;
            for a in &part.q {
                let x: V = std::array::from_fn(|c| a[c]/a[3]);
                far = far.max(norm(x));
                for c in 0..3 { lo[c] = lo[c].min(x[c]); hi[c] = hi[c].max(x[c]) }
            }
            let close = norm(std::array::from_fn(|c| lo[c].max(-hi[c]).max(0.)));
            if far < d.abs()-b || close > d.abs()+b { continue }
            let sq = squared(&part,degrees,weighted);
            if sq.outside(d.abs()-b,d.abs()+b) { continue }
            let slopes = slopes(&part,&sq,degrees,weighted);
            if leans(&slopes) { continue }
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
            if distance(lo,hi) <= slack || wrong && behind(&part,degrees,d) { continue }
            parts.extend(halves(&part,degrees));
        }
    });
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
