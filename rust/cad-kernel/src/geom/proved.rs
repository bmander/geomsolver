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
//! The foot is held to a slack, so the halving ends by itself and there is no budget to run out
//! of: at a patch small enough the distance squared is within the slack all over it. Every answer
//! is proved.
use super::{net_settle,Stood,Uv,V};
use crate::nurbs::{blossom_weights,Net};
use crate::util::space::{distance,norm};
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

/// Whether no point of the patch `q` stands nearer the point asked than `t`: past the plane `t` out
/// toward its middle pole, all of it, or by the coefficients of `|A|² − t² w²` (each times its two
/// binomials, which change no sign; `sum` the room they are summed in).
fn clear(q: &[Lift],[du,dv]: [usize;2],[bu,bv]: [&[f64];2],t: f64,sum: &mut [f64]) -> bool {
    let w = dv+1;
    let m = q[(du/2)*w+dv/2];
    let l = norm([m[0],m[1],m[2]]);
    if l > 0. && q.iter().all(|a| a[0]*m[0]+a[1]*m[1]+a[2]*m[2] >= t*l*a[3]) { return true }
    sum.fill(0.);
    let square = t*t;
    for x in 0..q.len() {
        let ((i,j),a) = ((x/w,x%w),q[x]);
        let c = bu[i]*bv[j];
        for y in x..q.len() {
            let ((k,l),b) = ((y/w,y%w),q[y]);
            let term = a[0]*b[0]+a[1]*b[1]+a[2]*b[2]-square*a[3]*b[3];
            sum[(i+k)*(2*dv+1)+j+l] += if x == y { 1. } else { 2. }*c*bu[k]*bv[l]*term;
        }
    }
    sum.iter().all(|&s| s >= 0.)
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

/// The span `[su, sv]` of `n` as its Bézier patch about `p`.
fn span(n: &Net,p: V,[su,sv]: [[f64;2];2]) -> Part {
    let (du,dv,w) = (n.du,n.dv,n.dv+1);
    let at = |knots: &[f64],t: f64| knots.partition_point(|&k| k <= t)-1;
    let (ku,kv) = (at(&n.uknots,su[0]),at(&n.vknots,sv[0]));
    let comb = |c: &[f64],of: &dyn Fn(usize) -> Lift| c.iter().enumerate().fold([0.;4],|x,(m,&c)| {
        let l = of(m);
        std::array::from_fn(|i| x[i]+c*l[i])
    });
    // (each pole taken less `p` first, so a patch by it is read to rounding of its own size)
    let lifted = |i: usize,j: usize| -> Lift {
        let (q,w) = (n.poles[i][j],n.weights.as_ref().map_or(1.,|w| w[i][j]));
        [w*(q[0]-p[0]),w*(q[1]-p[1]),w*(q[2]-p[2]),w]
    };
    let wv: Vec<Vec<f64>> = (0..=dv).map(|j| blossom_weights(&n.vknots,kv,dv,sv,j)).collect();
    let rows: Vec<Lift> = (0..=du).flat_map(|i| wv.iter().map(move |c| (i,c)))
        .map(|(i,c)| comb(c,&|m| lifted(ku-du+i,kv-dv+m))).collect();
    let q = (0..=du).flat_map(|i| {
        let c = blossom_weights(&n.uknots,ku,du,su,i);
        let rows = &rows;
        (0..=dv).map(move |j| comb(&c,&|m| rows[m*w+j])).collect::<Vec<_>>()
    }).collect();
    Part {uv:[su,sv],q}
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
    let (bu,bv) = (binomials(n.du),binomials(n.dv));
    let mut sum = vec![0.;(2*n.du+1)*(2*n.dv+1)];
    let best = std::cell::Cell::new(found);
    let within = || best.get().0-slack;
    let gap = |b: crate::util::bvh::Bounds<3>| {
        norm(std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.)))
    };
    let mut parts: Vec<Part> = Vec::new();
    index.tree.query_nearest(gap,within,|i| {
        if within() <= 0. { return }
        parts.push(span(n,p,index.spans[i]));
        while let Some(part) = parts.pop() {
            let t = within();
            if t <= 0. { parts.clear(); return }
            if clear(&part.q,degrees,[&bu,&bv],t,&mut sum) { continue }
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
    best.get().1
}
