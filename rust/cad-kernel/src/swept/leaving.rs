//! **Where a cut leaves a rail** (#1121): the one point a wall's fold, its rail on a fan and the
//! second branch of the wall's meeting with that fan have in common, solved once.
//!
//! Let `φ(p, σ)` be how far the space point `p` stands outside a group's surface posed at `σ`. The
//! group's wall is `φ = φ_σ = 0`, its fold `φ_σσ = 0` besides. A point `p = M(s) C(x)` of the fan
//! of a chain on that surface has `φ(p, s) = 0`, so with `a`, `b`, `c` the first three rates of `φ`
//! by `σ` at `(p, s)`, at the instant `s + δ`
//!
//! ```text
//! φ = δ (a + b δ/2 + c δ²/6 + …),   φ_σ = a + b δ + c δ²/2 + …
//! ```
//!
//! Both vanish at `δ = 0` where `a = 0`: the rail. With `δ` divided out of the first, and the first
//! so divided taken from the second and `δ` divided out again, the other solutions are
//!
//! ```text
//! a + b δ/2 + c δ²/6 = 0,   b/2 + c δ/3 = 0,   so   δ = −3b/2c,   a = 3b²/8c
//! ```
//!
//! to leading order. That branch comes to `δ = 0` where `a = b = 0` and nowhere else: where the
//! rail crosses the fold. So the three curves share that point exactly, and at it the branch is
//! tangent to the rail on the fan, `a` going as `b²`. The system in `(a, b)` is regular there
//! wherever `c ≠ 0` and `(a, b)` are coordinates of the fan, though each pair of the three curves,
//! solved for by themselves, is singular: all three run one way in space, the wall's map being of
//! rank one on its fold.
use crate::topo::EdgeCurve;
use crate::trajectory::{Trajectory,Twist};
use crate::util::space::{add,distance,dot,normalised,scale,sub};
use crate::geom::Uv;
use super::silhouette::Rail;
use super::smooth::{Along,Smooth};

type V = [f64;3];

/// How far to either side, as a part of the roll, the rates by the instant are differenced.
const RATE: f64 = 1e-3;
/// The step the rates' own rates along the fan are differenced by, as a part of an edge and of the
/// roll.
const DIFF: f64 = 1e-5;
/// The least sine between the rates of `a` and `b` over the fan the point is read as regular at.
const REGULAR: f64 = 1e-6;

/// **Where a cut leaves a rail** (see the module): the group and the chain; the point's place along
/// the chain, its instant, and itself; the edge it is on, the group's face there, and its
/// parameters on each; the way all three curves run there; and the second branch's leading terms.
#[derive(Clone,Debug)]
pub(crate) struct Leaving {
    pub group: usize,pub chain: usize,pub x: f64,pub s: f64,pub p: V,
    pub edge: usize,pub face: usize,pub uv: Uv,pub way: V,
    /// `∂(x, s)/∂a` and `∂(x, s)/∂b` on the fan, and `c`.
    by: [Uv;2],c: f64 }

/// The chain's edge at `x` and its parameter there.
fn on_edge(read: &Smooth,chain: usize,x: f64) -> (usize,f64) {
    let at = Along::of(x,read.chains[chain].edges.len());
    let (e,rev) = read.chains[chain].edges[at.at];
    let [t0,t1] = read.brep.edges()[e].t;
    (e,t0+(t1-t0)*if rev { 1.-at.t } else { at.t })
}

/// The face of `group` on `edge`.
fn face_on(read: &Smooth,edge: usize,group: usize) -> Option<usize> {
    read.sides[edge]?.into_iter().find(|&f| read.of_face[f].0 == group)
}

/// `−n · v` and the wall's `F″` where the chain stands at `x` at the instant `s`: `a`, and `b`
/// where `a` is nought, each read with nothing differenced.
fn fold(read: &Smooth,path: &Trajectory,(chain,group): (usize,usize),[x,s]: Uv) -> Option<Uv> {
    let (e,_) = on_edge(read,chain,x);
    let f = face_on(read,e,group)?;
    let w = Twist::body(path.at(s).ok()?);
    let dw = super::general::rate(path,s).ok()?;
    let p = read.chain_at(chain,x);
    let face = &read.brep.faces()[f];
    let (value,_) = super::smooth::second_rate(&face.surface,read.located.uv(f,p),&w,&dw)?;
    Some([-read.chain_g(chain,group,x,&w)?,if face.reversed { -value } else { value }])
}

/// `φ_σ` of face `face` at `σ` of the space point `p`, its foot sought from `near`.
fn rate(read: &Smooth,path: &Trajectory,face: usize,p: V,sigma: f64,near: Uv) -> Option<f64> {
    let y = path.pose(sigma).ok()?.inverse().point(p);
    let f = &read.brep.faces()[face];
    let n = f.surface.normal(f.surface.foot_from(y,near)?)?;
    let v = Twist::body(path.at(sigma).ok()?).velocity(y);
    Some(if f.reversed { dot(n,v) } else { -dot(n,v) })
}

/// `(a, b, c)` of face `face` at `p` and the instant `s` (see the module), `b` and `c` by
/// differences.
fn rates(read: &Smooth,path: &Trajectory,face: usize,p: V,s: f64,near: Uv,h: f64) -> Option<V> {
    let r = |d: f64| rate(read,path,face,p,s+d,near);
    let (m,o,p) = (r(-h)?,r(0.)?,r(h)?);
    Some([o,(p-m)/(2.*h),(p-2.*o+m)/(h*h)])
}

impl Leaving {
    /// **Every point of `rail` its wall's fold crosses it at**, each with the rail's point it comes
    /// after: a change of `F″`'s sign from one of the rail's points to the next, closed on by
    /// Newton's method in `(x, s)` on `g = 0` and `F″ = 0` together. One it does not settle at, or
    /// that is not regular, is left out, and the curves meet there as they are found to.
    pub(super) fn along(read: &Smooth,path: &Trajectory,[r0,r1]: [f64;2],tol: f64,rail: &Rail) -> Vec<(usize,Leaving)> {
        let on = (rail.chain,rail.group);
        let n = read.chains[rail.chain].edges.len() as f64;
        let value: Vec<Option<f64>> = rail.points.iter().map(|&(s,x)| Some(fold(read,path,on,[x,s])?[1])).collect();
        let mut out = Vec::new();
        for i in 1..value.len() {
            let (Some(p),Some(q)) = (value[i-1],value[i]) else { continue };
            if (p < 0.) == (q < 0.) { continue }
            let f = p/(p-q);
            let ((s0,x0),(s1,x1)) = (rail.points[i-1],rail.points[i]);
            let from = [x0+(x1-x0)*f,s0+(s1-s0)*f];
            let reach = [2.*(x1-x0).abs()+1e-9*n,2.*(s1-s0).abs()+1e-9*(r1-r0)];
            let found = solved(read,path,on,from,[n,r1-r0])
                .filter(|z| (0..2).all(|k| (z[k]-from[k]).abs() <= reach[k]) && z[0] >= 0. && z[0] <= n && z[1] >= r0 && z[1] <= r1)
                .and_then(|z| Leaving::read(read,path,on,z,r1-r0));
            match found {
                Some(l) => out.push((i,l)),
                None => if crate::debug() { eprintln!("strips: chain {}'s rail of group {} crosses the fold by {from:?}, not solved",on.0,on.1) },
            }
        }
        // (two on one rail a hair apart: a fold tangent to it, where neither is regular)
        out.dedup_by(|a,b| distance(a.1.p,b.1.p) <= tol);
        out
    }

    fn read(read: &Smooth,path: &Trajectory,(chain,group): (usize,usize),z: Uv,span: f64) -> Option<Leaving> {
        let (edge,t) = on_edge(read,chain,z[0]);
        let face = face_on(read,edge,group)?;
        let y = read.chain_at(chain,z[0]);
        let uv = read.located.uv(face,y);
        let h = RATE*span;
        let at = |[x,s]: Uv| rates(read,path,face,path.pose(s).ok()?.point(read.chain_at(chain,x)),s,uv,h);
        let c = at(z)?[2];
        let step = [DIFF,DIFF*span];
        let by = [0,1].map(|k| -> Option<Uv> {
            let (mut m,mut p) = (z,z);
            m[k] -= step[k]; p[k] += step[k];
            let (m,p) = (at(m)?,at(p)?);
            Some([(p[0]-m[0])/(2.*step[k]),(p[1]-m[1])/(2.*step[k])])
        });
        let [ax,bx] = by[0]?;
        let [a_s,b_s] = by[1]?;
        let det = ax*b_s-a_s*bx;
        let size = |p: f64,q: f64| p.hypot(q*span);
        if !(det.abs()*span > REGULAR*size(ax,a_s)*size(bx,b_s)) || !(c.abs() > 0.) || !c.is_finite() { return None }
        let by = [[b_s/det,-bx/det],[-a_s/det,ax/det]];
        let pose = path.pose(z[1]).ok()?;
        let EdgeCurve::Curve(curve) = &read.brep.edges()[edge].curve else { return None };
        // (the chain's own rate at `x`, its edge walked its way)
        let [t0,t1] = read.brep.edges()[edge].t;
        let rev = read.chains[chain].edges.iter().any(|&(e,r)| e == edge && r);
        let along = scale(curve.d1(t).1,if rev { t0-t1 } else { t1-t0 });
        let v = Twist::body(path.at(z[1]).ok()?).velocity(y);
        let way = normalised(pose.vector(add(scale(along,by[1][0]),scale(v,by[1][1]))))?;
        Some(Leaving {group,chain,x:z[0],s:z[1],p:pose.point(y),edge,face,uv,way,by,c})
    }

    /// **The second branch at `delta` past the fan's own instant** (see the module), to leading
    /// order: the place along the chain and the fan's instant.
    pub fn branch(&self,delta: f64) -> Uv {
        let b = -2.*self.c*delta/3.;
        let a = 3.*b*b/(8.*self.c);
        [self.x+self.by[0][0]*a+self.by[1][0]*b,self.s+self.by[0][1]*a+self.by[1][1]*b]
    }

    /// The branch's point there.
    pub fn point(&self,read: &Smooth,path: &Trajectory,delta: f64) -> Option<V> {
        let [x,s] = self.branch(delta);
        if x < 0. || x > read.chains[self.chain].edges.len() as f64 { return None }
        Some(path.pose(s).ok()?.point(read.chain_at(self.chain,x)))
    }

    /// Whether a cut at `x`, `delta` from its fan's own instant, is this branch coming in: within a
    /// quarter of its way to the point of where the leading terms put it.
    pub fn takes(&self,read: &Smooth,path: &Trajectory,delta: f64,x: V) -> bool {
        self.point(read,path,delta).is_some_and(|q| distance(q,x) <= 0.25*distance(x,self.p))
            && dot(sub(x,self.p),sub(x,self.p)) > 0.
    }

    /// The chain's edge and its parameter at `x`, where it is this point's edge.
    pub fn edge_at(&self,read: &Smooth,x: f64) -> Option<f64> {
        let (e,t) = on_edge(read,self.chain,x);
        (e == self.edge).then_some(t)
    }
}

/// `g = 0` and `F″ = 0` solved from `z` (`Leaving::along`).
fn solved(read: &Smooth,path: &Trajectory,on: (usize,usize),mut z: Uv,[n,span]: Uv) -> Option<Uv> {
    let step = [1e-6,1e-6*span];
    let mut last = f64::INFINITY;
    for _ in 0..30 {
        let r = fold(read,path,on,z)?;
        let mut j = [[0.;2];2];
        for k in 0..2 {
            let (mut m,mut p) = (z,z);
            m[k] -= step[k]; p[k] += step[k];
            if k == 0 { m[0] = m[0].max(0.); p[0] = p[0].min(n) }
            let (rm,rp) = (fold(read,path,on,m)?,fold(read,path,on,p)?);
            for i in 0..2 { j[i][k] = (rp[i]-rm[i])/(p[k]-m[k]) }
        }
        let det = j[0][0]*j[1][1]-j[0][1]*j[1][0];
        if !(det.abs() > 0.) { return None }
        let d = [(r[0]*j[1][1]-r[1]*j[0][1])/det,(j[0][0]*r[1]-j[1][0]*r[0])/det];
        let moved = d[0].abs()+d[1].abs()/span;
        // (to the rounding: the steps lessen until they are it)
        if moved <= 1e-9 && moved >= 0.5*last { return Some(z) }
        z = [(z[0]-d[0]).clamp(0.,n),z[1]-d[1]];
        if !z[1].is_finite() { return None }
        if moved <= 1e-15 { return Some(z) }
        last = moved;
    }
    None
}
