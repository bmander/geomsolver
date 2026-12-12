//! Look for components of A(u,s) = B(v,t) in the product of the two
//! charts. A curve either reaches a chart side or has an interior turn.
//! At a turn the tangent to A along one of its coordinates lies in B's
//! tangent plane. Test that scalar triple product in intervals first.
use super::*;
use crate::enclose::{Enclosed,Patch,cross3,dot3};
use crate::util::interval::Iv;
use crate::util::isolate;
use crate::util::bvh::{Bounds,Bvh};
use crate::util::space::{cross,normalised};

type Face = (usize,usize);
type Rect = [[f64;2];2];

struct Tile {
    domain: Rect,
    range: Patch<2>,
    bounds: Bounds<3>,
    mid: V,
    normal: V,
    rates: [V;2],
}

fn middle(d: Rect) -> Uv { d.map(|[l,h]| (l+h)*0.5) }

impl Tile {
    fn new(a: &Surface,domain: Rect) -> Self {
        let (mid,x,y) = a.d1(middle(domain));
        let normal = normalised(cross(x,y)).unwrap_or_default();
        let range = a.enclose(domain);
        let bounds = Bounds {lo:range.at.map(|x| x.lo()),hi:range.at.map(|x| x.hi())};
        Self {domain,range,bounds,mid,normal,rates:[x,y]}
    }

    /// Mean value exclusion along a common direction. The world
    /// boxes of two oblique, almost parallel sheets overlap long
    /// after their normal projections can be separated.
    fn reach(&self,n: V) -> f64 {
        (0..2).map(|i| {
            let slope = dot3(self.range.d[i],n.map(crate::util::interval::Iv::point));
            let [l,h] = self.domain[i];
            slope.lo().abs().max(slope.hi().abs())*(h-l)*0.5
        }).sum()
    }

    fn meets_side(&self,b: &Tile,i: usize,side: f64,tol: f64) -> bool {
        let j = 1-i;
        let [l,h] = self.domain[j];
        let (u,v) = (self.domain[i][0],self.domain[i][1]);
        let diff = sub(self.mid,b.mid);
        [self.normal,b.normal,normalised(cross(self.rates[j],b.normal)).unwrap_or_default()].iter().all(|&n| {
            let dir = n.map(crate::util::interval::Iv::point);
            let gap = dot3(dir,self.range.d[i]).times(side-0.5*(u+v))+crate::util::interval::Iv::point(dot(diff,n));
            let rate = dot3(dir,self.range.d[j]);
            let reach = b.reach(n)+tol+0.5*(h-l)*rate.lo().abs().max(rate.hi().abs());
            gap.lo() <= reach && gap.hi() >= -reach
        })
    }

    fn apart(&self,b: &Tile,tol: f64) -> bool {
        [self.normal,b.normal].into_iter().any(|n|
            dot(sub(self.mid,b.mid),n).abs() > self.reach(n)+b.reach(n)+tol)
    }
}

pub(super) struct Chart<'a> {
    face: Face,
    carrier: Option<Partner>,
    surface: &'a Surface,
    domain: Rect,
    tiles: Vec<Tile>,
    tree: Bvh<3>,
}

impl<'a> Chart<'a> {
    pub(super) fn new(ctx: &'a Tracing,face: Face) -> Self {
        let (k,fi) = face;
        let surface = &ctx.candidates[k].faces()[fi].surface;
        let carrier = (ctx.own)(k,fi);
        let [lo,hi] = ctx.located[k].parameter_box(fi);
        let domain = [0,1].map(|i| [lo[i],hi[i]]);
        Self::over(face,carrier,surface,domain)
    }

    pub(super) fn over(face: Face,carrier: Option<Partner>,surface: &'a Surface,domain: Rect) -> Self {
        let mut tiles = Vec::new();
        {
            let mut pending = vec![(domain,0)];
            while let Some((d,level)) = pending.pop() {
                let tile = Tile::new(surface,d);
                let widths = [0,1].map(|i| d[i][1]-d[i][0]);
                let spread = [0,1].map(|i| {
                    let v = tile.range.d[i];
                    widths[i]*norm(v.map(|x| x.hi()-x.lo()))
                });
                let i = usize::from(spread[1] > spread[0]);
                let diameter = distance(tile.bounds.lo,tile.bounds.hi);
                if level < 8 && (spread[i] > 0.35*diameter || !tile.range.bounded()) {
                    let mut a = d;
                    let mut b = d;
                    a[i][1] = middle(d)[i];
                    b[i][0] = a[i][1];
                    pending.extend([(a,level+1),(b,level+1)]);
                } else { tiles.push(tile) }
            }
        }
        let tree = Bvh::new(tiles.iter().map(|x| x.bounds));
        Self {face,carrier,surface,domain,tiles,tree}
    }

    fn seed(&self,ctx: &Tracing,p: Partner,[u,s,v,t]: [f64;4]) -> Option<Step> {
        let read = ctx.read;
        let x = self.surface.point([u,s]);
        let mut z = vec![u,s];
        let w = match p {
            Partner::Pose {face,end} => {
                z.extend([v,t]);
                Witness::End {face,end:ctx.roll[end]}
            }
            Partner::Wall {group} => {
                let q = ctx.swept.path.pose(t).ok()?.inverse().point(x);
                let face = *read.groups[group].faces.iter().find(|&&f| read.located.face_place(f,q) != Place::Out)?;
                z.extend(read.located.uv(face,q));
                z.push(t);
                Witness::Face {face}
            }
            Partner::Fan {chain} => {
                let edges = &read.chains[chain].edges;
                let a = super::super::smooth::Along::of(v*edges.len() as f64,edges.len());
                let (edge,back) = edges[a.at];
                let [l,h] = read.brep.edges()[edge].t;
                z.extend([l+(h-l)*if back { 1.-a.t } else { a.t },t]);
                Witness::Edge {edge}
            }
        };
        if trivial(self.carrier,w,&z,read,ctx.roll) { return None }
        let eqs = Eqs {a:self.surface,w,tool:read.brep,path:ctx.swept.path,roll:ctx.roll,inset:0.};
        let (z,x) = pull(&eqs,z,ctx.tol,&|_| Vec::new())?;
        let [lo,hi] = ctx.located[self.face.0].parameter_box(self.face.1);
        if within(&eqs,&z,[lo,hi],read).is_some() || trivial(self.carrier,w,&z,read,ctx.roll) { return None }
        Some(Step {w,z,x})
    }

    pub(super) fn events(&self,ctx: &Tracing,charts: &[Chart]) -> Vec<Step> {
        let mut out = Vec::new();
        for other in charts {
            let Some(key) = other.carrier else { continue };
            if matches!((self.carrier,key),(Some(Partner::Pose {end,..}),Partner::Pose {end:e,..}) if end == e) { continue }
            for a in &self.tiles {
                other.tree.query_box(a.bounds,|j| {
                    let b = &other.tiles[j];
                    if !a.bounds.overlaps(b.bounds) || a.apart(b,ctx.tol) { return }
                    // Identical chart boxes contain the diagonal surface,
                    // not an isolated curve of the product.
                    if self.face == other.face && (0..2).all(|i|
                        a.domain[i][0] <= b.domain[i][1] && b.domain[i][0] <= a.domain[i][1]) { return }
                    let pair = Pair {a:self.surface,b:other.surface,box4:[a.domain[0],a.domain[1],b.domain[0],b.domain[1]]};
                    let mut attempt = |event| {
                        let mut emit = |root| {
                            if let Some(step) = self.seed(ctx,key,root) { out.push(step) }
                        };
                        if a.range.proved && b.range.proved && pair.isolated(event,ctx.tol,&mut emit) { return }
                        if let Some(root) = pair.root(event,ctx.tol) { emit(root) }
                    };
                    for (i,domain) in self.domain.into_iter().chain(other.domain).enumerate() {
                        for k in 0..2 {
                            if pair.box4[i][k] != domain[k] { continue }
                            let (l,r) = if i < 2 { (a,b) } else { (b,a) };
                            if l.meets_side(r,i%2,domain[k],ctx.tol) { attempt(Event::Side(i,domain[k])) }
                        }
                    }
                    let n = cross3(b.range.d[0],b.range.d[1]);
                    for i in 0..2 {
                        let g = dot3(n,a.range.d[i]);
                        if g.lo() <= 0. && g.hi() >= 0. { attempt(Event::Turn(i)) }
                    }
                })
            }
        }
        out
    }
}

#[derive(Clone,Copy)]
enum Event { Side(usize,f64),Turn(usize) }

struct Pair<'a> { a: &'a Surface,b: &'a Surface,box4: [[f64;2];4] }

impl Pair<'_> {
    /// Four equations in the product chart. The last row is the
    /// pinned coordinate or the derivative of the scalar triple
    /// product. Keeping the foot variables avoids an inverse at a
    /// seam and the same system works on either chart's sides.
    fn system<T: crate::jets::Coef>(&self,event: Event,x: [T;4]) -> Option<([T;4],[[T;4];4])> {
        use crate::util::taylor::Tay;
        let jet = |s,i: usize| crate::jets::surface(s,Tay::var(0,x[i]),Tay::var(1,x[i+1]));
        let a = jet(self.a,0)?;
        let b = jet(self.b,2)?;
        let zero = T::of(0.);
        let mut r = [zero;4];
        let mut j = [[zero;4];4];
        for k in 0..3 {
            r[k] = a[k].value()-b[k].value();
            j[k] = [a[k].d(0),a[k].d(1),zero-b[k].d(0),zero-b[k].d(1)];
        }
        match event {
            Event::Side(i,w) => { r[3] = x[i]-T::of(w); j[3][i] = T::of(1.) }
            Event::Turn(i) => {
                let triple = |a: [T;3],b: [T;3],c: [T;3]| {
                    a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0])
                };
                let (d,u,v) = (a.map(|p| p.d(i)),b.map(|p| p.d(0)),b.map(|p| p.d(1)));
                r[3] = triple(d,u,v);
                for k in 0..2 {
                    j[3][k] = triple(a.map(|p| p.partial(i).d(k)),u,v);
                    j[3][k+2] = triple(d,b.map(|p| p.partial(0).d(k)),v)+triple(d,u,b.map(|p| p.partial(1).d(k)));
                }
            }
        }
        Some((r,j))
    }

    fn equations(&self,event: Event,x: [f64;4]) -> ([f64;4],[[f64;4];4]) {
        let Event::Side(i,w) = event else {
            return self.system(event,x).unwrap_or(([f64::NAN;4],[[f64::NAN;4];4]))
        };
        let (p,a,b) = self.a.d1([x[0],x[1]]);
        let (q,c,d) = self.b.d1([x[2],x[3]]);
        let [u,v,t] = sub(p,q);
        let mut j = [[0.;4];4];
        for k in 0..3 { j[k] = [a[k],b[k],-c[k],-d[k]] }
        j[3][i] = 1.;
        ([u,v,t,x[i]-w],j)
    }

    /// A regular box has only isolated events. A shared rim, or a
    /// turn equation vanishing on a whole ruling, can instead give
    /// a positive-dimensional set. Do not ask the point isolator to
    /// enumerate such a set.
    fn isolated(&self,event: Event,tol: f64,emit: &mut impl FnMut([f64;4])) -> bool {
        let over = |d: &[[f64;2];4]| {
            let Event::Side(i,w) = event else { return self.system(event,d.map(|[l,h]| Iv::new(l,h))) };
            // A side only needs first derivatives. In particular this
            // avoids expanding third-order series for every trim.
            let a = self.a.enclose([d[0],d[1]]);
            let b = self.b.enclose([d[2],d[3]]);
            if !a.proved || !b.proved { return None }
            let mut r = [Iv::point(0.);4];
            let mut j = [[Iv::point(0.);4];4];
            for k in 0..3 {
                r[k] = a.at[k]-b.at[k];
                j[k] = [a.d[0][k],a.d[1][k],b.d[0][k].times(-1.),b.d[1][k].times(-1.)];
            }
            j[3][i] = Iv::point(1.);
            r[3] = Iv::new(d[i][0],d[i][1])-Iv::point(w);
            Some((r,j))
        };
        let Some((r,j)) = over(&self.box4) else { return false };
        if r.iter().any(|x| !x.has_zero()) { return true }
        let col = |i: usize| [j[0][i],j[1][i],j[2][i]];
        let mut det = Iv::point(0.);
        for i in 0..4 {
            let minor = dot3(col((i+1)%4),cross3(col((i+2)%4),col((i+3)%4)));
            det = det+j[3][i]*minor.times(if i%2 == 0 { -1. } else { 1. });
        }
        if det.has_zero() { return false }
        let system = isolate::Closures {
            at:&|x| self.equations(event,x),
            over:&|d| over(d).unwrap_or(([Iv::ANY;4],[[Iv::ANY;4];4])),
        };
        let near = |x| {
            let (r,_) = self.equations(event,x);
            norm([r[0],r[1],r[2]]) <= tol && r[3].abs() <= tol
        };
        let Ok(roots) = isolate::solve(&system,self.box4,tol*0.1,&near) else { return false };
        for p in roots { emit(p.at) }
        true
    }

    fn root(&self,event: Event,tol: f64) -> Option<[f64;4]> {
        let mut x = self.box4.map(|[l,h]| (l+h)*0.5);
        if let Event::Side(i,w) = event { x[i] = w }
        for _ in 0..12 {
            let (p,a,b) = self.a.d1([x[0],x[1]]);
            let (q,c,d) = self.b.d1([x[2],x[3]]);
            let mut j = [0.;16];
            let r = sub(p,q);
            for k in 0..3 { j[4*k..4*k+4].copy_from_slice(&[a[k],b[k],-c[k],-d[k]]) }
            let last = match event {
                Event::Side(i,w) => { j[12+i] = 1.; x[i]-w }
                Event::Turn(i) => {
                    let along = normalised([a,b][i])?;
                    let n = normalised(cross(c,d))?;
                    let g = dot(along,n);
                    for k in 0..4 {
                        let mut y = x;
                        let h = STEP*(1.+x[k].abs());
                        y[k] += h;
                        let gi = if k < 2 {
                            let (_,du,dv) = self.a.d1([y[0],y[1]]);
                            dot(normalised([du,dv][i])?,n)
                        } else { dot(along,self.b.normal([y[2],y[3]])?) };
                        j[12+k] = (gi-g)/h;
                    }
                    g
                }
            };
            if norm(r) <= 0.1*tol && last.abs() < 1e-9 { return Some(x) }
            let mut dx = [r[0],r[1],r[2],last];
            if !crate::util::linalg::lu_solve(4,&mut j,&mut dx) { return None }
            for k in 0..4 {
                x[k] -= dx[k];
                let [l,h] = self.box4[k];
                let pad = 0.25*(h-l);
                if !(l-pad <= x[k] && x[k] <= h+pad) { return None }
            }
        }
        None
    }
}
