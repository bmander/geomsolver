//! **Affine maps of the boundary**: `p ↦ M p + t`, `M` any invertible matrix. An affine map carries
//! every surface and curve onto one the kernel holds exactly, its parameters kept, so a solid
//! mapped keeps its topology and its pcurves (`Brep::mapped`). A kind whose image is its own kind is
//! written so (`Surface::mapped`, `Curve::mapped`); anything else is wrapped (`Mapped`,
//! `MappedCurve`), measured in space (its foot in the true metric) and met in its preimage, where
//! the closed forms are (`ssi::intersect`, `query::curve_surface`).
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{conjugate_bounds,hull,Box3,Carry,Curve,Frame,Rigid,Surface,Traced,Uv,V};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use super::enclose::{affine_point,affine_vector,curve_second,surface_second,Enclosed,Patch,I3};
use super::nearest::{cut,nearest,newton,Shape,Tiles};
use crate::util::kept::Kept;
use std::sync::Arc;

const TAU: f64 = std::f64::consts::TAU;
const PI: f64 = std::f64::consts::PI;

/// An invertible affine map `p ↦ m p + t`, `m` row-major.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Affine { pub m: [[f64;3];3],pub t: V }

/// How far a matrix may stray from a similarity, relative to its scale squared, and still be read
/// as one: the rounding a rotation's own entries carry.
const SIMILAR: f64 = 1e-13;

impl Affine {
    pub const IDENTITY: Affine = Affine {m:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],t:[0.;3]};
    /// Refused where it is not finite or not invertible (its determinant nothing against its
    /// columns' sizes).
    pub fn new(m: [[f64;3];3],t: V) -> Result<Affine,KernelError> {
        if !(m.iter().flatten().chain(&t).all(|x| x.is_finite())) { return Err(KernelError::failed("an affine map with an entry not finite")) }
        let a = Affine {m,t};
        let size = (0..3).map(|j| norm(a.column(j))).product::<f64>();
        if !(a.det().abs() > 1e-12*size) { return Err(KernelError::failed(format!("an affine map that is not invertible: {m:?}"))) }
        Ok(a)
    }
    /// The rigid motion as an affine map.
    pub fn of_rigid(r: &Rigid) -> Affine { Affine {m:r.r,t:r.t} }
    /// The stretch by `s[k]` along each of `f`'s axes about its origin (a ball's frame stretched
    /// into an ellipsoid's).
    pub fn stretch(f: &Frame,s: [f64;3]) -> Result<Affine,KernelError> {
        let m = outer(&[f.x,f.y,f.z],&s);
        let lin = Affine {m,t:[0.;3]};
        Affine::new(m,sub(f.o,lin.vector(f.o)))
    }
    pub fn point(&self,p: V) -> V { add(self.vector(p),self.t) }
    /// `Mᵀ v`: the covector that reads of a point what `v` reads of its image.
    fn vector_by(&self,v: V) -> V { [0,1,2].map(|j| dot(self.column(j),v)) }
    pub fn vector(&self,v: V) -> V { [dot(self.m[0],v),dot(self.m[1],v),dot(self.m[2],v)] }
    fn column(&self,j: usize) -> V { [self.m[0][j],self.m[1][j],self.m[2][j]] }
    pub fn det(&self) -> f64 { dot(self.m[0],cross(self.m[1],self.m[2])) }
    /// The rows of `M⁻¹`: the cofactors over the determinant.
    fn inverse_rows(&self) -> [V;3] {
        let d = self.det();
        [cross(self.column(1),self.column(2)),cross(self.column(2),self.column(0)),cross(self.column(0),self.column(1))]
            .map(|c| scale(c,1./d))
    }
    /// `M⁻ᵀ n`: where a normal goes (the covector a plane's normal is), not unit.
    pub fn normal(&self,n: V) -> V {
        let c = self.inverse_rows();
        std::array::from_fn(|i| (0..3).map(|k| c[k][i]*n[k]).sum())
    }
    /// A frame carried over and made orthonormal again: its origin and `x` mapped, its `z` where its
    /// plane's normal goes.
    pub(crate) fn frame(&self,f: &Frame) -> Frame { Frame::new(self.point(f.o),self.normal(f.z),self.vector(f.x)) }
    /// The inverse map.
    pub fn inverse(&self) -> Affine {
        let m = self.inverse_rows();
        let back = Affine {m,t:[0.;3]};
        Affine {m,t:scale(back.vector(self.t),-1.)}
    }
    /// This map, then `next`.
    pub fn then(&self,next: &Affine) -> Affine {
        let m = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| next.m[i][k]*self.m[k][j]).sum()));
        Affine {m,t:next.point(self.t)}
    }
    /// The singular values of `M`, least first: the least and greatest a length is stretched by.
    pub fn stretches(&self) -> [f64;3] { eigen3(outer(&self.m,&[1.;3])).0.map(|x| x.max(0.).sqrt()) }
    /// `M = s R` with `R` orthogonal, to rounding: the scale and the rigid motion that, scaled by
    /// it about the origin, is the map (`p ↦ s (R p + t / s)`), and whether `R` is proper.
    pub fn similarity(&self) -> Option<(f64,Rigid,bool)> {
        let mtm = outer(&self.m,&[1.;3]);
        let s2 = (mtm[0][0]+mtm[1][1]+mtm[2][2])/3.;
        let off = (0..3).flat_map(|i| (0..3).map(move |j| (i,j)))
            .map(|(i,j)| (mtm[i][j]-if i == j { s2 } else { 0. }).abs()).fold(0.,f64::max);
        if !(off <= SIMILAR*s2) { return None }
        let s = s2.sqrt();
        Some((s,Rigid {r:self.m.map(|row| row.map(|x| x/s)),t:scale(self.t,1./s)},self.det() > 0.))
    }
    /// Whether it is the identity to rounding.
    pub(crate) fn is_identity(&self) -> bool {
        let size = 1.+norm(self.t);
        (0..3).all(|i| (0..3).all(|j| (self.m[i][j]-if i == j { 1. } else { 0. }).abs() <= 1e-14) && self.t[i].abs() <= 1e-14*size)
    }
}

/// `Σ wₖ vₖ vₖᵀ`: a stretch along axes (`w` the stretches), a Gram matrix (`MᵀM`, the rows of `M`
/// with weights one), a quadric's form (`w` the inverse squared semi-axes).
fn outer(vs: &[V],w: &[f64]) -> [V;3] {
    std::array::from_fn(|i| std::array::from_fn(|j| vs.iter().zip(w).map(|(v,w)| w*v[i]*v[j]).sum()))
}

/// The eigenvalues of the symmetric `a`, ascending, and a unit eigenvector for each
/// (`util::linalg::sym_eigen`).
fn eigen3(a: [V;3]) -> ([f64;3],[V;3]) {
    use crate::util::linalg::{sym_eigen,Mat};
    let (l,v) = sym_eigen(&Mat::from_vec(3,3,a.iter().flatten().copied().collect()));
    ([l[0],l[1],l[2]],std::array::from_fn(|k| [v.at(0,k),v.at(1,k),v.at(2,k)]))
}

/// A map of a face's parameters, `uv ↦ m uv + t`: what a surface's own parameters become where its
/// image is written as another surface's (a plane's frame made orthonormal again, a cone's
/// generator scaled, a reflected revolution's `u` run the other way).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct UvMap { pub m: [[f64;2];2],pub t: Uv }

impl UvMap {
    pub(crate) const IDENTITY: UvMap = UvMap {m:[[1.,0.],[0.,1.]],t:[0.;2]};
    pub fn apply(&self,uv: Uv) -> Uv {
        [self.m[0][0]*uv[0]+self.m[0][1]*uv[1]+self.t[0],self.m[1][0]*uv[0]+self.m[1][1]*uv[1]+self.t[1]]
    }
    pub(crate) fn det(&self) -> f64 { self.m[0][0]*self.m[1][1]-self.m[0][1]*self.m[1][0] }
    /// This map, then `next`.
    pub(crate) fn then(&self,next: &UvMap) -> UvMap {
        let m = std::array::from_fn(|i| std::array::from_fn(|j| next.m[i][0]*self.m[0][j]+next.m[i][1]*self.m[1][j]));
        UvMap {m,t:next.apply(self.t)}
    }
    /// Each parameter scaled about nothing.
    fn scaled(su: f64,sv: f64) -> UvMap { UvMap {m:[[su,0.],[0.,sv]],t:[0.;2]} }
    /// As a map of space about the plane `z = 0` (a pcurve's points), `z` kept.
    pub(crate) fn spatial(&self) -> Affine {
        let m = self.m;
        Affine {m:[[m[0][0],m[0][1],0.],[m[1][0],m[1][1],0.],[0.,0.,1.]],t:[self.t[0],self.t[1],0.]}
    }
}

/// **The image of a surface under an affine map** (`Surface::Affine`): `A(S(u, v))` over the
/// preimage's own parameters, its foot found in space's own metric.
#[derive(Clone,Debug,PartialEq)]
pub struct Mapped {
    /// The map, preimage to image, and its inverse.
    pub map: Affine,
    pub back: Affine,
    /// The preimage: never itself an image, a plane or a B-spline sheet, which map to their own kinds.
    pub of: Surface,
    /// The preimage's frame carried over, made orthonormal: what `Surface::frame` lends it.
    pub frame: Frame,
    /// The least and greatest stretch of the map.
    pub stretch: [f64;2],
    /// A quadric's image in its principal axes, where its foot is found in closed form.
    pub quadric: Option<Quadric>,
    /// Its size, what a foot searched for is judged by: across its points, or an extrusion's
    /// curve's; nothing where the foot is a closed form.
    pub(crate) size: f64,
    /// What its searches begin from, read once (`nearest::Tiles`): its patch's, or an extrusion's
    /// curve's shadow along its rulings, the plane it falls on and the map onto it.
    tiles: Kept<Tiles<2>>,
    shadow: Kept<(Frame,Affine,Option<Tiles<1>>)>,
    /// Its axis's frame and its meridians at no turn and at half a turn, where the map keeps it a
    /// surface of revolution (`turned_foot`).
    round: Kept<Option<(Frame,[Tiles<1>;2])>>,
}

/// A sphere's or a cylinder's image about its principal axes: the ellipsoid of semi-axes `e` along
/// `f`'s axes, or the elliptic cylinder whose section square to `f.z` is the ellipse of semi-axes
/// `e` along `f.x` and `f.y`. A cone's: the elliptic cone `Σ λᵢ xᵢ² = 0` about its apex, along
/// `f`'s axes, `f.z` the one inside it (its `λ` the one negative), both nappes.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Quadric { Ellipsoid(Frame,[f64;3]),Cylinder(Frame,[f64;2]),Cone(Frame,[f64;3]) }

impl Quadric {
    /// The point nearest `p` (Eberly's, `ellipsoid_foot`, `ellipse_foot`), the outward unit normal
    /// there (the form's gradient, `xᵢ / eᵢ²`) and whether `p` is outside.
    fn foot(&self,p: V) -> (V,V,bool) {
        match *self {
            Quadric::Ellipsoid(f,e) => {
                let l = f.local(p);
                let x = ellipsoid_foot(e,l);
                let level: f64 = (0..3).map(|k| (l[k]/e[k])*(l[k]/e[k])).sum();
                (f.at(x),unit(f.dir(std::array::from_fn(|k| x[k]/(e[k]*e[k])))),level >= 1.)
            }
            Quadric::Cone(f,e) => {
                let l = f.local(p);
                let x = cone_feet(e,l)[0];
                let n = std::array::from_fn(|k| e[k]*x[k]);
                (f.at(x),unit(f.dir(n)),(0..3).map(|k| e[k]*l[k]*l[k]).sum::<f64>() >= 0.)
            }
            Quadric::Cylinder(f,e) => {
                let l = f.local(p);
                let [x,y] = ellipse_foot(e,[l[0],l[1]]);
                let level = (l[0]/e[0])*(l[0]/e[0])+(l[1]/e[1])*(l[1]/e[1]);
                (f.at([x,y,l[2]]),unit(f.dir([x/(e[0]*e[0]),y/(e[1]*e[1]),0.])),level >= 1.)
            }
        }
    }
    /// Whether two are one quadric, to `tol`: the same centre (a cylinder's axis the same line)
    /// and the same quadratic form `Σ (aᵢ · x)² / eᵢ²` (so axes along each other where the
    /// semi-axes differ, any across them where two are equal), whose change `δ` along a direction
    /// moves a radius `r` there by `r³ δ / 2`.
    pub(crate) fn same(&self,other: &Quadric,tol: f64) -> bool {
        let form = |axes: &[V],e: &[f64]| outer(axes,&e.iter().map(|e| 1./(e*e)).collect::<Vec<_>>());
        let near = |d: &[f64],e: &[f64],p: [V;3],q: [V;3]| {
            let far = d.iter().chain(e).fold(0.,|m: f64,&x| m.max(x));
            (0..3).all(|i| (0..3).all(|j| far*far*far*(p[i][j]-q[i][j]).abs() <= 2.*tol))
        };
        match (self,other) {
            (Quadric::Ellipsoid(f,d),Quadric::Ellipsoid(g,e)) => distance(f.o,g.o) <= tol
                && near(d,e,form(&[f.x,f.y,f.z],d),form(&[g.x,g.y,g.z],e)),
            (Quadric::Cylinder(f,d),Quadric::Cylinder(g,e)) => norm(cross(f.z,g.z)) <= 1e-12
                && norm(cross(sub(g.o,f.o),f.z)) <= tol
                && near(d,e,form(&[f.x,f.y],d),form(&[g.x,g.y],e)),
            _ => false,
        }
    }
}

impl Mapped {
    /// The image of `of` under `map`, `of` itself not an image.
    pub fn new(map: Affine,of: Surface) -> Mapped {
        debug_assert!(!matches!(of,Surface::Affine(_)),"an image of an image is the composite's");
        let frame = map.frame(of.frame());
        let o = frame.o;
        let s = map.stretches();
        let quadric = match of {
            Surface::Sphere(g,r) => {
                let l = [map.vector(scale(g.x,r)),map.vector(scale(g.y,r)),map.vector(scale(g.z,r))];
                let (lam,u) = eigen3(outer(&l,&[1.;3]));
                let z = if dot(cross(u[0],u[1]),u[2]) > 0. { u[2] } else { scale(u[2],-1.) };
                Some(Quadric::Ellipsoid(Frame {o,x:u[0],y:u[1],z},lam.map(|x| x.max(0.).sqrt())))
            }
            Surface::Cylinder(g,r) => {
                let d = unit(map.vector(g.z));
                let across = |w: V| { let w = map.vector(scale(w,r)); sub(w,scale(d,dot(w,d))) };
                let (p,q) = (across(g.x),across(g.y));
                // the two eigenvectors across the axis (the largest two), the larger first
                let (lam,u) = eigen3(outer(&[p,q],&[1.;2]));
                let x = unit(sub(u[2],scale(d,dot(u[2],d))));
                Some(Quadric::Cylinder(Frame {o,x,y:cross(d,x),z:d},[lam[2].max(0.).sqrt(),lam[1].max(0.).sqrt()]))
            }
            // about its apex, where its axis's plane section and its generators say one form:
            // `x² + y² = (tan a z)²` in the preimage's frame, carried back from space
            Surface::Cone(g,r,a) if a.dsin().abs() > 1e-9 => {
                let k = a.dtan();
                let back = map.inverse();
                let rows = [g.x,g.y,g.z].map(|w| back.vector_by(w));
                let (lam,u) = eigen3(outer(&rows,&[1.,1.,-k*k]));
                // the one negative, the cone's own axis, then the two across it
                let (x,z) = (u[1],u[0]);
                let f = Frame {o:map.point(g.at([0.,0.,-r/k])),x,y:cross(z,x),z};
                Some(Quadric::Cone(f,[lam[1],lam[2],lam[0]]))
            }
            _ => None,
        };
        let mut m = Mapped {back:map.inverse(),map,of,frame,stretch:[s[0],s[2]],quadric,size:0.,tiles:Kept::new(),shadow:Kept::new(),round:Kept::new()};
        if m.quadric.is_none() {
            let of = |[a,b]: [f64;2],n: usize| (0..=n).map(move |i| a+(b-a)*i as f64/n as f64);
            let ends = [m.d1([0.,0.]).0];
            let bx = match &m.of {
                Surface::Extrusion(_,c) => super::geom::curve_domain(c).map(|t| hull(of(t,16).map(|t| m.map.point(c.point(t))))),
                s => super::geom::domain(s).map(|[u,v]| hull(of(u,8).flat_map(|u| of(v,8).map(move |v| [u,v])).map(|uv| m.d1(uv).0))),
            }.unwrap_or_else(|| hull(ends));
            m.size = distance(bx.0,bx.1);
        }
        m
    }
    /// `S`, `S_u`, `S_v`.
    pub(crate) fn d1(&self,uv: Uv) -> (V,V,V) {
        let (p,su,sv) = self.of.d1(uv);
        (self.map.point(p),self.map.vector(su),self.map.vector(sv))
    }
    /// **The parameters of the surface's point nearest `p`**: an ellipsoid's, an elliptic
    /// cylinder's and an elliptic cone's in closed form; an extrusion's by its curve's shadow along
    /// its rulings, a plane curve searched whole; any other's searched whole over its patch
    /// (`nearest`), from the preimage's foot of the point carried back — which is the nearest in the
    /// preimage's metric and not in space's, a place to begin from and no more (#699).
    pub(crate) fn inverse(&self,p: V) -> Uv {
        match self.quadric {
            Some(Quadric::Cone(..)) => return self.feet(p)[0].unwrap(),
            Some(q) => return self.of.inverse(self.back.point(q.foot(p).0)),
            None => {}
        }
        if let Surface::Extrusion(f,c) = &self.of { return self.ruled_foot(p,f,c) }
        if let Some(uv) = self.turned_foot(p) { return uv }
        let start = self.local(p,self.of.inverse(self.back.point(p)));
        self.searched(p,start)
    }
    /// The foot nearest `hint`, by Newton's method from it, where it stands on the surface; else the
    /// nearest of all, where that is nearer.
    pub(crate) fn inverse_near(&self,p: V,hint: Uv) -> Uv {
        if self.quadric.is_some() || matches!(self.of,Surface::Extrusion(..)) { return self.inverse(p) }
        let near = self.local(p,hint);
        if near.1 <= super::geom::ON_PATCH*self.size { return self.wrapped(near.0) }
        let far = self.inverse(p);
        if distance(self.d1(far).0,p) < near.1-super::geom::tolerance(self.size) { far } else { self.wrapped(near.0) }
    }
    /// The foot Newton's method comes to from `hint` alone.
    pub(crate) fn foot_from(&self,p: V,hint: Uv) -> Uv {
        if self.quadric.is_some() { return self.inverse(p) }
        self.wrapped(self.local(p,hint).0)
    }
    /// The feet of `p` a face of it may hold, the nearest first: an elliptic cone's on each of its
    /// nappes (`Surface::feet`), any other's nearest alone.
    pub(crate) fn feet(&self,p: V) -> [Option<Uv>;2] {
        let Some(Quadric::Cone(f,e)) = self.quadric else { return [Some(self.inverse(p)),None] };
        let l = f.local(p);
        let mut feet = cone_feet(e,l).map(|x| {
            let uv = self.of.inverse(self.back.point(f.at(x)));
            // (the closed form's rounding, worst far from the apex, taken off)
            newton(self,p,uv,[[f64::NEG_INFINITY,f64::INFINITY];2])
        });
        if feet[1].1 < feet[0].1 { feet.swap(0,1) }
        feet.map(|(uv,_)| Some(self.wrapped(uv)))
    }
    /// The parameters its patch runs over, its periods and a ruling's length unbounded.
    fn reach(&self) -> [[f64;2];2] {
        let whole = super::geom::domain(&self.of).unwrap_or([[f64::NEG_INFINITY,f64::INFINITY];2]);
        let periods = self.of.periods();
        std::array::from_fn(|k| if periods[k].is_some() { [f64::NEG_INFINITY,f64::INFINITY] } else { whole[k] })
    }
    /// Newton's foot from `uv`, held to the patch, and how far it stands.
    fn local(&self,p: V,uv: Uv) -> (Uv,f64) { newton(self,p,uv,self.reach()) }
    /// `uv` with each closed parameter within its first period.
    fn wrapped(&self,mut uv: Uv) -> Uv {
        let periods = self.of.periods();
        for k in 0..2 { if let Some(per) = periods[k] { uv[k] = uv[k].rem_euclid(per); if uv[k] >= per { uv[k] = 0. } } }
        uv
    }
    /// The nearest of the whole patch, `found` a foot in hand.
    fn searched(&self,p: V,found: (Uv,f64)) -> Uv {
        let found = (self.wrapped(found.0),found.1);
        let pieces = |whole: [[f64;2];2]| -> Vec<[[f64;2];2]> {
            let [us,vs] = [0,1].map(|k| cut(whole[k],self.of.breaks(k,whole[k])));
            us.iter().flat_map(|&u| vs.iter().map(move |&v| [u,v])).collect()
        };
        let foot = match super::geom::domain(&self.of) {
            Some(whole) => nearest(self,p,found,self.tiles.get(|| Tiles::of(self,pieces(whole),self.size)),self.size),
            // a meridian with no end is a line, whose points within the foot's reach alone are asked
            None => {
                let v = found.0[1];
                let run = 2.*found.1/(self.stretch[0]*norm(self.of.d1(found.0).2)).max(f64::MIN_POSITIVE);
                nearest(self,p,found,&Tiles::of(self,pieces([[0.,TAU],[v-run,v+run]]),self.size.max(found.1)),self.size)
            }
        };
        self.wrapped(foot.at)
    }
    /// **The foot on a torus's or a revolution's image that is one of revolution still** — the map
    /// stretching along its axis, and alike every way across it: its meridian's in the half-plane
    /// `p` stands in, or in the one opposite. About its axis every turn is as near, which the whole
    /// patch searched would tell apart part by part. `None` for any other image.
    fn turned_foot(&self,p: V) -> Option<Uv> {
        let (Surface::Torus(f,..) | Surface::Revolution(f,_)) = &self.of else { return None };
        let (g,tiles) = self.round.get(|| {
            let [x,y,z] = [f.x,f.y,f.z].map(|w| self.map.vector(w));
            let (l,h) = (norm(x),norm(z));
            let off = (norm(y)-l).abs().max(dot(x,y).abs()/l).max(dot(x,z).abs()/h).max(dot(y,z).abs()/h);
            let whole = super::geom::domain(&self.of)?[1];
            if off > 1e-14*l { return None }
            let pieces = || cut(whole,self.of.breaks(1,whole)).into_iter().map(|v| [v]).collect();
            Some((Frame {o:self.map.point(f.o),x:scale(x,1./l),y:scale(y,1./l),z:scale(z,1./h)},
                [0.,PI].map(|u| Tiles::of(&Meridian {of:self,u},pieces(),self.size))))
        }).as_ref()?;
        let l = g.local(p);
        let (turn,q) = (l[1].datan2(l[0]),g.at([l[0].dhypot(l[1]),0.,l[2]]));
        let within = if self.of.periods()[1].is_some() { [f64::NEG_INFINITY,f64::INFINITY] } else { super::geom::domain(&self.of)?[1] };
        let v = self.of.inverse(self.back.point(q))[1];
        let [a,b] = [0,1].map(|k| {
            let s = Meridian {of:self,u:[0.,PI][k]};
            let foot = nearest(&s,q,newton(&s,q,[v],[within]),&tiles[k],self.size);
            (foot.d,[turn+s.u,foot.at[0]])
        });
        Some(self.wrapped(if b.0 < a.0 { b.1 } else { a.1 }))
    }
    /// An extrusion's foot: its curve's shadow along the rulings `p` is nearest to in the plane
    /// square to them, and how far along its ruling; past a spline's end, on its tangent there
    /// (`geom::run_on`), as the extrusion runs on.
    fn ruled_foot(&self,p: V,f: &Frame,c: &Curve) -> Uv {
        let along = self.map.vector(f.z);
        // (the map, then onto the plane square to the rulings)
        let (g,flat,tiles) = self.shadow.get(|| {
            let g = Frame::new([0.;3],along,self.map.vector(f.x));
            let flat = Affine {m:[self.map.vector_by(g.x),self.map.vector_by(g.y),[0.;3]],t:[dot(g.x,self.map.t),dot(g.y,self.map.t),0.]};
            (g,flat,tiled(&flat,c,self.size))
        });
        let q = [dot(g.x,p),dot(g.y,p),0.];
        let mut u = foot_on(flat,c,q,self.of.inverse(self.back.point(p))[0],tiles.as_ref(),self.size);
        if let Some([a,z]) = super::geom::ends_of(c).map(|b| b.domain()) {
            let end = if u <= a { a } else if u >= z { z } else { f64::NAN };
            if end.is_finite() {
                let (x,d) = c.d1(end);
                let d = flat.vector(d);
                let s = dot(sub(q,flat.point(x)),d)/dot(d,d);
                if (end == a && s < 0.) || (end == z && s > 0.) { u = end+s }
            }
        }
        let x = self.map.point(super::geom::run_on(c,u).0);
        self.wrapped([u,dot(sub(p,x),along)/dot(along,along)])
    }
    /// The signed distance and the unit normal at the foot, its gradient, positive on the side of
    /// `S_u × S_v` (outward from a quadric's image unless the map reverses space). A quadric's in
    /// closed form; any other's on the side of the normal the point stands along, or, where it
    /// stands along no normal (a foot Newton did not reach), the side the preimage's says.
    pub(crate) fn side(&self,p: V) -> (f64,V) {
        let flip = if self.map.det() < 0. { -1. } else { 1. };
        if let Some(q @ (Quadric::Ellipsoid(..) | Quadric::Cylinder(..))) = self.quadric {
            let (x,out,outside) = q.foot(p);
            let d = distance(p,x);
            return (if outside { flip*d } else { -flip*d },scale(out,flip))
        }
        let uv = self.inverse(p);
        let at = self.d1(uv);
        // (past the patch's edge its distance runs on along the normal there, as any patch's)
        if let (true,Some(domain)) = (self.of.bounded(),super::geom::domain(&self.of)) {
            let periods = self.of.periods();
            let past = |uv: Uv| (0..2).any(|k| periods[k].is_none() && (uv[k] <= domain[k][0] || uv[k] >= domain[k][1]));
            if past(uv) {
                // (a definition's patch carried on by its own formula, as its preimage's side is
                // read — `Blend::side` — where a foot of the continuation stands past the edge)
                if let Surface::Defined(..) = self.of {
                    let (on,_) = newton(self,p,uv,[[f64::NEG_INFINITY,f64::INFINITY];2]);
                    if past(on) { return super::geom::patch_side_at(p,on,self.d1(on),domain,&|uv| self.d1(uv)) }
                }
                return super::geom::patch_side_at(p,uv,at,domain,&|uv| self.d1(uv))
            }
        }
        let (x,su,sv) = at;
        let q = self.back.point(p);
        let n = crate::util::space::normalised(cross(su,sv))
            .unwrap_or_else(|| unit(scale(self.map.normal(self.of.gradient(q)),flip)));
        let (e,d) = (sub(p,x),distance(p,x));
        let along = dot(e,n);
        let sign = if along.abs() >= 0.5*d { along } else { flip*self.of.implicit(q) };
        (if sign < 0. { -d } else { d },n)
    }
    /// How far `p` stands from the patch's own points, where its preimage has a domain's edge.
    pub(crate) fn off_patch(&self,p: V) -> Option<f64> {
        self.of.bounded().then(|| distance(p,self.d1(self.inverse(p)).0))
    }
    /// The length over which it turns appreciably: a quadric's least radius of curvature, else the
    /// preimage's shrunk by what a map can do to a curvature (`σ_min³ / σ_max²`).
    pub(crate) fn feature(&self) -> f64 {
        match self.quadric {
            Some(Quadric::Ellipsoid(_,e)) => { let lo = e[0].min(e[1]).min(e[2]); lo*lo/e[0].max(e[1]).max(e[2]) }
            Some(Quadric::Cylinder(_,e)) => e[1]*e[1]/e[0],
            None | Some(Quadric::Cone(..)) => {
                let [lo,hi] = self.stretch;
                (self.of.feature()*lo*lo*lo/(hi*hi)).max(f64::MIN_POSITIVE)
            }
        }
    }
}

/// A net's poles carried by `f`, its weights and knots kept (a rational net's image is the net of
/// its poles' images under an affine map).
pub(crate) fn net_mapped(n: &super::nurbs::Net,f: &dyn Fn(V) -> V) -> super::nurbs::Net {
    (n.clone()).with_poles(n.poles.iter().map(|row| row.iter().map(|&p| f(p)).collect()).collect())
}

/// **The image of a curve under an affine map** (`Curve::Affine`): `A(C((t − β) / α))`, the
/// preimage's own parameter where `at = [α, β]` is `[1, 0]` (an edge's curve), or run so that a
/// pcurve keeps reading its edge's parameter where the edge's curve was written anew.
#[derive(Clone,Debug,PartialEq)]
pub struct MappedCurve { pub map: Affine,pub back: Affine,pub of: Curve,pub at: [f64;2],
    /// The greatest stretch of the map (`speed`).
    pub stretch: f64,
    /// Its size, what its foot is judged by, and what its searches begin from.
    pub(crate) size: f64,
    tiles: Kept<Option<Tiles<1>>> }

/// A curve's image as `nearest` reads it, in the curve's own parameter: under a map, or a map onto
/// a plane (`Mapped::ruled_foot`).
struct Image<'a> { map: &'a Affine,of: &'a Curve }

impl Shape<1> for Image<'_> {
    fn at(&self,[t]: [f64;1]) -> (V,[V;1]) { let (x,d) = self.of.d1(t); (self.map.point(x),[self.map.vector(d)]) }
    fn second(&self,[t]: [f64;1]) -> [[V;1];1] { [[self.map.vector(self.of.d2(t).2)]] }
    fn over(&self,bx: [[f64;2];1]) -> Patch<1> {
        let e = self.of.enclose(bx);
        Patch {at:affine_point(self.map,e.at),d:[affine_vector(self.map,e.d[0])],proved:e.proved}
    }
    fn bent(&self,[t]: [[f64;2];1]) -> Option<[[I3;1];1]> {
        Some([[affine_vector(self.map,curve_second(self.of,t,&self.of.enclose([t]))?)]])
    }
}

/// The parts a search of `c`'s image under `map` begins from; none for a line.
fn tiled(map: &Affine,c: &Curve,size: f64) -> Option<Tiles<1>> {
    let whole = super::geom::curve_domain(c)?;
    Some(Tiles::of(&Image {map,of:c},cut(whole,c.breaks(whole)).into_iter().map(|t| [t]).collect(),size))
}

/// The parameter of `c`'s own point whose image under `map` is nearest `p`, from `t`, `tiles` its
/// parts (`tiled`) and `size` the image's.
fn foot_on(map: &Affine,c: &Curve,p: V,t: f64,tiles: Option<&Tiles<1>>,size: f64) -> f64 {
    let s = Image {map,of:c};
    let open = [f64::NEG_INFINITY,f64::INFINITY];
    let within = if c.period().is_some() { open } else { super::geom::curve_domain(c).unwrap_or(open) };
    let found = newton(&s,p,[t],[within]);
    // (a line's one foot is its nearest point)
    tiles.map_or(found.0,|tiles| nearest(&s,p,found,tiles,size).at)[0]
}

/// A surface's image's meridian at the turn `u`.
struct Meridian<'a> { of: &'a Mapped,u: f64 }

impl Shape<1> for Meridian<'_> {
    fn at(&self,[v]: [f64;1]) -> (V,[V;1]) { let (x,_,d) = self.of.d1([self.u,v]); (x,[d]) }
    fn second(&self,[v]: [f64;1]) -> [[V;1];1] { [[Shape::second(self.of,[self.u,v])[1][1]]] }
    fn over(&self,[v]: [[f64;2];1]) -> Patch<1> {
        let e = Shape::over(self.of,[[self.u;2],v]);
        Patch {at:e.at,d:[e.d[1]],proved:e.proved}
    }
    fn bent(&self,[v]: [[f64;2];1]) -> Option<[[I3;1];1]> { Some([[self.of.bent([[self.u;2],v])?[1][1]]]) }
}

impl Shape<2> for Mapped {
    fn at(&self,uv: Uv) -> (V,[V;2]) { let (x,a,b) = self.d1(uv); (x,[a,b]) }
    fn second(&self,uv: Uv) -> [[V;2];2] {
        let (a,b,c) = super::geom::second(&self.of,uv);
        let [a,b,c] = [a,b,c].map(|v| self.map.vector(v));
        [[a,b],[b,c]]
    }
    fn over(&self,bx: [[f64;2];2]) -> Patch<2> {
        // (a canal's over its own side of a break: `Blend::stretches`)
        let e = self.of.defined::<crate::blend::Blend>().map_or_else(|| self.of.enclose(bx),|b| b.enclosed_between(bx));
        Patch {at:affine_point(&self.map,e.at),d:e.d.map(|d| affine_vector(&self.map,d)),proved:e.proved}
    }
    fn bent(&self,bx: [[f64;2];2]) -> Option<[[I3;2];2]> {
        let [a,b,c] = surface_second(&self.of,bx)?.map(|d| affine_vector(&self.map,d));
        Some([[a,b],[b,c]])
    }
}

impl MappedCurve {
    pub fn new(map: Affine,of: Curve,at: [f64;2]) -> MappedCurve {
        debug_assert!(!matches!(of,Curve::Affine(_)),"an image of an image is the composite's");
        let size = super::geom::curve_domain(&of).map_or(0.,|[a,b]| {
            let (lo,hi) = hull((0..=16).map(|i| map.point(of.point(a+(b-a)*i as f64/16.))));
            distance(lo,hi)
        });
        MappedCurve {back:map.inverse(),stretch:map.stretches()[2],map,of,at,size,tiles:Kept::new()}
    }
    fn local(&self,t: f64) -> f64 { (t-self.at[1])/self.at[0] }
    fn global(&self,s: f64) -> f64 { self.at[0]*s+self.at[1] }
    /// `C` at `t`: the preimage's point mapped.
    pub(crate) fn point(&self,t: f64) -> V { self.map.point(self.of.point(self.local(t))) }
    /// The preimage's places (`Curve::places`): an affine map keeps a surface's degree.
    pub(crate) fn places(&self,[a,b]: [f64;2],n: usize) -> Box<dyn Iterator<Item = f64> + '_> {
        let (x,y) = (self.local(a),self.local(b));
        Box::new(self.of.places([x.min(y),x.max(y)],n).map(move |s| self.global(s).clamp(a,b)))
    }
    /// The preimage's marks (`Curve::marks`), mapped.
    pub(crate) fn marks(&self,[a,b]: [f64;2]) -> Vec<(f64,V)> {
        let (x,y) = (self.local(a),self.local(b));
        let mut out: Vec<(f64,V)> = self.of.marks([x.min(y),x.max(y)]).into_iter().map(|(s,p)| (self.global(s),self.map.point(p))).collect();
        if self.at[0] < 0. { out.reverse() }
        out
    }
    /// `C` and `C'` at `t`, read without the preimage's second rate.
    pub(crate) fn d1(&self,t: f64) -> (V,V) {
        let (x,d) = self.of.d1(self.local(t));
        (self.map.point(x),scale(self.map.vector(d),1./self.at[0]))
    }
    pub(crate) fn d2(&self,t: f64) -> (V,V,V) {
        let (x,d,dd) = self.of.d2(self.local(t));
        let a = self.at[0];
        (self.map.point(x),scale(self.map.vector(d),1./a),scale(self.map.vector(dd),1./(a*a)))
    }
    pub(crate) fn period(&self) -> Option<f64> { self.of.period().map(|p| p*self.at[0]) }
    pub(crate) fn breaks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        self.of.breaks([self.local(a),self.local(b)]).into_iter().map(|s| self.global(s)).collect()
    }
    /// The parameter of the nearest point of the whole curve, searched from the preimage's foot of
    /// the point carried back (`foot_on`).
    pub(crate) fn inverse(&self,p: V) -> f64 {
        let tiles = self.tiles.get(|| tiled(&self.map,&self.of,self.size));
        let t = self.global(foot_on(&self.map,&self.of,p,self.of.inverse(self.back.point(p)),tiles.as_ref(),self.size));
        match self.period() { Some(per) => t.rem_euclid(per.abs()),None => t }
    }
    /// A conic preimage's image boxed exactly over `span` of its own parameter.
    fn conic(&self,f: &Frame,a: f64,b: f64,span: [f64;2]) -> Box3 {
        conjugate_bounds(self.map.point(f.o),self.map.vector(scale(f.x,a)),self.map.vector(scale(f.y,b)),span)
    }
    pub(crate) fn speed(&self) -> f64 { self.of.speed()*self.stretch/self.at[0] }
    pub(crate) fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let (s0,s1) = (self.local(t0),self.local(t1));
        match self.of {
            Curve::Line {p,d} => hull([s0,s1].map(|s| self.map.point(add(p,scale(d,s))))),
            Curve::Circle(f,r) => self.conic(&f,r,r,[s0,s1]),
            Curve::Ellipse(f,a,b) => self.conic(&f,a,b,[s0,s1]),
            Curve::BSpline(ref b) => hull(b.poles_over([s0.min(s1),s0.max(s1)]).iter().map(|&p| self.map.point(p))),
            _ => super::geom::boxed(&self.map,self.of.bounds([s0,s1])),
        }
    }
}

impl Surface {
    /// **The surface's image under `a`**, and what its parameters become there: `S'(φ(u, v)) =
    /// A(S(u, v))`. A kind whose image is its own kind is written so — moved or reflected where `a`
    /// is rigid, scaled where it is a similarity, a plane on its frame made orthonormal again, a
    /// B-spline's poles mapped, a blend carried along a line by its edges' images — and anything
    /// else is wrapped (`Surface::Affine`), its parameters its own.
    #[doc(hidden)]
    pub fn mapped(&self,a: &Affine) -> (Surface,UvMap) {
        if let Surface::Affine(m) = self { return m.of.mapped(&m.map.then(a)) }
        if a.is_identity() { return (self.clone(),UvMap::IDENTITY) }
        let wrapped = || (Surface::Affine(Arc::new(Mapped::new(*a,self.clone()))),UvMap::IDENTITY);
        if let Some((s,r,proper)) = a.similarity() {
            let (rigid,phi) = if proper { (self.moved(&r),UvMap::IDENTITY) } else {
                match self.reflected(&r) {
                    Ok((surface,flip)) => (surface,if flip { UvMap::scaled(-1.,1.) } else { UvMap::IDENTITY }),
                    Err(_) => return wrapped(),
                }
            };
            if (s-1.).abs() <= 1e-15 { return (rigid,phi) }
            return match rigid.scaled(s) { Some((surface,psi)) => (surface,phi.then(&psi)),None => wrapped() }
        }
        match self {
            Surface::Plane(f) => {
                let (o,x,y) = (a.point(f.o),a.vector(f.x),a.vector(f.y));
                let g = Frame::new(o,cross(x,y),x);
                (Surface::Plane(g),UvMap {m:[[dot(x,g.x),dot(y,g.x)],[dot(x,g.y),dot(y,g.y)]],t:[0.;2]})
            }
            Surface::BSpline(f,n) => (Surface::BSpline(*f,Arc::new(net_mapped(n,&|p| a.point(p)))),UvMap::IDENTITY),
            Surface::Defined(f,d) => match d.mapped(a) {
                Some(d) => (Surface::Defined(a.frame(f),d),UvMap::IDENTITY),
                None => wrapped(),
            },
            _ => wrapped(),
        }
    }
    /// The surface scaled by `s > 0` about the origin, and what its parameters become: a radius and
    /// a length along it scale, an angle does not. None for a face family's wall.
    fn scaled(&self,s: f64) -> Option<(Surface,UvMap)> {
        let at = |f: &Frame| Frame {o:scale(f.o,s),..*f};
        let sc = Affine {m:[[s,0.,0.],[0.,s,0.],[0.,0.,s]],t:[0.;3]};
        Some(match *self {
            Surface::Plane(f) => (Surface::Plane(at(&f)),UvMap::scaled(s,s)),
            Surface::Cylinder(f,r) => (Surface::Cylinder(at(&f),s*r),UvMap::scaled(1.,s)),
            Surface::Cone(f,r,h) => (Surface::Cone(at(&f),s*r,h),UvMap::scaled(1.,s)),
            Surface::Sphere(f,r) => (Surface::Sphere(at(&f),s*r),UvMap::IDENTITY),
            Surface::Torus(f,big,r) => (Surface::Torus(at(&f),s*big,s*r),UvMap::IDENTITY),
            Surface::Extrusion(f,ref c) => {
                let (c,[al,be]) = c.mapped(&sc);
                (Surface::Extrusion(at(&f),Arc::new(c)),UvMap {m:[[al,0.],[0.,s]],t:[be,0.]})
            }
            Surface::Revolution(f,ref c) => {
                let (c,[al,be]) = c.mapped(&sc);
                (Surface::Revolution(at(&f),Arc::new(c)),UvMap {m:[[1.,0.],[0.,al]],t:[0.,be]})
            }
            Surface::BSpline(f,ref n) => (Surface::BSpline(f,Arc::new(net_mapped(n,&|p| scale(p,s)))),UvMap::IDENTITY),
            Surface::Defined(f,ref d) => (Surface::Defined(at(&f),d.mapped(&sc)?),UvMap::IDENTITY),
            Surface::Offset(f,ref n,d) => (Surface::Offset(f,Arc::new(net_mapped(n,&|p| scale(p,s))),s*d),UvMap::IDENTITY),
            // its curve scaled as an extrusion's is, its radius with it
            Surface::Tube(f,ref c,r) => {
                let (c,[al,be]) = c.mapped(&sc);
                (Surface::Tube(at(&f),Arc::new(c),s*r),UvMap {m:[[al,0.],[0.,1.]],t:[be,0.]})
            }
            Surface::Affine(..) => return None,
        })
    }
}

impl super::blend::Blend {
    /// Its image under `a`, where a map carries it as one: both edges mapped and each run over its
    /// own image's parameters, a step along a line along the step's image, a screw scaled where `a`
    /// is a similarity. None for a screw under any other map.
    pub(crate) fn mapped(&self,a: &Affine) -> Option<super::blend::Blend> {
        let carry = match self.carry {
            Carry::Line {delta} => Carry::Line {delta:a.vector(delta)},
            Carry::Screw {center,axis,angle,advance} => {
                let (s,r,proper) = a.similarity()?;
                if !proper { return None }
                let axis = r.vector(axis);
                Carry::Screw {center:a.point(center),axis,angle,advance:s*advance}
            }
        };
        let (ca,[aa,ba]) = self.a.mapped(a);
        let (cb,[ab,bb]) = self.b.mapped(a);
        Some(super::blend::Blend::of(ca,self.ta.map(|t| aa*t+ba),cb,self.tb.map(|t| ab*t+bb),carry,self.closed))
    }
}

impl Curve {
    /// **The curve's image under `a`**, and how its parameter runs there, `[α, β]` with `α > 0`:
    /// `C'(α t + β) = A(C(t))`. A line is a line at the speed the map gives its direction, a circle
    /// or an ellipse an ellipse about its principal axes (or a circle) started where the map takes
    /// its own start, a B-spline its poles mapped, a traced curve its points and surfaces; a rigid
    /// motion moves any curve, and anything else is wrapped (`Curve::Affine`).
    pub fn mapped(&self,a: &Affine) -> (Curve,[f64;2]) {
        if let Curve::Affine(m) = self {
            let (c,[al,be]) = m.of.mapped(&m.map.then(a));
            // `self(t) = map(of((t − β₀) / α₀))`
            let [a0,b0] = m.at;
            return (c,[al/a0,be-al*b0/a0])
        }
        if a.is_identity() { return (self.clone(),[1.,0.]) }
        let wrapped = || (Curve::Affine(Arc::new(MappedCurve::new(*a,self.clone(),[1.,0.]))),[1.,0.]);
        match *self {
            Curve::Line {p,d} => { let v = a.vector(d); let l = norm(v); (Curve::Line {p:a.point(p),d:scale(v,1./l)},[l,0.]) }
            Curve::Circle(f,r) => conic(a,f.o,scale(f.x,r),scale(f.y,r)),
            Curve::Ellipse(f,ea,eb) => conic(a,f.o,scale(f.x,ea),scale(f.y,eb)),
            Curve::BSpline(ref b) => {
                let poles = b.poles.iter().map(|&p| a.point(p)).collect();
                (Curve::BSpline(Arc::new(((**b).clone()).with_poles(poles))),[1.,0.])
            }
            // (its parameter at each point carried with it, `Traced::carried`, under a similarity,
            // which scales every stretch alike; under any other map, which changes their lengths
            // unevenly, the trace's image, smooth in its own parameter as the trace is)
            Curve::Traced(ref c) => match a.similarity() {
                Some(_) => (Curve::Traced(Arc::new(Traced::carried(c.a.mapped(a).0,c.b.mapped(a).0,
                    c.pts.iter().map(|&p| a.point(p)).collect(),c))),[1.,0.]),
                None => wrapped(),
            },
            Curve::Defined(ref d) => d.mapped(a).unwrap_or_else(wrapped),
            Curve::Affine(_) => unreachable!("composed above"),
        }
    }
}

/// `o + cos t p + sin t q` carried by `a`: the ellipse about its principal axes, the longer first
/// (a circle where they are equal), and the turn `φ` its parameter starts from, `τ = t − φ`: with
/// `p', q'` the images, `tan 2φ = 2 p'·q' / (p'·p' − q'·q')` turns them square to each other.
fn conic(a: &Affine,o: V,p: V,q: V) -> (Curve,[f64;2]) {
    let (p,q) = (a.vector(p),a.vector(q));
    let mut phi = 0.5*(2.*dot(p,q)).datan2(dot(p,p)-dot(q,q));
    let axes = |phi: f64| { let (s,c) = phi.dsin_cos(); (add(scale(p,c),scale(q,s)),sub(scale(q,c),scale(p,s))) };
    let (mut major,mut minor) = axes(phi);
    if norm(major) < norm(minor) { phi += 0.5*PI; (major,minor) = axes(phi); }
    let (ea,eb) = (norm(major),norm(minor));
    let x = scale(major,1./ea);
    let y = scale(minor,1./eb);
    let f = Frame {o:a.point(o),x,y,z:cross(x,y)};
    let c = if ea-eb <= 1e-14*ea { Curve::Circle(f,ea) } else { Curve::Ellipse(f,ea,eb) };
    // `τ` held to a turn from where `t = 0` falls (a blend's edge's run; an edge's own is held to
    // its first period by `Brep::mapped`)
    (c,[1.,(-phi).rem_euclid(TAU)])
}

/// **The point of an ellipsoid nearest `q`**: `q` in the ellipsoid's own frame, `e` its semi-axes
/// along that frame's axes, the foot in the same coordinates. Eberly's robust reduction ("Distance
/// from a point to an ellipse, an ellipsoid, or a hyperellipsoid", 2013): the axes ordered longest
/// first and the point folded into the first octant, where the foot is `xᵢ = rᵢ yᵢ / (s + rᵢ)` at
/// the one root `s` of a function that falls monotonically over a bracket it is bisected in to the
/// last bit; a point on a plane of symmetry the foot either in that plane or off it, as the root's
/// bracket says, and on an axis likewise. The global nearest point, inside the solid as outside it,
/// so the normal through it passes through `q`.
pub fn ellipsoid_foot(e: [f64;3],q: V) -> V {
    let mut order = [0usize,1,2];
    order.sort_by(|&i,&j| e[j].total_cmp(&e[i]));
    let x = foot_sorted(order.map(|k| e[k]),order.map(|k| q[k].abs()));
    let mut out = [0.;3];
    for (n,&k) in order.iter().enumerate() { out[k] = x[n].copysign(q[k]); }
    out
}

/// **The points of an elliptic cone nearest `q` on each of its nappes** — `λ₀ x² + λ₁ y² = |λ₂| z²`
/// about its apex, `λ₁ ≥ λ₀ > 0 > λ₂` — that on `q`'s own side of the apex first, which is the
/// nearer (the other's mirrored across `z = 0` would stand nearer still). A foot is `xᵢ = qᵢ / (1 +
/// t λᵢ)` at a root of `φ(t) = Σ λᵢ xᵢ²`. Between `−1/λ₁` and `1/|λ₂|` every `1 + t λᵢ` is positive
/// (the squared distance less `t φ` convex, so the foot is the nearest there is) and `φ` falls: one
/// root, bisected for to the last bit; past `1/|λ₂|` `z` changes sign, and a root there is the other
/// nappe's foot, its apex where there is none. On a plane of symmetry the foot may stand off it,
/// where `φ` keeps its sign to the bracket's end: there the coordinate is what `φ = 0` leaves it.
fn cone_feet(e: [f64;3],q: V) -> [V;2] {
    // (a coordinate on its plane of symmetry stays there, whatever the end of the bracket divides by)
    let of = |t: f64| -> V { std::array::from_fn(|k| if q[k] == 0. { 0. } else { q[k]/(1.+t*e[k]) }) };
    let phi = |t: f64| { let x = of(t); e[0]*x[0]*x[0]+e[1]*x[1]*x[1]+e[2]*x[2]*x[2] };
    let bisect = |mut a: f64,mut b: f64,falls: bool| {
        for _ in 0..2200 {
            let m = 0.5*(a+b);
            if m <= a.min(b) || m >= a.max(b) { break }
            if (phi(m) > 0.) == falls { a = m } else { b = m }
        }
        0.5*(a+b)
    };
    let (lo,hi) = (-1./e[1],-1./e[2]);
    // the coordinate `k` a foot takes off its plane of symmetry, the others at `t`
    let off = |t: f64,k: usize| -> V {
        let mut x = of(t);
        x[k] = 0.;
        let rest: f64 = (0..3).map(|i| e[i]*x[i]*x[i]).sum();
        x[k] = (-rest/e[k]).max(0.).sqrt().copysign(q[k]);
        x
    };
    let near = {
        // (each end's limit without the coordinate that is without bound there)
        let at = |t: f64,k: usize| { let mut x = of(t); x[k] = 0.; (0..3).map(|i| e[i]*x[i]*x[i]).sum::<f64>() };
        if q[1] == 0. && at(lo,1) <= 0. { off(lo,1) }
        else if q[2] == 0. { off(hi,2) }
        else { of(bisect(lo,hi,true)) }
    };
    let far = if q[2] == 0. { [near[0],near[1],-near[2]] } else {
        // (`φ` rises from without bound below; how far out its sign settles: doubled to)
        let (mut b,mut found) = (2.*hi,false);
        for _ in 0..200 { if phi(b) > 0. { found = true; break } b *= 2.; }
        if found { of(bisect(hi,b,false)) } else { [0.;3] }
    };
    [near,far]
}

/// The point of the ellipse of semi-axes `e` along its frame's axes nearest `q`, as `ellipsoid_foot`.
pub(crate) fn ellipse_foot(e: [f64;2],q: [f64;2]) -> [f64;2] {
    let swap = e[1] > e[0];
    let (es,qs) = if swap { ([e[1],e[0]],[q[1],q[0]]) } else { (e,q) };
    let x = foot_planar(es,[qs[0].abs(),qs[1].abs()]);
    let x = [x[0].copysign(qs[0]),x[1].copysign(qs[1])];
    if swap { [x[1],x[0]] } else { x }
}

/// `ellipsoid_foot` for semi-axes `e₀ ≥ e₁ ≥ e₂` and a point `y` in the first octant.
fn foot_sorted([e0,e1,e2]: [f64;3],[y0,y1,y2]: [f64;3]) -> [f64;3] {
    if y2 > 0. {
        if y1 > 0. {
            if y0 > 0. {
                let z = [y0/e0,y1/e1,y2/e2];
                let g = z[0]*z[0]+z[1]*z[1]+z[2]*z[2]-1.;
                if g == 0. { return [y0,y1,y2] }
                let r = [(e0/e2)*(e0/e2),(e1/e2)*(e1/e2),1.];
                let s = foot_root(&r,&z,g);
                return [r[0]*y0/(s+r[0]),r[1]*y1/(s+r[1]),y2/(s+1.)]
            }
            let [x1,x2] = foot_planar([e1,e2],[y1,y2]);
            return [0.,x1,x2]
        }
        if y0 > 0. { let [x0,x2] = foot_planar([e0,e2],[y0,y2]); return [x0,0.,x2] }
        return [0.,0.,e2]
    }
    // on the plane of the two longer axes: the foot off it where the point is near enough the
    // middle that the normal from the shortest axis's side reaches it
    let (d0,d1) = (e0*e0-e2*e2,e1*e1-e2*e2);
    let (n0,n1) = (e0*y0,e1*y1);
    if n0 < d0 && n1 < d1 {
        let (a,b) = (n0/d0,n1/d1);
        let disc = 1.-a*a-b*b;
        if disc > 0. { return [e0*a,e1*b,e2*disc.sqrt()] }
    }
    let [x0,x1] = foot_planar([e0,e1],[y0,y1]);
    [x0,x1,0.]
}

/// The nearest point of the ellipse of semi-axes `e₀ ≥ e₁` to `y` in its first quadrant.
fn foot_planar([e0,e1]: [f64;2],[y0,y1]: [f64;2]) -> [f64;2] {
    if y1 > 0. {
        if y0 > 0. {
            let z = [y0/e0,y1/e1];
            let g = z[0]*z[0]+z[1]*z[1]-1.;
            if g == 0. { return [y0,y1] }
            let r = [(e0/e1)*(e0/e1),1.];
            let s = foot_root(&r,&z,g);
            return [r[0]*y0/(s+r[0]),y1/(s+1.)]
        }
        return [0.,e1]
    }
    let d0 = e0*e0-e1*e1;
    let n0 = e0*y0;
    if n0 < d0 { let a = n0/d0; return [e0*a,e1*(1.-a*a).max(0.).sqrt()] }
    [e0,0.]
}

/// The root `s > −1` of `G(s) = Σ (rᵢ zᵢ / (s + rᵢ))² − 1 = 0` (the last `r` is 1, every `z`
/// positive), `g` its value at `s = 0`: bracketed between `z_last − 1` and 0 or the norm of `rᵢ zᵢ`
/// less one, the side `g` says. `G` falls and is convex there, so Newton from the bracket's left
/// end climbs to the root without passing it, a step at a time; where a step stops climbing or
/// leaves the bracket, the bracket is bisected to the last bit instead.
fn foot_root(r: &[f64],z: &[f64],g: f64) -> f64 {
    let n = r.len();
    let mut num = [0.;3];
    for i in 0..n { num[i] = r[i]*z[i]; }
    let num = &num[..n];
    let (mut s0,mut s1) = (z[n-1]-1.,if g < 0. { 0. } else { num.iter().fold(0.,|m: f64,&v| m.dhypot(v))-1. });
    let at = |s: f64| -> (f64,f64) {
        let (mut h,mut dh) = (-1.,0.);
        for i in 0..n { let q = num[i]/(s+r[i]); h += q*q; dh -= 2.*q*q/(s+r[i]); }
        (h,dh)
    };
    let mut s = s0;
    for _ in 0..64 {
        let (h,dh) = at(s);
        // at the root, or a rounding past it
        if h <= 0. { return s }
        if !(dh < 0.) { break }
        let next = s-h/dh;
        if !(next < s1) { break }
        // settled: no step climbs further
        if !(next > s) { return s }
        s = next;
    }
    s0 = s;
    for _ in 0..2200 {
        let s = 0.5*(s0+s1);
        if s == s0 || s == s1 { return s }
        let h = at(s).0;
        if h > 0. { s0 = s } else if h < 0. { s1 = s } else { return s }
    }
    0.5*(s0+s1)
}
