//! The analytic geometry a B-rep face and edge lie on: frames, surfaces with their natural
//! parameterisations and closed-form inverses, and curves. Every surface is parameterised as
//! OCCT (and STEP) parameterise it, so a face written out is the face read in.
use crate::plane_parallel::PlaneParallel;
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::sync::Arc;
pub use super::nurbs::BSpline;
pub use defined::{rigidly,CurveDefinition,Defined,DefinedSurface,Same,SurfaceDefinition};
pub(crate) use defined::newton;

mod defined;
pub(crate) mod proved;
pub(crate) mod told;

pub type V = [f64;3];
pub(crate) type Uv = [f64;2];

const TAU: f64 = std::f64::consts::TAU;
const PI: f64 = std::f64::consts::PI;

/// The working tolerance of a construction `size` across (mm): a part in 10⁹ of it.
pub fn tolerance(size: f64) -> f64 { crate::util::part::PART*size }
/// `tolerance(size)`, never under `floor` (mm).
pub fn tolerance_over(size: f64,floor: f64) -> f64 { tolerance(size).max(floor) }

/// **How near its point a foot found from a start stands to be taken for the nearest, as a part
/// of the surface's own size** (#1002): a patch whose foot is searched for — a face family's wall,
/// a blend, a B-spline sheet and its offset — keeps the foot Newton's method settles on from the
/// last one found where it stands within this of the point, and searches the whole patch
/// otherwise. **Near is a part of what is searched, never of where it stands**: read as a part of
/// the point's distance from the origin (`1 + |p|`), the reach grew with every metre a part stood
/// off — six millimetres for a blade 6.3 m aft, wider than the blade's edge is thick — so a point
/// lying on the patch kept a foot on its rim or its other side, and what was built at the origin
/// was refused a metre from it; and a part a hundredth of a millimetre across at the origin read a
/// thousandth of a millimetre as near, a tenth of itself.
pub(crate) const NEAR: f64 = 1e-3;
/// How near its point a foot refined from a hint stands to be on the patch there
/// (`Surface::inverse_near`: an edge's point on its face), as a part of the patch's own size.
/// (Two points of a patch are one, and a foot nearer than another, by `tolerance` of that size.)
pub(super) const ON_PATCH: f64 = 1e-6;
/// How near a foot stands to be on a sheet with no more of it searched, as a part of its size.
const ON_SHEET: f64 = 1e-10;
/// How near the nearest a sheet's foot is proved to stand (`net_search`, `proved`), as a part of the
/// sheet's size. (A thousandth, `NEAR`, was every warm start's reach and so the proof's: a point
/// lying on a tapered thread's wall 11.6 across was given a foot 0.0115 off it.)
const NEAREST_BY: f64 = 1e-9;

/// The diagonal of a box: the size of what it holds.
pub(crate) fn diagonal(b: Box3) -> f64 { crate::util::space::distance(b.0,b.1) }

/// A B-spline sheet's own size: the diagonal of its poles' box, which holds it — read once for the
/// net and kept in it (`nurbs::NetKept`). A size is a function of the thing: kept or read again,
/// the same.
fn net_size(net: &super::nurbs::Net) -> f64 { *net.kept().size.get(|| diagonal(hull(net.poles.iter().flatten().copied()))) }

/// The size of a curve a surface is swept or turned from, where its foot is refined from a hint
/// (`Curve::refined`): its box over its own span — a spline's domain (its poles' box), the span of
/// a curve read exactly in a frame. Nought for any other, none of whose feet is refined: nothing is
/// near it, and its surface's foot is read whole.
/// A spline's is read once and kept in it (`nurbs::CurveKept`), a curve read exactly in a frame's
/// as it is made and kept in it (its `size`).
fn curve_size(c: &Curve) -> f64 {
    match c {
        Curve::BSpline(b) => *b.kept().size.get(|| diagonal(c.bounds(b.domain()))),
        Curve::Defined(d) => d.size(),
        _ => 0.,
    }
}

/// An axis-aligned box: its least and its greatest corner.
pub type Box3 = (V,V);
/// The box holding nothing, which anything widens.
pub const EMPTY: Box3 = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);

/// The area factor (`Surface::area_factor`) below which a sheet's two rates read as beside its
/// fold, within three degrees of each other: there a point beside the fold stands in the
/// parameters at about the square root of its distance in space, and what is read from inverted
/// points — a way at a node (`boolean`), a face's flux by Green's theorem (`props`) — reads past it.
pub(crate) const NEAR_FOLD: f64 = 0.05;
/// `t` moved by whole periods into `[lo, lo + period)`.
pub fn around(t: f64,lo: f64,period: f64) -> f64 { lo+(t-lo).rem_euclid(period) }
/// `b` widened to hold `p`.
pub fn include(b: &mut Box3,p: V) { for k in 0..3 { b.0[k] = b.0[k].min(p[k]); b.1[k] = b.1[k].max(p[k]); } }
/// `b` widened to hold `other` (unchanged by `EMPTY`).
pub(crate) fn widen(b: &mut Box3,other: Box3) { for k in 0..3 { b.0[k] = b.0[k].min(other.0[k]); b.1[k] = b.1[k].max(other.1[k]); } }
/// The box `a` and `b` share (empty, its low past its high, where they do not meet).
pub(crate) fn common(a: Box3,b: Box3) -> Box3 { (std::array::from_fn(|k| a.0[k].max(b.0[k])),std::array::from_fn(|k| a.1[k].min(b.1[k]))) }
pub(super) fn hull(pts: impl IntoIterator<Item=V>) -> Box3 { let mut b = EMPTY; for p in pts { include(&mut b,p); } b }

/// How far `p` stands from the line through `o` along the unit `z`.
pub(crate) fn off_axis(p: V,o: V,z: V) -> f64 { let q = sub(p,o); norm(sub(q,scale(z,dot(q,z)))) }

/// **Whether a frame's axis is the line through `o` along the unit `z`**: its `z` along it, and its
/// origin within `tol` of it — a cylinder or a cone about the line, a circle round it.
pub(crate) fn about_axis(f: &Frame,o: V,z: V,tol: f64) -> bool { norm(cross(f.z,z)) <= 1e-12 && off_axis(f.o,o,z) <= tol }

/// **The span of a prism through everything** (#737, #746): over each use, the section through `o`
/// square to `n` where that use puts it and the box `b` about its body's material, the ordinates
/// along `n` (in lengths of `n`) reaching across the box, each end padded past it by `4e-5` of its
/// diagonal; the hull of them all, `None` where every box is empty.  The one reading of the
/// span: the faceted term's, the field's, this kernel's recipe and the native host's.
pub fn through_span(uses: impl IntoIterator<Item=(V,V,Box3)>) -> Option<(f64,f64)> {
    let mut span: Option<(f64,f64)> = None;
    for (o,n,(lo,hi)) in uses {
        if (0..3).any(|k| !(lo[k] <= hi[k])) { continue }
        let (mut a,mut b,mut diagonal) = (0.,0.,0.);
        for k in 0..3 {
            let (p,q) = (n[k]*(lo[k]-o[k]),n[k]*(hi[k]-o[k]));
            a += p.min(q); b += p.max(q);
            diagonal += (hi[k]-lo[k]).dpowi(2);
        }
        let pad = diagonal.sqrt()*4e-5;
        let (a,b) = (a-pad,b+pad);
        span = Some(span.map_or((a,b),|(x,y)| (x.min(a),y.max(b))));
    }
    span
}

/// The box a turn about the axis through `c` along `a`, however far, keeps `b` within: the heights
/// along the axis its corners reach and their greatest distance from it (one linear, the other
/// convex, so both are a corner's), the ring between.
fn swept(c: V,a: V,b: Box3) -> Box3 {
    let a = unit(a);
    let (mut h,mut rho) = ([f64::INFINITY,f64::NEG_INFINITY],0f64);
    for i in 0..8 {
        let d = sub(std::array::from_fn(|k| if (i>>k)&1 == 0 { b.0[k] } else { b.1[k] }),c);
        let along = dot(d,a);
        h = [h[0].min(along),h[1].max(along)];
        rho = rho.max(norm(sub(d,scale(a,along))));
    }
    let across = |k: usize| rho*(1.-a[k]*a[k]).max(0.).sqrt();
    (std::array::from_fn(|k| c[k]+(h[0]*a[k]).min(h[1]*a[k])-across(k)),std::array::from_fn(|k| c[k]+(h[0]*a[k]).max(h[1]*a[k])+across(k)))
}

/// **The box a screw carries `b` within over a stretch of it** (#847): the screw about the line
/// through `c` along `a`, turning `angle` and stepping `advance` along the axis a unit of its
/// parameter, over `[t0, t1]` of that — each turned box the hull of its corners turned, so the box
/// of the corners' arcs holds them all, stepped each way; `swept`'s ring where the stretch turns a
/// revolution or more. What a sheet, a piece of one, or a curve on one reaches.
pub(crate) fn screwed_over(c: V,a: V,angle: f64,advance: f64,[t0,t1]: [f64;2],b: Box3) -> Box3 {
    let k = unit(a);
    let turn = [(angle*t0).min(angle*t1),(angle*t0).max(angle*t1)];
    let arcs = if turn[1]-turn[0] < TAU {
        let mut arcs = EMPTY;
        for i in 0..8 {
            let p: V = std::array::from_fn(|j| if (i>>j)&1 == 0 { b.0[j] } else { b.1[j] });
            let w = sub(p,c);
            let along = scale(k,dot(k,w));
            widen(&mut arcs,conjugate_bounds(add(c,along),sub(w,along),cross(k,w),turn));
        }
        arcs
    } else { swept(c,k,b) };
    let mut out = EMPTY;
    for step in [advance*t0,advance*t1] { widen(&mut out,(add(arcs.0,scale(k,step)),add(arcs.1,scale(k,step)))); }
    out
}

/// Where in `[t0, t1]` `p cos t + q sin t` turns, and whether to its greatest (`φ + 2nπ`, `φ` the
/// angle of `(p, q)`) or its least (`φ + (2n + 1)π`): none where it does not turn at all.
pub(crate) fn turns(p: f64,q: f64,[t0,t1]: [f64;2]) -> impl Iterator<Item=(f64,bool)> {
    let phi = q.datan2(p);
    let first = ((t0-phi)/PI).ceil();
    [first,first+1.].into_iter().filter(move |&m| p.dhypot(q) > 0. && phi+m*PI <= t1).map(move |m| (phi+m*PI,m.rem_euclid(2.) == 0.))
}

/// `o + cos t p + sin t q` over `[t0, t1]` (a conic by two conjugate semi-diameters, a circle's or
/// an ellipse's its axes): its ends, and in each coordinate the turning points between
/// (`o_k ± hypot(p_k, q_k)`), exactly.
pub(crate) fn conjugate_bounds(o: V,p: V,q: V,[t0,t1]: [f64;2]) -> Box3 {
    let at = |t: f64| { let (s,c) = t.dsin_cos(); add(o,add(scale(p,c),scale(q,s))) };
    let mut out = hull([at(t0),at(t1)]);
    for k in 0..3 {
        for (_,top) in turns(p[k],q[k],[t0,t1]) {
            if top { out.1[k] = out.1[k].max(o[k]+p[k].dhypot(q[k])) } else { out.0[k] = out.0[k].min(o[k]-p[k].dhypot(q[k])) }
        }
    }
    out
}

/// The box about a box's image under `a`: its corners' images boxed.
pub(crate) fn boxed(a: &super::affine::Affine,(lo,hi): Box3) -> Box3 {
    if !lo[0].is_finite() { return (lo,hi) }
    hull((0..8).map(|i| a.point(std::array::from_fn(|k| if (i>>k)&1 == 0 { lo[k] } else { hi[k] }))))
}

/// A right-handed orthonormal frame: an origin and three axes.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Frame { pub o: V,pub x: V,pub y: V,pub z: V }

impl Frame {
    /// The world's own axes.
    pub const WORLD: Frame = Frame {o:[0.;3],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,1.]};
    /// The frame at `o` whose `z` is along `z` and whose `x` is `x` made square to it.
    pub fn new(o: V,z: V,x: V) -> Frame {
        let z = unit(z);
        let x = unit(sub(x,scale(z,dot(x,z))));
        Frame {o,x,y:cross(z,x),z}
    }
    /// A frame about `z` with some `x` square to it.
    pub fn about(o: V,z: V) -> Frame {
        let z = unit(z);
        let seed = if z[0].abs() < 0.9 { [1.,0.,0.] } else { [0.,1.,0.] };
        Frame::new(o,z,seed)
    }
    /// The point with local coordinates `l`.
    pub fn at(&self,l: V) -> V {
        [0,1,2].map(|k| self.o[k]+l[0]*self.x[k]+l[1]*self.y[k]+l[2]*self.z[k])
    }
    /// A direction with local components `l`.
    pub fn dir(&self,l: V) -> V { [0,1,2].map(|k| l[0]*self.x[k]+l[1]*self.y[k]+l[2]*self.z[k]) }
    /// The local components of a direction.
    pub fn dir_local(&self,d: V) -> V { [dot(d,self.x),dot(d,self.y),dot(d,self.z)] }
    /// The local coordinates of `p`.
    pub fn local(&self,p: V) -> V { let d = sub(p,self.o); [dot(d,self.x),dot(d,self.y),dot(d,self.z)] }
    /// The motion carrying local coordinates to where they stand (`at`).
    pub fn placing(&self) -> Rigid { Rigid {r:[0,1,2].map(|k| [self.x[k],self.y[k],self.z[k]]),t:self.o} }
    /// The motion carrying a point to its local coordinates (`local`).
    pub fn unplacing(&self) -> Rigid { Rigid {r:[self.x,self.y,self.z],t:[self.x,self.y,self.z].map(|a| -dot(a,self.o))} }
    pub fn moved(&self,m: &Rigid) -> Frame {
        Frame {o:m.point(self.o),x:m.vector(self.x),y:m.vector(self.y),z:m.vector(self.z)}
    }
    /// Whether its axes are right-handed, `y` on the turn from `z` to `x`.
    pub(crate) fn right(&self) -> bool { dot(cross(self.z,self.x),self.y) > 0. }
    /// **Its axes made right-handed again** (#578), as a surface placed on them reads them: one
    /// read by its `x` and `y` (a plane, a circle) keeps those and takes `z = x × y`; one turned
    /// about its `z` (a surface of revolution) keeps its axis and `x` and takes `y = z × x`,
    /// which runs its turn the other way — whether it did is returned beside the frame.  What a
    /// native kernel's left-handed placement is read as (`brep::json`) and a reflected B-rep is
    /// placed by (`Brep::reflected`).
    pub(crate) fn rehanded(self,about_z: bool) -> (Frame,bool) {
        match (self.right(),about_z) {
            (true,_) => (self,false),
            (false,false) => (Frame {z:cross(self.x,self.y),..self},false),
            (false,true) => (Frame {y:cross(self.z,self.x),..self},true),
        }
    }
}

/// A rigid motion: `p ↦ R p + t`, R row-major.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Rigid { pub r: [[f64;3];3],pub t: V }

impl Rigid {
    pub fn identity() -> Rigid { Rigid {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],t:[0.;3]} }
    /// From a row-major 3×4 matrix (the CAD recipe's placement).
    pub fn from_rows(m: &[f64]) -> Rigid {
        Rigid {r:[[m[0],m[1],m[2]],[m[4],m[5],m[6]],[m[8],m[9],m[10]]],t:[m[3],m[7],m[11]]}
    }
    /// The turn by `angle` about the line through `o` along the unit `a`.
    pub fn turn(o: V,a: V,angle: f64) -> Rigid {
        let a = unit(a);
        let (s,c) = angle.dsin_cos();
        let t = 1.-c;
        let [x,y,z] = a;
        let r = [[c+x*x*t,x*y*t-z*s,x*z*t+y*s],[y*x*t+z*s,c+y*y*t,y*z*t-x*s],[z*x*t-y*s,z*y*t+x*s,c+z*z*t]];
        let ro = [dot(r[0],o),dot(r[1],o),dot(r[2],o)];
        Rigid {r,t:sub(o,ro)}
    }
    pub fn vector(&self,v: V) -> V { [dot(self.r[0],v),dot(self.r[1],v),dot(self.r[2],v)] }
    pub fn point(&self,p: V) -> V { add(self.vector(p),self.t) }
    /// Whether it reflects: an improper motion, which turns a right-handed frame left-handed and
    /// moves a B-rep by `Brep::reflected`.
    pub fn reflects(&self) -> bool { dot(self.r[0],cross(self.r[1],self.r[2])) < 0. }
    /// The motion undone.
    pub fn inverse(&self) -> Rigid {
        let r: [[f64;3];3] = std::array::from_fn(|i| std::array::from_fn(|j| self.r[j][i]));
        Rigid {r,t:scale([dot(r[0],self.t),dot(r[1],self.t),dot(r[2],self.t)],-1.)}
    }
    /// First `self`, then `next`.
    pub fn then(&self,next: &Rigid) -> Rigid {
        let r = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| next.r[i][k]*self.r[k][j]).sum()));
        Rigid {r,t:next.point(self.t)}
    }
}

/// A surface and its natural parameterisation `S(u, v)`, with normal `S_u × S_v`.
#[derive(Clone,Debug,PartialEq)]
pub enum Surface {
    /// `o + u x + v y`.
    Plane(Frame),
    /// `o + r (cos u x + sin u y) + v z`.
    Cylinder(Frame,f64),
    /// `o + (r + v sin α)(cos u x + sin u y) + v cos α z`: `r` the radius at `o`, `α` the
    /// half-angle, `v` along the generator; the apex at `v = −r / sin α`. `r` is less than nothing
    /// where `o` lies past the apex, as on a cone moved inward along its normal
    /// (`Surface::normal_moved`), a face on it on the nappe its parameters reach.
    Cone(Frame,f64,f64),
    /// `o + r cos v (cos u x + sin u y) + r sin v z`, `v ∈ [−π/2, π/2]`.
    Sphere(Frame,f64),
    /// `o + (R + r cos v)(cos u x + sin u y) + r sin v z`.
    Torus(Frame,f64,f64),
    /// `C(u) + v z`: a curve lying in the plane through `o` square to `z`, swept along `z`.
    Extrusion(Frame,Arc<Curve>),
    /// `C(v)` turned by `u` about the axis through `o` along `z`: the curve lies in the half-plane
    /// of `x` (`y = 0`, `x ≥ 0` in the frame).
    Revolution(Frame,Arc<Curve>),
    /// A tensor B-spline over its knots' domain (a generating sheet as the native kernel fits it);
    /// its frame is the page's, carrying nothing.
    BSpline(Frame,Arc<super::nurbs::Net>),
    /// The image of a surface under an affine map, `A(S(u, v))` over the preimage's own parameters
    /// (`affine::Mapped`): an ellipsoid a sphere's, an elliptic cylinder a cylinder's, and any
    /// other kind's under a map that does not carry it to its own (`Surface::mapped`).
    Affine(Arc<super::affine::Mapped>),
    /// The surface standing `d` off a B-spline sheet along its unit normal, `S(u, v) + d N(u, v)`
    /// over the sheet's parameters: the level `d` of the sheet's signed distance (`implicit`), exact
    /// wherever a point's foot on it is one, nearer than where its normals focus; its frame the
    /// sheet's. What a ball's centre runs on, a sheet's offset having no closed form
    /// (`Surface::parallel`), and what a sheet's face moved along its normal lies on (a sheet
    /// thickened, `offset::carried_sweep`; a file's `OFFSET_SURFACE`). It is read on the sheet's continuation past its
    /// domain (its end spans carried on, `Net::d2_continued`), so the ball rolls on past a face's
    /// edge as smoothly as it rolls within it.
    Offset(Frame,Arc<super::nurbs::Net>,f64),
    /// **The pipe of radius `r` about a plane curve** (#1076): `C(u) + r (cos v n(u) + sin v z)`,
    /// `C` lying in the plane through `o` square to `z` and `n = C' / |C'| × z` its normal in that
    /// plane (outward where `C` runs counter-clockwise about `z`) — the plane's normal and its cross
    /// with the tangent, the frame along a plane curve that does not turn about it. What a ball of
    /// radius `r` sweeps with its centre on `C`: about a circle the torus over the same parameters
    /// (`Surface::tube` makes it one), about an ellipse the corner where a drafted boss's rounded
    /// upright meets its rounded foot (`rounds::rounded`). Regular where `r` is less than `C`'s
    /// least radius of curvature.
    Tube(Frame,Arc<Curve>,f64),
    /// A surface defined by the feature that makes it (#1083, `SurfaceDefinition`) — a swept
    /// section's face between an edge and its image (`blend::Blend`), its frame the section's; a
    /// face family's wall (`family::Sheet`), its frame the start section's — read through what the
    /// definition answers, never by its type.
    Defined(Frame,DefinedSurface),
}

/// What carries a blended section as `v` runs from 0 to 1: a step along a line (a drafted prism's),
/// or a screw — a turn by `angle` about the axis through `center` along the unit `axis` and a step
/// of `advance` along it (#238: a ball's normal disc carried along a helix).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Carry { Line { delta: V },Screw { center: V,axis: V,angle: f64,advance: f64 } }

impl Carry {
    /// `p` turned by `angle` about the unit `axis` through the origin, by Rodrigues' formula: the
    /// same turn as `Rigid::turn`'s matrix, but not its bits, so the two stay apart.
    pub(crate) fn turn(axis: V,angle: f64,p: V) -> V {
        let (s,c) = angle.dsin_cos();
        add(add(scale(p,c),scale(cross(axis,p),s)),scale(axis,dot(axis,p)*(1.-c)))
    }
    /// `p` carried to `v`.
    pub fn at(&self,p: V,v: f64) -> V {
        match *self {
            Carry::Line {delta} => add(p,scale(delta,v)),
            Carry::Screw {center,axis,angle,advance} =>
                add(add(center,Carry::turn(axis,angle*v,sub(p,center))),scale(axis,advance*v)),
        }
    }
    /// `p` carried to the jet `v`, each coordinate with its jet: `at`, written once over `Num` so it
    /// is read in floats or in outward-rounded intervals alike (#814).
    pub(crate) fn jet<T: crate::util::interval::Num>(&self,p: V,v: crate::util::interval::Jet<T>) -> [crate::util::interval::Jet<T>;3] {
        use crate::util::interval::Jet;
        match *self {
            Carry::Line {delta} => std::array::from_fn(|i| Jet::of(p[i])+v.times(delta[i])),
            Carry::Screw {center,axis,angle,advance} => {
                let w = sub(p,center);
                let (kw,along) = (cross(axis,w),dot(axis,w));
                let (s,c) = v.times(angle).sin_cos();
                std::array::from_fn(|i| Jet::of(center[i]+axis[i]*along)+c.times(w[i]-axis[i]*along)+s.times(kw[i])+v.times(axis[i]*advance))
            }
        }
    }
    /// A direction carried to `v` (turned, never moved).
    pub(crate) fn dir(&self,d: V,v: f64) -> V {
        match *self {
            Carry::Line {..} => d,
            Carry::Screw {axis,angle,..} => Carry::turn(axis,angle*v,d),
        }
    }
    /// `d/dv` of `at(p, v)` for a fixed `p`, at the carried point `q = at(p, v)`.
    pub(crate) fn rate(&self,q: V) -> V {
        match *self {
            Carry::Line {delta} => delta,
            Carry::Screw {center,axis,angle,advance} => add(scale(cross(axis,sub(q,center)),angle),scale(axis,advance)),
        }
    }
    /// The carry of what `m` moves: by a reflection too, which turns a screw the other way about its
    /// axis's image and carries it along that alike.
    pub(crate) fn moved(&self,m: &Rigid) -> Carry {
        match *self {
            Carry::Line {delta} => Carry::Line {delta:m.vector(delta)},
            Carry::Screw {center,axis,angle,advance} => Carry::Screw {center:m.point(center),axis:m.vector(axis),
                angle:if m.reflects() { -angle } else { angle },advance},
        }
    }
}

/// `b.nearest(p)`, held in the curve for the next to ask of the same point (`nurbs::CurveKept`): a
/// trace asks a swept surface its distance and then its gradient at one point, both through the
/// foot, and a march asks again where it landed. The answer found once, as it would be found again.
fn nearest_held(b: &Arc<BSpline>,p: V) -> f64 {
    b.kept().feet.get(p.map(f64::to_bits),|| {
        let t = BSpline::nearest_indexed(b,p);
        let d = distance(b.point(t),p);
        let parts = b.kept().parts.get(|| SplineParts::of(b));
        crate::nearest::nearest(&Spans(b,parts),p,([t],d),&parts.tiles,parts.size).at[0]
    })
}

/// Whether `b` passes within `reach` of `p` (`Curve::passes`).
fn spline_passes(b: &BSpline,p: V,reach: f64) -> Option<bool> {
    let parts = b.kept().parts.get(|| SplineParts::of(b));
    let t = b.domain()[0];
    crate::nearest::passes(&Spans(b,parts),p,reach,([t],distance(b.point(t),p)),&parts.tiles,parts.size)
}

/// **A spline's spans as a search of its nearest point reads them** (`nearest_held`, #699), kept in it:
/// each boxed by its poles, through a tree where it has many, and what each has been read to enclose.
pub(crate) struct SplineParts {
    boxes: Vec<crate::util::bvh::Bounds<3>>,tree: Option<crate::util::bvh::Bvh<3>>,over: Vec<[f64;2]>,
    slots: Vec<crate::util::kept::Kept<Box<crate::nearest::Part<1>>>>,tiles: crate::nearest::Tiles<1>,size: f64,
}

/// The fewest spans found through a tree.
const TREED: usize = 32;

impl std::fmt::Debug for SplineParts {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { write!(f,"{} spans",self.over.len()) }
}

impl SplineParts {
    fn of(b: &BSpline) -> SplineParts {
        let (over,boxes): (Vec<_>,Vec<_>) = b.spans_boxed().into_iter().unzip();
        let (lo,hi) = boxes.iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(l,h),x: &crate::util::bvh::Bounds<3>|
            (std::array::from_fn(|k| f64::min(l[k],x.lo[k])),std::array::from_fn(|k| f64::max(h[k],x.hi[k]))));
        SplineParts {tree:(over.len() >= TREED).then(|| crate::util::bvh::Bvh::new(boxes.iter().copied())),slots:over.iter().map(|_| Default::default()).collect(),
            tiles:crate::nearest::Tiles::alone(over.iter().map(|&t| [t]).collect()),size:distance(lo,hi),boxes,over}
    }
}

/// A spline over its spans, as `nearest` reads it.
struct Spans<'a>(&'a BSpline,&'a SplineParts);

impl crate::nearest::Shape<1> for Spans<'_> {
    fn at(&self,[t]: [f64;1]) -> (V,[V;1]) { let (x,d) = self.0.d1(t); (x,[d]) }
    fn second(&self,[t]: [f64;1]) -> [[V;1];1] { [[self.0.d2(t).2]] }
    fn over(&self,t: [[f64;2];1]) -> crate::enclose::Patch<1> { crate::enclose::Enclosed::enclose(self.0,t) }
    fn bent(&self,[t]: [[f64;2];1]) -> Option<[[crate::enclose::I3;1];1]> {
        let e = crate::enclose::Enclosed::enclose(self.0,[t]);
        Some([[self.0.acceleration(t,e.at,e.d[0])?]])
    }
    fn near<'s>(&'s self,p: V,need: f64) -> Option<Vec<crate::nearest::Named<'s,1>>> {
        let mut out = Vec::new();
        self.all_near(p,need,&mut |n| { out.push(n); true });
        out.sort_by(|a,b| b.gap.total_cmp(&a.gap).then(b.of.cmp(&a.of)));
        Some(out)
    }
    fn all_near<'s>(&'s self,p: V,need: f64,f: &mut dyn FnMut(crate::nearest::Named<'s,1>) -> bool) -> Option<bool> {
        let parts = self.1;
        let gap = |x: crate::util::bvh::Bounds<3>| norm(std::array::from_fn(|k| (x.lo[k]-p[k]).max(p[k]-x.hi[k]).max(0.)))*(1.-1e-12);
        let all = std::cell::Cell::new(true);
        let mut name = |i: usize| {
            if !all.get() { return }
            let gap = gap(parts.boxes[i]);
            if gap < need && !f(crate::nearest::Named {slot:Some(&parts.slots[i]),of:i,over:[parts.over[i]],gap}) { all.set(false) }
        };
        match &parts.tree {
            Some(tree) => tree.query_nearest(gap,|| if all.get() { need } else { -1. },name),
            None => (0..parts.over.len()).for_each(&mut name),
        }
        Some(all.get())
    }
}



/// A patch's side of `p`: the distance along the normal at its nearest point `uv` in its domain — or,
/// where the normal is not defined there (a tangent vanishing), the normal a step toward the
/// domain's middle, and failing that the direction to the point itself. **At a crease the distance
/// is the point's from the crease** (benchy's well wall, whose knot of multiplicity three is
/// followed by a pole row given twice: the sheet only G0 there, its normals 0.7° apart): a foot
/// `uv` strictly inside the domain with the point standing off its normal there is a foot on a
/// crease, where the point is in the fan between the two sides' normals, and the distance along
/// either side's normal is the point's distance only on that side's half-plane — which one
/// Newton's method stopped on is its start's, so a warm start read a centre on the offset as
/// 8.4e-5 off it. The distance to the crease itself, signed by the side the point is on, is the
/// point's on both. **A foot within a search's step of the domain's edge is on the edge** (`BESIDE`
/// of its width, the nearest a step beside it reads the sheet): a point past the edge reads its
/// distance along the normal there, the sheet's extension's. Read as a crease's, a foot Newton's
/// method held 1e-14 inside the edge of a round's canal gave a point a step past the edge its
/// distance to the foot, and a march off the canal projected back onto its start and took the
/// same point twice more (benchy's rim round, its cap's curve fitted through them 4e-5 off).
fn patch_side(p: V,uv: Uv,domain: [[f64;2];2],d1: &dyn Fn(Uv) -> (V,V,V)) -> (f64,V) { patch_side_at(p,uv,d1(uv),domain,d1) }

/// `patch_side`, the patch's point and rates at the foot (`at`) read already.
pub(super) fn patch_side_at(p: V,uv: Uv,at: (V,V,V),[[u0,u1],[v0,v1]]: [[f64;2];2],d1: &dyn Fn(Uv) -> (V,V,V)) -> (f64,V) {
    let x = at.0;
    let middle = [(u0+u1)/2.,(v0+v1)/2.];
    // (a rate's rounding where it comes to nothing is no normal: as `offset_d1` reads it)
    let normal = |(_,su,sv): (V,V,V)| {
        let (n,reach) = (cross(su,sv),norm(su)+norm(sv));
        if norm(n) > 1e-12*reach*reach { crate::util::space::normalised(n) } else { None }
    };
    let inward = [uv[0]+(middle[0]-uv[0])*1e-6,uv[1]+(middle[1]-uv[1])*1e-6];
    let d = sub(p,x);
    let n = normal(at).or_else(|| normal(d1(inward))).unwrap_or_else(|| crate::util::space::normalised(d).unwrap_or([0.,0.,1.]));
    let (along,off) = (dot(d,n),norm(d));
    let inside = |x: f64,a: f64,b: f64| { let edge = BESIDE*(b-a).abs(); x > a.min(b)+edge && x < a.max(b)-edge };
    let within = inside(uv[0],u0,u1) && inside(uv[1],v0,v1);
    if within && off > 1e-9*(1.+norm(p)) && along*along < (1.-1e-12)*off*off {
        let sign = if along < 0. { -1. } else { 1. };
        return (sign*off,scale(d,sign/off))
    }
    (along,n)
}

/// The squared distance from `p`'s model at a sheet's point `x` (`e = x − p`, the partials `d`):
/// its Hessian where that is positive definite (a point well off a curved sheet, where
/// Gauss–Newton's first-order model crawls), its Gauss–Newton part elsewhere, as `[a11, a12, a22]`,
/// and its gradient `[b1, b2]`.
fn foot_model(e: V,[xu,xv,xuu,xuv,xvv]: [V;5]) -> ([f64;3],[f64;2]) {
    let (g11,g12,g22) = (dot(xu,xu),dot(xu,xv),dot(xv,xv));
    let (h11,h12,h22) = (g11+dot(e,xuu),g12+dot(e,xuv),g22+dot(e,xvv));
    let a = if h11 > 0. && h22 > 0. && h11*h22-h12*h12 > 0. { [h11,h12,h22] } else { [g11,g12,g22] };
    (a,[dot(xu,e),dot(xv,e)])
}

/// **A point's foot on a sheet's continuation** (`Net::d2_continued`), by Newton's method on the
/// squared distance from `uv` (`foot_model`) with no domain to hold it to: within the domain the
/// foot `net_newton` finds, past it the foot on the end spans carried on, so the distance to the
/// sheet runs on past its edge as smoothly as the sheet does, where the tangent extension `side`
/// reads turns its curvature off at the edge. `None` where it does not settle — its steps run out at
/// no foot, the gap more than a millionth of a radian (`net_newton`'s) off the normal — or settles
/// farther past the domain than the domain is wide — save along a way the sheet is one straight span
/// (`straight`), whose continuation is the line it lies on, exactly, however far it runs. **On a
/// sheet closed along `u` (`Net::closes_u`) no foot is past it that way**: each step is taken round
/// by the domain's width, so a foot near the closing line is read on the sheet beyond it — a warm
/// start carried once round the sheet is not carried off it onto its end spans' polynomials.
fn continued_foot(n: &super::nurbs::Net,p: V,uv: Uv) -> Option<Uv> { continued_jet(n,p,uv).map(|f| f.0) }

/// `continued_foot`, with the continuation read there (`Net::d2_continued`), as its last step read
/// it.
fn continued_jet(n: &super::nurbs::Net,p: V,mut uv: Uv) -> Option<(Uv,[V;6])> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let size = (u1-u0).abs().max((v1-v0).abs());
    let on = 1e-12*(1.+dot(p,p).sqrt());
    let closed = n.closes_u();
    let round = |u: f64| if closed && u.is_finite() && !(u >= u0 && u <= u1) { around(u,u0,u1-u0) } else { u };
    uv[0] = round(uv[0]);
    // settled, or standing still: else, within the sheet's own domain, at a knot where its rate
    // comes to nothing (a row of poles given twice), stepped across to the side where the sheet
    // comes nearer, as `net_newton` does (#1161: the offsets of benchy's well's walls, each run on
    // from its last row again, held a ball's centre's foot at that row, and their meeting traced
    // back on itself there)
    let within = |uv: Uv| uv[0] >= u0 && uv[0] <= u1 && uv[1] >= v0 && uv[1] <= v1;
    let beside = |uv: Uv| if within(uv) { nearer_beside(n,p,uv) } else { None };
    let (mut read,mut settled) = (None,false);
    for _ in 0..40 {
        let jet = n.d2_continued(uv[0],uv[1]);
        read = Some((uv,jet));
        let [x,xu,xv,xuu,xuv,xvv] = jet;
        let e = sub(x,p);
        let gap = dot(e,e).sqrt();
        let square = |d: V| dot(e,d).abs() <= 1e-12*gap*dot(d,d).sqrt();
        if gap <= on { settled = true; break }
        // (on a crease, no foot where the other side comes nearer; a parameter there neither side of
        // which comes nearer held, the other found alone; from a crease to the side that comes
        // nearer; a step stopped on the first crease it would cross: `crease_ways`)
        let ways = crease_ways(n,uv,e);
        let leaves = ways.iter().any(|w| matches!(w,Some(Way::Toward(_))));
        if square(xu) && square(xv) && !leaves { match beside(uv) { Some(w) => { uv = w; continue } None => { settled = true; break } } }
        let held = ways.map(|w| w == Some(Way::Held));
        if held == [true,true] { settled = true; break }
        let (a,b) = foot_model(e,[xu,xv,xuu,xuv,xvv]);
        let step = held_step(a,b,held);
        let to = crease_step(n,uv,ways,step.map(|s| [uv[0]-s[0],uv[1]-s[1]]))?;
        let step = [uv[0]-to[0],uv[1]-to[1]];
        uv = [round(to[0]),to[1]];
        if step[0].abs().max(step[1].abs()) <= 1e-15*(1.+size) { match beside(uv) { Some(w) => uv = w,None => { settled = true; break } } }
    }
    // (its steps run out: a foot still where they went back and forth over it by a rounding, and none
    // where they went round)
    if !settled {
        let [x,xu,xv,..] = n.d2_continued(uv[0],uv[1]);
        let e = sub(x,p);
        if [xu,xv].iter().any(|&d| dot(e,d).abs() > 1e-6*norm(e)*norm(d)) { return None }
    }
    let past = |k: usize,[lo,hi]: [f64;2]| if straight(n,k) { 0. } else { (lo-uv[k]).max(uv[k]-hi) };
    let past = past(0,[u0,u1]).max(past(1,[v0,v1]));
    (uv[0].is_finite() && uv[1].is_finite() && past <= size).then(|| match read {
        Some((at,jet)) if at == uv => (uv,jet),
        _ => (uv,n.d2_continued(uv[0],uv[1])),
    })
}

/// Whether the net is one straight span along its `k`th parameter (0 `u`, 1 `v`): of degree 1, two
/// poles that way, each pair weighed alike — a curve swept along a line — so that its continuation
/// that way is the line through each pair, at the speed it has within.
fn straight(n: &super::nurbs::Net,k: usize) -> bool {
    let (d,count) = if k == 0 { (n.du,n.poles.len()) } else { (n.dv,n.poles[0].len()) };
    let alike = |w: &Vec<Vec<f64>>| if k == 0 { w[0] == w[1] } else { w.iter().all(|r| r[0] == r[1]) };
    d == 1 && count == 2 && n.weights.as_ref().is_none_or(alike)
}

/// A point's foot on a sheet's continuation (`continued_foot`) where it stands `d` off it (an
/// offset's points; 0 for the sheet's own): from the last foot this thread found on the sheet where
/// that settles `d` off **on the side `d` is** (along the normal `S_u × S_v`, as `offset_d1` lays
/// the offset), within a thousandth of the sheet's size (`NEAR`) — a point on an offset stands too
/// far off for `net_inverse`'s warm start, which then searched the whole sheet at every reading —
/// else from its foot on the sheet itself, searched cold where that foot too stands `d` off on the
/// other side; that foot where the continuation's does not settle. (A foot `d` off on the other
/// side, the warm starts kept it within `NEAR` of the nearest: a point on the offset beside a
/// second layer of the sheet a hair farther, the point on that layer's other side, read `2d` off
/// its own offset. #3DBenchy's well walls' offsets, each wall run on past the stem round under
/// the other, were read 1.2 off on their own meeting from a foot along the run-on, and the march
/// of their meeting stepped onto a second branch, #1161.)
fn offset_foot(n: &std::sync::Arc<super::nurbs::Net>,p: V,d: f64) -> Uv { offset_jet(n,p,d).0 }

/// **The foot of a point of the offset by `d` of a sheet, searched cold**: the sheet's nearest where
/// that stands `d` off on the side `d` is; else — the offset folded over itself there, the nearest foot
/// another layer's — the first such foot led to from `FEET_ACROSS²` places over the domain, those whose
/// offset's point is nearest tried first. None where none leads to one.
fn offset_search(n: &std::sync::Arc<super::nurbs::Net>,p: V,d: f64) -> Option<Uv> {
    let near = 1e-6*(1.+norm(p));
    let stands = |uv: Uv| crate::util::space::distance(offset_d1(n,d,uv).0,p) <= near;
    if let Some(uv) = continued_foot(n,p,net_search(n,p,false)).filter(|&uv| stands(uv)) { return Some(uv) }
    let dom = n.domain();
    let place = |k: usize,i: usize| dom[k][0]+(dom[k][1]-dom[k][0])*i as f64/(FEET_ACROSS-1) as f64;
    let mut starts: Vec<(f64,Uv)> = (0..FEET_ACROSS*FEET_ACROSS).map(|i| [place(0,i/FEET_ACROSS),place(1,i%FEET_ACROSS)])
        .map(|uv| (crate::util::space::distance(offset_d1(n,d,uv).0,p),uv)).collect();
    starts.sort_by(|a,b| a.0.total_cmp(&b.0));
    starts.into_iter().take(FEET_ACROSS).find_map(|(_,uv)| continued_foot(n,p,uv).filter(|&uv| stands(uv)))
}
/// How many places across a sheet a foot of its offset's is sought from (`offset_search`).
const FEET_ACROSS: usize = 17;

/// How far `p` stands from the offset by `d` of a sheet on its continuation, from the sheet's foot
/// and jet there (`offset_jet`), and the way it grows: the sheet's normal there.
fn offset_side(n: &super::nurbs::Net,p: V,d: f64,(uv,[x,xu,xv,..]): (Uv,[V;6])) -> (f64,V) {
    let (x,g) = patch_side_at(p,uv,(x,xu,xv),n.domain(),&|[u,v]| { let [x,xu,xv,..] = n.d2_continued(u,v); (x,xu,xv) });
    (x-d,g)
}

/// `offset_foot`, with the sheet's continuation read there.
fn offset_jet(n: &std::sync::Arc<super::nurbs::Net>,p: V,d: f64) -> (Uv,[V;6]) {
    use crate::util::warm::{get,put,Kind};
    let key = crate::util::warm::key(&n.kept().own);
    let near = NEAR*net_size(n);
    // (how far `p` stands off the sheet at a foot, and along its normal there)
    let off = |&(_,[x,xu,xv,..]): &(Uv,[V;6])|
        (crate::util::space::distance(x,p),crate::util::space::normalised(cross(xu,xv)).map(|m| dot(sub(p,x),m)));
    let stands = |f: &(Uv,[V;6])| { let (l,a) = off(f); (l-d.abs()).abs() <= near && a.is_some_and(|a| (a-d).abs() <= near) };
    let beyond = |f: &(Uv,[V;6])| d != 0. && off(f).1.is_some_and(|a| (a+d).abs() <= near);
    let on = |uv: Uv| continued_jet(n,p,uv).unwrap_or_else(|| (uv,n.d2_continued(uv[0],uv[1])));
    let warm = get(Kind::Net,key).and_then(|s| continued_jet(n,p,s)).filter(stands);
    let led = warm.is_some();
    let found = warm.unwrap_or_else(|| {
        let f = on(net_inverse(n,p));
        if beyond(&f) { on(net_search(n,p,false)) } else { f }
    });
    // **a foot on the sheet itself before one on its continuation, and one by its edge before one
    // farther on**: a rational sheet's end spans carried on are whole conics, which come round again
    // to the points the sheet holds, their normals turned over past a pole, and a warm start past it
    // settles there (an ellipsoid cut aslant, thickened: a corner moved to the wrong side). **Only
    // where the two are one point**: a round carried on past its end may cross the sheet elsewhere,
    // whose foot there is as near and another place (3DBenchy's hull, its well's foot rounded 1.3)
    let past = |uv: Uv| (0..2).any(|k| { let [a,z] = n.domain()[k]; let edge = BESIDE*(z-a); uv[k] < a-edge || uv[k] > z+edge });
    let hair = 1e-9*(1.+norm(p));
    // (the sheet holds that point only where a span's box does: most feet far past the edge, whose
    // whole sheet was searched to say it does not)
    let holds = |x: V| {
        let (index,r,mut any) = (crate::nurbs::net_index(n),1.001e3*hair,false);
        index.tree.query(|b| (0..3).all(|k| b.lo[k]-r <= x[k] && x[k] <= b.hi[k]+r),|_| any = true);
        any
    };
    let found = if n.weights.is_none() || !past(found.0) || !holds(found.1[0]) { found } else {
        // (the search's foot settled as the rest are, unless that carries it off the sheet)
        let held = net_search(n,p,false);
        let settled = on(held);
        let held = (held,n.d2_continued(held[0],held[1]));
        let least = off(&found).0+hair;
        // (a thousand times the slack the gaps have: two feet settled on one point stand that near)
        let one = |f: &(Uv,[V;6])| crate::util::space::distance(f.1[0],found.1[0]) <= 1e3*hair;
        let as_near = |f: &(Uv,[V;6])| off(f).0 <= least && one(f) && (d == 0. || stands(f));
        let own = |f: &(Uv,[V;6])| !past(f.0) && as_near(f);
        if own(&settled) { settled } else if own(&held) { held } else if as_near(&settled) { settled } else { found }
    };
    // **a point on the offset of a part of the sheet that is not its nearest has its foot there**
    // (`proved::standing`): where the foot in hand, the last one's or the sheet's own, does not stand
    // `d` off to a billionth of the size, a place that stands nearer it, to `near`, is the foot. Where
    // the last one's leads there, only a place the point is on the offset of: a march's next point is
    // off the offset it follows till it is settled, and is not another part's for standing nearer that
    // one's by a hair (brep-bench's 3DBenchy, its hull's rounds led onto another part)
    let slack = NEAREST_BY*net_size(n);
    let short = off(&found).1.map_or(near,|a| (a-d).abs().min(near));
    // (and what stands nowhere is told at once by the ball proved for a point beside it)
    let nowhere = || led && proved::stands_nowhere(n,p,d,found.0,slack,net_size(n));
    let better = if d == 0. || short <= slack || nowhere() { None }
        else { proved::standing(n,p,d,found.0,if led { slack } else { short-slack },slack) };
    let foot = better.map_or(found,|(_,uv)| (uv,n.d2_continued(uv[0],uv[1])));
    // (a start for the next search, and no answer to one of the sheet's own: the foot of no point)
    put(Kind::Net,key,foot.0,[f64::NAN;3]);
    foot
}

/// **A sheet's point and rates to the second order, each held to rounding of its own size**
/// (`Net::d2_continued`): read again about the point (`Net::d2_about`) where a rate is small beside
/// the point's distance from the origin — beside a pole, whose collapsed row of poles left `S_u` a
/// cancellation of sums of the pole's coordinates, off by `1e-15` of them, so that an offset read
/// `1e-12` in parameters from a spheroid's pole stood half a millimetre off its surface and a
/// micrometre off at `1e-10`, and its mesh folded there (brep-bench's
/// `shell/prolate-spheroid-hollowed`). Elsewhere the one read, to the bit.
fn sheet_d2(n: &super::nurbs::Net,[u,v]: Uv) -> [V;6] {
    let d = n.d2_continued(u,v);
    if norm(d[1]).min(norm(d[2])) < 1e-3*(norm(d[0])+norm(d[1])+norm(d[2])) { n.d2_about(u,v,d[0]) } else { d }
}

/// `S + d N`, and its partials by Weingarten's equations, `S_u + d N_u` and `S_v + d N_v`, `N_u` the
/// part of `n_u / |n|` square to `N` (`n = S_u × S_v`, `n_u = S_uu × S_v + S_u × S_uv`), read on the
/// sheet's continuation. Where the normal is not defined, at a pole (`offset_at_pole`), its limit.
fn offset_d1(n: &super::nurbs::Net,d: f64,[u,v]: Uv) -> (V,V,V) {
    let [x,xu,xv,xuu,xuv,xvv] = sheet_d2(n,[u,v]);
    let raw = cross(xu,xv);
    let len = norm(raw);
    let reach = norm(xu)+norm(xv);
    if !(len > 1e-12*reach*reach) { return offset_at_pole(n,d,[u,v],[x,xu,xv,xuv]) }
    let nn = scale(raw,1./len);
    let turn = |nd: V| { let w = scale(nd,1./len); sub(w,scale(nn,dot(nn,w))) };
    let nu = turn(add(cross(xuu,xv),cross(xu,xuv)));
    let nv = turn(add(cross(xuv,xv),cross(xu,xvv)));
    (add(x,scale(nn,d)),add(xu,scale(nu,d)),add(xv,scale(nv,d)))
}

/// **A sheet's offset at a pole** — a row of its net collapsed to a point, where `S_u × S_v` vanishes:
/// `S + d N`, `N` the limit of the normal along the row approaching it. Where `S_u` vanishes along
/// the row `v = v₀`, `S_u ≈ (v − v₀) S_uv` beside it, so the normal there is `S_uv × S_v` turned by
/// the side of the row the sheet lies on (`S_u × S_uv` where `S_v` vanishes along `u = u₀`). A ball's
/// pole has one limit, its axis, and the offset closes on its own pole; a cone's apex has one along
/// each row (the normals about the apex differ), and the offset there is the circle of those —
/// the offset's own row is no pole, as the offset of an apex is not a point. Its partials are
/// the offset's a hair (a hundred-thousandth of the domain) and two hairs inside, carried linearly
/// to the pole (`O(h²)`: the Weingarten partials are not defined there), but along the row where
/// the offset closes on a point, where its rate is nothing. Where the limit is not of
/// the first order either (`S_uv` along the row as well), the sheet's point and partials, as
/// before.
fn offset_at_pole(n: &super::nurbs::Net,d: f64,[u,v]: Uv,[x,xu,xv,xuv]: [V;4]) -> (V,V,V) {
    let [[u0,u1],[v0,v1]] = n.domain();
    // which rate vanishes, the side of the row the sheet lies on (the domain's nearer end), and the
    // normal's limit approaching a point of the row from that side, from its rates and twist
    let along_u = norm(xu) <= norm(xv);
    let s = match along_u { true => if v-v0 <= v1-v { 1. } else { -1. },false => if u-u0 <= u1-u { 1. } else { -1. } };
    let inward = if along_u { [0.,s*(v1-v0)] } else { [s*(u1-u0),0.] };
    let limit = |a: V,b: V,t: V| crate::util::space::normalised(scale(if along_u { cross(t,b) } else { cross(a,t) },s));
    let Some(nn) = limit(xu,xv,xuv) else { return (x,xu,xv) };
    let h = 1e-5;
    let beside = |k: f64| {
        let [_,b,c,dd,e,f] = sheet_d2(n,[u+k*h*inward[0],v+k*h*inward[1]]);
        let raw = cross(b,c);
        let len = norm(raw);
        let reach = norm(b)+norm(c);
        if !(len > 1e-12*reach*reach) { return None }
        let nb = scale(raw,1./len);
        let turn = |nd: V| { let w = scale(nd,1./len); sub(w,scale(nb,dot(nb,w))) };
        let nu = turn(add(cross(dd,c),cross(b,e)));
        let nv = turn(add(cross(e,c),cross(b,f)));
        Some((add(b,scale(nu,d)),add(c,scale(nv,d))))
    };
    let (pu,pv) = match (beside(1.),beside(2.)) {
        (Some((au,av)),Some((bu,bv))) => (sub(scale(au,2.),bu),sub(scale(av,2.),bv)),
        _ => (xu,xv),
    };
    // where the limit is one along the whole row (a ball's pole, not a cone's apex) the offset
    // closes on a point too, and its rate along the row is nothing: exactly, not the carried rates'
    // error (`1e-9` where the other is 5), so that the mesher tells it from a rate by rounding alone
    let one = (0..=4).all(|i| {
        let w = i as f64/4.;
        let [_,a,b,_,t,_] = sheet_d2(n,if along_u { [u0+w*(u1-u0),v] } else { [u,v0+w*(v1-v0)] });
        limit(a,b,t).is_some_and(|m| norm(sub(m,nn)) < 1e-9)
    });
    let (pu,pv) = match (one,along_u) { (false,_) => (pu,pv),(true,true) => ([0.;3],pv),(true,false) => (pu,[0.;3]) };
    (add(x,scale(nn,d)),pu,pv)
}

/// A sheet's net carried by `m`, its poles moved.
fn net_moved(n: &super::nurbs::Net,m: &Rigid) -> super::nurbs::Net {
    (n.clone()).with_poles(n.poles.iter().map(|row| row.iter().map(|&p| m.point(p)).collect()).collect())
}

/// **Where a sheet creases** along its `k`th parameter (0 `u`, 1 `v`), through `uv`: at a knot within
/// the domain of multiplicity at least the degree (`Net::kinks`, kept in the net) whose two sides'
/// rates there turn by more than a millionth of a radian (benchy's well wall, its knot of
/// multiplicity three followed by its pole row given again, the sheet 0.7° creased there) — a knot
/// as smooth as that (a rational circle's quarter knots) is not one, its distance read as any other
/// point's. `creased_at` gives the two sides' rates (`−` first) where the kink `uv[k]` creases.
pub(crate) fn crease_knots(n: &super::nurbs::Net,k: usize) -> &[f64] { n.kept().joints[k].get(|| n.kinks(k)) }
fn creased_at(n: &super::nurbs::Net,k: usize,uv: Uv) -> Option<[V;2]> {
    let d = n.domain();
    // (read on the continuation: a foot's search on an offset's sheet runs past its domain)
    let rate = |s: f64| {
        let mut w = uv;
        w[k] += s*1e-8*(d[k][1]-d[k][0]);
        let [_,xu,xv,..] = n.d2_continued(w[0],w[1]);
        if k == 0 { xu } else { xv }
    };
    let (l,r) = (rate(-1.),rate(1.));
    let turn = norm(cross(l,r))/(norm(l)*norm(r));
    (turn > 1e-6).then_some([l,r])
}

/// The step a foot's search takes off a knot to read the sheet beside it: a ten-millionth of the
/// domain's width (`nearer_beside`, `crease_step`).
const BESIDE: f64 = 1e-7;

/// **A foot's step across a crease stops on it; from one it goes to the side that comes nearer, and
/// where neither does it is held there** (`net_newton`, `continued_foot`): the distance has a corner
/// at a crease, and Newton's method, its model each side's, steps over it to that side's foot past
/// it and back without end — a point in a crease's fan of normals, whose foot is on the crease, was
/// read 2e-4 in parameters past it — and on the crease its model is one side's, whose rate may come
/// to nothing there (a row of poles given again). `crease_ways` reads, for each parameter standing
/// on a crease, the side whose own rate leads nearer `p` (`e` = the sheet's point there less `p`),
/// the steeper where both do, or that neither does (the parameter held). `crease_step` takes the
/// model's step `next` (`None` where it has none) to that side where it does not go there — by
/// `BESIDE` — and stops it at the first crease it would cross.
#[derive(Clone,Copy,PartialEq)]
enum Way { Held,Toward(f64) }
fn crease_ways(n: &super::nurbs::Net,uv: Uv,e: V) -> [Option<Way>;2] {
    std::array::from_fn(|k| {
        let [l,r] = crease_knots(n,k).contains(&uv[k]).then(|| creased_at(n,k,uv))??;
        let slope = |x: V,s: f64| s*dot(x,e)/norm(x);
        let (l,r) = (slope(l,-1.),slope(r,1.));
        Some(if l >= 0. && r >= 0. { Way::Held } else { Way::Toward(if r <= l { 1. } else { -1. }) })
    })
}
fn crease_step(n: &super::nurbs::Net,uv: Uv,ways: [Option<Way>;2],mut next: Option<Uv>) -> Option<Uv> {
    let d = n.domain();
    for (k,way) in ways.into_iter().enumerate() {
        let Some(Way::Toward(s)) = way else { continue };
        let mut m = next.unwrap_or(uv);
        if !((m[k]-uv[k])*s > 0.) { m[k] = uv[k]+s*BESIDE*(d[k][1]-d[k][0]) }
        next = Some(m);
    }
    let mut next = next?;
    for k in 0..2 {
        let (a,b) = (uv[k],next[k]);
        let creases = |c: f64| { let mut w = uv; w[k] = c; creased_at(n,k,w).is_some() };
        // (the kinks in order from `a`, the first that creases)
        let knots = crease_knots(n,k);
        let first = if b > a { knots.iter().copied().filter(|&c| c > a && c < b).find(|&c| creases(c)) }
            else { knots.iter().rev().copied().filter(|&c| c < a && c > b).find(|&c| creases(c)) };
        if let Some(c) = first { next[k] = c }
    }
    Some(next)
}
/// The model's step (`foot_model`'s `[a11, a12, a22]` and `[b1, b2]`) with the parameters `held`
/// kept where they are: the joint step, or the free one's alone; `None` where the model has none.
fn held_step([a11,a12,a22]: [f64;3],[b1,b2]: [f64;2],held: [bool;2]) -> Option<[f64;2]> {
    match held {
        [true,true] => Some([0.,0.]),
        [true,false] => (a22 > 0.).then(|| [0.,b2/a22]),
        [false,true] => (a11 > 0.).then(|| [b1/a11,0.]),
        [false,false] => {
            let det = a11*a22-a12*a12;
            (det.abs() > 0.).then(|| [(a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det])
        }
    }
}

/// Gauss–Newton for the parameters of a B-spline sheet's point nearest `p`, from `uv` and held to
/// the domain: where it reaches a foot — on the sheet, off it along its normal (to a millionth of a
/// radian), or held at the domain's edge with the point beyond it — or `None` where it does not
/// settle.
fn net_newton(n: &super::nurbs::Net,p: V,uv: Uv) -> Option<Uv> { net_foot(n,p,uv).map(|f| f.0) }

/// `net_newton`, with the sheet's jet there (`Net::d2`): each step's point is read with its rates,
/// which the next step begins from, and the foot's are the caller's.
fn net_foot(n: &super::nurbs::Net,p: V,uv: Uv) -> Option<(Uv,[V;6])> { net_foot_by(n,p,uv,&Stood::nowhere()) }

/// **The nearest place a search for a foot stood without settling** (`net_foot_by`): its distance
/// from the point, and its parameters. Where a sheet all but folds at its corner, `S_u` along `S_v`
/// to a millionth, Newton's method comes to the foot and does not settle there: a rounding of the
/// sheet moves its next step by `1e-10` in parameters, and the gap, itself near rounding, turns
/// from square by more than a foot may, until the steps run out.
struct Stood(std::cell::Cell<(f64,Uv)>);

impl Stood {
    fn nowhere() -> Self { Stood(std::cell::Cell::new((f64::INFINITY,[f64::NAN;2]))) }
    fn at(&self,d: f64,uv: Uv) { if d < self.0.get().0 { self.0.set((d,uv)) } }
}

/// `net_foot`, the nearest place it stood kept in `stood` where its steps run out.
fn net_foot_by(n: &super::nurbs::Net,p: V,mut uv: Uv,stood: &Stood) -> Option<(Uv,[V;6])> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let size = 1.+(u1-u0).abs().max((v1-v0).abs());
    let on = 1e-12*(1.+dot(p,p).sqrt());
    uv = [uv[0].clamp(u0,u1),uv[1].clamp(v0,v1)];
    let mut jet = n.d2(uv[0],uv[1]);
    let mut nearest = (f64::INFINITY,uv);
    for _ in 0..30 {
        let [x,xu,xv,xuu,xuv,xvv] = jet;
        let e = sub(x,p);
        let gap = dot(e,e).sqrt();
        if gap < nearest.0 { nearest = (gap,uv) }
        let square = |d: V| dot(e,d).abs() <= 1e-6*gap*dot(d,d).sqrt();
        // (on a crease the rates read are one side's, square to the gap where they come to nothing:
        // no foot where the other side comes nearer, `crease_ways`)
        let ways = crease_ways(n,uv,e);
        let leaves = ways.iter().any(|w| matches!(w,Some(Way::Toward(_))));
        if gap <= on || (square(xu) && square(xv) && !leaves) { return Some((uv,jet)) }
        let (a,[b1,b2]) = foot_model(e,[xu,xv,xuu,xuv,xvv]);
        // a parameter at the domain's edge with the descent pushing it out is held there, and the
        // other found alone (the joint step would keep moving it along the edge), and one on a
        // crease neither side of which comes nearer
        let held_u = (uv[0] <= u0 && b1 > 0.) || (uv[0] >= u1 && b1 < 0.) || ways[0] == Some(Way::Held);
        let held_v = (uv[1] <= v0 && b2 > 0.) || (uv[1] >= v1 && b2 < 0.) || ways[1] == Some(Way::Held);
        if held_u && held_v { return Some((uv,jet)) }
        let next = held_step(a,[b1,b2],[held_u,held_v]).map(|s| [(uv[0]-s[0]).clamp(u0,u1),(uv[1]-s[1]).clamp(v0,v1)]);
        // a step that moves farther off is halved back toward where it began
        let mut next = crease_step(n,uv,ways,next)?;
        jet = n.d2(next[0],next[1]);
        for _ in 0..8 {
            let f = sub(jet[0],p);
            if dot(f,f) <= dot(e,e) { break }
            next = [(uv[0]+next[0])/2.,(uv[1]+next[1])/2.];
            jet = n.d2(next[0],next[1]);
        }
        let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
        uv = next;
        // still: at a foot, or at the domain's edge with the point beyond it (the nearest the domain
        // has) — or at a knot where the sheet's rate in a parameter jumps or comes to nothing (a
        // joint of continuity none, a row of poles given twice), the gap not square to the sheet
        // there: the one-sided step stands still though the sheet comes nearer across the knot, and
        // goes on from the side that does (benchy's well, a wall run on past its last row from that
        // row again: a point 0.024 off the wall given the joint as its foot, a meeting's point
        // pulled along to it, and the curve fitted through it folded back on itself)
        if moved <= 1e-14*size {
            match nearer_beside(n,p,uv) { Some(w) => (uv,jet) = (w,n.d2(w[0],w[1])),None => return Some((uv,jet)) }
        }
        // settled along the edge: the free parameter's gap square to the surface, and the descent
        // still pushing the held one out. Where it no longer does, the edge is let go and the next
        // step is a joint one: the free parameter settled first can leave the held one pulled
        // back in (a point inside a bilinear wall, held at its rim while its height was wrong,
        // returned on the rim a long way off, and the point read outside the face, #796)
        if held_u || held_v {
            let [x,xu,xv,..] = jet;
            let e = sub(x,p);
            let gap = dot(e,e).sqrt();
            let (d,out) = if held_u { (xv,(uv[0] <= u0 && dot(xu,e) > 0.) || (uv[0] >= u1 && dot(xu,e) < 0.)) }
                else { (xu,(uv[1] <= v0 && dot(xv,e) > 0.) || (uv[1] >= v1 && dot(xv,e) < 0.)) };
            if out && dot(e,d).abs() <= 1e-9*gap*dot(d,d).sqrt() { return Some((uv,jet)) }
        }
    }
    stood.at(nearest.0,nearest.1);
    None
}


/// **A short step off `uv` along one parameter that brings the sheet nearer `p`** (a ten-millionth
/// of the domain's width, within it): where Gauss–Newton stood still short of a foot. None where
/// every such step leads off by more than the coordinates' rounding — at a foot, or at the domain's
/// edge with the point beyond it.
///
/// A step the sheet's rate takes farther than twice the gap is not read: from a point a gap off
/// `p`, one more than two gaps on is more than a gap off it. The rate is the sheet's at `uv`, held
/// over the step to within its second derivative's bound (`Net::bend_bound`) where no knot the rate
/// may jump at (`crease_knots`) lies on the step or at its start — most steps from a foot on the
/// sheet, a point within rounding of it, five readings of the sheet for one.
fn nearer_beside(n: &super::nurbs::Net,p: V,uv: Uv) -> Option<Uv> {
    let d = n.domain();
    let gap = |w: Uv| crate::util::space::distance(n.point(w[0],w[1]),p);
    let (x,xu,xv) = n.d1(uv[0],uv[1]);
    let (here,rounding) = (crate::util::space::distance(x,p),1e-12*(1.+dot(p,p).sqrt()));
    let mut best = (here-rounding,None);
    for k in 0..2 {
        let (rate,bend) = (norm([xu,xv][k]),n.bend_bound(k));
        for s in [-1.,1.] {
            let mut w = uv;
            w[k] = (uv[k]+s*BESIDE*(d[k][1]-d[k][0])).clamp(d[k][0],d[k][1]);
            if w[k] == uv[k] { continue }
            let (h,[lo,hi]) = ((w[k]-uv[k]).abs(),[uv[k].min(w[k]),uv[k].max(w[k])]);
            if (rate-bend*h)*h > 2.*here+rounding && !crease_knots(n,k).iter().any(|&c| c >= lo && c <= hi) { continue }
            let g = gap(w);
            if g < best.0 { best = (g,Some(w)) }
        }
    }
    best.1
}

/// The parameters of a B-spline sheet's point nearest `p`: Gauss–Newton from the last foot this
/// thread found on it where `p` is on the sheet there (`NEAREST_BY` — off the surface a local foot
/// need not be the nearest); else from the nearest pole's Greville
/// parameters (the net of a fitted sheet lies close to it); where that does not settle, from the
/// nearest of a grid across its knot spans.
fn net_inverse(net: &std::sync::Arc<super::nurbs::Net>,p: V) -> Uv { net_search(net,p,true) }

/// **A B-spline sheet run on past each edge along its tangents** as far as its poles are wide
/// (`Net::run_on`; a rational sheet's too, `Net::run_past`): the continuation it is cut by
/// (`sheet_net`). `None` for one not clamped.
pub(crate) fn run_on_net(n: &super::nurbs::Net) -> Option<super::nurbs::Net> { run_on_across(n.clone(),&[0,1]) }

/// `run_on_net`, past the edges across the parameters `ways` alone.
fn run_on_across(mut net: super::nurbs::Net,ways: &[usize]) -> Option<super::nurbs::Net> {
    let reach = diagonal(hull(net.poles.iter().flatten().copied())).max(f64::MIN_POSITIVE);
    for &k in ways {
        for high in [false,true] {
            // (the sheet's rate across the edge, at the edge's middle)
            let [[u0,u1],[v0,v1]] = net.domain();
            let [u,v] = match (k,high) { (0,h) => [if h { u1 } else { u0 },0.5*(v0+v1)],(_,h) => [0.5*(u0+u1),if h { v1 } else { v0 }] };
            let (_,su,sv) = net.d1(u,v);
            let rate = norm(if k == 0 { su } else { sv });
            if !(rate > 0.) { return None }
            net = net.run_past(k,high,reach/rate)?;
        }
    }
    Some(net)
}

/// **The signed distance from `p` to the sheet `n`, already run on past its edges** (`run_on_net`),
/// and its gradient: a face family's wall read past its patch (`family::Sheet::side`).
pub(crate) fn run_on_side(n: &std::sync::Arc<super::nurbs::Net>,p: V) -> (f64,V) {
    patch_side(p,net_inverse(n,p),n.domain(),&|[u,v]| n.d1(u,v))
}

/// **A sheet closing round its first parameter, run on round itself** half a turn either way: the
/// line it is joined to itself along is no edge of it, and run on along its tangents from there it
/// would stand off itself, in the way of a ball rolled anywhere outside it (a foot fitted round a post
/// on a sloping top, #948). `None` for a sheet that does not close so, its poles' first row its last
/// and its rates across them one way, to a millionth.
fn run_round(n: &super::nurbs::Net) -> Option<super::nurbs::Net> {
    let size = diagonal(hull(n.poles.iter().flatten().copied()));
    let (first,last) = (n.poles.first()?,n.poles.last()?);
    if n.poles.len() < 4 || first.iter().zip(last).any(|(&p,&q)| crate::util::space::distance(p,q) > 1e-9*size) { return None }
    let [[u0,u1],v] = n.domain();
    for i in 0..=16 {
        let at = v[0]+(v[1]-v[0])*i as f64/16.;
        let (a,b) = (n.d1(u0,at).1,n.d1(u1,at).1);
        if norm(cross(a,b)) > 1e-6*norm(a)*norm(b) || dot(a,b) <= 0. { return None }
    }
    let half = 0.5*(u0+u1);
    n.segment([half,u1],v).joined_u(&n.segment([u0,u1],v),1e-9*size)?.joined_u(&n.segment([u0,half],v),1e-9*size)
}

/// `run_on_net` of `n`, or `run_round` where it closes on itself and run on past its other edges, kept
/// in it (`util::kept`): one net for every ball rolled on across a sheet's seams (`fillet::smooth`).
/// A rational one is run round itself alone, and past any edge read by its own polynomials: the arcs
/// of an earlier round's canal go on as the circles they are, which their tangents leave.
pub(crate) fn run_on_kept(n: &super::nurbs::Net) -> Option<std::sync::Arc<super::nurbs::Net>> {
    let on = || match (run_round(n),n.is_rational()) {
        (round,true) => round,
        (Some(round),_) => run_on_across(round.clone(),&[1]).or(Some(round)),
        (None,_) => run_on_net(n),
    };
    n.kept().run_on.get(|| on().map(std::sync::Arc::new)).clone()
}

/// `net_inverse`, from the thread's last foot on the sheet and keeping this one (`warmed`), or
/// **cold: a function of the point alone**. A warm start is kept where its foot stands within
/// a billionth of the sheet's size (`NEAREST_BY`) of the nearest span's box — the nearest to that,
/// and no nearer — so on a sheet coming back within that of itself the foot read depends on what
/// was asked before:
/// `Surface::inverse_near`, which takes the whole sheet's foot only where it is strictly nearer than
/// Newton's from its hint, searches cold (benchy's face #27487, its corner crumpled back within
/// 9.5e-5 of its corner vertex: the vertex read on itself as one edge's end and on the crumple as
/// the next's start, a loop broken in parameters where the file's is whole).
fn net_search(net: &std::sync::Arc<super::nurbs::Net>,p: V,warmed: bool) -> Uv {
    let n: &super::nurbs::Net = net;
    let key = crate::util::warm::key(&n.kept().own);
    let size = net_size(net);
    // (never under the rounding of the coordinates, which no foot is read past)
    let near = (NEAREST_BY*size).max(1e-12*(1.+norm(p)));
    if let Some(uv) = warmed.then(|| crate::util::warm::found(crate::util::warm::Kind::Net,key,p)).flatten() { return uv }
    let start = if warmed { crate::util::warm::get(crate::util::warm::Kind::Net,key) } else { None };
    // The spans whose boxes stand nearest (each boxed by its Bézier points, `nurbs::net_index`),
    // found best first by their boxes alone: the surface lies in its spans' boxes, so no foot is
    // nearer than the nearest box, and a foot within `near` of it is the nearest, to `near`.
    // The last foot's start is tried first — a mesh asks of points a step apart, mostly off the
    // sheet — then Newton's method from each near span's middle, the nearest foot it settles on
    // taken; a foot farther off is a local one (Newton's method settling on another fold of a
    // fitted sheet, 1.4 off a point on it), read again by the search below
    // (a rational sheet's Newton not stopped by its seam or its poles, `net_settle`: a turned net's
    // rows collapse to its poles, and its seam joins it to itself)
    let stood = Stood::nowhere();
    let newton = |uv: Uv| if n.weights.is_some() { net_settle(n,p,uv,&stood) }
        else { net_foot_by(n,p,uv,&stood).map(|(uv,jet)| (crate::util::space::distance(jet[0],p),uv)) };
    let indexed = || -> Option<Uv> {
        // (a warm foot within `near` of the point is kept whatever the nearest box: no box is nearer
        // than nought — so the boxes are not searched for it, most asks of a march along the sheet)
        // **A warm foot held on a crease is weighed against the search** (`crease_ways`): Newton's
        // method stops there where neither side leads nearer, but the sheet may come back past the
        // crease — benchy's bow round's canal, pieced with a span 5.5e-8 wide between two triple
        // knots, gave a point on its edge a foot held on the first 1.07e-6 off, the true one
        // 6.5e-7 on past it, and its contact edge was read as not lying in the canal
        let creased = |uv: Uv| (0..2).any(|k| crease_knots(n,k).contains(&uv[k]));
        let warm = start.and_then(newton).map(|(d,uv)| (d,uv,creased(uv)));
        if let Some((d,uv,false)) = warm { if d <= near || told::told(n,p,(d,uv),near) { return Some(uv) } }
        let index = crate::nurbs::net_index(net);
        let gap = |b: crate::util::bvh::Bounds<3>| {
            let d: V = std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.));
            dot(d,d).sqrt()
        };
        const NEAREST: usize = 4;
        let nearest = std::cell::RefCell::new([(f64::INFINITY,usize::MAX);NEAREST]);
        index.tree.query_nearest(gap,|| nearest.borrow()[NEAREST-1].0,|i| {
            let g = gap(index.boxes[i]);
            let mut nearest = nearest.borrow_mut();
            if g < nearest[NEAREST-1].0 { nearest[NEAREST-1] = (g,i); nearest.sort_by(|a,b| a.0.total_cmp(&b.0)) }
        });
        let nearest = nearest.into_inner();
        let least = nearest[0].0;
        if let Some((_,uv,false)) = warm.filter(|&(d,..)| d <= least+near) { return Some(uv) }
        // (the last point's foot, or the one from the middle of the nearest span where that is nearer, is
        // weighed by the proof alone, which finds the nearer place where there is one: no other start
        // is tried before it)
        if let (Some((d,uv,false)),Some([su,sv])) = (warm,index.spans.get(nearest[0].1)) {
            let middle = [0.5*(su[0]+su[1]),0.5*(sv[0]+sv[1])];
            let nearer = crate::util::space::distance(n.point(middle[0],middle[1]),p) < d;
            let best = if nearer { newton(middle).filter(|f| f.0 < d).unwrap_or((d,uv)) } else { (d,uv) };
            return Some(if best.0 <= least+near { best.1 } else { proved::nearest(net,p,best,near) })
        }
        // (the nearest span first, and none whose box is no nearer than a foot found)
        let mut best = warm.map(|(d,uv,_)| (d,uv));
        for &(g,i) in nearest.iter().filter(|c| c.1 != usize::MAX) {
            if best.is_some_and(|(d,_)| d <= g) { break }
            let [su,sv] = index.spans[i];
            let Some(found) = newton([0.5*(su[0]+su[1]),0.5*(sv[0]+sv[1])]) else { continue };
            if best.is_none_or(|b| found.0 < b.0) { best = Some(found) }
        }
        best.filter(|&(d,_)| d <= least+near).map(|(_,uv)| uv)
    };
    // (a rational sheet indexed as any other, its spans boxed in homogeneous coordinates)
    let uv = indexed().unwrap_or_else(|| {
        // from the nearest poles' Greville points, the nearest first, then the grid
        // (the four least by their squared distance, the first in the rows' order among equals: read
        // through the poles' tree where the net is large, `nurbs::net_poles`, as over every pole)
        let mut nearest = [(f64::INFINITY,(0,0));4];
        let width = n.poles[0].len();
        if n.poles.len()*width >= POLES_TREED {
            let tree = crate::nurbs::net_poles(net);
            let best = [(f64::INFINITY,usize::MAX);4];
            let gap = |b: crate::util::bvh::Bounds<3>| {
                let d: V = std::array::from_fn(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.));
                dot(d,d)
            };
            let best = std::cell::RefCell::new(best);
            // (a box at its squared gap past the fourth's, and a hair more, is passed by: none
            // as near as it is lost to the gap's rounding)
            tree.query_nearest(gap,|| { let b = best.borrow()[3].0; b+b*1e-12 },|id| {
                let (i,j) = (id/width,id%width);
                let e = sub(n.poles[i][j],p);
                let d = dot(e,e);
                let mut best = best.borrow_mut();
                if (d,id) < best[3] && !best.contains(&(d,id)) {
                    best[3] = (d,id);
                    best.sort_by(|a,b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
                }
            });
            for (k,&(d,id)) in best.into_inner().iter().enumerate() {
                if id != usize::MAX { nearest[k] = (d,(id/width,id%width)) }
            }
        } else {
            for (i,row) in n.poles.iter().enumerate() { for (j,&q) in row.iter().enumerate() {
                let e = sub(q,p);
                let d = dot(e,e);
                if d < nearest[3].0 {
                    nearest[3] = (d,(i,j));
                    nearest.sort_by(|a,b| a.0.total_cmp(&b.0));
                }
            } }
        }
        // the first foot from them inside the domain, or on the sheet; else the nearest of those
        // held on its edge (a point beyond it); the grid's where none settles. (The first foot
        // settled was taken, one held on the domain's edge among them, Newton's method stopped
        // there by a seam or a pole: a ball's net read a point on it 2.2 off.)
        let [[u0,u1],[v0,v1]] = n.domain();
        let inside = |uv: Uv| uv[0] > u0 && uv[0] < u1 && uv[1] > v0 && uv[1] < v1;
        let on = ON_SHEET*size;
        let mut best: Option<(f64,Uv)> = None;
        for &(_,at) in nearest.iter().filter(|c| c.0.is_finite()) {
            let Some((d,uv)) = net_settle(n,p,[super::nurbs::greville(&n.uknots,n.du,at.0),super::nurbs::greville(&n.vknots,n.dv,at.1)],&stood) else { continue };
            if best.is_none_or(|b| d < b.0) { best = Some((d,uv)); }
            if d <= on || inside(uv) { break }
        }
        let uv = match best { Some((_,uv)) => uv,None => net_grid_inverse(n,p) };
        // (and none farther off than a place the search stood, `Stood`: a foot settled on inside
        // the domain is a local one there, a point on a tapered worm's wall by its corner read
        // 10.7 off it where the search had come within 7e-11 of it, #1104)
        let (d,at) = stood.0.get();
        let gap = crate::util::space::distance(n.point(uv[0],uv[1]),p);
        let found = if d < gap-1e-12*(1.+norm(p)) { (d,at) } else { (gap,uv) };
        // (and proved the nearest: a foot inside the domain may be a local one, on another fold)
        if told::told(n,p,found,near) { found.1 } else { proved::nearest(net,p,found,near) }
    });
    // this sheet's foot first, the rest after it, the oldest dropped
    if warmed { crate::util::warm::put(crate::util::warm::Kind::Net,key,uv,p); }
    uv
}

/// **Newton's foot of `p` on a sheet from `uv`, not stopped by its domain's edge where the sheet goes
/// on past it** (`net_newton`, and its distance): a foot held on an edge across which a closed net
/// joins itself (a whole turn's seam) is sought again from the edge it joins, and one held on a row
/// collapsed to a point (a pole) again from a hair inside that row at four places round it, kept
/// off the row (`pole_newton`) — the nearest foot taken. Newton's method held there returned the
/// edge's foot of a point lying on the sheet just across the seam, or beside the pole: a ball's net
/// read a point by its pole 2.2 off. (A strictly nearer foot only: a point on the seam keeps the
/// side Newton's method found it on.)
fn net_settle(n: &super::nurbs::Net,p: V,start: Uv,stood: &Stood) -> Option<(f64,Uv)> {
    let gap = |uv: Uv| crate::util::space::distance(n.point(uv[0],uv[1]),p);
    let (uv,[foot,..]) = net_foot_by(n,p,start,stood)?;
    let d = crate::util::space::distance(foot,p);
    let scale = 1.+dot(p,p).sqrt();
    if d <= 1e-12*scale { return Some((d,uv)) }
    let [[u0,u1],[v0,v1]] = n.domain();
    let same = |a: V,b: V| crate::util::space::distance(a,b) <= 1e-12*(1.+norm(a));
    let mut starts: Vec<Uv> = Vec::new();
    let mut poles: Vec<(usize,f64,Uv)> = Vec::new();
    for (k,[a,z]) in [[u0,u1],[v0,v1]].into_iter().enumerate() {
        let at = uv[k];
        if at != a && at != z { continue }
        let other = if at == a { z } else { a };
        let with = |x: f64,y: f64| if k == 0 { [x,y] } else { [y,x] };
        let along = uv[1-k];
        // the seam: the edge `other` stands where this one does
        if same(foot,n.point(with(other,along)[0],with(other,along)[1])) {
            starts.push(with(other,along));
        }
    }
    for (k,[a,z]) in [[u0,u1],[v0,v1]].into_iter().enumerate() {
        // a row along the other parameter at this one's edge, collapsed to a point, the foot by it
        // (on it, or stuck beside it: the rate along the row vanishing there)
        let (o0,o1) = if k == 0 { (v0,v1) } else { (u0,u1) };
        let with = |x: f64,y: f64| if k == 0 { [x,y] } else { [y,x] };
        for (end,at) in [a,z].into_iter().enumerate() {
            let Some(pole) = n.collapsed()[k][end] else { continue };
            if !(crate::util::space::distance(foot,pole) <= 1e3*d) { continue }
            let inward = if at == a { 1e-3*(z-a) } else { -1e-3*(z-a) };
            for j in 0..4 { poles.push((k,at,with(at+inward,o0+(o1-o0)*(j as f64+0.5)/4.))); }
        }
    }
    let mut best = (d,uv);
    for s in starts { if let Some((w,[x,..])) = net_foot(n,p,s) { let e = crate::util::space::distance(x,p); if e < best.0 { best = (e,w); } } }
    for (k,at,s) in poles { let w = pole_newton(n,p,s,k,at); let e = gap(w); if e < best.0 { best = (e,w); } }
    Some(best)
}

/// Gauss–Newton for a sheet's foot of `p` beside a pole, the row of parameter `k` at `at`
/// collapsed: a step that would cross the row goes halfway to it instead, so the foot is never
/// held on the row, where the rate along it vanishes and no step moves the other parameter. At the
/// sheet's other edge it is held: past it the sheet is read at that edge, and a step on from there
/// moves nothing but the parameter (28 on a net ending at 0.9, given as the foot).
fn pole_newton(n: &super::nurbs::Net,p: V,mut uv: Uv,k: usize,at: f64) -> Uv {
    let [[u0,u1],[v0,v1]] = n.domain();
    let ([lo,hi],[from,to],size) = ([[u0,u1],[v0,v1]][1-k],[[u0,u1],[v0,v1]][k],1.+(u1-u0).abs().max((v1-v0).abs()));
    let on = 1e-13*(1.+dot(p,p).sqrt());
    for _ in 0..60 {
        let (x,xu,xv) = n.d1(uv[0],uv[1]);
        let e = sub(x,p);
        if norm(e) <= on { break }
        let (a11,a12,a22) = (dot(xu,xu),dot(xu,xv),dot(xv,xv));
        let (b1,b2) = (dot(xu,e),dot(xv,e));
        let det = a11*a22-a12*a12;
        if !(det > 0.) { break }
        let step = [(a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det];
        let mut next = [uv[0]-step[0],uv[1]-step[1]];
        if (next[k]-at)*(uv[k]-at) <= 0. { next[k] = 0.5*(uv[k]+at); }
        next[k] = next[k].clamp(from,to);
        next[1-k] = next[1-k].clamp(lo,hi);
        let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
        uv = next;
        if moved <= 1e-16*size { break }
    }
    uv
}

/// `net_inverse` by the nearest of a grid across the knot spans: Newton's method (`net_newton`) from
/// the eight nearest samples standing at distinct points (a row of poles, collapsed to one point,
/// counted once: the samples nearest a point by a pole were all the pole, where no foot moves), the
/// nearest foot it settles on taken; else Gauss–Newton from the nearest sample.
/// The fewest poles a net has for the nearest of them to be read through their tree (`net_search`).
const POLES_TREED: usize = 1 << 12;

fn net_grid_inverse(n: &super::nurbs::Net,p: V) -> Uv {
    let [[u0,u1],[v0,v1]] = n.domain();
    // a sample or two per span, at least sixteen a side and at most sixty-four
    let (su,sv) = ((n.poles.len()-n.du).clamp(16,64),(n.poles[0].len()-n.dv).clamp(16,64));
    let mut samples: Vec<(f64,Uv,V)> = Vec::with_capacity((su+1)*(sv+1));
    for i in 0..=su { for j in 0..=sv {
        let uv = [u0+(u1-u0)*i as f64/su as f64,v0+(v1-v0)*j as f64/sv as f64];
        let q = n.point(uv[0],uv[1]);
        samples.push((crate::util::space::distance(q,p),uv,q));
    } }
    samples.sort_by(|a,b| a.0.total_cmp(&b.0));
    let mut starts: Vec<(f64,Uv,V)> = Vec::new();
    for s in &samples {
        if starts.len() == 8 { break }
        if starts.iter().all(|t| crate::util::space::distance(t.2,s.2) > 1e-12*(1.+norm(s.2))) { starts.push(*s); }
    }
    let settled = starts.iter().filter_map(|s| net_newton(n,p,s.1))
        .map(|uv| (crate::util::space::distance(n.point(uv[0],uv[1]),p),uv)).min_by(|a,b| a.0.total_cmp(&b.0));
    let best = (samples[0].0,samples[0].1);
    if let Some((d,uv)) = settled { if d <= best.0 { return uv } }
    let mut uv = best.1;
    for _ in 0..30 {
        let (x,xu,xv) = n.d1(uv[0],uv[1]);
        let e = sub(x,p);
        let (a11,a12,a22) = (dot(xu,xu),dot(xu,xv),dot(xv,xv));
        let (b1,b2) = (dot(xu,e),dot(xv,e));
        let det = a11*a22-a12*a12;
        if !(det.abs() > 0.) { break }
        let next = [(uv[0]-(a22*b1-a12*b2)/det).clamp(u0,u1),(uv[1]-(a11*b2-a12*b1)/det).clamp(v0,v1)];
        let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
        uv = next;
        if moved <= 1e-15*(1.+(u1-u0).abs().max((v1-v0).abs())) { break }
    }
    uv
}

/// The signed distance from `(ρ, z)` to a curve drawn in the same half-plane (`meridian` its
/// `(ρ, z)` at its parameter), its normal the tangent turned clockwise; the foot's parameter too.
fn plane_side(c: &Curve,t: f64,p: [f64;2],meridian: &dyn Fn(V) -> [f64;2],along: &dyn Fn(V) -> [f64;2]) -> (f64,[f64;2]) {
    let (x,d) = c.d1(t);
    let [fr,fz] = meridian(x);
    let [dr,dz] = along(d);
    let l = dr.dhypot(dz);
    if !(l > 0.) { return ((p[0]-fr).dhypot(p[1]-fz),[1.,0.]) }
    let n = [dz/l,-dr/l];
    ((p[0]-fr)*n[0]+(p[1]-fz)*n[1],n)
}

/// An angle in `[0, 2π)`.
fn wrap(a: f64) -> f64 { let a = a.rem_euclid(TAU); if a >= TAU { 0. } else { a } }

/// The least radius of curvature a planar curve has over its domain, sampled (infinite where it
/// is straight), and never more than its extent.
pub(crate) fn least_radius(c: &Curve) -> f64 {
    let Curve::BSpline(b) = c else { return f64::INFINITY };
    let [a,z] = b.domain();
    let mut ts = vec![a];
    let mut cuts = vec![a];
    cuts.extend(b.breaks([a,z]));
    cuts.push(z);
    for w in cuts.windows(2) { for j in 1..=8 { ts.push(w[0]+(w[1]-w[0])*j as f64/8.); } }
    let mut r = b.hull_length();
    for t in ts {
        let (_,d,dd) = b.d2(t);
        let k = norm(cross(d,dd));
        let s = norm(d);
        if k > 0. { r = r.min(s*s*s/k); }
    }
    r.max(f64::MIN_POSITIVE)
}

/// **The least radius of curvature of a tube's curve** (`Surface::Tube`, which is regular, no
/// pole on it, where its radius is less): a circle's radius, an ellipse's `b² / a` at the ends of
/// its major axis, a spline's sampled (`least_radius`); none known, nought, for any other curve.
pub(crate) fn tube_bend(c: &Curve) -> f64 {
    match *c {
        Curve::Circle(_,r) => r.abs(),
        Curve::Ellipse(_,a,b) => { let (lo,hi) = (a.abs().min(b.abs()),a.abs().max(b.abs())); lo*lo/hi }
        Curve::BSpline(_) => least_radius(c),
        _ => 0.,
    }
}

/// Whether a tube of radius `r` about a curve bending no tighter than `bend` round
/// (`tube_bend`) is regular, its pipe folding nowhere on itself — as a ring torus is
/// (`topo::poleless`), and what `rounds` admits a corner's pipe by.
pub(crate) fn tube_regular(bend: f64,r: f64) -> bool { bend-r.abs() > 1e-6*bend }

/// A tube's spine at `u` (`Surface::Tube`, about `c` in the plane square to `z`): its point, its
/// rate, the unit normal `n = C' / |C'| × z` in the plane and that normal's rate,
/// `(C'' − (C''·t) t) / |C'| × z` (`t` the unit tangent). The normal is `z`'s cross with nothing
/// where the curve stands still.
fn tube_spine(c: &Curve,z: V,u: f64) -> (V,V,V,V) {
    let (x,d,dd) = c.d2(u);
    let s = norm(d);
    if !(s > 0.) { return (x,d,[0.;3],[0.;3]) }
    let t = scale(d,1./s);
    let bend = scale(sub(dd,scale(t,dot(dd,t))),1./s);
    (x,d,cross(t,z),cross(bend,z))
}

/// A tube's `S`, `S_u`, `S_v` (`Surface::Tube`): `C + r (cos v n + sin v z)`, its `u` rate the
/// spine's and its normal's turn, its `v` rate round the circle `r (−sin v n + cos v z)`.
fn tube_d1(f: &Frame,c: &Curve,r: f64,[u,v]: Uv) -> (V,V,V) {
    let (x,d,n,dn) = tube_spine(c,f.z,u);
    let (sv,cv) = v.dsin_cos();
    (add(x,scale(add(scale(n,cv),scale(f.z,sv)),r)),add(d,scale(dn,r*cv)),scale(add(scale(n,-sv),scale(f.z,cv)),r))
}

/// **A point's foot on a tube** (`Surface::Tube`): every normal of a tube passes square through
/// its spine, so the foot is on the circle about the spine's point nearest `p`, which is the
/// nearest point to `p`'s shadow on the curve's plane (`C'` lies in it): `u` that point's
/// parameter (`Curve::inverse`, the nearest point of an ellipse in closed form), `v` the angle of
/// `p` about it from `n` toward `z`. With the distance from the spine there and the direction to
/// `p` from it (`n` where `p` is on the spine): the signed distance from the tube is the first
/// less `r`, its gradient the second.
fn tube_foot(f: &Frame,c: &Curve,p: V) -> (Uv,f64,V) {
    let [x,y,_] = f.local(p);
    let u = c.inverse(f.at([x,y,0.]));
    let (q,_,n,_) = tube_spine(c,f.z,u);
    let d = sub(p,q);
    let (across,up) = (dot(d,n),dot(d,f.z));
    let l = across.dhypot(up);
    let u = if c.period().is_some() { wrap(u) } else { u };
    ([u,wrap(up.datan2(across))],l,if l > 0. { scale(d,1./l) } else { n })
}

/// **The parameters a surface runs over**, where they are bounded: a ball's and a torus's angles, a
/// surface of revolution's turn and its meridian's stretch, a blend's square, a B-spline's domain, a
/// family's run and interval, an affine image's preimage's. `None` for an unbounded surface (a
/// plane, a cylinder, a cone, an extrusion).
pub fn domain(surface: &Surface) -> Option<[[f64;2];2]> {
    use std::f64::consts::{FRAC_PI_2,TAU};
    match surface {
        Surface::Sphere(..) => Some([[0.,TAU],[-FRAC_PI_2,FRAC_PI_2]]),
        Surface::Torus(..) => Some([[0.,TAU],[0.,TAU]]),
        Surface::Revolution(_,c) => Some([[0.,TAU],curve_domain(c)?]),
        Surface::Defined(_,d) => Some(d.domain()),
        Surface::BSpline(_,n) => Some(n.domain()),
        Surface::Affine(m) => domain(&m.of),
        Surface::Offset(_,n,_) => Some(n.domain()),
        Surface::Tube(_,c,_) => Some([curve_domain(c)?,[0.,TAU]]),
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Extrusion(..) => None,
    }
}

impl Surface {
    /// **The pipe of radius `r` about the plane curve `c`** (`Surface::Tube`), `c` in the plane of
    /// `f`: about a circle in that plane running counter-clockwise about `f.z` (its own frame's `z`
    /// is `f.z`), the torus on the circle's frame, which is the tube over the same parameters.
    pub fn tube(f: Frame,c: Curve,r: f64) -> Surface {
        match c {
            Curve::Circle(g,big) if dot(g.z,f.z) > 0. && big > 0. => Surface::Torus(g,big,r),
            c => Surface::Tube(f,Arc::new(c),r),
        }
    }
    pub fn frame(&self) -> &Frame {
        match self { Surface::Plane(f) | Surface::Cylinder(f,_) | Surface::Cone(f,_,_) | Surface::Sphere(f,_)
            | Surface::Torus(f,_,_) | Surface::Extrusion(f,_) | Surface::Revolution(f,_) | Surface::BSpline(f,_)
            | Surface::Defined(f,_) | Surface::Offset(f,..) | Surface::Tube(f,..) => f,
            Surface::Affine(m) => &m.frame }
    }
    pub fn kind(&self) -> &'static str {
        match self { Surface::Plane(_) => "plane",Surface::Cylinder(..) => "cylinder",Surface::Cone(..) => "cone",
            Surface::Sphere(..) => "sphere",Surface::Affine(..) => "affine",Surface::Torus(..) => "torus",Surface::Extrusion(..) => "extrusion",
            Surface::Revolution(..) => "revolution",Surface::BSpline(..) => "bspline",Surface::Defined(_,d) => d.kind(),
            Surface::Offset(..) => "offset",Surface::Tube(..) => "tube" }
    }
    /// The periods in `u` and `v` (none where the parameter is not periodic).
    pub fn periods(&self) -> [Option<f64>;2] {
        match self {
            Surface::Plane(_) => [None,None],
            // a closed conic swept is closed round it (a file's elliptic cylinder, #993)
            Surface::Extrusion(_,c) => [c.period(),None],
            // a sharp circle's ring is closed round its meridian too, as a torus is (#780 L2)
            Surface::Revolution(_,c) => [Some(TAU),c.period()],
            Surface::Defined(_,d) => d.periods(),
            Surface::BSpline(..) | Surface::Offset(..) => [None,None],
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) => [Some(TAU),None],
            Surface::Affine(m) => m.of.periods(),
            Surface::Torus(..) => [Some(TAU),Some(TAU)],
            // round its curve where that closes, and round the tube
            Surface::Tube(_,c,_) => [c.period(),Some(TAU)],
        }
    }
    /// Whether every coordinate is affine along `v` (a plane, cylinder, cone, extrusion, or a blend
    /// carried along a line), so that over any face its extremes lie on the face's boundary: the
    /// line in `v` through an inner point leaves the face across it.
    pub(crate) fn ruled(&self) -> bool {
        match self {
            // an affine map keeps a coordinate affine along `v`
            Surface::Affine(m) => m.of.ruled(),
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Extrusion(..) => true,
            Surface::Defined(_,d) => d.ruled(),
            // a ruled surface's offset is ruled only where it is developable
            Surface::Sphere(..) | Surface::Torus(..) | Surface::Revolution(..) | Surface::BSpline(..)
                | Surface::Offset(..) | Surface::Tube(..) => false,
        }
    }
    /// A box about where a face may reach beyond its boundary, never smaller; `range` the
    /// parameters its loops reach, asked only where it is read. Nothing for a `ruled` surface.
    /// About its axis a coordinate of a sphere, torus or revolution is sinusoidal in `u`, so a
    /// face's inner extremes lie on the meridians where it turns (or anywhere, where it does not
    /// turn with `u`, or on the axis: the middle one): each within the range is boxed over its `v`.
    /// An affine image of one likewise (`turned_bounds`), else by its preimage's box carried over.
    /// A blend screwed about an axis is boxed by what its patch reaches as the screw carries its
    /// sections, and within that by what the range reaches of it (`Blend::bounds_reached`); a
    /// B-spline by the poles reaching the range.
    pub fn bounds_over(&self,range: impl FnOnce() -> [[f64;2];2]) -> Box3 {
        if self.ruled() { return EMPTY }
        if let Surface::Defined(_,d) = self { return d.bounds(range()) }
        self.bounds_in(range())
    }
    /// `bounds_over` the parameters `[u, v]`, of a surface not ruled nor defined.
    fn bounds_in(&self,[u,v]: [[f64;2];2]) -> Box3 {
        match self {
            Surface::Affine(m) => m.of.turned_bounds(&m.map,[u,v]).unwrap_or_else(|| boxed(&m.map,m.of.bounds_over(|| [u,v]))),
            Surface::BSpline(_,n) => hull(n.poles_over(u,v)),
            // the other's points over the range, every one moved by `d` at most
            // the sheet's poles reaching the range, every point moved by `d` at most
            Surface::Offset(_,n,d) => { let (lo,hi) = hull(n.poles_over(u,v)); (lo.map(|x| x-d.abs()),hi.map(|x| x+d.abs())) }
            // its curve's box over the range, every point within `r` of it
            Surface::Tube(_,c,r) => { let (lo,hi) = c.bounds(u); (lo.map(|x| x-r),hi.map(|x| x+r)) }
            _ => self.turned_bounds(&super::affine::Affine::IDENTITY,[u,v]).expect("a surface turned about its axis"),
        }
    }
    /// A sphere's, a torus's or a revolution's box over `[u, v]` carried by `a` (the identity for the
    /// surface itself, `bounds_over`): about its axis a coordinate is sinusoidal in `u`, its
    /// coefficients the axes `a` makes of its frame's, so a face's inner extremes lie on the meridians
    /// where it turns, each boxed as its own image (a circle's by its conjugate semi-diameters, a
    /// spline's by its poles). None for any other kind.
    pub(crate) fn turned_bounds(&self,a: &super::affine::Affine,[u,v]: [[f64;2];2]) -> Option<Box3> {
        let f = *self.frame();
        let (ax,ay) = (a.vector(f.x),a.vector(f.y));
        let meridians = |at: &dyn Fn(f64) -> Box3| -> Box3 {
            let mut out = at((u[0]+u[1])/2.);
            for k in 0..3 { for (t,_) in turns(ax[k],ay[k],u) { widen(&mut out,at(t)); } }
            out
        };
        // a sphere is a torus about no circle: its meridian the circle `r` about `big` out from `o`
        let tube = |big: f64,r: f64| meridians(&|t: f64| {
            let (s,c) = t.dsin_cos();
            let out = f.dir([c,s,0.]);
            conjugate_bounds(a.point(add(f.o,scale(out,big))),a.vector(scale(out,r)),a.vector(scale(f.z,r)),v)
        });
        Some(match self {
            Surface::Sphere(_,r) => tube(0.,*r),
            Surface::Torus(_,big,r) => tube(*big,*r),
            Surface::Revolution(_,c) => match &**c {
                // the poles reaching the range taken once, and turned to each meridian
                Curve::BSpline(b) => {
                    let poles = b.poles_over(v);
                    meridians(&|t| { let m = Rigid::turn(f.o,f.z,t); hull(poles.iter().map(|&p| a.point(m.point(p)))) })
                }
                c => meridians(&|t| boxed(a,c.moved(&Rigid::turn(f.o,f.z,t)).bounds(v))),
            },
            _ => return None,
        })
    }
    /// `S`, `S_u`, `S_v`.
    pub fn d1(&self,[u,v]: Uv) -> (V,V,V) {
        // a plane's point is its frame's, read before any angle (`inverse`)
        if let Surface::Plane(f) = self { return (f.at([u,v,0.]),f.x,f.y) }
        let (su,cu) = u.dsin_cos();
        match self {
            Surface::Extrusion(f,c) => {
                let (x,d) = run_on(c,u);
                return (add(x,scale(f.z,v)),d,f.z)
            }
            Surface::Revolution(f,c) => {
                let (x,d) = c.d1(v);
                let (q,e) = (f.local(x),f.dir_local(d));
                let turn = |q: V| [q[0]*cu-q[1]*su,q[0]*su+q[1]*cu,q[2]];
                let r = turn(q);
                return (f.at(r),f.dir([-r[1],r[0],0.]),f.dir(turn(e)))
            }
            Surface::Defined(_,d) => return d.d1([u,v]),
            Surface::BSpline(_,n) => return n.d1(u,v),
            Surface::Affine(m) => return m.d1([u,v]),
            Surface::Offset(_,n,d) => return offset_d1(n,*d,[u,v]),
            Surface::Tube(f,c,r) => return tube_d1(f,c,*r,[u,v]),
            _ => {}
        }
        match *self {
            Surface::Plane(f) => (f.at([u,v,0.]),f.x,f.y),
            Surface::Cylinder(f,r) => (f.at([r*cu,r*su,v]),f.dir([-r*su,r*cu,0.]),f.z),
            Surface::Cone(f,r,a) => {
                let (sa,ca) = a.dsin_cos();
                let q = r+v*sa;
                (f.at([q*cu,q*su,v*ca]),f.dir([-q*su,q*cu,0.]),f.dir([sa*cu,sa*su,ca]))
            }
            Surface::Sphere(f,r) => {
                let (sv,cv) = v.dsin_cos();
                (f.at([r*cv*cu,r*cv*su,r*sv]),f.dir([-r*cv*su,r*cv*cu,0.]),f.dir([-r*sv*cu,-r*sv*su,r*cv]))
            }
            Surface::Torus(f,big,r) => {
                let (sv,cv) = v.dsin_cos();
                let q = big+r*cv;
                (f.at([q*cu,q*su,r*sv]),f.dir([-q*su,q*cu,0.]),f.dir([-r*sv*cu,-r*sv*su,r*cv]))
            }
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        }
    }
    pub fn point(&self,uv: Uv) -> V { match self { Surface::BSpline(_,n) => n.point(uv[0],uv[1]),_ => self.d1(uv).0 } }
    /// `S_u × S_v` (not unit; zero at a pole or apex).
    pub(crate) fn normal_raw(&self,uv: Uv) -> V { let (_,su,sv) = self.d1(uv); cross(su,sv) }
    /// The unit normal, where it is defined.
    pub fn normal(&self,uv: Uv) -> Option<V> { crate::util::space::normalised(self.normal_raw(uv)) }
    /// How far its two rates stand from running together at `uv`: `|S_u × S_v|` over `|S_u| |S_v|`,
    /// the sine of the angle between them. Nought along a swept sheet's fold, the fold point's path,
    /// and below `NEAR_FOLD` beside it.
    #[doc(hidden)]
    pub fn area_factor(&self,uv: Uv) -> f64 { let (_,su,sv) = self.d1(uv); norm(cross(su,sv))/(norm(su)*norm(sv)).max(1e-300) }
    /// A B-spline sheet's, a wall's or a swept section's foot of `p` found by Newton from `hint`
    /// alone (a local search: the nearest foot where the hint is nearest it), or none where it does
    /// not settle.
    #[doc(hidden)]
    pub fn foot_from(&self,p: V,hint: Uv) -> Option<Uv> {
        match self { Surface::BSpline(_,n) => net_newton(n,p,hint),Surface::Defined(_,d) => Some(d.newton(p,hint)),
            Surface::Affine(m) => Some(m.foot_from(p,hint)),
            Surface::Offset(_,n,_) => continued_foot(n,p,hint),
            _ => Some(self.inverse_near(p,hint)) }
    }
    /// How far `p` stands from a patch's own points — a sheet's or a loft's, its foot held to its
    /// domain: past the domain's edge its signed distance, read along the normal at the edge, runs on
    /// along the tangent extension, and this does not. So for a revolution or an extrusion of a
    /// spline, past its curve's ends (#196: the end relief's band, a conic turned). `None` for a
    /// surface with no domain's edge.
    pub(crate) fn off_patch(&self,p: V) -> Option<f64> {
        match self {
            Surface::BSpline(_,n) => { let uv = net_inverse(n,p); Some(crate::util::space::distance(p,n.point(uv[0],uv[1]))) }
            Surface::Defined(_,d) => Some(crate::util::space::distance(p,d.d1(d.inverse(p)).0)),
            Surface::Revolution(..) | Surface::Extrusion(..) => Some(crate::util::space::distance(p,self.point(self.inverse(p)))),
            Surface::Affine(m) => m.off_patch(p),
            _ => None,
        }
    }
    /// `inverse_near` of an edge's point, the edge known to stand within `gap` of the surface: Newton's
    /// place from the hint is the edge's own where it is as near, or within ten times what any point's
    /// is taken from (`ON_PATCH`: an edge laid to the tolerance, its gap not kept, stood three times
    /// that off a small patch at 18,000 places of a face's boundary, and Newton's place was the
    /// nearest at each).
    pub(crate) fn inverse_beside(&self,p: V,hint: Uv,gap: f64) -> Uv {
        if let Surface::Defined(_,d) = self {
            if d.of::<crate::family::Sheet>().is_none() {
                let uv = d.newton(p,hint);
                if crate::util::space::distance(d.d1(uv).0,p) <= gap.max(10.*ON_PATCH*d.reach()) { return uv }
            }
        }
        self.inverse_near(p,hint)
    }
    /// **The parameters of a point of the surface where `hint` is on it**, carried on from one place
    /// to the next along a curve on the surface; `inverse` is the nearest point's. A sheet's, a
    /// wall's or a swept section's is Newton's from the hint where that lands on the surface (within
    /// a millionth of the patch's own size, `ON_PATCH`: an edge's point on the face), though another
    /// sheet of it, passing through there, stand nearer by less than that; and `inverse`'s farther
    /// off. Any other surface's is in closed form as ever. What asks how far a point stands from the
    /// surface, or on which side, asks `inverse`.
    pub fn inverse_near(&self,p: V,hint: Uv) -> Uv {
        match self {
            Surface::Affine(m) => m.inverse_near(p,hint),
            // a point's foot on the offset is its foot on the sheet, along the same normal
            Surface::Offset(_,n,d) => continued_foot(n,p,hint).unwrap_or_else(|| offset_foot(n,p,*d)),
            // (off the sheet, the foot by Newton kept where the whole sheet searched finds none
            // nearer: a file's edge standing off its face by its tolerance, its foot read on the
            // side of a closed sheet's seam the hint is on, #993; the sheet searched cold, so the
            // foot is a function of the point and the hint alone, `net_search`)
            Surface::BSpline(_,n) => crate::util::warm::beside(&n.kept().own,p,hint,|| match net_newton(n,p,hint) {
                Some(uv) => {
                    let (d,size) = (crate::util::space::distance(n.point(uv[0],uv[1]),p),net_size(n));
                    if d <= ON_PATCH*size { return uv }
                    let far = net_search(n,p,false);
                    if crate::util::space::distance(n.point(far[0],far[1]),p) < d-tolerance(size) { far } else { uv }
                }
                None => net_search(n,p,false),
            }),
            // from the hint where it settles on the patch near `p` (a family's wall, a swept section's
            // patch: on the sheet the hint is on where the patch passes through itself, which its
            // nearest foot need not be), else the whole patch searched
            Surface::Defined(_,d) => {
                let uv = d.newton(p,hint);
                if crate::util::space::distance(d.d1(uv).0,p) <= ON_PATCH*d.reach() {
                    if let Some(sheet) = d.of::<crate::family::Sheet>() { sheet.refine_line(p,uv) } else { uv }
                } else { d.inverse(p) }
            }
            // a curve swept or turned likewise — a spline, a turned contact's meridian, a slid
            // torus's contour — its foot refined from the hint's (#780 C3: read afresh, a meridian's
            // samples were most of a turned build's time)
            Surface::Extrusion(_,c) | Surface::Revolution(_,c) => match self.swept_inverse(p,&|q,k| c.refined(q,hint[k])) {
                Some(uv) if crate::util::space::distance(self.point(uv),p) <= ON_PATCH*curve_size(c) => uv,
                _ => self.inverse(p),
            },
            _ => self.inverse(p),
        }
    }
    /// A swept or turned curve's parameters of `p`, its curve's at the foot `foot` finds of the
    /// point in the curve's plane (the curve's parameter the `k`th); `None` for any other surface,
    /// or where `foot` finds none.
    fn swept_inverse(&self,p: V,foot: &dyn Fn(V,usize) -> Option<f64>) -> Option<Uv> {
        let [x,y,z] = self.frame().local(p);
        match self {
            Surface::Extrusion(f,c) => {
                // (a foot held at a spline's end carried on along its tangent, `run_on`)
                let q = f.at([x,y,0.]);
                let mut t = foot(q,0)?;
                if let Some([a,z]) = ends_of(c).map(|b| b.domain()) {
                    let end = if t <= a { a } else if t >= z { z } else { f64::NAN };
                    if end.is_finite() {
                        let (x,d) = c.d1(end);
                        let s = dot(sub(q,x),d)/dot(d,d);
                        if (end == a && s < 0.) || (end == z && s > 0.) { t = end+s; }
                    }
                }
                Some([t,dot(sub(p,run_on(c,t).0),f.z)])
            }
            Surface::Revolution(f,_) => {
                let u = if x == 0. && y == 0. { 0. } else { wrap(y.datan2(x)) };
                Some([u,foot(f.at([x.dhypot(y),0.,z]),1)?])
            }
            _ => None,
        }
    }
    /// Whether a cone's or a torus's point at `(ρ, z)` in its frame's cylindrical coordinates is
    /// nearer its meridian in the opposite half-plane (where it stands at `−ρ`) than in its own.
    /// Each one's meridians either side of the axis are one curve running across it: a cone's
    /// generator runs on past its apex into the other nappe, a spindle torus's circle (`r > |big|`)
    /// crosses the axis to make the lemon (#721 G5: read in its own half-plane alone, a point behind
    /// a cone's apex fell on the generator past the apex, which the face's parameters took for the
    /// face). Where the meridian reaches no farther than the axis the own one is the nearer, as it
    /// always was: a ring torus's (`big ≥ r`), or for a point outside its own circle (`big ≥ 0`),
    /// by the triangle inequality, and the opposite one is not measured.
    fn across(&self,rho: f64,z: f64) -> bool {
        match *self {
            Surface::Cone(_,r,a) => {
                let (sa,ca) = a.dsin_cos();
                let off = |rho: f64| ((rho-r)*ca-z*sa).abs();
                off(-rho) < off(rho)
            }
            Surface::Torus(_,big,r) => {
                let near = (rho-big).dhypot(z);
                !(big >= 0. && (big >= r || near >= r)) && ((rho+big).dhypot(z)-r).abs() < (near-r).abs()
            }
            _ => false,
        }
    }
    /// A cone's or a torus's parameters of its meridian's foot of the point `(u, ρ, z)`, in the
    /// point's own half-plane or, `across`, the opposite one (`u + π`, the point at `−ρ`).
    fn meridian_foot(&self,u: f64,rho: f64,z: f64,across: bool) -> Uv {
        let (u,rho) = if across { (wrap(u+std::f64::consts::PI),-rho) } else { (u,rho) };
        match *self {
            // the generator through u, in the (ρ, z) half-plane: (r, 0) + v (sin α, cos α)
            Surface::Cone(_,r,a) => { let (sa,ca) = a.dsin_cos(); [u,(rho-r)*sa+z*ca] }
            Surface::Torus(_,big,_) => [u,wrap(z.datan2(rho-big))],
            _ => unreachable!("a cone's or a torus's meridian"),
        }
    }
    /// The feet of `p` a face of the surface may hold, the nearest first: `inverse`, and on a cone or
    /// a torus also its foot on the meridian across the axis (`across`), on a cone's image that on its
    /// other nappe, the nearest the face may
    /// hold where it is trimmed to the side of the axis the other is not.
    pub(crate) fn feet(&self,p: V) -> [Option<Uv>;2] {
        if let Surface::Affine(m) = self { return m.feet(p) }
        let (Surface::Cone(..) | Surface::Torus(..)) = self else { return [Some(self.inverse(p)),None] };
        let [x,y,z] = self.frame().local(p);
        let (u,rho) = (if x == 0. && y == 0. { 0. } else { wrap(y.datan2(x)) },x.dhypot(y));
        let nearer = self.across(rho,z);
        [Some(self.meridian_foot(u,rho,z,nearer)),Some(self.meridian_foot(u,rho,z,!nearer))]
    }
    /// **`inverse` read cold** (#1038): a sheet's (its search), a wall's and a swept section's
    /// foot from no foot this thread found before, a function of `p` and the surface alone; any
    /// other surface's `inverse`, which keeps none.
    pub(crate) fn inverse_cold(&self,p: V) -> Uv {
        match self {
            Surface::BSpline(_,n) => net_search(n,p,false),
            Surface::Defined(_,d) => d.inverse_cold(p),
            _ => self.inverse(p),
        }
    }
    /// The parameters of the surface point nearest `p`, `u` within its period where periodic
    /// (`[0, 2π)`, or `[0, 1)` for a loft face running round). For a point on a surface of closed
    /// form this is exact to rounding; off it, the foot of the normal through it (on the axis, where
    /// every `u` is nearest, `u = 0`), and past a domain's edge the edge's. **The nearest there is**
    /// in closed form where `nearest_foot` says so, and by a proved search of a sheet (to a billionth
    /// of its size), of a swept section, of a rolled polyhedron's contact and of an affine image (to
    /// a ten-billionth). Of any other kind (an offset, a tube, a family's wall) it is the nearest its
    /// search settles on, and a point well off the surface may have a nearer one: nothing in the
    /// answer says which it is.
    pub fn inverse(&self,p: V) -> Uv {
        let f = self.frame();
        let [x,y,z] = f.local(p);
        // a plane's parameters are its frame's coordinates, read before any angle (#589: a large
        // solid's planar faces are inverted at every reading of their edges)
        if let Surface::Plane(_) = self { return [x,y] }
        let u = if x == 0. && y == 0. { 0. } else { wrap(y.datan2(x)) };
        let rho = x.dhypot(y);
        match self {
            Surface::Extrusion(_,c) | Surface::Revolution(_,c) => return self.swept_inverse(p,&|q,_| Some(c.inverse(q))).expect("a swept curve"),
            Surface::Defined(_,d) => return d.inverse(p),
            Surface::BSpline(_,n) => return net_inverse(n,p),
            Surface::Affine(m) => return m.inverse(p),
            Surface::Offset(_,n,d) => return offset_foot(n,p,*d),
            Surface::Tube(f,c,_) => return tube_foot(f,c,p).0,
            _ => {}
        }
        match *self {
            Surface::Plane(_) => [x,y],
            Surface::Cylinder(..) => [u,z],
            // a cone's and a torus's meridians either side of the axis one curve running across it:
            // the foot on the nearer (`across`)
            Surface::Cone(..) | Surface::Torus(..) => self.meridian_foot(u,rho,z,self.across(rho,z)),
            Surface::Sphere(..) => [u,z.datan2(rho)],
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        }
    }
    /// How hard a point is to invert onto the surface: 0 a plane's (exact), 1 an analytic one's
    /// (a closed form; a sphere's, a cylinder's or a cone's affine image too), 2 the swept and fitted ones'
    /// and any other image's (searched). Of two curves for one edge, the one a face on the harder
    /// surface was built on is kept (`sew`), so its pcurve stays as built.
    pub(crate) fn inversion(&self) -> u8 {
        match self {
            Surface::Plane(_) => 0,
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => 1,
            Surface::Affine(m) => if m.quadric.is_some() { 1 } else { 2 },
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..)
                | Surface::Offset(..) | Surface::Tube(..) => 2,
        }
    }
    /// Whether the surface has an offset in closed form: the analytic kinds, not the swept and
    /// fitted ones nor an affine image (an ellipsoid's offset is no quadric).
    pub fn has_offset(&self) -> bool {
        !matches!(self,Surface::Affine(..) | Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..)
            | Surface::Defined(..) | Surface::Offset(..))
    }
    /// What stands `d` off this surface along its own normal (`S_u × S_v`), where its signed
    /// distance (`implicit`) is `d`, in closed form for the analytic kinds (`has_offset`): a
    /// surface — a plane moved, a radius grown or shrunk, a cone shrunk past its apex the cone of
    /// its own apex — or, where `d` takes a radius to nothing (within `tol`), what the surface is
    /// drawn about, which the offset closes onto (`Offset`): a cylinder's axis, a sphere's centre,
    /// a torus's middle circle.  `None` past that, where no point stands `d` off it, and for the
    /// kinds with no offset in closed form.
    #[doc(hidden)]
    pub fn offset(&self,d: f64,tol: f64) -> Option<Offset> {
        // a radius grown or shrunk by `d`: the surface of it, what it closes onto at nothing, or none
        let grown = |r: f64,made: &dyn Fn(f64) -> Surface,closed: Offset| {
            if (r+d).abs() <= tol { Some(closed) } else { (r+d > 0.).then(|| Offset::Surface(made(r+d))) }
        };
        match *self {
            Surface::Plane(f) => Some(Offset::Surface(Surface::Plane(Frame {o:add(f.o,scale(f.z,d)),..f}))),
            Surface::Cylinder(f,r) => grown(r,&|r| Surface::Cylinder(f,r),Offset::Curve(Curve::Line {p:f.o,d:f.z})),
            Surface::Cone(f,r,a) => {
                // implicit (ρ − r) cos α − z sin α = d is the cone of radius r + d / cos α at `o`;
                // where that is none or less, the same sheet placed at its own apex, where the
                // radius `r + z tan α` is nothing
                let r = r+d/a.dcos();
                let tan = a.dtan();
                if r > 0. { Some(Offset::Surface(Surface::Cone(f,r,a))) }
                else if tan.abs() > 1e-12 { Some(Offset::Surface(Surface::Cone(Frame {o:f.at([0.,0.,-r/tan]),..f},0.,a))) }
                else { None }
            }
            Surface::Sphere(f,r) => grown(r,&|r| Surface::Sphere(f,r),Offset::Point(f.o)),
            Surface::Torus(f,big,r) => grown(r,&|r| Surface::Torus(f,big,r),Offset::Curve(Curve::Circle(f,big))),
            // a tube's radius likewise, closing onto its curve
            Surface::Tube(f,ref c,r) => grown(r,&|r| Surface::Tube(f,c.clone(),r),Offset::Curve((**c).clone())),
            Surface::Affine(..) | Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..)
                | Surface::Defined(..) | Surface::Offset(..) => None,
        }
    }
    /// The parameters of `p`'s foot on a sheet carried on past its domain by its own polynomials
    /// (`Net::d2_continued`), where `inverse` holds it at the domain's edge; `inverse` for any other
    /// kind.
    pub(crate) fn continued_inverse(&self,p: V) -> Uv {
        match self { Surface::BSpline(_,n) => offset_foot(n,p,0.),Surface::Offset(_,n,d) => offset_foot(n,p,*d),s => s.inverse(p) }
    }
    /// Whether `parallel` reads the surface's offsets: in closed form, by its signed distance, or
    /// as the draft it is.
    pub fn has_parallel(&self) -> bool {
        matches!(self,Surface::BSpline(..) | Surface::Offset(..)) || self.has_offset() || self.swept_spline().is_some()
            || matches!(self,Surface::Revolution(..)) && self.has_normal_moved()
            || matches!(self,Surface::Defined(_,d) if d.has_parallel())
    }
    /// **What stands `d` off the surface, exactly, whatever its kind**: `offset`, in closed form,
    /// else a sheet's offset read by its signed distance (`Surface::Offset`), its points and
    /// partials from the sheet's own and its second partials (an offset's offset by the sum) — a
    /// spline or an ellipse swept along a line read as the sheet it is (`swept_net`), and a
    /// drafted curve's side as the draft it is (`drafts::Draft`: the blend of the curve's
    /// parallels moved on, exactly), and either curve turned as the surface its parallel turns.
    /// `None` where `offset` has none, where a draft's offset would fold, and for a kind whose
    /// second partials are not read (any other curve swept or turned, any other blend, a family's
    /// wall, an image).
    pub fn parallel(&self,d: f64,tol: f64) -> Option<Offset> {
        match self {
            Surface::BSpline(f,n) => Some(Offset::Surface(Surface::Offset(*f,n.clone(),d))),
            Surface::Offset(f,n,e) => Some(Offset::Surface(Surface::Offset(*f,n.clone(),e+d))),
            Surface::Extrusion(_,c) if c.defined::<PlaneParallel>().is_some() => self.normal_moved(d).map(Offset::Surface),
            // a surface of revolution's offset is itself one, its generatrix the profile's
            // parallel in the meridian plane (`normal_moved`): the normal lies in that plane
            // (past the axis, or where the profile curves tighter than `d`, its points stand nearer the
            // surface than `d` in places alone: read there by the ball, `fillet::within_reach`)
            Surface::Revolution(..) => self.normal_moved(d).map(Offset::Surface),
            Surface::Extrusion(f,_) => self.swept_net().map(|n| Offset::Surface(Surface::Offset(*f,Arc::new(n),d))),
            // a definition's own (a draft's offset is a draft, `drafts::Draft`)
            Surface::Defined(f,s) => s.parallel(f,d).map(Offset::Surface),
            s => s.offset(d,tol),
        }
    }
    /// **The surface whose point at `(u, v)` is this one's moved `d` along its unit normal there**,
    /// `S(u, v) + d N(u, v)` over the same parameters (`N` along `S_u × S_v`): what a face moved
    /// along its normal lies on with its own pcurves (`offset::carried_sweep`), the promise
    /// `parallel` does not make (an ellipse swept along a line is read there over its rational
    /// spline's parameter, and a cone's offset there keeps its frame, shifting `v`). A plane
    /// moved; a cylinder's, a sphere's or a torus's radius grown; a cone placed `d sin α` back
    /// along its axis with its radius there grown by `d cos α` — the generator through `u` carried
    /// along its own normal, `v` kept, its radius at the origin less than nothing where the
    /// origin falls past the moved apex (a face on it stays on the nappe its parameters reach);
    /// a sheet's offset (`Surface::Offset`); a spline or an ellipse swept along a line or turned
    /// about an axis its profile's parallel swept or turned the same way (`plane_parallel`), the
    /// normal lying in the profile's plane; a drafted curve's side the draft it is, moved
    /// (`drafts::Draft`). `None` where a radius reaches nothing, and for any
    /// other kind.
    pub fn normal_moved(&self,d: f64) -> Option<Surface> {
        if !self.has_normal_moved() { return None }
        match *self {
            Surface::Cone(f,r,a) => {
                // `N = cos α ρ̂ − sin α z`, the same along each generator
                let (sa,ca) = a.dsin_cos();
                Some(Surface::Cone(Frame {o:f.at([0.,0.,-d*sa]),..f},r+d*ca,a))
            }
            // the normal lies in the profile's plane: `C' × z` on a curve swept along `z`, `y × C'`
            // on one turned about it, standing in the half-plane of `x`
            Surface::Extrusion(f,ref c) => PlaneParallel::moved_by(c,f.z,d).map(|c| Surface::Extrusion(f,Arc::new(c))),
            Surface::Revolution(f,ref c) => PlaneParallel::moved_by(c,scale(f.y,-1.),d).map(|c| Surface::Revolution(f,Arc::new(c))),
            // the rest as `parallel` reads them, a radius taken to nothing none
            _ => self.parallel(d,0.).and_then(Offset::surface),
        }
    }
    /// Whether `normal_moved` reads the surface moved along its normal with its parameters kept:
    /// the analytic kinds but the affine image, a sheet and its offset, a spline or an ellipse swept
    /// along a line or turned, and either's parallel, and a drafted curve's side.
    pub(crate) fn has_normal_moved(&self) -> bool {
        match self {
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)
                | Surface::BSpline(..) | Surface::Offset(..) | Surface::Tube(..) => true,
            Surface::Extrusion(_,c) | Surface::Revolution(_,c) => matches!(**c,Curve::BSpline(_) | Curve::Ellipse(..))
                || c.defined::<PlaneParallel>().is_some(),
            // (the one definition with an offset of its own, a draft, keeps its parameters)
            Surface::Defined(_,d) => d.has_parallel(),
            Surface::Affine(..) => false,
        }
    }
    /// The curve a spline or an ellipse swept along a line (`Extrusion`) is swept from, as a spline:
    /// an ellipse its rational one, the unit circle's whole turn stretched and placed (its parameter
    /// meeting the angle at its knots only, and read round as a periodic spline is,
    /// `BSpline::looped`). `None` for any other kind.
    fn swept_spline(&self) -> Option<super::nurbs::BSpline> {
        let Surface::Extrusion(_,c) = self else { return None };
        match **c {
            Curve::BSpline(ref b) => Some((**b).clone()),
            Curve::Ellipse(g,a,b) => {
                let spline = super::nurbs::ellipse_arc(&g,a,b,[0.,TAU]);
                Some(spline.looped().unwrap_or(spline))
            }
            _ => None,
        }
    }
    /// **A spline or an ellipse swept along a line as the sheet it is, exactly**: its spline's poles
    /// (`swept_spline`) carried each way along the sweep, one straight span in `v` as long each way
    /// as the curve is wide, `v` the sweep's own. A foot past that span is read on the line it lies
    /// on (`continued_foot`), so the sheet is the whole swept surface, however long. `None` for any
    /// other kind.
    fn swept_net(&self) -> Option<super::nurbs::Net> {
        let (Surface::Extrusion(f,_),Some(b)) = (self,self.swept_spline()) else { return None };
        let reach = diagonal(hull(b.poles.iter().copied())).max(f64::MIN_POSITIVE);
        // (a spline that ends run on along its tangents, as the extrusion is, `run_on`)
        let b = b.run_on(reach);
        let net = super::nurbs::Net::of(b.degree,1,b.knots.clone(),vec![-reach,-reach,reach,reach],b.poles.iter().map(|&p| vec![add(p,scale(f.z,-reach)),add(p,scale(f.z,reach))]).collect(),b.weights.as_ref().map(|w| w.iter().map(|&w| vec![w,w]).collect()));
        net.check().ok().map(|_| net)
    }
    /// **A sheet as one exact net over its own parameters, run on past its edges**: a spline or an
    /// ellipse swept along a line (`swept_net`), or a B-spline sheet run on along its tangents past
    /// each edge as far as its poles are wide (`Net::run_on`), so it reaches past what lies near it
    /// either way; and how far off that net's sheet it stands along its normal, nothing for a
    /// sheet itself and its distance for a sheet's offset, whose net run on is what the offset is
    /// off past its own edges. `None` for any other kind, and for a sheet not clamped.
    pub(crate) fn sheet_net(&self) -> Option<(super::nurbs::Net,f64)> {
        match self {
            Surface::Extrusion(..) => self.swept_net().map(|n| (n,0.)),
            Surface::BSpline(_,n) => run_on_net(n).map(|n| (n,0.)),
            Surface::Offset(_,n,d) => run_on_net(n).map(|n| (n,*d)),
            _ => None,
        }
    }
    /// `offset` where only a surface will do (a leg's meeting, a ball's spine against a wall),
    /// refused saying why: `what` is wider than `face` holds past where the offset closes, and as
    /// wide as it where the offset closes onto what the surface is drawn about, which nothing is
    /// built against yet.
    pub(crate) fn offset_surface(&self,d: f64,tol: f64,what: &str,face: &str) -> Result<Surface,KernelError> {
        let onto = match self.offset(d,tol) {
            Some(Offset::Surface(s)) => return Ok(s),
            Some(Offset::Curve(Curve::Line {..})) => "its axis",
            Some(Offset::Curve(_)) => "its middle circle",
            Some(Offset::Point(_)) => "its centre",
            None => return Err(KernelError::failed(format!("{what} is wider than {face} holds"))),
        };
        Err(KernelError::failed(format!("{what} is as wide as {face} holds: its offset closes onto {onto}, which nothing is built against yet")))
    }
    /// A signed distance whose zero set is the surface (for a cone, the one sheet `ρ ≥ 0` its
    /// parameters reach), positive on the side its normal points to: exact for the plane,
    /// cylinder, sphere and torus, and for an affine image of a sphere or a cylinder (the distance
    /// to its foot, `affine::ellipsoid_foot`). A cone's is the distance to its generating line in the
    /// meridian half-plane; any other affine image's the distance to its foot found by Newton; a swept curve's the distance to the tangent line at its foot, which runs on past
    /// the curve's ends; a loft face's the distance along the normal at its nearest point, clamped
    /// to the patch. Off a finite patch those extensions have zeros of their own, which is why
    /// `query::curve_surface` keeps a swept surface's root only where the surface is.
    pub fn implicit(&self,p: V) -> f64 {
        if let Some((d,_)) = self.swept_side(p) { return d }
        let [x,y,z] = self.frame().local(p);
        let rho = x.dhypot(y);
        match *self {
            Surface::Plane(_) => z,
            Surface::Cylinder(_,r) => rho-r,
            Surface::Cone(_,r,a) => { let (sa,ca) = a.dsin_cos(); (rho-r)*ca-z*sa }
            Surface::Sphere(_,r) => rho.dhypot(z)-r,
            Surface::Torus(_,big,r) => (rho-big).dhypot(z)-r,
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        }
    }
    /// For a swept curve, the signed distance from `p` to the curve in the section through it —
    /// the distance to the tangent line at the foot, as a cone's is to its generator — and that
    /// distance's gradient.
    fn swept_side(&self,p: V) -> Option<(f64,V)> {
        match self {
            Surface::Extrusion(f,c) => {
                let [x,y,_] = f.local(p);
                let t = c.inverse(f.at([x,y,0.]));
                let loc = |q: V| { let l = f.local(q); [l[0],l[1]] };
                let dir = |d: V| { let l = f.dir_local(d); [l[0],l[1]] };
                // the section's (x, y) is right-handed about z, so S_u × z is the tangent turned clockwise
                let (d,n) = plane_side(c,t,[x,y],&loc,&dir);
                Some((d,f.dir([n[0],n[1],0.])))
            }
            Surface::Revolution(f,c) => {
                let [x,y,z] = f.local(p);
                let rho = x.dhypot(y);
                let t = c.inverse(f.at([rho,0.,z]));
                let loc = |q: V| { let l = f.local(q); [l[0],l[2]] };
                let dir = |d: V| { let l = f.dir_local(d); [l[0],l[2]] };
                // in (ρ, z) the normal S_u × S_v is the tangent turned clockwise, as for a plane in (x, y)
                let (d,n) = plane_side(c,t,[rho,z],&loc,&dir);
                let radial = if rho > 0. { [x/rho,y/rho] } else { [1.,0.] };
                Some((d,f.dir([n[0]*radial[0],n[0]*radial[1],n[1]])))
            }
            // a loft's face, a family's wall: the distance along the normal at the nearest point of
            // the patch — or, where the normal is not defined there (an edge's tangent vanishing),
            // the normal a step toward the middle of its domain, and failing that the direction to
            // the point itself
            Surface::Defined(_,d) => {
                // (its continuation's, where the definition reads it: as an extrusion's and a
                // revolution's above, smooth past the patch's edges)
                if let Some(side) = d.side(p) { return Some(side) }
                Some(patch_side(p,d.foot(p),d.domain(),&|uv| d.d1(uv)))
            }
            // a B-spline sheet likewise, toward the middle of its domain
            Surface::BSpline(_,n) => Some(patch_side(p,net_inverse(n,p),n.domain(),&|[u,v]| n.d1(u,v))),
            Surface::Affine(m) => Some(m.side(p)),
            // the sheet's distance on its continuation (`offset_foot`) less `d`, its gradient the
            // sheet's normal there
            Surface::Offset(_,n,d) => Some(offset_side(n,p,*d,offset_jet(n,p,*d))),
            // the distance from its spine less its radius, exactly (`tube_foot`)
            Surface::Tube(f,c,r) => { let (_,l,g) = tube_foot(f,c,p); Some((l-r,g)) }
            _ => None,
        }
    }
    /// `implicit` and `gradient` at `p`, read together: a numerical foot (a sheet's, an image's)
    /// found once for both.
    pub fn side(&self,p: V) -> (f64,V) { self.swept_side(p).unwrap_or_else(|| (self.implicit(p),self.gradient(p))) }
    /// **`side` read on the layer of a sheet `hint` stands on**: on a B-spline sheet the foot by
    /// Newton's method from `hint` (`net_newton`), so where the sheet comes back near itself the
    /// distance is to the layer the hint's foot is on and not to the nearest; on an offset one the
    /// sheet's foot carried from `hint` likewise (`continued_jet`), kept as the thread's last, so what
    /// is read next at the point (`bend`) is of that layer too; on any other surface, or where
    /// Newton's method does not settle, `side`.
    pub(crate) fn side_from(&self,p: V,hint: Option<Uv>) -> (f64,V) {
        if let (Surface::BSpline(_,n),Some(h)) = (self,hint) {
            if let Some((uv,[x,xu,xv,..])) = net_foot(n,p,h) { return patch_side_at(p,uv,(x,xu,xv),n.domain(),&|[u,v]| n.d1(u,v)) }
        }
        if let (Surface::Offset(_,n,d),Some(h)) = (self,hint) {
            if let Some(foot) = continued_jet(n,p,h) {
                crate::util::warm::put(crate::util::warm::Kind::Net,crate::util::warm::key(&n.kept().own),foot.0,[f64::NAN;3]);
                return offset_side(n,p,*d,foot)
            }
        }
        self.side(p)
    }
    /// A point's foot on a B-spline sheet, or on the one an offset is of (`offset_search`), searched
    /// cold (`net_search`: a function of the point alone); none on any other surface.
    pub(crate) fn sheet_foot(&self,p: V) -> Option<Uv> {
        match self {
            Surface::BSpline(_,n) => Some(net_search(n,p,false)),
            Surface::Offset(_,n,d) => offset_search(n,p,*d),
            _ => None,
        }
    }
    /// Whether the surface is a patch over a domain with an edge — a curve's swept or turned, a
    /// loft's, a sheet, a family's wall, or an image of one — whose inverse takes a point off it
    /// onto its rim, and whose signed distance runs on past that rim along its extension.
    pub(crate) fn bounded(&self) -> bool {
        match self {
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..) => true,
            Surface::Affine(m) => m.of.bounded(),
            _ => false,
        }
    }
    /// Whether no closed form says where a meeting with it may lie: a sheet, a family's wall, or an
    /// image of one.
    pub(crate) fn sheet(&self) -> bool {
        match self { Surface::BSpline(..) | Surface::Offset(..) => true,Surface::Defined(_,d) => d.sheet(),Surface::Affine(m) => m.of.sheet(),_ => false }
    }
    /// Whether `inverse` is the nearest point, not only a foot of the normal: the plane, the
    /// cylinder, the cone, the sphere and the torus, and the image of a sphere, a cylinder or a cone.
    /// (Any other image's is too, and a sheet's and a swept section's, searched for:
    /// `affine::Mapped::inverse`, `net_search`, `blend::Blend::inverse`; this says the closed forms.)
    pub fn nearest_foot(&self) -> bool {
        match self {
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => true,
            Surface::Affine(m) => m.quadric.is_some(),
            _ => false,
        }
    }
    /// The gradient of `implicit` (unit length wherever the surface's normal is defined).
    pub fn gradient(&self,p: V) -> V {
        if let Some((_,g)) = self.swept_side(p) { return g }
        let f = self.frame();
        let [x,y,z] = f.local(p);
        let rho = x.dhypot(y);
        let radial = if rho > 0. { [x/rho,y/rho,0.] } else { [1.,0.,0.] };
        let l = match *self {
            Surface::Plane(_) => [0.,0.,1.],
            Surface::Cylinder(..) => radial,
            Surface::Cone(_,_,a) => { let (sa,ca) = a.dsin_cos(); [radial[0]*ca,radial[1]*ca,-sa] }
            Surface::Sphere(..) => { let d = rho.dhypot(z); if d > 0. { [x/d,y/d,z/d] } else { [0.,0.,1.] } }
            Surface::Torus(_,big,_) => {
                let (dr,dz) = (rho-big,z);
                let d = dr.dhypot(dz);
                if d > 0. { [radial[0]*dr/d,radial[1]*dr/d,dz/d] } else { [0.,0.,1.] }
            }
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..) | Surface::Defined(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        };
        f.dir(l)
    }
    /// **The surface's normal curvature at `p` along the unit tangent `t`** (#1034): `n · C''` for
    /// a curve on it through `p` at unit speed along `t`, `n` the unit gradient of `implicit` there
    /// (`n`, given: what `side` read). On the plane, cylinder, cone, sphere and torus it is
    /// `−tᵀ ∇²f t`, the Hessian of their signed distance `f` in closed form (`f`'s gradient is
    /// unit, so `n · C'' = −tᵀ ∇²f t` by differentiating `∇f(C) · C' = 0`); on any other, the
    /// second fundamental form at `p`'s foot, `n · (S_uu u'² + 2 S_uv u'v' + S_vv v'²)` with
    /// `t = S_u u' + S_v v'` (`geom::second`'s rates). `None` on an axis or a centre, where the
    /// distance has no second derivative.
    pub(crate) fn bend(&self,p: V,t: V,n: V) -> Option<f64> {
        let f = self.frame();
        let [x,y,z] = f.local(p);
        let l = f.dir_local(t);
        let rho = x.dhypot(y);
        // `tᵀ ∇²ρ t`, `ρ` the distance from the axis: `(|t|² − t_z² − (t·e)²)/ρ`, `e` the radial
        let radial = || -> Option<(f64,f64)> {
            (rho > 0.).then(|| { let te = (l[0]*x+l[1]*y)/rho; ((l[0]*l[0]+l[1]*l[1]-te*te)/rho,te) })
        };
        let hessian = match *self {
            Surface::Plane(_) => 0.,
            Surface::Cylinder(..) => radial()?.0,
            Surface::Cone(_,_,a) => a.dcos()*radial()?.0,
            Surface::Sphere(..) => {
                let d = rho.dhypot(z);
                if !(d > 0.) { return None }
                let along = (l[0]*x+l[1]*y+l[2]*z)/d;
                (dot(l,l)-along*along)/d
            }
            Surface::Torus(_,big,_) => {
                let (h,te) = radial()?;
                let dr = rho-big;
                let d = dr.dhypot(z);
                if !(d > 0.) { return None }
                let m = (dr*te+z*l[2])/d;
                dr/d*h+(te*te+l[2]*l[2]-m*m)/d
            }
            _ => {
                let uv = self.inverse(p);
                let (_,su,sv) = self.d1(uv);
                let [du,dv] = solved(su,sv,t);
                let (suu,suv,svv) = second(self,uv);
                let c = add(add(scale(suu,du*du),scale(suv,2.*du*dv)),scale(svv,dv*dv));
                let k = dot(n,c);
                return k.is_finite().then_some(k)
            }
        };
        Some(-hessian)
    }
    /// The length over which the surface turns appreciably, for sampling a curve against it
    /// (infinite for a plane).
    pub fn feature(&self) -> f64 {
        match *self {
            Surface::Plane(_) => f64::INFINITY,
            Surface::Cylinder(_,r) | Surface::Sphere(_,r) | Surface::Torus(_,_,r) => r,
            Surface::Affine(ref m) => m.feature(),
            Surface::Cone(_,r,_) => r.max(f64::MIN_POSITIVE),
            Surface::Extrusion(_,ref c) | Surface::Revolution(_,ref c) => least_radius(c),
            Surface::Defined(_,ref d) => d.feature(),
            // a length a sheet turns over: a sixteenth of its poles' spread (an offset's the
            // sheet's: the spread is no radius of curvature to take `d` from)
            Surface::BSpline(_,ref n) | Surface::Offset(_,ref n,_) => (net_size(n)/16.).max(f64::MIN_POSITIVE),
            // round the tube, or along a curve bending tighter
            Surface::Tube(_,ref c,r) => { let bend = tube_bend(c); if bend > 0. { r.min(bend) } else { r } }
        }
    }
    /// `feature` at the point `p`: a cone's radius of curvature there, not the radius at its frame's
    /// origin, which is nothing where that origin is the apex and says nothing of `p` elsewhere.
    pub(crate) fn feature_at(&self,p: V) -> f64 {
        let Surface::Cone(f,_,half) = *self else { return self.feature() };
        let c = sub(p,f.o);
        norm(sub(c,scale(f.z,dot(c,f.z))))/half.dcos().abs().max(crate::util::part::LENGTH_NOUGHT)
    }
    /// `feature` within the box `[lo, hi]`: a cone's least radius of curvature there, `ρ / cos α`
    /// at its least radius `ρ` in the box (the radius at its frame's origin says nothing of the
    /// box, and is nothing where that origin is the apex), never less than `feature`'s.
    pub fn feature_within(&self,lo: V,hi: V) -> f64 {
        let Surface::Cone(f,_,a) = *self else { return self.feature() };
        let c = sub(scale(add(lo,hi),0.5),f.o);
        let rho = norm(sub(c,scale(f.z,dot(c,f.z))))-0.5*crate::util::space::distance(lo,hi);
        self.feature().max(rho/a.dcos().abs().max(1e-12))
    }
    pub fn moved(&self,m: &Rigid) -> Surface {
        match *self {
            Surface::Plane(f) => Surface::Plane(f.moved(m)),
            Surface::Cylinder(f,r) => Surface::Cylinder(f.moved(m),r),
            Surface::Cone(f,r,a) => Surface::Cone(f.moved(m),r,a),
            Surface::Sphere(f,r) => Surface::Sphere(f.moved(m),r),
            Surface::Affine(ref a) => Surface::Affine(Arc::new(super::affine::Mapped::new(
                a.map.then(&super::affine::Affine::of_rigid(m)),a.of.clone()))),
            Surface::Offset(f,ref n,d) => Surface::Offset(f.moved(m),Arc::new(net_moved(n,m)),d),
            Surface::Torus(f,big,r) => Surface::Torus(f.moved(m),big,r),
            Surface::Tube(f,ref c,r) => Surface::Tube(f.moved(m),Arc::new(c.moved(m)),r),
            Surface::Extrusion(f,ref c) => Surface::Extrusion(f.moved(m),Arc::new(c.moved(m))),
            Surface::Revolution(f,ref c) => Surface::Revolution(f.moved(m),Arc::new(c.moved(m))),
            Surface::Defined(f,ref d) => Surface::Defined(f.moved(m),d.moved(m)),
            Surface::BSpline(f,ref n) => Surface::BSpline(f.moved(m),Arc::new(net_moved(n,m))),
        }
    }
    /// **The surface reflected by the improper motion `m`** (#578), placed right-handed again
    /// (`Frame::rehanded`): a plane and a B-spline sheet by their normal, an extrusion by its `y`
    /// (its section's frame, which no parameter reads), and a surface of revolution by its `y`,
    /// which runs its `u` the other way — whether it does is returned beside it, so a face's
    /// pcurves follow.  A blend is its edges and its carry reflected, and a family's wall of
    /// lines, rounds or splines its numbers. Refused for a wall that poses a tool's curve or surface.
    pub fn reflected(&self,m: &Rigid) -> Result<(Surface,bool),KernelError> {
        let turned = |f: Frame| f.moved(m).rehanded(true);
        Ok(match *self {
            Surface::Plane(f) => (Surface::Plane(f.moved(m).rehanded(false).0),false),
            Surface::Cylinder(f,r) => { let (f,flip) = turned(f); (Surface::Cylinder(f,r),flip) }
            Surface::Cone(f,r,a) => { let (f,flip) = turned(f); (Surface::Cone(f,r,a),flip) }
            Surface::Sphere(f,r) => { let (f,flip) = turned(f); (Surface::Sphere(f,r),flip) }
            // the reflection one more map, its parameters its preimage's still
            Surface::Affine(..) => (self.moved(m),false),
            Surface::Torus(f,big,r) => { let (f,flip) = turned(f); (Surface::Torus(f,big,r),flip) }
            Surface::Revolution(f,ref c) => {
                let (f,flip) = turned(f);
                (Surface::Revolution(f,Arc::new(c.reflected(m)?)),flip)
            }
            Surface::Extrusion(f,ref c) => (Surface::Extrusion(turned(f).0,Arc::new(c.reflected(m)?)),false),
            Surface::BSpline(..) => {
                let Surface::BSpline(f,net) = self.moved(m) else { unreachable!() };
                (Surface::BSpline(f.rehanded(false).0,net),false)
            }
            // its sheet's, which a reflection turns `S_u × S_v` about: the offset on the other side
            Surface::Offset(f,ref n,d) => (Surface::Offset(f.moved(m).rehanded(false).0,Arc::new(net_moved(n,m)),-d),false),
            // a conic's tube on its plane's frame, `y` turned (`rehanded`): the conic read the other way
            // round, so its point at `−u` is the reflection's at `u`, and with it the plane's normal
            // and the normal in the plane — the tube reflected over `(−u, v)`
            Surface::Tube(f,ref c,r) => {
                let (g,flip) = turned(f);
                let c = match **c {
                    Curve::Circle(h,big) if h == f => Curve::Circle(g,big),
                    Curve::Ellipse(h,a,b) if h == f => Curve::Ellipse(g,a,b),
                    ref other => return Err(KernelError::failed(format!("a tube about a {} not on its own frame is not reflected yet",other.kind()))),
                };
                (Surface::Tube(g,Arc::new(c),r),flip)
            }
            Surface::Defined(ref f,ref d) => d.reflected(f,m)?,
        })
    }
    /// Where, strictly inside `[a, b]` of parameter `k` (0 for u, 1 for v), the surface stops
    /// being smooth: its swept curve's knots.
    pub fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        match (self,k) {
            (Surface::Extrusion(_,c) | Surface::Tube(_,c,_),0) | (Surface::Revolution(_,c),1) => c.breaks(span),
            // a loft's edges break at their knots, each at its own fraction of `u`
            (Surface::BSpline(_,n) | Surface::Offset(_,n,_),k) => n.breaks(k,span),
            (Surface::Defined(_,d),k) => d.breaks(k,span),
            (Surface::Affine(m),k) => m.of.breaks(k,span),
            _ => vec![],
        }
    }
    /// Where, strictly inside `[a, b]` of parameter `k`, the surface's own marks say how it runs
    /// (`Curve::marks`): its swept curve's, else its breaks.
    pub(crate) fn marks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        match (self,k) {
            (Surface::Extrusion(_,c) | Surface::Tube(_,c,_),0) | (Surface::Revolution(_,c),1) => c.marks(span).into_iter().map(|m| m.0).collect(),
            (Surface::Affine(m),k) => m.of.marks(k,span),
            _ => self.breaks(k,span),
        }
    }
    /// **Where parameter `k` crosses a line the surface's curvature may jump across**: a net's
    /// knots, or a swept curve's, of multiplicity its degree less one or more
    /// (`nurbs::curvature_seams`). A sheet's offset, and the pipe about a curve, read the normal
    /// they stand off along, one derivative less smooth than what it is of, so theirs jumps at a
    /// knot of multiplicity one less: a cubic sheet's offset at every knot. An affine image's are
    /// its preimage's. None read for any other surface.
    pub(crate) fn curvature_seams(&self,k: usize) -> Vec<f64> {
        let of = |c: &Curve,order: usize| match c {
            Curve::BSpline(s) if !s.periodic => super::nurbs::jumps(&s.knots,s.degree,order),
            _ => Vec::new(),
        };
        match (self,k) {
            (Surface::Extrusion(_,c),0) | (Surface::Revolution(_,c),1) => of(c,2),
            (Surface::Tube(_,c,_),0) => of(c,3),
            (Surface::BSpline(_,n),k) => n.curvature_seams(k),
            (Surface::Offset(_,n,_),k) => n.jumps(k,3),
            (Surface::Affine(m),k) => m.of.curvature_seams(k),
            _ => Vec::new(),
        }
    }
    /// Whether the surface is one of revolution about its frame's `z` axis — every one but a swept
    /// curve's extrusion, a loft face, an affine image (an ellipsoid of revolution too) and the
    /// plane, which is one about its normal through any point.
    pub fn axis(&self) -> Option<(V,V)> {
        match self { Surface::Plane(_) | Surface::Affine(..) | Surface::Extrusion(..) | Surface::BSpline(..) | Surface::Defined(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,_ => { let f = self.frame(); Some((f.o,f.z)) } }
    }
}


/// How much longer one of a traced curve's chords may be than its neighbour's, and how far (the
/// cosine of the angle) the two may turn, for the parabola through their points to be read between
/// them (`Traced::between`).
const SMOOTH_RATIO: f64 = 8.;
const SMOOTH_COS: f64 = 0.95;
/// How far two surfaces' distances from a point may differ, as a part of the larger, for one move
/// along their shared normal to put it on both (`Traced::projected`).
const SHARED: f64 = 0.1;

/// Two surfaces' intersection with no closed form, traced: points on both, in order, and a
/// parameter running evenly along its length, its `m` stretches over `[0, m]` (#1034, `traced`:
/// each point where the length run to it puts it, `parameter_of`) — `C(t)` within a stretch is the
/// curve read smoothly over it (a quintic of the arc length through both its points with the
/// meeting's tangent and curvature there) or, where a stretch has no such reading (beside a touch,
/// or turning sharply), the parabola through them and a neighbour (`between`) — pulled onto both
/// surfaces by Newton, so the curve is on both to rounding wherever it is read. Its rates are the
/// meeting's own at that point (`d1`, `d2`). A closed trace ends where it began (its last point is
/// its first). What it reads at its points is read once, when first asked (`read`); a trace moved
/// or mapped from another keeps that one's parameters at its points (`carried`). Each sheet is
/// read on the layer of the foot of the point nearest where it is read (`feet`, `at`).
#[derive(Clone)]
pub struct Traced {
    pub a: Surface,pub b: Surface,pub pts: Vec<V>,pub closed: bool,
    /// Whether it is a march's still to be fitted, and is read as the march read (`Traced::fitting`).
    fitting: bool,
    carried: Option<Arc<Vec<f64>>>,read: std::sync::OnceLock<Arc<super::traced::Read>>,
    /// Its points' feet on its sheets, read once (`Traced::feet`).
    feet: Feet,
    /// Each chord's sag at its middle, read once where asked (`Traced::sag`).
    sags: std::sync::OnceLock<Vec<std::sync::OnceLock<f64>>>,
    /// Its number, by which its points are found again (`util::warm::traced`).
    own: crate::util::warm::Own,
}

/// **A traced curve's points' feet on its B-spline sheets and their offsets** (`Traced::feet`), read once and kept
/// beside it: a function of the curve alone, so two curves are alike whatever either holds.
#[derive(Clone,Debug,Default)]
pub(crate) struct Feet(std::sync::OnceLock<Vec<[Option<Uv>;2]>>);

impl PartialEq for Traced {
    fn eq(&self,o: &Traced) -> bool {
        // (its points first: two traces of one pair of surfaces differ there, and the surfaces are nets)
        std::ptr::eq(self,o) || self.pts == o.pts && self.closed == o.closed && self.carried == o.carried && self.a == o.a && self.b == o.b
    }
}

impl std::fmt::Debug for Traced {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.debug_struct("Traced").field("a",&self.a).field("b",&self.b).field("pts",&self.pts).field("closed",&self.closed)
            .finish()
    }
}

impl Traced {
    /// The meeting of `a` and `b` through `pts`, closed where `closed` (its last point its first).
    pub fn new(a: Surface,b: Surface,pts: Vec<V>,closed: bool) -> Traced {
        Traced {a,b,pts,closed,fitting:false,carried:None,read:std::sync::OnceLock::new(),feet:Feet::default(),
            sags:std::sync::OnceLock::new(),own:Default::default()}
    }
    /// **This trace while a cubic is fitted to it** (`ssi::fitted`), its points between those traced
    /// guessed and pulled onto its surfaces as its march's steps were: never along the normal the two
    /// share where they all but touch (`projected`), the march having ended where it could not step on.
    pub(crate) fn fitting(mut self) -> Traced { (self.fitting,self.own) = (true,Default::default()); self }
    /// This trace as the curve it is, no cubic being fitted to it.
    pub(crate) fn kept(mut self) -> Traced { (self.fitting,self.own) = (false,Default::default()); self }
    /// **The trace `from` carried onto `a` and `b`, its points to `pts`** (moved, reflected or
    /// mapped point for point): its parameter at each point `from`'s, so what was placed on `from`
    /// by its parameter is where it was on this (`traced::read`).
    pub(crate) fn carried(a: Surface,b: Surface,pts: Vec<V>,from: &Traced) -> Traced {
        let at = (pts.len() == from.pts.len() && pts.len() >= 2).then(|| Arc::new(from.read().at.clone()));
        Traced {a,b,pts,closed:from.closed,fitting:from.fitting,carried:at,read:std::sync::OnceLock::new(),feet:Feet::default(),
            sags:std::sync::OnceLock::new(),own:Default::default()}
    }
    /// The meeting of `a` and `b` through `pts` with its parameters at them, `at` (`carried_at`): a
    /// carried trace as it was written.
    pub(crate) fn placed(a: Surface,b: Surface,pts: Vec<V>,closed: bool,at: Vec<f64>) -> Traced {
        Traced {carried:Some(Arc::new(at)),..Traced::new(a,b,pts,closed)}
    }
    /// The parameters at its points a trace was carried with (`Traced::carried`), none where it laid
    /// its own.
    pub(crate) fn carried_at(&self) -> Option<&[f64]> { self.carried.as_deref().map(Vec::as_slice) }
    fn segments(&self) -> usize { self.pts.len()-1 }
    /// **How far the curve stands off its chord `i` at the chord's middle**, read once and kept.
    fn sag(&self,i: usize) -> f64 {
        let sags = self.sags.get_or_init(|| (0..self.segments()).map(|_| std::sync::OnceLock::new()).collect());
        *sags[i].get_or_init(|| {
            let (a,b) = (self.pts[i],self.pts[i+1]);
            crate::util::space::distance(self.at(self.parameter_at_index(i as f64+0.5)),crate::util::space::lerp(a,b,0.5))
        })
    }
    /// **The curve's parameter at its point `i`**: the length run along it to there, scaled so its
    /// `m` stretches run over `[0, m]` (#1034, `traced::read`).
    pub fn parameter_of(&self,i: usize) -> f64 { self.read().at[i] }
    /// The curve's parameter at the fractional index `x` of its points: point `⌊x⌋`'s, and the
    /// fraction on of the stretch after it (run on past either end of an open trace).
    pub fn parameter_at_index(&self,x: f64) -> f64 {
        let m = self.segments();
        let (turns,x) = if self.closed { ((x/m as f64).floor(),x.rem_euclid(m as f64)) } else { (0.,x) };
        let i = (x.floor().max(0.) as usize).min(m-1);
        let r = self.read();
        turns*m as f64+r.at[i]+(x-i as f64)*r.span(i)
    }
    /// The fractional index of its points at the curve's parameter `t`: the stretch holding it and
    /// the fraction of it there (`locate`), a turn of a closed trace counted as its `m` points.
    pub(crate) fn index_at(&self,t: f64) -> f64 {
        let m = self.segments() as f64;
        let turns = if self.closed { (t/m).floor() } else { 0. };
        let (i,f) = self.locate(t);
        turns*m+i as f64+f
    }
    /// **Its points strictly inside `[a, b]`**, each with its parameter there (a closed trace's
    /// round every turn the stretch reaches) and its index.
    pub(crate) fn points_within(&self,[a,b]: [f64;2]) -> Vec<(f64,usize)> {
        let (a,b) = (a.min(b),a.max(b));
        let m = self.segments();
        let at = &self.read().at;
        // (the parameters rise along the points: the run between `a` and `b` found by halving)
        let inside = |lo: f64,hi: f64| at.partition_point(|&x| x <= lo)..at.partition_point(|&x| x < hi);
        if !self.closed { return inside(a,b).map(|j| (at[j],j)).collect() }
        let mf = m as f64;
        let mut out = Vec::new();
        for turn in (a/mf).floor() as i64..=(b/mf).floor() as i64 {
            let base = turn as f64*mf;
            out.extend(inside(a-base,b-base).filter(|&j| j < m).map(|j| (base+at[j],j)));
        }
        out
    }
    /// What it reads at its points, once (`traced::read`).
    pub(crate) fn read(&self) -> &super::traced::Read { self.read.get_or_init(|| Arc::new(super::traced::read(self))) }
    /// The point of both surfaces nearest `q`, by minimum-norm Newton steps, and for a trace that is
    /// itself the curve along their shared normal where they all but touch.
    pub fn project(&self,q: V) -> V { self.projected(q,[None,None]).0 }
    /// `project`, each sheet's distance read on the layer of its foot `hint` (`Surface::side_from`),
    /// and the two surfaces' gradients at the point it settles on (read again there only where its
    /// last step moved it after they were read).
    pub(crate) fn projected(&self,q: V,hint: [Option<Uv>;2]) -> (V,(V,V)) {
        let side = |p: V| (self.a.side_from(p,hint[0]),self.b.side_from(p,hint[1]));
        // settled once both distances are at the rounding of the coordinates, a step stops moving,
        // or the distances stop falling (a sheet's are read through a numerical foot, whose noise
        // is above the coordinates' rounding): the nearest iterate, never the unprojected point —
        // at the noise, not short of it, since a touch's `d1` differences two projections
        let settled = 4.*f64::EPSILON*(1.+crate::util::space::norm(q));
        let mut p = q;
        let mut best: (f64,V,Option<(V,V)>) = (f64::INFINITY,q,None);
        for _ in 0..50 {
            let ((fa,ga),(fb,gb)) = side(p);
            let off = fa.abs().max(fb.abs());
            if off >= best.0 { break }
            best = (off,p,Some((ga,gb)));
            if off <= settled { break }
            // (where the two all but touch their normals are one to rounding, and the way onto both
            // is along it, by the mean of the two distances: the point was left where it was guessed,
            // 2e-7 off at a sine of 7e-5. Only where the two ask for one move: where they do not the
            // surfaces stand apart there, as beside a touch short by a few tolerances, and the mean is
            // off both. And only for a trace that is itself the curve: a march's probe has no points
            // and is to be told it can stand on none there — a round's spine led on past where its
            // sides come tangent, a thicker hull's well was refused — and one being fitted is read as
            // its march was, or the stubs a march left beside a touch run on along it)
            let shared = || {
                if self.pts.is_empty() || self.fitting { return None }
                let way = if dot(ga,gb) < 0. { -1. } else { 1. };
                if (fa-way*fb).abs() > SHARED*off { return None }
                let n = add(ga,scale(gb,way));
                let step = scale(n,(fa+way*fb)/dot(n,n));
                step.iter().all(|x| x.is_finite()).then_some(step)
            };
            let Some(step) = crate::util::roots::least_norm_step(&[ga,gb],&[fa,fb]).or_else(shared) else { break };
            p = sub(p,step);
            if crate::util::space::norm(step) <= settled { best = (best.0,p,None); break }
        }
        let p = best.1;
        (p,best.2.unwrap_or_else(|| { let ((_,ga),(_,gb)) = side(p); (ga,gb) }))
    }
    /// `C`: the guess at `t` pulled onto both surfaces, **on the layers its points are on**: each
    /// sheet's distance read from the foot of the curve's point nearest `t` (`feet`, `side_from`).
    /// Read from the thread's last foot on the sheet (`Surface::side`), a point beside a swept
    /// sheet's double curve, its two layers some 1e-5 apart there, was pulled onto whichever layer
    /// the thread had read last: on the crossed tori, after a mesh of the solid, a meeting's end
    /// stood 1.3e-5 off its vertex and its pcurve was inverted onto the other layer, and the
    /// Boolean's face took in a strip of the sheet inside the solid (the union 3e-4 off), or the
    /// Boolean refused, as the order its cores read in fell. Read from a cold search's foot, or the
    /// nearest's, a chord's point beside the double curve went onto the other layer wherever that
    /// was nearer, and every Boolean refused.
    pub(crate) fn at(&self,t: f64) -> V {
        let [x,y,z,..] = crate::util::warm::traced(&self.own,false,t,|| {
            let [x,y,z] = self.projected(self.guess(t),self.hint(t)).0;
            [x,y,z,0.,0.,0.]
        });
        [x,y,z]
    }
    /// The feet `at` reads each sheet from at `t`: those of the point nearest it along its stretch.
    pub(crate) fn hint(&self,t: f64) -> [Option<Uv>;2] {
        let (i,f) = self.locate(t);
        self.feet().get(if f <= 0.5 { i } else { i+1 }).copied().unwrap_or([None,None])
    }
    /// **Each of its points' feet on its B-spline sheets and their offsets, on the layer the march put
    /// it on** (an offset by more than its sheet's radius folds over itself, and the sheet's foot nearest
    /// a point of it is another layer's: read from that, a meeting of two such offsets began 0.25 off
    /// its own first point, and jumped as far between its third and its fourth): the
    /// march held each point to its sheets from the last one's foot, so each foot is Newton's from
    /// the last one's where that lands on the point (within a millionth of its size), and searched
    /// (`Surface::sheet_foot`) where it does not; then back from the end, a searched foot replaced by
    /// the next one's carried back where that lands — so a point where the sheet's layers cross (a
    /// vertex on its double curve), where a search reads either, takes its neighbours' layer. A foot
    /// that lands on its point nowhere is none (`side_from` then reads `side`).
    pub(crate) fn feet(&self) -> &[[Option<Uv>;2]] {
        self.feet.0.get_or_init(|| {
            let sheets = [&self.a,&self.b];
            let lands = |s: &Surface,p: V,uv: Uv| crate::util::space::distance(s.point(uv),p) <= 1e-6*(1.+crate::util::space::norm(p));
            let newton = |s: &Surface,p: V,h: Uv| match s {
                Surface::BSpline(_,n) => net_newton(n,p,h),
                Surface::Offset(_,n,_) => continued_foot(n,p,h),
                _ => None,
            }.filter(|&uv| lands(s,p,uv));
            let mut out: Vec<[Option<Uv>;2]> = Vec::with_capacity(self.pts.len());
            let mut searched: Vec<[bool;2]> = Vec::with_capacity(self.pts.len());
            for (j,&p) in self.pts.iter().enumerate() {
                let (mut f,mut by) = ([None;2],[false;2]);
                for (k,s) in sheets.into_iter().enumerate() {
                    if !matches!(s,Surface::BSpline(..) | Surface::Offset(..)) { continue }
                    let carried = j.checked_sub(1).and_then(|i| out[i][k]).and_then(|h| newton(s,p,h));
                    f[k] = carried.or_else(|| { by[k] = true; s.sheet_foot(p).filter(|&uv| lands(s,p,uv)) });
                }
                out.push(f);
                searched.push(by);
            }
            for j in (0..self.pts.len().saturating_sub(1)).rev() {
                for (k,s) in sheets.into_iter().enumerate() {
                    if !searched[j][k] { continue }
                    if let Some(uv) = out[j+1][k].and_then(|h| newton(s,self.pts[j],h)) { out[j][k] = Some(uv) }
                }
            }
            out
        })
    }
    /// The stretch holding `t` and the fraction of it at `t` (past either end of an open trace, its
    /// end stretch's, run on).
    pub(crate) fn locate(&self,t: f64) -> (usize,f64) {
        let m = self.segments();
        let t = if self.closed { t.rem_euclid(m as f64) } else { t };
        let r = self.read();
        let i = r.at.partition_point(|&x| x <= t).clamp(1,m)-1;
        (i,(t-r.at[i])/r.span(i))
    }
    /// The point `at` pulls onto both surfaces, and its two rates in `t`: the stretch's smooth
    /// reading, or the parabola's (`traced::Read::guess`).
    pub(crate) fn guess_d2(&self,t: f64) -> (V,V,V) { let (i,f) = self.locate(t); self.read().guess(self,i,f) }
    /// The point `at` pulls onto both surfaces.
    pub(crate) fn guess(&self,t: f64) -> V { self.guess_d2(t).0 }
    /// **The curve's point on the plane `n·x = h` beside `q`, and its rate there per unit of `n·x`**
    /// (#798): Newton on both surfaces and the plane from `q`, settled as `project` is; the rate
    /// `T / (T·n)`, `T = ∇a × ∇b`, read at the point itself, so as exact as the point is.
    /// `None` where the curve runs square to `n`.
    pub(crate) fn across(&self,q: V,n: V,h: f64) -> Option<(V,V)> {
        let settled = 4.*f64::EPSILON*(1.+crate::util::space::norm(q));
        let mut p = q;
        let mut best: (f64,Option<(V,V)>) = (f64::INFINITY,None);
        for _ in 0..50 {
            let ((fa,ga),(fb,gb)) = (self.a.side(p),self.b.side(p));
            let fc = dot(n,p)-h;
            let off = fa.abs().max(fb.abs()).max(fc.abs());
            if off >= best.0 { break }
            let t = cross(ga,gb);
            let rate = scale(t,1./dot(t,n));
            best = (off,rate.iter().all(|x| x.is_finite()).then_some((p,rate)));
            if off <= settled { break }
            let Some(step) = crate::util::roots::least_norm_step(&[ga,gb,n],&[fa,fb,fc]) else { break };
            p = sub(p,step);
        }
        best.1
    }
    /// The point a fraction `f` along the stretch from point `i` to the next, on the parabola through
    /// it, the next and a neighbour, parameterised by their chords' lengths, and its two rates in
    /// `f`: a chord's sag, quadratic in its length, stands off a curve the projection then finds no
    /// better than the angle between the two surfaces allows (beside a point where they touch, onto
    /// another branch of their meeting); the parabola's, cubic. What a stretch with no smooth
    /// reading is read by (`traced`).
    pub(crate) fn between(&self,i: usize,f: f64) -> (V,V,V) {
        use crate::util::space::{distance,lerp};
        let m = self.segments();
        let (a,b) = (self.pts[i],self.pts[i+1]);
        let chord = (lerp(a,b,f),sub(b,a),[0.;3]);
        if m < 2 { return chord }
        // the neighbour: the one before, or after where there is none before
        let (p,q,r,tau) = if i > 0 || self.closed {
            let p = if i > 0 { self.pts[i-1] } else { self.pts[m-1] };
            let (d0,d1) = (distance(p,a),distance(a,b));
            (p,a,b,[-d0,0.,d1])
        } else {
            let c = self.pts[i+2];
            let (d0,d1) = (distance(a,b),distance(b,c));
            (a,b,c,[0.,d0,d0+d1])
        };
        let span = if i > 0 || self.closed { tau[2] } else { tau[1] };
        let x = f*span;
        if !(tau[0] < tau[1] && tau[1] < tau[2]) { return chord }
        // (only where the three run smoothly: chords of like lengths, turning a little — not across a
        // cusp, a seam or a jump in the spacing, where a parabola overshoots)
        let (u,w) = (sub(q,p),sub(r,q));
        let (lu,lw) = (tau[1]-tau[0],tau[2]-tau[1]);
        if lu > SMOOTH_RATIO*lw || lw > SMOOTH_RATIO*lu || dot(u,w) < SMOOTH_COS*lu*lw { return chord }
        // each Lagrange weight, its rate and its second rate in `x`
        let w = |j: usize| {
            let (k,l) = ((j+1)%3,(j+2)%3);
            let den = (tau[j]-tau[k])*(tau[j]-tau[l]);
            ((x-tau[k])*(x-tau[l])/den,(2.*x-tau[k]-tau[l])/den,2./den)
        };
        let (wp,wq,wr) = (w(0),w(1),w(2));
        (std::array::from_fn(|k| wp.0*p[k]+wq.0*q[k]+wr.0*r[k]),
            std::array::from_fn(|k| span*(wp.1*p[k]+wq.1*q[k]+wr.1*r[k])),
            std::array::from_fn(|k| span*span*(wp.2*p[k]+wq.2*q[k]+wr.2*r[k])))
    }
    /// **`C` and `C'`** (#1034): the guess pulled onto both surfaces, and there the meeting's unit
    /// tangent `T` times the guess's speed along it, `T · g'` — the projection's derivative at the
    /// curve is `T Tᵀ`, so this is the rate of `C` itself, read in closed form. Where the two
    /// surfaces stand within `traced::CLEAR` of tangent, the central difference of `C`
    /// (`differenced`).
    pub(crate) fn d1(&self,t: f64) -> (V,V) {
        let [x,y,z,a,b,c] = crate::util::warm::traced(&self.own,true,t,|| {
            let (g,dg,_) = self.guess_d2(t);
            let (p,grads) = self.projected(g,self.hint(t));
            let d = match super::traced::tangent(grads,dg) {
                Some(tn) => scale(tn,dot(tn,dg)),
                None => self.differenced(t),
            };
            [p[0],p[1],p[2],d[0],d[1],d[2]]
        });
        ([x,y,z],[a,b,c])
    }
    /// **`C`, `C'` and `C''`** (#1034): as `d1`, and `C'' = K v² + T (v K · g' + T · g'')`, `v = T
    /// · g'` and `K` the meeting's curvature vector at the point in closed form (`traced::jet`).
    /// Where it is not read (a touch), `C'` differenced and `C''` nothing.
    pub(crate) fn d2(&self,t: f64) -> (V,V,V) {
        let (g,dg,ddg) = self.guess_d2(t);
        let (p,grads) = self.projected(g,self.hint(t));
        match super::traced::jet(&self.a,&self.b,p,grads,dg) {
            Some((tn,k)) => {
                let v = dot(tn,dg);
                (p,scale(tn,v),add(scale(k,v*v),scale(tn,v*dot(k,dg)+dot(tn,ddg))))
            }
            None => (p,self.differenced(t),[0.;3]),
        }
    }
    /// `C'` by the central difference of `C`, never across a point: what a touch's rate is read by.
    fn differenced(&self,t: f64) -> V {
        const H: f64 = 1e-6;
        let (lo,hi) = if self.closed { (t-H,t+H) } else {
            let m = self.segments() as f64;
            ((t-H).max(0.),(t+H).min(m))
        };
        let (i,f) = self.locate(t);
        let w = self.read().span(i);
        let (k,z) = (t-f*w,t+(1.-f)*w);
        let (lo,hi) = (if t-k >= H { lo } else { t },if z-t >= H { hi } else { t });
        if !(hi > lo) { return [0.;3] }
        let (a,b) = (self.at(lo),self.at(hi));
        scale(sub(b,a),1./(hi-lo))
    }
    /// **Where, strictly inside `[a, b]`, the curve may stop being smooth**: its points beside a
    /// stretch with no smooth reading (`traced`), read on the parabola through its chords — beside
    /// a touch — or where its speed steps (`traced::read`); across every other point it runs on
    /// smoothly (#1034).
    pub fn kinks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        let kinks = &self.read().kinks;
        self.points_within([a,b]).into_iter().filter(|&(_,j)| kinks[j]).map(|(t,_)| t).collect()
    }
    /// The curve's greatest speed: no less than any chord over its extent (`traced::Read::speed`).
    pub(crate) fn speed(&self) -> f64 { self.read().speed }
}

/// What a surface offset by a distance is (`Surface::offset`): a surface, or — where the distance
/// takes the surface's radius to nothing — the curve or the point it closes onto: a cylinder's
/// axis, a torus's middle circle (each a `Curve`), a sphere's centre.  A ball as wide as a
/// cylinder rolled inside it has its centre on the axis, nowhere else.
#[derive(Clone,Debug)]
pub enum Offset { Surface(Surface),Curve(Curve),Point(V) }

impl Offset {
    /// The offset where it is a surface.
    pub fn surface(self) -> Option<Surface> { match self { Offset::Surface(s) => Some(s),_ => None } }
}

/// A curve and its parameterisation `C(t)`.
#[derive(Clone,Debug,PartialEq)]
pub enum Curve {
    /// `p + t d`, `d` a unit vector.
    Line { p: V,d: V },
    /// `o + r (cos t x + sin t y)`.
    Circle(Frame,f64),
    /// `o + a cos t x + b sin t y`.
    Ellipse(Frame,f64,f64),
    /// A traced intersection, its parameter running evenly along it over `[0, m]`, `m` its
    /// stretches.
    Traced(std::sync::Arc<Traced>),
    /// A non-rational B-spline over its knots' domain.
    BSpline(Arc<BSpline>),
    /// The image of a curve under an affine map (`affine::MappedCurve`): a rail or rim under a
    /// map that does not carry its surface to its own kind, or a pcurve read at its edge's
    /// parameter once the edge's curve is written anew (`Curve::mapped`).
    Affine(Arc<super::affine::MappedCurve>),
    /// A curve defined by the feature that makes it (#1083, `CurveDefinition`) — a point's path
    /// under a planar motion of turns and slides, a turned or a slid contact, a face's edge carried
    /// along its normal, a face family's rail or rim, a swept section's patch's rail, a plane's cut
    /// of a screwed sheet — read through what the definition answers, never by its type.
    Defined(Defined),
}

impl Curve {
    pub fn kind(&self) -> &'static str {
        match self { Curve::Line {..} => "line",Curve::Circle(..) => "circle",Curve::Ellipse(..) => "ellipse",
            Curve::Traced(..) => "traced",Curve::BSpline(..) => "bspline",
            Curve::Affine(..) => "affine",
            Curve::Defined(d) => d.kind() }
    }
    pub fn period(&self) -> Option<f64> {
        match self {
            // (a spline closed on itself with no corner is read round, `BSpline::looped`)
            Curve::BSpline(ref b) => b.periodic.then(|| b.width()),
            Curve::Line {..} => None,
            Curve::Defined(d) => d.period(),
            Curve::Traced(c) => c.closed.then(|| c.segments() as f64),
            Curve::Affine(m) => m.period(),
            _ => Some(TAU),
        }
    }
    /// `C`, `C'`, `C''`.
    pub fn d2(&self,t: f64) -> (V,V,V) {
        match *self {
            Curve::Traced(ref c) => c.d2(t),
            Curve::BSpline(ref b) => b.d2(t),
            Curve::Affine(ref m) => m.d2(t),
            Curve::Defined(ref d) => d.d2(t),
            Curve::Line {p,d} => (add(p,scale(d,t)),d,[0.;3]),
            Curve::Circle(f,r) => {
                let (s,c) = t.dsin_cos();
                (f.at([r*c,r*s,0.]),f.dir([-r*s,r*c,0.]),f.dir([-r*c,-r*s,0.]))
            }
            Curve::Ellipse(f,a,b) => {
                let (s,c) = t.dsin_cos();
                (f.at([a*c,b*s,0.]),f.dir([-a*s,b*c,0.]),f.dir([-a*c,-b*s,0.]))
            }
        }
    }
    /// Where, strictly inside `[a, b]`, the curve stops being smooth: a B-spline's knots, a traced
    /// curve's points.
    pub fn breaks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        let (a,b) = (a.min(b),a.max(b));
        match self {
            Curve::BSpline(s) => s.breaks([a,b]),
            Curve::Traced(c) => c.points_within([a,b]).into_iter().map(|(t,_)| t).collect(),
            Curve::Affine(m) => m.breaks([a,b]),
            Curve::Defined(d) => d.breaks([a,b]),
            _ => vec![],
        }
    }
    pub fn point(&self,t: f64) -> V {
        // (a traced curve's point by one projection: its derivative takes two more, #798)
        match self { Curve::BSpline(b) => b.point(t),Curve::Traced(c) => c.at(t),
            Curve::Affine(m) => m.point(t),
            Curve::Defined(d) => d.point(t),_ => self.d2(t).0 }
    }
    /// **Places over `[a, b]` enough to tell whether the curve lies on an algebraic surface of degree
    /// `n`**: on it at every one, it lies on it between them. A spline's each span is a polynomial of
    /// its degree `p` over its weight, so meets such a surface in at most `p n` points or lies on it,
    /// and is read at one more than that; a line meets it in at most `n`, a conic in at most `2 n`
    /// round it, fewer than the stretch's sixteenths, read of every curve first (a curve within a reach
    /// of the surface at so few places may leave it between them, and a surface with no degree says
    /// nothing). A trace is read at each of its points and between each two. A curve its feature
    /// defines has no degree: each sixteenth is neared from its start by halves, so no curve that comes
    /// round on itself at an even step stands at one place of its turn at every one.
    pub(crate) fn places(&self,[a,b]: [f64;2],n: usize) -> Box<dyn Iterator<Item = f64> + '_> {
        let even = move |a: f64,b: f64,m: usize| (0..=m).map(move |k| if k == m { b } else { a+(b-a)*k as f64/m as f64 });
        let sixteenths = even(a,b,16.max(2*n+1));
        match self {
            Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) => Box::new(sixteenths),
            Curve::BSpline(s) => {
                let m = s.degree*n;
                let mut cuts = vec![a];
                cuts.extend(s.breaks([a,b]).into_iter().filter(|&t| a < t && t < b));
                cuts.push(b);
                Box::new(sixteenths.chain((1..cuts.len()).flat_map(move |i| even(cuts[i-1],cuts[i],m))))
            }
            Curve::Traced(_) => {
                let (lo,hi) = ((2.*a).ceil() as i64,(2.*b).floor() as i64);
                Box::new(sixteenths.chain((lo..=hi).map(|k| 0.5*k as f64)))
            }
            Curve::Affine(m) => m.places([a,b],n),
            Curve::Defined(_) => Box::new(sixteenths.chain((0..16).flat_map(move |i| {
                let (x,step) = (a+(b-a)*i as f64/16.,(b-a)/16.);
                (1..12).rev().map(move |k| x+step/(1u32 << k) as f64)
            }))),
        }
    }
    /// **Its points strictly inside `[a, b]` that say how it runs there**, in order, each with its
    /// parameter: what a chord of it is held to besides its own middle, for a curve whose waves come
    /// round with an even step stands on one line at every such step. A spline's, at each of its spans'
    /// ends and as many even steps between them as its degree; a trace's own points; and a curve that
    /// turns as it runs (`CurveDefinition::turning`), at every eighth of a turn. None of a line, nor of a
    /// circle or an ellipse, whose chord stands off it in its middle until it is a whole turn.
    pub(crate) fn marks(&self,[a,b]: [f64;2]) -> Vec<(f64,V)> {
        let read = |mut ts: Vec<f64>| -> Vec<(f64,V)> {
            ts.retain(|&t| t > a && t < b);
            ts.sort_by(f64::total_cmp); ts.dedup();
            ts.into_iter().map(|t| (t,self.point(t))).collect()
        };
        match self {
            Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) => Vec::new(),
            Curve::Traced(c) => c.points_within([a,b]).into_iter().map(|(t,i)| (t,c.pts[i])).collect(),
            Curve::Affine(m) => m.marks([a,b]),
            Curve::BSpline(s) => {
                let mut ends = vec![a];
                ends.extend(s.breaks([a,b]).into_iter().filter(|&t| t > a && t < b));
                ends.push(b);
                read(ends.windows(2).flat_map(|w| (0..s.degree).map(move |k| w[0]+(w[1]-w[0])*k as f64/s.degree as f64)).collect())
            }
            Curve::Defined(_) => {
                let n = (self.turning()*(b-a)/std::f64::consts::FRAC_PI_4).ceil().min(65536.) as usize;
                read(self.breaks([a,b]).into_iter().chain((1..n).map(|k| a+(b-a)*k as f64/n as f64)).collect())
            }
        }
    }
    /// **Its points over `[a, b]` a claim about the whole stretch is read at** — that it lies on a face,
    /// along another curve, about a point: at `n` even steps, a claim that fails failing there mostly,
    /// and then at every mark (`marks`), read only where the claim holds at them all.
    pub(crate) fn read_over(&self,[a,b]: [f64;2],n: usize) -> impl Iterator<Item = V> + '_ {
        (0..=n).map(move |k| self.point(a+(b-a)*k as f64/n as f64))
            .chain(std::iter::once(()).flat_map(move |()| self.marks([a.min(b),a.max(b)])).map(|m| m.1))
    }
    /// How far it turns as its parameter runs one unit on (`CurveDefinition::turning`).
    pub(crate) fn turning(&self) -> f64 {
        match self {
            Curve::Circle(..) | Curve::Ellipse(..) => 1.,
            Curve::Affine(m) => m.of.turning()/m.at[0].abs(),
            Curve::Defined(d) => d.turning(),
            _ => 0.,
        }
    }
    pub fn tangent(&self,t: f64) -> V { self.d1(t).1 }
    /// `C`, `C'`: `d2`'s, a B-spline's second derivative not read.
    pub fn d1(&self,t: f64) -> (V,V) {
        match self { Curve::BSpline(b) => b.d1(t),Curve::Traced(c) => c.d1(t),
            Curve::Affine(m) => m.d1(t),Curve::Defined(d) => d.d1(t),
            _ => { let (x,d,_) = self.d2(t); (x,d) } }
    }
    /// The parameter of the point of the curve nearest `p` (`t ∈ [0, 2π)` on a closed curve);
    /// exact for a point on a line or circle, and for an ellipse refined by Newton from its
    /// eccentric angle.
    pub fn inverse(&self,p: V) -> f64 {
        match *self {
            Curve::Traced(ref c) => {
                // the nearest chord, then Newton on (C − p)·C'
                let mut best = (f64::INFINITY,0.);
                for i in 0..c.segments() {
                    let (a,b) = (c.pts[i],c.pts[i+1]);
                    let d = sub(b,a);
                    let s = (dot(sub(p,a),d)/dot(d,d).max(1e-300)).clamp(0.,1.);
                    let dist = crate::util::space::distance(p,crate::util::space::lerp(a,b,s));
                    if dist < best.0 { best = (dist,c.parameter_at_index(i as f64+s)); }
                }
                // (each step kept only where it comes no farther from `p`: where the trace stands all
                // but still — points crowded where it set out past a patch's end — its derivative is
                // all but nothing and a step runs off along the whole curve, #780 C1, a vertex at a
                // pipe's start placed at its trace's far end)
                let mut t = best.1;
                let mut held = (f64::INFINITY,t);
                for _ in 0..8 {
                    let (x,dx) = c.d1(t);
                    let d = crate::util::space::distance(x,p);
                    if d > held.0 { break }
                    held = (d,t);
                    let h = dot(dx,dx);
                    if !(h > 0.) { break }
                    let step = dot(sub(x,p),dx)/h;
                    let next = if c.closed { t-step } else { (t-step).clamp(0.,c.segments() as f64) };
                    if (next-t).abs() < 1e-14 { held.1 = next; break }
                    t = next;
                }
                // (a point standing off a bend of it draws those steps, which read no curvature, on past
                // the foot or short of it: finished where the last leaves the point off square by more
                // than a ten-millionth of its size — one as near as its chord left it 2e-6 farther off
                // than a place beside it, 13 mm off a groove's trace, #699)
                let (x,dx) = c.d1(held.1);
                let across = dot(sub(x,p),dx).abs()/norm(dx).max(1e-300);
                if across > 1e-7*(1.+norm(p)) {
                    let within = if c.closed { [f64::NEG_INFINITY,f64::INFINITY] } else { [0.,c.segments() as f64] };
                    held = (0.,self.settled(p,within,(held.1,crate::util::space::distance(x,p))).0);
                }
                let t = held.1;
                if c.closed { t.rem_euclid(c.segments() as f64) } else { t }
            }
            // the nearest of samples across every knot span, then Newton: once a point
            Curve::BSpline(ref b) => nearest_held(b,p),
            Curve::Affine(ref m) => m.inverse(p),
            Curve::Defined(ref d) => d.inverse(p),
            Curve::Line {p: q,d} => dot(sub(p,q),d),
            Curve::Circle(f,_) => { let [x,y,_] = f.local(p); wrap(y.datan2(x)) }
            Curve::Ellipse(f,a,b) => {
                // the nearest point's angle (Eberly's bisection, `affine::ellipse_foot`): Newton from
                // the point's own angle settles, inside the ellipse near its evolute, on another
                // of the distance's stationary points; then Newton from there to the last bit
                let [x,y,_] = f.local(p);
                let [fx,fy] = super::affine::ellipse_foot([a,b],[x,y]);
                let mut t = (fy/b).datan2(fx/a);
                for _ in 0..8 {
                    let (s,c) = t.dsin_cos();
                    // d/dt ½|C − p|² = (C − p)·C'
                    let g = (a*c-x)*(-a*s)+(b*s-y)*(b*c);
                    let h = a*a*s*s+b*b*c*c+(a*c-x)*(-a*c)+(b*s-y)*(-b*s);
                    if h.abs() < 1e-300 { break }
                    let step = g/h;
                    t -= step;
                    if step.abs() < 1e-15 { break }
                }
                wrap(t)
            }
        }
    }
    /// **Whether it passes within `reach` of `p`** (#699), its foot's place asked for by nobody: what a
    /// reader that only holds a point to a bar asks. Any place of it as near is the answer, and a point
    /// far off, as most are, is told so by the curve's boxes and not by a proof of its foot
    /// (`nearest::passes`).
    #[doc(hidden)]
    pub fn passes(&self,p: V,reach: f64) -> bool {
        self.told(p,reach).unwrap_or_else(|| crate::util::space::distance(self.point(self.inverse(p)),p) <= reach)
    }
    /// `passes`, where it is told for less than the foot.
    pub(crate) fn told(&self,p: V,reach: f64) -> Option<bool> {
        match self { Curve::BSpline(b) => spline_passes(b,p,reach),Curve::Defined(d) => d.passes(p,reach),_ => None }
    }
    /// `inverse`, where the curve passes within `reach` of `p`.
    pub(crate) fn inverse_within(&self,p: V,reach: f64) -> Option<f64> {
        if self.told(p,reach) == Some(false) { return None }
        Some(self.inverse(p)).filter(|&t| crate::util::space::distance(self.point(t),p) <= reach)
    }
    /// **The foot of `p` Newton's method on half the square of the distance comes to from `held`** (a
    /// parameter and its distance), held within `[lo, hi]`, each step kept only where it comes nearer
    /// and quartered until it does. Past the centre of curvature that square is convex the other way,
    /// and a step by the speed alone goes down it.
    pub(crate) fn settled(&self,p: V,[lo,hi]: [f64;2],mut held: (f64,f64)) -> (f64,f64) {
        for _ in 0..24 {
            let (c,d1,d2) = self.d2(held.0);
            let r = sub(c,p);
            let (g,l) = (dot(r,d1),dot(d1,d1));
            let h = l+dot(r,d2);
            let mut step = g/if h > 0.1*l { h } else { l };
            let from = held;
            for _ in 0..8 {
                let x = (from.0-step).clamp(lo,hi);
                let d = crate::util::space::distance(p,self.point(x));
                if d < held.1 { held = (x,d); break }
                step /= 4.;
            }
            if held == from { break }
        }
        held
    }
    /// The span of a curve defined by a feature (`CurveDefinition::span`: a turned contact's
    /// meridian, a slid torus's contact, a point's path), none for any other.
    pub fn exact_span(&self) -> Option<[f64;2]> {
        match self { Curve::Defined(d) => d.span(),_ => None }
    }
    /// The parameter of its point nearest `p`, refined from `t`, for a curve that refines its foot
    /// from a hint: a spline (`BSpline::refined`) and a definition that answers one
    /// (`CurveDefinition::refined`); none for any other.
    pub(crate) fn refined(&self,p: V,t: f64) -> Option<f64> {
        match self {
            Curve::BSpline(b) => Some(b.refined(p,t)),
            Curve::Defined(d) => d.refined(p,t),
            _ => None,
        }
    }
    /// The curve's length per unit of parameter (its speed, where it is constant; an ellipse's
    /// greatest).
    pub fn speed(&self) -> f64 {
        match *self {
            Curve::Line {..} => 1.,Curve::Circle(_,r) => r,Curve::Ellipse(_,a,b) => a.max(b),
            Curve::Traced(ref c) => c.speed(),
            Curve::BSpline(ref b) => {
                let [a,z] = b.domain();
                (0..=64).map(|j| norm(b.d2(a+(z-a)*j as f64/64.).1)).fold(0.,f64::max)
            }
            Curve::Affine(ref m) => m.speed(),
            Curve::Defined(ref d) => d.speed(),
        }
    }
    /// A box about the curve over `[t0, t1]`, never smaller than it: exact for a line, circle and
    /// ellipse (their ends and the turning points between), the poles of a B-spline reaching the
    /// interval (their hull), a blend's rail by its ends where it is carried along a line and by the
    /// ring about the axis it is screwed round otherwise. A traced curve is its points' box grown by
    /// twice the largest sagitta measured at its chords' midpoints: the one bound measured rather
    /// than proved, since what bounds a trace's sag is the spacing it was traced at.
    pub fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let (t0,t1) = (t0.min(t1),t0.max(t1));
        match *self {
            Curve::Line {p,d} => hull([add(p,scale(d,t0)),add(p,scale(d,t1))]),
            Curve::Circle(ref f,r) => conjugate_bounds(f.o,scale(f.x,r),scale(f.y,r),[t0,t1]),
            Curve::Ellipse(ref f,a,b) => conjugate_bounds(f.o,scale(f.x,a),scale(f.y,b),[t0,t1]),
            Curve::BSpline(ref b) => hull(b.poles_over([t0,t1]).iter().copied()),
            Curve::Affine(ref m) => m.bounds([t0,t1]),
            Curve::Defined(ref d) => d.bounds([t0,t1]),
            Curve::Traced(ref c) => {
                // the chords reaching the interval, so its ends' too
                let m = c.segments();
                let mut out = EMPTY;
                let mut sag = 0f64;
                // (its stretches by their points' indices, the parameter at each where the trace
                // laid it)
                let first = c.index_at(t0).floor();
                let count = ((c.index_at(t1).ceil()-first).max(1.) as usize).min(m);
                for j in 0..count {
                    let i = first as i64+j as i64;
                    let i = if c.closed { i.rem_euclid(m as i64) as usize } else { i.clamp(0,m as i64-1) as usize };
                    let (a,b) = (c.pts[i],c.pts[i+1]);
                    include(&mut out,a);
                    include(&mut out,b);
                    sag = sag.max(c.sag(i));
                }
                (out.0.map(|x| x-2.*sag),out.1.map(|x| x+2.*sag))
            }
        }
    }
    pub fn moved(&self,m: &Rigid) -> Curve {
        match *self {
            Curve::Line {p,d} => Curve::Line {p:m.point(p),d:m.vector(d)},
            Curve::Circle(f,r) => Curve::Circle(f.moved(m),r),
            Curve::Ellipse(f,a,b) => Curve::Ellipse(f.moved(m),a,b),
            Curve::Traced(ref c) => Curve::Traced(std::sync::Arc::new(Traced::carried(c.a.moved(m),c.b.moved(m),
                c.pts.iter().map(|&p| m.point(p)).collect(),c))),
            Curve::BSpline(ref b) => Curve::BSpline(Arc::new(((**b).clone()).with_poles(b.poles.iter().map(|&p| m.point(p)).collect()))),
            Curve::Defined(ref d) => d.moved(m),
            Curve::Affine(ref a) => Curve::Affine(Arc::new(super::affine::MappedCurve::new(
                a.map.then(&super::affine::Affine::of_rigid(m)),a.of.clone(),a.at))),
        }
    }
    /// **The curve reflected by the improper motion `m`** (#578): its points the reflection's and
    /// its parameter its own — a circle's or an ellipse's frame made right-handed by its normal,
    /// which its points do not read, and a traced intersection between its two surfaces
    /// reflected.  Refused for a rail and a rim of a family's wall that poses a tool's
    /// curve or surface, as the wall is.
    #[doc(hidden)]
    pub fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(match *self {
            Curve::Line {..} | Curve::BSpline(_) => self.moved(m),
            Curve::Circle(f,r) => Curve::Circle(f.moved(m).rehanded(false).0,r),
            Curve::Ellipse(f,a,b) => Curve::Ellipse(f.moved(m).rehanded(false).0,a,b),
            Curve::Traced(ref c) => Curve::Traced(std::sync::Arc::new(Traced::carried(c.a.reflected(m)?.0,c.b.reflected(m)?.0,
                c.pts.iter().map(|&p| m.point(p)).collect(),c))),
            Curve::Affine(_) => self.moved(m),
            Curve::Defined(ref d) => d.reflected(m)?,
        })
    }
}



/// A spline that ends (not read round, not rational): what an extrusion runs on past along its
/// tangents (`run_on`, `fillet::carried_on`).
pub(crate) fn ends_of(c: &Curve) -> Option<&super::nurbs::BSpline> {
    match c { Curve::BSpline(b) if !b.periodic && b.weights.is_none() => Some(b),_ => None }
}

/// `S_uu`, `S_uv`, `S_vv` at `uv`, on the side of a joint `uv` lies (a spline sheet's knot line,
/// a face family's station, where the second derivatives jump, or the first): a polynomial or
/// rational net's own, in its span holding `uv`; elsewhere the differences of the exact first
/// derivatives a millionth of a parameter apart, taken on one side where a break of the surface
/// lies within that. Differences across a joint read the two sides' mean — or, across a crease,
/// its jump over two millionths — and the rate of a foot a millionth past a quadratic net's knot
/// was read 0.92 where the feet run at 0.99 (`step_read::a_foot_just_past_a_joint_runs_at_its_own_rate`).

/// **A swept curve's point and rate at `t`, run on past a spline's ends along its tangent there**
/// (`BSpline::run_on`): the extrusion of a spline that ends is the whole surface its tangent
/// extension sweeps, as its signed distance (`swept_side`) reads it — so a ball carried past the
/// face's end rolls on the same surface its pieces are written on.
pub(super) fn run_on(c: &Curve,t: f64) -> (V,V) {
    if let Some([a,z]) = ends_of(c).map(|b| b.domain()) {
        let end = if t < a { a } else if t > z { z } else { return c.d1(t) };
        let (x,d) = c.d1(end);
        return (add(x,scale(d,t-end)),d)
    }
    c.d1(t)
}

pub fn second(surface: &Surface,uv: Uv) -> (V,V,V) {
    if let Surface::BSpline(_,n) = surface { let [_,_,_,suu,suv,svv] = n.d2(uv[0],uv[1]); return (suu,suv,svv) }
    let at = |k: usize,s: f64| { let mut q = uv; q[k] += s; let (_,a,b) = surface.d1(q); (a,b) };
    // along `k`: the rates of `(S_u, S_v)`, by a central difference, or a one-sided one on `uv`'s
    // side of a break within it
    let rate = |k: usize| -> (V,V) {
        let h = 1e-6*(1.+uv[k].abs());
        let (lo,hi) = match surface.breaks(k,[uv[k]-h,uv[k]+h]).first() {
            Some(&b) if uv[k] >= b => (0.,h),
            Some(_) => (-h,0.),
            None => (-h,h),
        };
        let ((ua,va),(ub,vb)) = (at(k,lo),at(k,hi));
        let w = 1./(hi-lo);
        (scale(sub(ub,ua),w),scale(sub(vb,va),w))
    };
    let ((suu,_),(suv,svv)) = (rate(0),rate(1));
    (suu,suv,svv)
}

/// `d` in the parameters whose rates are `su`, `sv`: `in_parameters`' least squares.
pub(crate) fn solved(su: V,sv: V,d: V) -> Uv {
    let (a11,a12,a22) = (dot(su,su),dot(su,sv),dot(sv,sv));
    let (b1,b2) = (dot(su,d),dot(sv,d));
    let det = a11*a22-a12*a12;
    // (where one derivative vanishes — a spline's collapsed row, its foot clamped onto it — the
    // least-squares answer of least norm: along the other alone, #993)
    if det == 0. && a11+a22 > 0. { return if a11 >= a22 { [b1/a11,0.] } else { [0.,b2/a22] } }
    [(a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det]
}

/// **The stretch of its parameter a curve runs over**, where it is bounded: a conic's turn, a
/// B-spline's domain, a trace's points, a rail's and a rim's, a sheet's cut's, an image's
/// preimage's carried over, an exact curve's span. `None` for a line.
pub fn curve_domain(c: &Curve) -> Option<[f64;2]> {
    use std::f64::consts::TAU;
    Some(match c {
        Curve::Line {..} => return None,
        Curve::Circle(..) | Curve::Ellipse(..) => [0.,TAU],
        Curve::BSpline(b) => b.domain(),
        Curve::Traced(c) => [0.,(c.pts.len()-1) as f64],
        Curve::Affine(m) => { let [a,b] = curve_domain(&m.of)?; let (x,y) = (m.at[0]*a+m.at[1],m.at[0]*b+m.at[1]); [x.min(y),x.max(y)] }
        Curve::Defined(d) => return d.domain(),
    })
}

/// The plane the points `pts` lie in within `tol`, or none: through the first, across the farthest
/// from it and the point farthest off that line.
pub(crate) fn flat(pts: &[V],tol: f64) -> Option<Frame> {
    let o = pts[0];
    let far = *pts.iter().max_by(|a,b| distance(**a,o).total_cmp(&distance(**b,o)))?;
    let x = unit(sub(far,o));
    let off = *pts.iter().max_by(|a,b| norm(cross(x,sub(**a,o))).total_cmp(&norm(cross(x,sub(**b,o)))))?;
    let n = cross(x,sub(off,o));
    if !(norm(n) > tol) { return None }
    let n = unit(n);
    pts.iter().all(|&q| dot(sub(q,o),n).abs() <= tol).then(|| Frame::new(o,n,x))
}

/// A surface as the file writes it: its placement (origin, axis, reference direction) and its
/// numbers — a cone opening against its axis written about the reversed one, an affine image by
/// its preimage's and its map's (what two faces are one surface by, `pattern`).
pub(crate) fn written(s: &Surface) -> (Frame,Vec<f64>) {
    match s.clone() {
        Surface::Plane(f) => (f,vec![]),
        Surface::Cylinder(f,r) => (f,vec![r]),
        Surface::Cone(f,r,a) => { let (f,r,_) = cone_written(f,r,a); (f,vec![r,a.abs()]) }
        Surface::Sphere(f,r) => (f,vec![r]),
        Surface::Torus(f,big,r) => (f,vec![big,r]),
        Surface::Extrusion(f,_) | Surface::Revolution(f,_) | Surface::BSpline(f,_) | Surface::Defined(f,_) => (f,vec![]),
        // its sheet's frame, and how far off it
        Surface::Offset(f,_,d) => (f,vec![d]),
        // its radius, and its conic's numbers and placement (a curve of any other kind by none: no
        // two such tubes are written as one surface, `pattern`'s use, but by their own nets)
        Surface::Tube(f,c,r) => {
            let mut numbers = vec![r];
            match *c {
                Curve::Circle(h,a) => numbers.extend([a,a].iter().chain(&h.o).chain(&h.x).chain(&h.z)),
                Curve::Ellipse(h,a,b) => numbers.extend([a,b].iter().chain(&h.o).chain(&h.x).chain(&h.z)),
                _ => numbers.push(f64::NAN),
            }
            (f,numbers)
        }
        // its preimage's, and the map's numbers: one image is another only under one map
        Surface::Affine(m) => {
            let (g,mut numbers) = written(&m.of);
            numbers.extend(g.o.iter().chain(&g.z).chain(&g.x).chain(m.map.m.iter().flatten()).chain(&m.map.t));
            (m.frame,numbers)
        }
    }
}

/// **A cone as the file places it**: its frame, its radius there, and how far back along its own
/// axis that frame stands from the kernel's. STEP's semi-angle is positive, so a cone opening
/// against its z is the same cone about the reversed axis (x kept, y reversed), its normal
/// unchanged; and its radius is no less than nothing, so a cone whose radius at its origin is
/// (a face moved inward along its normal, `Surface::normal_moved`, its origin past the moved
/// apex) is placed at its apex, `−r / tan α` along its axis, its radius there nothing.
pub(crate) fn cone_written(f: Frame,r: f64,a: f64) -> (Frame,f64,f64) {
    let back = if r < 0. { -r/a.dtan() } else { 0. };
    let f = Frame {o:f.at([0.,0.,back]),..f};
    (if a < 0. { Frame {o:f.o,x:f.x,y:scale(f.y,-1.),z:scale(f.z,-1.)} } else { f },r.max(0.),back)
}
