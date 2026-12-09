//! The analytic geometry a B-rep face and edge lie on: frames, surfaces with their natural
//! parameterisations and closed-form inverses, and curves. Every surface is parameterised as
//! OCCT (and STEP) parameterise it, so a face written out is the face read in.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::sync::Arc;
use super::turned::Exact;
pub use super::nurbs::BSpline;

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
const ON_PATCH: f64 = 1e-6;
/// How near a foot stands to be on a sheet with no more of it searched, as a part of its size.
const ON_SHEET: f64 = 1e-10;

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
        Curve::Turned(m) => m.size(),
        Curve::Slid(m) => m.size(),
        Curve::Trochoid(m) => m.size(),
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
fn screwed_over(c: V,a: V,angle: f64,advance: f64,[t0,t1]: [f64;2],b: Box3) -> Box3 {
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
    /// A swept section's face between an edge and its image (`Blend`), its frame the section's.
    Blend(Frame,Arc<Blend>),
    /// A tensor B-spline over its knots' domain (a generating sheet as the native kernel fits it);
    /// its frame is the page's, carrying nothing.
    BSpline(Frame,Arc<super::nurbs::Net>),
    /// A face family's wall (`family::Sheet`, #243 L2): `S(u, s)`, `u` the fraction of its edge's
    /// run and `s` the family's running number; its frame the start section's.
    Family(Frame,Arc<super::family::Sheet>),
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
}

/// What carries a blended section as `v` runs from 0 to 1: a step along a line (a drafted prism's),
/// or a screw — a turn by `angle` about the axis through `center` along the unit `axis` and a step
/// of `advance` along it (#238: a ball's normal disc carried along a helix).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Carry { Line { delta: V },Screw { center: V,axis: V,angle: f64,advance: f64 } }

impl Carry {
    /// `p` turned by `angle` about the unit `axis` through the origin, by Rodrigues' formula: the
    /// same turn as `Rigid::turn`'s matrix, but not its bits, so the two stay apart.
    fn turn(axis: V,angle: f64,p: V) -> V {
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
    pub(crate) fn moved(&self,m: &Rigid) -> Carry {
        match *self {
            Carry::Line {delta} => Carry::Line {delta:m.vector(delta)},
            Carry::Screw {center,axis,angle,advance} => Carry::Screw {center:m.point(center),axis:m.vector(axis),angle,advance},
        }
    }
}

/// `b.nearest(p)`, held in the curve for the next to ask of the same point (`nurbs::CurveKept`): a
/// trace asks a swept surface its distance and then its gradient at one point, both through the
/// foot, and a march asks again where it landed. The answer found once, as it would be found again.
fn nearest_held(b: &Arc<BSpline>,p: V) -> f64 {
    b.kept().feet.get(p.map(f64::to_bits),|| BSpline::nearest_indexed(b,p))
}


/// A swept section's face between one of its edges and that edge's image in the section it is
/// carried to (`build::ruled`): `S(u, v) = carry_v((1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb))`, each
/// edge at the same fraction `u` of its own parameter, `B` the image carried back to the start. A
/// whole-circle pair runs round once, periodic in `u`.
#[derive(Clone,Debug,PartialEq)]
pub struct Blend {
    pub a: Curve,pub ta: [f64;2],pub b: Curve,pub tb: [f64;2],pub carry: Carry,pub closed: bool,
    /// What is read once of it (`BlendKept`), empty until asked: no part of what it is.
    kept: BlendKept,
}

/// **What is read once of a swept section's patch and kept in it** (`util::kept`, #1082): its reach
/// (`Blend::reach`, the size a foot is judged by), a fitted section's points, eight a span over
/// `ta` (`carried_samples`), and the cold search's grid (`Blend::grid`).
#[derive(Clone,Debug,Default,PartialEq)]
struct BlendKept {
    reach: crate::util::kept::Kept<f64>,samples: crate::util::kept::Kept<Vec<(f64,V)>>,
    grid: crate::util::kept::Kept<(Vec<(V,V)>,Vec<V>)>,
}

/// The divisions of each way of the grid a cold search starts from (`Blend::searched`).
const GRID: usize = 16;

/// A level circle screwed (`Blend::level_circle`): the screw's centre, unit axis, turn and rise over
/// the patch's `v`, and the circle — its frame, square to the axis, and its radius.
#[derive(Clone,Copy,Debug)]
pub(crate) struct LevelCircle { pub centre: V,pub axis: V,pub angle: f64,pub rise: f64,pub frame: Frame,pub r: f64 }

impl LevelCircle {
    /// The `v` of the circle level with `p`: the circle rises alike all round.
    pub(crate) fn v_at(&self,p: V) -> f64 { dot(sub(p,self.frame.o),self.axis)/self.rise }
    /// `p` screwed back from `v` to the circle's own level.
    pub(crate) fn back(&self,p: V,v: f64) -> V {
        Carry::Screw {center:self.centre,axis:self.axis,angle:-self.angle*v,advance:-self.rise*v}.at(p,1.)
    }
}

/// `(x(v) − p) · x'(v)`, `x` the point `o` carried to `v` (`Pipe::feet_over`), written once over
/// `Num` in its own closed form: carried along a line by `δ`, `(o − p)·δ + |δ|² v`; by a screw
/// (centre `c`, unit axis `k`, turn `θ`, advance `a`), with `d = (o − c)∥ − (p − c)`, `u₁ = (o − c)⊥`
/// and `u₂ = k × u₁`, `a (d·k) + a² v + θ (d·u₂) cos θv − θ (d·u₁) sin θv` — the helix's own terms
/// cancelling (`u₁`, `u₂` square to `k` and to one another, the radius kept), so one sine is read
/// where the carried point's three coordinates' jets were.
struct Foot { linear: [f64;2],wave: [f64;2],turn: f64 }

impl Foot {
    fn new(carry: Carry,o: V,p: V) -> Foot {
        match carry {
            Carry::Line {delta} => Foot {linear:[dot(sub(o,p),delta),dot(delta,delta)],wave:[0.;2],turn:0.},
            Carry::Screw {center,axis:k,angle,advance} => {
                let w = sub(o,center);
                let along = scale(k,dot(w,k));
                let (u1,d) = (sub(w,along),sub(along,sub(p,center)));
                let u2 = cross(k,u1);
                Foot {linear:[advance*dot(d,k),advance*advance],wave:[angle*dot(d,u2),-angle*dot(d,u1)],turn:angle}
            }
        }
    }
}

impl crate::util::isolate::Formula for Foot {
    fn jet<T: crate::util::interval::Num>(&self,v: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        let line = Jet::of(self.linear[0])+v.times(self.linear[1]);
        if self.turn == 0. { return line }
        let (s,c) = v.times(self.turn).sin_cos();
        line+c.times(self.wave[0])+s.times(self.wave[1])
    }
}

/// A ball's pipe (`Blend::pipe`): the screw that carries it, the circle square to its centre's
/// helix where the patch starts — its frame, `z` along the helix — and its radius.
#[derive(Clone,Copy,Debug)]
pub struct Pipe { pub carry: Carry,pub frame: Frame,pub r: f64 }

impl Pipe {
    /// `p` screwed back from `v` to the start's circle.
    pub fn back(&self,p: V,v: f64) -> V { self.carry.at(p,-v) }
    /// How far a point stands from the start's circle, `d` its offset from the circle's centre: its
    /// height off the circle's plane and its reach in it against the radius.
    fn off_back(&self,d: V) -> f64 {
        let h = dot(d,self.frame.z);
        let rho = (dot(d,d)-h*h).max(0.).sqrt();
        (rho-self.r).dhypot(h)
    }
    /// **Every foot of `p` on the spine over `[0, 1]`**, and its two ends: the roots of `g(v) =
    /// (H(v) − p)·H'(v)`, nought where `p − H(v)` stands square to the helix, isolated by its
    /// enclosures (`util::isolate`, #814): `g` and `g' = |H'|² + (H − p)·H''` written once over `Num`
    /// (`Foot`), read in intervals over each stretch. Each stretch read is the inverse stage's work
    /// (`util::meter`). `None` where the search gave up or the build stopped.
    pub fn feet(&self,p: V) -> Option<Vec<f64>> { self.feet_over(p,&[[0.,1.]]) }
    /// **The feet of `p` on the spine its nearest point of the pipe may stand about** (#798), and
    /// the two ends: `feet` over the stretches of the spine that can hold one, each a sixteenth of
    /// a turn at most. On a stretch of width `w` whose ends stand `d₀` and `d₁` from `p`, the spine
    /// keeps within `L = (d₀ + d₁ − s₁ w) / 2` and `U = (d₀ + d₁ + s₁ w) / 2` of it (its speed `s₁`),
    /// so every circle about it stands at least `max(L − r, r − U, 0)` from `p`; a stretch where
    /// that is farther than `p` stands from the circle at an end of some stretch is passed by, its
    /// feet no nearer than a point of the pipe already in hand. The pipe's nearest point is about
    /// one of these, as it is about one of `feet` — searched over the turn or so of the coil `p`
    /// stands beside, not all of them (a coil of six turns was searched whole at every point of its
    /// meetings traced, and a traced meeting with an end disc measured 50 times slower for it).
    pub fn nearest_feet(&self,p: V) -> Option<Vec<f64>> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let s1 = norm(self.carry.rate(self.frame.o));
        let n = ((16.*angle.abs()/std::f64::consts::TAU).ceil() as usize).max(1);
        // the spine's points a stretch apart, each the last screwed on by one stretch's turn (its
        // sine and cosine found once): each one's reach to `p`, and the nearest point of the pipe in
        // hand, the circles about them — how far `p` stands from one is its height off the circle's
        // plane, square to the spine there, and its reach in it against the radius
        let (sn,cs) = (angle/n as f64).dsin_cos();
        let rise = scale(axis,advance/n as f64);
        let (mut x,mut reach,mut best) = (self.frame.o,Vec::with_capacity(n+1),f64::INFINITY);
        for i in 0..=n {
            if i > 0 {
                let d = sub(x,center);
                x = add(add(center,add(add(scale(d,cs),scale(cross(axis,d),sn)),scale(axis,dot(axis,d)*(1.-cs)))),rise);
            }
            let d = sub(p,x);
            let (q,h) = (norm(d),dot(d,self.carry.rate(x))/s1);
            let rho = (q*q-h*h).max(0.).sqrt()-self.r;
            reach.push(q);
            best = best.min((rho*rho+h*h).sqrt());
        }
        // (a hair of slack: a foot at a stretch's end is read there again by the search)
        let slack = best+1e-9*(1.+best+self.r);
        let w = s1/n as f64;
        let can = |i: usize| {
            let sum = reach[i]+reach[i+1];
            let (lo,hi) = (0.5*(sum-w),0.5*(sum+w));
            (lo-self.r).max(self.r-hi).max(0.) <= slack
        };
        // each run of neighbouring stretches that can hold one, searched as one
        let mut runs = Vec::new();
        let mut i = 0;
        while i < n {
            if !can(i) { i += 1; continue }
            let mut j = i+1;
            while j < n && can(j) { j += 1 }
            runs.push([i as f64/n as f64,j as f64/n as f64]);
            i = j;
        }
        self.feet_over(p,&runs)
    }
    /// `feet` over each of `spans`, and the spine's two ends.
    fn feet_over(&self,p: V,spans: &[[f64;2]]) -> Option<Vec<f64>> {
        let Carry::Screw {..} = self.carry else { return None };
        // `g(v) = (x(v) − p) · x'(v)`, the spine `x` carried by the screw: written once over `Num`
        // (`Foot`), its value and rate enclosed over a stretch by the same formula in intervals
        let g = crate::util::isolate::Written(Foot::new(self.carry,self.frame.o,p));
        let mut out = vec![0.,1.];
        for &span in spans {
            let at = || (p,"a pipe's spine's feet".to_string());
            let roots = crate::util::isolate::roots_at(&crate::util::isolate::Slope,crate::util::meter::Stage::Inverse,&at,&g,span,1e-12,&|_| true).ok()?;
            out.extend(roots.into_iter().map(|x| x.at));
        }
        Some(out)
    }
    /// The screw that carries the pipe, a radian of turn at a time (its rise the pitch, a turn's
    /// rise over `2π`), its axis unit; `None` where it does not turn.
    pub fn radian(&self) -> Option<Carry> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let k = crate::util::space::normalised(axis)?;
        (angle != 0.).then(|| Carry::Screw {center,axis:k,angle:1.,advance:advance*dot(axis,k)/angle})
    }
    /// The point of the start's circle at its angle `θ` (its frame's `x` towards `y`), and its
    /// rate there.
    pub fn circle(&self,th: f64) -> (V,V) {
        let (s,c) = th.dsin_cos();
        (self.frame.at([self.r*c,self.r*s,0.]),self.frame.dir([-self.r*s,self.r*c,0.]))
    }
    /// How far the start's circle's centre stands from the screw's axis; `None` for no screw.
    pub(crate) fn offset(&self) -> Option<f64> {
        let Carry::Screw {center,axis,..} = self.carry else { return None };
        let k = crate::util::space::normalised(axis)?;
        let o = sub(self.frame.o,center);
        Some(norm(sub(o,scale(k,dot(o,k)))))
    }
    /// **How far round the screw's axis the pipe's circle reaches** either way from its centre, as
    /// an angle about the axis (the circle seen from the axis), or `None` where it reaches the axis
    /// or round it: then two of its points a turn apart along one helix are nearer than a turn.
    /// (The circle's offset from its centre, square to the axis, is at most `r` long.)
    pub fn spread(&self) -> Option<f64> {
        let d = self.offset()?;
        (self.r < d).then(|| (self.r/d).dasin())
    }
    /// **Where the pipe comes back onto itself** (#780 L1, X5: a ball screwed through more than a
    /// turn at a lead short of its diameter): the points `c(θ₁)` of the start's circle onto which
    /// the screw, turned on by `t` radians within `span`, carries a point `c(θ₂)` of the same circle
    /// — `c(θ₁) = S(t) c(θ₂)`, three equations in `(θ₁, θ₂, t)`. Each root is the foot of a helix
    /// along which the pipe's stretch at the screw's turn `φ` meets its stretch at `φ + t`: in the
    /// screw's helical coordinates `(ρ, ψ, ζ = z − κψ)` the screw is a shift in `ψ`, so two of the
    /// circle's points meet under it where they stand at one `ρ` and their `ζ` differ by a whole
    /// number of turns' rise, `t` then their `ψ` apart less those turns. Isolated by the Krawczyk
    /// operator over the system's Jacobian enclosed in intervals (`util::isolate::solve`, #814). The
    /// trivial roots (`t = 0`, `θ₁ = θ₂`, the pipe's own points) are kept
    /// out by `span`: the caller holds it clear of `[−2w, 2w]`, `w` the circle's `spread`, where only
    /// they and a fold would stand. `None` where the pipe's screw does not turn or the search gave
    /// up.
    pub fn returns(&self,span: [f64;2],tol: f64) -> Option<Vec<[f64;3]>> {
        let screw = self.radian()?;
        let at = |[th1,th2,t]: [f64;3]| { let (p,dp) = self.circle(th1); let (q,dq) = self.circle(th2); (p,dp,screw.at(q,t),screw.dir(dq,t)) };
        let f = |x: [f64;3]| -> ([f64;3],[[f64;3];3]) {
            let (p,dp,q,dq) = at(x);
            let dt = screw.rate(q);
            (std::array::from_fn(|i| p[i]-q[i]),std::array::from_fn(|i| [dp[i],-dq[i],-dt[i]]))
        };
        let reach = self.offset()?+self.r;
        // `F` and its Jacobian `[c'(θ₁), −S(t) c'(θ₂), −rate]` in intervals (#814)
        use crate::enclose::{conic_at,sub3,Carried};
        use crate::util::interval::Iv;
        let over = |b: &[[f64;2];3]| -> ([Iv;3],[[Iv;3];3]) {
            let [a,b,t] = b.map(|s| Iv::new(s[0],s[1]));
            let ((p,dp),(q,dq)) = (conic_at(&self.frame,self.r,self.r,a),conic_at(&self.frame,self.r,self.r,b));
            let screwed = Carried::new(&screw,t);
            let sq = screwed.at(q);
            let (rq,dt) = (screwed.dir(dq),screwed.rate(sq));
            (sub3(p,sq),std::array::from_fn(|i| [dp[i],-rq[i],-dt[i]]))
        };
        let sys = crate::util::isolate::Closures {at:&f,over:&over};
        let size = reach.max(1e-300);
        let width = tol*1e-2/size;
        let near = |x: [f64;3]| { let (p,_,q,_) = at(x); crate::util::space::distance(p,q) <= tol };
        let tau = std::f64::consts::TAU;
        let found = crate::util::isolate::solve::<3>(&sys,[[0.,tau],[0.,tau],span],width,&near).ok()?;
        // a root on the seam `θ = 0 = 2π` is found at both: once
        let apart = |a: f64,b: f64| { let d = (a-b).rem_euclid(tau); d.min(tau-d) };
        let mut out: Vec<[f64;3]> = Vec::new();
        for r in found {
            let x = [r.at[0].rem_euclid(tau),r.at[1].rem_euclid(tau),r.at[2]];
            if !out.iter().any(|y| apart(y[0],x[0])*self.r <= tol && apart(y[1],x[1])*self.r <= tol && (y[2]-x[2]).abs()*size <= tol) {
                out.push(x)
            }
        }
        Some(out)
    }
}

impl Blend {
    /// **A swept section's patch of its numbers**: the edge `a` over `ta`, its image `b` over `tb`
    /// carried back to the start, the carry, and whether the pair runs round once.
    pub fn of(a: Curve,ta: [f64;2],b: Curve,tb: [f64;2],carry: Carry,closed: bool) -> Blend {
        Blend {a,ta,b,tb,carry,closed,kept:BlendKept::default()}
    }
    /// Where, strictly inside its `u` from 0 to 1, either of its sections stops being smooth: each
    /// one's breaks (`Curve::breaks`) at its own fraction of `u`, in order, each once.
    pub(crate) fn breaks(&self) -> Vec<f64> {
        let mut out = Vec::new();
        for (c,t) in [(&self.a,self.ta),(&self.b,self.tb)] {
            let (lo,hi) = (t[0].min(t[1]),t[0].max(t[1]));
            out.extend(c.breaks([lo,hi]).into_iter().map(|k| (k-t[0])/(t[1]-t[0])).filter(|&u| u > 0. && u < 1.));
        }
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }
    /// **The box the patch keeps within over the parameters `[u, v]`** (#847): a face's piece of a
    /// sheet, where the ring its whole sections turn in (`Surface::bounds_over`) stands for the
    /// whole sheet turned about its axis — a sliver of a cell beside a screwed edge's sheet read as
    /// a hundred millimetres across, its interior sought over all of that. `S(u, v)` carries a
    /// point between the sections' points at `u` (in the box of their stretches over the range,
    /// which is convex) by the screw at `v`: the turns over the range keep a box within the box of
    /// its corners' arcs (each turned box the hull of its corners turned), and the advance steps
    /// that along the axis. `None` for a range that is no range.
    fn bounds_reached(&self,[[u0,u1],[v0,v1]]: [[f64;2];2]) -> Option<Box3> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        if ![u0,u1,v0,v1].iter().all(|x| x.is_finite()) || u0 > u1 || v0 > v1 { return None }
        let stretch = |t: [f64;2]| { let (a,b) = (t[0]+u0*(t[1]-t[0]),t[0]+u1*(t[1]-t[0])); [a.min(b),a.max(b)] };
        let mut sections = self.a.bounds(stretch(self.ta));
        widen(&mut sections,self.b.bounds(stretch(self.tb)));
        Some(screwed_over(center,axis,angle,advance,[v0,v1],sections))
    }
    /// Each section's point and rate at the fraction `u` of its run.
    fn ends(&self,u: f64) -> ((V,V),(V,V)) {
        (self.a.d1(self.ta[0]+u*(self.ta[1]-self.ta[0])),self.b.d1(self.tb[0]+u*(self.tb[1]-self.tb[0])))
    }
    /// **The patch's own size**: the diagonal of the box its two sections fill, before they are
    /// carried — what its sections are one by (`tolerance`), and its foot near by no more than
    /// (`reach`), wherever it stands. The sections' and not the whole sweep's: a wire's coil comes
    /// back within its pitch of itself however long it runs, and a tube is as thin as its section.
    /// A section's box is its own where that is a closed form or its poles' (a line, a conic, a
    /// spline); any other's (a traced one's box is a projection a chord, and this is asked at every
    /// foot) the box of its ends and its middle, no larger.
    fn size(&self) -> f64 {
        let section = |c: &Curve,t: [f64;2]| match c {
            Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) | Curve::BSpline(_) => c.bounds(t),
            _ => hull([t[0],0.5*(t[0]+t[1]),t[1]].map(|x| c.point(x))),
        };
        let mut sections = section(&self.a,self.ta);
        widen(&mut sections,section(&self.b,self.tb));
        diagonal(sections)
    }
    /// **The length the patch's foot is near by** (`NEAR`, `ON_PATCH`): its own size, and no more
    /// than a screw's rise a turn where one carries it. A section screwed round comes back within
    /// its pitch of itself however long the section is, and about the axis it twists within the
    /// rise a radian; read by the section alone, a long one screwed a fine lead kept a foot settled
    /// near a point a turn's part away from it (#1004: the screw's domain, its edges 116 long
    /// screwed thirty turns at a lead of 1, kept a stationary foot 0.099 off a point of its own
    /// rim, a tenth of the lead, and a thread with sharp crests that built was refused).
    fn reach(&self) -> f64 {
        let size = self.size();
        match self.carry {
            // (the axis a unit: `Carry::turn`'s)
            Carry::Screw {angle,advance,..} if angle != 0. && advance != 0. =>
                size.min((advance*std::f64::consts::TAU/angle).abs()),
            _ => size,
        }
    }
    /// `S`, `S_u`, `S_v`.
    pub fn d1(&self,[u,v]: Uv) -> (V,V,V) {
        let ((a,da),(b,db)) = self.ends(u);
        let p = add(scale(a,1.-v),scale(b,v));
        let pu = add(scale(da,(1.-v)*(self.ta[1]-self.ta[0])),scale(db,v*(self.tb[1]-self.tb[0])));
        let q = self.carry.at(p,v);
        (q,self.carry.dir(pu,v),add(self.carry.dir(sub(b,a),v),self.carry.rate(q)))
    }
    /// **`inverse` read cold** (#1038): as `inverse`, from no foot this thread found before — the
    /// foot a function of `p` and the patch alone, what a place is decided from
    /// (`query::Located::face_place`).
    pub(crate) fn inverse_cold(&self,p: V) -> Uv { self.inverse_from(p,false) }
    /// The parameters of the point of the patch nearest `p`: Gauss–Newton from the last foot this
    /// thread found on it where that settles near `p` (a mesh asks of one corner after the next, as
    /// of a face family's wall); else from the nearest of a grid, `v` held to `[0, 1]` and `u` too
    /// unless the patch runs round.  A section screwed through more than a turn has a sheet for
    /// each turn, so beside the grid each `u`'s point is tried where the screw turns it to face `p`
    /// (`turned_to`): a grid spaced along `v` alone would start on the next turn of a coil as
    /// readily as on its own.
    pub fn inverse(&self,p: V) -> Uv { self.inverse_from(p,true) }
    /// `inverse`, from the last foot this thread found and keeping its own where `warmed`, from no
    /// foot found before and keeping none otherwise (`inverse_cold`).
    fn inverse_from(&self,p: V,warmed: bool) -> Uv {
        let key = self as *const Blend as usize;
        let last = || if warmed { crate::util::warm::get(crate::util::warm::Kind::Blend,key) } else { None };
        // a build past its budget searches no further (#780 R3): the last foot found, or the patch's
        // middle, stands for it, and the build is refused by its budget whatever it makes of it
        if !crate::util::meter::charge(crate::util::meter::Stage::Inverse,1,|| (p,"a swept sheet's inverse".into())) {
            return last().unwrap_or([0.5,0.5])
        }
        // a level circle's sheet is read level with `p` first: a sheet thinner than the warm start's
        // reach (a round rim screwed a short lead) has its other side within it
        if let Some(uv) = self.level_circle_uv(p) { return self.newton(p,uv) }
        // a ball's pipe is read off its spine, exactly: no warm start, which may settle on a foot
        // on the far side of the tube or on the next turn of the coil, no search, and no polish
        // (Gauss–Newton from a far point's foot on an end circle, `v` held, swings `u` round it)
        if let Some(uv) = self.pipe_uv(p) { return uv }
        // a fitted section carried by its own carry is read off the motion's invariants (#880 Q1b),
        // before the warm start: on a sheet that comes back near itself, a warm foot settles on the
        // wrong stretch within the warm start's reach (on the leaning torus's sheet, 1.5e-2 off a
        // point of its own rim)
        if let Some(uv) = self.carried_uv(p) { return uv }
        let warm = last().map(|f| self.newton(p,f))
            .filter(|&uv| crate::util::space::distance(self.d1(uv).0,p) <= NEAR*self.reach());
        let uv = warm.or_else(|| self.from_level(p)).unwrap_or_else(|| self.searched(p));
        if warmed { crate::util::warm::put(crate::util::warm::Kind::Blend,key,uv) }
        uv
    }
    /// **`inverse` for a fitted section carried by its own carry, off the motion's invariants** (#880
    /// Q1b: a piece of a tool's contact carried over a roll, `contacts::carried`): `S(u, v) = carry_v(a(u))`,
    /// and the carry leaves unchanged a point's shadow on the plane square to a slide, its radius and
    /// height about a turn's axis, and its radius and its height along the helix (`z − c φ`, `c` the
    /// rise a radian, modulo a turn's rise) about a screw's. So the point's `u` is where the section
    /// stands nearest it in those coordinates, sought along the section at eight points a span and
    /// closed on by golden section, and its `v` the height it is carried to (a turn's, the angle),
    /// then polished by Newton. A grid spaced along the section seeds a long section's foot on the
    /// wrong stretch of it (a torus's contact under a screw, one closed curve through both its seams,
    /// read sixteen points round). `None` for any other patch: a section of another kind, or a blend
    /// between two curves.
    fn carried_uv(&self,p: V) -> Option<Uv> {
        let feet = self.carried_feet(p)?;
        feet.into_iter().map(|(_,_,uv)| (crate::util::space::distance(self.d1(uv).0,p),uv)).min_by(|x,y| x.0.total_cmp(&y.0)).map(|x| x.1)
    }
    /// **How far `p`'s path under this patch's carry stands from its section's paths**, in the carry's
    /// invariants (`carried_uv`): the least gap, and the `v` (unclamped) the section's nearest point is
    /// carried to to stand level with `p`. Two paths of one carry are one or apart: where the gap is
    /// nought, `p`'s path lies in the patch, shifted by that `v` along it; where it is not, it meets
    /// the patch nowhere. `None` for any patch `carried_uv` does not read.
    pub fn carried_gap(&self,p: V) -> Option<(f64,f64)> {
        self.carried_feet(p)?.into_iter().map(|(g,v,_)| (g,v)).min_by(|x,y| x.0.total_cmp(&y.0))
    }
    /// `carried_uv`'s feet of `p`: each seed's gap in the invariants, its `v` unclamped, and its
    /// parameters polished by Newton.
    fn carried_feet(&self,p: V) -> Option<Vec<(f64,f64,Uv)>> {
        let (Curve::BSpline(spline),Curve::BSpline(image)) = (&self.a,&self.b) else { return None };
        if self.ta != self.tb { return None }
        if !Arc::ptr_eq(spline,image) {
            let near = tolerance(self.size());
            let same = |t: f64| crate::util::space::distance(self.a.point(t),self.b.point(t)) <= near;
            if ![self.ta[0],0.5*(self.ta[0]+self.ta[1]),self.ta[1]].into_iter().all(same) { return None }
        }
        // the carry's invariants: a slide's shadow on the plane square to it (its frame's x and y);
        // a turn's radius and height about its axis; a screw's radius and height along the helix,
        // the angle about the axis read for the turn or the height's lead
        let (frame,lead,pitch) = match self.carry {
            Carry::Line {delta} => { if !(norm(delta) > 0.) { return None } (Frame::about([0.;3],delta),None,None) }
            Carry::Screw {angle,..} if angle == 0. => return None,
            Carry::Screw {center,axis,advance,..} if advance == 0. => (Frame::about(center,axis),None,None),
            Carry::Screw {center,axis,angle,advance} => {
                let lead = advance/angle;
                (Frame::about(center,axis),Some(lead),Some((std::f64::consts::TAU*lead).abs()))
            }
        };
        let slide = matches!(self.carry,Carry::Line {..});
        // a point's invariant coordinates in the carry's frame, its height and its angle about the axis
        let read = |x: V| -> ([f64;2],f64,f64) {
            let l = frame.local(x);
            let angle = if slide { 0. } else { l[1].datan2(l[0]) };
            let held = if slide { [l[0],l[1]] } else { [(l[0]*l[0]+l[1]*l[1]).sqrt(),lead.map_or(l[2],|c| l[2]-c*angle)] };
            (held,l[2],angle)
        };
        let (held,height,angle) = read(p);
        let gap = |x: V| -> f64 {
            let (h,..) = read(x);
            let mut d = h[1]-held[1];
            if let Some(pitch) = pitch { d = (d+0.5*pitch).rem_euclid(pitch)-0.5*pitch }
            ((h[0]-held[0]).powi(2)+d*d).sqrt()
        };
        // along the section: eight points a span, sampled once a section (`carried_samples`); every
        // local least of the samples' gap a seed, the four least closed on (`roots::brent`), each
        // polished by Newton, and the nearest in space kept (a long section can come back near
        // itself in the invariants, its other stretch carried to another height)
        let samples = carried_samples(self,spline,self.ta);
        let gaps: Vec<f64> = samples.iter().map(|&(_,x)| gap(x)).collect();
        let n = gaps.len();
        let mut seeds: Vec<usize> = (0..n).filter(|&i| (i == 0 || gaps[i] <= gaps[i-1]) && (i+1 == n || gaps[i] <= gaps[i+1])).collect();
        seeds.sort_by(|&x,&y| gaps[x].total_cmp(&gaps[y]));
        seeds.truncate(4);
        let span = self.ta[1]-self.ta[0];
        let mut feet = Vec::with_capacity(seeds.len());
        for k in seeds {
            let (lo,hi) = (samples[k.saturating_sub(1)].0,samples[(k+1).min(n-1)].0);
            // (to a hundred-millionth of the section: Newton polishes it)
            let t = crate::util::roots::brent(&|t| gap(self.a.point(t)),lo,hi,1e-8*span.abs(),80,|_,_| false).at;
            let (_,h,a) = read(self.a.point(t));
            let v = match self.carry {
                Carry::Line {delta} => (height-h)/norm(delta),
                Carry::Screw {advance,..} if advance != 0. => (height-h)/advance,
                Carry::Screw {angle: turn,..} => {
                    // the turn from the section's point to `p`'s, the one in the patch's run nearest it
                    let tau = std::f64::consts::TAU;
                    let turns = (turn.abs()/tau).ceil() as i64+1;
                    (-turns..=turns).map(|m| (angle-a+tau*m as f64)/turn).min_by(|x,y| (x.clamp(0.,1.)-x).abs().total_cmp(&(y.clamp(0.,1.)-y).abs())).unwrap_or(0.)
                }
            };
            feet.push((gap(self.a.point(t)),v,self.newton(p,[(t-self.ta[0])/span,v.clamp(0.,1.)])));
        }
        Some(feet)
    }
    /// **`inverse` for a line square to a screw's axis, screwed** (`build::screwed`'s sheet): the
    /// screw lifts every point of the line alike, so the ruling level with `p` is at the `v` its
    /// height gives, and its point nearest `p` a point of the patch in closed form. Newton from
    /// there settles on a foot of the patch no farther than that start — for `p` nearer the sheet
    /// than its turns stand apart, its nearest — with no search. `None` for any other patch, or `p`
    /// level with none of its rulings.
    fn from_level(&self,p: V) -> Option<Uv> {
        let start = self.screwed_line().filter(ScrewedLine::level).and_then(|line| self.level_uv(&line,p))?;
        let start = [if self.closed { start[0] } else { start[0].clamp(0.,1.) },start[1]];
        let uv = self.newton(p,start);
        let far = |uv: Uv| crate::util::space::distance(self.d1(uv).0,p);
        // (no farther but by the rounding of the point's coordinates: from a start on `p` itself,
        // Newton's foot is as near, and may read a few units in their last place farther — #1004,
        // a point of the domain's rim refused so, and searched onto the next turn 0.63 off)
        (far(uv) <= far(start)*(1.+1e-12)+4.*f64::EPSILON*(1.+norm(p))).then_some(uv)
    }
    /// **The line this patch screws, where it is one** (`build::screwed`'s sheet: a line and its
    /// own image carried by a screw, so `S(u, v) = carry_v(p₀ + u Δ)`): the one reading every closed
    /// form of such a sheet starts from. Its image is read as the line itself where the two ends
    /// stand within rounding of its own.
    pub(crate) fn screwed_line(&self) -> Option<ScrewedLine> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let (Curve::Line {..},Curve::Line {..}) = (&self.a,&self.b) else { return None };
        let k = unit(axis);
        let (p0,p1) = (self.a.point(self.ta[0]),self.a.point(self.ta[1]));
        let near = tolerance(crate::util::space::distance(p0,p1));
        let same = |q: V,p: V| crate::util::space::distance(q,p) <= near;
        if angle == 0. || !same(self.b.point(self.tb[0]),p0) || !same(self.b.point(self.tb[1]),p1) { return None }
        Some(ScrewedLine {centre:center,axis:k,angle,rise:advance*dot(axis,k),p0,run:sub(p1,p0)})
    }
    /// The parameters of the point of a level line's ruling level with `p` nearest it: `v` from its
    /// height, `u` its foot along that ruling. `None` past the patch's `v`.
    fn level_uv(&self,line: &ScrewedLine,p: V) -> Option<Uv> {
        let v = line.v_at(p);
        if !(0.0..=1.0).contains(&v) { return None }
        let (s0,su,_) = self.d1([0.,v]);
        Some([dot(sub(p,s0),su)/dot(su,su),v])
    }
    /// **The parameters of a level circle's screwed sheet level with `p`** (a round rim under a
    /// screw, `build::screwed` of a disc, #721 F2c5): the circle square to the screw's axis rises
    /// alike all round, so the circle level with `p` is at the `v` its height gives, and the screw
    /// turned back from there brings `p` into the circle's own plane, where its angle is the `u` of
    /// the circle's point nearest it. `None` for any other patch, or `p` level with none of its
    /// circles.
    fn level_circle_uv(&self,p: V) -> Option<Uv> {
        let c = self.level_circle()?;
        let v = c.v_at(p);
        if !(0.0..=1.0).contains(&v) { return None }
        Some([self.u_round(&c.frame,sub(c.back(p,v),c.frame.o)),v])
    }
    /// The `u` of the point of a circle this patch screws that faces `d` (an offset from its centre,
    /// screwed back to the start's circle, whose frame is `f`) about it: its angle in the circle's
    /// plane, as a fraction of the edge's run.
    fn u_round(&self,f: &Frame,d: V) -> f64 {
        let th = dot(d,f.y).datan2(dot(d,f.x));
        ((th-self.ta[0]).rem_euclid(std::f64::consts::TAU)/(self.ta[1]-self.ta[0])).rem_euclid(1.)
    }
    /// The `u` of a circle's angle `θ` round it, its `ta` the circle's parameters: its parameter
    /// a turn or less on from `ta[0]`, over the span (past `1` beyond an arc's end).
    pub(crate) fn u_of_angle(&self,th: f64) -> f64 {
        let t = self.ta[0]+(th-self.ta[0]).rem_euclid(std::f64::consts::TAU);
        (t-self.ta[0])/(self.ta[1]-self.ta[0])
    }
    /// **The level circle this patch screws, where it is one** (`build::screwed` of a disc: a
    /// circle square to the screw's axis and its own image carried, `S(u, v) = carry_v(c + r (cos θ
    /// x + sin θ y))`), the one reading its closed forms start from: the meeting of its sheet with a
    /// line (`query`), with planes and cylinders along the axis (`ssi`), its inverse.
    pub(crate) fn level_circle(&self) -> Option<LevelCircle> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let (Curve::Circle(f,r),Curve::Circle(..)) = (&self.a,&self.b) else { return None };
        let k = unit(axis);
        if norm(cross(f.z,k)) > 1e-12 || angle == 0. || advance == 0. { return None }
        let near = tolerance(r.abs());
        let same = |q: V,x: V| crate::util::space::distance(q,x) <= near;
        let span = self.ta[1]-self.ta[0];
        if !(0..3).all(|i| same(self.b.point(self.tb[0]+(self.tb[1]-self.tb[0])*i as f64/2.),self.a.point(self.ta[0]+span*i as f64/2.))) { return None }
        Some(LevelCircle {centre:center,axis:k,angle,rise:advance*dot(axis,k),frame:*f,r:r.abs()})
    }
    /// **The pipe this patch is, where it is one** (`build::screwed` of a ball's great circle
    /// square to its centre's velocity: the side of the solid a ball sweeps under a screw, #721
    /// F2c5, #780 C1): a whole circle and its own image carried by a screw, square to its centre's
    /// velocity there, under a screw that climbs (a turn's is a torus's patch). The screw carries the
    /// circle's plane with the helix its centre runs along,
    /// so every carried circle stands square to that helix where it is, and the patch is the tube
    /// of the circle's radius about it. `None` for any other patch.
    pub fn pipe(&self) -> Option<Pipe> {
        let Carry::Screw {angle,advance,..} = self.carry else { return None };
        let (Curve::Circle(f,r),Curve::Circle(g,s)) = (&self.a,&self.b) else { return None };
        if !self.closed || angle == 0. || advance == 0. { return None }
        // the image carried back the circle itself, read off the two frames (asked at every inverse,
        // so no point of either circle is evaluated)
        let same = |q: V,x: V,scale: f64| crate::util::space::distance(q,x) <= tolerance(scale);
        let size = r.abs();
        if !(same(g.o,f.o,size) && same(g.x,f.x,1.) && same(g.y,f.y,1.) && (s-r).abs() <= tolerance(size) && self.ta == self.tb) { return None }
        let along = crate::util::space::normalised(self.carry.rate(f.o))?;
        (norm(cross(f.z,along)) <= 1e-9).then_some(Pipe {carry:self.carry,frame:*f,r:r.abs()})
    }
    /// **The parameters of a pipe's point nearest `p`, read off its spine** (#780 C1): the tube's
    /// normals all pass through the spine square to it, so each foot of `p` on the patch lies on
    /// the circle about a foot of `p` on the helix, or on an end circle (`Pipe::feet`); the circle's
    /// `v`, and its `u` the angle of `p` screwed back to the start's circle, in its plane. The
    /// nearest of them. `None` for any other patch, or where the spine's search gave up.
    fn pipe_uv(&self,p: V) -> Option<Uv> {
        let pipe = self.pipe()?;
        let (_,v,d) = pipe.nearest_feet(p)?.into_iter().map(|v| { let d = sub(pipe.back(p,v),pipe.frame.o); (pipe.off_back(d),v,d) })
            .min_by(|x,y| x.0.total_cmp(&y.0))?;
        Some([self.u_round(&pipe.frame,d),v])
    }
    /// `inverse` from the nearest of the grid and the turned points.
    fn searched(&self,p: V) -> Uv {
        const N: usize = GRID;
        let (ends,points) = self.grid();
        let (_,uv) = (0..=N).map(|i| {
            let u = i as f64/N as f64;
            let (d,v) = self.nearest_among(&points[i*(N+1)..(i+1)*(N+1)],ends[i],p,N);
            (d,[u,v])
        }).fold((f64::INFINITY,[0.;2]),|best,x| if x.0 < best.0 { x } else { best });
        self.newton(p,uv)
    }
    /// **The grid a cold search starts from, read once** (`searched`): the sections' points at each
    /// of `GRID + 1` steps of `u`, and the patch's at each of as many steps of `v` there, row by row
    /// — `nearest_v`'s samples, a function of the patch alone. Read again at every search, they
    /// were most of a threaded nut's cut, whose points far off a coil's sheet each searched it.
    fn grid(&self) -> &(Vec<(V,V)>,Vec<V>) {
        self.kept.grid.get(|| {
            let n = GRID;
            let ends: Vec<(V,V)> = (0..=n).map(|i| { let ((a,_),(b,_)) = self.ends(i as f64/n as f64); (a,b) }).collect();
            let points = ends.iter().flat_map(|&ab| (0..=n).map(move |j| self.point_between(ab,j as f64/n as f64))).collect();
            (ends,points)
        })
    }
    /// The seed along `v` for the point at `u` nearest `p`, and its distance: the nearest of `n + 1`
    /// samples along `v` and of the points where the screw turns it to face `p` (`turned_to`). A
    /// rail screwed many turns passes a pitch from `p` on each, and samples standing farther apart
    /// than that alone may seed the foot on another turn (#886).
    fn nearest_v(&self,u: f64,p: V,n: usize) -> (f64,f64) {
        // (the sections read at `u` once, and at each `v` the point alone: `d1`'s, to the bit, with
        // none of its rates — a coil's search read each sample's rates, three turns, and both
        // sections again)
        let ((a,_),(b,_)) = self.ends(u);
        let samples: Vec<V> = (0..=n).map(|j| self.point_between((a,b),j as f64/n as f64)).collect();
        self.nearest_among(&samples,(a,b),p,n)
    }
    /// `nearest_v` from its `n + 1` samples along `v` read beforehand, `(a, b)` the sections' points.
    fn nearest_among(&self,samples: &[V],(a,b): (V,V),p: V,n: usize) -> (f64,f64) {
        let mut best = (f64::INFINITY,0.);
        let turned = self.turned_to((a,b),p);
        for (j,&q) in samples.iter().enumerate() {
            let d = crate::util::space::distance(q,p);
            if d < best.0 { best = (d,j as f64/n as f64); }
        }
        for v in turned {
            let d = crate::util::space::distance(self.point_between((a,b),v),p);
            if d < best.0 { best = (d,v); }
        }
        best
    }
    /// The patch's point at `v` between the sections' points `(a, b)` at one `u`: `d1`'s `S`.
    fn point_between(&self,(a,b): (V,V),v: f64) -> V { self.carry.at(add(scale(a,1.-v),scale(b,v)),v) }
    /// Where along `v` a screw turns the section's point at one `u` to face `p` about its axis, the
    /// sections' points there `(a, b)`: every such `v` in `[0, 1]` (one a turn), none for a step
    /// along a line or a point on the axis.
    fn turned_to(&self,(a,b): (V,V),p: V) -> Vec<f64> {
        let Carry::Screw {center,axis,angle,..} = self.carry else { return Vec::new() };
        if !(angle.abs() > 0.) { return Vec::new() }
        // the angle about the axis read off the start's point (a seed only: where the section's
        // image differs from it, the turn of the point between them is near the screw's)
        let x = self.point_between((a,b),0.);
        let radial = |q: V| { let d = sub(q,center); sub(d,scale(axis,dot(d,axis))) };
        let (rx,rp) = (radial(x),radial(p));
        if !(norm(rx) > 0. && norm(rp) > 0.) { return Vec::new() }
        let phi = dot(axis,cross(rx,rp)).datan2(dot(rx,rp));
        let tau = std::f64::consts::TAU;
        let turns = (angle.abs()/tau).ceil() as i64+1;
        (-turns..=turns).map(|k| (phi+tau*k as f64)/angle).filter(|v| (0.0..=1.0).contains(v)).collect()
    }
    /// Gauss–Newton for the parameters of the patch's point nearest `p`, from `uv`.
    fn newton(&self,p: V,mut uv: Uv) -> Uv {
        for _ in 0..30 {
            let (x,su,sv) = self.d1(uv);
            let e = sub(x,p);
            let (a11,a12,a22) = (dot(su,su),dot(su,sv),dot(sv,sv));
            let (b1,b2) = (dot(su,e),dot(sv,e));
            let det = a11*a22-a12*a12;
            if !(det.abs() > 0.) { break }
            let (du,dv) = ((a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det);
            let mut next = [uv[0]-du,(uv[1]-dv).clamp(0.,1.)];
            next[0] = if self.closed { next[0] } else { next[0].clamp(0.,1.) };
            let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
            uv = next;
            if moved < 1e-15 { break }
        }
        // **settled with `v` held at the patch's edge, `u` polished alone there** (#880 Q1b S5): the
        // coupled step, clamped, stops where the clamp holds it, a point of a sheet's end rim where
        // its two rates nearly agree 3.8e-8 along the rim (a loop broken in its parameters at the
        // kernel's tolerance, the torus screwed through a rod); taken as the walk's every step, it
        // held other feet at the edge that the coupled step leaves for the inside (the box screwed
        // inside a rod, its tunnel's volume 0.015 off)
        if uv[1] <= 0. || uv[1] >= 1. {
            for _ in 0..30 {
                let (x,su,_) = self.d1(uv);
                let a11 = dot(su,su);
                if !(a11 > 0.) { break }
                let du = dot(su,sub(x,p))/a11;
                let u = if self.closed { uv[0]-du } else { (uv[0]-du).clamp(0.,1.) };
                let moved = (u-uv[0]).abs();
                uv[0] = u;
                if moved < 1e-15 { break }
            }
        }
        if self.closed { uv[0] = uv[0].rem_euclid(1.); }
        uv
    }
    pub(crate) fn moved(&self,m: &Rigid) -> Blend {
        Blend::of(self.a.moved(m),self.ta,self.b.moved(m),self.tb,self.carry.moved(m),self.closed)
    }
    /// The length over which the patch turns appreciably: its edges' and, carried round an
    /// axis, the least distance of its sections from it.
    fn feature(&self) -> f64 {
        let edge = |c: &Curve| match c { Curve::Circle(_,r) => *r,Curve::BSpline(_) => least_radius(c),_ => f64::INFINITY };
        let mut f = edge(&self.a).min(edge(&self.b));
        if let Carry::Screw {center,axis,..} = self.carry {
            for k in 0..=8 { for j in 0..=2 {
                let x = self.d1([k as f64/8.,j as f64/2.]).0;
                f = f.min(norm(cross(sub(x,center),axis)));
            } }
        }
        let size = crate::util::space::distance(self.d1([0.,0.]).0,self.d1([1.,1.]).0)+crate::util::space::distance(self.d1([0.,1.]).0,self.d1([1.,0.]).0);
        f.min(size.max(f64::MIN_POSITIVE))
    }
}

/// A patch's side of `p`: the distance along the normal at its nearest point `uv` — or, where the
/// normal is not defined there (a tangent vanishing), the normal a step toward `middle`, and failing
/// that the direction to the point itself.
fn patch_side(p: V,uv: Uv,middle: Uv,d1: &dyn Fn(Uv) -> (V,V,V)) -> (f64,V) {
    let x = d1(uv).0;
    let normal = |uv: Uv| { let (_,su,sv) = d1(uv); crate::util::space::normalised(cross(su,sv)) };
    let inward = [uv[0]+(middle[0]-uv[0])*1e-6,uv[1]+(middle[1]-uv[1])*1e-6];
    let d = sub(p,x);
    let n = normal(uv).or_else(|| normal(inward)).unwrap_or_else(|| crate::util::space::normalised(d).unwrap_or([0.,0.,1.]));
    (dot(d,n),n)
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
/// reads turns its curvature off at the edge. `None` where it does not settle, or settles farther
/// past the domain than the domain is wide — save along a way the sheet is one straight span
/// (`straight`), whose continuation is the line it lies on, exactly, however far it runs. **On a
/// sheet closed along `u` (`Net::closes_u`) no foot is past it that way**: each step is taken round
/// by the domain's width, so a foot near the closing line is read on the sheet beyond it — a warm
/// start carried once round the sheet is not carried off it onto its end spans' polynomials.
fn continued_foot(n: &super::nurbs::Net,p: V,mut uv: Uv) -> Option<Uv> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let size = (u1-u0).abs().max((v1-v0).abs());
    let on = 1e-12*(1.+dot(p,p).sqrt());
    let closed = n.closes_u();
    let round = |u: f64| if closed && u.is_finite() && !(u >= u0 && u <= u1) { around(u,u0,u1-u0) } else { u };
    uv[0] = round(uv[0]);
    for _ in 0..40 {
        let [x,xu,xv,xuu,xuv,xvv] = n.d2_continued(uv[0],uv[1]);
        let e = sub(x,p);
        let gap = dot(e,e).sqrt();
        let square = |d: V| dot(e,d).abs() <= 1e-12*gap*dot(d,d).sqrt();
        if gap <= on || (square(xu) && square(xv)) { break }
        let ([a11,a12,a22],[b1,b2]) = foot_model(e,[xu,xv,xuu,xuv,xvv]);
        let det = a11*a22-a12*a12;
        if !(det.abs() > 0.) { return None }
        let step = [(a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det];
        uv = [round(uv[0]-step[0]),uv[1]-step[1]];
        if step[0].abs().max(step[1].abs()) <= 1e-15*(1.+size) { break }
    }
    let past = |k: usize,[lo,hi]: [f64;2]| if straight(n,k) { 0. } else { (lo-uv[k]).max(uv[k]-hi) };
    let past = past(0,[u0,u1]).max(past(1,[v0,v1]));
    (uv[0].is_finite() && uv[1].is_finite() && past <= size).then_some(uv)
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
/// that settles `d` off within a thousandth of the sheet's size (`NEAR`) — a point on an offset
/// stands too far off for `net_inverse`'s warm start, which then searched the whole sheet at every
/// reading — else from its foot on the sheet itself; that foot where the continuation's does not
/// settle.
fn offset_foot(n: &std::sync::Arc<super::nurbs::Net>,p: V,d: f64) -> Uv {
    use crate::util::warm::{get,put,Kind};
    let key = &**n as *const _ as usize;
    let warm = get(Kind::Net,key).and_then(|s| continued_foot(n,p,s))
        .filter(|&uv| (crate::util::space::distance(n.d2_continued(uv[0],uv[1])[0],p)-d.abs()).abs() <= NEAR*net_size(n));
    let uv = warm.unwrap_or_else(|| { let uv = net_inverse(n,p); continued_foot(n,p,uv).unwrap_or(uv) });
    put(Kind::Net,key,uv);
    uv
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

/// The middle of a sheet's domain.
fn net_middle(n: &super::nurbs::Net) -> Uv { let [[u0,u1],[v0,v1]] = n.domain(); [(u0+u1)/2.,(v0+v1)/2.] }

/// Gauss–Newton for the parameters of a B-spline sheet's point nearest `p`, from `uv` and held to
/// the domain: where it reaches a foot — on the sheet, off it along its normal (to a millionth of a
/// radian), or held at the domain's edge with the point beyond it — or `None` where it does not
/// settle.
fn net_newton(n: &super::nurbs::Net,p: V,mut uv: Uv) -> Option<Uv> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let size = 1.+(u1-u0).abs().max((v1-v0).abs());
    let on = 1e-12*(1.+dot(p,p).sqrt());
    uv = [uv[0].clamp(u0,u1),uv[1].clamp(v0,v1)];
    for _ in 0..30 {
        let [x,xu,xv,xuu,xuv,xvv] = n.d2(uv[0],uv[1]);
        let e = sub(x,p);
        let gap = dot(e,e).sqrt();
        let square = |d: V| dot(e,d).abs() <= 1e-6*gap*dot(d,d).sqrt();
        if gap <= on || (square(xu) && square(xv)) { return Some(uv) }
        let ([a11,a12,a22],[b1,b2]) = foot_model(e,[xu,xv,xuu,xuv,xvv]);
        // a parameter at the domain's edge with the descent pushing it out is held there, and the
        // other found alone (the joint step would keep moving it along the edge)
        let held_u = (uv[0] <= u0 && b1 > 0.) || (uv[0] >= u1 && b1 < 0.);
        let held_v = (uv[1] <= v0 && b2 > 0.) || (uv[1] >= v1 && b2 < 0.);
        let next = match (held_u,held_v) {
            (true,true) => return Some(uv),
            (true,false) => { if !(a22 > 0.) { return None } [uv[0],(uv[1]-b2/a22).clamp(v0,v1)] }
            (false,true) => { if !(a11 > 0.) { return None } [(uv[0]-b1/a11).clamp(u0,u1),uv[1]] }
            (false,false) => {
                let det = a11*a22-a12*a12;
                if !(det.abs() > 0.) { return None }
                [(uv[0]-(a22*b1-a12*b2)/det).clamp(u0,u1),(uv[1]-(a11*b2-a12*b1)/det).clamp(v0,v1)]
            }
        };
        // a step that moves farther off is halved back toward where it began
        let mut next = next;
        for _ in 0..8 {
            let f = sub(n.point(next[0],next[1]),p);
            if dot(f,f) <= dot(e,e) { break }
            next = [(uv[0]+next[0])/2.,(uv[1]+next[1])/2.];
        }
        let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
        uv = next;
        // still: at a foot, or at the domain's edge with the point beyond it (the nearest the domain has)
        if moved <= 1e-14*size { return Some(uv) }
        // settled along the edge: the free parameter's gap square to the surface, and the descent
        // still pushing the held one out. Where it no longer does, the edge is let go and the next
        // step is a joint one: the free parameter settled first can leave the held one pulled
        // back in (a point inside a bilinear wall, held at its rim while its height was wrong,
        // returned on the rim a long way off, and the point read outside the face, #796)
        if held_u || held_v {
            let (x,xu,xv) = n.d1(uv[0],uv[1]);
            let e = sub(x,p);
            let gap = dot(e,e).sqrt();
            let (d,out) = if held_u { (xv,(uv[0] <= u0 && dot(xu,e) > 0.) || (uv[0] >= u1 && dot(xu,e) < 0.)) }
                else { (xu,(uv[1] <= v0 && dot(xv,e) > 0.) || (uv[1] >= v1 && dot(xv,e) < 0.)) };
            if out && dot(e,d).abs() <= 1e-9*gap*dot(d,d).sqrt() { return Some(uv) }
        }
    }
    None
}


/// The parameters of a B-spline sheet's point nearest `p`: Gauss–Newton from the last foot this
/// thread found on it where `p` is near the sheet there (within a thousandth of the sheet's size —
/// off the surface a local foot need not be the nearest); else from the nearest pole's Greville
/// parameters (the net of a fitted sheet lies close to it); where that does not settle, from the
/// nearest of a grid across its knot spans.
fn net_inverse(net: &std::sync::Arc<super::nurbs::Net>,p: V) -> Uv { net_search(net,p,true) }

/// `net_inverse`, from the thread's last foot on the sheet and keeping this one (`warmed`), or
/// **cold: a function of the point alone**. A warm start is kept where its foot stands within a
/// thousandth of the sheet's size (`NEAR`) of the nearest span's box — the nearest to that, and no
/// nearer — so on a sheet coming back within that of itself the foot read depends on what was asked
/// before:
/// `Surface::inverse_near`, which takes the whole sheet's foot only where it is strictly nearer than
/// Newton's from its hint, searches cold (benchy's face #27487, its corner crumpled back within
/// 9.5e-5 of its corner vertex: the vertex read on itself as one edge's end and on the crumple as
/// the next's start, a loop broken in parameters where the file's is whole).
fn net_search(net: &std::sync::Arc<super::nurbs::Net>,p: V,warmed: bool) -> Uv {
    let n: &super::nurbs::Net = net;
    let key = n as *const _ as usize;
    let size = net_size(net);
    let near = NEAR*size;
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
    let newton = |uv: Uv| if n.weights.is_some() { net_settle(n,p,uv).map(|(_,uv)| uv) } else { net_newton(n,p,uv) };
    let indexed = || -> Option<Uv> {
        let foot = |uv: Uv| (crate::util::space::distance(n.point(uv[0],uv[1]),p),uv);
        // (a warm foot within `near` of the point is kept whatever the nearest box: no box is nearer
        // than nought — so the boxes are not searched for it, most asks of a march along the sheet)
        let warm = start.and_then(newton).map(foot);
        if let Some((d,uv)) = warm { if d <= near { return Some(uv) } }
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
        if let Some((_,uv)) = warm.filter(|&(d,_)| d <= least+near) { return Some(uv) }
        nearest.iter().filter(|c| c.1 != usize::MAX).filter_map(|&(_,i)| {
            let [su,sv] = index.spans[i];
            newton([0.5*(su[0]+su[1]),0.5*(sv[0]+sv[1])]).map(foot)
        }).min_by(|a,b| a.0.total_cmp(&b.0)).filter(|&(d,_)| d <= least+near).map(|(_,uv)| uv)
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
            let Some((d,uv)) = net_settle(n,p,[super::nurbs::greville(&n.uknots,n.du,at.0),super::nurbs::greville(&n.vknots,n.dv,at.1)]) else { continue };
            if best.is_none_or(|b| d < b.0) { best = Some((d,uv)); }
            if d <= on || inside(uv) { break }
        }
        match best { Some((_,uv)) => uv,None => net_grid_inverse(n,p) }
    });
    // this sheet's foot first, the rest after it, the oldest dropped
    if warmed { crate::util::warm::put(crate::util::warm::Kind::Net,key,uv); }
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
fn net_settle(n: &super::nurbs::Net,p: V,start: Uv) -> Option<(f64,Uv)> {
    let gap = |uv: Uv| crate::util::space::distance(n.point(uv[0],uv[1]),p);
    let uv = net_newton(n,p,start)?;
    let d = gap(uv);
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
        if same(n.point(with(at,along)[0],with(at,along)[1]),n.point(with(other,along)[0],with(other,along)[1])) {
            starts.push(with(other,along));
        }
    }
    let foot = n.point(uv[0],uv[1]);
    for (k,[a,z]) in [[u0,u1],[v0,v1]].into_iter().enumerate() {
        // a row along the other parameter at this one's edge, collapsed to a point, the foot by it
        // (on it, or stuck beside it: the rate along the row vanishing there)
        let (o0,o1) = if k == 0 { (v0,v1) } else { (u0,u1) };
        let with = |x: f64,y: f64| if k == 0 { [x,y] } else { [y,x] };
        for at in [a,z] {
            let q = |y: f64| { let w = with(at,y); n.point(w[0],w[1]) };
            let pole = q(o0);
            if !(same(pole,q(o1)) && same(pole,q(0.5*(o0+o1)))) { continue }
            if !(crate::util::space::distance(foot,pole) <= 1e3*d) { continue }
            let inward = if at == a { 1e-3*(z-a) } else { -1e-3*(z-a) };
            for j in 0..4 { poles.push((k,at,with(at+inward,o0+(o1-o0)*(j as f64+0.5)/4.))); }
        }
    }
    let mut best = (d,uv);
    for s in starts { if let Some(w) = net_newton(n,p,s) { let e = gap(w); if e < best.0 { best = (e,w); } } }
    for (k,at,s) in poles { let w = pole_newton(n,p,s,k,at); let e = gap(w); if e < best.0 { best = (e,w); } }
    Some(best)
}

/// Gauss–Newton for a sheet's foot of `p` beside a pole, the row of parameter `k` at `at`
/// collapsed: a step that would cross the row goes halfway to it instead, so the foot is never
/// held on the row, where the rate along it vanishes and no step moves the other parameter.
fn pole_newton(n: &super::nurbs::Net,p: V,mut uv: Uv,k: usize,at: f64) -> Uv {
    let [[u0,u1],[v0,v1]] = n.domain();
    let ([lo,hi],size) = ([[u0,u1],[v0,v1]][1-k],1.+(u1-u0).abs().max((v1-v0).abs()));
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
fn least_radius(c: &Curve) -> f64 {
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
            | Surface::Torus(f,_,_) | Surface::Extrusion(f,_) | Surface::Revolution(f,_) | Surface::Blend(f,_) | Surface::BSpline(f,_)
            | Surface::Family(f,_) | Surface::Offset(f,..) | Surface::Tube(f,..) => f,
            Surface::Affine(m) => &m.frame }
    }
    pub fn kind(&self) -> &'static str {
        match self { Surface::Plane(_) => "plane",Surface::Cylinder(..) => "cylinder",Surface::Cone(..) => "cone",
            Surface::Sphere(..) => "sphere",Surface::Affine(..) => "affine",Surface::Torus(..) => "torus",Surface::Extrusion(..) => "extrusion",
            Surface::Revolution(..) => "revolution",Surface::Blend(..) => "blend",Surface::BSpline(..) => "bspline",Surface::Family(..) => "family",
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
            Surface::Blend(_,b) => [b.closed.then_some(1.),None],
            Surface::Family(_,w) => [w.period(),w.ring_period()],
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
            Surface::Blend(_,b) => matches!(b.carry,Carry::Line {..}),
            // a ruled surface's offset is ruled only where it is developable
            Surface::Sphere(..) | Surface::Torus(..) | Surface::Revolution(..) | Surface::BSpline(..)
                | Surface::Family(..) | Surface::Offset(..) | Surface::Tube(..) => false,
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
        if let Surface::Blend(_,b) = self {
            let mut sections = b.a.bounds(b.ta);
            widen(&mut sections,b.b.bounds(b.tb));
            let patch = match b.carry {
                Carry::Screw {center,axis,angle,advance} => screwed_over(center,axis,angle,advance,[0.,1.],sections),
                Carry::Line {..} => unreachable!("a blend carried along a line is ruled"),
            };
            // both bound the face, so their common part does
            return b.bounds_reached(range()).map_or(patch,|part| common(part,patch))
        }
        self.bounds_in(range())
    }
    /// `bounds_over` the parameters `[u, v]`, of a surface not ruled nor a blend.
    fn bounds_in(&self,[u,v]: [[f64;2];2]) -> Box3 {
        match self {
            Surface::Affine(m) => m.of.turned_bounds(&m.map,[u,v]).unwrap_or_else(|| boxed(&m.map,m.of.bounds_over(|| [u,v]))),
            // a family's wall by the ranges its numbers keep to over the stations it reaches
            Surface::Family(_,w) => w.bounds(v),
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
                let (x,d) = c.d1(u);
                return (add(x,scale(f.z,v)),d,f.z)
            }
            Surface::Revolution(f,c) => {
                let (x,d) = c.d1(v);
                let (q,e) = (f.local(x),f.dir_local(d));
                let turn = |q: V| [q[0]*cu-q[1]*su,q[0]*su+q[1]*cu,q[2]];
                let r = turn(q);
                return (f.at(r),f.dir([-r[1],r[0],0.]),f.dir(turn(e)))
            }
            Surface::Blend(_,b) => return b.d1([u,v]),
            Surface::Family(_,w) => return w.d1([u,v]),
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
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        }
    }
    pub fn point(&self,uv: Uv) -> V { self.d1(uv).0 }
    /// `S_u × S_v` (not unit; zero at a pole or apex).
    pub(crate) fn normal_raw(&self,uv: Uv) -> V { let (_,su,sv) = self.d1(uv); cross(su,sv) }
    /// The unit normal, where it is defined.
    pub fn normal(&self,uv: Uv) -> Option<V> { crate::util::space::normalised(self.normal_raw(uv)) }
    /// How far its two rates stand from running together at `uv`: `|S_u × S_v|` over `|S_u| |S_v|`,
    /// the sine of the angle between them. Nought along a swept sheet's fold, the fold point's path,
    /// and below `NEAR_FOLD` beside it.
    #[doc(hidden)]
    pub fn area_factor(&self,uv: Uv) -> f64 { let (_,su,sv) = self.d1(uv); norm(cross(su,sv))/(norm(su)*norm(sv)).max(1e-300) }
    /// The parameters of the surface point nearest `p`, `u` within its period where periodic
    /// (`[0, 2π)`, or `[0, 1)` for a loft face running round). For a
    /// point on the surface this is exact to rounding; off it, the foot of the normal through it
    /// (on the axis, where every `u` is nearest, `u = 0`).
    /// `inverse`, where the point's parameters are known to be near `hint`: a sheet's from there by
    /// Newton where that lands on the surface (within a millionth of the patch's own size,
    /// `ON_PATCH`: an edge's point on the face), and globally otherwise — off the surface a local
    /// foot need not be the nearest. Any other surface's in closed form as ever.
    /// A B-spline sheet's, a wall's or a swept section's foot of `p` found by Newton from `hint`
    /// alone (a local search: the nearest foot where the hint is nearest it), or none where it does
    /// not settle.
    #[doc(hidden)]
    pub fn foot_from(&self,p: V,hint: Uv) -> Option<Uv> {
        match self { Surface::BSpline(_,n) => net_newton(n,p,hint),Surface::Family(_,w) => Some(w.newton(p,hint)),
            Surface::Blend(_,b) => Some(b.newton(p,hint)),
            Surface::Affine(m) => Some(m.foot(p,|| hint)),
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
            Surface::Blend(_,b) => Some(crate::util::space::distance(p,b.d1(b.inverse(p)).0)),
            Surface::Family(_,w) => Some(crate::util::space::distance(p,w.d1(w.inverse(p)).0)),
            Surface::Revolution(..) | Surface::Extrusion(..) => Some(crate::util::space::distance(p,self.point(self.inverse(p)))),
            Surface::Affine(m) => m.off_patch(p),
            _ => None,
        }
    }
    pub fn inverse_near(&self,p: V,hint: Uv) -> Uv {
        match self {
            Surface::Affine(m) => m.inverse_near(p,hint),
            // a point's foot on the offset is its foot on the sheet, along the same normal
            Surface::Offset(_,n,d) => continued_foot(n,p,hint).unwrap_or_else(|| offset_foot(n,p,*d)),
            // (off the sheet, the foot by Newton kept where the whole sheet searched finds none
            // nearer: a file's edge standing off its face by its tolerance, its foot read on the
            // side of a closed sheet's seam the hint is on, #993; the sheet searched cold, so the
            // foot is a function of the point and the hint alone, `net_search`)
            Surface::BSpline(_,n) => match net_newton(n,p,hint) {
                Some(uv) => {
                    let (d,size) = (crate::util::space::distance(n.point(uv[0],uv[1]),p),net_size(n));
                    if d <= ON_PATCH*size { return uv }
                    let far = net_search(n,p,false);
                    if crate::util::space::distance(n.point(far[0],far[1]),p) < d-tolerance(size) { far } else { uv }
                }
                None => net_search(n,p,false),
            },
            // from the hint where it settles on the wall near `p`, else the whole wall searched
            Surface::Family(_,w) => {
                let uv = w.newton(p,hint);
                if crate::util::space::distance(w.d1(uv).0,p) <= ON_PATCH*w.size() { uv } else { w.inverse(p) }
            }
            // a swept section's patch likewise
            Surface::Blend(_,b) => {
                let uv = b.newton(p,hint);
                if crate::util::space::distance(b.d1(uv).0,p) <= ON_PATCH**b.kept.reach.get(|| b.reach()) { uv } else { b.inverse(p) }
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
                let t = foot(f.at([x,y,0.]),0)?;
                Some([t,dot(sub(p,c.point(t)),f.z)])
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
    /// a torus also its foot on the meridian across the axis (`across`), the nearest the face may
    /// hold where it is trimmed to the side of the axis the other is not.
    pub(crate) fn feet(&self,p: V) -> [Option<Uv>;2] {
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
            Surface::Family(_,w) => w.inverse_cold(p),
            Surface::Blend(_,b) => b.inverse_cold(p),
            _ => self.inverse(p),
        }
    }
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
            Surface::Blend(_,b) => return b.inverse(p),
            Surface::BSpline(_,n) => return net_inverse(n,p),
            Surface::Family(_,w) => return w.inverse(p),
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
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
                | Surface::Affine(..) | Surface::Offset(..) | Surface::Tube(..) => unreachable!(),
        }
    }
    /// How hard a point is to invert onto the surface: 0 a plane's (exact), 1 an analytic one's
    /// (a closed form; a sphere's or a cylinder's affine image too), 2 the swept and fitted ones'
    /// and any other image's (searched). Of two curves for one edge, the one a face on the harder
    /// surface was built on is kept (`sew`), so its pcurve stays as built.
    pub(crate) fn inversion(&self) -> u8 {
        match self {
            Surface::Plane(_) => 0,
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => 1,
            Surface::Affine(m) => if m.quadric.is_some() { 1 } else { 2 },
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
                | Surface::Offset(..) | Surface::Tube(..) => 2,
        }
    }
    /// Whether the surface has an offset in closed form: the analytic kinds, not the swept and
    /// fitted ones nor an affine image (an ellipsoid's offset is no quadric).
    pub fn has_offset(&self) -> bool {
        !matches!(self,Surface::Affine(..) | Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..)
            | Surface::Family(..) | Surface::Offset(..))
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
            Surface::Affine(..) | Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..)
                | Surface::Family(..) | Surface::Offset(..) => None,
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
            || self.draft().is_some()
    }
    /// The draft a blend is (`parallel::Draft::of`): a drafted curve's side, read by what it is
    /// made of. None for any other surface.
    pub(crate) fn draft(&self) -> Option<super::parallel::Draft> {
        match self { Surface::Blend(_,b) => super::parallel::Draft::of(b),_ => None }
    }
    /// **What stands `d` off the surface, exactly, whatever its kind**: `offset`, in closed form,
    /// else a sheet's offset read by its signed distance (`Surface::Offset`), its points and
    /// partials from the sheet's own and its second partials (an offset's offset by the sum) — a
    /// spline or an ellipse swept along a line read as the sheet it is (`swept_net`), and a
    /// drafted curve's side as the draft it is (`parallel::Draft`: the blend of the curve's
    /// parallels moved on, exactly). `None` where `offset` has none, where a draft's offset would
    /// fold, and for a kind whose second partials are not read (any other curve swept, a curve
    /// turned, any other blend, a family's wall, an image).
    pub fn parallel(&self,d: f64,tol: f64) -> Option<Offset> {
        match self {
            Surface::BSpline(f,n) => Some(Offset::Surface(Surface::Offset(*f,n.clone(),d))),
            Surface::Offset(f,n,e) => Some(Offset::Surface(Surface::Offset(*f,n.clone(),e+d))),
            Surface::Extrusion(f,_) => self.swept_net().map(|n| Offset::Surface(Surface::Offset(*f,Arc::new(n),d))),
            // a draft's offset is a draft (`parallel::Draft`): the blend of its sections moved on
            // (its frame kept at its near section's ordinate, as `build::drafted` places it)
            Surface::Blend(f,_) => {
                let from = self.draft()?;
                let to = from.offset(d)?;
                let o = add(f.o,scale(f.z,to.ends[0][0]-from.ends[0][0]));
                Some(Offset::Surface(Surface::Blend(Frame {o,..*f},Arc::new(to.blend()?))))
            }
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
    /// a sheet's offset (`Surface::Offset`), a spline swept along a line read as its sheet
    /// (`swept_net`, both its parameters its own). `None` where a radius reaches nothing, and
    /// for any other kind.
    pub fn normal_moved(&self,d: f64) -> Option<Surface> {
        if !self.has_normal_moved() { return None }
        match *self {
            Surface::Cone(f,r,a) => {
                // `N = cos α ρ̂ − sin α z`, the same along each generator
                let (sa,ca) = a.dsin_cos();
                Some(Surface::Cone(Frame {o:f.at([0.,0.,-d*sa]),..f},r+d*ca,a))
            }
            // the rest as `parallel` reads them, a radius taken to nothing none
            _ => self.parallel(d,0.).and_then(Offset::surface),
        }
    }
    /// Whether `normal_moved` reads the surface moved along its normal with its parameters kept:
    /// the analytic kinds but the affine image, a sheet and its offset, a spline swept along a line.
    pub(crate) fn has_normal_moved(&self) -> bool {
        match self {
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)
                | Surface::BSpline(..) | Surface::Offset(..) | Surface::Tube(..) => true,
            Surface::Extrusion(_,c) => matches!(**c,Curve::BSpline(_)),
            Surface::Affine(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::Family(..) => false,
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
        let net = super::nurbs::Net::of(b.degree,1,b.knots.clone(),vec![-reach,-reach,reach,reach],b.poles.iter().map(|&p| vec![add(p,scale(f.z,-reach)),add(p,scale(f.z,reach))]).collect(),b.weights.as_ref().map(|w| w.iter().map(|&w| vec![w,w]).collect()));
        net.check().ok().map(|_| net)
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
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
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
            // a loft's face: the distance along the normal at the nearest point of the patch — or,
            // where the normal is not defined there (an edge's tangent vanishing), the normal a
            // step toward the patch's middle, and failing that the direction to the point itself
            Surface::Blend(_,b) => Some(patch_side(p,b.inverse(p),[0.5,0.5],&|uv| b.d1(uv))),
            // a family's wall likewise, toward the middle of its domain
            Surface::Family(_,w) => {
                let [a,z] = w.span();
                Some(patch_side(p,w.inverse(p),[0.5,(a+z)/2.],&|uv| w.d1(uv)))
            }
            // a B-spline sheet likewise, toward the middle of its domain
            Surface::BSpline(_,n) => Some(patch_side(p,net_inverse(n,p),net_middle(n),&|[u,v]| n.d1(u,v))),
            Surface::Affine(m) => Some(m.side(p)),
            // the sheet's distance on its continuation (`offset_foot`) less `d`, its gradient the
            // sheet's normal there
            Surface::Offset(_,n,d) => {
                let (x,g) = patch_side(p,offset_foot(n,p,*d),net_middle(n),&|[u,v]| { let [x,xu,xv,..] = n.d2_continued(u,v); (x,xu,xv) });
                Some((x-d,g))
            }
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
    /// distance is to the layer the hint's foot is on and not to the nearest; on any other surface,
    /// or where Newton's method does not settle, `side`.
    pub(crate) fn side_from(&self,p: V,hint: Option<Uv>) -> (f64,V) {
        if let (Surface::BSpline(_,n),Some(h)) = (self,hint) {
            if let Some(uv) = net_newton(n,p,h) { return patch_side(p,uv,net_middle(n),&|[u,v]| n.d1(u,v)) }
        }
        self.side(p)
    }
    /// A point's foot on a B-spline sheet searched cold (`net_search`: a function of the point
    /// alone); none on any other surface.
    pub(crate) fn sheet_foot(&self,p: V) -> Option<Uv> {
        match self { Surface::BSpline(_,n) => Some(net_search(n,p,false)),_ => None }
    }
    /// Whether the surface is a patch over a domain with an edge — a curve's swept or turned, a
    /// loft's, a sheet, a family's wall, or an image of one — whose inverse takes a point off it
    /// onto its rim, and whose signed distance runs on past that rim along its extension.
    pub(crate) fn bounded(&self) -> bool {
        match self {
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..) => true,
            Surface::Affine(m) => m.of.bounded(),
            _ => false,
        }
    }
    /// Whether no closed form says where a meeting with it may lie: a sheet, a family's wall, or an
    /// image of one.
    pub(crate) fn sheet(&self) -> bool {
        match self { Surface::BSpline(..) | Surface::Family(..) | Surface::Offset(..) => true,Surface::Affine(m) => m.of.sheet(),_ => false }
    }
    /// Whether `inverse` is the nearest point, not only a foot of the normal: the plane, the
    /// cylinder, the cone, the sphere and the torus, and a sphere's or a cylinder's image.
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
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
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
            Surface::Blend(_,ref b) => b.feature(),
            Surface::Family(_,ref w) => w.feature(),
            // a length a sheet turns over: a sixteenth of its poles' spread (an offset's the
            // sheet's: the spread is no radius of curvature to take `d` from)
            Surface::BSpline(_,ref n) | Surface::Offset(_,ref n,_) => (net_size(n)/16.).max(f64::MIN_POSITIVE),
            // round the tube, or along a curve bending tighter
            Surface::Tube(_,ref c,r) => { let bend = tube_bend(c); if bend > 0. { r.min(bend) } else { r } }
        }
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
            Surface::Blend(f,ref b) => Surface::Blend(f.moved(m),Arc::new(b.moved(m))),
            Surface::Family(f,ref w) => Surface::Family(f.moved(m),Arc::new(w.moved(m))),
            Surface::BSpline(f,ref n) => Surface::BSpline(f.moved(m),Arc::new(net_moved(n,m))),
        }
    }
    /// **The surface reflected by the improper motion `m`** (#578), placed right-handed again
    /// (`Frame::rehanded`): a plane and a B-spline sheet by their normal, an extrusion by its `y`
    /// (its section's frame, which no parameter reads), and a surface of revolution by its `y`,
    /// which runs its `u` the other way — whether it does is returned beside it, so a face's
    /// pcurves follow.  Refused for a blend and a family's wall, whose sweeps a reflection
    /// would turn the other way.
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
            Surface::Blend(..) | Surface::Family(..) => return Err(KernelError::failed(
                "a swept section's face is not reflected yet: a mirrored body is drawn of planes, \
                 surfaces of revolution, extrusions and B-spline sheets")),
        })
    }
    /// Where, strictly inside `[a, b]` of parameter `k` (0 for u, 1 for v), the surface stops
    /// being smooth: its swept curve's knots.
    pub fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        match (self,k) {
            (Surface::Extrusion(_,c) | Surface::Tube(_,c,_),0) | (Surface::Revolution(_,c),1) => c.breaks(span),
            // a loft's edges break at their knots, each at its own fraction of `u`
            (Surface::BSpline(_,n) | Surface::Offset(_,n,_),k) => n.breaks(k,span),
            // a family's wall at its edge's knots, and at the joints of its pieces
            (Surface::Family(_,w),k) => w.breaks(k,span),
            (Surface::Affine(m),k) => m.of.breaks(k,span),
            (Surface::Blend(_,b),0) => {
                let mut out = b.breaks();
                out.retain(|&u| u > span[0].min(span[1]) && u < span[0].max(span[1]));
                out
            }
            _ => vec![],
        }
    }
    /// Whether the surface is one of revolution about its frame's `z` axis — every one but a swept
    /// curve's extrusion, a loft face, an affine image (an ellipsoid of revolution too) and the
    /// plane, which is one about its normal through any point.
    pub fn axis(&self) -> Option<(V,V)> {
        match self { Surface::Plane(_) | Surface::Affine(..) | Surface::Extrusion(..) | Surface::Blend(..) | Surface::BSpline(..) | Surface::Family(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,_ => { let f = self.frame(); Some((f.o,f.z)) } }
    }
}

/// **A line screwed** (`Blend::screwed_line`): the screw's centre and unit axis, its turn and its
/// rise along that axis over the patch's `v`, and the line's point at `u = 0` and its run to `u = 1`.
#[derive(Clone,Copy,Debug,PartialEq)]
pub(crate) struct ScrewedLine { pub centre: V,pub axis: V,pub angle: f64,pub rise: f64,pub p0: V,pub run: V }

impl ScrewedLine {
    /// Whether the line runs square to the axis, so the screw lifts every point of it alike and a
    /// point's ruling is the one level with it.
    pub(crate) fn level(&self) -> bool { self.rise != 0. && dot(self.run,self.axis).abs() <= 1e-12*norm(self.run) }
    /// The rise a radian of the turn.
    pub(crate) fn pitch(&self) -> f64 { self.rise/self.angle }
    /// The `v` of the ruling level with `p` (a level line's).
    pub(crate) fn v_at(&self,p: V) -> f64 { dot(sub(p,self.p0),self.axis)/self.rise }
    /// The line's point at `u = 0` turned to `v`, about the centre (its rise left off), and its run
    /// turned likewise.
    fn turned(&self,v: f64) -> (V,V) {
        let t = self.angle*v;
        (Carry::turn(self.axis,t,sub(self.p0,self.centre)),Carry::turn(self.axis,t,self.run))
    }
}

/// **A plane's meeting with a sheet a line screws into** (`build::screwed`'s `Blend` of a line and
/// itself carried by a screw, `S(u, v) = carry_v(A₀ + u Δ)`), in closed form: the sheet's ruling at
/// `v` crosses the plane `n·x = h` where `α(v) + u β(v) = 0`, `α = n·S(0, v) − h` and
/// `β = n·S_u(v)`, so the curve is `S(−α/β, v)`, its parameter the sheet's `v`. Where `β` has a
/// root the ruling there runs parallel to the plane and the curve runs off to infinity — unless
/// the plane holds that ruling (`held`, their `v`s), where the sheet is tangent to the plane at one
/// point of it and the curve crosses the ruling there: about the nearest held ruling `α` and `β`
/// are read as their differences from it, each exact to rounding however near (`cos − 1` as
/// `−2 sin²`), so the curve runs through that point as smoothly as anywhere.
#[derive(Clone,Debug,PartialEq)]
pub struct SheetCut { pub blend: Arc<Blend>,pub n: V,pub h: f64,pub held: Vec<f64>,line: ScrewedLine,speed: f64 }

impl SheetCut {
    /// The cut of `blend`'s sheet by the plane `n·x = h`, holding the rulings at `held`; `None`
    /// where the sheet is no screwed line's.
    pub fn new(blend: Arc<Blend>,n: V,h: f64,held: Vec<f64>) -> Option<SheetCut> {
        let line = blend.screwed_line()?;
        let mut cut = SheetCut {blend,n,h,held,line,speed:0.};
        cut.speed = cut.patch_speed();
        Some(cut)
    }
    /// **The curve's greatest speed where it stands on its patch** (`Curve::speed`; off it, it runs
    /// to infinity): read at even samples of its parameter and at samples over each stretch where
    /// it may stand on the sheet's `u` within `[−1, 2]` (`on_patch`) — beside a pole, where its
    /// ruling runs nearly parallel to the plane, its whole stretch on the patch can be a
    /// ten-thousandth of its parameter wide, no even sample on it, and its speed read as nought.
    fn patch_speed(&self) -> f64 {
        let speed = |v: f64| {
            let (u,du) = self.u(v);
            (-1.0..=2.).contains(&u).then(|| { let (_,su,sv) = self.blend.d1([u,v]); norm(add(scale(su,du),sv)) })
        };
        let even = (0..=64).map(|j| j as f64/64.);
        let stretches = self.on_patch([-1.,2.]);
        let within = stretches.iter().flat_map(|&[a,b]| (0..=16).map(move |j| a+(b-a)*j as f64/16.));
        even.chain(within).filter_map(speed).fold(0.,f64::max)
    }
    /// The curve's greatest speed where it stands on its patch (`patch_speed`).
    pub(crate) fn speed(&self) -> f64 { self.speed }
    /// The held ruling nearest `v`.
    fn nearest(&self,v: f64) -> Option<f64> { self.held.iter().copied().min_by(|a,b| (a-v).abs().total_cmp(&(b-v).abs())) }
    /// `α′` and `β′` at the ruling whose turned point and run are `(r, d)`.
    fn rates(&self,(r,d): (V,V)) -> (f64,f64) {
        let ScrewedLine {axis:k,angle,rise,..} = self.line;
        (dot(self.n,add(scale(cross(k,r),angle),scale(k,rise))),angle*dot(self.n,cross(k,d)))
    }
    /// `α`, `β` and their rates at `v`.
    pub(crate) fn coefficients(&self,v: f64) -> (f64,f64,f64,f64) {
        let ScrewedLine {centre,axis:k,angle,rise,..} = self.line;
        let n = self.n;
        let rd = self.line.turned(v);
        let (da,db) = self.rates(rd);
        match self.nearest(v) {
            Some(at) => {
                // a vector's turn by `t` less itself: (cos t − 1) w⊥ + sin t (k × w)
                let t = angle*(v-at);
                let (s,half) = (t.dsin(),(0.5*t).dsin());
                let less = |w: V| add(scale(sub(w,scale(k,dot(k,w))),-2.*half*half),scale(cross(k,w),s));
                let (r0,d0) = self.line.turned(at);
                (dot(n,less(r0))+dot(n,k)*rise*(v-at),dot(n,less(d0)),da,db)
            }
            None => (dot(n,add(add(centre,rd.0),scale(k,rise*v)))-self.h,dot(n,rd.1),da,db),
        }
    }
    /// `u(v) = −α/β` and its rate; at a held ruling, their limits.
    pub fn u(&self,v: f64) -> (f64,f64) {
        if let Some(at) = self.nearest(v).filter(|&at| (v-at).abs() <= 1e-7) {
            // α ≈ α₁ δ + α₂ δ²/2, β likewise: u ≈ −(α₁ + α₂ δ/2) / (β₁ + β₂ δ/2)
            let ScrewedLine {axis:k,angle,..} = self.line;
            let (r,d) = self.line.turned(at);
            let (a1,b1) = self.rates((r,d));
            let (a2,b2) = (angle*angle*dot(self.n,cross(k,cross(k,r))),angle*angle*dot(self.n,cross(k,cross(k,d))));
            let delta = v-at;
            return (-(a1+0.5*a2*delta)/(b1+0.5*b2*delta),-(a2*b1-a1*b2)/(2.*b1*b1))
        }
        let (a,b,da,db) = self.coefficients(v);
        (-a/b,-(da*b-a*db)/(b*b))
    }
    /// The sheet's `v` at `p`: a level line's, its height over the rise; else the sheet's inverse.
    fn v_of(&self,p: V) -> f64 { if self.line.level() { self.line.v_at(p) } else { self.blend.inverse(p)[1] } }
    /// The length of the line's run, `|Δ|`.
    pub(crate) fn run(&self) -> f64 { norm(self.line.run) }
    /// The `u` at which the ruling through `q` (a point of the sheet) passes it.
    pub(crate) fn rule_at(&self,q: V) -> f64 {
        let v = self.v_of(q);
        let (s0,su,_) = self.blend.d1([0.,v]);
        dot(sub(q,s0),su)/dot(su,su)
    }
    /// The curve's point at `v`.
    pub fn point(&self,v: f64) -> V { self.d1(v).0 }
    /// The screwed line whose sheet it cuts.
    pub(crate) fn line(&self) -> &ScrewedLine { &self.line }
    /// **The held ruling a line is**: the `v` of the ruling the plane holds that lies along the line
    /// through `p` along `d` (its points at `u = 0` and `u = 1` each within `tol` of it) — where the
    /// cut crosses that line, at `point(v)`, the one point the sheet touches the plane at along it.
    /// `None` where the line is no held ruling.
    pub(crate) fn held_along(&self,p: V,d: V,tol: f64) -> Option<f64> {
        let d = crate::util::space::normalised(d)?;
        let off = |q: V| { let w = sub(q,p); norm(sub(w,scale(d,dot(w,d)))) };
        self.held.iter().copied().find(|&at| {
            let (s0,su,_) = self.blend.d1([0.,at]);
            off(s0) <= tol && off(add(s0,su)) <= tol
        })
    }
    /// `C` and `C'` at `v`.
    fn d1(&self,v: f64) -> (V,V) {
        let (u,du) = self.u(v);
        let (q,su,sv) = self.blend.d1([u,v]);
        (q,add(scale(su,du),sv))
    }
    /// The curve moved by `m`.
    fn moved(&self,m: &Rigid) -> SheetCut {
        let n = m.vector(self.n);
        let blend = Arc::new(self.blend.moved(m));
        SheetCut {line:blend.screwed_line().expect("a screwed line moved is one"),blend,n,h:dot(n,m.point(scale(self.n,self.h))),held:self.held.clone(),
            speed:self.speed}
    }
}

/// How much longer one of a traced curve's chords may be than its neighbour's, and how far (the
/// cosine of the angle) the two may turn, for the parabola through their points to be read between
/// them (`Traced::between`).
const SMOOTH_RATIO: f64 = 8.;
const SMOOTH_COS: f64 = 0.95;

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
    carried: Option<Arc<Vec<f64>>>,read: std::sync::OnceLock<Arc<super::traced::Read>>,
    /// Its points' feet on its sheets, read once (`Traced::feet`).
    feet: Feet,
    /// Each chord's sag at its middle, read once where asked (`Traced::sag`).
    sags: std::sync::OnceLock<Vec<std::sync::OnceLock<f64>>>,
}

/// **A traced curve's points' feet on its B-spline sheets** (`Traced::feet`), read once and kept
/// beside it: a function of the curve alone, so two curves are alike whatever either holds.
#[derive(Clone,Debug,Default)]
pub(crate) struct Feet(std::sync::OnceLock<Vec<[Option<Uv>;2]>>);

impl PartialEq for Traced {
    fn eq(&self,o: &Traced) -> bool {
        self.a == o.a && self.b == o.b && self.pts == o.pts && self.closed == o.closed && self.carried == o.carried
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
        Traced {a,b,pts,closed,carried:None,read:std::sync::OnceLock::new(),feet:Feet::default(),sags:std::sync::OnceLock::new()}
    }
    /// **The trace `from` carried onto `a` and `b`, its points to `pts`** (moved, reflected or
    /// mapped point for point): its parameter at each point `from`'s, so what was placed on `from`
    /// by its parameter is where it was on this (`traced::read`).
    pub(crate) fn carried(a: Surface,b: Surface,pts: Vec<V>,from: &Traced) -> Traced {
        let at = (pts.len() == from.pts.len() && pts.len() >= 2).then(|| Arc::new(from.read().at.clone()));
        Traced {a,b,pts,closed:from.closed,carried:at,read:std::sync::OnceLock::new(),feet:Feet::default(),sags:std::sync::OnceLock::new()}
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
    /// The point of both surfaces nearest `q`, by minimum-norm Newton steps.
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
            let Some(step) = crate::util::roots::least_norm_step(&[ga,gb],&[fa,fb]) else { break };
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
    pub(crate) fn at(&self,t: f64) -> V { self.projected(self.guess(t),self.hint(t)).0 }
    /// The feet `at` reads each sheet from at `t`: those of the point nearest it along its stretch.
    pub(crate) fn hint(&self,t: f64) -> [Option<Uv>;2] {
        let (i,f) = self.locate(t);
        self.feet().get(if f <= 0.5 { i } else { i+1 }).copied().unwrap_or([None,None])
    }
    /// **Each of its points' feet on its B-spline sheets, on the layer the march put it on**: the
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
            let newton = |s: &Surface,p: V,h: Uv| match s { Surface::BSpline(_,n) => net_newton(n,p,h).filter(|&uv| lands(s,p,uv)),_ => None };
            let mut out: Vec<[Option<Uv>;2]> = Vec::with_capacity(self.pts.len());
            let mut searched: Vec<[bool;2]> = Vec::with_capacity(self.pts.len());
            for (j,&p) in self.pts.iter().enumerate() {
                let (mut f,mut by) = ([None;2],[false;2]);
                for (k,s) in sheets.into_iter().enumerate() {
                    if !matches!(s,Surface::BSpline(..)) { continue }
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
        let (g,dg,_) = self.guess_d2(t);
        let (p,grads) = self.projected(g,self.hint(t));
        match super::traced::tangent(grads,dg) {
            Some(tn) => (p,scale(tn,dot(tn,dg))),
            None => (p,self.differenced(t)),
        }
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
    /// A loft face's rail: its blend at `u` as `v` runs, the curve's parameter `v`.
    Iso(Arc<Blend>,f64),
    /// A plane's meeting with a sheet a line screws into (`SheetCut`), the curve's parameter the
    /// sheet's `v`.
    SheetCut(Arc<SheetCut>),
    /// A face family's rail (#243 L2): its wall at `u` as the family runs, the curve's parameter
    /// the running number `s`.
    Rail(Arc<super::family::Sheet>,f64),
    /// A face family's rim: its wall at the station `s`, the curve's parameter the fraction `u` of
    /// the edge's run.
    Rim(Arc<super::family::Sheet>,f64),
    /// The image of a curve under an affine map (`affine::MappedCurve`): a rail or rim under a
    /// map that does not carry its surface to its own kind, or a pcurve read at its edge's
    /// parameter once the edge's curve is written anew (`Curve::mapped`).
    Affine(Arc<super::affine::MappedCurve>),
    /// A round face's contact under a turn, turned (#780 C3, `turned::Turned`): its meridian in the
    /// half-plane of its frame, read in closed form, the curve's parameter the face's slant — or a
    /// sharp circle's, its angle (#780 L2); or, posed, a curve where the tool at an end pose meets
    /// those surfaces, read round an angle (`turned::Crossing`, `turned::Section`).
    Turned(Arc<super::turned::Turned>),
    /// A torus's contact under a slide, or its apparent contour along the slide (#805,
    /// `slid::Slid`): one half of a closed curve read in closed form, the curve's parameter
    /// `tan(u/2)` of the angle round the torus's axis from the half's middle.
    Slid(Arc<super::slid::Slid>),
    /// A point's path under a planar motion of turns and slides (#721 F1d, `trochoid::Trochoid`): a
    /// sum of terms `(a + b t) e^{iωt}` in its frame's plane, the curve's parameter the motion's.
    Trochoid(Arc<super::trochoid::Trochoid>),
    /// A curve on a sheet carried along the sheet's normal onto its offset (`parallel::Parallel`):
    /// a face's edge moved with the face (`offset::carried_sweep`), the curve's parameter its own.
    Parallel(Arc<super::parallel::Parallel>),
}

impl Curve {
    pub fn kind(&self) -> &'static str {
        match self { Curve::Line {..} => "line",Curve::Circle(..) => "circle",Curve::Ellipse(..) => "ellipse",
            Curve::Traced(..) => "traced",Curve::BSpline(..) => "bspline",Curve::Iso(..) => "iso",
            Curve::Rail(..) => "rail",Curve::Rim(..) => "rim",Curve::Affine(..) => "affine",Curve::SheetCut(..) => "sheet cut",
            Curve::Turned(..) => "turned",Curve::Slid(..) => "slid",Curve::Trochoid(..) => "trochoid",
            Curve::Parallel(..) => "parallel" }
    }
    pub fn period(&self) -> Option<f64> {
        match self {
            // (a spline closed on itself with no corner is read round, `BSpline::looped`)
            Curve::BSpline(ref b) => b.periodic.then(|| b.width()),
            Curve::Line {..} | Curve::Iso(..) | Curve::Rail(..) | Curve::SheetCut(..) | Curve::Slid(..) | Curve::Trochoid(..) => None,
            Curve::Turned(ref t) => t.period(),
            Curve::Parallel(ref m) => m.of.period(),
            Curve::Rim(ref w,_) => w.period(),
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
            Curve::Iso(ref b,u) => {
                // the second derivative by a central difference of the first, exact enough for
                // the curvature a sampler reads
                const H: f64 = 1e-5;
                let (x,_,d) = b.d1([u,t]);
                let (lo,hi) = ((t-H).max(0.),(t+H).min(1.));
                (x,d,scale(sub(b.d1([u,hi]).2,b.d1([u,lo]).2),1./(hi-lo)))
            }
            Curve::SheetCut(ref c) => {
                // the second derivative by a central difference of the first, as a rail's
                const H: f64 = 1e-5;
                let (x,d) = c.d1(t);
                (x,d,scale(sub(c.d1(t+H).1,c.d1(t-H).1),0.5/H))
            }
            Curve::Rail(ref w,u) => w.rail(u,t),
            Curve::Rim(ref w,s) => w.rim(t,s),
            Curve::Affine(ref m) => m.d2(t),
            Curve::Turned(ref m) => m.d2(t),
            Curve::Slid(ref m) => m.d2(t),
            Curve::Trochoid(ref m) => m.d2(t),
            Curve::Parallel(ref m) => m.d2(t),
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
            Curve::Rail(w,_) => w.breaks(1,[a,b]),
            Curve::Rim(w,_) => w.breaks(0,[a,b]),
            Curve::Affine(m) => m.breaks([a,b]),
            Curve::Parallel(m) => m.of.breaks([a,b]),
            _ => vec![],
        }
    }
    pub fn point(&self,t: f64) -> V {
        // (a traced curve's point by one projection: its derivative takes two more, #798)
        match self { Curve::BSpline(b) => b.point(t),Curve::SheetCut(c) => c.point(t),Curve::Traced(c) => c.at(t),
            Curve::Parallel(m) => m.point(t),Curve::Affine(m) => m.point(t),_ => self.d2(t).0 }
    }
    pub fn tangent(&self,t: f64) -> V { self.d1(t).1 }
    /// `C`, `C'`: `d2`'s, a B-spline's second derivative not read.
    pub fn d1(&self,t: f64) -> (V,V) {
        match self { Curve::BSpline(b) => b.d1(t),Curve::SheetCut(c) => c.d1(t),Curve::Parallel(m) => m.d1(t),Curve::Traced(c) => c.d1(t),
            Curve::Affine(m) => m.d1(t),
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
                let t = held.1;
                if c.closed { t.rem_euclid(c.segments() as f64) } else { t }
            }
            // from the sheet's own `v` at the point
            Curve::SheetCut(ref c) => self.newton(p,c.v_of(p),None),
            Curve::Rail(ref w,u) => w.rail_inverse(u,p),
            Curve::Rim(ref w,s) => w.rim_inverse(s,p),
            // the nearest of samples along the rail and of the turns facing `p`, as the patch's
            // `searched` seeds each `u`, then Newton (#886)
            Curve::Iso(ref b,u) => self.newton(p,b.nearest_v(u,p,32).1,Some([0.,1.])),
            // the nearest of samples across every knot span, then Newton: once a point
            Curve::BSpline(ref b) => nearest_held(b,p),
            Curve::Affine(ref m) => m.inverse(p),
            Curve::Turned(ref m) => m.inverse(p),
            Curve::Slid(ref m) => m.inverse(p),
            Curve::Trochoid(ref m) => m.inverse(p),
            Curve::Parallel(ref m) => self.newton(p,m.seed(p),if m.of.period().is_some() { None } else { curve_domain(&m.of) }),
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
    /// The span of a curve read exactly in a frame (`turned::Exact`: a turned contact's meridian, a
    /// slid torus's contact), none for any other.
    pub fn exact_span(&self) -> Option<[f64;2]> {
        match self { Curve::Turned(m) => Some(m.span()),Curve::Slid(m) => Some(m.span()),Curve::Trochoid(m) => Some(m.span()),_ => None }
    }
    /// The parameter of its point nearest `p`, refined from `t`, for a curve that refines its foot
    /// from a hint: a spline (`BSpline::refined`), and a curve read exactly in a frame (Newton,
    /// `turned::Exact`); none for any other.
    fn refined(&self,p: V,t: f64) -> Option<f64> {
        match self {
            Curve::BSpline(b) => Some(b.refined(p,t)),
            Curve::Turned(m) => Some(m.newton(p,t)),
            Curve::Slid(m) => Some(m.newton(p,t)),
            Curve::Trochoid(m) => Some(m.newton(p,t)),
            _ => None,
        }
    }
    /// Newton on `(C − p)·C'` from `v`, held to `within` where given.
    fn newton(&self,p: V,mut v: f64,within: Option<[f64;2]>) -> f64 {
        for _ in 0..20 {
            let (x,d,dd) = self.d2(v);
            let e = sub(x,p);
            let h = dot(d,d)+dot(e,dd);
            if !(h > 0.) { break }
            let next = v-dot(e,d)/h;
            let next = match within { Some([a,b]) => next.clamp(a,b),None => next };
            if !next.is_finite() { break }
            if (next-v).abs() <= 1e-15 { v = next; break }
            v = next;
        }
        v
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
            Curve::Iso(ref b,u) => (0..=64).map(|j| norm(b.d1([u,j as f64/64.]).2)).fold(0.,f64::max),
            // read over the sheet, where the curve stands on its patch (off it, it runs to infinity)
            Curve::SheetCut(ref c) => c.speed(),
            Curve::Rail(ref w,u) => {
                let [a,z] = w.span();
                (0..=64).map(|j| norm(w.d1([u,a+(z-a)*j as f64/64.]).2)).fold(0.,f64::max)
            }
            Curve::Rim(ref w,s) => (0..=64).map(|j| norm(w.rim(j as f64/64.,s).1)).fold(0.,f64::max),
            Curve::Affine(ref m) => m.speed(),
            Curve::Turned(ref m) => m.speed(),
            Curve::Slid(ref m) => m.speed(),
            Curve::Trochoid(ref m) => m.speed(),
            Curve::Parallel(ref m) => m.speed,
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
            Curve::Iso(ref b,u) => match b.carry {
                Carry::Line {..} => hull([t0,t1].map(|v| b.d1([u,v]).0)),
                // before it is carried, the rail is the straight line between its sections
                Carry::Screw {center,axis,angle,advance} => {
                    let ((a,_),(z,_)) = b.ends(u);
                    screwed_over(center,axis,angle,advance,[t0,t1],hull([t0,t1].map(|v| add(scale(a,1.-v),scale(z,v)))))
                }
            },
            // the line's stretch the curve reaches over `[t0, t1]` (sampled, and grown by a quarter;
            // the whole line where a ruling there runs parallel to the plane), screwed
            Curve::SheetCut(ref c) => {
                let ScrewedLine {centre,axis,angle,rise,p0,run} = c.line;
                let (lo,hi) = (0..=64).map(|j| c.u(t0+(t1-t0)*j as f64/64.).0)
                    .fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),u| (l.min(u),h.max(u)));
                let wide = 1e6*(1.+norm(p0)/norm(run).max(1e-300));
                let (lo,hi) = if lo.is_finite() && hi.is_finite() && hi-lo <= wide { (lo-0.25*(hi-lo)-1e-9,hi+0.25*(hi-lo)+1e-9) } else { (-wide,wide) };
                screwed_over(centre,axis,angle,rise,[t0,t1],hull([add(p0,scale(run,lo)),add(p0,scale(run,hi))]))
            }
            // a rail within its wall's box over the stretch of stations, a rim within its edge's
            Curve::Rail(ref w,_) => w.bounds([t0,t1]),
            Curve::Rim(ref w,s) => w.rim_bounds(s,[t0,t1]),
            Curve::Affine(ref m) => m.bounds([t0,t1]),
            Curve::Turned(ref m) => m.bounds([t0,t1]),
            Curve::Slid(ref m) => m.bounds([t0,t1]),
            Curve::Trochoid(ref m) => m.bounds([t0,t1]),
            Curve::Parallel(ref m) => m.bounds([t0,t1]),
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
            Curve::Iso(ref b,u) => Curve::Iso(Arc::new(b.moved(m)),u),
            Curve::SheetCut(ref c) => Curve::SheetCut(Arc::new(c.moved(m))),
            Curve::Rail(ref w,u) => Curve::Rail(Arc::new(w.moved(m)),u),
            Curve::Rim(ref w,s) => Curve::Rim(Arc::new(w.moved(m)),s),
            Curve::Turned(ref t) => Curve::Turned(Arc::new(t.moved(m).expect("a rigid motion keeps a frame's hand"))),
            Curve::Slid(ref t) => Curve::Slid(Arc::new(t.moved(m))),
            Curve::Trochoid(ref t) => Curve::Trochoid(Arc::new(t.moved(m))),
            Curve::Parallel(ref t) => Curve::Parallel(Arc::new(t.moved(m))),
            Curve::Affine(ref a) => Curve::Affine(Arc::new(super::affine::MappedCurve::new(
                a.map.then(&super::affine::Affine::of_rigid(m)),a.of.clone(),a.at))),
        }
    }
    /// **The curve reflected by the improper motion `m`** (#578): its points the reflection's and
    /// its parameter its own — a circle's or an ellipse's frame made right-handed by its normal,
    /// which its points do not read, and a traced intersection between its two surfaces
    /// reflected.  Refused for a loft's or a family's rail and rim, as their surfaces are.
    pub(crate) fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(match *self {
            Curve::Line {..} | Curve::BSpline(_) => self.moved(m),
            Curve::Circle(f,r) => Curve::Circle(f.moved(m).rehanded(false).0,r),
            Curve::Ellipse(f,a,b) => Curve::Ellipse(f.moved(m).rehanded(false).0,a,b),
            Curve::Traced(ref c) => Curve::Traced(std::sync::Arc::new(Traced::carried(c.a.reflected(m)?.0,c.b.reflected(m)?.0,
                c.pts.iter().map(|&p| m.point(p)).collect(),c))),
            // (a slid contact's points are read off its frame, which a reflection carries)
            Curve::Affine(_) | Curve::Slid(_) | Curve::Trochoid(_) => self.moved(m),
            Curve::Parallel(ref t) => Curve::Parallel(Arc::new(t.reflected(m)?)),
            // (a meridian's points read its frame's `x` and `z` alone: reflected, carried)
            Curve::Turned(ref t) => match t.moved(m) {
                Some(t) => Curve::Turned(Arc::new(t)),
                None => return Err(KernelError::failed("a turned contact posed is not reflected yet")),
            },
            Curve::Iso(..) | Curve::Rail(..) | Curve::Rim(..) | Curve::SheetCut(..) => return Err(
                KernelError::failed("a swept section's edge is not reflected yet")),
        })
    }
}


/// **A fitted section's points, eight a span over `ta`, read once** (`Blend::carried_uv`): kept in
/// the patch whose section `spline` is, over its `ta` (`BlendKept`). A section's samples are a
/// function of the section: kept or read again, the same.
fn carried_samples<'b>(blend: &'b Blend,spline: &Arc<super::nurbs::BSpline>,ta: [f64;2]) -> &'b [(f64,V)] {
    blend.kept.samples.get(|| {
        let curve = Curve::BSpline(spline.clone());
        let mut ts = vec![ta[0]];
        for b in curve.breaks(ta).into_iter().chain(std::iter::once(ta[1])) {
            let a = *ts.last().unwrap();
            for k in 1..=8 { ts.push(a+(b-a)*k as f64/8.) }
        }
        ts.into_iter().map(|t| (t,curve.point(t))).collect()
    })
}

/// `S_uu`, `S_uv`, `S_vv` at `uv`, on the side of a joint `uv` lies (a spline sheet's knot line,
/// a face family's station, where the second derivatives jump, or the first): a polynomial or
/// rational net's own, in its span holding `uv`; elsewhere the differences of the exact first
/// derivatives a millionth of a parameter apart, taken on one side where a break of the surface
/// lies within that. Differences across a joint read the two sides' mean — or, across a crease,
/// its jump over two millionths — and the rate of a foot a millionth past a quadratic net's knot
/// was read 0.92 where the feet run at 0.99 (`step_read::a_foot_just_past_a_joint_runs_at_its_own_rate`).
pub(crate) fn second(surface: &Surface,uv: Uv) -> (V,V,V) {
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
        Curve::Iso(..) | Curve::SheetCut(..) | Curve::Rim(..) => [0.,1.],
        Curve::Rail(w,_) => w.span(),
        Curve::Affine(m) => { let [a,b] = curve_domain(&m.of)?; let (x,y) = (m.at[0]*a+m.at[1],m.at[0]*b+m.at[1]); [x.min(y),x.max(y)] }
        Curve::Turned(m) => { let [a,b] = m.span; [a.min(b),a.max(b)] }
        Curve::Slid(m) => { use crate::turned::Exact; let [a,b] = m.span(); [a.min(b),a.max(b)] }
        Curve::Trochoid(m) => { let [a,b] = m.span; [a.min(b),a.max(b)] }
        Curve::Parallel(m) => return curve_domain(&m.of),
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
        Surface::Extrusion(f,_) | Surface::Revolution(f,_) | Surface::Blend(f,_) | Surface::BSpline(f,_) | Surface::Family(f,_) => (f,vec![]),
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
