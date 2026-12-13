//! Sweep a helical band by eliminating the spin at fixed observer
//! radius and height. One orbit cuts the solid into closed arcs. Each
//! arc end names the actual generating pose and support, including
//! swept sharp edges. No spacings, station meshes or fitted surfaces.
use super::{Band,Plane};
use crate::{Brep,Frame,KernelError,Kind,Place,Trajectory,V};
use crate::util::space::{add,cross,dot,norm,normalised,scale,sub};
use crate::util::interval::{Iv,Num};
use crate::util::fmath::Det;
use crate::util::roots::bracketed_root;
use std::f64::consts::{FRAC_PI_2,TAU};

mod walls;
mod sections;
mod exit;
mod periodic;
pub use walls::OrbitWall;
type Span = [f64;2];

/// The supporting feature at a regular arc end. Wall numbers 0,1
/// are inner and outer radii, 2,3 lower and upper angular flanks,
/// and 4,5 the low and high axial ends.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Generator {
    /// A face at a limit of motion.
    Pose { wall: usize },
    /// The sweep of an intersection of two walls.
    Edge { walls: [usize;2] },
    /// Tangency on a smooth face.
    Contact { wall: usize },
}

/// A boundary endpoint on an observer orbit. Where supports tie,
/// the normal and generator describe one incident surface.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct OrbitEnd {
    /// Unwrapped observer angle in radians.
    pub angle: f64,
    /// Parameter of the generating motion.
    pub time: f64,
    /// Position in space.
    pub point: V,
    /// Outward unit normal, absent at a singularity.
    pub normal: Option<V>,
    /// One of the supports that generated the endpoint.
    pub generator: Generator,
}

/// An occupied closed interval of angle. Read the angles in the
/// observer frame supplied by [BandSweep::frame].
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct OrbitArc {
    /// Lower angular endpoint.
    pub start: OrbitEnd,
    /// Upper angular endpoint.
    pub end: OrbitEnd,
}

/// A procedural solid defined by all its circular sections. The source
/// turns about the band's axis, viewed from a perpendicular turning
/// observer. Its unposed axial and transverse extents must be positive
/// in the observer frame. Both radial supports must have nonnegative
/// taper. The roll may cross a seam or run backwards.
#[derive(Debug)]
pub struct BandSweep {
    band: Band, frame: Frame, origin: V, alpha: f64, spin: f64, ratio: f64,
    roll: Span, radial: Span, reach: f64,
}

fn fail() -> KernelError { KernelError::new(Kind::Unproved,"orbit extrema could not be isolated") }

impl BandSweep {
    /// Recognise the supports of a closed thread and construct its swept
    /// set. The representation keeps the equations in tool units.
    pub fn new(tool: &Brep,path: &Trajectory,roll: [f64;2]) -> Result<Self,KernelError> {
        let band = Band::of(tool).ok_or_else(|| KernelError::refused("expected an outward tapered band"))?;
        Self::recognise(band,path,roll,false)
    }

    fn recognise(band: Band,path: &Trajectory,roll: Span,periodic: bool) -> Result<Self,KernelError> {
        let unsupported = || KernelError::refused("expected an outward tapered band spun across a perpendicular observer axis");
        let Trajectory::Relative {source,observer} = path else { return Err(unsupported()) };
        let (s,g) = (source.screw().ok_or_else(unsupported)?,observer.screw().ok_or_else(unsupported)?);
        for turn in [s,g] {
            if !turn.origin.iter().chain(&turn.axis).all(|x| x.is_finite()) ||
                (norm(turn.axis)-1.).abs() > 1e-13 || !turn.ratio.is_finite() {
                return Err(KernelError::failed("expected finite turns with unit axes"))
            }
        }
        if !s.is_turn() || !g.is_turn() || s.ratio == 0. || g.ratio == 0. ||
            norm(cross(s.axis,band.frame.z)) > 1e-13 || norm(cross(sub(s.origin,band.frame.o),s.axis)) > band.margin ||
            dot(g.axis,band.frame.z).abs() > 1e-13 { return Err(unsupported()) }
        let spin = s.ratio*dot(s.axis,band.frame.z);
        let ratio = g.ratio/spin;
        let [a,b] = roll.map(|t| t*spin);
        if ![spin,ratio,1./ratio,a,b].iter().all(|x| x.is_finite()) || a == b {
            return Err(KernelError::failed("invalid relative turn or roll"))
        }
        // A single unwrapped observer window, strictly shorter than a
        // circle, makes union on the real line unambiguous.
        if periodic {
            // Only whole observer revolutions with an integral number of
            // source turns close up in the pitch quotient.
            let turns = 1./ratio.abs();
            let cycles = (a-b).abs()*ratio.abs()/TAU;
            let whole = |n: f64| n >= 0.5 && (n-n.round()).abs() <= 32.*f64::EPSILON*n;
            if !whole(turns) || !whole(cycles) || a.abs().max(b.abs()) > 1024.*TAU {
                return Err(unsupported())
            }
        } else if (a-b).abs()*ratio.abs() >= TAU-FRAC_PI_2 || a.abs().max(b.abs()) > 1024.*TAU {
            return Err(unsupported())
        }
        let o = add(g.origin,scale(g.axis,dot(sub(band.frame.o,g.origin),g.axis)));
        let frame = Frame::new(o,g.axis,band.frame.z);
        let origin = frame.local(band.frame.o);
        let alpha = dot(frame.y,band.frame.y).datan2(dot(frame.y,band.frame.x));
        let [x0,x1] = band.ends.map(|x| x+origin[0]);
        let reach = band.walls[1].radius(band.ends[1]);
        let y = origin[1];
        if band.walls[..2].iter().any(|p| -p.b/p.a < 0.) ||
            !((x0 > 0. || periodic && x0 == 0.) && y > reach && x1 > x0) { return Err(unsupported()) }
        let radial = [x0.dhypot(y-reach),x1.dhypot(y+reach)];
        if !radial[1].is_finite() { return Err(unsupported()) }
        Ok(Self {band,frame,origin,alpha,spin,ratio,roll:[a.min(b),a.max(b)],radial,reach})
    }

    /// Frame of the observer's circular orbits, with zero height on
    /// the source axis and the first direction parallel to that axis.
    pub fn frame(&self) -> Frame { self.frame }

    /// Enclosing ranges of observer radius and height.
    pub fn domain(&self) -> [[f64;2];2] { [self.radial,[-self.reach,self.reach]] }

    /// Evaluate all occupied arcs at (radius,height), in increasing
    /// order. The endpoints are extrema of the original equations.
    /// A tangent orbit can include an isolated point or a boundary arc.
    pub fn section(&self,radius: f64,height: f64) -> Result<Vec<OrbitArc>,KernelError> {
        let cut = self.cut(radius,height)?;
        let mut out = Vec::new();
        for [a,b] in cut.union()? {
            out.push(OrbitArc {start:cut.endpoint(a),end:cut.endpoint(b)});
        }
        Ok(out)
    }

    /// Membership in the swept set, including its boundary to the
    /// numerical precision of the angular solve.
    pub fn contains(&self,p: V) -> Result<bool,KernelError> {
        Ok(self.place(p)? != Place::Out)
    }

    /// Locate a point using the analytic sections. An entire orbit
    /// interval can lie on a wall where the transverse support shrinks
    /// to a point. Test those components separately before union.
    pub fn place(&self,p: V) -> Result<Place,KernelError> {
        if !p.iter().all(|x| x.is_finite()) { return Err(KernelError::failed("nonfinite point")) }
        let [x,y,z] = self.frame.local(p);
        let angle = y.datan2(x);
        let cut = self.cut(x.dhypot(y),z)?;
        if !cut.in_range() { return Ok(Place::Out) }
        let mut place = Place::Out;
        for span in cut.supports() {
            let mid = 0.5*(span[0]+span[1]);
            let open = span[1]-span[0] > self.band.margin &&
                cut.radial(mid,self.band.walls[1]) < -self.band.margin;
            for [a,b] in cut.project(&[span])? {
                let mid = 0.5*(a.angle+b.angle);
                let u = angle+TAU*((mid-angle)/TAU).round();
                if open && a.angle+ANGLE < u && u < b.angle-ANGLE { return Ok(Place::In) }
                if a.angle-ANGLE <= u && u <= b.angle+ANGLE { place = Place::On }
            }
        }
        Ok(place)
    }

    fn cut(&self,rho: f64,z: f64) -> Result<Cut<'_>,KernelError> {
        if !rho.is_finite() || rho < 0. || !z.is_finite() { return Err(KernelError::failed("invalid observer orbit")) }
        Ok(Cut {s:self,rho,z})
    }
}

const ANGLE: f64 = 2e-12;
#[derive(Clone,Copy)]
struct End { angle: f64,t: f64,y: f64,wall: usize }

struct Cut<'a> { s: &'a BandSweep,rho: f64,z: f64 }

fn ordered(xs: &mut Vec<f64>) {
    xs.sort_by(f64::total_cmp);
    xs.dedup();
}

fn crossing(f: impl Fn(f64)->f64,a: f64,b: f64) -> Option<f64> {
    let (fa,fb) = (f(a),f(b));
    if fa == 0. { return Some(a) }
    if fb == 0. { return Some(b) }
    if (fa > 0.) == (fb > 0.) { return None }
    Some(bracketed_root(|u| Some(f(u)),a,fa,b,fb,0.))
}

impl Cut<'_> {
    // (X,Y) = ρ(cos β,sin β) before undoing the observer.
    // Y increases strictly along the admitted arc.
    fn x(&self,y: f64) -> f64 { ((self.rho-y)*(self.rho+y)).max(0.).sqrt() }
    fn r(&self,y: f64) -> f64 { (y-self.s.origin[1]).dhypot(self.z) }

    fn radial(&self,y: f64,p: Plane) -> f64 {
        self.r(y)-p.radius(self.x(y)-self.s.origin[0])
    }

    // r(Y) − k X(Y) is convex. Its minimum separates the only
    // two possible crossings, even for a tangent or a zero-height cut.
    fn supports(&self) -> Vec<Span> {
        self.supports_in([0.,self.rho])
    }

    fn supports_in(&self,[lo,hi]: Span) -> Vec<Span> {
        let s = self.s;
        let [x0,x1] = s.band.ends.map(|x| x+s.origin[0]);
        let d = s.origin[1];
        let a = self.x(x1).max(d-s.reach);
        let b = self.x(x0).min(d+s.reach);
        if a > b+s.band.margin { return Vec::new() }
        let (a,b) = (a.min(b).max(lo),b.min(hi));
        if a > b { return Vec::new() }
        let mut cuts = vec![a,b];
        for &p in &s.band.walls[..2] {
            let f = |y| self.radial(y,p);
            let (fa,fb) = (f(a),f(b));
            // Convexity eliminates both the minimum search and the
            // split when either end is strictly inside the cone.
            if fa.min(fb) < -s.band.margin {
                if fa.max(fb) > 0. {
                    cuts.push(bracketed_root(|u| Some(f(u)),a,fa,b,fb,0.));
                }
                continue
            }
            let k = -p.b/p.a;
            let slope = |y: f64| (y-d)*self.x(y)+k*y*self.r(y);
            let m = if self.z == 0. {
                d.min(self.rho/(1.+k*k).sqrt()).clamp(a,b)
            } else {
                crossing(slope,a,b).unwrap_or_else(|| if slope(a) > 0. { a } else { b })
            };
            if f(m).abs() <= s.band.margin { cuts.push(m) }
            for [l,h] in [[a,m],[m,b]] {
                if let Some(y) = crossing(f,l,h) { cuts.push(y) }
            }
        }
        ordered(&mut cuts);
        let valid = |y| self.radial(y,s.band.walls[0]) >= -s.band.margin &&
            self.radial(y,s.band.walls[1]) <= s.band.margin;
        let mut out: Vec<Span> = Vec::new();
        for (i,&y) in cuts.iter().enumerate() {
            let end = cuts.get(i+1).copied().unwrap_or(y);
            let h = if valid(0.5*(y+end)) { end } else if valid(y) { y } else { continue };
            if let Some(last) = out.last_mut().filter(|p| p[1] == y) { last[1] = h }
            else { out.push([y,h]) }
        }
        out
    }

    // Spin angles admitted at Y are [time(3), time(2)] + 2πj.
    // θ has a continuous lift here. At height zero, r > 0 separates
    // the two sides of the polar axis into different support intervals.
    fn time(&self,y: f64,p: Plane) -> f64 {
        self.s.alpha+self.z.datan2(y-self.s.origin[1])-p.angle(self.r(y),self.x(y)-self.s.origin[0])
    }

    // Derivative with respect to β. The two critical levels are zero
    // (a turn of the time graph) and 1/ratio (a turn of the image).
    fn rate(&self,y: f64,p: Plane) -> f64 {
        let (x,r) = (self.x(y),self.r(y));
        let d = y-self.s.origin[1];
        -self.z*x/(r*r)+(p.a*d*x/r-p.b*y)/p.c
    }

    fn critical(&self,span: Span,p: Plane,cuts: &mut Vec<f64>) -> Result<(),KernelError> {
        self.critical_levels(span,p,&[0.,1./self.s.ratio],cuts)
    }

    fn critical_levels(&self,span: Span,p: Plane,levels: &[f64],cuts: &mut Vec<f64>) -> Result<(),KernelError> {
        let mut stack = vec![span];
        for _ in 0..2048 {
            let Some([a,b]) = stack.pop() else { return Ok(()) };
            if a == b { continue }
            let y = Iv::new(a,b);
            let x = (Iv::point(self.rho).square()-y.square()).sqrt();
            let d = y-Iv::point(self.s.origin[1]);
            let z = Iv::point(self.z);
            let r2 = d.square()+z.square();
            let r = r2.sqrt();
            let rate = -z*x/r2+((d*x/r).times(p.a)-y.times(p.b))/Iv::point(p.c);
            if levels.iter().all(|&k| k < rate.lo() || k > rate.hi()) { continue }
            let dd = z*y/r2+(z*d*x.square()).times(2.)/r2.square()+
                ((z.square()*x.square()/(r2*r)-d*y/r).times(p.a)-x.times(p.b))/Iv::point(p.c);
            if !dd.has_zero() {
                for &k in levels {
                    if let Some(t) = crossing(|u| self.rate(u,p)-k,a,b) { cuts.push(t) }
                }
                continue
            }
            let m = a+0.5*(b-a);
            if m == a || m == b {
                // Adjacent floats bracket a multiple stationary root.
                cuts.extend([a,b]);
            } else {
                stack.extend([[m,b],[a,m]]);
            }
        }
        Err(fail())
    }

    fn in_range(&self) -> bool {
        let s = self.s;
        self.rho >= s.radial[0]-s.band.margin && self.rho <= s.radial[1]+s.band.margin &&
            self.z.abs() <= s.reach+s.band.margin
    }

    fn union(&self) -> Result<Vec<[End;2]>,KernelError> {
        if !self.in_range() { return Ok(Vec::new()) }
        self.project(&self.supports())
    }

    fn project(&self,spans: &[Span]) -> Result<Vec<[End;2]>,KernelError> {
        let s = self.s;
        let mut pieces = Vec::new();
        let walls = [s.band.walls[3],s.band.walls[2]];
        for &span in spans {
            let mut cuts = span.to_vec();
            for p in walls { self.critical(span,p,&mut cuts)? }
            ordered(&mut cuts);
            if cuts.len() == 1 { cuts.push(cuts[0]) }
            for win in cuts.windows(2) {
                let (a,b) = (win[0],win[1]);
                let min = self.time(a,walls[0]).min(self.time(b,walls[0]));
                let max = self.time(a,walls[1]).max(self.time(b,walls[1]));
                let [lo,hi] = s.roll;
                let first = ((lo-max-ANGLE)/TAU).ceil();
                let last = ((hi-min+ANGLE)/TAU).floor();
                if !(first.abs().max(last.abs()) < 1e8 && last-first <= 4096.) { return Err(fail()) }
                for j in first as i64..=last as i64 {
                    let lift = TAU*j as f64;
                    let mut events = vec![a,b];
                    for p in walls {
                        for limit in s.roll {
                            if let Some(y) = crossing(|y| self.time(y,p)+lift-limit,a,b) { events.push(y) }
                        }
                    }
                    // On this monotone piece feasibility is the
                    // intersection of two intervals. The clipped strip
                    // is connected and both image extrema occur at
                    // endpoints or at switches to a limit of motion.
                    let mut range: Option<[End;2]> = None;
                    for y in events {
                        let [l,h] = walls.map(|p| self.time(y,p)+lift);
                        if l > hi+ANGLE || h < lo-ANGLE { continue }
                        let beta = y.datan2(self.x(y));
                        for t in [l.clamp(lo,hi),h.clamp(lo,hi)] {
                            // At a cap switch both clipped limits
                            // coincide. Keep the actual incident flank.
                            let wall = if (t-l).abs() < (t-h).abs() { 3 } else { 2 };
                            let e = End {angle:beta-s.ratio*t,t,y,wall};
                            let [u,v] = range.get_or_insert([e,e]);
                            if e.angle < u.angle { *u = e }
                            if e.angle > v.angle { *v = e }
                        }
                    }
                    if let Some(pair) = range { pieces.push(pair) }
                }
            }
        }
        pieces.sort_by(|a,b| a[0].angle.total_cmp(&b[0].angle));
        let mut out: Vec<[End;2]> = Vec::new();
        for pair in pieces {
            if let Some(last) = out.last_mut().filter(|e| pair[0].angle <= e[1].angle+ANGLE) {
                if pair[1].angle > last[1].angle { last[1] = pair[1] }
            } else { out.push(pair) }
        }
        Ok(out)
    }

    fn endpoint(&self,e: End) -> OrbitEnd {
        let s = self.s;
        let (x,y,z) = (self.x(e.y)-s.origin[0],e.y-s.origin[1],self.z);
        let r = self.r(e.y);
        let normal = |i: usize| {
            if i >= 4 { return [if i == 4 { -1. } else { 1. },0.,0.] }
            let Plane {a,b,c,..} = s.band.walls[i];
            [b,a*y/r-c*z/(r*r),a*z/r+c*y/(r*r)]
        };
        let section = [0,1,4,5].into_iter().find(|&i| {
            let f = if i < 2 { self.radial(e.y,s.band.walls[i]) } else { x-s.band.ends[i-4] };
            f.abs() < 8.*s.band.margin
        });
        let (generator,n) = if s.roll.iter().any(|&t| (e.t-t).abs() < ANGLE) {
            let wall = section.unwrap_or(e.wall);
            (Generator::Pose {wall},normal(wall))
        } else if let Some(i) = section {
            // Linear combination of the two incident normals with
            // vanishing normal speed on the swept edge.
            let velocity = [-s.ratio*e.y,s.ratio*self.x(e.y)+z,-y];
            let (a,b) = (normal(i),normal(e.wall));
            (Generator::Edge {walls:[i,e.wall]},add(scale(a,dot(b,velocity).abs()),scale(b,dot(a,velocity).abs())))
        } else { (Generator::Contact {wall:e.wall},normal(e.wall)) };
        let (sn,cs) = (-s.ratio*e.t).dsin_cos();
        let normal = normalised(s.frame.dir([cs*n[0]-sn*n[1],sn*n[0]+cs*n[1],n[2]]));
        let (sn,cs) = e.angle.dsin_cos();
        OrbitEnd {angle:e.angle,time:e.t/s.spin,point:s.frame.at([self.rho*cs,self.rho*sn,z]),normal,generator}
    }
}
