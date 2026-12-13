//! A helical band between coaxial cones and axial end planes. In
//! cylindrical coordinates each boundary is a plane, including a radial
//! line swept by a screw. This supplies cheap lower bounds on burial
//! without projecting the point onto any of the trimmed faces.
pub mod orbit;
use super::{certificate,Charged,Swept,Unsettled};
use crate::blend::Blend;
use crate::trajectory::{Screw,Trajectory};
use crate::util::interval::Interval;
use crate::geom::{Carry,Curve,Frame,Surface,V};
use crate::topo::Brep;
use crate::util::fmath::Det;
use crate::util::space::{cross,dot,norm,scale,sub};
use std::f64::consts::TAU;

/// Outward inequality a r + b z + c θ + d ≤ 0, with a²+b² = 1.
/// For an interior point the distance to leave the solid is at most
/// −F along (a,b) at fixed θ, even when another face is met first.
#[derive(Clone,Copy,Debug)]
struct Plane { a: f64,b: f64,c: f64,d: f64 }
impl Plane {
    fn at(self,r: f64,z: f64,t: f64) -> f64 { self.a*r+self.b*z+self.c*t+self.d }
    fn angle(self,r: f64,z: f64) -> f64 { -self.at(r,z,0.)/self.c }
    fn radius(self,z: f64) -> f64 { -self.at(0.,z,0.)/self.a }
}

#[derive(Clone,Debug)]
pub(in crate::swept) struct Band {
    frame: Frame,ends: [f64;2],walls: [Plane;4],margin: f64,
    carriers: Vec<usize>,gap: f64,
}

impl Band {
    /// Recognise the six oriented carriers from their definitions. A
    /// carrier may be split among many faces or cross the angle seam.
    /// The radial section is a trapezoid. With angular width strictly
    /// between zero and a turn at all four corners, both the band and
    /// the gap are connected, and the turns cannot intersect.
    pub(in crate::swept) fn of(tool: &Brep) -> Option<Self> {
        let frame = tool.faces().iter().find_map(|f| {
            let Surface::Defined(_,s) = &f.surface else { return None };
            let Carry::Screw {center,axis,..} = s.of::<Blend>()?.carry else { return None };
            Some(Frame::about(center,axis))
        })?;
        if tool.shells().len() != 1 || !tool.closed() { return None }
        let (axis,o) = (frame.z,frame.o);
        let size = tool.size();
        let margin = 1e-12*size;
        let mut ends = [None,None];
        let mut planes: [Option<Plane>;4] = [None;4];
        let mut carriers = Vec::new();
        for f in tool.faces() {
            let sign = if f.reversed { -1. } else { 1. };
            let (i,p) = match &f.surface {
                Surface::Plane(g) => {
                    if norm(cross(g.z,axis)) > 1e-13 { return None }
                    let k = usize::from(sign*dot(g.z,axis)>0.);
                    let z = dot(sub(g.o,o),axis);
                    if ends[k].is_some_and(|t: f64| (z-t).abs() > margin) { return None }
                    ends[k] = Some(z);
                    carriers.push(4+k);
                    continue
                }
                Surface::Cylinder(g,r) | Surface::Cone(g,r,_) => {
                    if !crate::geom::about_axis(g,o,axis,margin) { return None }
                    let angle = match f.surface { Surface::Cone(_,_,a) => a,_ => 0. };
                    let (sn,cs) = angle.dsin_cos();
                    let (a,b) = (sign*cs,-sign*sn*dot(g.z,axis));
                    let d = -a*r-b*dot(sub(g.o,o),axis);
                    (usize::from(a>0.),Plane {a,b,c:0.,d})
                }
                Surface::Defined(_,s) => {
                    let g = s.of::<Blend>()?;
                    let Carry::Screw {center,axis:z,angle,..} = g.carry else { return None };
                    let Curve::Line {p,d} = g.a else { return None };
                    if g.a != g.b || g.ta != g.tb || angle == 0. || norm(cross(z,axis)) > 1e-13 ||
                        norm(cross(sub(center,o),axis)) > margin { return None }
                    let radial = cross(axis,sub(p,o));
                    if norm(radial) <= margin || dot(d,radial).abs() > 1e-13*norm(radial) { return None }
                    if g.ta.iter().any(|&t| dot(radial,cross(axis,sub(g.a.point(t),o))) <= 0.) { return None }
                    let uv = [0.5,0.5];
                    let [x,y,z] = frame.local(f.surface.point(uv));
                    let [nx,ny,nz] = frame.dir_local(scale(f.surface.normal(uv)?,sign));
                    let r = x.dhypot(y);
                    let a = (x*nx+y*ny)/r;
                    let l = a.dhypot(nz);
                    if l < 1e-6 { return None }
                    let (a,b,c) = (a/l,nz/l,(x*ny-y*nx)/l);
                    if c.abs() <= margin { return None }
                    let d = -(a*r+b*z+c*y.datan2(x));
                    (2+usize::from(c>0.),Plane {a,b,c,d})
                }
                _ => return None,
            };
            carriers.push(i);
            if let Some(q) = planes[i] {
                let period = TAU*p.c;
                let mut diff = p.d-q.d;
                if period != 0. { diff -= period*(diff/period).round() }
                if (p.a-q.a).abs()+(p.b-q.b).abs() > 1e-13 || (p.c-q.c).abs()+diff.abs() > margin { return None }
            } else { planes[i] = Some(p) }
        }
        let ends = [ends[0]?,ends[1]?];
        if ends[0] >= ends[1] { return None }
        let (inner,outer,lo,mut hi) = (planes[0]?,planes[1]?,planes[2]?,planes[3]?);
        let z = ends[0];
        let r = inner.radius(z);
        hi.d += hi.c*TAU*((hi.angle(r,z)-lo.angle(r,z))/TAU).floor();
        let mut gap = TAU;
        for z in ends {
            let (r0,r1) = (inner.radius(z),outer.radius(z));
            if !(r0 > margin && r1 > r0) { return None }
            for r in [r0,r1] {
                let w = hi.angle(r,z)-lo.angle(r,z);
                gap = gap.min(TAU-w);
                if !(w > 1e-9 && w < TAU-1e-9) { return None }
            }
        }
        let band = Band {frame,ends,walls:[inner,outer,lo,hi],margin,carriers,gap};
        // Check the choice of angular period against the actual trim.
        if !tool.vertices().iter().all(|v| band.bound(v.p,[0.;3],0.,0.).0.abs() <= crate::geom::tolerance(size)) {
            return None
        }
        Some(band)
    }

    /// Active wall coefficients and the least rise from it to the
    /// neighbouring turn. The angular width is affine on the section,
    /// so the corner tests above suffice everywhere in the trapezoid.
    pub(in crate::swept) fn carrier(&self,face: usize) -> (Frame,V,f64) {
        let i = self.carriers[face];
        if i >= 4 { return (self.frame,[0.,if i == 4 { -1. } else { 1. },0.],f64::INFINITY) }
        let Plane {a,b,c,..} = self.walls[i];
        let limit = if i < 2 { f64::INFINITY } else { c.abs()*self.gap-self.margin };
        (self.frame,[a,b,c],limit)
    }

    /// Greatest constraint minimized over lifts. Upper bound over the
    /// ball at the middle, lower bound over its entire time interval.
    pub(in crate::swept) fn bounds(&self,q: V,v: V,acc: f64,h: f64,b: f64,spin: [f64;2]) -> [f64;2] {
        let (mid,floor) = self.range(q,v,acc,h,b,spin);
        // Include the roundoff of cancelling a large unwrapped angle
        // against the lift, even when the active wall is radial.
        let angular = self.walls[2].c.abs().max(self.walls[3].c.abs());
        let error = 64.*f64::EPSILON*angular*(1.+spin[0].abs());
        let upper = if mid.iter().all(|x| x.is_finite()) { self.least(mid) } else { f64::INFINITY };
        [upper+error,self.least(floor)-error]
    }

    // A split between lifts j and j+1. The decision rules hold for
    // *any* split, even when rounding changes which integer we pick.
    fn split(&self,l: f64,h: f64) -> [[f64;2];2] {
        if l == f64::NEG_INFINITY && h == f64::NEG_INFINITY { return [[l,h];2] }
        let (a,b) = (TAU*self.walls[2].c,TAU*self.walls[3].c);
        let j = ((h-l)/(a-b)).floor();
        [j,j+1.].map(|k| [l+a*k,h+b*k])
    }

    /// The least over all lifts θ + 2πj of the greatest inequality.
    /// The two angular terms form a V in j, so only the two integers
    /// about their crossing can win. This also handles the branch cut.
    fn least(&self,[inner,outer,l,h]: [f64;4]) -> f64 {
        let [u,v] = self.split(l,h).map(|[a,b]| a.max(b));
        inner.max(outer).max(u.min(v))
    }

    /// The section depth at the middle and a lower bound over a
    /// half-width h. At radius ≥ R, the Hessian norms of r and θ
    /// are at most 1/R and 1/R². Hence |F″| ≤ |∇F| A + |∇²F| V².
    pub(super) fn bound(&self,q: V,v: V,acc: f64,h: f64) -> (f64,f64) {
        let (mid,floor) = self.range(q,v,acc,h,0.,[0.;2]);
        (self.least(mid),self.least(floor)-self.margin)
    }

    /// Upper bounds throughout the midpoint ball and lower bounds
    /// throughout the moving ball. Fold the end planes into wall 0.
    /// Moving by b changes (r,z) by at most b. Along this displacement
    /// |∇θ| ≤ 1/(R-b) if the centre stays at radius ≥ R > b.
    /// The radial/axial and angular gradients are perpendicular, so
    /// the norm of a flank's gradient is √(1 + (c/r)²).
    fn range(&self,q: V,v: V,acc: f64,h: f64,b: f64,[angle,spin]: [f64;2]) -> ([f64;4],[f64;4]) {
        let [x,y,z] = self.frame.local(q);
        let [dx,dy,dz] = self.frame.dir_local(v);
        let (r,t) = (x.dhypot(y),y.datan2(x));
        let end = (self.ends[0]-z).max(z-self.ends[1]);
        let values = self.walls.map(|p| p.at(r,z,t-angle));
        let pad = |i: usize,radius: f64| {
            if b == 0. || i < 2 { return b }
            if radius <= b { return f64::INFINITY }
            let c = self.walls[i].c/(radius-b);
            b*(1.+c*c).sqrt()
        };
        let mut mid = std::array::from_fn(|i| values[i]+pad(i,r));
        mid[0] = mid[0].max(end+b);
        let speed = dx.dhypot(dy)+acc*h;
        let reach = (dx.dhypot(dy)+0.5*acc*h)*h;
        let cap = end-(dz.abs()+0.5*acc*h)*h;
        let radius = r-reach;
        if radius <= b {
            // No continuous angular chart guaranteed. Only the section
            // can separate the ball from the band.
            let d = reach+(dz.abs()+0.5*acc*h)*h+b;
            return (mid,[(cap-b).max(values[0]-d),values[1]-d,f64::NEG_INFINITY,f64::NEG_INFINITY])
        }
        let (dr,dt) = ((x*dx+y*dy)/r,(x*dy-y*dx)/(r*r));
        let mut floor = std::array::from_fn(|i| {
            let p = self.walls[i];
            let c = p.c.abs()/radius;
            let second = (1.+c)*acc+(p.a.abs()+c)*speed*speed/radius;
            values[i]-h*((p.a*dr+p.b*dz+p.c*(dt-spin)).abs()+0.5*h*second)-pad(i,radius)
        });
        floor[0] = floor[0].max(cap-b);
        (mid,floor)
    }
}

/// When the source turns about the band's axis, undoing its spin
/// subtracts ωt from θ. It contributes exactly zero to r′, z′ and θ″
/// (Sweep.spin). Bound only the observer's acceleration, even on a
/// long roll. Otherwise use the complete inverse motion.
fn coaxial(path: &Trajectory,frame: Frame,k: f64) -> Option<(Screw,f64)> {
    let Trajectory::Relative {source,observer} = path else { return None };
    let (s,g) = (source.screw()?,observer.screw()?);
    if !s.is_turn() || s.axis != frame.z || scale(s.origin,k) != frame.o { return None }
    Some((g,s.ratio))
}

struct Search<'a> {
    band: &'a Band,path: &'a Trajectory,k: f64,acc: f64,ball: f64,
    charged: Charged,left: usize,turn: Option<(Screw,f64)>,
}

impl Search<'_> {
    fn cell(&mut self,a: f64,b: f64,depth: usize) -> Result<Option<bool>,Unsettled> {
        if self.left == 0 { return Ok(None) }
        self.left -= 1;
        if !self.charged.read() { return Err(Unsettled::Stopped) }
        let t = a+0.5*(b-a);
        let x = self.charged.x;
        let (m,spin) = match self.turn {
            Some((g,w)) => (g.at(t).map_err(|_| Unsettled::Unbounded)?,w),
            None => (self.path.at(t).map_err(|e| Unsettled::Unread(e.msg))?.inverse(),0.),
        };
        let q = scale(m.point(x),self.k);
        let v = scale(m.velocity(x),self.k);
        let h = (t-a).max(b-t);
        // Cancellation between a large unwrapped angle and its lift
        // can dominate the tool-sized margin on a long roll.
        let phase = spin*t;
        let angular = self.band.walls[2].c.abs().max(self.band.walls[3].c.abs());
        let e = self.band.margin+64.*f64::EPSILON*(norm(q)+norm(self.band.frame.o)+angular*(1.+phase.abs()));
        if !e.is_finite() || !v.iter().all(|x| x.is_finite()) { return Ok(None) }
        let (mid,floor) = self.band.range(q,v,self.acc,h,self.ball,[phase,spin]);
        let [here,next] = self.band.split(mid[2],mid[3]).map(|pair| pair.map(|v| v < -e));
        if certificate::contains(mid[0] < -e && mid[1] < -e,here,next) { return Ok(Some(true)) }
        let [[l,_],[_,u]] = self.band.split(floor[2],floor[3]);
        if certificate::excludes(floor[0] > e || floor[1] > e,l > e,u > e) { return Ok(Some(false)) }
        if depth == 0 || !(a < t && t < b) { return Ok(None) }
        let left = self.cell(a,t,depth-1)?;
        if left == Some(true) { return Ok(left) }
        Ok(certificate::join(left,self.cell(t,b,depth-1)?))
    }
}

impl Swept<'_> {
    /// For a recognised helical band, is the closed ball inside one
    /// pose, or disjoint from every pose? No assertion on a boundary,
    /// an unsupported trajectory, or exhaustion of the search.
    pub fn band_clearance(&self,x: V,r: f64) -> Result<Option<bool>,Unsettled> {
        let Some(band) = &self.tool.band else { return Ok(None) };
        let k = self.tool.held.1;
        if !self.roll.iter().chain(&x).all(|v| v.is_finite()) || !(self.roll[1]-self.roll[0]).is_finite() { return Ok(None) }
        if !(k > 0. && r >= 0. && (k*r).is_finite()) || matches!(self.path,Trajectory::Pieces(_)) { return Ok(None) }
        let [a,b] = self.roll;
        let (a,b) = (a.min(b),a.max(b));
        let Ok(domain) = Interval::new(a,b) else { return Ok(None) };
        let turn = coaxial(self.path,band.frame,k);
        let acc = match turn {
            Some((g,_)) => g.ratio.abs()*norm(g.velocity(x)),
            None => match self.path.inverse_point_acceleration_bound(x,domain) {
                Ok(a) => a,
                Err(_) => return Ok(None),
            },
        };
        if !(acc*k).is_finite() { return Ok(None) }
        let mut search = Search {band,turn,path:self.path,k,acc:acc*k,ball:r*k,
            charged:Charged {x,owed:0},left:if r == 0. { 1024 } else { super::BEYOND_READS }};
        search.cell(a,b,40)
    }
}
