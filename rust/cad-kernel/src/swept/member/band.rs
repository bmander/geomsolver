//! A helical band between coaxial cones and axial end planes. In
//! cylindrical coordinates each boundary is a plane, including a radial
//! line swept by a screw. This supplies cheap lower bounds on burial
//! without projecting the point onto any of the trimmed faces.
use crate::blend::Blend;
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

#[derive(Debug)]
pub(super) struct Band { frame: Frame,ends: [f64;2],walls: [Plane;4],margin: f64 }

impl Band {
    /// Recognise the six oriented carriers from their definitions. A
    /// carrier may be split among many faces or cross the angle seam.
    /// The radial section is a trapezoid. With angular width strictly
    /// between zero and a turn at all four corners, both the band and
    /// the gap are connected, and the turns cannot intersect.
    pub(super) fn of(tool: &Brep) -> Option<Self> {
        let frame = tool.faces().iter().find_map(|f| {
            let Surface::Defined(_,s) = &f.surface else { return None };
            let Carry::Screw {center,axis,..} = s.of::<Blend>()?.carry else { return None };
            Some(Frame::about(center,axis))
        })?;
        let (axis,o) = (frame.z,frame.o);
        let size = tool.size();
        let margin = 1e-12*size;
        let mut ends = [None,None];
        let mut planes: [Option<Plane>;4] = [None;4];
        for f in tool.faces() {
            let sign = if f.reversed { -1. } else { 1. };
            let (i,p) = match &f.surface {
                Surface::Plane(g) => {
                    if norm(cross(g.z,axis)) > 1e-13 { return None }
                    let k = usize::from(sign*dot(g.z,axis)>0.);
                    let z = dot(sub(g.o,o),axis);
                    if ends[k].is_some_and(|t: f64| (z-t).abs() > margin) { return None }
                    ends[k] = Some(z);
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
        for z in ends {
            let (r0,r1) = (inner.radius(z),outer.radius(z));
            if !(r0 > margin && r1 > r0) { return None }
            for r in [r0,r1] {
                let w = hi.angle(r,z)-lo.angle(r,z);
                if !(w > 1e-9 && w < TAU-1e-9) { return None }
            }
        }
        Some(Band {frame,ends,walls:[inner,outer,lo,hi],margin})
    }

    /// The least over all lifts θ + 2πj of the greatest inequality.
    /// The two angular terms form a V in j, so only the two integers
    /// about their crossing can win. This also handles the branch cut.
    fn least(&self,[inner,outer,l,h]: [f64;4],end: f64) -> f64 {
        let (a,b) = (TAU*self.walls[2].c,TAU*self.walls[3].c);
        let j = ((h-l)/(a-b)).floor();
        let at = |k: f64| (l+a*k).max(h+b*k);
        end.max(inner).max(outer).max(at(j).min(at(j+1.)))
    }

    /// The section depth at the middle and a lower bound over a
    /// half-width h. At radius ≥ R, the Hessian norms of r and θ
    /// are at most 1/R and 1/R². Hence |F″| ≤ |∇F| A + |∇²F| V².
    pub(super) fn bound(&self,q: V,v: V,acc: f64,h: f64) -> (f64,f64) {
        let [x,y,z] = self.frame.local(q);
        let [dx,dy,dz] = self.frame.dir_local(v);
        let (r,t) = (x.dhypot(y),y.datan2(x));
        let end = (self.ends[0]-z).max(z-self.ends[1]);
        let values = self.walls.map(|p| p.at(r,z,t));
        let mid = self.least(values,end);
        let speed = dx.dhypot(dy)+acc*h;
        let reach = (dx.dhypot(dy)+0.5*acc*h)*h;
        let cap = end-(dz.abs()+0.5*acc*h)*h;
        let radius = r-reach;
        if radius <= 0. {
            return (mid,cap.max(values[0]-reach-(dz.abs()+0.5*acc*h)*h)-self.margin)
        }
        let (dr,dt) = ((x*dx+y*dy)/r,(x*dy-y*dx)/(r*r));
        let floor = std::array::from_fn(|i| {
            let p = self.walls[i];
            let c = p.c.abs()/radius;
            let second = (1.+c)*acc+(p.a.abs()+c)*speed*speed/radius;
            values[i]-h*((p.a*dr+p.b*dz+p.c*dt).abs()+0.5*h*second)
        });
        (mid,self.least(floor,cap)-self.margin)
    }
}
