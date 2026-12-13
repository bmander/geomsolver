//! Parts of the boundary parallel to an observer orbit cannot be
//! graphed by its two endpoints. The meridional projection has an
//! extremum at a section corner or a stationary point of a cone.
use super::{BandSweep,Cut,Generator,OrbitEnd,Span,ANGLE};
use crate::{Frame,KernelError,V};
use crate::util::space::{add,dot,scale};
use crate::util::fmath::Det;
use std::f64::consts::TAU;

/// A boundary arc along a circle of the observer, trimmed against
/// all other preimages of that circle. Its first parameter is the
/// argument of [BandSweep::walls], its second is observer angle.
#[derive(Clone,Copy,Debug)]
pub struct OrbitWall {
    /// The visible azimuth interval, in radians.
    pub angles: [f64;2],
    /// Generating feature in the source.
    pub generator: Generator,
    frame: Frame,radius: f64,z: f64,dr: f64,dz: f64,beta: f64,
    ratio: f64,spin: f64,sign: f64,
}

impl OrbitWall {
    /// Position, generating time, normal and partial derivatives in
    /// (wall parameter, azimuth). None outside this arc's trim.
    pub fn at(&self,angle: f64) -> Option<(OrbitEnd,[V;2])> {
        if !(self.angles[0] <= angle && angle <= self.angles[1]) { return None }
        let (s,c) = angle.dsin_cos();
        let r = self.radius;
        let point = self.frame.at([r*c,r*s,self.z]);
        let du = self.frame.dir([self.dr*c,self.dr*s,self.dz]);
        let dv = self.frame.dir([-r*s,r*c,0.]);
        let n = self.frame.dir([self.dz*c,self.dz*s,-self.dr]);
        let normal = crate::util::space::normalised(scale(n,self.sign));
        let time = (self.beta-angle)/(self.ratio*self.spin);
        Some((OrbitEnd {point,angle,time,normal,generator:self.generator},[du,dv]))
    }
}

impl BandSweep {
    /// Analytic derivatives of a regular section endpoint returned by
    /// [BandSweep::section], with respect to radius and height.
    /// At a silhouette use [BandSweep::walls] instead.
    pub fn derivatives(&self,end: &OrbitEnd) -> Option<[V;2]> {
        let n = end.normal?;
        let (s,c) = end.angle.dsin_cos();
        let radial = self.frame.dir([c,s,0.]);
        let turn = self.frame.dir([-s,c,0.]);
        let d = dot(turn,n);
        if d.abs() <= 1e-12 { return None }
        Some([radial,self.frame.z].map(|v| add(v,scale(turn,-dot(v,n)/d))))
    }

    /// Complete the boundary with the trimmed walls along observer
    /// circles. On a section corner u is the spun polar angle divided
    /// by a turn. On the outer cone it is fractional axial position.
    /// A wall can have several visible arcs at the same parameter.
    pub fn walls(&self,u: f64) -> Result<Vec<OrbitWall>,KernelError> {
        if !(0.0..=1.).contains(&u) { return Err(KernelError::failed("wall parameter outside the unit interval")) }
        let mut result = Vec::new();
        let [l,h] = self.band.ends;
        let [x0,d,_] = self.origin;
        let (sn,cs) = (u*TAU).dsin_cos();
        // A corner contributes only when the axial and radial
        // constraints block opposite directions along the circle.
        for (i,x) in [l,h].into_iter().enumerate() {
            for j in 0..2 {
                let p = self.band.walls[j];
                let r = p.radius(x);
                let y = d+r*cs;
                let radial_rate = p.a*cs*(x+x0)-p.b*y;
                if (i == 0 && radial_rate >= 0.) || (i == 1 && radial_rate <= 0.) { continue }
                let generator = Generator::Edge {walls:[j,4+i]};
                let sign = p.a.signum();
                self.wall([x+x0,y,r*sn],[0.,-TAU*r*sn,TAU*r*cs],generator,sign,&mut result)?;
            }
        }
        // Only the outer support can be isolated at a smooth radial
        // minimum. Solve δ(X + kr) = −k d r, then choose both heights.
        let p = self.band.walls[1];
        let k = -p.b/p.a;
        let x = l+(h-l)*u;
        let r = p.radius(x);
        let den = x+x0+k*r;
        let c = -k*d/den;
        if c.abs() < 1. {
            let dc = -c*(1.+k*k)/den;
            for s in [(1.-c*c).sqrt(),-(1.-c*c).sqrt()] {
                let dy = k*c+r*dc;
                let dz = k*s-r*c*dc/s;
                let generator = Generator::Contact {wall:1};
                self.wall([x+x0,d+r*c,r*s],scale([1.,dy,dz],h-l),generator,-s.signum(),&mut result)?;
            }
        }
        Ok(result)
    }

    fn wall(&self,[x,y,z]: V,[dx,dy,dz]: V,generator: Generator,sign: f64,out: &mut Vec<OrbitWall>)
        -> Result<(),KernelError> {
        let rho = x.dhypot(y);
        let cut = Cut {s:self,rho,z};
        // This isolated component is known exactly. At a double root
        // the numerical section may split it into two nearby roots.
        // The outer minimum has no other preimages by convexity.
        let mut spans = Vec::<Span>::new();
        if matches!(generator,Generator::Edge {..}) {
            spans = cut.supports();
            spans.retain(|&[a,b]| y < a-self.band.margin || y > b+self.band.margin);
        }
        let other = cut.project(&spans)?;
        for [lo,hi] in cut.project(&[[y,y]])? {
            let mut start = lo.angle;
            let mut emit = |a,b| {
                if b > a+ANGLE {
                    out.push(OrbitWall {angles:[a,b],generator,frame:self.frame,radius:rho,z,
                        dr:(x*dx+y*dy)/rho,dz,beta:y.datan2(x),ratio:self.ratio,spin:self.spin,sign});
                }
            };
            for [a,b] in &other {
                if a.angle >= hi.angle { break }
                emit(start,a.angle);
                start = start.max(b.angle);
            }
            emit(start,hi.angle);
        }
        Ok(())
    }
}
