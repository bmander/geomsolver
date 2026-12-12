//! The short conical thread of brep-bench. Dimensions in mm and radians.
use cad_kernel::build::{Profile,ProfileEdge,kept,tapered};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::{cross,normalised,sub};
use std::f64::consts::{FRAC_PI_2,TAU};

pub struct Worm {
    pub axial: [f64;2],
    pub radius: f64,
    pub offset: f64,
    pub rise: f64,
    pub depth: f64,
    pub taper: f64,
    pub pressure: f64,
    pub ratio: f64,
}

impl Default for Worm {
    fn default() -> Self {
        Self {axial:[30.,40.],radius:6.,offset:30.,rise:1.,depth:2.5,
            taper:5f64.to_radians(),pressure:20f64.to_radians(),ratio:1./30.}
    }
}

impl Worm {
    fn origin(&self) -> [f64;3] { [0.,self.offset,self.radius] }

    pub fn tool(&self) -> Result<Brep,cad_kernel::KernelError> {
        let at = self.origin();
        let [from,to] = self.axial;
        let (s0,s1) = (from/self.rise-TAU/2.-FRAC_PI_2-1.,to/self.rise+TAU/2.+FRAC_PI_2+1.);
        let corner = |u: f64,side: f64| {
            let x = s0*self.rise+side*(FRAC_PI_2*self.rise-u*self.pressure.tan());
            let r = self.radius+x*self.taper.tan()+u;
            [x,at[1]+r*s0.cos(),at[2]+r*s0.sin()]
        };
        let h = self.depth;
        let p = [corner(-h,-1.),corner(h,-1.),corner(h,1.),corner(-h,1.)];
        let normal = normalised(cross(sub(p[1],p[0]),sub(p[2],p[0])))
            .ok_or_else(|| cad_kernel::KernelError::failed("empty thread section"))?;
        let edges = (0..4).map(|i| ProfileEdge::Line {a:p[i],b:p[(i+1)%4]}).collect();
        let section = Profile {origin:p[0],normal,loops:vec![edges],names:Vec::new()};
        let tool = tapered(&section,at,[1.,0.,0.],s1-s0,self.rise*(s1-s0),self.taper)?;
        let tool = kept(&tool,[from,0.,0.],[1.,0.,0.],0.)?;
        kept(&tool,[to,0.,0.],[-1.,0.,0.],0.)
    }

    pub fn motion(&self) -> Trajectory {
        let worm = Trajectory::Twist(Screw {origin:self.origin(),axis:[1.,0.,0.],ratio:1.,advance:0.});
        let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:self.ratio,advance:0.});
        Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
    }
}
