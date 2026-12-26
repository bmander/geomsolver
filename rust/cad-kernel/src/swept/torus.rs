//! Contact on a circular meridian. In the radial, azimuthal, axial
//! frame let (A,T,B) be the core velocity and (L,M,K) the angular
//! velocity. The radial and axial components alone determine both
//! sheets. See lean/Torus.lean for the identities used here.
use crate::{V,geom::Frame,trajectory::{Screw,Twist},util::{fmath::{Det,HALF_READ},space::{add,cross,dot,norm,scale,sub}}};
use super::tube::Tube;

/// One body twist expressed at the centre of the core circle.
pub(super) struct Circle {
    centre: [f64;3],
    omega: [f64;3],
    radius: f64,
    scale: f64,
}

impl Circle {
    pub fn new(f: &Frame,[radius,z]: [f64;2],w: &Twist) -> Self {
        let local = |v| [dot(f.x,v),dot(f.y,v),dot(f.z,v)];
        let centre = local(w.velocity(f.at([0.,0.,z])));
        let omega = local(w.omega);
        let scale = centre.iter().map(|v| v.abs()).sum::<f64>()+radius*omega.iter().map(|v| v.abs()).sum::<f64>();
        Self {centre,omega,radius,scale}
    }

    // The velocity at centre + R e is U + R (ω × e).
    fn at(&self,(s,c): (f64,f64)) -> ([f64;3],[f64;3]) {
        let [x,y,z] = self.centre;
        let [i,j,k] = self.omega;
        let (l,m) = (i*c+j*s,j*c-i*s);
        ([x*c+y*s,y*c-x*s+self.radius*k,z-self.radius*m],[l,m,k])
    }

    // Sθ × St = R (B,0,−A). Leave near-whole contacts to their
    // original evaluator, which can continue through a pinch.
    fn normal(&self,[a,_,b]: [f64;3],side: f64) -> Option<[f64;2]> {
        let d = (a*a+b*b).sqrt();
        if !(d > HALF_READ*self.scale && d.is_finite()) { return None }
        Some([side*b/d,-side*a/d])
    }

    pub fn point(&self,sc: (f64,f64),side: f64,r: f64,z: f64) -> Option<[f64;3]> {
        let [p,q] = self.normal(self.at(sc).0,side)?;
        let rho = self.radius+r*p;
        Some([rho*sc.1,rho*sc.0,z+r*q])
    }

    /// Signed second depth derivative at contact. The cross product
    /// term in Ring::bend cancels part of each principal curvature
    /// term. No meridian angle, point lift or second root is needed.
    pub fn bend(&self,dw: &Self,sc: (f64,f64),side: f64,r: f64) -> Option<f64> {
        let (v,[l,m,k]) = self.at(sc);
        let [p,q] = self.normal(v,side)?;
        let [a,t,b] = v;
        let [da,_,db] = dw.at(sc).0;
        let h = p*b-q*a;
        let g = k*p-l*q;
        let radius = self.radius;
        let bend = h*(h/r-m)+(t+r*g)*(p*t-radius*g)/(radius+r*p)-p*da-q*db;
        bend.is_finite().then_some(bend)
    }
}

/// A point carried by one turn, written as a constant plus a harmonic.
struct Harmonic { cos: V,sin: V,rate: f64 }

impl Harmonic {
    fn at(&self,t: f64) -> (V,V) {
        let (s,c) = (t*self.rate).dsin_cos();
        (add(scale(self.cos,c),scale(self.sin,s)),
            sub(scale(self.sin,c*self.rate),scale(self.cos,s*self.rate)))
    }
}

/// In the common frame the observer carries the query and the source
/// carries the core centre. When the latter turn preserves the circle
/// plane's normal, their difference is the entire distance query.
pub(super) struct Orbit {
    base: V,query: Harmonic,centre: Harmonic,radius: f64,accel: f64,
}

impl Orbit {
    pub fn new(tube: &Tube,x: V) -> Option<Self> {
        let crate::trajectory::Trajectory::Relative {source,observer} = tube.path else { return None };
        let (s,o) = (source.screw()?,observer.screw()?);
        let f = &tube.ring.frame;
        if !(s.is_turn() && o.is_turn() && (s.axis == f.z || s.axis == scale(f.z,-1.))) { return None }
        // The harmonic bounds assume the unit axes of rigid turns.
        if [s,o].iter().any(|w| (dot(w.axis,w.axis)-1.).abs() > 16.*f64::EPSILON) { return None }
        let local = |v| [dot(f.x,v),dot(f.y,v),dot(f.z,v)];
        let turn = |w: Screw,p: V| {
            let d = sub(p,w.origin);
            let along = scale(w.axis,dot(w.axis,d));
            let cos = sub(d,along);
            (add(w.origin,along),Harmonic {cos:local(cos),sin:local(cross(w.axis,d)),rate:w.ratio})
        };
        let (p,query) = turn(o,x);
        let (c,centre) = turn(s,f.at([0.,0.,tube.height]));
        let acceleration = |h: &Harmonic| norm(h.cos)*h.rate.abs()*h.rate.abs();
        let accel = acceleration(&query)+acceleration(&centre);
        Some(Self {base:local(sub(p,c)),query,centre,radius:tube.radius,accel})
    }

    /// Bounds in the same frame as at(). Each harmonic traces a circle.
    pub fn rates(&self) -> [f64;2] {
        let speed = |h: &Harmonic| norm(h.cos)*h.rate.abs();
        [speed(&self.query)+speed(&self.centre),self.accel]
    }

    pub fn at(&self,t: f64) -> (V,V) {
        let (x,v) = self.query.at(t);
        let (c,u) = self.centre.at(t);
        (add(self.base,sub(x,c)),sub(v,u))
    }

    /// For G = ((ρ−R)²+z²)/2, G' = q·v − R ρ'.
    /// On a strictly convex stretch the derivative gives the unique
    /// minimum or the nearer stop. Leave other stretches to the
    /// existing basin search. The final value uses the actual pose.
    pub fn minimum(&self,lo: f64,hi: f64) -> Option<f64> {
        let (q,v) = self.at(0.5*(lo+hi));
        let w = 0.5*(hi-lo);
        let rho = q[0].dhypot(q[1]);
        let speed = norm(v);
        let dv = self.accel*w;
        let reach = (speed+dv)*w;
        let low = rho-reach;
        if !(low > 0. && speed > dv) { return None }
        // G'' = |v|² − R L²/ρ³ + (q−R e)·q'', L = x v_y−y v_x.
        // |L'| ≤ ρ |q''|. Bound each term on the full bracket.
        let l = (q[0]*v[1]-q[1]*v[0]).abs()+(rho+reach)*dv;
        let g = (rho-self.radius).dhypot(q[2])+reach;
        let loss = self.radius*(l/low).dpowi(2)/low+g*self.accel;
        if !((speed-dv).dpowi(2) > loss+HALF_READ*speed*speed) { return None }
        let rate = |t| {
            let (q,v) = self.at(t);
            let rho = q[0].dhypot(q[1]);
            let d = dot(q,v)-self.radius*(q[0]*v[0]+q[1]*v[1])/rho;
            d.is_finite().then_some(d)
        };
        let (a,b) = (rate(lo)?,rate(hi)?);
        if a >= 0. { return Some(lo) }
        if b <= 0. { return Some(hi) }
        Some(crate::util::roots::bracketed_root(rate,lo,a,hi,b,f64::EPSILON*(hi-lo)))
    }
}
