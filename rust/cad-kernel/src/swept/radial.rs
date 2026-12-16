//! A ball mill swung radially about a point. Its centre describes arcs on a sphere:
//! equally spaced meridians, then complete parallels up to a final plunge at the pole.
//! Where the shank reaches past the stock and the paths cover it, every ray through
//! the stock is cut from its first encounter with a ball all the way out.
//!
//! On a ray u the first ball is the one maximising u·n over the centre directions n.
//! This partitions the boundary without intersecting hundreds of overlapping sweeps.
//! Neighbouring meridians share a bisecting plane, neighbouring parallels a cone.
//! The first parallel meets each meridian in two branches, tangent surfaces at their
//! common centre direction. Keep that vertex and fit each branch separately.
use super::raster::Mill;
use crate::geom::{Curve,Frame,Surface,V};
use crate::topo::{unwrap,Brep,Coedge,EdgeCurve,EdgeId,Editor,Face,Pcurve,VertexId};
use crate::trajectory::{Piece,Trajectory};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

struct Passes {
    frame: Frame,
    d: f64, // radius traced by the centres
    r: f64, // ball radius
    clearance: f64, // far end of the shank or nearest retract, whichever is closer
    start: f64,
    count: usize,
    rings: Vec<f64>, // latitudes, including the pole
}

fn direction(f: Frame,lon: f64,lat: f64) -> V {
    let (s,c) = lat.dsin_cos();
    let (y,x) = lon.dsin_cos();
    add(scale(f.z,s),add(scale(f.x,c*x),scale(f.y,c*y)))
}

fn twist(p: &Piece) -> Option<crate::trajectory::Screw> {
    match p.path {
        Trajectory::Twist(s) | Trajectory::Placed {twist:s,..} => Some(s),
        _ => None,
    }
}

impl Passes {
    fn read(m: &Mill,pieces: &[Piece],roll: [f64;2],tol: f64) -> Option<Self> {
        if roll != [pieces.first()?.over[0],pieces.last()?.over[1]] { return None }
        let full = pieces.iter().find(|p| twist(p).is_some_and(|s|
            s.is_turn() && (s.ratio*(p.over[1]-p.over[0])).abs() >= TAU-1e-12))?;
        let turn = twist(full)?;
        let (o,z) = (turn.origin,unit(turn.axis));
        let d = norm(sub(full.path.pose(full.over[0]).ok()?.point(m.c),o));
        if !(d > m.r && tol > 0.) { return None }
        let eps = (tol/8.).min(1e-9*d);
        let angle = eps/d;
        let mut clearance = d+m.h;
        let (mut arcs,mut rings,mut plunges) = (Vec::new(),Vec::new(),Vec::new());
        for p in pieces {
            let s = twist(p)?;
            let [lo,hi] = p.over;
            let (a,b) = (p.path.pose(lo).ok()?,p.path.pose(hi).ok()?);
            let n = unit(a.vector(m.axis));
            let c = sub(a.point(m.c),o);
            let h = dot(c,n);
            if norm(sub(c,scale(n,h))) > eps || h < d-eps { return None }
            if s.is_slide() {
                let end = sub(b.point(m.c),o);
                let k = dot(end,n);
                if norm(sub(end,scale(n,k))) > eps || (k.min(h)-d).abs() > eps { return None }
                plunges.push(n);
                continue
            }
            if !s.is_turn() || norm(sub(s.origin,o)) > eps { return None }
            if h > d+eps {
                clearance = clearance.min(h-m.r);
                continue
            }
            let w = unit(s.axis);
            let sweep = s.ratio*(hi-lo);
            let lat = dot(n,z).datan2(norm(cross(n,z)));
            if norm(cross(z,w)) <= angle && sweep.abs() >= TAU-angle {
                rings.push(lat);
            } else {
                let east = unit(cross(z,n));
                if norm(sub(scale(w,sweep.signum()),scale(east,-1.))) > angle { return None }
                arcs.push((n,lat,sweep.abs()));
            }
        }
        let &(first,start,span) = arcs.first()?;
        let count = arcs.len();
        if count < 3 || !(start > angle && start+span < FRAC_PI_2-angle) { return None }
        let frame = Frame::new(o,z,first);
        let pitch = TAU/count as f64;
        for (i,&(n,lat,length)) in arcs.iter().enumerate() {
            if (lat-start).abs() > angle || (length-span).abs() > angle
                || norm(sub(n,direction(frame,i as f64*pitch,start))) > angle { return None }
        }
        rings.sort_by(f64::total_cmp);
        if (rings.first()? - (start+span)).abs() > angle { return None }
        // A plunge adds no lower surface unless it is the one at the pole.
        let mut pole = false;
        for n in plunges {
            if norm(sub(n,z)) <= angle { pole = true; continue }
            let lat = dot(n,z).datan2(norm(cross(n,z)));
            if rings.iter().any(|&l| (lat-l).abs() <= angle) { continue }
            let lon = dot(n,frame.y).datan2(dot(n,frame.x));
            let nearest = (lon/pitch).round()*pitch;
            if norm(sub(n,direction(frame,nearest,start))) > angle { return None }
        }
        if !pole { return None }
        rings.push(FRAC_PI_2);
        if rings.windows(2).any(|w| w[1]-w[0] <= angle) { return None }
        Some(Self {frame,d,r:m.r,start,count,rings,clearance})
    }

    /// First intersection on a unit ray whose angle from the nearest centre has cosine c.
    fn radius(&self,c: f64) -> f64 {
        self.d*c-(self.r*self.r-self.d*self.d*(1.-c*c)).sqrt()
    }

    /// Restrict this construction to stock with a circular base and an uncut core.
    /// Bound its other faces between concentric spheres. On a coaxial cylinder the
    /// extrema are at its ends, on a level disc or annulus at its rims or centre.
    fn covers(&self,blank: &Brep,tol: f64) -> bool {
        let f = self.frame;
        let half = PI/self.count as f64;
        let end = self.rings[0];
        // At a bisector the change from the starting ball to its meridian
        // must precede the change from the meridian to the first parallel.
        if self.start.dtan()*half.dcos() >= (end.dsin()-half.dsin())/end.dcos() { return false }
        let worst = self.rings.windows(2).map(|w| ((w[1]-w[0])/2.).dcos())
            .fold(self.start.dcos()*half.dcos(),f64::min);
        // At distance h the nearest shank axis is at most h sin(angle) away.
        // The worst angle occurs at the base between two starts or midway
        // between successive parallels. Require overlap out to the stock's edge.
        let outer = self.clearance.min((self.r-tol)/(1.-worst*worst).sqrt());
        if outer <= self.d { return false }
        let inner = self.radius(worst);
        let axial = |a: Frame| norm(cross(a.z,f.z))*outer <= tol && norm(cross(sub(a.o,f.o),f.z)) <= tol;
        let mut base = false;
        for face in blank.faces() {
            let height = |p| dot(sub(p,f.o),f.z);
            let (low,high) = match face.surface {
                Surface::Plane(g) if norm(cross(g.z,f.z))*outer <= tol => {
                    let z = height(g.o);
                    if z < -tol || face.loops.is_empty() || face.loops.len() > 2 { return false }
                    let mut low = if face.loops.len() == 1 { z } else { f64::INFINITY };
                    let mut high: f64 = 0.;
                    for co in face.loops.iter().flatten() {
                        let EdgeCurve::Curve(Curve::Circle(a,r)) = blank.edge(co.edge).curve else { return false };
                        if !axial(a) { return false }
                        low = low.min(z.dhypot(r));
                        high = high.max(z.dhypot(r));
                    }
                    if z.abs() <= tol {
                        if base || face.loops.len() != 1 || high <= inner+tol || high >= outer-tol
                            || dot(g.z,f.z)*(if face.reversed { -1. } else { 1. }) >= 0. { return false }
                        base = true;
                        continue
                    }
                    (low,high)
                }
                Surface::Cylinder(g,r) if axial(g) => {
                    let (mut low,mut high) = (f64::INFINITY,0f64);
                    for co in face.loops.iter().flatten() {
                        let e = blank.edge(co.edge);
                        match e.curve {
                            EdgeCurve::Curve(Curve::Circle(a,_)) if axial(a) => (),
                            EdgeCurve::Curve(Curve::Line {..}) => (),
                            _ => return false,
                        }
                        for v in e.v {
                            let z = height(blank.vertex(v).p);
                            if z < -tol { return false }
                            low = low.min(z);
                            high = high.max(z);
                        }
                    }
                    (low.dhypot(r),high.dhypot(r))
                }
                Surface::Torus(g,big,r) if axial(g) && height(g.o) >= r.abs() => {
                    let c = height(g.o).dhypot(big);
                    (c-r.abs(),c+r.abs())
                }
                _ => return false,
            };
            if !(low > inner+tol && high < outer-tol) { return false }
        }
        base
    }
}

/// The smaller circle arc between two vertices. Its orientation is fixed by their order.
fn arc(b: &mut Editor,centre: V,v: [VertexId;2]) -> EdgeId {
    let [x,y] = v.map(|id| sub(b.as_brep().vertex(id).p,centre));
    let axis = cross(x,y);
    let t = norm(axis).datan2(dot(x,y));
    b.edge(EdgeCurve::Curve(Curve::Circle(Frame::new(centre,axis,x),norm(x))),[0.,t],v)
}

/// The edge inverted on its face, unwrapped about a point in the same chart.
fn on(b: &Editor,s: &Surface,edge: EdgeId,reversed: bool,near: [f64;2]) -> Coedge {
    let [a,b] = b.as_brep().edge(edge).v.map(|v| unwrap(s.inverse(b.as_brep().vertex(v).p),near,s.periods()));
    Coedge {edge,reversed,pcurve:Pcurve::Inverse {a,b}}
}

fn patch(b: &mut Editor,surface: Surface,edges: &[(EdgeId,bool)],near: [f64;2],name: &str) {
    let lp = edges.iter().map(|&(e,rev)| on(b,&surface,e,rev,near)).collect();
    b.face(Face {surface,reversed:true,loops:vec![lp],name:name.into()});
}

struct Side {
    foot: VertexId,
    shoulder: VertexId,
    top: VertexId,
    ball: EdgeId,
    flank: EdgeId,
}

impl Passes {
    fn point(&self,lon: f64,lat: f64,c: f64) -> V {
        add(self.frame.o,scale(direction(self.frame,lon,lat),self.radius(c)))
    }

    /// Longitude offset a from a meridian. A ray with latitude l projects to
    /// latitude atan(tan(l)/cos(a)) in the meridian plane. At the first parallel
    /// B the two centre distances are equal where sin(B-l) = cos(l) |sin(a)|.
    fn join(&self,a: f64) -> f64 {
        let end = self.rings[0];
        (end.dsin()-a.dsin().abs()).datan2(end.dcos())
    }

    /// Shared edge between two passes. Below the contact circle it is the intersection
    /// of their starting balls. Above it the ray's nearest centre is its projection.
    fn side(&self,b: &mut Editor,lon: f64,half: f64,tol: f64) -> Option<Side> {
        let f = self.frame;
        let low = (self.start.dtan()*half.dcos()).datan2(1.);
        let high = self.join(half);
        let foot = b.vertex(self.point(lon,0.,self.start.dcos()*half.dcos()));
        let flank_at = |t: f64| {
            let l = low+(high-low)*t;
            let y = l.dcos()*half.dsin();
            self.point(lon,l,(1.-y*y).sqrt())
        };
        let shoulder = b.vertex(flank_at(0.));
        let top = b.vertex(flank_at(1.));
        let centre = f.at([self.d*self.start.dcos()*half.dcos()*lon.dcos(),
                           self.d*self.start.dcos()*half.dcos()*lon.dsin(),self.d*self.start.dsin()]);
        let ball = arc(b,centre,[foot,shoulder]);
        let flank = fitted(b,flank_at,[shoulder,top],tol)?;
        Some(Side {foot,shoulder,top,ball,flank})
    }

    fn build(&self,tol: f64) -> Option<Brep> {
        let mut b = Brep::editor();
        let f = self.frame;
        let half = PI/self.count as f64;
        let sides = (0..self.count).map(|i| self.side(&mut b,(2.*i as f64+1.)*half,half,tol)).collect::<Option<Vec<_>>>()?;
        let (mut base,mut rim) = (Vec::new(),Vec::new());
        for i in 0..self.count {
            let lon = 2.*i as f64*half;
            let (left,right) = (&sides[(i+self.count-1)%self.count],&sides[i]);
            let x = direction(f,lon,0.);
            let n = direction(f,lon,self.start);
            let c = add(f.o,scale(n,self.d));
            let w = cross(x,f.z);
            let bottom = arc(&mut b,add(f.o,scale(x,self.d*self.start.dcos())),[left.foot,right.foot]);
            let contact = arc(&mut b,c,[left.shoulder,right.shoulder]);
            base.push((bottom,true));
            patch(&mut b,Surface::Sphere(Frame::new(c,w,n),self.r),
                &[(bottom,false),(right.ball,false),(contact,true),(left.ball,true)],[PI,0.],"start");
            let end = self.rings[0];
            let peak = b.vertex(self.point(lon,end,1.));
            let at = |a: f64| {
                let l = self.join(a);
                self.point(lon+a,l,(end-l).dcos())
            };
            let l = fitted(&mut b,|t| at((t-1.)*half),[left.top,peak],tol)?;
            let r = fitted(&mut b,|t| at(t*half),[peak,right.top],tol)?;
            patch(&mut b,Surface::Torus(Frame::new(f.o,w,x),self.d,self.r),
                &[(contact,false),(right.flank,false),(r,true),(l,true),(left.flank,true)],
                [self.start,PI],"meridian");
            rim.extend([l,r]);
        }
        base.reverse();
        patch(&mut b,Surface::Plane(f),&base,[0.;2],"base");
        // Start the seam of the cap on the first meridian, at its contact vertex.
        rim.rotate_left(1);
        self.cap(&mut b,rim)?;
        b.certify_single_shell().ok()?;
        b.finish_checked(tol).map_err(|e| if crate::debug() { eprintln!("radial: {e:?}") }).ok()
    }

    fn cap(&self,b: &mut Editor,rim: Vec<EdgeId>) -> Option<()> {
        let f = self.frame;
        let mut start = b.as_brep().edge(rim[0]).v[0];
        let mut last = None;
        for pair in self.rings.windows(2) {
            let (l,mid) = (pair[0],(pair[0]+pair[1])/2.);
            let p = self.point(0.,mid,(mid-l).dcos());
            let end = b.vertex(p);
            let centre = add(f.o,scale(f.z,self.d*l.dsin()));
            let s = Surface::Torus(Frame::new(centre,f.z,f.x),self.d*l.dcos(),self.r);
            let seam = arc(b,add(centre,scale(f.x,self.d*l.dcos())),[end,start]);
            let v = |id| unwrap(s.inverse(b.as_brep().vertex(id).p),[0.,PI+l],s.periods())[1];
            let (lo,hi) = (v(start),v(end));
            let ring = |edge,reversed,v| Coedge {edge,reversed,pcurve:Pcurve::Line {a:[0.,v],b:[TAU,v]}};
            let side = |u,reversed| Coedge {edge:seam,reversed,pcurve:Pcurve::Line {a:[u,hi],b:[u,lo]}};
            let mut lp = match last {
                Some(e) => vec![ring(e,false,lo)],
                None => rim.iter().enumerate().map(|(i,&e)| on(b,&s,e,false,[(i as f64+0.5)*PI/self.count as f64,PI+l])).collect(),
            };
            let circle = Curve::Circle(Frame::new(add(f.o,scale(f.z,dot(sub(p,f.o),f.z))),f.z,f.x),dot(sub(p,f.o),f.x));
            let e = b.edge(EdgeCurve::Curve(circle),[0.,TAU],[end,end]);
            lp.extend([side(TAU,true),ring(e,true,hi),side(0.,false)]);
            b.face(Face {surface:s,reversed:true,loops:vec![lp],name:"parallel".into()});
            last = Some(e);
            start = end;
        }
        let c = add(f.o,scale(f.z,self.d));
        patch(b,Surface::Sphere(Frame::new(c,f.y,f.z),self.r),&[(last?,false)],[PI,0.],"pole");
        Some(())
    }
}

fn fitted(b: &mut Editor,at: impl Fn(f64)->V,v: [VertexId;2],tol: f64) -> Option<EdgeId> {
    let (curve,error) = crate::nurbs::fit_curve(&at,7,12,tol*0.001)?;
    if error > tol*0.01 { return None }
    Some(b.edge(EdgeCurve::Curve(Curve::BSpline(curve.into())),[0.,1.],v))
}

pub(super) fn cut(blank: &Brep,m: &Mill,pieces: &[Piece],roll: [f64;2],tol: f64) -> Option<Brep> {
    let p = Passes::read(m,pieces,roll,tol)?;
    if !p.covers(blank,tol) { return None }
    p.build(tol)
}
