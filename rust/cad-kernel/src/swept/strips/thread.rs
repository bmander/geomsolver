//! The six inequalities of a strip between coaxial cones and ruled
//! helicoids, clipped by two axial planes. At a point carried back by
//! the observer, the source rotation changes only the phase. No search
//! for the nearest face or lift of a periodic surface is needed.
use crate::util::fmath::Det;
use crate::geom::{Frame,Surface};
use crate::topo::Brep;
use crate::trajectory::{Screw,Trajectory};
use crate::util::space::{add,sub,scale,cross,dot,norm};
use crate::V;
use std::f64::consts::TAU;

#[derive(Clone,Copy)]
struct Flank { phase: f64, pitch: f64, slope: f64 }

fn centred(x: f64) -> f64 { x-TAU*(x/TAU).round() }

#[derive(Clone)]
pub(in crate::swept) struct Thread {
    frame: Frame,
    axial: [f64;2],
    radial: [f64;2],
    taper: f64,
    pitch: f64,
    phase: f64,
    half: f64,
    slope: f64,
    opening: f64,
    source: f64,
    observer: Screw,
    samples: Vec<(f64,f64,f64)>,
}

impl Thread {
    pub(in crate::swept) fn read(tool: &Brep,path: &Trajectory,[a,b]: [f64;2],tol: f64) -> Option<Self> {
        let Trajectory::Relative {source,observer} = path else { return None };
        let (Trajectory::Twist(w),Trajectory::Twist(g)) = (source.as_ref(),observer.as_ref()) else { return None };
        if !w.is_turn() || !g.is_turn() || !(a < b) { return None }
        let frame = Frame::about(w.origin,w.axis);
        let mut axial = [None;2];
        let mut radial = [None;2];
        let mut taper = None;
        for f in tool.faces() {
            let sign = if f.reversed { -1. } else { 1. };
            match &f.surface {
                Surface::Plane(p) => {
                    let d = dot(p.z,w.axis)*sign;
                    if d.abs() < 1.-1e-13 { return None }
                    let h = w.height(p.o);
                    let end = &mut axial[usize::from(d > 0.)];
                    if end.is_some_and(|x: f64| (x-h).abs() > tol) { return None }
                    *end = Some(h);
                }
                Surface::Cone(p,r,_) | Surface::Cylinder(p,r) => {
                    let d = dot(p.z,w.axis);
                    if d.abs() < 1.-1e-13 || w.radius(p.o) > tol { return None }
                    let k = if let Surface::Cone(_,_,t) = f.surface { d*t.dtan() } else { 0. };
                    if taper.is_some_and(|x: f64| (x-k).abs() > 1e-10) { return None }
                    taper = Some(k);
                    let r = r-k*w.height(p.o);
                    let wall = &mut radial[usize::from(sign > 0.)];
                    if wall.is_some_and(|x: f64| (x-r).abs() > tol) { return None }
                    *wall = Some(r);
                }
                _ => { f.surface.defined::<crate::blend::Blend>()?; }
            }
        }
        let axial = [axial[0]?,axial[1]?];
        let radial = [radial[0]?,radial[1]?];
        let taper = taper?;
        if axial[0] >= axial[1] || radial[0] >= radial[1] ||
            axial.iter().any(|&x| radial[0]+taper*x <= tol) { return None }
        let mut flanks: [Option<Flank>;2] = [None;2];
        for face in tool.faces() {
            let Some(blend) = face.surface.defined::<crate::blend::Blend>() else { continue };
            let crate::geom::Carry::Screw {center,axis,..} = blend.carry else { return None };
            if dot(axis,w.axis).abs() < 1.-1e-13 || w.radius(center) > tol { return None }
            if !matches!(blend.a,crate::geom::Curve::Line {..}) || blend.a != blend.b || blend.ta != blend.tb { return None }
            // dθ = pitch dx + slope d(r - taper x) on the ruling
            // and on the screw. Both are constant for a radial line.
            let (p,u,v) = face.surface.d1([0.5,0.5]);
            let [y,z,x] = frame.local(p);
            let r = y.dhypot(z);
            let e = scale(add(scale(frame.x,y),scale(frame.y,z)),1./r);
            let t = cross(w.axis,e);
            if dot(u,t).abs() > tol { return None }
            let dx = |d| dot(d,w.axis);
            let dh = |d| dot(d,e)-taper*dx(d);
            let det = dx(u)*dh(v)-dx(v)*dh(u);
            if det.abs() < tol*tol { return None }
            let angular = dot(v,t)/r;
            let pitch = -angular*dh(u)/det;
            let slope = angular*dx(u)/det;
            let phase = centred(z.datan2(y)-pitch*x-slope*(r-taper*x));
            let upper = (dot(cross(u,v),t) > 0.) != face.reversed;
            let slot = &mut flanks[usize::from(upper)];
            if let Some(old) = slot {
                if (old.pitch-pitch).abs() > 1e-9 || (old.slope-slope).abs() > 1e-9 ||
                    centred(old.phase-phase).abs() > 1e-8 { return None }
            }
            *slot = Some(Flank {phase,pitch,slope});
        }
        let (l,h) = (flanks[0]?,flanks[1]?);
        if (l.pitch-h.pitch).abs() > 1e-9 { return None }
        let mid = 0.5*(radial[0]+radial[1]);
        let opening = 0.5*(h.slope-l.slope);
        let half = 0.5*(h.phase-l.phase+2.*opening*mid).rem_euclid(TAU)-opening*mid;
        let slope = 0.5*(l.slope+h.slope);
        let phase = l.phase+half;
        let width = radial.map(|r| half+opening*r);
        if width.iter().any(|&x| !(x > 0. && x < TAU*0.5)) { return None }
        let span = (b-a)*(w.ratio.abs()+g.ratio.abs()*(1.+l.pitch.abs()*tool.size()));
        let interval = 0.13_f64.min(0.4*width[0].min(width[1]));
        let n = ((span/interval).ceil() as usize).max(8);
        if n > 16384 { return None }
        let samples = Self::poses(g,a,b,n);
        let field = Self {frame,axial,radial,taper,pitch:l.pitch,phase,half,slope,opening,source:w.ratio,observer:*g,samples};
        // A trimmed subset or an extra turn cannot be substituted for
        // this one complete strip. Every tool corner must agree with
        // the reconstructed support equations in the unposed frame.
        if tool.vertices().iter().any(|v| field.value(frame.local(v.point()),0.).abs() > 32.*tol) { return None }
        Some(field)
    }

    fn poses(g: &Screw,a: f64,b: f64,n: usize) -> Vec<(f64,f64,f64)> {
        (0..=n).map(|i| {
            let t = if i == n { b } else { a+(b-a)*(i as f64/n as f64) };
            let (s,c) = (g.ratio*t).dsin_cos();
            (t,s,c)
        }).collect()
    }

    pub(in crate::swept) fn feature(&self) -> f64 {
        self.radial[1]-self.radial[0]
    }

    /// Halve the time step for checks independent of the fit's brackets.
    pub(in crate::swept) fn refined(&self) -> Self {
        let mut finer = self.clone();
        let n = 2*(self.samples.len()-1);
        let a = self.samples[0].0;
        let b = self.samples.last().unwrap().0;
        finer.samples = Self::poses(&self.observer,a,b,n);
        finer
    }

    /// Enclose the two outer circles swept by the observer. At one
    /// instant the frustum lies in their convex hull. Between instants
    /// the rotation chord misses by at most radius * angle² / 8.
    pub(in crate::swept) fn bounds(&self) -> (V,V) {
        let mut lo = [f64::INFINITY;3];
        let mut hi = [f64::NEG_INFINITY;3];
        let g = self.observer;
        let dt = self.samples[1].0-self.samples[0].0;
        for h in self.axial {
            let o = add(self.frame.o,scale(self.frame.z,h));
            let r = self.radial[1]+self.taper*h;
            let pad = (norm(sub(o,g.origin))+r)*(g.ratio*dt).dpowi(2)/8.;
            for &(t,_,_) in &self.samples {
                let m = crate::geom::Rigid::turn(g.origin,g.axis,-g.ratio*t);
                let p = m.point(o);
                let n = m.vector(self.frame.z);
                for i in 0..3 {
                    let a = r*(1.-n[i]*n[i]).max(0.).sqrt()+pad;
                    lo[i] = lo[i].min(p[i]-a);
                    hi[i] = hi[i].max(p[i]+a);
                }
            }
        }
        (lo,hi)
    }

    /// Maximum violation of the axial, radial and angular intervals.
    /// Scale the angular violation to a length on the flank.
    #[inline]
    fn value(&self,[y,z,x]: V,t: f64) -> f64 {
        let h = (y*y+z*z).sqrt()-self.taper*x;
        let d = (self.axial[0]-x).max(x-self.axial[1]).max(self.radial[0]-h).max(h-self.radial[1]);
        let k = self.pitch.abs().max(1./self.radial[1].abs().max(1e-9));
        if d*k > TAU*0.5 { return d }
        let theta = z.datan2(y)-self.source*t;
        let arc = centred(theta-self.phase-self.pitch*x-self.slope*h).abs()-self.half-self.opening*h;
        d.max(arc/k)
    }

    pub(in crate::swept) fn depth(&self,p: V,limit: f64) -> f64 {
        let g = self.observer;
        let offset = sub(p,g.origin);
        let along = scale(g.axis,dot(g.axis,offset));
        let base = self.frame.local(add(g.origin,along));
        let project = |q| [self.frame.x,self.frame.y,self.frame.z].map(|e| dot(q,e));
        let (u,v) = (project(sub(offset,along)),project(cross(g.axis,offset)));
        let point = |(_,s,c)| add(base,add(scale(u,c),scale(v,s)));
        let at = |sample: (f64,f64,f64)| self.value(point(sample),sample.0);
        let eval = |t: f64| { let (s,c) = (t*g.ratio).dsin_cos(); at((t,s,c)) };
        // On a long roll most poses cannot reach the point even
        // with the entire annulus filled. Test blocks at their middle.
        // The source turn leaves radius and axial height unchanged.
        // Both change by at most the observer arc length, and the
        // conical height by at most (1+|taper|) times that length.
        let speed = g.ratio.abs()*norm(u)*(1.+self.taper.abs());
        let mut best = limit;
        let mut i = 0;
        while i+1 < self.samples.len() {
            let j = (i+64).min(self.samples.len()-1);
            let m = (i+j)/2;
            let [y,z,x] = point(self.samples[m]);
            let h = (y*y+z*z).sqrt()-self.taper*x;
            let lower = (self.axial[0]-x).max(x-self.axial[1]).max(self.radial[0]-h).max(h-self.radial[1]);
            let dt = (self.samples[j].0-self.samples[m].0).max(self.samples[m].0-self.samples[i].0);
            if lower-speed*dt < best {
                best = best.min(super::super::fitted::minimum(&self.samples[i..=j],|s| s.0,at,eval,None));
            }
            i = j;
        }
        best
    }
}
