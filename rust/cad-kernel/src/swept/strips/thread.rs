//! The six inequalities of a strip between coaxial cones and ruled
//! helicoids, clipped by two axial planes. At a point carried back by
//! the observer, the source rotation changes only the phase. No search
//! for the nearest face or lift of a periodic surface is needed.
use crate::geom::{Frame,Surface};
use crate::topo::Brep;
use crate::trajectory::{Screw,Trajectory};
use crate::util::space::{add,sub,scale,cross,dot,norm};
use crate::V;
use std::f64::consts::TAU;

#[derive(Clone,Copy)]
struct Flank { phase: f64, pitch: f64, slope: f64 }

fn centred(x: f64) -> f64 { x-TAU*(x/TAU).round() }

pub(super) struct Thread {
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
    pub(super) fn read(tool: &Brep,path: &Trajectory,[a,b]: [f64;2],tol: f64) -> Option<Self> {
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
                    let k = if let Surface::Cone(_,_,t) = f.surface { d*t.tan() } else { 0. };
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
            let r = y.hypot(z);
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
            let phase = centred(z.atan2(y)-pitch*x-slope*(r-taper*x));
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
        if n > 4096 { return None }
        let samples = (0..=n).map(|i| {
            let t = a+(b-a)*(i as f64/n as f64);
            let (s,c) = (g.ratio*t).sin_cos();
            (t,s,c)
        }).collect();
        let field = Self {frame,axial,radial,taper,pitch:l.pitch,phase,half,slope,opening,source:w.ratio,observer:*g,samples};
        // A trimmed subset or an extra turn cannot be substituted for
        // this one complete strip. Every tool corner must agree with
        // the reconstructed support equations in the unposed frame.
        if tool.vertices().iter().any(|v| field.value(frame.local(v.point()),0.).abs() > 32.*tol) { return None }
        Some(field)
    }

    /// Enclose the two outer circles swept by the observer. At one
    /// instant the frustum lies in their convex hull. Between instants
    /// the rotation chord misses by at most radius * angle² / 8.
    pub(super) fn bounds(&self) -> (V,V) {
        let mut lo = [f64::INFINITY;3];
        let mut hi = [f64::NEG_INFINITY;3];
        let g = self.observer;
        let dt = self.samples[1].0-self.samples[0].0;
        for h in self.axial {
            let o = add(self.frame.o,scale(self.frame.z,h));
            let r = self.radial[1]+self.taper*h;
            let pad = (norm(sub(o,g.origin))+r)*(g.ratio*dt).powi(2)/8.;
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
        let theta = z.atan2(y)-self.source*t;
        let arc = centred(theta-self.phase-self.pitch*x-self.slope*h).abs()-self.half-self.opening*h;
        d.max(arc/k)
    }

    pub(super) fn depth(&self,p: V) -> f64 {
        let g = self.observer;
        let offset = sub(p,g.origin);
        let along = scale(g.axis,dot(g.axis,offset));
        let base = self.frame.local(add(g.origin,along));
        let project = |q| [self.frame.x,self.frame.y,self.frame.z].map(|e| dot(q,e));
        let (u,v) = (project(sub(offset,along)),project(cross(g.axis,offset)));
        let at = |(t,s,c)| self.value(add(base,add(scale(u,c),scale(v,s))),t);
        let eval = |t: f64| { let (s,c) = (t*g.ratio).sin_cos(); at((t,s,c)) };
        const GOLDEN: f64 = 0.3819660112501051;
        let mut left = f64::INFINITY;
        let mut mid = at(self.samples[0]);
        let mut best = mid;
        for (i,&sample) in self.samples.iter().enumerate().skip(1) {
            let right = at(sample);
            best = best.min(right);
            let end = i == self.samples.len()-1 && right < mid;
            if end || (mid <= left && mid <= right && (mid < left || mid < right)) {
                // Include kinks (two simultaneously active constraints)
                // as well as smooth stationary points.
                let mut a = self.samples[if end { i-1 } else { i.saturating_sub(2) }].0;
                let mut b = sample.0;
                let mut l = a+GOLDEN*(b-a);
                let mut h = b-GOLDEN*(b-a);
                let (mut fl,mut fh) = (eval(l),eval(h));
                for _ in 0..23 {
                    if fl < fh {
                        b=h; h=l; fh=fl;
                        l = a+GOLDEN*(b-a); fl=eval(l);
                    } else {
                        a=l; l=h; fl=fh;
                        h = b-GOLDEN*(b-a); fh=eval(h);
                    }
                }
                best = best.min(fl).min(fh);
            }
            left = mid;
            mid = right;
        }
        best
    }
}
