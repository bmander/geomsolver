//! Constant twists on a convex polyhedron (lean/Fibre.lean).
//!
//! Parameterise the orbit through x by turns q, or by roll for a
//! translation. The source contains the inverse image at q exactly
//! when every outward plane reads
//!
//! `c + a cos(τq) + b sin(τq) + m q ≤ 0`.
//!
//! At fixed phase these are affine in the integer turn. Intersect all
//! their bounds BEFORE asking whether an integer survives. Different
//! faces cannot use different turns to witness the same membership.
//! A slide has no harmonic term and needs only one interval clip.
use super::V;
use crate::trajectory::Screw;
use crate::util::fmath::Det;
use crate::util::space::{cross,dot,norm,scale,sub};
use std::f64::consts::TAU;

#[derive(Clone,Copy)]
struct Span { lo: f64, hi: f64 }

impl Span {
    // Clip to m q <= h, rounding outwards. Inputs are finite.
    fn clip(&mut self,m: f64,h: f64) -> bool {
        if m > 0. { self.hi = self.hi.min((h/m).next_up()); }
        else if m < 0. { self.lo = self.lo.max((h/m).next_down()); }
        else { return h >= 0. }
        self.lo <= self.hi
    }

    fn mid(self) -> f64 { 0.5*self.lo+0.5*self.hi }

    // Fibre.shifts and Fibre.integer. Any lift of this phase panel
    // meeting the surviving roll will do for a trial. Absence of a
    // lift proves that the entire panel misses, even over many turns.
    fn lift(self,panel: Span) -> Option<f64> {
        let first = (self.lo-panel.hi).next_down().ceil();
        let last = (self.hi-panel.lo).next_up().floor();
        if first > last { return None }
        let k = (0.5*(first+last)).floor();
        Some((panel.mid()+k).clamp(self.lo,self.hi))
    }
}

struct Plane { c: f64, a: f64, b: f64, m: f64, amplitude: f64 }

// With zero axial drift a plane cuts the phase circle in one arc.
// Keep all components in the unwrapped panel, including both pieces
// of an arc crossing its seam. No search or subdivision is needed.
fn arcs(cuts: &[Plane],margin: f64,first: Span) -> Vec<Span> {
    let mut parts = vec![first];
    let mut next: Vec<Span> = Vec::new();
    for f in cuts {
        let q = (f.c-margin)/f.amplitude;
        if q <= -1. { continue }
        let centre = (-f.b).datan2(-f.a)/TAU;
        let width = q.min(1.).dacos()/TAU;
        let lo = (centre-width).next_down();
        let hi = (centre+width).next_up();
        next.clear();
        for p in &parts {
            let start = (p.lo-hi).next_down().ceil() as i64;
            let end = (p.hi-lo).next_up().floor() as i64;
            for k in start..=end {
                let lo = p.lo.max((lo+k as f64).next_down());
                let hi = p.hi.min((hi+k as f64).next_up());
                if lo > hi { continue }
                if let Some(last) = next.last_mut().filter(|p| lo <= p.hi) {
                    last.hi = last.hi.max(hi);
                } else { next.push(Span {lo,hi}); }
            }
        }
        std::mem::swap(&mut parts,&mut next);
        if parts.is_empty() { break }
    }
    parts
}

pub(in crate::swept) enum Reading {
    // No point of the ball is in the tool at any pose.
    Clear,
    // A single pose strictly covers the whole ball.
    Covered(f64),
}

pub(in crate::swept) fn read(planes: &[(V,V)],s: Screw,roll: [f64;2],x: V,r: f64,work: &mut u64) -> Option<Reading> {
    if planes.is_empty() || !(r >= 0. && roll.iter().all(|t| t.is_finite()) && (norm(s.axis)-1.).abs() <= 1e-14) { return None }
    let slide = s.is_slide();
    let rate = if slide { 1. } else { s.ratio.abs()/TAU };
    let pitch = if slide { s.advance/TAU } else { s.advance/s.ratio.abs() };
    let [t0,t1] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    let mut span = Span {lo:t0*rate,hi:t1*rate};
    let turns = span.lo.abs().max(span.hi.abs());
    if !(rate > 0. && rate.is_finite() && pitch.is_finite() && turns.is_finite()) { return None }
    // Decline phases too large to resolve fractional turns reliably.
    if !slide && turns > 1e9 { return None }
    let rel = sub(x,s.origin);
    let height = dot(rel,s.axis);
    let radial = sub(rel,scale(s.axis,height));
    let tangent = cross(s.axis,radial);
    // Allow for pose evaluation, projecting the support planes and
    // converting between roll and turns, including distant origins.
    let origins = planes.iter().map(|&(p,_)| norm(p)).fold(0.,f64::max);
    let size = 1.+origins+norm(x)+norm(s.origin)+pitch.abs()*turns;
    let margin = r+256.*f64::EPSILON*(size+if slide { 0. } else { turns*norm(rel) });
    if !margin.is_finite() { return None }
    let mut cuts = Vec::with_capacity(planes.len());
    for &(p,n) in planes {
        let nz = dot(n,s.axis);
        let (a,b,c) = if slide { (0.,0.,dot(n,sub(x,p))) } else {
            (dot(n,radial),-s.ratio.signum()*dot(n,tangent),dot(n,sub(s.origin,p))+height*nz)
        };
        let m = -pitch*nz;
        let amplitude = a.dhypot(b);
        if ![c,m,amplitude].iter().all(|v| v.is_finite()) { return None }
        // Keep all poses at which the ball could touch this plane.
        if !span.clip(m,margin-c+amplitude) { return Some(Reading::Clear) }
        if amplitude > 0. { cuts.push(Plane {c,a,b,m,amplitude}) }
    }
    // Inclusion always uses one actual pose, checked against all
    // original planes. The clipped span alone is only necessary.
    let inside = |q: f64| {
        let t = (q/rate).clamp(t0,t1);
        let back = s.pose(t).inverse().point(x);
        planes.iter().all(|&(p,n)| dot(n,sub(back,p)) < -margin).then_some(Reading::Covered(t))
    };
    if let Some(hit) = inside(span.mid()) { return Some(hit) }
    if cuts.is_empty() { return None }
    // One period covers every fractional part. Keep it unwrapped
    // to handle negative rolls and the seam without special cases.
    let first = Span {lo:span.lo,hi:span.hi.min((span.lo+1.).next_up())};
    if cuts.iter().all(|f| f.m == 0.) {
        let parts = arcs(&cuts,margin,first);
        if parts.is_empty() { return Some(Reading::Clear) }
        return parts.iter().find_map(|p| inside(p.mid()))
    }
    let mut stack = vec![first];
    while let Some(panel) = stack.pop() {
        if *work >= 64 { return None }
        *work += 1;
        let mid = panel.mid();
        let (sn,cs) = (TAU*mid).dsin_cos();
        let h = TAU*(mid-panel.lo).max(panel.hi-mid);
        let mut possible = span;
        let mut meets = true;
        for f in &cuts {
            // Taylor at the midpoint. The second derivative with
            // respect to angle is bounded by the amplitude.
            let y = f.a*cs+f.b*sn;
            let slope = f.b*cs-f.a*sn;
            let low = (y-h*(slope.abs()+0.5*h*f.amplitude)).max(-f.amplitude);
            if !possible.clip(f.m,margin-f.c-low) { meets = false; break }
        }
        if !meets { continue }
        let Some(q) = possible.lift(panel) else { continue };
        if let Some(hit) = inside(q) { return Some(hit) }
        if mid <= panel.lo || mid >= panel.hi { return None }
        stack.push(Span {lo:mid,..panel});
        stack.push(Span {hi:mid,..panel});
    }
    Some(Reading::Clear)
}
