//! **The tube's own certified cover** (#880 T1f): how a point stands under the sweep's other
//! instants. Use a global lower support for distance to the core circle (lean/GlobalTrim.lean).
//!
//! At one instant write the point relative to the core centre as q, its velocity as v, and
//! ρ = |q_xy|. In the meridian plane (ρ−R,z) = g (p,h), with (p,h) a unit vector. First
//! follow the tangent line q+s v. Its new cylindrical radius u satisfies
//!
//! > 0 ≤ u − ρ − s ρ' = (s² |v_xy|² − (u−ρ)²)/(2ρ).
//!
//! Projecting the new meridian vector onto (p,h) gives a lower bound on its length. Only
//! negative p costs us anything. Returning from the tangent line to the actual trajectory
//! costs at most A s²/2 by the acceleration bound and the 1-Lipschitz distance to a set.
//! Thus for either sign of s, even across the axis or core circle,
//!
//! > d(t+s) ≥ d(t) + s d'(t) − M s²/2,   M = A + max(0,−p) |v_xy|²/ρ.
//!
//! Only the read itself needs a regular normal.
//!
//! **The march and the search.** From the point's own instant each way its own contact climbs: it
//! is marched by steps over which the bound keeps `d` above the greatest read so far less `within`
//! (no dip deeper than that is stepped over), until `d` falls a rounding below that greatest (its
//! sampled top) or the derivative shows a descent. A negative first depth clear of the rounding
//! means `Near`. The climb can also reach the roll's end. Past each top the least of `d` is found
//! best-first over halved stretches, each stretch's floor `d(m) − |d'(m)| w − M w²/2` (its middle
//! `m`, half width `w`) or the Lipschitz one, until every floor stands within `within` of the least
//! read — then refined with the rate where bracketed. Each step at a basin's bottom is of order
//! `√(2 within / M)`, where the first-order march's was `within / V`.

use super::Tube;
use crate::swept::torus::Orbit;
use crate::swept::depth::{Cover,Reading};
use crate::util::fmath::{Det,HALF_READ};
use crate::util::space::{dot,norm};

type V = [f64;3];

/// Depth, derivative and the quadratic loss coefficient at one instant.
#[derive(Clone,Copy,Debug)]
struct Read { t: f64,d: f64,rate: f64,loss: f64,radial: f64,xy2: f64,rho: f64 }

struct Point<'a> { tube: &'a Tube<'a>,x: V,orbit: Option<Orbit>,speed: f64,accel: f64 }

impl Point<'_> {
    fn read(&self,t: f64) -> Option<Read> {
        let tb = self.tube;
        let (q,v) = if let Some(orbit) = &self.orbit {
            orbit.at(t)
        } else {
            let m = tb.path.at(t).ok()?.inverse();
            let f = &tb.ring.frame;
            let [x,y,z] = f.local(m.point(self.x));
            let v = m.velocity(self.x);
            ([x,y,z-tb.height],[dot(v,f.x),dot(v,f.y),dot(v,f.z)])
        };
        let rho = q[0].dhypot(q[1]);
        let dr = rho-tb.radius;
        let g = dr.dhypot(q[2]);
        if !(rho > 0. && g > 0.) { return None }
        let p = dr/g;
        let rate = p*((q[0]*v[0]+q[1]*v[1])/rho)+(q[2]/g)*v[2];
        let radial = (-p).max(0.)/rho;
        let xy2 = v[0]*v[0]+v[1]*v[1];
        let loss = self.accel+radial*xy2;
        (rate.is_finite() && loss.is_finite()).then_some(Read {t,d:g-tb.r,rate,loss,radial,xy2,rho})
    }

    fn floor(&self,r: &Read,w: f64) -> f64 {
        r.d-w*self.speed.min(r.rate.abs()+0.5*r.loss*w)
    }

    /// During the climb we also need to see the first crest, even if
    /// the whole valley beyond it stands above the clearance level.
    /// Up to ρ/(2V) the axis stays at least ρ/2 away. The meridian
    /// norm is convex, so d″ ≥ −A−2V²/ρ there. Step to the vertex
    /// of this lower parabola (the rate cannot yet be negative), or
    /// take a tolerance step if larger so stationary points are crossed.
    fn step(&self,r: &Read,dir: f64,level: f64,most: f64) -> f64 {
        let room = (r.d-level).max(0.);
        if self.speed == 0. { return most }
        let lipschitz = room/self.speed;
        let k = dir*r.rate;
        let m = self.accel+2.*self.speed*self.speed/r.rho;
        let vertex = (k/m).min(0.5*r.rho/self.speed);
        // Keep the same conservative coefficient through the crest.
        // It dominates the global loss even beyond the axis. Ignore
        // positive slope and rationalize the root on descent.
        let down = (-k).max(0.);
        let root = (down*down+2.*m*room).sqrt();
        let small = if root > 0. { 2.*room/(root+down) } else { 0. };
        lipschitz.max(vertex).max(small).min(most)
    }

    /// **The least of `d` about the read `r`, within `w` of it inside `[lo, hi]`**: the rate's root
    /// beside it bracketed and settled by the secant with the Illinois rule (the rate in closed
    /// form), to the rounding of the roll `first`; else the least of the reads.
    fn settle(&self,r: Read,w: f64,[lo,hi]: [f64;2],first: f64) -> Option<Read> {
        if !(w > 0.) { return Some(r) }
        let (l,h) = (self.read((r.t-w).max(lo))?,self.read((r.t+w).min(hi))?);
        let least = |a: Read,b: Read| if b.d < a.d { b } else { a };
        let (mut a,mut b) = if r.rate > 0. { (l,r) } else { (r,h) };
        if !(a.rate < 0. && b.rate > 0.) { return Some(least(least(l,r),h)) }
        let (mut fa,mut fb) = (a.rate,b.rate);
        let mut side = 0;
        while b.t-a.t > first {
            let t = a.t-fa*(b.t-a.t)/(fb-fa);
            let t = if t > a.t && t < b.t { t } else { 0.5*(a.t+b.t) };
            let c = self.read(t)?;
            if c.rate == 0. { return Some(least(least(a,b),c)) }
            if c.rate < 0. { a = c; fa = c.rate; if side == -1 { fb *= 0.5 } side = -1 } else { b = c; fb = c.rate; if side == 1 { fa *= 0.5 } side = 1 }
        }
        Some(least(least(a,b),r))
    }
}

/// A stretch of the roll the search holds: its ends, its middle's read, and its floor.
struct Span { lo: f64,hi: f64,mid: Read,floor: f64 }

impl Tube<'_> {
    /// **The point `x`'s far stretches of the roll** (`certified`'s march): past the top of its own
    /// contact each way, to the roll's end — none each way where the own contact climbs to the end.
    /// The point read with its bounds, and the first step (the rounding's share of the roll). None
    /// where the neighbours hold it, where the motion gives no bound, or where a pose is not read.
    fn far(&self,x: V,own: f64,within: f64) -> Option<(Point<'_>,Vec<[f64;2]>,f64)> {
        let [a,b] = self.roll;
        // Removing spin of the circle changes the rates. Always bound the
        // same trajectory that we evaluate.
        let orbit = Orbit::new(self,x);
        let [speed,accel] = if let Some(o) = &orbit { o.rates() } else {
            let domain = crate::util::interval::Interval::new(a,b).ok()?;
            self.path.inverse_point_rates(x,domain).ok()?
        };
        if !(speed.is_finite() && accel.is_finite()) { return None }
        let p = Point {tube:self,x,orbit,speed,accel};
        // (the rounding's share of the roll, the first step; the whole roll the longest — the
        // bound alone keeps the march: no feature size enters)
        let most = b-a;
        let first = HALF_READ*(b-a);
        // (the pose's and the distance's few roundings of the point's place, read at the tool's size)
        let rounding = 16.*f64::EPSILON*(norm(x)+self.ring.size);
        // each way: the own contact marched to its top, or `None` where the neighbours hold it;
        // the top's instant and depth where it falls, none where it climbs to the roll's end
        let climb = |dir: f64| -> Option<Option<f64>> {
            let end = if dir > 0. { b } else { a };
            let (mut s,mut step) = (own,first);
            let mut clear = false;
            // (the greatest read so far)
            let mut top: Option<Read> = None;
            while (end-s)*dir > 0. {
                let next = if (end-s-dir*step)*dir <= 0. { end } else { s+dir*step };
                if next == s { return None }
                s = next;
                let r = p.read(s)?;
                if !clear && r.d.abs() > rounding {
                    if r.d < 0. { return None }
                    clear = true;
                }
                match top {
                    // (a fall within the rounding is no fall: about its own instant `d` is nought
                    // to it — `depth::cover`'s rule. The top is its greatest read: between the reads
                    // `d` keeps within `within` of it, so the search past it may begin there)
                    Some(t) if t.d > rounding && r.d < t.d-rounding => return Some(Some(t.t)),
                    Some(t) if r.d <= t.d => {}
                    _ => top = Some(r),
                }
                // A step can straddle the crest and still finish higher than
                // it started, especially when clipped to the last pose. Once
                // clear, a negative outgoing rate witnesses the far side.
                if r.d > rounding && dir*r.rate < 0. { return Some(Some(s)) }
                let level = top.map_or(r.d,|t| t.d)-within;
                step = if clear { p.step(&r,dir,level,most) } else { (1.25*step).min(p.step(&r,dir,level,most)) };
            }
            Some(None)
        };
        let lower = climb(-1.)?;
        let upper = climb(1.)?;
        let stretches: Vec<[f64;2]> = [lower.map(|t| [a,t]),upper.map(|t| [t,b])].into_iter().flatten().collect();
        Some((p,stretches,first))
    }

    /// **How the point `x`, its own instant `own`, stands under the sweep** (`Reading`), its depth
    /// read to `within` (the module's march and search). None where the motion gives no bound on
    /// the point's speed or acceleration, or where a pose is not read.
    pub(super) fn certified(&self,x: V,own: f64,within: f64) -> Option<Reading> {
        let (p,stretches,first) = self.far(x,own,within)?;
        // past each top, the least of `d` best-first
        if stretches.is_empty() { return Some(Reading::Alone) }
        let mut best: Option<(Read,f64)> = None;
        let mut spans: Vec<Span> = Vec::new();
        let note = |r: Read,w: f64,best: &mut Option<(Read,f64)>| if best.is_none_or(|(q,_)| r.d < q.d) { *best = Some((r,w)) };
        for &[lo,hi] in &stretches {
            for t in [lo,hi] { note(p.read(t)?,0.,&mut best) }
            if hi > lo {
                let mid = p.read(0.5*(lo+hi))?;
                note(mid,0.5*(hi-lo),&mut best);
                spans.push(Span {lo,hi,mid,floor:p.floor(&mid,0.5*(hi-lo))});
            }
        }
        loop {
            let level = best.map_or(f64::INFINITY,|(q,_)| q.d)-within;
            let Some(k) = (0..spans.len()).filter(|&k| spans[k].floor < level).min_by(|&i,&j| spans[i].floor.total_cmp(&spans[j].floor)) else { break };
            let Span {lo,hi,mid,..} = spans.swap_remove(k);
            // (a stretch the rounding of the roll wide is read whole by its middle)
            if hi-lo <= first { continue }
            for (l,h) in [(lo,mid.t),(mid.t,hi)] {
                let r = p.read(0.5*(l+h))?;
                note(r,0.5*(h-l),&mut best);
                spans.push(Span {lo:l,hi:h,mid:r,floor:p.floor(&r,0.5*(h-l))});
            }
        }
        let (r,w) = best?;
        // settled about the least read, within the stretch it was read the middle of
        let s = *stretches.iter().find(|s| r.t >= s[0] && r.t <= s[1])?;
        let t = p.settle(r,w,s,first)?.t;
        let pose = self.path.pose(t).ok()?;
        let point = pose.inverse().point(x);
        let (depth,_) = self.depth_at(x,t)?;
        Some(Reading::Far(Cover {depth,at:t,point,piece:0}))
    }

    /// Lower support over a chart cell and each of the centre's far intervals.
    /// At the read, add the chart displacement Δ to the tangent step s v.
    /// The linear spatial term costs λ. The lateral length is bounded by
    /// |s| |v_xy| + reach. Transporting Δ to the true instant costs at most
    /// Ω |s| reach in addition to the centre's acceleration remainder.
    pub(super) fn far_floor(&self,pm: &super::Point,own: f64,within: f64,over: &super::Over) -> Option<f64> {
        let (p,stretches,first) = self.far(pm.x,own,within)?;
        let spin = self.rates?.spin;
        let reach = over.reach;
        let span = |lo: f64,hi: f64| -> Option<(Span,bool)> {
            let mid = p.read(0.5*(lo+hi))?;
            let w = 0.5*(hi-lo);
            let centre = p.floor(&mid,w);
            let mut floor = centre-reach;
            let mut split = hi-lo > first;
            // Skip the normal evaluation if Lipschitz suffices or if the
            // centre alone still needs a narrower interval.
            if floor < 0. && (mid.d <= reach || centre > 0.) {
                let (_,n) = self.depth_at(pm.x,mid.t)?;
                let linear = over.lambda(n,pm.n,self.r);
                let lateral = reach+w*mid.xy2.sqrt();
                let cost = linear+w*(mid.rate.abs()+spin*reach+0.5*p.accel*w)
                    +0.5*mid.radial*lateral*lateral;
                floor = floor.max(mid.d-cost);
                // Stop when even a zero-width time span at this read
                // cannot clear the cell. Return the whole interval's floor.
                split &= mid.d > (linear+0.5*mid.radial*reach*reach).min(reach);
            }
            Some((Span {lo,hi,mid,floor},split))
        };
        let mut spans = Vec::new();
        for [lo,hi] in stretches { spans.push(span(lo,hi)?) }
        loop {
            let k = (0..spans.len()).min_by(|&i,&j| spans[i].0.floor.total_cmp(&spans[j].0.floor))?;
            let (Span {lo,hi,mid,floor},split) = spans.swap_remove(k);
            if floor >= 0. || !split { return Some(floor) }
            spans.push(span(lo,mid.t)?);
            spans.push(span(mid.t,hi)?);
        }
    }
}
