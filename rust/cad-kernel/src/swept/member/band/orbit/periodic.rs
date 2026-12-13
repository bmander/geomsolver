//! Membership on a complete periodic sweep. After one source turn
//! the same point returns at an observer angle shifted by one pitch.
use super::*;
use crate::swept::member::{Swept,Unsettled};

impl Swept<'_> {
    /// Eliminate time for point queries on a complete, integral gearing cycle.
    /// A missing reader means the sweep is unsupported. A missing answer
    /// means this particular point needs the general motion search.
    pub fn periodic_orbit(&self) -> Option<impl Fn(V) -> Option<bool>> {
        if self.tool.held.1 != 1. { return None }
        let s = BandSweep::recognise(self.tool.band.clone()?,self.path,self.roll,true).ok()?;
        Some(move |p| s.periodic_member(p))
    }

    // Recognise once per trim. Leave the final solid's independent
    // checks on the original full-roll membership search.
    pub(in crate::swept) fn orbit_reader(&self) -> impl Fn(V) -> Result<bool,Unsettled> + '_ {
        let orbit = self.periodic_orbit();
        move |p| {
            if let Some(inside) = orbit.as_ref().and_then(|read| read(p)) {
                if !crate::util::meter::charge(crate::util::meter::Stage::Membership,1,|| (p,"orbit".into())) {
                    return Err(Unsettled::Stopped)
                }
                return Ok(inside)
            }
            self.member(p)
        }
    }
}

impl BandSweep {
    /// Only an entire gearing cycle is invariant under moving the time
    /// seam. A quarter spin moves it off both the original and opposite
    /// meridians without changing the set of generator poses.
    pub(in crate::swept) fn rephased(tool: &Brep,path: &Trajectory,roll: Span) -> Option<Span> {
        let s = Self::recognise(Band::of(tool)?,path,roll,true).ok()?;
        Some(roll.map(|t| t+FRAC_PI_2/s.spin))
    }

    fn periodic_member(&self,p: V) -> Option<bool> {
        let [x,y,z] = self.frame.local(p);
        let cut = self.cut(x.dhypot(y),z).ok()?;
        if !cut.in_range() { return Some(false) }
        let phi = y.datan2(x);
        let pitch = TAU*self.ratio.abs();
        let eps = 1e-9;
        let mut answer = Some(false);
        for span @ [a,b] in cut.supports() {
            if b-a <= self.band.margin { return None }
            // At each Y the spin fills [time(3),time(2)] modulo a
            // source turn. Its image beta - ratio*time is connected
            // over this support. Its extrema occur at the ends or at
            // d(time)/d(beta) = 1/ratio. No search over turns.
            let (mut lo,mut hi) = (f64::INFINITY,f64::NEG_INFINITY);
            for wall in [2,3] {
                let flank = self.band.walls[wall];
                let mut cuts = vec![a,b];
                cut.critical_levels(span,flank,&[1./self.ratio],&mut cuts).ok()?;
                for u in cuts {
                    let theta = u.datan2(cut.x(u))-self.ratio*cut.time(u,flank);
                    if !theta.is_finite() { return None }
                    lo = lo.min(theta);
                    hi = hi.max(theta);
                }
            }
            // Nearest lift to the interval centre. Defer numerical
            // boundary cases to the full motion test.
            let at = phi+pitch*((0.5*(lo+hi)-phi)/pitch).round();
            let gap = (at-lo).min(hi-at);
            if gap > eps { return Some(true) }
            if gap >= -eps { answer = None }
        }
        answer
    }
}
