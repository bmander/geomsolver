//! Global visibility of the original contact graph. Keep the zero at
//! its own pose symbolic. Searching for a positive clearance there
//! would never terminate, even on a perfectly exposed sheet.
use super::{middle,valid,ContactSheet,EnvelopePoint,Law,Span};
use crate::{Curve,Frame,KernelError,Rigid,Surface,V};
use crate::topo::{Brep,EdgeCurve};
use crate::swept::member::band::Band;
use crate::util::interval::{Interval,Iv,Num};
use crate::util::space::{add,cross,dot,norm,scale,sub};

/// Strict decisions on the valid source contacts in a parameter region.
/// Shared contact, a fold, or exhaustion of the search can leave a region
/// unresolved. A caller must retain it for further work.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Visibility {
    /// Each contact touches only at its own time, with positive normal
    /// gap acceleration there. No other pose contains it.
    Exposed,
    /// One pose strictly contains every contact in this region.
    Buried {
        /// Witness in the requested roll.
        at: f64,
    },
    /// Neither decision has been established.
    Unresolved,
}

/// A closed rectangle in the sheet's two parameters. The decision
/// applies only where the graph exists and lies on the source face.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct TrimCell {
    /// Subdomain of the original sheet, possibly a line segment.
    pub domain: [[f64;2];2],
    /// Global visibility throughout this subdomain.
    pub visibility: Visibility,
}

enum Constraints { Band(Band),Planes(Vec<(V,V)>) }

/// Trim contact sheets of one closed solid over the entire roll, in
/// tool units. The motion comes from the sheet. Supported solids are
/// clipped helical bands and convex polyhedra with straight edges.
pub struct GlobalTrim<'a> {
    tool: &'a Brep,
    roll: Span,
    constraints: Constraints,
    margin: f64,
}

impl<'a> GlobalTrim<'a> {
    /// Recognise the tool once. No mesh or time samples are required.
    pub fn new(tool: &'a Brep,roll: [f64;2]) -> Result<Self,KernelError> {
        if !roll.iter().all(|x| x.is_finite()) || !valid([roll[0].min(roll[1]),roll[0].max(roll[1])]) {
            return Err(KernelError::failed("global trimming needs a finite nonempty roll"))
        }
        let roll = [roll[0].min(roll[1]),roll[0].max(roll[1])];
        let margin = 1e-12*tool.size();
        let constraints = if let Some(b) = Band::of(tool) { Constraints::Band(b) } else {
            let unsupported = || KernelError::refused("global trimming needs a helical band or a convex polyhedron");
            if !tool.closed() || tool.shells().len() != 1 || tool.vertices().is_empty() ||
                !tool.edges().iter().all(|e| matches!(e.curve,EdgeCurve::Curve(Curve::Line {..}))) {
                return Err(unsupported())
            }
            // A linear form takes its maximum on a polygon at a vertex.
            // Every outward plane must support the entire closed shell.
            let mut planes = Vec::new();
            for face in tool.faces() {
                let Surface::Plane(f) = face.surface else { return Err(unsupported()) };
                let n = if face.reversed { scale(f.z,-1.) } else { f.z };
                if tool.vertices().iter().any(|v| dot(n,sub(v.p,f.o)) > margin) { return Err(unsupported()) }
                planes.push((f.o,n));
            }
            Constraints::Planes(planes)
        };
        Ok(Self {tool,roll,constraints,margin})
    }

    fn check(&self,face: usize,sheet: &ContactSheet) -> Result<(),KernelError> {
        let [a,b] = sheet.cell()[2];
        if a < self.roll[0] || b > self.roll[1] ||
            !self.tool.faces().get(face).is_some_and(|f| f.surface == sheet.law.surface) {
            return Err(KernelError::failed("contact sheet does not belong to this face and roll"))
        }
        Ok(())
    }

    /// Evaluate the graph and trim at its actual contact, without a
    /// probe displacement. None means the graph has no root here.
    /// As with [ContactSheet::at], intersect with the source face loops
    /// separately. A decision concerns only points on that face.
    pub fn at(&self,face: usize,sheet: &ContactSheet,uv: [f64;2])
        -> Result<Option<(EnvelopePoint,Visibility)>,KernelError> {
        self.check(face,sheet)?;
        let Some(q) = sheet.at(uv)? else { return Ok(None) };
        let side = self.read(face,&sheet.law,q.point,0.,[q.uvt[2];2]);
        Ok(Some((q,side)))
    }

    /// Split unresolved rectangles longest relative side first, up to
    /// max_cells leaves. Fix either parameter to isolate trim intervals
    /// along a line. The returned cells cover the input, including any
    /// unprocessed regions. No decision is extrapolated from samples.
    pub fn partition(&self,face: usize,sheet: &ContactSheet,domain: [[f64;2];2],max_cells: usize)
        -> Result<Vec<TrimCell>,KernelError> {
        self.check(face,sheet)?;
        if max_cells == 0 || !domain.iter().zip(sheet.domain()).all(|(&[l,h],[a,b])| a <= l && l <= h && h <= b) {
            return Err(KernelError::failed("invalid trim rectangle or cell limit"))
        }
        let mut queue = std::collections::VecDeque::from([domain]);
        let mut cells = Vec::new();
        while let Some(rect) = queue.pop_front() {
            let side = sheet.enclosed(rect,Rigid::identity()).map_or(Visibility::Unresolved,|(p,own)| {
                let x = p.at.map(Iv::mid);
                let radius = norm([0,1,2].map(|i| (p.at[i]-Iv::point(x[i])).mag()));
                self.read(face,&sheet.law,x,radius,own)
            });
            if side == Visibility::Unresolved && cells.len()+queue.len()+1 < max_cells {
                let fraction = |k: usize| {
                    let [a,b] = domain[k];
                    if a == b { 0. } else { (rect[k][1]-rect[k][0])/(b-a) }
                };
                let k = usize::from(fraction(1) > fraction(0));
                let m = middle(rect[k]);
                if rect[k][0] < m && m < rect[k][1] {
                    let (mut left,mut right) = (rect,rect);
                    left[k][1] = m;
                    right[k][0] = m;
                    queue.extend([left,right]);
                    continue
                }
            }
            cells.push(TrimCell {domain:rect,visibility:side});
        }
        Ok(cells)
    }

    fn read(&self,face: usize,law: &Law,x: V,radius: f64,own: Span) -> Visibility {
        let (frame,wall,limit) = match &self.constraints {
            Constraints::Band(b) => b.carrier(face),
            Constraints::Planes(p) => (Frame::about(p[face].0,p[face].1),[0.,1.,0.],f64::INFINITY),
        };
        // For coaxial tool spin, work in the observer's frame and
        // subtract the source angle only in the angular inequalities.
        let s = law.source;
        let strip = matches!(self.constraints,Constraints::Band(_)) &&
            s.is_turn() && s.axis == frame.z && s.origin == frame.o;
        let w = law.observer.map_or(0.,|o| o.ratio.abs())+if strip { 0. } else { s.ratio.abs() };
        let [a,b] = self.roll;
        let rates = if strip {
            let v = law.observer.map_or(0.,|o| norm(o.velocity(x)));
            [w*v,w*w*v]
        } else {
            let Ok(domain) = Interval::new(a,b) else { return Visibility::Unresolved };
            let [Some(i),Some(j),Some(k)] = x.map(|p| Iv::point(p).0) else { return Visibility::Unresolved };
            let Ok([_,acc,jerk,_]) = law.path().point_jet_bound_over([i,j,k],domain,false) else {
                return Visibility::Unresolved
            };
            [acc,jerk]
        };
        let eps = self.margin+128.*f64::EPSILON*(norm(x)+norm(frame.o)+norm(s.origin)+
            law.observer.map_or(0.,|o| norm(o.origin)));
        if ![rates[0],rates[1],w,radius,eps].iter().all(|x| x.is_finite()) { return Visibility::Unresolved }
        let search = Search {tool:self,law,x,radius,frame,wall,limit,strip,w,rates,eps};
        // Try a shrinking neighbourhood containing every own time.
        // Its complement is always searched, including both endpoints.
        let mut reach = b-a;
        for _ in 0..24 {
            let lo = a.max(own[0]-reach);
            let hi = b.min(own[1]+reach);
            if search.convex([lo,hi],hi-lo) {
                let result = search.outside([lo,hi],true);
                if result != Visibility::Unresolved { return result }
                // Near a fold the far search can run into the numerical
                // margin just outside the protected interval. Try to
                // enlarge it with tighter piecewise curvature bounds.
                for factor in [4.,2.] {
                    let l = a.max(own[0]-factor*reach);
                    let h = b.min(own[1]+factor*reach);
                    if search.curved_parts([l,h],h-l,3) {
                        return search.outside([l,h],true)
                    }
                }
                return result
            }
            if reach < own[1]-own[0] { break }
            reach *= 0.5;
        }
        // An unresolved neighbourhood can still have a strict witness.
        search.outside([middle(own);2],false)
    }
}

struct Search<'a> {
    tool: &'a GlobalTrim<'a>,law: &'a Law,x: V,radius: f64,
    frame: Frame,wall: V,limit: f64,strip: bool,w: f64,rates: Span,eps: f64,
}

impl Search<'_> {
    // Inverse motion q = S⁻¹ O x. With y = O x and source velocity
    // field W, q' = R_sᵀ(y' − W(y)). Differentiate once more.
    fn jet(&self,t: f64) -> Option<[V;3]> {
        let (y,v,a) = if let Some(o) = self.law.observer {
            let m = o.at(t).ok()?;
            let v = m.velocity(self.x);
            (m.point(self.x),v,scale(cross(o.axis,v),o.ratio))
        } else { (self.x,[0.;3],[0.;3]) };
        if self.strip { return Some([y,v,a]) }
        let s = self.law.source;
        let m = s.at(t).ok()?.inverse();
        let d = sub(v,s.velocity(y));
        let dd = sub(a,scale(cross(s.axis,add(v,d)),s.ratio));
        Some([m.point(y),m.vector(d),m.vector(dd)])
    }

    // Bound the second derivative on each child, using the full
    // time extent in the angular Taylor remainder on every child.
    fn curved_parts(&self,span: Span,extent: f64,depth: usize) -> bool {
        if self.convex(span,extent) { return true }
        let t = middle(span);
        depth > 0 && span[0] < t && t < span[1] &&
            self.curved_parts([span[0],t],extent,depth-1) && self.curved_parts([t,span[1]],extent,depth-1)
    }

    // Taylor at the contact time, where F = F' = 0 by construction.
    // F'' > 0 separates the active wall. On an angular wall we also
    // need F < |c| (2π − maximum width) to exclude the next lift.
    fn convex(&self,span: Span,extent: f64) -> bool {
        let t = middle(span);
        let Some([q,v,a]) = self.jet(t) else { return false };
        let h = (span[1]-t).max(t-span[0]);
        let [acc,jerk] = self.rates;
        // Spatial perturbations of a rigid inverse and its first two
        // derivatives are bounded by b, Ωb, Ω²b respectively.
        let pad = |p: V,e: f64| p.map(|x| Iv::point(x)+Iv::new(-e,e));
        let b = self.radius+self.eps;
        let [ax,ay,az] = pad(self.frame.dir_local(a),jerk*h+self.w*self.w*b+self.eps);
        let [ar,cz,ct] = self.wall;
        let mut second = az.times(cz);
        if ar != 0. || ct != 0. {
            let [x,y,_] = pad(self.frame.local(q),b+(norm(v)+0.5*acc*h)*h);
            let [dx,dy,_] = pad(self.frame.dir_local(v),acc*h+self.w*b+self.eps);
            let r2 = x.square()+y.square();
            if r2.lo() <= 0. { return false }
            let r = r2.sqrt();
            let dr = (x*dx+y*dy)/r;
            let dt = (x*dy-y*dx)/r2;
            let ddr = (x*ax+y*ay)/r+r*dt.square();
            let ddt = (x*ay-y*ax)/r2-(dr*dt).times(2.)/r;
            second = second+ddr.times(ar)+ddt.times(ct);
        }
        second.lo() > self.eps && 0.5*second.hi()*extent.powi(2) < self.limit
    }

    // Breadth first so a nearly grazing contact on one side cannot
    // exhaust the budget before the other side is considered.
    fn outside(&self,[lo,hi]: Span,protected: bool) -> Visibility {
        let [a,b] = self.tool.roll;
        let mut queue = std::collections::VecDeque::new();
        if a < lo { queue.push_back([a,lo]) }
        if hi < b { queue.push_back([hi,b]) }
        let mut clear = protected;
        for _ in 0..512 {
            let Some([l,h]) = queue.pop_front() else {
                return if clear { Visibility::Exposed } else { Visibility::Unresolved }
            };
            let t = middle([l,h]);
            match self.cell(t,(t-l).max(h-t)) {
                Visibility::Buried {at} => return Visibility::Buried {at},
                Visibility::Exposed => continue,
                Visibility::Unresolved if l < t && t < h => queue.extend([[l,t],[t,h]]),
                _ => clear = false,
            }
        }
        Visibility::Unresolved
    }

    fn cell(&self,t: f64,h: f64) -> Visibility {
        let Some([q,v,_]) = self.jet(t) else { return Visibility::Unresolved };
        let r = self.radius+self.eps;
        let acc = self.rates[0];
        let [upper,lower] = match &self.tool.constraints {
            Constraints::Band(band) => {
                let spin = if self.strip { self.law.source.ratio } else { 0. };
                band.bounds(q,v,acc,h,r,[spin*t,spin])
            }
            Constraints::Planes(planes) => {
                let mut upper = f64::NEG_INFINITY;
                let mut lower = upper;
                for &(o,n) in planes {
                    let d = dot(n,sub(q,o));
                    upper = upper.max(d+r);
                    lower = lower.max(d-r-h*(dot(n,v).abs()+0.5*acc*h));
                }
                [upper,lower]
            }
        };
        if upper.is_finite() && upper < -self.eps { return Visibility::Buried {at:t} }
        if lower.is_finite() && lower > self.eps { return Visibility::Exposed }
        Visibility::Unresolved
    }
}
