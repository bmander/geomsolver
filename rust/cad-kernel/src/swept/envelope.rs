//! The regular contact envelope of a smooth surface in rigid motion.
//!
//! For F(u,v,t) = M(t) S(u,v), the critical set is g = det(dF) = 0.
//! On a box with g_k strictly of one sign it is a graph over the other
//! two coordinates, trimmed by the signs of g on opposite sides of the box.
//! Its image need not be regular, nor exposed on a solid's boundary.
//! See lean/Envelope.lean for the graph and fold identities.
use crate::{KernelError,Kind,Motion,Screw,Surface,Trajectory,Twist,V};
use crate::jets::{self,Coef,S,S3};
use crate::util::model::Model;
use crate::util::interval::Iv;
use crate::util::space::{add,cross,dot,norm,normalised,scale};
use crate::util::taylor::{cross_to,dot_to};
use std::sync::Arc;

mod native;
pub(super) mod topology;
pub(super) mod fibre;
pub(super) mod polyhedron;
mod trim;
pub mod unfolded;
pub use trim::{GlobalTrim,TrimCell,Visibility};
type Span = [f64;2];
type Cell = [Span;3];

/// Candidate contact charts. Shared box sides are included in both
/// charts. End poses, swept edges and visibility are separate operations.
#[derive(Clone,Debug)]
pub struct SurfaceSweep {
    /// Local graphs of the contact equation, in deterministic box order.
    pub sheets: Vec<ContactSheet>,
    /// Closed (u,v,time) boxes still requiring work. An empty list means
    /// that the charts cover all contact in the requested domain.
    pub unresolved: Vec<[[f64;2];3]>,
}

/// A branch with at most one contact per pair of free parameters.
/// Its domain is the part of the rectangle where the root is bracketed.
#[derive(Clone,Debug,PartialEq)]
pub struct ContactSheet {
    law: Arc<Law>,
    cell: Cell,
    pivot: usize,
}

/// A point on the envelope and its exact first-order construction,
/// evaluated to floating-point accuracy.
#[derive(Clone,Copy,Debug)]
pub struct EnvelopePoint {
    /// Source (u,v) and time of contact.
    pub uvt: [f64;3],
    /// Position in the moving image.
    pub point: V,
    /// Tangents in the two free coordinates, in chart order.
    pub derivatives: [V;2],
    /// Transported unit source normal. Remains defined at a sheet fold.
    pub normal: V,
    /// Signed area relative to the source. Zero indicates loss of rank.
    pub area_ratio: f64,
    /// Second derivative of the signed normal gap from this fixed
    /// spatial point to the moving source, measured along the source
    /// normal. Negate for a reversed face. A strictly negative outward
    /// value at an interior face contact means local burial. A positive
    /// value cannot exclude burial by a distant pose.
    pub gap_acceleration: f64,
}

#[derive(Debug,PartialEq)]
struct Law { surface: Surface,source: Screw,observer: Option<Screw> }

fn valid([lo,hi]: Span) -> bool { lo < hi && (hi-lo).is_finite() }
fn middle([lo,hi]: Span) -> f64 { lo+0.5*(hi-lo) }

fn checked(path: &Trajectory) -> Result<Screw,KernelError> {
    let s = path.screw().ok_or_else(|| KernelError::refused("a contact chart needs a constant screw or a pair of them"))?;
    if !(s.origin.iter().chain(&s.axis).all(|x| x.is_finite()) && s.ratio.is_finite() &&
        s.advance.is_finite() && (norm(s.axis)-1.).abs() < 1e-12) {
        return Err(KernelError::failed("a contact chart needs a finite screw with a unit axis"))
    }
    Ok(s)
}

/// Construct the interior contact of a surface over a rectangle in (u,v)
/// and a time interval. Supports a constant screw, including slides and
/// turns, or one screw seen from another. Requires a smooth source patch
/// with analytic derivatives. Split at knots and other breaks first.
///
/// The work limit counts boxes, including rejected boxes. Check
/// [SurfaceSweep::unresolved] before relying on complete coverage.
/// The resulting sheets include folds and hidden contact.
pub fn sweep_surface(surface: &Surface,path: &Trajectory,domain: [[f64;2];2],roll: [f64;2],max_cells: usize)
    -> Result<SurfaceSweep,KernelError> {
    if !domain.iter().copied().all(valid) || !valid([roll[0].min(roll[1]),roll[0].max(roll[1])]) || max_cells == 0 {
        return Err(KernelError::failed("a contact chart needs finite, nonempty spans and a positive box budget"))
    }
    for (k,&span) in domain.iter().enumerate() {
        if !surface.breaks(k,span).is_empty() { return Err(KernelError::refused("split the source at its parameter breaks")) }
    }
    let (source,observer) = match path {
        Trajectory::Relative {source,observer} => (checked(source)?,Some(checked(observer)?)),
        _ => (checked(path)?,None),
    };
    let law = Arc::new(Law {surface:surface.clone(),source,observer});
    let cell = [domain[0],domain[1],[roll[0].min(roll[1]),roll[0].max(roll[1])]];
    let mut out = SurfaceSweep {sheets:Vec::new(),unresolved:Vec::new()};
    let spans = cell.map(|[a,b]| b-a);
    let mut queue = std::collections::VecDeque::from([cell]);
    for _ in 0..max_cells {
        let Some(cell) = queue.pop_front() else { break };
        let (g,n) = field(surface,path,variables(cell)).ok_or_else(||
            KernelError::refused("the source has no analytic derivatives on the requested domain"))?;
        if !g.value().range().has_zero() { continue }
        let dg = [0,1,2].map(|k| g.d(k).range());
        let width = |k: usize| cell[k][1]-cell[k][0];
        // Prefer the best conditioned inverse in unit-box coordinates.
        let score = |k: usize| dg[k].lo().abs().min(dg[k].hi().abs())*width(k);
        if n.iter().any(|x| !x.value().range().has_zero()) {
            if let Some(pivot) = (0..3).filter(|&k| !dg[k].has_zero())
                .max_by(|&i,&j| score(i).total_cmp(&score(j))) {
                out.sheets.push(ContactSheet {law:law.clone(),cell,pivot});
                continue
            }
        }
        // Bisect the largest relative span. Fair subdivision also shrinks
        // the normal enclosure near a source pole.
        let relative = |k: usize| width(k)/spans[k];
        let k = (0..3).max_by(|&i,&j| relative(i).total_cmp(&relative(j))).unwrap();
        let m = middle(cell[k]);
        if !(cell[k][0] < m && m < cell[k][1]) { out.unresolved.push(cell); continue }
        let (mut left,mut right) = (cell,cell);
        left[k][1] = m;
        right[k][0] = m;
        queue.extend([left,right]);
    }
    out.unresolved.extend(queue);
    Ok(out)
}

fn variables(cell: Cell) -> [Model;3] {
    std::array::from_fn(|k| {
        let m = middle(cell[k]);
        Model::var(k,m,(m-cell[k][0]).max(cell[k][1]-m))
    })
}

// The same determinant in the tool frame. Differentiating the series
// gives all three g derivatives, including the rate of the body twist.
fn field<C: Coef>(surface: &Surface,path: &Trajectory,[u,v,t]: [C;3]) -> Option<(S<C>,S3<C>)> {
    let x = jets::surface(surface,S::var(0,u),S::var(1,v))?;
    let (w,b) = jets::twist(path,t,2)?;
    let (g,n,_) = contact(x,w,b,1);
    Some((g,n))
}

fn contact<C: Coef>(x: S3<C>,w: S3<C>,b: S3<C>,order: u8) -> (S<C>,S3<C>,S3<C>) {
    let n = cross_to(x.map(|p| p.partial(0)),x.map(|p| p.partial(1)),order);
    let turn = cross_to(w,x,order);
    let velocity = std::array::from_fn(|i| b[i]+turn[i]);
    (dot_to(n,velocity,order),n,velocity)
}

// One determinant and one fold field for the strip solver and the three
// graph charts. g to second order gives H and its gradient to first order.
// In the notation of Envelope.fold, H = A g_u + B g_v − D g_t.
pub(super) fn contact_fold<C: Coef>(x: S3<C>,w: S3<C>,b: S3<C>) -> (S<C>,S<C>,S3<C>) {
    let (g,n,vel) = contact(x,w,b,2);
    let (u,v) = (x.map(|p| p.partial(0)),x.map(|p| p.partial(1)));
    let m = |p: S<C>,q: S<C>| p.times_to(q,1);
    let (uu,uv,vv) = (dot_to(u,u,1),dot_to(u,v,1),dot_to(v,v,1));
    let (p,q) = (dot_to(u,vel,1),dot_to(v,vel,1));
    let d = m(uu,vv)-m(uv,uv);
    let (a,b) = (m(vv,p)-m(uv,q),m(uu,q)-m(uv,p));
    let h = m(a,g.partial(0))+m(b,g.partial(1))-m(d,g.partial(2));
    (g,h,n)
}

impl Law {
    fn path(&self) -> Trajectory {
        let source = Trajectory::Twist(self.source);
        match self.observer {
            Some(o) => Trajectory::Relative {source:Box::new(source),observer:Box::new(Trajectory::Twist(o))},
            None => source,
        }
    }

    fn motion(&self,t: f64) -> Option<Motion> {
        let m = self.source.at(t).ok()?;
        Some(match self.observer { Some(o) => m.then(o.at(t).ok()?.inverse()),None => m })
    }

    // A turn seen from a turn gives a sinusoid. A slide seen from a
    // turn gives a line. Monotonicity identifies the branch locally,
    // even when the global trigonometric phase crosses its seam.
    fn time(&self,path: &Trajectory,uv: Span,roll: Span) -> Option<f64> {
        use super::generating::Form;
        let form = Form::of(path).ok()?;
        let (position,du,dv) = self.surface.d1(uv);
        let law = form.normal_velocity(crate::contact::SurfacePoint {position,du,dv}).ok()?;
        let size = law.variation().into_iter().map(f64::abs).sum::<f64>();
        let roots = law.roots(roll,128.*f64::EPSILON*size,2).ok()?;
        let [root] = roots.as_slice() else { return None };
        Some(root.time)
    }

    fn value(&self,[u,v,t]: V) -> Option<f64> {
        let (x,a,b) = self.surface.d1([u,v]);
        let velocity = Twist::body(self.motion(t)?).velocity(x);
        let g = dot(cross(a,b),velocity);
        g.is_finite().then_some(g)
    }
}

fn unread() -> KernelError { KernelError::new(Kind::Unproved,"the contact root could not be resolved") }

impl ContactSheet {
    /// The closed parameter box in (u,v,time).
    pub fn cell(&self) -> [[f64;2];3] { self.cell }

    /// Indices in (u,v,time) of the two free parameters. Their order
    /// followed by the solved coordinate is a cyclic permutation.
    pub fn parameters(&self) -> [usize;2] { [(self.pivot+1)%3,(self.pivot+2)%3] }

    /// Rectangle containing the domain. The two endpoint signs of
    /// the contact field trim it further.
    pub fn domain(&self) -> [[f64;2];2] { self.parameters().map(|k| self.cell[k]) }

    // H, the contact equation and the normal on a sub-box.
    fn fold_field(&self,path: &Trajectory,cell: Cell) -> Option<(S<Model>,S<Model>,S3<Model>)> {
        let [u,v,t] = variables(cell);
        let x = jets::surface(&self.law.surface,S::var(0,u),S::var(1,v))?;
        let (w,b) = jets::twist(path,t,2)?;
        Some(contact_fold(x,w,b))
    }

    /// True only if all contacts on the chart have strictly negative
    /// outward gap acceleration. This proves local burial for points
    /// strictly inside the source face. Check the face trim separately.
    /// False is inconclusive, including at folds.
    pub fn locally_buried(&self,reversed: bool) -> bool {
        let path = self.law.path();
        // Two bisections per coordinate at most. An empty child has
        // no contact to classify. One unresolved child prevents a proof.
        let mut stack = vec![(self.cell,0)];
        let mut negative = false;
        while let Some((cell,depth)) = stack.pop() {
            let Some((g,h,_)) = self.fold_field(&path,cell) else { return false };
            if !g.value().range().has_zero() { continue }
            let gap = h.value().range();
            let outward = if reversed { -gap } else { gap };
            if outward.hi() < 0. {
                negative = true;
                continue
            }
            if depth == 6 || !gap.has_zero() { return false }
            let k = (self.pivot+depth)%3;
            let m = middle(cell[k]);
            if !(cell[k][0] < m && m < cell[k][1]) { return false }
            let (mut left,mut right) = (cell,cell);
            left[k][1] = m;
            right[k][0] = m;
            stack.extend([(right,depth+1),(left,depth+1)]);
        }
        negative
    }

    /// Enclose the signed area ratio over this chart. An interval
    /// excluding zero rules out a fold throughout the chart. Containing
    /// zero is inconclusive, as is None (an unbounded calculation).
    pub fn area_range(&self) -> Option<[f64;2]> {
        let (g,h,n) = self.fold_field(&self.law.path(),self.cell)?;
        let d = n.into_iter().fold(Iv::point(0.),|sum,p| sum+p.value().range().square());
        (-h.value().range()/(d*g.d(self.pivot).range())).bounds()
    }

    /// Evaluate the analytic graph, returning None outside its trim.
    /// The root solve determines a coordinate of the original motion.
    /// No interpolation of the positions, normals or trajectory is used.
    pub fn at(&self,uv: [f64;2]) -> Result<Option<EnvelopePoint>,KernelError> {
        if !uv.iter().all(|x| x.is_finite()) { return Err(KernelError::failed("nonfinite chart parameter")) }
        if self.domain().iter().zip(uv).any(|(&[a,b],x)| x < a || x > b) { return Ok(None) }
        let [i,j] = self.parameters();
        let k = self.pivot;
        let mut q = [0.;3];
        q[i] = uv[0];
        q[j] = uv[1];
        let eval = |z| { let mut p = q; p[k] = z; self.law.value(p) };
        let [a,b] = self.cell[k];
        let (fa,fb) = (eval(a).ok_or_else(unread)?,eval(b).ok_or_else(unread)?);
        let path = self.law.path();
        let closed = || match k {
            2 => self.law.time(&path,uv,[a,b]),
            1 => {
                // Only accept a unique, transverse root in this chart.
                // Keep the bracket for singular or ill-conditioned readings.
                let w = Twist::body(self.law.motion(q[2])?);
                let crate::sweeps::RulingContacts::One(v) =
                    self.law.surface.ruling_contacts(q[0],[a,b],&w)? else { return None };
                (eval(v)?.abs() <= 1e-13*fa.abs().max(fb.abs())).then_some(v)
            },
            _ => None,
        };
        q[k] = if fa == 0. { a } else if fb == 0. { b }
            else if (fa > 0.) == (fb > 0.) { return Ok(None) }
            else { closed().unwrap_or_else(|| crate::util::roots::bracketed_root(eval,a,fa,b,fb,0.)) };
        let (g,_) = field(&self.law.surface,&path,q).ok_or_else(unread)?;
        let (p,x,y) = self.law.surface.d1([q[0],q[1]]);
        let m = self.law.motion(q[2]).ok_or_else(unread)?;
        let cols = [m.vector(x),m.vector(y),m.velocity(p)];
        let n = cross(cols[0],cols[1]);
        let normal = normalised(n).ok_or_else(unread)?;
        let point = m.point(p);
        let residual = dot(normal,cols[2]).abs();
        if !(residual <= 1e-10*(1.+norm(cols[2]))) || g.d(k) == 0. { return Err(unread()) }
        let derivatives = [i,j].map(|r| add(cols[r],scale(cols[k],-g.d(r)/g.d(k))));
        let area_ratio = dot(normal,cross(derivatives[0],derivatives[1]))/norm(n);
        // At contact W = a X + b Y. The inverse image of a fixed
        // point moves with parameters (−a,−b). Differentiating the
        // gap twice gives (a g_u + b g_v − g_t)/|X × Y|. Use the
        // common numerator from Envelope.fold in any of the charts.
        let gap_acceleration = -area_ratio*g.d(k)/norm(n);
        if !gap_acceleration.is_finite() || !area_ratio.is_finite() || !point.iter().all(|x| x.is_finite()) { return Err(unread()) }
        Ok(Some(EnvelopePoint {uvt:q,point,derivatives,normal,area_ratio,gap_acceleration}))
    }
}
