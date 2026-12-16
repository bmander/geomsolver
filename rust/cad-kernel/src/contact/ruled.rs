//! Contact along a regular ruling. See lean/RuledContact.lean.
//! The unit normal would introduce a square root. Keep the oriented
//! area vector affine and solve in the unit interval of the segment.
use super::{Surface,Twist,V,add,cross,dot,scale,sub,length};

/// Zeros of normal velocity on a closed, regular ruling segment.
/// Isolated roots are source v parameters in increasing order.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum RulingContacts {
    Empty,
    One(f64),
    Double(f64),
    Two([f64;2]),
    Whole,
}

// No relative coefficient cutoff. A small quadratic term can split a
// tangent contact. Use the larger numerator and the product of roots.
fn roots([q,l,c]: [f64;3],[a,b]: [f64;2]) -> Option<RulingContacts> {
    use RulingContacts::*;
    if ![q,l,c].iter().all(|x| x.is_finite()) { return None }
    let inside = |s| (0.0..=1.0).contains(&s);
    let v = |s| if s == 1. { b } else { a+s*(b-a) };
    if q == 0. {
        if l == 0. { return Some(if c == 0. { Whole } else { Empty }) }
        let s = -c/l;
        return Some(if inside(s) { One(v(s)) } else { Empty })
    }
    // A common power of two keeps the discriminant away from overflow
    // without perturbing exact multiple roots.
    let largest = q.abs().max(l.abs()).max(c.abs());
    let unit = f64::from_bits(largest.to_bits() & (0x7ff << 52));
    if unit == 0. { return None }
    if [q,l,c].iter().any(|x| *x != 0. && (x/unit).abs() < f64::MIN_POSITIVE.sqrt()) {
        return None
    }
    let [q,l,c] = [q,l,c].map(|x| x/unit);
    let ac = 4.*q*c;
    let disc = l.mul_add(l,-ac) - (4.*q).mul_add(c,-ac);
    if disc < 0. { return Some(Empty) }
    if disc == 0. {
        let s = -l/(2.*q);
        return Some(if inside(s) { Double(v(s)) } else { Empty })
    }
    let k = -0.5*(l+disc.sqrt().copysign(l));
    let (x,y) = (k/q,c/k);
    Some(match (inside(x),inside(y)) {
        (false,false) => Empty,
        (true,false) => One(v(x)),
        (false,true) => One(v(y)),
        (true,true) => Two([v(x.min(y)),v(x.max(y))]),
    })
}

pub(crate) fn affine(n: V,p: V,d: V,w: Twist) -> [f64;2] {
    [dot(n,w.velocity(p)),dot(n,cross(w.omega,d))]
}

impl Surface {
    /// Contact under a body twist at fixed u, along an affine v span.
    /// Supports ruled surfaces and single spans of polynomial degree-one
    /// lofts. None means unsupported, singular or numerically unresolved.
    /// These are local candidates. A solid still needs clipping by its
    /// face trims, a fold test, and an exposure test against other times.
    pub fn ruling_contacts(&self,u: f64,span: [f64;2],twist: &Twist) -> Option<RulingContacts> {
        let [a,b] = span;
        if !u.is_finite() || !(a < b && (b-a).is_finite()) { return None }
        if let Surface::BSpline(_,net) = self {
            let [[u0,u1],[v0,v1]] = net.domain();
            if net.dv != 1 || net.weights.is_some() || !(u0..=u1).contains(&u)
                || a < v0 || b > v1 || !self.breaks(1,span).is_empty() { return None }
        } else if !self.ruled() { return None }
        let (p,du,dv) = self.d1([u,a]);
        // Work with the derivative at the middle for a degree-one net.
        // At its upper knot d1 may belong to the following span.
        let dv = if matches!(self,Surface::BSpline(..)) {
            self.d1([u,a+(b-a)*0.5]).2
        } else { dv };
        let d = scale(dv,b-a);
        let delta = sub(self.d1([u,b]).1,du);
        RulingContacts::segment(p,d,du,delta,span,twist)
    }
}

impl RulingContacts {
    /// For any S(u,s) = A(u) + s B(u), solve at the supplied u using
    /// the values of A,B and their first derivatives. Roots are in s.
    /// None indicates a singular ruling segment or unresolved arithmetic.
    pub fn solve(a: V,b: V,da: V,db: V,span: [f64;2],twist: &Twist) -> Option<Self> {
        let [lo,hi] = span;
        if !(lo < hi && (hi-lo).is_finite()) { return None }
        Self::segment(add(a,scale(b,lo)),scale(b,hi-lo),
            add(da,scale(db,lo)),scale(db,hi-lo),span,twist)
    }

    fn segment(p: V,d: V,du: V,delta: V,span: [f64;2],twist: &Twist) -> Option<Self> {
        let (n,m) = (cross(du,d),cross(delta,d));
        if !n.iter().chain(&m).all(|x| x.is_finite()) { return None }
        // Minimum of |n + s m|² on the segment. At an apex the
        // determinant vanishes for every motion, a spurious root.
        let mm = dot(m,m);
        let s = if mm == 0. { 0. } else { (-dot(n,m)/mm).clamp(0.,1.) };
        if !(length(add(n,scale(m,s))) > 1e-13*length(d)*length(du).max(length(add(du,delta)))) {
            return None
        }
        let [c,l] = affine(n,p,d,*twist);
        let [extra,q] = affine(m,p,d,*twist);
        roots([q,l+extra,c],span)
    }
}
