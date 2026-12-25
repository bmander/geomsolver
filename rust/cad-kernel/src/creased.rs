//! **Where a meeting turns a corner on a sheet's crease** (#1280): across a knot of a B-spline sheet
//! where its tangent plane jumps, the curve it meets another surface in is only continuous, a leg on
//! either side leaving the crease its own way. The point is where the crease's own curve meets the
//! other surface, found once from the two (`corners`) and not from a march run to it: a march, its
//! step projected from one side's tangent, lands past the crease on the other side's slope, so the
//! two legs of a vee ended a few tenths of a micrometre apart, each past the ridge, in no vertex, and
//! the face's cut through it did not close. `ssi::trace_landing` ends every march that arrives at
//! one there, and traces each leg none arrived along from it, as it does a touch's half-branches.
use crate::geom::{Curve,Surface,V};
use crate::nurbs::Net;
use crate::query::{curve_surface_within,Meets};
use crate::ssi::{Touch,SHALLOW,STEP_TURN};
use crate::tolerant::Tol;
use crate::util::part;
use crate::util::space::{add,cross,distance,dot,norm,normalised,scale};
use std::sync::Arc;

/// The least angle, in radians, two sides of a sheet's normal stand apart at a crease a meeting may
/// turn a corner on: a meeting turns by no more than the sheet's normal over the sine of the angle
/// the two surfaces meet at, at least `SHALLOW` where they are marched, and turns a corner where it
/// turns more than a march's step may (`STEP_TURN`, whose sine is under a tenth).
const BEND: f64 = 0.05*SHALLOW;

/// How far off a crease's knot a side's rates are read, as a part of the domain: past the knot's own
/// rounding, and nothing beside the span it stands in (`geom::creased_at`'s).
const OFF_KNOT: f64 = 1e-8;

/// One side of a surface at a point, of those its creases part it into there: its normal, and for
/// each crease the way into the side, as the parameter whose crease it is (0 or 1) and its sign.
struct Side { rates: [V;2],into: Vec<(usize,f64)>,normal: V }

/// The knots of a net along its `k`th parameter where its normal turns by more than `BEND` at some
/// point of the iso line there, read at five places of every span of the other parameter.
fn bends(n: &Net,k: usize) -> &[f64] {
    n.kept().bends[k].get(|| {
        let [lo,hi] = n.domain()[1-k];
        let mut along = vec![lo];
        along.extend(n.breaks(1-k,[lo,hi]));
        along.push(hi);
        let turns = |c: f64,x: f64| {
            let uv = if k == 0 { [c,x] } else { [x,c] };
            let [l,r] = [-1.,1.].map(|s| normalised({ let [u,v] = rates(n,uv,[(k,s)].iter()); cross(u,v) }));
            matches!((l,r),(Some(l),Some(r)) if norm(cross(l,r)) > BEND || dot(l,r) < 0.)
        };
        crate::geom::crease_knots(n,k).iter().copied()
            .filter(|&c| along.windows(2).any(|w| (0..=4).any(|i| turns(c,w[0]+(w[1]-w[0])*(0.02+0.24*i as f64))))).collect()
    })
}

/// The sheet's rates at `uv`, each parameter named read on the side of its crease its sign says
/// (`geom::creased_at`'s step off the knot).
fn rates<'a>(n: &Net,uv: [f64;2],sides: impl Iterator<Item=&'a (usize,f64)>) -> [V;2] {
    let d = n.domain();
    let mut w = uv;
    for &(k,s) in sides { w[k] += s*OFF_KNOT*(d[k][1]-d[k][0]) }
    let [_,u,v,..] = n.d2_continued(w[0],w[1]);
    [u,v]
}

/// The sides of `s` about its point `p`: one, whole, but where `p` stands on a crease or two.
fn sides(s: &Surface,p: V,tol: Tol) -> Option<Vec<Side>> {
    let Surface::BSpline(_,n) = s else {
        return Some(vec![Side {rates:[[0.;3];2],into:vec![],normal:normalised(s.gradient(p))?}])
    };
    let mut uv = s.inverse(p);
    let mut on = Vec::new();
    for k in 0..2 {
        let at = |c: f64| { let mut w = uv; w[k] = c; w };
        let near = bends(n,k).iter().copied().map(|c| (distance(s.point(at(c)),p),c)).min_by(|x,y| x.0.total_cmp(&y.0));
        if let Some((_,c)) = near.filter(|x| x.0 <= tol.on_curve()) { uv = at(c); on.push(k) }
    }
    let mut out: Vec<Vec<(usize,f64)>> = vec![vec![]];
    for k in on { out = out.into_iter().flat_map(|i| [-1.,1.].map(|s| { let mut i = i.clone(); i.push((k,s)); i })).collect() }
    out.into_iter().map(|into| {
        let rates = rates(n,uv,into.iter());
        Some(Side {normal:normalised(cross(rates[0],rates[1]))?,rates,into})
    }).collect()
}

impl Side {
    /// Whether the way `d`, in the side's tangent plane, leads into it; `None` along its edge, where
    /// neither side's plane says which it leads into.
    fn holds(&self,d: V) -> Option<bool> {
        let [u,v] = self.rates;
        let mut inside = true;
        for &(k,s) in &self.into {
            // `d`'s part along the `k`th rate, square to the other
            let (own,other) = if k == 0 { (u,v) } else { (v,u) };
            let across = normalised(cross(cross(other,own),other))?;
            let lean = s*dot(d,across);
            if lean.abs() <= SHALLOW { return None }
            inside &= lean > 0.;
        }
        Some(inside)
    }
}

/// The legs two surfaces' meeting leaves their common point `p` by, one of the two creased there:
/// along each side of the one and each of the other, the line their two tangent planes share, where
/// it leads into both. `None` where the two sides stand nearly parallel or a leg runs along a
/// crease: neither says how the meeting goes on.
fn legs(a: &Surface,b: &Surface,p: V,tol: Tol) -> Option<Vec<V>> {
    let (sa,sb) = (sides(a,p,tol)?,sides(b,p,tol)?);
    let mut legs: Vec<V> = Vec::new();
    for x in &sa { for y in &sb {
        let t = cross(x.normal,y.normal);
        if norm(t) <= SHALLOW { return None }
        let t = scale(t,1./norm(t));
        for d in [t,scale(t,-1.)] { if x.holds(d)? && y.holds(d)? { legs.push(d) } }
    } }
    Some(legs)
}

/// **The corners of two surfaces' meeting within the box `[lo, hi]`**: where a crease of either
/// crosses the other and the meeting's legs leave there turning more than a march's step may
/// (`STEP_TURN`), as touches whose branches the legs are — none where the two touch at the crease in
/// that point alone (a plane resting on the peak of two ridges). A crease lying along the other
/// surface, or one no reading of was proved, gives none.
pub(crate) fn corners(a: &Surface,b: &Surface,lo: V,hi: V,tol: Tol) -> Vec<Touch> {
    let mut out: Vec<Touch> = Vec::new();
    for (s,o) in [(a,b),(b,a)] {
        let Surface::BSpline(_,n) = s else { continue };
        for k in 0..2 { for &c in bends(n,k) {
            let [u,v] = n.domain();
            let line = if k == 0 { n.segment([c,u[1]],v).row(0) } else { n.segment(u,[c,v[1]]).column(0) };
            let t = line.domain();
            let line = Curve::BSpline(Arc::new(line));
            let Meets::At(roots) = curve_surface_within(&line,t,o,tol,(lo,hi),tol.pad()) else { continue };
            for (t,_) in roots {
                let p = line.point(t);
                if out.iter().any(|x| distance(x.at,p) <= tol.on_curve()) { continue }
                let Some(branches) = legs(a,b,p,tol) else { continue };
                if matches!(branches[..],[d,e] if dot(d,e) < -STEP_TURN) { continue }
                out.push(Touch {at:p,branches,radius:0.,bend:0.});
            }
        } }
    }
    out
}

/// Whether the seed `p`, within the tolerance of `a` and `b` both, is one of their corners and no
/// start of a curve: as near it as a point on both may stand off their meeting at the sine they meet
/// at there, or on a crease as near it as the crease itself keeps on the other surface, at the angle
/// it crosses it — a plane leaning 1/50 along a ridge holds the ridge fifty tolerances past the tip
/// of the vee it cuts, and a seed there was marched up the ridge as a third leg. The legs are traced
/// from the corner whether or not a seed beside it is one's.
pub(crate) fn is_corner(corners: &[Touch],a: &Surface,b: &Surface,p: V,sine: f64,tol: Tol) -> bool {
    let within = |reach: f64| corners.iter().any(|x| distance(x.at,p) <= reach);
    if corners.is_empty() || within(tol.on_meeting(sine)) { return !corners.is_empty() }
    [(a,b),(b,a)].into_iter().any(|(s,o)| {
        let Surface::BSpline(_,n) = s else { return false };
        let uv = s.inverse(p);
        (0..2).any(|k| bends(n,k).iter().any(|&c| {
            let mut w = uv;
            w[k] = c;
            if distance(s.point(w),p) > tol.on_curve() { return false }
            let [_,u,v,..] = n.d2_continued(w[0],w[1]);
            let (Some(along),Some(up)) = (normalised([v,u][k]),normalised(o.gradient(p))) else { return false };
            within(tol.on_meeting(dot(along,up).abs()))
        }))
    })
}

/// The corner a march's next step from `p` along `t`, `h` long, arrives at: the nearest within what
/// a step may land at, ahead and on the way the step goes — `project` onto both surfaces from as far
/// along it — or `p`'s own, once it has `left` its start.
pub(crate) fn ahead(corners: &[Touch],p: V,t: V,h: f64,left: bool,project: &dyn Fn(V) -> V,tol: Tol) -> Option<V> {
    corners.iter().filter(|x| !x.branches.is_empty()).map(|x| (distance(x.at,p),x.at)).filter(|&(d,x)| {
        if d <= tol.on_curve() { return left }
        let along = dot(crate::util::space::sub(x,p),t);
        d <= 1.5*h && along >= 0.9*d && distance(project(add(p,scale(t,along))),x) <= (0.1*d).max(tol.on_curve())
    }).min_by(|x,y| x.0.total_cmp(&y.0)).map(|x| x.1)
}

/// The first step a march leaves the corner `p` by, `h` or less: half the way to the next.
pub(crate) fn first_step(corners: &[Touch],p: V,h: f64,tol: Tol) -> f64 {
    corners.iter().map(|x| distance(x.at,p)).filter(|&d| d > tol.on_curve()).fold(h,|h,d| h.min(0.5*d)).max(part::NOUGHT)
}
