//! **What a field is over a whole segment**, in plain floating point: `along(a, b)`, a number the
//! field is nowhere below between `a` and `b` and one it is nowhere above. A sweep's search drops
//! a stretch of roll by it (`swept::RollSearch`): a point's path over the stretch is within the
//! square of the stretch of its chord, where the speed alone puts it within the stretch, so a
//! stretch beside a contact the tool slides along is dropped by its width squared. A half-plane, a
//! disk, and a loop's lines and arcs, drafted (`Sections::along`) or not, are read exactly; what has
//! no closed form over a segment (a conic's arc, a region, a built body) by its ends, one-Lipschitz
//! between them (`by_ends`), and `SpatialField::chorded` says whether any was.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::{BuiltField,ExtrudedField,Node,PlanarField,RegionField,RevolvedField};
use crate::solid::surface::Edge;
use std::f64::consts::{PI,TAU};

type P = [f64;2];
/// The least a field may be over a segment, and the most.
type Range = [f64;2];

fn dist<const N: usize>(a: [f64;N],b: [f64;N]) -> f64 { (0..N).map(|k| (a[k]-b[k])*(a[k]-b[k])).sum::<f64>().sqrt() }

/// A one-Lipschitz field over a segment `l` long, `fa` and `fb` at its ends.
fn by_ends(fa: f64,fb: f64,l: f64) -> Range { [0.5*(fa+fb-l),0.5*(fa+fb+l)] }
/// Of the lesser of two fields, of the greater, and of a field turned about.
fn lesser(a: Range,b: Range) -> Range { [a[0].min(b[0]),a[1].min(b[1])] }
fn greater(a: Range,b: Range) -> Range { [a[0].max(b[0]),a[1].max(b[1])] }
fn negated(a: Range) -> Range { [-a[1],-a[0]] }
/// Of a field that runs straight between its ends.
fn straight(fa: f64,fb: f64) -> Range { [fa.min(fb),fa.max(fb)] }

/// The point of the segment nearest `p`.
fn foot(p: P,a: P,b: P) -> P {
    let d = [b[0]-a[0],b[1]-a[1]];
    let l = d[0]*d[0]+d[1]*d[1];
    let t = if l > 0. { (((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/l).clamp(0.,1.) } else { 0. };
    [a[0]+t*d[0],a[1]+t*d[1]]
}

/// Whether two segments cross, each one's ends strictly on both sides of the other: where an end
/// lies on the other, its distance to it says so.
fn crossed(a: P,b: P,c: P,d: P) -> bool {
    let side = |p: P,q: P,x: P| (q[0]-p[0])*(x[1]-p[1])-(q[1]-p[1])*(x[0]-p[0]);
    side(a,b,c)*side(a,b,d) < 0. && side(c,d,a)*side(c,d,b) < 0.
}

/// The least distance from the segment `[a, b]` to a wall, and a bound on the greatest.
fn wall(e: &Edge,a: P,b: P) -> Range {
    let (da,db) = (e.distance(a),e.distance(b));
    match *e {
        // no wall: an axis line vanishes in a full turn
        Edge::Line {axis:true,..} => [f64::INFINITY;2],
        // a distance from a segment is convex, so most at an end
        Edge::Line {a:c,b:d,..} => {
            let near = if crossed(a,b,c,d) { 0. }
                else { da.min(db).min(dist(c,foot(c,a,b))).min(dist(d,foot(d,a,b))) };
            [near,da.max(db)]
        }
        Edge::Arc {center,radius,start,sweep,..} => {
            let within = |p: P| {
                let angle = (p[1]-center[1]).datan2(p[0]-center[0]);
                ((angle-start)*sweep.signum()).rem_euclid(TAU) <= sweep.abs()
            };
            let mut near = da.min(db);
            for q in [e.at(0.),e.at(1.)] { near = near.min(dist(q,foot(q,a,b))); }
            let f = foot(center,a,b);
            let clear = dist(f,center);
            if clear >= radius {
                // outside the circle its nearest point's foot is the centre's, where the arc has it
                if within(f) { near = near.min(clear-radius); }
            } else {
                // where the segment meets the circle
                let d = [b[0]-a[0],b[1]-a[1]];
                let r = [a[0]-center[0],a[1]-center[1]];
                let (qa,qb,qc) = (d[0]*d[0]+d[1]*d[1],r[0]*d[0]+r[1]*d[1],r[0]*r[0]+r[1]*r[1]-radius*radius);
                let disc = qb*qb-qa*qc;
                if qa > 0. && disc >= 0. {
                    for t in [(-qb-disc.sqrt())/qa,(-qb+disc.sqrt())/qa] {
                        if (0. ..=1.).contains(&t) && within([a[0]+t*d[0],a[1]+t*d[1]]) { near = 0.; }
                    }
                }
            }
            // a sector of half a turn or less holds the segment its ends are in
            let far = if sweep.abs() <= PI && within(a) && within(b) { da.max(db).max(radius-clear) }
                else { by_ends(da,db,dist(a,b))[1] };
            [near,far]
        }
        Edge::Conic {..} => { let [lo,hi] = by_ends(da,db,dist(a,b)); [lo.max(0.),hi] }
    }
}

impl super::profile::Profile {
    /// Clear of every wall the segment is on one side of the loop; else it is no deeper, and no
    /// farther out, than the wall it stays nearest.
    fn along(&self,a: P,b: P) -> Range {
        let (near,far) = self.over_walls(a,b,|e| wall(e,a,b));
        if near > 0. { if self.holds(a) { [-far,-near] } else { [near,far] } } else { [-far,far] }
    }
}

impl PlanarField {
    fn along(&self,a: P,b: P) -> Range { self.tilted(a,b,0.,0.) }
    /// The field with a number added that runs straight from `ta` at one end to `tb` at the other
    /// (a draft's): read as one, each alone at its least being less than the two together ever are.
    fn tilted(&self,a: P,b: P,ta: f64,tb: f64) -> Range {
        match &self.node {
            Node::HalfPlane {..} => straight(self.value(a)+ta,self.value(b)+tb),
            Node::Disk {plain:[x,y,r],..} => {
                let (fa,fb,l) = (self.value(a)+ta,self.value(b)+tb,dist(a,b));
                let ends = fa.min(fb);
                let k = if l > 0. { (tb-ta)/l } else { 0. };
                // no longer than a point, or tilted steeper than a distance changes: least at an end
                if !(l > 0.) || k.abs() >= 1. { return [ends,fa.max(fb)]; }
                // √(h² + s²) + k s along the segment's line, `s` from the centre's foot on it: convex
                let d = [(b[0]-a[0])/l,(b[1]-a[1])/l];
                let from = (a[0]-x)*d[0]+(a[1]-y)*d[1];
                let h = ((a[0]-x)*d[1]-(a[1]-y)*d[0]).abs();
                let s = (-h*k/(1.-k*k).sqrt()).clamp(from,from+l);
                [((h*h+s*s).sqrt()-r+ta+k*(s-from)).min(ends),fa.max(fb)]
            }
            Node::Union(f,g) => lesser(f.tilted(a,b,ta,tb),g.tilted(a,b,ta,tb)),
            Node::Intersection(f,g) => greater(f.tilted(a,b,ta,tb),g.tilted(a,b,ta,tb)),
            Node::Difference(f,g) => greater(f.tilted(a,b,ta,tb),negated(g.tilted(a,b,-ta,-tb))),
            Node::Profile(p) => { let [lo,hi] = p.along(a,b); [lo+ta.min(tb),hi+ta.max(tb)] }
        }
    }
    /// Whether a number added along a segment is read with the field and not apart from it: a
    /// loop read by its walls' distances is not.
    fn tilts(&self) -> bool {
        match &self.node {
            Node::HalfPlane {..} | Node::Disk {..} => true,
            Node::Union(f,g) | Node::Intersection(f,g) | Node::Difference(f,g) => f.tilts() && g.tilts(),
            Node::Profile(_) => false,
        }
    }
    fn chorded(&self) -> bool {
        match &self.node {
            Node::HalfPlane {..} | Node::Disk {..} => true,
            Node::Union(f,g) | Node::Intersection(f,g) | Node::Difference(f,g) => f.chorded() && g.chorded(),
            Node::Profile(p) => p.straight_or_round(),
        }
    }
}

impl RevolvedField {
    /// The segment's meridian is a branch of a hyperbola, its radius convex along it: within the
    /// sag of the chord of its ends' meridians, on the axis's side.
    pub(super) fn along(&self,a: [f64;3],b: [f64;3]) -> Range {
        let (ma,mb) = (self.meridian(a),self.meridian(b));
        let [lo,hi] = self.profile.along(ma,mb);
        if !self.profile.uses[0] { return [lo,hi]; }
        let [origin,axis] = self.plain;
        let radial = |p: [f64;3]| {
            let q = crate::space::sub(p,origin);
            crate::space::sub(q,crate::space::scale(axis,crate::space::dot(q,axis)))
        };
        let (qa,qb) = (radial(a),radial(b));
        let w = crate::space::sub(qb,qa);
        let (ww,qw) = (crate::space::dot(w,w),crate::space::dot(qa,w));
        let t = if ww > 0. { (-qw/ww).clamp(0.,1.) } else { 0. };
        let least = crate::space::norm(crate::space::add(qa,crate::space::scale(w,t)));
        // r″ = (|q|²|w|² − (q·w)²)/r³ along the segment, the numerator the same at every point; and
        // its rounding with it, or a segment through the axis, folded there, reads as straight
        let square = crate::space::dot(qa,qa)*ww;
        let bend = ((square-qw*qw).max(0.)+1e-14*square)/(8.*least*least*least);
        let sag = (ma[0].max(mb[0])-least).max(0.);
        let sag = if bend < sag { bend } else { sag };
        [lo-sag,hi+sag]
    }
    pub(super) fn chorded(&self) -> bool { self.profile.chorded() }
}

impl ExtrudedField {
    pub(super) fn along(&self,a: [f64;3],b: [f64;3]) -> Range {
        let (ca,cb) = (self.frame_of(a),self.frame_of(b));
        let (pa,pb,wa,wb) = ([ca[0],ca[1]],[cb[0],cb[1]],ca[2],cb[2]);
        let side = match &self.sections {
            Some(s) => s.along(pa,wa,pb,wb).unwrap_or_else(|| by_ends(s.value(pa,wa),s.value(pb,wb),dist(ca,cb))),
            None => {
                let [t,c] = self.draft;
                let part = |p: P,q: P,w: f64,v: f64| self.profile.tilted(p,q,w.abs()*t,v.abs()*t).map(|x| x*c);
                if t == 0. { self.profile.along(pa,pb) }
                else if wa*wb >= 0. { part(pa,pb,wa,wb) }
                else {
                    // across the profile's plane the taper turns: either side of it by itself
                    let s = wa/(wa-wb);
                    let m = [pa[0]+s*(pb[0]-pa[0]),pa[1]+s*(pb[1]-pa[1])];
                    let (x,y) = (part(pa,m,wa,0.),part(m,pb,0.,wb));
                    [x[0].min(y[0]),x[1].max(y[1])]
                }
            }
        };
        let [lo,hi] = self.range.bounds();
        greater(side,greater(straight(lo-wa,lo-wb),straight(wa-hi,wb-hi)))
    }
    pub(super) fn chorded(&self) -> bool { self.sections.is_some() || self.profile.chorded() && (self.draft[0] == 0. || self.profile.tilts()) }
}

impl RegionField { pub(super) fn along(&self,a: [f64;3],b: [f64;3]) -> Range { by_ends(self.value(a),self.value(b),dist(a,b)) } }
impl BuiltField { pub(super) fn along(&self,a: [f64;3],b: [f64;3]) -> Range {
    let [lo,hi] = by_ends(self.value(a),self.value(b),dist(a,b));
    [lo-self.over(),hi+self.over()]
} }

impl super::SpatialField {
    /// A number the field is nowhere below on the segment from `a` to `b`, and one it is nowhere
    /// above, as plain numbers (`value`'s).
    pub fn along(&self,a: [f64;3],b: [f64;3]) -> [f64;2] {
        use super::spatial::Node;
        match self.node() {
            Node::Revolved(f) => f.along(a,b),
            Node::Extruded(f) => f.along(a,b),
            Node::Region(f) => f.along(a,b),
            Node::Built(f) => f.along(a,b),
            Node::Swept(f) => by_ends(f.value(a,[0.;2]),f.value(b,[0.;2]),dist(a,b)),
            Node::Transformed {source,pose} => source.along(pose.inverse_point_mid(a),pose.inverse_point_mid(b)),
            Node::Union(f,g) => lesser(f.along(a,b),g.along(a,b)),
            Node::Intersection(f,g) => greater(f.along(a,b),g.along(a,b)),
            Node::Difference(f,g) => greater(f.along(a,b),negated(g.along(a,b))),
        }
    }
    /// Whether every leaf reads a segment as such (`along`), none by its ends.
    pub(super) fn chorded(&self) -> bool {
        use super::spatial::Node;
        match self.node() {
            Node::Revolved(f) => f.chorded(),
            Node::Extruded(f) => f.chorded(),
            Node::Region(_) | Node::Built(_) | Node::Swept(_) => false,
            Node::Transformed {source,..} => source.chorded(),
            Node::Union(f,g) | Node::Intersection(f,g) | Node::Difference(f,g) => f.chorded() && g.chorded(),
        }
    }
}
