//! Partial turns of prisms and through screw cuts. At a fixed height
//! the two end planes of a prismatic tool give the limits of the turn.
//! On a circle of radius r the occupied arc [a(r),b(r)] consequently
//! becomes [a(r)+lo,b(r)+hi]. Its gap to the next lift determines the
//! entire remaining boundary. See lean/Topology.lean.
//!
//! Read sections with one occupied arc from their first contact with
//! the axis-centred circles out to the stock radius. The two generators
//! may change at different radii. A gap that reopens, multiple arcs,
//! uncertain events and incomplete travel are left to the arrangement.
use crate::{Brep,Curve,EdgeCurve,FaceId,Frame,Pcurve,Rigid,Screw,Surface,V};
use crate::build::{self,Profile,ProfileEdge};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::f64::consts::TAU;

fn height(s: Screw,p: V) -> f64 { dot(s.axis,sub(p,s.origin)) }
fn radial(s: Screw,p: V) -> V { sub(sub(p,s.origin),scale(s.axis,height(s,p))) }

/// A closed cylinder with two disc caps. Check the whole circles, not
/// just the bounding box, so a bore or a sector cannot be lost.
fn stock(b: &Brep,s: Screw,eps: f64) -> Option<(f64,[f64;2])> {
    if !b.closed() || b.shells().len() != 1 || b.faces().len() != 3 { return None }
    let mut caps = [None,None];
    let mut radius = None;
    for f in b.faces() {
        let [rim] = f.loops.as_slice() else { return None };
        match f.surface {
            Surface::Cylinder(g,r) if !f.reversed && r > eps &&
                norm(cross(g.z,s.axis)) < 1e-13 && norm(radial(s,g.o)) <= eps => radius = Some(r),
            Surface::Plane(g) if norm(cross(g.z,s.axis)) < 1e-13 => {
                let [c] = rim.as_slice() else { return None };
                let edge = &b[c.edge];
                let EdgeCurve::Curve(Curve::Circle(frame,r)) = edge.curve else { return None };
                if !edge.closed() || ((edge.t[1]-edge.t[0]).abs()-TAU).abs() > 1e-12 ||
                    norm(radial(s,frame.o)) > eps || norm(cross(frame.z,s.axis)) > 1e-13 { return None }
                let top = (dot(g.z,s.axis) > 0.) != f.reversed;
                caps[usize::from(top)] = Some((height(s,frame.o),r));
            }
            _ => return None,
        }
    }
    let r = radius?;
    let [(lo,a),(hi,b)] = [caps[0]?,caps[1]?];
    (hi > lo+eps && (a-r).abs() <= eps && (b-r).abs() <= eps).then_some((r,[lo,hi]))
}

/// The support half-spaces separate into the axial interval and a
/// convex polygon. Project its upper walk to the plane through zero.
fn prism(b: &Brep,s: Screw,eps: f64) -> Option<(Vec<V>,[f64;2])> {
    let planes = super::polyhedron::supports(b,eps)?;
    let mut caps = [None,None];
    let mut polygon = Vec::new();
    for (i,(p,n)) in planes.into_iter().enumerate() {
        if dot(n,s.axis).abs() < 1e-13 { continue }
        if norm(cross(n,s.axis)) > 1e-13 { return None }
        let top = dot(n,s.axis) > 0.;
        if caps[usize::from(top)].replace(height(s,p)).is_some() { return None }
        let [walk] = b.faces()[i].loops.as_slice() else { return None };
        if top {
            for co in walk {
                polygon.push(radial(s,b[b.ends(co)[0]].p));
            }
        }
    }
    let (lo,hi) = (caps[0]?,caps[1]?);
    if polygon.len() < 3 || hi-lo <= eps { return None }
    Some((polygon,[lo,hi]))
}

/// One straight generator oriented away from its perpendicular foot.
#[derive(Clone,Copy)]
struct Piece { a: V,b: V,foot: V,d: V }

impl Piece {
    fn at(self,r: f64) -> V {
        if r == norm(self.b) { return self.b }
        let h = norm(self.foot);
        add(self.foot,scale(self.d,((r-h).max(0.)*(r+h)).sqrt()))
    }
}

/// Split at each radial extremum, then clip to the stock. A CCW
/// edge with increasing radius starts the occupied arc, one with
/// decreasing radius ends it. Each chain must tile the radius range
/// once, with consecutive generators joined at the same vertex.
fn chains(p: &[V],stock: Option<f64>,eps: f64) -> Option<[Vec<Piece>;2]> {
    let mut sides = [Vec::new(),Vec::new()];
    let r = stock.unwrap_or(f64::INFINITY);
    for (&a,&b) in p.iter().zip(p.iter().cycle().skip(1)) {
        if distance(a,b) <= eps { return None }
        let d = unit(sub(b,a));
        let foot = sub(a,scale(d,dot(a,d)));
        for (side,(a,b,d)) in sides.iter_mut().zip([(a,b,d),(b,a,scale(d,-1.))]) {
            if dot(b,d) <= 0. { continue }
            let a = if dot(a,d) <= 0. { foot } else { a };
            let mut piece = Piece {a,b,foot,d};
            if norm(a) > r+eps { continue }
            if norm(a) >= r-eps || (norm(b)-r).abs() <= eps { return None }
            if norm(b) > r { piece.b = piece.at(r) }
            if norm(piece.b)-norm(a) <= eps { return None }
            side.push(piece);
        }
    }
    for side in &mut sides {
        side.sort_by(|x,y| norm(x.a).total_cmp(&norm(y.a)));
        let end = side.last()?.b;
        if stock.is_some_and(|r| (norm(end)-r).abs() > eps) ||
            side.windows(2).any(|w| distance(w[0].b,w[1].a) > eps) { return None }
    }
    // The closest point must support the polygon away from the axis.
    // This fixes a common angular lift with width strictly below π.
    let root = sides[0][0].a;
    if norm(root) <= eps || distance(root,sides[1][0].a) > eps ||
        p.iter().any(|&x| dot(root,sub(x,root)) < -eps*norm(root)) { return None }
    let same_tip = distance(sides[0].last()?.b,sides[1].last()?.b) <= eps;
    if same_tip != stock.is_none() { return None }
    Some(sides)
}

fn angle(z: V,a: V,b: V) -> f64 { dot(z,cross(a,b)).datan2(dot(a,b)) }

/// Between corner events the two polar-angle derivatives are ordered
/// by the signed distances of the lines from the axis. Thus the gap
/// is monotone, and a sign change gives the unique common point of
/// the two rotated generators. Both walls use that same vertex.
fn close_gap([left,right]: &mut [Vec<Piece>;2],z: V,turn: &[Rigid;2],gap: f64,eps: f64) -> Option<bool> {
    let (mut i,mut j) = (0,0);
    let mut crest = None;
    while i < left.len() && j < right.len() {
        let (l,r) = (left[i],right[j]);
        let (a,b) = (norm(l.b),norm(r.b));
        let hi = a.min(b);
        let last = i+1 == left.len() && j+1 == right.len();
        let width = if last && distance(l.b,r.b) <= eps { 0. } else { angle(z,l.at(hi),r.at(hi)) };
        if width < 0. || (gap-width).abs()*hi <= eps { return None }
        if width > gap && crest.is_none() {
            let (p,q) = (turn[0].vector(l.a),turn[1].vector(r.a));
            let (u,v) = (turn[0].vector(l.d),turn[1].vector(r.d));
            let det = dot(z,cross(u,v));
            if det.abs() < 1e-10 { return None }
            let x = add(p,scale(u,dot(z,cross(sub(q,p),v))/det));
            let rho = norm(x);
            if rho <= norm(l.a).max(norm(r.a))+eps || rho >= hi-eps ||
                distance(x,turn[0].vector(l.at(rho))) > eps ||
                distance(x,turn[1].vector(r.at(rho))) > eps { return None }
            crest = Some((i,j,x));
        } else if width < gap && crest.is_some() { return None }
        if a <= b { i += 1 }
        if b <= a { j += 1 }
    }
    if let Some((i,j,x)) = crest {
        left.truncate(i+1);
        right.truncate(j+1);
        left[i].b = turn[0].inverse().vector(x);
        right[j].b = turn[1].inverse().vector(x);
    }
    Some(crest.is_some())
}

/// A turn keeps the occupied arc. A through cut keeps the complementary
/// arc inside the stock. Both use the same chains of endpoint generators.
fn section(frame: Frame,mut sides: [Vec<Piece>;2],stock: Option<f64>,[lo,hi]: [f64;2],guard: f64) -> Option<Profile> {
    let (o,z) = (frame.o,frame.z);
    let root = sides[0][0].a;
    let inner = norm(root);
    let width = hi-lo;
    if !(inner > guard && width*inner > guard) { return None }
    if width >= TAU { return stock.map(|_| build::disc(o,z,inner)) }
    let gap = TAU-width;
    if gap*inner <= guard { return None }
    let turns = [lo,hi].map(|t| Rigid::turn([0.;3],z,t));
    let closed = close_gap(&mut sides,z,&turns,gap,guard)?;
    let [mut left,right] = [0,1].map(|i| {
        std::iter::once(root).chain(sides[i].iter().map(|p| p.b))
            .map(|x| turns[i].vector(x)).collect::<Vec<_>>()
    });
    let arc = |p,r,t| ProfileEdge::Arc {frame:Frame::new(o,z,p),r,span:Some([0.,t])};
    let line = |w: &[V]| ProfileEdge::Line {a:add(o,w[0]),b:add(o,w[1])};
    let mut edges = vec![arc(left[0],inner,width)];
    edges.extend(right.windows(2).map(line));
    match (stock,closed) {
        (Some(_),true) => *left.last_mut()? = *right.last()?,
        (Some(r),false) => {
            let t = angle(z,*right.last()?,*left.last()?).rem_euclid(TAU);
            edges.push(arc(*right.last()?,r,t));
        }
        (None,false) => edges.push(arc(*left.last()?,norm(*left.last()?),width)),
        (None,true) => return None,
    }
    left.reverse();
    edges.extend(left.windows(2).map(line));
    Some(Profile {origin:o,normal:z,loops:vec![edges],names:Vec::new()})
}

pub(in crate::swept) fn turned(tool: &Brep,s: Screw,roll: [f64;2],tol: f64) -> Option<Brep> {
    if !s.is_turn() || s.is_slide() || (norm(s.axis)-1.).abs() > 1e-14 { return None }
    let eps = (tool.size()*1e-12).min(tol*0.01);
    let (polygon,[a,b]) = prism(tool,s,eps)?;
    let sides = chains(&polygon,None,eps)?;
    let [u,v] = roll.map(|t| t*s.ratio);
    let reach = norm(sides[0].last()?.b);
    if !(256.*f64::EPSILON*(norm(s.origin)+reach*(1.+u.abs()+v.abs())) < tol) { return None }
    let frame = Frame::about(add(s.origin,scale(s.axis,a)),s.axis);
    let p = section(frame,sides,None,[u.min(v),u.max(v)],16.*tol)?;
    let body = build::prism(&p,0.,b-a).ok()?;
    body.check(tol).ok()?;
    Some(body)
}

/// All heights of the blank must see the full tool thickness. The
/// endpoints at the bottom are the two solutions of z = cap + rise*t.
/// At every other height they move by the same rotation, so the whole
/// section (edges, corners and adjacency) follows the original screw.
pub(in crate::swept) fn cut(blank: &Brep,tool: &Brep,s: Screw,roll: [f64;2],tol: f64) -> Option<Brep> {
    if s.is_turn() || s.is_slide() || (norm(s.axis)-1.).abs() > 1e-14 { return None }
    let size = blank.size().max(tool.size());
    let eps = (size*1e-12).min(tol*0.01);
    let guard = 16.*tol;
    let (r,[z0,z1]) = stock(blank,s,eps)?;
    let (polygon,[a,b]) = prism(tool,s,eps)?;
    let [x,y] = roll.map(|t| t*(s.advance/TAU));
    if !(x.min(y) < z0-b-guard && x.max(y) > z1-a+guard) { return None }
    let rate = TAU*s.ratio/s.advance;
    let [u,v] = [z0-a,z0-b].map(|h| h*rate);
    let length = z1-z0;
    let twist = length*rate;
    let o = add(s.origin,scale(s.axis,z0));
    let sides = chains(&polygon,Some(r),eps)?;
    let inner = norm(sides[0][0].a);
    let error = 256.*f64::EPSILON*(size+norm(s.origin)+r*(u.abs()+v.abs()+twist.abs()));
    if !(r-inner > guard && error < tol) ||
        distance(sides[0].last()?.b,sides[1].last()?.b) <= guard { return None }
    let frame = Frame::about(o,s.axis);
    let p = section(frame,sides,Some(r),[u.min(v),u.max(v)],guard)?;
    if p.loops[0].len() == 1 {
        let body = build::prism(&p,0.,length).ok()?;
        body.check(tol).ok()?;
        return Some(body)
    }
    let solid = build::screwed(&p,o,s.axis,twist,length).ok()?;
    cylinders(solid,twist,length,tol)
}

/// Each arc in this section is coaxial. Its carrier is a cylinder
/// with a lifted (unwrapped) angle, even across many turns. Preserve
/// the builder's shared helix edges and transform their pcurves.
fn cylinders(solid: Brep,angle: f64,length: f64,tol: f64) -> Option<Brep> {
    let mut ed = solid.edit();
    for i in 0..ed.faces().len() {
        let mut f = ed.faces()[i].clone();
        let Some(blend) = f.surface.defined::<crate::blend::Blend>() else { continue };
        let Curve::Circle(frame,r) = blend.a else { continue };
        let [lo,hi] = blend.ta;
        let uv = |[u,v]: [f64;2]| [lo+(hi-lo)*u+angle*v,length*v];
        for co in f.loops.iter_mut().flatten() {
            let Pcurve::Line {a,b} = co.pcurve else { return None };
            co.pcurve = Pcurve::Line {a:uv(a),b:uv(b)};
        }
        f.reversed ^= hi < lo;
        f.surface = Surface::Cylinder(frame,r);
        ed.set_face(FaceId::new(i),f);
    }
    ed.measure_tolerances();
    ed.certify_single_shell().ok()?;
    ed.finish_checked(tol).ok()
}
