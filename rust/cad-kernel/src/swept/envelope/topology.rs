//! Angular sections of a prismatic tool. Each occupied arc [a,b]
//! expands to [a+lo,b+hi]. Follow the gaps between consecutive arcs
//! through radial events and clip their limiting poses to the travel
//! in height. See lean/Topology.lean and lean/Events.lean.
mod travel;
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
fn chains(p: &[V],stock: Option<f64>,eps: f64) -> Option<Vec<Gap>> {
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
    // A local radial minimum starts two new chains. The first minimum
    // starts the gap around the back of the axis. Every subsequent
    // minimum splits an occupied arc, opening an internal gap. Require
    // all split arcs to survive to the rim (no intermediate maxima).
    let mut gaps: Vec<Gap> = Vec::new();
    for (i,side) in sides.iter_mut().enumerate() {
        side.sort_by(|x,y| norm(x.a).total_cmp(&norm(y.a)));
        for &piece in side.iter() {
            if let Some(g) = gaps.iter_mut().find(|g|
                g.sides[i].last().is_some_and(|q| distance(q.b,piece.a) <= eps)) {
                g.sides[i].push(piece);
            } else if i == 0 {
                gaps.push(Gap {sides:[vec![piece],Vec::new()],wrap:gaps.is_empty()});
            } else {
                let g = gaps.iter_mut().find(|g| g.sides[1].is_empty() &&
                    distance(g.sides[0][0].a,piece.a) <= eps)?;
                g.sides[i].push(piece);
            }
        }
    }
    let root = gaps.first()?.root();
    if norm(root) <= eps || p.iter().any(|&x| dot(root,sub(x,root)) < -eps*norm(root)) { return None }
    for g in &gaps {
        let [l,r] = &g.sides;
        let (a,b) = (l.last()?.b,r.last()?.b);
        if let Some(radius) = stock {
            if (norm(a)-radius).abs() > eps || (norm(b)-radius).abs() > eps { return None }
        } else if gaps.len() != 1 || distance(a,b) > eps { return None }
    }
    Some(gaps)
}

struct Gap {
    // The next arc's start and the preceding arc's end, respectively.
    sides: [Vec<Piece>;2],
    wrap: bool,
}

fn angle(z: V,a: V,b: V) -> f64 { dot(z,cross(a,b)).datan2(dot(a,b)) }

/// Intersection of the two rotated generators, in the given radial slab.
fn crossing(z: V,turn: &[Rigid;2],[l,r]: [Piece;2],[lo,hi]: [f64;2],guard: f64) -> Option<V> {
    let (p,q) = (turn[0].vector(l.a),turn[1].vector(r.a));
    let (u,v) = (turn[0].vector(l.d),turn[1].vector(r.d));
    let det = dot(z,cross(u,v));
    if det.abs() < 1e-10 { return None }
    let x = add(p,scale(u,dot(z,cross(sub(q,p),v))/det));
    let rho = norm(x);
    if rho <= lo+guard || rho >= hi-guard ||
        distance(x,turn[0].vector(l.at(rho))) > guard ||
        distance(x,turn[1].vector(r.at(rho))) > guard { return None }
    Some(x)
}

impl Gap {
    fn root(&self) -> V { self.sides[0][0].a }

    /// On each radial slab the angular derivatives are ordered by
    /// signed line offset. The residual gap is monotone. Each sign
    /// change gives one common point of the rotated generators.
    fn crossings(&self,z: V,turn: &[Rigid;2],width: f64,guard: f64) -> Option<Vec<V>> {
        let [left,right] = &self.sides;
        let (mut i,mut j) = (0,0);
        let mut open = self.wrap;
        let mut events = Vec::new();
        let period = if self.wrap { TAU } else { 0. };
        while i < left.len() && j < right.len() {
            let (l,r) = (left[i],right[j]);
            let (a,b) = (norm(l.b),norm(r.b));
            let hi = a.min(b);
            let arc = angle(z,l.at(hi),r.at(hi));
            let remaining = period-arc-width;
            if remaining.abs()*hi <= guard { return None }
            if open != (remaining > 0.) {
                let lo = norm(l.a).max(norm(r.a));
                let x = crossing(z,turn,[l,r],[lo,hi],guard)?;
                events.push(x);
                open = !open;
            }
            if a <= b { i += 1 }
            if b <= a { j += 1 }
        }
        Some(events)
    }

    /// Each maximal open interval is one connected section of stock.
    /// At both ends a crossing is one vertex shared by the two walks.
    /// Only the initial root and the final rim can contribute arcs.
    fn loops(&self,frame: Frame,stock: Option<f64>,[lo,hi]: [f64;2],guard: f64)
        -> Option<Vec<Vec<ProfileEdge>>> {
        let (o,z) = (frame.o,frame.z);
        let inner = norm(self.root());
        let width = hi-lo;
        if !(inner > guard && width*inner > guard && (TAU-width)*inner > guard) { return None }
        let turns = [lo,hi].map(|t| Rigid::turn([0.;3],z,t));
        let events = self.crossings(z,&turns,width,guard)?;
        let arc = |p,r,t| ProfileEdge::Arc {frame:Frame::new(o,z,p),r,span:Some([0.,t])};
        let line = |w: &[V]| ProfileEdge::Line {a:add(o,w[0]),b:add(o,w[1])};
        let mut loops = Vec::new();
        let mut cursors = [0,0];
        for k in (usize::from(!self.wrap)..=events.len()).step_by(2) {
            let start = k.checked_sub(1).map(|i| events[i]);
            let end = events.get(k).copied();
            let [mut left,right] = [0,1].map(|i| {
                let mut points = vec![start.unwrap_or_else(|| turns[i].vector(self.root()))];
                while let Some(p) = self.sides[i].get(cursors[i]) {
                    if end.is_some_and(|x| norm(p.b) >= norm(x)) { break }
                    if start.is_none_or(|x| norm(p.b) > norm(x)) { points.push(turns[i].vector(p.b)) }
                    cursors[i] += 1;
                }
                if let Some(x) = end { points.push(x) }
                points
            });
            let mut edges = Vec::new();
            if start.is_none() { edges.push(arc(left[0],inner,width)) }
            edges.extend(right.windows(2).map(line));
            if end.is_none() {
                let (l,r) = (*left.last()?,*right.last()?);
                if let Some(radius) = stock {
                    edges.push(arc(r,radius,angle(z,r,l).rem_euclid(TAU)));
                } else {
                    edges.push(arc(l,norm(l),width));
                }
            }
            left.reverse();
            edges.extend(left.windows(2).map(line));
            loops.push(edges);
        }
        Some(loops)
    }
}

pub(in crate::swept) fn turned(tool: &Brep,s: Screw,roll: [f64;2],tol: f64) -> Option<Brep> {
    if !s.is_turn() || s.is_slide() || (norm(s.axis)-1.).abs() > 1e-14 { return None }
    let eps = (tool.size()*1e-12).min(tol*0.01);
    let (polygon,[a,b]) = prism(tool,s,eps)?;
    let gaps = chains(&polygon,None,eps)?;
    let [u,v] = roll.map(|t| t*s.ratio);
    let reach = norm(gaps[0].sides[0].last()?.b);
    if !(256.*f64::EPSILON*(norm(s.origin)+reach*(1.+u.abs()+v.abs())) < tol) { return None }
    let frame = Frame::about(add(s.origin,scale(s.axis,a)),s.axis);
    // The last open gap reaches the far tip. Its short closing arc
    // forms the outside of the turn. Earlier gaps are holes in it.
    let mut loops = gaps[0].loops(frame,None,[u.min(v),u.max(v)],16.*tol)?;
    loops.reverse();
    let p = Profile {origin:frame.o,normal:s.axis,loops,names:Vec::new()};
    let body = build::prism(&p,0.,b-a).ok()?;
    body.check(tol).ok()?;
    Some(body)
}

/// When the full tool thickness passes each height, the two endpoints
/// of z = cap + rise*t move by the same rotation. Carry the entire
/// section by that screw. Otherwise clip each endpoint to the travel.
pub(in crate::swept) fn cut(blank: &Brep,tool: &Brep,s: Screw,roll: [f64;2],tol: f64) -> Option<Brep> {
    if s.is_turn() || s.is_slide() || (norm(s.axis)-1.).abs() > 1e-14 { return None }
    let size = blank.size().max(tool.size());
    let eps = (size*1e-12).min(tol*0.01);
    let guard = 16.*tol;
    let (r,[z0,z1]) = stock(blank,s,eps)?;
    let (polygon,[a,b]) = prism(tool,s,eps)?;
    let [x,y] = roll.map(|t| t*(s.advance/TAU));
    let rate = TAU*s.ratio/s.advance;
    let [u,v] = [z0-a,z0-b].map(|h| h*rate);
    let length = z1-z0;
    let twist = length*rate;
    let o = add(s.origin,scale(s.axis,z0));
    let gaps = chains(&polygon,Some(r),eps)?;
    let inner = norm(gaps[0].root());
    let error = 256.*f64::EPSILON*(size+norm(s.origin)+r*(u.abs()+v.abs()+twist.abs()));
    if !(r-inner > guard && error < tol) { return None }
    let frame = Frame::about(o,s.axis);
    if !(x.is_finite() && y.is_finite() && rate.is_finite()) { return None }
    if !(x.min(y) < z0-b-guard && x.max(y) > z1-a+guard) {
        return travel::cut(frame,r,length,&gaps,[a-z0,b-z0],[x.min(y),x.max(y)],rate,tol)
    }
    if (v-u).abs() >= TAU {
        let body = build::prism(&build::disc(o,s.axis,inner),0.,length).ok()?;
        body.check(tol).ok()?;
        return Some(body)
    }
    // Distinct open gaps are disjoint at every radius. The screw
    // preserves this separation at every height, so each gives one
    // outer shell with no nesting search.
    let mut parts = Vec::new();
    for gap in gaps {
        for edges in gap.loops(frame,Some(r),[u.min(v),u.max(v)],guard)? {
            let p = Profile {origin:o,normal:s.axis,loops:vec![edges],names:Vec::new()};
            let solid = build::screwed(&p,o,s.axis,twist,length).ok()?;
            parts.push(cylinders(solid,twist,length,tol)?);
        }
    }
    if parts.len() == 1 { return parts.pop() }
    let mut ed = Brep::editor();
    let (mut shells,mut lumps) = (Vec::new(),Vec::new());
    for part in parts {
        let first = ed.faces().len();
        ed.join(&part);
        let faces = (first..ed.faces().len()).map(FaceId::new).collect();
        lumps.push(crate::Lump {outer:crate::ShellId::new(shells.len()),voids:vec![]});
        shells.push(crate::Shell {faces,outward:true});
    }
    ed.set_shells(shells,lumps).ok()?;
    ed.finish_checked(tol).ok()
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
