//! **The tool a solid is swept as**, the kernel's (#721 F2b): its faces — faces of revolution
//! (`surface`), a prism's sides, drafted or not, and its caps — the edges where two faces of one
//! profile loop meet, the creases where a drafted prism's halves fold at its parting plane, and its
//! material, which says which points are of the tool. The kernel reads one off the tool's B-rep
//! (`read`, #721 F1); nothing here knows how it was drawn.
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::contact::SurfacePoint;
use crate::trajectory::Error;
use crate::util::space::{add,lerp,scale,sub};
use super::surface::RevolvedSurface;
use std::sync::Arc;

type V = [f64;3];

/// The tool's material: below nought within it, above without, nought on its boundary — what
/// tells a point of a face's chart on the tool from one off it (past a trim, or hidden by another
/// operand), and a face's outward side.
pub trait Material: Send + Sync + std::fmt::Debug {
    fn value(&self,p: V) -> f64;
    /// Whether `p` stands within `r` of the material's boundary: `|value(p)| < r`, which a
    /// material may read without the distance itself (`read::Boundary`: only what stands within
    /// `r`, the first found deciding).
    fn near(&self,p: V,r: f64) -> bool { self.value(p).abs() < r }
}

/// A tool as a sweep reads it: its faces, the edges where two faces of a profile loop meet, the
/// creases where a drafted prism's sides fold at its parting plane (#684 P: the side below it at
/// its `v = 1`, then the side above at its `v = 0`, one point at each `u`), and its material. Every
/// face is kept, those a Boolean of the tool hides too: the material is what tells them apart.
#[derive(Clone,Debug)]
pub struct Tool { pub faces: Vec<ToolSurface>,pub edges: Vec<PatchEdge>,pub creases: Vec<[usize;2]>,pub material: Arc<dyn Material> }

impl Tool {
    pub fn material(&self) -> &dyn Material { &*self.material }
    /// Whether `p` is a point of the tool's boundary: its material nought there, to within
    /// `ON_TOOL` — what tells a point of a face's chart on the tool from one past a trim, or one a
    /// Boolean of the tool hides.
    pub fn on(&self,p: V) -> bool { self.material.near(p,ON_TOOL) }
    /// Where `edge`'s two faces meet, and a point just inside each face beside it, where the
    /// corner lies on the tool: the probe a corner is told by — the chord between the two points in
    /// the tool's material at a convex corner, out of it at a concave one. (At a cap the chord lies
    /// on the tool's boundary, where the material reads nought either way.) The corner is probed
    /// first at its own point (`PatchEdge::at`, the middle of the B-rep's edge, within both faces),
    /// then round the turn from the first face's chart's start, or out along a prism's sides from
    /// their middle, at the first place it is on the tool (#721 F1b, F1d): so a corner a Boolean of
    /// the tool trims, or a partial revolution's that its end bounds, is told where it is the tool's. The
    /// second face is probed where the first is, a revolution in the first's half-plane (`turn_of`),
    /// so neither face's chart need start where the other's does (#721 F1d). Where it is nowhere on
    /// the tool, at the first place.
    pub fn corner(&self,edge: &PatchEdge) -> Option<(V,[V;2])> {
        let ([a,b],[ua,ub]) = (edge.patches,edge.ends);
        let (pa,pb) = (self.faces.get(a)?,self.faces.get(b)?);
        let h = 1e-4;
        // into a face from its corner: from an end, along it; from a corner partway along a face (a
        // face of one surface read once over the span its faces reach, #721 F1d), the way the face
        // goes on there, on the tool
        let inward = |s: &ToolSurface,u: f64,v: f64| -> Option<V> {
            let at = |u: f64| s.at(u,v).ok().map(|p| p.position);
            if u <= 0. || u >= 1. { return at(if u < 0.5 { u+h } else { u-h }) }
            let (down,up) = (at((u-h).max(0.)),at((u+h).min(1.)));
            match (down.filter(|&p| self.on(p)),up.filter(|&p| self.on(p))) { (Some(p),None) => Some(p),(None,Some(p)) => Some(p),_ => up }
        };
        // the second face beside the corner where the first is: at the same `v` along a prism's
        // sides, and round a revolution at the first's half-plane, wherever either chart starts
        // (#721 F1d)
        let probe = |v: f64| -> Option<(V,[V;2])> {
            let at = pa.at(ua,v).ok()?.position;
            let w = match pb { ToolSurface::Revolved(s) => s.turn_of(at)?,_ => v };
            Some((at,[inward(pa,ua,v)?,inward(pb,ub,w)?]))
        };
        // first at the corner's own point, the middle of the B-rep's edge (round a revolution, the
        // half-plane through it; halfway along a prism's sides): on the tool and within both faces,
        // wherever either chart starts or ends (#721 F1d)
        let own = match pa { ToolSurface::Revolved(s) => s.turn_of(edge.at),_ => Some(0.5) };
        if let Some(found) = own.and_then(probe).filter(|f| self.on(f.0)) { return Some(found) }
        let n = CORNER_PLACES;
        let places = (0..n).map(|k| if pa.periodic() { k as f64/n as f64 }
            else { let d = (k+1)/2; 0.5+if k%2 == 1 { 1. } else { -1. }*d as f64/n as f64 });
        let mut first = None;
        for v in places {
            let Some(found) = probe(v) else { continue };
            if self.on(found.0) { return Some(found) }
            first.get_or_insert(found);
        }
        first
    }
}

/// How many places along a corner `Tool::corner` probes it at: round a turn, or along a prism's
/// sides out from their middle.
const CORNER_PLACES: usize = 64;

/// How near nought the tool's material reads at a point of its boundary (`Tool::on`), in the
/// tool's units.
const ON_TOOL: f64 = 1e-6;

/// One face of a sweep's tool: a revolution of a profile edge (`u` along the edge, `v` round the
/// turn, periodic), a side of a prism, drafted or not (`u` along the edge, `v` along the
/// extrusion, from one cap to the other), or a prism's cap (`u` and `v` across the box its profile
/// lies in).
#[derive(Clone,Debug)]
pub enum ToolSurface { Revolved(RevolvedSurface),Extruded(ExtrudedSurface),Cap(CapSurface) }

impl ToolSurface {
    pub fn at(&self,u: f64,v: f64) -> Result<SurfacePoint,Error> {
        match self { ToolSurface::Revolved(s) => s.at(u,v),ToolSurface::Extruded(s) => s.at(u,v),ToolSurface::Cap(s) => s.at(u,v) }
    }
    /// Its second partials `(Suu, Suv, Svv)` at `(u, v)`, `s` the point there (`at`), in closed form:
    /// what `F″` reads its curvature by (`smooth::second_rate_of`, #1119).
    pub(crate) fn second(&self,u: f64,v: f64,s: &SurfacePoint) -> Option<(V,V,V)> {
        match self {
            ToolSurface::Revolved(r) => r.second(u,v,s),
            ToolSurface::Cap(_) => Some(([0.;3],[0.;3],[0.;3])),
            ToolSurface::Extruded(e) => {
                let near = e.edge.second(u);
                Some(match e.side {
                    Side::Straight(_) => (near,[0.;3],[0.;3]),
                    Side::Leaning(far) => (lerp(near,far.second(u),v),sub(far.at(u).1,e.edge.at(u).1),[0.;3]),
                })
            }
        }
    }
    pub fn name(&self) -> &str {
        match self { ToolSurface::Revolved(s) => &s.name,ToolSurface::Extruded(s) => &s.name,ToolSurface::Cap(s) => &s.name }
    }
    /// The source parameters' domain.
    pub fn domain(&self) -> [[f64;2];2] {
        match self { ToolSurface::Revolved(s) => s.domain(),ToolSurface::Extruded(_) | ToolSurface::Cap(_) => [[0.,1.],[0.,1.]] }
    }
    /// Whether `v` runs round a turn and comes back (a full revolution) rather than from one cap
    /// to another.
    pub(crate) fn periodic(&self) -> bool { matches!(self,ToolSurface::Revolved(_)) }
    /// What an undrafted prism's side is carried along; none for any other face.
    pub(crate) fn carry(&self) -> Option<V> {
        match self { ToolSurface::Extruded(ExtrudedSurface {side:Side::Straight(d),..}) => Some(*d),_ => None }
    }
    /// The revolution, where this face is one — what a revolution's closed forms are asked of.
    pub fn revolved(&self) -> Option<&RevolvedSurface> {
        match self { ToolSurface::Revolved(s) => Some(s),_ => None }
    }
    /// Which of its prism's caps this face is (0 its `start`, at `from`, where its sides' `v` is 0;
    /// 1 its `end`), none where it is no cap: admission asks a cap only where it reaches the blank
    /// (#684 F).
    pub(crate) fn cap(&self) -> Option<usize> { match self { ToolSurface::Cap(s) => Some(s.end as usize),_ => None } }
}

/// A prism's cap: the plane of its profile at its `from` (`start`) or its `to` (`end`), read over
/// the box the profile lies in, `u` and `v` along the box's sides, so `du × dv` is the cap's outward
/// normal. A point of the box outside the profile is no point of the tool, and a sample there is
/// passed over as the material field says (`admission`'s `on_tool`), as a revolution's off a trim.
#[derive(Clone,Debug)]
pub struct CapSurface { pub name: String,end: bool,corner: V,du: V,dv: V }

impl CapSurface {
    /// A cap at its prism's `end` (else its `start`), the box from `corner` along `du` and `dv`,
    /// whose `du × dv` is its outward normal.
    pub(crate) fn new(name: String,end: bool,corner: V,du: V,dv: V) -> CapSurface { CapSurface {name,end,corner,du,dv} }
}

impl CapSurface {
    pub(crate) fn at(&self,u: f64,v: f64) -> Result<SurfacePoint,Error> {
        if !u.is_finite() || !v.is_finite() { return Err(Error::NonFinite); }
        if !(0. ..=1.).contains(&u) || !(0. ..=1.).contains(&v) { return Err(Error::OutsideDomain); }
        Ok(SurfacePoint {position:add(self.corner,add(scale(self.du,u),scale(self.dv,v))),du:self.du,dv:self.dv})
    }

}

/// A prism's side: a line, arc or circle of its profile carried along the profile's normal from
/// the prism's `from` to its `to`.  `at(u, v)` is the edge at `u` (its own direction, `p1` to `p2`
/// or round the arc) moved `v` of the way along. A drafted prism's side (#684 G) leans: `at(u, v)`
/// is the point `v` of the way from the edge at `u` to its edge in the section at `to` at `u` — a
/// plane where the edge is a line, a cone where it is an arc. Running both ways from its parting
/// plane (#684 P), it is two such sides, one each side of the plane, which meet there in a crease
/// (`Tool::creases`).
#[derive(Clone,Debug)]
pub struct ExtrudedSurface { pub name: String,edge: Edge,side: Side }

impl ExtrudedSurface {
    /// The side `edge` runs as it is carried, as `side` says.
    pub(crate) fn new(name: String,edge: Edge,side: Side) -> ExtrudedSurface { ExtrudedSurface {name,edge,side} }
    /// Carried along `d` instead: a side read over the length its faces run together (`read::once_a_side`).
    pub(crate) fn carried(&mut self,d: V) { self.side = Side::Straight(d); }
}

/// A side's edge: a line from `start` along `delta`, or an arc about `center` (`Edge::round`).
#[derive(Clone,Copy,Debug)]
pub(crate) enum Edge { Line { start: V,delta: V },Round { center: V,a: V,b: V,sweep: f64 } }

/// How a side runs from its edge at `from` to `to`: along the extrusion, or to its edge there.
#[derive(Clone,Copy,Debug)]
pub(crate) enum Side { Straight(V),Leaning(Edge) }

impl Edge {
    /// The arc about `center` of radius `r` from angle `start` through `sweep` (negative clockwise),
    /// in the plane whose axes `vector` lifts a pair of coordinates along.
    pub(crate) fn round(center: V,r: f64,start: f64,sweep: f64,vector: impl Fn(f64,f64) -> V) -> Edge {
        let (sn,cs) = start.dsin_cos();
        let turn = sweep.signum();
        Edge::Round {center,a:vector(r*cs,r*sn),b:vector(-turn*r*sn,turn*r*cs),sweep:sweep.abs()}
    }

    /// Its second derivative in `u`.
    fn second(&self,u: f64) -> V {
        match *self {
            Edge::Line {..} => [0.;3],
            Edge::Round {a,b,sweep,..} => {
                let (sn,cs) = (u*sweep).dsin_cos();
                scale(add(scale(a,cs),scale(b,sn)),-sweep*sweep)
            }
        }
    }

    /// The edge's point at fraction `u` of it, and its derivative in `u`.
    fn at(&self,u: f64) -> (V,V) {
        match *self {
            Edge::Line {start,delta} => (add(start,scale(delta,u)),delta),
            Edge::Round {center,a,b,sweep} => {
                let (sn,cs) = (u*sweep).dsin_cos();
                (add(center,add(scale(a,cs),scale(b,sn))),scale(add(scale(a,-sn),scale(b,cs)),sweep))
            }
        }
    }

}

impl ExtrudedSurface {
    pub fn at(&self,u: f64,v: f64) -> Result<SurfacePoint,Error> {
        if !u.is_finite() || !v.is_finite() { return Err(Error::NonFinite); }
        if !(0. ..=1.).contains(&u) || !(0. ..=1.).contains(&v) { return Err(Error::OutsideDomain); }
        let (p,d) = self.edge.at(u);
        Ok(match self.side {
            Side::Straight(depth) => SurfacePoint {position:add(p,scale(depth,v)),du:d,dv:depth},
            Side::Leaning(far) => {
                let (q,e) = far.at(u);
                SurfacePoint {position:lerp(p,q,v),du:lerp(d,e,v),dv:sub(q,p)}
            }
        })
    }


    /// Whether its edge is a line at both its ends (a plane side), so its ends at the caps, and a
    /// drafted half's at its parting plane, are lines too: what the constant twist walks across
    /// (#684 AE, AG).
    pub(crate) fn straight(&self) -> bool {
        matches!((self.edge,self.side),(Edge::Line {..},Side::Straight(_) | Side::Leaning(Edge::Line {..})))
    }

}

/// The edge two adjacent patches of a profile loop share: the end `ends[i]` (0 or 1, in `u`) of
/// patch `patches[i]`, swept — a circle round a revolution, a line along a prism; or, on a face of
/// revolution read once over the span its faces reach, a ring partway along its meridian (strictly
/// between 0 and 1, #721 F1d), where another face meets it over part of the turn. `at` is a point
/// of it on the tool, within both faces: the middle of the B-rep's edge it is read off.
#[derive(Clone,Copy,Debug)]
pub struct PatchEdge {
    pub patches: [usize;2],
    pub ends: [f64;2],
    pub at: V,
}

