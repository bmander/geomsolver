//! Booleans of two solids (docs/rust-kernel-plan.md, rung 1): every edge of each split where it
//! crosses the other's faces, every pair of faces intersected and the curves kept where they lie in
//! both, every face split by what now lies on it — traced in its own parameters, the material on
//! the left — each piece placed against the other solid, and the pieces the operation keeps
//! assembled, their edges shared by construction.
use crate::util::part;
use crate::{About,KernelError,Witness};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{around,Box3,Curve,Surface,Uv,V};
use super::query::{crossings_within,ruled,Located,Meets,Outline,Place};
use super::ssi::Ssi;
use super::meeting::Met;
use super::complex::{Complex,Origin};
use super::topo::{give_all,holding,leaving_pole,poleless,reverse_loop,same_surface,unwrap,Brep,Coedge,Edge,EdgeCurve,EdgeId,Editor,Face,FaceId,FaceOrigin,FaceSource,Given,Margin,Pcurve,Readings,VertexId};
use crate::util::space::{distance,dot,norm,scale};
use std::collections::{BTreeMap,BTreeSet};

const TAU: f64 = std::f64::consts::TAU;
/// How many of a solid's faces are boxed on every core from (`par::over`).
const MANY: usize = 32;
/// How many pieces of a Boolean are placed on every core from.
const PLACED: usize = 8;

/// What a Boolean keeps.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Op { Union,Cut,Common }

/// One of an arrangement's operands, by its place among them: `A`, the first (the solid a run of
/// Booleans hands on), `B` the second, and so on (#735 A4: any number of them at once).
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
struct Side(usize);

impl Side {
    const A: Side = Side(0);
    const B: Side = Side(1);
    /// The other of a Boolean's two solids.
    fn other(self) -> Side { Side(1-self.0) }
    /// `A`, `B`, … as narrated.
    fn name(self) -> String { if self.0 < 26 { ((b'A'+self.0 as u8) as char).to_string() } else { format!("#{}",self.0) } }
}

/// A value for each operand, read by its `Side`.
#[derive(Clone,Debug)]
struct Sides<T>(Vec<T>);

impl<T> Sides<T> {
    /// Each operand's value, the first's made first.
    fn new(n: usize,mut f: impl FnMut(Side) -> T) -> Sides<T> { Sides((0..n).map(|i| f(Side(i))).collect()) }
    /// Every operand, in order.
    fn all(&self) -> impl Iterator<Item=Side> { (0..self.0.len()).map(Side) }
}

impl<T> std::ops::Index<Side> for Sides<T> {
    type Output = T;
    fn index(&self,s: Side) -> &T { &self.0[s.0] }
}

impl<T> std::ops::IndexMut<Side> for Sides<T> {
    fn index_mut(&mut self,s: Side) -> &mut T { &mut self.0[s.0] }
}

/// Two faces of two operands met: each's operand and face, the lower operand first.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
struct Two { s: [Side;2],f: [usize;2] }

impl Two {
    /// Where operand `s`'s face `fi` is one of the two: 0 or 1.
    fn holds(&self,s: Side,fi: usize) -> Option<usize> { (0..2).find(|&k| self.s[k] == s && self.f[k] == fi) }
}

use super::tolerant::{Pool,Tol};

/// A curve whose speed is past this many times the box it runs in (plus a millimetre) is read as
/// running too fast to be read by its points.
const FAST: f64 = 1e3;

/// A way leaving a node is read first this part along its half (a fiftieth beside a fold).
const FIRST: f64 = 1e-4;

/// A root an edge meets a face of the other solid at, by its distance from the face's surface:
/// the working edge, the vertex the root minted (or was met at, minted by another's), its
/// parameter, the edge's solid and index there, and the operand and face met.
struct Loose { edge: usize,vertex: u32,t: f64,side: Side,index: usize,against: Side,face: usize }

/// An edge of the working set: a stretch of a curve (or a pole) between two pooled vertices, and
/// the gap it is known to stand off what it bounds (`gap`): an operand's edge's own tolerance, or
/// how far a curve merged into it stood (`merged`), carried via `source` / `witness`.
#[derive(Clone,Debug)]
struct WEdge { curve: EdgeCurve,t: [f64;2],v: [u32;2],gap: f64,source: Option<Edge>,witness: Option<(f64,V)> }

impl WEdge {
    fn point(&self,t: f64,pool: &Pool) -> V {
        match &self.curve { EdgeCurve::Curve(c) => c.point(t),EdgeCurve::Degenerate => pool.pts[self.v[0] as usize] }
    }
}

/// One way along an edge on a face, with its curve in the face's parameters; `pole` where it is a
/// piece of a pole's degenerate edge cut where meetings reach the pole (`poles_cut`), no edge of
/// its own: a face's loop leaves it out, and the result's `Brep::close_poles` lays one there.
#[derive(Clone,Debug)]
struct Half { edge: u32,along: bool,pcurve: Pcurve,from: Uv,to: Uv,pole: bool }

/// A face's box with room about it, a thirty-second of its diagonal each way: what a meeting is
/// traced through, so a trace runs on past the face and is cut at its boundary, not where the box,
/// exact (`Brep::face_bounds`), ends on it (#63).
fn roomy((lo,hi): Box3) -> Box3 {
    let room = distance(lo,hi)/32.;
    (lo.map(|x| x-room),hi.map(|x| x+room))
}

/// Whether two boxes meet, each grown by `pad`.
pub fn overlap(a: &([f64;3],[f64;3]),b: &([f64;3],[f64;3]),pad: f64) -> bool {
    (0..3).all(|k| a.0[k] <= b.1[k]+pad && b.0[k] <= a.1[k]+pad)
}

/// A closed curve's parameter `t` moved by whole periods into `[lo, lo + period)`.

/// An edge lying along an extrusion's own curve at one height — the same B-spline moved along
/// the sweep, as a plane square to it cuts it (`ssi`) — is the iso-line `v = h` of the face, its
/// parameter the face's `u`: its curve in the face's parameters is that straight line, exactly,
/// where inverting each point onto the surface is a Newton search per reading.
fn iso_pcurve(surface: &super::geom::Surface,curve: &super::geom::Curve,t: [f64;2]) -> Option<(Uv,Uv)> {
    use super::geom::{Curve,Surface};
    let (Surface::Extrusion(f,c),Curve::BSpline(e)) = (surface,curve) else { return None };
    let Curve::BSpline(c) = &**c else { return None };
    if c.degree != e.degree || c.knots != e.knots || c.weights != e.weights || c.poles.len() != e.poles.len() { return None }
    let lift = crate::util::space::dot(crate::util::space::sub(e.poles[0],c.poles[0]),f.z);
    let scale = 1.+c.poles.iter().map(|&p| norm(p)).fold(0.,f64::max);
    c.poles.iter().zip(&e.poles).all(|(&p,&q)| norm(crate::util::space::sub(q,crate::util::space::add(p,crate::util::space::scale(f.z,lift)))) <= part::ROUNDED*scale)
        .then(|| ([t[0],lift],[t[1],lift]))
}

/// `a` combined with `b` by `op`, to `tol` (a length).
/// Two B-reps' faces split by everything the other lays on them, nothing yet kept or dropped: the
/// working edges and their pooled vertices, and each face's pieces (which solid, which face, its loops).
struct Arranged<'a> {
    solids: Sides<&'a Brep>,
    located: Sides<Located<'a>>,
    pool: Pool,
    out: Vec<WEdge>,
    /// Each of `out`'s edges laid by a meeting (`heal`'s to take out where one face is kept on
    /// both sides of it), not one of an operand's own edges: no piece of an operand's edge merged
    /// into it.
    met: Vec<bool>,
    /// Each of `out`'s edges a curve stands off by more than a rounding, merged into it here or
    /// before: read before an edge ending at a touch is given the touch's distance as its gap (#711),
    /// which says nothing was merged there (`twins`).
    merged: Vec<bool>,
    pieces: Vec<(Side,usize,Vec<Vec<Half>>)>,
    /// Each operand's faces clear of the others: whose boxes miss the box each other's faces fill,
    /// so nothing of the others meets them and all of each lies outside them (#589).
    clear: Sides<Vec<bool>>,
    /// Which faces of the operands are on one surface (`Surfaces::one`).
    surfaces: Surfaces,
    /// The meetings known by construction (the operands' own, `Brep::given`, and those given with
    /// them), laid with no search and handed on with what is built.
    given: Vec<Given>,
    /// Where two faces' surfaces touch to a higher order than the second, if the march of a meeting
    /// was refused there and read past (`blamed`).
    osculating: Option<KernelError>,
    /// Each of `out`'s edges where two faces' surfaces meet in closed form, those two faces, and no other edge
    /// merged into it: the whole of their meeting there, which parts one's side of the other (`side_of_meeting`).
    meets: BTreeMap<u32,Two>,
}

/// **An arrangement that does not close beside a touch no road reads says so** (#717): the branches
/// of a meeting through a touch of a higher order than the second, read past the march's refusal
/// there, may be taken one for another, and what comes of it is an open face, two cells joined, or
/// faces round an edge with no order.
/// The refusal is then that touch's, its surfaces and its point, not the open face's.
fn blamed(e: KernelError,osculating: &Option<KernelError>) -> KernelError {
    match osculating { Some(s) => s.clone(),None => e }
}

/// **Whether the traced curve `c` lies on `k`, another of its meeting's** (#1154): each of its points
/// within `reach` of `k`, how far across itself the meeting is placed there. **One that runs on past
/// `k`'s end does not**: a point past the end is held to `tol`. Where the two surfaces all but touch
/// the reach is no bound (0.35 in a part 8 across), and by it a trace to a touch lay on one stopped
/// 1.5e-2 short of it: dropped, the branches met in no vertex and no shell closed.
///
/// Any point of `k` inside it within reach answers for a point of `c`, so each is looked for from the
/// one before by Newton, and the nearest there is asked for only where that comes to none: two traces
/// of twenty thousand points, one on the other, took 75 s by the nearest of each.
pub fn lies_on(c: &Curve,k: &Curve,reach: &dyn Fn(V) -> f64,tol: f64) -> bool {
    let whole = |c: &Curve| super::geom::curve_domain(c).unwrap_or([0.,1.]);
    let ([a,z],[lo,hi]) = (whole(c),whole(k));
    let mut last = None;
    c.period() == k.period() && c.read_over([a,z],32).all(|p| {
        let by = last.and_then(|t| k.refined(p,t)).filter(|&t| t > lo && t < hi && distance(k.point(t),p) <= reach(p));
        if by.is_some() { last = by; return true }
        let t = k.inverse(p);
        last = Some(t);
        let past = c.period().is_none() && !(t > lo && t < hi);
        distance(k.point(t.clamp(lo,hi)),p) <= if past { tol } else { reach(p) }
    })
}

/// **Which faces of an arrangement lie on one surface** (#961): the index each face's surface was
/// given among the arrangement's (`Arrangement::surface_index`), so a piece lying on a face of
/// another operand is read on the surface its meetings were found on — two faces on one surface
/// there, coinciding (no meeting laid between them), are one here, and no phase reads them apart.
struct Surfaces { of: BTreeMap<(Side,usize),usize>,shared: super::meeting::Shared,tol: Tol }

impl Surfaces {
    /// Whether operand `s`'s face `f` and operand `o`'s face `g` lie on one surface: as their
    /// meeting reads them (`Shared::one`) where both were given an index, else over the part of
    /// space both faces' boxes hold (`ssi::same_over`, a trim's faces it met with nothing).
    fn one(&self,solids: &Sides<&Brep>,(s,f): (Side,usize),(o,g): (Side,usize)) -> bool {
        if let (Some(&i),Some(&j)) = (self.of.get(&(s,f)),self.of.get(&(o,g))) { return self.shared.one(i,j,self.tol) }
        let bx = |s: Side,f: usize| super::flush::face_box(solids[s],&solids[s].faces()[f]);
        let region = super::meeting::common(bx(s,f),bx(o,g),self.tol.sharing());
        (0..3).all(|k| region.0[k] <= region.1[k])
            && super::ssi::same_over(&solids[s].faces()[f].surface,&solids[o].faces()[g].surface,self.tol.on_curve(),region)
    }

    /// The faces of operand `o` (read by `located`) on one surface with operand `s`'s face `f`
    /// that hold `p`, in their order: a face whose box stands farther than two surfaces that are one
    /// may stand apart (`Tol::on_curve`) holds no point on it, asked first and from the tree of
    /// `o`'s faces, so that a piece is not read against every face of a solid of thousands for its
    /// surface.
    fn holding<'a>(&'a self,solids: &'a Sides<&Brep>,located: &'a Located,(s,f): (Side,usize),o: Side,p: V) -> impl Iterator<Item = usize> + 'a {
        located.faces_near(p).into_iter().filter(move |&g| located.face_gap(g,p) <= self.tol.on_curve()
            && self.one(solids,(s,f),(o,g)) && located.face_holds(g,p))
    }
}

/// **The faces `Arrangement::classed` reads for one surface**, each `(i, j)` with `i < j` handed
/// to `one`, which answers whether the two are now one: every pair whose answer could join two
/// classes not joined already, some more than once. Two faces whose boxes, grown by
/// `Tol::sharing`, meet are read over what they share, and are found by a sweep of the boxes along
/// `x`; two whose boxes are apart are one only where their surfaces are the same
/// (`ssi::same_within`), which needs their keys (`ssi::same_key`) within `ssi::same_window` of
/// each other, and are found by a sweep of the keys by their distance from the origin; a face
/// whose surface has no key is paired with every such face of its kind. In the sweep of the keys a
/// face is read against the faces of each class found there only until one is on its surface, so
/// the ten thousand caps a tool leaves in one plane are read once each and not each against every
/// other; a face on none of a class's is read against all of them, so the classes are those that
/// every pair read would give.
pub fn classed_pairs<'s>(faces: &[Box3],surface: &dyn Fn(usize) -> &'s Surface,tol: Tol,one: &mut dyn FnMut(usize,usize) -> bool) {
    use super::ssi::{same_key,same_window,SameKey};
    let mut read = |a: usize,b: usize| one(a.min(b),a.max(b));
    // boxes that meet, grown (twice over, for the rounding of the sweep); a sort is stable, so
    // faces at one `x` stay in their order
    let pad = 2.*(2.*tol.sharing()+tol.length());
    let mut by_x: Vec<usize> = (0..faces.len()).collect();
    by_x.sort_by(|&a,&b| faces[a].0[0].total_cmp(&faces[b].0[0]));
    for (k,&i) in by_x.iter().enumerate() {
        for &j in &by_x[k+1..] {
            if faces[j].0[0] > faces[i].1[0]+pad { break }
            if overlap(&faces[i],&faces[j],pad) { read(i,j); }
        }
    }
    // the surfaces, by their keys where the kind has one, else none (paired with all)
    let mut kinds: BTreeMap<&'static str,(Vec<(f64,SameKey,usize)>,Vec<usize>)> = BTreeMap::new();
    for i in 0..faces.len() {
        let s = surface(i);
        let entry = kinds.entry(s.kind()).or_default();
        match same_key(s) { Some(key) => entry.0.push((norm(key.at),key,i)),None => entry.1.push(i) }
    }
    // the faces found on one surface so far: each with its key's point, the box those points fill,
    // and the greatest distance of one from the origin
    struct Class { members: Vec<(V,usize)>,fills: Box3,out: f64 }
    for (keys,rest) in kinds.values_mut() {
        keys.sort_by(|a,b| a.0.total_cmp(&b.0));
        let window = same_window(tol,keys.iter().map(|k| k.1.far).fold(0.,f64::max));
        let mut classes: Vec<Class> = Vec::new();
        for (d,SameKey {at,..},i) in keys.iter().map(|&(d,k,i)| (d,k,i)) {
            // (the keys come in order of their distance: a class the sweep has left is done)
            classes.retain(|c| d-c.out <= window);
            let mut mine = Class {members: vec![(at,i)],fills: (at,at),out: d};
            let mut apart = Vec::with_capacity(classes.len()+1);
            for c in classes.drain(..) {
                if overlap(&c.fills,&(at,at),window) && c.members.iter().rev().any(|&(q,j)| distance(at,q) <= window && read(i,j)) {
                    // the longer list is kept, so a class of thousands is not copied for each face
                    let (mut long,short) = if c.members.len() >= mine.members.len() { (c,mine) } else { (mine,c) };
                    long.members.extend(short.members);
                    super::geom::widen(&mut long.fills,short.fills);
                    long.out = long.out.max(short.out);
                    mine = long;
                } else { apart.push(c); }
            }
            apart.push(mine);
            classes = apart;
        }
        for (a,&i) in rest.iter().enumerate() { for &j in &rest[a+1..] { read(i,j); } }
    }
}

/// **Two solids sharing a face, joined there** (the pieces of a chain of fillets, each ending in
/// the section the next begins in): where a face of `a` and one of `b` are the same face — one
/// surface, material either side of it, their boundaries one curve within `tol` — the two faces go
/// and their edges become one, used by the faces beside them. The boundaries are matched run by
/// run, a run going from one vertex both have to the next: one edge each side (the common case),
/// or edges one side holds in pieces, or both, cut at different points (a fitted net seamed where
/// its loop starts, #424) — each side's edges lying along the other's, end for end and through the
/// middle. Each side is cut where the other has a vertex within a run, so the two sides' edges
/// pair one to one whichever of `a` and `b` holds the pieces. Nothing is intersected, so `a` and
/// `b` must meet nowhere else: the caller's to know. `None` where they share no such face.
pub fn glued(a: &Brep,b: &Brep,tol: f64) -> Option<Brep> {
    let tol = Tol::new(tol);
    use super::geom::Surface;
    // a run of a face's boundary: its edges in the order it walks them, each with whether it walks
    // it along its curve
    type Walk = Vec<(EdgeId,bool)>;
    let near = |p: V,q: V| distance(p,q) <= tol.length();
    let middle = |s: &Brep,e: usize| s.edges()[e].point(0.5*(s.edges()[e].t[0]+s.edges()[e].t[1]),s.vertices());
    let start = |s: &Brep,(e,along): (EdgeId,bool)| { let v = s[e].v; s[v[usize::from(!along)]].p };
    let end = |s: &Brep,(e,along): (EdgeId,bool)| start(s,(e,!along));
    // a face's outward normal at `p` (on its surface): a plane's everywhere; a curved one's (the
    // seam's normal cylinder two pieces of a chain's section share, #422) where it is read
    let outward = |f: &Face,p: V| -> V {
        let n = match f.surface { Surface::Plane(fr) => fr.z,_ => f.surface.gradient(p) };
        if f.reversed { n.map(|x| -x) } else { n }
    };
    // a point of the face to read both faces' normals at: its first edge's middle
    let at = |s: &Brep,f: &Face| f.loops.first().and_then(|l| l.first()).map(|c| middle(s,c.edge.index()));
    // whether `p` lies on `s`'s edge `e`, within its stretch: its curve's nearest point (a traced
    // meeting and a fitted one parametrise alike only at their ends), or its middle where the two
    // are parametrised alike (a pole's)
    let on_edge = |s: &Brep,e: usize,p: V| {
        if near(middle(s,e),p) { return true }
        let e = &s.edges()[e];
        let EdgeCurve::Curve(c) = &e.curve else { return false };
        let mut t = c.inverse(p);
        if let Some(period) = c.period() { t = around(t,e.t[0],period); }
        let slack = part::PART*(e.t[1]-e.t[0]).abs().max(1.);
        t >= e.t[0]-slack && t <= e.t[1]+slack && near(c.point(t),p)
    };
    let plane = |f: &Face| matches!(f.surface,Surface::Plane(_));
    let corners = |s: &Brep,f: &Face| -> Vec<V> { f.loops.iter().flatten().map(|c| start(s,(c.edge,!c.reversed))).collect() };
    // two faces on one surface over where both lie (`ssi::same_over`, as `Surfaces::one` reads it):
    // a seam's two sections, turned from one another by what the faces they stand between were
    // tangent to, are one there (#962)
    let one_surface = |fa: &Face,fb: &Face| {
        let region = super::meeting::common(super::flush::face_box(a,fa),super::flush::face_box(b,fb),tol.length());
        super::ssi::same_over_within(&fa.surface,&fb.surface,tol,region)
    };
    // a face's loops cut into runs at the vertices the other face has too; `None` where a loop has none
    let runs = |s: &Brep,f: &Face,other: &[V]| -> Option<Vec<Walk>> {
        let mut out = Vec::new();
        for l in &f.loops {
            let walk: Walk = l.iter().map(|c| (c.edge,!c.reversed)).collect();
            let cut: Vec<bool> = walk.iter().map(|&w| other.iter().any(|&q| near(start(s,w),q))).collect();
            let first = cut.iter().position(|&c| c)?;
            let mut run = Vec::new();
            for k in (first..walk.len()).chain(0..first) {
                if cut[k] && !run.is_empty() { out.push(std::mem::take(&mut run)); }
                run.push(walk[k]);
            }
            out.push(run);
        }
        Some(out)
    };
    // the way a closed run sets out from its vertex
    let heading = |s: &Brep,(e,along): (EdgeId,bool)| -> Option<V> {
        let e = &s[e];
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        let d = c.tangent(e.t[usize::from(!along)]);
        Some(if along { d } else { d.map(|x| -x) })
    };
    // `a`'s run `ra` and `b`'s `rb` (walked the same way) one curve: from one end to the other,
    // each one's vertices within it on an edge of the other's, where that one is cut (whose, which
    // edge, the point), and each one's edges through the middle on the other's
    let along = |ra: &Walk,rb: &Walk| -> Option<Vec<(usize,EdgeId,V)>> {
        let (a0,b0) = (start(a,ra[0]),start(b,rb[0]));
        if !near(a0,b0) || !near(end(a,ra[ra.len()-1]),end(b,rb[rb.len()-1])) { return None }
        if near(a0,end(a,ra[ra.len()-1])) && heading(a,ra[0]).zip(heading(b,rb[0])).is_some_and(|(p,q)| crate::util::space::dot(p,q) < 0.) {
            return None
        }
        if let ([(ea,_)],[(eb,_)]) = (&ra[..],&rb[..]) { return on_edge(a,ea.index(),middle(b,eb.index())).then(Vec::new) }
        let mut cuts = Vec::new();
        for (side,(s,r),(o,ro)) in [(0,(b,rb),(a,ra)),(1,(a,ra),(b,rb))] {
            for &w in &r[1..] {
                let p = start(s,w);
                let &(e,_) = ro.iter().find(|&&(e,_)| on_edge(o,e.index(),p))?;
                cuts.push((side,e,p));
            }
            if !r.iter().all(|&(e,_)| { let m = middle(s,e.index()); ro.iter().any(|&(f,_)| on_edge(o,f.index(),m)) }) { return None }
        }
        Some(cuts)
    };
    let reversed = |w: &Walk| -> Walk { w.iter().rev().map(|&(e,x)| (e,!x)).collect() };
    // each face of `b` the same as one of `a`: its runs paired with that one's, each walked as `a`'s
    // is, and where either side is to be cut
    let (mut shared_a,mut shared_b) = (std::collections::BTreeSet::new(),std::collections::BTreeSet::new());
    let mut pairs: Vec<(Walk,Walk)> = Vec::new();
    let mut cuts: [BTreeMap<EdgeId,Vec<V>>;2] = Default::default();
    for (i,fa) in a.faces().iter().enumerate() {
        let Some(p) = at(a,fa) else { continue };
        let na = outward(fa,p);
        for (j,fb) in b.faces().iter().enumerate() {
            if shared_b.contains(&j) || plane(fa) != plane(fb) { continue }
            if crate::util::space::dot(na,outward(fb,p)) > if plane(fa) { -1.+part::ALIGNED } else { 0. } { continue }
            if !one_surface(fa,fb) { continue }
            let (Some(ra),Some(rb)) = (runs(a,fa,&corners(b,fb)),runs(b,fb,&corners(a,fa))) else { continue };
            if ra.len() != rb.len() { continue }
            let mut used = vec![false;ra.len()];
            let mut found = Vec::with_capacity(rb.len());
            for r in &rb {
                // the faces facing apart, `b`'s run is most often walked the other way round
                let hit = [reversed(r),r.clone()].into_iter().find_map(|w|
                    (0..ra.len()).filter(|&k| !used[k]).find_map(|k| along(&ra[k],&w).map(|c| (k,c))).map(|(k,c)| (k,w,c)));
                let Some((k,w,c)) = hit else { break };
                used[k] = true;
                found.push((k,w,c));
            }
            if found.len() != rb.len() { continue }
            shared_a.insert(i);
            shared_b.insert(j);
            for (k,w,c) in found {
                for (side,e,p) in c { cuts[side].entry(e).or_default().push(p); }
                pairs.push((ra[k].clone(),w));
            }
            break;
        }
    }
    if shared_a.is_empty() { return None }
    // each side cut where the other has a vertex within a run: then the runs pair edge for edge
    let mut out = a.clone().edit();
    out.give_all(b.given());
    let pieces_a = cut_at(&mut out,&cuts[0],tol)?;
    let cut_b = if cuts[1].is_empty() { (std::borrow::Cow::Borrowed(b),BTreeMap::new()) } else {
        let mut eb = b.clone().edit();
        let pb = cut_at(&mut eb,&cuts[1],tol)?;
        (std::borrow::Cow::Owned(eb.finish()),pb)
    };
    let (b,pieces_b) = (&*cut_b.0,cut_b.1);
    let expand = |w: &Walk,pieces: &BTreeMap<EdgeId,Vec<EdgeId>>| -> Walk {
        w.iter().flat_map(|&(e,x)| {
            let p = pieces.get(&e).map_or_else(|| vec![e],Vec::clone);
            if x { p.into_iter().map(|e| (e,true)).collect::<Vec<_>>() } else { p.into_iter().rev().map(|e| (e,false)).collect() }
        }).collect()
    };
    // each of `b`'s shared edges: `a`'s it is, whether it runs the other way, and whether either was
    // in pieces
    let mut edge_of: BTreeMap<EdgeId,(EdgeId,bool,bool)> = BTreeMap::new();
    for (ra,rb) in &pairs {
        let pieced = ra.len() > 1 || rb.len() > 1;
        let (ra,rb) = (expand(ra,&pieces_a),expand(rb,&pieces_b));
        if ra.len() != rb.len() { return None }
        for (&(ea,xa),&(eb,xb)) in ra.iter().zip(&rb) {
            if !near(end(out.as_brep(),(ea,xa)),end(b,(eb,xb))) { return None }
            edge_of.insert(eb,(ea,xa != xb,pieced));
        }
    }
    // `b`'s vertices: those of a shared edge are `a`'s, the rest its own. A vertex of `b` met by
    // two of `a`'s (two pieces `b` joins, each with its own copy of the point it ends at) makes
    // them one
    let mut vertex_of: BTreeMap<VertexId,VertexId> = BTreeMap::new();
    let mut same = crate::util::union_find::UnionFind::new(out.vertices().len());
    let mut merged = false;
    for (&eb,&(ea,flip,_)) in &edge_of {
        let (vb,va) = (b[eb].v,out[ea].v);
        for k in 0..2 {
            let va = va[if flip { 1-k } else { k }];
            match vertex_of.get(&vb[k]) {
                Some(&w) if same.find(w.index()) != same.find(va.index()) => { same.union(w.index(),va.index()); merged = true; }
                Some(_) => {}
                None => { vertex_of.insert(vb[k],va); }
            }
        }
    }
    if merged {
        out.reindex_edge_vertices(|v| VertexId::new(same.find(v.index())));
        for v in vertex_of.values_mut() { *v = VertexId::new(same.find(v.index())); }
    }
    for (i,v) in b.vertices().iter().enumerate() {
        let vi = VertexId::new(i);
        if !vertex_of.contains_key(&vi) {
            let id = out.copy_vertex(v);
            vertex_of.insert(vi,id);
        }
    }
    // `b`'s edges: a shared one is `a`'s (its tolerance the larger), the rest its own
    let mut new_edge: Vec<EdgeId> = Vec::with_capacity(b.edges().len());
    for (i,e) in b.edges().iter().enumerate() {
        let ei = EdgeId::new(i);
        if let Some(&(ea,..)) = edge_of.get(&ei) {
            out.carry_edge_tol(ea,e);
            new_edge.push(ea);
        } else {
            let id = out.copy_edge(e,e.v.map(|v| vertex_of[&v]));
            new_edge.push(id);
        }
    }
    out.retain_faces(|i,_| !shared_a.contains(&i.index()));
    for (j,f) in b.faces().iter().enumerate() {
        if shared_b.contains(&j) { continue }
        let mut f = f.clone();
        for c in f.loops.iter_mut().flatten() {
            // a use of an edge now `a`'s: its pcurve by its ends (a pcurve read at its own edge's
            // parameter reads another's wrongly), from the other end where that runs the other
            // way, and inverted between them where either was in pieces (a line in the face's
            // parameters along one curve's parameter is none along the other's)
            if let Some(&(_,flip,pieced)) = edge_of.get(&c.edge) {
                if flip || pieced || matches!(c.pcurve,Pcurve::Curve(_)) {
                    let old = &b[c.edge];
                    let (u0,u1) = (c.pcurve.at(old.t[0],old,&f.surface,b.vertices()),c.pcurve.at(old.t[1],old,&f.surface,b.vertices()));
                    let (a,z) = if flip { (u1,u0) } else { (u0,u1) };
                    c.pcurve = match c.pcurve { Pcurve::Line {..} if !pieced => Pcurve::Line {a,b:z},_ => Pcurve::Inverse {a,b:z} };
                    c.reversed ^= flip;
                }
            }
            c.edge = new_edge[c.edge.index()];
        }
        out.face(f);
    }
    Some(super::query::certify_shells(out.finish()))
}

/// **Faces on one plane meeting edge to edge made one** (a `glued` node's feet, `solid::grown`):
/// where two faces of `b` lie on one plane with their material the same side and share an edge,
/// the edge goes and their loops are walked as one face's — the first's surface, each other's
/// uses read onto it, the outer loop first.  Edges and vertices left bounding nothing stay for
/// `Brep::compacted`.  Where the outline passes a vertex twice it is walked as the faces' own loops
/// pass it, round the vertex from one edge left to the next across the edges gone.
pub(crate) fn planes_joined(b: &Brep,tol: Tol) -> Result<Brep,KernelError> {
    let n = b.faces().len();
    let outward = |f: &Face| -> Option<V> {
        let Surface::Plane(fr) = f.surface else { return None };
        Some(if f.reversed { fr.z.map(|x| -x) } else { fr.z })
    };
    let mut users: Vec<Vec<usize>> = vec![Vec::new();b.edges().len()];
    for (i,f) in b.faces().iter().enumerate() {
        for c in f.loops.iter().flatten() { users[c.edge.index()].push(i); }
    }
    // the faces joined, by the first of each
    fn root(of: &mut [usize],i: usize) -> usize { let mut r = i; while of[r] != r { r = of[r]; } of[i] = r; r }
    let mut of: Vec<usize> = (0..n).collect();
    let joined = |i: usize,j: usize| match (outward(&b.faces()[i]),outward(&b.faces()[j])) {
        (Some(p),Some(q)) => crate::util::space::dot(p,q) > 1.-part::ALIGNED && super::ssi::same_within(&b.faces()[i].surface,&b.faces()[j].surface,tol),
        _ => false,
    };
    let mut inside = vec![false;b.edges().len()];
    for (e,u) in users.iter().enumerate() {
        let &[i,j] = &u[..] else { continue };
        if i != j && joined(i,j) {
            let (ri,rj) = (root(&mut of,i),root(&mut of,j));
            of[ri.max(rj)] = ri.min(rj);
            inside[e] = true;
        }
    }
    if !inside.iter().any(|&x| x) { return Ok(b.clone()) }
    let mut groups: BTreeMap<usize,Vec<usize>> = BTreeMap::new();
    for i in 0..n { let r = root(&mut of,i); groups.entry(r).or_default().push(i); }
    let mut out = b.clone().edit();
    let mut gone = vec![false;n];
    let all = b.uses();
    for (&host,group) in groups.iter().filter(|(_,g)| g.len() > 1) {
        let surface = b.faces()[host].surface.clone();
        // the uses left, each by its face, loop and place there
        let left: Vec<(usize,usize,usize)> = group.iter().flat_map(|&fi| b.faces()[fi].loops.iter().enumerate()
            .flat_map(move |(l,lp)| (0..lp.len()).map(move |k| (fi,l,k)))).filter(|&(f,l,k)| !inside[b.faces()[f].loops[l][k].edge.index()]).collect();
        for &fi in group { gone[fi] = fi != host; }
        let read = |(f,l,k): (usize,usize,usize)| {
            let mut c = b.faces()[f].loops[l][k].clone();
            if f != host {
                // read onto the first face's plane: its parameters are another frame's
                let e = &b.edges()[c.edge.index()];
                let at = |t: f64| surface.inverse(e.point(t,b.vertices()));
                c.pcurve = Pcurve::Inverse {a:at(e.t[0]),b:at(e.t[1])};
            }
            c
        };
        // each use followed by the next of its own loop, and across each edge gone by the next of the
        // loop on its other side: round the vertex to the first edge left, so a vertex the outline
        // passes twice is passed as the faces' own loops pass it
        let after = |(f,l,k): (usize,usize,usize)| (f,l,(k+1)%b.faces()[f].loops[l].len());
        let followed = |u: (usize,usize,usize)| {
            let mut n = after(u);
            loop {
                let e = b.faces()[n.0].loops[n.1][n.2].edge;
                if !inside[e.index()] { return n }
                let across = all[e.index()].iter().find(|x| (x.face.index(),x.lp,x.at) != n).expect("an edge of two uses");
                n = after((across.face.index(),across.lp,across.at));
            }
        };
        let mut walked: std::collections::BTreeSet<(usize,usize,usize)> = std::collections::BTreeSet::new();
        let mut loops = Vec::new();
        for &first in &left {
            let mut l = Vec::new();
            let mut u = first;
            while walked.insert(u) {
                l.push(read(u));
                u = followed(u);
            }
            if !l.is_empty() { loops.push(l); }
        }
        let face = Face {loops:Vec::new(),..b.faces()[host].clone()};
        loops.sort_by(|p,q| out.loop_area(&face,q).abs().total_cmp(&out.loop_area(&face,p).abs()));
        out.set_face_loops(FaceId::new(host),loops);
    }
    out.retain_faces(|i,_| !gone[i.index()]);
    Ok(super::query::certify_shells(out.finish()))
}

/// `s`'s edges cut at the points listed against each (on its curve, within its stretch; those
/// within `tol` of one another one): each edge's pieces in order along it, the first keeping its
/// index, and each use of it a use of each piece, its pcurve cut where the edge is (`Editor::cut_edges`).
/// `None` where an edge so listed is a pole.
fn cut_at(s: &mut Editor,cuts: &BTreeMap<EdgeId,Vec<V>>,tol: Tol) -> Option<BTreeMap<EdgeId,Vec<EdgeId>>> {
    let mut at = BTreeMap::new();
    for (&e,ps) in cuts {
        let edge = &s[e];
        let EdgeCurve::Curve(c) = &edge.curve else { return None };
        let mut ts: Vec<f64> = ps.iter().map(|&p| { let t = c.inverse(p); c.period().map_or(t,|period| around(t,edge.t[0],period)) })
            .filter(|&t| t > edge.t[0] && t < edge.t[1]).collect();
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x,y| distance(c.point(*x),c.point(*y)) <= tol.length());
        if ts.is_empty() { continue }
        let points: Vec<(f64,V)> = ts.iter().map(|&t| (t,c.point(t))).collect();
        at.insert(e,points.into_iter().map(|(t,p)| (t,s.vertex(p))).collect());
    }
    Some(s.cut_edges(&at))
}

/// **How deep two solids whose common holds nothing may yet share material, in tolerances of the larger's
/// size**: two faces nearer each other than an edge is taken for lying on a face (`tolerant::ON_CURVE`)
/// are read as one, and what stands between them as nothing. Twice that, so what is said of two in
/// contact does not rest on the last of it.
pub const SHARED: f64 = 2.*super::tolerant::ON_CURVE;

/// How near an edge's crossing with a surface a hair off one of its own is read, in tolerances (#1973).
const SHARP: f64 = 1./64.;

/// One step of the body rule: `solid` combined with `operand` by `op`, to a tolerance of the two's
/// size (never under `floor`, mm), and checked. A node of a solid graph on either side is
/// `graph::combined`'s (#1068 G3), which hands two B-reps here.
pub fn combined(solid: &Brep,operand: &Brep,op: Op,floor: f64) -> Result<Brep,super::KernelError> {
    Ok(combined_known(solid,None,operand,op,floor)?.0)
}

/// **The common of two solids as they stand, asked finer where it is refused** (#1956): `combined` by
/// `Op::Common`, then to a quarter of the tolerance and on, a quarter of the last each time (`ASKED`), as a written step
/// is (`combined_written`), no face of either moved. A gap or an overlap of a few tolerances is read as
/// nothing at one reach and as something at the next; to a finer tolerance it is something at every one.
/// So what is said of an empty one (`SHARED`) holds as it does of the first, whichever answered. Only of
/// operands no looser than this kernel leaves them, and only where every two faces near each other meet
/// in closed form, or a hair apart in branches proved (`near_axis`, #1973): a meeting traced is as long
/// in the tracing each time, and a reach is not what refuses it. Beside two a hair apart a plane's cut is
/// traced again, which is short. The first refusal is the one said.
pub fn common(a: &Brep,b: &Brep) -> Result<Brep,super::KernelError> {
    let tol = Tol::of_size(a.size().max(b.size()),0.);
    let ask = |tol: Tol| combined_reading(a,None,b,Op::Common,tol,false,&std::cell::Cell::new(false)).map(|(c,_)| c);
    let why = match ask(tol) { Ok(c) => return Ok(c),Err(e) => e };
    if !matches!(why.kind,crate::Kind::Failed|crate::Kind::Open) || ![a,b].iter().all(|b| held_within(b,2.*tol.on_curve())) { return Err(why) }
    let boxed = |b: &Brep| -> Vec<Box3> { (0..b.faces().len()).map(|i| super::query::face_box(b,i)).collect() };
    let (ba,bb) = (boxed(a),boxed(b));
    let near = |x: &Box3,y: &Box3| (0..3).all(|k| x.0[k] <= y.1[k]+tol.on_curve() && y.0[k] <= x.1[k]+tol.on_curve());
    let closed = |tol: Tol| {
        let (mut hair,mut cut) = (false,false);
        for (f,x) in a.faces().iter().zip(&ba) { for (g,y) in b.faces().iter().zip(&bb) {
            if !near(x,y) || !matches!(super::ssi::intersect(&f.surface,&g.surface,tol.length()),super::ssi::Ssi::Traced) { continue }
            if matches!(f.surface,Surface::Plane(_)) || matches!(g.surface,Surface::Plane(_)) { cut = true; continue }
            let region = super::meeting::common(*x,*y,tol.sharing());
            if super::near_axis::meeting(&f.surface,&g.surface,region,tol).is_none() { return false }
            hair = true;
        } }
        hair || !cut
    };
    let mut finer = tol;
    for _ in 0..ASKED {
        crate::util::meter::go_on()?;
        finer = Tol::new(finer.length()/FINER);
        if !closed(finer) { break }
        match ask(finer) {
            Ok(c) => return Ok(c),
            Err(e) if e.kind == crate::Kind::Stopped => return Err(e),
            Err(_) => {}
        }
    }
    Err(why)
}

/// How many times `common` asks again of two it was refused.
const ASKED: usize = 3;

/// **`solid` unioned with `operand`, or why not and whether nothing of either lies in the other**: the
/// common of the two read only where the union was refused, and only where it may end otherwise.
/// What parts the two into cells reads no operation (`boolean_known`), so a union refused before one
/// was read is a common refused as it was, not made again (#948: two of a lug's rounds searched for
/// one meeting twice over, eight seconds each, both refused).
pub fn unioned_or_apart(solid: &Brep,operand: &Brep,floor: f64,apart: impl Fn(&Brep) -> bool)
    -> Result<Brep,(KernelError,bool)> {
    let read = std::cell::Cell::new(false);
    let tol = Tol::of_size(solid.size().max(operand.size()),floor);
    combined_reading(solid,None,operand,Op::Union,tol,false,&read).map(|(u,_)| u).map_err(|why| {
        let apart = read.get() && combined(solid,operand,Op::Common,floor).is_ok_and(|c| apart(&c));
        (why,apart)
    })
}

/// **What a Boolean knows of the faces it hands on** (#589), beside its result's faces: each one's
/// box in space where it is a face of an operand carried whole (`Arranged::clear`: nothing of the
/// other met it), and whether it was checked whole as a face of a result before (`Brep::check`).
/// A run of Booleans on one solid (a body's operands, one after another) hands it from each to the
/// next, so a face far from every operand is boxed and checked once, not once an operand.
///
/// And of the operand's faces, where it is several solids taken together (`combined_parts`), the first
/// face of each.
#[derive(Clone,Debug,Default)]
pub struct Known { boxes: Vec<Option<Box3>>,checked: Vec<bool>,parts: Vec<usize> }

impl Known {
    /// Face `fi`'s box, where it is known.
    fn face_box(&self,fi: usize) -> Option<Box3> { self.boxes.get(fi).copied().flatten() }
}

/// `combined`, `solid`'s faces known as `known` says (the last step of a run handed on), and what
/// the result's are.
pub fn combined_known(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,floor: f64)
    -> Result<(Brep,Known),super::KernelError> {
    combined_at(solid,known,operand,op,Tol::of_size(solid.size().max(operand.size()),floor))
}

/// **`solid` combined with several operands at once, each as it would be alone** (#1916): `tool` their
/// faces joined (`Editor::join`), `parts` the first face of each. They stand farther from one another
/// than any reach of an arrangement at `tol` (the caller's to know, `recipe::together`), so nothing of
/// one meets another; what is read of surfaces, which run on past their faces, is read of each part
/// with the faces of the solid it is near alone (`Arrangement::classed`), as each would be combined in
/// its turn. Refused where that cannot be told: the caller's to combine them one after another. `written` as
/// `combined_written` is.
pub(crate) fn combined_parts(solid: &Brep,known: Option<&Known>,tool: &Brep,parts: Vec<usize>,op: Op,tol: Tol,written: bool)
    -> Result<(Brep,Known),KernelError> {
    let known = Known {parts,..known.cloned().unwrap_or_default()};
    combination(solid,Some(&known),tool,op,tol,written,&std::cell::Cell::new(false)).map_err(|e| e.0)
}

/// `combined_known` of an operand a body's statement writes (#836): each of its planar faces all
/// but flush with a plane of the solid moved onto it first (`flush::flushed`), at the tolerance the
/// Boolean is made to, so the two are one plane and leave no sliver. What reads the faces a body
/// makes (a round's fill and cut) is built on them already, and is combined by `combined_known`.
///
/// **Refused, it is asked once more to a finer tolerance** (`FINER`, #1785): a gap of a few tolerances is
/// one the reaches read as nothing in one step and as something in the next, and to a quarter of them
/// it is a gap in every one. The numbers a drawing gives are exact, so it means the finer reading as
/// much as the first. Only where no operand is looser than this kernel's own joining leaves it (an
/// edge says how far off it stands, and is read by that at any tolerance; `held_within`), and none
/// where the caller's own `floor` stands over the size's tolerance; what is built is checked to the
/// finer tolerance (`checked_combination`). A solid touching itself (`Kind::NotManifold`) is not asked
/// again: a touch to the tolerance is a touch. The first refusal is the one said.
///
/// **A face on both boundaries answers to both names** (#1930, `FaceOrigin::others`): the solid's own, and
/// the operand's it is laid on. Where a face of one is on the other's over a part of it, that part is a
/// face of its own. What a round makes (`combined_known`) gives no face it is laid on a name.
pub fn combined_written(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,floor: f64)
    -> Result<(Brep,Known),super::KernelError> {
    let size = solid.size().max(operand.size());
    let tol = Tol::of_size(size,floor);
    let (why,asked) = match written_at(solid,known,operand,op,tol) { Ok(made) => return Ok(made),Err(e) => *e };
    if matches!(why.kind,crate::Kind::Failed|crate::Kind::Open) && tol == Tol::of_size(size,0.)
        && [solid,operand].iter().all(|b| held_within(b,2.*tol.on_curve())) {
        crate::util::meter::go_on()?;
        match written_at(solid,known,operand,op,Tol::new(tol.length()/FINER)) {
            Ok(made) => return Ok(made),
            Err(e) if e.0.kind == crate::Kind::Stopped => return Err(e.0),
            Err(_) => {}
        }
    }
    told_refused(&why,asked,op,tol);
    Err(why)
}

/// By how much finer a written Boolean refused is asked again: a quarter of its tolerance brings a
/// reach of eight to two, under every gap #976's drawings leave.
const FINER: f64 = 4.;

/// Whether every edge and vertex of `b` stands within `reach` of what it bounds, as each says of itself.
fn held_within(b: &Brep,reach: f64) -> bool {
    b.edges().iter().map(|e| e.tol()).chain(b.vertices().iter().map(|v| v.tol())).all(|t| t <= reach)
}

/// Why a Boolean was refused, and the operands it was refused of, as they were put to it.
type Unmade = Box<(KernelError,[Brep;2])>;

/// `combined_written` to `tol`, its faces flushed to it.
fn written_at(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,tol: Tol) -> Result<(Brep,Known),Unmade> {
    // a tube all but tangent to the other's at a seam on it (`flush::tubes_flushed`, #996): a solid
    // so moved is no longer the one its faces' boxes were known for
    let (tubed_solid,tubed) = super::flush::tubes_flushed(solid,operand,tol);
    let (solid,known) = match &tubed_solid { Some(s) => (s,None),None => (solid,known) };
    let operand = tubed.as_ref().unwrap_or(operand);
    let flush = super::flush::flushed_within(solid,operand,tol);
    combination(solid,known,flush.as_ref().unwrap_or(operand),op,tol,true,&std::cell::Cell::new(false))
}

/// A Boolean refused, handed to the context's watch (`Refused`).
fn told_refused(why: &KernelError,operands: [Brep;2],op: Op,tol: Tol) {
    if why.kind != crate::Kind::Stopped {
        crate::util::context::refused(|| Refused {operands,op,tol:tol.length(),why:why.to_string()});
    }
}

/// `combined_known` at `tol`, counted under the context (`Counts::combined`: what a test holds a
/// build's work to, #996: a body's written terms combined once, not once more for each round that
/// reads them).
pub(crate) fn combined_at(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,tol: Tol) -> Result<(Brep,Known),super::KernelError> {
    combined_reading(solid,known,operand,op,tol,false,&std::cell::Cell::new(false))
}

/// `combined_at`, `read` set once any try at it reads the operation (`boolean_known`).
fn combined_reading(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,tol: Tol,written: bool,read: &std::cell::Cell<bool>)
    -> Result<(Brep,Known),super::KernelError> {
    combination(solid,known,operand,op,tol,written,read).map_err(|e| { let (why,asked) = *e; told_refused(&why,asked,op,tol); why })
}

/// `combined_reading`, its refusal told to nobody yet.
fn combination(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,tol: Tol,written: bool,read: &std::cell::Cell<bool>)
    -> Result<(Brep,Known),Unmade> {
    crate::util::context::count(crate::util::context::Count::Combined,1);
    // a face family's wall beside a sheet is put on its own exact net (`fit::beside_sheets`): a
    // round rolled on the wall has its side there, and the two are one surface only so charted
    let (charted,operand) = super::fit::beside_sheets(solid,operand);
    // (what is known of the faces is the solid's as it came: none of one put on its nets, which
    // `on_nets` may hand back borrowed, kept in the solid)
    let (solid,known) = if std::ptr::eq(&*charted,solid) { (solid,known) } else { (&*charted,None) };
    let operand = &*operand;
    with_projection_retry(solid,operand,|| checked_combination(solid,known,operand,op,tol,written,read))
        .map_err(|why| Box::new((why,[solid.clone(),operand.clone()])))
}

/// **A Boolean refused, as it was asked** (`Context::watching`): its operands, the meetings each
/// gives with it, the operation, its tolerance and why.
#[derive(Clone,Debug)]
pub struct Refused { pub operands: [Brep;2],pub op: Op,pub tol: f64,pub why: String }

impl Refused {
    /// The Boolean made again of the same operands to the same tolerance.
    pub fn replay(&self) -> Result<Brep,KernelError> {
        Ok(crate::util::warm::fresh(|| combined_at(&self.operands[0],None,&self.operands[1],self.op,Tol::new(self.tol)))?.0)
    }
}

// A locally certified step says nothing about a complete arrangement.
// Retry a failed automatic Boolean from its immutable inputs, including
// the final topology check. Explicit modes remain reproducible. Never
// reset the caller's working budget or retry a stopped operation.
fn with_projection_retry<T>(a: &Brep,b: &Brep,build: impl Fn() -> Result<T,KernelError>) -> Result<T,KernelError> {
    let first = build();
    if first.as_ref().is_err_and(|e| e.kind != crate::Kind::Stopped)
        && crate::util::context::continuation_override().is_none()
        && a.faces().iter().chain(b.faces()).any(|f| crate::meeting::continuation::dense_sheet(&f.surface)) {
        crate::util::meter::go_on()?;
        return crate::util::context::current().certifying_intersections(false).run(build)
    }
    first
}

fn checked_combination(solid: &Brep,known: Option<&Known>,operand: &Brep,op: Op,tol: Tol,written: bool,read: &std::cell::Cell<bool>)
    -> Result<(Brep,Known),KernelError> {
    let (mut out,mut known) = boolean_known(solid,known,operand,op,tol,written,read)?;
    // material touching itself along a line (two rounds of separate statements meeting where the
    // body they each read leaves them so, #218): each such edge held twice, a solid's boundary
    // pinched there
    if let Err(e) = out.check_settled(tol.checked(),&known.checked) {
        if e.kind != super::Kind::NotManifold || !matches!(out.unpinched(),Ok(n) if n > 0) { return Err(e.during("check")) }
        out.check(tol.checked()).map_err(|e| e.during("check"))?;
        // its edges split: nothing of it is handed on
        known.boxes.clear();
    }
    known.checked = vec![true;out.faces().len()];
    Ok((out,known))
}

/// `a` combined with `b` by `op`, to `tol` (a length).
pub fn boolean(a: &Brep,b: &Brep,op: Op,tol: f64) -> Result<Brep,KernelError> {
    with_projection_retry(a,b,|| Ok(boolean_known(a,None,b,op,Tol::new(tol),false,&std::cell::Cell::new(false))?.0))
}

/// `boolean`, `a`'s faces known as `known` says, and what the result's are (`Known`): the boxes
/// of those carried whole, and which of them were checked (`a`'s that were). `read` is set where the
/// operation is first read: whatever is refused before is refused of any other alike. A face of both
/// takes both names where the operand is `written` (`combined_written`).
fn boolean_known(a: &Brep,known: Option<&Known>,b: &Brep,op: Op,tol: Tol,written: bool,read: &std::cell::Cell<bool>)
    -> Result<(Brep,Known),KernelError> {
    // touches laid as edges, so the complex is split along them as any arrangement is, and every
    // meeting's edge taken back out of the result where a face is kept on both sides of it (`heal`)
    let Arranged {solids,located,pool,out,met,merged,pieces,clear,surfaces,given,osculating,meets} = arrange(&[a,b],known,&[],tol)
        .map_err(|e| e.during("arrangement"))?;
    // the faces of the complex the two part space into (#735 A4): every piece but those with no
    // inside and those a coincident piece of A stands for, each with what it is known by — its box
    // and whether it was checked, for a face carried whole — and whether each of its sides, behind
    // it and in front of it, lies in A and in B
    let mut faces: Vec<Face> = Vec::new();
    let mut origins: Vec<Vec<Origin>> = Vec::new();
    let mut member: Vec<[[bool;2];2]> = Vec::new();
    let mut meta: Vec<(Option<Box3>,bool)> = Vec::new();
    let twins = twins(&solids,&pieces,(&out,&merged),&pool,tol);
    // a face of the other on the surface of `(s, fi)` holding `p`
    let partner = |s: Side,fi: usize,p: V| surfaces.holding(&solids,&located[s.other()],(s,fi),s.other(),p).next();
    // each piece not clear of the other solid, nor one with a twin, placed against it by a point
    // inside the piece, on every core: the first of its inner points not on the other's boundary (a
    // piece may touch it tangentially), or one on it where the other has a face on this surface (or,
    // every point of it within the tolerance of a face it is no part of, the side of that face it
    // stands on, `Located::side_of_boundary`). None for a piece with no inside
    let numbered: Vec<usize> = (0..pieces.len()).collect();
    let placed = crate::util::par::over(PLACED,&numbered,|&at| {
        let (s,fi,ref piece) = pieces[at];
        if clear[s][fi] || twins.contains_key(&at) { return None }
        let theirs = &located[s.other()];
        let mut inner = reading::inside(piece,&solids[s].faces()[fi],&out,&pool).map(|q| q.point()).peekable();
        let &first = inner.peek()?;
        let on = |p: V| partner(s,fi,p).is_some();
        let mut read = Vec::new();
        Some(inner.map(|p| (p,if on(p) { Place::On } else { theirs.solid_place(p) }))
            .find(|&(p,place)| { read.push(p); place != Place::On || on(p) })
            .or_else(|| read.iter().filter_map(|&p| theirs.side_of_boundary(p).map(|(side,off)| (p,side,off)))
                .filter(|s| s.2 >= super::tolerant::SIDED*tol.length()).max_by(|a,b| a.2.total_cmp(&b.2)).map(|(p,side,_)| (p,side)))
            .or_else(|| side_of_meeting(piece,(s,fi),&located,(&out,&pool),&meets).map(|side| (first,side)))
            .unwrap_or((first,Place::On)))
    });
    for (at,((s,fi,piece),placed)) in pieces.into_iter().zip(placed).enumerate() {
        let f = &solids[s].faces()[fi];
        let twin = twins.get(&at);
        if s != Side::A && twin.is_some() { continue }
        let other = s.other();
        // the piece's own solid lies behind it; the other on both sides (`[true; 2]`), neither, or
        // — a piece on a face of the other — behind it where the two face the same way
        let mut add = |mut face: Face,theirs: [bool;2],box_: Option<Box3>,checked: bool,partner: Option<(usize,bool)>| {
            let mut m = [[false;2];2];
            for k in 0..2 { m[k][s.0] = k == 0; m[k][other.0] = theirs[k]; }
            let mut from = vec![Origin {operand:s.0,face:fi,alike:true}];
            if let Some((g,alike)) = partner {
                if written { face.name.answer_to(&solids[other].faces()[g].name); }
                from.push(Origin {operand:other.0,face:g,alike});
            }
            faces.push(face);
            origins.push(from);
            member.push(m);
            meta.push((box_,checked));
        };
        if let Some(&(g,alike)) = twin {
            add(piece_face(f,&piece,false),[alike,!alike],None,false,Some((g,alike)));
            continue
        }
        // a face clear of the other solid is one piece, whole and outside it: no point of it need
        // be placed (a large solid's faces far from a small one, the most of them, #589)
        if clear[s][fi] {
            add(piece_face(f,&piece,false),[false;2],Some(located[s].face_box(fi)),
                s == Side::A && known.is_some_and(|k| k.checked.get(fi) == Some(&true)),None);
            continue
        }
        // a piece with no inside bounds nothing: the sliver a surface touching the other solid
        // along an edge of it cuts off there (#721 X6), dropped — merged into its edge (#735 A3);
        // whether what is left closes is the result's check
        let Some((p,place)) = placed else { continue };
        match place {
            Place::In => add(piece_face(f,&piece,false),[true;2],None,false,None),
            Place::Out => add(piece_face(f,&piece,false),[false;2],None,false,None),
            Place::On => {
                // on a face of the other on the same surface: one face of the complex, A's piece
                // standing for both, the other's material behind it where the two face the same way
                let Some(g) = partner(s,fi,p) else {
                    // every point read inside the piece on the other's boundary, and on no face of
                    // the other's on its surface: a contact the arrangement did not cut it along
                    let named = |f: &Face| match f.name.is_empty() {
                        true => format!("a {}",f.surface.kind()),
                        false => format!("`{}` (a {})",f.name,f.surface.kind()),
                    };
                    let near: Vec<String> = solids[other].faces().iter().enumerate()
                        .filter(|&(g,h)| h.surface.implicit(p).abs() <= tol.length() && located[other].face_place(g,p) != Place::Out)
                        .map(|(_,h)| named(h)).collect();
                    let near = if near.is_empty() { "the other solid's boundary".to_string() } else { near.join(" and ") };
                    return Err(KernelError::failed(format!("a piece of {} touches {near} at {p:?} along no face of either: \
                        move the one off the other's face, or into it",named(f))).at(Witness::Point(p)).during("selection"))
                };
                if s != Side::A { continue }
                let alike = facing_alike(f,&solids[other].faces()[g],p);
                add(piece_face(f,&piece,false),[alike,!alike],None,false,Some((g,alike)));
            }
        }
    }
    let value = |m: [bool;2]| match op { Op::Union => m[0] || m[1],Op::Cut => m[0] && !m[1],Op::Common => m[0] && m[1] };
    // **the operation a selection of the complex's cells** (#735 A4): each shell kept as the
    // operation keeps its sides, which agree round it; its boundary the result, touching itself
    // where kept cells meet along an edge across cells not kept, each wedge there its own edge
    let n = faces.len();
    let sources: Vec<FaceSource> = origins.iter().map(|o| match o.as_slice() {
        [a,b,..] => FaceSource::Coincident {a:(a.operand,FaceId::new(a.face)),b:(b.operand,FaceId::new(b.face))},
        [a] => FaceSource::From {operand:a.operand,face:FaceId::new(a.face)},
        [] => FaceSource::Primitive,
    }).collect();
    let (working,standing) = working_brep(&out,&pool,faces,given);
    // (of the edges a meeting alone laid, each in no closed form is a branch proved, #1973)
    let proved = meets.keys().map(|&e| e as usize)
        .filter(|&e| matches!(out[e].curve,EdgeCurve::Curve(Curve::Traced(_) | Curve::BSpline(_)))).collect();
    let c = Complex::crossed(working,origins,tol,&proved).map_err(|e| blamed(e,&osculating).during("arrangement"))?;
    let mut keep: Vec<Option<bool>> = vec![None;c.shells.len()];
    read.set(true);
    for f in 0..n {
        for k in 0..2 {
            let v = value(member[f][k]);
            match keep[c.shell_sides[f][k]] {
                None => keep[c.shell_sides[f][k]] = Some(v),
                // a shell is one cell's side: kept and dropped at once, the complex has joined two
                // cells the operation tells apart, round an edge whose faces it ordered wrongly
                Some(w) if w != v => {
                    if super::debug() {
                        // (each join of a kept and a dropped side round an edge: where it lies,
                        // and the operands' faces the two sides belong to)
                        let joins = c.joins.clone();
                        let side = |x: usize| value(member[x/2][x%2]);
                        let name = |x: usize| format!("{}{}{}",["A","B"][c.origins[x/2][0].operand],c.origins[x/2][0].face,["-","+"][x%2]);
                        for (e,x,y) in joins {
                            if side(x) == side(y) { continue }
                            let mid = match &c.b.edges()[e].curve {
                                EdgeCurve::Curve(cv) => cv.point(0.5*(c.b.edges()[e].t[0]+c.b.edges()[e].t[1])),
                                EdgeCurve::Degenerate => [f64::NAN;3],
                            };
                            let round: Vec<String> = c.radial[e].iter().map(|u| format!("{}{}:{:?}",["A","B"][c.origins[u.face][0].operand],
                                c.origins[u.face][0].face,member[u.face].map(value))).collect();
                            let ends = c.b.edges()[e].v.map(|v| c.b.vertices()[v.index()].p);
                            eprintln!("brep: edge {e} ({} uses, met {}) joins {} (face {}, kept {}) to {} (face {}, kept {}), from {:?} by {mid:?} to {:?}; round it {}",
                                c.radial[e].len(),c.met[e],name(x),x/2,side(x),name(y),y/2,side(y),ends[0],ends[1],round.join(" "));
                        }
                        // (each face a join names, read on a grid of its parameters: how many of its
                        // points lie in the other operand and how many out, and one of each)
                        let joined: std::collections::BTreeSet<usize> = c.joins.iter()
                            .filter(|&&(_,x,y)| side(x) != side(y)).flat_map(|&(_,x,y)| [x/2,y/2]).collect();
                        let cl = Located::within(&c.b,tol);
                        for g in joined {
                            let other = if c.origins[g][0].operand == 0 { Side::B } else { Side::A };
                            let [[u0,v0],[u1,v1]] = cl.parameter_box(g);
                            let (mut ins,mut outs): (Vec<V>,Vec<V>) = (Vec::new(),Vec::new());
                            for i in 0..24 { for j in 0..24 {
                                let uv = [u0+(u1-u0)*(i as f64+0.5)/24.,v0+(v1-v0)*(j as f64+0.5)/24.];
                                let p = c.b.faces()[g].surface.point(uv);
                                if cl.face_place(g,p) != Place::In { continue }
                                match located[other].solid_place(p) { Place::In => ins.push(p),Place::Out => outs.push(p),Place::On => {} }
                            } }
                            eprintln!("brep: face {g} ({}): {} of its points in the other, {} out; e.g. in {:?}, out {:?}",name(2*g),
                                ins.len(),outs.len(),ins.first(),outs.first());
                            // (where both: the in and out points nearest each other, a few of
                            // them, apart over the stretch the missing cut runs)
                            let mut pairs: Vec<(f64,V,V)> = ins.iter().flat_map(|&p| outs.iter().map(move |&q| (distance(p,q),p,q))).collect();
                            pairs.sort_by(|x,y| x.0.total_cmp(&y.0));
                            let mut said: Vec<V> = Vec::new();
                            for (d,p,q) in pairs {
                                if said.iter().any(|&s| distance(s,p) < 0.05) { continue }
                                eprintln!("brep:   in {p:?} beside out {q:?}, {d:.1e} apart");
                                said.push(p);
                                if said.len() == 6 { break }
                            }
                        }
                    }
                    let f = &c.b.faces()[f];
                    let joined = KernelError::failed(format!("a shell of the arrangement is kept on one side of a {}{} and dropped on another: \
                        two of its cells joined round an edge",f.surface.kind(),if f.name.is_empty() { String::new() } else { format!(" (`{}`)",f.name) }));
                    return Err(blamed(joined,&osculating).during("selection"))
                }
                _ => {}
            }
        }
    }
    let parts = c.select_parts(&|k| keep[k] == Some(true));
    let mut handed = Known::default();
    let mut kept: Vec<Face> = Vec::new();
    let mut history: Vec<FaceSource> = Vec::new();
    // each edge a meeting laid, as the edge it is: itself, or for a twin the edge it is a twin of
    let mut laid: Vec<Option<u32>> = (0..out.len()).map(|e| met[e].then_some(e as u32)).collect();
    let twins: Vec<Option<u32>> = parts.twin_of.iter().map(|&e| laid[e]).collect();
    laid.extend(twins);
    let mut edges = out;
    edges.extend(parts.twins.into_iter().map(|e| {
        let gap = e.tol();
        let source = (gap > 0.).then(|| e.clone());
        WEdge {curve:e.curve,t:e.t,v:e.v.map(VertexId::raw),gap,source,witness:None}
    }));
    // a face given an edge of its own where the result touches itself is not the face it was: its
    // box is read again
    for (f,face,touched) in parts.faces {
        handed.boxes.push(if touched { None } else { meta[f].0 });
        handed.checked.push(meta[f].1);
        kept.push(face);
        history.push(sources[f].clone());
    }
    let given = c.b.given().to_vec();
    Ok((healed(&edges,&pool,kept,history,&laid,&mut handed,given,&standing),handed))
}

/// **The side of the other solid a piece leaves the edges it meets that solid along on** (#1956): a strip of a
/// face a few tolerances wide beside where two surfaces cross at a hair's angle — two balls of one radius, their
/// centres a micrometre apart, cross at 1e-7 of a radian — stands off the other by less than any point is read
/// to, and yet on one side of it, for the two cross along that edge and at no point of the piece. The way into
/// the piece from the middle of each edge a meeting with the other's face laid (`Arranged::meets`) leads out
/// of that face's material or into it. `None` where no such edge bounds the piece, two say otherwise, or the
/// two surfaces are nearer one way there than rounding tells (`TURNED`).
fn side_of_meeting(piece: &[Vec<Half>],(s,fi): (Side,usize),located: &Sides<Located>,
    (out,pool): (&[WEdge],&Pool),meets: &BTreeMap<u32,Two>) -> Option<Place> {
    let o = s.other();
    let mut side = None;
    for h in piece.iter().flatten() {
        let Some((k,two)) = meets.get(&h.edge).and_then(|two| Some((two.holds(s,fi)?,two))) else { continue };
        let EdgeCurve::Curve(c) = &out[h.edge as usize].curve else { continue };
        let t = param(h,out,0.5);
        let p = out[h.edge as usize].point(t,pool);
        // the material of a face lies on the left of its outline, seen from outside
        let along = scale(crate::util::space::unit(c.tangent(t)),if h.along { 1. } else { -1. });
        let into = crate::util::space::cross(located[s].outward(fi,p)?,along);
        let rate = dot(into,located[o].outward(two.f[1-k],p)?);
        if !(rate.abs() > TURNED) { return None }
        let found = if rate > 0. { Place::Out } else { Place::In };
        if *side.get_or_insert(found) != found { return None }
    }
    side
}

/// `faces` as one boundary over `edges` (`assemble`), the meetings that part nothing healed out
/// first (`heal`, each face's provenance `history`, each edge's meeting `laid`), a loop a healed
/// meeting parted in two given the one enclosing the other as its outer, and a loop through a pole
/// closed along it (`Editor::close_poles`).
fn healed(edges: &[WEdge],pool: &Pool,mut faces: Vec<Face>,mut history: Vec<FaceSource>,laid: &[Option<u32>],handed: &mut Known,
    given: Vec<Given>,standing: &Readings) -> Brep {
    let parted = heal(&mut faces,handed,&mut history,laid);
    let (mut result,loose,mut standing) = assemble(edges,pool,faces,standing);
    // (what is known of its surfaces' meetings, where a face of it still lies on the first)
    let kept_given = given_on(given,result.faces());
    result.set_given(kept_given);
    result.set_history(history);
    outer_first(&mut result,&parted);
    // a loop through a pole of its surface, a meeting arriving there, closed along it (#797)
    result.close_poles_to(pool.tol.length());
    // (the loose edges ending there measured again, their pcurves' ends seated on the pole's row)
    result.measure_merged_at_poles(&loose,pool.tol.length(),&mut standing);
    super::query::certify_shells(result.finish())
}

/// **A selection's meetings taken back out of its result where they part nothing** (#735): an edge
/// a meeting laid (`laid`, each such edge as itself, a twin as the edge it twins) is no edge of the
/// result where one face of an operand (`history`, each kept face's source) is kept on both sides
/// of it, answering to the same names — a touch along the face, or another operand's surface crossing
/// it where none of that operand is kept — the face's pieces either side joined again across it, and a slit it leaves
/// inside the face (both its sides one face's) closed: the result is the manifold B-rep it would
/// be had the meeting never been laid, its faces whole and touching where they touch. A meeting
/// bounding a face kept on one side only is an edge of the result, as any edge between two of its
/// faces is; an operand's own edge (a seam) is never taken out. The faces gone (joined into another)
/// are dropped with their history and what is known of them; the faces whose loops were parted are
/// returned (by their places after the drop), each loop's outer one for the caller to read again.
fn heal(faces: &mut Vec<Face>,handed: &mut Known,history: &mut Vec<FaceSource>,laid: &[Option<u32>]) -> Vec<usize> {
    let laid_by = |e: EdgeId| laid.get(e.index()).copied().flatten();
    let mut gone = vec![false;faces.len()];
    let mut parted = vec![false;faces.len()];
    loop {
        // the uses of each laid edge by each operand's face: (face, loop, place)
        let mut uses: BTreeMap<(u32,(usize,FaceId),&[FaceOrigin]),Vec<(usize,usize,usize)>> = BTreeMap::new();
        for (f,face) in faces.iter().enumerate() {
            if gone[f] { continue }
            let Some(key) = history[f].origin_key() else { continue };
            for (l,lp) in face.loops.iter().enumerate() {
                for (k,c) in lp.iter().enumerate() {
                    if let Some(t) = laid_by(c.edge) { uses.entry((t,key,face.name.others())).or_default().push((f,l,k)); }
                }
            }
        }
        let Some(&[(fa,la,ia),(fb,lb,ib)]) = uses.values().find(|u| u.len() == 2 && faces[u[0].0].reversed == faces[u[1].0].reversed)
            .map(|u| &u[..]) else { break };
        // the two loops spliced where the edge was: one runs on into the other past it
        let la_loop = faces[fa].loops[la].clone();
        if (fa,la) == (fb,lb) {
            // one loop through both sides of it: parted into the stretch between and the rest
            let (i,j) = (ia.min(ib),ia.max(ib));
            let inner: Vec<Coedge> = la_loop[i+1..j].to_vec();
            let rest: Vec<Coedge> = la_loop[j+1..].iter().chain(&la_loop[..i]).cloned().collect();
            let face = &mut faces[fa];
            face.loops.remove(la);
            for l in [rest,inner] { if !l.is_empty() { face.loops.push(l) } }
            parted[fa] = true;
        } else {
            let lb_loop = faces[fb].loops[lb].clone();
            let joined: Vec<Coedge> = la_loop[..ia].iter().chain(&lb_loop[ib+1..]).chain(&lb_loop[..ib]).chain(&la_loop[ia+1..]).cloned().collect();
            // two loops of the edge alone (a hole's rim and the disc closing it) leave no loop:
            // both go, and which loop is outer is read again
            let empty = joined.is_empty();
            if fa == fb {
                let face = &mut faces[fa];
                face.loops[la] = joined;
                face.loops.remove(lb);
            } else {
                let mut others: Vec<Vec<Coedge>> = std::mem::take(&mut faces[fb].loops);
                others.remove(lb);
                faces[fa].loops[la] = joined;
                faces[fa].loops.extend(others);
                gone[fb] = true;
                parted[fa] |= parted[fb];
            }
            if empty { faces[fa].loops.retain(|l| !l.is_empty()); parted[fa] = true; }
        }
        if let Some(b) = handed.boxes.get_mut(fa) { *b = None }
        if let Some(c) = handed.checked.get_mut(fa) { *c = false }
    }
    // a laid edge left between two faces of different operands: one edge, its twin given up
    let mut left: BTreeMap<u32,Vec<(usize,usize,usize)>> = BTreeMap::new();
    for (f,face) in faces.iter().enumerate() {
        if gone[f] { continue }
        for (l,lp) in face.loops.iter().enumerate() {
            for (k,c) in lp.iter().enumerate() { if let Some(t) = laid_by(c.edge) { left.entry(t).or_default().push((f,l,k)); } }
        }
    }
    for u in left.values() {
        if let [(fa,la,ia),(fb,lb,ib)] = u[..] {
            let e = faces[fa].loops[la][ia].edge.min(faces[fb].loops[lb][ib].edge);
            faces[fa].loops[la][ia].edge = e;
            faces[fb].loops[lb][ib].edge = e;
        }
    }
    let mut out = Vec::new();
    let mut k = 0;
    for f in 0..faces.len() {
        if gone[f] { continue }
        if parted[f] { out.push(k) }
        k += 1;
    }
    fn kept<T>(v: &mut Vec<T>,gone: &[bool]) { let mut i = 0; v.retain(|_| { i += 1; !gone[i-1] }); }
    kept(faces,&gone);
    kept(history,&gone);
    if handed.boxes.len() == gone.len() { kept(&mut handed.boxes,&gone) }
    if handed.checked.len() == gone.len() { kept(&mut handed.checked,&gone) }
    out
}

impl WEdge {
    /// How far off its edge a use's pcurve may stand where a curve was merged into it: as far as that
    /// curve, or the tolerance where it stood nearer, and a vertex's tolerance
    /// (`Editor::measure_merged`).
    fn merged_bar(&self,tol: Tol) -> Option<f64> { self.witness.is_some().then(|| self.gap.max(tol.length())+tol.length()) }
    /// The bar an edge is measured on its faces again to, where it may stand farther off them than is
    /// written: merged into (`merged_bar`), or a loose edge's piece, or one ending at a loose edge's
    /// vertex, by what the edge was measured and what its ends stand off their vertices, both ways.
    fn bar(&self,pool: &Pool,at: &[f64]) -> Option<f64> {
        let tol = pool.tol.length();
        let ends = match &self.curve {
            EdgeCurve::Curve(c) => (0..2).map(|k| distance(c.point(self.t[k]),pool.pts[self.v[k] as usize])).fold(0.,f64::max),
            EdgeCurve::Degenerate => 0.,
        };
        let own = self.source.as_ref().map_or(0.,|e| e.tol())+ends+self.v.iter().map(|&v| at[v as usize]).fold(0.,f64::max);
        let loose = (own > tol).then_some(own+tol);
        match (self.merged_bar(pool.tol),loose) { (Some(a),Some(b)) => Some(a.max(b)),(a,b) => a.or(b) }
    }
}

/// The least sine of the angle two faces meet at for a loose edge's crossing to be taken onto their
/// meeting from as far as the edge was measured off (`loose_reach`): there ten times that gap along
/// them. Leaning less, where the three meet is not said by what was measured, and is refused by name.
const LEANING: f64 = 0.1;

/// What part of a face's area a use's integral is settled to, a tolerance over the solid's size of it:
/// the measuring's own bar (`props::integrated`), which a face's pieces add up to it within.
const MEASURED: f64 = 1e-4;
/// How near a face's area and its pieces' are read to be compared, over what their outlines may differ
/// by (`Arrangement::adding_up`).
const READ_TO: f64 = 1e-3;

/// How many gaps from a loose edge's vertex the ways round it are read: the gap turns one by no more
/// than an eighth there.
const CLEAR_OF: f64 = 8.;

/// **A loose edge crossing a surface within its gap of its own vertex on that surface crosses it
/// there** (#993): the root `(t, q)` of `e`'s curve `c` on `surface`, or the vertex, where the curve
/// ends off it and the root stands off it by no more than that gap reaches at the angle they cross
/// at. Each edge a file ends at one vertex ends off it by its own gap: a cut through the vertex met
/// every one of them at a corner of its own.
fn at_loose_vertex(e: &super::topo::Edge,vertices: &[super::topo::Vertex],c: &Curve,surface: &Surface,(t,q): (f64,V),tol: Tol) -> (f64,V) {
    if e.tol() <= tol.length() { return (t,q) }
    (0..2).find_map(|k| {
        let p = vertices[e.v[k].index()].p;
        let gap = distance(c.point(e.t[k]),p);
        if gap <= tol.length() || surface.implicit(p).abs() > tol.on_curve() { return None }
        let (g,d) = (surface.gradient(p),c.tangent(e.t[k]));
        let sine = (dot(g,d)/(norm(g)*norm(d))).abs();
        // (the end itself, and from it to the surface)
        (sine >= LEANING && distance(q,p) <= gap+gap/sine).then_some((e.t[k],p))
    }).unwrap_or((t,q))
}

/// How far from two faces' meeting, the sine of whose angle is `sine`, a crossing of an edge measured
/// `own` off its own face may stand: off one face by that much is that over the sine along the other,
/// as `Tol::on_meeting` has it for the tolerance. An edge on its faces has the tolerance's alone.
fn loose_reach(own: f64,sine: f64,tol: Tol) -> f64 {
    if own > tol.length() && sine >= LEANING { own/sine } else { own }
}

/// Whether the whole of a traced curve lies on another, as one march's reading of a meeting's stretch
/// does on another's that ran farther.
fn runs_along(c: &Curve,on: &Curve,tol: Tol) -> bool {
    super::geom::curve_domain(c).is_some_and(|[t0,t1]| (0..=16).all(|k| {
        let p = c.point(t0+(t1-t0)*k as f64/16.);
        on.passes(p,tol.on_curve())
    }))
}

/// How far the loosest edge of an operand ending at each vertex was measured off its faces: what an
/// edge ending there may run off a face by.
fn loose_at(out: &[WEdge],pool: &Pool) -> Vec<f64> {
    let mut at = vec![0_f64;pool.pts.len()];
    for w in out { if let Some(e) = &w.source { if e.tol() > pool.tol.length() { for v in w.v { at[v as usize] = at[v as usize].max(e.tol()); } } } }
    at
}

/// Add working edge `w` between vertices `v` to `ed`, carrying any operand edge tolerance and
/// measuring its merge witness and end-to-vertex gaps above `floor` (`pool.tol`).
fn add_wedge(ed: &mut Editor,w: &WEdge,v: [VertexId;2],floor: f64) -> EdgeId {
    let id = ed.edge(w.curve.clone(),w.t,v);
    if let Some(ref src) = w.source { if src.tol() > floor { ed.carry_edge_tol(id,src); } }
    if let Some((t,p)) = w.witness { ed.measure_edge_against_point(id,t,p,floor); }
    ed.measure_edge_ends(id,floor);
    id
}

/// `faces` as one boundary, their edges `out` and their vertices `pool`'s, numbered as there: what
/// a complex of the arrangement is built on; and what its edges were read to stand off its faces.
fn working_brep(out: &[WEdge],pool: &Pool,faces: Vec<Face>,given: Vec<Given>) -> (Brep,Readings) {
    let mut ed = Brep::editor();
    for i in 0..pool.pts.len() { ed.copy_vertex(&pool.vertex(i)); }
    for w in out { add_wedge(&mut ed,w,w.v.map(VertexId),pool.tol.length()); }
    for f in faces { ed.face(f); }
    let (at,mut standing) = (loose_at(out,pool),Readings::default());
    ed.measure_merged(&out.iter().enumerate().filter_map(|(i,w)| Some((EdgeId::new(i),w.bar(pool,&at)?))).collect(),pool.tol.length(),&mut standing);
    ed.set_given(given);
    (ed.finish(),standing)
}

/// **Two pieces of two operands' faces round the same edges, no farther apart than those edges
/// were merged at, are one piece** though their surfaces are two: a corner of a plane lapping the
/// line a round leaves it along by a micrometre, and what its walls cut off the round there, part
/// by a hundredth of a millionth, and their sides, merged two and two, are the one's as much as the
/// other's.  A cell between them would have no thickness, and no order round its edges.  Each such
/// piece by its place among `pieces`, with the face its twin is of and whether the two face the
/// same way.  Asked only of pieces with an edge a curve was merged into: a shallow cap over a face,
/// round the one curve the two meet in, is a cell.
fn twins(solids: &Sides<&Brep>,pieces: &[(Side,usize,Vec<Vec<Half>>)],(out,merged): (&[WEdge],&[bool]),pool: &Pool,tol: Tol) -> BTreeMap<usize,(usize,bool)> {
    let edges = |k: usize| pieces[k].2.iter().flatten().map(|h| h.edge).collect::<BTreeSet<u32>>();
    let merged = |k: usize| pieces[k].2.iter().flatten().any(|h| merged[h.edge as usize]);
    let mut round: BTreeMap<BTreeSet<u32>,[Vec<usize>;2]> = BTreeMap::new();
    for k in (0..pieces.len()).filter(|&k| merged(k)) { round.entry(edges(k)).or_default()[pieces[k].0.0].push(k) }
    let mut found = BTreeMap::new();
    for [ours,theirs] in round.values() {
        let (&[i],&[j]) = (&ours[..],&theirs[..]) else { continue };
        let (f,g) = (&solids[pieces[i].0].faces()[pieces[i].1],&solids[pieces[j].0].faces()[pieces[j].1]);
        let mut inner = reading::inside(&pieces[i].2,f,out,pool).map(|q| q.point()).peekable();
        let Some(&p) = inner.peek() else { continue };
        if !inner.all(|p| distance(g.surface.point(g.surface.inverse(p)),p) <= tol.on_curve()) { continue }
        let alike = facing_alike(f,g,p);
        found.insert(i,(pieces[j].1,alike));
        found.insert(j,(pieces[i].1,alike));
    }
    found
}

/// Whether two faces on one surface at `p` face the same way (their material normals agree).
fn facing_alike(f: &Face,g: &Face,p: V) -> bool {
    let normal = |face: &Face| {
        let n = face.surface.normal_raw(face.surface.inverse(p));
        if face.reversed { crate::util::space::scale(n,-1.) } else { n }
    };
    crate::util::space::dot(normal(f),normal(g)) > 0.
}


/// **The cell complex any number of solids and sheets part space into** (#735 A4): every face of
/// every operand split by all the others at once, through one set of pooled vertices and merged
/// edges (A3's one place), each piece a face of the complex — but a piece with no inside, the
/// sliver a surface touching another only along an edge of it cuts off, merged into that edge; and
/// where pieces of several operands lie on one surface over one region, the lowest operand's piece
/// standing for all, each named among its origins with whether it faces the same way. Nothing is
/// kept or dropped by any operation: that is a selection over it (`selected`, `Complex::select`).
pub fn arrangement(operands: &[&Brep],tol: f64) -> Result<Complex,KernelError> {
    arranged(operands,&[],0,Tol::new(tol))
}

/// **The cell complex solids part a domain into** (`arrangement`, its first operand the domain):
/// every piece of the others lying outside the domain left out, so the complex's bounded cells
/// are the domain's, each bounded by the domain's faces and the others' pieces within it (#721's
/// X6: a box holding a sweep, split by the sweep's candidate surfaces at once).
pub fn arrangement_within(domain: &Brep,operands: &[&Brep],tol: f64) -> Result<Complex,KernelError> {
    let tol = Tol::new(tol);
    arrangement_reached(domain,None,operands,&[],tol)
}

/// The meetings of `given` a face of `faces` still lies on the first surface of (a canal cut away
/// gives nothing more): what a boundary built from those faces hands on.
pub(crate) fn given_on(given: Vec<Given>,faces: &[Face]) -> Vec<Given> {
    given.into_iter().filter(|g| faces.iter().any(|f| same_surface(&f.surface,&g.surfaces[0]))).collect()
}

/// **`arrangement_within`, with meetings given** (#810): the domain split by the operands at once,
/// each pair of surfaces a `Given` names met in the curves it gives, with no search.
pub fn arrangement_given(domain: &Brep,operands: &[&Brep],given: &[Given],tol: f64) -> Result<Complex,KernelError> {
    let tol = Tol::new(tol);
    arrangement_reached(domain,None,operands,given,tol)
}

/// **`arrangement_given`, the operands met within `reach` alone where there is one** (#847): the
/// domain parted by `reach`'s boundary too — the complex's operand 1, the operands after it 2 on —
/// and every piece of those lying outside `reach` left out, as every piece outside the domain is.
/// So the domain's cells outside `reach` are parted by nothing but its boundary, and what lies there
/// (a blank's earlier cuts) is met by `reach` alone: a sweep cut from a blank, the box holding the
/// sweep its reach, splits the part of the blank it can reach and leaves the rest whole, whatever
/// the rest holds. With no reach, `arrangement_given`.
pub(crate) fn arrangement_reached(domain: &Brep,reach: Option<&Brep>,operands: &[&Brep],given: &[Given],tol: Tol) -> Result<Complex,KernelError> {
    let all: Vec<&Brep> = std::iter::once(domain).chain(reach).chain(operands.iter().copied()).collect();
    arranged(&all,given,1+usize::from(reach.is_some()),tol)
}

/// `arrangement`, every piece of an operand lying outside any of the first `clips` before it left
/// out (the domain, then a reach); the meetings `given` known.
fn arranged(operands: &[&Brep],given: &[Given],clips: usize,tol: Tol) -> Result<Complex,KernelError> {
    let Arranged {solids,located,pool,out,met,pieces,surfaces,given,..} = arrange(operands,None,given,tol)?;
    // each piece read on its own, across the cores (`util::par`, in the pieces' order): a point
    // inside it, where it stands against the domain and the reach — the reach first, a box most
    // pieces of the candidates lie outside of, read before the domain whose cuts (a blank's
    // earlier sweeps) make it slow to place a point in (#847) — and the faces of the others it
    // lies on; then laid in order
    let debug = super::debug();
    let read = crate::util::par::map(&pieces,|&(s,fi,ref piece)| -> (Option<(Vec<Origin>,V)>,Option<String>) {
        let f = &solids[s].faces()[fi];
        let said = |why: &dyn Fn() -> String| debug.then(|| format!("arrangement: a piece of {}{fi} ({}) {}",s.name(),f.surface.kind(),why()));
        let Some(p) = reading::inside(piece,f,&out,&pool).map(|q| q.point()).next() else {
            return (None,said(&|| "has no inside: merged into its edges".into()))
        };
        // the reach (a box) before the domain
        if let Some(k) = (0..clips.min(s.0)).rev().find(|&k| located[Side(k)].solid_place(p) == Place::Out) {
            return (None,said(&|| format!("at {p:?} outside the {}",if k == 0 { "domain" } else { "reach" })))
        }
        let mut from = vec![Origin {operand:s.0,face:fi,alike:true}];
        let mut stood_for = false;
        for o in solids.all().filter(|&o| o != s) {
            for g in surfaces.holding(&solids,&located[o],(s,fi),o,p) {
                if o < s { stood_for = true; }
                from.push(Origin {operand:o.0,face:g,alike:facing_alike(f,&solids[o].faces()[g],p)});
            }
        }
        let note = said(&|| format!("at {p:?}: {from:?}{}",if stood_for { ", stood for by a lower operand's" } else { "" }));
        ((!stood_for).then_some((from,p)),note)
    });
    let mut faces: Vec<Face> = Vec::new();
    let mut origins: Vec<Vec<Origin>> = Vec::new();
    let mut inner: Vec<V> = Vec::new();
    for ((s,fi,piece),(from,note)) in pieces.into_iter().zip(read) {
        if let Some(note) = note { eprintln!("{note}") }
        let Some((from,p)) = from else { continue };
        faces.push(piece_face(&solids[s].faces()[fi],&piece,false));
        origins.push(from);
        inner.push(p);
    }
    // each edge a meeting laid, as the complex's edges are kept: those the faces use, in order
    let mut used = vec![false;out.len()];
    for c in faces.iter().flat_map(|f| f.loops.iter().flatten()) { used[c.edge.index()] = true; }
    let met: Vec<bool> = met.into_iter().zip(used).filter(|&(_,u)| u).map(|(m,_)| m).collect();
    let mut complex = Complex::new(working_brep(&out,&pool,faces,given).0.compacted(),origins,tol)?;
    complex.met = met;
    complex.inner = inner;
    Ok(complex)
}

/// **A trim** (E1, #880; docs/swept-solid-design.md §12): the operands' faces split by one another
/// only where `meet` asks — the pairs whose meeting may bound what is kept — and each piece kept or
/// dropped by `side` alone, read at points inside it, with no cell built and no cell classified:
/// `side` says `Some(false)` for a piece kept facing as its face does, `Some(true)` for one kept
/// turned, `None` for one dropped, or why it cannot say. Where pieces of several operands lie on
/// one surface over one region, the lowest operand's stands for all (as in `arranged`). The kept
/// pieces are assembled on their shared edges, the meetings that part nothing healed out
/// (`heal`, `rejoined`), as a selection's are. What it returns is the caller's to check: a piece
/// whose meeting `meet` left out, kept, leaves the boundary open, which `Brep::check` says.
///
/// **A piece of a region `side` cannot read, read from its neighbours** (#1068): where `region`
/// names an operand bounding a region, each of its pieces kept facing as its face does where the
/// region holds what is kept and dropped where it does not, a piece of it `side` cannot say (a
/// sliver of the region's face between two of the others' faces meeting it at a shallow angle,
/// within the reading's own resolution of the boundary all over) is what its neighbour across one
/// of its edges is — another piece of the region, read — turned once for each piece of the other
/// operands kept along that edge, where every piece along it is read; the rest left as `side` said.
pub(crate) fn trimmed(operands: &[&Brep],given: &[Given],meet: Meet<'_>,side: &(dyn Fn(&Face,&mut dyn Iterator<Item=V>) -> Result<Option<bool>,KernelError>+Sync),
    region: Option<usize>,tol: Tol) -> Result<(Brep,usize),KernelError> {
    let Arranged {solids,located,pool,out,met,pieces,surfaces,given,..} = crate::util::warm::fresh(|| arrange_phases(operands,None,given,Some(meet),tol))?;
    // each piece read on its own, across the cores: stood for by a lower operand's on its surface,
    // or read by `side` at its inner points
    let read = crate::util::par::map(&pieces,|&(s,fi,ref piece)| -> Result<Option<bool>,KernelError> {
        let f = &solids[s].faces()[fi];
        let mut inner = reading::inside(piece,f,&out,&pool).map(|q| q.point()).peekable();
        let Some(&p) = inner.peek() else {
            if crate::debug() { eprintln!("trimmed: a piece of operand {} face {fi} ({}) has no point inside: dropped",s.0,f.surface.kind()) }
            return Ok(None)
        };
        let stood_for = solids.all().filter(|&o| o < s).any(|o| surfaces.holding(&solids,&located[o],(s,fi),o,p).next().is_some());
        if stood_for {
            if crate::debug() { eprintln!("trimmed: a piece of operand {} face {fi} ({}) at {p:?} stood for by a lower operand's",s.0,f.surface.kind()) }
            return Ok(None)
        }
        side(f,&mut inner)
    });
    let mut read = read;
    if let Some(r) = region {
        // each edge's pieces
        let mut by_edge: BTreeMap<u32,Vec<usize>> = BTreeMap::new();
        for (i,(_,_,piece)) in pieces.iter().enumerate() {
            for h in piece.iter().flatten().filter(|h| !h.pole) { by_edge.entry(h.edge).or_default().push(i) }
        }
        loop {
            let mut changed = false;
            for i in 0..pieces.len() {
                if pieces[i].0.0 != r || read[i].is_ok() { continue }
                let across = |e: u32| -> Option<Option<bool>> {
                    let (mut beside,mut walls) = (None,0);
                    for &j in &by_edge[&e] {
                        if j == i { continue }
                        match (&read[j],pieces[j].0.0 == r) {
                            (Ok(v),true) => if beside.replace(*v).is_some() { return None },
                            (Ok(Some(_)),false) => walls += 1,
                            (Ok(None),false) => {}
                            (Err(_),_) => return None,
                        }
                    }
                    let v: Option<bool> = beside?;
                    Some(if walls%2 == 0 { v } else if v.is_some() { None } else { Some(false) })
                };
                let settled = pieces[i].2.iter().flatten().filter(|h| !h.pole).find_map(|h| across(h.edge));
                if let Some(v) = settled {
                    if crate::debug() { eprintln!("trimmed: a piece of operand {r} face {} read from its neighbours: {v:?}",pieces[i].1) }
                    read[i] = Ok(v);
                    changed = true;
                }
            }
            if !changed { break }
        }
    }
    let read = read.into_iter().collect::<Result<Vec<_>,_>>()?;
    let laid: Vec<Option<u32>> = met.iter().enumerate().map(|(e,&m)| m.then_some(e as u32)).collect();
    let build = |selection: &[Option<bool>],given| {
        let mut kept = Vec::new();
        let mut history = Vec::new();
        for (&(s,fi,ref piece),&r) in pieces.iter().zip(selection) {
            let Some(turn) = r else { continue };
            kept.push(piece_face(&solids[s].faces()[fi],piece,turn));
            history.push(FaceSource::From {operand:s.0,face:FaceId::new(fi)});
        }
        // (certified again: rejoining edits loops and drops the original certification)
        let built = healed(&out,&pool,kept,history,&laid,&mut Known::default(),given,&Readings::default());
        super::query::certify_shells(rejoined(built.compacted()))
    };
    if region.is_none() {
        if let Some(closed) = close_trim(&solids,&pieces,&read,&out) {
            // Healing can already close a selection. Conversely a pair
            // in the arrangement may cease to be a pair after healing.
            // Preserve the original open edges for witness completion
            // unless the correction actually closes the checked body.
            let original = build(&read,given.clone());
            if original.check(tol.length()).is_err() {
                let corrected = build(&closed,given);
                if corrected.check(tol.length()).is_ok() {
                    let removed = read.iter().flatten().count() - closed.iter().flatten().count();
                    return Ok((corrected,removed))
                }
            }
            return Ok((original,0))
        }
    }
    Ok((build(&read,given),0))
}

/// Compute the maximal closed subset of a sweep selection where
/// peeling leaves at most two uses per edge. This only rejects excess
/// sheets. It cannot supply a missing meeting or resurrect a buried face.
/// Failure leaves the original selection for witness completion.
/// See lean/TrimClosure.lean (peel, across).
fn close_trim(solids: &Sides<&Brep>,pieces: &[(Side,usize,Vec<Vec<Half>>)],
    read: &[Option<bool>],edges: &[WEdge]) -> Option<Vec<Option<bool>>> {
    let mut uses = vec![Vec::new();edges.len()];
    let real = |h: &&Half| !h.pole && !matches!(edges[h.edge as usize].curve,EdgeCurve::Degenerate);
    for (i,(_,_,piece)) in pieces.iter().enumerate() {
        if let Some(turn) = read[i] {
            for h in piece.iter().flatten().filter(real) {
                uses[h.edge as usize].push((i,h.along != turn));
            }
        }
    }
    // No work for an already paired shell. Both uses of a seam count.
    if uses.iter().all(|u| matches!(u.as_slice(),[] | [(_,true),(_,false)] | [(_,false),(_,true)])) { return None }
    let sheet = |i: usize| {
        let (s,fi,_) = &pieces[i];
        solids[*s].faces()[*fi].surface.sheet()
    };
    let mut active = read.to_vec();
    let mut degree: Vec<_> = uses.iter().map(Vec::len).collect();
    let mut open: Vec<_> = (0..uses.len()).filter(|&e| degree[e] == 1).collect();
    let mut removed = Vec::new();
    while let Some(e) = open.pop() {
        if degree[e] == 0 { continue }
        // No subset of the current faces can retain this use and
        // give it a partner. Never remove a cap or an analytic support.
        let &(i,_) = uses[e].iter().find(|&&(i,_)| active[i].is_some())?;
        if !sheet(i) { return None }
        active[i] = None;
        removed.push(i);
        for h in pieces[i].2.iter().flatten().filter(real) {
            let k = h.edge as usize;
            degree[k] -= 1;
            if degree[k] == 1 { open.push(k); }
        }
    }
    if degree.iter().any(|&d| d > 2) { return None }
    // A peeled patch must join a retained face along an original
    // shared edge. Never discard a disconnected open component.
    if !removed.is_empty() {
        let mut attached: Vec<_> = active.iter().map(Option::is_some).collect();
        let mut queue: Vec<_> = (0..pieces.len()).filter(|&i| attached[i]).collect();
        let mut seen = vec![false;uses.len()];
        while let Some(i) = queue.pop() {
            for h in pieces[i].2.iter().flatten().filter(real) {
                let e = h.edge as usize;
                if std::mem::replace(&mut seen[e],true) { continue }
                for &(j,_) in &uses[e] {
                    if !attached[j] { attached[j] = true; queue.push(j); }
                }
            }
        }
        if removed.iter().any(|&i| !attached[i]) { return None }
    }
    // Orient from fixed supports across the surviving dual graph.
    // Equal initial directions require opposite flips. Contradictions
    // or an inconsistent component without an anchor remain refusals.
    let mut neighbours = vec![Vec::new();pieces.len()];
    for u in &uses {
        let mut live = u.iter().copied().filter(|&(i,_)| active[i].is_some());
        let Some((i,a)) = live.next() else { continue };
        let (j,b) = live.next()?;
        neighbours[i].push((j,a == b));
        neighbours[j].push((i,a == b));
    }
    let mut flip = vec![None;pieces.len()];
    let mut queue = Vec::new();
    for i in 0..pieces.len() {
        if active[i].is_some() && !sheet(i) { flip[i] = Some(false); queue.push(i); }
    }
    while let Some(i) = queue.pop() {
        for &(j,opposite) in &neighbours[i] {
            let want = flip[i]? ^ opposite;
            match flip[j] {
                Some(old) if old != want => return None,
                Some(_) => {}
                None => { flip[j] = Some(want); queue.push(j); }
            }
        }
    }
    for (i,adj) in neighbours.iter().enumerate() {
        if flip[i].is_none() && adj.iter().any(|&(_,opposite)| opposite) { return None }
        if flip[i] == Some(true) { active[i] = Some(!active[i]?); }
    }
    if crate::debug() { eprintln!("trim: shared edges excluded pieces {removed:?}"); }
    Some(active)
}

/// **A selection's boundary, whole** (#735): the faces between the cells `keep` keeps and the rest
/// (`Complex::select_cells`), the meetings among them that part nothing taken back out (`heal`:
/// where one face of an operand is kept on both sides of one), so it is the manifold B-rep the
/// selection is wherever it is one — each face as whole as its operand's, crossed by no candidate
/// that bounds nothing there. What a swept solid built or cut on one arrangement returns.
pub fn selection(complex: &Complex,keep: &dyn Fn(usize) -> bool) -> Result<Brep,KernelError> {
    let origin = |f: usize| (complex.origins[f][0].operand,complex.origins[f][0].face);
    selection_by(complex,keep,&origin,&|e| complex.met.get(e).copied().unwrap_or(false))
}

/// **`selection`, its healing read another way**: each complex face's piece is one of `origin(f)`
/// (an operand and its face), and an edge is a meeting to heal out where `laid(e)` — what a caller
/// reading pieces of several operands as one face's (`defeature`, a sheet run on past its face)
/// says without rewriting the complex.
pub(crate) fn selection_by(complex: &Complex,keep: &dyn Fn(usize) -> bool,origin: &dyn Fn(usize) -> (usize,usize),
    laid: &dyn Fn(usize) -> bool) -> Result<Brep,KernelError> {
    let parts = complex.select_cells(keep)?;
    let mut laid: Vec<Option<u32>> = (0..complex.b.edges().len()).map(|e| laid(e).then_some(e as u32)).collect();
    let twins: Vec<Option<u32>> = parts.twin_of.iter().map(|&e| laid[e]).collect();
    laid.extend(twins);
    let mut history: Vec<FaceSource> = parts.faces.iter().map(|&(f,_,_)| {
        let (operand,face) = origin(f);
        FaceSource::From {operand,face:FaceId::new(face)}
    }).collect();
    let mut faces: Vec<Face> = parts.faces.into_iter().map(|(_,face,_)| face).collect();
    let parted = heal(&mut faces,&mut Known::default(),&mut history,&laid);
    let given = given_on(complex.b.given().to_vec(),&faces);
    let mut out = complex.b.clone().edit();
    for e in &parts.twins { out.copy_edge(e,e.v); }
    out.replace_faces(faces);
    out.set_history(history);
    out.set_given(given);
    out.compacted();
    outer_first(&mut out,&parted);
    // a loop through a pole, a pole edge cut where a meeting reaches it, closed along it (#797)
    out.close_poles_to(complex.tol.length());
    Ok(super::query::certify_shells(rejoined(out.finish())))
}

/// **Edges a healed meeting cut, whole again** (#847): where two edges are pieces of one curve,
/// end to end in its parameter at a vertex no other edge reaches, and every face using either walks
/// the two one after the other, the two are one edge — the vertex a meeting taken back out of the
/// faces (`heal`) left on the curve, and the sliver it made beside a true corner (a screwed slot's
/// ruling cut 7 µm from its corner where a candidate's healed meeting crossed it; a blank's rim cut
/// wherever every candidate crossed it). Each use's pcurve is the two's joined: a segment where
/// both are and the two lie on one line, one curve where both are that curve, else the curve
/// inverted from the first's start to the second's end. Nothing is moved: every point of the edge
/// is a point of one of its pieces.
pub(crate) fn rejoined(mut b: Brep) -> Brep {
    // the place in a loop of the use walked after `k`'s along its edge's curve
    let after = |lp: &[Coedge],k: usize| if lp[k].reversed { (k+lp.len()-1)%lp.len() } else { (k+1)%lp.len() };
    // pass by pass, every two pieces joinable at once that share no piece with another two (a chain
    // of pieces halved each pass), the boundary compacted once a pass
    loop {
        // each vertex's edge ends (a closed edge's twice), and each edge's uses
        let mut ends: Vec<Vec<usize>> = vec![Vec::new();b.vertices().len()];
        for (i,e) in b.edges().iter().enumerate() { for v in e.v { ends[v.index()].push(i) } }
        let uses = b.uses();
        let joinable = |v: usize| -> Option<(usize,usize)> {
            let [x,y] = ends[v][..] else { return None };
            if x == y { return None }
            // the piece below the vertex in the curve's parameter, and the one above
            let (lo,hi) = if b.edges()[x].v[1].index() == v && b.edges()[y].v[0].index() == v { (x,y) }
                else if b.edges()[y].v[1].index() == v && b.edges()[x].v[0].index() == v { (y,x) } else { return None };
            let (el,eh) = (&b.edges()[lo],&b.edges()[hi]);
            let (EdgeCurve::Curve(cl),EdgeCurve::Curve(ch)) = (&el.curve,&eh.curve) else { return None };
            if cl != ch || (el.t[1]-eh.t[0]).abs() > part::ROUNDED*(1.+el.t[1].abs()) { return None }
            // every use of the lower one walked with the upper one beside it, the same way (a seam's
            // two uses in one loop each so)
            if uses[lo].len() != uses[hi].len() || uses[lo].is_empty() { return None }
            uses[lo].iter().all(|&u| {
                let lp = &b[u.face].loops[u.lp];
                let next = after(lp,u.at);
                lp[next].edge.index() == hi && lp[next].reversed == lp[u.at].reversed
            }).then_some((lo,hi))
        };
        let mut taken = vec![false;b.edges().len()];
        let pairs: Vec<(usize,usize)> = (0..b.vertices().len()).filter_map(joinable).filter(|&(lo,hi)| {
            let free = !taken[lo] && !taken[hi];
            if free { taken[lo] = true; taken[hi] = true; }
            free
        }).collect();
        if pairs.is_empty() { return b }
        let pair_uses: Vec<Vec<crate::topo::EdgeUse>> = pairs.iter().map(|&(lo,_)| uses[lo].clone()).collect();
        let mut pcurves: BTreeMap<(FaceId,usize,usize),Pcurve> = BTreeMap::new();
        let mut drop: std::collections::BTreeSet<(FaceId,usize,usize)> = std::collections::BTreeSet::new();
        let mut ed = b.edit();
        for ((lo,hi),lo_uses) in pairs.into_iter().zip(pair_uses) {
            let (el,eh) = (ed.edges()[lo].clone(),ed.edges()[hi].clone());
            for u in lo_uses {
                let (f,l,k) = (u.face,u.lp,u.at);
                let face = &ed[f];
                let lp = &face.loops[l];
                let next = after(lp,k);
                let (pl,ph) = (&lp[k].pcurve,&lp[next].pcurve);
                let inverse = || Pcurve::Inverse {a:pl.at(el.t[0],&el,&face.surface,ed.vertices()),b:ph.at(eh.t[1],&eh,&face.surface,ed.vertices())};
                let pcurve = match (pl,ph) {
                    (Pcurve::Line {a,b:m},Pcurve::Line {a:m2,b:z}) => {
                        // the junction where the joined segment puts it
                        let s = (el.t[1]-el.t[0])/(eh.t[1]-el.t[0]);
                        let at = [a[0]+(z[0]-a[0])*s,a[1]+(z[1]-a[1])*s];
                        let near = |p: Uv,q: Uv| (p[0]-q[0]).abs().max((p[1]-q[1]).abs()) <= part::PART*(1.+p[0].abs().max(p[1].abs()));
                        if near(*m,*m2) && near(*m,at) { Pcurve::Line {a:*a,b:*z} } else { inverse() }
                    }
                    (Pcurve::Curve(x),Pcurve::Curve(y)) if x == y => Pcurve::Curve(x.clone()),
                    _ => inverse(),
                };
                pcurves.insert((f,l,k),pcurve);
                drop.insert((f,l,next));
            }
            let lo = EdgeId::new(lo);
            ed.set_edge_span(lo,[el.t[0],eh.t[1]]);
            ed.set_edge_ends(lo,[el.v[0],eh.v[1]]);
            ed.carry_edge_tol(lo,&eh);
        }
        ed.map_coedges(|f,l,k,c| if let Some(pc) = pcurves.remove(&(f,l,k)) { c.pcurve = pc; });
        ed.retain_coedges(|f,l,k,_| !drop.contains(&(f,l,k)));
        ed.compacted();
        b = ed.finish();
    }
}

/// Each face of `parted` given the loop enclosing the others as its outer: a loop a healed
/// meeting parted in two.
fn outer_first(b: &mut Editor,parted: &[usize]) {
    for &f in parted {
        let face = &b.faces()[f];
        // (a face the parting left no loop: nothing to order)
        if face.loops.is_empty() { continue }
        let area = |l: &[Coedge]| b.loop_area(face,l).abs();
        let outer = (0..face.loops.len()).max_by(|&i,&j| area(&face.loops[i]).total_cmp(&area(&face.loops[j]))).unwrap_or(0);
        b.swap_face_loops(FaceId::new(f),0,outer);
    }
}

/// **Whether each cell of an arrangement lies in each of its operands** (closed solids): read off a
/// face of the operand bounding the cell where one does — behind it where the face faces the way
/// the operand's did — else at a point deep inside the cell placed against the operand.
pub fn members(complex: &Complex,operands: &[&Brep],tol: f64) -> Result<Vec<Vec<bool>>,KernelError> {
    members_within(complex,operands,Tol::new(tol))
}

/// `members` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn members_within(complex: &Complex,operands: &[&Brep],tol: Tol) -> Result<Vec<Vec<bool>>,KernelError> {
    let cells = complex.cells()?;
    let located: Vec<Located> = operands.iter().map(|b| Located::within(b,tol)).collect();
    let mut out = vec![vec![false;operands.len()];cells.len()];
    for c in 1..cells.len() {
        let sides = complex.cell_sides(cells,c);
        let mut deep: Option<Option<V>> = None;
        for k in 0..operands.len() {
            out[c][k] = match complex.in_operand(&sides,k) {
                Some(inside) => inside,
                None => {
                    let p = *deep.get_or_insert_with(|| complex.inside(c).ok().flatten());
                    let Some(p) = p else { return Err(KernelError::failed(format!("cell {c} of the arrangement has no inside to read"))) };
                    located[k].solid_place(p) == Place::In
                }
            };
        }
    }
    Ok(out)
}

/// **A Boolean of any number of solids at once**: their arrangement, each cell kept where `keep`
/// says of whether it lies in each (`members`), and the boundary between kept cells and the rest
/// (`Complex::select`), touching itself where kept cells meet along an edge or at a point and
/// saying so.
pub fn selected(operands: &[&Brep],keep: &dyn Fn(&[bool]) -> bool,tol: f64) -> Result<super::complex::Selected,KernelError> {
    let tol = Tol::new(tol);
    let complex = arrangement(operands,tol.length())?;
    let inside = members_within(&complex,operands,tol)?;
    complex.select(&|c| c != 0 && keep(&inside[c]))
}

/// A piece of face `f` as a face of its own: its cycles as loops, each turned the other way round
/// with the face's sense where `flip` (a piece of the solid a cut takes away).
fn piece_face(f: &Face,piece: &[Vec<Half>],flip: bool) -> Face {
    let loops: Vec<Vec<Coedge>> = piece.iter().map(|cycle| {
        let mut l: Vec<Coedge> = cycle.iter().filter(|h| !h.pole).map(|h| Coedge {edge:EdgeId(h.edge),reversed:!h.along,pcurve:h.pcurve.clone()}).collect();
        if flip { l = reverse_loop(l); }
        l
    }).collect();
    Face {surface:f.surface.clone(),reversed:f.reversed != flip,loops,name:f.name.clone()}
}

/// The faces of the operands split where the others cross them, and along the spans two faces
/// only touch along (#735: a touch represented, the faces split along it — a Boolean's and a
/// split's healed out of their results, `heal`) (`Arranged`), phase by phase over the state they
/// share (`Arrangement`). The first operand's faces' boxes are taken from `known` where it has
/// them (`Known`). From no warm start, whatever the thread asked before, and its caller's left as
/// they were: what an arrangement is depends on its operands alone (`util::warm`).
fn arrange<'a>(solids: &[&'a Brep],known: Option<&Known>,given: &[Given],tol: Tol) -> Result<Arranged<'a>,KernelError> {
    crate::util::warm::fresh(|| arrange_phases(solids,known,given,None,tol))
}

/// **Which two faces of two operands are met** (E1, #880): of operand `a[0]`'s face `a[1]` and
/// operand `b[0]`'s face `b[1]`, whether their meeting is sought — the arrangement's, every two whose
/// boxes meet; a trim's (`trimmed`), only those whose meeting may bound what it keeps.
pub(crate) type Meet<'m> = &'m (dyn Fn([usize;2],[usize;2]) -> bool+Sync);

/// `arrange`'s phases, the meetings `given` known before any is sought (#810).
fn arrange_phases<'a>(solids: &[&'a Brep],known: Option<&Known>,given: &[Given],meet: Option<Meet<'a>>,tol: Tol) -> Result<Arranged<'a>,KernelError> {
    let mut arr = Arrangement::new(solids,known,tol);
    arr.meet = meet;
    // (the operands' own meetings known by construction with those given: a round's canal along
    // each face it rounds, wherever the round has been carried)
    let mut given = given.to_vec();
    for s in solids { give_all(&mut given,s.given()) }
    for g in &given { arr.shared.give(&g.surfaces[0],&g.surfaces[1],&g.curves,&g.touches,tol); }
    // 0. every face that may meet another operand's given its surface's index at once (#994)
    arr.classed()?;
    // the meetings an operand's own edge places, where its two surfaces touch along it (#976)
    arr.seamed();
    // 1. every edge against every face of the other solid: where it crosses, a vertex on both
    let mut crossings = arr.crossings()?;
    // a root met flatly that is a crossing found besides is that crossing (`flat_roots`)
    let gone = arr.flat_roots(&mut crossings);
    arr.say.lap();
    // (a build past its budget goes no further, #777 V3)
    crate::util::meter::go_on()?;
    // 2. every pair of faces: their surfaces' curves, kept where they lie in both faces
    let meetings = arr.meetings(&crossings)?;
    crate::util::meter::go_on()?;
    // 2a. where three faces of three operands meet at a point no edge passes: two meetings laid
    // on one face, with faces of two other operands, crossing there (#735 A4)
    if arr.solids.0.len() > 2 { arr.triple_points(&meetings)?; }
    // 2a'. two given curves one operand holds as edges, laid across one face of another, crossing
    // there: a point of that operand's own two faces and the face, which no phase reads
    arr.given_crossings(&meetings);
    // 2b. every vertex, either solid's or a crossing's, cuts an edge it lies inside, the faces'
    // meetings among them: two edges running along one another (a shared circle, each solid
    // seamed at its own angle; a meeting traced along an edge already there) then share their
    // vertices, and step 4 takes them for one. Each edge boxed by its curve's enclosure, on every core.
    let one = arr.one_planes(&meetings);
    let (inside,mut at_ends) = vertices_inside(&arr.edges,&arr.cuts,&arr.pool,&gone,&one,&arr.own_corners(),arr.pad,tol);
    for (we,found) in inside.into_iter().enumerate() { arr.cuts[we].extend(found); }
    // (and two corners on one plane of two operands and the same two other surfaces, one corner)
    one.corners(&arr.edges,&arr.cuts,&arr.pool,&gone,tol,&mut at_ends);
    arr.say.lap();
    // 3. every original edge split where it was cut: its pieces, in order along it
    let (pieces_of,mut out) = split_edges(&arr.edges,&arr.cuts);
    // 3b. a piece shorter than a vertex's reach onto a curve, its ends one vertex (#735 A3), and a
    // vertex on an edge at its end that end (#994)
    let gone = collapsed(&mut out,&mut arr.pool,&at_ends,tol);
    // 4. pieces that are one edge merged: the same ends and the same curve between
    let between = arr.between(&meetings,&pieces_of,out.len());
    let rep = merged(&out,&between,&arr.bounded(&pieces_of,out.len()),&one.of_pieces(&pieces_of,out.len()),&arr.pool.tols,tol);
    // (a piece merged into another lies on its faces as far off them as it stood from it: the
    // representative bounds both pieces' faces, a sphere's meeting with a ball laid on a cylinder
    // touching the ball, the two curves parting by a tolerance's breadth)
    for i in 0..out.len() {
        let (j,_) = rep[i];
        if j as usize == i || gone[i] { continue }
        let (EdgeCurve::Curve(ci),EdgeCurve::Curve(cj)) = (&out[i].curve,&out[j as usize].curve) else { continue };
        let t = out[i].t;
        // (and at each of either polyline's own points: a drawing's points crowd where it bends, beside a
        // fold where two drawings of one double curve part most — the full turn's 4.1e-6 within a
        // ten-thousandth of its end, which the eighths read as 7.7e-7)
        let vertices = |c: &Curve,t: [f64;2]| -> Vec<f64> { match c {
            Curve::BSpline(b) if b.degree == 1 => b.knots.iter().copied().filter(|&k| k > t[0].min(t[1]) && k < t[0].max(t[1])).collect(),
            _ => Vec::new() } };
        let mut apart = 0_f64;
        let mut witness: Option<(f64,V)> = None;
        for s in (0..=8).map(|k| t[0]+(t[1]-t[0])*k as f64/8.).chain(vertices(ci,t)) {
            let p = ci.point(s);
            let tj = cj.inverse(p);
            let d = distance(cj.point(tj),p);
            if d > apart { apart = d; witness = Some((tj,p)); }
        }
        for s in vertices(cj,out[j as usize].t) {
            let q = cj.point(s);
            let p = ci.point(ci.inverse(q));
            let d = distance(p,q);
            if d > apart { apart = d; witness = Some((s,p)); }
        }
        // (an inverse read onto another branch says nothing of the gap: `same_edge` held it within 8 tol)
        if apart <= tol.clear() && apart > out[j as usize].gap {
            out[j as usize].gap = apart;
            out[j as usize].witness = witness;
        }
    }
    // (**and an edge ending at a touch lies on its faces as far off them as the touch stands** (#711):
    // a meeting traced to where an edge touched one of its surfaces ends on the edge, off the
    // surface by the touch's own distance, which nothing else measures)
    let laid_together = out.iter().map(|e| e.gap > part::ROUNDED*tol.length()).collect();
    if crossings.stands_off {
        for i in 0..out.len() {
            let (j,_) = rep[i];
            if gone[i] { continue }
            let EdgeCurve::Curve(c) = &out[j as usize].curve else { continue };
            let ends = out[j as usize].t.map(|t| (t,c.point(t)));
            let mut most = out[j as usize].gap.max(tol.length());
            let mut witness = None;
            for (t,p) in ends { for s in &between[i] {
                let Some(foot) = foot_under(s,p,tol) else { continue };
                let d = distance(foot,p);
                if d > most && d <= tol.clear() { most = d; witness = Some((t,foot)); }
            } }
            if witness.is_some() { (out[j as usize].gap,out[j as usize].witness) = (most,witness); }
        }
    }
    let mut split = Split {pieces_of,out,rep,gone};
    crate::util::meter::go_on()?;
    // 5. each face split by what lies on it, traced in its parameters
    let osculating = arr.osculating().map(KernelError::from).or_else(|| arr.leant());
    let pieces = arr.faces_split(&meetings,&split).map_err(|e| blamed(e,&osculating))?;
    arr.off_shared(&meetings,&crossings,&pieces,&mut split);
    arr.say.arranged();
    // each edge a meeting laid, where no piece of an operand's own edge is merged into it (the
    // operands' edges are the first working edges)
    let own = arr.solids.all().map(|s| arr.solids[s].edges().len()).sum::<usize>();
    let mut met = vec![true;split.out.len()];
    for pieces in split.pieces_of.iter().take(own) {
        for &(p,_) in pieces { if !split.gone[p as usize] { met[split.rep[p as usize].0 as usize] = false } }
    }
    let mut uses = vec![0_usize;split.out.len()];
    for (p,r) in split.rep.iter().enumerate() { if !split.gone[p] { uses[r.0 as usize] += 1 } }
    let mut meets: BTreeMap<u32,Two> = BTreeMap::new();
    for &(we,two) in &meetings.ssi_edges {
        // (a branch of two a hair apart is proved one, as a closed form's is, #1973)
        let proved = || match [0,1].map(|k| arr.surface_of.get(&(two.s[k],two.f[k]))) {
            [Some(&i),Some(&j)] => arr.shared.branches(i,j).is_some(),
            _ => false,
        };
        if matches!(&arr.edges[we].curve,EdgeCurve::Curve(Curve::Traced(_) | Curve::BSpline(_)) | EdgeCurve::Degenerate) && !proved() { continue }
        for &(p,_) in &split.pieces_of[we] { if !split.gone[p as usize] && uses[p as usize] == 1 { meets.insert(p,two); } }
    }
    let Arrangement {solids,located,pool,clear,surface_of,shared,tol,..} = arr;
    let surfaces = Surfaces {of:surface_of,shared,tol};
    Ok(Arranged {solids,located,pool,out:split.out,met,merged:laid_together,pieces,clear,surfaces,given,osculating,meets})
}

/// **The working state `arrange`'s phases share**: the two solids and where each face lies, the
/// vertices pooled, and the working edges — A's, then B's, then the meetings phase 2 lays on the
/// faces — each with the points it is cut at, the two growing together (`add_edge`).
struct Arrangement<'a> {
    solids: Sides<&'a Brep>,
    located: Sides<Located<'a>>,
    pool: Pool,
    edges: Vec<WEdge>,
    /// where each working edge is cut, in step with `edges`: the parameter, and the vertex there
    cuts: Vec<Vec<(f64,u32)>>,
    /// where each solid's own edges begin among `edges`
    first_edge: Sides<usize>,
    /// each face's box
    boxes: Sides<Vec<Box3>>,
    /// the box each solid's faces fill
    reach: Sides<Box3>,
    /// each solid's faces clear of the others (`Arranged::clear`)
    clear: Sides<Vec<bool>>,
    /// where the second operand is several solids taken together (`Known::parts`), which of them
    /// stand near each face of the two, in order: a face of theirs its own
    near_parts: Option<Sides<Vec<Vec<u32>>>>,
    tol: Tol,
    /// what a box a search is made over is padded by
    pad: f64,
    /// how far apart two boxes may stand and still be taken to meet
    near: f64,
    /// each pair of surfaces' meeting, found once and shared by every two faces on them (#735 A2),
    /// and each face's surface's index there, given the first time the face meets another
    shared: super::meeting::Shared,
    surface_of: BTreeMap<(Side,usize),usize>,
    /// Each surface class's sheet cut down to the part its faces use (`traced_on`), cut the first
    /// time a meeting on it is traced; none where it is no sheet's or the part is the whole net.
    traced_on: std::sync::Mutex<BTreeMap<usize,Option<Surface>>>,
    /// Each march refused beside a touch of a higher order than the second (`blamed`).
    refused: std::sync::Mutex<Vec<super::ssi::Shallow>>,
    say: Narration,
    /// Each loose edge's crossing too nearly along a meeting to be taken onto it (`LEANING`): how far the
    /// edge was measured off, the sine, and where.
    leaning: Vec<(f64,f64,V)>,
    /// Each two crossings of one edge with one surface told apart by how far the edge leaves it
    /// between them (`leaves`).
    apart: Vec<[u32;2]>,
    /// the vertices an edge crosses a surface a hair off one of its own at, each read for itself (#1973)
    struck: std::collections::BTreeSet<u32>,
    /// Which two faces are met (a trim's, `trimmed`): every two whose boxes meet where none.
    meet: Option<Meet<'a>>,
}

/// Which of the solids the second operand is made of (`parts`, the first face of each) stand near
/// each face of the first, its box within `near` of the box theirs fill, and which each face of the
/// second is of.
fn parted(boxes: &Sides<Vec<Box3>>,parts: &[usize],near: f64) -> Sides<Vec<Vec<u32>>> {
    use crate::util::bvh::{Bounds,Bvh};
    let theirs = &boxes[Side(1)];
    let end = |p: usize| parts.get(p+1).copied().unwrap_or(theirs.len());
    let reach: Vec<Box3> = (0..parts.len()).map(|p| theirs[parts[p]..end(p)].iter().fold(super::geom::EMPTY,|mut r,b| { super::geom::widen(&mut r,*b); r })).collect();
    let tree = Bvh::new(reach.iter().map(|&(lo,hi)| Bounds {lo,hi}));
    let ours = boxes[Side::A].iter().map(|bx| {
        let mut found = Vec::new();
        tree.query(|b| overlap(bx,&(b.lo,b.hi),near),|p| found.push(p as u32));
        found.sort_unstable();
        found
    }).collect();
    Sides(vec![ours,(0..parts.len()).flat_map(|p| (parts[p]..end(p)).map(move |_| vec![p as u32])).collect()])
}

/// Phase 1's findings: every edge against every face of the other solid.
struct Crossings {
    /// each face's vertices where an edge of another crosses it, or crosses its boundary
    on_face: Sides<Vec<Vec<u32>>>,
    /// each face's points where an edge of another crosses its surface past the face: no vertex of
    /// it, and nothing is traced from one; where the surface's patch meets the other's there alone,
    /// that is the whole of their meeting (`traced_meeting_with`, #1950)
    past_face: Sides<Vec<Vec<V>>>,
    /// those of them where the edge bounds a face whose meeting with this one may still be laid past
    /// them: the working edge, its parameter, and the point (`dropped_on`)
    dropped: Sides<Vec<Vec<(usize,f64,V)>>>,
    /// each face's edges of another operand lying in its surface (`Meets::Along`), working indices
    along_face: Sides<Vec<Vec<usize>>>,
    /// each root an edge meets a face at by its distance from the surface, at a vertex of its own
    loose: Vec<Loose>,
    /// each working edge's vertices found on it by another operand's edge lying along a face it
    /// bounds, where that edge crosses it (`Meets::Along`): crossings found beside the edge's own
    /// reading of the other's faces, which `flat_roots` takes a root met flatly to
    beside: Vec<Vec<u32>>,
    /// how far off its surface each face may have a crossing of another operand's face on an edge of
    /// its own: the edge's tolerance, where that is any (`points_on`)
    off: BTreeMap<(Side,usize,u32),f64>,
    /// whether any touch on a face stands off its surface by more than the tolerance
    stands_off: bool,
}

/// Phase 2's findings: every pair of faces.
struct Meetings {
    /// the working edges laid where two faces meet, each with the two faces
    ssi_edges: Vec<(usize,Two)>,
    /// faces of two operands on one surface: each splits the other with its boundary
    same_pairs: Vec<Two>,
    /// a traced meeting dropped as an edge one face has (`along_an_edge`): that edge (working), and
    /// the operand and face it is laid across wherever it lies inside it
    along_edges: Vec<(usize,Side,usize)>,
    /// a given meeting's curve that is an edge of one operand already (`edges_that_are`): that
    /// edge (working) and its operand, and the operand and face it is laid across
    given_along: Vec<(usize,Side,Side,usize)>,
}

/// Phases 3 and 4: every working edge split where it was cut (`split_edges`), and the pieces that
/// are one edge merged (`merged`).
struct Split {
    /// each working edge's pieces in order along it: indices into `out`, and their parameters
    pieces_of: Vec<Vec<(u32,[f64;2])>>,
    out: Vec<WEdge>,
    /// each piece's representative among `out`, and whether it runs the other way round
    rep: Vec<(u32,bool)>,
    /// each piece collapsed into one vertex, shorter than the tolerance's reach (`collapsed`)
    gone: Vec<bool>,
}

impl<'a> Arrangement<'a> {
    /// Every operand's faces boxed and their edges pooled, nothing yet cut; the first's faces'
    /// boxes taken from `known` where it has them.
    fn new(operands: &[&'a Brep],known: Option<&Known>,tol: Tol) -> Arrangement<'a> {
        let n = operands.len();
        let solids = Sides(operands.to_vec());
        let located = Sides::new(n,|s| if s == Side::A { Located::boxed(solids[s],tol,&|fi| known.and_then(|k| k.face_box(fi))) }
            else { Located::within(solids[s],tol) });
        let mut pool = Pool::new(tol);
        // the working edges: A's, then B's, and so on, their vertices pooled
        let mut edges: Vec<WEdge> = Vec::new();
        let mut first_edge = Sides(vec![0usize;n]);
        for s in solids.all() {
            first_edge[s] = edges.len();
            // each vertex keeping the tolerance it was built to (#735 A3), through every Boolean after
            let ids: Vec<u32> = solids[s].vertices().iter().map(|v| pool.at_vertex(v)).collect();
            for e in solids[s].edges() {
                let gap = e.tol();
                let source = (gap > 0.).then(|| e.clone());
                edges.push(WEdge {curve:e.curve.clone(),t:e.t,v:[ids[e.v[0].index()],ids[e.v[1].index()]],gap,source,witness:None});
            }
        }
        let cuts = vec![Vec::new();edges.len()];
        let boxes = Sides::new(n,|s| {
            let faces: Vec<usize> = (0..solids[s].faces().len()).collect();
            crate::util::par::over(MANY,&faces,|&i| located[s].face_box(i))
        });
        let pad = tol.pad();
        // (as far off a shallow meeting as a point of both its surfaces may stand: a face's box is no
        // larger than the face, and two faces leaning a hair apart meet that far past what they share)
        let near = tol.on_meeting(0.);
        // the box each solid's faces fill, and the faces of each clear of every other's (`Arranged::clear`)
        let reach = Sides::new(n,|s| boxes[s].iter().fold(super::geom::EMPTY,|mut r,b| { super::geom::widen(&mut r,*b); r }));
        let near_parts = known.filter(|k| !k.parts.is_empty() && n == 2).map(|k| parted(&boxes,&k.parts,near));
        let clear = Sides::new(n,|s| boxes[s].iter().enumerate().map(|(fi,bx)| match &near_parts {
            Some(parts) if s == Side::A => parts[s][fi].is_empty(),
            _ => solids.all().all(|o| o == s || !overlap(bx,&reach[o],near)),
        }).collect::<Vec<_>>());
        Arrangement {solids,located,pool,edges,cuts,first_edge,boxes,reach,clear,near_parts,tol,pad,near,
            shared:Default::default(),surface_of:BTreeMap::new(),traced_on:Default::default(),refused:Default::default(),leaning:Vec::new(),apart:Vec::new(),struck:Default::default(),say:Narration::new(),meet:None}
    }

    /// **The index of operand `s`'s face `fi`'s surface among the arrangement's** (`meeting::Shared`,
    /// #961): one surface with another wherever the two are one over the box their faces fill
    /// (`Shared::index_over`), found once and asked by every phase alike — the meetings, a flat
    /// root's, and which face of another a piece lies on. Every face not clear of the others is
    /// given its class's at once (`classed`, #994); a face clear of them, read only beside its own
    /// solid's faces, is given one as it is asked.
    fn surface_index(&mut self,s: Side,fi: usize) -> usize {
        if let Some(&i) = self.surface_of.get(&(s,fi)) { return i }
        let (b,f) = (self.solids[s],&self.solids[s].faces()[fi]);
        let i = self.shared.index_over(&f.surface,self.tol,super::flush::face_box(b,f));
        self.surface_of.insert((s,fi),i);
        i
    }

    /// **Which faces lie on one surface, read face by face before any phase asks** (#994): every
    /// face of every operand not clear of the others (`Arranged::clear`, which no other face can
    /// lie on), two of one kind joined where their surfaces are the same (`ssi::same`) or stand
    /// within `ON_CURVE` tolerances of each other over the part of space their two boxes hold
    /// (`ssi::same_over`, the rule `tolerant` names a surface onto a surface by), and a class every
    /// face so joined to another of it, whatever order the faces are read in. Each class is given
    /// one index (`Shared::class`), standing for it a surface every face of it stands within the
    /// reach of over its own box — the first such of the lowest operand's, else of the next — so a
    /// meeting laid on any face of the class lies on that face, whichever operand comes first: a
    /// strip's pad leaning `1e-7` rad onto a plate is one class with every face of the plate on
    /// that plane (fixture 115's feet and lip at the plate's true edge). Where no face of a class
    /// stands for all its faces (a chain of faces each within reach of the next, leaning apart past
    /// it end to end), the first face of the lowest operand stands for it.
    /// **The part of space two faces are read over reaches as far past what their boxes share as a
    /// point near both is read onto their meeting at the least sine** (`tolerant::on_meeting` at
    /// `LEAST_SINE`, #994): two faces whose boxes share no more than the line they cross along are
    /// one surface only where they lean apart less than the arrangement resolves a meeting at, and
    /// otherwise two, their meeting laid: a plate's top and the raised half of a lip's pad turned
    /// `1e-3` rad across the line they share are two, and a foot's meeting with each is laid on
    /// that face.
    ///
    /// **Several solids taken together as the second operand are each classed with the faces of the first
    /// near it, and never with one another** (#1916, `Known::parts`): in its turn each would be read
    /// against those alone, and two pockets' walls on one plane are met by the plate's top each in its
    /// own plane's line. Two parts are in one class only by a face of the first both are near (a boss's
    /// foot and another's on one top), whose surface then stands for it as it does for each: where it
    /// does not, or two faces of the first do in different bits, which part would have read which is
    /// not told, and the parts are refused together.
    fn classed(&mut self) -> Result<(),KernelError> {
        let reach = self.tol.on_curve();
        let mut faces: Vec<(Side,usize)> = Vec::new();
        for s in self.solids.all() {
            for fi in 0..self.solids[s].faces().len() {
                if self.clear[s][fi] || self.solids[s].faces()[fi].loops.is_empty() { continue }
                faces.push((s,fi));
            }
        }
        let faces: Vec<(Side,usize,Box3)> = crate::util::par::over(MANY,&faces,|&(s,fi)|
            (s,fi,super::flush::face_box(self.solids[s],&self.solids[s].faces()[fi])));
        let surface = |k: usize| &self.solids[faces[k].0].faces()[faces[k].1].surface;
        // each class rooted at its lowest face, the lower root kept where two are joined (so the
        // classes are the same whichever order the pairs are read in)
        let mut of = crate::util::union_find::UnionFind::new(faces.len());
        let boxes: Vec<Box3> = faces.iter().map(|f| f.2).collect();
        let parts: Vec<&[u32]> = match &self.near_parts {
            Some(near) => faces.iter().map(|&(s,fi,_)| &near[s][fi][..]).collect(),
            None => Vec::new(),
        };
        // (whether two lists in order hold one part both)
        let meet = |a: &[u32],b: &[u32]| {
            let (few,many) = if a.len() <= b.len() { (a,b) } else { (b,a) };
            few.iter().any(|p| many.binary_search(p).is_ok())
        };
        classed_pairs(&boxes,&surface,self.tol,&mut |i,j| {
            if !parts.is_empty() && !meet(parts[i],parts[j]) { return false }
            let (ri,rj) = (of.find(i),of.find(j));
            if ri == rj { return true }
            let (a,b) = (surface(i),surface(j));
            let one = a.kind() == b.kind() && super::tolerant::one_surface(a,boxes[i],b,boxes[j],self.tol);
            if one { of.union(ri.min(rj),ri.max(rj)); }
            one
        });
        // each class's faces, in order of the lowest operand's lowest face
        let mut classes: BTreeMap<usize,Vec<usize>> = BTreeMap::new();
        for i in 0..faces.len() { let r = of.find(i); classes.entry(r).or_default().push(i); }
        for members in classes.values() {
            let holds = |r: usize| members.iter().all(|&m| m == r
                || super::ssi::same_over(surface(r),surface(m),reach,faces[m].2));
            let rep = members.iter().copied().find(|&r| holds(r)).unwrap_or(members[0]);
            if !parts.is_empty() && members.iter().any(|&m| parts[m] != parts[members[0]]) {
                let ours = || members.iter().filter(|&&m| faces[m].0 == Side::A);
                if faces[rep].0 != Side::A || !holds(rep) || ours().any(|&m| surface(m) != surface(rep)) {
                    return Err(KernelError::failed("operands taken together share a surface no one face of the solid stands for"))
                }
            }
            let mut region = super::geom::EMPTY;
            for &m in members { super::geom::widen(&mut region,faces[m].2); }
            let all: Vec<&Surface> = members.iter().map(|&m| surface(m)).collect();
            // (a wall swept to several lengths, by one as long as all of them)
            let wall = if all.len() > 1 { super::ssi::whole_wall(surface(rep),&all) } else { None };
            let i = self.shared.class(wall.as_ref().unwrap_or(surface(rep)),&all,region,self.tol);
            for &m in members { self.surface_of.insert((faces[m].0,faces[m].1),i); }
        }
        Ok(())
    }

    /// **An operand's own edge is its two faces' surfaces' meeting where they touch along it**
    /// (#976, #711): a lobe's arc drawn to end on a blend's through points rounded to five decimals
    /// is tangent to it but for that rounding — the two cylinders cross at the joint at 1e-6 rad and
    /// again micrometres on, a lens thinner than the tolerance between, or pass a hair apart. That
    /// contact is a double root, placed by the surfaces alone only to the band over which they stay
    /// within the tolerance of each other; the edge, which both faces end on, places it. So where
    /// another operand has a face on either surface (a boss on the lobe's own circle), what their
    /// closed form finds in that band beside the edge is the edge's own curve, once, for every phase
    /// that asks: nothing is left a second line beside it, a face either side. A crossing past the
    /// band, the two parted between it and the edge (`touching_between`), is another, and stays.
    ///
    /// **And so where the edge bounds one of the two surfaces alone and lies on the other, another
    /// operand's**: a groove's side drawn tangent to a pocket's end, its own end's corner on the
    /// pocket's wall, touches that wall at the corner's edge, and not six micrometres along it where
    /// the plane and the cylinder come nearest, a vertex beside the corner and no edge between. Of a
    /// straight edge alone, two walls touching along a ruling: how far beside the ruling they stay
    /// within reach goes down with their radii, where a torus lies on a plane as far beside its
    /// circle however small that is, and another circle within it, a pinhole's own, is another edge.
    fn seamed(&mut self) {
        use super::geom::Curve;
        let tol = self.tol;
        let mut on: Vec<BTreeSet<Side>> = Vec::new();
        for (&(s,_),&i) in &self.surface_of {
            if on.len() <= i { on.resize(i+1,BTreeSet::new()); }
            on[i].insert(s);
        }
        // each operand's round walls, and its planes: what an edge may lie on of another's
        let walls: Vec<(Side,usize)> = self.solids.all().flat_map(|s| {
            let solid: &'a Brep = self.solids[s];
            solid.faces().iter().enumerate().filter(|(_,f)| matches!(f.surface,super::geom::Surface::Plane(_) | super::geom::Surface::Cylinder(..)))
                .map(move |(fi,_)| (s,fi)).collect::<Vec<_>>()
        }).collect();
        for s in self.solids.all() {
            let solid: &'a Brep = self.solids[s];
            let mut sides: Vec<Vec<usize>> = vec![Vec::new();solid.edges().len()];
            for (fi,f) in solid.faces().iter().enumerate() {
                let Some(&i) = self.surface_of.get(&(s,fi)) else { continue };
                for co in f.loops.iter().flatten() { if !sides[co.edge.index()].contains(&i) { sides[co.edge.index()].push(i) } }
            }
            for (e,sides) in solid.edges().iter().zip(&sides) {
                let EdgeCurve::Curve(c) = &e.curve else { continue };
                if !matches!(c,Curve::Line {..} | Curve::Circle(..)) { continue }
                let at: Vec<V> = (0..=4).map(|k| c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/4.)).collect();
                if let &[i,j] = &sides[..] {
                    if [i,j].iter().any(|&i| on[i].iter().any(|&o| o != s)) { self.seam(s,i,j,c,&at) }
                }
                // (and, a straight one, beside a wall of another operand's it lies on as near, which
                // one of its own two faces touches there)
                if !matches!(c,Curve::Line {..}) { continue }
                let mut ebox = super::geom::EMPTY;
                for &p in &at { super::geom::widen(&mut ebox,(p,p)); }
                for (o,fi) in walls.iter().copied().filter(|&(o,_)| o != s) {
                    if !overlap(&ebox,&self.boxes[o][fi],self.near) { continue }
                    let j = self.surface_index(o,fi);
                    if sides.contains(&j) || !at.iter().all(|&p| self.shared.surface(j).implicit(p).abs() <= tol.on_curve()) { continue }
                    for &i in sides { self.seam(s,i,j,c,&at) }
                }
            }
        }
    }

    /// Surfaces `i` and `j`'s meeting settled on `c`, an edge of operand `s` through the points `at`
    /// which lies on both, where the two touch along it and it is not their meeting as found
    /// (`seamed`).
    ///
    /// **Each edge of theirs, not the first alone** (#976): two walls crossing a few micrometres deep
    /// meet in two lines, and a strip of a third wall between may have an edge beside each. Settling
    /// the first gives the two surfaces' meeting (`Shared::settle`), which is no caller's own given
    /// meeting and leaves its other curves to be settled; stopped there, a groove's wall ran through
    /// the strip's one corner and 0.7 micrometres past its other, and the strip closed at neither.
    /// (An edge no curve still unsettled is beside settles nothing more.)
    fn seam(&mut self,s: Side,i: usize,j: usize,c: &super::geom::Curve,at: &[V]) {
        use super::geom::Curve;
        let tol = self.tol;
        let settled = self.shared.settled(i,j).to_vec();
        if self.shared.given(i,j) && settled.is_empty() { return }
        let (a,b) = (self.shared.surface(i).clone(),self.shared.surface(j).clone());
        let touching = |p: &V| norm(crate::util::space::cross(a.gradient(*p),b.gradient(*p))) < super::ssi::SHALLOW;
        if !at.iter().all(touching) { return }
        let Ssi::Curves(found) = self.shared.meeting(i,j,tol) else { return };
        // which of the curves found are the edge: each point of it nowhere parted from that curve
        let is_edge = |k: &Curve| k.kind() == c.kind()
            && at.iter().all(|&p| touching_between(&a,&b,p,k.point(k.inverse(p)),tol));
        let (beside,kept): (Vec<Curve>,Vec<Curve>) = found.into_iter().partition(|k| !settled.contains(k) && is_edge(k));
        if beside.is_empty() && !settled.is_empty() { return }
        if matches!(&beside[..],[k] if at.iter().all(|&p| k.passes(p,tol.length()))) { return }
        if super::debug() { eprintln!("brep: an edge of {} near {:?} is the meeting of the two surfaces touching along it, for {} found",s.name(),at[2],beside.len()) }
        self.shared.settle(i,j,c.clone(),kept);
    }

    /// **Where two edges cross at `root` (the first's parameter there, and the point) beside an edge
    /// a face of each touches the other's along** (`seamed`): on that edge — the boss's rim on the
    /// lobe's own circle, drawn in the plate's bottom, crosses the blend's arc at the joint and
    /// not again micrometres on — and else where they were found to.
    ///
    /// **And so where an edge crosses a face's surface** (`theirs` the face alone, `lies` whether a
    /// point is on it): a pocket's rim, its wall touching a groove's side along the groove's corner,
    /// crosses that side where the plate's top cuts it too, a line crossing the rim's circle at the
    /// corner and again 22 micrometres on, the two nowhere a tolerance apart between; read there, a
    /// second vertex stood by the corner, both walls leaving the edge between them straight down.
    fn on_settled(&mut self,(c,mine,s): (&super::geom::Curve,&[usize],Side),(lies,theirs,other): (&dyn Fn(V) -> bool,&[usize],Side),root: (f64,V)) -> (f64,V) {
        let reach = self.tol.on_curve();
        for &h in mine { for &g in theirs {
            let (i,j) = (self.surface_index(s,h),self.surface_index(other,g));
            for k in self.shared.settled(i,j) {
                let q = k.point(k.inverse(root.1));
                let t = c.inverse(q);
                if distance(c.point(t),q) > reach || !lies(q) { continue }
                if !touching_between(self.shared.surface(i),self.shared.surface(j),root.1,q,self.tol) { continue }
                return (c.period().map_or(t,|p| super::geom::around(t,root.0-0.5*p,p)),q)
            }
        } }
        root
    }

    /// **What an edge bounding operand `s`'s faces `bounds` is known to meet operand `other`'s face
    /// `fi`'s surface on** (#990): an edge lies in each of its own faces' surfaces, so it meets
    /// that surface only where one of those does. All along it where one of its faces lies on that
    /// very surface (`Met::Same`: a rolled fill's crease, a fitted meeting of a sphere and a
    /// cylinder, against the cylinder a ring's cap lies on); else on what each meeting of a face
    /// of its own with that surface that is known (`meeting::Shared::known`) is on, whatever the
    /// other faces it bounds do. Each meeting asked with the lower operand's surface first, as `meetings` asks it,
    /// so it is found once. `None` where no meeting is known.
    fn known(&mut self,s: Side,bounds: &[usize],other: Side,fi: usize,c: &Curve) -> Option<Met> {
        let (tol,j) = (self.tol,self.surface_index(other,fi));
        let own: Vec<usize> = bounds.iter().map(|&h| self.surface_index(s,h)).collect();
        if own.contains(&j) { return Some(Met::Same) }
        // **an edge lies on every surface it is given on** (#880 N4): a surface whose meeting with
        // one of its own faces' was given with the edge's own curve among its curves holds the
        // edge too, so the edge meets `j` where that surface's given meeting with `j` crosses it
        // as well. A wall's rim carried onto the start pose's face, given as their meeting, crossed
        // a fan there where the pose's face's given cut with that fan crosses it; the wall and the
        // fan given apart, no vertex was laid there, and the walk round the pose's face, its two
        // meetings crossing where no vertex was, closed in one cycle holding the buried side and
        // the bounding side both
        let besides: Vec<usize> = own.iter().flat_map(|&k| self.shared.given_holding(k,c)).filter(|k| !own.contains(k)).collect();
        if besides.contains(&j) { return Some(Met::Same) }
        let (mut curves,mut touches,mut any,mut given) = (Vec::new(),Vec::new(),false,true);
        for k in own {
            match if s < other { self.shared.known(k,j,tol) } else { self.shared.known(j,k,tol) } {
                Some(Met::Same) => return Some(Met::Same),
                Some(Met::On(cs,ts,g)) => { curves.extend(cs); touches.extend(ts); any = true; given &= g }
                None => {}
            }
        }
        for k in besides {
            if !self.shared.given(k,j) { continue }
            curves.extend(self.shared.given_curves(k,j));
            touches.extend(self.shared.given_touches(k,j));
        }
        any.then_some(Met::On(curves,touches,given))
    }

    /// **The surface a meeting with face `fi` of solid `s` is traced on** (#1013 T2): a sheet's net
    /// cut down to the part of it the faces of its surface class on that net use — the union of
    /// their grown parameter boxes (`Located::grown_parameters`) — else the face's own surface. A net
    /// may run on past its faces and fold back over them, its other layer within a few
    /// ten-thousandths of a face: a march over the whole net traced the meeting there (a wall
    /// `x = 2/5` across a folded patch, traced along the layer beneath the face), and the edges
    /// read against it crossed the other layer. The class's part, not the face's: a meeting is
    /// traced once for every face of the class, and cut at one face's edge it would stop there,
    /// the next face never traced. A class whose faces lie on more than one net is left whole.
    fn traced_on(&self,s: Side,fi: usize) -> Surface {
        let surface = &self.solids[s].faces()[fi].surface;
        let Surface::BSpline(frame,net) = surface else { return surface.clone() };
        let Some(&class) = self.surface_of.get(&(s,fi)) else { return surface.clone() };
        let mut cut = self.traced_on.lock().unwrap_or_else(|e| e.into_inner());
        cut.entry(class).or_insert_with(|| {
            let members: Vec<(Side,usize)> = self.surface_of.iter().filter(|&(_,&i)| i == class).map(|(&k,_)| k).collect();
            if members.iter().any(|&(t,g)| self.solids[t].faces()[g].surface != *surface) { return None }
            let mut bx = [[f64::INFINITY,f64::NEG_INFINITY];2];
            for &(t,g) in &members {
                let b = self.located[t].grown_parameters(g);
                for k in 0..2 { bx[k] = [bx[k][0].min(b[k][0]),bx[k][1].max(b[k][1])] }
            }
            let [u,v] = bx;
            if !(u[1] > u[0] && v[1] > v[0]) || bx == net.domain() { return None }
            Some(Surface::BSpline(*frame,std::sync::Arc::new(net.segment(u,v))))
        }).clone().unwrap_or_else(|| surface.clone())
    }

    /// Edge `i` of solid `s`'s index among the working edges.
    fn working(&self,s: Side,i: usize) -> usize { self.first_edge[s]+i }

    /// Whether operand `s`'s face `f` and operand `o`'s face `g` are met (`Meet`): always, but in a
    /// trim.
    fn met(&self,s: Side,f: usize,o: Side,g: usize) -> bool { self.meet.is_none_or(|m| m([s.0,f],[o.0,g])) }

    /// A working edge added, cut nowhere yet: its index.
    fn add_edge(&mut self,curve: EdgeCurve,t: [f64;2],v: [u32;2]) -> usize {
        self.edges.push(WEdge {curve,t,v,gap:0.,source:None,witness:None});
        self.cuts.push(Vec::new());
        self.edges.len()-1
    }

    /// The box two faces' meeting is sought over, of two operands: what their boxes share, each with
    /// room about it (`roomy`).
    fn shared(&self,faces: Two) -> Box3 {
        let [a,b] = [0,1].map(|k| roomy(self.boxes[faces.s[k]][faces.f[k]]));
        (std::array::from_fn(|k| a.0[k].max(b.0[k])),std::array::from_fn(|k| a.1[k].min(b.1[k])))
    }

    /// **Phase 1**: every edge against every face of the other solid. Where it crosses, a vertex
    /// on both, the edge cut there; where it lies in the face's surface, cut only where it crosses
    /// the face's own edges.
    fn crossings(&mut self) -> Result<Crossings,KernelError> {
        let (tol,pad) = (self.tol,self.pad);
        let n = self.solids.0.len();
        let mut found = Crossings {
            on_face: Sides::new(n,|s| vec![Vec::new();self.solids[s].faces().len()]),
            past_face: Sides::new(n,|s| vec![Vec::new();self.solids[s].faces().len()]),
            dropped: Sides::new(n,|s| vec![Vec::new();self.solids[s].faces().len()]),
            along_face: Sides::new(n,|s| vec![Vec::new();self.solids[s].faces().len()]),
            loose: Vec::new(),
            beside: vec![Vec::new();self.edges.len()],
            off: BTreeMap::new(),
            stands_off: false,
        };
        // the faces each edge bounds
        let bounded: Sides<Vec<Vec<usize>>> = Sides::new(n,|s| {
            let sol = self.solids[s];
            let mut out = vec![Vec::new();sol.edges().len()];
            for (fi,f) in sol.faces().iter().enumerate() {
                for c in f.loops.iter().flatten() { if !out[c.edge.index()].contains(&fi) { out[c.edge.index()].push(fi); } }
            }
            out
        });
        // every edge against every face of another operand whose box its samples' box meets, in
        // order: read on every core — each reading the edge's curve and the face's surface alone —
        // then each taken in that order, as one after another would be (a build passing its budget
        // among them reads them again one after another: `par::map_in_order`)
        let mut asked: Vec<(Side,Side,usize,usize,&super::topo::Edge,&Curve,f64)> = Vec::new();
        for s in self.solids.all() {
          // The speed, bounds and sample box depend on the source edge
          // alone. Preserve the original operand and edge visitation order.
          let broad: Vec<_> = self.solids[s].edges().iter().map(|_| std::cell::OnceCell::new()).collect();
          for other in self.solids.all().filter(|&o| o != s) {
            let theirs = self.solids[other];
            for (i,e) in self.solids[s].edges().iter().enumerate() {
                let EdgeCurve::Curve(c) = &e.curve else { continue };
                // a sampled chord may cut inside its curve's bulge: pad by the sagitta's bound
                let (speed,bounds,samples) = broad[i].get_or_init(|| (
                    c.speed(),
                    (!matches!(c,Curve::Traced(_))).then(|| c.bounds(e.t)),
                    std::cell::OnceCell::new(),
                ));
                let sag = speed*(e.t[1]-e.t[0])/32.;
                if bounds.as_ref().is_some_and(|b| !overlap(b,&self.reach[other],self.near+sag)) { continue }
                let ebox = samples.get_or_init(|| {
                    let mut bx = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
                    for j in 0..=32 {
                        let p = c.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/32.);
                        for k in 0..3 { bx.0[k] = bx.0[k].min(p[k]); bx.1[k] = bx.1[k].max(p[k]); }
                    }
                    bx
                });
                for fi in 0..theirs.faces().len() {
                    if !overlap(ebox,&self.boxes[other][fi],self.near+sag) { continue }
                    // (in a trim, an edge is met with a face only where a face it bounds is)
                    if !bounded[s][i].iter().any(|&h| self.met(s,h,other,fi)) { continue }
                    asked.push((s,other,i,fi,e,c,*speed));
                }
            }
          }
        }
        // **an edge against a surface it is known to meet on** (#990): an edge lies in each of its
        // own faces' surfaces, so it meets another operand's surface only where one of those meets
        // it. Where those meetings are known — given (#880 Q1b), or found in closed form (#962's 7)
        // — the edge is read against them by one rule (`known`, `on_known`).
        let known: Vec<Option<Met>> = asked.iter().map(|&(s,other,i,fi,_,c,_)| self.known(s,&bounded[s][i],other,fi,c)).collect();
        // (and, of those found in closed form, whose curves: each face the edge bounds, its own)
        let by_face: Vec<Vec<Vec<Curve>>> = asked.iter().zip(&known).map(|(&(s,other,i,fi,..),known)| {
            if !matches!(known,Some(Met::On(_,_,false))) { return Vec::new() }
            let j = self.surface_index(other,fi);
            bounded[s][i].iter().map(|&h| { let k = self.surface_index(s,h); self.shared.exact_curves(k,j) })
                .filter(|cs| !cs.is_empty()).collect()
        }).collect();
        // **an edge in a surface a hair off the other's crosses it where it does, and not where it
        // comes within the tolerance** (#1973): the two stand so near that the tolerance is a way along
        // the edge, a rim seven tolerances through a wall from one side to the other was a touch half
        // way, and a seam's crossing its end. Their branches are known, and those the edge crosses
        let hair: Vec<bool> = asked.iter().map(|&(s,other,i,fi,..)| {
            let j = self.surface_index(other,fi);
            bounded[s][i].iter().any(|&h| { let k = self.surface_index(s,h); self.shared.branches(k,j).is_some() })
        }).collect();
        let (solids,boxes,located,near) = (&self.solids,&self.boxes,&self.located,self.near);
        let bounded = &bounded;
        // (and the faces that come to each vertex: an edge's end is a corner where one not its own does)
        let met_at: Sides<Vec<Vec<usize>>> = Sides::new(n,|s| solids[s].faces_at());
        // Lazily build the support hulls only where the known meetings
        // still require a search. Each cache expires with this arrangement.
        let edges: Sides<Vec<_>> = Sides::new(n,|s| solids[s].edges().iter().map(|_| std::sync::OnceLock::new()).collect());
        let faces: Sides<Vec<_>> = Sides::new(n,|s| solids[s].faces().iter().map(|_| std::sync::OnceLock::new()).collect());
        // (and the curves given with each face sampled once for all the edges read against them)
        let samplings: Sides<Vec<super::meeting::Samplings>> = Sides::new(n,|s| solids[s].faces().iter().map(|_| Default::default()).collect());
        let read = crate::util::par::map_in_order(&asked.iter().zip(&known).zip(&by_face).zip(&hair).collect::<Vec<_>>(),|&(((&(s,other,i,fi,e,c,speed),known),by_face),&hair)| {
            let started = crate::util::clock::Instant::now();
            // an edge measured off its surfaces by more than the tolerance (a fitted contact's
            // `tol`, `Brep::measure_tolerances`) is read at its own: it lies in a face it is
            // that near
            let surface = &solids[other].faces()[fi].surface;
            if hair {
                let sharp = Tol::new(tol.length()*SHARP);
                let edge = edges[s][i].get_or_init(|| ruled::Edge::new(c,e.t));
                if let Meets::At(roots) = edge.within(e.t,located[other].read_surface(fi),sharp,boxes[other][fi],near) {
                    let mut out: Vec<(f64,bool)> = Vec::with_capacity(roots.len());
                    // (and where the two stand nearer than that, along a torus's seam leaning about its own
                    // centre, where the edge crosses a branch outright: in space, and not by how deep)
                    let crossed: Vec<f64> = bounded[s][i].iter().filter_map(|&h| self.shared.branches(self.surface_of[&(s,h)],self.surface_of[&(other,fi)]))
                        .flat_map(|b| &b.curves).flat_map(|g| across_branch(c,e.t,g,tol)).collect();
                    let roots = roots.into_iter().map(|(x,touch)| {
                        // (round a closed edge the nearer way)
                        let by = |y: f64| c.period().map_or(y-x,|p| (y-x)-p*((y-x)/p).round());
                        let flat = |y: f64| (0..=8).all(|k| surface.implicit(c.point(x+by(y)*k as f64/8.)).abs() <= sharp.length());
                        crossed.iter().copied().filter(|&y| flat(y)).min_by(|&a,&b| by(a).abs().total_cmp(&by(b).abs())).map_or((x,touch),|y| (y,false))
                    });
                    for (x,touch) in roots {
                        let end = e.t.into_iter().find(|&t| distance(c.point(t),c.point(x)) <= tol.on_curve());
                        let at = (end.unwrap_or(x),touch || end.is_some());
                        if !out.iter().any(|r| r.0 == at.0) { out.push(at) }
                    }
                    return (Meets::At(out),started.elapsed().as_secs_f64())
                }
            }
            let fine = tol;
            let tol = tol.max(e.tol());
            // (searched on the face's own stretch of a sheet, `Located::read_surface`: none past
            // its parameters is a crossing of the face, and a net running on past it, folded, can
            // leave the search nothing to contract, #1013)
            let edge = edges[s][i].get_or_init(|| ruled::Edge::new(c,e.t));
            let search = |t| edge.within(t,located[other].read_surface(fi),tol,boxes[other][fi],near);
            // Known curves can also be expensive to cross. Only skip
            // them for a gap from the entire original wall, before
            // restricting it to the face for the numerical search.
            let face = faces[other][fi].get_or_init(|| ruled::Face::new(surface));
            let meets = match known {
                Some(Met::Same) => Meets::Along,
                _ if edge.misses(face,tol,pad) => Meets::At(Vec::new()),
                None => search(e.t),
                Some(Met::On(curves,touches,given)) => on_known(c,e.t,speed,curves,touches,*given,surface,tol,&samplings[other][fi],search),
            };
            // a reading refused where a surface of the edge's own rests on the other's
            let meets = match meets {
                Meets::Refused(r) => {
                    let own: Vec<&Surface> = bounded[s][i].iter().map(|&h| &solids[s].faces()[h].surface).collect();
                    resting_on(c,e.t,&own,surface,tol,&search)
                        .unwrap_or(Meets::Refused(r))
                }
                meets => meets,
            };
            // (a crossing read at the edge's own looseness stands anywhere it comes that near: where
            // the edge crosses the surface outright, it is where it does)
            let meets = match meets {
                Meets::At(roots) if tol.length() > fine.length() && !roots.is_empty() => {
                    match edge.within(e.t,located[other].read_surface(fi),fine,boxes[other][fi],near) {
                        Meets::At(exact) if !exact.is_empty() => Meets::At(exact),
                        _ => Meets::At(roots),
                    }
                }
                meets => meets,
            };
            // (taken to its end at the arrangement's own tolerance, whatever the edge's: every other
            // edge crossing the same surfaces there is read at that, `at_its_ends`)
            let meets = at_its_ends(meets,c,e.t,surface,by_face,
                e.v.map(|v| met_at[s][v.index()].iter().any(|h| !bounded[s][i].contains(h))),fine);
            // (where no meeting of the two is known, it is traced, and through where they touch)
            let meets = if known.is_some() { meets } else {
                let own: Vec<&Surface> = bounded[s][i].iter().map(|&h| &solids[s].faces()[h].surface).collect();
                at_a_saddle(meets,c,&own,surface,fine)
            };
            (meets,started.elapsed().as_secs_f64())
        });
        // (how many were read and what they cost all told, said before any is acted on: a refusal
        // among them ends the arrangement before its phases are said, #942 F4)
        if self.say.timing {
            let all: f64 = read.iter().map(|r| r.1).sum();
            eprintln!("time: arrange: {} edges read against faces in {:.2} s of the cores' time, the slowest {:.2} s",read.len(),all,
                read.iter().map(|r| r.1).fold(0.,f64::max));
            let mut by: BTreeMap<(&str,&str),(usize,f64)> = BTreeMap::new();
            for (&(_,other,_,fi,_,c,_),r) in asked.iter().zip(&read) {
                let k = by.entry((c.kind(),self.solids[other].faces()[fi].surface.kind())).or_default();
                k.0 += 1;
                k.1 += r.1;
            }
            for ((ck,sk),(n,t)) in by { eprintln!("time: arrange:   {ck} against {sk}: {n} in {t:.2} s") }
        }
        // where an edge lying in a face's surface crosses the face's own edges, each read on a core
        // of its own: of the two curves alone, and laid in order below, up to the first refused
        let along: Vec<(usize,EdgeId)> = asked.iter().zip(&read).enumerate()
            .take_while(|(_,(_,r))| !matches!(r.0,Meets::Refused(_))).filter(|(_,(_,r))| matches!(r.0,Meets::Along))
            .flat_map(|(k,(&(_,other,_,fi,..),_))| {
                let edges: std::collections::BTreeSet<EdgeId> = self.solids[other].faces()[fi].loops.iter().flatten().map(|g| g.edge).collect();
                edges.into_iter().map(move |g| (k,g))
            }).collect();
        let crossed = crate::util::par::map_in_order(&along,|&(k,g)| -> Result<Vec<(f64,V)>,KernelError> {
            let (_,other,_,fi,e,c,_) = asked[k];
            let ge = &solids[other][g];
            let EdgeCurve::Curve(gc) = &ge.curve else { return Ok(Vec::new()) };
            // (where neither is a line or a conic — a round's contact along a sheet
            // crossing the sheet's rail — by their enclosures; left unsplit where those
            // say one runs along the other, as every edge along a face was before)
            Ok(crossings_within(&solids[other].faces()[fi].surface,c,e.t,gc,ge.t,tol)?
                .or_else(|| super::query::enclosed_within(c,e.t,gc,ge.t,tol)).unwrap_or_default())
        });
        let mut crossed = along.into_iter().zip(crossed).peekable();
        let planes = self.shared_planes();
        for (k,(&(s,other,i,fi,e,c,_),(meets,took))) in asked.iter().zip(read).enumerate() {
            let theirs = self.solids[other];
            let f = &theirs.faces()[fi];
            let we = self.working(s,i);
            self.say.edge_against_face(s,i,e,fi,f,took);
            match meets {
                // lying in the face's surface, it is split only where it crosses the face's
                // own edges, which no surface tells: each crossing a vertex on both (a
                // fillet's contact circle laid on a cylinder across the cylinder's seam)
                Meets::Along => {
                    found.along_face[other][fi].push(we);
                    while let Some(((_,g),roots)) = crossed.next_if(|((at,_),_)| *at == k) {
                        let EdgeCurve::Curve(gc) = &theirs[g].curve else { continue };
                        let mut last = None;
                        for root in roots? {
                            let lies = |q: V| gc.passes(q,tol.on_curve());
                            let (t,q) = self.on_settled((c,&bounded[s][i],s),(&lies,&bounded[other][g.index()],other),root);
                            // (either edge's own corner, where the crossing is one its end stands past)
                            let lean = |q: V| {
                                let (a,b) = (c.tangent(c.inverse(q)),gc.tangent(gc.inverse(q)));
                                norm(crate::util::space::cross(a,b))/(norm(a)*norm(b))
                            };
                            let on = |q: V| c.passes(q,tol.on_curve());
                            let (t,q) = match (self.past_its_end(s,i,q,&lies,&lean),self.past_its_end(other,g.index(),q,&on,&lean)) {
                                (Some((k,p)),_) => (e.t[k],p),
                                (_,Some((_,p))) => { let u = c.inverse(p); (c.period().map_or(u,|period| around(u,t-0.5*period,period)),p) }
                                _ => (t,q),
                            };
                            let v = self.pool.at(q);
                            if last.replace(v) == Some(v) { continue }
                            self.say.along_crosses(s,i,c,fi,g.raw(),q);
                            self.cuts[we].push((t,v));
                            let wg = self.working(other,g.index());
                            if !found.beside[wg].contains(&v) { found.beside[wg].push(v); }
                            // on the boundary of every face that edge bounds: a meeting of the
                            // face beside it may end there (two fillets' faces and the face both
                            // roll on, touching one another at one point)
                            for &h in &bounded[other][g.index()] {
                                if !found.on_face[other][h].contains(&v) { found.on_face[other][h].push(v); }
                            }
                        }
                    }
                    // **and where a meeting of a face it bounds, known in closed form, crosses it in the
                    // surface it lies in** (#1956): two balls a few tolerances apart meet in a circle
                    // square to the line of their centres, and a rim of the one that lies within reach
                    // of the other all round is crossed by it all the same. Read as lying along alone,
                    // the circle had no vertex where it leaves the face
                    let across: Vec<(V,f64)> = match &known[k] {
                        Some(Met::On(curves,..)) => curves.iter().flat_map(|g| across_meeting(c,e.t,g,tol)).collect(),
                        _ if hair[k] => bounded[s][i].iter().filter_map(|&h| self.shared.branches(self.surface_of[&(s,h)],self.surface_of[&(other,fi)]))
                            .flat_map(|b| &b.curves).flat_map(|g| across_branch(c,e.t,g,tol)).map(|x| (c.point(x),x)).collect(),
                        _ => Vec::new(),
                    };
                    for (q,t) in across {
                        if self.located[other].face_place(fi,q) == Place::Out { continue }
                        if self.cuts[we].iter().any(|&(_,v)| distance(self.pool.pts[v as usize],q) <= tol.on_curve()) { continue }
                        let v = self.pool.at(q);
                        self.cuts[we].push((t,v));
                        if !found.on_face[other][fi].contains(&v) { found.on_face[other][fi].push(v); }
                    }
                }
                // a reading not proved refuses the Boolean, with its witness (#814 P3)
                Meets::Refused(r) => {
                    if self.say.debug {
                        eprintln!("brep: edge {i} of {} ({}) against face {fi} of {} ({}) refused: {r}",s.name(),c.kind(),other.name(),f.surface.kind());
                        let off: Vec<String> = (0..=8).map(|k| { let x = c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.); format!("{:.2e}",f.surface.implicit(x)) }).collect();
                        eprintln!("brep:   the edge from {:?} to {:?}, off the surface {}",c.point(e.t[0]),c.point(e.t[1]),off.join(" "));
                        let of: Vec<String> = bounded[s][i].iter().map(|&h| self.solids[s].faces()[h].name.joined()).collect();
                        eprintln!("brep:   the edge bounding {of:?}, the face named {:?}",f.name);
                    }
                    return Err(KernelError::from(r).saying(|m| format!("an edge met with a face: {m}"))
                        .of(About::Edge(i)).of(About::Face(fi)))
                }
                // (a touch is a double root, placed only to the square root of the tolerance:
                // where a face of the edge's own touches the surface along a curve, its crossing
                // with that curve, which `known` read it at)
                // (each settled onto the face's own stretch of a sheet, `Located::read_surface`, as it
                // was searched: on the whole net, a layer folded back a few ten-thousandths beneath
                // the face drew a root there, #1013 T2)
                Meets::At(roots) => { let mut last: Option<(f64,u32)> = None; for (t,touch) in roots {
                    let t = if touch { t } else { on_surface(c,e.t,self.located[other].read_surface(fi),t,tol).unwrap_or(t) };
                    let lies = |q: V| f.surface.implicit(q).abs() <= tol.on_curve();
                    let (t,q) = self.on_settled((c,&bounded[s][i],s),(&lies,&[fi],other),(t,c.point(t)));
                    let (t,q) = at_loose_vertex(e,self.solids[s].vertices(),c,&f.surface,(t,q),tol);
                    let lean = |q: V| {
                        let (n,d) = (f.surface.gradient(q),c.tangent(c.inverse(q)));
                        (crate::util::space::dot(n,d)/(norm(n)*norm(d))).abs()
                    };
                    let (t,q) = if touch { None } else { self.past_its_end(s,i,q,&lies,&lean) }.map_or((t,q),|(k,p)| (e.t[k],p));
                    // (**a touch is on the face where its foot on the surface is** (#711): the edge
                    // stands off the surface there, by up to the reach a touch is found within, and
                    // where the foot is on the face's boundary — a ball's own seam — the edge's point
                    // is off it as far and read outside, the touch lost)
                    let foot = touch.then(|| foot_under(self.located[other].read_surface(fi),q,tol)).flatten();
                    let mut place = self.located[other].face_place(fi,foot.unwrap_or(q));
                    // (**an edge on a plane two operands share crosses a face ending on that plane at its
                    // rim** (#976), however far off the plane the edge was measured)
                    let mut q = q;
                    if place == Place::Out && !touch {
                        if let Some(p) = self.on_shared_rim(&planes,(s,&bounded[s][i],e.tol()),(other,fi,&bounded[other]),q) { (q,place) = (p,Place::On); }
                    }
                    self.say.meets(s,i,c,fi,f,q,touch,place);
                    if place == Place::Out {
                        found.past_face[other][fi].push(q);
                        found.dropped[other][fi].push((we,t,q));
                        continue
                    }
                    found.stands_off |= foot.is_some_and(|f| distance(f,q) > tol.length());
                    let fresh = self.pool.pts.len();
                    // (**two edges crossing one branch within a vertex's reach of each other cross it at
                    // one vertex** (#1973): two rods' seams a hair apart, each met with the other's wall)
                    let beside = if hair[k] {
                        let j = self.surface_index(other,fi);
                        self.crossing_beside(s,&bounded[s][i],j,&found.on_face[s],c,t)
                    } else { None };
                    let (t,v) = beside.unwrap_or_else(|| (t,self.pool.at(q)));
                    self.cuts[we].push((t,v));
                    found.on_face[other][fi].push(v);
                    if e.tol() > tol.length() { for &h in &bounded[s][i] {
                        let off = found.off.entry((s,h,v)).or_insert(0.);
                        *off = off.max(e.tol());
                    } }
                    // (a second edge met at a vertex a root minted knows it no better than the first did:
                    // two rounds of a stem mirrored in its middle end each on the other's wall, their
                    // ends met by the other's round at one flat root, moved off the one edge alone)
                    if hair[k] { self.struck.insert(v); }
                    else if v as usize >= fresh || found.loose.iter().any(|l| l.vertex == v) { found.loose.push(Loose {edge:we,vertex:v,t,side:s,index:i,against:other,face:fi}); }
                    // (the edge off the surface between two crossings of it by more than the tolerance,
                    // they are two, #1950)
                    if let Some((before,w)) = last.replace((t,v)).filter(|l| l.1 != v) {
                        if self.leaves(&f.surface,c,[before,t],e.tol()) { self.apart.push([w,v]); }
                    }
                } },
            }
        }
        Ok(found)
    }

    /// The nearest vertex to `q` at which an edge on surface `j` crosses a face of `s` among `faces` a hair
    /// off it (`Shared::branches`), `on_face` the vertices found on `s`'s faces, where `c`, the edge
    /// crossing at `q`, is there too: it passes within `ON_CURVE` tolerances of it, and a branch does of
    /// the edge all the way between.
    fn crossing_beside(&mut self,s: Side,faces: &[usize],j: usize,on_face: &[Vec<u32>],c: &Curve,t: f64) -> Option<(f64,u32)> {
        let (q,reach) = (c.point(t),self.tol.on_curve());
        let mut near: Option<(f64,f64,u32)> = None;
        for &h in faces {
            let k = self.surface_index(s,h);
            let Some(b) = self.shared.branches(k,j) else { continue };
            for &v in &on_face[h] {
                let p = self.pool.pts[v as usize];
                let d = distance(p,q);
                if near.is_some_and(|n| d >= n.0) || d > self.tol.clear() || !c.passes(p,reach) { continue }
                let u = c.inverse(p);
                let u = c.period().map_or(u,|period| around(u,t-0.5*period,period));
                let along = |g: &Curve| (0..=4).all(|i| g.passes(c.point(t+(u-t)*i as f64/4.),reach));
                if d <= reach || b.curves.iter().any(along) { near = Some((d,u,v)) }
            }
        }
        near.map(|n| (n.1,n.2))
    }

    /// Whether the edge `c` leaves `s` by more than the tolerance, the edge's own `loose` where that is
    /// more, somewhere between `t`.
    fn leaves(&self,s: &Surface,c: &Curve,t: [f64;2],loose: f64) -> bool {
        let off = self.tol.max(loose).length();
        (1..BETWEEN).any(|k| s.implicit(c.point(t[0]+(t[1]-t[0])*k as f64/BETWEEN as f64)).abs() > off)
    }

    /// **A root found where an edge meets a surface flatly is known only as the stretch of the edge
    /// within the tolerance of it**: a crossing of the same edge found exactly inside that stretch (a
    /// fillet's contact, where its canal lies tangent to the face the edge lies in) is that root, and
    /// the vertex the root minted is no vertex at all. Returns those vertices: each such root's
    /// crossing takes its place in `cuts` and `on_face`.
    ///
    /// The crossing may be the edge's own cut, or one found beside it (`Crossings::beside`): where
    /// the other operand's edge lies along a face this edge bounds, and crosses this edge there. A
    /// circle on a torus at a sweep's end pose meets the fitted sheet that touches the torus along
    /// its rim (#880 R1, the tumbling torus): the sheet, a fit, crosses the circle twice within the
    /// tolerance of the touch, and a search proving each crossing (restricted Bézier enclosures,
    /// #873) finds the one inside the sheet's domain, 2.7e-4 off; the rim, lying along the torus's
    /// face, crosses the circle at the touch itself, and that crossing is the root.
    fn flat_roots(&mut self,crossings: &mut Crossings) -> std::collections::BTreeSet<u32> {
        let tol = self.tol;
        let loose = &crossings.loose;
        let rooted: std::collections::BTreeSet<(usize,u32)> = loose.iter().map(|l| (l.edge,l.vertex)).collect();
        let mut gone = std::collections::BTreeSet::new();
        // the faces with a corner at each of a solid's vertices, read the first time one is asked
        let mut corners: BTreeMap<Side,Vec<Vec<usize>>> = BTreeMap::new();
        for l in loose {
            let beside = &crossings.beside[l.edge];
            // (a root at a crossing found beside the edge is that crossing, wherever else along the
            // stretch another stands: a round's contact on a wall, crossed there by another round's
            // trimmed edge 1.6e-5 from where the contact ends at the next wall, #1154)
            if beside.contains(&l.vertex) { continue }
            let j = self.surface_index(l.against,l.face);
            let solids = Sides(self.solids.0.clone());
            let e = &solids[l.side].edges()[l.index];
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            let s = &solids[l.against].faces()[l.face].surface;
            let near = |t: f64| s.implicit(c.point(t)).abs() <= tol.max(e.tol()).flat();
            // out from the root each way, doubling, as far as the edge stays that near
            let reach = |dir: f64| {
                let (mut d,mut last) = (part::ROUNDED*(e.t[1]-e.t[0]).abs().max(part::NOUGHT),l.t);
                loop {
                    let t = (l.t+dir*d).clamp(e.t[0],e.t[1]);
                    if !near(t) { return last }
                    last = t;
                    if t == e.t[0] || t == e.t[1] { return last }
                    d *= 2.;
                }
            };
            let (lo,hi) = (reach(-1.),reach(1.));
            let bounding = solids[l.side].faces_on(EdgeId::new(l.index));
            // the edge's own cuts, then the crossings found beside it and the points found on both
            // faces it bounds (a corner of the other operand on the edge, each of whose edges
            // touches one of them), each where it stands on the edge's stretch
            let on_both: Vec<u32> = match bounding[..] {
                [f,g] => crossings.on_face[l.side][f].iter().copied()
                    .filter(|v| crossings.on_face[l.side][g].contains(v) && !beside.contains(v)).collect(),
                _ => Vec::new(),
            };
            // (and an end of its own, where a face of its own solid on that very surface has it for a
            // corner: the edge meets the surface there, whatever root the search read beside it;
            // the few faces there asked their surface, not every face of the solid, #589)
            let corners = corners.entry(l.side).or_insert_with(|| solids[l.side].faces_at());
            let own_ends: Vec<(f64,u32)> = e.v.iter().zip(e.t).filter_map(|(v,t)| {
                corners[v.index()].iter().any(|&g| self.surface_index(l.side,g) == j)
                    .then(|| (t,self.pool.at(solids[l.side].vertices()[v.index()].p)))
            }).collect();
            let found_beside = beside.iter().chain(&on_both).filter(|&&w| !self.cuts[l.edge].iter().any(|&(_,u)| u == w))
                .filter_map(|&w| super::tolerant::on_stretch(c,e.t,self.pool.pts[w as usize],tol.max(e.tol())).map(|t| (t,w)));
            let exact = self.cuts[l.edge].iter().copied().chain(found_beside).chain(own_ends)
                .filter(|&(t,w)| w != l.vertex && !rooted.contains(&(l.edge,w)) && t >= lo && t <= hi)
                .min_by(|x,y| (x.0-l.t).abs().total_cmp(&(y.0-l.t).abs()));
            let Some((at,w)) = exact else { continue };
            // (**the edge leaving the surface by more than the tolerance between the two, they are two**
            // (#1950): it goes out through the surface at the one and back at the other, however near
            // it stays. A boss's seam leaning a hair off square to the edge its foot crosses leaves the
            // wall that foot sweeps 7.5e-7, over 0.048 from the seam's foot to where the wall's other
            // meeting with the boss crosses it; taken to the seam's foot, the meeting crossed the seam
            // at no vertex, and two cells joined round it)
            if self.leaves(s,c,[l.t,at],e.tol()) {
                self.apart.push([l.vertex,w]);
                continue
            }
            // (a crossing on a meeting given — or found in closed form — between a face the edge
            // bounds and that surface is where the edge crosses those curves, exactly, however
            // shallowly the edge meets the surface: two sheets of a sweep crossing along a path at
            // a degree, the rim of one crossing the other was moved onto another cut of the rim
            // 1.6e-4 along it, off the path; a ball's short edge lying flat against a cylinder that
            // touches the ball round a great circle, its crossing of that circle moved to its far
            // end, a millimetre off)
            // It is that crossing where it lies on every such curve its faces have with the surface:
            // beside a touch it stands on one of them for micrometres past the crossing (a round's
            // contacts with a carrier and the plan's arc, on the edge those two meet in: a root
            // 1.8e-5 along the one from the corner both end at)
            let q = self.pool.pts[l.vertex as usize];
            let known: Vec<bool> = bounding.iter().filter_map(|&h| {
                let k = self.surface_index(l.side,h);
                let curves = self.shared.exact_curves(k,j);
                (!curves.is_empty()).then(|| curves.iter().any(|g| g.passes(q,tol.on_curve())))
            }).collect();
            let on_given = !known.is_empty() && known.iter().all(|&on| on);
            if on_given { continue }
            self.say.flat_root(self.pool.pts[l.vertex as usize],self.pool.pts[w as usize]);
            self.cuts[l.edge].retain(|&(_,u)| u != l.vertex);
            if !self.cuts[l.edge].iter().any(|&(_,u)| u == w) { self.cuts[l.edge].push((at,w)); }
            for u in crossings.on_face[l.against][l.face].iter_mut() { if *u == l.vertex { *u = w } }
            gone.insert(l.vertex);
        }
        gone
    }

    /// **Phase 2**: every pair of faces whose boxes meet, their surfaces' meeting — in closed
    /// form, or traced (`traced_meeting`) — cut at the points both faces put on it, its spans
    /// laid as working edges where they lie in both faces.
    fn meetings(&mut self,crossings: &Crossings) -> Result<Meetings,KernelError> {
        let mut found = Meetings {ssi_edges:Vec::new(),same_pairs:Vec::new(),along_edges:Vec::new(),given_along:Vec::new()};
        let sides: Vec<Side> = self.solids.all().collect();
        // every two faces of two operands whose boxes meet, the lower operand first
        let mut pairs: Vec<(Two,Option<usize>)> = Vec::new();
        // two nets proved apart or not (`separated_nets`), once for every two faces on them and each
        // on a core of its own: the proof reads the nets alone (only looked up, so the addresses
        // order nothing)
        let mut asked: BTreeMap<[*const super::nurbs::Net;2],usize> = BTreeMap::new();
        let mut nets: Vec<[&super::nurbs::Net;2]> = Vec::new();
        for (k,&sa) in sides.iter().enumerate() { for &sb in &sides[k+1..] {
            for fa in 0..self.solids[sa].faces().len() { for fb in 0..self.solids[sb].faces().len() {
                if !overlap(&self.boxes[sa][fa],&self.boxes[sb][fb],self.near) || !self.met(sa,fa,sb,fb) { continue }
                let proof = match (&self.solids[sa].faces()[fa].surface,&self.solids[sb].faces()[fb].surface) {
                    (Surface::BSpline(_,a),Surface::BSpline(_,b)) => Some(*asked.entry([std::sync::Arc::as_ptr(a),std::sync::Arc::as_ptr(b)])
                        .or_insert_with(|| { nets.push([&**a,&**b]); nets.len()-1 })),
                    _ => None,
                };
                pairs.push((Two {s:[sa,sb],f:[fa,fb]},proof))
            } }
        } }
        let pad = self.pad;
        let apart = crate::util::par::map_in_order(&nets,|[a,b]| separated_nets(a,b,pad));
        let pairs: Vec<Two> = pairs.into_iter().filter(|(_,p)| !p.is_some_and(|k| apart[k])).map(|(two,_)| two).collect();
        // each face's surface's index, and the box the faces on each surface fill: where a meeting of
        // two surfaces with no closed form is traced, once for every two faces on them
        let mut filled: BTreeMap<usize,Box3> = BTreeMap::new();
        for faces in &pairs {
            for k in 0..2 {
                let key = (faces.s[k],faces.f[k]);
                let i = self.surface_index(key.0,key.1);
                super::geom::widen(filled.entry(i).or_insert(super::geom::EMPTY),roomy(self.boxes[key.0][key.1]));
            }
        }
        // **the meetings traced of every two surfaces, read on every core** before the pairs are laid
        // in order: each two surfaces' pairs traced in that order, each knowing the curves its
        // predecessors traced, as the order lays them — a function of the faces and phase 1's
        // findings alone, from no warm start (`util::par`), so the arrangement is the same however
        // they were shared out. **A build under a budget traces them so too, and in order only where
        // the budget stops it** (`util::par::map_in_order`'s rule): the meter put back where it stood
        // and the pairs traced as they are laid, so a build refused stops where it always does — the
        // spiroid's plug, built through `sweeps::cut_from`, traced on one core in 33 s, 9 on four.
        // **One thread traces them so too**: traced as they are laid, each search began where the last
        // ended, and one core's solid and the page's were not the bits of several's
        let meter = crate::util::meter::current();
        let mut first: BTreeMap<usize,Result<Vec<Curve>,KernelError>> = BTreeMap::new();
        if !meter.as_ref().is_some_and(|m| m.stopped()) {
            let mark = meter.as_ref().map(|m| m.mark());
            let mut group_of: BTreeMap<(usize,usize),usize> = BTreeMap::new();
            let mut groups: Vec<(Box3,Vec<(usize,Two)>)> = Vec::new();
            for (k,faces) in pairs.iter().enumerate() {
                let ids = [0,1].map(|j| self.surface_of[&(faces.s[j],faces.f[j])]);
                let key = (ids[0].min(ids[1]),ids[0].max(ids[1]));
                let g = match group_of.get(&key) {
                    Some(&g) => g,
                    None => {
                        if !matches!(self.shared.meeting(ids[0],ids[1],self.tol),Ssi::Traced) || !self.shared.traced(ids[0],ids[1]).is_empty()
                            || self.shared.branches(ids[0],ids[1]).is_some() { continue }
                        let (fi,fj) = (filled[&ids[0]],filled[&ids[1]]);
                        groups.push(((std::array::from_fn(|k| fi.0[k].max(fj.0[k])),std::array::from_fn(|k| fi.1[k].min(fj.1[k]))),Vec::new()));
                        group_of.insert(key,groups.len()-1);
                        groups.len()-1
                    }
                };
                groups[g].1.push((k,*faces));
            }
            let this = &*self;
            let read = crate::util::par::map(&groups,|(within,members)| {
                let mut known: Vec<Curve> = Vec::new();
                let mut out = Vec::with_capacity(members.len());
                let mut searches = SeedSearches::default();
                for &(k,faces) in members {
                    let r = this.traced_meeting(faces,crossings,&known,*within,&mut searches);
                    let failed = r.is_err();
                    if let Ok(t) = &r { known.extend(t[known.len()..].iter().cloned()) }
                    out.push((k,r));
                    if failed { break }
                }
                out
            });
            match (&meter,mark) {
                (Some(m),Some(mark)) if m.stopped() => m.restore(&mark),
                _ => first = read.into_iter().flatten().collect(),
            }
        }
        let mut searches = BTreeMap::<_,SeedSearches>::new();
        for (k,faces) in pairs.into_iter().enumerate() {
            let ([sa,sb],[fa,fb]) = (faces.s,faces.f);
            let (a,b) = (self.solids[sa],self.solids[sb]);
            let surfaces = [&a.faces()[fa].surface,&b.faces()[fb].surface];
            // each two faces met counted against the build's budget (#777 V3): a stopped build meets
            // no more
            if !crate::util::meter::charge(crate::util::meter::Stage::Arrangement,1,|| {
                let (lo,hi) = self.shared(faces);
                (std::array::from_fn(|k| 0.5*(lo[k]+hi[k])),format!("{} × {}",surfaces[0].kind(),surfaces[1].kind()))
            }) { break }
            // the two surfaces' meeting, found once for every two faces on them
            let ids = [0,1].map(|k| self.surface_of[&(faces.s[k],faces.f[k])]);
            // two curves of one meeting in closed form may cross one another (`crossings_among`)
            let (curves,crossed,traced) = match self.shared.meeting(ids[0],ids[1],self.tol) {
                Ssi::Curves(cs) => {
                    let mut x = crossings_among(surfaces[0],&cs,self.shared(faces),self.pad,self.tol)?;
                    ends_on_one_another(&cs,&mut x,self.tol);
                    // **a given meeting's curve that is an edge either face already has is that edge**
                    // (#942 F3, identity by construction): a ring's tube cut along its crossing of the
                    // tool where it starts, given that chord as their meeting, has it as an edge
                    // already — laid once, not twice on itself. Its crossings with the meeting's other
                    // curves are read first, and stay on them. **Each edge the face holds it as** (#942
                    // T1d-tori): a tube's row at the start, where the tool posed at the end holds a
                    // stretch of the tube beside it, is cut there into two edges of one curve with the
                    // end pose's chord between; the first alone laid, the start torus was parted along
                    // half its rim, and a piece of it reached round the other half from the side the
                    // tool trails to the side it leads
                    let (cs,x) = if self.shared.given(ids[0],ids[1]) {
                        let mut kept = (Vec::new(),Vec::new());
                        for (c,xc) in cs.into_iter().zip(x) {
                            match self.edges_that_are(&c,faces) {
                                Some((k,es)) => for e in es {
                                    let we = self.working(faces.s[k],e);
                                    found.along_edges.push((we,faces.s[1-k],faces.f[1-k]));
                                    found.given_along.push((we,faces.s[k],faces.s[1-k],faces.f[1-k]));
                                },
                                None => { kept.0.push(c); kept.1.push(xc) }
                            }
                        }
                        kept
                    } else { (cs,x) };
                    (cs,x,false)
                }
                Ssi::Same => { found.same_pairs.push(faces); continue }
                Ssi::Traced => {
                    let (fi,fj) = (filled[&ids[0]],filled[&ids[1]]);
                    let within = (std::array::from_fn(|k| fi.0[k].max(fj.0[k])),std::array::from_fn(|k| fi.1[k].min(fj.1[k])));
                    let known = self.shared.traced(ids[0],ids[1]).to_vec();
                    // (two a hair off one another, every branch known and where they cross, #1973)
                    let branches = self.shared.branches(ids[0],ids[1]).cloned();
                    let mut traced = match (&branches,first.remove(&k)) {
                        (Some(b),_) => b.curves.clone(),
                        (_,Some(read)) => read?,
                        _ => self.traced_meeting(faces,crossings,&known,within,searches.entry(ids).or_default())?,
                    };
                    // **a trace lying on one the meeting already has is that one** (#1154): a seed at
                    // a shallow meeting's vertex, the tolerance over the sine of the angle off the
                    // curve known, is traced again for each pair of faces on the two surfaces — and
                    // the ends of the copies, one point a sheet's edge stops them all at, read as
                    // branches meeting there (`ends_met`), were a vertex beside the faces' corner
                    let reach = |p: V| self.tol.on_meeting(norm(crate::util::space::cross(surfaces[0].gradient(p),surfaces[1].gradient(p))));
                    let mut n = if branches.is_some() { traced.len() } else { known.len() };
                    while n < traced.len() {
                        if traced[..n].iter().any(|k| lies_on(&traced[n],k,&reach,self.tol.on_curve())) { traced.remove(n); } else { n += 1; }
                    }
                    if branches.is_none() || known.is_empty() { self.shared.add_traced(ids[0],ids[1],traced[known.len()..].iter().cloned()) }
                    // **a trace no longer than the tolerance is a point, and lays nothing** (#1950): two
                    // faces meeting at a corner alone, a lemon's tip on the cone an edge's normals sweep,
                    // are marched from that vertex back to it, 2e-14 on. Which way it runs is rounding, so
                    // neither is it read against an edge for one that it is (`along_an_edge`)
                    traced.retain(|c| !matches!(c,Curve::Traced(t)
                        if t.pts.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>() <= self.tol.length()));
                    // a traced meeting lying along an edge either face already has is that edge
                    // (#735 A2: "this meeting is that existing edge"), laid once, not twice
                    // a hair apart: two surfaces meeting along a circle both their caps end on;
                    // the other face is cut by that edge where it lies inside it (a torus's seam
                    // in a plane through its axis)
                    traced.retain(|c| match self.along_an_edge(c,faces,surfaces) {
                        Some((k,e)) => {
                            found.along_edges.push((self.working(faces.s[k],e),faces.s[1-k],faces.f[1-k]));
                            false
                        }
                        None => true,
                    });
                    // **an end on an edge of either face lying in the other surface is a vertex**
                    // (#1154 item 6): a branch read in both surfaces' parameters
                    // (`meeting::marched`) ends where it leaves them, on an edge they meet along
                    // there — the touch's other branch, which that edge is — and no crossing of an
                    // edge with a face found it, the edge lying in the face. Settled
                    // there only to where the two stand nearer parallel than a step can part (a
                    // micrometre short of the edge, 1.4e-5 up a strip's ruling), its end is
                    // carried onto the touch read along that edge (`touch_on_edge`) and cut into it
                    let held = self.held_edges(faces,surfaces);
                    let spread = self.touch_spread(faces);
                    if !held.is_empty() {
                        for c in traced.iter_mut() { if let Some(on) = self.end_on_touch(c,faces,surfaces,&held,spread) { *c = on } }
                    }
                    let mut met = ends_met(&traced,self.tol);
                    if let Some(b) = &branches {
                        // (a branch laid along an edge, or settled on one, is the edge's: those left are
                        // asked by the points they pass)
                        for (c,m) in traced.iter().zip(met.iter_mut()) {
                            for &q in &b.crossed {
                                if c.passes(q,self.tol.length()) && !m.iter().any(|&p| distance(p,q) <= self.tol.on_curve()) { m.push(q) }
                            }
                        }
                    }
                    // (an end on an edge crossing the other surface is that crossing's, found by
                    // the edges' search; one on an edge lying in it is found by nothing else; and
                    // one within a touch's reach of that edge's end is at its vertex, which the
                    // faces' boundaries cut — a branch settled micrometres short of a deck's corner
                    // made a second vertex beside it)
                    for (c,m) in traced.iter().zip(met.iter_mut()) {
                        let ends = match c {
                            Curve::BSpline(b) if c.period().is_none() => { let [t0,t1] = b.domain(); [c.point(t0),c.point(t1)] }
                            Curve::Traced(t) if !t.closed => [t.pts[0],t.pts[t.pts.len()-1]],
                            _ => continue,
                        };
                        for p in ends {
                            if m.iter().any(|&q| distance(p,q) <= self.tol.on_curve()) { continue }
                            if held.iter().any(|&(ec,t)| distance(ec.point(t[0]),p) <= spread || distance(ec.point(t[1]),p) <= spread) { continue }
                            if held.iter().any(|&(ec,t)| super::tolerant::onto_edge(ec,t,p,0.,self.tol).is_some()) { m.push(p) }
                        }
                    }
                    (traced,met,true)
                }
            };
            // **a meeting along a sheet's iso line is read over the face's own parameters** (#1013
            // T1): its parameter is the net's (`ssi`'s plane cut along a row carried or a level iso
            // line), so the stretch on the face is the curve's over the face's parameter box. A net
            // may fold back over its face, its other layer the face's points again: there the
            // curve's other stretch is the face's in space, and only its parameters put it off
            let sheet = surfaces.iter().any(|s| matches!(s,Surface::BSpline(..)));
            let (curves,crossed) = if traced || !sheet { (curves,crossed) } else {
                curves.into_iter().zip(crossed).filter_map(|(c,x)| {
                    let Curve::BSpline(b) = &c else { return Some((c,x)) };
                    let mut span = b.domain();
                    for k in 0..2 {
                        if let Some(i) = iso_parameter(b,surfaces[k],self.tol) {
                            let bx = self.located[faces.s[k]].grown_parameters(faces.f[k])[i];
                            span = [span[0].max(bx[0]),span[1].min(bx[1])];
                        }
                    }
                    if !(span[1] > span[0]) { return None }
                    if span == b.domain() { return Some((c,x)) }
                    let c = Curve::BSpline(std::sync::Arc::new(b.segment(span)));
                    // (its crossings with the meeting's other curves, those on the stretch kept)
                    let x = x.into_iter().filter(|&q| c.passes(q,self.tol.on_curve())).collect();
                    Some((c,x))
                }).unzip()
            };
            self.say.curves(faces,surfaces,curves.len());
            let (lo,hi) = self.shared(faces);
            let (lo,hi): (V,V) = (lo.map(|x| x-self.pad),hi.map(|x| x+self.pad));
            for (c,crossed) in curves.into_iter().zip(crossed) {
                // a curve that comes nowhere near both faces (a far crossing of two nearly parallel
                // meridians) leaves nothing on them
                if far(&c,lo,hi) { continue }
                let off = |v: u32| [(sa,fa,v),(sb,fb,v)].iter().filter_map(|k| crossings.off.get(k)).copied().fold(0.,f64::max);
                let mut ts = self.points_on(&c,surfaces,ids,&crossings.on_face[sb][fb],&crossings.on_face[sa][fa],&off,crossed);
                let domain = closed_domain(&c,self.tol);
                let closed = c.period().is_some() || domain.is_some();
                // **a closed meeting lying within a vertex's reach all round is that vertex**:
                // the faces touch there, and no edge is laid — a plane a tenth of a micrometre
                // over the point where a spindle torus's sheets cross on its axis, its pole, met
                // the torus in a circle as small, the pole taken onto it, and the edge laid from
                // the pole round to the pole a hair off its degenerate edge left the torus's
                // pieces open (the reach the tolerance's eight, where a vertex is taken onto a
                // curve at all)
                if let (Some([lo,hi]),[(_,v)]) = (domain.or(c.period().map(|p| [0.,p])),&ts[..]) {
                    let at = self.pool.pts[*v as usize];
                    if c.read_over([lo,hi],16).all(|p| distance(p,at) <= self.tol.on_curve()) { continue }
                }
                // **a closed meeting no edge crosses, begun past any part, is refused by name**: its one
                // vertex is laid where it starts, and none stands there (`part::FARTHEST`)
                let start = match (domain,c.period()) { (Some([lo,_]),_) => Some(lo),(_,Some(_)) if ts.is_empty() => Some(0.),_ => None };
                if start.is_some_and(|t| !c.point(t).iter().all(|x| x.abs() < part::FARTHEST)) {
                    return Err(KernelError::failed(format!("a {} and a {} meet in a {} that runs farther than any part and crosses no edge \
                        of either, not built yet",surfaces[0].kind(),surfaces[1].kind(),c.kind()))
                        .at(Witness::Point(std::array::from_fn(|k| 0.5*(lo[k]+hi[k])))))
                }
                let spans = spans(&c,domain,&mut ts,&mut self.pool);
                self.say.points_on(&c,&ts,&self.pool);
                for (t,v) in spans {
                    if (t[1]-t[0])*c.speed() <= self.tol.length() || (v[0] == v[1] && !closed) { continue }
                    // (asked before the span is read against the faces: off one of them by the gap
                    // of the edge that ends it, it is outside where the edge stands in)
                    if let Some((k,es)) = self.span_along_loose(&c,t,faces,surfaces) {
                        for e in es { found.along_edges.push((self.working(faces.s[k],e),faces.s[1-k],faces.f[1-k])) }
                        continue
                    }
                    if !self.kept(&c,t,v,faces,crossings) { continue }
                    for (t,v) in self.dropped_on(&c,t,v,faces,crossings) {
                        // **a span of a traced meeting lying along edges either face has already is
                        // those edges** (#735 A2, over a span and a chain of edges): a trace runs on past
                        // the faces, so the whole curve lies along no edge, and a face may hold its stretch
                        // as several — a ring kept within a cylinder its round crosses 0.001 deep, the
                        // meeting passing the ring's top plane 5e-7 under it, built at the cylinder's
                        // tolerance and cut at the top's circle into two edges there. Laid again beside
                        // them, a hair apart, the two were tangent wherever they ran, and the walk round
                        // the face could not tell them apart (#962 item 3's lens rounded 1.001)
                        if traced {
                            if let Some((k,es)) = self.span_along_edges(&c,t,faces,surfaces) {
                                for e in es { found.along_edges.push((self.working(faces.s[k],e),faces.s[1-k],faces.f[1-k])) }
                                continue
                            }
                        }
                        for (t,v) in unstrayed(&c,t,v,surfaces,&mut self.pool) {
                            let we = self.add_edge(EdgeCurve::Curve(c.clone()),t,v);
                            found.ssi_edges.push((we,faces));
                        }
                    }
                }
            }
        }
        Ok(found)
    }

    /// **A span kept is cut where an edge of either face crosses it, on the other or off it** (#1973): a
    /// span along a face's rim, within a vertex's reach of it and outside, is that rim (`kept`), and the
    /// other face's edge crossing it there was read off the face and dropped. A torus a hair narrower
    /// than its seat meets the seat's top in a circle that is the seat's rim over a third of its turn,
    /// and the torus's own equator, crossing that circle there at no vertex, crossed the rim at none.
    /// The span `t` of `c` from vertex `v[0]` to `v[1]`, in its parts.
    fn dropped_on(&mut self,c: &Curve,t: [f64;2],v: [u32;2],faces: Two,crossings: &Crossings) -> Vec<([f64;2],[u32;2])> {
        let mut at: Vec<(f64,u32)> = Vec::new();
        for k in 0..2 {
            let (s,f,o) = (faces.s[k],faces.f[k],faces.s[1-k]);
            for &(we,x,q) in &crossings.dropped[s][f] {
                let of_it = self.solids[o].faces()[faces.f[1-k]].loops.iter().flatten().any(|co| self.working(o,co.edge.index()) == we);
                if !of_it { continue }
                let u = c.inverse(q);
                let u = c.period().map_or(u,|period| around(u,t[0],period));
                if !(u > t[0] && u < t[1]) || distance(c.point(u),q) > self.tol.on_curve() { continue }
                let w = self.pool.at(q);
                if v.contains(&w) || at.iter().any(|a| a.1 == w) { continue }
                at.push((u,w));
                self.cuts[we].push((x,w));
            }
        }
        at.sort_by(|a,b| a.0.total_cmp(&b.0));
        let ends: Vec<(f64,u32)> = std::iter::once((t[0],v[0])).chain(at).chain([(t[1],v[1])]).collect();
        ends.windows(2).map(|w| ([w[0].0,w[1].0],[w[0].1,w[1].1])).collect()
    }

    /// **The edges of either of the two faces whose curve is `c` itself** (#942 F3: identity by
    /// construction, no tolerance read) — which face's (0 or 1) and its edges on `c`, its own
    /// solid's, each once: a face may hold one curve as several edges, cut where another meeting
    /// reaches it (#942 T1d-tori).
    fn edges_that_are(&self,c: &Curve,faces: Two) -> Option<(usize,Vec<usize>)> {
        (0..2).find_map(|k| {
            let sol = self.solids[faces.s[k]];
            let mut es: Vec<usize> = sol.faces()[faces.f[k]].loops.iter().flatten()
                .filter(|co| matches!(&sol.edges()[co.edge.index()].curve,EdgeCurve::Curve(ec) if ec == c))
                .map(|co| co.edge.index()).collect();
            es.sort_unstable();
            es.dedup();
            (!es.is_empty()).then_some((k,es))
        })
    }

    /// Whether `p` stands within `ON_CURVE` tolerances of an edge of face `fi` of operand `s`,
    /// inside its stretch.
    fn on_boundary(&self,s: Side,fi: usize,p: V) -> bool {
        let sol = self.solids[s];
        sol.faces()[fi].loops.iter().flatten().any(|co| {
            let e = &sol.edges()[co.edge.index()];
            let EdgeCurve::Curve(ec) = &e.curve else { return false };
            super::tolerant::onto_edge(ec,e.t,p,0.,self.tol).is_some()
        })
    }

    /// The edges of either face lying in the other's surface (within `ON_CURVE` wherever
    /// `Curve::read_over` reads them), over their stretches, each once.
    fn held_edges(&self,faces: Two,surfaces: [&Surface;2]) -> Vec<(&'a Curve,[f64;2])> {
        let tol = self.tol;
        let mut stretches: Vec<(&'a Curve,[f64;2])> = Vec::new();
        for k in 0..2 {
            let sol: &'a Brep = self.solids[faces.s[k]];
            for co in sol.faces()[faces.f[k]].loops.iter().flatten() {
                let e = &sol.edges()[co.edge.index()];
                let EdgeCurve::Curve(ec) = &e.curve else { continue };
                let other = surfaces[1-k];
                if ec.read_over(e.t,8).all(|p| distance(other.point(other.inverse(p)),p) <= tol.on_curve())
                    && !stretches.iter().any(|&(x,t)| std::ptr::eq(x,ec) && t == e.t) { stretches.push((ec,e.t)) }
            }
        }
        stretches
    }

    /// **A place the two meet at beside an edge's end, the edge within a tolerance of each (`Tol::both`) of
    /// the other surface for as far as the place stands from that end, is that end** (#1950): `None` where
    /// it is none. Where the two touch beside the end, the end stands on one branch of the meeting, and the
    /// edge, running from it in its own face's surface, rises off the other surface and comes back at the
    /// other branch. Under that reach all the way, the edge's two crossings are one, read at its end,
    /// and the touch, or the branch's own end, is there with them: left where the slopes place it, the
    /// branch ran past the edge with no vertex on it (a boss a hundredth off square to the edge its foot
    /// crosses). Where the edge's other crossing is a cut of its own, the three are three, and the end is
    /// none of them. An edge lying in the other surface is itself a branch, and says nothing of where the
    /// other is.
    fn at_an_end(&self,faces: Two,surfaces: [&Surface;2],at: V) -> Option<V> {
        let mut found: Option<(f64,V)> = None;
        // (the ends another crossing was told apart from, and how far: none of those is the touch)
        let mut apart: Vec<V> = Vec::new();
        for k in 0..2 {
            let sol = &self.solids[faces.s[k]];
            let other = surfaces[1-k];
            for co in sol.faces()[faces.f[k]].loops.iter().flatten() {
                let e = &sol.edges()[co.edge.index()];
                let EdgeCurve::Curve(c) = &e.curve else { continue };
                let off = self.tol.max(e.tol());
                for (from,to) in [(e.t[0],e.t[1]),(e.t[1],e.t[0])] {
                    let p = c.point(from);
                    let d = distance(p,at);
                    let s = (to-from).signum()*d/norm(c.tangent(from)).max(part::NOUGHT);
                    if s.abs() >= (to-from).abs() { continue }
                    let near = (0..=BETWEEN).rev().all(|k| other.implicit(c.point(from+s*k as f64/BETWEEN as f64)).abs() <= off.both());
                    if c.read_over(e.t,8).all(|q| other.implicit(q).abs() <= self.tol.on_curve()) { continue }
                    // (a second crossing of the other surface read on the edge, which leaves the end as
                    // steeply as it comes to that one: `x(l-x)`. Tangent to the surface at the end, as an
                    // edge running through a touch is, it leaves as `x²(l-x)`, a third as high a quarter
                    // of the way as at three)
                    let rise = |x: f64| other.implicit(c.point(x)).abs();
                    if self.cuts[self.working(faces.s[k],co.edge.index())].iter().any(|&(x,_)| {
                        distance(p,c.point(x)) > off.length() && rise(x) <= off.length()
                            && rise(from+0.25*(x-from)) > 0.5*rise(from+0.75*(x-from))
                    }) { apart.push(p) }
                    else if near && !found.is_some_and(|f| f.0 <= d) { found = Some((d,p)) }
                }
            }
        }
        let found = found.filter(|f| !apart.iter().any(|&p| distance(p,f.1) <= self.tol.length()));
        found.map(|f| f.1)
    }

    /// The reach of a touch between the two faces (`Touches::spread`): eight times the mean of the
    /// tolerance and the larger face's diagonal.
    fn touch_spread(&self,faces: Two) -> f64 {
        let size = |k: usize| { let bx = self.boxes[faces.s[k]][faces.f[k]]; distance(bx.0,bx.1) };
        8.*(self.tol.length()*size(0).max(size(1))).sqrt()
    }

    /// **An open spline of a meeting ending beside a touch on an edge, ended there** (#1154 item 6):
    /// each end standing off every edge of the two faces but within the reach of a touch
    /// (`Touches::spread`) of one lying in both surfaces, where the two turn tangent along that edge
    /// (`touch_on_edge`), its end pole put on that point; `None` where neither end is. `stretches`
    /// are the edges of either face lying in both surfaces (`held_edges`), `spread` the reach of a
    /// touch (`touch_spread`).
    fn end_on_touch(&self,c: &Curve,faces: Two,surfaces: [&Surface;2],stretches: &[(&Curve,[f64;2])],spread: f64) -> Option<Curve> {
        let Curve::BSpline(b) = c else { return None };
        if c.period().is_some() { return None }
        let [t0,t1] = b.domain();
        let mut poles: Option<Vec<V>> = None;
        for (end,t) in [(0,t0),(1,t1)] {
            let p = b.point(t);
            let other = b.point(if end == 0 { t1 } else { t0 });
            // (**an end beside an edge's own, no crossing of that edge told apart from it, is it** (#1950,
            // `at_an_end`): the branch crosses the edge a hair from its corner, where the edge has left
            // the other surface by less than the tolerance, and only the corner is cut)
            let corner = self.at_an_end(faces,surfaces,p).filter(|&q| distance(p,q) > self.tol.on_curve());
            let q = if let Some(q) = corner { q } else {
                if (0..2).any(|k| self.on_boundary(faces.s[k],faces.f[k],p)) { continue }
                // the touch read at the foot on the nearest such edge
                let Some((_,ec,span,at)) = stretches.iter().map(|&(ec,span)| {
                    let at = ec.inverse(p);
                    (distance(ec.point(at),p),ec,span,at)
                }).min_by(|x,y| x.0.total_cmp(&y.0)) else { continue };
                let foot = ec.point(at.clamp(span[0],span[1]));
                if !(distance(foot,p) <= spread) { continue }
                let Some(t) = super::ssi::touch(surfaces[0],surfaces[1],foot) else { continue };
                let Some(q) = touch_on_edge(surfaces,stretches,spread,self.tol,&t) else { continue };
                q
            };
            // (nor onto the touch its other end stands at: a short branch runs from that one to where it
            // leaves the faces, and carried back it would be no curve, #1950)
            if !(distance(q,p) <= spread) || distance(q,other) <= self.tol.on_curve() { continue }
            if super::debug() { eprintln!("brep:   a branch's end {p:?} carried {:.1e} onto the touch at {q:?}",distance(p,q)) }
            let poles = poles.get_or_insert_with(|| b.poles.clone());
            let n = poles.len();
            poles[if end == 0 { 0 } else { n-1 }] = q;
        }
        poles.map(|poles| Curve::BSpline(std::sync::Arc::new(crate::nurbs::BSpline::of(b.degree,b.knots.clone(),poles,b.weights.clone(),false))))
    }

    /// The edge of either of the two faces the traced curve `c` lies along, over all of it — which
    /// face's (0 or 1) and the edge, its own solid's: each of its points within the reach a point
    /// of two surfaces meeting at its angle has (`on_meeting`) of the edge's curve, inside the
    /// edge's stretch, its feet there running at least half as far as it does.
    fn along_an_edge(&self,c: &Curve,faces: Two,surfaces: [&Surface;2]) -> Option<(usize,usize)> {
        let Curve::Traced(t) = c else { return None };
        // each point with the reach a point of the two surfaces meeting at its angle has
        let pts: Vec<(V,f64)> = (0..=32).map(|k| {
            let p = t.pts[(k*(t.pts.len()-1))/32];
            (p,self.tol.on_meeting(norm(crate::util::space::cross(surfaces[0].gradient(p),surfaces[1].gradient(p)))))
        }).collect();
        // (**and its feet run along the edge as it runs** (#1950): beside a touch the reach is no bound,
        // and one shorter than it is within it of every edge there. From the touch of a boss with a wall
        // to the corner the wall ends at, 0.0065 along the wall's foot, one lay along the wall's side,
        // square to it, and the whole of that side was laid on the boss)
        let long = |x: &[V]| x.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>();
        let own = long(&pts.iter().map(|x| x.0).collect::<Vec<_>>());
        (0..2).find_map(|k| {
            let sol = self.solids[faces.s[k]];
            let f = &sol.faces()[faces.f[k]];
            f.loops.iter().flatten().find(|co| {
                let e = &sol.edges()[co.edge.index()];
                let EdgeCurve::Curve(ec) = &e.curve else { return false };
                let mut feet = Vec::with_capacity(pts.len());
                pts.iter().all(|&(p,reach)| {
                    let mut u = ec.inverse(p);
                    if let Some(period) = ec.period() { u = around(u,e.t[0],period); }
                    feet.push(ec.point(u));
                    u >= e.t[0]-part::PARAM_SLACK && u <= e.t[1]+part::PARAM_SLACK && distance(feet[feet.len()-1],p) <= reach
                }) && 2.*long(&feet) > own
            }).map(|co| (k,co.edge.index()))
        })
    }

    /// The edges of either of the two faces that span `t` of the meeting `c` lies along, over all
    /// of it — which face's (0 or 1) and the edges, its own solid's: each of the span's points
    /// within the reach a point of two surfaces meeting at its angle has (`on_meeting`) of one of
    /// those edges' curves inside its stretch, and each of those edges within that reach of the
    /// span all its stretch. `None` where no face's edges hold the whole span.
    fn span_along_edges(&self,c: &Curve,t: [f64;2],faces: Two,surfaces: [&Surface;2]) -> Option<(usize,Vec<usize>)> {
        // each point with the reach a point of the two surfaces meeting at its angle has
        let reach = |p: V| self.tol.on_meeting(norm(crate::util::space::cross(surfaces[0].gradient(p),surfaces[1].gradient(p))));
        let pts: Vec<(V,f64)> = c.read_over(t,32).map(|p| (p,reach(p))).collect();
        // (where `c` runs, in its own parameter: inside the span, to a billionth of it)
        let slack = part::PART*(t[1]-t[0]).abs().max(part::NOUGHT);
        let on_span = |p: V| {
            let mut u = c.inverse(p);
            if let Some(period) = c.period() { u = around(u,t[0],period); }
            u >= t[0]-slack && u <= t[1]+slack && distance(c.point(u),p) <= reach(p)
        };
        (0..2).find_map(|k| {
            let sol = self.solids[faces.s[k]];
            let f = &sol.faces()[faces.f[k]];
            // the face's edges lying along the span all their stretch, each once
            let mut along: Vec<usize> = Vec::new();
            for co in f.loops.iter().flatten() {
                let e = &sol.edges()[co.edge.index()];
                let EdgeCurve::Curve(ec) = &e.curve else { continue };
                if along.contains(&co.edge.index()) { continue }
                if ec.read_over(e.t,16).all(on_span) { along.push(co.edge.index()) }
            }
            // and the span's every point on one of them
            let holds = |&(p,r): &(V,f64)| along.iter().any(|&i| {
                let e = &sol.edges()[i];
                let EdgeCurve::Curve(ec) = &e.curve else { return false };
                let mut u = ec.inverse(p);
                if let Some(period) = ec.period() { u = around(u,e.t[0],period); }
                u >= e.t[0]-part::PARAM_SLACK && u <= e.t[1]+part::PARAM_SLACK && distance(ec.point(u),p) <= r
            });
            (!along.is_empty() && pts.iter().all(holds)).then_some((k,along))
        })
    }

    /// **The edges a file left loose that span `t` of the meeting `c` is** (#993), as
    /// `span_along_edges` answers: of either of the two faces, the span on the other's, each lying on
    /// that one's surface and standing off its own, so off the span by no more than its gap puts it
    /// there (`loose_reach`), one after another over the whole of it. Two side by side over any of it
    /// are two edges , neither of them the span.
    fn span_along_loose(&self,c: &Curve,t: [f64;2],faces: Two,surfaces: [&Surface;2]) -> Option<(usize,Vec<usize>)> {
        let tol = self.tol;
        let sine = |p: V| norm(crate::util::space::cross(surfaces[0].gradient(p),surfaces[1].gradient(p)));
        let foot = |p: V| { let u = c.inverse(p); c.period().map_or(u,|q| around(u,t[0],q)) };
        let same = |a: f64,b: f64| distance(c.point(a),c.point(b)) <= tol.clear();
        let m = c.point(0.5*(t[0]+t[1]));
        (0..2).find_map(|k| {
            let sol = self.solids[faces.s[k]];
            let round = || sol.faces()[faces.f[k]].loops.iter().flatten().map(|co| (co.edge.index(),&sol.edges()[co.edge.index()]));
            if !round().any(|(_,e)| e.tol() > tol.length()) { return None }
            if self.located[faces.s[1-k]].face_place(faces.f[1-k],m) == Place::Out { return None }
            // each such edge lying along the span, and what of the span it is
            let mut along: Vec<(usize,[f64;2])> = Vec::new();
            for (i,e) in round() {
                let EdgeCurve::Curve(ec) = &e.curve else { continue };
                if e.tol() <= tol.length() || along.iter().any(|a| a.0 == i) { continue }
                let [a,b] = e.v.map(|v| foot(sol.vertices()[v.index()].p).clamp(t[0],t[1]));
                if same(a,b) { continue }
                if super::query::places_on(ec,e.t,surfaces[1-k]).all(|u| {
                    let p = ec.point(u);
                    if surfaces[1-k].implicit(p).abs() > tol.on_curve() { return false }
                    let at = foot(p);
                    at <= t[0] || at >= t[1] || distance(c.point(at),p) <= loose_reach(e.tol(),sine(p),tol)+tol.on_meeting(sine(p))
                }) { along.push((i,[a.min(b),a.max(b)])) }
            }
            along.sort_by(|a,b| a.1[0].total_cmp(&b.1[0]));
            // (each begins where the last ends, and the span with them)
            let (first,last) = (along.first()?.1[0],along.last()?.1[1]);
            (same(first,t[0]) && same(last,t[1]) && along.windows(2).all(|w| same(w[0].1[1],w[1].1[0])))
                .then(|| (k,along.iter().map(|a| a.0).collect()))
        })
    }

    /// **Where three faces of three operands meet** (an arrangement of more than two): on each
    /// face, every two meetings laid across it with faces of two other operands, crossing — a
    /// point no edge of any operand passes, so no crossing of phase 1 made it — cut at a vertex
    /// they share.
    fn triple_points(&mut self,meetings: &Meetings) -> Result<(),KernelError> {
        let tol = self.tol;
        // **each point three surfaces share computed once** (#711, #777 M2): found from each of the
        // three faces it lies on (each holds two of its three meetings), it is solved the first
        // time, by the three surfaces' indices among the meetings' (`meeting::Shared`), and every
        // later finding of it near there takes that vertex — never solved again and snapped
        let mut shared: BTreeMap<[usize;3],Vec<(V,u32)>> = BTreeMap::new();
        let mut on: BTreeMap<(Side,usize),Vec<(usize,Side,usize)>> = BTreeMap::new();
        for &(we,two) in &meetings.ssi_edges {
            for k in 0..2 { on.entry((two.s[k],two.f[k])).or_default().push((we,two.s[1-k],two.f[1-k])); }
        }
        // each two meetings on a face, of two other operands, whose crossings are sought: the face
        // and the two others, each meeting's working edge, its curve and stretch, and the three
        // surfaces
        let mut asked: Vec<([(Side,usize);3],[(usize,&Curve,[f64;2]);2],[&Surface;3])> = Vec::new();
        for (&(s,fi),list) in &on {
            for i in 0..list.len() { for j in i+1..list.len() {
                let ((ei,oi,gi),(ej,oj,gj)) = (list[i],list[j]);
                if oi == oj { continue }
                let (EdgeCurve::Curve(ci),EdgeCurve::Curve(cj)) = (&self.edges[ei].curve,&self.edges[ej].curve) else { continue };
                let surfaces = [(s,fi),(oi,gi),(oj,gj)].map(|(o,g)| &self.solids[o].faces()[g].surface);
                asked.push(([(s,fi),(oi,gi),(oj,gj)],[(ei,ci,self.edges[ei].t),(ej,cj,self.edges[ej].t)],surfaces));
            } }
        }
        // each meeting's reach at a point: a point of it within the tolerance of its two surfaces
        // stands that over the sine of their angle off it (`on_meeting`), so a meeting traced
        // between surfaces meeting shallowly is known only so well
        let reach_of = |surface: &Surface,o: &Surface,p: V| tol.on_meeting(norm(crate::util::space::cross(
            crate::util::space::normalised(surface.gradient(p)).unwrap_or([0.;3]),
            crate::util::space::normalised(o.gradient(p)).unwrap_or([0.;3]))));
        // each pair's crossings sought on every core — the search reads the meetings' curves alone,
        // which nothing below changes — and taken in the pairs' order, as one after another would be
        // (a screwed polyhedron's sweep, hundreds of pairs of helices, spent most of its arrangement
        // here); a build passing its budget among them reads them again one after another, and is
        // refused where it always is (`par::map_in_order`)
        let pad = self.pad;
        // **a given meeting is known to the tolerance** (#880 Q1b): its curves lie on both its
        // surfaces (`Given`), so it is held to the tolerance and not to the tolerance over the sine of
        // their angle, a trace's — where a sweep's sheets and its end poses are all tangent at a
        // double point of its contact, that reach grew without bound, and two given curves leaving
        // the point a few degrees apart were cut at a crossing a centimetre along it
        let given: Vec<[bool;2]> = asked.iter().map(|(faces,..)| {
            let index = |k: (Side,usize)| self.surface_of.get(&k).copied();
            let base = index(faces[0]);
            [faces[1],faces[2]].map(|o| match (base,index(o)) { (Some(a),Some(b)) => self.shared.given(a,b),_ => false })
        }).collect();
        let sought = crate::util::par::map_in_order(&asked.iter().zip(&given).collect::<Vec<_>>(),
            |&(&(_,[(_,ci,ti),(_,cj,tj)],[surface,si,sj]),&known)| -> Result<Vec<(f64,V)>,KernelError> {
            if !overlap(&ci.bounds(ti),&cj.bounds(tj),pad) { return Ok(Vec::new()) }
            // two meetings lying along one another cross nowhere (#847: a screwed level edge's
            // sheet touching the cylinder its foot runs on along that foot's helix, which a
            // second sheet meets the cylinder along too): every pair of their chords is near, and
            // the search would cut both at each — hundreds of vertices along one helix, each an
            // edge of the result. Where one ends inside the other, that end is a vertex inside
            // it, which cuts it (step 2b), and the two are one edge (step 4), each read at the
            // reach this one is
            if along_one_another(ci,ti,cj,tj,tol.on_curve()) { return Ok(Vec::new()) }
            // in closed form where `query` has one, else by search (`meeting::crossings`), as far
            // as the shallower of the two meetings anywhere along them is known, each candidate
            // then held to the reach of the two at it
            let exact = tol.on_curve();
            let reach_i = |p: V| if known[0] { exact } else { reach_of(surface,si,p) };
            let reach_j = |p: V| if known[1] { exact } else { reach_of(surface,sj,p) };
            let widest = if known[0] && known[1] { exact }
                else { super::meeting::reach_along(&[(ci,ti,si),(cj,tj,sj)],&|o,p| reach_of(surface,o,p)) };
            Ok(crossings_within(surface,ci,ti,cj,tj,tol)?.unwrap_or_else(||
                super::meeting::crossings(ci,ti,cj,tj,widest).into_iter()
                    .filter(|&(t,u,_)| distance(ci.point(t),cj.point(u)) <= reach_i(ci.point(t)).max(reach_j(cj.point(u))))
                    .map(|(t,_,q)| (t,q)).collect()))
        });
        for ((&(faces,[(ei,ci,ti),(ej,cj,tj)],three),found),known_both) in asked.iter().zip(sought).zip(given.iter().map(|g| g[0] && g[1])) {
            let [surface,si,sj] = three;
            let reach_of = |o: &Surface,p: V| if known_both { tol.on_curve() } else { reach_of(surface,o,p) };
            // each the point the three surfaces share, by Newton on their signed distances: what
            // each of the three faces' searches finds again, so the pool takes it for one
            let key = faces.map(|k| self.surface_of.get(&k).copied());
            let key: Option<[usize;3]> = key.iter().all(Option::is_some).then(|| { let mut k = key.map(|x| x.unwrap_or(0)); k.sort(); k });
            for (t0,q) in found? {
                let q0 = q;
                // (within the reach Newton settles it from, `shared_point`'s; a touch's crossing,
                // known only along a stretch, is read again)
                let known = key.and_then(|k| shared.get(&k)?.iter().find(|(p,_)| distance(*p,q0) <= 16.*tol.on_curve()).copied());
                let q = match known {
                    Some((p,_)) => p,
                    // two given meetings' crossing is where their curves cross, to the tolerance:
                    // Newton on the three surfaces, singular where all three are tangent (a swept
                    // sheet's corner on the pose it leaves, its neighbour's rail leaving with it),
                    // slid 3e-3 off it along the valley onto another vertex (#880 Q1b)
                    None if known_both => q,
                    None => match shared_point(three,q,tol).or_else(|| touch_point(three,q,tol)) {
                        Some(q) => q,
                        // two of the three touch there (their gradients parallel), so the two
                        // curves are tangent and their crossing is known only as the stretch
                        // along which they stay within reach of one another: a vertex either
                        // has in it already is that crossing, else their nearest approach is
                        // (#735 A3)
                        None => self.crossing_in_touch([ei,ej],t0,q),
                    },
                };
                let t = { let mut t = ci.inverse(q); if let Some(period) = ci.period() { t = around(t,ti[0],period); } t };
                let near = |c: &Curve,x: f64,o: &Surface| distance(c.point(x),q) <= reach_of(o,q).max(distance(q,q0)+tol.on_curve());
                if !(t >= ti[0]-part::PARAM_NOUGHT && t <= ti[1]+part::PARAM_NOUGHT) || !near(ci,t,si) { continue }
                let mut u = cj.inverse(q);
                if let Some(period) = cj.period() { u = around(u,tj[0],period); }
                if !(u >= tj[0]-part::PARAM_NOUGHT && u <= tj[1]+part::PARAM_NOUGHT) || !near(cj,u,sj) { continue }
                let v = match known { Some((_,v)) => v,None => self.pool.at(q) };
                if let (Some(k),None) = (key,known) { shared.entry(k).or_default().push((q,v)) }
                if !self.cuts[ei].iter().any(|&(_,w)| w == v) { self.cuts[ei].push((t,v)); }
                if !self.cuts[ej].iter().any(|&(_,w)| w == v) { self.cuts[ej].push((u,v)); }
            }
        }
        Ok(())
    }

    /// **Where two given curves one operand holds as edges cross on a face of another** (#942: the
    /// full turn's tumbling torus): a sweep's sheet may pass back over itself, its faces cut along
    /// the given curves where each meets a pose of the tool, so two of its edges lie on that pose's
    /// face and cross there — the tube late in the roll over its own start rim. Phase 1 reads an
    /// operand's edges against the others' faces and never against one another, and `triple_points`
    /// the meetings laid, so the crossing, a point of three faces (the pose's and the operand's
    /// two), was cut by nothing: the rim dangled on the pose's face and a piece of it leaked round
    /// it. Each two such edges laid across one face cross where their curves do, to the tolerance —
    /// given curves lie on both their surfaces (`Given`), so the three surfaces' Newton, ill-posed
    /// where two of them touch, is not asked — and both are cut there at a vertex they share. An
    /// operand's own crossing edges are read here alone where their curves are given: no other
    /// sound operand's edges cross but at its vertices.
    fn given_crossings(&mut self,meetings: &Meetings) {
        let tol = self.tol;
        // each face's given edges laid across it, with each one's operand
        let mut on: BTreeMap<(Side,usize),Vec<(usize,Side)>> = BTreeMap::new();
        for &(we,s,o,face) in &meetings.given_along {
            let list = on.entry((o,face)).or_default();
            if !list.contains(&(we,s)) { list.push((we,s)) }
        }
        // (a given curve is held to the tolerance, as `triple_points` holds two given meetings)
        let reach = tol.on_curve();
        for list in on.values() {
            for i in 0..list.len() { for j in i+1..list.len() {
                let ((ei,si),(ej,sj)) = (list[i],list[j]);
                if si != sj { continue }
                let (EdgeCurve::Curve(ci),EdgeCurve::Curve(cj)) = (&self.edges[ei].curve,&self.edges[ej].curve) else { continue };
                let (ti,tj) = (self.edges[ei].t,self.edges[ej].t);
                if !overlap(&ci.bounds(ti),&cj.bounds(tj),self.pad) || along_one_another(ci,ti,cj,tj,reach) { continue }
                // (an end of either is a vertex already, which cuts the other where it lies inside
                // it: step 2b)
                let ends = [ci.point(ti[0]),ci.point(ti[1]),cj.point(tj[0]),cj.point(tj[1])];
                let found = super::meeting::crossings(ci,ti,cj,tj,reach);
                for (t,u,q) in found {
                    if ends.iter().any(|&e| distance(e,q) <= reach) { continue }
                    let v = self.pool.at(q);
                    if !self.cuts[ei].iter().any(|&(_,w)| w == v) { self.cuts[ei].push((t,v)); }
                    if !self.cuts[ej].iter().any(|&(_,w)| w == v) { self.cuts[ej].push((u,v)); }
                }
            } }
        }
    }

    /// **Where two meetings tangent at a crossing cross** (`triple_points`, its three surfaces'
    /// Newton singular there): of working edges `e[0]` and `e[1]`, found near `q` at `t` along the
    /// first, the stretch of the first within a vertex's reach onto a curve of the second (out from
    /// `t` each way, doubling, as `flat_roots` reads a root met flatly); the vertex already on
    /// either inside the stretch nearest `q` — one of their ends, or a cut — else the point of the
    /// stretch nearest the second curve.
    fn crossing_in_touch(&self,e: [usize;2],t: f64,q: V) -> V {
        let reach = self.tol.on_curve();
        let (EdgeCurve::Curve(ci),EdgeCurve::Curve(cj)) = (&self.edges[e[0]].curve,&self.edges[e[1]].curve) else { return q };
        let span = self.edges[e[0]].t;
        let off = |t: f64| { let p = ci.point(t); distance(cj.point(cj.inverse(p)),p) };
        let out = |dir: f64| {
            let (mut d,mut last) = (part::ROUNDED*(span[1]-span[0]).abs().max(part::NOUGHT),t);
            loop {
                let x = (t+dir*d).clamp(span[0],span[1]);
                if off(x) > reach { return last }
                last = x;
                if x == span[0] || x == span[1] { return last }
                d *= 2.;
            }
        };
        let (lo,hi) = (out(-1.),out(1.));
        let on_ci = |p: V| {
            let mut u = ci.inverse(p);
            if let Some(period) = ci.period() { u = around(u,span[0],period); }
            (u >= lo && u <= hi && distance(ci.point(u),p) <= reach).then_some(u)
        };
        let known = e.iter().flat_map(|&k| self.edges[k].v.into_iter().chain(self.cuts[k].iter().map(|&(_,v)| v)))
            .map(|v| self.pool.pts[v as usize]).filter(|&p| on_ci(p).is_some() && off(ci.inverse(p)) <= reach)
            .min_by(|a,b| distance(*a,q).total_cmp(&distance(*b,q)));
        if let Some(p) = known { return p }
        const N: usize = 32;
        let best = (0..=N).map(|k| lo+(hi-lo)*k as f64/N as f64).min_by(|&a,&b| off(a).total_cmp(&off(b))).unwrap_or(t);
        ci.point(best)
    }

    /// The vertices on curve `c`, where two faces' surfaces (`surfaces`) meet, each with its
    /// parameter along it: those on B's face and on A's (`on_b`, `on_a`: where the other solid's
    /// edges cross it) within reach of the curve, then those of `crossed`, where it crosses
    /// another curve of the same meeting, each pooled.
    fn points_on(&mut self,c: &Curve,surfaces: [&Surface;2],ids: [usize;2],on_b: &[u32],on_a: &[u32],
        off: &dyn Fn(u32) -> f64,crossed: Vec<V>) -> Vec<(f64,u32)> {
        let (sa,sb) = (surfaces[0],surfaces[1]);
        // (a given meeting's curve lies on both surfaces, known to the tolerance: no vertex is taken
        // onto it from farther — two neighbouring sheets of a sweep meet smoothly along the rail they
        // share, the sine of their angle nought, and a vertex 3e-3 off the rail was cut into it — nor
        // onto one found in closed form, as exact: a cylinder touching a ball round a great circle,
        // a vertex of the ball's a millimetre off the circle stood within the tolerance of both)
        let given = self.shared.given(ids[0],ids[1]) || self.shared.closed_form(ids[0],ids[1]);
        // **a vertex farther from the curve's box than any reach is not on it** (#1068): read before
        // the curve's inverse, which for a trace is a walk along it — the blank a plug's 30 copies
        // are cut from holds every copy's crossings on each of its faces, and each copy's meeting
        // with it inverted all of them, 11.6 s of the cut's 22. Only a curve whose box is exact,
        // its poles' hull or its trace's points grown by its sag (`Curve::bounds`) is read so: a
        // line runs on without end, and a sheet's cut by a plane is boxed by samples of its ruling,
        // which miss where that ruling runs nearly parallel to the plane (a frustum screwed across
        // a ring: a vertex on its cut 0.8 below the box)
        let near: Option<Box3> = match c {
            Curve::BSpline(_) | Curve::Traced(_) | Curve::Circle(..) | Curve::Ellipse(..) =>
                super::geom::curve_domain(c).map(|d| {
                let (lo,hi) = c.bounds(d);
                let pad = 2.*self.tol.on_meeting(0.);
                (lo.map(|x| x-pad),hi.map(|x| x+pad))
            }),
            _ => None,
        };
        // (**nor is one taken from the widened reach onto a curve passing the crossing it was told
        // apart from** (#1950): an edge crosses the curve once between the two, and it does at the other;
        // but for the branches of two a hair apart, each crossing of which was read for itself, #1973)
        let hair = self.shared.branches(ids[0],ids[1]).is_some();
        let passed = |v: u32| !hair && self.apart.iter().filter_map(|&[x,y]| if x == v { Some(y) } else { (y == v).then_some(x) })
            .any(|w| c.passes(self.pool.pts[w as usize],self.tol.on_curve()));
        let mut ts: Vec<(f64,u32)> = Vec::new();
        for &v in on_b.iter().chain(on_a) {
            let p = self.pool.pts[v as usize];
            let own = off(v);
            // (grown by the farthest a loose edge's crossing is read at below)
            let wide = if own > self.tol.length() { own/super::ssi::SHALLOW } else { 0. };
            if near.is_some_and(|(lo,hi)| (0..3).any(|k| p[k] < lo[k]-wide || p[k] > hi[k]+wide)) { continue }
            let t = c.inverse(p);
            // a point within the tolerance of both surfaces is that over the sine of the angle
            // they meet at off their meeting
            let sine = norm(crate::util::space::cross(sa.gradient(p),sb.gradient(p)));
            // (the widened reach is across the curve: a point past an open curve's end, its
            // nearest point that end, is on it only within the tolerance — a meeting given in
            // curves, one crossing away from where two surfaces touch, ends a way off the touch)
            let past_end = c.period().is_none() && matches!(c,Curve::BSpline(_))
                && { let [lo,hi] = match c { Curve::BSpline(b) => b.domain(),_ => unreachable!() }; t <= lo || t >= hi };
            // (**and where an edge of either face crosses the other, on their meeting as near as that
            // edge lies to its own face** (#976, #711): a pocket clipped to a coarser tolerance than
            // the plate it is cut from, the clip's own size, has its corner's edge 1.4e-6 off the
            // clip's plane and says so, and where it leaves through the plate's top the two planes'
            // meeting, read to a finer 1.3e-6, passed it by and ended nowhere)
            // (over a loose edge's gap the angle turns with the surfaces: the lesser of its two ends' sines
            // holds the way between them, where the one at `p` alone came short by the gap's square)
            let q = c.point(t);
            let turned = if own > self.tol.length() { sine.min(norm(crate::util::space::cross(sa.gradient(q),sb.gradient(q)))) } else { sine };
            let least = self.tol.on_curve().max(loose_reach(own,turned,self.tol)+self.tol.length());
            let reach = if past_end || given || hair && !self.struck.contains(&v) { least } else { self.tol.on_meeting(sine).max(least) };
            // (and the widened reach only where the two stay within the tolerance of each other
            // from the point to the curve: past a lune between, the point is where they touch and
            // the curve where they cross beside it — a slab's floor touching a block's top along
            // its edge and crossing it a millimetre in, the edge's ends taken onto the crossing at
            // the sine of the touch)
            if distance(q,p) <= reach && (distance(q,p) <= least || !passed(v) && !super::meeting::parted(sa,sb,p,q,self.tol))
                && !ts.iter().any(|&(_,w)| w == v) { ts.push((t,v)); }
            else if own > self.tol.length() && sine < LEANING && distance(q,p) > reach && distance(q,p) <= own/sine.max(super::ssi::SHALLOW) {
                self.leaning.push((own,sine,p));
            }
        }
        for q in crossed {
            let v = self.pool.at(q);
            if !ts.iter().any(|&(_,w)| w == v) { ts.push((c.inverse(q),v)); }
        }
        ts
    }

    /// Whether the span `t` of curve `c`, from vertex `v[0]` to `v[1]`, is kept as an edge where
    /// two faces meet: its middle in both and on each surface's patch, whether the two cross or touch.
    /// **A span lying along a face's boundary is on that face** (`tolerant::along_boundary`, #994):
    /// it is the edge it lies along, which step 4 merges it into, and the other face is cut along
    /// it — where that edge does not itself lie in the other face's surface, which phase 1 read
    /// (`Meets::Along`, `Crossings::along_face`) and lays there as it is, the span a second edge
    /// beside it. So the other face is cut through, not left with the meeting leading up to it as a
    /// slit: a lip's foot turned `1e-3` rad across its pad, its end within the foot's pad by half a
    /// micrometre, crossing the side of a strip abutting it a tolerance and a half under that
    /// strip's foot, is cut along that side, its two sides two shells.
    fn kept(&self,c: &Curve,t: [f64;2],v: [u32;2],faces: Two,
        crossings: &Crossings) -> bool {
        let m = c.point((t[0]+t[1])/2.);
        let mut places = [0,1].map(|k| self.located[faces.s[k]].face_place(faces.f[k],m));
        let reach = self.tol.on_curve();
        for k in 0..2 {
            if places[k] != Place::Out { continue }
            let (s,fi) = (faces.s[k],faces.f[k]);
            let boundary = || self.solids[s].faces()[fi].loops.iter().flatten().map(|co| co.edge);
            let off = |p: V| boundary().filter_map(|e| self.located[s].nearest_within(e.raw(),p,reach)).map(|x| x.1)
                .fold(f64::INFINITY,f64::min);
            if !super::tolerant::along_boundary(c,t,self.tol,off) { continue }
            // an edge it lies along that phase 1 laid in the other face as it is: the span is that
            // edge, already laid
            let (other,of) = (faces.s[1-k],faces.f[1-k]);
            let laid = boundary().filter(|&e| self.located[s].nearest_within(e.raw(),m,reach).is_some())
                .all(|e| crossings.along_face[other][of].contains(&self.working(s,e.index())));
            if !laid { places[k] = Place::On }
        }
        self.say.span(t,v,m,places,&self.pool);
        if places[0] == Place::Out || places[1] == Place::Out { return false }
        // on each surface's patch, not only its extension: a surface over a curve's domain (a
        // revolution's meridian, an extrusion's section, a sheet) inverts a point off it onto its
        // rim, which a face's place reads as on its boundary (a hyperboloid's rulings run on past
        // the heights it is built over, where a plane holding one meets it)
        // (planes, cylinders, cones, spheres and tori run on without end, and need no reading)
        // (each read on its face's own stretch of a sheet, `Located::read_surface`: on the whole net,
        // the inverse of a point of the face found a layer folded back a few ten-thousandths beneath
        // it, and the span was read off the patch, #1013 T2)
        let on = [0,1].map(|k| self.located[faces.s[k]].read_surface(faces.f[k]));
        for (k,s) in on.iter().enumerate() {
            if !s.bounded() || distance(s.point(s.inverse(m)),m) <= self.tol.near() { continue }
            // A warm inverse can settle on the other side of a fold.
            // Check the face-local foot before discarding this cut,
            // still measuring it on the restricted patch.
            let Some(sheet) = s.defined::<crate::family::Sheet>() else { return false };
            let uv = self.located[faces.s[k]].uv(faces.f[k],m);
            let [a,b] = sheet.span();
            if !(a..=b).contains(&uv[1]) || !(distance(s.point(uv),m) <= self.tol.near()) { return false }
        }
        // where the two only touch (their normals parallel) nothing crosses from one side to the
        // other, and the span is laid all the same: a touch represented (#735)
        true
    }

    /// **Where two faces meet in curves no closed form gives**, traced: through the points where
    /// either face's boundary crosses the other, and where a grid across a sheet's face crosses
    /// the other surface — a curve lying inside both faces, or ending on a sheet's boundary
    /// beyond them, crosses no edge — then, between analytic surfaces, the smaller face searched
    /// for what no curve yet passes, each found traced in turn, until the search shows nothing
    /// else is there. Where the two only touch is a meeting already known (`Touches`): no trace
    /// starts or passes there.
    fn traced_meeting(&self,faces: Two,crossings: &Crossings,known: &[Curve],bx: Box3,searches: &mut SeedSearches) -> Result<Vec<Curve>,KernelError> {
        // **a meeting the march finds nearly touching is read from its critical set** (#778 T3, T4;
        // `meeting::marched`, the one fallback): the ridges of one face's distance from the other
        // over its parameters — the touches along curves through the inside of both faces, and the
        // crossings beside them however shallow — and the crossings no ridge holds traced as
        // `f = 0` in either face's parameters through the points where the faces' edges cross the
        // other, known before the march, which ends where it comes to one
        // (each face's parameters and the seeds read only where the march is refused)
        let past_inputs = || {
            let ([oa,ob],[fa,fb]) = (faces.s,faces.f);
            let side = |o: Side,f: usize| { let s = &self.solids[o].faces()[f].surface; (s,super::meeting::within_domain(s,holding(s,self.located[o].parameters(f)))) };
            let on = &crossings.on_face;
            ([side(oa,fa),side(ob,fb)],on[ob][fb].iter().chain(&on[oa][fa]).map(|&v| self.pool.pts[v as usize]).collect())
        };
        super::meeting::marched(None,self.tol,past_inputs,&mut |ridged,past| {
            let met = self.traced_meeting_with(faces,crossings,known,ridged,past,bx,searches);
            if let Err(super::meeting::Unmarched::Shallow(s)) = &met {
                if s.osculating { self.refused.lock().unwrap_or_else(|e| e.into_inner()).push(s.clone()) }
            }
            met
        }).map(|(traced,_)| traced)
    }

    /// The march refused beside a touch of a higher order than the second, the first by its point
    /// where there are several (whichever core found it).
    /// The loose edge crossed most nearly along itself, named as why an arrangement does not close.
    fn leant(&self) -> Option<KernelError> {
        let &(own,sine,p) = self.leaning.iter().min_by(|a,b| a.1.total_cmp(&b.1))?;
        Some(KernelError::failed(format!("an edge measured {own:.1e} off its faces is crossed at {:.2}\u{b0} near {p:?}, too nearly along it \
            to say where, not built yet",sine.dasin().to_degrees())).at(Witness::Point(p)))
    }

    fn osculating(&self) -> Option<super::ssi::Shallow> {
        let refused = self.refused.lock().unwrap_or_else(|e| e.into_inner());
        refused.iter().min_by(|x,y| (0..3).map(|k| x.at[k].total_cmp(&y.at[k])).find(|o| o.is_ne()).unwrap_or(std::cmp::Ordering::Equal)).cloned()
    }

    /// `traced_meeting`'s march, the branches a ridge holds (`ridged`) known before it: each a curve
    /// of the meeting, a touch among them a stretch a march ends at; `past` a refusal read past
    /// (`meeting::marched`).
    fn traced_meeting_with(&self,faces: Two,crossings: &Crossings,known: &[Curve],ridged: &super::meeting::Sampled,past: bool,
        (lo,hi): Box3,searches: &mut SeedSearches) -> Result<Vec<Curve>,super::meeting::Unmarched> {
        let (tol,pad) = (self.tol,self.pad);
        let ([oa,ob],[fa,fb]) = (faces.s,faces.f);
        let (a,b) = (self.solids[oa],self.solids[ob]);
        // (each sheet traced on the part of its net its faces use, `traced_on`)
        let read = [self.traced_on(oa,fa),self.traced_on(ob,fb)];
        let surfaces = [&read[0],&read[1]];
        let (sa,sb) = (surfaces[0],surfaces[1]);
        let on = &crossings.on_face;
        let mut seeds: Vec<V> = on[ob][fb].iter().chain(&on[oa][fa]).map(|&v| self.pool.pts[v as usize])
            .filter(|&p| sa.implicit(p).abs() <= tol.on_curve() && sb.implicit(p).abs() <= tol.on_curve()).collect();
        // the edges either lies in that the other's face holds (`Meets::Along`), over their stretches.
        // **An edge is a stretch of these two only where it lies in both their surfaces** (#961 item
        // 2): an edge of one operand lying in the other's face may bound another face of its own,
        // which this one only reaches at the edge's end — a round's run stood on a cylinder, its
        // wall's and its end's edge on the cylinder and its round face meeting the cylinder 1e-3 rad
        // off tangent at that edge's foot. Read as theirs, the foot's seed was dropped as a touch
        // along it, and the march, shallow there, ended beside it 5 µm short of the foot, an end on
        // no edge, the arrangement's shells kept and dropped on either side of the cylinder
        // (`rim_rounds::a_reflex_corner_off_tangent_rounds_its_rim`)
        let along = &crossings.along_face;
        let lies_in = |s: &Surface,we: usize| match &self.edges[we] {
            WEdge {curve:EdgeCurve::Curve(c),t,gap,..} => super::query::places_on(c,*t,s).all(|u| {
                let p = c.point(u);
                distance(s.point(s.inverse(p)),p) <= tol.max(*gap).on_curve()
            }),
            WEdge {curve:EdgeCurve::Degenerate,..} => false,
        };
        let mut stretches: Vec<(&Curve,[f64;2])> = along[ob][fb].iter().filter(|&&we| lies_in(sa,we))
            .chain(along[oa][fa].iter().filter(|&&we| lies_in(sb,we)))
            .filter_map(|&we| match &self.edges[we].curve {
                EdgeCurve::Curve(c) => Some((c,self.edges[we].t)),
                EdgeCurve::Degenerate => None,
            }).collect();
        // a ridge's touches are stretches the two touch along, as an edge they lie along is
        for br in ridged.branches().iter().filter(|br| br.contact == super::meeting::Contact::Touching) {
            if let Curve::BSpline(s) = &br.curve { stretches.push((&br.curve,s.domain())) }
        }
        let mut touches = Touches::new(self,faces,&stretches);
        // a seed on a curve of the meeting traced for two other faces on these surfaces is on it, or
        // on a ridge's branch
        let on_known = |p: V| known.iter().any(|c| c.passes(p,tol.on_curve()))
            || super::meeting::on_a_branch(&self.solids[faces.s[0]].faces()[faces.f[0]].surface,&self.solids[faces.s[1]].faces()[faces.f[1]].surface,ridged,p,tol);
        seeds.retain(|&p| !touches.touching(p) && !on_known(p));
        let started = crate::util::clock::Instant::now();
        // a sheet's or a face family's wall: no closed form says where a meeting may lie
        let shared = (lo.map(|x| x-pad),hi.map(|x| x+pad));
        let discover = || super::meeting::continuation::discovery::interior(sa,sb,shared,tol.length());
        let interior = if let (Surface::BSpline(_,na),Surface::BSpline(_,nb)) = (sa,sb) {
            // A surface pair shares its search box. Reuse the interior
            // proof, or a grid only when the sampled face is identical.
            searches.splines(na,nb,shared,(ob,fb),discover,
                || grid_seeds(&self.located[ob],fb,sa,shared,tol))
        } else {
            discover().unwrap_or_else(||
                if sb.sheet() { grid_seeds(&self.located[ob],fb,sa,shared,tol) }
                else if sa.sheet() { grid_seeds(&self.located[oa],fa,sb,shared,tol) } else { Vec::new() })
        };
        self.say.seeded(started.elapsed().as_secs_f64());
        // (only where both faces may be: a seed beyond their shared box traces nothing on them)
        let interior: Vec<V> = interior.into_iter().filter(|p| (0..3).all(|k| p[k] >= lo[k]-pad && p[k] <= hi[k]+pad))
            .filter(|&p| !touches.touching(p) && !on_known(p))
            // (one laid where an edge crosses is that crossing, a vertex, which `Known::interior` is not)
            .filter(|&p| !seeds.iter().any(|&s| distance(s,p) <= tol.length())).collect();
        seeds.extend(&interior);
        self.say.tracing(faces,surfaces,&seeds);
        let started = crate::util::clock::Instant::now();
        // beside a ridge's branch, or one marched in both surfaces' parameters, is beside a known meeting
        // a march stopped beside a touch along an edge carried on to where it joins that edge
        // **a branch the ridges read as a crossing that lies along a stretch the two touch along is
        // that touch** (`Touches::touching` at every point of it, as a seed there is): the two
        // stand within the tolerance of each other from the stretch out to it, and laid, it cut a
        // sliver off the face whose every point is on the other's — benchy's inner rim's canal,
        // 1.8e-5 beside its contact on the well's wall at a sine under 9e-5, a vertex at the
        // contact's end read onto the branch where its foot fell just inside the branch's end
        let along_touch = |c: &Curve| super::geom::curve_domain(c).is_some_and(|t|
            c.read_over(t,16).all(|p| touches.touching(p)));
        let branches: Vec<Curve> = ridged.branches().iter()
            .filter(|br| br.contact == super::meeting::Contact::Touching || !along_touch(&br.curve))
            .map(|br| br.curve.clone()).collect();
        let (surfaces,stretches,spread) = (touches.surfaces,touches.stretches,touches.spread.max(tol.on_curve()));
        let beside = &mut |p: V| touches.beside(p) || super::meeting::on_a_branch(sa,sb,ridged,p,tol);
        // (a seed is followed one way and then the other, and the crossing is its point's alone)
        let mut last: Option<(V,Option<Crossing>)> = None;
        let mut crossing = |p: V| {
            crate::util::context::count(crate::util::context::Count::Arrivals,1);
            match last { Some((q,x)) if q.map(f64::to_bits) == p.map(f64::to_bits) => x,
                _ => { let x = crossing_near(surfaces,stretches,tol,p); last = Some((p,x)); x } }
        };
        let land = &mut |p: V,t: V,near: bool| crossing(p).and_then(|x| arriving(surfaces,x,tol,p,t))
            .or_else(|| if near { landing(surfaces,stretches,spread,tol,p) } else { None });
        let end = &|at: V| self.at_an_end(faces,surfaces,at);
        let held = &mut |t: &super::ssi::Touch| touch_on_edge(surfaces,stretches,spread,tol,t)
            .map(|at| end(at).unwrap_or(at));
        let met = &mut super::ssi::Known {beside,land,held,end,interior:&interior};
        let mut traced = known.to_vec();
        traced.extend(branches);
        if past {
            // read from its ridges and marched in both surfaces' parameters (#778, #942 F1): each seed
            // left traced alone
            super::meeting::traced_alone(&seeds,&mut traced,&mut |p| super::ssi::trace_landing(sa,sb,&[p],met,lo,hi,tol),tol);
        } else {
            traced.extend(super::ssi::trace_landing(sa,sb,&seeds,met,lo,hi,tol)?);
        }
        // **a crossing of a loose edge stands off its own face by up to what the edge was measured**,
        // and seeds the march from its foot on both where no curve traced yet passes it within the reach
        // one takes it onto itself by (`points_on`)
        for &v in on[ob][fb].iter().chain(&on[oa][fa]) {
            let own = [(oa,fa,v),(ob,fb,v)].iter().filter_map(|k| crossings.off.get(k)).copied().fold(0.,f64::max);
            let p = self.pool.pts[v as usize];
            if own <= tol.length() || (sa.implicit(p).abs() <= tol.on_curve() && sb.implicit(p).abs() <= tol.on_curve()) { continue }
            if [sa,sb].iter().any(|s| distance(s.point(s.inverse(p)),p) > own+tol.length()) { continue }
            let q = super::geom::Traced::new(sa.clone(),sb.clone(),vec![],false).project(p);
            if sa.implicit(q).abs() > tol.on_curve() || sb.implicit(q).abs() > tol.on_curve() { continue }
            let sine = [p,q].map(|x| norm(crate::util::space::cross(sa.gradient(x),sb.gradient(x)))).into_iter().fold(1.,f64::min);
            let reach = loose_reach(own,sine,tol)+tol.length();
            if distance(p,q) > reach || traced.iter().any(|c| c.passes(p,reach)) { continue }
            // (a march from where the edge crosses a little past the face may run back over one that ended at the
            // face's side: of two along one stretch the longer is the meeting, the other laid no second time)
            for c in super::ssi::trace_landing(sa,sb,&[q],met,lo,hi,tol)? {
                if traced.iter().any(|t| runs_along(&c,t,tol)) { continue }
                traced.retain(|t| !runs_along(t,&c,tol));
                traced.push(c);
            }
        }
        // a closed curve inside both faces crosses no edge and has no seed
        // (both analytic, the smaller face's surface walked; a section carried, whose derivatives
        // are bounded but whose implicit is no distance, walked against an analytic one's: a coil's
        // tube passing through a rod, met in loops no edge of either crosses)
        use super::ssi::{searchable,searched_over};
        let (over_a,over_b) = (searched_over(sa) && searchable(sb),searched_over(sb) && searchable(sa));
        if over_a || over_b {
            let size = |bx: &Box3| distance(bx.0,bx.1);
            let walk_b = over_b && (!over_a || size(&self.boxes[ob][fb]) < size(&self.boxes[oa][fa]));
            let (sol,fi,mine,theirs) = if walk_b { (b,fb,sb,sa) } else { (a,fa,sa,sb) };
            let mut domain = holding(&sol.faces()[fi].surface,self.located[if walk_b { ob } else { oa }].parameters(fi));
            // (a section carried is its patch alone, `u` and `v` each over `[0, 1]`: its sheet run on
            // past its ends meets a plane where no trace, which keeps to the patch, follows it — a
            // canal's end turned on past where it stops — and no face's reach answers it clear; its
            // affine image likewise)
            let of = if let Surface::Affine(m) = mine { &m.of } else { mine };
            if let Some(sheet) = of.defined::<crate::blend::Blend>() {
                let [[u0,u1],[v0,v1]] = domain;
                let u = if sheet.closed { [u0,u1] } else { [u0.max(0.),u1.min(1.)] };
                domain = [u,[v0.max(0.),v1.min(1.)]];
            }
            // more separate loops than any face pair this kernel builds meets in
            const LOOPS: usize = 64;
            let mut found = 0;
            // **a near-contact outside either face is none of theirs** (#961): the search keeps
            // to the smaller face's box of parameters (grown past its edges, a cone's past its
            // apex onto the other nappe) and the box every face on the two surfaces fills, so it
            // reaches where the surfaces run on past the faces; a cell there whose every point,
            // within `r` of `p` on `mine`, stands beyond one face by more than the face's
            // boundary comes (`Located::face_clear`) holds no point of what is built. One beside
            // both faces, or whose reach along a surface is not shown, is refused as before
            let (located,fs) = ([&self.located[oa],&self.located[ob]],[fa,fb]);
            let clear = &mut |p: V,r: f64| (0..2).any(|k| {
                let s = [sa,sb][k];
                let foot = s.point(s.inverse(p));
                // the ball about the foot holding the one about `p`
                located[k].face_clear(fs[k],foot,r+distance(foot,p)+tol.length())
            });
            // **a crossing no curve leaves is the whole of the meeting there** (#1914): a patch that
            // comes to the other face at its corner alone (the wall a leaning boss's foot sweeps, at
            // the vertex where the boss crosses the block's edge) is seeded there, and both ways
            // from it the march is off the patch. The search, which knows curves, finds the corner
            // again, as far from it as the two patches stay within a march's reach of each other
            // (`Tol::flat`, farther the shallower the patch's edge leaves the other's surface): a
            // point no march leaves, with nothing out of that reach between, is that crossing
            let mut alone: Vec<V> = Vec::new();
            let one = |s: V,q: V| distance(s,q) <= tol.near() || (1..=8).all(|k| {
                let x = crate::util::space::lerp(s,q,k as f64/8.);
                [sa,sb].iter().all(|f| f.implicit(x).abs().max(f.off_patch(x).unwrap_or(0.)) <= tol.flat())
            });
            // the edges they touch along are meetings already known, over their own stretch
            while let Some(p) = super::ssi::unseen_beside(mine,domain,theirs,&traced,&stretches,
                &mut |q| (met.beside)(q) || alone.iter().any(|&s| one(s,q)),clear,lo,hi,tol)? {
                self.say.unseen(faces,surfaces,p);
                found += 1;
                if found > LOOPS {
                    return Err(KernelError::failed(format!("a {} and a {} meet in more than {LOOPS} curves no edge crosses, not built yet",
                        sa.kind(),sb.kind())).into())
                }
                let met = &mut super::ssi::Known {beside:&mut *met.beside,land:&mut *met.land,held:&mut *met.held,end:met.end,interior:&[p]};
                let more = match super::ssi::trace_landing(sa,sb,&[p],met,lo,hi,tol) {
                    // past a refusal, one refused again stands where the branches read it
                    Err(_) if past => break,
                    other => other?,
                };
                if more.is_empty() {
                    // (**or a crossing past the face** (#1950): a wall cut short of its patch's corner
                    // by what was united before it is met at that corner all the same, the search
                    // walking the patch and not the face, and no seed stands there)
                    let past = &crossings.past_face;
                    let past = past[ob][fb].iter().chain(&past[oa][fa]).filter(|&&s| [sa,sb].iter()
                        .all(|f| f.implicit(s).abs() <= tol.on_curve() && f.off_patch(s).unwrap_or(0.) <= tol.on_curve()));
                    if let Some(&s) = seeds.iter().filter(|s| !interior.contains(s)).chain(past).find(|&&s| one(s,p)) {
                        alone.push(s);
                        continue
                    }
                    return Err(KernelError::failed(format!("a {} and a {} meet at {p:?}, where no edge crosses, in a curve that could not be \
                        traced, not built yet",sa.kind(),sb.kind())).at(Witness::Point(p)).into())
                }
                traced.extend(more);
            }
        }
        self.say.traced(faces,surfaces,&traced,&seeds,started.elapsed().as_secs_f64());
        Ok(traced)
    }

    /// **Phase 5**: each face split by what lies on it — its boundary's pieces, the meetings laid
    /// across it and a coincident face's boundary within it — traced in its parameters, each
    /// piece with its solid and face. The faces are split on every core, none reading another's
    /// pieces, and an error is the first face's to have one.
    fn faces_split(&self,meetings: &Meetings,split: &Split) -> Result<Vec<(Side,usize,Vec<Vec<Half>>)>,KernelError> {
        let faces: Vec<(Side,usize)> = self.solids.all().into_iter().flat_map(|s| (0..self.solids[s].faces().len()).map(move |fi| (s,fi))).collect();
        let loose = loose_at(&split.out,&self.pool);
        let split = crate::util::par::over(MANY,&faces,|&(s,fi)| -> Result<Vec<Vec<Vec<Half>>>,KernelError> {
            let f = &self.solids[s].faces()[fi];
            let (halves,loop_ends) = self.boundary_halves(s,fi,split);
            // a face clear of the other is nothing but its loops, its edges' pieces in their order
            // round them (`Arranged::clear`): one piece, not traced again (#589)
            if self.clear[s][fi] {
                let mut halves = halves.into_iter();
                let mut start = 0;
                let piece = loop_ends.iter().map(|&end| { let l = halves.by_ref().take(end-start).collect(); start = end; l }).collect();
                return Ok(vec![piece])
            }
            let mut cut = FaceCut::new(f,fi,&self.located[s],&split.out,halves,self.tol);
            for &(e,on) in &meetings.ssi_edges {
                if on.holds(s,fi).is_none() { continue }
                for &(piece,_) in &split.pieces_of[e] { if !split.gone[piece as usize] { cut.internal(split.rep[piece as usize].0); } }
            }
            // an edge's pieces that lie inside this face (on its patch too: a sheet lying in a
            // plane is that plane over its patch alone, `face_holds`)
            let inside = |we: usize,cut: &mut FaceCut| for &(piece,_) in &split.pieces_of[we] {
                if split.gone[piece as usize] { continue }
                let r = split.rep[piece as usize].0;
                let w = &split.out[r as usize];
                if matches!(w.curve,EdgeCurve::Degenerate) { continue }
                if self.located[s].face_holds(fi,w.point((w.t[0]+w.t[1])/2.,&self.pool)) { cut.internal(r); }
            };
            // a face of the other on this one's surface: its boundary's pieces inside this face
            for same in &meetings.same_pairs {
                let Some(k) = same.holds(s,fi) else { continue };
                let (other,face) = (same.s[1-k],same.f[1-k]);
                for c in self.solids[other].faces()[face].loops.iter().flatten() { inside(self.working(other,c.edge.index()),&mut cut); }
            }
            // an edge of the other a traced meeting lay along
            for &(we,_,_) in meetings.along_edges.iter().filter(|&&(_,o,face)| o == s && face == fi) { inside(we,&mut cut); }
            if s != Side::A { self.say.cut_network(s,fi,f,meetings,split,&self.pool); }
            let pieces = pieces_of_face(f,&cut.halves,&split.out,&loose,&self.pool,self.tol).inspect_err(|_| {
                if super::debug() { eprintln!("pieces: of operand {} face {fi}, {:?}",s.0,f.surface) }
            })?;
            self.adding_up(s,fi,&cut.halves,&pieces,&split.out)?;
            Ok(pieces)
        });
        let mut pieces = Vec::new();
        for ((s,fi),of) in faces.into_iter().zip(split) { for piece in of? { pieces.push((s,fi,piece)); } }
        Ok(pieces)
    }

    /// **The pieces a face is cut into at a loose edge add up to it.** `Brep::check` reads each piece
    /// alone, so one lost, laid twice or run the wrong way round a corner joined across a gap passes it.
    ///
    /// **They are counted first**: every way along an edge the face was given, its boundary's once and a
    /// cut's both, is in one piece once, a piece lost or laid twice so found whatever its size. An edge in
    /// no piece either way (a spur, a sliver no piece holds) bounded nothing.
    ///
    /// What the areas may differ by is derived. A piece's outline is closed in the parameters straight
    /// from each use's end to the next's start (`props::by_cells`), and the piece across the cut walks the
    /// same closing back, so a corner two pieces share leaves nothing, however far apart its lines end. At
    /// a corner more lines end at, the closings are the sides of a polygon between those ends: with `n` ends,
    /// each within `d` of the vertex, no more than `n d²`. Beside that is what the measuring leaves: each
    /// use's budget, and along a loose one the strip it may run outside its sheet unseen, between the
    /// sixteenths it is looked for at (`props::crossings`): at worst its gap by its length, in the
    /// whole and in the pieces.
    fn adding_up(&self,s: Side,fi: usize,given: &[Half],pieces: &[Vec<Vec<Half>>],out: &[WEdge]) -> Result<(),KernelError> {
        let tol = self.tol.length();
        let gap = |h: &Half| out[h.edge as usize].source.as_ref().map_or(0.,|e| e.tol());
        let halves = || pieces.iter().flatten().flatten().filter(|h| !h.pole);
        if pieces.len() < 2 || !halves().any(|h| gap(h) > tol) { return Ok(()) }
        let f = &self.solids[s].faces()[fi];
        // each way along an edge the face was given, in one piece once
        let mut ways: BTreeMap<u32,[i32;2]> = BTreeMap::new();
        for h in given.iter() { ways.entry(h.edge).or_default()[h.along as usize] += 1; }
        for h in halves() { ways.entry(h.edge).or_default()[h.along as usize] -= 1; }
        if let Some((&e,_)) = ways.iter().find(|(&e,left)| !matches!(out[e as usize].curve,EdgeCurve::Degenerate)
            && **left != [0,0] && !(**left == [1,1] && halves().all(|h| h.edge != e))) {
            let w = &out[e as usize];
            let p = w.point((w.t[0]+w.t[1])/2.,&self.pool);
            return Err(KernelError::failed(format!("a {}{} cut at an edge that stands off it lost or doubled a piece at {p:?}, not built yet",
                f.surface.kind(),if f.name.is_empty() { String::new() } else { format!(" (`{}`)",f.name) })).at(Witness::Point(p)))
        }
        let mut ed = Brep::editor();
        let mut vs: BTreeMap<u32,VertexId> = BTreeMap::new();
        let mut es: BTreeMap<u32,EdgeId> = BTreeMap::new();
        for h in halves() {
            let w = &out[h.edge as usize];
            let v = w.v.map(|v| *vs.entry(v).or_insert_with(|| ed.copy_vertex(&self.pool.vertex(v as usize))));
            es.entry(h.edge).or_insert_with(|| add_wedge(&mut ed,w,v,tol));
        }
        for p in pieces {
            let mut g = piece_face(f,p,false);
            for c in g.loops.iter_mut().flatten() { c.edge = es[&c.edge.raw()]; }
            ed.face(g);
        }
        // (as the result's are: a piece round a ball's pole read 0.06 of 7 mm² short without, and a sound
        // cut was refused, CADGenBench 211 through its middle, no small body known to show it)
        ed.close_poles_to(tol);
        let laid = ed.finish();
        let mut ends: BTreeMap<u32,(usize,f64)> = BTreeMap::new();
        let (mut strips,mut uses) = (0.,0);
        for h in halves() {
            let w = &out[h.edge as usize];
            let at = |x: f64| w.point(w.t[0]+(w.t[1]-w.t[0])*x,&self.pool);
            for (k,v) in w.v.into_iter().enumerate() {
                let e = ends.entry(v).or_default();
                e.0 += 1;
                e.1 = e.1.max(distance(at(k as f64),self.pool.pts[v as usize]));
            }
            uses += 1;
            let along: f64 = (0..16).map(|k| distance(at(k as f64/16.),at((k+1) as f64/16.))).sum();
            strips += gap(h).max(tol)*along;
        }
        let corners: f64 = ends.values().map(|&(n,d)| n as f64*d*d).sum();
        // (each area read to a thousandth of what the outlines may differ by, and no nearer)
        let most = READ_TO*(corners+2.*strips);
        let whole = super::props::area_to(self.solids[s],f,most);
        let sum: f64 = laid.faces().iter().map(|g| super::props::area_to(&laid,g,most)).sum();
        let budget = MEASURED*whole*uses as f64*tol/self.solids[s].size().max(tol);
        let within = corners+2.*strips+budget;
        if self.say.debug { eprintln!("pieces: of operand {} face {fi}, loose, add up to {sum:e} of {whole:e}: {:e} off, within {within:e}",s.0,sum-whole) }
        if (sum-whole).abs() <= within { return Ok(()) }
        Err(KernelError::failed(format!("a {}{} cut at an edge that stands off it is cut into pieces of {sum:.6} mm\u{b2}, not its {whole:.6}, not built yet",
            f.surface.kind(),if f.name.is_empty() { String::new() } else { format!(" (`{}`)",f.name) })))
    }

    /// **An edge bounding a face read as one surface with its own lies off that face as far as it
    /// stands from it** (#976): two faces within `ON_CURVE` tolerances of each other are one surface
    /// (`classed`), and no meeting is laid between them, so an edge of the one bounds a piece of the
    /// other as it is. It stands off its own surface by its own gap, and off the other's by that and
    /// how far the two stand apart, which merging edges (step 4) never measures, there being one.
    /// **So with an edge laid along another solid's face** (`Crossings::along_face`, #931), as near it
    /// and on another surface: the line a slide's wall leaves its tool's by, 4e-7 off the wall of the
    /// slide before, turned from it by 0.03°.
    fn off_shared(&self,meetings: &Meetings,crossings: &Crossings,pieces: &[(Side,usize,Vec<Vec<Half>>)],split: &mut Split) {
        let Split {pieces_of,out,rep,..} = split;
        for (s,fi,piece) in pieces {
            let one = meetings.same_pairs.iter().any(|m| m.holds(*s,*fi).is_some());
            let laid: BTreeSet<u32> = crossings.along_face[*s][*fi].iter().flat_map(|&we| &pieces_of[we])
                .map(|&(p,_)| rep[p as usize].0).collect();
            if !one && laid.is_empty() { continue }
            let surface = &self.solids[*s].faces()[*fi].surface;
            for h in piece.iter().flatten() {
                if !one && !laid.contains(&h.edge) { continue }
                let w = &mut out[h.edge as usize];
                let EdgeCurve::Curve(c) = &w.curve else { continue };
                let within = w.gap+self.tol.on_curve();
                let mut most = w.gap.max(self.tol.length());
                let mut witness = None;
                for k in 0..=8 {
                    let t = w.t[0]+(w.t[1]-w.t[0])*k as f64/8.;
                    let p = c.point(t);
                    let foot = surface.point(surface.inverse(p));
                    let d = distance(foot,p);
                    if d > most && d <= within { most = d; witness = Some((t,foot)); }
                }
                if witness.is_some() { (w.gap,w.witness) = (most,witness); }
            }
        }
    }

    /// Face `fi` of solid `s`'s boundary as halves — each of its edges' pieces, the way its loop
    /// walks it, with its curve in the face's parameters (`piece_pcurve`) — and where each loop's
    /// halves end.
    fn boundary_halves(&self,s: Side,fi: usize,split: &Split) -> (Vec<Half>,Vec<usize>) {
        let sol = self.solids[s];
        let f = &sol.faces()[fi];
        let mut halves: Vec<Half> = Vec::new();
        let mut loop_ends: Vec<usize> = Vec::new();
        for l in &f.loops {
            for c in l {
                let orig = &sol.edges()[c.edge.index()];
                let mut ps = split.pieces_of[self.working(s,c.edge.index())].clone();
                if c.reversed { ps.reverse(); }
                for (piece,[ta,tb]) in ps {
                    if split.gone[piece as usize] { continue }
                    let (r,flip) = split.rep[piece as usize];
                    let at = |t: f64| c.pcurve.at(t,orig,&f.surface,sol.vertices());
                    let (ua,ub) = (at(ta),at(tb));
                    let merged = (r != piece).then(|| (&split.out[r as usize],flip));
                    // (a piece with a pcurve of its own merged into another edge: that pcurve carried
                    // onto the other's parameter, where it holds)
                    let carried = merged.and_then(|(w,_)| carried_pcurve(&c.pcurve,orig,[ta,tb],w,&f.surface,self.tol));
                    if super::debug() && merged.is_some() && matches!(c.pcurve,Pcurve::Curve(_)) {
                        eprintln!("pieces: operand {} face {fi} edge {}'s piece merged into {r}: its own pcurve {}",s.0,c.edge,
                            if carried.is_some() { "carried" } else { "not carried, the edge inverted" })
                    }
                    let pcurve = carried.unwrap_or_else(|| piece_pcurve(&c.pcurve,&f.surface,merged,ua,ub));
                    let along = !c.reversed != flip;
                    let (from,to) = if c.reversed { (ub,ua) } else { (ua,ub) };
                    halves.push(Half {edge:r,along,pcurve,from,to,pole:false});
                }
            }
            loop_ends.push(halves.len());
        }
        (halves,loop_ends)
    }
}

/// **Whether curve `a` over `ta` lies along `b` over `tb` wherever the two overlap** (#847): every
/// one of `a`'s points sampled whose foot on `b` falls inside `tb` stands within `reach` of it, and
/// the points so standing span far more than the reach — two meetings that are one curve, laid by
/// two pairs of faces. A curve crossing the other, or touching it at a point, strays from it beside
/// the crossing; one too short to tell is not taken for it.
pub fn along_one_another(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],reach: f64) -> bool {
    const N: usize = 16;
    let round = |u: f64| b.period().map_or(u,|period| around(u,tb[0],period));
    let inside = |u: f64| u >= tb[0] && u <= tb[1];
    // the points on it first, and only where those tell it lies along, whether another strays: most
    // pairs asked of have none, and are told so with no far point's foot
    let (mut along,mut off): (Vec<V>,Vec<V>) = (Vec::new(),Vec::new());
    for k in 0..=N {
        let p = a.point(ta[0]+(ta[1]-ta[0])*k as f64/N as f64);
        match b.inverse_within(p,reach) { None => off.push(p),Some(u) if inside(round(u)) => along.push(p),Some(_) => () }
    }
    along.len() >= 3 && distance(along[0],along[along.len()-1]) > 64.*reach && !off.into_iter().any(|p| inside(round(b.inverse(p))))
}

/// Whether a curve comes nowhere near the box `[lo, hi]` (a far crossing of two nearly parallel
/// meridians), proved: a line clipped by the box's slabs to nothing; any other curve far faster
/// than the box is wide, none of its samples over its own parameter in the box, and its
/// enclosures (`enclose`) over its stretch, halved where one reaches the box, each proved clear of
/// it within `FAR_PIECES` of them. A sample is no proof: a plane through a screw's axis cuts the
/// sheet a cone's contact ruling screws into next to the cut's pole, where the ruling runs nearly
/// parallel to the plane, so the whole of the cut on the sheet's patch is a ten-thousandth of its
/// parameter wide and no sample lands on it (brep-bench's frustum screwed across a ring sector:
/// the groove's walls left uncut by the sector's end at polar angle 0, and the cut kept wrong).
/// A stretch whose enclosure is unbounded (a pole) or measured, not proved, is never far.
fn far(c: &Curve,lo: V,hi: V) -> bool {
    use crate::enclose::Enclosed;
    match *c {
        Curve::Line {p,d} => {
            let (mut t0,mut t1) = (f64::NEG_INFINITY,f64::INFINITY);
            for k in 0..3 {
                if d[k].abs() < part::NOUGHT { if p[k] < lo[k] || p[k] > hi[k] { t0 = 1.; t1 = 0.; } continue }
                let (a,z) = ((lo[k]-p[k])/d[k],(hi[k]-p[k])/d[k]);
                t0 = t0.max(a.min(z)); t1 = t1.min(a.max(z));
            }
            t0 > t1
        }
        _ => {
            if !(c.speed() > FAST*(1.+norm(crate::util::space::sub(hi,lo)))) { return false }
            let Some([a,b]) = c.period().map(|p| [0.,p]).or_else(|| super::geom::curve_domain(c)) else { return false };
            let inside = |q: V| (0..3).all(|k| q[k] >= lo[k] && q[k] <= hi[k]);
            if (0..=256).any(|j| inside(c.point(a+(b-a)*j as f64/256.))) { return false }
            let mut stretches = vec![[a,b]];
            let mut left = FAR_PIECES;
            while let Some([s,t]) = stretches.pop() {
                let p = c.enclose([[s,t]]);
                if !p.proved || !p.bounded() { return false }
                if (0..3).any(|k| p.at[k].lo() > hi[k] || p.at[k].hi() < lo[k]) { continue }
                if left < 2 { return false }
                left -= 2;
                let m = 0.5*(s+t);
                if !(m > s && m < t) { return false }
                stretches.push([s,m]);
                stretches.push([m,t]);
            }
            true
        }
    }
}

/// How many of a curve's enclosures `far` may read past its first in proving it clear of a box.
const FAR_PIECES: usize = 256;

/// A curve's stretches between the points on it (`ts`, each a parameter and a vertex), which are
/// sorted along it: a closed curve's from each to the next and from the last round to the first,
/// or — with none — the whole curve from a vertex pooled at its start; an open curve's between
/// each two in turn.
fn spans(c: &Curve,domain: Option<[f64;2]>,ts: &mut [(f64,u32)],pool: &mut Pool) -> Vec<([f64;2],[u32;2])> {
    let mut spans: Vec<([f64;2],[u32;2])> = Vec::new();
    match c.period() {
        Some(period) => {
            for t in ts.iter_mut() { t.0 = around(t.0,0.,period); }
            ts.sort_by(|x,y| x.0.total_cmp(&y.0));
            if ts.is_empty() {
                let v = pool.at(c.point(0.));
                spans.push(([0.,period],[v,v]));
            } else {
                for k in 0..ts.len() {
                    let (t0,v0) = ts[k];
                    let (mut t1,v1) = ts[(k+1)%ts.len()];
                    if k+1 == ts.len() { t1 += period; }
                    spans.push(([t0,t1],[v0,v1]));
                }
            }
        }
        None => {
            ts.sort_by(|x,y| x.0.total_cmp(&y.0));
            // a clamped B-spline whose ends meet (`domain`: a rational ellipse's rim cut square to
            // its sweep) is closed with no period: round it as a closed curve, its stretches split
            // where its parameter starts again, at the vertex both its ends are
            if let Some([lo,hi]) = domain {
                // (the vertex is at both ends, wherever along the curve it was read: found at its
                // far end and set down at `lo` there, it stood after the points it comes before,
                // and the stretch from the last of them round to it was never laid, #879)
                let start = pool.at(c.point(lo));
                let mut at: Vec<(f64,u32)> = vec![(lo,start)];
                at.extend(ts.iter().copied().filter(|&(_,v)| v != start));
                at.push((hi,start));
                for w in at.windows(2) { if w[1].0 > w[0].0 { spans.push(([w[0].0,w[1].0],[w[0].1,w[1].1])); } }
                return spans
            }
            for w in ts.windows(2) { spans.push(([w[0].0,w[1].0],[w[0].1,w[1].1])); }
        }
    }
    spans
}

/// How many steps a stretch of a meeting is walked over a periodic surface it lies on
/// (`strays`).
const STRAY_STEPS: usize = 64;

/// How far a stretch's walk may stand off the line between its ends, in a period of its surface's
/// parameter, and be laid as one edge (`unstrayed`): under the half a period an inverse curve's
/// branch is read within, with room for a chord's middle that stands off the curve.
const STRAY: f64 = 3./8.;

/// **A meeting's stretch is laid as edges each within reach of its chord on both surfaces**
/// (`Pcurve::Inverse` reads an edge's curve on a periodic surface on the branch nearest the line
/// between its ends' parameters): a stretch whose walk over either surface strays more than
/// `STRAY` of a period from that line — a meeting leaving a cylinder's seam and coming back to it
/// from the same side two hundred degrees round, its ends both at `u = 2π` — is cut at its middle,
/// at a vertex of its own, and each half read again, so no edge's branch leaps a period between
/// its ends. Laid whole, its parameters past the middle read a period off, and the piece of the
/// face it bounded with the seam turned inside out: two equal cylinders crossing askew, a plate
/// cross-drilled through its holes, a coil and a rod through it, each "a hole in no piece".
/// A walk that itself leaps (a pole crossed, where the collapsed parameter jumps) is left whole.
fn unstrayed(c: &Curve,t: [f64;2],v: [u32;2],surfaces: [&Surface;2],pool: &mut Pool) -> Vec<([f64;2],[u32;2])> {
    let mut laid = Vec::new();
    let mut stack = vec![(t,v,0)];
    while let Some((t,v,depth)) = stack.pop() {
        // (the stretch's points read once, walked over each surface)
        let pts: Vec<V> = (0..=STRAY_STEPS).map(|j| c.point(t[0]+(t[1]-t[0])*j as f64/STRAY_STEPS as f64)).collect();
        if depth < 4 && surfaces.iter().any(|s| strays(&pts,s)) {
            let m = 0.5*(t[0]+t[1]);
            let vm = pool.at(c.point(m));
            stack.push(([m,t[1]],[vm,v[1]],depth+1));
            stack.push(([t[0],m],[v[0],vm],depth+1));
        } else { laid.push((t,v)) }
    }
    laid
}

/// Whether a stretch, its points `pts` evenly along it walked over `s` each unwrapped from the
/// last, stands more than `STRAY` of a period off the line between its ends in a periodic
/// parameter; never where a step leaps (`leaps`: the walk crossing a pole).
fn strays(pts: &[V],s: &Surface) -> bool {
    let periods = s.periods();
    if periods.iter().all(Option::is_none) { return false }
    let mut uv = s.inverse(pts[0]);
    let mut walked = Vec::with_capacity(pts.len());
    walked.push(uv);
    for &p in &pts[1..] {
        let next = unwrap(s.inverse_near(p,uv),uv,periods);
        if leaps(periods,uv,next) { return false }
        uv = next;
        walked.push(uv);
    }
    let (a,b,n) = (walked[0],walked[walked.len()-1],(walked.len()-1) as f64);
    (0..2).any(|k| periods[k].is_some_and(|p| walked.iter().enumerate().any(|(j,q)| {
        let line = a[k]+(b[k]-a[k])*j as f64/n;
        (q[k]-line).abs() > STRAY*p
    })))
}

/// Whether a step of a walk over a surface of `periods`, from `a` to `b` in its parameters, turns a
/// periodic parameter by more than an eighth of its period: one too long to unwrap from the last
/// (beside a pole, or across it).
fn leaps(periods: [Option<f64>;2],a: Uv,b: Uv) -> bool { (0..2).any(|k| periods[k].is_some_and(|p| (b[k]-a[k]).abs() > p/8.)) }

/// A clamped B-spline's parameter domain where its two ends are one point (within `tol`) and it
/// runs round a loop far wider than that: a closed curve with no period, whose parameter does not
/// run round — not a fitted meeting shrunk to a point, all of it within a few tolerances of its ends.
/// So too an open trace whose ends are one point: a meeting leaving a point and coming back to it
/// along another branch, a corner there — a cone lying on a torus, its apex on the torus's top
/// circle, met it in a loop from the apex round to the apex, which with its one vertex bounded no
/// span and cut neither face.
fn closed_domain(c: &Curve,tol: Tol) -> Option<[f64;2]> {
    let [lo,hi] = match c {
        Curve::BSpline(b) => b.domain(),
        Curve::Traced(t) if !t.closed && t.pts.len() > 2 => [0.,(t.pts.len()-1) as f64],
        _ => return None,
    };
    let start = c.point(lo);
    if distance(start,c.point(hi)) > tol.length() { return None }
    c.read_over([lo,hi],16).any(|p| distance(p,start) > tol.clear()).then_some([lo,hi])
}

/// **A piece's own curve in its face's parameters carried onto the edge it is merged into** (#942,
/// the full turn): a double curve's chord on one leaf of a tube, drawn as a polyline through the
/// places its trace passes with its pcurve through their parameters, is merged with the other leaf's
/// chord, one curve in space; inverted onto the face from the other's curve, its parameters landed on
/// the leaf beyond the fold, 1.3e-5 off. So the piece's own pcurve's vertices are carried: each
/// moved to the other edge's parameter of its nearest point (from the nearest of the other's points
/// at `PCURVE_CARRIED` places, by Newton's steps along it), and a stretch between two that does not
/// hold given its middle too — the other's point there, its nearest on the piece — until each holds
/// or the stretch is the rounding's: beside a fold a leaf's parameters run as the square root of the
/// length along it, and no curve through places spread evenly along the other holds (the full
/// turn's beside its swallowtail point, 3.4e-5 off at a thousand of them). Held where the surface
/// along it stands within a quarter of `tol` of the other's curve, or the gap the arrangement already
/// lets the other stand off the piece's faces, at each stretch's quarters (its ends the piece's own,
/// which stand from the other's as far as their vertices let them). None for a piece whose own
/// pcurve is no polyline, or where it does not hold (the inverse is then read).
fn carried_pcurve(own: &Pcurve,orig: &Edge,[ta,tb]: [f64;2],w: &WEdge,surface: &Surface,tol: Tol) -> Option<Pcurve> {
    use crate::util::space::{dot,sub};
    let Pcurve::Curve(pc) = own else { return None };
    let Curve::BSpline(b) = &**pc else { return None };
    let (EdgeCurve::Curve(mine),EdgeCurve::Curve(theirs)) = (&orig.curve,&w.curve) else { return None };
    if b.degree != 1 || b.weights.is_some() { return None }
    let (lo,hi) = (ta.min(tb),ta.max(tb));
    // (Newton's steps onto a curve's nearest point to `x` from `s`, within `[l, h]`: a start within
    // a sample's share converges in a few; the count is the corrector's, past which it does not)
    let nearest = |c: &Curve,x: V,mut s: f64,[l,h]: [f64;2]| -> f64 {
        for _ in 0..16 {
            let (p,d) = c.d1(s);
            let dd = dot(d,d);
            if !(dd > 0.) { break }
            let step = dot(sub(p,x),d)/dd;
            s = (s-step).clamp(l,h);
            if step.abs() <= f64::EPSILON*(h-l).max(s.abs()) { break }
        }
        s
    };
    let n = 8*PCURVE_CARRIED;
    let ws: Vec<f64> = (0..=n).map(|k| w.t[0]+(w.t[1]-w.t[0])*k as f64/n as f64).collect();
    let wx: Vec<V> = ws.iter().map(|&t| theirs.point(t)).collect();
    let foot = |x: V| -> f64 {
        let k = (0..wx.len()).min_by(|&i,&j| distance(wx[i],x).total_cmp(&distance(wx[j],x))).unwrap_or(0);
        nearest(theirs,x,ws[k],w.t)
    };
    let bar = (tol.fit()).max(w.gap);
    let place = |s: f64| { let q = pc.point(s); [q[0],q[1],0.] };
    let mut nodes: Vec<f64> = b.knots[1..b.knots.len()-1].iter().copied().filter(|&k| k > lo && k < hi).collect();
    nodes.push(lo);
    nodes.push(hi);
    let mut placed: Vec<(f64,f64)> = nodes.iter().map(|&s| (foot(mine.point(s)),s)).collect();
    placed.sort_by(|x,y| x.0.total_cmp(&y.0));
    placed.dedup_by(|x,y| x.0-y.0 <= f64::EPSILON*(w.t[1]-w.t[0]));
    if let Some(f) = placed.first_mut() { f.0 = w.t[0] }
    if let Some(l) = placed.last_mut() { l.0 = w.t[1] }
    let holds = |p: &[(f64,f64)],k: usize| -> bool {
        let (t0,t1) = (p[k].0,p[k+1].0);
        let (u0,u1) = (place(p[k].1),place(p[k+1].1));
        (1..4).all(|j| {
            let f = j as f64/4.;
            let q = [u0[0]+(u1[0]-u0[0])*f,u0[1]+(u1[1]-u0[1])*f];
            distance(surface.point(q),theirs.point(t0+(t1-t0)*f)) <= bar
        })
    };
    let mut k = 0;
    while k+1 < placed.len() {
        if holds(&placed,k) { k += 1; continue }
        let ((t0,s0),(t1,s1)) = (placed[k],placed[k+1]);
        let tm = 0.5*(t0+t1);
        if !(tm > t0 && tm < t1) { return None }
        placed.insert(k+1,(tm,nearest(mine,theirs.point(tm),0.5*(s0+s1),[lo,hi])));
    }
    let ts: Vec<f64> = placed.iter().map(|p| p.0).collect();
    let uvs: Vec<V> = placed.iter().map(|p| place(p.1)).collect();
    let curve = crate::nurbs::interpolate(&uvs,&ts,1)?;
    Some(Pcurve::Curve(std::sync::Arc::new(Curve::BSpline(std::sync::Arc::new(curve)))))
}

/// How many places along the edge a merged piece is merged into the nearest of its points to each
/// of the piece's own is first sought among, eight times over (`carried_pcurve`): a start for
/// Newton's steps, which settle it.
const PCURVE_CARRIED: usize = 64;

/// The curve in a face's parameters, from `ua` to `ub`, of a piece of one of its edges, whose
/// own is `own`: the same kind, where the piece stands for itself; where it is `merged` into
/// another edge (that edge, and whether it runs the other way round), the straight line that
/// edge is in the face's parameters (`iso_pcurve`), else the surface's inverse of it.
fn piece_pcurve(own: &Pcurve,surface: &Surface,merged: Option<(&WEdge,bool)>,ua: Uv,ub: Uv) -> Pcurve {
    let Some((w,flip)) = merged else {
        return match own {
            Pcurve::Line {..} => Pcurve::Line {a:ua,b:ub},
            Pcurve::Inverse {..} => Pcurve::Inverse {a:ua,b:ub},
            // keyed to the curve's own parameter, which a piece of the edge keeps
            Pcurve::Curve(c) => Pcurve::Curve(c.clone()),
        }
    };
    let iso = match &w.curve { EdgeCurve::Curve(c) => iso_pcurve(surface,c,w.t),EdgeCurve::Degenerate => None };
    if let Some((a,b)) = iso { Pcurve::Line {a,b} }
    else if flip { Pcurve::Inverse {a:ub,b:ua} } else { Pcurve::Inverse {a:ua,b:ub} }
}

/// **Where two faces touch rather than cross**, their normals parallel: no trace can follow such
/// a meeting, and none need pass it. Along an edge one of them lies in (a fillet's face against
/// the face it rolls on), that edge is their meeting there; at a point where they meet alone
/// (`ssi::touch`), that point is; outside either face, nothing built is. Each is a meeting known,
/// beside which a trace ends (`ssi::trace_beside`).
struct Touches<'s,'a> {
    arr: &'s Arrangement<'a>,
    faces: Two,
    surfaces: [&'s Surface;2],
    /// each edge they touch along, over its stretch
    stretches: &'s [(&'s Curve,[f64;2])],
    /// how far off such an edge a point near both may stand: a point within `tol` of two surfaces
    /// touching may stand the square root of `tol` times their size off the curve they touch along
    spread: f64,
    /// the smaller face's size, which a touch read alone is small beside
    least: f64,
    /// the touches read, as they alone are met there or not, each known over its radius
    read: Vec<(super::ssi::Touch,bool)>,
}

impl<'s,'a> Touches<'s,'a> {
    fn new(arr: &'s Arrangement<'a>,faces: Two,stretches: &'s [(&'s Curve,[f64;2])]) -> Touches<'s,'a> {
        let surfaces = [0,1].map(|k| &arr.solids[faces.s[k]].faces()[faces.f[k]].surface);
        let size = |k: usize| { let bx = arr.boxes[faces.s[k]][faces.f[k]]; distance(bx.0,bx.1) };
        let spread = arr.touch_spread(faces);
        let least = size(0).min(size(1));
        Touches {arr,faces,surfaces,stretches,spread,least,read:Vec::new()}
    }

    /// Whether the two meet at `p` nearly tangent: too shallowly for a trace to follow.
    fn shallow(&self,p: V) -> bool {
        norm(crate::util::space::cross(self.surfaces[0].gradient(p),self.surfaces[1].gradient(p))) < super::ssi::SHALLOW
    }

    /// Whether `p` lies on an edge they touch along, within its stretch.
    fn on_contact(&self,p: V) -> bool {
        self.stretches.iter().any(|&(c,span)| {
            let mut t = c.inverse(p);
            if let Some(period) = c.period() { t = around(t,span[0],period); }
            let q = c.point(t.clamp(span[0],span[1]));
            distance(q,p) <= self.spread.max(self.arr.tol.on_curve())
                && !super::meeting::parted(self.surfaces[0],self.surfaces[1],p,q,self.arr.tol)
        })
    }

    /// **Where the two touch along an edge one of them lies in**: its points seed nothing, and
    /// any other meeting is traced from the rest.
    fn touching(&self,p: V) -> bool { self.shallow(p) && self.on_contact(p) }

    /// **Where the two touch at a point**: to second order their meeting there is the point alone,
    /// or two branches crossing at it (`ssi::touch`); where none of the branches runs into both
    /// faces the two meet there alone, and nothing is traced through it. A touch with a branch
    /// into both is left to the trace, which refuses it. Each read is kept, as alone or not,
    /// within its radius. **A definite touch is alone where its higher orders keep it so over its
    /// radius** (`ssi::alone_over`, #996 §3), whatever the faces' size: no branch is asked after,
    /// so no face need reach past it. Branches are asked after twice the radius out, which only
    /// a touch small beside the smaller face reaches on it.
    fn alone(&mut self,p: V) -> bool {
        let (tol,(sa,sb)) = (self.arr.tol,(self.surfaces[0],self.surfaces[1]));
        let Some(at) = super::ssi::touch_near(sa,sb,p,tol) else { return false };
        let Some(t) = super::ssi::touch(sa,sb,at) else { return false };
        if distance(at,p) > t.radius { return false }
        let lone = if t.branches.is_empty() { super::ssi::alone_over(sa,sb,&t) } else {
            if t.radius > 0.05*self.least { return false }
            let place = |k: usize,d: V| {
                let s = self.surfaces[k];
                let q = crate::util::space::add(at,crate::util::space::scale(d,2.*t.radius));
                self.arr.located[self.faces.s[k]].face_place(self.faces.f[k],s.point(s.inverse(q)))
            };
            !t.branches.iter().any(|&d| place(0,d) != Place::Out && place(1,d) != Place::Out)
        };
        if lone { self.arr.say.touch_alone(self.faces,self.surfaces,&t); }
        self.read.push((t,lone));
        lone
    }

    /// **Where they touch outside a face**: no part of what is built, so no trace need pass it (a
    /// fillet's canal run on past the face that cuts it off lies tangent to the face it rolls on
    /// beyond the contact's end).
    fn outside(&self,p: V) -> bool {
        (0..2).any(|k| {
            let s = self.surfaces[k];
            self.arr.located[self.faces.s[k]].face_place(self.faces.f[k],s.point(s.inverse(p))) == Place::Out
        })
    }

    /// Whether `p` is beside a meeting already known: about a point they touch at, read alone, or
    /// where they touch beside an edge they touch along, or outside a face — the cheapest asked
    /// first.
    fn beside(&mut self,p: V) -> bool {
        let known = self.read.iter().find(|(t,_)| distance(t.at,p) <= t.radius).map(|&(_,lone)| lone);
        known == Some(true) || self.shallow(p) && (self.on_contact(p) || self.outside(p) || known.is_none() && self.alone(p))
    }
}

/// **A touch reaching an edge's own end is that end** (#880 Q1b; `query`'s `tangential` for two
/// curves): an edge leaving a surface tangent to it — a swept sheet's rail, the path of a point of
/// the tool's contact, leaves the tool posed at its end along it — stays within the tolerance of it
/// over a stretch the square root of the tolerance times its curvature long, and the search reads
/// that run's far end as a touch of its own: a vertex a hair along the edge, merged with whatever
/// stood near (a seam's crossing of the rim), and the sheet's corner tangled. A root from which the
/// edge runs back to its nearer end within `ON_CURVE` tolerances of the surface all the way is
/// read at that end, a touch. **But a crossing beside an end that is no
/// vertex of the meeting stays where it is** (#711): the edge lies in each of its own faces, so it
/// meets the surface on each one's meeting with it (`by_face`, those in closed form), and each of
/// those takes a vertex only from within `ON_CURVE` tolerances. Where the edge crosses the surface
/// beside its end, clear of it (`Tol::clear`), at a point on every one of them, and the end is off
/// one, that point is the vertex. Read at the end, near as that stands to a surface a degree from
/// one of the edge's faces, that face's meeting passed the vertex by and ran on past the face's
/// boundary, a slit in the other's (a ball-end mill's half cylinder crossing the last pass's 1e-3
/// from where that leaves the stock's top).
///
/// **Nor, within `clear` of it, where nothing takes a vertex at the end** (#1978): the end is off every
/// one of those meetings, or it is no `corner`, no face coming to it but the edge's own, and off one of
/// theirs. At a corner the meeting of the face that comes to it takes the vertex there, and the two are
/// one place. At the foot of a hollow's seam nothing does: the seam crosses the ball sunk into the hollow
/// beside the rim, and the rim beside the seam, and read at the seam's foot, which the circle the two
/// balls meet in passes more than `ON_CURVE` off, that circle had no vertex on either.
///
/// **Nor is it the end where the edge has gone out of the surface between the two and back** (#1950): by
/// more than the tolerance, however little, they are two crossings (`leaves`). A boss's seam leaning a
/// hair off square to the edge its foot crosses leaves the wall that foot sweeps by 7.5e-7.
///
/// **At the arrangement's own tolerance `tol`, not the edge's** (#976): an edge measured 1.2e-6 off
/// its faces crosses a wall steeply 1.4e-6 from its end, and so does every other edge along the two
/// walls that cross there, each a point of its own. Taken to its end at eight times what it was
/// measured at, that one alone was a touch at the corner, the meeting's curve passed the corner by,
/// and the wall's strip was closed at its foot and open at its top.
fn at_its_ends(meets: Meets,c: &Curve,t: [f64;2],surface: &Surface,by_face: &[Vec<Curve>],corner: [bool;2],tol: Tol) -> Meets {
    let Meets::At(roots) = meets else { return meets };
    let reach = tol.on_curve();
    let on_each = |s: f64| {
        let p = c.point(s);
        by_face.iter().all(|cs| cs.iter().any(|g| g.passes(p,reach)))
    };
    let off_every = |s: f64| {
        let p = c.point(s);
        !by_face.iter().flatten().any(|g| g.passes(p,reach))
    };
    // (the surface's sign at the end, and as far past the crossing)
    let crosses = |end: f64,s: f64| {
        let past = (s+(s-end)).clamp(t[0],t[1]);
        surface.implicit(c.point(end))*surface.implicit(c.point(past)) < 0.
    };
    let hugs = |a: f64,b: f64| super::query::places_on(c,[a.min(b),a.max(b)],surface).all(|s| surface.implicit(c.point(s)).abs() <= reach);
    let returns = |end: f64,s: f64| {
        let past = surface.implicit(c.point((s+(s-end)).clamp(t[0],t[1])));
        (1..BETWEEN).any(|k| {
            let between = surface.implicit(c.point(end+(s-end)*k as f64/BETWEEN as f64));
            between.abs() > tol.length() && between*past < 0.
        })
    };
    let mut out: Vec<(f64,bool)> = Vec::with_capacity(roots.len());
    for (s,touch) in roots {
        let end = if s-t[0] <= t[1]-s { t[0] } else { t[1] };
        let (s,touch) = if s == end || !hugs(end,s) { (s,touch) }
            else if returns(end,s) { (s,false) }
            else if !on_each(end) && on_each(s) && crosses(end,s)
                && (distance(c.point(s),c.point(end)) > tol.clear() || !corner[(end == t[1]) as usize] || off_every(end)) { (s,false) }
            else { (end,true) };
        if !out.iter().any(|r| r.0 == s) { out.push((s,touch)) }
    }
    Meets::At(out)
}

/// **Two crossings either side of a saddle are the touch between them** (#711): where a surface of
/// the edge's own touches `surface` at a saddle — within the reach a touch is found in, a few
/// tolerances through — their meeting is traced through that point, its branches crossing there.
/// The edge, passing it, crosses `surface` a little to either side, the square root of that depth
/// times its curvature off, where no traced curve runs (a ring's inner side five tolerances through
/// a wall: its seam circle crossed the wall 7e-4 above the touch and below, each a vertex on no
/// curve, and the ring's pieces did not close). Two crossings next to one another, the edge within
/// `ON_CURVE` tolerances of `surface` all the way between, and such a touch on it there, are read as
/// that touch. A touch the two only rest on one another at is no saddle: what they meet along round
/// it is a curve of its own, and the edge crosses that.
fn at_a_saddle(meets: Meets,c: &Curve,own: &[&Surface],surface: &Surface,tol: Tol) -> Meets {
    let Meets::At(mut roots) = meets else { return meets };
    let reach = tol.on_curve();
    roots.sort_by(|a,b| a.0.total_cmp(&b.0));
    let saddle = |a: f64,b: f64| {
        if !(0..=16).all(|k| surface.implicit(c.point(a+(b-a)*k as f64/16.)).abs() <= reach) { return None }
        own.iter().find_map(|own| {
            let p = super::ssi::touch_near(own,surface,c.point(0.5*(a+b)),tol)?;
            if super::ssi::touch(own,surface,p)?.branches.is_empty() { return None }
            let x = c.inverse(p);
            let x = c.period().map_or(x,|period| around(x,a,period));
            // (between the two, and neither of them: sought over a patch the edge bounds, a touch past
            // the patch is held at the edge's end, where the edge crosses, #1950)
            let apart = |y: f64| distance(c.point(x),c.point(y)) > tol.length();
            (a < x && x < b && apart(a) && apart(b) && distance(c.point(x),p) <= reach).then_some(x)
        })
    };
    let mut out: Vec<(f64,bool)> = Vec::with_capacity(roots.len());
    for (s,touch) in roots {
        match out.last().filter(|last| !last.1 && !touch).and_then(|last| saddle(last.0,s)) {
            Some(x) => { out.pop(); out.push((x,true)); }
            None => out.push((s,touch)),
        }
    }
    Meets::At(out)
}

/// **An edge through where a surface of its own rests on the other** (#994): an edge lies in each
/// of its own faces' surfaces, so where one of those touches `surface` at a point and the two
/// rest on one another there (`ssi::alone_over`: a definite touch, nothing but the point their
/// meeting within its radius), the edge meets `surface` within that radius only at that point, a
/// touch. Read where the two surfaces' meeting has no closed form — where it has, the touch is
/// their known meeting (`ssi::meeting_resting`), read by `on_known` — and the search over its
/// stretch `t` is refused: a double root it cannot prove, a blend's seam circle through the point
/// where a round's torus rests on the blend. Read from the edge's samples nearest `surface`: each such touch the edge passes through, its parameter, and
/// the rest of the stretch either side of the reach searched by `search`. `None` where no
/// such touch is found, or the rest is refused again.
fn resting_on(c: &Curve,t: [f64;2],own: &[&Surface],surface: &Surface,tol: Tol,search: &dyn Fn([f64;2]) -> Meets) -> Option<Meets> {
    const N: usize = 64;
    let at = |k: usize| t[0]+(t[1]-t[0])*k as f64/N as f64;
    let off: Vec<f64> = (0..=N).map(|k| surface.implicit(c.point(at(k))).abs()).collect();
    // the touches the edge passes through: from each sample nearest the surface among its neighbours
    let mut touches: Vec<(f64,f64)> = Vec::new();
    for k in 0..=N {
        if !(k == 0 || off[k] <= off[k-1]) || !(k == N || off[k] <= off[k+1]) { continue }
        for &own in own {
            let Some(p) = super::ssi::touch_near(own,surface,c.point(at(k)),tol) else { continue };
            let Some(touch) = super::ssi::touch(own,surface,p) else { continue };
            if !super::ssi::alone_over(own,surface,&touch) { continue }
            let x = c.inverse(p);
            let x = match c.period() { Some(period) => around(x,t[0],period),None => x };
            if !(t[0] <= x && x <= t[1]) || distance(c.point(x),p) > tol.on_curve() { continue }
            // along the edge, the stretch within the reach
            let half = touch.radius/c.speed().max(part::NOUGHT);
            if !touches.iter().any(|&(y,_)| (y-x).abs() <= half) { touches.push((x,half)) }
        }
    }
    if touches.is_empty() { return None }
    touches.sort_by(|a,b| a.0.total_cmp(&b.0));
    let mut roots: Vec<(f64,bool)> = Vec::new();
    let mut from = t[0];
    for &(x,half) in touches.iter().chain([&(f64::INFINITY,0.)]) {
        let to = if x.is_finite() { (x-half).max(t[0]) } else { t[1] };
        if to > from {
            match search([from,to]) {
                Meets::At(r) => roots.extend(r),
                Meets::Along | Meets::Refused(_) => return None,
            }
        }
        if !x.is_finite() { break }
        roots.push((x,true));
        from = (x+half).min(t[1]);
    }
    Some(Meets::At(roots))
}

/// **Where an edge crosses a meeting curve that is a plane's cut of a screwed sheet, in closed
/// form** (`on_known`; `None` where the edge is none of these, left to `meeting::crossings`): the
/// cut lies in its plane, so the edge crosses it only where it crosses the plane. A line lying in
/// that plane crosses it as two curves on the plane do (`query::crossings_in`: the cut's roots on a
/// plane through the line); any other line meets the plane once, a crossing where that point lies on
/// the cut, within its stretch; a helix of the sheet, or a cut of it or of another sheet of the
/// screw on the same plane, where their rules agree (`query::screwed_crossings`). Each crossing's
/// parameter on the edge. Sampled and polished instead (each polish inverting the cut), the 236
/// such crossings of brep-bench's swept/tetrahedron-screwed were more than half its arrangement's
/// edges' time.
fn cut_crossings(c: &Curve,t: [f64;2],g: &Curve,span: [f64;2],tol: Tol) -> Option<Vec<f64>> {
    use crate::util::space::dot;
    let reach = tol.on_curve();
    let Some(cut) = g.defined::<crate::blend::SheetCut>() else { return None };
    if let Curve::Line {p,d} = *c {
        if !(t[0].is_finite() && t[1].is_finite()) { return None }
        let m = norm(cut.n);
        if !(m > 0.) { return None }
        let n = scale(cut.n,1./m);
        let h = cut.h/m;
        let off = |s: f64| dot(n,c.point(s))-h;
        if off(t[0]).abs() <= reach && off(t[1]).abs() <= reach {
            let plane = Surface::Plane(super::geom::Frame::about(scale(n,h),n));
            return match super::query::crossings_within(&plane,c,t,g,span,tol) {
                Ok(Some(found)) => Some(found.into_iter().map(|(s,_)| s).collect()),
                _ => None,
            }
        }
        let along = dot(n,d);
        // (parallel to the plane and off it by more than the reach: nowhere near the cut)
        if along == 0. { return Some(Vec::new()) }
        let s = (h-dot(n,p))/along;
        let slack = reach/c.speed().max(part::NOUGHT);
        if !(s >= t[0]-slack && s <= t[1]+slack) { return Some(Vec::new()) }
        let s = s.clamp(t[0],t[1]);
        let x = c.point(s);
        let v = cut.blend.inverse(x)[1];
        let vs = part::ROUNDED*(1.+v.abs());
        let on = v >= span[0]-vs && v <= span[1]+vs && distance(cut.point(v.clamp(span[0],span[1])),x) <= reach;
        return Some(if on { vec![s] } else { Vec::new() })
    }
    super::query::screwed_crossings(c,t,g,span,tol,reach).map(|found| found.into_iter().map(|(s,_)| s).collect())
}

/// The sine at least an edge crosses a known meeting's curve at, for `on_known` to read the
/// crossing as settled by its polish and search no more beside it: a curve crossed that steeply is
/// crossed once within the few chords `meeting::near` reads near it (a tenth: two crossings within
/// three of 512 chords would turn it through more than the chords are sampled to bend).
const STEEP: f64 = 0.1;

/// Where the edge `c` over `t`, lying in a surface, is crossed there by a meeting `g` of one of its own
/// faces with that surface, in closed form: each place on the edge. None where the meeting is the edge's
/// own, within reach of it all along, which crosses it where rounding would have it.
fn across_meeting(c: &Curve,t: [f64;2],g: &Curve,tol: Tol) -> Vec<(V,f64)> {
    let reach = tol.on_curve();
    if c.places(t,2).all(|s| g.passes(c.point(s),reach)) { return Vec::new() }
    let domain = super::geom::curve_domain(g).unwrap_or([f64::NEG_INFINITY,f64::INFINITY]);
    super::query::curve_curve(c,t,g,domain,reach).unwrap_or_default().into_iter().map(|(s,_)| (c.point(s),s)).collect()
}

/// Where the edge `c` over `t`, in one of two surfaces a hair apart, crosses a branch `g` of their meeting
/// at no small angle: each place on the edge (#1973).
fn across_branch(c: &Curve,t: [f64;2],g: &Curve,tol: Tol) -> Vec<f64> {
    let Some(domain) = super::geom::curve_domain(g) else { return Vec::new() };
    super::query::enclosed_within(c,t,g,domain,tol).unwrap_or_default().into_iter().filter(|&(x,q)| {
        let (a,b) = (c.tangent(x),g.tangent(g.inverse(q)));
        norm(crate::util::space::cross(a,b)) >= super::ssi::SHALLOW*norm(a)*norm(b)
    }).map(|(x,_)| x).collect()
}

/// **Where an edge meets a surface it is known to meet on** (#990, `crossings`): along it where
/// it lies within `ON_CURVE` tolerances of one of `curves` all its stretch `t`; else at each of its
/// crossings with them, and where it passes through a point of `touches` — a touch where the
/// surface's signed distance keeps its sign a step either side along the edge. Where both are lines
/// or circles their crossings are read in closed form (`query::curve_curve`), a tangency among them
/// (#962's 7: a rim in a plane, touching the line a wall touches that plane along), and a meeting's
/// line runs on without end; where every crossing is, that is the reading, whatever a search for a
/// double root among them would settle at this tolerance. Any other crossing is read by
/// `cut_crossings` where the meeting's curve is a plane's cut of a screwed sheet, else only sampled
/// (`meeting::crossings`), and there the `search` for where the edge meets the surface is read
/// first — a crossing of two curves all but tangent (a rim crossing a path near a fold of its
/// contact) it settles where the sampled polish misses it — each of its roots taken onto the
/// crossing nearest it (`onto`); the crossings are the reading alone where it is refused. It reads
/// the edge only near a sampled curve or a touch given (`meeting::near`), and not where the edge
/// crosses the curve at a sine of `STEEP` or more (#1077).
///
/// **An end on the meeting is read there by construction** (#942, the ring's ends kept): where an
/// end of the edge lies on one of `curves` — the edge leaving a point the meeting passes through —
/// and the edge runs on from it within `ON_CURVE` tolerances of the surface, that run is the touch
/// `at_its_ends` reads at the end, and the search reads only the rest of the edge, past where it
/// stands off the surface by more. (A ring's kept leaf's rim, an edge of the end pose's wedge,
/// stood within 1e-7 of the end piece it leaves at its corner over a run the search read boxes
/// along for five seconds before refusing: the meeting given passes through that corner.)
fn on_known(c: &Curve,t: [f64;2],speed: f64,curves: &[Curve],touches: &[V],given: bool,surface: &Surface,tol: Tol,
    samplings: &super::meeting::Samplings,search: impl Fn([f64;2]) -> Meets) -> Meets {
    let reach = tol.on_curve();
    let domain = |g: &Curve| super::geom::curve_domain(g)
        .unwrap_or(if matches!(g,Curve::Line {..}) { [f64::NEG_INFINITY,f64::INFINITY] } else { [0.,1.] });
    let lies_along = |g: &Curve| {
        let [g0,g1] = domain(g);
        // (a line, a circle or an ellipse is where quadrics meet; any other, read as closely)
        if !c.places(t,2).all(|s| { let p = c.point(s); g.inverse_within(p,reach).is_some_and(|u| distance(g.point(u.clamp(g0,g1)),p) <= reach) }) { return false }
        // (and the meeting between the edge's feet as near the edge: an arc's sixteenths stand on a
        // meeting that waves about it)
        let mut feet = [0.;17];
        for k in 0..=16 {
            let s = g.inverse(c.point(t[0]+(t[1]-t[0])*k as f64/16.));
            feet[k] = match g.period() { Some(period) if k > 0 => around(s,feet[k-1]-0.5*period,period),_ => s.clamp(g0,g1) };
        }
        let span = feet.iter().fold([f64::INFINITY,f64::NEG_INFINITY],|[a,b],&x| [a.min(x),b.max(x)]);
        marks_near(g,span,c,t,reach)
    };
    if curves.iter().any(lies_along) { return Meets::Along }
    // (a touch where the run is longer than the step a crossing's touch is read across, below)
    let step = 64.*reach/speed.max(part::NOUGHT);
    // the stretches of the edge a meeting runs along, read by construction: each of `curves` lying
    // along the edge all its length gives the stretch between its ends' feet, those ends its roots
    let mut runs: Vec<[f64;2]> = Vec::new();
    let mut crossed: Vec<&Curve> = Vec::new();
    // (a run no longer than a touch could stand within `reach` of the surface over is no run: a
    // curve bent as the edge is, touching a surface, stands within `reach` of it over about
    // `√(L reach)`, the edge `L` long — a meeting fitted round a touch lies along the edge there)
    let touch = 64.*(speed*(t[1]-t[0]).abs()*reach).sqrt();
    for g in curves {
        match run_along(c,t,speed,g,domain(g),reach,touch) {
            Some(r) => runs.extend(r),
            None => crossed.push(g),
        }
    }
    runs.sort_by(|x,y| x[0].total_cmp(&y[0]));
    let mut merged: Vec<[f64;2]> = Vec::with_capacity(runs.len());
    for r in runs {
        match merged.last_mut() {
            Some(last) if r[0] <= last[1] => last[1] = last[1].max(r[1]),
            _ => merged.push(r),
        }
    }
    let runs = merged;
    let run_ends: Vec<(f64,bool)> = runs.iter().flat_map(|&[a,b]| { let long = b-a > step; [(a,long),(b,long)] }).collect();
    // each crossing's parameter: those in closed form, then — after the search — those sampled
    let (mut found,mut sampled): (Vec<f64>,Vec<&Curve>) = (Vec::new(),Vec::new());
    for g in crossed {
        match super::query::curve_curve(c,t,g,domain(g),reach) {
            Some(at) => found.extend(at.into_iter().map(|(s,_)| s)),
            None => sampled.push(g),
        }
    }
    let closed = found.clone();
    // each end the meeting passes through — the edge's own, or a run's — and how far from it the
    // edge hugs the surface: the first of 64 places on from the end standing off it by more than
    // `reach`, halved back to where it stands off by `reach` (the first of them neared by doubling: a
    // helix of so many turns stands on its axis's plane at every one)
    let on_meeting = |x: V| curves.iter().any(|g| { let [g0,g1] = domain(g); g.inverse_within(x,reach).is_some_and(|u| distance(g.point(u.clamp(g0,g1)),x) <= reach) });
    let off = |s: f64| surface.implicit(c.point(s)).abs() > reach;
    let hugged = |end: f64,other: f64| -> Option<f64> {
        if !on_meeting(c.point(end)) { return None }
        let mut near = 0.;
        let far = (1..=12).rev().map(|k| 1./(64u32 << k) as f64).chain((1..=64).map(|k| k as f64/64.))
            .find(|&x| { let far = off(end+(other-end)*x); if !far { near = x } far })?;
        let (near,far) = (end+(other-end)*near,end+(other-end)*far);
        Some(crate::util::roots::bisect(near,far,|n,f| 0.5*(n+f),|n,f| { let m = 0.5*(n+f); m != n && m != f },|m| !off(m)).1)
    };
    // what the runs leave of the edge, each piece read from where it stops hugging the surface at
    // either end; an end of the edge's own it hugs from read there
    let (mut ends_read,mut rests): (Vec<(f64,bool)>,Vec<[f64;2]>) = (Vec::new(),Vec::new());
    let mut leave = |a: f64,b: f64| {
        let hugs = [hugged(a,b),hugged(b,a)];
        for (e,h) in [a,b].into_iter().zip(hugs) {
            let Some(h) = h.filter(|&h| h != e && (e == t[0] || e == t[1])) else { continue };
            ends_read.push((e,(h-e).abs() > step));
        }
        // (hugging the surface from an end on the meeting the whole way: read at that end alone)
        let rest = [hugs[0].unwrap_or(a),hugs[1].unwrap_or(b)];
        if rest[0] < rest[1] { rests.push(rest) }
    };
    let mut from = t[0];
    for &[a,b] in &runs {
        if a > from { leave(from,a) }
        from = b;
    }
    if from < t[1] || runs.is_empty() { leave(from,t[1]) }
    // (a line no closed form reads against `c` is no stretch `crossings` can sample: its
    // stretch the edge's shadow on it, and as much again either side)
    let span = |g: &Curve| if matches!(g,Curve::Line {..}) {
        let along: Vec<f64> = (0..=32).map(|k| g.inverse(c.point(t[0]+(t[1]-t[0])*k as f64/32.))).collect();
        let (lo,hi) = (along.iter().copied().fold(f64::INFINITY,f64::min),along.iter().copied().fold(f64::NEG_INFINITY,f64::max));
        let pad = 1.+(hi-lo);
        [lo-pad,hi+pad]
    } else { domain(g) };
    // each sampled crossing, and how steeply the edge crosses the curve there
    let mut steep: Vec<f64> = Vec::new();
    let mut near: Vec<[f64;2]> = Vec::new();
    // (the edge sampled once for them all, and each curve once for every edge read against it, but a
    // line, whose stretch is the edge's own shadow on it)
    let own = std::cell::OnceCell::new();
    let edge = || own.get_or_init(|| super::meeting::Chorded::new(c,t));
    for &g in &sampled {
        let span = span(g);
        let (kept,alone);
        let of_g = if matches!(g,Curve::Line {..}) { alone = super::meeting::Chorded::new(g,span); &alone }
            else { kept = samplings.of(g,span); kept.get().expect("sampled as it was handed over") };
        let (at,windows): (Vec<(f64,Option<f64>)>,Vec<[f64;2]>) = match cut_crossings(c,t,g,span,tol) {
            Some(at) => (at.into_iter().map(|s| (s,None)).collect(),super::meeting::near(edge(),of_g,reach)),
            None => {
                let (at,windows) = super::meeting::crossings_near(c,edge(),g,of_g,reach);
                (at.into_iter().map(|(s,u,_)| (s,Some(u))).collect(),windows)
            }
        };
        // the edge meets the surface only on the meeting, so only where it comes near a curve of
        // it: the search reads it there alone, and not where it crosses the curve steeply — a
        // crossing polished there, no other beside it (#1077: every edge of the tapered thread's
        // whole turn searched over every family sheet it crossed, 380 core-seconds)
        let crossed: Vec<f64> = at.iter().filter(|_| given).filter(|&&(s,u)| match u {
            Some(u) => {
                let (dc,dg) = (c.tangent(s),g.tangent(u));
                norm(crate::util::space::cross(dc,dg)) >= STEEP*norm(dc)*norm(dg)
            }
            None => true,
        }).map(|&(s,_)| s).collect();
        for w in windows {
            if !crossed.iter().any(|&s| w[0] <= s && s <= w[1]) { near.push(w) }
        }
        steep.extend(crossed);
        found.extend(at.into_iter().map(|(s,_)| s));
    }
    // and where it passes a touch given
    if !sampled.is_empty() {
        for &p in touches {
            let s = c.inverse(p);
            let s = match c.period() { Some(period) => super::geom::around(s,t[0],period),None => s };
            near.push([s-step,s+step]);
        }
    }
    near.sort_by(|x,y| x[0].total_cmp(&y[0]));
    near.dedup_by(|b,a| if b[0] <= a[1] { a[1] = a[1].max(b[1]); true } else { false });
    let rests: Vec<[f64;2]> = rests.iter().flat_map(|r| near.iter()
        .map(move |w| [r[0].max(w[0]),r[1].min(w[1])]).filter(|x| x[0] < x[1])).collect();
    // (a search finding nothing is the whole reading only where it read every crossing's place)
    let whole = steep.is_empty() && closed.is_empty();
    let searched = if sampled.is_empty() || rests.is_empty() { None } else { 'read: {
        let mut all = Vec::new();
        for rest in rests {
            // (a given meeting is the whole of it: read along the edge near its curves, not searched)
            let read = if given { Meets::At(signed_roots(c,rest,surface,&sampled,reach)) } else { search(rest) };
            match read {
                Meets::Refused(_) => break 'read None,
                Meets::At(roots) => all.extend(roots),
                meets => return meets,
            }
        }
        if whole && all.is_empty() && run_ends.is_empty() && ends_read.is_empty() { return Meets::At(all) }
        Some(all)
    } };
    let searched = searched.map(|mut r| { r.extend(run_ends.iter().chain(&ends_read).copied()); r });
    let mut roots: Vec<(f64,bool)> = Vec::new();
    // (each root's point, and whether a crossing was read already: the two points within `reach`
    // of one another, #942 F6)
    let mut at: Vec<V> = Vec::new();
    let read = |at: &[V],x: V| at.iter().any(|&q| distance(q,x) <= reach);
    for &(s,touch) in &run_ends {
        if read(&at,c.point(s)) { continue }
        roots.push((s,touch));
        at.push(c.point(s));
    }
    for s in found {
        let x = c.point(s);
        if read(&at,x) { continue }
        let touch = s-step > t[0] && s+step < t[1] && {
            let (a,b) = (surface.implicit(c.point(s-step)),surface.implicit(c.point(s+step)));
            (a < 0.) == (b < 0.)
        };
        roots.push((s,touch));
        at.push(x);
    }
    // (and where it passes through a point the two are given to touch at, #942 F3: a touch)
    for &p in touches {
        let s = c.inverse(p);
        let s = match c.period() { Some(period) => super::geom::around(s,t[0],period),None => s };
        let slack = reach/speed.max(part::NOUGHT);
        if s < t[0]-slack || s > t[1]+slack || distance(c.point(s),p) > reach { continue }
        if read(&at,c.point(s)) { continue }
        let s = s.clamp(t[0],t[1]);
        roots.push((s,true));
        at.push(c.point(s));
    }
    roots.sort_by(|x,y| x.0.total_cmp(&y.0));
    Meets::At(match searched {
        Some(found) => { let speed = speed.max(part::NOUGHT); with_crossings(onto(found,&roots,speed,tol),&roots,speed,tol) }
        None => roots,
    })
}

/// How many places a stretch of an edge near a given meeting's curve is read at (`signed_roots`):
/// the stretch is a few of the 512 chords `meeting::near` samples the curve in, so a thirty-second
/// of it is far finer than the curve bends over.
const SIGNED_READS: usize = 32;

/// **Where an edge meets a surface along a stretch near a given meeting's curve** (#880 N4,
/// `on_known`): the surface's implicit read at `SIGNED_READS` places along the stretch, each change
/// of its sign a crossing, halved to the edge's own rounding; and each least of its size between
/// two places of one sign a touch, where the edge's point there, its size closed in on by golden
/// section, stands within `reach` of one of the meeting's `curves`. A given meeting is the whole of
/// it (its curves lie on both surfaces, by construction), so the edge meets the surface only near
/// them, and nothing past these stretches is read: the search for where a swept sheet's rail meets
/// a family sheet, near where it crosses a cut at a shallow angle, read boxes along the stretch on
/// the family's exact sheet, up to five seconds an edge, 150 core-seconds of the tapered thread's
/// whole turn.
fn signed_roots(c: &Curve,[a,b]: [f64;2],surface: &Surface,curves: &[&Curve],reach: f64) -> Vec<(f64,bool)> {
    let at = |s: f64| surface.implicit(c.point(s));
    let place = |k: usize| a+(b-a)*k as f64/SIGNED_READS as f64;
    let reads: Vec<(f64,f64)> = (0..=SIGNED_READS).map(|k| { let s = place(k); (s,at(s)) }).collect();
    let mut roots: Vec<(f64,bool)> = Vec::new();
    let settled = |x: f64,y: f64| { let m = 0.5*(x+y); m == x || m == y };
    for w in reads.windows(2) {
        let ((s0,f0),(s1,f1)) = (w[0],w[1]);
        if f0 == 0. { roots.push((s0,false)); continue }
        if (f0 < 0.) == (f1 < 0.) || f1 == 0. { continue }
        let (mut lo,mut hi,low) = (s0,s1,f0 < 0.);
        while !settled(lo,hi) {
            let m = 0.5*(lo+hi);
            if (at(m) < 0.) == low { lo = m } else { hi = m }
        }
        roots.push((0.5*(lo+hi),false));
    }
    if reads[SIGNED_READS].1 == 0. { roots.push((b,false)) }
    // (a touch: a least of the size between two places of one sign, nearer the meeting than `reach`)
    let near = |s: f64| { let p = c.point(s); curves.iter().any(|g| g.passes(p,reach)) };
    for k in 1..SIGNED_READS {
        let ((_,fl),(_,fm),(_,fr)) = (reads[k-1],reads[k],reads[k+1]);
        if (fl < 0.) != (fm < 0.) || (fm < 0.) != (fr < 0.) || fm.abs() > fl.abs() || fm.abs() > fr.abs() { continue }
        let (mut lo,mut hi) = (reads[k-1].0,reads[k+1].0);
        const GOLD: f64 = 0.381_966_011_250_105_1;
        for _ in 0..60 {
            if settled(lo,hi) { break }
            let (x,y) = (lo+GOLD*(hi-lo),hi-GOLD*(hi-lo));
            if at(x).abs() <= at(y).abs() { hi = y } else { lo = x }
        }
        let s = 0.5*(lo+hi);
        if near(s) && !roots.iter().any(|&(r,_)| (r-s).abs() <= (b-a)/SIGNED_READS as f64) { roots.push((s,true)) }
    }
    roots.sort_by(|x,y| x.0.total_cmp(&y.0));
    roots
}

/// **The search's roots, and every crossing of a known meeting it left** (`on_known`): a crossing
/// `exact` read off the meeting — the edge passing within `ON_CURVE` tolerances of a curve lying on
/// both surfaces, inside both stretches — is a point of the edge on the surface whatever the
/// search read, and is kept where no root of `roots` stands within `onto`'s reach of it along the
/// edge. A touch is a double root, which no search proves by a change of sign (#880, brep-bench's
/// `swept/box-screwed-inside-a-tilted-rod`: the seam of the cylinder the box's inner face's contact
/// line screws, crossed by the helix the screwed sheet of that face's level edge touches it along,
/// a turn apart three times — the search read one, the other two were left, the helix laid across
/// the seam with no vertex there, and the face's pieces either side of the seam spliced into one
/// whose second loop turned the wrong way).
fn with_crossings(mut roots: Vec<(f64,bool)>,exact: &[(f64,bool)],speed: f64,tol: Tol) -> Vec<(f64,bool)> {
    let read = roots.len();
    for &(x,touch) in exact {
        if roots[..read].iter().any(|&(s,_)| (s-x).abs()*speed <= onto_reach(touch,tol)) { continue }
        roots.push((x,touch));
    }
    roots.sort_by(|x,y| x.0.total_cmp(&y.0));
    roots
}

/// Whether every mark of `a` over `span` (`Curve::marks`) is within `reach` of `b` over `over` — of a closed
/// `b`, wherever about its period: what says a curve on another at even steps lies along it between them.
fn marks_near(a: &Curve,span: [f64;2],b: &Curve,over: [f64;2],reach: f64) -> bool {
    a.marks(span).into_iter().all(|(_,p)| {
        let s = b.inverse(p);
        let s = if b.period().is_some() { s } else { s.clamp(over[0].min(over[1]),over[0].max(over[1])) };
        distance(b.point(s),p) <= reach
    })
}

/// **The stretches of the edge `c` over `t` a meeting `g` over `domain` runs along** (`on_known`):
/// where `g` lies along the edge all its length — its ends, fifteen points between and its marks
/// (`Curve::marks`: a wave crossing the edge at every sixteenth does not run along it) each within
/// `reach` of the edge, their feet running one way along it, and the edge's marks between those feet
/// as near `g` — the stretch between its ends' feet,
/// within `t` (a closed edge's, about its period: one stretch past its seam is two). `None` where it
/// does not, or its stretch is no longer than `least` (a touch's span, `on_known`: a meeting there
/// is a crossing).
fn run_along(c: &Curve,t: [f64;2],speed: f64,g: &Curve,[g0,g1]: [f64;2],reach: f64,least: f64) -> Option<Vec<[f64;2]>> {
    if !(g0.is_finite() && g1.is_finite() && t[0].is_finite() && t[1].is_finite()) { return None }
    let period = c.period();
    // (its ends first: a meeting crossing the edge leaves it at one of them)
    let near = |x: f64| { let p = g.point(x); c.passes(p,reach) };
    if !(near(g0) && near(g1)) { return None }
    let mut feet: Vec<f64> = Vec::with_capacity(17);
    for k in 0..=16 {
        let p = g.point(g0+(g1-g0)*k as f64/16.);
        let mut s = c.inverse_within(p,reach)?;
        // (each foot the one nearest the last, about a closed edge's period)
        if let (Some(period),Some(&last)) = (period,feet.last()) { s = around(s,last-0.5*period,period) }
        feet.push(s);
    }
    let rising = feet[16] > feet[0];
    if !feet.windows(2).all(|w| if rising { w[1] >= w[0] } else { w[1] <= w[0] }) { return None }
    let (lo,width) = (feet[0].min(feet[16]),(feet[16]-feet[0]).abs());
    if !(width*speed > least) { return None }
    if !marks_near(g,[g0.min(g1),g0.max(g1)],c,t,reach) || !marks_near(c,[lo,lo+width],g,[g0,g1],reach) { return None }
    // (about a period, the stretch laid from the edge's start, and a turn back where it runs past
    // the edge's end round onto its start)
    let (lo,shifts): (f64,&[f64]) = match period { Some(p) => (around(lo,t[0],p),&[-p,0.]),None => (lo,&[0.]) };
    let runs: Vec<[f64;2]> = shifts.iter().filter_map(|&k| {
        let r = [(lo+k).max(t[0]),(lo+k+width).min(t[1])];
        (r[1] > r[0]).then_some(r)
    }).collect();
    (!runs.is_empty()).then_some(runs)
}

/// **A search's roots taken onto the crossings `exact` read off a known meeting** (`on_known`):
/// each onto the nearest within `1e3` tolerances along the edge — a touch, placed only to the
/// square root of the tolerance, within `1e4` — keeping whether it touches; else as found. (Two
/// sheets of a sweep crossing along a path at a degree: an edge crossing one where it crosses the
/// other is read by the search that tolerance over the sine off the path, which a given meeting
/// takes no vertex from — the drum's end rim's two fans, screwed through whole turns, sharing the
/// path of the rim's points a turn's tenth apart.) `speed` is the edge's (`Curve::speed`).
fn onto(roots: Vec<(f64,bool)>,exact: &[(f64,bool)],speed: f64,tol: Tol) -> Vec<(f64,bool)> {
    roots.into_iter().map(|(s,touch)| {
        let within = onto_reach(touch,tol);
        exact.iter().map(|&(x,_)| x).filter(|x| (x-s).abs()*speed <= within)
            .min_by(|x,y| (x-s).abs().total_cmp(&(y-s).abs())).map_or((s,touch),|x| (x,touch))
    }).collect()
}

/// The foot of `p` on surface `s`, where it is one: `p` off it along the surface's normal and no
/// farther than the tolerance across it. A point past a patch's rim has none, its inverse held to
/// the rim beside it.
fn foot_under(s: &Surface,p: V,tol: Tol) -> Option<V> {
    use crate::util::space::{dot,normalised,sub};
    let foot = s.point(s.inverse(p));
    let (off,n) = (sub(p,foot),normalised(s.gradient(foot))?);
    (norm(sub(off,scale(n,dot(off,n)))) <= tol.length()).then_some(foot)
}

/// How far along an edge a root is read as a known meeting's crossing (`onto`, `with_crossings`):
/// `1e3` tolerances, a touch — placed only to the square root of the tolerance — `1e4`.
fn onto_reach(touch: bool,tol: Tol) -> f64 { if touch { tol.landed() } else { tol.near() } }

/// `p`'s foot on curve `c` over `span`: the parameter read for it (a closed curve's moved into the
/// span's period), that clamped to the span, and the distance of the point there from `p`.
fn foot(c: &Curve,span: [f64;2],p: V) -> (f64,f64,f64) {
    let mut t = c.inverse(p);
    if let Some(period) = c.period() { t = around(t,span[0],period); }
    let s = t.clamp(span[0],span[1]);
    (t,s,distance(c.point(s),p))
}

/// Where a branch crosses a curve `c` the two surfaces touch along (`arriving`), sought from a point
/// `gap` off it: its span, the point's foot `s0` on it and the crossing, parameters of it; the
/// nearer feature of the two at the point, and the curve's speed at the foot.
#[derive(Clone,Copy)]
struct Crossing<'a> { c: &'a Curve,span: [f64;2],s0: f64,gap: f64,feature: f64,speed: f64,crossing: f64 }

/// A point of `c` at `s`, `sa`'s normal there and the way across the curve in its tangent plane.
fn across_touch(sa: &Surface,c: &Curve,s: f64) -> Option<(V,V,V)> {
    use crate::util::space::{cross,normalised};
    let q = c.point(s);
    let n = normalised(sa.gradient(q))?;
    Some((q,n,normalised(cross(n,c.tangent(s)))?))
}

/// **The crossing `arriving` follows a branch down to**, nearest `p`'s foot on the stretch nearest
/// it: a root along that alone, whichever way the branch is then followed from `p`, so sought once
/// for both (#948). `None` where the stretch has none, or stands within the tolerance or beyond the
/// surfaces' features.
fn crossing_near<'a>(surfaces: [&Surface;2],stretches: &[(&'a Curve,[f64;2])],tol: Tol,p: V) -> Option<Crossing<'a>> {
    use crate::util::space::{dot,normalised};
    let (sa,sb) = (surfaces[0],surfaces[1]);
    let (c,span,s0,gap) = stretches.iter().map(|&(c,span)| { let (_,s,gap) = foot(c,span,p); (c,span,s,gap) })
        .min_by(|x,y| x.3.total_cmp(&y.3))?;
    let feature = sa.feature_at(p).min(sb.feature_at(p)).min(part::FEATURE_MOST);
    if !(gap > tol.length()) || !(gap <= feature) { return None }
    crate::util::context::count(crate::util::context::Count::Crossings,1);
    let parting = |s: f64| -> Option<f64> {
        let (q,n,w) = across_touch(sa,c,s)?;
        let m = normalised(sb.gradient(q))?;
        let agree = if dot(n,m) < 0. { -1. } else { 1. };
        Some(sa.bend(q,w,n)?-agree*sb.bend(q,w,m)?)
    };
    let speed = norm(c.tangent(s0)).max(part::NOUGHT);
    let mut reach = gap/speed;
    let crossing = loop {
        if let Some(x) = root_near(&parting,s0,reach,span,tol.length()/speed) { break x }
        if s0-reach <= span[0] && s0+reach >= span[1] { return None }
        reach *= 2.;
    };
    Some(Crossing {c,span,s0,gap,feature,speed,crossing})
}

/// **A branch crossing a curve the two surfaces touch along, followed to where it crosses it**
/// (#1183). A distance `d` across such a curve one surface stands `d² (c(s) + O(d))` from the other,
/// `c(s)` half the difference of their normal curvatures across it, so their meeting's other branch
/// crosses it exactly where `c` is nought: a root along the curve alone, read from the surfaces'
/// curvatures (`Surface::bend`) as well as they are known, where the point itself is degenerate to
/// the third order and nothing read about it settles. Two cones tangent along a generator cross
/// again in a conic through that line, and the march down it was refused at a degree, a third of a
/// radius off the line, or ended at a touch read 5e-5 beside it.
///
/// From `p`, heading along `t`, the branch is followed down `d` as `landing` follows it, no
/// farther at a time than an eighth of `p`'s gap nor than half what is left, to where rounding,
/// `ε / d²`, would place it worse than the chord to the crossing does (`d⁴ = ε`); its points, then
/// the crossing. `None` where there is no such crossing ahead, or the branch does not run to it.
fn arriving(surfaces: [&Surface;2],x: Crossing,tol: Tol,p: V,t: V) -> Option<Vec<V>> {
    use crate::util::space::{add,dot,sub};
    let (sa,sb) = (surfaces[0],surfaces[1]);
    let Crossing {c,span,s0,gap,feature,speed,crossing} = x;
    let across = |s: f64| across_touch(sa,c,s);
    let junction = c.point(crossing);
    if !(dot(sub(junction,p),t) > 0.) { return None }
    let side = { let (q,_,w) = across(s0)?; if dot(sub(p,q),w) < 0. { -1. } else { 1. } };
    let at = |s: f64,d: f64| -> Option<V> { let (q,_,w) = across(s)?; Some(sa.point(sa.inverse(add(q,scale(w,side*d))))) };
    let least = (f64::EPSILON.sqrt().sqrt()*feature).max(tol.length());
    let mut out = Vec::new();
    // (`s` at the last two levels, and the way it runs with `d` between them)
    let (mut s,mut d,mut rate) = (s0,gap,(s0-crossing)/gap);
    while 0.5*d > least {
        let dn = (0.5*d).max(d-gap/8.);
        let f = |x: f64| at(x,dn).map(|q| sb.implicit(q));
        let guess = s-rate*(d-dn);
        let mut reach = 0.25*(d-dn)/speed;
        let x = loop {
            if let Some(x) = root_near(&f,guess,reach,span,tol.length()/speed) { break x }
            if reach*speed > 2.*(d-dn)+(s-guess).abs()*speed { return None }
            reach *= 2.;
        };
        out.push(at(x,dn)?);
        rate = (s-x)/(d-dn);
        (s,d) = (x,dn);
    }
    // (the branch runs on to that crossing, and not past it to another)
    if !((s-rate*d-crossing).abs()*speed <= d) { return None }
    if super::debug() { eprintln!("brep:   from {p:?}, {gap:.2e} off a touch, a branch crosses it at {junction:?}") }
    out.push(junction);
    Some(out)
}

/// **Where a branch stopped beside a touch along an edge joins it** (#880 Q1b): along the edge the
/// two surfaces touch, one's distance from the other a distance `d` across it is `d²(c(s) + O(d))`
/// — `c` half their normal curvatures' difference across the edge at `s` — so a branch crossing the
/// two leaves the touch where `c` changes sign. Followed down from `p` (within `spread` of the edge
/// nearest it, the touch's): at gaps halved from `p`'s down to the tolerance, the branch's foot `s`
/// the root of that distance along the line of points `d` from the edge on `p`'s side, in `a`,
/// nearest the last; each a point of the meeting. The junction is where the last two run on to the
/// edge, a point of it, so of both surfaces. `None` where no edge is near, or a level has no root
/// within `spread` of the last.
fn landing(surfaces: [&Surface;2],stretches: &[(&Curve,[f64;2])],spread: f64,tol: Tol,p: V) -> Option<Vec<V>> {
    use crate::util::space::{add,cross,dot,normalised,sub};
    let (sa,sb) = (surfaces[0],surfaces[1]);
    let project = |x: V| sa.point(sa.inverse(x));
    // the nearest edge they touch along, and `p`'s foot on it
    let (c,span,s0,gap) = stretches.iter().map(|&(c,span)| { let (_,s,gap) = foot(c,span,p); (c,span,s,gap) })
        .min_by(|x,y| x.3.total_cmp(&y.3))?;
    if !(gap <= spread) || !(gap > tol.length()) { return None }
    // across the edge in `a`, toward `p`'s side
    let side = {
        let q = c.point(s0);
        let w = cross(normalised(sa.gradient(q))?,c.tangent(s0));
        if dot(sub(p,q),w) < 0. { -1. } else { 1. }
    };
    let at = |s: f64,d: f64| -> Option<V> {
        let q = c.point(s);
        let w = normalised(cross(normalised(sa.gradient(q))?,c.tangent(s)))?;
        Some(project(add(q,scale(w,side*d))))
    };
    let speed = norm(c.tangent(s0)).max(part::NOUGHT);
    let mut out = Vec::new();
    let (mut s,mut d,mut last) = (s0,gap,s0);
    while d > tol.length() {
        let (was,dn) = (s,0.5*d);
        let f = |x: f64| at(x,dn).map(|q| sb.implicit(q));
        // the root nearest the last, sought out in windows doubling from the step down
        let mut reach = 4.*(d-dn)/speed;
        let root = loop {
            let found = root_near(&f,s,reach,span,tol.length()/speed);
            if found.is_some() { break found }
            if reach*speed > spread { break None }
            reach *= 2.;
        };
        let x = root?;
        out.push(at(x,dn)?);
        (last,s,d) = (was,x,dn);
    }
    // the last two levels run on to the edge: `d` halved each, `s` about linear in `d`
    let junction = c.point((s+(s-last)).clamp(span[0],span[1]));
    if super::debug() { eprintln!("brep:   landing from {p:?} ({gap:.2e} off the touch) joins it at {junction:?}") }
    out.push(junction);
    Some(out)
}


/// **A touch on an edge both surfaces hold is on that edge** (#1154 item 6): where two surfaces
/// crossing along a curve both hold (an edge one operand has lying in the other's face) turn
/// tangent at a point of it, their meeting's second branch crosses that curve there, and a touch
/// read on either surface settles its height but not its place along the way the two curve alike —
/// a strip the normals of a face sweep from its edge, standing on a wall that edge bounds, tangent
/// where the wall's plan turns, was placed `1.4e-5` up the strip's ruling, off the edge, which then
/// no vertex cut. So a touch at `p` whose branches (`ssi::touch`) run one along such an edge,
/// standing within `spread` of it, is the root along it, nearest `p`'s foot, of the sine the two
/// meet at about it, sought in windows doubling from `spread`: a crossing along the edge, read in
/// one parameter. An edge the two touch all along has no such touch (`touch` reads none there).
fn touch_on_edge(surfaces: [&Surface;2],stretches: &[(&Curve,[f64;2])],spread: f64,tol: Tol,t: &super::ssi::Touch) -> Option<V> {
    use crate::util::space::{cross,dot,normalised};
    let (sa,sb) = (surfaces[0],surfaces[1]);
    let p = t.at;
    stretches.iter().filter_map(|&(c,span)| {
        let mut s0 = c.inverse(p);
        if let Some(period) = c.period() { s0 = around(s0,span[0],period); }
        let s0 = s0.clamp(span[0],span[1]);
        if !(distance(c.point(s0),p) <= spread) { return None }
        let way = normalised(c.tangent(s0))?;
        // (**an edge the touch stands on is one of its branches** (#1933), both surfaces holding it,
        // whatever the touch's own differences read: at the corner a wall's patch ends at, they are
        // taken past its end, and its branches read 40° off the edge)
        if distance(c.point(s0),p) > tol.on_curve() && !t.branches.iter().any(|&d| dot(d,way).abs() > ALONG_BRANCH) { return None }
        // the sine the two meet at, about the edge's way
        let sine = |x: f64| -> Option<f64> {
            let q = c.point(x);
            Some(dot(cross(normalised(sa.gradient(q))?,normalised(sb.gradient(q))?),normalised(c.tangent(x))?))
        };
        let speed = norm(c.tangent(s0)).max(part::NOUGHT);
        let past = tol.length()/speed;
        // **and it changes sign there by more than rounding** (#1933): along a stretch the two touch
        // along, the sine is rounding alone and changes sign anywhere (a ball rolled on to a rib's
        // round off its side, which it touches all along their edge up to there)
        let crosses = |x: f64| matches!((sine(x-past),sine(x+past)),(Some(a),Some(b)) if a*b < 0. && a.abs().min(b.abs()) > TURNED);
        let mut reach = spread/speed;
        for _ in 0..TOUCH_WINDOWS {
            if let Some(x) = root_near(&sine,s0,reach,span,past).filter(|&x| crosses(x)) { return Some(c.point(x)) }
            reach *= 2.;
        }
        None
    }).filter(|&q| distance(q,p) <= spread).min_by(|x,y| distance(*x,p).total_cmp(&distance(*y,p)))
}

/// How many parts the stretch between two crossings of an edge is read at for how far the edge leaves
/// the surface there (`Arrangement::leaves`): it rises and falls once between them.
const BETWEEN: usize = 16;

/// The root of `f` nearest `s` within `reach` of it and inside `span`: each change of sign
/// between sixteen evenly spaced samples bracketed (`landing`, `touch_on_edge`).
///
/// **A root at the span's own end is one of it** (#1933): an edge ends where the two surfaces
/// touch wherever a face's seam runs there (a boss leaning square to the edge it crosses, its
/// seam up its side), and there `f` comes to nothing without changing its sign. So it is read past
/// each end by `past`, the tolerance along the edge, and a root found there is the end.
fn root_near(f: &impl Fn(f64) -> Option<f64>,s: f64,reach: f64,span: [f64;2],past: f64) -> Option<f64> {
    root_within(f,s,reach,[span[0]-past,span[1]+past]).map(|x| x.clamp(span[0],span[1]))
}

/// `root_near`, a root strictly inside `span`.
fn root_within(f: &impl Fn(f64) -> Option<f64>,s: f64,reach: f64,span: [f64;2]) -> Option<f64> {
    const N: usize = 16;
    let (lo,hi) = ((s-reach).max(span[0]),(s+reach).min(span[1]));
    let xs: [(f64,Option<f64>);N+1] = std::array::from_fn(|k| { let x = lo+(hi-lo)*k as f64/N as f64; (x,f(x)) });
    xs.windows(2).filter_map(|v| match (v[0].1,v[1].1) {
        (Some(a),Some(b)) if (a < 0.) != (b < 0.) => Some(crate::util::roots::bracketed_root(f,v[0].0,a,v[1].0,b,part::BRACKETED*(1.+s.abs()))),
        _ => None,
    }).min_by(|x,y| (x-s).abs().total_cmp(&(y-s).abs()))
}

/// The cosine above which a touch's branch runs along an edge (`touch_on_edge`), about 8°.
const ALONG_BRANCH: f64 = 0.99;

/// The sine two surfaces meet at a tolerance off a crossing of theirs along an edge, at the least
/// (`touch_on_edge`): far over rounding, and far under what any two that bend apart there do.
const TURNED: f64 = 1e-13;

/// How many windows, each twice the last, `touch_on_edge` seeks a root in.
const TOUCH_WINDOWS: usize = 4;

/// A face being split: its halves so far — its boundary's, then each edge laid across it, both
/// ways round — and the edges they use.
struct FaceCut<'s,'a> {
    face: &'s Face,
    fi: usize,
    located: &'s Located<'a>,
    out: &'s [WEdge],
    halves: Vec<Half>,
    on: BTreeSet<u32>,
    /// the parameters each vertex has at the ends of `halves`, in their order: what an end laid
    /// across at a vertex is held to (`internal`), read without walking every half — a plate's face
    /// cut by ten thousand drills has as many halves
    nodes: BTreeMap<u32,Vec<Uv>>,
    /// the arrangement's tolerance: how near a pole an end of an edge laid across is on it
    tol: Tol,
}

impl<'s,'a> FaceCut<'s,'a> {
    fn new(face: &'s Face,fi: usize,located: &'s Located<'a>,out: &'s [WEdge],halves: Vec<Half>,tol: Tol) -> FaceCut<'s,'a> {
        let on = halves.iter().map(|h| h.edge).collect();
        let mut cut = FaceCut {face,fi,located,out,halves:Vec::new(),on,nodes:BTreeMap::new(),tol};
        for h in halves { cut.push(h); }
        cut
    }

    /// `h` laid on the face, its ends' parameters noted at their vertices (`nodes`).
    fn push(&mut self,h: Half) {
        let e = &self.out[h.edge as usize];
        let (v0,v1) = if h.along { (e.v[0],e.v[1]) } else { (e.v[1],e.v[0]) };
        self.nodes.entry(v0).or_default().push(h.from);
        self.nodes.entry(v1).or_default().push(h.to);
        self.halves.push(h);
    }

    /// Where the pole stands in the parameters whose own edge of the face's boundary is at vertex `v`, and the
    /// parameter that edge runs along, which the pole collapses.
    fn pole_edge(&self,v: u32) -> Option<(Uv,usize)> {
        self.halves.iter().find(|h| { let e = &self.out[h.edge as usize]; e.v[0] == v && matches!(e.curve,EdgeCurve::Degenerate) })
            .map(|h| (h.from,usize::from((h.to[0]-h.from[0]).abs() < (h.to[1]-h.from[1]).abs())))
    }

    /// An edge the other solid leaves across the face, unless it is on it already: both ways
    /// round, its parameters walked from its middle out, each step unwrapped from the last. An end
    /// on a pole of the surface (a sphere's, a cone's apex) is given the value of the collapsed
    /// parameter the edge arrives along (`topo::leaving_pole`), which the surface's inverse of the
    /// pole itself leaves undefined: a meridian ends where it runs, not where the inverse reads the
    /// pole (#797), so the pole's own edge can be cut there (`poles_cut`).
    fn internal(&mut self,r: u32) {
        if !self.on.insert(r) { return }
        let (f,out) = (self.face,self.out);
        let w = &out[r as usize];
        let EdgeCurve::Curve(c) = &w.curve else { return };
        let n = 32;
        let mid = (w.t[0]+w.t[1])/2.;
        let start = self.located.uv(self.fi,c.point(mid));
        let (tol,poleless) = (self.tol,poleless(&f.surface));
        // (an end at a vertex the face's boundary already holds takes the parameters it has there, where
        // those and the walk's are one point: at a sheet's corner where its two rates nearly agree the
        // walk's inverse stood 0.017 along the rim from the corner's own, a node apart, and the meeting
        // leaving the corner — a sheet's meeting with the posed tool, from where its contact's burial
        // changes — hung there and parted nothing, #880 Q1b S6; only where it stands apart from every
        // node of its vertex, which `pieces_of_face` would take it for: a node's width off one, it is
        // that node already)
        let held = |v: u32,uv: Uv| -> Uv {
            let nodes: &[Uv] = self.nodes.get(&v).map_or(&[],Vec::as_slice);
            if nodes.is_empty() || nodes.iter().any(|q| (q[0]-uv[0]).abs() < NODE && (q[1]-uv[1]).abs() < NODE) { return uv }
            let p = f.surface.point(uv);
            nodes.iter().copied().filter(|&q| distance(f.surface.point(q),p) <= tol.near())
                .min_by(|a,b| (a[0]-uv[0]).dhypot(a[1]-uv[1]).total_cmp(&(b[0]-uv[0]).dhypot(b[1]-uv[1]))).unwrap_or(uv)
        };
        // (a step that `leaps` is halved, down to a trillionth of the walk: beside a pole the parameter round it turns as fast as the
        // curve's distance from the pole is small, and a circle passing 9e-5 from a ball's pole —
        // a dimple's rim round the cutter's pole, brep-bench's
        // singular/ball-dimpled-a-hair-from-its-cutters-pole — turned half a period in one of 32
        // steps, unwrapped onto the wrong side: walked once round the pole, it read as no turn,
        // both its ends at `2π`, and the cutter's pieces did not close)
        let (periods,domain) = (f.surface.periods(),super::query::domain(&f.surface));
        let walk = |to: f64,v: u32| {
            let (mut uv,mut before) = (start,start);
            let mut at = mid;
            // the `n` steps' ends, the next on top, each halved toward `at` while its step leaps
            let mut ends: Vec<f64> = (1..=n).rev().map(|j| mid+(to-mid)*j as f64/n as f64).collect();
            while let Some(&t) = ends.last() {
                let next = unwrap(f.surface.inverse_near(c.point(t),uv),uv,periods);
                // (and no further than two parameters with none between: an edge of a few tolerances
                // that ends at a pole leapt there however short the step, and was halved without end, #1956)
                let half = 0.5*(at+t);
                if leaps(periods,uv,next) && (t-at).abs() > part::ROUNDED*(to-mid).abs() && half != at && half != t {
                    ends.push(half);
                    continue
                }
                ends.pop();
                before = uv;
                uv = next;
                at = t;
            }
            // **an end on a closed net's seam is on the side the walk came from** (#1154 item 6): a
            // sheet closed on itself whose parameters run on no period (a periodic wall's offset,
            // written over its net) inverts a point of its seam to either side of its domain, and
            // the walk's last step leapt across it, the edge drawn the long way round the face
            if let Some(dom) = domain {
                for k in 0..2 {
                    if periods[k].is_some() { continue }
                    let [lo,hi] = dom[k];
                    let slack = part::PARAM_SLACK*(hi-lo);
                    let other = if (uv[k]-lo).abs() <= slack { hi } else if (uv[k]-hi).abs() <= slack { lo } else { continue };
                    let mut across = uv;
                    across[k] = other;
                    if (before[k]-other).abs() < (before[k]-uv[k]).abs() && distance(f.surface.point(across),f.surface.point(uv)) <= tol.near() { uv = across }
                }
            }
            if poleless { return held(v,uv) }
            let p = c.point(to);
            // (at a pole of the surface its collapsed parameter is set as the edge arrives, and held
            // there, not taken from a node)
            if let Some(along) = super::topo::near_pole(&f.surface,uv,tol.length()) {
                // the way from the pole into the edge: back along its curve, toward the middle
                let into = scale(c.tangent(to),if to > mid { -1. } else { 1. });
                if let Some(x) = leaving_pole(&f.surface,p,into,before,along) { uv[along] = x; }
                return uv
            }
            // **an end at the vertex of a pole's own edge is at the pole**, as far off it as the curve
            // passes the vertex it was taken onto (`Tol::on_curve`): a circle three tolerances beside a
            // ball's pole ends there in space, and read where it passes, its parameter was the seam's
            if let Some((pole,along)) = self.pole_edge(v) {
                let at = f.surface.point(pole);
                let into = scale(c.tangent(to),if to > mid { -1. } else { 1. });
                let x = (distance(at,p) <= tol.near()).then(|| leaving_pole(&f.surface,at,into,before,along)).flatten();
                if let Some(x) = x {
                    let mut end = pole;
                    end[along] = x;
                    return end
                }
            }
            held(v,uv)
        };
        let (pcurve,(ua,ub)) = match iso_pcurve(&f.surface,c,w.t) {
            Some((a,b)) => (Pcurve::Line {a,b},(a,b)),
            None => { let (a,b) = (walk(w.t[0],w.v[0]),walk(w.t[1],w.v[1])); (Pcurve::Inverse {a,b},(a,b)) }
        };
        self.push(Half {edge:r,along:true,pcurve:pcurve.clone(),from:ua,to:ub,pole:false});
        self.push(Half {edge:r,along:false,pcurve,from:ub,to:ua,pole:false});
    }
}

/// **What `SOLVENT_BREP_DEBUG` and `SOLVENT_BREP_TIME` say of an arrangement**, one method a
/// message, each silent unless asked; and the clocks the timing reads.
struct Narration {
    /// `SOLVENT_BREP_DEBUG`: every pair of faces narrated, the curves and the spans kept and dropped
    debug: bool,
    /// `SOLVENT_BREP_TIME`: each phase's time, and any step slow enough to name
    timing: bool,
    clock: crate::util::clock::Instant,
    /// the clock at the end of each phase timed: the edges against the faces, the pairs of faces
    laps: Vec<f64>,
    /// the time spent laying grids of seeds across sheets' faces, and tracing
    grid: std::sync::Mutex<f64>,
    trace: std::sync::Mutex<f64>,
}

/// Two faces of a pair, of two operands, by their operands, indices and surfaces' kinds.
fn named(faces: Two,surfaces: [&Surface;2]) -> String {
    format!("{}{} {} × {}{} {}",faces.s[0].name(),faces.f[0],surfaces[0].kind(),faces.s[1].name(),faces.f[1],surfaces[1].kind())
}

impl Narration {
    fn new() -> Narration {
        Narration {debug:super::debug(),timing:super::timing(),clock:crate::util::clock::Instant::now(),laps:Vec::new(),
            grid:std::sync::Mutex::new(0.),trace:std::sync::Mutex::new(0.)}
    }

    /// The end of a phase timed.
    fn lap(&mut self) { self.laps.push(self.clock.elapsed().as_secs_f64()); }

    /// Every phase done: how long each took.
    fn arranged(&self) {
        if !self.timing { return }
        let [t1,t2] = [0,1].map(|k| self.laps.get(k).copied().unwrap_or(0.));
        eprintln!("time: arrange: edges against faces {t1:.2} s; face pairs {:.2} s (interior seeds {:.2}, traces {:.2}); \
            the rest {:.2} s",t2-t1,*self.grid.lock().unwrap_or_else(|e| e.into_inner()),*self.trace.lock().unwrap_or_else(|e| e.into_inner()),self.clock.elapsed().as_secs_f64()-t2);
    }

    /// Edge `i` of solid `s` read against face `fi` of the other, which took `took` seconds.
    fn edge_against_face(&self,s: Side,i: usize,e: &super::topo::Edge,fi: usize,f: &Face,took: f64) {
        if !(took > 0.1 && self.timing) { return }
        let EdgeCurve::Curve(c) = &e.curve else { return };
        eprintln!("time: edge {i} of {} ({}, {:.3} long) against face {fi} ({}, feature {:.3e}): {took:.2} s",s.name(),c.kind(),
            c.speed()*(e.t[1]-e.t[0]),f.surface.kind(),f.surface.feature());
    }

    /// Edge `i` of solid `s`, lying along face `fi` of the other, crossing that face's edge `g` at `q`.
    fn along_crosses(&self,s: Side,i: usize,c: &Curve,fi: usize,g: u32,q: V) {
        if self.debug { eprintln!("brep: edge {i} of {} ({}) along face {fi} crosses its edge {g} at {q:?}",s.name(),c.kind()); }
    }

    /// Edge `i` of solid `s` meeting face `fi` of the other at `q`, which lies `place` the face.
    #[allow(clippy::too_many_arguments)]
    fn meets(&self,s: Side,i: usize,c: &Curve,fi: usize,f: &Face,q: V,touch: bool,place: Place) {
        if self.debug { eprintln!("brep: edge {i} of {} ({}) meets face {fi} ({}) at {q:?}{}: {place:?}",s.name(),c.kind(),
            f.surface.kind(),if touch { ", touching" } else { "" }); }
    }

    /// A root met flatly found to be a crossing found besides (`flat_roots`).
    fn flat_root(&self,root: V,crossing: V) {
        if self.debug { eprintln!("brep: a root at {root:?} met flatly is the crossing at {crossing:?}"); }
    }

    /// Two faces found to touch alone at a point.
    fn touch_alone(&self,faces: Two,surfaces: [&Surface;2],t: &super::ssi::Touch) {
        if self.debug { eprintln!("brep: {}: touch alone at {:?} ({} branches, radius {:.1e})",named(faces,surfaces),
            t.at,t.branches.len(),t.radius); }
    }

    /// Grids of seeds laid across a sheet's face, in `took` seconds.
    fn seeded(&self,took: f64) { *self.grid.lock().unwrap_or_else(|e| e.into_inner()) += took; }

    /// Two faces' meeting about to be traced from `seeds`.
    fn tracing(&self,faces: Two,surfaces: [&Surface;2],seeds: &[V]) {
        if self.debug { eprintln!("brep: {}: tracing from {} seed(s) {seeds:?}",named(faces,surfaces),seeds.len()); }
    }

    /// The search finding a meeting of two faces no edge crosses, at `p`.
    fn unseen(&self,faces: Two,surfaces: [&Surface;2],p: V) {
        if self.debug { eprintln!("brep: {}: a meeting no edge crosses, at {p:?}",named(faces,surfaces)); }
    }

    /// Two faces' meeting traced, as `traced`, from `seeds`, in `took` seconds.
    fn traced(&self,faces: Two,surfaces: [&Surface;2],traced: &[Curve],seeds: &[V],took: f64) {
        *self.trace.lock().unwrap_or_else(|e| e.into_inner()) += took;
        if took > 0.2 && self.timing {
            eprintln!("time: {}: traced {} curves from {} seeds in {took:.2} s",named(faces,surfaces),traced.len(),seeds.len());
        }
        if !self.debug { return }
        crate::util::warm::kept(|| for c in traced {
            if let Curve::Traced(t) = c {
                eprintln!("brep:   traced {} points, closed {}, from {:?} to {:?}; seeds off it by {:?}",t.pts.len(),t.closed,
                    t.pts[0],t.pts[t.pts.len()-1],seeds.iter().map(|&p| distance(c.point(c.inverse(p)),p)).collect::<Vec<_>>());
            }
        })
    }

    /// Two faces' surfaces meeting in `n` curves.
    fn curves(&self,faces: Two,surfaces: [&Surface;2],n: usize) {
        if self.debug && n > 0 { eprintln!("brep: {}: {n} curve(s)",named(faces,surfaces)); }
    }

    /// A curve of a meeting and the points on it (`ts`).
    fn points_on(&self,c: &Curve,ts: &[(f64,u32)],pool: &Pool) {
        if self.debug { eprintln!("brep:   {} with {} point(s) on it: {:?}",c.kind(),ts.len(),ts.iter().map(|x| pool.pts[x.1 as usize]).collect::<Vec<_>>()); }
    }

    /// A span `t` of a meeting's curve, from vertex `v[0]` to `v[1]`, its middle `m` where `places` says in each face.
    fn span(&self,t: [f64;2],v: [u32;2],m: V,places: [Place;2],pool: &Pool) {
        if self.debug { eprintln!("brep:     span {t:?} from {:?} to {:?}: middle {m:?} {:?}",pool.pts[v[0] as usize],pool.pts[v[1] as usize],
            (places[0],places[1])); }
    }

    /// The cut network on face `fi` of operand `s`: each vertex's count of cut edges (an odd one is
    /// an open end).
    fn cut_network(&self,s: Side,fi: usize,f: &Face,meetings: &Meetings,split: &Split,pool: &Pool) {
        if !self.debug { return }
        let mut degree: BTreeMap<u32,usize> = BTreeMap::new();
        let cut: Vec<u32> = meetings.ssi_edges.iter().filter(|e| e.1.holds(s,fi).is_some())
            .flat_map(|&(e,_)| split.pieces_of[e].iter().map(|&(p,_)| split.rep[p as usize].0)).collect();
        for &e in &cut { for v in split.out[e as usize].v { *degree.entry(v).or_insert(0) += 1; } }
        let open: Vec<V> = degree.iter().filter(|(_,&d)| d % 2 == 1).map(|(&v,_)| pool.pts[v as usize]).collect();
        eprintln!("arrange: face {fi} of {} ({}): {} cut edges, open ends {:?}",s.name(),f.surface.kind(),cut.len(),open);
    }
}

/// **The point three surfaces share near `q`**: Newton onto their three zero sets
/// (`roots::newton_onto`), no step longer than `1e3 tol`; `None` where that does not settle, or
/// where two of the three meet there shallower than a trace can follow (`ssi::SHALLOW`): touching,
/// every point near where they touch is within the tolerance of all three, and settling says
/// nothing of which.
fn shared_point(surfaces: [&Surface;3],q: V,tol: Tol) -> Option<V> {
    let x = crate::util::roots::newton_onto::<3>(q,tol.near(),|x| Some(surfaces.map(|s| (s.gradient(x),s.implicit(x)))),
        |at| at.iter().all(|r| r.1.abs() <= tol.root())).filter(|&x| distance(x,q) <= tol.near())?;
    let g = surfaces.map(|s| crate::util::space::normalised(s.gradient(x)).unwrap_or([0.;3]));
    let steep = |a: V,b: V| norm(crate::util::space::cross(a,b)) >= super::ssi::SHALLOW;
    (steep(g[0],g[1]) && steep(g[0],g[2]) && steep(g[1],g[2])).then_some(x)
}

/// **Where three surfaces meet, two of them touching there**: a touching pair (their normals
/// nearer parallel at `q` than a trace can follow) meet along a curve their closed form gives, and
/// where the third crosses that curve steeply the point is the third's root along it, by Newton on
/// the curve's parameter from its foot of `q`: the same point whichever face's search came near it.
/// Each touching pair is tried, the nearest parallel first, and the first whose third crosses its
/// curve steeply (not, as where all three touch, at a double root placed only to the square root of
/// the tolerance) is taken. `None` where none does, or the root does not settle within `1e4 tol`
/// of `q`.
fn touch_point(surfaces: [&Surface;3],q: V,tol: Tol) -> Option<V> {
    let unit = |s: &Surface,p: V| crate::util::space::normalised(s.gradient(p)).unwrap_or([0.;3]);
    let sine = |a: usize,b: usize| norm(crate::util::space::cross(unit(surfaces[a],q),unit(surfaces[b],q)));
    let mut pairs: Vec<(usize,usize,usize)> = [(0,1,2),(0,2,1),(1,2,0)].into_iter().filter(|&(a,b,_)| sine(a,b) < super::ssi::SHALLOW).collect();
    pairs.sort_by(|x,y| sine(x.0,x.1).total_cmp(&sine(y.0,y.1)));
    pairs.into_iter().find_map(|(a,b,c)| {
        let Ssi::Curves(curves) = super::ssi::intersect(surfaces[a],surfaces[b],tol.length()) else { return None };
        let (curve,mut t) = curves.iter().map(|k| (k,k.inverse(q)))
            .min_by(|x,y| distance(x.0.point(x.1),q).total_cmp(&distance(y.0.point(y.1),q)))?;
        let third = surfaces[c];
        for _ in 0..40 {
            let (p,d) = curve.d1(t);
            let f = third.implicit(p);
            let slope = crate::util::space::dot(third.gradient(p),d);
            if f.abs() <= tol.root() {
                let steep = slope.abs() >= super::ssi::SHALLOW*norm(d)*norm(third.gradient(p));
                return (steep && distance(p,q) <= tol.landed()).then_some(p)
            }
            if !(slope.abs() > 0.) { return None }
            t -= f/slope;
        }
        None
    })
}

/// **A crossing placed on a surface read by inversion** (#880 T1e): where a curve crosses a swept
/// sheet, a fitted net or a family's wall at a shallow angle, the reading's root stands off the
/// surface by what the shallow angle makes of its own tolerance (a torus's seam circle crossing a
/// slid contact's sheet, the root 4e-5 off it at 1e-5, read outside the sheet's face and dropped,
/// and the branch the sheet meets the torus in left crossing the seam with no vertex). Newton's
/// method on `c(t) − S(u, v)`, three equations in three unknowns, from the root and its foot,
/// settles on the crossing itself where the two cross at all. Taken where it settles to a
/// thousandth of the tolerance within the curve's span and no more than ten thousand tolerances
/// from the root; `None` on any other surface, or where it does not.
fn on_surface(c: &Curve,span: [f64;2],surface: &Surface,t: f64,tol: Tol) -> Option<f64> {
    if !matches!(surface,Surface::Defined(..) | Surface::BSpline(..)) { return None }
    let q = c.point(t);
    let (mut x,mut uv) = (t,surface.inverse(q));
    for _ in 0..30 {
        let (p,dp) = c.d1(x);
        let (s,su,sv) = surface.d1(uv);
        let res = crate::util::space::sub(p,s);
        if norm(res) <= tol.root() {
            return (distance(p,q) <= tol.landed() && x >= span[0]-part::PARAM_NOUGHT && x <= span[1]+part::PARAM_NOUGHT).then_some(x)
        }
        // [dp, −su, −sv] [dx, du, dv] = −res
        let d = super::ssi::solve3(std::array::from_fn(|i| [dp[i],-su[i],-sv[i]]),crate::util::space::scale(res,-1.));
        if !d.iter().all(|v| v.is_finite()) { return None }
        x += d[0];
        uv = [uv[0]+d[1],uv[1]+d[2]];
    }
    None
}

/// What two pieces between the same two vertices have in common (`OnePlanes::of_pieces`).
#[derive(Clone,Copy,PartialEq)]
enum Alike {
    /// no surface
    No,
    /// one surface, and either side of it another, or two that are nearly tangent
    Beside,
    /// the two surfaces whose meeting both are of
    One,
}

/// **The planes two operands share, and the surfaces each working edge lies on** (#976): what says
/// that a corner of one operand is on the other's plane, however far off it was measured. Faces of two
/// operands read as one plane (`Arrangement::classed`) are one plane at every step after: a corner of
/// one's stands off the other's by up to the reach the two were read as one at, past which no step
/// asking by distance alone finds it, and the same corner, edge or cut was laid twice. And where no plane is
/// shared, two corners on the same three surfaces are one where those cross steeply (`one_corner`).
struct OnePlanes<'a> {
    /// the surfaces (`Arrangement::surface_of`) that are planes faces of two operands lie on
    shared: BTreeSet<usize>,
    /// the surfaces each working edge lies on
    on: Vec<BTreeSet<usize>>,
    /// the operand each working edge is an edge of; a meeting's, none
    of: Vec<Option<Side>>,
    /// a surface of each index, to be read where three of them, or two, cross
    surface: BTreeMap<usize,&'a Surface>,
}

impl OnePlanes<'_> {
    /// **Whether two vertices, each on the surfaces of its own, are one corner**: three surfaces of both
    /// cross once there (`ssi::cross_once`), both standing on each; or a shared plane and two others are of
    /// both, and no three of them cross twice. (A loose edge's own vertex is reached from its gap, and is
    /// taken for a point of a surface as far as that from it: #993.)
    fn one_corner(&self,a: (&BTreeSet<usize>,V),b: (&BTreeSet<usize>,V),tol: Tol) -> bool {
        let stand = |three: [&Surface;3]| three.iter().all(|s| [a.1,b.1].iter().all(|&p| s.implicit(p).abs() <= tol.on_curve()));
        let on: Vec<&Surface> = a.0.intersection(b.0).filter_map(|i| self.surface.get(i).copied()).collect();
        let mut plane = self.common(a.0,b.0,3);
        for k in 0..on.len() { for l in k+1..on.len() { for m in l+1..on.len() {
            let three = [on[k],on[l],on[m]];
            match super::ssi::cross_once(three,a.1,b.1) { Some(true) if stand(three) => return true,Some(false) => plane = false,_ => {} }
        } } }
        plane
    }

    /// Whether two of the surfaces `on` cross steeply at `p`.
    fn cross_along(&self,on: &[usize],p: V) -> bool {
        use crate::util::space::{cross,normalised};
        let n = |i: usize| normalised(self.surface.get(&i)?.gradient(p));
        (0..on.len()).any(|a| (a+1..on.len()).any(|b| n(on[a]).zip(n(on[b])).is_some_and(|(x,y)| norm(cross(x,y)) >= super::ssi::SHALLOW)))
    }

    /// Whether `a` and `b` have `n` surfaces in common, a shared plane among them.
    fn common(&self,a: &BTreeSet<usize>,b: &BTreeSet<usize>,n: usize) -> bool {
        a.intersection(b).count() >= n && a.intersection(b).any(|i| self.shared.contains(i))
    }

    /// The surfaces each of `n` vertices lies on: those of every edge it ends or cuts.
    fn of_vertices(&self,edges: &[WEdge],cuts: &[Vec<(f64,u32)>],n: usize) -> Vec<BTreeSet<usize>> {
        let mut of = vec![BTreeSet::new();n];
        for (we,e) in edges.iter().enumerate() {
            for v in e.v.into_iter().chain(cuts[we].iter().map(|c| c.1)) { of[v as usize].extend(self.on[we].iter().copied()); }
        }
        of
    }

    /// Each two vertices that are one corner (`one_corner`), no farther apart than `ON_CURVE` tolerances and
    /// what the edges through either were measured off; no two of one operand's own, which are its own two.
    ///
    /// Put after the pairs `joined` already holds, with which they are made one by whatever they share
    /// (`collapsed`): an operand's two corners are not joined through a third vertex either (`joined_apart`).
    fn corners(&self,edges: &[WEdge],cuts: &[Vec<(f64,u32)>],pool: &Pool,gone: &BTreeSet<u32>,tol: Tol,
        joined: &mut Vec<(u32,u32)>) {
        let of = self.of_vertices(edges,cuts,pool.pts.len());
        let own = measured_off(edges,Some(cuts),pool);
        let mut corners: Vec<usize> = (0..of.len()).filter(|&v| !gone.contains(&(v as u32)) && of[v].len() >= 3).collect();
        // (in order along x, so each is read against those beside it alone)
        corners.sort_by(|&v,&w| pool.pts[v][0].total_cmp(&pool.pts[w][0]).then(v.cmp(&w)));
        let farthest = tol.on_curve()+corners.iter().map(|&v| own[v]).fold(0.,f64::max);
        let mut near = Vec::new();
        for (k,&v) in corners.iter().enumerate() {
            for &w in corners[..k].iter().rev() {
                if pool.pts[v][0]-pool.pts[w][0] > farthest { break }
                let apart = distance(pool.pts[v],pool.pts[w]);
                if apart > tol.on_curve()+own[v].max(own[w]) { continue }
                if self.one_corner((&of[v],pool.pts[v]),(&of[w],pool.pts[w]),tol) { near.push((apart,w.min(v),w.max(v))); }
            }
        }
        if near.is_empty() { return }
        let whose = edges.iter().zip(&self.of).filter_map(|(e,s)| s.map(|s| e.v.map(|v| (v as usize,s)))).flatten();
        crate::util::union_find::joined_apart(near,whose,pool.pts.len(),joined);
    }

    /// The surfaces each of `n` pieces of the working edges lies on, to be asked for two pieces between
    /// the same two vertices and a point of them: whether they are of one meeting (`Alike::One`: on one
    /// shared plane and the same other surface, or on the same two surfaces crossing steeply there), or
    /// lie on one surface at all.
    fn of_pieces(&self,pieces_of: &[Vec<(u32,[f64;2])>],n: usize) -> impl Fn(u32,u32,V) -> Alike + '_ {
        let mut edge = vec![0;n];
        for (we,pieces) in pieces_of.iter().enumerate() { for &(p,_) in pieces { edge[p as usize] = we; } }
        move |i,j,p| {
            let (a,b) = (&self.on[edge[i as usize]],&self.on[edge[j as usize]]);
            let on: Vec<usize> = a.intersection(b).copied().collect();
            if on.is_empty() { Alike::No } else if self.common(a,b,2) || self.cross_along(&on,p) { Alike::One } else { Alike::Beside }
        }
    }
}

impl<'a> Arrangement<'a> {
    /// The surfaces (`surface_of`) that are planes faces of two operands lie on.
    fn shared_planes(&self) -> BTreeSet<usize> {
        let mut owners: BTreeMap<usize,Side> = BTreeMap::new();
        let mut shared = BTreeSet::new();
        for (&(s,f),&i) in &self.surface_of {
            if matches!(self.solids[s].faces()[f].surface,Surface::Plane(_)) && *owners.entry(i).or_insert(s) != s { shared.insert(i); }
        }
        shared
    }

    /// **Where an edge crossing a face just past its rim stands on that rim** (#976): the foot of `q`
    /// on an edge of the face that lies on one of `planes` the crossing edge lies on too, no farther
    /// than `ON_CURVE` tolerances past what the crossing edge stands off the plane there, which is no more
    /// than it was measured off. (Where it stands on the plane it meets the rim as two edges in one plane
    /// meet, and a point as far along the plane as either is loose is a second corner beside that one:
    /// #993, CADGenBench 238.) `edge` is that edge's operand, the faces it bounds and its tolerance; `face`
    /// the other operand, the face, and the faces each of that operand's edges bounds.
    fn on_shared_rim(&self,planes: &BTreeSet<usize>,edge: (Side,&[usize],f64),face: (Side,usize,&[Vec<usize>]),q: V) -> Option<V> {
        use super::tolerant::Onto;
        let ((s,own,off),(other,fi,bounded)) = (edge,face);
        let on: Vec<(usize,f64)> = own.iter().filter_map(|&h| {
            let i = *self.surface_of.get(&(s,h)).filter(|i| planes.contains(i))?;
            Some((i,self.solids[s].faces()[h].surface.implicit(q).abs().min(off)))
        }).collect();
        if on.is_empty() { return None }
        let solid = self.solids[other];
        // (how far off the plane it shares with the rim the crossing stands)
        let stands = |g: EdgeId| bounded[g.index()].iter().filter_map(|&h| self.surface_of.get(&(other,h)))
            .filter_map(|i| on.iter().find(|(k,_)| k == i)).map(|&(_,d)| d).reduce(f64::max);
        solid.faces()[fi].loops.iter().flatten().find_map(|co| {
            let off = stands(co.edge)?;
            let e = &solid[co.edge];
            let EdgeCurve::Curve(c) = &e.curve else { return None };
            Some(c.point(match super::tolerant::onto_edge(c,e.t,q,off+self.tol.on_curve(),self.tol)? { Onto::Stretch(t) => t,Onto::End(k) => e.t[k] }))
        })
    }

    /// **An edge ending past what its own corner stands on crosses it at that corner** (#1755): which end of
    /// edge `i` of operand `s` the crossing `q` is read beside, and that end's corner. A file may leave an
    /// edge's curve ending off its vertex. Where the vertex is on what the edge crosses (`lies`) and the curve
    /// ends past it, the curve comes back over it on its way out: a crossing no farther along than the end
    /// stands off over the sine the two cross at (`lean`, down to `LEANING`), which is the corner's, not a
    /// second one beside it.
    fn past_its_end(&self,s: Side,i: usize,q: V,lies: &dyn Fn(V) -> bool,lean: &dyn Fn(V) -> f64) -> Option<(usize,V)> {
        let e = &self.solids[s].edges()[i];
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        (0..2).find_map(|k| {
            let (end,p) = (c.point(e.t[k]),self.solids[s].vertices()[e.v[k].index()].p);
            let off = distance(end,p);
            (off > self.tol.length() && lies(p) && distance(q,end) <= (off+self.tol.on_curve())/lean(q).max(LEANING)).then_some((k,p))
        })
    }

    /// The planes two operands share (`OnePlanes`), once every meeting is laid.
    fn one_planes(&self,meetings: &Meetings) -> OnePlanes<'a> {
        let shared = self.shared_planes();
        let mut on = vec![BTreeSet::new();self.edges.len()];
        let mut of = vec![None;self.edges.len()];
        for s in self.solids.all() { for o in &mut of[self.first_edge[s]..][..self.solids[s].edges().len()] { *o = Some(s); } }
        for (&(s,f),&i) in &self.surface_of {
            for c in self.solids[s].faces()[f].loops.iter().flatten() { on[self.first_edge[s]+c.edge.index()].insert(i); }
        }
        for &(we,two) in &meetings.ssi_edges {
            on[we].extend((0..2).filter_map(|k| self.surface_of.get(&(two.s[k],two.f[k])).copied()));
        }
        let surface = self.surface_of.iter().map(|(&(s,f),&i)| { let solid: &'a Brep = self.solids[s]; (i,&solid.faces()[f].surface) }).collect();
        OnePlanes {shared,on,of,surface}
    }
}

/// How far each vertex was measured off: what it, or an edge ending at it (or cut at it, of `cuts`),
/// stands off its faces.
fn measured_off(edges: &[WEdge],cuts: Option<&[Vec<(f64,u32)>]>,pool: &Pool) -> Vec<f64> {
    let mut own = pool.tols.clone();
    for (we,e) in edges.iter().enumerate() {
        let cut = cuts.into_iter().flat_map(|c| c[we].iter().map(|c| c.1));
        for v in e.v.into_iter().chain(cut) { let o = &mut own[v as usize]; *o = o.max(e.gap); }
    }
    own
}

/// Step 2b's vertices: for each working edge, the pooled vertices (none of `gone`) lying inside it,
/// off its ends, and where along it; each edge boxed by its curve's enclosure, on every core. **The
/// box reaches as far as the rule it stands for** (#994): a vertex onto an edge within `ON_CURVE`
/// tolerances (`tolerant::on_stretch`), so the box is padded by that much, never less than the
/// boxes' `pad`: a corner of a strip's pad leaning `1e-6` rad onto another's, standing 5e-7 off
/// the other's straight edge along the pad, is within the rule's reach of an edge whose curve has
/// no breadth across, and cuts it. **A vertex on an edge at its end is that end** (#994,
/// `tolerant::onto_edge`, the rule's own reading of it): each such vertex and the end it stands
/// within the reach of, beside the cuts, for step 3b to make one (`collapsed`) — one vertex for a
/// point two operands' faces on one surface place apart by more than the pool's reach and less
/// than the edge's (the corner of a lip's pad on a plate's top, minted on the pad's plane and on
/// the plate's `1.4e-7` higher). **A vertex on both an edge's surfaces, one a plane two operands share
/// (`one`), reaches the edge from as far again** (#976). **An operand's own corner reaches its own edge
/// (`own_corner`) from `ON_CURVE` tolerances alone** (#993), however loosely either was measured: the
/// operand has it off that edge.
fn vertices_inside(edges: &[WEdge],cuts: &[Vec<(f64,u32)>],pool: &Pool,gone: &BTreeSet<u32>,one: &OnePlanes,
    own_corner: &(dyn Fn(usize,u32) -> bool+Sync),pad: f64,tol: Tol) -> (Vec<Vec<(f64,u32)>>,Vec<(u32,u32)>) {
    // how far each vertex reaches: what it, or an edge ending at it, was measured off its faces (#976:
    // a pocket's corner ends an edge measured 1.23e-6 off, and stands 1.42e-6 off the line a groove's
    // wall lays along that edge. Read at `ON_CURVE` tolerances alone, 1.2e-6, the line passed the
    // corner uncut)
    let own = measured_off(edges,None,pool);
    let of = if one.shared.is_empty() { Vec::new() } else { one.of_vertices(edges,cuts,pool.pts.len()) };
    let farther = if one.shared.is_empty() { 0. } else { tol.on_curve() };
    let pad = pad.max(tol.on_curve()).max(own.iter().copied().fold(0.,f64::max)+farther+tol.length());
    // the vertices in order along x: an edge reads those within its box's stretch of x, not every
    // vertex (#589), each in the pool's order
    let mut along: Vec<u32> = (0..pool.pts.len() as u32).collect();
    along.sort_by(|&v,&w| pool.pts[v as usize][0].total_cmp(&pool.pts[w as usize][0]).then(v.cmp(&w)));
    let read = crate::util::par::indices(edges.len(),|we| -> (Vec<(f64,u32)>,Vec<(u32,u32)>) {
        let e = &edges[we];
        let EdgeCurve::Curve(c) = &e.curve else { return Default::default() };
        let (lo,hi) = c.bounds(e.t);
        let first = along.partition_point(|&v| pool.pts[v as usize][0] < lo[0]-pad);
        let last = along.partition_point(|&v| pool.pts[v as usize][0] <= hi[0]+pad);
        let mut near = along[first..last.max(first)].to_vec();
        near.sort_unstable();
        let (mut cut,mut ends) = (Vec::new(),Vec::new());
        for v in near {
            if v == e.v[0] || v == e.v[1] || gone.contains(&v) || cuts[we].iter().any(|&(_,w)| w == v) { continue }
            let p = pool.pts[v as usize];
            if (0..3).any(|k| p[k] < lo[k]-pad || p[k] > hi[k]+pad) { continue }
            let farther = if farther > 0. && one.common(&one.on[we],&of[v as usize],2) { farther } else { 0. };
            let reach = if own_corner(we,v) { 0. } else { own[v as usize]+farther };
            match super::tolerant::onto_edge(c,e.t,p,reach,tol) {
                Some(super::tolerant::Onto::Stretch(t)) => cut.push((t,v)),
                Some(super::tolerant::Onto::End(k)) => ends.push((v,e.v[k])),
                None => {}
            }
        }
        (cut,ends)
    });
    let mut at_ends = Vec::new();
    let cut = read.into_iter().map(|(cut,ends)| { at_ends.extend(ends); cut }).collect();
    (cut,at_ends)
}

/// Step 3: every working edge split where `cuts` cut it, as pieces in order along it (indices
/// into the edges returned, and each piece's parameters).
fn split_edges(edges: &[WEdge],cuts: &[Vec<(f64,u32)>]) -> (Vec<Vec<(u32,[f64;2])>>,Vec<WEdge>) {
    let mut pieces_of: Vec<Vec<(u32,[f64;2])>> = Vec::new();
    let mut out: Vec<WEdge> = Vec::new();
    for (i,e) in edges.iter().enumerate() {
        let mut cs: Vec<(f64,u32)> = cuts[i].iter().copied()
            .filter(|&(t,v)| v != e.v[0] && v != e.v[1] && t > e.t[0] && t < e.t[1]).collect();
        cs.sort_by(|x,y| x.0.total_cmp(&y.0));
        cs.dedup_by(|x,y| x.1 == y.1);
        let mut run = vec![(e.t[0],e.v[0])];
        run.extend(cs);
        run.push((e.t[1],e.v[1]));
        let mut ps = Vec::new();
        for w in run.windows(2) {
            if w[0].1 == w[1].1 && w.len() == 2 && run.len() > 2 { continue }
            out.push(WEdge {curve:e.curve.clone(),t:[w[0].0,w[1].0],v:[w[0].1,w[1].1],gap:e.gap,
                source:e.source.clone(),witness:e.witness});
            ps.push(((out.len()-1) as u32,[w[0].0,w[1].0]));
        }
        pieces_of.push(ps);
    }
    (pieces_of,out)
}

/// **Step 3b** (#735 A3, `tolerant`): every piece shorter than a vertex's reach onto a curve
/// (`ON_CURVE` tolerances, along it) collapsed, its two ends one vertex — the lower, its tolerance
/// grown to the other's distance — so no edge is left whose length is noise beside what the other
/// rules merge (a crossing a hair from a vertex, which the pool's own reach left apart). Which
/// pieces went; every piece's ends renumbered. Each of `at_ends` — a vertex on an edge at its end,
/// and that end (`vertices_inside`) — is one vertex too.
fn collapsed(out: &mut [WEdge],pool: &mut Pool,at_ends: &[(u32,u32)],tol: Tol) -> Vec<bool> {
    let reach = tol.on_curve();
    let mut alias = crate::util::union_find::UnionFind::new(pool.pts.len());
    let mut gone = vec![false;out.len()];
    for &(v,w) in at_ends {
        let (a,b) = (alias.find(v as usize),alias.find(w as usize));
        alias.union(a.min(b),a.max(b));
    }
    for (i,e) in out.iter().enumerate() {
        if e.v[0] == e.v[1] { continue }
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        // no shorter than its chord: most pieces are read no further than their ends
        if distance(pool.pts[e.v[0] as usize],pool.pts[e.v[1] as usize]) > reach { continue }
        let at = |k: usize| c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/4.);
        if (0..4).map(|k| distance(at(k),at(k+1))).sum::<f64>() > reach { continue }
        gone[i] = true;
        // the lower vertex the class's (the union keeps its first argument's root)
        let (a,b) = (alias.find(e.v[0] as usize),alias.find(e.v[1] as usize));
        alias.union(a.min(b),a.max(b));
    }
    if at_ends.is_empty() && !gone.iter().any(|&g| g) { return gone }
    for v in 0..pool.pts.len() {
        let r = alias.find(v);
        if r != v { pool.merge_into(r,v); }
    }
    for e in out.iter_mut() { e.v = e.v.map(|v| alias.find(v as usize) as u32); }
    // (a piece whose ends the merges made one, a few reaches long, collapsed too: one a hair past the
    // reach beside a piece that collapsed was left a loop of no length round a vertex — a swept
    // sheet's rail where it ends at a double point of its contact, eight tenths of a micron long)
    for (i,e) in out.iter().enumerate() {
        if gone[i] || e.v[0] != e.v[1] { continue }
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let at = |k: usize| c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/4.);
        if (0..4).map(|k| distance(at(k),at(k+1))).sum::<f64>() <= 4.*reach { gone[i] = true }
    }
    gone
}

impl Arrangement<'_> {
    /// Whether a pooled vertex ends an edge of the operand a working edge is of: never, a meeting's.
    fn own_corners(&self) -> impl Fn(usize,u32) -> bool {
        let mut of = vec![None;self.edges.len()];
        let mut corners: BTreeSet<(u32,Side)> = BTreeSet::new();
        for s in self.solids.all() {
            let first = self.first_edge[s];
            for we in first..first+self.solids[s].edges().len() {
                of[we] = Some(s);
                corners.extend(self.edges[we].v.map(|v| (v,s)));
            }
        }
        move |we,v| of[we].is_some_and(|s| corners.contains(&(v,s)))
    }

    /// The operands' faces each of `n` pieces bounds, a meeting's none.
    fn bounded(&self,pieces_of: &[Vec<(u32,[f64;2])>],n: usize) -> Vec<Vec<(Side,usize)>> {
        let mut of = vec![Vec::new();n];
        for s in self.solids.all() {
            for (fi,f) in self.solids[s].faces().iter().enumerate() {
                for c in f.loops.iter().flatten() {
                    for &(p,_) in &pieces_of[self.first_edge[s]+c.edge.index()] { of[p as usize].push((s,fi)); }
                }
            }
        }
        of
    }

    /// The surfaces each of `n` pieces lies between: the two faces' its working edge was laid for, or
    /// those of its operand's faces that use it.
    fn between(&self,meetings: &Meetings,pieces_of: &[Vec<(u32,[f64;2])>],n: usize) -> Vec<Vec<&Surface>> {
        let mut of: Vec<Vec<&Surface>> = vec![Vec::new();self.edges.len()];
        for s in self.solids.all() {
            for f in self.solids[s].faces() {
                for c in f.loops.iter().flatten() {
                    of[self.first_edge[s]+c.edge.index()].push(&f.surface);
                }
            }
        }
        for &(we,two) in &meetings.ssi_edges {
            of[we] = (0..2).map(|k| &self.solids[two.s[k]].faces()[two.f[k]].surface).collect();
        }
        let mut between = vec![Vec::new();n];
        for (we,pieces) in pieces_of.iter().enumerate() { for &(p,_) in pieces { between[p as usize].clone_from(&of[we]); } }
        between
    }
}

/// Step 4: each piece's representative among `out` (the first piece with the same ends and the
/// same curve between), and whether it runs the other way round.
///
/// `between` is the surfaces each piece lies between, for two whose middles stand farther apart than
/// `same_edge`'s reach (`lean_apart`); `alike` what two pieces have in common. Two of one meeting are one
/// edge as far apart as a corner there is one corner, where one runs beside the other all along it, over the
/// other's own stretch (a circle's two halves, between the same two vertices on the same two surfaces, do
/// not). **Two with one surface in common alone are one where they stand no farther apart than the corners
/// at their ends were joined across** (`tols`, how far each vertex stands from those made one with it): a
/// plane's edges along a flat wall and along a round one all but tangent to it, 1.45e-6 apart between
/// corners 1.45e-6 apart.
fn merged(out: &[WEdge],between: &[Vec<&Surface>],bounded: &[Vec<(Side,usize)>],
    alike: &dyn Fn(u32,u32,V) -> Alike,tols: &[f64],tol: Tol) -> Vec<(u32,bool)> {
    let mut rep: Vec<(u32,bool)> = (0..out.len() as u32).map(|i| (i,false)).collect();
    let mut by_ends: BTreeMap<(u32,u32),Vec<u32>> = BTreeMap::new();
    for (i,e) in out.iter().enumerate() { by_ends.entry((e.v[0].min(e.v[1]),e.v[0].max(e.v[1]))).or_default().push(i as u32); }
    for group in by_ends.values() {
        for (k,&i) in group.iter().enumerate() {
            let ei = &out[i as usize];
            // two edges of one operand are two, however loosely each lies on its faces: a face's two
            // sides, or the edges of two pairs of faces run side by side. One only where they are
            // within the tolerance itself
            let two_sides = |m: u32| bounded[m as usize].iter().any(|f| bounded[i as usize].iter().any(|g| g.0 == f.0)) && {
                let em = &out[m as usize];
                match (&ei.curve,&em.curve) {
                    (EdgeCurve::Curve(ci),EdgeCurve::Curve(cm)) => super::tolerant::same_edge(ci,ei.t,ei.v,cm,em.t,em.v,0.,tol).is_none(),
                    _ => false,
                }
            };
            for &j in &group[..k] {
                if rep[j as usize].0 != j || group[..k].iter().any(|&m| rep[m as usize].0 == j && two_sides(m)) { continue }
                let ej = &out[j as usize];
                let (EdgeCurve::Curve(ci),EdgeCurve::Curve(cj)) = (&ei.curve,&ej.curve) else { continue };
                let same = |off: f64| super::tolerant::same_edge(ci,ei.t,ei.v,cj,ej.t,ej.v,off,tol);
                let gap = ei.gap.max(ej.gap);
                let Some(along) = same(gap).or_else(|| {
                    let middle = |c: &Curve,t: [f64;2]| c.point(0.5*(t[0]+t[1]));
                    let off = lean_apart(middle(ci,ei.t),&between[j as usize],tol).or_else(|| lean_apart(middle(cj,ej.t),&between[i as usize],tol))?;
                    // (`same_edge` reaches a tolerance past what it is given)
                    same(gap.max(off-tol.length()))
                }).or_else(|| {
                    if ei.v[0] == ei.v[1] { return None }
                    let reach = match alike(i,j,ci.point(0.5*(ei.t[0]+ei.t[1]))) {
                        Alike::One => gap+tol.on_curve(),
                        // (as far apart as either corner stands from what was joined to it)
                        Alike::Beside => ei.v.map(|v| tols[v as usize]).into_iter().fold(0.,f64::max)+tol.length(),
                        Alike::No => return None,
                    };
                    let beside = |k: usize| { let p = ci.point(ei.t[0]+(ei.t[1]-ei.t[0])*k as f64/8.); cj.passes(p,reach) };
                    if !(1..8).all(beside) { return None }
                    same(reach-tol.length())
                }) else { continue };
                rep[i as usize] = (j,!along);
                break
            }
        }
    }
    rep
}

/// **How far apart two curves of one meeting may stand where its surfaces cross at a shallow lean**:
/// a point within the tolerance of both `surfaces` stands off their meeting by up to that over the
/// sine they cross at, and so does each of two fits of it, so twice that, and no more than `clear`.
/// `None` where `p` stands off either by more than the tolerance (another edge, however near), where
/// they are not two, or where they are so near tangent (`SHALLOW`) that standing on both says
/// nothing of standing on their meeting.
fn lean_apart(p: V,surfaces: &[&Surface],tol: Tol) -> Option<f64> {
    use crate::util::space::{cross,normalised};
    let &[a,b] = surfaces else { return None };
    if [a,b].into_iter().any(|s| distance(s.point(s.inverse(p)),p) > tol.length()) { return None }
    let sine = norm(cross(normalised(a.gradient(p))?,normalised(b.gradient(p))?));
    (sine >= super::ssi::SHALLOW).then(|| (2.*tol.length()/sine).min(tol.clear()))
}

/// Where the curves two surfaces meet in (`curves`, in closed form) cross one another, over their
/// stretches within the faces' shared box `bx` (grown by `pad`), each crossing listed against both:
/// two curves of one meeting cross only where the surfaces touch — a singular point of the meeting
/// (#735 A2): two cylinders of one radius whose axes cross meet in two ellipses crossing where both
/// touch, a plane tangent to a hyperboloid in the two rulings through the point it touches at — and
/// there each is split as at an edge. Two curves with no closed form between them (a sweep's rim and
/// a branch of what passes back into the tool, both splines, #880 T1e) are read by their enclosures
/// (`query::enclosed_crossings`), each held back from an end lying on the other, which
/// `ends_on_one_another` lays and where the two may leave one another tangent: a swallowtail's
/// leaves cross over its double point, and on the tool posed at an end of the roll the rim of one
/// crosses the other's branch there, the two touching where each leaves a fold.
fn crossings_among(surface: &super::geom::Surface,curves: &[super::geom::Curve],bx: Box3,pad: f64,tol: Tol) -> Result<Vec<Vec<V>>,KernelError> {
    let mut crossed = vec![Vec::new();curves.len()];
    let stretches: Vec<Option<[f64;2]>> = curves.iter().map(|c| stretch_in(c,bx,pad)).collect();
    // (a crossing parts the two: a thousand tolerances along `c` either way from it, `c` stands more
    // than eight off `other` — two fits of one touch, a turned coin's sheets on the torus its rim
    // turns into at the kernel's tolerance, wander about one another within it and read crossings
    // where they run together)
    // whether `c` at `t` stands more than eight tolerances off `other`
    let off = |c: &super::geom::Curve,t: f64,other: &super::geom::Curve| { let p = c.point(t); !other.passes(p,tol.on_curve()) };
    let parts = |c: &super::geom::Curve,other: &super::geom::Curve,q: V| -> bool {
        let t = c.inverse(q);
        let dt = tol.near()/c.speed().max(part::NOUGHT);
        let Some([lo,hi]) = super::geom::curve_domain(c) else { return true };
        [t-dt,t+dt].into_iter().filter(|&x| x >= lo && x <= hi).all(|x| off(c,x,other))
    };
    // a stretch held back a hundredth of itself from each of its ends lying on `other`
    let held = |c: &super::geom::Curve,s: [f64;2],other: &super::geom::Curve| -> [f64;2] {
        let on = |t: f64| !off(c,t,other);
        let w = 0.01*(s[1]-s[0]);
        [if on(s[0]) { s[0]+w } else { s[0] },if on(s[1]) { s[1]-w } else { s[1] }]
    };
    for i in 0..curves.len() {
        for j in i+1..curves.len() {
            let (Some(ti),Some(tj)) = (stretches[i],stretches[j]) else { continue };
            let found = match crossings_within(surface,&curves[i],ti,&curves[j],tj,tol)? {
                Some(found) => found,
                None if curves[i].period().is_none() && curves[j].period().is_none() =>
                    super::query::enclosed_within(&curves[i],held(&curves[i],ti,&curves[j]),&curves[j],held(&curves[j],tj,&curves[i]),tol)
                        .unwrap_or_default().into_iter().filter(|&(_,q)| parts(&curves[i],&curves[j],q) && parts(&curves[j],&curves[i],q)).collect(),
                None => Vec::new(),
            };
            for (_,q) in found {
                crossed[i].push(q);
                crossed[j].push(q);
            }
        }
    }
    Ok(crossed)
}

/// The stretch of a closed-form curve to read for crossings within the box `bx` grown by `pad`: a
/// closed one's period, a line's run inside the box's slabs, a spline's domain, a plane's cut of a
/// screwed sheet's (which crosses the rulings the plane holds, #885); none for a line missing the
/// box, nor yet for the other open kinds a closed form gives (a helix on a sheet, a turned or a
/// slid contact, a trochoid), whose crossings with a meeting's other curves are not sought.
fn stretch_in(c: &Curve,(lo,hi): Box3,pad: f64) -> Option<[f64;2]> {
    if let Some(p) = c.period() { return Some([0.,p]) }
    match *c {
        Curve::Line {p,d} => {
            let (mut t0,mut t1) = (f64::NEG_INFINITY,f64::INFINITY);
            for k in 0..3 {
                if d[k].abs() < part::NOUGHT { if p[k] < lo[k]-pad || p[k] > hi[k]+pad { return None } continue }
                let (a,z) = ((lo[k]-pad-p[k])/d[k],(hi[k]+pad-p[k])/d[k]);
                t0 = t0.max(a.min(z)); t1 = t1.min(a.max(z));
            }
            (t0 < t1).then_some([t0,t1])
        }
        Curve::BSpline(..) => super::geom::curve_domain(c),
        Curve::Defined(ref d) if d.of::<crate::blend::SheetCut>().is_some() => super::geom::curve_domain(c),
        _ => None,
    }
}

/// **Where an open curve of a meeting in closed form ends on another of it**: a meeting handed over
/// in pieces (a screwed circle's branches ending on the circle where it is a round side's section,
/// `ssi`'s `screwed_circle_meeting`) ends where its pieces meet, which no crossing of two curves
/// finds; each such end is laid as a point on the curve it ends and on the one it ends on.
fn ends_on_one_another(curves: &[super::geom::Curve],crossed: &mut [Vec<V>],tol: Tol) {
    use super::geom::Curve;
    for i in 0..curves.len() {
        // a traced curve's ends, or an open spline's where it reaches another of the meeting's
        // curves (a meeting given as several curves, one reaching another: a ring's sheet crossing
        // into the tool beside the rim it touches along, `swept::rings::traces`) — a spline's end
        // that reaches none is where the meeting leaves the faces, no crossing: taken as one, the
        // half drum leaning to a turn's axis turned 100° left a cap's piece and its ring's unparted
        // and was built 1% short (#880)
        let (ends,reaching) = match &curves[i] {
            Curve::Traced(t) if !t.closed => ([t.pts[0],t.pts[t.pts.len()-1]],false),
            Curve::BSpline(b) if curves[i].period().is_none() && curves.len() > 1 => { let [t0,t1] = b.domain(); ([b.point(t0),b.point(t1)],true) }
            _ => continue,
        };
        for p in ends {
            let on: Vec<usize> = (0..curves.len()).filter(|&j| j != i && curves[j].passes(p,tol.on_curve())).collect();
            if reaching && on.is_empty() { continue }
            crossed[i].push(p);
            for j in on { crossed[j].push(p) }
        }
    }
}

/// Where traced curves of one meeting (`curves`) end at one another, each such end listed against
/// its curve: the branches of a meeting through a point where the two surfaces touch end there
/// (`ssi::trace_beside`), each at a vertex they share, which no edge crossing need make.
fn ends_met(curves: &[super::geom::Curve],tol: Tol) -> Vec<Vec<V>> {
    use super::geom::Curve;
    let ends = |c: &Curve| match c {
        Curve::BSpline(b) if c.period().is_none() => { let [t0,t1] = b.domain(); vec![c.point(t0),c.point(t1)] }
        Curve::Traced(t) if !t.closed => vec![t.pts[0],t.pts[t.pts.len()-1]],
        _ => Vec::new(),
    };
    let all: Vec<Vec<V>> = curves.iter().map(ends).collect();
    (0..curves.len()).map(|i| all[i].iter().copied().filter(|&p|
        all.iter().enumerate().any(|(j,es)| j != i && es.iter().any(|&q| distance(p,q) <= tol.on_curve()))).collect()).collect()
}

/// The B-rep of `faces`, their edges among `out` (vertices in `pool`), with the vertices and edges
/// they use renumbered, and the bar each that may stand off its faces was measured on them to
/// (`WEdge::bar`), what was read of `out` before (`standing`) taken as read, and all that is now.
fn assemble(out: &[WEdge],pool: &Pool,kept: Vec<Face>,standing: &Readings) -> (Editor,BTreeMap<EdgeId,f64>,Readings) {
    let mut used = vec![false;out.len()];
    for f in &kept { for c in f.loops.iter().flatten() { used[c.edge.index()] = true; } }
    let mut result = Brep::editor();
    let mut vmap: BTreeMap<u32,VertexId> = BTreeMap::new();
    let mut emap: BTreeMap<EdgeId,EdgeId> = BTreeMap::new();
    for (i,e) in out.iter().enumerate() {
        if !used[i] { continue }
        let mut v = [VertexId(0);2];
        for k in 0..2 { v[k] = *vmap.entry(e.v[k]).or_insert_with(|| result.copy_vertex(&pool.vertex(e.v[k] as usize))); }
        let id = add_wedge(&mut result,e,v,pool.tol.length());
        emap.insert(EdgeId::new(i),id);
    }
    for mut f in kept {
        for l in &mut f.loops { for c in l { c.edge = emap[&c.edge]; } }
        result.face(f);
    }
    let at = loose_at(out,pool);
    let bars = emap.iter().filter_map(|(old,&new)| Some((new,out[old.index()].bar(pool,&at)?))).collect();
    let mut standing = standing.renumbered(&emap);
    result.measure_merged(&bars,pool.tol.length(),&mut standing);
    (result,bars,standing)
}

/// How near in a face's parameters two uses of one vertex are one node of its pieces' graph
/// (`pieces_of_face`): a seam's vertex is at two places a period apart, and the uses of one vertex
/// otherwise agree only as well as their pcurves do, a fitted curve's end to within its fit.
const NODE: f64 = 1e-3;

/// **A face's pole edges cut where meetings reach the pole** (#797): in the face's parameters a
/// pole is a segment, its degenerate edge running along the collapsed parameter, and a meeting
/// through the pole (a meridian of a ball halved through its poles, a ruling of a cone halved
/// through its apex, a circle through a pole) arrives on it at the value it runs along there
/// (`FaceCut::internal`), not at the segment's ends. Each degenerate half is cut wherever another
/// half's end at its vertex lies on it, a node (`NODE`) from its ends, so the pieces of the face
/// either side of the meeting close in the parameters; its pieces are no edges of their own
/// (`Half::pole`). None where no pole edge is cut.
fn poles_cut(f: &Face,halves: &[Half],out: &[WEdge]) -> Option<Vec<Half>> {
    let degenerate = |h: &Half| matches!(out[h.edge as usize].curve,EdgeCurve::Degenerate);
    if poleless(&f.surface) || !halves.iter().any(degenerate) { return None }
    // the parameter a pole's half runs along; the other holds there
    let along_of = |h: &Half| if (h.to[0]-h.from[0]).abs() >= (h.to[1]-h.from[1]).abs() { 0 } else { 1 };
    // the stops strictly inside a degenerate half where another half's end at its vertex lies on it,
    // from its start to its end: apart from its ends, and from each other, by more than two uses of
    // one vertex are one node by (`pieces_of_face`)
    let stops = |h: &Half| -> Vec<f64> {
        let along = along_of(h);
        let pole = out[h.edge as usize].v[0];
        let (a,b) = (h.from[along],h.to[along]);
        let inside = |x: f64| (x-a)*(b-x) > 0. && (x-a).abs() >= NODE && (x-b).abs() >= NODE;
        let mut at: Vec<f64> = Vec::new();
        for g in halves.iter().filter(|g| !degenerate(g)) {
            let e = &out[g.edge as usize];
            let (v0,v1) = if g.along { (e.v[0],e.v[1]) } else { (e.v[1],e.v[0]) };
            for (v,uv) in [(v0,g.from),(v1,g.to)] {
                let x = uv[along];
                if v == pole && (uv[1-along]-h.from[1-along]).abs() < NODE && inside(x) && at.iter().all(|&y| (x-y).abs() >= NODE) { at.push(x); }
            }
        }
        at.sort_by(|x,y| (x-a).abs().total_cmp(&(y-a).abs()));
        at
    };
    let mut any = false;
    let cut = halves.iter().flat_map(|h| {
        let at = if degenerate(h) { stops(h) } else { Vec::new() };
        if at.is_empty() { return vec![h.clone()] }
        any = true;
        let along = along_of(h);
        let mut ends = vec![h.from];
        ends.extend(at.iter().map(|&x| { let mut uv = h.from; uv[along] = x; uv }));
        ends.push(h.to);
        ends.windows(2).map(|w| {
            let (a,b) = if h.along { (w[0],w[1]) } else { (w[1],w[0]) };
            Half {edge:h.edge,along:h.along,pcurve:Pcurve::Line {a,b},from:w[0],to:w[1],pole:true}
        }).collect()
    }).collect();
    any.then_some(cut)
}

/// The parameter of a half's edge a fraction `s` of the way along the half.
fn param(h: &Half,out: &[WEdge],s: f64) -> f64 {
    let e = &out[h.edge as usize];
    if h.along { e.t[0]+(e.t[1]-e.t[0])*s } else { e.t[1]-(e.t[1]-e.t[0])*s }
}

/// The parameters a fraction `s` of the way along a half.
fn at(h: &Half,f: &Face,out: &[WEdge],pool: &Pool,s: f64) -> Uv {
    let (e,t) = (&out[h.edge as usize],param(h,out,s));
    uv_at(h,f,e,pool,t,|| e.point(t,pool))
}

/// The parameters a fraction `s` of the way along a half, and its point in space.
fn at_point(h: &Half,f: &Face,out: &[WEdge],pool: &Pool,s: f64) -> (Uv,V) { at_point_near(h,f,out,pool,s,[f64::NAN;2]) }

/// `at_point`, the inversion read beside `seed` where it is no NaN (`Outline::of`'s chord middle).
fn at_point_near(h: &Half,f: &Face,out: &[WEdge],pool: &Pool,s: f64,seed: Uv) -> (Uv,V) {
    let (e,t) = (&out[h.edge as usize],param(h,out,s));
    let p = e.point(t,pool);
    (uv_seeded(h,f,e,pool,t,|| p,seed),p)
}

/// The parameters of a half at its edge's parameter `t`, whose point in space is `p()` (asked
/// only where the half's curve in the parameters is the surface's inverse of it).
fn uv_at(h: &Half,f: &Face,e: &WEdge,pool: &Pool,t: f64,p: impl FnOnce() -> V) -> Uv { uv_seeded(h,f,e,pool,t,p,[f64::NAN;2]) }

/// `uv_at`, an inversion read beside `seed` where it is no NaN, else beside the line between the
/// half's ends' parameters.
fn uv_seeded(h: &Half,f: &Face,e: &WEdge,pool: &Pool,t: f64,p: impl FnOnce() -> V,seed: Uv) -> Uv {
    let a = if h.along { h.from } else { h.to };
    let b = if h.along { h.to } else { h.from };
    let frac = (t-e.t[0])/(e.t[1]-e.t[0]);
    let near = if seed[0].is_finite() && seed[1].is_finite() { seed } else { [a[0]+frac*(b[0]-a[0]),a[1]+frac*(b[1]-a[1])] };
    match h.pcurve {
        Pcurve::Line {..} => near,
        Pcurve::Curve(ref c) => { let p = c.point(t); [p[0],p[1]] }
        Pcurve::Inverse {..} => {
            let p = p();
            let invert = || {
                let mut uv = unwrap(f.surface.inverse_near(p,near),near,f.surface.periods());
                // (at a pole the chart collapses along one parameter, which the surface's inverse
                // leaves to its own choice — a sphere's `u` read there as 0 or 2π, whatever the half
                // arriving runs along: the half's own value there, as its ends record it, #962's 7. A
                // meridian through the pole along the seam's half-plane was drawn from 2π back to π
                // across the piece, and the piece read as a hole; at it within the edge's gap or its
                // ends' vertices' tolerance, `topo::near_pole`)
                let reach = e.gap.max(pool.tols[e.v[0] as usize]).max(pool.tols[e.v[1] as usize]);
                if let Some(k) = super::topo::near_pole(&f.surface,uv,reach) { uv[k] = near[k]; }
                uv
            };
            // (a closed form's parameters are read afresh, for less than a look among those kept)
            if matches!(f.surface,Surface::Plane(..) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) { return invert() }
            // (any other read once a point: an outline drawn finer halves the same fractions again,
            // and a piece's outline is drawn for each of its readings — the tumbling torus's tubes,
            // each point inverted onto a quintic net by Newton's method, #880 T1d)
            // (kept by the arrangement's pool, `tolerant::Inverted`: its faces stand where they
            // stand for as long as it lasts)
            let key = [f as *const Face as u64,p[0].to_bits(),p[1].to_bits(),p[2].to_bits(),near[0].to_bits(),near[1].to_bits()];
            pool.inverted.get(key,invert)
        }
    }
}

/// The face's parameters mirrored where it is reversed, so the material is always on the left.
fn oriented(f: &Face,uv: Uv) -> Uv { if f.reversed { [-uv[0],uv[1]] } else { uv } }

/// A cycle's signed area in its face's parameters, the material on its left (`topo::green_area`,
/// each half sampled by the fraction of its way; a straight one by its ends).
fn fine_area(cycle: &[Half],f: &Face,out: &[WEdge],pool: &Pool) -> f64 {
    super::topo::green_area(cycle.len(),&|i: usize| matches!(cycle[i].pcurve,Pcurve::Line {..}),
        &|i: usize,j: usize,n: usize| oriented(f,at(&cycle[i],f,out,pool,j as f64/n as f64)))
}

/// How near two ways at a node may be (radians, each read a ten-thousandth of its own half's length
/// along it) and be read again at one length by their curvature: two curves tangent there part by
/// as much as a step along an arc turns its chord, a ten-thousandth of the arc's angle.
const TANGENT_TIE: f64 = 1e-3;

/// **The nodes of a face's halves where its own outline passes a vertex twice within a node's
/// width** (#1104): two sides of a sheet leaving a corner along one another, a crossing of either
/// within the tolerance of both, is one vertex on each, the corner between them — and one node of
/// `NODE`, where the outline pinches off its own corner and two ways in have one way on. Each arrival
/// of the outline (the halves walked one way alone) at a node is joined to its nearest departure
/// there, each such pair a node of its own, and a cut's end is at the nearest of them. `ends` the
/// halves' nodes, read anew; none where the outline passes no node twice.
fn nodes_apart(halves: &[Half],nodes: &[(u32,Uv)],ends: &[(usize,usize)]) -> Option<Vec<(usize,usize)>> {
    let mut uses: BTreeMap<u32,usize> = BTreeMap::new();
    for h in halves { *uses.entry(h.edge).or_default() += 1; }
    let outline: Vec<usize> = (0..halves.len()).filter(|&i| uses[&halves[i].edge] == 1).collect();
    let off = |p: Uv,q: Uv| (p[0]-q[0]).dhypot(p[1]-q[1]);
    let mut apart = ends.to_vec();
    let mut next = nodes.len();
    for n in 0..nodes.len() {
        let mut into: Vec<usize> = outline.iter().copied().filter(|&i| ends[i].1 == n).collect();
        let mut from: Vec<usize> = outline.iter().copied().filter(|&i| ends[i].0 == n).collect();
        if into.len() < 2 || into.len() != from.len() { continue }
        let mut places: Vec<(usize,Uv)> = Vec::new();
        while let Some((_,x,y)) = (0..into.len()).flat_map(|x| (0..from.len()).map(move |y| (x,y)))
            .map(|(x,y)| (off(halves[into[x]].to,halves[from[y]].from),x,y)).min_by(|a,b| a.0.total_cmp(&b.0)) {
            let (i,j) = (into.swap_remove(x),from.swap_remove(y));
            let id = if places.is_empty() { n } else { next += 1; next-1 };
            (apart[i].1,apart[j].0) = (id,id);
            places.push((id,halves[i].to));
        }
        let nearest = |p: Uv| places.iter().min_by(|a,b| off(a.1,p).total_cmp(&off(b.1,p))).map_or(n,|x| x.0);
        for (i,h) in halves.iter().enumerate().filter(|(i,_)| !outline.contains(i)) {
            if ends[i].0 == n { apart[i].0 = nearest(h.from); }
            if ends[i].1 == n { apart[i].1 = nearest(h.to); }
        }
    }
    (next > nodes.len()).then_some(apart)
}

/// Where along a hole's halves its points are read against an outer cycle (`pieces_of_face`), its
/// middle first.
const PROBED: [f64;4] = [0.5,0.3,0.7,0.1];

/// The face split into pieces by its halves: each piece its outer cycle and its holes.
fn pieces_of_face(f: &Face,halves: &[Half],out: &[WEdge],loose: &[f64],pool: &Pool,tol: Tol) -> Result<Vec<Vec<Vec<Half>>>,KernelError> {
    // (an edge all within the tolerance of one point bounds nothing: a piece of a
    // curve within reach of a pole, inverted onto a surface whose parameters run round the pole — a
    // sheet's rim on a coincident face beside the turn's axis — spanning the pole's line in them)
    let point_like = |h: &Half| {
        let e = &out[h.edge as usize];
        let ends = e.v.map(|v| pool.pts[v as usize]);
        let EdgeCurve::Curve(c) = &e.curve else { return false };
        distance(ends[0],ends[1]) <= tol.both() && c.read_over(e.t,8).all(|p| distance(p,ends[0]) <= tol.length())
    };
    let kept: Vec<Half> = halves.iter().filter(|h| !point_like(h)).cloned().collect();
    let cut = poles_cut(f,&kept,out);
    let halves = cut.as_deref().unwrap_or(&kept);
    // nodes: a vertex at one place in the parameters (a seam's vertex is at two, a period apart; the
    // uses of one vertex otherwise agree only as well as their pcurves do, a fitted curve's end to
    // within its fit)
    let mut nodes: Vec<(u32,Uv)> = Vec::new();
    // each vertex's nodes, so a face of many edges finds one without reading every node (#589)
    let mut of_vertex: BTreeMap<u32,Vec<usize>> = BTreeMap::new();
    // (a half taken onto a loose edge's vertex, or a loose edge's own, ends on the face off that vertex by
    // up to the edge's gap: two are one node as far apart as both stand off it, read as lengths in
    // the parameters)
    let mut slack: Vec<f64> = Vec::new();
    // (`loose`: only where an edge ending there was measured off its faces, of this one's or another's —
    // the tool's face has none of its own: an exact body's corner is its nodes' width alone)
    let mut node_of = |v: u32,uv: Uv,off: f64| -> usize {
        let mine = of_vertex.entry(v).or_default();
        let apart = |i: usize| { let p: Uv = nodes[i].1; [(p[0]-uv[0]).abs(),(p[1]-uv[1]).abs()] };
        // (the node standing there before one within reach: where the face narrows to a point its vertex
        // has a node at each end of the point's row, no way apart in space)
        let there = mine.iter().find(|&&i| apart(i).iter().all(|&d| d < NODE));
        if let Some(&i) = there.or_else(|| mine.iter().find(|&&i| {
            let (p,d) = (nodes[i].1,apart(i));
            if off+slack[i] <= tol.flat() { return false }
            let within = off+slack[i]+tol.length();
            let (_,su,sv) = f.surface.d1(p);
            d[0]*norm(su) <= within && d[1]*norm(sv) <= within
        })) { slack[i] = slack[i].max(off); return i }
        nodes.push((v,uv));
        slack.push(off);
        mine.push(nodes.len()-1);
        nodes.len()-1
    };
    let ends: Vec<(usize,usize)> = halves.iter().map(|h| {
        let e = &out[h.edge as usize];
        let (v0,v1) = if h.along { (e.v[0],e.v[1]) } else { (e.v[1],e.v[0]) };
        let off = |v: u32,uv: Uv| match e.curve {
            EdgeCurve::Curve(_) if loose[v as usize] > 0. => distance(f.surface.point(uv),pool.pts[v as usize]),
            _ => 0.,
        };
        (node_of(v0,h.from,off(v0,h.from)),node_of(v1,h.to,off(v1,h.to)))
    }).collect();
    // each half's direction leaving its start and arriving at its end, as lengths, oriented, read a
    // part `s` of its way along it
    // (a pole's half runs along the parameter the pole collapses, its other held: its ends may
    // disagree in that one by a node's width, which the pole's vanishing rate along the first made
    // its whole way in space, a meridian's tied with it at the node, #996)
    // (`node`: read from there, not from the half's own end)
    let dir_from = |h: &Half,at_start: bool,s: f64,node: Option<Uv>| -> f64 {
        let (p,mut q) = if at_start { (h.from,at(h,f,out,pool,s)) } else { (h.to,at(h,f,out,pool,1.-s)) };
        let p = node.unwrap_or(p);
        if matches!(out[h.edge as usize].curve,EdgeCurve::Degenerate) {
            let along = if (h.to[0]-h.from[0]).abs() >= (h.to[1]-h.from[1]).abs() { 0 } else { 1 };
            q[1-along] = p[1-along];
        }
        // (the rates at the node, or at a pole (`topo::near_pole`), where the collapsed parameter's
        // rate is nothing, at the chord's middle: every way out of a pole reads square to it at the
        // pole itself, a curve leaving along the seam's meridian tied with that meridian at every
        // length, though it turns off it in the parameters as fast as it bends, Viviani's curve
        // through a ball's poles; any rates of one sign order the ways alike)
        let pole = super::topo::near_pole(&f.surface,p,tol.length()).is_some();
        let uv = if pole { [0.5*(p[0]+q[0]),0.5*(p[1]+q[1])] } else { p };
        let (_,su,sv) = f.surface.d1(uv);
        let (ku,kv) = (norm(su).max(part::LENGTH_NOUGHT),norm(sv).max(part::LENGTH_NOUGHT));
        let (p,q) = (oriented(f,p),oriented(f,q));
        ((q[1]-p[1])*kv).datan2((q[0]-p[0])*ku)
    };
    let dir_at = |h: &Half,at_start: bool,s: f64| dir_from(h,at_start,s,None);
    // each read first a ten-thousandth along it — or a fiftieth beside a fold (`NEAR_FOLD`, a
    // folded sheet's cuspidal edge, the fold point's path), where a point beside the node stands in
    // the parameters at the square root of its distance in space, and a curve's point a
    // ten-thousandth along it, inverted, read its way off by radians, 0.26 for −2.3 on the ring at
    // 65°. (Ways tied at a node are read again at one length, `way_at`, wherever they stand.)
    let first = |p: Uv| if f.surface.area_factor(p) < super::geom::NEAR_FOLD { 0.02 } else { FIRST };
    let mut leave: Vec<f64> = halves.iter().map(|h| dir_at(h,true,first(h.from))).collect();
    let mut arrive_back: Vec<f64> = halves.iter().map(|h| dir_at(h,false,first(h.to))).collect();
    // how far each of those first readings may be off: what a tolerance's lean turns a way by at the
    // length it was read at (a ten-thousandth of a short fitted half is far nearer its node than a
    // long one's: #880, the tapered thread's start pose had a cut 1.3e-3 long reach its corner
    // tangent to the face's own side, read 1.3e-7 along — where its fit's lean ruled — and 1e-3
    // along the side, the two a hair over `TANGENT_TIE` apart on the wrong side of each other, and
    // the walk took one way on from both)
    let lean = |h: &Half,at_start: bool,s: f64| -> f64 {
        let e = &out[h.edge as usize];
        // (a fitted curve's alone: an exact one's way is its own however near the node it is read —
        // a blend's parameter lines 1.6e-4 long, read 1.6e-8 along, leaned 24 radians and tied at
        // right angles — and beside a fold a way is read a fiftieth along, past where the
        // parameters stand at the square root of the way in space)
        let node = if at_start { h.from } else { h.to };
        if !matches!(e.curve,EdgeCurve::Curve(Curve::BSpline(_))) || f.surface.area_factor(node) < super::geom::NEAR_FOLD { return 0. }
        let (a,b) = if at_start { (0.,s) } else { (1.,1.-s) };
        tol.pad()/distance(e.point(param(h,out,a),pool),e.point(param(h,out,b),pool)).max(part::NOUGHT)
    };
    let lean_leave: Vec<f64> = halves.iter().map(|h| lean(h,true,first(h.from))).collect();
    let lean_back: Vec<f64> = halves.iter().map(|h| lean(h,false,first(h.to))).collect();
    // where two halves leave a node within rounding of one way (two curves tangent there), read
    // apart by how they turn: the chord's way at a step `δ` along a half is `θ₀ + κ δ/2`, so read at
    // `δ` and `2δ` of its own length it gives `κ`, and the two compared at one length (the shorter
    // step) part by their curvature. Read at a part of each one's own length alone, an arc five times
    // another's radius and five times its length leaves a point they touch at the same way to
    // rounding (#721: a drum at its end pose touching the cylinders its generators turn into)
    let length = |h: &Half| -> f64 {
        let e = &out[h.edge as usize];
        let pts: Vec<V> = (0..=8).map(|k| e.point(param(h,out,k as f64/8.),pool)).collect();
        pts.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>().max(part::NOUGHT)
    };
    // a half's way leaving its start (or arriving back at its end) read at the length `delta` along
    // it: its chord to the point that far from the node, the part of its way there found by halving.
    // A curve's parameter runs at no one speed, so no part of it stands for a length: a trace's
    // counts its points, which crowd where it sets out, and two probes a ten-thousandth and two of
    // its parameter along it stood within a millionth of the node, where their ways, extrapolated to
    // `delta`, read 80 radians (#791: the ball-end mill's pipe meeting its side's foot plane at the
    // touch helix, tangent there to the foot's rim)
    let way_from = |g: usize,at_start: bool,delta: f64,from: Option<Uv>| -> f64 {
        let h = &halves[g];
        let e = &out[h.edge as usize];
        let node = e.point(param(h,out,if at_start { 0. } else { 1. }),pool);
        let reach = |s: f64| distance(node,e.point(param(h,out,if at_start { s } else { 1.-s }),pool));
        // bracket the part, halved until short of `delta` or doubled until past it, and halved to
        // a millionth of it: a way read that far off its length turns by a millionth of what two
        // tied curves part by there
        let (mut lo,mut hi) = (0.,FIRST);
        if reach(hi) > delta {
            while hi > part::NOUGHT && reach(0.5*hi) > delta { hi *= 0.5 }
            lo = 0.5*hi;
        } else {
            while hi < 1. && reach(hi) < delta { lo = hi; hi = (2.*hi).min(1.) }
        }
        let (_,hi) = crate::util::roots::bisect(lo,hi,|a,b| 0.5*(a+b),|a,b| b-a > part::FINE*b,|m| reach(m) < delta);
        dir_from(h,at_start,hi,from)
    };
    // (at a node taken as far as a loose edge stands off it, the ends about it are apart by the gap: read
    // from the node, and past the gap (`CLEAR_OF`), nearer than which a way is the gap's and not the edge's)
    let way_at = |g: usize,at_start: bool,delta: f64| {
        let n = if at_start { ends[g].0 } else { ends[g].1 };
        if slack[n] <= tol.flat() { return way_from(g,at_start,delta,None) }
        way_from(g,at_start,delta.max(CLEAR_OF*slack[n]),Some(nodes[n].1))
    };
    for g in 0..halves.len() {
        if matches!(out[halves[g].edge as usize].curve,EdgeCurve::Degenerate) { continue }
        if slack[ends[g].0] > tol.flat() { leave[g] = way_at(g,true,0.) }
        if slack[ends[g].1] > tol.flat() { arrive_back[g] = way_at(g,false,0.) }
    }
    // **a spur that keeps the walk from closing bounds nothing**: an edge walked both ways in this
    // face to a node nothing else reaches — a strip's two sides leaving its point of birth tangent
    // within the tolerance, the start of one merged onto the other a little way along it, its first
    // stretch a dead end (#880 T1d: the tumbling cube's fan, born at a pinch point of its edge's
    // carried line) — is dropped, and the one it hung from reread, until none is left; read only
    // where the walk with them does not close (a slit, or a line two faces touch along, is walked
    // there and back as one, and kept)
    let mut dead = vec![false;halves.len()];
    loop {
        let mut degree = vec![0usize;nodes.len()];
        for (i,&(s,t)) in ends.iter().enumerate() { if !dead[i] { degree[s] += 1; degree[t] += 1 } }
        let mut pruned = false;
        for i in 0..halves.len() {
            if dead[i] { continue }
            // (its twin between the same two nodes the other way: a seam's two uses stand a period apart)
            let (s,t) = ends[i];
            let Some(j) = (0..halves.len()).find(|&j| j != i && !dead[j] && halves[j].edge == halves[i].edge && halves[j].along != halves[i].along
                && ends[j] == (t,s)) else { continue };
            // (its two halves the only ones at one of its ends)
            if s != t && (degree[s] == 2 || degree[t] == 2) {
                dead[i] = true;
                dead[j] = true;
                pruned = true;
            }
        }
        if !pruned { break }
    }
    let spurs = dead;
    let walk = |ends: &[(usize,usize)],dead: &[bool],forced: bool| -> Result<Vec<Vec<usize>>,KernelError> {
        let count = ends.iter().map(|e| e.0.max(e.1)+1).max().unwrap_or(0);
        let mut outgoing: Vec<Vec<usize>> = vec![Vec::new();count];
        for (i,&(s,_)) in ends.iter().enumerate() { if !dead[i] { outgoing[s].push(i); } }
        // At a two-in/two-out junction one interior cut has a
        // reverse use. It cannot return along itself, so its other
        // exit is reserved. The boundary must continue onto the cut,
        // even when their tangent directions are indistinguishable.
        let mut incoming = vec![0usize;count];
        for (i,&(_,t)) in ends.iter().enumerate() { if !dead[i] { incoming[t] += 1; } }
        let mut seen = dead.to_vec();
        let mut cycles: Vec<Vec<usize>> = Vec::new();
        for start in 0..halves.len() {
            if seen[start] { continue }
            let mut cycle = Vec::new();
            let mut h = start;
            loop {
                if seen[h] {
                    if h == start { break }
                    if super::debug() {
                        for (k,x) in halves.iter().enumerate() {
                            let e = &out[x.edge as usize];
                            eprintln!("pieces: half {k} edge {} ({}, vertices {:?} at {:?}) along {} nodes {:?} from {:?} to {:?} leave {:.4} back {:.4}, middle {:?}{} over {:?} on {}",
                                x.edge,e.curve.kind(),e.v,e.v.map(|v| pool.pts[v as usize]),
                                x.along,ends[k],x.from,x.to,leave[k],arrive_back[k],e.point(0.5*(e.t[0]+e.t[1]),pool),if cycle.contains(&k) { " (this cycle)" } else { "" },
                                e.t,match &e.curve { EdgeCurve::Curve(c) => format!("{c:?}").chars().take(260).collect::<String>(),_ => String::new() });
                        }
                    }
                    return Err(KernelError::failed(format!("a {}'s pieces do not close",f.surface.kind())))
                }
                seen[h] = true;
                cycle.push(h);
                // at the end node, the next half clockwise from the way back along this one
                let node = ends[h].1;
                let twin = |g: usize| halves[g].edge == halves[h].edge && halves[g].along != halves[h].along;
                let candidates: Vec<usize> = outgoing[node].iter().copied().filter(|&g| !(twin(g) && outgoing[node].len() > 1)).collect();
                if forced && incoming[node] == 2 && outgoing[node].len() == 2 && candidates.len() == 2 {
                    let cut = |g: usize| halves.iter().enumerate().any(|(i,b)| !dead[i]
                        && ends[i] == (ends[g].1,node) && b.edge == halves[g].edge && b.along != halves[g].along);
                    if let Some(g) = candidates.iter().copied().find(|&g| cut(g)) {
                        h = g;
                        continue
                    }
                }
                // where two of the ways here (the way back and those leaving) agree within rounding — two
                // curves tangent at the node — all are read at one length along each, by their curvature
                // (within the tie, or within what the two readings' leans may turn them by)
                let near = |x: f64,y: f64,lean: f64| { let d = (x-y).rem_euclid(TAU); let tie = TANGENT_TIE+lean; d <= tie || TAU-d <= tie };
                // (the halves tied, the way back's among them where it is: the length they are read at is a
                // ten-thousandth of the shortest of them, the scale they are drawn at — not of a short
                // half beside them, where a fitted curve's own small lean off tangent would rule)
                let back_tied = candidates.iter().any(|&g| near(leave[g],arrive_back[h],lean_leave[g]+lean_back[h]));
                let tied: Vec<usize> = candidates.iter().copied().filter(|&g| near(leave[g],arrive_back[h],lean_leave[g]+lean_back[h])
                    || candidates.iter().any(|&g2| g2 != g && near(leave[g],leave[g2],lean_leave[g]+lean_leave[g2]))).collect();
                let tangent = !tied.is_empty();
                // (read again at ten times the length while two still agree within what a tolerance's lean
                // turns a way by at that length, to a quarter of the shortest: a curve leaving the node like a
                // square root along another — a meeting reaching a sheet's corner tangent to its side, the
                // rod spun about a line through it — parts from it at a ten-thousandth of its length by less
                // than the parameters are read to, and a fit within the tolerance leans it either way)
                let (back,leaving): (f64,Vec<(usize,f64)>) = if tangent {
                    let shortest = tied.iter().chain(back_tied.then_some(&h)).map(|&g| length(&halves[g])).fold(f64::INFINITY,f64::min);
                    // (first at the length a tolerance's lean turns a way by the tie itself: nearer the
                    // node no reading can part two ways the tie holds as one, #942 F6)
                    let mut delta = (tol.pad()/TANGENT_TIE).min(0.25*shortest);
                    loop {
                        let back = way_at(h,false,delta);
                        let leaving: Vec<(usize,f64)> = candidates.iter().map(|&g| (g,way_at(g,true,delta))).collect();
                        let lean = tol.pad()/delta;
                        let same = |x: f64,y: f64| { let d = (x-y).rem_euclid(TAU); d <= lean || TAU-d <= lean };
                        let apart = leaving.iter().all(|&(g,w)| !same(w,back) && leaving.iter().all(|&(g2,w2)| g2 == g || !same(w,w2)));
                        if apart { break (back,leaving) }
                        if 10.*delta > 0.25*shortest {
                            // (two still one way to rounding are parallel, a hair apart, their ends
                            // here merged into one vertex: each read from its own end they never part,
                            // at any length. Read from the node they share, half way along the
                            // shortest, each turns to its own side, #976)
                            let one = |x: f64,y: f64| { let d = (x-y).rem_euclid(TAU); d.min(TAU-d) <= part::ALIGNED };
                            let (far,from) = (0.5*shortest,Some(nodes[node].1));
                            let alone = |me: Option<usize>,w: f64| !leaving.iter().map(|&(g,x)| (Some(g),x)).chain([(None,back)])
                                .any(|(g,x)| g != me && one(x,w));
                            break (if alone(None,back) { back } else { way_from(h,false,far,from) },
                                leaving.iter().map(|&(g,w)| (g,if alone(Some(g),w) { w } else { way_from(g,true,far,from) })).collect())
                        }
                        delta *= 10.;
                    }
                } else { (arrive_back[h],candidates.iter().map(|&g| (g,leave[g])).collect()) };
                if tangent && super::debug() { eprintln!("pieces tie at node {node} from half {h} (back {:.9} read {back:.9}): {:?}",arrive_back[h],
                    leaving.iter().map(|&(g,w)| (g,leave[g],w,length(&halves[g]))).collect::<Vec<_>>()); }
                // the clockwise turn from `back` to each leaving way, in (0, 2π]: the least
                let best = leaving.iter().map(|&(g,w)| {
                    let mut turn = back-w;
                    while turn <= part::PARALLEL { turn += TAU; }
                    while turn > TAU+part::PARALLEL { turn -= TAU; }
                    (turn,g)
                }).fold(None,|b: Option<(f64,usize)>,t| if b.is_none_or(|b| t.0 < b.0) { Some(t) } else { b });
                let Some((_,g)) = best else {
                    if super::debug() {
                        for (k,x) in halves.iter().enumerate() {
                            let e = &out[x.edge as usize];
                            eprintln!("pieces: half {k} edge {} ({}, vertices {:?} at {:?}) along {} nodes {:?} from {:?} to {:?}{}",
                                x.edge,match &e.curve { EdgeCurve::Curve(c) => c.kind(),_ => "degenerate" },e.v,e.v.map(|v| pool.pts[v as usize]),
                                x.along,ends[k],x.from,x.to,if k == h { " (arriving at the node no half leaves)" } else { "" });
                        }
                    }
                    return Err(KernelError::failed(format!("a {}'s pieces end nowhere",f.surface.kind())))
                };
                h = g;
            }
            cycles.push(cycle);
        }
        Ok(cycles)
    };
    // Only revisit a failed walk. Keep ordinary angular
    // ordering (including seam handling) whenever it closes.
    let trace = |forced| match walk(&ends,&vec![false;halves.len()],forced) {
        Err(_) if spurs.contains(&true) => {
            if super::debug() { eprintln!("pieces: the walk read again without its spurs") }
            walk(&ends,&spurs,forced)
        }
        r => r,
    };
    let cycles = match trace(false) {
        Err(_) => match trace(true) {
            // (a sheet's alone: an exact face's outline passing a point twice has its ends there one
            // place, and which goes with which their distances do not say)
            Err(e) if f.surface.sheet() => match nodes_apart(halves,&nodes,&ends) {
                Some(apart) => {
                    if super::debug() { eprintln!("pieces: the walk read again, its outline's corners within a node of each other apart") }
                    walk(&apart,&vec![false;halves.len()],false).map_err(|_| e)?
                }
                None => return Err(e),
            },
            r => r?,
        },
        r => r?,
    };
    // outer cycles turn counter-clockwise (the material on their left), holes clockwise
    let mut cycles: Vec<Vec<Half>> = cycles.iter().map(|c| c.iter().map(|&h| halves[h].clone()).collect()).collect();
    let bar = reading::bar(&cycles,out,pool);
    let drawn: Vec<Outline> = cycles.iter().map(|c| reading::outline(std::slice::from_ref(c),f,out,pool,bar)).collect();
    // each cycle's signed area, the material on its left: its outline's, where that stands clear of
    // what the outline's chords may miss along its whole length; else, a piece thinner than its
    // outline's sag (a cusp-thin strip between two curves tangent at its end), along its curves
    // sampled ever finer until the area settles (#735 A3: a sliver's side read exactly, not by a
    // drawing coarser than it is wide)
    let areas: Vec<f64> = drawn.iter().zip(&cycles).map(|(o,c)| {
        let area = if f.reversed { -o.area() } else { o.area() };
        let (mut uv_len,mut space_len) = (0.,0.);
        for l in o.loops() {
            for k in 0..l.len() {
                let (a,b) = (l[k],l[(k+1)%l.len()]);
                uv_len += (b[0]-a[0]).dhypot(b[1]-a[1]);
                space_len += distance(f.surface.point(a),f.surface.point(b));
            }
        }
        let sag_uv = o.sag()*if space_len > 0. { uv_len/space_len } else { 1. };
        if area.abs() > 4.*sag_uv*uv_len { area } else { fine_area(c,f,out,pool) }
    }).collect();
    let mut pieces: Vec<(usize,Vec<usize>)> = (0..cycles.len()).filter(|&i| areas[i] > 0.).map(|i| (i,vec![i])).collect();
    // (a face walked into one cycle is that cycle's piece, whatever its area reads: no face is a hole
    // alone, and one all but folded flat — a tube's corner beside a swallowtail's point, a thousandth
    // of its parameters, its inversions settling nowhere — reads its one cycle's area off by its
    // sign, #880 T1d)
    if pieces.is_empty() && cycles.len() == 1 {
        if super::debug() { eprintln!("pieces: a {}'s one cycle, its area read {:e}, taken whole",f.surface.kind(),areas[0]) }
        return Ok(vec![std::mem::take(&mut cycles)])
    }
    let face_area: f64 = areas.iter().filter(|&&a| a > 0.).sum();
    // what each outer cycle is read clear of without reading it (`reading::Clearing`), drawn the
    // first time a hole asks: a face cut by ten thousand drills has as many outer cycles as holes
    let mut clear: Vec<Option<reading::Clearing>> = (0..pieces.len()).map(|_| None).collect();
    for i in (0..cycles.len()).filter(|&i| areas[i] <= 0.) {
        // a hole goes in the smallest outer cycle holding a point of it, read against that cycle
        // (`reading::holds`). An outer cycle sharing one of its edges is on that edge's other
        // side, and is never its host.
        // (a point of it an outer cycle cannot read says nothing of it: another is asked. A spherical seat's
        // rim and the circle a ball a hundred tolerances larger cuts round it have their middles and ends
        // at one place, and the ring between them was given the face's outline for a host, #1956)
        let probes: Vec<(Uv,V)> = cycles[i].iter().filter(|h| matches!(out[h.edge as usize].curve,EdgeCurve::Curve(_)))
            .flat_map(|h| PROBED.map(|s| at_point(h,f,out,pool,s))).collect();
        if probes.is_empty() { return Err(KernelError::failed(format!("a {} has a hole of no curve",f.surface.kind()))) }
        let mut host: Option<usize> = None;
        for (k,(o,_)) in pieces.iter().enumerate() {
            if cycles[*o].iter().any(|h| cycles[i].iter().any(|g| g.edge == h.edge)) { continue }
            if clear[k].get_or_insert_with(|| reading::clearing(&cycles[*o],&drawn[*o],out,pool)).clears(probes[0]) { continue }
            let held = probes.iter().find_map(|&probe| reading::holds(std::slice::from_ref(&cycles[*o]),&drawn[*o],bar,f,out,pool,probe));
            if held == Some(true) && host.is_none_or(|h| areas[*o] < areas[pieces[h].0]) { host = Some(k); }
        }
        match host {
            Some(k) => pieces[k].1.push(i),
            // (a sliver no outer cycle holds, a millionth of the face's parameters — three faces of
            // other operands all but tangent at a corner of it, their meetings leaving the corner
            // within rounding of one way — bounds nothing)
            None if areas[i].abs() <= part::FINE*face_area => {}
            None => {
                if super::debug() {
                    for (k,c) in cycles.iter().enumerate() {
                        let kinds: Vec<&str> = c.iter().map(|h| match &out[h.edge as usize].curve { EdgeCurve::Curve(cv) => cv.kind(),_ => "degenerate" }).collect();
                        let uv: Vec<(u32,Uv,Uv,V,f64,f64)> = c.iter().map(|h| {
                            let e = &out[h.edge as usize];
                            let x = e.point(param(h,out,0.),pool);
                            let along = (0..16).map(|k| distance(e.point(param(h,out,k as f64/16.),pool),e.point(param(h,out,(k+1) as f64/16.),pool))).sum::<f64>();
                            (h.edge,h.from,h.to,x,distance(x,f.surface.point(h.from)),along)
                        }).collect();
                        eprintln!("pieces: cycle {k}, area {:.3e}, {kinds:?} along {uv:?}{}",areas[k],if k == i { " (the hole)" } else { "" });
                    }
                }
                return Err(KernelError::failed(format!("a {} has a hole in no piece",f.surface.kind())))
            }
        }
    }
    // each cycle is in one piece
    Ok(pieces.into_iter().map(|(_,cs)| cs.iter().map(|&c| std::mem::take(&mut cycles[c])).collect()).collect())
}

/// **Reading a point against cycles of halves**: the one way this module tells inside a face's
/// pieces from outside them. An outline (`query::Outline`) cuts a curved half's chords short of it
/// — a full circle in 24 chords by 0.86% of its radius, wider than a narrow strip beside it (a
/// turned rim chamfered by half a millimetre from 32 out, whose top's strip a middle of the outline
/// once put in the hole beside it) — so its winding is the cycles' only clear of every half by
/// twice its sag; nearer, the side of the nearest half's edge says, and nearer a vertex than that
/// nothing does. `Inner`, a point read inside a piece, is made nowhere else.
mod reading {
    use crate::util::fmath::Det;
    use super::{at,at_point_near,param,Half,Pool,WEdge};
    use super::super::geom::{hull,Uv,V};
    use super::super::query::{beside,Outline};
    use super::super::topo::nearest_within;
    use super::super::topo::Face;
    use crate::util::space::{cross,distance,dot,sub};

    /// How many times an outline is drawn again, each to a quarter of the last bar, while what it
    /// reads leaves the question open.
    const FINER: usize = 5;

    /// A point of a piece's face, in space, read inside the piece (`inside`).
    #[derive(Clone,Copy,Debug)]
    pub(super) struct Inner(V);

    impl Inner {
        pub(super) fn point(self) -> V { self.0 }
    }

    /// The bar cycles of halves are first drawn to: a hundredth of how far across they stand in
    /// space, read at their ends and middles (never under the pool's tolerance).
    pub(super) fn bar(cycles: &[Vec<Half>],out: &[WEdge],pool: &Pool) -> f64 {
        let (lo,hi) = hull(cycles.iter().flatten().flat_map(|h| [0.,0.5].map(|s| out[h.edge as usize].point(param(h,out,s),pool))));
        (if lo[0] <= hi[0] { distance(lo,hi)/100. } else { 0. }).max(pool.tol.length())
    }

    /// `bar`, then each a quarter of the last, `FINER` times, down to the pool's tolerance.
    fn finer(bar: f64,tol: f64) -> impl Iterator<Item=f64> {
        std::iter::successors(Some(bar),move |&b| (b > tol).then(|| (b/4.).max(tol))).take(FINER+1)
    }

    /// The outline of cycles of halves on `f`, drawn to `bar` (`Outline::of`).
    pub(super) fn outline(cycles: &[Vec<Half>],f: &Face,out: &[WEdge],pool: &Pool,bar: f64) -> Outline {
        Outline::of(&f.surface,bar,cycles.iter().map(|c| c.iter().map(|h| {
            let e = &out[h.edge as usize];
            (move |s: f64,seed: Uv| at_point_near(h,f,out,pool,s,seed),crate::query::run_marks(&e.curve,e.t,h.along,&h.pcurve),2.*e.gap)
        })))
    }

    /// Where `p`, at `uv` on `f`, stands against cycles of halves drawn as `outline`: `Some(true)`
    /// inside, by the outline's winding where the point is clear of every half by twice its sag,
    /// else by the side of the nearest half's edge (inside on the material's side of any use of
    /// it: a seam is used once each side); `None` within the pool's tolerance of a half, or where
    /// the nearest is a vertex or a pole nearer than that.
    pub(super) fn judged(cycles: &[Vec<Half>],outline: &Outline,f: &Face,out: &[WEdge],pool: &Pool,uv: Uv,p: V) -> Option<bool> {
        let mut near: Option<(f64,u32,f64)> = None;
        // (a half past where its side is read is as far as any other)
        let reach = pool.tol.length().max(2.*outline.sag());
        for h in cycles.iter().flatten() {
            let e = &out[h.edge as usize];
            let (t,d) = nearest_within(&e.curve,e.t,pool.pts[e.v[0] as usize],p,reach).unwrap_or((e.t[0],f64::INFINITY));
            if near.is_none_or(|(best,_,_)| d < best) { near = Some((d,h.edge,t)); }
        }
        let (d,edge,t) = near?;
        if d <= pool.tol.length() { return None }
        if d > 2.*outline.sag() { return Some(outline.winding(uv) != 0) }
        // (two uses of the edge at one place, walked either way, are a spur, not a seam (a seam's
        // stand a period apart): between them is no side, and they say nothing (#996: a cap's
        // crescent whose two sides the tolerance made one edge, walked out and back, read inside
        // beside it by the use whose side it was) — `side_of`)
        side_of(cycles,f,out,pool,edge,t,uv)
    }

    /// **What a cycle of halves is read clear of without being read**: its outline's box
    /// in the parameters, and its halves' edges' box in space (each curve's enclosure over its
    /// whole edge, `Curve::bounds`) grown by twice the outline's sag and the pool's tolerance.
    /// A point off the second is farther from every half than `judged` reads by its side, so
    /// `judged` reads it by the outline's winding, and a point off the first the outline winds
    /// about no times: `judged` would say it is outside, and is not asked.
    pub(super) struct Clearing { uv: [Uv;2],space: ([f64;3],[f64;3]) }

    impl Clearing {
        /// Whether `(uv, p)` is read outside the cycle as `judged` would read it.
        pub(super) fn clears(&self,(uv,p): (Uv,V)) -> bool {
            let off_uv = (0..2).any(|k| !(uv[k] >= self.uv[0][k] && uv[k] <= self.uv[1][k]));
            off_uv && (0..3).any(|k| !(p[k] >= self.space.0[k] && p[k] <= self.space.1[k]))
        }
    }

    /// The `Clearing` of `cycle`, drawn as `drawn`.
    pub(super) fn clearing(cycle: &[Half],drawn: &Outline,out: &[WEdge],pool: &Pool) -> Clearing {
        let mut uv = [[f64::INFINITY;2],[f64::NEG_INFINITY;2]];
        for q in drawn.loops().iter().flatten() {
            for k in 0..2 { uv[0][k] = uv[0][k].min(q[k]); uv[1][k] = uv[1][k].max(q[k]); }
        }
        let grow = 2.*drawn.sag()+pool.tol.length();
        let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        for h in cycle {
            let e = &out[h.edge as usize];
            let (a,b) = match &e.curve {
                super::EdgeCurve::Curve(c) => c.bounds(e.t),
                super::EdgeCurve::Degenerate => { let q = pool.pts[e.v[0] as usize]; (q,q) }
            };
            for k in 0..3 { lo[k] = lo[k].min(a[k]-grow); hi[k] = hi[k].max(b[k]+grow); }
        }
        Clearing {uv,space:(lo,hi)}
    }

    /// Whether cycles drawn as `drawn`, to `bar`, hold `(uv, p)` (`judged`), drawn finer while
    /// they leave it unread; `None` where they still do.
    pub(super) fn holds(cycles: &[Vec<Half>],drawn: &Outline,bar: f64,f: &Face,out: &[WEdge],pool: &Pool,(uv,p): (Uv,V)) -> Option<bool> {
        finer(bar,pool.tol.length()).enumerate().find_map(|(k,bar)| match k {
            0 => judged(cycles,drawn,f,out,pool,uv,p),
            _ => judged(cycles,&outline(cycles,f,out,pool,bar),f,out,pool,uv,p),
        })
    }

    /// Where along a level line's span across a piece its points are read (`inside`): its middle,
    /// then a point each side of it, for a piece the other solid touches along a line through
    /// every middle (a boss tangent to the face at its middle, #597).
    const ALONG: [f64;3] = [0.5,0.3,0.7];

    /// Points inside a piece, the best first: the middles of the spans level lines across its
    /// outline have inside it (`Outline::spans`), widest first, each read against the piece
    /// (`judged`) and given only where it is inside; drawn finer while none is. Then, read alike,
    /// the points off the middles (`ALONG`).
    pub(super) fn inside<'a>(piece: &'a [Vec<Half>],f: &'a Face,out: &'a [WEdge],pool: &'a Pool) -> impl Iterator<Item=Inner>+'a {
        // the first bar, read once, and the finest outline, drawn once for every pass that asks
        let first = bar(piece,out,pool);
        let finest: Finest = Default::default();
        let passes = {
            let finest = finest.clone();
            ALONG.into_iter().flat_map(move |at| along(piece,f,out,pool,at,first,finest.clone()))
        };
        passes.chain(beside_halves(piece,f,out,pool,first,finest))
    }

    /// Whether `uv` lies on the material's side of edge `edge` at its parameter `t` (any use of it
    /// by `cycles`: a seam is used once each side); `None` at either end.  Two uses at one place
    /// walked either way are a spur and say nothing, as `judged` reads them (#996).
    fn side_of(cycles: &[Vec<Half>],f: &Face,out: &[WEdge],pool: &Pool,edge: u32,t: f64,uv: Uv) -> Option<bool> {
        let e = &out[edge as usize];
        if t <= e.t[0] || t >= e.t[1] { return None }
        let ways: Vec<(Uv,Uv)> = cycles.iter().flatten().filter(|u| u.edge == edge).map(|u| {
            let s = if u.along { (t-e.t[0])/(e.t[1]-e.t[0]) } else { (e.t[1]-t)/(e.t[1]-e.t[0]) };
            let (a,b) = (at(u,f,out,pool,(s-crate::util::part::NUDGE).max(0.)),at(u,f,out,pool,(s+crate::util::part::NUDGE).min(1.)));
            (at(u,f,out,pool,s),[b[0]-a[0],b[1]-a[1]])
        }).collect();
        let spur = |i: usize| ways.iter().enumerate().any(|(j,w)| j != i
            && (w.0[0]-ways[i].0[0]).abs() < super::NODE && (w.0[1]-ways[i].0[1]).abs() < super::NODE
            && w.1[0]*ways[i].1[0]+w.1[1]*ways[i].1[1] < 0.);
        // (beside a pole a step in space is any part of a turn in the parameters, and a line's two sides
        // there are not its edge's: past an eighth of a turn from the edge, the side is read in space.
        // The cap a circle cuts from a ball, its rim some tolerances from the ball's pole, held a point a
        // quarter of a millimetre the other side of it, and the hole a second cap left was put in it, #1956)
        let round = |q: Uv| f.surface.periods()[0].is_some_and(|p| (super::super::topo::unwrap(uv,q,f.surface.periods())[0]-q[0]).abs() > p/8.);
        let uses = cycles.iter().flatten().filter(|u| u.edge == edge);
        Some(uses.zip(&ways).enumerate().filter(|&(i,_)| !spur(i)).any(|(_,(u,w))| match &e.curve {
            super::EdgeCurve::Curve(c) if round(w.0) => {
                let (x,d) = c.d1(t);
                let (_,su,sv) = f.surface.d1(w.0);
                let left = dot(cross(cross(su,sv),d),sub(f.surface.point(uv),x))*if u.along { 1. } else { -1. };
                (left > 0.) != f.reversed
            }
            _ => beside(f,w.0,w.1,uv),
        }))
    }

    /// The finest outline a piece's reading draws (`finer`'s last bar), shared by its passes.
    type Finest = std::rc::Rc<std::cell::OnceCell<std::rc::Rc<Outline>>>;

    /// The outline of `piece` drawn to `bar`, the finest one `finest` keeps drawn once.
    fn drawn_to(piece: &[Vec<Half>],f: &Face,out: &[WEdge],pool: &Pool,bar: f64,finest_bar: f64,finest: &Finest) -> std::rc::Rc<Outline> {
        if bar == finest_bar { finest.get_or_init(|| std::rc::Rc::new(outline(piece,f,out,pool,bar))).clone() }
        else { std::rc::Rc::new(outline(piece,f,out,pool,bar)) }
    }

    /// **A strip thinner than any outline it is drawn to has an inside all the same** (#996): from
    /// the middle of each curved half, steps square to it in the face's parameters, either way,
    /// from the first bar down to twice the pool's tolerance, each read against the halves
    /// (`judged`: within twice the outline's sag of them, by the side of the nearest). A piece
    /// whose two sides stand apart by more than the tolerance — a cap's ring between a turn's rim
    /// and a leg's 12 tolerances inside it, 308° long — has points read inside it so, where the
    /// spans of its outlines, drawn to a few ten-thousandths of the piece, had none, and it was
    /// dropped as a sliver while its two sides stayed two edges: the turn's face left hanging by
    /// its rim. A piece with no inside even so is a sliver.
    fn beside_halves<'a>(piece: &'a [Vec<Half>],f: &'a Face,out: &'a [WEdge],pool: &'a Pool,first: f64,finest: Finest) -> impl Iterator<Item=Inner>+'a {
        let finest_bar = finer(first,pool.tol.length()).last().unwrap_or(first);
        piece.iter().flatten().filter(|h| matches!(out[h.edge as usize].curve,super::EdgeCurve::Curve(_))).flat_map(move |h| {
            let finest = finest.clone();
            let (uv,p) = super::at_point(h,f,out,pool,0.5);
            let (a,b) = (at(h,f,out,pool,0.5-crate::util::part::NUDGE),at(h,f,out,pool,0.5+crate::util::part::NUDGE));
            let (du,dv) = (b[0]-a[0],b[1]-a[1]);
            let n = du.dhypot(dv);
            // the square to the half in the parameters, and how far in space a unit of it goes
            let across = if n > 0. { [-dv/n,du/n] } else { [0.,0.] };
            let eps = crate::util::part::NUDGE*(1.+uv[0].abs().max(uv[1].abs()));
            let speed = distance(f.surface.point([uv[0]+eps*across[0],uv[1]+eps*across[1]]),p)/eps;
            // (no step where the parameters move the point nowhere)
            let last = if speed > 0. { pool.tol.both() } else { f64::INFINITY };
            let steps = std::iter::successors(Some(first),|&d| Some(d/2.)).take_while(move |&d| d >= last);
            steps.flat_map(move |d| [1.,-1.].map(|k| d*k)).filter_map(move |d| {
                let q = [uv[0]+across[0]*d/speed,uv[1]+across[1]*d/speed];
                let x = f.surface.point(q);
                let drawn = drawn_to(piece,f,out,pool,finest_bar,finest_bar,&finest);
                (judged(piece,&drawn,f,out,pool,q,x) == Some(true)).then_some(Inner(x))
            }).take(1)
        })
    }

    /// The points `at` the way along the spans (`inside`), its outlines drawn from the first bar.
    fn along<'a>(piece: &'a [Vec<Half>],f: &'a Face,out: &'a [WEdge],pool: &'a Pool,at: f64,first: f64,finest: Finest) -> impl Iterator<Item=Inner>+'a {
        let finest_bar = finer(first,pool.tol.length()).last().unwrap_or(first);
        let mut bars = finer(first,pool.tol.length());
        let mut round: Option<(std::rc::Rc<Outline>,std::vec::IntoIter<Uv>)> = None;
        let mut any = false;
        std::iter::from_fn(move || loop {
            if let Some((drawn,queue)) = &mut round {
                for uv in queue.by_ref() {
                    let p = f.surface.point(uv);
                    if judged(piece,drawn,f,out,pool,uv,p) == Some(true) { any = true; return Some(Inner(p)) }
                }
                if any { return None }
            }
            let drawn = drawn_to(piece,f,out,pool,bars.next()?,finest_bar,&finest);
            let queue = drawn.spans(at).into_iter();
            round = Some((drawn,queue));
        })
    }
}

/// `solid` split by `sheets` (one or more open faces reaching past it on every side) to `tol`: its
/// cells, each a connected closed shell. The faces are split where they cross; the sheets' pieces
/// inside the solid are kept, both ways round; and at every edge the pieces meeting there are taken
/// in turn about it, each two neighbours bounding one cell by the sides that face the gap between
/// them. A cell holding a solid face's outside is the outside, left out; so is a shell every face of
/// which it holds by both sides — a sheet's piece inside a cell that parts nothing, a fin with no
/// edge on the cell's boundary (one an earlier sheet cut off already reaching it, #812): it bounds
/// nothing, and is no cell. A piece slit into a cell from its boundary is of the cell's shell.
pub fn split(solid: &Brep,sheets: &Brep,tol: f64) -> Result<Vec<Brep>,KernelError> {
    let tol = Tol::new(tol);
    // a sheet has no material side, but its faces are split as any face is, the material left of its
    // outer loop in its parameters: one handed over wound the other way is turned round
    let mut sheets = sheets.clone().edit();
    for fi in 0..sheets.faces().len() {
        let f = &sheets.faces()[fi];
        let Some(outer) = f.loops.first() else { continue };
        let area = sheets.loop_area(f,outer)*if f.reversed { -1. } else { 1. };
        if area < 0. { sheets.reverse_face_loops(FaceId::new(fi)); }
    }
    let sheets = sheets.finish();
    let sheets = &sheets;
    let clock = crate::util::clock::Instant::now();
    // touches laid as a Boolean lays them, and healed out of each cell as out of its result
    let Arranged {solids,located,pool,out,met,pieces,given,..} = arrange(&[solid,sheets],None,&[],tol)?;
    let laid: Vec<Option<u32>> = (0..out.len()).map(|e| met[e].then_some(e as u32)).collect();
    let arranged = clock.elapsed().as_secs_f64();
    let face_of = |i: usize,flip: bool| -> Face {
        let (s,fi,piece) = &pieces[i];
        piece_face(&solids[*s].faces()[*fi],piece,flip)
    };
    // the pieces kept: all the solid's, and the sheets' inside it
    let mut kept: Vec<usize> = Vec::new();
    for i in 0..pieces.len() {
        let (s,fi,piece) = &pieces[i];
        if *s == Side::A { kept.push(i); continue }
        let f = &solids[Side::B].faces()[*fi];
        let mut inner = reading::inside(piece,f,&out,&pool).map(|q| q.point()).peekable();
        // a piece with no inside bounds nothing: merged into its edge (#735 A3, as a Boolean's)
        let Some(&first) = inner.peek() else { continue };
        let place = inner.map(|p| located[Side::A].solid_place(p)).find(|&p| p != Place::On).unwrap_or(Place::On);
        if super::debug() {
            eprintln!("split: a piece of the sheet's {}: {place:?}, first read at {first:?} ({} loops)",f.surface.kind(),piece.len());
        }
        if place == Place::In { kept.push(i); }
    }
    if super::timing() {
        eprintln!("time: split: arranged {arranged:.2} s, the sheet's pieces placed {:.2} s",clock.elapsed().as_secs_f64()-arranged);
    }
    // the complex the kept pieces part the solid into (#735 A1): its shells, of which those a face
    // of the solid bounds from outside are the outside, left out, and each other a cell
    let faces: Vec<Face> = kept.iter().map(|&i| face_of(i,false)).collect();
    let origins: Vec<Vec<Origin>> = kept.iter().map(|&i| vec![Origin {operand:pieces[i].0.0,face:pieces[i].1,alike:true}]).collect();
    let (working,standing) = working_brep(&out,&pool,faces,given);
    let complex = Complex::new(working,origins,tol)?;
    let outside: std::collections::BTreeSet<usize> = kept.iter().enumerate().filter(|&(_,&i)| pieces[i].0 == Side::A)
        .map(|(f,_)| complex.shell_sides[f][1]).collect();
    if super::debug() {
        let mut all: Vec<(usize,usize,bool)> = vec![(0,0,false);complex.shells.len()];
        for (k,shell) in complex.shells.iter().enumerate() {
            for &(f,front) in shell {
                if pieces[kept[f]].0 == Side::A { all[k].0 += 1 } else { all[k].1 += 1 }
                if pieces[kept[f]].0 == Side::A && front { all[k].2 = true; }
            }
        }
        eprintln!("split: {} solid pieces, {} sheet pieces kept; classes (solid sides, sheet sides, outside): {:?}",
            kept.iter().filter(|&&i| pieces[i].0 == Side::A).count(),kept.iter().filter(|&&i| pieces[i].0 == Side::B).count(),all);
    }
    let mut cells = Vec::new();
    for (k,shell) in complex.shells.iter().enumerate() {
        if outside.contains(&k) || shell.iter().all(|&(f,front)| shell.contains(&(f,!front))) { continue }
        let own: Vec<usize> = shell.iter().filter(|&&(f,front)| !(front && pieces[kept[f]].0 == Side::A)).map(|&(f,_)| f).collect();
        let faces: Vec<Face> = shell.iter().filter(|&&(f,front)| !(front && pieces[kept[f]].0 == Side::A))
            .map(|&(f,front)| face_of(kept[f],front)).collect();
        let history: Vec<FaceSource> = own.iter().map(|&f| FaceSource::From {operand:pieces[kept[f]].0.0,face:FaceId::new(pieces[kept[f]].1)}).collect();
        cells.push(healed(&out,&pool,faces,history,&laid,&mut Known::default(),complex.b.given().to_vec(),&standing));
    }
    Ok(cells)
}

/// The box of parameters face `fi` of `b` reaches, as read along its edges (`Brep::parameters`).
pub fn face_parameters(b: &Brep,fi: usize) -> [[f64;2];2] { b.parameters(&b.faces()[fi],Margin::None) }

/// **Which of a sheet's parameters curve `c`'s own is** (#1013 T1, T3): `k` where `c`'s point at
/// each `t` is the net's at its `k`th parameter `t` (and some value of the other), over a stretch of
/// that parameter's domain, read at nine parameters to `tol`. A plane's cut along a level iso line
/// or along a row carried onto it (`ssi`) is exactly so, the other parameter constant or running.
/// The other is found at each by Gauss–Newton along it alone (`S_v`, or `S_u`, kept nonzero at a
/// fold of the net, where `S_u × S_v` vanishes with `S_u`, so a fold row the curve crosses is read
/// as well as any). None where `c` is no such curve of `surface`.
fn iso_parameter(c: &super::nurbs::BSpline,surface: &Surface,tol: Tol) -> Option<usize> {
    let Surface::BSpline(_,net) = surface else { return None };
    let [lo,hi] = c.domain();
    let dom = net.domain();
    let ts: Vec<(f64,V)> = (0..=8).map(|k| { let t = lo+(hi-lo)*k as f64/8.; (t,c.point(t)) }).collect();
    (0..2).find(|&k| {
        if lo < dom[k][0]-part::PARAM_NOUGHT || hi > dom[k][1]+part::PARAM_NOUGHT { return false }
        let [w0,w1] = dom[1-k];
        let mut w = 0.5*(w0+w1);
        ts.iter().all(|&(t,p)| {
            // the other parameter at `t`, from the last one's (the curve runs on, so it does too)
            let at = |w: f64| { let (q,su,sv) = if k == 0 { net.d1(t,w) } else { net.d1(w,t) }; (q,if k == 0 { sv } else { su }) };
            for _ in 0..32 {
                let (q,d) = at(w);
                let dd = crate::util::space::dot(d,d);
                if !(dd > 0.) { break }
                let step = crate::util::space::dot(crate::util::space::sub(p,q),d)/dd;
                let next = (w+step).clamp(w0,w1);
                if next == w { break }
                w = next;
            }
            distance(at(w).0,p) <= tol.length()
        })
    })
}

/// **Whether `p` stands off a bounded surface's patch**, on its continuation (`kept`'s reading): its
/// foot on the patch farther than what a patch is read to, a thousand tolerances; planes, quadrics
/// and tori run on without end, and stand off none. A sheet's or a loft's distance along the normal
/// at a foot clamped to its patch has zeros of its own past it, which a grid of seeds finds: a ring
/// along a spline's two tubes, a seed laid 1.0 off the other's patch was traced from and refused as
/// the two meeting at 0.19° (#942 T1d-ring).
fn off_patch(s: &super::geom::Surface,p: V,tol: Tol) -> bool { s.bounded() && distance(s.point(s.inverse(p)),p) > tol.near() }

/// Whether two surfaces stay within the reach an edge along the one is an edge along the other at
/// (`Tol::on_curve`, the reach their closed form reads a touch at) of one another all the way from
/// `p` to `q`: what lies between is no more than their touch.
fn touching_between(a: &super::geom::Surface,b: &super::geom::Surface,p: V,q: V,tol: Tol) -> bool {
    (0..=8).all(|i| { let x = crate::util::space::lerp(p,q,i as f64/8.); let on = a.point(a.inverse(x));
        distance(on,b.point(b.inverse(on))) <= tol.on_curve() })
}

/// Raw seeds only. All face-specific exclusions, edge seeds and tracing
/// are applied anew. An arrangement fixes the tolerance. Surface classes
/// may join nearly coincident sheets, so require the actual same nets.
#[derive(Default)]
struct SeedSearches {
    pairs: Vec<SeedPair>,
}
struct SeedPair {
    a: std::sync::Arc<crate::nurbs::Net>,
    b: std::sync::Arc<crate::nurbs::Net>,
    shared: Box3,
    interior: Option<Vec<V>>,
    grids: BTreeMap<(Side,usize),Vec<V>>,
}
impl SeedSearches {
    fn splines(&mut self,a: &std::sync::Arc<crate::nurbs::Net>,b: &std::sync::Arc<crate::nurbs::Net>,
        shared: Box3,face: (Side,usize),search: impl FnOnce() -> Option<Vec<V>>,grid: impl FnOnce() -> Vec<V>) -> Vec<V> {
        use std::sync::Arc;
        let index = self.pairs.iter().position(|p| Arc::ptr_eq(a,&p.a) && Arc::ptr_eq(b,&p.b) && shared == p.shared)
            .unwrap_or_else(|| {
                self.pairs.push(SeedPair {a:a.clone(),b:b.clone(),shared,interior:search(),grids:BTreeMap::new()});
                self.pairs.len()-1
            });
        let pair = &mut self.pairs[index];
        if let Some(seeds) = &pair.interior { return seeds.clone() }
        pair.grids.entry(face).or_insert_with(grid).clone()
    }
}

/// Number of intervals along each axis of the face's seed grid.
const GRID: usize = 24;
type Segments = [[[bool;2];GRID+1];GRID+1];

/// Grid segments on sheet `a` that could supply a seed on sheet `b`. Entry
/// `[i][j][k]` denotes the edge from (i,j) in the positive k direction.
/// A seed in the shared box must be within `pad` of the other patch (`off_patch`).
/// Thus its knot span meets that box and its padded Bézier hull overlaps at least
/// one of the other sheet's span boxes. Mark only the grid lines that actually
/// pass through such a span. A span entirely between grid lines needs no feet.
///
/// Use the grid's actual ticks, including ties at knots. If ticks in a closed
/// span have indices l..h (h exclusive), the segments meeting it start at
/// l-1 through h-1, clipped to the grid. This includes the segment containing
/// a span with no tick in it and both neighbours of a tick on the boundary.
pub fn seed_segments(a: &crate::nurbs::Net,b: &crate::nurbs::Net,ticks: &[[f64;GRID+1];2],shared: Box3,pad: f64) -> Segments {
    use crate::util::bvh::Bounds;
    // Net::d1 clamps to the domain, including at parameters just beyond a rim.
    // Clamp the ticks for the span lookup only. Clamping is monotone, so every
    // point evaluated between two ticks stays between their clamped values.
    let domain = a.domain();
    if !ticks.iter().all(|t| t.is_sorted() && t[0].is_finite() && t[GRID].is_finite()) {
        return [[[true;2];GRID+1];GRID+1]
    }
    let ticks = [0,1].map(|k| ticks[k].map(|x| x.clamp(domain[k][0],domain[k][1])));
    let (a,b) = (crate::nurbs::net_index(a),crate::nurbs::net_index(b));
    let mut edges = [[[false;2];GRID+1];GRID+1];
    // Allow for rounding in the span boxes and the points evaluated on the sheets.
    let grow = |bounds: Bounds<3>,r: f64| {
        let d: V = std::array::from_fn(|k| r+part::ROUNDED*(1.+bounds.lo[k].abs().max(bounds.hi[k].abs())));
        Bounds {lo:std::array::from_fn(|k| bounds.lo[k]-d[k]),hi:std::array::from_fn(|k| bounds.hi[k]+d[k])}
    };
    a.tree.query_box(grow(Bounds {lo:shared.0,hi:shared.1},0.),|s| {
        let [u,v] = [0,1].map(|k| {
            let [lo,hi] = a.spans[s][k];
            ticks[k].partition_point(|&x| x < lo)..ticks[k].partition_point(|&x| x <= hi)
        });
        if u.is_empty() && v.is_empty() { return }
        let mut possible = false;
        b.tree.query_box(grow(a.boxes[s],pad),|_| possible = true);
        if !possible { return }
        let along = |r: &std::ops::Range<usize>| r.start.saturating_sub(1)..r.end.min(GRID);
        for i in along(&u) { for j in v.clone() { edges[i][j][0] = true } }
        for i in u { for j in along(&v) { edges[i][j][1] = true } }
    });
    edges
}

/// Where a grid across face `fi` of `b`, in its parameters' box, crosses `other`: each grid line's
/// change of sign in `other`'s implicit found by false position, then pulled onto both surfaces by the
/// trace, each kept only on `other`'s patch (`off_patch`). Seeds for curves no edge crosses.
///
/// **Only where a seed may be kept** (`shared`, the two faces' box): the other's distance is read at
/// a grid point only where the point stands within its farthest neighbour's reach of that box — a
/// grid line crossing the other inside the box has both its ends so — and a line with an end not
/// read is no bracket. An exact sheet's distance is a search (`Surface::implicit`): the tapered
/// thread's fans, each wound a whole turn about the worm's axis, were read across all of it for a
/// meeting with a wall along a few degrees of it, 1 100 core-seconds of the arrangement's seeding.
fn grid_seeds(b: &Located,fi: usize,other: &super::geom::Surface,(blo,bhi): (V,V),tol: Tol) -> Vec<V> {
    const N: usize = GRID;
    let f = &b.b.faces()[fi];
    let ticks = b.parameters(fi).map(|[lo,hi]| std::array::from_fn(|i| lo+(hi-lo)*i as f64/N as f64));
    let at = |i: usize,j: usize| [ticks[0][i],ticks[1][j]];
    let edges = match (&f.surface,other) {
        (Surface::BSpline(_,a),Surface::BSpline(_,b)) => seed_segments(a,b,&ticks,(blo,bhi),tol.near()),
        _ => [[[true;2];N+1];N+1],
    };
    if !edges.iter().flatten().any(|e| e[0] || e[1]) { return Vec::new() }
    let active = |i: usize,j: usize| edges[i][j][0] || edges[i][j][1]
        || (i > 0 && edges[i-1][j][0]) || (j > 0 && edges[i][j-1][1]);
    let points: Vec<Vec<V>> = (0..=N).map(|i| (0..=N).map(|j| f.surface.point(at(i,j))).collect()).collect();
    let reach = |i: usize,j: usize| -> f64 {
        let mut r = 0f64;
        if i > 0 { r = r.max(distance(points[i][j],points[i-1][j])) }
        if i < N { r = r.max(distance(points[i][j],points[i+1][j])) }
        if j > 0 { r = r.max(distance(points[i][j],points[i][j-1])) }
        if j < N { r = r.max(distance(points[i][j],points[i][j+1])) }
        r
    };
    let near = |i: usize,j: usize| { let (p,r) = (points[i][j],reach(i,j)+tol.length()); (0..3).all(|k| p[k] >= blo[k]-r && p[k] <= bhi[k]+r) };
    let grid: Vec<Vec<f64>> = (0..=N).map(|i| (0..=N).map(|j| if active(i,j) && near(i,j) { other.implicit(points[i][j]) } else { f64::NAN }).collect()).collect();
    let mut seeds = Vec::new();
    // **each sign change settled by false position** (#1013): the root sought where the distance's
    // chord across the bracket crosses nothing, its weight at an end kept twice halved (Illinois),
    // a few readings where halving took a score — the crossed tori spent 20 s of their 30 s
    // seeding in halvings
    let mut root = |a: Uv,b: Uv,fa: f64,fb: f64| {
        let (mut a,mut b,mut fa,mut fb) = (a,b,fa,fb);
        // (the ends' weights, halved where one end is kept twice running)
        let (mut wa,mut wb,mut kept) = (fa,fb,0i8);
        for _ in 0..40 {
            // **a sign the other's distance changes by a jump is no crossing** (#942 T1d-tori): a
            // distance changes by no more than its points stand apart, so where it changes by more
            // the other's nearest foot leapt across, and nothing is seeded (the far side of a thin
            // tube's sheet, 0.03 off it either side of a seam, was seeded and traced from nothing);
            // read at every bracket, which a crossing's always passes, and a jump's fails at once
            if (fa-fb).abs() > 2.*distance(f.surface.point(a),f.surface.point(b))+tol.length() { return }
            let x = if wa != wb { (wa/(wa-wb)).clamp(1./64.,63./64.) } else { 0.5 };
            let m = [a[0]+(b[0]-a[0])*x,a[1]+(b[1]-a[1])*x];
            let p = f.surface.point(m);
            let fm = other.implicit(p);
            // (only on the other's patch, not its continuation, #942 T1d-ring: `off_patch`)
            if fm.abs() <= tol.length() {
                if !off_patch(other,p,tol) { seeds.push(p) }
                return
            }
            if (fm < 0.) == (fa < 0.) {
                (a,fa,wa) = (m,fm,fm);
                if kept == 1 { wb *= 0.5 }
                kept = 1;
            } else {
                (b,fb,wb) = (m,fm,fm);
                if kept == -1 { wa *= 0.5 }
                kept = -1;
            }
        }
    };
    let bracket = |x: f64,y: f64| !x.is_nan() && !y.is_nan() && (x < 0.) != (y < 0.);
    for i in 0..=N { for j in 0..=N {
        if i < N && edges[i][j][0] && bracket(grid[i][j],grid[i+1][j]) { root(at(i,j),at(i+1,j),grid[i][j],grid[i+1][j]); }
        if j < N && edges[i][j][1] && bracket(grid[i][j],grid[i][j+1]) { root(at(i,j),at(i,j+1),grid[i][j],grid[i][j+1]); }
    } }
    seeds
}

/// How many box pairs `separated_nets` reads before it leaves two sheets to the ordinary reader.
const SEPARATION_READINGS: usize = 256;
/// How many bisections deep `separated_nets` follows one box pair. Sheets that cross keep a box
/// pair meeting however small it is cut, and the search dives after it: past this depth (each
/// parameter of both sheets halved eight times) it is given up, not followed to the reading
/// budget. The teapot's separated sheets are proved apart by depth 15.
const SEPARATION_DEPTH: usize = 32;

/// Prove two spline sheets apart before searching for their meeting. A pair of
/// parameter boxes is discarded only when their outward-rounded enclosures stand farther
/// apart than `pad`. Otherwise bisect the parameter that most narrows what they share. Work is
/// bounded twice: `SEPARATION_READINGS` box pairs read in all, discarded ones counted too, and
/// `SEPARATION_DEPTH` bisections down any one. `false` proves nothing: a pair past either bound,
/// with an unbounded enclosure or no longer worth splitting is left to the ordinary
/// intersection algorithm.
pub fn separated_nets(a: &super::nurbs::Net,b: &super::nurbs::Net,pad: f64) -> bool {
    use super::enclose::Enclosed;
    let nets = [a,b];
    let ranges = [a.domain(),b.domain()];
    // each box pair with its depth and, of a half, the sheet halved: enclosed when it is read,
    // so that a search given up encloses nothing it leaves unread
    let mut pending = vec![(ranges,[a.enclose(ranges[0]),b.enclose(ranges[1])],0usize,None::<usize>)];
    for _ in 0..SEPARATION_READINGS {
        let Some((ranges,mut patches,depth,halved)) = pending.pop() else { return true };
        if let Some(s) = halved { patches[s] = nets[s].enclose(ranges[s]) }
        if !patches.iter().all(|p| p.proved && p.bounded()) { return false }
        let boxes = patches.map(|p| (p.at.map(|x| x.lo()),p.at.map(|x| x.hi())));
        if !overlap(&boxes[0],&boxes[1],pad) { continue }
        if depth == SEPARATION_DEPTH { return false }
        // how far each parameter carries its sheet along each axis, over its range
        let reach: [[V;2];2] = std::array::from_fn(|s| std::array::from_fn(|k| std::array::from_fn(|x|
            (ranges[s][k][1]-ranges[s][k][0])*patches[s].d[k][x].mag())));
        if reach.iter().flatten().flatten().all(|&r| r <= pad) { return false }
        // the boxes stand apart once they do along one axis: halve the parameter that can take
        // the most of what they share of one (`deep`, the padding in it) — all of it at best — and
        // of those the one of greatest reach, so that a parameter carrying its sheet only along
        // axes the boxes share more of than it reaches waits its turn
        let (lo,hi) = super::geom::common(boxes[0],boxes[1]);
        let greatest = |v: V| v.into_iter().fold(0f64,f64::max);
        let (s,k,..) = (0..2).flat_map(|s| (0..2).map(move |k| (s,k))).map(|(s,k)| {
            let r = reach[s][k];
            (s,k,greatest(std::array::from_fn(|x| (r[x]/(hi[x]-lo[x]+pad).max(f64::MIN_POSITIVE)).min(1.))),greatest(r))
        }).max_by(|a,b| a.2.total_cmp(&b.2).then(a.3.total_cmp(&b.3))).unwrap();
        let [lo,hi] = ranges[s][k];
        let mid = lo+(hi-lo)/2.;
        if mid == lo || mid == hi { return false }
        for interval in [[lo,mid],[mid,hi]] {
            let mut r = ranges;
            r[s][k] = interval;
            pending.push((r,patches,depth+1,Some(s)));
        }
    }
    false
}
