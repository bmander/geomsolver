//! **The contact's road over a smooth tool** (the general road's, `general`, where a face is no
//! plane or an edge no line): the contact at an instant read on each smooth piece of the tool, and
//! carried over the roll.
//!
//! Under a rigid motion the tool touches its sweep where its outward normal is square to the
//! instant's velocity, `g = n · v_s(x) = 0` (`general`). On a plane `g` is affine and the contact a
//! chord; on any other surface it is a curve, the zero set of `g` over the surface, and along a
//! curved edge `g` of either face has roots wherever they fall.
//!
//! **The tool read as smooth pieces** (`Smooth::read`): its faces joined across every edge that is
//! not sharp (`contacts::sharp_edges`) into **groups**, each read on one surface — its first face's,
//! carried on past that face's parameters, which every other face of the group is checked to lie on
//! (a B-rep parts one smooth surface into faces where it cannot run round a period, a thread's flank
//! each half turn; the parting is the B-rep's, not the surface's, and the contact runs across it
//! with no event). Its sharp edges are joined at every vertex where one runs on into the next
//! between the same two groups into **chains**: a thread's corner, a conical helix parted each half
//! turn, is one chain.
//!
//! **The contact at an instant** (`Smooth::contact`): on each group, the zero set of `g` over each of
//! its faces (`contacts::face_contact`), joined across the group's own seams into **curves**, each
//! from a root of `g` on a chain to another; along each chain, the roots of either group's `g`, and
//! its **stretches**, where the two groups' `g` differ in sign (L2's rule: the sharp edge bounds the
//! sweep there), each from a root or an end of the chain to another. A curve's end on a chain is
//! the root of its group's `g` there, so a curve and a stretch meeting at a root share that end.
mod tangency;
pub use tangency::Event;
use tangency::{Plan,Strip};

use crate::geom::{Surface,Uv};
use crate::query::Located;
use crate::topo::{Brep,EdgeCurve,FaceId,VertexId};
use crate::trajectory::Twist;
use crate::util::space::{add,distance,dot,norm,scale,sub};
use super::closed::Unbuilt;
use super::trim::Reach;
use crate::trajectory::Trajectory;
use std::f64::consts::TAU;

type V = [f64;3];

/// A smooth piece of the tool: its faces, all on its first face's surface carried on (`Smooth::read`).
#[derive(Clone,Debug)]
pub struct Group {
    pub faces: Vec<usize>,
    /// Per face of the group, the parameters on the group's surface of the face's middle: where a
    /// foot on the group's surface of a point of that face is sought from.
    pub seeds: Vec<Uv>,
}

/// A run of sharp edges, each running on into the next at a vertex between the same two groups:
/// each edge and whether it is walked against its own direction, and the groups either side.
#[derive(Clone,Debug)]
pub struct Chain { pub edges: Vec<(usize,bool)>,pub groups: [usize;2] }

/// Where along a chain: the edge's place in the chain and the fraction of the way along it, walked
/// the chain's way.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Along { pub at: usize,pub t: f64 }

impl Along {
    /// The place read as one number, increasing along the chain.
    pub fn number(&self) -> f64 { self.at as f64+self.t }

    /// The place `x` read as one number (`number`), on a chain of `n` edges.
    pub fn of(x: f64,n: usize) -> Along { let at = (x.floor().max(0.) as usize).min(n-1); Along {at,t:x-at as f64} }
}

/// How an end of a piece of the contact stands.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum End {
    /// On chain `chain`, where group `group`'s `g` vanishes.
    Root { chain: usize,group: usize,along: Along },
    /// At an end of chain `chain` (its first if `last` is false).
    Tip { chain: usize,last: bool },
}

/// A piece of the contact at an instant.
#[derive(Clone,Debug)]
pub enum Piece {
    /// A curve on group `group`, its points and their parameters on the group's surface in order,
    /// from its first end to its second.
    Curve { group: usize,points: Vec<V>,uv: Vec<Uv>,ends: [End;2] },
    /// A stretch of chain `chain`, from its first end to its second, the chain's way.
    Stretch { chain: usize,ends: [End;2] },
}

/// The tool read as smooth pieces (see the module).
pub struct Smooth<'a> {
    pub brep: &'a Brep,
    pub located: Located<'a>,
    pub groups: Vec<Group>,
    /// Per face, its group and its place in it.
    pub of_face: Vec<(usize,usize)>,
    pub chains: Vec<Chain>,
    /// Per edge, the chain it is in and its place there, where it is sharp.
    pub of_edge: Vec<Option<(usize,usize)>>,
    /// Per sharp edge, its two faces.
    pub sides: Vec<Option<[usize;2]>>,
    /// Per chain, its places read at `CHAIN_LOOKS` an edge: each its number, its point, and each of
    /// its two groups' outward normal there (`Chain::groups`' order) — the tool's own, so read once.
    pub places: Vec<Vec<(f64,V,[Option<V>;2])>>,
    /// Per chain, its length from its start to each of its vertices (`Smooth::arc`).
    pub lengths: Vec<Vec<f64>>,
    pub tol: f64,
    /// **Whether a contact curve is held whole where it passes over an edge** (`tangency`), on its
    /// group's surface past its faces: a root of the group's `g` it passes over then no root lost.
    pub over: bool,
}

/// How near a point a foot on a group's surface stands to be the point's, as a part of the tool's
/// size: the group's faces lie on its surface to the kernel's own reading.
const ON_GROUP: f64 = 1e-9;

/// **The foot of `p` on `s` from `seed`**, its parameters carried on past the surface's own box (a
/// face's surface read past the face, its group's other faces): Gauss–Newton on `|S(u, v) − p|²`,
/// each step halved while it does not bring the foot nearer. The foot and its distance.
pub fn foot(s: &Surface,p: V,seed: Uv) -> (Uv,f64) {
    let mut uv = seed;
    let mut d = distance(s.point(uv),p);
    for _ in 0..40 {
        let (q,su,sv) = s.d1(uv);
        let r = sub(p,q);
        let (a,b,c) = (dot(su,su),dot(su,sv),dot(sv,sv));
        let (x,y) = (dot(su,r),dot(sv,r));
        let det = a*c-b*b;
        if !(det.abs() > 0.) { break }
        let mut step = [(c*x-b*y)/det,(a*y-b*x)/det];
        let mut moved = false;
        for _ in 0..30 {
            let next = [uv[0]+step[0],uv[1]+step[1]];
            let e = distance(s.point(next),p);
            if e < d { uv = next; d = e; moved = true; break }
            step = scale2(step,0.5);
        }
        if !moved || norm([step[0],step[1],0.]) <= 1e-15*(1.+uv[0].abs()+uv[1].abs()) { break }
    }
    (uv,d)
}

fn scale2(x: [f64;2],k: f64) -> [f64;2] { [x[0]*k,x[1]*k] }

impl<'a> Smooth<'a> {
    /// **The tool read as smooth pieces** (see the module): refused where a group's face does not lie
    /// on the group's surface carried on (two surfaces meeting tangentially, not one surface parted).
    pub fn read(brep: &'a Brep,tol: f64) -> Result<Smooth<'a>,Unbuilt> {
        let located = Located::new(brep,tol);
        let sharp = super::contacts::sharp_edges(brep).map_err(|at| Unbuilt::Curved {at})?;
        let uses = brep.uses();
        let nf = brep.faces().len();
        // the groups: faces joined across each edge two of them share that is not sharp
        let mut joined = crate::util::union_find::UnionFind::new(nf);
        let mut seams: Vec<(usize,usize,usize)> = Vec::new();
        for (e,edge) in brep.edges().iter().enumerate() {
            if matches!(edge.curve,EdgeCurve::Degenerate) || sharp.iter().any(|x| x.0 == e) { continue }
            let [x1,x2] = &uses[e][..] else { continue };
            let (f1,f2) = (x1.face.index(),x2.face.index());
            if f1 == f2 { continue }
            seams.push((e,f1,f2));
            joined.union(f1,f2);
        }
        // (numbered in the order of their first faces)
        let (label,count) = joined.labels();
        let mut groups: Vec<Group> = (0..count).map(|_| Group {faces:Vec::new(),seeds:Vec::new()}).collect();
        let mut of_face = vec![(0,0);nf];
        for (f,&g) in label.iter().enumerate() {
            of_face[f] = (g,groups[g].faces.len());
            groups[g].faces.push(f);
        }
        let size = brep.size().max(1e-300);
        // each group's faces' middles on its surface: from the first face's own, walked across the
        // seams in turn — along the face already read from its middle to the seam's middle, then
        // along the next from there to its middle, each step's foot sought from the last
        let middle_uv = |f: usize| -> Uv { let [lo,hi] = located.parameter_box(f); [0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])] };
        for g in 0..groups.len() {
            let first = groups[g].faces[0];
            let s = &brep.faces()[first].surface;
            let mut seeds: Vec<Option<Uv>> = vec![None;groups[g].faces.len()];
            seeds[0] = Some(middle_uv(first));
            let mut changed = true;
            while changed {
                changed = false;
                for &(e,f1,f2) in &seams {
                    if of_face[f1].0 != g { continue }
                    for (from,to) in [(f1,f2),(f2,f1)] {
                        let (Some(start),None) = (seeds[of_face[from].1],seeds[of_face[to].1]) else { continue };
                        let edge = &brep.edges()[e];
                        let mid = edge.point(0.5*(edge.t[0]+edge.t[1]),&brep.vertices());
                        let walk = |f: usize,a: Uv,b: Uv| -> Vec<V> { (0..=16).map(|k| {
                            let x = k as f64/16.;
                            brep.faces()[f].surface.point([a[0]+(b[0]-a[0])*x,a[1]+(b[1]-a[1])*x])
                        }).collect() };
                        let (mf,mt) = (middle_uv(from),middle_uv(to));
                        let (sf,st) = (located.uv(from,mid),located.uv(to,mid));
                        let mut uv = start;
                        let mut worst = 0f64;
                        for p in walk(from,mf,sf).into_iter().chain(walk(to,st,mt)) {
                            let (next,d) = foot(s,p,uv);
                            uv = next;
                            worst = worst.max(d);
                        }
                        if worst > ON_GROUP*size.max(1.)*1e3 {
                            return Err(Unbuilt::Curved {at:mid})
                        }
                        seeds[of_face[to].1] = Some(uv);
                        changed = true;
                    }
                }
            }
            groups[g].seeds = seeds.into_iter().map(|x| x.unwrap_or([0.;2])).collect();
        }
        // the chains: sharp edges joined at each vertex where exactly one other sharp edge between
        // the same two groups meets it
        let mut sides: Vec<Option<[usize;2]>> = vec![None;brep.edges().len()];
        for &(e,fs) in &sharp { sides[e] = Some(fs) }
        let pair = |e: usize| -> Option<[usize;2]> { sides[e].map(|[a,b]| { let (x,y) = (of_face[a].0,of_face[b].0); [x.min(y),x.max(y)] }) };
        let next_at = |e: usize,v: VertexId| -> Option<usize> {
            let p = pair(e)?;
            let others: Vec<usize> = (0..brep.edges().len()).filter(|&o| o != e && pair(o) == Some(p) && brep.edges()[o].v.contains(&v)).collect();
            if others.len() == 1 { Some(others[0]) } else { None }
        };
        let mut of_edge: Vec<Option<(usize,usize)>> = vec![None;brep.edges().len()];
        let mut chains: Vec<Chain> = Vec::new();
        for &(e0,_) in &sharp {
            if of_edge[e0].is_some() { continue }
            // walk back to the chain's start (or round a closed one)
            let (mut e,mut rev) = (e0,false);
            loop {
                let v = brep.edges()[e].v[if rev { 1 } else { 0 }];
                let Some(prev) = next_at(e,v) else { break };
                if prev == e0 { break }
                rev = brep.edges()[prev].v[0] == v;
                e = prev;
            }
            let start = (e,rev);
            let mut edges = vec![start];
            let (mut e,mut rev) = start;
            loop {
                let v = brep.edges()[e].v[if rev { 0 } else { 1 }];
                let Some(next) = next_at(e,v) else { break };
                if next == start.0 { break }
                rev = brep.edges()[next].v[1] == v;
                e = next;
                edges.push((e,rev));
            }
            let c = chains.len();
            for (k,&(x,_)) in edges.iter().enumerate() { of_edge[x] = Some((c,k)) }
            chains.push(Chain {groups:pair(e0).unwrap(),edges});
        }
        let mut read = Smooth {brep,located,groups,of_face,chains,of_edge,sides,places:Vec::new(),lengths:Vec::new(),tol,over:false};
        read.lengths = (0..read.chains.len()).map(|c| {
            let mut out = vec![0.];
            for i in 0..read.chains[c].edges.len() { out.push(out[i]+read.edge_length(c,i,1.)) }
            out
        }).collect();
        read.places = (0..read.chains.len()).map(|c| {
            let n = read.chains[c].edges.len();
            let looks = CHAIN_LOOKS*n;
            crate::util::par::indices(looks+1,|i| {
                let x = n as f64*i as f64/looks as f64;
                let at = Along::of(x,n);
                let p = read.chain_point(c,at);
                let (e,_) = read.chains[c].edges[at.at];
                let normals = read.chains[c].groups.map(|g| read.sides[e].and_then(|fs| fs.into_iter().find(|&f| read.of_face[f].0 == g))
                    .and_then(|f| read.located.outward(f,p)));
                (x,p,normals)
            })
        }).collect();
        Ok(read)
    }

    /// The point of chain `c` at `at`.
    pub fn chain_point(&self,c: usize,at: Along) -> V {
        let (e,rev) = self.chains[c].edges[at.at];
        let edge = &self.brep.edges()[e];
        let t = if rev { 1.-at.t } else { at.t };
        edge.point(edge.t[0]+(edge.t[1]-edge.t[0])*t,&self.brep.vertices())
    }

    /// The speed of chain `c`'s edge `i` walked by its fraction `t` (the chain's way).
    fn edge_speed(&self,c: usize,i: usize,t: f64) -> f64 {
        let (e,rev) = self.chains[c].edges[i];
        let edge = &self.brep.edges()[e];
        let EdgeCurve::Curve(curve) = &edge.curve else { return 0. };
        let t = if rev { 1.-t } else { t };
        norm(curve.d1(edge.t[0]+(edge.t[1]-edge.t[0])*t).1)*(edge.t[1]-edge.t[0]).abs()
    }

    /// The length of chain `c`'s edge `i` from its start (the chain's way) to its fraction `t`:
    /// Gauss–Legendre over eight parts.
    fn edge_length(&self,c: usize,i: usize,t: f64) -> f64 {
        const PARTS: usize = 8;
        let h = t/PARTS as f64;
        (0..PARTS).map(|k| crate::util::quadrature::GAUSS8.iter()
            .map(|&(x,wt)| wt*self.edge_speed(c,i,h*(k as f64+0.5*(x+1.)))).sum::<f64>()*0.5*h).sum()
    }

    /// **The length along chain `c` from its start to the number `x`**: walked by it a stretch's
    /// wall runs smooth across the chain's vertices, where the speed of its edges' fractions jumps
    /// (`Smooth::along`).
    pub fn arc(&self,c: usize,x: f64) -> f64 {
        let at = Along::of(x,self.chains[c].edges.len());
        self.lengths[c][at.at]+self.edge_length(c,at.at,at.t)
    }

    /// **The number along chain `c` its length `s` from its start reaches** (`Smooth::arc`
    /// inverted): within its edge by Newton's steps kept to a bracket.
    pub fn at_arc(&self,c: usize,s: f64) -> f64 {
        let l = &self.lengths[c];
        let n = l.len()-1;
        let i = l[1..n].partition_point(|&x| x <= s);
        let target = s-l[i];
        let (mut lo,mut hi) = (0.,1.);
        let mut t = if l[i+1] > l[i] { (target/(l[i+1]-l[i])).clamp(0.,1.) } else { 0. };
        for _ in 0..60 {
            let f = self.edge_length(c,i,t)-target;
            if f.abs() <= 1e-15*l[n].max(1.) { break }
            if f > 0. { hi = t } else { lo = t }
            let v = self.edge_speed(c,i,t);
            let step = if v > 0. { t-f/v } else { f64::NAN };
            t = if step > lo && step < hi { step } else { 0.5*(lo+hi) };
        }
        i as f64+t
    }

    /// Group `g`'s `g = n · v` at `p` of its face `f` (`p` on it): `f`'s outward normal there.
    fn g_on_face(&self,f: usize,p: V,w: &Twist) -> Option<f64> {
        let n = self.located.outward(f,p)?;
        Some(dot(n,w.velocity(p)))
    }

    /// **The roots along chain `c` of each of its two groups' `g`**, in order along it: each edge
    /// isolated where the edge has an enclosure. The older, periodic smooth
    /// road also accepts tools without enclosures. Only there, keep its
    /// sampled reading. The strip road propagates a failed isolation.
    pub fn roots(&self,c: usize,w: &Twist,looks: usize) -> Vec<(usize,Along)> {
        if let Ok(roots) = self.certified_roots(c,w) { return roots }
        let mut out = Vec::new();
        for (k,&(e,_)) in self.chains[c].edges.iter().enumerate() {
            let fs = self.sides[e].expect("a chain's edge is sharp");
            for f in fs {
                let group = self.of_face[f].0;
                let g = |t: f64| self.g_on_face(f,self.chain_point(c,Along {at:k,t}),w);
                let mut last: Option<(f64,f64)> = None;
                for i in 0..=looks {
                    let t = i as f64/looks as f64;
                    let Some(v) = g(t) else { last = None; continue };
                    if let Some((a,ga)) = last {
                        if (ga < 0.) != (v < 0.) && !(ga == 0. && v == 0.) {
                            let r = crate::util::roots::bracketed_root(&g,a,ga,t,v,1e-14);
                            out.push((group,Along {at:k,t:r}));
                        }
                    }
                    last = Some((t,v));
                }
            }
        }
        out.sort_by(|x,y| x.1.number().total_cmp(&y.1.number()));
        out
    }

    /// **The stretches of chain `c` in contact under `w`**: where its two groups' `g` differ in sign,
    /// each from a root or an end of the chain to the next.
    pub fn stretches(&self,c: usize,w: &Twist,roots: &[(usize,Along)]) -> Vec<Piece> {
        let chain = &self.chains[c];
        let sign = |at: Along| -> Option<bool> {
            let (e,_) = chain.edges[at.at];
            let [f1,f2] = self.sides[e]?;
            let p = self.chain_point(c,at);
            Some(self.g_on_face(f1,p,w)?*self.g_on_face(f2,p,w)? < 0.)
        };
        let last = Along {at:chain.edges.len()-1,t:1.};
        let mut cuts: Vec<(Along,End)> = vec![(Along {at:0,t:0.},End::Tip {chain:c,last:false})];
        cuts.extend(roots.iter().map(|&(group,along)| (along,End::Root {chain:c,group,along})));
        cuts.push((last,End::Tip {chain:c,last:true}));
        let mut out = Vec::new();
        let mut run: Option<End> = None;
        for k in 0..cuts.len()-1 {
            let (a,b) = (cuts[k].0.number(),cuts[k+1].0.number());
            if !(b > a) { continue }
            let m = 0.5*(a+b);
            let at = Along::of(m,chain.edges.len());
            let inside = sign(at).unwrap_or(false);
            match (inside,run) {
                (true,None) => run = Some(cuts[k].1),
                (false,Some(first)) => { out.push(Piece::Stretch {chain:c,ends:[first,cuts[k].1]}); run = None }
                _ => {}
            }
        }
        if let Some(first) = run { out.push(Piece::Stretch {chain:c,ends:[first,cuts[cuts.len()-1].1]}) }
        out
    }

    /// **The contact under body twist `w`** (see the module), its faces read on grids of `cells`
    /// each way at least: refused where a face's contact branches or reaches a pole, or a curve's
    /// end is on no chain.
    pub fn contact(&self,w: &Twist,cells: usize,looks: usize) -> Result<Vec<Piece>,Unbuilt> {
        let roots: Vec<Vec<(usize,Along)>> = (0..self.chains.len()).map(|c| self.roots(c,w,looks)).collect();
        let mut out: Vec<Piece> = Vec::new();
        for c in 0..self.chains.len() { out.extend(self.stretches(c,w,&roots[c])) }
        let tol = self.tol;
        // the root nearest `p` of group `g`'s `g` on a chain bounding face `f`
        let root_at = |f: usize,g: usize,p: V| -> Option<End> {
            let mut best: Option<(f64,End)> = None;
            for (c,rs) in roots.iter().enumerate() {
                if !self.chains[c].groups.contains(&g) { continue }
                for &(group,along) in rs {
                    if group != g { continue }
                    let (e,_) = self.chains[c].edges[along.at];
                    if !self.sides[e].is_some_and(|s| s.contains(&f)) { continue }
                    let d = distance(self.chain_point(c,along),p);
                    if best.is_none_or(|b| d < b.0) { best = Some((d,End::Root {chain:c,group,along})) }
                }
            }
            best.filter(|b| b.0 <= 1e3*tol).map(|b| b.1)
        };
        for (g,group) in self.groups.iter().enumerate() {
            let s = &self.brep.faces()[group.faces[0]].surface;
            // each face's pieces, their points' feet on the group's surface
            let mut pieces: Vec<(usize,Vec<V>,Vec<Uv>,[super::contacts::End;2])> = Vec::new();
            for (k,&f) in group.faces.iter().enumerate() {
                let super::contacts::Contact::Pieces(found) = super::contacts::face_contact(self.brep,&self.located,f,w,tol,cells) else {
                    return Err(Unbuilt::failed(format!("a face of the tool in contact all over at an instant (face {f})")))
                };
                for p in found {
                    if p.closed { return Err(Unbuilt::Curved {at:p.points[0]}) }
                    let mut uv = group.seeds[k];
                    // (from the face's middle to the piece's first point, along the face)
                    let [lo,hi] = self.located.parameter_box(f);
                    let mid = [0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])];
                    for j in 1..=16 {
                        let x = j as f64/16.;
                        let q = self.brep.faces()[f].surface.point([mid[0]+(p.uv[0][0]-mid[0])*x,mid[1]+(p.uv[0][1]-mid[1])*x]);
                        uv = foot(s,q,uv).0;
                    }
                    let mut uvs = Vec::with_capacity(p.points.len());
                    for &q in &p.points { uv = foot(s,q,uv).0; uvs.push(uv) }
                    pieces.push((f,p.points,uvs,p.ends));
                }
            }
            // joined across the group's seams: an end on the face's boundary at another's end
            let n = pieces.len();
            let mut used = vec![false;n];
            let near = |a: V,b: V| distance(a,b) <= 1e2*tol;
            let first = |i: usize| pieces[i].1[0];
            let last = |i: usize| *pieces[i].1.last().unwrap();
            for i in 0..n {
                if used[i] { continue }
                used[i] = true;
                let (mut pts,mut uvs) = (pieces[i].1.clone(),pieces[i].2.clone());
                let (mut f_first,mut f_last) = (pieces[i].0,pieces[i].0);
                // run on from the last end, then back from the first
                loop {
                    let Some(j) = (0..n).find(|&j| !used[j] && (near(first(j),*pts.last().unwrap()) || near(last(j),*pts.last().unwrap()))) else { break };
                    used[j] = true;
                    let (mut p2,mut u2) = (pieces[j].1.clone(),pieces[j].2.clone());
                    if !near(p2[0],*pts.last().unwrap()) { p2.reverse(); u2.reverse() }
                    pts.extend_from_slice(&p2[1..]);
                    uvs.extend_from_slice(&u2[1..]);
                    f_last = pieces[j].0;
                }
                loop {
                    let Some(j) = (0..n).find(|&j| !used[j] && (near(first(j),pts[0]) || near(last(j),pts[0]))) else { break };
                    used[j] = true;
                    let (mut p2,mut u2) = (pieces[j].1.clone(),pieces[j].2.clone());
                    if !near(*p2.last().unwrap(),pts[0]) { p2.reverse(); u2.reverse() }
                    p2.pop(); u2.pop();
                    p2.extend(pts); u2.extend(uvs);
                    (pts,uvs) = (p2,u2);
                    f_first = pieces[j].0;
                }
                let a = root_at(f_first,g,pts[0]).ok_or(Unbuilt::Curved {at:pts[0]})?;
                let b = root_at(f_last,g,*pts.last().unwrap()).ok_or(Unbuilt::Curved {at:*pts.last().unwrap()})?;
                out.push(Piece::Curve {group:g,points:pts,uv:uvs,ends:[a,b]});
            }
        }
        Ok(out)
    }
}

/// **How far along from `a` to `b` the point `x` stands**: `|x − a| / (|x − a| + |x − b|)`, nought at
/// `a` and one at `b`, its levels the spheres of Apollonius about them. A contact curve's place by
/// it: a curve from root to root is met once by each sphere where it leaves the one and nears the
/// other, as it does beside a sharp edge it meets aslant — where read by its chord's projection
/// instead it ran a fifty-thousandth past its end's square and back (the spiroid's flank).
pub fn fraction(x: V,a: V,b: V) -> f64 {
    let (da,db) = (distance(x,a),distance(x,b));
    if da+db > 0. { da/(da+db) } else { 0.5 }
}

/// The gradient of `fraction` at `x`, none at `a` or `b`.
fn fraction_gradient(x: V,a: V,b: V) -> Option<V> {
    let (da,db) = (distance(x,a),distance(x,b));
    if !(da > 0. && db > 0.) { return None }
    let k = 1./((da+db)*(da+db));
    Some(sub(scale(sub(x,a),db/da*k),scale(sub(x,b),da/db*k)))
}

/// How many points within each contact curve a tracked instant holds (`State`), at even fractions of
/// the way along it (`fraction`): where each is sought from at the next.
pub const HELD: usize = 7;

/// How many times the middle step a curve's held points may take one step from the next by
/// (`Smooth::threaded`): beyond, two of them stand on two branches.
const SPREAD_STEP: f64 = 3.;

/// How many places along each edge of a chain its two groups' `g` is read at, for roots the
/// tracking holds none of (`Smooth::advance`).
const CHAIN_LOOKS: usize = 64;

/// A root of a group's `g` along a chain, tracked: its place as one number (`Along::number`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Root { pub chain: usize,pub group: usize,pub x: f64 }

/// An end of a tracked piece: a root (by its place in `State::roots`), or a chain's end.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Tie { Root(usize),Tip { chain: usize,last: bool } }

/// A tracked piece of the contact: a curve on a group, its points at the fractions `w = i/(HELD+1)`
/// of its chord from its first end's root to its second's, or a stretch of a chain.
#[derive(Clone,Debug,PartialEq)]
pub enum Held { Curve { group: usize,ends: [usize;2],uv: Vec<Uv> },Stretch { chain: usize,ends: [Tie;2] } }

/// **The contact at an instant, held so the next instant's is found from it** (`Smooth::advance`):
/// its roots along the chains and its pieces, each alive until it could not be followed.
#[derive(Clone,Debug)]
pub struct State { pub roots: Vec<Root>,pub pieces: Vec<Held>,pub alive: Vec<bool> }

impl<'a> Smooth<'a> {
    /// The vertices chain `c` starts and ends at, walked the chain's way.
    pub(crate) fn chain_ends(&self,c: usize) -> [crate::topo::VertexId;2] {
        let ch = &self.chains[c].edges;
        let (e0,r0) = ch[0];
        let (e1,r1) = ch[ch.len()-1];
        [self.brep.edges()[e0].v[if r0 { 1 } else { 0 }],self.brep.edges()[e1].v[if r1 { 0 } else { 1 }]]
    }

    /// The point of chain `c` at the number `x`.
    pub fn chain_at(&self,c: usize,x: f64) -> V { self.chain_point(c,Along::of(x,self.chains[c].edges.len())) }

    /// Group `group`'s `g` at the number `x` along chain `c`: its face there's outward normal.
    pub fn chain_g(&self,c: usize,group: usize,x: f64,w: &Twist) -> Option<f64> {
        let at = Along::of(x,self.chains[c].edges.len());
        let (e,_) = self.chains[c].edges[at.at];
        let f = self.sides[e]?.into_iter().find(|&f| self.of_face[f].0 == group)?;
        self.g_on_face(f,self.chain_point(c,at),w)
    }

    /// **The root of `group`'s `g` along chain `c` nearest `x0`**: read out either way from it, the
    /// step doubling from a thousandth of an edge to half of one, the first change of sign closed
    /// on by halving. None where there is none so near: the root has met another, or run off the
    /// chain.
    pub fn root_near(&self,c: usize,group: usize,x0: f64,w: &Twist) -> Option<f64> {
        self.root_between(c,group,x0,w,[0.,self.chains[c].edges.len() as f64])
    }

    /// **The root of `group`'s `g` along chain `c` nearest `x0`, within `within`** (`root_near`):
    /// where the tracking holds other roots of the group on the chain, each sought no farther than
    /// half way to its neighbours, so a root that ran off the chain or met another is lost, not
    /// taken for its neighbour.
    pub fn root_between(&self,c: usize,group: usize,x0: f64,w: &Twist,within: [f64;2]) -> Option<f64> {
        let n = self.chains[c].edges.len() as f64;
        let g = |x: f64| self.chain_g(c,group,x,w);
        let g0 = g(x0)?;
        if g0 == 0. { return Some(x0) }
        let mut d = 1e-3;
        let (mut lo,mut hi) = (x0,x0);
        let (mut glo,mut ghi) = (g0,g0);
        while d <= 0.5 {
            for side in [-1.,1.] {
                let (from,gf) = if side < 0. { (lo,glo) } else { (hi,ghi) };
                let to = (x0+side*d).clamp(within[0].max(0.),within[1].min(n));
                if to == from { continue }
                let Some(gt) = g(to) else { continue };
                if (gt < 0.) != (gf < 0.) {
                    let (a,ga,b,gb) = if side < 0. { (to,gt,from,gf) } else { (from,gf,to,gt) };
                    return Some(crate::util::roots::bracketed_root(&g,a,ga,b,gb,1e-15*n))
                }
                if side < 0. { lo = to; glo = gt } else { hi = to; ghi = gt }
            }
            d *= 2.;
        }
        None
    }

    /// The group's surface, its parameters' steps for differences, and its size: what a curve on
    /// it is solved on.
    fn group_surface(&self,group: usize) -> (&Surface,[f64;2]) {
        let f = self.groups[group].faces[0];
        let [lo,hi] = self.located.parameter_box(f);
        (&self.brep.faces()[f].surface,[1e-7*(hi[0]-lo[0]).max(1e-300),1e-7*(hi[1]-lo[1]).max(1e-300)])
    }

    /// **The point of a contact curve on `group` at the fraction `frac` of the way from `a` to `b`**,
    /// the way read as `φ = |x − a| / (|x − a| + |x − b|)` (`fraction`): `g = 0` and `φ = frac`
    /// solved by Newton from `seed`, each step halved while it does not lessen the residual. None
    /// where it does not settle.
    pub fn on_curve(&self,group: usize,w: &Twist,a: V,b: V,frac: f64,seed: Uv) -> Option<Uv> {
        let ab = distance(a,b);
        if !(ab > 0.) { return None }
        // (the fraction read from points to their rounding: on a curve short beside the size of its
        // place, no nearer than that rounding over its length)
        let settled = 1e-11f64.max(1e-13*(1.+norm(a))/ab);
        let scale_g = norm(w.velocity(a)).max(norm(w.omega)*ab).max(1e-300);
        self.met(group,w,&|x| fraction(x,a,b)-frac,&|x| fraction_gradient(x,a,b),[scale_g,settled],seed)
    }

    /// **The point of a contact curve on `group` in the plane across the chord from `a` to `b`** at
    /// `frac` of the way along it: `g = 0` and `(x − a) · d = frac |b − a|`, `d` the chord's way,
    /// solved as `on_curve`'s fraction is. A plane across a stretch of the curve meets it wherever
    /// the stretch stands on the curve, where the fraction between two ends is met twice beside one
    /// of them (the curve run on past it). The distance is read against the size of its place and
    /// not the chord's length, so however short the chord its rounding hides none of `g`. None where
    /// it does not settle.
    fn across_chord(&self,group: usize,w: &Twist,a: V,b: V,frac: f64,seed: Uv) -> Option<Uv> {
        let ab = distance(a,b);
        if !(ab > 0.) { return None }
        let size = 1.+norm(a);
        let way = scale(sub(b,a),1./(ab*size));
        let scale_g = norm(w.velocity(a)).max(norm(w.omega)*ab).max(1e-300);
        self.met(group,w,&|x| dot(sub(x,a),way)-frac*ab/size,&|_| Some(way),[scale_g,1e-11],seed)
    }

    /// The point of `group`'s surface where the contact (`g = 0`, read against `scale_g`) meets a
    /// level of space nought there (`level`, its gradient `rate`): Newton from `seed`, each step
    /// halved while it does not lessen the residual. None where it does not settle within `settled`.
    fn met(&self,group: usize,w: &Twist,level: &dyn Fn(V) -> f64,rate: &dyn Fn(V) -> Option<V>,[scale_g,settled]: [f64;2],seed: Uv) -> Option<Uv> {
        let (s,h) = self.group_surface(group);
        let residual = |uv: Uv| -> Option<([f64;2],V,V,V)> {
            let (x,su,sv) = s.d1(uv);
            Some(([s.normal_velocity(uv,w)?,level(x)],x,su,sv))
        };
        let size = |r: [f64;2]| (r[0]/scale_g).abs().max(r[1].abs());
        let mut uv = seed;
        let (mut r,mut x,mut su,mut sv) = residual(uv)?;
        for _ in 0..40 {
            if size(r) <= 1e-14 { return Some(uv) }
            let gr = super::contacts::gradient(s,w,uv,h)?;
            let dphi = rate(x)?;
            let (j21,j22) = (dot(su,dphi),dot(sv,dphi));
            let det = gr[0]*j22-gr[1]*j21;
            if !(det.abs() > 0.) { return None }
            let step = [(r[0]*j22-gr[1]*r[1])/det,(gr[0]*r[1]-j21*r[0])/det];
            let mut k = 1.;
            let mut moved = false;
            for _ in 0..20 {
                let next = [uv[0]-k*step[0],uv[1]-k*step[1]];
                if let Some((rn,xn,sun,svn)) = residual(next) {
                    if size(rn) < size(r) { uv = next; (r,x,su,sv) = (rn,xn,sun,svn); moved = true; break }
                }
                k *= 0.5;
            }
            if !moved { return (size(r) <= settled).then_some(uv) }
        }
        (size(r) <= settled).then_some(uv)
    }

    /// **A curve's held points, on the one curve from `a` to `b`** (`advance`, `followed`): each
    /// sought from where it was may land on another branch of the contact beside its end — a
    /// flank's contact hooking near the crest, its neighbour's a hair away — and then the points
    /// no longer run along one curve, a step from one to the next standing several times the
    /// others. So read: and where they do not, read again by walking the curve from `a` in steps
    /// of a sixty-fourth of the way, each point sought from the one before; and where that is lost
    /// too, by walking to each point not found from the nearest that was, on its own curve. None
    /// where that does not run either.
    ///
    /// (A point's search from where it stood can creep: its first whole step passes the point, the
    /// halved ones each lessen the residual by little, and its steps run out a step from a curve
    /// smooth all along. The worm offset 29 mm lost one point of seven so, the one nearest an end, at
    /// an instant its sheet was read at only once it was fitted, and its cut was refused.)
    fn threaded(&self,group: usize,w: &Twist,a: V,b: V,held: Vec<Option<Uv>>,seed: Uv) -> Option<Vec<Uv>> {
        let s = self.group_surface(group).0;
        let even = |uv: &[Uv]| -> bool {
            let pts: Vec<V> = std::iter::once(a).chain(uv.iter().map(|&u| s.point(u))).chain(std::iter::once(b)).collect();
            let mut steps: Vec<f64> = pts.windows(2).map(|x| distance(x[0],x[1])).collect();
            let most = steps.iter().copied().fold(0.,f64::max);
            steps.sort_by(f64::total_cmp);
            // (a point farther from an end than the ends are apart read against the group's faces)
            let ab = distance(a,b);
            // (a curve held whole over an edge stands off its faces past it: one met on the curve run
            // on past an end comes back to that end the way it went)
            if self.over { return most <= SPREAD_STEP*steps[steps.len()/2] && pts.windows(3).all(|x| dot(sub(x[1],x[0]),sub(x[2],x[1])) > 0.) }
            most <= SPREAD_STEP*steps[steps.len()/2]
                && pts[1..pts.len()-1].iter().all(|&x| distance(x,a).max(distance(x,b)) <= ab || self.on_group(group,x))
        };
        let n = held.len();
        let found: Vec<(usize,Uv)> = held.iter().enumerate().filter_map(|(i,&u)| Some((i,u?))).collect();
        let held: Vec<Uv> = found.iter().map(|x| x.1).collect();
        if held.len() == n && even(&held) { return Some(held) }
        const WALK: usize = 64;
        let walked = || -> Option<Vec<Uv>> {
            // (from the chord's point a step from `a`: at `a` itself the fraction has no gradient)
            let (mut at,_) = foot(s,crate::util::space::add(a,scale(sub(b,a),1./WALK as f64)),seed);
            let mut out = Vec::with_capacity(n);
            for k in 1..WALK {
                let f = k as f64/WALK as f64;
                at = self.on_curve(group,w,a,b,f,at)?;
                if (k*(n+1))%WALK == 0 { out.push(at) }
            }
            (out.len() == n && even(&out)).then_some(out)
        };
        let regained = || -> Option<Vec<Uv>> {
            if found.len() == n { return None }
            let out = (0..n).map(|i| {
                let &(j,mut at) = found.iter().min_by_key(|x| x.0.abs_diff(i))?;
                let steps = i.abs_diff(j)*WALK.div_ceil(n+1);
                let place = |k: usize| (k+1) as f64/(n+1) as f64;
                for k in 1..=steps {
                    at = self.on_curve(group,w,a,b,place(j)+(place(i)-place(j))*(k as f64/steps as f64),at)?;
                }
                Some(at)
            }).collect::<Option<Vec<_>>>()?;
            even(&out).then_some(out)
        };
        walked().or_else(regained)
    }

    /// **Whether `x`, a point of group `group`'s surface, stands on one of its faces** — not on the
    /// surface's extension past them: a near-straight contact curve's fraction (`fraction`) is met a
    /// second time on the curve run on past an end, as far past it as the point sought is short of it.
    pub fn on_group(&self,group: usize,x: V) -> bool {
        let near = self.tol.max(1e-9*self.brep.size());
        self.groups[group].faces.iter().any(|&f| self.located.face_gap(f,x) <= near && self.located.face_place(f,x) != crate::query::Place::Out)
    }

    /// **Where the sweep folds at a point of the contact** (`general`'s `Tool::fold`, on a curved
    /// face): `F″`, the second rate by the roll of the signed distance of a fixed point from the
    /// tool, read at the tool's point `x` of group `group` at `uv` where it touches (`n · v = 0`),
    /// under twist `w` turning at `dw` (the body twist's rate). The point's place in the tool moves
    /// by `ẋ = −v(x)`, so its distance runs on at `−n · v` and turns at
    /// `F″ = II(v, v) − n · (v₀′ + ω′ × x) + n · (ω × v(x))`, `II` the surface's second form with `n`
    /// outward — nought on a plane, where this is `general`'s. Where `F″ < 0` the tool at its own
    /// neighbouring instants holds the point inside: the wall the contact sweeps there is its sheet
    /// past its fold, buried, and bounds nothing. None where the normal is not defined.
    pub fn second_rate(&self,group: usize,uv: Uv,w: &Twist,dw: &Twist) -> Option<f64> {
        let outward = if self.brep.faces()[self.groups[group].faces[0]].reversed { -1. } else { 1. };
        second_rate(self.group_surface(group).0,uv,w,dw).map(|(f,_)| outward*f)
    }

    /// **How a followed curve stands to its fold** (`second_rate`, `Folding`): read at its ends and
    /// held points, `F″` within `FOLD_ROUNDING` of the terms it is made of read as nought.
    pub fn folding(&self,f: &Followed,w: &Twist,dw: &Twist) -> Result<Folding,Unbuilt> {
        let Followed::Curve {group,ends,uv,..} = f else { return Ok(Folding::Real) };
        let s = self.group_surface(*group).0;
        let unread = || Unbuilt::failed("the fold of a contact curve not read");
        let at = |u: Uv| -> Result<f64,Unbuilt> { self.second_rate(*group,u,w,dw).ok_or_else(unread) };
        let (ua,_) = foot(s,ends[0],uv[0]);
        let (ub,_) = foot(s,ends[1],uv[uv.len()-1]);
        let values: Vec<f64> = std::iter::once(ua).chain(uv.iter().copied()).chain(std::iter::once(ub)).map(at).collect::<Result<_,_>>()?;
        let x = s.point(uv[uv.len()/2]);
        let least = FOLD_ROUNDING*(norm(w.omega)*norm(w.velocity(x))+norm(w.omega).powi(2)*norm(x)+norm(dw.omega)*norm(x)+norm(dw.v0)+1e-300);
        let sign = |v: f64| if v < -least { -1 } else { 1 };
        let changes: Vec<usize> = values.windows(2).enumerate().filter(|(_,x)| sign(x[0]) != sign(x[1])).map(|(i,_)| i).collect();
        Ok(match (changes.as_slice(),sign(values[0])) {
            ([],1) => Folding::Real,
            ([],_) => Folding::Buried,
            ([_],-1) => Folding::Folded(0),
            ([_],_) => Folding::Folded(1),
            _ => Folding::Mixed,
        })
    }

    /// **A followed curve clipped at its fold** (`folding`'s `Folded(end)`): its end `end` moved to
    /// the point between where `F″` changes sign, the root of `F″` by false position between the
    /// two points of the curve either side of it (`across_chord`: not by the fraction between the
    /// curve's ends, met twice beside one of them, where a fold stands as it leaves the curve), and
    /// its held points read again from there to its other end.
    pub fn clipped(&self,f: Followed,end: usize,w: &Twist,dw: &Twist) -> Result<Followed,Unbuilt> {
        let Followed::Curve {group,ends,uv,on} = f else { return Ok(f) };
        let lost = || Unbuilt::failed("the fold of a contact curve not found");
        let n = uv.len();
        let rate = |u: Uv| self.second_rate(group,u,w,dw).ok_or_else(lost);
        // (the held points' fractions and `F″` there, the ends' with them)
        let s = self.group_surface(group).0;
        let (ua,_) = foot(s,ends[0],uv[0]);
        let (ub,_) = foot(s,ends[1],uv[n-1]);
        let at: Vec<(f64,Uv)> = std::iter::once((0.,ua)).chain(uv.iter().enumerate().map(|(i,&u)| ((i+1) as f64/(n+1) as f64,u)))
            .chain(std::iter::once((1.,ub))).collect();
        let values: Vec<f64> = at.iter().map(|&(_,u)| rate(u)).collect::<Result<_,_>>()?;
        let at_uv = |k: usize| at[k].1;
        // (none, its fold at its root within the rounding of the instant the fold enters or leaves
        // it, `candidates`' bands: the whole curve)
        let Some(k) = values.windows(2).position(|x| (x[0] < 0.) != (x[1] < 0.)) else {
            let most = values.iter().fold(0f64,|m,v| m.max(v.abs()));
            let at = values[if end == 0 { 0 } else { values.len()-1 }];
            if at >= -1e-4*most { return Ok(Followed::Curve {group,ends,uv,on}) }
            // (or at its other end, past which it is buried: the curve shrunk to that end, the
            // wall's row a point where it pinches)
            let (k,q) = if end == 0 { (values.len()-1,ends[1]) } else { (0,ends[0]) };
            if values[k] >= -1e-4*most { return Ok(Followed::Curve {group,ends:[q,q],uv:vec![at_uv(k);n],on}) }
            return Err(Unbuilt::failed(format!("the fold of a contact curve not found: F″ {values:?} along it, its end {end} buried")))
        };
        // the fold between the two points either side of it, by false position on the chord between
        // them, each point the curve's in the plane across that chord (`across_chord`)
        let ((mut u0,mut u1),mut fold) = ((at_uv(k),at_uv(k+1)),at_uv(k));
        let (mut p0,mut p1) = (s.point(u0),s.point(u1));
        let (mut v0,mut v1) = (values[k],values[k+1]);
        let grain = 1e-14*(1.+norm(p0));
        for _ in 0..80 {
            if distance(p0,p1) <= grain { break }
            let part = (v0/(v0-v1)).clamp(1./64.,63./64.);
            let seed: Uv = std::array::from_fn(|i| u0[i]+part*(u1[i]-u0[i]));
            fold = self.across_chord(group,w,p0,p1,part,seed).ok_or_else(|| Unbuilt::failed(format!("the fold of a contact curve not followed, at {part} between {p0:?} and {p1:?}")))?;
            let vm = rate(fold)?;
            if vm == 0. { break }
            if (vm < 0.) == (v0 < 0.) { (u0,p0,v0) = (fold,s.point(fold),vm) } else { (u1,p1,v1) = (fold,s.point(fold),vm) }
        }
        let x = s.point(fold);
        let f0 = fraction(x,ends[0],ends[1]);
        let new = if end == 0 { [x,ends[1]] } else { [ends[0],x] };
        let seeds: Vec<Uv> = (0..n).map(|i| {
            let f = (i+1) as f64/(n+1) as f64;
            let whole = if end == 0 { f0+(1.-f0)*f } else { f0*f };
            at.iter().min_by(|x,y| (x.0-whole).abs().total_cmp(&(y.0-whole).abs())).unwrap().1
        }).collect();
        let held: Vec<Option<Uv>> = seeds.iter().enumerate().map(|(i,&u)| self.on_curve(group,w,new[0],new[1],(i+1) as f64/(n+1) as f64,u)).collect();
        // (else from the feet of the chord's points: a curve clipped short beside a pinch, where the
        // held points of the whole lie far from it)
        let held = self.threaded(group,w,new[0],new[1],held,seeds[0]).or_else(|| {
            let chord: Vec<Uv> = (0..n).map(|i| foot(s,crate::util::space::lerp(new[0],new[1],(i+1) as f64/(n+1) as f64),fold).0).collect();
            let held = chord.iter().enumerate().map(|(i,&u)| self.on_curve(group,w,new[0],new[1],(i+1) as f64/(n+1) as f64,u)).collect();
            self.threaded(group,w,new[0],new[1],held,chord[0])
        }).ok_or_else(|| Unbuilt::failed(format!("a contact curve clipped at its fold not read, {} long, the fold at {f0}",distance(new[0],new[1]))))?;
        Ok(Followed::Curve {group,ends:new,uv:held,on})
    }

    /// **The contact read at an instant, held for tracking** (`State`): its roots, and each curve's
    /// points at even fractions of the way from its first root to its second (`fraction`), each
    /// sought from the curve's read point nearest that fraction — refused where a curve does not
    /// run that way (its points' fractions not rising along it), so no fraction names one point.
    pub fn held(&self,pieces: &[Piece],w: &Twist) -> Result<State,Unbuilt> {
        let mut roots: Vec<Root> = Vec::new();
        fn root_of(roots: &mut Vec<Root>,e: &End) -> Option<Tie> {
            match *e {
                End::Root {chain,group,along} => {
                    let x = along.number();
                    let k = roots.iter().position(|r| r.chain == chain && r.group == group && (r.x-x).abs() <= 1e-9).unwrap_or_else(|| {
                        roots.push(Root {chain,group,x}); roots.len()-1 });
                    Some(Tie::Root(k))
                }
                End::Tip {chain,last} => Some(Tie::Tip {chain,last}),
            }
        }
        let mut out: Vec<Held> = Vec::new();
        for p in pieces {
            match p {
                Piece::Stretch {chain,ends} => {
                    let ends = [root_of(&mut roots,&ends[0]).unwrap(),root_of(&mut roots,&ends[1]).unwrap()];
                    out.push(Held::Stretch {chain:*chain,ends});
                }
                Piece::Curve {group,points,uv,ends} => {
                    let (Some(Tie::Root(i)),Some(Tie::Root(j))) = (root_of(&mut roots,&ends[0]),root_of(&mut roots,&ends[1])) else { unreachable!("a curve ends at roots") };
                    out.push(Held::Curve {group:*group,ends:[i,j],uv:Vec::new()});
                    let k = out.len()-1;
                    let (a,b) = (self.chain_at(roots[i].chain,roots[i].x),self.chain_at(roots[j].chain,roots[j].x));
                    let fr: Vec<f64> = points.iter().map(|&q| fraction(q,a,b)).collect();
                    if fr.windows(2).any(|x| x[1] < x[0]-1e-9) {
                        let at = fr.windows(2).position(|x| x[1] < x[0]-1e-9).unwrap();
                        return Err(Unbuilt::Curved {at:points[at]})
                    }
                    let mut held = Vec::with_capacity(HELD);
                    for i in 1..=HELD {
                        let f = i as f64/(HELD+1) as f64;
                        let seed = uv[fr.partition_point(|&x| x < f).min(uv.len()-1)];
                        held.push(self.on_curve(*group,w,a,b,f,seed).ok_or(Unbuilt::Curved {at:points[0]})?);
                    }
                    if let Held::Curve {uv,..} = &mut out[k] { *uv = held }
                }
            }
        }
        let alive = vec![true;out.len()];
        Ok(State {roots,pieces:out,alive})
    }

    /// The number along chain `c` of tie `t` in `state`.
    pub fn tie_x(&self,state: &State,t: Tie) -> f64 {
        match t { Tie::Root(k) => state.roots[k].x,Tie::Tip {chain,last} => if last { self.chains[chain].edges.len() as f64 } else { 0. } }
    }

    /// Per root of `state`, whether an alive piece ends at it.
    fn live(&self,state: &State) -> Vec<bool> {
        let mut live = vec![false;state.roots.len()];
        for (piece,_) in state.pieces.iter().zip(&state.alive).filter(|x| *x.1) {
            let ends = match piece { Held::Curve {ends,..} => ends.map(Tie::Root),Held::Stretch {ends,..} => *ends };
            for t in ends { if let Tie::Root(k) = t { live[k] = true } }
        }
        live
    }

    /// The root `k` of `state` along its chain under `w`, sought from where it was no farther than
    /// half way to its group's next either way (`root_between`), of those `live`.
    fn sought(&self,state: &State,live: &[bool],k: usize,w: &Twist) -> Option<f64> {
        let r = state.roots[k];
        let mut within = [f64::NEG_INFINITY,f64::INFINITY];
        for (i,q) in state.roots.iter().enumerate() {
            if i == k || q.chain != r.chain || q.group != r.group || !live[i] { continue }
            let mid = 0.5*(q.x+r.x);
            if q.x < r.x { within[0] = within[0].max(mid) } else if q.x > r.x { within[1] = within[1].min(mid) }
        }
        self.root_between(r.chain,r.group,r.x,w,within)
    }

    /// **The end of another chain `group`'s boundary runs on along from an end of chain `c`**: the
    /// one other sharp edge of the group's faces at the vertex there, where it is the end of a
    /// chain. None where there is none or more than one, or it is `c` itself, come round.
    fn runs_on(&self,c: usize,last: bool,group: usize) -> Option<(usize,bool)> {
        let v = self.chain_ends(c)[last as usize];
        let mut found = None;
        for (d,chain) in self.chains.iter().enumerate() {
            if !chain.groups.contains(&group) { continue }
            for (end,&u) in self.chain_ends(d).iter().enumerate() {
                if u != v || (d,end == 1) == (c,last) { continue }
                if d == c || found.replace((d,end == 1)).is_some() { return None }
            }
        }
        found
    }

    /// **A root run off its chain's end, followed over the vertex there** (`advance`, `followed`):
    /// `group`'s contact is a curve on its faces, and where its end comes to a corner of the group's
    /// boundary it goes on along the boundary's next edge — the thread's flank's, from its crest's
    /// edge onto its end face's. The root `k` of `state`, lost on its chain under `w` (`sought`)
    /// within half an edge of its end with none of its group's between, sought on the group's next
    /// chain from the vertex, no farther than half way to the first root held there: its place there,
    /// and the end of the chain it left and of the one it came to. None where it is not found there,
    /// so a root lost any other way is lost still.
    fn passed(&self,state: &State,live: &[bool],k: usize,w: &Twist) -> Option<(Root,[Tie;2])> {
        let r = state.roots[k];
        let n = self.chains[r.chain].edges.len() as f64;
        let last = n-r.x < r.x;
        if (if last { n-r.x } else { r.x }) > 0.5 { return None }
        let beyond = |x: f64| if last { x > r.x } else { x < r.x };
        if state.roots.iter().enumerate().any(|(i,q)| i != k && live[i] && q.chain == r.chain && q.group == r.group && beyond(q.x)) { return None }
        let (d,end) = self.runs_on(r.chain,last,r.group)?;
        let m = self.chains[d].edges.len() as f64;
        let from = if end { m } else { 0. };
        let mut within = [0.,m];
        for (i,q) in state.roots.iter().enumerate() {
            if !live[i] || q.chain != d || q.group != r.group { continue }
            let mid = 0.5*(from+q.x);
            if end { within[0] = within[0].max(mid) } else { within[1] = within[1].min(mid) }
        }
        // (at the vertex itself, to the rounding, `g` nought to it there and neither chain's side of it
        // sure of a change of sign: the instant a band ends where the root passes is such a one)
        let x = self.root_between(d,r.group,from,w,within).or_else(|| {
            let v = norm(w.velocity(self.chain_at(d,from)));
            self.chain_g(d,r.group,from,w).filter(|g| g.abs() <= AT_VERTEX*v).map(|_| from)
        })?;
        Some((Root {chain:d,group:r.group,x},[Tie::Tip {chain:r.chain,last},Tie::Tip {chain:d,last:end}]))
    }

    /// **The tracked contact carried on to the instant `w`** (`State`): each root sought along its
    /// chain from where it was, each curve's points from where they were, the chord's ends moved;
    /// a piece whose root or point is lost, whose roots on a chain pass one another or meet, or
    /// beside which a root it holds none of shows itself (a change of sign of a group's `g`
    /// between two of the chain's places read, its roots there not as many by their parity) is
    /// no longer alive.
    pub fn advance(&self,state: &State,w: &Twist) -> State {
        let size = self.brep.size();
        let live = self.live(state);
        let roots: Vec<Option<f64>> = (0..state.roots.len()).map(|k| self.sought(state,&live,k,w)).collect();
        let mut alive = state.alive.clone();
        let mut next = state.clone();
        for (k,r) in roots.iter().enumerate() { if let Some(x) = r { next.roots[k].x = *x } }
        // (roots on one chain in their order, kept, and apart)
        let mut lost_roots: Vec<bool> = roots.iter().map(Option::is_none).collect();
        // (a root run off its chain's end over the vertex there, onto its group's next chain: the
        // stretch it ended ends at the chain's end now, or is gone if it ran from there; the one
        // that ended at the other chain's end there, if any, at the root)
        for k in 0..state.roots.len() {
            if roots[k].is_some() || !live[k] { continue }
            let Some((root,[from,to])) = self.passed(state,&live,k,w) else { continue };
            next.roots[k] = root;
            lost_roots[k] = false;
            for (p,piece) in next.pieces.iter_mut().enumerate() {
                let Held::Stretch {ends,..} = piece else { continue };
                if !alive[p] { continue }
                if let Some(i) = ends.iter().position(|&t| t == Tie::Root(k)) {
                    if ends[1-i] == from { alive[p] = false } else { ends[i] = from }
                } else if let Some(i) = ends.iter().position(|&t| t == to) { ends[i] = Tie::Root(k) }
            }
        }
        let tied = next.pieces.clone();
        // (the stretches whose end passes to another root: the stretch, its end, and the root)
        let mut swapped: Vec<(usize,usize,usize)> = Vec::new();
        for c in 0..self.chains.len() {
            let mut on: Vec<usize> = (0..state.roots.len()).filter(|&k| state.roots[k].chain == c && roots[k].is_some()).collect();
            on.sort_by(|&a,&b| state.roots[a].x.total_cmp(&state.roots[b].x));
            for wnd in on.windows(2) {
                let (a,b) = (next.roots[wnd[0]].x,next.roots[wnd[1]].x);
                if b-a > 1e-9 { continue }
                // (a root of each of the chain's groups passing through the other, the two ends of
                // one stretch: the stretch shrunk to a point and grown again the other way, the edge
                // tangent to the motion there for an instant — its pieces go on)
                let ends = [Tie::Root(wnd[0]),Tie::Root(wnd[1])];
                let crossed = state.roots[wnd[0]].group != state.roots[wnd[1]].group && a-b > 1e-9;
                let through = crossed
                    && state.pieces.iter().zip(&state.alive).any(|(x,&on)| on && matches!(x,Held::Stretch {ends:e,..} if *e == ends || *e == [ends[1],ends[0]]));
                // (two roots of the chain's two groups either side of a gap between two stretches,
                // the end of each, passing through each other: the gap closed for an instant and
                // opened again, its sides' groups swapped — each stretch goes on, ended now at the
                // root that passed to its side, and each curve at its own root)
                let gap = |k: usize,other: usize| -> Option<(usize,usize)> {
                    let mut found = None;
                    for (p,x) in state.pieces.iter().enumerate() {
                        let Held::Stretch {chain,ends:e} = x else { continue };
                        if *chain != c || !state.alive[p] { continue }
                        if let Some(end) = e.iter().position(|&t| t == Tie::Root(k)) {
                            // (the stretch on the far side of its root from the other: its other end
                            // away from the gap)
                            let far = self.tie_x(state,e[1-end]);
                            let (xk,xo) = (state.roots[k].x,state.roots[other].x);
                            if (far-xk)*(xo-xk) < 0. && found.replace((p,end)).is_some() { return None }
                        }
                    }
                    found
                };
                if crossed && !through {
                    if let (Some((pa,ea)),Some((pb,eb))) = (gap(wnd[0],wnd[1]),gap(wnd[1],wnd[0])) {
                        if pa != pb {
                            swapped.push((pa,ea,wnd[1]));
                            swapped.push((pb,eb,wnd[0]));
                            continue
                        }
                    }
                }
                if !through && state.roots[wnd[0]].group == state.roots[wnd[1]].group {
                    // (two roots of one group's `g` closed on one simple root: one of them jumped
                    // to it — one no alive piece holds, sought unbounded, or else the one that
                    // moved the farther — lost, the other its own)
                    let moved = |k: usize| (next.roots[k].x-state.roots[k].x).abs();
                    let far = if !live[wnd[0]] || (live[wnd[1]] && moved(wnd[0]) >= moved(wnd[1])) { wnd[0] } else { wnd[1] };
                    lost_roots[far] = true;
                    continue
                }
                if !through { lost_roots[wnd[0]] = true; lost_roots[wnd[1]] = true }
            }
            // (each place between two read: as many roots of each group there as its sign changes,
            // by parity)
            for (side,&group) in self.chains[c].groups.iter().enumerate() {
                let places = &self.places[c];
                let g = |i: usize| places[i].2[side].map(|n| dot(n,w.velocity(places[i].1)));
                for i in 1..places.len() {
                    let (Some(u),Some(v)) = (g(i-1),g(i)) else { continue };
                    let (x0,x) = (places[i-1].0,places[i].0);
                    let held = (0..state.roots.len()).filter(|&k| next.roots[k].chain == c && next.roots[k].group == group
                        && !lost_roots[k] && next.roots[k].x > x0 && next.roots[k].x <= x).count();
                    if ((u < 0.) != (v < 0.)) == (held%2 == 1) { continue }
                    if self.over {
                        let on: Vec<f64> = (0..state.roots.len()).filter(|&k| next.roots[k].chain == c && next.roots[k].group == group && !lost_roots[k])
                            .map(|k| next.roots[k].x).collect();
                        let curves: Vec<([V;2],&[Uv])> = tied.iter().zip(&alive).filter(|x| *x.1).filter_map(|(piece,_)| match piece {
                            Held::Curve {group:g,ends,uv} if *g == group && !lost_roots[ends[0]] && !lost_roots[ends[1]] =>
                                Some((ends.map(|k| self.chain_at(next.roots[k].chain,next.roots[k].x)),uv.as_slice())),
                            _ => None,
                        }).collect();
                        if self.passed_over(c,side,i,&on,&curves,w) { continue }
                    }
                    // a root none holds: every piece with a root of this group on this stretch of
                    // the chain lost (the other group's roots are its own `g`'s, read apart)
                    for k in 0..state.roots.len() {
                        if next.roots[k].chain == c && next.roots[k].group == group
                            && (next.roots[k].x-x0).abs().min((next.roots[k].x-x).abs()) <= 1. { lost_roots[k] = true }
                    }
                    for (p,piece) in tied.iter().enumerate() {
                        if let Held::Stretch {chain,ends} = piece {
                            let (a,b) = (self.tie_x(&next,ends[0]),self.tie_x(&next,ends[1]));
                            if *chain == c && a.min(b) <= x && a.max(b) >= x0 { alive[p] = false }
                        }
                    }
                }
            }
        }
        for &(p,end,k) in &swapped {
            if let Held::Stretch {ends,..} = &mut next.pieces[p] { ends[end] = Tie::Root(k) }
        }
        for (p,piece) in tied.iter().enumerate() {
            if !alive[p] { continue }
            match piece {
                Held::Stretch {ends,..} => {
                    if ends.iter().any(|t| matches!(t,Tie::Root(k) if lost_roots[*k])) { alive[p] = false }
                }
                Held::Curve {group,ends,uv} => {
                    if lost_roots[ends[0]] || lost_roots[ends[1]] { alive[p] = false; continue }
                    let (ra,rb) = (next.roots[ends[0]],next.roots[ends[1]]);
                    let (a,b) = (self.chain_at(ra.chain,ra.x),self.chain_at(rb.chain,rb.x));
                    if !(distance(a,b) > 1e-6*size) { alive[p] = false; continue }
                    let held: Vec<Option<Uv>> = uv.iter().enumerate().map(|(i,&u)| self.on_curve(*group,w,a,b,(i+1) as f64/(uv.len()+1) as f64,u)).collect();
                    let Some(held) = self.threaded(*group,w,a,b,held,uv[0]) else { alive[p] = false; continue };
                    if let Held::Curve {uv,..} = &mut next.pieces[p] { *uv = held }
                }
            }
        }
        next.alive = alive;
        next
    }

    /// The points of a tracked piece at even fractions of it, `n` across (a curve's its held points
    /// and its ends'): where it stands, for whether it reaches.
    pub fn piece_points(&self,state: &State,p: usize,n: usize) -> Vec<V> {
        match &state.pieces[p] {
            Held::Curve {group,ends,uv} => {
                let (ra,rb) = (state.roots[ends[0]],state.roots[ends[1]]);
                let s = self.group_surface(*group).0;
                std::iter::once(self.chain_at(ra.chain,ra.x)).chain(uv.iter().map(|&u| s.point(u))).chain(std::iter::once(self.chain_at(rb.chain,rb.x))).collect()
            }
            Held::Stretch {chain,ends} => {
                let (a,b) = (self.tie_x(state,ends[0]),self.tie_x(state,ends[1]));
                (0..=n).map(|i| self.chain_at(*chain,a+(b-a)*i as f64/n as f64)).collect()
            }
        }
    }
}

/// How many stations a period is tracked over (`Smooth::period`).
pub const STATIONS: usize = 64;

/// **The contact tracked over one period** (`Smooth::period`): the instants, and the contact held
/// at each, its pieces the first's by their places.
#[derive(Clone,Debug)]
pub struct Period { pub at: Vec<f64>,pub states: Vec<State> }

impl<'a> Smooth<'a> {
    /// **The contact tracked from `state` at `s0` to `s0 + t`** (`Period`): `STATIONS` steps, each
    /// read again in eighths where it lost a piece, so a piece lost is lost where its root or point
    /// is, not where a step jumped too far.
    pub fn period(&self,state: State,path: &crate::trajectory::Trajectory,s0: f64,t: f64) -> Result<Period,Unbuilt> {
        let mut at = vec![s0];
        let mut states = vec![state];
        let twist = |s: f64| -> Result<Twist,Unbuilt> { Ok(Twist::body(path.at(s)?)) };
        for j in 1..=STATIONS {
            let s1 = s0+t*j as f64/STATIONS as f64;
            let from = states.last().unwrap();
            let whole = self.advance(from,&twist(s1)?);
            let lost = |x: &State| x.alive.iter().filter(|&&a| !a).count();
            let next = if lost(&whole) == lost(from) { whole } else {
                let mut x = from.clone();
                let sa = *at.last().unwrap();
                for k in 1..=8 { x = self.advance(&x,&twist(sa+(s1-sa)*k as f64/8.)?) }
                x
            };
            at.push(s1);
            states.push(next);
        }
        Ok(Period {at,states})
    }

    /// **Which piece of the first instant each becomes a period on** (the motion carries the
    /// contact onto itself, `Period`): its roots matched to the first instant's by where they stand
    /// on their chains, within a millionth of the tool, and its pieces by their ends — in either
    /// order, and whether the other (a stretch whose two roots passed through each other on the
    /// way, shrunk to a point and grown again, `Smooth::advance`, comes back walked from the end
    /// it was walked to); None for one lost on the way or matching none.
    pub fn shift(&self,period: &Period) -> Vec<Option<(usize,bool)>> {
        let (first,last) = (&period.states[0],period.states.last().unwrap());
        let size = self.brep.size();
        let root_map: Vec<Option<usize>> = last.roots.iter().map(|r| {
            let x = self.chain_at(r.chain,r.x);
            first.roots.iter().position(|q| q.chain == r.chain && q.group == r.group && distance(self.chain_at(q.chain,q.x),x) <= 1e-6*size)
        }).collect();
        let tie = |t: Tie| -> Option<Tie> { match t { Tie::Root(k) => root_map[k].map(Tie::Root),tip => Some(tip) } };
        let either = |f: [Tie;2],e: [Tie;2]| -> Option<bool> { if f == e { Some(false) } else if f == [e[1],e[0]] { Some(true) } else { None } };
        last.pieces.iter().enumerate().map(|(p,piece)| {
            if !last.alive[p] { return None }
            match piece {
                Held::Curve {group,ends,..} => {
                    let e = [root_map[ends[0]]?,root_map[ends[1]]?].map(Tie::Root);
                    first.pieces.iter().enumerate().find_map(|(q,x)| match x {
                        Held::Curve {group:g,ends:f,..} if g == group => either(f.map(Tie::Root),e).map(|turned| (q,turned)),
                        _ => None,
                    })
                }
                Held::Stretch {chain,ends} => {
                    let e = [tie(ends[0])?,tie(ends[1])?];
                    first.pieces.iter().enumerate().find_map(|(q,x)| match x {
                        Held::Stretch {chain:c,ends:f} if c == chain => either(*f,e).map(|turned| (q,turned)),
                        _ => None,
                    })
                }
            }
        }).collect()
    }
}

/// **A motion that comes back to itself turned** (`periodic`): after each period `t` of the roll the
/// motion is what it was, turned by `step` about the observer's axis (through `o` along `z`), so
/// the sweep is `copies` copies of one, turned on by `step` each.
#[derive(Clone,Copy,Debug)]
pub struct Periodic { pub t: f64,pub o: V,pub z: V,pub step: f64,pub copies: usize }

/// **The period of a motion that comes back to itself turned** (`Periodic`): a turn (no advance) seen
/// from a turn about another line, over a roll whole turns of the observer; the source's turn
/// brings the tool back to itself after `2π` of it, the observer having turned on by a whole part
/// of a turn. Read off the motion and checked where it is posed: `M(s + t) = G M(s)` at the roll's
/// ends and middle. None for any other motion.
pub fn periodic(path: &Trajectory,roll: [f64;2]) -> Result<Option<Periodic>,Unbuilt> {
    let Trajectory::Relative {source,observer} = path else { return Ok(None) };
    let (Some(s),Some(o)) = (source.screw(),observer.screw()) else { return Ok(None) };
    if s.advance != 0. || o.advance != 0. || s.ratio == 0. || o.ratio == 0. { return Ok(None) }
    let t = TAU/s.ratio.abs();
    let step = -t*o.ratio;
    let copies = TAU/step.abs();
    let length = (roll[1]-roll[0]).abs();
    let whole = |x: f64| x >= 0.5 && (x-x.round()).abs() <= 1e-9*x.max(1.);
    if !whole(copies) || !whole(length*o.ratio.abs()/TAU) { return Ok(None) }
    let z = crate::util::space::unit(o.axis);
    let g = crate::geom::Rigid::turn(o.origin,z,step);
    let size = 1.+norm(s.origin)+norm(o.origin);
    for x in [roll[0],0.5*(roll[0]+roll[1]),roll[1]] {
        let (a,b) = (path.pose(x)?,path.pose(x+t)?);
        for q in [[0.;3],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]].map(|e| crate::util::space::add(s.origin,scale(e,size))) {
            if distance(g.point(a.point(q)),b.point(q)) > 1e-9*size { return Ok(None) }
        }
    }
    Ok(Some(Periodic {t,o:o.origin,z,step,copies:copies.round() as usize}))
}

/// **The contact's lives** (`Lives::read`): the contact read at `s0`, tracked a period ahead of it
/// and a period behind, and which piece each becomes a period on (`next`) and which became it
/// (`before`). A piece's life runs through the pieces it becomes, period after period: at
/// `s0 + k t + τ` it is the piece `next` carries it to `k` times, at `τ` into the period ahead —
/// before `s0`, the piece that became it, and before the first of those, its own history behind;
/// a piece one of the two trackings lost on the way and the other did not is the other's
/// (`Lives::place`).
/// A piece `next` carries onto one held from the other end (`turned`: a stretch whose roots
/// passed through each other on the way) is that one walked back (`Lives::walked`).
pub struct Lives { pub s0: f64,pub t: f64,pub ahead: Period,pub behind: Period,pub next: Vec<Option<usize>>,pub before: Vec<Option<usize>>,pub turned: Vec<bool>,
    /// The lives named: each piece's own by its number, and those named by a piece whole periods on
    /// or back (`Lives::life`): the piece at `s0`, and by how many periods its stations are later.
    pub lives: Vec<(usize,i64)>,
    /// The tangencies met in a period (`tangency`), where read over them.
    pub events: Vec<tangency::Event> }

impl Lives {
    /// The contact of `read` under `path` tracked about `s0`, a period `t` each way.
    pub fn read(read: &Smooth,path: &Trajectory,s0: f64,t: f64,cells: usize) -> Result<Lives,Unbuilt> {
        let w = Twist::body(path.at(s0)?);
        let state = read.held(&read.contact(&w,cells,64)?,&w)?;
        let ahead = read.period(state.clone(),path,s0,t)?;
        let behind = read.period(state,path,s0,-t)?;
        let shift = read.shift(&ahead);
        let mut next: Vec<Option<usize>> = shift.iter().map(|x| x.map(|x| x.0)).collect();
        let mut turned: Vec<bool> = shift.iter().map(|x| x.is_some_and(|x| x.1)).collect();
        // (one the tracking ahead lost, followed all the period from the piece it becomes back: the
        // same life, read the other way)
        let mut made = vec![false;next.len()];
        for q in next.iter().flatten() { made[*q] = true }
        for (p,back) in read.shift(&behind).into_iter().enumerate() {
            let Some((q,turn)) = back else { continue };
            if next[q].is_none() && !made[p] { next[q] = Some(p); turned[q] = turn; made[p] = true }
        }
        let mut before = vec![None;next.len()];
        for (p,q) in next.iter().enumerate() { if let Some(q) = q { before[*q] = Some(p) } }
        let lives = (0..next.len()).map(|p| (p,0)).collect();
        Ok(Lives {s0,t,ahead,behind,next,before,turned,lives,events:Vec::new()})
    }

    /// The life of the piece `p` its stations `lag` periods later (`Lives::lives`), named.
    fn life(&mut self,p: usize,lag: i64) -> usize {
        self.lives.iter().position(|&x| x == (p,lag)).unwrap_or_else(|| { self.lives.push((p,lag)); self.lives.len()-1 })
    }

    /// The pieces that share a root with the life `l` at the station `m`, each a piece at `s0` and the
    /// periods its stations are later (`life`): of the tracking ahead and the one behind, which each
    /// lose pieces the other holds, the roots of the two one where they stand at one place.
    fn beside(&self,l: usize,m: i64) -> Vec<(usize,i64)> {
        let n = STATIONS as i64;
        let Some((data,q,j)) = self.member(l,m) else { return Vec::new() };
        let ends = |state: &State,p: usize| -> Vec<Root> { match &state.pieces[p] {
            Held::Curve {ends,..} => ends.iter().map(|&k| state.roots[k]).collect(),
            Held::Stretch {ends,..} => ends.iter().filter_map(|t| match t { Tie::Root(k) => Some(state.roots[*k]),_ => None }).collect(),
        } };
        let here = ends(&data.states[j],q);
        let k = m.rem_euclid(n);
        let mut out: Vec<(usize,i64)> = Vec::new();
        for (state,at) in [(&self.ahead.states[k as usize],k),(&self.behind.states[(n-k) as usize],k-n)] {
            for p in 0..state.pieces.len() {
                if !state.alive[p] || !ends(state,p).iter().any(|r| here.iter().any(|x| x.chain == r.chain && x.group == r.group && (x.x-r.x).abs() <= 1e-9)) { continue }
                let next = (p,(m-at).div_euclid(n));
                if next != self.lives[l] && !out.contains(&next) { out.push(next) }
            }
        }
        out
    }

    /// **The piece `p` (of the contact at `s0`) followed at the station `m`** under the twist `w`,
    /// walked back where it comes back turned (`walked`); refused where it is not alive.
    fn followed(&self,read: &Smooth,p: usize,m: i64,w: &Twist) -> Result<Followed,Unbuilt> {
        let (data,q,j) = self.member(p,m).ok_or_else(|| Unbuilt::failed("a piece of a run not alive over its walls"))?;
        let f = read.followed(&data.states[j],q,w)?;
        Ok(if self.walked(p,m) { f.turned() } else { f })
    }

    /// **Where the life of the piece `p` (of the contact at `s0`) is at the station `m`** (the
    /// instant `s0 + m t / STATIONS`): the tracking holding it there, its piece there, and that
    /// tracking's station. None where it is not alive.
    pub fn member(&self,p: usize,m: i64) -> Option<(&Period,usize,usize)> { self.place(p,m).map(|(data,q,j,_)| (data,q,j)) }

    /// **Whether the life of the piece `p` is, at the station `m`, its piece there walked back**
    /// (`Lives::member`): carried onto one held from the other end an odd number of times on the
    /// way, either side of `s0`.
    pub fn walked(&self,p: usize,m: i64) -> bool { self.place(p,m).is_some_and(|x| x.3) }

    /// `member`, and whether it is walked back there (`walked`): the piece `p` becomes, or that became
    /// it, whole periods from it, read in the tracking ahead of `s0`, or where that lost it in the
    /// tracking behind of the piece it becomes a period on (the history of `p`'s own where nothing
    /// became it).
    fn place(&self,p: usize,m: i64) -> Option<(&Period,usize,usize,bool)> {
        let (p,lag) = self.lives[p];
        let m = m-lag*STATIONS as i64;
        self.placed(p,m).or_else(|| self.over(p,m))
    }

    /// A whole piece of a tangency past the instant it ends or begins at (`tangency::Event::over`),
    /// or one a period carries onto it.
    fn over(&self,p: usize,m: i64) -> Option<(&Period,usize,usize,bool)> {
        if self.events.is_empty() { return None }
        let n = STATIONS as i64;
        let at = |q: usize,m: i64| self.events.iter().find_map(|e| {
            let j = (m-e.last).abs();
            (e.whole.contains(&q) && (m-e.last)*(e.handed[1]-e.last) >= 0 && j < e.over.states.len() as i64).then_some((&e.over,q,j as usize))
        });
        let back = |q: usize,m: i64,back: bool| at(q,m).map(|(d,q,j)| (d,q,j,back));
        let (mut q,mut k,mut turn) = (p,m,false);
        loop {
            if let Some(x) = back(q,k,turn) { return Some(x) }
            let Some(next) = self.next[q] else { break };
            if next == p { break }
            turn ^= self.turned[q];
            (q,k) = (next,k-n);
        }
        let (mut q,mut k,mut turn) = (p,m,false);
        while let Some(r) = self.before[q] {
            if r == p { break }
            turn ^= self.turned[r];
            (q,k) = (r,k+n);
            if let Some(x) = back(q,k,turn) { return Some(x) }
        }
        None
    }

    /// `place`, of a piece at `s0` and its own stations, where the tracking holds it.
    fn placed(&self,p: usize,m: i64) -> Option<(&Period,usize,usize,bool)> {
        let n = STATIONS as i64;
        let (k,j) = (m.div_euclid(n),m.rem_euclid(n) as usize);
        let (mut q,mut back) = (p,false);
        let behind = |q: usize,back: bool| self.behind.states[STATIONS-j].alive[q].then_some((&self.behind,q,STATIONS-j,back));
        for _ in 0..k { back ^= self.turned[q]; q = self.next[q]? }
        for i in 1..=-k {
            match self.before[q] {
                Some(r) => { back ^= self.turned[r]; q = r }
                None if i == -k => return behind(q,back),
                None => return None,
            }
        }
        if self.ahead.states[j].alive[q] { return Some((&self.ahead,q,j,back)) }
        behind(self.next[q]?,back^self.turned[q])
    }

    /// The instant of station `m`.
    pub fn instant(&self,m: i64) -> f64 { self.s0+self.t*m as f64/STATIONS as f64 }
}

/// How far past the reach a piece is read as reaching it (`Smooth::reaching`), as a part of the
/// reach's radius: the stations read it only where they stand.
const NEAR_REACH: f64 = 0.005;

/// How many chords a stretch is read in against the reach (`Smooth::reaching`).
const LOOKED: usize = 32;

impl<'a> Smooth<'a> {
    /// **Whether piece `q` of `state` stands near `reach` posed at `s`** (`NEAR_REACH`), and if so
    /// whether within it, read all along the piece: None where not near.
    pub fn reaching(&self,state: &State,q: usize,pose: &crate::trajectory::Pose,reach: &Reach) -> Option<bool> {
        let Reach::Turned {o,z,inner,r,span,lean} = *reach else { return Some(true) };
        let m = NEAR_REACH*r;
        let near = Reach::Turned {o,z,inner:inner-m,r:r+m,span:[span[0]-m,span[1]+m],lean};
        // (read all along the piece, no two points farther apart than half the margin: a corner of it
        // within the reach, the points either side past it, is met near it at the least)
        let along: Vec<V> = self.piece_points(state,q,LOOKED).iter().map(|&x| pose.point(x)).collect();
        let posed: Vec<V> = along.windows(2).flat_map(|w| {
            let n = (2.*distance(w[0],w[1])/m).ceil().max(1.) as usize;
            (0..n).map(move |i| add(w[0],scale(sub(w[1],w[0]),i as f64/n as f64)))
        }).chain(along.last().copied()).collect();
        let holds = |r: &Reach,y: V| r.holds(dot(sub(y,o),z),crate::geom::off_axis(y,o,z)) == Some(true);
        if posed.iter().any(|&y| holds(reach,y)) { return Some(true) }
        posed.iter().any(|&y| holds(&near,y)).then_some(false)
    }

    /// The posed tracked piece `q` of `state` followed on to `s` exactly (`Row` piece): its ends'
    /// roots sought from where they were, its points from where they were.
    pub fn followed(&self,state: &State,q: usize,w: &Twist) -> Result<Followed,Unbuilt> {
        let lost = || Unbuilt::failed("a root of the contact lost between two stations");
        let live = self.live(state);
        // (a root on its chain, or over the vertex at its end, onto the group's next)
        let root = |k: usize| -> Result<(Root,Option<Tie>),Unbuilt> {
            match self.sought(state,&live,k,w) {
                Some(x) => Ok((Root {x,..state.roots[k]},None)),
                None => self.passed(state,&live,k,w).map(|(r,[from,_])| (r,Some(from))).ok_or_else(lost),
            }
        };
        Ok(match &state.pieces[q] {
            Held::Curve {group,ends,uv} => {
                let x = [root(ends[0])?.0,root(ends[1])?.0];
                let ends_at = x.map(|r| self.chain_at(r.chain,r.x));
                let on = x.map(|r| (r.chain,false));
                let n = uv.len();
                let held: Vec<Option<Uv>> = uv.iter().enumerate().map(|(i,&u)| self.on_curve(*group,w,ends_at[0],ends_at[1],(i+1) as f64/(n+1) as f64,u)).collect();
                let held = self.threaded(*group,w,ends_at[0],ends_at[1],held,uv[0]).ok_or_else(|| Unbuilt::failed("a contact curve's points lost between two stations"))?;
                Followed::Curve {group:*group,ends:ends_at,uv:held,on}
            }
            Held::Stretch {chain,ends} => {
                // (an end at a root beside a gap, the root across it of the chain's other group
                // passed through it since the station: the stretch ends at that one — `advance`'s
                // stretches either side of a gap that closed and opened again, swapped)
                let x = |t: Tie,other: Tie| -> Result<(f64,bool),Unbuilt> {
                    let k = match t {
                        Tie::Root(k) => k,
                        // (a chain's end since a root ran off it, or to one runs on: a root come over
                        // the vertex there from the group's other chain, at this instant on this one)
                        Tie::Tip {..} => {
                            let come = (0..state.roots.len()).find_map(|k| {
                                if !live[k] || !self.chains[*chain].groups.contains(&state.roots[k].group) || self.sought(state,&live,k,w).is_some() { return None }
                                self.passed(state,&live,k,w).filter(|x| x.1[1] == t).map(|x| x.0.x)
                            });
                            return Ok(come.map_or((self.tie_x(state,t),true),|x| (x,false)))
                        }
                    };
                    let (at,off) = root(k)?;
                    if let Some(end) = off { return Ok((self.tie_x(state,end),true)) }
                    let x = at.x;
                    let r = state.roots[k];
                    let out = r.x-self.tie_x(state,other);
                    let across = state.roots.iter().enumerate().filter(|&(i,q)| i != k && q.chain == r.chain && (q.x-r.x)*out > 0.)
                        .min_by(|a,b| (a.1.x-r.x).abs().total_cmp(&(b.1.x-r.x).abs()));
                    if let Some((_,q)) = across.filter(|x| x.1.group != r.group) {
                        if let Some(y) = self.root_near(q.chain,q.group,q.x,w) { if (y-x)*out < 0. { return Ok((y,false)) } }
                    }
                    Ok((x,false))
                };
                let x = [x(ends[0],ends[1])?,x(ends[1],ends[0])?];
                let on = x.map(|x| (*chain,x.1));
                let x = x.map(|x| x.0);
                Followed::Stretch {chain:*chain,x,s:x.map(|x| self.arc(*chain,x)),on}
            }
        })
    }

    /// The point of a followed piece at `w` of the way along it (`fraction` for a curve, its number
    /// along the chain for a stretch), in the tool's own place.
    fn along(&self,f: &Followed,w: f64,twist: &Twist) -> Result<V,Unbuilt> {
        match f {
            Followed::Curve {group,ends,uv,..} => {
                // (a curve shrunk to a point, where its wall pinches: `Smooth::clipped`)
                if w <= 0. || ends[0] == ends[1] { return Ok(ends[0]) }
                if w >= 1. { return Ok(ends[1]) }
                let n = uv.len();
                let i = ((w*(n+1) as f64).round() as usize).clamp(1,n);
                // (from the held point nearest, each step at most half the way left to the end `w`
                // lies toward: near an end the fraction's level is met again on the curve run on
                // past it, as far past as the point is short of it, so a seed must stand nearer)
                let missing = || Unbuilt::failed("a point of a contact curve not found");
                let (mut at,mut f) = (uv[i-1],i as f64/(n+1) as f64);
                while f != w {
                    f = if w < f { w.max(0.5*f) } else { w.min(f+0.5*(1.-f)) };
                    at = self.on_curve(*group,twist,ends[0],ends[1],f,at).ok_or_else(missing)?;
                }
                let s = self.group_surface(*group).0;
                let x = s.point(at);
                let ab = distance(ends[0],ends[1]);
                if self.over {
                    // (between the held points either side of it, or the ends)
                    let k = ((w*(n+1) as f64).floor() as usize).min(n);
                    let held = |k: usize| if k == 0 { ends[0] } else if k > n { ends[1] } else { s.point(uv[k-1]) };
                    let (p,q) = (held(k),held(k+1));
                    if distance(x,p).max(distance(x,q)) > SPREAD_STEP*distance(p,q) { return Err(missing()) }
                    return Ok(x)
                }
                if distance(x,ends[0]).max(distance(x,ends[1])) > ab && !self.on_group(*group,x) { return Err(missing()) }
                Ok(x)
            }
            // (walked by its length, smooth across the chain's vertices)
            Followed::Stretch {chain,x,s:[a,b],..} => {
                if w <= 0. || w >= 1. { return Ok(self.chain_at(*chain,x[if w <= 0. { 0 } else { 1 }])) }
                Ok(self.chain_at(*chain,self.at_arc(*chain,a+w*(b-a))))
            }
        }
    }
}

/// **How a run stands at an instant** (`candidates`): each piece's curve to its sweep's fold, and
/// whether each two pieces one after the other are joined, the first's end the second's start, and
/// which chain each end stands on and whether at its end (`Followed`): where a root passes over a
/// vertex of the tool the rail it draws turns a corner.
#[derive(Clone,Debug,PartialEq)]
struct Shape { fold: Vec<Folding>,joined: Vec<bool>,on: Vec<[(usize,bool);2]> }

/// How near, as a part of the tool's size, two pieces' ends stand where they are joined
/// (`candidates`): where a gap between two stretches closed and opened again, the two roots
/// either side of it apart by the gap.
const JOINED: f64 = 1e-8;

/// A tracked piece followed on to an instant (`Smooth::followed`): a curve's ends and held points,
/// or a stretch's ends' numbers along its chain and their lengths along it (`Smooth::arc`), read
/// once for every point of it; `on`, per end, the chain it stands on and whether at that chain's end
/// (no root), which changes where a root passes over a vertex.
#[derive(Clone,Debug)]
pub enum Followed {
    Curve { group: usize,ends: [V;2],uv: Vec<Uv>,on: [(usize,bool);2] },
    Stretch { chain: usize,x: [f64;2],s: [f64;2],on: [(usize,bool);2] },
}

/// **How a contact curve stands to its sweep's fold** (`Smooth::folding`): wholly where the wall it
/// sweeps is the boundary (`F″ ≥ 0`), wholly buried past the fold, folded once with the buried
/// stretch at its end `0` or `1`, folded more than once, or gone: no contact there at that instant,
/// its life not begun or over (`candidates`).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Folding { Real,Buried,Folded(usize),Mixed,Gone }

/// A ruled screw has S_uu = 0 and its other partials turn about the
/// axis. Differencing these rates loses the sign beside a fold on the
/// thread's full turn. A cone has the same identities with u and v swapped.
pub(super) fn partials(s: &Surface,uv: Uv,su: V,sv: V) -> (V,V,V) {
    use crate::util::space::cross;
    if let Some(line) = s.defined::<crate::blend::Blend>().and_then(|b| b.screwed_line()) {
        let w = scale(line.axis,line.angle);
        return ([0.;3],cross(w,su),cross(w,sv))
    }
    match s {
        Surface::Plane(_) => ([0.;3],[0.;3],[0.;3]),
        Surface::Cylinder(f,_) | Surface::Cone(f,_,_) => (cross(f.z,su),cross(f.z,sv),[0.;3]),
        _ => crate::geom::second(s,uv),
    }
}

/// **`F″` at the point `uv` of surface `s`** (`Smooth::second_rate`, its normal the surface's own,
/// `Su × Sv`, not turned outward), and the size of the terms it is made of — `|ω| |v| + |ω|² |x| +
/// |ω′| |x| + |v₀′|`, what reads it as nought within the rounding (`fold`). None where the normal
/// is not defined.
pub fn second_rate(s: &Surface,uv: Uv,w: &Twist,dw: &Twist) -> Option<(f64,f64)> {
    let (x,su,sv) = s.d1(uv);
    let v = w.velocity(x);
    let f = second_rate_of([su,sv],|| partials(s,uv,su,sv),v,dw.velocity(x),w.omega)?;
    let terms = norm(w.omega)*norm(v)+norm(w.omega).powi(2)*norm(x)+norm(dw.omega)*norm(x)+norm(dw.v0);
    Some((f,terms))
}

/// **`F″` of the rates it is made of** (#1119): a surface's partials `[Su, Sv]` and `(Suu, Suv,
/// Svv)` at a point where the tool touches, the point's velocity `v` on the tool, that velocity's
/// own rate by the roll with the point held, `ω′ × x + v₀′`, and `ω` — for whatever holds a surface
/// by its partials (`second_rate`'s B-rep surfaces, `admission`'s tool faces). None where the
/// normal is not defined.
pub(crate) fn second_rate_of([su,sv]: [V;2],second: impl FnOnce() -> (V,V,V),v: V,rate: V,omega: V) -> Option<f64> {
    let n = crate::util::space::cross(su,sv);
    let size = norm(n);
    if !(size > 0.) { return None }
    let n = scale(n,1./size);
    let (suu,suv,svv) = second();
    let [a,b] = crate::geom::solved(su,sv,v);
    let curving = crate::util::space::add(crate::util::space::add(scale(suu,a*a),scale(suv,2.*a*b)),scale(svv,b*b));
    Some(-dot(n,curving)-dot(n,rate)+dot(n,crate::util::space::cross(omega,v)))
}

/// **The way a contact that stands still on the tool runs at a point of it** (#1119): the tangent of
/// `n · v = 0` on the surface whose partials are `[Su, Sv]` and `(Suu, Suv, Svv)` there, the point's
/// velocity `v` and the motion's `ω` (a constant twist's) — square to the rates of `n · v` along the
/// partials, `g_u = n_u · v + n · (ω × Su)` and `g_v`. Its rate along `v` is `F″` (`second_rate_of`, its
/// `rate` nought), so `T × v · n` is `−F″ |Su × Sv|`: nought, the velocity along the contact, exactly
/// where the sheet folds. None where the normal is not defined.
pub fn contact_tangent([su,sv]: [V;2],(suu,suv,svv): (V,V,V),v: V,omega: V) -> Option<V> {
    use crate::util::space::cross;
    let n = cross(su,sv);
    let size = norm(n);
    if !(size > 0.) { return None }
    let n = scale(n,1./size);
    let [a,b] = crate::geom::solved(su,sv,v);
    // (`n_u · v = −n · (a Suu + b Suv)`, `v` in the tangent plane)
    let rate = |s: V,x: V,y: V| dot(n,sub(cross(omega,s),crate::util::space::add(scale(x,a),scale(y,b))));
    let (gu,gv) = (rate(su,suu,suv),rate(sv,suv,svv));
    Some(sub(scale(sv,gu),scale(su,gv)))
}

/// How much of the terms `F″` is made of it is read as nought within (`Smooth::folding`): a curve
/// whose fold stands at its root, at the instant the fold enters it, is folded at neither end.
pub const FOLD_ROUNDING: f64 = 1e-12;

/// How much of a vertex's speed `n · v` there is read as nought within: a root passing over it, on
/// it (`Smooth::passed`).
const AT_VERTEX: f64 = 1e-12;

impl Followed {
    /// The piece walked the other way.
    fn turned(self) -> Followed {
        match self {
            Followed::Curve {group,ends,mut uv,on} => { uv.reverse(); Followed::Curve {group,ends:[ends[1],ends[0]],uv,on:[on[1],on[0]]} }
            Followed::Stretch {chain,x,s,on} => Followed::Stretch {chain,x:[x[1],x[0]],s:[s[1],s[0]],on:[on[1],on[0]]},
        }
    }
}

/// **A run's walls charted over the roll** (`fit::Chart`): a row the run's pieces followed on to the
/// instant, each walked from the end it shares with the piece before it, and the motion's pose
/// there; a point the piece's at `w` of the way along it, posed.
struct Walls<'a,'b> { read: &'b Smooth<'a>,lives: &'b Lives,path: &'b Trajectory,run: Vec<Strip>,fold: Vec<Option<usize>>,span: [f64;2] }

impl super::fit::Chart for Walls<'_,'_> {
    type Row = (Twist,crate::trajectory::Pose,Vec<Followed>);
    fn row(&self,x: f64) -> Result<Self::Row,Unbuilt> {
        let s = self.span[0]+x*(self.span[1]-self.span[0]);
        let (w,pose) = (Twist::body(self.path.at(s)?),self.path.pose(s)?);
        let m = ((s-self.lives.s0)/self.lives.t*STATIONS as f64).round() as i64;
        let dw = if self.fold.iter().any(|f| f.is_some()) { super::general::rate(self.path,s)? } else { Twist {omega:[0.;3],v0:[0.;3]} };
        let pieces = self.run.iter().zip(&self.fold).map(|(&Strip {life:p,back:turn,part,..},&fold)| {
            let f = self.read.part_of(self.lives.followed(self.read,p,m,&w)?,part,&w)?;
            // (a curve folded at an end clipped there, `Smooth::clipped`)
            let f = match fold { Some(e) => self.read.clipped(f,e,&w,&dw)?,None => f };
            Ok(if turn { f.turned() } else { f })
        }).collect::<Result<Vec<_>,Unbuilt>>()?;
        Ok((w,pose,pieces))
    }
    fn point(&self,(w,pose,pieces): &Self::Row,e: usize,u: f64) -> Result<V,Unbuilt> {
        Ok(pose.point(self.read.along(&pieces[e],u,w)?))
    }
}

/// **A part of a run's walls** (`candidates`): pieces of the contact one after another, each clipped
/// at the end its fold buries (`fold`, `Smooth::clipped`) and tagged with its place in the whole run
/// (`tags`), over one band of the roll (`span`) of one shape; the whole run's number, and its band.
#[derive(Clone,Debug)]
struct Part { run: Vec<Strip>,fold: Vec<Option<usize>>,tags: Vec<usize>,span: [f64;2],whole: usize,band: usize }

/// How finely one copy's walls are read for the turns they take about the observer's axis
/// (`candidates`): along the roll, and across each piece.
const SPREAD: [usize;2] = [256,16];

/// **The candidates of a smooth tool's sweep under a periodic motion, within `reach`** (the smooth
/// road): the contact read and tracked a period either way (`Lives`), its pieces joined end to end
/// into the contact's paths, and the run of one period of each path whose lives come within the
/// reach — each piece's life read over the instants any piece of the run stands within it, a
/// station either side — their walls fitted on one grid along the roll, each two neighbours
/// sharing their rail (`fit::fitted`), one candidate. Where one copy's turns about the observer's
/// axis within the reach span less than a pitch by `trim::SECTOR_CLEAR` of it either way, that copy within its
/// sector (`Reach::Sector`); else every copy. None where the motion is not periodic or the reach
/// no cylinder about the observer's axis.
pub fn candidates(tool: &Brep,path: &Trajectory,roll: [f64;2],reach: &Reach,tol: f64) -> Result<Option<super::generated::Generated>,Unbuilt> {
    let mut lost = false;
    let plain = walled(tool,path,roll,reach,tol,false,&mut lost);
    if !lost { return plain }
    // (a piece lost within the reach: read over the contact's tangencies with its edges, `tangency`,
    // and where that is refused too, what was said first)
    walled(tool,path,roll,reach,tol,true,&mut false).or_else(|e| {
        if crate::debug() { eprintln!("smooth: read over its tangencies, {e:?}") }
        plain
    })
}

/// `candidates`' walls, the contact's tangencies with the tool's edges read `over` (`tangency`) or
/// not; `lost` set where a piece within the reach is not followed over its life, or is on no path a
/// period carries along itself.
fn walled(tool: &Brep,path: &Trajectory,roll: [f64;2],reach: &Reach,tol: f64,over: bool,lost: &mut bool) -> Result<Option<super::generated::Generated>,Unbuilt> {
    let Reach::Turned {o,z,r,..} = *reach else { return Ok(None) };
    let Some(per) = periodic(path,roll)? else { return Ok(None) };
    if crate::geom::off_axis(per.o,o,z) > 1e-9*(1.+r) || (dot(per.z,z).abs()-1.).abs() > 1e-12 { return Ok(None) }
    let mut read = Smooth::read(tool,tol)?;
    let mut lives = Lives::read(&read,path,roll[0],per.t,24)?;
    if over {
        read.over = true;
        lives.events = read.events(&lives,path)?;
    }
    let first = lives.ahead.states[0].clone();
    // each piece's stations within the reach, over its life within the roll either way of its
    // start (a piece the motion carries onto itself, a stretch of an end's edge, lives all of it)
    let bound = (((roll[1]-roll[0]).abs()/per.t).ceil() as i64)*STATIONS as i64;
    let stood = |lives: &Lives,p: usize| {
        let mut out = Vec::new();
        let from = lives.lives[p].1*STATIONS as i64;
        for steps in [(0..=bound).collect::<Vec<i64>>(),(1..=bound).map(|m| -m).collect()] {
            for m in steps {
                let m = m+from;
                let Some((data,q,j)) = lives.member(p,m) else { break };
                if let Some(within) = read.reaching(&data.states[j],q,&path.pose(lives.instant(m)).unwrap(),reach) { out.push((m,within)) }
            }
        }
        out
    };
    let reaches: Vec<Vec<(i64,bool)>> = crate::util::par::indices(first.pieces.len(),|p| stood(&lives,p));
    // each piece's orbit: the pieces it becomes period after period, and those that became it —
    // one piece of the motion's contact, met once a period along the tool
    let mut orbits = crate::util::union_find::UnionFind::new(first.pieces.len());
    for (p,q) in lives.next.iter().enumerate() { if let Some(q) = *q { orbits.union(p,q) } }
    for e in &lives.events { for &q in e.split.iter().chain(&e.whole) { orbits.union(e.split[0],q) } }
    let orbit = orbits.labels().0;
    // the contact's paths: its pieces end to end through the roots they share
    let paths = contact_paths(&first)?;
    let mut candidates: Vec<Brep> = Vec::new();
    let mut given: Vec<crate::topo::Given> = Vec::new();
    let mut runs_read: Vec<Part> = Vec::new();
    let near = |p: usize| !reaches[p].is_empty();
    let within = |p: usize| reaches[p].iter().any(|x| x.1);
    let mut taken: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
    // (about each tangency its own run, `tangency::plans`, and of the rest the windows of one period)
    let mut plans = if over { tangency::plans(&read,&mut lives,path,&orbit,&stood,&mut taken,tol)? } else { Vec::new() };
    let runs = chosen(&paths,&lives.next,&orbit,&|p| near(p) && !taken.contains(&orbit[p]),&within);
    taken.extend(runs.iter().flatten().map(|&(p,_)| orbit[p]));
    for run in runs {
        let stations: Vec<(i64,bool)> = run.iter().flat_map(|&(p,_)| reaches[p].iter().copied()).collect();
        // (a run only ever near the reach, never within it at a station, read as none: the
        // margin is for what passes within it between stations)
        if !stations.iter().any(|x| x.1) { continue }
        let (a,b) = (stations.iter().map(|x| x.0).min().unwrap()-1,stations.iter().map(|x| x.0).max().unwrap()+1);
        // (a piece's life ends where its contact does, or where it is lost: past the reach
        // its wall is not asked, and within it it is not known whole)
        for &(p,_) in &run {
            if let Some(&(m,_)) = reaches[p].iter().find(|&&(m,on)| on && m.abs() < bound && (lives.member(p,m-1).is_none() || lives.member(p,m+1).is_none())) {
                *lost = true;
                return Err(tangency::lost_at(lives.instant(m)))
            }
        }
        plans.push(Plan::whole(&run,[a,b]));
    }
    // (and what is on none: a contact closed on itself, its pieces carried round no path)
    if over { plans.extend(tangency::apart_from(&read,&mut lives,path,&orbit,&stood,&reaches,&mut taken)?) }
    let lives = lives;
    // (the walls that touch along a known curve, by their run)
    let mut touching: Vec<Vec<([usize;2],crate::geom::Curve)>> = Vec::new();
    for plan in plans {
        let whole = touching.len();
        touching.push(plan.touches);
        let mut banded = 0;
        for ([a,b],run) in plan.over {
            {
                // **each curve clipped at its sweep's fold** (`Smooth::folding`, `general`'s chords
                // clipped to theirs): read at every station of the span, one way all along it — a
                // curve folded at an end a run's end there, its neighbour beyond it another run's,
                // and one buried all along it none
                // (each piece's at an instant, followed from the station nearest)
                // **and where two pieces of it no longer share their end** (#1068): a stretch's end
                // passed from one root to another, the gap beside it closed and opened again, the two
                // paths of the contact there joined the other way
                let size = tool.size();
                let shape = |at: f64| -> Result<Shape,Unbuilt> {
                    let m = ((at-lives.s0)/lives.t*STATIONS as f64).round() as i64;
                    let w = Twist::body(path.at(at)?);
                    let dw = super::general::rate(path,at)?;
                    let mut fold = Vec::with_capacity(run.len());
                    let mut ends: Vec<[V;2]> = Vec::with_capacity(run.len());
                    let mut stood = Vec::with_capacity(run.len());
                    for &strip in &run {
                        let (p,turn) = (strip.life,strip.back);
                        // (a piece whose life has not begun, or is over: past the reach, no wall — from
                        // the station it was last read at)
                        let x = (at-lives.s0)/lives.t*STATIONS as f64;
                        let on = (x-x.round()).abs() <= 1e-9*(1.+x.abs());
                        if (if on { vec![m] } else { vec![x.floor() as i64,x.ceil() as i64] }).iter().any(|&m| lives.member(p,m).is_none()) {
                            fold.push(Folding::Gone);
                            ends.push([[f64::NAN;3];2]);
                            stood.push([(usize::MAX,true);2]);
                            continue
                        }
                        let f = read.part_of(lives.followed(&read,p,m,&w)?,strip.part,&w)?;
                        fold.push(if matches!(f,Followed::Curve {..}) { read.folding(&f,&w,&dw)? } else { Folding::Real });
                        let f = if turn { f.turned() } else { f };
                        ends.push([read.along(&f,0.,&w)?,read.along(&f,1.,&w)?]);
                        stood.push(match &f { Followed::Curve {on,..} | Followed::Stretch {on,..} => *on });
                    }
                    let joined = ends.windows(2).map(|x| distance(x[0][1],x[1][0]) <= JOINED*size).collect();
                    Ok(Shape {fold,joined,on:stood})
                };
                let shapes: Vec<Shape> = (a..=b).map(|m| shape(lives.instant(m))).collect::<Result<_,_>>()?;
                // **the span parted where a fold enters or leaves a curve** (`general`'s walls parted
                // at its events): each band of one shape from the instant it starts, halved to the
                // rounding of the roll between the two stations either side, to the instant it ends;
                // the walls of two bands one sheet across the instant between (`build::banded`)
                // (the first instant past `x`, whose shape is `here`, of another shape, before `y`)
                let parted = |here: &Shape,mut x: f64,mut y: f64| -> Result<(f64,f64),Unbuilt> {
                    for _ in 0..80 {
                        let m = 0.5*(x+y);
                        if m == x || m == y { break }
                        if shape(m)? == *here { x = m } else { y = m }
                    }
                    Ok((x,y))
                };
                let mut bands: Vec<([f64;2],Shape)> = Vec::new();
                let (mut start,mut here) = (lives.instant(a),shapes[0].clone());
                for m in a..b {
                    let (mut x,y) = (lives.instant(m),lives.instant(m+1));
                    // (as often as it changes between the two stations)
                    while here != shapes[(m+1-a) as usize] {
                        let (end,next) = parted(&here,x,y)?;
                        if !(next < y) && shape(next)? == here { break }
                        bands.push(([start,end],std::mem::replace(&mut here,shape(next)?)));
                        (start,x) = (next,next);
                    }
                }
                bands.push(([start,lives.instant(b)],here));
                // (an instant read within the rounding of an event reads either shape, the feet it is
                // read from warm from what was read before: two bands of one shape either side of a
                // sliver of another, or of the same, are one)
                let grain = 1e-6*lives.t/STATIONS as f64;
                let mut k = 1;
                while k < bands.len() {
                    if bands[k].0[1]-bands[k].0[0] <= grain && k+1 < bands.len() && bands[k+1].1 == bands[k-1].1 {
                        let next = bands.remove(k+1);
                        bands.remove(k);
                        bands[k-1].0[1] = next.0[1];
                    } else if bands[k].1 == bands[k-1].1 || bands[k].0[1]-bands[k].0[0] <= grain {
                        let this = bands.remove(k);
                        bands[k-1].0[1] = this.0[1];
                    } else { k += 1 }
                }
                if crate::debug() && bands.len() > 1 {
                    for (span,shape) in &bands {
                        let folded: Vec<(usize,Folding)> = shape.fold.iter().enumerate().filter(|x| *x.1 != Folding::Real).map(|(k,&f)| (run[k].life,f)).collect();
                        let apart: Vec<usize> = shape.joined.iter().enumerate().filter(|x| !*x.1).map(|x| run[x.0].life).collect();
                        eprintln!("smooth: a band of a run's span [{a}, {b}] over [{}, {}]: {folded:?}, apart after {apart:?}",span[0],span[1])
                    }
                }
                let first_band = banded;
                for (band,(span,shape)) in bands.into_iter().enumerate() {
                    let band = first_band+band;
                    banded = band+1;
                    let mut part = Part {run:Vec::new(),fold:Vec::new(),tags:Vec::new(),span,whole,band};
                    let mut parts: Vec<Part> = Vec::new();
                    let close = |part: &mut Part,parts: &mut Vec<Part>| if !part.run.is_empty() {
                        parts.push(Part {run:std::mem::take(&mut part.run),fold:std::mem::take(&mut part.fold),tags:std::mem::take(&mut part.tags),..*part})
                    };
                    for (k,&strip) in run.iter().enumerate() {
                        let (p,turn) = (strip.life,strip.back);
                        // (a piece no longer joined to the one before: a run of its own from it)
                        if k > 0 && !shape.joined[k-1] { close(&mut part,&mut parts) }
                        let fold = match shape.fold[k] {
                            Folding::Real => None,
                            Folding::Folded(e) => Some(e),
                            Folding::Gone => { close(&mut part,&mut parts); continue }
                            Folding::Buried => {
                                if crate::debug() { eprintln!("smooth: piece {p} buried past its fold over [{}, {}]: left out",span[0],span[1]) }
                                close(&mut part,&mut parts);
                                continue
                            }
                            Folding::Mixed => return Err(Unbuilt::failed(format!("a contact curve folded more than once, over [{}, {}]: its wall \
                                not parted there yet",span[0],span[1]))),
                        };
                        // (its end walked first, and last)
                        let first_end = if turn { 1 } else { 0 };
                        if fold == Some(first_end) { close(&mut part,&mut parts) }
                        if crate::debug() && fold.is_some() { eprintln!("smooth: piece {p} clipped at its fold, end {fold:?}, over [{}, {}]",span[0],span[1]) }
                        part.run.push(strip);
                        part.fold.push(fold);
                        part.tags.push(strip.tag);
                        if fold == Some(1-first_end) { close(&mut part,&mut parts) }
                    }
                    close(&mut part,&mut parts);
                    runs_read.extend(parts);
                }
            }
        }
    }
    // every orbit reaching the blank in a window (a piece carried onto no other and made of none, at
    // an end of the tool where its contact ends, is its neighbour's a period on or back)
    for p in 0..first.pieces.len() {
        if reaches[p].is_empty() || taken.contains(&orbit[p]) { continue }
        if lives.next[p].is_some() || lives.before[p].is_some() {
            let within: Vec<i64> = reaches[p].iter().filter(|x| x.1).map(|x| x.0).collect();
            if within.is_empty() { continue }
            *lost = true;
            return Err(Unbuilt::failed(format!("a piece of the contact within the blank's reach in no window of one period of its path: \
                piece {p}, {:?}, within at stations {}..{}",first.pieces[p],within[0],within[within.len()-1])))
        }
        if crate::debug() { eprintln!("smooth: piece {p}, reaching the blank at stations {:?} and carried onto none, in no window",reaches[p]) }
    }
    if runs_read.is_empty() { return Ok(None) }
    let names = |run: &[Strip]| -> Vec<String> { run.iter().map(|x| match &first.pieces[lives.lives[x.life].0] {
        Held::Curve {group,..} => format!("contact curve on group {group}"),Held::Stretch {chain,..} => format!("contact stretch of chain {chain}") }).collect() };
    let mut turns: Vec<f64> = Vec::new();
    let x_axis = {
        let first_part = &runs_read[0];
        let probe = Walls {read:&read,lives:&lives,path,run:first_part.run.clone(),fold:first_part.fold.clone(),span:first_part.span};
        let row = super::fit::Chart::row(&probe,0.5)?;
        let q = sub(super::fit::Chart::point(&probe,&row,0,0.5)?,o);
        let q = sub(q,scale(z,dot(q,z)));
        if norm(q) > 0. { crate::util::space::unit(q) } else { return Ok(None) }
    };
    let y_axis = crate::util::space::cross(z,x_axis);
    // each run's walls, band by band, one sheet (`build::banded`)
    let mut bands: Vec<Vec<Vec<(crate::nurbs::Net,String,usize)>>> = Vec::new();
    for (i,part) in runs_read.iter().enumerate() {
        if crate::debug() { eprintln!("smooth: a run of {} pieces over [{:.6}, {:.6}]: {:?} {:?}",part.run.len(),part.span[0],part.span[1],names(&part.run),part.run) }
        let walls = Walls {read:&read,lives:&lives,path,run:part.run.clone(),fold:part.fold.clone(),span:part.span};
        let nets = super::fit::fitted(&names(&part.run),&walls,0.25*tol)?;
        if bands.len() <= part.band { bands.resize(part.band+1,Vec::new()) }
        bands[part.band].push(nets.into_iter().zip(names(&part.run)).zip(part.tags.iter().copied()).map(|((n,s),t)| (n,s,t)).collect());
        if runs_read.get(i+1).is_none_or(|next| next.whole != part.whole) {
            let tags: Vec<usize> = bands.iter().flatten().flatten().map(|x| x.2).collect();
            let whole = crate::build::banded(std::mem::take(&mut bands),if touching[part.whole].is_empty() { 0. } else { JOINED*tool.size() }).map_err(|e| Unbuilt::Failed(e.saying(|e| format!("the smooth tool's walls: {e}"))))?;
            let (sheets,met) = apart(&whole,&tags,&touching[part.whole],reach,tol);
            candidates.extend(sheets);
            given.extend(met);
        }
        // (the turns about the observer's axis the run's walls take within the reach)
        let rows: Vec<Result<Vec<f64>,Unbuilt>> = crate::util::par::indices(SPREAD[0]+1,|i| {
            let row = super::fit::Chart::row(&walls,i as f64/SPREAD[0] as f64)?;
            let mut out = Vec::new();
            for e in 0..part.run.len() {
                for j in 0..=SPREAD[1] {
                    let p = super::fit::Chart::point(&walls,&row,e,j as f64/SPREAD[1] as f64)?;
                    if reach.holds(dot(sub(p,o),z),crate::geom::off_axis(p,o,z)) == Some(true) {
                        let q = sub(p,o);
                        out.push(dot(q,y_axis).atan2(dot(q,x_axis)));
                    }
                }
            }
            Ok(out)
        });
        for r in rows { turns.extend(r?) }
    }
    let pitch = TAU/per.copies as f64;
    if let Some(sector) = reach.sector_holding(x_axis,&turns,pitch) {
        return Ok(Some(super::generated::Generated {candidates,sector:Some((sector,per.copies)),given,across:None}))
    }
    // **else a latent plug** (`closed::plug_cut`): one copy's runs may bound parts of two of the
    // sweep's copies within the reach (a tooth space's flank swept a period before the other), so
    // the walls of the copies either side are given with it, and the shells they close within the
    // reach are the sweep's parts the plug is made of
    let copies = |c: std::ops::RangeInclusive<i64>| {
        let (mut out,mut met) = (Vec::new(),Vec::new());
        for c in c {
            let g = crate::geom::Rigid::turn(per.o,per.z,per.step*c as f64);
            out.extend(candidates.iter().map(|b| b.moved(&g)));
            met.extend(given.iter().map(|x| crate::topo::Given {surfaces:x.surfaces.each_ref().map(|s| s.moved(&g)),
                curves:x.curves.iter().map(|c| c.moved(&g)).collect(),touches:x.touches.iter().map(|&p| g.point(p)).collect()}));
        }
        (out,met)
    };
    // **and where the copies overlap in the reach, no one of them a plug**, the walls of every copy
    // that comes into one sector, a pitch from the middle of this one's turns (`generated::Across`)
    let across = match (*reach,super::trim::spread(&turns)) {
        (Reach::Turned {o,z,inner,r,span,lean},Some((first,lo,hi))) => {
            let aside = ((hi-lo)/pitch).ceil() as i64+1;
            let n = per.copies as i64;
            let (candidates,given) = copies(if 2*aside+1 >= n { 0..=n-1 } else { -aside..=aside });
            Some(super::generated::Across {candidates,given,within:Reach::Sector {o,z,x:x_axis,inner,r,span,lean,from:first+0.5*(lo+hi),pitch}})
        }
        _ => None,
    };
    let (out,met) = copies(-(PLUGGED as i64)..=PLUGGED as i64);
    Ok(Some(super::generated::Generated {candidates:out,sector:Some((*reach,per.copies)),given:met,across}))
}

/// Radius and height are invariant under every observer turn. A
/// contact sheet whose Bézier boxes all miss the enlarged ring can
/// contribute no crossing in any copy. Retain the *whole* rims of
/// every remaining sheet: a branch can enter from beyond the stock.
fn reaches_ring(face: &Brep,reach: &Reach,tol: f64) -> bool {
    let crate::geom::Surface::BSpline(_,net) = &face.faces()[0].surface else { return true };
    let bounds = reach.bounds();
    crate::nurbs::net_index(net).boxes.iter().any(|b| reach.reaches(bounds,(b.lo,b.hi),4.*tol))
}

/// **A run's walls apart, piece by piece** (`candidates`): the sheet `build::banded` made of them,
/// its faces tagged by the piece each carries on (`tags`, in its faces' order), parted into one
/// sheet a piece — each piece's walls across its bands together — so the trim meets the walls of
/// two pieces as it meets any two candidates' (a piece's wall clipped at its fold crossing its
/// neighbour's beside the instant it was clipped, #1068); and every two faces of two pieces that
/// share an edge or a corner given their meeting (`topo::Given`), as the general road gives two
/// walls sharing a rail theirs: the edges they share, along which the two are tangent — the root
/// both pieces end at, carried — and their crossings beside those (`general::beside_rails`, each
/// branch ended on the rail where the walls touch, `general::ended_on_rails`), the edges of the
/// two pieces' whole sheets the rails each is read off; two faces meeting at a corner and nowhere
/// else given that corner, touching.
fn apart(whole: &Brep,tags: &[usize],touching: &[([usize;2],crate::geom::Curve)],reach: &Reach,tol: f64) -> (Vec<Brep>,Vec<crate::topo::Given>) {
    use std::collections::{BTreeMap,BTreeSet};
    use crate::geom::Curve;
    let nf = whole.faces().len();
    let of = |keep: &dyn Fn(usize) -> bool| -> Brep { whole.sub(&(0..nf).filter(|&f| keep(f)).map(FaceId::new).collect::<Vec<_>>()) };
    let pieces: BTreeSet<usize> = tags.iter().copied().collect();
    if pieces.len() < 2 { return (vec![whole.clone()],Vec::new()) }
    let sheets: Vec<Brep> = pieces.iter().map(|&t| of(&|f| tags[f] == t)).collect();
    // the edges two pieces share, by their two faces and by the two pieces
    let uses = whole.uses();
    let mut shared: BTreeMap<(usize,usize),Vec<Curve>> = BTreeMap::new();
    let mut rails: BTreeMap<(usize,usize),Vec<Curve>> = BTreeMap::new();
    for (e,us) in uses.iter().enumerate() {
        let EdgeCurve::Curve(c) = &whole.edges()[e].curve else { continue };
        let faces: BTreeSet<usize> = us.iter().map(|x| x.face.index()).collect();
        let faces: Vec<usize> = faces.into_iter().collect();
        for (i,&a) in faces.iter().enumerate() { for &b in &faces[i+1..] {
            if tags[a] == tags[b] { continue }
            shared.entry((a,b)).or_default().push(c.clone());
            let key = (tags[a].min(tags[b]),tags[a].max(tags[b]));
            if !rails.get(&key).is_some_and(|r| r.contains(c)) { rails.entry(key).or_default().push(c.clone()) }
        } }
    }
    // (each face's corners, and each face alone, read once for every pair it is in)
    let corners: Vec<BTreeSet<VertexId>> = whole.faces().iter().map(|f| f.loops.iter().flatten().flat_map(|c| whole[c.edge].v).collect()).collect();
    let alone: Vec<Brep> = crate::util::par::indices(nf,|f| whole.sub(&[FaceId::new(f)]));
    let reaches = crate::util::par::map(&alone,|f| reaches_ring(f,reach,tol));
    let given: Vec<Vec<crate::topo::Given>> = crate::util::par::indices(nf,|a| {
        let mut out = Vec::new();
        for b in a+1..nf {
            if tags[a] == tags[b] { continue }
            let at: Vec<VertexId> = corners[a].intersection(&corners[b]).copied().collect();
            let along = shared.get(&(a,b)).cloned().unwrap_or_default();
            // (two walls known to touch along a curve, and nowhere else)
            if let Some((_,c)) = touching.iter().find(|x| x.0 == [tags[a],tags[b]] || x.0 == [tags[b],tags[a]]) {
                if !at.is_empty() { out.push(crate::topo::Given {surfaces:[whole.faces()[a].surface.clone(),whole.faces()[b].surface.clone()],curves:vec![c.clone()],touches:Vec::new()}) }
                continue
            }
            let (sa,sb) = (&whole.faces()[a].surface,&whole.faces()[b].surface);
            let (fa,fb) = (&alone[a],&alone[b]);
            let near: &[Curve] = rails.get(&(tags[a].min(tags[b]),tags[a].max(tags[b]))).map_or(&[],|r| r.as_slice());
            if at.is_empty() && along.is_empty() {
                // (**a branch born at a corner runs on past the faces that share it**: over a tangency
                // the two walls part so slowly that it is not through a band of either before the
                // next, where they share no corner)
                if touching.is_empty() || near.is_empty() || !(reaches[a] && reaches[b]) { continue }
                let curves = super::general::beside_rails_either_way(fa,sa,fb,sb,near,tol);
                if !curves.is_empty() { out.push(crate::topo::Given {surfaces:[sa.clone(),sb.clone()],curves,touches:Vec::new()}) }
                continue
            }
            let mut curves = along;
            let shared: Vec<V> = at.iter().map(|&v| whole[v].point()).collect();
            if reaches[a] && reaches[b] {
                let beside = if touching.is_empty() { super::general::beside_rails(fa,sa,fb,sb,near,&[],tol) } else { super::general::beside_rails_either_way(fa,sa,fb,sb,near,tol) };
                curves.extend(beside.into_iter()
                    .map(|c| super::general::ended_on_rails(c,fa,sa,fb,sb,near,tol))
                    .flat_map(|c| super::general::ended_at_corners(c,fa,sa,fb,sb,&shared,if touching.is_empty() { super::general::SHORT } else { tangency::SHORT },tol)));
            }
            let touches = if curves.is_empty() { at.iter().map(|&v| whole[v].point()).collect() } else { Vec::new() };
            if crate::debug() { eprintln!("smooth: faces {a} and {b} of pieces {} and {} given {} curves, {} touches",tags[a],tags[b],curves.len(),touches.len()) }
            out.push(crate::topo::Given {surfaces:[sa.clone(),sb.clone()],curves,touches});
        }
        out
    });
    (sheets,given.into_iter().flatten().collect())
}

/// **The runs of the contact whose walls are built** (`candidates`): pieces one after another along
/// the contact's paths at one instant (`paths`), each near the reach (`near`) at some instant of its
/// life, one of each orbit (`orbit`: the pieces a period carries onto one another, `next`). First
/// the runs of windows of one period — as many pieces as a period carries each along the path, the
/// first near the reach and the last not, so no run of them wraps round the window. The contact's
/// paths come apart and join the other way along a tapered tool, as they do over a piece's life
/// (a gap between two stretches closed and opened again, `Smooth::advance`), so a piece stands in
/// other company at one turn of the tool than at another: of the windows at every turn the one with
/// the most pieces within the reach (`within`) is taken, the first along the paths of as many, then
/// the next of those that hold none of its orbits.
fn chosen(paths: &[Vec<(usize,bool)>],next: &[Option<usize>],orbit: &[usize],near: &dyn Fn(usize) -> bool,within: &dyn Fn(usize) -> bool) -> Vec<Vec<(usize,bool)>> {
    let mut windows: Vec<&[(usize,bool)]> = Vec::new();
    for line in paths {
        let n = line.len();
        let at: std::collections::BTreeMap<usize,usize> = line.iter().enumerate().map(|(i,&(p,_))| (p,i)).collect();
        // (how far along the path a period carries each piece, where it carries it along the path)
        let shift: Vec<Option<i64>> = (0..n).map(|i| next[line[i].0].and_then(|q| at.get(&q)).map(|&k| k as i64-i as i64)).collect();
        for i0 in 0..n {
            let Some(d) = shift[i0].filter(|&d| d != 0) else { continue };
            let len = d.unsigned_abs() as usize;
            if i0+len > n || !(i0..i0+len).all(|i| shift[i] == Some(d)) || !near(line[i0].0) || near(line[i0+len-1].0) { continue }
            windows.push(&line[i0..i0+len]);
        }
    }
    let most = |w: &[(usize,bool)]| w.iter().filter(|x| within(x.0)).count();
    windows.sort_by_key(|w| std::cmp::Reverse(most(w)));
    let mut taken: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    for w in windows {
        if w.iter().any(|x| near(x.0) && taken.contains(&orbit[x.0])) { continue }
        for run in w.split(|x| !near(x.0)).filter(|r| !r.is_empty()) {
            taken.extend(run.iter().map(|x| orbit[x.0]));
            out.push(run.to_vec());
        }
    }
    out
}

/// How many copies either side of a window's are given with its walls for a plug (`candidates`).
const PLUGGED: usize = 2;

/// **The contact's paths** (`candidates`): its pieces end to end, each root an end of one curve and
/// one stretch, each piece walked from the end it shares with the one before (`true` where that is
/// its second end); from a chain's end where a path has one. Refused where a root ends other than
/// two pieces.
fn contact_paths(state: &State) -> Result<Vec<Vec<(usize,bool)>>,Unbuilt> {
    let ends = |p: usize| -> [Tie;2] { match &state.pieces[p] { Held::Curve {ends,..} => ends.map(Tie::Root),Held::Stretch {ends,..} => *ends } };
    let mut at: Vec<Vec<usize>> = vec![Vec::new();state.roots.len()];
    for p in 0..state.pieces.len() { for t in ends(p) { if let Tie::Root(k) = t { at[k].push(p) } } }
    if at.iter().any(|x| x.len() != 2) { return Err(Unbuilt::failed("a root of the contact ends other than one curve and one stretch")) }
    let mut used = vec![false;state.pieces.len()];
    let mut out = Vec::new();
    let starts: Vec<usize> = (0..state.pieces.len()).filter(|&p| ends(p).iter().any(|t| matches!(t,Tie::Tip {..}))).chain(0..state.pieces.len()).collect();
    for start in starts {
        if used[start] { continue }
        // (walked from its tip, or from its first end round a loop)
        let mut turn = matches!(ends(start)[1],Tie::Tip {..}) && !matches!(ends(start)[0],Tie::Tip {..});
        let mut line = Vec::new();
        let mut p = start;
        loop {
            used[p] = true;
            line.push((p,turn));
            let out_end = ends(p)[if turn { 0 } else { 1 }];
            let Tie::Root(k) = out_end else { break };
            let q = if at[k][0] == p { at[k][1] } else { at[k][0] };
            if used[q] { break }
            turn = ends(q)[1] == Tie::Root(k);
            p = q;
        }
        out.push(line);
    }
    Ok(out)
}
