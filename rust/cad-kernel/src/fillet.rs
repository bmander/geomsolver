//! **A ball rolled along a closed traced loop** (issue #66, rung 2): where two analytic faces meet
//! on a loop no line or circle carries — a pipe tee's crotch, a rod through an inclined plate — a
//! ball of radius `r` touching both rolls with its centre on the meeting of the two surfaces
//! offset by `r` (`Surface::offset`), traced. Its face is the canal swept by the ball's arc between
//! the two contacts, fitted as a B-spline net within a stated bar; the piece of material it rounds
//! is bounded by that face and the two strips of the faces between the loop and the contacts,
//! built here with its edges shared by construction (nothing intersected). A body takes it by the
//! Boolean, which follows the canal's tangent contact with each face along the edge it lies in.
use crate::{About,KernelError,Witness};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{around,tolerance,Curve,Frame,Offset,Rigid,Surface,Uv,V};
use super::nurbs::{fit_curve,fit_net_refined,BSpline,Net};
use super::query::Located;
use super::topo::{reverse_loop,unwrap,Brep,Coedge,EdgeCurve,EdgeId,Editor,Face,Pcurve,VertexId};
use crate::util::space::{add,cross,distance,distance_squared,dot,norm,scale,slerp,sub,unit};
use std::sync::Arc;
use crate::tolerant::Tol;
use crate::plane_parallel::PlaneParallel;

mod overrun;
mod past;
mod smooth;
pub use smooth::{hands_on,rolls_cut,rolls_on,rolls_over};
pub(crate) use smooth::{roll_whole,whole_key};

const TAU: f64 = std::f64::consts::TAU;
/// Faces nearer parallel than this (radians, either way) meet at no edge a ball can round.
const MIN_TURN: f64 = std::f64::consts::PI/180.;

/// A rolled fillet: its piece of material, the spine the ball's centre runs along (closed, its
/// parameter over `[0, 1]`), whether the material is added (concave) and how far the corner
/// stands from the spine at most; all in the boundary's own units.
#[derive(Clone,Debug)]
pub struct Rolled {
    pub piece: Brep,
    /// The edges of the boundary it rolled along: the loop between the two faces.
    pub chain: Vec<usize>,
    pub spine: BSpline,
    /// Where the ball touches each face, over the spine's parameter.
    pub contacts: [BSpline;2],
    pub concave: bool,
    pub r: f64,
    pub reach: f64,
    /// Where a run that ends is cut off, at each end; empty for a closed loop.
    pub trims: Vec<Trim>,
}


/// The run of `b`'s edges nearest `at` between two faces, as a ball rolled along it or a flat cut
/// along it reads it: the faces either side (each with every face on its surface the same way
/// out), the run's edges (closing on itself, or ending at the two vertices `stops`), the uses of
/// every edge and the faces each bounds (`by`), the edge's middle `p` and the directions into each face from there, whether the edge is concave, and the way each surface is offset toward the region
/// (`sides`).
#[derive(Clone)]
struct Meeting<'b> {
    uses: Vec<Vec<(usize,usize,usize)>>,
    by: Vec<Vec<usize>>,
    faces: [&'b Face;2],
    sides_faces: [Vec<usize>;2],
    chain: Vec<usize>,
    stops: Vec<u32>,
    p: V,
    into: [V;2],
    theta: f64,
    /// Where the faces meet tangent or nearly (`theta` under `MIN_TURN`, a knife edge), how they
    /// part; none where they meet at a corner.
    parting: Option<Parting>,
    concave: bool,
    sides: [f64;2],
    surfaces: [Surface;2],
    names: String,
}

/// How the faces of a knife edge part: across the run a step `s` in from it they stand `θ s + kappa
/// s² / 2` apart, and `out` is the first face's outward normal at the edge.
#[derive(Clone,Copy)]
struct Parting {
    kappa: f64,
    out: V,
}

fn meeting<'b>(b: &'b Brep,at: V,tol: f64) -> Result<Meeting<'b>,KernelError> {
    let located = Located::new(b,tol);
    // the uses of every edge
    let mut uses: Vec<Vec<(usize,usize,usize)>> = vec![Vec::new();b.edges().len()];
    for (fi,f) in b.faces().iter().enumerate() {
        for (li,l) in f.loops.iter().enumerate() { for (ci,c) in l.iter().enumerate() { uses[c.edge.index()].push((fi,li,ci)); } }
    }
    // the edge nearest `at` between two faces
    let nearest = (0..b.edges().len()).filter(|&e| matches!(uses[e].as_slice(),[x,y] if x.0 != y.0))
        .filter_map(|e| { let EdgeCurve::Curve(c) = &b.edges()[e].curve else { return None };
            let mut t = c.inverse(at);
            if let Some(p) = c.period() { t = around(t,b.edges()[e].t[0],p); }
            let t = t.clamp(b.edges()[e].t[0],b.edges()[e].t[1]);
            Some((distance(c.point(t),at),e)) })
        .min_by(|x,y| x.0.total_cmp(&y.0)).ok_or_else(|| KernelError::failed("no edge to roll a ball along"))?.1;
    let [(fa,la,ca),(fb,_,_)] = [uses[nearest][0],uses[nearest][1]];
    let (face_a,face_b) = (&b.faces()[fa],&b.faces()[fb]);
    let names = || format!("`{}` with `{}`",face_a.name,face_b.name);
    // a ball's centre stands off each face along its normal: a sheet's offset is read by its signed
    // distance (`Surface::parallel`), a spline or an ellipse swept along a line as the sheet it is,
    // either turned as the surface its parallel turns, a drafted curve's side as the draft it is,
    // and a surface with no offset read (any other curve swept or turned, any other blend, a
    // family's wall, an image) is not rounded yet
    for f in [face_a,face_b] {
        if !f.surface.has_parallel() {
            return Err(KernelError::failed(format!("`{}` ({}) has no offset read yet, so no ball rolls on it: planes, cylinders, cones, \
                spheres, tori, B-spline sheets, a spline or an ellipse swept along a line or turned and a drafted curve's side are \
                rounded",f.name,f.surface.kind())));
        }
    }
    // each side: every face on its surface, the same way out (a face split at its seam is one
    // face to the ball)
    let on = |f: usize| (0..b.faces().len()).filter(|&g| one_surface(b,f,g,tol)).collect::<Vec<usize>>();
    let mut sides_faces = [on(fa),on(fb)];
    // a side whose face is one of several cut from one sheet, each net going on in the next's: the
    // sheet whole, its faces one side to the ball (`ring`)
    let mut joined: [Option<Surface>;2] = [None,None];
    for k in 0..2 {
        if let Some((faces,sheet)) = ring(b,&uses,&sides_faces[k],&sides_faces[1-k],tol) {
            sides_faces[k] = faces;
            joined[k] = Some(sheet);
        }
    }
    // the run: the edges between these two sides reached from this one through their vertices,
    // closing on itself or ending at two vertices
    let between: Vec<usize> = (0..b.edges().len()).filter(|&e| match uses[e].as_slice() {
        [x,y] => (0..2).any(|k| sides_faces[k].contains(&x.0) && sides_faces[1-k].contains(&y.0)),
        _ => false,
    }).collect();
    let mut chain = vec![nearest];
    let mut k = 0;
    while k < chain.len() {
        let vs = b.edges()[chain[k]].v;
        for &e in &between {
            if !chain.contains(&e) && b.edges()[e].v.iter().any(|v| vs.contains(v)) { chain.push(e); }
        }
        k += 1;
    }
    chain.sort();
    let mut degree = std::collections::BTreeMap::<u32,usize>::new();
    for &e in &chain { for v in b.edges()[e].v { *degree.entry(v.raw()).or_default() += 1; } }
    let stops: Vec<u32> = degree.iter().filter(|(_,&d)| d % 2 != 0).map(|(&v,_)| v).collect();
    if !(stops.is_empty() || stops.len() == 2 && degree.values().all(|&d| d <= 2)) {
        // (a meeting branches only where the two surfaces touch: there they are tangent, and no
        // ball touches both through it, of any size)
        return Err(KernelError::failed(format!("the meeting of {} branches where the two touch: no ball rolls through a point where they \
            are tangent",names())));
    }
    // the faces' outward normals and the directions into each from the edge, at its middle
    let e = &b.edges()[nearest];
    let EdgeCurve::Curve(curve) = &e.curve else { return Err(KernelError::failed(format!("{} meet at a point",names()))) };
    let mid = 0.5*(e.t[0]+e.t[1]);
    let p = curve.point(mid);
    let tangent = unit(curve.tangent(mid));
    let outward = |fi: usize| -> Result<V,KernelError> {
        let f = &b.faces()[fi];
        let n = f.surface.normal(located.uv(fi,p)).ok_or_else(|| KernelError::failed(format!("`{}` has no normal where it is rounded",f.name)))?;
        Ok(if f.reversed { scale(n,-1.) } else { n })
    };
    let (na,nb) = (outward(fa)?,outward(fb)?);
    let reversed_a = b.faces()[fa].loops[la][ca].reversed;
    let ta = if reversed_a { scale(tangent,-1.) } else { tangent };
    let da = unit(cross(na,ta));
    let db = unit(cross(nb,scale(ta,-1.)));
    let theta = dot(da,db).clamp(-1.,1.).dacos();
    // (how nearly flat is too flat depends on what is put there: a ball's radius, a flat's legs;
    // said where it is known, `flat_enough`)
    if !(theta < std::f64::consts::PI) {
        return Err(KernelError::failed(format!("{} meet too nearly flat to round",names())));
    }
    // **a knife edge** (brep-bench's fillet/half-round-groove-knife-edges): faces meeting tangent,
    // or all but, their outward normals opposed — a wall going on into a groove as wide as the
    // block, a cylinder laid on a plate — part across the run only as they curve apart. Which way
    // the corner turns, and how fast the faces part, is read a step in from the edge along each:
    // the second face's point stands off the first's along the first's normal by `theta h + κ h²
    // / 2`, outward where the corner holds no material (concave), inward where it does
    let (concave,parting) = if theta > MIN_TURN { (dot(db,na) > 0.,None) } else {
        // (the step a thousandth of the body, grown tenfold to a tenth of it until the faces stand
        // clear of the tolerance: a step short against a tight face, which it would wrap round, and
        // long enough to read one that parts gently)
        let gap_at = |h: f64| {
            let step = |fi: usize,d: V| { let q = add(p,scale(d,h)); b.faces()[fi].surface.point(located.uv(fi,q)) };
            dot(sub(step(fb,db),step(fa,da)),na)
        };
        // (faces that do not part within a step's reach are one surface to the ball)
        let apart = || KernelError::failed(format!("{} meet tangent and do not part: no ball stands between them",names()));
        let Some((gap,h)) = [1e-3,1e-2,1e-1].map(|f| f*b.size()).into_iter().map(|h| (gap_at(h),h))
            .find(|(g,_)| g.abs() > 1e2*tol) else { return Err(apart()) };
        let kappa = 2.*(gap.abs()-theta*h)/(h*h);
        if !(kappa > 0.) { return Err(apart()) }
        (gap > 0.,Some(Parting {kappa,out:na}))
    };
    // each surface offset by `r` toward the ball: along its outward normal at a concave edge
    let side = |f: &Face| { let out = if f.reversed { -1. } else { 1. }; if concave { out } else { -out } };
    let sides = [side(face_a),side(face_b)];
    let [ja,jb] = joined;
    let surfaces = [ja.unwrap_or_else(|| face_a.surface.clone()),jb.unwrap_or_else(|| face_b.surface.clone())];
    let by: Vec<Vec<usize>> = uses.iter().map(|u| u.iter().map(|x| x.0).collect()).collect();
    Ok(Meeting {uses,by,faces:[face_a,face_b],sides_faces,chain,stops,p,into:[da,db],theta,parting,concave,
        sides,surfaces,names:names()})
}

impl Meeting<'_> {
    /// The seed of a ball's centre of radius `r`, the offsets' meeting read exactly from there: into
    /// the corner along the faces' bisector, `r / sin(θ/2)` between faces meeting at a corner; at a
    /// knife edge as far as the faces stand `2r` apart, `θ s + κ s² / 2 = 2r`, and `r` off the first
    /// face toward the ball.
    fn centre_guess(&self,r: f64) -> V {
        let bisector = unit(add(self.into[0],self.into[1]));
        match self.parting {
            None => add(self.p,scale(bisector,r/(0.5*self.theta).dsin())),
            Some(Parting {kappa,out}) => {
                let t = self.theta;
                let depth = 4.*r/(t+(t*t+4.*kappa*r).sqrt());
                add(add(self.p,scale(bisector,depth)),scale(out,if self.concave { r } else { -r }))
            }
        }
    }
}

/// **A side of faces cut from one sheet** (brep-bench's `fillet/nurbs-cylinder-rim`, its side a
/// NURBS cut in two by `build::grid_sheet`): the faces `side` (on one B-spline surface) and every
/// face across an edge from them, not of `other`, on a net that goes on where theirs ends along `u`
/// (`Net::joined_u`), one after another as far as they go — and the sheet they are together, its
/// nets joined. A ball rolls on the sheet as on one face: its offset is the whole sheet's, which
/// no face's own net carried on by its polynomials is. `None` where no face goes on so.
fn ring(b: &Brep,uses: &[Vec<(usize,usize,usize)>],side: &[usize],other: &[usize],tol: f64) -> Option<(Vec<usize>,Surface)> {
    let Surface::BSpline(frame,net) = &b.faces()[side[0]].surface else { return None };
    let net_of = |f: usize| match &b.faces()[f].surface { Surface::BSpline(g,n) if g == frame => Some(n.clone()),_ => None };
    let (bar,reversed) = (1e3*tol.max(1e-12),b.faces()[side[0]].reversed);
    let mut faces: Vec<usize> = side.to_vec();
    let mut sheet: Net = (**net).clone();
    loop {
        // a face across an edge of the ring so far, not yet in it
        let next = faces.iter().flat_map(|&f| b.faces()[f].loops.iter().flatten().map(|c| c.edge.index()))
            .flat_map(|e| uses[e].iter().map(|u| u.0))
            .filter(|&g| !faces.contains(&g) && !other.contains(&g) && b.faces()[g].reversed == reversed)
            .find_map(|g| {
                let n = net_of(g)?;
                // The shared row is only position continuity. Check the tangent planes there
                // once each order of the nets has been matched.
                let join = |a: &Net,b: &Net| a.joined_u(b,bar).filter(|_| continues_across_u(a,b,bar));
                join(&sheet,&n).or_else(|| join(&n,&sheet)).map(|s| (g,s))
            });
        let Some((g,s)) = next else { break };
        faces.push(g);
        sheet = s;
    }
    (faces.len() > side.len()).then(|| (faces,Surface::BSpline(*frame,Arc::new(sheet))))
}

/// Check the tangent planes on the interiors of the shared edge's knot spans. Read the
/// normal turn as a transverse displacement over the shorter adjacent span, against
/// the same joint tolerance used to match the row.
fn continues_across_u(a: &Net,b: &Net,tol: f64) -> bool {
    let a_end = a.domain()[0][1];
    let b_start = b.domain()[0][0];
    let Some(a_prev) = a.uknots.iter().rev().copied().find(|&k| k < a_end) else { return false };
    let Some(b_next) = b.uknots.iter().copied().find(|&k| k > b_start) else { return false };
    let (a_span,b_span) = (a_end-a_prev,b_next-b_start);
    let samples = 2*a.dv+1;
    a.vknots.windows(2).zip(b.vknots.windows(2)).filter(|(av,bv)| av[0] < av[1] && bv[0] < bv[1])
        .all(|(av,bv)| (1..=samples).all(|i| {
            let t = i as f64/(samples+1) as f64;
            let across = |n: &Net,u: f64,v: &[f64]| {
                let (_,su,sv) = n.d1(u,v[0]+t*(v[1]-v[0]));
                cross(su,unit(sv))
            };
            let na = across(a,a_end,av);
            let nb = across(b,b_start,bv);
            let (ma,mb) = (norm(na),norm(nb));
            dot(na,nb) > 0. && norm(cross(na,nb))*(ma*a_span).min(mb*b_span) <= tol*ma*mb
        }))
}

/// **Where the run a ball or a flat makes along a side in pieces ends**, of which the edges `run` are a
/// stretch: `sides` the faces either side a statement names. A ball or a flat runs along a sheet cut
/// into faces as along one face (`ring`), and along the pieces of one surface (a drum of two flush
/// lengths, `one_surface`), so where a face the side goes on into, no face of `sides`,
/// meets the other side too, what is built reaches past what was asked, to these vertices (none, round
/// a loop): `run` is cut from it at its own ends that are none of them (`recipe::Whole`). `None`
/// where the run stays on the faces asked.
pub fn sheet_run(b: &Brep,run: &[usize],sides: [&[usize];2],tol: f64) -> Option<Vec<u32>> {
    let mut uses: Vec<Vec<(usize,usize,usize)>> = vec![Vec::new();b.edges().len()];
    for (fi,f) in b.faces().iter().enumerate() {
        for (li,l) in f.loops.iter().enumerate() { for (ci,c) in l.iter().enumerate() { uses[c.edge.index()].push((fi,li,ci)); } }
    }
    let past = (0..2).any(|k| {
        let mut own: Vec<usize> = run.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).filter(|f| sides[k].contains(f)).collect();
        own.sort();
        own.dedup();
        if own.is_empty() { return false }
        let Some((faces,_)) = ring(b,&uses,&own,sides[1-k],tol) else { return false };
        let meets = |f: usize| b.faces()[f].loops.iter().flatten().any(|c| uses[c.edge.index()].iter().any(|u| sides[1-k].contains(&u.0)));
        faces.into_iter().any(|f| !sides[k].contains(&f) && meets(f))
    });
    // (or a piece of a side's own surface at the run's end)
    let ends: std::collections::BTreeSet<u32> = run.iter().flat_map(|&e| b.edges()[e].v.map(VertexId::raw)).collect();
    let pieces = || b.edges().iter().enumerate().filter(|(_,e)| e.v.iter().any(|v| ends.contains(&v.raw())))
        .flat_map(|(e,_)| uses[e].iter().map(|u| u.0)).filter(|f| !sides.iter().any(|s| s.contains(f)))
        .any(|f| sides.iter().any(|s| s.iter().any(|&g| one_surface(b,g,f,tol))));
    if !(past || pieces()) { return None }
    let e = &b.edges()[*run.first()?];
    let m = meeting(b,e.point(0.5*(e.t[0]+e.t[1]),b.vertices()),tol).ok()?;
    (past || m.chain.iter().any(|e| !run.contains(e))).then_some(m.stops)
}

/// **Whether faces meeting nearly flat are creased enough for a ball of radius `r`**: the ball's
/// centre is where the faces' offsets meet, and two offsets turning through `τ = π − θ` from one
/// another meet where each is read to `tol` only within `tol / sin τ` across; the round stands off
/// the edge by `r (1 / sin(θ/2) − 1)`. Where that is no more than a hundred times as far as the
/// centre is read, the round is no shape the tolerance tells from the edge, and is refused: a
/// nearly flat ridge rounded by a radius large enough stands clear of it (179°, radius 180: the
/// round 0.0069 off the edge, its centre read within 6e-7), where no ball rounds a crease of a
/// thousandth of a degree.
fn flat_enough(m: &Meeting,r: f64,tol: f64) -> Result<(),KernelError> {
    let turn = std::f64::consts::PI-m.theta;
    if turn >= MIN_TURN { return Ok(()) }
    let read = tol/turn.dsin().max(f64::MIN_POSITIVE);
    let stands = r*(1./(0.5*m.theta).dsin()-1.);
    if !(stands > 100.*read) {
        return Err(KernelError::failed(format!("{} meet too nearly flat to round: a ball of radius {r} stands {stands:e} off their edge, \
            and its centre is read only to {read:e}",m.names)));
    }
    Ok(())
}

/// A curve read along `span` from `t0` as a smooth guide: a cubic through 257 of its points by
/// chord length. A trace's own parameter turns at every point it was marched through, which no
/// smooth fit follows; projected back point by point, the guide is exact and smooth between its
/// ends.
pub(super) fn smooth_guide(c: &Curve,t0: f64,span: f64) -> Option<BSpline> {
    let n = 256;
    let pts: Vec<V> = (0..=n).map(|k| c.point(t0+span*k as f64/n as f64)).collect();
    let mut ts = vec![0.];
    for w in pts.windows(2) { let last = *ts.last().unwrap(); ts.push(last+distance(w[0],w[1])); }
    let total = *ts.last().unwrap();
    let ts: Vec<f64> = ts.into_iter().map(|t| t/total).collect();
    super::nurbs::interpolate(&pts,&ts,3)
}

/// `smooth_guide`, its points even in how far `goes` goes along the span and not in the curve's own length:
/// what is read along it then changes as evenly.
fn guide_by(c: &Curve,t0: f64,span: f64,goes: &dyn Fn(f64) -> V) -> Option<BSpline> {
    const FINE: usize = 2048;
    let at = |i: usize| t0+span*i as f64/FINE as f64;
    let mut gone = vec![0.];
    let mut last = goes(at(0));
    for i in 1..=FINE { let x = goes(at(i)); gone.push(gone[i-1]+distance(last,x)); last = x; }
    let total = gone[FINE];
    let n = 256;
    let ts: Vec<f64> = (0..=n).map(|k| k as f64/n as f64).collect();
    let pts: Vec<V> = ts.iter().map(|&s| {
        let i = gone.partition_point(|&g| g < s*total).clamp(1,FINE);
        let within = (s*total-gone[i-1])/(gone[i]-gone[i-1]).max(f64::MIN_POSITIVE);
        c.point(t0+span*(i as f64-1.+within.clamp(0.,1.))/FINE as f64)
    }).collect();
    super::nurbs::interpolate(&pts,&ts,3)
}

/// **A canal fitted** (`canal_fitted`): its net, how far it misses the canal, its spine and how
/// far that misses the ball's centre, and its contacts.
pub(super) struct Canal { pub net: Net,pub err: f64,pub spine: BSpline,pub spine_err: f64,pub contacts: [BSpline;2] }

/// How many stretches along the run a canal is fitted over at first, and at most.
const CANAL_START: usize = 4;
const CANAL_MOST: usize = 4096;

/// The poles across a ball's section, each with its weight: the arc from `c + r e[0]` to
/// `c + r e[1]` about `c`, exactly — one rational quadratic span, its middle pole where the arc's
/// end tangents meet (`across`) weighted by the cosine of half its turn; two spans, each over half
/// the turn, where `halves` (a weight under a half, a turn past 120°, is a pole far off the arc).
/// None where the arc turns half round (the contacts opposite, no one arc between them).
fn arc_poles(c: V,e: [V;2],r: f64,halves: bool) -> Option<Vec<(V,f64)>> {
    let span = |a: V,b: V| -> Option<(V,f64)> {
        let k = 1.+dot(a,b);
        (k > 1e-12).then(|| (across(c,[a,b],r),(0.5*k).sqrt()))
    };
    let ends = [0,1].map(|k| (add(c,scale(e[k],r)),1.));
    if !halves { return Some(vec![ends[0],span(e[0],e[1])?,ends[1]]) }
    let s = add(e[0],e[1]);
    if !(norm(s) > 1e-9) { return None }
    let mid = unit(s);
    Some(vec![ends[0],span(e[0],mid)?,(add(c,scale(mid,r)),1.),span(mid,e[1])?,ends[1]])
}

/// **The canal fitted, every section its arc exactly** (`roll`, `roll_varying`, `spill`'s canal
/// beyond a seam): `ball(u)` the ball's centre, the directions from it to its contacts and its
/// radius at `u` over `[0, 1]`; `breaks` the `u` inside where the run goes on tangent into another
/// face — the section the piece is cut off at and the next piece starts from. Across, each section
/// is the rational quadratic arc (`arc_poles`), so the net is as many poles across as the arc has
/// spans, three, and misses nothing there. Along, the canal is fitted piece by piece between its
/// breaks and the pieces joined at the break's own section (`Net::joined_u`), a knot of the
/// degree's multiplicity, so the run and the next piece share that arc exactly and nothing fitted
/// past the cut reaches back before it (springrep's rolling balls' segments share theirs). Each
/// piece's rows of poles in homogeneous coordinates (its weight with it) are the cubics through its
/// sections at its sites, halved only between two where the piece misses the canal
/// (`nurbs::fit_refined`), not all over, by a tenth (`CANAL_FIT`) of `tol` or of the tolerance of
/// a boundary `size` across, whichever is the less: the caller may read the canal loosely, but its
/// contacts must lie on their faces as the boundary's own edges do. The miss is how far the net's point stands off the canal
/// — off the arc of the section whose plane holds it, a point slipped along the run read on the
/// section it slipped to — not off the canal's point at the same parameters, a slip along the
/// surface being none off it. The spine is the cubic through the centres at each piece's sites,
/// its own halved where it misses, joined alike. A net of cubics both ways, the arc fitted and
/// every stretch doubled, was 257 × 65 poles for brep-bench's fillet/bezier-dome-one-edge, 7e-9
/// off where 3.2e-8 was asked.
pub(super) fn canal_fitted(ball: &dyn Fn(f64) -> (V,[V;2],f64),tol: f64,size: f64,breaks: &[f64]) -> Option<Canal> {
    let tol = CANAL_FIT*tol.min(tolerance(size));
    // **each section's ball read once** (its foot on two offsets, or on a lip): the net's miss asks
    // it five times across, each refinement again of the stretches it keeps, and the spine at the
    // net's own sites
    let read: std::cell::RefCell<std::collections::BTreeMap<u64,(V,[V;2],f64)>> = Default::default();
    let ball = |u: f64| {
        if let Some(&b) = read.borrow().get(&u.to_bits()) { return b }
        let b = ball(u);
        read.borrow_mut().insert(u.to_bits(),b);
        b
    };
    let mut ends: Vec<f64> = breaks.iter().copied().filter(|&b| b > 1e-9 && b < 1.-1e-9).collect();
    ends.sort_by(f64::total_cmp);
    ends.dedup_by(|a,b| *a-*b <= 1e-9);
    let ends: Vec<f64> = [0.].into_iter().chain(ends).chain([1.]).collect();
    // each piece fitted over its own `s` in `[0, 1]`, its ends exactly the breaks, and carried to
    // them; `None` inside where a piece's arc turns past 120° and `halves` is not asked
    let fit = |halves: bool| -> Option<Option<Vec<Piece>>> {
        let mut pieces = Vec::new();
        for w in ends.windows(2) {
            let (a,b) = (w[0],w[1]);
            let at = move |s: f64| if s <= 0. { a } else if s >= 1. { b } else { a+(b-a)*s };
            let p = canal_piece(&|s| ball(at(s)),tol,halves)?;
            if p.wide && !halves { return Some(None) }
            let (uknots,knots) = (p.net.uknots.iter().map(|&k| at(k)).collect(),p.spine.knots.iter().map(|&k| at(k)).collect());
            let vknots = p.net.vknots.clone();
            pieces.push(Piece {net:p.net.with_knots(uknots,vknots),spine:p.spine.with_knots(knots),..p});
        }
        Some(Some(pieces))
    };
    // (one arc's span across, or two, for the whole canal: its pieces join row for row)
    let pieces = match fit(false)? { Some(p) => p,None => fit(true)??};
    let (err,spine_err) = pieces.iter().fold((0f64,0f64),|(e,s),p| (e.max(p.err),s.max(p.spine_err)));
    let mut it = pieces.into_iter();
    let Piece {mut net,mut spine,..} = it.next()?;
    for p in it {
        net = net.joined_u(&p.net,1e-9*(1.+norm(p.net.poles[0][0])))?;
        spine = spine.joined(&p.spine,1e-9*(1.+norm(p.spine.poles[0])))?;
    }
    let contacts = [0,net.poles[0].len()-1].map(|j| polynomial(net.column(j)));
    Some(Canal {net,err,spine,spine_err,contacts})
}

/// One piece of a canal between its breaks (`canal_piece`): its net and spine, how far each misses,
/// and whether its arcs took two spans across.
struct Piece { net: Net,spine: BSpline,err: f64,spine_err: f64,wide: bool }

/// `c` as a polynomial curve where its weights are all one weight (a contact of a canal whose
/// sections are rational arcs, weighted one along its ends): the same curve.
fn polynomial(c: BSpline) -> BSpline {
    match &c.weights {
        Some(w) if w.iter().all(|&x| x == w[0]) => c.with_weights(None),
        _ => c,
    }
}

/// A surface a canal's contact is given against (`canal_given`): one of closed form — a draft
/// too, its offset a draft and the ball's contact on it exact (`drafts::Draft`) — whose meeting
/// with the canal a Boolean would otherwise march along the tangency.
fn analytic(s: &Surface) -> bool {
    matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..))
        || matches!(s,Surface::Defined(_,d) if d.has_parallel())
}

/// **What a round's piece knows of its canal's meetings by construction** (`Brep::given`): the
/// canal `net` touches each face it rounds along its contact, the net's first column of poles on
/// `surfaces[0]` and its last on `surfaces[1]`, and meets that face's surface nowhere else — the
/// ball lies on one side of the surface where it touches it, and every section of the canal is an
/// arc of that ball. So every Boolean the piece goes through lays the contact as the two's
/// meeting with no search for it, where a march along a tangency so exact finds the two nearly
/// touching all along and refuses it as ill-conditioned. Given where the face's surface is
/// analytic, the contact lying on it all along the run carried on past its ends, and on a sheet
/// the stretches of it that lie on it (`on_sheet`): one the run carries on past the sheet's edge
/// leaves it there, where the sheet ends too, and the rest is still all their meeting. A well's transom, splines and
/// lines swept straight, against the round of its side was searched for places the two touch at
/// steps of a hundredth of a millimetre, minutes on end, or not, by the last digits of its walls.
fn canal_given(piece: &Brep,net: &Net,contacts: &[BSpline;2],surfaces: &[Surface;2],tol: f64) -> Vec<super::topo::Given> {
    let Some(canal) = piece.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::BSpline(_,n) if **n == *net)) else { return Vec::new() };
    (0..2).filter_map(|k| {
        let on = if analytic(&surfaces[k]) { vec![contacts[k].clone()] } else { on_sheet(&contacts[k],&surfaces[k],tol)? };
        Some(super::topo::Given {surfaces:[canal.clone(),surfaces[k].clone()],
            curves:on.into_iter().map(|c| Curve::BSpline(Arc::new(c))).collect(),touches:Vec::new()})
    }).collect()
}

/// Whether the curve `c` lies on the surface `s` within `tol`, read at its knots and three times
/// between every two.
fn lies_on(c: &BSpline,s: &Surface,tol: f64) -> bool {
    let mut knots = c.knots.clone();
    knots.dedup();
    knots.windows(2).flat_map(|w| [0.,0.25,0.5,0.75,1.].map(|f| w[0]+(w[1]-w[0])*f))
        .all(|t| { let p = c.point(t); distance(s.point(s.inverse(p)),p) <= tol })
}

/// **The stretches of `c` that lie on the sheet `s`**, where it leaves it past an edge alone: `c` whole
/// where all of it does (`lies_on`), else cut where its foot reaches the edge, by bisection. None where
/// it leaves the sheet anywhere else, or is nowhere on it.
fn on_sheet(c: &BSpline,s: &Surface,tol: f64) -> Option<Vec<BSpline>> {
    if lies_on(c,s,tol) { return Some(vec![c.clone()]) }
    let Surface::BSpline(_,n) = s else { return None };
    let domain = n.domain();
    // on it, and within its edges (a foot past one is held at it)
    let read = |t: f64| {
        let p = c.point(t);
        let uv = s.inverse(p);
        let within = (0..2).all(|k| { let [a,z] = domain[k]; uv[k] > a && uv[k] < z });
        (distance(s.point(uv),p) <= tol,within)
    };
    let mut ts = c.knots.clone();
    ts.dedup();
    let mut at: Vec<f64> = ts.windows(2).flat_map(|w| [0.,0.25,0.5,0.75].map(|f| w[0]+(w[1]-w[0])*f)).collect();
    at.extend(ts.last());
    let reads: Vec<(bool,bool)> = at.iter().map(|&t| read(t)).collect();
    if reads.iter().any(|&(lies,within)| !lies && within) { return None }
    let inside: Vec<bool> = reads.iter().map(|&(lies,within)| lies && within).collect();
    let edge = |mut a: f64,mut z: f64| {
        for _ in 0..60 {
            let m = 0.5*(a+z);
            if read(m) == (true,true) { a = m } else { z = m }
        }
        a
    };
    let mut out = Vec::new();
    let mut from = inside[0].then_some(at[0]);
    for i in 1..at.len() {
        match (inside[i-1],inside[i]) {
            (false,true) => from = Some(edge(at[i],at[i-1])),
            (true,false) => out.extend(from.take().map(|a| c.segment([a,edge(at[i-1],at[i])]))),
            _ => {}
        }
    }
    out.extend(from.map(|a| c.segment([a,*at.last().unwrap()])));
    (!out.is_empty()).then_some(out)
}

/// What part of its tolerance a canal is fitted within (`canal_fitted`), as springrep fits its
/// rolling balls: its contacts stand off their faces by no more than that, wherever the Booleans
/// after it cut them, and its tangency with them is given (`canal_given`), not read off the fit.
const CANAL_FIT: f64 = 0.1;

/// The `u` whose section — the plane through the ball's centre square to its arc, `frame_at(u)` —
/// holds `o`, by bisection from where the side `o` stands on turns over; None where it never does.
fn section_through(frame_at: &dyn Fn(f64) -> (V,[V;2]),o: V) -> Option<f64> {
    let side = |u: f64| { let (c,e) = frame_at(u); dot(sub(o,c),unit(cross(e[0],e[1]))) };
    const N: usize = 128;
    let at: Vec<f64> = (0..=N).map(|i| side(i as f64/N as f64)).collect();
    let i = (0..N).find(|&i| at[i]*at[i+1] <= 0.)?;
    let (a,b) = (i as f64/N as f64,(i+1) as f64/N as f64);
    Some(crate::util::roots::bracketed_root(|u| Some(side(u)),a,at[i],b,at[i+1],1e-13))
}

/// **One piece of a canal, fitted through its sections at sites over `[0, 1]`** (`canal_fitted`),
/// its arcs two spans across where `halves` or a site turns past 120°.
fn canal_piece(ball: &dyn Fn(f64) -> (V,[V;2],f64),tol: f64,halves: bool) -> Option<Piece> {
    const ACROSS: [f64;5] = [0.,0.25,0.5,0.75,1.];
    // (one of them in step with no number of turns, `BESIDE`)
    const ALONG: [f64;4] = [0.25,super::nurbs::BESIDE[0],0.5,0.75];
    // how far `p`, read at `u` on the net, stands off the canal; `rate` the centre's way along
    let off = |p: V,u: f64,rate: V| -> f64 {
        let (c,e,r) = ball(u);
        let n = unit(cross(e[0],e[1]));
        let (d,s) = { let d = sub(p,c); (d,dot(d,n)) };
        let across = dot(rate,n);
        let (d,s,r) = if s.abs() > 0.1*tol && across.abs() > 1e-12 {
            let (c,e,r) = ball(u+s/across);
            let d = sub(p,c);
            (d,dot(d,unit(cross(e[0],e[1]))),r)
        } else { (d,s,r) };
        ((dot(d,d)-s*s).max(0.).sqrt()-r).abs()
    };
    let ((net,wide),ts,err) = super::nurbs::fit_refined(CANAL_START,CANAL_MOST,tol,|ts: &[f64]| {
        let balls: Vec<(V,[V;2],f64)> = ts.iter().map(|&u| ball(u)).collect();
        let halves = halves || balls.iter().any(|(_,e,_)| 1.+dot(e[0],e[1]) < 0.5);
        let secs: Vec<Vec<(V,f64)>> = balls.iter().map(|&(c,e,r)| arc_poles(c,e,r,halves)).collect::<Option<_>>()?;
        let width = secs[0].len();
        // each row along `u`, homogeneous, and its weights (one at a contact, interpolated between)
        let mut rows: Vec<(BSpline,Vec<f64>)> = Vec::new();
        for j in 0..width {
            let h: Vec<V> = secs.iter().map(|s| scale(s[j].0,s[j].1)).collect();
            let row = super::nurbs::interpolate(&h,ts,3)?;
            let w = if j%2 == 0 { vec![1.;row.poles.len()] } else {
                super::nurbs::interpolate(&secs.iter().map(|s| [s[j].1,0.,0.]).collect::<Vec<_>>(),ts,3)?.poles.iter().map(|q| q[0]).collect()
            };
            if w.iter().any(|&x| !(x > 0.)) { return None }
            rows.push((row,w));
        }
        let nu = rows[0].0.poles.len();
        let net = Net::of(rows[0].0.degree,2,rows[0].0.knots.clone(),if halves { vec![0.,0.,0.,0.5,0.5,1.,1.,1.] } else { vec![0.,0.,0.,1.,1.,1.] },(0..nu).map(|i| rows.iter().map(|(r,w)| scale(r.poles[i],1./w[i])).collect()).collect(),Some((0..nu).map(|i| rows.iter().map(|(_,w)| w[i]).collect()).collect()));
        let misses = ts.windows(2).zip(balls.windows(2)).map(|(w,b)| {
            let rate = scale(sub(b[1].0,b[0].0),1./(w[1]-w[0]));
            // (a miss not read, a section with no plane, is no fit)
            ALONG.iter().flat_map(|&f| { let u = w[0]+(w[1]-w[0])*f; ACROSS.map(|v| off(net.point(u,v),u,rate)) })
                .fold(0.,|m: f64,x| if x.is_nan() { f64::INFINITY } else { m.max(x) })
        }).collect();
        Some(((net,halves),misses))
    })?;
    // the spine through the centres, from the piece's sites, refined where it misses in turn
    let centre = |u: f64| ball(u).0;
    let (spine,_,spine_err) = super::nurbs::fit_refined_from(ts,CANAL_MOST,tol,|sites: &[f64]| {
        let s = super::nurbs::interpolate(&sites.iter().map(|&u| centre(u)).collect::<Vec<_>>(),sites,3)?;
        let misses = sites.windows(2).map(|w| ALONG.iter().map(|&f| { let u = w[0]+(w[1]-w[0])*f;
            distance(s.point(u),centre(u)) }).fold(0.,f64::max)).collect();
        Some((s,misses))
    })?;
    Some(Piece {net,spine,err,spine_err,wide})
}

/// The ball of radius `r` rolled along the edge of `b` nearest `at`, the faces either side of it
/// meeting on a closed loop; `tol` the boundary's tolerance, and the bar the canal and the spine
/// are fitted within. `Err` says why it cannot be rolled exactly.
pub fn roll(b: &Brep,at: V,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    // a face with no offset of its own read but an exact net, rolled on as that net (`on_nets`)
    turning(&crate::fit::on_nets(b),at,r,tol)
}

/// Faces turning less than this (radians) at a crease across a run's end are one wall to the ball:
/// the run turns at the crease and goes on (`turning`). Ended there instead, the run would roll on
/// past the vertex until its section cleared the face beyond, more than `cot 10° ≈ 5.7` of the
/// section's reach, through whatever else meets there (#1159: the bow of #3DBenchy's gunwale, its
/// rims turning by 2.6° to 7.6° from the wall onto a narrow face and on onto two nets).
const TURNED: f64 = 10.*std::f64::consts::PI/180.;

/// **A run that turns at a shallow crease goes on as one** (#1154 item 3): where a run ends at a
/// vertex where one of its faces is broken by a crease turning less than `TURNED` — a wall going on
/// out of its line by a few degrees — and the edge between the other face and the face beyond the
/// crease goes on from there, that edge is rolled too, and so on along every such crease. Each run
/// is cut off where the next one starts (`mitre_at`), each stretch its own ball's: at the ball's
/// sections where it pivots, the ball's corner between them, or at the mitre, and the pieces are
/// joined there (`joined_runs`). The spine and the contacts are the runs' joined where the ball
/// touches all three faces. Any other run is `roll_across`'s.
fn turning(b: &Brep,at: V,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    let pivots = Pivots::default();
    // (a crease closing on one face, its ball running off it across a seam the crease does not cross:
    // what the run's own construction refuses for want of the face is walked over the faces there, #948)
    let first = match roll_part(b,at,r,tol,&[],false,Some(&pivots)) {
        Err(why) if !why.about.is_empty() => return smooth::round_ring(b,at,r,tol).and_then(Result::ok).ok_or(why),
        first => first?,
    };
    if first.trims.is_empty() { return Ok(first) }
    let m = meeting(b,at,tol)?;
    // each run: what it rolled and its two sides, by their faces
    let mut runs: Vec<(Rolled,[Vec<usize>;2])> = vec![(first,m.sides_faces.clone())];
    // the runs in order from one end to the other, as indices into `runs`
    let mut order: std::collections::VecDeque<usize> = std::collections::VecDeque::from([0]);
    let mut seen: std::collections::BTreeSet<usize> = runs[0].0.chain.iter().copied().collect();
    let next_at = |run: &(Rolled,[Vec<usize>;2]),v: u32,seen: &std::collections::BTreeSet<usize>| -> Option<V> {
        let (rolled,sides) = run;
        let f = turns_at(b,&m.uses,sides,&rolled.chain,v).into_iter().map(|t| t.on).find(|on| !seen.contains(on))?;
        let ed = &b.edges()[f];
        Some(ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()))
    };
    // on from each end of the runs found so far, until no crease turns the run on
    let mut ends: Vec<(usize,u32,bool)> = runs[0].0.trims.iter().enumerate().map(|(j,t)| (0,t.vertex,j == 0)).collect();
    while let Some((i,v,front)) = ends.pop() {
        // (a face going on tangent is a seam, cut off in the ball's section there and taken on by
        // the next piece, not a crease)
        if runs[i].0.trims.iter().any(|t| t.vertex == v && t.cuts.iter().any(|c| matches!(c,Cut::Section {..}))) { continue }
        let Some(q) = next_at(&runs[i],v,&seen) else { continue };
        let n = meeting(b,q,tol)?;
        let rolled = roll_part(b,q,r,tol,&[],false,Some(&pivots))?;
        if rolled.chain.iter().any(|e| seen.contains(e)) { continue }
        seen.extend(rolled.chain.iter().copied());
        for t in &rolled.trims { if t.vertex != v { ends.push((runs.len(),t.vertex,front)); } }
        runs.push((rolled,n.sides_faces.clone()));
        if front { order.push_front(runs.len()-1) } else { order.push_back(runs.len()-1) }
    }
    if runs.len() == 1 { return Ok(runs.pop().expect("a run").0) }
    joined_runs(&runs,&order.into_iter().collect::<Vec<_>>(),&pivots.into_inner(),r,b,tol)
}

/// **Where a run turns at a crease, at its end `v`** (`turning`): side `k`'s face broken there by
/// the edge `crease`, turning less than `TURNED`, into the face `g`, and the edge `on` at `v`
/// (none of the run's `chain`) between `g` and a face of the other side, along which the run goes
/// on.
#[derive(Clone,Copy)]
struct Turn { k: usize,g: usize,wall: usize,crease: usize,on: usize }

/// Each way the run between `sides` along `chain` turns at its end `v` (`Turn`).
fn turns_at(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides: &[Vec<usize>;2],chain: &[usize],v: u32) -> Vec<Turn> {
    let p = b.vertices()[v as usize].p;
    let at_v: Vec<usize> = (0..b.edges().len()).filter(|&e| b.edges()[e].v.iter().any(|w| w.index() == v as usize)
        && !chain.contains(&e)).collect();
    let faces_of = |e: usize| -> Vec<usize> { let mut f: Vec<usize> = uses[e].iter().map(|u| u.0).collect(); f.dedup(); f };
    let normal = |f: usize| unit(b.faces()[f].outward_gradient(p));
    let mut out = Vec::new();
    for k in 0..2 {
        for &e in &at_v {
            let fs = faces_of(e);
            let [x,y] = fs[..] else { continue };
            let (g,wall) = if sides[k].contains(&x) && !sides[1-k].contains(&y) && !sides[k].contains(&y) { (y,x) }
                else if sides[k].contains(&y) && !sides[1-k].contains(&x) && !sides[k].contains(&x) { (x,y) } else { continue };
            // (a face going on tangent is a seam, `end_at`'s section, not a crease)
            let turn = dot(normal(g),normal(wall)).clamp(-1.,1.).dacos();
            if !(turn < TURNED) || tangent(normal(g),normal(wall)) { continue }
            out.extend(at_v.iter().copied().filter(|&f| f != e && {
                let gs = faces_of(f);
                gs.len() == 2 && gs.contains(&g) && gs.iter().any(|h| sides[1-k].contains(h))
            }).map(|on| Turn {k,g,wall,crease:e,on}));
        }
    }
    out
}

/// **Where a run turning at a crease toward its ball pivots** (`mitre_at`): at the vertex
/// `vertex`, the centre of the ball touching both walls and the face across, their surfaces —
/// this run's wall, the next one's and the face across, each sheet run on past its edge as far as
/// the ball touches it — and where the crease leaves the cell between the two runs' sections
/// (`exit`): what the two runs' pieces are joined through. `edge` is one of the run's edges.
struct Pivot { vertex: u32,edge: usize,centre: V,faces: [Surface;3],walls: [usize;2],exit: Exit }

/// **Where a crease leaves the cell a ball pivots in** (`Pivot`), between the two runs' sections
/// through its centre: where it meets the face across, the crease square enough to it that both
/// sections cross the edges on their own runs' sides of the vertex (the cell `corner_among`'s);
/// or, the crease slanting across the face across, through this run's section (`Here`) or the
/// next one's (`There`), the vertex inside that run's piece (the cell `pivot_cell`'s, that piece
/// kept within the body).
#[derive(Clone,Copy,PartialEq,Eq,Debug)]
enum Exit { Across,Here,There }

/// The pivots `turning`'s runs are cut off at, as each is rolled.
type Pivots = std::cell::RefCell<Vec<Pivot>>;

/// **Where a run that turns at a shallow crease is cut off** (`turning`): at its end `v`, where
/// side `k`'s face is broken by a crease into the face `g` and the run goes on (`turns_at`), the
/// ball touching both sides and `g` (`ball_among`, from the ball's centre `c` over the vertex).
/// Where the crease turns toward the ball (a wall going on into a convex run's body), that ball
/// touches each wall on its own side of the crease: the ball rolling along this run stops there,
/// the next run's starts there, and between the two it pivots, its centre still — the run is cut
/// off at its own section through that centre (the plane of the ball's arc between its touches,
/// square to its spine), returned with the `Pivot` the two pieces are joined through. No canal
/// is carried past where its ball stands in the body: two canals carried on to cross would meet
/// at the crease's few degrees, tangent to each other and to both walls at one point. Where the
/// crease turns away from the ball (a reflex crease), the touches lie past it, on the walls carried
/// on: the run is cut off at the plane through the crease and the centre, kept on this run's side,
/// the canals' mitre where the wall and `g` are planes, each run's strip on its wall ending on the
/// crease, where the body's wall does. (Cut off by `g` itself, as a run ending there is, it would
/// be cut lengthwise, `g` crossing it along the whole stretch where the wall bends off, and the two
/// runs' pieces leave a wedge of the corner between them.) None where the run does not turn at
/// `v`; refused where no ball touches the three.
#[allow(clippy::too_many_arguments)]
fn mitre_at(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],v: u32,surfaces: &[Surface;2],
    sides: [f64;2],c: V,r: f64,concave: bool,names: &str) -> Result<Option<(usize,Cut,Option<Pivot>)>,KernelError> {
    let Some(Turn {k,g,wall:wall_face,crease,..}) = turns_at(b,uses,sides_faces,chain,v).first().copied() else { return Ok(None) };
    let p = b.vertices()[v as usize].p;
    // the run's way leaving the vertex, along its edge
    let Some(e_index) = chain.iter().copied().find(|&e| b.edges()[e].v.contains(&VertexId(v))) else { return Ok(None) };
    let e = &b.edges()[e_index];
    let EdgeCurve::Curve(curve) = &e.curve else { return Ok(None) };
    let leaving = if e.v[0] == VertexId(v) { unit(curve.tangent(e.t[0])) } else { scale(unit(curve.tangent(e.t[1])),-1.) };
    // `g` on the side of it the ball stands on: its wall's, the two facing one way
    let beyond = &b.faces()[g].surface;
    let side_g = if dot(beyond.gradient(p),surfaces[k].gradient(p)) < 0. { -sides[k] } else { sides[k] };
    // (each sheet run on along its tangents where the ball touches it past its edge, as a run is
    // rolled on, `run_on_past`: the touches of the ball over the vertex, and a radius either way
    // along the run, read on it)
    let on = |s: &Surface,side: f64| {
        let touches: Vec<V> = [-r,0.,r].iter().map(|&w| { let q = add(c,scale(leaving,w)); sub(q,scale(foot_toward(s,side,q).1,r)) }).collect();
        run_on_past(s,&touches,false).unwrap_or_else(|| s.clone())
    };
    let three = [on(&surfaces[k],sides[k]),on(beyond,side_g),on(&surfaces[1-k],sides[1-k])];
    let x = ball_among([&three[0],&three[1],&three[2]],[sides[k],side_g,sides[1-k]],c,r).ok_or_else(|| KernelError::failed(
        format!("the ball of {names} turning at a shallow crease into `{}`: no ball touches the three",b.faces()[g].name)))?;
    // where it touches each, and each run's section through it: the plane of the ball's arc
    // between its touches on its wall and across, facing along the run away from the crease
    let [wall,next,across] = [(0,sides[k]),(1,side_g),(2,sides[1-k])].map(|(i,side)| foot_toward(&three[i],side,x).0);
    let section = |t: V,way: f64| { let n = unit(cross(sub(across,x),sub(t,x))); if dot(n,leaving)*way < 0. { scale(n,-1.) } else { n } };
    let (this,that) = (section(wall,1.),section(next,-1.));
    // (the crease turning toward the ball: the next wall's touch on the ball's side of this one's
    // tangent plane; and where it leaves the cell, by the sides of the sections the vertex lies on)
    let toward = dot(sub(next,wall),sub(x,wall)) > 0. && dot(sub(next,x),this) < 0. && dot(sub(wall,x),that) < 0.;
    let exit = match (dot(sub(x,p),this) > 0.,dot(sub(x,p),that) > 0.) {
        (true,true) => Some(Exit::Across),
        (false,true) if !concave => Some(Exit::Here),
        (true,false) if !concave => Some(Exit::There),
        _ => None,
    };
    if let (true,Some(exit)) = (toward,exit) {
        let pivot = Pivot {vertex:v,edge:e_index,centre:x,faces:three,walls:[wall_face,g],exit};
        return Ok(Some((g,Cut::Plane {o:x,keep:this},Some(pivot))))
    }
    // the plane through the centre and the crease's way at the vertex, along its edge
    let ed = &b.edges()[crease];
    let EdgeCurve::Curve(along) = &ed.curve else { return Ok(None) };
    let d = along.tangent(if ed.v[0] == VertexId(v) { ed.t[0] } else { ed.t[1] });
    let Some(n) = crate::util::space::normalised(cross(d,sub(x,p))) else { return Ok(None) };
    Ok(Some((g,Cut::Plane {o:p,keep:if dot(n,this) > 0. { n } else { scale(n,-1.) }},None)))
}

/// **Runs turning at creases, as one** (`turning`): the pieces united, the spines and contacts cut
/// where the ball touches the faces of both runs at each crease and joined there, the runs' edges
/// and their outer ends' trims.
fn joined_runs(runs: &[(Rolled,[Vec<usize>;2])],order: &[usize],pivots: &[Pivot],r: f64,b: &Brep,tol: f64)
    -> Result<Rolled,KernelError> {
    let first = &runs[order[0]].0;
    let mut piece = first.piece.clone();
    // (each run cut off where the next one starts, `mitre_at`: at a pivot, each at its section
    // through the ball's centre, the ball's corner between them — the corner of the two walls and
    // the face across less the ball, `corner_among` — sharing a section with each; at a reflex
    // crease, both at the plane through it; glued in what they share, their canals one within
    // their fits, or, where they part more, united)
    use super::boolean::{combined,glued,Op};
    let joined = |piece: &Brep,next: &Brep| -> Result<Brep,KernelError> {
        Ok(match glued(piece,next,join_bar(piece.size().max(next.size()),0.)) {
            Some(glued) => { let mut ed = glued.edit(); ed.measure_tolerances(); ed.finish() }
            None => combined(piece,next,Op::Union,0.)
                .map_err(|e| e.saying(|m| format!("a run turning at a shallow crease: its pieces could not be joined: {m}")))?,
        })
    };
    for w in order.windows(2) {
        let (this,next) = (&runs[w[0]].0,&runs[w[1]].0);
        let at = this.trims.iter().map(|t| t.vertex).find(|v| next.trims.iter().any(|t| t.vertex == *v));
        let mut next_piece = next.piece.clone();
        if let Some(pivot) = at.and_then(|v| pivots.iter().find(|q| q.vertex == v)) {
            // (the pivot as this run reads it: its wall first, and whether the crease leaves the
            // cell through this run's section or the next one's)
            let mine = this.chain.contains(&pivot.edge);
            let [w,g,c] = &pivot.faces;
            let (a,o) = if mine { (w,g) } else { (g,w) };
            let [wa,wo] = if mine { pivot.walls } else { [pivot.walls[1],pivot.walls[0]] };
            let exit = match (pivot.exit,mine) { (Exit::Across,_) => Exit::Across,(x,true) => x,
                (Exit::Here,false) => Exit::There,(Exit::There,false) => Exit::Here };
            let vertex = b.vertices()[pivot.vertex as usize].p;
            let said = |e: KernelError| e.saying(|m| format!("a run turning at a shallow crease: the ball's corner where it pivots: {m}"));
            // (a piece whose section the crease crosses runs on past it, out of the body there:
            // kept within the other wall — the solid its surface bounds, or the body)
            let within = |p: &Brep,f: usize| {
                let face = &b.faces()[f];
                match face.surface {
                    Surface::Plane(fr) => super::build::kept(p,fr.o,if face.reversed { fr.z } else { scale(fr.z,-1.) },0.),
                    _ if cuts_off(&face.surface) => super::build::kept_by_solid(p,&face.surface,!face.reversed,0.),
                    _ => combined(p,b,Op::Common,0.),
                }
            }.map_err(said);
            let corner = match exit {
                Exit::Across => corner_among(vertex,pivot.centre,r,[a,o,c],tol).map_err(said)?,
                Exit::Here => { piece = within(&piece,wo)?; pivot_cell(vertex,pivot.centre,r,[a,o,c],tol).map_err(said)? }
                Exit::There => { next_piece = within(&next_piece,wa)?; pivot_cell(vertex,pivot.centre,r,[o,a,c],tol).map_err(said)? }
            };
            piece = joined(&piece,&corner)?;
        }
        piece = joined(&piece,&next_piece)?;
    }
    // each run's contacts in the first run's order of its sides (by the side they share)
    let side_of = |i: usize,f: &[usize]| (0..2).find(|&k| runs[i].1[k].iter().any(|g| f.contains(g)));
    let mut curves: Vec<(BSpline,[BSpline;2])> = Vec::new();
    for &i in order {
        let (rolled,sides) = &runs[i];
        let mut contacts = rolled.contacts.clone();
        if let Some((k,c)) = (0..2).find_map(|k| side_of(order[0],&sides[k]).map(|c| (k,c))) {
            if k != c { contacts.swap(0,1); }
        }
        curves.push((rolled.spine.clone(),contacts));
    }
    // orient each so it runs on to the next, and cut it where the ball touches the next run's wall
    let wall_of = |i: usize,shared_with: usize| -> Vec<usize> {
        let (_,sides) = &runs[i];
        (0..2).map(|k| sides[k].clone()).find(|f| side_of(shared_with,f).is_none()).unwrap_or_default()
    };
    let off = |faces: &[usize],x: V| faces.iter().map(|&f| b.faces()[f].surface.implicit(x).abs()).fold(f64::INFINITY,f64::min)-r;
    // where along `c` the ball touches `faces` too, nearest `near`
    let cut_at = |c: &BSpline,faces: &[usize],near: V| -> Option<f64> {
        let [lo,hi] = c.domain();
        let n = 1024;
        let samples: Vec<(f64,f64)> = (0..=n).map(|k| { let t = lo+(hi-lo)*k as f64/n as f64; (t,off(faces,c.point(t))) }).collect();
        samples.windows(2).filter_map(|w| {
            let [(a,fa),(z,fz)] = [w[0],w[1]];
            (fa*fz <= 0.).then(|| crate::util::roots::bracketed_root(|t| Some(off(faces,c.point(t))),a,fa,z,fz,1e-15))
        }).map(|t| (distance(c.point(t),near),t)).min_by(|x,y| x.0.total_cmp(&y.0)).map(|(_,t)| t)
    };
    // the stretch of each run's curves kept: from where the ball touches the last run's faces to
    // where it touches the next one's, an outer end where the run's own is
    let mut spans: Vec<[Option<f64>;2]> = vec![[None,None];order.len()];
    for j in 0..order.len()-1 {
        let (i,k) = (order[j],order[j+1]);
        let shared = runs[i].0.trims.iter().map(|t| t.vertex).find(|v| runs[k].0.trims.iter().any(|t| t.vertex == *v));
        let Some(v) = shared else { return Err(KernelError::failed("a run turning at a shallow crease: two runs share no vertex")) };
        let near = b.vertices()[v as usize].p;
        let t = cut_at(&curves[j].0,&wall_of(k,i),near);
        let s = cut_at(&curves[j+1].0,&wall_of(i,k),near);
        let (Some(t),Some(s)) = (t,s) else {
            return Err(KernelError::failed("a run turning at a shallow crease: its ball never touches the faces of both runs"))
        };
        spans[j][1] = Some(t);
        spans[j+1][0] = Some(s);
    }
    // each curve over its stretch, run the way the runs go
    for (j,sp) in spans.iter().enumerate() {
        let c = &curves[j].0;
        let [lo,hi] = c.domain();
        // (the side of a cut the run's own edge is on: its middle's nearest point of the curve)
        let e = &b.edges()[runs[order[j]].0.chain[0]];
        let mid = e.point(0.5*(e.t[0]+e.t[1]),b.vertices());
        let m = (0..=256).map(|k| { let x = lo+(hi-lo)*k as f64/256.; (distance(c.point(x),mid),x) })
            .min_by(|x,y| x.0.total_cmp(&y.0)).map_or(lo,|(_,x)| x);
        let away = |x: f64| if m < x { lo } else { hi };
        let (a,z) = match *sp {
            [Some(a),Some(z)] => (a,z),
            [Some(a),None] => (a,away(a)),
            [None,Some(z)] => (away(z),z),
            [None,None] => (lo,hi),
        };
        let cut = |x: &BSpline| if a <= z { x.segment([a,z]) } else { x.segment([z,a]).reversed() };
        let (spine,contacts) = &curves[j];
        curves[j] = (cut(spine),[cut(&contacts[0]),cut(&contacts[1])]);
    }
    let joined = |pick: &dyn Fn(&(BSpline,[BSpline;2])) -> BSpline| -> Result<BSpline,KernelError> {
        let pieces: Vec<BSpline> = curves.iter().map(pick).collect();
        let degree = pieces.iter().map(|p| p.degree).max().unwrap_or(1);
        let mut out: Option<BSpline> = None;
        for p in pieces {
            let mut p = p.elevated(degree-p.degree)?;
            // (`joined` reads a curve of one span as no clamped spline: a knot in its middle)
            if p.knots.len() <= 2*degree+2 { let [lo,hi] = p.domain(); p = p.with_knot(0.5*(lo+hi)); }
            if let Some(o) = &out {
                // (the two meet where the ball touches the three faces: moved onto one another there)
                let last = *o.poles.last().expect("a pole");
                p.poles[0] = last;
                out = Some(o.joined(&p,f64::INFINITY).ok_or_else(|| KernelError::failed("a run turning at a shallow crease: its curves could not be joined"))?);
            } else { out = Some(p) }
        }
        out.ok_or_else(|| KernelError::failed("no run"))
    };
    let spine = joined(&|c| c.0.clone())?;
    let contacts = [joined(&|c| c.1[0].clone())?,joined(&|c| c.1[1].clone())?];
    let chain = order.iter().flat_map(|&i| runs[i].0.chain.iter().copied()).collect();
    // the outer ends' trims: those at no vertex another run ends at
    let inner: Vec<u32> = order.iter().flat_map(|&i| runs[i].0.trims.iter().map(|t| t.vertex)).collect();
    let trims = order.iter().flat_map(|&i| runs[i].0.trims.iter().cloned())
        .filter(|t| inner.iter().filter(|&&v| v == t.vertex).count() == 1).collect();
    Ok(Rolled {piece,chain,spine,contacts,concave:first.concave,r,reach:runs.iter().map(|x| x.0.reach).fold(0.,f64::max),trims})
}

/// `roll`, its ball let cross a seam where one of the two faces goes on tangent into another within
/// `wedge` (each a point and a normal, the wedge what stands on every normal's side): the stretch
/// of the run a piece beyond that seam's normal surface takes, cut away from this one (#422).
pub(crate) fn roll_across(b: &Brep,at: V,r: f64,tol: f64,wedge: &[(V,V)]) -> Result<Rolled,KernelError> {
    roll_part(&crate::fit::on_nets(b),at,r,tol,wedge,false,None)
}

/// **What a standing ball rounds beside the run it stands over** (#962): where the ball between
/// the faces meeting nearest `at` stands still (`dome`), and the run along the face going on from
/// one of them stops short of its end at `vertex` — its ball standing within its faces no further
/// than the standing ball's section — the part of the standing ball's piece past the plane square
/// to this run's edge at `vertex`, which the run's own region holds (its crease runs on to there).
/// `Err` where the ball does not stand still, or its section there passes the vertex.
pub(crate) fn roll_beside(b: &Brep,at: V,r: f64,tol: f64) -> Result<Brep,KernelError> {
    Ok(roll_part(&crate::fit::on_nets(b),at,r,tol,&[],true,None)?.piece)
}

/// **A ball whose radius varies along the edge** (brep-bench's `fillet/variable-radius-*`): the
/// edge of `b` nearest `at`, a run that ends, rounded by a ball whose radius at each point `p` of
/// the edge is `radius(p)` — at each point, the ball of that radius touching both faces with its
/// centre in the plane through `p` square to the edge, so that the round's section there is the
/// arc of that ball between its contacts. Along a straight edge between planes with a radius
/// growing linearly the round is an oblique cone; round a circular rim with one growing with the
/// angle it is no surface in closed form. Either way its face is the canal those arcs sweep,
/// fitted as a net within the bar `roll` fits its own to, and the piece is built, run on past each
/// end and cut off there, as `roll`'s is. `radius` is read a little past the edge's ends too, on its
/// curve run on, as far as the piece is. Refused where the run closes on itself or is of several
/// edges, where the radius is not positive, where a face's offset by the radius is no surface (a
/// ball as wide as a cylinder), and where a face cannot hold the ball (`holds_ball`). A run that
/// ends where a face goes on tangent from one of its two (a pocket's floor round its walls' arcs)
/// is cut off in the section of the ball over the seam, as `roll` cuts one, the next piece taking
/// on from there.
pub fn roll_varying(b: &Brep,at: V,radius: &dyn Fn(V) -> f64,tol: f64) -> Result<Rolled,KernelError> {
    roll_varying_creased(b,at,radius,&[],tol)
}

/// `roll_varying`, the radius's rate along the edge jumping at the points `creases` of it (a
/// radius eased up to the middle of a side and down again): there the canal turns across a crease,
/// each stretch between two fitted on its own and joined, row for row, at the section through it.
/// Refused where a crease is off the run.
pub fn roll_varying_creased(b: &Brep,at: V,radius: &dyn Fn(V) -> f64,creases: &[V],tol: f64)
    -> Result<Rolled,KernelError> {
    let m = meeting(b,at,tol)?;
    let names = m.names.clone();
    if m.stops.len() != 2 {
        return Err(KernelError::failed(format!("the round of {names} whose radius varies closes on itself: it is rolled along a run that ends")))
    }
    // the run's edges in order from its first stop, each with its curve and the way it is walked;
    // the run read at `s` over `[0, n]`, edge `k` over `[k, k + 1]`, its first and last run on
    // past the run's ends by their own curves
    // (`meeting` holds the run a chain from one stop to the other)
    let mut walk: Vec<(&Curve,[f64;2],bool,usize)> = Vec::new();
    let mut tip = VertexId(m.stops[0]);
    let mut left = m.chain.clone();
    while let Some(i) = left.iter().position(|&e| b.edges()[e].v.contains(&tip)) {
        let e = left.remove(i);
        let ed = &b.edges()[e];
        let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed(format!("{names} meet at a point"))) };
        let back = ed.v[1] == tip && ed.v[0] != tip;
        walk.push((c,ed.t,back,e));
        tip = ed.v[usize::from(!back)];
    }
    let n = walk.len() as f64;
    let piece_of = |s: f64| -> (&Curve,f64,f64) {
        let k = (s.floor().max(0.) as usize).min(walk.len()-1);
        let (c,[a,z],back,_) = walk[k];
        let f = s-k as f64;
        if back { (c,z-(z-a)*f,-1.) } else { (c,a+(z-a)*f,1.) }
    };
    let point_at = |s: f64| { let (c,t,_) = piece_of(s); c.point(t) };
    let tangent_at = |s: f64| { let (c,t,w) = piece_of(s); scale(unit(c.tangent(t)),w) };
    let rad = |t: f64| radius(point_at(t));
    // each crease where the run reads it, by the edge it lies on
    let creased = creases.iter().map(|&q| walk.iter().enumerate().find_map(|(k,&(_,[a,z],back,e))| {
        let (t,off) = super::topo::nearest_on(&b.edges()[e].curve,[a,z],q,q);
        (off <= tol).then_some(k as f64+if back { (z-t)/(z-a) } else { (t-a)/(z-a) })
    }).ok_or_else(|| KernelError::failed(format!("the round of {names} creases at {q:?}, which is off its run"))))
        .collect::<Result<Vec<f64>,KernelError>>()?;
    // the radius along the run, positive; the flat test at its least
    let along: Vec<f64> = (0..=64*walk.len()).map(|k| rad(k as f64/64.)).collect();
    if along.iter().any(|&r| !(r > 0.)) {
        return Err(KernelError::failed(format!("the round of {names} has a radius of no size along its edge")))
    }
    let r_most = along.iter().copied().fold(0.,f64::max);
    flat_enough(&m,along.iter().copied().fold(f64::INFINITY,f64::min),tol)?;
    let (sides,surfaces) = (m.sides,m.surfaces.clone());
    let offsets = |r: f64| -> Result<[Surface;2],KernelError> {
        let o = [0,1].map(|k| surfaces[k].parallel(sides[k]*r,tol).and_then(Offset::surface));
        match o {
            [Some(a),Some(b)] => Ok([a,b]),
            _ => Err(KernelError::failed(format!("the ball between {names} of radius {r} closes one face's offset onto a curve or a point: \
                a ball standing still is not rolled with a varying radius"))),
        }
    };
    // the ball at the edge's parameter `t`: its centre, the directions to its contacts and its
    // radius — the centre on both offsets by the radius there, in the plane square to the edge
    let ball = |t: f64| -> Result<(V,[V;2],f64),KernelError> {
        let (p,d,r) = (point_at(t),tangent_at(t),rad(t));
        let [oa,ob] = offsets(r)?;
        let toward = |s: &Surface,k: usize,c: V| scale(unit(s.gradient(c)),-sides[k]);
        // from `r` off each face, Newton on both offsets and the plane
        let guess = sub(p,scale(add(toward(&oa,0,p),toward(&ob,1,p)),r));
        let onto = super::geom::Traced::new(oa,ob,Vec::new(),false);
        let c = onto.across(guess,d,dot(d,p)).map(|(c,_)| c)
            .filter(|&c| onto.a.implicit(c).abs().max(onto.b.implicit(c).abs()).max(dot(sub(c,p),d).abs()) <= tol)
            .ok_or_else(|| KernelError::failed(format!("the ball between {names} of radius {r} finds no centre square to the edge at {p:?}")))?;
        Ok((c,[toward(&onto.a,0,c),toward(&onto.b,1,c)],r))
    };
    // **the run's ends**: each cut off where the faces there cut it, the ball rolled on past
    let mut stops: Vec<Stop> = Vec::new();
    for (v,t) in [(m.stops[0],0.),(m.stops[1],n)] {
        let p = b.vertices()[v as usize].p;
        // the faces' normals at the vertex, away from the ball's side
        let o = offsets(rad(t))?;
        let normals = [0,1].map(|k| scale(unit(o[k].gradient(p)),sides[k]));
        // a tangent chain's seam: the section of the ball over the vertex, as `roll` cuts one
        let section = |k: usize,f: usize,leaving: V| -> Result<Cut,KernelError> {
            ball_section(b,&m.uses,&m.sides_faces[k],f,v,ball(t)?,k,leaving,tol,&names)
        };
        let (trim,faces) = end_at(b,&m.by,&m.sides_faces,&m.chain,v,normals,tol,&names,r_most,true,m.concave,&section,None)?;
        stops.push(Stop {trim,t,faces});
    }
    let trims: Vec<Trim> = stops.iter().map(|s| s.trim.clone()).collect();
    // on past each end until the whole section there (its centre, arc and corner) lies beyond it
    let past = |t: f64,trim: &Trim| -> Result<bool,KernelError> {
        let (c,e,r) = ball(t)?;
        let corner = across(c,e,r);
        Ok(trim.past((0..=8).map(|k| add(c,scale(slerp(e[0],e[1],k as f64/8.),r))).chain([c,corner]),0.1*r))
    };
    let (mut lo,mut hi) = (0.,n);
    let step = n/256.;
    while !past(lo,&trims[0])? { lo -= step; if -lo > n { return Err(KernelError::failed(format!("the ball of {names} rolls on past \
        its start and is never cut off"))) } }
    while !past(hi,&trims[1])? { hi += step; if hi-n > n { return Err(KernelError::failed(format!("the ball of {names} rolls on past \
        its end and is never cut off"))) } }
    let t_of = |u: f64| lo+(hi-lo)*u.clamp(0.,1.);
    // each `u` the fit asks for read once
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64,(V,[V;2],f64)>::new());
    let failed = std::cell::RefCell::new(None::<KernelError>);
    let ball_at = |u: f64| -> (V,[V;2],f64) {
        let u = u.clamp(0.,1.);
        if let Some(&f) = frames.borrow().get(&u.to_bits()) { return f }
        let f = ball(t_of(u)).unwrap_or_else(|e| { failed.borrow_mut().get_or_insert(e); ([0.;3],[[1.,0.,0.],[0.,1.,0.]],1.) });
        frames.borrow_mut().insert(u.to_bits(),f);
        f
    };
    let frame_at = |u: f64| { let (c,e,_) = ball_at(u); (c,e) };
    let r_at = |u: f64| ball_at(u).2;
    // (a ball not found at some `u` said before anything is fitted to the stand-in read there)
    let found = || failed.borrow().clone().map_or(Ok(()),Err);
    let reach = corner_reach_by(&frame_at,&r_at,&names)?;
    found()?;
    holds_ball_by(b,&m.uses,&m.sides_faces,&m.chain,&stops,&frame_at,&surfaces,sides,&r_at,r_most,reach,tol,&names,&[])?;
    let bar = tol.max(1e-7*b.size());
    let breaks: Vec<f64> = creased.iter().map(|&s| (s-lo)/(hi-lo)).collect();
    let fitted = canal_fitted(&ball_at,tol,b.size(),&breaks);
    found()?;
    let Canal {net,err:net_err,spine:spine_fit,spine_err,contacts} = fitted.ok_or_else(|| KernelError::failed("the canal could not be fitted"))?;
    if net_err > bar { return Err(KernelError::failed(format!("the canal between {names} misses its fit by {net_err:e}"))) }
    if spine_err > bar { return Err(KernelError::failed(format!("the spine between {names} misses its fit by {spine_err:e}"))) }
    // the strips, the faces' meeting and the sections, as `roll` builds a run that ends
    let loop_pts: Vec<V> = (0..16*walk.len()).map(|k| point_at(k as f64/16.)).collect();
    let strips = [0,1].map(|k| reframed(&surfaces[k],&loop_pts));
    let reversed = [m.faces[0].reversed,m.faces[1].reversed];
    let piece = open_run(b,&m.chain,&net,net_err,strips,&frame_at,&r_at,&|u| tangent_at(t_of(u)),&trims,reversed,m.concave,
        tol,&[],&[])?;
    found()?;
    let given = canal_given(&piece,&net,&contacts,&surfaces,tol);
    let mut ed = piece.edit();
    ed.give_all(&given);
    let piece = ed.finish();
    Ok(Rolled {piece,chain:m.chain.clone(),spine:spine_fit,contacts,concave:m.concave,r:r_most,reach,trims})
}

/// **Rolled pieces glued into one chain** at the sections they share, each piece in turn joined to
/// those before it (`boolean::glued`) — a rim's runs and the corners between them, filled in at
/// once, so no two of them are traced against each other — and the chain's edges measured. `Err`
/// where a piece shares no section with those before it.
pub fn joined(pieces: &[Brep],tol: f64) -> Result<Brep,KernelError> {
    let (first,rest) = pieces.split_first().ok_or_else(|| KernelError::failed("no rolled pieces to join"))?;
    let mut chain = first.clone();
    for (k,p) in rest.iter().enumerate() {
        chain = super::boolean::glued(&chain,p,join_bar(chain.size().max(p.size()),tol))
            .ok_or_else(|| KernelError::failed(format!("rolled piece {} shares no section with those before it",k+1)))?;
    }
    let mut ed = chain.edit();
    ed.measure_tolerances();
    Ok(ed.finish())
}

/// How far apart two rolled pieces' shared section may stand and be glued, the larger of the two
/// `size`: a rolled piece's cap is cut from its fitted canal, so its edges are the section's to
/// within the canal's fit (a ten-millionth of the boundary), and `8 tol` where that is more.
pub(crate) fn join_bar(size: f64,tol: f64) -> f64 { (2e-7*size).max(8.*tol) }

/// `roll_across`, or (`beside`) `roll_beside`'s part.
fn roll_part(b: &Brep,at: V,r: f64,tol: f64,wedge: &[(V,V)],beside: bool,turns: Option<&Pivots>) -> Result<Rolled,KernelError> {
    roll_part_on(b,at,r,tol,wedge,beside,turns,None)
}

/// `roll_part`, the faces' surfaces the ball rolls on `sheets` where given: the sides' own, each
/// sheet run on past its edges as far as the ball rolls past the run's ends (`run_on_past`).
#[allow(clippy::too_many_arguments)]
fn roll_part_on(b: &Brep,at: V,r: f64,tol: f64,wedge: &[(V,V)],beside: bool,turns: Option<&Pivots>,sheets: Option<[Surface;2]>)
    -> Result<Rolled,KernelError> {
    let mut m = meeting(b,at,tol)?;
    // (the faces' own surfaces, which the piece's contacts are given as meetings with)
    let own = m.surfaces.clone();
    let run_on = sheets.is_some();
    if let Some(s) = sheets { m.surfaces = s; }
    flat_enough(&m,r,tol)?;
    // the ball's centre is where the faces' offsets by its radius meet: along a curve, or — where
    // one closes onto what its surface is drawn about, a ball as wide as a cylinder — at a point
    // (a sheet's offset has no closed form: read by its signed distance, `Surface::parallel`)
    let (oa,ob) = match [0,1].map(|k| m.surfaces[k].parallel(m.sides[k]*r,tol)) {
        [Some(Offset::Surface(oa)),Some(Offset::Surface(ob))] => (oa,ob),
        [Some(oa),Some(ob)] => return standing(b,&m,[oa,ob],r,tol,wedge,beside),
        offsets => {
            // (a face curved round the ball tighter than it: a cylinder's, a sphere's or a torus's
            // tube's radius, said against the ball's)
            let k = offsets.iter().position(Option::is_none).unwrap_or(0);
            let tight = match m.surfaces[k] {
                Surface::Cylinder(_,big) | Surface::Sphere(_,big) | Surface::Torus(_,_,big) => Some(big),
                _ => None,
            };
            let figure = |x: f64| (x*1e9).round()/1e9;
            let why = KernelError::failed(match tight {
                Some(big) => format!("the ball between {}, of radius {}, is larger than `{}` can hold, curved round it \
                    to a radius of {}: no ball of that radius touches it",m.names,figure(r),m.faces[k].name,figure(big)),
                None => format!("the ball between {} is larger than one of them can hold",m.names),
            });
            // (curved round it tighter than it, the face is crossed beside any point the ball touches
            // it at: none stands against it, #961)
            return Err(if tight.is_some() { why.being(crate::Kind::Impossible) } else { why })
        }
    };
    if beside {
        return Err(KernelError::failed(format!("the ball between {} rolls, standing nowhere: nothing of it is beside the run going on",
            m.names)))
    }
    // **the ball rolled on across a seam** (#1065's item 2): where a contact crosses a seam it goes
    // on across in another section than the crease's vertex, the run is the whole smooth crease;
    // one cut off by a face or closing round a loop (#1154 item 2) for `roll` alone (`turns`), and
    // where `roll_on` refuses it, the run's own construction as before
    // (a face it found too short for the ball is what the run going on over a seam is refused by)
    // (said where a run is refused, `too_large`: a loop is built by its runs from each of its edges, and
    // each of them rolled the whole of it, and read the wall behind it, for words none was refused in)
    let mut whole_refused: Option<(smooth::Crease,Option<KernelError>)> = None;
    // (and one a face cuts off lower than the ball, asked where a seam refuses the run, #1886)
    let mut cut_off: Option<smooth::Crease> = None;
    if wedge.is_empty() {
        if let Some(crease) = smooth::carried(b,&m,r,tol) {
            if !crease.whole() { return smooth::roll_on(b,&m,crease,r,tol) }
            cut_off = Some(crease.clone());
            if turns.is_some() {
                let why = if smooth::elsewhere(b,&m,&crease,r,tol) { None } else {
                    match smooth::rolled_or_apart(b,&m,crease.clone(),r,tol) { Ok(rolled) => return Ok(rolled),Err(why) => Some(why) }
                };
                whole_refused = Some((crease,why));
            }
        }
    }
    let too_large = || -> Option<KernelError> {
        let (crease,why) = whole_refused.clone()?;
        let m = meeting(b,at,tol).ok()?;
        let why = why.or_else(|| smooth::rolled_or_apart(b,&m,crease.clone(),r,tol).err())?;
        let why = smooth::says(b,&m,&crease,r,tol,why);
        (!why.about.is_empty()).then_some(why)
    };
    let turned_back = || smooth::turned_back(b,&meeting(b,at,tol).ok()?,cut_off.as_ref()?,r,tol);
    let onto = super::geom::Traced::new(oa,ob,Vec::new(),false);
    // **about one axis the round is turned**: between surfaces turned about one axis with straight
    // meridians round a loop that closes, the ball's centre runs round a circle about it and the
    // canal is the section — the corner, its legs to the contacts and the ball's arc between them —
    // turned once, exact (a torus face), as a flat there is (`flat_along`)
    if let Some((o,z)) = coaxial(&m.surfaces,tol).filter(|_| m.stops.is_empty()) {
        return revolved(b,&m,&onto,o,z,r,tol,wedge)
    }
    let (guess,knife) = (m.centre_guess(r),m.parting.is_some());
    // the ball's centre over the run's point `q` (`m` the ways from each face toward the region):
    // across the corner, and at a knife edge, where those ways are opposed, the seed carried there
    let p0 = m.p;
    let over = |q: V,m: [V;2]| if knife { add(q,sub(guess,p0)) } else { across(q,m,r) };
    let Meeting {uses,by,faces:[face_a,face_b],sides_faces,chain,stops,p,concave,sides,surfaces,
        names,..} = m;
    let names = || names.clone();
    // the section's corner: where the tangents at the contacts cross, and at a knife edge the edge
    // itself (`run_foot`), the tangents of a ball between faces parting gently crossing far off;
    // and how far it stands from the centre at most along the run
    let corner_at = |c: V,e: [V;2]| if knife { run_foot(b,&chain,c) } else { across(c,e,r) };
    let reach_of = |frame_at: &dyn Fn(f64) -> (V,[V;2])| if knife { knife_reach(b,&chain,frame_at,r,&names()) }
        else { corner_reach(frame_at,r,&names()) };
    // the spine: the offsets' meeting through the ball's centre in the corner at `p`
    let (oa,ob) = (&onto.a,&onto.b);
    // where the ball touches each face, and the direction from its centre to there: the offset's
    // gradient, the face's own where it has one in closed form, and where a sheet's is read past
    // its domain, its continuation's (`Surface::Offset`), as the ball's centre runs on it
    let toward = |k: usize,c: V| scale(unit([oa,ob][k].gradient(c)),-sides[k]);
    let seed = onto.project(guess);
    held_by(b,&names(),[0,1].map(|k| (sides_faces[k][0],&surfaces[k])),seed,r,tol)?;
    // **where a run ends, what cuts it off there** (`end_at`), and the ball's centre over the
    // vertex, `r` from each face
    let mut trims: Vec<(Trim,Vec<usize>,V)> = Vec::new();
    let mut pivots: Vec<Pivot> = Vec::new();
    let mut mitred: std::collections::BTreeSet<u32> = std::collections::BTreeSet::new();
    for &v in &stops {
        let p = b.vertices()[v as usize].p;
        let m = [0,1].map(|k| scale(toward(k,p),-1.));
        let c = onto.project(over(p,m));
        // a tangent chain's seam: the ball over the vertex, where its contact with the side going on
        // must stand on the seam too, or no one section joins this run to the next
        let section = |k: usize,f: usize,leaving: V| -> Result<Cut,KernelError> {
            ball_section(b,&uses,&sides_faces[k],f,v,(c,[toward(0,c),toward(1,c)],r),k,leaving,tol,&names())
                .map_err(|e| too_large().or_else(turned_back).unwrap_or(e))
        };
        // (where the run turns at a shallow crease and goes on, `turning`'s, it is cut off at the
        // mitre there, the next run's piece taking on from it)
        let mitre = match turns { Some(_) => mitre_at(b,&uses,&sides_faces,&chain,v,&surfaces,sides,c,r,concave,&names())?,None => None };
        let mitre = mitre.map(|(g,cut,pivot)| { pivots.extend(pivot); mitred.insert(v); (g,cut) });
        let (trim,faces) = end_at(b,&by,&sides_faces,&chain,v,m,tol,&names(),r,true,concave,&section,mitre)?;
        trims.push((trim,faces,c));
    }
    // **an end the run's own edge runs out at, its ball held by an edge that comes down to it** (#1969,
    // `overrun::runs_out`): the ball goes on over the face beyond, which cuts nothing off; the run is ended in
    // the ball's section over the vertex, what is left past it made by itself (`beyond_run`), and both cut off by the
    // other faces there (`gone`: each such end's vertex, the wall and the face beyond, and what cuts it off)
    let mut gone: Vec<(u32,[usize;2],Vec<Cut>)> = Vec::new();
    for (trim,faces,c) in &mut trims {
        let v = trim.vertex;
        if !concave || mitred.contains(&v) || trim.cuts.iter().any(|c| matches!(c,Cut::Section {..})) { continue }
        let Some((f,g)) = overrun::runs_out(b,&by,&chain,v,r,tol) else { continue };
        let along = unit(cross(toward(0,*c),toward(1,*c)));
        let leaving = chain.iter().find(|&&e| b.edges()[e].v.contains(&VertexId(v))).map_or(along,|&e| {
            let ed = &b.edges()[e];
            let EdgeCurve::Curve(x) = &ed.curve else { return along };
            if ed.v[0] == VertexId(v) { x.tangent(ed.t[0]) } else { scale(x.tangent(ed.t[1]),-1.) }
        });
        let was = faces.len();
        faces.retain(|&f| f != g);
        if faces.len() < was {
            let cut = cut_by(b,g,trim.o,unit(leaving),concave,r,tol,&names())?;
            trim.cuts.retain(|x| !x.same(&cut,tol));
            // (and no face reached over that one cuts the ball off either, `beyond_end`: the rib's side past the round)
            let sides: Vec<usize> = sides_faces.iter().flatten().copied().collect();
            if others_at(b,&by,&sides,v).iter().all(|&h| h == g) { faces.clear(); trim.cuts.clear(); }
        }
        // (the run's own cut its section over the vertex, once the ball is read there, below)
        let own = Cut::Plane {o:trim.o,keep:if dot(along,leaving) < 0. { scale(along,-1.) } else { along }};
        gone.push((v,[f,g],std::mem::replace(&mut trim.cuts,vec![own])));
    }
    // how far past each end the ball rolls before its section is cut off whole, past the nearest
    // cut, and the farthest of them
    let past_ends: Vec<f64> = trims.iter().map(|(trim,_,c)| {
        let along = unit(cross(toward(0,*c),toward(1,*c)));
        trim.cuts.iter().map(|cut| cut.beyond(trim.o,along,r)).fold(f64::INFINITY,f64::min)
    }).collect();
    let beyond = past_ends.iter().copied().filter(|x| x.is_finite()).fold(0.,f64::max);
    // **a run along a sheet that ends**: where the ball rolls on past a sheet's edge, it rolls on
    // the sheet run on along its tangents there (`Net::run_on`) as far as its contact reaches past
    // each end, the same surface over the face's own: rolled again on those
    if !run_on {
        let reached = |k: usize| -> Vec<V> { trims.iter().zip(&past_ends).filter(|(_,far)| far.is_finite()).map(|((_,_,c),&far)| {
            let along = unit(cross(toward(0,*c),toward(1,*c)));
            let out = if dot(along,sub(*c,seed)) < 0. { -far } else { far };
            add(add(*c,scale(along,out)),scale(toward(k,*c),r))
        }).collect() };
        let on = [0,1].map(|k| run_on_past(&surfaces[k],&reached(k),false));
        if on.iter().any(Option::is_some) {
            let [s0,s1] = on;
            let sheets = [s0.unwrap_or_else(|| surfaces[0].clone()),s1.unwrap_or_else(|| surfaces[1].clone())];
            return roll_part_on(b,at,r,tol,wedge,beside,turns,Some(sheets))
        }
    }
    // (where the run pivots at its ends, said to `turning` once it is rolled on the sheets it rolls
    // on)
    if let Some(turns) = turns { turns.borrow_mut().extend(pivots); }
    let spine = match super::ssi::intersect(oa,ob,tol) {
        super::ssi::Ssi::Curves(cs) => cs,
        super::ssi::Ssi::Same => return Err(KernelError::failed(format!("{} lie on one surface",names()))),
        super::ssi::Ssi::Traced => {
            // (a sheet's offset is read on its continuation, which runs on past the sheet as its
            // polynomials do, nowhere near the solid: traced only round the run, as far as a ball
            // rolling on past an end may need, its section's corner within `r / sin(θ/2)` of its
            // centre; any other round the whole body)
            let ((lo,hi),grow) = if [oa,ob].iter().any(|s| matches!(s,Surface::Offset(..))) {
                let mut bx = super::geom::EMPTY;
                for &e in &chain { if let EdgeCurve::Curve(c) = &b.edges()[e].curve { super::geom::widen(&mut bx,c.bounds(b.edges()[e].t)); } }
                (bx,(r+2.*distance(guess,p0)).max(beyond))
            } else { let (lo,hi) = b.bounds(); ((lo,hi),4.*r+norm(sub(hi,lo))) };
            super::ssi::trace(oa,ob,&[seed],lo.map(|x| x-grow),hi.map(|x| x+grow),tol)?
        }
    }.into_iter().min_by(|x,y| {
        let off = |c: &Curve| distance(c.point(c.inverse(seed)),seed);
        off(x).total_cmp(&off(y))
    }).ok_or_else(|| {
        // (a ball touching a face past its edge has no spine on a patch's offset — a draft ends
        // at its end sections: said of the face it runs off)
        let off = (0..2).map(|k| (k,add(seed,scale(toward(k,seed),r))))
            .find(|&(k,touch)| surfaces[k].off_patch(touch).is_some_and(|d| d > tol));
        match off {
            Some((k,touch)) => {
                let face = [face_a,face_b][k];
                let why = KernelError::failed(format!("the ball between {}, of radius {r}, is larger than `{}` can hold: it touches the \
                    face's surface past the face's own end, where it is not carried on",names(),face.name)).at(Witness::Point(touch));
                match b.faces().iter().position(|f| std::ptr::eq(f,face)) { Some(fi) => why.of(About::Face(fi)),None => why }
            }
            None => KernelError::failed(format!("the ball between {} rolls nowhere",names())),
        }
    })?;
    // **a run that ends**: at each end the faces there besides the two lie in one plane, which cuts
    // the fillet off; the ball rolls on past it and the piece is trimmed there
    let mut ends: Vec<Stop> = trims.into_iter().map(|(trim,faces,c)| Stop {trim,t:spine.inverse(c),faces}).collect();
    // each strip's surface, its seam turned away from the loop
    let loop_pts: Vec<V> = chain.iter().flat_map(|&e| { let ed = &b.edges()[e];
        (0..16).map(move |k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/16.,b.vertices())) }).collect();
    let strips = [0,1].map(|k| reframed(&surfaces[k],&loop_pts));
    // whether a closed loop winds round a strip (a branch pipe's crotch round the branch; round
    // both where a bore down a cone's tip holds its axis): the second is split where it is
    // seamed, below
    let mut winding = [0,1].map(|k| ends.is_empty() && winds(&strips[k],&loop_pts));
    // a side of faces cut from one sheet (`ring`): the edges between them the run reaches, each
    // with where along the sheet's `u` it stands, and the sheet's period round
    let joints: [Vec<(usize,f64)>;2] = [0,1].map(|k| {
        // (an analytic side's faces, one surface to the ball by `one_surface`, need not be equal)
        if !matches!(surfaces[k],Surface::BSpline(..)) { return Vec::new() }
        if sides_faces[k].iter().all(|&f| b.faces()[f].surface == b.faces()[sides_faces[k][0]].surface) { return Vec::new() }
        let on_run = |e: usize| b.edges()[e].v.iter().any(|v| chain.iter().any(|&c| b.edges()[c].v.contains(v)));
        (0..b.edges().len()).filter(|&e| on_run(e) && matches!(uses[e][..],[x,y] if x.0 != y.0
            && sides_faces[k].contains(&x.0) && sides_faces[k].contains(&y.0)))
            .map(|e| { let ed = &b.edges()[e]; (e,surfaces[k].inverse(ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()))[0]) })
            .collect()
    });
    // (a sheet of several faces that closes round is cut at the edges between them, by no seam)
    for k in 0..2 { winding[k] &= joints[k].is_empty() || surfaces[k].periods()[0].is_some() }
    // (the sheet's `u` round, whole: a ring's side is a sheet)
    let round_of = |k: usize| match &surfaces[k] { Surface::BSpline(_,net) => { let [a,z] = net.domain()[0]; z-a } _ => TAU };
    if (0..2).any(|k| !joints[k].is_empty() && (winding[0] || winding[1] || !ends.is_empty())) {
        return Err(KernelError::failed(format!("the fillet of {}: a side of faces cut from one sheet is rounded along a loop that closes, \
            winding round no other side",names())))
    }
    let (t0,span) = if ends.is_empty() {
        let Some(period) = spine.period() else {
            return Err(KernelError::failed(format!("the ball between {} rolls off the end of their meeting",names())));
        };
        // the canal starts where its contact with a winding strip crosses the strip's iso line
        // through a vertex of the loop, so the strip's seam runs between vertices both already have
        // — or where its contact with a side of faces of one sheet crosses an edge between them
        let mut t0 = spine.inverse(seed);
        let contact = |k: usize,t: f64| { let c = spine.point(t); add(c,scale(toward(k,c),r)) };
        if let Some(k) = (0..2).find(|&k| !joints[k].is_empty()) {
            let s = &surfaces[k];
            t0 = crossing(&|t| s.inverse(contact(k,t))[0],joints[k][0].1,round_of(k),t0,period)
                .ok_or_else(|| KernelError::failed(format!("the fillet of {}: its contact never crosses an edge of its side's sheet",names())))?;
        } else if let Some(k) = (0..2).find(|&k| winding[k]) {
            let s = &strips[k];
            let target = s.inverse(seam_vertex(b,&chain,s))[0];
            let contact = |t: f64| contact(k,t);
            t0 = crossing(&|t| s.inverse(contact(t))[0],target,periods_of(s)[0].unwrap_or(TAU),t0,period)
                .ok_or_else(|| KernelError::failed(format!("the fillet of {}: its contact never crosses the strip's seam",names())))?;
        }
        (t0,period)
    } else {
        // from one end's centre to the other's through the seed (the ends put in the order the
        // stretch runs), then on past each end's plane until the whole section there (the centre,
        // the arc, the corner, within its reach of the centre) lies beyond it
        let at_seed = spine.inverse(seed);
        let (mut lo,mut hi,flip) = match spine.period() {
            Some(p) => {
                let back = |t: f64| (at_seed-t).rem_euclid(p);
                let fwd = |t: f64| (t-at_seed).rem_euclid(p);
                if back(ends[0].t) <= back(ends[1].t) { (at_seed-back(ends[0].t),at_seed+fwd(ends[1].t),false) }
                else { (at_seed-back(ends[1].t),at_seed+fwd(ends[0].t),true) }
            }
            None => (ends[0].t.min(ends[1].t),ends[0].t.max(ends[1].t),ends[0].t > ends[1].t),
        };
        if flip { ends.swap(0,1); }
        if !(lo <= at_seed && at_seed <= hi) {
            return Err(KernelError::failed(format!("the run of {} does not lie between its ends",names())));
        }
        // (a curve that ends holds its point at its end: the ball rolls no farther on it)
        let (floor,ceiling) = match &spine {
            Curve::Traced(c) if !c.closed => (0.,c.pts.len() as f64-1.),
            Curve::BSpline(c) if !c.periodic => { let [a,z] = c.domain(); (a,z) }
            _ => (f64::NEG_INFINITY,f64::INFINITY),
        };
        let length = spine.period().unwrap_or(ceiling-floor);
        let step = if length.is_finite() { length/2048. } else { r/64. };
        // the section: the ball's centre, its arc, and the corner across it (at a knife edge the
        // edge itself, `run_foot`)
        let past = |t: f64,e: &Trim| {
            let c = spine.point(t);
            let ends = [toward(0,c),toward(1,c)];
            let corner = corner_at(c,ends);
            e.past((0..=8).map(|k| add(c,scale(slerp(ends[0],ends[1],k as f64/8.),r))).chain([c,corner]),0.1*r)
        };
        // (nor without end along a line, where no section of it is ever past what cuts it off)
        let far = if length.is_finite() { f64::INFINITY } else { 256.*r };
        let (first,last) = (lo,hi);
        let room = |lo: f64,hi: f64| lo >= floor.max(first-far) && hi <= ceiling.min(last+far) && spine.period().is_none_or(|p| hi-lo < p);
        // (and past the vertex, whose section the piece's strips run on to: a run cut off short of
        // its vertex, where it pivots at a crease, `mitre_at`, is past its cut there already)
        let short = |t: f64,j: usize| {
            let v = b.vertices()[ends[j].trim.vertex as usize].p;
            let ahead = dot(sub(v,spine.point(t)),spine.tangent(t));
            if j == 0 { ahead <= 0. } else { ahead >= 0. }
        };
        while !past(lo,&ends[0].trim) || short(lo,0) { lo -= step; if !room(lo,hi) { break } }
        while !past(hi,&ends[1].trim) || short(hi,1) { hi += step; if !room(lo,hi) { break } }
        if !room(lo,hi) {
            // (one face at both ends — a chord a rim's run starts and ends on — said once: the run
            // carried on round from both until they meet, no section cut off whole, is the whole
            // loop of the faces' meeting cut off by it, which is not built yet, #994)
            let [f,g] = [0,1].map(|j| &b.faces()[ends[j].faces[0]].name);
            return Err(KernelError::failed(if f == g {
                format!("the ball of {} cannot roll on past where `{f}` cuts it off at both its ends: carried on round \
                    from both until they meet, no section of it is cut off whole, and the loop round is not built yet",
                    names())
            } else {
                format!("the ball of {} cannot roll on past where `{f}` and `{g}` cut it off",names())
            }))
        }
        (lo,hi-lo)
    };
    // **between two planes the round is a cylinder**, as the flat there is a plane (`flat_along`),
    // and so between planes and cylinders all running along a straight spine (a knife edge where
    // a wall goes on tangent into a groove): every section the same, the piece is the prism on the
    // section, its legs the faces' own sections from the edge to the contacts, a line on a plane
    // and an arc on a cylinder (`section_on`)
    // **a contact run off its face across a tangent seam beside the run** (`overrun`, #1161 item 1):
    // read first on the spine rolled on the sides' own faces, no prism where it does
    let ending: Vec<usize> = ends.iter().flat_map(|e| e.faces.iter().copied()).collect();
    let beside = overrun::going_over(b,overrun::seams_beside(b,&uses,&sides_faces,&chain,&ending,tol),
        &gone.iter().map(|(v,[f,g],_)| (*v,*f,*g)).collect::<Vec<_>>());
    let on_spine = |u: f64| { let c = spine.point(t0+span*u); (c,[toward(0,c),toward(1,c)]) };
    // (a stretch may run to an end where the run goes on tangent into the next, which takes on there)
    let open = [0,1].map(|j| ends.get(j).is_some_and(|e| e.trim.cuts.iter().any(|c| matches!(c,Cut::Section {..}))));
    // (and one against a lip to an end a face cuts off, the ball rolling on past it: at a crease the
    // run turns at, the next run is cut where the ball touches the faces, not the lip)
    let cut = [0,1].map(|j| ends.get(j).is_some_and(|e| !open[j] && !e.trim.cuts.is_empty() && !mitred.contains(&e.trim.vertex)));
    let (first_over,first_lips) = if beside.is_empty() { (Vec::new(),Vec::new()) }
        else {
            let held = |l: &overrun::Lip,u: f64| overrun::against(b,&[l],[oa,ob],on_spine(u),spine.tangent(t0+span*u),r,concave,&toward);
            overrun::overruns(b,&beside,&on_spine,&held,r,tol,open,cut,concave)
        };
    let spills = !first_over.is_empty() || !first_lips.is_empty();
    if spills && ends.is_empty() {
        return Err(KernelError::failed(format!("the ball of {} runs across a seam round a loop that closes, which is not built yet",
            names())))
    }
    // (and no less where the ball is held all along by an edge running with the spine, a wall's top as
    // straight as its foot (#1931): the canal is the cylinder about the line `r` from that edge and
    // from the other face)
    let ruled = match spine { Curve::Line {d,..} if ruled_along(&surfaces,&ends,d) => Some(d),_ => None };
    let along = |d: V| move |c: &Curve| matches!(c,Curve::Line {d: way,..} if norm(cross(unit(*way),unit(d))) < 1e-12);
    let lip = ruled.and_then(|d| overrun::throughout(b,&first_lips,&along(d))).filter(|_| first_over.is_empty());
    if let Some(d) = ruled.filter(|_| !spills || lip.is_some()) {
        // (a ball that would go into the face beyond the edge rolls against that: refused below by the
        // face that ends short of it, as where no lip holds it)
        let held = lip.and_then(|ls| { let ball = overrun::against(b,&ls,[oa,ob],on_spine(0.),d,r,concave,&toward)?; Some((ls,ball)) });
        let on = |u: f64,c: V| add(c,sub(spine.point(t0+span*u),spine.point(t0)));
        let frame = |u: f64| held.as_ref().map_or_else(|| on_spine(u),|&(_,(c,ways))| (on(u,c),ways));
        let mut sides_faces = sides_faces.clone();
        for l in held.iter().flat_map(|(ls,_)| ls) { sides_faces[l.k].push(l.into); }
        let reach = reach_of(&frame)?;
        if let Some((ls,_)) = held.as_ref().filter(|_| concave) { stands_clear(b,ls,&sides_faces,&ends,&frame,r,tol,&names())?; }
        holds_ball(b,&uses,&sides_faces,&chain,&ends,&frame,&surfaces,sides,r,reach,tol,&names(),wedge)?;
        let ((c0,e),(c1,_)) = (frame(0.),frame(1.));
        let trims: Vec<Trim> = ends.into_iter().map(|x| x.trim).collect();
        // (the edge's point in the section through `c0`: the faces' meeting is a line along the spine)
        let corner = add(p,scale(d,dot(sub(c0,p),d)));
        let piece = carried(&section_on(&surfaces,corner,c0,e,r,d),span,&trims)?;
        let touch = |c: V,k: usize| add(c,scale(e[k],r));
        let contacts = [segment(touch(c0,0),touch(c1,0))?,segment(touch(c0,1),touch(c1,1))?];
        let near: Vec<usize> = sides_faces.concat();
        let x = Rolled {piece,chain,spine:segment(c0,c1)?,contacts,concave,r,reach,trims};
        return if wedge.is_empty() { smooth::on_body(b,&|| meeting(b,at,tol),&near,x,tol) } else { Ok(x) }
    }
    // **a fill's ball against a lip at an end, its run carried on until its own section is past what cuts
    // it off there** (#1931): held at the edge, its touches stand in no section of the ball on the faces —
    // at a corner the edge comes down round, its centre swings on past the corner while its contact stays
    // (against a lip on either side at once, each: #1957; and whether its arc leaves each off the lip)
    let swung = |held: &[&overrun::Lip],on: (V,[V;2]),way: V| -> Option<((V,[V;2]),[bool;2])> {
        let mut ball = overrun::against(b,held,[oa,ob],on,way,r,concave,&toward)?;
        let mut off = [false;2];
        if !concave { return Some((ball,off)) }
        for l in held {
            let q = add(ball.0,scale(ball.1[l.k],r));
            if !l.stands(b,q,run_foot(b,&chain,q)) { return None }
        }
        for l in held { (ball,off[l.k]) = l.out_of(&surfaces[l.k],sides[l.k],ball,r)?; }
        Some((ball,off))
    };
    let (mut t0,mut span) = (t0,span);
    // (the lips held to an end, each with where along the spine, on past that end)
    let to_end: Vec<(&overrun::Lip,[f64;2])> = first_lips.iter().filter(|l| concave && (0..ends.len()).any(|j| l.runs_to(j)))
        .map(|l| (l,[if l.at[0] == 0. { f64::NEG_INFINITY } else { t0+span*l.at[0] },if l.at[1] == 1. { f64::INFINITY } else { t0+span*l.at[1] }]))
        .collect();
    for (j,end) in ends.iter_mut().enumerate().filter(|_| concave) {
        let held: Vec<&overrun::Lip> = first_lips.iter().filter(|l| l.runs_to(j)).collect();
        let Some(&l) = held.first() else { continue };
        let faces_meet = super::geom::Traced::new(surfaces[0].clone(),surfaces[1].clone(),Vec::new(),false);
        let vertex = b.vertices()[end.trim.vertex as usize].p;
        // (gone on over the face beyond: the run stops in the ball's section
        // over the vertex, and what of the next edge's ball stands in front of the wall past it is `beyond_run`'s)
        let open = gone.iter().any(|(v,..)| *v == end.trim.vertex);
        // (how far along its parameter the spine goes in a length of one there)
        let pace = { let h = 1e-3*span; h/distance(spine.point(end.t),spine.point(end.t+if j == 0 { h } else { -h })) };
        if open {
            // (round a closed spine, its place nearest where the run ends)
            let near = if j == 0 { t0 } else { t0+span };
            if let Some(p) = spine.period() { end.t = near+around(end.t-near,-0.5*p,p); }
            let over = |t: f64| -> Option<(f64,V,V)> {
                let (c,way) = (spine.point(t),unit(spine.tangent(t)));
                let ((c,e),_) = swung(&held,(c,[toward(0,c),toward(1,c)]),way)?;
                let n = unit(cross(e[0],e[1]));
                let n = if (dot(n,way) < 0.) == (j == 0) { n } else { scale(n,-1.) };
                Some((dot(sub(vertex,c),n),c,n))
            };
            let step = pace*if j == 0 { -r/64. } else { r/64. };
            let at = |i: usize| end.t+step*(i as f64-128.);
            let stands = (0..384).find(|&i| matches!((over(at(i)),over(at(i+1))),(Some(x),Some(z)) if x.0 >= 0. && z.0 < 0.)).map(|i| {
                let (mut x,mut z) = (at(i),at(i+1));
                for _ in 0..60 { let m = 0.5*(x+z); if over(m).is_some_and(|m| m.0 >= 0.) { x = m } else { z = m } }
                x
            }).filter(|&t| over(t).is_some_and(|(_,c,_)| held.iter().any(|l| l.gone_over(b,c).is_some())));
            // (or, where the run's sections all but stand still past where the ball comes off the edge — the
            // face beyond comes down square across it, a vane's slope — a fifth of a radius short of that, the
            // ball rolled on from there along the edge itself, `beyond_run`)
            let resting = |t: f64| over(t).is_some_and(|(_,c,_)| held.iter().all(|l| l.gone_over(b,c).is_none()));
            let short = || {
                let first = (0..384).find(|&i| resting(at(i)))?;
                let last = (first..384).take_while(|&i| resting(at(i))).last()?;
                let back = (1..=12).rev().filter(|&k| last >= first+k).map(|k| at(last-k)).next()?;
                Some(back)
            };
            let Some((x,(_,c,n))) = stands.or_else(short).and_then(|t| Some((t,over(t)?))) else {
                return Err(KernelError::failed(format!("the ball of {}, of radius {}, goes on over `{}` where its edge runs out, and no \
                    section of it stands over that end at {vertex:.4?}, which is not built yet",names(),crate::util::json::fmt_g(r,6),
                    b.faces()[l.into].name.joined())).at(Witness::Point(vertex)).of(About::Face(l.on)))
            };
            end.trim.cuts = vec![Cut::Section {o:c,keep:scale(n,-1.),reach:4.*r}];
            end.t = x;
        }
        let margin = if open { 0.02*r } else { 0.1*r };
        let past = |t: f64| -> Option<bool> {
            let (c,way) = (spine.point(t),unit(spine.tangent(t)));
            let ((c,e),_) = swung(&held,(c,[toward(0,c),toward(1,c)]),way)?;
            let n = unit(cross(e[0],e[1]));
            let n = if dot(n,way) < 0. { scale(n,-1.) } else { n };
            let corner = crossing_plane(&faces_meet,c,n,across(c,e,r));
            // (cut off at a section of its own, `gone`, what matters is that one, which may stand short of the vertex)
            let end_at = match &end.trim.cuts[..] { [Cut::Section {o,..}] if open => *o,_ => vertex };
            let ahead = dot(sub(end_at,c),n);
            Some((if j == 0 { ahead > 0. } else { ahead < 0. })
                && end.trim.past((0..=8).map(|k| add(c,scale(slerp(e[0],e[1],k as f64/8.),r))).chain([c,corner]),margin))
        };
        let by = if open { pace*r/256. } else { r/32. };
        let (from,step) = (if open { end.t } else if j == 0 { t0 } else { t0+span },if j == 0 { -by } else { by });
        // (the first place past it, or between the last short of it and the first where no ball is held)
        let mut on = (0..1024).map(|i| from+step*i as f64).map(|t| (t,past(t))).find(|(_,p)| *p != Some(false));
        if let Some((t,None)) = on {
            let (mut short,mut off) = (t-step,t);
            for _ in 0..60 {
                let m = 0.5*(short+off);
                match past(m) { Some(false) => short = m,None => off = m,held => { on = Some((m,held)); break } }
            }
            // (and the first past it, no farther than asked: where the ball comes off the edge its centre
            // turns along the sections the run is read in, and no smooth row follows it up to there)
            if let Some((m,Some(true))) = &mut on {
                for _ in 0..24 { let x = 0.5*(short+*m); if past(x) == Some(true) { *m = x } else { short = x } }
            }
        }
        let Some((t,Some(true))) = on else {
            let [f,g] = [l.on,l.into].map(|f| b.faces()[f].name.joined());
            return Err(KernelError::failed(format!("the ball of {}, of radius {}, is larger than `{f}` can hold, ending there lower than it touches them: \
                it rolls against its edge with `{g}`, and comes off that edge's end at {vertex:.4?} before what ends the run there cuts it off, which is not built yet",
                names(),crate::util::json::fmt_g(r,6))).at(Witness::Point(vertex)).of(About::Face(l.on)))
        };
        if j == 0 { span += t0-t; t0 = t } else { span = t-t0 }
    }
    // the spine read along a smooth guide: a trace's own parameter turns at every point it was
    // marched through, which no smooth fit follows; a cubic through its points, by chord length,
    // projected back onto both offsets point by point, is exact and smooth between its ends
    // (by how far the ball goes where a lip holds it to an end: about a corner its edge comes down round
    // it swings far over a short way of the spine, farther the nearer it comes to leaving the edge)
    let goes = |t: f64| -> V {
        let c = spine.point(t);
        let held: Vec<&overrun::Lip> = to_end.iter().filter(|(_,at)| at[0] < t && t < at[1]).map(|&(l,_)| l).collect();
        if held.is_empty() { return c }
        swung(&held,(c,[toward(0,c),toward(1,c)]),unit(spine.tangent(t))).map_or(c,|((c,_),_)| c)
    };
    let guide = if to_end.is_empty() { smooth_guide(&spine,t0,span) } else { guide_by(&spine,t0,span,&goes) }.ok_or_else(|| KernelError::failed("the spine could not be read smoothly"))?;
    // the ball's centre at `u` and the directions to its contacts, each projected once however
    // many points of the canal's arc there are read (the fit asks each `u` for its whole row)
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64,(V,[V;2])>::new());
    let on_guide = |u: f64| -> (V,[V;2]) { let c = onto.project(guide.point(u.clamp(0.,1.))); (c,[toward(0,c),toward(1,c)]) };
    // (where a contact runs across a seam, the ball there on the face beyond's offset, read again
    // along the guide; and where it runs against a lip, along the other side's offset to the ball
    // the lip holds)
    let alone = |l: &overrun::Lip,u: f64| overrun::against(b,&[l],[oa,ob],on_guide(u),guide.d2(u).1,r,concave,&toward);
    let (over,mut lips) = if spills { overrun::overruns(b,&beside,&on_guide,&alone,r,tol,open,cut,concave) } else { (Vec::new(),Vec::new()) };
    // (the lips that hold the ball at `u`, one of a side)
    let holding = |lips: &[overrun::Lip],u: f64| -> Vec<usize> {
        (0..2).filter_map(|k| lips.iter().position(|l| l.k == k && l.holds(u))).collect()
    };
    let read_at = |lips: &[overrun::Lip],u: f64| {
        let u = u.clamp(0.,1.);
        let held: Vec<&overrun::Lip> = holding(lips,u).into_iter().map(|i| &lips[i]).collect();
        swung(&held,on_guide(u),guide.d2(u).1)
    };
    // (one some ball along it does not rest on alone holds none: refused below by the face that ends there)
    if concave {
        let lost: Vec<usize> = (0..=256).map(|i| i as f64/256.).filter(|&u| !holding(&lips,u).is_empty() && read_at(&lips,u).is_none())
            .flat_map(|u| holding(&lips,u)).collect();
        // (and one the ball goes on over the face beyond of, but on from there to the run's end, is no lip to it:
        // the fill would stand a wall in the air over it, #1969)
        let lost: Vec<usize> = lost.into_iter().chain((0..lips.len()).filter(|&i| {
            let l = &lips[i];
            let over: Vec<bool> = (0..=256).map(|i| i as f64/256.).filter(|&u| l.holds(u))
                .map(|u| read_at(&lips,u).is_some_and(|((c,_),_)| l.gone_over(b,c).is_some())).collect();
            let (first,last) = (over.iter().take_while(|&&x| x).count(),over.iter().rev().take_while(|&&x| x).count());
            over.iter().filter(|&&x| x).count() > first*usize::from(l.runs_to(0))+last*usize::from(l.runs_to(1))
        })).collect();
        // (said of the run itself where it was to go on over an end: a rib's top so low that the ball rests on
        // that, from end to end)
        if let Some(l) = lost.iter().map(|&i| &lips[i]).find(|l| gone.iter().any(|(_,[f,_],_)| *f == l.on)) {
            // (the face it rests on nearest the run's middle)
            let over = (0..=256).map(|i| 0.5+f64::from(if i%2 == 0 { -i } else { i+1 })/512.).filter(|&u| l.holds(u))
                .find_map(|u| read_at(&lips,u).and_then(|((c,_),_)| l.gone_over(b,c))).unwrap_or(l.into);
            let at = guide.point(0.5);
            return Err(KernelError::failed(format!("the ball of {}, of radius {}, is larger than `{}` can hold, ending there lower than it touches them: \
                it comes to rest on `{}` past that edge along the run, and not at its end alone, which is not built yet",
                names(),crate::util::json::fmt_g(r,6),b.faces()[l.on].name.joined(),b.faces()[over].name.joined()))
                .at(Witness::Point(at)).of(About::Face(l.on)))
        }
        let mut i = 0;
        lips.retain(|_| { i += 1; !lost.contains(&(i-1)) });
    }
    let lips = lips;
    let at_lips = |u: f64| read_at(&lips,u);
    let meetings: Vec<super::geom::Traced> = over.iter().map(|o| {
        let mut s = [oa.clone(),ob.clone()];
        s[o.k] = o.offset.clone();
        let [x,y] = s;
        super::geom::Traced::new(x,y,Vec::new(),false)
    }).collect();
    let frame_of = |u: f64| -> (V,[V;2]) {
        if let Some(i) = over.iter().position(|o| o.holds(u)) {
            return over[i].frame(&meetings[i],guide.point(u.clamp(0.,1.)),&|c| toward(1-over[i].k,c))
        }
        if !lips.iter().any(|l| l.holds(u)) { return on_guide(u) }
        at_lips(u).map_or_else(|| on_guide(u),|(ball,_)| ball)
    };
    let frame_at = |u: f64| -> (V,[V;2]) {
        let u = u.clamp(0.,1.);
        if let Some(&f) = frames.borrow().get(&u.to_bits()) { return f }
        let f = frame_of(u);
        frames.borrow_mut().insert(u.to_bits(),f);
        f
    };
    let canal = |u: f64,v: f64| { let (c,e) = frame_at(u); add(c,scale(slerp(e[0],e[1],v),r)) };
    let reach = reach_of(&frame_at)?;
    // (held at an edge, the faces' own corner stands farther off than where its arc's tangents cross)
    let reach = if concave && !lips.is_empty() {
        reach.max(knife_reach(b,&chain,&frame_at,r,&names())?)
    } else { reach };
    // (read uncached: the band's probes are no stations the fit asks for; a face a contact runs
    // onto across a seam one of its side's)
    let mut held = sides_faces.clone();
    for o in &over { held[o.k].push(o.into); }
    // (and a lip's face beyond, which the ball touches only at the lip)
    for l in &lips { for x in &l.edges { if !held[l.k].contains(&x.into) { held[l.k].push(x.into); } } }
    if concave { stands_clear(b,&lips.iter().collect::<Vec<_>>(),&held,&ends,&frame_at,r,tol,&names())?; }
    holds_ball(b,&uses,&held,&chain,&ends,&frame_of,&surfaces,sides,r,reach,tol,&names(),wedge)?;
    // fitted to a tenth of the boundary's own tolerance however loosely `tol` reads it
    // (`canal_fitted`), and refused past the bar asked, no worse than a ten-millionth of the
    // boundary: its contacts are read at what was measured (`Edge::tol`)
    let bar = tol.max(1e-7*b.size());
    // (at an end the ball reaches standing on a face beyond a seam, the section is that ball's: its
    // centre where its path crosses the plane of the ball on the side's own face, which holds the
    // seam the run goes on across, and the plane of its arc — the next run's ball there too, its
    // contacts the same, so the two pieces end on one arc; the side's own ball's plane cuts the two
    // canals, which part beyond it, along two curves)
    for (j,end) in ends.iter_mut().enumerate() {
        if !over.iter().any(|o| o.ends()[j]) { continue }
        for cut in &mut end.trim.cuts {
            let Cut::Section {o:at,keep,..} = cut else { continue };
            let side = |u: f64| dot(sub(frame_of(u).0,*at),*keep);
            const N: usize = 256;
            let ds: Vec<f64> = (0..=N).map(|i| side(i as f64/N as f64)).collect();
            let near = section_through(&on_guide,*at).unwrap_or(j as f64);
            let Some(i) = (0..N).filter(|&i| ds[i]*ds[i+1] <= 0.)
                .min_by(|&x,&y| (x as f64/N as f64-near).abs().total_cmp(&((y as f64/N as f64-near).abs()))) else { continue };
            let u = crate::util::roots::bracketed_root(|u| Some(side(u)),i as f64/N as f64,ds[i],(i+1) as f64/N as f64,ds[i+1],1e-15);
            let (c,e) = frame_of(u);
            let n = unit(cross(e[0],e[1]));
            *keep = if dot(n,*keep) < 0. { scale(n,-1.) } else { n };
            *at = c;
        }
    }
    // where the run goes on tangent into another face: the section through the ball's centre over
    // that end's vertex, where this piece is cut off and the next starts
    let mut breaks: Vec<f64> = ends.iter().flat_map(|e| &e.trim.cuts).filter_map(|c| match c {
        Cut::Section {o,..} => section_through(&frame_at,*o),
        _ => None,
    }).collect();
    // and where a contact crosses the edge a sheet was run on past (`run_on_past`): the sheet's
    // tangent extension goes on from there with its rate, not its curvature
    for k in 0..2 {
        if surfaces[k] != own[k] { breaks.extend(edge_crossings(&own[k],&surfaces[k],&|u| canal(u,k as f64))); }
        breaks.extend(knot_crossings(&surfaces[k],&|u| canal(u,k as f64)));
    }
    // and where a contact crosses a seam onto the face beyond and back, or a lip
    let crossings = over.iter().map(|o| o.at).chain(lips.iter().map(|l| l.at)).flatten();
    breaks.extend(crossings.filter(|&a| a > 0. && a < 1.));
    // and where a fill's ball goes from one of a lip's edges to the next, or its arc comes off the lip
    let mut rests: Vec<overrun::Rest> = Vec::new();
    for l in lips.iter().filter(|_| concave) {
        let read = |u: f64| at_lips(u).map(|((c,_),off)| (c,off[l.k]));
        let turns = l.turns(b,&read);
        rests.extend(l.along(b,&turns,&read,&|u| canal(u,l.k as f64)));
        breaks.extend(turns);
    }
    let Canal {net,err:net_err,spine:spine_fit,spine_err,contacts} =
        canal_fitted(&|u| { let (c,e) = frame_at(u); (c,e,r) },tol,b.size(),&breaks).ok_or_else(|| KernelError::failed("the canal could not be fitted"))?;
    if net_err > bar { return Err(KernelError::failed(format!("the canal between {} misses its fit by {net_err:e}",names()))); }
    if spine_err > bar { return Err(KernelError::failed(format!("the spine between {} misses its fit by {spine_err:e}",names()))); }
    // (each end cuts the whole piece off: the set keeps a point on its side of every face at either
    // end, `crease.ends`, wherever along the run it stands — but a face the crease goes across again
    // cuts it about its end alone, in both, `Trim::crossed_again`)
    let trims: Vec<Trim> = ends.iter().map(|e| e.trim.clone()).collect();
    let reversed = [face_a.reversed,face_b.reversed];
    // a loop winding round both strips: the second's contact split where it crosses that strip's
    // iso line through the loop's first vertex (the first's starts there already)
    let split = if winding[0] && winding[1] {
        let s = &strips[1];
        let contact = |u: f64| canal(u,1.);
        Some(crossing(&|u| s.inverse(contact(u))[0],s.inverse(seam_vertex(b,&chain,s))[0],periods_of(s)[0].unwrap_or(TAU),0.,1.)
            .ok_or_else(|| KernelError::failed(format!("the fillet of {}: its second contact never crosses its strip's seam",names())))?)
            // (none where it crosses there at the canal's start already)
            .filter(|&u| u > 1e-9 && u < 1.-1e-9)
    } else { None };
    // a ring's contact cut where it crosses each edge between its faces: the canal's `u` there
    let cut = |k: usize| joints[k].iter().map(|&(e,target)| {
        let u = crossing(&|u| surfaces[k].inverse(canal(u,k as f64))[0],target,round_of(k),0.,1.)?;
        Some((if u < 1e-9 || u > 1.-1e-9 { 0. } else { u },e))
    }).collect::<Option<Vec<_>>>()
        .ok_or_else(|| KernelError::failed(format!("the fillet of {}: its contact misses an edge of its side's sheet",names())));
    let cuts: [Vec<(f64,usize)>;2] = [cut(0)?,cut(1)?];
    let piece = if ends.is_empty() && cuts.iter().any(|c| !c.is_empty()) {
        build_ring(b,&chain,&net,&strips,reversed,concave,tol,net_err,&cuts)?
    } else if ends.is_empty() { build(b,&chain,&net,&strips,reversed,concave,tol,net_err,split)? } else {
        open_run(b,&chain,&net,net_err,strips,&frame_at,&|_| r,&|u| guide.d2(u.clamp(0.,1.)).1,&trims,reversed,concave,tol,
            &over,&rests)?
    };
    // (past an end the ball goes on over, what stands in front of the wall there)
    let (mut piece,mut horns) = (piece,Vec::new());
    for end in &ends {
        let Some(&(_,[f,g],ref cuts)) = gone.iter().find(|(v,..)| *v == end.trim.vertex) else { continue };
        let (Some(lip),[Cut::Section {o,keep,..}]) = (lips.iter().find(|l| l.on == f && l.over.contains(&g)),&end.trim.cuts[..])
            else { return Err(KernelError::failed(format!("the ball of {}, of radius {}, goes on over `{}` where its edge runs out at {:.4?}, \
                and `{}` holds it nowhere there, which is not built yet",names(),crate::util::json::fmt_g(r,6),b.faces()[g].name.joined(),
                end.trim.o,b.faces()[f].name.joined())).at(Witness::Point(end.trim.o)).of(About::Face(f))) };
        let (k,o,keep) = (lip.k,*o,*keep);
        let past = beyond_run(b,[&surfaces[k],&surfaces[1-k]],[sides[k],sides[1-k]],lip,g,(o,keep),end.trim.o,r,tol,&names())?;
        let mut whole = vec![piece];
        for (piece,given) in past { whole.push(piece); horns.push(given); }
        piece = trimmed(joined(&whole,tol)?,&[Trim {cuts:cuts.clone(),..end.trim.clone()}])?;
    }
    // (no contact given on a side whose contact runs onto another face: it leaves the side's
    // surface there)
    // (a contact given in stretches, each along an edge that holds the ball or off it: one lies along the
    // body's edge all its length or not at all)
    let given: Vec<_> = canal_given(&piece,&net,&contacts,&own,tol).into_iter()
        .map(|mut g| {
            for k in (0..2).filter(|&k| g.surfaces[1] == own[k]) { g.curves = g.curves.iter().flat_map(|c| overrun::parted(c,k,&rests)).collect(); }
            g
        })
        .filter(|g| !over.iter().any(|o| g.surfaces[1] == own[o.k]))
        .chain(overrun::given(&piece,&net,&contacts,&over)).chain(horns).collect();
    let mut ed = piece.edit();
    ed.give_all(&given);
    let piece = ed.finish();
    // (what its cuts leave of it stands on the body, `on_body`: a wedge's run rolls on past the seam
    // the piece beyond it is made at)
    let x = Rolled {piece,chain:chain.clone(),spine:spine_fit,contacts,concave,r,reach,trims};
    if !wedge.is_empty() { return Ok(x) }
    // (where an arc comes off a lip behind the wall, the piece's edge is no contact: the lip's is)
    let touched = |u: f64| -> [V;2] {
        let mut at = { let (c,e) = frame_at(u); e.map(|e| add(c,scale(e,r))) };
        for l in lips.iter().filter(|l| l.holds(u)) { if let Some(q) = l.touch(b,frame_at(u).0) { at[l.k] = q; } }
        at
    };
    let touches = (concave && !lips.is_empty()).then(|| (0..=256).flat_map(|i| touched(i as f64/256.)).collect());
    smooth::on_body_at(b,&|| meeting(b,at,tol),&held.concat(),x,touches,tol)
}

/// **What a fill leaves in front of its wall past where its run is cut off, its own edge running out** (#1969),
/// from the ball about `o`, in its section there (the run on the side `keep`): the ball held by the wall's edge
/// (`lip`) until it comes to touch the face `g` beyond it, where it does not yet (`overrun::About`), and then gone
/// on over that face and the floor, to where its touch on the floor comes to the wall's own surface and no more
/// of it stands in front of the wall. `[wall, floor]` are the two surfaces, `sides` which way each one's distance
/// runs toward the ball. Each piece with what its canal is told of its contact with the floor.
#[allow(clippy::too_many_arguments)]
fn beyond_run(b: &Brep,[wall,floor]: [&Surface;2],sides: [f64;2],lip: &overrun::Lip,g: usize,(o,keep): (V,V),vertex: V,r: f64,tol: f64,names: &str)
    -> Result<Vec<(Brep,super::topo::Given)>,KernelError> {
    let refused = |why: &str| KernelError::failed(format!("the ball of {names}, of radius {}, goes on over `{}` where its edge runs out at \
        {vertex:.4?}, and {why}, which is not built yet",crate::util::json::fmt_g(r,6),b.faces()[g].name.joined()))
        .at(Witness::Point(vertex)).of(About::Face(g));
    let Some((over,side)) = overrun::beyond(b,g,r) else { return Err(refused("no ball of that radius rolls on that face")) };
    let Some(Offset::Surface(on)) = floor.parallel(sides[1]*r,tol) else { return Err(refused("no ball of that radius rolls on")) };
    let crease = super::geom::Traced::new(wall.clone(),floor.clone(),Vec::new(),false);
    // the crease where the ball's section crosses it
    let corner = |c: V,w: [V;2]| { let n = unit(cross(w[0],w[1])); crossing_plane(&crease,c,n,across(c,w,r)) };
    let down = |c: V| scale(unit(on.gradient(c)),-sides[1]);
    let front = |p: V| sides[0]*wall.implicit(p);
    let of = Cell {wall,floor,front:&front,r,tol,size:b.size()};
    let mut out = Vec::new();
    let (mut o,mut onward) = (o,scale(keep,-1.));
    if lip.gone_over(b,o).is_none() {
        let about = overrun::Resting::of(b,&lip.edges,o,onward,&on,r).ok_or_else(|| refused("the edge that holds it there cannot be followed"))?;
        let ball = |u: f64| { let (c,q) = about.at(u).unwrap_or((o,o)); (c,[scale(sub(q,c),1./r),down(c)]) };
        // where each point of its arc comes to the wall, if all do before it comes off the edge: its section is the
        // wall's own there, all but, and no more of the ball stands in front of it. (An arc's vane is hollow or
        // round by less than the ball turns in a hundredth of its way: as far past as it pokes into the face
        // beyond by less than a canal may miss its ball, `Cell::built`)
        let (x,z) = (ball(0.).1[0],ball(1.).1[0]);
        let most = 1.+(2.*tol.max(1e-7*b.size())/r).sqrt()/dot(x,z).clamp(-1.,1.).dacos().max(1e-3);
        let closes = (0..=16).map(|i| of.shut(&ball,i as f64/16.,most)).collect::<Option<Vec<f64>>>();
        let way = about.curve();
        let first = ball(0.);
        if let Some(closes) = closes {
            let end = closes.into_iter().fold(0.,f64::max)+0.01;
            out.push(of.built(&|u| ball(end*u),corner(first.0,first.1),Some(way),Close::Wall).map_err(|why| refused(&why))?);
            return Ok(out)
        }
        let last = ball(1.);
        if front(add(last.0,scale(last.1[1],r))) <= 0. || arc_leaves(&of,last.0,last.1) <= 0. {
            return Err(refused("stands partly behind the wall where it comes onto that face"))
        }
        out.push(of.built(&ball,corner(first.0,first.1),Some(way),Close::Section(corner(last.0,last.1))).map_err(|why| refused(&why))?);
        let (n,on) = (unit(cross(last.1[0],last.1[1])),sub(last.0,ball(0.999).0));
        (o,onward) = (last.0,if dot(n,on) < 0. { scale(n,-1.) } else { n });
    }
    let meeting = super::geom::Traced::new(over.clone(),on.clone(),Vec::new(),false);
    let at = |s: f64| { let q = add(o,scale(onward,s)); crossing_plane(&meeting,q,onward,q) };
    let ball = |s: f64| { let c = at(s); (c,[scale(unit(over.gradient(c)),-side),down(c)]) };
    let foot = |s: f64| { let (c,w) = ball(s); front(add(c,scale(w[1],r))) };
    let step = r/32.;
    let Some(i) = (0..512).find(|&i| foot(step*(i+1) as f64) <= 0.) else { return Err(refused("does not come behind the wall again")) };
    let (a,z) = (step*i as f64,step*(i+1) as f64);
    let tip = crate::util::roots::bracketed_root(|s| Some(foot(s)),a,foot(a),z,foot(z),4.*f64::EPSILON);
    let located = Located::new(b,on_bar(tol));
    for k in 0..=16 {
        let (c,w) = ball(tip*k as f64/16.);
        if located.face_place(g,add(c,scale(w[0],r))) == super::query::Place::Out {
            return Err(refused("runs off that face before it comes behind the wall"))
        }
    }
    let first = ball(0.);
    out.push(of.built(&|u| ball(tip*u),corner(first.0,first.1),None,Close::Tip).map_err(|why| refused(&why))?);
    Ok(out)
}

/// How a fill's stretch ends (`Cell`): at a section of its ball, the crease there; along the wall, which its arc
/// comes to all along itself as it turns about the edge; or at a point, its touch on the floor come to the wall.
#[derive(Clone,Copy,PartialEq)]
enum Close { Section(V),Wall,Tip }

/// How fast the arc of the ball about `c`, its ways to its touches `w`, goes in front of the wall of `of` where it
/// leaves the edge at the first: against its length.
fn arc_leaves(of: &Cell,c: V,w: [V;2]) -> f64 {
    let q = add(c,scale(w[0],of.r));
    let t = unit(sub(w[1],scale(w[0],dot(w[0],w[1]))));
    let g = unit(of.wall.gradient(q));
    dot(t,g)*if (of.front)(add(q,scale(g,1e-3*of.r))) > 0. { 1. } else { -1. }
}

/// A stretch of a fill between two sections of its ball (`beyond_run`), on its wall's and its floor's surfaces:
/// `front` how far a point stands in front of the wall.
struct Cell<'s> { wall: &'s Surface,floor: &'s Surface,front: &'s dyn Fn(V) -> f64,r: f64,tol: f64,size: f64 }

impl Cell<'_> {
    /// How far in front of the wall the arc of `ball` at `u` stands `v` of the way along it, over `v`: the edge that
    /// holds it, where the arc starts, is on the wall itself.
    fn stands(&self,ball: &dyn Fn(f64) -> (V,[V;2]),u: f64,v: f64) -> f64 {
        let (c,w) = ball(u);
        if v <= 0. { return arc_leaves(self,c,w)*self.r*dot(w[0],w[1]).clamp(-1.,1.).dacos() }
        (self.front)(add(c,scale(slerp(w[0],w[1],v),self.r)))/v
    }

    /// The first `u` of `[0, most]` the arc's point at `v` is on the wall (`stands`).
    fn shut(&self,ball: &dyn Fn(f64) -> (V,[V;2]),v: f64,most: f64) -> Option<f64> {
        const N: usize = 64;
        let at = |i: usize| most*i as f64/N as f64;
        let over = |u: f64| self.stands(ball,u,v);
        let i = (0..N).find(|&i| over(at(i)) > 0. && over(at(i+1)) <= 0.)?;
        Some(crate::util::roots::bracketed_root(|u| Some(over(u)),at(i),over(at(i)),at(i+1),over(at(i+1)),f64::EPSILON))
    }

    /// The stretch the ball rolls over `[0, 1]` (its centre and its ways to the two touches), from the section
    /// with the crease at `corner` to where it `close`s: the sections, the ball's canal, and the two surfaces'. Its
    /// edge on the wall is the curve that `held` the ball, or where the ball's arc comes out from behind the wall.
    fn built(&self,ball: &dyn Fn(f64) -> (V,[V;2]),corner: V,held: Option<&Curve>,close: Close) -> Result<(Brep,super::topo::Given),String> {
        let &Cell {wall,floor,front,r,tol,size} = self;
        let Canal {net,err,..} = canal_fitted(&|u| { let (c,w) = ball(u); (c,w,r) },tol,size,&[]).ok_or("its canal could not be fitted")?;
        if err > tol.max(1e-7*size) { return Err("its canal misses its fit".into()) }
        let arc = |u: f64,v: f64| { let (c,w) = ball(u); add(c,scale(slerp(w[0],w[1],v),r)) };
        let exit = |u: f64| -> V {
            if held.is_some() { return arc(u,0.) }
            const N: usize = 32;
            let at = |i: usize| front(arc(u,i as f64/N as f64));
            let Some(i) = (0..N).rev().find(|&i| at(i) < -1e-9*r) else { return arc(u,0.) };
            if at(i+1) <= 0. { return arc(u,1.) }
            arc(u,crate::util::roots::bracketed_root(|v| Some(front(arc(u,v))),i as f64/N as f64,at(i),(i+1) as f64/N as f64,at(i+1),f64::EPSILON))
        };
        // (where the arc closes on the wall: at which of its sections, at each place along it)
        let shut = |v: f64| self.shut(ball,v,1.);
        let [turned,tip] = if close == Close::Wall { [shut(0.).ok_or("its arc does not close")?,shut(1.).ok_or("its arc does not close")?] } else { [1.;2] };
        let [[u0,u1],_] = net.domain();
        let last = net.poles[0].len()-1;
        let low = [net.poles[0][last],net.point(u0+(u1-u0)*tip,net.domain()[1][1])];
        let mut out = Brep::editor();
        let mut worst = err;
        let mut fit = |c: (Curve,f64)| { worst = worst.max(c.1); EdgeCurve::Curve(c.0) };
        let meets = |s: &Surface,p: V,q: V,t: &Surface| {
            let m = super::geom::Traced::new(s.clone(),t.clone(),Vec::new(),false);
            fitted(&m,p,q,&|s| crate::util::space::lerp(p,q,s),tol).map_err(|e| e.to_string())
        };
        // each section: its crease, where the arc leaves the wall and the touch on the floor, one point at a tip
        let feet = low.map(|p| out.vertex(p));
        let sections = [Some(corner),if let Close::Section(p) = close { Some(p) } else { None }];
        let mut made = Vec::new();
        for k in 0..2 {
            let Some(at) = sections[k] else {
                let (p,x) = if close == Close::Tip { (low[k],feet[k]) } else { let p = arc(turned,0.); (p,out.vertex(p)) };
                made.push((feet[k],x,low[k],p,None));
                continue
            };
            let (c,w) = ball(k as f64);
            let from = exit(k as f64);
            let plane = Surface::Plane(Frame::about(c,unit(cross(w[0],w[1]))));
            let [v,x] = [at,from].map(|p| out.vertex(p));
            let up = out.edge(fit(meets(wall,at,from,&plane)?),[0.,1.],[v,x]).index();
            let along = out.edge(fit(meets(floor,low[k],at,&plane)?),[0.,1.],[feet[k],v]).index();
            let ways = [unit(sub(from,c)),unit(sub(low[k],c))];
            let round = Curve::Circle(Frame::new(c,unit(cross(ways[0],ways[1])),ways[0]),r);
            let round = out.edge(EdgeCurve::Curve(round),[0.,dot(ways[0],ways[1]).clamp(-1.,1.).dacos()],[x,feet[k]]).index();
            made.push((v,x,at,from,Some((plane,[up,along,round]))));
        }
        let ends = [made[0].3,made[1].3];
        let ground = out.edge(fit(meets(wall,made[1].2,made[0].2,floor)?),[0.,1.],[made[1].0,made[0].0]).index();
        let touch = out.edge(EdgeCurve::Curve(column(&net,last)),[u0,u0+(u1-u0)*tip],[feet[0],feet[1]]).index();
        let closing = if close == Close::Wall {
            let (c,e) = fit_curve(&|v| if v <= 0. { ends[1] } else if v >= 1. { low[1] } else { shut(v).map_or(ends[1],|u| arc(u,v)) },3,16,tol)
                .ok_or("where it closes on the wall could not be fitted")?;
            Some(out.edge(fit((Curve::BSpline(Arc::new(c)),e)),[0.,1.],[made[1].1,feet[1]]).index())
        } else { None };
        let leaving = match held {
            Some(h) => {
                let [a,z] = ends.map(|p| h.inverse(p));
                let z = h.period().map_or(z,|p| a+around(z-a,-0.5*p,p));
                if a < z { out.edge(EdgeCurve::Curve(h.clone()),[a,z],[made[0].1,made[1].1]) }
                    else { out.edge(EdgeCurve::Curve(h.clone()),[z,a],[made[1].1,made[0].1]) }
            }
            None => {
                let (c,e) = fit_curve(&|s| if s <= 0. { ends[0] } else if s >= 1. { ends[1] } else { exit(s) },3,16,tol)
                    .ok_or("where it comes out of the wall could not be fitted")?;
                out.edge(fit((Curve::BSpline(Arc::new(c)),e)),[0.,1.],[made[0].1,made[1].1])
            }
        }.index();
        let canal = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net.clone()));
        let caps: Vec<[usize;3]> = made.iter().filter_map(|m| m.4.as_ref().map(|c| c.1)).collect();
        let with = |own: &[usize],k: usize| -> Vec<usize> { own.iter().copied().chain(caps.iter().map(|c| c[k])).collect() };
        // (each face's way out of the piece: a section's away from the other end, the ball's toward its centre)
        let (c0,w0) = ball(0.);
        let c1 = ball(1.).0;
        for (m,away) in made.iter().zip([sub(c0,c1),sub(c1,c0)]) {
            if let Some((plane,edges)) = &m.4 { face_out(&mut out,plane.clone(),away,edges,"end").map_err(|e| e.to_string())? }
        }
        face_out(&mut out,canal.clone(),scale(add(w0[0],w0[1]),-1.),&with(&[leaving,touch].into_iter().chain(closing).collect::<Vec<_>>(),2),"round").map_err(|e| e.to_string())?;
        for (s,own,k,name) in [(wall,[leaving,ground].into_iter().chain(closing).collect::<Vec<_>>(),0,"a"),(floor,vec![ground,touch],1,"b")] {
            // (into the wall, and into the floor: away from the ball)
            let n = unit(s.gradient(made[0].2));
            let out_of = if k == 0 { scale(n,if front(add(made[0].2,scale(n,1e-3*r))) > 0. { -1. } else { 1. }) }
                else { scale(n,if dot(n,w0[1]) < 0. { -1. } else { 1. }) };
            face_out(&mut out,s.clone(),out_of,&with(&own,k),name).map_err(|e| e.to_string())?;
        }
        out.measure_tolerances();
        let piece = out.finish_checked(10.*tol.max(worst)).map_err(|e| e.to_string())?;
        Ok((piece,super::topo::Given {surfaces:[canal,floor.clone()],curves:vec![column(&net,last)],touches:Vec::new()}))
    }
}

/// **Where along a run (`u` in `[0, 1]`) its `contact` with a sheet run on (`run_on_past`) crosses
/// an edge of the sheet's own domain**, `own` the face's sheet and `on` the sheet run on: each
/// change of whether its foot on `on` lies in `own`'s domain, bisected to rounding.
fn edge_crossings(own: &Surface,on: &Surface,contact: &dyn Fn(f64) -> V) -> Vec<f64> {
    let Some([[u0,u1],[v0,v1]]) = sheet_domain(own) else { return Vec::new() };
    let within = |u: f64| { let [a,b] = on.inverse(contact(u)); a >= u0 && a <= u1 && b >= v0 && b <= v1 };
    let steps = 256;
    let mut out = Vec::new();
    for i in 0..steps {
        let (mut a,mut z) = (i as f64/steps as f64,(i+1) as f64/steps as f64);
        let inside = within(a);
        if inside == within(z) { continue }
        while z-a > f64::EPSILON*4. { let m = 0.5*(a+z); if within(m) == inside { a = m } else { z = m } }
        out.push(0.5*(a+z));
    }
    out
}

/// The domain of a B-spline sheet, or of a turned spline (`profile_spline`), its turn round all of it:
/// the surfaces a ball or a flat runs on past the edges of (`run_on_past`).
fn sheet_domain(s: &Surface) -> Option<[[f64;2];2]> {
    if !matches!(s,Surface::BSpline(..)) && profile_spline(s).is_none() { return None }
    super::geom::domain(s)
}

/// The lines along which a surface's `order`th derivative may jump, by the parameter `k` constant
/// on each: a B-spline sheet's knots (`Net::jumps`), and a turned spline's profile's, along `v`.
fn seams_of(s: &Surface,k: usize,order: usize) -> Vec<f64> {
    match (s,profile_spline(s)) {
        (Surface::BSpline(_,n),_) => n.jumps(k,order),
        (_,Some(b)) if k == 1 => super::nurbs::jumps(&b.knots,b.degree,order),
        _ => Vec::new(),
    }
}

/// **Where a contact crosses a sheet's knot line of less than two derivatives' continuity**: a
/// knot of a cubic's multiplicity two or more inside its domain is a seam where the sheet's
/// curvature jumps, its offset there creased, and the ball's centre turning a corner — which no
/// cubic follows but by halving without end (a net its knots doubled was 3e-4 off its fit after
/// 4096 stretches). The canal is fitted piece by piece between such crossings
/// (`canal_fitted`'s breaks), as between the edges of a sheet run on. A turned spline's profile knots
/// are such lines round it. None for any other surface.
fn knot_crossings(on: &Surface,contact: &dyn Fn(f64) -> V) -> Vec<f64> {
    let lines = [0,1].map(|k| seams_of(on,k,2));
    if lines.iter().all(Vec::is_empty) { return Vec::new() }
    // which side of each seam the contact's foot stands at `u`
    let sides = |u: f64| -> Vec<bool> {
        let p = on.inverse(contact(u));
        lines.iter().enumerate().flat_map(|(k,ks)| ks.iter().map(move |&s| p[k] > s)).collect()
    };
    let steps = 256;
    let mut out = Vec::new();
    let mut before = sides(0.);
    for i in 1..=steps {
        let z = i as f64/steps as f64;
        let after = sides(z);
        for (j,(&x,&y)) in before.iter().zip(&after).enumerate() {
            if x == y { continue }
            let (mut a,mut b) = ((i-1) as f64/steps as f64,z);
            while b-a > f64::EPSILON*4. { let m = 0.5*(a+b); if sides(m)[j] == x { a = m } else { b = m } }
            out.push(0.5*(a+b));
        }
        before = after;
    }
    out
}

/// How near a foot's parameter, a fraction of the domain, stands to the domain's end to be held at
/// its edge (a point past the sheet).
const AT_EDGE: f64 = 1e-9;

/// Whether `p` stands past an edge of a sheet, on the sheet as its tangents there carry it on: its foot
/// held at the edge, and `p` off it outward by more than rounding (a wall square to the face it meets
/// holds its foot at the edge too, and `p` over it). Never past where a sheet closes on itself, or on
/// any other surface.
fn past_edge(s: &Surface,p: V) -> bool {
    let Some(domain) = sheet_domain(s) else { return false };
    let uv = s.inverse(p);
    let (x,su,sv) = s.d1(uv);
    let off = sub(p,x);
    (0..2).filter(|&k| periods_of(s)[k].is_none()).any(|k| {
        let [lo,hi] = domain[k];
        let out = if uv[k] <= lo+AT_EDGE*(hi-lo) { -1. } else if uv[k] >= hi-AT_EDGE*(hi-lo) { 1. } else { return false };
        out*dot(off,unit([su,sv][k])) > 1e-6*norm(off)
    })
}

/// How far past each end of `[lo, hi]`, its parameter `k`'s, the points of `pts` reach a sheet: those
/// whose feet on it are held there, each by its distance at the sheet's `rate` across the end (of the
/// foot and which end).
fn reached_past(s: &Surface,pts: &[V],k: usize,[lo,hi]: [f64;2],rate: &dyn Fn(Uv,usize) -> f64) -> [f64;2] {
    let mut by = [0.;2];
    for &p in pts {
        let uv = s.inverse(p);
        let edge = if uv[k] <= lo+AT_EDGE*(hi-lo) { 0 } else if uv[k] >= hi-AT_EDGE*(hi-lo) { 1 } else { continue };
        let rate = rate(uv,edge);
        if rate > 0. { by[edge] = f64::max(by[edge],distance(p,s.d1(uv).0)/rate); }
    }
    by
}

/// How far a sheet past an end of `[lo, hi]` by `by` is carried on by its own polynomials first: its
/// last span there, where the run on is `smooth` (`run_on_past`).
fn bent_on(knots: &[f64],[lo,hi]: [f64;2],high: bool,by: f64,smooth: bool) -> f64 {
    let span = if high { knots.iter().rev().map(|t| hi-t).find(|&x| x > 0.) } else { knots.iter().map(|t| t-lo).find(|&x| x > 0.) };
    if smooth { span.map_or(0.,|x| x.min(by)) } else { 0. }
}

/// **A sheet run on along its tangents as far as the points `pts` reach past its edges**
/// (`Net::run_past`): each edge a point's foot on the sheet falls on, run on by the point's distance
/// from there at the sheet's rate across it, and a twentieth of the domain more. A turned
/// spline's profile likewise (`turned_on_past`). None for any
/// other surface, and one every point's foot lies inside of. A `smooth` one is
/// carried on by its own polynomials (`Net::lengthened`) as far as its last span there is long, before
/// they turn away, and along its tangents from there: its curvature jumps along no line at the old
/// edge, as a flat's fit wants (`flat_on_sheet`).
pub(super) fn run_on_past(s: &Surface,pts: &[V],smooth: bool) -> Option<Surface> {
    if let Some(b) = profile_spline(s) {
        // (past its end the profile runs at its spline's rate, a parallel's too)
        let ends = b.domain();
        return turned_on_past(s,reached_past(s,pts,1,ends,&|_,edge| norm(b.d1(ends[edge]).1)),smooth)
    }
    let Surface::BSpline(f,n) = s else { return None };
    let mut net: Option<Net> = None;
    // (a sheet closing on itself has no edge where it does)
    for k in usize::from(periods_of(s)[0].is_some())..2 {
        let [lo,hi] = n.domain()[k];
        let margin = 0.05*(hi-lo);
        let by = reached_past(s,pts,k,[lo,hi],&|uv,_| { let (_,su,sv) = n.d1(uv[0],uv[1]); norm([su,sv][k]) });
        for (high,by) in [(false,by[0]),(true,by[1])] {
            if by <= 0. { continue }
            let (now,by) = (net.as_ref().unwrap_or(n),by+margin);
            let first = bent_on([&n.uknots,&n.vknots][k],[lo,hi],high,by,smooth);
            let carried = if first > 0. { now.lengthened(k,high,first) } else { None };
            net = Some(match carried {
                Some(net) if first < by => net.run_past(k,high,by-first)?,
                Some(net) => net,
                None => now.run_past(k,high,by)?,
            });
        }
    }
    net.map(|net| Surface::BSpline(*f,Arc::new(net)))
}

/// The spline a surface of revolution's profile is, or the one its profile is the parallel of
/// (`PlaneParallel`, over the same parameter). None for any other profile or surface.
fn profile_spline(s: &Surface) -> Option<&BSpline> {
    let Surface::Revolution(_,c) = s else { return None };
    match (&**c,c.defined::<PlaneParallel>()) {
        (Curve::BSpline(b),_) => Some(b),
        (_,Some(PlaneParallel {of:Curve::BSpline(b),span,..})) if *span == b.domain() => Some(b),
        _ => None,
    }
}

/// **A turned profile run on past its ends** by `by`, in its parameter, past each (`run_on_past`, a
/// surface of revolution's), and a twentieth of its domain more: its spline (`profile_spline`) as a
/// sheet's line of poles is, a rational one too, and a parallel's profile the parallel of its spline
/// run on. It stops at the axis, past which the profile is no longer in its half-plane. None for a
/// profile read round, which has no ends, and where it is run on past neither.
fn turned_on_past(s: &Surface,by: [f64;2],smooth: bool) -> Option<Surface> {
    let Surface::Revolution(f,c) = s else { return None };
    let b = profile_spline(s).filter(|b| !b.periodic)?;
    let parallel = c.defined::<PlaneParallel>();
    let margin = { let [lo,hi] = b.domain(); 0.05*(hi-lo) };
    // the profile's spline as a sheet of two rows, run on along its second parameter
    let mut net = Net::of(1,b.degree,vec![0.,0.,1.,1.],b.knots.clone(),vec![b.poles.clone();2],
        b.weights.as_ref().map(|w| vec![w.clone();2]));
    let spline = |n: &Net| Curve::BSpline(Arc::new(n.row(0)));
    for (high,by) in [(false,by[0]),(true,by[1])] {
        if by <= 0. { continue }
        let ([a,z],by) = (net.domain()[1],by+margin);
        // whether what is new of the profile on `n` keeps to its side of the axis
        let clear = |n: &Net| {
            let [n0,n1] = n.domain()[1];
            let (from,to) = if high { (z,n1) } else { (n0,a) };
            let c = match parallel { Some(p) => PlaneParallel::read(spline(n),p.w,p.d,[n0,n1]).curve(),None => spline(n) };
            (0..=16).all(|i| dot(sub(c.point(from+(to-from)*i as f64/16.),f.o),f.x) >= 0.)
        };
        // (its polynomials bend on, toward the axis it may be: half as far until they keep clear of it)
        let first = bent_on(&net.vknots,[a,z],high,by,smooth);
        let (bent,left) = (0..8).map(|i| first*0.5f64.dpowi(i)).filter(|&x| x > 0.)
            .find_map(|x| net.lengthened(1,high,x).filter(|n| clear(n)).map(|n| (n,by-x))).unwrap_or_else(|| (net.clone(),by));
        let straight = |x: f64| if x > 0. { bent.run_past(1,high,x) } else { Some(bent.clone()) };
        let mut longest = straight(left)?;
        if !clear(&longest) {
            // (as far as the axis)
            let (short,_) = crate::util::roots::bisect(0.,left,|a,b| 0.5*(a+b),|a,b| b-a > left*0.5f64.dpowi(48),
                |x| straight(x).is_some_and(|n| clear(&n)));
            longest = straight(short)?;
        }
        net = longest;
    }
    if net.domain()[1] == b.domain() { return None }
    let on = match parallel { Some(p) => PlaneParallel::new(spline(&net),p.w,p.d,Some(net.domain()[1]))?.curve(),None => spline(&net) };
    Some(Surface::Revolution(*f,Arc::new(on)))
}

/// A turned spline run on past both its profile's ends as far as the profile's poles are wide
/// (`turned_on_past`), as `geom::run_on_net` runs a sheet on. None for any other surface.
fn turned_on(s: &Surface) -> Option<Surface> {
    let b = profile_spline(s)?;
    let reach = super::geom::diagonal(super::geom::hull(b.poles.iter().copied()));
    let by = b.domain().map(|v| { let rate = norm(b.d1(v).1); if rate > 0. { reach/rate } else { 0. } });
    turned_on_past(s,by,false)
}

/// **A run that ends, its canal `net` fitted** (`roll`'s and `roll_varying`'s): the ball's centre
/// and the directions to its contacts at `u` (`frame_at`), its radius there (`r_at`) and the way
/// the run goes (`along`); built between the run's edges `chain`, cut off on past each end by
/// `trims`. A sheet's strip runs on past its face's edge where the run does (a round cut off by a
/// cap the sheet ends at): on the sheet carried on by its own polynomials, as the ball rolled there,
/// and the faces met there likewise.
#[allow(clippy::too_many_arguments)]
fn open_run(b: &Brep,chain: &[usize],net: &Net,net_err: f64,strips: [Surface;2],frame_at: &dyn Fn(f64) -> (V,[V;2]),
    r_at: &dyn Fn(f64) -> f64,along: &dyn Fn(f64) -> V,trims: &[Trim],reversed: [bool;2],concave: bool,tol: f64,
    over: &[overrun::Overrun],rests: &[overrun::Rest]) -> Result<Brep,KernelError> {
    let corner_of = |u: f64| { let (c,e) = frame_at(u); (c,e,across(c,e,r_at(u))) };
    let [[u0,u1],[v0,v1]] = net.domain();
    let reached: Vec<V> = (0..=64).flat_map(|i| { let u = u0+(u1-u0)*i as f64/64.; [net.point(u,v0),net.point(u,v1)] })
        .chain([0.,1.].map(|u| corner_of(u).2)).collect();
    let strips = strips.map(|s| carried_on(&s,&reached));
    let meeting = super::geom::Traced::new(strips[0].clone(),strips[1].clone(),Vec::new(),false);
    // the section's plane at `u`: through the ball's centre, square to its arc's plane, its normal
    // the way the run goes; where the faces meet in it, across the ball from its centre
    let section = |u: f64| -> (V,V) {
        let (c,e) = frame_at(u);
        let n = unit(cross(e[0],e[1]));
        (c,if dot(n,along(u)) < 0. { scale(n,-1.) } else { n })
    };
    let corner = |u: f64| { let (c,_,k) = corner_of(u); crossing_plane(&meeting,c,section(u).1,k) };
    let run = build_open(b,chain,net,&strips,&meeting,&section,&corner,[trims[0].vertex,trims[1].vertex],reversed,concave,tol,
        net_err,None,over,rests)?;
    // (an end's cut whose surface the crease goes across again is made about that end alone)
    let bar = on_bar(tol);
    let (again,rest): (Vec<Trim>,Vec<Trim>) = trims.iter().cloned().partition(|t| t.crossed_again(b,chain,None,bar));
    let mut run = trimmed(run,&rest)?;
    if !again.is_empty() {
        let sections = sections_along(frame_at,r_at);
        for t in &again {
            let at = [0.,1.].map(|u| distance(frame_at(u).0,t.o));
            let last = at[1] < at[0];
            let near = t.about_end(b,chain,&sections,last,r_at(f64::from(last)),bar)?;
            run = smooth::trimmed_near(run,std::slice::from_ref(t),&[near])?;
        }
    }
    Ok(run)
}

/// The canal's sections all along the run: each its arc's points and the corner across it, from
/// its start to its end, closer than any end's run on is short.
fn sections_along(frame_at: &dyn Fn(f64) -> (V,[V;2]),r_at: &dyn Fn(f64) -> f64) -> Vec<Vec<V>> {
    const N: usize = 2048;
    (0..=N).map(|i| {
        let u = i as f64/N as f64;
        let ((c,e),r) = (frame_at(u),r_at(u));
        (0..=8).map(|k| add(c,scale(slerp(e[0],e[1],k as f64/8.),r))).chain([across(c,e,r)]).collect()
    }).collect()
}

/// **A ball whose centre stands still**: where one face's offset by the ball's radius closes onto
/// a curve — a cylinder's onto its axis, the ball as wide as the cylinder — and meets the other's
/// offset in a point, the ball touches the first face round the great circle square to that curve
/// and the second at one point, and rounds the whole loop from there: each section's arc runs from
/// the circle to that point, a quarter of a great circle at most, so the canal is the half of the
/// ball's sphere on the point's side. The piece is that hemisphere, the strip of the first face
/// between the loop and the circle, and all of the second face inside the loop, which the sphere
/// touches at the point — a cylinder's rim rounded into a dome, a bore's floor filled into a
/// hemisphere, square to the axis or not. `offsets` are the two faces' offsets by `r`, one not a
/// surface. Where the meeting is a stretch of a loop, the dome over that stretch (`dome`). Refused
/// where both close, where one closes onto a point (the ball is that face's own sphere), where the
/// ball would roll along the curve it closes onto, and where the ball is larger than a face holds
/// (`holds_ball`).
fn standing(b: &Brep,m: &Meeting,offsets: [Offset;2],r: f64,tol: f64,wedge: &[(V,V)],beside: bool)
    -> Result<Rolled,KernelError> {
    let Meeting {uses,sides_faces,chain,stops,concave,sides,surfaces,names,..} = m;
    // the face whose offset closes onto a curve, and the other's offset
    let (k,closed,other) = match offsets {
        [Offset::Curve(c),Offset::Surface(s)] => (0,c,s),
        [Offset::Surface(s),Offset::Curve(c)] => (1,c,s),
        [Offset::Point(_),_] | [_,Offset::Point(_)] => {
            return Err(KernelError::failed(format!("the ball between {names} is the sphere one of them lies on")))
        }
        _ => return Err(KernelError::failed(format!("the ball between {names} is as wide as both: no one point stands its radius from each"))),
    };
    let o = 1-k;
    // the centre: where the curve meets the other offset, the meeting nearest the ball in the corner
    let guess = m.centre_guess(r);
    let centre = nearest_crossing(&closed,&other,tol,b.bounds(),4.*r,guess)?.ok_or_else(|| {
        KernelError::failed(format!("the ball between {names} rolls along what `{}` closes onto, filling it",b.faces()[sides_faces[k][0]].name))
    })?.ok_or_else(|| KernelError::failed(format!("the ball between {names} rolls nowhere")))?;
    // it touches the first face round the circle square to the curve through its centre, from the
    // meridian through the loop's first vertex, and the other at the foot of its normal
    let axis = unit(closed.tangent(closed.inverse(centre)));
    let w = sub(b.vertices()[b.edges()[chain[0]].v[0].index()].p,centre);
    let x = unit(sub(w,scale(axis,dot(w,axis))));
    let foot = unit(scale(surfaces[o].gradient(centre),-sides[o]));
    let touch = add(centre,scale(foot,r));
    let up = if dot(foot,axis) >= 0. { axis } else { scale(axis,-1.) };
    let ring = Frame::new(centre,up,x);
    let round = |u: f64| ring.dir([(TAU*u).dcos(),(TAU*u).dsin(),0.]);
    if (0..16).any(|i| surfaces[k].implicit(add(centre,scale(round(i as f64/16.),r))).abs() > 1e3*tol) {
        return Err(KernelError::failed(format!("the ball between {names} touches `{}` round no circle",b.faces()[sides_faces[k][0]].name)));
    }
    if !stops.is_empty() { return dome(b,m,k,centre,ring,foot,r,tol,wedge,beside) }
    if beside {
        return Err(KernelError::failed(format!("the ball between {names} stands still round a whole loop: nothing of it is beside a run")))
    }
    let frame_at = |u: f64| -> (V,[V;2]) {
        let mut e = [foot;2];
        e[k] = round(u.clamp(0.,1.));
        (centre,e)
    };
    let reach = corner_reach(&frame_at,r,names)?;
    holds_ball(b,uses,sides_faces,chain,&[],&frame_at,surfaces,*sides,r,reach,tol,names,wedge)?;
    let mut out = Brep::editor();
    let (_,edge_of) = copy_run(b,chain,&mut out);
    let out = hemisphere(out,&edge_of,m,k,ring,r,tol)?;
    // the spine and the other's contact a point held still, the first's contact the circle
    let mut contacts = [circle_spline(&ring,r)?,still(touch)?];
    if k == 1 { contacts.swap(0,1); }
    Ok(Rolled {piece:out,chain:chain.to_vec(),spine:still(centre)?,contacts,concave:*concave,r,reach,trims:Vec::new()})
}

/// A standing ball's piece round a whole loop (`standing`): the loop `edge_of` (edges of `out`, on
/// face `k`'s surface where its ring, about `ring`'s origin square to its `z` — the way to the
/// ball's touch on the other face — starts at `ring.x`), the circle, and the hemisphere over the
/// circle, and on each face the strip between the loop and its contact.
fn hemisphere(mut out: Editor,edge_of: &[usize],m: &Meeting,k: usize,ring: Frame,r: f64,tol: f64) -> Result<Brep,KernelError> {
    let Meeting {faces,concave,surfaces,..} = m;
    let o = 1-k;
    let (centre,up,x) = (ring.o,ring.z,ring.x);
    // the piece: the loop, the circle, and the hemisphere over the circle — up its seam, round its
    // pole, back down — its loop counter-clockwise in its parameters (u round, v up from the circle)
    let start = out.vertex(ring.at([r,0.,0.]));
    let pole = out.vertex(add(centre,scale(up,r)));
    let circle = out.edge(EdgeCurve::Curve(Curve::Circle(ring,r)),[0.,TAU],[start,start]);
    let quarter = 0.25*TAU;
    let seam = out.edge(EdgeCurve::Curve(Curve::Circle(Frame::new(centre,cross(x,up),x),r)),[0.,quarter],[start,pole]);
    let tip = out.edge(EdgeCurve::Degenerate,[0.,TAU],[pole,pole]);
    let line = |a: Uv,z: Uv| Pcurve::Line {a,b:z};
    let sphere = Surface::Sphere(ring,r);
    let mut l = vec![Coedge {edge:circle,reversed:false,pcurve:line([0.,0.],[TAU,0.])},
        Coedge {edge:seam,reversed:false,pcurve:line([TAU,0.],[TAU,quarter])},
        Coedge {edge:tip,reversed:true,pcurve:line([0.,quarter],[TAU,quarter])},
        Coedge {edge:seam,reversed:true,pcurve:line([0.,0.],[0.,quarter])}];
    // the piece lies outside the ball, so its face looks toward the centre
    let ccw = out.as_brep().loop_area(&Face {surface:sphere.clone(),reversed:true,loops:vec![],name:Default::default()},&l) > 0.;
    if ccw { l = reverse_loop(l); }
    out.face(Face {surface:sphere,reversed:true,loops:vec![l],name:"round".into()});
    for side in [k,o] {
        let contact: &[usize] = if side == k { &[circle.index()] } else { &[] };
        strip(&mut out,contact,edge_of,&surfaces[side],faces[side].reversed != *concave,["a","b"][side])?;
    }
    out.measure_tolerances();
    out.finish_checked(10.*tol)
}

/// **A standing ball's dome over a stretch of its loop** (#962): where the meeting of the two faces
/// ends at two vertices, the ball standing at `centre` (its ring about the curve face `k` closes
/// onto, `foot` the way to its point on the other) rounds that stretch, and on each side the run
/// along the face going on tangent from face `k` (a frame's floor beyond its filled edge) rolls up
/// to it. Every section of a still ball is a plane through its centre holding the foot, its arc
/// from the circle it touches face `k` round to that point; the run going on takes on from the one
/// holding the ball's touch on the seam between face `k` and the face going on — its last section,
/// where its own ball, rolling between the other face and that one, stops against face `k` — so
/// the ball rounds from that section to the other end's. The piece is the sphere's patch between
/// the circle's arc from one such section to the other and the two arcs to the foot, the strip of
/// face `k` between the stretch and the arc, the other face's between the stretch and the foot, a
/// cap in each section, and, where the vertex stands within that section — the run going on stops
/// short of its crease's end, a round boss standing off a frame's filled edge's axis — the strip
/// of the face going on between its edge with the other face, the seam and the cap. Each strip
/// exact, nothing fitted. Each region is its set: the stretch's own is the piece short of the
/// plane square to its edge at each such vertex, and the part past it is the run going on's
/// (`beside`). Refused, saying which: an end on a face cutting across the
/// stretch (the dome is not carried past and cut off yet), a vertex the run going on reaches past
/// the ball's section (its ball rolls on over face `k`, which is not built yet), and a ball larger
/// than a face holds.
#[allow(clippy::too_many_arguments)]
fn dome(b: &Brep,m: &Meeting,k: usize,centre: V,ring: Frame,foot: V,r: f64,tol: f64,wedge: &[(V,V)],
    beside: bool) -> Result<Rolled,KernelError> {
    let Meeting {uses,by,sides_faces,chain,stops,p,concave,sides,surfaces,names,..} = m;
    let axis = ring.z;
    let touch = add(centre,scale(foot,r));
    let turn_of = |d: V| { let l = ring.dir_local(d); l[1].datan2(l[0]) };
    let way = |a: f64| ring.dir([a.dcos(),a.dsin(),0.]);
    // each end: its vertex, the face going on tangent from face `k` there and their seam, the way
    // to the ball's touch on that seam, the plane of the section holding it (its normal into the
    // stretch), the crease's way into the stretch, and how far within that section the vertex
    // stands
    let mut ends: Vec<DomeEnd> = Vec::new();
    let mut cut: Vec<CutEnd> = Vec::new();
    let both = sides_faces.concat();
    for &v in stops {
        let pv = b.vertices()[v as usize].p;
        let e = &b.edges()[*chain.iter().find(|&&e| b.edges()[e].v.contains(&VertexId(v))).ok_or_else(|| KernelError::failed("a stretch's end on no edge"))?];
        let EdgeCurve::Curve(c) = &e.curve else { return Err(KernelError::failed(format!("{names} meet at a point"))) };
        let leaving = if e.v[0] == VertexId(v) { unit(c.tangent(e.t[0])) } else { scale(unit(c.tangent(e.t[1])),-1.) };
        // the faces there besides the stretch's two: each goes on tangent from one of them, or
        // every one cuts across it (`dome_cut`)
        let mk = [0,1].map(|j| scale(unit(surfaces[j].gradient(pv)),sides[j]));
        let at: Vec<usize> = others_at(b,by,&both,v);
        if let Some(&f) = at.iter().find(|&&f| !goes_on(b,f,pv,mk)) {
            if let Some(&g) = at.iter().find(|&&g| goes_on(b,g,pv,mk)) {
                return Err(KernelError::failed(format!("the ball between {names} stands still, and their meeting ends where `{}` cuts across \
                    it and `{}` goes on from it at once: no stretch of its dome is cut off there yet",b.faces()[f].name,
                    b.faces()[g].name)));
            }
            let cuts = at.iter().map(|&g| cut_by(b,g,pv,leaving,*concave,r,tol,names)).collect::<Result<Vec<Cut>,KernelError>>()?;
            cut.push(CutEnd {pv,stop:Stop {trim:Trim {vertex:v,o:pv,cuts},t:0.,faces:at}});
            continue;
        }
        let Some(&going) = at.iter().find(|&&f| tangent(mk[k],unit(b.faces()[f].surface.gradient(pv)))) else {
            return Err(KernelError::failed(format!("the ball between {names} stands still, and their meeting ends where no face goes on from \
                `{}`",b.faces()[sides_faces[k][0]].name)));
        };
        // the seam between face `k` and the face going on, and where the ball's circle touches it
        let seam = (0..b.edges().len()).find(|&x| b.edges()[x].v.contains(&VertexId(v)) && uses[x].iter().any(|u| u.0 == going)
            && uses[x].iter().any(|u| sides_faces[k].contains(&u.0)))
            .and_then(|x| match &b.edges()[x].curve { EdgeCurve::Curve(c) => Some(c.clone()),_ => None })
            .ok_or_else(|| KernelError::failed(format!("the ball between {names} stands still beside no seam of `{}`",b.faces()[going].name)))?;
        let flat = |d: V| unit(sub(d,scale(axis,dot(d,axis))));
        let mut ek = flat(sub(pv,centre));
        for _ in 0..32 {
            let q = add(centre,scale(ek,r));
            ek = flat(sub(seam.point(seam.inverse(q)),centre));
        }
        let a = add(centre,scale(ek,r));
        if distance(seam.point(seam.inverse(a)),a) > on_bar(tol) {
            return Err(KernelError::failed(format!("the ball between {names} stands still, and touches `{}` nowhere on its seam with `{}`",
                b.faces()[sides_faces[k][0]].name,b.faces()[going].name)));
        }
        let n = cross(ek,foot);
        if norm(n) <= 1e-9 { return Err(KernelError::failed(format!("the ball between {names} wedges flat at an end of their meeting"))) }
        let n = unit(n);
        let keep = if dot(n,sub(*p,centre)) < 0. { scale(n,-1.) } else { n };
        let within = dot(sub(pv,centre),keep);
        let square = unit(cross(unit(b.faces()[going].surface.gradient(pv)),unit(surfaces[1-k].gradient(pv))));
        let square = if dot(square,leaving) < 0. { scale(square,-1.) } else { square };
        ends.push(DomeEnd {v,pv,going,seam,e:ek,keep,square,within,stop:Stop {trim:Trim {vertex:v,o:pv,cuts:Vec::new()},t:0.,
            faces:at}});
    }
    if !cut.is_empty() { return dome_cut(b,m,k,centre,ring,foot,r,tol,wedge,beside,&ends,&cut) }
    let inside = |x: &DomeEnd| x.within > on_bar(tol);
    // the turn about the curve from one end's section to the other's through the edge's middle
    // (the ends put in the order it turns)
    let [a0,a1,am] = [turn_of(ends[0].e),turn_of(ends[1].e),turn_of(sub(*p,centre))];
    let (from,span) = {
        let (s1,sm) = ((a1-a0).rem_euclid(TAU),(am-a0).rem_euclid(TAU));
        if sm < s1 { (a0,s1) } else { ends.swap(0,1); (a1,TAU-s1) }
    };
    if !(span > MIN_TURN && span < TAU-MIN_TURN) {
        return Err(KernelError::failed(format!("the ball between {names} stands still, and their meeting turns too little or too much \
            about it to round")));
    }
    let frame_at = |u: f64| -> (V,[V;2]) {
        let mut e = [foot;2];
        e[k] = way(from+span*u.clamp(0.,1.));
        (centre,e)
    };
    let reach = corner_reach(&frame_at,r,names)?;
    let stops_of: Vec<Stop> = ends.iter().map(|x| Stop {t:0.,..x.stop.clone()}).collect();
    holds_ball(b,uses,sides_faces,chain,&stops_of,&frame_at,surfaces,*sides,r,reach,tol,names,wedge)?;
    // a vertex past its section: the run going on's ball rolled on to the standing ball over face `k`
    let short = |x: &DomeEnd| x.within < -on_bar(tol);
    // a vertex past its section: the run going on's ball rolled on to the standing ball over face
    // `k`; a vertex within it: the piece in two, the stretch's and the run going on's
    match (ends.iter().filter(|x| short(x)).count(),ends.iter().filter(|x| inside(x)).count()) {
        (0,0) if beside => return Err(KernelError::failed(format!("the ball between {names} stands in the sections through both ends of \
            their meeting: nothing of it is beside a run going on"))),
        (0,0) => {}
        (0,1) => {
            let j = (0..2).find(|&j| inside(&ends[j])).expect("one");
            let mut built = dome_split(b,m,k,centre,ring,foot,r,tol,[from,from+span],&ends,j,beside)?;
            built.reach = reach;
            return Ok(built)
        }
        (0,_) => return Err(KernelError::failed(format!("the ball between {names} stands still, and the runs going on from both ends of \
            their meeting stop short of them: not built yet"))),
        (1,0) if beside => return Err(KernelError::failed(format!("the ball between {names} stands still past where the run going on \
            ends: nothing of it is beside that run"))),
        (1,0) => {
            let j = (0..2).find(|&j| short(&ends[j])).expect("one");
            let mut built = dome_short(b,m,k,centre,ring,foot,r,tol,[from,from+span],&ends,j)?;
            built.reach = reach;
            return Ok(built)
        }
        _ => return Err(KernelError::failed(format!("the ball between {names} stands still, and the runs going on from both ends of their \
            meeting end apart from its sections: not built yet"))),
    }
    // the piece: the patch of the sphere, the strips, the caps
    let mut out = Brep::editor();
    let (copied,run) = copy_run(b,chain,&mut out);
    let corners = [0,1].map(|j| (ends[j].pv,copied[&ends[j].v]));
    let piece = dome_piece(out,&run,corners,[ends[0].keep,ends[1].keep],m,k,ring,foot,r,tol,[from,from+span])?;
    let mut contacts = [arc_spline(&ring,r,from,span)?,still(touch)?];
    if k == 1 { contacts.swap(0,1); }
    Ok(Rolled {piece,chain:chain.to_vec(),spine:still(centre)?,contacts,concave:*concave,r,reach,
        trims:ends.into_iter().map(|x| x.stop.trim).collect()})
}

/// `dome`'s piece between the turns `turn` of its ring (in order): the sphere's patch between the
/// circle's arc and the two arcs to the foot, the strip of face `k` between the stretch and the
/// arc, the other face's between the stretch and the foot, and a cap in each end's section. Each
/// end's corner — where the faces' surfaces meet in its section — is a point and a vertex of
/// `out`, `keeps` each section's normal into the stretch, and `run` the edges of `out` from one
/// corner to the other along the faces' meeting. Each strip exact, nothing fitted.
#[allow(clippy::too_many_arguments)]
fn dome_piece(mut out: Editor,run: &[usize],corners: [(V,VertexId);2],keeps: [V;2],m: &Meeting,k: usize,ring: Frame,foot: V,
    r: f64,tol: f64,turn: [f64;2]) -> Result<Brep,KernelError> {
    let Meeting {faces,concave,surfaces,..} = m;
    let o = 1-k;
    let centre = ring.o;
    let touch = add(centre,scale(foot,r));
    let way = |a: f64| ring.dir([a.dcos(),a.dsin(),0.]);
    let (from,span) = (turn[0],turn[1]-turn[0]);
    let es = [way(from),way(from+span)];
    let fv = out.vertex(touch);
    let av = es.map(|e| out.vertex(add(centre,scale(e,r))));
    let contact = out.edge(EdgeCurve::Curve(Curve::Circle(ring,r)),[from,from+span],av).index();
    let mut worst: f64 = 0.;
    // what each end gives the strips: face `k`'s edge to the circle, the other face's to the foot,
    // and the arc on the sphere
    let mut on_k = Vec::new();
    let mut on_o: Vec<Vec<usize>> = Vec::new();
    let mut arcs = Vec::new();
    for j in 0..2 {
        let e = es[j];
        let z = unit(cross(e,foot));
        let arc = out.edge(EdgeCurve::Curve(Curve::Circle(Frame::new(centre,z,e),r)),
            [0.,dot(e,foot).clamp(-1.,1.).dacos()],[av[j],fv]).index();
        arcs.push(arc);
        let plane = Surface::Plane(Frame::about(centre,keeps[j]));
        let mut leg = |out: &mut Editor,s: &Surface,from: (V,VertexId),to: (V,VertexId)| -> Result<usize,KernelError> {
            let (curve,t,err) = across_plane(s,&plane,from.0,to.0,tol)?;
            worst = worst.max(err);
            let (t,vs) = if t[0] <= t[1] { (t,[from.1,to.1]) } else { ([t[1],t[0]],[to.1,from.1]) };
            let id = out.edge(EdgeCurve::Curve(curve),t,vs).index();
            Ok(id)
        };
        let a = (add(centre,scale(e,r)),av[j]);
        let f = (touch,fv);
        // the vertex in the section: the cap from it to the circle on face `k`, and to the foot
        let at = corners[j];
        let to_k = leg(&mut out,&surfaces[k],at,a)?;
        let to_o = leg(&mut out,&surfaces[o],at,f)?;
        face_out(&mut out,plane.clone(),scale(keeps[j],-1.),&[arc,to_k,to_o],["start","end"][j])?;
        on_k.push(to_k);
        on_o.push(vec![to_o]);
    }
    // the patch: framed about the plane of its middle section, its poles and seam away from it —
    // or, turned half round (both ends in one plane through the centre, `dome_cut`), its poles
    // off the ring's side and the side kept, which would hold one of them on its edges
    let mid = way(from+0.5*span);
    let back = scale(unit(add(mid,foot)),-1.);
    let frame = if span < 0.5*TAU-MIN_TURN { Frame::new(centre,unit(cross(mid,foot)),back) } else {
        let z = unit(sub(ring.z,unit(add(keeps[0],keeps[1]))));
        Frame::new(centre,z,unit(sub(back,scale(z,dot(back,z)))))
    };
    let sphere = Surface::Sphere(frame,r);
    face_out(&mut out,sphere,scale(es[0],-1.),&[contact,arcs[1],arcs[0]],"round")?;
    // each strip: the stretch, then what each end gives it (on face `k` the contact between)
    for side in [k,o] {
        let reversed = faces[side].reversed != *concave;
        let mut es = run.to_vec();
        if side == k { es.extend([on_k[0],contact,on_k[1]]); } else { es.extend(on_o.iter().flatten()); }
        let l = closed_loop(out.as_brep(),&es,&surfaces[side])?;
        out.face(Face {surface:surfaces[side].clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
            name:["a","b"][side].into()});
    }
    out.measure_tolerances();
    out.finish_checked(10.*tol.max(worst))
}

/// **How near a section, a seam, a meeting or a face a round's point stands to be on it** (mm): a
/// thousand of the kernel's tolerance for the solid, a millionth of its size — one bar for every such
/// reading.  A part of the solid, never of where it stands: scaled by the point's distance from the
/// origin, a vertex a tenth of a millimetre past its ball's section was on it ten metres off.  Not
/// derived from the kernel's tolerance rules (`tolerant::ON_CURVE`, `on_meeting`) yet: rounds.md,
/// "Not yet".
pub(in crate::fillet) fn on_bar(tol: f64) -> f64 { 1e3*tol }

/// An end of a standing ball's stretch where every face there besides its two cuts across it
/// (`dome_cut`): its vertex, and what cuts the dome off there.
struct CutEnd { pv: V,stop: Stop }

/// **A standing ball's dome carried past an end and cut off by the face that crosses it** (#994):
/// where the meeting of the two faces ends at a vertex where a face cuts across it (a lid's chord,
/// a hub's side across an arm's rounded end), the set the round says is carried on past that end
/// and kept on its side of the face (`std.rounds`' `crease.ends`), read against the faces'
/// meeting only where its nearest point of that meeting is on the crease — so carried as far as
/// halfway to where the meeting comes back within the faces it ends on (rounds.md). A ball
/// standing still turns its section about its centre, and every section holds the centre and the
/// foot, so no section is ever cut off whole by a face the centre stands within: the dome goes on
/// round until the meeting comes back. Built where it comes back at the crease's other end:
///
/// - each end cut across: round the whole loop, the meeting of the two surfaces (closed in closed
///   form), its piece the whole loop's (`hemisphere`) cut off by every face at both ends;
/// - the other end where a face goes on tangent from face `k`, its vertex in its section (a run
///   going on glued there): from that section half round, to where its plane crosses the meeting
///   again — the dome's piece between two sections in one plane, which is the whole loop's on that
///   plane's side (`dome_piece`), the stretch run on along the meeting to that crossing — cut off
///   by the faces at the cut end.
///
/// Refused, saying which: where the meeting comes back within the faces it ends on elsewhere (the
/// halfway there no section of the still ball), where the run going on stops short of the
/// standing ball's section or passes it, where the stretch turns half round or more from it, and
/// where the two surfaces meet in no closed curve in closed form.
#[allow(clippy::too_many_arguments)]
fn dome_cut(b: &Brep,m: &Meeting,k: usize,centre: V,ring: Frame,foot: V,r: f64,tol: f64,wedge: &[(V,V)],beside: bool,
    tangent: &[DomeEnd],cut: &[CutEnd]) -> Result<Rolled,KernelError> {
    let Meeting {uses,sides_faces,chain,p,theta,concave,sides,surfaces,names,..} = m;
    let o = 1-k;
    let touch = add(centre,scale(foot,r));
    let near = on_bar(tol);
    let crossing = &b.faces()[cut[0].stop.faces[0]].name;
    let refused = |why: &str| KernelError::failed(format!("the ball between {names} stands still, and their meeting ends where `{crossing}` cuts \
        across it: {why}"));
    if beside { return Err(refused("nothing of it is beside a run going on")) }
    if let Some(x) = tangent.iter().find(|x| x.within.abs() > near) {
        return Err(refused(&format!("the run going on along `{}` at its other end ends apart from its section there: not \
            built yet",b.faces()[x.going].name)));
    }
    let turn_of = |d: V| { let l = ring.dir_local(d); l[1].datan2(l[0]) };
    let way = |a: f64| ring.dir([a.dcos(),a.dsin(),0.]);
    // the turn of the section through `q`: the plane through the centre holding the foot and `q`,
    // `cos a (x × foot) + sin a (y × foot)` square to `q`'s way from the centre, the side `q` is on
    let section_turn = |q: V| {
        let d = sub(q,centre);
        let a = (-dot(d,cross(ring.x,foot))).datan2(dot(d,cross(ring.y,foot)));
        let off = |x: f64| around(x-turn_of(d),-0.5*TAU,TAU).abs();
        if off(a) <= off(a+0.5*TAU) { a } else { a+0.5*TAU }
    };
    // each end: its turn, what cuts it off, the faces there, and (where a face goes on) its end
    struct End<'e> { turn: f64,pv: V,stop: Stop,going: Option<&'e DomeEnd> }
    let mut ends: Vec<End> = Vec::new();
    for x in tangent {
        let trim = Trim {vertex:x.v,o:centre,cuts:vec![Cut::Plane {o:centre,keep:x.keep}]};
        ends.push(End {turn:turn_of(x.e),pv:x.pv,stop:Stop {trim,..x.stop.clone()},going:Some(x)});
    }
    for x in cut { ends.push(End {turn:section_turn(x.pv),pv:x.pv,stop:x.stop.clone(),going:None}); }
    let (a0,a1,am) = (ends[0].turn,ends[1].turn,section_turn(*p));
    let (from,span) = {
        let (s1,sm) = ((a1-a0).rem_euclid(TAU),(am-a0).rem_euclid(TAU));
        if sm < s1 { (a0,s1) } else { ends.swap(0,1); (a1,TAU-s1) }
    };
    if !(span > MIN_TURN && span < TAU-MIN_TURN) {
        return Err(refused("their meeting turns too little or too much about the ball to round"));
    }
    let frame_at = |u: f64| -> (V,[V;2]) {
        let mut e = [foot;2];
        e[k] = way(from+span*u.clamp(0.,1.));
        (centre,e)
    };
    let reach = corner_reach(&frame_at,r,names)?;
    let stops: Vec<Stop> = ends.iter().map(|x| x.stop.clone()).collect();
    holds_ball(b,uses,sides_faces,chain,&stops,&frame_at,surfaces,*sides,r,reach,tol,names,wedge)?;
    // the two surfaces' meeting, a closed curve through the crease
    let off = |c: &Curve| distance(c.point(c.inverse(*p)),*p);
    let met = match super::ssi::intersect(&surfaces[k],&surfaces[o],tol) {
        super::ssi::Ssi::Curves(cs) => cs.into_iter().filter(|c| c.period().is_some()).min_by(|x,y| off(x).total_cmp(&off(y))),
        _ => None,
    }.filter(|c| off(c) <= near)
        .ok_or_else(|| refused("their surfaces meet in no closed curve in closed form: no stretch of its dome is carried \
            past it yet"))?;
    let period = met.period().expect("closed");
    // the gap: the meeting from the crease's end round to its start
    let t0 = met.inverse(ends[0].pv);
    let (d1,dp) = ((met.inverse(ends[1].pv)-t0).rem_euclid(period),(met.inverse(*p)-t0).rem_euclid(period));
    let (g0,gap) = if dp < d1 { (t0+d1,period-d1) } else { (t0,d1) };
    // nothing of the gap comes back within every face the crease ends on: a cut end's faces, a
    // tangent end's plane square to the crease (the run's own end, `std.rounds`' `crease.ends`) —
    // read exactly: the gap split where the meeting meets each of those surfaces
    // (`query::curve_surface`), each one's side the same between, and read at one point of each
    // piece; a distance along a curve changes sign only where it meets the surface, so no sample
    // of the meeting decides it (`reaches`), and a reading not proved is read as coming back
    // (#814).  Within by more than a point of the meeting stands off it and is still a point of it
    // (`tolerant::on_meeting` at the faces' turn): at the gap's ends the meeting leaves a vertex
    // its own end's surface passes through
    let past = super::tolerant::on_meeting(tol,theta.dsin());
    let within = |q: V| ends.iter().all(|x| match x.going {
        Some(t) => dot(sub(q,t.pv),t.square) > past,
        None => x.stop.trim.cuts.iter().all(|c| c.kept(q) > past),
    });
    let bounds: Vec<Surface> = ends.iter().flat_map(|x| match x.going {
        Some(t) => vec![Surface::Plane(Frame::about(t.pv,t.square))],
        None => x.stop.trim.cuts.iter().map(Cut::surface).collect(),
    }).collect();
    let over = [g0,g0+gap];
    let mut at = vec![over[0],over[1]];
    let mut unproved = false;
    for s in &bounds {
        match super::query::curve_surface(&met,over,s,tol) {
            super::query::Meets::At(roots) => at.extend(roots.into_iter().map(|(t,_)| t)),
            // (lying on it: on its surface all along, within it nowhere)
            super::query::Meets::Along => {}
            super::query::Meets::Refused(_) => unproved = true,
        }
    }
    at.sort_by(f64::total_cmp);
    if unproved || at.windows(2).any(|w| w[1] > w[0] && within(met.point(0.5*(w[0]+w[1])))) {
        return Err(refused("their meeting comes back within the faces it ends on past it, and halfway there is no section \
            of a ball standing still: not built yet"));
    }
    let cuts: Vec<Trim> = ends.iter().filter(|x| x.going.is_none()).map(|x| x.stop.trim.clone()).collect();
    let piece = match ends.iter().position(|x| x.going.is_some()) {
        None => {
            // round the whole loop, from the crease's middle
            let w = sub(*p,centre);
            let whole = Frame::new(centre,ring.z,unit(sub(w,scale(ring.z,dot(w,ring.z)))));
            let mut out = Brep::editor();
            let tp = met.inverse(*p);
            let v = out.vertex(*p);
            let e = out.edge(EdgeCurve::Curve(met.clone()),[tp,tp+period],[v,v]).index();
            hemisphere(out,&[e],m,k,whole,r,tol)?
        }
        Some(j) => {
            let i = 1-j;
            let t = ends[j].going.expect("tangent");
            if span >= 0.5*TAU-MIN_TURN {
                return Err(refused(&format!("its stretch turns half round or more from where `{}` goes on: not built yet",
                    b.faces()[t.going].name)));
            }
            // half round from the tangent end's section, to where its plane crosses the meeting again
            let far = if j == 0 { from+0.5*TAU } else { from+span-0.5*TAU };
            let meeting = super::geom::Traced::new(surfaces[k].clone(),surfaces[o].clone(),Vec::new(),false);
            let corner = crossing_plane(&meeting,centre,t.keep,add(centre,scale(way(far),r)));
            if dot(sub(corner,centre),t.keep).abs() > near || distance(corner,t.pv) <= near {
                return Err(refused(&format!("the plane of its section where `{}` goes on crosses their meeting nowhere \
                    else: not built yet",b.faces()[t.going].name)));
            }
            let mut out = Brep::editor();
            let (copied,mut run) = copy_run(b,chain,&mut out);
            let cv = out.vertex(corner);
            // the meeting on from the cut end's vertex to that corner, the way the gap runs
            let (tv,tc) = (met.inverse(ends[i].pv),met.inverse(corner));
            let starts = around(tv-g0,-0.5*period,period).abs() <= around(tv-(g0+gap),-0.5*period,period).abs();
            let vv = *copied.get(&ends[i].stop.trim.vertex).ok_or_else(|| KernelError::failed("a stretch's end off its run"))?;
            let ext = if starts { out.edge(EdgeCurve::Curve(met.clone()),[tv,tv+(tc-tv).rem_euclid(period)],[vv,cv]) }
                else { out.edge(EdgeCurve::Curve(met.clone()),[tv-(tv-tc).rem_euclid(period),tv],[cv,vv]) }.index();
            run.push(ext);
            let tangent_corner = (t.pv,copied[&t.v]);
            let (corners,turns) = if j == 0 { ([tangent_corner,(corner,cv)],[from,far]) }
                else { ([(corner,cv),tangent_corner],[far,from+span]) };
            dome_piece(out,&run,corners,[t.keep,t.keep],m,k,ring,foot,r,tol,turns)?
        }
    };
    let piece = trimmed(piece,&cuts)?;
    let mut contacts = [arc_spline(&ring,r,from,span)?,still(touch)?];
    if k == 1 { contacts.swap(0,1); }
    let trims = ends.into_iter().map(|x| match x.going { Some(t) => t.stop.trim.clone(),None => x.stop.trim }).collect();
    Ok(Rolled {piece,chain:chain.to_vec(),spine:still(centre)?,contacts,concave:*concave,r,reach,trims})
}

/// An end of a standing ball's stretch (`dome`): its vertex, the face going on tangent from face
/// `k` there and their seam, the way to the ball's touch on that seam, the plane of the section
/// holding it (its normal into the stretch), the normal of the plane square to the crease at the vertex (the plane both faces' normals there lie in, as the run
/// going on's section there is: exact where the crease is traced), and how far within that section
/// the vertex stands.
struct DomeEnd { v: u32,pv: V,going: usize,seam: Curve,e: V,keep: V,square: V,within: f64,stop: Stop }

/// `dome`'s piece where end `j`'s vertex stands within its section (the run going on stops short
/// of its crease's end, a boss standing off a frame's filled edge's axis), the other's in its own:
/// the piece in two by the plane square to the stretch's edge at that vertex, each built whole —
/// the stretch's own part, or (`beside`) the run going on's, past that plane. That plane crosses
/// the circle's arc, the other end's arc to the foot and its leg on the other face; its section is
/// a face of each part: face `k`'s curve from the vertex, the sphere's circle, the other end's cap's
/// line and the other face's curve back to the vertex. The run going on's part holds the foot, its
/// end's cap, and the face going on's strip between the two faces' edges with it and the seam.
/// Turns `turn` are the circle's at the two ends, in order. Refused where the plane crosses the
/// piece otherwise.
#[allow(clippy::too_many_arguments)]
fn dome_split(b: &Brep,m: &Meeting,k: usize,centre: V,ring: Frame,foot: V,r: f64,tol: f64,turn: [f64;2],
    ends: &[DomeEnd],j: usize,beside: bool) -> Result<Rolled,KernelError> {
    let Meeting {uses,sides_faces,chain,concave,surfaces,names,..} = m;
    let (o,i) = (1-k,1-j);
    let touch = add(centre,scale(foot,r));
    let way = |a: f64| ring.dir([a.dcos(),a.dsin(),0.]);
    let (cut,other) = (&ends[j],&ends[i]);
    // the plane square to the stretch's edge at the vertex, its normal into the stretch
    let (pv,qn) = (cut.pv,cut.square);
    let side = |x: V| dot(sub(x,pv),qn);
    let refused = || KernelError::failed(format!("the ball between {names} stands still, and the section through the end of the run along `{}` \
        crosses its piece otherwise than across its circle, its arcs to the foot and the other face: not built yet",
        b.faces()[cut.going].name));
    if side(touch) >= -on_bar(tol) { return Err(refused()) }
    // a root of `f` between `lo` and `hi`, bisected
    let bisect = |f: &dyn Fn(f64) -> f64,lo: f64,hi: f64| -> Option<f64> {
        let (mut lo,mut hi) = (lo,hi);
        let low = f(lo) < 0.;
        if low == (f(hi) < 0.) { return None }
        for _ in 0..200 { let mid = 0.5*(lo+hi); if (f(mid) < 0.) == low { lo = mid } else { hi = mid } }
        Some(0.5*(lo+hi))
    };
    // where the plane crosses the circle's arc, the other end's arc to the foot, and its leg on
    // the other face
    let at = |a: f64| add(centre,scale(way(a),r));
    let tq = bisect(&|a| side(at(a)),turn[0],turn[1]).ok_or_else(refused)?;
    let q = at(tq);
    let eo = way(turn[i]);
    let arc_o = Frame::new(centre,unit(cross(eo,foot)),eo);
    let wo = dot(eo,foot).clamp(-1.,1.).dacos();
    let on_arc = |a: f64| arc_o.at([r*a.dcos(),r*a.dsin(),0.]);
    let ts = bisect(&|a| side(on_arc(a)),0.,wo).ok_or_else(refused)?;
    let s = on_arc(ts);
    let cap_o = Surface::Plane(Frame::about(centre,other.keep));
    let (leg_o,lt,leg_err) = across_plane(&surfaces[o],&cap_o,other.pv,touch,tol)?;
    // (its parameter at the vertex and at the foot)
    let (l_v,l_f) = if distance(leg_o.point(lt[0]),other.pv) <= distance(leg_o.point(lt[1]),other.pv) { (lt[0],lt[1]) }
        else { (lt[1],lt[0]) };
    let tt = bisect(&|t| side(leg_o.point(t)),l_v,l_f).ok_or_else(refused)?;
    let tp = leg_o.point(tt);
    let section = Surface::Plane(Frame::about(pv,qn));
    let sphere = Surface::Sphere(Frame::new(centre,unit(cross(way(0.5*(turn[0]+turn[1])),foot)),
        scale(unit(add(way(0.5*(turn[0]+turn[1])),foot)),-1.)),r);
    let mut out = Brep::editor();
    let mut worst = leg_err;
    // an edge over a curve between two of `out`'s vertices, its parameters given at each
    let edge = |out: &mut Editor,c: Curve,ta: f64,tz: f64,va: VertexId,vz: VertexId| -> usize {
        if ta <= tz { out.edge(EdgeCurve::Curve(c),[ta,tz],[va,vz]).index() }
        else { out.edge(EdgeCurve::Curve(c),[tz,ta],[vz,va]).index() }
    };
    // a plane's or surface's meeting with another between two vertices
    let mut met = |out: &mut Editor,a: &Surface,p: &Surface,from: (V,VertexId),to: (V,VertexId)| -> Result<usize,KernelError> {
        let (c,t,err) = across_plane(a,p,from.0,to.0,tol)?;
        worst = worst.max(err);
        let (ta,tz) = if distance(c.point(t[0]),from.0) <= distance(c.point(t[1]),from.0) { (t[0],t[1]) } else { (t[1],t[0]) };
        let id = edge(out,c,ta,tz,from.1,to.1);
        Ok(id)
    };
    // a face of `out` on `s` bounded by `es`, its outward side at the first edge's first vertex
    let bounded = |out: &mut Editor,s: Surface,outward: &dyn Fn(V) -> V,es: &[usize],name: &str| -> Result<(),KernelError> {
        let p = out.vertices()[out.edges()[es[0]].v[0].index()].p;
        face_out(out,s,outward(p),es,name)
    };
    let strip = |out: &mut Editor,side: usize,s: &Surface,es: &[usize]| -> Result<(),KernelError> {
        let reversed = b.faces()[side].reversed != *concave;
        let l = closed_loop(out.as_brep(),es,s)?;
        out.face(Face {surface:s.clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
            name:["a","b"][if side == sides_faces[o][0] { o } else { k }].into()});
        Ok(())
    };
    let into_ball = |p: V| sub(centre,p);
    let circle = Curve::Circle(ring,r);
    let arc_curve = Curve::Circle(arc_o,r);
    // the section's four edges, shared by both parts' constructions
    let (qv,sv,tv) = (out.vertex(q),out.vertex(s),out.vertex(tp));
    let mut piece = match beside {
        false => {
            let (copied,run) = copy_run(b,chain,&mut out);
            let (vf,vw) = (copied[&cut.v],copied[&other.v]);
            let a_o = add(centre,scale(eo,r));
            let av = out.vertex(a_o);
            let contact = edge(&mut out,circle,tq,turn[i],qv,av);
            let arc = edge(&mut out,arc_curve,0.,ts,av,sv);
            let small = met(&mut out,&sphere,&section,(s,sv),(q,qv))?;
            let leg_k = met(&mut out,&surfaces[k],&cap_o,(other.pv,vw),(a_o,av))?;
            let leg = edge(&mut out,leg_o.clone(),l_v,tt,vw,tv);
            let line = met(&mut out,&cap_o,&section,(s,sv),(tp,tv))?;
            let on_o = met(&mut out,&surfaces[o],&section,(tp,tv),(pv,vf))?;
            let on_k = met(&mut out,&surfaces[k],&section,(q,qv),(pv,vf))?;
            bounded(&mut out,sphere.clone(),&into_ball,&[contact,arc,small],"round")?;
            bounded(&mut out,cap_o.clone(),&|_| scale(other.keep,-1.),&[leg_k,arc,line,leg],["start","end"][i])?;
            bounded(&mut out,section.clone(),&|_| scale(qn,-1.),&[on_k,small,line,on_o],["start","end"][j])?;
            let mut es = run.clone();
            es.extend([leg_k,contact,on_k]);
            strip(&mut out,sides_faces[k][0],&surfaces[k],&es)?;
            let mut es = run.clone();
            es.extend([leg,on_o]);
            strip(&mut out,sides_faces[o][0],&surfaces[o],&es)?;
            out
        }
        true => {
            let vf = out.vertex(pv);
            let fv = out.vertex(touch);
            let a_j = add(centre,scale(cut.e,r));
            let aj = out.vertex(a_j);
            let contact = edge(&mut out,circle,turn[j],tq,aj,qv);
            let small = met(&mut out,&sphere,&section,(q,qv),(s,sv))?;
            let arc = edge(&mut out,arc_curve,ts,wo,sv,fv);
            let arc_j = edge(&mut out,Curve::Circle(Frame::new(centre,unit(cross(cut.e,foot)),cut.e),r),0.,
                dot(cut.e,foot).clamp(-1.,1.).dacos(),aj,fv);
            let leg = edge(&mut out,leg_o.clone(),tt,l_f,tv,fv);
            let line = met(&mut out,&cap_o,&section,(tp,tv),(s,sv))?;
            let on_o = met(&mut out,&surfaces[o],&section,(pv,vf),(tp,tv))?;
            let on_k = met(&mut out,&surfaces[k],&section,(pv,vf),(q,qv))?;
            // the corner where the other face's edge with the face going on crosses the end's section
            let crease = (0..b.edges().len()).find(|&x| b.edges()[x].v.contains(&VertexId(cut.v))
                && uses[x].iter().any(|u| u.0 == cut.going) && uses[x].iter().any(|u| sides_faces[o].contains(&u.0)))
                .and_then(|x| match &b.edges()[x].curve { EdgeCurve::Curve(c) => Some(c.clone()),_ => None })
                .ok_or_else(|| KernelError::failed(format!("the ball between {names} stands beside no edge of `{}` with `{}`",
                    b.faces()[sides_faces[o][0]].name,b.faces()[cut.going].name)))?;
            let mut t = crease.inverse(pv);
            for _ in 0..64 {
                let (x,d) = (crease.point(t),crease.tangent(t));
                let along = dot(d,cut.keep);
                if along.abs() < 1e-300 { break }
                let step = dot(sub(x,centre),cut.keep)/along;
                t -= step;
                if step.abs() <= 1e-15*(1.+t.abs()) { break }
            }
            let corner = crease.point(t);
            if dot(sub(corner,centre),cut.keep).abs() > on_bar(tol) { return Err(refused()) }
            let cv = out.vertex(corner);
            let mut t_v = crease.inverse(pv);
            if let Some(period) = crease.period() { t_v = t+around(t_v-t,-0.5*period,period); }
            let along = edge(&mut out,crease.clone(),t,t_v,cv,vf);
            let s_v = cut.seam.inverse(pv);
            let mut s_a = cut.seam.inverse(a_j);
            if let Some(period) = cut.seam.period() { s_a = s_v+around(s_a-s_v,-0.5*period,period); }
            let on_seam = edge(&mut out,cut.seam.clone(),s_v,s_a,vf,aj);
            let cap_j = Surface::Plane(Frame::about(centre,cut.keep));
            let going = b.faces()[cut.going].surface.clone();
            let to_a = met(&mut out,&going,&cap_j,(corner,cv),(a_j,aj))?;
            let to_o = met(&mut out,&surfaces[o],&cap_j,(corner,cv),(touch,fv))?;
            bounded(&mut out,sphere.clone(),&into_ball,&[contact,small,arc,arc_j],"round")?;
            bounded(&mut out,cap_j,&|_| scale(cut.keep,-1.),&[arc_j,to_a,to_o],["start","end"][j])?;
            bounded(&mut out,cap_o.clone(),&|_| scale(other.keep,-1.),&[line,arc,leg],["start","end"][i])?;
            bounded(&mut out,section.clone(),&|_| qn,&[on_k,small,line,on_o],["start","end"][i])?;
            strip(&mut out,sides_faces[k][0],&surfaces[k],&[on_k,contact,on_seam])?;
            strip(&mut out,cut.going,&going,&[along,on_seam,to_a])?;
            strip(&mut out,sides_faces[o][0],&surfaces[o],&[along,on_o,leg,to_o])?;
            out
        }
    };
    piece.measure_tolerances();
    let piece = piece.finish_checked(10.*tol.max(worst))?;
    let span = turn[1]-turn[0];
    let mut contacts = [arc_spline(&ring,r,turn[0],span)?,still(touch)?];
    if k == 1 { contacts.swap(0,1); }
    Ok(Rolled {piece,chain:chain.to_vec(),spine:still(centre)?,contacts,concave:*concave,r,reach:0.,
        trims:ends.iter().map(|x| x.stop.trim.clone()).collect()})
}

/// `dome`'s piece where end `j`'s vertex stands past its section (the run going on reaches its
/// crease's end before its ball meets the standing ball, a boss standing off a frame's filled
/// edge's axis toward the wall), the other's in its own: from the section through that vertex the
/// run going on's ball — touching the face going on and the other face, its centre where their
/// offsets meet — rolls on over face `k` to the standing ball, so the stretch's region is that
/// canal (a torus about a boss's axis, a cylinder along a plane's) from that section to the
/// standing ball's, and the dome from there. One piece: the canal's patch and the sphere's, meeting
/// along the arc of the standing ball's section; the face going on's strip between the vertex,
/// the canal's contact with it and the seam; face `k`'s between the stretch, the seam and the
/// circle; the other face's between the stretch, the canal's contact with it and the foot; the cap
/// in the vertex's section and the other end's. Turns `turn` are the circle's at the two ends, in
/// order. Refused where the two faces' offsets meet in no circle or line there.
#[allow(clippy::too_many_arguments)]
fn dome_short(b: &Brep,m: &Meeting,k: usize,centre: V,ring: Frame,foot: V,r: f64,tol: f64,turn: [f64;2],
    ends: &[DomeEnd],j: usize) -> Result<Rolled,KernelError> {
    let Meeting {sides_faces,chain,concave,sides,surfaces,names,..} = m;
    let (o,i) = (1-k,1-j);
    let touch = add(centre,scale(foot,r));
    let way = |a: f64| ring.dir([a.dcos(),a.dsin(),0.]);
    let (cut,other) = (&ends[j],&ends[i]);
    let pv = cut.pv;
    let going = &b.faces()[cut.going];
    let refused = |why: &str| KernelError::failed(format!("the ball between {names} stands still past where the run along `{}` ends, and {why}: \
        not built yet",going.name));
    // the run going on's ball over the vertex, and the curve its centre runs along: where the
    // face going on's offset meets the other face's
    let s_going = (if going.reversed { -1. } else { 1. })*(if *concave { 1. } else { -1. });
    let m_g = scale(unit(going.surface.gradient(pv)),s_going);
    let m_o = scale(unit(surfaces[o].gradient(pv)),sides[o]);
    let over = across(pv,[m_g,m_o],r);
    let offsets = [going.surface.parallel(s_going*r,tol),surfaces[o].parallel(sides[o]*r,tol)];
    let [Some(Offset::Surface(og)),Some(Offset::Surface(oo))] = offsets else {
        return Err(refused("the faces either side of its run have no offset surfaces there"))
    };
    let path = match super::ssi::intersect(&og,&oo,tol) {
        super::ssi::Ssi::Curves(cs) => cs.into_iter().find(|c| distance(c.point(c.inverse(over)),over) <= on_bar(tol)),
        _ => None,
    }.ok_or_else(|| refused("its ball's centre runs along no circle or line"))?;
    let over = path.point(path.inverse(over));
    if distance(path.point(path.inverse(centre)),centre) > on_bar(tol) {
        return Err(refused("its ball never reaches the standing ball"));
    }
    // the canal, and the run's contacts with each face along it
    let toward = |s: &Surface,side: f64,c: V| scale(unit(s.gradient(c)),-side);
    let (canal,on_going,on_o) = match path {
        Curve::Circle(f,rho) => {
            let contact = |s: &Surface,side: f64| {
                let p = add(over,scale(toward(s,side,over),r));
                let h = dot(sub(p,f.o),f.z);
                let o = add(f.o,scale(f.z,h));
                Curve::Circle(Frame {o,..f},distance(p,o))
            };
            (Surface::Torus(f,rho,r),contact(&going.surface,s_going),contact(&surfaces[o],sides[o]))
        }
        Curve::Line {p: lp,d} => {
            let contact = |s: &Surface,side: f64| Curve::Line {p:add(lp,scale(toward(s,side,lp),r)),d};
            (Surface::Cylinder(Frame::new(lp,d,unit(cross(d,if d[0].abs() < 0.9 { [1.,0.,0.] } else { [0.,1.,0.] }))),r),
                contact(&going.surface,s_going),contact(&surfaces[o],sides[o]))
        }
        _ => return Err(refused("its ball's centre runs along no circle or line")),
    };
    let f_v = add(over,scale(toward(&going.surface,s_going,over),r));
    let b_v = add(over,scale(toward(&surfaces[o],sides[o],over),r));
    let a_j = add(centre,scale(cut.e,r));
    let a_i = add(centre,scale(way(turn[i]),r));
    let mut out = Brep::editor();
    let (copied,run) = copy_run(b,chain,&mut out);
    let (vf,vw) = (copied[&cut.v],copied[&other.v]);
    let [fv,bv,aj,ai,tv] = [f_v,b_v,a_j,a_i,touch].map(|p| out.vertex(p));
    let mut worst: f64 = 0.;
    // an edge over a curve from `a` to `z` (the short way round a closed one)
    let stretch = |out: &mut Editor,c: &Curve,a: (V,VertexId),z: (V,VertexId)| -> usize {
        let (t0,mut t1) = (c.inverse(a.0),c.inverse(z.0));
        if let Some(period) = c.period() { t1 = t0+around(t1-t0,-0.5*period,period); }
        if t0 <= t1 { out.edge(EdgeCurve::Curve(c.clone()),[t0,t1],[a.1,z.1]).index() }
        else { out.edge(EdgeCurve::Curve(c.clone()),[t1,t0],[z.1,a.1]).index() }
    };
    let mut met = |out: &mut Editor,s: &Surface,p: &Surface,from: (V,VertexId),to: (V,VertexId)| -> Result<usize,KernelError> {
        let (c,t,err) = across_plane(s,p,from.0,to.0,tol)?;
        worst = worst.max(err);
        let id = if t[0] <= t[1] { out.edge(EdgeCurve::Curve(c),t,[from.1,to.1]) } else { out.edge(EdgeCurve::Curve(c),[t[1],t[0]],[to.1,from.1]) }.index();
        Ok(id)
    };
    // the vertex's section: square to the stretch's edge there, holding the run's ball over it
    let section = Surface::Plane(Frame::about(pv,cut.square));
    let arc_frame = Frame::new(over,unit(cross(sub(f_v,over),sub(b_v,over))),unit(sub(f_v,over)));
    let sweep = dot(unit(sub(f_v,over)),unit(sub(b_v,over))).clamp(-1.,1.).dacos();
    let arc_v = out.edge(EdgeCurve::Curve(Curve::Circle(arc_frame,r)),[0.,sweep],[fv,bv]).index();
    let leg_g = met(&mut out,&going.surface,&section,(pv,vf),(f_v,fv))?;
    let leg_o = met(&mut out,&surfaces[o],&section,(pv,vf),(b_v,bv))?;
    // the canal's contacts, to the standing ball's section; the seam from the vertex to the circle
    let on_g = stretch(&mut out,&on_going,(f_v,fv),(a_j,aj));
    let on_b = stretch(&mut out,&on_o,(b_v,bv),(touch,tv));
    let on_seam = stretch(&mut out,&cut.seam,(pv,vf),(a_j,aj));
    // the standing ball's section's arc, the canal's and the sphere's shared edge; its circle; the
    // other end's arc and cap legs
    let arc_c = out.edge(EdgeCurve::Curve(Curve::Circle(Frame::new(centre,unit(cross(cut.e,foot)),cut.e),r)),
        [0.,dot(cut.e,foot).clamp(-1.,1.).dacos()],[aj,tv]).index();
    let (t0,t1) = if j == 0 { (turn[0],turn[1]) } else { (turn[1],turn[0]) };
    let contact = if t0 <= t1 { out.edge(EdgeCurve::Curve(Curve::Circle(ring,r)),[t0,t1],[aj,ai]) }
        else { out.edge(EdgeCurve::Curve(Curve::Circle(ring,r)),[t1,t0],[ai,aj]) }.index();
    let ei = way(turn[i]);
    let arc_i = out.edge(EdgeCurve::Curve(Curve::Circle(Frame::new(centre,unit(cross(ei,foot)),ei),r)),
        [0.,dot(ei,foot).clamp(-1.,1.).dacos()],[ai,tv]).index();
    let cap_i = Surface::Plane(Frame::about(centre,other.keep));
    let leg_k_i = met(&mut out,&surfaces[k],&cap_i,(other.pv,vw),(a_i,ai))?;
    let leg_o_i = met(&mut out,&surfaces[o],&cap_i,(other.pv,vw),(touch,tv))?;
    // the faces
    let bounded = |out: &mut Editor,s: Surface,outward: &dyn Fn(V) -> V,es: &[usize],name: &str| -> Result<(),KernelError> {
        let p = out.vertices()[out.edges()[es[0]].v[0].index()].p;
        face_out(out,s,outward(p),es,name)
    };
    let strip = |out: &mut Editor,face: usize,s: &Surface,es: &[usize],name: &str| -> Result<(),KernelError> {
        let reversed = b.faces()[face].reversed != *concave;
        let l = closed_loop(out.as_brep(),es,s)?;
        out.face(Face {surface:s.clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],name:name.into()});
        Ok(())
    };
    let mid = way(0.5*(turn[0]+turn[1]));
    let sphere = Surface::Sphere(Frame::new(centre,unit(cross(mid,foot)),scale(unit(add(mid,foot)),-1.)),r);
    bounded(&mut out,sphere,&|p| sub(centre,p),&[contact,arc_i,arc_c],"round")?;
    let to_path = |p: V| { let c = path.point(path.inverse(p)); sub(c,p) };
    bounded(&mut out,canal,&to_path,&[on_g,arc_c,on_b,arc_v],"round")?;
    bounded(&mut out,section,&|_| scale(cut.square,-1.),&[arc_v,leg_g,leg_o],["start","end"][j])?;
    bounded(&mut out,cap_i,&|_| scale(other.keep,-1.),&[arc_i,leg_k_i,leg_o_i],["start","end"][i])?;
    let names_of = |side: usize| ["a","b"][side];
    strip(&mut out,cut.going,&going.surface,&[leg_g,on_g,on_seam],names_of(k))?;
    let mut es = run.clone();
    es.extend([leg_k_i,contact,on_seam]);
    strip(&mut out,sides_faces[k][0],&surfaces[k],&es,names_of(k))?;
    let mut es = run.clone();
    es.extend([leg_o_i,on_b,leg_o]);
    strip(&mut out,sides_faces[o][0],&surfaces[o],&es,names_of(o))?;
    out.measure_tolerances();
    let piece = out.finish_checked(10.*tol.max(worst))?;
    let mut contacts = [arc_spline(&ring,r,turn[0],turn[1]-turn[0])?,still(touch)?];
    if k == 1 { contacts.swap(0,1); }
    Ok(Rolled {piece,chain:chain.to_vec(),spine:still(centre)?,contacts,concave:*concave,r,reach:0.,
        trims:ends.iter().map(|x| x.stop.trim.clone()).collect()})
}

/// The curve where `s` meets `plane` from `a` to `z` (both on each), and its parameters there: the
/// meeting in closed form where `ssi::intersect` gives one through both (a line, a circle or an
/// ellipse; the short way round a closed one), else fitted within `tol`, with its error.
fn across_plane(s: &Surface,plane: &Surface,a: V,z: V,tol: f64) -> Result<(Curve,[f64;2],f64),KernelError> {
    let bar = on_bar(tol);
    if let super::ssi::Ssi::Curves(cs) = super::ssi::intersect(s,plane,tol) {
        let on = |c: &Curve,q: V| distance(c.point(c.inverse(q)),q) <= bar;
        if let Some(c) = cs.into_iter().find(|c| on(c,a) && on(c,z)) {
            let (ta,tz) = (c.inverse(a),c.inverse(z));
            let tz = match c.period() {
                Some(pd) => { let d = (tz-ta).rem_euclid(pd); ta+if d > 0.5*pd { d-pd } else { d } }
                None => tz,
            };
            return Ok((c,[ta,tz],0.))
        }
    }
    let meeting = super::geom::Traced::new(s.clone(),plane.clone(),Vec::new(),false);
    let (c,err) = fitted(&meeting,a,z,&|t| crate::util::space::lerp(a,z,t),tol)?;
    Ok((c,[0.,1.],err))
}

/// The arc of the circle of radius `r` about `f`'s origin in its `x`–`y` plane from the turn `from`
/// through `span`, exactly: a rational quadratic B-spline, a piece per quarter turn or less.
fn arc_spline(f: &Frame,r: f64,from: f64,span: f64) -> Result<BSpline,KernelError> {
    let n = (span/(0.25*TAU)).ceil().max(1.) as usize;
    let step = span/n as f64;
    let at = |a: f64,far: f64| f.at([far*a.dcos(),far*a.dsin(),0.]);
    let mut poles = vec![at(from,r)];
    let mut weights = vec![1.];
    let mut knots = vec![0.;3];
    for i in 0..n {
        let a = from+step*i as f64;
        let half = (0.5*step).dcos();
        poles.extend([at(a+0.5*step,r/half),at(a+step,r)]);
        weights.extend([half,1.]);
        let t = (i+1) as f64/n as f64;
        knots.extend(if i+1 < n { vec![t,t] } else { vec![1.;3] });
    }
    BSpline::rational(2,knots,poles,weights)
}

/// `roll`'s round about the axis through `o` along the unit `z` that the faces' surfaces are both
/// turned about: its section in the meridian through a vertex of the loop (so each circle the turn
/// makes starts where the loop does), the ball's centre where the offsets meet there (`onto`), its
/// contacts on the faces — refused where they miss them, where the ball wedges flat, or where a face
/// cannot hold it.
#[allow(clippy::too_many_arguments)]
fn revolved(b: &Brep,m: &Meeting,onto: &super::geom::Traced,o: V,z: V,r: f64,tol: f64,wedge: &[(V,V)])
    -> Result<Rolled,KernelError> {
    let Meeting {uses,sides_faces,chain,concave,sides,surfaces,names,..} = m;
    let toward = |c: V| [0,1].map(|k| scale(unit(surfaces[k].gradient(c)),-sides[k]));
    // the meridian's plane: the axis, and the way out from it to the loop's vertex (its `y` square
    // to the plane)
    let at = b.vertices()[b.edges()[chain[0]].v[0].index()].p;
    if norm(cross(sub(at,o),z)) <= tol { return Err(KernelError::failed(format!("the loop between {names} stands on their axis"))) }
    let meridian = Frame::new(o,z,sub(at,o));
    let n = meridian.y;
    // the ball's centre in the corner at `at`, `r` from each face, and its contacts, all in the plane
    let c = onto.project(across(at,toward(at).map(|d| scale(d,-1.)),r));
    let c = sub(c,scale(n,dot(sub(c,o),n)));
    let e = toward(c).map(|d| unit(sub(d,scale(n,dot(d,n)))));
    // **held by an edge turned about the axis with the faces** (#1931), a flange's or a boss's rim
    // lower than the ball's touch all the way round: the ball in the section against it, turned
    let turned = |c: V,e: [V;2]| move |u: f64| -> (V,[V;2]) {
        let turn = super::geom::Rigid::turn(o,z,TAU*u.clamp(0.,1.));
        (turn.point(c),e.map(|d| turn.vector(d)))
    };
    let beside = overrun::seams_beside(b,uses,sides_faces,chain,&[],tol);
    let other = |k: usize,c: V| toward(c)[k];
    let against = |ls: &[&overrun::Lip]| overrun::against(b,ls,[&onto.a,&onto.b],(c,e),n,r,true,&other);
    let held = |l: &overrun::Lip,u: f64| against(&[l]).map(|(c,e)| turned(c,e)(u));
    let (over,lips) = if *concave { overrun::overruns(b,&beside,&turned(c,e),&held,r,tol,[false;2],[true;2],true) }
        else { (Vec::new(),Vec::new()) };
    let rim = |c: &Curve| matches!(c,Curve::Circle(f,_) if norm(cross(unit(f.z),z)) < 1e-12 && norm(cross(sub(f.o,o),z)) <= tol);
    let lip = overrun::throughout(b,&lips,&rim).filter(|_| over.is_empty());
    let held = lip.and_then(|ls| { let ball = against(&ls)?; Some((ls,ball)) });
    let mut sides_faces = sides_faces.clone();
    for l in held.iter().flat_map(|(ls,_)| ls) { sides_faces[l.k].push(l.into); }
    let (c,e) = held.as_ref().map_or((c,e),|h| h.1);
    let sides_faces = &sides_faces;
    if let Some((ls,_)) = &held { stands_clear(b,ls,sides_faces,&[],&turned(c,e),r,tol,names)?; }
    let touch = e.map(|d| add(c,scale(d,r)));
    if (0..2).any(|k| surfaces[k].implicit(touch[k]).abs() > 1e3*tol) {
        return Err(KernelError::failed(format!("the ball between {names} rolls nowhere")));
    }
    let frame_at = turned(c,e);
    let reach = corner_reach(&frame_at,r,names)?;
    holds_ball(b,uses,sides_faces,chain,&[],&frame_at,surfaces,*sides,r,reach,tol,names,wedge)?;
    let piece = super::build::revolve(&round_section(at,c,e,r,n),o,z,TAU)?;
    // the spine and each contact a circle about the axis, from the meridian
    let ring = |p: V| -> Result<BSpline,KernelError> {
        let [rho,_,h] = meridian.local(p);
        if rho <= tol { still(p) } else { circle_spline(&Frame {o:meridian.at([0.,0.,h]),..meridian},rho) }
    };
    Ok(Rolled {piece,chain:chain.clone(),spine:ring(c)?,contacts:[ring(touch[0])?,ring(touch[1])?],concave:*concave,r,
        reach,trims:Vec::new()})
}

/// The straight curve from `a` to `z` over `[0, 1]`: a spine or a contact along a line.
fn segment(a: V,z: V) -> Result<BSpline,KernelError> { BSpline::new(1,vec![0.,0.,1.,1.],vec![a,z]) }

/// The curve held still at `q`: a contact or a spine that stands at a point.
fn still(q: V) -> Result<BSpline,KernelError> { segment(q,q) }

/// A round's section in the plane through `corner` square to `axis`: the corner to the contact on
/// face `a`, the ball's arc about its centre `c` (`e` the ways to its contacts), and back from the
/// contact on `b` — the arc framed about `axis`, from the contact it turns counter-clockwise from.
fn round_section(corner: V,c: V,e: [V;2],r: f64,axis: V) -> super::build::Profile {
    use super::build::{Profile,ProfileEdge};
    let touch = e.map(|d| add(c,scale(d,r)));
    let from = if dot(cross(e[0],e[1]),axis) > 0. { e[0] } else { e[1] };
    let arc = Some([0.,dot(e[0],e[1]).clamp(-1.,1.).dacos()]);
    Profile {origin:corner,normal:axis,loops:vec![vec![ProfileEdge::Line {a:corner,b:touch[0]},
        ProfileEdge::Arc {frame:Frame::new(c,axis,from),r,span:arc},ProfileEdge::Line {a:touch[1],b:corner}]],
        names:vec![["a","round","b"].map(String::from).to_vec()]}
}

/// `round_section` with its legs on `surfaces`, all running along `axis`: a leg on a plane the
/// line from `corner` to its contact, on a cylinder the arc of the cylinder's section between them
/// (the shorter way round).
fn section_on(surfaces: &[Surface;2],corner: V,c: V,e: [V;2],r: f64,axis: V) -> super::build::Profile {
    use super::build::ProfileEdge;
    let mut section = round_section(corner,c,e,r,axis);
    for (k,slot) in [(0,0),(1,2)] {
        let Surface::Cylinder(f,radius) = &surfaces[k] else { continue };
        let touch = add(c,scale(e[k],r));
        let o = add(f.o,scale(axis,dot(sub(corner,f.o),axis)));
        let (from,to) = (unit(sub(corner,o)),unit(sub(touch,o)));
        let z = if dot(cross(from,to),axis) > 0. { axis } else { scale(axis,-1.) };
        let turn = dot(from,to).clamp(-1.,1.).dacos();
        section.loops[0][slot] = ProfileEdge::Arc {frame:Frame::new(o,z,from),r:*radius,span:Some([0.,turn])};
    }
    section
}

/// Whether a run between `surfaces` is a prism along `d`: each a plane or a cylinder about a line
/// along it, and the run cut off at both ends (`cut_off`).
fn ruled_along(surfaces: &[Surface;2],ends: &[Stop],d: V) -> bool {
    surfaces.iter().all(|s| match s {
        Surface::Plane(_) => true,
        Surface::Cylinder(f,_) => norm(cross(unit(f.z),unit(d))) < 1e-12,
        _ => false,
    }) && cut_off(ends)
}

/// The circle of radius `r` about `f`'s origin in its `x`–`y` plane, exactly: a rational quadratic
/// B-spline of four quarters, starting along `x`.
fn circle_spline(f: &Frame,r: f64) -> Result<BSpline,KernelError> {
    let corner = std::f64::consts::SQRT_2;
    let poles = (0..9).map(|i| {
        let (a,far) = (i as f64*TAU/8.,if i % 2 == 1 { corner*r } else { r });
        f.at([far*a.dcos(),far*a.dsin(),0.])
    }).collect();
    let weights = (0..9).map(|i| if i % 2 == 1 { 0.5*corner } else { 1. }).collect();
    BSpline::rational(2,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],poles,weights)
}

/// How far the corner stands from the ball's centre at most, all the way round `frame_at` (the
/// centre and the directions to its contacts): `r / cos(w / 2)`, `w` the angle between the
/// contacts — refused where the corner folds or wedges the ball flat.
fn corner_reach(frame_at: &dyn Fn(f64) -> (V,[V;2]),r: f64,names: &str) -> Result<f64,KernelError> {
    corner_reach_by(frame_at,&|_| r,names)
}

/// `corner_reach` at a knife edge (`Meeting::parting`), where the section's corner is the edge
/// itself, not where the tangents at the contacts cross: how far the run `chain` of `b` stands from
/// the ball's centre at most, all the way round `frame_at`, and never less than `r` — refused where
/// the arc turns through nothing or a half turn (the faces parallel at the contacts). A ball between
/// faces parting gently turns nearly half round, and its tangents cross far off.
fn knife_reach(b: &Brep,chain: &[usize],frame_at: &dyn Fn(f64) -> (V,[V;2]),r: f64,names: &str) -> Result<f64,KernelError> {
    reach_over(frame_at,names,0..=256,1e-9,&|_,c,_| distance(c,run_foot(b,chain,c)).max(r))
}

/// The foot of `q` on the curves of the run of `b`'s edges `chain`, carried on past their ends as
/// the curves go (a section past a run's end has its corner there), the nearest.
fn run_foot(b: &Brep,chain: &[usize],q: V) -> V {
    chain.iter().filter_map(|&e| {
        let EdgeCurve::Curve(c) = &b.edges()[e].curve else { return None };
        let f = c.point(c.inverse(q));
        Some((distance(f,q),f))
    }).min_by(|x,y| x.0.total_cmp(&y.0)).map_or(q,|(_,f)| f)
}

/// `corner_reach` of a ball whose radius at `u` is `radius(u)`.
fn corner_reach_by(frame_at: &dyn Fn(f64) -> (V,[V;2]),radius: &dyn Fn(f64) -> f64,names: &str) -> Result<f64,KernelError> {
    corner_reach_over(frame_at,radius,names,0..=256)
}

/// `corner_reach_by` read at the `k / 256` of `ks` alone (`smooth::roll_on` leaves out the ends,
/// where its crease comes to nothing and the arc turns through none).
fn corner_reach_over(frame_at: &dyn Fn(f64) -> (V,[V;2]),radius: &dyn Fn(f64) -> f64,names: &str,
    ks: impl Iterator<Item=usize>) -> Result<f64,KernelError> {
    // (an arc turning little is a nearly flat edge's, held to its radius by `flat_enough`)
    reach_over(frame_at,names,ks,MIN_TURN,&|u,_,w| radius(u)/(0.5*w).dcos())
}

/// The most `corner(u, centre, w)` gives at the `k / 256` of `ks` round `frame_at`, `w` the angle
/// between the contacts — refused where the arc turns through nothing or within `margin` of a half
/// turn.
fn reach_over(frame_at: &dyn Fn(f64) -> (V,[V;2]),names: &str,ks: impl Iterator<Item=usize>,margin: f64,
    corner: &dyn Fn(f64,V,f64) -> f64) -> Result<f64,KernelError> {
    let mut reach: f64 = 0.;
    for k in ks {
        let u = k as f64/256.;
        let (c,e) = frame_at(u);
        let w = dot(e[0],e[1]).clamp(-1.,1.).dacos();
        if !(w > 0. && w < std::f64::consts::PI-margin) {
            return Err(KernelError::failed(format!("the ball between {names} wedges flat somewhere along their meeting")));
        }
        reach = reach.max(corner(u,c,w));
    }
    Ok(reach)
}

/// The edges of the faces `side` besides the run `chain`, each with the face it bounds and its
/// curve: none a seam of that face, none between two of the side's faces (a face split at its seam
/// is one face to a piece), none on a face of `ending` (an end's face, which cuts the piece off),
/// and none degenerate — the edges a piece's band on that side must keep off.
fn others<'b>(b: &'b Brep,uses: &'b [Vec<(usize,usize,usize)>],side: &'b [usize],chain: &'b [usize],
    ending: &'b std::collections::BTreeSet<usize>) -> impl Iterator<Item=(usize,usize,&'b Curve)> + 'b {
    let skip = move |e: usize| match uses[e].as_slice() {
        [x,y] => ending.contains(&x.0) || ending.contains(&y.0) || side.contains(&x.0) && side.contains(&y.0),
        _ => false,
    };
    side.iter().flat_map(move |&fi| {
        let seams = b.faces()[fi].seams();
        b.faces()[fi].loops.iter().flatten().filter_map(move |c| {
            let e = c.edge.index();
            if chain.contains(&e) || seams.contains(&c.edge) || skip(e) { return None }
            match &b.edges()[e].curve { EdgeCurve::Curve(gc) => Some((fi,e,gc)),EdgeCurve::Degenerate => None }
        })
    })
}

/// **A ball no larger than each face holds**: the band of a face it rolls on — where it stands
/// nearer the other face's surface than its contact does — entered by none of the face's other
/// edges. A face the ball takes the whole of is held: an edge on the contact, or beyond it, is
/// the face's far boundary reached (`face_consumed`), and only an edge reaching inside it refuses
/// the ball (`Band::enters`). `frame_at` the ball's centre and the directions to its contacts
/// along the canal, `reach` how far its corner stands from the centre at most (`corner_reach`).
///
/// **The band is the strip the ball's section sweeps** (#962), between the run and the contact,
/// never every point of the face as near the other surface: that surface goes on past the other
/// face, and may come back near this one far from the ball — a vane's side, a cylinder about a
/// line off the disc's axis, passes within the ball's radius of the disc's rim across the disc,
/// and a 2 mm ball was refused against a crown of R800 for it. Each section's strip runs on the face
/// from the contact — the face's point nearest the ball's centre in the section — to the crease,
/// where the run crosses the section's plane (`crease_at`), and along it the distance from the
/// centre rises from `r` to the crease's: its rate is the cosine between the way along the section
/// and the way out from the centre, nought at the contact and growing while the section turns from
/// the centre slower than the line from it does, as every face the ball rolls on does (its
/// curvature toward the ball under `1/r`, or the contact would be no nearest point; the strip a
/// part of the corner, less than a quarter turn of it). So the strip at a station lies within the
/// crease's distance of its centre, and a point of an edge farther than that from every centre —
/// and than how far a centre and its crease move between two stations — is none of the band.
/// Beyond the run's ends, where an end's face cuts the strip off, the station's tangent planes'
/// corner stands for its crease (`reach`). An edge this read wrongly let into the band would leave
/// the piece crossing it, which the gate refuses (`solid::lowering`'s `agreement`, `beside_edges`).
#[allow(clippy::too_many_arguments)]
fn holds_ball(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],ends: &[Stop],
    frame_at: &dyn Fn(f64) -> (V,[V;2]),surfaces: &[Surface;2],sides: [f64;2],r: f64,reach: f64,tol: f64,names: &str,
    wedge: &[(V,V)]) -> Result<(),KernelError> {
    holds_ball_by(b,uses,sides_faces,chain,ends,frame_at,surfaces,sides,&|_| r,r,reach,tol,names,wedge)
}

/// **Whether a point meant to stand `r` off a turned face stands nearer it than that**: on the far
/// side of its axis, or past where its profile curves tighter than `r`, the profile's parallel goes
/// on (`Surface::parallel`), though no ball of radius `r` touches the face there without crossing it.
/// Never for any other surface.
fn within_reach(s: &Surface,c: V,r: f64,tol: f64) -> bool {
    matches!(s,Surface::Revolution(..)) && s.off_patch(c).is_some_and(|d| d < r-on_bar(tol))
}

/// Refused where a face of `on`, with the surface it is read on, holds no ball of `names` about `c`
/// (`within_reach`).
fn held_by(b: &Brep,names: &str,on: [(usize,&Surface);2],c: V,r: f64,tol: f64) -> Result<(),KernelError> {
    let Some((f,_)) = on.into_iter().find(|&(_,s)| within_reach(s,c,r,tol)) else { return Ok(()) };
    Err(KernelError::failed(format!("the ball of {names}, of radius {}, is larger than `{}` can hold",crate::util::json::fmt_g(r,6),b.faces()[f].name))
        .of(About::Face(f)))
}

/// **Whether a fill's ball held by a lip stands clear of the rest of the body** (#1931): of every face
/// but the sides' own and the one beyond the lip (`sides_faces`, `Lip::rests`) and those the run ends on
/// (`ends`), each of the balls `lips` hold no nearer than its radius. Held by an edge the ball stands nearer
/// the wall than one that touches its face, over whatever lies behind the edge: a taller wall set back
/// from a ledge by less than that would have the ball in it. What lies past an end's cut is cut off.
#[allow(clippy::too_many_arguments)]
fn stands_clear(b: &Brep,lips: &[&overrun::Lip],sides_faces: &[Vec<usize>;2],ends: &[Stop],frame_at: &dyn Fn(f64) -> (V,[V;2]),
    r: f64,tol: f64,names: &str) -> Result<(),KernelError> {
    if lips.is_empty() { return Ok(()) }
    let located = Located::new(b,tol);
    let mut feet = Default::default();
    let touched: std::collections::BTreeSet<usize> = sides_faces.iter().flatten()
        .chain(ends.iter().flat_map(|s| &s.faces)).copied().collect();
    let cut_off = |p: V| ends.iter().flat_map(|s| &s.trim.cuts).any(|c| c.kept(p) < tol);
    let n = Band::STATIONS;
    for u in (0..=n).map(|i| i as f64/n as f64) {
        let Some(lip) = lips.iter().find(|l| l.holds(u)) else { continue };
        let c = frame_at(u).0;
        if cut_off(c) { continue }
        for f in (0..b.faces().len()).filter(|f| !touched.contains(f) && located.face_gap(*f,c) < r) {
            let Some((d,at)) = located.face_foot(f,c,&mut feet) else { continue };
            if d >= r-on_bar(tol) || cut_off(at) { continue }
            let [on,into] = [lip.on,f].map(|f| b.faces()[f].name.joined());
            return Err(KernelError::failed(format!("the ball of {names}, of radius {}, is larger than `{on}` can hold: \
                held by its edge it would stand in `{into}` behind it",crate::util::json::fmt_g(r,6))).at(Witness::Point(at)).of(About::Face(lip.on)))
        }
    }
    Ok(())
}

/// `holds_ball` of a ball whose radius at `u` is `radius(u)`, `r` the most it is.
#[allow(clippy::too_many_arguments)]
fn holds_ball_by(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],ends: &[Stop],
    frame_at: &dyn Fn(f64) -> (V,[V;2]),surfaces: &[Surface;2],sides: [f64;2],radius: &dyn Fn(f64) -> f64,r: f64,reach: f64,
    tol: f64,names: &str,wedge: &[(V,V)]) -> Result<(),KernelError> {
    let ending: std::collections::BTreeSet<usize> = ends.iter().flat_map(|s| s.faces.iter().copied()).collect();
    // each station's centre and how far its strip reaches from it: the crease's distance, or the
    // tangent planes' corner's past the run's ends; and how far either moves between stations
    let n = Band::STATIONS;
    let stations: Vec<(V,f64)> = (0..=n).map(|i| {
        let (c,e) = frame_at(i as f64/n as f64);
        (c,crease_at(b,chain,c,e).map_or(reach,|k| distance(k,c).max(radius(i as f64/n as f64))))
    }).collect();
    let gap = stations.windows(2).map(|w| distance(w[0].0,w[1].0)+(w[0].1-w[1].1).abs()).fold(0.,f64::max);
    // (past an end where a face goes on tangent the piece is cut off at the section over the
    // vertex, and the next piece takes on from there: what lies beyond that section, within its
    // reach, is none of this piece's band — a pocket's floor round a corner rounded as tight as
    // the ball, its edge with the side after the corner nearer the run's face than the ball's
    // touch, #1065)
    let cut_away = |p: V| ends.iter().flat_map(|s| &s.trim.cuts).any(|c| match c {
        Cut::Section {o,reach,..} => c.kept(p) < -tol && distance(p,*o) <= *reach,
        _ => false,
    });
    // (and past an end's cut, where the ball rolled on only for the cut to take its section off
    // whole — dozens of radii past a face the run meets at a shallow crease: what lies beyond the
    // cut by the stations carried past it is cut off with them)
    let cuts: Vec<&Cut> = ends.iter().flat_map(|s| &s.trim.cuts).filter(|c| !matches!(c,Cut::Section {..})).collect();
    let carried_off = |p: V| {
        if !cuts.iter().any(|cut| cut.kept(p) < -tol) { return false }
        let nearest = stations.iter().map(|&(c,_)| (distance(c,p),c)).min_by(|x,y| x.0.total_cmp(&y.0));
        nearest.is_some_and(|(_,c)| cuts.iter().any(|cut| cut.kept(c) < -tol && cut.kept(p) < -tol))
    };
    // (a turned face holds no ball its parallel has come round past, `within_reach`: what lies past a
    // cut is cut off)
    for (i,&(c,_)) in stations.iter().enumerate() {
        if cuts.iter().any(|cut| cut.kept(c) < -tol) { continue }
        held_by(b,names,[0,1].map(|k| (sides_faces[k][0],&surfaces[k])),c,radius(i as f64/n as f64),tol)?;
    }
    let far = |p: V| cut_away(p) || carried_off(p) || stations.iter().all(|&(c,d)| distance(c,p) > d+gap+tol);
    for k in 0..2 {
        let o = 1-k;
        let contact = |u: f64| { let (c,e) = frame_at(u); add(c,scale(e[k],radius(u))) };
        let band = Band::along(&contact,&surfaces[o],sides[o],tol);
        // an end's face cuts the fillet off: the ball crosses its edges with these two; and an
        // edge between two faces of one side is no edge to it
        // (a seam where a face goes on tangent — their outward normals one at its middle — the ball
        // may cross within the wedge a piece beyond takes, its arc's planes there a ball wide)
        let in_wedge = |p: V| !wedge.is_empty() && wedge.iter().all(|&(o,n)| dot(sub(p,o),n) >= -r);
        let tangent = |e: usize,x: usize,y: usize| {
            let ed = &b.edges()[e];
            let p = ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices());
            let out = |f: usize| { let g = unit(b.faces()[f].surface.gradient(p)); if b.faces()[f].reversed { scale(g,-1.) } else { g } };
            norm(sub(out(x),out(y))) < 1e-6
        };
        let seam = |e: usize| !wedge.is_empty() && matches!(uses[e].as_slice(),[x,y] if tangent(e,x.0,y.0));
        for (fi,e,gc) in others(b,uses,&sides_faces[k],chain,&ending) {
            let g = &b.edges()[e];
            let crossed = seam(e);
            let skip = |p: V| crossed && in_wedge(p) || far(p);
            if band.enters(gc,g.t,&skip,face_consumed(tol,g.tol())) {
                // (said by the face that bounds the ball there: the one across the edge entering the
                // band, how far that edge stands off the other face, and how far the ball touches)
                let across = uses[e].iter().map(|u| u.0).find(|&f| f != fi).map(|f| b.faces()[f].name.joined());
                let other = b.faces()[sides_faces[o][0]].name.joined();
                let figure = |x: f64| crate::util::json::fmt_g(x,6);
                let quoted = |name: &str| format!("`{name}`");
                return Err(match (band.deepest(gc,g.t,&skip),across) {
                    (Some((p,h,near)),Some(g)) => KernelError::failed(larger_than_face(&format!("the ball of {names}"),&figure(r),
                        &quoted(&b.faces()[fi].name.joined()),&quoted(&g),&figure(h),&quoted(&other),p.map(figure),&figure(near)))
                        .at(Witness::Point(p)),
                    _ => KernelError::failed(format!("the ball of {names} is larger than `{}` can hold",b.faces()[fi].name)),
                }.of(About::Face(fi)));
            }
        }
    }
    Ok(())
}

/// **What a face too short for its ball is told** (#994): one sentence for the ball rolled
/// along any run (`holds_ball`) and for a run carried along a line or turned round a circle
/// (`solid::lowering::piece::held`) — the ball (`ball`, what it is of) and its radius, the face
/// too short for it, the face across the edge it ends at, how far that edge stands off the other
/// face and where, and how far off the ball touches it; each figure and name as its caller says
/// them (the kernel its faces' names and numbers, the lowering the drawing's names and units).
#[allow(clippy::too_many_arguments)]
pub fn larger_than_face(ball: &str,radius: &str,face: &str,across: &str,reaches: &str,other: &str,at: [String;3],
    touched: &str) -> String {
    let [x,y,z] = at;
    format!("{ball}, of radius {radius}, is larger than {face} can hold: {face} ends at its edge with {across} \
        {reaches} off {other} at [{x}, {y}, {z}], short of where the ball touches it, {touched} off {other}, so no \
        ball of that radius rolls against it there — it would roll on across that edge against {across}. Make {face} \
        reach past the ball's touch (or remove it, where it is a sliver a cut left), or round the edge smaller than \
        {face} reaches")
}

/// **What a face too short for its flat is told** (#1915): `larger_than_face` of a chamfer's fill, its
/// flat past the edge the face ends at — one sentence for a flat along any run (`fill_stands`) and for
/// one carried along a line or turned round a circle (`solid::lowering::piece::stood`).
pub fn wider_than_face(flat: &str,face: &str,across: &str,reaches: &str,other: &str,at: [String;3],met: &str,fits: Option<&str>) -> String {
    let [x,y,z] = at;
    let leg = match fits {
        Some(fits) => format!("a leg on {face} of no more than {fits} would fit. Write that leg, or make {face} reach past the flat \
            (or remove it, where it is a sliver a cut left)"),
        None => format!("no leg on {face} would fit, however short, where it comes down to {other}. Make {face} reach past the flat \
            (or remove it, where it is a sliver a cut left), or chamfer another edge"),
    };
    format!("{flat} is wider than {face} can hold: {face} ends at its edge with {across} {reaches} off {other} at \
        [{x}, {y}, {z}], short of where the flat meets it, {met} off {other}, so past that edge the flat would stand in \
        the air. A chamfer states its legs, and is not cut down to the edge: {leg}")
}

/// The longest leg of a flat a face that reaches `reaches` off the other holds, as `wider_than_face` says it:
/// `reaches` to three figures, never rounded up, so that the leg read there is one that fits.
pub fn leg_that_fits(reaches: f64) -> f64 {
    if reaches <= 0. { return 0. }
    let mut step = 1.;
    while reaches/step >= 1000. { step *= 10.; }
    while reaches/step < 100. { step /= 10.; }
    // (a height short of a figure by its own rounding is that figure)
    let n = (reaches/step*(1.+1e-9)+1e-6).floor();
    if step < 1. { n/(1./step).round() } else { n*step }
}

/// **A fill's flat stands on its faces** (#1915): the strip of each between the crease and its leg, what
/// the ends' cuts leave of it, is entered by no edge the face ends at with nothing beyond (`Band::enters`)
/// — past one the flat would stand in the air. An edge the faces turn in at has the body beyond it,
/// which the fill runs into; one they go on tangent across, and a loop's `point` (a leg shrunk to
/// one, asked of already), are not asked. `section` is the crease's point and both legs along the run.
#[allow(clippy::too_many_arguments)]
fn fill_stands(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],ends: &[Stop],
    section: &dyn Fn(f64) -> (V,[V;2]),surfaces: &[Surface;2],sides: [f64;2],point: Option<usize>,tol: f64,what: &str)
    -> Result<(),KernelError> {
    let ending: std::collections::BTreeSet<usize> = ends.iter().flat_map(|s| s.faces.iter().copied()).collect();
    let bar = 10.*tol.max(1e-7*b.size());
    for k in (0..2).filter(|&k| point != Some(k)) {
        let o = 1-k;
        // (built only where some edge could stand under the flat)
        let edges: Vec<_> = others(b,uses,&sides_faces[k],chain,&ending).filter_map(|(fi,e,gc)| {
            let g = uses[e].iter().map(|u| u.0).find(|&g| g != fi)?;
            let ed = &b.edges()[e];
            let turn = fold(b,e,ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()),fi,g)?;
            (turn < -MIN_TURN.dsin()).then_some((fi,e,gc,g))
        }).collect();
        if edges.is_empty() { continue }
        let n = Band::STATIONS;
        let stations: Vec<(V,f64)> = (0..=n).map(|i| { let (e,q) = section(i as f64/n as f64); (e,distance(e,q[k])) }).collect();
        let gap = stations.windows(2).map(|w| distance(w[0].0,w[1].0)+(w[0].1-w[1].1).abs()).fold(0.,f64::max);
        let skip = |p: V| ends.iter().flat_map(|s| &s.trim.cuts).any(|c| c.kept(p) < bar)
            || stations.iter().all(|&(e,d)| distance(e,p) > d+gap+tol);
        let leg = |u: f64| section(u).1[k];
        let band = Band::along(&leg,&surfaces[o],sides[o],tol);
        for (fi,e,gc,g) in edges {
            let ed = &b.edges()[e];
            // (an edge under the leg from end to end crosses no level of it, and where its ends are cut off
            // `enters` reads none: its samples say)
            let (slack,deepest) = (bar.max(face_consumed(tol,ed.tol())),band.deepest(gc,ed.t,&skip));
            if deepest.is_none_or(|(_,h,near)| near-h <= slack) && !band.enters(gc,ed.t,&skip,slack) { continue }
            let quoted = |f: usize| format!("`{}`",b.faces()[f].name.joined());
            let figure = |x: f64| crate::util::json::fmt_g(x,6);
            return Err(match deepest {
                Some((p,h,near)) => KernelError::failed(wider_than_face(what,&quoted(fi),&quoted(g),&figure(h),
                    &quoted(sides_faces[o][0]),p.map(figure),&figure(near),
                    (h > slack).then(|| figure(leg_that_fits(h))).as_deref())).at(Witness::Point(p)),
                None => KernelError::failed(format!("{what} is wider than {} can hold",quoted(fi))),
            }.of(About::Face(fi)))
        }
    }
    Ok(())
}

/// **Whether a curve stands as far as `h` off a surface** (#994): the curve `c` over `t`, the
/// surface `s` (its signed distance `implicit`, either side), exactly — at an end, or where the
/// curve meets the surface offset by `h` toward either side (`query::curve_surface`): a distance
/// along a curve that passes `h` between its ends crosses that level, whatever the surface, so
/// no sample of the curve decides it.  A reading not proved is read as reaching (#814).  What a
/// face's edges reach off the other face is asked of a ball carried along a run
/// (`solid::lowering::piece::held`) as `holds_ball` asks it of the band.
pub fn reaches(c: &Curve,t: [f64;2],s: &Surface,h: f64,tol: f64) -> bool {
    if [t[0],t[1]].iter().any(|&u| s.implicit(c.point(u)).abs() >= h) { return true }
    [h,-h].iter().any(|&level| s.offset(level,tol).and_then(Offset::surface).is_some_and(|off| {
        match super::query::curve_surface(c,t,&off,tol) {
            super::query::Meets::At(roots) => !roots.is_empty(),
            super::query::Meets::Along | super::query::Meets::Refused(_) => true,
        }
    }))
}

/// **The crease of a ball's section**: where the run `chain` crosses the plane of the section
/// about the centre `c` (the plane of its arc, through `c` square to the way the contacts `e` turn
/// about), the crossing nearest `c` — each edge sampled and the crossing bisected on its own
/// parameter. None where the run crosses that plane nowhere (past its ends).
fn crease_at(b: &Brep,chain: &[usize],c: V,e: [V;2]) -> Option<V> {
    let t = crate::util::space::normalised(cross(e[0],e[1]))?;
    let side = |p: V| dot(sub(p,c),t);
    let mut best: Option<(f64,V)> = None;
    for &ei in chain {
        let ed = &b.edges()[ei];
        let EdgeCurve::Curve(_) = &ed.curve else { continue };
        let at = |s: f64| ed.point(s,b.vertices());
        const SAMPLES: usize = 64;
        let ts: Vec<f64> = (0..=SAMPLES).map(|k| ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/SAMPLES as f64).collect();
        for w in ts.windows(2) {
            let (mut lo,mut hi) = (w[0],w[1]);
            let (mut slo,shi) = (side(at(lo)),side(at(hi)));
            if (slo < 0.) == (shi < 0.) && slo != 0. { continue }
            for _ in 0..60 {
                let m = 0.5*(lo+hi);
                let sm = side(at(m));
                if (sm < 0.) == (slo < 0.) { lo = m; slo = sm; } else { hi = m; }
            }
            let k = at(0.5*(lo+hi));
            let d = distance(k,c);
            if best.is_none_or(|(bd,_)| d < bd) { best = Some((d,k)); }
        }
    }
    best.map(|(_,k)| k)
}

/// How near the contact an edge of the face may lie and be the face's far boundary reached — the
/// face taken whole, or to that edge — rather than an edge the ball's band holds: ten of the
/// boundary's tolerances, or of the edge's own where it is wider (a fitted contact of an earlier
/// round). A contact that close to an edge leaves no face between them the boundary could hold.
fn face_consumed(tol: f64,edge_tol: f64) -> f64 { 10.*tol.max(edge_tol) }

/// The band a ball's contact bounds on a face: the contact along the canal, the other face's
/// surface (`other`, its distance toward the ball signed by `side`), and the contact's points and
/// their heights above it at `STATIONS` stations.
struct Band<'a> {
    contact: &'a dyn Fn(f64) -> V,
    other: &'a Surface,
    side: f64,
    tol: f64,
    stations: Vec<(V,f64)>,
    lowest: f64,
    highest: f64,
}

impl<'a> Band<'a> {
    const STATIONS: usize = 256;
    /// How many stretches an edge is sampled in, read against the band.
    const SAMPLES: usize = 256;

    fn along(contact: &'a dyn Fn(f64) -> V,other: &'a Surface,side: f64,tol: f64) -> Band<'a> {
        let mut band = Band {contact,other,side,tol,stations:Vec::new(),lowest:f64::INFINITY,highest:0.};
        band.stations = (0..=Self::STATIONS).map(|i| { let q = contact(i as f64/Self::STATIONS as f64); (q,band.height(q)) }).collect();
        for &(_,h) in &band.stations { band.lowest = band.lowest.min(h); band.highest = band.highest.max(h); }
        band
    }

    /// `p`'s height above the other surface, toward the ball.
    fn height(&self,p: V) -> f64 { self.side*self.other.implicit(p) }

    /// Whether `c` over `t` meets the other surface offset to height `h` at a point `hit` accepts
    /// (and whether it is a touch); a stretch lying along it, by its start. None where that offset
    /// closes: no point of the face stands that high.
    fn meets(&self,c: &Curve,t: [f64;2],h: f64,hit: &dyn Fn(V,bool) -> bool) -> bool {
        self.other.offset(self.side*h,self.tol).and_then(Offset::surface).is_some_and(|level| {
            match super::query::curve_surface(c,t,&level,self.tol) {
                super::query::Meets::At(roots) => roots.iter().any(|&(s,touch)| hit(c.point(s),touch)),
                super::query::Meets::Along => hit(c.point(t[0]),false),
                // a reading not proved cannot rule a meeting out (#814): read as one
                super::query::Meets::Refused(_) => true,
            }
        })
    }

    /// The contact's height at the point of it nearest `p`: the nearest station, refined by Brent's
    /// method between its neighbours (a band of one height to the tolerance read once).
    fn height_near(&self,p: V) -> f64 {
        if self.highest-self.lowest <= self.tol { return self.lowest }
        let n = Self::STATIONS;
        let i = self.stations.iter().enumerate().map(|(i,s)| (distance_squared(s.0,p),i)).min_by(|x,y| x.0.total_cmp(&y.0))
            .map_or(0,|(_,i)| i);
        let (lo,hi) = (i.saturating_sub(1) as f64/n as f64,(i+1).min(n) as f64/n as f64);
        let near = crate::util::roots::brent(&|u| distance_squared((self.contact)(u),p),lo,hi,1e-9,64,|_,_| false);
        self.height((self.contact)(near.at))
    }

    /// Where the curve `c` over `t` stands deepest inside the band, of `SAMPLES` points of it that
    /// `skip` keeps: the point, its height off the other surface, and the contact's height beside
    /// it — what a refusal of the ball says (`holds_ball`). None where no sample is inside.
    fn deepest(&self,c: &Curve,t: [f64;2],skip: &dyn Fn(V) -> bool) -> Option<(V,f64,f64)> {
        let n = Self::SAMPLES;
        (0..=n).map(|i| c.point(t[0]+(t[1]-t[0])*i as f64/n as f64)).filter(|&p| !skip(p))
            .map(|p| (p,self.height(p),self.height_near(p))).filter(|&(_,h,near)| h > self.tol && h < near)
            .max_by(|x,y| (x.2-x.1).total_cmp(&(y.2-y.1)))
    }

    /// Whether the curve `c` over `t` reaches inside the band: somewhere off the other surface by
    /// more than the tolerance and nearer it than the contact by more than `slack` — a point on the
    /// contact, or beyond it, is the face's far boundary reached, not inside. An edge under the
    /// contact's greatest height nowhere is clear of it at once; one crossing the level under its
    /// lowest is inside, found exactly; between, each point is read against the contact's point
    /// nearest it, sampled and refined about each sample that may stand inside. `skip` the points
    /// the ball may cross.
    fn enters(&self,c: &Curve,t: [f64;2],skip: &dyn Fn(V) -> bool,slack: f64) -> bool {
        let tol = self.tol;
        // (past where the other's offset closes — a band higher than a cylinder's radius — the band
        // is the whole of the face on the region's side: an edge lies in it or not, by its start)
        let start = c.point(t[0]);
        let top = self.highest+tol;
        let under = !skip(start) && { let h = self.height(start); h > tol && h < top };
        if !(under || self.meets(c,t,top,&|p,_| !skip(p))) { return false }
        // how far inside the band `p` stands: positive inside, at most zero on the contact or past it
        let depth = |p: V| {
            let h = self.height(p);
            if skip(p) || h <= tol { return f64::NEG_INFINITY }
            self.height_near(p)-slack-h
        };
        // under the lowest contact: a crossing of that level is a point inside, exactly
        let floor = self.lowest-slack;
        if floor > tol && self.meets(c,t,floor,&|p,touch| !skip(p) && (!touch || depth(p) > 0.)) { return true }
        // between: sampled, and refined about each sample deeper in than its neighbours, where the
        // turn of its depth there could take it inside
        let n = Self::SAMPLES;
        let ts: Vec<f64> = (0..=n).map(|i| t[0]+(t[1]-t[0])*i as f64/n as f64).collect();
        let ds: Vec<f64> = ts.iter().map(|&s| depth(c.point(s))).collect();
        if ds.iter().any(|&d| d > 0.) { return true }
        (1..n).filter(|&i| ds[i].is_finite() && ds[i] > ds[i-1] && ds[i] >= ds[i+1]
            && ds[i]+(ds[i-1]-2.*ds[i]+ds[i+1]).abs() > 0.).any(|i| {
            let deepest = crate::util::roots::brent(&|s| -depth(c.point(s)),ts[i-1],ts[i+1],1e-12,64,|_,_| false);
            -deepest.value > 0.
        })
    }
}

/// **A chamfer's flat cut along a traced run** (#218's 6): where two analytic faces meet on a loop
/// no line or circle carries, the flat a chamfer leaves — `std.rounds.Flat`'s, the points whose
/// distances from the two surfaces, each over the other's leg, sum to one — between the leg on each
/// face: on face `k`, where it stands `legs[k]` from the other face's surface (its meeting with
/// that surface offset by the leg). Sectioned square to the faces' meeting, each section's flat is
/// the curve between the two legs where that sum is one, pulled onto it by Newton's steps across
/// the chord; the flat face is those fitted as a net within `tol`, and the piece is bounded by it
/// and the two strips of the faces between the loop and the legs (`build`). `on_a` is a point
/// beside the face whose leg is `legs[0]`, nearer its surface than the other's (none where the legs
/// are alike). A run that ends is cut on past each end and cut off by the plane of the faces there,
/// as a rolled one is. A leg is a set like the offset it is read from (`Leg`): where the other
/// face's offset closes onto its axis or centre, the leg is the point that crosses the face, every
/// section ends there, the flat's contact with the face is a degenerate edge and its strip all of
/// the face inside the loop. Between two planes the flat is a plane, and about one axis
/// (`coaxial`) it is the section's triangle turned: both exact, no net fitted.
pub fn flat_along(b: &Brep,at: V,legs: [f64;2],on_a: Option<V>,tol: f64) -> Result<Brep,KernelError> {
    flat_run(b,at,legs,on_a,tol,FlatLegs::OppositeDistance,None).map(|(piece,_)| piece)
}

/// The piece of a chord-leg chamfer along the edge at `at`. Each normal
/// section is the line between the two points on the supporting faces at the
/// specified straight-line distances from the edge. The flat is fitted to
/// `tol` and cut off at the run's ends. As in [`flat_along`], `on_a` selects
/// the face that receives `legs[0]`.
pub fn flat_chord_along(b: &Brep,at: V,legs: [f64;2],on_a: Option<V>,tol: f64) -> Result<Brep,KernelError> {
    if legs.iter().any(|&length| !length.is_finite() || length <= 0.) || !tol.is_finite() || tol <= 0. {
        return Err(KernelError::failed("a chord chamfer needs positive finite leg lengths and tolerance"))
    }
    flat_run(b,at,legs,on_a,tol,FlatLegs::Chord,None).map(|(piece,_)| piece)
}

#[derive(Clone,Copy,PartialEq,Eq)]
enum FlatLegs { OppositeDistance,Chord }

/// A piece along a run with what its stretches are cut by (`recipe`'s `stretch`): the `spine` it runs
/// along (a ball's centre's, a flat's the faces' meeting), how far it stands from that at most, and
/// where it is cut off at each end.
pub(crate) struct Spined { pub piece: Brep,pub spine: BSpline,pub reach: f64,pub trims: Vec<Trim> }

/// `flat_along` along the whole of a fitted sheet cut into faces (`sheet_run`), with its spine: the
/// run of one of those faces is a stretch of it.
pub(crate) fn flat_whole(b: &Brep,at: V,legs: [f64;2],on_a: Option<V>,tol: f64) -> Result<Spined,KernelError> {
    let (piece,along) = flat_run(b,at,legs,on_a,tol,FlatLegs::OppositeDistance,None)?;
    let (spine,reach,trims) = along.ok_or_else(|| KernelError::failed("a flat of closed form runs along no fitted sheet"))?;
    Ok(Spined {piece,spine,reach,trims})
}

/// `flat_along`'s piece, and where its flat is fitted the spine it runs along, how far its legs
/// stand from that at most and its trims; the faces' surfaces `sheets` where given, each sheet run on
/// past its edges as far as the flat is cut past the run's ends (`run_on_past`), as a ball's.
#[allow(clippy::type_complexity)]
fn flat_run(b: &Brep,at: V,legs: [f64;2],on_a: Option<V>,tol: f64,definition: FlatLegs,sheets: Option<[Surface;2]>)
    -> Result<(Brep,Option<(BSpline,f64,Vec<Trim>)>),KernelError> {
    let b = &*crate::fit::on_nets(b);
    let Meeting {uses,by,faces:[face_a,face_b],sides_faces,chain,stops,p,theta,parting,sides,surfaces:own,concave,names,..} = meeting(b,at,tol)?;
    let chord = definition == FlatLegs::Chord;
    let (run_on,from) = (sheets.is_some(),at);
    let surfaces = sheets.unwrap_or(own);
    // (a flat between faces turning less than `MIN_TURN` is not built: its legs' offsets meet no
    // better than a ball's centre does, `flat_enough`, and none is asked for)
    if std::f64::consts::PI-theta < MIN_TURN { return Err(KernelError::failed(format!("{names} meet too nearly flat to round"))) }
    // (nor along a knife edge: the faces' meeting there is a touch, which no section square to it
    // crosses, and a leg read from the other face's surface is not the chord from the edge a
    // knife edge's chamfer is drawn by; a section's cusp is chamfered by `corners::chamfer`)
    if parting.is_some() {
        return Err(KernelError::failed(format!("{names} meet tangent, a knife edge: no flat is cut along one yet (a section's cusp is \
            chamfered by `corners::chamfer`)")))
    }
    // which face is `a`
    let swap = on_a.is_some_and(|q| surfaces[1].implicit(q).abs() < surfaces[0].implicit(q).abs());
    let legs = if swap { [legs[1],legs[0]] } else { legs };
    // the faces' meeting through the edge, closed
    let meet = super::geom::Traced::new(surfaces[0].clone(),surfaces[1].clone(),Vec::new(),false);
    let seed = meet.project(p);
    let edge = match super::ssi::intersect(&surfaces[0],&surfaces[1],tol) {
        super::ssi::Ssi::Curves(cs) => cs,
        super::ssi::Ssi::Same => return Err(KernelError::failed(format!("{names} lie on one surface"))),
        super::ssi::Ssi::Traced => {
            let (lo,hi) = b.bounds();
            let grow = 4.*legs[0].max(legs[1])+norm(sub(hi,lo));
            super::ssi::trace(&surfaces[0],&surfaces[1],&[seed],lo.map(|x| x-grow),hi.map(|x| x+grow),tol)?
        }
    }.into_iter().min_by(|x,y| {
        let off = |c: &Curve| distance(c.point(c.inverse(seed)),seed);
        off(x).total_cmp(&off(y))
    }).ok_or_else(|| KernelError::failed(format!("{names} meet nowhere near their edge")))?;
    // each leg: face `k`'s surface met with the other's offset by `legs[k]` toward the region — a
    // curve, or the point the face shrinks to where that offset closes (`Leg`)
    let (reach,bounds) = (4.*legs[0].max(legs[1]),b.bounds());
    let what = format!("the flat of {names}");
    let leg_meetings = [0,1].map(|k| {
        if chord { Ok(Leg::Chord) }
        else { Leg::of(&surfaces[k],&surfaces[1-k],sides[1-k]*legs[k],bounds,p,reach,tol,&what) }
    });
    let [leg_a,leg_b] = leg_meetings;
    let leg_meetings = [leg_a?,leg_b?];
    let at = leg_meetings.each_ref().map(|l| matches!(l,Leg::At(_)));
    if at == [true,true] { return Err(KernelError::failed(format!("{what} shrinks both faces to points: no flat lies between two points"))) }
    // each strip's surface, its seam turned away from the loop
    let loop_pts: Vec<V> = chain.iter().flat_map(|&e| { let ed = &b.edges()[e];
        (0..16).map(move |k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/16.,b.vertices())) }).collect();
    let strips = [0,1].map(|k| reframed(&surfaces[k],&loop_pts));
    // the face a leg shrinks to a point, if one does: the whole of it inside the loop is the
    // flat's, so the loop is all it may hold, and its strip (the face inside the loop) cannot
    // wind round its surface
    let point = (0..2).find(|&k| at[k]);
    if let Some(k) = point {
        let shrunk = &b.faces()[sides_faces[k][0]].name;
        if !stops.is_empty() {
            return Err(KernelError::failed(format!("{what} shrinks `{shrunk}` to a point, and their meeting is a stretch of a loop: no \
                stretch of a flat closing to a point is cut off yet")))
        }
        if let Some((_,e,_)) = others(b,&uses,&sides_faces[k],&chain,&Default::default()).next() {
            let ed = &b.edges()[e];
            let q = ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices());
            return Err(KernelError::failed(format!("{what} shrinks `{shrunk}` to a point, and `{shrunk}` holds another edge inside the loop \
                (through {q:.3?}): the flat would take it")))
        }
        if winds(&strips[k],&loop_pts) {
            return Err(KernelError::failed(format!("{what} shrinks `{shrunk}` to a point, but the loop winds round its surface: no face \
                inside it closing there is built yet")))
        }
    }
    // the section through a point `e` of the meeting square to it (`t` its way): each leg's point
    // in it, from the edge along the face toward where the other's distance grows
    // (a chord its face does not reach is remembered, what reads a section taking no refusal: no piece
    // built over the place held for it is handed back, `chord_status`)
    let missed = std::cell::Cell::new(None::<(usize,V)>);
    let chord_status = || match missed.get() {
        Some((k,e)) => Err(KernelError::failed(format!("{what} is wider than a face holds: `{}` reaches no chord of {} from {e:.3?}",
            b.faces()[sides_faces[k][0]].name,crate::util::json::fmt_g(legs[k],6)))),
        None => Ok(()),
    };
    let legs_at = |e: V,t: V| -> [V;2] {
        std::array::from_fn(|k| {
            let n = unit(surfaces[k].gradient(e));
            let g = scale(unit(surfaces[1-k].gradient(e)),sides[1-k]);
            let w = unit(sub(g,scale(n,dot(g,n))));
            match &leg_meetings[k] {
                Leg::Chord => {
                    let guess = add(e,scale(w,legs[k]));
                    chord_contact(&surfaces[k],e,t,w,legs[k],tol).unwrap_or_else(|| {
                        if missed.get().is_none() { missed.set(Some((k,e))); }
                        guess
                    })
                }
                Leg::Along(m) => crossing_plane(m,e,t,add(e,scale(w,legs[k]/dot(w,g).max(0.1)))),
                Leg::At(q) => *q,
            }
        })
    };
    let way_at = |t: f64| -> (V,V) {
        let e = meet.project(edge.point(t));
        let d = cross(surfaces[0].gradient(e),surfaces[1].gradient(e));
        (e,if dot(d,edge.tangent(t)) < 0. { scale(unit(d),-1.) } else { unit(d) })
    };
    // the section's triangle at `t` of the meeting: the edge's point and the two legs, the faces
    // named `a` and `b` and the flat `flat` — what an exact flat is swept from
    let triangle = |t: f64| {
        let (e,n) = way_at(t);
        let [pa,pb] = legs_at(e,n);
        super::build::Profile {origin:e,normal:n,
            loops:vec![[[e,pa],[pa,pb],[pb,e]].map(|[a,b]| super::build::ProfileEdge::Line {a,b}).to_vec()],
            names:vec![["a","flat","b"].map(String::from).to_vec()]}
    };
    // **about one axis the flat is turned**: between surfaces turned about one axis with straight
    // meridians — a plane square to it, a cylinder or a cone about it — each one's distance is
    // affine in the radius and the height, so the flat's sum is too, and the flat is the section's
    // triangle turned once, exact: a cone (a cylinder or a plane where the sum leaves one out). A
    // leg shrunk to a point is the triangle's corner on the axis, the cone's apex. (Any section
    // will do: the turn is whole.)
    // (a fill's flat stands on its faces, however it is built below, #1915)
    let stands = |ends: &[Stop],t0: f64,span: f64| {
        let section = |u: f64| { let (e,n) = way_at(t0+span*u); (e,legs_at(e,n)) };
        if concave { fill_stands(b,&uses,&sides_faces,&chain,ends,&section,&surfaces,sides,point,tol,&what) } else { Ok(()) }
    };
    if let Some((o,z)) = coaxial(&surfaces,tol).filter(|_| stops.is_empty()) {
        if let Some(period) = edge.period() { stands(&[],edge.inverse(seed),period)?; }
        let section = triangle(edge.inverse(seed));
        chord_status()?;
        // (a chord along a face square to the axis goes on across it, where the other's distance stops)
        let off_axis = |q: V| { let d = sub(q,o); sub(d,scale(z,dot(d,z))) };
        let e = off_axis(section.origin);
        if chord && legs_at(section.origin,section.normal).iter().any(|&q| dot(off_axis(q),e) < -tol*norm(e)) {
            return Err(KernelError::failed(format!("{what} is wider than a face holds")))
        }
        return Ok((super::build::revolve(&section,o,z,TAU)?,None))
    }
    // **a run that ends**: cut off at each end by the plane of the faces there, the flat carried on
    // past it until its whole section has crossed that plane
    let mut ends: Vec<Stop> = Vec::new();
    for &v in &stops {
        let q = b.vertices()[v as usize].p;
        let m = [0,1].map(|k| scale(unit(surfaces[k].gradient(q)),sides[k]));
        let section = |k: usize,f: usize,leaving: V| -> Result<Cut,KernelError> {
            let (e,t) = (meet.project(q),unit(cross(surfaces[0].gradient(q),surfaces[1].gradient(q))));
            let keep = if dot(t,leaving) < 0. { scale(t,-1.) } else { t };
            seam_aligned(b,&uses,&sides_faces[k],f,v,legs_at(e,keep)[k],tol,&names)?;
            Ok(Cut::Section {o:e,keep,reach})
        };
        let (trim,faces) = end_at(b,&by,&sides_faces,&chain,v,m,tol,&names,legs[0].max(legs[1]),false,concave,&section,None)?;
        ends.push(Stop {trim,t:edge.inverse(q),faces});
    }
    // **a run along a sheet that ends** at an end of the run (a spur gear's, a hair past its rim): the
    // flat is cut on the sheet run on along its tangents there, as a ball rolls on it (`roll_part_on`)
    if !run_on {
        let wide = legs[0].max(legs[1]);
        let mut reached: [Vec<V>;2] = Default::default();
        for end in &ends {
            let (e,way) = way_at(end.t);
            let far = end.trim.cuts.iter().map(|cut| cut.beyond(end.trim.o,way,wide)).fold(f64::INFINITY,f64::min)+0.1*wide;
            if !far.is_finite() { continue }
            let past = scale(way,if dot(way,sub(e,seed)) < 0. { -far } else { far });
            for (pts,q) in reached.iter_mut().zip(legs_at(e,way)) { pts.extend([add(e,past),add(q,past)]); }
        }
        // (and across the run, where the other face's leg stands past the sheet's edge — a wall leaning
        // in at its rim: read from the edge there, the sheet's distance is its tangent plane's at a foot
        // held at the edge, a ridge along the flat no fit follows; carried on smooth, or its curvature
        // jumps at the old edge, a line the flat's fit halves its stretches along without end)
        let across = [0,1].map(|k| {
            if chord { return surfaces[k].clone() }
            let over = |t: f64| { let (e,way) = way_at(t); let q = legs_at(e,way)[1-k]; past_edge(&surfaces[k],q).then_some(q) };
            if sheet_domain(&surfaces[k]).is_none() { return surfaces[k].clone() }
            let pts: Vec<V> = chain.iter().flat_map(|&e| { let ed = &b.edges()[e];
                (0..=16).map(move |i| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/16.,b.vertices())) })
                .filter_map(|p| over(edge.inverse(p))).collect();
            run_on_past(&surfaces[k],&pts,true).unwrap_or_else(|| surfaces[k].clone())
        });
        let on = [0,1].map(|k| run_on_past(&across[k],&reached[k],true).or_else(|| (across[k] != surfaces[k]).then(|| across[k].clone())));
        if on.iter().any(Option::is_some) {
            let [s0,s1] = on;
            let sheets = [s0.unwrap_or_else(|| surfaces[0].clone()),s1.unwrap_or_else(|| surfaces[1].clone())];
            // (the legs in the order they were given)
            let legs = if swap { [legs[1],legs[0]] } else { legs };
            return flat_run(b,from,legs,on_a,tol,definition,Some(sheets))
        }
    }
    let winding = [0,1].map(|k| ends.is_empty() && winds(&strips[k],&loop_pts));
    let (t0,span) = if ends.is_empty() {
        let Some(period) = edge.period() else { return Err(KernelError::failed(format!("the meeting of {names} does not close"))) };
        // the flat starts where its leg on a winding strip crosses the strip's iso line through a
        // vertex of the loop, so the strip's seam runs between vertices both already have
        let mut t0 = edge.inverse(seed);
        if let Some(k) = (0..2).find(|&k| winding[k]) {
            let s = &strips[k];
            let target = s.inverse(seam_vertex(b,&chain,s))[0];
            let contact = |t: f64| { let (e,d) = way_at(t); legs_at(e,d)[k] };
            t0 = crossing(&|t| s.inverse(contact(t))[0],target,periods_of(s)[0].unwrap_or(TAU),t0,period)
                .ok_or_else(|| KernelError::failed(format!("the flat of {names}: its leg never crosses the strip's seam")))?;
        }
        (t0,period)
    } else {
        // from one end to the other through the seed, then on past each end's plane until the
        // section there — the edge's point and both legs, the flat between them a little more —
        // lies wholly beyond it
        let at_seed = edge.inverse(seed);
        let (mut lo,mut hi,flip) = match edge.period() {
            Some(pd) => {
                let back = |t: f64| (at_seed-t).rem_euclid(pd);
                let fwd = |t: f64| (t-at_seed).rem_euclid(pd);
                if back(ends[0].t) <= back(ends[1].t) { (at_seed-back(ends[0].t),at_seed+fwd(ends[1].t),false) }
                else { (at_seed-back(ends[1].t),at_seed+fwd(ends[0].t),true) }
            }
            None => (ends[0].t.min(ends[1].t),ends[0].t.max(ends[1].t),ends[0].t > ends[1].t),
        };
        if flip { ends.swap(0,1); }
        let (floor,ceiling) = match &edge {
            Curve::Traced(c) if !c.closed => (0.,c.pts.len() as f64-1.),
            Curve::BSpline(c) if !c.periodic => { let [a,z] = c.domain(); (a,z) }
            _ => (f64::NEG_INFINITY,f64::INFINITY),
        };
        let length = edge.period().unwrap_or(ceiling-floor);
        let step = if length.is_finite() { length/2048. } else { legs[0].max(legs[1])/64. };
        let wide = legs[0].max(legs[1]);
        let past = |t: f64,e: &Trim| {
            let (q,d) = way_at(t);
            e.past(std::iter::once(q).chain(legs_at(q,d)),0.1*wide)
        };
        let room = |lo: f64,hi: f64| lo >= floor && hi <= ceiling && edge.period().is_none_or(|pd| hi-lo < pd);
        while !past(lo,&ends[0].trim) { lo -= step; if !room(lo,hi) { break } }
        while !past(hi,&ends[1].trim) { hi += step; if !room(lo,hi) { break } }
        if !room(lo,hi) {
            return Err(KernelError::failed(format!("the flat of {names} cannot be cut on past where `{}` and `{}` cut it off",
                b.faces()[ends[0].faces[0]].name,b.faces()[ends[1].faces[0]].name)));
        }
        // (and on a little, where there is room, until no line a sheet's curvature jumps along leans
        // across the last section: the flat's own jumps there, and is fitted between such lines,
        // `flat_on_sheet`)
        let seams: Vec<(usize,usize,f64)> = [[0,0],[0,1],[1,0],[1,1]].into_iter()
            .flat_map(|[k,w]| flat_seams(&surfaces[k],w).into_iter().map(move |x| (k,w,x))).collect();
        if !seams.is_empty() {
            let feet = |t: f64| { let (q,d) = way_at(t); let on = legs_at(q,d);
                [0,1].map(|k| if seams.iter().any(|s| s.0 == k) { on.map(|x| surfaces[k].inverse(x)) } else { [[0.;2];2] }) };
            let (first,last) = (feet(lo),feet(hi));
            let leans = |t: f64| { let at = feet(t); seams.iter().any(|&(k,w,x)| {
                let clear = 2.*SEAM_CLEAR*(last[k][0][w]-first[k][0][w]).abs();
                let [a,z] = at[k].map(|uv| uv[w]);
                x > a.min(z)-clear && x < a.max(z)+clear
            }) };
            let steps = (4.*wide/distance(edge.point(lo),edge.point(lo+step)).max(1e-3*wide)).ceil() as usize;
            if let Some(t) = (0..=steps).map(|i| lo-step*i as f64).take_while(|&t| room(t,hi)).find(|&t| !leans(t)) { lo = t; }
            if let Some(t) = (0..=steps).map(|i| hi+step*i as f64).take_while(|&t| room(lo,t)).find(|&t| !leans(t)) { hi = t; }
        }
        (lo,hi-lo)
    };
    stands(&ends,t0,span)?;
    // **between two planes the flat is a plane**: the prism on the section's triangle — a fitted
    // flat is a B-spline face, which a run chamfered after it and ending on it cannot be cut off at
    if prismatic(&surfaces,&ends) {
        let section = triangle(t0);
        chord_status()?;
        let length = dot(sub(edge.point(t0+span),section.origin),section.normal);
        return Ok((carried(&section,length,&ends.into_iter().map(|x| x.trim).collect::<Vec<_>>())?,None))
    }
    // the meeting read along a smooth guide, as `roll` reads its spine
    let guide = smooth_guide(&edge,t0,span).ok_or_else(|| KernelError::failed("the meeting could not be read smoothly"))?;
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64,(V,V,[V;2])>::new());
    let frame_at = |u: f64| -> (V,V,[V;2]) {
        let u = u.clamp(0.,1.);
        if let Some(&f) = frames.borrow().get(&u.to_bits()) { return f }
        let e = meet.project(guide.point(u));
        let d = cross(surfaces[0].gradient(e),surfaces[1].gradient(e));
        let t = if dot(d,guide.d2(u).1) < 0. { scale(unit(d),-1.) } else { unit(d) };
        let f = (e,t,legs_at(e,t));
        frames.borrow_mut().insert(u.to_bits(),f);
        f
    };
    // the flat's sum of distances, nothing on it, and its gradient
    let sum = |q: V| sides[0]*surfaces[0].implicit(q)/legs[1]+sides[1]*surfaces[1].implicit(q)/legs[0]-1.;
    let grad = |q: V| add(scale(surfaces[0].gradient(q),sides[0]/legs[1]),scale(surfaces[1].gradient(q),sides[1]/legs[0]));
    // (a place read once, each round of a fit's refining asking again for every site it has: #1979)
    let placed = std::cell::RefCell::new(std::collections::BTreeMap::<[u64;2],V>::new());
    let flat = |u: f64,v: f64| -> V {
        let (_,t,[pa,pb]) = frame_at(u);
        if v <= 0. { return pa }
        if v >= 1. { return pb }
        if chord { return crate::util::space::lerp(pa,pb,v) }
        let key = [u.to_bits(),v.to_bits()];
        if let Some(&q) = placed.borrow().get(&key) { return q }
        let across = unit(cross(t,sub(pb,pa)));
        let mut q = crate::util::space::lerp(pa,pb,v);
        let mut last = f64::INFINITY;
        for _ in 0..32 {
            // (each face's distance and its gradient off one foot)
            let [(da,ga),(db,gb)] = [surfaces[0].side(q),surfaces[1].side(q)];
            let f = sides[0]*da/legs[1]+sides[1]*db/legs[0]-1.;
            let g = dot(add(scale(ga,sides[0]/legs[1]),scale(gb,sides[1]/legs[0])),across);
            if g.abs() < 1e-300 { break }
            let step = f/g;
            q = sub(q,scale(across,step));
            // (settled: what a distance read by a foot's search is good to, a step that shrinks no
            // further is its rounding)
            let size = 1.+norm(q);
            if step.abs() <= 1e-15*size || step.abs() <= 1e-13*size && step.abs() >= 0.5*last { break }
            last = step.abs();
        }
        placed.borrow_mut().insert(key,q);
        q
    };
    // the flat no wider than each face: its leg on each face stays off the face's other edges
    let mut stands: f64 = 0.;
    for k in 0..2 {
        for i in 0..=64 {
            let (e,_,ps) = frame_at(i as f64/64.);
            let q = ps[k];
            stands = stands.max(distance(e,q));
            if chord { continue }
            if within_reach(&surfaces[1-k],q,legs[k],tol) { return Err(KernelError::failed(format!("the flat of {names} is wider than a face holds"))) }
            if (sum(q)).abs()/norm(grad(q)) > on_bar(tol) { return Err(KernelError::failed(format!("the flat of {names} leaves its face"))) }
        }
    }
    chord_status()?;
    // (**a chord's ruling runs between its faces**: straight from leg to leg, it goes through a face that
    // bulges into the section between them, where the flat of the distances bends round it)
    if chord {
        for (u,v) in (0..=64).flat_map(|i| (1..8).map(move |j| (i as f64/64.,j as f64/8.))) {
            let q = flat(u,v);
            if let Some(k) = (0..2).find(|&k| sides[k]*surfaces[k].implicit(q) < -on_bar(tol)) {
                return Err(KernelError::failed(format!("{what} is wider than a face holds: straight between its legs, it goes through `{}` at {q:.3?}",
                    b.faces()[sides_faces[k][0]].name)))
            }
        }
    }
    let bar = if chord { tol } else { tol.max(1e-7*b.size()) };
    let fitted = if chord {
        // Linear across the section makes every fitted ruling straight.
        fit_net_refined(&flat,3,1,64,1,CANAL_MOST,tol)
    } else {
        flat_on_sheet(&surfaces,sides,legs,&flat,&sum,tol)
            .or_else(|| fit_net_refined(&flat,3,3,64,4,CANAL_MOST,tol))
    };
    chord_status()?;
    let (net,net_err) = fitted.ok_or_else(|| KernelError::failed("the flat could not be fitted"))?;
    if net_err > bar { return Err(KernelError::failed(format!("the flat between {names} misses its fit by {net_err:e}"))); }
    let middle = frame_at(0.5).0;
    let reversed = [face_a.reversed,face_b.reversed];
    if ends.is_empty() {
        // winding round both strips: the second's leg split where it is seamed, as `roll`'s contact
        let split = if winding[0] && winding[1] {
            let s = &strips[1];
            Some(crossing(&|u| s.inverse(flat(u,1.))[0],s.inverse(seam_vertex(b,&chain,s))[0],periods_of(s)[0].unwrap_or(TAU),0.,1.)
                .ok_or_else(|| KernelError::failed(format!("the flat of {names}: its second leg never crosses its strip's seam")))?)
                .filter(|&u| u > 1e-9 && u < 1.-1e-9)
        } else { None };
        chord_status()?;
        let piece = build_with(b,&chain,&net,&strips,reversed,concave,tol,net_err,Some(middle),split,point)?;
        return Ok((piece,Some((guide.clone(),stands,Vec::new()))))
    }
    let trims: Vec<Trim> = ends.iter().map(|e| e.trim.clone()).collect();
    let section = |u: f64| { let (e,t,_) = frame_at(u); (e,t) };
    let corner = |u: f64| frame_at(u).0;
    let run = build_open(b,&chain,&net,&strips,&meet,&section,&corner,[ends[0].trim.vertex,ends[1].trim.vertex],reversed,concave,
        tol,net_err,Some(middle),&[],&[])?;
    chord_status()?;
    // (a traced meeting's fit stands up to `PAD` of a Boolean's tolerances off its two surfaces, so a
    // plane's cut is made to that part of the tolerance asked, whatever the cutting block's size)
    let plane_tol = (tol > 0.).then(|| Tol::new(tol/super::tolerant::PAD));
    Ok((trimmed_with(run,&trims,plane_tol)?,Some((guide.clone(),stands,trims))))
}

/// The lines of `s` a flat's fit is broken along (`flat_on_sheet`): where a sheet's curvature jumps,
/// and where a turned spline's third derivative does. The flat stands off the face along its normal,
/// a rate smoother less, so its own curvature jumps there.
fn flat_seams(s: &Surface,w: usize) -> Vec<f64> { seams_of(s,w,if matches!(s,Surface::Revolution(..)) { 3 } else { 2 }) }

/// How far, a fraction of the run's length in a sheet's parameter, a line the sheet's curvature jumps
/// along stands from an end's section for a flat to be fitted up to it (`flat_on_sheet`).
const SEAM_CLEAR: f64 = 1e-3;

/// **A flat against a sheet, fitted on the sheet's own parameters** (#904): `f(u, v)` is the flat
/// between `surfaces` along a run (`flat_run`), `u` along it and `v` from its leg on the first face to
/// its leg on the second, and `sum` its two distances' sum less one, nothing on it. A point of the flat
/// `d` from a face is a point of the face moved `d` along its normal: with a B-spline sheet on one side
/// and a face of closed form on the other, the flat's point over each of the sheet's is where the
/// other's distance says, no foot sought on the sheet. Where the sheet's curvature jumps, across a knot
/// line (`Net::curvature_seams`: a swept cut's sheet has one at every span), the flat's jumps over that
/// line, which leans across the sections where the sheet's lines lean across the run: a cubic across it
/// follows it only by halving without end. So the net is fitted piece by piece between the lines, its
/// stations the sheet's own parameter along the run, and joined at them. The end rows are `f`'s, in the
/// planes of their sections (what stands between them across the sheet carried out over the end's
/// piece). The net and how far it misses; none where the faces are not so, no line is crossed, lines of
/// both parameters are, the run turns back over the sheet, or the fit does not reach `tol`. A turned
/// spline is such a sheet over its own turn and profile, the lines its profile's knots turned.
fn flat_on_sheet(surfaces: &[Surface;2],sides: [f64;2],legs: [f64;2],f: &dyn Fn(f64,f64) -> V,sum: &dyn Fn(V) -> f64,tol: f64)
    -> Option<(Net,f64)> {
    use std::{cell::RefCell,collections::BTreeMap};
    let k = match [0,1].map(|k| sheet_domain(&surfaces[k]).is_some()) { [true,false] => 0,[false,true] => 1,_ => return None };
    let d1 = |uv: Uv| -> (V,V,V) { match &surfaces[k] {
        Surface::BSpline(_,n) => { let [x,xu,xv,..] = n.d2_continued(uv[0],uv[1]); (x,xu,xv) }
        s => s.d1(uv),
    } };
    // (a turned surface's angle read on from one place to the next across its start)
    let periods = [surfaces[k].periods()[0],None];
    let other = &surfaces[1-k];
    if !analytic(other) { return None }
    // the run's way over the sheet: its foot at both legs at stations along it
    const STEPS: usize = 256;
    let foot = |u: f64,v: f64| surfaces[k].inverse(f(u,v));
    let mut feet: Vec<[Uv;2]> = (0..=STEPS).map(|i| { let u = i as f64/STEPS as f64; [foot(u,0.),foot(u,1.)] }).collect();
    let mut last = feet[0][0];
    for uv in feet.iter_mut().flatten() { *uv = unwrap(*uv,last,periods); last = *uv; }
    let crossed = |w: usize| -> Vec<f64> {
        let (lo,hi) = feet.iter().flatten().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),p| (l.min(p[w]),h.max(p[w])));
        flat_seams(&surfaces[k],w).into_iter().filter(|&x| x > lo && x < hi).collect()
    };
    // (the lines all of one parameter, `w`, which rises or falls along the run)
    let (w,mut lines) = match [crossed(0),crossed(1)] {
        [a,b] if b.is_empty() && !a.is_empty() => (0,a),
        [a,b] if a.is_empty() && !b.is_empty() => (1,b),
        _ => return None,
    };
    let rises = feet[STEPS][0][w] > feet[0][0][w];
    let way = if rises { 1. } else { -1. };
    if feet.windows(2).any(|p| (0..2).any(|v| !(way*(p[1][v][w]-p[0][v][w]) > 0.))) { return None }
    if !rises { lines.reverse(); }
    // (a line an end's section leans across, where the run had no room to go on past it, is left to the
    // piece there, whose fit then says whether it holds)
    let ends = [&feet[0],&feet[STEPS]].map(|p| { let (a,b) = (way*p[0][w],way*p[1][w]); [a.min(b),a.max(b)] });
    let gap = SEAM_CLEAR*(ends[1][0]-ends[0][1]);
    lines.retain(|&x| way*x > ends[0][1]+gap && way*x < ends[1][0]-gap);
    if lines.is_empty() { return None }
    // the sheet's point at `(s, c)`, `s` along the run and `c` across it, and its unit normal
    let at = |s: f64,c: f64| -> (V,V) {
        let uv = if w == 0 { [s,c] } else { [c,s] };
        let (x,xu,xv) = d1(uv);
        (x,unit(cross(xu,xv)))
    };
    let (q,_) = at(lines[0],feet[STEPS/2][0][1-w]);
    // (which way of that normal the region lies)
    let turn = {
        let (_,xu,xv) = surfaces[k].d1(surfaces[k].inverse(q));
        if dot(surfaces[k].gradient(q),cross(xu,xv))*sides[k] > 0. { 1. } else { -1. }
    };
    // the point `d` over the sheet's, and its distances' sum less one: nothing on the flat
    let (reach,rise) = (legs[1-k],legs[k]);
    let over = |s: f64,c: f64,d: f64| -> (V,f64) {
        let (x,n) = at(s,c);
        let p = add(x,scale(n,turn*d));
        (p,sides[1-k]*other.implicit(p)/rise+d/reach-1.)
    };
    // a root of `g` by the secant method from `x`, to rounding
    let secant = |g: &dyn Fn(f64) -> f64,x: f64,h: f64| -> Option<f64> {
        let (mut a,mut z) = (x,x+h);
        let (mut ga,mut gz) = (g(a),g(z));
        for _ in 0..64 {
            if gz == 0. || gz == ga { break }
            (a,ga,z) = (z,gz,z-gz*(z-a)/(gz-ga));
            gz = g(z);
            if (z-a).abs() <= 1e-15*(1.+z.abs()) { break }
        }
        (gz.abs() <= 1e-12).then_some(z)
    };
    // where across the sheet each leg stands at `s`: on the sheet (`d` nothing) and on the other face
    let leg = |s: f64| -> Option<[f64;2]> {
        let i = feet.partition_point(|p| way*(p[0][w]-s) < 0.).clamp(1,STEPS);
        let mut out = [0.;2];
        for v in 0..2 {
            let guess = feet[i][v][1-w];
            let d = if v == k { 0. } else { reach };
            let h = 1e-3*(feet[i][0][1-w]-feet[i][1][1-w]);
            out[v] = secant(&|c| over(s,c,d).1,guess,h)?;
        }
        Some(out)
    };
    let legs_at: RefCell<BTreeMap<u64,Option<[f64;2]>>> = RefCell::default();
    let across_at = |s: f64,v: f64| -> Option<f64> {
        let [a,b] = (*legs_at.borrow_mut().entry(s.to_bits()).or_insert_with(|| leg(s)))?;
        Some(a+(b-a)*v)
    };
    let point = |s: f64,v: f64,aside: f64| -> Option<V> {
        let c = across_at(s,v)?+aside;
        let share = if k == 0 { v } else { 1.-v };
        let d = if share == 0. { 0. } else if share == 1. { reach } else { secant(&|d| over(s,c,d).1,share*reach,1e-3*reach)? };
        Some(over(s,c,d).0)
    };
    // a point's foot on the sheet to rounding: `inverse`'s is as near as its distance can tell, which
    // moves by the square of the foot's own error, and a row's stations are to be smooth
    let settled = |q: V| -> Uv {
        let mut uv = surfaces[k].inverse(q);
        for _ in 0..64 {
            let (x,xu,xv) = d1(uv);
            let (off,uu,uv_,vv) = (sub(q,x),dot(xu,xu),dot(xu,xv),dot(xv,xv));
            let (a,b,det) = (dot(off,xu),dot(off,xv),uu*vv-uv_*uv_);
            if !(det > 0.) { break }
            let step = [(vv*a-uv_*b)/det,(uu*b-uv_*a)/det];
            uv = [uv[0]+step[0],uv[1]+step[1]];
            if step[0].abs().max(step[1].abs()) <= 1e-15*(1.+uv[0].abs().max(uv[1].abs())) { break }
        }
        uv
    };
    let count = lines.len()+1;
    // (a turned surface's lines are few and far apart, and the run bends between them)
    let most = if periods[0].is_some() { 1024 } else { 64 };
    const MOST_ACROSS: usize = 64;
    let mut across = 4;
    'finer: while across <= MOST_ACROSS {
        let tv: Vec<f64> = (0..=across).map(|j| j as f64/across as f64).collect();
        // an end's row: the parameter of the sheet its section stands over at each `v`, how far aside of
        // the row's own station across the sheet it stands there, and the point
        let end: [RefCell<BTreeMap<u64,(f64,f64,V)>>;2] = Default::default();
        let row = |j: usize,v: f64| *end[j].borrow_mut().entry(v.to_bits()).or_insert_with(|| {
            let q = f(j as f64,v);
            let uv = settled(q);
            (uv[w],across_at(uv[w],v).map_or(0.,|c| unwrap(uv,[c;2],periods)[1-w]-c),q)
        });
        let (mut out,mut worst,mut along): (Option<Net>,f64,f64) = (None,0.,0.);
        for i in 0..count {
            let failed = std::cell::Cell::new(false);
            let g = |t: f64,v: f64| -> V {
                if i == 0 && t <= 0. { return row(0,v).2 }
                if i+1 == count && t >= 1. { return row(1,v).2 }
                let (a,first) = if i == 0 { let x = row(0,v); (x.0,x.1) } else { (lines[i-1],0.) };
                let (z,last) = if i+1 == count { let x = row(1,v); (x.0,x.1) } else { (lines[i],0.) };
                point(if t >= 1. { z } else { a+(z-a)*t },v,first*(1.-t)+last*t).unwrap_or_else(|| { failed.set(true); [0.;3] })
            };
            let fit = |ts: &[f64]| super::nurbs::net_through(&g,3,3,ts,&tv).map(|(n,e,ev)| ((n,ev),e));
            let ((piece,ev),_,eu) = super::nurbs::fit_refined(3,most,tol,fit)?;
            if failed.get() || eu > tol { return None }
            (worst,along) = (worst.max(eu),along.max(ev));
            if along > tol { across *= 2; continue 'finer }
            let us = piece.uknots.iter().map(|&t| if t >= 1. { (i+1) as f64/count as f64 } else { (i as f64+t)/count as f64 }).collect();
            let vs = piece.vknots.clone();
            let piece = piece.with_knots(us,vs);
            out = Some(match out { None => piece,Some(o) => { let near = 1e-9*(1.+norm(piece.poles[0][0])); o.joined_u(&piece,near)? } });
        }
        let net = out?;
        // held to the flat as its two faces' distances give it, apart from the sheet's parameters
        let off = (0..=64).flat_map(|i| (0..=4).map(move |j| (i as f64/64.,j as f64/4.)))
            .map(|(u,v)| sum(net.point(u,v)).abs()*legs[0].max(legs[1])).fold(0.,f64::max);
        return (off <= 10.*tol).then_some((net,worst.max(along)))
    }
    None
}

/// **A chamfer's leg** on a face: for a chord, found in each normal section
/// (`chord_contact`). For the opposite distance, where the face meets the other surface offset
/// by the leg toward the region, a set like any other — a curve, the two surfaces' meeting
/// (`Along`); or, where that offset closes onto what its surface is drawn about (`Offset`: a
/// cylinder's axis, a sphere's centre, the leg as wide as the surface's radius), the point where
/// that crosses the face's surface (`At`). There the face shrinks to the point: every section of
/// the flat ends at it, and the flat closes onto it as a cone onto its apex.
enum Leg { Along(super::geom::Traced),At(V),Chord }

impl Leg {
    /// The leg on `on`: where it meets `off` offset by `d` (`Surface::parallel`: in closed form, or a
    /// sheet's offset, a swept spline's or ellipse's among them, read by its signed distance), the
    /// crossing nearest the edge's middle `p` within `reach` of the boundary's `bounds`; refused (as
    /// `what`) where no point stands that far off `off`, or where what its offset closes onto misses
    /// `on` or lies in it.
    #[allow(clippy::too_many_arguments)]
    fn of(on: &Surface,off: &Surface,d: f64,bounds: (V,V),p: V,reach: f64,tol: f64,what: &str) -> Result<Leg,KernelError> {
        match off.parallel(d,tol) {
            Some(Offset::Surface(s)) => Ok(Leg::Along(super::geom::Traced::new(on.clone(),s,Vec::new(),false))),
            Some(Offset::Curve(c)) => match nearest_crossing(&c,on,tol,bounds,reach,p)? {
                None => Err(KernelError::failed(format!("{what} shrinks the {} to what the {} closes onto, which lies in it: no one point \
                    ends its sections",on.kind(),off.kind()))),
                Some(q) => q.map(Leg::At).ok_or_else(|| KernelError::failed(format!("{what}: the {} offset by its leg closes onto a curve the \
                    {} never crosses",off.kind(),on.kind()))),
            },
            Some(Offset::Point(q)) if on.implicit(q).abs() <= 1e3*tol => Ok(Leg::At(q)),
            Some(Offset::Point(q)) => Err(KernelError::failed(format!("{what}: the {} offset by its leg closes onto its centre {q:.3?}, off the \
                {}",off.kind(),on.kind()))),
            None => Err(KernelError::failed(format!("{what} is wider than a face holds"))),
        }
    }
}

/// Intersect the support with the sphere of radius `length` around the root
/// and the section plane. Start on the side of the support that bounds this
/// chamfer, using the projected tangent `w` as the initial chord direction.
fn chord_contact(surface: &Surface,e: V,t: V,w: V,length: f64,tol: f64) -> Option<V> {
    let sphere = Surface::Sphere(Frame::new(e,t,w),length);
    let meeting = super::geom::Traced::new(surface.clone(),sphere,Vec::new(),false);
    let q = crossing_plane(&meeting,e,t,add(e,scale(w,length)));
    let chord = sub(q,e);
    (dot(chord,w) > 0. && dot(chord,t).abs() <= tol && (norm(chord)-length).abs() <= tol
        && surface.implicit(q).abs() <= tol).then_some(q)
}

/// Where the curve `c` (over its period where it closes) crosses `s` within `grow` of the box
/// `bx`, the crossing nearest `near`: none where it never does, and `None` where it lies along
/// `s` — a standing ball's centre, a leg shrunk to a point; the refusal where the reading was not
/// proved (#814).
fn nearest_crossing(c: &Curve,s: &Surface,tol: f64,bx: (V,V),grow: f64,near: V) -> Result<Option<Option<V>>,KernelError> {
    let span = c.period().map_or([f64::NEG_INFINITY,f64::INFINITY],|pd| [0.,pd]);
    match super::query::curve_surface_within(c,span,s,Tol::new(tol),bx,grow) {
        super::query::Meets::Along => Ok(None),
        super::query::Meets::At(roots) => Ok(Some(roots.into_iter().map(|(t,_)| c.point(t))
            .min_by(|x,y| distance(*x,near).total_cmp(&distance(*y,near))))),
        super::query::Meets::Refused(r) => Err(r.into()),
    }
}

/// The axis two surfaces are both turned about with straight meridians, if they are — cylinders
/// and cones about one line, a plane square to it (two planes have none) — as a point on it and
/// its way (`ssi::meridian`).
fn coaxial(surfaces: &[Surface;2],tol: f64) -> Option<(V,V)> {
    use super::ssi::{meridian,Meridian};
    let (o,z) = surfaces.iter().find_map(|s| match *s { Surface::Cylinder(f,_) | Surface::Cone(f,_,_) => Some((f.o,f.z)),_ => None })?;
    surfaces.iter().all(|s| matches!(meridian(s,o,z,Tol::new(tol)),Some(Meridian::Level(_) | Meridian::Line {..}))).then_some((o,z))
}

/// Where a run of `b`'s edges `chain` between the faces `sides_faces` ends, at its vertex `v`: the
/// other faces there, each cutting the run off (`Trim`: a plane, or a cylinder's, a cone's or a
/// sphere's solid, kept on the side the run lies on; for any other face, where the run is not
/// `concave`, the plane past it, `past_face`) — or, where it goes on smoothly from face `k`
/// (`m[k]` the way from face `k` toward the region there), what `section(k, face, leaving)` cuts
/// it at; the face `mitre` names, where the run turns at a shallow crease into it, the mitre's
/// cut (`mitre_at`) — or the run is refused, naming why.
#[allow(clippy::too_many_arguments)]
fn end_at(b: &Brep,by: &[Vec<usize>],sides_faces: &[Vec<usize>;2],chain: &[usize],v: u32,m: [V;2],tol: f64,
    names: &str,size: f64,ball: bool,concave: bool,section: &dyn Fn(usize,usize,V) -> Result<Cut,KernelError>,mitre: Option<(usize,Cut)>)
    -> Result<(Trim,Vec<usize>),KernelError> {
    let names = || names.to_string();
    let p = b.vertices()[v as usize].p;
    let sides: Vec<usize> = sides_faces.iter().flatten().copied().collect();
    let faces: Vec<usize> = others_at(b,by,&sides,v);
    if faces.is_empty() { return Err(KernelError::failed(format!("the run of {} ends where nothing meets it",names()))) }
    // the run's way leaving the vertex, along its edge
    let e = &b.edges()[*chain.iter().find(|&&e| b.edges()[e].v.contains(&VertexId(v))).unwrap()];
    let EdgeCurve::Curve(c) = &e.curve else { return Err(KernelError::failed(format!("{} meet at a point",names()))) };
    let leaving = if e.v[0] == VertexId(v) { unit(c.tangent(e.t[0])) } else { scale(unit(c.tangent(e.t[1])),-1.) };
    // the two faces' own other pieces alone, meeting the run at an angle: a drafted side crossing
    // its parting plane (#245), where the run turns and the canal each side would meet the other's
    // in a mitre
    let along = |g: usize| goes_on(b,g,p,m);
    // (a body's faces may have no names: two of those are not one face's pieces for it)
    let side_named = |g: usize| !b.faces()[g].name.is_empty() && sides_faces.iter().flatten().any(|&s| b.faces()[s].name.is(&b.faces()[g].name));
    let turning: Vec<usize> = faces.iter().copied().filter(|&g| !along(g)).collect();
    if !turning.is_empty() && turning.iter().all(|&g| side_named(g)) {
        return Err(KernelError::failed(format!("the fillet of {} turns where each face's pieces meet (as a drafted side's do at its parting \
            plane): two canals meeting in a mitre are rung 3",names())));
    }
    // each surface the faces there lie on, once: a plane, or a curved face's solid
    let mut cuts: Vec<Cut> = Vec::new();
    for &f in &faces {
        let n = unit(b.faces()[f].surface.gradient(p));
        // a face one side runs on into smoothly (a chain of traced and straight edges): the run
        // ends at the section the caller makes there, the next piece taking on from it
        if let Some(k) = (0..2).find(|&k| tangent(m[k],n)) {
            let cut = section(k,f,leaving)?;
            if !cuts.iter().any(|c| c.same(&cut,tol)) { cuts.push(cut); }
            continue;
        }
        let cut = match &mitre { Some((g,cut)) if *g == f => cut.clone(),_ => cut_by(b,f,p,leaving,concave,size,tol,&names())? };
        if !cuts.iter().any(|k| k.same(&cut,tol)) { cuts.push(cut); }
    }
    // **an end of several faces** (#994, `beyond_end`): past an end face shorter than the section,
    // each face beyond it facing on past the end cuts the run off too, kept on its material's side
    let mut beyond: Vec<usize> = Vec::new();
    for (g,w) in beyond_end(b,by,&sides,v,m,leaving,size,ball) {
        let (face,q) = (&b.faces()[g],b.vertices()[w as usize].p);
        let out = face.outward_gradient(q);
        let cut = match face.surface {
            Surface::Plane(_) => Cut::Plane {o:q,keep:scale(unit(out),-1.)},
            _ => Cut::Solid {surface:face.surface.clone(),inside:!face.reversed},
        };
        if !cuts.iter().any(|c| c.same(&cut,tol)) { cuts.push(cut); }
        beyond.push(g);
    }
    let faces = faces.into_iter().chain(beyond).collect();
    Ok((Trim {vertex:v,o:p,cuts},faces))
}

/// What face `f` of `b`, through `p`, cuts a run off by where the run leaves `p` along `leaving`:
/// its plane's half-space, or the solid its curved surface bounds (the surfaces `cuts_off` lists),
/// the run kept on its side; for a face no closed form bounds, the sheet itself where its net runs
/// on past its edges (`Surface::sheet_net`), and otherwise, where the run is convex (`concave`
/// false), the plane past it (`past_face`) — or the run is refused, naming why (`names` the run's
/// two faces).
#[allow(clippy::too_many_arguments)]
fn cut_by(b: &Brep,f: usize,p: V,leaving: V,concave: bool,reach: f64,tol: f64,names: &str) -> Result<Cut,KernelError> {
    let face = &b.faces()[f];
    let s = dot(leaving,unit(face.surface.gradient(p)));
    if s.abs() < MIN_TURN.dsin() {
        return Err(KernelError::failed(format!("the fillet of {names} meets `{}` along it",face.name)));
    }
    Ok(match face.surface {
        Surface::Plane(fr) => Cut::Plane {o:p,keep:if dot(leaving,fr.z) > 0. { fr.z } else { scale(fr.z,-1.) }},
        _ if cuts_off(&face.surface) => Cut::Solid {surface:face.surface.clone(),inside:s < 0.},
        // (cut off by the sheet itself, which its net reaches past the piece either way: a concave
        // run's piece is added, so it may not run past the face, and a convex one's is where the
        // round's own set ends)
        _ if face.surface.sheet_net().is_some() => Cut::Sheet {surface:face.surface.clone(),
            keep:if dot(leaving,sheet_normal(&face.surface,p)) > 0. { 1. } else { -1. }},
        _ if !concave => past_face(&face.surface,p,leaving,reach,tol),
        _ => return Err(KernelError::failed(format!("the fillet of {names} runs out onto `{}` ({}), which cuts nothing off yet",face.name,
            face.surface.kind()))),
    })
}

/// The unit normal `S_u × S_v` of the sheet `s` at the foot of `p`: the side `Cut::Sheet` reads.
fn sheet_normal(s: &Surface,p: V) -> V { let (_,su,sv) = s.d1(s.inverse(p)); unit(cross(su,sv)) }

/// **The plane past a face no closed form bounds** (#1154 item 1), where a convex run ends on it at
/// `p`: square to the face's normal there, moved off the run (`leaving` the way into it) until the
/// face's surface within `3 reach` of `p` lies on the run's side, and a tenth of `reach` further.
/// A convex run's piece is taken away, and only what of it lies in the body counts: carried on
/// past the face into what lies beyond it, nothing of the body, and cut off there, the Boolean
/// that takes it away cuts it off at the face itself, exactly. (A concave run's piece is added, so
/// it may not run past the face, and is refused.)
fn past_face(s: &Surface,p: V,leaving: V,reach: f64,tol: f64) -> Cut {
    let n = unit(s.gradient(p));
    let keep = if dot(leaving,n) > 0. { n } else { scale(n,-1.) };
    // two ways square to the normal, and the surface's points over a disc of them about `p`
    let a = unit(cross(keep,if keep[0].abs() < 0.9 { [1.,0.,0.] } else { [0.,1.,0.] }));
    let c = cross(keep,a);
    let mut behind: f64 = 0.;
    for i in 1..=8 {
        for j in 0..24 {
            let (w,t) = (3.*reach*i as f64/8.,std::f64::consts::TAU*j as f64/24.);
            let x = add(p,add(scale(a,w*t.dcos()),scale(c,w*t.dsin())));
            let q = s.point(s.inverse(x));
            if distance(q,x) <= 3.*reach { behind = behind.max(-dot(sub(q,p),keep)); }
        }
    }
    Cut::Plane {o:sub(p,scale(keep,behind+0.1*reach+tol)),keep}
}

/// **Whether a face beyond a run's end face cuts the run off** (#994): a face reached from the end
/// face along the edges it makes with the run's faces cuts the run off where it faces on past the
/// end as an end face does — its outward normal `out` turned more than `MIN_TURN` from square to
/// the run, the way off the end (`leaving` is the way into the run). One lying alongside the run
/// (a slope over a sliver of a vane's toe, along the toe's foot) is no end of it but the face beyond
/// the one it rolls on, which must hold the ball (`holds_ball`, the lowering's `held`).
fn faces_on(out: V,leaving: V) -> bool { dot(unit(out),leaving) < -MIN_TURN.dsin() }

/// **The faces at vertex `v` of `b` besides `sides`**, each once, in order: `by[e]` the faces edge
/// `e` bounds.
pub fn others_at(b: &Brep,by: &[Vec<usize>],sides: &[usize],v: u32) -> Vec<usize> {
    b.edges().iter().enumerate().filter(|(_,ed)| ed.v.contains(&VertexId(v))).flat_map(|(e,_)| by[e].iter().copied())
        .filter(|f| !sides.contains(f)).collect::<std::collections::BTreeSet<_>>().into_iter().collect()
}

/// **Whether face `g` of `b` goes on from a side of a run at `p`**: its normal there one with
/// either side's, `m[k]` (`tangent`) — a face going on tangent from a side, or back to back with
/// one; any other face at a run's end cuts across it (`end_at`, `dome`'s `dome_cut`).  The field
/// reads a rolled run's ends and a standing ball's by this test (`BodyFaces::cutting`), so the
/// two agree on which end is cut off.
pub fn goes_on(b: &Brep,g: usize,p: V,m: [V;2]) -> bool {
    let n = unit(b.faces()[g].surface.gradient(p));
    (0..2).any(|k| tangent(m[k],n))
}

/// **Which way faces `f` and `g` of `b` fold along their edge `e` at `q`**: the way into `f` from it
/// along `g`'s outward normal, under nought where the edge is convex and over it where reflex.
/// None where the edge bounds either more than once, or not at all.
fn fold(b: &Brep,e: usize,q: V,f: usize,g: usize) -> Option<f64> {
    way_in(b,e,q,f).map(|w| dot(w,unit(b.faces()[g].outward_gradient(q))))
}

/// The way into face `f` from its edge `e` at the point `q` of it: on the left of the face's use of it.
fn way_in(b: &Brep,e: usize,q: V,f: usize) -> Option<V> {
    let EdgeCurve::Curve(c) = &b.edges()[e].curve else { return None };
    let mut on = b.faces()[f].loops.iter().flatten().filter(|c| c.edge.index() == e);
    let (Some(used),None) = (on.next(),on.next()) else { return None };
    let t = unit(c.tangent(c.inverse(q)));
    let n = unit(b.faces()[f].outward_gradient(q));
    Some(unit(cross(n,if used.reversed { scale(t,-1.) } else { t })))
}

/// **Where a ball held by a wall's rim touches it** (#1931): of the edges `rims`, each with the ends its
/// curve is read on past (`rim_runs_on`), the one nearest `p`, its point nearest `p` and the curve's
/// tangent there.  The roll's own reading of a lip (`overrun`), for the field to read the ball by.
pub fn rim_foot(b: &Brep,rims: &[(usize,[bool;2])],p: V) -> Option<(usize,V,V)> {
    let edges: Vec<overrun::LipEdge> = rims.iter().map(|&(e,on)| overrun::LipEdge {e,into:usize::MAX,on}).collect();
    overrun::foot(b,&edges,p,true).map(|(i,q,t)| (edges[i].e,q,t))
}

/// At which of its ends the roll reads the curve of edge `e`, a wall's rim, on past it: where a face of
/// `ending`, which the run ends at, cuts it off.
pub fn rim_runs_on(b: &Brep,e: usize,ending: &[usize]) -> [bool;2] { overrun::runs_on(b,e,ending) }

/// **Where a fill's own edge runs out while an edge still holds its ball** (#1969): at the end `v` of the
/// concave run of edges `run` (`by` the faces beside each edge of the body), the wall whose edge holds the
/// ball of `r` there and the face beyond that edge, which the ball goes on over: that face ends the run no
/// more, and holds the ball in the wall's place. None where the run ends at `v` as its faces there cut it.
pub fn runs_out(b: &Brep,by: &[Vec<usize>],run: &[usize],v: u32,r: f64,tol: f64) -> Option<[usize;2]> {
    overrun::runs_out(b,by,run,v,r,tol).map(|(f,g)| [f,g])
}

/// Whether a ball about `c` outside both `faces`, the nearest point `q` of a rim between them (its tangent
/// there `t`, `rim_foot`), rests on that rim: where it stands over the second instead, it touches that face.
pub fn rim_rests(b: &Brep,faces: [usize;2],(q,t): (V,V),c: V) -> bool { overrun::rests(b,faces,(q,t),c) }

/// **The faces beyond a run's end** (#994): of a run between the faces `sides` ending at vertex
/// `v` (`m` its two sides' normals there, `leaving` its way into the run from `v`, `by[e]` the faces
/// edge `e` bounds), its end faces are those at `v` besides the sides that go on from neither
/// (`goes_on`). Each edge an end face makes with a side, no longer than `size` (the section's: past
/// an end face as long the faces beyond its far end stand out of the section's reach — a hub's
/// side a rounded arm ends on), from a vertex of the end reached so far, is followed to its other
/// vertex, and every face there besides the sides that faces on past the end (`faces_on`), and
/// that a closed form reads (`cuts_off`), ends the run too — a slope over a sliver a cut left at a
/// vane's toe — holding the run on its material's side, behind it; but none that meets a side of a
/// convex run at a reflex edge, where the material goes on past the side and the ball rolls on
/// against the edge (`overrun`'s lip: a boss over the end of a wall's foot, #952), nor, of a concave run
/// a `ball` fills, one that meets a side at a convex edge, where the side ends with nothing beyond and the
/// ball is held by that edge (a wall's top coming down under its touch, #1931; a flat is cut off by it).  Each such face,
/// with the vertex it was reached at, in the order met.  One rule for the construction (`end_at`'s
/// cuts) and the field (`BodyFaces::end_faces`), so the two cannot disagree on which faces end a run.
pub fn beyond_end(b: &Brep,by: &[Vec<usize>],sides: &[usize],v: u32,m: [V;2],leaving: V,size: f64,ball: bool)
    -> Vec<(usize,u32)> {
    let p = b.vertices()[v as usize].p;
    // (a convex run is a ball's inside the material: across a reflex edge of a side the material
    // goes on, and the ball with it)
    let folds_at = |w: VertexId,f: &dyn Fn(usize) -> bool,g: &dyn Fn(usize) -> bool| {
        let q = b.vertices()[w.index()].p;
        (0..b.edges().len()).filter(|&e| b.edges()[e].v.contains(&w)).find_map(|e| {
            let (&x,&y) = (by[e].iter().find(|&&x| f(x))?,by[e].iter().rev().find(|&&y| g(y))?);
            if x == y { None } else { fold(b,e,q,x,y).filter(|d| d.abs() > MIN_TURN.dsin()) }
        })
    };
    let side = |f: usize| sides.contains(&f);
    let convex = folds_at(VertexId(v),&side,&side).is_some_and(|d| d < 0.);
    let mut ending: Vec<usize> = others_at(b,by,sides,v).into_iter().filter(|&f| !goes_on(b,f,p,m)).collect();
    let (mut reached,mut beyond): (Vec<VertexId>,Vec<(usize,u32)>) = (vec![VertexId(v)],Vec::new());
    let mut k = 0;
    while k < ending.len() {
        let f = ending[k];
        k += 1;
        // (its own edges, in order)
        let own: std::collections::BTreeSet<usize> =
            b.faces()[f].loops.iter().flatten().map(|c| c.edge.index()).collect();
        for e in own {
            let [x,y] = b.edges()[e].v;
            if !by[e].iter().any(|g| sides.contains(g)) { continue }
            let w = match (reached.contains(&x),reached.contains(&y)) { (true,false) => y,(false,true) => x,_ => continue };
            if distance(b.vertices()[x.index()].p,b.vertices()[y.index()].p) > size { continue }
            let q = b.vertices()[w.index()].p;
            reached.push(w);
            for g in others_at(b,by,sides,w.raw()) {
                let face = &b.faces()[g];
                let out = face.outward_gradient(q);
                if ending.contains(&g) || !faces_on(out,leaving) || !cuts_off(&face.surface) { continue }
                let lip = |f: usize| f == g;
                if convex && folds_at(w,&side,&lip).is_some_and(|d| d > 0.) { continue }
                // (but where the end before it, a slot's round end narrower than the ball, holds no whole
                // section of it, the run ends on both: the slot's side cuts it off too)
                let whole = match b.faces()[f].surface {
                    Surface::Cylinder(_,r) | Surface::Sphere(_,r) => r > size,
                    _ => true,
                };
                if ball && !convex && whole && folds_at(w,&side,&lip).is_some_and(|d| d < 0.) { continue }
                ending.push(g);
                beyond.push((g,w.raw()));
            }
        }
    }
    beyond
}

/// **Whether faces `f` and `g` of `b` lie on one surface the same way out** (#994): their surfaces
/// one by the rule a Boolean joins faces into one surface by (`tolerant::one_surface`, over the
/// faces' boxes; two of two kinds, the same to `tol`, `ssi::same`) and their outward normals one
/// where `f` lies — a face split at its seam, a plate's top in the pieces a union of its operands
/// leaves it, each its own face of the one surface, keeping its own operand's surface, which may
/// lean off the others' within the reach.  What a ball rolls on (`meeting`'s sides) and what the
/// field reads as one surface (`BodyFaces::same_surface`) are this.
pub fn one_surface(b: &Brep,f: usize,g: usize,tol: f64) -> bool {
    let (a,c) = (&b.faces()[f],&b.faces()[g]);
    if f == g { return true }
    let one = if a.surface.kind() == c.surface.kind() {
        super::tolerant::one_surface(&a.surface,super::flush::face_box(b,a),&c.surface,super::flush::face_box(b,c),Tol::new(tol))
    } else { super::ssi::same(&a.surface,&c.surface,tol) };
    if !one { return false }
    // (a point of `f`: its first edge's middle, else its surface's origin of parameters)
    let at = a.loops.iter().flatten().find_map(|co| match &b.edges()[co.edge.index()] {
        ed @ super::topo::Edge { curve: EdgeCurve::Curve(cv),.. } => Some(cv.point(0.5*(ed.t[0]+ed.t[1]))),
        _ => None,
    }).unwrap_or_else(|| a.surface.point([0.,0.]));
    dot(a.outward_gradient(at),c.outward_gradient(at)) > 0.
}

/// **Whether two unit normals `n` and `m` are one either way**, `1 - |n·m|` within 1e-9: the test
/// `goes_on` reads at a run's end, and `dome` the face going on from its side `k` by.
fn tangent(n: V,m: V) -> bool { 1.-dot(n,m).abs() <= 1e-9 }

/// Whether a face on `s` cuts a run off by a solid it bounds (`faces_on`): a plane's half-space, or
/// a cylinder's, a cone's or a sphere's solid (an affine image's too). A sheet or any other
/// surface read by no closed form bounds none: a convex run ending on it is cut off by the plane
/// past it (`past_face`), and a concave run is refused.
fn cuts_off(s: &Surface) -> bool {
    matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Affine(..))
}

/// Whether `contact` (where a ball or a flat meets the side `side` of a run, in the section through
/// its vertex `v`) stands on the seam at `v` between that side and the face `going` on from it
/// tangent: else the contact crosses the seam in another section than the edge does, and no one
/// section joins the run to the piece going on from it (#218's 7).
#[allow(clippy::too_many_arguments)]
fn seam_aligned(b: &Brep,uses: &[Vec<(usize,usize,usize)>],side: &[usize],going: usize,v: u32,contact: V,tol: f64,names: &str)
    -> Result<(),KernelError> {
    let seams: Vec<usize> = (0..b.edges().len()).filter(|&e| b.edges()[e].v.contains(&VertexId(v))
        && uses[e].iter().any(|u| u.0 == going) && uses[e].iter().any(|u| side.contains(&u.0))).collect();
    let off = seams.iter().filter_map(|&e| match &b.edges()[e].curve {
        EdgeCurve::Curve(c) => Some(distance(c.point(c.inverse(contact)),contact)),
        EdgeCurve::Degenerate => None,
    }).fold(f64::INFINITY,f64::min);
    if off <= on_bar(tol) { return Ok(()) }
    Err(KernelError::failed(format!("the fillet of {names} runs on smoothly into `{}`, but its contact crosses their seam in another section than \
        its edge does ({off:.2e} off it there): no one section joins the run to the piece going on",b.faces()[going].name)))
}

/// The phase a run is refused in where its ball turns back over the face that cuts it off
/// (`smooth::turned_back`): what the face is the cause of, however the body's other faces are named.
pub const PAST_END: &str = "rolling past a run's end";

/// **The section of a ball over a tangent seam** at vertex `v`, where face `f` goes on from side
/// `k` (`side` its faces): the plane square to the ball's arc through its centre, the run kept the
/// way it `leaving`s the vertex, within `4 r` of the centre — the ball `(c, e, r)`, its centre, the
/// directions to its contacts and its radius. Its contact with the side going on must stand on the
/// seam too, or no one section joins the run to the next (`seam_aligned`).
#[allow(clippy::too_many_arguments)]
fn ball_section(b: &Brep,uses: &[Vec<(usize,usize,usize)>],side: &[usize],f: usize,v: u32,(c,e,r): (V,[V;2],f64),
    k: usize,leaving: V,tol: f64,names: &str) -> Result<Cut,KernelError> {
    let n = unit(cross(e[0],e[1]));
    let keep = if dot(n,leaving) < 0. { scale(n,-1.) } else { n };
    seam_aligned(b,uses,side,f,v,add(c,scale(e[k],r)),tol,names)?;
    Ok(Cut::Section {o:c,keep,reach:4.*r})
}

/// What cuts a run off where it ends (#218's 7): a plane through `o`, the run kept on the side
/// `keep` points to; or the solid a curved face's surface bounds (a cylinder, a cone or a sphere),
/// the run kept within it (`inside`) or outside it; or a sheet no closed form bounds, the run kept
/// on the side `keep` (a sign) of its normal `S_u × S_v` (`build::kept_by_sheet`).
#[derive(Clone,Debug)]
pub enum Cut {
    Plane { o: V,keep: V },
    Solid { surface: Surface,inside: bool },
    /// Where a face goes on tangent from one the run lies on (a tangent chain): the section of the
    /// ball over the vertex, through `o`, the run kept on the side `keep` points to within `reach`
    /// of it — the next piece takes on from there (#218's 7).
    Section { o: V,keep: V,reach: f64 },
    Sheet { surface: Surface,keep: f64 },
}

impl Cut {
    /// **How far past an end the ball of `r` rolls before its section is cut off whole by this cut
    /// read at `o`, the run going `along`**: its section, `r` and its corner's reach about the
    /// centre — farther the more nearly the cut lies along the run, `1 / sin` of the angle between
    /// them, a crease the end face leaves the run at by a few degrees carrying it on dozens of radii
    /// (held to 128).
    pub(crate) fn beyond(&self,o: V,along: V,r: f64) -> f64 {
        let n = match self { Cut::Plane {keep,..} | Cut::Section {keep,..} => *keep,
            Cut::Solid {surface,..} => unit(surface.gradient(o)),
            Cut::Sheet {surface,..} => sheet_normal(surface,o) };
        4.*r/dot(along,n).abs().max(1./32.)
    }

    /// The surface it cuts by: a plane's (a section's), or the curved face's own.
    fn surface(&self) -> Surface {
        match self {
            Cut::Plane {o,keep} | Cut::Section {o,keep,..} => Surface::Plane(Frame::about(*o,*keep)),
            Cut::Solid {surface,..} | Cut::Sheet {surface,..} => surface.clone(),
        }
    }

    /// How far within the side kept `x` stands (negative beyond it): a plane's distance, a curved
    /// surface's signed distance.
    fn kept(&self,x: V) -> f64 {
        match self {
            Cut::Plane {o,keep} | Cut::Section {o,keep,..} => dot(sub(x,*o),*keep),
            Cut::Solid {surface,inside} => if *inside { -surface.implicit(x) } else { surface.implicit(x) },
            Cut::Sheet {surface,keep} => keep*super::build::sheet_side(surface,x),
        }
    }

    /// Whether `other` cuts the same way.
    fn same(&self,other: &Cut,tol: f64) -> bool {
        match (self,other) {
            (Cut::Plane {o,keep},Cut::Plane {o: p,keep: k}) => dot(*keep,*k) >= 1.-1e-9 && dot(sub(*p,*o),*keep).abs() <= tol,
            (Cut::Solid {surface,inside},Cut::Solid {surface: s,inside: i}) => inside == i && super::ssi::same(surface,s,tol),
            (Cut::Section {o,keep,..},Cut::Section {o: p,keep: k,..}) => dot(*keep,*k) >= 1.-1e-9 && distance(*o,*p) <= tol,
            (Cut::Sheet {surface,keep},Cut::Sheet {surface: s,keep: k}) => keep == k && super::ssi::same(surface,s,tol),
            _ => false,
        }
    }
}

/// Where a run that ends is cut off: the vertex it ends at (at `o`), and what cuts it off there —
/// every face at that end but the two it runs between, the run kept on its side of each.
#[derive(Clone,Debug)]
pub struct Trim { pub vertex: u32,pub o: V,pub cuts: Vec<Cut> }

impl Trim {
    /// Whether the section through the points `xs` (its corners, a convex section's) lies wholly
    /// past the run's end there by more than `margin`: every point beyond one and the same cut.
    /// Each beyond some cut is not enough where two cuts meet at the end (a third chamfer at a
    /// corner the two before it mitred): the section may still cross the region both keep, and
    /// a run stopped there takes too little off.
    fn past(&self,xs: impl Iterator<Item=V>,margin: f64) -> bool {
        let xs: Vec<V> = xs.collect();
        self.cuts.iter().any(|c| xs.iter().all(|&x| c.kept(x) < -margin))
    }

    /// **Whether the crease `chain` of `b`, going off from this end on the side its cuts keep, goes
    /// across one of them again farther on** by more than `bar`, a boss's foot going round from one
    /// side of a rib to the other (#1871): there the face it ends on is no bound of the run but at
    /// this end, and its surface run on would take the run's own farther stretches. Asked of the
    /// stretches `within` a box alone, where one is given.
    fn crossed_again(&self,b: &Brep,chain: &[usize],within: Option<[V;2]>,bar: f64) -> bool {
        const N: usize = 64;
        let at = |e: usize,i: usize| { let ed = &b.edges()[e]; ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/N as f64,b.vertices()) };
        let Some(&first) = chain.iter().find(|&&e| b.edges()[e].v.contains(&VertexId(self.vertex))) else { return false };
        let off = at(first,if b.edges()[first].v[0] == VertexId(self.vertex) { 1 } else { N-1 });
        self.cuts.iter().any(|c| !matches!(c,Cut::Section {..}) && c.kept(off) > 0.
            && chain.iter().any(|&e| (0..=N).any(|i| { let x = at(e,i);
                within.is_none_or(|w| in_box(w,x)) && c.kept(x) < -bar })))
    }

    /// What a run of `chain` is refused by where its ball, of radius `r`, has no section whole within what
    /// cuts it off at this end (`about_end`): the faces it rolls between end lower than it touches them.
    fn too_low(&self,b: &Brep,chain: &[usize],r: f64) -> KernelError {
        let at_end = |e: usize| b.edges()[e].v.contains(&VertexId(self.vertex));
        let of = |want: &dyn Fn(usize) -> bool| -> Vec<usize> { b.faces().iter().enumerate()
            .filter(|(_,f)| f.loops.iter().flatten().any(|c| want(c.edge.index()))).map(|(i,_)| i).collect() };
        let sides = of(&|e| at_end(e) && chain.contains(&e));
        let cutting: Vec<usize> = of(&at_end).into_iter().filter(|f| !sides.contains(f)).collect();
        let named = |l: &[usize]| l.iter().map(|&i| format!("`{}`",b.faces()[i].name.joined())).collect::<Vec<_>>().join(" and ");
        let e = KernelError::failed(format!("the ball of radius {} is larger than {} can hold: {} cut its run off at {:.4?} with no \
            section of it left whole, the faces it rolls between ending there lower than it touches them",
            crate::util::json::fmt_g(r,6),named(&sides),named(&cutting),self.o)).at(Witness::Point(self.o));
        sides.into_iter().fold(e,|e,f| e.of(About::Face(f)))
    }

    /// **The box what this end's cuts take off is taken within, where the crease goes across them
    /// again** (`crossed_again`, #1871): the box about what the ball rolled on past this end, from
    /// the first of its `sections` wholly on the kept side out to the cap (`last`: this end is the
    /// canal's last), grown by as much of its radius `r` as holds nothing of the run's other
    /// stretches past a cut. Refused where the ball rolled on past this end reaches the run's other end.
    /// And refused where no section of the run is wholly on the kept side.
    fn about_end(&self,b: &Brep,chain: &[usize],sections: &[Vec<V>],last: bool,r: f64,bar: f64) -> Result<[V;2],KernelError> {
        let n = sections.len();
        let from_end = |i: usize| &sections[if last { n-1-i } else { i }];
        // (none wholly on the kept side: the faces at this end stand lower than the ball touches, and what
        // they would cut off is the run itself, a wedge of it left between them or nothing, #1906)
        let Some(own) = (0..n).find(|&i| from_end(i).iter().all(|&x| self.cuts.iter().all(|c| c.kept(x) >= 0.))).map(|i| i+1) else {
            return Err(self.too_low(b,chain,r))
        };
        let taken: Vec<V> = (own..n).flat_map(|i| from_end(i).iter().copied())
            .filter(|&x| self.cuts.iter().any(|c| c.kept(x) < -bar)).collect();
        let clear = |w: &[V;2]| !taken.iter().any(|&x| in_box(*w,x));
        let mut about = super::geom::EMPTY;
        for i in 0..own { for &x in from_end(i) { super::geom::widen(&mut about,(x,x)); } }
        [0.25,0.05].map(|g| [about.0.map(|x| x-g*r),about.1.map(|x| x+g*r)]).into_iter().find(clear).ok_or_else(|| KernelError::failed(format!("a fillet's run comes round to end beside \
            where it starts, at {:.4?}, its two ends nearer than the ball of radius {r} rolls on past them, which is not built yet",self.o))
            .at(Witness::Point(self.o)))
    }
}

/// Whether `x` lies within the box between its corners `lo` and `hi`.
fn in_box([lo,hi]: [V;2],x: V) -> bool { (0..3).all(|k| lo[k] <= x[k] && x[k] <= hi[k]) }

/// An end of a run that ends: where it is cut off, the spine's parameter at the ball over its
/// vertex, and the faces there besides the run's two — and those beyond an end face shorter than
/// the section (`end_at`).
#[derive(Clone)]
struct Stop { trim: Trim,t: f64,faces: Vec<usize> }

/// The point `r` from both planes through `p` square to the unit `a` and `b`, along their bisector:
/// a ball's centre from the corner it rounds (`a`, `b` from each face toward it), or the corner from
/// the centre (`a`, `b` toward the touches).
pub fn across(p: V,[a,b]: [V;2],r: f64) -> V { add(p,scale(add(a,b),r/(1.+dot(a,b)))) }

/// The point where `meeting` (two surfaces' meeting) crosses the plane through `o` square to `n`,
/// from `guess`: projected onto the meeting, then along its tangent to the plane, until it stays.
pub(super) fn crossing_plane(meeting: &super::geom::Traced,o: V,n: V,guess: V) -> V {
    let mut k = meeting.project(guess);
    for _ in 0..32 {
        let t = cross(meeting.a.gradient(k),meeting.b.gradient(k));
        let along = dot(t,n);
        if along == 0. { break }
        let step = dot(sub(o,k),n)/along;
        let next = meeting.project(add(k,scale(t,step)));
        let moved = distance(next,k);
        k = next;
        if moved <= 1e-15*norm(k).max(1.) { break }
    }
    k
}

/// A curve on `meeting` from `a` to `z` (both on it), through `along(s)` projected onto it for `s`
/// in `[0, 1]`, fitted within `tol`: its ends exactly `a` and `z`.
fn fitted(meeting: &super::geom::Traced,a: V,z: V,along: &dyn Fn(f64) -> V,tol: f64) -> Result<(Curve,f64),KernelError> {
    let at = |s: f64| if s <= 0. { a } else if s >= 1. { z } else { meeting.project(along(s)) };
    let (c,err) = fit_curve(&at,3,16,tol).ok_or_else(|| KernelError::failed("a fillet's run-on could not be fitted"))?;
    Ok((Curve::BSpline(Arc::new(c)),err))
}

/// The piece of a run that ends, rolled (or cut) on past both ends (at vertices `stops` of `b`, in
/// the order the net's `u` runs): the fitted face over `net`, on each surface the strip between the
/// run (`chain`, edges of `b`, run on past each end along the faces' `meeting`) and the net's edge
/// on it, and at each end of the net a cap in the plane of its section. `section` is the plane the
/// net's row at `u` lies in (a point of it and its normal, along `u`), `corner` where the faces
/// meet in it; `edge` orients a flat's face (`surface_face_of`).
#[allow(clippy::too_many_arguments)]
fn build_open(b: &Brep,chain: &[usize],net: &Net,surfaces: &[Surface;2],meeting: &super::geom::Traced,
    section: &dyn Fn(f64) -> (V,V),corner: &dyn Fn(f64) -> V,stops: [u32;2],face_reversed: [bool;2],concave: bool,
    tol: f64,fit: f64,edge: Option<V>,over: &[overrun::Overrun],
    rests: &[overrun::Rest]) -> Result<Brep,KernelError> {
    let [[u0,u1],[v0,v1]] = net.domain();
    let mut out = Brep::editor();
    let (last_u,last_v) = (net.poles.len()-1,net.poles[0].len()-1);
    let mut worst = fit;
    // the net's corners: contact `k` at each end
    let ct = [[net.point(u0,v0),net.point(u1,v0)],[net.point(u0,v1),net.point(u1,v1)]];
    let cv = ct.map(|p| p.map(|q| out.vertex(q)));
    // each contact, in pieces where it runs across a seam onto the face beyond (`overrun`) and back,
    // in order along it: those on the side's own face (`own`), and each stretch's pieces on the face
    // beyond with the seam between its crossings — or, where the stretch runs to the canal's end,
    // from the seam's point in the cap's plane there (`seam_ends`) — as faces beyond (`beyond`: the
    // stretch, which of its ends the face holds, none for both, its edges but the caps', and its
    // vertices where the sheet it lies on joins)
    let mut contact: [Vec<(EdgeId,[f64;2])>;2] = [Vec::new(),Vec::new()];
    let mut own: [Vec<usize>;2] = [Vec::new(),Vec::new()];
    let mut seams: [Vec<usize>;2] = [Vec::new(),Vec::new()];
    let mut beyond: Vec<(usize,Option<usize>,Vec<usize>,Vec<VertexId>)> = Vec::new();
    let mut seam_ends: [[Option<(VertexId,usize)>;2];2] = [[None;2];2];
    for k in 0..2 {
        let (mut from_u,mut from_v) = (u0,cv[k][0]);
        let column_k = || EdgeCurve::Curve(column(net,[0,last_v][k]));
        for (i,o) in over.iter().enumerate().filter(|(_,o)| o.k == k) {
            let us = o.at.map(|a| u0+(u1-u0)*a);
            let ends = o.ends();
            let vs = [0,1].map(|j| if ends[j] { cv[k][j] } else { out.vertex(net.point(us[j],[v0,v1][k])) });
            // the seam from where the contact crosses it to where it crosses back, on its own curve
            let ed = &b.edges()[o.seam];
            let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed("a seam a round's contact crosses is degenerate")) };
            let mut sv = vs;
            for j in 0..2 {
                if !ends[j] { continue }
                let (at,n) = section([u0,u1][j]);
                sv[j] = out.vertex(crossing_on(c,at,n,out.vertices()[vs[j].index()].p));
                seam_ends[k][j] = Some((sv[j],i));
            }
            // (on a closed seam, the way round past the contact's foot at the stretch's middle; on
            // one closed at its curve's ends, in pieces where it passes them)
            let closed = c.period().or_else(|| (ed.v[0] == ed.v[1]).then_some(ed.t[1]-ed.t[0]));
            let mut ts = sv.map(|v| c.inverse(out.vertices()[v.index()].p));
            if let Some(p) = closed {
                let mid = c.inverse(net.point(0.5*(us[0]+us[1]),[v0,v1][k]));
                let [a,z] = ts;
                let up = [mid-(mid-a).rem_euclid(p),mid+(z-mid).rem_euclid(p)];
                let down = [mid+(a-mid).rem_euclid(p),mid-(mid-z).rem_euclid(p)];
                ts = if up[1]-up[0] <= down[0]-down[1] { up } else { down };
            }
            let joins = match closed { Some(p) if c.period().is_none() => Some(p),_ => None };
            let shift = |t: f64| match joins { Some(p) => ((t-ed.t[0])/p).floor()*p,None => 0. };
            // where the face beyond's sheet, closed and not periodic, joins: the contact's `u` and the
            // seam's parameter there, and its iso line between them
            let split = match sheet_join(&o.surface,&|u| net.point(u,[v0,v1][k]),us) {
                Some((uj,iso)) => {
                    let tj = sheet_join(&o.surface,&|t| c.point(t-shift(t)),ts).map(|(t,_)| t)
                        .ok_or_else(|| KernelError::failed("a round's contact runs across a seam onto a face over where its \
                            closed sheet joins, and the seam does not"))?;
                    Some((uj,tj,iso))
                }
                None => None,
            };
            // the seam's pieces, ordered as its parameter runs, broken at its curve's joins and the
            // sheet's: each with its middle's parameter
            let (lo,hi,swapped) = if ts[0] <= ts[1] { (ts[0],ts[1],false) } else { (ts[1],ts[0],true) };
            let mut cuts: Vec<f64> = Vec::new();
            if let Some(p) = joins {
                let mut n = ((lo-ed.t[0])/p).floor()+1.;
                while ed.t[0]+n*p < hi { cuts.push(ed.t[0]+n*p); n += 1.; }
            }
            let near = 1e-9*(hi-lo);
            let mut sheet_cut = None;
            if let Some((_,tj,_)) = split {
                match cuts.iter().copied().find(|&t| (t-tj).abs() <= near) {
                    Some(t) => sheet_cut = Some(t),
                    None => { cuts.push(tj); sheet_cut = Some(tj); }
                }
            }
            cuts.sort_by(f64::total_cmp);
            let (mut at_t,mut at_v) = (lo,if swapped { sv[1] } else { sv[0] });
            let mut pieces: Vec<(f64,usize)> = Vec::new();
            let mut sheet_v: Option<VertexId> = None;
            for t in cuts.iter().copied().chain([hi]) {
                let s = shift(0.5*(at_t+t));
                let v = if t == hi { if swapped { sv[0] } else { sv[1] } } else { out.vertex(c.point(t-s)) };
                if Some(t) == sheet_cut { sheet_v = Some(v) }
                let e = out.edge(EdgeCurve::Curve(c.clone()),[at_t-s,t-s],[at_v,v]).index();
                pieces.push((0.5*(at_t+t),e));
                (at_t,at_v) = (t,v);
            }
            seams[k].extend(pieces.iter().map(|&(_,e)| e));
            if us[0] > from_u {
                for (e,span) in contact_edges(&mut out,net,k,[from_u,us[0]],[from_v,vs[0]],rests) { contact[k].push((e,span)); own[k].push(e.index()); }
            }
            match (split,sheet_cut,sheet_v) {
                (Some((uj,_,iso)),Some(tj),Some(sj)) => {
                    // the face beyond in two, along the sheet's iso line where it joins
                    let cj = out.vertex(net.point(uj,[v0,v1][k]));
                    let [p,q] = [cj,sj].map(|v| out.vertices()[v.index()].p);
                    let [tp,tq] = [iso.inverse(p),iso.inverse(q)];
                    let line = if tp <= tq { out.edge(EdgeCurve::Curve(iso.clone()),[tp,tq],[cj,sj]) }
                        else { out.edge(EdgeCurve::Curve(iso.clone()),[tq,tp],[sj,cj]) }.index();
                    for (j,span,ends_v) in [(0,[us[0],uj],[vs[0],cj]),(1,[uj,us[1]],[cj,vs[1]])] {
                        let e = out.edge(column_k(),span,ends_v);
                        contact[k].push((e,span));
                        let mut es = vec![e.index(),line];
                        // (the seam's pieces on this side of the join, the start's lying first along
                        // the seam's parameter unless the seam runs against the contact)
                        es.extend(pieces.iter().filter(|&&(m,_)| ((m < tj) != swapped) == (j == 0)).map(|&(_,e)| e));
                        beyond.push((i,Some(j),es,vec![cj,sj]));
                    }
                }
                _ => {
                    let e = out.edge(column_k(),us,vs);
                    contact[k].push((e,us));
                    let mut es = vec![e.index()];
                    es.extend(pieces.iter().map(|&(_,e)| e));
                    beyond.push((i,None,es,Vec::new()));
                }
            }
            (from_u,from_v) = (us[1],vs[1]);
        }
        if from_u < u1 {
            for (e,span) in contact_edges(&mut out,net,k,[from_u,u1],[from_v,cv[k][1]],rests) { contact[k].push((e,span)); own[k].push(e.index()); }
        }
    }
    let arc = [0,1].map(|j| out.edge(EdgeCurve::Curve(row(net,[0,last_u][j])),[v0,v1],[cv[0][j],cv[1][j]]).index());
    // (an end whose last section stands short of its vertex, `gone`, has the run's edge cut off where that section
    // crosses it)
    let short = [0,1].map(|j| stops.get(j).and_then(|&stop| {
        let (c,n) = section(j as f64);
        let ahead = dot(sub(b.vertices()[stop as usize].p,c),n);
        (if j == 0 { ahead < 0. } else { ahead > 0. }).then(|| (stop,corner([u0,u1][j])))
    }));
    let (copied,mut run) = copy_run_short(b,chain,&mut out,&short.iter().flatten().copied().collect::<Vec<_>>());
    // at each end: the section through the vertex (where the corner passes it), the run on along
    // the faces' meeting from the cap's corner to the vertex, and on each face the cap's curve from
    // the contact to the corner — from the contact on the face beyond to the seam, and on from there,
    // where a contact runs across a seam to the end
    let mut caps: Vec<[usize;2]> = Vec::new();
    let mut caps_beyond: Vec<(usize,usize,usize)> = Vec::new();
    for (j,&stop) in stops.iter().enumerate() {
        let vertex = b.vertices()[stop as usize].p;
        let end = [u0,u1][j];
        let k_end = corner(end);
        let k_v = if short[j].is_some() { copied[&stop] } else {
            let n = 512;
            let ahead = |i: usize| { let (c,n) = section(i as f64/n as f64); dot(sub(vertex,c),n) };
            let passes = |&i: &usize| ahead(i) >= 0. && ahead(i+1) < 0.;
            let i = if j == 0 { (0..n).find(passes) } else { (0..n).rev().find(passes) }
                .ok_or_else(|| KernelError::failed("a fillet's run-on never passes the vertex it ends at"))?;
            let at = crate::util::roots::bracketed_root(|u| { let (c,n) = section(u); Some(dot(sub(vertex,c),n)) },
                i as f64/n as f64,ahead(i),(i+1) as f64/n as f64,ahead(i+1),1e-15);
            let k_v = out.vertex(k_end);
            let (curve,err) = fitted(meeting,k_end,vertex,&|s| corner(end+(at-end)*s),tol)?;
            worst = worst.max(err);
            let ext = out.edge(EdgeCurve::Curve(curve),[0.,1.],[k_v,copied[&stop]]).index();
            run.push(ext);
            k_v
        };
        let (c,nrm) = section(end);
        let cap_plane = Surface::Plane(Frame::about(c,nrm));
        let mut cap = vec![arc[j]];
        let mut on_own = [0;2];
        for k in 0..2 {
            let mut from = (ct[k][j],cv[k][j]);
            if let Some((sv,i)) = seam_ends[k][j] {
                let on = super::geom::Traced::new(over[i].surface.clone(),cap_plane.clone(),Vec::new(),false);
                let q = out.vertices()[sv.index()].p;
                let (curve,err) = fitted(&on,from.0,q,&|s| crate::util::space::lerp(from.0,q,s),tol)?;
                worst = worst.max(err);
                let e = out.edge(EdgeCurve::Curve(curve),[0.,1.],[from.1,sv]).index();
                cap.push(e);
                caps_beyond.push((i,j,e));
                from = (q,sv);
            }
            let on = super::geom::Traced::new(surfaces[k].clone(),cap_plane.clone(),Vec::new(),false);
            let p = from.0;
            let (curve,err) = fitted(&on,p,k_end,&|s| crate::util::space::lerp(p,k_end,s),tol)?;
            worst = worst.max(err);
            let e = out.edge(EdgeCurve::Curve(curve),[0.,1.],[from.1,k_v]).index();
            cap.push(e);
            on_own[k] = e;
        }
        // the cap: its piece lies toward the run, its outward normal away along the spine
        face_out(&mut out,cap_plane,if j == 0 { scale(nrm,-1.) } else { nrm },&cap,["start","end"][j])?;
        caps.push(on_own);
    }
    surface_face_of(&mut out,net,[&contact[0],&contact[1]],arc.map(EdgeId::new),edge);
    // each strip: the run (on past both ends), a cap's curve, the contact, the other cap's curve —
    // and where the contact runs onto a face beyond a seam, the seam in its stead there
    for k in 0..2 {
        let reversed = face_reversed[k] != concave;
        let mut es = run.clone();
        es.extend([caps[0][k],caps[1][k]]);
        es.extend(&own[k]);
        es.extend(&seams[k]);
        let l = closed_loop(out.as_brep(),&es,&surfaces[k])?;
        out.face(Face {surface:surfaces[k].clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
            name:["a","b"][k].into()});
    }
    // on each face beyond a seam, the stretch between the seam and the contact (closed at an end of
    // the canal by the cap's curve on it)
    for (i,half,es,join) in &beyond {
        let o = &over[*i];
        let reversed = b.faces()[o.into].reversed != concave;
        let mut es = es.clone();
        es.extend(caps_beyond.iter().filter(|&&(x,j,_)| x == *i && half.is_none_or(|h| h == j)).map(|&(_,_,e)| e));
        // (walked from a vertex off where the sheet joins, whose parameters there are either end's)
        if let Some(at) = es.iter().position(|&e| !join.contains(&out.as_brep().edges()[e].v[0])) { es.rotate_left(at) }
        let l = closed_loop(out.as_brep(),&es,&o.surface)?;
        out.face(Face {surface:o.surface.clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
            name:["a","b"][o.k].into()});
    }
    out.measure_tolerances();
    out.finish_checked(10.*tol.max(worst))
}

/// **Where a curve on a closed sheet that is not periodic crosses where the sheet joins**: the
/// parameter in `span` where `at`'s point's parameter on the sheet jumps across its domain between
/// steps, bisected to rounding, and the sheet's iso line there. None where the
/// sheet is not such a B-spline or the curve does not cross.
fn sheet_join(sheet: &Surface,at: &dyn Fn(f64) -> V,span: [f64;2]) -> Option<(f64,Curve)> {
    let Surface::BSpline(_,net) = sheet else { return None };
    let [[a0,a1],[b0,b1]] = net.domain();
    let size = distance(net.point(a0,b0),net.point(a1,b1)).max(1.);
    let shut = |d: usize| (0..=4).all(|i| {
        let w = i as f64/4.;
        let (p,q) = if d == 0 { (net.point(a0,b0+(b1-b0)*w),net.point(a1,b0+(b1-b0)*w)) }
            else { (net.point(a0+(a1-a0)*w,b0),net.point(a0+(a1-a0)*w,b1)) };
        distance(p,q) <= 1e-9*size
    });
    let d = (0..2).find(|&d| shut(d))?;
    let half = 0.5*[a1-a0,b1-b0][d];
    let n = 64;
    let mut prev = sheet.inverse(at(span[0]));
    for i in 1..=n {
        let (mut x,mut z) = (span[0]+(span[1]-span[0])*(i-1) as f64/n as f64,span[0]+(span[1]-span[0])*i as f64/n as f64);
        let uv = sheet.inverse(at(z));
        if (uv[d]-prev[d]).abs() > half {
            let from = prev;
            for _ in 0..64 {
                let m = 0.5*(x+z);
                if (sheet.inverse(at(m))[d]-from[d]).abs() > half { z = m } else { x = m }
            }
            let iso = if d == 0 { Curve::BSpline(Arc::new(net.row(0))) } else { column(net,0) };
            return Some((0.5*(x+z),iso))
        }
        prev = uv;
    }
    None
}

/// Whether a run between `surfaces` is a prism: both planes, the run ending at both ends, and no
/// face going on tangent from either there (the piece taking on from that section is fitted).
fn prismatic(surfaces: &[Surface;2],ends: &[Stop]) -> bool {
    surfaces.iter().all(|s| matches!(s,Surface::Plane(_))) && cut_off(ends)
}

/// Whether a run ends at both ends, no face going on tangent from either there (the piece taking
/// on from that section is fitted).
fn cut_off(ends: &[Stop]) -> bool {
    !ends.is_empty() && !ends.iter().flat_map(|e| &e.trim.cuts).any(|c| matches!(c,Cut::Section {..}))
}

/// The prism on `section` (its normal along the run) over `[0, length]` — the run carried on past
/// both its ends, `trims` in the order it runs — cut off where it ends: at an end cut by one plane
/// square to the run, the prism ends there, nothing intersected; any other, by `trimmed`.
fn carried(section: &super::build::Profile,length: f64,trims: &[Trim]) -> Result<Brep,KernelError> {
    let n = unit(section.normal);
    let square = |t: &Trim| match t.cuts[..] {
        [Cut::Plane {o,keep}] if dot(keep,n).abs() >= 1.-1e-12 => Some(dot(sub(o,section.origin),n)),
        _ => None,
    };
    let [from,to] = match trims { [a,z] => [square(a).unwrap_or(0.),square(z).unwrap_or(length)],_ => [0.,length] };
    let run = super::build::prism(section,from,to)?;
    run.check(10.*tolerance(run.size())).map_err(|e| e.saying(|e| format!("a fillet's run is no prism: {e}")))?;
    let rest: Vec<Trim> = trims.iter().filter(|&t| trims.len() != 2 || square(t).is_none()).cloned().collect();
    trimmed(run,&rest)
}

/// A run's piece cut off by what each end is cut off by, kept on the run's side: a plane's
/// half-space (`build::kept`), a curved face's solid (`build::kept_by_solid`).
fn trimmed(piece: Brep,trims: &[Trim]) -> Result<Brep,KernelError> {
    trimmed_with(piece,trims,None)
}

/// `trimmed`, with a ceiling on the working tolerance of plane cuts for a fitted flat.
fn trimmed_with(mut piece: Brep,trims: &[Trim],plane_tol: Option<Tol>) -> Result<Brep,KernelError> {
    let tol = tolerance(piece.size());
    let mut done: Vec<&Cut> = Vec::new();
    for cut in trims.iter().flat_map(|t| &t.cuts) {
        if done.iter().any(|c| c.same(cut,tol)) { continue }
        done.push(cut);
        piece = match cut {
            Cut::Plane {o,keep} => match plane_tol {
                Some(tol) => super::build::kept_to(&piece,*o,*keep,tol),
                None => super::build::kept(&piece,*o,*keep,0.),
            },
            Cut::Solid {surface,inside} => super::build::kept_by_solid(&piece,surface,*inside,0.),
            Cut::Section {o,keep,reach} => super::build::cut_before(&piece,*o,*keep,*reach,0.),
            Cut::Sheet {surface,keep} => super::build::kept_by_sheet(&piece,surface,*keep,0.),
        }.map_err(|m| m.saying(|m| format!("a fillet's run cannot be cut off where it ends: {m}")))?;
    }
    Ok(piece)
}

/// The net's iso curve along `u` at its `j`th column of poles.
pub(super) fn column(net: &Net,j: usize) -> Curve { Curve::BSpline(Arc::new(polynomial(net.column(j)))) }

/// The net's iso curve along `v` at its `i`th row of poles.
fn row(net: &Net,i: usize) -> Curve { Curve::BSpline(Arc::new(net.row(i))) }

/// The edges `chain` of `b` copied into `out` with their vertices: which of `out`'s each vertex of
/// `b` became, and the copies.
fn copy_run(b: &Brep,chain: &[usize],out: &mut Editor) -> (std::collections::BTreeMap<u32,VertexId>,Vec<usize>) { copy_run_short(b,chain,out,&[]) }

/// `copy_run`, cut off short of each vertex of `short` at the point of its edge given there, that vertex's copy
/// standing there instead.
fn copy_run_short(b: &Brep,chain: &[usize],out: &mut Editor,short: &[(u32,V)]) -> (std::collections::BTreeMap<u32,VertexId>,Vec<usize>) {
    let mut copied: std::collections::BTreeMap<u32,VertexId> = short.iter().map(|&(v,p)| (v,out.vertex(p))).collect();
    let mut run = Vec::new();
    for &e in chain {
        let ed = &b.edges()[e];
        let vs = ed.v.map(|v| *copied.entry(v.raw()).or_insert_with(|| out.copy_vertex(&b.vertices()[v.index()])));
        let mut t = ed.t;
        for (k,v) in ed.v.iter().enumerate() {
            let (Some(&(_,p)),EdgeCurve::Curve(c)) = (short.iter().find(|x| x.0 == v.raw()),&ed.curve) else { continue };
            let x = c.inverse(p);
            t[k] = c.period().map_or(x,|per| ed.t[k]+around(x-ed.t[k],-0.5*per,per));
        }
        run.push(out.copy_edge_span(ed,t,vs).index());
    }
    (copied,run)
}

/// **The edges of the contact with side `k` over `span` of `net`'s `u`**, from vertex `v[0]` to `v[1]`, each
/// with the `u` of its curve's start and end: the net's own column, and along an edge that holds the ball
/// (`rests`) that edge's curve, run against the contact where its parameter falls along it.
fn contact_edges(out: &mut Editor,net: &Net,k: usize,span: [f64;2],v: [VertexId;2],rests: &[overrun::Rest]) -> Vec<(EdgeId,[f64;2])> {
    let [[u0,u1],[v0,v1]] = net.domain();
    let side = [0,net.poles[0].len()-1][k];
    let mut parts: Vec<([f64;2],Option<&overrun::Rest>)> = Vec::new();
    let mut from = span[0];
    let mut held: Vec<([f64;2],&overrun::Rest)> = rests.iter().filter(|x| x.k == k)
        .map(|x| (x.at.map(|a| u0+(u1-u0)*a),x)).filter(|(w,_)| w[0] >= span[0] && w[1] <= span[1]).collect();
    held.sort_by(|x,y| x.0[0].total_cmp(&y.0[0]));
    for (w,x) in held {
        if w[0] > from { parts.push(([from,w[0]],None)); }
        parts.push((w,Some(x)));
        from = w[1];
    }
    if from < span[1] { parts.push(([from,span[1]],None)); }
    let last = parts.len()-1;
    let mut at = v[0];
    parts.into_iter().enumerate().map(|(i,(w,rest))| {
        let to = if i == last { v[1] } else { out.vertex(net.point(w[1],[v0,v1][k])) };
        let from = std::mem::replace(&mut at,to);
        match rest {
            None => (out.edge(EdgeCurve::Curve(column(net,side)),w,[from,to]),w),
            Some(x) if x.t[0] < x.t[1] => (out.edge(EdgeCurve::Curve(x.curve.clone()),x.t,[from,to]),w),
            Some(x) => (out.edge(EdgeCurve::Curve(x.curve.clone()),[x.t[1],x.t[0]],[to,from]),[w[1],w[0]]),
        }
    }).collect()
}

/// The fitted face over `net`, bounded by its two contacts (along `u`, at its first and last
/// columns, each in pieces, each an edge over a stretch of `u`, in order: one whose curve is no column of
/// the net's, `contact_edges`, inverted onto it, and run against the contact where its stretch falls) and the edges at its ends
/// (along `v`: a seam used twice, or an arc at each end): a round's canal (`edge` none: its piece
/// lies outside the ball, so it looks toward the spine, behind the middle of its arc), or a flat,
/// its piece looking away from `edge`, the point of the faces' meeting in its middle section.
fn surface_face_of(out: &mut Editor,net: &Net,contact: [&[(EdgeId,[f64;2])];2],ends: [EdgeId;2],edge: Option<V>) {
    let [[u0,u1],[v0,v1]] = net.domain();
    let line = |a: Uv,z: Uv| Pcurve::Line {a,b:z};
    let at = |e: EdgeId,v: f64,[a,z]: [f64;2]| match &out.as_brep().edges()[e.index()].curve {
        EdgeCurve::Curve(Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..)) => Pcurve::Inverse {a:[a,v],b:[z,v]},
        _ => line([a,v],[z,v]),
    };
    let mut canal_loop: Vec<Coedge> = contact[0].iter()
        .map(|&(e,w)| Coedge {edge:e,reversed:w[1] < w[0],pcurve:at(e,v0,w)}).collect();
    canal_loop.push(Coedge {edge:ends[1],reversed:false,pcurve:line([u1,v0],[u1,v1])});
    canal_loop.extend(contact[1].iter().rev().map(|&(e,w)| Coedge {edge:e,reversed:w[0] < w[1],pcurve:at(e,v1,w)}));
    canal_loop.push(Coedge {edge:ends[0],reversed:true,pcurve:line([u0,v0],[u0,v1])});
    let surface = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net.clone()));
    let (m,su,sv) = surface.d1([0.5*(u0+u1),0.5*(v0+v1)]);
    // the ball's centre a radius behind the middle of the arc; a flat's edge behind it
    let (a,z) = (net.point(0.5*(u0+u1),v0),net.point(0.5*(u0+u1),v1));
    let away = match edge { Some(e) => unit(sub(m,e)),None => unit(sub(scale(add(a,z),0.5),m)) };
    let reversed = dot(cross(su,sv),away) < 0.;
    out.face(Face {surface,reversed,loops:vec![turned(canal_loop,reversed)],name:if edge.is_some() { "flat" } else { "round" }.into()});
}

/// A face of `out` on `s` bounded by the one loop `es`, counter-clockwise in its parameters for
/// its outward side `outward`.
pub(super) fn face_out(out: &mut Editor,s: Surface,outward: V,es: &[usize],name: &str) -> Result<(),KernelError> {
    let l = closed_loop(out.as_brep(),es,&s)?;
    let (_,su,sv) = s.d1(s.inverse(out.vertices()[out.edges()[es[0]].v[0].index()].p));
    let reversed = dot(cross(su,sv),outward) < 0.;
    out.face(Face {surface:s,reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],name:name.into()});
    Ok(())
}

/// The piece: the canal face over `net` (seamed along its first column), and on each surface the
/// strip between the loop `chain` (edges of `b`) and the canal's contact with it.
fn build(b: &Brep,chain: &[usize],net: &Net,surfaces: &[Surface;2],face_reversed: [bool;2],concave: bool,tol: f64,fit: f64,
    split: Option<f64>) -> Result<Brep,KernelError> { build_with(b,chain,net,surfaces,face_reversed,concave,tol,fit,None,split,None) }

/// `build` over a fitted face `surface_face_of` orients by `edge`, the contact on the second face
/// split at `split` (its `u`) where a strip winding round its surface too has its seam (#218's 7:
/// the loop winding round both). Where the contact on face `point` is a point — a flat's leg where
/// the other's offset closes onto a curve, the net's column there standing still — that contact
/// is a degenerate edge at it, as a sphere's pole is, and the face's strip all of it inside the
/// loop (`strip` with no walk).
#[allow(clippy::too_many_arguments)]
fn build_with(b: &Brep,chain: &[usize],net: &Net,surfaces: &[Surface;2],face_reversed: [bool;2],concave: bool,tol: f64,fit: f64,
    edge: Option<V>,split: Option<f64>,point: Option<usize>) -> Result<Brep,KernelError> {
    let [[u0,u1],[v0,v1]] = net.domain();
    let mut out = Brep::editor();
    let last_v = net.poles[0].len()-1;
    let (va,vb) = (out.vertex(net.point(u0,v0)),out.vertex(net.point(u0,v1)));
    // the contacts, each one closed edge (the second in two where it is split; one standing at a
    // point degenerate), and the canal's seam between them
    let closed = |out: &mut Editor,k: usize,v: VertexId| if point == Some(k) { out.edge(EdgeCurve::Degenerate,[u0,u1],[v,v]) }
        else { out.edge(EdgeCurve::Curve(column(net,[0,last_v][k])),[u0,u1],[v,v]) };
    let first = closed(&mut out,0,va);
    let second: Vec<(EdgeId,[f64;2])> = match split {
        None => vec![(closed(&mut out,1,vb),[u0,u1])],
        Some(us) => {
            let vs = out.vertex(net.point(us,v1));
            vec![(out.edge(EdgeCurve::Curve(column(net,last_v)),[u0,us],[vb,vs]),[u0,us]),
                (out.edge(EdgeCurve::Curve(column(net,last_v)),[us,u1],[vs,vb]),[us,u1])]
        }
    };
    // (a contact standing at a point is no edge a strip walks, nor one the fit is off its face by)
    let contact: [Vec<EdgeId>;2] = [vec![first],second.iter().map(|&(e,_)| e).collect()];
    let contact = [0,1].map(|k| if point == Some(k) { Vec::new() } else { contact[k].clone() });
    let seam = out.edge(EdgeCurve::Curve(row(net,0)),[v0,v1],[va,vb]);
    surface_face_of(&mut out,net,[&[(first,[u0,u1])],&second],[seam,seam],edge);
    let (_,edge_of) = copy_run(b,chain,&mut out);
    for k in 0..2 {
        // the strip's surface: the face's own, its material away from the piece at a concave edge
        // (a split contact walked from where it is split, where its seam reaches it)
        let walk: Vec<usize> = contact[k].iter().rev().map(|&e| e.index()).collect();
        strip(&mut out,&walk,&edge_of,&surfaces[k],face_reversed[k] != concave,["a","b"][k])?;
    }
    out.measure_tolerances();
    out.finish_checked(10.*tol.max(fit))
}

/// **`build` with a side of faces cut from one sheet** (`ring`): that side's contact cut where it
/// crosses each edge between them (`cuts[k]`, the canal's `u` there and the edge of `b`; `0` where
/// the canal starts there), and its strip one face on each of them, on that face's own surface:
/// between the run, the contact and the edges between them, each from the run's vertex up to where
/// the contact crosses it, on its own curve.
#[allow(clippy::too_many_arguments)]
fn build_ring(b: &Brep,chain: &[usize],net: &Net,surfaces: &[Surface;2],face_reversed: [bool;2],concave: bool,tol: f64,
    fit: f64,cuts: &[Vec<(f64,usize)>;2]) -> Result<Brep,KernelError> {
    let [[u0,u1],[v0,v1]] = net.domain();
    let mut out = Brep::editor();
    let last_v = net.poles[0].len()-1;
    let starts = [out.vertex(net.point(u0,v0)),out.vertex(net.point(u0,v1))];
    // each contact, cut at its crossings; each edge it crosses, with the vertex where it does
    let mut crossed: [Vec<(usize,VertexId)>;2] = [Vec::new(),Vec::new()];
    let mut contact: [Vec<(EdgeId,[f64;2])>;2] = [Vec::new(),Vec::new()];
    for k in 0..2 {
        let mut stations: Vec<(f64,VertexId)> = vec![(u0,starts[k])];
        let mut at: Vec<(f64,usize)> = cuts[k].clone();
        at.sort_by(|x,y| x.0.total_cmp(&y.0));
        for (u,e) in at {
            let u = u0+(u1-u0)*u;
            if u == u0 { crossed[k].push((e,starts[k])); continue }
            let w = out.vertex(net.point(u,[v0,v1][k]));
            stations.push((u,w));
            crossed[k].push((e,w));
        }
        stations.push((u1,starts[k]));
        for w in stations.windows(2) {
            let e = out.edge(EdgeCurve::Curve(column(net,[0,last_v][k])),[w[0].0,w[1].0],[w[0].1,w[1].1]);
            contact[k].push((e,[w[0].0,w[1].0]));
        }
    }
    let seam = out.edge(EdgeCurve::Curve(row(net,0)),[v0,v1],starts);
    surface_face_of(&mut out,net,[&contact[0],&contact[1]],[seam,seam],None);
    let (copied,edge_of) = copy_run(b,chain,&mut out);
    let located = Located::new(b,tol);
    for k in 0..2 {
        let reversed = face_reversed[k] != concave;
        if cuts[k].is_empty() {
            let walk: Vec<usize> = contact[k].iter().rev().map(|&(e,_)| e.index()).collect();
            strip(&mut out,&walk,&edge_of,&surfaces[k],reversed,["a","b"][k])?;
            continue
        }
        // each edge between the ring's faces, from the run up to the contact, on its own curve
        let mut up: Vec<(usize,usize)> = Vec::new();
        for &(e,w) in &crossed[k] {
            let ed = &b.edges()[e];
            let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed("an edge of a sheet's faces is degenerate")) };
            let v = *ed.v.iter().find(|v| copied.contains_key(&v.raw())).ok_or_else(|| KernelError::failed("an edge of a sheet's faces leaves the run"))?;
            let t_run = if ed.v[0] == v { ed.t[0] } else { ed.t[1] };
            let mut t_up = c.inverse(out.vertices()[w.index()].p);
            if let Some(p) = c.period() { t_up = around(t_up,ed.t[0],p); }
            let (t,vs) = if t_run <= t_up { ([t_run,t_up],[copied[&v.raw()],w]) } else { ([t_up,t_run],[w,copied[&v.raw()]]) };
            up.push((e,out.edge(EdgeCurve::Curve(c.clone()),t,vs).index()));
        }
        // a strip on each face of the ring the run bounds and the contact crosses an edge of
        let uses_edge = |f: usize,e: usize| b.faces()[f].loops.iter().flatten().any(|c| c.edge.index() == e);
        let faces = (0..b.faces().len()).filter(|&f| chain.iter().any(|&e| uses_edge(f,e)) && up.iter().any(|&(e,_)| uses_edge(f,e)));
        for f in faces {
            let mut es: Vec<usize> = chain.iter().zip(&edge_of).filter(|(&e,_)| uses_edge(f,e)).map(|(_,&o)| o).collect();
            es.extend(up.iter().filter(|&&(e,_)| uses_edge(f,e)).map(|&(_,o)| o));
            for &(e,[a,z]) in &contact[k] {
                let mid = net.point(0.5*(a+z),[v0,v1][k]);
                if located.face_place(f,mid) == super::query::Place::In { es.push(e.index()); }
            }
            strip(&mut out,&[],&es,&b.faces()[f].surface,reversed,["a","b"][k])?;
        }
    }
    out.measure_tolerances();
    out.finish_checked(10.*tol.max(fit))
}

/// A fillet's strip on `s` (`reversed` its side), between the loop `edge_of` and the contact
/// `walk`, both edges of `out` — or, where the contact is a point (`walk` empty: a ball standing
/// still touching the face once), all of the face inside the loop, which must not wind round the
/// surface. A hole and its rim, or two loops round the surface's period joined by a seam; the face
/// pushed onto `out`.
fn strip(out: &mut Editor,walk: &[usize],edge_of: &[usize],s: &Surface,reversed: bool,name: &str) -> Result<(),KernelError> {
    let mut loops = if walk.is_empty() { vec![closed_loop(out.as_brep(),edge_of,s)?] }
        else { vec![closed_loop(out.as_brep(),walk,s)?,closed_loop(out.as_brep(),edge_of,s)?] };
    let periods = periods_of(s);
    let winds = |l: &Loop| periods[0].is_some_and(|p| (l.turn[0]/p).round().abs() >= 1.);
    let face_loops = if loops.iter().all(|l| !winds(l)) {
        // a hole and its rim: the one enclosing the other runs round it the face's way
        loops.sort_by(|x,y| y.area.abs().total_cmp(&x.area.abs()));
        loops.into_iter().enumerate().map(|(i,l)| {
            let outer = i == 0;
            let ccw = l.area > 0.;
            let want = outer != reversed;
            if ccw == want { l.coedges } else { reverse_loop(l.coedges) }
        }).collect()
    } else if loops.len() == 2 && loops.iter().all(winds) {
        // both round the surface's period: one loop through a seam along the surface's iso
        // line from a vertex of the loop up to the contact
        vec![seamed(out,loops,s,reversed)?]
    } else {
        return Err(KernelError::failed(format!("the strip of the fillet's `{name}` side winds round its surface on one edge and not the other")));
    };
    out.face(Face {surface:s.clone(),reversed,loops:face_loops,name:name.into()});
    Ok(())
}

/// A closed walk of edges on a surface: its uses, in order, the turn its parameters make over the
/// walk (whole periods where it winds), the area it sweeps in them and the points it was read at.
struct Loop { coedges: Vec<Coedge>,turn: Uv,area: f64,pts: Vec<Uv> }

/// The edges `es` (of `b`) walked as one closed loop on `s`, each use's pcurve the edge inverted
/// onto `s` continuously from the last.
fn closed_loop(b: &Brep,es: &[usize],s: &Surface) -> Result<Loop,KernelError> {
    // order the edges end to start
    let mut left: Vec<usize> = es.to_vec();
    let first = left.remove(0);
    let mut walk = vec![(first,false)];
    let mut at = b.edges()[first].v[1];
    while !left.is_empty() {
        let k = left.iter().position(|&e| b.edges()[e].v.contains(&at)).ok_or_else(|| KernelError::failed("a fillet's loop does not close"))?;
        let e = left.remove(k);
        let rev = b.edges()[e].v[1] == at && b.edges()[e].v[0] != at;
        at = if rev { b.edges()[e].v[0] } else { b.edges()[e].v[1] };
        walk.push((e,rev));
    }
    let periods = periods_of(s);
    let mut prev: Option<Uv> = None;
    let mut start: Option<Uv> = None;
    let mut pts: Vec<Uv> = Vec::new();
    let mut coedges = Vec::new();
    for (e,rev) in walk {
        let ed = &b.edges()[e];
        let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed("a degenerate edge in a fillet's loop")) };
        // walked in the use's direction, the parameters unwrapped step by step
        let n = 64;
        let uv_at = |t: f64,hint: Option<Uv>| -> Uv {
            let q = c.point(t);
            match hint { Some(h) => unwrap(s.inverse_near(q,within(s,h)),h,periods),None => s.inverse(q) }
        };
        let ts: Vec<f64> = (0..=n).map(|k| ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/n as f64).collect();
        let order: Vec<f64> = if rev { ts.iter().rev().copied().collect() } else { ts };
        let mut run = Vec::new();
        for &t in &order { let uv = uv_at(t,prev); prev = Some(uv); run.push(uv); }
        if start.is_none() { start = Some(run[0]); }
        let (from,to) = (run[0],*run.last().unwrap());
        // the pcurve runs in the edge's own direction
        let (a,z) = if rev { (to,from) } else { (from,to) };
        coedges.push(Coedge {edge:EdgeId::new(e),reversed:rev,pcurve:Pcurve::Inverse {a,b:z}});
        pts.extend(run);
    }
    let turn = { let s0 = start.unwrap(); let e = prev.unwrap(); [e[0]-s0[0],e[1]-s0[1]] };
    // (a walk round a sheet closing on itself, moved by whole turns into its domain, which it is read
    // nowhere past: its least `u` in the domain's one turn, not the nearest to its start)
    if let (Surface::BSpline(_,net),Some(p)) = (s,periods[0]) {
        let low = pts.iter().map(|q| q[0]).fold(f64::INFINITY,f64::min);
        let ([lo,hi],off) = (net.domain()[0],1e-6*p);
        let d = -((low-lo+off)/p).floor()*p;
        if d != 0. {
            for q in &mut pts { q[0] += d }
            for c in &mut coedges { if let Pcurve::Inverse {a,b} = &mut c.pcurve { a[0] += d; b[0] += d; } }
        }
        if turn[0].abs() < 0.5*p && pts.iter().any(|q| q[0] < lo-off || q[0] > hi+off) {
            return Err(KernelError::failed("the round runs over the line where a face closing on itself is joined to itself, and is cut \
                there on no line of its own: only one going round the face, from a vertex on that line, is built yet"))
        }
    }
    let n = pts.len();
    let area = (0..n).map(|i| { let (p,q) = (pts[i],pts[(i+1)%n]); p[0]*q[1]-q[0]*p[1] }).sum::<f64>()/2.;
    Ok(Loop {coedges,turn,area,pts})
}

/// A face's loop the right way round for its side: counter-clockwise in its parameters as built,
/// reversed for a reversed face.
fn turned(l: Vec<Coedge>,reversed: bool) -> Vec<Coedge> { if reversed { reverse_loop(l) } else { l } }

/// Two loops each once round a surface's period — the contact first, the original edges second,
/// each with a vertex on one iso line of the surface (constant first parameter) — joined into one
/// by a seam along that line between them, used both ways: each loop walked from that vertex,
/// the first such pair along them.
fn seamed(out: &mut Editor,loops: Vec<Loop>,s: &Surface,reversed: bool) -> Result<Vec<Coedge>,KernelError> {
    let [contact,edges]: [Loop;2] = loops.try_into().map_err(|_| KernelError::failed("a strip has two loops"))?;
    let period = periods_of(s)[0].ok_or_else(|| KernelError::failed("a winding strip is on a periodic surface"))?;
    let start_of = |c: &Coedge| -> (Uv,VertexId) {
        let (e,v) = (&out.edges()[c.edge.index()],out.as_brep().ends(c)[0]);
        let t = if c.reversed { e.t[1] } else { e.t[0] };
        (c.pcurve.at(t,e,s,out.vertices()),v)
    };
    let shift = |c: Coedge,d: Uv| match c.pcurve {
        Pcurve::Inverse {a,b} => Coedge {pcurve:Pcurve::Inverse {a:[a[0]+d[0],a[1]+d[1]],b:[b[0]+d[0],b[1]+d[1]]},..c},
        Pcurve::Line {a,b} => Coedge {pcurve:Pcurve::Line {a:[a[0]+d[0],a[1]+d[1]],b:[b[0]+d[0],b[1]+d[1]]},..c},
        _ => c,
    };
    // (a loop walked from its `i`th use, those before it moved to its end a turn on)
    let from = |l: Loop,i: usize| -> Loop {
        let Loop {mut coedges,turn,area,pts} = l;
        let moved: Vec<Coedge> = coedges.drain(..i).map(|c| shift(c,turn)).collect();
        coedges.extend(moved);
        Loop {coedges,turn,area,pts}
    };
    let us = |l: &Loop| -> Vec<f64> { l.coedges.iter().map(|c| start_of(c).0[0]).collect() };
    let (ue,uc) = (us(&edges),us(&contact));
    let one_line = |x: f64,y: f64| { let d = (x-y).rem_euclid(period); d.min(period-d) <= 1e-6 };
    let (i,j) = (0..ue.len()).flat_map(|i| (0..uc.len()).map(move |j| (i,j))).find(|&(i,j)| one_line(ue[i],uc[j]))
        .ok_or_else(|| KernelError::failed("the strip of a fillet round a loop has no vertex on its contact on the iso line of one on its \
            edges, where a seam along the surface would join them"))?;
    let (edges,contact) = (from(edges,i),from(contact,j));
    let start = |l: &Loop| -> (Uv,VertexId) { start_of(&l.coedges[0]) };
    let (low,v_low) = start(&edges);
    let (mut high,v_high) = start(&contact);
    // (on a surface closed round its other parameter too, the contact read on the loop's side of the
    // line it is joined along: the strip is less than half a turn wide)
    let dv = periods_of(s)[1].map_or(0.,|p| -((high[1]-low[1])/p).round()*p);
    high[1] += dv;
    // the seam, along the iso line from the loop's vertex to the contact's
    let (p,q) = (out.vertices()[v_low.index()].p,out.vertices()[v_high.index()].p);
    let curve = iso(s,low[0],p,q)?;
    // (a sheet's line runs the sheet's own way, up or down from the loop to the contact)
    let mut t = [curve.inverse(p),curve.inverse(q)];
    if let (Some(_),Some(turn)) = (periods_of(s)[1],curve.period()) { t[1] -= ((t[1]-t[0])/turn).round()*turn; }
    let down = t[0] > t[1];
    let seam = if down { out.edge(EdgeCurve::Curve(curve),[t[1],t[0]],[v_high,v_low]) } else { out.edge(EdgeCurve::Curve(curve),t,[v_low,v_high]) };
    let along = |u: f64,back: bool| {
        let (a,b) = if down { ([u,high[1]],[u,low[1]]) } else { ([u,low[1]],[u,high[1]]) };
        Coedge {edge:seam,reversed:back != down,pcurve:Pcurve::Line {a,b}}
    };
    // the contact runs the other way round to the loop, from the far end of the seam
    let w = (edges.turn[0]/period).round();
    let contact = if (contact.turn[0]/period).round() == w { reverse_loop(contact.coedges) } else { contact.coedges };
    let u_end = low[0]+w*period;
    let contact: Vec<Coedge> = {
        // its first use starts where the seam arrives, `u_end`
        let first = &contact[0];
        let e = &out.edges()[first.edge.index()];
        let t = if first.reversed { e.t[1] } else { e.t[0] };
        let at = first.pcurve.at(t,e,s,out.vertices())[0];
        let du = u_end-at;
        contact.into_iter().map(|c| shift(c,[du,dv])).collect()
    };
    let mut l = edges.coedges;
    l.push(along(u_end,false));
    l.extend(contact);
    l.push(along(low[0],true));
    // counter-clockwise for the face's side: the loop runs `w` turns at `low`, back at `high`
    let ccw = w*(high[1]-low[1]) > 0.;
    // (a sheet closing on itself is read within its domain alone, which one turn from its seam fills)
    if let Surface::BSpline(_,n) = s {
        let d = ((n.domain()[0][0]-low[0].min(u_end))/period).round()*period;
        l = l.into_iter().map(|c| shift(c,[d,0.])).collect();
    }
    Ok(if ccw == !reversed { l } else { reverse_loop(l) })
}

/// The iso line of `s` at first parameter `u` from `p` to `q` (both on it): the line of a surface
/// straight along `v` (`Surface::ruled`: a generator of a cylinder, a cone or a swept curve, the
/// ruling of a blend carried along a line, a draft's), a meridian circle of a sphere or a torus, and
/// the line a sheet closing on itself is joined to itself along.
fn iso(s: &Surface,u: f64,p: V,q: V) -> Result<Curve,KernelError> {
    if s.ruled() { return Ok(Curve::Line {p,d:unit(sub(q,p))}) }
    if let (Surface::BSpline(_,n),[Some(_),_]) = (s,periods_of(s)) {
        let [a,z] = n.domain()[0];
        if (u-a).abs().min((u-z).abs()) <= 1e-6*(z-a) { return Ok(Curve::BSpline(Arc::new(n.row(0)))) }
        return Err(KernelError::failed("a loop round a sheet that closes on itself, off the line it is joined to itself along, is not \
            rounded yet"))
    }
    match *s {
        Surface::Sphere(f,r) | Surface::Torus(f,_,r) => {
            let (su,cu) = u.dsin_cos();
            let radial = f.dir([cu,su,0.]);
            let centre = match *s { Surface::Torus(_,big,_) => add(f.o,scale(radial,big)),_ => f.o };
            Ok(Curve::Circle(Frame {o:centre,x:radial,y:f.z,z:cross(radial,f.z)},r))
        }
        // a surface of revolution's iso line at angle `u` is its generatrix turned about its axis
        Surface::Revolution(f,ref c) => Ok(c.moved(&Rigid::turn(f.o,f.z,u))),
        _ => Err(KernelError::failed(format!("a {}'s iso line is not built yet",s.kind()))),
    }
}

/// `s` with its seam (first parameter 0) turned away from the points `pts` (on it), so a loop of
/// them that does not wind round the surface stays clear of its period's cut; a sphere's poles
/// turned away too.
fn reframed(s: &Surface,pts: &[V]) -> Surface {
    let mean = scale(pts.iter().fold([0.;3],|m,&p| add(m,p)),1./pts.len().max(1) as f64);
    match *s {
        Surface::Cylinder(f,r) | Surface::Cone(f,r,_) => {
            let away = sub(mean,f.o);
            let radial = sub(away,scale(f.z,dot(away,f.z)));
            if norm(radial) < 1e-12 { return s.clone() }
            let x = scale(unit(radial),-1.);
            let frame = Frame {x,y:cross(f.z,x),..f};
            match *s { Surface::Cone(_,_,a) => Surface::Cone(frame,r,a),_ => Surface::Cylinder(frame,r) }
        }
        Surface::Sphere(f,r) => {
            let m = sub(mean,f.o);
            if norm(m) < 1e-12 { return s.clone() }
            let x = scale(unit(m),-1.);
            Surface::Sphere(Frame::new(f.o,Frame::about(f.o,x).x,x),r)
        }
        _ => s.clone(),
    }
}

/// A sheet carried on past its domain by its own polynomials (`Net::extended`, the same surface
/// over its domain) as far as its continuation's feet of `pts` reach, and a twentieth of its
/// domain more, a rational one or a turned spline along its tangents (`run_on_past`); any other surface as it is, and a
/// sheet reaching no farther than its domain.
fn carried_on(s: &Surface,pts: &[V]) -> Surface {
    // (a spline swept along a line run on along its tangents, as the extrusion reads it past its
    // ends, `BSpline::run_on`: as far as the farthest point reached stands off the curve's ends)
    let ended = match s { Surface::Extrusion(f,c) => super::geom::ends_of(c).map(|b| (f,b)),_ => None };
    if let Some((f,b)) = ended {
        let [lo,hi] = b.domain();
        if pts.iter().all(|&p| { let u = s.inverse(p)[0]; u >= lo && u <= hi }) { return s.clone() }
        let ends = [b.point(lo),b.point(hi)];
        let reach = pts.iter().map(|&p| { let q = f.local(p); let q = f.at([q[0],q[1],0.]); distance(q,ends[0]).min(distance(q,ends[1])) })
            .fold(0.,f64::max);
        return Surface::Extrusion(*f,Arc::new(Curve::BSpline(Arc::new(b.run_on(1.05*reach)))))
    }
    let (f,n) = match s {
        Surface::BSpline(f,n) if n.weights.is_none() => (f,n),
        _ => return run_on_past(s,pts,false).unwrap_or_else(|| s.clone()),
    };
    let uvs: Vec<[f64;2]> = pts.iter().map(|&p| s.continued_inverse(p)).collect();
    let mut net: Option<Net> = None;
    for k in 0..2 {
        let [lo,hi] = n.domain()[k];
        let margin = 0.05*(hi-lo);
        let (least,most) = uvs.iter().fold((lo,hi),|(a,z),uv| (a.min(uv[k]),z.max(uv[k])));
        for (high,by) in [(false,lo-least),(true,most-hi)] {
            if by <= 0. { continue }
            match net.as_ref().unwrap_or(n).extended(k,high,by+margin) { Some(m) => net = Some(m),None => return s.clone() }
        }
    }
    net.map_or_else(|| s.clone(),|net| Surface::BSpline(*f,Arc::new(net)))
}

/// `s`'s periods (`Surface::periods`) as a round's strip reads them: a B-spline sheet closing on itself
/// along `u` (`Net::closes_u`, a loft of a whole circle) goes round its domain's width, read past
/// neither end of it.
fn periods_of(s: &Surface) -> [Option<f64>;2] {
    match s {
        Surface::BSpline(_,n) if n.closes_u() => { let [a,z] = n.domain()[0]; [Some(z-a),None] }
        _ => s.periods(),
    }
}

/// `uv` moved by whole turns into the domain of a sheet closing on itself; any other surface's as it is.
fn within(s: &Surface,uv: Uv) -> Uv {
    match (s,periods_of(s)[0]) {
        (Surface::BSpline(_,n),Some(p)) => { let a = n.domain()[0][0]; [a+(uv[0]-a).rem_euclid(p),uv[1]] }
        _ => uv,
    }
}

/// The vertex of the closed run `chain` a strip on `s` is seamed through: the first, or on a sheet
/// closing on itself the nearest to where it is joined to itself, the one line such a sheet is cut
/// along.
fn seam_vertex(b: &Brep,chain: &[usize],s: &Surface) -> V {
    let mut at = chain.iter().map(|&e| b.vertices()[b.edges()[e].v[0].index()].p).chain(chain.iter().map(|&e| b.vertices()[b.edges()[e].v[1].index()].p));
    match (s,periods_of(s)[0]) {
        (Surface::BSpline(_,n),Some(p)) => {
            let off = |q: V| { let x = (s.inverse(q)[0]-n.domain()[0][0]).rem_euclid(p); x.min(p-x) };
            at.min_by(|&x,&y| off(x).total_cmp(&off(y)))
        }
        _ => at.next(),
    }.expect("a run has an edge")
}

/// Whether a closed loop through `pts` (in order) winds round `s`'s first period.
fn winds(s: &Surface,pts: &[V]) -> bool {
    let periods = periods_of(s);
    let Some(period) = periods[0] else { return false };
    let mut prev = s.inverse(pts[0]);
    let start = prev;
    for &p in pts[1..].iter().chain(std::iter::once(&pts[0])) {
        prev = unwrap(s.inverse_near(p,within(s,prev)),prev,periods);
    }
    ((prev[0]-start[0])/period).round().abs() >= 1.
}

/// The parameter in `[from, from + span)` where `u(t)` (a parameter going round a period, read
/// continuously) passes `target` modulo the period, or none.
fn crossing(u: &dyn Fn(f64) -> f64,target: f64,period: f64,from: f64,span: f64) -> Option<f64> {
    let n = 1024;
    let at = |k: usize| from+span*k as f64/n as f64;
    let mut last = u(at(0));
    let level = |x: f64,near: f64| { let mut x = x; x += ((near-x)/period).round()*period; x-target-((near-target)/period).round()*period };
    for k in 0..n {
        let next = { let x = u(at(k+1)); x+((last-x)/period).round()*period };
        let (fa,fb) = (level(last,last),level(next,last));
        if fa == 0. { return Some(at(k)) }
        if (fa < 0.) != (fb < 0.) {
            return Some(crate::util::roots::bracketed_root(|m| Some(level(u(m),last)),at(k),fa,at(k+1),fb,1e-15*span.abs().max(1.)))
        }
        last = next;
    }
    None
}

/// A surface's foot of `c`, and the way from there toward the ball (`side` the side of the
/// surface's gradient the ball stands on).
fn foot_toward(s: &Surface,side: f64,c: V) -> (V,V) {
    let q = s.point(foot_settled(s,c));
    (q,scale(unit(s.gradient(q)),side))
}

/// **The ball of radius `r` touching three surfaces**, each on its `sides` (the side of its
/// gradient the ball stands on): its centre, found by Newton's method from `start` — each step the
/// point `r` off the three tangent planes at the feet of the last — settled where a step is
/// rounding, or where the steps go on wandering but stand `r` off all three to rounding (two of
/// the surfaces nearly one, their crease shallow: the centre slides along it, ill-conditioned,
/// standing as near the three anywhere it goes). None where those planes meet in no point, or the
/// steps never settle.
fn ball_among(surfaces: [&Surface;3],sides: [f64;3],start: V,r: f64) -> Option<V> {
    // the point a distance `r` along each `n[i]` from `q[i]`: three planes met
    let met = |n: [V;3],q: [V;3]| -> Option<V> {
        let det = dot(n[0],cross(n[1],n[2]));
        if !(det.abs() > 1e-12) { return None }
        let b: [f64;3] = std::array::from_fn(|i| dot(n[i],q[i])+r);
        Some(scale(add(add(scale(cross(n[1],n[2]),b[0]),scale(cross(n[2],n[0]),b[1])),scale(cross(n[0],n[1]),b[2])),1./det))
    };
    let feet = |c: V| -> [(V,V);3] { std::array::from_fn(|i| foot_toward(surfaces[i],sides[i],c)) };
    // how far the ball at `c` stands from touching the three, at most
    let off = |c: V| feet(c).iter().map(|&(q,_)| (distance(q,c)-r).abs()).fold(0.,f64::max);
    let at = feet(start);
    let mut c = met(at.map(|f| f.1),[start;3])?;
    for _ in 0..64 {
        let f = feet(c);
        let next = met(f.map(|f| f.1),f.map(|f| f.0))?;
        let step = distance(next,c);
        c = next;
        if step <= 1e-15*(1.+norm(c)+r) { return Some(c) }
    }
    (off(c) <= 1e-12*(1.+norm(c)+r)).then_some(c)
}

/// **A spherical corner** (rung 3): where three planar faces meet at `vertex` and a fillet of
/// radius `r` rounds all three of its edges, the ball touching all three faces sits at `centre`,
/// and the corner's piece is the corner's cell less the ball (`corner_among` over the three
/// planes). `toward[i]` is the unit direction from face `i` toward the ball (into the material at a
/// convex corner, the void at a concave one), so `(centre − vertex) · toward[i] = r`.
pub fn corner(vertex: V,centre: V,r: f64,toward: [V;3],tol: f64) -> Result<Brep,KernelError> {
    let planes = toward.map(|m| Surface::Plane(Frame::about(vertex,m)));
    corner_among(vertex,centre,r,[&planes[0],&planes[1],&planes[2]],tol)
}

/// **The ball's patch where three rolled runs meet** (#1154 item 4): at the vertex of `b` nearest
/// `at`, where three faces meet along three edges each rounded by a ball of radius `r` (`roll`), the
/// ball touching all three faces — its centre where their offsets by `r` meet, found by Newton's
/// method from the corner's tangent planes — and the corner's piece, the cell its three sections
/// cut from the corner less that ball (`corner_among`). Each run's canal passes through the ball's
/// centre and its section there is the ball's great arc between two of the touches, so the ball's
/// triangle meets each canal tangent along that arc; the runs, cut off at the vertex by the third
/// face (`end_at`), and the piece taken away together (added, at a concave corner) are the corner
/// rounded, each run cut off at the corner's section it ends in (`Corner::trimmed`) so the four
/// meet in the sections alone. Refused where the vertex has other than three edges or faces, where
/// its edges turn both ways, and where no ball touches the three.
pub fn corner_at(b: &Brep,at: V,r: f64,tol: f64) -> Result<Corner,KernelError> {
    // (a family's walls read by their nets, as a ball rolled along them reads them)
    let b = &*crate::fit::on_nets(b);
    let v = (0..b.vertices().len()).min_by(|&i,&j| distance(b.vertices()[i].p,at).total_cmp(&distance(b.vertices()[j].p,at)))
        .ok_or_else(|| KernelError::failed("a corner of a body with no vertex"))?;
    let vertex = b.vertices()[v].p;
    let edges: Vec<usize> = (0..b.edges().len()).filter(|&e| b.edges()[e].v.iter().any(|w| w.index() == v)).collect();
    if edges.len() != 3 { return Err(KernelError::failed(format!("a corner at {vertex:?} of {} edges, not three",edges.len()))) }
    // each face there, its surface and the side of it the ball stands on, read off each edge's
    // meeting; the edges turning one way
    let mut faces: Vec<(usize,Surface,f64)> = Vec::new();
    let mut edge_faces: Vec<(usize,[usize;2])> = Vec::new();
    let mut concave: Option<bool> = None;
    for &e in &edges {
        let ed = &b.edges()[e];
        let m = meeting(b,ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()),tol)?;
        if concave.is_some_and(|c| c != m.concave) {
            return Err(KernelError::failed(format!("a corner at {vertex:?} whose edges turn both ways")))
        }
        concave = Some(m.concave);
        let mut pair = [0;2];
        for k in 0..2 {
            let fi = b.faces().iter().position(|f| std::ptr::eq(f,m.faces[k])).ok_or_else(|| KernelError::failed("a meeting's face is no face"))?;
            if !faces.iter().any(|x| x.0 == fi) { faces.push((fi,m.surfaces[k].clone(),m.sides[k])); }
            pair[k] = fi;
        }
        edge_faces.push((e,pair));
    }
    if faces.len() != 3 { return Err(KernelError::failed(format!("a corner at {vertex:?} of {} faces, not three",faces.len()))) }
    let stuck = || KernelError::failed(format!("no ball of radius {r} touches the three faces at the corner {vertex:?}"));
    let surfaces = [&faces[0].1,&faces[1].1,&faces[2].1];
    let c = ball_among(surfaces,[faces[0].2,faces[1].2,faces[2].2],vertex,r).ok_or_else(stuck)?;
    let foot = |i: usize,c: V| foot_toward(surfaces[i],faces[i].2,c);
    let piece = corner_among(vertex,c,r,surfaces,tol)?;
    // each section (`corner_among`'s, between faces `(0, 1)`, `(1, 2)`, `(2, 0)`): the plane of the
    // ball's arc between the two touches, its normal away from the vertex, and the edge it crosses
    let touches: [V;3] = std::array::from_fn(|i| foot(i,c).0);
    let mut sections = Vec::new();
    for (i,j) in [(0,1),(1,2),(2,0)] {
        let n = unit(cross(sub(touches[i],c),sub(touches[j],c)));
        let n = if dot(n,sub(c,vertex)) < 0. { scale(n,-1.) } else { n };
        let pair = [faces[i].0,faces[j].0];
        let edge = edge_faces.iter().find(|(_,fs)| pair.iter().all(|f| fs.contains(f))).map(|&(e,_)| e)
            .ok_or_else(|| KernelError::failed(format!("a corner at {vertex:?} whose faces meet along no edge")))?;
        sections.push((edge,n));
    }
    Ok(Corner {piece,centre:c,sections})
}

/// **The foot of `c` on `s` settled**: `inverse`'s, then Gauss–Newton's steps on its two
/// conditions, `(c − S) · S_u = (c − S) · S_v = 0`, to rounding — a searched surface's inverse
/// stops within its tolerance along the surface, and a corner's ball touching a sheet 6e-8 along it
/// from its foot set its arcs' ends there, the ball's triangle 6e-9 of its area off.
fn foot_settled(s: &Surface,c: V) -> Uv {
    let mut uv = s.inverse(c);
    if matches!(s,Surface::Plane(_)) { return uv }
    for _ in 0..16 {
        let (p,su,sv) = s.d1(uv);
        let w = sub(c,p);
        let (a,b,d) = (dot(su,su),dot(su,sv),dot(sv,sv));
        let det = a*d-b*b;
        if !(det.abs() > 0.) { break }
        let (gu,gv) = (dot(su,w),dot(sv,w));
        let step = [(d*gu-b*gv)/det,(a*gv-b*gu)/det];
        uv = [uv[0]+step[0],uv[1]+step[1]];
        if norm(add(scale(su,step[0]),scale(sv,step[1]))) <= 1e-15*(1.+norm(c)) { break }
    }
    uv
}

/// A corner of three rolled runs (`corner_at`): its piece, the ball's centre, and each section —
/// the edge of the body it crosses and its normal away from the vertex, through the centre.
#[derive(Clone,Debug)]
pub struct Corner { pub piece: Brep,pub centre: V,pub sections: Vec<(usize,V)> }

impl Corner {
    /// `run`'s piece kept past the corner's section its edge crosses, away from the corner: the
    /// stretch of it the corner's piece does not hold. A run of no edge of the corner's, whole.
    pub fn trimmed(&self,run: &Rolled) -> Result<Brep,KernelError> {
        let mut piece = run.piece.clone();
        for &(e,n) in &self.sections {
            if run.chain.contains(&e) { piece = super::build::kept(&piece,self.centre,n,0.)? }
        }
        Ok(piece)
    }
}

/// **A ball's patch where three faces meet** (#218's 4): the corner's cell — the trihedron at
/// `vertex` cut by the three sections through the ball's centre square to its edges — less the
/// ball, over faces lying on `faces`: planes, or surfaces a plane through the centre square to an
/// edge cuts in a closed form (a cylinder about a line through the edge or along it: a line or a
/// circle; or, where no closed form holds them, traced about the corner). The ball touches each face
/// where the face's surface is nearest its centre; each edge is where two of the surfaces meet
/// through the vertex, its section the plane of the ball's arc between those two (through its
/// centre and both touches: square to the edge where the centre runs along it), at the edge's
/// foot where it crosses it (the section a neighbouring run, ring or rolled run ends in). Faces:
/// `a`, `b`, `c`, a stretch of each face (vertex, foot, touch, foot); `near_ab`, `near_bc`,
/// `near_ca`, the sections (foot, touch, the ball's arc, touch), each a neighbouring piece's cap;
/// and `round`, the ball's triangle. Every curve is the meeting `ssi::intersect` gives in closed
/// form, or `ssi::trace` near the corner.
pub(crate) fn corner_among(vertex: V,centre: V,r: f64,faces: [&Surface;3],tol: f64) -> Result<Brep,KernelError> {
    let pairs = [(0,1),(1,2),(2,0)];
    // where the ball touches each face, and the way from it to the ball
    let touches: [V;3] = faces.map(|s| s.point(foot_settled(s,centre)));
    if touches.iter().any(|&t| (distance(t,centre)-r).abs() > 1e-6*(1.+r)) {
        return Err(KernelError::failed("a corner's ball touches its faces nowhere"))
    }
    let toward: [V;3] = std::array::from_fn(|i| unit(sub(centre,touches[i])));
    // (a box holding its cell, any meeting traced within it)
    let reach = distance(vertex,centre)+2.*r;
    let within = (centre.map(|x| x-reach),centre.map(|x| x+reach));
    let meeting = |a: &Surface,b: &Surface,p: V| meeting_through(a,b,p,within,tol);
    let edges: Vec<Curve> = pairs.iter().map(|&(i,j)| meeting(faces[i],faces[j],vertex)).collect::<Result<_,_>>()?;
    // each edge's section: the plane of the ball's arc between the two faces — through its centre
    // and where it touches both (square to the edge where the ball's centre runs along it: planes,
    // a cylinder along it, a coaxial ring; not along a cone's generator) — its normal away from
    // the vertex, and the edge's foot where it crosses that plane
    let dirs: [V;3] = std::array::from_fn(|k| {
        let (i,j) = pairs[k];
        let n = cross(sub(touches[i],centre),sub(touches[j],centre));
        let n = if norm(n) > 1e-12*(1.+r*r) { unit(n) } else { unit(edges[k].tangent(edges[k].inverse(centre))) };
        if dot(n,sub(centre,vertex)) < 0. { scale(n,-1.) } else { n }
    });
    let feet: [V;3] = std::array::from_fn(|k| crossing_on(&edges[k],centre,dirs[k],centre));
    let mut out = Brep::editor();
    let pv = out.vertex(vertex);
    let fv = feet.map(|p| out.vertex(p));
    let tv = touches.map(|p| out.vertex(p));
    // along each edge from the vertex to its foot; across each face from a foot to its touch
    let runs: Vec<usize> = (0..3).map(|k| stretch(&mut out,&edges[k],vertex,feet[k],pv,fv[k])).collect();
    let sections: [Surface;3] = dirs.map(|d| Surface::Plane(Frame::about(centre,d)));
    let mut across: Vec<[usize;2]> = Vec::new();
    for (k,&(i,j)) in pairs.iter().enumerate() {
        let mut both = [0;2];
        for (m,f) in [i,j].into_iter().enumerate() {
            let c = meeting(&sections[k],faces[f],feet[k])?;
            if distance(c.point(c.inverse(touches[f])),touches[f]) > 1e3*tol {
                return Err(KernelError::failed(format!("a corner's section meets its {} away from the ball's touch",faces[f].kind())))
            }
            both[m] = stretch(&mut out,&c,feet[k],touches[f],fv[k],tv[f]);
        }
        across.push(both);
    }
    // the ball's arc in each section, from one touch to the other about the centre
    let arcs: Vec<usize> = pairs.iter().enumerate().map(|(k,&(i,j))| {
        arc_about(&mut out,centre,r,dirs[k],[touches[i],touches[j]],[tv[i],tv[j]])
    }).collect();
    // on each face, the piece toward the ball from it: outward, away from the ball, where the loop
    // starts
    for (i,name) in ["a","b","c"].into_iter().enumerate() {
        let (k0,k1) = ((i+2)%3,i);
        let es = [runs[k0],across[k0][1],across[k1][0],runs[k1]];
        let away = away_from(&out,faces[i],es[0],touches[i],toward[i]);
        face_out(&mut out,faces[i].clone(),away,&es,name)?;
    }
    // each section: foot, touch, arc, touch; the piece lies toward the vertex from it
    for k in 0..3 {
        face_out(&mut out,sections[k].clone(),dirs[k],&[across[k][0],arcs[k],across[k][1]],["near_ab","near_bc","near_ca"][k])?;
    }
    // the ball's triangle, its frame's poles and seam turned away from it; the piece outside it
    let middle = unit(scale(add(add(toward[0],toward[1]),toward[2]),-1.));
    let sphere = Surface::Sphere(Frame::new(centre,Frame::about(centre,middle).x,scale(middle,-1.)),r);
    face_out(&mut out,sphere,scale(middle,-1.),&arcs,"round")?;
    out.measure_tolerances();
    out.finish_checked(10.*tol)
}

/// The curve of where `a` and `b` meet through `p`: in closed form, or traced (a section of a
/// cone, two cylinders' saddle) within the box `within` (a corner's cell's).
fn meeting_through(a: &Surface,b: &Surface,p: V,(lo,hi): (V,V),tol: f64) -> Result<Curve,KernelError> {
    use super::ssi::{intersect,Ssi};
    let cs = match intersect(a,b,tol) {
        Ssi::Curves(cs) => cs,
        Ssi::Traced => super::ssi::trace(a,b,&[p],lo,hi,tol)?,
        Ssi::Same => return Err(KernelError::failed(format!("a corner where a {} and a {} lie on one surface",a.kind(),b.kind()))),
    };
    cs.into_iter().find(|c| distance(c.point(c.inverse(p)),p) <= 1e3*tol)
        .ok_or_else(|| KernelError::failed(format!("a corner where a {} and a {} meet away from it",a.kind(),b.kind())))
}

/// Where `c` crosses the plane through `o` square to `n`: Newton's steps along it from its point
/// nearest `seed`.
fn crossing_on(c: &Curve,o: V,n: V,seed: V) -> V {
    let mut t = c.inverse(seed);
    for _ in 0..64 {
        let (p,d) = (c.point(t),c.tangent(t));
        let along = dot(d,n);
        if along.abs() < 1e-300 { break }
        let step = dot(sub(p,o),n)/along;
        t -= step;
        if step.abs() <= 1e-15*(1.+t.abs()) { break }
    }
    c.point(t)
}

/// An edge of `out` along a stretch of `c` from `a` to `z` (the short way round a closed one).
fn stretch(out: &mut Editor,c: &Curve,a: V,z: V,va: VertexId,vz: VertexId) -> usize {
    let (t0,mut t1) = (c.inverse(a),c.inverse(z));
    if let Some(period) = c.period() { t1 = t0+around(t1-t0,-0.5*period,period); }
    if t0 <= t1 { out.edge(EdgeCurve::Curve(c.clone()),[t0,t1],[va,vz]).index() }
    else { out.edge(EdgeCurve::Curve(c.clone()),[t1,t0],[vz,va]).index() }
}

/// An edge of `out` along the ball's arc about `centre` in the plane square to `n`, from `t[0]` to
/// `t[1]` (vertices `v`), the short way.
fn arc_about(out: &mut Editor,centre: V,r: f64,n: V,t: [V;2],v: [VertexId;2]) -> usize {
    let x = unit(sub(t[0],centre));
    let z = if dot(cross(x,sub(t[1],centre)),n) >= 0. { n } else { scale(n,-1.) };
    let frame = Frame {o:centre,x,y:cross(z,x),z};
    let w = sub(t[1],centre);
    let end = dot(w,frame.y).datan2(dot(w,frame.x));
    out.edge(EdgeCurve::Curve(Curve::Circle(frame,r)),[0.,end],v).index()
}

/// The way out of a ball's cell through its face on `s`, read at the start of `out`'s edge `e`:
/// `s`'s normal there, turned away from the ball (`toward` the way from its touch `touch` to the
/// centre).
fn away_from(out: &Editor,s: &Surface,e: usize,touch: V,toward: V) -> V {
    let at = out.vertices()[out.edges()[e].v[0].index()].p;
    let g = unit(s.gradient(at));
    if dot(unit(s.gradient(touch)),toward) > 0. { scale(g,-1.) } else { g }
}

/// **A ball's patch where a run pivots at a crease that slants across the face across**
/// (`mitre_at`'s `Exit::Here`): the ball touching the walls `faces[0]` and `faces[1]`, meeting along
/// the crease, and the face across `faces[2]`, the crease leaving the cell between the two runs'
/// sections through the centre by `faces[0]`'s run's section, not by the face across (its vertex
/// there lies inside that run's piece). The cell: between the two sections,
/// under the face across, over the plane through the centre and the touches on both walls, out to
/// the walls each side of the crease, less the ball. Faces: `a`, `faces[0]`'s triangle (the
/// crease's crossings of its section and of that plane, the touch); `b`, `faces[1]`'s pentagon
/// (its meeting with the face across between the two sections, its touch, the crease); `c`, the
/// face across's triangle; `near_a` and `near_b`, the sections; `facet`, the plane; and `round`,
/// the ball's triangle. `vertex` is where the three meet, seeding their meetings.
fn pivot_cell(vertex: V,centre: V,r: f64,faces: [&Surface;3],tol: f64) -> Result<Brep,KernelError> {
    let touches: [V;3] = faces.map(|s| s.point(foot_settled(s,centre)));
    if touches.iter().any(|&t| (distance(t,centre)-r).abs() > 1e-6*(1.+r)) {
        return Err(KernelError::failed("a pivot's ball touches its faces nowhere"))
    }
    let toward: [V;3] = std::array::from_fn(|i| unit(sub(centre,touches[i])));
    let [ta,tb,tc] = touches;
    let reach = distance(vertex,centre)+2.*r;
    let within = (centre.map(|x| x-reach),centre.map(|x| x+reach));
    let meeting = |a: &Surface,b: &Surface,p: V| meeting_through(a,b,p,within,tol);
    // the planes: each section through the centre and the touches on its wall and across, and the
    // facet through the centre and both walls' touches, each facing out of the cell (away from
    // the other wall's touch, and from the touch across)
    let plane = |u: V,w: V,from: V| { let n = unit(cross(sub(u,centre),sub(w,centre))); if dot(n,sub(from,centre)) > 0. { scale(n,-1.) } else { n } };
    let (na,nb,nf) = (plane(tc,ta,tb),plane(tc,tb,ta),plane(ta,tb,tc));
    let [sa,sb,sf] = [na,nb,nf].map(|n| Surface::Plane(Frame::about(centre,n)));
    let (crease,rim) = (meeting(faces[0],faces[1],vertex)?,meeting(faces[1],faces[2],vertex)?);
    // where the crease crosses `a`'s section and the facet, and the rim each section
    let qa = crossing_on(&crease,centre,na,ta);
    let qf = crossing_on(&crease,centre,nf,scale(add(ta,tb),0.5));
    let (fa,fb) = (crossing_on(&rim,centre,na,tc),crossing_on(&rim,centre,nb,tc));
    // (each on the cell's side of the other planes: the crease crossing `a`'s section between the
    // rim and the touch, and the facet between the two touches)
    let off = |x: V,n: V| dot(sub(x,centre),n);
    if !(off(qa,nb) < 0. && off(qa,nf) < 0. && off(qf,na) < 0. && off(qf,nb) < 0. && off(fa,nb) < 0. && off(fb,na) < 0.) {
        return Err(KernelError::failed("a pivot's crease leaves its cell elsewhere than through its section"))
    }
    let mut out = Brep::editor();
    let [vta,vtb,vtc,vqa,vqf,vfa,vfb] = [ta,tb,tc,qa,qf,fa,fb].map(|p| out.vertex(p));
    let crease_e = stretch(&mut out,&crease,qa,qf,vqa,vqf);
    let rim_e = stretch(&mut out,&rim,fa,fb,vfa,vfb);
    let on = |out: &mut Editor,plane: &Surface,s: &Surface,a: V,z: V,va: VertexId,vz: VertexId| -> Result<usize,KernelError> {
        let c = meeting(plane,s,a)?;
        if distance(c.point(c.inverse(z)),z) > 1e3*tol {
            return Err(KernelError::failed(format!("a pivot's plane meets a {} away from its cell",s.kind())))
        }
        Ok(stretch(out,&c,a,z,va,vz))
    };
    let a_c = on(&mut out,&sa,faces[2],fa,tc,vfa,vtc)?;
    let a_b = on(&mut out,&sa,faces[1],fa,qa,vfa,vqa)?;
    let a_a = on(&mut out,&sa,faces[0],qa,ta,vqa,vta)?;
    let b_c = on(&mut out,&sb,faces[2],fb,tc,vfb,vtc)?;
    let b_b = on(&mut out,&sb,faces[1],fb,tb,vfb,vtb)?;
    let f_a = on(&mut out,&sf,faces[0],qf,ta,vqf,vta)?;
    let f_b = on(&mut out,&sf,faces[1],qf,tb,vqf,vtb)?;
    let arc_a = arc_about(&mut out,centre,r,na,[tc,ta],[vtc,vta]);
    let arc_b = arc_about(&mut out,centre,r,nb,[tc,tb],[vtc,vtb]);
    let arc_f = arc_about(&mut out,centre,r,nf,[ta,tb],[vta,vtb]);
    let aways = [(0,a_a),(1,rim_e),(2,rim_e)].map(|(i,e)| away_from(&out,faces[i],e,touches[i],toward[i]));
    face_out(&mut out,faces[0].clone(),aways[0],&[a_a,f_a,crease_e],"a")?;
    face_out(&mut out,faces[1].clone(),aways[1],&[rim_e,b_b,f_b,crease_e,a_b],"b")?;
    face_out(&mut out,faces[2].clone(),aways[2],&[a_c,rim_e,b_c],"c")?;
    face_out(&mut out,sa,na,&[a_c,a_b,a_a,arc_a],"near_a")?;
    face_out(&mut out,sb,nb,&[b_c,b_b,arc_b],"near_b")?;
    face_out(&mut out,sf,nf,&[f_a,f_b,arc_f],"facet")?;
    let middle = unit(scale(add(add(toward[0],toward[1]),toward[2]),-1.));
    let sphere = Surface::Sphere(Frame::new(centre,Frame::about(centre,middle).x,scale(middle,-1.)),r);
    face_out(&mut out,sphere,scale(middle,-1.),&[arc_a,arc_b,arc_f],"round")?;
    out.measure_tolerances();
    out.finish_checked(10.*tol)
}

/// A corner's cell's points besides its vertex and centre: the centre's feet on its three edges
/// (in `corner_sections`' order) and where the ball touches each face.
pub fn corner_points(vertex: V,centre: V,r: f64,toward: [V;3]) -> ([V;3],[V;3]) {
    let along = sub(centre,vertex);
    (corner_sections(vertex,centre,toward).map(|e| add(vertex,scale(e,dot(along,e)))),toward.map(|m| sub(centre,scale(m,r))))
}

/// The directions of a corner's three edges from `vertex` toward the feet of `centre` on them —
/// each square to two faces' `toward`, in the order (0, 1), (1, 2), (2, 0) — the normals of its
/// sections through the centre.
fn corner_sections(vertex: V,centre: V,toward: [V;3]) -> [V;3] {
    let along = sub(centre,vertex);
    [(0,1),(1,2),(2,0)].map(|(i,j)| { let e = unit(cross(toward[i],toward[j])); if dot(e,along) < 0. { scale(e,-1.) } else { e } })
}
