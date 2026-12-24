//! **The contact's road under any motion** (#880 T1d): the candidates of the closed solid a tool
//! sweeps under a rigid motion no constant twist takes — a frame along a path, two turns at once, a
//! screw whose lead grows — read as the contact's road reads them under a constant twist
//! (`contacts::candidates`), and trimmed by the same membership (`trim::trim`).
//!
//! Under such a motion no contact stands still on the tool: at each instant `s` the motion is a
//! screw (Mozzi–Chasles), its twist read on the tool (`Twist::body`), and the tool touches its sweep
//! where its outward normal is square to that twist's velocity, `n · v_s(x) = 0`. **The contact is
//! read per tool** (`contact`): on a polyhedral tool `n · v` is affine over each face, so
//!
//! - **a face's chord**: the face's contact is the line of its plane where `n · v` vanishes, within
//!   the face — a chord from one of its edges to another, each end the root of the face's `n · v`
//!   along that edge — less what the face's own neighbouring instants bury, past the fold of the
//!   wall its plane sweeps (`Tool::fold`, #942 T1d-hypoid): a chord wholly there left out, one the
//!   fold crosses ending at it;
//! - **a sharp edge's stretch** (L2's rule): the edge bounds the sweep where its two faces' `n · v`
//!   differ in sign — affine along it, so between their roots, or a vertex — each end where one
//!   face's chord reaches the edge, or a vertex.
//!
//! So each instant's contact is closed polygons, each chord running on into the stretch of the edge
//! it ends on and each stretch into the next edge's at a vertex. Its **shape** — which pieces, and
//! what each end is — changes only at instants (`events`) where a root passes a vertex or two meet,
//! found by halving the roll between two readings that differ. Between two such instants each piece
//! is a **wall whose ends move with the roll** (`family::Sheet`, a line from end to end): at each
//! station its ends are read where the motion has the tool, and between stations each number is the
//! quintic through six of them, piece by piece, held to a ten-billionth of the tool where the motion
//! is read between them (`walls`). Every wall of a stretch of the roll is read at the same stations,
//! so two pieces sharing an end share their rail exactly, and a piece reaching the next stretch
//! meets the wall it runs on into along a rim.
//!
//! The candidates are those walls and **the tool at each end of the roll**. What is known of their
//! meetings is given (`topo::Given`): two walls sharing an end, that end's path, a rail of both;
//! a wall and the one it runs on into past an instant, its rim there; and each wall's whole meeting
//! with each face of the tool at either end (`contacts::pose_meeting`, read in its own parameters,
//! its rim there where it touches the face its section lies on: a chord touching its face, a stretch
//! crossing its two). A vertex enters nothing, and the trim keeps of each wall what bounds the sweep.
//!
//! **The road `closed` asks where K2 cannot read a tool** (`closed::general_built`): a tool no
//! convex solid of revolution, every face a plane and every edge a line, under a motion no constant
//! twist takes and keeping no plane. A bar under a screw whose lead grows builds, cut from its rod to
//! the bench's volume at 7.5e-11: its two vertical edges at one radius each sweep the one cylinder,
//! taken as that cylinder (`on_a_cylinder`, its faces' parameters its edges inverted onto it), so the
//! trim knows them as one surface; and its bottom edge's strip is cut where it leaves the bar posed at
//! the start (the branch from the rim's corner in `contacts::pose_meeting`, each end at its own
//! nearest corner).
//!
//! **The tumbling cube** (brep-bench, ±75°) has edge fans that cross themselves. We split
//! them into runs and give the trim the crossing between runs (`crossed`, #942 T1d-cube).
//! Two fans can also meet again beside their shared vertex's path (`beside_rails`). Near a
//! fold the nearest edge in space can belong to a different leaf. `Located::face_place`
//! checks for this before relying on a local side test during membership queries.
//!
//! **The straight bevel's tooth swept whole** remains a limitation. Its toe and heel slide
//! in their own planes as it passes the middle of its mesh (`slides`, #1040). We take the
//! limits on either side and pose them as candidates of their own. The trim refuses a cap's
//! wall just past the slide with "a family has a hole in no piece". The cut from its blank
//! (brep-bench's `straight-bevel-gear-cut-by-its-pinion`) succeeds because the motion holds O
//! still and the caps never enter the shell containing the blank (`candidates_within`).
//!
//! A straight edge can touch along its whole length at one instant. Its first variation
//! selects the limiting contact on either side (`Tool::edge_contact`). Persistent or
//! higher-order coincidences with no resolved first variation remain unsupported, as do
//! nonplanar faces and nonlinear edges on this path.
use crate::family::{Rail,Rim,Run,Sheet};
use crate::geom::{Curve,Frame,Rigid,Surface};
use crate::query::Located;
use crate::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,Pcurve,VertexId};
use crate::trajectory::{Trajectory,Twist};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};
use super::closed::Unbuilt;
use std::sync::Arc;
use crate::tolerant::Tol;

type V = [f64;3];

/// A sheet's box of parameters: its faces' together (`Located::parameter_box`).
pub(super) fn parameters(b: &Brep,tol: f64) -> [[f64;2];2] { parameters_of(&Located::new(b,tol)) }

/// `parameters` of a sheet located already.
fn parameters_of(located: &Located) -> [[f64;2];2] {
    let mut out = [[f64::INFINITY,f64::NEG_INFINITY];2];
    for f in 0..located.b.faces().len() {
        let [lo,hi] = located.parameter_box(f);
        for k in 0..2 { out[k] = [out[k][0].min(lo[k]),out[k][1].max(hi[k])] }
    }
    out
}

/// **Where two walls sharing a rail cross elsewhere** (`candidates`): seeded where an edge of either
/// wall crosses the other's surface farther than twice the tolerance from every rail (a seed on a
/// rail and the rail each on the meeting within it, #942 F6), met
/// through both within their shared box by the kernel's one fallback (`meeting::through`: traced in
/// space, and where that is refused as shallow marched in both walls' parameters), each seed on its
/// own, and kept where some point of the curve stands that far off the rails. None where nothing
/// seeds, or every seed is refused.
/// The least sine of the angle an edge's fan and the wall of a face of it meet at where a crossing
/// beside the path they touch along is seeded (`beside_rails`).
pub(super) const SHALLOWEST: f64 = 1e-2;

pub(super) fn beside_rails(a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rails: &[Curve],shallowest: f64,tol: f64) -> Vec<Curve> {
    let seeds = beside_seeds(a,sa,b,sb,rails,shallowest,tol);
    trace_beside(a,sa,b,sb,rails,tol,seeds,&[])
}

/// `beside_rails`, met the other way about where one way gives nothing: a march steps through the first
/// sheet's parameters, and beside a corner two walls touch at one of them can carry it where the
/// other, all but singular at its fold, does not (a tapered worm's crest edge and the flank's wall
/// it has just left, #1104).
pub(super) fn beside_rails_either_way(a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rails: &[Curve],tol: f64) -> Vec<Curve> {
    let Some(seeds) = beside_seeds(a,sa,b,sb,rails,0.,tol) else { return Vec::new() };
    let one = trace_beside(a,sa,b,sb,rails,tol,Some(Seeds {points:seeds.points.clone(),..seeds}),&[]);
    if one.is_empty() { trace_beside(b,sb,a,sa,rails,tol,Some(seeds),&[]) } else { one }
}

/// How near a corner both walls share a branch's end stands, of the branch's own length, to be
/// marched on to it (`ended_at_corners`).
pub(super) const SHORT: f64 = 1./64.;

struct Seeds { points: Vec<V>,lo: V,hi: V }

fn beside_seeds(a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rails: &[Curve],shallowest: f64,tol: f64) -> Option<Seeds> {
    let (la,ha) = a.bounds();
    let (lb,hb) = b.bounds();
    let (lo,hi): (V,V) = (std::array::from_fn(|k| la[k].max(lb[k])-tol),std::array::from_fn(|k| ha[k].min(hb[k])+tol));
    if (0..3).any(|k| lo[k] > hi[k]) { return None }
    let off_rails = |p: V| rails.iter().all(|r| distance(r.point(r.inverse(p)),p) > 2.*tol);
    let clock = crate::util::clock::Instant::now();
    let mut seeds: Vec<V> = Vec::new();
    // (each edge met with the other sheet's surface only where it passes through that sheet's box:
    // a crossing of the sheet is in its box — the tapered thread's whole turn, a wall's rims and
    // rails met with its fans' whole surfaces, 700 core-seconds seeding nothing)
    for (from,onto,(ol,oh)) in [(a,sb,(lb,hb)),(b,sa,(la,ha))] {
        for e in from.edges() {
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            // (an edge lying along a rail — a wall's own rail on the fan it touches — seeds nothing
            // the rail does not hold, and met with a surface it lies on its every point is a root)
            if (0..=8).all(|k| !off_rails(c.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.))) { continue }
            let (el,eh) = c.bounds(e.t);
            if (0..3).any(|k| el[k] > oh[k]+tol || eh[k] < ol[k]-tol) { continue }
            if let crate::query::Meets::At(roots) = crate::query::curve_surface_within(c,e.t,onto,Tol::new(tol),(ol,oh),tol) {
                // (a seed within its meeting's reach of a rail is a point of the rail, read there: its
                // trace is the rail again, kept nowhere — the rail lies on both sheets, an edge of
                // either crossing the other there, and a root off it by more than twice the
                // tolerance where the sheets meet at an angle within a few degrees)
                seeds.extend(roots.iter().map(|&(t,_)| c.point(t)).filter(|&p| {
                    let sine = crate::util::space::norm(cross(unit(sa,p),unit(sb,p)));
                    sine > shallowest && rails.iter().all(|r| distance(r.point(r.inverse(p)),p) > (2.*tol).max(crate::tolerant::on_meeting(tol,sine)))
                }));
            }
        }
    }
    if crate::timing() { eprintln!("general: beside rails seeded in {:?}",clock.elapsed()) }
    if crate::debug() { eprintln!("general: beside rails from {:?}: {} seeds {:?}",rails.first().and_then(|r| crate::geom::curve_domain(r).map(|d| r.point(d[0]))),seeds.len(),seeds) }
    (!seeds.is_empty()).then_some(Seeds {points:seeds,lo,hi})
}

fn trace_beside(a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rails: &[Curve],tol: f64,seeds: Option<Seeds>,known: &[(V,Curve)]) -> Vec<Curve> {
    let Some(Seeds {points:seeds,lo,hi}) = seeds else { return Vec::new() };
    let off_rails = |p: V| rails.iter().all(|r| distance(r.point(r.inverse(p)),p) > 2.*tol);
    // (each seed met on its own, one already on a branch met skipped: where the march in space is
    // refused — two fans all but tangent, the cube tumbling 75°, meeting at 0.02° where the branch
    // reaches the pinch a third's rail starts at — the one fallback marches it in the two sheets'
    // own parameters, and a seed it refuses leaves the others' branches as they are)
    let (da,db) = (parameters(a,tol),parameters(b,tol));
    let mut traced: Vec<Curve> = Vec::new();
    for &p in &seeds {
        // (a seed on a branch met already: within the reach a point of two surfaces meeting at
        // their angle there has of their meeting, `tolerant::on_meeting` — the two fans of the cube
        // tumbling 75° meeting so shallowly that a second seed's trace of one branch ran 4e-7 off
        // the first, and the two laid side by side closed no face, #942 T1d-cube)
        let sine = crate::util::space::norm(cross(sa.gradient(p),sb.gradient(p)));
        let reach = crate::tolerant::on_meeting(tol,sine);
        // A prebuilt curve has not yet been reached by this march.
        // Require coincidence on the curve itself, without widening
        // by the inverse sine near a tangency.
        let on = known.iter().any(|(_,c)| distance(c.point(c.inverse(p)),p) <= Tol::new(tol).on_curve()) ||
            traced.iter().any(|c| distance(c.point(c.inverse(p)),p) <= reach);
        if on { continue }
        match crate::meeting::through(sa,da,sb,db,&[p],lo,hi,Tol::new(tol)) {
            Ok(t) => traced.extend(t),
            Err(e) => if crate::debug() { eprintln!("general: beside rails, the meeting through {p:?} refused: {e}") },
        }
    }
    let kept: Vec<Curve> = traced.into_iter().filter(|c| {
        let Some([t0,t1]) = crate::geom::curve_domain(c) else { return false };
        (0..=16).any(|k| off_rails(c.point(t0+(t1-t0)*k as f64/16.)))
    }).collect();
    if crate::debug() { for c in &kept { let d = crate::geom::curve_domain(c).unwrap_or([0.,1.]); eprintln!("general: beside a rail, a {} from {:?} to {:?}",c.kind(),c.point(d[0]),c.point(d[1])) } }
    kept
}

/// **A branch beside a rail ends on it where the two walls touch** (#942 T1d-cube): two branches
/// of one meeting cross only where its two surfaces are tangent, so a branch beside the rail two
/// edges' fans share reaches the rail where they touch — and there the trace, its surfaces meeting
/// ever more shallowly, stops short or runs on along the rail (the cube tumbling 75°: its two
/// fans' branch ran 3.95e-6 past the corner they touch at, two thousand tolerances, at a sine of
/// 7e-7, and hung in the face as a slit). An end within its meeting's reach of a rail
/// (`tolerant::on_meeting`) is carried to the rail's point where the walls' normals turn past each
/// other — where `(nₐ × n_b) · r′` changes sign, within that reach along it — and the curve cut
/// there; an end with no such point is left as traced.
///
/// The two fans touch where the corner's velocity lies in the face holding both edges, an instant
/// the face turns and the contact changes, where the road cuts its stretches: so a corner of
/// either wall on the rail nearer that root than the end stood is the touch, as the road placed it
/// (the root, read through two numerical feet, 5e-9 off it, past the pool's tolerance). (Not for
/// one fan's stretches meeting each other: their walls are one sheet across the rim they share,
/// the sine along it nought throughout, and its sign there rounding's.)
pub(super) fn ended_on_rails(c: Curve,a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rails: &[Curve],tol: f64) -> Curve {
    use crate::util::space::{norm,normalised};
    ended_on(c,a,b,tol,"where the walls touch",&|p: V| {
        let reach = reach(sa,sb,p,tol);
        rails.iter().find_map(|r| {
            let [r0,r1] = crate::geom::curve_domain(r)?;
            let f = r.inverse(p);
            if distance(r.point(f),p) > reach { return None }
            // the sine of the walls' angle, signed along the rail
            let signed = |s: f64| { let (q,d) = r.d1(s); dot(cross(unit(sa,q),unit(sb,q)),normalised(d).unwrap_or([0.;3])) };
            let w = reach/norm(r.d1(f).1).max(1e-300);
            let s = changed(signed,f,[(f-w).max(r0),(f+w).min(r1)]).or_else(|| {
                // At the end of the motion there is no second side
                // on which to bracket a sign change. Require a shared
                // corner and tangent regular fans at the endpoint.
                if ![sa,sb].iter().all(|s| s.defined::<Sheet>().is_some_and(|h| matches!(h.run,Run::Line))) {
                    return None
                }
                [r0,r1].into_iter().filter(|&s| {
                    let q = r.point(s);
                    distance(p,q) <= reach && dot(unit(sa,q),unit(sb,q)).abs() > 1.-1e-12 &&
                        [a,b].iter().all(|wall| wall.vertices().iter().any(|v| distance(v.p,q) <= tol))
                }).min_by(|x,y| (x-f).abs().total_cmp(&(y-f).abs()))
            })?;
            let q = r.point(s);
            (distance(q,p) <= reach).then_some((q,Some(r)))
        })
    })
}

/// **A branch ends at the corner two walls share where it is born there** (#1068): two walls'
/// crossing beside the rail they share is born where they touch, and where that is a corner of both
/// — the instant a fold enters a contact curve at the root it shares with its neighbour, where the
/// curve's wall is parted (`smooth`'s bands) — the trace, its walls meeting ever more shallowly,
/// stops short of it (the spiroid's flank wall and its neighbour's, 1.1e-5 short: the crossing laid
/// through one point, and neither wall parted by it), and the rail's own touch is past its end. An
/// end within its meeting's reach of a corner both walls share (`corners`) is the corner; one nearer
/// it than `short` of the branch's own length (`SHORT`) is marched on to it in both walls' parameters
/// (`marched`), or, the walls turned from each other short of it by their fit, laid over one of them
/// (`laid`), what carries it there a curve of its own. How short of the corner the trace stops is
/// the march's last step, not the tolerance — the same thread cut at its ends a rounding apart
/// stopped 1.0e-5 and 1.3e-5 short, the reach 1.2e-5 — and is no reading of where the branch goes;
/// nor is the way the trace runs at its end: meeting at 0.03°, its last step falls either way (a
/// worm tapered 3.5° stopped 0.114 short of the corner, its end's tangent toward it or, a wall
/// 1e-13 off, straight back, #1104).
pub(super) fn ended_at_corners(c: Curve,a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,corners: &[V],short: f64,tol: f64) -> Vec<Curve> {
    let mut c = ended_on(c,a,b,tol,"at a corner both walls share",&|p: V| {
        let reach = reach(sa,sb,p,tol);
        corners.iter().copied().filter(|&q| distance(q,p) <= reach).min_by(|x,y| distance(*x,p).total_cmp(&distance(*y,p))).map(|q| (q,None))
    });
    let mut more = Vec::new();
    for &q in corners {
        let Some([t0,t1]) = crate::geom::curve_domain(&c) else { break };
        // the end nearer the corner, and `short` of the branch's length there
        let (p,within) = [(t0,t0+(t1-t0)*short),(t1,t1-(t1-t0)*short)].map(|(t,inner)| (c.point(t),distance(c.point(t),c.point(inner))))
            .into_iter().min_by(|x,y| distance(x.0,q).total_cmp(&distance(y.0,q))).unwrap();
        if distance(p,q) > within || distance(p,q) <= ON*tol { continue }
        let boxes = [a,b].map(|w| parameters_of(&Located::new(w,tol)));
        let (kept,end) = marched(c.clone(),[sa,sb],boxes,q,within,tol);
        if let Some(end) = end { c = kept; more.push(end); continue }
        let Some(end) = laid([sa,sb],p,q,tol) else { continue };
        if crate::debug() { eprintln!("general: a branch laid {:.3e} on to the corner both walls share, {q:?}",distance(p,q)) }
        more.push(end);
    }
    std::iter::once(c).chain(more).collect()
}

/// **A branch beside the path an edge's fan and its face's wall share, carried on to the corner it
/// is born at** (#942 T1d-hypoid): the crossing of the two walls away from their path is born at an
/// end of a run of it — where the face's fold passes the edge, or the face's chord there is born or
/// dies — a corner of both walls' strips (`births`), and the trace, its walls meeting ever more
/// shallowly toward it, stops short (the hypoid's flank and its toe edge's fan, 2e-3 short; its
/// heel's, 2.4e-3, a corner of the fan's strip left unparted and the boundary open along its rim).
/// From an end within `REACHED` of the tool's size of such a corner the branch is marched on to it
/// in both walls' parameters: one wall's roll stepped from the end's to the corner's, the other
/// three numbers of `a(u, s) = b(u′, s′)` found by Newton from the last pair, until Newton no longer
/// settles beside the corner, where the two walls' path and the branch come together; and laid as a
/// polyline through the pairs solved, each chord halved until its middle stands within a quarter of
/// the tolerance of the meeting's own point there, and on to the corner. A pair is taken only within
/// both walls' stretches of `u` (`boxes`, each wall's `[u, s]` box): past them lies the edge's path
/// carried on over the sheet its face's fold buries, which leaves the corner the branch's way. The branch is given whole,
/// its carried part a curve of its own sharing its end; an end that does not reach its corner so
/// is left as it was traced.
fn completed(c: Curve,[sa,sb]: [&Surface;2],located: &[Located;2],boxes: [[[f64;2];2];2],births: &[V],size: f64,tol: f64)
    -> Vec<Curve> {
    let mut c = c;
    let mut more: Vec<Curve> = Vec::new();
    for &q in births {
        if let Some((kept,end)) = ended_on_rail(&c,[sa,sb],located,boxes,q,size,tol) {
            c = kept;
            more.extend(end);
            continue
        }
        let (kept,end) = marched(c,[sa,sb],boxes,q,REACHED*size,tol);
        c = kept;
        more.extend(end);
    }
    std::iter::once(c).chain(more).collect()
}

/// `completed`'s march of the branch `c` on to the corner `q` it is born at, where it passes or stops
/// within `within` of it: the branch, cut where it passes the corner or strays off either wall, and
/// what carries it on to the corner, if anything does.
fn marched(mut c: Curve,[sa,sb]: [&Surface;2],boxes: [[[f64;2];2];2],q: V,within: f64,tol: f64) -> (Curve,Option<Curve>) {
    let Some([t0,t1]) = crate::geom::curve_domain(&c) else { return (c,None) };
    // where the branch passes nearest the corner: read at points along it, then by its inverse
    let n = 512;
    let tq = (0..=n).map(|k| t0+(t1-t0)*k as f64/n as f64).min_by(|x,y| distance(c.point(*x),q).total_cmp(&distance(c.point(*y),q))).unwrap();
    let tq = { let t = c.inverse(q).clamp(t0,t1); if distance(c.point(t),q) < distance(c.point(tq),q) { t } else { tq } };
    let gap = distance(c.point(tq),q);
    if gap > within { return (c,None) }
    // (a branch passing the corner and running on beside the walls' path, where the two touch,
    // cut there: what runs on is that path traced again — the hypoid's heel, its branch run
    // 5e-4 of the roll past its corner along the path and laid over it, the strip beyond the
    // corner left unparted)
    let length = |a: f64,b: f64| (0..64).map(|k| distance(c.point(a+(b-a)*k as f64/64.),c.point(a+(b-a)*(k+1) as f64/64.))).sum::<f64>();
    // the side kept: away from the corner, the longer
    let inward = if tq <= t0 { 1. } else if tq >= t1 { -1. } else if length(t0,tq) >= length(tq,t1) { -1. } else { 1. };
    // (and from there back along it to where the trace lies on both walls, to their
    // fit: beside the corner the two walls meet ever more shallowly and the trace strays —
    // the hypoid's toe, its branch passing its corner 9.9e-6 off the flank's wall — the rest
    // carried on to the corner by the march, which holds to both)
    let on_both = |t: f64| { let p = c.point(t); [sa,sb].iter().all(|s| distance(s.point(s.inverse(p)),p) <= crate::tolerant::ON_CURVE*tol) };
    let far = if inward > 0. { t1 } else { t0 };
    let Some(tc) = (0..=256).map(|k| tq+(far-tq)*k as f64/256.).find(|&t| on_both(t)) else { return (c,None) };
    if tc != t0 && tc != t1 {
        let keep = if inward > 0. { [tc,t1] } else { [t0,tc] };
        match &c {
            Curve::BSpline(b) => c = Curve::BSpline(Arc::new(b.segment(keep))),
            _ => return (c,None),
        }
    }
    if distance(c.point(tc.clamp(t0,t1)),q) <= ON*tol { return (c,None) }
    let Some([k0,k1]) = crate::geom::curve_domain(&c) else { return (c,None) };
    let p = [c.point(k0),c.point(k1)].into_iter().min_by(|x,y| distance(*x,q).total_cmp(&distance(*y,q))).unwrap();
    match carried(sa,sb,boxes,p,q,tol) {
        Some(m) => {
            if crate::debug() { eprintln!("general: a branch carried {gap:.3e} on to the corner it is born at, {q:?}") }
            (c,Some(m))
        }
        None => {
            if crate::debug() { eprintln!("general: a branch {gap:.3e} short of the corner {q:?} not carried there") }
            (c,None)
        }
    }
}

/// **A branch beside a rail it cannot be told from ends on the rail** (#1038): toward the corner it
/// is born at, the two walls meet ever more shallowly, and a point within the tolerance of both
/// stands anywhere within `tol / sine` of their meeting across it. An edge of either wall running
/// from the corner within the tolerance of the other wall is, that far, a curve of their meeting as
/// the kernel reads one, and the branch beside it, within its meeting's reach of it (`reach`), is
/// that edge again: which side of it a trace falls there is rounding's (the hypoid's toe, its fan's
/// crossing with its flank's wall traced 2.8e-5 across the fan's rail where the meeting stands
/// 3e-6 inside it, the piece carried on to the corner read out of the fan's face and not laid, the
/// fan's face left whole). So the branch is ended on the edge, at `P`, where the edge leaves the
/// other wall by `ON_RAIL` of the tolerance (the other wall's foot walked out from the corner's
/// own, on the sheet of its faces), and runs on to the corner along the edge, a polyline within a
/// quarter of the tolerance of it — a span of one face's boundary, on that face (`boolean`'s
/// `kept`), and laid in the other — so both faces part at `P`, a vertex they share. Of the edges of
/// a face of either wall through the corner, the one lying on the other wall farthest out from it,
/// not the whole of its length (the walls' path, which leaves the corner another way). The branch
/// is kept from its far end to `s`, the first point out from its point nearest `P` standing inside
/// the faces of both walls (`Place::In`) whose chord to `P` holds, and ended by that chord; a branch
/// stopping short of `P` is marched on to it (`carried`). **Taken only where what it gives holds,
/// read as the trim reads it** (`Located::face_place`, the walls' distances read on their faces'
/// own sheets): `P` in or on both walls' faces; each vertex of the stretch within the tolerance of
/// the other wall and in or on its faces; `s` in both walls' faces; the chord, at 65 points, within
/// `ON_CURVE` tolerances of both walls and in or on both walls' faces; the march, at 17 points, in
/// or on both. So no span it gives is dropped as out of a face. Where that fails it gives nothing,
/// and the branch is left to `completed`'s march: the side is not decided — moved across the
/// meeting by a quarter to three quarters of its reach, the hypoid's toe crossing is ended at one
/// offset of six (`the_toes_crossing_ends_on_its_rail_whichever_side_it_falls`, red). The branch,
/// then its end and the edge's stretch as curves of their own; none where no edge so lies on the
/// other wall or what it gives does not hold.
#[allow(clippy::type_complexity)]
fn ended_on_rail(c: &Curve,[sa,sb]: [&Surface;2],located: &[Located;2],boxes: [[[f64;2];2];2],q: V,size: f64,tol: f64)
    -> Option<(Curve,Vec<Curve>)> {
    use crate::query::Place;
    use crate::tolerant::ON_CURVE;
    let Curve::BSpline(spline) = c else { return None };
    let [t0,t1] = crate::geom::curve_domain(c)?;
    let (tq,gap) = nearest_along(c,[t0,t1],q);
    if gap > REACHED*size { return None }
    let walls: [(&Brep,&Surface);2] = [(&located[0].b,sa),(&located[1].b,sb)];
    let faces: [Vec<usize>;2] = std::array::from_fn(|w| (0..walls[w].0.faces().len()).filter(|&f| walls[w].0.faces()[f].surface == *walls[w].1).collect());
    // each wall's foot of the corner on its faces' own sheet: at the vertex there, by a use's
    // parameters (the global inverse beside a fold may take the layer folded beneath)
    let corner = |w: usize| -> Option<[f64;2]> {
        let (br,_) = walls[w];
        faces[w].iter().flat_map(|&f| br.faces()[f].loops.iter().flatten().map(move |u| (f,u))).find_map(|(f,u)| {
            let e = &br.edges()[u.edge.index()];
            let i = (0..2).find(|&i| distance(br.vertices()[e.v[i].index()].p,q) <= ON*tol)?;
            Some(u.pcurve.at(e.t[i],e,&br.faces()[f].surface,br.vertices()))
        })
    };
    let at_q = [corner(0)?,corner(1)?];
    // (in if in any face of the wall, else on if on any: a wall's faces read no start a thread kept
    // before — sheets of a family read cold, their pcurves lines and curves of their own, a
    // cylinder's in closed form — so a face not read past one it is in changes nothing after)
    let place = |k: usize,x: V| -> Place {
        let mut on = false;
        for &f in &faces[k] {
            match located[k].face_place(f,x) {
                Place::In => return Place::In,
                Place::On => on = true,
                Place::Out => {}
            }
        }
        if on { Place::On } else { Place::Out }
    };
    // a point's distance from wall `w`'s faces: the nearest of its feet in or on them — by Newton
    // from `hint` (which it moves on to the foot taken) and, `held`, where that stands farther than
    // `ON_CURVE` tolerances, by Newton from a grid over the faces' parameters — or infinite where
    // none is in them. Newton stalls on a fold, its rates parallel (the toe's: a point along a
    // chord 1.6e-6 from the flank's fold rail read 1.6e-6 off from the rail's foot), and may take
    // the layer the fold buries, which is out of the faces. (Not the wall's inverse: it starts from
    // the last foot this thread found, and a reading here moved where later ones elsewhere settle.
    // Not `held`, a distance read too far stops the walk out along an edge sooner: `P` nearer the
    // corner, as sound.)
    let read = |w: usize,p: V,hint: &mut [f64;2],held: bool| -> f64 {
        let s = walls[w].1;
        let inside = |uv: &[f64;2]| place(w,s.point(*uv)) != Place::Out;
        let nearest = |feet: Vec<[f64;2]>| feet.into_iter().filter(inside)
            .map(|uv| (uv,distance(s.point(uv),p))).min_by(|x,y| x.1.total_cmp(&y.1));
        let mut near = nearest(s.foot_from(p,*hint).into_iter().collect());
        if held && near.is_none_or(|(_,d)| d > ON_CURVE*tol) {
            let grid = faces[w].iter().flat_map(|&f| {
                let [lo,hi] = located[w].parameter_box(f);
                (0..=8).flat_map(move |i| (0..=8).map(move |j| [lo[0]+(hi[0]-lo[0])*i as f64/8.,lo[1]+(hi[1]-lo[1])*j as f64/8.]))
            }).filter_map(|g| s.foot_from(p,g));
            near = nearest(near.map(|(uv,_)| uv).into_iter().chain(grid).collect());
        }
        match near { Some((uv,d)) => { *hint = uv; d } None => f64::INFINITY }
    };
    let within = ON_RAIL*tol;
    // the edge of a face of either wall through the corner lying on the other wall farthest out from
    // it: `P`, its wall, the edge's parameters at `P` and at the corner, and both walls' feet at `P`
    let mut best: Option<(V,usize,&Curve,f64,f64,[[f64;2];2])> = None;
    for w in 0..2 {
        let own = walls[w].0;
        for e in own.edges() {
            let EdgeCurve::Curve(r) = &e.curve else { continue };
            let ends = e.v.map(|v| own.vertices()[v.index()].p);
            let Some(i) = (0..2).find(|&i| distance(ends[i],q) <= ON*tol) else { continue };
            let (from,to) = (e.t[i],e.t[1-i]);
            let mut hint = at_q[1-w];
            let mut off = |t: f64| -> f64 { read(1-w,r.point(t),&mut hint,false) };
            let steps = 256;
            let Some(k) = (1..=steps).find(|&k| !(off(from+(to-from)*k as f64/steps as f64) <= within)) else { continue };
            let (mut lo,mut hi) = (from+(to-from)*(k-1) as f64/steps as f64,from+(to-from)*k as f64/steps as f64);
            let mut kept = hint;
            for _ in 0..48 {
                let m = 0.5*(lo+hi);
                let mut h = kept;
                if read(1-w,r.point(m),&mut h,false) <= within { (lo,kept) = (m,h) } else { hi = m }
            }
            let p = r.point(lo);
            if distance(p,q) <= ON*tol { continue }
            // (the edge's own wall's parameters at `P`, by its use's)
            let Some(own_p) = faces[w].iter().flat_map(|&f| own.faces()[f].loops.iter().flatten().map(move |u| (f,u)))
                .find(|(_,u)| std::ptr::eq(&own.edges()[u.edge.index()],e)).map(|(f,u)| u.pcurve.at(lo,e,&own.faces()[f].surface,own.vertices())) else { continue };
            let mut at_p = [[0.;2];2];
            (at_p[w],at_p[1-w]) = (own_p,kept);
            if best.as_ref().is_none_or(|x| distance(p,q) > distance(x.0,q)) { best = Some((p,w,r,lo,from,at_p)) }
        }
    }
    let (p,w,r,tp,tr,at_p) = best?;
    let declined = |why: &str| { if crate::debug() { eprintln!("general: a branch beside the rail {:.3e} from the corner {q:?} not ended on it: {why}",distance(p,q)) } };
    if (0..2).any(|k| place(k,p) == Place::Out) { declined("its end out of a wall's faces"); return None }
    // the edge from `P` to the corner, each chord halved until its middle stands within a quarter of
    // the tolerance of the edge; each vertex on the other wall and in or on its faces
    let at = |t: f64| (t,r.point(t));
    let mut ts: Vec<(f64,V)> = (0..=16).map(|k| at(tp+(tr-tp)*k as f64/16.)).collect();
    for _ in 0..24 {
        let mut finer = vec![ts[0]];
        for x in ts.windows(2) {
            let m = at(0.5*(x[0].0+x[1].0));
            if distance(scale(add(x[0].1,x[1].1),0.5),m.1) > 0.25*tol { finer.push(m) }
            finer.push(x[1]);
        }
        if finer.len() == ts.len() { break }
        ts = finer;
    }
    let pts: Vec<V> = ts.into_iter().map(|(_,x)| x).collect();
    let mut hint = at_p[1-w];
    if !pts.iter().all(|&x| place(1-w,x) != Place::Out && read(1-w,x,&mut hint,true) <= tol) {
        declined("the edge's stretch off the other wall or out of its faces");
        return None
    }
    let stretch = polyline(&pts,false)?;
    let reach_p = reach(sa,sb,p,tol);
    let (sp,near) = nearest_along(c,[t0,t1],p);
    // a chord from `x` to `P` within `ON_CURVE` tolerances of both walls, by feet walked from `P`'s,
    // and in or on both walls' faces, at 65 points
    let chord_holds = |x: V| -> bool {
        let mut h = at_p;
        (0..=64).all(|j| {
            let y = add(p,scale(sub(x,p),j as f64/64.));
            (0..2).all(|k| place(k,y) != Place::Out && read(k,y,&mut h[k],true) <= ON_CURVE*tol)
        })
    };
    let mut end = Vec::new();
    let kept = if near <= 2.*reach_p && sp != tq {
        // (out from the point nearest `P`, away from the corner: the first standing in both walls'
        // faces whose chord to `P` holds, read at geometrically spread fractions of the way to the
        // branch's far end)
        let far = if tq >= sp { t0 } else { t1 };
        let Some(at) = (0..=48).map(|k| sp+(far-sp)*(if k == 0 { 0. } else { 1e-6*10f64.powf(6.*k as f64/48.) }))
            .find(|&t| { let x = c.point(t); (0..2).all(|k| place(k,x) == Place::In) && chord_holds(x) }) else {
            declined("no point of the branch beside it in both faces with a chord to it on both walls");
            return None
        };
        let keep = if far == t0 { [t0,at] } else { [at,t1] };
        if !(keep[1] > keep[0]) { return None }
        let s = c.point(at);
        if distance(s,p) > tol { end.push(polyline(&[s,p],true)?) }
        if crate::debug() { eprintln!("general: a branch ended on the rail it runs beside, {:.3e} from the corner {q:?}, a chord {:.3e} long",distance(p,q),distance(s,p)) }
        Curve::BSpline(Arc::new(spline.segment(keep)))
    } else {
        // (stopping short of `P`: its end nearer the corner, standing farther from it than `P` does)
        let e = if distance(c.point(t0),q) <= distance(c.point(t1),q) { c.point(t0) } else { c.point(t1) };
        if distance(e,q) <= distance(p,q) { return None }
        let m = carried(sa,sb,boxes,e,p,tol)?;
        let [m0,m1] = crate::geom::curve_domain(&m)?;
        if !(0..=16).all(|j| { let x = m.point(m0+(m1-m0)*j as f64/16.); (0..2).all(|k| place(k,x) != Place::Out) }) {
            declined("the march on to it out of a wall's faces");
            return None
        }
        if crate::debug() { eprintln!("general: a branch carried {:.3e} on to the rail {:.3e} from the corner {q:?}",distance(e,p),distance(p,q)) }
        end.push(m);
        c.clone()
    };
    end.push(stretch);
    Some((kept,end))
}

/// **`ended_on_rail` asked of a branch** (#1038, for the tests): `c` a branch of the meeting of wall
/// `sa` of `a` and `sb` of `b` born at the corner `q`, the tool `size` across — what a branch so
/// traced is ended as, or none where it is not.
#[doc(hidden)]
pub fn ended_on_rail_of(c: &Curve,[sa,sb]: [&Surface;2],[a,b]: [&Brep;2],q: V,size: f64,tol: f64) -> Option<(Curve,Vec<Curve>)> {
    let located = [Located::new(a,tol),Located::new(b,tol)];
    ended_on_rail(c,[sa,sb],&located,located.each_ref().map(parameters_of),q,size,tol)
}

/// `carried` over the whole of both sheets, for a test: the walls' boxes no bound on it.
#[doc(hidden)]
pub fn carried_between([sa,sb]: [&Surface;2],p: V,q: V,tol: f64) -> Option<Curve> {
    carried(sa,sb,[[[f64::NEG_INFINITY,f64::INFINITY];2];2],p,q,tol)
}

/// How near the other wall, of the tolerance, a wall's edge through a corner lies where a branch
/// beside it ends on it (`ended_on_rail`): half, so the chord ending the branch there, and a foot
/// read otherwise, stand on both walls' sheets.
const ON_RAIL: f64 = 0.5;

/// The parameter of `c` nearest `p` over `[t0, t1]`, and how near: read at 512 points along it, then
/// by golden section between the neighbours of the nearest.
fn nearest_along(c: &Curve,[t0,t1]: [f64;2],p: V) -> (f64,f64) {
    let n = 512;
    let at = |k: usize| t0+(t1-t0)*k as f64/n as f64;
    let d = |t: f64| distance(c.point(t),p);
    let (k,dk) = (0..=n).map(|k| (k,d(at(k)))).min_by(|x,y| x.1.total_cmp(&y.1)).unwrap();
    let (mut lo,mut hi) = (at(k.saturating_sub(1)),at((k+1).min(n)));
    let g = 0.5*(5f64.sqrt()-1.);
    for _ in 0..80 {
        let (x,y) = (hi-g*(hi-lo),lo+g*(hi-lo));
        if d(x) <= d(y) { hi = y } else { lo = x }
    }
    let t = 0.5*(lo+hi);
    let dt = d(t);
    if dt <= dk { (t,dt) } else { (at(k),dk) }
}

/// **A branch carried on to its corner over one wall, the other beside it** (`ended_at_corners`,
/// #1104): where a branch is born the walls are tangent, and fitted walls, tangent to their fit
/// alone, meet along a curve that turns back short of the corner — `carried`'s march finds no pair
/// past it — while from there on to the corner they stand within the tolerance of each other, any
/// curve between them there their meeting as the kernel reads one. So the branch is run on from `p`
/// to `q` straight in one wall's parameters, each point midway between the walls, and taken only
/// where every point stands on both: within `ON_CURVE` tolerances of each, or no farther off a wall
/// than the corner, a vertex of its face, stands off it itself. None where neither wall carries it.
fn laid([sa,sb]: [&Surface;2],p: V,q: V,tol: f64) -> Option<Curve> {
    let off = |s: &Surface,x: V| distance(s.point(s.inverse(x)),x);
    let bound = [sa,sb].map(|s| off(s,q).max(crate::tolerant::ON_CURVE*tol));
    [(sa,sb),(sb,sa)].into_iter().find_map(|(own,other)| {
        let (u0,u1) = (own.inverse(p),own.inverse(q));
        let at = |f: f64| -> Option<V> {
            if f <= 0. { return Some(p) }
            if f >= 1. { return Some(q) }
            let x = own.point([u0[0]+(u1[0]-u0[0])*f,u0[1]+(u1[1]-u0[1])*f]);
            let x = scale(add(x,other.point(other.inverse(x))),0.5);
            [sa,sb].iter().zip(bound).all(|(s,b)| off(s,x) <= b).then_some(x)
        };
        let mut pts: Vec<(f64,V)> = (0..=16).map(|k| { let f = k as f64/16.; at(f).map(|x| (f,x)) }).collect::<Option<_>>()?;
        // (each chord halved until its middle stands within a quarter of the tolerance of the curve;
        // the last, onto the corner, within what the corner stands off its walls)
        for _ in 0..HALVED {
            let mut finer = vec![pts[0]];
            for w in pts.windows(2) {
                let f = 0.5*(w[0].0+w[1].0);
                let m = at(f)?;
                let sag = if w[1].0 >= 1. { bound[0].max(bound[1]) } else { 0.25*tol };
                if distance(scale(add(w[0].1,w[1].1),0.5),m) > sag { finer.push((f,m)) }
                finer.push(w[1]);
            }
            if finer.len() == pts.len() { break }
            pts = finer;
        }
        polyline(&pts.into_iter().map(|x| x.1).collect::<Vec<_>>(),false)
    })
}

/// How far from the corner it is born at, of the tool's size, a branch's end is carried on to it
/// (`completed`).
const REACHED: f64 = 1e-2;

/// How near, in tolerances, a branch's end stands on the corner it is born at already (`completed`).
const ON: f64 = 4.;

/// How often a chord of a branch carried on to its corner is halved (`carried`) before what it joins
/// is no curve: a chord's middle stands off a smooth curve by a quarter as much at each halving.
const HALVED: usize = 24;

/// `completed`'s march from `p`, on both walls, to the corner `q`: the polyline, or none where the
/// walls do not carry it there.
fn carried(sa: &Surface,sb: &Surface,boxes: [[[f64;2];2];2],p: V,q: V,tol: f64) -> Option<Curve> {
    // the four numbers `(u, s, u′, s′)` at `p` and at `q`, one held to each step: the roll of the wall
    // whose roll moves the more
    let (a0,b0,a1,b1) = (sa.inverse(p),sb.inverse(p),sa.inverse(q),sb.inverse(q));
    if [(sa,a0,p),(sb,b0,p),(sa,a1,q),(sb,b1,q)].iter().any(|(s,uv,x)| distance(s.point(*uv),*x) > 1e3*tol) { return None }
    let on_a = (a1[1]-a0[1]).abs() >= (b1[1]-b0[1]).abs();
    let x0 = [a0[0],a0[1],b0[0],b0[1]];
    let x1 = [a1[0],a1[1],b1[0],b1[1]];
    let fixed = if on_a { 1 } else { 3 };
    let free: [usize;3] = if on_a { [0,2,3] } else { [0,1,2] };
    // the pair at the held number's `f`-th of the way from `p` to `q`, Newton from `x`
    let solve = |f: f64,mut x: [f64;4]| -> Option<([f64;4],V)> {
        x[fixed] = x0[fixed]+(x1[fixed]-x0[fixed])*f;
        // (settled where a step no longer halves what is left between the walls, not at the first
        // pair within the tolerance: where the walls meet at a sine of 1e-5 a pair a tenth of the
        // tolerance apart stands thousands of tolerances along them from their meeting, each pair
        // its own way, and no halving brings a chord's middle onto such points)
        let mut settled: Option<([f64;4],V,f64)> = None;
        for _ in 0..40 {
            let (pa,au,av) = sa.d1([x[0],x[1]]);
            let (pb,bu,bv) = sb.d1([x[2],x[3]]);
            let r = sub(pa,pb);
            let left = norm(r);
            if settled.as_ref().is_some_and(|s| !(left < 0.5*s.2)) { break }
            if left <= 0.25*tol { settled = Some((x,scale(add(pa,pb),0.5),left)) }
            let cols = [au,av,scale(bu,-1.),scale(bv,-1.)];
            let j = [cols[free[0]],cols[free[1]],cols[free[2]]];
            let det = dot(j[0],cross(j[1],j[2]));
            if !(det.abs() > 1e-300) { break }
            // Cramer's rule for `J d = −r`
            let neg = scale(r,-1.);
            let d = [dot(neg,cross(j[1],j[2]))/det,dot(j[0],cross(neg,j[2]))/det,dot(j[0],cross(j[1],neg))/det];
            for k in 0..3 { x[free[k]] += d[k] }
            if !x.iter().all(|v| v.is_finite()) { break }
        }
        let (x,at,_) = settled?;
        // (within both walls' own stretches of `u`: beside the corner the edge's path runs
        // on past the face's fold over the wall's lines carried on past it, the sheet the
        // fold buries, and the march, its two solutions there a hair apart, slid onto it)
        let slack = 1e-9;
        let within = |u: f64,[lo,hi]: [f64;2]| u >= lo-slack && u <= hi+slack;
        (within(x[0],boxes[0][0]) && within(x[2],boxes[1][0])).then_some((x,at))
    };
    // the march: on in steps, each halved where Newton does not settle, to within a millionth of the
    // way from the corner
    let mut solved: Vec<(f64,[f64;4],V)> = vec![(0.,x0,p)];
    let mut step = 1./16.;
    while solved.last().unwrap().0 < 1. && step > 1e-12 {
        let (f,x,_) = *solved.last().unwrap();
        let g = (f+step).min(1.);
        match solve(g,x) {
            Some((y,at)) if g < 1. && distance(at,q) < distance(solved.last().unwrap().2,q) => { solved.push((g,y,at)); step = (step*2.).min(1./16.) }
            _ => step *= 0.5,
        }
        if g >= 1. && solve(1.,x).is_none() { step = step.min(0.5*(1.-f)) }
    }
    // the last pair settled must stand where a chord from it to the corner lies within the tolerance
    // of both walls
    let last = solved.last().unwrap().2;
    let mid = scale(add(last,q),0.5);
    if sa.implicit(mid).abs().max(sb.implicit(mid).abs()) > crate::tolerant::ON_CURVE*tol { return None }
    // the polyline: each chord halved where the meeting's own point at its middle stands off it
    let mut pts: Vec<V> = vec![p];
    for w in solved.windows(2) {
        let mut todo = vec![(w[0],w[1],0)];
        let mut run: Vec<V> = Vec::new();
        while let Some(((f,x,a),(g,_,b),depth)) = todo.pop() {
            let m = 0.5*(f+g);
            match solve(m,x) {
                Some((y,at)) if distance(scale(add(a,b),0.5),at) > 0.25*tol => {
                    // (a chord halved so often and still off its middle joins no two points of one
                    // curve: the walls do not carry the branch there. Taken as it stood, each such
                    // chord was 2²⁴ points, and one branch of a tumbling prism 94 million)
                    if depth == HALVED { return None }
                    todo.push(((m,y,at),(g,[0.;4],b),depth+1));
                    todo.push(((f,x,a),(m,y,at),depth+1));
                }
                _ => run.push(b),
            }
        }
        pts.extend(run);
    }
    pts.push(q);
    polyline(&pts,true)
}

/// The polyline through `pts`, read by chord length (each chord at least `1e-300`), over `[0, 1]`
/// where `unit`.
fn polyline(pts: &[V],unit: bool) -> Option<Curve> {
    let mut params = vec![0.];
    for w in pts.windows(2) { params.push(params[params.len()-1]+distance(w[0],w[1]).max(1e-300)) }
    if unit { let length = params[params.len()-1]; for t in &mut params { *t /= length } }
    crate::nurbs::interpolate(pts,&params,1).map(|b| Curve::BSpline(Arc::new(b)))
}

/// **A branch between two runs of one fan ends on their rim at the pinch it is born at** (#942
/// T1d-cube): two runs of a fan crossing itself are one sheet across the rim they share, and their
/// crossing is born where that sheet is singular — its rate across the rim, `Sₛ` less its part
/// along the rim, nought — and there the trace, its two layers meeting ever more shallowly, stops
/// short or runs on (the cube tumbling 75°: its edge 5's crossing ended 7e-9 off the corner there
/// or 8e-7, as the walls' feet were read; its edge 11's 1.6e-5, and its runs' pieces did not
/// close). An end within its meeting's reach of the rim is carried to the rim's point where that
/// rate turns over, and to the corner of either run there (`ended_on`).
fn ended_at_pinch(c: Curve,a: &Brep,sa: &Surface,b: &Brep,sb: &Surface,rim: &Curve,tol: f64) -> Curve {
    use crate::util::space::{norm,normalised};
    let Some(held) = rim.defined::<crate::family::Rim>() else { return c };
    let (sheet,at) = (&*held.sheet,held.s);
    ended_on(c,a,b,tol,"at the pinch it is born at",&|p: V| {
        let reach = reach(sa,sb,p,tol);
        let f = sheet.rim_inverse(at,p);
        let (x,su,_) = sheet.d1([f,at]);
        // (an end lying on the rim, to the tolerance, is on it only at the pinch: carried to the
        // nearest one along it however far — there the two runs' normals, each read from its own
        // piece of the sheet, swing with a rate across the rim of 4e-6, and their angle says
        // nothing of the reach, #942 T1d-cube 15°: an end on the rim 4.2e-6 short of its pinch)
        let on = distance(x,p) <= crate::tolerant::ON_CURVE*tol;
        if !on && distance(x,p) > reach { return None }
        let way = normalised(across(sheet,at,f)).unwrap_or([0.;3]);
        let mut w = reach/norm(su).max(1e-300);
        let u = loop {
            if let Some(u) = changed(|u| dot(across(sheet,at,u),way),f,[(f-w).max(0.),(f+w).min(1.)]) { break u }
            if !on || (f-w <= 0. && f+w >= 1.) { return None }
            w *= 2.;
        };
        let q = sheet.d1([u,at]).0;
        (on || distance(q,p) <= reach).then_some((q,Some(rim)))
    })
}

/// A surface's unit normal at its point nearest `p`.
fn unit(s: &Surface,p: V) -> V { crate::util::space::normalised(s.gradient(p)).unwrap_or([0.;3]) }

/// How far off two walls' meeting a point within the tolerance of both may stand at `p`
/// (`tolerant::on_meeting`, by the sine of their angle there).
fn reach(sa: &Surface,sb: &Surface,p: V,tol: f64) -> f64 {
    crate::tolerant::on_meeting(tol,crate::util::space::norm(cross(unit(sa,p),unit(sb,p))))
}

/// A fan's rate across its rim at `at`, at `u`: `Sₛ` less its part along the rim.
fn across(sheet: &Sheet,at: f64,u: f64) -> V {
    let (_,su,ss) = sheet.d1([u,at]);
    sub(ss,scale(su,dot(ss,su)/dot(su,su).max(1e-300)))
}

/// The corner of either wall lying on `r` nearest `q`, where one stands within `within` of it.
fn corner_on(a: &Brep,b: &Brep,r: &Curve,q: V,within: f64,tol: f64) -> Option<V> {
    a.vertices().iter().chain(b.vertices()).map(|v| v.p).filter(|&v| distance(v,q) <= within)
        .filter(|&v| distance(r.point(r.inverse(v)),v) <= tol).min_by(|x,y| distance(*x,q).total_cmp(&distance(*y,q)))
}

/// At a fixed time a straight edge has constant ruling D and
/// velocity affine in u. Thus the velocity across D is a + u b.
/// Its only possible isolated zero is -a·b / |b|². A small residual
/// alone is insufficient: require a common corner and a resolved
/// two-time crossing before splitting a previously uncut sheet.
fn missed_pinch(sheet: &Sheet, at: f64, left: &Brep, right: &Brep, tol: f64) -> bool {
    let a = across(sheet,at,0.);
    let b = sub(across(sheet,at,1.),a);
    let bb = dot(b,b);
    if bb == 0. { return false }
    let u = -dot(a,b)/bb;
    if !(0. < u && u < 1.) || norm(add(a,scale(b,u))) > 1e-7*norm(b) { return false }
    let p = sheet.d1([u,at]).0;
    let Some(start) = left.vertices().iter().map(|v| v.p).find(|&q| {
        distance(q,p) <= crate::tolerant::ON_CURVE*tol &&
        right.vertices().iter().any(|w| distance(q,w.p) <= tol)
    }) else { return false };
    let Some(handle) = handle(sheet,at,u,Some(start),sheet.span(),tol) else { return false };
    let Some([_,end]) = crate::geom::curve_domain(&handle) else { return false };
    let q = handle.point(end);
    distance(q,sheet.rim(u,at).0) > crate::tolerant::ON_CURVE*tol
}

/// **The pinches on a fan's rim at `at`**: where its rate across the rim (`Sₛ` less its part along
/// the rim) turns over — read at `PINCH_LOOKS` places along the rim, each change halved to the
/// rounding — the points its sheet is singular at, where a crossing of the fan with itself is born.
fn pinches(sheet: &Sheet,at: f64) -> Vec<f64> {
    const PINCH_LOOKS: usize = 512;
    let mut out = Vec::new();
    let (mut u0,mut way) = (0.,across(sheet,at,0.));
    for k in 1..=PINCH_LOOKS {
        let u1 = k as f64/PINCH_LOOKS as f64;
        let next = across(sheet,at,u1);
        // (the way the rate points at a look: it turns over where it comes to point back)
        if dot(next,way) < 0. {
            let (u,_) = crate::util::roots::bisect(u0,u1,|x,y| 0.5*(x+y),|x,y| y-x > f64::EPSILON*(x.abs()+y.abs()),
                |m| dot(across(sheet,at,m),way) > 0.);
            out.push(u);
        }
        (u0,way) = (u1,next);
    }
    out
}

/// **A fan's crossing with itself from the pinch it is born at, built** (#942 T1d-cube): about a
/// pinch `(u_p, at)` of the sheet — its rate in time there `λ` times its rate along the edge — the
/// sheet is a Whitney umbrella, the two points `(u_p ± λt, at ∓ t)` meeting to the third order in
/// `t`, one on the run before `at` and one on the run after; so the crossing of the two runs is the
/// pairs `X(u₁, at − t) = X(u₂, s₂)`, each solved by Newton from the last (from that pair at the
/// first), marched out in `t` until a run's span `[lo, hi]` or the edge ends. Traced toward the
/// pinch, the two runs meeting ever more shallowly there, the crossing lost itself on the rim the
/// runs share (the cube tumbling 15°: its edge 11's crossing wandered along the rim 2e-3 either way
/// of its pinch), and was given so. The curve: the pinch, then each solved point, interpolated and
/// points put in where it strays more than the tolerance from the crossing.
fn handle(sheet: &Sheet,at: f64,up: f64,start: Option<V>,[lo,hi]: [f64;2],tol: f64) -> Option<Curve> {
    use crate::util::space::norm;
    let (x0,su,ss) = sheet.d1([up,at]);
    // (begun at the runs' corner there where one stands: the road's own pinch, its stretches cut where
    // the edge's two faces' contacts reach it together, the instant its sheet is singular there)
    let x0 = start.unwrap_or(x0);
    let lambda = dot(ss,su)/dot(su,su);
    // the pair at `t` from the guess `g`: Newton on `(u₁, u₂, s₂)`
    let solve = |t: f64,g: [f64;3]| -> Option<[f64;3]> {
        let s1 = at-t;
        let mut x = g;
        for _ in 0..40 {
            let (p1,u1,_) = sheet.d1([x[0],s1]);
            let (p2,u2,s2) = sheet.d1([x[1],x[2]]);
            let r = sub(p1,p2);
            if norm(r) <= 1e-3*tol { return Some(x) }
            // [X_u(1)  −X_u(2)  −X_s(2)] δ = −r
            let d = crate::ssi::solve3(std::array::from_fn(|i| [u1[i],-u2[i],-s2[i]]),scale(r,-1.));
            x = [x[0]+d[0],x[1]+d[1],x[2]+d[2]];
            if !x.iter().all(|v| v.is_finite()) { return None }
        }
        let r = sub(sheet.d1([x[0],s1]).0,sheet.d1([x[1],x[2]]).0);
        (norm(r) <= 1e-3*tol).then_some(x)
    };
    let inside = |t: f64,x: [f64;3]| at-t >= lo && x[2] <= hi && (0. ..=1.).contains(&x[0]) && (0. ..=1.).contains(&x[1]);
    // (the first a ten-thousandth of the way: nearer, the three columns all but dependent)
    let t0 = 1e-4*(hi-lo);
    let mut table: Vec<(f64,[f64;3])> = Vec::new();
    let first = solve(t0,[up+lambda*t0,up-lambda*t0,at+t0])?;
    if !inside(t0,first) { return None }
    table.push((t0,first));
    let mut h = t0;
    loop {
        let (t,x) = *table.last()?;
        // (the next from the last two carried on)
        let guess = |dt: f64| match table.len() {
            1 => [x[0]+lambda*dt,x[1]-lambda*dt,x[2]+dt],
            n => { let (tp,xp) = table[n-2]; let k = dt/(t-tp); [x[0]+k*(x[0]-xp[0]),x[1]+k*(x[1]-xp[1]),x[2]+k*(x[2]-xp[2])] }
        };
        let next = solve(t+h,guess(h)).filter(|y| inside(t+h,*y));
        match next {
            Some(y) => {
                // (a step no longer than a sixty-fourth of the span, its chord short in space)
                let far = distance(sheet.d1([x[0],at-t]).0,sheet.d1([y[0],at-t-h]).0);
                if far > 1e-2*(hi-lo).max(1.) && h > t0 { h *= 0.5; continue }
                table.push((t+h,y));
                h = (2.*h).min((hi-lo)/64.);
            }
            None if h > 1e-9*(hi-lo) => { h *= 0.5; }
            None => break,
        }
        if table.len() > 4096 { break }
    }
    if table.len() < 2 { return None }
    // Keep the discovered exit and the corner shared by both walls.
    let point = |t: f64,x: [f64;3]| sheet.d1([x[0],at-t]).0;
    let &(t,x) = table.last()?;
    if let Some((b,error)) = super::fold_curve::certified(sheet,[up,at],[at-t,x[2]],[x0,point(t,x)],tol) {
        if b.poles.len() <= table.len()+1 {
            if crate::timing() {
                let spans = &sheet.stations.spans;
                let pieces = spans.partition_point(|s| s[1] < x[2])-spans.partition_point(|s| s[1] < at-t)+1;
                eprintln!("fold cubic: {} samples, {} poles, bound {} tol, {} station pieces",table.len()+1,b.poles.len(),error/tol,pieces)
            }
            return Some(Curve::BSpline(Arc::new(b)))
        }
    }
    // Inconclusive or larger fit: interpolate by chord length.
    for _ in 0..8 {
        let mut ps: Vec<V> = vec![x0];
        ps.extend(table.iter().map(|&(t,x)| point(t,x)));
        let mut chord = vec![0.];
        for w in ps.windows(2) { let l = chord[chord.len()-1]+distance(w[0],w[1]); chord.push(l) }
        if !(chord[chord.len()-1] > 0.) { return None }
        let b = crate::nurbs::interpolate(&ps,&chord,3)?;
        // (between each two, the crossing solved midway and read against the curve)
        let mut more: Vec<(f64,[f64;3])> = Vec::new();
        for (j,w) in table.windows(2).enumerate() {
            let ((ta,xa),(tb,xb)) = (w[0],w[1]);
            let tm = 0.5*(ta+tb);
            let Some(xm) = solve(tm,[0.5*(xa[0]+xb[0]),0.5*(xa[1]+xb[1]),0.5*(xa[2]+xb[2])]) else { continue };
            let pm = point(tm,xm);
            let cm = 0.5*(chord[j+1]+chord[j+2]);
            let q = b.point(b.refined(pm,cm));
            if distance(q,pm) > 0.5*tol { more.push((tm,xm)) }
        }
        if more.is_empty() {
            if crate::debug() { eprintln!("general: a fan's crossing from its pinch at {x0:?}, {} points, to {:?}",ps.len(),ps[ps.len()-1]) }
            return Some(Curve::BSpline(Arc::new(b)))
        }
        table.extend(more);
        table.sort_by(|a,b| a.0.total_cmp(&b.0));
    }
    None
}

/// Where `signed` changes sign over `[lo, hi]` nearest `f`: read at sixteen places, the change
/// nearest `f` halved to the rounding.
fn changed(signed: impl Fn(f64) -> f64,f: f64,[lo,hi]: [f64;2]) -> Option<f64> {
    const LOOKS: usize = 16;
    let at: Vec<(f64,f64)> = (0..=LOOKS).map(|k| { let s = lo+(hi-lo)*k as f64/LOOKS as f64; (s,signed(s)) }).collect();
    let (from,to) = at.windows(2).filter(|w| w[0].1*w[1].1 <= 0. && w[0].1 != w[1].1).map(|w| (w[0],w[1]))
        .min_by(|x,y| (0.5*(x.0.0+x.1.0)-f).abs().total_cmp(&(0.5*(y.0.0+y.1.0)-f).abs()))?;
    Some(crate::util::roots::bisect(from.0,to.0,|x,y| 0.5*(x+y),|x,y| y-x > f64::EPSILON*(x.abs()+y.abs()),|m| signed(m)*from.1 > 0.).0)
}

/// `c` with each end that `touch` carries somewhere (to a point and the curve it lies on, if any)
/// ended there — at the corner of either wall on that curve, where one stands nearer the point than
/// the end did (the road's own, its stretches cut where the contact changes) — and the curve cut
/// there (`BSpline::segment`, a trace at its points).
fn ended_on<'r>(mut c: Curve,a: &Brep,b: &Brep,tol: f64,what: &str,touch: &dyn Fn(V) -> Option<(V,Option<&'r Curve>)>) -> Curve {
    for high in [false,true] {
        let Some([t0,t1]) = crate::geom::curve_domain(&c) else { return c };
        let p = c.point(if high { t1 } else { t0 });
        let Some((q,r)) = touch(p) else { continue };
        let q = r.and_then(|r| corner_on(a,b,r,q,distance(p,q),tol)).unwrap_or(q);
        let tc = c.inverse(q);
        // (cut only within the end's half: the branch's other end is never the touch's)
        let mid = 0.5*(t0+t1);
        let cut = if high { tc > mid && tc < t1 } else { tc < mid && tc > t0 };
        let ended = match &c {
            Curve::BSpline(b) => {
                let b = if cut { b.segment(if high { [t0,tc] } else { [tc,t1] }) } else { (**b).clone() };
                // (its end span first made a few times the move long, so the end pole carried there
                // bends no more of it than that: a fitted span can be an eighth of the curve)
                let [lo,hi] = b.domain();
                let end = if high { hi } else { lo };
                let span = 8.*distance(p,q)/crate::util::space::norm(b.d1(end).1).max(1e-300);
                let mut b = if span < 0.5*(hi-lo) { b.with_knot(if high { hi-span } else { lo+span }) } else { b };
                let n = b.poles.len();
                b.poles[if high { n-1 } else { 0 }] = q;
                b.forget();
                Some(Curve::BSpline(Arc::new(b)))
            }
            Curve::Traced(t) => {
                let mut pts = t.pts.clone();
                // (the cut's place among the points: their parameters are where the trace laid them)
                let tc = t.index_at(tc);
                if high {
                    if cut { pts.truncate(tc.floor() as usize+1) }
                    if pts.len() > 1 && distance(pts[pts.len()-1],q) <= tol { pts.pop(); }
                    pts.push(q);
                } else {
                    if cut { pts.drain(..tc.ceil() as usize); }
                    if pts.len() > 1 && distance(pts[0],q) <= tol { pts.remove(0); }
                    pts.insert(0,q);
                }
                Some(Curve::Traced(Arc::new(crate::geom::Traced::new(t.a.clone(),t.b.clone(),pts,t.closed))))
            }
            _ => None,
        };
        let Some(ended) = ended else { continue };
        if crate::debug() { eprintln!("general: a branch ended {what}, at {q:?}, {:.3e} from where it was traced to",distance(p,q)) }
        c = ended;
    }
    c
}


/// How many pieces a stretch of the roll is cut into at the least, before any is halved.
const FIRST_PIECES: usize = 4;

/// How many readings of the contact's shape over the roll the instants it changes are sought
/// between.
const LOOKS: usize = 4096;

/// Where an end of a piece of the contact stands.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
enum End {
    /// A vertex of the tool.
    Vertex(VertexId),
    /// On edge `edge`, where face `face`'s `n · v` vanishes along it: a face's chord reaching the edge.
    Root { edge: usize,face: usize },
    /// On face `face`'s chord, where the wall its plane sweeps folds (`Tool::fold`): the end of the
    /// part of the chord the face's own neighbouring instants do not bury.
    Fold { face: usize },
}

/// **An instant of the motion, read on the tool**: its body twist `w` and that twist's rate by the
/// roll `dw` (`rate`), what a face's fold is read from; and at an instant where faces slide in their
/// own planes (`slides`), which of the tool's slides it is, the side of it the instant is read from
/// (`+1` from after, `−1` from before) and the twist's second rate `ddw` (`rate2`), what those faces'
/// contact is read from there (`Tool::first`, `Tool::fold`).
#[derive(Clone,Copy,Debug)]
struct Moving { w: Twist,dw: Twist,at: Option<At>,side: f64 }

/// Where a `Moving` stands at one of the tool's slides: its index and `ddw`.
#[derive(Clone,Copy,Debug)]
struct At { slide: usize,ddw: Twist }

/// A piece of an instant's contact, from its first end to its second.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
enum Piece {
    /// A stretch of sharp edge `edge`.
    Stretch { edge: usize,ends: [End;2] },
    /// A chord of plane face `face`.
    Chord { face: usize,ends: [End;2] },
}

impl Piece {
    fn ends(&self) -> [End;2] { match *self { Piece::Stretch {ends,..} | Piece::Chord {ends,..} => ends } }
}

/// The tool as the contact reads it: each line edge's ends, and each plane face's outward normal and
/// edges.
struct Tool<'a> {
    brep: &'a Brep,
    /// Per edge: its ends, `p₀` and `p₁`, and its faces where it is sharp.
    edges: Vec<Option<([V;2],Option<[usize;2]>)>>,
    /// Per face: its outward normal, its edges, and a point of its plane.
    faces: Vec<(V,Vec<usize>,V)>,
    /// **The instants a face slides in its own plane** (`slides`), in order: each instant and the
    /// faces that do.
    slides: Vec<(f64,Vec<usize>)>,
    /// **Per face and per edge: never within the shell the sweep is wanted in** (`away`), so no part
    /// of the contact.
    away_faces: Vec<bool>,
    away_edges: Vec<bool>,
}

/// Structural preflight for sweep dispatch. Use the same edge and
/// face reader and slide checks as candidate construction. Isolated
/// slides are supported, persistent face contact is not.
pub(super) fn admits(brep: &Brep,path: &Trajectory,[a,b]: [f64;2]) -> Result<(),Unbuilt> {
    if brep.faces().is_empty() || !a.is_finite() || !b.is_finite() || a == b { return Err(Unbuilt::Motion) }
    let tool = Tool::read(brep)?;
    slides(&tool,path,[a.min(b),a.max(b)])?;
    Ok(())
}

impl<'a> Tool<'a> {
    fn read(brep: &'a Brep) -> Result<Tool<'a>,Unbuilt> {
        let sharp = super::contacts::sharp_edges(brep).map_err(|at| Unbuilt::Curved {at})?;
        let mut edges = vec![None;brep.edges().len()];
        for (e,edge) in brep.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &edge.curve else { continue };
            if !matches!(c,Curve::Line {..}) { return Err(Unbuilt::Curved {at:c.point(edge.t[0])}) }
            let faces = sharp.iter().find(|x| x.0 == e).map(|x| x.1);
            edges[e] = Some(([c.point(edge.t[0]),c.point(edge.t[1])],faces));
        }
        let mut faces = Vec::new();
        for face in brep.faces() {
            let Surface::Plane(frame) = &face.surface else {
                let at = face.loops.iter().flatten().next().map_or([0.;3],|c| brep.vertices()[brep.ends(c)[0].index()].p);
                return Err(Unbuilt::Curved {at})
            };
            let n = if face.reversed { scale(frame.z,-1.) } else { frame.z };
            let mut own: Vec<usize> = face.loops.iter().flatten().map(|c| c.edge.index()).collect();
            own.sort();
            own.dedup();
            faces.push((n,own,frame.o));
        }
        let (away_faces,away_edges) = (vec![false;faces.len()],vec![false;brep.edges().len()]);
        Ok(Tool {brep,edges,faces,slides:Vec::new(),away_faces,away_edges})
    }

    /// **The faces and edges that never enter the shell about `o` from `inner` to `r`**, under a
    /// motion holding `o` still (`candidates_within`): an edge whose two ends both stand nearer `o`
    /// than `inner` (the ball being convex, the whole segment does) or which stands wholly farther
    /// than `r`; a face whose corners all stand nearer than `inner`, or whose plane stands farther
    /// than `r`. Read with no margin: the shell itself stands a few thousandths past what it holds.
    fn away(&mut self,o: V,inner: f64,r: f64) {
        let brep = self.brep;
        for (e,x) in self.edges.iter().enumerate() {
            let Some(([p0,p1],_)) = *x else { continue };
            self.away_edges[e] = distance(p0,o).max(distance(p1,o)) < inner || crate::util::space::segment_distance(o,p0,p1) > r;
        }
        for (f,&(n,_,q)) in self.faces.iter().enumerate() {
            let corners = brep.faces()[f].loops.iter().flatten().map(|c| brep.vertices()[brep.ends(c)[0].index()].p);
            self.away_faces[f] = corners.map(|p| distance(p,o)).fold(0.,f64::max) < inner || dot(sub(q,o),n).abs() > r;
        }
        if crate::debug() {
            let named = |away: &[bool]| away.iter().enumerate().filter(|x| *x.1).map(|x| x.0).collect::<Vec<_>>();
            eprintln!("general: never within the shell about {o:?} from {inner} to {r}: faces {:?}, edges {:?}",named(&self.away_faces),named(&self.away_edges));
        }
    }

    /// **The faces and edges that never enter the slab between heights `span` along `z` from `o`**,
    /// under a motion keeping every point's height along `z` (`candidates_within`): an edge whose
    /// two ends, or a face whose corners, all stand below the slab, or all above it, the tool posed
    /// `at` the roll's start. Read with no margin: the slab itself stands a few thousandths past
    /// what it holds.
    fn level(&mut self,o: V,z: V,[lo,hi]: [f64;2],at: Rigid) {
        let brep = self.brep;
        let height = |p: V| dot(sub(at.point(p),o),z);
        let out = |hs: &mut dyn Iterator<Item = f64>| {
            let (least,most) = hs.fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),h| (a.min(h),b.max(h)));
            most < lo || least > hi
        };
        for (e,x) in self.edges.iter().enumerate() {
            let Some((ends,_)) = *x else { continue };
            self.away_edges[e] = out(&mut ends.into_iter().map(height));
        }
        for f in 0..self.faces.len() {
            let mut corners = brep.faces()[f].loops.iter().flatten().map(|c| height(brep.vertices()[brep.ends(c)[0].index()].point()));
            self.away_faces[f] = out(&mut corners);
        }
        if crate::debug() {
            let named = |away: &[bool]| away.iter().enumerate().filter(|x| *x.1).map(|x| x.0).collect::<Vec<_>>();
            eprintln!("general: never between heights {lo} and {hi} along {z:?}: faces {:?}, edges {:?}",named(&self.away_faces),named(&self.away_edges));
        }
    }

    /// The side `m` is read from and the twist's second rate, where face `f` slides in its own
    /// plane at `m`'s instant (`slides`).
    fn sliding(&self,m: &Moving,f: usize) -> Option<(f64,Twist)> {
        m.at.filter(|a| self.slides[a.slide].1.contains(&f)).map(|a| (m.side,a.ddw))
    }

    /// **The twist face `f`'s `n · v` is read under at `m`**: the instant's own; or where the face
    /// slides in its own plane there — `n × ω` and `n · v₀` nought, its `n · v` nought all over it —
    /// its first rate, turned to the side read from: `n · v` at `s₀ + σε` is `σε` times the first
    /// rate's (`n` is fixed on the tool), so its roots, its line and its sign either side are the
    /// limits of the instant's own as the roll comes to `s₀` from that side.
    fn first(&self,m: &Moving,f: usize) -> Twist {
        match self.sliding(m,f) {
            Some((side,_)) => Twist {omega:scale(m.dw.omega,side),v0:scale(m.dw.v0,side)},
            None => m.w,
        }
    }

    /// Face `f`'s `n · v` along edge `e` at `m` (`first`): its value at `p₀` and its rate to `p₁`.
    fn along(&self,m: &Moving,f: usize,e: usize) -> [f64;2] {
        self.edge_contact(m,f,e).0
    }

    /// The two affine coefficients and whether a whole edge is in contact.
    /// At an isolated coincidence A = B = 0, divide A + u B by the time
    /// increment. Its limit is A' + u B'. The sign reverses on the left,
    /// while any isolated root is the same from either side. An interior
    /// event sample uses the right limit. See lean/AlignedContact.lean.
    fn edge_contact(&self,m: &Moving,f: usize,e: usize) -> ([f64;2],bool) {
        let ([p,q],_) = self.edges[e].unwrap();
        let n = self.faces[f].0;
        let line = |v: Twist| crate::contact::ruled::affine(n,p,sub(q,p),v);
        let g = line(self.first(m,f));
        if m.side == 0. && g != [0.,0.] { return (g,false) }
        // A cut isolated by bisection can be off by rounding. Check
        // both ends and exclude whole-face slides, handled by first().
        let round = |v: Twist| 1e-13*(norm(v.v0)+norm(v.omega)*norm(p).max(norm(q)));
        if self.sliding(m,f).is_some() || g[0].abs().max((g[0]+g[1]).abs()) > round(m.w)
            || norm(cross(n,m.w.omega)) <= 1e-13*norm(m.w.omega) {
            return (g,false)
        }
        let [a,b] = line(m.dw);
        if a.abs().max((a+b).abs()) <= round(m.dw) { return (g,false) }
        (if m.side < 0. { [-a,-b] } else { [a,b] },true)
    }

    /// Where `end` stands at instant `m`, in the tool.
    fn point(&self,m: &Moving,end: End) -> V {
        match end {
            End::Vertex(v) => self.brep[v].p,
            End::Root {edge,face} => {
                let ([p0,p1],_) = self.edges[edge].unwrap();
                let [a,b] = self.along(m,face,edge);
                add(p0,scale(sub(p1,p0),-a/b))
            }
            End::Fold {face} => {
                let (n,o) = (self.faces[face].0,self.faces[face].2);
                let (c,d) = characteristic(n,o,&self.first(m,face)).unwrap_or((o,[0.;3]));
                let (f0,f1) = (self.fold(m,face,c),self.fold(m,face,add(c,d)));
                add(c,scale(d,f0/(f0-f1)))
            }
        }
    }

    /// **Where face `f`'s wall folds** (#942 T1d-hypoid): `F″`, the second rate by the roll of the
    /// signed distance `n · x − h` of a fixed point from the face's plane, read at the tool's point
    /// `x` — on the face's characteristic line, where the first rate `−n · v(x)` is nought, so that
    /// the face's plane at the instant `δ` later stands `½ F″ δ²` from it. Where `F″ < 0` the face at
    /// its own neighbouring instants holds the point inside (`n` outward): the chord there is buried,
    /// the wall's sheet past its fold, and bounds nothing. Affine along the line: one root, the fold.
    /// The point's place in the tool moves by `ẋ = −v(x)`, so
    /// `F″ = −n · (v₀′ + ω′ × x) + n · (ω × v(x))`.
    ///
    /// **Where the face slides in its own plane** (`first`) `F″` is nought all along its line — the
    /// line's limit is where it vanishes — and the sign it takes either side of the instant, `σ ε F‴`
    /// at `s₀ + σε` (`F″` there `F‴ ε` past its value on the moving line, whose own way off it is `−½`
    /// that), is read: `σ F‴`, `F‴ = −n · (v₀″ + ω″ × x) + 2 n · (ω′ × v(x))` with `ω` along `n` (the
    /// terms `n · (ω × ·)` nought). Its root is where the face's chords either side meet their folds.
    fn fold(&self,m: &Moving,f: usize,x: V) -> f64 {
        let n = self.faces[f].0;
        if let Some((side,ddw)) = self.sliding(m,f) {
            return side*(-dot(n,add(ddw.v0,cross(ddw.omega,x)))+2.*dot(n,cross(m.dw.omega,m.w.velocity(x))))
        }
        -dot(n,add(m.dw.v0,cross(m.dw.omega,x)))+dot(n,cross(m.w.omega,m.w.velocity(x)))
    }

    /// The least `F″` (`fold`) of face `f` at `x` that is no rounding's: a trillionth of what its
    /// terms are made of (of `F‴`'s, where the face slides in its own plane).
    fn folds_at(&self,m: &Moving,f: usize,x: V) -> f64 {
        use crate::util::space::norm;
        let (w,dw) = (norm(m.w.omega),norm(m.dw.omega));
        if let Some((_,ddw)) = self.sliding(m,f) {
            return 1e-12*(norm(ddw.v0)+norm(ddw.omega)*norm(x)+2.*dw*norm(m.w.velocity(x))+1e-300)
        }
        1e-12*(w*norm(m.w.velocity(x))+w*w*norm(x)+dw*norm(x)+norm(m.dw.v0)+1e-300)
    }

    /// **The contact under twist `w`** (see the module): each sharp edge's stretches along it, then each
    /// face's chords along its line, in that order. Refuse unresolved whole-edge contacts.
    fn contact(&self,m: &Moving) -> Result<Vec<Piece>,Unbuilt> {
        let mut out = Vec::new();
        for (e,x) in self.edges.iter().enumerate() {
            let Some((_,Some([f1,f2]))) = *x else { continue };
            if self.away_edges[e] { continue }
            let (g1,g2) = (self.along(m,f1,e),self.along(m,f2,e));
            let v = self.brep.edges()[e].v;
            // the places along it where a sign may change, and what stands there
            let mut cuts: Vec<(f64,End)> = vec![(0.,End::Vertex(v[0])),(1.,End::Vertex(v[1]))];
            for (g,f) in [(g1,f1),(g2,f2)] {
                let r = -g[0]/g[1];
                if r > 0. && r < 1. { cuts.push((r,End::Root {edge:e,face:f})) }
            }
            cuts.sort_by(|x,y| x.0.total_cmp(&y.0));
            let mut run: Option<End> = None;
            for k in 0..cuts.len()-1 {
                let m = 0.5*(cuts[k].0+cuts[k+1].0);
                let inside = (g1[0]+g1[1]*m)*(g2[0]+g2[1]*m) < 0.;
                match (inside,run) {
                    (true,None) => run = Some(cuts[k].1),
                    (false,Some(first)) => { out.push(Piece::Stretch {edge:e,ends:[first,cuts[k].1]}); run = None }
                    _ => {}
                }
            }
            if let Some(first) = run { out.push(Piece::Stretch {edge:e,ends:[first,cuts[cuts.len()-1].1]}) }
        }
        for (f,(n,own,_)) in self.faces.iter().enumerate() {
            if self.away_faces[f] { continue }
            // its line's way in its plane, `n × (n × ω)`, along which its crossings are ordered
            let way = cross(*n,cross(*n,self.first(m,f).omega));
            let mut crossings: Vec<(f64,End)> = Vec::new();
            for &e in own {
                let Some(([p0,p1],_)) = self.edges[e] else { continue };
                let [a,b] = self.along(m,f,e);
                if a == 0. && b == 0. { return Err(Unbuilt::Curved {at:p0}) }
                let r = -a/b;
                if !(r >= 0. && r < 1.) { continue }
                let end = if r == 0. { End::Vertex(self.brep.edges()[e].v[0]) } else { End::Root {edge:e,face:f} };
                crossings.push((dot(add(p0,scale(sub(p1,p0),r)),way),end));
            }
            crossings.sort_by(|x,y| x.0.total_cmp(&y.0));
            for pair in crossings.chunks(2) {
                let [x,y] = pair else { continue };
                if x.1 == y.1 { continue }
                // **the chord clipped to its fold** (`fold`): the part its own face buries dropped,
                // a chord wholly buried left out, the end where the wall folds an end of its own
                let (px,py) = (self.point(m,x.1),self.point(m,y.1));
                let (fx,fy) = (self.fold(m,f,px),self.fold(m,f,py));
                let least = self.folds_at(m,f,px).max(self.folds_at(m,f,py));
                let ends = if fx.min(fy) >= -least { [x.1,y.1] }
                    else if fx.max(fy) <= least { continue }
                    else if fx > 0. { [x.1,End::Fold {face:f}] } else { [End::Fold {face:f},y.1] };
                out.push(Piece::Chord {face:f,ends});
            }
        }
        Ok(out)
    }
}

/// **The instants over `[a, b]` where the contact's shape changes**, and the shape between each two:
/// the shape read at `LOOKS` places, and between two that differ halved to the rounding of the roll,
/// as often as it changes there.
fn events(shape: &dyn Fn(f64) -> Result<Vec<Piece>,Unbuilt>,[a,b]: [f64;2],grain: f64) -> Result<(Vec<f64>,Vec<Vec<Piece>>),Unbuilt> {
    let at = |k: usize| if k == LOOKS { b } else { a+(b-a)*k as f64/LOOKS as f64 };
    let mut cuts = vec![a];
    let mut shapes: Vec<Vec<Piece>> = Vec::new();
    let mut here = shape(a)?;
    let mut lo = a;
    for k in 1..=LOOKS {
        let hi = at(k);
        let there = shape(hi)?;
        let mut from = lo;
        while there != here {
            // the first change past `from`: the last place reading `here`, halved to the rounding
            let (mut x,mut y) = (from,hi);
            while y-x > 1e-15*(b-a).max(1.)*(1.+x.abs()) {
                let m = 0.5*(x+y);
                if m <= x || m >= y { break }
                if shape(m)? == here { x = m } else { y = m }
            }
            shapes.push(here);
            cuts.push(y);
            here = shape(y)?;
            from = y;
            if y >= hi { here = there.clone(); break }
        }
        lo = hi;
    }
    shapes.push(here);
    cuts.push(b);
    // (a shape over less of the roll than `grain` — over which no point of the tool moves the
    // tolerance, #942 F6: two changes at one instant as the tolerance reads it — is the passing
    // state between its neighbours, and dropped: the next runs from the last instant kept)
    let mut out_cuts = vec![cuts[0]];
    let mut out_shapes: Vec<Vec<Piece>> = Vec::new();
    for (k,s) in shapes.into_iter().enumerate() {
        if cuts[k+1]-cuts[k] <= grain && k+1 < cuts.len()-1 { continue }
        if cuts[k+1]-out_cuts.last().unwrap() <= grain && !out_shapes.is_empty() { *out_cuts.last_mut().unwrap() = cuts[k+1]; continue }
        out_cuts.push(cuts[k+1]);
        out_shapes.push(s);
    }
    Ok((out_cuts,out_shapes))
}

/// **A surface pieces of the contact lie on over the roll** (a face family's wall, `family::Sheet`, a
/// line from end to end at each `s`): a sharp edge's line carried, its `u` the way along the edge;
/// or a plane face's characteristic line over a run of stretches holding a chord of the face, its
/// `u` the way along the part of the line its wall is read over (`candidates`' `kept`): the face's
/// reach either side of its point nearest the face's middle, less what the face's fold buries.
struct Bearer { sheet: Arc<Sheet>,of: Bears }

#[derive(Clone,Copy)]
enum Bears { Edge(usize),Face { face: usize } }

/// A bearer read over `[0, 1]²` (`contacts::pose_meeting`): its `u`, and a stretch of its span of
/// the roll (its whole span, or the part either side of a slide) as `v`.
pub(super) struct Rolled<'a>(pub(super) &'a Sheet,pub(super) [f64;2]);

impl super::contacts::Rolled for Rolled<'_> {
    fn at(&self,u: f64,v: f64) -> V { let [a,b] = self.1; self.0.rim(u,a+(b-a)*v).0 }
    fn rate(&self,u: f64,v: f64) -> V { let [a,b] = self.1; scale(self.0.d1([u,a+(b-a)*v]).2,b-a) }
    fn still(&self,_: f64,_: f64) -> bool { false }
}

/// Face `f` of `b` alone, a sheet: its loops' edges and their vertices, renumbered.
fn face_alone(b: &Brep,f: usize) -> Brep { b.sub(&[FaceId::new(f)]) }

/// One side of a strip of a bearer: its `u` at either end of the strip's stretch, its curve in space
/// over the stretch, and its curve in the bearer's parameters.
struct Side { u: [f64;2],curve: Curve,pcurve: Pcurve }

/// A piece of the contact over a stretch of the roll, on its bearer: its stretch, and its sides at
/// its lower and upper `u`.
struct Strip { span: [f64;2],sides: [Side;2] }

/// **The candidates of the closed solid `tool` sweeps under `path` over `roll`** (see the module):
/// each bearer of pieces of the contact, its strips — each piece over each stretch of the roll its
/// shape holds — its faces, and the tool at either end; with what is known of their meetings.
pub fn candidates(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<(Vec<Brep>,Vec<crate::topo::Given>),Unbuilt> {
    candidates_within(tool,path,roll,tol,None).map(|(c,g,_)| (c,g))
}

/// **Where the sweep is wanted, read on the tool** (`candidates_within`): a part of space every
/// point of the tool stays in or out of the whole roll, so a face or an edge wholly out of it never
/// enters it (`Tool::away`, `Tool::level`).
#[derive(Clone,Copy,Debug)]
pub enum Within {
    /// Within distances `[inner, r]` of a point `o` the motion holds still: every point of the tool
    /// keeps its distance from `o`.
    Shell { o: V,inner: f64,r: f64 },
    /// Between heights `span` along the unit `z` from `o`, under a motion keeping every point's
    /// height along `z` — a turn about `z` while the tool slides square to it or turns about a line
    /// along it (`closed::keeps_heights`): each point's height read with the tool posed `at` the
    /// roll's start.
    Level { o: V,z: V,span: [f64;2],at: Rigid },
}

/// **`candidates`, the sweep wanted only within distances `[inner, r]` of a point `o` the motion
/// holds still** (#1040, `around`; the shell `trim::Reach::Shell` is): every point of the tool keeps
/// its distance from `o`, so a face or an edge of the tool wholly nearer it than `inner` or wholly
/// farther than `r` never enters the shell: it is read as no part of the contact (`Tool::away`),
/// and bears no wall. So the straight bevel's toe and heel, square to the pitch line and sliding in
/// their own planes as the tooth passes the middle of its mesh (`slides`), 21.7 and 35.5 from O where
/// the blank lies between 23.5 and 34.1, are not read at all: what they sweep the blank never meets.
/// Or **between two heights along an axis a motion keeps every point's height along** (`Level`):
/// a face or an edge wholly below or wholly above them never enters the slab between — the
/// helical rack's ends, square to its leaning tooth, whose contact under the roll is the one line
/// across each, where its pitch plane cuts it, the whole roll, and which stand past the gear's faces.
/// Whether any face or edge was so left out is said beside the candidates: where one was, they are
/// the sweep's only within that part of space, and a trim of them is asked nowhere else.
pub fn candidates_within(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64,around: Option<Within>)
    -> Result<(Vec<Brep>,Vec<crate::topo::Given>,bool),Unbuilt> {
    with_pinches(tool,path,roll,tol,around,&mut Pinches::Ignore)
}

/// A pinch can lie outside the surviving boundary. Splitting its fan
/// changes the domains used by every incident intersection, including
/// ones far from the pinch. Record the alternative and use it only
/// if the ordinary arrangement cannot be closed.
pub(super) enum Pinches { Ignore, Detect, Retry, Available, Split }

pub(super) fn with_pinches(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64,around: Option<Within>,pinches: &mut Pinches)
    -> Result<(Vec<Brep>,Vec<crate::topo::Given>,bool),Unbuilt> {
    use crate::topo::Given;
    let [a,b] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    let size = tool.size();
    // The rail and the sheet carrying it are fitted independently.
    // Even below unit size their combined positional error must fit
    // the original edge tolerance.
    let exact = (crate::family::EXACT*size.max(1.)).min(0.5*tol);
    let mut read = Tool::read(tool)?;
    match around {
        Some(Within::Shell {o,inner,r}) => read.away(o,inner,r),
        Some(Within::Level {o,z,span,at}) => read.level(o,z,span,at),
        None => {}
    }
    let culled = read.away_faces.iter().chain(&read.away_edges).any(|&x| x);
    read.slides = slides(&read,path,[a,b])?;
    let read = read;
    let posed = |s: f64| -> Result<Rigid,Unbuilt> { let q = path.pose(s)?; Ok(Rigid {r:q.r,t:q.p}) };
    // **the instant `s` read from `side`** (`+1` from after it, `−1` from before, `0` within a stretch):
    // at a slide, the limit there of the faces sliding (`Tool::first`), as each stretch's end is read
    let twist = |s: f64,side: f64| -> Result<Moving,Unbuilt> {
        let at = match read.slides.iter().position(|x| x.0 == s) {
            Some(slide) if side != 0. => Some(At {slide,ddw:rate2(path,s)?}),
            _ => None,
        };
        Ok(Moving {w:Twist::body(path.at(s)?),dw:rate(path,s)?,at,side})
    };
    // (two changes nearer than the roll's grain at the tolerance are one instant, #942 F6)
    let grain = super::closed::grain(tool,path,[a,b],tol)?;
    // **the contact's events, between each two slides**: each stretch's ends read as their limits
    // from within it, the slides cuts of their own
    let (cuts,shapes) = {
        let stops: Vec<f64> = std::iter::once(a).chain(read.slides.iter().map(|x| x.0).filter(|&x| x > a && x < b)).chain(std::iter::once(b)).collect();
        let (mut cuts,mut shapes) = (vec![a],Vec::new());
        for w in stops.windows(2) {
            let span = [w[0],w[1]];
            let (c,sh) = events(&|s| read.contact(&twist(s,side_of(s,span))?),span,grain)?;
            cuts.extend_from_slice(&c[1..]);
            shapes.extend(sh);
        }
        (cuts,shapes)
    };
    // **no stretch longer than a quarter turn or the tool's size of travel** (the tool's motion read
    // at its box's corners): a strip's sides over a long roll — a bar screwed four turns — are curves
    // a search for their meeting with another strip reads more boxes of than any may
    let (cuts,shapes) = {
        let corners = { let (lo,hi) = tool.bounds(); [lo,hi,[lo[0],hi[1],lo[2]],[hi[0],lo[1],hi[2]]] };
        let reading = |s: f64| -> Result<Rigid,Unbuilt> { posed(s) };
        let mut out_cuts = vec![cuts[0]];
        let mut out_shapes = Vec::new();
        for (k,sh) in shapes.into_iter().enumerate() {
            let [lo,hi] = [cuts[k],cuts[k+1]];
            let looks = 64;
            let mut turn = 0f64;
            let mut travel = 0f64;
            let mut last = reading(lo)?;
            for j in 1..=looks {
                let m = reading(lo+(hi-lo)*j as f64/looks as f64)?;
                let tr: f64 = (0..3).map(|i| (0..3).map(|r| last.r[r][i]*m.r[r][i]).sum::<f64>()).sum();
                turn += ((tr-1.)/2.).clamp(-1.,1.).acos();
                travel = travel.max(corners.iter().map(|&c| distance(last.point(c),m.point(c))).fold(0.,f64::max)*looks as f64);
                last = m;
            }
            let n = ((turn/std::f64::consts::FRAC_PI_2).max(travel/size.max(1e-300)).ceil() as usize).max(1);
            for j in 1..=n {
                out_cuts.push(if j == n { hi } else { lo+(hi-lo)*j as f64/n as f64 });
                out_shapes.push(sh.clone());
            }
        }
        (out_cuts,out_shapes)
    };
    if crate::debug() {
        for (k,sh) in shapes.iter().enumerate() { eprintln!("general: over [{:.6}, {:.6}] {} pieces: {sh:?}",cuts[k],cuts[k+1],sh.len()) }
    }
    // **each face read over its reach**: its middle `q`, and how far its characteristic line is read
    // either way of its point nearest `q` — every chord of the face lies within the face, so within
    // that reach of the middle, and of that point along the line
    let faces_read: Vec<(V,f64)> = (0..read.faces.len()).map(|f| {
        let face = &tool.faces()[f];
        let corners: Vec<V> = face.loops.iter().flatten().map(|c| tool.vertices()[tool.ends(c)[0].index()].p).collect();
        let middle = scale(corners.iter().fold([0.;3],|acc,&p| add(acc,p)),1./corners.len().max(1) as f64);
        (middle,corners.iter().map(|&p| distance(p,middle)).fold(0.,f64::max))
    }).collect();
    // **the part of face `f`'s line its wall is read over at `s`** (#942 T1d-hypoid): the line's
    // point nearest `q`, its way, and the interval of the reach either way of it that the face's own
    // neighbouring instants do not bury (`Tool::fold`) — the whole reach, or from the fold to the
    // reach's end on the side kept; none where all of it is buried. Read so, a wall never holds its
    // fold within it: past the fold its sheet doubles back over itself, and a meeting traced on it
    // crossed the fold and ran off both walls (the hypoid's flank, 3.8e-2 off)
    // (read from `side` of `s`, where the face slides in its own plane there: its limit, `Tool::first`)
    let reading = |f: usize,s: f64,side: f64| -> Result<Option<(V,V,Option<[f64;2]>)>,Unbuilt> {
        let (n,(q,reach)) = (read.faces[f].0,faces_read[f]);
        let m = twist(s,side)?;
        let Some((c,d)) = characteristic(n,q,&read.first(&m,f)) else { return Ok(None) };
        let (x0,x1) = (add(c,scale(d,-reach)),add(c,scale(d,reach)));
        let (f0,f1) = (read.fold(&m,f,x0),read.fold(&m,f,x1));
        let least = read.folds_at(&m,f,x0).max(read.folds_at(&m,f,x1));
        if f0.min(f1) >= -least { return Ok(Some((c,d,Some([-reach,reach])))) }
        if f0.max(f1) <= least { return Ok(Some((c,d,None))) }
        let t = -reach+2.*reach*f0/(f0-f1);
        Ok(Some((c,d,Some(if f1 > f0 { [t,reach] } else { [-reach,t] }))))
    };
    // (**a stretch's end read wholly buried** where the stretch holds a chord of the face — the
    // line's fold passing all along it at once there, as on a plane through a fixed point of the
    // motion, a cone's generator, whose `F″` is homogeneous along it — its part kept read a grain
    // within the stretch, the same instant as the tolerance reads it, #942 F6: its chord ends there
    // as the fold reaches its own end, and that end, read at the instant itself, stood on the fold's
    // rounding, `F″` along the reach a hair past it)
    let kept = |f: usize,s: f64,side: f64| -> Result<Option<(V,V,[f64;2])>,Unbuilt> {
        let Some((c,d,part)) = reading(f,s,side)? else { return Ok(None) };
        Ok(match part {
            Some(part) => Some((c,d,part)),
            None if side != 0. => reading(f,s+side*grain,0.)?.and_then(|(_,_,part)| part).map(|part| (c,d,part)),
            None => None,
        })
    };
    // (whether the face's fold lies within its reach, read at the instant itself: a stretch's end read
    // wholly buried is none, as it was — read a grain within, the hypoid's fold scan found its breaks
    // elsewhere and its trim refused, "a family's pieces do not close", #1038)
    let folded = |f: usize,s: f64,side: f64| -> Result<bool,Unbuilt> { Ok(reading(f,s,side)?.and_then(|(_,_,part)| part).is_some_and(|[lo,hi]| hi-lo < 2.*faces_read[f].1)) };
    // each face's runs of stretches whose shape holds a chord of it, parted where it slides in its own
    // plane (its line turns over there, and its fold changes sides)
    let spans_of = |cuts: &[f64],shapes: &[Vec<Piece>],f: usize| -> Vec<[f64;2]> {
        let mut out: Vec<[f64;2]> = Vec::new();
        for (k,sh) in shapes.iter().enumerate() {
            if !sh.iter().any(|p| matches!(p,Piece::Chord {face,..} if *face == f)) { continue }
            let slides = read.slides.iter().any(|x| x.0 == cuts[k] && x.1.contains(&f));
            match out.last_mut() { Some(r) if r[1] == cuts[k] && !slides => r[1] = cuts[k+1],_ => out.push([cuts[k],cuts[k+1]]) }
        }
        out
    };
    // **where a face's fold enters or leaves its reach**: the wall's side there turns from the reach's
    // end to the fold, so a stretch is cut there and the wall's pieces parted there, each side one
    // polynomial (a cut within the grain of another is that one)
    let (cuts,shapes,breaks) = {
        let mut found: Vec<(usize,f64)> = Vec::new();
        for f in 0..read.faces.len() {
            for [lo,hi] in spans_of(&cuts,&shapes,f) {
                let looks = ((LOOKS as f64*(hi-lo)/(b-a).max(1e-300)).ceil() as usize).max(64);
                let at = |k: usize| if k == looks { hi } else { lo+(hi-lo)*k as f64/looks as f64 };
                let mut was = folded(f,lo,1.)?;
                for k in 1..=looks {
                    let now = folded(f,at(k),if k == looks { -1. } else { 0. })?;
                    if now == was { continue }
                    let (mut x,mut y) = (at(k-1),at(k));
                    while y-x > 1e-15*(b-a).max(1.)*(1.+x.abs()) {
                        let m = 0.5*(x+y);
                        if m <= x || m >= y { break }
                        if folded(f,m,0.)? == was { x = m } else { y = m }
                    }
                    found.push((f,y));
                    was = now;
                }
            }
        }
        let (mut cuts,mut shapes) = (cuts,shapes);
        let mut breaks: Vec<Vec<f64>> = vec![Vec::new();read.faces.len()];
        for (f,x) in found {
            let k = cuts.partition_point(|&c| c <= x).clamp(1,cuts.len()-1)-1;
            let at = if x-cuts[k] <= grain { cuts[k] } else if cuts[k+1]-x <= grain { cuts[k+1] } else {
                cuts.insert(k+1,x);
                let sh = shapes[k].clone();
                shapes.insert(k+1,sh);
                x
            };
            if crate::debug() { eprintln!("general: face {f}'s fold enters or leaves its reach at {at:.9}") }
            breaks[f].push(at);
        }
        (cuts,shapes,breaks)
    };
    let line_numbers = |x: V,y: V| vec![x[0],x[1],x[2],y[0],y[1],y[2]];
    // **the bearers**: each sharp edge's line carried over the whole roll; each face's characteristic
    // line, the part of it its wall is read over (`kept`), over each run of stretches holding a chord
    // of the face
    let mut bearers: Vec<Bearer> = Vec::new();
    for (e,x) in read.edges.iter().enumerate() {
        let Some(([p0,p1],Some(_))) = *x else { continue };
        if read.away_edges[e] { continue }
        let numbers = |s: f64| -> Result<Vec<Vec<f64>>,Unbuilt> { let m = posed(s)?; Ok(vec![line_numbers(m.point(p0),m.point(p1))]) };
        let sheet = sheets(1,&numbers,[a,b],exact,&[])?.remove(0);
        bearers.push(Bearer {sheet:Arc::new(sheet),of:Bears::Edge(e)});
    }
    for f in 0..read.faces.len() {
        for span in spans_of(&cuts,&shapes,f) {
            let numbers = |s: f64| -> Result<Vec<Vec<f64>>,Unbuilt> {
                let (c,d,[lo,hi]) = kept(f,s,side_of(s,span))?.ok_or_else(|| Unbuilt::failed("a face's characteristic line lost partway"))?;
                let m = posed(s)?;
                Ok(vec![line_numbers(m.point(add(c,scale(d,lo))),m.point(add(c,scale(d,hi))))])
            };
            if crate::debug() { eprintln!("general: face {f}'s characteristic line over [{:.6}, {:.6}]",span[0],span[1]) }
            let within: Vec<f64> = breaks[f].iter().copied().filter(|&x| x > span[0] && x < span[1]).collect();
            let sheet = sheets(1,&numbers,span,exact,&within)?.remove(0);
            bearers.push(Bearer {sheet:Arc::new(sheet),of:Bears::Face {face:f}});
        }
    }
    // `end`'s `u` on bearer `bi` at `s`, at instant `w` (read from `side` of it)
    let u_of = |bi: usize,w: &Moving,end: End,s: f64,side: f64| -> Result<f64,Unbuilt> {
        match bearers[bi].of {
            Bears::Edge(e) => {
                let v = tool.edges()[e].v;
                Ok(match end {
                    End::Vertex(x) if x == v[0] => 0.,
                    End::Vertex(x) if x == v[1] => 1.,
                    End::Root {face,..} => { let [g0,g1] = read.along(w,face,e); -g0/g1 }
                    End::Vertex(_) | End::Fold {..} => return Err(Unbuilt::failed("a stretch's end off its edge")),
                })
            }
            Bears::Face {face,..} => {
                let (c,d,[lo,hi]) = kept(face,s,side)?.ok_or_else(|| Unbuilt::failed("a face's characteristic line lost partway"))?;
                Ok((dot(sub(read.point(w,end),c),d)-lo)/(hi-lo))
            }
        }
    };
    // **each stretch's strips**: each piece on its bearer, its moving sides' curves read at one set of
    // stations
    let mut strips: Vec<Vec<Strip>> = (0..bearers.len()).map(|_| Vec::new()).collect();
    for (k,shape) in shapes.iter().enumerate() {
        let span = [cuts[k],cuts[k+1]];
        // each piece's bearer
        let on: Vec<usize> = shape.iter().map(|p| bearers.iter().position(|br| match (br.of,*p) {
            (Bears::Edge(e),Piece::Stretch {edge,..}) => e == edge,
            (Bears::Face {face,..},Piece::Chord {face:f,..}) => face == f && { let [lo,hi] = br.sheet.span(); lo <= span[0] && hi >= span[1] },
            _ => false,
        }).ok_or_else(|| Unbuilt::failed(format!("a piece of the contact over [{}, {}] on no bearer: {p:?}",span[0],span[1])))).collect::<Result<_,_>>()?;
        // the moving sides: each end that is no vertex of its edge bearer, its path in space and its
        // `u` on the bearer
        let mut moving: Vec<(usize,End)> = Vec::new();
        for (p,&bi) in shape.iter().zip(&on) {
            for end in p.ends() {
                let still = matches!((bearers[bi].of,end),(Bears::Edge(_),End::Vertex(_)));
                if !still && !moving.contains(&(bi,end)) { moving.push((bi,end)) }
            }
        }
        let numbers = |s: f64| -> Result<Vec<Vec<f64>>,Unbuilt> {
            let side = side_of(s,span);
            let (w,m) = (twist(s,side)?,posed(s)?);
            let mut out = Vec::new();
            for &(bi,end) in &moving {
                let x = m.point(read.point(&w,end));
                let u = u_of(bi,&w,end,s,side)?;
                out.push(line_numbers(x,x));
                out.push(line_numbers([u,s,0.],[u,s,0.]));
            }
            Ok(out)
        };
        let made = if moving.is_empty() { Vec::new() } else { sheets(2*moving.len(),&numbers,span,exact,&[])? };
        let made: Vec<Arc<Sheet>> = made.into_iter().map(Arc::new).collect();
        let w = [twist(span[0],1.)?,twist(span[1],-1.)?];
        for (p,&bi) in shape.iter().zip(&on) {
            let sides = p.ends().map(|end| -> Result<Side,Unbuilt> {
                let u = [u_of(bi,&w[0],end,span[0],1.)?,u_of(bi,&w[1],end,span[1],-1.)?];
                Ok(match moving.iter().position(|&x| x == (bi,end)) {
                    None => Side {u,curve:Rail::curve(bearers[bi].sheet.clone(),u[0]),pcurve:Pcurve::Line {a:[u[0],span[0]],b:[u[1],span[1]]}},
                    Some(j) => Side {u,curve:Rail::curve(made[2*j].clone(),0.),pcurve:Pcurve::Curve(Arc::new(Rail::curve(made[2*j+1].clone(),0.)))},
                })
            });
            let [lo,hi] = sides;
            strips[bi].push(Strip {span,sides:[lo?,hi?]});
        }
    }
    if crate::debug() {
        for (bi,br) in bearers.iter().enumerate() {
            let what = match br.of { Bears::Edge(e) => format!("edge {e}"),Bears::Face {face,..} => format!("face {face}") };
            for st in &strips[bi] { eprintln!("general: bearer {bi} ({what}) strip over [{:.9}, {:.9}] u {:?} to {:?}",st.span[0],st.span[1],st.sides[0].u,st.sides[1].u) }
        }
    }
    // the candidates: each bearer holding strips, its strips its faces
    let held: Vec<usize> = (0..bearers.len()).filter(|&bi| !strips[bi].is_empty()).collect();
    let breps: Vec<Brep> = held.iter().map(|&bi| faces_of(&bearers[bi],&strips[bi],exact)).collect::<Result<_,_>>()?;
    let surfaces: Vec<Surface> = held.iter().map(|&bi| breps[held.iter().position(|&x| x == bi).unwrap()].faces()[0].surface.clone()).collect();
    // **a fan that passes back through itself, its sheet restricted to runs of stretches**, found
    // before the bearers are met, so a meeting beside a rail is traced on each run's own wall
    // (#942 T1d-cube: traced on the whole wall, the trace's feet fell on the fold its other run
    // lays over it, and its branches ran 1e-5 off both walls, one out and back along itself)
    let spans: Vec<Vec<[f64;2]>> = held.iter().map(|&bi| strips[bi].iter().map(|st| st.span).collect()).collect();
    let mut breps = breps;
    let split = crossed(&mut breps,&spans,&surfaces,tol,pinches)?;
    // (each split bearer's runs as the walls they are, once)
    let walls: Vec<Option<Vec<(Brep,Surface)>>> = split.iter().zip(&breps).map(|(sp,b)| sp.as_ref().map(|r| run_walls(b,&r.walls))).collect();
    let pieces = |x: usize| -> Vec<(&Brep,&Surface)> { match &walls[x] {
        None => vec![(&breps[x],&surfaces[x])],
        Some(w) => w.iter().map(|(b,s)| (b,s)).collect(),
    } };
    // (each two bearers met on their own, across the cores — their crossings beside a path traced a
    // second or more a pair, 28 s of the hypoid's build one after another — and gathered in the
    // pairs' order, as they were)
    let pairs: Vec<(usize,usize)> = (0..held.len()).flat_map(|x| (x+1..held.len()).map(move |y| (x,y))).collect();
    // Evaluate each event just once for all incident edge/face pairs.
    let stations = cuts.iter().map(|&s| twist(s,if s == b { -1. } else { 1. })).collect::<Result<Vec<_>,_>>()?;
    let met_pairs = crate::util::par::map_in_order(&pairs,|&(x,y)| -> Result<(Option<Given>,Vec<Given>),Unbuilt> {
        let mut per_run: Vec<Given> = Vec::new();
        let (bi,bj) = (held[x],held[y]);
        let mut curves = Vec::new();
        let mut touches: Vec<V> = Vec::new();
        let mut births: Vec<V> = Vec::new();
        match (bearers[bi].of,bearers[bj].of) {
            // **two faces with an edge in common**: where their chords' ends on it meet — the
            // instant the roots of their `n · v` along it cross, which ends a stretch of the edge —
            // the two walls touch, each resting there on the edge's fan: each such point given as
            // a touch (the helical rack's flank and cap, the flank's rail ending on the cap's wall
            // where the cap's chord is born, a double root the trim's search could not prove)
            (Bears::Face {face:f},Bears::Face {face:g}) => {
                let has = |shape: &[Piece],end: End| shape.iter().any(|p| p.ends().contains(&end));
                for &e in read.faces[f].1.iter().filter(|e| read.faces[g].1.contains(e)) {
                    let ends = [End::Root {edge:e,face:f},End::Root {edge:e,face:g}];
                    for k in 1..shapes.len() {
                        let either = |end: End| has(&shapes[k-1],end) || has(&shapes[k],end);
                        if !(either(ends[0]) && either(ends[1])) { continue }
                        let m = posed(cuts[k])?;
                        for side in [-1.,1.] {
                            let w = twist(cuts[k],side)?;
                            let [p,q] = ends.map(|end| m.point(read.point(&w,end)));
                            if distance(p,q) > 4.*tol { continue }
                            for x in [p,q] { if !touches.contains(&x) { touches.push(x) } }
                        }
                    }
                }
            }
            // **two edges with a vertex in common**: its path, a rail of both
            (Bears::Edge(e),Bears::Edge(e2)) => {
                let (v,v2) = (tool.edges()[e].v,tool.edges()[e2].v);
                for i in 0..2 { if v2.contains(&v[i]) { curves.push(Rail::curve(bearers[bi].sheet.clone(),i as f64)) } }
            }
            // **a face and an edge of it**: the path of where the face's chord reaches the edge, where
            // the two touch — over each stretch whose shape holds that end on a chord of the face, so
            // each piece ends where the end is born or passes a vertex, and none is given where the
            // face's chord there is buried (`Tool::fold`) and its wall holds no face
            (Bears::Edge(e),Bears::Face {face,..}) | (Bears::Face {face,..},Bears::Edge(e)) => {
                let end = End::Root {edge:e,face};
                let span = if let Bears::Face {..} = bearers[bi].of { bearers[bi].sheet.span() } else { bearers[bj].sheet.span() };
                // At a whole-edge event the two walls meet on the
                // ruling itself. Give that rim by identity as well as
                // any ordinary contact paths on the adjacent intervals.
                if read.faces[face].1.contains(&e) {
                    let edge = if matches!(bearers[bi].of,Bears::Edge(_)) { bi } else { bj };
                    for (&s,w) in cuts.iter().zip(&stations) {
                        if span[0] <= s && s <= span[1] && read.edge_contact(w,face,e).1 {
                            curves.push(Rim::curve(bearers[edge].sheet.clone(),s));
                        }
                    }
                }
                let holds = |shape: &[Piece]| shape.iter().any(|p| matches!(p,Piece::Chord {face:f,ends} if *f == face && ends.contains(&end)));
                let given_at = |k: usize| k < shapes.len() && cuts[k] >= span[0] && cuts[k+1] <= span[1] && holds(&shapes[k]);
                for (k,shape) in shapes.iter().enumerate() {
                    // (each end of a run of the path — where the face's fold passes the edge, or the
                    // face's chord there is born or dies — a corner a crossing of the two walls
                    // beside their path may be born at, `beside_rails`, `completed`)
                    // (not at an end of the roll, where the walls end on the tool posed there)
                    if given_at(k) && k > 0 && !given_at(k-1) { births.push(posed(cuts[k])?.point(read.point(&twist(cuts[k],1.)?,end))) }
                    if given_at(k) && k+1 < shapes.len() && !given_at(k+1) { births.push(posed(cuts[k+1])?.point(read.point(&twist(cuts[k+1],-1.)?,end))) }
                    if cuts[k] < span[0] || cuts[k+1] > span[1] || !holds(shape) { continue }
                    let span = [cuts[k],cuts[k+1]];
                    let numbers = |s: f64| -> Result<Vec<Vec<f64>>,Unbuilt> {
                        let y = posed(s)?.point(read.point(&twist(s,side_of(s,span))?,end));
                        Ok(vec![line_numbers(y,y)])
                    };
                    curves.push(Rail::curve(Arc::new(sheets(1,&numbers,[cuts[k],cuts[k+1]],exact,&[])?.remove(0)),0.));
                }
            }
        }
        // **where two walls sharing a rail cross away from it**: a given meeting is the whole of it,
        // and two edges' fans from one corner cross a second time beside its path — the cube
        // tumbling 5°, its top front edge's fan and its top side edge's, the hole between them left
        // open — as an edge's fan crosses the wall of a face of it beside the path of the chord's
        // end on the edge, from where the face's fold passes the edge (#942 T1d-hypoid: the
        // hypoid's tooth, its flank's wall and its toe edge's fan, a piece of the fan both the
        // boundary and off it): traced from where an edge of either crosses the other, where the
        // two meet at an angle. An edge's fan touches its face's wall all along their path, so a
        // seed where the two meet shallowly lies beside that touch and its trace is ill-conditioned
        // (`SHALLOWEST`); a branch's end at the corner where it is born is carried onto it
        // (an edge's fan and the wall of a face of it are always given their meeting, its paths
        // and crossings, none at all where they have none: where the face's chord ends on the edge
        // on the side its fold buries, the wall is not read there, and the fan's side along that end
        // lies on the sheet folded away, grazing the wall's fold within a ten-thousandth — a search
        // the trim refused, reading more boxes than any search may, #942 T1d-hypoid)
        let of_face = match (bearers[bi].of,bearers[bj].of) {
            (Bears::Edge(e),Bears::Face {face}) | (Bears::Face {face},Bears::Edge(e)) => read.faces[face].1.contains(&e),
            _ => false,
        };
        // (two faces' walls touching where their chords' ends meet: a seed there is shallow)
        if !curves.is_empty() || of_face || !touches.is_empty() {
            let shallowest = if of_face || !touches.is_empty() { SHALLOWEST } else { 0. };
            let beside = |a: &Brep,sa: &Surface,b: &Brep,sb: &Surface| -> Vec<Curve> {
                // (an edge's fan and its face's wall: each branch cut to the stretches of it lying on
                // both walls — a trace runs on past where a wall ends, over its sheet carried on, 1.5e-2
                // off it where the roll ends beside the corner — and carried on to its corner)
                let met: Vec<Curve> = if of_face {
                    let located = [Located::new(a,tol),Located::new(b,tol)];
                    let boxes = located.each_ref().map(parameters_of);
                    beside_rails(a,sa,b,sb,&curves,shallowest,tol).into_iter().flat_map(|c| on_wall(&c,sa,tol)
                        .into_iter().flat_map(|c| on_wall(&c,sb,tol))
                        .flat_map(|c| completed(c,[sa,sb],&located,boxes,&births,size,tol)).collect::<Vec<_>>()).collect()
                } else {
                    beside_rails(a,sa,b,sb,&curves,shallowest,tol).into_iter().map(|c| {
                        let c = ended_on_rails(c,a,sa,b,sb,&curves,tol);
                        if let (Bears::Edge(_),Bears::Edge(_),[rail]) = (bearers[bi].of,bearers[bj].of,curves.as_slice()) {
                            return super::ruled_branch::compact(sa,sb,rail,&c,tol).unwrap_or(c)
                        }
                        c
                    }).collect()
                };
                // (each piece of a branch beside a corner ended on the same rail gives the rail's
                // stretch to the corner again: given once)
                let same = |x: &Curve,y: &Curve| match (crate::geom::curve_domain(x),crate::geom::curve_domain(y)) {
                    (Some([x0,x1]),Some([y0,y1])) => [0.,0.5,1.].iter().all(|&f| x.point(x0+(x1-x0)*f) == y.point(y0+(y1-y0)*f)),
                    _ => false,
                };
                let mut once: Vec<Curve> = Vec::new();
                for c in met { if !once.iter().any(|d| same(d,&c)) { once.push(c) } }
                once
            };
            if split[x].is_none() && split[y].is_none() {
                let met = beside(&breps[x],&surfaces[x],&breps[y],&surfaces[y]);
                curves.extend(met);
            } else {
                for (a,sa) in pieces(x) { for (b,sb) in pieces(y) {
                    let met = beside(a,sa,b,sb);
                    if crate::debug() { for c in &met { let d = crate::geom::curve_domain(c).unwrap_or([0.,1.]); eprintln!("general: given between bearers {bi} and {bj}, run by run: {} from {:?} to {:?}",c.kind(),c.point(d[0]),c.point(d[1])) } }
                    if !met.is_empty() { per_run.push(Given {surfaces:[sa.clone(),sb.clone()],curves:met,touches:Vec::new()}) }
                } }
            }
        }
        if crate::debug() { for c in &curves { eprintln!("general: given between bearers {bi} and {bj}: {} from {:?} to {:?}",c.kind(),crate::geom::curve_domain(c).map(|d| c.point(d[0])),crate::geom::curve_domain(c).map(|d| c.point(d[1]))) } }
        if crate::debug() && !touches.is_empty() { eprintln!("general: given between bearers {bi} and {bj}: touches {touches:?}") }
        let given = (!curves.is_empty() || of_face || !touches.is_empty()).then(|| Given {surfaces:[surfaces[x].clone(),surfaces[y].clone()],curves,touches});
        Ok((given,per_run))
    });
    let mut given: Vec<Given> = Vec::new();
    let mut per_run: Vec<Given> = Vec::new();
    for met in met_pairs {
        let (g,runs) = met?;
        given.extend(g);
        per_run.extend(runs);
    }
    // **a face's two walls either side of its slide** (#1040): one ends at the slide where the other
    // starts, each along its half of the line both come to, parted at the fold both come to there,
    // `P*`, where the two touch — each wall's fold rail runs into the other there, tangent to it, a
    // search the trim refused, reading more boxes than any may. Given their meeting: none near `P*`
    // (the two are the kept parts of one sheet either side of the fold, meeting only there), and
    // their crossings away from it, traced from where an edge of either crosses the other off both
    // rims at the slide
    for (s0,faces) in &read.slides {
        for &f in faces {
            let at = |end: usize| held.iter().position(|&bi| matches!(bearers[bi].of,Bears::Face {face} if face == f) && bearers[bi].sheet.span()[end] == *s0);
            let (Some(x),Some(y)) = (at(1),at(0)) else { continue };
            let rims = [Rim::curve(bearers[held[x]].sheet.clone(),*s0),Rim::curve(bearers[held[y]].sheet.clone(),*s0)];
            let curves = beside_rails(&breps[x],&surfaces[x],&breps[y],&surfaces[y],&rims,0.,tol);
            if crate::debug() { eprintln!("general: face {f}'s walls either side of its slide at {s0} given {} crossings",curves.len()) }
            given.push(Given {surfaces:[surfaces[x].clone(),surfaces[y].clone()],curves,touches:Vec::new()});
        }
    }
    // **each bearer's whole meeting with each face of the tool at either end**
    let ends = [posed(a)?,posed(b)?];
    let poses: Vec<Brep> = ends.iter().map(|m| tool.moved(m)).collect();
    let located = crate::query::Located::new(tool,tol);
    let boxes: Vec<Vec<crate::geom::Box3>> = poses.iter().map(|p| (0..p.faces().len()).map(|fi| crate::query::face_box(p,fi)).collect()).collect();
    let walled: Vec<crate::geom::Box3> = breps.iter().map(|s| s.bounds()).collect();
    let jobs: Vec<(usize,usize,usize)> = (0..held.len()).flat_map(|k| (0..2).flat_map(move |e| (0..tool.faces().len()).map(move |fi| (k,e,fi)))).collect();
    let met: Vec<Given> = crate::util::par::indices(jobs.len(),|j| {
        let (k,e,fi) = jobs[j];
        let br = &bearers[held[k]];
        let [lo,hi] = br.sheet.span();
        // (the bearer's own end at this end of the roll, where its span holds it, and the faces its
        // line lies on there: an edge's two, crossing each simply; a face's characteristic line its
        // face, touching it)
        let at_end = if e == 0 { lo == a } else { hi == b };
        let (on,order) = match br.of { Bears::Edge(edge) => (read.edges[edge].and_then(|x| x.1).map_or(vec![],|f| f.to_vec()),1),
            Bears::Face {face,..} => (vec![face],2) };
        let touch = (at_end && on.contains(&fi)).then_some((e as f64,order));
        let f = &poses[e].faces()[fi];
        let mut curves: Vec<Curve> = touch.map(|_| Rim::curve(br.sheet.clone(),if e == 0 { lo } else { hi })).into_iter().collect();
        if touch.is_some() || crate::boolean::overlap(&walled[k],&boxes[e][fi],tol) {
            let back = ends[e].inverse();
            let place = |p: V| located.face_place(fi,back.point(p));
            // (the strips' corners on the rim there, where a branch leaving the rim at the end of a
            // piece of the contact — beside where its `h` reads it — ends exactly)
            let at = if e == 0 { lo } else { hi };
            // A second branch can leave an edge's end rim only
            // where its normal speed vanishes. An ordinary corner
            // near that root must not capture it just because both
            // lie in the same marching cell (AlignedContact.lean).
            let can_leave = |u: f64| {
                let Bears::Edge(edge) = br.of else { return true };
                let ([p,q],_) = read.edges[edge].unwrap();
                let w = stations[if e == 0 { 0 } else { stations.len()-1 }].w;
                let n = read.faces[fi].0;
                let x = add(p,scale(sub(q,p),u));
                dot(n,w.velocity(x)).abs() <= norm(cross(n,w.omega))*tol
                    + 1e-13*(norm(w.v0)+norm(w.omega)*norm(x))
            };
            let corners: Vec<[f64;2]> = if touch.is_none() { Vec::new() } else {
                strips[held[k]].iter().flat_map(|st| (0..2).filter(move |&i| st.span[i] == at)
                    .flat_map(move |i| st.sides.iter().map(move |sd| [sd.u[i],e as f64])))
                    .filter(|c| can_leave(c[0])).collect()
            };
            curves.extend(super::contacts::pose_meeting(&Rolled(&br.sheet,br.sheet.span()),&f.surface,boxes[e][fi],touch,None,&corners,&place,tol));
        }
        if crate::debug() && !curves.is_empty() {
            let what = match br.of { Bears::Edge(x) => format!("edge {x}"),Bears::Face {face,..} => format!("face {face}") };
            eprintln!("general: bearer {} ({what}) meets the tool's face {fi} at end {e}{}: {:?}",held[k],if touch.is_some() { ", touching" } else { "" },
                curves.iter().map(|c| { let d = crate::geom::curve_domain(c).unwrap_or([0.,0.]); (c.kind(),c.point(d[0]),c.point(d[1])) }).collect::<Vec<_>>());
        }
        Given {surfaces:[surfaces[k].clone(),f.surface.clone()],curves,touches:Vec::new()}
    });
    given.extend(met);
    // **each face posed at an instant it slides in its own plane** (#1040, `slides`): there its plane
    // stands still to first order, its `n · v` nought all over it, and its second rate `F″` affine
    // over it, nought along the line its chords either side come to: the part of the face where `F″`
    // is positive stands clear of the face's own neighbouring instants either side, a piece of the
    // sweep's boundary of its own, as the tool's faces at the roll's ends are — a candidate, the trim
    // keeping what bounds. Given its whole meeting with each bearer: the face's own walls either
    // side end on it touching it along their rims there (as at the roll's ends), each edge's fan
    // crosses it along its rim there, read either side of the instant, and any other crosses it where
    // they meet
    let mut slid: Vec<Brep> = Vec::new();
    for (s0,faces) in &read.slides {
        let s0 = *s0;
        if s0 < a || s0 > b { continue }
        let pose = posed(s0)?;
        let moved = tool.moved(&pose);
        let back = pose.inverse();
        for &fi in faces {
            let alone = face_alone(&moved,fi);
            let f = &alone.faces()[0];
            let within = crate::query::face_box(&alone,0);
            let met: Vec<Given> = crate::util::par::indices(held.len(),|k| {
                let br = &bearers[held[k]];
                let [lo,hi] = br.sheet.span();
                // (the bearer's line lies on the face there: the face's own wall, touching it, or an
                // edge of the face's fan, crossing it)
                let order = match br.of { Bears::Edge(edge) => read.faces[fi].1.contains(&edge).then_some(1),
                    Bears::Face {face} => (face == fi).then_some(2) };
                let on = order.filter(|_| lo <= s0 && s0 <= hi);
                let mut curves: Vec<Curve> = on.map(|_| Rim::curve(br.sheet.clone(),s0)).into_iter().collect();
                if on.is_some() || crate::boolean::overlap(&walled[k],&within,tol) {
                    let place = |p: V| located.face_place(fi,back.point(p));
                    // the bearer's stretches either side of the instant, each touching the face at its
                    // end there where its line lies on it
                    let parts: Vec<([f64;2],Option<(f64,u32)>)> = if lo < s0 && s0 < hi {
                        vec![([lo,s0],on.map(|o| (1.,o))),([s0,hi],on.map(|o| (0.,o)))]
                    } else {
                        vec![([lo,hi],on.map(|o| (if hi == s0 { 1. } else { 0. },o)))]
                    };
                    for (part,touch) in parts {
                        // (the strips' corners on the rim there, as at the roll's ends)
                        let corners: Vec<[f64;2]> = match touch { None => Vec::new(),
                            Some((e,_)) => strips[held[k]].iter().flat_map(|st| (0..2).filter(move |&i| st.span[i] == s0)
                                .flat_map(move |i| st.sides.iter().map(move |sd| [sd.u[i],e]))).collect() };
                        curves.extend(super::contacts::pose_meeting(&Rolled(&br.sheet,part),&f.surface,within,touch,None,&corners,&place,tol));
                    }
                }
                if crate::debug() && !curves.is_empty() {
                    eprintln!("general: bearer {} meets face {fi} posed where it slides, at {s0}: {:?}",held[k],
                        curves.iter().map(|c| { let d = crate::geom::curve_domain(c).unwrap_or([0.,0.]); (c.kind(),c.point(d[0]),c.point(d[1])) }).collect::<Vec<_>>());
                }
                Given {surfaces:[surfaces[k].clone(),f.surface.clone()],curves,touches:Vec::new()}
            });
            given.extend(met);
            slid.push(alone);
        }
    }
    let (breps,given) = given_to_runs(breps,walls,&split,&surfaces,given,per_run,tol)?;
    let mut out = breps.into_iter().map(|b| with_poles(b,tol)).collect::<Vec<_>>();
    out.extend(poses);
    out.extend(slid);
    Ok((out,given,culled))
}

/// At a fixed end of a moving contact line the strip has two distinct
/// parameter corners but only one spatial vertex. Preserve the parameter
/// edge as a degenerate coedge, so arrangement cannot discard it as a
/// short ordinary edge and strand its incident rims. Do this after
/// generating meetings, which still need the original parameter rails.
fn with_poles(b: Brep,tol: f64) -> Brep {
    let mut poles = Vec::new();
    for id in b.edge_ids() {
        let e = b.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let Some(rail) = c.defined::<Rail>() else { continue };
        let [p,q] = e.v.map(|v| b.vertex(v).p);
        if distance(p,q) <= tol && rail.fixed_at(e.t,p,tol) {
            poles.push((id,e.v));
        }
    }
    if poles.is_empty() { return b }
    let mut vertex: Vec<_> = b.vertex_ids().collect();
    for &(_, [a,z]) in &poles {
        let (i,j) = (vertex[a.index()],vertex[z.index()]);
        for v in &mut vertex { if *v == j { *v = i } }
    }
    let ends: Vec<_> = b.edge_ids().map(|id| (id,b.edge(id).v.map(|x| vertex[x.index()]))).collect();
    let mut out = b.edit();
    for (id,_) in poles { out.make_edge_degenerate(id) }
    for (id,v) in ends { out.set_edge_ends(id,v) }
    out.compacted();
    out.finish()
}

/// Can two distinct rulings meet away from a stationary endpoint?
/// Project onto n × D(t), normal to the earlier ruling. By
/// RuledBranch.ruledSecant the remaining gap is a convex combination
/// of the two rails' projected displacements. Test *all* t against
/// *all* velocity times at once. A strict sign on each moving rail
/// leaves only a possible pole (RuledBranch.onlyPole).
/// A false result is inconclusive and retains the full pair search.
pub fn ordered_fan(sheet: &Sheet,tol: f64) -> bool {
    use crate::enclose::{add3,c3,cross3,dot3,Enclosed};
    use crate::util::interval::Iv;
    if !matches!(sheet.run,Run::Line) || sheet.is_ring() || sheet.closed || !(tol.is_finite() && tol > 0.) { return false }
    let [a,b] = sheet.span();
    let mid = 0.5*(a+b);
    let ends = [0.,1.].map(|u| sheet.rim(u,mid).0);
    let pad = tol/16.;
    // Bound a possible pole directly from its three quintics. At
    // u=1, evaluating A + (B-A) would lose the cancellation of A.
    let fixed = [0,1].map(|k| {
        if distance(sheet.rim(k as f64,a).0,ends[k]) > pad { return false }
        (0..sheet.stations.spans.len()).all(|j| {
            let coeff = &sheet.coefficients(j)[3*k..3*k+3];
            let delta = std::array::from_fn(|i| {
                coeff[i].iter().rev().fold(Iv::point(0.),|v,&c| v*Iv::new(-1.,1.)+c)-Iv::point(ends[k][i])
            });
            dot3(delta,delta).hi() <= Iv::point(pad).square().lo()
        })
    });
    if fixed == [true,true] { return false }
    let rails = [0.,1.].map(|u| sheet.enclose([[u,u],[a,b]]));
    // n is just a trial direction. Bound the ruling after allowing
    // both ends to move by pad (pole identification and joins).
    let moving = usize::from(fixed[0]);
    let n = cross(sub(ends[1],ends[0]),rails[moving].d[1].map(Iv::mid));
    let d = add3(rails[0].d[0],[Iv::new(-2.*pad,2.*pad);3]);
    let sep = cross3(c3(n),d);
    let positive = |dv| (0..2).all(|i| fixed[i] || dot3(sep,add3(rails[i].d[1],[dv;3])).lo() > 0.);
    if !positive(Iv::point(0.)) { return false }

    // Independent quintics may differ by roundoff at a join. At a
    // knot enclose includes both sides. For a continuous representative
    // move the left piece's end to the right piece's start, tapering
    // the correction linearly to zero at the left piece's start.
    let mut rate = 0f64;
    for w in sheet.stations.spans.windows(2) {
        let [lo,hi] = w[0];
        for (i,&pole) in fixed.iter().enumerate() {
            if pole { continue }
            let join = sheet.enclose([[i as f64;2],[hi,hi]]);
            let jump = norm(join.at.map(|x| (x-x).mag()));
            if !(jump <= pad) { return false }
            rate = rate.max((Iv::point(jump)/(Iv::point(hi)-Iv::point(lo))).mag());
        }
    }
    rate.is_finite() && positive(Iv::new(-rate,rate))
}

/// **A bearer whose fan passes back through itself, its sheet a surface per run of stretches**
/// (#942 T1d-cube): an edge's fan is one wall over the whole roll, its strips each a face on it, and
/// where the edge's line passes back through where it stood a while before — the bench's cube
/// tumbling 75°, its edge 5's strip over `[0.39, 0.50]` crossing its strip over `[0.23, 0.29]` — two
/// faces of one surface cross, a meeting of a surface with itself that no given meeting describes,
/// and the trim refused it from its witness. Each two of a bearer's stretches are met as two
/// surfaces, its wall restricted to each (`Sheet::restricted`), from where an edge of either's
/// strips crosses the other away from the rim they share (`beside_rails`); a fan crossing itself
/// nowhere stays one surface, as it was. One that does is cut into the fewest runs of stretches that
/// part every two crossing ones, each run a surface of its own — the whole wall framed at the run, so
/// every curve on the wall lies on it — and a candidate of its own (the trim meets no two faces of
/// one candidate); each
/// meeting given of the whole wall is given of each run, and each two runs are given the rim they
/// share and where they cross, met run against run as the wall restricted to each (past a stretch
/// its own end pieces carried on, so two runs of one wall meet only where it crosses itself), so a
/// branch is one curve across a run.
fn crossed(breps: &mut [Brep],spans: &[Vec<[f64;2]>],surfaces: &[Surface],tol: f64,policy: &mut Pinches) -> Result<Vec<Option<Runs>>,Unbuilt> {
    let surface_of = |sheet: &Sheet,[s0,s1]: [f64;2]| -> Result<Surface,Unbuilt> {
        let r = Arc::new(sheet.restricted([s0,s1]).map_err(Unbuilt::Failed)?.layered());
        let (p,du,ds) = r.d1([0.5,0.5*(s0+s1)]);
        let normal = crate::util::space::normalised(cross(du,ds)).unwrap_or([0.,0.,1.]);
        Ok(Surface::Defined(Frame::about(p,normal),crate::geom::DefinedSurface::of_shared(r)))
    };

    // per bearer split: its runs, each its span, surface and faces' indices, and the curves given
    // between each two runs
    let mut split: Vec<Option<Runs>> = vec![None;breps.len()];
    // On a first pass, preserve the ordinary trim when a crossing
    // cannot be separated from the rim at the worst meeting angle.
    // Once that trim has failed, the existing retry can use a
    // certified interior crossing beyond the ordinary off-rail band.
    let clearance = if matches!(policy,Pinches::Retry | Pinches::Split) { 2.*tol }
        else { Tol::new(tol).on_meeting(0.) };
    for x in 0..breps.len() {
        let Some(sheet) = surfaces[x].defined_shared::<Sheet>() else { continue };
        let sheet = &sheet;
        let mut stretches: Vec<[f64;2]> = spans[x].clone();
        stretches.sort_by(|a,b| a[0].total_cmp(&b[0]));
        stretches.dedup();
        if stretches.len() < 2 || ordered_fan(sheet,tol) { continue }
        let alone: Vec<Surface> = stretches.iter().map(|&sp| surface_of(sheet,sp)).collect::<Result<_,_>>()?;
        let faces_on = |k: usize| -> Brep {
            let mut ed = breps[x].clone().edit();
            let keep: Vec<bool> = spans[x].iter().map(|&sp| sp == stretches[k]).collect();
            ed.retain_faces(|i,_| keep[i.index()]);
            for fi in 0..ed.faces().len() { ed.set_face_surface(FaceId::new(fi),alone[k].clone()); }
            ed.compacted();
            ed.finish()
        };
        let pieces: Vec<Brep> = (0..stretches.len()).map(faces_on).collect();
        let rim = |i: usize,j: usize| -> Vec<Curve> {
            if stretches[i][1] == stretches[j][0] { vec![Rim::curve(sheet.clone(),stretches[i][1])] } else { Vec::new() }
        };
        // (each two stretches met on their own, across the cores, gathered in order: a hundred and
        // more pairs a fan, 9 s of the hypoid's build one after another)
        let ij: Vec<(usize,usize)> = (0..stretches.len()).flat_map(|i| (i+1..stretches.len()).map(move |j| (i,j))).collect();
        // The split planner consumes only the indices. For a seeded
        // pair sharing a rim, a single certified off-rim crossing
        // suffices. Build curves on the resulting runs below.
        let met = crate::util::par::map_in_order(&ij,|&(i,j)| {
            let rails = rim(i,j);
            let (a,sa,b,sb) = (&pieces[i],&alone[i],&pieces[j],&alone[j]);
            let Some(seeds) = beside_seeds(a,sa,b,sb,&rails,0.,tol) else { return false };
            let span = [stretches[i][0],stretches[i][1],stretches[j][1]];
            if !rails.is_empty() && super::fold_witness::crosses(sheet,span,clearance) {
                if crate::timing() { eprintln!("general: proved fan crossing over {span:?}") }
                return true
            }
            !trace_beside(a,sa,b,sb,&rails,tol,Some(seeds),&[]).is_empty()
        });
        let mut crossing: Vec<(usize,usize)> = ij.into_iter().zip(met).filter_map(|(ij,hit)| hit.then_some(ij)).collect();
        // A short self-intersection can lie entirely between the
        // edge search seeds. Test shared rims analytically before
        // concluding that the fan needs no split.
        if crossing.is_empty() && matches!(sheet.run,Run::Line) && matches!(policy,Pinches::Detect | Pinches::Retry | Pinches::Split) {
            for (i,w) in stretches.windows(2).enumerate() {
                if w[0][1] == w[1][0] && missed_pinch(sheet,w[0][1],&pieces[i],&pieces[i+1],tol) {
                    if matches!(policy,Pinches::Detect | Pinches::Retry) {
                        *policy = Pinches::Available;
                        break;
                    }
                    crossing.push((i,i+1));
                }
            }
        }
        if crossing.is_empty() { continue }
        // the fewest cuts parting every two crossing stretches: each pair's first cut at its later
        // stretch where no cut already parts it (the earliest-ending first)
        let mut by_end = crossing;
        by_end.sort_by_key(|&(i,j)| (j,i));
        let mut cuts: Vec<usize> = Vec::new();
        for &(i,j) in &by_end { if !cuts.iter().any(|&c| c > i && c <= j) { cuts.push(j) } }
        // A crossing may reach a fold just before the first detected
        // pair. Prefer that common corner as a section when it separates
        // all the same pairs. The two runs can then share the exact
        // pinch and use its regular continuation instead of marching
        // onto a nearby, nonsingular rim.
        let mut adjacent = Vec::new();
        if matches!(sheet.run,Run::Line) {
            for cut in &mut cuts {
                let first = by_end.iter().filter(|&&(i,j)| i < *cut && *cut <= j)
                    .map(|&(i,_)| i+1).max().unwrap_or(*cut);
                if let Some(at) = (first..=*cut).rev().find(|&k| {
                    let t = stretches[k][0];
                    stretches[k-1][1] == t && missed_pinch(sheet,t,&pieces[k-1],&pieces[k],tol)
                }) {
                    if at != *cut {
                        // The crossing leaves a pinch quadratically.
                        // Adjacent regular rims on the two runs can
                        // cut it at almost coincident points, creating
                        // a sliver shorter than STEP reader tolerances.
                        adjacent.extend([stretches[at-1][0],stretches[at][1]]);
                        *cut = at;
                    }
                }
            }
        }
        cuts.sort();
        let run_of = |k: usize| cuts.iter().filter(|&&c| c <= k).count();
        let runs = cuts.len()+1;
        let mut out: Vec<([f64;2],Surface)> = Vec::new();
        for r in 0..runs {
            let ks: Vec<usize> = (0..stretches.len()).filter(|&k| run_of(k) == r).collect();
            let sp = [stretches[ks[0]][0],stretches[ks[ks.len()-1]][1]];
            out.push((sp,surface_of(sheet,sp)?));
        }
        let mut ed = std::mem::take(&mut breps[x]).edit();
        for (fi,sp) in spans[x].iter().enumerate() {
            let k = stretches.iter().position(|s| s == sp).unwrap_or(0);
            ed.set_face_surface(FaceId::new(fi),out[run_of(k)].1.clone());
        }
        breps[x] = ed.finish();
        // (each two runs met again as the two surfaces they are, so a branch crossing several of a
        // run's stretches is one curve: traced a pair of stretches at a time, its pieces ended some
        // tolerances apart where one stretch gives way to the next, and closed nothing)
        let walls = run_walls(&breps[x],&out);
        let mut between: Vec<(usize,usize,Vec<Curve>)> = Vec::new();
        for g in 0..runs { for h in g+1..runs {
            let rails: Vec<Curve> = if out[g].0[1] == out[h].0[0] { vec![Rim::curve(sheet.clone(),out[g].0[1])] } else { Vec::new() };
            let ((rg,sg),(rh,sh)) = (&walls[g],&walls[h]);
            // Build the regular continuation out of a pinch first.
            // Seeds already on that crossing need no separate march
            // back into the ill-conditioned end.
            let handles = if let Some(rim) = rails.first() {
                let at = out[g].0[1];
                pinches(sheet,at).into_iter().filter_map(|u| {
                    let p = sheet.d1([u,at]).0;
                    let start = corner_on(rg,rh,rim,p,crate::tolerant::ON_CURVE*tol,tol);
                    handle(sheet,at,u,start,[out[g].0[0],out[h].0[1]],tol).map(|c| (start.unwrap_or(p),c))
                }).collect::<Vec<_>>()
            } else { Vec::new() };
            let seeds = beside_seeds(rg,sg,rh,sh,&rails,0.,tol);
            let mut met = trace_beside(rg,sg,rh,sh,&rails,tol,seeds,&handles);
            if let Some(rim) = rails.first() {
                met = met.into_iter().map(|c| ended_at_pinch(c,rg,sg,rh,sh,rim,tol)).collect();
                if !handles.is_empty() {
                    let ends = |c: &Curve| { let d = crate::geom::curve_domain(c).unwrap_or([0.,1.]); [c.point(d[0]),c.point(d[1])] };
                    met.retain(|c| !ends(c).iter().any(|&e| handles.iter().any(|(p,_)| distance(*p,e) <= crate::tolerant::ON_CURVE*tol)));
                    met.extend(handles.into_iter().map(|(_,c)| c));
                }
            }
            let mut curves = rails;
            curves.extend(met);
            between.push((g,h,curves));
        } }
        if crate::debug() { eprintln!("general: a fan cut into {} runs: {:?}",out.len(),out.iter().map(|r| r.0).collect::<Vec<_>>()) }
        split[x] = Some(Runs {walls:out,between,adjacent});
    }
    Ok(split)
}

/// A split bearer's runs, each its span and surface, and the curves given between each two runs.
#[derive(Clone)]
struct Runs {
    walls: Vec<([f64;2],Surface)>,
    between: Vec<(usize,usize,Vec<Curve>)>,
    adjacent: Vec<f64>,
}

/// A split bearer's runs as the walls they are (`crossed`): each the faces on it and its surface.
fn run_walls(b: &Brep,runs: &[([f64;2],Surface)]) -> Vec<(Brep,Surface)> {
    runs.iter().map(|r| (b.filter_faces(|_,f| f.surface == r.1),r.1.clone())).collect()
}

/// **The meetings given of split walls, given of their runs** (#942 T1d-cube): each split bearer a
/// candidate per run, and each meeting given of its whole wall given of each run (`on_run`); with
/// `per_run`, the meetings found run by run, joined to their runs' meetings.
fn given_to_runs(breps: Vec<Brep>,walls: Vec<Option<Vec<(Brep,Surface)>>>,split: &[Option<Runs>],surfaces: &[Surface],
    given: Vec<crate::topo::Given>,per_run: Vec<crate::topo::Given>,tol: f64) -> Result<(Vec<Brep>,Vec<crate::topo::Given>),Unbuilt> {
    use crate::topo::Given;
    if split.iter().all(Option::is_none) { return Ok((breps,given)) }
    // (each run a candidate of its own: a candidate is one sheet, its faces never met with one
    // another, and two runs that cross are met as two candidates are)
    let breps: Vec<Brep> = breps.into_iter().zip(walls).zip(split).flat_map(|((b,w),runs)| match (w,runs) {
        (Some(w),Some(runs)) => w.into_iter().map(|(mut wall,_)| {
            // Retain the pinch itself. Only cancel one-to-one regular
            // rims on either side after tracing all the meetings.
            if !runs.adjacent.is_empty() {
                join_rims_where(&mut wall,|s| runs.adjacent.contains(&s));
            }
            wall
        }).collect(),
        _ => vec![b],
    }).collect();
    // each meeting given of a split bearer's whole wall, given of each of its runs, each curve as
    // much of it as lies on the run (a given curve lies on both its surfaces, and a run's is its wall
    // over the run alone): a rail, a path over the roll, over the run's span; any other cut to the
    // stretches of it that lie on the run's wall (#942 T1d-cube: a curve traced on the whole wall
    // passes from one run's stretches to the other's, and given whole to each, wherever a point of
    // it stood within the run, ran 3.8e-3 off the run's wall along the other run's fold)
    let runs_of = |s: &Surface| -> Vec<(Surface,Option<(Arc<Sheet>,[f64;2])>)> {
        let found = surfaces.iter().position(|x| x == s).and_then(|x| split[x].as_ref().map(|sp| (x,sp)));
        match found {
            Some((x,Runs {walls:runs,..})) => {
                let Some(sheet) = surfaces[x].defined_shared::<Sheet>() else { return vec![(s.clone(),None)] };
                runs.iter().map(|r| (r.1.clone(),Some((sheet.clone(),r.0)))).collect()
            }
            None => vec![(s.clone(),None)],
        }
    };
    // (one restriction of a wall to a span, shared by every curve given over it, as a dump read back
    // shares it: a wall read anew from where its own was cached reads its points otherwise to the
    // rounding)
    let restricted = std::cell::RefCell::new(std::collections::BTreeMap::<(usize,u64,u64),Arc<Sheet>>::new());
    let on_run = |c: &Curve,wall: &Surface,run: &Option<(Arc<Sheet>,[f64;2])>| -> Result<Vec<Curve>,Unbuilt> {
        let Some((sheet,[r0,r1])) = run else { return Ok(vec![c.clone()]) };
        // (a roll within the run, to the parameters' rounding of its span)
        let slack = 1e-12*(r1-r0).abs().max(1.);
        let within = |s: f64| s >= r0-slack && s <= r1+slack;
        Ok(match c {
            Curve::Defined(d) if let Some(&Rail {sheet: ref w,u}) = d.of::<Rail>() => {
                let [a,b] = w.span();
                let [lo,hi] = [a.max(*r0),b.min(*r1)];
                if !(hi > lo) { Vec::new() } else if lo == a && hi == b { vec![c.clone()] }
                else {
                    let key = (Arc::as_ptr(w) as usize,lo.to_bits(),hi.to_bits());
                    let cached = restricted.borrow().get(&key).cloned();
                    let r = match cached { Some(r) => r,None => {
                        let r = Arc::new(w.restricted([lo,hi]).map_err(Unbuilt::Failed)?);
                        restricted.borrow_mut().insert(key,r.clone());
                        r
                    } };
                    vec![Rail::curve(r,u)]
                }
            }
            Curve::Defined(d) if let Some(&Rim {sheet: ref w,s}) = d.of::<Rim>() =>
                if Arc::ptr_eq(w,sheet) { within(s).then(|| c.clone()).into_iter().collect() } else { on_wall(c,wall,tol) },
            _ => on_wall(c,wall,tol),
        })
    };
    let mut out = Vec::new();
    for g in given {
        for (a,ra) in runs_of(&g.surfaces[0]) { for (b,rb) in runs_of(&g.surfaces[1]) {
            let mut curves = Vec::new();
            for c in &g.curves {
                for c in on_run(c,&a,&ra)? { curves.extend(on_run(&c,&b,&rb)?) }
            }
            out.push(Given {surfaces:[a.clone(),b],curves,touches:g.touches.clone()})
        } }
    }
    for Runs {walls:runs,between,..} in split.iter().flatten() {
        for (g,h,curves) in between { out.push(Given {surfaces:[runs[*g].1.clone(),runs[*h].1.clone()],curves:curves.clone(),touches:Vec::new()}) }
    }
    // (a meeting found run by run joined to what its two runs are given already: one given meeting
    // of two surfaces is the whole of it)
    for g in per_run {
        match out.iter_mut().find(|o| o.surfaces == g.surfaces) {
            Some(o) => o.curves.extend(g.curves),
            None => out.push(g),
        }
    }
    Ok((breps,out))
}

/// **The stretches of a curve that lie on a wall** (#942 T1d-cube): its points read against the
/// wall, a run of a fan over its stretches, at `LOOKS` places along it — on it where the wall's
/// nearest point stands within what a surface's patch is read to (`1e3 tol`, `boolean`'s), off it
/// on the other run's fold — and each change from one to the other found by halving to the
/// rounding, the curve cut there (a B-spline exactly, a trace at its points); a curve of another
/// kind kept whole where any point of it is on the wall.
fn on_wall(c: &Curve,wall: &Surface,tol: f64) -> Vec<Curve> {
    const LOOKS: usize = 64;
    let Some([t0,t1]) = crate::geom::curve_domain(c) else { return vec![c.clone()] };
    // Near a fold the last inverse can follow the buried layer and
    // cut a gap in a continuous branch. Retry from the station grid
    // before classifying a sample as outside the supporting sheet.
    let on = |t: f64| {
        let p = c.point(t);
        distance(wall.point(wall.inverse(p)),p) <= 1e3*tol ||
            wall.defined::<Sheet>().is_some_and(|sheet| matches!(sheet.run,Run::Line) &&
                distance(wall.point(sheet.refine_line(p,sheet.inverse_cold(p))),p) <= 1e3*tol)
    };
    let pieces = super::shadow::stretches(&on,[t0,t1],LOOKS);
    if pieces == [[t0,t1]] { return vec![c.clone()] }
    if !matches!(c,Curve::BSpline(_) | Curve::Traced(_)) {
        return if pieces.is_empty() { Vec::new() } else { vec![c.clone()] }
    }
    pieces.into_iter().filter(|&[a,b]| b > a).filter_map(|[a,b]| match c {
        Curve::BSpline(sp) => Some(Curve::BSpline(Arc::new(sp.segment([a,b])))),
        Curve::Traced(tr) => {
            // (its points between, and the two ends where it was cut)
            let mut pts = vec![c.point(a)];
            pts.extend(tr.pts.iter().enumerate().filter(|&(i,_)| { let x = tr.parameter_of(i); x > a && x < b }).map(|(_,&p)| p));
            pts.push(c.point(b));
            (pts.len() >= 2).then(|| Curve::Traced(Arc::new(crate::geom::Traced::new(tr.a.clone(),tr.b.clone(),pts,false))))
        }
        _ => None,
    }).collect()
}

/// How many stations a bearer is read at for whether its lines stand on one cylinder.
const CYLINDER_LOOKS: usize = 64;

/// **The cylinder a bearer's every line stands on**, if one does (#880 T1d): its lines all parallel
/// and their feet in the plane square to them on one circle, each within `slack` (a few times what
/// the sheet is fitted to: it stands so near the cylinder that the kernel's tolerance holds both) — a
/// bar's edge parallel to the axis of a screw whose lead grows, carried round at one radius, as its
/// opposite edge is. `None` where the lines stand still or sweep a plane.
fn on_a_cylinder(sheet: &Sheet,slack: f64) -> Option<Surface> {
    let [a,b] = sheet.span();
    let lines: Vec<(V,V)> = (0..=CYLINDER_LOOKS).map(|k| {
        let s = a+(b-a)*k as f64/CYLINDER_LOOKS as f64;
        (sheet.rim(0.,s).0,sheet.rim(1.,s).0)
    }).collect();
    let d = crate::util::space::normalised(sub(lines[0].1,lines[0].0))?;
    if lines.iter().any(|(p,q)| crate::util::space::norm(cross(sub(*q,*p),d)) > 2.*slack) { return None }
    // each line's foot in the plane through the origin square to `d`
    let feet: Vec<V> = lines.iter().map(|(p,_)| sub(*p,scale(d,dot(*p,d)))).collect();
    let (p0,p1,p2) = (feet[0],feet[CYLINDER_LOOKS/2],feet[CYLINDER_LOOKS]);
    let (e1,e2) = (sub(p1,p0),sub(p2,p0));
    let n = cross(e1,e2);
    let nn = dot(n,n);
    let reach = feet.iter().map(|&f| distance(f,p0)).fold(0.,f64::max);
    // (feet within `slack` of a line make no circle: the third stands `|n|/|e₁|` off the first two's
    // line, and `|e₁|` is within the reach, #942 F6)
    if !(nn.sqrt() > slack*reach) { return None }
    // the circle through three feet: its centre
    let c = add(p0,scale(add(scale(cross(n,e1),dot(e2,e2)),scale(cross(e2,n),dot(e1,e1))),0.5/nn));
    let r = distance(p0,c);
    if feet.iter().any(|&f| (distance(f,c)-r).abs() > slack) { return None }
    Some(Surface::Cylinder(Frame::new(c,d,sub(p0,c)),r))
}

/// A change elsewhere in the contact can leave a rim across a smooth
/// wall. A shallow intersection crossing that rim then needs an extra
/// edge/face root which the trim may miss. On retry remove only complete
/// internal rims. Do this after the run split and intersection search,
/// which both need the individual strips.
pub(super) fn join_regular_rims(b: &mut Brep) -> bool {
    join_rims_where(b,|_| true)
}

fn join_rims_where(b: &mut Brep,selected: impl Fn(f64) -> bool) -> bool {
    let faces = b.faces();
    if faces.len() < 2 || faces.iter().any(|f| f.loops.len() != 1) { return false }
    // faces_of orders each strip's lower rim forward and upper rim
    // backward. Only join one-to-one continuations, never branches.
    let rim = |c: &Coedge| match &b[c.edge].curve {
        EdgeCurve::Curve(curve) => curve.defined::<Rim>(),
        _ => None,
    };
    let mut lower = vec![None;b.edges().len()];
    let mut upper = vec![None;b.edges().len()];
    for (i,f) in faces.iter().enumerate() {
        let Some(sheet) = f.surface.defined::<Sheet>() else { continue };
        if !matches!(sheet.run,Run::Line) { continue }
        for (reversed,ends) in [(false,&mut lower),(true,&mut upper)] {
            let mut rims = f.loops[0].iter().enumerate().filter(|(_,c)| c.reversed == reversed && rim(c).is_some());
            if let Some((j,c)) = rims.next() {
                if rims.next().is_none() { ends[c.edge.index()] = Some((i,j)) }
            }
        }
    }
    let mut mates = vec![None;b.edges().len()];
    for (k,(lo,hi)) in lower.into_iter().zip(upper).enumerate() {
        let (Some((i,x)),Some((j,y))) = (lo,hi) else { continue };
        if i == j || faces[i].surface != faces[j].surface || faces[i].reversed != faces[j].reversed { continue }
        let c = &faces[i].loops[0][x];
        let Some(r) = rim(c) else { continue };
        if !selected(r.s) { continue }
        // Across the rim the transverse velocity is affine. Its
        // minimum norm over the segment must be clear of a pinch.
        let [a,z] = b[c.edge].t.map(|u| across(&r.sheet,r.s,u));
        let d = sub(z,a);
        let t = if dot(d,d) == 0. { 0. } else { (-dot(a,d)/dot(d,d)).clamp(0.,1.) };
        if norm(add(a,scale(d,t))) > 1e-7*norm(a).max(norm(z)) {
            mates[k] = Some([(i,x),(j,y)]);
        }
    }
    if mates.iter().all(Option::is_none) { return false }
    // Each connected band is a chain in increasing time. Walk its
    // exterior once, stepping over each cancelled pair by edge ID.
    let mut joined = Vec::new();
    for (i,f) in faces.iter().enumerate() {
        if f.loops[0].iter().any(|c| !c.reversed && mates[c.edge.index()].is_some()) { continue }
        let mut outline = Vec::new();
        let (mut a,mut p) = (i,0);
        loop {
            let c = &faces[a].loops[0][p];
            if let Some(pair) = mates[c.edge.index()] {
                (a,p) = pair[usize::from(!c.reversed)];
            } else {
                outline.push(c.clone());
            }
            p = (p+1)%faces[a].loops[0].len();
            if (a,p) == (i,0) { break }
        }
        joined.push(Face {loops:vec![outline],..f.clone()});
    }
    let mut ed = std::mem::take(b).edit();
    ed.replace_faces(joined);
    ed.compacted();
    *b = ed.finish();
    true
}

/// **A bearer's strips as the faces of one candidate**: each strip a face on the bearer, bounded by
/// its two sides and its rims at either end of its stretch; two strips meeting at an instant share
/// the rim edges between them, cut at every strip's corner there, and a strip born or vanishing at
/// an instant (its rim one point) has none there.
fn faces_of(bearer: &Bearer,strips: &[Strip],exact: f64) -> Result<Brep,Unbuilt> {
    let sheet = &bearer.sheet;
    // (a bearer whose every line stands on one cylinder is that cylinder: two of them alike are one
    // surface the Boolean knows as one, each face's parameters its edges inverted onto it)
    let cylinder = on_a_cylinder(sheet,4.*exact);
    let surface = match &cylinder {
        Some(c) => c.clone(),
        None => {
            let [a,b] = sheet.span();
            let (p,du,ds) = sheet.d1([0.5,0.5*(a+b)]);
            let normal = crate::util::space::normalised(cross(du,ds)).unwrap_or([0.,0.,1.]);
            Surface::Defined(Frame::about(p,normal),crate::geom::DefinedSurface::of_shared(sheet.clone()))
        }
    };
    let mut out = Brep::editor();
    // (two corners at an instant one where their rims' points stand within `exact` of one another,
    // #942 F6)
    let same = |s: f64,u: f64,w: f64| u == w || distance(sheet.rim(u,s).0,sheet.rim(w,s).0) <= exact;
    // the corners at each instant: (s, u) to a vertex
    let mut corners: Vec<(f64,f64,VertexId)> = Vec::new();
    for st in strips { for i in 0..2 { for side in &st.sides {
        let (s,u) = (st.span[i],side.u[i]);
        if corners.iter().any(|c| c.0 == s && same(s,c.1,u)) { continue }
        let v = out.vertex(sheet.rim(u,s).0);
        corners.push((s,u,v));
    } } }
    let corner = |s: f64,u: f64| corners.iter().find(|c| c.0 == s && same(s,c.1,u)).map_or(VertexId(0),|c| c.2);
    // the rim edges at each instant between each two corners there, made as a strip asks
    let mut rims: Vec<(f64,[f64;2],EdgeId)> = Vec::new();
    for st in strips {
        let mut l: Vec<Coedge> = Vec::new();
        // along the rim at the stretch's start, lower side to upper; up the upper side; back along the
        // rim at its end; down the lower side
        for (i,forward) in [(0,true),(1,false)] {
            let s = st.span[i];
            let (lo,hi) = (st.sides[0].u[i],st.sides[1].u[i]);
            let mut stops: Vec<(f64,VertexId)> = corners.iter().filter(|c| c.0 == s && (c.1 >= lo || same(s,c.1,lo)) && (c.1 <= hi || same(s,c.1,hi)))
                .map(|c| (c.1,c.2)).collect();
            stops.sort_by(|x,y| x.0.total_cmp(&y.0));
            stops.dedup_by(|x,y| x.1 == y.1);
            let mut pieces: Vec<Coedge> = Vec::new();
            for w in stops.windows(2) {
                let ((u0,v0),(u1,v1)) = (w[0],w[1]);
                if v0 == v1 { continue }
                let edge = match rims.iter().find(|r| r.0 == s && same(s,r.1[0],u0) && same(s,r.1[1],u1)) {
                    Some(r) => r.2,
                    None => { let e = out.edge(EdgeCurve::Curve(Rim::curve(sheet.clone(),s)),[u0,u1],[v0,v1]); rims.push((s,[u0,u1],e)); e }
                };
                pieces.push(Coedge {edge,reversed:!forward,pcurve:Pcurve::Line {a:[u0,s],b:[u1,s]}});
            }
            if !forward { pieces.reverse() }
            l.extend(pieces);
            let side = &st.sides[if i == 0 { 1 } else { 0 }];
            let ends = [corner(st.span[0],side.u[0]),corner(st.span[1],side.u[1])];
            let e = out.edge(EdgeCurve::Curve(side.curve.clone()),st.span,ends);
            l.push(Coedge {edge:e,reversed:i == 1,pcurve:side.pcurve.clone()});
        }
        let name = match bearer.of { Bears::Edge(e) => format!("edge {e} over [{:.4}, {:.4}]",st.span[0],st.span[1]),
            Bears::Face {face,..} => format!("face {face} over [{:.4}, {:.4}]",st.span[0],st.span[1]) };
        out.face(Face {surface:surface.clone(),reversed:false,loops:vec![l],name:name.into()});
    }
    if let Some(Surface::Cylinder(frame,_)) = &cylinder { on_cylinder(&mut out,sheet,frame) }
    Ok(out.finish())
}

/// **A bearer's faces put on the cylinder its lines stand on** (`on_a_cylinder`): each coedge's
/// parameters its edge inverted onto the cylinder, its angle unwrapped round the loop — at the
/// coedge's start beside the last one's end, its middle beside its start, its end beside its middle
/// (no strip turns half a turn: a stretch is at most a quarter) — and each face turned over where the
/// bearer's own normal there, `Σ_u × Σ_s`, stands against the cylinder's outward one.
fn on_cylinder(b: &mut crate::topo::Editor,sheet: &Sheet,frame: &Frame) {
    let angle = |p: V| { let q = sub(p,frame.o); dot(q,frame.y).atan2(dot(q,frame.x)) };
    let height = |p: V| dot(sub(p,frame.o),frame.z);
    let near = |x: f64,to: f64| to+(x-to+std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)-std::f64::consts::PI;
    let [lo,hi] = sheet.span();
    for f in 0..b.faces().len() {
        let mut last: Option<f64> = None;
        let mut loops = b.faces()[f].loops.clone();
        for l in &mut loops {
            for c in l.iter_mut() {
                let e = &b.edges()[c.edge.index()];
                let [p0,p1] = e.v.map(|v| b.vertices()[v.index()].p);
                let pm = e.point(0.5*(e.t[0]+e.t[1]),b.vertices());
                let (first,second) = if c.reversed { (p1,p0) } else { (p0,p1) };
                let t0 = { let t = angle(first); last.map_or(t,|w| near(t,w)) };
                let tm = near(angle(pm),t0);
                let t1 = near(angle(second),tm);
                last = Some(t1);
                let (ua,ub) = ([t0,height(first)],[t1,height(second)]);
                c.pcurve = if c.reversed { Pcurve::Inverse {a:ub,b:ua} } else { Pcurve::Inverse {a:ua,b:ub} };
            }
        }
        // (the face's middle: its first corner, read where the bearer is)
        let (s,u) = (0.5*(lo+hi),0.5);
        let (p,du,ds) = sheet.d1([u,s]);
        let out = sub(sub(p,frame.o),scale(frame.z,dot(sub(p,frame.o),frame.z)));
        let old = b.faces()[f].clone();
        b.set_face(FaceId::new(f),Face {loops,reversed:dot(cross(du,ds),out) < 0.,..old});
    }
}

/// **`count` walls, each a line whose ends at `s` are `numbers(s)[k]`, over `[a, b]`**, read at one
/// set of stations (`family::solved`).
fn sheets(count: usize,numbers: &dyn Fn(f64) -> Result<Vec<Vec<f64>>,Unbuilt>,ab: [f64;2],exact: f64,breaks: &[f64]) -> Result<Vec<Sheet>,Unbuilt> {
    crate::family::solved(&vec![Run::Line;count],numbers,ab,exact,breaks,FIRST_PIECES)
}

/// The side of a stretch `span` the instant `s` is read from: `+1` at its start (from after it), `−1`
/// at its end, `0` within it.
fn side_of(s: f64,[lo,hi]: [f64;2]) -> f64 { if s == lo { 1. } else if s == hi { -1. } else { 0. } }

/// **The instants over `[a, b]` where a plane face of the tool slides in its own plane** (#1040): the
/// twist's axis along the face's normal, `n × ω = 0`, and the face moving nowhere off its plane,
/// `n · v₀ = 0` — `n · v`, `n · v₀ + x · (n × ω)`, nought all over the face. Any rigid motion may
/// pass such an instant (the straight bevel's tooth, whose toe and heel are square to the pitch line,
/// the instantaneous axis as the tooth passes the middle of its mesh). Either side the face's
/// characteristic line pivots through the instant, its way `n × (n × ω)` turning over there: found
/// where that way, read at `LOOKS` places, turns by more than a right angle between two, halved to the
/// rounding of the roll — a way that still turns over between two neighbouring numbers turns at a
/// root of `n × ω`, an `n × ω` that does not vanish turning by its rounding over its size — and taken
/// where `n · v` there is nought over the face to a trillionth of its terms (where it is not, the
/// face moves off its plane at the instant, its line passing out through its far reach, and nothing
/// of the face touches). Refused by name where the face's `n · v` is nought at two neighbouring
/// readings — the face sliding in its own plane over a stretch of the roll, not at an instant — or
/// where its first rate gives no line (`n × ω′` nought too).
fn slides(read: &Tool,path: &Trajectory,[a,b]: [f64;2]) -> Result<Vec<(f64,Vec<usize>)>,Unbuilt> {
    use crate::util::space::norm;
    let at = |k: usize| if k == LOOKS { b } else { a+(b-a)*k as f64/LOOKS as f64 };
    let body = |s: f64| -> Result<Twist,Unbuilt> { Ok(Twist::body(path.at(s)?)) };
    // (the instants looked at, read once for every face)
    let looks: Vec<Twist> = if read.faces.is_empty() { Vec::new() } else { (0..=LOOKS).map(|k| body(at(k))).collect::<Result<_,_>>()? };
    let mut out: Vec<(f64,Vec<usize>)> = Vec::new();
    for (f,&(n,_,q)) in read.faces.iter().enumerate() {
        // (a face never within the reach is no part of the contact, and its slides none)
        if read.away_faces[f] { continue }
        let way = |w: &Twist| cross(n,w.omega);
        // (`n · v` nought over the face to a trillionth of its terms)
        let rounding = |w: &Twist| 1e-12*(norm(w.v0)+norm(w.omega)*norm(q)+1e-300);
        let still = |w: &Twist| -> bool {
            norm(cross(n,w.omega))*(1.+norm(q)) <= rounding(w) && dot(n,w.velocity(q)).abs() <= rounding(w)
        };
        // (the last reading whose `n × ω` is no rounding's, and where; a reading that is lies at the
        // slide itself)
        let (mut last,mut was) = (looks[0],a);
        let mut stood = still(&last);
        let mut found: Vec<f64> = Vec::new();
        for k in 1..=LOOKS {
            let now = looks[k];
            let here = still(&now);
            if here && stood {
                return Err(Unbuilt::failed(format!("face {f} of the tool slides in its own plane over [{}, {}] of the roll, not at an instant",at(k-1),at(k))))
            }
            // (a reading at the slide itself is the slide, the turn across it found)
            let past = stood;
            stood = here;
            if here { found.push(at(k)); continue }
            if !past && !still(&last) && dot(way(&last),way(&now)) < 0. {
                // halved toward where the way turns over: each half holding the turn, until the two
                // are neighbouring numbers (a slide), a reading at the rounding (the slide), or neither
                // half turns past a right angle (no slide: the way turning fast, not over)
                let (mut x,mut y) = (was,at(k));
                let (mut wx,mut wy) = (way(&last),way(&now));
                let slide = loop {
                    let m = 0.5*(x+y);
                    if m <= x || m >= y { break Some(if norm(wx) <= norm(wy) { x } else { y }) }
                    let bm = body(m)?;
                    if still(&bm) { break Some(m) }
                    let wm = way(&bm);
                    if dot(wx,wm) < 0. { (y,wy) = (m,wm) } else if dot(wm,wy) < 0. { (x,wx) = (m,wm) } else { break None }
                };
                // (with `n · v₀` nought there: else the face moves off its plane at the instant)
                if let Some(s0) = slide {
                    let w0 = body(s0)?;
                    if dot(n,w0.velocity(q)).abs() <= rounding(&w0) { found.push(s0) }
                }
            }
            (last,was) = (now,at(k));
        }
        for s0 in found {
            if characteristic(n,q,&rate(path,s0)?).is_none() {
                return Err(Unbuilt::failed(format!("face {f} of the tool slides in its own plane at {s0} of the roll, its line there read from no rate")))
            }
            if crate::debug() { eprintln!("general: face {f} slides in its own plane at {s0:.17}") }
            match out.iter_mut().find(|x| x.0 == s0) { Some(x) => x.1.push(f),None => out.push((s0,vec![f])) }
        }
    }
    out.sort_by(|x,y| x.0.total_cmp(&y.0));
    Ok(out)
}

/// **Where the tool's plane faces slide in their own planes over `roll` under `path`** (`slides`): each
/// such instant, the face, and the line its chords come to there from after it — its point nearest
/// the face's point and its way — read from the twist's rate (`Tool::first`); refused by name where a
/// face slides over a stretch of the roll, or at an instant with no line to come to.
pub fn sliding(tool: &Brep,path: &Trajectory,roll: [f64;2]) -> Result<Vec<(f64,usize,[V;2])>,Unbuilt> {
    let mut read = Tool::read(tool)?;
    read.slides = slides(&read,path,[roll[0].min(roll[1]),roll[0].max(roll[1])])?;
    let mut out = Vec::new();
    for (k,(s,faces)) in read.slides.iter().enumerate() {
        let m = Moving {w:Twist::body(path.at(*s)?),dw:rate(path,*s)?,side:1.,at:Some(At {slide:k,ddw:rate2(path,*s)?})};
        for &f in faces {
            let (n,_,q) = read.faces[f];
            let (c,d) = characteristic(n,q,&read.first(&m,f)).ok_or_else(|| Unbuilt::failed(format!("face {f}'s line lost at its slide")))?;
            out.push((*s,f,[c,d]));
        }
    }
    Ok(out)
}

/// The characteristic line of the plane through `q` with outward normal `n` under the twist `w` read
/// on the tool, in the tool's coordinates: its point nearest `q` and its way, `n × (n × ω)`. `n · v`
/// is affine over the plane, `n · v₀ + x · (n × ω)`, and the line where it vanishes runs square to
/// `n × ω` within the plane; none where `n × ω` vanishes (the plane turning about its own normal, or
/// not turning).
fn characteristic(n: V,q: V,w: &Twist) -> Option<(V,V)> {
    let g = cross(n,w.omega);
    let gg = dot(g,g);
    // (where `n × ω` all but vanishes the line stands far off, past any face's reach about `q`,
    // where `near` reads it so: only none at all is none, #942 F6)
    if !(gg > 0.) { return None }
    let c = add(q,scale(g,(-dot(n,w.v0)-dot(q,g))/gg));
    Some((c,scale(cross(n,g),1./gg.sqrt())))
}

/// **The rate by the roll of the body twist** (`Twist::body`) at `s`: what a face's fold is read
/// from (`Tool::fold`). A constant twist, or one placed first, carries what it carries at one body
/// twist, its rate nought; one constant twist seen from another — the meshing pairs' motion, the
/// source turning `ξ` and the observer `η` — reads `V = ξ − Ad(S⁻¹) η`, whose rate is the bracket
/// `[V, ξ] = (ω × ω_ξ, ω × v_ξ − ω_ξ × v₀)`; a path of pieces its piece's. Any other motion is read
/// by Richardson's extrapolation of central differences, which a twist read at a thousandth of the
/// roll either way carries to the rounding's square root and past.
pub(super) fn rate(path: &Trajectory,s: f64) -> Result<Twist,Unbuilt> { jet(path,s,1) }

/// **The second rate by the roll of the body twist** at `s` (`rate`'s rate), what a face sliding in
/// its own plane is read from there (`Tool::fold`). Nought for a constant twist, or one placed first;
/// one constant twist seen from another, whose rate is the bracket `[V, ξ]` with `ξ` fixed, the
/// bracket of that rate, `[[V, ξ], ξ]`; a path of pieces its piece's; any other motion Richardson's
/// extrapolation of the twist's second central differences a thousandth of the roll either way.
fn rate2(path: &Trajectory,s: f64) -> Result<Twist,Unbuilt> { jet(path,s,2) }

/// The `order`th rate by the roll of the body twist at `s` (`rate`, `rate2`): for one constant
/// twist seen from another, the bracket with `ξ` of the rate one order down (the twist itself at
/// nought); else Richardson's extrapolation of central differences of that order.
fn jet(path: &Trajectory,s: f64,order: u8) -> Result<Twist,Unbuilt> {
    use crate::trajectory::Trajectory as T;
    match path {
        T::Twist(_) | T::Placed {..} => return Ok(Twist {omega:[0.;3],v0:[0.;3]}),
        T::Relative {source,observer} => if let (T::Twist(x),T::Twist(_)) = (&**source,&**observer) {
            let v = if order == 1 { Twist::body(path.at(s)?) } else { jet(path,s,order-1)? };
            let xi = x.twist();
            return Ok(Twist {omega:cross(v.omega,xi.omega),v0:sub(cross(v.omega,xi.v0),cross(xi.omega,v.v0))})
        },
        T::Pieces(pieces) => if let Some(p) = pieces.pieces().iter().find(|p| p.over[0] <= s && s <= p.over[1]) {
            if !matches!(p.path,T::Pieces(_)) { return jet(&p.path,s,order) }
        },
        _ => {}
    }
    let body = |t: f64| -> Result<[f64;6],Unbuilt> { let w = Twist::body(path.at(t)?); Ok([w.omega[0],w.omega[1],w.omega[2],w.v0[0],w.v0[1],w.v0[2]]) };
    let h = 1e-3*s.abs().max(1.);
    let mid = if order == 1 { [0.;6] } else { body(s)? };
    let central = |h: f64| -> Result<[f64;6],Unbuilt> {
        let (p,m) = (body(s+h)?,body(s-h)?);
        Ok(std::array::from_fn(|k| if order == 1 { (p[k]-m[k])/(2.*h) } else { (p[k]-2.*mid[k]+m[k])/(h*h) }))
    };
    let (d1,d2) = (central(h)?,central(0.5*h)?);
    let r: [f64;6] = std::array::from_fn(|k| (4.*d2[k]-d1[k])/3.);
    Ok(Twist {omega:[r[0],r[1],r[2]],v0:[r[3],r[4],r[5]]})
}
