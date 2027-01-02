//! **The cell complex a set of surfaces divides space into** (#735 A1): faces, each parting two
//! cells, and edges each bounding any number of faces, taken in order round it (the radial edge,
//! Weiler 1986; a selective geometric complex, Rossignac & O'Connor 1989). A touch along a curve —
//! two pieces of material meeting along an edge and nowhere else near — or at a point is a state it
//! holds, not a `Brep::check` failure: four faces round an edge, two cells pinched at a vertex.
//!
//! **Sides and cells.** A face's material normal is its outward one (`topo`'s orientation): its
//! *back* side (`2f`) faces against it, its *front* (`2f + 1`) along it. Round each edge the faces
//! are sorted by the way into each from the edge; the wedge between two neighbours is one cell,
//! bounded by the side of each facing it. A cell is a class of sides joined so, and each class a
//! shell: wound positively (its sides' faces turned to face out of it bound a positive volume) the
//! outer shell of a bounded cell, otherwise the boundary of a void in the smallest cell holding it,
//! or of the unbounded cell, `0`.
//!
//! **Selection.** A solid is the boundary between cells kept and cells not (`Complex::select`): the
//! faces whose two cells are kept differently, each turned to face out of the kept one. Where that
//! boundary touches itself along an edge (kept cells meeting there across unkept ones), each kept
//! wedge's two faces take an edge of their own, so the result is a valid boundary, and it says so
//! (`Touch`); where it touches itself at a point, it says that too.
use crate::util::part;
use super::tolerant::Tol;
use crate::KernelError;
use super::geom::{Curve,Surface,V};
use super::query::{Located,Place};
use super::topo::{reverse_loop,Brep,Edge,EdgeCurve,EdgeId,Face};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,dot,norm,normalised,scale,sub};
use std::collections::BTreeMap;

/// A face's step about an edge, as a part of the body's size.
const STEP_PART: f64 = 1e-3;

const TAU: f64 = std::f64::consts::TAU;

/// **Whether two ways in, the second `g` on from the first at the edge and `h` on a step `step`
/// in, are tangent at the tolerance**: where the step in turns them the other way round, they
/// leave the edge in one order and their curvatures, `Δκ = 2 (g − h) / step` apart across it,
/// bring them back across one another `2 g / Δκ` along, having stood apart in the edge's order by
/// `g² / 2Δκ` at most. Within `ON_CURVE` tolerances, the reach an edge along the one is an edge
/// along the other at (#976), that order is no order the complex can hold, and the two
/// are ordered as faces tangent along the edge are, by a step in (#942: a fitted sheet tangent to
/// a ring along its touch, its normal read 2e-4 off beside a corner of its pieces — twice
/// `TANGENT` — and 3e-6 off along the rest of the touch, was put on one side of the ring along a
/// short edge and on the other beyond it, three cells one; the two stood apart in that order by
/// 2e-9 at most).
fn turned_back(g: f64,h: f64,step: f64,tol: Tol) -> bool {
    g > 0. && h < 0. && g*g*step <= 4.*tol.on_curve()*(g-h)
}

/// Two ways into faces from an edge closer than this (radians) are read again a step into each
/// face, where their surfaces' curvatures part them (faces tangent along the edge). Not the
/// rounding of an exact tangency alone: a fitted surface — a round's net, tangent to the faces it
/// joins as closely as its fit holds — leaves the edge some 1e-5 off the face it is tangent to,
/// and read to first order that error orders the two (#735: a round cut from a block, its strip
/// under the round put on the wrong side of it, one shell for every cell). Faces meeting at an
/// edge at an angle this small part a step in no differently than at the edge.
const TANGENT: f64 = 1e-4;

/// Ways in closer than this (radians) are read again along the edge where they stand farthest
/// apart, not beside a point where faces touch.
const CROWDED: f64 = 1e-3;

/// How far into its faces a run of tied ways in is read, at most, as a share of the least radius
/// of curvature among their exact surfaces.
const NEAR: f64 = 0.01;

/// How far in from an edge its faces are read at most, as a share of the radius it bends in (`room`):
/// a quarter of the way to a ring's middle, an eighth of the way across it.
const ROOM: f64 = 0.25;

/// A surface's least radius of curvature where it is exact — a closed form whose normal is read to
/// rounding: a plane's none (infinite), a cylinder's, a ball's, a torus's tube's, a cone's radius
/// where it is widest across nothing but its own (its least is at its apex: none read here, its
/// rulings straight) — or `None` for a surface read approximately (a fitted net, a blend).
fn exact_radius(s: &Surface) -> Option<f64> {
    match *s {
        Surface::Plane(_) => Some(f64::INFINITY),
        Surface::Cylinder(_,r) | Surface::Sphere(_,r) => Some(r.abs()),
        Surface::Torus(_,_,r) => Some(r.abs()),
        Surface::Cone(..) => Some(f64::INFINITY),
        _ => None,
    }
}

/// How close two ways in may stand and still be one way, to be ordered by a step in: `TANGENT`
/// where both surfaces are read approximately (each normal off by as much as its fit), else twice
/// what an edge's point read off its face within `8 tol` (`sew`'s, `tolerant`'s) turns an exact
/// normal by at the smaller exact radius, `16 tol / ρ`, and no more than `TANGENT` — so two faces
/// leaving an edge a millionth apart, one of them exact, are ordered as they leave it, not by a step
/// in (#942: with an exact surface beside a fitted one tied so, and `TANGENT` itself at 1e-12, the
/// fast suite and every slow tier of the arrangement, the kernel and the sweeps stand).
fn tie_between(a: Option<f64>,b: Option<f64>,tol: Tol) -> f64 {
    match (a,b) {
        (Some(a),Some(b)) => (tol.flat()/a.min(b)).clamp(part::PARALLEL,TANGENT),
        (Some(a),None) | (None,Some(a)) => (tol.flat()/a).clamp(part::PARALLEL,TANGENT),
        _ => TANGENT,
    }
}

/// **How far two exact surfaces' ways in may stand apart and the edge's place alone say so** (#931):
/// an edge `off` a surface of radius `ρ` is as near one lying on it `√(2 ρ off)` along, whose normal
/// is turned `√(2 off / ρ)` from its own. Beside the circle a ball touches a cylinder of its radius in,
/// a third surface crosses both within the tolerance, the two crossings are one edge, on the one and
/// 2e-7 off the other, and the two ways leave it 6e-6 apart in either order. No more than `TANGENT`.
///
/// **Only where a touch beside the edge accounts for `off`**: two surfaces `s` from where they touch
/// stand `s² / 2ρ` apart, their normals `s / ρ`, so `lean`, the sine between their normals at the
/// edge, is `√(2 off / ρ)` too. Two walls running side by side a merging's reach apart, 1e-6 off and
/// 8e-7 apart, touch nowhere near, and their ways order them.
fn off_edge(a: Option<f64>,b: Option<f64>,off: f64,lean: f64) -> f64 {
    let (Some(a),Some(b)) = (a,b) else { return 0. };
    let r = a.min(b);
    if off > r*lean*lean { return 0. }
    (2.*off/r).sqrt().min(TANGENT)
}

/// **The way an exact surface `s` stands at a step `h` round `c`** (#931): where it crosses the circle
/// of radius `h` about `c` in the plane of `b1` and `b2` (across the edge), sought from the way `a`
/// given, an angle from `b1`. Read a step in along the surface's own parameters instead, two
/// surfaces' points have each run some way along the edge, by the square of the step and not alike,
/// and stand apart there by more than the two do. None where Newton does not settle.
fn standing(s: &Surface,c: V,[b1,b2]: [V;2],h: f64,a: f64) -> Option<f64> {
    let (mut a,mut last) = (a,f64::INFINITY);
    for _ in 0..12 {
        let (sn,cs) = a.dsin_cos();
        let out = add(scale(b1,cs),scale(b2,sn));
        let round = sub(scale(b2,cs),scale(b1,sn));
        let p = add(c,scale(out,h));
        let slope = h*dot(s.gradient(p),round);
        let step = s.implicit(p)/slope;
        if !(step.abs() < 0.5) { return None }
        a -= step;
        // (settled where a step is the reading's rounding, which over a short `h` is no smaller again)
        if step.abs() <= part::PARALLEL || last < TANGENT && step.abs() > 0.5*last { return Some(a) }
        last = step.abs();
    }
    None
}

/// Two ways in at a proved crossing nearer than this are not told apart: far over rounding, and far under
/// the sine two surfaces an `ON_CURVE` apart over any face cross at.
const ROUNDING: f64 = 1e-12;

/// **How far in from an edge its faces may be read** (#711): a quarter of the radius the edge bends
/// in, of the circle through its points a quarter, a half and three quarters along — without bound
/// where they stand in a line. Two surfaces meeting in a ring meet again across it: a ball poking
/// two tolerances through a plane leaves it in a circle 1e-4 of its radius across, and read a
/// hundredth of that radius in the two were past the circle's far side, in the other order.
fn room(edge: &Edge,curve: &Curve) -> f64 {
    let [a,m,b] = [0.25,0.5,0.75].map(|at| curve.point(edge.t[0]+(edge.t[1]-edge.t[0])*at));
    let (u,v,w) = (sub(m,a),sub(b,a),sub(b,m));
    let bent = 2.*norm(cross(u,v));
    let sides = norm(u)*norm(v)*norm(w);
    if bent > 0. { ROOM*sides/bent } else { f64::INFINITY }
}

/// Where a face of the complex came from: an operand of the arrangement, its face there, and
/// whether the complex's face faces the way that one did.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub struct Origin { pub operand: usize,pub face: usize,pub alike: bool }

/// One use of an edge by a face's loop, in its place round the edge.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Use {
    /// The face, its loop and the use's place in it.
    pub face: usize,pub lp: usize,pub at: usize,
    /// The way into the face from the edge, as an angle about the edge's tangent at its middle
    /// (not measured, `NaN`, where two uses alone meet at the edge: they need no order).
    pub angle: f64,
    /// The shell bounding the wedge turning on from this use about the edge, and the one behind it.
    pub ahead: usize,pub behind: usize,
}

/// A cell: the sides of faces bounding it (each face and whether its front faces into the cell),
/// shell by shell, its outer shell first (none for the unbounded cell), and its volume (infinite
/// for the unbounded cell).
#[derive(Clone,Debug,Default)]
pub struct Cell { pub shells: Vec<usize>,pub volume: f64 }

/// The cells shells bound (`Complex::cells`): each cell, and each shell's cell.
#[derive(Clone,Debug)]
struct Cells { cells: Vec<Cell>,of_shell: Vec<usize>,volumes: Vec<f64> }

/// The cell complex (the module's account).
#[derive(Clone,Debug)]
pub struct Complex {
    /// Every face of the complex, each once, with the edges and vertices they use: a boundary that
    /// need be no manifold.
    pub b: Brep,
    /// Each face's two shells: behind it, then in front of it.
    pub shell_sides: Vec<[usize;2]>,
    /// The shells: classes of sides joined round edges, each side a face and whether its front
    /// faces into the shell's cell.
    pub shells: Vec<Vec<(usize,bool)>>,
    /// Each edge's uses in order round it (none for a degenerate edge).
    pub radial: Vec<Vec<Use>>,
    /// Where each face came from: every operand's face that lies there (coincident faces merged
    /// into one are each named).
    pub origins: Vec<Vec<Origin>>,
    /// The tolerance it was built to (a length).
    pub tol: Tol,
    /// Each edge laid by a meeting of the arrangement it was built from, rather than an operand's
    /// own (none for a complex built otherwise): what a selection's result may take back out where
    /// it parts nothing (`boolean::selection`).
    pub met: Vec<bool>,
    /// A point inside each face, where the arrangement it was built from read one (`reading::inside`,
    /// what it placed the piece's origins by); none for a complex built otherwise.
    pub inner: Vec<V>,
    /// The cells the shells bound, found the first time they are asked for: a shell's volume and
    /// which shell holds a void are measured, which a Boolean selecting by shells never asks.
    cells: std::sync::OnceLock<Result<Cells,KernelError>>,
    /// Where the context says its Booleans, every join of two sides it made, with its edge
    /// (#1013): read by a refusal that finds a shell kept and dropped at once.
    pub(crate) joins: Vec<(usize,usize,usize)>,
}

/// Where a boundary selected from a complex touches itself.
#[derive(Clone,Debug,PartialEq)]
pub enum Touch {
    /// Along an edge: its ends, and how many faces of the result meet there (four or more).
    Along { ends: [V;2],faces: usize },
    /// At a point: material meeting there and nowhere else near (a pinch).
    At(V),
}

/// A selection's faces before they are assembled (`Complex::select_parts`).
#[derive(Clone,Debug)]
pub(crate) struct Parts {
    /// Each kept face: the complex's face it is, it faced out of the kept shell, and whether an
    /// edge of it was given one of `twins` (it touches the result elsewhere along it).
    pub faces: Vec<(usize,Face,bool)>,
    /// One edge for each kept wedge beyond the first round an edge the result touches itself
    /// along, numbered after the complex's edges.
    pub twins: Vec<super::topo::Edge>,
    /// The complex's edge each of `twins` is a twin of.
    pub twin_of: Vec<usize>,
    /// Where it touches itself along an edge.
    pub touches: Vec<Touch>,
}

/// A boundary selected from a complex (`Complex::select`), and where it touches itself.
#[derive(Clone,Debug)]
pub struct Selected { pub brep: Brep,pub touches: Vec<Touch> }

/// A face turned to face the other way: its loops walked the other way round.
pub(crate) fn turned(f: &Face) -> Face {
    Face {surface:f.surface.clone(),reversed:!f.reversed,loops:f.loops.iter().cloned().map(reverse_loop).collect(),name:f.name.clone()}
}

/// `f` as it is, or turned where `turn`.
pub(crate) fn faced(f: &Face,turn: bool) -> Face { if turn { turned(f) } else { f.clone() } }

/// A face's outward normal at its parameters `uv`, unit; none where the surface has none.
fn outward(f: &Face,uv: super::geom::Uv) -> Option<V> {
    let n = normalised(f.surface.normal_raw(uv))?;
    Some(if f.reversed { scale(n,-1.) } else { n })
}

/// `d` in the surface's parameters at `uv` (`topo::in_parameters`), where that is finite.
fn in_parameters(s: &Surface,uv: super::geom::Uv,d: V) -> Option<super::geom::Uv> {
    Some(super::topo::in_parameters(s,uv,d)).filter(|x| x.iter().all(|v| v.is_finite()))
}

/// `a` wrapped into `(-π, π]`.
fn wrapped(a: f64) -> f64 {
    let mut a = a%TAU;
    if a > std::f64::consts::PI { a -= TAU } else if a <= -std::f64::consts::PI { a += TAU }
    a
}

/// Whether two faces round edge `e` share another edge leaving one of its ends: a curve the two
/// cross along, beside `e`. **Not one that runs on out of `e`** the way `e` arrives: that is the
/// curve `e` lies on, parted at a vertex — a round's contact with its wall, cut where a seam or a
/// corner stands — and the two cross nowhere along it.
///
/// An edge lies within `Tol::on_curve` of its faces, no nearer, and `clear` in is where the order is
/// read before a crossing: over that length its direction is known to a sine of the one over the
/// other, an eighth. A curve that leaves within it is not told from the edge there, and is no crossing
/// to read short of. (Of the edges the kernel's tests meet leaving onward so, a contact's next piece
/// leaves at a sine of 0.007 or less, where the curve is fitted, and any other at 0.39 or more.)
fn crossed_beside(b: &Brep,uses: &[Vec<crate::topo::EdgeUse>],e: usize,[f,g]: [crate::topo::FaceId;2],tol: Tol) -> bool {
    // the way edge `o` leaves its end `k`
    let leaving = |o: usize,k: usize| {
        let edge = &b.edges()[o];
        let EdgeCurve::Curve(c) = &edge.curve else { return None };
        normalised(c.tangent(edge.t[k])).map(|t| if k == 0 { t } else { scale(t,-1.) })
    };
    let runs_on = |a: V,d: V| dot(a,d) < 0. && norm(cross(a,d))*tol.clear() <= tol.on_curve();
    let beside = |o: usize| (0..2).any(|k| (0..2).any(|l| b.edges()[e].v[k] == b.edges()[o].v[l]
        && !matches!((leaving(e,k),leaving(o,l)),(Some(a),Some(d)) if runs_on(a,d))));
    f != g && b[f].loops.iter().flatten().map(|co| co.edge.index())
        .any(|o| o != e && uses[o].iter().any(|u| u.face == g) && beside(o))
}

impl Complex {
    /// **The complex of faces sharing edges and vertices by construction** (`b`): each face's
    /// origins as `origins` says (one per face), the uses round each edge ordered and the sides
    /// joined into cells, to `tol`. Refused where two faces round an edge cannot be ordered (they
    /// coincide there, which the caller should have merged into one face).
    pub(crate) fn new(b: Brep,origins: Vec<Vec<Origin>>,tol: Tol) -> Result<Complex,KernelError> {
        Complex::crossed(b,origins,tol,&Default::default())
    }

    /// `new`, where each of the edges `proved` is all there is of two surfaces' crossing there, proved one
    /// (`near_axis`, #1973): the ways in at it order the faces round it, however near one another. A step in
    /// says less: two crossing at 1e-7 of a radian are both within the tolerance of a curve a millimetre
    /// along them from where they cross, and a step shorter than that may be short of the crossing.
    pub(crate) fn crossed(b: Brep,origins: Vec<Vec<Origin>>,tol: Tol,proved: &std::collections::BTreeSet<usize>) -> Result<Complex,KernelError> {
        assert_eq!(origins.len(),b.faces().len(),"one list of origins a face");
        let (shell_sides,shells,radial,joins) = Complex::ordered(&b,tol,proved)?;
        let met = vec![false;b.edges().len()];
        Ok(Complex {b,shell_sides,shells,radial,origins,tol,met,inner:Vec::new(),cells:std::sync::OnceLock::new(),joins})
    }

    /// `new`'s work: each face's two shells, the shells, each edge's uses in order round it, and
    /// where the context says its Booleans, the joins of sides made (`Complex::joins`).
    #[allow(clippy::type_complexity)]
    fn ordered(b: &Brep,tol: Tol,proved: &std::collections::BTreeSet<usize>) -> Result<(Vec<[usize;2]>,Vec<Vec<(usize,bool)>>,Vec<Vec<Use>>,Vec<(usize,usize,usize)>),KernelError> {
        let nf = b.faces().len();
        // a step into each face, where two faces tangent along an edge have parted by their
        // curvatures' difference times its square: far past the tolerance, well inside the scale
        // (measured only where an edge has more than two uses)
        let mut step = None;
        let uses = b.uses();
        let mut sides_joined = crate::util::union_find::UnionFind::new(2*nf);
        let mut joins = Vec::new();
        let mut radial: Vec<Vec<Use>> = vec![Vec::new();b.edges().len()];
        // each sorted use's side facing the wedge ahead of it
        let mut wedges: Vec<Vec<usize>> = vec![Vec::new();b.edges().len()];
        for e in 0..b.edges().len() {
            let edge = &b.edges()[e];
            let EdgeCurve::Curve(curve) = &edge.curve else { continue };
            if uses[e].is_empty() { continue }
            if uses[e].len() <= 2 {
                // one use (a face hanging free there) joins its own two sides; two join back to
                // back and front to front where they walk the edge opposite ways, back to front
                // where the same way: no geometry tells more
                let (u,w) = (uses[e][0],uses[e][uses[e].len()-1]);
                let r = |x: crate::topo::EdgeUse| b[x.face].loops[x.lp][x.at].reversed;
                let opposite = uses[e].len() == 1 || r(u) != r(w);
                let (uf,wf) = (u.face.index(),w.face.index());
                let pairs = if uses[e].len() == 1 { vec![(2*uf,2*uf+1)] }
                    else if opposite { vec![(2*uf,2*wf),(2*uf+1,2*wf+1)] } else { vec![(2*uf,2*wf+1),(2*uf+1,2*wf)] };
                for (x,y) in pairs { sides_joined.union(x,y); if super::debug() { joins.push((e,x,y)); } }
                // the wedge ahead of the first is behind one of its sides; which, no order says, so
                // the first's back is taken to face it (a selection asks only where kept faces
                // meet more than twice)
                radial[e] = uses[e].iter().map(|&x| Use {face:x.face.index(),lp:x.lp,at:x.at,angle:f64::NAN,ahead:0,behind:0}).collect();
                wedges[e] = if uses[e].len() == 1 { vec![2*uf] } else if opposite { vec![2*uf,2*wf+1] } else { vec![2*uf,2*wf] };
                continue
            }
            let room = room(edge,curve);
            let step = (*step.get_or_insert_with(|| (STEP_PART*b.size().max(tol.length())).max(tol.clear()))).min(room);
            // each use: its way in at the edge (first order) and a step in (second order), its
            // normal, read at the edge's point a fraction `at` along it — the step from the face's
            // own point there, not the edge's: an edge lies within the reach of its faces
            // (`tolerant::ON_CURVE` tolerances: an edge laid on a class of faces one surface lies
            // on the class's surface, #994), not on them, and a step read from a point standing
            // that far off the face turns its way by as much as the step is short (a boss a micron
            // wider than a plate's lobe it is one surface with, its wall read 0.12 rad off its way
            // sixty-four tolerances in, ordered across the blend it touches)
            let read = |at: f64| -> Result<(V,V,Vec<(f64,f64,usize,V,V,[f64;2])>),KernelError> {
                let tm = edge.t[0]+(edge.t[1]-edge.t[0])*at;
                let t = normalised(curve.tangent(tm)).ok_or_else(|| KernelError::failed(format!("edge {e} has no direction")))?;
                let m = curve.point(tm);
                let (b1,b2) = crate::util::space::across(t);
                let mut round: Vec<(f64,f64,usize,V,V,[f64;2])> = Vec::with_capacity(uses[e].len());
                for &x in &uses[e] {
                    let f = &b[x.face];
                    let co = &f.loops[x.lp][x.at];
                    let uv = co.pcurve.at(tm,edge,&f.surface,b.vertices());
                    let n = outward(f,uv).ok_or_else(|| KernelError::failed(format!("edge {e}: a {} with no normal at {m:?}",f.surface.kind())))?;
                    let walk = if co.reversed { scale(t,-1.) } else { t };
                    let d = cross(n,walk);
                    let d = sub(d,scale(t,dot(d,t)));
                    let angle = dot(d,b2).datan2(dot(d,b1));
                    let deep = match in_parameters(&f.surface,uv,d) {
                        Some(x) => {
                            let p = f.surface.point([uv[0]+step*x[0],uv[1]+step*x[1]]);
                            let q = sub(p,f.surface.point(uv));
                            let q = sub(q,scale(t,dot(q,t)));
                            if norm(q) > 0. { dot(q,b2).datan2(dot(q,b1)) } else { angle }
                        }
                        None => angle,
                    };
                    round.push((angle,deep,round.len(),d,n,uv));
                }
                Ok((t,m,round))
            };
            // the order round an edge is the same all along it, so it is read where the ways in
            // stand farthest apart — not beside a point where faces touch, near which they are
            // all but tangent (a plane holding a hyperboloid's ruling, its edge's middle at the throat)
            let least_gap = |r: &[(f64,f64,usize,V,V,[f64;2])]| {
                let mut a: Vec<f64> = r.iter().map(|x| x.0).collect();
                a.sort_by(f64::total_cmp);
                (0..a.len()).map(|i| if i+1 == a.len() { a[0]+TAU-a[i] } else { a[i+1]-a[i] }).fold(f64::INFINITY,f64::min)
            };
            let mut best = read(0.5)?;
            if least_gap(&best.2) < CROWDED {
                for at in [0.25,0.75] {
                    let other = read(at)?;
                    if least_gap(&other.2) > least_gap(&best.2) { best = other; }
                }
            }
            let (t,m,mut round) = best;
            round.sort_by(|x,y| x.0.total_cmp(&y.0).then(x.2.cmp(&y.2)));
            // runs of ways in closer than two uses can be told apart (wrapping round): ordered by the
            // way a step in
            let k = round.len();
            let radii: Vec<Option<f64>> = uses[e].iter().map(|x| exact_radius(&b[x.face].surface)).collect();
            // two ways in, the second the next on from the first round the edge, are one way where
            // they stand within `tie_between`, or where they are tangent at the tolerance
            // (`turned_back`); the gap read on round the edge, so the wrap's is the rest of a turn
            // (and where they cross beside the edge (`crossed_beside`) and one stands off it by so much
            // that they do so clear of it: which is first at the edge, their places say, not their ways)
            // (the gap a step in is the one at the edge and what the step turned it by, the least way
            // round: a wall's two sides, half a turn apart and by a rounding more a step in, have not
            // turned back on one another, #711)
            let tied = |x: &(f64,f64,usize,V,V,[f64;2]),y: &(f64,f64,usize,V,V,[f64;2])| {
                let g = (y.0-x.0).rem_euclid(TAU);
                if proved.contains(&e) { return g <= ROUNDING }
                let off = |x: &(f64,f64,usize,V,V,[f64;2])| norm(sub(b[uses[e][x.2].face].surface.point(x.5),m));
                let (rx,ry) = (radii[x.2],radii[y.2]);
                let off = off(x).max(off(y));
                g <= tie_between(rx,ry,tol).max(off_edge(rx,ry,off,norm(cross(x.4,y.4)))) || turned_back(g,g+wrapped(y.1-x.1-g),step,tol)
                    || rx.is_some() && ry.is_some() && g*tol.clear() <= off && crossed_beside(b,&uses,e,[uses[e][x.2].face,uses[e][y.2].face],tol)
            };
            let Some(s) = (0..k).find(|&i| !tied(&round[i],&round[(i+1)%k])) else {
                return Err(KernelError::failed(format!("edge {e} near {m:?}: every face round it is tangent to every other")))
            };
            // start after a gap wider than `TANGENT`, so no run is cut by the wrap
            round.rotate_left((s+1)%k);
            let mut i = 0;
            while i < k {
                let mut j = i+1;
                while j < k && tied(&round[j-1],&round[j]) { j += 1; }
                if j-i > 1 {
                    let base = round[i].0;
                    let run = &mut round[i..j];
                    // a step in short beside the run's own curvatures (exact surfaces' radii), past
                    // which an order read at the scale of the whole complex may turn on a third
                    // order a near tangency leaves (a ball and a cylinder of its radius leaving an
                    // edge 2e-6 apart, read a 45th of the ball's radius in, came out swapped)
                    let least = run.iter().filter_map(|x| radii[x.2]).fold(f64::INFINITY,f64::min);
                    let clear = tol.clear().min(room);
                    let far = (NEAR*least).min(step).max(clear);
                    // (read nearest first, sixty-four tolerances in, and ten times farther only while
                    // two still agree within what a tolerance's lean turns a way by there: the order
                    // at the edge, not past a feature thinner than the step — read at a thousandth of
                    // the box, the drum screwed a short lead swapped its rim's ramp, thinner than a
                    // hundredth, with the cylinder its side sweeps as the box grew, #942 F6)
                    let (b1,b2) = crate::util::space::across(t);
                    // (each use's way into its face in its parameters, read once: it is the same at
                    // every depth)
                    let ways: Vec<(usize,Option<[f64;2]>)> = run.iter().map(|x| (x.2,in_parameters(&b[uses[e][x.2].face].surface,x.5,x.3))).collect();
                    // the way `f` runs a step `h` in, `dx` its way in its parameters, seen from `c`
                    let way = |f: &Face,x: &(f64,f64,usize,V,V,[f64;2]),dx: [f64;2],c: V,h: f64| {
                        let q = sub(f.surface.point([x.5[0]+h*dx[0],x.5[1]+h*dx[1]]),c);
                        let q = sub(q,scale(t,dot(q,t)));
                        let a = if norm(q) > 0. { dot(q,b2).datan2(dot(q,b1)) } else { x.1 };
                        radii[x.2].and_then(|_| standing(&f.surface,c,[b1,b2],h,a)).unwrap_or(a)
                    };
                    let mut near = clear;
                    loop {
                        for x in run.iter_mut() {
                            let f = &b[uses[e][x.2].face];
                            if let Some(dx) = ways.iter().find(|w| w.0 == x.2).and_then(|w| w.1) {
                                x.1 = way(f,x,dx,f.surface.point(x.5),near);
                            }
                        }
                        run.sort_by(|x,y| wrapped(x.1-base).total_cmp(&wrapped(y.1-base)).then(x.2.cmp(&y.2)));
                        let lean = tol.pad()/near;
                        if run.windows(2).all(|w| wrapped(w[1].1-base)-wrapped(w[0].1-base) > lean) || near >= far { break }
                        near = (10.*near).min(far);
                    }
                    // **two whose ways agree as far in as they are read are ordered by where they stand**
                    // (#931): beside a curve two surfaces touch along they run on side by side, no
                    // way apart and off each other by less than the tolerance — a ball and the
                    // cylinder of its radius about its centre, a hair along the axis from the circle
                    // they touch in. Read from the edge, not each from its own foot by it, a step in
                    // is where each surface is; only of exact surfaces, whose places are known past
                    // the tolerance (`standing`)
                    // (**and two that cross beside the edge, in one leaving its end, by where they stand
                    // before that crossing** (#711): a last pass's half cylinder and the next's, 1.2e-4
                    // rad apart round an edge a micrometre long and 3e-7 off each other there, cross
                    // 2.4e-3 in, along the edge of both that leaves its end; their ways, or places,
                    // farther in are past it)
                    let lean = tol.pad()/near;
                    let crossing = run.windows(2).any(|w| crossed_beside(b,&uses,e,[uses[e][w[0].2].face,uses[e][w[1].2].face],tol));
                    if crossing { near = clear }
                    if run.iter().all(|x| radii[x.2].is_some()) && (crossing || run.windows(2).any(|w| wrapped(w[1].1-base)-wrapped(w[0].1-base) <= lean)) {
                        for x in run.iter_mut() {
                            let f = &b[uses[e][x.2].face];
                            if let Some(dx) = ways.iter().find(|w| w.0 == x.2).and_then(|w| w.1) {
                                x.1 = way(f,x,dx,m,near);
                            }
                        }
                        run.sort_by(|x,y| wrapped(x.1-base).total_cmp(&wrapped(y.1-base)).then(x.2.cmp(&y.2)));
                    }
                    if super::debug() {
                        eprintln!("complex: edge {e} near {m:?} ties {:?}",run.iter().map(|x| (b[uses[e][x.2].face].surface.kind(),uses[e][x.2].face,
                            wrapped(x.0-base),wrapped(x.1-base),radii[x.2])).collect::<Vec<_>>());
                    }
                    for w in run.windows(2) {
                        if (wrapped(w[1].1-base)-wrapped(w[0].1-base)).abs() <= part::ALIGNED {
                            let (f,g) = (uses[e][w[0].2].face,uses[e][w[1].2].face);
                            if f != g {
                                return Err(KernelError::failed(format!("edge {e} near {m:?}: faces {f} and {g} (a {} and a {}) coincide along it",
                                    b[f].surface.kind(),b[g].surface.kind())))
                            }
                        }
                    }
                }
                i = j;
            }
            let mut sides = Vec::with_capacity(k);
            for i in 0..k {
                let (_,_,ui,d,n,_) = round[i];
                let (_,_,uj,dj,nj,_) = round[(i+1)%k];
                // the wedge from i's way in to j's, turning about the edge: i bounds it by the side
                // facing the turn, j by the side facing back against it
                let r = cross(t,d);
                let rj = cross(t,dj);
                let fi = uses[e][ui].face.index();
                let fj = uses[e][uj].face.index();
                let side_i = 2*fi+usize::from(dot(n,r) > 0.);
                let side_j = 2*fj+usize::from(dot(nj,rj) < 0.);
                sides_joined.union(side_i,side_j);
                if super::debug() { joins.push((e,side_i,side_j)); }
                sides.push(side_i);
            }
            radial[e] = round.iter().map(|&(angle,_,u,_,_,_)| {
                let x = uses[e][u];
                Use {face:x.face.index(),lp:x.lp,at:x.at,angle,ahead:0,behind:0}
            }).collect();
            wedges[e] = sides;
        }
        // the classes of sides, in order of their least side: the shells
        let mut shell_of_root: BTreeMap<usize,usize> = BTreeMap::new();
        let mut shells: Vec<Vec<(usize,bool)>> = Vec::new();
        let mut shell_of_side = vec![0usize;2*nf];
        for side in 0..2*nf {
            let r = sides_joined.find(side);
            let c = *shell_of_root.entry(r).or_insert_with(|| { shells.push(Vec::new()); shells.len()-1 });
            shells[c].push((side/2,side%2 == 1));
            shell_of_side[side] = c;
        }
        for e in 0..b.edges().len() {
            for (u,&ahead) in radial[e].iter_mut().zip(&wedges[e]) { u.ahead = shell_of_side[ahead]; }
            let k = radial[e].len();
            for i in 0..k { let a = radial[e][(i+k-1)%k].ahead; radial[e][i].behind = a; }
        }
        let shell_sides = (0..nf).map(|f| [shell_of_side[2*f],shell_of_side[2*f+1]]).collect();
        Ok((shell_sides,shells,radial,joins))
    }

    /// Shell `k` as a solid's boundary: its sides' faces turned to face out of its cell.
    pub(crate) fn shell(&self,k: usize) -> Brep { self.boundary_of(&self.shells[k]) }

    /// The boundary of `sides`, each face turned where its front faces in.
    fn boundary_of(&self,sides: &[(usize,bool)]) -> Brep {
        let faces = sides.iter().map(|&(f,front)| faced(&self.b.faces()[f],front)).collect();
        let mut ed = self.b.clone().edit();
        ed.replace_faces(faces);
        ed.compacted();
        ed.finish()
    }

    /// Bounded cell `c`'s sides, every shell's.
    pub(crate) fn cell_sides(&self,cells: &[Cell],c: usize) -> Vec<(usize,bool)> {
        cells[c].shells.iter().flat_map(|&k| self.shells[k].iter().copied()).collect()
    }

    /// Whether the cell `sides` bound lies in operand `k`, read off a face of `k`'s bounding it —
    /// behind the face where it faces the way the operand's did; `None` where none bounds it.
    pub(crate) fn in_operand(&self,sides: &[(usize,bool)],k: usize) -> Option<bool> {
        sides.iter().find_map(|&(f,front)| self.origins[f].iter().find(|o| o.operand == k).map(|o| o.alike != front))
    }

    /// **The cells the shells bound**, found once: each shell wound positively (its faces turned
    /// out of it bound a positive volume) the outer shell of a bounded cell; each other the boundary
    /// of a void in the smallest such holding a point of it, or of the unbounded cell, `0`.
    fn cells_found(&self) -> Result<&Cells,KernelError> {
        self.cells.get_or_init(|| {
            let size = self.b.size().max(self.tol.length());
            let shells: Vec<Brep> = (0..self.shells.len()).map(|k| self.shell(k)).collect();
            // each shell's volume its faces' fluxes summed (#847), each face's read once on every
            // core (`props::fluxes`) and turned with it where its front faces into the shell: a
            // face bounds the shells on both its sides, which reading every shell whole integrates
            // twice
            let flux = super::props::fluxes(&self.b);
            let volumes: Vec<f64> = self.shells.iter().map(|sides| sides.iter().map(|&(f,front)| if front { -flux[f] } else { flux[f] })
                .sum::<f64>()/3.).collect();
            // a shell bounds a cell where it holds a volume: past a part of the whole's cube, or —
            // a small cell, the gap a sliver of a face closes — past what its own faces would hold
            // laid the tolerance apart, its area times the tolerance (its faces' areas read only
            // for such a shell)
            let floor = part::ROUNDED*size*size*size;
            let holds = |c: usize| volumes[c] > floor || volumes[c] > 0. && {
                let area: f64 = self.shells[c].iter().map(|&(f,_)| super::props::area(&self.b,&self.b.faces()[f])).sum();
                volumes[c] > area*self.tol.length()
            };
            let is_outer: Vec<bool> = (0..shells.len()).map(holds).collect();
            let outer: Vec<usize> = (0..shells.len()).filter(|&c| is_outer[c]).collect();
            // smallest first, so a void finds its tightest host first
            let mut order = outer.clone();
            order.sort_by(|&x,&y| volumes[x].total_cmp(&volumes[y]).then(x.cmp(&y)));
            let mut cells: Vec<Cell> = vec![Cell {shells:Vec::new(),volume:f64::INFINITY}];
            let mut of_shell = vec![0usize;shells.len()];
            for &c in &outer {
                cells.push(Cell {shells:vec![c],volume:volumes[c]});
                of_shell[c] = cells.len()-1;
            }
            let located: BTreeMap<usize,Located> = order.iter().map(|&c| (c,Located::within(&shells[c],self.tol))).collect();
            for c in 0..shells.len() {
                if is_outer[c] { continue }
                // a void's points read at its edges' middles, one off every outer shell's boundary
                // (a void touching its host at a point)
                let probes: Vec<V> = shells[c].edges().iter().filter_map(|e| match &e.curve {
                    EdgeCurve::Curve(cv) => Some(cv.point(0.5*(e.t[0]+e.t[1]))),
                    EdgeCurve::Degenerate => None,
                }).collect();
                let mut host = 0;
                'hosts: for &o in &order {
                    // (no void is larger than the shell it is in: the outside of the whole has
                    // points on every cell, and one at an edge its file left off its faces by more
                    // than the tolerance reads a hair inside the cell it bounds)
                    if volumes[o] <= -volumes[c] { continue }
                    for &p in &probes {
                        match located[&o].solid_place(p) {
                            Place::In => { host = of_shell[o]; break 'hosts }
                            Place::Out => continue 'hosts,
                            Place::On => continue,
                        }
                    }
                }
                of_shell[c] = host;
                cells[host].shells.push(c);
                if host != 0 { cells[host].volume += volumes[c]; }
            }
            Ok(Cells {cells,of_shell,volumes})
        }).as_ref().map_err(|e| e.clone())
    }

    /// The cells (`0` the unbounded one), each its shells and volume.
    pub fn cells(&self) -> Result<&[Cell],KernelError> { Ok(&self.cells_found()?.cells) }

    /// The cell shell `k` bounds.
    pub fn cell_of_shell(&self,k: usize) -> Result<usize,KernelError> { Ok(self.cells_found()?.of_shell[k]) }

    /// Face `f`'s two cells: behind it, then in front of it.
    pub(crate) fn sides(&self,f: usize) -> Result<[usize;2],KernelError> {
        let c = self.cells_found()?;
        Ok(self.shell_sides[f].map(|k| c.of_shell[k]))
    }

    /// **The complex one boundary parts space into** (a solid's, a manifold or not): its faces as
    /// they are, each its own origin (operand 0).
    pub fn of(b: &Brep,tol: f64) -> Result<Complex,KernelError> {
        let tol = Tol::new(tol);
        let origins = (0..b.faces().len()).map(|face| vec![Origin {operand:0,face,alike:true}]).collect();
        Complex::new(b.clone(),origins,tol)
    }

    /// The bounded cells' indices.
    pub fn bounded(&self) -> Result<std::ops::Range<usize>,KernelError> { Ok(1..self.cells()?.len()) }

    /// **Everything the complex promises, checked**: every loop closed; every non-degenerate edge
    /// used by some face; each wedge round an edge one shell, bounded by the sides facing it; every
    /// shell's boundary closed — each edge it uses used as often along as against by its sides;
    /// every bounded cell's volume positive; and the bounded cells filling, together, what the
    /// unbounded cell's shells enclose (to `tol`, a length, over their area).
    pub fn check(&self,tol: f64) -> Result<(),KernelError> {
        let tol = Tol::new(tol);
        let b = &self.b;
        for (fi,f) in b.faces().iter().enumerate() {
            if f.loops.is_empty() { return Err(KernelError::failed(format!("face {fi} has no loop"))) }
            for (li,l) in f.loops.iter().enumerate() {
                for (k,c) in l.iter().enumerate() {
                    if b.ends(c)[1] != b.ends(&l[(k+1)%l.len()])[0] { return Err(KernelError::failed(format!("face {fi}: loop {li} breaks after use {k}"))) }
                }
            }
        }
        let mut used = vec![false;b.edges().len()];
        for c in b.faces().iter().flat_map(|f| f.loops.iter().flatten()) { used[c.edge.index()] = true; }
        if let Some(e) = (0..b.edges().len()).find(|&e| !used[e]) { return Err(KernelError::failed(format!("edge {e} bounds no face"))) }
        for (e,round) in self.radial.iter().enumerate() {
            for (i,u) in round.iter().enumerate() {
                let next = &round[(i+1)%round.len()];
                if u.ahead != next.behind { return Err(KernelError::failed(format!("edge {e}: the wedge after use {i} is two shells"))) }
            }
        }
        for (k,shell) in self.shells.iter().enumerate() {
            let mut count: BTreeMap<EdgeId,(usize,usize)> = BTreeMap::new();
            for &(f,front) in shell {
                for c in self.b.faces()[f].loops.iter().flatten() {
                    if matches!(b.edges()[c.edge.index()].curve,EdgeCurve::Degenerate) { continue }
                    let n = count.entry(c.edge).or_default();
                    if c.reversed == front { n.0 += 1 } else { n.1 += 1 }
                }
            }
            if let Some((e,n)) = count.iter().find(|(_,n)| n.0 != n.1) {
                return Err(KernelError::failed(format!("shell {k}: its boundary is open at edge {e}, used {} times along and {} against",n.0,n.1)))
            }
        }
        let found = self.cells_found()?;
        for (ci,cell) in found.cells.iter().enumerate().skip(1) {
            if !(cell.volume > 0.) { return Err(KernelError::failed(format!("cell {ci} has volume {:e}",cell.volume))) }
        }
        let filled: f64 = found.cells[1..].iter().map(|c| c.volume).sum();
        let enclosed: f64 = -found.cells[0].shells.iter().map(|&k| found.volumes[k]).sum::<f64>();
        let area: f64 = b.faces().iter().map(|f| super::props::area(b,f)).sum();
        if (filled-enclosed).abs() > part::PART*enclosed.abs()+tol.length()*area {
            return Err(KernelError::failed(format!("the bounded cells fill {filled:e}, their outer boundary encloses {enclosed:e}")))
        }
        Ok(())
    }

    /// The cell a point lies in: the smallest bounded cell whose outer shell holds it and none of
    /// whose voids does, else the unbounded one (`None` where it lies on the complex's faces; the
    /// cells' refusal where they could not be found, #1080).
    pub fn cell_at(&self,p: V) -> Result<Option<usize>,KernelError> {
        let cells = self.cells()?;
        let place = |k: usize,turn: bool| {
            let sides: Vec<(usize,bool)> = self.shells[k].iter().map(|&(f,front)| (f,front != turn)).collect();
            Located::owned_within(self.boundary_of(&sides),self.tol).solid_place(p)
        };
        let mut best: Option<(f64,usize)> = None;
        for (c,cell) in cells.iter().enumerate().skip(1) {
            match place(cell.shells[0],false) {
                Place::On => return Ok(None),
                Place::Out => continue,
                Place::In => {}
            }
            let mut inside = true;
            // a void's sides face into the cell; turned, they bound the void
            for &void in &cell.shells[1..] {
                match place(void,true) { Place::On => return Ok(None),Place::In => { inside = false; break }
                    Place::Out => {} }
            }
            if inside && best.is_none_or(|(v,_)| cell.volume < v) { best = Some((cell.volume,c)); }
        }
        Ok(Some(best.map_or(0,|(_,c)| c)))
    }

    /// **The boundary between the cells `keep` keeps and the rest** (the module's account), the
    /// cells found first (`cells`).
    pub fn select(&self,keep: &dyn Fn(usize) -> bool) -> Result<Selected,KernelError> {
        let found = self.cells_found()?;
        Ok(self.select_shells(&|k| keep(found.of_shell[k])))
    }

    /// `select`'s faces before they are assembled (`select_parts`), the cells `keep` keeps.
    pub(crate) fn select_cells(&self,keep: &dyn Fn(usize) -> bool) -> Result<Parts,KernelError> {
        let found = self.cells_found()?;
        Ok(self.select_parts(&|k| keep(found.of_shell[k])))
    }

    /// **The boundary between the shells `keep` keeps and the rest**: each face whose two shells
    /// are kept differently, faced out of the kept one, in the faces' order; at an edge where it
    /// touches itself, each kept wedge's two faces given an edge of their own (the first keeping
    /// it), and every such edge and every pinch said. A shell's cell is kept or not as its shells
    /// all are, so this is a selection of cells wherever the caller reads a shell's cell from its
    /// sides — as a Boolean does — without finding the cells.
    pub(crate) fn select_shells(&self,keep: &dyn Fn(usize) -> bool) -> Selected {
        let parts = self.select_parts(keep);
        let mut ed = self.b.clone().edit();
        for e in &parts.twins { ed.copy_edge(e,e.v); }
        ed.replace_faces(parts.faces.into_iter().map(|(_,f,_)| f).collect());
        ed.compacted();
        let b = ed.finish();
        let mut touches = parts.touches;
        for p in b.pinches() {
            let along = touches.iter().any(|t| matches!(t,Touch::Along {ends,..}
                if ends.iter().any(|&q| crate::util::space::distance(p,q) <= self.tol.length())));
            if !along { touches.push(Touch::At(p)); }
        }
        Selected {brep:b,touches}
    }

    /// `select_shells`'s faces before they are assembled: each kept face with the complex's face
    /// it is, the edges each touch gives its kept wedges, and the touches along edges (pinches at
    /// points are `select_shells`'s, read on the assembled boundary).
    pub(crate) fn select_parts(&self,keep: &dyn Fn(usize) -> bool) -> Parts {
        let kept: Vec<bool> = (0..self.shells.len()).map(keep).collect();
        let (mut twins,mut twin_of): (Vec<super::topo::Edge>,Vec<usize>) = (Vec::new(),Vec::new());
        let mut at = vec![usize::MAX;self.b.faces().len()];
        let mut faces = Vec::new();
        for (f,face) in self.b.faces().iter().enumerate() {
            let [behind,front] = self.shell_sides[f];
            if kept[behind] == kept[front] { continue }
            at[f] = faces.len();
            faces.push((f,faced(face,!kept[behind]),false));
        }
        let mut touches = Vec::new();
        for (e,round) in self.radial.iter().enumerate() {
            let mine: Vec<&Use> = round.iter().filter(|u| at[u.face] != usize::MAX).collect();
            if mine.len() <= 2 { continue }
            let k = mine.len();
            let pairs: Vec<(&Use,&Use)> = (0..k).filter(|&i| kept[mine[i].ahead]).map(|i| (mine[i],mine[(i+1)%k])).collect();
            let ends = self.b.edges()[e].v.map(|v| self.b.vertices()[v.index()].p);
            touches.push(Touch::Along {ends,faces:k});
            for &(x,y) in pairs.iter().skip(1) {
                twins.push(self.b.edges()[e].clone());
                twin_of.push(e);
                let new = EdgeId::new(self.b.edges().len()+twins.len()-1);
                for u in [x,y] {
                    // the use's place in the kept face: its loop is the same, turned or not
                    faces[at[u.face]].2 = true;
                    let face = &mut faces[at[u.face]].1;
                    let l = &mut face.loops[u.lp];
                    let n = l.len();
                    let place = if face.reversed == self.b.faces()[u.face].reversed { u.at } else { n-1-u.at };
                    l[place].edge = new;
                }
            }
        }
        Parts {faces,twins,twin_of,touches}
    }


    /// A point deep inside bounded cell `c`: the deepest of its points `inside_points` reads.
    pub fn inside(&self,c: usize) -> Result<Option<V>,KernelError> { Ok(self.inside_points(c,1)?.first().copied()) }

    /// Try the face interiors already located by the arrangement.
    /// Step into the cell along each oriented normal. An offset can
    /// cross a narrow region or a different sheet, so only the cell's
    /// own point location can accept it. Keep distinct witnesses from
    /// different faces or leave this cell to the usual interior search.
    pub(crate) fn face_witnesses(&self,c: usize,capacity: usize) -> Option<Vec<V>> {
        let sides = self.cell_sides(self.cells().ok()?,c);
        if sides.len() < capacity || self.inner.is_empty() { return None }
        let solid = self.boundary_of(&sides);
        let located = Located::within(&solid,self.tol);
        let mut out = Vec::new();
        let size = solid.size();
        // Spread the trials around the boundary instead of taking a
        // sequence of adjacent strips along one long helical face.
        let count = sides.len().min(3*capacity);
        for k in 0..count {
            let (i,front) = sides[k*sides.len()/count];
            let p = *self.inner.get(i)?;
            let Some(n) = self.b.faces()[i].outward(p) else { continue };
            let inward = if front { n } else { scale(n,-1.) };
            for fraction in [1./32.,1./512.,1./8192.] {
                let d = size*fraction;
                if d <= self.tol.flat() { break }
                let q = crate::util::space::add(p,scale(inward,d));
                if out.iter().all(|&x| norm(sub(x,q)) > self.tol.flat()) && located.solid_place(q) == Place::In {
                    out.push(q);
                    if out.len() == capacity { return Some(out) }
                    break
                }
            }
        }
        None
    }

    /// **Points inside bounded cell `c`**, the deepest first: its solid's interior points
    /// (`query::interior`, read off its mesh); and where its boundary cannot be meshed — a cell
    /// thinner than the mesh's bar, a cusp between two surfaces tangent at its end — points of its
    /// faces stepped into it by a quarter of its size, then a quarter of that and so on, each kept
    /// where the cell's own boundary reads it inside.
    pub fn inside_points(&self,c: usize,capacity: usize) -> Result<Vec<V>,KernelError> {
        let cells = self.cells()?;
        let solid = self.boundary_of(&self.cell_sides(cells,c));
        let located = Located::within(&solid,self.tol);
        // the mesh's points, each certified by the cell's own exact point location (#777 M4): a
        // cusp-thin cell along a touch, whose mesh may fold across it, is read by its definition
        let clock = crate::util::clock::Instant::now();
        let interior = super::query::interior(&solid,capacity);
        if super::timing() {
            eprintln!("inside_points: cell {c} of {} faces: interior {:?} in {:?}",solid.faces().len(),interior.as_ref().map(|f| f.len()),clock.elapsed());
        }
        if let Ok(found) = interior {
            let found: Vec<V> = found.into_iter().map(|(p,_)| p).filter(|&p| located.solid_place(p) == Place::In).collect();
            if super::timing() { eprintln!("inside_points: cell {c}: {} placed in, by {:?}",found.len(),clock.elapsed()) }
            if !found.is_empty() { return Ok(found) }
        }
        let size = solid.size();
        let mut out = Vec::new();
        // enough found: as many as asked for over again, the deepest kept (each placement is a
        // certified read of every face, and a cell of many faces would read thousands)
        let enough = 4*capacity.max(1);
        'faces: for (fi,f) in solid.faces().iter().enumerate() {
            if out.len() >= enough { break 'faces }
            // a point of the face: the middle of a use of it nudged in, else a grid of its parameters
            let [[u0,u1],[v0,v1]] = super::boolean::face_parameters(&solid,fi);
            const N: usize = 9;
            for i in 1..N { for j in 1..N {
                if out.len() >= enough { break 'faces }
                let uv = [u0+(u1-u0)*i as f64/N as f64,v0+(v1-v0)*j as f64/N as f64];
                let p = f.surface.point(uv);
                if located.face_place(fi,p) != Place::In { continue }
                let Some(n) = outward(f,uv) else { continue };
                let mut d = size/4.;
                while d > self.tol.flat() {
                    let q = crate::util::space::sub(p,scale(n,d));
                    if located.solid_place(q) == Place::In { out.push((d,q)); break }
                    d /= 4.;
                }
            } }
        }
        out.sort_by(|a,b| b.0.total_cmp(&a.0));
        Ok(out.into_iter().take(capacity.max(1)*8).map(|(_,q)| q).collect())
    }
}
