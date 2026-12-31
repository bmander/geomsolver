//! The questions a Boolean asks of geometry and of a boundary: where a curve meets a surface,
//! whether a point of a face's surface is inside the face, and whether a point of space is inside
//! a solid.
pub mod ruled;
mod nearest;
pub use nearest::Distances;
use crate::util::part;
use super::tolerant::Tol;
use crate::{KernelError,Kind,Witness};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{curve_domain,Curve,Surface,Uv,V};
use super::nurbs::{blossom,net_index};
use super::topo::{nearest_on,nearest_within,unwrap,Brep,EdgeCurve,EdgeId,Face,FaceId,Margin,ShellId,VertexId};
use super::plane2::{chord,Chord,Touch};
use crate::util::isolate::GaveUp;
use crate::util::interval::{Iv,Num};
use crate::enclose::{Enclosed,I3,LineWindow,Patch};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};

/// A step at or past this is no step: the march has met a stationary point.
const UNBOUNDED: f64 = 1e300;

/// A rise against the axis, as a part of the speed, past `part::ROUNDED` and under this, is too
/// shallow for the closed form to read: the general reading reads it.
const NO_FORM: f64 = 1e-7;

/// A point of a turned sheet stands where its normal turns about the radial: the sine within which
/// the two are read as square.
const RADIAL: f64 = 1e-6;

/// The least slack of a march along a curve (absolute, in its parameter).
const SLACK_LEAST: f64 = 1e-6;

/// How many times finer than it is first drawn a face's outline is drawn at most, in halvings
/// (`Located::finer`): the first bar over a trillion, past any clearance a double reads.
const RUNGS: usize = 40;

/// A coarse step, as a part of the size.
const COARSE: f64 = 1e-4;

/// A mesh read for where a ray first meets a body, to a sag of this part of its size.
const MESHED: f64 = 1e-3;

/// A winding number within this of a whole number is that number; past it, the point is on the
/// boundary.
const WINDING: f64 = 1e-6;

/// An edge's tangent read across this part of its stretch about its middle.
const STRETCH_DIFFERENCE: f64 = 1e-4;

/// A run of a line's rise read as nought (absolute, mm).
const RUN_NOUGHT: f64 = 1e-15;

/// Where a point stands against a face or a solid.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Place { In,Out,On }

/// **Where on a solid's boundary a point's distance is read** (`Located::nearest_feature`): a face
/// and the parameters of its point, or an edge and the place along it.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Feature { Face { face: usize,uv: Uv },Edge { edge: usize,t: f64 } }

/// **A point's distance from a solid, signed (negative inside), with the feature it is read at and
/// the point of that feature** (`Located::nearest_feature`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Nearest { pub signed: f64,pub feature: Feature,pub at: V }

/// **How far a point last stood from a solid's faces and edges** (`Located::nearest_warm`), each with
/// the point it was read for: a distance changes by no more than the point moves, so one far enough
/// is not read again (lean/FootGap.lean). The distance alone is kept and not the foot: read on from
/// it, a point's foot was the one it had, and not its nearest where it comes nearer another part.
#[derive(Clone,Debug,Default)]
pub(crate) struct Feet { faces: Vec<Option<Foot>>,edges: Vec<Option<Foot>> }

#[derive(Clone,Copy,Debug)]
struct Foot { from: V,d: f64 }
impl Foot {
    /// How far from `p` at least what was read stands.
    fn gap(&self,p: V) -> f64 { self.d-distance(self.from,p) }
}

/// How far past a period a face's loops must reach in its parameters, as a part of the period, to
/// run more than once round (`Located::wound`): a whole face's box is the period to rounding, and
/// read twice at its seam otherwise.
const TURN: f64 = 1e-9;

/// How far an edge's pseudo-normal must lean from square to the point's offset before it says
/// which side the point stands (`Located::edge_side`), as the cosine between them: a thousandth,
/// below which a vertex or a tangent edge's faces leave it to `solid_place`.
const SQUARE: f64 = 1e-3;

/// Where a curve meets a surface over a stretch of its parameter.
#[derive(Clone,Debug,PartialEq)]
pub enum Meets {
    /// The parameters where it crosses (`false`) or touches (`true`) the surface.
    At(Vec<(f64,bool)>),
    /// The whole stretch lies on the surface.
    Along,
    /// No reading was proved (#814): the search gave up, and says where — never a guess in its
    /// place. A ray abandons its direction; a Boolean is refused.
    Refused(Refusal),
}

/// **Why a reading of a curve against a surface was refused, with its witness** (#814 P3): the
/// curve's and the surface's kinds, the stretch read, the box the search could not settle (each
/// unknown's stretch: the curve's parameter first) where it names one, and why.
#[derive(Clone,Debug,PartialEq)]
pub struct Refusal { pub curve: &'static str,pub surface: &'static str,pub stretch: [f64;2],pub at: Vec<[f64;2]>,pub why: &'static str }

impl std::fmt::Display for Refusal {
    fn fmt(&self,f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f,"where a {} over [{}, {}] meets a {} was not proved: its search {}",self.curve,self.stretch[0],self.stretch[1],self.surface,self.why)?;
        if !self.at.is_empty() {
            let b: Vec<String> = self.at.iter().map(|s| format!("[{}, {}]",s[0],s[1])).collect();
            write!(f," (the box {})",b.join(" × "))?;
        }
        Ok(())
    }
}

/// A reading refused, as the kernel's error: unproved (`Kind::Unproved`), its witness the box the
/// search could not settle, or the stretch read where it names none.
impl From<Refusal> for KernelError {
    fn from(r: Refusal) -> KernelError {
        let said = r.to_string();
        let at = if r.at.is_empty() { vec![r.stretch] } else { r.at };
        KernelError::new(Kind::Unproved,said).at(Witness::Box(at)).during("query")
    }
}

impl Refusal {
    /// The refusal of `curve` over `stretch` against `surface` for the search's `gave` up.
    fn of(curve: &Curve,stretch: [f64;2],surface: &Surface,gave: GaveUp) -> Refusal {
        let (why,at) = match gave {
            GaveUp::Most => ("read more boxes than any search may",Vec::new()),
            GaveUp::Stopped => ("was stopped by its build's budget",Vec::new()),
            GaveUp::Unsettled {at} => ("could not settle a box",at),
        };
        Refusal {curve:curve.kind(),surface:surface.kind(),stretch,at,why}
    }
    /// A reading with nothing to search over.
    fn unbounded(curve: &Curve,stretch: [f64;2],surface: &Surface) -> Refusal {
        Refusal {curve:curve.kind(),surface:surface.kind(),stretch,at:Vec::new(),why:"had no bounded stretch of either to search"}
    }
}

/// Where two curves cross, within `tol` of one another, in closed form for lines and circles: each
/// crossing's parameter on `a` (over `ta`) and its point, where it lies within `b`'s stretch `tb`
/// too. Two curves running along one another cross nowhere (their shared ends are vertices
/// already), and any other kind of curve gives `None`: the caller has no closed form to read. A
/// Boolean asks it of an edge lying in the other solid's surface, against that face's own edges,
/// at the reach two curves on one surface cross within (`crossings_in`, `on_known`): `tol` is
/// that reach in every test here — how far each crossing stands off either curve, and either
/// stretch, how far apart two circles' or a line's and a circle's planes may stand and still be
/// one plane, how near a line or a circle may pass another and touch it, how near two centres
/// are one, and the reach an ellipse's or a turned cut's roots on a circle's cylinder are settled
/// at — each a test of two curves coming within it of one another, none a test of rounding.
pub fn curve_curve(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: f64) -> Option<Vec<(f64,V)>> {
    let tol = Tol::new(tol);
    use crate::util::space::{cross,dot,sub};
    let within = |c: &Curve,t: f64,span: [f64;2]| within_stretch(c,t,span,tol.length());
    // points of a line through `p` along the unit `d` at distance `r` from `o`, in the plane
    // through `o` square to `z` the line lies in
    let line_circle = |p: V,d: V,o: V,z: V,r: f64| -> Vec<V> {
        // (in the plane where it stands within the tolerance of it all across the circle, however it
        // leans: by a rounding, it pierces the plane anywhere along it)
        let along = dot(d,z);
        let foot = add(p,scale(d,dot(sub(o,p),d)));
        let across = dot(sub(foot,o),z).abs()+along.abs()*r;
        if along.abs() > part::PARALLEL && across > tol.length() {
            let q = add(p,scale(d,dot(sub(o,p),z)/along));
            return if (distance(q,o)-r).abs() <= tol.length() { vec![q] } else { Vec::new() };
        }
        if across > tol.length() { return Vec::new(); }
        match chord(distance(foot,o),r,Touch::Gap(tol.length())) {
            Chord::Miss => Vec::new(),
            Chord::Touch => vec![foot],
            Chord::Cross(half) => vec![add(foot,scale(d,-half)),add(foot,scale(d,half))],
        }
    };
    let on = |c: &Curve,q: V| match *c {
        Curve::Line {p,d} => norm(cross(sub(q,p),d)) <= tol.length(),
        Curve::Circle(f,r) => dot(sub(q,f.o),f.z).abs() <= tol.length() && (distance(q,f.o)-r).abs() <= tol.length(),
        Curve::Ellipse(..) => c.passes(q,tol.length()),
        Curve::Defined(ref d) if d.of::<crate::turned::Turned>().is_some() => c.passes(q,tol.length()),
        _ => false,
    };
    let points: Vec<V> = match (a,b) {
        (&Curve::Line {p:p1,d:d1},&Curve::Line {p:p2,d:d2}) => {
            let n = cross(d1,d2);
            if norm(n) <= part::PARALLEL { return Some(Vec::new()); }
            let [s,t] = crate::util::space::nearest_on_lines(p1,d1,p2,d2);
            let (q1,q2) = (add(p1,scale(d1,s)),add(p2,scale(d2,t)));
            // two stretches that stand within the tolerance of each other all along run together
            // and cross nowhere one point can say: a stretch stands off the other line by `|n|`
            // times how far along it is from the crossing (a round's tangent lines `1.25e-9` rad
            // apart, read as crossing, minted a sliver at the crossing 2.3e-6 off their end)
            let along = |span: [f64;2],at: f64| (span[0]-at).abs().max((span[1]-at).abs());
            if norm(n)*along(ta,s).max(along(tb,t)) <= tol.length() { return Some(Vec::new()); }
            if distance(q1,q2) <= tol.length() { vec![q1] } else { Vec::new() }
        }
        (&Curve::Line {p,d},&Curve::Circle(f,r)) | (&Curve::Circle(f,r),&Curve::Line {p,d}) => line_circle(p,d,f.o,f.z,r),
        (&Curve::Circle(f1,r1),&Curve::Circle(f2,r2)) => {
            let n = cross(f1.z,f2.z);
            // (one plane too where the second stands within the tolerance of the first's all round,
            // as a line does: two planes a rounding apart in lean share a line anywhere)
            let apart = dot(sub(f2.o,f1.o),f1.z).abs();
            if norm(n) <= part::PARALLEL || apart+norm(n)*r2.abs() <= tol.length() {
                if apart > tol.length() { return Some(Vec::new()); }
                // coplanar: where the two circles meet, judged by how far apart they stand
                // (`plane2::circles`), not by how far the chord they share stands inside the first
                // — a lens of two circles crossing at a shallow angle, its chord within the
                // tolerance of the first, stands twice as far apart across its middle where the
                // two radii are one, and a touch read by the chord would be a third root between
                // the two crossings the circles' surfaces read (#994)
                let between = sub(f2.o,f1.o);
                let l = norm(between);
                if l <= tol.length() { return Some(Vec::new()); }
                let u = scale(between,1./l);
                let v = cross(f1.z,u);
                match super::plane2::circles(l,r1.abs(),r2.abs(),Touch::Gap(tol.length())) {
                    super::plane2::Circles::Same | super::plane2::Circles::Miss => Vec::new(),
                    super::plane2::Circles::Touch(x) => vec![add(f1.o,scale(u,x))],
                    super::plane2::Circles::Cross(x,h) => {
                        let foot = add(f1.o,scale(u,x));
                        vec![add(foot,scale(v,-h)),add(foot,scale(v,h))]
                    }
                }
            } else {
                // the line the two planes share, then the first circle along it
                let d = scale(n,1./norm(n));
                let (h1,h2) = (dot(f1.o,f1.z),dot(f2.o,f2.z));
                let c = dot(f1.z,f2.z);
                let den = 1.-c*c;
                let p = add(scale(f1.z,(h1-h2*c)/den),scale(f2.z,(h2-h1*c)/den));
                // (**along the circle the line passes the nearer the middle of** (#711): read along
                // one it all but touches, the two points it crosses at are one touch between them,
                // on that circle within the tolerance and on the other not — a ball's seam, a
                // plane two tolerances under its pole, and the ring the plane cuts from the ball)
                let middle = |o: V,r: f64| distance(add(p,scale(d,dot(sub(o,p),d))),o)/r.abs().max(part::NOUGHT);
                if middle(f2.o,r2) < middle(f1.o,r1) { line_circle(p,d,f2.o,f2.z,r2) } else { line_circle(p,d,f1.o,f1.z,r1) }
            }
        }
        // a circle and an ellipse in one plane (#780 C3: a leaning drum at an end pose cut by a
        // level plane, its ellipse touching the circle the plane cuts from the surface its contact
        // turns into): the ellipse's roots on the circle's cylinder, certified — its trigonometric
        // quartic bounded by its amplitudes (`conic_algebraic`) — so a touch is one root, the vertex
        // where the two are tangent, whatever the rounding
        (&Curve::Circle(f,r),ellipse @ Curve::Ellipse(g,..)) | (ellipse @ Curve::Ellipse(g,..),&Curve::Circle(f,r))
            if norm(cross(f.z,g.z)) <= part::PARALLEL && dot(sub(g.o,f.o),f.z).abs() <= tol.length() => {
            match curve_surface(ellipse,[0.,std::f64::consts::TAU],&Surface::Cylinder(f,r.abs()),tol.length()) {
                Meets::At(roots) => roots.into_iter().map(|(t,_)| ellipse.point(t)).collect(),
                // the ellipse a circle of the same radius about the same centre: running along one
                // another, they cross nowhere
                Meets::Along => return Some(Vec::new()),
                Meets::Refused(_) => return None,
            }
        }
        // a circle and a plane's cut of a contact's surface turned, in the circle's plane (#780 L2: a
        // flat end at an end pose, its rim the circle its plane cuts from the rim's ring, and its cut
        // of the side's contact turned, tangent to it where the side's contact reaches the rim): the
        // cut's roots on the circle's cylinder, settled as every reading is, so a touch is one root
        (&Curve::Circle(f,r),turned @ Curve::Defined(d)) | (turned @ Curve::Defined(d),&Curve::Circle(f,r))
            if let Some(t) = d.of::<crate::turned::Turned>() && t.plane().is_some_and(|(n,d)| norm(cross(n,f.z)) <= part::ALIGNED && (dot(n,f.o)-d).abs() <= tol.length()) => {
            match curve_surface(turned,t.span,&Surface::Cylinder(f,r.abs()),tol.length()) {
                Meets::At(roots) => roots.into_iter().map(|(u,_)| turned.point(u)).collect(),
                Meets::Along => return Some(Vec::new()),
                Meets::Refused(_) => return None,
            }
        }
        _ => return None,
    };
    Some(points.into_iter().filter(|&q| on(a,q) && on(b,q)).filter_map(|q| {
        let t = within(a,a.inverse(q),ta)?;
        within(b,b.inverse(q),tb)?;
        Some((t,q))
    }).collect())
}

/// Curve `c`'s parameter `t` inside its stretch `span` to within `reach` along it, turned into the
/// stretch where the curve is closed and clamped to it; `None` outside.
fn within_stretch(c: &Curve,t: f64,span: [f64;2],reach: f64) -> Option<f64> {
    let t = match c.period() { Some(p) => super::geom::around(t,span[0],p),None => t };
    let slack = reach/c.speed().max(part::NOUGHT);
    // a crossing just before the start of a closed curve's stretch is at its start
    let t = match c.period() { Some(p) if t > span[1]+slack && t-p >= span[0]-slack => t-p,_ => t };
    (t >= span[0]-slack && t <= span[1]+slack).then_some(t.clamp(span[0],span[1]))
}

/// **Where two curves on sheets lines screw into cross**, in closed form (`ssi`'s meetings of such
/// sheets): two curves on one sheet, each a rule `u(v)` over the sheet's `v` — a plane's cut its
/// `−α/β` (`SheetCut`), a helix (`Iso`) its own `u` — cross where their rules agree; two planes'
/// cuts of two sheets of one screw, on one plane, where the plane meets the helix the two sheets
/// share, the first's rule against that helix's `u`. Each a root of the rules' difference over the
/// stretch both reach (the first's alone for the second), bracketed at samples and settled
/// (`bracketed_root`); a sign change across a rule running off to infinity is no root, and is told
/// by the two curves' points standing apart there. `None` where the two are none of these.
/// `tol` reads whether the two are of one sheet, one screw or one plane; `reach` whether a
/// crossing lies on the other curve within its stretch (`crossings_in`).
pub(crate) fn screwed_crossings(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: Tol,reach: f64) -> Option<Vec<(f64,V)>> {
    use crate::blend::{Iso,SheetCut};
    // the cut whose rule is read, the other curve, and their stretches
    let (cut,other,cut_is_a,cut_t,other_t) = match (a.defined::<SheetCut>(),b.defined::<SheetCut>()) {
        (Some(x),_) => (x,b,true,ta,tb),
        (_,Some(x)) => (x,a,false,tb,ta),
        _ => return None,
    };
    // a ruling the cut's plane holds (laid beside the cut, or an edge lying along it): the cut crosses
    // it at that ruling's `v`, where the sheet touches the plane (#885) — given by the cut's own
    // closed form, not sought along a curve that runs off to infinity at its other parallel
    // rulings; a line that is no held ruling is left to its carrier's roots
    if let Curve::Line {p,d} = *other {
        let at = cut.held_along(p,d,tol.length())?;
        let q = cut.point(at);
        let slack = part::ROUNDED*(1.+at.abs());
        if !(at >= cut_t[0]-slack && at <= cut_t[1]+slack) { return Some(Vec::new()) }
        let t = within_stretch(other,other.inverse(q),other_t,reach);
        return Some(t.map(|t| (if cut_is_a { at } else { t },q)).into_iter().collect())
    }
    // the other's rule — a cut's on the same sheet, or a helix's `u` on this one — and whether the
    // two parameters are one (both the sheet's `v`)
    let (second,one): (Result<&SheetCut,f64>,bool) = match other {
        Curve::Defined(d) if let Some(y) = d.of::<SheetCut>() && y.blend == cut.blend => (Ok(y),true),
        Curve::Defined(d) if let Some(y) = d.of::<Iso>() && y.blend == cut.blend => (Err(y.u),true),
        Curve::Defined(d) if d.of::<Iso>().is_some() => {
            // a helix of another sheet lying on this one: its `u` here, the same at both its ends
            let ends = other_t.map(|t| cut.rule_at(other.point(t)));
            if (ends[0]-ends[1]).abs()*cut.run() > tol.length() { return None }
            (Err(0.5*(ends[0]+ends[1])),false)
        }
        Curve::Defined(d) if let Some(y) = d.of::<SheetCut>() => {
            // one plane, two sheets of one screw: the helix they share, as `u` on the first
            if crate::util::space::norm(crate::util::space::cross(cut.n,y.n)) > part::PARALLEL || (cut.h-dot(cut.n,y.n)*y.h).abs() > tol.length() { return None }
            match super::ssi::helix_between(&cut.blend,&y.blend,tol)? {
                Some(u) => (Err(u),false),
                // the two sheets meet nowhere, so neither do their cuts
                None => return Some(Vec::new()),
            }
        }
        _ => return None,
    };
    let g = |v: f64| cut.u(v).0-match second { Ok(c) => c.u(v).0,Err(u) => u };
    let [lo,hi] = if one { [cut_t[0].max(other_t[0]),cut_t[1].min(other_t[1])] } else { cut_t };
    if !(hi > lo) { return Some(Vec::new()) }
    const N: usize = 64;
    let vs: Vec<f64> = (0..=N).map(|k| lo+(hi-lo)*k as f64/N as f64).collect();
    let gs: Vec<f64> = vs.iter().map(|&v| g(v)).collect();
    let mut roots: Vec<f64> = Vec::new();
    for k in 0..N {
        if gs[k] == 0. { roots.push(vs[k]); continue }
        if gs[k]*gs[k+1] < 0. { roots.push(crate::util::roots::bracketed_root(|v| Some(g(v)),vs[k],gs[k],vs[k+1],gs[k+1],part::SETTLED*(1.+hi.abs()))) }
    }
    if gs[N] == 0. { roots.push(hi) }
    let mut out: Vec<(f64,V)> = Vec::new();
    for v in roots {
        // on the other within its stretch, and not a rule's pole
        let p = cut.point(v);
        let t = if one { v } else { other.inverse(p) };
        let slack = part::ROUNDED*(1.+t.abs());
        if t < other_t[0]-slack || t > other_t[1]+slack || distance(other.point(t),p) > reach { continue }
        if out.iter().any(|x| distance(x.1,p) <= tol.length()) { continue }
        out.push((if cut_is_a { v } else { t },p));
    }
    Some(out)
}

/// **Where two curves lying in `surface` cross: where they come within its reach of each other**
/// (#994) — `ON_CURVE` tolerances, the reach two surfaces are one surface within (`tolerant`) —
/// inside both stretches by as much: `curve_curve`'s closed forms where they have one, read at
/// that reach; else two curves on screwed sheets (`screwed_crossings`); else — one of them a line,
/// a circle or an ellipse — the other's roots on a plane carrying it (a conic's own plane; a
/// line's plane through it square to the surface there), found to `tol` and kept where they lie
/// within the reach of it inside its stretch. Each crossing's parameter on `a` and its point;
/// `None` where neither is a line or a conic, or the other runs along the carrier; the refusal
/// where a reading of it was not proved (#814). Two lines on one plane of an arrangement, each an
/// edge of a face drawn on it through rounded points (a strip's pad leaning `1e-6` rad onto a
/// plate's foot), stand up to the reach apart where they cross, and cross there: read to the
/// tolerance alone, they would cross nowhere, the one edge laid across the other's face as a
/// slit.
pub fn crossings_in(surface: &Surface,a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: f64) -> Result<Option<Vec<(f64,V)>>,Refusal> {
    crossings_within(surface,a,ta,b,tb,Tol::new(tol))
}

/// `crossings_in` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn crossings_within(surface: &Surface,a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: Tol) -> Result<Option<Vec<(f64,V)>>,Refusal> {
    use crate::util::space::cross;
    let reach = tol.on_curve();
    if let Some(found) = curve_curve(a,ta,b,tb,reach) { return Ok(Some(found)) }
    if let Some(found) = screwed_crossings(a,ta,b,tb,tol,reach) { return Ok(Some(found)) }
    // the roots of `other` on a surface carrying `line` (a line or a circle), on it
    let carried = |carrier: &Curve,span: [f64;2],other: &Curve,over: [f64;2]| -> Result<Option<Vec<(f64,V)>>,Refusal> {
        let held = match *carrier {
            Curve::Line {p,d} => {
                let mid = add(p,scale(d,0.5*(span[0]+span[1])));
                let Some(n) = crate::util::space::normalised(cross(d,surface.gradient(mid))) else { return Ok(None) };
                Surface::Plane(super::geom::Frame::about(p,n))
            }
            Curve::Circle(f,_) | Curve::Ellipse(f,..) => Surface::Plane(super::geom::Frame::about(f.o,f.z)),
            _ => return Ok(None),
        };
        let roots = match curve_surface(other,over,&held,tol.length()) {
            Meets::At(roots) => roots,
            Meets::Along => return Ok(None),
            // (a circle's plane refused, its cylinder, #942 F3: a bull-nose's round touches its flat
            // end's plane all along the circle they share, so a curve on the round reaching that
            // circle touches the plane there — a double root no search proves — and crosses the
            // circle's cylinder square; the plane first, a helix lying on the cylinder about a
            // circle's axis crossing its plane)
            Meets::Refused(r) => match *carrier {
                Curve::Circle(f,radius) => match curve_surface(other,over,&Surface::Cylinder(f,radius.abs()),tol.length()) {
                    Meets::At(roots) => roots,
                    _ => return Err(r),
                },
                _ => return Err(r),
            },
        };
        let on = |q: V| -> Option<f64> {
            let mut t = carrier.inverse(q);
            if let Some(period) = carrier.period() { t = super::geom::around(t,span[0],period); }
            let slack = reach/carrier.speed().max(part::NOUGHT);
            (t >= span[0]-slack && t <= span[1]+slack && distance(carrier.point(t),q) <= reach).then_some(t)
        };
        let found: Vec<(f64,V)> = roots.into_iter().filter_map(|(t,_)| { let q = other.point(t); on(q).map(|_| (t,q)) }).collect();
        Ok(Some(tangential(carrier,other,over,found,tol)))
    };
    // a traced curve of two algebraic surfaces is where they meet: it crosses a line or a conic
    // where that meets both, so the carrier's roots on each surface in closed form, kept where
    // they lie within the reach of the trace inside its stretch — no search along the trace, which
    // a plane tangent to both surfaces where the trace ends (a bull-nose's round turned, touching
    // its floor) reads only box by box down to the tolerance
    let traced = |carrier: &Curve,span: [f64;2],other: &Curve,over: [f64;2]| -> Option<Vec<(f64,V)>> {
        let Curve::Traced(tr) = other else { return None };
        if degree(&tr.a).is_none() || degree(&tr.b).is_none() { return None }
        // (the carrier read past its ends by the reach, as the trace's roots on its plane are kept)
        let slack = reach/carrier.speed().max(part::NOUGHT);
        let wide = [span[0]-slack,span[1]+slack];
        // an end of the trace on the carrier is a crossing there, as an end on a surface is
        // (`settled`): where the carrier touches one of the trace's surfaces, the touch places its
        // root only to about the square root of the tolerance, and the trace's end — a vertex —
        // within the reach of it (a tray's rim circle lying in the plane its fillet's cylinder
        // touches, where the fillet's trace ends) was laid a hair beside the vertex, or missed
        let mut found: Vec<(f64,V)> = over.iter().filter_map(|&t| {
            let p = other.point(t);
            let u = within_stretch(carrier,carrier.inverse(p),span,reach)?;
            (distance(carrier.point(u),p) <= reach).then_some((t,p))
        }).collect();
        // (a closed trace read once round ends where it starts: one crossing)
        found.dedup_by(|x,y| distance(x.1,y.1) <= tol.length());
        let mut in_both = true;
        for s in [&tr.a,&tr.b] {
            let roots = match curve_surface(carrier,wide,s,tol.length()) {
                Meets::At(roots) => roots,
                Meets::Along => continue,
                Meets::Refused(_) => return None,
            };
            in_both = false;
            for (u,_) in roots {
                let q = carrier.point(u);
                let Some(t) = within_stretch(other,other.inverse(q),over,reach) else { continue };
                let p = other.point(t);
                if distance(p,q) > reach || found.iter().any(|x| distance(x.1,p) <= tol.length()) { continue }
                found.push((t,p));
            }
        }
        // (a carrier lying in both is along the trace: read on its plane)
        (!in_both).then(|| tangential(carrier,other,over,found,tol))
    };
    // the trace's surfaces first where the other is one, else the carrier's plane
    let read = |carrier: &Curve,span: [f64;2],other: &Curve,over: [f64;2]| match traced(carrier,span,other,over) {
        Some(found) => Ok(Some(found)),
        None => carried(carrier,span,other,over),
    };
    let carries = |c: &Curve| matches!(c,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..));
    match (a,b) {
        (_,b) if carries(b) => read(b,tb,a,ta),
        (a,_) if carries(a) => {
            // the roots are `b`'s: read back onto `a`
            let Some(found) = read(a,ta,b,tb)? else { return Ok(None) };
            Ok(Some(found.into_iter().map(|(_,q)| {
                let mut t = a.inverse(q);
                if let Some(period) = a.period() { t = super::geom::around(t,ta[0],period); }
                (t,q)
            }).collect()))
        }
        _ => Ok(None),
    }
}

/// **Where two curves cross, found by their enclosures** — what `crossings_in` leaves (`None`)
/// where an edge lies along a face (`boolean`): pairs of their stretches whose boxes (each stretch's
/// enclosure, `Enclosed`, a spline's its poles restricted to the stretch; the curve's `bounds`
/// where that is unbounded) stand apart by more than `8 tol` hold no crossing and are dropped; the
/// rest are halved, the longer stretch first, until each is a hundredth of its curve's box, and from
/// each pair left Gauss–Newton on `a(s) − b(t)` settles on where they cross, kept where they meet
/// within `8 tol` inside both stretches (`within_stretch`), once a place. Two splines lying in a
/// face, as a round's contact and a face's own rail cross on the side they both lie in.
/// `None` where the pairs do not thin out within the budget, or where they meet shallower than a
/// trace follows (`ssi::SHALLOW`): one curve running along the other — a face's edge and the cut a
/// round's piece makes of the same sheet at the same cap, which `meeting::crossings` reads as a
/// crossing every few hundredths — or touching it, where Newton's method settles anywhere the two
/// are within the rounding.
pub fn enclosed_crossings(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: f64) -> Option<Vec<(f64,V)>> {
    enclosed_within(a,ta,b,tb,Tol::new(tol))
}

/// `enclosed_crossings` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn enclosed_within(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],tol: Tol) -> Option<Vec<(f64,V)>> {
    let pad = tol.on_curve();
    let diag = |(lo,hi): (V,V)| distance(lo,hi);
    let boxed = |c: &Curve,s: [f64;2]| -> (V,V) {
        let p = c.enclose([s]);
        let [x,y,z] = p.at.map(|x| x.bounds());
        let (Some(x),Some(y),Some(z)) = (x,y,z) else { return c.bounds(s) };
        ([x[0],y[0],z[0]],[x[1],y[1],z[1]])
    };
    let half = |s: [f64;2]| { let m = 0.5*(s[0]+s[1]); [[s[0],m],[m,s[1]]] };
    let (box_a,box_b) = (boxed(a,ta),boxed(b,tb));
    let (whole_a,whole_b) = (diag(box_a).max(part::NOUGHT),diag(box_b).max(part::NOUGHT));
    // each pair carried with its boxes, so a halving reads only the half it made
    let mut stack = vec![(ta,box_a,tb,box_b)];
    let mut leaves: Vec<([f64;2],[f64;2])> = Vec::new();
    for _ in 0..4096 {
        let Some((sa,ba,sb,bb)) = stack.pop() else { break };
        if !super::boolean::overlap(&ba,&bb,pad) { continue }
        let (da,db) = (diag(ba)/whole_a,diag(bb)/whole_b);
        if da <= 0.01 && db <= 0.01 {
            leaves.push((sa,sb));
            if leaves.len() > 256 { return None }
        } else if da >= db { for h in half(sa) { stack.push((h,boxed(a,h),sb,bb)); } }
        else { for h in half(sb) { stack.push((sa,ba,h,boxed(b,h))); } }
    }
    if !stack.is_empty() { return None }
    let mut out: Vec<(f64,V)> = Vec::new();
    for (sa,sb) in leaves {
        let (mut s,mut t) = (0.5*(sa[0]+sa[1]),0.5*(sb[0]+sb[1]));
        let mut settled = None;
        for _ in 0..40 {
            let ((p,dp),(q,dq)) = (a.d1(s),b.d1(t));
            let r = sub(p,q);
            // [dp, −dq] [ds, dt] = −r, by its normal equations
            let (a11,a12,a22) = (dot(dp,dp),-dot(dp,dq),dot(dq,dq));
            let (b1,b2) = (-dot(dp,r),dot(dq,r));
            let det = a11*a22-a12*a12;
            if !(det.abs() > part::NOUGHT) { break }
            let (ds,dt) = ((a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det);
            s += ds;
            t += dt;
            // (at rest where neither point moves by more than its own rounding: the difference of
            // two points far from the origin is known no finer, and a step held to the parameter's
            // came to rest there but by luck, and the crossing was left out)
            let still = part::SETTLED*(1.+norm(p).max(norm(q)));
            let rest = |d: f64,x: f64,v: V| d.abs() <= part::SETTLED*(1.+x.abs()) || d.abs()*norm(v) <= still;
            if rest(ds,s,dp) && rest(dt,t,dq) { settled = Some((dp,dq)); break }
        }
        let Some((dp,dq)) = settled else { continue };
        let p = a.point(s);
        if distance(p,b.point(t)) > pad { continue }
        // (a meeting outside the stretches asked about is not theirs, however shallow: two curves of
        // one meeting touching at an end they share, which their ends lay, beside the stretch read)
        let (Some(s),Some(_)) = (within_stretch(a,s,ta,tol.length()),within_stretch(b,t,tb,tol.length())) else { continue };
        if norm(crate::util::space::cross(dp,dq)) < super::ssi::SHALLOW*norm(dp)*norm(dq) { return None }
        if out.iter().any(|x| distance(x.1,p) <= tol.length()) { continue }
        out.push((s,p));
    }
    Some(out)
}

/// **A crossing where `other` arrives tangent to `carrier` is one crossing**: there `other` stays
/// within the tolerance of the carrier over a stretch the square root of the tolerance times its
/// curvature long, and its roots on the carrier's plane are several points of that one stretch (a
/// fillet's trace on a wall arriving where the fillet lies tangent to a face the wall meets). Roots
/// joined by a stretch of `other` that never leaves the carrier (`Curve::read_over`: one dipping to it
/// at even steps leaves it between them) are one, taken at `other`'s end
/// where one of them is there (the vertex that end already is), else nearest the carrier.
fn tangential(carrier: &Curve,other: &Curve,over: [f64;2],mut found: Vec<(f64,V)>,tol: Tol) -> Vec<(f64,V)> {
    if found.len() < 2 { return found }
    found.sort_by(|x,y| x.0.total_cmp(&y.0));
    let off = |q: V| distance(carrier.point(carrier.inverse(q)),q);
    let slack = tol.length()/other.speed().max(part::NOUGHT);
    let at_end = |t: f64| (t-over[0]).abs() <= slack || (t-over[1]).abs() <= slack;
    let mut out: Vec<(f64,V)> = Vec::new();
    let mut cluster = vec![found[0]];
    let flush = |cluster: &mut Vec<(f64,V)>,out: &mut Vec<(f64,V)>| {
        let pick = cluster.iter().copied().find(|&(t,_)| at_end(t))
            .unwrap_or_else(|| cluster.iter().copied().min_by(|x,y| off(x.1).total_cmp(&off(y.1))).unwrap());
        out.push(pick);
        cluster.clear();
    };
    for &(t,q) in &found[1..] {
        let last = cluster.last().unwrap().0;
        let hugging = other.read_over([last,t],8).all(|q| off(q) <= tol.on_curve());
        if !hugging { flush(&mut cluster,&mut out); }
        cluster.push((t,q));
    }
    flush(&mut cluster,&mut out);
    out
}

/// **Where `curve` over `[t0, t1]` meets `surface`, to `tol`**: proved, in closed form where the
/// pair has one measured cheaper than the general reading, else by the general reading every pair
/// has (`General`, #814), and whatever either returns settled by one rule (#780 R2, `settled`) — a
/// curve lying in the surface is `Along`, a root past either end by more than the tolerance is no
/// meeting and one within it is at the end, an end on the surface is a crossing there, and a run of
/// roots the curve keeps within the tolerance of the surface between is one meeting, a crossing
/// where the surface's side changes across it and a touch where it does not. A search that cannot
/// prove its roots is `Refused`, with its witness, never sampled in its place.
/// So an edge a Boolean meets with a surface and a ray a point is located by
/// (`Located::solid_place`) are read alike, by the same readings.
pub fn curve_surface(curve: &Curve,t: [f64;2],surface: &Surface,tol: f64) -> Meets {
    meets(&Fast,curve,t,surface,Tol::new(tol))
}

/// **`curve_surface` by the reader named** (#814's boundary for readings): `Fast`, the closed forms
/// where a pair has one and the general reading for every other (what `curve_surface` reads by),
/// or `General` alone — what each closed form is held to (`curve_surface_searched`).
pub fn curve_surface_by(reader: &dyn Reader,curve: &Curve,t: [f64;2],surface: &Surface,tol: f64) -> Meets {
    meets(reader,curve,t,surface,Tol::new(tol))
}

/// `curve_surface`: `read`, settled.
fn meets(reader: &dyn Reader,curve: &Curve,t: [f64;2],surface: &Surface,tol: Tol) -> Meets {
    match read(reader,curve,t,surface,tol) {
        Ok(None) => Meets::Along,
        Ok(Some(roots)) => Meets::At(settled(curve,t,surface,tol,roots)),
        Err(r) => Meets::Refused(r),
    }
}

/// The roots a reader finds of `curve` over `[t0, t1]` against `surface`, not yet settled (what
/// `within` reads stretch by stretch and settles once), `None` where the curve lies along it, or
/// the refusal of a search that proved nothing.
fn read(reader: &dyn Reader,curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Result<Option<Vec<(f64,bool)>>,Refusal> {
    // an affine image's by its preimage's, the curve carried back (`Curve::mapped`) over the
    // parameters its image runs, the tolerance shrunk by the map's greatest stretch
    if let Surface::Affine(m) = surface {
        let (back,[al,be]) = curve.mapped(&m.back);
        return read(reader,&back,[al*t0+be,al*t1+be],&m.of,Tol::new(tol.length()/m.stretch[1]))
            .map(|r| r.map(|at| at.into_iter().map(|(t,k)| ((t-be)/al,k)).collect()))
    }
    // each search counted against the build's budget (#777 V3), and in its profile as proved or
    // measured (V4); a build past it reads no more (#780 R3)
    if !crate::util::meter::tick(crate::util::meter::Stage::Ray) { return Ok(Some(Vec::new())) }
    // a curve lying in the surface is along it, whoever reads it
    if along(curve,[t0,t1],surface,tol) { return Ok(None) }
    match reader.read(curve,[t0,t1],surface,tol) {
        Ok((m,proved)) => {
            crate::util::meter::crossing(curve.kind(),surface.kind(),proved);
            Ok(match m { Meets::At(roots) => Some(roots),Meets::Along => None,Meets::Refused(r) => return Err(r) })
        }
        // a build past its budget reads nothing more (#780 R3): the build is refused by its budget
        Err(Uncertified::Stopped) => Ok(Some(Vec::new())),
        Err(Uncertified::Gave(g)) => match past_flat_stretches(reader,curve,[t0,t1],surface,tol) {
            Some(roots) => Ok(Some(roots)),
            None if keeps_beside(curve,[t0,t1],surface,tol) => Ok(None),
            None => Err(Refusal::of(curve,[t0,t1],surface,g)),
        },
        Err(Uncertified::NoForm) => Err(Refusal::unbounded(curve,[t0,t1],surface)),
    }
}

/// **A curve running within the tolerance of a surface over a stretch is read past that stretch**
/// (#1154, #1161): where a search gives up, the stretches the curve keeps within the tolerance of
/// the surface at the steps the sampled search takes (`samples`) are each one meeting, and the rest
/// — from where the curve stands `FLAT_CLEAR` tolerances off the surface beside one stretch
/// (stepped from the stretch at twice the tolerance and doubled) to beside the next — is read
/// again by the same reader. A stretch at an end of `[t0, t1]` is a touch at that end, as every
/// touch is a double root known only to the square root of the tolerance (`settled`); one inside
/// is its two ends on the tolerance's edge, which `settled` reads as one run — a crossing where
/// the surface's side changes across it, a touch where it does not. Two pieces of a round mitred
/// at a crease meet along a seam that ends on the wall the round rolls on, tangent to it there:
/// marched and fitted by a cubic, its end's touch was a singular root no search could isolate.
/// Two solids drawn apart from the same lines lie within billionths of each other along whole
/// edges, and an edge of one leaving a face of the other at a tangent ran the search out of
/// boxes. `None` where no step lies within the tolerance, where the curve does not stand clear
/// between two stretches, or where the rest is not read either.
fn past_flat_stretches(reader: &dyn Reader,curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Option<Vec<(f64,bool)>> {
    if !(t0.is_finite() && t1.is_finite() && t0 < t1) { return None }
    let off = |t: f64| surface.implicit(curve.point(t)).abs();
    let within = |t: f64| off(t) <= tol.length();
    let n = samples(curve,[t0,t1],surface).max(64);
    let ts: Vec<f64> = (0..=n).map(|i| if i == n { t1 } else { t0+(t1-t0)*i as f64/n as f64 }).collect();
    let flat: Vec<bool> = ts.iter().map(|&t| within(t)).collect();
    if !flat.contains(&true) { return None }
    // from `t` the way `way` goes, the first step doubled from twice the tolerance at which the
    // curve stands clear of the surface; `None` at or past `bound`
    let clear = |t: f64,way: f64,bound: f64| -> Option<f64> {
        let mut step = tol.both()/norm(curve.d1(t).1).max(part::NOUGHT);
        loop {
            let x = t+way*step;
            if (x-bound)*way >= 0. { return None }
            if off(x) > FLAT_CLEAR*tol.length() { return Some(x) }
            step *= 2.;
        }
    };
    // the tolerance's edge between a step `out` of it and one `inside` it, bisected
    let edge = |mut out: f64,mut inside: f64| {
        for _ in 0..64 {
            let m = 0.5*(out+inside);
            if m == out || m == inside { break }
            if within(m) { inside = m } else { out = m }
        }
        inside
    };
    let (mut roots,mut from,mut i) = (Vec::new(),t0,0);
    let rest = |a: f64,b: f64,roots: &mut Vec<(f64,bool)>| -> Option<()> {
        if !(b > a) { return Some(()) }
        let Ok((Meets::At(r),_)) = reader.read(curve,[a,b],surface,tol) else { return None };
        roots.extend(r);
        Some(())
    };
    while i <= n {
        if !flat[i] { i += 1; continue }
        let start = i;
        while i < n && flat[i+1] { i += 1 }
        let end = i;
        i += 1;
        let next = (end+1..=n).find(|&k| flat[k]).map_or(t1,|k| ts[k]);
        let lo = if start == 0 { roots.push((t0,true)); t0 } else {
            let a = edge(ts[start-1],ts[start]);
            roots.push((a,false));
            clear(a,-1.,from)?
        };
        rest(from,lo,&mut roots)?;
        from = if end == n { roots.push((t1,true)); t1 } else {
            let b = edge(ts[end+1],ts[end]);
            roots.push((b,false));
            clear(b,1.,next)?
        };
    }
    rest(from,t1,&mut roots)?;
    Some(roots)
}

/// **Whether `curve` is proved to keep beside `surface` over all of `[t0, t1]`** (#1872), within the
/// reach an edge lies on a surface at (`Tol::on_curve`): a curve that never leaves that reach has
/// no crossing to find, and lies along the surface as every rule reading it there takes it to.
/// Asked only where a search has given up and no stretch could be read past
/// (`past_flat_stretches`): the curve strays past the tolerance somewhere, so `along` has not
/// taken it, and stands clear of it nowhere. The seam a rolled round is cut at beside the next
/// one lies on both to their fits, and strayed 1.05 tolerances off the other's torus over a
/// hundredth of its length. Proved in intervals, never sampled: against an algebraic surface by the
/// form's value at each piece's middle and its rate across it (`banded`), the pieces halved until
/// each is told; against any other from its foot at the start, piece by piece (`Meeting::walked`).
fn keeps_beside(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> bool {
    if !(t0.is_finite() && t1.is_finite() && t0 < t1) { return false }
    let reach = Tol::new(tol.on_curve());
    let whole = curve.enclose([[t0,t1]]);
    if !whole.proved { return false }
    if degree(surface).is_some() {
        let g = Implicit::new(curve,surface,reach);
        let mut stack = vec![[t0,t1]];
        let mut read = 0;
        while let Some([a,b]) = stack.pop() {
            read += 1;
            if read > crate::util::isolate::MOST || !crate::util::meter::tick(crate::util::meter::Stage::Ray) { return false }
            let m = 0.5*(a+b);
            // (off by more than the reach at its middle: no halving proves it)
            if !(surface.implicit(curve.point(m)).abs() <= reach.length()) { return false }
            if g.across(a,b) { continue }
            if !(a < m && m < b) { return false }
            stack.extend([[m,b],[a,m]]);
        }
        return kept(surface,tol,curve.point(t0)) && kept(surface,tol,curve.point(t1))
    }
    let Some([pu,pv]) = reach_of(surface,&whole) else { return false };
    if !surface.enclose([pu,pv]).proved { return false }
    let sys = Meeting {curve,surface,range:[[t0,t1],pu,pv],tol:reach,edge:None,wall:None,proved:true.into(),read:true.into()};
    let start = surface.inverse(curve.point(t0));
    let (mut at,(mut foot,off)) = (t0,sys.foot(curve.point(t0),[start[0].clamp(pu[0],pu[1]),start[1].clamp(pv[0],pv[1])]));
    if !(off <= reach.length()) { return false }
    // (each walk so many pieces and the next on from where it ended, in no more than a search's
    // boxes together: a straight path of parameters beside a turning foot takes thousands)
    for _ in 0..crate::util::isolate::MOST/WALK {
        if !crate::util::meter::tick(crate::util::meter::Stage::Ray) { return false }
        let (next,there) = sys.walked(at,foot,1.,sys.resolution(at));
        if next >= t1 { return true }
        if !(next > at) { return false }
        (at,foot) = (next,there);
    }
    false
}

/// How many pieces a curve is read along a surface in, one walk (`Meeting::walked`).
const WALK: usize = 4096;

/// How many tolerances off the surface a curve stands where a stretch it keeps within the
/// tolerance of it ends (`past_flat_stretches`): far enough that a search excludes the boxes
/// beside it.
const FLAT_CLEAR: f64 = 4.;

/// **How a curve and a surface are read** (#814's boundary for readings): a closed form for the
/// pair, or the general reading every pair has through its kinds' enclosures, or a reading a test
/// supplies — one swapped for another without its callers knowing. Each answers its roots (not yet
/// settled) and whether they are proved (a trace's are measured), or why it has none.
pub trait Reader {
    fn read(&self,curve: &Curve,t: [f64;2],surface: &Surface,tol: Tol) -> Result<(Meets,bool),Uncertified>;
}

/// **The closed forms where a pair has one, the general reading for every other** (what
/// `curve_surface` reads by): each closed form kept only where it is measured cheaper than the
/// general reading, and held to it (`curve_surface_searched`, the differential tests).
pub(crate) struct Fast;

/// **The general reading alone** (#814 P2): the Krawczyk operator over the kinds' enclosures
/// (`general`).
pub(crate) struct General;

impl Reader for Fast {
    fn read(&self,curve: &Curve,t: [f64;2],surface: &Surface,tol: Tol) -> Result<(Meets,bool),Uncertified> {
        match closed(curve,t,surface,tol) {
            Ok(m) => Ok((m,true)),
            Err(Uncertified::NoForm) => General.read(curve,t,surface,tol),
            Err(e) => Err(e),
        }
    }
}

impl Reader for General {
    fn read(&self,curve: &Curve,t: [f64;2],surface: &Surface,tol: Tol) -> Result<(Meets,bool),Uncertified> { general(curve,t,surface,tol) }
}

/// **Whether `curve` over `[t0, t1]` lies in `surface` to `tol`** (#780 R2: asked once, of every
/// pair, before any reader): read at its ends, middle and quarters (`lies_along`, which a curve
/// clear of the surface leaves at its first point), and where those all lie in it, at places enough
/// to tell on each of the curve's own pieces (`Curve::places`: even steps along the whole are one
/// place of a helix's turn at some number of turns), and at the steps the sampled search takes
/// (`samples`) — a ruling of a hyperboloid, a helix a sheet carries, an
/// edge along a stretch of a face's surface. An unbounded stretch lies along nothing: a reader
/// says so where it can (a line along a cylinder).
fn along(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> bool {
    if !(t0.is_finite() && t1.is_finite()) { return false }
    // a net's: a curve whose start, middle or end stands within `tol` of none of its spans' boxes
    // lies along no stretch of it (`near_net`)
    if ![t0,0.5*(t0+t1),t1].iter().all(|&t| near_net(surface,curve.point(t),tol)) { return false }
    if !lies_along(curve,[t0,t1],surface,tol) { return false }
    let on = |t: f64| surface.implicit(curve.point(t)).abs() <= tol.length();
    if !places_on(curve,[t0,t1],surface).all(on) { return false }
    let n = samples(curve,[t0,t1],surface);
    (0..=n).all(|i| on(t0+(t1-t0)*i as f64/n as f64))
}

/// **What any reader returns, settled by one rule** (#780 R2), so a closed form, a bounded
/// isolation and the sampled search read an edge at the tolerance of tangent, or ending on the
/// surface, alike:
/// - a root past either end of `[t0, t1]` by more than `tol` along the curve is no meeting of the
///   stretch, and one within it is at that end;
/// - a run of roots the curve stays within `tol` of the surface between — each next within `tol`
///   of the last along the curve, or the curve within `tol` of the surface at the quarters
///   between them — is one meeting: a crossing where the surface's sign changes across the run,
///   read where the curve has left the tolerance on either side, and a touch where it does not —
///   where the surface's distance turns along the run, read from its rate at the run's ends, or at
///   its middle where it does not turn. So a root found twice (at a knot two spans share, from two stretches) is one
///   crossing; a double root rounding parts into two simple ones a hair apart, a shallow pair the
///   samples bracket, and the noise of a polynomial's rounding where the curve runs within the
///   tolerance of the surface for a while (a line along the top of a torus's tube, its distance
///   the fourth power of the way from its point) are one touch. Read as crossings they cut a face
///   where an edge only grazes the surface, and left a vertex on another face's boundary.
/// - an end on the surface (within `tol`, and on a bounded surface on the surface itself, not its
///   extension) is a meeting there, a crossing — the end's vertex, as the sampled search reads it —
///   and takes the run the curve keeps within `tol` of the surface beside it (a touch rounding
///   places a little way in, the helix a ball's pipe starts on).
fn settled(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol,roots: Vec<(f64,bool)>) -> Vec<(f64,bool)> {
    let gap = |a: f64,b: f64| distance(curve.point(a),curve.point(b));
    let side = |t: f64| surface.implicit(curve.point(t));
    let mut out: Vec<(f64,bool)> = roots.into_iter().filter(|r| r.0.is_finite()).filter_map(|(t,k)| {
        if t >= t0 && t <= t1 { return Some((t,k)) }
        let end = if t < t0 { t0 } else { t1 };
        (gap(t,end) <= tol.length()).then_some((end,k))
    }).collect();
    out.sort_by(|x,y| x.0.total_cmp(&y.0));
    // whether the curve keeps within the tolerance of the surface from root `a` to root `b`
    let joined = |a: f64,b: f64| gap(a,b) <= tol.length() || (1..4).all(|k| side(a+(b-a)*k as f64/4.).abs() <= tol.length());
    // the surface's side where the curve has left the tolerance, from `t` the way `way` goes:
    // stepped twice the tolerance off and doubled, no farther than the stretch's end
    let clear = |t: f64,way: f64| -> f64 {
        let end = if way < 0. { t0 } else { t1 };
        let mut step = tol.both()/norm(curve.d1(t).1).max(part::NOUGHT);
        loop {
            let x = if end.is_finite() { (t+way*step).clamp(t0.min(t1),t0.max(t1)) } else { t+way*step };
            let v = side(x);
            if v.abs() > tol.length() || x == end || !(step < UNBOUNDED) { return v }
            step *= 2.;
        }
    };
    // where the curve leaves the tolerance of the surface from `t` the way `way` goes, within the
    // stretch: stepped twice the tolerance along it and doubled, then halved back to it
    let left = |t: f64,way: f64| -> f64 {
        let end = if way < 0. { t0.min(t1) } else { t0.max(t1) };
        if !end.is_finite() { return t }
        let mut step = tol.both()/norm(curve.d1(t).1).max(part::NOUGHT);
        let mut inside = t;
        for _ in 0..200 {
            let x = (inside+way*step).clamp(t0.min(t1),t0.max(t1));
            if side(x).abs() <= tol.length() { inside = x; if x == end { return x } step *= 2. } else { step *= 0.5 }
            if step < part::SETTLED*(1.+t.abs()) { break }
        }
        inside
    };
    let mut runs: Vec<(f64,bool)> = Vec::with_capacity(out.len());
    let mut i = 0;
    while i < out.len() {
        let mut j = i;
        while j+1 < out.len() && joined(out[j].0,out[j+1].0) { j += 1 }
        if j == i { runs.push(out[i]) } else {
            let (a,b) = (out[i].0,out[j].0);
            let touch = out[i..=j].iter().all(|r| r.1) || clear(a,-1.)*clear(b,1.) > 0.;
            let rate = |t: f64| { let (p,d) = curve.d1(t); dot(surface.gradient(p),d) };
            if !touch { runs.push((a,false)) } else {
                // one touch, where the surface's distance turns along the run as far as the curve
                // keeps within the tolerance (a run proved whole is proved short of where it
                // leaves): its rate is read at the run's ends, where the curve leaves the
                // tolerance and the rate is past rounding's, and the turn bracketed between them;
                // at the run's middle where it does not turn (#814: a run proved whole, placed at its
                // middle, stood 0.6 of a trace's parameter from where its neighbours met the surface;
                // read as two touches where rounding's flips of the rate inside it were counted, a
                // last bit's difference between two machines built a turned ring three times its volume)
                let (a,b) = (left(a,-1.),left(b,1.));
                let (ra,rb) = (rate(a),rate(b));
                runs.push((if (ra < 0.) != (rb < 0.) { crate::util::roots::bracketed_root(|t| Some(rate(t)),a,ra,b,rb,part::SETTLED*(1.+a.abs().max(b.abs()))) } else { 0.5*(a+b) },true));
            }
        }
        i = j+1;
    }
    // (only the run beside the end may be the end's: between two runs the curve has left the
    // tolerance, so none past the nearest keeps within it to the end — read past it, the quarters
    // between the end and a run four crossings on, evenly spaced, were three crossings, and the
    // run was taken as the end's and lost)
    for (k,end) in [t0,t1].into_iter().enumerate() {
        if !end.is_finite() || !near_net(surface,curve.point(end),tol) || !(side(end).abs() <= tol.length()) || !on_bounded(surface,curve.point(end),tol.length()) { continue }
        let beside = runs.iter().enumerate().filter(|(_,r)| if (k == 0) == (t0 <= t1) { r.0 >= end } else { r.0 <= end })
            .min_by(|x,y| (x.1.0-end).abs().total_cmp(&(y.1.0-end).abs())).map(|(i,_)| i);
        if let Some(i) = beside { if joined(runs[i].0,end) { runs.remove(i); } }
        // (a run at the end itself, either side of it by rounding)
        runs.retain(|r| !(gap(r.0,end) <= tol.length()));
        runs.push((end,false));
    }
    runs.sort_by(|x,y| x.0.total_cmp(&y.0));
    runs
}

/// **Whether `p` may stand within `tol` of `surface`**, read off a net's spans' boxes alone
/// (`net_index`): a point within `tol` of none is off the net, its distance not read — which a
/// fitted sheet reads by searching for its foot, from afar at every span it may be by (each end of a
/// ray placing a point, at every tooth's sheet it passed). Any other surface: `true`.
fn near_net(surface: &Surface,p: V,tol: Tol) -> bool {
    let Surface::BSpline(_,net) = surface else { return true };
    let mut near = false;
    net_index(net).tree.query_box(crate::util::bvh::Bounds {lo:p.map(|x| x-tol.length()),hi:p.map(|x| x+tol.length())},|_| near = true);
    near
}

/// **Why a reader has no answer** (#780 R3, #814), told apart so each is answered its own way: no
/// closed form for the pair (`NoForm`, and a closed form's search past its most boxes), which the
/// general reading then reads; a build stopped past its budget (`Stopped`), which reads nothing
/// more; or a search that proved nothing (`Gave`, with its box), which is the answer — `read` makes
/// it the refusal, with its witness. The general reading's `NoForm` is a pair with nothing bounded
/// to search over, refused too.
#[derive(Clone,Debug)]
pub enum Uncertified { NoForm,Stopped,Gave(GaveUp) }

impl From<GaveUp> for Uncertified {
    fn from(g: GaveUp) -> Uncertified { match g { GaveUp::Most => Uncertified::NoForm,GaveUp::Stopped => Uncertified::Stopped,g => Uncertified::Gave(g) } }
}

/// A certified reading of a curve against a surface, or why there is none.
type Certified = Result<Meets,Uncertified>;

/// **Where `curve` meets `surface` in closed form** (#777 V1, M1, #814 P4): a fast path for a pair
/// with one — exact, or its roots isolated from an enclosure of a function whose zeros they are
/// (`util::isolate`), each kept where it is measured cheaper than the general reading and held to
/// it. `NoForm` for any other pair: the general reading's (`Fast`).
fn closed(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Certified {
    match (curve,surface) {
        (&Curve::Line {p,d},Surface::Plane(f)) => line_poly(&[dot(f.z,crate::util::space::sub(p,f.o)),dot(f.z,d)],p,d,[t0,t1],surface,tol,&|_| true),
        (&Curve::Line {p,d},Surface::Cylinder(c,r)) => Ok(line_cylinder(p,d,c,*r,tol)),
        (&Curve::Line {p,d},Surface::Cone(f,r,a)) => line_cone(p,d,[t0,t1],f,*r,*a,surface,tol),
        (&Curve::Line {p,d},Surface::Sphere(c,r)) => Ok(line_sphere(p,d,c.o,*r,tol)),
        (&Curve::Line {p,d},Surface::Torus(f,big,r)) => line_torus(p,d,[t0,t1],f,big.abs(),r.abs(),surface,tol),
        (&Curve::Line {p,d},Surface::Revolution(f,c)) => line_revolution(p,d,f,c,surface,tol),
        (&Curve::Line {p,d},Surface::Extrusion(_,c)) if let Some(h) = c.defined::<crate::slid::Slid>() => line_slid(p,d,h,surface,tol),
        // a line or a circle in a plane square to a drafted curve: flat against the draft's line
        (Curve::Line {..} | Curve::Circle(..),Surface::Defined(_,s))
            if let Some(found) = s.of::<crate::blend::Blend>().and_then(|b|
                crate::drafts::in_normal_plane(curve,[t0,t1],b,tol.length())) => Ok(Meets::At(found)),
        // a level circle's sheet in closed form, measured faster than the general reading and held
        // to it (`swept_closed::every_surface_the_closed_class_emits_locates_points_exactly`), and a
        // line along a screw's axis against the sheet a circle screws into, along the helices the
        // sheet meets that line's cylinder along (`line_along_screw`); a straight edge's sheet
        // where the line crosses it cleanly (`line_screwed_line`); any other sheet, and any other
        // reading of those, by the general reading
        (&Curve::Line {p,d},Surface::Defined(_,s)) if let Some(b) = s.shared::<crate::blend::Blend>() => match b.level_circle().map(|c| line_screwed_circle(p,d,[t0,t1],&c,tol)) {
            None | Some(Err(Uncertified::NoForm)) => match line_along_screw(p,d,[t0,t1],&b,tol) {
                Err(Uncertified::NoForm) => line_screwed_line(p,d,[t0,t1],&b,tol),
                read => read,
            },
            Some(read) => read,
        },
        (Curve::Circle(f,big),Surface::Defined(_,s)) if let Some(b) = s.shared::<crate::blend::Blend>() => circle_round_screwed(f,big.abs(),&b,[t0,t1],tol),
        (Curve::Defined(d),Surface::Sphere(c,r)) if let Some(i) = d.of::<crate::blend::Iso>() =>
            helix_sphere(&i.blend,i.u,c.o,r.abs(),[t0,t1],tol),
        // a circle's or an ellipse's on any surface with an algebraic form here, an edge of a
        // drum, a fillet's rim or a section's arc (#780 R2)
        (Curve::Circle(..) | Curve::Ellipse(..),_) if degree(surface).is_some() => conic_algebraic(curve,[t0,t1],surface,tol),
        // and against a surface turned from a conic, whose algebraic form is read span by span
        (Curve::Circle(..) | Curve::Ellipse(..),Surface::Revolution(f,c)) => conic_revolution(curve,[t0,t1],f,c,surface,tol),
        (Curve::BSpline(sp),Surface::Plane(f)) => spline_plane(sp,[t0,t1],f,surface,tol),
        _ => Err(Uncertified::NoForm),
    }
}

/// **Places of `curve` over `t` enough to tell whether it lies on `surface`**: of one with an algebraic
/// form, those its degree says are enough (`Curve::places`), which is a proof. One with none may leave the
/// curve between any places the curve has of its own — an arc's sixteenths all on a wall that waves about
/// it — so it is read at them and then between the surface's own marks along it (`marks_across`), these
/// read only where the claim held at the rest.
pub(crate) fn places_on<'a>(curve: &'a Curve,t: [f64;2],surface: &'a Surface) -> Box<dyn Iterator<Item = f64> + 'a> {
    match degree(surface) {
        Some(n) => curve.places(t,n),
        None => Box::new(curve.places(t,2).chain(std::iter::once(()).flat_map(move |()|
            between_marks(t,marks_across(&|s| curve.point(s),t,surface),matches!(surface,Surface::Defined(..)))))),
    }
}

/// How many steps a curve's feet on a surface are followed in, for where it passes the surface's marks
/// (`marks_across`).
const FOLLOWED: usize = 32;

/// **Where a curve `at` over `[a, b]` that keeps to `o` passes `o`'s marks** (`Surface::marks`): between
/// each two of `FOLLOWED` even steps, whose feet say the stretch of `o`'s parameters it passes there.
pub(crate) fn marks_across(at: &dyn Fn(f64) -> V,[a,b]: [f64;2],o: &Surface) -> Vec<f64> {
    let t = |i: usize| a+(b-a)*i as f64/FOLLOWED as f64;
    let feet: Vec<Uv> = (0..=FOLLOWED).map(|i| o.inverse(at(t(i)))).collect();
    let periods = o.periods();
    let mut out = Vec::new();
    for i in 0..FOLLOWED { for j in 0..2 {
        let (x,mut y) = (feet[i][j],feet[i+1][j]);
        if let Some(p) = periods[j] { y = super::geom::around(y,x-0.5*p,p) }
        if x == y { continue }
        out.extend(o.marks(j,[x.min(y),x.max(y)]).into_iter().map(|m| t(i)+(t(i+1)-t(i))*(m-x)/(y-x)));
    } }
    out
}

/// The places three to a span between `cuts` and the even steps of `[a, b]` they were read between
/// (`marks_across`); where `halves`, each step neared from its start by halves too, for a surface its
/// feature defines, whose waves no break says (`Curve::places`).
pub(crate) fn between_marks([a,b]: [f64;2],mut cuts: Vec<f64>,halves: bool) -> Vec<f64> {
    let t = |i: usize| a+(b-a)*i as f64/FOLLOWED as f64;
    cuts.retain(|x| *x > a.min(b) && *x < a.max(b));
    cuts.extend((0..=FOLLOWED).map(t));
    cuts.sort_by(f64::total_cmp); cuts.dedup();
    let mut at: Vec<f64> = cuts.windows(2).flat_map(|w| (0..3).map(move |m| w[0]+(w[1]-w[0])*m as f64/3.)).collect();
    if halves { at.extend((0..FOLLOWED).flat_map(|i| (1..12).map(move |m| t(i)+(t(i+1)-t(i))/(1u32 << m) as f64))) }
    at
}

/// **A surface's algebraic form's degree**, where it has one here (`form`: a plane's height, `ρ² −
/// r²` a cylinder's, `|q|² − r²` a ball's, `ρ² − (r + z tan a)²` a cone's, `(|q|² + R² − r²)² −
/// 4R²ρ²` a torus's). `None` for a surface with none.
pub(crate) fn degree(surface: &Surface) -> Option<usize> {
    form::<f64>(surface,surface.frame().o)?;
    Some(match surface { Surface::Plane(_) => 1,Surface::Torus(..) => 4,_ => 2 })
}

/// Whether `p`, a zero of a surface's algebraic form, is a point of the surface: on a cone, of its
/// one sheet (`r + z tan a ≥ 0`); on any other, any.
fn kept(surface: &Surface,tol: Tol,p: V) -> bool {
    use crate::util::fmath::Det;
    match *surface { Surface::Cone(ref f,r,a) => { let (sa,ca) = a.dsin_cos(); r+sa/ca*f.local(p)[2] >= -tol.length() },_ => true }
}

/// **A circle or an ellipse (`o + a cos t + b sin t`) against a surface with an algebraic form of
/// degree `n`** (`algebraic`; #780 R2): the form along it is a trigonometric polynomial of degree
/// `n`, `c₀ + Σ (a_k cos kt + b_k sin kt)`, its coefficients read exactly from `2n + 1` points
/// evenly round it, written once over `Num` (`Trig`) so its rate is enclosed over a stretch by the
/// same formula read in intervals, and its roots isolated by it (`util::isolate`, #814), a touch
/// accepted where the surface's distance is within `tol`. Each kept where the surface's points are.
///
/// **A run beside a touch is proved by the polynomial's Taylor model** (`Taylored`, #904 A4), the
/// form over the curve's box (`Implicit`) where that proves it first. Beside a touch the polynomial
/// is within its own rounding of nought over a stretch its value's enclosure cannot sign, and the
/// form read in intervals over the curve's box — a box of the world's axes, read into the surface's
/// frame — is wider than the band the run lies in until the stretch is a hair wide. A circle lying
/// in the plane tangent to a torus's tube was halved to that hair across the whole stretch, and at
/// one attitude of the pair in a dozen read past any search's boxes and was refused: a gear
/// member's tool that built in its own frame was refused in a frame turned to it. The Taylor model
/// is the polynomial's own, the same at every attitude, and proves the run as soon as the stretch
/// lies in the band.
fn conic_algebraic(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Certified {
    let n = degree(surface).ok_or(Uncertified::NoForm)?;
    let at = |t: f64| curve.point(t);
    let (c0,terms) = trig_along(curve,n,&|p| form(surface,p).map_or(f64::NAN,|x| x.0));
    let trig = Trig {c0,terms:&terms};
    let gradient = |x: I3| form(surface,x).map(|(_,g)| g);
    let by = Either(Implicit::new(curve,surface,tol),Taylored::new(trig,curve,&gradient,tol));
    let g = Banded {f:crate::util::isolate::Written(trig),by};
    let found = crate::util::isolate::roots(&g,[t0,t1],tol.root()/curve.speed().max(part::NOUGHT),&|t| surface.implicit(at(t)).abs() <= tol.length())?;
    Ok(Meets::At(found.into_iter().filter(|r| kept(surface,tol,at(r.at))).map(|r| (r.at,r.touch)).collect()))
}

/// **A closed form's function, its runs read by another** (`by`): where a curve lies within the
/// tolerance of an algebraic surface for a while, no stretch of the closed form's polynomial can be
/// parted or excluded either, and the run is proved by the general reading's form (`Implicit`) or
/// by the polynomial's Taylor model (`Taylored`).
struct Banded<F,B> { f: F,by: B }

/// **What proves a run** (`Banded`'s `by`): whether a curve is within the tolerance of a surface
/// over all of `[a, b]`.
trait Run {
    fn within(&self,a: f64,b: f64) -> bool;
    /// The function over `[a, b]`, enclosed as the run is read (`isolate::Function::over`).
    fn over(&self,_a: f64,_b: f64) -> Iv { Iv::ANY }
}

/// A run proved by either of two (`conic_algebraic`'s), the first asked first.
struct Either<A,B>(A,B);

impl<A: Run,B: Run> Run for Either<A,B> {
    fn within(&self,a: f64,b: f64) -> bool { self.0.within(a,b) || self.1.within(a,b) }
    fn over(&self,a: f64,b: f64) -> Iv { self.0.over(a,b).meet(self.1.over(a,b)) }
}

/// **A run proved by heights** (`spline_plane`): a non-rational B-spline's heights over a plane are
/// its distances from it, so over a stretch whose heights' enclosure (`band`) lies within half the
/// tolerance the curve is within it of the plane. A rational spline's heights are weighed, and prove
/// no run.
struct HeightsWithin<'a> { band: &'a dyn Fn(f64,f64) -> Iv,tol: Tol,distance: bool }

impl Run for HeightsWithin<'_> {
    fn within(&self,a: f64,b: f64) -> bool { self.distance && (self.band)(a,b).mag() <= self.tol.half()*(1.-part::PART) }
}

impl<F: crate::util::isolate::Function,B: Run> crate::util::isolate::Function for Banded<F,B> {
    fn at(&self,t: f64) -> (f64,f64) { self.f.at(t) }
    fn value(&self,t: f64) -> Iv { self.f.value(t) }
    fn slope(&self,a: f64,b: f64) -> Iv { self.f.slope(a,b) }
    fn within(&self,a: f64,b: f64) -> bool { self.by.within(a,b) }
    fn over(&self,a: f64,b: f64) -> Iv { self.by.over(a,b) }
}

/// **A form of degree `n` along a circle or an ellipse** (`o + a cos t + b sin t`) as the
/// trigonometric polynomial it is, `c₀ + Σ (a_k cos kt + b_k sin kt)`, `k` to `n`: its
/// coefficients read exactly from `2n + 1` points evenly round it.
fn trig_along(curve: &Curve,n: usize,form: &dyn Fn(V) -> f64) -> (f64,Vec<(f64,f64)>) {
    use std::f64::consts::TAU;
    let m = 2*n+1;
    let ys: Vec<f64> = (0..m).map(|j| form(curve.point(TAU*j as f64/m as f64))).collect();
    let c0 = ys.iter().sum::<f64>()/m as f64;
    let terms = (1..=n).map(|k| {
        let (mut x,mut y) = (0.,0.);
        for (j,v) in ys.iter().enumerate() { let (s,c) = (TAU*(k*j) as f64/m as f64).dsin_cos(); x += v*c; y += v*s; }
        (2.*x/m as f64,2.*y/m as f64)
    }).collect();
    (c0,terms)
}

/// **A trigonometric polynomial** `c₀ + Σ (a_k cos kt + b_k sin kt)` (`conic_algebraic`,
/// `conic_revolution`), written once over `Num`.
#[derive(Clone,Copy)]
struct Trig<'a> { c0: f64,terms: &'a [(f64,f64)] }

impl crate::util::isolate::Formula for Trig<'_> {
    fn jet<T: Num>(&self,t: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        self.terms.iter().enumerate().fold(crate::util::interval::Jet::of(self.c0),|acc,(i,&(x,y))| {
            let (s,c) = t.times((i+1) as f64).sin_cos();
            acc+c.times(x)+s.times(y)
        })
    }
}

/// How many terms a Taylor model of a `Trig` keeps before its remainder.
const TAYLOR: usize = 8;

/// **A circle or an ellipse against a surface of revolution whose meridian is a conic** (a
/// rational B-spline of degree two at most, `Surface::Revolution` about `f`'s axis, its meridian in
/// the frame's `xz` half plane): the curve's counterpart of `line_revolution`. Over each knot span
/// the meridian is a conic arc `F(r, z) = 0` in the radius `r` and height `z` — its quadratic
/// Bézier's, `4 w₁² Λ₀ Λ₂ − w₀ w₂ Λ₁²` in the barycentric coordinates `Λᵢ` of its poles, or the line
/// through its ends where they lie on one — and the surface turned from it is where `F(ρ, z) F(−ρ, z)
/// = P² − ρ² O²` is nought, `P` the part of `F` even in `r` and `r O` the odd. A meridian symmetric
/// about the axis (a paraboloid's, `O` nought) is `P = 0` alone, so a contact on the axis keeps
/// its own order. Along the curve the form is a trigonometric polynomial of degree four (two for
/// `P`), its roots isolated (`util::isolate`), and a run the curve keeps within the tolerance
/// proved by its Taylor model (`Taylored`) — the ball's meridian in a paraboloid cup that fits its
/// bottom, within the fourth power of the way from the pole it touches at, which neither the
/// polynomial's interval enclosures nor the general reading's two unknowns can part or exclude.
/// Each root kept where it lies on the bounded surface (a root of the conic past the span, or of
/// its mirror, is off it). `NoForm` for a meridian of higher degree or out of the frame's plane,
/// or a weight not positive.
fn conic_revolution(curve: &Curve,[t0,t1]: [f64;2],f: &super::geom::Frame,c: &Curve,surface: &Surface,
                    tol: Tol) -> Certified {
    let Curve::BSpline(sp) = c else { return Err(Uncertified::NoForm) };
    if sp.degree > 2 { return Err(Uncertified::NoForm) }
    let at = |t: f64| curve.point(t);
    let near = |t: f64| surface.implicit(at(t)).abs() <= tol.length();
    let mut out: Vec<(f64,bool)> = Vec::new();
    for w in spans(sp).windows(2) {
        let form = Revolved::of(f,|s: f64| sp.homogeneous(w[0]+(w[1]-w[0])*s)).ok_or(Uncertified::NoForm)?;
        let (c0,terms) = trig_along(curve,if form.even { 2 } else { 4 },&|p| form.at::<f64>(p).0);
        let trig = Trig {c0,terms:&terms};
        let gradient = |x: I3| Some(form.at(x).1);
        let g = Banded {f:crate::util::isolate::Written(trig),by:Taylored::new(trig,curve,&gradient,tol)};
        for r in crate::util::isolate::roots(&g,[t0,t1],tol.root()/curve.speed().max(part::NOUGHT),&near)? {
            if on_bounded(surface,at(r.at),tol.both()) { out.push((r.at,r.touch)) }
        }
    }
    out.sort_by(|x,y| x.0.total_cmp(&y.0));
    Ok(Meets::At(out))
}

/// A B-spline's knot spans: its domain's ends and the breaks between.
fn spans(sp: &super::nurbs::BSpline) -> Vec<f64> {
    let [k0,k1] = sp.domain();
    let mut knots = vec![k0];
    knots.extend(sp.breaks([k0,k1]));
    knots.push(k1);
    knots
}

/// **The algebraic form of a surface turned from a conic arc** (`conic_revolution`): in `frame`'s
/// coordinates `(x, y, z)`, `ρ² = x² + y²`, it is `P² − ρ² O²` with `P = A ρ² + C z² + E z + G`
/// and `O = B z + D` — or `P` alone where the arc is symmetric about the axis (`even`) — from the
/// arc's `F(r, z) = A r² + B r z + C z² + D r + E z + G`, `f` its `[A, B, C, D, E, G]`.
struct Revolved { frame: super::geom::Frame,even: bool,f: [f64;6] }

impl Revolved {
    /// The form of the surface turned from the conic arc `h` (homogeneous, `σ` over `[0, 1]`, in
    /// space) about `frame`'s axis; `None` where the arc is no quadratic arc in the frame's `xz`
    /// plane with positive weights.
    fn of(frame: &super::geom::Frame,h: impl Fn(f64) -> (V,f64)) -> Option<Revolved> {
        use super::plane2::{cross,sub};
        // each point homogeneous in the frame's `(r, z)`: `[r w, z w, w]`, its `y` nought
        let read = |s: f64| { let (x,w) = h(s); let l = frame.local(scale(x,1./w)); ([l[0]*w,l[2]*w,w],l) };
        let ((h0,l0),(hm,lm),(h2,l2)) = (read(0.),read(0.5),read(1.));
        let reach = [l0,lm,l2].iter().flatten().fold(0.,|m: f64,x| m.max(x.abs())).max(part::NOUGHT);
        if [l0,lm,l2].iter().any(|l| l[1].abs() > part::PART*reach) { return None }
        // the middle pole from the point halfway, `(P₀ + 2P₁ + P₂)/4`
        let h1: [f64;3] = std::array::from_fn(|i| 2.*hm[i]-0.5*(h0[i]+h2[i]));
        let [w0,w1,w2] = [h0[2],h1[2],h2[2]];
        if !(w0 > 0. && w1 > 0. && w2 > 0.) { return None }
        let [p0,p1,p2] = [h0,h1,h2].map(|p| [p[0]/p[2],p[1]/p[2]]);
        // a linear form `[r, z, 1]` vanishing on the line through `u` and `v` (`(u − q) × (v − q)`)
        let through = |u: [f64;2],v: [f64;2]| { let w = sub(v,u); [-w[1],w[0],cross(u,v)] };
        // the product of two linear forms, as `[A, B, C, D, E, G]`
        let times = |x: [f64;3],y: [f64;3]| [x[0]*y[0],x[0]*y[1]+x[1]*y[0],x[1]*y[1],
            x[0]*y[2]+x[2]*y[0],x[1]*y[2]+x[2]*y[1],x[2]*y[2]];
        let f: [f64;6] = if cross(sub(p1,p0),sub(p2,p0)).abs() <= part::ROUNDED*reach*reach {
            // the poles on one line: the arc is a stretch of it
            let l = through(p0,p2);
            [0.,0.,0.,l[0],l[1],l[2]]
        } else {
            let (x,y) = (times(through(p1,p2),through(p0,p1)),times(through(p2,p0),through(p2,p0)));
            std::array::from_fn(|i| 4.*w1*w1*x[i]-w0*w2*y[i])
        };
        // each coefficient weighed by the power of length it carries, the whole scaled to one
        let weighed = [f[0]*reach*reach,f[1]*reach*reach,f[2]*reach*reach,f[3]*reach,f[4]*reach,f[5]];
        let whole = weighed.iter().map(|x| x.abs()).sum::<f64>();
        if !(whole > 0.) || !whole.is_finite() { return None }
        let even = (weighed[1].abs()+weighed[3].abs())/whole <= part::PART;
        Some(Revolved {frame:*frame,even,f:f.map(|x| x/whole)})
    }
    /// The form and its gradient at `x`, written once over `Num`.
    fn at<T: Num>(&self,x: [T;3]) -> (T,[T;3]) {
        let k = |v: f64| T::of(v);
        let [a,b,c,d,e,g] = self.f;
        let q = local(&self.frame,x);
        let two = k(2.);
        let rho2 = q[0]*q[0]+q[1]*q[1];
        let p = k(a)*rho2+k(c)*q[2]*q[2]+k(e)*q[2]+k(g);
        let dp = [two*k(a)*q[0],two*k(a)*q[1],two*k(c)*q[2]+k(e)];
        let (v,grad) = if self.even { (p,dp) } else {
            let odd = k(b)*q[2]+k(d);
            let o2 = odd*odd;
            (p*p-rho2*o2,[two*p*dp[0]-two*q[0]*o2,two*p*dp[1]-two*q[1]*o2,two*p*dp[2]-two*rho2*odd*k(b)])
        };
        (v,global(&self.frame,grad))
    }
}

/// **A run along a conic proved by its polynomial's Taylor model** (`conic_revolution`,
/// `conic_algebraic`): the `Trig` the form is along the curve, over a stretch, enclosed about the
/// stretch's middle — `TAYLOR` terms read there, each term's rotated a quarter per order, and the
/// remainder bounded by `Σ k^TAYLOR (|a_k| + |b_k|)` (`rest`), which no derivative of that order
/// exceeds anywhere — held to the form's gradient over the curve's enclosure there (`gradient`,
/// `None` where it has none; `banded`). Where the form has a root of high order (the fourth power of
/// the way from it, a ball's meridian in the paraboloid that fits its bottom) its terms cancel, and
/// the formula read in intervals encloses each term's spread and not the sum's: this encloses the
/// sum. The last stretch's enclosure is held: a search asks it of a stretch twice, whether the run
/// is proved there (`within`) and then whether the stretch is off (`over`).
struct Taylored<'a> { trig: Trig<'a>,rest: f64,curve: &'a Curve,gradient: &'a dyn Fn(I3) -> Option<I3>,tol: Tol,
                      held: std::cell::Cell<Option<([u64;2],Iv)>> }

impl<'a> Taylored<'a> {
    fn new(trig: Trig<'a>,curve: &'a Curve,gradient: &'a dyn Fn(I3) -> Option<I3>,tol: Tol) -> Taylored<'a> {
        let rest = trig.terms.iter().enumerate().fold(Iv::point(0.),|acc,(i,&(x,y))| {
            acc+Iv::point(((i+1) as f64).dpowi(TAYLOR as i32))*(Iv::point(x.abs())+Iv::point(y.abs()))
        }).hi();
        Taylored {trig,rest,curve,gradient,tol,held:std::cell::Cell::new(None)}
    }
    /// The polynomial's value over `[a, b]`, enclosed by its Taylor model, the last one held.
    fn value(&self,a: f64,b: f64) -> Iv {
        let key = [a.to_bits(),b.to_bits()];
        if let Some((k,v)) = self.held.get() { if k == key { return v } }
        let v = self.model(a,b);
        self.held.set(Some((key,v)));
        v
    }
    /// The Taylor model over `[a, b]` (`value`).
    fn model(&self,a: f64,b: f64) -> Iv {
        let m = 0.5*(a+b);
        let h = Iv::new(a,b)-Iv::point(m);
        // each order's coefficient at the middle, `g⁽ʲ⁾(m) / j!`, the terms' sines read once
        let mut orders = [Iv::point(0.);TAYLOR];
        orders[0] = Iv::point(self.trig.c0);
        for (i,&(x,y)) in self.trig.terms.iter().enumerate() {
            let k = (i+1) as f64;
            let (s,c) = Num::sin_cos(Iv::point(m).times(k));
            let (x,y) = (Iv::point(x),Iv::point(y));
            let turns = [x*c+y*s,y*c-x*s];
            let mut scale = Iv::point(1.);
            for (j,o) in orders.iter_mut().enumerate() {
                if j > 0 { scale = scale*Iv::point(k)/Iv::point(j as f64); }
                let term = if j%4 < 2 { turns[j%2] } else { -turns[j%2] };
                *o = *o+term*scale;
            }
        }
        let (mut sum,mut power) = (Iv::point(0.),Iv::point(1.));
        for (j,o) in orders.iter().enumerate() {
            if j > 0 { power = power*h; }
            sum = sum+*o*power;
        }
        let fact: f64 = (1..=TAYLOR).map(|j| j as f64).product();
        let rest = (Iv::point(self.rest)*Iv::point((power*h).mag())/Iv::point(fact)).hi();
        sum+Iv::new(-rest,rest)
    }
}

impl Run for Taylored<'_> {
    fn within(&self,a: f64,b: f64) -> bool {
        let Some(g) = (self.gradient)(self.curve.enclose([[a,b]]).at) else { return false };
        banded(self.value(a,b),g,self.tol)
    }
    fn over(&self,a: f64,b: f64) -> Iv { self.value(a,b) }
}

/// **A B-spline curve against a plane** (#780 R2): its points' heights over the plane, weighed, are
/// a scalar B-spline (`BSpline::heights`), whose value and rate are enclosed over a stretch by de
/// Boor's algorithm in intervals (`enclose::scalar`), so its roots are isolated span by span
/// (`util::isolate`; a root at a knot both spans share `settled` reads once), a touch accepted
/// where the plane's distance is within `tol`. A non-rational curve's heights are its distances
/// from the plane, so a stretch whose heights are enclosed within half the tolerance is a run along
/// the plane (`Banded`, `HeightsWithin`), settled as one meeting: a contact curve running in the
/// plane of the tool's seam circle over a stretch (#880 Q1b, the leaning torus's rim, 185 roots a
/// hair apart) was halved past any search's boxes.
fn spline_plane(sp: &super::nurbs::BSpline,[t0,t1]: [f64;2],f: &super::geom::Frame,surface: &Surface,tol: Tol) -> Certified {
    // (a periodic spline's stretch past its seam or a turn on: read moved back onto its domain, its
    // roots moved on again; across its seam, on its own spline, `BSpline::on_domain`)
    if let Some((moved,shift)) = sp.on_domain([t0,t1]).filter(|_| sp.leaves([t0,t1])) {
        if sp.leaves(moved) { return spline_plane(&sp.segment([t0,t1]),[t0,t1],f,surface,tol) }
        return spline_plane(sp,moved,f,surface,tol).map(|m| match m {
            Meets::At(roots) => Meets::At(roots.into_iter().map(|(t,touch)| (t+shift,touch)).collect()),
            m => m,
        })
    }
    let h = sp.heights(f.z,f.o);
    let [lo,hi] = sp.domain();
    let (a,b) = (t0.max(lo),t1.min(hi));
    let mut cuts = vec![a];
    cuts.extend(sp.breaks([a,b]));
    cuts.push(b);
    let c = h.coefficients();
    let at = |t: f64| h.at(t);
    let value = |t: f64| crate::enclose::scalar(sp.degree,&sp.knots,c,[t,t],false).0;
    let slope = |a: f64,b: f64| crate::enclose::scalar(sp.degree,&sp.knots,c,[a,b],true).1;
    let band = |a: f64,b: f64| crate::enclose::scalar(sp.degree,&sp.knots,c,[a,b],false).0;
    let g = Banded {f:crate::util::isolate::Parts {at:&at,value:&value,slope:&slope},by:HeightsWithin {band:&band,tol,distance:sp.weights.is_none()}};
    let reach = sp.hull_length().max(part::NOUGHT)/(hi-lo).max(part::NOUGHT);
    let mut out = Vec::new();
    for w in cuts.windows(2) {
        let found = crate::util::isolate::roots(&g,[w[0],w[1]],tol.root()/reach,&|t| surface.implicit(sp.point(t)).abs() <= tol.length())?;
        out.extend(found.into_iter().map(|r| (r.at,r.touch)));
    }
    Ok(Meets::At(out))
}

/// Whether `curve` over `[t0, t1]` lies in `surface` to `tol`, read at its ends, middle and
/// quarters: a ruling of a hyperboloid, a helix a sheet carries.
fn lies_along(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> bool {
    (0..=4).all(|k| surface.implicit(curve.point(t0+(t1-t0)*k as f64/4.)).abs() <= tol.length())
}

/// Whether `p`, within the tolerance of a bounded surface's implicit, is on the surface itself
/// and not on its extension past its ends (a swept curve's runs on along its end tangents): its
/// foot read cold, as a place is (`Located::foot`).
fn on_bounded(surface: &Surface,p: V,reach: f64) -> bool {
    !surface.bounded() || distance(p,surface.point(surface.inverse_cold(p))) <= reach.max(part::PART*(1.+norm(p)))
}

/// **A line against a surface whose distance along it is a polynomial**, `c` its coefficients in
/// the line's parameter (lowest first) — a plane's linear, a cone's quadratic, a torus's quartic —
/// its roots isolated with the polynomial's own enclosures (`util::isolate::Poly`), a touch
/// accepted where the surface's distance there is within `tol`, and each kept where `keep` takes
/// its point (a cone's one sheet), over the stretch reached a tolerance past either end (what is
/// past an end, and roots a hair apart, `settled` reads).
fn line_poly(c: &[f64],p: V,d: V,[t0,t1]: [f64;2],surface: &Surface,tol: Tol,keep: &dyn Fn(V) -> bool) -> Certified {
    let at = |t: f64| add(p,scale(d,t));
    let speed = norm(d).max(part::NOUGHT);
    let slack = tol.length()/speed;
    let (lo,hi) = (t0-slack,t1+slack);
    let line = Curve::Line {p,d};
    let g = Banded {f:crate::util::isolate::Poly(c),by:Implicit::new(&line,surface,tol)};
    let found = crate::util::isolate::roots(&g,[lo,hi],tol.root()/speed,&|t| surface.implicit(at(t)).abs() <= tol.length())?;
    Ok(Meets::At(found.into_iter().filter(|r| keep(at(r.at))).map(|r| (r.at,r.touch)).collect()))
}

/// A line against a cone (`Surface::Cone`, its frame `f`, radius `r` at the origin, half-angle
/// `a`): `x² + y² − (r + z tan a)²` along it, a quadratic, on the one sheet the cone's parameters
/// reach (`r + z tan a ≥ 0`). **A generator of the double cone is read by its sheets**: the
/// quadratic, both sheets', is nought all along one, and no isolation proves anything of it — a
/// wedge's edge running out along the other sheet of a cone at a corner of the grown Meissner
/// body, its points a quarter of the body's side off the cone's own, was refused once the search
/// (and the general reading's after it) had read more boxes than any may. A stretch on the own
/// sheet lies along it; one past the apex on the other meets it nowhere, or at an end at the apex
/// (a touch); one through the apex is the general reading's.
fn line_cone(p: V,d: V,t: [f64;2],f: &super::geom::Frame,r: f64,a: f64,surface: &Surface,tol: Tol) -> Certified {
    let (sa,ca) = a.dsin_cos();
    if !(ca.abs() > part::ALIGNED) { return Err(Uncertified::NoForm) }
    let k = sa/ca;
    // at the line's ends and middle, the radius `r + z tan a` the own sheet has at the point's
    // height, and the distance from either sheet, `(ρ − |r + z tan a|) cos a`
    let read = [t[0],0.5*(t[0]+t[1]),t[1]].map(|s| { let x = f.local(add(p,scale(d,s))); (r+k*x[2],x[0].dhypot(x[1])) });
    if read.iter().all(|&(w,rho)| (rho-w.abs()).abs()*ca.abs() <= tol.length()) {
        let ends = [read[0].0,read[2].0];
        if ends.iter().all(|&w| w >= -tol.length()) { return Ok(Meets::Along) }
        if ends.iter().any(|&w| w > tol.length()) { return Err(Uncertified::NoForm) }
        return Ok(Meets::At((0..2).filter(|&i| ends[i] >= -tol.length()).map(|i| (t[i],true)).collect()))
    }
    let (q,e) = (f.local(p),f.dir_local(d));
    // (r + z k)² with z = q₂ + t e₂, and x² + y²
    let w = [r+k*q[2],k*e[2]];
    let c = [q[0]*q[0]+q[1]*q[1]-w[0]*w[0],2.*(q[0]*e[0]+q[1]*e[1])-2.*w[0]*w[1],e[0]*e[0]+e[1]*e[1]-w[1]*w[1]];
    line_poly(&c,p,d,t,surface,tol,&|x| r+k*f.local(x)[2] >= -tol.length())
}

/// A line against a torus about `f`'s axis, its tube's middle radius `big` and the tube's `r`:
/// `(|w|² + R² − r²)² − 4R² (x² + y²)` along it, a quartic. A line square to the axis meets the
/// circles the torus has at its height, `ρ = R ± √(r² − z²)`, each as a chord — and at the top or
/// the bottom of the tube, where they are one circle and the torus lies on one side of the line's
/// plane, only touches it. There the quartic is `(ρ² − R²)²`, its roots double, and a line tangent
/// to that circle (a slide's bottom edge ending on the half a sweep before it turned at the same
/// place) a quadruple root no isolation proves.
fn line_torus(p: V,d: V,t: [f64;2],f: &super::geom::Frame,big: f64,r: f64,surface: &Surface,tol: Tol) -> Certified {
    use crate::util::isolate::{poly_mul,poly_sum};
    let (q,e) = (f.local(p),f.dir_local(d));
    let speed = norm(d);
    // a line all but level is read neither way well: the general reading's
    if e[2].abs() > part::ROUNDED*speed && e[2].abs() < NO_FORM*speed { return Err(Uncertified::NoForm) }
    if e[2].abs() <= part::ROUNDED*speed {
        // (chords read in the axis's own frame: a chord's place along the line is the same there)
        let off = q[2].abs()-r;
        if off > tol.length() { return Ok(Meets::At(Vec::new())) }
        let band = off >= -tol.length();
        let h = if band { 0. } else { (r*r-q[2]*q[2]).sqrt() };
        let mut out = Vec::new();
        for rho in if band { vec![big] } else { vec![big+h,(big-h).abs()] } {
            if let Meets::At(found) = line_chord([q[0],q[1],0.],[e[0],e[1],0.],rho,tol) { out.extend(found.into_iter().map(|(t,touch)| (t,band || touch))) }
        }
        return Ok(Meets::At(out))
    }
    let sq = |i: usize| [q[i]*q[i],2.*q[i]*e[i],e[i]*e[i]];
    let (x,y,z) = (sq(0),sq(1),sq(2));
    let flat = poly_sum(&[(1.,&x),(1.,&y)]);
    let s = poly_sum(&[(1.,&flat),(1.,&z),(big*big-r*r,&[1.])]);
    let c = poly_sum(&[(1.,&poly_mul(&s,&s)),(-4.*big*big,&flat)]);
    line_poly(&c,p,d,t,surface,tol,&|_| true)
}

/// **A line against a surface of revolution whose meridian is a conic** (a rational B-spline of
/// degree two at most, `Surface::Revolution` about `f`'s axis: a hyperboloid a leaning edge turns
/// into, its meridian `closed::meridian_arc`'s), exactly: over each knot span the meridian's
/// homogeneous radius, height and weight `X, Z, W` are quadratics in the span's own parameter `σ`,
/// and the line's radius squared is `a t² + b t + c` at the height `z(t)`, linear in `t`. Where the
/// line climbs (`z' = D ≠ 0`) its parameter at the meridian's height is `t = N / (W D)`, `N = Z −
/// z₀ W`, and it meets the surface where the quartic `a N² + b D N W + c D² W² − D² X²` is nought,
/// its roots isolated (`util::isolate`); a level line meets the circles at the roots of `N`, each
/// a chord. `NoForm` for a meridian of higher degree. (A line lying in it, a hyperboloid's ruling,
/// `meets` has read as along it already.)
fn line_revolution(p: V,d: V,f: &super::geom::Frame,c: &Curve,surface: &Surface,tol: Tol) -> Certified {
    use crate::util::isolate::{poly_mul,poly_sum,poly};
    if let Some(m) = c.defined::<crate::turned::Turned>() { return line_turned(p,d,f,m,surface,tol) }
    let Curve::BSpline(sp) = c else { return Err(Uncertified::NoForm) };
    if sp.degree > 2 { return Err(Uncertified::NoForm) }
    let (q,e) = (f.local(p),f.dir_local(d));
    let speed = norm(d).max(part::NOUGHT);
    let (a,b,cc) = (e[0]*e[0]+e[1]*e[1],2.*(q[0]*e[0]+q[1]*e[1]),q[0]*q[0]+q[1]*q[1]);
    let dz = e[2];
    let knots = spans(sp);
    // a line all but level is read neither way well: the general reading's
    if dz.abs() > part::ROUNDED*speed && dz.abs() < NO_FORM*speed { return Err(Uncertified::NoForm) }
    let width = part::PARAM_NOUGHT;
    // a level line's direction and foot, square to the axis
    let (flat,from) = (f.dir([e[0],e[1],0.]),f.dir([q[0],q[1],0.]));
    let mut out: Vec<(f64,bool)> = Vec::new();
    for w in knots.windows(2) {
        // the span's homogeneous local radius, height and weight, each a quadratic in σ
        let h = |s: f64| { let (x,wt) = sp.homogeneous(w[0]+(w[1]-w[0])*s); let l = f.local(scale(x,1./wt)); [l[0]*wt,l[2]*wt,wt] };
        let (h0,hm,h1) = (h(0.),h(0.5),h(1.));
        let quad = |i: usize| [h0[i],-3.*h0[i]+4.*hm[i]-h1[i],2.*h0[i]-4.*hm[i]+2.*h1[i]];
        let (xx,zz,ww) = (quad(0),quad(1),quad(2));
        let n = poly_sum(&[(1.,&zz),(-q[2],&ww)]);
        if dz.abs() > part::ROUNDED*speed {
            let pp = poly_sum(&[(a,&poly_mul(&n,&n)),(b*dz,&poly_mul(&n,&ww)),(cc*dz*dz,&poly_mul(&ww,&ww)),(-dz*dz,&poly_mul(&xx,&xx))]);
            let t_of = |s: f64| poly(&n,s)/(poly(&ww,s)*dz);
            let at = |s: f64| add(p,scale(d,t_of(s)));
            for r in crate::util::isolate::roots(&crate::util::isolate::Poly(&pp),[0.,1.],width,&|s| surface.implicit(at(s)).abs() <= tol.length())? {
                out.push((t_of(r.at),r.touch));
            }
        } else {
            // a level line: the circles at its height, each met as a chord
            for r in crate::util::isolate::roots(&crate::util::isolate::Poly(&n),[0.,1.],width,&|_| false)? {
                let rho = poly(&xx,r.at)/poly(&ww,r.at);
                if let Meets::At(found) = line_chord(from,flat,rho.abs(),tol) { out.extend(found) }
            }
        }
    }
    Ok(Meets::At(out))
}

/// **A line against a surface of revolution whose meridian is a turned contact** (#780 C3,
/// `turned::Turned`: no conic, but a closed form in the face's slant `v` with its derivatives),
/// as `line_revolution` reads a conic's: the line's radius squared is `a t² + b t + c` at the
/// height `z(t) = z₀ + D t`, so where it climbs it meets the surface where
/// `G(v) = a N² + b D N + c D² − D² ρ(v)²`, `N = z(v) − z₀`, is nought, its parameter `N / D`
/// there; a level line meets the circles at the roots of `N`, each a chord. The roots are isolated
/// (`util::isolate::roots`) from `G` and `G'` enclosed over each stretch by the meridian's jets
/// read in outward-rounded intervals (`turned::Iv`): any meridian with bounded derivatives, not
/// only a polynomial one. `NoForm` where the surface's axis is not the meridian's.
fn line_turned(p: V,d: V,f: &super::geom::Frame,m: &crate::turned::Turned,surface: &Surface,tol: Tol) -> Certified {
    use crate::turned::Jet;
    let g = &m.frame;
    if m.posed { return Err(Uncertified::NoForm) }
    if norm(crate::util::space::cross(g.z,f.z)) > part::PARALLEL || norm(crate::util::space::cross(crate::util::space::sub(f.o,g.o),g.z)) > tol.length() {
        return Err(Uncertified::NoForm)
    }
    let (q,e) = (g.local(p),g.dir_local(d));
    let speed = norm(d).max(part::NOUGHT);
    let (a,b,cc) = (e[0]*e[0]+e[1]*e[1],2.*(q[0]*e[0]+q[1]*e[1]),q[0]*q[0]+q[1]*q[1]);
    let dz = e[2];
    // a line all but level is read neither way well: the general reading's
    if dz.abs() > part::ROUNDED*speed && dz.abs() < NO_FORM*speed { return Err(Uncertified::NoForm) }
    let [s0,s1] = m.span;
    let (s0,s1) = (s0.min(s1),s0.max(s1));
    let width = part::ROUNDED*(s1-s0).max(part::NOUGHT);
    let mut out: Vec<(f64,bool)> = Vec::new();
    if dz.abs() > part::ROUNDED*speed {
        // G of the meridian's jet, its radius read squared, in floats or in intervals
        fn big<T: crate::turned::Num>([r2,z]: [Jet<T>;2],(a,b,cc,dz,z0): (f64,f64,f64,f64,f64)) -> Jet<T> {
            let n = z-Jet::of(z0);
            (n*n).times(a)+n.times(b*dz)+Jet::of(cc*dz*dz)-r2.times(dz*dz)
        }
        let k = (a,b,cc,dz,q[2]);
        let jet = |s: f64| big(m.source.meridian2(Jet::at(s)),k);
        let t_of = |s: f64| (m.source.meridian2(Jet::at(s))[1].v-q[2])/dz;
        let at = |s: f64| add(p,scale(d,t_of(s)));
        let (jv,value) = (|s: f64| { let j = jet(s); (j.v,j.d) },|s: f64| big(m.source.meridian2(Jet::at(Iv::point(s))),k).v);
        let slope = |x: f64,y: f64| big(m.source.meridian2(Jet::at(Iv::new(x,y))),k).d;
        let g = crate::util::isolate::Parts {at:&jv,value:&value,slope:&slope};
        for r in crate::util::isolate::roots(&g,[s0,s1],width,&|s| surface.implicit(at(s)).abs() <= tol.length())? {
            out.push((t_of(r.at),r.touch));
        }
    } else {
        // a level line: the circles at its height, each met as a chord
        let (flat,from) = (g.dir([e[0],e[1],0.]),g.dir([q[0],q[1],0.]));
        let jet = |s: f64| m.source.meridian2(Jet::at(s))[1]-Jet::of(q[2]);
        let (jv,value) = (|s: f64| { let j = jet(s); (j.v,j.d) },|s: f64| m.source.meridian2(Jet::at(Iv::point(s)))[1].v-Iv::point(q[2]));
        let slope = |x: f64,y: f64| m.source.meridian2(Jet::at(Iv::new(x,y)))[1].d;
        let g = crate::util::isolate::Parts {at:&jv,value:&value,slope:&slope};
        for r in crate::util::isolate::roots(&g,[s0,s1],width,&|_| false)? {
            let rho = m.source.meridian(Jet::at(r.at))[0].v;
            if let Meets::At(found) = line_chord(from,flat,rho.abs(),tol) { out.extend(found) }
        }
    }
    Ok(Meets::At(out))
}

/// **A line against the cylinder a slid torus's contact sweeps** (#805, `slid::Slid` read as its
/// apparent contour, extruded along the slide): it meets the cylinder where the contour crosses the
/// plane holding the line and the slide (`Exact::crossings`, isolated with the contour's jets
/// bounded in outward intervals), its parameter there the line's at that point seen along the
/// slide. A line along the slide is a ruling or misses: `NoForm` where it stands within the
/// tolerance of the contour (`meets` has read a ruling as along it already), none where it stands
/// clear. `NoForm` for the contact itself, read as no contour.
fn line_slid(p: V,d: V,h: &crate::slid::Slid,surface: &Surface,tol: Tol) -> Certified {
    use crate::turned::Exact;
    use crate::util::space::{cross,sub};
    if !h.contour { return Err(Uncertified::NoForm) }
    let w = h.slide();
    let flat = |v: V| sub(v,scale(w,dot(v,w)));
    let e = flat(d);
    let ee = dot(e,e);
    if ee <= part::PARALLEL_SQUARED*dot(d,d) {
        let foot = h.d2(h.inverse(p)).0;
        return if norm(flat(sub(foot,p))) > tol.length() { Ok(Meets::At(Vec::new())) } else { Err(Uncertified::NoForm) }
    }
    // the line's parameter at the contour's point `x`, seen along the slide
    let t_of = |s: f64| dot(flat(sub(h.d2(s).0,p)),e)/ee;
    let found = h.crossings(p,cross(w,scale(e,1./ee.sqrt())),&|s| surface.implicit(add(p,scale(d,t_of(s)))).abs() <= tol.length())?;
    Ok(Meets::At(found.into_iter().map(|r| (t_of(r.at),r.touch)).collect()))
}

/// **`curve_surface` by the general reading alone** (`General`), whatever closed form the pair has,
/// settled as every reading is: what each closed form is held to and measured against (#777 M3's
/// fast paths, #814 P4).
pub fn curve_surface_searched(curve: &Curve,t: [f64;2],surface: &Surface,tol: f64) -> Meets {
    meets(&General,curve,t,surface,Tol::new(tol))
}

/// **The general reading** (#814 P2): where any curve meets any surface, its roots proved by the
/// Krawczyk operator over the two kinds' enclosures (`enclose`) — no bound written by hand for the
/// pair. A surface with an algebraic form (`algebraic`: a plane, a quadric, a torus) is read along
/// the curve, one unknown: `g(t) = F(C(t))`, its rate `∇F(C(t)) · C'(t)` enclosed over a stretch from
/// the curve's enclosure (`Implicit`), a touch accepted where the surface's distance is within
/// `tol`, each root kept where the surface's points are (a cone's one sheet). Any other is read as
/// the curve's point and the surface's equal, `C(t) = S(u, v)`, three unknowns over the curve's
/// stretch and the parameters the surface reaches (`Meeting`), a crossing a root the operator
/// certifies and a touch a root no box can part from its neighbours, its point on both to `tol`.
/// A stretch with no end is the curve's within the surface's own box where it is a line and the
/// surface is bounded, and refused otherwise; a search that proves nothing is refused, with its box.
fn general(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Result<(Meets,bool),Uncertified> {
    // (`Most` given up here is the answer, never the general reading's to try again: not `From`)
    let refuse = Uncertified::Gave;
    let Some([a,b]) = bounded_stretch(curve,[t0,t1],surface,tol) else { return Err(Uncertified::NoForm) };
    if !(b > a) { return Ok((Meets::At(Vec::new()),true)) }
    let whole = curve.enclose([[a,b]]);
    let proved = whole.proved;
    if degree(surface).is_some() {
        let g = Implicit::new(curve,surface,tol);
        let speed = norm(whole.d[0].map(|x| x.mag()));
        let speed = if speed.is_finite() { speed } else { curve.speed() };
        let found = crate::util::isolate::roots(&g,[a,b],tol.root()/speed.max(part::NOUGHT),&|t| surface.implicit(curve.point(t)).abs() <= tol.length())
            .map_err(refuse)?;
        return Ok((Meets::At(found.into_iter().filter(|r| kept(surface,tol,curve.point(r.at))).map(|r| (r.at,r.touch)).collect()),proved))
    }
    // a surface swept by a curve, against that curve: two unknowns
    if let Surface::Extrusion(f,c) | Surface::Revolution(f,c) = surface {
        let turned = matches!(surface,Surface::Revolution(..));
        // a line along an extrusion's way stays one point of its profile's plane: on the surface
        // all along (`along` has read it) or nowhere
        if let (false,&Curve::Line {d,..}) = (turned,curve) { if norm(crate::util::space::cross(d,f.z)) <= part::ROUNDED*norm(d) { return Ok((Meets::At(Vec::new()),true)) } }
        let Some([pu,pv]) = reach_of(surface,&whole) else { return Err(Uncertified::NoForm) };
        let sys = Profiled {curve,surface,profile:c,frame:*f,turned,range:[[a,b],if turned { pv } else { pu }],tol,runs:Default::default()};
        let reach = (0..5).map(|k| {
            let x = if k == 4 { [0.5;2] } else { [(k&1) as f64,((k>>1)&1) as f64] };
            let (_,j) = crate::util::isolate::System::at(&sys,x);
            (0..2).map(|c| j[0][c].abs()+j[1][c].abs()).fold(0.,f64::max)
        }).fold(0.,f64::max);
        let scale = if turned { 1.+distance(curve.point(a),f.o).max(distance(curve.point(b),f.o)) } else { 1. };
        let width = tol.bracket()*scale/reach.max(part::NOUGHT);
        let found = crate::util::isolate::solve::<2>(&sys,[[0.,1.];2],width,&|x| sys.near(x,tol)).map_err(refuse)?;
        // (proved over the whole stretch, which every box and every run read is within;
        // a run's ends are the tolerance's edge, no touches: `settled` reads the run as one meeting,
        // a crossing where the surface's side changes across it, as `past_flat_stretches`'s)
        let runs = sys.runs.borrow();
        let touches = |r: &crate::util::isolate::Point<2>| r.touch && !runs.iter().flatten().any(|&e| e == r.at[0]);
        return Ok((Meets::At(found.into_iter().map(|r| (sys.natural(0,r.at[0].clamp(0.,1.)),touches(&r))).collect()),proved && c.enclose([sys.range[1]]).proved))
    }
    let Some([pu,pv]) = reach_of(surface,&whole) else { return Err(Uncertified::NoForm) };
    // whether every box was read by proved enclosures, the curve's and the surface's
    let proved = std::cell::Cell::new(proved);
    // the meeting over one box of the surface's parameters, isolated and certified
    let over = |pu: [f64;2],pv: [f64;2],[a,b]: [f64;2]| -> Result<Vec<(f64,bool)>,Uncertified> {
        let sys = Meeting {curve,surface,range:[[a,b],pu,pv],tol,
            edge:LineEdge::new(curve),wall:surface.defined().and_then(LineWindow::new),proved:true.into(),read:true.into()};
        // the resolution a touch is read to: the tolerance over the farthest any unknown carries a
        // point across the box (read at its middle and corners)
        let reach = (0..9).map(|k| {
            let x = if k == 8 { [0.5;3] } else { [(k&1) as f64,((k>>1)&1) as f64,((k>>2)&1) as f64] };
            let (_,j) = crate::util::isolate::System::at(&sys,x);
            (0..3).map(|c| norm([j[0][c],j[1][c],j[2][c]])).fold(0.,f64::max)
        }).fold(0.,f64::max);
        let width = tol.bracket()/reach.max(part::NOUGHT);
        let near = |x: [f64;3]| { let (fx,_) = crate::util::isolate::System::at(&sys,x); norm(fx) <= tol.length() };
        let found = crate::util::isolate::solve_by::<3>(&Told(&sys),&sys,[[0.,1.];3],width,&near).map_err(refuse)?;
        // (a touch is what its boxes left undecided: measured where any of them was)
        if !sys.proved.get() || !sys.read.get() && found.iter().any(|r| r.touch) { proved.set(false) }
        Ok(found.into_iter().map(|r| (sys.natural(0,r.at[0].clamp(0.,1.)),r.touch)).collect())
    };
    // **a net read span by span**: its knot spans whose control points' box the curve can reach
    // (a span of a B-spline net lies in the hull of its poles), each isolated over its own
    // parameters — a fitted sheet of thousands of spans read whole encloses loosely and halves
    // deep, where the few a ray passes are each read in a handful of steps
    if let (Surface::BSpline(_,net),&Curve::Line {p,d}) = (surface,curve) {
        // A rational net is read so too once it has spans to choose among, whatever its poles come
        // to: a round's canal is three poles across and thirty to eighty along, and read whole was
        // halved down to its spans for every point asked of the solid. The single box is for a
        // small patch (a conic's few spans).
        if net.weights.is_none() || net_index(net).spans.len() > PATCH {
            // each span the line meets read whole, the line's stretch narrowed to the span's box,
            // so a crossing is read in the span holding it and never on the face of a box of the
            // search's own making. The box is grown by its own size (a flat span's is as thin as
            // it, and the line's stretch through it a hair beside the span's parameters: the
            // search's unknowns scaled a billion apart, it certifies nothing)
            let index = net_index(net);
            let mut boxes = Vec::new();
            index.tree.query(|bx| line_meets_box(p,d,[a,b],bx.lo.map(|x| x-tol.length()),bx.hi.map(|x| x+tol.length())),|i| boxes.push(i));
            boxes.sort();
            let mut found = Vec::new();
            for i in boxes {
                let bx = index.boxes[i];
                let grow = (0..3).map(|k| bx.hi[k]-bx.lo[k]).fold(tol.length(),f64::max);
                let Some(t) = line_in_box(p,d,[a,b],(bx.lo.map(|x| x-grow),bx.hi.map(|x| x+grow))) else { continue };
                // the span's parameters narrowed to where the line can reach it (`bezier_reach`)
                let Some([su,sv]) = bezier_reach(net,index.spans[i],p,d,tol) else { continue };
                let mut hits = over(su,sv,t)?;
                if net.weights.is_some() && hits.iter().any(|h| h.1) {
                    // A transverse root exactly on a knot can be read
                    // as a touch in both closed spans. Give the isolator
                    // room on both sides of that artificial boundary.
                    let pad = |[a,b]: [f64;2],span: [f64;2],[lo,hi]: [f64;2]| {
                        let step = (b-a)/8.;
                        [if a == span[0] { (a-step).max(lo) } else { a },
                         if b == span[1] { (b+step).min(hi) } else { b }]
                    };
                    let [u,v] = net.domain();
                    let [us,vs] = index.spans[i];
                    let (du,dv) = (pad(su,us,u),pad(sv,vs,v));
                    if du != su || dv != sv { hits = over(du,dv,t)? }
                }
                found.extend(hits);
            }
            // a crossing on the knot line two spans share is found by each (each box is read grown
            // past its sides): the two are one
            found.sort_by(|x,y| x.0.total_cmp(&y.0));
            let same = tol.length()/norm(d).max(part::NOUGHT);
            let mut merged: Vec<(f64,bool)> = Vec::with_capacity(found.len());
            for (t,touch) in found {
                match merged.last_mut() {
                    Some(last) if t-last.0 <= same => last.1 &= touch,
                    _ => merged.push((t,touch)),
                }
            }
            return Ok((Meets::At(merged),proved.get()))
        }
    }
    // **any other curve read once over the whole of the surface's parameters**, and against a net
    // where that reads past any search's boxes, **over the spans the curve can reach** (`reached`):
    // a circle along a quintic tube's rim, read over the whole net, may. The whole first: a curve
    // along a sheet across many spans is one run proved over the whole, which a box cutting the
    // run proves less readily, or not at all
    match (over(pu,pv,[a,b]),surface) {
        // (a rational net's spans boxed as a polynomial one's, `net_index`)
        (Err(Uncertified::Gave(GaveUp::Most)),Surface::BSpline(_,net)) =>
            Ok((Meets::At(reached(curve,[a,b],net,tol,&over)?),proved.get())),
        (found,_) => Ok((Meets::At(found?),proved.get())),
    }
}

/// The most spans of a rational net read as one box (`general`): a full turn's four each way.
const PATCH: usize = 16;

/// How many times `reached` halves a curve's stretch at most.
const CURVE_DEEPEST: usize = 6;

/// How far past its sides `reached` reads a span alone, as a fraction of its width each way: a root
/// on the knot line two spans share stands inside both, never on the face of either's box.
const SPAN_GROWN: f64 = 1e-3;

/// **Where a curve meets a net, read over the spans it can reach**: its stretch `[a, b]` halved
/// while its enclosure reaches a span's box (within `tol`, `net_index`) and is wider than the
/// narrowest it reaches, to `CURVE_DEEPEST` halvings, a piece reaching none dropped (the net lies in
/// its spans' boxes, so it meets nothing there); and the net read once by `over` over the hull of
/// the spans the pieces reach, the curve over their stretch.
fn reached(curve: &Curve,[a,b]: [f64;2],net: &std::sync::Arc<crate::nurbs::Net>,tol: Tol,
           over: &dyn Fn([f64;2],[f64;2],[f64;2]) -> Result<Vec<(f64,bool)>,Uncertified>) -> Result<Vec<(f64,bool)>,Uncertified> {
    use crate::util::bvh::Bounds;
    let index = net_index(net);
    let widest = |lo: V,hi: V| (0..3).map(|k| hi[k]-lo[k]).fold(0.,f64::max);
    let near = |lo: V,hi: V| Bounds {lo:lo.map(|x| x-tol.length()),hi:hi.map(|x| x+tol.length())};
    let (mut t,mut spans) = ([f64::INFINITY,f64::NEG_INFINITY],[[f64::INFINITY,f64::NEG_INFINITY];2]);
    let mut stack = vec![([a,b],0)];
    let mut pieces: Vec<([f64;2],[[f64;2];2],Vec<usize>)> = Vec::new();
    while let Some((s,depth)) = stack.pop() {
        let e = curve.enclose([s]).at;
        let (lo,hi): (V,V) = (e.map(|x| x.lo()),e.map(|x| x.hi()));
        if !lo.iter().chain(&hi).all(|x| x.is_finite()) { return Err(Uncertified::Gave(GaveUp::Most)) }
        let mut reached: Vec<usize> = Vec::new();
        index.tree.query_box(near(lo,hi),|i| reached.push(i));
        if reached.is_empty() { continue }
        let narrowest = reached.iter().map(|&i| widest(index.boxes[i].lo,index.boxes[i].hi)).fold(f64::INFINITY,f64::min);
        if widest(lo,hi) > narrowest.max(tol.length()) && depth < CURVE_DEEPEST {
            let m = 0.5*(s[0]+s[1]);
            stack.extend([([m,s[1]],depth+1),([s[0],m],depth+1)]);
            continue
        }
        let mut hull = [[f64::INFINITY,f64::NEG_INFINITY];2];
        for &i in &reached { for k in 0..2 { hull[k] = [hull[k][0].min(index.spans[i][k][0]),hull[k][1].max(index.spans[i][k][1])] } }
        pieces.push((s,hull,reached));
        t = [t[0].min(s[0]),t[1].max(s[1])];
        for k in 0..2 { spans[k] = [spans[k][0].min(hull[k][0]),spans[k][1].max(hull[k][1])] }
    }
    if !(t[0] <= t[1]) { return Ok(Vec::new()) }
    match over(spans[0],spans[1],t) {
        // (read piece by piece where the hull of every span reached is more than a search may
        // read: each piece over the hull of the spans it reaches, and where that is too, over each
        // span it reaches alone, grown by a thousandth of itself each way within the net; a root
        // two pieces or two spans share found by each and the two one)
        Err(Uncertified::Gave(GaveUp::Most)) => {
            pieces.sort_by(|x,y| x.0[0].total_cmp(&y.0[0]));
            let domain = net.domain();
            let mut found = Vec::new();
            for (s,hull,reached) in pieces {
                match over(hull[0],hull[1],s) {
                    Err(Uncertified::Gave(GaveUp::Most)) => for i in reached {
                        let b: [[f64;2];2] = std::array::from_fn(|k| {
                            let [lo,hi] = index.spans[i][k];
                            let g = SPAN_GROWN*(hi-lo);
                            [(lo-g).max(domain[k][0]),(hi+g).min(domain[k][1])]
                        });
                        found.extend(over(b[0],b[1],s)?)
                    },
                    r => found.extend(r?),
                }
            }
            found.sort_by(|x,y| x.0.total_cmp(&y.0));
            let speed = curve.speed().max(part::NOUGHT);
            let mut merged: Vec<(f64,bool)> = Vec::with_capacity(found.len());
            for (t,touch) in found {
                match merged.last_mut() {
                    Some(last) if (t-last.0)*speed <= tol.length() => last.1 &= touch,
                    _ => merged.push((t,touch)),
                }
            }
            Ok(merged)
        }
        found => found,
    }
}

/// Whether the line through `p` along `d` over `[a, b]` meets the box `lo`–`hi`.
fn line_meets_box(p: V,d: V,ab: [f64;2],lo: V,hi: V) -> bool { line_in_box(p,d,ab,(lo,hi)).is_some() }

/// How finely a span's Bézier patch is halved toward a line through it, as a part of the span each
/// way (`bezier_reach`), before what is left of it is isolated and certified.
const BEZIER_FINEST: f64 = 1./64.;

/// **Where in a span's parameters a line can meet it**: the span of `net` over `[su, sv]` as its
/// Bézier patch (each control point a blossom of the net at the span's ends, `blossom`), halved —
/// the longer way in its parameters, by de Casteljau — while its control points stand both sides of
/// each of two planes holding the line through `p` along `d` (within `tol`); a patch whose points do
/// not cannot meet it (the patch lies in their hull). Halving stops at `BEZIER_FINEST` of the span,
/// and what is left is given as one box: the hull of the pieces left, grown by a piece each way
/// within the span, so no crossing stands on a face of the halving's making. `None`: none is left.
fn bezier_reach(net: &crate::nurbs::Net,[su,sv]: [[f64;2];2],p: V,d: V,tol: Tol) -> Option<[[f64;2];2]> {
    let (du,dv) = (net.du,net.dv);
    let span = |knots: &[f64],deg: usize,n: usize,t: f64| (deg..n).rfind(|&k| knots[k] <= t && knots[k+1] > t).unwrap_or(deg);
    let (nu,nv) = (net.poles.len(),net.poles[0].len());
    let (k,l) = (span(&net.uknots,du,nu,su[0]),span(&net.vknots,dv,nv,sv[0]));
    // the patch: each row of the span's poles to its Bézier points along v, then each column along u
    // For a rational patch test the numerator of (S-p) instead.
    // Positive weights divided by their local maximum put the
    // denominator in (0,1], so every point within tol of a plane
    // through p still has numerator within tol of its zero plane.
    let weights = net.weights.as_ref();
    let max = weights.map(|w| w[k-du..=k].iter().flat_map(|r| &r[l-dv..=l]).copied().fold(0.,f64::max));
    let rows: Vec<Vec<V>> = (k-du..=k).map(|i| {
        let lifted;
        let row = if let (Some(w),Some(m)) = (weights,max) {
            lifted = (l-dv..=l).map(|j| scale(sub(net.poles[i][j],p),w[i][j]/m)).collect::<Vec<_>>();
            &lifted[..]
        } else { &net.poles[i][l-dv..=l] };
        (0..=dv).map(|j| blossom(&net.vknots,row,l,dv,sv,j)).collect()
    }).collect();
    let p = if weights.is_some() { [0.;3] } else { p };
    let patch: Vec<Vec<V>> = (0..=du).map(|i| (0..=dv).map(|j| {
        let col: Vec<V> = rows.iter().map(|r| r[j]).collect();
        blossom(&net.uknots,&col,k,du,su,i)
    }).collect()).collect();
    let d = scale(d,1./norm(d).max(part::NOUGHT));
    let (n1,n2) = crate::util::space::across(d);
    let straddles = |pts: &[Vec<V>]| {
        let (mut a1,mut b1,mut a2,mut b2) = (f64::INFINITY,f64::NEG_INFINITY,f64::INFINITY,f64::NEG_INFINITY);
        for q in pts.iter().flatten() {
            let r = crate::util::space::sub(*q,p);
            let (x,y) = (dot(r,n1),dot(r,n2));
            a1 = a1.min(x); b1 = b1.max(x); a2 = a2.min(y); b2 = b2.max(y);
        }
        a1 <= tol.length() && b1 >= -tol.length() && a2 <= tol.length() && b2 >= -tol.length()
    };
    let mut out: Option<[[f64;2];2]> = None;
    let mut stack = vec![(patch,su,sv)];
    while let Some((pts,bu,bv)) = stack.pop() {
        if !straddles(&pts) { continue }
        // (a side with no number between its ends is as fine as it goes: a span between two knots a
        // rounding apart, halved for ever otherwise)
        let part = |[a,b]: [f64;2],[s,e]: [f64;2]| { let m = 0.5*(a+b); if a < m && m < b { (b-a)/(e-s) } else { 0. } };
        let (wu,wv) = (part(bu,su),part(bv,sv));
        if wu <= BEZIER_FINEST && wv <= BEZIER_FINEST {
            let (gu,gv) = (bu[1]-bu[0],bv[1]-bv[0]);
            let grown = [[(bu[0]-gu).max(su[0]),(bu[1]+gu).min(su[1])],[(bv[0]-gv).max(sv[0]),(bv[1]+gv).min(sv[1])]];
            out = Some(match out {
                None => grown,
                Some([[u0,u1],[v0,v1]]) => [[u0.min(grown[0][0]),u1.max(grown[0][1])],[v0.min(grown[1][0]),v1.max(grown[1][1])]],
            });
            continue
        }
        if wu >= wv {
            // halve along u: each column of control points split by de Casteljau
            let (mut lo,mut hi) = (vec![vec![[0.;3];dv+1];du+1],vec![vec![[0.;3];dv+1];du+1]);
            for j in 0..=dv {
                let (a,b) = casteljau(&pts.iter().map(|r| r[j]).collect::<Vec<_>>());
                for i in 0..=du { lo[i][j] = a[i]; hi[i][j] = b[i] }
            }
            let m = 0.5*(bu[0]+bu[1]);
            stack.push((lo,[bu[0],m],bv));
            stack.push((hi,[m,bu[1]],bv));
        } else {
            let (mut lo,mut hi) = (Vec::with_capacity(du+1),Vec::with_capacity(du+1));
            for r in &pts { let (a,b) = casteljau(r); lo.push(a); hi.push(b) }
            let m = 0.5*(bv[0]+bv[1]);
            stack.push((lo,bu,[bv[0],m]));
            stack.push((hi,bu,[m,bv[1]]));
        }
    }
    out
}

/// A Bézier curve's control points split at its middle: the two halves' (de Casteljau).
fn casteljau(pts: &[V]) -> (Vec<V>,Vec<V>) {
    let n = pts.len();
    let mut work = pts.to_vec();
    let (mut lo,mut hi) = (vec![work[0]],vec![work[n-1]]);
    for r in 1..n {
        for m in 0..n-r { work[m] = std::array::from_fn(|c| 0.5*(work[m][c]+work[m+1][c])) }
        lo.push(work[0]);
        hi.push(work[n-1-r]);
    }
    hi.reverse();
    (lo,hi)
}


/// A surface's algebraic form and its gradient at `x` (`algebraic`'s, in its frame's coordinates,
/// the gradient carried back to space), written once over `Num`: read in floats, or in intervals
/// over a box. `None` for a surface with none.
fn form<T: Num>(surface: &Surface,x: [T;3]) -> Option<(T,[T;3])> {
    let f = surface.frame();
    let c = |v: f64| T::of(v);
    let q = local(&f,x);
    let two = c(2.);
    let (value,g): (T,[T;3]) = match *surface {
        Surface::Plane(_) => (q[2],[c(0.),c(0.),c(1.)]),
        Surface::Cylinder(_,r) => (q[0]*q[0]+q[1]*q[1]-c(r*r),[two*q[0],two*q[1],c(0.)]),
        Surface::Sphere(_,r) => (q[0]*q[0]+q[1]*q[1]+q[2]*q[2]-c(r*r),[two*q[0],two*q[1],two*q[2]]),
        Surface::Cone(_,r,a) => {
            let (sa,ca) = a.dsin_cos();
            if !(ca.abs() > part::ALIGNED) { return None }
            let k = sa/ca;
            let w = c(r)+q[2]*c(k);
            (q[0]*q[0]+q[1]*q[1]-w*w,[two*q[0],two*q[1],-(two*w*c(k))])
        }
        Surface::Torus(_,big,r) => {
            let (big,r) = (big.abs(),r.abs());
            let flat = q[0]*q[0]+q[1]*q[1];
            let s = flat+q[2]*q[2]+c(big*big-r*r);
            let four = c(4.);
            let k = four*s-c(8.*big*big);
            (s*s-four*c(big*big)*flat,[k*q[0],k*q[1],four*s*q[2]])
        }
        _ => return None,
    };
    Some((value,global(&f,g)))
}

/// A point's coordinates in frame `f`, written over `Num`.
fn local<T: Num>(f: &super::geom::Frame,x: [T;3]) -> [T;3] {
    let c = |v: f64| T::of(v);
    let d: [T;3] = std::array::from_fn(|i| x[i]-c(f.o[i]));
    let along = |e: V| d[0]*c(e[0])+d[1]*c(e[1])+d[2]*c(e[2]);
    [along(f.x),along(f.y),along(f.z)]
}

/// A gradient read in frame `f` carried back to space, written over `Num`.
fn global<T: Num>(f: &super::geom::Frame,g: [T;3]) -> [T;3] {
    let c = |v: f64| T::of(v);
    std::array::from_fn(|i| g[0]*c(f.x[i])+g[1]*c(f.y[i])+g[2]*c(f.z[i]))
}

/// **A surface's algebraic form along a curve** (`general`'s one unknown): `F(C(t))` and its rate,
/// enclosed from the curve's enclosure (`enclose`) and the form read in intervals (`form`).
struct Implicit<'a> { curve: &'a Curve,surface: &'a Surface,tol: Tol,held: std::cell::Cell<Option<([u64;2],crate::enclose::Patch<1>)>> }

impl<'a> Implicit<'a> {
    fn new(curve: &'a Curve,surface: &'a Surface,tol: Tol) -> Implicit<'a> { Implicit {curve,surface,tol,held:std::cell::Cell::new(None)} }
    /// The curve's enclosure over `[a, b]`, the last one held (a stretch's run test and its slope
    /// read the same one).
    fn enclosed(&self,a: f64,b: f64) -> crate::enclose::Patch<1> {
        let key = [a.to_bits(),b.to_bits()];
        if let Some((k,e)) = self.held.get() { if k == key { return e } }
        let e = self.curve.enclose([[a,b]]);
        self.held.set(Some((key,e)));
        e
    }
    /// Within the tolerance all along `[a, b]`, as `within` reads it, the form there enclosed from
    /// its value at the middle and its rate across: beside the surface the rate is all but nought,
    /// where the form over the curve's box moves by its gradient times the box.
    fn across(&self,a: f64,b: f64) -> bool {
        use crate::util::isolate::Function;
        let m = 0.5*(a+b);
        let Some((_,g)) = form(self.surface,self.enclosed(a,b).at) else { return false };
        banded(self.value(m)+self.slope(a,b)*(Iv::new(a,b)-Iv::point(m)),g,self.tol)
    }
}

impl Run for Implicit<'_> {
    fn within(&self,a: f64,b: f64) -> bool { crate::util::isolate::Function::within(self,a,b) }
}

impl crate::util::isolate::Function for Implicit<'_> {
    fn at(&self,t: f64) -> (f64,f64) {
        let (x,d) = self.curve.d1(t);
        form(self.surface,x).map_or((f64::NAN,f64::NAN),|(f,g)| (f,dot(g,d)))
    }
    fn value(&self,t: f64) -> Iv { form(self.surface,self.curve.place([[t,t]])).map_or(Iv::ANY,|(f,_)| f) }
    fn slope(&self,a: f64,b: f64) -> Iv {
        let e = self.enclosed(a,b);
        form(self.surface,e.at).map_or(Iv::ANY,|(_,g)| crate::enclose::dot3(g,e.d[0]))
    }
    /// Within the tolerance all along: the form over the curve's enclosure within half the
    /// tolerance times the least its gradient's length can be there (to first order, the surface's
    /// distance).
    fn within(&self,a: f64,b: f64) -> bool {
        let e = self.enclosed(a,b);
        let Some((f,g)) = form(self.surface,e.at) else { return false };
        banded(f,g,self.tol)
    }
}

/// **Whether a form enclosed as `f` over a stretch, its gradient as `g`, is within `tol` of nought
/// there**: within half the tolerance times the least the gradient's length can be (to first order,
/// the surface's distance) — the one rule a run along an algebraic surface is proved by
/// (`Implicit`, `Taylored`).
fn banded(f: Iv,g: [Iv;3],tol: Tol) -> bool {
    let least = |x: Iv| if x.has_zero() { 0. } else { x.lo().abs().min(x.hi().abs()) };
    let grad = g.iter().map(|&x| least(x)*least(x)).sum::<f64>().sqrt();
    f.mag() <= tol.half()*grad*(1.-part::PART)
}

/// **A curve's point and a surface's equal** (`general`'s three unknowns): `C(t) − S(u, v)` over
/// the stretches `range` (the curve's, then the surface's), each unknown read from nought to one
/// across its own, the Jacobian `[C', −S_u, −S_v]` scaled by them, enclosed from the two kinds'
/// enclosures (`enclose`).
struct Meeting<'a> {
    curve: &'a Curve,surface: &'a Surface,range: [[f64;2];3],tol: Tol,
    edge: Option<LineEdge<'a>>,wall: Option<LineWindow<'a>>,
    /// Whether every box decided was decided by proved enclosures (`Told`), and whether every
    /// enclosure read since a box was begun was one.
    proved: std::cell::Cell<bool>,read: std::cell::Cell<bool>,
}

/// Same restrictions as Rim::enclose and Rail::enclose, keeping
/// station enclosures through a search on this one curve.
enum LineEdge<'a> {
    Rim(LineWindow<'a>,f64),
    Rail(LineWindow<'a>,f64),
}

impl<'a> LineEdge<'a> {
    fn new(curve: &'a Curve) -> Option<Self> {
        if let Some(r) = curve.defined::<crate::family::Rim>() {
            return Some(Self::Rim(LineWindow::new(&r.sheet)?,r.s))
        }
        let r = curve.defined::<crate::family::Rail>()?;
        Some(Self::Rail(LineWindow::new(&r.sheet)?,r.u))
    }

    fn over(&self,t: [f64;2]) -> Patch<1> {
        let (p,k) = match *self {
            Self::Rim(ref w,s) => (w.over([t,[s,s]]),0),
            Self::Rail(ref w,u) => (w.over([[u,u],t]),1),
        };
        Patch {at:p.at,d:[p.d[k]],proved:p.proved}
    }
}

/// Unknown `k`'s own parameter at `x` across its stretch of `range` (a search reads each unknown
/// from nought to one: `Meeting`'s, `Profiled`'s).
fn natural<const N: usize>(range: &[[f64;2];N],k: usize,x: f64) -> f64 { let [a,b] = range[k]; a+x*(b-a) }

/// The parameters a box of the unknowns reaches across `range`, outward.
fn natural_box<const N: usize>(range: &[[f64;2];N],bx: &[[f64;2];N]) -> [[f64;2];N] {
    std::array::from_fn(|k| {
        let [a,b] = range[k];
        let x = Iv::point(a)+Iv::new(bx[k][0],bx[k][1])*(Iv::point(b)-Iv::point(a));
        [x.lo().max(a.min(b)),x.hi().min(a.max(b))]
    })
}

/// Each unknown's stretch's length across `range`, enclosed.
fn widths<const N: usize>(range: &[[f64;2];N]) -> [Iv;N] { std::array::from_fn(|k| Iv::point(range[k][1])-Iv::point(range[k][0])) }

/// **The default test, telling what it decided a box by**: a box dropped, or certified, on an
/// enclosure that is not proved (`Patch::proved`: a contact's wall where its root is not isolated)
/// leaves the search measured; one it left undecided, and so halved, does not.
struct Told<'a,'b>(&'a Meeting<'b>);

impl crate::util::isolate::Test<3> for Told<'_,'_> {
    fn read(&self,sys: &dyn crate::util::isolate::System<3>,bx: &[[f64;2];3]) -> crate::util::isolate::Verdict<3> {
        use crate::util::isolate::{Krawczyk,Verdict};
        let before = self.0.read.replace(true);
        let told = Krawczyk.read(sys,bx);
        if !matches!(told,Verdict::Unsure) && !self.0.read.get() { self.0.proved.set(false) }
        self.0.read.set(before && self.0.read.get());
        told
    }
    fn settle(&self,sys: &dyn crate::util::isolate::System<3>,within: [[f64;2];3]) -> Option<[f64;3]> { crate::util::isolate::Krawczyk.settle(sys,within) }
}

impl Meeting<'_> {
    fn enclosures(&self,[t,u,v]: [[f64;2];3]) -> (Patch<1>,Patch<2>) {
        let c = self.edge.as_ref().map_or_else(||self.curve.enclose([t]),|e|e.over(t));
        let s = self.wall.as_ref().map_or_else(||self.surface.enclose([u,v]),|w|w.over([u,v]));
        if !(c.proved && s.proved) { self.read.set(false) }
        (c,s)
    }

    fn natural(&self,k: usize,x: f64) -> f64 { natural(&self.range,k,x) }
    /// The feet of `p` on the surface from `uv`, by Gauss–Newton held to the surface's stretches,
    /// and how far it stands off there.
    fn foot(&self,p: V,mut uv: [f64;2]) -> ([f64;2],f64) {
        use crate::util::space::sub;
        let r = [self.range[1],self.range[2]];
        for _ in 0..12 {
            let (s,su,sv) = self.surface.d1(uv);
            let e = sub(p,s);
            let (a,b,c) = (dot(su,su),dot(su,sv),dot(sv,sv));
            let (g0,g1) = (dot(e,su),dot(e,sv));
            let det = a*c-b*b;
            if !(det.abs() > part::NOUGHT) { break }
            let step = [(c*g0-b*g1)/det,(a*g1-b*g0)/det];
            let next = [(uv[0]+step[0]).clamp(r[0][0].min(r[0][1]),r[0][0].max(r[0][1])),(uv[1]+step[1]).clamp(r[1][0].min(r[1][1]),r[1][0].max(r[1][1]))];
            let moved = (next[0]-uv[0]).abs()+(next[1]-uv[1]).abs();
            uv = next;
            if moved <= part::SETTLED*(1.+uv[0].abs()+uv[1].abs()) { break }
        }
        (uv,distance(self.surface.point(uv),p))
    }
    /// Whether the curve over `[ta, tb]` keeps within the tolerance of the surface along the
    /// straight path of its parameters from `fa` to `fb`, proved in intervals.
    fn piece(&self,[ta,tb]: [f64;2],fa: [f64;2],fb: [f64;2]) -> bool {
        use crate::enclose::{add3,scale3,sub3};
        let (lo,hi) = (ta.min(tb),ta.max(tb));
        let span = Iv::point(tb)-Iv::point(ta);
        let rate = [Iv::point(fb[0])-Iv::point(fa[0]),Iv::point(fb[1])-Iv::point(fa[1])].map(|d| d/span);
        let at = |t: Iv| [Iv::point(fa[0])+rate[0]*(t-Iv::point(ta)),Iv::point(fa[1])+rate[1]*(t-Iv::point(ta))];
        let mid = 0.5*(lo+hi);
        let pm = at(Iv::point(mid));
        let (Some(um),Some(vm)) = (pm[0].bounds(),pm[1].bounds()) else { return false };
        let value = sub3(self.curve.place([[mid,mid]]),self.surface.place([um,vm]));
        let all = at(Iv::new(lo,hi));
        let (Some(ua),Some(va)) = (all[0].bounds(),all[1].bounds()) else { return false };
        let (c,s) = (self.curve.enclose([[lo,hi]]),self.surface.enclose([ua,va]));
        let slope = sub3(c.d[0],add3(scale3(s.d[0],rate[0]),scale3(s.d[1],rate[1])));
        let half = Iv::new(lo,hi)-Iv::point(mid);
        let g: [Iv;3] = std::array::from_fn(|i| value[i]+slope[i]*half);
        let bound = self.tol.length()/3f64.sqrt();
        g.iter().all(|x| x.mag() <= bound)
    }
    /// How short a piece of the curve about `t` is read: as fine as the search reads, the
    /// tolerance's hundredth over the curve's speed.
    fn resolution(&self,t: f64) -> f64 {
        let [t0,t1] = self.range[0];
        (self.tol.bracket()/norm(self.curve.d1(t).1).max(part::NOUGHT)).max(part::SETTLED*(t1-t0).abs().max(part::NOUGHT))
    }
    /// How far the curve is proved to run along the surface from `t`, its foot there `foot`, the way
    /// `way` goes, in no more pieces than one walk is given: where it ends, and its foot there.
    fn walked(&self,t: f64,foot: [f64;2],way: f64,resolution: f64) -> (f64,[f64;2]) {
        let [t0,t1] = self.range[0];
        let (lo,hi) = (t0.min(t1),t0.max(t1));
        let (mut at,mut foot) = (t,foot);
        let mut step = part::FINE*(hi-lo);
        let mut pieces = 0;
        loop {
            let next = (at+way*step).clamp(lo,hi);
            if next == at || pieces > WALK { return (at,foot) }
            let (fb,off) = self.foot(self.curve.point(next),foot);
            if off <= self.tol.length() && self.piece([at,next],foot,fb) {
                at = next;
                foot = fb;
                pieces += 1;
                step *= 2.;
            } else {
                step *= 0.5;
                if step < resolution { return (at,foot) }
            }
        }
    }
    /// `run`, the stretch in the search's own unknowns.
    fn along_run(&self,x: [f64;3]) -> Option<[f64;2]> {
        let [t0,t1] = self.range[0];
        let t = self.natural(0,x[0]);
        let f0 = [self.natural(1,x[1]),self.natural(2,x[2])];
        let resolution = self.resolution(t);
        let (a,b) = (self.walked(t,f0,-1.,resolution).0,self.walked(t,f0,1.,resolution).0);
        if !(b > a) { return None }
        let x = |s: f64| (s-t0)/(t1-t0);
        let (xa,xb) = (x(a),x(b));
        Some([xa.min(xb),xa.max(xb)])
    }
}

impl crate::util::isolate::System<3> for Meeting<'_> {
    fn at(&self,x: [f64;3]) -> ([f64;3],[[f64;3];3]) {
        let (t,u,v) = (self.natural(0,x[0]),self.natural(1,x[1]),self.natural(2,x[2]));
        let (q,dq) = self.curve.d1(t);
        let (s,su,sv) = self.surface.d1([u,v]);
        let w: [f64;3] = std::array::from_fn(|k| self.range[k][1]-self.range[k][0]);
        (std::array::from_fn(|i| q[i]-s[i]),std::array::from_fn(|i| [dq[i]*w[0],-su[i]*w[1],-sv[i]*w[2]]))
    }
    fn value(&self,x: [f64;3]) -> [Iv;3] {
        let n = natural_box(&self.range,&x.map(|y| [y,y]));
        let [t,u,v] = n;
        let c = self.edge.as_ref().map_or_else(||self.curve.place([t]),|e|e.over(t).at);
        let s = self.wall.as_ref().map_or_else(||self.surface.place([u,v]),|w|w.over([u,v]).at);
        crate::enclose::sub3(c,s)
    }
    fn over(&self,bx: &[[f64;2];3]) -> ([Iv;3],[[Iv;3];3]) {
        let n = natural_box(&self.range,bx);
        let (c,s) = self.enclosures(n);
        let w = widths(&self.range);
        (crate::enclose::sub3(c.at,s.at),std::array::from_fn(|i| [c.d[0][i]*w[0],-(s.d[0][i]*w[1]),-(s.d[1][i]*w[2])]))
    }
    /// **A run of the curve along the surface through `x`** (#814: what no box can part): from `x`,
    /// each way, the curve read piece by piece against the surface along a straight path of its
    /// parameters between the feet of the piece's ends — each found by Gauss–Newton — and `C(t) −
    /// S(path(t))` proved within the tolerance over the piece in intervals: its value at the
    /// piece's middle and its rate `C' − S_u u' − S_v v'` over the piece (the two tangents cancel
    /// along the run, so a piece may be long). Pieces doubled while each is proved, halved where one
    /// is not, the run ending where a piece no wider than the search's resolution is not, or the
    /// stretch ends. `None` where no piece is proved.
    fn run(&self,x: [f64;3]) -> Option<[f64;2]> { self.along_run(x) }
    /// **A curve off a sheet's offset by its distance from the sheet** (`Surface::Offset`, `S + d
    /// N`): where the curve meets it, `C − S = d N`, so `|C − S|² = d²` at the same parameters — a
    /// box over which that misses holds no meeting. The offset's own enclosure is the sheet's point
    /// within `|d|` where the sheet's normal is not bounded (`enclose::offset_enclosed`), so beside a
    /// pole, where an ellipsoid's net collapses, a curve on the sheet (its seam, running into the
    /// pole) is told off its offset only by this.
    fn excluded(&self,bx: &[[f64;2];3]) -> bool {
        let Surface::Offset(_,net,d) = self.surface else { return false };
        let n = natural_box(&self.range,bx);
        let Some(uv) = crate::enclose::net_box(net,[n[1],n[2]]) else { return false };
        use crate::enclose::{dot3,sub3};
        let gap = sub3(self.curve.place([n[0]]),net.place(uv));
        !(dot3(gap,gap)-Iv::point(d*d)).has_zero()
    }
    /// The surface's normal at the box's middle, and two tangents: what a curve all but tangent to
    /// it is told off it along.
    fn frame(&self,x: [f64;3]) -> Option<[[f64;3];3]> {
        use crate::util::space::{cross,normalised};
        let (_,su,sv) = self.surface.d1([self.natural(1,x[1]),self.natural(2,x[2])]);
        let n = normalised(cross(su,sv))?;
        let e1 = normalised(su)?;
        Some([n,e1,cross(n,e1)])
    }
}

/// **A curve against a surface swept by a curve** (`general`'s two unknowns): an extrusion's
/// profile `P(s)` along its way — the curve's point and the profile's equal seen along the way,
/// `[q₀ − p₀, q₁ − p₁]` in the frame — or a revolution's meridian `M(s)` about its axis — the curve's
/// point at the meridian's height and radius, `[q₀² + q₁² − (m₀² + m₁²), q₂ − m₂]`, squared so no
/// root is read and the axis is no singularity — each unknown read from nought to one across its
/// stretch (`range`: the curve's, then the profile's), enclosed from the two curves' enclosures.
struct Profiled<'a> { curve: &'a Curve,surface: &'a Surface,profile: &'a Curve,frame: super::geom::Frame,turned: bool,range: [[f64;2];2],tol: Tol,
    /// The runs proved so far (`run`).
    runs: std::cell::RefCell<Vec<[f64;2]>> }

impl Profiled<'_> {
    fn natural(&self,k: usize,x: f64) -> f64 { natural(&self.range,k,x) }
    /// `G` and its Jacobian from the two curves' points and rates in the frame, `w` the stretches'
    /// lengths: written once over `Num`.
    fn of<T: Num>(&self,q: [T;3],dq: [T;3],m: [T;3],dm: [T;3],w: [T;2]) -> ([T;2],[[T;2];2]) {
        if self.turned {
            let two = T::of(2.);
            ([q[0]*q[0]+q[1]*q[1]-(m[0]*m[0]+m[1]*m[1]),q[2]-m[2]],
             [[two*(q[0]*dq[0]+q[1]*dq[1])*w[0],-(two*(m[0]*dm[0]+m[1]*dm[1])*w[1])],[dq[2]*w[0],-(dm[2]*w[1])]])
        } else {
            ([q[0]-m[0],q[1]-m[1]],[[dq[0]*w[0],-(dm[0]*w[1])],[dq[1]*w[0],-(dm[1]*w[1])]])
        }
    }
    /// Whether the curve's point at `x` is within `tol` of the surface's there.
    fn near(&self,x: [f64;2],tol: Tol) -> bool {
        let f = &self.frame;
        let (q,m) = (f.local(self.curve.point(self.natural(0,x[0]))),f.local(self.profile.point(self.natural(1,x[1]))));
        use crate::util::fmath::Det;
        if self.turned { (q[0].dhypot(q[1])-m[0].dhypot(m[1])).abs().max((q[2]-m[2]).abs()) <= tol.length() }
        else { (q[0]-m[0]).dhypot(q[1]-m[1]) <= tol.length() }
    }
}

impl crate::util::isolate::System<2> for Profiled<'_> {
    fn at(&self,x: [f64;2]) -> ([f64;2],[[f64;2];2]) {
        let f = &self.frame;
        let ((q,dq),(m,dm)) = (self.curve.d1(self.natural(0,x[0])),self.profile.d1(self.natural(1,x[1])));
        let w = [self.range[0][1]-self.range[0][0],self.range[1][1]-self.range[1][0]];
        self.of(f.local(q),f.dir_local(dq),f.local(m),f.dir_local(dm),w)
    }
    fn value(&self,x: [f64;2]) -> [Iv;2] {
        let n = natural_box(&self.range,&x.map(|y| [y,y]));
        let (c,p) = (self.curve.enclose([n[0]]),self.profile.enclose([n[1]]));
        let f = &self.frame;
        let one = Iv::point(1.);
        self.of(crate::enclose::frame_local(f,c.at),crate::enclose::frame_dir_local(f,c.d[0]),
            crate::enclose::frame_local(f,p.at),crate::enclose::frame_dir_local(f,p.d[0]),[one,one]).0
    }
    fn over(&self,bx: &[[f64;2];2]) -> ([Iv;2],[[Iv;2];2]) {
        let n = natural_box(&self.range,bx);
        let (c,p) = (self.curve.enclose([n[0]]),self.profile.enclose([n[1]]));
        let f = &self.frame;
        let w = widths(&self.range);
        self.of(crate::enclose::frame_local(f,c.at),crate::enclose::frame_dir_local(f,c.d[0]),
            crate::enclose::frame_local(f,p.at),crate::enclose::frame_dir_local(f,p.d[0]),w)
    }
    /// The profile's normal at the box's middle, in the equations' own plane, and its tangent: what a
    /// curve all but tangent to the surface is told off it along.
    fn frame(&self,x: [f64;2]) -> Option<[[f64;2];2]> {
        use crate::util::fmath::Det;
        let j = self.at(x).1;
        let t = [j[0][1],j[1][1]];
        let l = t[0].dhypot(t[1]);
        (l > 0.).then(|| [[-t[1]/l,t[0]/l],[t[0]/l,t[1]/l]])
    }
    /// **A run of the curve along the surface through `x`** (`Meeting::along_run`, in space), from
    /// the surface's foot there: a circle touching a swept wall — a crease's tube's end against the
    /// wall's moved face, square to it — is a double root, and read down to a touch's width the
    /// boxes beside it, as many as the root of one over the width, were more than any search may
    /// read.
    fn run(&self,x: [f64;2]) -> Option<[f64;2]> {
        let t = self.range[0];
        let uv = self.surface.inverse(self.curve.point(self.natural(0,x[0])));
        // the way along or about the surface, about its foot: as far as the curve can carry it
        let far = if self.turned { std::f64::consts::TAU } else { self.curve.speed()*(t[1]-t[0]).abs()+self.tol.length() };
        let free = |s: f64| [s-far,s+far];
        let (k,range) = if self.turned { (0,[t,free(uv[0]),self.range[1]]) } else { (1,[t,self.range[1],free(uv[1])]) };
        let mut at = [x[0],x[1],x[1]];
        at[k+1] = 0.5;
        Meeting {curve:self.curve,surface:self.surface,range,tol:self.tol,edge:LineEdge::new(self.curve),wall:None,
            proved:true.into(),read:true.into()}.along_run(at)
            .inspect(|&r| self.runs.borrow_mut().push(r))
    }
}

/// **The stretch a reading searches** (`general`): `[t0, t1]` where it is bounded; a line's with no
/// end, the stretch of it within the surface's own box (its enclosure over all its parameters,
/// grown by the tolerance), where the surface is bounded. `None` where neither.
fn bounded_stretch(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol) -> Option<[f64;2]> {
    if t0.is_finite() && t1.is_finite() { return Some([t0,t1]) }
    let &Curve::Line {p,d} = curve else { return None };
    let e = surface.enclose(domain(surface)?);
    let (lo,hi): (V,V) = (e.at.map(|x| x.lo()-tol.length()),e.at.map(|x| x.hi()+tol.length()));
    if !lo.iter().chain(&hi).all(|x| x.is_finite()) { return None }
    Some(line_in_box(p,d,[t0,t1],(lo,hi)).unwrap_or([0.,0.]))
}

/// The stretch of the line `p + t d` over `[t0, t1]` within the box `(lo, hi)`, slab by slab; `None`
/// where it misses it.
fn line_in_box(p: V,d: V,[t0,t1]: [f64;2],(lo,hi): (V,V)) -> Option<[f64;2]> {
    let (mut a,mut z) = (t0,t1);
    for k in 0..3 {
        if d[k].abs() < part::NOUGHT { if p[k] < lo[k] || p[k] > hi[k] { return None } continue }
        let (u,v) = ((lo[k]-p[k])/d[k],(hi[k]-p[k])/d[k]);
        a = a.max(u.min(v));
        z = z.min(u.max(v));
    }
    (a < z).then_some([a,z])
}

pub use super::geom::domain;

/// **The parameters of a surface a curve can meet it at** (`general`'s three unknowns): its own,
/// where they are bounded (`domain`); an extrusion's, its profile's stretch (a line's, the reach of
/// the curve's box along it) and the heights along its way the curve's box reaches past the
/// profile's. `None` where neither is bounded.
fn reach_of(surface: &Surface,curve: &crate::enclose::Patch<1>) -> Option<[[f64;2];2]> {
    if let Some(d) = domain(surface) { return Some(d) }
    let Surface::Extrusion(f,c) = surface else { return None };
    let along = |x: I3,e: V| crate::enclose::dot3(x,crate::enclose::c3(e));
    let u = match curve_domain(c) {
        Some(u) => u,
        None => {
            let &Curve::Line {p,d} = &**c else { return None };
            let r = along(crate::enclose::sub3(curve.at,crate::enclose::c3(p)),d)*(Iv::point(1.)/Iv::point(crate::util::space::dot(d,d)));
            [r.lo(),r.hi()]
        }
    };
    let profile = c.enclose([u]);
    let v = along(curve.at,f.z)-along(profile.at,f.z);
    let v = [v.lo(),v.hi()];
    (u.iter().chain(&v).all(|x| x.is_finite()) && u[0] <= u[1] && v[0] <= v[1]).then_some([u,v])
}

/// How many steps `along` reads a curve at over `[t0, t1]` against `surface`: a fraction of the
/// surface's feature apart, and a closed curve's at least 64 a turn (its period, an angle's or a
/// periodic spline's domain's width).
fn samples(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface) -> usize {
    let length = (t1-t0)*curve.speed();
    let (lo,hi) = curve.bounds([t0,t1]);
    ((length/surface.feature_within(lo,hi)*16.).ceil() as usize)
        .max(curve.period().map_or(1,|period| (64.*(t1-t0)/period).ceil() as usize))
        .clamp(16,1<<14)
}

/// A line through `p` along the unit `d` against the cylinder of radius `r` about
/// `c`'s axis, in closed form: across the axis it is a chord of the circle (`line_chord`). A line
/// along the axis lies in the surface or misses it.
fn line_cylinder(p: V,d: V,c: &super::geom::Frame,r: f64,tol: Tol) -> Meets {
    use crate::util::space::sub;
    let across = |v: V| sub(v,scale(c.z,dot(v,c.z)));
    let (w,e) = (across(sub(p,c.o)),across(d));
    if dot(e,e) <= part::LENGTH_NOUGHT_SQUARED {
        return if (norm(w)-r).abs() <= tol.length() { Meets::Along } else { Meets::At(Vec::new()) }
    }
    line_chord(w,e,r,tol)
}

/// A line through `p` along `d` against the sphere of radius `r` about `o`, in
/// closed form: a chord of the great circle in the plane through it and the centre (`line_chord`).
fn line_sphere(p: V,d: V,o: V,r: f64,tol: Tol) -> Meets { line_chord(crate::util::space::sub(p,o),d,r,tol) }

/// The line `w + t e` (`w` from a centre) against the circle of radius `r` about that centre in the
/// plane through them: a chord's two roots, or one touch exactly at the foot where it is tangent
/// (`plane2::chord`), whatever stretch is asked (what lies past it `settled` reads). Exact, where a
/// sampled search places a touch only to its distance's rate's rounding, and over one evaluation,
/// not thousands.
fn line_chord(w: V,e: V,r: f64,tol: Tol) -> Meets {
    let ee = dot(e,e);
    if ee <= part::LENGTH_NOUGHT_SQUARED { return Meets::At(Vec::new()) }
    let foot = -dot(w,e)/ee;
    let roots = match chord(norm(add(w,scale(e,foot))),r,Touch::Gap(tol.length())) {
        Chord::Miss => Vec::new(),
        Chord::Touch => vec![(foot,true)],
        Chord::Cross(half) => { let half = half/ee.sqrt(); vec![(foot-half,false),(foot+half,false)] }
    };
    Meets::At(roots)
}

/// **A line through `p` along the unit `d`, over `[t0, t1]`, against the sheet a level circle screws
/// into** (`blend::LevelCircle`, a round rim under a screw, #721 F2c5), its roots isolated, not
/// sampled. The circle level with the line's point `q(t)` is at the `v` its height gives, linear
/// in `t`; screwed back from there, `q(t)` lies in the circle's plane, at `A(t)` from its centre,
/// and the line meets the sheet where `G(t) = |A(t)|² − r² = 0`. Across the axis `A(t) = R(−θ v(t))
/// (w + e t) − c⊥`, a line turned at the constant rate the rise gives: written once over `Num`
/// (`Screwed`), so `G` and `G'` are enclosed over a stretch by the same formula in intervals and
/// its roots isolated by them (`util::isolate`, #814). Square to the axis the line is level and
/// meets the one circle there as a chord. A thin sheet's two crossings a hair apart are both
/// found: no step need land between them.
fn line_screwed_circle(p: V,d: V,[t0,t1]: [f64;2],c: &super::blend::LevelCircle,tol: Tol) -> Certified {
    use crate::util::space::sub;
    let k = c.axis;
    let perp = |x: V| sub(x,scale(k,dot(x,k)));
    let (v0,v1) = (c.v_at(p),dot(d,k)/c.rise);
    // the stretch of the line level with the sheet, `v` in `[0, 1]`
    if v1.abs()*(t1-t0).abs() <= RUN_NOUGHT {
        if !(0.0..=1.0).contains(&v0) { return Ok(Meets::At(Vec::new())) }
        let o = c.back(c.frame.o,-v0);
        return Ok(line_chord(sub(p,o),perp(d),c.r,tol))
    }
    // (the sheet's ends held a tolerance wide: a line ending on an end circle meets it there)
    let slack = tol.length()/(c.rise.abs()*v1.abs().max(part::NOUGHT)*norm(d).max(part::NOUGHT)).max(part::NOUGHT)*v1.abs();
    let (ta,tb) = ((0.-v0-slack)/v1,(1.-v0+slack)/v1);
    let (lo,hi) = (ta.min(tb).max(t0),ta.max(tb).min(t1));
    if lo > hi { return Ok(Meets::At(Vec::new())) }
    let g = crate::util::isolate::Written(Screwed {
        w:perp(sub(p,c.centre)),e:perp(d),cp:perp(sub(c.frame.o,c.centre)),k,turn:[-c.angle*v0,-c.angle*v1],r:c.r,
    });
    let gv = |t: f64| { use crate::util::isolate::Function; g.at(t).0 };
    let step = tol.root()/norm(d).max(part::NOUGHT);
    let mut roots: Vec<(f64,bool)> = crate::util::isolate::roots(&g,[lo,hi],step,&|m| gv(m).abs() <= 2.*c.r*tol.length())?
        .into_iter().map(|r| (r.at,r.touch)).collect();
    // where the line crosses the level of the sheet's end circle on it, a root there (the line's
    // own ends `settled` reads)
    for end in [lo,hi].into_iter().filter(|&e| e != t0 && e != t1) {
        let near = roots.iter().any(|&(t,_)| (t-end).abs()*norm(d) <= tol.length());
        if !near && gv(end).abs() <= 2.*c.r*tol.length() { roots.push((end,false)) }
    }
    Ok(Meets::At(roots))
}

/// `|R(θ(t)) (w + e t) − c|² − r²`, `θ(t) = turn₀ + turn₁ t` about the unit `k`, `w`, `e` and `c`
/// square to it (`line_screwed_circle`), written once over `Num`.
struct Screwed { w: V,e: V,cp: V,k: V,turn: [f64;2],r: f64 }

impl crate::util::isolate::Formula for Screwed {
    fn jet<T: Num>(&self,t: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        use crate::util::space::cross;
        let (s,c) = (t.times(self.turn[1])+Jet::of(self.turn[0])).sin_cos();
        // `R(θ) x = x cos θ + (k × x) sin θ` for `x` square to `k`, `x = w + e t`
        let (kw,ke) = (cross(self.k,self.w),cross(self.k,self.e));
        let a: [Jet<T>;3] = std::array::from_fn(|i| {
            let x = Jet::of(self.w[i])+t.times(self.e[i]);
            let kx = Jet::of(kw[i])+t.times(ke[i]);
            x*c+kx*s-Jet::of(self.cp[i])
        });
        a[0]*a[0]+a[1]*a[1]+a[2]*a[2]-Jet::of(self.r*self.r)
    }
}

/// **A circle about a screw's axis against the sheet a circle screws into**, exactly (#721 F2c5: a
/// cylinder's rim about the axis against a ball's pipe): the screw keeps each point's distance from
/// its axis, so the sheet meets the circle's cylinder in the helices of its circle's points at that
/// radius (`ssi`'s `screwed_circle_round`), and the circle where each helix reaches its height
/// within the sheet. Where the helix is one the sheet touches the cylinder along, the circle,
/// lying in the cylinder, touches the sheet there. `NoForm` for a circle not about the screw's axis,
/// or a sheet no circle screws into.
fn circle_round_screwed(f: &super::geom::Frame,big: f64,b: &std::sync::Arc<super::blend::Blend>,[t0,t1]: [f64;2],tol: Tol) -> Certified {
    use crate::util::space::{cross,sub};
    let super::geom::Carry::Screw {center,axis,angle,advance} = b.carry else { return Err(Uncertified::NoForm) };
    let k = crate::util::space::normalised(axis).ok_or(Uncertified::NoForm)?;
    if norm(cross(f.z,k)) > part::PARALLEL { return Err(Uncertified::NoForm) }
    if norm(sub(sub(f.o,center),scale(k,dot(sub(f.o,center),k)))) > tol.length() || angle == 0. { return Err(Uncertified::NoForm) }
    let rise = advance*dot(axis,k);
    if rise == 0. { return Err(Uncertified::NoForm) }
    let h = dot(sub(f.o,center),k);
    let mut roots = Vec::new();
    for u in screw_helices(b,big,tol)? {
        let v = (h-dot(sub(b.d1([u,0.]).0,center),k))/rise;
        let slack = tol.length()/rise.abs();
        if !(-slack..=1.+slack).contains(&v) { continue }
        let (p,touch) = on_screw_helix(b,u,v);
        // the circle's parameter at the point, within its stretch
        let q = sub(p,f.o);
        let mut t = dot(q,f.y).datan2(dot(q,f.x));
        while t < t0-part::PARAM_NOUGHT { t += std::f64::consts::TAU }
        while t > t1+part::PARAM_NOUGHT { t -= std::f64::consts::TAU }
        if t < t0-part::PARAM_NOUGHT || t > t1+part::PARAM_NOUGHT { continue }
        roots.push((t.clamp(t0,t1),touch));
    }
    Ok(Meets::At(roots))
}

/// **Where the sheet a circle screws into meets the cylinder of radius `big` about the screw's
/// axis**: the `u` of each helix `ssi::screwed_circle_round` reads there (a touch read once, placed
/// where the circle's distance from the axis turns), what a circle about the axis
/// (`circle_round_screwed`) and a line along it (`line_along_screw`) are crossed by; or the sheet a
/// line screws into (`screwed_line_helices`). `NoForm` for any other sheet.
fn screw_helices(b: &std::sync::Arc<super::blend::Blend>,big: f64,tol: Tol) -> Result<Vec<f64>,Uncertified> {
    if let Some(line) = b.screwed_line() { return screwed_line_helices(&line,big,tol) }
    let super::geom::Carry::Screw {center,axis,..} = b.carry else { return Err(Uncertified::NoForm) };
    let k = crate::util::space::normalised(axis).ok_or(Uncertified::NoForm)?;
    let helices = super::ssi::screwed_circle_round(b,&super::geom::Frame::about(center,k),big,tol).ok_or(Uncertified::NoForm)?;
    Ok(helices.into_iter().filter_map(|c| c.defined::<crate::blend::Iso>().map(|i| i.u)).collect())
}

/// **Where the sheet a line screws into meets the cylinder of radius `big` about the screw's axis**
/// (`screw_helices`), in closed form: the helices at that distance from it
/// (`ScrewedLine::helices_at`, as `ssi` reads a coaxial cylinder's meeting with the sheet). A line
/// along the axis stands at one distance all its length: none where that is off `big` by more than
/// `tol` at both its ends, the sheet clear of the cylinder (a thread's crest or root against the
/// bore its seam line runs down, searched over the thread's seven turns half a second apiece); and
/// the cylinder itself otherwise, which is the general reading's. Only a helix clear inside the
/// patch or clear outside it is read here; one at its edge is the general reading's too (`NoForm`).
fn screwed_line_helices(line: &super::blend::ScrewedLine,big: f64,tol: Tol) -> Result<Vec<f64>,Uncertified> {
    let run = norm(line.run);
    if !(run > 0.) { return Err(Uncertified::NoForm) }
    let near = tol.length();
    let Some(found) = line.helices_at(big,near) else {
        let [x,y] = [line.p0,add(line.p0,line.run)].map(|p| super::geom::off_axis(p,line.centre,line.axis)-big);
        return if x.abs() > near && y.abs() > near && (x > 0.) == (y > 0.) { Ok(Vec::new()) } else { Err(Uncertified::NoForm) }
    };
    let slack = SLACK_LEAST+tol.near()/run;
    let mut out = Vec::new();
    for u in found {
        if u < -slack || u > 1.+slack { continue }
        if !(u > slack && u < 1.-slack) { return Err(Uncertified::NoForm) }
        out.push(u);
    }
    Ok(out)
}

/// A screwed sheet's point on the helix `u` at `v` (clamped to the sheet), and whether the sheet
/// touches the cylinder about the axis there: on a helix it touches that cylinder along, its normal
/// is the cylinder's own.
fn on_screw_helix(b: &super::blend::Blend,u: f64,v: f64) -> (V,bool) {
    use crate::util::space::{cross,normalised,sub};
    let super::geom::Carry::Screw {center,axis,..} = b.carry else { unreachable!("a screwed sheet") };
    let (p,su,sv) = b.d1([u,v.clamp(0.,1.)]);
    let off = sub(p,center);
    let radial = normalised(sub(off,scale(axis,dot(off,axis)/dot(axis,axis)))).unwrap_or([0.;3]);
    (p,norm(cross(normalised(cross(su,sv)).unwrap_or([0.;3]),radial)) <= RADIAL)
}

/// **A line along a screw's axis against the sheet a circle screws into** (#791), in closed form:
/// the screw keeps a point's distance from its axis, so the line meets the sheet only on the
/// cylinder about the axis through it, along the helices `ssi::screwed_circle_round` reads there
/// (the circle's points at the line's radius, carried), and each helix crosses the line where it
/// has turned round to the line's angle, once a turn: `v = (2πn − φ)/θ`, `φ` its start's angle from
/// the line's and `θ` the screw's turn. A touch helix is read once and placed where the circle's
/// distance from the axis turns, so a line tangent to the sheet there — the seam of the cylinder a
/// ball's pipe touches along that helix — meets it at the helix's own point whatever the rounding,
/// the vertex the cylinder's meeting with the sheet passes through. Searched (`curve_sheet`), that
/// double root was found at one lead and missed at another, and the helix, crossing the seam
/// uncut, split nothing (the ball-end mill at 4 mm a turn,
/// `swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`).
/// A touch where the sheet's normal there is the cylinder's. `NoForm` for any other line or sheet.
fn line_along_screw(p: V,d: V,[t0,t1]: [f64;2],b: &std::sync::Arc<super::blend::Blend>,tol: Tol) -> Certified {
    use crate::util::space::{cross,normalised,sub};
    let super::geom::Carry::Screw {center,axis,angle,..} = b.carry else { return Err(Uncertified::NoForm) };
    let k = normalised(axis).ok_or(Uncertified::NoForm)?;
    let dd = norm(d);
    if !(dd > 0.) || norm(cross(d,k)) > part::ROUNDED*dd || angle == 0. { return Err(Uncertified::NoForm) }
    let off = sub(sub(p,center),scale(k,dot(sub(p,center),k)));
    let big = norm(off);
    if big <= tol.length() { return Err(Uncertified::NoForm) }
    // each helix's start's angle about the axis, from the line's
    let around = super::geom::Frame::new(center,k,off);
    // the turns `θ v` over the sheet, the tolerance's worth past each end
    let slack = tol.length()/(angle.abs()*big);
    let (lo,hi) = { let (a,z) = (angle*-slack,angle*(1.+slack)); (a.min(z),a.max(z)) };
    let tau = std::f64::consts::TAU;
    let mut roots = Vec::new();
    for u in screw_helices(b,big,tol)? {
        let at = around.local(b.d1([u,0.]).0);
        let phi = at[1].datan2(at[0]);
        for n in ((lo+phi)/tau).ceil() as i64..=((hi+phi)/tau).floor() as i64 {
            let (q,touch) = on_screw_helix(b,u,(tau*n as f64-phi)/angle);
            let t = dot(sub(q,p),d)/(dd*dd);
            if t >= t0-tol.length()/dd && t <= t1+tol.length()/dd { roots.push((t,touch)) }
        }
    }
    Ok(Meets::At(roots))
}

/// **A line against the sheet a straight edge is carried into** (a polyhedral tool's edge screwed,
/// `Blend` between two lines), its clean crossings in closed form: the sheet is ruled, `S(u, v) =
/// Q(v) + u W(v)` — `Q` the carried start of the section's edge at `v` and `W` its carried run, the
/// carry rigid — so the line `p + t d` meets the ruling at `v` exactly where the three are
/// coplanar, `F(v) = (Q(v) − p) · (d × W(v)) = 0`, written once over `Num` (`Ruled`) and isolated
/// by its enclosures (`util::isolate`). At a root `t` and `u` are read off `Q − p = t d − u W`.
/// `F'(v) = det[d, W, S_v]` there, so a double root is a line tangent to the sheet. Only the
/// clean reading is answered here — every root simple, the line across its ruling, each meeting
/// clear inside the sheet's square and the line's stretch or clear outside it — and anything else
/// is the general reading's (`NoForm`): a touch, and a meeting at an end of the sheet or the line,
/// are read by its rules alone. The general reading isolated the three unknowns at once, a ray
/// of a point's location against a screwed sheet the slowest read of a sweep's build.
fn line_screwed_line(p: V,d: V,[t0,t1]: [f64;2],b: &super::blend::Blend,tol: Tol) -> Certified {
    use crate::util::space::{cross,sub};
    let (&Curve::Line {d:da,..},&Curve::Line {d:db,..}) = (&b.a,&b.b) else { return Err(Uncertified::NoForm) };
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) { return Err(Uncertified::NoForm) }
    // the section's edge at `v` before it is carried, `M(v) + u N(v)`, each affine in `v`
    let (a0,b0) = (b.a.point(b.ta[0]),b.b.point(b.tb[0]));
    let (al,be) = (scale(da,b.ta[1]-b.ta[0]),scale(db,b.tb[1]-b.tb[0]));
    let f = Ruled::new(b.carry,[a0,sub(b0,a0)],[al,sub(be,al)],p,d).ok_or(Uncertified::NoForm)?;
    // the sheet's speed along `v` and `u`, the most at its corners and middle: a root's resolution
    let [speed,reach] = [[0.,0.],[1.,0.],[0.,1.],[1.,1.],[0.5,0.5]].iter().map(|&uv| b.d1(uv))
        .fold([0f64;2],|[s,r],(_,su,sv)| [s.max(norm(sv)),r.max(norm(su))]);
    let dd = norm(d);
    if !(speed > 0. && reach > 0. && dd > 0.) { return Err(Uncertified::NoForm) }
    // how near an end of the sheet or the line a meeting may stand and still be read here: far
    // wider than the general reading's tolerance, so that whatever it would read differently
    // there is its own to read
    let slack = SLACK_LEAST+tol.near()/speed.min(reach);
    let g = crate::util::isolate::Written(f);
    let gv = |v: f64| { use crate::util::isolate::Function; g.at(v).0 };
    let width = tol.root()/speed;
    let ts = slack*(t1-t0)+tol.near()/dd;
    let clear_in = |x: f64,lo: f64,hi: f64,s: f64| x > lo+s && x < hi-s;
    let clear_out = |x: f64,lo: f64,hi: f64,s: f64| x < lo-s || x > hi+s;
    // Rotation preserves axial height. For a ruling screwed with rise H,
    // z = z0 + u Δz + v H. Project the line segment (including its end
    // margins) onto the axis and solve for the only possible v interval.
    // In particular a level ray needs just one ruling of a level sheet,
    // however many turns the complete sheet makes.
    let mut span = [-slack,1.+slack];
    if let Some(l) = b.screwed_line().filter(|l| l.rise != 0.) {
        let dz = dot(l.run,l.axis);
        let h = dot(sub(p,l.p0),l.axis);
        let rate = dot(d,l.axis);
        let [x,y] = [t0-ts,t1+ts].map(|t| h+t*rate);
        let [a,z] = span.map(|u| u*dz);
        // The two sections of a blend may agree only to model
        // tolerance. Include their actual drift and roundoff in the
        // projection before excluding anything.
        let drift = distance(a0,b0).max(distance(add(a0,al),add(b0,be)));
        let scale = norm(p)+norm(l.p0)+norm(l.centre)+reach+dd*(t0.abs().max(t1.abs())+ts)+l.rise.abs();
        let pad = (tol.near()+drift+128.*f64::EPSILON*scale)*(1.+2.*slack).dpowi(2);
        let [v,w] = [x.min(y)-a.max(z)-pad,x.max(y)-a.min(z)+pad].map(|h| h/l.rise);
        if [x,y,a,z,v,w].iter().all(|t| t.is_finite()) {
            span = [span[0].max(v.min(w)),span[1].min(v.max(w))];
            if span[0] > span[1] { return Ok(Meets::At(Vec::new())) }
            if span[1]-span[0] <= width { span = [-slack,1.+slack]; }
        }
    }
    let found = crate::util::isolate::roots(&g,span,width,&|v| gv(v).abs() <= tol.length()*dd*reach)
        .map_err(|e| if matches!(e,GaveUp::Stopped) { Uncertified::Stopped } else { Uncertified::NoForm })?;
    let mut roots = Vec::new();
    for r in found {
        if r.touch { return Err(Uncertified::NoForm) }
        let v = r.at;
        // the ruling there: its start `Q` and its run `W`, the sheet at `u = 0`
        let (q,w,_) = b.d1([0.,v]);
        let n = cross(d,w);
        let nn = dot(n,n);
        // the line along the ruling there: the general reading's
        if !(nn > part::ROUNDED*dd*dd*dot(w,w)) { return Err(Uncertified::NoForm) }
        let qp = sub(q,p);
        let (t,u) = (dot(cross(qp,w),n)/nn,dot(cross(qp,d),n)/nn);
        if clear_out(v,0.,1.,slack) || clear_out(u,0.,1.,slack) || clear_out(t,t0,t1,ts) { continue }
        if !(clear_in(v,0.,1.,slack) && clear_in(u,0.,1.,slack) && clear_in(t,t0,t1,ts)) { return Err(Uncertified::NoForm) }
        roots.push((t,false));
    }
    Ok(Meets::At(roots))
}

/// `(Q(v) − p) · (d × W(v))` (`line_screwed_line`), `Q` the point `M₀ + v M₁` carried to `v` by the
/// screw (centre `c`, unit axis `k`, turn `θ`, rise `h`) and `W` the direction `N₀ + v N₁` turned
/// to it. Turned back by `R_v` the screw's turn at `v` (the triple product unchanged), it is
/// `R_vᵀd · (N × A) + N · R_vᵀ((c − p) × d)`, `A = M − c + h v k`: with `R_vᵀx · y = (k·x)(k·y) +
/// cos θv (x·y − (k·x)(k·y)) − sin θv ((k × x)·y)`, **`α(v) + β(v) cos θv − γ(v) sin θv`**, each of
/// the three a quadratic in `v` — one sine and cosine, written once over `Num`, where reading `Q`
/// and `W` carried read five, and their product enclosed wide.
struct Ruled { trig: [[f64;3];3],theta: f64 }

impl Ruled {
    fn new(carry: super::geom::Carry,m: [V;2],n: [V;2],p: V,d: V) -> Option<Ruled> {
        use crate::util::space::{cross,sub};
        let super::geom::Carry::Screw {center,axis:k,angle,advance} = carry else { return None };
        if (norm(k)-1.).abs() > part::ROUNDED { return None }
        // `N × A` a quadratic, `N` affine: their coefficients by power of `v`
        let (a0,a1) = (sub(m[0],center),add(m[1],scale(k,advance)));
        let y1 = [cross(n[0],a0),add(cross(n[0],a1),cross(n[1],a0)),cross(n[1],a1)];
        let y2 = [n[0],n[1],[0.;3]];
        let (x1,x2) = (d,cross(sub(center,p),d));
        let trig = std::array::from_fn(|j| {
            let (kx1,kx2,ky1,ky2) = (dot(k,x1),dot(k,x2),dot(k,y1[j]),dot(k,y2[j]));
            [kx1*ky1+kx2*ky2,dot(x1,y1[j])-kx1*ky1+dot(x2,y2[j])-kx2*ky2,dot(cross(k,x1),y1[j])+dot(cross(k,x2),y2[j])]
        });
        Some(Ruled {trig,theta:angle})
    }
}

impl crate::util::isolate::Formula for Ruled {
    fn jet<T: Num>(&self,v: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        let c = &self.trig;
        let poly = |i: usize| Jet::of(c[0][i])+v*(Jet::of(c[1][i])+v.times(c[2][i]));
        let (s,co) = v.times(self.theta).sin_cos();
        poly(0)+co*poly(1)-s*poly(2)
    }
}

/// **A helix against a ball**, its roots isolated (#721 F2c5: the helix a ball's pipe touches a
/// cylinder along, which starts on the ball at its start pose, touching it there): the iso-line of
/// a sheet a curve screws into, where the curve's two ends are one, is its point at `u` carried by
/// the screw, `p(v)`, and it meets the ball where `G(v) = |p(v) − c|² − r² = 0`, written once over
/// `Num` (`Helical`) and isolated by its enclosures (`util::isolate`, #814): a stretch dropped where
/// `G` cannot reach nought across it, read as one root where it is monotone, halved otherwise, a
/// touch where it only reaches nought.
fn helix_sphere(b: &super::blend::Blend,u: f64,c: V,r: f64,[t0,t1]: [f64;2],tol: Tol) -> Certified {
    use crate::util::space::sub;
    let super::geom::Carry::Screw {center,axis,angle,advance} = b.carry else { return Err(Uncertified::NoForm) };
    let p0 = b.d1([u,0.]).0;
    let same = |q: V,p: V| distance(q,p) <= part::PART*(1.+norm(p));
    if !same(b.d1([u,1.]).0,b.carry.at(p0,1.)) || !same(b.d1([u,0.5]).0,b.carry.at(p0,0.5)) { return Err(Uncertified::NoForm) }
    let k = crate::util::space::normalised(axis).ok_or(Uncertified::NoForm)?;
    let rho = norm(sub(sub(p0,center),scale(k,dot(sub(p0,center),k))));
    let (a,h) = (angle.abs(),(advance*norm(axis)).abs());
    let g = crate::util::isolate::Written(Helical {carry:b.carry,p0,c,r});
    let gv = |v: f64| { use crate::util::isolate::Function; g.at(v).0 };
    let step = tol.root()/(a*rho+h).max(part::NOUGHT);
    // (an end on the ball, the touch beside it there taken in, `settled` reads)
    let roots = crate::util::isolate::roots(&g,[t0,t1],step,&|m| gv(m).abs() <= 2.*r*tol.length())?;
    Ok(Meets::At(roots.into_iter().map(|x| (x.at,x.touch)).collect()))
}

/// `|p(v) − c|² − r²`, `p(v)` the point `p₀` carried to `v` (`helix_sphere`), written once over
/// `Num`.
struct Helical { carry: super::geom::Carry,p0: V,c: V,r: f64 }

impl crate::util::isolate::Formula for Helical {
    fn jet<T: Num>(&self,v: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        let p = self.carry.jet(self.p0,v);
        let d: [Jet<T>;3] = std::array::from_fn(|i| p[i]-Jet::of(self.c[i]));
        d[0]*d[0]+d[1]*d[1]+d[2]*d[2]-Jet::of(self.r*self.r)
    }
}

/// Face `fi`'s box in space, never smaller than it (`Brep::face_bounds`; #63: samples of its edges
/// and a grid across its parameters boxed it here, padded by a quarter of their longest step, which
/// bounds the bulge of an arc of a semicircle between two and guesses at any other curve's), and by
/// the rounding of a point of it.
pub(crate) fn face_box(b: &Brep,fi: usize) -> ([f64;3],[f64;3]) {
    let (lo,hi) = b.face_bounds(&b.faces()[fi]);
    let round = |x: f64| crate::util::part::PARALLEL*(1.+x.abs());
    (lo.map(|x| x-round(x)),hi.map(|x| x+round(x)))
}

/// How far box `(lo, hi)` is from `p`: 0 inside it.
fn gap((lo,hi): ([f64;3],[f64;3]),p: V) -> f64 {
    norm(std::array::from_fn(|k| (lo[k]-p[k]).max(p[k]-hi[k]).max(0.)))
}

/// A box about edge `e`: its curve's enclosure over its stretch (`Curve::bounds`), a degenerate
/// edge its pole, grown by the edge's tolerance and a hair of `size`, the solid's (`Brep::size`,
/// which walks every edge and face, so read once for all of them: #589).
pub(crate) fn edge_box(b: &Brep,e: usize,size: f64) -> ([f64;3],[f64;3]) {
    let edge = &b.edges()[e];
    let (lo,hi) = match &edge.curve {
        EdgeCurve::Curve(c) => c.bounds(edge.t),
        EdgeCurve::Degenerate => { let p = b.vertices()[edge.v[0].index()].p; (p,p) }
    };
    let pad = edge.tol()+part::PART*size.max(1.);
    (lo.map(|x| x-pad),hi.map(|x| x+pad))
}

/// `curve_surface` over only the stretches of `[t0, t1]` where the curve comes within `grow` of the
/// box `bx` (a face's box in space): a crossing of a face is in its box.  A line is clipped to the
/// box exactly; any other curve by its enclosure (`enclose`) over each of 64 pieces of the stretch,
/// a piece kept where its enclosure reaches the box (#814: never by samples, which a curve can
/// leave the box between).  A stretch lying along the surface is asked of the whole again; a
/// stretch refused refuses the whole.
pub(crate) fn curve_surface_within(curve: &Curve,t: [f64;2],surface: &Surface,tol: Tol,bx: ([f64;3],[f64;3]),grow: f64) -> Meets {
    within(curve,t,surface,tol,bx,grow,None)
}

/// `curve_surface_within`.
fn within(curve: &Curve,[t0,t1]: [f64;2],surface: &Surface,tol: Tol,bx: ([f64;3],[f64;3]),grow: f64,
    clips: Option<&std::sync::OnceLock<Vec<I3>>>) -> Meets {
    let (lo,hi) = (bx.0.map(|x| x-grow-tol.length()),bx.1.map(|x| x+grow+tol.length()));
    let mut stretches: Vec<[f64;2]> = Vec::new();
    match curve {
        &Curve::Line {p,d} => stretches.extend(line_in_box(p,d,[t0,t1],(lo,hi))),
        _ if !(t0.is_finite() && t1.is_finite()) => stretches.push([t0,t1]),
        _ => {
            const N: usize = 64;
            let ts: Vec<f64> = (0..=N).map(|i| t0+(t1-t0)*i as f64/N as f64).collect();
            // All faces see the same 64 enclosures of this edge. Cache
            // only the geometry, never a box or tolerance decision.
            let edge = LineEdge::new(curve);
            let enclosure = |w: &[f64]| {
                let t = [w[0],w[1]];
                edge.as_ref().map_or_else(||curve.enclose([t]),|e|e.over(t)).at
            };
            let reaches = |e: I3| (0..3).all(|k| !(e[k].hi() < lo[k] || e[k].lo() > hi[k]));
            let near: Vec<bool> = if let Some(cache) = clips.filter(|_| edge.is_some()) {
                cache.get_or_init(|| ts.windows(2).map(enclosure).collect()).iter().copied().map(reaches).collect()
            } else {
                ts.windows(2).map(enclosure).map(reaches).collect()
            };
            let mut i = 0;
            while i < N {
                if !near[i] { i += 1; continue }
                let start = i;
                while i < N && near[i] { i += 1; }
                stretches.push([ts[start],ts[i]]);
            }
        }
    }
    if stretches.len() == 1 && stretches[0] == [t0,t1] { return meets(&Fast,curve,[t0,t1],surface,tol) }
    let mut roots = Vec::new();
    for s in stretches {
        match read(&Fast,curve,s,surface,tol) {
            Ok(None) => return meets(&Fast,curve,[t0,t1],surface,tol),
            Ok(Some(r)) => roots.extend(r),
            Err(r) => return Meets::Refused(r),
        }
    }
    // the stretches' roots settled once, over the whole (a root two overlapping stretches both
    // found is one, and a stretch's end cut at the box is no end of the curve)
    Meets::At(settled(curve,[t0,t1],surface,tol,roots))
}

/// A face's loops drawn in its parameters as closed polygons: each edge's run along a loop cut in
/// chords until every chord, carried onto the surface, lies within a bar of the edge in space at its
/// middle, its quarter and every mark of the edge's curve it spans (`Curve::marks`: an edge of sixteen
/// waves stands on one line at its every sixteenth, and was drawn as that line, #1672) (at least four chords an edge, at most 2²⁰): the quarter, since a chord across
/// a stretch that bends one way and then the other has its middle on the edge however far the rest
/// of it strays (#699 E: a bar sawn aslant, its wall drawn 0.03 of its radius off the cut). **The
/// one drawing of a boundary a point is read against** (`Located`, and `boolean`'s pieces and
/// holes): it carries `sag`, how far its chords stray from the edges at most where they are read,
/// so that whatever reads its winding knows how near the edges it may not be trusted.
#[derive(Clone,Debug)]
pub(crate) struct Outline { loops: Vec<Vec<Uv>>,sag: f64,bins: std::sync::OnceLock<Bins> }

/// An outline's chords sorted into bands of `v` (`Outline::winding`): each band the chords whose
/// `v` reaches into it, by loop and index.
#[derive(Clone,Debug,Default)]
struct Bins { lo: f64,hi: f64,step: f64,bands: Vec<Vec<(u32,u32)>> }

impl Bins {
    /// About four chords a band, at most `MAX_BANDS` bands.
    fn of(loops: &[Vec<Uv>]) -> Bins {
        const MAX_BANDS: usize = 1024;
        let (mut lo,mut hi) = (f64::INFINITY,f64::NEG_INFINITY);
        for p in loops.iter().flatten() { lo = lo.min(p[1]); hi = hi.max(p[1]); }
        let chords: usize = loops.iter().map(Vec::len).sum();
        let n = (chords/4).clamp(1,MAX_BANDS);
        if !(hi > lo) { return Bins {lo,hi,step:1.,bands:vec![Vec::new();1]}; }
        let mut bins = Bins {lo,hi,step:(hi-lo)/n as f64,bands:vec![Vec::new();n]};
        for (k,l) in loops.iter().enumerate() {
            for i in 0..l.len() {
                let (a,b) = (l[i][1],l[(i+1)%l.len()][1]);
                for band in bins.band(a.min(b))..=bins.band(a.max(b)) { bins.bands[band].push((k as u32,i as u32)); }
            }
        }
        bins
    }
    /// The band `v` falls in.
    fn band(&self,v: f64) -> usize { (((v-self.lo)/self.step).floor().max(0.) as usize).min(self.bands.len()-1) }
}

/// **The marks of an edge's curve over `t` (`Curve::marks`) as a face's loop runs it**, each its
/// fraction of the way and its point (`Outline::of`): none where the edge is a straight line in the
/// face's parameters by its pcurve, its chord being itself.
pub(crate) fn run_marks(curve: &EdgeCurve,t: [f64;2],along: bool,pcurve: &crate::topo::Pcurve) -> Vec<(f64,V)> {
    let EdgeCurve::Curve(c) = curve else { return Vec::new() };
    if matches!(pcurve,crate::topo::Pcurve::Line {..}) || !(t[1] > t[0]) { return Vec::new() }
    let mut out: Vec<(f64,V)> = c.marks(t).into_iter().map(|(x,p)| { let s = (x-t[0])/(t[1]-t[0]); (if along { s } else { 1.-s },p) })
        .filter(|m| m.0 > 0. && m.0 < 1.).collect();
    if !along { out.reverse() }
    out
}

impl Outline {
    /// The loops of `surface`'s face drawn to `bar`: each loop its runs in turn, each run its
    /// parameters and its point in space at a fraction of the way along it, from where the last
    /// run ended to where the next begins — read beside the second argument where it is no NaN: the
    /// middle of the chord the point cuts, so a run inverted onto a surface that folds over itself
    /// stays on its own leaf from point to point (#880 T1d: a tumbling torus's tube, its halves read
    /// from their ends' parameters landing on the leaf past the fold, every chord halved twenty times).
    /// With each run, its curve's marks (`run_marks`), and how far the edge may stand off the surface:
    /// a chord is held to its marks to the bar or that, where that is more.
    pub(crate) fn of<F: Fn(f64,Uv) -> (Uv,V)>(surface: &Surface,bar: f64,loops: impl IntoIterator<Item=impl IntoIterator<Item=(F,Vec<(f64,V)>,f64)>>) -> Outline {
        let mut sag = 0f64;
        let mut stack = Vec::new();
        let loops = loops.into_iter().map(|l| {
            let mut pts = Vec::new();
            for (run,marks,gap) in l {
                // each chord its ends' fractions and parameters, so a point is read once: the
                // middle a chord is cut at is the end of both halves
                let (u0,u1) = (run(0.,[f64::NAN;2]).0,run(1.,[f64::NAN;2]).0);
                pts.push(u0);
                stack.push((0.,u0,1.,u1,0,f64::INFINITY));
                // bisected the first way round first, so the chords come in order
                let mut deepest = 0;
                while let Some((a,ua,z,uz,depth,before)) = stack.pop() {
                    let m = (a+z)/2.;
                    // (two marks a rounding apart have no place between them, and a chord from one to
                    // the other is cut no further)
                    let whole = m <= a || m >= z;
                    let (um,pm) = run(m,[(ua[0]+uz[0])/2.,(ua[1]+uz[1])/2.]);
                    let mut off = distance(surface.point([(ua[0]+uz[0])/2.,(ua[1]+uz[1])/2.]),pm);
                    // (one to be taken by its middle, asked at its quarter too)
                    if depth >= 2 && off <= bar {
                        let quarter = std::array::from_fn(|k| 0.75*ua[k]+0.25*uz[k]);
                        off = off.max(distance(surface.point(quarter),run(0.75*a+0.25*z,quarter).1));
                    }
                    // (and at every mark it spans: off at one, it is cut at the middle one of them)
                    let within = marks.partition_point(|m| m.0 <= a)..marks.partition_point(|m| m.0 < z);
                    let mut missed = None;
                    if depth >= 2 && off <= bar {
                        for &(s,p) in &marks[within.clone()] {
                            let x = (s-a)/(z-a);
                            let d = distance(surface.point(std::array::from_fn(|k| ua[k]+(uz[k]-ua[k])*x)),p);
                            if d > bar.max(gap) { missed = Some(marks[within.start+within.len()/2].0); break }
                            off = off.max(d);
                        }
                    }
                    // each chord cut counted (#777 V3): a stopped build draws no finer
                    let going = crate::util::meter::charge(crate::util::meter::Stage::Outline,1,|| (pm,surface.kind().to_string()));
                    // (and past eight halvings, only while a halving at least halves what its chord
                    // misses by — a curve's chord misses a quarter as much a halving: one that does
                    // not is read off a surface whose inversion does not settle there, a sheet all
                    // but folded flat beside a swallowtail's point, and halving it twenty times
                    // over reads a million points to no end, #880 T1d's tumbling torus)
                    let settling = depth < 8 || off <= 0.5*before;
                    if let Some(s) = missed.filter(|_| going) {
                        let us = run(s,std::array::from_fn(|k| ua[k]+(uz[k]-ua[k])*(s-a)/(z-a))).0;
                        stack.push((s,us,z,uz,depth+1,f64::INFINITY)); stack.push((a,ua,s,us,depth+1,f64::INFINITY));
                        continue
                    }
                    if !whole && (depth < 2 || (off > bar && depth < 20 && going && settling)) { stack.push((m,um,z,uz,depth+1,off)); stack.push((a,ua,m,um,depth+1,off)); }
                    else { sag = sag.max(off); deepest = deepest.max(depth); if z < 1. { pts.push(uz); } }
                }
                crate::util::meter::outline_depth(deepest);
                if deepest >= 14 && crate::debug() {
                    let (p0,p1) = (run(0.,[f64::NAN;2]),run(1.,[f64::NAN;2]));
                    eprintln!("outline: a run of a {} halved {deepest} deep to {bar:e}: from {:?} {:?} to {:?} {:?}, sag {sag:e}",surface.kind(),p0.0,p0.1,p1.0,p1.1);
                }
            }
            pts
        }).collect();
        // the bands are made when a winding is first asked: an outline asked once (a Boolean's
        // piece) is cheaper scanned whole
        Outline {loops,sag,bins:std::sync::OnceLock::new()}
    }

    /// The loops, each a closed polygon (its last point joined to its first).
    pub(crate) fn loops(&self) -> &[Vec<Uv>] { &self.loops }

    /// How far a chord strays from its edge in space, at most, where it is read (its middle, its quarter
    /// and its curve's marks).
    pub(crate) fn sag(&self) -> f64 { self.sag }

    /// The loops' signed area in the parameters, counter-clockwise positive, each read from its own
    /// first point (`topo::green_area`).
    pub(crate) fn area(&self) -> f64 {
        self.loops.iter().map(|l| (0..l.len()).map(|i| {
            let [a,b] = [l[i],l[(i+1)%l.len()]].map(|p| [p[0]-l[0][0],p[1]-l[0][1]]);
            a[0]*b[1]-a[1]*b[0]
        }).sum::<f64>()).sum::<f64>()/2.
    }

    /// How many times the loops wind about `p`, counter-clockwise in the parameters.
    /// Only the chords whose `v` reaches `p`'s band are read: no other crosses its level line.
    pub(crate) fn winding(&self,p: Uv) -> i32 {
        let bins = self.bins.get_or_init(|| Bins::of(&self.loops));
        if !(p[1] >= bins.lo && p[1] <= bins.hi) { return 0; }
        let mut w = 0;
        for &(k,i) in &bins.bands[bins.band(p[1])] {
            let l = &self.loops[k as usize];
            let (a,b) = (l[i as usize],l[(i as usize+1)%l.len()]);
            let cross = (b[0]-a[0])*(p[1]-a[1])-(p[0]-a[0])*(b[1]-a[1]);
            if a[1] <= p[1] { if b[1] > p[1] && cross > 0. { w += 1; } }
            else if b[1] <= p[1] && cross < 0. { w -= 1; }
        }
        w
    }

    /// The points `at` (a fraction, ½ the middle) of the way along the spans level lines across
    /// the loops have inside them, widest first: points to read inside the drawing, never yet the
    /// face's (`sag`).
    pub(crate) fn spans(&self,at: f64) -> Vec<Uv> {
        let (mut vlo,mut vhi) = (f64::INFINITY,f64::NEG_INFINITY);
        for p in self.loops.iter().flatten() { vlo = vlo.min(p[1]); vhi = vhi.max(p[1]); }
        let mut found: Vec<(f64,Uv)> = Vec::new();
        let mut xs: Vec<f64> = Vec::new();
        for k in 1..16 {
            let v = vlo+(vhi-vlo)*(k as f64+0.37)/16.;
            xs.clear();
            for p in &self.loops {
                for i in 0..p.len() {
                    let (a,b) = (p[i],p[(i+1)%p.len()]);
                    if (a[1] <= v) != (b[1] <= v) { xs.push(a[0]+(v-a[1])/(b[1]-a[1])*(b[0]-a[0])); }
                }
            }
            xs.sort_by(|a,b| a.total_cmp(b));
            for w in xs.chunks(2) {
                if w.len() == 2 && w[1] > w[0] { found.push((w[1]-w[0],[w[0]+at*(w[1]-w[0]),v])); }
            }
        }
        found.sort_by(|a,b| b.0.total_cmp(&a.0));
        found.into_iter().map(|f| f.1).collect()
    }
}

/// Whether `uv` lies on the material's side of a use of an edge through `q`, going `dq` in face
/// `f`'s parameters: its left, mirrored where the face is reversed, read on `q`'s branch of the
/// surface's periods (`Located::face_place` and `boolean`'s pieces, one rule).
pub(crate) fn beside(f: &Face,q: Uv,dq: Uv,uv: Uv) -> bool {
    let w = unwrap(uv,q,f.surface.periods());
    (dq[0]*(w[1]-q[1])-dq[1]*(w[0]-q[0]) > 0.) != f.reversed
}

/// A boundary with its faces' loops drawn in their parameters, for classifying points against it —
/// borrowing the boundary, or owning it where it is kept (`Located::owned`).
#[derive(Clone,Debug)]
pub struct Located<'a> {
    pub b: std::borrow::Cow<'a,Brep>,
    pub tol: Tol,
    /// How near its edges a point is read by the side of the nearest edge (a length), farther
    /// ones by the winding of its loops' outline, drawn to an eighth of it (and never nearer than
    /// twice the outline's `sag`).
    coarse: f64,
    /// Each face's loops drawn in its parameters, to an eighth of `coarse`, and its parameter box:
    /// drawn the first time the face is asked about, so a Boolean of a large solid with a small one
    /// draws the faces near the small one, not every face (#589).
    drawn: Vec<std::sync::OnceLock<(Outline,[Uv;2])>>,
    /// Each face's outline drawn finer, rung by rung (`finer`), each rung the first time it is asked
    /// for.
    rungs: Vec<std::sync::OnceLock<Box<[std::sync::OnceLock<Outline>;RUNGS]>>>,
    /// Each face's box in space (`face_box`), read the first time it is asked for: what reads one
    /// face or two of a large solid (a meeting to be rounded) boxes no other.
    space: Vec<std::sync::OnceLock<([f64;3],[f64;3])>>,
    /// Each face's boxes tile by tile (`patch_gap`), read the first time it is asked for.
    tiles: Vec<std::sync::OnceLock<Vec<([f64;3],[f64;3])>>>,
    /// Each face's seams (`Face::seams`), which bound nothing.
    seams: Vec<std::collections::BTreeSet<EdgeId>>,
    /// Each edge's box in space (`edge_box`), read as a face's is.
    edge_space: Vec<std::sync::OnceLock<([f64;3],[f64;3])>>,
    /// The solid's size (`Brep::size`), read once.
    size: f64,
    /// The box its faces' boxes fill: past it no face stands. Read the first time it is asked for.
    whole: std::sync::OnceLock<([f64;3],[f64;3])>,
    /// Each face's parameter box, as its loops reach (`parameters`).
    reached: Vec<std::sync::OnceLock<[[f64;2];2]>>,
    /// Each face's parameter box, grown (`grown_parameters`), and each sheet's face's surface cut
    /// down to it (`read_surface`), each read the first time it is asked for; no cut where the face
    /// is no sheet's or the box is the whole net.
    grown: Vec<std::sync::OnceLock<[[f64;2];2]>>,
    cut: Vec<std::sync::OnceLock<Option<Surface>>>,
    /// The faces' boxes, each grown by twice `Tol::both`, in a tree (`util::bvh`), for a solid of more
    /// than `INDEXED` faces: grown the first time a point is placed against it (`solid_place`), so
    /// that a point is read against the faces near it, not every face of a plate drilled ten
    /// thousand times.
    indexed: std::sync::OnceLock<Option<crate::util::bvh::Bvh<3>>>,
}

/// How many faces a solid has before `Located::solid_place` reads them through a tree of their
/// boxes: fewer are read box by box as cheaply.
const INDEXED: usize = 64;

/// **A face's parameter box `inner` grown toward `grown` only while its surface stays regular**
/// (#1013 T3, T4). On each side, the strip the growth adds is read on a 4 × 17 grid, across the
/// other parameter's grown range, its corners too. Where anywhere in it `S_u × S_v` falls below
/// half its least along the face's own edge there, or turns more than 60° from it at the edge
/// beside it, the growth that side is halved, until neither holds (twelve times at most).
///
/// A net may run on past its face into a fold (`S_u` vanishing along a row, a cuspidal edge), or
/// into an isolated singular point beside a corner of the face, within a sixteenth of the face's
/// parameters. Grown into either, the face was read on a stretch of net holding the singularity,
/// and a meeting traced there ran into it. The normal flips across a fold and turns about a
/// singular point however narrow the region where `S_u × S_v` is small (a pinch `(s³, t³, st)`, it
/// shrinks as the cube of the distance, and no grid sample need come near it). An edge of the
/// face's own at a pole reads nought there, and the face's growth is not held back by it.
fn regular_growth(surface: &Surface,inner: [[f64;2];2],mut grown: [[f64;2];2]) -> [[f64;2];2] {
    use crate::util::space::{cross,dot};
    let normal = |uv: Uv| { let (_,su,sv) = surface.d1(uv); cross(su,sv) };
    for k in 0..2 {
        let uv = |x: f64,w: f64| if k == 0 { [x,w] } else { [w,x] };
        for end in 0..2 {
            let edge = inner[k][end];
            let mut far = grown[k][end];
            if far == edge { continue }
            let [a,b] = grown[1-k];
            let ws: Vec<f64> = (0..=16).map(|j| a+(b-a)*j as f64/16.).collect();
            // the face's own edge, beside each sample: its normal, and its least size along the face
            let beside: Vec<V> = ws.iter().map(|&w| normal(uv(edge,w.clamp(inner[1-k][0],inner[1-k][1])))).collect();
            let reference = (0..=16).map(|j| { let [c,d] = inner[1-k]; norm(normal(uv(edge,c+(d-c)*j as f64/16.))) })
                .fold(f64::INFINITY,f64::min);
            for _ in 0..12 {
                let irregular = (1..=4).any(|i| ws.iter().zip(&beside).any(|(&w,&n0)| {
                    let n = normal(uv(edge+(far-edge)*i as f64/4.,w));
                    let size = norm(n);
                    size < 0.5*reference || dot(n,n0) < 0.5*size*norm(n0)
                }));
                if !irregular { break }
                far = edge+0.5*(far-edge);
            }
            grown[k][end] = far;
        }
    }
    grown
}

/// A face still to be read by `Located::nearest_foot`, the greatest the one that may stand nearest.
struct Closest { gap: f64,face: usize,tiled: bool }
impl Ord for Closest {
    fn cmp(&self,o: &Self) -> std::cmp::Ordering { o.gap.total_cmp(&self.gap).then(o.face.cmp(&self.face)) }
}
impl PartialOrd for Closest { fn partial_cmp(&self,o: &Self) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl PartialEq for Closest { fn eq(&self,o: &Self) -> bool { self.cmp(o).is_eq() } }
impl Eq for Closest {}

impl<'a> Located<'a> {
    /// A located boundary that keeps its own copy.
    pub fn owned(b: Brep,tol: f64) -> Located<'static> { Located::owned_within(b,Tol::new(tol)) }
    /// `owned` of a tolerance made (`Tol`): what the layer calls, its own in hand.
    pub(crate) fn owned_within(b: Brep,tol: Tol) -> Located<'static> {
        let (tol,coarse,drawn,rungs,space,tiles,seams,edge_space,size,whole,reached,grown,cut,indexed) = { let l = Located::within(&b,tol);
            (l.tol,l.coarse,l.drawn,l.rungs,l.space,l.tiles,l.seams,l.edge_space,l.size,l.whole,l.reached,l.grown,l.cut,l.indexed) };
        Located {b:std::borrow::Cow::Owned(b),tol,coarse,drawn,rungs,space,tiles,seams,edge_space,size,whole,reached,grown,cut,indexed}
    }
    pub fn new(b: &'a Brep,tol: f64) -> Located<'a> { Located::within(b,Tol::new(tol)) }
    /// `new` of a tolerance made (`Tol`): what the layer calls, its own in hand.
    pub(crate) fn within(b: &'a Brep,tol: Tol) -> Located<'a> { Located::boxed(b,tol,&|_| None) }

    /// `new`, each face's box in space taken from `known` where it has one (`face_box` where not):
    /// a face a Boolean carried whole has the box it had (#589).
    pub(crate) fn boxed(b: &'a Brep,tol: Tol,known: &dyn Fn(usize) -> Option<([f64;3],[f64;3])>) -> Located<'a> {
        let size = b.size();
        let coarse = (COARSE*size).max(tol.on_curve());
        let drawn = (0..b.faces().len()).map(|_| std::sync::OnceLock::new()).collect();
        let rungs = (0..b.faces().len()).map(|_| std::sync::OnceLock::new()).collect();
        let space = (0..b.faces().len()).map(|fi| known(fi).map_or_else(std::sync::OnceLock::new,std::sync::OnceLock::from)).collect();
        let tiles = b.faces().iter().map(|_| std::sync::OnceLock::new()).collect();
        let seams = b.faces().iter().map(Face::seams).collect();
        let edge_space = (0..b.edges().len()).map(|_| std::sync::OnceLock::new()).collect();
        let (grown,cut) = ((0..b.faces().len()).map(|_| std::sync::OnceLock::new()).collect(),(0..b.faces().len()).map(|_| std::sync::OnceLock::new()).collect());
        Located {b:std::borrow::Cow::Borrowed(b),tol,coarse,drawn,rungs,space,tiles,seams,edge_space,size,whole:std::sync::OnceLock::new(),reached:(0..b.faces().len()).map(|_| std::sync::OnceLock::new()).collect(),grown,cut,
            indexed:std::sync::OnceLock::new()}
    }

    fn outline(&self,fi: usize,bar: f64) -> Outline {
        let (b,f) = (&*self.b,&self.b.faces()[fi]);
        Outline::of(&f.surface,bar,f.loops.iter().map(|l| l.iter().map(|c| {
            let e = &b.edges()[c.edge.index()];
            let run = move |s: f64,_: Uv| {
                let t = if c.reversed { e.t[1]-(e.t[1]-e.t[0])*s } else { e.t[0]+(e.t[1]-e.t[0])*s };
                (c.pcurve.at(t,e,&f.surface,b.vertices()),e.point(t,b.vertices()))
            };
            (run,run_marks(&e.curve,e.t,!c.reversed,&c.pcurve),2.*e.tol())
        })))
    }

    /// Face `fi`'s outline and its parameter box, drawn once.
    fn drawn(&self,fi: usize) -> &(Outline,[Uv;2]) {
        self.drawn[fi].get_or_init(|| {
            let outline = self.outline(fi,self.coarse/8.);
            let mut bx = [[f64::INFINITY;2],[f64::NEG_INFINITY;2]];
            for p in outline.loops().iter().flatten() { for k in 0..2 { bx[0][k] = bx[0][k].min(p[k]); bx[1][k] = bx[1][k].max(p[k]); } }
            (outline,bx)
        })
    }

    /// **Face `fi`'s outline drawn at least as fine as `bar`**: on a ladder of bars, each half the
    /// last, down from the one it is first drawn to (`drawn`), each rung drawn once and kept. Which
    /// rung a point is read against is a function of its own bar, so the reading is too, whatever
    /// was asked before. Drawn to each point's own bar, a face was drawn whole again for every point
    /// near its edges — the hypoid gear's fan, one edge of it cut in 2¹⁵ chords, two thousand times
    /// over to bars alike to their ninth digit (#1041). Past the ladder's end, its finest.
    fn finer(&self,fi: usize,bar: f64) -> &Outline {
        let first = self.coarse/8.;
        let k = (0..RUNGS-1).find(|&k| first/(1u64<<(k+1)) as f64 <= bar).unwrap_or(RUNGS-1);
        let rungs = self.rungs[fi].get_or_init(|| Box::new(std::array::from_fn(|_| std::sync::OnceLock::new())));
        rungs[k].get_or_init(|| self.outline(fi,first/(1u64<<(k+1)) as f64))
    }

    /// The parameters of a point of face `fi`'s surface, on the branch of its periods its loops
    /// are drawn on.
    pub fn uv(&self,fi: usize,p: V) -> Uv {
        self.unwrapped(fi,self.foot(fi,p,self.middle(fi),None))
    }
    /// The middle of the box of face `fi`'s loops in its parameters.
    fn middle(&self,fi: usize) -> Uv {
        let bx = self.drawn(fi).1;
        [(bx[0][0]+bx[1][0])/2.,(bx[0][1]+bx[1][1])/2.]
    }
    /// Parameters of face `fi`'s surface on the branch of its periods nearest its loops' middle.
    fn unwrapped(&self,fi: usize,uv: Uv) -> Uv { unwrap(uv,self.middle(fi),self.b.faces()[fi].surface.periods()) }

    /// **Whether parameters `uv` lie within face `fi`'s loops**, drawn as `drawn` holds them, on any
    /// branch of its surface's periods the loops reach: a wall running more than a turn about its
    /// cylinder (a groove screwed a turn and more round a rod) holds a point on one branch and not on
    /// the next, and the branch nearest the loops' middle alone read it out of the face (#699).
    fn wound(&self,fi: usize,uv: Uv) -> bool {
        let f = &self.b.faces()[fi];
        let (outline,bx) = self.drawn(fi);
        let within = |uv: Uv| { let w = outline.winding(uv); if f.reversed { w < 0 } else { w > 0 } };
        if within(uv) { return true }
        f.surface.periods().iter().enumerate().any(|(k,per)| {
            let Some(per) = *per else { return false };
            if bx[1][k]-bx[0][k] <= per*(1.+TURN) { return false }
            let first = ((bx[0][k]-uv[k])/per).ceil();
            (0..).map(|i| uv[k]+(first+i as f64)*per).take_while(|&x| x <= bx[1][k])
                .any(|x| x != uv[k] && within(if k == 0 { [x,uv[1]] } else { [uv[0],x] }))
        })
    }

    /// **A point's foot on face `fi`'s surface, a function of the point and `hint` alone** (#1038):
    /// by Newton from `hint` (`Surface::foot_from`) where that stands within the tolerance of `p`;
    /// else `known` where it does; else the nearest of those and the surface's own foot read cold
    /// (`Surface::inverse_cold`), in that order among equals, taken on by Newton while it comes
    /// nearer, where that does or stands where the surface's chart is regular; else the nearest of
    /// it and Newton's from each point of a grid over the face's parameters, the first among
    /// equals. No foot a thread found before reaches it, so a place read from it is the same
    /// whatever was read first: on the hypoid's flank beside its fold, Newton from the fold rail's
    /// point stalls there (its rates parallel), 2.1e-6 off a point of the face 24 tolerances inside
    /// the rail, and the wall's inverse, warm from the last foot found, read the same point in the
    /// face or out of it by what was asked before.
    fn foot(&self,fi: usize,p: V,hint: Uv,known: Option<Uv>) -> Uv {
        let s = &self.b.faces()[fi].surface;
        // (each foot with its distance from `p`; of several the nearest, the first among equals)
        let read = |uv: Uv| (uv,distance(s.point(uv),p));
        let on = |x: &(Uv,f64)| x.1 <= self.tol.length();
        let by = |x: &(Uv,f64),y: &(Uv,f64)| x.1.total_cmp(&y.1);
        let newton = s.foot_from(p,hint).map(read);
        if let Some((uv,_)) = newton.filter(on) { return uv }
        let known = known.map(read);
        if let Some((uv,_)) = known.filter(on) { return uv }
        // (each Newton taken on from where it stopped while that comes nearer: beside a fold it
        // closes in a little a step, and stops at its count of steps short of the foot — on the
        // flank, 2.8e-7 off a point 6 tolerances inside the fold rail, settled taken on)
        let settled = |mut x: (Uv,f64)| { for _ in 0..8 {
            if on(&x) { break }
            match s.foot_from(p,x.0).map(read) { Some(next) if next.1 < x.1 => x = next,_ => break }
        } x };
        let cold = read(s.inverse_cold(p));
        let found = newton.into_iter().chain(known).chain(Some(cold)).min_by(by).unwrap();
        if on(&found) { return found.0 }
        // (off the surface, a foot where its chart is regular is the foot: the grid is for one
        // stalled where the surface's rates run parallel, a fold's or a pinch's)
        let found = settled(found);
        if on(&found) || s.area_factor(found.0) > crate::util::fmath::HALF_READ { return found.0 }
        // (none on `p`: Newton from each point of a grid over the face's own parameters, the
        // nearest kept — beside a fold, Newton from the fold's side stalls on it, its rates
        // parallel: the hypoid's flank, its wall's search starting on the fold rail at `u = 0`,
        // settled 1.9e-6 off a point of the face 2.0e-6 from the rail, the face's middle 2e-5 off)
        let [lo,hi] = self.drawn(fi).1;
        const GRID: usize = 6;
        let at = |i: usize,k: usize| lo[k]+(hi[k]-lo[k])*i as f64/GRID as f64;
        let grid = (0..=GRID).flat_map(|i| (0..=GRID).map(move |j| [at(i,0),at(j,1)]))
            .filter_map(|g| s.foot_from(p,g)).map(read).map(settled);
        std::iter::once(found).chain(grid).min_by(by).unwrap().0
    }

    /// **Face `fi`'s parameter box, grown to hold it** (`Margin::Whole`: by a
    /// sixteenth each way, or to a whole period), within its surface's domain
    /// (`meeting::within_domain`), read once; a sheet's grown each way only while its net stays
    /// regular (`regular_growth`).
    pub(crate) fn grown_parameters(&self,fi: usize) -> [[f64;2];2] {
        *self.grown[fi].get_or_init(|| {
            let f = &self.b.faces()[fi];
            let grown = super::meeting::within_domain(&f.surface,super::topo::holding(&f.surface,self.parameters(fi)));
            if !matches!(f.surface,Surface::BSpline(..)) { return grown }
            regular_growth(&f.surface,self.parameters(fi),grown)
        })
    }
    /// The box of face `fi`'s parameters its loops reach, as sampled (`Brep::parameters`), read
    /// once: every face of another solid it is met with seeds its search from it.
    pub(crate) fn parameters(&self,fi: usize) -> [[f64;2];2] { *self.reached[fi].get_or_init(|| self.b.parameters(&self.b.faces()[fi],Margin::None)) }

    /// **The surface face `fi`'s crossings are read on** (#1013): a sheet's net cut down to the
    /// face's grown parameter box (`grown_parameters`; `Net::segment`: the same surface at the same
    /// parameters), a face family's wall to its grown stretch of the interval (`Sheet::restricted`),
    /// else the face's own surface. A net may run on well past its face, folded back
    /// past a cuspidal edge: a line's crossings were isolated over the whole of it, where the fold
    /// leaves the search nothing to contract (a ray reading a block under a folded patch, 2.2 s a
    /// Boolean against 0.02 s on the net cut down), and none past the face's parameters is a
    /// crossing of the face.
    pub fn read_surface(&self,fi: usize) -> &Surface {
        let f = &self.b.faces()[fi];
        let cut = self.cut[fi].get_or_init(|| {
            let [u,v] = self.grown_parameters(fi);
            if !(u[1] > u[0] && v[1] > v[0]) { return None }
            match &f.surface {
                Surface::BSpline(frame,net) => (net.domain() != [u,v]).then(|| Surface::BSpline(*frame,std::sync::Arc::new(net.segment(u,v)))),
                // a wall over the face's own stretch of its interval (`Sheet::restricted`: the
                // same wall at the same parameters): an edge whose end the wall passes through
                // tangentially at an instant past the face — a vertex's path where a face's
                // contact reaches the vertex, which the envelope touches there — leaves the search
                // over the whole wall a double root it cannot prove, and none past the face's
                // stretch is a crossing of the face
                Surface::Defined(frame,d) if let Some(w) = d.of::<crate::family::Sheet>() && !w.is_ring() => {
                    let [a,b] = w.span();
                    let v = [v[0].max(a),v[1].min(b)];
                    if !(v[1] > v[0]) || (v[0] <= a && v[1] >= b) { return None }
                    let cut = w.restricted(v).ok()?;
                    let cut = if w.is_layered() { cut.layered() } else { cut };
                    Some(Surface::Defined(*frame,crate::geom::DefinedSurface::new(cut)))
                }
                _ => None,
            }
        });
        cut.as_ref().unwrap_or(&f.surface)
    }

    /// **Face `fi`'s outward normal at `p`**, read on the surface its crossings are read on
    /// (`read_surface`): a face family's wall folded back past a cuspidal edge holds a second
    /// layer at the same point, and a foot found on the whole wall may settle on that one, its
    /// normal turned against the face's (a 14-tooth helical rack's flank, a fold's rail beside
    /// the face: a face read turned against its solid that is not); none where the surface has
    /// none (a pole).
    pub fn outward(&self,fi: usize,p: V) -> Option<V> {
        let s = self.read_surface(fi);
        let n = s.normal(s.inverse(p))?;
        Some(if self.b.faces()[fi].reversed { n.map(|x| -x) } else { n })
    }

    /// Face `fi`'s box in space (`face_box`).
    pub fn face_box(&self,fi: usize) -> ([f64;3],[f64;3]) { *self.space[fi].get_or_init(|| face_box(&self.b,fi)) }

    /// Edge `e`'s box in space (`edge_box`).
    fn edge_box(&self,e: usize) -> ([f64;3],[f64;3]) { *self.edge_space[e].get_or_init(|| edge_box(&self.b,e,self.size)) }

    /// The solid's size (`Brep::size`).
    pub(crate) fn size(&self) -> f64 { self.size }

    /// The box the faces' boxes fill.
    fn whole(&self) -> ([f64;3],[f64;3]) {
        *self.whole.get_or_init(|| {
            let mut whole = super::geom::EMPTY;
            for fi in 0..self.space.len() { super::geom::widen(&mut whole,self.face_box(fi)) }
            whole
        })
    }

    /// **Face `fi`'s box in its surface's parameters**: its loops' outline's, on the branch of its
    /// periods they are drawn on (`uv`).
    pub fn parameter_box(&self,fi: usize) -> [Uv;2] { self.drawn(fi).1 }

    /// **Whether the parameters `uv` lie in face `fi`**, read off its loops' outline in its
    /// parameters by their winding, on the branch they are drawn on (`uv`); no point is read in space.
    pub fn holds_parameters(&self,fi: usize,uv: Uv) -> bool {
        let winding = self.drawn(fi).0.winding(uv);
        if self.b.faces()[fi].reversed { winding < 0 } else { winding > 0 }
    }

    /// How far edge `e`'s box is from `p`: no point of the edge is nearer.
    pub fn edge_gap(&self,e: u32,p: V) -> f64 {
        let g = gap(self.edge_box(e as usize),p);
        // a long spline's spans boxed each (its stretch lies within its whole curve's), less the
        // edge's tolerance and the hair its box is grown by
        let edge = &self.b.edges()[e as usize];
        match &edge.curve {
            EdgeCurve::Curve(Curve::BSpline(c)) => crate::nurbs::BSpline::gap_indexed(c,p)
                .map_or(g,|s| g.max(s-edge.tol()-part::PART*self.size.max(1.))),
            _ => g,
        }
    }

    /// How far face `fi`'s box is from `p`: no point of the face or its edges is nearer.
    pub fn face_gap(&self,fi: usize,p: V) -> f64 { gap(self.face_box(fi),p) }

    /// **How far face `fi` is from `p` at least, read tile by tile**: `face_gap`, or where `p` is
    /// nearer another tile of the face's surface than that (`TILES` a side over the parameters its
    /// loops reach, each boxed by its enclosure), the nearest tile's box. A wall bending half way
    /// round a hull fills a box the size of the hull, and a point across the deck from it is within
    /// that box; no tile of it is near. For whoever asks of a face often: the tiles are read once.
    pub fn patch_gap(&self,fi: usize,p: V) -> f64 {
        let whole = self.face_gap(fi,p);
        let tiles = self.tiles[fi].get_or_init(|| self.tiled(fi));
        if tiles.is_empty() { return whole }
        tiles.iter().map(|&t| gap(t,p)).fold(f64::INFINITY,f64::min).max(whole)
    }

    /// Face `fi`'s tiles (`patch_gap`), each grown by what its edges and its reading may stand off
    /// its surface; none for a plane's (as near its box as any tile), and none where an enclosure
    /// does not bound one.
    fn tiled(&self,fi: usize) -> Vec<([f64;3],[f64;3])> {
        /// The tiles a side: one is an eighth of the face's length, of the order of its width.
        const TILES: usize = 8;
        let f = &self.b.faces()[fi];
        if f.loops.is_empty() || matches!(f.surface,Surface::Plane(_)) { return Vec::new() }
        let range = self.b.parameters(f,Margin::Step);
        let pad = f.loops.iter().flatten().map(|c| self.b[c.edge].tol()).fold(self.tol.length(),f64::max);
        let cell = |k: usize,i: usize| { let [lo,hi] = range[k]; let at = |j: usize| lo+(hi-lo)*j as f64/TILES as f64; [at(i),at(i+1)] };
        let mut out = Vec::with_capacity(TILES*TILES);
        for i in 0..TILES { for j in 0..TILES {
            let at = crate::enclose::Enclosed::enclose(&f.surface,[cell(0,i),cell(1,j)]).at;
            let [Some(x),Some(y),Some(z)] = at.map(|x| x.bounds()) else { return Vec::new() };
            let b = [x,y,z];
            out.push((b.map(|[lo,_]| lo-pad),b.map(|[_,hi]| hi+pad)));
        } }
        out
    }

    /// The faces' boxes in a tree, grown by twice `Tol::on_curve` (past what any reading of them grows
    /// them by, so the tree's slabs, read in another order of rounding, leave out none it would
    /// keep): none where the solid has too few faces to index.
    fn index(&self) -> Option<&crate::util::bvh::Bvh<3>> {
        self.indexed.get_or_init(|| (self.space.len() > INDEXED).then(|| { let grow = 2.*self.tol.on_curve();
            crate::util::bvh::Bvh::new((0..self.space.len()).map(|fi| self.face_box(fi)).map(|(lo,hi)| crate::util::bvh::Bounds {lo:lo.map(|x| x-grow),hi:hi.map(|x| x+grow)})) }))
            .as_ref()
    }

    /// The faces that may stand within the tolerance of `p`, in their order: those whose boxes
    /// in the tree hold it, so a point is not read against every face of a solid of thousands, or
    /// every face where the solid has too few to index. A caller reads each box (`face_gap`).
    pub(crate) fn faces_near(&self,p: V) -> Vec<usize> {
        let Some(tree) = self.index() else { return (0..self.space.len()).collect() };
        let mut found = Vec::new();
        tree.query_box(crate::util::bvh::Bounds {lo:p,hi:p},|fi| found.push(fi));
        found.sort_unstable();
        found
    }

    /// The point of an edge nearest `p`: its parameter and distance.
    pub fn nearest(&self,e: u32,p: V) -> (f64,f64) {
        let e = &self.b.edges()[e as usize];
        nearest_on(&e.curve,e.t,self.b.vertices()[e.v[0].index()].p,p)
    }

    /// `nearest`, where the edge comes within `reach` of `p`.
    pub(crate) fn nearest_within(&self,e: u32,p: V,reach: f64) -> Option<(f64,f64)> {
        let e = &self.b.edges()[e as usize];
        nearest_within(&e.curve,e.t,self.b.vertices()[e.v[0].index()].p,p,reach)
    }

    /// **Whether face `fi` holds `p`, a point of a surface the same as the face's** (`ssi::same`):
    /// in the face (`face_place`), which holds a point only on the face's own patch where its
    /// surface has a rim. A sheet lying in a plane is that plane over its patch alone (#780 C4):
    /// past the patch a point's foot is clamped to its edge, which the face's loop may run along,
    /// and read there the point would be in the face.
    pub(crate) fn face_holds(&self,fi: usize,p: V) -> bool { self.face_place(fi,p) == Place::In }

    /// **Whether face `fi` is clear of every point of its surface within `r` of `p`**, a point of
    /// that surface (#961): `p` outside the face, and every edge of its loops — a seam and an
    /// apex among them — farther than `ssi::disc_reach(r)` from `p` by its box. Each such point
    /// is joined to `p` along the surface within that reach, so were one in the face the path
    /// would cross its boundary there. `false` where the reach is not established, or the face's
    /// boundary comes within it: a point beside a face's edge is never read as clear of it.
    pub fn face_clear(&self,fi: usize,p: V,r: f64) -> bool {
        let f: &Face = &self.b.faces()[fi];
        let Some(reach) = super::ssi::disc_reach(&f.surface,p,r) else { return false };
        f.loops.iter().flatten().all(|c| self.edge_gap(c.edge.raw(),p) > reach) && self.face_place(fi,p) == Place::Out
    }

    /// Where a point of face `fi`'s surface stands against the face: `On` within `tol` of its
    /// boundary. A seam (an edge the face uses twice, once each side) is no boundary: a point on
    /// one, away from every other edge, is in the face.
    pub fn face_place(&self,fi: usize,p: V) -> Place {
        let f: &Face = &self.b.faces()[fi];
        // where every edge's box is farther than the near-edge reading reaches, the winding
        // decides, as it would with every edge measured
        let near = self.coarse.max(2.*self.drawn(fi).0.sag());
        // a point past a patch's rim, on its surface's extension, is on no point of the face (#780
        // L1: a pipe entered stretch by stretch runs on smoothly into the next stretch, whose points
        // the inverse clamps onto their shared circle, read there as in the face — a ray crossing
        // the pipe beside the circle counted on both): its foot off it by more than the tolerance,
        // read from the parameters in hand and held to the surface's own foot read cold before
        // refused (`foot`, which reads it wherever Newton's from those parameters is off)
        let past = |uv: Uv| f.surface.bounded() && distance(f.surface.point(uv),p) > self.tol.max(part::PART*(1.+norm(p))).length();
        if f.loops.iter().flatten().all(|c| self.edge_gap(c.edge.raw(),p) > near) {
            let uv = self.uv(fi,p);
            if past(uv) { return Place::Out }
            return if self.wound(fi,uv) { Place::In } else { Place::Out }
        }
        let mut closest: Option<(f64,&super::topo::Coedge,f64)> = None;
        let mut boundary = f64::INFINITY;
        // (whether a degenerate edge, a pole or an apex, is within the near-edge reading's reach)
        let mut pole = false;
        for l in &f.loops { for c in l {
            // (an edge farther than any reading below asks for is as far as any other)
            let (t,d) = self.nearest_within(c.edge.raw(),p,near.max(self.tol.length())).unwrap_or((0.,f64::INFINITY));
            if !self.seams[fi].contains(&c.edge) { boundary = boundary.min(d); }
            if closest.is_none_or(|(best,_,_)| d < best) { closest = Some((d,c,t)); }
            pole |= d <= near && matches!(self.b.edges()[c.edge.index()].curve,EdgeCurve::Degenerate);
        } }
        let Some((d,c,t)) = closest else { return Place::Out };
        if boundary <= self.tol.length() { return Place::On }
        if d <= self.tol.length() { return Place::In }
        let uv = self.uv(fi,p);
        // (past the rim, however near its edge)
        if past(uv) { return Place::Out }
        let e = &self.b.edges()[c.edge.index()];
        // near a pole or an apex, a degenerate edge, every edge of the face meets in space, so the
        // nearest there need be no nearest in the face's parameters: a point of a cone's other nappe
        // just past its apex was read beside its seam and in the face (#721 G5). There the
        // parameters decide, the loops drawn in them
        // **a seam is read by its sides only where the point is beside it in the face's
        // parameters**: near one in space is not near it there — round a cylinder as thin as
        // the near-edge reading's reach every point is near its seam, and the point opposite it,
        // half a period from each of its uses, was read beside neither and out of the face (a
        // block bored 2e-5 across refused, its bore's rim read off its wall); farther than a
        // quarter period round from it, the winding of the loops, which run along both its uses,
        // decides
        let periods = f.surface.periods();
        let far_round = || self.seams[fi].contains(&c.edge) && f.loops.iter().flatten().filter(|u| u.edge == c.edge).all(|u| {
            let q = u.pcurve.at(t,e,&f.surface,self.b.vertices());
            let w = unwrap(uv,q,periods);
            periods.iter().enumerate().any(|(k,per)| per.is_some_and(|per| (w[k]-q[k]).abs() > per/4.))
        });
        if !pole && d <= near && t > e.t[0] && t < e.t[1] && !far_round() {
            // near one edge's interior: which side of it, in the face's parameters — the point
            // on the branch beside each use of the edge (a seam is used twice, once each side of
            // the face), inside if beside any use it is on the face's side
            let hint = f.loops.iter().flatten().find(|u| u.edge == c.edge).map_or(uv,|u| u.pcurve.at(t,e,&f.surface,self.b.vertices()));
            // The closest edge in space can be on the other leaf of a
            // folded sheet. A side test there is local only if we can
            // reach the query without crossing another trim. The open
            // ball about p through the closest edge is free of trims.
            // Reject the shortcut if the straight UV path starts away
            // from that ball or has already left it at halfway
            // (lean/TrimLocality.lean). Keep the query's own UV branch.
            // (an image of a round surface folds as a sheet does: the wall an upright mill's rim
            // makes down a tenth of a degree is 6 mm across and a hundredth thick, #931)
            let folds = f.surface.sheet() || matches!(f.surface,Surface::Affine(_));
            if folds && !self.seams[fi].contains(&c.edge) {
                let w = unwrap(uv,hint,periods);
                let (x,su,sv) = f.surface.d1(hint);
                let tangent = add(scale(su,w[0]-hint[0]),scale(sv,w[1]-hint[1]));
                let mid = [(hint[0]+w[0])/2.,(hint[1]+w[1])/2.];
                if dot(tangent,sub(p,x)) < 0. || distance(f.surface.point(mid),p) >= d {
                    // Reserve half the clearance for inverse error and
                    // half for the sampled sag (TrimLocality.clear).
                    // Redraw only if the cached chords are too coarse.
                    let coarse = &self.drawn(fi).0;
                    let outline = if d > 2.*coarse.sag() { coarse } else { self.finer(fi,d/8.) };
                    if d > 2.*outline.sag() && 2.*distance(f.surface.point(uv),p) <= d {
                        let winding = outline.winding(uv);
                        let inside = if f.reversed { winding < 0 } else { winding > 0 };
                        return if inside { Place::In } else { Place::Out }
                    }
                }
            }
            let raw = self.foot(fi,p,hint,Some(uv));
            let inside = f.loops.iter().flatten().filter(|u| u.edge == c.edge).any(|u| {
                let (q,mut dq) = u.pcurve.at_and_derivative(t,e,&f.surface,self.b.vertices());
                if u.reversed { dq = [-dq[0],-dq[1]]; }
                beside(f,q,dq,raw)
            });
            return if inside { Place::In } else { Place::Out }
        }
        if self.wound(fi,uv) { Place::In } else { Place::Out }
    }

    /// **The signed distance from `p` to the solid's boundary, where that is within `reach`**:
    /// negative inside. The nearest of each face's foot of `p` (`uv`), where the face holds it,
    /// and of each edge's nearest point (`nearest`, its ends the vertices), over the faces whose
    /// boxes come within `reach`; signed by the outward normal there where the nearest point lies
    /// within a face, and by `solid_place` where it lies on an edge or a vertex, where the faces
    /// there disagree. None where nothing of the boundary is within `reach`, or where the point is
    /// on it to the tolerance and `solid_place` reads it `On`. A foot is Newton's, near the point:
    /// held to a reach within which each face's nearest point is its foot.
    pub fn signed_near(&self,p: V,reach: f64) -> Option<f64> { self.nearest_feature(p,reach).map(|n| n.signed) }

    /// **`signed_near` and where on the boundary it is read** (`Nearest`): the feature of the
    /// solid nearest `p` within `reach` — a face and the parameters of its point, or an edge and
    /// the place along it (an end of it where the vertex is nearest) — and that point.
    pub fn nearest_feature(&self,p: V,reach: f64) -> Option<Nearest> { self.nearest_read(p,reach,None) }

    /// **`nearest_feature` where the distances read before are kept** (`Feet`): a point read along a
    /// path, at instants close together, asks only the faces and edges that may have come nearer.
    pub(crate) fn nearest_warm(&self,p: V,reach: f64,feet: &mut Feet) -> Option<Nearest> {
        self.nearest_read(p,reach,Some(feet))
    }

    /// **How far `p` stands from the boundary, where that is within `reach`**, and the feature
    /// read there: `nearest_feature`'s distance, unsigned — read on the boundary too, where
    /// `nearest_feature` gives none (a point on an edge, whose side `solid_place` reads `On`).
    pub(crate) fn nearest_unsigned(&self,p: V,reach: f64) -> Option<(f64,Feature)> {
        self.nearest_foot(p,reach,None,None).map(|(d,feature,_,_)| (d,feature))
    }

    fn nearest_read(&self,p: V,reach: f64,feet: Option<&mut Feet>) -> Option<Nearest> {
        let (d,feature,at,side) = self.nearest_foot(p,reach,feet,None)?;
        let outside = match side.or_else(|| match feature { Feature::Edge {edge,t} => self.edge_side(edge,t,sub(p,at)),_ => None }) {
            Some(out) => out,
            None => match self.solid_place(p) { Place::In => false,Place::Out => true,Place::On => return None },
        };
        Some(Nearest {signed:if outside { d } else { -d },feature,at})
    }

    /// The unsigned foot on one closed face, including all its edges.
    /// Exclusion of a moving point has to allow a different supporting
    /// ball for each wall at a reentrant corner.
    pub(crate) fn face_foot(&self,fi: usize,p: V,feet: &mut Feet) -> Option<(f64,V)> {
        self.nearest_foot(p,f64::INFINITY,Some(feet),Some(fi)).map(|(d,_,at,_)| (d,at))
    }

    /// The nearest feature's distance, the feature, its point and the side its face's normal reads.
    fn nearest_foot(&self,p: V,reach: f64,mut feet: Option<&mut Feet>,only: Option<usize>) -> Option<(f64,Feature,V,Option<bool>)> {
        if let Some(f) = feet.as_deref_mut() {
            if f.faces.len() != self.b.faces().len() { f.faces = vec![None;self.b.faces().len()] }
            if f.edges.len() != self.b.edges().len() { f.edges = vec![None;self.b.edges().len()] }
        }
        let tol = self.tol.length();
        // (the nearest distance, its feature and point, and whether `p` stands outside, where the
        // face's normal says)
        let mut best: Option<(f64,Feature,V,Option<bool>)> = None;
        let mut seen: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
        // The faces nearest by their boxes first. A box bounds its face and the edges about it, so
        // once one stands beyond the nearest found, so does all that is left.
        // Where many points are asked for (`feet`), a face reached goes back at its tiles' distance
        // (`patch_gap`), its foot looked for once no other face stands nearer.
        let mut near: std::collections::BinaryHeap<_> = only.map_or(0..self.b.faces().len(),|i| i..i+1)
            .map(|fi| {
                // (an edge stands off its face's surface by its tolerance at most)
                let read = feet.as_deref().and_then(|w| w.faces[fi]).map_or(0.,|h| {
                    h.gap(p)-self.b.faces()[fi].loops.iter().flatten().map(|c| self.b[c.edge].tol()).fold(tol,f64::max)
                });
                (fi,gap(self.face_box(fi),p).max(read))
            })
            .map(|(fi,gap)| Closest {gap,face:fi,tiled:feet.is_none() || only.is_some()})
            .filter(|b| b.gap <= reach).collect();
        while let Some(Closest {gap:g,face:fi,tiled}) = near.pop() {
            if best.as_ref().is_some_and(|b| g > b.0) { break }
            if !tiled {
                let g = self.patch_gap(fi,p).max(g);
                if g <= reach { near.push(Closest {gap:g,face:fi,tiled:true}) }
                continue
            }
            let f = &self.b.faces()[fi];
            // (a cone's or a torus's two feet, one each side of its axis, are closed forms)
            let two = matches!(f.surface,Surface::Cone(..) | Surface::Torus(..));
            let across = if two { f.surface.feet(p)[1] } else { None };
            let uv = self.uv(fi,p);
            let q = f.surface.point(uv);
            let d = distance(p,q);
            if let Some(w) = feet.as_deref_mut() { w.faces[fi] = Some(Foot {from:p,d}) }
            // (many points asked for, the foot's parameters in hand: held by the winding of the face's loops drawn
            // in them where every edge's box stands farther than `face_place`'s near reading, as
            // there; nearer, by `face_place` itself, the edges measured — beside a concave run of
            // the boundary the drawing's chords bulge past the edge by their sag, and a foot a hair
            // past it, held, read a point beyond the edge inside the solid, #880 N8)
            // (read only for a foot nearer than any found)
            let run_on = feet.is_some();
            let held = |uv: Uv,q: V| if run_on {
                let near = self.coarse.max(2.*self.drawn(fi).0.sag());
                if f.loops.iter().flatten().all(|c| self.edge_gap(c.edge.raw(),q) > near) {
                    self.wound(fi,uv)
                } else { self.face_place(fi,q) == Place::In }
            } else { self.face_place(fi,q) == Place::In };
            // (a face trimmed away from the nearest point of its cone or torus may hold the foot
            // across the axis, the next nearest)
            let next = across.map(|uv| { let q = f.surface.point(uv); (self.unwrapped(fi,uv),q,distance(p,q)) });
            for (uv,q,d) in std::iter::once((uv,q,d)).chain(next) {
                if d > reach || best.as_ref().is_some_and(|b| d >= b.0) { break }
                if !held(uv,q) { continue }
                let n = f.surface.normal(uv).map(|n| if f.reversed { scale(n,-1.) } else { n });
                best = Some((d,Feature::Face {face:fi,uv},q,n.map(|n| dot(sub(p,q),n) >= 0.)));
                break
            }
            for c in f.loops.iter().flatten() {
                let ei = c.edge.index();
                if !seen.insert(ei) { continue }
                // (an edge whose box stands beyond the reach, or beyond the nearest found, is
                // not read)
                let g = gap(self.edge_box(ei),p);
                if g > reach || best.as_ref().is_some_and(|b| g >= b.0) { continue }
                let e = &self.b.edges()[ei];
                let last = feet.as_deref().and_then(|w| w.edges[ei]);
                if last.zip(best.as_ref()).is_some_and(|(h,b)| h.gap(p) > b.0+tol) { continue }
                let (t,d) = self.nearest(c.edge.raw(),p);
                if let Some(w) = feet.as_deref_mut() { w.edges[ei] = Some(Foot {from:p,d}) }
                if d <= reach && best.as_ref().is_none_or(|b| d < b.0) {
                    let q = match &e.curve {
                        EdgeCurve::Curve(curve) => curve.point(t),
                        EdgeCurve::Degenerate => self.b.vertices()[e.v[0].index()].p,
                    };
                    best = Some((d,Feature::Edge {edge:ei,t},q,None))
                }
            }
        }
        best
    }

    /// **Which side of the solid a point stands whose nearest point of the boundary is `t`
    /// inside edge `edge`, off it by `off`**: by the edge's pseudo-normal there, the sum of its
    /// faces' outward normals (Bærentzen and Aanæs): outside where `off` leans along it. `None` at
    /// an end of the edge (a vertex's pseudo-normal weighs its faces by their angles there), on
    /// an edge some face does not hold twice in all, or where `off` stands square to it within
    /// a thousandth.
    fn edge_side(&self,edge: usize,t: f64,off: V) -> Option<bool> {
        let e = &self.b.edges()[edge];
        if !(t > e.t[0] && t < e.t[1]) { return None }
        let mut sum = [0.;3];
        let mut uses = 0;
        for f in self.b.faces() {
            for u in f.loops.iter().flatten().filter(|u| u.edge.index() == edge) {
                let uv = u.pcurve.at(t,e,&f.surface,self.b.vertices());
                let n = f.surface.normal(uv)?;
                sum = crate::util::space::add(sum,if f.reversed { scale(n,-1.) } else { n });
                uses += 1;
            }
        }
        let lean = dot(off,sum);
        (uses == 2 && lean.abs() > SQUARE*norm(off)*norm(sum)).then_some(lean > 0.)
    }

    /// The faces a point of space is on, within `tol` of each, in their order.
    fn faces_at(&self,p: V) -> impl Iterator<Item = usize> + '_ {
        self.faces_near(p).into_iter().filter(move |&fi| {
            let f = &self.b.faces()[fi];
            // (a face whose box stands farther than the tolerance holds no point on it: its
            // surface's distance not asked, which a fitted sheet reads by searching its poles)
            let (lo,hi) = self.face_box(fi);
            if (0..3).any(|k| p[k] < lo[k]-self.tol.length() || p[k] > hi[k]+self.tol.length()) { return false }
            // a net's: where no span's box (its Bézier points', `net_index`) stands within it
            near_net(&f.surface,p,self.tol) && f.surface.implicit(p).abs() <= self.tol.length() && self.face_place(fi,p) != Place::Out
        })
    }

    /// Where a point of space stands against the solid: `On` within `tol` of a face, otherwise by
    /// the parity of the faces a ray from it crosses (a ray grazing an edge or touching a face, or
    /// one whose reading against a face was refused, is abandoned for another direction).
    pub fn solid_place(&self,p: V) -> Place {
        if self.faces_at(p).next().is_some() { return Place::On }
        // past the box the faces fill no face stands: a point off it is outside, and a ray from a
        // point within it need reach only out of it. The ways out tried shortest first: from a hub
        // inside a gear's ring, a ray along the axis leaves by its own faces, where one across it
        // read every tooth's sheet
        if gap(self.whole(),p) > self.tol.length() { return Place::Out }
        let (lo,hi) = { let (lo,hi) = self.whole(); (lo.map(|x| x-self.tol.length()),hi.map(|x| x+self.tol.length())) };
        const DIRECTIONS: [V;5] = [[0.5773,0.6124,0.5402],[-0.3172,0.8123,-0.4893],[0.7071,-0.3162,0.6325],
            [-0.6412,-0.5123,0.5712],[0.1234,-0.4321,-0.8934]];
        let mut ways = DIRECTIONS.map(|d| { let d = scale(d,1./norm(d)); (line_in_box(p,d,[0.,f64::INFINITY],(lo,hi)).map_or(0.,|s| s[1]),d) });
        ways.sort_by(|a,b| a.0.total_cmp(&b.0));
        for (exit,d) in ways {
            if let Some(at) = self.crossed(p,d,exit+self.tol.length()+part::PART*self.size) {
                return if at.len()%2 == 1 { Place::In } else { Place::Out }
            }
        }
        Place::On
    }

    /// **The side of the solid's boundary a point within the tolerance of it truly stands**, and how
    /// far off: behind the faces it is `On` (`In`) or before them (`Out`), by the nearest, and none
    /// where another of them says otherwise.  `solid_place` reads such a point as `On`, which is
    /// what it is to every rule that joins; this says of a piece already cut apart from those faces
    /// which side of them it is the piece of.
    pub(crate) fn side_of_boundary(&self,p: V) -> Option<(Place,f64)> {
        let mut read: Vec<(Place,f64)> = Vec::new();
        for fi in self.faces_at(p) {
            let s = &self.b.faces()[fi].surface;
            let off = dot(sub(p,s.point(s.inverse(p))),self.outward(fi,p)?);
            read.push((if off < 0. { Place::In } else { Place::Out },off.abs()));
        }
        let &(place,off) = read.iter().min_by(|a,b| a.1.total_cmp(&b.1))?;
        read.iter().all(|r| r.0 == place).then_some((place,off))
    }

    /// **How far along `d` (a unit direction) from `p` the solid's boundary is last crossed**,
    /// within `reach`: from there to `reach` the ray is on one side of it.  One ray read, where
    /// halving a stretch between a point in and a point out reads a ray at every step. `None` where
    /// it is crossed nowhere there, or where the ray grazes an edge or a face or a reading of it is
    /// refused.
    pub fn last_crossed(&self,p: V,d: V,reach: f64) -> Option<f64> {
        self.crossed(p,d,reach)?.into_iter().max_by(f64::total_cmp)
    }

    /// Where a ray from `p` along the unit direction `d` crosses the solid's faces within `reach`,
    /// past the tolerance, in no order; `None` where it lies along or touches a face, meets one's
    /// edge, or a reading of it is not proved.
    fn crossed(&self,p: V,d: V,reach: f64) -> Option<Vec<f64>> {
        let ray = Curve::Line {p,d};
        let mut out = Vec::new();
        // the faces whose boxes a line from `p` along `d` meets within `[0, reach]`, in their
        // order (every face, where the solid has too few to index)
        let crossed: Vec<usize> = match self.index() {
            Some(tree) => { let mut found = Vec::new(); tree.query_ray(p,d,0.,reach,|fi| found.push(fi)); found.sort_unstable(); found }
            None => (0..self.space.len()).collect(),
        };
        for fi in crossed {
            // (a face whose box the ray misses is crossed nowhere: its surface is not cut for it)
            let (lo,hi) = self.face_box(fi);
            if line_in_box(p,d,[0.,reach],(lo.map(|x| x-self.tol.both()),hi.map(|x| x+self.tol.both()))).is_none() { continue }
            match within(&ray,[0.,reach],self.read_surface(fi),Tol::new(self.tol.root()),self.face_box(fi),self.tol.length(),None) {
                // lying along a face, or a reading not proved (#814 P3): another direction
                Meets::Along | Meets::Refused(_) => return None,
                Meets::At(roots) => for (t,touch) in roots {
                    if t <= self.tol.length() { continue }
                    match self.face_place(fi,add(p,scale(d,t))) {
                        Place::Out => {}
                        Place::On => return None,
                        Place::In => { if touch { return None } out.push(t); }
                    }
                },
            }
        }
        Some(out)
    }
}

/// **A point well inside each of the faces `faces` of `b`**, on its surface, in their order: the
/// middle of the largest of its triangles in a mesh of those faces put on the surface, the first such middle (largest first) the face
/// holds (`Located::face_place`) — so the face is named again, in another build of the same solid,
/// by a point of it (`faces_through`), whatever order that build's faces stand in.  `None` for a
/// face none of whose triangles' middles it holds.
pub fn face_points(b: &Brep,faces: &[usize]) -> Result<Vec<Option<V>>,KernelError> {
    if faces.is_empty() { return Ok(Vec::new()) }
    let size = b.size();
    let (m,_) = super::mesh::mesh_with(b,size*MESHED,0.2,&|fi| faces.contains(&fi),None)?;
    let mut of: Vec<Vec<(f64,V)>> = vec![Vec::new();b.faces().len()];
    for (t,&fi) in m.tris.iter().zip(&m.of) {
        let [a,c,e] = t.map(|i| m.pts[i as usize]);
        let area = norm(super::util::space::cross(sub(c,a),sub(e,a)));
        if let Some(list) = of.get_mut(fi as usize) { list.push((area,scale(add(add(a,c),e),1./3.))); }
    }
    let located = Located::new(b,super::geom::tolerance(size));
    Ok(faces.iter().map(|&fi| {
        let mut list = std::mem::take(&mut of[fi]);
        list.sort_by(|x,y| y.0.total_cmp(&x.0));
        let surface = &b.faces()[fi].surface;
        list.into_iter().take(16).map(|(_,c)| surface.point(surface.inverse(c))).find(|&p| located.face_holds(fi,p))
    }).collect())
}

/// **The face of `b` through each of the points `on`**: one whose box holds it within the
/// tolerance, on whose surface it lies, and that holds it (`Located::face_place`) — the faces
/// `face_points` named, in this build of the solid.  Refused, naming the point, where no face is.
pub fn faces_through(b: &Brep,on: &[V]) -> Result<Vec<usize>,KernelError> {
    if on.is_empty() { return Ok(Vec::new()) }
    let size = b.size();
    let tol = super::geom::tolerance(size);
    let near = tol.max(part::PART*(1.+size));
    let located = Located::new(b,tol);
    on.iter().map(|&p| {
        (0..b.faces().len()).find(|&fi| {
            located.face_gap(fi,p) <= tol && distance(b.faces()[fi].surface.point(located.uv(fi,p)),p) <= near
                && located.face_holds(fi,p)
        }).ok_or_else(|| KernelError::failed(format!("no face through {p:?}")))
    }).collect()
}

/// Up to `capacity` points inside the solid `b`, each with a lower bound on its distance from the
/// boundary, deepest first and no two nearer than half the deepest's depth.  Candidates are a
/// jittered grid over the box and points stepped in from the boundary along its normals (for a cell
/// too thin for the grid: a sliver a split leaves), judged against a mesh of the boundary whose sag
/// was measured: a point farther from the mesh than that sag is on the side of the boundary the mesh
/// says it is (its winding number), and is the distance less the sag from the boundary at least.  So
/// nothing returned is a guess.  A cell thinner than its first mesh's sag everywhere has no point
/// that mesh can vouch for (the tip relief a hypoid's flank keeps where its mill leaves it a hundredth
/// of a millimetre thick, #904 A1/A2): it is read again on a mesh ten times finer (`SAGS`).
pub fn interior(b: &Brep,capacity: usize) -> Result<Vec<(V,f64)>,KernelError> {
    let mut chosen = Vec::new();
    for sag in SAGS {
        chosen = interior_at(b,capacity,sag)?;
        if !chosen.is_empty() { break }
    }
    Ok(chosen)
}

/// How thick the solid `b` is where it is thickest: the diameter of the largest ball found in it,
/// climbed to from the middles of the longest chords straight in from its boundary, over a mesh of
/// sag `sag`, which is taken off, so a ball that thick is held. `interior`'s points, a few to a cell,
/// understate it by several times on a wedge (#904 A1).
pub fn thickest(b: &Brep,sag: f64) -> Result<f64,KernelError> {
    let m = super::mesh::mesh(b,sag,0.05)?;
    let tris: Vec<[V;3]> = m.tris.iter().map(|t| t.map(|i| m.pts[i as usize])).collect();
    let near = |p: V| tris.iter().map(|t| triangle_distance2(p,t)).fold(f64::INFINITY,f64::min).sqrt();
    let winding = |p: V| tris.iter().map(|t| {
        let [a,b,c] = t.map(|q| sub(q,p));
        let (la,lb,lc) = (norm(a),norm(b),norm(c));
        2.*dot(a,cross(b,c)).datan2(la*lb*lc+dot(a,b)*lc+dot(b,c)*la+dot(c,a)*lb)
    }).sum::<f64>()/(4.*std::f64::consts::PI);
    // the chord straight in from each triangle's middle
    let mut chords: Vec<(f64,V)> = crate::util::par::map(&tris,|t| {
        let n = cross(sub(t[1],t[0]),sub(t[2],t[0]));
        let l = norm(n);
        if l == 0. { return (0.,t[0]) }
        let (o,d) = (scale(add(add(t[0],t[1]),t[2]),1./3.),scale(n,-1./l));
        let far = tris.iter().filter_map(|u| {
            let (e,f) = (sub(u[1],u[0]),sub(u[2],u[0]));
            let h = cross(d,f);
            let det = dot(e,h);
            if det == 0. { return None }
            let s = sub(o,u[0]);
            let (x,q) = (dot(s,h)/det,cross(s,e));
            let (y,z) = (dot(d,q)/det,dot(f,q)/det);
            (x >= 0. && y >= 0. && x+y <= 1. && z > sag).then_some(z)
        }).fold(f64::INFINITY,f64::min);
        if far.is_finite() { (far,add(o,scale(d,far/2.))) } else { (0.,o) }
    });
    chords.sort_by(|a,b| b.0.total_cmp(&a.0));
    chords.truncate(SEEDS);
    // (each climbs on draws of its own, so no thread's order is another's)
    let seeds: Vec<(u32,(f64,V))> = (0..).zip(chords).collect();
    Ok(crate::util::par::map(&seeds,|&(k,(l,p))| {
        let mut rng = crate::util::rng::Rng::new(0x7b1c+k);
        let (mut p,mut r,mut step) = (p,if winding(p) > 0.5 { near(p) } else { 0. },l);
        while step > sag/10. {
            let q: V = std::array::from_fn(|k| p[k]+rng.uniform(-step,step));
            let d = near(q);
            if d > r && winding(q) > 0.5 { (p,r) = (q,d); } else { step *= 0.97; }
        }
        r-m.sag
    }).into_iter().fold(0.,f64::max)*2.)
}

/// How many of the longest chords `thickest` climbs from.
const SEEDS: usize = 32;

/// The sags `interior` meshes a cell at in turn, as fractions of its box's diagonal: the first
/// where any sample clears it is the one read.
const SAGS: [f64;2] = [5e-4,5e-5];

/// `interior` on a mesh of `b` whose sag is `sag` of its box's diagonal.
fn interior_at(b: &Brep,capacity: usize,sag: f64) -> Result<Vec<(V,f64)>,KernelError> {
    let (lo,hi) = b.bounds();
    let size = distance(lo,hi);
    let m = super::mesh::mesh(b,size*sag,0.2)?;
    let tris: Vec<[V;3]> = m.tris.iter().map(|t| t.map(|i| m.pts[i as usize])).collect();
    const N: usize = 12;
    const STEPPED: usize = 400;
    let mut rng = crate::util::rng::Rng::new(0x1a7e);
    let mut candidates: Vec<V> = (0..N*N*N).map(|k| {
        let ijk = [k % N,(k/N) % N,k/(N*N)];
        std::array::from_fn(|a| lo[a]+(hi[a]-lo[a])*(ijk[a] as f64+rng.uniform(0.2,0.8))/N as f64)
    }).collect();
    let stride = tris.len().div_ceil(STEPPED).max(1);
    for t in tris.iter().step_by(stride) {
        let (u,v) = ([t[1][0]-t[0][0],t[1][1]-t[0][1],t[1][2]-t[0][2]],[t[2][0]-t[0][0],t[2][1]-t[0][1],t[2][2]-t[0][2]]);
        let n = crate::util::space::cross(u,v);
        let l = norm(n);
        if l == 0. { continue }
        let centre = [(t[0][0]+t[1][0]+t[2][0])/3.,(t[0][1]+t[1][1]+t[2][1])/3.,(t[0][2]+t[1][2]+t[2][2])/3.];
        for k in 1..=6 { candidates.push(add(centre,scale(n,-size/4f64.dpowi(k)/l))); }
    }
    // each candidate's distance from the mesh, the least over its triangles, sought through their
    // boxes (each grown by a hair, so a box passed by for being farther than the nearest found holds
    // no triangle that would read nearer)
    let grow = part::PART*(1.+size);
    let boxes = crate::util::bvh::Bvh::new(tris.iter().map(|t| crate::util::bvh::Bounds {
        lo:std::array::from_fn(|a| t[0][a].min(t[1][a]).min(t[2][a])-grow),
        hi:std::array::from_fn(|a| t[0][a].max(t[1][a]).max(t[2][a])+grow),
    }));
    let depth = crate::util::par::map(&candidates,|&p| {
        let d2 = std::cell::Cell::new(f64::INFINITY);
        boxes.query_nearest(|b| b.gap(crate::util::bvh::Bounds {lo:p,hi:p}),|| d2.get().sqrt(),
            |k| d2.set(d2.get().min(triangle_distance2(p,&tris[k]))));
        d2.get().sqrt()-m.sag
    });
    // its winding number, which only a point the choice reaches is asked
    let winding = |p: V| {
        let mut w = 0.;
        for t in &tris {
            let [a,b,c] = t.map(|q| [q[0]-p[0],q[1]-p[1],q[2]-p[2]]);
            let (la,lb,lc) = (norm(a),norm(b),norm(c));
            let det = a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]);
            let dot = |x: V,y: V| x[0]*y[0]+x[1]*y[1]+x[2]*y[2];
            w += 2.*det.datan2(la*lb*lc+dot(a,b)*lc+dot(b,c)*la+dot(c,a)*lb);
        }
        w/(4.*std::f64::consts::PI)
    };
    // clear of the mesh, the deepest first (the earlier of two as deep): each taken where it is
    // inside and no nearer a point taken than half the first's depth
    let mut order: Vec<usize> = (0..candidates.len()).filter(|&i| depth[i] > 0.).collect();
    order.sort_by(|&i,&j| depth[j].total_cmp(&depth[i]));
    let open = |chosen: &[(V,f64)],i: usize|
        !chosen.first().is_some_and(|f| chosen.iter().any(|c| distance(c.0,candidates[i]) < f.1/2.));
    // Whether each candidate is inside, as far as it is known. The winding number of a closed mesh
    // is constant off it, so one read where it is whole (to a millionth: a mesh open somewhere reads
    // fractions, and shares none) settles every candidate in the ball about it no triangle enters:
    // the deepest candidates of a thin cell are mostly outside it, its box's grid far from it, and
    // were read one by one, two thousand windings of every triangle for four points. The rest are
    // read a batch at a time across the cores, ahead of the choice; what is chosen is what reading
    // every one would choose (one at a time on one thread, so each read settles what it can before
    // the next is asked)
    let mut inside: Vec<Option<bool>> = vec![None;candidates.len()];
    let threads = crate::util::par::threads();
    let batch = if threads == 1 { 1 } else { 4*threads };
    let mut chosen: Vec<(V,f64)> = Vec::new();
    for (k,&i) in order.iter().enumerate() {
        if chosen.len() == capacity { break }
        if !open(&chosen,i) { continue }
        if inside[i].is_none() {
            let asked: Vec<usize> = order[k..].iter().copied().filter(|&j| inside[j].is_none() && open(&chosen,j)).take(batch).collect();
            let read = crate::util::par::map(&asked,|&j| winding(candidates[j]));
            for (&j,w) in asked.iter().zip(read) {
                inside[j] = Some(w > 0.5);
                if (w-w.round()).abs() > WINDING { continue }
                // (the ball's radius the candidate's distance from the mesh, a hair inside it; only
                // the candidates still ahead are ever asked)
                let r = (depth[j]+m.sag)*(1.-part::PART);
                for &q in &order[k..] {
                    let x = crate::util::space::sub(candidates[q],candidates[j]);
                    if inside[q].is_none() && dot(x,x) < r*r { inside[q] = Some(w > 0.5) }
                }
            }
        }
        if inside[i] == Some(true) { chosen.push((candidates[i],depth[i])) }
    }
    Ok(chosen)
}

/// The square of the distance from `p` to the triangle `t`.
fn triangle_distance2(p: V,t: &[V;3]) -> f64 {
    let sub = |a: V,b: V| [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
    let dot = |a: V,b: V| a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    let (a,b,c) = (t[0],t[1],t[2]);
    let (ab,ac,ap) = (sub(b,a),sub(c,a),sub(p,a));
    let (d1,d2) = (dot(ab,ap),dot(ac,ap));
    let at = |q: V| { let d = sub(p,q); dot(d,d) };
    if d1 <= 0. && d2 <= 0. { return at(a) }
    let bp = sub(p,b);
    let (d3,d4) = (dot(ab,bp),dot(ac,bp));
    if d3 >= 0. && d4 <= d3 { return at(b) }
    let vc = d1*d4-d3*d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. { let v = d1/(d1-d3); return at(add(a,scale(ab,v))) }
    let cp = sub(p,c);
    let (d5,d6) = (dot(ab,cp),dot(ac,cp));
    if d6 >= 0. && d5 <= d6 { return at(c) }
    let vb = d5*d2-d1*d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. { let w = d2/(d2-d6); return at(add(a,scale(ac,w))) }
    let va = d3*d6-d5*d4;
    if va <= 0. && d4-d3 >= 0. && d5-d6 >= 0. { let w = (d4-d3)/((d4-d3)+(d5-d6)); return at(add(b,scale(sub(c,b),w))) }
    let denom = 1./(va+vb+vc);
    let (v,w) = (vb*denom,vc*denom);
    at(add(a,add(scale(ab,v),scale(ac,w))))
}

/// **How a boundary's shells nest** (`nesting`): its faces' components by the edges they share, in
/// the order of their first faces; whether each faces out (a lump) or in (a void); and the shell
/// nearest about each, where one is — a void's the lump it lies in, a lump's the void it lies in.
#[derive(Clone,Debug)]
pub struct Nesting { pub shells: Vec<Vec<FaceId>>,pub outward: Vec<bool>,pub about: Vec<Option<usize>> }

impl Nesting {
    /// Convert this verified nesting into certified [`crate::topo::Shell`] and [`crate::topo::Lump`] tables.
    pub fn into_shells_lumps(self) -> (Vec<crate::topo::Shell>,Vec<crate::topo::Lump>) {
        let lumps = (0..self.shells.len()).filter(|&x| self.outward[x]).map(|x| crate::topo::Lump {
            outer:ShellId::new(x),
            voids:(0..self.shells.len()).filter(|&y| !self.outward[y] && self.about[y] == Some(x)).map(ShellId::new).collect(),
        }).collect();
        let shells = self.shells.into_iter().zip(self.outward)
            .map(|(faces,outward)| crate::topo::Shell {faces,outward}).collect();
        (shells,lumps)
    }
}

/// Why a boundary's shells do not nest as a solid's must (`nesting`).
#[derive(Clone,Debug,PartialEq)]
pub struct NestingError { pub open: bool,pub face: Option<usize>,pub msg: String }

impl NestingError {
    fn face(fi: FaceId,msg: String) -> NestingError { NestingError {open:false,face:Some(fi.index()),msg} }
}

impl From<NestingError> for KernelError {
    fn from(u: NestingError) -> KernelError {
        let mut e = KernelError::new(if u.open { Kind::Open } else { Kind::Failed },u.msg);
        if let Some(f) = u.face { e = e.of(crate::About::Face(f)) }
        e
    }
}

/// The nesting of `b`'s shells (`Nesting`), `shells` its faces' components (`Brep::connected_shells`),
/// each judged by outward/inward facing and enclosure: refused where a shell faces neither way, a
/// void lies outside every lump or inside another void, a lump inside a lump, or two shells cross.
pub fn nesting(b: &Brep,shells: Vec<Vec<FaceId>>) -> Result<Nesting,NestingError> {
    if b.faces().is_empty() {
        return Err(NestingError {open:true,face:None,msg:"the boundary has no faces: it bounds nothing".into()})
    }
    let (lo,hi) = b.edge_bounds();
    let d = norm(sub(hi,lo));
    let size = if d.is_finite() { d } else { 0. };
    nesting_with(b,shells,size,crate::geom::tolerance(size))
}

/// Classify `b`'s connected shells and return certified `(Shell, Lump)` tables.
pub fn classify_shells(b: &Brep) -> Result<(Vec<crate::topo::Shell>,Vec<crate::topo::Lump>),NestingError> {
    nesting(b,b.connected_shells()).map(Nesting::into_shells_lumps)
}

/// **Certify shells and lumps on a closed solid `Brep`, on what its construction knows** (#1081):
/// read off its kept adjacency in O(F) — every edge used as a closed manifold's are
/// (`Brep::closed`) and its faces one connected shell — and certified as that shell facing out,
/// one lump: the facing its producer built it to (a Boolean's selection keeps the faces facing out
/// of its kept cells, a build or a round faces each face out), not read again here. Left
/// uncertified, and nothing claimed, where the boundary is empty, open or non-manifold (a trim the
/// caller has still to check), or of several shells: their nesting is a measure of the geometry
/// (`nesting`, point classification per shell), which no Boolean pays for on every result; the
/// writer and the reader read it where it is asked for (`step::lumps`, `step_read`), as before.
pub(crate) fn certify_shells(mut b: Brep) -> Brep {
    if b.faces().is_empty() || !b.closed() { return b }
    let cs = b.connected_shells();
    if cs.len() == 1 {
        let faces = cs.into_iter().next().unwrap();
        b.set_certified_shells(
            vec![crate::topo::Shell {faces,outward:true}],
            vec![crate::topo::Lump {outer:ShellId(0),voids:Vec::new()}],
        );
    }
    b
}

/// The faces' components by the edges they share (`connected_shells`), each a shell: each facing one
/// way, out or in (`facing`); the outward ones (lumps) and the inward ones (voids) nested so that
/// the shell nearest about each is of the other sense — a lump inside nothing or inside a void, a
/// void inside a lump — and no two crossing.
pub(crate) fn nesting_with(b: &Brep,shells: Vec<Vec<FaceId>>,size: f64,floor: f64) -> Result<Nesting,NestingError> {
    let tol_of = |s: &[FaceId]| s.iter().flat_map(|&f| b[f].loops.iter().flatten()).map(|c| b[c.edge].tol()).fold(floor,f64::max);
    // each shell alone, and where a point stands against it
    let parts: Vec<Brep> = if shells.len() == 1 { Vec::new() } else {
        shells.iter().map(|s| b.sub(s)).collect()
    };
    let located: Vec<Located> = if shells.len() == 1 { vec![Located::new(b,tol_of(&shells[0]))] }
        else { parts.iter().zip(&shells).map(|(p,s)| Located::new(p,tol_of(s))).collect() };
    let outward: Vec<bool> = shells.iter().zip(&located).map(|(s,l)| facing(b,s,l,tol_of(s).max(part::FINE*size),size,floor)).collect::<Result<_,_>>()?;
    if outward.iter().all(|&o| !o) {
        return Err(NestingError::face(shells[0][0],format!("the shell of face {} is inside out: a point just outside each face it is read at lies inside it",shells[0][0])))
    }
    if shells.len() == 1 { return Ok(Nesting {shells,outward,about:vec![None]}) }
    let vertices_of = |k: usize| -> Vec<VertexId> {
        let mut vs: Vec<VertexId> = shells[k].iter().flat_map(|&f| b[f].loops.iter().flatten()).flat_map(|c| b[c.edge].v).collect();
        vs.sort_unstable();
        vs.dedup();
        vs
    };
    let boxes: Vec<crate::geom::Box3> = shells.iter().map(|s| {
        let mut bx = crate::geom::EMPTY;
        for &fi in s { crate::geom::widen(&mut bx,face_box(b,fi.index())); }
        bx
    }).collect();
    let grow = |k: usize| tol_of(&shells[k]).max(floor);
    let within = |x: usize,y: usize| { let g = grow(y); (0..3).all(|i| boxes[x].0[i] >= boxes[y].0[i]-g && boxes[x].1[i] <= boxes[y].1[i]+g) };
    let meet = |x: usize,y: usize| { let g = grow(x)+grow(y); (0..3).all(|i| boxes[x].0[i] <= boxes[y].1[i]+g && boxes[y].0[i] <= boxes[x].1[i]+g) };
    let vs: Vec<Vec<VertexId>> = (0..shells.len()).map(vertices_of).collect();
    // `inside[x]`: the shells `x` lies inside
    let mut inside: Vec<Vec<usize>> = vec![Vec::new();shells.len()];
    for y in 0..shells.len() {
        for x in (0..shells.len()).filter(|&x| x != y && meet(x,y)) {
            // where `x`'s vertices stand against `y`: each read one of its own, the shared ones
            // (a pinch) on it; read alike, or the two cross
            let mut read: Option<Place> = None;
            for &v in vs[x].iter().filter(|v| vs[y].binary_search(v).is_err()).take(16) {
                let at = located[y].solid_place(b[v].p);
                if at == Place::On { continue }
                match read {
                    None => read = Some(at),
                    Some(was) if was != at => {
                        return Err(NestingError::face(shells[x][0],format!("the shell of face {} crosses the shell of face {}: its vertex {v} is {}, another {}",
                            shells[x][0],shells[y][0],if at == Place::In { "inside" } else { "outside" },if at == Place::In { "outside" } else { "inside" })))
                    }
                    Some(_) => {}
                }
            }
            match read {
                Some(Place::In) => inside[x].push(y),
                Some(_) => {}
                None if within(x,y) => return Err(NestingError::face(shells[x][0],format!("the shell of face {} touches the shell of face {} all round: its place is not decided",shells[x][0],shells[y][0]))),
                None => {}
            }
        }
    }
    let mut abouts = Vec::with_capacity(shells.len());
    for x in 0..shells.len() {
        // the shell nearest about `x`: the one of those it lies inside that lies inside all the
        // others
        let about = inside[x].iter().copied().find(|&y| inside[x].iter().all(|&z| z == y || inside[y].contains(&z)));
        abouts.push(about);
        let (f,sense) = (shells[x][0],outward[x]);
        match (sense,about) {
            (true,None) => {}
            (false,None) => return Err(NestingError::face(f,format!("the void of face {f} lies outside the solid's outer shell"))),
            (_,Some(y)) if outward[y] != sense => {}
            (true,Some(y)) => return Err(NestingError::face(f,format!("the shell of face {f} bounds a solid inside the solid of face {}, both outward",shells[y][0]))),
            (false,Some(y)) => return Err(NestingError::face(f,format!("the void of face {f} lies inside the void of face {}",shells[y][0]))),
        }
    }
    Ok(Nesting {shells,outward,about:abouts})
}

/// **Which way a shell faces**: a point stepped off its largest faces (up to seven, by their
/// boxes; at each of two of its longest edges that is neither degenerate nor a seam of it, until
/// three read alike and none against) along the face's outward normal, from a point of the face
/// beside the middle of the edge, located against the shell alone: outside, the shell faces out
/// (a lump); inside, in (a void, or a boundary inside out).
fn facing(b: &Brep,shell: &[FaceId],located: &Located,tau: f64,size: f64,floor: f64) -> Result<bool,NestingError> {
    use crate::topo::Coedge;
    use crate::util::space::cross;
    let mut picks: Vec<(f64,FaceId)> = shell.iter().map(|&fi| { let (lo,hi) = face_box(b,fi.index()); (distance(lo,hi),fi) }).collect();
    picks.sort_by(|a,b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let (mut out,mut inward) = (0,0);
    let probes: Vec<(FaceId,&Coedge)> = picks.iter().take(7).flat_map(|&(_,fi)| {
        let f = &b[fi];
        let uses = |e: EdgeId| f.loops.iter().flatten().filter(|c| c.edge == e).count();
        let mut cs: Vec<(f64,&Coedge)> = f.loops.iter().flatten().filter(|c| !matches!(b[c.edge].curve,EdgeCurve::Degenerate) && uses(c.edge) == 1)
            .map(|c| { let e = &b[c.edge]; (distance(e.point(e.t[0],b.vertices()),e.point((e.t[0]+e.t[1])/2.,b.vertices())),c) }).collect();
        cs.sort_by(|x,y| y.0.total_cmp(&x.0));
        cs.into_iter().take(2).map(move |(_,c)| (fi,c))
    }).collect();
    let probes: Vec<(FaceId,&Coedge)> = if !probes.is_empty() { probes } else {
        picks.iter().take(7).flat_map(|&(_,fi)| b[fi].loops.iter().flatten().filter(|c| !matches!(b[c.edge].curve,EdgeCurve::Degenerate)).take(2).map(move |c| (fi,c))).collect()
    };
    for (fi,c) in probes {
        if (out >= 3 || inward >= 3) && out.min(inward) == 0 { break }
        let f = &b[fi];
        let e = &b[c.edge];
        let (tm,dt) = ((e.t[0]+e.t[1])/2.,(e.t[1]-e.t[0])*STRETCH_DIFFERENCE);
        let at = |t: f64| c.pcurve.at(t,e,&f.surface,b.vertices());
        let (uv,a,z) = (at(tm),at(tm-dt),at(tm+dt));
        let mut way = [z[0]-a[0],z[1]-a[1]];
        if c.reversed { way = [-way[0],-way[1]]; }
        let mut side = [-way[1],way[0]];
        if f.reversed { side = [-side[0],-side[1]]; }
        let l = side[0].dhypot(side[1]);
        if !(l > 0.) || !uv.iter().all(|x| x.is_finite()) { continue }
        let side = [side[0]/l,side[1]/l];
        let (_,su,sv) = f.surface.d1(uv);
        let speed = norm(add(scale(su,side[0]),scale(sv,side[1])));
        if !(speed > 0.) { continue }
        for k in 0..4 {
            let h = 2.*tau*4f64.dpowi(k);
            let d = 2.*h/speed;
            let w = [uv[0]+d*side[0],uv[1]+d*side[1]];
            let (p,su,sv) = f.surface.d1(w);
            let nrm = cross(su,sv);
            let ln = norm(nrm);
            if !(ln > 0.) { break }
            let nrm = scale(nrm,if f.reversed { -1./ln } else { 1./ln });
            match located.solid_place(add(p,scale(nrm,h))) {
                Place::Out => { out += 1; break }
                Place::In => { inward += 1; break }
                Place::On => {}
            }
        }
    }
    if out > inward { return Ok(true) }
    if inward > out { return Ok(false) }
    let f = shell[0];
    let volume: f64 = shell.iter().map(|&fi| crate::props::terms(b,fi.index()).iter().flatten().map(|t| t.0+t.1).sum::<f64>()).sum::<f64>()/3.;
    if !(volume.abs() > floor*size.dpowi(2)) {
        return Err(NestingError::face(f,format!("the shell of face {f} bounds no volume ({volume:e} mm³)")))
    }
    Ok(volume > 0.)
}
