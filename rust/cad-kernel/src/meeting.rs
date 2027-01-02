//! **Where two surfaces meet, as a topological answer** (#735 A2): not curves alone but what the
//! meeting is — its branches, each saying whether the surfaces cross along it or only touch; its
//! singular points, where its own topology changes (a point where the surfaces touch and meet in
//! nothing else near, or where branches cross); and whether the two are one surface over the
//! region. An arrangement computes each pair of surfaces' meeting once and shares it with every face
//! of those surfaces (`Shared`).
//!
//! **Complete, not just accurate.** Over two boxes of parameters `[da, db]` a meeting's branches
//! either reach a box's boundary or close inside it. Those reaching the boundary are seeded where
//! the boundary's four sides cross the other surface (each side a curve on its surface, its sign
//! changes against the other's signed distance found by bisection between samples finer than the
//! side's feature). A closed branch bounds a disc of the parameters on which the other surface's
//! signed distance `f = b ∘ a` has an interior extremum: so every critical point of `f` (a Morse
//! analysis of the meeting in `a`'s parameters, found by Newton from a grid) is a seed for the
//! branches round it, each reached by walking down `f`'s gradient to its zero. A critical point at
//! which `f` itself vanishes is where the two surfaces touch: a singular point of the meeting,
//! classified to second order (`ssi::touch`) as a touch alone or a crossing of branches. And between
//! analytic surfaces nothing seeded so is left unproved: `ssi::unseen` halves the box, each cell
//! shown clear of `b` by the signed distance's Lipschitz and second-order bounds or beside a branch
//! already traced, and any it cannot clear is traced from in turn, until none is left. Closed forms
//! (`ssi::intersect`: the quadric pairs, coaxial surfaces of revolution, a screwed line's sheets)
//! are taken where they exist; the search still runs over them for the critical points.
pub mod continuation;
use crate::util::part;
use super::tolerant::Tol;
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Curve,Surface,Uv,V};
use super::ssi::{intersect,Ssi};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};

/// A metric's derivatives are differenced over this part of the domain's width.
const DIFFERENCE: f64 = 1e-5;

/// A gradient of the metric read as none, where it is settled on its non-null ways (absolute).
const GRADIENT_NOUGHT: f64 = 1e-7;

/// A march about a critical point steps no less than this part of the size.
const MARCH_LEAST: f64 = 1e-4;

/// A critical curve ends where the metric's second eigenvalue is no longer this many times `RANK`
/// over the first and its slope along the curve is past `ALONG`.
const RANK_FAR: f64 = 1e3;

/// The slope of the metric along a critical curve past which it ends there (`RANK_FAR`).
const ALONG: f64 = 1e-6;

/// The least sine two surfaces are read as meeting at, where the reach a crossing needs is read.
const SINE_LEAST: f64 = 1e-6;

/// Two surfaces whose normals part by a sine past this cross: their meeting is a crossing.
const CROSSING: f64 = 1e-3;

/// A search along a meeting's critical set starts at this part of the size.
const FIRST_STEP: f64 = 1e-3;

/// Two branches' sine is read at no less than this, where a point is held to the shallower's reach.
const SINE_FLOOR: f64 = 1e-3;

/// How two surfaces stand along a branch of their meeting.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Contact {
    /// They cross along it, each passing from one side of the other to its other side.
    Crossing,
    /// They touch along it, their normals parallel all along: tangent, not crossing (a plane on a
    /// cylinder's side, two surfaces of revolution along a circle).
    Touching,
}

/// A branch of a meeting: its curve (whole, as a closed form gives it, or traced) and how the two
/// surfaces stand along it, read over the boxes asked about.
#[derive(Clone,Debug)]
pub struct Branch { pub curve: Curve,pub contact: Contact }

/// What a singular point of a meeting is.
#[derive(Clone,Debug,PartialEq)]
pub enum Singular {
    /// The two touch at the point and meet in nothing else near it (`f` has an extremum of zero there).
    Touch,
    /// Branches cross at it: a saddle of `f` at zero, or two branches of a closed form crossing,
    /// each going out along the directions given.
    Crossing(Vec<V>),
}

/// A meeting's singular point and what it is.
#[derive(Clone,Debug,PartialEq)]
pub struct Point { pub at: V,pub kind: Singular }

/// **What two surfaces share over two boxes of their parameters** (the module's account).
#[derive(Clone,Debug)]
pub struct Meeting {
    /// The two are one surface (within the tolerance), coinciding over the whole region.
    pub same: bool,
    /// Its branches.
    pub branches: Vec<Branch>,
    /// Its singular points: tangencies alone, and where branches cross.
    pub singular: Vec<Point>,
    /// Whether the branches came in closed form (else traced).
    pub closed_form: bool,
}

/// Samples along each side of a box of parameters, and the grid a box's critical points are
/// sought from: well past any feature of the surfaces this kernel builds over one face.
const SIDE: usize = 128;
const GRID: usize = 12;

/// The signed distance from `b` of `a`'s point at `uv`.
fn f(a: &Surface,b: &Surface,uv: Uv) -> f64 { b.implicit(a.point(uv)) }

/// The box of a box of parameters' points in space, sampled and grown by a sixteenth of its
/// diagonal (what a trace and a search keep to).
fn reach(s: &Surface,d: [[f64;2];2]) -> (V,V) {
    let (lo,hi) = super::geom::hull((0..=16).flat_map(|i| (0..=16).map(move |j|
        s.point([d[0][0]+(d[0][1]-d[0][0])*i as f64/16.,d[1][0]+(d[1][1]-d[1][0])*j as f64/16.]))));
    let grow = norm(sub(hi,lo))/16.;
    (lo.map(|x| x-grow),hi.map(|x| x+grow))
}

/// The two boxes' shared box in space.
fn shared(a: (V,V),b: (V,V)) -> (V,V) {
    (std::array::from_fn(|k| a.0[k].max(b.0[k])),std::array::from_fn(|k| a.1[k].min(b.1[k])))
}

/// **Where a box's boundary crosses the other surface**: along each of its four sides, the sign
/// changes of `b`'s signed distance between samples, each bracketed root found (`roots::bracketed_root`).
fn boundary_seeds(a: &Surface,d: [[f64;2];2],b: &Surface) -> Vec<V> {
    let mut out = Vec::new();
    let sides: [(Uv,Uv);4] = [([d[0][0],d[1][0]],[d[0][1],d[1][0]]),([d[0][1],d[1][0]],[d[0][1],d[1][1]]),
        ([d[0][1],d[1][1]],[d[0][0],d[1][1]]),([d[0][0],d[1][1]],[d[0][0],d[1][0]])];
    for (p,q) in sides {
        let at = |s: f64| [p[0]+(q[0]-p[0])*s,p[1]+(q[1]-p[1])*s];
        let mut last = (0.,f(a,b,at(0.)));
        for i in 1..=SIDE {
            let s = i as f64/SIDE as f64;
            let v = f(a,b,at(s));
            if v == 0. { out.push(a.point(at(s))); }
            else if (v < 0.) != (last.1 < 0.) && last.1 != 0. {
                let root = crate::util::roots::bracketed_root(|x| Some(f(a,b,at(x))),last.0,last.1,s,v,part::PARAM_NOUGHT);
                out.push(a.point(at(root)));
            }
            last = (s,v);
        }
    }
    out
}

/// `f`'s gradient and Hessian in `a`'s parameters at `uv`, by central differences of step `h`.
fn jet(a: &Surface,b: &Surface,uv: Uv,h: [f64;2]) -> (f64,[f64;2],[[f64;2];2]) {
    let g = |du: f64,dv: f64| f(a,b,[uv[0]+du,uv[1]+dv]);
    let (f0,up,um,vp,vm) = (g(0.,0.),g(h[0],0.),g(-h[0],0.),g(0.,h[1]),g(0.,-h[1]));
    let grad = [(up-um)/(2.*h[0]),(vp-vm)/(2.*h[1])];
    let huu = (up-2.*f0+um)/(h[0]*h[0]);
    let hvv = (vp-2.*f0+vm)/(h[1]*h[1]);
    let huv = (g(h[0],h[1])-g(h[0],-h[1])-g(-h[0],h[1])+g(-h[0],-h[1]))/(4.*h[0]*h[1]);
    (f0,grad,[[huu,huv],[huv,hvv]])
}

/// **A critical point of `f` classified by its Hessian's rank** (#778 T1): where it is, `f`'s
/// value there, and the rank — 2 an isolated critical point, 1 a point of a critical curve (a
/// Morse–Bott set: two surfaces tangent along a curve, or a fold beside which they cross shallowly),
/// 0 where the two coincide or touch to higher order. `n` and `e` are the Hessian's non-null and
/// null eigendirections in `a`'s parameters (unit in the surface's own metric, so `e` is a way along
/// the surface), and `curvature` its eigenvalue along `n` (`∂²f/∂n²`, per length squared).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Critical { pub uv: Uv,pub value: f64,pub rank: usize,pub n: [f64;2],pub e: [f64;2],pub curvature: f64 }

/// The Hessian's eigenvalues below this part of its largest are none: its rank.
const RANK: f64 = 1e-4;
/// The Hessian's eigenvalues below this part of its largest take no step (`critical_set`'s
/// minimum-norm Newton): beside a critical curve the way along it barely bends, and a step along
/// it would run far out on its rounding.
const STEP_RANK: f64 = 1e-2;

/// `f`'s jet at `uv` in `a`'s own metric there (each parameter scaled by its speed, `D`): its value,
/// its gradient `D⁻¹ g`, its Hessian `D⁻¹ H D⁻¹`, and the speeds.
fn metric_jet(a: &Surface,b: &Surface,uv: Uv,h: [f64;2]) -> (f64,[f64;2],[[f64;2];2],[f64;2]) {
    let (v,g,m) = jet(a,b,uv,h);
    let k = speeds(a,uv);
    (v,[g[0]/k[0],g[1]/k[1]],[[m[0][0]/(k[0]*k[0]),m[0][1]/(k[0]*k[1])],[m[1][0]/(k[1]*k[0]),m[1][1]/(k[1]*k[1])]],k)
}

/// `a`'s speeds along its two parameters at `uv`: the metric `D` the jets are read in.
fn speeds(a: &Surface,uv: Uv) -> [f64;2] {
    let (_,su,sv) = a.d1(uv);
    [norm(su).max(part::NOUGHT),norm(sv).max(part::NOUGHT)]
}

/// A symmetric 2 × 2 matrix's eigenvalues, the larger in size first, with their unit eigenvectors.
fn eigen(m: [[f64;2];2]) -> ([f64;2],[[f64;2];2]) {
    let (a,b,c) = (m[0][0],m[0][1],m[1][1]);
    let (mean,dev) = (0.5*(a+c),(0.25*(a-c)*(a-c)+b*b).sqrt());
    let (l1,l2) = (mean+dev,mean-dev);
    let phase = 0.5*(2.*b).datan2(a-c);
    let (s,co) = phase.dsin_cos();
    let (v1,v2) = ([co,s],[-s,co]);
    if l1.abs() >= l2.abs() { ([l1,l2],[v1,v2]) } else { ([l2,l1],[v2,v1]) }
}

/// The rank of `f`'s Hessian `m` (in the metric) beside its gradient's scale: eigenvalues below
/// `RANK` of the largest, or below what the differences resolve, are none.
fn rank_of(l: [f64;2],floor: f64) -> usize {
    if l[0].abs() <= floor { 0 } else if l[1].abs() <= RANK*l[0].abs() { 1 } else { 2 }
}

/// `uv` brought into the box `d` round each parameter whose period the box spans whole (a
/// cylinder's or a torus's angle): a critical curve lying along the period's seam is inside it.
fn wrapped(a: &Surface,d: [[f64;2];2],uv: Uv) -> Uv {
    let p = a.periods();
    std::array::from_fn(|k| match p[k] {
        Some(per) if d[k][1]-d[k][0] >= per*(1.-part::ROUNDED) => super::geom::around(uv[k],d[k][0],per),
        _ => uv[k],
    })
}

/// **The critical set of `f` over the box, by rank** (#778 T1, the meeting's Morse analysis in
/// `a`'s parameters): from each point of a grid, minimum-norm Newton steps on `∇f = 0` — the
/// Hessian inverted on its non-null eigendirections alone, so a start settles onto a critical curve
/// (where it has rank 1) as well as at a point — kept where it settles inside the box, each once,
/// classified by the Hessian's rank there with its eigendirections.
pub fn critical_set(a: &Surface,d: [[f64;2];2],b: &Surface,tol: f64) -> Vec<Critical> {
    critical_within(a,d,b,Tol::new(tol))
}

/// `critical_set` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn critical_within(a: &Surface,d: [[f64;2];2],b: &Surface,tol: Tol) -> Vec<Critical> {
    let w = [d[0][1]-d[0][0],d[1][1]-d[1][0]];
    let h = [w[0]*DIFFERENCE,w[1]*DIFFERENCE];
    let size = { let (lo,hi) = reach(a,d); norm(sub(hi,lo)).max(part::NOUGHT) };
    let mut found: Vec<Critical> = Vec::new();
    let mut jets = 0u64;
    for i in 0..GRID { for j in 0..GRID {
        let mut uv = [d[0][0]+w[0]*(i as f64+0.5)/GRID as f64,d[1][0]+w[1]*(j as f64+0.5)/GRID as f64];
        let mut settled = false;
        for _ in 0..40 {
            jets += 1;
            let (_,g,m,k) = metric_jet(a,b,uv,h);
            let (l,vs) = eigen(m);
            let floor = part::PART/size.max(part::NOUGHT);
            if l[0].abs() <= floor { break }
            // the step on the eigendirections well clear of null alone (a way along which `f` barely
            // bends steps nowhere: a critical curve's), held within an eighth of the box
            let mut step = [0.;2];
            for q in 0..2 {
                if l[q].abs() <= STEP_RANK*l[0].abs() { continue }
                let c = (g[0]*vs[q][0]+g[1]*vs[q][1])/l[q];
                step[0] += c*vs[q][0];
                step[1] += c*vs[q][1];
            }
            let long = step[0].dhypot(step[1]);
            if long > size/8. { step = [step[0]*size/8./long,step[1]*size/8./long] }
            // back to the parameters
            let raw = [step[0]/k[0],step[1]/k[1]];
            // past the box's edge held on it (a touch along its edge, a pipe's end, settles there)
            let next = wrapped(a,d,[uv[0]-raw[0],uv[1]-raw[1]]);
            let from = uv;
            uv = [next[0].clamp(d[0][0],d[0][1]),next[1].clamp(d[1][0],d[1][1])];
            if distance(a.point(uv),a.point(next)) > size/4. { break }
            if raw[0].abs() <= part::PART*w[0] && raw[1].abs() <= part::PART*w[1] { settled = true; break }
            // (held at the box's corner, the step still leading out: it goes no further)
            if uv == from { break }
        }
        if !settled { continue }
        let p = a.point(uv);
        jets += 1;
        let (value,g,m,_) = metric_jet(a,b,uv,h);
        // settled on the non-null ways alone, `f` may still slope along the null one: a fold (where
        // a plane leaning a hair crosses a vault's crown), no critical point — read by the level
        // curves, not as a ridge
        if g[0].dhypot(g[1]) > GRADIENT_NOUGHT { continue }
        let (l,vs) = eigen(m);
        let rank = rank_of(l,part::PART/size.max(part::NOUGHT));
        // a point of a critical curve met before stands for the rest of it near there; a point once
        let near = if rank == 1 { size/GRID as f64 } else { tol.max(part::PART*size).near() };
        if found.iter().any(|c| distance(a.point(c.uv),p) <= near && c.rank == rank) { continue }
        found.push(Critical {uv,value,rank,n:vs[0],e:vs[1],curvature:l[0]});
    } }
    // the profile's count (#780 R4)
    crate::util::meter::analysis("critical sets",1);
    crate::util::meter::analysis("critical-set jets",jets);
    found
}

/// **A ridge: a critical curve of `f` traced** (#778 T2): the curve `∂f/∂n = 0` continued along the
/// Hessian's null way `e` from a rank-1 critical point, both ways to the box's edge or back to its
/// start. At each point, its parameters on `a`, `f`'s value there (the fold's), its way across `n`
/// (in the parameters, unit in the metric) and `f`'s curvature across, `∂²f/∂n²`.
#[derive(Clone,Debug)]
pub(crate) struct Ridge { pub uv: Vec<Uv>,pub value: Vec<f64>,pub across: Vec<[f64;2]>,pub curvature: Vec<f64> }

/// How far from nought a ridge's fold may stand and still be traced: where the crossings beside it
/// meet steeper than this the ordinary trace follows them (`ssi::SHALLOW`, a tenfold margin).
const STEEP: f64 = 10.*super::ssi::SHALLOW;

/// **The ridges of `f` over the box** (#778 T2): from each rank-1 critical point whose fold `f`
/// lies within reach of nought (crossings beside it no steeper than `STEEP`: `|f| ≤ STEEP² /
/// (2|κ|)`), the ridge traced by predicting a step along `e` and settling across it by Newton on
/// `∂f/∂n`, each ridge once. A rank-0 zero is refused, typed, naming the surfaces and the point: the
/// two coincide there, or touch to higher order (#717).
///
/// Read from the critical set `set` of `f` over the box already found (`critical_set(a, d, b,
/// tol)`): a meeting reads its critical set once a side, for its singular points, its ridges, its
/// saddles and its seeds alike (#780 R4).
pub(crate) fn ridges_from(a: &Surface,d: [[f64;2];2],b: &Surface,set: &[Critical],tol: Tol) -> Result<Vec<Ridge>,KernelError> {
    let w = [d[0][1]-d[0][0],d[1][1]-d[1][0]];
    let h = [w[0]*DIFFERENCE,w[1]*DIFFERENCE];
    let size = { let (lo,hi) = reach(a,d); norm(sub(hi,lo)).max(part::NOUGHT) };
    let inside = |uv: Uv| uv[0] >= d[0][0] && uv[0] <= d[0][1] && uv[1] >= d[1][0] && uv[1] <= d[1][1];
    // (at each point: a cone's feature is its radius there, and its radius at its frame's origin,
    // nothing where that is the apex, stepped a ridge by the least there is, #1183)
    let step_at = |p: V| (a.feature_at(p).min(b.feature_at(p)).min(size)/96.).max(size*MARCH_LEAST);
    // the double cones' tips both surfaces pass through, where a distance has no gradient and a
    // ridge ends
    let tips: Vec<V> = [(a,b),(b,a)].into_iter().flat_map(|(s,o)| super::ssi::tips_of(s).into_iter().map(|t| t.2)
        .filter(|&p| distance(o.point(o.inverse(p)),p) <= tol.on_curve())).collect();
    let mut out: Vec<Ridge> = Vec::new();
    if super::debug() { for c in set { eprintln!("brep: critical {:?} on a {} against a {}",c,a.kind(),b.kind()) } }
    for &c in set {
        if c.rank == 0 && c.value.abs() <= tol.on_curve() {
            let p = a.point(c.uv);
            // (a point of a sheet's tangent extension past its edge, its foot on the edge, is not on
            // the sheet: `f` reads nought all over where the sheet's normal there is the other's, a
            // fillet's exact arc at its contact, and nothing coincides)
            if b.off_patch(p).is_some_and(|d| d > tol.on_curve()) { continue }
            return Err(KernelError::failed(format!("a {} and a {} coincide or touch to higher order at [{:.4}, {:.4}, {:.4}]: refused (#717)",a.kind(),b.kind(),p[0],p[1],p[2])))
        }
        if c.rank != 1 || c.value.abs() > STEEP*STEEP/(2.*c.curvature.abs()) { continue }
        let p = a.point(c.uv);
        if out.iter().any(|r| r.uv.iter().any(|&q| distance(a.point(q),p) <= 2.*step_at(p))) { continue }
        // settled across: Newton on ∂f/∂n along n
        let settle = |uv: Uv,n: [f64;2]| -> Option<(Uv,f64,[f64;2],[f64;2],f64)> {
            let mut uv = uv;
            let mut before = f64::INFINITY;
            for _ in 0..30 {
                let (_,g,m,k) = metric_jet(a,b,uv,h);
                let (l,vs) = eigen(m);
                // the non-null way nearest the one before, so it turns smoothly
                let nn = if vs[0][0]*n[0]+vs[0][1]*n[1] >= 0. { vs[0] } else { [-vs[0][0],-vs[0][1]] };
                if !(l[0].abs() > 0.) { return None }
                let slope = g[0]*nn[0]+g[1]*nn[1];
                let t = -slope/l[0];
                uv = [uv[0]+t*nn[0]/k[0],uv[1]+t*nn[1]/k[1]];
                if t.abs() <= part::ROUNDED*size { break }
                // (a step no shorter than half the one before is Newton's at the rounding of `f`'s
                // differences, not converging: a sheet's distance read through a numerical foot is
                // placed no better, and stepped on to the thirtieth it cost a ridge of a canal
                // against a torus eleven seconds, #1065)
                if t.abs() >= 0.5*before && t.abs() < part::FINE*size { break }
                before = t.abs();
            }
            let (v,g,m,_) = metric_jet(a,b,uv,h);
            let (l,vs) = eigen(m);
            // the critical curve ends where f no longer stays flat along it: `∂f/∂e` off nought
            let along = (g[0]*vs[1][0]+g[1]*vs[1][1]).abs();
            if l[1].abs() > RANK_FAR*RANK*l[0].abs() && along > ALONG { return None }
            let nn = if vs[0][0]*n[0]+vs[0][1]*n[1] >= 0. { vs[0] } else { [-vs[0][0],-vs[0][1]] };
            Some((uv,v,nn,vs[1],l[0]))
        };
        let Some((uv0,v0,n0,e0,k0)) = settle(c.uv,c.n) else { continue };
        let mut halves: Vec<Vec<(Uv,f64,[f64;2],f64)>> = Vec::new();
        let mut closed = false;
        for sense in [1.,-1.] {
            let mut pts = vec![(uv0,v0,n0,k0)];
            let (mut uv,mut n,mut e) = (uv0,n0,[e0[0]*sense,e0[1]*sense]);
            for _ in 0..20_000 {
                if !crate::util::meter::charge(crate::util::meter::Stage::Trace,1,|| (a.point(uv),format!("{} × {} (a ridge)",a.kind(),b.kind()))) { break }
                let k = speeds(a,uv);
                let here = a.point(uv);
                let step = step_at(here);
                let delta = [step*e[0]/k[0],step*e[1]/k[1]];
                // **a tip a step on is the ridge's end** (#1183): stepped past it, the ridge stopped
                // short, and what began at the tip was held by no branch
                let on = a.point([uv[0]+delta[0],uv[1]+delta[1]]);
                if let Some(&tip) = tips.iter().find(|&&t| distance(t,here) <= 1.5*step && distance(t,on) < distance(t,here)) {
                    let mut at = a.inverse(tip);
                    // (its own apex is every `u`, the ridge's among them)
                    if norm(a.d1(at).1) <= part::FINE*size { at[0] = uv[0] }
                    let at = wrapped(a,d,at);
                    if inside(at) {
                        let (_,v,nn,kk) = pts[pts.len()-1];
                        if distance(tip,here) > tol.length() { pts.push((at,v,nn,kk)) }
                        break
                    }
                }
                let guess = wrapped(a,d,[uv[0]+delta[0],uv[1]+delta[1]]);
                if !inside(guess) {
                    // the last step shortened onto the box's edge, so the ridge ends on it, where the
                    // box's boundary crosses the branches it holds
                    let mut t = 1f64;
                    for q in 0..2 {
                        if delta[q] > 0. && uv[q]+delta[q] > d[q][1] { t = t.min((d[q][1]-uv[q])/delta[q]) }
                        if delta[q] < 0. && uv[q]+delta[q] < d[q][0] { t = t.min((d[q][0]-uv[q])/delta[q]) }
                    }
                    if t > part::PART {
                        let edge = [uv[0]+t*delta[0],uv[1]+t*delta[1]];
                        if let Some((x,v,nn,_,kk)) = settle(edge,n) {
                            let x = [x[0].clamp(d[0][0],d[0][1]),x[1].clamp(d[1][0],d[1][1])];
                            pts.push((x,v,nn,kk));
                        }
                    }
                    break
                }
                let Some((next,v,nn,ne,kk)) = settle(guess,n) else { break };
                let next = wrapped(a,d,next);
                // settled past the box's edge: held on it where only a hair past (a ridge along the
                // edge), else its end
                let held = [next[0].clamp(d[0][0],d[0][1]),next[1].clamp(d[1][0],d[1][1])];
                let past = distance(a.point(held),a.point(next));
                if past > part::FINE*size {
                    if past <= step { pts.push((held,v,nn,kk)) }
                    break
                }
                let next = held;
                if pts.len() > 3 && distance(a.point(next),a.point(uv0)) <= 0.75*step { closed = true; break }
                e = if ne[0]*e[0]+ne[1]*e[1] >= 0. { ne } else { [-ne[0],-ne[1]] };
                n = nn;
                uv = next;
                pts.push((uv,v,nn,kk));
            }
            halves.push(pts);
            if closed { break }
        }
        let mut pts: Vec<(Uv,f64,[f64;2],f64)> = halves.get(1).map_or(Vec::new(),|b| b.iter().rev().copied().collect());
        if !pts.is_empty() { pts.pop(); }
        pts.extend(halves[0].iter().copied());
        if pts.len() < 2 { continue }
        out.push(Ridge {uv:pts.iter().map(|x| x.0).collect(),value:pts.iter().map(|x| x.1).collect(),
            across:pts.iter().map(|x| x.2).collect(),curvature:pts.iter().map(|x| x.3).collect()});
    }
    Ok(out)
}

/// The cubic (or lower, for fewer points) through `pts` at their chord lengths: a traced branch's
/// curve. None for fewer than two points, or none apart.
fn fitted(pts: &[V]) -> Option<Curve> {
    if pts.len() < 2 { return None }
    let mut t = vec![0.];
    for k in 1..pts.len() { t.push(t[k-1]+distance(pts[k-1],pts[k])) }
    let total = t[t.len()-1];
    if !(total > 0.) { return None }
    let t: Vec<f64> = t.iter().map(|x| x/total).collect();
    let degree = if pts.len() >= 4 { 3 } else { pts.len()-1 };
    super::nurbs::interpolate(pts,&t,degree).map(|c| Curve::BSpline(std::sync::Arc::new(c)))
}

/// Whether `p` (on `s`) lies in the box `d` of its parameters, a periodic one read round its
/// period, a tolerance's reach past its edges counted in.
fn in_box(s: &Surface,d: [[f64;2];2],p: V,tol: Tol) -> bool {
    let uv = s.inverse(p);
    let periods = s.periods();
    let (_,su,sv) = s.d1(uv);
    let slack = [tol.length()/norm(su).max(part::NOUGHT),tol.length()/norm(sv).max(part::NOUGHT)];
    (0..2).all(|k| {
        let mut x = uv[k];
        if let Some(per) = periods[k] { x = super::geom::around(x,d[k][0],per) }
        x >= d[k][0]-slack[k] && x <= d[k][1]+slack[k]
    })
}

/// The box `d` of `s`'s parameters within those its points are defined over: a B-spline net's
/// domain, which its evaluation clamps to (a face's box read a margin past it would walk a march
/// along one clamped point).
pub(crate) fn within_domain(s: &Surface,d: [[f64;2];2]) -> [[f64;2];2] {
    match s {
        Surface::BSpline(_,n) => { let dom = n.domain(); std::array::from_fn(|k| [d[k][0].max(dom[k][0]),d[k][1].min(dom[k][1])]) }
        _ => d,
    }
}

/// Whether `s`'s signed distance is in closed form (`Surface::implicit`'s exact kinds), smooth
/// enough to difference twice: what a meeting's ridges are read through (#778 T1).
pub(crate) fn exact_distance(s: &Surface) -> bool { matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) }

/// **A meeting's branches sampled once, to be asked whether points lie on them** (#780 R4): each
/// B-spline branch's polyline of 512 chords (a closed one's too, whose foot a Newton search can
/// settle on the wrong side of its seam) read when the branches are gathered, not again at every
/// point asked; the chords filed by their boxes (`util::bvh`), so a point is held only to those
/// within reach of it; and each such branch's poles' box, which its curve lies in, so a point
/// beyond its reach of the box is off the branch with no foot sought.
#[derive(Clone,Debug)]
pub(crate) struct Sampled {
    branches: Vec<Branch>,
    /// each chord: its branch, and its ends
    chords: Vec<(usize,V,V)>,
    boxes: crate::util::bvh::Bvh<3>,
    /// each B-spline branch's poles' box (`Curve::bounds`: its weights are positive, so it lies in
    /// its poles' hull)
    hulls: Vec<Option<(V,V)>>,
}

impl Sampled {
    /// `branches` sampled.
    pub(crate) fn new(branches: Vec<Branch>) -> Sampled {
        let mut s = Sampled {branches:Vec::new(),chords:Vec::new(),boxes:crate::util::bvh::Bvh::new(std::iter::empty()),hulls:Vec::new()};
        s.extend(branches);
        s
    }
    /// More branches, sampled, and the chords filed again.
    pub(crate) fn extend(&mut self,more: impl IntoIterator<Item=Branch>) {
        use crate::util::bvh::{Bounds,Bvh};
        let (before,mut sampled) = (self.branches.len(),0);
        for br in more {
            let i = self.branches.len();
            if let Curve::BSpline(s) = &br.curve {
                let [t0,t1] = s.domain();
                let pts: Vec<V> = (0..=512).map(|k| br.curve.point(t0+(t1-t0)*k as f64/512.)).collect();
                sampled += pts.len() as u64;
                self.chords.extend(pts.windows(2).map(|w| (i,w[0],w[1])));
                self.hulls.push(Some(br.curve.bounds([t0,t1])));
            } else { self.hulls.push(None) }
            self.branches.push(br);
        }
        if self.branches.len() == before { return }
        crate::util::meter::analysis("branch samples",sampled);
        self.boxes = Bvh::new(self.chords.iter().map(|&(_,p,q)| { let (lo,hi) = super::geom::hull([p,q]); Bounds {lo,hi} }));
    }
    /// The branches.
    pub(crate) fn branches(&self) -> &[Branch] { &self.branches }
    /// The branches, given back.
    pub(crate) fn into_branches(self) -> Vec<Branch> { self.branches }
}

/// Whether `p` lies on one of `branches`: within `8 tol / sin θ` of it, `θ` the two surfaces'
/// angle there — a point of a crossing at that angle is placed only so well (#735 A3's
/// `on_meeting`), and a touch's to the square root of the tolerance, beside its own radius. How far
/// `p` stands from a B-spline branch is the nearer of its sampled chords and the curve's own foot,
/// from another branch its foot alone.
pub(crate) fn on_a_branch(a: &Surface,b: &Surface,branches: &Sampled,p: V,tol: Tol) -> bool {
    use crate::util::bvh::Bounds;
    crate::util::meter::analysis("branch tests",1);
    if branches.branches.is_empty() { return false }
    let sine = norm(cross(unit_or(a.gradient(p)),unit_or(b.gradient(p)))).max(SINE_LEAST);
    // (a point where the two stand tangent within a few of a ridge's steps of a touch is that
    // touch: a ridge's step is a forty-eighth of their finer feature)
    // (at the point: a cone's radius at its frame's origin is nothing where that is its apex, and a
    // seed 1e-15 off the line two cones touch along was held to stand off it, #1183)
    let feature = a.feature_at(p).min(b.feature_at(p)).min(part::FEATURE_MOST);
    let touch = (tol.on_curve()*feature).sqrt().max(tol.on_curve());
    let (crossing,touching) = (tol.on_curve()/sine,if sine < super::ssi::SHALLOW { touch.max(feature/12.) } else { touch });
    let reach = |i: usize| match branches.branches[i].contact { Contact::Crossing => crossing,Contact::Touching => touching };
    // (a touch holds a point only where the two do not part between them: past a lune they cross
    // of their own)
    let holds = |i: usize,q: V| distance(q,p) <= reach(i)
        && (branches.branches[i].contact == Contact::Crossing || !parted(a,b,p,q,tol));
    // a chord within its branch's reach (those whose boxes come within the farther reach, a hair
    // past it for rounding)
    let far = crossing.max(touching)*(1.+part::PART);
    let mut on = false;
    branches.boxes.query_box(Bounds {lo:p.map(|x| x-far),hi:p.map(|x| x+far)},|j| if !on {
        let (i,u,v) = branches.chords[j];
        on = holds(i,crate::util::space::closest_on_segment(p,u,v));
    });
    if on { return true }
    // else a branch's own foot, none sought beyond its reach of the box its curve lies in
    branches.branches.iter().enumerate().any(|(i,br)| {
        if let Some((lo,hi)) = branches.hulls[i] {
            if (Bounds {lo,hi}).gap(Bounds {lo:p,hi:p})*(1.-part::ROUNDED) > reach(i) { return false }
        }
        crate::util::meter::analysis("branch feet",1);
        holds(i,br.curve.point(br.curve.inverse(p)))
    })
}

/// **Whether `a` and `b` part between `p` and `q` by more than the tolerance past what they stand
/// apart at either**, `q` a point of where they touch: a lune lies between, and `p`, however near
/// the touch and however shallow they meet there, is where they cross of their own (a slab's floor
/// touching a block's top along its edge and dipping 1.5e-6 under it for a millimetre beside). A
/// point standing off the two, their gap closing all the way to the touch, is beside the touch:
/// a seed read near a meeting is not on it (benchy's well floor's round, seeds 3e-5 and 2e-3 off
/// a face read beside its contact).
pub(crate) fn parted(a: &Surface,b: &Surface,p: V,q: V,tol: Tol) -> bool {
    let gap = |x: V| { let on_a = a.point(a.inverse(x)); distance(on_a,b.point(b.inverse(on_a))) };
    let ends = gap(p).max(gap(q));
    (1..8).any(|i| gap(crate::util::space::lerp(p,q,i as f64/8.)) > ends+tol.length())
}

/// **The branches a ridge holds** (#778 T2, T3): the stretches where its fold is within `tol` of
/// nought, a touch (`Contact::Touching`); and where the fold has the sign opposite `f`'s curvature
/// across it, the two crossings beside it, at each point of the ridge the roots of `f` along `n`
/// nearest it either side, isolated with a bound (`util::isolate`, #777 M1) over the reach
/// `3 √(2|f|/|κ|)` — however shallow they cross, well conditioned, the fold solved in its two-root
/// form, not linearised. Each run of points a curve through them (`nurbs::interpolate`, cubic,
/// by chord length).
pub(crate) fn ridge_branches(a: &Surface,d: [[f64;2];2],b: &Surface,r: &Ridge,tol: Tol) -> Vec<Branch> {
    let w = [d[0][1]-d[0][0],d[1][1]-d[1][0]];
    // (the box's edges a rounding's width wide: a station on one stays on it)
    let inside = |uv: Uv| (0..2).all(|k| uv[k] >= d[k][0]-part::PART*w[k] && uv[k] <= d[k][1]+part::PART*w[k]);
    let mut out: Vec<Branch> = Vec::new();
    // the touch: runs of the ridge where the fold is within `tol` of nought
    let mut run: Vec<V> = Vec::new();
    let mut runs: Vec<Vec<V>> = Vec::new();
    for (k,&uv) in r.uv.iter().enumerate() {
        if r.value[k].abs() <= tol.length() { run.push(a.point(uv)) } else if !run.is_empty() { runs.push(std::mem::take(&mut run)) }
    }
    if !run.is_empty() { runs.push(run) }
    for pts in runs { if let Some(c) = fitted(&pts) { out.push(Branch {curve:c,contact:Contact::Touching}) } }
    // the crossings beside it: each side's root along n nearest the ridge
    let mut sides: [Vec<V>;2] = [Vec::new(),Vec::new()];
    let flush = |sides: &mut [Vec<V>;2],out: &mut Vec<Branch>| for s in sides.iter_mut() {
        if let Some(c) = fitted(s) { out.push(Branch {curve:c,contact:Contact::Crossing}) }
        s.clear();
    };
    for (k,&uv) in r.uv.iter().enumerate() {
        let (v,kappa,n) = (r.value[k],r.curvature[k],r.across[k]);
        if !(v*kappa < 0.) || v.abs() <= tol.length() { flush(&mut sides,&mut out); continue }
        let reach = 3.*(2.*v.abs()/kappa.abs()).sqrt();
        let sp = speeds(a,uv);
        // (round a period the box spans whole: a crossing beside a ridge on its seam is inside)
        let at = |t: f64| wrapped(a,d,[uv[0]+t*n[0]/sp[0],uv[1]+t*n[1]/sp[1]]);
        let g = |t: f64| f(a,b,at(t));
        // `f` and its slope along `n` read together, the slope the other surface's gradient along
        // the way `at` runs: one foot, where a sheet's distance is read through a numerical one, and
        // no difference of its rounding over a step a millionth of the reach (#1065)
        let gd = |t: f64| {
            let (p,su,sv) = a.d1(at(t));
            let (v,grad) = b.side(p);
            (v,dot(grad,add(scale(su,n[0]/sp[0]),scale(sv,n[1]/sp[1]))))
        };
        // f along n is the fold's parabola to second order: its slopes and curvature bounded
        // over the reach by its own, doubled, and the variation read across it — each a second
        // difference across the samples' own spacing, an eighth of the reach: `f` reads a sheet
        // through a numerical foot, whose rounding over a step a millionth of the reach, squared,
        // swamped the curvature — a bend a thousand times the fold's, which parted each stretch
        // down to the width (#1065)
        let h2 = reach/8.;
        let grid: Vec<f64> = (0..=18).map(|i| g(-reach-h2+h2*i as f64)).collect();
        let bend = grid.windows(3).map(|w| (w[0]-2.*w[1]+w[2])/(h2*h2)).fold(kappa.abs(),|m,x| m.max(x.abs()))*2.;
        let d0 = gd(0.).1.abs();
        let bound = |x0: f64,x1: f64| [bend*x0.abs().max(x1.abs())+d0,bend];
        // (a fold of two surfaces' meeting, not a curve against a surface: `f` reads the other
        // surface's signed distance, a sheet's through a numerical foot that no interval encloses,
        // so its bounds are measured from its own samples and read as hand bounds are — `Bounded`,
        // named so; a meeting's crossing beside a fold is a march's, refined by the trace after)
        let (at_,value) = (|t: f64| gd(t),|t: f64| crate::util::interval::Iv::point(g(t)));
        let fold = crate::util::isolate::Parts {at:&at_,value:&value,slope:&|_,_| crate::util::interval::Iv::ANY};
        // (over the box alone: past a side, a spline clamped to its edge reads that edge's
        // distance all the way out — nought along a side lying in the other surface, a stretch no
        // bound parts, halved to the root's width until the search gave up, nine milliseconds at
        // each of a ridge's 1537 points beside a slab's floor touching a block's top)
        let periods = a.periods();
        let [lo,hi] = (0..2).fold([-reach,reach],|[lo,hi],k| {
            let rate = n[k]/sp[k];
            let whole = periods[k].is_some_and(|per| d[k][1]-d[k][0] >= per*(1.-part::ROUNDED));
            if whole || !(rate.abs() > 0.) { return [lo,hi] }
            let ends = [(d[k][0]-part::PART*w[k]-uv[k])/rate,(d[k][1]+part::PART*w[k]-uv[k])/rate];
            [lo.max(ends[0].min(ends[1])),hi.min(ends[0].max(ends[1]))]
        });
        let roots = crate::util::isolate::roots_by(&crate::util::isolate::Bounded(&bound),crate::util::meter::Stage::Ray,&fold,
            [lo,hi],tol.root(),&|t| g(t).abs() <= tol.length()).unwrap_or_default();
        // (a crossing where `f` goes on past it to the other side of nought by more than the
        // tolerance: beside a side the box ends on that lies in the other surface, `f` stays within
        // rounding of nought, and the rounding's own changes of sign are no crossing)
        let past = |t: f64,end: f64| (1..=8).any(|i| { let x = g(t+(end-t)*i as f64/8.); x*v < 0. && x.abs() > tol.length() });
        let plus = roots.iter().filter(|x| x.at > 0. && !x.touch && past(x.at,hi)).map(|x| x.at).fold(f64::INFINITY,f64::min);
        let minus = roots.iter().filter(|x| x.at < 0. && !x.touch && past(x.at,lo)).map(|x| x.at).fold(f64::NEG_INFINITY,f64::max);
        if !(plus.is_finite() && minus.is_finite()) || !inside(at(plus)) || !inside(at(minus)) { flush(&mut sides,&mut out); continue }
        sides[0].push(a.point(at(plus)));
        sides[1].push(a.point(at(minus)));
    }
    flush(&mut sides,&mut out);
    out
}

/// From a critical point of `f` that is no zero of it, the points of the meeting reached walking
/// down (or up) `|f|`'s gradient toward zero in eight ways out: a branch closing round it is met so.
fn descents(a: &Surface,d: [[f64;2];2],b: &Surface,uv: Uv,tol: Tol) -> Vec<V> {
    let w = [d[0][1]-d[0][0],d[1][1]-d[1][0]];
    let h = [w[0]*DIFFERENCE,w[1]*DIFFERENCE];
    let mut out = Vec::new();
    for k in 0..8 {
        let ang = std::f64::consts::TAU*k as f64/8.;
        let mut x = [uv[0]+0.01*w[0]*ang.dcos(),uv[1]+0.01*w[1]*ang.dsin()];
        let sign = f(a,b,uv).signum();
        let mut last = f(a,b,x);
        for _ in 0..400 {
            if !(x[0] >= d[0][0] && x[0] <= d[0][1] && x[1] >= d[1][0] && x[1] <= d[1][1]) { break }
            let (fx,g,_) = jet(a,b,x,h);
            if fx.abs() <= tol.length() || fx.signum() != sign {
                // bracketed between the last step and this one: bisect along the gradient line
                out.push(a.point(x));
                break
            }
            let gn = (g[0]*g[0]/(w[0]*w[0])+g[1]*g[1]/(w[1]*w[1])).sqrt().max(part::NOUGHT);
            // a step a fiftieth of the box across, scaled to the gradient, down |f|
            let s = 0.02/gn;
            x = [x[0]-sign*s*g[0]/(w[0]*w[0])*w[0]*w[0],x[1]-sign*s*g[1]/(w[1]*w[1])*w[1]*w[1]];
            let fx = f(a,b,x);
            if fx.abs() >= last.abs() && fx.signum() == sign { break }
            last = fx;
        }
    }
    out
}

/// How the two stand along a curve over the shared box: touching where `|∇a × ∇b|` stays under a
/// thousandth all along its points within it, else crossing.
fn contact(a: &Surface,b: &Surface,c: &Curve,(lo,hi): (V,V)) -> Contact {
    let span = match c.period() { Some(p) => [0.,p],None => match c {
        Curve::Line {p,d} => {
            // the stretch within the box: a line's
            let (mut t0,mut t1) = (f64::NEG_INFINITY,f64::INFINITY);
            for k in 0..3 {
                if d[k].abs() < part::NOUGHT { continue }
                let (x,y) = ((lo[k]-p[k])/d[k],(hi[k]-p[k])/d[k]);
                t0 = t0.max(x.min(y)); t1 = t1.min(x.max(y));
            }
            if !(t1 > t0) { return Contact::Crossing }
            [t0,t1]
        }
        Curve::BSpline(s) => s.domain(),
        Curve::Traced(t) => [0.,(t.pts.len()-1) as f64],
        _ => [0.,1.],
    } };
    let mut any = false;
    for j in 0..=64 {
        let p = c.point(span[0]+(span[1]-span[0])*j as f64/64.);
        if (0..3).any(|k| p[k] < lo[k] || p[k] > hi[k]) { continue }
        any = true;
        if norm(cross(unit_or(a.gradient(p)),unit_or(b.gradient(p)))) > CROSSING { return Contact::Crossing }
    }
    if any { Contact::Touching } else { Contact::Crossing }
}

/// **Why a meeting's march answered nothing** (#780 R3): refused as shallow (`ssi::Shallow`), which
/// the meeting is read past (`marched`), or for any other reason, which stands.
#[derive(Debug)]
pub(crate) enum Unmarched { Shallow(super::ssi::Shallow),Failed(KernelError) }

impl From<super::ssi::Shallow> for Unmarched { fn from(e: super::ssi::Shallow) -> Unmarched { Unmarched::Shallow(e) } }
impl From<KernelError> for Unmarched { fn from(e: KernelError) -> Unmarched { Unmarched::Failed(e) } }
impl From<Unmarched> for KernelError {
    fn from(e: Unmarched) -> KernelError { match e { Unmarched::Shallow(e) => e.into(),Unmarched::Failed(e) => e } }
}

/// **A meeting marched, and read past a march refused as shallow** (#778 T3, T4): the one fallback
/// for every meeting with no closed form (#780 R3) — ridges, then the trace, then a march in both
/// surfaces' parameters for what it refuses (#942 F1). `march(known, past)` traces the meeting of `a` over `da` and `b` over `db`
/// (`sides`) through its seeds, the branches `known` already held (a march ends where it comes to
/// one); `past` once a refusal has been read past, where a seed whose march is refused again stands
/// where the branches read the meeting and is passed by (`traced_alone`).
///
/// It is marched first with the meeting's ridges where the caller read them before (`ridged`, with
/// the saddles of the same critical sets), else with none. Refused as shallow, the meeting is read
/// from its critical set over the `sides` and `seeds` the caller then gives (`past_inputs`, asked
/// only here: the seeds clear of `ridged` already): its ridges, where the caller had not read them
/// — over the parameters of the side `ridge_order` puts first, the other's where those hold none —
/// and each seed no new branch holds marched in both surfaces' parameters at once (`parametric`),
/// one it settles onto a branch known already giving none, and the point the march was refused at
/// marched so too, counted only for what it finds; then it is marched again with them known.
/// Refused as before where a seed the march does not settle stands on the meeting, held by no
/// branch, or where there was no seed to read past. The march's curves, and every branch known.
pub(crate) fn marched<'s>(ridged: Option<(Sampled,Vec<Saddle>)>,tol: Tol,
    past_inputs: impl FnOnce() -> ([(&'s Surface,[[f64;2];2]);2],Vec<V>),
    march: &mut dyn FnMut(&Sampled,bool) -> Result<Vec<Curve>,Unmarched>) -> Result<(Vec<Curve>,Vec<Branch>),KernelError> {
    let read = ridged.is_some();
    let (mut branches,mut saddles) = ridged.unwrap_or_else(|| (Sampled::new(Vec::new()),Vec::new()));
    let refused = match march(&branches,false) {
        Ok(t) => return Ok((t,branches.into_branches())),
        Err(Unmarched::Shallow(e)) => e,
        Err(Unmarched::Failed(e)) => return Err(e),
    };
    let known = branches.branches().len();
    let ([(a,da),(b,db)],seeds) = past_inputs();
    if !read {
        let sides = [(a,da,b),(b,db,a)];
        // a side of either box lying in the other surface is a branch read off it, and where the
        // march was refused on one, no ridge is sought (#1154: a round's canal touching a wall
        // along its contact, the touch at its box's edge, which a ridge over the canal's
        // parameters does not reach and one over the wall's reads the canal's distance by a search
        // at every sample)
        let edged: Vec<Branch> = sides.iter().flat_map(|&(s,d,o)| box_sides_on(s,d,o,tol)).collect();
        // (held too where the march was refused past either box: no point of these faces, the
        // touch run on past them; a shallow stretch inside them no side holds is refused again
        // when the march is read with these known)
        let held = !edged.is_empty() && (!(in_box(a,da,refused.at,tol) && in_box(b,db,refused.at,tol))
            || edged.iter().any(|br| br.curve.passes(refused.at,tol.on_curve())));
        branches.extend(edged);
        if !held {
            let mut fresh: Vec<Branch> = Vec::new();
            for (s,d,o) in ridge_order(a,b).map(|k| sides[k]) {
                let set = critical_within(s,d,o,tol);
                saddles.extend(saddles_of(s,&set,tol));
                for r in ridges_from(s,d,o,&set,tol)? { fresh.extend(ridge_branches(s,d,o,&r,tol)) }
                if !fresh.is_empty() { break }
            }
            branches.extend(fresh);
        }
    }
    // **with a touch along a curve known now, the march is asked again** (#1183): one refused where
    // it came to that touch runs to where its branch crosses it. Taken only where every curve it
    // gives that comes to the touch ends on it: one stopped beside it (a rolled round's canal against
    // a torus, the canal's distance too rough to be followed down) leaves a gap no edge closes, and
    // the meeting is read past the refusal as below, as it is where the march is refused again
    let touching: Vec<&Curve> = branches.branches()[known..].iter().filter(|br| br.contact == Contact::Touching).map(|br| &br.curve).collect();
    if !touching.is_empty() {
        match march(&branches,false) {
            Ok(t) => {
                let short = |p: V| on_a_branch(a,b,&branches,p,tol)
                    && !touching.iter().any(|c| c.passes(p,tol.on_curve()));
                if !t.iter().filter(|c| c.period().is_none()).filter_map(|c| crate::geom::curve_domain(c).map(|d| d.map(|x| c.point(x))))
                    .flatten().any(short) { return Ok((t,branches.into_branches())) }
            }
            Err(Unmarched::Shallow(_)) => {}
            Err(Unmarched::Failed(e)) => return Err(e),
        }
    }
    // (the seeds are clear of the branches known before: whichever they are on is a new one)
    let free: Vec<V> = seeds.into_iter().filter(|&p| !on_a_branch(a,b,&branches,p,tol)).collect();
    // each marched in both surfaces' parameters at once (#942 F1, `parametric`): the meeting's own
    // point settled at every step, no foot read on either surface — so it holds at a pinch, and
    // where one surface's parameters degenerate (a circle a hair from a ball's pole), where a level
    // curve read through one surface's parameters strays from the meeting or closes on itself;
    // whether it gave a branch (or settled onto one known)
    let (lo,hi) = shared(reach(a,da),reach(b,db));
    let mut crossing: Vec<Branch> = Vec::new();
    let mut seed = |p: V| -> bool {
        // (a seed is near the meeting, not on it: one the march settles onto a branch found already
        // gives that branch again, known by its middle)
        let on = |q: V,crossing: &[Branch]| branches.branches().iter().chain(crossing)
            .any(|br| br.curve.passes(q,tol.on_curve()));
        if on(p,&crossing) { return true }
        let Some(curve) = parametric(a,b,p,lo,hi,Some([da,db]),&saddles,tol) else { return false };
        let Some([t0,t1]) = crate::geom::curve_domain(&curve) else { return false };
        let mid = curve.point(0.5*(t0+t1));
        if !on(mid,&crossing) { crossing.push(Branch {curve,contact:Contact::Crossing}) }
        true
    };
    let left: Vec<V> = free.iter().copied().filter(|&p| !seed(p)).collect();
    // **where the march was refused is a seed too**: a point on both where it set out or stood,
    // so a loop no edge crosses, found by the search inside both faces and too shallow to march
    // along `∇a × ∇b` (two cylinders crossed a hair deep, meeting at 0.08° round a loop 0.015
    // across, no ridge there and no edge's seed), is marched as an edge's seed is. Only what it
    // finds counts: where the two touch there (a ball at a pipe's end, at 0.00°) it settles
    // nowhere, and the meeting is read as before, by its ridges and its edges' seeds
    if !on_a_branch(a,b,&branches,refused.at,tol) { seed(refused.at); }
    branches.extend(crossing);
    // (refused as before where a seed the march does not settle stands on the meeting itself — on
    // both surfaces, held by no branch: a branch is there that nothing read — or where there was
    // nothing to read past; a seed off either patch, or beside the meeting, holds none)
    // (on each patch: a seed on both surfaces past either box — where two faces of one surface are
    // read against the other, a seed of the one at its own touch is on the other's surface past its
    // box — is no point of this meeting, #1065)
    let on_both = |p: V| [(a,da),(b,db)].iter().all(|&(s,d)| distance(s.point(s.inverse(p)),p) <= tol.on_curve() && in_box(s,d,p,tol));
    let stuck: Vec<V> = left.into_iter().filter(|&p| on_both(p) && !on_a_branch(a,b,&branches,p,tol)).collect();
    if super::debug() { eprintln!("brep: past a shallow refusal of a {} and a {}: {known} known, {} branches now, {} seeds free, {} stuck on the meeting",
        a.kind(),b.kind(),branches.branches().len(),free.len(),stuck.len());
        for br in branches.branches() { if let Some([t0,t1]) = crate::geom::curve_domain(&br.curve) { eprintln!("brep:   a {:?} branch from {:?} to {:?}",br.contact,br.curve.point(t0),br.curve.point(t1)) } }
        for p in &stuck { eprintln!("brep:   stuck {p:?}") } }
    if !stuck.is_empty() || branches.branches().len() == known && free.is_empty() { return Err(refused.into()) }
    if super::debug() {
        eprintln!("brep: a meeting read from its ridges and marched in both surfaces' parameters: {} branches",branches.branches().len());
        for br in branches.branches() { if let Curve::BSpline(s) = &br.curve { let [t0,t1] = s.domain();
            eprintln!("brep:   {:?} from {:?} to {:?}",br.contact,br.curve.point(t0),br.curve.point(t1)) } }
        for s in &free { eprintln!("brep:   seed {s:?}") }
    }
    let t = march(&branches,true)?;
    Ok((t,branches.into_branches()))
}

/// **A point two surfaces stand parallel at and do not meet** (#711): `at`, and `gap`, how far from
/// it the meeting passes at the nearest, `√(2 |f| / |κ|)`. At a saddle of the distance `f` two
/// branches of the meeting pass, one either side.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Saddle { at: V,gap: f64 }

/// The isolated critical points of `set` (rank 2, over `a`) farther off the meeting than a touch is
/// read from (`ON_CURVE`).
fn saddles_of(a: &Surface,set: &[Critical],tol: Tol) -> Vec<Saddle> {
    set.iter().filter(|c| c.rank == 2 && c.value.abs() > tol.on_curve() && c.curvature.abs() > 0.)
        .map(|c| Saddle {at:a.point(c.uv),gap:(2.*c.value.abs()/c.curvature.abs()).sqrt()}).collect()
}

/// The longest step a march takes, of how far it stands from a saddle beside the meeting.
const PAST_SADDLE: f64 = 0.25;

/// **The most points a branch marched in both surfaces' parameters is fitted through**, its cubic's
/// refined or its polyline's.
const MARCHED_MOST: usize = 200_000;

/// **Where two surfaces meet, marched in both their parameters at once** (#942 F1, `marched`'s
/// fallback; first the general road's, `swept::general::beside_rails`): from `seed` (on
/// both), the solutions `x = (u_a, v_a, u_b, v_b)` of `A(u_a, v_a) = B(u_b, v_b)` followed both ways
/// — each step along the null vector of the 3 × 4 Jacobian `[A_u A_v −B_u −B_v]` (its signed 3 × 3
/// minors), scaled to a length in space, and brought back by minimum-norm Newton steps until the two
/// points stand within a thousandth of `tol` — until a point leaves the box `[lo, hi]` or either
/// surface's patch. Where the two all but touch the march in space (`ssi::trace`, along
/// `∇A × ∇B`) is refused, but the meeting itself is no worse read here than the Jacobian's least
/// singular value says: two fans at 0.02° lose a few thousand roundings. The points are fitted by a
/// cubic through them by chord length, the meeting's own point between two settled in where it
/// strays from them by more than a quarter of `tol`. None where the seed does not settle, or the
/// march goes nowhere. No step is longer than `PAST_SADDLE` of the way to one of the `saddles`.
pub(crate) fn parametric(a: &Surface,b: &Surface,seed: V,lo: V,hi: V,boxes: Option<[[[f64;2];2];2]>,saddles: &[Saddle],
    tol: Tol) -> Option<Curve> {
    type X = [f64;4];
    let parts = |x: X| { let (pa,au,av) = a.d1([x[0],x[1]]); let (pb,bu,bv) = b.d1([x[2],x[3]]); (sub(pa,pb),[au,av,scale(bu,-1.),scale(bv,-1.)],pa) };
    // minimum-norm Newton onto the meeting: the point, and the Jacobian there
    let settle = |mut x: X| -> Option<(X,V,[V;4])> {
        for _ in 0..60 {
            let (f,j,p) = parts(x);
            // (to a millionth of `tol`: where the two all but touch, a residual moves the point along
            // their common normal by itself over the sine of their angle, 3e3 times at 0.02°)
            if crate::util::space::norm(f) <= tol.converged() { return Some((x,p,j)) }
            let m: [V;3] = std::array::from_fn(|r| std::array::from_fn(|c| (0..4).map(|k| j[k][r]*j[k][c]).sum()));
            let y = crate::ssi::solve3(m,f);
            if !y.iter().all(|v| v.is_finite()) { return None }
            let d: X = std::array::from_fn(|k| -dot(j[k],y));
            x = std::array::from_fn(|k| x[k]+d[k]);
        }
        let (f,j,p) = parts(x);
        (crate::util::space::norm(f) <= tol.length()).then_some((x,p,j))
    };
    // the null vector of the Jacobian: each component its signed minor
    let null = |j: &[V;4]| -> X {
        let det = |c: [usize;3]| dot(j[c[0]],cross(j[c[1]],j[c[2]]));
        [det([1,2,3]),-det([0,2,3]),det([0,1,3]),-det([0,1,2])]
    };
    let ua = a.inverse(seed);
    let ub = b.inverse(seed);
    let Some((x0,p0,j0)) = settle([ua[0],ua[1],ub[0],ub[1]]) else {
        if crate::debug() {
            let mut x = [ua[0],ua[1],ub[0],ub[1]];
            let mut said = Vec::new();
            for _ in 0..12 {
                let (f,j,_) = parts(x);
                said.push(format!("{:.1e}",crate::util::space::norm(f)));
                let m: [V;3] = std::array::from_fn(|r| std::array::from_fn(|c| (0..4).map(|k| j[k][r]*j[k][c]).sum()));
                let y = crate::ssi::solve3(m,f);
                if !y.iter().all(|v| v.is_finite()) { said.push("singular".into()); break }
                let d: X = std::array::from_fn(|k| -dot(j[k],y));
                x = std::array::from_fn(|k| x[k]+d[k]);
            }
            eprintln!("brep: a march's seed {seed:?} ({} at {ua:?}, {} at {ub:?}) settles nowhere: {}",a.kind(),b.kind(),said.join(" "))
        }
        return None
    };
    let inside = |p: V| (0..3).all(|k| p[k] >= lo[k]-tol.length() && p[k] <= hi[k]+tol.length());
    let on_patches = |p: V| a.off_patch(p).unwrap_or(0.) <= tol.flat() && b.off_patch(p).unwrap_or(0.) <= tol.flat();
    // (and within each surface's box of parameters, where it is given: a periodic one read round its
    // period, a hair past its edges counted in)
    let in_boxes = |x: &X| boxes.is_none_or(|bx| [(a,0),(b,1)].iter().all(|&(s,i)| {
        let periods = s.periods();
        (0..2).all(|k| {
            let (d,w) = (bx[i][k],bx[i][k][1]-bx[i][k][0]);
            let v = periods[k].map_or(x[2*i+k],|per| super::geom::around(x[2*i+k],d[0],per));
            v >= d[0]-part::PART*w && v <= d[1]+part::PART*w
        })
    }));
    let size = distance(lo,hi);
    let h0 = FIRST_STEP*size;
    let mut halves: Vec<Vec<(X,V)>> = Vec::new();
    let mut closed = false;
    for sense in [1.,-1.] {
        if closed { break }
        let mut pts = vec![(x0,p0)];
        let (mut x,mut p) = (x0,p0);
        let mut last: Option<X> = None;
        let mut h = h0;
        let floor = part::FINE*h0;
        // the Jacobian at `x`, carried from the step that settled there
        let mut j = j0;
        // the meeting's tangent in space at a point: the null vector carried onto `a`
        let along = |j: &[V;4],t: &X| add(scale(j[0],t[0]),scale(j[1],t[1]));
        // the last step shortened for its turn alone (its point, Jacobian and length): taken where
        // every shorter one fails
        let mut turned: Option<(X,V,[V;4],f64)> = None;
        // the longest step that landed behind where it set out: taken where no shorter one lands at all
        let mut behind: Option<(X,V,[V;4],f64)> = None;
        for _ in 0..20_000 {
            let mut t = null(&j);
            // (scaled to a unit step in space, and held to the way the march has gone)
            let speed = norm(along(&j,&t));
            if !(speed > 0.) { break }
            t = t.map(|v| v/speed);
            let way = match last { Some(l) => if (0..4).map(|k| l[k]*t[k]).sum::<f64>() < 0. { -1. } else { 1. },None => sense };
            t = t.map(|v| v*way);
            // **no step past a saddle beside the meeting** (#711): two branches turn away from each
            // other there within its gap, and a step over it landed on the other, its way at either
            // end the same
            for s in saddles { h = h.min(PAST_SADDLE*distance(p,s.at).max(s.gap)) }
            let next = settle(std::array::from_fn(|k| x[k]+h*t[k]));
            let why = |w: &str| if crate::debug() { eprintln!("brep: a march stops at {p:?} after {} points: {w}",pts.len()) };
            // (a step that does not settle, or went far off its length, shortened)
            let landed = next.filter(|&(_,q,_)| { let moved = distance(p,q); moved <= 1.5*h && moved >= 0.5*h });
            // **a step that lands behind where it set out is the last resort** (#1065): beside a touch
            // the two are all but parallel, and Newton slides along them about as far as the step was
            // long, either way. Taken at once, the march walked back over it to its first point and was
            // called closed there, its branch ending short of the touch; every step down to the shortest
            // is tried first (where the two touch along a whole curve none may land ahead)
            let ahead = along(&j,&t);
            let landed = match landed {
                Some((y,q,jy)) if dot(sub(q,p),ahead) <= 0. => { behind.get_or_insert((y,q,jy,h)); None }
                l => l,
            };
            // **a step turns through no more than the trace's few degrees** (`ssi::STEP_TURN`):
            // the meeting's tangent in space at either end. Bounded by its length alone, a loop
            // smaller than the box's thousandth step was marched round in seven steps, passed its
            // start before the eight a close is looked for after, and closed on its second time
            // round — the loop of two cylinders crossed a hair deep (0.015 across) laid twice, its
            // hole cut twice from each face's area. A step shortened for its turn whose shorter
            // steps do not land (the tangent swinging about beside a touch, where a step shorter
            // still settles off its length) is taken as it was: the march no worse for the bound
            let turn = landed.map(|(_,_,jy)| dot(ahead,unit(along(&jy,&null(&jy)))).abs());
            let (y,q,jy,turn) = match (landed,turn,turned) {
                (Some((y,q,jy)),Some(c),_) if c < super::ssi::STEP_TURN && h > floor => {
                    turned = Some((y,q,jy,h));
                    h *= 0.5;
                    continue
                }
                (Some((y,q,jy)),Some(c),_) => (y,q,jy,c),
                (None,_,Some((y,q,jy,ht))) => { h = ht; (y,q,jy,0.) }
                (None,_,None) if h > floor => { h *= 0.5; continue }
                _ if behind.is_some() => { let (y,q,jy,hb) = behind.unwrap(); h = hb; (y,q,jy,0.) }
                _ => { why(if next.is_none() { "no settling" } else { "no step its length" }); break }
            };
            (turned,behind) = (None,None);
            if !inside(q) || !on_patches(q) || !in_boxes(&y) {
                why(if !inside(q) { "out of the box" } else if !in_boxes(&y) { "out of its parameters" } else { "off a patch" });
                // (the last step halved onto where it leaves: the branch ends on the patch's edge, or
                // the box's, not up to a step short of it)
                let (mut a0,mut a1) = (0.,h);
                let mut end = None;
                for _ in 0..60 {
                    let m = 0.5*(a0+a1);
                    match settle(std::array::from_fn(|k| x[k]+m*t[k])) {
                        Some((y,q,_)) if inside(q) && on_patches(q) && in_boxes(&y) => { a0 = m; end = Some((y,q)) }
                        _ => a1 = m,
                    }
                    if a1-a0 <= tol.root() { break }
                }
                // (one landing within a quarter step of the last point stands for it: two points a
                // hair apart set the cubic through them ringing)
                if let Some(e) = end {
                    if distance(e.1,p) < 0.25*h && pts.len() > 1 { pts.pop(); }
                    if distance(e.1,pts.last().unwrap().1) > tol.length() { pts.push(e) }
                }
                break
            }
            // (back where it started — the step passing by its first point — the branch is closed, its
            // last point its first, and not marched again the other way)
            if pts.len() > 8 && crate::util::space::segment_distance(p0,p,q) < 0.25*h {
                if distance(p,p0) < 0.25*h { pts.pop(); }
                // (its parameters the first point's carried round each period the march went round,
                // so the point between it and the last is read on the branch, not across the period)
                let periods = [a.periods(),b.periods()];
                let round: X = std::array::from_fn(|k| periods[k/2][k%2].map_or(x0[k],|per| x0[k]+per*((x[k]-x0[k])/per).round()));
                pts.push((round,p0));
                closed = true;
                if crate::debug() { eprintln!("brep: a march closes on itself after {} points",pts.len()) }
                break
            }
            last = Some(t);
            pts.push((y,q));
            (x,p,j) = (y,q,jy);
            if turn > super::ssi::STEP_STRAIGHT { h = (h*1.5).min(h0) }
        }
        if crate::debug() { eprintln!("brep: a march's half of {} points, from {p0:?} to {:?}",pts.len(),pts.last().map(|e| e.1)) }
        halves.push(pts);
    }
    let mut chain: Vec<(X,V)> = halves.get(1).map_or(Vec::new(),|h| h.iter().rev().cloned().collect());
    chain.extend(halves[0].iter().skip(if halves.len() > 1 { 1 } else { 0 }).cloned());
    if chain.len() < 2 { return None }
    laid_through(chain,&|x| settle(x).map(|(y,p,_)| (y,p)),tol)
}

/// **A curve through a march's points**, each its parameters and its place, `settle` giving the
/// meeting's own point from parameters near it (`parametric`; a branch marched from the corner it is
/// born at, `swept::general::born`): the cubic through them by chord length, refined where it strays
/// from the meeting by more than a quarter of `tol`, and where no cubic follows it a polyline.
pub(crate) fn laid_through<const N: usize>(mut chain: Vec<([f64;N],V)>,settle: &dyn Fn([f64;N]) -> Option<([f64;N],V)>,tol: Tol)
    -> Option<Curve> {
    // the cubic, refined where it strays from the meeting halfway between two of its points, for as
    // long as each round brings its worst stray down to a quarter or less, within the points a
    // branch may have (a cubic that follows the meeting strays as the cube of its spacing, an
    // eighth a round: one round past a pinch's turn, three times as many points round a long loop
    // met at under a degree)
    let mut before = f64::INFINITY;
    for _ in 0..8 {
        let xs: Vec<V> = chain.iter().map(|c| c.1).collect();
        let mut params = vec![0.];
        for w in xs.windows(2) { params.push(params.last().unwrap()+distance(w[0],w[1]).max(part::NOUGHT)) }
        let length = *params.last().unwrap();
        let params: Vec<f64> = params.iter().map(|t| t/length).collect();
        let Some(curve) = crate::nurbs::interpolate(&xs,&params,3.min(xs.len()-1)) else {
            if crate::debug() { eprintln!("brep: marched {} points, not interpolated",xs.len()) }
            return None
        };
        let mut more: Vec<(usize,([f64;N],V))> = Vec::new();
        let mut worst = 0f64;
        for i in 0..chain.len()-1 {
            let mid: [f64;N] = std::array::from_fn(|k| 0.5*(chain[i].0[k]+chain[i+1].0[k]));
            let Some((y,q)) = settle(mid) else { continue };
            // (its distance to the cubic's nearest point between the two, by golden sections)
            let gap = |t: f64| distance(curve.point(t),q);
            let (mut l,mut r) = (params[i],params[i+1]);
            for _ in 0..80 {
                let (m1,m2) = (r-(r-l)*0.618_033_988_749_895,l+(r-l)*0.618_033_988_749_895);
                if gap(m1) <= gap(m2) { r = m2 } else { l = m1 }
            }
            let off = gap(0.5*(l+r));
            worst = worst.max(off);
            if off > tol.fit() { more.push((i+1,(y,q))) }
        }
        if more.is_empty() { return Some(Curve::BSpline(std::sync::Arc::new(curve))) }
        if crate::debug() { eprintln!("brep: marched {} points, {} more, the worst {worst:e} off",chain.len(),more.len()) }
        if !(worst <= 0.25*before) || chain.len()+more.len() > MARCHED_MOST { break }
        before = worst;
        for (i,m) in more.into_iter().rev() { chain.insert(i,m) }
    }
    // (where no cubic follows it — about a pinch the meeting turns within a few points — a
    // polyline through the meeting's points, each chord halved until its middle stands within a
    // quarter of `tol` of the meeting's own point there)
    let mut fine: Vec<([f64;N],V)> = vec![chain[0]];
    for w in chain.windows(2) {
        let mut todo = vec![(w[0],w[1],0)];
        while let Some((p,q,depth)) = todo.pop() {
            // Every outstanding interval must emit at least its
            // right endpoint. Splitting one adds another mandatory
            // endpoint. Check the point budget before a Newton solve.
            if fine.len()+todo.len()+1 > MARCHED_MOST { return None }
            // At the depth limit the original chord is kept either
            // way. Its midpoint can cost 60 Newton steps at a pinch.
            if depth < 24 {
                let mid: [f64;N] = std::array::from_fn(|k| 0.5*(p.0[k]+q.0[k]));
                if let Some((y,x)) = settle(mid) {
                    if distance(scale(add(p.1,q.1),0.5),x) > tol.fit() {
                        let m = (y,x);
                        todo.push((m,q,depth+1));
                        todo.push((p,m,depth+1));
                        continue
                    }
                }
            }
            fine.push(q);
        }
    }
    let xs: Vec<V> = fine.iter().map(|c| c.1).collect();
    let mut params = vec![0.];
    for w in xs.windows(2) { params.push(params.last().unwrap()+distance(w[0],w[1]).max(part::NOUGHT)) }
    let length = *params.last().unwrap();
    let params: Vec<f64> = params.iter().map(|t| t/length).collect();
    if crate::debug() { eprintln!("brep: marched as a polyline of {} points",xs.len()) }
    crate::nurbs::interpolate(&xs,&params,1).map(|c| Curve::BSpline(std::sync::Arc::new(c)))
}

/// **The meeting of `a` and `b` through `seeds`, by the one fallback** (#942 F1): traced through
/// them in space (`ssi::trace`), and read past a refusal as shallow as every meeting with no closed
/// form is (`marched`), each seed then marched in both surfaces' parameters (`parametric`). No
/// ridges are read: the branches asked for are those through the seeds (the general road's beside
/// its rails, the trim's completed from a witness). `da` and `db` are the two surfaces' boxes of
/// parameters, `[lo, hi]` the box in space the meeting is wanted within. The curves of every branch
/// read; refused where a seed stands on the meeting and nothing reads its branch.
#[allow(clippy::too_many_arguments)]
pub(crate) fn through(a: &Surface,da: [[f64;2];2],b: &Surface,db: [[f64;2];2],seeds: &[V],lo: V,hi: V,tol: Tol)
    -> Result<Vec<Curve>,KernelError> {
    let (traced,branches) = marched(Some((Sampled::new(Vec::new()),Vec::new())),tol,|| ([(a,da),(b,db)],seeds.to_vec()),&mut |known,past| {
        if !past { return Ok(super::ssi::trace_within(a,b,seeds,lo,hi,tol)?) }
        // (past a refusal, each seed no branch holds traced alone, one refused again passed by)
        let seeds: Vec<V> = seeds.iter().copied().filter(|&p| !on_a_branch(a,b,known,p,tol)).collect();
        let mut found = Vec::new();
        traced_alone(&seeds,&mut found,&mut |p| super::ssi::trace_within(a,b,&[p],lo,hi,tol),tol);
        Ok(found)
    })?;
    Ok(traced.into_iter().chain(branches.into_iter().map(|br| br.curve)).collect())
}

/// **The sides of the box `d` of `s`'s parameters that lie in `o`**, each as a branch: a side whose
/// 33 points, and its places between either surface's marks (`side_places`), are all within
/// `ON_CURVE` of `o`, a B-spline sheet's as the spline it is (`net_side`), any other fitted through 65,
/// or as many more as bring the fit within `ON_CURVE` of them all, touching where `o`'s normal is along
/// `s`'s at every point, crossing otherwise. A periodic parameter's box spanning its period has no side
/// that way.
pub(crate) fn box_sides_on(s: &Surface,d: [[f64;2];2],o: &Surface,tol: Tol) -> Vec<Branch> {
    let periods = s.periods();
    let mut out = Vec::new();
    for k in 0..2 {
        if periods[k].is_some_and(|p| d[k][1]-d[k][0] >= p*(1.-part::PART)) { continue }
        for &at in &d[k] {
            let uv = |t: f64| { let x = d[1-k][0]+t*(d[1-k][1]-d[1-k][0]); if k == 0 { [at,x] } else { [x,at] } };
            let on = (0..=32).all(|i| {
                let p = s.point(uv(i as f64/32.));
                distance(o.point(o.inverse(p)),p) <= tol.on_curve()
            });
            if !on { continue }
            // (then where it could leave `o` between them: a side of sixteen waves stands in a plane
            // at every thirty-second)
            let places: Vec<V> = side_places(s,1-k,[d[1-k][0],d[1-k][1]],&uv,o);
            if !places.iter().all(|&p| distance(o.point(o.inverse(p)),p) <= tol.on_curve()) { continue }
            let touching = (0..=8).all(|i| {
                let q = uv(i as f64/8.);
                match (s.normal(q),o.normal(o.inverse(s.point(q)))) {
                    (Some(n),Some(m)) => norm(cross(n,m)) <= part::PARALLEL,
                    _ => false,
                }
            });
            let near = |c: &Curve| places.iter().all(|&p| distance(c.point(c.inverse(p)),p) <= tol.on_curve());
            // (none where no such fit comes near the side: its waves are more than a branch is laid by)
            let curve = net_side(s,d,k,at).filter(near).or_else(|| (6..=12).find_map(|n| {
                let n = 1usize << n;
                let pts: Vec<V> = (0..=n).map(|i| s.point(uv(i as f64/n as f64))).collect();
                fitted(&pts).filter(near)
            }));
            if let Some(curve) = curve {
                out.push(Branch {curve,contact:if touching { Contact::Touching } else { Contact::Crossing }})
            }
        }
    }
    out
}

/// **The side of a B-spline sheet's box `d` where its parameter `k` is `at`**, exactly: the end row or
/// column of the net that reaches there (`Net::segment`), a spline. A fit at even steps comes near one
/// whose curvature jumps at a knot only as the square of its step, 3.4e-7 off through 4,097 points where
/// 1.8e-7 was asked. None for any other surface.
fn net_side(s: &Surface,d: [[f64;2];2],k: usize,at: f64) -> Option<Curve> {
    let Surface::BSpline(_,n) = s else { return None };
    let whole = n.domain();
    if (0..2).any(|k| !(d[k][0].max(whole[k][0]) < d[k][1].min(whole[k][1]))) { return None }
    let n = n.segment(d[0],d[1]);
    let last = at != d[k][0];
    let side = if k == 0 { n.row(if last { n.poles.len()-1 } else { 0 }) } else { n.column(if last { n.poles[0].len()-1 } else { 0 }) };
    Some(Curve::BSpline(std::sync::Arc::new(side)))
}

/// **Where a side of `s`'s box could leave `o` between even steps**: its parameter `k` running over
/// `span`, its point at a part `t` of the way at `uv(t)`. Its places between the marks of either surface
/// along it (`query::marks_across`, `Surface::marks`), three to a span, and, where `s` is defined by its
/// feature and has no breaks to say its waves, each thirty-second neared from its start by halves
/// (`Curve::places`).
fn side_places(s: &Surface,k: usize,span: [f64;2],uv: &dyn Fn(f64) -> [f64;2],o: &Surface) -> Vec<V> {
    let at = |t: f64| s.point(uv(t));
    let mut cuts = super::query::marks_across(&at,[0.,1.],o);
    cuts.extend(s.marks(k,[span[0].min(span[1]),span[0].max(span[1])]).into_iter().map(|x| (x-span[0])/(span[1]-span[0])));
    super::query::between_marks([0.,1.],cuts,matches!(s,Surface::Defined(..)) || matches!(o,Surface::Defined(..))).into_iter().map(at).collect()
}

/// The sides a meeting's ridges are read over, in the order they are tried: first the one whose
/// partner's distance is exact (a plane's, a quadric's, a torus's) where only one's is — a sheet's
/// is a numerical foot, too rough to difference twice — as indices of `[a, b]`.
pub(crate) fn ridge_order(a: &Surface,b: &Surface) -> [usize;2] {
    if exact_distance(a) && !exact_distance(b) { [1,0] } else { [0,1] }
}

/// **Each seed traced alone, past a refusal** (`marched`): one on a curve `found` already holds
/// passed by, and one whose march is refused as shallow again — standing where the ridges and level
/// curves read the meeting (a branch arriving tangent at a touch) — passed by too.
pub(crate) fn traced_alone(seeds: &[V],found: &mut Vec<Curve>,trace: &mut dyn FnMut(V) -> Result<Vec<Curve>,super::ssi::Shallow>,
    tol: Tol) {
    for &p in seeds {
        if found.iter().any(|c| c.passes(p,tol.on_curve())) { continue }
        if let Ok(more) = trace(p) { found.extend(more) }
    }
}

/// **The meeting of `a` over the box `da` of its parameters and `b` over `db`**, to `tol` (the
/// module's account).
pub fn meet(a: &Surface,da: [[f64;2];2],b: &Surface,db: [[f64;2];2],tol: f64) -> Result<Meeting,KernelError> {
    meeting_within(a,da,b,db,Tol::new(tol),true)
}

/// `meet`, its closed forms taken where `closed_forms`, else bypassed: the general method alone,
/// what each closed form is held to (#778 T5). An argument, not a switch, so nothing else changes.
pub fn meet_with(a: &Surface,da: [[f64;2];2],b: &Surface,db: [[f64;2];2],tol: f64,closed_forms: bool) -> Result<Meeting,KernelError> {
    meeting_within(a,da,b,db,Tol::new(tol),closed_forms)
}

/// `meet_with` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn meeting_within(a: &Surface,da: [[f64;2];2],b: &Surface,db: [[f64;2];2],tol: Tol,closed_forms: bool) -> Result<Meeting,KernelError> {
    if super::ssi::same_within(a,b,tol) { return Ok(Meeting {same:true,branches:Vec::new(),singular:Vec::new(),closed_form:true}) }
    let (ra,rb) = (reach(a,da),reach(b,db));
    let (lo,hi) = shared(ra,rb);
    let mut singular: Vec<Point> = Vec::new();
    // the definite touches, which the search passes where they are read alone over their radii
    // (`ssi::alone_over`, read only there)
    let mut touches: Vec<super::ssi::Touch> = Vec::new();
    // the Morse analysis in each surface's parameters: the critical set of the other's distance,
    // found once a side and read for the singular points, the ridges and the seeds (#780 R4)
    let sets = [critical_within(a,da,b,tol),critical_within(b,db,a,tol)];
    let mut critical: Vec<(V,bool)> = Vec::new();
    for (s,set) in [a,b].into_iter().zip(&sets) {
        for c in set {
            let p = s.point(c.uv);
            if (0..3).any(|k| p[k] < lo[k] || p[k] > hi[k]) { continue }
            critical.push((p,c.value.abs() <= tol.on_curve()));
        }
    }
    for &(p,zero) in &critical {
        if !zero || singular.iter().any(|q| distance(q.at,p) <= tol.near()) { continue }
        match super::ssi::touch(a,b,p) {
            Some(t) if t.branches.is_empty() => {
                singular.push(Point {at:p,kind:Singular::Touch});
                touches.push(t);
            }
            Some(t) => singular.push(Point {at:p,kind:Singular::Crossing(t.branches)}),
            // degenerate to second order: the two touch along a curve through it, said by its branch
            None => {}
        }
    }
    let start = crate::util::clock::Instant::now();
    let met = if closed_forms { intersect(a,b,tol.length()) } else { Ssi::Traced };
    crate::util::meter::meeting(a.kind(),b.kind(),!matches!(met,Ssi::Traced),start.elapsed());
    let (curves,closed_form,ridged) = match met {
        Ssi::Same => return Ok(Meeting {same:true,branches:Vec::new(),singular:Vec::new(),closed_form:true}),
        Ssi::Curves(cs) => (cs,true,Vec::new()),
        Ssi::Traced => {
            // the ridges of the meeting (#778 T2, T3): its touches along curves, and the crossings
            // beside them however shallow, read from the critical set found above — the general
            // road — over the parameters of the side read first (`ridge_order`); sampled once, for
            // every seed and cell asked whether it lies on one (#780 R4)
            let k = ridge_order(a,b)[0];
            let (s,d,o) = [(a,da,b),(b,db,a)][k];
            let mut ridged: Vec<Branch> = Vec::new();
            for r in ridges_from(s,d,o,&sets[k],tol)? { ridged.extend(ridge_branches(s,d,o,&r,tol)) }
            let from_ridges = Sampled::new(ridged);
            let mut seeds = boundary_seeds(a,da,b);
            seeds.extend(boundary_seeds(b,db,a));
            for ((s,d,o),set) in [(a,da,b),(b,db,a)].into_iter().zip(&sets) {
                for c in set {
                    if c.value.abs() > tol.on_curve() { seeds.extend(descents(s,d,o,c.uv,tol)); }
                }
            }
            // a seed where they touch traces nothing; the touch is a singular point; and a seed on a
            // branch a ridge holds is that branch
            let touch_points: Vec<V> = singular.iter().map(|q| q.at).collect();
            seeds.retain(|&p| !touch_points.iter().any(|&q| distance(p,q) <= tol.near()));
            if super::debug() { for &p in &seeds {
                let off = from_ridges.branches().iter().map(|br| distance(br.curve.point(br.curve.inverse(p)),p)).fold(f64::INFINITY,f64::min);
                eprintln!("brep: seed {p:?}: {off:e} from the ridges' {} branches, sine {:e}, on {}",from_ridges.branches().len(),
                    norm(cross(unit_or(a.gradient(p)),unit_or(b.gradient(p)))),on_a_branch(a,b,&from_ridges,p,tol));
            } }
            seeds.retain(|&p| !on_a_branch(a,b,&from_ridges,p,tol));
            // the meeting over both boxes: a seed on one's edge outside the other's box is none of it
            seeds.retain(|&p| in_box(a,da,p,tol) && in_box(b,db,p,tol));
            // marched through the seeds, and read past a march refused as shallow (`marched`)
            let saddles = [a,b].into_iter().zip(&sets).flat_map(|(s,set)| saddles_of(s,set,tol)).collect();
            let (traced,branches) = marched(Some((from_ridges,saddles)),tol,|| ([(a,da),(b,db)],seeds.clone()),&mut |known,past| {
                let mut traced = if past {
                    // (the seeds are clear of the ridges' branches: of those marched past too)
                    let seeds: Vec<V> = seeds.iter().copied().filter(|&p| !on_a_branch(a,b,known,p,tol)).collect();
                    let mut found = Vec::new();
                    traced_alone(&seeds,&mut found,&mut |p| super::ssi::trace_within(a,b,&[p],lo,hi,tol),tol);
                    found
                } else { super::ssi::trace_within(a,b,&seeds,lo,hi,tol)? };
                let curves: Vec<Curve> = known.branches().iter().map(|br| br.curve.clone()).collect();
                // what no seed reached, proved absent cell by cell between analytic surfaces
                if super::ssi::searchable(a) && super::ssi::searchable(b) {
                    let mut more = 0;
                    // a ridge's touches are stretches the two touch along, and a cell beside a branch
                    // a ridge holds is beside a known meeting
                    let stretches: Vec<(&Curve,[f64;2])> = known.branches().iter().filter(|br| br.contact == Contact::Touching)
                        .filter_map(|br| if let Curve::BSpline(s) = &br.curve { Some((&br.curve,s.domain())) } else { None }).collect();
                    // and a cell about a touch read alone is beside a known meeting, the point (#996 §3)
                    let alone: Vec<&super::ssi::Touch> = touches.iter().filter(|t| super::ssi::alone_over(a,b,t)).collect();
                    let mut beside = |p: V| alone.iter().any(|t| distance(t.at,p) <= t.radius) || on_a_branch(a,b,known,p,tol);
                    // (no faces trim the boxes: every part of them is the meeting's, none clear)
                    while let Some(p) = super::ssi::unseen_beside(a,da,b,&[traced.clone(),curves.clone()].concat(),&stretches,&mut beside,
                        &mut |_,_| false,lo,hi,tol)? {
                        more += 1;
                        if more > 64 { return Err(KernelError::failed(format!("a {} and a {} meet in more than 64 curves no seed reaches",a.kind(),b.kind())).into()) }
                        let found = match super::ssi::trace_within(a,b,&[p],lo,hi,tol) {
                            // past a refusal, one refused again stands where the branches read it
                            Err(_) if past => break,
                            found => found?,
                        };
                        if found.is_empty() {
                            return Err(KernelError::failed(format!("a {} and a {} meet at {p:?} in a curve that could not be traced",a.kind(),b.kind()))
                .at(crate::Witness::Point(p)).into())
                        }
                        traced.extend(found);
                    }
                }
                Ok(traced)
            })?;
            (traced,false,branches)
        }
    };
    // where two branches of a closed form cross (two cylinders of one radius whose axes cross)
    for i in 0..curves.len() { for j in i+1..curves.len() {
        let (Some(pi),Some(pj)) = (curves[i].period(),curves[j].period()) else { continue };
        for (_,q) in super::query::crossings_within(a,&curves[i],[0.,pi],&curves[j],[0.,pj],tol)?.unwrap_or_default() {
            if singular.iter().any(|s| distance(s.at,q) <= tol.near()) { continue }
            let ds = [curves[i].tangent(curves[i].inverse(q)),curves[j].tangent(curves[j].inverse(q))];
            singular.push(Point {at:q,kind:Singular::Crossing(ds.iter().flat_map(|&d| [d,scale(d,-1.)]).collect())});
        }
    } }
    let mut branches: Vec<Branch> = curves.into_iter().map(|c| { let contact = contact(a,b,&c,(lo,hi)); Branch {curve:c,contact} }).collect();
    branches.extend(ridged);
    Ok(Meeting {same:false,branches,singular,closed_form})
}

/// The part two boxes share, each widened by `pad`: empty (`geom::EMPTY`'s sense, a least corner
/// past the greatest) where they are apart, and where either is.
pub(crate) fn common(a: super::geom::Box3,b: super::geom::Box3,pad: f64) -> super::geom::Box3 {
    (std::array::from_fn(|k| a.0[k].max(b.0[k])-pad),std::array::from_fn(|k| a.1[k].min(b.1[k])+pad))
}

/// **What two surfaces are known to meet on** (#990, `Shared::known`): they are one, or they meet
/// on these curves and touch at these points besides — and whether that meeting was given, its
/// curves the whole of it on the caller's word (#1077: an edge crossing one steeply is read off the
/// crossing alone, `boolean::on_known`), or found by the kernel.
#[derive(Clone,Debug)]
pub(crate) enum Met {
    Same,
    On(Vec<Curve>,Vec<V>,bool),
}

/// **Meetings computed once and shared** (#735 A2): each distinct surface given an index, two faces
/// on surfaces the kernel holds the same (`ssi::same`) the same one, and each pair of indices'
/// closed-form meeting (`ssi::intersect`) found the first time any two faces on them are met and
/// handed to every other, so the same meeting curve bounds every face that uses it, bit for bit.
/// A meeting with no closed form is traced, and each curve traced kept for the pair of surfaces
/// whatever faces it was traced for (`traced`), so the faces met after it are seeded off it and
/// handed it, not tracing it again.
#[derive(Clone,Debug,Default)]
pub(crate) struct Shared {
    surfaces: Vec<Surface>,
    /// the box the faces given each index fill (`index_over`): the region it is one surface over
    regions: Vec<super::geom::Box3>,
    /// each kind's surfaces among them, which alone a surface of that kind is compared with
    of_kind: std::collections::BTreeMap<&'static str,Vec<usize>>,
    meetings: std::collections::BTreeMap<(usize,usize),Ssi>,
    traced: std::collections::BTreeMap<(usize,usize),Vec<Curve>>,
    /// each pair's meeting given before any is sought (#810, `Shared::give`), in either order, not
    /// yet asked for: no search is made for it
    given: std::collections::BTreeMap<(usize,usize),Vec<Curve>>,
    /// each pair's points of touching given beside its curves (#942 F3, `Shared::give`), in either order
    touches: std::collections::BTreeMap<(usize,usize),Vec<V>>,
    /// the pairs given, kept once asked for
    was_given: std::collections::BTreeSet<(usize,usize)>,
    /// each pair found to meet in no curve but rest on one another at a point alone
    /// (`ssi::meeting_resting`), in either order: that point (#994)
    rests: std::collections::BTreeMap<(usize,usize),V>,
    /// the branches each pair a hair off one another meets in (#1973, `near_axis`), the lower index first
    branches: std::collections::BTreeMap<(usize,usize),super::near_axis::Branches>,
    /// the edges each pair's meeting is settled on (#976, `settle`), in either order
    settled: std::collections::BTreeMap<(usize,usize),Vec<Curve>>,
    /// each index given a class of faces at once (`class`): two of one kind are apart by
    /// construction, read by no region (#994)
    classed: std::collections::BTreeSet<usize>,
}

impl Shared {
    /// The index of `s` among the surfaces seen: an earlier one it is the same as (exactly, or
    /// within `tol` where both are of the same kind), else a new one.
    pub(crate) fn index(&mut self,s: &Surface,tol: Tol) -> usize { self.index_over(s,tol,super::geom::EMPTY) }
    /// **The index of a face's surface** (#961, `tolerant`'s surface onto a surface): `index`, the
    /// surface `s` of a face filling the box `region`, the same as an earlier one where the two stand
    /// within `ON_CURVE` tolerances of each other over the part of the face's box the faces given
    /// that index fill (`ssi::same_over`, `common`) — where alone a point of the face can lie on one
    /// of theirs — the reach at which an edge lying along another is that edge. So two faces drawn
    /// on one plane through rounded points, leaning a hair apart, are on one surface wherever any
    /// phase of the arrangement asks, and an edge of either merged into the other's bounds faces on
    /// one surface. The index's region grows by the face's.
    pub(crate) fn index_over(&mut self,s: &Surface,tol: Tol,region: super::geom::Box3) -> usize {
        let mine = self.of_kind.entry(s.kind()).or_default();
        let found = mine.iter().copied().find(|&i| self.surfaces[i] == *s)
            .or_else(|| mine.iter().copied().find(|&i| match common(self.regions[i],region,tol.sharing()) {
                r if (0..3).all(|k| r.0[k] <= r.1[k]) => super::ssi::same_over(&self.surfaces[i],s,tol.on_curve(),r),
                _ => super::ssi::same_within(&self.surfaces[i],s,tol),
            }));
        if let Some(i) = found { super::geom::widen(&mut self.regions[i],region); return i }
        self.push(s,region)
    }
    /// A new index, for `s` over `region`, among its kind's.
    fn push(&mut self,s: &Surface,region: super::geom::Box3) -> usize {
        self.surfaces.push(s.clone());
        self.regions.push(region);
        self.of_kind.entry(s.kind()).or_default().push(self.surfaces.len()-1);
        self.surfaces.len()-1
    }
    /// **The index of a class of faces one surface**, drawn by the caller face by face (#994,
    /// `boolean`'s `Arrangement::classed`): `rep`, the surface standing for the class, over
    /// `region`, the box its faces fill — the index of a surface given before (`give`) that one of
    /// `members` (the class's surfaces, `rep` among them) is the same surface as to `tol`
    /// (`ssi::same`, as `index` reads a face's surface against one given: a pose of a ring
    /// turned about its own axis, its seam stood elsewhere, is the torus its meetings were given
    /// on, #880), else a new one — never an index another surface is read the same as over a
    /// region alone, which would join what the caller parted, nor one another class has taken
    /// unless a member is exactly its surface.
    pub(crate) fn class(&mut self,rep: &Surface,members: &[&Surface],region: super::geom::Box3,tol: Tol) -> usize {
        let mine = self.of_kind.entry(rep.kind()).or_default();
        let (surfaces,classed,given) = (&self.surfaces,&self.classed,&self.was_given);
        let is_given = |i: usize| given.iter().any(|&(a,b)| a == i || b == i);
        let i = match mine.iter().copied().find(|&i| members.iter().any(|m| surfaces[i] == **m
            || (is_given(i) && !classed.contains(&i) && super::ssi::same_within(&surfaces[i],m,tol)))) {
            Some(i) => { super::geom::widen(&mut self.regions[i],region); i }
            None => self.push(rep,region),
        };
        self.classed.insert(i);
        i
    }
    /// **Whether surfaces `i` and `j` are one** (#961): one index, or one over the part of space
    /// the faces given each fill (`ssi::same_over`, within `ON_CURVE` tolerances) — two of two
    /// kinds, which `index_over` keeps apart, a sheet lying in a plane. Their meeting is then
    /// `Ssi::Same`, and a piece on a face of the one is on the other's (`boolean`'s `Surfaces::one`).
    /// Two indices each given a class of faces of one kind (`class`) are one only where they are
    /// one index: the classes were drawn apart face by face, and a reading over the regions they
    /// fill would join what no two of their faces are.
    pub(crate) fn one(&self,i: usize,j: usize,tol: Tol) -> bool {
        if i == j { return true }
        let classed = self.classed.contains(&i) && self.classed.contains(&j);
        if classed && self.surfaces[i].kind() == self.surfaces[j].kind() { return false }
        let shared = common(self.regions[i],self.regions[j],tol.sharing());
        (0..3).all(|k| shared.0[k] <= shared.1[k])
            && super::ssi::same_over(&self.surfaces[i],&self.surfaces[j],tol.on_curve(),shared)
    }
    /// The meeting of surfaces `i` and `j` (indices), found once: the first surface of each index
    /// met with the other's, in the order asked (a closed form's curves run as the order says).
    pub(crate) fn meeting(&mut self,i: usize,j: usize,tol: Tol) -> Ssi {
        if let Some(m) = self.meetings.get(&(i,j)) { return m.clone() }
        // a given meeting laid as a closed form is, in either order, and counted where it is first
        // asked for, as the profile counts those it finds
        if let Some(curves) = self.given.remove(&(i.min(j),i.max(j))) {
            crate::util::meter::given(self.surfaces[i].kind(),self.surfaces[j].kind());
            let m = Ssi::Curves(curves);
            for key in [(i,j),(j,i)] { self.meetings.insert(key,m.clone()); }
            return m
        }
        let start = crate::util::clock::Instant::now();
        let (m,rest) = if i != j && self.one(i,j,tol) { (Ssi::Same,None) }
            else { super::ssi::resting_within(&self.surfaces[i],&self.surfaces[j],tol) };
        // **two of one kind a hair off one another are met over the part of space their faces share**
        // (#1973, `near_axis`), read on the lower index whichever is asked first
        let (k,l) = (i.min(j),i.max(j));
        if matches!(m,Ssi::Traced) && !self.branches.contains_key(&(k,l)) {
            let shared = common(self.regions[k],self.regions[l],tol.sharing());
            if let Some(found) = super::near_axis::meeting(&self.surfaces[k],&self.surfaces[l],shared,tol) {
                self.branches.insert((k,l),found);
            }
        }
        if let Some(p) = rest { self.rests.insert((i.min(j),i.max(j)),p); }
        // the profile's count of meetings found in closed form and left to a trace (#777 V4)
        crate::util::meter::meeting(self.surfaces[i].kind(),self.surfaces[j].kind(),!matches!(m,Ssi::Traced),start.elapsed());
        self.meetings.insert((i,j),m.clone());
        m
    }
    /// The curves of surfaces `i` and `j`'s traced meeting found so far, in either order.
    pub(crate) fn traced(&self,i: usize,j: usize) -> &[Curve] { self.traced.get(&(i.min(j),i.max(j))).map_or(&[],|v| &v[..]) }
    /// More curves of `i` and `j`'s traced meeting.
    pub(crate) fn add_traced(&mut self,i: usize,j: usize,curves: impl IntoIterator<Item=Curve>) {
        self.traced.entry((i.min(j),i.max(j))).or_default().extend(curves)
    }
    /// **A meeting given before any is sought** (#810, #780 R5: a touch known by construction):
    /// `curves` lying on both `a` and `b` — whole curves, as a closed form's are — that are the two
    /// surfaces' meeting, laid with no search for it, as a closed form is, in either order; and
    /// `touches`, the points where the two touch besides (#942 F3, `given_touches`). Two touches
    /// given for one pair are its meeting together.
    pub(crate) fn give(&mut self,a: &Surface,b: &Surface,curves: &[Curve],touches: &[V],tol: Tol) {
        let (i,j) = (self.index(a,tol),self.index(b,tol));
        self.was_given.insert((i.min(j),i.max(j)));
        self.given.entry((i.min(j),i.max(j))).or_default().extend(curves.iter().cloned());
        self.touches.entry((i.min(j),i.max(j))).or_default().extend(touches.iter().copied())
    }
    /// **The branches of surfaces `i` and `j`'s meeting**, in either order, where the two are a hair off
    /// one another (#1973, `near_axis`): all there are where their faces are, so nothing is searched
    /// for. The meeting is a trace still (`Ssi::Traced`): each branch is on both surfaces to the
    /// tolerance, and the two cross so shallowly that an edge's crossing stands far along it from there.
    pub(crate) fn branches(&self,i: usize,j: usize) -> Option<&super::near_axis::Branches> { self.branches.get(&(i.min(j),i.max(j))) }
    /// Surface `i`: the first of its index.
    pub(crate) fn surface(&self,i: usize) -> &Surface { &self.surfaces[i] }
    /// **Surfaces `i` and `j`'s meeting settled on `edge`**, an operand's own edge they touch along,
    /// and `curves` (#976, `boolean`'s `Arrangement::seamed`): given from here on, in either order,
    /// whatever was found of it.
    pub(crate) fn settle(&mut self,i: usize,j: usize,edge: Curve,mut curves: Vec<Curve>) {
        self.settled.entry((i.min(j),i.max(j))).or_default().push(edge.clone());
        curves.push(edge);
        self.was_given.insert((i.min(j),i.max(j)));
        for key in [(i,j),(j,i)] { self.meetings.insert(key,Ssi::Curves(curves.clone())); }
    }
    /// The edges surfaces `i` and `j`'s meeting is settled on (`settle`), in either order.
    pub(crate) fn settled(&self,i: usize,j: usize) -> &[Curve] { self.settled.get(&(i.min(j),i.max(j))).map_or(&[],|v| &v[..]) }
    /// The points surfaces `i` and `j` are given to touch at beside their curves (#942 F3), in
    /// either order: none where none were given.
    pub(crate) fn given_touches(&self,i: usize,j: usize) -> Vec<V> { self.touches.get(&(i.min(j),i.max(j))).cloned().unwrap_or_default() }
    /// Whether surfaces `i` and `j`'s meeting was given (`give`): its curves lie on both, known as
    /// a closed form's are and not as a trace's.
    pub(crate) fn given(&self,i: usize,j: usize) -> bool { self.was_given.contains(&(i.min(j),i.max(j))) }
    /// Whether surfaces `i` and `j`'s meeting was found in closed form (`meeting`), in either order:
    /// its curves lie on both to rounding, as a given meeting's do — not a trace's, known only to the
    /// tolerance over the sine of the surfaces' angle.
    pub(crate) fn closed_form(&self,i: usize,j: usize) -> bool {
        [(i,j),(j,i)].iter().any(|k| matches!(self.meetings.get(k),Some(Ssi::Curves(c)) if !c.is_empty()))
    }
    /// The curves of surfaces `i` and `j`'s meeting known to rounding: given (`given_curves`), or
    /// found in closed form (`closed_form`); none else.
    pub(crate) fn exact_curves(&self,i: usize,j: usize) -> Vec<Curve> {
        if self.given(i,j) { return self.given_curves(i,j) }
        [(i,j),(j,i)].iter().find_map(|k| match self.meetings.get(k) { Some(Ssi::Curves(c)) => Some(c.clone()),_ => None }).unwrap_or_default()
    }
    /// **What surfaces `i` and `j` are known to meet on** (#990): one surface (`Met::Same`), or the
    /// curves of their meeting given (`give`, with the points they are given to touch at) or found
    /// in closed form (`meeting`, asked in that order), or no curve but the point the two rest on
    /// one another at alone (`ssi::meeting_resting`: their least distance in closed form within
    /// the tolerance, and the touch there alone over its radius, #994). Any other closed form
    /// meeting in no curve is no knowledge of it: it may leave out a point the two touch at.
    /// `None` where it is traced, or that.
    pub(crate) fn known(&mut self,i: usize,j: usize,tol: Tol) -> Option<Met> {
        if self.given(i,j) { return Some(Met::On(self.given_curves(i,j),self.given_touches(i,j),true)) }
        match self.meeting(i,j,tol) {
            Ssi::Same => Some(Met::Same),
            Ssi::Curves(cs) if !cs.is_empty() => Some(Met::On(cs,Vec::new(),false)),
            Ssi::Curves(_) => self.rests.get(&(i.min(j),i.max(j))).map(|&p| Met::On(Vec::new(),vec![p],false)),
            _ => None,
        }
    }
    /// **The surfaces a curve lies on by construction beside surface `i`**: each `j` whose meeting
    /// with `i` was given (`give`) with `c` itself among its curves — the same curve, not one read
    /// within a tolerance of it (a wall's rim carried onto the face of the tool posed at an end,
    /// given as their meeting and the wall's own edge).
    pub(crate) fn given_holding(&self,i: usize,c: &Curve) -> Vec<usize> {
        self.was_given.iter().filter(|&&(a,b)| a != b && (a == i || b == i))
            .map(|&(a,b)| if a == i { b } else { a })
            .filter(|&j| self.given_curves(i,j).iter().any(|g| g == c)).collect()
    }
    /// The curves given for surfaces `i` and `j`'s meeting (`give`), asked for or not.
    pub(crate) fn given_curves(&self,i: usize,j: usize) -> Vec<Curve> {
        let key = (i.min(j),i.max(j));
        if let Some(c) = self.given.get(&key) { return c.clone() }
        match self.meetings.get(&(i,j)) { Some(Ssi::Curves(c)) if self.given(i,j) => c.clone(),_ => Vec::new() }
    }
}

/// `v` made unit, or left as it is where it has no length.
fn unit_or(v: V) -> V { crate::util::space::normalised(v).unwrap_or(v) }


/// **Where two curves cross, whatever they are** (#735 A2: where branches of meetings cross, a
/// singular point of an arrangement), over their stretches `ta` and `tb`: each curve sampled
/// finely enough that its chords stray from it by far less than they are long, and polished — each
/// curve's point nearest the other's, in turn, until they stop moving — from each curve's own ends
/// first (an end on the other curve is a meeting exactly), then from every two chords whose boxes
/// come within reach of one another, standing no farther apart than any pair beside them and
/// within reach and their sags of one another; kept where the two come within `reach` of one
/// another inside both stretches, each crossing once, the nearest of the polishes landing on it. Each crossing's parameter on `a`, on `b`, and
/// its point. What `query::crossings_in` leaves (`None`: a spline's or a trace's crossing with
/// another), found by search, never assumed absent.
pub(crate) fn crossings(a: &Curve,ta: [f64;2],b: &Curve,tb: [f64;2],reach: f64) -> Vec<(f64,f64,V)> {
    crossings_near(a,&Chorded::new(a,ta),b,&Chorded::new(b,tb),reach).0
}

/// The chords a curve is sampled in where it is read against another (`Chorded`).
const CHORDS: usize = 512;

/// **A curve sampled over a stretch of it**, to be read against others (`crossings_near`, `near`):
/// its points at `CHORDS` even steps, the longest of its chords, and — each read the first time it
/// is asked for — a hierarchy of its chords' boxes and each chord's sag. All of it is the curve's
/// and the stretch's alone, so one sampling serves every curve it is read against.
pub(crate) struct Chorded {
    t: [f64;2],
    at: Vec<(f64,V)>,
    longest: f64,
    boxes: crate::util::kept::Kept<crate::util::bvh::Bvh<3>>,
    sags: Vec<crate::util::kept::Kept<f64>>,
}

/// The box of the chord between two samples, grown by `grow`.
fn chord_box(w: &[(f64,V)],grow: f64) -> crate::util::bvh::Bounds<3> {
    let (lo,hi) = super::geom::hull([w[0].1,w[1].1]);
    crate::util::bvh::Bounds {lo:lo.map(|x| x-grow),hi:hi.map(|x| x+grow)}
}

impl Chorded {
    /// `c` sampled over `t`.
    pub(crate) fn new(c: &Curve,t: [f64;2]) -> Chorded {
        let at: Vec<(f64,V)> = (0..=CHORDS).map(|k| { let s = t[0]+(t[1]-t[0])*k as f64/CHORDS as f64; (s,c.point(s)) }).collect();
        let longest = at.windows(2).map(|w| distance(w[0].1,w[1].1)).fold(0.,f64::max);
        Chorded {t,at,longest,boxes:Default::default(),sags:(0..CHORDS).map(|_| Default::default()).collect()}
    }
    /// Its chords' boxes, filed.
    fn boxes(&self) -> &crate::util::bvh::Bvh<3> {
        self.boxes.get(|| crate::util::bvh::Bvh::new(self.at.windows(2).map(|w| chord_box(w,0.))))
    }
    /// How far the curve's point at the middle of chord `i` stands off the chord.
    fn sag(&self,c: &Curve,i: usize) -> f64 {
        let (a,b) = (self.at[i],self.at[i+1]);
        *self.sags[i].get(|| distance(c.point(0.5*(a.0+b.0)),crate::util::space::lerp(a.1,b.1,0.5)))
    }
}

/// **The samplings of the curves given with a face** (`boolean::on_known`): each curve sampled over
/// a stretch once, by whichever reading asks first, and handed to every other — the edges of one
/// strip are read against the same given meetings, hundreds of them against one (#1041).
#[derive(Default)]
pub(crate) struct Samplings(std::sync::Mutex<Vec<Sampling>>);

/// One of them: the curve, its stretch, and its samples once read.
type Sampling = (Curve,[f64;2],std::sync::Arc<std::sync::OnceLock<Chorded>>);

impl Samplings {
    /// `c`'s sampling over `t`. (Chorded outside the lock, so that a reading of one curve does not
    /// wait for another's.)
    pub(crate) fn of(&self,c: &Curve,t: [f64;2]) -> std::sync::Arc<std::sync::OnceLock<Chorded>> {
        let slot = {
            let mut all = self.0.lock().unwrap_or_else(|e| e.into_inner());
            match all.iter().find(|s| s.1 == t && s.0 == *c) {
                Some(s) => s.2.clone(),
                None => { let s: std::sync::Arc<_> = Default::default(); all.push((c.clone(),t,std::sync::Arc::clone(&s))); s }
            }
        };
        slot.get_or_init(|| Chorded::new(c,t));
        slot
    }
}

/// **Where two curves cross, and where the first comes near the second** (`crossings`, and `near`'s
/// stretches of `a` read off the same samples): each crossing, and the stretches of `a` near `b`,
/// each curve over the stretch it was sampled over.
pub(crate) fn crossings_near(a: &Curve,sampled_a: &Chorded,b: &Curve,sampled_b: &Chorded,reach: f64) -> (Vec<(f64,f64,V)>,Vec<[f64;2]>) {
    use super::geom::around;
    const N: usize = CHORDS;
    let (ta,tb) = (sampled_a.t,sampled_b.t);
    let (sa,sb) = (&sampled_a.at,&sampled_b.at);
    let pad = reach+sampled_a.longest.max(sampled_b.longest);
    // `b`'s chords' boxes, each of `a`'s grown by `pad` asked of them
    let boxes = sampled_b.boxes();
    // each chord's sag, how far the curve's point at its middle stands off it: a curve keeps
    // within about that of its chord, so two chords farther apart than the reach and twice their
    // sags hold no crossing, and are not polished (read only of the chords that come near the other
    // curve's, once each)
    let between = |i: usize,j: usize| crate::util::space::segments_distance(sa[i].1,sa[i+1].1,sb[j].1,sb[j+1].1);
    let wrap = |c: &Curve,t: f64,span: [f64;2]| match c.period() { Some(p) => around(t,span[0],p),None => t };
    // the gap between chord `i` of `a` and chord `j` of `b`, and whether no chord pair beside it
    // stands closer: two curves running within reach of one another for a while have every pair of
    // their chords there near, and each polished from its own pair walks to the same place (#780
    // C1: a short arc beside a traced meeting, 26,000 pairs, no crossing among them, the build past
    // its budget). A crossing lies on a pair whose gap is the chords' sag at most, and the pairs
    // falling from there end on one standing no farther apart than its neighbours, whose polish
    // reaches it; a pair beside one closer is left to that one. (A pair at the samples' end has no
    // neighbour beyond it, so it is polished if nothing closer stands beside it within them.)
    let least = |i: usize,j: usize| {
        let here = between(i,j);
        let beside = |x: usize| x.saturating_sub(1)..(x+2).min(N);
        beside(i).all(|k| beside(j).all(|l| (k,l) == (i,j) || between(k,l) >= here))
    };
    let mut out: Vec<(f64,f64,V,f64)> = Vec::new();
    // the polish from a start, kept where it comes within reach inside both stretches, each
    // crossing once: of two polishes landing on one, the nearer
    let mut polish = |mut s: f64,mut t: f64,first: bool| {
        // (from an end of `b`, its foot on `a` first; each curve's point carried to the next step)
        let mut pa = a.point(s);
        if first { t = wrap(b,b.inverse(pa),tb) }
        let mut pb = b.point(t);
        let mut last = f64::INFINITY;
        for k in 0..60 {
            if k > 0 { t = wrap(b,b.inverse(pa),tb); pb = b.point(t) }
            s = wrap(a,a.inverse(pb),ta);
            pa = a.point(s);
            let d = distance(pa,pb);
            if !(d < last*(1.-part::PART)) { last = d; break }
            last = d;
        }
        // then Gauss–Newton on `a(s) − b(t)` over both parameters at once, each step kept where it
        // comes nearer: where two curves cross at a shallow angle `θ` alternating feet close in by
        // `cos² θ` a step, and stopped short of the crossing — a trace setting out from a touch
        // beside a pipe's rail, 2e-3 along it, and cut there (#1034)
        // (each trial's points and rates read once, carried to the next step)
        let (mut ja,mut jb) = (a.d1(s),b.d1(t));
        for _ in 0..30 {
            if last <= part::SETTLED*(1.+norm(pa)) { break }
            let ((qa,da),(qb,db)) = (ja,jb);
            if !(norm(cross(da,db)).dpowi(2) > part::PARALLEL_SQUARED*dot(da,da)*dot(db,db)) { break }
            let [ds,dt] = super::geom::solved(da,scale(db,-1.),sub(qb,qa));
            let (s2,t2) = (wrap(a,s+ds,ta),wrap(b,t+dt,tb));
            if !(s2.is_finite() && t2.is_finite()) { break }
            let (ka,kb) = (a.d1(s2),b.d1(t2));
            let d = distance(ka.0,kb.0);
            if !(d < last) { break }
            (s,t,pa,last,ja,jb) = (s2,t2,ka.0,d,ka,kb);
        }
        if !(last <= reach) || s < ta[0]-part::PARAM_NOUGHT || s > ta[1]+part::PARAM_NOUGHT || t < tb[0]-part::PARAM_NOUGHT || t > tb[1]+part::PARAM_NOUGHT { return }
        // two crossing at a shallow angle meet over a stretch `reach / sin θ` long: one crossing
        let (da,db) = (a.tangent(s),b.tangent(t));
        let sine = (norm(cross(da,db))/(norm(da)*norm(db)).max(part::NOUGHT)).max(SINE_FLOOR);
        match out.iter_mut().find(|x| distance(x.2,pa) <= 2.*reach/sine) {
            Some(x) => if last < x.3 { *x = (s,t,pa,last) },
            None => out.push((s,t,pa,last)),
        }
    };
    // first from each curve's own ends: where an end lies on the other curve, that is the meeting
    // exactly, which a polish from chords near it crawls toward and stops short of where the two
    // run tangent there (a cone's contact ruling's foot under a screw, where its rim's sheet
    // touches it and its helix and the sheet's cut by the cone both end, once placed 4e-4 off,
    // #780)
    for end in ta { polish(end,tb[0],true) }
    for end in tb { polish(ta[0],end,false) }
    let mut marked = vec![false;N];
    for (i,wa) in sa.windows(2).enumerate() {
        let mut near = Vec::new();
        boxes.query_box(chord_box(wa,pad),|j| near.push(j));
        marked[i] = !near.is_empty();
        // a build past its budget goes no further (#777 V3): the inverses below charge it, and
        // walked on, every pair of near chords would still be polished at full cost (#780)
        if crate::util::meter::stopped() { continue }
        near.sort_unstable();
        for j in near {
            if !least(i,j) || between(i,j) > reach+2.*(sampled_a.sag(a,i)+sampled_b.sag(b,j)) { continue }
            // the polish, from the chords' middles: each curve's foot of the other's point
            polish((wa[0].0+wa[1].0)/2.,(sb[j].0+sb[j+1].0)/2.,true);
        }
    }
    (out.into_iter().map(|(s,t,p,_)| (s,t,p)).collect(),stretches(&marked,ta))
}

/// The stretches over `t` of the chords `marked` of `N` (`crossings_near`, `near`): each run of
/// them grown by a chord either side, runs that meet then one.
fn stretches(marked: &[bool],t: [f64;2]) -> Vec<[f64;2]> {
    let n = marked.len();
    let at = |k: usize| t[0]+(t[1]-t[0])*k as f64/n as f64;
    let mut out: Vec<[f64;2]> = Vec::new();
    let mut i = 0;
    while i < n {
        if !marked[i] { i += 1; continue }
        let from = i;
        while i < n && marked[i] { i += 1 }
        let window = [at(from.saturating_sub(1)),at((i+1).min(n))];
        match out.last_mut() {
            Some(last) if window[0] <= last[1] => last[1] = window[1],
            _ => out.push(window),
        }
    }
    out
}

/// **Where a curve comes near another** (`boolean::on_known`): the stretches of `a` whose chords
/// come within `reach` and the longest chord of either curve of a chord of `b`, each run of them
/// grown by a chord either side and read as one stretch. Chorded as `crossings` samples, so every
/// crossing of the two lies inside one of them.
pub(crate) fn near(a: &Chorded,b: &Chorded,reach: f64) -> Vec<[f64;2]> {
    let pad = reach+a.longest.max(b.longest);
    let boxes = b.boxes();
    let marked: Vec<bool> = a.at.windows(2).map(|w| {
        let mut hit = false;
        boxes.query_box(chord_box(w,pad),|_| hit = true);
        hit
    }).collect();
    stretches(&marked,a.t)
}

/// **The widest reach a meeting along any of `curves` has** (each a curve, its stretch, and the
/// other surface whose meeting with the one they lie on it is): `reach` read at seventeen points
/// along each, the largest — how far apart two of them may stand where they cross and still be
/// crossing, the farthest any is known.
pub(crate) fn reach_along(curves: &[(&Curve,[f64;2],&Surface)],reach: &dyn Fn(&Surface,V) -> f64) -> f64 {
    curves.iter().flat_map(|&(c,t,o)| (0..=16).map(move |k| reach(o,c.point(t[0]+(t[1]-t[0])*k as f64/16.))))
        .fold(0.,f64::max)
}
