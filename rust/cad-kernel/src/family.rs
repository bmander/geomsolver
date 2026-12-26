//! **A face family's walls, exact** (#243 L2): the surface `S(u, s)` an edge of a running section
//! sweeps — the station solved at `s` (`solid::family`), then its edge read at the fraction `u` of
//! its own run — and the solid those walls bound with the two end sections (`family`).
//!
//! The station is solved at the **nodes** of each piece of the interval (`Stations`: six
//! Gauss–Lobatto points a piece, each piece checked against a solve between them before it is
//! kept), and between them each of the edge's numbers is the degree-five polynomial through its
//! six solved values. So `S` is the edge's own form in `u` — a line, an arc by angle, a B-spline by
//! its parameter, never differenced — and a polynomial in `s` whose derivatives are its own. Each
//! number at `s` is a dot product with six weights read once for that `s` (`Stations::weights`),
//! so the station is never solved again where the surface is read.
//!
//! An edge is written as **numbers** a placement moves: its points, then its directions, then its
//! plain numbers (`Run::shape`) — a line its two ends; an arc its centre, the radius vectors to its
//! start and a quarter turn on, and its sweep (`C + cos(uΔ) R₀ + sin(uΔ) R₉₀`, which stays
//! continuous where an angle would wrap); a B-spline its poles, then the span of its parameter.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::enclose::{Enclosed,Patch};
use crate::nearest::{cut,nearest,Shape,Tiles};
use super::geom::{diagonal,hull,include,widen,BSpline,Box3,Curve,CurveDefinition,Defined,DefinedSurface,Frame,Rigid,
    Surface,SurfaceDefinition,Uv,V,EMPTY,NEAR};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use crate::util::interval::Iv;
use std::sync::Arc;

/// How many Gauss–Newton steps a wall's foot is walked to in before the wall's curvature is read
/// into them, and how many more it may take then (`Sheet::newton`): Newton's own, which settle in a
/// few.
const STEPS: usize = 60;
const CURVED_STEPS: usize = 40;

/// The sine between a wall's two rates under which it is all but folded (`Sheet::off_fold`), where its
/// two sheets stand apart by the sine's cube and a foot may settle on the wrong one; and how many
/// times a walk is taken up again off a fold.
const FOLDED: f64 = 1e-2;
const OFF_FOLD: usize = 8;

/// Where a walk to a foot ended (`Sheet::walked`): its place, the wall's rates there, and how the
/// wall stands off the point.
struct Walked { uv: Uv,su: V,ss: V,e: V }

/// How near a wall a point still walked to after `STEPS` stands to be on it, as a part of how far
/// out its coordinates reach: their rounding, and the wall's reading's.
const ON_WALL: f64 = 8.*f64::EPSILON;

/// How near its point a warm foot held at the domain's bound stands to be believed there, as a part
/// of the wall's size (`Sheet::inverse`): on the point itself, to the rounding of its reading.
const ON_FOOT: f64 = 1e-10;

/// How many of the grid's points a foot held at the domain's bound off its point is sought again
/// from, the nearest first (`Sheet::inverse`): a layered wall's search, for any wall whose nearest
/// start settles on a bound.
const HELD_STARTS: usize = 4;
/// How far past its patch's edge a wall is read by its exact net run on (`Sheet::side`), as a part
/// of its size: nearer, a point of the edge, read a rounding past it.
const PAST: f64 = 1e-6;

/// The six Gauss–Lobatto points of degree five on `[−1, 1]`: where a piece's stations are solved.
pub const NODES: [f64;6] = [-1.,-0.7650553239294647,-0.2852315164806451,0.2852315164806451,0.7650553239294647,1.];

/// How near a face family's wall polynomials in `s` must pass the section they are fitted to,
/// read between their nodes, as a part of the section's size: the exact surface's error, well under
/// the kernel's tolerance.
pub const EXACT: f64 = 1e-10;

/// The longest piece of a face family's interval its walls' polynomials span, as a fraction of it.
pub const LONGEST_PIECE: f64 = 0.25;

/// The Lagrange weights of the stations at `at` read at `s`: the polynomial through them.
pub fn weights(at: &[f64], s: f64) -> Vec<f64> {
    (0..at.len()).map(|i| {
        (0..at.len()).filter(|&j| j != i).map(|j| (s - at[j]) / (at[i] - at[j])).product()
    }).collect()
}

/// What an edge of the section is, so how its numbers make it.
#[derive(Clone,Debug,PartialEq)]
pub enum Run {
    /// `A + u (B − A)`: its two ends.
    Line,
    /// `C + cos(uΔ) R₀ + sin(uΔ) R₉₀`: its centre, its radius vectors to its start and a quarter
    /// turn on, and its sweep `Δ` (radians, signed the way it is walked).
    Round,
    /// A B-spline of fixed degree, knots and weights: its poles, then the span `[t₀, t₁]` of its
    /// parameter it runs over (either way round).
    Spline { degree: usize,knots: Vec<f64>,weights: Option<Vec<f64>> },
    /// **A curve of the tool, posed** (`exact-sheets-plan.md`, S1): the pose's origin and its first
    /// two axes, then the span `[t₀, t₁]` of the curve's own parameter it runs over — an edge's
    /// fan under any motion, read in the curve's own parameter, exactly.
    Carried(Curve),
    /// **The contact across a strip of the tool's surface, posed** (`Across`): the pose's origin and
    /// its first two axes, the body twist `ω` and `v₀`, the section's ends `t₀` and `t₁` across the
    /// strip, then the seeds of the root along it at `seed_points` — an envelope wall under any
    /// motion, its every point the root of `n · v` polished on its own line across the strip.
    Contact(Arc<Across>),
}

impl Run {
    /// How many of an edge's `len` numbers are points, directions and plain numbers, in that order.
    pub fn shape(&self,len: usize) -> (usize,usize,usize) {
        match self {
            Run::Line => (2,0,0),Run::Round => (1,2,1),Run::Spline {..} => ((len-2)/3,0,2),
            Run::Carried(_) => (1,2,2),Run::Contact(_) => (1,2,len-9),
        }
    }
    /// The kind, as a recipe spells it.
    pub(crate) fn kind(&self) -> &'static str {
        match self { Run::Line => "line",Run::Round => "round",Run::Spline {..} => "spline",Run::Carried(_) => "carried",Run::Contact(_) => "contact" }
    }
    /// A B-spline edge's curve with poles read off `n` (its own, or their rates: the curve is
    /// linear in its poles where its weights stand still).
    fn spline(&self,n: &[f64]) -> BSpline {
        let Run::Spline {degree,knots,weights} = self else { unreachable!("a spline's") };
        let poles = (0..(n.len()-2)/3).map(|i| v3(n,3*i)).collect();
        BSpline::of(*degree,knots.clone(),poles,weights.clone(),false)
    }
    /// The edge with numbers `n` at the fraction `u` of its run: the point, `∂/∂u` and `∂²/∂u²`.
    pub fn at(&self,n: &[f64],u: f64) -> (V,V,V) {
        match self {
            Run::Line => { let (a,b) = (v3(n,0),v3(n,3)); let d = sub(b,a); (add(a,scale(d,u)),d,[0.;3]) }
            Run::Round => {
                let (c,r0,r9,sweep) = (v3(n,0),v3(n,3),v3(n,6),n[9]);
                let (sn,cs) = (u*sweep).dsin_cos();
                let radial = add(scale(r0,cs),scale(r9,sn));
                let along = add(scale(r0,-sn),scale(r9,cs));
                (add(c,radial),scale(along,sweep),scale(radial,-sweep*sweep))
            }
            Run::Spline {..} => {
                let (t0,t1) = (n[n.len()-2],n[n.len()-1]);
                let (x,d,dd) = self.spline(n).d2(t0+u*(t1-t0));
                (x,scale(d,t1-t0),scale(dd,(t1-t0)*(t1-t0)))
            }
            Run::Carried(c) => {
                let (t0,t1) = (n[9],n[10]);
                let (x,d,dd) = c.d2(t0+u*(t1-t0));
                (posed(n,x),turned(n,scale(d,t1-t0)),turned(n,scale(dd,(t1-t0)*(t1-t0))))
            }
            Run::Contact(a) => a.at(n,u),
        }
    }
    /// **How far its number `i` may stand off its quintic between stations** (`solved`): `exact`,
    /// but a contact's seeds, which lead Newton's method to the root it polishes and bound where the
    /// root lies (`enclose::run_enclosed`), `SEED_HOLD` of its strip's way along.
    pub fn hold(&self,i: usize,exact: f64) -> f64 {
        match self {
            Run::Contact(a) if i >= CONTACT_SEEDS => SEED_HOLD*a.width(),
            // (a bound, read padded: it need not hold to a quintic)
            Run::Contact(a) if i == CONTACT_MISS => a.width(),
            _ => exact,
        }
    }
    /// The edge with numbers `n` at the fraction `u` of its run: the point and `∂/∂u` (`at`'s
    /// first two, without the second rate a contact reads by differences).
    pub fn at1(&self,n: &[f64],u: f64) -> (V,V) {
        match self {
            Run::Contact(a) => a.first(n,u),
            Run::Carried(c) => {
                let (t0,t1) = (n[9],n[10]);
                let (x,d) = c.d1(t0+u*(t1-t0));
                (posed(n,x),turned(n,scale(d,t1-t0)))
            }
            _ => { let (x,d,_) = self.at(n,u); (x,d) }
        }
    }
}

/// `x` of the tool posed by the numbers `n` (their first nine: the origin and the first two axes,
/// the third their cross).
pub(crate) fn posed(n: &[f64],x: V) -> V { add(v3(n,0),turned(n,x)) }

/// The direction `d` of the tool turned by the numbers `n`'s axes.
pub(crate) fn turned(n: &[f64],d: V) -> V {
    let (ax,ay) = (v3(n,3),v3(n,6));
    add(add(scale(ax,d[0]),scale(ay,d[1])),scale(cross(ax,ay),d[2]))
}

/// How fast `x` of the tool, posed by `n`, runs where the numbers run at `dn` (`x` still in the
/// tool).
fn posed_rate(n: &[f64],dn: &[f64],x: V) -> V {
    let (ax,ay,dx,dy) = (v3(n,3),v3(n,6),v3(dn,3),v3(dn,6));
    let dz = add(cross(dx,ay),cross(ax,dy));
    add(v3(dn,0),add(add(scale(dx,x[0]),scale(dy,x[1])),scale(dz,x[2])))
}

/// Where a contact run's body twist stands among its numbers: `ω`, then `v₀`.
pub const CONTACT_TWIST: usize = 9;
/// Where a contact run's section's ends stand among its numbers: `t₀`, then `t₁`.
pub const CONTACT_ENDS: usize = 15;
/// Where a contact run's miss stands among its numbers: how far its root stands off its series
/// across, at the most (`contact_numbers`).
pub const CONTACT_MISS: usize = 17;
/// Where a contact run's series across starts among its numbers: the Chebyshev coefficients of its
/// seeds' polynomial (`contact_numbers`).
pub const CONTACT_SEEDS: usize = 18;
/// How far a posed piece's box may stand out past points read on it, of their box's size, before the
/// piece is halved (`halved`), and the most times it is.
const BOXED: f64 = 0.1;
const BOX_HALVINGS: usize = 5;
/// **A box about what `boxed` encloses over a cell of two parameters**, never smaller: the cell halved
/// in each parameter it has any width in wherever its enclosure stands out past the box of `points`
/// read in it by more than `BOXED` of that box's size, `BOX_HALVINGS` times at most.
fn halved(points: impl Iterator<Item = V>,(t,u): ([f64;2],[f64;2]),boxed: impl Fn([f64;2],[f64;2]) -> Box3) -> Box3 {
    let mut read = EMPTY;
    for x in points { if x.iter().all(|x| x.is_finite()) { include(&mut read,x) } }
    let grown = BOXED*diagonal(read);
    let (lo,hi) = (read.0.map(|x| x-grown),read.1.map(|x| x+grown));
    let halves = |[a,b]: [f64;2]| if a == b { vec![[a,b]] } else { let m = 0.5*(a+b); vec![[a,m],[m,b]] };
    let mut out = EMPTY;
    let mut cells = vec![(t,u,0usize)];
    while let Some((t,u,n)) = cells.pop() {
        let b = boxed(t,u);
        if n >= BOX_HALVINGS || (0..3).all(|k| b.0[k] >= lo[k] && b.1[k] <= hi[k]) { widen(&mut out,b); continue }
        for t in halves(t) { for u in halves(u) { cells.push((t,u,n+1)) } }
    }
    out
}

/// **A contact run's numbers** (`Run::Contact`): the pose (`pose_numbers`), the body twist `(ω,
/// v₀)`, the section's ends `[t₀, t₁]` across the strip, the series' miss, and the series across —
/// the Chebyshev coefficients, in `x = 2u − 1`, of the polynomial through the seeds, the roots on
/// the lines across at `seed_points`, which the caller finds. The numbers hold the coefficients,
/// not the seeds: each is a smooth function of the roll enclosed on its own, where the seeds'
/// polynomial read from seeds enclosed each on its own loses what they share, its rate the more the
/// more seeds there are. The miss is measured here: the root polished from the series at the middle
/// of each two seeds, against it — how far the root may stand off the series, which a reading of
/// the run's enclosure widens by (twice over), and a caller may read to choose its count of seeds.
pub fn contact_numbers(across: &Across,pose: [f64;9],omega: V,v0: V,[t0,t1]: [f64;2],seeds: &[f64]) -> Vec<f64> {
    let series = chebyshev(seeds);
    let at = seed_points(seeds.len());
    let mut miss = 0f64;
    for w in at.windows(2) {
        let u = 0.5*(w[0]+w[1]);
        let p = summed(&series,u);
        miss = miss.max((across.root(t0+u*(t1-t0),omega,v0,p)-p).abs());
    }
    let mut out = pose.to_vec();
    out.extend(omega);
    out.extend(v0);
    out.extend([t0,t1,miss]);
    out.extend(series);
    out
}

/// **The fractions across a section its `n` seeds stand at**: the Chebyshev–Lobatto points of
/// `[0, 1]`, both ends among them, through which the seeds' polynomial is read without Runge's
/// swing at the ends.
pub fn seed_points(n: usize) -> Vec<f64> {
    (0..n).map(|j| if n == 1 { 0.5 } else { 0.5*(1.-(std::f64::consts::PI*j as f64/(n-1) as f64).dcos()) }).collect()
}

/// How far a contact's coefficients may stand off their quintic between stations, as a part of its
/// strip's way along (`Run::hold`); the root is enclosed within as many of that as it has
/// coefficients, and twice its miss, of its series (`enclose::run_enclosed`).
pub const SEED_HOLD: f64 = 1e-10;

/// **The Chebyshev coefficients of the polynomial through `seeds` at `seed_points`**, in `x = 2u −
/// 1`: the discrete cosine transform (seed `i` stands at `x = cos(π (N − i) / N)`).
pub fn chebyshev(seeds: &[f64]) -> Vec<f64> {
    let n = seeds.len();
    if n == 1 { return seeds.to_vec() }
    let big = n-1;
    (0..n).map(|k| {
        let mut sum = 0.;
        for j in 0..n {
            sum += seeds[big-j]*(std::f64::consts::PI*((j*k)%(2*big)) as f64/big as f64).dcos()*if j == 0 || j == big { 0.5 } else { 1. };
        }
        sum*if k == 0 || k == big { 1. } else { 2. }/big as f64
    }).collect()
}

/// A Chebyshev series in `x = 2u − 1` read at `u` (Clenshaw's recurrence).
pub(crate) fn summed(c: &[f64],u: f64) -> f64 {
    let x = 2.*u-1.;
    let (mut b1,mut b2) = (0.,0.);
    for k in (1..c.len()).rev() { let b = c[k]+2.*x*b1-b2; b2 = b1; b1 = b; }
    c[0]+x*b1-b2
}

/// **`T_k` over `[x₀, x₁]` ⊂ `[−1, 1]`**, enclosed: the hull of its ends, `cos(k arccos x)`, and of
/// each extremum `±1` within, at `x = cos(jπ/k)`, widened by its reading's rounding.
fn chebyshev_range(k: usize,[x0,x1]: [f64;2]) -> Iv {
    let (x0,x1) = (x0.clamp(-1.,1.),x1.clamp(-1.,1.));
    let t = |x: f64| (k as f64*x.dacos()).dcos();
    let (a,b) = (t(x0),t(x1));
    let (mut lo,mut hi) = (a.min(b),a.max(b));
    // (the angles `x₁` and `x₀` stand at, least first; an extremum `jπ/k` strictly between)
    let (th0,th1) = (x1.dacos(),x0.dacos());
    let pi = std::f64::consts::PI;
    let first = (k as f64*th0/pi).floor() as i64+1;
    let last = (k as f64*th1/pi).ceil() as i64-1;
    if first <= last {
        if first < last || first%2 == 0 { hi = 1. }
        if first < last || first%2 != 0 { lo = -1. }
    }
    let r = 1e-15*(1.+(k*k) as f64);
    Iv::new((lo-r).max(-1.-r),(hi+r).min(1.+r))
}

/// **A Chebyshev series in `x = 2u − 1`, and its rate in `u`, over `u`** in intervals, its
/// coefficients each enclosed: each term `c_k T_k(x)` on its own (`chebyshev_range`), the rate by
/// the rate's coefficients (`d_{k−1} = d_{k+1} + 2k c_k`) the same way, and the value also by the
/// mean value form about `u`'s middle, the tighter kept. (Not Clenshaw's recurrence: read in
/// intervals it widens each step by `1 + √2`, a series of 33 terms twelve orders over.)
pub(crate) fn summed_enclosed(c: &[Iv],u: Iv) -> (Iv,Iv) {
    let n = c.len();
    if n == 1 { return (c[0],Iv::point(0.)) }
    let mut d = vec![Iv::point(0.);n];
    for k in (1..n).rev() {
        let next = if k+1 < n { d[k+1] } else { Iv::point(0.) };
        d[k-1] = next+c[k].times(2.*k as f64);
    }
    d[0] = d[0].times(0.5);
    let Some([u0,u1]) = u.bounds() else { return (Iv::ANY,Iv::ANY) };
    let x = [2.*u0-1.,2.*u1-1.];
    let sum = |c: &[Iv],x: [f64;2]| c.iter().enumerate().fold(Iv::point(0.),|acc,(k,&ck)| acc+ck*chebyshev_range(k,x));
    let rate = sum(&d[..n-1],x);
    let m = 2.*u.mid()-1.;
    let value = sum(c,x).meet(sum(c,[m,m])+rate.times(2.)*(u-Iv::point(u.mid())));
    (value,rate.times(2.))
}

/// **A strip of a tool's surface, read across** (`Run::Contact`): the surface in the tool's own
/// frame; which of its parameters runs along the strip (`along`, 0 for `u`); and its two sides, each
/// the other parameter as a function of the way along `a` — the curve through `(a, c(a), 0)` over
/// its span, carried on straight past it. The strip's point at `(a, t)` is `P(a, t) = (1 − t) c₀(a)
/// + t c₁(a)` across, `a` along; its contact under the body twist `(ω, v₀)` on the line `t` is the
/// root `a` of `g = N · (v₀ + ω × S(P))`, `N = S_u × S_v` (`strips`' strip, carried on endless).
#[derive(Clone,Debug,PartialEq)]
pub struct Across { pub surface: Surface,pub along: usize,pub sides: [(BSpline,[f64;2]);2] }

/// A contact read at one fraction across: the root `a` along, its's point `S` and partials,
/// `P`'s rates in `a` and `t`, the normal `N`, and `g`'s rates in `a` and `t`.
struct Contacted { a: f64,x: V,su: V,sv: V,pa: Uv,pt: Uv,n: V,ga: f64,gt: f64 }

impl Across {
    /// The other parameter on side `k` at the way along `a`, and its rate in `a`.
    fn side(&self,k: usize,a: f64) -> (f64,f64) {
        let (c,[a0,a1]) = &self.sides[k];
        let x = a.clamp(*a0,*a1);
        let (p,d) = c.d1(x);
        let rate = if d[0].abs() > 0. { d[1]/d[0] } else { 0. };
        (p[1]+rate*(a-x),rate)
    }
    /// **The strip's parameters over `a ∈ A` and `t ∈ T`, in intervals, and their rates in `a` and
    /// in `t`**: each side enclosed over the stretch of its span `A` reaches, and carried on straight
    /// past it (its end's rate), then `c₀ + t (c₁ − c₀)`.
    pub(crate) fn uv_enclosed(&self,a: Iv,t: Iv) -> ([Iv;2],[Iv;2],[Iv;2]) {
        let side = |k: usize| -> (Iv,Iv) {
            let (c,[s0,s1]) = &self.sides[k];
            let (lo,hi) = (a.lo(),a.hi());
            let mut out: Option<(Iv,Iv)> = None;
            let mut take = |x: (Iv,Iv)| out = Some(match out { Some((v,r)) => (v.hull(x.0),r.hull(x.1)),None => x });
            let (l,h) = (lo.max(*s0),hi.min(*s1));
            if l <= h {
                let e = Enclosed::enclose(c,[[l,h]]);
                take((e.at[1],e.d[0][1]/e.d[0][0]));
            }
            // (past either end, straight on at the end's rate)
            for (end,from,to) in [(*s0,lo,hi.min(*s0)),(*s1,lo.max(*s1),hi)] {
                if from > to { continue }
                let (v,r) = self.side(k,end);
                take((Iv::point(v)+Iv::point(r)*(Iv::new(from,to)-Iv::point(end)),Iv::point(r)));
            }
            out.unwrap_or((Iv::ANY,Iv::ANY))
        };
        let ((c0,r0),(c1,r1)) = (side(0),side(1));
        let (c,r,w) = (c0+t*(c1-c0),r0+t*(r1-r0),c1-c0);
        let (one,zero) = (Iv::point(1.),Iv::point(0.));
        if self.along == 0 { ([a,c],[one,r],[zero,w]) } else { ([c,a],[r,one],[w,zero]) }
    }
    /// How far a series of `n` coefficients may stand off its quintics between stations, at the most
    /// (`SEED_HOLD` each).
    pub(crate) fn slack(&self,n: usize) -> f64 { n as f64*SEED_HOLD*self.width() }
    /// The width of the strip's way along: its first side's span.
    pub(crate) fn width(&self) -> f64 { let [a0,a1] = self.sides[0].1; (a1-a0).abs().max(f64::MIN_POSITIVE) }
    /// **The surface's parameters at `(a, t)`**, and their rates in `a` and in `t`.
    pub fn uv(&self,a: f64,t: f64) -> (Uv,Uv,Uv) {
        let ((c0,r0),(c1,r1)) = (self.side(0,a),self.side(1,a));
        let (c,r,w) = (c0+t*(c1-c0),r0+t*(r1-r0),c1-c0);
        if self.along == 0 { ([a,c],[1.,r],[0.,w]) } else { ([c,a],[r,1.],[w,0.]) }
    }
    /// `g` at `uv` under `(ω, v₀)` and its gradient in `uv`; the point, its partials and `N`.
    fn g(&self,uv: Uv,omega: V,v0: V) -> (f64,Uv,V,V,V,V) {
        let (x,su,sv) = self.surface.d1(uv);
        let n = cross(su,sv);
        let vel = add(v0,cross(omega,x));
        let (suu,suv,svv) = crate::geom::second(&self.surface,uv);
        let nu = add(cross(suu,sv),cross(su,suv));
        let nv = add(cross(suv,sv),cross(su,svv));
        let gu = dot(nu,vel)+dot(n,cross(omega,su));
        let gv = dot(nv,vel)+dot(n,cross(omega,sv));
        (dot(n,vel),[gu,gv],x,su,sv,n)
    }
    /// **The root of `g` on the line `t` across, from `a`**: Newton's method, no step longer than a
    /// twentieth of the strip's way along, until a step moves `a` by its rounding.
    fn polished(&self,t: f64,omega: V,v0: V,mut a: f64) -> Contacted {
        let width = self.width();
        let mut steps = 0;
        loop {
            let (uv,pa,pt) = self.uv(a,t);
            let (g,grad,x,su,sv,n) = self.g(uv,omega,v0);
            let (ga,gt) = (grad[0]*pa[0]+grad[1]*pa[1],grad[0]*pt[0]+grad[1]*pt[1]);
            let step = if ga.abs() > 0. { (g/ga).clamp(-0.05*width,0.05*width) } else { 0. };
            steps += 1;
            if !(step.abs() > 4e-16*(a.abs()+width)) || steps >= 24 { return Contacted {a,x,su,sv,pa,pt,n,ga,gt} }
            a -= step;
        }
    }
    /// The contact at the fraction `u` of a run with numbers `n`.
    fn read(&self,n: &[f64],u: f64) -> Contacted {
        let (t0,t1) = (n[CONTACT_ENDS],n[CONTACT_ENDS+1]);
        self.polished(t0+u*(t1-t0),v3(n,CONTACT_TWIST),v3(n,CONTACT_TWIST+3),summed(&n[CONTACT_SEEDS..],u))
    }
    /// **The root of `g` on the line `t` under `(ω, v₀)`, from `a`** (what a builder seeds a
    /// contact run's numbers by, and checks them against).
    pub fn root(&self,t: f64,omega: V,v0: V,a: f64) -> f64 { self.polished(t,omega,v0,a).a }
    /// `g` at `(a, t)` under `(ω, v₀)`.
    pub fn g_at(&self,a: f64,t: f64,omega: V,v0: V) -> f64 {
        let (p,u,v) = self.surface.d1(self.uv(a,t).0);
        dot(cross(u,v),add(v0,cross(omega,p)))
    }
    /// The point and `∂/∂u` of a run with numbers `n` at `u`, posed.
    fn first(&self,n: &[f64],u: f64) -> (V,V) {
        let c = self.read(n,u);
        let dt = n[CONTACT_ENDS+1]-n[CONTACT_ENDS];
        let da = if c.ga.abs() > 0. { -c.gt/c.ga*dt } else { 0. };
        let duv = [c.pa[0]*da+c.pt[0]*dt,c.pa[1]*da+c.pt[1]*dt];
        (posed(n,c.x),turned(n,add(scale(c.su,duv[0]),scale(c.sv,duv[1]))))
    }
    /// The point, `∂/∂u` and `∂²/∂u²` (by a central difference of the first) at `u`, posed.
    fn at(&self,n: &[f64],u: f64) -> (V,V,V) {
        let (x,d) = self.first(n,u);
        const H: f64 = 1e-5;
        let (dp,dm) = (self.first(n,u+H).1,self.first(n,u-H).1);
        (x,d,scale(sub(dp,dm),0.5/H))
    }
    /// `∂/∂s` at `u` of a run with numbers `n` running at `dn`: the pose's rate, and the root's,
    /// `∂a/∂s = −(g_s + g_t ∂t/∂s) / g_a`, `g_s` the twist's rate read on the root's point.
    fn rate(&self,n: &[f64],dn: &[f64],u: f64) -> V {
        let c = self.read(n,u);
        let dt = dn[CONTACT_ENDS]+u*(dn[CONTACT_ENDS+1]-dn[CONTACT_ENDS]);
        let (dw,dv) = (v3(dn,CONTACT_TWIST),v3(dn,CONTACT_TWIST+3));
        let gs = dot(c.n,add(dv,cross(dw,c.x)));
        let da = if c.ga.abs() > 0. { -(gs+c.gt*dt)/c.ga } else { 0. };
        let duv = [c.pa[0]*da+c.pt[0]*dt,c.pa[1]*da+c.pt[1]*dt];
        add(posed_rate(n,dn,c.x),turned(n,add(scale(c.su,duv[0]),scale(c.sv,duv[1]))))
    }
}

/// The pieces of a family's interval and, per piece, where its six stations stand: the nodes, at
/// the piece's Gauss–Lobatto points but where an end is read as its limit (the stations stop short
/// of it, and the polynomial through them carries on to it).
#[derive(Clone,Debug,PartialEq)]
pub struct Stations {
    pub spans: Vec<[f64;2]>,
    pub at: Vec<[f64;6]>,
    /// Per piece, the inverse of its nodes' Vandermonde matrix in the piece's own variable
    /// `t = (s − middle) / half` (row `k` the coefficient of `tᵏ`).
    inv: Vec<[[f64;6];6]>,
}

impl Stations {
    pub fn new(spans: Vec<[f64;2]>,at: Vec<[f64;6]>) -> Result<Stations,KernelError> {
        if spans.is_empty() || spans.len() != at.len() { return Err(KernelError::failed("a face family has no pieces")) }
        if spans.windows(2).any(|w| w[0][1] != w[1][0]) || spans.iter().any(|s| !(s[1] > s[0])) {
            return Err(KernelError::failed("a face family's pieces do not run on from each other"))
        }
        let mut inv = Vec::with_capacity(spans.len());
        for (sp,nodes) in spans.iter().zip(&at) {
            let (mid,half) = ((sp[0]+sp[1])/2.,(sp[1]-sp[0])/2.);
            let t: [f64;6] = nodes.map(|s| (s-mid)/half);
            inv.push(invert(&std::array::from_fn(|i| std::array::from_fn(|k| t[i].dpowi(k as i32))))
                .ok_or_else(|| KernelError::failed("a face family's stations stand on one another"))?);
        }
        Ok(Stations {spans,at,inv})
    }
    /// The inverse of piece `j`'s nodes' Vandermonde matrix (row `k` the coefficient of `tᵏ`, `t` the
    /// piece's own variable): what reads a number as a polynomial (`enclose`).
    pub(crate) fn inverse(&self,j: usize) -> &[[f64;6];6] { &self.inv[j] }
    /// The interval.
    pub(crate) fn span(&self) -> [f64;2] { [self.spans[0][0],self.spans[self.spans.len()-1][1]] }
    /// The piece holding `s`, the end ones taking what lies past them.
    fn piece(&self,s: f64) -> usize { self.spans.partition_point(|sp| sp[1] < s).min(self.spans.len()-1) }
    /// The weights of the six nodes of piece `j` that read a number and its rate at `s` (the
    /// polynomial through them, and its derivative in `s`).
    fn weights(&self,j: usize,s: f64) -> [[f64;6];2] { self.weights_to(j,s,true) }
    /// `weights`, the rates' row left nought where not `rates`.
    fn weights_to(&self,j: usize,s: f64,rates: bool) -> [[f64;6];2] {
        let sp = self.spans[j];
        let (mid,half) = ((sp[0]+sp[1])/2.,(sp[1]-sp[0])/2.);
        let t = (s-mid)/half;
        // tᵏ and its derivative in `s`, k t^(k−1) / half
        let mut mono = [[0.;6];2];
        let mut power = 1.;
        for k in 0..6 {
            mono[0][k] = power;
            if k+1 < 6 { mono[1][k+1] = (k+1) as f64*power/half; }
            power *= t;
        }
        // (each weight `Σₖ monoₖ invₖᵢ` summed in `k`'s order, as an iterator's `sum` takes it, a
        // row of the inverse at a time across all six)
        let inv = &self.inv[j];
        std::array::from_fn(|d| {
            if d == 1 && !rates { return [0.;6] }
            let mut w: [f64;6] = std::array::from_fn(|i| mono[d][0]*inv[0][i]);
            for k in 1..6 { for i in 0..6 { w[i] += mono[d][k]*inv[k][i]; } }
            w
        })
    }
    /// The stations of the pieces `js` alone: a band of the interval (`family`'s, at a crease).
    pub(crate) fn band(&self,js: std::ops::Range<usize>) -> Stations {
        let (spans,at) = (self.spans[js.clone()].to_vec(),self.at[js.clone()].to_vec());
        Stations {spans,at,inv:self.inv[js].to_vec()}
    }
    /// Where the surface stops being a polynomial in `s`, strictly inside `[a, b]`: the pieces' joints.
    pub(crate) fn breaks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        let (a,b) = (a.min(b),a.max(b));
        self.spans[1..].iter().map(|sp| sp[0]).filter(|&k| k > a && k < b).collect()
    }
}

/// The inverse of a 6 × 6 matrix by Gauss–Jordan with partial pivoting, or none where it is singular.
fn invert(m: &[[f64;6];6]) -> Option<[[f64;6];6]> {
    let mut a = *m;
    let mut out: [[f64;6];6] = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1. } else { 0. }));
    for c in 0..6 {
        let p = (c..6).max_by(|&x,&y| a[x][c].abs().total_cmp(&a[y][c].abs()))?;
        if !(a[p][c].abs() > 1e-14) { return None }
        a.swap(c,p);
        out.swap(c,p);
        let d = a[c][c];
        for j in 0..6 { a[c][j] /= d; out[c][j] /= d; }
        for r in 0..6 {
            if r == c { continue }
            let f = a[r][c];
            if f == 0. { continue }
            for j in 0..6 { a[r][j] -= f*a[c][j]; out[r][j] -= f*out[c][j]; }
        }
    }
    Some(out)
}

/// **Walls of the runs `runs`, their numbers at `s` `numbers(s)` (one list a wall), over `[a, b]`,
/// read at one set of stations** (`exact-sheets-plan.md`): the stretch cut into pieces — at `breaks`
/// where it has them, where its numbers turn, else into `first` equal ones — each a quintic through
/// the numbers at its six Gauss–Lobatto stations, and a piece halved where any wall's quintic stands
/// off its numbers by more than each number's hold (`Run::hold`, `exact` but for a contact's seeds)
/// midway between two of its stations. Every wall of one call shares its stations, so two sharing
/// a rail share it to the rounding.
pub fn solved<E: From<KernelError>>(runs: &[Run],numbers: &dyn Fn(f64) -> Result<Vec<Vec<f64>>,E>,[a,b]: [f64;2],exact: f64,
    breaks: &[f64],first: usize) -> Result<Vec<Sheet>,E> {
    let count = runs.len();
    let mut todo: Vec<[f64;2]> = if breaks.is_empty() { (0..first).rev().map(|k| {
        let w = (b-a)/first as f64;
        [a+w*k as f64,if k+1 == first { b } else { a+w*(k+1) as f64 }]
    }).collect() } else {
        let mut at: Vec<f64> = std::iter::once(a).chain(breaks.iter().copied()).chain(std::iter::once(b)).collect();
        at.sort_by(|x,y| x.total_cmp(y));
        at.dedup();
        at.windows(2).rev().map(|w| [w[0],w[1]]).collect()
    };
    let (mut spans,mut at) = (Vec::new(),Vec::new());
    let mut nodes: Vec<Vec<Vec<f64>>> = vec![Vec::new();count];
    while let Some([lo,hi]) = todo.pop() {
        let (mid,half) = (0.5*(lo+hi),0.5*(hi-lo));
        let ss: [f64;6] = NODES.map(|x| mid+half*x);
        let ns: Vec<Vec<Vec<f64>>> = ss.iter().map(|&s| numbers(s)).collect::<Result<_,_>>()?;
        // each wall's quintic read midway between each two stations, against its numbers there, as
        // a part of each number's hold
        let mut off = 0f64;
        let mut worst = (0,0,0.);
        for s in ss.windows(2).map(|w| 0.5*(w[0]+w[1])) {
            let wt = weights(&ss,s);
            let want = numbers(s)?;
            for k in 0..count {
                for (x,&y) in want[k].iter().enumerate() {
                    let o = (y-(0..6).map(|i| wt[i]*ns[i][k][x]).sum::<f64>()).abs()/runs[k].hold(x,exact);
                    if o > off { off = o; worst = (k,x,s) }
                }
            }
        }
        if half < 1e-9*(b-a) && crate::debug() { eprintln!("family: solved over [{lo}, {hi}]: wall {} number {} off by {off:e} of its hold at {}",worst.0,worst.1,worst.2) }
        // (halved while its middle stands between its ends, the roll's rounding: refused there)
        if off > 1. && mid > lo && mid < hi {
            todo.push([mid,hi]);
            todo.push([lo,mid]);
            continue
        }
        if off > 1. {
            return Err(KernelError::failed(format!("a swept wall's numbers are no quintic within their hold over [{lo}, {hi}]: {off:e} of it off")).into())
        }
        spans.push([lo,hi]);
        at.push(ss);
        for k in 0..count { nodes[k].extend(ns.iter().map(|n| n[k].clone())) }
    }
    let stations = Arc::new(Stations::new(spans,at)?);
    runs.iter().zip(nodes).map(|(run,n)| Ok(Sheet::new(run.clone(),stations.clone(),n,false)?)).collect()
}

/// **A pose's numbers as a posed run reads them** (`Run::Carried`, `Run::Contact`): its origin, then
/// its rotation's first two columns, the tool's `x` and `y` axes posed.
pub fn pose_numbers(r: [[f64;3];3],p: V) -> [f64;9] {
    [p[0],p[1],p[2],r[0][0],r[1][0],r[2][0],r[0][1],r[1][1],r[2][1]]
}

/// **A wall of a face family**: one edge of the section as the station runs — its kind, the
/// pieces of the interval, and the edge's numbers at each node (piece by piece, six a piece).
#[derive(Clone,Debug,PartialEq)]
pub struct Sheet {
    pub run: Run,pub stations: Arc<Stations>,pub nodes: Vec<Vec<f64>>,pub closed: bool,
    /// Per piece, a box the wall keeps within over it (`bounds`): where `inverse` looks first.
    pub(crate) boxes: Vec<Box3>,
    /// The diagonal of the box its pieces' boxes fill: the wall's own size, what `inverse` reads
    /// near by — never where the wall stands (#1002).
    pub(crate) size: f64,
    /// Whether the wall comes back to itself along `s` (`ring`): `s` periodic over its interval.
    pub(crate) ring: bool,
    /// Whether the wall may pass within a grid's step of itself (`layered`): a run of a fan that
    /// passes back through itself, whose feet `inverse` seeks with care.
    pub(crate) layered: bool,
    /// Each straight ruling at the inverse grid's five stations per piece.
    /// Store its origin and direction, independent of the query point.
    pub(crate) line_starts: crate::util::kept::Kept<Vec<[(V,V);5]>>,
    /// The two end rails' starting points for nearest-point searches.
    pub(crate) rail_starts: [crate::util::kept::Kept<Vec<(f64,V)>>;2],
    /// A spline's or a round's points at each piece's ends and quarters, `u` in sixteenths: where
    /// a foot's search starts (`searched`), the wall's alone.
    pub(crate) grid_starts: crate::util::kept::Kept<Vec<[[V;17];5]>>,
    /// Per piece, each number's coefficients in the piece's own variable, enclosed (`coefficients`).
    pub(crate) coefficients: crate::util::kept::Kept<Vec<Vec<[crate::util::interval::Iv;6]>>>,
    /// Its exact net (`own_net`), where it has one: what its feet are proved on (`proved`).
    pub(crate) own_net: crate::util::kept::Kept<Option<Arc<crate::nurbs::Net>>>,
    /// What a search for the nearest foot begins from where it has no net (`nearest::Tiles`).
    pub(crate) tiles: crate::util::kept::Kept<Tiles<2>>,
    /// Its exact net run on past its edges (`own_net`, `geom::run_on_net`): what it reads
    /// past its patch (`side`).
    pub(crate) run_on: crate::util::kept::Kept<Option<Arc<crate::nurbs::Net>>>,
    /// The number a thread's last feet on it are kept by (`util::warm`).
    pub(crate) own: crate::util::warm::Own,
}


/// **An edge's numbers, or their rates, read at a station** (`Sheet::read`): on the stack where
/// they are no more than a round's, so a wall read at a point — every step of every foot sought on
/// it — allocates nothing; a spline's in a vector.
pub(crate) struct Numbers { len: usize,inline: [f64;INLINE],heap: Vec<f64> }

/// The most numbers `Numbers` keeps on the stack: a round's ten, and a line's six.
const INLINE: usize = 10;

impl Numbers {
    /// The first `len` numbers of the six nodes weighed by `w`: each `Σᵢ wᵢ nodeᵢ`, summed in the
    /// nodes' order (the sum an iterator's `sum` takes, to the bit), a node at a time across all
    /// the numbers, so the numbers are summed side by side.
    fn combined(w: &[f64;6],nodes: &[Vec<f64>],len: usize) -> Numbers {
        fn sum(w: &[f64;6],nodes: &[Vec<f64>],out: &mut [f64]) {
            let n = out.len();
            for (o,&x) in out.iter_mut().zip(&nodes[0][..n]) { *o = w[0]*x; }
            for i in 1..6 { for (o,&x) in out.iter_mut().zip(&nodes[i][..n]) { *o += w[i]*x; } }
        }
        let mut out = Numbers {len,inline:[0.;INLINE],heap:Vec::new()};
        if len == 0 { return out }
        if len <= INLINE { sum(w,nodes,&mut out.inline[..len]) } else { out.heap = vec![0.;len]; sum(w,nodes,&mut out.heap) }
        out
    }
}

impl std::ops::Deref for Numbers {
    type Target = [f64];
    fn deref(&self) -> &[f64] { if self.len <= INLINE { &self.inline[..self.len] } else { &self.heap } }
}

/// Three numbers of `n` from `i`.
pub(crate) fn v3(n: &[f64],i: usize) -> V { [n[i],n[i+1],n[i+2]] }

/// Number `q` of the six nodes weighed by `w`, summed in the nodes' order as `Numbers::combined`
/// sums it: one number of an edge at a station, the others left unread.
fn weighed(w: &[f64;6],nodes: &[Vec<f64>],q: usize) -> f64 {
    let mut x = w[0]*nodes[0][q];
    for i in 1..6 { x += w[i]*nodes[i][q]; }
    x
}

impl Sheet {
    pub fn new(run: Run,stations: Arc<Stations>,nodes: Vec<Vec<f64>>,closed: bool) -> Result<Sheet,KernelError> {
        let len = nodes.first().map_or(0,Vec::len);
        let ok = match &run {
            Run::Line => len == 6,
            Run::Round => len == 10,
            Run::Spline {degree,knots,weights} => len >= 8 && (len-2)%3 == 0 && knots.len() == (len-2)/3+degree+1
                && weights.as_ref().is_none_or(|w| w.len() == (len-2)/3 && w.iter().all(|&w| w.is_finite() && w > 0.)),
            Run::Carried(_) => len == 11,
            Run::Contact(_) => len >= CONTACT_SEEDS+3,
        };
        if !ok || nodes.len() != 6*stations.spans.len() || nodes.iter().any(|n| n.len() != len || n.iter().any(|x| !x.is_finite())) {
            return Err(KernelError::failed(format!("a face family's {} wall has numbers of the wrong count",run.kind())))
        }
        Ok(Sheet {run,stations,nodes,closed,boxes:Vec::new(),size:0.,ring:false,layered:false,line_starts:Default::default(),own:Default::default(),rail_starts:Default::default(),grid_starts:Default::default(),coefficients:Default::default(),own_net:Default::default(),tiles:Default::default(),run_on:Default::default()}.boxed())
    }
    /// The sheet with its pieces' boxes read off its numbers, and its size off them.
    fn boxed(mut self) -> Sheet {
        self.boxes = self.stations.spans.iter().map(|&sp| self.bounds(sp)).collect();
        let mut whole = EMPTY;
        for &b in &self.boxes { widen(&mut whole,b); }
        self.size = diagonal(whole);
        self
    }
    /// Whole-circle walls run round once: `u` periodic with period 1.
    pub(crate) fn period(&self) -> Option<f64> { self.closed.then_some(1.) }
    /// A ring's wall runs round its interval: `s` periodic with the interval's length.
    /// The same wall marked as one that may pass within a grid's step of itself (#942 T1d-cube: a
    /// run of a fan that passes back through itself, `swept::general::crossed`), its feet sought
    /// with care (`inverse`).
    pub(crate) fn layered(self) -> Sheet { Sheet {layered:true,..self} }
    /// Whether the wall is marked as one that may pass within a grid's step of itself.
    pub(crate) fn is_layered(&self) -> bool { self.layered }
    /// Whether `s` runs round the interval.
    pub(crate) fn is_ring(&self) -> bool { self.ring }
    pub(crate) fn ring_period(&self) -> Option<f64> { let [a,b] = self.span(); self.ring.then_some(b-a) }
    /// The interval the wall runs over.
    pub fn span(&self) -> [f64;2] { self.stations.span() }
    /// The wall's own size: the diagonal of the box its pieces' boxes fill.
    pub(crate) fn size(&self) -> f64 { self.size }
    /// **The wall over a stretch of its interval** (#942 T1d-cube): its pieces over `[s0, s1]`, the
    /// first and last cut short there, each still the polynomial through its own six nodes — the
    /// same wall there to the rounding, and a surface of its own: an edge's fan that passes back
    /// through itself is two of them where it crosses, whose meeting can be read and given.
    pub(crate) fn restricted(&self,[s0,s1]: [f64;2]) -> Result<Sheet,KernelError> {
        let st = &self.stations;
        let js: Vec<usize> = (0..st.spans.len()).filter(|&j| st.spans[j][1] > s0 && st.spans[j][0] < s1).collect();
        let (Some(&first),Some(&last)) = (js.first(),js.last()) else { return Err(KernelError::failed("a wall restricted to a stretch it does not run over")) };
        let mut spans: Vec<[f64;2]> = st.spans[first..=last].to_vec();
        spans[0][0] = s0;
        let n = spans.len();
        spans[n-1][1] = s1;
        let stations = Stations::new(spans,st.at[first..=last].to_vec())?;
        Sheet::new(self.run.clone(),Arc::new(stations),self.nodes[6*first..6*last+6].to_vec(),self.closed)
    }
    /// `s` within the interval: a ring's carried round into it, any other's as it is.
    fn within(&self,s: f64) -> f64 { let [a,b] = self.span(); if self.ring { a+(s-a).rem_euclid(b-a) } else { s } }
    /// `s` after a step: a ring's carried round into the interval, any other's held to it.
    fn held(&self,s: f64) -> f64 { let [a,b] = self.span(); if self.ring { self.within(s) } else { s.clamp(a,b) } }
    /// The edge's numbers at `s`, and (where `rates`) how fast they run there.
    fn read(&self,s: f64,rates: bool) -> [Numbers;2] {
        let s = self.within(s);
        let j = self.stations.piece(s);
        let w = self.stations.weights_to(j,s,rates);
        let nodes = &self.nodes[6*j..6*j+6];
        let len = nodes[0].len();
        std::array::from_fn(|d| Numbers::combined(&w[d],nodes,if d == 1 && !rates { 0 } else { len }))
    }
    /// **Piece `j`'s numbers' coefficients in its own variable `t`, enclosed**: number `q`'s `k`th
    /// the sum over the nodes of the inverse's `(k, i)` by node `i`'s `q`th, in intervals — the
    /// polynomial an enclosure reads over a stretch by Horner's rule (`Enclosed`). A function of the
    /// wall alone, read once for every piece and kept: read again for each stretch, it was the most
    /// of an enclosure's work.
    pub(crate) fn coefficients(&self,j: usize) -> &[[crate::util::interval::Iv;6]] {
        use crate::util::interval::Iv;
        &self.coefficients.get(|| (0..self.stations.spans.len()).map(|j| {
            let inv = self.stations.inverse(j);
            let nodes = &self.nodes[6*j..6*j+6];
            (0..nodes[0].len()).map(|q| std::array::from_fn(|k| (0..6).fold(Iv::point(0.),|acc,i| acc+Iv::point(inv[k][i])*Iv::point(nodes[i][q])))).collect()
        }).collect())[j]
    }
    /// The edge's numbers at `s`.
    pub(crate) fn numbers(&self,s: f64) -> Numbers { let [n,_] = self.read(s,false); n }
    /// **A spline edge's curve at a station, read on the poles its span holds** (`nurbs::ders_of`):
    /// piece `j`'s numbers weighed by `w` (`Stations::weights`: the station's, or its rates'), each
    /// summed as `Numbers::combined` sums it, the curve read at `t` of its own parameter up to its
    /// derivative `n`. The edge's every number worked out and a spline made of them for each point —
    /// 172 poles for the Benchy's bow wall, of which a point reads four — was most of a foot's
    /// search on such a wall, and that most of a round's field read beside it.
    fn spline_ders(&self,j: usize,w: &[f64;6],t: f64,n: usize) -> [V;3] {
        let Run::Spline {degree,knots,weights} = &self.run else { unreachable!("a spline's") };
        let nodes = &self.nodes[6*j..6*j+6];
        let count = (nodes[0].len()-2)/3;
        let t = t.clamp(knots[*degree],knots[count]);
        crate::nurbs::ders_of(*degree,knots,count,weights.as_deref(),t,n,|i| std::array::from_fn(|c| weighed(w,nodes,3*i+c)))
    }
    /// A spline edge's span `[t₀, t₁]` of its own parameter, piece `j`'s weighed by `w`.
    fn spline_span(&self,j: usize,w: &[f64;6]) -> [f64;2] {
        let nodes = &self.nodes[6*j..6*j+6];
        let len = nodes[0].len();
        [weighed(w,nodes,len-2),weighed(w,nodes,len-1)]
    }
    /// The edge with numbers `n` at the fraction `u` of its run: the point, `∂/∂u` and `∂²/∂u²`.
    pub(crate) fn at(&self,n: &[f64],u: f64) -> (V,V,V) { self.run.at(n,u) }
    /// The contact seed and fraction across. The fold solver polishes it
    /// under the motion's own twist, so do not solve it a second time under
    /// the interpolated twist first.
    pub(crate) fn contact_seed(&self,[u,s]: Uv) -> Option<(f64,f64)> {
        let Run::Contact(_) = &self.run else { return None };
        let n = self.numbers(s);
        let (t0,t1) = (n[CONTACT_ENDS],n[CONTACT_ENDS+1]);
        Some((summed(&n[CONTACT_SEEDS..],u),t0+u*(t1-t0)))
    }
    /// `∂S/∂s` at `u` where the numbers are `n` and run at `dn`.
    fn rate(&self,n: &[f64],dn: &[f64],u: f64) -> V {
        match self.run {
            Run::Line => add(v3(dn,0),scale(sub(v3(dn,3),v3(dn,0)),u)),
            Run::Round => {
                let (r0,r9,sweep) = (v3(n,3),v3(n,6),n[9]);
                let (sn,cs) = (u*sweep).dsin_cos();
                let moved = add(v3(dn,0),add(scale(v3(dn,3),cs),scale(v3(dn,6),sn)));
                add(moved,scale(add(scale(r0,-sn),scale(r9,cs)),u*dn[9]))
            }
            Run::Spline {..} => {
                let k = n.len();
                let t = n[k-2]+u*(n[k-1]-n[k-2]);
                let dt = dn[k-2]+u*(dn[k-1]-dn[k-2]);
                add(self.run.spline(dn).point(t),scale(self.run.spline(n).d2(t).1,dt))
            }
            Run::Carried(ref c) => {
                let t = n[9]+u*(n[10]-n[9]);
                let dt = dn[9]+u*(dn[10]-dn[9]);
                let (x,d) = c.d1(t);
                add(posed_rate(n,dn,x),turned(n,scale(d,dt)))
            }
            Run::Contact(ref a) => a.rate(n,dn,u),
        }
    }
    /// The wall over the pieces `js` alone, read over `stations` (`Stations::band`'s of them).
    pub(crate) fn band(&self,stations: Arc<Stations>,js: std::ops::Range<usize>) -> Sheet {
        let nodes = self.nodes[6*js.start..6*js.end].to_vec();
        Sheet {run:self.run.clone(),stations,nodes,closed:self.closed,boxes:Vec::new(),size:0.,ring:false,layered:false,line_starts:Default::default(),own:Default::default(),rail_starts:Default::default(),grid_starts:Default::default(),coefficients:Default::default(),own_net:Default::default(),tiles:Default::default(),run_on:Default::default()}.boxed()
    }
    /// `∂S/∂s` at `(u, s)` as piece `j` reads it: at a joint, from either side of it.
    pub(crate) fn rate_in(&self,j: usize,[u,s]: Uv) -> V {
        let w = self.stations.weights(j,s);
        let nodes = &self.nodes[6*j..6*j+6];
        let [n,dn]: [Vec<f64>;2] = std::array::from_fn(|d| {
            (0..nodes[0].len()).map(|q| (0..6).map(|i| w[d][i]*nodes[i][q]).sum()).collect()
        });
        self.rate(&n,&dn,u)
    }
    /// `S`, `S_u`, `S_s`.
    pub(crate) fn d1(&self,[u,s]: Uv) -> (V,V,V) {
        // A line always has two triples. Accumulate both rows with
        // fixed extents so the six coordinates can be evaluated side
        // by side, keeping the station order of Numbers::combined.
        if matches!(self.run,Run::Line) {
            let s = self.within(s);
            let j = self.stations.piece(s);
            let nodes = &self.nodes[6*j..6*j+6];
            let w = self.stations.weights(j,s);
            let (mut n,mut dn) = ([0.;6],[0.;6]);
            for (i,node) in nodes.iter().enumerate() {
                let node = &node[..6];
                for k in 0..6 {
                    let (x,dx) = (w[0][i]*node[k],w[1][i]*node[k]);
                    if i == 0 { n[k] = x; dn[k] = dx } else { n[k] += x; dn[k] += dx }
                }
            }
            let a = v3(&n,0);
            let d = sub(v3(&n,3),a);
            let da = v3(&dn,0);
            return (add(a,scale(d,u)),d,add(da,scale(sub(v3(&dn,3),da),u)))
        }
        if matches!(self.run,Run::Spline {..}) {
            let s = self.within(s);
            let j = self.stations.piece(s);
            let w = self.stations.weights(j,s);
            let ([t0,t1],[d0,d1]) = (self.spline_span(j,&w[0]),self.spline_span(j,&w[1]));
            let t = t0+u*(t1-t0);
            let [x,d,_] = self.spline_ders(j,&w[0],t,2);
            return (x,scale(d,t1-t0),add(self.spline_ders(j,&w[1],t,0)[0],scale(d,d0+u*(d1-d0))))
        }
        let [n,dn] = self.read(s,true);
        let (x,xu) = self.run.at1(&n,u);
        (x,xu,self.rate(&n,&dn,u))
    }
    /// A rail: `S`, `S_s` and `S_ss` along `s` at `u` — the second rate by a central difference of
    /// the first, exact enough for the curvature a sampler reads (as a loft's rail's is).
    pub(crate) fn rail(&self,u: f64,s: f64) -> (V,V,V) {
        let [a,b] = self.span();
        let h = 1e-5*(b-a);
        let (x,_,d) = self.d1([u,s]);
        let (lo,hi) = if self.ring { (s-h,s+h) } else { ((s-h).max(a),(s+h).min(b)) };
        (x,d,scale(sub(self.d1([u,hi]).2,self.d1([u,lo]).2),1./(hi-lo)))
    }
    /// A rim: the edge at station `s`, `C`, `C'` and `C''` in `u`.
    pub(crate) fn rim(&self,u: f64,s: f64) -> (V,V,V) {
        if matches!(self.run,Run::Spline {..}) {
            let s = self.within(s);
            let j = self.stations.piece(s);
            let w = self.stations.weights_to(j,s,false);
            let [t0,t1] = self.spline_span(j,&w[0]);
            let [x,d,dd] = self.spline_ders(j,&w[0],t0+u*(t1-t0),2);
            return (x,scale(d,t1-t0),scale(dd,(t1-t0)*(t1-t0)))
        }
        self.at(&self.numbers(s),u)
    }
    /// The point of the wall nearest `p`: Gauss–Newton from the last foot this thread found on it
    /// where that settles near `p` (a mesh asks of one corner after the next) — within a thousandth
    /// of the wall's own size, a layered wall's on `p` itself (`HALF_READ` of that size);
    /// else from the nearest of a grid — `u` in sixteenths, `s` at each piece's ends and quarters —
    /// read piece by piece nearest box first, none past the nearest point found (a piece keeps
    /// within its box), `s` held to the interval and `u` too unless the wall runs round, and the
    /// nearer of that and where the last foot settled kept. (A foot from the last one settling
    /// near `p` but not on it says nothing of a nearer one: #942 T1d-cube, a fan of the cube
    /// tumbling 75° passing within 5e-3 of itself, a point lying on one layer took its foot on the
    /// other, its normal 150° off, and a piece of the boundary was kept facing the wrong way.)
    ///
    /// **Near is read by the wall's size, never by where it stands** (#1002): read by the point's
    /// distance from the origin, a foot settled within a thousandth of *that* was kept — a
    /// millimetre for a wall a metre out, six for the issue's blade 6.3 m aft — so a point lying on
    /// the wall took the last foot's wherever Newton's method stopped within that reach of it (a
    /// rim, the blade's other side), and the same blade that united with its hub at the origin was
    /// refused a metre from it.
    pub(crate) fn inverse(&self,p: V) -> Uv { self.inverse_from(p,true) }
    /// **`inverse` read cold** (#1038): the grid's search alone, from no foot this thread found
    /// before, so the foot is a function of `p` and the wall alone — what a place is decided from
    /// (`query::Located::face_place`), where a warm foot settled on the layer a fold buries read a
    /// point of the face in or out by what was read before it.
    pub(crate) fn inverse_cold(&self,p: V) -> Uv { self.inverse_from(p,false) }
    /// `inverse`, from the last foot this thread found and keeping its own where `warmed`, from no
    /// foot found before and keeping none otherwise (`inverse_cold`).
    fn inverse_from(&self,p: V,warmed: bool) -> Uv {
        let key = crate::util::warm::key(&self.own);
        // (a layered wall's last foot trusted only where it settles on `p` itself, its search from
        // the nearest four of the grid; any other's where it settles near `p`, from the nearest one)
        let (on,starts) = if self.layered { (crate::util::fmath::HALF_READ*self.size,4) } else { (NEAR*self.size,1) };
        if let Some(uv) = warmed.then(|| crate::util::warm::found(crate::util::warm::Kind::Wall,key,p)).flatten() { return uv }
        let last = if warmed { crate::util::warm::get(crate::util::warm::Kind::Wall,key) } else { None };
        let warm = last.map(|f| self.settled(p,f));
        // (a warm foot held at the domain's bound — on a rim, or on a rail beside a fold, where the
        // two rates all but run together — believed only where it stands on `p`: kept within `NEAR`
        // of the wall's size, one settled on a fold's rail read a point of the patch 1.3e-3 off it,
        // and a march across the patch ended there, the helical rack of 14 teeth)
        let (uv,d) = match warm {
            Some((uv,d)) if d <= on && (self.layered || d <= ON_FOOT*self.size || self.inside(uv)) => (uv,d),
            _ => {
                let within = warm.map_or(f64::INFINITY,|w| w.1);
                let mut found = self.searched(p,within,starts);
                // (a foot from the nearest start held at a bound and off `p` searched again from the
                // nearest `HELD_STARTS`: #880, the tapered thread's wall over a whole turn slides
                // along itself, and from the grid point nearest a point lying on it Newton's method
                // walked to its start rim and was held there 4.8e-3 off — the piece holding the
                // point read beside the rim, and its burial with it)
                if starts < HELD_STARTS && found.1 > ON_FOOT*self.size && !self.inside(found.0) {
                    let again = self.searched(p,within.min(found.1),HELD_STARTS);
                    if again.1 < found.1 { found = again }
                }
                // (a layered wall's foot off `p` sought from every place its grid comes near: the
                // four nearest may all lie on the layer `p` is not on. #1121: 5.5e-2 off a point
                // lying on the tapered thread's wall, its normal turned about, and the judge of the
                // thread's whole turn read a face facing in that faces out)
                if self.layered && found.1 > on {
                    let again = self.searched_layers(p,found.1);
                    if again.1 < found.1 { found = again }
                }
                match warm { Some(w) if w.1 < found.1 => w,_ => found }
            }
        };
        let uv = self.proved(p,(uv,d));
        if warmed { crate::util::warm::put(crate::util::warm::Kind::Wall,key,uv,p) }
        uv
    }
    /// Whether `uv` stands inside the wall's domain, held at none of its bounds (a ring's interval and
    /// a closed run have none).
    fn inside(&self,[u,s]: Uv) -> bool {
        let [a,b] = self.span();
        (self.closed || (u > 0. && u < 1.)) && (self.ring || (s > a && s < b))
    }
    /// **The foot in hand, or a nearer one where the wall has it** (`geom::proved`), to
    /// `geom::NEAREST_BY` of the wall's size: asked of its exact net, whose parameters are the
    /// wall's, and settled on the wall; a wall of rounds or of a posed curve, which has none, by what it
    /// encloses (`nearest::nearest`). A contact's, and one of part of a spline, keeps the foot in
    /// hand, unproved.
    fn proved(&self,p: V,(uv,d): (Uv,f64)) -> Uv {
        let slack = crate::geom::NEAREST_BY*self.size;
        if !(d > slack) || crate::util::meter::stopped() { return uv }
        let Some(net) = self.net() else {
            if !matches!(self.run,Run::Round | Run::Carried(_)) { return uv }
            let tiles = self.tiles.get(|| Tiles::of(self,self.smooth_pieces(),self.size));
            return nearest(self,p,(uv,d),tiles,self.size).at
        };
        let near = crate::geom::proved::nearest(net,p,(d,uv),slack);
        if near == uv { return uv }
        let found = self.settled(p,near);
        if found.1 < d { found.0 } else { uv }
    }
    /// The boxes it is smooth over: each piece of the interval, cut at its edge's breaks.
    fn smooth_pieces(&self) -> Vec<[[f64;2];2]> {
        let across = cut([0.,1.],Sheet::breaks(self,0,[0.,1.]));
        self.stations.spans.iter().flat_map(|&s| across.iter().map(move |&u| [u,s])).collect()
    }
    /// Its exact net, made once (`own_net`).
    fn net(&self) -> Option<&Arc<crate::nurbs::Net>> { self.own_net.get(|| own_net(self).map(Arc::new)).as_ref() }
    /// `searched` from each place the wall comes near `p`, for a wall that passes beside itself: of
    /// every piece whose box is within `within` of it, each grid point nearer `p` than its
    /// neighbours in the piece, settled, and the nearest kept.
    fn searched_layers(&self,p: V,within: f64) -> (Uv,f64) {
        let mut best = ([0.;2],f64::INFINITY);
        for (b,sp) in self.boxes.iter().zip(&self.stations.spans) {
            let gap: V = std::array::from_fn(|i| (b.0[i]-p[i]).max(p[i]-b.1[i]).max(0.));
            if norm(gap)*(1.-1e-12) > within { continue }
            let station = |k: usize| sp[0]+(sp[1]-sp[0])*k as f64/4.;
            let off: [[f64;17];5] = std::array::from_fn(|k| {
                let n = self.numbers(station(k));
                std::array::from_fn(|i| distance(self.at(&n,i as f64/16.).0,p))
            });
            for k in 0..5usize { for i in 0..17usize {
                let beside = |a: usize| off[a][i.saturating_sub(1)..=(i+1).min(16)].iter().all(|&d| d >= off[k][i]);
                if !(k.saturating_sub(1)..=(k+1).min(4)).all(beside) { continue }
                let foot = self.settled(p,[i as f64/16.,station(k)]);
                if foot.1 < best.1 { best = foot }
            } }
        }
        best
    }
    /// `inverse`'s search: the nearest `starts` of the grid, read no farther than `within` (where
    /// a foot that near is in hand), each settled and the nearest kept. (A wall passing within a
    /// grid's step of itself — a fan's fold — has its nearest grid point on the other layer, #942
    /// T1d-cube.)
    fn searched(&self,p: V,within: f64,starts: usize) -> (Uv,f64) {
        let reach = |b: &Box3| { let gap: V = std::array::from_fn(|i| (b.0[i]-p[i]).max(p[i]-b.1[i]).max(0.)); norm(gap)*(1.-1e-12) };
        let mut order: Vec<(f64,usize)> = self.boxes.iter().enumerate().map(|(j,b)| (reach(b),j)).collect();
        order.sort_by(|x,y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        // each start: its distance and its parameters
        let mut best: Vec<(f64,Uv)> = Vec::new();
        let worst = |best: &Vec<(f64,Uv)>| if best.len() == starts { best[starts-1].0 } else { f64::INFINITY };
        let station = |sp: [f64;2],k: usize| sp[0]+(sp[1]-sp[0])*k as f64/4.;
        let lines = matches!(self.run,Run::Line).then(|| self.line_starts.get(|| {
            self.stations.spans.iter().map(|&sp| std::array::from_fn(|k| {
                let n = self.numbers(station(sp,k));
                let a = v3(&n,0);
                (a,sub(v3(&n,3),a))
            })).collect()
        }));
        // (a spline's or a round's grid is the wall's alone, read once and kept: each foot sought
        // cold read every point of it again, 85 a piece, most of a field's reading beside a wall
        // of many poles — the Benchy's band, its rims' rounds gated against the bow's wall)
        let grid = matches!(self.run,Run::Spline {..} | Run::Round).then(|| self.grid_starts.get(|| {
            self.stations.spans.iter().map(|&sp| std::array::from_fn(|k| std::array::from_fn(|i| self.rim(i as f64/16.,station(sp,k)).0))).collect()
        }));
        for (bound,j) in order {
            if bound > worst(&best).min(within) { break }
            let sp = self.stations.spans[j];
            for k in 0..=4 {
                let s = station(sp,k);
                let mut consider = |u: f64,x: V| {
                    let d = distance(x,p);
                    if d < worst(&best) {
                        let at = best.partition_point(|x| x.0 <= d);
                        best.insert(at,(d,[u,s]));
                        best.truncate(starts);
                    }
                };
                // Use the same grid points in the same order, including
                // ties between adjacent pieces and between folded layers.
                if let Some(lines) = lines {
                    let (a,d) = lines[j][k];
                    for i in 0..=16 {
                        let u = i as f64/16.;
                        consider(u,add(a,scale(d,u)));
                    }
                } else if let Some(grid) = grid {
                    for i in 0..=16 { consider(i as f64/16.,grid[j][k][i]); }
                } else {
                    let n = &self.numbers(s);
                    for i in 0..=16 {
                        let u = i as f64/16.;
                        consider(u,self.at(n,u).0);
                    }
                }
            }
        }
        // (every start settled, the nearest kept: a point on a fan's double curve has a foot on each
        // layer at nought, and which of them a search takes is to be the same however it is asked)
        best.iter().map(|&(_,uv)| self.settled(p,uv)).fold(([0.;2],f64::INFINITY),|a,b| if b.1 < a.1 { b } else { a })
    }
    /// `S_uu`, `S_us` and `S_ss`: the first the run's own, the others by a central difference of
    /// `d1` along `s`, as a rail's (`rail`).
    fn second(&self,[u,s]: Uv) -> [V;3] {
        let [a,b] = self.span();
        let h = 1e-5*(b-a);
        let (lo,hi) = if self.ring { (s-h,s+h) } else { ((s-h).max(a),(s+h).min(b)) };
        let ((_,ul,sl),(_,uh,sh)) = (self.d1([u,lo]),self.d1([u,hi]));
        let w = 1./(hi-lo);
        [self.rim(u,s).2,scale(sub(uh,ul),w),scale(sub(sh,sl),w)]
    }
    /// `newton`, and how far its point stands from `p`.
    fn settled(&self,p: V,uv: Uv) -> (Uv,f64) { let uv = self.newton(p,uv); (uv,distance(self.d1(uv).0,p)) }
    /// **The parameters of the wall's point nearest `p`, from `uv`** — Levenberg–Marquardt over the
    /// wall's domain: each step solves `(JᵀJ + μ diag JᵀJ) δ = −Jᵀe`, `J = [Sᵤ Sₛ]`, and is taken
    /// only where it comes nearer `p`, `μ` falling by three where it does and rising fourfold where
    /// it does not; a step leaving the domain is held at its bound and the other parameter stepped
    /// alone along it (projected: the foot on a rim or a rail is that curve's nearest point). A
    /// parameter already at a bound it is pushed past stands there, and the other is stepped alone:
    /// at a corner of the domain, where the two stepped together were each held, the step moved
    /// nothing and the corner was taken for the foot, though the wall came nearer along a rim or a
    /// rail from it — up to 2.5e-3 off a point lying on the hypoid gear's wall (#1041). With
    /// `μ` small it is Gauss–Newton, as quick where the wall is well read; it stops at a foot, the
    /// offset square to both rates to their rounding, or where a step taken moves the parameters by
    /// no more than their rounding.
    ///
    /// A step of Gauss–Newton leaves the wall's curvature out, and comes nearer the foot each time only
    /// by `p`'s distance over the radius it curves by: nine tenths of the way to the centre of
    /// curvature, `STEPS` of them stood 5e-4 of the radius short. A walk not settled by then goes on
    /// with the curvature in the step (`second`), Newton's own, and one that has is what it was.
    ///
    /// (#942 T1d-cube: beside a fan's pinch its two derivatives all but parallel, a full Gauss–Newton
    /// step from beside the foot ran along the direction the wall barely moves in, past a run's end,
    /// and was held on its rim — 1.4e-6 off a point of the fan's double curve lying on the wall, and
    /// 6.6e-7 off a vertex, both stepped together and clamped — and faces' loops broke.)
    ///
    /// (Public for the tests, which ask it from starts of their own.)
    #[doc(hidden)]
    pub fn newton(&self,p: V,uv: Uv) -> Uv {
        let mut foot = self.walked(p,uv);
        for _ in 0..OFF_FOLD {
            // (both ways: the two sheets of a fold leave it together, and which is `p`'s is not
            // to be read at the step)
            let Some(ways) = self.off_fold(p,&foot) else { break };
            let off = |w: &Walked| dot(w.e,w.e);
            let [a,b] = ways.map(|uv| self.walked(p,uv));
            let next = if off(&b) < off(&a) { b } else { a };
            if !(off(&next) < off(&foot)) { break }
            foot = next;
        }
        foot.uv
    }
    /// **The two steps off a fold** (#880): where the wall's two rates run all but together a walk ends
    /// where neither leads nearer `p` though the wall does, bending toward it both ways along the
    /// one direction it all but stands still in. Where the two steps along that direction lead
    /// that the bend, and what is left of the rates, take to `p`; `None` where the rates stand
    /// apart, on `p`, or where the wall bends away.
    fn off_fold(&self,p: V,foot: &Walked) -> Option<[Uv;2]> {
        let (su,ss,e) = (foot.su,foot.ss,foot.e);
        let (a11,a12,a22) = (dot(su,su),dot(su,ss),dot(ss,ss));
        if !(a11 > 0. && a22 > 0.) || a11*a22-a12*a12 > FOLDED*FOLDED*a11*a22 { return None }
        if dot(e,e).sqrt() <= ON_WALL*norm(p) { return None }
        // (the direction of the parameters the wall all but stands still in)
        let (du,ds) = (a22.sqrt(),if a12 > 0. { -a11.sqrt() } else { a11.sqrt() });
        let [suu,sus,sss] = self.second(foot.uv);
        let bend = add(add(scale(suu,du*du),scale(sus,2.*du*ds)),scale(sss,ds*ds));
        // (the bend across the rates' way: what of it runs along them a step of `u` takes back)
        let along = dot(bend,su)/a11;
        let bend = sub(bend,scale(su,along));
        // (where `e + g t + ½ bend t²` stands nought along the bend, `g` what of the rates is left)
        let g = add(scale(su,du),scale(ss,ds));
        let (gap,rate,bb) = (dot(e,bend),dot(g,bend),dot(bend,bend));
        let under = rate*rate-2.*gap*bb;
        if !(under > 0. && bb > 0.) { return None }
        Some([under.sqrt(),-under.sqrt()].map(|r| {
            let t = (r-rate)/bb;
            let u = foot.uv[0]+t*du-0.5*t*t*along;
            [if self.closed { u.rem_euclid(1.) } else { u.clamp(0.,1.) },self.held(foot.uv[1]+t*ds)]
        }))
    }
    /// One walk of `newton`'s, and what the wall is where it ends.
    fn walked(&self,p: V,uv: Uv) -> Walked {
        let [a,b] = self.span();
        let bound = |u: f64| if self.closed { u } else { u.clamp(0.,1.) };
        let mut uv = [bound(uv[0]),self.held(uv[1])];
        let (x,mut su,mut ss) = self.d1(uv);
        let mut e = sub(x,p);
        let mut off = dot(e,e);
        let mut mu = 1e-3;
        'steps: for step in 0..STEPS+CURVED_STEPS {
            if !(off > 0.) { break }
            let (a11,a12,a22) = (dot(su,su),dot(su,ss),dot(ss,ss));
            let (b1,b2) = (dot(su,e),dot(ss,e));
            // (each parameter at a bound the way nearer `p` leads out past: held there)
            let at_u = !self.closed && ((uv[0] <= 0. && b1 >= 0.) || (uv[0] >= 1. && b1 <= 0.));
            let at_s = !self.ring && ((uv[1] <= a && b2 >= 0.) || (uv[1] >= b && b2 <= 0.));
            // (a foot already: `p`'s offset square to both rates, to their rounding, or to the one not
            // held — no step comes nearer, and each refused one is a reading of the wall)
            let level = crate::util::fmath::HALF_READ*crate::util::fmath::HALF_READ*off;
            if (at_u || b1*b1 <= level*a11) && (at_s || b2*b2 <= level*a22) { break }
            if step == STEPS {
                // (on the wall to the rounding of its points: how it curves moves no foot there)
                if off.sqrt() <= ON_WALL*norm(p) { break }
                mu = 1e-3;
            }
            // (still walking after `STEPS`: the wall's curvature towards `p` read into the step)
            let curved = (step >= STEPS).then(|| self.second(uv));
            let [c11,c12,c22] = curved.map_or([0.;3],|q| q.map(|q| dot(q,e)));
            for _ in 0..24 {
                let (h11,a12,h22) = (a11*(1.+mu)+c11,a12+c12,a22*(1.+mu)+c22);
                let det = h11*h22-a12*a12;
                if !(det > 0. && h11 > 0.) { mu *= 4.; continue }
                let (mut du,mut ds) = ((h22*b1-a12*b2)/det,(h11*b2-a12*b1)/det);
                // (and how the wall bends away under the step taken back: where its two rates are all
                // but parallel, beside a fold, a straight step leaves the wall's own way and is refused
                // unless it is short, and the walk crept)
                if let Some([suu,sus,sss]) = curved {
                    let bend = scale(add(add(scale(suu,du*du),scale(sus,2.*du*ds)),scale(sss,ds*ds)),0.5);
                    let (g1,g2) = (dot(su,bend),dot(ss,bend));
                    let (au,az) = ((h22*g1-a12*g2)/det,(h11*g2-a12*g1)/det);
                    if au.abs() <= du.abs() && az.abs() <= ds.abs() { (du,ds) = (du+au,ds+az) }
                }
                let (u_free,s_free) = (uv[0]-du,uv[1]-ds);
                let (u_held,s_held) = (bound(u_free),self.held(s_free));
                let next = match (u_held != u_free,s_held != s_free) {
                    // `s` held at its bound: `u` alone along the rim there
                    _ if at_s => [bound(uv[0]-b1/h11),uv[1]],
                    (false,true) if h11 > 0. => [bound(uv[0]-b1/h11),s_held],
                    // `u` held at its bound: `s` alone along the rail there
                    _ if at_u => [uv[0],self.held(uv[1]-b2/h22)],
                    (true,false) if h22 > 0. => [u_held,self.held(uv[1]-b2/h22)],
                    _ => [u_held,s_held],
                };
                // (a step that moves nothing: a larger `μ` moves less still)
                let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs()/(b-a));
                if !(moved > 0.) { break 'steps }
                let (nx,nsu,nss) = self.d1(next);
                let ne = sub(nx,p);
                if dot(ne,ne) < off {
                    (uv,su,ss,e,off) = (next,nsu,nss,ne,dot(ne,ne));
                    mu = (mu/3.).max(1e-12);
                    // (settled where a step taken moves the parameters by their rounding — not where
                    // a refused one, `μ` grown, moves them little: that one was damped, not done,
                    // and the ball along a spline was cut on a foot left short of its own)
                    if moved < 1e-15 { break 'steps }
                    continue 'steps
                }
                mu *= 4.;
            }
            break
        }
        if self.closed { uv[0] = uv[0].rem_euclid(1.); }
        Walked {uv,su,ss,e}
    }
    /// Near a fold the two rates can be almost parallel. A damped
    /// two-parameter step can stop while still well off the sheet.
    /// Eliminate the line coordinate by orthogonal projection and
    /// refine time alone with the velocity across the ruling.
    pub(crate) fn refine_line(&self,p: V,uv: Uv) -> Uv {
        if !matches!(self.run,Run::Line) { return uv }
        let mut best = uv;
        let mut gap = distance(self.rim(uv[0],uv[1]).0,p);
        let mut t = uv[1];
        for _ in 0..24 {
            if gap <= ON_FOOT*self.size { break }
            let (a,d,_) = self.rim(0.,t);
            let dd = dot(d,d);
            if !(dd > 0.) { break }
            let u = (dot(sub(p,a),d)/dd).clamp(0.,1.);
            let (x,_,v) = self.d1([u,t]);
            let off = distance(x,p);
            if off > gap && t != uv[1] { break }
            if off < gap { best = [u,t]; gap = off }
            let w = if u == 0. || u == 1. { v } else { sub(v,scale(d,dot(v,d)/dd)) };
            let step = dot(sub(p,x),w)/dot(w,w);
            if !step.is_finite() { break }
            let next = self.held(t+step);
            if next == t { break }
            t = next;
        }
        best
    }

    /// The parameter `s` of the rail at `u` nearest `p`.
    pub(crate) fn rail_inverse(&self,u: f64,p: V) -> f64 {
        // A crossing search asks for many feet on the same rail. Keep
        // the station quarters of the two boundary rails in their original
        // order, including ties. Interior rails can have any u, so sample
        // them directly without growing a cache.
        let starts = || self.stations.spans.iter().flat_map(|sp| (0..=4).map(move |j| {
            let s = sp[0]+(sp[1]-sp[0])*j as f64/4.;
            (s,self.run.at1(&self.numbers(s),u).0)
        }));
        let mut best = (f64::INFINITY,0.);
        let consider = |(s,x)| {
            let d = distance(x,p);
            if d < best.0 { best = (d,s); }
        };
        if u == 0. || u == 1. {
            let samples = self.rail_starts[u as usize].get(|| starts().collect());
            samples.iter().copied().for_each(consider);
        } else {
            starts().for_each(consider);
        }
        let [a,b] = self.span();
        let mut s = best.1;
        for _ in 0..20 {
            let (x,d,dd) = self.rail(u,s);
            let e = sub(x,p);
            let h = dot(d,d)+dot(e,dd);
            if !(h > 0.) { break }
            let next = self.held(s-dot(e,d)/h);
            if (next-s).abs() <= 1e-15*(b-a) { s = next; break }
            s = next;
        }
        s
    }
    /// Follow a point known to be on a contact rim from the previous
    /// fraction across. A first-order foot suffices near a zero residual.
    /// A miss is inconclusive and the caller must search the whole rim.
    pub(crate) fn contact_foot(&self,s: f64,p: V,mut u: f64,near: f64) -> Option<f64> {
        let Run::Contact(across) = &self.run else { return None };
        let n = self.numbers(s);
        for _ in 0..8 {
            let (x,d) = across.first(&n,u);
            let delta = sub(p,x);
            let step = dot(d,delta)/dot(d,d);
            let next = (u+step).clamp(0.,1.);
            if (next-u).abs() <= 1e-14 {
                let miss = norm(delta);
                return (miss <= near).then_some(u)
            }
            if !next.is_finite() { return None }
            u = next;
        }
        None
    }

    /// The fraction `u` of the rim at `s` nearest `p`.
    pub(crate) fn rim_inverse(&self,s: f64,p: V) -> f64 {
        let n = &self.numbers(s);
        let mut best = (f64::INFINITY,0.);
        for j in 0..=64 {
            let u = j as f64/64.;
            let x = match &self.run {
                Run::Contact(across) => across.first(n,u).0,
                _ => self.at(n,u).0,
            };
            let d = distance(x,p);
            if d < best.0 { best = (d,u); }
        }
        let mut u = best.1;
        for _ in 0..20 {
            let (x,d,dd) = self.at(n,u);
            let e = sub(x,p);
            let h = dot(d,d)+dot(e,dd);
            if !(h > 0.) { break }
            let next = if self.closed { u-dot(e,d)/h } else { (u-dot(e,d)/h).clamp(0.,1.) };
            if (next-u).abs() <= 1e-15 { u = next; break }
            u = next;
        }
        if self.closed { u.rem_euclid(1.) } else { u }
    }
    /// Each number's range over `[s0, s1]`, never smaller: per piece reaching it, the polynomial's
    /// constant term widened by every other term at the farthest `t` the piece is read at.
    fn ranges(&self,[s0,s1]: [f64;2]) -> Vec<[f64;2]> {
        let (s0,s1) = (s0.min(s1),s0.max(s1));
        let len = self.nodes[0].len();
        let mut out = vec![[f64::INFINITY,f64::NEG_INFINITY];len];
        let st = &self.stations;
        for (j,sp) in st.spans.iter().enumerate() {
            let last = j+1 == st.spans.len();
            if (sp[1] < s0 && !last) || (sp[0] > s1 && j > 0) { continue }
            let (mid,half) = ((sp[0]+sp[1])/2.,(sp[1]-sp[0])/2.);
            let reach = [((s0.max(sp[0]).min(sp[1]))-mid)/half,((s1.min(sp[1]).max(sp[0]))-mid)/half]
                .iter().fold(1f64,|m,t| m.max(t.abs()));
            for q in 0..len {
                let c: [f64;6] = std::array::from_fn(|k| (0..6).map(|i| st.inv[j][k][i]*self.nodes[6*j+i][q]).sum());
                let spread: f64 = (1..6).map(|k| c[k].abs()*reach.dpowi(k as i32)).sum();
                out[q] = [out[q][0].min(c[0]-spread),out[q][1].max(c[0]+spread)];
            }
        }
        out
    }
    /// A box about the wall over `[s0, s1]`, never smaller (`ranges`): a line's ends' boxes, an
    /// arc's centre's widened by its radius vectors' reach, a B-spline's poles' (it keeps within
    /// their hull, its weights being positive).
    pub(crate) fn bounds(&self,span: [f64;2]) -> Box3 {
        let posed = matches!(self.run,Run::Carried(_) | Run::Contact(_));
        let r = if posed { Vec::new() } else { self.ranges(span) };
        let lo = |i: usize| -> V { [r[i][0],r[i+1][0],r[i+2][0]] };
        let hi = |i: usize| -> V { [r[i][1],r[i+1][1],r[i+2][1]] };
        let mut b = EMPTY;
        match self.run {
            Run::Line => for i in [0,3] { include(&mut b,lo(i)); include(&mut b,hi(i)); },
            Run::Round => {
                let reach: V = std::array::from_fn(|k| (3..9).step_by(3).map(|i| r[i+k][0].abs().max(r[i+k][1].abs())).sum());
                b = (sub(lo(0),reach),add(hi(0),reach));
            }
            Run::Spline {..} => for i in (0..r.len()-2).step_by(3) { include(&mut b,lo(i)); include(&mut b,hi(i)); },
            // (a piece at a time, each piece's box kept: `ranges` over a whole turn holds the poses'
            // products of any two instants, and the tapered thread's walls were boxed up to 2.7 m across,
            // #1121)
            Run::Carried(_) | Run::Contact(_) => {
                let spans = &self.stations.spans;
                let ([s0,s1],[a,z]) = ([span[0].min(span[1]),span[0].max(span[1])],self.stations.span());
                for (j,sp) in spans.iter().enumerate() {
                    let (first,last) = (j == 0,j+1 == spans.len());
                    if (sp[1] < s0 && !last) || (sp[0] > s1 && !first) { continue }
                    let past = first && s0 < a || last && s1 > z;
                    widen(&mut b,match self.boxes.get(j) {
                        Some(&kept) if !past => kept,
                        _ => self.posed_piece(j,[if first { s0.min(sp[0]) } else { sp[0] },if last { s1.max(sp[1]) } else { sp[1] }]),
                    })
                }
            }
        }
        b
    }
    /// **A box about piece `j` of a posed run over the stations `[s0, s1]`** (`Run::Carried`,
    /// `Run::Contact`), never smaller and little larger: halved both ways wherever its enclosure
    /// (`posed_cell`) stands out past points read on it (`halved`).
    fn posed_piece(&self,j: usize,[s0,s1]: [f64;2]) -> Box3 {
        let sp = self.stations.spans[j];
        let (mid,half) = ((sp[0]+sp[1])/2.,(sp[1]-sp[0])/2.);
        // (each number's polynomial over the piece, in the piece's own variable)
        let c: Vec<[f64;6]> = (0..self.nodes[0].len()).map(|q| std::array::from_fn(|k|
            (0..6).map(|i| self.stations.inv[j][k][i]*self.nodes[6*j+i][q]).sum())).collect();
        let points = (0..=4).flat_map(|k| {
            let n = self.numbers(s0+(s1-s0)*k as f64/4.);
            (0..=4).map(|i| self.at(&n,i as f64/4.).0).collect::<Vec<_>>()
        });
        halved(points,([(s0-mid)/half,(s1-mid)/half],[0.,1.]),|t,u| self.posed_cell(&c,t,u))
    }
    /// A box about a posed run over `t` of a piece's own variable, its numbers' polynomials `c`, and
    /// the fractions `u` of its section. The section's middle is carried along its path, read as the
    /// one polynomial it is, and only what the section reaches about it is turned in intervals: posed
    /// whole, a millimetre of a wall fifty from the tool's origin was widened by the turn of all
    /// fifty.
    fn posed_cell(&self,c: &[[f64;6]],t: [f64;2],u: [f64;2]) -> Box3 {
        let (m,h) = (0.5*(t[0]+t[1]),0.5*(t[1]-t[0]));
        // (each polynomial in `τ`, `t = m + h τ`)
        const CHOOSE: [[f64;6];6] = [[1.,0.,0.,0.,0.,0.],[1.,1.,0.,0.,0.,0.],[1.,2.,1.,0.,0.,0.],[1.,3.,3.,1.,0.,0.],[1.,4.,6.,4.,1.,0.],[1.,5.,10.,10.,5.,1.]];
        let about: Vec<[f64;6]> = c.iter().map(|c| std::array::from_fn(|k|
            h.dpowi(k as i32)*(k..6).map(|i| CHOOSE[i][k]*c[i]*m.dpowi((i-k) as i32)).sum::<f64>())).collect();
        // (its range over `|τ| ≤ 1`, and what its sums round to)
        let range = |p: &[f64]| -> Iv {
            let (reach,whole) = (p[1..].iter().map(|x| x.abs()).sum::<f64>(),p.iter().map(|x| x.abs()).sum::<f64>());
            let by = reach+64.*f64::EPSILON*whole;
            Iv::new(p[0]-by,p[0]+by)
        };
        // the section in the tool, the pose left out: the run enclosed, and within that its point at
        // the cell's middle carried by its rates over the cell — near where the enclosure alone, its
        // parameters' ranges taken apart, narrows only as the cell does
        let posed = |mut n: Vec<Iv>,by: [f64;9]| { for (x,b) in n.iter_mut().zip(by) { *x = Iv::point(b) } n };
        let own = |of: &dyn Fn(&[f64;6]) -> Iv| posed(about.iter().map(of).collect(),[0.,0.,0.,1.,0.,0.,0.,1.,0.]);
        let rates = posed(about.iter().map(|p| range(&std::array::from_fn::<f64,5,_>(|k| (k+1) as f64*p[k+1]))).collect(),[0.;9]);
        let still = vec![Iv::point(0.);c.len()];
        let over = crate::enclose::run_enclosed(&self.run,&own(&|p| range(p)),&rates,Iv::new(u[0],u[1]));
        let um = 0.5*(u[0]+u[1]);
        let middle = crate::enclose::run_enclosed(&self.run,&own(&|p| Iv::point(p[0])),&still,Iv::point(um)).at;
        let (du,dt) = (Iv::new(u[0],u[1])-Iv::point(um),Iv::new(-1.,1.));
        let at: [Iv;3] = std::array::from_fn(|k| over.at[k].meet(middle[k]+over.d[0][k]*du+over.d[1][k]*dt));
        let x: V = at.map(|a| a.mid());
        // the third axis' polynomial, the first two's product
        let axis = |k: usize| -> [f64;11] {
            let (i,j) = ((k+1)%3,(k+2)%3);
            let mut out = [0.;11];
            for a in 0..6 { for b in 0..6 { out[a+b] += about[3+i][a]*about[6+j][b]-about[3+j][a]*about[6+i][b] } }
            out
        };
        let of: [Iv;3] = std::array::from_fn(|k| {
            let z = axis(k);
            let mut path = z.map(|w| w*x[2]);
            for i in 0..6 { path[i] += about[k][i]+about[3+k][i]*x[0]+about[6+k][i]*x[1] }
            let by = |a: Iv,i: usize| a*(at[i]-Iv::point(x[i]));
            range(&path)+by(range(&about[3+k]),0)+by(range(&about[6+k]),1)+by(range(&z),2)
        });
        (of.map(Iv::lo),of.map(Iv::hi))
    }
    /// A box about the section at one station whose numbers are `n`, over the fractions `u` of it:
    /// halved as a piece is (`halved`), a blend's whole section enclosed at once half a metre wide.
    fn posed_box(&self,n: &[f64],u: [f64;2]) -> Box3 {
        let (at,still): (Vec<Iv>,Vec<Iv>) = n.iter().map(|&x| (Iv::point(x),Iv::point(0.))).unzip();
        halved((0..=8).map(|i| self.at(n,u[0]+(u[1]-u[0])*i as f64/8.).0),([0.;2],u),|_,u| {
            let p = crate::enclose::run_enclosed(&self.run,&at,&still,Iv::new(u[0],u[1])).at;
            (p.map(Iv::lo),p.map(Iv::hi))
        })
    }
    /// A box about the rim at `s` over `[u0, u1]`, never smaller.
    pub(crate) fn rim_bounds(&self,s: f64,[u0,u1]: [f64;2]) -> Box3 {
        let n = &self.numbers(s);
        match self.run {
            Run::Line => hull([u0,u1].map(|u| self.at(n,u).0)),
            Run::Round => {
                let c = v3(n,0);
                let reach: V = std::array::from_fn(|k| n[3+k].dhypot(n[6+k]));
                (sub(c,reach),add(c,reach))
            }
            Run::Spline {..} => hull(self.run.spline(n).poles),
            Run::Carried(_) | Run::Contact(_) => self.posed_box(n,[u0.min(u1),u0.max(u1)]),
        }
    }
    /// Where, strictly inside `span` of parameter `k` (0 for `u`, 1 for `s`), the wall stops being
    /// smooth: a B-spline edge's knots (at the fractions of its run the first station reads them
    /// at), and the pieces' joints.
    pub(crate) fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        if k == 1 { return self.stations.breaks(span) }
        if let Run::Carried(ref c) = self.run {
            // (the curve's own breaks, at the fractions of its run the first station reads them at)
            let n = &self.nodes[0];
            let (t0,t1) = (n[9],n[10]);
            let (lo,hi) = (span[0].min(span[1]),span[0].max(span[1]));
            let mut out: Vec<f64> = c.breaks([t0.min(t1),t0.max(t1)]).into_iter().map(|t| (t-t0)/(t1-t0)).filter(|&u| u > lo && u < hi).collect();
            out.sort_by(f64::total_cmp);
            return out
        }
        let Run::Spline {..} = self.run else { return Vec::new() };
        let n = &self.nodes[0];
        let (t0,t1) = (n[n.len()-2],n[n.len()-1]);
        let (lo,hi) = (span[0].min(span[1]),span[0].max(span[1]));
        let mut out: Vec<f64> = self.run.spline(n).breaks([t0.min(t1),t0.max(t1)]).into_iter()
            .map(|t| (t-t0)/(t1-t0)).filter(|&u| u > lo && u < hi).collect();
        out.sort_by(f64::total_cmp);
        out
    }
    /// The length over which the wall turns appreciably: an arc's least radius, a B-spline's
    /// sixteenth of its poles' spread, and the least radius of curvature of its rails at the nodes.
    pub(crate) fn feature(&self) -> f64 {
        let mut f = f64::INFINITY;
        for n in &self.nodes {
            match self.run {
                Run::Line | Run::Carried(_) | Run::Contact(_) => {}
                Run::Round => f = f.min(norm(v3(n,3))),
                Run::Spline {..} => { let (lo,hi) = hull(self.run.spline(n).poles); f = f.min(distance(lo,hi)/16.) }
            }
        }
        for (j,sp) in self.stations.spans.iter().enumerate() {
            for &s in &self.stations.at[j] {
                let s = s.clamp(sp[0],sp[1]);
                for u in [0.,0.5,1.] {
                    let (_,d,dd) = self.rail(u,s);
                    let k = norm(cross(d,dd));
                    if k > 0. { f = f.min(norm(d).dpowi(3)/k); }
                }
            }
        }
        let [a,b] = self.span();
        let size = distance(self.d1([0.,a]).0,self.d1([1.,b]).0)+distance(self.d1([0.,b]).0,self.d1([1.,a]).0);
        f.min(size.max(f64::MIN_POSITIVE))
    }
    pub(crate) fn moved(&self,m: &Rigid) -> Sheet {
        let nodes = self.nodes.iter().map(|n| {
            let (pts,dirs,_) = self.run.shape(n.len());
            let mut out = n.clone();
            for i in 0..pts { let p = m.point(v3(n,3*i)); out[3*i..3*i+3].copy_from_slice(&p); }
            for i in pts..pts+dirs { let d = m.vector(v3(n,3*i)); out[3*i..3*i+3].copy_from_slice(&d); }
            out
        }).collect();
        Sheet {nodes,..self.clone()}.boxed()
    }
    /// **The wall reflected by the improper motion `m`**: its points and directions the reflection's
    /// at the same `(u, s)`, since a line, a round and a spline are linear in them. Refused where the
    /// run poses a curve or a surface of a tool, whose third axis is the first two's cross product
    /// and so is turned by a reflection.
    pub(crate) fn reflected(&self,m: &Rigid) -> Result<Sheet,KernelError> {
        match self.run {
            Run::Line | Run::Round | Run::Spline {..} => Ok(self.moved(m)),
            Run::Carried(_) | Run::Contact(_) => Err(KernelError::failed(NOT_REFLECTED)),
        }
    }
}

/// What a wall that poses a tool's curve or surface, its rails and its rims answer reflected.
const NOT_REFLECTED: &str = "a swept tool's wall is not reflected yet";

/// **A rail of a wall**: the wall `S(u, s)` read along its interval at the fraction `u` of its
/// edge — a curve the face family makes, held as a definition (`geom::CurveDefinition`, #1083).
#[derive(Clone,Debug,PartialEq)]
pub struct Rail { pub sheet: Arc<Sheet>,pub u: f64 }

/// **A rim of a wall**: the wall's edge at the station `s`, read along `u` over `[0, 1]`.
#[derive(Clone,Debug,PartialEq)]
pub struct Rim { pub sheet: Arc<Sheet>,pub s: f64 }

impl Rail {
    /// A terminal rail of a family of lines may be a single point.
    /// Bound the whole polynomial on every incident station interval.
    pub(crate) fn fixed_at(&self,span: [f64;2],point: V,tol: f64) -> bool {
        if !matches!(self.sheet.run,Run::Line) || !(self.u == 0. || self.u == 1.) { return false }
        let ranges = self.sheet.ranges(span);
        let first = if self.u == 0. { 0 } else { 3 };
        let reach = std::array::from_fn(|i| {
            let [a,b] = ranges[first+i];
            (a-point[i]).abs().max((b-point[i]).abs())
        });
        norm(reach) <= tol
    }


    pub fn curve(sheet: Arc<Sheet>,u: f64) -> Curve { Defined::new(Rail {sheet,u}).into() }
}

impl Rim {
    pub fn curve(sheet: Arc<Sheet>,s: f64) -> Curve { Defined::new(Rim {sheet,s}).into() }
}

impl CurveDefinition for Rail {
    fn kind(&self) -> &'static str { "rail" }
    fn whose(&self) -> &'static str { "a face family's" }
    fn point(&self,t: f64) -> V { self.sheet.run.at1(&self.sheet.numbers(t),self.u).0 }
    fn d1(&self,t: f64) -> (V,V) {
        let (p,_,d) = self.sheet.d1([self.u,t]);
        (p,d)
    }
    fn d2(&self,t: f64) -> (V,V,V) { self.sheet.rail(self.u,t) }
    fn enclose(&self,t: [f64;2]) -> Patch<1> {
        let p = Enclosed::enclose(&*self.sheet,[[self.u,self.u],t]);
        Patch {at:p.at,d:[p.d[1]],proved:p.proved}
    }
    fn domain(&self) -> Option<[f64;2]> { Some(self.sheet.span()) }
    fn period(&self) -> Option<f64> { None }
    fn breaks(&self,ab: [f64;2]) -> Vec<f64> { self.sheet.breaks(1,ab) }
    // within its wall's box over the stretch of stations
    fn bounds(&self,t: [f64;2]) -> Box3 { self.sheet.bounds(t) }
    fn speed(&self) -> f64 {
        let [a,z] = self.sheet.span();
        (0..=64).map(|j| norm(self.sheet.d1([self.u,a+(z-a)*j as f64/64.]).2)).fold(0.,f64::max)
    }
    fn inverse(&self,p: V) -> f64 { self.sheet.rail_inverse(self.u,p) }
    fn moved(&self,m: &Rigid) -> Curve { Rail::curve(Arc::new(self.sheet.moved(m)),self.u) }
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(Rail::curve(Arc::new(self.sheet.reflected(m)?),self.u))
    }
}

impl CurveDefinition for Rim {
    fn kind(&self) -> &'static str { "rim" }
    fn whose(&self) -> &'static str { "a face family's" }
    fn d2(&self,t: f64) -> (V,V,V) { self.sheet.rim(t,self.s) }
    fn enclose(&self,t: [f64;2]) -> Patch<1> {
        let p = Enclosed::enclose(&*self.sheet,[t,[self.s,self.s]]);
        Patch {at:p.at,d:[p.d[0]],proved:p.proved}
    }
    fn domain(&self) -> Option<[f64;2]> { Some([0.,1.]) }
    fn period(&self) -> Option<f64> { self.sheet.period() }
    fn breaks(&self,ab: [f64;2]) -> Vec<f64> { self.sheet.breaks(0,ab) }
    // within its edge's box at the station
    fn bounds(&self,t: [f64;2]) -> Box3 { self.sheet.rim_bounds(self.s,t) }
    fn speed(&self) -> f64 {
        // A straight ruling has the same derivative at every fraction.
        if matches!(self.sheet.run,Run::Line) { return norm(self.sheet.rim(0.,self.s).1) }
        (0..=64).map(|j| norm(self.sheet.rim(j as f64/64.,self.s).1)).fold(0.,f64::max)
    }
    fn inverse(&self,p: V) -> f64 { self.sheet.rim_inverse(self.s,p) }
    fn moved(&self,m: &Rigid) -> Curve { Rim::curve(Arc::new(self.sheet.moved(m)),self.s) }
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(Rim::curve(Arc::new(self.sheet.reflected(m)?),self.s))
    }
}

/// A round edge's numbers as a circle where they are one — its radius vectors as long as each other
/// and square, within `rel` of the radius — its centre, its axis (right-handed from the start
/// toward the quarter turn) and its radius.
pub(crate) fn circle(n: &[f64],rel: f64) -> Option<(V,V,f64)> {
    let (c,r0,r9) = (v3(n,0),v3(n,3),v3(n,6));
    let r = norm(r0);
    (r > 0. && (norm(r9)-r).abs() <= rel*r && dot(r0,r9).abs() <= rel*r*r).then(|| (c,unit(cross(r0,r9)),r))
}

/// A wall of a family as the solid is built from it: its sheet and its name.
#[derive(Clone,Debug)]
pub struct Wall { pub sheet: Arc<Sheet>,pub name: String }

/// **A face family's wall on its own net**: where its edge is a line, or a B-spline run
/// over its whole span (either way round) with its knots and weights fixed, the wall is
/// `Σᵢ Nᵢ(u) Pᵢ(s)` — the edge's own basis along `u`, and each pole `Pᵢ` between a piece's nodes the
/// degree-five polynomial through its six (`Stations`) — so the net along `u` is the edge's knots
/// and weights, its poles in the order the wall walks them, and along `s` each piece's polynomial
/// written in its Bernstein form over the piece and joined to the next with a knot of
/// multiplicity five, where the two take the same node: the surface the kernel reads, written
/// exactly. A tensor product over spline rails (`nurbs/bspline-dome`, a hull lofted through its
/// waterlines) is written so to its rounding, where a net fitted across the rails' knots missed it
/// by 3e-6 mm. Held to the wall at each piece's middle within `EXACT` of the wall's size, else
/// none (and the wall is fitted). None for any other edge, or a spline run over part of its span.
pub(crate) fn own_net(w: &Sheet) -> Option<crate::nurbs::Net> {
    let st = &w.stations;
    let first = w.nodes.first()?;
    let len = first.len();
    // along `u`: the degree, the knots over `[0, 1]`, where each pole's three numbers start in the
    // order `u` walks them, and the weights in that order
    let (du,uknots,at,weights) = match &w.run {
        Run::Line => (1,vec![0.,0.,1.,1.],vec![0,3],None),
        Run::Spline {degree,knots,weights} => {
            let (d,m) = (*degree,(len-2)/3);
            let (t0,t1) = (first[len-2],first[len-1]);
            if w.nodes.iter().any(|n| n[len-2] != t0 || n[len-1] != t1) { return None }
            let (a,b) = (knots[d],knots[knots.len()-1-d]);
            let near = |x: f64,y: f64| (x-y).abs() <= crate::util::part::ROUNDED*(b-a).abs();
            let order: Vec<usize> = if near(t0,a) && near(t1,b) { (0..m).collect() }
                else if near(t0,b) && near(t1,a) { (0..m).rev().collect() } else { return None };
            let reversed = order.first() != Some(&0);
            let ks = if reversed { knots.iter().rev().map(|k| (b-k)/(b-a)).collect() }
                else { knots.iter().map(|k| (k-a)/(b-a)).collect() };
            let ws = weights.as_ref().map(|w| order.iter().map(|&i| w[i]).collect::<Vec<f64>>());
            (d,ks,order.iter().map(|&i| 3*i).collect::<Vec<usize>>(),ws)
        }
        _ => return None,
    };
    // along `s`: each piece's polynomial in its own `t = (s − middle) / half`, then in
    // `x = (t + 1) / 2` over the piece, then its Bernstein coefficients
    const C: [[f64;6];6] = [[1.,0.,0.,0.,0.,0.],[1.,1.,0.,0.,0.,0.],[1.,2.,1.,0.,0.,0.],
        [1.,3.,3.,1.,0.,0.],[1.,4.,6.,4.,1.,0.],[1.,5.,10.,10.,5.,1.]];
    let bernstein = |j: usize,q: usize| -> [f64;6] {
        let inv = st.inverse(j);
        let nodes = &w.nodes[6*j..6*j+6];
        let c: [f64;6] = std::array::from_fn(|k| (0..6).map(|i| inv[k][i]*nodes[i][q]).sum());
        // (2x − 1)ᵏ = Σₘ C(k, m) 2ᵐ (−1)ᵏ⁻ᵐ xᵐ
        let power: [f64;6] = std::array::from_fn(|m| (m..6).map(|k| {
            let sign = if (k-m)%2 == 0 { 1. } else { -1. };
            c[k]*C[k][m]*(1u32<<m) as f64*sign
        }).sum());
        std::array::from_fn(|i| (0..=i).map(|m| C[i][m]/C[5][m]*power[m]).sum())
    };
    let mut vknots = vec![st.spans[0][0];6];
    for sp in &st.spans[..st.spans.len()-1] { vknots.extend([sp[1];5]); }
    vknots.extend([st.spans[st.spans.len()-1][1];6]);
    let poles: Vec<Vec<V>> = at.iter().map(|&i| {
        let mut row: Vec<V> = Vec::with_capacity(5*st.spans.len()+1);
        for j in 0..st.spans.len() {
            let [x,y,z] = [0,1,2].map(|k| bernstein(j,i+k));
            for b in (if j == 0 { 0 } else { 1 })..6 { row.push([x[b],y[b],z[b]]); }
        }
        row
    }).collect();
    let rows = poles[0].len();
    let weights = weights.map(|ws| ws.iter().map(|&w| vec![w;rows]).collect());
    let net = crate::nurbs::Net::of(du,5,uknots,vknots,poles,weights);
    // held to the wall at each piece's middle, along the edge
    let bar = EXACT*w.size().max(1.);
    for sp in &st.spans {
        let s = 0.5*(sp[0]+sp[1]);
        for k in 0..=8 {
            let u = k as f64/8.;
            if distance(net.d1(u,s).0,w.d1([u,s]).0) > bar { return None }
        }
    }
    Some(net)
}

/// What a search for its nearest foot reads of a wall whose edge is a round or a posed curve.
impl Shape<2> for Sheet {
    fn at(&self,uv: Uv) -> (V,[V;2]) { let (x,a,b) = Sheet::d1(self,uv); (x,[a,b]) }
    fn second(&self,uv: Uv) -> [[V;2];2] { let [a,b,c] = Sheet::second(self,uv); [[a,b],[b,c]] }
    fn over(&self,bx: [[f64;2];2]) -> Patch<2> { Enclosed::enclose(self,bx) }
    fn bent(&self,bx: [[f64;2];2]) -> Option<[[crate::enclose::I3;2];2]> { self.second_partials(bx).map(|[a,b,c]| [[a,b],[b,c]]) }
}

impl SurfaceDefinition for Sheet {
    fn kind(&self) -> &'static str { "family" }
    fn d1(&self,uv: Uv) -> (V,V,V) { Sheet::d1(self,uv) }
    fn enclose(&self,over: [[f64;2];2]) -> Patch<2> { Enclosed::enclose(self,over) }
    fn domain(&self) -> [[f64;2];2] { [[0.,1.],self.span()] }
    fn periods(&self) -> [Option<f64>;2] { [self.period(),self.ring_period()] }
    // at its edge's knots, and at the joints of its pieces
    fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> { Sheet::breaks(self,k,span) }
    // by the ranges its numbers keep to over the stations it reaches
    fn bounds(&self,range: [[f64;2];2]) -> Box3 { Sheet::bounds(self,range[1]) }
    fn feature(&self) -> f64 { Sheet::feature(self) }
    fn reach(&self) -> f64 { self.size() }
    fn newton(&self,p: V,hint: Uv) -> Uv { Sheet::newton(self,p,hint) }
    fn inverse(&self,p: V) -> Uv { Sheet::inverse(self,p) }
    fn inverse_cold(&self,p: V) -> Uv { Sheet::inverse_cold(self,p) }
    fn sheet(&self) -> bool { true }
    // past its patch, its exact net run on along its tangents (`own_net`, `geom::run_on_net`):
    // the continuation the wall is cut by once put on its net (`fit::on_nets`), and what a tangent
    // wall beside it carries on as — an arc's wall running on into the plane beside it — so a side
    // read past the patch and a cut made there are one surface. Its own polynomials carried on
    // bend away from it. Within a hair of the patch the wall's own is read, a point on its edge
    // standing on one surface whichever side it is read from; none where it has no such net
    fn side(&self,p: V) -> Option<(f64,V)> {
        let uv = Sheet::inverse(self,p);
        let domain = SurfaceDefinition::domain(self);
        let (q,su,sv) = Sheet::d1(self,uv);
        // (how far past the patch's edge it stands, along the wall's rate out across that edge)
        let past = [su,sv].iter().zip(uv).zip(domain).filter_map(|((&rate,x),[lo,hi])| {
            let out = if x <= lo { -1. } else if x >= hi { 1. } else { return None };
            Some(out*crate::util::space::dot(crate::util::space::sub(p,q),crate::util::space::normalised(rate)?))
        }).fold(0.,f64::max);
        if past <= PAST*self.size { return None }
        let run = self.run_on.get(|| self.net().and_then(|n| crate::geom::run_on_net(n)).map(Arc::new));
        run.as_ref().map(|n| crate::geom::run_on_side(n,p))
    }
    fn moved(&self,m: &Rigid) -> DefinedSurface { DefinedSurface::new(Sheet::moved(self,m)) }
    fn reflected(&self,f: &Frame,m: &Rigid) -> Result<(Surface,bool),KernelError> {
        let wall = Sheet::reflected(self,m)?;
        Ok((Surface::Defined(f.moved(m).rehanded(false).0,DefinedSurface::new(wall)),false))
    }
}
