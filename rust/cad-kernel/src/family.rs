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
use super::geom::{diagonal,hull,include,widen,BSpline,Box3,Curve,CurveDefinition,Defined,DefinedSurface,Frame,Rigid,
    Surface,SurfaceDefinition,Uv,V,EMPTY,NEAR};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::sync::Arc;

/// How near its point a warm foot held at the domain's bound stands to be believed there, as a part
/// of the wall's size (`Sheet::inverse`): on the point itself, to the rounding of its reading.
const ON_FOOT: f64 = 1e-10;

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
}

impl Run {
    /// How many of an edge's `len` numbers are points, directions and plain numbers, in that order.
    pub fn shape(&self,len: usize) -> (usize,usize,usize) {
        match self { Run::Line => (2,0,0),Run::Round => (1,2,1),Run::Spline {..} => ((len-2)/3,0,2) }
    }
    /// The kind, as a recipe spells it.
    pub(crate) fn kind(&self) -> &'static str { match self { Run::Line => "line",Run::Round => "round",Run::Spline {..} => "spline" } }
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
        }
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
    /// Per piece, each number's coefficients in the piece's own variable, enclosed (`coefficients`).
    pub(crate) coefficients: crate::util::kept::Kept<Vec<Vec<[crate::util::interval::Iv;6]>>>,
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

impl Sheet {
    pub fn new(run: Run,stations: Arc<Stations>,nodes: Vec<Vec<f64>>,closed: bool) -> Result<Sheet,KernelError> {
        let len = nodes.first().map_or(0,Vec::len);
        let ok = match &run {
            Run::Line => len == 6,
            Run::Round => len == 10,
            Run::Spline {degree,knots,weights} => len >= 8 && (len-2)%3 == 0 && knots.len() == (len-2)/3+degree+1
                && weights.as_ref().is_none_or(|w| w.len() == (len-2)/3 && w.iter().all(|&w| w.is_finite() && w > 0.)),
        };
        if !ok || nodes.len() != 6*stations.spans.len() || nodes.iter().any(|n| n.len() != len || n.iter().any(|x| !x.is_finite())) {
            return Err(KernelError::failed(format!("a face family's {} wall has numbers of the wrong count",run.kind())))
        }
        Ok(Sheet {run,stations,nodes,closed,boxes:Vec::new(),size:0.,ring:false,layered:false,coefficients:Default::default()}.boxed())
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
    /// The edge with numbers `n` at the fraction `u` of its run: the point, `∂/∂u` and `∂²/∂u²`.
    pub(crate) fn at(&self,n: &[f64],u: f64) -> (V,V,V) { self.run.at(n,u) }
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
        }
    }
    /// The wall over the pieces `js` alone, read over `stations` (`Stations::band`'s of them).
    pub(crate) fn band(&self,stations: Arc<Stations>,js: std::ops::Range<usize>) -> Sheet {
        let nodes = self.nodes[6*js.start..6*js.end].to_vec();
        Sheet {run:self.run.clone(),stations,nodes,closed:self.closed,boxes:Vec::new(),size:0.,ring:false,layered:false,coefficients:Default::default()}.boxed()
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
        let [n,dn] = self.read(s,true);
        let (x,xu,_) = self.at(&n,u);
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
    pub(crate) fn rim(&self,u: f64,s: f64) -> (V,V,V) { self.at(&self.numbers(s),u) }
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
        let key = self as *const Sheet as usize;
        // (a layered wall's last foot trusted only where it settles on `p` itself, its search from
        // the nearest four of the grid; any other's where it settles near `p`, from the nearest one)
        let (on,starts) = if self.layered { (crate::util::fmath::HALF_READ*self.size,4) } else { (NEAR*self.size,1) };
        let last = if warmed { crate::util::warm::get(crate::util::warm::Kind::Wall,key) } else { None };
        let warm = last.map(|f| self.settled(p,f));
        // (a warm foot held at the domain's bound — on a rim, or on a rail beside a fold, where the
        // two rates all but run together — believed only where it stands on `p`: kept within `NEAR`
        // of the wall's size, one settled on a fold's rail read a point of the patch 1.3e-3 off it,
        // and a march across the patch ended there, the helical rack of 14 teeth)
        let (uv,_) = match warm {
            Some((uv,d)) if d <= on && (self.layered || d <= ON_FOOT*self.size || self.inside(uv)) => (uv,d),
            _ => {
                let found = self.searched(p,warm.map_or(f64::INFINITY,|w| w.1),starts);
                match warm { Some(w) if w.1 < found.1 => w,_ => found }
            }
        };
        if warmed { crate::util::warm::put(crate::util::warm::Kind::Wall,key,uv) }
        uv
    }
    /// Whether `uv` stands inside the wall's domain, held at none of its bounds (a ring's interval and
    /// a closed run have none).
    fn inside(&self,[u,s]: Uv) -> bool {
        let [a,b] = self.span();
        (self.closed || (u > 0. && u < 1.)) && (self.ring || (s > a && s < b))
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
        for (bound,j) in order {
            if bound > worst(&best).min(within) { break }
            let sp = self.stations.spans[j];
            for k in 0..=4 {
                let s = sp[0]+(sp[1]-sp[0])*k as f64/4.;
                let n = &self.numbers(s);
                for i in 0..=16 {
                    let u = i as f64/16.;
                    let d = distance(self.at(n,u).0,p);
                    if d < worst(&best) {
                        let at = best.partition_point(|x| x.0 <= d);
                        best.insert(at,(d,[u,s]));
                        best.truncate(starts);
                    }
                }
            }
        }
        // (every start settled, the nearest kept: a point on a fan's double curve has a foot on each
        // layer at nought, and which of them a search takes is to be the same however it is asked)
        best.iter().map(|&(_,uv)| self.settled(p,uv)).fold(([0.;2],f64::INFINITY),|a,b| if b.1 < a.1 { b } else { a })
    }
    /// `newton`, and how far its point stands from `p`.
    fn settled(&self,p: V,uv: Uv) -> (Uv,f64) { let uv = self.newton(p,uv); (uv,distance(self.d1(uv).0,p)) }
    /// **The parameters of the wall's point nearest `p`, from `uv`** — Levenberg–Marquardt over the
    /// wall's domain: each step solves `(JᵀJ + μ diag JᵀJ) δ = −Jᵀe`, `J = [Sᵤ Sₛ]`, and is taken
    /// only where it comes nearer `p`, `μ` falling by three where it does and rising fourfold where
    /// it does not; a step leaving the domain is held at its bound and the other parameter stepped
    /// alone along it (projected: the foot on a rim or a rail is that curve's nearest point). With
    /// `μ` small it is Gauss–Newton, as quick where the wall is well read; it stops at a foot, the
    /// offset square to both rates to their rounding, or where a step taken moves the parameters by
    /// no more than their rounding.
    ///
    /// (#942 T1d-cube: beside a fan's pinch its two derivatives all but parallel, a full Gauss–Newton
    /// step from beside the foot ran along the direction the wall barely moves in, past a run's end,
    /// and was held on its rim — 1.4e-6 off a point of the fan's double curve lying on the wall, and
    /// 6.6e-7 off a vertex, both stepped together and clamped — and faces' loops broke.)
    pub(crate) fn newton(&self,p: V,uv: Uv) -> Uv {
        let [a,b] = self.span();
        let bound = |u: f64| if self.closed { u } else { u.clamp(0.,1.) };
        let mut uv = [bound(uv[0]),self.held(uv[1])];
        let (x,mut su,mut ss) = self.d1(uv);
        let mut e = sub(x,p);
        let mut off = dot(e,e);
        let mut mu = 1e-3;
        'steps: for _ in 0..60 {
            if !(off > 0.) { break }
            let (a11,a12,a22) = (dot(su,su),dot(su,ss),dot(ss,ss));
            let (b1,b2) = (dot(su,e),dot(ss,e));
            // (a foot already: `p`'s offset square to both rates, to their rounding — no step comes
            // nearer, and each refused one is a reading of the wall)
            let level = crate::util::fmath::HALF_READ*crate::util::fmath::HALF_READ*off;
            if b1*b1 <= level*a11 && b2*b2 <= level*a22 { break }
            for _ in 0..24 {
                let (h11,h22) = (a11*(1.+mu),a22*(1.+mu));
                let det = h11*h22-a12*a12;
                if !(det > 0.) { mu *= 4.; continue }
                let (du,ds) = ((h22*b1-a12*b2)/det,(h11*b2-a12*b1)/det);
                let (u_free,s_free) = (uv[0]-du,uv[1]-ds);
                let (u_held,s_held) = (bound(u_free),self.held(s_free));
                let next = match (u_held != u_free,s_held != s_free) {
                    // `s` held at its bound: `u` alone along the rim there
                    (false,true) if h11 > 0. => [bound(uv[0]-b1/h11),s_held],
                    // `u` held at its bound: `s` alone along the rail there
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
        uv
    }
    /// The parameter `s` of the rail at `u` nearest `p`.
    pub(crate) fn rail_inverse(&self,u: f64,p: V) -> f64 {
        let mut best = (f64::INFINITY,0.);
        for sp in &self.stations.spans {
            for j in 0..=4 {
                let s = sp[0]+(sp[1]-sp[0])*j as f64/4.;
                let d = distance(self.d1([u,s]).0,p);
                if d < best.0 { best = (d,s); }
            }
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
    /// The fraction `u` of the rim at `s` nearest `p`.
    pub(crate) fn rim_inverse(&self,s: f64,p: V) -> f64 {
        let n = &self.numbers(s);
        let mut best = (f64::INFINITY,0.);
        for j in 0..=64 {
            let u = j as f64/64.;
            let d = distance(self.at(n,u).0,p);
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
        let r = self.ranges(span);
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
        }
        b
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
        }
    }
    /// Where, strictly inside `span` of parameter `k` (0 for `u`, 1 for `s`), the wall stops being
    /// smooth: a B-spline edge's knots (at the fractions of its run the first station reads them
    /// at), and the pieces' joints.
    pub(crate) fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        if k == 1 { return self.stations.breaks(span) }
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
                Run::Line => {}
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
}

/// **A rail of a wall**: the wall `S(u, s)` read along its interval at the fraction `u` of its
/// edge — a curve the face family makes, held as a definition (`geom::CurveDefinition`, #1083).
#[derive(Clone,Debug,PartialEq)]
pub struct Rail { pub sheet: Arc<Sheet>,pub u: f64 }

/// **A rim of a wall**: the wall's edge at the station `s`, read along `u` over `[0, 1]`.
#[derive(Clone,Debug,PartialEq)]
pub struct Rim { pub sheet: Arc<Sheet>,pub s: f64 }

impl Rail {
    pub fn curve(sheet: Arc<Sheet>,u: f64) -> Curve { Defined::new(Rail {sheet,u}).into() }
}

impl Rim {
    pub fn curve(sheet: Arc<Sheet>,s: f64) -> Curve { Defined::new(Rim {sheet,s}).into() }
}

impl CurveDefinition for Rail {
    fn kind(&self) -> &'static str { "rail" }
    fn whose(&self) -> &'static str { "a face family's" }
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
    fn reflected(&self,_m: &Rigid) -> Result<Curve,KernelError> {
        Err(KernelError::failed(crate::blend::EDGE_NOT_REFLECTED))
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
    fn speed(&self) -> f64 { (0..=64).map(|j| norm(self.sheet.rim(j as f64/64.,self.s).1)).fold(0.,f64::max) }
    fn inverse(&self,p: V) -> f64 { self.sheet.rim_inverse(self.s,p) }
    fn moved(&self,m: &Rigid) -> Curve { Rim::curve(Arc::new(self.sheet.moved(m)),self.s) }
    fn reflected(&self,_m: &Rigid) -> Result<Curve,KernelError> {
        Err(KernelError::failed(crate::blend::EDGE_NOT_REFLECTED))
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
    fn moved(&self,m: &Rigid) -> DefinedSurface { DefinedSurface::new(Sheet::moved(self,m)) }
    fn reflected(&self,_f: &Frame,_m: &Rigid) -> Result<(Surface,bool),KernelError> {
        Err(KernelError::failed(crate::blend::NOT_REFLECTED))
    }
}
