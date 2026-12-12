//! **Taylor models in three variables** (#1121 §1): a function over a box enclosed as a quadratic in
//! the box's own coordinates `(x, y, z) ∈ [−1, 1]³` with float coefficients, and a radius holding the
//! rest — the terms of higher order a product drops, each coefficient's rounding, and an elementary
//! function's remainder by Lagrange's form. For every point of the box the function lies within the
//! radius of the quadratic there.
//!
//! **Why** (`jets`' series read in intervals): an interval forgets which point of the box each of its
//! numbers came from, so a formula whose terms nearly cancel — a fold's second rate, made of products
//! of a surface's partials and a motion's twist — is enclosed within a constant times the box's width
//! that can be thousands of times the quantity. A model keeps the dependence on the box to second
//! order in exact float coefficients: what cancels, cancels, and the radius is of the third order in
//! the width. A model is a `Num`, so a series (`util::taylor`) reads its derivatives in models.
//!
//! **Why three** (`swept::fold`): a quantity known only within a reach — a root enclosed by Newton's
//! step — is not a radius on its model but a coordinate of its own, `m + ρ z`. A radius is a number
//! forgotten at every step it passes through (de Boor's rule divides it by each knot span, and the
//! steps after multiply what is left), where a coordinate is carried, and what of it cancels,
//! cancels.
//!
//! Every operation is rigorous: each float coefficient's rounding is bounded by `ROUNDING` times the
//! sum of the magnitudes it was made of and added to the radius, the radius itself grown outward. A
//! model that left its domain (a reciprocal of one holding nought, a root of one reaching below it)
//! is `ANY`: an infinite radius, holding every number.
use super::interval::{Iv,Num};
use std::ops::{Add,Div,Mul,Neg,Sub};

/// How many monomials: `1, x, y, z, x², xy, xz, y², yz, z²`.
const N: usize = 10;
/// The product of two monomials of degree one at most, by their indices: the monomial's index.
const PRODUCT: [[usize;4];4] = [[0,1,2,3],[1,4,5,6],[2,5,7,8],[3,6,8,9]];
/// The squares' indices.
const SQUARES: [usize;3] = [4,7,9];
/// What a float coefficient's rounding is bounded by, as a part of the magnitudes it sums (a few
/// units in the last place, generous: no sum here has more than a dozen terms).
const ROUNDING: f64 = 16.*f64::EPSILON;

/// **A Taylor model** (see the module): the quadratic's coefficients by the monomials `1, x, y, z, x², xy, xz, y², yz, z²`, and the
/// radius about it.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Model { pub c: [f64;N],pub r: f64 }

/// `x` grown outward past its own rounding.
fn up(x: f64) -> f64 { x*(1.+4.*f64::EPSILON)+f64::MIN_POSITIVE }

impl Model {
    /// Every number: what a model past its domain holds.
    pub const ANY: Model = Model {c:[0.;N],r:f64::INFINITY};
    /// The constant `x`.
    pub fn constant(x: f64) -> Model { let mut c = [0.;N]; c[0] = x; Model {c,r:0.} }
    /// **Coordinate `k` (0, 1 or 2) of the box, over `[m − h, m + h]`**: `m + h x_k`.
    pub fn var(k: usize,m: f64,h: f64) -> Model { let mut c = [0.;N]; c[0] = m; c[1+k] = h; Model {c,r:0.} }
    /// Whether it holds something less than everything.
    pub fn bounded(&self) -> bool { self.r.is_finite() && self.c.iter().all(|c| c.is_finite()) }
    /// **The least and greatest its quadratic takes over the box, outward**: the constant, each
    /// linear and cross term's magnitude either way, each square's coefficient one way.
    fn range_poly(&self) -> [f64;2] {
        let c = &self.c;
        let spread: f64 = (1..N).filter(|k| !SQUARES.contains(k)).map(|k| c[k].abs()).sum();
        let (mut lo,mut hi) = (c[0]-spread,c[0]+spread);
        for k in SQUARES { if c[k] < 0. { lo += c[k] } else { hi += c[k] } }
        let slack = up(ROUNDING*(c[0].abs()+spread+SQUARES.iter().map(|&k| c[k].abs()).sum::<f64>()));
        [lo-slack,hi+slack]
    }
    /// The most magnitude its quadratic takes over the box.
    fn most(&self) -> f64 { let [lo,hi] = self.range_poly(); up(lo.abs().max(hi.abs())) }
    /// **What it holds over the box**: its quadratic's range, widened by the radius.
    pub fn range(&self) -> Iv {
        if !self.bounded() { return Iv::ANY }
        let [lo,hi] = self.range_poly();
        Iv::new(lo-up(self.r),hi+up(self.r))
    }
    /// **What it holds at the point `x` of the box** (`x ∈ [−1, 1]³`): its quadratic there, within
    /// the radius and the reading's rounding.
    pub fn at(&self,x: [f64;3]) -> Iv {
        if !self.bounded() { return Iv::ANY }
        let [p,q,w] = x;
        let m = [1.,p,q,w,p*p,p*q,p*w,q*q,q*w,w*w];
        let v: f64 = (0..N).map(|i| self.c[i]*m[i]).sum();
        let size: f64 = (0..N).map(|i| (self.c[i]*m[i]).abs()).sum();
        let r = up(self.r+ROUNDING*size);
        Iv::new(v-r,v+r)
    }
    /// The model with its constant set aside: what an elementary function is expanded in.
    fn rest(&self) -> Model { let mut m = *self; m.c[0] = 0.; m }
    /// **`f(self)` by its expansion about the constant `c`**: `f(c) + f′(c) y + f″(c)/2 y²` in `y =
    /// self − c`, the three coefficients `a` enclosed at `c` (their middles taken, their widths into
    /// the radius), and the remainder `f‴(ξ)/6 y³` over every `ξ` between `c` and `c + y`, `third`
    /// the enclosure of `f‴/6` over that stretch.
    fn composed(&self,a: [Iv;3],third: &dyn Fn(Iv) -> Iv) -> Model {
        if !self.bounded() { return Model::ANY }
        let y = self.rest();
        let ry = y.range();
        let x = Iv::point(self.c[0])+Iv::new(ry.lo().min(0.),ry.hi().max(0.));
        let remainder = third(x)*ry.square()*ry;
        let y2 = y*y;
        let mut out = Model::constant(a[0].mid())+y.scaled(a[1].mid())+y2.scaled(a[2].mid());
        let (m1,m2) = (ry.mag(),ry.square().mag());
        let width = |i: Iv| 0.5*(i.hi()-i.lo());
        out.r = up(out.r+width(a[0])+width(a[1])*m1+width(a[2])*m2+remainder.mag());
        if a.iter().any(|i| i.bounds().is_none()) || !out.r.is_finite() { return Model::ANY }
        out
    }
    /// `1 / self`, by `composed`: none where it may hold nought.
    fn recip(&self) -> Model {
        let c = Iv::point(self.c[0]);
        let one = Iv::point(1.);
        self.composed([one/c,-(one/c.square()),one/(c.square()*c)],&|x| -(one/(x.square().square())))
    }
    /// Its product by the float `k`.
    pub fn times(&self,k: f64) -> Model {
        // (nought times anything finite, or anything bounded times nought, is nought exactly: kept
        // so, a series' nought coefficients skipped as such, `Num::nought`)
        if (self.nought() && k.is_finite()) || (k == 0. && self.bounded()) { return Model::constant(0.) }
        let c = self.c.map(|c| c*k);
        let size: f64 = c.iter().map(|c| c.abs()).sum();
        Model {c,r:up(self.r*k.abs()+ROUNDING*size)}
    }
}

impl Add for Model {
    type Output = Model;
    fn add(self,b: Model) -> Model {
        if b.nought() { return self }
        if self.nought() { return b }
        if !(self.bounded() && b.bounded()) { return Model::ANY }
        let c: [f64;N] = std::array::from_fn(|i| self.c[i]+b.c[i]);
        let size: f64 = (0..N).map(|i| self.c[i].abs()+b.c[i].abs()).sum();
        Model {c,r:up(self.r+b.r+ROUNDING*size)}
    }
}
impl Sub for Model { type Output = Model; fn sub(self,b: Model) -> Model { self+(-b) } }
impl Neg for Model { type Output = Model; fn neg(self) -> Model { Model {c:self.c.map(|c| -c),r:self.r} } }
impl Mul for Model {
    type Output = Model;
    /// The quadratic's product, its terms past the second order bounded by their coefficients'
    /// magnitudes (every monomial is within one over the box) into the radius, with each factor's
    /// magnitude times the other's radius.
    fn mul(self,b: Model) -> Model {
        if !(self.bounded() && b.bounded()) { return Model::ANY }
        if self.nought() || b.nought() { return Model::constant(0.) }
        let (x,y) = (&self.c,&b.c);
        let mut c = [0.;N];
        for k in 0..N { c[k] = x[0]*y[k] }
        for i in 1..N { c[i] += x[i]*y[0] }
        for i in 1..4 { for j in 1..4 { c[PRODUCT[i][j]] += x[i]*y[j] } }
        // (the products past the second order by their magnitudes' sums by degree: every monomial
        // is within one over the box; each coefficient's rounding within the magnitudes of all)
        let sums = |m: &[f64;N]| { let a = |r: std::ops::Range<usize>| m[r].iter().map(|v| v.abs()).sum::<f64>(); (m[0].abs(),a(1..4),a(4..N)) };
        let ((x0,x1,x2),(y0,y1,y2)) = (sums(x),sums(y));
        let high = x1*y2+x2*y1+x2*y2;
        let size = (x0+x1+x2)*(y0+y1+y2);
        let carried = |m: &Model,r: f64| if r == 0. { 0. } else { m.most()*r };
        let r = high+carried(&self,b.r)+carried(&b,self.r)+self.r*b.r+ROUNDING*size;
        Model {c,r:up(r)}
    }
}
impl Div for Model { type Output = Model; fn div(self,b: Model) -> Model { self*b.recip() } }

impl Num for Model {
    fn of(x: f64) -> Model { Model::constant(x) }
    /// `√c (…)` by `composed`: none where it may reach below nought.
    fn sqrt(self) -> Model {
        let c = Iv::point(self.c[0]);
        let (s,one) = (c.sqrt(),Iv::point(1.));
        self.composed([s,(one/s).times(0.5),-(one/(c*s)).times(0.125)],&|x| (one/(x.square()*x.sqrt())).times(1./16.))
    }
    /// Sine and cosine by `composed`, each remainder the other's enclosure over the stretch over six.
    fn sin_cos(self) -> (Model,Model) {
        let (s,c) = Iv::point(self.c[0]).sin_cos();
        let sin = self.composed([s,c,-s.times(0.5)],&|x| -x.sin_cos().1.times(1./6.));
        let cos = self.composed([c,-s,-c.times(0.5)],&|x| x.sin_cos().0.times(1./6.));
        (sin,cos)
    }
    fn real(self) -> Option<f64> { None }
    fn iv(self) -> Iv { self.range() }
    fn nought(&self) -> bool { self.r == 0. && self.c.iter().all(|&c| c == 0.) }
    fn scaled(self,k: f64) -> Model { self.times(k) }
    /// An interval as a model: its middle, its half-width the radius.
    fn from_iv(x: Iv) -> Model {
        match x.bounds() {
            Some([lo,hi]) => { let m = 0.5*(lo+hi); Model {r:up((hi-m).max(m-lo)),..Model::constant(m)} }
            None => Model::ANY,
        }
    }
}
