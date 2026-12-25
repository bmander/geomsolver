//! **Truncated Taylor series in three variables to the third order** (#1121 §1): a number with
//! every partial derivative of it up to the third, read in any `Num` — floats, or outward-rounded
//! intervals. Read in intervals with each variable seeded as its box (`Tay::var`), a formula's
//! every coefficient encloses the matching derivative, over `k!`, over the whole box: each is a fixed
//! rational function of the coefficients before it, so read in intervals it holds every value they
//! take there. What a certificate asks of a function past its value (its gradient over a box, or
//! the gradient of a quantity made of its second derivatives) is read so, with no derivative written
//! by hand.
//!
//! The coefficients are kept by monomial `xⁱ yʲ zᵏ`, `i + j + k ≤ 3`, in graded order; a product
//! sums the 84 pairs whose degrees together reach no further (`PAIRS`), and a reciprocal, a root or
//! a turn of a series is its constant's, carried by the nilpotent rest's powers to the third.
use super::interval::{Iv,Num};
use std::ops::{Add,Div,Mul,Neg,Sub};

/// The monomials, by their exponents, in graded order: the constant, the three linear, the six
/// quadratic, the ten cubic.
pub const MONOMIALS: [[u8;3];20] = [
    [0,0,0],
    [1,0,0],[0,1,0],[0,0,1],
    [2,0,0],[1,1,0],[1,0,1],[0,2,0],[0,1,1],[0,0,2],
    [3,0,0],[2,1,0],[2,0,1],[1,2,0],[1,1,1],[1,0,2],[0,3,0],[0,2,1],[0,1,2],[0,0,3],
];

/// The index of the monomial with exponents `e`, where it is one of `MONOMIALS`.
const fn index(e: [u8;3]) -> usize {
    let mut i = 0;
    while i < 20 {
        let m = MONOMIALS[i];
        if m[0] == e[0] && m[1] == e[1] && m[2] == e[2] { return i }
        i += 1;
    }
    usize::MAX
}

/// Every pair of monomials whose product is one of them, with that product's index.
const PAIRS: [(u8,u8,u8);84] = {
    let mut out = [(0u8,0u8,0u8);84];
    let mut n = 0;
    let mut a = 0;
    while a < 20 {
        let mut b = 0;
        while b < 20 {
            let (x,y) = (MONOMIALS[a],MONOMIALS[b]);
            let e = [x[0]+y[0],x[1]+y[1],x[2]+y[2]];
            if e[0]+e[1]+e[2] <= 3 { out[n] = (a as u8,b as u8,index(e) as u8); n += 1 }
            b += 1;
        }
        a += 1;
    }
    assert!(n == 84);
    out
};

/// **A truncated Taylor series in three variables to the third order** (see the module): `c[i]`
/// the coefficient of `MONOMIALS[i]`, the derivative of that order over the factorials of its
/// exponents.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Tay<T> { pub c: [T;20] }

impl<T: Num> Tay<T> {
    /// The constant `x`.
    pub fn constant(x: T) -> Tay<T> { let mut c = [T::of(0.);20]; c[0] = x; Tay {c} }
    /// Variable `k` (0, 1 or 2) at `x`: `x` and a unit rate along it.
    pub fn var(k: usize,x: T) -> Tay<T> { let mut c = [T::of(0.);20]; c[0] = x; c[1+k] = T::of(1.); Tay {c} }
    /// Its value.
    pub fn value(&self) -> T { self.c[0] }
    /// Its first partial along variable `k`.
    pub fn d(&self,k: usize) -> T { self.c[1+k] }
    /// **Its partial along variable `k`, as a series one order shorter**: each coefficient moved
    /// down along `k` and multiplied by its exponent there; the cubic coefficients, which a third
    /// order cannot carry on, read as nought (the result's own cubic is no derivative of it).
    pub fn partial(&self,k: usize) -> Tay<T> {
        let mut c = [T::of(0.);20];
        for (i,m) in MONOMIALS.iter().enumerate() {
            if m[k] == 0 || m[0]+m[1]+m[2] > 3 { continue }
            let mut e = *m;
            e[k] -= 1;
            let j = index(e);
            if e[0]+e[1]+e[2] < 3 { c[j] = self.c[i].scaled(m[k] as f64) }
        }
        Tay {c}
    }
    /// The series without its constant: nilpotent, its fourth power nought.
    pub fn rest(&self) -> Tay<T> { let mut r = *self; r.c[0] = T::of(0.); r }
    /// `Σ a_k r^k` over `k = 0..=3`, `r` nilpotent, by Horner's rule.
    pub fn series(r: Tay<T>,a: [T;4]) -> Tay<T> {
        let mut out = Tay::constant(a[3]);
        for k in (0..3).rev() { out = out*r; out.c[0] = out.c[0]+a[k] }
        out
    }
}

/// Each monomial's degree, by `MONOMIALS`' order.
const DEGREE: [u8;20] = [0,1,1,1,2,2,2,2,2,2,3,3,3,3,3,3,3,3,3,3];

impl<T: Num> Tay<T> {
    /// **The series to the order `k`**: its coefficients past degree `k` nought.
    pub fn to(self,k: u8) -> Tay<T> {
        Tay {c:std::array::from_fn(|i| if DEGREE[i] <= k { self.c[i] } else { T::of(0.) })}
    }
    /// **The series of `f(x₀ + d)`**, `self` `f`'s at `x₀` and `d` nilpotent (no constants): each
    /// monomial's coefficient times the powers of `d` it names, summed — `f` read along `d`'s own
    /// variables (a map of a box into `f`'s), to the third order.
    pub fn composed(&self,d: [Tay<T>;3]) -> Tay<T> {
        let one = Tay::constant(T::of(1.));
        let powers = d.map(|x| { let x2 = x*x; [one,x,x2,x2*x] });
        let mut out = Tay::constant(T::of(0.));
        for (i,m) in MONOMIALS.iter().enumerate() {
            if self.c[i].nought() { continue }
            let p = powers[0][m[0] as usize]*powers[1][m[1] as usize]*powers[2][m[2] as usize];
            out = out+p*Tay::constant(self.c[i]);
        }
        out
    }
    /// **`self · b` to the order `k`** (`to`): the product's coefficients of degree `k` and less,
    /// which are made of the factors' of no higher degree, with only the pairs reaching them summed —
    /// seven to the first order, twenty-eight to the second, of the 84.
    pub fn times_to(self,b: Tay<T>,k: u8) -> Tay<T> {
        let mut c = [T::of(0.);20];
        let (x,y) = (self.c.map(|v| !v.nought()),b.c.map(|v| !v.nought()));
        for &(i,j,m) in &PAIRS {
            let (i,j,m) = (i as usize,j as usize,m as usize);
            if DEGREE[m] <= k && x[i] && y[j] { c[m] = c[m]+self.c[i]*b.c[j] }
        }
        Tay {c}
    }
}

impl<T: Num> Add for Tay<T> { type Output = Tay<T>; fn add(self,b: Tay<T>) -> Tay<T> { Tay {c:std::array::from_fn(|i| self.c[i]+b.c[i])} } }
impl<T: Num> Sub for Tay<T> { type Output = Tay<T>; fn sub(self,b: Tay<T>) -> Tay<T> { Tay {c:std::array::from_fn(|i| self.c[i]-b.c[i])} } }
impl<T: Num> Neg for Tay<T> { type Output = Tay<T>; fn neg(self) -> Tay<T> { Tay {c:self.c.map(|x| -x)} } }
impl<T: Num> Mul for Tay<T> {
    type Output = Tay<T>;
    fn mul(self,b: Tay<T>) -> Tay<T> {
        let mut c = [T::of(0.);20];
        let (x,y) = (self.c.map(|v| !v.nought()),b.c.map(|v| !v.nought()));
        for &(i,j,k) in &PAIRS {
            let (i,j,k) = (i as usize,j as usize,k as usize);
            if x[i] && y[j] { c[k] = c[k]+self.c[i]*b.c[j] }
        }
        Tay {c}
    }
}
impl<T: Num> Div for Tay<T> {
    type Output = Tay<T>;
    /// `a / b`: `a` times `1/b₀ · Σ (−r/b₀)^k`, `r` the rest of `b`.
    fn div(self,b: Tay<T>) -> Tay<T> {
        let inv = T::of(1.)/b.c[0];
        let r = b.rest()*Tay::constant(inv);
        let one = T::of(1.);
        self*Tay::series(r,[one,-one,one,-one])*Tay::constant(inv)
    }
}

impl<T: Num> Num for Tay<T> {
    fn of(x: f64) -> Tay<T> { Tay::constant(T::of(x)) }
    /// `√b₀ (1 + x/2 − x²/8 + x³/16)`, `x` the rest over `b₀`.
    fn sqrt(self) -> Tay<T> {
        let s = self.c[0].sqrt();
        let x = self.rest()*Tay::constant(T::of(1.)/self.c[0]);
        Tay::series(x,[T::of(1.),T::of(0.5),T::of(-0.125),T::of(0.0625)])*Tay::constant(s)
    }
    /// `sin(θ₀ + r) = sin θ₀ cos r + cos θ₀ sin r`, `cos r = 1 − r²/2`, `sin r = r − r³/6`.
    fn sin_cos(self) -> (Tay<T>,Tay<T>) {
        let (s,c) = self.c[0].sin_cos();
        let r = self.rest();
        let z = T::of(0.);
        let cr = Tay::series(r,[T::of(1.),z,T::of(-0.5),z]);
        let sr = Tay::series(r,[z,T::of(1.),z,T::of(-1.)/T::of(6.)]);
        let (s,c) = (Tay::constant(s),Tay::constant(c));
        (s*cr+c*sr,c*cr-s*sr)
    }
    /// None: a series is no float (code that reads a float where it has one reads it in intervals).
    fn real(self) -> Option<f64> { None }
    /// Its value, as an interval.
    fn iv(self) -> Iv { self.c[0].iv() }
    /// The constant the interval stands for.
    fn from_iv(x: Iv) -> Tay<T> { Tay::constant(T::from_iv(x)) }
    fn scaled(self,k: f64) -> Tay<T> { Tay {c:self.c.map(|x| x.scaled(k))} }
}

/// A vector of series.
pub type Tay3<T> = [Tay<T>;3];

/// `a · b`.
pub fn dot<T: Num>(a: Tay3<T>,b: Tay3<T>) -> Tay<T> { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
/// `a × b`.
pub fn cross<T: Num>(a: Tay3<T>,b: Tay3<T>) -> Tay3<T> { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
/// `a · b` to the order `k` (`Tay::times_to`).
pub fn dot_to<T: Num>(a: Tay3<T>,b: Tay3<T>,k: u8) -> Tay<T> { a[0].times_to(b[0],k)+a[1].times_to(b[1],k)+a[2].times_to(b[2],k) }
/// `a × b` to the order `k` (`Tay::times_to`).
pub fn cross_to<T: Num>(a: Tay3<T>,b: Tay3<T>,k: u8) -> Tay3<T> {
    let m = |p: Tay<T>,q: Tay<T>| p.times_to(q,k);
    [m(a[1],b[2])-m(a[2],b[1]),m(a[2],b[0])-m(a[0],b[2]),m(a[0],b[1])-m(a[1],b[0])]
}
/// The constant vector `x`.
pub fn constant3<T: Num>(x: [f64;3]) -> Tay3<T> { x.map(|v| Tay::constant(T::of(v))) }
