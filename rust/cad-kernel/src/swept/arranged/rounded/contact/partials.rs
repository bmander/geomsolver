//! Numbers with their partials along a patch's two parameters, to the order a reading asks: a
//! contact patch's equations written once and read as a point, its rates or its second rates, over
//! floats or intervals. The cubic Taylor series the kernel's jets are read in costs some fifty
//! times a rate.
use super::*;
use crate::trajectory::Screw;
use crate::util::interval::{Iv, Num};
use std::ops::{Add, Div, Mul, Neg, Sub};

/// A number whose arc tangent is read too.
pub(super) trait Angle: Num {
    fn angle(self) -> Self;
}
impl Angle for f64 {
    fn angle(self) -> f64 {
        crate::util::fmath::atan(self)
    }
}
impl Angle for Iv {
    fn angle(self) -> Iv {
        let f = crate::util::fmath::atan;
        Iv::new(f(self.lo()) - 2e-15, f(self.hi()) + 2e-15)
    }
}

/// A value and its first partials.
#[derive(Clone, Copy)]
pub(super) struct First<T> {
    pub v: T,
    pub d: [T; 2],
}
/// A value, its first partials and its second: along the first parameter, both, and the second.
#[derive(Clone, Copy)]
pub(super) struct Second<T> {
    pub v: T,
    pub d: [T; 2],
    pub dd: [T; 3],
}
/// The two parameters each second partial is along.
const PAIRS: [[usize; 2]; 3] = [[0, 0], [0, 1], [1, 1]];

fn each<T: Copy, const N: usize>(f: impl Fn(usize) -> T) -> [T; N] {
    std::array::from_fn(f)
}

impl<T: Num> First<T> {
    /// The parameter `k` at `x`.
    pub fn var(k: usize, x: T) -> Self {
        First { v: x, d: each(|i| T::of(if i == k { 1. } else { 0. })) }
    }
    /// `f` of it, by `f`'s value and rate there.
    fn of_it(self, v: T, f: T) -> Self {
        First { v, d: self.d.map(|x| f * x) }
    }
}
impl<T: Num> Second<T> {
    /// The parameter `k` at `x`.
    pub fn var(k: usize, x: T) -> Self {
        Second { v: x, d: First::var(k, x).d, dd: [T::of(0.); 3] }
    }
    /// `f` of it, by `f`'s value and two rates there.
    fn of_it(self, v: T, f: T, ff: T) -> Self {
        let d = self.d;
        Second { v, d: d.map(|x| f * x), dd: each(|i| f * self.dd[i] + ff * (d[PAIRS[i][0]] * d[PAIRS[i][1]])) }
    }
}

macro_rules! by_parts {
    ($t:ident, $($part:ident),*) => {
        impl<T: Num> Add for $t<T> {
            type Output = Self;
            fn add(self, x: Self) -> Self {
                $t { v: self.v + x.v, $($part: each(|i| self.$part[i] + x.$part[i])),* }
            }
        }
        impl<T: Num> Sub for $t<T> {
            type Output = Self;
            fn sub(self, x: Self) -> Self {
                $t { v: self.v - x.v, $($part: each(|i| self.$part[i] - x.$part[i])),* }
            }
        }
        impl<T: Num> Neg for $t<T> {
            type Output = Self;
            fn neg(self) -> Self {
                $t { v: -self.v, $($part: self.$part.map(|x| -x)),* }
            }
        }
    };
}
by_parts!(First, d);
by_parts!(Second, d, dd);

impl<T: Num> Mul for First<T> {
    type Output = Self;
    fn mul(self, x: Self) -> Self {
        First { v: self.v * x.v, d: each(|i| self.v * x.d[i] + self.d[i] * x.v) }
    }
}
impl<T: Num> Div for First<T> {
    type Output = Self;
    fn div(self, x: Self) -> Self {
        let v = self.v / x.v;
        First { v, d: each(|i| (self.d[i] - v * x.d[i]) / x.v) }
    }
}
impl<T: Num> Mul for Second<T> {
    type Output = Self;
    fn mul(self, x: Self) -> Self {
        Second {
            v: self.v * x.v,
            d: each(|i| self.v * x.d[i] + self.d[i] * x.v),
            dd: each(|i| {
                let [a, b] = PAIRS[i];
                self.v * x.dd[i] + self.dd[i] * x.v + (self.d[a] * x.d[b] + self.d[b] * x.d[a])
            }),
        }
    }
}
impl<T: Num> Div for Second<T> {
    type Output = Self;
    fn div(self, x: Self) -> Self {
        let v = self.v / x.v;
        let d: [T; 2] = each(|i| (self.d[i] - v * x.d[i]) / x.v);
        let dd = each(|i| {
            let [a, b] = PAIRS[i];
            (self.dd[i] - v * x.dd[i] - (d[a] * x.d[b] + d[b] * x.d[a])) / x.v
        });
        Second { v, d, dd }
    }
}

impl<T: Num> Num for First<T> {
    fn of(x: f64) -> Self {
        First { v: T::of(x), d: [T::of(0.); 2] }
    }
    fn sqrt(self) -> Self {
        let v = self.v.sqrt();
        self.of_it(v, T::of(0.5) / v)
    }
    fn sin_cos(self) -> (Self, Self) {
        let (s, c) = self.v.sin_cos();
        (self.of_it(s, c), self.of_it(c, -s))
    }
    fn real(self) -> Option<f64> {
        self.v.real()
    }
    fn iv(self) -> Iv {
        self.v.iv()
    }
    fn from_iv(x: Iv) -> Self {
        First { v: T::from_iv(x), d: [T::of(0.); 2] }
    }
    fn scaled(self, k: f64) -> Self {
        First { v: self.v.scaled(k), d: self.d.map(|x| x.scaled(k)) }
    }
}
impl<T: Num> Num for Second<T> {
    fn of(x: f64) -> Self {
        Second { v: T::of(x), d: [T::of(0.); 2], dd: [T::of(0.); 3] }
    }
    fn sqrt(self) -> Self {
        let v = self.v.sqrt();
        let f = T::of(0.5) / v;
        self.of_it(v, f, -(f / self.v).scaled(0.5))
    }
    fn sin_cos(self) -> (Self, Self) {
        let (s, c) = self.v.sin_cos();
        (self.of_it(s, c, -s), self.of_it(c, -s, -c))
    }
    fn real(self) -> Option<f64> {
        self.v.real()
    }
    fn iv(self) -> Iv {
        self.v.iv()
    }
    fn from_iv(x: Iv) -> Self {
        Second { v: T::from_iv(x), d: [T::of(0.); 2], dd: [T::of(0.); 3] }
    }
    fn scaled(self, k: f64) -> Self {
        Second { v: self.v.scaled(k), d: self.d.map(|x| x.scaled(k)), dd: self.dd.map(|x| x.scaled(k)) }
    }
}
impl<T: Angle> Angle for First<T> {
    fn angle(self) -> Self {
        self.of_it(self.v.angle(), T::of(1.) / (T::of(1.) + self.v * self.v))
    }
}
impl<T: Angle> Angle for Second<T> {
    fn angle(self) -> Self {
        let f = T::of(1.) / (T::of(1.) + self.v * self.v);
        self.of_it(self.v.angle(), f, -(self.v * f * f).scaled(2.))
    }
}

pub(super) fn constant3<X: Num>(v: V) -> [X; 3] {
    v.map(X::of)
}
pub(super) fn product<X: Num>(a: [X; 3], b: [X; 3]) -> X {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
/// `x` turned about the axis of `s` as it turns by `t`.
pub(super) fn rotate<X: Num>(s: Screw, t: X, x: [X; 3]) -> [X; 3] {
    let (sn, cs) = t.scaled(s.ratio).sin_cos();
    let v = [0, 1, 2].map(|i| x[i] - X::of(s.origin[i]));
    let along = product(v, constant3(s.axis)) * (X::of(1.) - cs);
    [0, 1, 2].map(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        X::of(s.origin[i])
            + along.scaled(s.axis[i])
            + v[i] * cs
            + (v[k].scaled(s.axis[j]) - v[j].scaled(s.axis[k])) * sn
    })
}
